//! Device configuration: every setting, its validation and its register values.

use crate::{
    filter::{ExtendedFilter, Needs, StandardFilter},
    flags::{CanInterrupts, DeviceInterrupts, SpiErrors},
    frame::{HEADER_BYTES, TxFrame},
    regs::{self, cccr, modes},
};

/// The crystal or clock input frequency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Clock {
    /// 20 MHz.
    Mhz20,
    /// 40 MHz.
    Mhz40,
}

impl Clock {
    /// The frequency in Hz.
    pub const fn hz(self) -> u32 {
        match self {
            Self::Mhz20 => 20_000_000,
            Self::Mhz40 => 40_000_000,
        }
    }
}

/// The timing of a bit, in time quanta of `prescaler` clock periods. A bit is `1 + before_sample + after_sample`
/// quanta long.
///
/// [`nominal`](Self::nominal) and [`data`](Self::data) calculate it. [`Config::validated`] checks these limits:
///
/// | Field | Nominal | Data |
/// |---|---|---|
/// | `prescaler` | 1 to 512 | 1 to 32 |
/// | `before_sample` | 2 to 256 | 1 to 32 |
/// | `after_sample` | 2 to 128 | 1 to 16 |
/// | `jump_width` | 1 to `after_sample` | 1 to `after_sample` |
///
/// ```
/// use tcan455x::config::{BitTiming, Clock};
///
/// // 500 kbps with the sample point at 80%
/// let timing = BitTiming::nominal(Clock::Mhz40, 500_000, 800).unwrap();
/// assert_eq!((timing.prescaler, timing.before_sample, timing.after_sample), (1, 63, 16));
/// assert_eq!(timing.bit_rate(Clock::Mhz40), 500_000);
///
/// // 40 MHz is not a multiple of this
/// assert!(BitTiming::nominal(Clock::Mhz40, 33_333, 800).is_none());
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BitTiming {
    /// The length of a quantum in clock periods.
    pub prescaler: u16,
    /// Quanta between the synchronisation quantum and the sample point.
    pub before_sample: u16,
    /// Quanta after the sample point.
    pub after_sample: u16,
    /// How many quanta a bit can be lengthened or shortened by to resynchronise.
    pub jump_width: u16,
}

/// The limit of classic CAN and the arbitration phase (ISO 11898-1).
const MAX_NOMINAL_BIT_RATE: u32 = 1_000_000;

/// The limit of the device.
const MAX_DATA_BIT_RATE: u32 = 8_000_000;

/// The largest values, all from 1.
struct TimingLimits {
    prescaler: u16,
    before_sample: u16,
    after_sample: u16,
    /// DS 8.6.4.8: the nominal segments are at least 2 quanta.
    segment_min: u16,
}

const NOMINAL_LIMITS: TimingLimits = TimingLimits {
    prescaler: 512,
    before_sample: 256,
    after_sample: 128,
    segment_min: 2,
};

const DATA_LIMITS: TimingLimits = TimingLimits {
    prescaler: 32,
    before_sample: 32,
    after_sample: 16,
    segment_min: 1,
};

impl BitTiming {
    /// Timing for the arbitration phase and classic CAN. The sample point is in tenths of a percent, for example
    /// 800, and is rounded to a whole number of quanta.
    ///
    /// `None` if:
    /// - the bit rate is 0 or above 1 Mbps,
    /// - the clock cannot produce exactly this bit rate,
    /// - the sample point is 1000 or more, or needs a segment outside the limits of [`BitTiming`].
    pub const fn nominal(clock: Clock, bit_rate: u32, sample_point: u32) -> Option<Self> {
        if bit_rate > MAX_NOMINAL_BIT_RATE {
            return None;
        }
        Self::calculate(clock, bit_rate, sample_point, &NOMINAL_LIMITS)
    }

    /// Timing for the data phase of CAN FD frames. As [`nominal`](Self::nominal), but up to 8 Mbps.
    pub const fn data(clock: Clock, bit_rate: u32, sample_point: u32) -> Option<Self> {
        Self::calculate(clock, bit_rate, sample_point, &DATA_LIMITS)
    }

    /// The smallest prescaler that works gives the finest resolution.
    const fn calculate(
        clock: Clock,
        bit_rate: u32,
        sample_point: u32,
        limits: &TimingLimits,
    ) -> Option<Self> {
        if bit_rate == 0 || bit_rate > MAX_DATA_BIT_RATE || sample_point >= 1000 {
            return None;
        }
        let mut prescaler = 1;
        while prescaler <= limits.prescaler {
            let divider = bit_rate * prescaler as u32;
            if divider > clock.hz() {
                return None;
            }
            if clock.hz().is_multiple_of(divider) {
                let quanta = clock.hz() / divider;
                let after = (quanta * (1000 - sample_point) + 500) / 1000;
                if after >= limits.segment_min as u32
                    && after <= limits.after_sample as u32
                    && quanta > after + limits.segment_min as u32
                    && quanta - after - 1 <= limits.before_sample as u32
                {
                    return Some(Self {
                        prescaler,
                        before_sample: (quanta - after - 1) as u16,
                        after_sample: after as u16,
                        jump_width: after as u16, // Generally the same (UG 4.1)
                    });
                }
            }
            prescaler += 1;
        }
        None
    }

    /// The bit rate in bits per second, rounded down.
    ///
    /// # Panics
    ///
    /// If the prescaler is 0.
    pub const fn bit_rate(&self, clock: Clock) -> u32 {
        clock.hz() / (self.prescaler as u32 * (1 + self.before_sample + self.after_sample) as u32)
    }

    /// The time from the start of a bit to its sample point, in clock periods.
    const fn sample_offset(&self) -> u16 {
        self.prescaler * (1 + self.before_sample)
    }

    const fn is_within(&self, limits: &TimingLimits) -> bool {
        self.prescaler >= 1
            && self.prescaler <= limits.prescaler
            && self.before_sample >= limits.segment_min
            && self.before_sample <= limits.before_sample
            && self.after_sample >= limits.segment_min
            && self.after_sample <= limits.after_sample
            && self.jump_width >= 1
            && self.jump_width <= self.after_sample
    }
}

/// Transmitter delay compensation: at high data bit rates the transmitter reads its own bits back later than their
/// sample point, so it checks them at a second one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DelayCompensation {
    /// Distance from the measured delay to the second sample point, in clock periods, at most 127.
    pub offset: u8,
    /// Ignore edges that would put the second sample point earlier than this. Active if larger than the offset. At most
    /// 127.
    pub filter_window: u8,
}

/// CAN FD settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Fd {
    /// Timing of the data phase.
    pub timing: BitTiming,
    /// Allow sending frames with their data at the data bit rate.
    pub bit_rate_switch: bool,
    /// `None` switches it off.
    pub delay_compensation: Option<DelayCompensation>,
    /// Use the original Bosch CAN FD V1.0 format instead of ISO 11898-1:2015.
    pub non_iso: bool,
    /// Go back to waiting for an idle bus, instead of sending an error frame, on a frame of a later protocol.
    pub protocol_exception_handling: bool,
}

impl Fd {
    /// ISO CAN FD with bit rate switching, and delay compensation where the prescaler allows it, with the second
    /// sample point at the same position in the bit as the first.
    pub const fn new(timing: BitTiming) -> Self {
        let offset = timing.sample_offset();
        Self {
            timing,
            bit_rate_switch: true,
            delay_compensation: if timing.prescaler <= 2 && offset <= 127 {
                Some(DelayCompensation {
                    offset: offset as u8,
                    filter_window: 0,
                })
            } else {
                None
            },
            non_iso: false,
            protocol_exception_handling: true,
        }
    }
}

/// How the CAN controller takes part in the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Operation {
    /// Send and receive.
    Normal,
    /// Receive without ever sending, acknowledging or sending error frames. For checking the bit timings against a
    /// live bus.
    ListenOnly,
    /// Receive and acknowledge, but never send.
    Restricted,
    /// Self-test without the bus: sent frames are received by the device itself.
    InternalLoopback,
    /// Self-test: as the internal one, but the frames are also sent on the bus.
    ExternalLoopback,
    /// Test: hold the CAN controller's transmit output. The recessive and dominant levels reach the bus in normal
    /// mode, the latter until the dominant timeout.
    TransmitOutput(TransmitOutput),
}

/// What [`Operation::TransmitOutput`] puts on the output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TransmitOutput {
    /// Shows the sample point.
    SamplePoint = 1,
    /// Always dominant.
    Dominant = 2,
    /// Always recessive.
    Recessive = 3,
}

/// What to do with frames that match no filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Unmatched {
    /// Store them in RX FIFO 0.
    StoreInFifo0 = 0,
    /// Store them in RX FIFO 1.
    StoreInFifo1 = 1,
    /// Ignore them.
    Reject = 2,
}

/// Data bytes reserved per message RAM element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataSize {
    /// 8 bytes, enough for classic CAN.
    Bytes8 = 0,
    /// 12 bytes.
    Bytes12 = 1,
    /// 16 bytes.
    Bytes16 = 2,
    /// 20 bytes.
    Bytes20 = 3,
    /// 24 bytes.
    Bytes24 = 4,
    /// 32 bytes.
    Bytes32 = 5,
    /// 48 bytes.
    Bytes48 = 6,
    /// 64 bytes, enough for every CAN FD frame.
    Bytes64 = 7,
}

impl DataSize {
    /// The number of bytes.
    pub const fn bytes(self) -> usize {
        [8, 12, 16, 20, 24, 32, 48, 64][self as usize]
    }

    pub(crate) const fn element_bytes(self) -> u16 {
        (HEADER_BYTES + self.bytes()) as u16
    }
}

/// One of the two FIFOs for received frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxFifo {
    /// At most 64, or 0 to not use it.
    pub elements: u8,
    /// Longer frames are truncated.
    pub data_size: DataSize,
    /// The fill level that raises an interrupt, or 0 for an interrupt per frame. At most `elements`.
    ///
    /// This saves processor time by reading several frames at once. Use it with a [`Timeout`] on the same FIFO, or
    /// fewer frames than this may wait indefinitely. Leave enough room for what arrives until they are read.
    pub watermark: u8,
    /// When full, overwrite the oldest frame instead of losing the new one. A frame can then change while it is
    /// being read.
    pub overwrite: bool,
}

impl RxFifo {
    /// A FIFO without elements.
    pub const UNUSED: Self = Self::new(0, DataSize::Bytes64);

    /// With an interrupt per frame, and losing new frames when full.
    pub const fn new(elements: u8, data_size: DataSize) -> Self {
        Self {
            elements,
            data_size,
            watermark: 0,
            overwrite: false,
        }
    }

    const fn bytes(&self) -> u16 {
        self.elements as u16 * self.data_size.element_bytes()
    }

    const fn register(&self, start: u16) -> u32 {
        (if self.overwrite {
            regs::RXFC_OVERWRITE
        } else {
            0
        }) | (self.watermark as u32) << 24
            | (self.elements as u32) << 16
            | start as u32
    }
}

/// Buffers that each hold the latest frame a filter puts in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxBuffers {
    /// At most 64.
    pub count: u8,
    /// Longer frames are truncated.
    pub data_size: DataSize,
}

/// The order in which shared TX buffers are sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxOrder {
    /// In the order they were queued.
    Fifo,
    /// The lowest ID first. The buffers can also be used directly, like dedicated ones.
    Priority,
}

/// TX buffers: first the dedicated ones, then the shared ones, together at most 32.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxBuffers {
    /// Used by index, with [`Tcan455x::transmit`](crate::Tcan455x::transmit).
    pub dedicated: u8,
    /// Allocated by the device, with [`Tcan455x::queue`](crate::Tcan455x::queue).
    pub shared: u8,
    /// The order in which the shared ones are sent.
    pub order: TxOrder,
    /// Longer frames cannot be sent.
    pub data_size: DataSize,
}

impl TxBuffers {
    pub(crate) const fn count(&self) -> u8 {
        self.dedicated + self.shared
    }

    /// One bit per buffer.
    pub(crate) const fn mask(&self) -> u32 {
        ((1_u64 << self.count()) - 1) as u32
    }

    pub(crate) const fn shared_mask(&self) -> u32 {
        self.mask() & !((1_u64 << self.dedicated) - 1) as u32
    }

    /// The buffers whose completion raises an interrupt to refill the shared ones. A full FIFO sends the last or the
    /// middle one after at most half of its frames. A queue can send them in any order.
    pub(crate) const fn refill_mask(&self) -> u32 {
        match self.order {
            TxOrder::Fifo if self.shared >= 2 => {
                1 << (self.count() - 1) | 1 << (self.dedicated + self.shared / 2 - 1)
            }
            _ => self.shared_mask(),
        }
    }
}

/// The FIFO for [`TxEvent`](crate::TxEvent)s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxEvents {
    /// At most 32, or 0 to not use it.
    pub elements: u8,
    /// The fill level that raises an interrupt, or 0 for an interrupt per event. At most `elements`. See
    /// [`RxFifo::watermark`].
    pub watermark: u8,
}

/// The counter that timestamps frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Timestamps {
    /// Every timestamp is 0.
    Off,
    /// Counts [`Config::counter_bit_times`]. With bit rate switching the bit times are not constant.
    BitTimes,
    /// Counts periods of this many times 8 clock periods, independent of the bus.
    Clock {
        /// At least 1.
        prescaler: u8,
    },
}

/// The timeout counter, which counts down in units of [`Config::counter_bit_times`] and raises an interrupt.
///
/// With a FIFO as the source, it limits how long a frame waits for the [watermark](RxFifo::watermark). It starts with
/// the first element and only stops when the FIFO is empty. The bits of a data phase with bit rate switching count as
/// well, so it runs faster while such frames are on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timeout {
    /// What starts and stops the counter.
    pub source: TimeoutSource,
    /// The value that it counts down from.
    pub period: u16,
}

/// What starts and stops the timeout counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TimeoutSource {
    /// Runs until [`Tcan455x::restart_timeout`](crate::Tcan455x::restart_timeout).
    Continuous = 0,
    /// Runs while the TX event FIFO is not empty.
    TxEvents = 1,
    /// Runs while RX FIFO 0 is not empty.
    RxFifo0 = 2,
    /// Runs while RX FIFO 1 is not empty.
    RxFifo1 = 3,
}

/// The watchdog that monitors the microcontroller. It starts at the first
/// [`Tcan455x::feed_watchdog`](crate::Tcan455x::feed_watchdog) or edge on GPIO1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Watchdog {
    /// The longest time between two feedings.
    pub timeout: WatchdogTimeout,
    /// What happens if it is not fed in time.
    pub action: WatchdogAction,
}

/// The time after which the watchdog triggers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WatchdogTimeout {
    /// 60 ms.
    Ms60 = 0,
    /// 600 ms.
    Ms600 = 1,
    /// 3 s.
    S3 = 2,
    /// 6 s.
    S6 = 3,
}

/// What a watchdog timeout does besides raising an interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WatchdogAction {
    /// Nothing else.
    InterruptOnly = 0,
    /// Pulse INH for 300 ms, which power-cycles what it supplies, and go to standby.
    PulseInhibit = 1,
    /// Pulse GPO2 for 300 ms. Needs [`Gpo2::WatchdogOutput`].
    PulseGpo2 = 2,
}

/// Which edges on the WAKE pin wake the device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WakePin {
    /// It does not wake the device.
    Disabled = 0,
    /// The rising edge.
    Rising = 1,
    /// The falling edge.
    Falling = 2,
    /// Both edges.
    BothEdges = 3,
}

/// GPIO1 function. The outputs are active low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Gpio1 {
    /// Output: there is an SPI error.
    SpiError,
    /// The interrupts in [`Config::line1_interrupts`].
    CanLine1,
    /// Output: undervoltage or thermal shutdown.
    VoltageOrTemperature,
    /// Either edge resets the watchdog. Not on the TCAN4551, where configuring then fails.
    WatchdogInput,
}

/// GPO2 function. The outputs are active low and open drain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Gpo2 {
    /// No function.
    Unused = 0,
    /// The CAN controller's interrupts that are not in [`Config::line1_interrupts`].
    CanLine0 = 1,
    /// The watchdog timed out, see [`WatchdogAction::PulseGpo2`].
    WatchdogOutput = 2,
    /// Same as nINT.
    Interrupt = 3,
}

/// The functions of the pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pins {
    /// Which edges on WAKE wake the device.
    pub wake: WakePin,
    /// The function of GPIO1.
    pub gpio1: Gpio1,
    /// The function of GPO2.
    pub gpo2: Gpo2,
    /// Drive INH, which enables an external supply except in sleep mode.
    pub inhibit: bool,
    /// Have nWKRQ signal wake-up requests until they are cleared, instead of following INH.
    pub nwkrq_wake_request: bool,
    /// Have nWKRQ on the VIO rail as an open drain output, instead of driven on the internal rail. Required if it
    /// has a pull-up (DS 8.3.10).
    pub nwkrq_open_drain: bool,
}

/// The device configuration. Start from [`Config::DEFAULT`] and check it with [`validated`](Self::validated).
///
/// ```
/// use tcan455x::{
///     Config,
///     config::{DataSize, RxFifo},
/// };
///
/// // In a `const`, a configuration that is not possible is a compile error
/// const CONFIG: Config = Config {
///     rx_fifo0: RxFifo::new(16, DataSize::Bytes64),
///     ..Config::DEFAULT
/// }
/// .with_bit_rates(250_000, Some(1_000_000))
/// .validated();
/// ```
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The frequency at OSC1. The bit timings depend on it, so after changing it set these as well, for example using
    /// [`with_bit_rates`](Self::with_bit_rates).
    pub clock: Clock,
    /// Timing of classic CAN frames and the arbitration phase of CAN FD frames.
    pub timing: BitTiming,
    /// `None` for classic CAN only. CAN FD frames on the bus then cause error frames.
    pub fd: Option<Fd>,
    /// How the CAN controller takes part in the bus.
    pub operation: Operation,
    /// Repeat a frame until it is sent or cancelled. Otherwise it is lost if another node sends one with a higher
    /// priority at the same time, or if no node acknowledges it. Because of an erratum of the CAN controller, a frame
    /// that loses to another one at the first or second bit of its ID is nevertheless repeated once.
    pub retransmit: bool,
    /// Pause for two bit times after sending a frame, giving other nodes a chance.
    pub transmit_pause: bool,
    /// Ignore dominant pulses of a single quantum while waiting for an idle bus.
    pub edge_filtering: bool,

    /// At most 128.
    pub standard_filters: &'static [StandardFilter],
    /// At most 64.
    pub extended_filters: &'static [ExtendedFilter],
    /// ANDed with received 29-bit IDs before filtering.
    pub extended_id_mask: u32,
    /// What to do with frames with an 11-bit ID that match no filter.
    pub unmatched_standard: Unmatched,
    /// What to do with frames with a 29-bit ID that match no filter.
    pub unmatched_extended: Unmatched,
    /// Ignore remote frames with an 11-bit ID.
    pub reject_remote_standard: bool,
    /// Ignore remote frames with a 29-bit ID.
    pub reject_remote_extended: bool,

    /// RX FIFO 0.
    pub rx_fifo0: RxFifo,
    /// RX FIFO 1.
    pub rx_fifo1: RxFifo,
    /// The RX buffers, for filters that store in one.
    pub rx_buffers: RxBuffers,
    /// The TX buffers.
    pub tx_buffers: TxBuffers,
    /// The TX event FIFO.
    pub tx_events: TxEvents,

    /// Nominal bit times per count of the bit time timestamps and the timeout counter, from 1 to 16.
    pub counter_bit_times: u8,
    /// What the timestamps of frames count.
    pub timestamps: Timestamps,
    /// The timeout counter, or `None` for off.
    pub timeout: Option<Timeout>,
    /// Start value of the watchdog for message RAM accesses, or 0 for off.
    pub ram_watchdog: u8,

    /// CAN controller interrupts, besides the ones for receiving, events and faults that the driver needs.
    pub interrupts: CanInterrupts,
    /// The CAN controller interrupts to signal on line 1 instead of line 0. nINT reflects both.
    pub line1_interrupts: CanInterrupts,
    /// Device interrupts, besides the ones for faults that the driver needs. Only those in
    /// [`DeviceInterrupts::MASKABLE`] can be chosen, and others are ignored.
    pub device_interrupts: DeviceInterrupts,
    /// SPI errors to ignore.
    pub masked_spi_errors: SpiErrors,

    /// The functions of the pins.
    pub pins: Pins,
    /// The watchdog, or `None` for off. The TCAN4551 has none, and configuring it then fails.
    pub watchdog: Option<Watchdog>,
    /// Go back to sleep if a wake-up is not handled within about 4 minutes. After power-on this is always so.
    pub wake_timeout: bool,
    /// Go to sleep if the bus is silent, and the driver does not run, for about 4 minutes. This has no effect if the
    /// driver only stops when the bus is silent already. It has then cleared the device's flag for that, which is not set
    /// again before there has been traffic. The [`watchdog`](Self::watchdog) does not depend on the bus.
    pub fail_safe: bool,
}

/// Start addresses of the message RAM sections.
pub(crate) struct Layout {
    pub extended_filters: u16,
    pub rx_fifo0: u16,
    pub rx_fifo1: u16,
    pub rx_buffers: u16,
    pub tx_events: u16,
    pub tx_buffers: u16,
    end: u32,
}

impl Config {
    /// 40 MHz clock, 500 kbps and 2 Mbps with 80% sample points, every frame received in FIFO 0, two TX buffers
    /// sent by priority, retransmission, and the watchdog and other optional features off.
    pub const DEFAULT: Self = Self {
        clock: Clock::Mhz40,
        timing: BitTiming::nominal(Clock::Mhz40, 500_000, 800).unwrap(),
        fd: Some(Fd::new(
            BitTiming::data(Clock::Mhz40, 2_000_000, 800).unwrap(),
        )),
        operation: Operation::Normal,
        retransmit: true,
        transmit_pause: false,
        edge_filtering: false,
        standard_filters: &[],
        extended_filters: &[],
        extended_id_mask: 0x1FFF_FFFF,
        unmatched_standard: Unmatched::StoreInFifo0,
        unmatched_extended: Unmatched::StoreInFifo0,
        reject_remote_standard: false,
        reject_remote_extended: false,
        rx_fifo0: RxFifo::new(5, DataSize::Bytes64),
        rx_fifo1: RxFifo::UNUSED,
        rx_buffers: RxBuffers {
            count: 0,
            data_size: DataSize::Bytes64,
        },
        tx_buffers: TxBuffers {
            dedicated: 0,
            shared: 2,
            order: TxOrder::Priority,
            data_size: DataSize::Bytes64,
        },
        tx_events: TxEvents {
            elements: 0,
            watermark: 0,
        },
        counter_bit_times: 1,
        timestamps: Timestamps::Off,
        timeout: None,
        ram_watchdog: 0,
        interrupts: CanInterrupts::NONE,
        line1_interrupts: CanInterrupts::NONE,
        device_interrupts: DeviceInterrupts::NONE,
        masked_spi_errors: SpiErrors::NONE,
        pins: Pins {
            wake: WakePin::BothEdges,
            gpio1: Gpio1::CanLine1,
            gpo2: Gpo2::Unused,
            inhibit: true,
            nwkrq_wake_request: false,
            nwkrq_open_drain: false,
        },
        watchdog: None,
        wake_timeout: true,
        fail_safe: false,
    };

    /// The same configuration with these bit rates, in bits per second, for the arbitration phase and for the data of
    /// CAN FD frames. `None` is for classic CAN only. The sample points are at 80%, as far as the clock allows it. For
    /// others, set [`timing`](Self::timing) and [`fd`](Self::fd).
    ///
    /// # Panics
    ///
    /// If the [`clock`](Self::clock) cannot produce exactly these bit rates, or if they are above 1 and 8 Mbps. Use it in
    /// a `const` to check at compile time.
    pub const fn with_bit_rates(mut self, nominal: u32, data: Option<u32>) -> Self {
        self.timing = BitTiming::nominal(self.clock, nominal, 800)
            .expect("the clock cannot produce the nominal bit rate");
        self.fd = match data {
            Some(rate) => Some(Fd::new(
                BitTiming::data(self.clock, rate, 800)
                    .expect("the clock cannot produce the data bit rate"),
            )),
            None => None,
        };
        self
    }

    /// Check the configuration, and return it unchanged. Use it in a `const` to check at compile time.
    ///
    /// # Panics
    ///
    /// If the configuration is not possible:
    /// - A value is outside the limits that its documentation gives.
    /// - The FIFOs, buffers and filters together do not fit in the 2 KB message RAM.
    /// - Frames would be stored in a FIFO or RX buffer that does not exist. This includes the ones that match no filter.
    /// - Delay compensation is used with a data prescaler above 2.
    /// - [`WatchdogAction::PulseGpo2`] is used without [`Gpo2::WatchdogOutput`].
    pub const fn validated(self) -> Self {
        assert!(
            self.timing.is_within(&NOMINAL_LIMITS)
                && self.timing.bit_rate(self.clock) <= MAX_NOMINAL_BIT_RATE,
            "bit timing"
        );
        if let Some(fd) = self.fd {
            assert!(
                fd.timing.is_within(&DATA_LIMITS)
                    && fd.timing.bit_rate(self.clock) <= MAX_DATA_BIT_RATE,
                "data bit timing"
            );
            if let Some(compensation) = fd.delay_compensation {
                assert!(
                    compensation.offset <= 127 && compensation.filter_window <= 127,
                    "delay compensation"
                );
                // A rule of the Bosch M_CAN core, which the TI documents do not mention
                assert!(
                    fd.timing.prescaler <= 2,
                    "delay compensation needs a data prescaler of 1 or 2"
                );
            }
        }

        self.check_reception();

        let tx = &self.tx_buffers;
        assert!(
            tx.dedicated <= 32 && tx.shared <= 32 && tx.dedicated + tx.shared <= 32,
            "at most 32 TX buffers"
        );
        assert!(self.tx_events.elements <= 32, "at most 32 TX events");
        assert!(
            self.tx_events.watermark <= self.tx_events.elements,
            "TX event watermark above the size"
        );
        assert!(
            self.layout().end <= regs::MRAM_SIZE as u32,
            "the message RAM is too small for this configuration"
        );

        assert!(
            self.counter_bit_times >= 1 && self.counter_bit_times <= 16,
            "counter bit times"
        );
        if let Timestamps::Clock { prescaler } = self.timestamps {
            assert!(prescaler >= 1, "timestamp prescaler");
        }
        if let Some(watchdog) = self.watchdog {
            assert!(
                !matches!(watchdog.action, WatchdogAction::PulseGpo2)
                    || matches!(self.pins.gpo2, Gpo2::WatchdogOutput),
                "the watchdog action needs GPO2"
            );
        }
        self
    }

    const fn check_reception(&self) {
        let (fifo0, fifo1) = (&self.rx_fifo0, &self.rx_fifo1);
        assert!(
            fifo0.elements <= 64 && fifo1.elements <= 64 && self.rx_buffers.count <= 64,
            "at most 64 elements per RX FIFO and 64 RX buffers"
        );
        assert!(
            fifo0.watermark <= fifo0.elements && fifo1.watermark <= fifo1.elements,
            "RX FIFO watermark above the size"
        );

        assert!(
            self.standard_filters.len() <= 128,
            "at most 128 standard filters"
        );
        assert!(
            self.extended_filters.len() <= 64,
            "at most 64 extended filters"
        );
        assert!(self.extended_id_mask <= 0x1FFF_FFFF, "extended ID mask");
        let mut i = 0;
        while i < self.standard_filters.len() {
            self.check_filter(self.standard_filters[i].needs());
            i += 1;
        }
        let mut i = 0;
        while i < self.extended_filters.len() {
            self.check_filter(self.extended_filters[i].needs());
            i += 1;
        }
        self.check_filter(Needs {
            fifo0: matches!(self.unmatched_standard, Unmatched::StoreInFifo0)
                || matches!(self.unmatched_extended, Unmatched::StoreInFifo0),
            fifo1: matches!(self.unmatched_standard, Unmatched::StoreInFifo1)
                || matches!(self.unmatched_extended, Unmatched::StoreInFifo1),
            buffer: None,
        });
    }

    const fn check_filter(&self, needs: Needs) {
        assert!(
            !needs.fifo0 || self.rx_fifo0.elements > 0,
            "frames are stored in RX FIFO 0, which has no elements"
        );
        assert!(
            !needs.fifo1 || self.rx_fifo1.elements > 0,
            "frames are stored in RX FIFO 1, which has no elements"
        );
        if let Some(buffer) = needs.buffer {
            assert!(
                buffer < self.rx_buffers.count,
                "a filter uses an RX buffer that does not exist"
            );
        }
    }

    pub(crate) const fn layout(&self) -> Layout {
        let extended_filters = self.standard_filters.len() as u16 * StandardFilter::BYTES;
        let rx_fifo0 =
            extended_filters + self.extended_filters.len() as u16 * ExtendedFilter::BYTES;
        let rx_fifo1 = rx_fifo0 + self.rx_fifo0.bytes();
        let rx_buffers = rx_fifo1 + self.rx_fifo1.bytes();
        let tx_events =
            rx_buffers + self.rx_buffers.count as u16 * self.rx_buffers.data_size.element_bytes();
        let tx_buffers = tx_events + self.tx_events.elements as u16 * HEADER_BYTES as u16;
        let tx_bytes =
            self.tx_buffers.count() as u32 * self.tx_buffers.data_size.element_bytes() as u32;
        Layout {
            extended_filters,
            rx_fifo0,
            rx_fifo1,
            rx_buffers,
            tx_events,
            tx_buffers,
            end: tx_buffers as u32 + tx_bytes,
        }
    }

    pub(crate) fn nbtp(&self) -> u32 {
        let timing = &self.timing;
        u32::from(timing.jump_width - 1) << 25
            | u32::from(timing.prescaler - 1) << 16
            | u32::from(timing.before_sample - 1) << 8
            | u32::from(timing.after_sample - 1)
    }

    /// Without CAN FD the register is not used and is given its reset value.
    pub(crate) fn dbtp(&self) -> u32 {
        let Some(Fd {
            timing,
            delay_compensation,
            ..
        }) = &self.fd
        else {
            return 0x0000_0A33;
        };
        let compensation = if delay_compensation.is_some() {
            regs::DBTP_TDC
        } else {
            0
        };
        compensation
            | u32::from(timing.prescaler - 1) << 16
            | u32::from(timing.before_sample - 1) << 8
            | u32::from(timing.after_sample - 1) << 4
            | u32::from(timing.jump_width - 1)
    }

    pub(crate) fn tdcr(&self) -> u32 {
        match self.fd.and_then(|fd| fd.delay_compensation) {
            Some(compensation) => {
                u32::from(compensation.offset) << 8 | u32::from(compensation.filter_window)
            }
            None => 0,
        }
    }

    pub(crate) fn cccr(&self) -> u32 {
        let mut value = match self.operation {
            Operation::Normal => 0,
            Operation::ListenOnly => cccr::MON,
            Operation::Restricted => cccr::ASM,
            Operation::InternalLoopback => cccr::TEST | cccr::MON,
            Operation::ExternalLoopback | Operation::TransmitOutput(_) => cccr::TEST,
        };
        if let Some(fd) = &self.fd {
            value |= cccr::FDOE
                | flag(fd.bit_rate_switch, cccr::BRSE)
                | flag(fd.non_iso, cccr::NISO)
                | flag(!fd.protocol_exception_handling, cccr::PXHD);
        }
        value
            | flag(!self.retransmit, cccr::DAR)
            | flag(self.transmit_pause, cccr::TXP)
            | flag(self.edge_filtering, cccr::EFBI)
    }

    /// The TEST register, if it is used.
    pub(crate) fn test(&self) -> Option<u32> {
        match self.operation {
            Operation::InternalLoopback | Operation::ExternalLoopback => Some(regs::TEST_LBCK),
            Operation::TransmitOutput(output) => Some((output as u32) << regs::TEST_TX_SHIFT),
            _ => None,
        }
    }

    pub(crate) fn gfc(&self) -> u32 {
        (self.unmatched_standard as u32) << 4
            | (self.unmatched_extended as u32) << 2
            | flag(self.reject_remote_standard, 1 << 1)
            | flag(self.reject_remote_extended, 1 << 0)
    }

    pub(crate) fn sidfc(&self) -> u32 {
        (self.standard_filters.len() as u32) << 16
    }

    pub(crate) fn xidfc(&self) -> u32 {
        (self.extended_filters.len() as u32) << 16 | u32::from(self.layout().extended_filters)
    }

    pub(crate) fn rxf0c(&self) -> u32 {
        self.rx_fifo0.register(self.layout().rx_fifo0)
    }

    pub(crate) fn rxf1c(&self) -> u32 {
        self.rx_fifo1.register(self.layout().rx_fifo1)
    }

    pub(crate) fn rxesc(&self) -> u32 {
        (self.rx_buffers.data_size as u32) << 8
            | (self.rx_fifo1.data_size as u32) << 4
            | self.rx_fifo0.data_size as u32
    }

    pub(crate) fn txbc(&self) -> u32 {
        flag(self.tx_buffers.order == TxOrder::Priority, regs::TXBC_TFQM)
            | u32::from(self.tx_buffers.shared) << 24
            | u32::from(self.tx_buffers.dedicated) << 16
            | u32::from(self.layout().tx_buffers)
    }

    pub(crate) fn txefc(&self) -> u32 {
        u32::from(self.tx_events.watermark) << 24
            | u32::from(self.tx_events.elements) << 16
            | u32::from(self.layout().tx_events)
    }

    pub(crate) fn tscc(&self) -> u32 {
        let source = match self.timestamps {
            Timestamps::Off => 0b00,
            Timestamps::BitTimes => 0b01,
            Timestamps::Clock { .. } => 0b10,
        };
        u32::from(self.counter_bit_times - 1) << 16 | source
    }

    pub(crate) fn tocc(&self) -> u32 {
        match self.timeout {
            Some(timeout) => u32::from(timeout.period) << 16 | (timeout.source as u32) << 1 | 1,
            None => 0xFFFF_0000,
        }
    }

    /// Whether a frame can be sent with this configuration: not larger than the TX buffers, and CAN FD, bit rate
    /// switching or events only if they are enabled.
    pub fn allows(&self, frame: &TxFrame) -> bool {
        frame.len() <= self.tx_buffers.data_size.bytes()
            && (!frame.is_fd() || self.fd.is_some())
            && (!frame.is_bit_rate_switched() || self.fd.is_some_and(|fd| fd.bit_rate_switch))
            && (!frame.has_event() || self.tx_events.elements > 0)
    }

    /// The interrupts to enable: the configured ones and the ones the driver relies on.
    pub(crate) fn enabled_interrupts(&self) -> CanInterrupts {
        use CanInterrupts as I;
        let when = |condition, flags: I| if condition { flags } else { I::NONE };
        let either = |watermark, reached, new| if watermark > 0 { reached } else { new };
        self.interrupts
            | I::BUS_OFF
            | I::RAM_ERROR_UNCORRECTED
            | I::RAM_ACCESS_FAILURE
            | when(
                self.rx_fifo0.elements > 0,
                either(
                    self.rx_fifo0.watermark,
                    I::RX_FIFO0_WATERMARK,
                    I::RX_FIFO0_NEW,
                ) | I::RX_FIFO0_FULL
                    | I::RX_FIFO0_LOST,
            )
            | when(
                self.rx_fifo1.elements > 0,
                either(
                    self.rx_fifo1.watermark,
                    I::RX_FIFO1_WATERMARK,
                    I::RX_FIFO1_NEW,
                ) | I::RX_FIFO1_FULL
                    | I::RX_FIFO1_LOST,
            )
            | when(self.timeout.is_some(), I::TIMEOUT)
            | when(self.rx_buffers.count > 0, I::RX_BUFFER_NEW)
            | when(
                self.tx_events.elements > 0,
                either(
                    self.tx_events.watermark,
                    I::TX_EVENT_WATERMARK,
                    I::TX_EVENT_NEW,
                ) | I::TX_EVENT_LOST,
            )
            | when(
                self.operation == Operation::ListenOnly,
                I::PROTOCOL_ERROR_ARBITRATION | I::PROTOCOL_ERROR_DATA,
            )
    }

    /// Undervoltage, thermal shutdown and ECC errors assert nINT so the controller can restore operation.
    pub(crate) fn enabled_device_interrupts(&self) -> DeviceInterrupts {
        self.device_interrupts
            .intersection(DeviceInterrupts::MASKABLE)
            | DeviceInterrupts::UNDERVOLTAGE_VSUP
            | DeviceInterrupts::UNDERVOLTAGE_VIO
            | DeviceInterrupts::THERMAL_SHUTDOWN
            | DeviceInterrupts::RAM_ERROR_UNCORRECTED
    }

    /// The fields in [`modes::CONFIG_MASK`].
    pub(crate) fn modes(&self) -> u32 {
        let pins = &self.pins;
        let gpio1 = match pins.gpio1 {
            Gpio1::SpiError => 0b00 << modes::GPO1_SHIFT,
            Gpio1::CanLine1 => 0b01 << modes::GPO1_SHIFT,
            Gpio1::VoltageOrTemperature => 0b10 << modes::GPO1_SHIFT,
            Gpio1::WatchdogInput => modes::GPIO1_WATCHDOG_INPUT,
        };
        let watchdog = match self.watchdog {
            Some(watchdog) => {
                modes::WD_EN
                    | (watchdog.timeout as u32) << modes::WD_TIMER_SHIFT
                    | (watchdog.action as u32) << modes::WD_ACTION_SHIFT
            }
            None => 0,
        };
        gpio1
            | watchdog
            | (pins.gpo2 as u32) << modes::GPO2_SHIFT
            | (pins.wake as u32) << modes::WAKE_SHIFT
            | flag(!pins.inhibit, modes::INH_DIS)
            | flag(pins.nwkrq_wake_request, modes::NWKRQ_WAKE_REQUEST)
            | flag(pins.nwkrq_open_drain, modes::NWKRQ_VIO)
            | flag(self.clock == Clock::Mhz40, modes::CLK_REF_40MHZ)
            | flag(!self.wake_timeout, modes::SWE_DIS)
            | flag(self.fail_safe, modes::FAIL_SAFE)
    }
}

fn flag(set: bool, bits: u32) -> u32 {
    if set { bits } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::filter::Action;

    #[test]
    fn bit_timing_is_calculated() {
        for (clock, rate, expected) in [
            (Clock::Mhz40, 500_000, (1, 63, 16)),
            (Clock::Mhz20, 500_000, (1, 31, 8)),
            (Clock::Mhz40, 1_000_000, (1, 31, 8)),
            (Clock::Mhz40, 125_000, (1, 255, 64)),
            (Clock::Mhz40, 33_333, (0, 0, 0)), // Not exact
            (Clock::Mhz40, 10_000, (13, 0, 0)),
        ] {
            let timing = BitTiming::nominal(clock, rate, 800);
            match expected {
                (0, ..) => assert_eq!(timing, None),
                (13, ..) => {
                    let timing = timing.unwrap();
                    assert_eq!(timing.bit_rate(clock), rate);
                    assert!(timing.is_within(&NOMINAL_LIMITS));
                }
                (prescaler, before_sample, after_sample) => assert_eq!(
                    timing,
                    Some(BitTiming {
                        prescaler,
                        before_sample,
                        after_sample,
                        jump_width: after_sample
                    })
                ),
            }
        }
    }

    #[test]
    fn data_bit_timing_covers_the_device_rates() {
        for rate in [1_000_000, 2_000_000, 4_000_000, 5_000_000, 8_000_000] {
            let timing = BitTiming::data(Clock::Mhz40, rate, 800).unwrap();
            assert_eq!(timing.bit_rate(Clock::Mhz40), rate);
            assert!(timing.is_within(&DATA_LIMITS));
            assert!(Fd::new(timing).delay_compensation.is_some());
        }
        assert_eq!(BitTiming::data(Clock::Mhz20, 8_000_000, 800), None);
    }

    #[test]
    fn bit_rates_are_set_for_the_clock() {
        for clock in [Clock::Mhz20, Clock::Mhz40] {
            let config = Config {
                clock,
                ..Config::DEFAULT
            };
            let config = config.with_bit_rates(250_000, Some(1_000_000)).validated();
            assert_eq!(config.timing.bit_rate(clock), 250_000);
            assert_eq!(config.fd.unwrap().timing.bit_rate(clock), 1_000_000);
            assert_eq!(config.with_bit_rates(500_000, None).fd, None);
        }
        let config = Config::DEFAULT.with_bit_rates(500_000, Some(2_000_000));
        assert_eq!(config.timing, Config::DEFAULT.timing);
        assert_eq!(config.fd, Config::DEFAULT.fd);
    }

    #[test]
    #[should_panic(expected = "data bit timing")]
    fn data_bit_rate_above_the_limit_is_refused() {
        let timing = BitTiming {
            prescaler: 1,
            before_sample: 2,
            after_sample: 1,
            jump_width: 1,
        };
        let config = Config {
            fd: Some(Fd::new(timing)),
            ..Config::DEFAULT
        };
        let _ = config.validated();
    }

    /// The example of UG 4.1: 1 Mbps from a prescaler of 4, 7 and 2 quanta.
    #[test]
    fn user_guide_timing_example_is_encoded_as_documented() {
        let config = Config {
            timing: BitTiming {
                prescaler: 4,
                before_sample: 7,
                after_sample: 2,
                jump_width: 2,
            },
            ..Config::DEFAULT
        };
        assert_eq!(config.timing.bit_rate(Clock::Mhz40), 1_000_000);
        assert_eq!(config.nbtp(), 0x0203_0601);
    }

    /// The example of UG 4.2.2, tables 5 to 7.
    #[test]
    fn user_guide_memory_example_is_laid_out_as_documented() {
        const CONFIG: Config = Config {
            standard_filters: &[StandardFilter::exact(1, Action::StoreInFifo0); 2],
            extended_filters: &[ExtendedFilter::exact(1, Action::StoreInFifo1)],
            rx_fifo0: RxFifo {
                watermark: 2,
                ..RxFifo::new(4, DataSize::Bytes48)
            },
            rx_fifo1: RxFifo {
                watermark: 3,
                ..RxFifo::new(5, DataSize::Bytes64)
            },
            rx_buffers: RxBuffers {
                count: 0,
                data_size: DataSize::Bytes8,
            },
            tx_events: TxEvents {
                elements: 3,
                watermark: 2,
            },
            tx_buffers: TxBuffers {
                dedicated: 0,
                shared: 10,
                order: TxOrder::Fifo,
                data_size: DataSize::Bytes64,
            },
            ..Config::DEFAULT
        }
        .validated();
        assert_eq!(CONFIG.sidfc(), 0x0002_0000);
        assert_eq!(CONFIG.xidfc(), 0x0001_0008);
        assert_eq!(CONFIG.rxf0c(), 0x0204_0010);
        assert_eq!(CONFIG.rxf1c(), 0x0305_00F0);
        assert_eq!(CONFIG.rxesc(), 0x0000_0076);
        assert_eq!(CONFIG.txefc(), 0x0203_0258);
        assert_eq!(CONFIG.txbc(), 0x0A00_0270);
    }

    /// The example of UG 3.1.1: 600 ms, INH and standby. The guide gives 0xD8020468, with action code 2 for INH, but
    /// the datasheet (table 15), SLLA455 (table 4) and TI's driver all have 1 for INH and 2 for the output pin.
    #[test]
    fn watchdog_follows_the_datasheet_and_not_the_user_guide() {
        let config = Config {
            watchdog: Some(Watchdog {
                timeout: WatchdogTimeout::Ms600,
                action: WatchdogAction::PulseInhibit,
            }),
            ..Config::DEFAULT
        };
        assert_eq!(
            0xC800_0468 & !modes::CONFIG_MASK | config.modes(),
            0xD801_0468
        );
    }

    #[test]
    fn pins_and_modes_are_encoded() {
        let config = Config {
            clock: Clock::Mhz20,
            pins: Pins {
                wake: WakePin::Falling,
                gpio1: Gpio1::WatchdogInput,
                gpo2: Gpo2::WatchdogOutput,
                inhibit: false,
                nwkrq_wake_request: true,
                nwkrq_open_drain: true,
            },
            watchdog: Some(Watchdog {
                timeout: WatchdogTimeout::S6,
                action: WatchdogAction::PulseGpo2,
            }),
            wake_timeout: false,
            fail_safe: true,
            ..Config::DEFAULT
        }
        .validated();
        assert_eq!(config.modes(), 0xB08A_A30A);
    }

    #[test]
    fn protocol_options_are_encoded() {
        let mut config = Config::DEFAULT;
        assert_eq!(config.cccr(), 0x0300);
        config.retransmit = false;
        assert_eq!(config.cccr(), 0x0340);
        config.retransmit = true;
        config.fd = None;
        assert_eq!((config.cccr(), config.tdcr()), (0, 0));
        config.transmit_pause = true;
        config.edge_filtering = true;
        config.fd = Some(Fd {
            bit_rate_switch: false,
            non_iso: true,
            protocol_exception_handling: false,
            ..Config::DEFAULT.fd.unwrap()
        });
        assert_eq!(config.cccr(), 0xF100);

        for (operation, cccr, test) in [
            (Operation::ListenOnly, 0x20, None),
            (Operation::Restricted, 0x04, None),
            (Operation::InternalLoopback, 0xA0, Some(0x10)),
            (Operation::ExternalLoopback, 0x80, Some(0x10)),
            (
                Operation::TransmitOutput(TransmitOutput::Dominant),
                0x80,
                Some(0x40),
            ),
        ] {
            let config = Config {
                operation,
                fd: None,
                retransmit: true,
                ..Config::DEFAULT
            };
            assert_eq!((config.cccr(), config.test()), (cccr, test));
        }
    }

    #[test]
    fn counters_are_encoded() {
        let mut config = Config::DEFAULT;
        assert_eq!((config.tscc(), config.tocc()), (0, 0xFFFF_0000));
        config.counter_bit_times = 16;
        config.timestamps = Timestamps::BitTimes;
        config.timeout = Some(Timeout {
            source: TimeoutSource::RxFifo1,
            period: 0x1234,
        });
        assert_eq!((config.tscc(), config.tocc()), (0x000F_0001, 0x1234_0007));
        config.timestamps = Timestamps::Clock { prescaler: 1 };
        assert_eq!(config.tscc(), 0x000F_0002);
    }

    /// `reason` is a part of the message.
    fn assert_refused(reason: &str, config: Config) {
        let error = std::panic::catch_unwind(|| config.validated()).expect_err(reason);
        let message = error.downcast_ref::<&str>().unwrap();
        assert!(message.contains(reason), "{message} instead of {reason}");
    }

    #[test]
    fn impossible_configurations_are_refused() {
        let default = Config::DEFAULT;
        let fifo = |elements| RxFifo::new(elements, DataSize::Bytes64);
        // Frames stored in a FIFO or buffer that does not exist
        assert_refused(
            "RX FIFO 0, which has no elements",
            Config {
                rx_fifo0: RxFifo::UNUSED,
                ..default
            },
        );
        assert_refused(
            "RX FIFO 1, which has no elements",
            Config {
                unmatched_extended: Unmatched::StoreInFifo1,
                ..default
            },
        );
        const TO_FIFO1: &[StandardFilter] = &[StandardFilter::exact(1, Action::StoreInFifo1)];
        assert_refused(
            "RX FIFO 1, which has no elements",
            Config {
                standard_filters: TO_FIFO1,
                ..default
            },
        );
        const TO_BUFFER: &[ExtendedFilter] = &[ExtendedFilter::to_buffer(1, 0)];
        assert_refused(
            "RX buffer that does not exist",
            Config {
                extended_filters: TO_BUFFER,
                ..default
            },
        );
        // Too large: 29 elements of 72 bytes
        assert_refused(
            "message RAM is too small",
            Config {
                rx_fifo0: fifo(27),
                ..default
            },
        );
        Config {
            rx_fifo0: fifo(26),
            ..default
        }
        .validated();
        assert_refused(
            "RX FIFO watermark",
            Config {
                rx_fifo0: RxFifo {
                    watermark: 6,
                    ..fifo(5)
                },
                ..default
            },
        );
        assert_refused(
            "at most 32 TX buffers",
            Config {
                tx_buffers: TxBuffers {
                    dedicated: 1,
                    shared: 32,
                    data_size: DataSize::Bytes8,
                    ..default.tx_buffers
                },
                ..default
            },
        );
        // Bit timing and counters out of range
        assert_refused(
            "bit timing",
            Config {
                timing: BitTiming {
                    jump_width: 17,
                    ..default.timing
                },
                ..default
            },
        );
        assert_refused(
            "bit timing",
            Config {
                timing: BitTiming::data(Clock::Mhz40, 2_000_000, 800).unwrap(),
                ..default
            },
        );
        assert_refused(
            "counter bit times",
            Config {
                counter_bit_times: 17,
                ..default
            },
        );
        // The watchdog output is not on the pin
        assert_refused(
            "needs GPO2",
            Config {
                watchdog: Some(Watchdog {
                    timeout: WatchdogTimeout::S3,
                    action: WatchdogAction::PulseGpo2,
                }),
                ..default
            },
        );
    }

    #[test]
    fn needed_interrupts_are_enabled() {
        use CanInterrupts as I;
        assert_eq!(Config::DEFAULT.enabled_interrupts().bits(), 0x0222_000D);
        let config = Config {
            rx_fifo1: RxFifo::new(1, DataSize::Bytes8),
            rx_buffers: RxBuffers {
                count: 1,
                data_size: DataSize::Bytes8,
            },
            tx_events: TxEvents {
                elements: 1,
                watermark: 0,
            },
            interrupts: I::TIMEOUT,
            ..Config::DEFAULT
        };
        assert_eq!(config.enabled_interrupts().bits(), 0x022E_90DD);
        assert_eq!(config.enabled_device_interrupts().bits(), 0x0069_0000);

        // Watermarks replace the interrupts for every element
        let config = Config {
            rx_fifo0: RxFifo {
                watermark: 2,
                ..RxFifo::new(4, DataSize::Bytes8)
            },
            rx_fifo1: RxFifo {
                watermark: 1,
                ..RxFifo::new(1, DataSize::Bytes8)
            },
            tx_events: TxEvents {
                elements: 2,
                watermark: 1,
            },
            timeout: Some(Timeout {
                source: TimeoutSource::RxFifo0,
                period: 1000,
            }),
            ..Config::DEFAULT
        };
        assert_eq!(config.enabled_interrupts().bits(), 0x0226_A0EE);
    }

    #[test]
    fn impossible_bit_timings_are_refused() {
        const CLOCK: Clock = Clock::Mhz40;
        assert_eq!(BitTiming::nominal(CLOCK, 2_000_000, 800), None);
        assert_eq!(BitTiming::nominal(CLOCK, 0, 800), None);
        assert_eq!(BitTiming::data(CLOCK, 10_000_000, 800), None);
        assert_eq!(BitTiming::data(CLOCK, 1_000_000, 1000), None);
        // The nominal segment after the sample point would have a single quantum
        assert_eq!(BitTiming::nominal(CLOCK, 1_000_000, 975), None);
    }

    /// The prescaler has to be 1 or 2 for it.
    #[test]
    fn slow_data_phase_has_no_delay_compensation() {
        let config = Config::DEFAULT
            .with_bit_rates(100_000, Some(100_000))
            .validated();
        let fd = config.fd.unwrap();
        assert!(fd.timing.prescaler > 2);
        assert_eq!(fd.delay_compensation, None);
        assert_eq!((config.dbtp() & 1 << 23, config.tdcr()), (0, 0));
        assert_ne!(Config::DEFAULT.dbtp() & 1 << 23, 0);
    }

    #[test]
    fn overwriting_and_the_spi_error_pin_are_encoded() {
        let mut config = Config::DEFAULT;
        assert_eq!(config.rxf0c() >> 31, 0);
        config.rx_fifo0.overwrite = true;
        assert_eq!(config.validated().rxf0c() >> 31, 1);

        // GPIO1_GPO_CONFIG in DS table 15
        assert_eq!(config.modes() >> 10 & 0b11, 0b01);
        config.pins.gpio1 = Gpio1::SpiError;
        assert_eq!(config.modes() >> 10 & 0b11, 0b00);
    }

    /// DS tables 15, 28, 29, 47, 35, 62 and 65.
    #[test]
    fn every_choice_has_the_code_of_the_datasheet() {
        let mut config = Config::DEFAULT;
        for (wake, code) in [
            (WakePin::Disabled, 0b00),
            (WakePin::Rising, 0b01),
            (WakePin::Falling, 0b10),
            (WakePin::BothEdges, 0b11),
        ] {
            config.pins.wake = wake;
            assert_eq!(config.modes() >> 30, code, "{wake:?}");
        }
        for (gpio1, function, direction) in [
            (Gpio1::SpiError, 0b00, 0b00),
            (Gpio1::CanLine1, 0b01, 0b00),
            (Gpio1::VoltageOrTemperature, 0b10, 0b00),
            (Gpio1::WatchdogInput, 0b00, 0b10),
        ] {
            config.pins.gpio1 = gpio1;
            let modes = config.modes();
            assert_eq!(modes >> 10 & 0b11, function, "{gpio1:?}");
            assert_eq!(modes >> 14 & 0b11, direction, "{gpio1:?}");
        }
        for (gpo2, code) in [
            (Gpo2::Unused, 0b00),
            (Gpo2::CanLine0, 0b01),
            (Gpo2::WatchdogOutput, 0b10),
            (Gpo2::Interrupt, 0b11),
        ] {
            config.pins.gpo2 = gpo2;
            assert_eq!(config.modes() >> 22 & 0b11, code, "{gpo2:?}");
        }
        assert_eq!(config.modes() & 1 << 3, 0);
        for (timeout, code) in [
            (WatchdogTimeout::Ms60, 0b00),
            (WatchdogTimeout::Ms600, 0b01),
            (WatchdogTimeout::S3, 0b10),
            (WatchdogTimeout::S6, 0b11),
        ] {
            for (action, action_code) in [
                (WatchdogAction::InterruptOnly, 0b00),
                (WatchdogAction::PulseInhibit, 0b01),
                (WatchdogAction::PulseGpo2, 0b10),
            ] {
                config.watchdog = Some(Watchdog { timeout, action });
                let modes = config.modes();
                assert_eq!(modes >> 28 & 0b11, code, "{timeout:?}");
                assert_eq!(modes >> 16 & 0b11, action_code, "{action:?}");
                assert_eq!(modes >> 3 & 1, 1);
            }
        }

        for (output, bits) in [
            (TransmitOutput::SamplePoint, 0b01 << 5),
            (TransmitOutput::Dominant, 0b10 << 5),
            (TransmitOutput::Recessive, 0b11 << 5),
        ] {
            config.operation = Operation::TransmitOutput(output);
            assert_eq!(config.test(), Some(bits), "{output:?}");
        }

        for (unmatched, code) in [
            (Unmatched::StoreInFifo0, 0b00),
            (Unmatched::StoreInFifo1, 0b01),
            (Unmatched::Reject, 0b10),
        ] {
            config.unmatched_standard = unmatched;
            config.unmatched_extended = Unmatched::StoreInFifo0;
            assert_eq!(config.gfc(), code << 4, "{unmatched:?}");
            config.unmatched_extended = unmatched;
            assert_eq!(config.gfc(), code << 4 | code << 2, "{unmatched:?}");
        }
        config = Config::DEFAULT;
        config.reject_remote_standard = true;
        assert_eq!(config.gfc(), 0b10);
        config.reject_remote_standard = false;
        config.reject_remote_extended = true;
        assert_eq!(config.gfc(), 0b01);

        for (source, code) in [
            (TimeoutSource::Continuous, 0b00),
            (TimeoutSource::TxEvents, 0b01),
            (TimeoutSource::RxFifo0, 0b10),
            (TimeoutSource::RxFifo1, 0b11),
        ] {
            config.timeout = Some(Timeout { source, period: 1 });
            assert_eq!(config.tocc(), 1 << 16 | code << 1 | 1, "{source:?}");
        }

        for (size, code, bytes) in [
            (DataSize::Bytes8, 0b000, 8),
            (DataSize::Bytes12, 0b001, 12),
            (DataSize::Bytes16, 0b010, 16),
            (DataSize::Bytes20, 0b011, 20),
            (DataSize::Bytes24, 0b100, 24),
            (DataSize::Bytes32, 0b101, 32),
            (DataSize::Bytes48, 0b110, 48),
            (DataSize::Bytes64, 0b111, 64),
        ] {
            let mut config = Config::DEFAULT;
            config.rx_fifo0.data_size = size;
            config.rx_fifo1.data_size = DataSize::Bytes8;
            config.rx_buffers.data_size = DataSize::Bytes8;
            assert_eq!(config.rxesc(), code);
            config.rx_fifo1.data_size = size;
            assert_eq!(config.rxesc(), code << 4 | code);
            config.rx_buffers.data_size = size;
            assert_eq!(config.rxesc(), code << 8 | code << 4 | code);
            assert_eq!((size as u32, size.bytes()), (code, bytes)); // TXESC has only this
            assert_eq!(size.element_bytes(), bytes as u16 + 8);
        }
    }

    /// DS 8.6.4.4 and 8.6.4.8: every field holds one less than its value.
    #[test]
    fn bit_timings_are_encoded() {
        let timing = |prescaler, before_sample, after_sample, jump_width| BitTiming {
            prescaler,
            before_sample,
            after_sample,
            jump_width,
        };
        let config = |nominal, data| Config {
            timing: nominal,
            fd: Some(Fd {
                delay_compensation: None,
                ..Fd::new(data)
            }),
            ..Config::DEFAULT
        };
        // The largest values
        let largest = config(timing(512, 256, 128, 128), timing(32, 32, 16, 16)).validated();
        assert_eq!(largest.nbtp(), 0xFFFF_FF7F);
        assert_eq!(largest.dbtp(), 0x001F_1FFF);
        // The reset values
        let reset = config(timing(1, 11, 4, 4), timing(1, 11, 4, 4));
        assert_eq!((reset.nbtp(), reset.dbtp()), (0x0600_0A03, 0x0000_0A33));
        // A different value in each field
        let mixed = config(timing(9, 20, 7, 3), timing(5, 6, 3, 2)).validated();
        assert_eq!((mixed.nbtp(), mixed.dbtp()), (0x0408_1306, 0x0004_0521));
        // Without CAN FD, the reset value
        let classic = Config { fd: None, ..mixed };
        assert_eq!((classic.dbtp(), classic.tdcr()), (0x0000_0A33, 0));

        let mut config = Config::DEFAULT;
        config.fd.as_mut().unwrap().delay_compensation = Some(DelayCompensation {
            offset: 0x7F,
            filter_window: 0x15,
        });
        assert_eq!(config.validated().tdcr(), 0x0000_7F15);
        assert_eq!(config.dbtp() >> 23, 1);
    }

    /// The segments that the bit timing registers can hold.
    #[test]
    fn calculated_timings_stay_within_the_limits() {
        for (rate, sample_point, expected) in [
            (1_000_000, 300, Some((1, 11, 28))),
            (1_000_000, 75, Some((1, 2, 37))),
            (1_000_000, 50, None), // A single quantum before the sample point
            (125_000, 803, Some((1, 256, 63))),
            (125_000, 806, Some((2, 128, 31))), // 257 before it
            (125_000, 600, Some((1, 191, 128))),
            (125_000, 597, Some((2, 95, 64))), // 129 after it
            (1_000_000, 950, Some((1, 37, 2))),
        ] {
            let timing = BitTiming::nominal(Clock::Mhz40, rate, sample_point);
            let segments = timing.map(|t| (t.prescaler, t.before_sample, t.after_sample));
            assert_eq!(segments, expected, "{rate} at {sample_point}");
        }
        // The data segments can have a single quantum
        let timing = BitTiming::data(Clock::Mhz40, 8_000_000, 400).unwrap();
        assert_eq!((timing.before_sample, timing.after_sample), (1, 3));
        let timing = BitTiming::data(Clock::Mhz40, 8_000_000, 800).unwrap();
        assert_eq!((timing.before_sample, timing.after_sample), (3, 1));
    }

    /// The second sample point is where the first one is in the bit, which is in clock periods (DS 8.6.4.16).
    #[test]
    fn delay_compensation_follows_the_sample_point() {
        let offset = |clock, rate| {
            let timing = BitTiming::data(clock, rate, 800).unwrap();
            Fd::new(timing).delay_compensation.map(|c| c.offset)
        };
        assert_eq!(offset(Clock::Mhz40, 2_000_000), Some(16)); // 80% of 20 clock periods
        assert_eq!(offset(Clock::Mhz40, 1_000_000), Some(32));
        assert_eq!(offset(Clock::Mhz20, 1_000_000), Some(16));
        assert_eq!(offset(Clock::Mhz40, 500_000), Some(64)); // The prescaler is 2
        assert_eq!(offset(Clock::Mhz40, 250_000), None); // 4
    }

    #[test]
    fn largest_and_smallest_values_are_accepted() {
        const STANDARD: &[StandardFilter] = &[StandardFilter::exact(1, Action::StoreInFifo0); 128];
        const EXTENDED: &[ExtendedFilter] = &[ExtendedFilter::exact(1, Action::StoreInFifo0); 64];
        let default = Config::DEFAULT;
        let small = |elements| RxFifo::new(elements, DataSize::Bytes8);
        let one_tx_buffer = TxBuffers {
            dedicated: 1,
            shared: 0,
            ..default.tx_buffers
        };
        // 128 * 4 + 64 * 8 + 14 * 72 + 16: exactly the 2 KB
        let config = Config {
            standard_filters: STANDARD,
            extended_filters: EXTENDED,
            rx_fifo0: RxFifo::new(13, DataSize::Bytes64),
            rx_fifo1: small(1),
            tx_buffers: one_tx_buffer,
            ..default
        }
        .validated();
        assert_eq!(config.layout().end, 2048);
        assert_eq!(
            (config.sidfc(), config.xidfc()),
            (128 << 16, 64 << 16 | 512)
        );

        let config = Config {
            rx_fifo0: RxFifo {
                watermark: 64,
                ..small(64)
            },
            rx_fifo1: small(0),
            rx_buffers: RxBuffers {
                count: 0,
                data_size: DataSize::Bytes8,
            },
            tx_events: TxEvents {
                elements: 32,
                watermark: 32,
            },
            tx_buffers: TxBuffers {
                dedicated: 16,
                shared: 16,
                order: TxOrder::Fifo,
                data_size: DataSize::Bytes8,
            },
            counter_bit_times: 16,
            timestamps: Timestamps::Clock { prescaler: 255 },
            ..default
        }
        .validated();
        assert_eq!(config.rxf0c(), 0x4040_0000);
        assert_eq!(config.txefc(), 0x2020_0400);
        assert_eq!(config.txbc(), 0x1010_0500);
        assert_eq!(config.tx_buffers.mask(), u32::MAX);
        assert_eq!(config.tx_buffers.shared_mask(), 0xFFFF_0000);

        Config {
            rx_fifo1: RxFifo {
                watermark: 64,
                ..small(64)
            },
            ..default
        }
        .validated();
        Config {
            rx_buffers: RxBuffers {
                count: 64,
                data_size: DataSize::Bytes8,
            },
            ..default
        }
        .validated();
    }

    #[test]
    fn values_beyond_the_limits_are_refused() {
        const STANDARD: &[StandardFilter] = &[StandardFilter::exact(1, Action::Reject); 129];
        const EXTENDED: &[ExtendedFilter] = &[ExtendedFilter::exact(1, Action::Reject); 65];
        let default = Config::DEFAULT;
        let small = |elements| RxFifo::new(elements, DataSize::Bytes8);
        let events = |elements, watermark| TxEvents {
            elements,
            watermark,
        };
        for (reason, config) in [
            (
                "128 standard filters",
                Config {
                    standard_filters: STANDARD,
                    ..default
                },
            ),
            (
                "64 extended filters",
                Config {
                    extended_filters: EXTENDED,
                    ..default
                },
            ),
            (
                "64 elements",
                Config {
                    rx_fifo0: small(65),
                    ..default
                },
            ),
            (
                "64 elements",
                Config {
                    rx_fifo1: small(65),
                    ..default
                },
            ),
            (
                "64 elements",
                Config {
                    rx_buffers: RxBuffers {
                        count: 65,
                        data_size: DataSize::Bytes8,
                    },
                    ..default
                },
            ),
            (
                "RX FIFO watermark",
                Config {
                    rx_fifo1: RxFifo {
                        watermark: 2,
                        ..small(1)
                    },
                    ..default
                },
            ),
            (
                "32 TX events",
                Config {
                    tx_events: events(33, 0),
                    ..default
                },
            ),
            (
                "TX event watermark",
                Config {
                    tx_events: events(2, 3),
                    ..default
                },
            ),
            (
                "extended ID mask",
                Config {
                    extended_id_mask: 0x2000_0000,
                    ..default
                },
            ),
            (
                "timestamp prescaler",
                Config {
                    timestamps: Timestamps::Clock { prescaler: 0 },
                    ..default
                },
            ),
            (
                "counter bit times",
                Config {
                    counter_bit_times: 0,
                    ..default
                },
            ),
            (
                "RX FIFO 0, which has no elements",
                Config {
                    rx_fifo0: small(0),
                    unmatched_standard: Unmatched::Reject,
                    ..default
                },
            ),
            (
                "RX FIFO 1, which has no elements",
                Config {
                    unmatched_standard: Unmatched::StoreInFifo1,
                    ..default
                },
            ),
        ] {
            assert_refused(reason, config);
        }

        for compensation in [(128, 0), (0, 128)] {
            let mut config = default;
            config.fd.as_mut().unwrap().delay_compensation = Some(DelayCompensation {
                offset: compensation.0,
                filter_window: compensation.1,
            });
            assert_refused("delay compensation", config);
        }
        for prescaler in 1..=4 {
            let mut config = default;
            let fd = config.fd.as_mut().unwrap();
            fd.timing.prescaler = prescaler;
            assert!(fd.delay_compensation.is_some());
            if prescaler <= 2 {
                config.validated();
            } else {
                assert_refused("data prescaler of 1 or 2", config);
            }
        }
    }

    /// The table in the documentation of [`BitTiming`].
    #[test]
    fn limits_of_the_bit_timings_are_checked() {
        let timing = |values: [u16; 4]| BitTiming {
            prescaler: values[0],
            before_sample: values[1],
            after_sample: values[2],
            jump_width: values[3],
        };
        let nominal = |values| Config {
            timing: timing(values),
            ..Config::DEFAULT
        };
        let data = |values| Config {
            fd: Some(Fd {
                delay_compensation: None,
                ..Fd::new(timing(values))
            }),
            ..Config::DEFAULT
        };
        for values in [[512, 256, 128, 128], [512, 2, 2, 1], [1, 256, 128, 1]] {
            nominal(values).validated();
        }
        for values in [
            [513, 100, 20, 20],
            [0, 100, 20, 20],
            [1, 257, 20, 20],
            [100, 1, 20, 20],
            [1, 100, 129, 20],
            [100, 100, 1, 1],
            [1, 100, 20, 21],
            [1, 100, 20, 0],
            [1, 20, 18, 1], // 1.03 Mbps
        ] {
            assert_refused("bit timing", nominal(values));
        }
        for values in [[32, 32, 16, 16], [32, 1, 1, 1], [1, 3, 1, 1]] {
            data(values).validated();
        }
        for values in [
            [33, 20, 8, 8],
            [0, 20, 8, 8],
            [1, 33, 8, 8],
            [10, 0, 8, 8],
            [1, 20, 17, 8],
            [10, 20, 0, 0],
            [1, 20, 8, 9],
            [1, 20, 8, 0],
        ] {
            assert_refused("data bit timing", data(values));
        }
    }

    /// With each number of shared buffers, after a dedicated one.
    #[test]
    fn buffers_that_interrupt_for_a_refill_are_chosen() {
        let mask = |order, shared| {
            let buffers = TxBuffers {
                dedicated: 1,
                shared,
                order,
                data_size: DataSize::Bytes8,
            };
            buffers.refill_mask()
        };
        for (shared, expected) in [
            (0, 0b0),
            (1, 0b10),
            (2, 0b110),
            (3, 0b1010),
            (4, 0b10100),
            (5, 0b10_0100),
        ] {
            assert_eq!(mask(TxOrder::Fifo, shared), expected, "{shared}");
        }
        assert_eq!(mask(TxOrder::Priority, 4), 0b11110);
    }

    #[test]
    fn interrupts_of_unused_memory_are_off() {
        use CanInterrupts as I;
        let config = Config {
            rx_fifo0: RxFifo::UNUSED,
            rx_fifo1: RxFifo::new(2, DataSize::Bytes8),
            unmatched_standard: Unmatched::StoreInFifo1,
            unmatched_extended: Unmatched::StoreInFifo1,
            ..Config::DEFAULT
        }
        .validated();
        assert_eq!(
            config.enabled_interrupts(),
            I::BUS_OFF
                | I::RAM_ERROR_UNCORRECTED
                | I::RAM_ACCESS_FAILURE
                | I::RX_FIFO1_NEW
                | I::RX_FIFO1_FULL
                | I::RX_FIFO1_LOST
        );

        // A listener cannot answer errors, so it reports them
        let config = Config {
            operation: Operation::ListenOnly,
            ..Config::DEFAULT
        };
        let errors = I::PROTOCOL_ERROR_ARBITRATION | I::PROTOCOL_ERROR_DATA;
        assert_eq!(config.enabled_interrupts().intersection(errors), errors);
        assert!(!Config::DEFAULT.enabled_interrupts().intersects(errors));
    }

    #[test]
    fn allowed_frames_depend_on_the_configuration() {
        use crate::Id;
        const ID: Id = Id::Standard(1);
        let config = Config {
            tx_buffers: TxBuffers {
                data_size: DataSize::Bytes12,
                ..Config::DEFAULT.tx_buffers
            },
            ..Config::DEFAULT
        };
        let classic = TxFrame::classic(ID, &[0; 8]).unwrap();
        let fd = |bytes, brs| TxFrame::fd(ID, &[0; 64][..bytes], brs).unwrap();
        assert!(config.allows(&classic) && config.allows(&fd(12, true)));
        assert!(!config.allows(&fd(13, true)));
        assert!(!config.allows(&classic.clone().with_event(0)));

        let without_fd = Config { fd: None, ..config };
        assert!(without_fd.allows(&classic) && !without_fd.allows(&fd(1, false)));
        let with_events = Config {
            tx_events: TxEvents {
                elements: 1,
                watermark: 0,
            },
            ..config
        };
        assert!(with_events.allows(&classic.with_event(0)));
    }
}

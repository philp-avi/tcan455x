//! Keeps the TCAN455x configured, on the bus when wanted, and serviced.

use core::{
    convert::Infallible,
    fmt::{self, Debug},
};

use embedded_hal::digital::OutputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};

use crate::{
    config::{Config, TimeoutSource},
    device::{DEFAULT_BUFFER_BYTES, Error, Mode, Tcan455x},
    flags::{CanInterrupts, DeviceInterrupts, SpiErrors},
    frame::{RxFrame, RxSource, TxEvent, TxFrame},
    logging::Hex,
};

/// How often the device mode and configuration are checked.
const SUPERVISE_INTERVAL_MS: u64 = 250;

/// Shortest gap between checks, also after a device fault. A persisting fault sets its flag again on every
/// service pass, so this bounds the work.
const SUPERVISE_MIN_INTERVAL_MS: u64 = 100;

/// A loss of configuration must be seen this many times in a row before the device is reset, so a single bad
/// read cannot reset a working device.
const CONFIG_LOSS_CONFIRMATIONS: u8 = 2;

/// Wait between failed configuration attempts: doubles from the first value up to the second.
const RECONFIG_BACKOFF_MIN_MS: u64 = 250;

const RECONFIG_BACKOFF_MAX_MS: u64 = 10_000;

/// While the device refuses normal mode, the request is repeated at most this often.
const MODE_RETRY_INTERVAL_MS: u64 = 1000;

/// Time off the bus after a bus-off. Keeps a node that keeps failing from disturbing the bus more than
/// about once a second.
const BUS_OFF_RECOVERY_DELAY_MS: u64 = 1000;

/// Service passes in one go while nINT stays low, so a stuck pin cannot starve other tasks.
pub(crate) const MAX_SERVICE_PASSES: usize = 8;

/// A recurring error or fault is logged again at most this often.
const LOG_REPEAT_MS: u64 = 5000;

/// The device may have left normal mode or lost its configuration (DS 8.4.6.1, 8.4.6.6, 8.4.6.7).
const FAULT_FLAGS: DeviceInterrupts = DeviceInterrupts::POWER_ON
    .union(DeviceInterrupts::UNDERVOLTAGE_VSUP)
    .union(DeviceInterrupts::UNDERVOLTAGE_VIO)
    .union(DeviceInterrupts::THERMAL_SHUTDOWN)
    .union(DeviceInterrupts::FAULT_SLEEP)
    .union(DeviceInterrupts::RAM_ERROR_UNCORRECTED)
    .union(DeviceInterrupts::WATCHDOG_TIMEOUT);

/// The flags of everything that is read from the device.
const ALL_SOURCES: CanInterrupts = RX_FIFO0_FLAGS
    .union(RX_FIFO1_FLAGS)
    .union(CanInterrupts::RX_BUFFER_NEW)
    .union(TX_EVENT_FLAGS);

const RX_FLAGS: CanInterrupts = RX_FIFO0_FLAGS
    .union(RX_FIFO1_FLAGS)
    .union(CanInterrupts::RX_BUFFER_NEW);

const RX_FIFO0_FLAGS: CanInterrupts = CanInterrupts::RX_FIFO0_NEW
    .union(CanInterrupts::RX_FIFO0_WATERMARK)
    .union(CanInterrupts::RX_FIFO0_FULL)
    .union(CanInterrupts::RX_FIFO0_LOST);

const RX_FIFO1_FLAGS: CanInterrupts = CanInterrupts::RX_FIFO1_NEW
    .union(CanInterrupts::RX_FIFO1_WATERMARK)
    .union(CanInterrupts::RX_FIFO1_FULL)
    .union(CanInterrupts::RX_FIFO1_LOST);

const TX_EVENT_FLAGS: CanInterrupts = CanInterrupts::TX_EVENT_NEW
    .union(CanInterrupts::TX_EVENT_WATERMARK)
    .union(CanInterrupts::TX_EVENT_FULL)
    .union(CanInterrupts::TX_EVENT_LOST);

/// Device flags that only say that the CAN controller has an interrupt.
const CONTROLLER_SUMMARY: DeviceInterrupts = DeviceInterrupts::CAN_CONTROLLER
    .union(DeviceInterrupts::GLOBAL_ERROR)
    .union(DeviceInterrupts::CAN_BUS_NORMAL);

/// What a read returns while the device does not drive the SPI data line. Not a set of flags to act on.
const NO_ANSWER: u32 = 0xFFFF_FFFF;

/// Something [`Controller::service`] reports.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Event<'a> {
    /// A frame was received.
    Received(&'a RxFrame),
    /// A frame made with [`TxFrame::with_event`] was sent.
    Sent(TxEvent),
    /// The CAN controller raised interrupts. They have been cleared, and handled as far as the driver needs.
    Interrupts(CanInterrupts),
    /// The device raised interrupts. They have been cleared, and handled as far as the driver needs. The SPI errors are
    /// set if [`DeviceInterrupts::SPI_ERROR`] is.
    DeviceInterrupts(DeviceInterrupts, SpiErrors),
    /// The device was woken from the sleep mode entered with [`Controller::sleep`]. It has been configured again
    /// and is in standby.
    Woken(WakeSource),
}

/// Why a [`Controller`] did not send a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SendError {
    /// The device is not on the bus, see [`Controller::is_on_bus`]. Frames are not accepted then, as they would be sent
    /// late.
    OffBus,
    /// The TX buffer, or every shared one, holds a frame that has not been sent.
    Full,
    /// The configuration never [allows](Config::allows) this frame.
    InvalidFrame,
    /// The configuration has no such TX buffer, or no shared ones.
    InvalidBuffer,
    /// Accessing the device failed. The error has been logged. Whether the frame is sent is not known.
    Device,
}

impl fmt::Display for SendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::OffBus => "not on the bus",
            Self::Full => "the TX buffers are in use",
            Self::InvalidFrame => "the configuration does not allow this frame",
            Self::InvalidBuffer => "no such TX buffer is configured",
            Self::Device => "accessing the device failed",
        })
    }
}

impl core::error::Error for SendError {}

/// What woke the device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WakeSource {
    /// Activity on the bus.
    Bus,
    /// The WAKE pin.
    WakePin,
    /// For example a power cycle.
    Other,
}

/// Keeps a [`Tcan455x`] configured, on the bus and serviced. All times are in milliseconds since power on.
/// [`blocking::Controller`](crate::blocking::Controller) is the version without async.
///
/// The futures can be dropped at any point, for example by a timeout. No received frame or TX event is lost or repeated,
/// except that a frame in an RX buffer, or in a FIFO with a single element, may be repeated. Call
/// [`service`](Self::service) again soon to finish what was interrupted.
///
/// ```
/// use core::convert::Infallible;
///
/// use embedded_hal::digital::{InputPin, OutputPin};
/// use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
/// use tcan455x::{Controller, Event, Tcan455x};
///
/// async fn run(
///     device: Tcan455x<impl SpiDevice, impl OutputPin<Error = Infallible>, impl DelayNs>,
///     mut interrupt: impl InputPin<Error = Infallible>,
///     mut timer: impl DelayNs,
///     now_ms: impl Fn() -> u64,
/// ) {
///     let mut controller = Controller::start(device, now_ms()).await;
///     controller.set_bus_wanted(true).await;
///     loop {
///         controller
///             .service(now_ms(), &mut || interrupt.is_low().unwrap(), &mut |event| {
///                 if let Event::Received(frame) = event {
///                     log::info!("{:?}: {:02X?}", frame.id, frame.data());
///                 }
///             })
///             .await;
///         // Better: wait for nINT, for at most 50 ms
///         timer.delay_ms(1).await;
///     }
/// }
/// ```
pub struct Controller<SPI, RST, D, const N: usize = DEFAULT_BUFFER_BYTES> {
    device: Tcan455x<SPI, RST, D, N>,

    /// The device held its configuration when last checked. While it does not, its registers are not serviced:
    /// an unpowered device returns meaningless reads, which would look like interrupts and received frames.
    configured: bool,
    /// The last configuration attempt succeeded.
    config_valid: bool,
    config_loss_count: u8,
    config_failures: u32,
    last_config_ms: u64,

    asleep: bool,
    bus_wanted: bool,
    /// In normal mode, also during bus-off.
    on_bus: bool,
    mode_refused: bool,
    last_mode_request_ms: u64,
    bus_off_since_ms: Option<u64>,

    /// Flags of FIFOs and buffers that are still to be read. The device does not raise them again.
    unread: CanInterrupts,
    /// How many more frames may be received. The others stay in the device, and in `unread`.
    pub(crate) room: usize,
    /// Return from `service` after reading once what is there, even if more has arrived. It is then in `unread`, or
    /// nINT is still asserted.
    pub(crate) one_round: bool,
    /// Woken, but not reported yet.
    woken: Option<WakeSource>,

    /// The time of the last call of [`service`](Self::service).
    now_ms: u64,
    fault_seen: bool,
    last_supervise_ms: u64,
    /// Check without waiting for the interval, to go on the bus.
    supervise_now: bool,
    last_faults: DeviceInterrupts,
    last_fault_log_ms: u64,
    last_error_log_ms: Option<u64>,
    last_lost_log_ms: Option<u64>,
}

impl<SPI, RST, D, const N: usize> Controller<SPI, RST, D, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
{
    /// Configure the device, leaving it in standby. A failure is not fatal: it may not be powered yet.
    /// [`service`](Self::service) keeps retrying.
    pub async fn start(device: Tcan455x<SPI, RST, D, N>, now_ms: u64) -> Self {
        let mut controller = Self::new(device, now_ms);
        controller.configured = controller.configure().await;
        controller
    }

    /// Without configuring the device yet.
    pub(crate) fn new(device: Tcan455x<SPI, RST, D, N>, now_ms: u64) -> Self {
        Self {
            device,
            configured: false,
            config_valid: false,
            config_loss_count: 0,
            config_failures: 0,
            last_config_ms: now_ms,
            asleep: false,
            bus_wanted: false,
            on_bus: false,
            mode_refused: false,
            last_mode_request_ms: 0,
            bus_off_since_ms: None,
            unread: CanInterrupts::NONE,
            room: usize::MAX,
            one_round: false,
            woken: None,
            fault_seen: false,
            now_ms,
            last_supervise_ms: now_ms,
            supervise_now: false,
            last_faults: DeviceInterrupts::NONE,
            last_fault_log_ms: 0,
            last_error_log_ms: None,
            last_lost_log_ms: None,
        }
    }

    pub(crate) async fn ensure_started(&mut self, now_ms: u64) {
        self.now_ms = now_ms;
        if !self.config_valid && self.config_failures == 0 && !self.asleep {
            self.configured = self.configure().await;
        }
    }

    pub(crate) fn into_device(self) -> Tcan455x<SPI, RST, D, N> {
        self.device
    }

    /// Whether `service` has something to receive once there is room.
    pub(crate) fn has_unread(&self) -> bool {
        self.configured && self.unread.intersects(RX_FLAGS)
    }

    /// Send frames from this source while there is room for them. The caller checks them with [`Config::allows`].
    /// Returns whether all shared TX buffers are in use, or whether that is unknown after an error.
    pub(crate) async fn queue_from(
        &mut self,
        next_frame: &mut impl FnMut() -> Option<TxFrame>,
    ) -> bool {
        let result = self.device.queue_from(next_frame).await;
        self.check("queue frames", result)
            .is_none_or(|queued| queued.is_full)
    }

    /// Whether the device held its configuration when it was last checked.
    pub fn is_configured(&self) -> bool {
        self.configured
    }

    /// Whether frames can be sent: when last checked, the device was configured, in normal mode and not bus-off.
    ///
    /// After a bus-off this is false until the recovery starts, about a second later. The device then still waits for the
    /// bus to be idle 129 times before it sends anything (DS 8.6.4.15).
    pub fn is_on_bus(&self) -> bool {
        self.configured && self.on_bus && self.bus_off_since_ms.is_none()
    }

    /// Allow the device into normal mode, or take it back to standby. In standby it neither transmits nor
    /// acknowledges anything. The next call of [`service`](Self::service) goes on the bus, see
    /// [`is_on_bus`](Self::is_on_bus).
    pub async fn set_bus_wanted(&mut self, wanted: bool) {
        self.supervise_now |= wanted && !self.bus_wanted;
        self.bus_wanted = wanted;
        if !wanted && self.on_bus {
            // If this fails, the next check does it
            self.leave_bus().await;
        }
    }

    async fn leave_bus(&mut self) {
        self.on_bus = false;
        let result = match self.device.cancel_transmissions().await {
            Ok(_) => self.device.set_mode(Mode::Standby).await,
            Err(error) => Err(error),
        };
        if self.check("enter standby", result).is_some() {
            info!("TCAN455x is off the bus");
        }
    }

    /// Put the device in sleep mode until it is woken by the bus, the WAKE pin or [`wake`](Self::wake). Returns
    /// whether that succeeded. After waking, the device stays in standby until
    /// [`set_bus_wanted`](Self::set_bus_wanted). That also goes for a failed attempt, after which
    /// [`service`](Self::service) configures the device again.
    ///
    /// While other nodes are sending, the next frame wakes the device again at once. This still returns true, and the next
    /// call of [`service`](Self::service) reports [`Event::Woken`].
    ///
    /// If the device is not configured, this returns false without doing or logging anything.
    pub async fn sleep(&mut self) -> bool {
        if !self.configured {
            return false;
        }
        self.bus_wanted = false;
        self.on_bus = false;
        // It has to be configured again in any case: also after a failure, as its interrupts may be off
        self.configured = false;
        self.config_valid = false;
        let result = self.device.sleep().await;
        self.asleep = self.check("enter sleep mode", result).is_some();
        if self.asleep {
            info!("TCAN455x is asleep");
        }
        self.asleep
    }

    /// Whether [`sleep`](Self::sleep) put the device to sleep and [`service`](Self::service) has not noticed a wake-up
    /// since.
    pub fn is_asleep(&self) -> bool {
        self.asleep
    }

    /// End sleep mode by resetting and configuring the device. Does nothing if it is not [asleep](Self::is_asleep).
    ///
    /// This does not cause an [`Event::Woken`]. If configuring fails, [`service`](Self::service) keeps retrying.
    pub async fn wake(&mut self) {
        if self.asleep {
            self.asleep = false;
            self.configured = self.configure().await;
        }
    }

    /// Change the configuration. Returns whether the device accepted it. It goes back on the bus if that is wanted. If it
    /// failed, [`service`](Self::service) keeps retrying with the new configuration.
    ///
    /// # Panics
    ///
    /// If the configuration is not possible, see [`Config::validated`].
    pub async fn reconfigure(&mut self, config: Config) -> bool {
        self.device.set_config(config);
        self.asleep = false;
        self.on_bus = false;
        self.configured = self.configure().await;
        self.configured
    }

    /// Reset the watchdog timer, if it is configured. The first time starts it, also after a reconfiguration. The
    /// driver never does this itself, as that would not show that the application is still working. Does nothing while
    /// the device is not configured.
    pub async fn feed_watchdog(&mut self) {
        if self.configured && self.device.config().watchdog.is_some() {
            let result = self.device.feed_watchdog().await;
            self.check("reset the watchdog", result);
        }
    }

    /// The register-level driver, for status, counters, cancellation and tests.
    ///
    /// The controller does not notice what is done with it, so do not use these methods:
    /// - [`set_mode`](Tcan455x::set_mode): use [`set_bus_wanted`](Self::set_bus_wanted).
    /// - [`sleep`](Tcan455x::sleep): use the controller's [`sleep`](Self::sleep).
    /// - [`set_config`](Tcan455x::set_config), [`configure`](Tcan455x::configure) and
    ///   [`software_reset`](Tcan455x::software_reset): use [`reconfigure`](Self::reconfigure).
    /// - [`take_interrupts`](Tcan455x::take_interrupts) and
    ///   [`take_device_interrupts`](Tcan455x::take_device_interrupts): the controller would miss the flags that these
    ///   clear. [`service`](Self::service) reports them as [`Event`]s.
    pub fn device(&mut self) -> &mut Tcan455x<SPI, RST, D, N> {
        &mut self.device
    }

    /// Send a frame from the given TX buffer, see [`Tcan455x::transmit`].
    ///
    /// If the buffer's previous frame is still waiting to be sent, this returns [`SendError::Full`] and drops that one,
    /// so that the buffer is soon free for a newer one.
    pub async fn transmit(&mut self, buffer: u8, frame: &TxFrame) -> Result<(), SendError> {
        if !self.is_on_bus() {
            return Err(SendError::OffBus);
        }
        let mut result = self.device.transmit(buffer, frame).await;
        if matches!(result, Err(Error::TxPending)) {
            result = match self.device.cancel(buffer).await {
                Ok(()) => Err(Error::TxPending),
                Err(error) => Err(error),
            };
        }
        self.check_sent(result)
    }

    /// Send a frame from the next free shared TX buffer, whose index is returned.
    pub async fn queue(&mut self, frame: &TxFrame) -> Result<u8, SendError> {
        if !self.is_on_bus() {
            return Err(SendError::OffBus);
        }
        let result = self.device.queue(frame).await;
        self.check_sent(result)
    }

    /// Send as many of these frames as there are free shared TX buffers, see [`Tcan455x::queue_all`]. Returns how many
    /// that are, which may be none. If one of them is an [`InvalidFrame`](SendError::InvalidFrame), none is sent.
    pub async fn queue_all(&mut self, frames: &[TxFrame]) -> Result<usize, SendError> {
        if !self.is_on_bus() {
            return Err(SendError::OffBus);
        }
        let result = self.device.queue_all(frames).await;
        self.check_sent(result)
    }

    /// Only an error of the device is logged. The others are for the application to handle.
    fn check_sent<T>(&mut self, result: Result<T, Error<SPI::Error>>) -> Result<T, SendError> {
        match result {
            Err(Error::TxPending | Error::TxFull) => Err(SendError::Full),
            Err(Error::InvalidFrame) => Err(SendError::InvalidFrame),
            Err(Error::InvalidBuffer) => Err(SendError::InvalidBuffer),
            result => self.check("send", result).ok_or(SendError::Device),
        }
    }

    /// Do everything that is due. Call this when nINT is asserted and at least every 100 ms.
    ///
    /// - `now_ms` is the current time, from the same clock as for [`start`](Self::start).
    /// - `interrupt_asserted` returns whether nINT is asserted, which is when the pin is **low**. It is called several
    ///   times.
    /// - `on_event` is called for everything that happened, before this returns. Keep it short, as frames may be lost
    ///   if it takes long.
    ///
    /// Returns false if waiting for nINT is pointless until the next periodic call, because the device is not
    /// configured or its interrupt is stuck. In sleep mode nINT signals the wake-up.
    pub async fn service(
        &mut self,
        now_ms: u64,
        interrupt_asserted: &mut impl FnMut() -> bool,
        on_event: &mut impl FnMut(Event<'_>),
    ) -> bool {
        self.now_ms = now_ms;
        if self.asleep {
            self.check_for_wake_up(interrupt_asserted()).await;
            self.report_wake_up(on_event);
            return !interrupt_asserted();
        }
        self.report_wake_up(on_event);
        self.supervise_if_due(on_event).await;
        if !self.configured {
            return false;
        }
        self.recover_from_bus_off_if_due().await;

        // While frames keep coming, nINT may stay asserted without being stuck
        let mut busy = false;
        let passes = if self.one_round {
            1
        } else {
            MAX_SERVICE_PASSES
        };
        for _ in 0..passes {
            // Flags that an interrupted call has cleared no longer assert it
            let asserted = interrupt_asserted() || self.device.has_untaken_flags();
            let waits_for_room = self.room == 0 && self.unread.without(RX_FLAGS).is_empty();
            let is_done = self.unread.is_empty() || waits_for_room;
            if !self.configured || is_done && !asserted {
                break;
            }
            // An interrupt that arrives while reading is a new one
            busy = self.read_unread(on_event).await > 0 || !asserted;
            if asserted {
                busy |= self.service_interrupts(interrupt_asserted, on_event).await;
            }
        }

        // Act on a device fault straight away, subject to the minimum interval
        if self.fault_seen {
            self.supervise_if_due(on_event).await;
        }
        self.configured && (busy || !interrupt_asserted())
    }

    async fn check_for_wake_up(&mut self, interrupt_asserted: bool) {
        if !interrupt_asserted
            && self.now_ms.saturating_sub(self.last_supervise_ms) < SUPERVISE_INTERVAL_MS
        {
            return;
        }
        self.last_supervise_ms = self.now_ms;
        let result = self.device.is_responding().await;
        if self.check("read the device ID", result) != Some(true) {
            return;
        }

        let result = self.device.take_device_interrupts().await;
        let Some((flags, _)) = self.check("read the wake-up source", result) else {
            return;
        };
        let source = if flags.intersects(DeviceInterrupts::CAN_WAKE) {
            WakeSource::Bus
        } else if flags.intersects(DeviceInterrupts::LOCAL_WAKE) {
            WakeSource::WakePin
        } else {
            WakeSource::Other
        };
        info!("TCAN455x woke up ({:?})", source);
        self.asleep = false;
        self.woken = Some(source);
        self.configured = self.configure().await;
    }

    fn report_wake_up(&mut self, on_event: &mut impl FnMut(Event<'_>)) {
        if let Some(source) = self.woken.take() {
            on_event(Event::Woken(source));
        }
    }

    async fn supervise_if_due(&mut self, on_event: &mut impl FnMut(Event<'_>)) {
        let interval = if self.fault_seen {
            SUPERVISE_MIN_INTERVAL_MS
        } else {
            SUPERVISE_INTERVAL_MS
        };
        if !self.supervise_now && self.now_ms.saturating_sub(self.last_supervise_ms) < interval {
            return;
        }
        self.fault_seen = false;
        self.on_bus = false;

        self.configured = self.supervise_configuration().await;
        if self.configured {
            self.supervise_mode(on_event).await;
        }
        // Not if it had to be configured again, without success
        if self.configured {
            self.supervise_controller().await;
            // A FIFO left full, for example after a failed read, raises no further new-message interrupt
            self.unread = ALL_SOURCES;
            self.read_unread(on_event).await;
            self.keep_awake().await;
        }
        // Only now, so that this is repeated if it was interrupted
        self.last_supervise_ms = self.now_ms;
        self.supervise_now = false;
    }

    /// Reconfigure the device if it lost its configuration. Returns whether it is configured.
    async fn supervise_configuration(&mut self) -> bool {
        if self.config_valid {
            let result = self.device.is_configured().await;
            let mut is_configured = self.check("read the bit timing", result);
            // Without this, a single bad read would stop reception until the next check
            if is_configured != Some(true) {
                let result = self.device.is_configured().await;
                is_configured = self.check("read the bit timing", result);
            }
            match is_configured {
                Some(true) => {
                    self.config_loss_count = 0;
                    return true;
                }
                Some(false) => self.config_loss_count += 1,
                None => return false,
            }
            if self.config_loss_count < CONFIG_LOSS_CONFIRMATIONS {
                return false;
            }
            warn!("TCAN455x lost its configuration, reconfiguring");
        } else {
            let doublings = self.config_failures.saturating_sub(1).min(16);
            let backoff = (RECONFIG_BACKOFF_MIN_MS << doublings).min(RECONFIG_BACKOFF_MAX_MS);
            if self.now_ms.saturating_sub(self.last_config_ms) < backoff {
                return false;
            }
        }
        self.configure().await
    }

    async fn configure(&mut self) -> bool {
        self.last_config_ms = self.now_ms;
        self.config_loss_count = 0;
        // Not known until this is finished, which it may not be
        self.configured = false;
        self.config_valid = false;
        self.unread = CanInterrupts::NONE;
        let result = self.device.configure().await;
        self.config_valid = result.is_ok();

        match result {
            Ok(()) => {
                info!("TCAN455x configured, in standby");
                self.supervise_now = self.bus_wanted;
                self.config_failures = 0;
                self.bus_off_since_ms = None;
            }
            Err(error) => {
                // Retries fail the same way until the cause is gone, so only the first is logged
                if self.config_failures == 0 {
                    match error {
                        Error::NotResponding(id) => warn!(
                            "TCAN455x not responding (device ID {}), is 12 V applied? Retrying",
                            Hex(id)
                        ),
                        error => warn!("TCAN455x configuration failed ({}), retrying", Hex(&error)),
                    }
                }
                self.config_failures = self.config_failures.saturating_add(1);
            }
        }
        self.config_valid
    }

    /// With the fail-safe on, the device goes to sleep if the silent flag stays set (DS 8.4.5). Clearing it shows
    /// that the microcontroller is running. It is not set again before there has been traffic.
    async fn keep_awake(&mut self) {
        if self.device.config().fail_safe {
            let result = self
                .device
                .clear_device_interrupts(DeviceInterrupts::CAN_SILENT.bits())
                .await;
            self.check("clear the silent flag", result);
        }
    }

    /// Keep the device in normal mode while the bus is wanted, and otherwise in standby.
    async fn supervise_mode(&mut self, on_event: &mut impl FnMut(Event<'_>)) {
        let result = self.device.mode().await;
        let mut mode = self.check("read the device mode", result);
        // Without this, a single failure would stop sending until the next check
        if mode.is_none() {
            let result = self.device.mode().await;
            mode = self.check("read the device mode", result);
        }
        match mode {
            Some(Mode::Normal) if self.bus_wanted => {
                self.on_bus = true;
                return;
            }
            Some(Mode::Normal) => return self.leave_bus().await,
            Some(Mode::Sleep) => {
                // After a fault, and still configured if the bus was not silent yet. Only a reset or a wake-up ends
                // this. Read twice, so a single bad read cannot reset a working device.
                let result = self.device.mode().await;
                if self.check("read the device mode", result) != Some(Mode::Sleep) {
                    return;
                }
                warn!("TCAN455x went to sleep by itself, reconfiguring");
                self.configured = self.configure().await;
            }
            Some(Mode::Standby) => {}
            None => return,
        }
        if !self.configured || !self.bus_wanted {
            return;
        }
        if self.mode_refused
            && self.now_ms.saturating_sub(self.last_mode_request_ms) < MODE_RETRY_INTERVAL_MS
        {
            return;
        }
        self.last_mode_request_ms = self.now_ms;

        // Frames left pending would be sent on the return to normal mode (DS 8.4.6.7.3), and the device does
        // not leave standby after an undervoltage until the flags are cleared (DS 8.4.1)
        let result = self.device.cancel_transmissions().await;
        let is_ready = self.check("prepare for normal mode", result).is_some()
            && self.service_device_interrupts(on_event).await;
        if !is_ready || !self.configured {
            return;
        }

        match self.device.set_mode(Mode::Normal).await {
            Ok(()) => {
                info!("TCAN455x is on the bus");
                self.on_bus = true;
                self.mode_refused = false;
            }
            Err(error) => {
                if !self.mode_refused {
                    warn!(
                        "TCAN455x cannot enter normal mode yet ({}), retrying",
                        Hex(&error)
                    );
                }
                self.mode_refused = true;
            }
        }
    }

    /// Restart the CAN controller if it stopped or restricted itself while the device is in normal mode.
    async fn supervise_controller(&mut self) {
        if !self.on_bus || self.bus_off_since_ms.is_some() {
            return;
        }
        let result = self.device.leave_restricted_operation().await;
        if self.check("leave restricted operation", result) == Some(true) {
            warn!("CAN controller had stopped transmitting, allowing it again");
        }
        let result = self.device.is_stopped().await;
        if self.check("read CCCR", result) != Some(true) {
            return;
        }
        let result = self.device.protocol_status().await;
        match self.check("read the bus-off status", result) {
            Some(status) if status.bus_off => self.bus_off(),
            Some(_) => {
                warn!("CAN controller stopped, restarting it");
                self.restart().await;
            }
            None => {}
        }
    }

    fn bus_off(&mut self) {
        if self.bus_off_since_ms.is_none() {
            error!(
                "CAN bus off, recovery starts in {} ms",
                BUS_OFF_RECOVERY_DELAY_MS
            );
            self.bus_off_since_ms = Some(self.now_ms);
        }
    }

    async fn recover_from_bus_off_if_due(&mut self) {
        if let Some(since) = self.bus_off_since_ms
            && self.now_ms.saturating_sub(since) >= BUS_OFF_RECOVERY_DELAY_MS
            && self.restart().await
        {
            warn!("Bus-off recovery started, waiting for the bus to be idle");
            self.bus_off_since_ms = None;
        }
    }

    /// Restart the CAN controller, dropping frames that would now be sent late. A failure is retried.
    async fn restart(&mut self) -> bool {
        let result = match self.device.cancel_transmissions().await {
            Ok(_) => self.device.restart().await,
            Err(error) => Err(error),
        };
        self.check("restart the CAN controller", result).is_some()
    }

    /// Returns whether there was anything that shows that nINT is not stuck.
    async fn service_interrupts(
        &mut self,
        interrupt_asserted: &mut impl FnMut() -> bool,
        on_event: &mut impl FnMut(Event<'_>),
    ) -> bool {
        let mut busy = false;
        let result = self.device.take_interrupts().await;
        // With the flags of the CAN controller cleared, those of the device are what is left. Reading them only
        // then saves two transactions for each interrupt.
        let is_from_device = interrupt_asserted() || self.device.has_untaken_flags();
        if let Some(flags) = self.check("read the CAN interrupts", result) {
            busy = self.handle_can_interrupts(flags, on_event).await;
        }
        if is_from_device {
            self.service_device_interrupts(on_event).await;
        }
        busy
    }

    /// Clear, report and handle the device interrupts. Returns whether that succeeded.
    async fn service_device_interrupts(&mut self, on_event: &mut impl FnMut(Event<'_>)) -> bool {
        let result = self.device.take_device_interrupts().await;
        let Some((flags, spi_errors)) = self.check("read the device interrupts", result) else {
            return false;
        };
        if self.is_no_answer(flags.bits()) {
            return false;
        }
        self.handle_device_interrupts(flags, spi_errors);
        if !flags.without(CONTROLLER_SUMMARY).is_empty() {
            on_event(Event::DeviceInterrupts(flags, spi_errors));
        }
        true
    }

    /// Whether the flags show that the device did not answer. It is then checked soon.
    fn is_no_answer(&mut self, flags: u32) -> bool {
        let no_answer = flags == NO_ANSWER;
        self.fault_seen |= no_answer;
        no_answer
    }

    /// Returns whether there were frames, sent or received, or TX events.
    async fn handle_can_interrupts(
        &mut self,
        flags: CanInterrupts,
        on_event: &mut impl FnMut(Event<'_>),
    ) -> bool {
        use CanInterrupts as I;

        debug!("CAN interrupts: {:?}", flags);
        if flags.is_empty() || self.is_no_answer(flags.bits()) {
            return false;
        }
        self.unread = self.unread | flags.intersection(ALL_SOURCES);
        if flags.intersects(I::TIMEOUT) {
            self.unread = self.unread
                | match self.device.config().timeout.map(|timeout| timeout.source) {
                    Some(TimeoutSource::RxFifo0) => I::RX_FIFO0_NEW,
                    Some(TimeoutSource::RxFifo1) => I::RX_FIFO1_NEW,
                    Some(TimeoutSource::TxEvents) => I::TX_EVENT_NEW,
                    Some(TimeoutSource::Continuous) | None => I::NONE,
                };
        }
        on_event(Event::Interrupts(flags));

        if flags.intersects(I::RAM_ERROR_UNCORRECTED) {
            self.memory_corrupted();
            return false; // Received frames may be corrupted too
        }
        if flags.intersects(I::RX_FIFO0_LOST | I::RX_FIFO1_LOST) {
            // Not every time, as logging may take so long that more are lost
            if self
                .last_lost_log_ms
                .is_none_or(|last| self.now_ms.saturating_sub(last) >= LOG_REPEAT_MS)
            {
                self.last_lost_log_ms = Some(self.now_ms);
                warn!("CAN frames lost: RX FIFO full");
            }
        }
        // Received frames that wait for room are not counted as read, but did raise the interrupt
        let raised = flags.intersects(I::TX_COMPLETE | I::TIMEOUT | ALL_SOURCES);
        let busy = self.read_unread(on_event).await > 0 || raised;

        // Set on entering and on leaving bus-off
        if flags.intersects(I::BUS_OFF) {
            let result = self.device.protocol_status().await;
            match self.check("read the bus-off status", result) {
                Some(status) if status.bus_off => self.bus_off(),
                Some(_) => info!("CAN bus-off cleared, back on the bus"),
                None => {}
            }
        }

        // Always enabled in listen-only mode, to verify the bit timings
        if flags.intersects(I::PROTOCOL_ERROR_ARBITRATION | I::PROTOCOL_ERROR_DATA) {
            let result = self.device.protocol_status().await;
            if let Some(status) = self.check("read the error codes", result) {
                warn!(
                    "CAN protocol error: {:?}, data phase: {:?}",
                    status.last_error, status.last_data_error
                );
            }
        }

        // The controller may have restricted itself
        if flags.intersects(I::RAM_ACCESS_FAILURE) {
            self.fault_seen = true;
        }

        for (flag, message) in [
            (I::ERROR_WARNING, "CAN error warning"),
            (I::ERROR_PASSIVE, "CAN error passive"),
            (I::RAM_ACCESS_FAILURE, "CAN message RAM access failure"),
            (I::RAM_WATCHDOG, "CAN message RAM watchdog timeout"),
            (
                I::RAM_ERROR_CORRECTED,
                "Corrected bit error in the CAN message RAM",
            ),
            (I::TX_EVENT_LOST, "CAN TX event lost: FIFO full"),
        ] {
            if flags.intersects(flag) {
                warn!("{}", message);
            }
        }
        busy
    }

    /// The message RAM holds a word with an uncorrectable error, possibly an ID filter. Restarting the CAN
    /// controller would only hit it again, so have the device reconfigured, which rewrites all of the RAM.
    fn memory_corrupted(&mut self) {
        // Reported by both the CAN controller and the device
        if self.config_valid {
            error!("TCAN455x: uncorrectable message RAM error, reconfiguring");
        }
        self.config_valid = false;
        self.configured = false;
        self.on_bus = false;
        self.fault_seen = true;
    }

    fn handle_device_interrupts(&mut self, flags: DeviceInterrupts, spi_errors: SpiErrors) {
        use DeviceInterrupts as I;

        if flags.intersects(I::RAM_ERROR_UNCORRECTED) {
            self.memory_corrupted();
        }
        if flags.intersects(FAULT_FLAGS) {
            self.fault_seen = true;
        }

        // A persisting fault is flagged again on every pass, so the same set is only logged now and then
        let faults = flags.intersection(FAULT_FLAGS | I::SPI_ERROR | I::CAN_STUCK_DOMINANT);
        if faults.is_empty()
            || faults == self.last_faults
                && self.now_ms.saturating_sub(self.last_fault_log_ms) < LOG_REPEAT_MS
        {
            return;
        }
        self.last_faults = faults;
        self.last_fault_log_ms = self.now_ms;

        if faults.intersects(I::SPI_ERROR) {
            warn!("TCAN455x: SPI communication error ({:?})", spi_errors);
        }
        for (flag, message) in [
            (I::WATCHDOG_TIMEOUT, "watchdog timeout"),
            (
                I::THERMAL_SHUTDOWN,
                "thermal shutdown, transceiver off until it cools down",
            ),
            (I::UNDERVOLTAGE_VSUP, "undervoltage on VSUP or VCCOUT"),
            (I::UNDERVOLTAGE_VIO, "undervoltage on VIO"),
            (I::FAULT_SLEEP, "entered sleep mode because of a fault"),
            (I::POWER_ON, "reset (power on)"),
            (I::CAN_STUCK_DOMINANT, "the bus is stuck dominant"),
        ] {
            if faults.intersects(flag) {
                warn!("TCAN455x: {}", message);
            }
        }
    }

    /// Read everything from the FIFOs and buffers in [`unread`](Self::unread), as far as they are configured. Returns
    /// how many frames and TX events there were.
    ///
    /// A failed read is repeated once, as what stays in a FIFO with a watermark does not raise the interrupt again.
    /// If that fails too, the rest is left for the next interrupt or check.
    async fn read_unread(&mut self, on_event: &mut impl FnMut(Event<'_>)) -> usize {
        let config = *self.device.config();
        let mut count = 0;
        for (source, elements, flags) in [
            (RxSource::Fifo0, config.rx_fifo0.elements, RX_FIFO0_FLAGS),
            (RxSource::Fifo1, config.rx_fifo1.elements, RX_FIFO1_FLAGS),
        ] {
            if elements > 0 && self.unread.intersects(flags) {
                let received = self.receive(source, on_event).await;
                count += received;
                // Without a watermark, every frame that is left raises an interrupt
                let has_watermark = flags.intersects(self.watermark_flags());
                let is_left = self.one_round && has_watermark && received > 0;
                if received >= 2 * usize::from(elements) || self.room == 0 || is_left {
                    continue; // There may be more, without another interrupt
                }
            }
            self.unread = self.unread.without(flags);
        }

        if config.rx_buffers.count > 0 && self.unread.intersects(CanInterrupts::RX_BUFFER_NEW) {
            let result = self.device.new_rx_buffers().await;
            let new = self.check("read the new data flags", result);
            for index in 0..config.rx_buffers.count {
                if new.unwrap_or(0) & 1 << index != 0 && self.room > 0 {
                    let source = RxSource::Buffer(index);
                    count += self.receive(source, on_event).await;
                }
            }
        }
        if self.room > 0 {
            self.unread = self.unread.without(CanInterrupts::RX_BUFFER_NEW);
        }

        if config.tx_events.elements > 0 && self.unread.intersects(TX_EVENT_FLAGS) {
            for _ in 0..2 {
                let result = self
                    .device
                    .take_tx_events(&mut |event| on_event(Event::Sent(event)))
                    .await;
                if let Some(taken) = self.check("read the TX event FIFO", result) {
                    count += taken;
                    break;
                }
            }
        }
        self.unread = self.unread.without(TX_EVENT_FLAGS);
        count
    }

    async fn receive(&mut self, source: RxSource, on_event: &mut impl FnMut(Event<'_>)) -> usize {
        for _ in 0..2 {
            if self.room == 0 {
                break;
            }
            let room = &mut self.room;
            let limit = *room;
            // Counted one by one, as this may be interrupted
            let mut on_frame = |frame: &RxFrame| {
                if limit != usize::MAX {
                    *room -= 1;
                }
                on_event(Event::Received(frame));
            };
            let result = self
                .device
                .receive_up_to(limit, !self.one_round, source, &mut on_frame)
                .await;
            if let Some(count) = self.check("receive", result) {
                return count;
            }
        }
        0
    }

    /// The flags of the RX FIFOs that have a watermark.
    fn watermark_flags(&self) -> CanInterrupts {
        let config = self.device.config();
        let mut flags = CanInterrupts::NONE;
        if config.rx_fifo0.watermark > 0 {
            flags = flags | CanInterrupts::RX_FIFO0_WATERMARK;
        }
        if config.rx_fifo1.watermark > 0 {
            flags = flags | CanInterrupts::RX_FIFO1_WATERMARK;
        }
        flags
    }

    /// Unwrap a result, logging an error at most every [`LOG_REPEAT_MS`].
    fn check<T, E: Debug>(&mut self, what: &str, result: Result<T, E>) -> Option<T> {
        match result {
            Ok(value) => Some(value),
            Err(error) => {
                if self
                    .last_error_log_ms
                    .is_none_or(|last| self.now_ms.saturating_sub(last) >= LOG_REPEAT_MS)
                {
                    self.last_error_log_ms = Some(self.now_ms);
                    error!("TCAN455x: failed to {}: {}", what, Hex(&error));
                }
                None
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::{vec, vec::Vec};

    use super::*;
    use crate::{
        blocking::Controller,
        config::{
            DataSize, Operation, RxBuffers, RxFifo, Timeout, TxBuffers, TxEvents, Unmatched,
            Watchdog, WatchdogAction, WatchdogTimeout,
        },
        filter::{Action, StandardFilter},
        frame::Id,
        regs,
        sim::{BusFrame, CONFIG, Sim, SimDelay, SimReset, SimSpi, poll_times},
        status::TxStatus,
    };

    const ID: Id = Id::Standard(0x700);

    fn frame(byte: u8) -> TxFrame {
        TxFrame::classic(ID, &[byte; 8]).unwrap()
    }

    struct Bench {
        sim: Sim,
        controller: Controller<SimSpi, SimReset, SimDelay>,
        now_ms: u64,
        frames: Vec<(Id, Vec<u8>)>,
        sent: Vec<TxEvent>,
        interrupts: CanInterrupts,
        device_interrupts: DeviceInterrupts,
        woken: Vec<WakeSource>,
    }

    impl Bench {
        fn new(sim: Sim) -> Self {
            Self::with_config(sim, CONFIG)
        }

        fn with_config(sim: Sim, config: Config) -> Self {
            Self {
                controller: Controller::start(sim.driver_with(config), 0),
                sim,
                now_ms: 0,
                frames: vec![],
                sent: vec![],
                interrupts: CanInterrupts::NONE,
                device_interrupts: DeviceInterrupts::NONE,
                woken: vec![],
            }
        }

        fn on_bus() -> Self {
            Self::on_bus_with(CONFIG)
        }

        fn on_bus_with(config: Config) -> Self {
            let mut bench = Self::with_config(Sim::new(), config);
            bench.controller.set_bus_wanted(true);
            bench.run(250);
            assert!(bench.controller.is_on_bus());
            bench
        }

        /// Service every 10 ms for the given time.
        fn run(&mut self, ms: u64) {
            for _ in 0..ms / 10 {
                self.now_ms += 10;
                self.sim.pass_time(10);
                self.service();
            }
        }

        /// Until a regular check has just been done.
        fn run_to_check(&mut self) {
            let before = self.sim.traffic();
            let deadline = self.now_ms + 1000;
            while self.sim.traffic() == before {
                assert!(self.now_ms < deadline, "no check");
                self.run(10);
            }
        }

        /// The times at which the controller accesses the device by itself, when called every millisecond.
        fn access_times(&mut self, ms: u64) -> Vec<u64> {
            let start = self.now_ms;
            let mut times = vec![];
            for _ in 0..ms {
                self.now_ms += 1;
                let before = self.sim.traffic();
                self.service();
                if self.sim.traffic() != before {
                    times.push(self.now_ms - start);
                }
            }
            times
        }

        fn service(&mut self) -> bool {
            let sim = self.sim.clone();
            self.controller.service(
                self.now_ms,
                &mut || sim.interrupt_asserted(),
                &mut |event| match event {
                    Event::Received(frame) => self.frames.push((frame.id, frame.data().to_vec())),
                    Event::Sent(event) => self.sent.push(event),
                    Event::Interrupts(flags) => self.interrupts = self.interrupts | flags,
                    Event::DeviceInterrupts(flags, _) => {
                        self.device_interrupts = self.device_interrupts | flags;
                    }
                    Event::Woken(source) => self.woken.push(source),
                },
            )
        }

        fn mode(&self) -> Mode {
            self.sim.driver().mode().unwrap()
        }
    }

    #[test]
    fn stays_in_standby_until_the_bus_is_wanted() {
        let mut bench = Bench::new(Sim::new());
        assert!(bench.controller.is_configured());
        bench.run(5000);
        assert_eq!(bench.mode(), Mode::Standby);
        assert_eq!(
            bench.controller.transmit(0, &frame(0)),
            Err(SendError::OffBus)
        );

        bench.controller.set_bus_wanted(true);
        bench.run(250);
        assert_eq!(bench.mode(), Mode::Normal);
        assert!(bench.controller.transmit(0, &frame(7)).is_ok());
        assert_eq!(bench.sim.sent(), [BusFrame::classic(ID, &[7; 8])]);
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn frames_are_delivered_in_order() {
        let mut bench = Bench::on_bus();
        bench.sim.receive(0x708, &[1, 2, 3]);
        bench.sim.receive(0x758, &[4]);
        assert!(bench.service());
        assert_eq!(
            bench.frames,
            [
                (Id::Standard(0x708), vec![1, 2, 3]),
                (Id::Standard(0x758), vec![4])
            ]
        );
    }

    #[test]
    fn unpowered_device_is_retried_with_back_off_until_it_answers() {
        for level in [0x00, 0xFF] {
            let sim = Sim::new();
            sim.set_unpowered(Some(level));
            let mut bench = Bench::new(sim);
            bench.controller.set_bus_wanted(true);
            assert!(!bench.service());
            bench.run(60_000);
            assert!(!bench.controller.is_configured());
            assert!(bench.frames.is_empty());
            // 0, 0.25, 0.75, 1.75, 3.75, 7.75, 15.75 s, then every 10 s
            assert_eq!(bench.sim.resets(), 11);

            bench.sim.set_unpowered(None);
            bench.run(10_250);
            assert!(bench.controller.is_configured() && bench.controller.is_on_bus());
        }
    }

    #[test]
    fn lost_configuration_is_restored() {
        let mut bench = Bench::on_bus();
        bench.sim.power_cycle();
        bench.run(1000);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 2);
        assert_eq!(bench.sim.reg(regs::NBTP), CONFIG.nbtp());
    }

    #[test]
    fn one_bad_read_does_not_reset_the_device() {
        let mut bench = Bench::on_bus();
        bench.now_ms += 250;
        bench.sim.set_stuck_output(Some(0xFF));
        bench.service();
        assert!(!bench.controller.is_on_bus());
        bench.sim.set_stuck_output(None);
        bench.run(500);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn returns_to_the_bus_after_an_undervoltage() {
        let mut bench = Bench::on_bus();
        bench.sim.undervoltage();
        bench.run(200);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.mode(), Mode::Normal);
        assert_eq!(bench.sim.resets(), 1);
    }

    /// DS 8.4.6.7.2: the CAN controller loses its configuration, and the device goes to sleep if it takes long.
    #[test]
    fn returns_to_the_bus_after_an_undervoltage_of_vio() {
        for duration in [20, 200, 1000, 10_000] {
            let mut bench = Bench::on_bus();
            bench.sim.set_vio_low(true);
            bench.run(duration);
            bench.sim.set_vio_low(false);
            if bench.sim.is_asleep() {
                // The microcontroller cannot know that, but the reset ends it
                assert!(duration >= 1000);
            }
            bench.run(RECONFIG_BACKOFF_MAX_MS + 250);
            assert!(bench.controller.is_on_bus(), "{duration} ms");
            assert_eq!(bench.sim.reg(regs::NBTP), CONFIG.nbtp());
            bench.sim.receive(0x708, &[1]);
            bench.service();
            assert_eq!(bench.frames, [(Id::Standard(0x708), vec![1])]);
        }
    }

    /// DS 8.4.6.6: standby for at least 300 ms, with the configuration kept.
    #[test]
    fn returns_to_the_bus_after_a_thermal_shutdown() {
        let mut bench = Bench::on_bus();
        bench.sim.set_bus_busy(true);
        bench.controller.queue(&frame(1)).unwrap();
        bench.sim.set_hot(true);
        bench.sim.set_hot(false);
        bench.run(SUPERVISE_MIN_INTERVAL_MS);
        assert!(!bench.controller.is_on_bus());
        let flag = DeviceInterrupts::THERMAL_SHUTDOWN;
        assert!(bench.device_interrupts.intersects(flag));

        bench.run(1500);
        assert!(bench.controller.is_on_bus());
        bench.sim.set_bus_busy(false);
        assert!(bench.sim.sent().is_empty()); // It would have been late
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn refused_mode_is_requested_about_once_a_second() {
        let mut bench = Bench::new(Sim::new());
        bench.sim.set_hot(true);
        bench.controller.set_bus_wanted(true);
        bench.run(10);
        assert!(!bench.controller.is_on_bus());
        bench.sim.set_hot(false);
        bench.run(MODE_RETRY_INTERVAL_MS - 10);
        assert!(!bench.controller.is_on_bus());
        bench.run(10 + SUPERVISE_INTERVAL_MS); // Including the time until the next regular check
        assert!(bench.controller.is_on_bus());
    }

    /// The bus is not entered before the message RAM is written again.
    #[test]
    fn device_with_corrupted_memory_does_not_go_on_the_bus() {
        let mut bench = Bench::new(Sim::new());
        bench.sim.ecc_error();
        bench.controller.set_bus_wanted(true);
        bench.service();
        assert_eq!(bench.mode(), Mode::Standby);
        assert!(!bench.controller.is_configured());
        bench.run(500);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 2);
    }

    /// The device only flags an error when it reads the word (DS table 19, ECCERR). So a frame with an error in itself
    /// has been delivered by then, but no other.
    #[test]
    fn frame_with_a_memory_error_is_delivered_before_the_error_is_known() {
        let mut bench = Bench::on_bus();
        bench.run_to_check();
        bench.sim.receive(0x708, &[0, 0, 0, 0]);
        let first_data_word = regs::MRAM + CONFIG.layout().rx_fifo0 + 8;
        bench.sim.corrupt_memory(first_data_word);
        let flag = DeviceInterrupts::RAM_ERROR_UNCORRECTED.bits();
        assert_eq!(bench.sim.reg(regs::DEV_IR) & flag, 0);
        bench.service();
        assert_eq!(bench.frames, [(Id::Standard(0x708), vec![3, 0, 0, 0])]);
        assert!(!bench.controller.is_configured());

        bench.sim.receive(0x708, &[1]);
        bench.run(500);
        assert!(bench.controller.is_on_bus());
        assert_eq!((bench.sim.resets(), bench.frames.len()), (2, 1));
        bench.sim.receive(0x708, &[2]);
        bench.service();
        assert_eq!(bench.frames[1], (Id::Standard(0x708), vec![2]));
    }

    /// If the error is known already.
    #[test]
    fn frames_in_corrupted_memory_are_not_delivered() {
        let mut bench = Bench::on_bus();
        bench.run_to_check();
        bench.sim.receive(0x708, &[1]);
        bench.sim.corrupt_memory(regs::MRAM); // The first ID filter
        bench.sim.receive(0x708, &[2]);
        bench.run(1000);
        assert!(bench.controller.is_on_bus());
        assert!(bench.frames.is_empty());
    }

    #[test]
    fn refused_normal_mode_is_retried() {
        let mut bench = Bench::new(Sim::new());
        bench.sim.set_hot(true);
        bench.controller.set_bus_wanted(true);
        bench.run(3000);
        assert!(!bench.controller.is_on_bus());
        bench.sim.set_hot(false);
        bench.run(1250);
        assert!(bench.controller.is_on_bus());
    }

    #[test]
    fn bus_off_recovers_after_a_second_without_sending_stale_frames() {
        let mut bench = Bench::on_bus();
        bench.sim.set_bus_busy(true);
        bench.controller.transmit(0, &frame(1)).unwrap(); // Stuck behind the bus-off
        bench.sim.bus_off();
        bench.run(10);
        assert!(!bench.controller.is_on_bus());
        let result = bench.controller.queue(&frame(2));
        assert_eq!(result, Err(SendError::OffBus));

        bench.run(900);
        assert!(!bench.controller.is_on_bus());
        bench.sim.set_bus_busy(false);
        assert_ne!(bench.sim.reg(regs::CCCR) & regs::cccr::INIT, 0);
        bench.run(200);
        assert_eq!(bench.sim.reg(regs::CCCR) & regs::cccr::INIT, 0);
        assert!(bench.sim.sent().is_empty());
        assert_eq!(bench.sim.reg(regs::TXBRP), 0);
        assert!(bench.controller.is_on_bus());
        bench.controller.queue(&frame(3)).unwrap();
        assert_eq!(bench.sim.sent().len(), 1);
    }

    #[test]
    fn bus_off_is_noticed_without_its_interrupt() {
        let mut bench = Bench::on_bus();
        bench.sim.bus_off();
        bench.sim.set_reg(regs::IR, 0);
        bench.run(SUPERVISE_INTERVAL_MS);
        assert!(!bench.controller.is_on_bus());
        bench.run(BUS_OFF_RECOVERY_DELAY_MS - SUPERVISE_INTERVAL_MS);
        assert!(!bench.controller.is_on_bus());
        bench.run(SUPERVISE_INTERVAL_MS);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 1);
    }

    /// Unlike after a bus-off, there is no reason to wait.
    #[test]
    fn stopped_controller_is_restarted_at_once() {
        let mut bench = Bench::on_bus();
        let control = bench.sim.reg(regs::CCCR);
        bench.sim.set_reg(regs::CCCR, control | regs::cccr::INIT);
        bench.run(SUPERVISE_INTERVAL_MS);
        assert_eq!(bench.sim.reg(regs::CCCR), control);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn spi_error_is_cleared_and_releases_the_interrupt() {
        let mut bench = Bench::on_bus();
        bench.sim.spi_error();
        assert!(bench.sim.interrupt_asserted());

        assert!(bench.service());
        assert!(!bench.sim.interrupt_asserted());
        assert_eq!(bench.sim.reg(regs::SPI_STATUS), 0);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn corrupted_message_ram_is_rewritten() {
        let mut bench = Bench::on_bus();
        bench.run(1000);
        bench.sim.corrupt_memory(regs::MRAM); // The first ID filter
        bench.sim.receive(0x708, &[1]); // Lost: the filter cannot be read
        assert!(bench.sim.interrupt_asserted());

        bench.run(500);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 2);
        assert!(bench.frames.is_empty());

        bench.sim.receive(0x708, &[2]);
        assert!(bench.service());
        assert_eq!(bench.frames, [(Id::Standard(0x708), vec![2])]);
        bench.run(5000);
        assert_eq!(bench.sim.resets(), 2);
    }

    #[test]
    fn device_ecc_error_alone_reconfigures_the_device() {
        let mut bench = Bench::on_bus();
        bench.run(1000);
        bench.sim.ecc_error();
        bench.run(500);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 2);
    }

    #[test]
    fn persisting_memory_error_does_not_cause_constant_resets() {
        let mut bench = Bench::on_bus();
        for _ in 0..100 {
            bench.sim.ecc_error();
            bench.run(10);
        }
        // One second at no more than one reset per RECONFIG_BACKOFF_MIN_MS, besides the first
        assert!(bench.sim.resets() <= 1 + 1000 / RECONFIG_BACKOFF_MIN_MS as usize + 1);
    }

    #[test]
    fn restricted_operation_after_a_memory_access_failure_is_left() {
        let mut bench = Bench::on_bus();
        bench.sim.ram_access_failure();
        assert!(bench.controller.transmit(0, &frame(1)).is_ok());
        assert!(bench.sim.sent().is_empty());

        bench.run(200);
        assert_eq!(bench.sim.reg(regs::CCCR) & regs::cccr::ASM, 0);
        bench.controller.transmit(1, &frame(2)).unwrap();
        assert_eq!(bench.sim.sent(), [BusFrame::classic(ID, &[2; 8])]);
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn configured_restricted_operation_is_kept() {
        let mut bench = Bench::on_bus_with(Config {
            operation: Operation::Restricted,
            ..CONFIG
        });
        bench.run(1000);
        assert_ne!(bench.sim.reg(regs::CCCR) & regs::cccr::ASM, 0);
    }

    const EVERYTHING: Config = Config {
        standard_filters: &[
            StandardFilter::exact(0x708, Action::StoreInFifo0),
            StandardFilter::exact(0x758, Action::HighPriorityInFifo1),
            StandardFilter::to_buffer(0x123, 1),
        ],
        rx_fifo1: RxFifo::new(3, DataSize::Bytes8),
        rx_buffers: RxBuffers {
            count: 2,
            data_size: DataSize::Bytes8,
        },
        tx_events: TxEvents {
            elements: 4,
            watermark: 0,
        },
        interrupts: CanInterrupts::HIGH_PRIORITY,
        ..CONFIG
    }
    .validated();

    #[test]
    fn everything_received_and_sent_is_reported() {
        let mut bench = Bench::on_bus_with(EVERYTHING);
        for (id, data) in [(0x123, 1), (0x758, 2), (0x708, 3)] {
            bench.sim.receive(id, &[data]);
        }
        bench.controller.queue(&frame(0).with_event(42)).unwrap();
        assert!(bench.service());
        assert_eq!(
            bench.frames,
            [
                (Id::Standard(0x708), vec![3]),
                (Id::Standard(0x758), vec![2]),
                (Id::Standard(0x123), vec![1])
            ]
        );
        assert_eq!(bench.sent.len(), 1);
        assert_eq!((bench.sent[0].id, bench.sent[0].marker), (ID, 42));
        assert!(bench.interrupts.intersects(CanInterrupts::HIGH_PRIORITY));
    }

    #[test]
    fn full_queue_is_not_an_error() {
        let mut bench = Bench::on_bus();
        bench.sim.set_bus_busy(true);
        assert!(bench.controller.queue(&frame(1)).is_ok());
        assert!(bench.controller.queue(&frame(2)).is_ok());
        assert_eq!(bench.controller.queue(&frame(3)), Err(SendError::Full));
        bench.sim.set_bus_busy(false);
        assert!(bench.controller.queue(&frame(3)).is_ok());
        assert_eq!(bench.sim.sent().len(), 3);
    }

    #[test]
    fn leaves_the_bus_when_it_is_not_wanted() {
        let mut bench = Bench::on_bus();
        bench.controller.set_bus_wanted(false);
        assert_eq!(bench.mode(), Mode::Standby);
        bench.run(1000);
        assert_eq!(bench.mode(), Mode::Standby);
        assert_eq!(bench.controller.queue(&frame(1)), Err(SendError::OffBus));
        bench.controller.set_bus_wanted(true);
        bench.run(250);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn asking_for_the_same_again_changes_nothing() {
        for wanted in [true, false] {
            let mut bench = Bench::on_bus();
            bench.controller.set_bus_wanted(wanted);
            let before = bench.sim.traffic();
            bench.controller.set_bus_wanted(wanted);
            bench.service();
            assert_eq!(bench.controller.is_on_bus(), wanted);
            assert_eq!(bench.sim.traffic(), before);
        }
    }

    #[test]
    fn failure_to_leave_the_bus_is_retried() {
        let mut bench = Bench::on_bus();
        bench.sim.set_disconnected(true);
        bench.controller.set_bus_wanted(false);
        bench.sim.set_disconnected(false);
        assert_eq!(bench.mode(), Mode::Normal);
        bench.run(500);
        assert_eq!(bench.mode(), Mode::Standby);
    }

    #[test]
    fn stays_asleep_until_woken_and_reports_why() {
        for (by_bus, source) in [(true, WakeSource::Bus), (false, WakeSource::WakePin)] {
            let mut bench = Bench::on_bus();
            assert!(bench.controller.sleep());
            // Sleeping is not mistaken for a lost configuration, which would be repaired with a reset
            bench.run(60_000);
            assert!(bench.sim.is_asleep() && bench.controller.is_asleep());
            assert!(!bench.controller.is_on_bus());
            assert!(bench.service()); // nINT signals the wake-up

            bench.sim.wake(by_bus);
            assert!(bench.sim.interrupt_asserted());
            bench.service();
            assert_eq!(bench.woken, [source]);
            assert!(bench.controller.is_configured() && !bench.controller.is_asleep());
            bench.run(1000);
            assert_eq!(bench.mode(), Mode::Standby);

            bench.controller.set_bus_wanted(true);
            bench.run(250);
            assert!(bench.controller.is_on_bus());
        }
    }

    /// As happens while other nodes are sending.
    #[test]
    fn being_woken_while_falling_asleep_is_reported() {
        for (by_bus, source) in [(true, WakeSource::Bus), (false, WakeSource::WakePin)] {
            let mut bench = Bench::on_bus();
            bench.sim.set_wake_at_once(by_bus);
            assert!(bench.controller.sleep());
            assert!(bench.controller.is_asleep() && bench.woken.is_empty());

            bench.service();
            assert!(bench.controller.is_configured() && !bench.controller.is_asleep());
            bench.run(1000);
            assert_eq!(bench.woken, [source]);
            assert_eq!(bench.mode(), Mode::Standby);

            bench.controller.set_bus_wanted(true);
            bench.service();
            assert!(bench.controller.is_on_bus());
        }
    }

    #[test]
    fn wake_up_is_noticed_without_its_interrupt() {
        let mut bench = Bench::on_bus();
        assert!(bench.controller.sleep());
        bench.sim.wake(true);
        let mut woken_after = None;
        for ms in 0..1000 {
            bench.now_ms += 1;
            bench
                .controller
                .service(bench.now_ms, &mut || false, &mut |event| {
                    assert!(matches!(event, Event::Woken(WakeSource::Bus)));
                    woken_after = Some(ms);
                });
        }
        assert!(woken_after.unwrap() < SUPERVISE_INTERVAL_MS);
        assert!(bench.controller.is_configured());
    }

    /// DS 8.4.2: the device goes back to sleep if nothing is done after a wake-up.
    #[test]
    fn device_that_fell_asleep_again_can_be_woken() {
        let mut bench = Bench::on_bus();
        assert!(bench.controller.sleep());
        bench.sim.wake(true);
        bench.sim.pass_time(10 * 60_000);
        assert!(bench.sim.is_asleep());
        bench.run(1000);
        assert!(bench.controller.is_asleep() && bench.woken.is_empty());

        bench.sim.wake(true);
        bench.run(10);
        assert_eq!(bench.woken, [WakeSource::Bus]);
        assert!(bench.controller.is_configured());
    }

    #[test]
    fn application_can_end_sleep() {
        let mut bench = Bench::on_bus();
        assert!(bench.controller.sleep());
        bench.controller.wake();
        assert!(!bench.sim.is_asleep() && bench.controller.is_configured());
        assert!(bench.woken.is_empty());
    }

    /// It answers for a while if the bus has not been silent (DS figure 17).
    #[test]
    fn recovers_if_the_device_goes_to_sleep_by_itself() {
        for (wanted, silent) in [(true, false), (false, false), (true, true), (false, true)] {
            let mut bench = Bench::on_bus();
            bench.run(if silent { 1200 } else { 0 });
            bench.controller.set_bus_wanted(wanted);
            bench.sim.fall_asleep();
            assert_eq!(bench.sim.is_asleep(), silent);
            bench.run(if silent { 500 } else { 300 }); // Lost registers are read twice
            assert!(bench.controller.is_configured());
            assert_eq!(bench.controller.is_on_bus(), wanted);
            let mode = if wanted { Mode::Normal } else { Mode::Standby };
            assert_eq!(bench.mode(), mode);
        }
    }

    #[test]
    fn goes_on_the_bus_with_the_next_call() {
        let mut bench = Bench::new(Sim::new());
        bench.controller.set_bus_wanted(true);
        bench.service();
        assert!(bench.controller.is_on_bus());

        assert!(bench.controller.reconfigure(EVERYTHING));
        bench.service();
        assert!(bench.controller.is_on_bus());
    }

    #[test]
    fn the_reason_for_not_sending_is_returned() {
        let mut bench = Bench::on_bus();
        let frame = TxFrame::classic(ID, &[1]).unwrap();
        let with_event = frame.clone().with_event(1); // There is no FIFO for it
        let controller = &mut bench.controller;
        let error = SendError::InvalidFrame;
        assert_eq!(controller.queue(&with_event), Err(error));
        assert_eq!(controller.transmit(0, &with_event), Err(error));
        assert_eq!(controller.queue_all(&[with_event]), Err(error));
        assert_eq!(
            controller.transmit(32, &frame),
            Err(SendError::InvalidBuffer)
        );
        let frames = [frame];
        assert_eq!(controller.queue_all(&frames), Ok(1));
        bench.sim.set_unpowered(Some(0xFF));
        assert!(bench.controller.queue(&frames[0]).is_err());
        bench.controller.set_bus_wanted(false);
        let result = bench.controller.queue_all(&frames);
        assert_eq!(result, Err(SendError::OffBus));
    }

    /// Whether the interrupt or the periodic check comes first.
    #[test]
    fn faults_are_always_reported() {
        for delay in (0..300).step_by(10) {
            let mut bench = Bench::on_bus();
            bench.run(delay);
            bench.sim.undervoltage();
            bench.run(300);
            let flag = DeviceInterrupts::UNDERVOLTAGE_VSUP;
            assert!(bench.device_interrupts.intersects(flag), "{delay} ms");
            assert!(bench.controller.is_on_bus());
        }
    }

    #[test]
    fn interrupted_service_is_finished_by_the_next_call() {
        for polls in 0..40 {
            let sim = Sim::new();
            let start = crate::Controller::start(sim.async_driver(CONFIG), 0);
            let mut controller = poll_times(start, usize::MAX).unwrap();
            poll_times(controller.set_bus_wanted(true), usize::MAX);
            let mut received = 0;
            let mut on_event = |event: Event<'_>| {
                received += u32::from(matches!(event, Event::Received(_)));
            };
            let mut asserted = || sim.interrupt_asserted();
            let service = controller.service(0, &mut asserted, &mut on_event);
            poll_times(service, usize::MAX).unwrap();

            sim.receive(0x708, &[1]);
            for polls in [polls, usize::MAX] {
                let service = controller.service(10, &mut asserted, &mut on_event);
                poll_times(service, polls);
            }
            assert_eq!(received, 1, "{polls} polls");
        }
    }

    #[test]
    fn time_may_go_back() {
        let mut bench = Bench::on_bus();
        bench.run(1000);
        bench.sim.receive(0x708, &[1]);
        bench.now_ms -= 900;
        bench.service();
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.frames.len(), 1);
    }

    #[test]
    fn late_frame_is_dropped_without_the_others() {
        let mut bench = Bench::on_bus_with(Config {
            tx_buffers: TxBuffers {
                dedicated: 2,
                ..CONFIG.tx_buffers
            },
            ..CONFIG
        });
        bench.sim.set_bus_busy(true);
        let frame = TxFrame::classic(ID, &[1]).unwrap();
        for buffer in [0, 1] {
            assert!(bench.controller.transmit(buffer, &frame).is_ok());
        }
        assert_eq!(bench.controller.transmit(0, &frame), Err(SendError::Full));
        let mut device = bench.controller.device();
        assert_eq!(device.tx_status(0), Ok(TxStatus::NotSent));
        assert_eq!(device.tx_status(1), Ok(TxStatus::Pending));
    }

    #[test]
    fn new_configuration_takes_effect() {
        let mut bench = Bench::on_bus();
        assert!(bench.controller.reconfigure(EVERYTHING));
        bench.run(250);
        assert!(bench.controller.is_on_bus());
        assert_eq!(bench.sim.reg(regs::RXF1C), EVERYTHING.rxf1c());
    }

    #[test]
    fn watchdog_is_only_fed_by_the_application() {
        let mut bench = Bench::on_bus_with(Config {
            watchdog: Some(Watchdog {
                timeout: WatchdogTimeout::Ms600,
                action: WatchdogAction::PulseInhibit,
            }),
            ..CONFIG
        });
        bench.run(5000);
        assert_eq!(bench.sim.watchdog_feeds(), 0);
        bench.controller.feed_watchdog();
        assert_eq!(bench.sim.watchdog_feeds(), 1);

        bench.run(800);
        assert!(bench.controller.is_on_bus());
        assert!(
            bench
                .device_interrupts
                .intersects(DeviceInterrupts::WATCHDOG_TIMEOUT)
        );
        assert_eq!((bench.sim.watchdog_feeds(), bench.sim.resets()), (1, 1));

        // Without a watchdog there is nothing to feed
        let mut bench = Bench::on_bus();
        bench.controller.feed_watchdog();
        assert_eq!(bench.sim.watchdog_feeds(), 0);
    }

    #[test]
    fn fail_safe_is_held_off_while_the_driver_runs() {
        for fail_safe in [true, false] {
            let mut bench = Bench::on_bus_with(Config {
                fail_safe,
                ..CONFIG
            });
            bench.run(1200);
            let silent = bench.sim.reg(regs::DEV_IR) & DeviceInterrupts::CAN_SILENT.bits() != 0;
            assert_eq!(silent, !fail_safe);
        }
    }

    /// DS 8.4.5: the device goes to sleep if the silent flag persists for up to 6 minutes. Calling `service` as rarely
    /// as allowed prevents that. As the flag is only set once per silence, a hang later in the same one goes unnoticed.
    #[test]
    fn fail_safe_acts_if_the_microcontroller_hangs_before_the_silence() {
        for traffic_before_hang in [true, false] {
            let mut bench = Bench::on_bus_with(Config {
                fail_safe: true,
                ..CONFIG
            });
            for _ in 0..10 * 60 * 10 {
                bench.now_ms += 100;
                bench.sim.pass_time(100);
                bench.service();
                assert!(bench.controller.is_on_bus());
            }
            assert_eq!(bench.sim.resets(), 1);

            if traffic_before_hang {
                bench.sim.receive(0x700, &[]);
            }
            bench.sim.pass_time(10 * 60_000);
            assert_eq!(bench.sim.is_asleep(), traffic_before_hang);
            bench.run(1000);
            assert!(bench.controller.is_on_bus());
            assert_eq!(bench.sim.resets(), 1 + usize::from(traffic_before_hang));
        }
    }

    /// Nothing else is done if there is nothing to do, and nothing takes long.
    #[test]
    fn device_is_checked_four_times_a_second() {
        for state in 0..3 {
            let mut bench = Bench::on_bus();
            if state == 1 {
                bench.controller.set_bus_wanted(false);
            } else if state == 2 {
                assert!(bench.controller.sleep());
            }
            bench.run_to_check();
            let start_us = bench.sim.now_us();
            assert_eq!(bench.access_times(1000), [250, 500, 750, 1000]);
            assert!(bench.sim.now_us() - start_us < 4 * 1000, "state {state}");
        }
    }

    #[test]
    fn attempts_to_configure_have_doubling_pauses() {
        let sim = Sim::new();
        sim.set_unpowered(Some(0xFF));
        let mut bench = Bench::new(sim);
        assert_eq!(bench.access_times(4000), [250, 750, 1750, 3750]);
    }

    #[test]
    fn lost_configuration_is_confirmed_before_the_reset() {
        let mut bench = Bench::on_bus();
        bench.sim.set_reg(regs::NBTP, 0x0600_0A03); // Its value after a reset
        for resets in [1, 2] {
            bench.now_ms += SUPERVISE_INTERVAL_MS;
            bench.service();
            assert_eq!(bench.sim.resets(), resets);
            assert_eq!(bench.controller.is_configured(), resets == 2);
        }
    }

    #[test]
    fn missing_answer_is_checked_soon() {
        let mut bench = Bench::on_bus();
        bench.run_to_check();
        bench.sim.set_unpowered(Some(0xFF));
        bench
            .controller
            .service(bench.now_ms, &mut || true, &mut |_| {});
        assert!(bench.controller.is_on_bus());
        bench.now_ms += SUPERVISE_MIN_INTERVAL_MS;
        bench.service();
        assert!(!bench.controller.is_on_bus());
    }

    #[test]
    fn continuous_sending_is_not_taken_for_a_stuck_interrupt() {
        let mut bench = Bench::on_bus_with(Config {
            tx_buffers: TxBuffers {
                dedicated: 0,
                shared: 32,
                data_size: DataSize::Bytes8,
                ..CONFIG.tx_buffers
            },
            interrupts: CanInterrupts::TX_COMPLETE,
            ..CONFIG
        });
        bench.sim.set_bus_busy(true);
        let frames = vec![frame(0); 32];
        assert_eq!(bench.controller.queue_all(&frames), Ok(32));
        let sim = bench.sim.clone();
        // Each frame is followed by the next while its interrupt is handled
        let wait_for_interrupt = bench.controller.service(
            bench.now_ms,
            &mut || {
                sim.send_frames(1);
                sim.interrupt_asserted()
            },
            &mut |_| {},
        );
        assert!(wait_for_interrupt && bench.sim.sent().len() >= MAX_SERVICE_PASSES);
    }

    #[test]
    fn continuous_traffic_is_not_taken_for_a_stuck_interrupt() {
        let mut bench = Bench::on_bus();
        let sim = bench.sim.clone();
        let mut count = 0;
        // Each frame is followed by the next while it is being read
        let wait_for_interrupt = bench.controller.service(
            bench.now_ms,
            &mut || {
                sim.receive(0x708, &[0; 8]);
                sim.interrupt_asserted()
            },
            &mut |event| count += usize::from(matches!(event, Event::Received(_))),
        );
        assert!(wait_for_interrupt && count >= MAX_SERVICE_PASSES);
    }

    fn coalesced(source: TimeoutSource) -> Config {
        let fifo = RxFifo {
            watermark: 3,
            ..RxFifo::new(4, DataSize::Bytes8)
        };
        Config {
            rx_fifo0: fifo,
            rx_fifo1: fifo,
            tx_events: TxEvents {
                elements: 4,
                watermark: 3,
            },
            unmatched_standard: match source {
                TimeoutSource::RxFifo1 => Unmatched::StoreInFifo1,
                _ => Unmatched::StoreInFifo0,
            },
            standard_filters: &[],
            timeout: Some(Timeout {
                source,
                period: 8000,
            }),
            ..Config::DEFAULT
        }
        .validated()
    }

    #[test]
    fn few_frames_are_received_after_the_timeout() {
        for source in [TimeoutSource::RxFifo0, TimeoutSource::RxFifo1] {
            let mut bench = Bench::on_bus_with(coalesced(source));
            bench.sim.receive(0x708, &[1]);
            bench.service();
            assert!(bench.frames.is_empty());
            bench.sim.expire_timeout();
            bench.service();
            assert_eq!(bench.frames.len(), 1);
        }

        let mut bench = Bench::on_bus_with(coalesced(TimeoutSource::TxEvents));
        let frame = TxFrame::classic(Id::Standard(1), &[]).unwrap();
        bench.controller.queue(&frame.with_event(7)).unwrap();
        bench.service();
        assert!(bench.sent.is_empty());
        bench.sim.expire_timeout();
        bench.service();
        assert_eq!(bench.sent.len(), 1);
    }

    #[test]
    fn frames_left_by_a_flood_are_received() {
        for (spacing, offset) in (1..=4).flat_map(|spacing| (0..4).map(move |i| (spacing, i))) {
            for count in 1..30 {
                let mut bench = Bench::on_bus_with(coalesced(TimeoutSource::RxFifo0));
                bench.sim.receive(0x708, &[]);
                bench.sim.expire_timeout();
                for i in 1..=count {
                    let frame = BusFrame::classic(Id::Standard(0x708), &[]);
                    bench.sim.receive_after(offset + spacing * i, frame);
                }
                // Without time passing, so without the regular check
                for _ in 0..50 {
                    bench.service();
                }
                bench.sim.expire_timeout();
                let left = bench.sim.reg(regs::RXF0S) & 0x7F;
                assert!(left == 0 || bench.sim.interrupt_asserted());
            }
        }
    }

    #[test]
    fn frames_left_by_a_failed_read_are_received_after_the_timeout() {
        let mut bench = Bench::on_bus_with(coalesced(TimeoutSource::RxFifo0));
        (0..3).for_each(|i| bench.sim.receive(0x708, &[i]));
        let control = bench.sim.reg(regs::RXF0C);
        bench.sim.set_reg(regs::RXF0C, 0);
        bench.service();
        assert!(bench.frames.is_empty());
        bench.sim.set_reg(regs::RXF0C, control);
        bench.sim.expire_timeout();
        bench.service();
        assert_eq!(bench.frames.len(), 3);
    }

    /// Executors that run in interrupts or on another core need this.
    #[test]
    fn futures_are_send() {
        struct Null;
        impl embedded_hal::spi::ErrorType for Null {
            type Error = Infallible;
        }
        impl embedded_hal::digital::ErrorType for Null {
            type Error = Infallible;
        }
        impl SpiDevice for Null {
            async fn transaction(
                &mut self,
                _: &mut [embedded_hal::spi::Operation<'_, u8>],
            ) -> Result<(), Infallible> {
                Ok(())
            }
        }
        impl OutputPin for Null {
            fn set_high(&mut self) -> Result<(), Infallible> {
                Ok(())
            }
            fn set_low(&mut self) -> Result<(), Infallible> {
                Ok(())
            }
        }
        impl DelayNs for Null {
            async fn delay_ns(&mut self, _: u32) {}
        }
        fn assert_send<T: Send>(future: T) -> T {
            future
        }

        let start = crate::Controller::start(Tcan455x::new(Null, Null, Null, CONFIG), 0);
        let mut controller = poll_times(assert_send(start), 1).unwrap();
        assert!(!controller.is_configured());
        drop(assert_send(controller.service(
            0,
            &mut || false,
            &mut |_| {},
        )));
        drop(assert_send(controller.queue_all(&[])));
    }

    /// Drop `service` at every point, starting with the configuration, while frames arrive.
    #[test]
    fn interrupted_service_recovers_without_losing_frames() {
        for polls in 0..400 {
            let sim = Sim::new();
            let finish = usize::MAX;
            let start = crate::Controller::start(sim.async_driver(CONFIG), 0);
            let mut controller = poll_times(start, finish).unwrap();
            poll_times(controller.set_bus_wanted(true), finish);
            let mut received = vec![];
            let mut now = 0;
            let mut service = |controller: &mut crate::Controller<_, _, _>, polls| {
                now += 50;
                let mut on_event = |event: Event<'_>| {
                    if let Event::Received(frame) = event {
                        received.push(frame.data()[0]);
                    }
                };
                let mut asserted = || sim.interrupt_asserted();
                let service = controller.service(now, &mut asserted, &mut on_event);
                poll_times(service, polls).is_some()
            };
            sim.power_cycle(); // So that it also has to be configured again
            for _ in 0..40 {
                service(&mut controller, polls);
            }
            for _ in 0..40 {
                service(&mut controller, finish);
            }
            assert!(controller.is_on_bus(), "{polls} polls");

            for i in 0..20 {
                sim.receive(0x708, &[i]);
                service(&mut controller, polls);
                // Without this, nothing may ever complete
                service(&mut controller, finish);
            }
            assert_eq!(received, Vec::from_iter(0..20), "{polls} polls");
        }
    }

    #[test]
    fn garbage_flags_are_not_reported() {
        let mut bench = Bench::on_bus();
        bench.sim.set_unpowered(Some(0xFF));
        bench
            .controller
            .service(bench.now_ms, &mut || true, &mut |event| {
                panic!("reported {event:?}")
            });
        assert_eq!(bench.sim.resets(), 1);
    }

    #[test]
    fn stuck_interrupt_does_not_hang_or_spin() {
        let mut bench = Bench::on_bus();
        let mut polls = 0;
        let wait_for_interrupt = bench.controller.service(
            bench.now_ms,
            &mut || {
                polls += 1;
                true
            },
            &mut |_| {},
        );
        assert!(!wait_for_interrupt);
        assert!(polls <= 2 * MAX_SERVICE_PASSES + 1);
    }

    /// Let each transaction of `scenario` fail in turn, both with and without the device having executed it.
    /// `scenario` calls [`Sim::fail_after`] with its arguments, and returns whether the failure happened.
    fn for_each_failure(at_least: usize, mut scenario: impl FnMut(usize, bool) -> bool) {
        for executed in [false, true] {
            let count = (0..).take_while(|&n| scenario(n, executed)).count();
            assert!(count >= at_least, "only {count} transactions");
        }
    }

    #[test]
    fn spi_failure_while_configuring_is_retried() {
        for_each_failure(60, |n, executed| {
            let sim = Sim::new();
            sim.fail_after(n, executed);
            let mut bench = Bench::new(sim);
            assert_eq!(bench.controller.is_configured(), !bench.sim.has_failed());
            let has_failed = !bench.controller.is_configured();
            bench.controller.set_bus_wanted(true);
            bench.run(1000);
            assert!(bench.controller.is_on_bus(), "transaction {n}");
            assert_eq!(bench.sim.resets(), 1 + usize::from(has_failed));
            has_failed
        });
    }

    #[test]
    fn spi_failure_loses_no_frames_and_needs_no_reset() {
        for config in [CONFIG, coalesced(TimeoutSource::RxFifo0)] {
            for_each_failure(50, |n, executed| {
                let mut bench = Bench::on_bus_with(config);
                bench.sim.fail_after(n, executed);
                for i in 0..20 {
                    bench.sim.receive(0x708, &[i]);
                    bench.run(20);
                    assert!(bench.controller.is_on_bus(), "transaction {n}");
                }
                let has_failed = bench.sim.has_failed();
                bench.run(1000);
                let received: Vec<u8> = bench.frames.iter().map(|(_, data)| data[0]).collect();
                assert_eq!(received, Vec::from_iter(0..20), "transaction {n}");
                assert!(bench.controller.is_on_bus());
                assert_eq!(bench.sim.resets(), 1);
                has_failed
            });
        }
    }

    #[test]
    fn spi_failure_loses_no_tx_events() {
        for_each_failure(50, |n, executed| {
            let mut bench = Bench::on_bus_with(coalesced(TimeoutSource::TxEvents));
            bench.sim.fail_after(n, executed);
            for i in 0..20 {
                // If this is what fails, the frame may have been sent or not
                let _ = bench.controller.queue(&frame(i).with_event(i));
                bench.run(20);
            }
            let has_failed = bench.sim.has_failed();
            bench.run(1000);
            let sent = bench.sim.sent();
            assert!(sent.len() >= 19);
            let sent: Vec<u8> = sent.iter().map(|frame| frame.data[0]).collect();
            let events: Vec<u8> = bench.sent.iter().map(|event| event.marker).collect();
            assert_eq!(events, sent, "transaction {n}");
            has_failed
        });
    }

    #[test]
    fn spi_failure_does_not_prevent_recovery() {
        let faults: [fn(&Sim); 6] = [
            Sim::bus_off,
            Sim::undervoltage,
            Sim::fall_asleep,
            Sim::ram_access_failure,
            Sim::spi_error,
            Sim::power_cycle,
        ];
        for (i, fault) in faults.iter().enumerate() {
            for_each_failure(10, |n, executed| {
                let mut bench = Bench::on_bus();
                bench.sim.set_bus_busy(true);
                bench.controller.queue(&frame(1)).unwrap();
                fault(&bench.sim);
                bench.sim.fail_after(n, executed);
                bench.run(3000);
                let has_failed = bench.sim.has_failed();
                // The failure may have been in the last check
                bench.run(500);
                bench.sim.set_bus_busy(false);
                assert!(bench.controller.is_on_bus(), "fault {i}, transaction {n}");
                let sent = bench.sim.sent().len();
                // After leaving the bus, the frame would be late
                assert!(i >= 3 || sent == 0, "fault {i}, transaction {n}");
                bench.controller.queue(&frame(2)).unwrap();
                assert_eq!(bench.sim.sent().len(), sent + 1, "fault {i}");
                // Only a counted number of transactions, as the regular checks never end
                has_failed && n < 100
            });
        }
    }

    #[test]
    fn spi_outage_is_survived_without_a_reset() {
        let mut bench = Bench::on_bus();
        bench.sim.set_disconnected(true);
        bench.run(20_000);
        assert!(!bench.controller.is_on_bus());
        assert_eq!(bench.controller.queue(&frame(1)), Err(SendError::OffBus));
        bench.sim.receive(0x708, &[1]);
        bench.run(1000);
        bench.sim.set_disconnected(false);
        bench.run(1000);
        assert!(bench.controller.is_on_bus());
        assert_eq!((bench.frames.len(), bench.sim.resets()), (1, 1));
    }

    #[test]
    fn spi_failure_while_sending_is_returned() {
        for_each_failure(2, |n, executed| {
            let mut bench = Bench::on_bus();
            bench.sim.set_bus_busy(true);
            bench.controller.transmit(0, &frame(1)).unwrap();
            // The buffer is in use, so this cancels the frame in it
            bench.sim.fail_after(n, executed);
            let result = bench.controller.transmit(0, &frame(2));
            let has_failed = bench.sim.has_failed();
            let error = if has_failed {
                SendError::Device
            } else {
                SendError::Full
            };
            assert_eq!(result, Err(error));
            has_failed
        });
    }

    #[test]
    fn spi_failure_while_leaving_the_bus_is_retried() {
        for_each_failure(3, |n, executed| {
            let mut bench = Bench::on_bus();
            bench.sim.set_bus_busy(true);
            bench.controller.queue(&frame(1)).unwrap();
            bench.sim.fail_after(n, executed);
            bench.controller.set_bus_wanted(false);
            let has_failed = bench.sim.has_failed();
            assert!(!bench.controller.is_on_bus());
            bench.run(500);
            assert_eq!(bench.mode(), Mode::Standby, "transaction {n}");
            has_failed
        });
    }

    #[test]
    fn spi_failure_while_falling_asleep_is_recovered_from() {
        for_each_failure(60, |n, executed| {
            let mut bench = Bench::on_bus();
            bench.sim.fail_after(n, executed);
            let is_asleep = bench.controller.sleep();
            let has_failed = bench.sim.has_failed();
            assert_eq!(is_asleep, !has_failed);
            assert_eq!(bench.controller.is_asleep(), is_asleep);
            if has_failed {
                bench.run(500);
                assert!(bench.controller.is_configured(), "transaction {n}");
                assert_eq!(bench.mode(), Mode::Standby);
            }
            has_failed
        });
    }

    #[test]
    fn spi_failure_while_waking_up_is_recovered_from() {
        for_each_failure(60, |n, executed| {
            let mut bench = Bench::on_bus();
            assert!(bench.controller.sleep());
            bench.sim.wake(true);
            bench.sim.fail_after(n, executed);
            bench.service();
            let has_failed = bench.sim.has_failed();
            bench.run(1000);
            assert_eq!(bench.woken, [WakeSource::Bus], "transaction {n}");
            assert!(bench.controller.is_configured());
            has_failed
        });
    }

    #[test]
    fn controller_that_does_not_restart_is_retried() {
        let mut bench = Bench::on_bus();
        bench.sim.bus_off();
        let init = regs::cccr::INIT;
        bench.sim.set_stuck(regs::CCCR, init, init);
        bench.run(5000);
        assert!(!bench.controller.is_on_bus());
        bench.sim.set_stuck(regs::CCCR, 0, 0);
        bench.run(500);
        assert!(bench.controller.is_on_bus());
    }

    #[test]
    fn power_cycle_ends_sleep() {
        let mut bench = Bench::on_bus();
        assert!(bench.controller.sleep());
        bench.sim.power_cycle();
        bench.run(500);
        assert_eq!(bench.woken, [WakeSource::Other]);
        assert!(bench.controller.is_configured());
    }

    #[test]
    fn unconfigured_device_is_not_put_to_sleep() {
        let sim = Sim::new();
        sim.set_unpowered(Some(0xFF));
        let mut bench = Bench::new(sim);
        let traffic = bench.sim.traffic();
        assert!(!bench.controller.sleep());
        assert!(!bench.controller.is_asleep());
        assert_eq!(bench.sim.traffic(), traffic);
    }

    #[test]
    fn end_of_bus_off_is_only_reported() {
        let mut bench = Bench::on_bus();
        // Without the bus-off status
        bench.sim.set_reg(regs::IR, CanInterrupts::BUS_OFF.bits());
        bench.run(10);
        assert_eq!(bench.interrupts, CanInterrupts::BUS_OFF);
        assert!(bench.controller.is_on_bus());
    }

    #[test]
    fn continuous_timeout_is_only_reported() {
        let mut bench = Bench::on_bus_with(Config {
            timeout: Some(Timeout {
                source: TimeoutSource::Continuous,
                period: 1000,
            }),
            ..CONFIG
        });
        bench.sim.set_reg(regs::IR, CanInterrupts::TIMEOUT.bits());
        assert!(bench.service());
        assert_eq!(bench.interrupts, CanInterrupts::TIMEOUT);
        assert!(bench.frames.is_empty() && !bench.sim.interrupt_asserted());
    }

    #[test]
    fn bus_errors_are_reported_in_listen_only_mode() {
        for_each_failure(3, |n, executed| {
            let mut bench = Bench::on_bus_with(Config {
                operation: Operation::ListenOnly,
                ..CONFIG
            });
            let error = CanInterrupts::PROTOCOL_ERROR_ARBITRATION;
            bench.sim.set_reg(regs::IR, error.bits());
            bench.sim.set_reg(regs::PSR, 0x0000_0702); // Form error
            bench.sim.fail_after(n, executed);
            bench.run(50);
            let has_failed = bench.sim.has_failed();
            bench.run(1000);
            assert_eq!(bench.interrupts, error, "transaction {n}");
            assert!(bench.controller.is_on_bus());
            has_failed
        });
    }

    #[test]
    fn send_errors_have_a_description() {
        for (error, text) in [
            (SendError::OffBus, "not on the bus"),
            (SendError::Full, "the TX buffers are in use"),
            (
                SendError::InvalidFrame,
                "the configuration does not allow this frame",
            ),
            (SendError::InvalidBuffer, "no such TX buffer is configured"),
            (SendError::Device, "accessing the device failed"),
        ] {
            assert_eq!(std::format!("{error}"), text);
        }
    }

    #[cfg(feature = "log")]
    #[test]
    fn nothing_is_logged_while_all_is_well() {
        use crate::logging::capture;

        capture::start();
        let mut bench = Bench::on_bus();
        capture::take();
        bench.run(6000);
        assert!(capture::take().is_empty());
        bench.controller.set_bus_wanted(false);
        assert_eq!(capture::take(), ["TCAN455x is off the bus"]);
        bench.run(6000);
        assert!(capture::take().is_empty());
    }

    #[cfg(feature = "log")]
    #[test]
    fn recurring_problems_are_logged_every_few_seconds() {
        use crate::logging::capture;

        capture::start();
        let mut bench = Bench::on_bus();
        let count = |text: &str| {
            let logged = capture::take();
            logged.iter().filter(|line| line.contains(text)).count()
        };

        for text in ["SPI communication error", "CAN frames lost"] {
            for _ in 0..=2 * LOG_REPEAT_MS / 100 {
                if text.starts_with("SPI") {
                    bench.sim.spi_error();
                } else {
                    (0..=CONFIG.rx_fifo0.elements).for_each(|_| bench.sim.receive(0x708, &[]));
                }
                bench.service();
                bench.run(100);
            }
            assert_eq!(count(text), 3, "{text}"); // The first, and after 5 and 10 seconds
        }

        // Another fault is logged at once
        bench.sim.spi_error();
        bench.service();
        bench.sim.undervoltage();
        bench.service();
        assert_eq!(count("undervoltage on VSUP"), 1);

        bench.sim.set_hot(true);
        bench.run(6000);
        assert_eq!(count("cannot enter normal mode yet"), 1);
    }

    #[cfg(feature = "log")]
    #[test]
    fn problems_are_logged() {
        use crate::logging::capture;

        capture::start();
        let sim = Sim::new();
        sim.set_unpowered(Some(0xFF));
        let mut bench = Bench::with_config(
            sim,
            Config {
                operation: Operation::ListenOnly,
                ..CONFIG
            },
        );
        let id = "[FF, FF, FF, FF, FF, FF, FF, FF]";
        assert_eq!(
            capture::take(),
            [std::format!(
                "TCAN455x not responding (device ID {id}), is 12 V applied? Retrying"
            )]
        );

        // Another reason for failing is not logged until it has worked once
        bench.sim.set_unpowered(None);
        bench.controller.set_bus_wanted(true);
        bench.run(1000);
        assert_eq!(
            capture::take()[..2],
            ["TCAN455x configured, in standby", "TCAN455x is on the bus"]
        );

        bench.sim.set_reg(regs::IR, 1 << 27);
        bench.sim.set_reg(regs::PSR, 0x0000_0702);
        bench.run(10);
        let logged = capture::take();
        let expected = "CAN protocol error: Form, data phase: NoChange";
        assert!(logged.iter().any(|line| line == expected), "{logged:?}");

        // Not for each of the many attempts
        bench.sim.set_disconnected(true);
        bench.run(4000);
        assert_eq!(
            capture::take(),
            ["TCAN455x: failed to read the bit timing: Spi(SimError)"]
        );
        bench.run(5000);
        assert_eq!(capture::take().len(), 1);
    }
}

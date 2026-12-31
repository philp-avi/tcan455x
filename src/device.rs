//! Register-level driver.

use core::{borrow::Borrow, convert::Infallible, fmt};

use embedded_hal::digital::OutputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};

use crate::{
    config::{Config, TimeoutSource, Timestamps, TxOrder},
    flags::{CanInterrupts, DeviceInterrupts, SpiErrors},
    frame::{
        FD_MAX_BYTES, HEADER_BYTES as ELEMENT_HEADER_BYTES, RxFrame, RxSource, TxEvent, TxFrame,
    },
    regs::{self, cccr, modes},
    status::{
        self, ErrorCounters, FifoStatus, HighPriorityStatus, PinTest, ProtocolStatus, Revision,
        TxStatus,
    },
};

const OPCODE_READ: u8 = 0x41;
const OPCODE_WRITE: u8 = 0x61;

/// Every transaction starts with the opcode, the address and the length in 32-bit words.
const HEADER_BYTES: usize = 4;

/// The most a transaction can transfer: 256 words (UG 5.2).
const MAX_BUFFER_BYTES: usize = HEADER_BYTES + 256 * 4;

const LARGEST_ELEMENT_BYTES: usize = ELEMENT_HEADER_BYTES + FD_MAX_BYTES;

/// The default size of the transfer buffer: 4 elements with 64 data bytes, or 18 with 8.
pub const DEFAULT_BUFFER_BYTES: usize = HEADER_BYTES + 4 * LARGEST_ELEMENT_BYTES;

/// The FIFO functions rely on this order of a FIFO's registers.
const _: () = assert!(
    regs::RXF0S == regs::RXF0C + 4
        && regs::RXF0A == regs::RXF0C + 8
        && regs::RXF1S == regs::RXF1C + 4
        && regs::RXF1A == regs::RXF1C + 8
        && regs::TXEFS == regs::TXEFC + 4
        && regs::TXEFA == regs::TXEFC + 8
);

/// What [`Tcan455x::queue_from`] did.
pub(crate) struct Queued {
    pub count: usize,
    /// All shared TX buffers are in use.
    pub is_full: bool,
}

/// Mode changes take up to 200 us (DS 6.8), so the read-back is polled for this long.
const MODE_CHANGE_TIMEOUT_US: u32 = 2000;
const MODE_CHANGE_POLL_US: u32 = 50;

/// The device must not be accessed for 700 us after a reset (DS 8.3.8).
const RESET_TIME_US: u32 = 1000;
/// The same for the RST pin, which may end sleep mode. The device then answers after 0.2 ms, but was measured to lose
/// what is written for up to 1.4 ms.
const PIN_RESET_TIME_US: u32 = 3000;

/// Attempts at setting or clearing CCCR.CCE and CCCR.INIT.
const CCCR_ATTEMPTS: usize = 5;

/// What can go wrong when accessing the device. `E` is the error of the SPI driver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error<E> {
    /// The SPI driver failed.
    Spi(E),
    /// The device ID is wrong: the device is unpowered (no 12 V, for example when running from USB) or not
    /// connected. Contains the ID that was read.
    NotResponding([u8; 8]),
    /// A register did not read back as written. Contains its address.
    Verify(u16),
    /// The device did not enter the requested mode, for example during a thermal shutdown.
    ModeRefused,
    /// [`Tcan455x::set_config`] changed the configuration, and [`Tcan455x::configure`] has not applied it yet.
    NotConfigured,
    /// A FIFO's status or configuration makes no sense, a sign of a faulty SPI link or lost configuration.
    BadFifoStatus,
    /// The TX buffer's previous frame has not been sent.
    TxPending,
    /// Every shared TX buffer holds a frame that has not been sent.
    TxFull,
    /// The configuration has no such buffer or FIFO.
    InvalidBuffer,
    /// The frame needs something that is not configured: CAN FD, bit rate switching, TX events or a larger data
    /// size.
    InvalidFrame,
}

impl<E: fmt::Debug> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Spi(error) => write!(f, "SPI error: {error:?}"),
            Self::NotResponding(id) => write!(f, "not responding, device ID {id:02X?}"),
            Self::Verify(address) => {
                write!(f, "register {address:#06X} did not read back as written")
            }
            Self::ModeRefused => f.write_str("the device did not enter the requested mode"),
            Self::NotConfigured => f.write_str("the new configuration has not been applied"),
            Self::BadFifoStatus => f.write_str("the status of a FIFO makes no sense"),
            Self::TxPending => f.write_str("the TX buffer is in use"),
            Self::TxFull => f.write_str("all shared TX buffers are in use"),
            Self::InvalidBuffer => f.write_str("no such buffer or FIFO is configured"),
            Self::InvalidFrame => f.write_str("the configuration does not allow this frame"),
        }
    }
}

impl<E: fmt::Debug> core::error::Error for Error<E> {}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Self::Spi(error)
    }
}

/// The device's operating modes (DS 8.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// The lowest power. SPI does not work, and the configuration is lost.
    Sleep,
    /// SPI works, but the device is not on the bus.
    Standby,
    /// On the bus.
    Normal,
}

/// Registers and message RAM section of an RX FIFO or the TX event FIFO.
struct Fifo {
    /// Its place in [`Tcan455x::unreleased`].
    number: usize,
    elements: u8,
    element_bytes: u16,
    /// Start in the message RAM.
    start: u16,
    /// The status and acknowledge registers follow this one.
    control_register: u16,
    control: u32,
}

/// Elements that the application has, but that the device may still hold.
#[derive(Clone, Copy)]
struct Unreleased {
    first: u8,
    last: u8,
}

/// The driver. [`blocking::Tcan455x`](crate::blocking::Tcan455x) is the version without async.
///
/// `N` is the size of the buffer that all transfers go through, see [`with_buffer`](Self::with_buffer).
///
/// # Cancellation
///
/// The futures can be dropped at any point, for example by a timeout. If that interrupts an SPI transaction, the next
/// call first ends it. What an interrupted call was doing may or may not have happened, except that:
/// - [`receive_all`](Self::receive_all), [`take_tx_events`](Self::take_tx_events), [`take_interrupts`](
///   Self::take_interrupts) and [`take_device_interrupts`](Self::take_device_interrupts) lose nothing: what they did
///   not report is reported by the next call.
/// - A frame in an RX buffer, or in a FIFO with a single element, may be reported again by the next call.
/// - After an interrupted [`configure`](Self::configure), call it again.
pub struct Tcan455x<SPI, RST, D, const N: usize = DEFAULT_BUFFER_BYTES> {
    spi: SPI,
    /// Active high (DS 8.3.8).
    reset: RST,
    delay: D,
    config: Config,
    /// The device does not have `config` yet, so its message RAM may be laid out differently.
    config_changed: bool,
    /// Raise the interrupt for a completed transmission when the shared TX buffers need a refill. Takes effect with
    /// [`configure`](Self::configure).
    pub(crate) refill_interrupts: bool,

    /// Holds the header and data of the current transaction.
    buffer: [u8; N],
    /// Set during a transaction. If it is set before one, the previous one was interrupted.
    transferring: bool,
    /// One per FIFO, set from handing over elements until their release is confirmed.
    unreleased: [Option<Unreleased>; 3],
    /// Flags that were read and possibly cleared, but not returned yet.
    can_flags: u32,
    device_flags: u32,
    spi_errors: SpiErrors,
}

impl<SPI, RST, D> Tcan455x<SPI, RST, D> {
    /// `spi` is mode 0, at most 18 MHz. `reset` must be low. This does not access the device yet, see
    /// [`configure`](Self::configure).
    ///
    /// # Panics
    ///
    /// If the configuration is not possible, see [`Config::validated`].
    pub fn new(spi: SPI, reset: RST, delay: D, config: Config) -> Self {
        Self {
            spi,
            reset,
            delay,
            config: config.validated(),
            config_changed: false,
            refill_interrupts: false,
            buffer: [0; DEFAULT_BUFFER_BYTES],
            transferring: false,
            unreleased: [None; 3],
            can_flags: 0,
            device_flags: 0,
            spi_errors: SpiErrors::NONE,
        }
    }
}

impl<SPI, RST, D, const N: usize> Tcan455x<SPI, RST, D, N> {
    /// Change the size of the transfer buffer, from 76 bytes to 1028. It limits how many frames are transferred in
    /// one transaction: with 64 data bytes, 4 bytes plus 72 for each. The largest useful size is then 1012.
    ///
    /// The size must be a multiple of 4. One that is not possible is a compile error.
    pub fn with_buffer<const M: usize>(self) -> Tcan455x<SPI, RST, D, M> {
        const {
            assert!(M >= HEADER_BYTES + LARGEST_ELEMENT_BYTES && M <= MAX_BUFFER_BYTES);
            assert!(M.is_multiple_of(4));
        }
        Tcan455x {
            spi: self.spi,
            reset: self.reset,
            delay: self.delay,
            config: self.config,
            config_changed: self.config_changed,
            refill_interrupts: self.refill_interrupts,
            buffer: [0; M],
            transferring: self.transferring,
            unreleased: self.unreleased,
            can_flags: self.can_flags,
            device_flags: self.device_flags,
            spi_errors: self.spi_errors,
        }
    }
}

impl<SPI, RST, D, const N: usize> Tcan455x<SPI, RST, D, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
{
    /// Reset and configure the device. It is left in standby: the transceiver is off, so it neither transmits
    /// nor acknowledges anything until [`set_mode`](Self::set_mode) selects normal mode.
    ///
    /// # Errors
    ///
    /// - [`Error::NotResponding`] if the device is unpowered or not connected.
    /// - [`Error::Verify`] if it did not accept a setting.
    pub async fn configure(&mut self) -> Result<(), Error<SPI::Error>> {
        self.unreleased = [None; 3];
        self.can_flags = 0;
        self.device_flags = 0;
        self.spi_errors = SpiErrors::NONE;
        self.hardware_reset().await;

        // An unpowered device does not return its ID. Stop here rather than write a configuration it cannot hold.
        let id = self.device_id().await?;
        if !is_known_id(&id) {
            return Err(Error::NotResponding(id));
        }

        self.write(regs::SPI_STATUS, 0xFFFF_FFFF).await?;
        // The other watchdog settings can only be changed while it is off (DS 8.4.6.1)
        let value = self.read(regs::MODES).await? & !(modes::ACTIONS | modes::WD_EN);
        self.write_verified(regs::MODES, value).await?;

        // Q1 datasheet only, so left alone unless it is used
        if !self.config.masked_spi_errors.is_empty() {
            self.write(regs::SPI_ERROR_MASK, self.config.masked_spi_errors.bits())
                .await?;
        }

        let enable = self.config.enabled_device_interrupts().bits();
        self.write(regs::DEV_IE, enable).await?;
        let maskable = DeviceInterrupts::MASKABLE.bits();
        if self.read(regs::DEV_IE).await? & maskable != enable {
            return Err(Error::Verify(regs::DEV_IE));
        }

        // PWRON must be cleared or the device goes to sleep after a few minutes (DS 8.4.5)
        let flags = self.read(regs::DEV_IR).await?;
        if flags & DeviceInterrupts::POWER_ON.bits() != 0 {
            self.write(regs::DEV_IR, flags).await?;
        }

        self.unlock().await?;
        let result = self.configure_protected().await;
        let locked = self.lock().await;
        result?;
        locked?;

        let line1 = self.config.line1_interrupts;
        let mut enabled = self.config.enabled_interrupts();
        let mut completions = self.config.tx_buffers.mask();
        if self.refill_interrupts && !enabled.intersects(CanInterrupts::TX_COMPLETE) {
            enabled = enabled | CanInterrupts::TX_COMPLETE;
            completions = self.config.tx_buffers.refill_mask();
        }
        self.write(regs::IE, enabled.bits()).await?;
        self.write(regs::ILS, line1.bits()).await?;
        let line1_enable = if line1.is_empty() { 0 } else { regs::ILE_EINT1 };
        self.write(regs::ILE, regs::ILE_EINT0 | line1_enable)
            .await?;
        self.write(regs::TXBTIE, completions).await?;
        self.write(regs::TXBCIE, self.config.tx_buffers.mask())
            .await?;

        // The timestamp counters start at zero
        if let Timestamps::Clock { prescaler } = self.config.timestamps {
            self.write(regs::TIMESTAMP_PRESCALER, prescaler.into())
                .await?;
        }

        for (address, filter) in (regs::MRAM..).step_by(4).zip(self.config.standard_filters) {
            self.write_verified(address, filter.encode()).await?;
        }
        for (address, filter) in (regs::MRAM + self.config.layout().extended_filters..)
            .step_by(8)
            .zip(self.config.extended_filters)
        {
            let [word0, word1] = filter.encode();
            self.write_verified(address, word0).await?;
            self.write_verified(address + 4, word1).await?;
        }

        let value = self.read(regs::MODES).await? & !modes::CONFIG_MASK
            | modes::FORCED_SET
            | self.config.modes();
        // The watchdog must be off while its settings change
        self.write_verified(regs::MODES, value & !modes::WD_EN)
            .await?;
        if value & modes::WD_EN != 0 {
            self.write_verified(regs::MODES, value).await?;
        }

        self.write(regs::IR, 0xFFFF_FFFF).await?;
        self.clear_device_interrupts(0xFFFF_FFFF).await?;
        self.config_changed = false;
        Ok(())
    }

    /// The settings that are only writable while CCCR.CCE and CCCR.INIT are set.
    async fn configure_protected(&mut self) -> Result<(), Error<SPI::Error>> {
        let cccr_config = self.config.cccr();
        self.write(regs::CCCR, cccr_config | cccr::INIT | cccr::CCE)
            .await?;
        if self.read(regs::CCCR).await? & !cccr::NON_CONFIG != cccr_config {
            return Err(Error::Verify(regs::CCCR));
        }

        for (register, value) in [
            (regs::GFC, self.config.gfc()),
            (regs::XIDAM, self.config.extended_id_mask),
            (regs::NBTP, self.config.nbtp()),
            (regs::DBTP, self.config.dbtp()),
            (regs::TDCR, self.config.tdcr()),
            (regs::TSCC, self.config.tscc()),
            (regs::TOCC, self.config.tocc()),
        ] {
            self.write_verified(register, value).await?;
        }
        // These also hold read-only values
        self.write(regs::RWD, self.config.ram_watchdog.into())
            .await?;
        if let Some(test) = self.config.test() {
            self.write(regs::TEST, test).await?;
        }

        // Zero the message RAM so that reading an unwritten word cannot raise an ECC error
        let mut offset = 0;
        while offset < regs::MRAM_SIZE {
            let length = (N - HEADER_BYTES).min(usize::from(regs::MRAM_SIZE - offset));
            self.data(length).fill(0);
            self.write_buffer(regs::MRAM + offset, length).await?;
            offset += length as u16;
        }

        for (register, value) in [
            (regs::SIDFC, self.config.sidfc()),
            (regs::XIDFC, self.config.xidfc()),
            (regs::RXF0C, self.config.rxf0c()),
            (regs::RXF1C, self.config.rxf1c()),
            (regs::RXBC, self.config.layout().rx_buffers.into()),
            (regs::RXESC, self.config.rxesc()),
            (regs::TXBC, self.config.txbc()),
            (regs::TXESC, self.config.tx_buffers.data_size as u32),
            (regs::TXEFC, self.config.txefc()),
        ] {
            self.write_verified(register, value).await?;
        }
        Ok(())
    }

    /// Whether the device still holds the configuration. The bit timing register returns to its reset value
    /// on a power-on reset, sleep or a VIO undervoltage (DS 8.4.3, 8.4.6.7.2). It does not hold a new one from
    /// [`set_config`](Self::set_config) until [`configure`](Self::configure) has applied it.
    pub async fn is_configured(&mut self) -> Result<bool, Error<SPI::Error>> {
        Ok(self.read(regs::NBTP).await? == self.config.nbtp() && !self.config_changed)
    }

    /// The device ID, such as `TCAN4550`. That of every variant starts with `TCAN45`.
    pub async fn device_id(&mut self) -> Result<[u8; 8], Error<SPI::Error>> {
        let mut id = [0; 8];
        id[..4].copy_from_slice(&self.read(regs::DEVICE_ID).await?.to_le_bytes());
        id[4..].copy_from_slice(&self.read(regs::DEVICE_ID + 4).await?.to_le_bytes());
        Ok(id)
    }

    /// The mode the device is in.
    pub async fn mode(&mut self) -> Result<Mode, Error<SPI::Error>> {
        Ok(match self.read(regs::MODES).await? & modes::MODE_MASK {
            modes::MODE_SLEEP => Mode::Sleep,
            modes::MODE_NORMAL => Mode::Normal,
            _ => Mode::Standby,
        })
    }

    /// Change to standby or normal mode and wait until the device reports it. For sleep mode this is
    /// [`sleep`](Self::sleep).
    ///
    /// # Errors
    ///
    /// [`Error::ModeRefused`] if the device does not get there within about 2 ms. It does not enter normal mode during a
    /// thermal shutdown, nor after an undervoltage until its flag is cleared, for example with
    /// [`take_device_interrupts`](Self::take_device_interrupts) (DS 8.4.1).
    pub async fn set_mode(&mut self, mode: Mode) -> Result<(), Error<SPI::Error>> {
        let bits = match mode {
            Mode::Sleep => return self.sleep().await,
            Mode::Standby => modes::MODE_STANDBY,
            Mode::Normal => modes::MODE_NORMAL,
        };
        self.modify_modes(modes::MODE_MASK, bits).await?;

        for _ in 0..=MODE_CHANGE_TIMEOUT_US / MODE_CHANGE_POLL_US {
            if self.mode().await? == mode {
                return Ok(());
            }
            self.delay.delay_us(MODE_CHANGE_POLL_US).await;
        }
        Err(Error::ModeRefused)
    }

    /// Enter sleep mode. The device loses its configuration, and does not answer until it is woken by the bus, the
    /// WAKE pin or [`configure`](Self::configure), which resets it. INH goes off, which may cut the supply of the
    /// microcontroller.
    ///
    /// This resets and configures the device first. Otherwise, if it has been in normal mode, it still answers until
    /// the bus has been silent for about a second (DS figure 17).
    ///
    /// While other nodes are sending, the next frame wakes the device again at once. This succeeds nevertheless. The
    /// device is then in standby, with [`DeviceInterrupts::CAN_WAKE`] set, as after a later wake-up.
    ///
    /// # Errors
    ///
    /// Those of [`configure`](Self::configure), and [`Error::ModeRefused`] if the device still answers afterwards without
    /// having been woken.
    pub async fn sleep(&mut self) -> Result<(), Error<SPI::Error>> {
        self.cancel_transmissions().await?;
        let scratch_pad = self.scratch_pad().await?;
        self.configure().await?;
        self.set_scratch_pad(scratch_pad).await?;

        // The wake-up interrupts stay enabled in sleep mode (DS 8.6.2). The VCCOUT undervoltage is a side effect of
        // falling asleep (DS 8.4.3).
        let wake = DeviceInterrupts::CAN_WAKE | DeviceInterrupts::LOCAL_WAKE;
        self.write(regs::DEV_IE, wake.bits()).await?;
        self.clear_device_interrupts(0xFFFF_FFFF).await?;
        self.modify_modes(modes::MODE_MASK, modes::MODE_SLEEP)
            .await?;

        // The mode cannot be read back, as SPI is off in sleep mode
        for _ in 0..=MODE_CHANGE_TIMEOUT_US / MODE_CHANGE_POLL_US {
            self.delay.delay_us(MODE_CHANGE_POLL_US).await;
            if !self.is_responding().await? {
                return Ok(());
            }
        }
        // It may have been woken again before that was noticed. The flags stay set, to be read by the application.
        let flags = DeviceInterrupts::from_bits(self.read(regs::DEV_IR).await?);
        if flags.intersects(wake) {
            Ok(())
        } else {
            Err(Error::ModeRefused)
        }
    }

    /// Whether the device returns its ID. It does not when it is unpowered or in sleep mode.
    pub async fn is_responding(&mut self) -> Result<bool, Error<SPI::Error>> {
        Ok(is_known_id(&self.device_id().await?))
    }

    /// Change bits of the modes register, without repeating an action like resetting the watchdog.
    async fn modify_modes(&mut self, clear: u32, set: u32) -> Result<(), Error<SPI::Error>> {
        let value = self.read(regs::MODES).await? & !(modes::ACTIONS | clear);
        self.write(regs::MODES, value | modes::FORCED_SET | set)
            .await
    }

    /// Reset the watchdog timer. The first time starts it.
    pub async fn feed_watchdog(&mut self) -> Result<(), Error<SPI::Error>> {
        self.modify_modes(0, modes::WD_BIT_SET).await
    }

    /// Connect internal signals to pins for testing, or stop doing so with `None`. nINT does not signal interrupts
    /// meanwhile.
    pub async fn set_pin_test(&mut self, test: Option<PinTest>) -> Result<(), Error<SPI::Error>> {
        self.modify_modes(
            modes::TEST_MODE | modes::TEST_CONTROLLER,
            test.map_or(0, PinTest::bits),
        )
        .await
    }

    /// Reset the device through SPI instead of the RST pin. It has to be configured again.
    pub async fn software_reset(&mut self) -> Result<(), Error<SPI::Error>> {
        self.modify_modes(0, modes::DEVICE_RESET).await?;
        self.delay.delay_us(RESET_TIME_US).await;
        Ok(())
    }

    /// The configuration that [`configure`](Self::configure) applies.
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// Change the configuration. Call [`configure`](Self::configure) next, which applies it to the device.
    ///
    /// Until that succeeds, sending, receiving and reading TX events fail with [`Error::NotConfigured`], as the message
    /// RAM is still laid out for the old configuration.
    ///
    /// # Panics
    ///
    /// If the configuration is not possible, see [`Config::validated`].
    pub fn set_config(&mut self, config: Config) {
        self.config = config.validated();
        self.config_changed = true;
    }

    /// Before using the message RAM, or the size of anything in it.
    fn check_configured(&self) -> Result<(), Error<SPI::Error>> {
        if self.config_changed {
            Err(Error::NotConfigured)
        } else {
            Ok(())
        }
    }

    /// The versions of the chip and its CAN core.
    pub async fn revision(&mut self) -> Result<Revision, Error<SPI::Error>> {
        let revision = self.read(regs::REVISION).await?;
        Ok(Revision::decode(revision, self.read(regs::CREL).await?))
    }

    /// The two scratch pad bytes, which keep their value in sleep mode.
    pub async fn scratch_pad(&mut self) -> Result<u16, Error<SPI::Error>> {
        Ok(self.read(regs::SCRATCH_PAD).await? as u16)
    }

    /// Write the scratch pad register, which has no effect on the device.
    pub async fn set_scratch_pad(&mut self, value: u16) -> Result<(), Error<SPI::Error>> {
        self.write(regs::SCRATCH_PAD, value.into()).await
    }

    /// Test: put a single bit error in the message RAM words written from now on, in bit 0 to 38 of the data and its
    /// ECC. A higher number is taken as 38. `None` stops it.
    pub async fn force_ecc_error(&mut self, bit: Option<u8>) -> Result<(), Error<SPI::Error>> {
        let value = match bit {
            Some(bit) => u32::from(bit.min(38)) << regs::ECC_TEST_BIT_SHIFT | regs::ECC_TEST_FORCE,
            None => 0,
        };
        self.write(regs::ECC_TEST, value).await
    }

    /// Whether a single bit error was detected.
    pub async fn ecc_error_detected(&mut self) -> Result<bool, Error<SPI::Error>> {
        Ok(self.read(regs::ECC_TEST).await? & regs::ECC_TEST_CHECK != 0)
    }

    /// Read any register. Reading some of them resets flags.
    pub async fn read_register(&mut self, address: u16) -> Result<u32, Error<SPI::Error>> {
        self.read(address).await
    }

    /// Write any register, for example for something this driver does not offer. A setting that differs from the
    /// [`Config`] is lost at the next configuration.
    pub async fn write_register(
        &mut self,
        address: u16,
        value: u32,
    ) -> Result<(), Error<SPI::Error>> {
        self.write(address, value).await
    }

    /// Read and clear the CAN controller's interrupt flags. Clearing exactly the flags that were read, before they
    /// are acted on, means an event arriving meanwhile is not lost.
    pub async fn take_interrupts(&mut self) -> Result<CanInterrupts, Error<SPI::Error>> {
        let flags = self.read(regs::IR).await?;
        // Kept until returned, as this may be interrupted while clearing them
        self.can_flags |= flags;
        if flags != 0 {
            self.write(regs::IR, flags).await?;
        }
        Ok(CanInterrupts::from_bits(core::mem::take(
            &mut self.can_flags,
        )))
    }

    /// Read and clear the device interrupt flags, and the SPI errors if there are any.
    pub async fn take_device_interrupts(
        &mut self,
    ) -> Result<(DeviceInterrupts, SpiErrors), Error<SPI::Error>> {
        let flags = self.read(regs::DEV_IR).await?;
        self.device_flags |= flags;
        if flags != 0 {
            self.write(regs::DEV_IR, flags).await?;
        }
        // SPI_ERROR is read-only and set while any SPI status flag is (DS 8.6.3.1). Left set, it would hold nINT
        // low.
        let flags = DeviceInterrupts::from_bits(self.device_flags);
        if flags.intersects(DeviceInterrupts::SPI_ERROR) {
            let errors = SpiErrors::from_bits(self.read(regs::SPI_STATUS).await?);
            self.spi_errors = self.spi_errors | errors.intersection(SpiErrors::ALL);
            self.write(regs::SPI_STATUS, 0xFFFF_FFFF).await?;
        }
        self.device_flags = 0;
        let errors = core::mem::replace(&mut self.spi_errors, SpiErrors::NONE);
        Ok((flags, errors))
    }

    /// Whether an interrupted call has read, and possibly cleared, flags that the next one returns.
    pub(crate) fn has_untaken_flags(&self) -> bool {
        self.can_flags | self.device_flags != 0
    }

    pub(crate) async fn clear_device_interrupts(
        &mut self,
        flags: u32,
    ) -> Result<(), Error<SPI::Error>> {
        self.write(regs::DEV_IR, flags).await
    }

    /// The state of the bus. Reading it resets some of the fields, see [`ProtocolStatus`].
    pub async fn protocol_status(&mut self) -> Result<ProtocolStatus, Error<SPI::Error>> {
        Ok(ProtocolStatus::decode(self.read(regs::PSR).await?))
    }

    /// The error counters. Reading them resets [`ErrorCounters::logged`].
    pub async fn error_counters(&mut self) -> Result<ErrorCounters, Error<SPI::Error>> {
        Ok(ErrorCounters::decode(self.read(regs::ECR).await?))
    }

    /// The last frame that matched a high priority filter.
    pub async fn high_priority_status(&mut self) -> Result<HighPriorityStatus, Error<SPI::Error>> {
        Ok(HighPriorityStatus::decode(self.read(regs::HPMS).await?))
    }

    /// How many of the debug messages A, B and C have been received, in this order.
    pub async fn debug_messages(&mut self) -> Result<u8, Error<SPI::Error>> {
        Ok(status::debug_messages(self.read(regs::RXF1S).await?))
    }

    /// The level at the CAN controller's receive input.
    pub async fn is_bus_recessive(&mut self) -> Result<bool, Error<SPI::Error>> {
        Ok(self.read(regs::TEST).await? & regs::TEST_RX != 0)
    }

    /// The counter that timestamps frames, see [`Config::timestamps`].
    pub async fn timestamp(&mut self) -> Result<u16, Error<SPI::Error>> {
        Ok(self.read(regs::TSCV).await? as u16)
    }

    /// Set the timestamp counter to 0. Does nothing if [`Config::timestamps`] is [`Timestamps::Off`].
    pub async fn reset_timestamp(&mut self) -> Result<(), Error<SPI::Error>> {
        match self.config.timestamps {
            Timestamps::Off => Ok(()),
            Timestamps::BitTimes => self.write(regs::TSCV, 0).await,
            // Writing the prescaler resets the counter (DS 8.6.2.2)
            Timestamps::Clock { prescaler } => {
                self.write(regs::TIMESTAMP_PRESCALER, prescaler.into())
                    .await
            }
        }
    }

    /// What is left of the timeout period.
    pub async fn timeout_counter(&mut self) -> Result<u16, Error<SPI::Error>> {
        Ok(self.read(regs::TOCV).await? as u16)
    }

    /// Restart a [`TimeoutSource::Continuous`] timeout. Does nothing without a timeout or with another source, as those
    /// are controlled by their FIFO.
    pub async fn restart_timeout(&mut self) -> Result<(), Error<SPI::Error>> {
        match self.config.timeout {
            Some(timeout) if timeout.source == TimeoutSource::Continuous => {
                self.write(regs::TOCV, 0).await
            }
            _ => Ok(()),
        }
    }

    /// Whether the controller has stopped all bus activity (CCCR.INIT). In normal mode this means bus-off or an
    /// uncorrectable message RAM error.
    pub(crate) async fn is_stopped(&mut self) -> Result<bool, Error<SPI::Error>> {
        Ok(self.read(regs::CCCR).await? & cccr::INIT != 0)
    }

    /// Leave restricted operation mode, which the controller enters if it could not read a frame to send from the
    /// message RAM in time (DS 8.6.4.18, MRAF). Frames that would now be sent late are dropped. Returns whether it was
    /// in that mode, unless that is configured.
    pub(crate) async fn leave_restricted_operation(&mut self) -> Result<bool, Error<SPI::Error>> {
        let value = self.read(regs::CCCR).await?;
        if value & cccr::ASM == 0 || self.config.cccr() & cccr::ASM != 0 {
            return Ok(false);
        }
        self.cancel_transmissions().await?;
        self.write(regs::CCCR, value & !(cccr::CSR | cccr::CSA | cccr::ASM))
            .await?;
        if self.read(regs::CCCR).await? & cccr::ASM != 0 {
            return Err(Error::Verify(regs::CCCR));
        }
        Ok(true)
    }

    /// Clear CCCR.INIT. After a bus-off the node rejoins once it has seen 129 idle periods on the bus.
    pub(crate) async fn restart(&mut self) -> Result<(), Error<SPI::Error>> {
        let value = self.read(regs::CCCR).await?;
        if value & cccr::INIT == 0 {
            return Ok(());
        }
        self.write(regs::CCCR, value & !cccr::NON_CONFIG).await?;
        if self.is_stopped().await? {
            return Err(Error::Verify(regs::CCCR));
        }
        Ok(())
    }

    /// Read the oldest frame in an RX FIFO, or the frame in an RX buffer. `None` if there is no new one.
    ///
    /// The frame may be lost if the future is dropped before it completes. [`receive_all`](Self::receive_all) does not
    /// have this problem, and is faster if there may be several frames.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidBuffer`] if the FIFO or buffer is not configured.
    /// - [`Error::BadFifoStatus`] if the device probably lost its configuration.
    pub async fn receive(
        &mut self,
        source: RxSource,
    ) -> Result<Option<RxFrame>, Error<SPI::Error>> {
        let mut received = None;
        self.receive_up_to(1, true, source, &mut |frame| received = Some(frame.clone()))
            .await?;
        Ok(received)
    }

    /// Read every frame that is in an RX FIFO at the time of the call, oldest first, or the frame in an RX buffer.
    /// Returns how many there were.
    ///
    /// From a FIFO, as many frames as fit in the transfer buffer are read in one transaction (UG 5.3). An element is
    /// transferred whole, so do not choose a larger data size than the frames need.
    ///
    /// If the FIFO has a watermark, this also reads what arrives in the meantime, as only an empty FIFO is certain to
    /// raise the next interrupt. If it returns at least twice the number of elements, the bus is too fast for that.
    /// Call it again then.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidBuffer`] if the FIFO or buffer is not configured.
    /// - [`Error::BadFifoStatus`] if the device probably lost its configuration.
    ///
    /// Frames may already have been given to `on_frame` when this returns an error.
    pub async fn receive_all(
        &mut self,
        source: RxSource,
        on_frame: &mut impl FnMut(&RxFrame),
    ) -> Result<usize, Error<SPI::Error>> {
        self.receive_up_to(usize::MAX, true, source, on_frame).await
    }

    /// As [`receive_all`](Self::receive_all), but reads no more than `limit` frames, and only `until_empty` those that arrive in the
    /// meantime.
    pub(crate) async fn receive_up_to(
        &mut self,
        limit: usize,
        until_empty: bool,
        source: RxSource,
        on_frame: &mut impl FnMut(&RxFrame),
    ) -> Result<usize, Error<SPI::Error>> {
        self.check_configured()?;
        let layout = self.config.layout();
        let fifo = match source {
            RxSource::Buffer(index) => return self.receive_buffer(index, on_frame).await,
            RxSource::Fifo0 => Fifo {
                number: 0,
                elements: self.config.rx_fifo0.elements,
                element_bytes: self.config.rx_fifo0.data_size.element_bytes(),
                start: layout.rx_fifo0,
                control_register: regs::RXF0C,
                control: self.config.rxf0c(),
            },
            RxSource::Fifo1 => Fifo {
                number: 1,
                elements: self.config.rx_fifo1.elements,
                element_bytes: self.config.rx_fifo1.data_size.element_bytes(),
                start: layout.rx_fifo1,
                control_register: regs::RXF1C,
                control: self.config.rxf1c(),
            },
        };
        let on_element = |element: &[u8]| on_frame(&RxFrame::decode(source, element));
        self.drain_fifo(&fifo, limit, until_empty, on_element).await
    }

    /// Read up to `limit` elements. With a watermark and `until_empty`, continue until one of these is reached.
    async fn drain_fifo(
        &mut self,
        fifo: &Fifo,
        limit: usize,
        until_empty: bool,
        mut on_element: impl FnMut(&[u8]),
    ) -> Result<usize, Error<SPI::Error>> {
        // Neither the watermark interrupt nor the timeout is raised again for elements that stay in the FIFO
        let has_watermark = fifo.control >> 24 & 0x7F != 0;
        let mut total = 0;
        loop {
            let count = self.read_fifo(fifo, limit - total, &mut on_element).await?;
            total += count;
            let is_done = total == limit || !until_empty || !has_watermark || count == 0;
            if is_done || total >= 2 * usize::from(fifo.elements) {
                return Ok(total);
            }
        }
    }

    /// Hand over a FIFO's elements, oldest first, and release them in the device. Returns how many there were.
    ///
    /// Elements are handed over before they are released, so none is lost if this is interrupted. The next call then
    /// finds out whether the release happened, so none is handed over twice either.
    async fn read_fifo(
        &mut self,
        fifo: &Fifo,
        limit: usize,
        mut on_element: impl FnMut(&[u8]),
    ) -> Result<usize, Error<SPI::Error>> {
        let Some((mut index, fill_level)) = self.fifo_status(fifo).await? else {
            return Ok(0);
        };
        let element_bytes = usize::from(fifo.element_bytes);
        let total = usize::from(fill_level).min(limit);
        let mut left = total;
        while left > 0 {
            // Up to the end of the memory section. Releasing a whole FIFO at once would leave the get index as it
            // was, so an interrupted release could not be recognized.
            let count = left
                .min(usize::from(fifo.elements - index))
                .min((N - HEADER_BYTES) / element_bytes)
                .min(usize::from(fifo.elements - 1).max(1));
            let address = regs::MRAM + fifo.start + u16::from(index) * fifo.element_bytes;
            let elements = self.read_buffer(address, count * element_bytes).await?;
            elements
                .chunks_exact(element_bytes)
                .for_each(&mut on_element);

            let last = index + (count - 1) as u8;
            self.unreleased[fifo.number] = Some(Unreleased { first: index, last });
            self.release(fifo, last).await?;
            index = (last + 1) % fifo.elements;
            left -= count;
        }
        Ok(total)
    }

    /// Release a FIFO's elements up to and including this one.
    async fn release(&mut self, fifo: &Fifo, last: u8) -> Result<(), Error<SPI::Error>> {
        self.write(fifo.control_register + 8, last.into()).await?;
        self.unreleased[fifo.number] = None;
        Ok(())
    }

    /// The index of a FIFO's oldest element and the number of elements, or `None` if it is empty.
    async fn fifo_status(&mut self, fifo: &Fifo) -> Result<Option<(u8, u8)>, Error<SPI::Error>> {
        if fifo.elements == 0 {
            return Err(Error::InvalidBuffer);
        }
        loop {
            // A different configuration means that the device lost it
            let [control, status] = self.read_pair(fifo.control_register).await?;
            let fill_level = FifoStatus::decode(status).fill_level;
            if fill_level == 0 {
                self.unreleased[fifo.number] = None;
                return Ok(None);
            }
            let index = (status >> 8 & 0x3F) as u8;
            if fill_level > fifo.elements || index >= fifo.elements || control != fifo.control {
                return Err(Error::BadFifoStatus);
            }
            // With a single element, a new one cannot be told from the old one. Rather repeat one than lose one.
            match self.unreleased[fifo.number] {
                Some(Unreleased { first, last })
                    if fifo.elements > 1 && (first..=last).contains(&index) =>
                {
                    self.release(fifo, last).await?;
                }
                _ => {
                    self.unreleased[fifo.number] = None;
                    return Ok(Some((index, fill_level)));
                }
            }
        }
    }

    /// Returns the number of frames, which is at most one.
    async fn receive_buffer(
        &mut self,
        index: u8,
        on_frame: &mut impl FnMut(&RxFrame),
    ) -> Result<usize, Error<SPI::Error>> {
        let buffers = self.config.rx_buffers;
        if index >= buffers.count {
            return Err(Error::InvalidBuffer);
        }
        let register = if index < 32 { regs::NDAT1 } else { regs::NDAT2 };
        let bit = 1 << (index % 32);
        if self.read(register).await? & bit == 0 {
            return Ok(0);
        }

        let bytes = buffers.data_size.element_bytes();
        let address = regs::MRAM + self.config.layout().rx_buffers + u16::from(index) * bytes;
        let element = self.read_buffer(address, bytes.into()).await?;
        on_frame(&RxFrame::decode(RxSource::Buffer(index), element));
        // Last, as in UG table 19: if this is interrupted, the frame is read again. The device does not overwrite the
        // frame until this, unlike what UG 4.2.6 says.
        self.write(register, bit).await?;
        Ok(1)
    }

    /// The RX buffers with a new frame, one bit per buffer.
    pub async fn new_rx_buffers(&mut self) -> Result<u64, Error<SPI::Error>> {
        let count = self.config.rx_buffers.count;
        if count == 0 {
            return Ok(0);
        }
        let [low, high] = self.read_pair(regs::NDAT1).await?;
        let buffers = u64::from(high) << 32 | u64::from(low);
        // Ignore buffers that do not exist
        Ok(buffers & ((1_u128 << count) - 1) as u64)
    }

    /// The fill state of an RX FIFO.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidBuffer`] for an [`RxSource::Buffer`]. See [`new_rx_buffers`](Self::new_rx_buffers) for those.
    pub async fn rx_fifo_status(
        &mut self,
        source: RxSource,
    ) -> Result<FifoStatus, Error<SPI::Error>> {
        let register = match source {
            RxSource::Fifo0 => regs::RXF0S,
            RxSource::Fifo1 => regs::RXF1S,
            RxSource::Buffer(_) => return Err(Error::InvalidBuffer),
        };
        Ok(FifoStatus::decode(self.read(register).await?))
    }

    /// Read the oldest TX event, or `None` if there is none. As with [`receive`](Self::receive), it may be lost if the
    /// future is dropped.
    ///
    /// # Errors
    ///
    /// As [`take_tx_events`](Self::take_tx_events).
    pub async fn take_tx_event(&mut self) -> Result<Option<TxEvent>, Error<SPI::Error>> {
        let mut event = None;
        self.take_tx_events_up_to(1, &mut |next| event = Some(next))
            .await?;
        Ok(event)
    }

    /// Read every TX event there is at the time of the call, oldest first. Returns how many there were.
    ///
    /// If the FIFO has a watermark, this also reads what is stored in the meantime, as
    /// [`receive_all`](Self::receive_all) does.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidBuffer`] if [`Config::tx_events`] has no elements.
    /// - [`Error::BadFifoStatus`] if the device probably lost its configuration.
    ///
    /// Events may already have been given to `on_event` when this returns an error.
    pub async fn take_tx_events(
        &mut self,
        on_event: &mut impl FnMut(TxEvent),
    ) -> Result<usize, Error<SPI::Error>> {
        self.take_tx_events_up_to(usize::MAX, on_event).await
    }

    async fn take_tx_events_up_to(
        &mut self,
        limit: usize,
        on_event: &mut impl FnMut(TxEvent),
    ) -> Result<usize, Error<SPI::Error>> {
        self.check_configured()?;
        let fifo = Fifo {
            number: 2,
            elements: self.config.tx_events.elements,
            element_bytes: ELEMENT_HEADER_BYTES as u16,
            start: self.config.layout().tx_events,
            control_register: regs::TXEFC,
            control: self.config.txefc(),
        };
        let on_element = |element: &[u8]| on_event(TxEvent::decode(element));
        self.drain_fifo(&fifo, limit, true, on_element).await
    }

    /// Send a frame from a dedicated TX buffer, or from a shared one if those are sent by priority. This does not wait
    /// until it is sent, see [`tx_status`](Self::tx_status).
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidBuffer`] if there is no such buffer, or if it is a shared one with [`TxOrder::Fifo`].
    /// - [`Error::InvalidFrame`] if the configuration does not [allow](Config::allows) the frame.
    /// - [`Error::TxPending`] if the buffer's previous frame has not been sent.
    pub async fn transmit(&mut self, buffer: u8, frame: &TxFrame) -> Result<(), Error<SPI::Error>> {
        self.check_configured()?;
        let buffers = self.config.tx_buffers;
        let usable = match buffers.order {
            TxOrder::Fifo => buffers.dedicated,
            TxOrder::Priority => buffers.count(),
        };
        if buffer >= usable {
            return Err(Error::InvalidBuffer);
        }
        self.check_frame(frame)?;
        if self.read(regs::TXBRP).await? & 1 << buffer != 0 {
            return Err(Error::TxPending);
        }
        self.send(buffer, 1 << buffer, &mut || Some(frame)).await?;
        Ok(())
    }

    /// Send a frame from the next free shared TX buffer. Returns the buffer's index, without waiting until the frame is
    /// sent.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidBuffer`] if there are no shared buffers.
    /// - [`Error::InvalidFrame`] if the configuration does not [allow](Config::allows) the frame.
    /// - [`Error::TxFull`] if all shared buffers are in use.
    /// - [`Error::BadFifoStatus`] if the device probably lost its configuration.
    pub async fn queue(&mut self, frame: &TxFrame) -> Result<u8, Error<SPI::Error>> {
        self.check_shared_buffers(core::slice::from_ref(frame))?;
        let (buffer, _) = self.next_buffer().await?.ok_or(Error::TxFull)?;
        self.send(buffer, 1 << buffer, &mut || Some(frame)).await?;
        Ok(buffer)
    }

    /// Send as many of these frames as there are free shared TX buffers, starting with the first. Returns how many
    /// that are.
    ///
    /// This takes fewer transactions than queueing them one by one: the frames are written together as far as the
    /// transfer buffer allows, and requested with one write (DS 8.6.4.43). With [`TxOrder::Fifo`] they are sent in this
    /// order.
    ///
    /// If all buffers are in use, this returns 0 and not [`Error::TxFull`].
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidBuffer`] if there are no shared buffers.
    /// - [`Error::InvalidFrame`] if the configuration does not [allow](Config::allows) one of the frames. None is sent
    ///   then.
    /// - [`Error::BadFifoStatus`] if the device probably lost its configuration.
    pub async fn queue_all(&mut self, frames: &[TxFrame]) -> Result<usize, Error<SPI::Error>> {
        self.check_shared_buffers(frames)?;
        if frames.is_empty() {
            return Ok(0);
        }
        let mut frames = frames.iter();
        Ok(self.queue_from(&mut || frames.next()).await?.count)
    }

    /// As [`queue_all`](Self::queue_all), but only takes as many frames as there is room for. The caller checks them
    /// with [`Config::allows`].
    pub(crate) async fn queue_from<F: Borrow<TxFrame>>(
        &mut self,
        next_frame: &mut impl FnMut() -> Option<F>,
    ) -> Result<Queued, Error<SPI::Error>> {
        let Some((next, free_level)) = self.next_buffer().await? else {
            return Ok(Queued {
                count: 0,
                is_full: true,
            });
        };
        let shared = self.config.tx_buffers.shared_mask();
        let free = match self.config.tx_buffers.order {
            // Consecutive ones, starting with the next (DS 8.6.4.40)
            TxOrder::Fifo => {
                if free_level > self.config.tx_buffers.shared {
                    return Err(Error::BadFifoStatus);
                }
                let mut free = 0;
                let mut buffer = next;
                for _ in 0..free_level {
                    free |= 1 << buffer;
                    buffer = self.buffer_after(buffer);
                }
                free
            }
            // The free level is not available
            TxOrder::Priority => shared & !self.read(regs::TXBRP).await?,
        };
        self.send(next, free, next_frame).await
    }

    fn check_shared_buffers(&self, frames: &[TxFrame]) -> Result<(), Error<SPI::Error>> {
        if self.config.tx_buffers.shared == 0 {
            return Err(Error::InvalidBuffer);
        }
        frames.iter().try_for_each(|frame| self.check_frame(frame))
    }

    /// The next free shared TX buffer and, for a FIFO, the number of free ones. `None` if there is none.
    async fn next_buffer(&mut self) -> Result<Option<(u8, u8)>, Error<SPI::Error>> {
        self.check_configured()?;
        let buffers = self.config.tx_buffers;
        let status = self.read(regs::TXFQS).await?;
        if status & regs::TXFQS_FULL != 0 {
            return Ok(None);
        }
        let buffer = (status >> 16 & 0x1F) as u8;
        if !(buffers.dedicated..buffers.count()).contains(&buffer) {
            return Err(Error::BadFifoStatus);
        }
        Ok(Some((buffer, (status & 0x3F) as u8)))
    }

    /// The shared TX buffer that follows this one.
    fn buffer_after(&self, buffer: u8) -> u8 {
        let buffers = &self.config.tx_buffers;
        if buffer + 1 == buffers.count() {
            buffers.dedicated
        } else {
            buffer + 1
        }
    }

    fn check_frame(&self, frame: &TxFrame) -> Result<(), Error<SPI::Error>> {
        if self.config.allows(frame) {
            Ok(())
        } else {
            Err(Error::InvalidFrame)
        }
    }

    /// Write frames to TX buffers and request their transmission. They go in the `free` buffers, starting with `next`.
    /// Takes no more frames than fit.
    async fn send<F: Borrow<TxFrame>>(
        &mut self,
        mut next: u8,
        mut free: u32,
        next_frame: &mut impl FnMut() -> Option<F>,
    ) -> Result<Queued, Error<SPI::Error>> {
        let size = usize::from(self.config.tx_buffers.data_size.element_bytes());
        let start = regs::MRAM + self.config.layout().tx_buffers;
        let mut requests: u32 = 0;
        let mut frame = if free != 0 { next_frame() } else { None };
        while frame.is_some() {
            while free & 1 << next == 0 {
                next = self.buffer_after(next);
            }
            // As many adjacent buffers as fit in one transaction. The last one is only written as
            // far as needed, and the bytes after the others' data do not matter.
            let first = next;
            let mut length = 0;
            for offset in (0..=N - HEADER_BYTES - size).step_by(size) {
                if next == 32 || free & 1 << next == 0 {
                    break;
                }
                let Some(current) = &frame else { break };
                let element = &mut self.data(offset + size)[offset..];
                length = offset + current.borrow().encode(element);
                free &= !(1 << next);
                requests |= 1 << next;
                next += 1;
                frame = if free != 0 { next_frame() } else { None };
            }
            self.write_buffer(start + u16::from(first) * size as u16, length)
                .await?;
            if next == self.config.tx_buffers.count() {
                next = self.config.tx_buffers.dedicated;
            }
        }
        if requests != 0 {
            self.write(regs::TXBAR, requests).await?;
        }
        Ok(Queued {
            count: requests.count_ones() as usize,
            is_full: free == 0,
        })
    }

    /// What became of the last frame in a TX buffer.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidBuffer`] if there is no such buffer.
    pub async fn tx_status(&mut self, buffer: u8) -> Result<TxStatus, Error<SPI::Error>> {
        if buffer >= self.config.tx_buffers.count() {
            return Err(Error::InvalidBuffer);
        }
        let bit = 1 << buffer;
        Ok(if self.read(regs::TXBRP).await? & bit != 0 {
            TxStatus::Pending
        } else if self.read(regs::TXBTO).await? & bit != 0 {
            TxStatus::Sent
        } else if self.read(regs::TXBCF).await? & bit != 0 {
            TxStatus::NotSent
        } else {
            TxStatus::Unused
        })
    }

    /// Request the cancellation of the frame in a TX buffer. If it is being sent, that is completed first:
    /// [`tx_status`](Self::tx_status) tells the result.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidBuffer`] if there is no such buffer.
    pub async fn cancel(&mut self, buffer: u8) -> Result<(), Error<SPI::Error>> {
        if buffer >= self.config.tx_buffers.count() {
            return Err(Error::InvalidBuffer);
        }
        self.write(regs::TXBCR, 1 << buffer).await
    }

    /// Drop every frame that has not been sent yet. Returns whether none is left.
    pub async fn cancel_transmissions(&mut self) -> Result<bool, Error<SPI::Error>> {
        let pending = self.read(regs::TXBRP).await?;
        if pending == 0 {
            return Ok(true);
        }
        self.write(regs::TXBCR, pending).await?;
        Ok(self.read(regs::TXBRP).await? == 0)
    }

    /// Pulse RST for more than 30 us, then wait until the device can be accessed.
    async fn hardware_reset(&mut self) {
        let Ok(()) = self.reset.set_high();
        self.delay.delay_us(50).await;
        let Ok(()) = self.reset.set_low();
        self.delay.delay_us(PIN_RESET_TIME_US).await;
    }

    /// Set CCCR.CCE and CCCR.INIT, making the protected registers writable.
    async fn unlock(&mut self) -> Result<(), Error<SPI::Error>> {
        const UNLOCKED: u32 = cccr::CCE | cccr::INIT;
        let config = self.read(regs::CCCR).await? & !cccr::NON_CONFIG;
        for _ in 0..CCCR_ATTEMPTS {
            self.write(regs::CCCR, config | UNLOCKED).await?;
            if self.read(regs::CCCR).await? & UNLOCKED == UNLOCKED {
                return Ok(());
            }
        }
        Err(Error::Verify(regs::CCCR))
    }

    /// Clear CCCR.CCE and CCCR.INIT.
    async fn lock(&mut self) -> Result<(), Error<SPI::Error>> {
        for _ in 0..CCCR_ATTEMPTS {
            let value = self.read(regs::CCCR).await?;
            if value & cccr::CCE == 0 {
                return Ok(());
            }
            self.write(regs::CCCR, value & !cccr::NON_CONFIG).await?;
        }
        if self.read(regs::CCCR).await? & cccr::CCE == 0 {
            return Ok(());
        }
        Err(Error::Verify(regs::CCCR))
    }

    async fn write_verified(&mut self, address: u16, value: u32) -> Result<(), Error<SPI::Error>> {
        self.write(address, value).await?;
        if self.read(address).await? != value {
            return Err(Error::Verify(address));
        }
        Ok(())
    }

    async fn write(&mut self, address: u16, value: u32) -> Result<(), Error<SPI::Error>> {
        self.data(4).copy_from_slice(&value.to_be_bytes());
        self.write_buffer(address, 4).await
    }

    async fn read(&mut self, address: u16) -> Result<u32, Error<SPI::Error>> {
        let words = self.read_buffer(address, 4).await?.as_chunks::<4>().0;
        Ok(u32::from_be_bytes(words[0]))
    }

    /// Read two adjacent registers.
    async fn read_pair(&mut self, address: u16) -> Result<[u32; 2], Error<SPI::Error>> {
        let words = self.read_buffer(address, 8).await?.as_chunks::<4>().0;
        Ok([u32::from_be_bytes(words[0]), u32::from_be_bytes(words[1])])
    }

    /// The part of the buffer for the first `length` data bytes.
    fn data(&mut self, length: usize) -> &mut [u8] {
        &mut self.buffer[HEADER_BYTES..HEADER_BYTES + length]
    }

    /// Write whole 32-bit words from the [`data`](Self::data) part of the buffer.
    async fn write_buffer(&mut self, address: u16, length: usize) -> Result<(), Error<SPI::Error>> {
        self.begin(OPCODE_WRITE, address, length).await?;
        let result = self.spi.write(&self.buffer[..HEADER_BYTES + length]).await;
        self.transferring = false;
        Ok(result?)
    }

    /// Read whole 32-bit words.
    async fn read_buffer(
        &mut self,
        address: u16,
        length: usize,
    ) -> Result<&[u8], Error<SPI::Error>> {
        self.begin(OPCODE_READ, address, length).await?;
        let transfer = &mut self.buffer[..HEADER_BYTES + length];
        let result = self.spi.transfer_in_place(transfer).await;
        self.transferring = false;
        result?;
        Ok(self.data(length))
    }

    async fn begin(
        &mut self,
        opcode: u8,
        address: u16,
        length: usize,
    ) -> Result<(), Error<SPI::Error>> {
        if self.transferring {
            // An SPI driver may leave chip select asserted if its future is dropped. The device would take the next
            // header for more data. An empty transaction deasserts it.
            self.spi.transaction(&mut []).await?;
        }
        self.buffer[..HEADER_BYTES].copy_from_slice(&header(opcode, address, length));
        self.transferring = true;
        Ok(())
    }
}

fn header(opcode: u8, address: u16, bytes: usize) -> [u8; HEADER_BYTES] {
    let [high, low] = address.to_be_bytes();
    [opcode, high, low, (bytes / 4) as u8]
}

fn is_known_id(id: &[u8; 8]) -> bool {
    id.starts_with(b"TCAN45")
}

#[cfg(test)]
mod tests {
    use std::{vec, vec::Vec};

    use super::*;
    use crate::{
        config::{
            DataSize, Operation, Pins, RxBuffers, RxFifo, Timeout, TxBuffers, TxEvents, Watchdog,
            WatchdogAction, WatchdogTimeout,
        },
        filter::{Action, ExtendedFilter, StandardFilter},
        frame::Id,
        sim::{BusFrame, CONFIG, Driver, Sim, SimError, on_bus, poll_times},
        status::HighPriorityStorage,
    };

    const STANDARD: Id = Id::Standard(0x700);

    fn classic(id: Id, data: &[u8]) -> TxFrame {
        TxFrame::classic(id, data).unwrap()
    }

    #[test]
    fn every_variant_is_known() {
        for id in [b"TCAN4550", b"TCAN4551", b"TCAN4552", b"TCAN4553"] {
            assert!(is_known_id(id));
        }
        assert!(!is_known_id(&[0; 8]));
        assert!(!is_known_id(&[0xFF; 8]));
    }

    #[test]
    fn device_id_and_revision_are_read_in_order() {
        let mut tcan = Sim::new().driver();
        assert_eq!(&tcan.device_id().unwrap(), b"TCAN4550");
        let revision = tcan.revision().unwrap();
        assert_eq!((revision.major, revision.minor), (2, 1));
    }

    #[test]
    fn configuration_writes_the_expected_registers() {
        let sim = Sim::new();
        sim.driver().configure().unwrap();

        // Independent values: worked out by hand from the datasheet tables
        for (register, value) in [
            (0x101C, 0x1E00_3E0F), // NBTP: 500 kbps
            (0x100C, 0x0080_0E33), // DBTP: 2 Mbps
            (0x1048, 0x0000_1000), // TDCR
            (0x1080, 0x0000_002B), // GFC
            (0x1084, 0x0002_0000), // SIDFC: 2 filters at 0
            (0x10A0, 0x0005_0008), // RXF0C: 5 elements at 8
            (0x10C0, 0x4200_0170), // TXBC: 2 queue buffers at 368
            (0x10BC, 0x0000_0777), // RXESC
            (0x10C8, 0x0000_0007), // TXESC
            (0x1054, 0x0222_020D), // IE
            (0x1058, 0),           // ILS
            (0x105C, 0x0000_0001), // ILE
            (0x10E0, 0x0000_0003), // TXBTIE
            (0x0830, 0xFFFF_3AFF), // Device interrupt enable. The reserved bits read 1
            (0x8000, 0x8F08_07FF), // Filter for 0x708
            (0x8004, 0x8F58_07FF), // Filter for 0x758
            (0x0800, 0xC808_0460), // Modes: standby, watchdog off
            (0x0820, 0),           // Device interrupts cleared, PWRON included
        ] {
            assert_eq!(sim.reg(register), value, "register {register:#06X}");
        }
        assert_eq!(sim.corrupted_words(), 0); // All of the message RAM was written
        // FDOE, BRSE, DAR; locked. CSR, CSA and INIT read 1 in standby (DS table 31)
        assert_eq!(sim.reg(0x1018), 0x0359);
        assert_eq!(sim.driver().mode().unwrap(), Mode::Standby);
    }

    #[test]
    fn optional_features_are_written() {
        let config = Config {
            interrupts: CanInterrupts::TIMEOUT,
            line1_interrupts: CanInterrupts::RX_FIFO0_NEW,
            device_interrupts: DeviceInterrupts::CAN_SILENT | DeviceInterrupts::POWER_ON,
            masked_spi_errors: SpiErrors::READ_UNDERFLOW,
            ram_watchdog: 0x55,
            extended_id_mask: 0x1FFF_FF00,
            timestamps: Timestamps::Clock { prescaler: 5 },
            timeout: Some(Timeout {
                source: TimeoutSource::Continuous,
                period: 1000,
            }),
            operation: Operation::InternalLoopback,
            watchdog: Some(Watchdog {
                timeout: WatchdogTimeout::S3,
                action: WatchdogAction::PulseInhibit,
            }),
            pins: Pins {
                nwkrq_open_drain: true,
                ..CONFIG.pins
            },
            ..CONFIG
        };
        let sim = Sim::new();
        sim.driver_with(config).configure().unwrap();
        for (register, value) in [
            (0x0010, 0x0001_0000), // SPI error mask
            (0x0804, 5),
            (0x0830, 0xFFFF_3EFF), // Only the maskable ones
            (0x1010, 0x0000_0090), // Loopback. The highest bit is the recessive bus
            (0x1014, 0x0000_0055),
            (0x1020, 0x0000_0002),
            (0x1028, 0x03E8_0001),
            (0x1054, 0x0226_000D),
            (0x1058, 0x0000_0001),
            (0x105C, 0x0000_0003), // Both lines
            (0x1090, 0x1FFF_FF00),
            (0x0800, 0xE809_0468),
        ] {
            assert_eq!(sim.reg(register), value, "register {register:#06X}");
        }
    }

    #[test]
    fn unpowered_device_is_reported_without_being_configured() {
        for level in [0x00, 0xFF] {
            let sim = Sim::new();
            sim.set_unpowered(Some(level));
            let result = sim.driver().configure();
            assert_eq!(result, Err(Error::NotResponding([level; 8])));
        }
    }

    #[test]
    fn received_frame_is_decoded_and_acknowledged() {
        let (sim, mut tcan) = on_bus(Config {
            timestamps: Timestamps::BitTimes,
            ..CONFIG
        });
        assert_eq!(tcan.receive(RxSource::Fifo0).unwrap(), None);

        sim.set_timestamp(0x1234);
        sim.receive(0x708, &[0x10, 0x22, 0x62, 0x10, 0x7B, 0x00, 0x4D, 0x04]);
        sim.receive(0x758, &[1, 2, 3, 4, 5]);
        sim.receive(0x709, &[1]); // Matches no filter
        assert_eq!(tcan.rx_fifo_status(RxSource::Fifo0).unwrap().fill_level, 2);

        let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
        assert_eq!((frame.id, frame.filter), (Id::Standard(0x708), Some(0)));
        assert_eq!((frame.source, frame.timestamp), (RxSource::Fifo0, 0x1234));
        assert_eq!(
            frame.data(),
            [0x10, 0x22, 0x62, 0x10, 0x7B, 0x00, 0x4D, 0x04]
        );
        let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
        assert_eq!((frame.id, frame.filter), (Id::Standard(0x758), Some(1)));
        assert_eq!(frame.data(), [1, 2, 3, 4, 5]);
        assert_eq!(tcan.receive(RxSource::Fifo0).unwrap(), None);
    }

    #[test]
    fn receive_wraps_around_the_fifo() {
        let (sim, mut tcan) = on_bus(CONFIG);
        for i in 0..12 {
            sim.receive(0x708, &[i; 8]);
            let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            assert_eq!(frame.data(), [i; 8]);
        }
    }

    #[test]
    fn garbage_fifo_status_is_an_error() {
        let (sim, mut tcan) = on_bus(CONFIG);
        sim.set_unpowered(Some(0xFF));
        assert_eq!(tcan.receive(RxSource::Fifo0), Err(Error::BadFifoStatus));

        // Only the fill level or the get index is wrong (DS table 56), so the configuration still matches
        for (mask, value) in [(0x7F, 0x7F), (0x3F << 8, 0x3F << 8)] {
            let (sim, mut tcan) = on_bus(CONFIG);
            sim.receive(0x708, &[1]);
            sim.set_stuck(regs::RXF0S, mask, value);
            assert_eq!(tcan.receive(RxSource::Fifo0), Err(Error::BadFifoStatus));
            sim.set_stuck(regs::RXF0S, 0, 0);
            assert!(tcan.receive(RxSource::Fifo0).unwrap().is_some());
        }
    }

    /// With 4 elements of 72 bytes.
    const FD_CONFIG: Config = Config {
        rx_fifo0: RxFifo::new(4, DataSize::Bytes64),
        tx_buffers: TxBuffers {
            dedicated: 0,
            shared: 5,
            order: TxOrder::Fifo,
            data_size: DataSize::Bytes64,
        },
        ..Config::DEFAULT
    }
    .validated();

    #[test]
    fn full_fifo_is_read_in_bursts() {
        // Every start position, so with and without wrapping around, and every fill level
        for skip in 0..4 {
            for count in 0..=4 {
                let (sim, mut tcan) = on_bus(FD_CONFIG);
                for _ in 0..skip {
                    sim.receive_frame(&BusFrame::fd(STANDARD, &[0; 64]));
                    tcan.receive(RxSource::Fifo0).unwrap().unwrap();
                }
                for i in 0..count {
                    sim.receive_frame(&BusFrame::fd(STANDARD, &[i; 64]));
                }
                let mut received = vec![];
                let result = tcan.receive_all(RxSource::Fifo0, &mut |frame| {
                    assert_eq!(frame.data(), [frame.data()[0]; 64]);
                    received.push(frame.data()[0]);
                });
                assert_eq!(result, Ok(count.into()));
                assert_eq!(received, Vec::from_iter(0..count));
                assert_eq!(tcan.receive(RxSource::Fifo0).unwrap(), None);
            }
        }
    }

    /// With everything full, and buffers that hold a whole number of elements or not.
    #[test]
    fn transfers_are_split_to_fit_in_any_buffer() {
        fn check<const N: usize>() {
            for (data_size, bytes, received, sent) in [
                (DataSize::Bytes64, 64, 14, 14),
                (DataSize::Bytes8, 8, 64, 32),
            ] {
                let sim = Sim::new();
                let config = Config {
                    rx_fifo0: RxFifo::new(received, data_size),
                    tx_buffers: TxBuffers {
                        dedicated: 0,
                        shared: sent,
                        order: TxOrder::Fifo,
                        data_size,
                    },
                    ..Config::DEFAULT
                };
                let mut tcan = sim.driver_with(config).with_buffer::<N>();
                tcan.configure().unwrap();
                tcan.set_mode(Mode::Normal).unwrap();

                let data = |i: u8| vec![i; bytes];
                (0..received).for_each(|i| sim.receive_frame(&BusFrame::fd(STANDARD, &data(i))));
                let mut next = 0;
                let result = tcan.receive_all(RxSource::Fifo0, &mut |frame| {
                    assert_eq!(frame.data(), data(next), "{N}");
                    next += 1;
                });
                assert_eq!(result, Ok(received.into()));

                let frames: Vec<_> = (0..sent)
                    .map(|i| TxFrame::fd(STANDARD, &data(i), true).unwrap())
                    .collect();
                assert_eq!(tcan.queue_all(&frames), Ok(sent.into()));
                let on_bus = sim.sent();
                assert!(
                    (0..sent).map(data).eq(on_bus.into_iter().map(|f| f.data)),
                    "{N}"
                );
            }
        }
        check::<76>();
        check::<80>();
        check::<140>();
        check::<144>();
        check::<148>();
        check::<{ DEFAULT_BUFFER_BYTES }>();
        check::<1008>();
        check::<1012>();
        check::<{ MAX_BUFFER_BYTES }>();
    }

    #[test]
    fn bursts_take_few_transactions() {
        let config = Config {
            rx_fifo0: RxFifo::new(15, DataSize::Bytes64),
            ..FD_CONFIG
        };
        let sim = Sim::new();
        let mut tcan = sim.driver_with(config).with_buffer::<1012>();
        tcan.configure().unwrap();
        tcan.set_mode(Mode::Normal).unwrap();
        for _ in 0..14 {
            sim.receive_frame(&BusFrame::fd(STANDARD, &[0; 64]));
        }
        let (transactions, bytes) = sim.traffic();
        assert_eq!(tcan.receive_all(RxSource::Fifo0, &mut |_| {}), Ok(14));
        let after = sim.traffic();
        // Status, frames and release
        assert_eq!(after.0 - transactions, 3);
        assert_eq!(after.1 - bytes, 12 + 4 + 14 * 72 + 8);

        let frames = vec![TxFrame::fd(STANDARD, &[0; 64], true).unwrap(); 5];
        assert_eq!(tcan.queue_all(&frames), Ok(5));
        // Status, frames and request
        assert_eq!(sim.traffic().0 - after.0, 3);
    }

    #[test]
    fn queue_all_uses_the_free_buffers_in_order() {
        for order in [TxOrder::Fifo, TxOrder::Priority] {
            for skip in 0..4 {
                let mut config = FULL;
                config.tx_buffers.order = order;
                let (sim, mut tcan) = on_bus(config);
                for _ in 0..skip {
                    tcan.queue(&classic(STANDARD, &[])).unwrap();
                }
                sim.set_bus_busy(true);
                // One of the three is taken. The lengths differ to show that nothing is overwritten
                let frame = |i: u8| TxFrame::fd(STANDARD, &[i; 64][..16 * usize::from(i)], true);
                let frames: Vec<_> = (1..=4).map(|i| frame(i).unwrap()).collect();
                assert_eq!(tcan.queue_all(&frames[..1]), Ok(1));
                assert_eq!(tcan.queue_all(&frames[1..]), Ok(2));
                assert_eq!(tcan.queue_all(&frames[3..]), Ok(0));
                assert_eq!(tcan.queue_all(&[]), Ok(0));
                sim.set_bus_busy(false);
                let mut sent = sim.sent().split_off(skip);
                if order == TxOrder::Priority {
                    sent.sort_by_key(|frame| frame.data.len()); // All have the same ID
                }
                let expected: Vec<_> = (1..=3)
                    .map(|i| BusFrame::fd(STANDARD, &[i; 64][..16 * usize::from(i)]))
                    .collect();
                assert_eq!(sent, expected);
            }
        }
    }

    /// Drop the future at every point, both before and after the device has executed a transaction, and continue.
    #[test]
    fn interrupted_reception_neither_loses_nor_repeats_frames() {
        for skip in 0..4 {
            for polls in 0.. {
                let sim = Sim::new();
                let mut tcan = sim.async_driver(FD_CONFIG);
                tcan.configure().unwrap_now();
                tcan.set_mode(Mode::Normal).unwrap_now();
                let mut received = vec![];
                let mut store = |frame: &RxFrame| received.push(frame.data()[0]);
                let send = |i: u8| sim.receive_frame(&BusFrame::fd(STANDARD, &[i; 64]));
                for i in 0..skip {
                    send(i);
                    tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
                }
                (skip..skip + 4).for_each(send);

                let result = poll_times(tcan.receive_all(RxSource::Fifo0, &mut store), polls);
                // Fill the FIFO up again, which makes the get index ambiguous if it was released as a whole
                let free = 4 - (sim.reg(regs::RXF0S) & 0x7F) as u8;
                (skip + 4..skip + 4 + free).for_each(send);
                tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
                tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
                assert_eq!(
                    received,
                    Vec::from_iter(0..skip + 4 + free),
                    "{polls} polls"
                );
                if result.is_some() {
                    assert!(polls > 8);
                    break;
                }
            }
        }
    }

    const COALESCED: Config = Config {
        rx_fifo0: RxFifo {
            watermark: 3,
            ..RxFifo::new(6, DataSize::Bytes8)
        },
        timeout: Some(Timeout {
            source: TimeoutSource::RxFifo0,
            period: 8000,
        }),
        ..Config::DEFAULT
    }
    .validated();

    #[test]
    fn watermark_and_timeout_raise_the_interrupt() {
        let (sim, mut tcan) = on_bus(COALESCED);
        for _ in 0..3 {
            // Enough frames
            sim.receive(0x700, &[]);
            sim.receive(0x700, &[]);
            assert!(!sim.interrupt_asserted());
            sim.receive(0x700, &[]);
            assert!(sim.interrupt_asserted());
            tcan.take_interrupts().unwrap();
            assert_eq!(tcan.receive_all(RxSource::Fifo0, &mut |_| {}), Ok(3));
            assert!(!sim.interrupt_asserted());

            // Too few
            sim.receive(0x700, &[]);
            assert!(!sim.interrupt_asserted());
            sim.expire_timeout();
            assert!(sim.interrupt_asserted());
            let flags = tcan.take_interrupts().unwrap();
            assert!(flags.intersects(CanInterrupts::TIMEOUT));
            assert_eq!(tcan.receive_all(RxSource::Fifo0, &mut |_| {}), Ok(1));
        }
    }

    #[test]
    fn frames_that_arrive_while_reading_are_not_forgotten() {
        for transactions in 1..12 {
            for count in 1..=3 {
                let (sim, mut tcan) = on_bus(COALESCED);
                sim.receive(0x700, &[0]);
                sim.expire_timeout(); // The counter now stands still until the FIFO is empty
                for i in 1..=count {
                    sim.receive_after(transactions, BusFrame::classic(STANDARD, &[i]));
                }
                tcan.take_interrupts().unwrap();
                let mut received = 0;
                tcan.receive_all(RxSource::Fifo0, &mut |_| received += 1)
                    .unwrap();
                while sim.traffic().0 < 100 {
                    tcan.device_id().unwrap(); // Until the last has arrived
                }
                sim.expire_timeout();
                if sim.interrupt_asserted() {
                    tcan.take_interrupts().unwrap();
                    tcan.receive_all(RxSource::Fifo0, &mut |_| received += 1)
                        .unwrap();
                }
                assert_eq!(received, 1 + count, "{transactions} transactions");
            }
        }
    }

    #[test]
    fn no_more_frames_are_received_than_asked_for() {
        for limit in 1..8 {
            let sim = Sim::new();
            let mut tcan = sim.async_driver(COALESCED);
            tcan.configure().unwrap_now();
            tcan.set_mode(Mode::Normal).unwrap_now();
            sim.receive(0x700, &[]);
            for i in 1..40 {
                sim.receive_after(i, BusFrame::classic(STANDARD, &[]));
            }
            let mut received = 0;
            let mut store = |_: &RxFrame| received += 1;
            let count = tcan
                .receive_up_to(limit, true, RxSource::Fifo0, &mut store)
                .unwrap_now();
            assert_eq!((count, received), (limit, limit));
        }
    }

    #[test]
    fn single_frames_are_received_with_a_watermark() {
        let (sim, mut tcan) = on_bus(COALESCED);
        (0..3).for_each(|i| sim.receive(0x700, &[i]));
        for i in 0..3 {
            let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            assert_eq!(frame.data(), [i]);
        }
        assert_eq!(tcan.receive(RxSource::Fifo0).unwrap(), None);
    }

    #[test]
    fn reading_ends_even_if_frames_arrive_faster() {
        let (sim, mut tcan) = on_bus(COALESCED);
        sim.receive(0x700, &[]);
        for i in 1..1000 {
            sim.receive_after(i, BusFrame::classic(STANDARD, &[]));
        }
        let count = tcan.receive_all(RxSource::Fifo0, &mut |_| {}).unwrap();
        assert!((12..=18).contains(&count));
    }

    /// With one element, a new frame cannot be told from the old one.
    #[test]
    fn interrupted_reception_from_a_single_element_may_only_repeat() {
        for polls in 0..12 {
            let sim = Sim::new();
            let mut tcan = sim.async_driver(Config {
                rx_fifo0: RxFifo::new(1, DataSize::Bytes8),
                ..Config::DEFAULT
            });
            tcan.configure().unwrap_now();
            tcan.set_mode(Mode::Normal).unwrap_now();
            let mut received = vec![];
            let mut store = |frame: &RxFrame| received.push(frame.data()[0]);
            sim.receive(0x700, &[1]);
            let _ = poll_times(tcan.receive_all(RxSource::Fifo0, &mut store), polls);
            tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
            sim.receive(0x700, &[2]);
            tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
            received.dedup();
            assert_eq!(received, [1, 2], "{polls} polls");

            // Now with a new frame before the next call
            received.clear();
            let mut store = |frame: &RxFrame| received.push(frame.data()[0]);
            sim.receive(0x700, &[3]);
            let _ = poll_times(tcan.receive_all(RxSource::Fifo0, &mut store), polls);
            let is_free = sim.reg(regs::RXF0S) & 0x7F == 0;
            if is_free {
                sim.receive(0x700, &[4]);
            }
            tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
            received.dedup();
            assert_eq!(received, if is_free { &[3, 4][..] } else { &[3] });
        }
    }

    #[test]
    fn configuring_forgets_an_interrupted_reception() {
        for polls in 0..12 {
            let sim = Sim::new();
            let mut tcan = sim.async_driver(FD_CONFIG);
            tcan.configure().unwrap_now();
            tcan.set_mode(Mode::Normal).unwrap_now();
            (0..3).for_each(|i| sim.receive(0x700, &[i]));
            let _ = poll_times(tcan.receive_all(RxSource::Fifo0, &mut |_| {}), polls);

            tcan.configure().unwrap_now();
            tcan.set_mode(Mode::Normal).unwrap_now();
            (3..6).for_each(|i| sim.receive(0x700, &[i]));
            let mut received = vec![];
            let mut store = |frame: &RxFrame| received.push(frame.data()[0]);
            tcan.receive_all(RxSource::Fifo0, &mut store).unwrap_now();
            assert_eq!(received, [3, 4, 5], "{polls} polls");
        }
    }

    #[test]
    fn fifo_with_a_different_configuration_is_an_error() {
        let (sim, mut tcan) = on_bus(CONFIG);
        sim.receive(0x708, &[1]);
        sim.set_reg(regs::RXF0C, CONFIG.rxf0c() + 4);
        assert_eq!(tcan.receive(RxSource::Fifo0), Err(Error::BadFifoStatus));
    }

    #[test]
    fn new_configuration_is_applied_before_the_message_ram_is_used() {
        let (sim, mut tcan) = on_bus(CONFIG);
        // The same bit timing, but everything is somewhere else
        tcan.set_config(FULL);
        let frame = classic(STANDARD, &[1]);
        let error = Error::NotConfigured;
        for _ in 0..2 {
            assert!(!tcan.is_configured().unwrap());
            assert_eq!(tcan.transmit(0, &frame), Err(error));
            assert_eq!(tcan.queue(&frame), Err(error));
            assert_eq!(tcan.queue_all(core::slice::from_ref(&frame)), Err(error));
            for source in [RxSource::Fifo0, RxSource::Fifo1, RxSource::Buffer(0)] {
                assert_eq!(tcan.receive(source), Err(error));
            }
            assert_eq!(tcan.take_tx_event(), Err(error));

            // A failed attempt does not change that
            sim.set_unpowered(Some(0xFF));
            assert!(tcan.configure().is_err());
            sim.set_unpowered(None);
        }
        assert!(sim.sent().is_empty());

        tcan.configure().unwrap();
        tcan.set_mode(Mode::Normal).unwrap();
        assert!(tcan.is_configured().unwrap());
        tcan.queue(&frame).unwrap();
        assert_eq!(sim.sent().len(), 1);
    }

    /// UG table 11: where it is stored depends on other filters or the default behavior.
    #[test]
    fn high_priority_filter_leaves_storing_to_the_others() {
        const FILTERS: &[StandardFilter] = &[
            StandardFilter::mask(0x100, 0x700, Action::HighPriority),
            StandardFilter::exact(0x101, Action::StoreInFifo1),
            StandardFilter::exact(0x102, Action::Reject),
        ];
        let (sim, mut tcan) = on_bus(Config {
            standard_filters: FILTERS,
            ..FULL
        });
        for (id, fifo0, fifo1) in [(0x100, 1, 0), (0x101, 0, 1), (0x102, 0, 0)] {
            tcan.take_interrupts().unwrap();
            sim.receive(id, &[1]);
            let flags = tcan.take_interrupts().unwrap();
            assert!(flags.intersects(CanInterrupts::HIGH_PRIORITY));
            let mut count = |source| tcan.receive_all(source, &mut |_| {}).unwrap();
            assert_eq!(count(RxSource::Fifo0), fifo0, "{id:#X}");
            assert_eq!(count(RxSource::Fifo1), fifo1, "{id:#X}");
        }
    }

    #[test]
    fn interrupted_events_and_flags_are_not_lost() {
        for polls in 0.. {
            let sim = Sim::new();
            let mut tcan = sim.async_driver(FULL);
            tcan.configure().unwrap_now();
            tcan.set_mode(Mode::Normal).unwrap_now();
            let frames = [1, 2].map(|i| classic(STANDARD, &[]).with_event(i));
            tcan.queue_all(&frames).unwrap_now();
            sim.spi_error();

            let mut events = vec![];
            let mut store = |event: TxEvent| events.push(event.marker);
            let mut done = poll_times(tcan.take_tx_events(&mut store), polls).is_some();
            tcan.take_tx_events(&mut store).unwrap_now();
            assert_eq!(events, [1, 2]);

            let flags = poll_times(tcan.take_interrupts(), polls);
            let mut flags = flags.map_or(CanInterrupts::NONE, Result::unwrap);
            flags = flags | tcan.take_interrupts().unwrap_now();
            assert!(flags.intersects(CanInterrupts::TX_EVENT_NEW));

            let result = poll_times(tcan.take_device_interrupts(), polls);
            done &= result.is_some();
            let flags = result.map_or(DeviceInterrupts::NONE, |result| result.unwrap().0);
            let flags = flags | tcan.take_device_interrupts().unwrap_now().0;
            assert!(flags.intersects(DeviceInterrupts::SPI_ERROR));
            if done {
                break;
            }
        }
    }

    #[test]
    fn interrupted_configuration_and_sending_can_be_repeated() {
        for polls in 0.. {
            let sim = Sim::new();
            let mut tcan = sim.async_driver(FD_CONFIG);
            let configured = poll_times(tcan.configure(), polls).is_some();
            tcan.configure().unwrap_now();
            tcan.set_mode(Mode::Normal).unwrap_now();
            assert_eq!(sim.corrupted_words(), 0);

            let frames = [1, 2, 3].map(|i| classic(STANDARD, &[i; 8]));
            let _ = poll_times(tcan.queue_all(&frames), polls);
            let sent = sim.sent().len();
            assert!(sent == 0 || sent == 3); // All or nothing, as they are requested together
            tcan.queue_all(&frames).unwrap_now();
            assert_eq!(sim.sent().len(), sent + 3);
            if configured {
                break;
            }
        }
    }

    trait UnwrapNow<T> {
        fn unwrap_now(self) -> T;
    }

    impl<T, E: core::fmt::Debug, F: Future<Output = Result<T, E>>> UnwrapNow<T> for F {
        fn unwrap_now(self) -> T {
            poll_times(self, usize::MAX).unwrap().unwrap()
        }
    }

    #[test]
    fn missing_fifos_and_buffers_are_refused() {
        let (_, mut tcan) = on_bus(CONFIG);
        assert_eq!(tcan.receive(RxSource::Fifo1), Err(Error::InvalidBuffer));
        assert_eq!(tcan.receive(RxSource::Buffer(0)), Err(Error::InvalidBuffer));
        assert_eq!(tcan.take_tx_event(), Err(Error::InvalidBuffer));
        assert_eq!(tcan.tx_status(2), Err(Error::InvalidBuffer));
        assert_eq!(tcan.cancel(2), Err(Error::InvalidBuffer));
        assert_eq!(tcan.new_rx_buffers(), Ok(0));
    }

    #[test]
    fn every_kind_of_frame_is_received() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        let long: Vec<u8> = (0..64).collect();
        let frames = [
            BusFrame::fd(Id::Extended(0x1ABC_DEF0), &long),
            BusFrame {
                esi: true,
                brs: false,
                ..BusFrame::fd(STANDARD, &long[..12])
            },
            BusFrame {
                remote: true,
                ..BusFrame::classic(Id::Extended(1), &[0; 4])
            },
            BusFrame::classic(STANDARD, &[]),
        ];
        for sent in frames {
            sim.receive_frame(&sent);
            let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            assert_eq!(frame.id, sent.id);
            assert_eq!((frame.fd, frame.remote), (sent.fd, sent.remote));
            assert_eq!(
                (frame.bit_rate_switched, frame.error_passive),
                (sent.brs, sent.esi)
            );
            assert_eq!((frame.length, frame.filter), (sent.data.len(), None));
            let data = if sent.remote { &[][..] } else { &sent.data };
            assert_eq!(frame.data(), data);
            assert!(!frame.is_truncated());
        }
    }

    #[test]
    fn data_beyond_the_element_size_is_cut_off() {
        let (sim, mut tcan) = on_bus(Config {
            rx_fifo0: RxFifo::new(4, DataSize::Bytes12),
            ..Config::DEFAULT
        });
        for i in 0..4 {
            sim.receive_frame(&BusFrame::fd(STANDARD, &[i; 64]));
        }
        for i in 0..4 {
            let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            assert_eq!((frame.length, frame.data()), (64, &[i; 12][..]));
            assert!(frame.is_truncated());
        }
    }

    /// Two FIFOs, buffers, events and both filter lists, with different element sizes, to check every address.
    const FULL: Config = Config {
        standard_filters: &[
            StandardFilter::range(0x100, 0x1FF, Action::StoreInFifo1),
            StandardFilter::either(0x200, 0x300, Action::Reject),
            StandardFilter::to_buffer(0x400, 33),
            StandardFilter::mask(0x500, 0x700, Action::HighPriorityInFifo1),
        ],
        extended_filters: &[
            ExtendedFilter::exact(0x18DA_0000, Action::StoreInFifo1),
            ExtendedFilter::to_buffer(0x1234_0000, 0),
            ExtendedFilter::range_unmasked(0x42, 0x43, Action::Reject),
        ],
        extended_id_mask: 0x1FFF_0000,
        rx_fifo0: RxFifo::new(3, DataSize::Bytes16),
        rx_fifo1: RxFifo::new(2, DataSize::Bytes64),
        rx_buffers: RxBuffers {
            count: 34,
            data_size: DataSize::Bytes8,
        },
        tx_buffers: TxBuffers {
            dedicated: 1,
            shared: 3,
            order: TxOrder::Fifo,
            data_size: DataSize::Bytes64,
        },
        tx_events: TxEvents {
            elements: 2,
            watermark: 0,
        },
        ..Config::DEFAULT
    }
    .validated();

    #[test]
    fn filters_sort_frames_into_fifos_and_buffers() {
        let (sim, mut tcan) = on_bus(FULL);
        let mut route = |id: Id| -> Option<(RxSource, Option<u8>)> {
            sim.receive_frame(&BusFrame::classic(id, &[0xA5; 8]));
            let new = tcan.new_rx_buffers().unwrap();
            let mut sources = vec![RxSource::Fifo0, RxSource::Fifo1];
            sources.extend((0..34).filter(|i| new & 1 << i != 0).map(RxSource::Buffer));
            let frames: Vec<_> = sources
                .into_iter()
                .filter_map(|source| tcan.receive(source).unwrap())
                .collect();
            assert!(frames.len() <= 1);
            let frame = frames.first()?;
            assert_eq!((frame.id, frame.data()), (id, &[0xA5; 8][..]));
            Some((frame.source, frame.filter))
        };

        use RxSource::{Buffer, Fifo0, Fifo1};
        for (id, destination) in [
            (0x0FF, Some((Fifo0, None))),
            (0x100, Some((Fifo1, Some(0)))),
            (0x1FF, Some((Fifo1, Some(0)))),
            (0x200, None),
            (0x300, None),
            (0x301, Some((Fifo0, None))),
            (0x400, Some((Buffer(33), Some(2)))),
            (0x5FF, Some((Fifo1, Some(3)))),
        ] {
            assert_eq!(route(Id::Standard(id)), destination, "{id:#X}");
        }
        for (id, destination) in [
            (0x18DA_1234, Some((Fifo1, Some(0)))), // The low 16 bits are masked
            (0x1234_5678, Some((Buffer(0), Some(1)))),
            (0x0000_0042, None),
            (0x0000_0044, Some((Fifo0, None))),
        ] {
            assert_eq!(route(Id::Extended(id)), destination, "{id:#X}");
        }

        let priority = tcan.high_priority_status().unwrap();
        assert_eq!((priority.extended_filter, priority.filter), (false, 3));
        assert!(matches!(priority.storage, HighPriorityStorage::Fifo1(_)));
    }

    #[test]
    fn every_kind_of_frame_is_sent() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        let long: Vec<u8> = (0..64).collect();
        tcan.transmit(1, &classic(STANDARD, &[3, 0x22, 0x10, 0x7B]))
            .unwrap();
        let extended = Id::Extended(0x18DA_10F1);
        tcan.transmit(0, &TxFrame::fd(extended, &long, true).unwrap())
            .unwrap();
        tcan.transmit(0, &TxFrame::remote(STANDARD, 2).unwrap())
            .unwrap();
        assert_eq!(
            sim.sent(),
            [
                BusFrame::classic(STANDARD, &[3, 0x22, 0x10, 0x7B]),
                BusFrame::fd(extended, &long),
                BusFrame {
                    remote: true,
                    ..BusFrame::classic(STANDARD, &[0; 2])
                },
            ]
        );
    }

    #[test]
    fn frames_that_the_configuration_does_not_allow_are_refused() {
        let fd = |bytes, brs| TxFrame::fd(STANDARD, &[0; 64][..bytes], brs).unwrap();
        let mut config = CONFIG;
        config.tx_buffers.data_size = DataSize::Bytes12;
        let (_, mut tcan) = on_bus(config);
        assert_eq!(tcan.transmit(0, &fd(12, true)), Ok(()));
        assert_eq!(tcan.transmit(0, &fd(16, true)), Err(Error::InvalidFrame));
        let with_event = classic(STANDARD, &[]).with_event(1);
        assert_eq!(tcan.transmit(0, &with_event), Err(Error::InvalidFrame));
        assert_eq!(tcan.queue(&with_event), Err(Error::InvalidFrame));

        config.fd.as_mut().unwrap().bit_rate_switch = false;
        let (_, mut tcan) = on_bus(config);
        assert_eq!(tcan.transmit(0, &fd(8, true)), Err(Error::InvalidFrame));
        assert_eq!(tcan.transmit(0, &fd(8, false)), Ok(()));

        config.fd = None;
        let (sim, mut tcan) = on_bus(config);
        assert_eq!(tcan.transmit(0, &fd(8, false)), Err(Error::InvalidFrame));
        assert_eq!(sim.reg(regs::CCCR) & (cccr::FDOE | cccr::BRSE), 0);
    }

    #[test]
    fn pending_frame_is_not_overwritten_and_can_be_cancelled() {
        let sim = Sim::new();
        let mut tcan = sim.driver();
        tcan.configure().unwrap(); // Standby: nothing is sent
        let frame = classic(STANDARD, &[1; 8]);
        assert_eq!(tcan.tx_status(0), Ok(TxStatus::Unused));
        tcan.transmit(0, &frame).unwrap();
        assert_eq!(tcan.transmit(0, &frame), Err(Error::TxPending));
        assert_eq!(tcan.tx_status(0), Ok(TxStatus::Pending));
        assert_eq!(tcan.transmit(2, &frame), Err(Error::InvalidBuffer));

        tcan.transmit(1, &frame).unwrap();
        tcan.cancel(0).unwrap();
        assert_eq!(tcan.tx_status(0), Ok(TxStatus::NotSent));
        assert_eq!(tcan.tx_status(1), Ok(TxStatus::Pending));
        assert!(tcan.cancel_transmissions().unwrap());
        tcan.set_mode(Mode::Normal).unwrap();
        assert!(sim.sent().is_empty());

        tcan.transmit(0, &frame).unwrap();
        assert_eq!(tcan.tx_status(0), Ok(TxStatus::Sent));
    }

    #[test]
    fn shared_buffers_are_allocated_after_the_dedicated_ones() {
        for order in [TxOrder::Fifo, TxOrder::Priority] {
            let mut config = FULL;
            config.tx_buffers.order = order;
            let (sim, mut tcan) = on_bus(config);
            let frame = classic(STANDARD, &[1]);
            tcan.queue(&frame).unwrap(); // Moves a FIFO's put index
            sim.set_bus_busy(true);

            let mut buffers: Vec<u8> = (0..3).map(|_| tcan.queue(&frame).unwrap()).collect();
            buffers.sort();
            assert_eq!(buffers, [1, 2, 3]);
            assert_eq!(tcan.queue(&frame), Err(Error::TxFull));
            tcan.transmit(0, &frame).unwrap();
            // Writing directly to a FIFO's buffers would upset its order
            let expected = match order {
                TxOrder::Fifo => Error::InvalidBuffer,
                TxOrder::Priority => Error::TxPending,
            };
            assert_eq!(tcan.transmit(1, &frame), Err(expected));

            sim.set_bus_busy(false);
            assert_eq!(sim.sent().len(), 5);
            assert!(tcan.queue(&frame).is_ok());
        }
    }

    #[test]
    fn events_record_sent_frames() {
        let (sim, mut tcan) = on_bus(Config {
            timestamps: Timestamps::BitTimes,
            ..FULL
        });
        assert_eq!(tcan.take_tx_event(), Ok(None));
        sim.set_timestamp(77);
        let id = Id::Extended(5);
        for marker in [1, 2] {
            let frame = TxFrame::fd(id, &[0; 12], true).unwrap();
            tcan.queue(&frame.with_event(marker)).unwrap();
        }
        tcan.queue(&classic(STANDARD, &[])).unwrap(); // Without event
        for marker in [1, 2] {
            let event = tcan.take_tx_event().unwrap().unwrap();
            assert_eq!((event.id, event.marker), (id, marker));
            assert_eq!((event.length, event.timestamp), (12, 77));
            assert!(event.fd && event.bit_rate_switched && !event.despite_cancellation);
        }
        assert_eq!(tcan.take_tx_event(), Ok(None));
    }

    #[test]
    fn loopback_receives_its_own_frames() {
        for operation in [Operation::InternalLoopback, Operation::ExternalLoopback] {
            let (_, mut tcan) = on_bus(Config {
                operation,
                ..Config::DEFAULT
            });
            let data: Vec<u8> = (100..148).collect();
            let frame = TxFrame::fd(Id::Extended(0x123_4567), &data, true).unwrap();
            tcan.queue(&frame).unwrap();
            let received = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            assert_eq!((received.id, received.data()), (frame.id(), &data[..]));
        }
    }

    #[test]
    fn listen_only_and_restricted_modes_do_not_send() {
        for operation in [Operation::ListenOnly, Operation::Restricted] {
            let (sim, mut tcan) = on_bus(Config {
                operation,
                ..Config::DEFAULT
            });
            tcan.queue(&classic(STANDARD, &[1])).unwrap();
            assert!(sim.sent().is_empty());
            assert_eq!(tcan.leave_restricted_operation(), Ok(false));
        }
    }

    #[test]
    fn refused_mode_change_is_reported() {
        let sim = Sim::new();
        let mut tcan = sim.driver();
        tcan.configure().unwrap();
        sim.set_hot(true);
        assert_eq!(tcan.set_mode(Mode::Normal), Err(Error::ModeRefused));
    }

    #[test]
    fn sleep_leaves_only_the_wake_up_interrupts_on() {
        let (sim, mut tcan) = on_bus(CONFIG);
        assert!(tcan.is_responding().unwrap());
        tcan.set_mode(Mode::Sleep).unwrap();
        assert!(sim.is_asleep());
        assert!(!tcan.is_responding().unwrap());

        sim.wake(true);
        let (flags, _) = tcan.take_device_interrupts().unwrap();
        assert_eq!(
            flags,
            DeviceInterrupts::CAN_WAKE | DeviceInterrupts::WAKE_REQUEST
        );
        assert!(!tcan.is_configured().unwrap());
        tcan.configure().unwrap();
        assert!(tcan.is_configured().unwrap());
    }

    /// The device has slept, although it answers all the time.
    #[test]
    fn being_woken_while_falling_asleep_is_not_an_error() {
        for (by_bus, flag) in [
            (true, DeviceInterrupts::CAN_WAKE),
            (false, DeviceInterrupts::LOCAL_WAKE),
        ] {
            let (sim, mut tcan) = on_bus(CONFIG);
            sim.set_wake_at_once(by_bus);
            tcan.sleep().unwrap();
            assert!(!sim.is_asleep() && sim.interrupt_asserted());
            assert_eq!(tcan.mode(), Ok(Mode::Standby));
            assert!(!tcan.is_configured().unwrap());
            let (flags, _) = tcan.take_device_interrupts().unwrap();
            assert_eq!(flags, flag | DeviceInterrupts::WAKE_REQUEST);
        }
    }

    #[test]
    fn sleep_keeps_the_scratch_pad() {
        let (sim, mut tcan) = on_bus(CONFIG);
        tcan.set_scratch_pad(0x1234).unwrap();
        tcan.sleep().unwrap();
        sim.wake(false);
        assert_eq!(tcan.scratch_pad(), Ok(0x1234));
    }

    #[test]
    fn watchdog_is_fed_without_side_effects() {
        let (sim, mut tcan) = on_bus(Config {
            watchdog: Some(Watchdog {
                timeout: WatchdogTimeout::Ms60,
                action: WatchdogAction::InterruptOnly,
            }),
            ..CONFIG
        });
        assert_eq!(sim.watchdog_feeds(), 0); // It only starts when it is first fed
        let before = sim.reg(regs::MODES);
        tcan.feed_watchdog().unwrap();
        assert_eq!((sim.watchdog_feeds(), sim.reg(regs::MODES)), (1, before));

        // The bit reads 1 after a timeout. Other changes must not write it back
        sim.pass_time(60);
        tcan.set_mode(Mode::Normal).unwrap();
        assert_eq!(sim.watchdog_feeds(), 1);
    }

    #[test]
    fn pin_test_and_software_reset_work() {
        let (sim, mut tcan) = on_bus(CONFIG);
        let before = sim.reg(regs::MODES);
        tcan.set_pin_test(Some(PinTest::Transceiver)).unwrap();
        assert_eq!(sim.reg(regs::MODES), before | 1 << 21);
        tcan.set_pin_test(Some(PinTest::Controller)).unwrap();
        assert_eq!(sim.reg(regs::MODES), before | 1 << 21 | 1);
        tcan.set_pin_test(None).unwrap();
        assert_eq!(sim.reg(regs::MODES), before);

        tcan.software_reset().unwrap();
        assert_eq!(sim.reg(regs::MODES), 0xC800_0468);
        assert!(!tcan.is_configured().unwrap());
    }

    #[test]
    fn counters_are_read_and_reset() {
        let timeout = Some(Timeout {
            source: TimeoutSource::Continuous,
            period: 500,
        });
        let (sim, mut tcan) = on_bus(Config {
            timestamps: Timestamps::BitTimes,
            timeout,
            ..CONFIG
        });
        sim.set_reg(regs::TSCV, 1234);
        assert_eq!(tcan.timestamp(), Ok(1234));
        tcan.reset_timestamp().unwrap();
        assert_eq!(tcan.timestamp(), Ok(0));
        tcan.restart_timeout().unwrap();
        assert_eq!(tcan.timeout_counter(), Ok(500));
        sim.set_reg(regs::ECR, 0x0003_0201);
        let counters = tcan.error_counters().unwrap();
        assert_eq!((counters.transmit, counters.receive), (1, 2));
        assert_eq!(counters.logged, 3);
    }

    #[test]
    fn diagnostic_registers_are_used() {
        let (sim, mut tcan) = on_bus(CONFIG);
        tcan.force_ecc_error(Some(38)).unwrap();
        assert_eq!(sim.reg(0x080C), 0x0026_1000);
        tcan.force_ecc_error(None).unwrap();
        assert!(!tcan.ecc_error_detected().unwrap());
        sim.set_reg(0x080C, 1 << 11);
        assert!(tcan.ecc_error_detected().unwrap());

        tcan.set_scratch_pad(0xBEEF).unwrap();
        assert_eq!(tcan.scratch_pad(), Ok(0xBEEF));
        sim.set_reg(0x1010, 1 << 7);
        assert!(tcan.is_bus_recessive().unwrap());
        sim.set_reg(0x10B4, 2 << 30);
        assert_eq!(tcan.debug_messages(), Ok(2));
        tcan.write_register(0x1058, 5).unwrap();
        assert_eq!(tcan.read_register(0x1058), Ok(5));
    }

    #[test]
    fn spi_errors_are_reported_and_cleared() {
        let (sim, mut tcan) = on_bus(CONFIG);
        sim.spi_error();
        let (flags, errors) = tcan.take_device_interrupts().unwrap();
        assert_eq!(
            flags,
            DeviceInterrupts::SPI_ERROR | DeviceInterrupts::GLOBAL_ERROR
        );
        assert_eq!(
            errors,
            SpiErrors::NOT_BYTE_ALIGNED | SpiErrors::READ_UNDERFLOW
        );
        let (flags, errors) = tcan.take_device_interrupts().unwrap();
        assert!(flags.is_empty() && errors.is_empty());
    }

    /// Let each transaction in turn fail, both with and without the device having executed it. `attempt` gets the
    /// simulated device and the arguments for [`Sim::fail_after`], and returns whether the failure happened.
    fn for_each_failure(at_least: usize, mut attempt: impl FnMut(usize, bool) -> bool) {
        for executed in [false, true] {
            let count = (0..).take_while(|&n| attempt(n, executed)).count();
            assert!(count >= at_least, "only {count} transactions");
        }
    }

    #[test]
    fn configuring_can_be_repeated_after_an_spi_failure() {
        for_each_failure(60, |n, executed| {
            let sim = Sim::new();
            let mut tcan = sim.driver_with(FULL);
            sim.fail_after(n, executed);
            let result = tcan.configure();
            if !sim.has_failed() {
                assert_eq!(result, Ok(()));
                return false;
            }
            assert_eq!(result, Err(Error::Spi(SimError)), "transaction {n}");

            tcan.configure().unwrap();
            assert!(tcan.is_configured().unwrap());
            assert_eq!(sim.corrupted_words(), 0);
            tcan.set_mode(Mode::Normal).unwrap();
            tcan.queue(&classic(STANDARD, &[1])).unwrap();
            assert_eq!(sim.sent().len(), 1);
            true
        });
    }

    #[test]
    fn every_method_returns_spi_failures() {
        type Method = fn(&mut Driver) -> Result<(), Error<SimError>>;
        let methods: &[(&str, Method)] = &[
            ("is_configured", |t| t.is_configured().map(drop)),
            ("mode", |t| t.mode().map(drop)),
            ("set_mode", |t| t.set_mode(Mode::Standby)),
            ("sleep", |t| t.sleep()),
            ("is_responding", |t| t.is_responding().map(drop)),
            ("feed_watchdog", |t| t.feed_watchdog()),
            ("set_pin_test", |t| t.set_pin_test(None)),
            ("software_reset", |t| t.software_reset()),
            ("revision", |t| t.revision().map(drop)),
            ("scratch_pad", |t| t.scratch_pad().map(drop)),
            ("set_scratch_pad", |t| t.set_scratch_pad(1)),
            ("force_ecc_error", |t| t.force_ecc_error(None)),
            ("ecc_error_detected", |t| t.ecc_error_detected().map(drop)),
            ("read_register", |t| t.read_register(regs::IE).map(drop)),
            ("write_register", |t| t.write_register(regs::IE, 0)),
            ("take_interrupts", |t| t.take_interrupts().map(drop)),
            ("take_device_interrupts", |t| {
                t.take_device_interrupts().map(drop)
            }),
            ("protocol_status", |t| t.protocol_status().map(drop)),
            ("error_counters", |t| t.error_counters().map(drop)),
            ("high_priority_status", |t| {
                t.high_priority_status().map(drop)
            }),
            ("debug_messages", |t| t.debug_messages().map(drop)),
            ("is_bus_recessive", |t| t.is_bus_recessive().map(drop)),
            ("timestamp", |t| t.timestamp().map(drop)),
            ("reset_timestamp", |t| t.reset_timestamp()),
            ("timeout_counter", |t| t.timeout_counter().map(drop)),
            ("restart_timeout", |t| t.restart_timeout()),
            ("receive", |t| t.receive(RxSource::Fifo1).map(drop)),
            ("receive from a buffer", |t| {
                t.receive(RxSource::Buffer(33)).map(drop)
            }),
            ("new_rx_buffers", |t| t.new_rx_buffers().map(drop)),
            ("rx_fifo_status", |t| {
                t.rx_fifo_status(RxSource::Fifo0).map(drop)
            }),
            ("take_tx_event", |t| t.take_tx_event().map(drop)),
            ("transmit", |t| t.transmit(0, &classic(STANDARD, &[]))),
            ("queue", |t| t.queue(&classic(STANDARD, &[])).map(drop)),
            ("queue_all", |t| {
                t.queue_all(&[classic(STANDARD, &[])]).map(drop)
            }),
            ("tx_status", |t| t.tx_status(2).map(drop)),
            ("cancel", |t| t.cancel(1)),
            ("cancel_transmissions", |t| {
                t.cancel_transmissions().map(drop)
            }),
            ("leave_restricted_operation", |t| {
                t.leave_restricted_operation().map(drop)
            }),
        ];
        for (name, method) in methods {
            for_each_failure(1, |n, executed| {
                let (sim, mut tcan) = on_bus(Config {
                    timestamps: Timestamps::BitTimes,
                    timeout: Some(Timeout {
                        source: TimeoutSource::Continuous,
                        period: 1000,
                    }),
                    ..FULL
                });
                // Something to do for each of them
                tcan.queue(&classic(STANDARD, &[]).with_event(1)).unwrap();
                sim.receive(0x100, &[1]);
                sim.receive(0x400, &[1]);
                sim.spi_error();
                sim.set_bus_busy(true);
                tcan.queue(&classic(STANDARD, &[])).unwrap();
                if *name == "leave_restricted_operation" {
                    sim.ram_access_failure();
                }

                sim.fail_after(n, executed);
                let result = method(&mut tcan);
                let has_failed = sim.has_failed();
                let expected = if has_failed {
                    Err(Error::Spi(SimError))
                } else {
                    Ok(())
                };
                assert_eq!(result, expected, "{name}, transaction {n}");
                has_failed
            });
        }
    }

    #[test]
    fn spi_failure_while_receiving_neither_loses_nor_repeats_frames() {
        for skip in 0..4 {
            for_each_failure(3, |n, executed| {
                let (sim, mut tcan) = on_bus(FD_CONFIG);
                let mut received = vec![];
                let mut store = |frame: &RxFrame| received.push(frame.data()[0]);
                let send = |i: u8| sim.receive_frame(&BusFrame::fd(STANDARD, &[i; 64]));
                for i in 0..skip {
                    send(i);
                    tcan.receive_all(RxSource::Fifo0, &mut store).unwrap();
                }
                (skip..skip + 4).for_each(send);

                sim.fail_after(n, executed);
                let result = tcan.receive_all(RxSource::Fifo0, &mut store);
                let has_failed = sim.has_failed();
                assert_eq!(result.is_err(), has_failed);
                let free = 4 - (sim.reg(regs::RXF0S) & 0x7F) as u8;
                (skip + 4..skip + 4 + free).for_each(send);
                tcan.receive_all(RxSource::Fifo0, &mut store).unwrap();
                tcan.receive_all(RxSource::Fifo0, &mut store).unwrap();
                let expected = Vec::from_iter(0..skip + 4 + free);
                assert_eq!(received, expected, "transaction {n}");
                has_failed
            });
        }
    }

    #[test]
    fn spi_failure_loses_no_events_or_flags() {
        for_each_failure(3, |n, executed| {
            let (sim, mut tcan) = on_bus(FULL);
            let frames = [1, 2].map(|i| classic(STANDARD, &[]).with_event(i));
            tcan.queue_all(&frames).unwrap();
            let mut events = vec![];
            let mut store = |event: TxEvent| events.push(event.marker);
            sim.fail_after(n, executed);
            let _ = tcan.take_tx_events(&mut store);
            let has_failed = sim.has_failed();
            tcan.take_tx_events(&mut store).unwrap();
            assert_eq!(events, [1, 2], "transaction {n}");
            has_failed
        });
        for_each_failure(2, |n, executed| {
            let (sim, mut tcan) = on_bus(CONFIG);
            sim.receive(0x708, &[]);
            sim.fail_after(n, executed);
            let first = tcan.take_interrupts().unwrap_or(CanInterrupts::NONE);
            let has_failed = sim.has_failed();
            let flags = first | tcan.take_interrupts().unwrap();
            assert!(flags.intersects(CanInterrupts::RX_FIFO0_NEW));
            has_failed
        });
        for_each_failure(3, |n, executed| {
            let (sim, mut tcan) = on_bus(CONFIG);
            sim.undervoltage();
            sim.spi_error();
            sim.fail_after(n, executed);
            let none = (DeviceInterrupts::NONE, SpiErrors::NONE);
            let first = tcan.take_device_interrupts().unwrap_or(none);
            let has_failed = sim.has_failed();
            let second = tcan.take_device_interrupts().unwrap();
            assert_eq!(
                first.0 | second.0,
                DeviceInterrupts::UNDERVOLTAGE_VSUP
                    | DeviceInterrupts::SPI_ERROR
                    | DeviceInterrupts::VTWD
                    | DeviceInterrupts::GLOBAL_ERROR
            );
            let errors = SpiErrors::NOT_BYTE_ALIGNED | SpiErrors::READ_UNDERFLOW;
            assert_eq!(first.1 | second.1, errors, "transaction {n}");
            has_failed
        });
    }

    /// As with an SPI failure, but dropping the future.
    #[test]
    fn interruption_does_not_lose_the_kind_of_spi_error() {
        for polls in 0.. {
            let sim = Sim::new();
            let mut tcan = sim.async_driver(CONFIG);
            tcan.configure().unwrap_now();
            sim.spi_error();
            let first = poll_times(tcan.take_device_interrupts(), polls);
            let mut errors = first.map_or(SpiErrors::NONE, |result| result.unwrap().1);
            errors = errors | tcan.take_device_interrupts().unwrap_now().1;
            assert_eq!(
                errors,
                SpiErrors::NOT_BYTE_ALIGNED | SpiErrors::READ_UNDERFLOW,
                "{polls} polls"
            );
            if first.is_some() {
                break;
            }
        }
    }

    #[test]
    fn frames_can_be_queued_after_an_spi_failure() {
        for order in [TxOrder::Fifo, TxOrder::Priority] {
            for_each_failure(3, |n, executed| {
                let mut config = FULL;
                config.tx_buffers.order = order;
                let (sim, mut tcan) = on_bus(config);
                sim.fail_after(n, executed);
                let result = tcan.queue_all(&[1, 2].map(|i| classic(STANDARD, &[i])));
                let has_failed = sim.has_failed();
                assert_eq!(result.is_err(), has_failed);
                for i in 3..9 {
                    tcan.queue(&classic(STANDARD, &[i])).unwrap();
                }
                let sent: Vec<u8> = sim.sent().iter().map(|frame| frame.data[0]).collect();
                // Both frames or none, and never twice
                let first = if sent.len() == 8 { 1 } else { 3 };
                assert_eq!(sent, Vec::from_iter(first..9), "transaction {n}");
                has_failed
            });
        }
    }

    #[test]
    fn settings_that_do_not_read_back_are_reported() {
        const WATCHDOG: Config = Config {
            watchdog: Some(Watchdog {
                timeout: WatchdogTimeout::S3,
                action: WatchdogAction::PulseInhibit,
            }),
            ..CONFIG
        };
        for (config, address, mask, value) in [
            // The TCAN4551 has no watchdog, which the README says to be reported like this
            (WATCHDOG, 0x0800, modes::WD_EN, 0),
            (CONFIG, regs::DEV_IE, 1 << 22, 0),
            (CONFIG, regs::CCCR, cccr::FDOE, 0),
            (CONFIG, regs::CCCR, cccr::CCE, 0), // Cannot be unlocked
            (CONFIG, regs::CCCR, cccr::CCE, cccr::CCE), // Cannot be locked
            (CONFIG, regs::NBTP, 1, 0),
            (CONFIG, regs::MRAM, 1, 0), // The first filter
        ] {
            let sim = Sim::new();
            let mut tcan = sim.driver_with(config);
            sim.set_stuck(address, mask, value);
            assert_eq!(tcan.configure(), Err(Error::Verify(address)));
            sim.set_stuck(address, 0, 0);
            tcan.configure().unwrap();
        }
    }

    #[test]
    fn controller_that_does_not_restart_is_reported() {
        let sim = Sim::new();
        let mut tcan = sim.async_driver(CONFIG);
        tcan.configure().unwrap_now();
        tcan.set_mode(Mode::Normal).unwrap_now();
        tcan.restart().unwrap_now(); // It is running, so there is nothing to do
        let error = Some(Err(Error::Verify(regs::CCCR)));

        sim.bus_off();
        sim.set_stuck(regs::CCCR, cccr::INIT, cccr::INIT);
        assert_eq!(poll_times(tcan.restart(), usize::MAX), error);
        sim.set_stuck(regs::CCCR, cccr::ASM, cccr::ASM);
        let result = poll_times(tcan.leave_restricted_operation(), usize::MAX);
        assert_eq!(result, Some(Err(Error::Verify(regs::CCCR))));
    }

    #[test]
    fn refused_sleep_is_reported() {
        let mut durations = [false, true].map(|refuse| {
            let (sim, mut tcan) = on_bus(CONFIG);
            sim.set_refuse_sleep(refuse);
            let start = sim.now_us();
            let expected = if refuse {
                Err(Error::ModeRefused)
            } else {
                Ok(())
            };
            assert_eq!(tcan.sleep(), expected);
            assert_eq!(sim.is_asleep(), !refuse);
            sim.now_us() - start
        });
        durations[1] -= durations[0];
        assert!((1000..4000).contains(&durations[1]), "{durations:?} us");
    }

    /// DS table 31: CSR reads as 1 in standby mode and must never be written as 1, which the simulated device checks.
    #[test]
    fn restricted_operation_can_be_left_in_standby() {
        let sim = Sim::new();
        let mut tcan = sim.async_driver(CONFIG);
        tcan.configure().unwrap_now();
        sim.ram_access_failure();
        assert_ne!(sim.reg(regs::CCCR) & cccr::CSR, 0);
        assert!(tcan.leave_restricted_operation().unwrap_now());
        assert_eq!(sim.reg(regs::CCCR) & cccr::ASM, 0);
    }

    #[test]
    fn garbage_tx_fifo_status_is_an_error() {
        let frames = [classic(STANDARD, &[])];
        // More free buffers than there are, and a buffer that is not a shared one
        for status in [1 << 16 | 4, 3, 4 << 16 | 3] {
            let (sim, mut tcan) = on_bus(FULL);
            sim.set_stuck(regs::TXFQS, u32::MAX, status);
            assert_eq!(tcan.queue_all(&frames), Err(Error::BadFifoStatus));
            assert!(sim.sent().is_empty());
        }
    }

    #[test]
    fn queueing_needs_shared_buffers() {
        let mut config = FULL;
        config.tx_buffers.shared = 0;
        let (_, mut tcan) = on_bus(config);
        let frame = classic(STANDARD, &[]);
        assert_eq!(tcan.queue(&frame), Err(Error::InvalidBuffer));
        assert_eq!(tcan.queue_all(&[frame]), Err(Error::InvalidBuffer));
    }

    #[test]
    fn state_of_every_rx_source_is_available() {
        let (sim, mut tcan) = on_bus(FULL);
        assert_eq!(tcan.receive(RxSource::Buffer(0)), Ok(None));
        sim.receive(0x100, &[]);
        let level = |tcan: &mut Driver, source| Ok(tcan.rx_fifo_status(source)?.fill_level);
        assert_eq!(level(&mut tcan, RxSource::Fifo0), Ok(0));
        assert_eq!(level(&mut tcan, RxSource::Fifo1), Ok(1));
        let result: Result<_, Error<SimError>> = level(&mut tcan, RxSource::Buffer(0));
        assert_eq!(result, Err(Error::InvalidBuffer));
    }

    #[test]
    fn counters_that_are_off_are_left_alone() {
        let (sim, mut tcan) = on_bus(CONFIG);
        let traffic = sim.traffic();
        tcan.reset_timestamp().unwrap();
        tcan.restart_timeout().unwrap();
        assert_eq!(sim.traffic(), traffic);

        // Writing the prescaler resets the counter
        let (sim, mut tcan) = on_bus(Config {
            timestamps: Timestamps::Clock { prescaler: 5 },
            ..CONFIG
        });
        sim.set_reg(regs::TIMESTAMP_PRESCALER, 0);
        tcan.reset_timestamp().unwrap();
        assert_eq!(sim.reg(regs::TIMESTAMP_PRESCALER), 5);
    }

    #[test]
    fn errors_have_a_description() {
        for (error, text) in [
            (Error::Spi(SimError), "SPI error: SimError"),
            (
                Error::NotResponding([0xFF; 8]),
                "not responding, device ID [FF, FF, FF, FF, FF, FF, FF, FF]",
            ),
            (
                Error::Verify(0x800),
                "register 0x0800 did not read back as written",
            ),
            (
                Error::ModeRefused,
                "the device did not enter the requested mode",
            ),
            (
                Error::NotConfigured,
                "the new configuration has not been applied",
            ),
            (Error::BadFifoStatus, "the status of a FIFO makes no sense"),
            (Error::TxPending, "the TX buffer is in use"),
            (Error::TxFull, "all shared TX buffers are in use"),
            (Error::InvalidBuffer, "no such buffer or FIFO is configured"),
            (
                Error::InvalidFrame,
                "the configuration does not allow this frame",
            ),
        ] {
            assert_eq!(std::format!("{error}"), text);
        }
    }
}

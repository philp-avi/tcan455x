//! The driver without async, for blocking SPI drivers. It has the same methods as the async one, see
//! [`Tcan455x`](crate::Tcan455x) and [`Controller`](crate::Controller) for their documentation.

use core::{
    convert::Infallible,
    future::Future,
    pin::pin,
    task::{Context, Poll, Waker},
};

use embedded_hal::{
    delay::DelayNs,
    digital::OutputPin,
    spi::{ErrorType, Operation, SpiDevice},
};

use crate::{
    config::Config,
    controller::{self, Event, SendError},
    device::{self, DEFAULT_BUFFER_BYTES, Error, Mode},
    flags::{CanInterrupts, DeviceInterrupts, SpiErrors},
    frame::{RxFrame, RxSource, TxEvent, TxFrame},
    status::{
        ErrorCounters, FifoStatus, HighPriorityStatus, PinTest, ProtocolStatus, Revision, TxStatus,
    },
};

/// Makes a blocking SPI driver or delay usable by the async driver. Its futures are always ready.
struct Blocking<T>(T);

impl<SPI: ErrorType> ErrorType for Blocking<SPI> {
    type Error = SPI::Error;
}

impl<SPI: SpiDevice> embedded_hal_async::spi::SpiDevice for Blocking<SPI> {
    async fn transaction(
        &mut self,
        operations: &mut [Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        self.0.transaction(operations)
    }
}

impl<D: DelayNs> embedded_hal_async::delay::DelayNs for Blocking<D> {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.delay_ns(ns);
    }

    async fn delay_us(&mut self, us: u32) {
        self.0.delay_us(us);
    }

    async fn delay_ms(&mut self, ms: u32) {
        self.0.delay_ms(ms);
    }
}

/// Run a future of the async driver, which only waits for [`Blocking`] ones.
fn run<F: Future>(future: F) -> F::Output {
    match pin!(future).poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(output) => output,
        Poll::Pending => unreachable!("blocking drivers are always ready"),
    }
}

macro_rules! forward {
    ($async_type:literal: $($(#[$doc:meta])* $vis:vis fn $name:ident(&mut self $(, $arg:ident: $type:ty)*) $(-> $output:ty)?;)*) => {
        $(
            $(#[$doc])*
            ///
            #[doc = concat!(
                "See [`", $async_type, "::", stringify!($name), "`](crate::", $async_type, "::", stringify!($name), ")."
            )]
            $vis fn $name(&mut self $(, $arg: $type)*) $(-> $output)? {
                run(self.0.$name($($arg),*))
            }
        )*
    };
}

/// See [`Tcan455x`](crate::Tcan455x).
pub struct Tcan455x<SPI, RST, D, const N: usize = DEFAULT_BUFFER_BYTES>(
    device::Tcan455x<Blocking<SPI>, RST, Blocking<D>, N>,
);

impl<SPI, RST, D> Tcan455x<SPI, RST, D> {
    /// `spi` is mode 0, at most 18 MHz. `reset` must be low.
    ///
    /// # Panics
    ///
    /// If the configuration is not possible, see [`Config::validated`].
    pub fn new(spi: SPI, reset: RST, delay: D, config: Config) -> Self {
        Self(device::Tcan455x::new(
            Blocking(spi),
            reset,
            Blocking(delay),
            config,
        ))
    }
}

impl<SPI, RST, D, const N: usize> Tcan455x<SPI, RST, D, N> {
    /// See [`Tcan455x::with_buffer`](crate::Tcan455x::with_buffer).
    pub fn with_buffer<const M: usize>(self) -> Tcan455x<SPI, RST, D, M> {
        Tcan455x(self.0.with_buffer())
    }
}

/// The driver inside a [`Controller`], with the same methods as [`Tcan455x`].
pub struct Tcan455xMut<'a, SPI, RST, D, const N: usize = DEFAULT_BUFFER_BYTES>(
    &'a mut device::Tcan455x<Blocking<SPI>, RST, Blocking<D>, N>,
);

macro_rules! device_methods {
    ($($type:tt)*) => {
        impl<SPI, RST, D, const N: usize> $($type)*
        where
            SPI: SpiDevice,
            RST: OutputPin<Error = Infallible>,
            D: DelayNs,
        {
            /// See [`Tcan455x::config`](crate::Tcan455x::config).
            pub fn config(&self) -> &Config {
                self.0.config()
            }

            /// See [`Tcan455x::set_config`](crate::Tcan455x::set_config).
            ///
            /// # Panics
            ///
            /// If the configuration is not possible, see [`Config::validated`].
            pub fn set_config(&mut self, config: Config) {
                self.0.set_config(config);
            }

            forward! {
                "Tcan455x":
                /// Reset and configure the device, leaving it in standby.
                pub fn configure(&mut self) -> Result<(), Error<SPI::Error>>;
                /// Whether the device still holds the configuration.
                pub fn is_configured(&mut self) -> Result<bool, Error<SPI::Error>>;
                /// The device ID, such as `TCAN4550`.
                pub fn device_id(&mut self) -> Result<[u8; 8], Error<SPI::Error>>;
                /// The mode the device is in.
                pub fn mode(&mut self) -> Result<Mode, Error<SPI::Error>>;
                /// Change to standby or normal mode and wait until the device reports it.
                pub fn set_mode(&mut self, mode: Mode) -> Result<(), Error<SPI::Error>>;
                /// Put the device in sleep mode.
                pub fn sleep(&mut self) -> Result<(), Error<SPI::Error>>;
                /// Whether the device returns its ID.
                pub fn is_responding(&mut self) -> Result<bool, Error<SPI::Error>>;
                /// Reset the watchdog timer. The first time starts it.
                pub fn feed_watchdog(&mut self) -> Result<(), Error<SPI::Error>>;
                /// Connect internal signals to pins for testing, or stop doing so with `None`.
                pub fn set_pin_test(&mut self, test: Option<PinTest>) -> Result<(), Error<SPI::Error>>;
                /// Reset the device through SPI instead of the RST pin.
                pub fn software_reset(&mut self) -> Result<(), Error<SPI::Error>>;
                /// The versions of the chip and its CAN core.
                pub fn revision(&mut self) -> Result<Revision, Error<SPI::Error>>;
                /// The two scratch pad bytes, which keep their value in sleep mode.
                pub fn scratch_pad(&mut self) -> Result<u16, Error<SPI::Error>>;
                /// Write the scratch pad register.
                pub fn set_scratch_pad(&mut self, value: u16) -> Result<(), Error<SPI::Error>>;
                /// Test: put a single bit error in the message RAM words written from now on.
                pub fn force_ecc_error(&mut self, bit: Option<u8>) -> Result<(), Error<SPI::Error>>;
                /// Whether a single bit error was detected.
                pub fn ecc_error_detected(&mut self) -> Result<bool, Error<SPI::Error>>;
                /// Read any register.
                pub fn read_register(&mut self, address: u16) -> Result<u32, Error<SPI::Error>>;
                /// Write any register.
                pub fn write_register(&mut self, address: u16, value: u32) -> Result<(), Error<SPI::Error>>;
                /// Read and clear the CAN controller's interrupt flags.
                pub fn take_interrupts(&mut self) -> Result<CanInterrupts, Error<SPI::Error>>;
                /// Read and clear the device interrupt flags and the SPI errors.
                pub fn take_device_interrupts(&mut self) -> Result<(DeviceInterrupts, SpiErrors), Error<SPI::Error>>;
                /// The state of the bus. Reading it resets some of the fields.
                pub fn protocol_status(&mut self) -> Result<ProtocolStatus, Error<SPI::Error>>;
                /// The error counters.
                pub fn error_counters(&mut self) -> Result<ErrorCounters, Error<SPI::Error>>;
                /// The last frame that matched a high priority filter.
                pub fn high_priority_status(&mut self) -> Result<HighPriorityStatus, Error<SPI::Error>>;
                /// How many of the debug messages A, B and C have been received, in this order.
                pub fn debug_messages(&mut self) -> Result<u8, Error<SPI::Error>>;
                /// The level at the CAN controller's receive input.
                pub fn is_bus_recessive(&mut self) -> Result<bool, Error<SPI::Error>>;
                /// The counter that timestamps frames.
                pub fn timestamp(&mut self) -> Result<u16, Error<SPI::Error>>;
                /// Set the timestamp counter to 0.
                pub fn reset_timestamp(&mut self) -> Result<(), Error<SPI::Error>>;
                /// What is left of the timeout period.
                pub fn timeout_counter(&mut self) -> Result<u16, Error<SPI::Error>>;
                /// Restart a continuous timeout.
                pub fn restart_timeout(&mut self) -> Result<(), Error<SPI::Error>>;
                /// Read the oldest frame in an RX FIFO, or the frame in an RX buffer.
                pub fn receive(&mut self, source: RxSource) -> Result<Option<RxFrame>, Error<SPI::Error>>;
                /// Read every frame in an RX FIFO, oldest first, or the frame in an RX buffer.
                pub fn receive_all(&mut self, source: RxSource, on_frame: &mut impl FnMut(&RxFrame)) -> Result<usize, Error<SPI::Error>>;
                /// The RX buffers with a new frame, one bit per buffer.
                pub fn new_rx_buffers(&mut self) -> Result<u64, Error<SPI::Error>>;
                /// The fill state of an RX FIFO.
                pub fn rx_fifo_status(&mut self, source: RxSource) -> Result<FifoStatus, Error<SPI::Error>>;
                /// Read the oldest TX event.
                pub fn take_tx_event(&mut self) -> Result<Option<TxEvent>, Error<SPI::Error>>;
                /// Read every TX event, oldest first.
                pub fn take_tx_events(&mut self, on_event: &mut impl FnMut(TxEvent)) -> Result<usize, Error<SPI::Error>>;
                /// Send a frame from the given TX buffer.
                pub fn transmit(&mut self, buffer: u8, frame: &TxFrame) -> Result<(), Error<SPI::Error>>;
                /// Send a frame from the next free shared TX buffer.
                pub fn queue(&mut self, frame: &TxFrame) -> Result<u8, Error<SPI::Error>>;
                /// Send as many of these frames as there are free shared TX buffers.
                pub fn queue_all(&mut self, frames: &[TxFrame]) -> Result<usize, Error<SPI::Error>>;
                /// What became of the last frame in a TX buffer.
                pub fn tx_status(&mut self, buffer: u8) -> Result<TxStatus, Error<SPI::Error>>;
                /// Request the cancellation of the frame in a TX buffer.
                pub fn cancel(&mut self, buffer: u8) -> Result<(), Error<SPI::Error>>;
                /// Drop every frame that has not been sent yet.
                pub fn cancel_transmissions(&mut self) -> Result<bool, Error<SPI::Error>>;
            }
        }
    };
}

device_methods!(Tcan455x<SPI, RST, D, N>);
#[cfg(test)]
impl<SPI, RST, D, const N: usize> Tcan455x<SPI, RST, D, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
{
    forward! {
        "Tcan455x":
        pub(crate) fn leave_restricted_operation(&mut self) -> Result<bool, Error<SPI::Error>>;
    }
}

device_methods!(Tcan455xMut<'_, SPI, RST, D, N>);

/// See [`Controller`](crate::Controller).
pub struct Controller<SPI, RST, D, const N: usize = DEFAULT_BUFFER_BYTES>(
    controller::Controller<Blocking<SPI>, RST, Blocking<D>, N>,
);

impl<SPI, RST, D, const N: usize> Controller<SPI, RST, D, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
{
    /// See [`Controller::start`](crate::Controller::start).
    pub fn start(device: Tcan455x<SPI, RST, D, N>, now_ms: u64) -> Self {
        Self(run(controller::Controller::start(device.0, now_ms)))
    }

    /// See [`Controller::is_configured`](crate::Controller::is_configured).
    pub fn is_configured(&self) -> bool {
        self.0.is_configured()
    }

    /// See [`Controller::is_on_bus`](crate::Controller::is_on_bus).
    pub fn is_on_bus(&self) -> bool {
        self.0.is_on_bus()
    }

    /// See [`Controller::is_asleep`](crate::Controller::is_asleep).
    pub fn is_asleep(&self) -> bool {
        self.0.is_asleep()
    }

    /// See [`Controller::device`](crate::Controller::device).
    pub fn device(&mut self) -> Tcan455xMut<'_, SPI, RST, D, N> {
        Tcan455xMut(self.0.device())
    }

    forward! {
        "Controller":
        /// Allow the device into normal mode, or take it back to standby.
        pub fn set_bus_wanted(&mut self, wanted: bool);
        /// Put the device in sleep mode.
        pub fn sleep(&mut self) -> bool;
        /// End sleep mode by resetting and configuring the device.
        pub fn wake(&mut self);
        /// Change the configuration. Panics if it is not possible, see [`Config::validated`].
        pub fn reconfigure(&mut self, config: Config) -> bool;
        /// Reset the watchdog timer. The first time starts it.
        pub fn feed_watchdog(&mut self);
        /// Send a frame from the given TX buffer.
        pub fn transmit(&mut self, buffer: u8, frame: &TxFrame) -> Result<(), SendError>;
        /// Send a frame from the next free shared TX buffer.
        pub fn queue(&mut self, frame: &TxFrame) -> Result<u8, SendError>;
        /// Send as many of these frames as there are free shared TX buffers.
        pub fn queue_all(&mut self, frames: &[TxFrame]) -> Result<usize, SendError>;
        /// Do everything that is due. Call this in a loop.
        pub fn service(&mut self, now_ms: u64, interrupt_asserted: &mut impl FnMut() -> bool, on_event: &mut impl FnMut(Event<'_>)) -> bool;
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal_async::delay::DelayNs as AsyncDelayNs;

    use super::*;

    #[test]
    fn delays_in_every_unit_are_passed_on() {
        struct Total(u64);
        impl DelayNs for Total {
            fn delay_ns(&mut self, ns: u32) {
                self.0 += u64::from(ns);
            }
        }

        let mut delay = Blocking(Total(0));
        run(AsyncDelayNs::delay_ns(&mut delay, 5));
        run(AsyncDelayNs::delay_us(&mut delay, 6));
        run(AsyncDelayNs::delay_ms(&mut delay, 7));
        assert_eq!(delay.0.0, 7_006_005);
    }
}

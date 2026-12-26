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
    ($($vis:vis fn $name:ident(&mut self $(, $arg:ident: $type:ty)*) $(-> $output:ty)?;)*) => {
        $(
            /// See the method with this name of the async version.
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
            pub fn set_config(&mut self, config: Config) {
                self.0.set_config(config);
            }

            forward! {
                pub fn configure(&mut self) -> Result<(), Error<SPI::Error>>;
                pub fn is_configured(&mut self) -> Result<bool, Error<SPI::Error>>;
                pub fn device_id(&mut self) -> Result<[u8; 8], Error<SPI::Error>>;
                pub fn mode(&mut self) -> Result<Mode, Error<SPI::Error>>;
                pub fn set_mode(&mut self, mode: Mode) -> Result<(), Error<SPI::Error>>;
                pub fn sleep(&mut self) -> Result<(), Error<SPI::Error>>;
                pub fn is_responding(&mut self) -> Result<bool, Error<SPI::Error>>;
                pub fn feed_watchdog(&mut self) -> Result<(), Error<SPI::Error>>;
                pub fn set_pin_test(&mut self, test: Option<PinTest>) -> Result<(), Error<SPI::Error>>;
                pub fn software_reset(&mut self) -> Result<(), Error<SPI::Error>>;
                pub fn revision(&mut self) -> Result<Revision, Error<SPI::Error>>;
                pub fn scratch_pad(&mut self) -> Result<u16, Error<SPI::Error>>;
                pub fn set_scratch_pad(&mut self, value: u16) -> Result<(), Error<SPI::Error>>;
                pub fn force_ecc_error(&mut self, bit: Option<u8>) -> Result<(), Error<SPI::Error>>;
                pub fn ecc_error_detected(&mut self) -> Result<bool, Error<SPI::Error>>;
                pub fn read_register(&mut self, address: u16) -> Result<u32, Error<SPI::Error>>;
                pub fn write_register(&mut self, address: u16, value: u32) -> Result<(), Error<SPI::Error>>;
                pub fn take_interrupts(&mut self) -> Result<CanInterrupts, Error<SPI::Error>>;
                pub fn take_device_interrupts(&mut self) -> Result<(DeviceInterrupts, SpiErrors), Error<SPI::Error>>;
                pub fn protocol_status(&mut self) -> Result<ProtocolStatus, Error<SPI::Error>>;
                pub fn error_counters(&mut self) -> Result<ErrorCounters, Error<SPI::Error>>;
                pub fn high_priority_status(&mut self) -> Result<HighPriorityStatus, Error<SPI::Error>>;
                pub fn debug_messages(&mut self) -> Result<u8, Error<SPI::Error>>;
                pub fn is_bus_recessive(&mut self) -> Result<bool, Error<SPI::Error>>;
                pub fn timestamp(&mut self) -> Result<u16, Error<SPI::Error>>;
                pub fn reset_timestamp(&mut self) -> Result<(), Error<SPI::Error>>;
                pub fn timeout_counter(&mut self) -> Result<u16, Error<SPI::Error>>;
                pub fn restart_timeout(&mut self) -> Result<(), Error<SPI::Error>>;
                pub fn receive(&mut self, source: RxSource) -> Result<Option<RxFrame>, Error<SPI::Error>>;
                pub fn receive_all(&mut self, source: RxSource, on_frame: &mut impl FnMut(&RxFrame)) -> Result<usize, Error<SPI::Error>>;
                pub fn new_rx_buffers(&mut self) -> Result<u64, Error<SPI::Error>>;
                pub fn rx_fifo_status(&mut self, source: RxSource) -> Result<FifoStatus, Error<SPI::Error>>;
                pub fn take_tx_event(&mut self) -> Result<Option<TxEvent>, Error<SPI::Error>>;
                pub fn take_tx_events(&mut self, on_event: &mut impl FnMut(TxEvent)) -> Result<usize, Error<SPI::Error>>;
                pub fn transmit(&mut self, buffer: u8, frame: &TxFrame) -> Result<(), Error<SPI::Error>>;
                pub fn queue(&mut self, frame: &TxFrame) -> Result<u8, Error<SPI::Error>>;
                pub fn queue_all(&mut self, frames: &[TxFrame]) -> Result<usize, Error<SPI::Error>>;
                pub fn tx_status(&mut self, buffer: u8) -> Result<TxStatus, Error<SPI::Error>>;
                pub fn cancel(&mut self, buffer: u8) -> Result<(), Error<SPI::Error>>;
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
        pub fn set_bus_wanted(&mut self, wanted: bool);
        pub fn sleep(&mut self) -> bool;
        pub fn wake(&mut self);
        pub fn reconfigure(&mut self, config: Config) -> bool;
        pub fn feed_watchdog(&mut self);
        pub fn transmit(&mut self, buffer: u8, frame: &TxFrame) -> Result<(), SendError>;
        pub fn queue(&mut self, frame: &TxFrame) -> Result<u8, SendError>;
        pub fn queue_all(&mut self, frames: &[TxFrame]) -> Result<usize, SendError>;
        pub fn service(&mut self, now_ms: u64, interrupt_asserted: &mut impl FnMut() -> bool, on_event: &mut impl FnMut(Event<'_>)) -> bool;
    }
}

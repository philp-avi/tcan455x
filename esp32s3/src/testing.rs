//! What the test programs have in common.

use alloc::{boxed::Box, vec::Vec};
use core::pin::Pin;

use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use esp_hal::gpio::{Input, Output};
use log::{LevelFilter, error, info};
use tcan455x::{
    CanInterrupts, Config, Controller, DeviceInterrupts, Error, Event, Id, Mode, Tcan455x,
    WakeSource,
};

use crate::board::{SpiBus, SpiError};

pub type Device<'a> = Tcan455x<&'a mut SpiBus, &'a mut Output<'static>, Delay, 1012>;

/// A test failed, and has logged why.
pub struct Failed;

pub type TestResult<T = ()> = Result<T, Failed>;

impl From<Error<SpiError>> for Failed {
    fn from(error: Error<SpiError>) -> Self {
        error!("  the driver returned an error: {error}");
        Self
    }
}

#[macro_export]
macro_rules! check {
    ($condition:expr $(,)?) => {
        if !$condition {
            log::error!("  line {}: not true: {}", line!(), stringify!($condition));
            return Err($crate::testing::Failed);
        }
    };
}

#[macro_export]
macro_rules! check_eq {
    ($left:expr, $right:expr $(, $context:expr)? $(,)?) => {{
        let (left, right) = (&$left, &$right);
        if left != right {
            log::error!("  line {}: {} is {left:?}, not {right:?}", line!(), stringify!($left));
            $(log::error!("  with {:?}", $context);)?
            return Err($crate::testing::Failed);
        }
    }};
}

pub fn device<'a>(
    spi: &'a mut SpiBus,
    reset: &'a mut Output<'static>,
    config: Config,
) -> Device<'a> {
    Tcan455x::new(spi, reset, Delay, config).with_buffer()
}

/// The device, configured and in normal mode.
pub async fn on_bus<'a>(
    spi: &'a mut SpiBus,
    reset: &'a mut Output<'static>,
    config: Config,
) -> TestResult<Device<'a>> {
    let mut device = device(spi, reset, config);
    device.configure().await?;
    device.set_mode(Mode::Normal).await?;
    Ok(device)
}

pub fn now_ms() -> u64 {
    Instant::now().as_millis()
}

pub type TestController<'a> = Controller<&'a mut SpiBus, &'a mut Output<'static>, Delay, 1012>;

/// What a controller reported.
#[derive(Default)]
pub struct Events {
    pub received: Vec<Id>,
    pub sent: Vec<u8>,
    pub can: CanInterrupts,
    pub device: DeviceInterrupts,
    pub woken: Option<WakeSource>,
}

/// Service the controller until the condition is met, for at most this long. Returns whether it was.
pub async fn service_until(
    controller: &mut TestController<'_>,
    interrupt: &Input<'static>,
    events: &mut Events,
    ms: u64,
    condition: impl Fn(&TestController<'_>, &Events) -> bool,
) -> bool {
    let end = now_ms() + ms;
    while now_ms() < end {
        controller
            .service(
                now_ms(),
                &mut || interrupt.is_low(),
                &mut |event| match event {
                    Event::Received(frame) => events.received.push(frame.id),
                    Event::Sent(event) => events.sent.push(event.marker),
                    Event::Interrupts(flags) => events.can = events.can | flags,
                    Event::DeviceInterrupts(flags, _) => events.device = events.device | flags,
                    Event::Woken(source) => events.woken = Some(source),
                    _ => {}
                },
            )
            .await;
        if condition(controller, events) {
            return true;
        }
        Timer::after_micros(500).await;
    }
    false
}

/// A controller that is on the bus.
pub async fn controller_on_bus<'a>(
    spi: &'a mut SpiBus,
    reset: &'a mut Output<'static>,
    interrupt: &Input<'static>,
    config: Config,
) -> TestResult<TestController<'a>> {
    let mut controller = Controller::start(device(spi, reset, config), now_ms()).await;
    check!(controller.is_configured());
    controller.set_bus_wanted(true).await;
    let events = &mut Events::default();
    let is_on_bus = |controller: &TestController<'_>, _: &Events| controller.is_on_bus();
    check!(service_until(&mut controller, interrupt, events, 1000, is_on_bus).await);
    Ok(controller)
}

pub struct Summary {
    pub timeout: Duration,
    pub passed: u32,
    pub failed: Vec<&'static str>,
    start: Instant,
}

impl Summary {
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            passed: 0,
            failed: Vec::new(),
            start: Instant::now(),
        }
    }

    /// Run a test, and return whether it passed.
    ///
    /// The future is boxed because the compiler would otherwise make one function of all tests, which is too large for
    /// the processor's instructions.
    pub async fn run(
        &mut self,
        name: &'static str,
        test: Pin<Box<dyn Future<Output = TestResult> + '_>>,
    ) -> bool {
        let start = Instant::now();
        let is_ok = match with_timeout(self.timeout, test).await {
            Ok(result) => result.is_ok(),
            Err(_) => {
                log::set_max_level(LevelFilter::Info);
                error!("  timed out");
                false
            }
        };
        let ms = start.elapsed().as_millis();
        log::set_max_level(LevelFilter::Info); // It may have been interrupted while this was off
        if is_ok {
            self.passed += 1;
            info!("test {name} ... ok ({ms} ms)");
        } else {
            self.failed.push(name);
            error!("test {name} ... FAILED ({ms} ms)");
        }
        is_ok
    }

    /// Log the line that starts with `test result`.
    pub fn finish(&self) {
        for name in &self.failed {
            error!("failed: {name}");
        }
        info!(
            "test result: {}. {} passed; {} failed; finished in {} ms",
            if self.failed.is_empty() {
                "ok"
            } else {
                "FAILED"
            },
            self.passed,
            self.failed.len(),
            self.start.elapsed().as_millis(),
        );
    }
}

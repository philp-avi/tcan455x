//! Sending and receiving from different tasks, through queues.

use core::{
    cell::RefCell,
    convert::Infallible,
    fmt,
    future::{Future, pending, poll_fn},
    pin::pin,
    sync::atomic::{AtomicBool, Ordering},
    task::Poll,
};

use embassy_sync::{
    blocking_mutex::{Mutex, raw::RawMutex},
    channel::Channel,
    waitqueue::MultiWakerRegistration,
};
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::{delay::DelayNs, digital::Wait, spi::SpiDevice};

use crate::{
    Config,
    controller::{Controller, Event, MAX_SERVICE_PASSES},
    device::{DEFAULT_BUFFER_BYTES, Tcan455x},
    flags::CanInterrupts,
    frame::{RxFrame, TxFrame},
};

/// The longest time between two calls of [`Controller::service`].
const SERVICE_INTERVAL_MS: u32 = 50;

/// The tasks that wait to be on the bus. With more of them, they only wake up more often than needed.
type Waiting<M> = Mutex<M, RefCell<MultiWakerRegistration<4>>>;

/// The memory for [`split`]: up to `TX` frames to send and `RX` received ones, in addition to those in the device.
///
/// `M` is [`NoopRawMutex`](embassy_sync::blocking_mutex::raw::NoopRawMutex) if all tasks run in the same executor, and
/// otherwise [`CriticalSectionRawMutex`](embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex).
pub struct Queues<M: RawMutex, const TX: usize, const RX: usize> {
    tx: Channel<M, TxFrame, TX>,
    rx: Channel<M, RxFrame, RX>,
    can_send: AtomicBool,
    waiting: Waiting<M>,
}

impl<M: RawMutex, const TX: usize, const RX: usize> Queues<M, TX, RX> {
    /// Empty queues.
    pub const fn new() -> Self {
        Self {
            tx: Channel::new(),
            rx: Channel::new(),
            can_send: AtomicBool::new(false),
            waiting: Mutex::new(RefCell::new(MultiWakerRegistration::new())),
        }
    }
}

impl<M: RawMutex, const TX: usize, const RX: usize> Default for Queues<M, TX, RX> {
    fn default() -> Self {
        Self::new()
    }
}

/// The device is not on the bus, so the frame was dropped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OffBus;

/// Why [`Sender::try_send`] did not queue a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TrySendError {
    /// As [`struct@OffBus`].
    OffBus,
    /// The queue is full.
    Full,
}

/// Queues frames to send. Several tasks can each have a copy.
pub struct Sender<'a, M: RawMutex, const TX: usize> {
    queue: &'a Channel<M, TxFrame, TX>,
    can_send: &'a AtomicBool,
    waiting: &'a Waiting<M>,
}

impl fmt::Display for OffBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("not on the bus")
    }
}

impl core::error::Error for OffBus {}

impl fmt::Display for TrySendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::OffBus => "not on the bus",
            Self::Full => "the queue is full",
        })
    }
}

impl core::error::Error for TrySendError {}

impl<M: RawMutex, const TX: usize> Clone for Sender<'_, M, TX> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<M: RawMutex, const TX: usize> Copy for Sender<'_, M, TX> {}

impl<M: RawMutex, const TX: usize> Sender<'_, M, TX> {
    /// Wait until frames can be sent. Use this after an [`OffBus`] error rather than trying again at once, which would
    /// keep other tasks from running.
    pub async fn wait_until_on_bus(&self) {
        poll_fn(|context| {
            self.waiting
                .lock(|waiting| waiting.borrow_mut().register(context.waker()));
            if self.is_on_bus() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    /// Queue a frame, waiting for space. It is sent as soon as possible, but `Ok` does not mean that it was sent:
    /// queued frames are dropped when the device leaves the bus, as they would otherwise be sent late.
    ///
    /// Frames that the configuration does not [allow](crate::Config::allows) are dropped and logged.
    pub async fn send(&self, frame: TxFrame) -> Result<(), OffBus> {
        if !self.is_on_bus() {
            return Err(OffBus);
        }
        self.queue.send(frame).await;
        // While waiting, it may have left the bus. The frame is then dropped.
        if self.is_on_bus() {
            Ok(())
        } else {
            Err(OffBus)
        }
    }

    /// As [`send`](Self::send), without waiting.
    pub fn try_send(&self, frame: TxFrame) -> Result<(), TrySendError> {
        if !self.is_on_bus() {
            return Err(TrySendError::OffBus);
        }
        self.queue.try_send(frame).map_err(|_| TrySendError::Full)
    }

    /// Whether frames can be sent, see [`Controller::is_on_bus`].
    pub fn is_on_bus(&self) -> bool {
        self.can_send.load(Ordering::Acquire)
    }
}

/// Returns the received frames.
pub struct Receiver<'a, M: RawMutex, const RX: usize> {
    queue: &'a Channel<M, RxFrame, RX>,
}

impl<M: RawMutex, const RX: usize> Receiver<'_, M, RX> {
    /// The oldest received frame. Waits for one if there is none. While the queue is full, frames stay in the device,
    /// which loses the ones that it has no more space for.
    pub async fn receive(&mut self) -> RxFrame {
        self.queue.receive().await
    }

    /// The oldest received frame, or `None` if there is none.
    pub fn try_receive(&mut self) -> Option<RxFrame> {
        self.queue.try_receive().ok()
    }
}

/// Moves the frames between the device and the queues of a [`Sender`] and a [`Receiver`]. Everything else is done by the
/// [`Controller`] in it.
///
/// Receiving comes before sending. A late refill of the TX buffers only leaves the bus idle for a moment, while frames
/// that are received too late are lost. It does not wait for the FIFO to be empty though, which it may never be.
pub struct Runner<
    'a,
    SPI,
    RST,
    D,
    INT,
    T,
    C,
    M: RawMutex,
    const TX: usize,
    const RX: usize,
    const N: usize = DEFAULT_BUFFER_BYTES,
> {
    controller: Controller<SPI, RST, D, N>,
    interrupt: INT,
    timer: T,
    now_ms: C,
    queues: &'a Queues<M, TX, RX>,
}

/// Separate a device into a [`Sender`] and a [`Receiver`], which can be used by different tasks, and the [`Runner`]
/// that serves them.
///
/// `interrupt` is nINT, `timer` is for waiting between the periodic checks, and `now_ms` returns the milliseconds since
/// power on. The device is configured when the runner runs. This sets up the interrupts for sent frames such that the TX
/// buffers are refilled when half are empty, unless [`Config::interrupts`] has [`CanInterrupts::TX_COMPLETE`].
///
/// ```
/// use core::convert::Infallible;
///
/// use embassy_sync::blocking_mutex::raw::NoopRawMutex;
/// use embedded_hal::digital::{InputPin, OutputPin};
/// use embedded_hal_async::{delay::DelayNs, digital::Wait, spi::SpiDevice};
/// use tcan455x::{Queues, Tcan455x, TxFrame, split};
///
/// /// Sends every received frame back.
/// async fn echo(
///     device: Tcan455x<impl SpiDevice, impl OutputPin<Error = Infallible>, impl DelayNs>,
///     interrupt: impl InputPin<Error = Infallible> + Wait,
///     timer: impl DelayNs,
///     now_ms: impl FnMut() -> u64,
/// ) {
///     // 8 frames to send and 32 received ones
///     let mut queues = Queues::<NoopRawMutex, 8, 32>::new();
///     let (mut runner, sender, mut receiver) = split(device, &mut queues, interrupt, timer, now_ms);
///     runner.controller().set_bus_wanted(true).await;
///
///     let echo = async {
///         loop {
///             let frame = receiver.receive().await;
///             // Fails if the device is not on the bus
///             let _ = sender.send(TxFrame::from(&frame)).await;
///         }
///     };
///     runner.run_until(echo, &mut |event| log::info!("{event:?}")).await
/// }
/// ```
#[allow(clippy::type_complexity)]
pub fn split<SPI, RST, D, INT, T, C, M, const TX: usize, const RX: usize, const N: usize>(
    mut device: Tcan455x<SPI, RST, D, N>,
    queues: &mut Queues<M, TX, RX>,
    interrupt: INT,
    timer: T,
    mut now_ms: C,
) -> (
    Runner<'_, SPI, RST, D, INT, T, C, M, TX, RX, N>,
    Sender<'_, M, TX>,
    Receiver<'_, M, RX>,
)
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
    C: FnMut() -> u64,
    M: RawMutex,
{
    device.refill_interrupts = true;
    // From previous use
    queues.tx.clear();
    queues.rx.clear();
    *queues.can_send.get_mut() = false;

    let queues = &*queues;
    let runner = Runner {
        controller: Controller::new(device, now_ms()),
        interrupt,
        timer,
        now_ms,
        queues,
    };
    let sender = Sender {
        queue: &queues.tx,
        can_send: &queues.can_send,
        waiting: &queues.waiting,
    };
    (runner, sender, Receiver { queue: &queues.rx })
}

impl<SPI, RST, D, INT, T, C, M, const TX: usize, const RX: usize, const N: usize>
    Runner<'_, SPI, RST, D, INT, T, C, M, TX, RX, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
    INT: InputPin<Error = Infallible> + Wait,
    T: DelayNs,
    C: FnMut() -> u64,
    M: RawMutex,
{
    /// For everything other than frames, such as [`Controller::set_bus_wanted`], while this is not running. See
    /// [`run_until`](Self::run_until).
    pub fn controller(&mut self) -> &mut Controller<SPI, RST, D, N> {
        &mut self.controller
    }

    /// The device, to use it differently. It has to be configured again.
    pub fn into_device(self) -> Tcan455x<SPI, RST, D, N> {
        self.queues.can_send.store(false, Ordering::Release);
        let mut device = self.controller.into_device();
        device.refill_interrupts = false;
        device
    }

    /// Run forever. `on_event` gets everything except for the received frames.
    ///
    /// Dropping the future may lose the frames that it is just handing over. To stop without that, use
    /// [`run_until`](Self::run_until).
    pub async fn run(&mut self, on_event: &mut impl FnMut(Event<'_>)) -> Infallible {
        self.run_until(pending(), on_event).await
    }

    /// Run until this future completes, and return its output. Then the [`controller`](Self::controller) can be used,
    /// for example to leave the bus, before running again.
    ///
    /// Unlike when dropping the future of this function, no frame is lost: a dropped one may already have taken frames
    /// out of the queue.
    pub async fn run_until<O>(
        &mut self,
        stop: impl Future<Output = O>,
        on_event: &mut impl FnMut(Event<'_>),
    ) -> O {
        let mut stop = pin!(stop);
        let Self {
            controller,
            queues,
            interrupt,
            timer,
            now_ms: clock,
        } = self;
        // The device has no more space, so wait for its interrupt before sending more
        let mut tx_full = false;
        // Passes in a row that found no reason for the interrupt. One is normal, as nINT may go high late.
        let mut fruitless = 0;

        controller.ensure_started(clock()).await;
        loop {
            // In case an interrupt is missed. One timer for many passes, as setting it takes time.
            let mut timeout = pin!(timer.delay_ms(SERVICE_INTERVAL_MS));
            let mut has_timed_out = false;
            while !has_timed_out {
                let now_ms = clock();
                let mut is_asserted = || {
                    let Ok(is_low) = interrupt.is_low();
                    is_low
                };
                let mut received = 0_u8;
                let mut on_event = |event: Event<'_>| match event {
                    // There is room for it, as nothing else fills the queue
                    Event::Received(frame) => {
                        received = received.saturating_add(1);
                        _ = queues.rx.try_send(frame.clone());
                    }
                    event => {
                        if let Event::Interrupts(flags) = event {
                            tx_full &= !flags.intersects(CanInterrupts::TX_COMPLETE);
                        }
                        on_event(event);
                    }
                };

                controller.room = queues.rx.free_capacity();
                controller.one_round = true;
                let has_handled_interrupt = controller
                    .service(now_ms, &mut is_asserted, &mut on_event)
                    .await;
                fruitless = if has_handled_interrupt {
                    0
                } else {
                    MAX_SERVICE_PASSES.min(fruitless + 1)
                };
                // In case the application calls `service`
                controller.room = usize::MAX;
                controller.one_round = false;

                let can_send = controller.is_on_bus();
                let could_send = queues.can_send.swap(can_send, Ordering::AcqRel);
                if can_send && !could_send {
                    queues.waiting.lock(|waiting| waiting.borrow_mut().wake());
                }
                if !can_send {
                    queues.tx.clear();
                    tx_full = false;
                } else if !tx_full && !queues.tx.is_empty() {
                    let limit = refill_limit(controller.device().config(), received);
                    tx_full = send_queued(controller, &queues.tx, limit).await;
                }

                let has_unread = controller.has_unread();
                let mut wait = pin!(async {
                    if fruitless < MAX_SERVICE_PASSES {
                        let Ok(()) = interrupt.wait_for_low().await;
                    } else {
                        pending::<()>().await;
                    }
                });
                let mut is_ready = false;
                let stopped = poll_fn(|context| {
                    if let Poll::Ready(output) = stop.as_mut().poll(context) {
                        return Poll::Ready(Some(output));
                    }
                    if is_ready {
                        return Poll::Ready(None);
                    }
                    is_ready = wait.as_mut().poll(context).is_ready();
                    if timeout.as_mut().poll(context).is_ready() {
                        has_timed_out = true;
                        // In case the device dropped the frames without telling
                        tx_full = false;
                        is_ready = true;
                    }
                    is_ready |= !tx_full && queues.tx.poll_ready_to_receive(context).is_ready();
                    is_ready |= has_unread && queues.rx.poll_ready_to_send(context).is_ready();
                    if is_ready {
                        // Let other tasks run first, as there may always be something to do
                        context.waker().wake_by_ref();
                    }
                    Poll::Pending
                })
                .await;
                if let Some(output) = stopped {
                    return output;
                }
            }
        }
    }
}

/// How many frames to send before receiving again. The more frames had to wait beyond the watermark, the further is the
/// runner behind, and the less time is left until an RX FIFO overflows.
fn refill_limit(config: &Config, received: u8) -> u8 {
    [config.rx_fifo0, config.rx_fifo1]
        .iter()
        .filter(|fifo| fifo.elements > 0)
        .map(|fifo| (fifo.elements + fifo.watermark).saturating_sub(received))
        .min()
        .unwrap_or(u8::MAX)
        .max(1)
}

/// Send up to `limit` frames from the queue, as far as there is space in the device. Returns whether that is full.
async fn send_queued<SPI, RST, D, M, const TX: usize, const N: usize>(
    controller: &mut Controller<SPI, RST, D, N>,
    queue: &Channel<M, TxFrame, TX>,
    limit: u8,
) -> bool
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
    M: RawMutex,
{
    let config = *controller.device().config();
    let mut left = limit;
    let mut next_frame = || {
        left = left.checked_sub(1)?;
        loop {
            let frame = queue.try_receive().ok()?;
            if config.tx_buffers.shared > 0 && config.allows(&frame) {
                return Some(frame);
            }
            error!("The configuration does not allow to send {:?}", frame);
        }
    };
    if config.tx_buffers.shared == 0 {
        next_frame(); // Drops all of them
        return false;
    }
    controller.queue_from(&mut next_frame).await
}

#[cfg(test)]
mod tests {
    use core::task::{Context, Waker};
    use std::{cell::Cell, rc::Rc, sync::Arc, task::Wake, vec, vec::Vec};

    use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
    use embedded_hal::digital::ErrorType;

    use super::*;
    use crate::{
        config::{
            DataSize, Operation, RxBuffers, RxFifo, Timeout, TimeoutSource, TxBuffers, TxOrder,
            Unmatched,
        },
        filter::StandardFilter,
        frame::Id,
        regs,
        sim::{BusFrame, Sim, poll_times, yield_now},
    };

    const CONFIG: Config = Config {
        rx_fifo0: RxFifo::new(8, DataSize::Bytes8),
        tx_buffers: TxBuffers {
            dedicated: 1,
            shared: 8,
            order: TxOrder::Fifo,
            data_size: DataSize::Bytes8,
        },
        ..Config::DEFAULT
    };

    struct Pin(Sim);

    impl ErrorType for Pin {
        type Error = Infallible;
    }

    impl InputPin for Pin {
        fn is_high(&mut self) -> Result<bool, Infallible> {
            Ok(!self.0.interrupt_asserted())
        }

        fn is_low(&mut self) -> Result<bool, Infallible> {
            Ok(self.0.interrupt_asserted())
        }
    }

    impl Wait for Pin {
        async fn wait_for_low(&mut self) -> Result<(), Infallible> {
            while !self.0.interrupt_asserted() {
                yield_now().await;
            }
            Ok(())
        }

        async fn wait_for_high(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }

        async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }

        async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }

        async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }
    }

    /// Time only passes when a test says so.
    #[derive(Clone)]
    struct Time(Rc<Cell<u64>>);

    impl DelayNs for Time {
        async fn delay_ns(&mut self, ns: u32) {
            let end = self.0.get() + u64::from(ns.div_ceil(1_000_000));
            while self.0.get() < end {
                yield_now().await;
            }
        }
    }

    struct Bench<'a, const RX: usize = 4> {
        sim: Sim,
        time: Time,
        sender: Sender<'a, NoopRawMutex, 4>,
        receiver: Receiver<'a, NoopRawMutex, RX>,
    }

    impl<const RX: usize> Bench<'_, RX> {
        /// Let the runner do what it can without time passing. It polls the test once each time it has to wait.
        async fn settle(&self) {
            for _ in 0..20 {
                yield_now().await;
            }
        }

        async fn pass_time(&self, ms: u64) {
            for _ in 0..ms.div_ceil(50) {
                self.time.0.set(self.time.0.get() + 50);
                self.sim.pass_time(50);
                self.settle().await;
            }
        }

        fn sent(&self) -> Vec<u8> {
            self.sim.sent().iter().map(|frame| frame.data[0]).collect()
        }

        fn take_received(&mut self) -> Vec<u8> {
            core::iter::from_fn(|| self.receiver.try_receive())
                .map(|frame| frame.data()[0])
                .collect()
        }
    }

    /// Run a test on the bus, together with the runner.
    fn run(config: Config, test: impl AsyncFnOnce(Bench)) {
        run_with_queue::<4>(config, test);
    }

    fn run_with_queue<const RX: usize>(config: Config, test: impl AsyncFnOnce(Bench<'_, RX>)) {
        let sim = Sim::new();
        let time = Time(Rc::new(Cell::new(0)));
        let clock = time.clone();
        let mut queues = Queues::new();
        let (mut runner, sender, receiver) = split(
            sim.async_driver(config.validated()),
            &mut queues,
            Pin(sim.clone()),
            time.clone(),
            move || clock.0.get(),
        );
        let bench = Bench {
            sim,
            time,
            sender,
            receiver,
        };
        poll_times(runner.controller().set_bus_wanted(true), 100).unwrap();
        let test = async {
            bench.pass_time(300).await;
            assert!(bench.sender.is_on_bus());
            test(bench).await;
        };
        let mut on_event = |_: Event<'_>| {};
        let run = runner.run_until(test, &mut on_event);
        poll_times(run, 1_000_000).expect("the test has ended");
    }

    fn frame(number: u8) -> TxFrame {
        TxFrame::classic(Id::Standard(0x700), &[number]).unwrap()
    }

    #[test]
    fn frames_are_moved_without_time_passing() {
        run(CONFIG, async |mut bench| {
            for i in 0..20 {
                bench.sender.send(frame(i)).await.unwrap();
                bench.sim.receive(0x700, &[i]);
                bench.settle().await;
                assert_eq!(bench.sent(), Vec::from_iter(0..=i));
                assert_eq!(bench.receiver.receive().await.data(), [i]);
            }
        });
    }

    #[test]
    fn tx_buffers_are_refilled_when_half_are_empty() {
        run(CONFIG, async |bench| {
            bench.sim.set_bus_busy(true);
            for i in 0..12 {
                bench.sender.send(frame(i)).await.unwrap();
                bench.settle().await;
            }
            // 8 in the device and 4 in the queue
            assert_eq!(bench.sender.try_send(frame(0)), Err(TrySendError::Full));

            for next in (12..200).step_by(4) {
                bench.sim.send_frames(3);
                bench.settle().await;
                let pending = bench.sim.reg(regs::TXBRP).count_ones();
                assert_eq!(pending, 5, "no interrupt yet");
                bench.sim.send_frames(1);
                bench.settle().await;
                assert_eq!(bench.sim.reg(regs::TXBRP).count_ones(), 8);
                for i in next..next + 4 {
                    bench.sender.try_send(frame(i)).unwrap();
                }
                bench.settle().await;
            }
            assert_eq!(bench.sent(), Vec::from_iter(0..188));
        });
    }

    #[test]
    fn tx_queue_is_refilled_after_any_frame() {
        let mut config = CONFIG;
        config.tx_buffers.order = TxOrder::Priority;
        run(config, async |bench| {
            bench.sim.set_bus_busy(true);
            for i in 0..12 {
                bench.sender.send(frame(i)).await.unwrap();
                bench.settle().await;
            }
            for _ in 0..4 {
                bench.sim.send_frames(1);
                bench.settle().await;
                assert_eq!(bench.sim.reg(regs::TXBRP).count_ones(), 8);
            }
        });
    }

    /// The interrupt may then be raised again before the runner waits for it.
    #[test]
    fn frames_that_arrive_while_the_runner_is_busy_are_received() {
        for spacing in 1..8 {
            for count in (0..60).step_by(3) {
                run(CONFIG, async |mut bench| {
                    bench.sim.receive(0x700, &[0]);
                    for i in 1..=count {
                        let frame = BusFrame::classic(Id::Standard(0x700), &[0]);
                        bench.sim.receive_after(i * spacing, frame);
                    }
                    for _ in 0..20 {
                        bench.settle().await;
                        bench.take_received();
                    }
                    assert!(!bench.sim.interrupt_asserted());
                    assert_eq!(bench.sim.reg(regs::RXF0S) & 0x7F, 0);
                });
            }
        }
    }

    /// Whatever the number of buffers and frames, nothing gets stuck.
    #[test]
    fn everything_is_sent() {
        for order in [TxOrder::Fifo, TxOrder::Priority] {
            for shared in 1..=5 {
                let mut config = CONFIG;
                config.tx_buffers.shared = shared;
                config.tx_buffers.order = order;
                run(config, async |bench| {
                    bench.sim.set_bus_busy(true);
                    let mut next = 0;
                    while bench.sim.sent().len() < 60 {
                        // The amounts differ, so that the queue runs empty now and then
                        for _ in 0..next % 4 + 1 {
                            if next < 60 && bench.sender.try_send(frame(next)).is_ok() {
                                next += 1;
                            }
                        }
                        bench.settle().await;
                        let before = bench.sim.sent().len();
                        bench.sim.send_frames(usize::from(next % 3) + 1);
                        assert!(bench.sim.sent().len() > before, "nothing to send");
                        bench.settle().await;
                    }
                    let mut sent = bench.sent();
                    if order == TxOrder::Priority {
                        sent.sort(); // All have the same ID
                    }
                    assert_eq!(sent, Vec::from_iter(0..60));
                });
            }
        }
    }

    #[test]
    fn received_frames_wait_in_the_device_when_the_queue_is_full() {
        for watermark in [0, 3] {
            let mut config = CONFIG;
            config.rx_fifo0.watermark = watermark;
            run(config, async |mut bench| {
                for i in 0..12 {
                    bench.sim.receive(0x700, &[i]);
                    bench.settle().await;
                }
                assert_eq!(bench.sim.reg(regs::RXF0S) & 0x7F, 8);
                // Sending goes on
                bench.sender.send(frame(1)).await.unwrap();
                bench.settle().await;
                assert_eq!(bench.sent(), [1]);

                let mut received = vec![];
                for _ in 0..3 {
                    received.extend(bench.take_received());
                    bench.settle().await;
                }
                assert_eq!(received, Vec::from_iter(0..12));
            });
        }
    }

    /// Without time passing, as waiting for the next regular check would delay them.
    #[test]
    fn frames_in_rx_buffers_wait_in_the_device_when_the_queue_is_full() {
        let mut config = CONFIG;
        config.standard_filters = const { &[StandardFilter::to_buffer(0x123, 1)] };
        config.rx_buffers = RxBuffers {
            count: 2,
            data_size: DataSize::Bytes8,
        };
        run(config, async |mut bench| {
            for i in 0..4 {
                bench.sim.receive(0x700, &[i]);
                bench.settle().await;
            }
            bench.sim.receive(0x123, &[4]);
            bench.settle().await;
            assert_eq!(bench.take_received(), [0, 1, 2, 3]);
            bench.settle().await;
            assert_eq!(bench.take_received(), [4]);
        });
    }

    /// Reading the frames comes before the transactions for sending, or the third one is lost.
    #[test]
    fn receiving_comes_before_sending() {
        let mut config = CONFIG;
        config.rx_fifo0.elements = 2;
        run(config, async |mut bench| {
            bench.sender.try_send(frame(0)).unwrap();
            bench.sim.receive(0x700, &[1]);
            bench.sim.receive(0x700, &[2]);
            let third = BusFrame::classic(Id::Standard(0x700), &[3]);
            bench.sim.receive_after(6, third);
            bench.settle().await;
            assert_eq!(bench.take_received(), [1, 2, 3]);
            assert_eq!(bench.sent(), [0]);
        });
    }

    #[test]
    fn sending_does_not_wait_for_a_pause_in_receiving() {
        for watermark in [0, 3] {
            let mut config = CONFIG;
            config.rx_fifo0.watermark = watermark;
            run_with_queue::<200>(config, async |mut bench| {
                let start = bench.sim.traffic().0;
                (0..3).for_each(|_| bench.sim.receive(0x700, &[0]));
                for i in 1..100 {
                    let frame = BusFrame::classic(Id::Standard(0x700), &[0]);
                    bench.sim.receive_after(3 * i, frame);
                }
                bench.sender.try_send(frame(7)).unwrap();
                while bench.sent().is_empty() {
                    yield_now().await;
                }
                let transactions = bench.sim.traffic().0 - start;
                assert!(transactions < 15, "{transactions}");
                for _ in 0..20 {
                    bench.settle().await;
                }
                assert_eq!(bench.take_received().len(), 102);
            });
        }
    }

    /// Fewer than the watermark, so without an interrupt. Later than this, the FIFO has been empty, which restarts the
    /// timeout.
    #[test]
    fn frames_that_arrive_while_reading_are_not_left_in_the_fifo() {
        let mut config = CONFIG;
        config.rx_fifo0.watermark = 3;
        let other_fifo = Config {
            rx_fifo0: CONFIG.rx_fifo0,
            rx_fifo1: config.rx_fifo0,
            unmatched_standard: Unmatched::StoreInFifo1,
            ..CONFIG
        };
        for (config, delay) in [config, other_fifo]
            .into_iter()
            .flat_map(|config| (1..6).map(move |delay| (config, delay)))
        {
            run(config, async |mut bench| {
                (0..3).for_each(|_| bench.sim.receive(0x700, &[0]));
                let late = BusFrame::classic(Id::Standard(0x700), &[0]);
                bench.sim.receive_after(delay, late);
                bench.settle().await;
                assert_eq!(bench.take_received().len(), 4, "after {delay}");
            });
        }
    }

    /// Without time passing, as an interrupt that is taken for a stuck one is only handled after a while.
    #[test]
    fn interrupts_during_any_transaction_are_handled() {
        let mut config = CONFIG;
        config.rx_fifo0.watermark = 3;
        let mut tested = 0;
        for delay in 1..12 {
            run_with_queue::<8>(config, async |mut bench| {
                let start = bench.sim.traffic().0;
                (0..3).for_each(|_| bench.sim.receive(0x700, &[0]));
                for _ in 0..3 {
                    let frame = BusFrame::classic(Id::Standard(0x700), &[0]);
                    bench.sim.receive_after(delay, frame);
                }
                bench.settle().await;
                let transactions = bench.sim.traffic().0 - start;
                if transactions < delay {
                    return; // They never arrived
                }
                tested += 1;
                assert_eq!(bench.take_received().len(), 6, "after {delay}");
            });
        }
        assert!(tested >= 5, "{tested}");
    }

    /// nINT, but it takes a while to go high.
    struct SlowPin {
        sim: Sim,
        delay: u32,
        left: u32,
    }

    impl ErrorType for SlowPin {
        type Error = Infallible;
    }

    impl InputPin for SlowPin {
        fn is_high(&mut self) -> Result<bool, Infallible> {
            Ok(!self.is_low()?)
        }

        fn is_low(&mut self) -> Result<bool, Infallible> {
            if self.sim.interrupt_asserted() {
                self.left = self.delay;
                return Ok(true);
            }
            let is_low = self.left > 0;
            self.left = self.left.saturating_sub(1);
            Ok(is_low)
        }
    }

    impl Wait for SlowPin {
        async fn wait_for_low(&mut self) -> Result<(), Infallible> {
            while !self.is_low()? {
                yield_now().await;
            }
            Ok(())
        }

        async fn wait_for_high(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }

        async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }

        async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }

        async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
            unimplemented!()
        }
    }

    /// The runner then finds no flags, while the next frame may already arrive. Without time passing.
    #[test]
    fn interrupt_that_goes_high_late_is_not_taken_for_a_stuck_one() {
        for (delay, transactions) in (0..5).flat_map(|delay| (1..12).map(move |t| (delay, t))) {
            let sim = Sim::new();
            let time = Time(Rc::new(Cell::new(0)));
            let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
            let pin = SlowPin {
                sim: sim.clone(),
                delay,
                left: 0,
            };
            let (mut runner, _sender, mut receiver) = split(
                sim.async_driver(CONFIG.validated()),
                &mut queues,
                pin,
                time.clone(),
                || time.0.get(),
            );
            poll_times(runner.controller().set_bus_wanted(true), 100).unwrap();
            let mut on_event = |_: Event<'_>| {};
            let mut run = pin!(runner.run(&mut on_event));
            for _ in 0..6 {
                time.0.set(time.0.get() + 50);
                assert!(poll_times(run.as_mut(), 1000).is_none());
            }

            let start = sim.traffic().0;
            sim.receive(0x700, &[1]);
            let second = BusFrame::classic(Id::Standard(0x700), &[2]);
            sim.receive_after(transactions, second);
            assert!(poll_times(run.as_mut(), 1000).is_none());
            if sim.traffic().0 - start < transactions {
                continue; // It never arrived
            }
            assert_eq!(receiver.try_receive().unwrap().data(), [1]);
            let second = receiver.try_receive();
            assert!(second.is_some(), "{delay}, {transactions}");
        }
    }

    /// The runner keeps checking it, but not all the time.
    #[test]
    fn stuck_interrupt_leaves_time_for_others() {
        let sim = Sim::new();
        let time = Time(Rc::new(Cell::new(0)));
        let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
        let pin = SlowPin {
            sim: sim.clone(),
            delay: u32::MAX,
            left: u32::MAX,
        };
        let (mut runner, _sender, _receiver) = split(
            sim.async_driver(CONFIG.validated()),
            &mut queues,
            pin,
            time.clone(),
            || time.0.get(),
        );
        poll_times(runner.controller().set_bus_wanted(true), 100).unwrap();
        let mut on_event = |_: Event<'_>| {};
        let mut run = pin!(runner.run(&mut on_event));
        for _ in 0..6 {
            time.0.set(time.0.get() + 50);
            assert!(poll_times(run.as_mut(), 1000).is_none());
        }
        let before = sim.traffic();
        assert!(poll_times(run.as_mut(), 1000).is_none());
        assert_eq!(sim.traffic(), before);
        time.0.set(time.0.get() + 50);
        assert!(poll_times(run.as_mut(), 1000).is_none());
        assert!(sim.traffic() > before);
    }

    #[test]
    fn tasks_can_wait_until_the_device_is_on_the_bus() {
        let sim = Sim::new();
        let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
        let driver = sim.async_driver(CONFIG.validated());
        let timer = Time(Rc::new(Cell::new(0)));
        let (mut runner, sender, _) = split(driver, &mut queues, Pin(sim.clone()), timer, || 0);
        let mut on_event = |_: Event<'_>| {};
        assert!(poll_times(sender.wait_until_on_bus(), 100).is_none());
        poll_times(runner.controller().set_bus_wanted(true), 100).unwrap();
        // No time passes
        let run = runner.run_until(sender.wait_until_on_bus(), &mut on_event);
        poll_times(run, 10_000).expect("it is on the bus");
        assert_eq!(sender.try_send(frame(1)), Ok(()));
    }

    /// They may be other tasks, which only run when woken.
    #[test]
    fn tasks_that_wait_for_the_bus_are_woken() {
        #[derive(Default)]
        struct Woken(AtomicBool);
        impl Wake for Woken {
            fn wake(self: Arc<Self>) {
                self.0.store(true, Ordering::Relaxed);
            }
        }

        let sim = Sim::new();
        let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
        let driver = sim.async_driver(CONFIG.validated());
        let timer = Time(Rc::new(Cell::new(0)));
        let (mut runner, sender, _) = split(driver, &mut queues, Pin(sim.clone()), timer, || 0);
        let woken = Arc::new(Woken::default());
        let waker = Waker::from(woken.clone());
        let mut waiting = pin!(sender.wait_until_on_bus());
        let is_ready = |waiting: core::pin::Pin<&mut _>| {
            Future::poll(waiting, &mut Context::from_waker(&waker)).is_ready()
        };
        assert!(!is_ready(waiting.as_mut()));

        let mut on_event = |_: Event<'_>| {};
        for wanted in [false, true] {
            poll_times(runner.controller().set_bus_wanted(wanted), 100).unwrap();
            assert!(poll_times(runner.run(&mut on_event), 10_000).is_none());
            assert_eq!(woken.0.load(Ordering::Relaxed), wanted);
        }
        assert!(is_ready(waiting.as_mut()));
    }

    /// Stopping the runner is the only way to use the controller, so this must not disturb the device.
    #[test]
    fn running_again_does_not_configure_the_device_again() {
        let sim = Sim::new();
        let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
        let driver = sim.async_driver(CONFIG.validated());
        let timer = Time(Rc::new(Cell::new(0)));
        let (mut runner, _, _) = split(driver, &mut queues, Pin(sim.clone()), timer, || 0);
        let mut on_event = |_: Event<'_>| {};
        for _ in 0..3 {
            assert!(poll_times(runner.run(&mut on_event), 10_000).is_none());
            assert_eq!(sim.resets(), 1);
        }
        assert_eq!(poll_times(runner.controller().sleep(), 1000), Some(true));
        assert!(poll_times(runner.run(&mut on_event), 10_000).is_none());
        assert!(sim.is_asleep());

        // Not at once after a failure either
        let resets = sim.resets();
        sim.set_unpowered(Some(0xFF));
        assert!(poll_times(runner.controller().wake(), 10_000).is_some());
        assert!(poll_times(runner.run(&mut on_event), 10_000).is_none());
        assert_eq!(sim.resets(), resets + 1);
    }

    #[test]
    fn frames_are_dropped_without_shared_tx_buffers() {
        let mut config = CONFIG;
        config.tx_buffers.shared = 0;
        run(config, async |bench| {
            for i in 0..12 {
                bench.settle().await;
                assert_eq!(bench.sender.try_send(frame(i)), Ok(()));
            }
        });
    }

    #[test]
    fn full_device_is_left_alone() {
        run(CONFIG, async |bench| {
            bench.sim.set_bus_busy(true);
            for i in 0..12 {
                bench.sender.send(frame(i)).await.unwrap();
                bench.settle().await;
            }
            let before = bench.sim.traffic();
            bench.settle().await;
            assert_eq!(bench.sim.traffic(), before);
        });
    }

    #[test]
    fn refills_are_shorter_the_more_frames_had_to_wait() {
        let mut config = CONFIG;
        config.rx_fifo0.elements = 14;
        assert_eq!(refill_limit(&config, 1), 13);
        assert_eq!(refill_limit(&config, 12), 2);
        assert_eq!(refill_limit(&config, 200), 1);
        config.rx_fifo0.watermark = 7;
        assert_eq!(refill_limit(&config, 7), 14);
        config.rx_fifo1.elements = 5;
        assert_eq!(refill_limit(&config, 3), 2);
        config.rx_fifo0.elements = 0;
        config.rx_fifo1.elements = 0;
        assert_eq!(refill_limit(&config, 1), u8::MAX);
    }

    #[test]
    fn refills_leave_time_for_receiving() {
        let mut config = CONFIG;
        config.tx_buffers.shared = 4;
        config.rx_fifo0.elements = 4;
        run(config, async |bench| {
            bench.sim.set_bus_busy(true);
            (0..2).for_each(|_| bench.sim.receive(0x700, &[0]));
            (0..4).for_each(|i| bench.sender.try_send(frame(i)).unwrap());
            while bench.sim.reg(regs::TXBRP) == 0 {
                yield_now().await;
            }
            assert_eq!(bench.sim.reg(regs::TXBRP).count_ones(), 2);
            bench.settle().await;
            assert_eq!(bench.sim.reg(regs::TXBRP).count_ones(), 4);
        });
    }

    /// The runner is in the middle of a transfer when the application queues more, as with separate tasks. However
    /// many polls that is after the previous frames, the runner notices them without time passing.
    #[test]
    fn frames_that_are_queued_during_a_transfer_are_sent() {
        for (first, polls) in (1..=4).flat_map(|first| (0..60).map(move |polls| (first, polls))) {
            let sim = Sim::new();
            let time = Time(Rc::new(Cell::new(0)));
            let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
            let (mut runner, sender, _receiver) = split(
                sim.async_driver(CONFIG.validated()),
                &mut queues,
                Pin(sim.clone()),
                time.clone(),
                || time.0.get(),
            );
            poll_times(runner.controller().set_bus_wanted(true), 100).unwrap();
            let mut on_event = |_: Event<'_>| {};
            let mut run = pin!(runner.run(&mut on_event));
            for _ in 0..6 {
                time.0.set(time.0.get() + 50);
                assert!(poll_times(run.as_mut(), 1000).is_none());
            }

            sim.set_bus_busy(true);
            (0..first).for_each(|i| sender.try_send(frame(i)).unwrap());
            assert!(poll_times(run.as_mut(), polls).is_none());
            sender.try_send(frame(first)).ok();
            assert!(poll_times(run.as_mut(), 1000).is_none());
            let queued = sender.queue.len();
            assert_eq!(queued, 0, "{first} frames, {polls} polls");
        }
    }

    #[test]
    fn frames_are_not_sent_late() {
        run(CONFIG, async |bench| {
            bench.sim.set_bus_busy(true);
            for i in 0..12 {
                bench.sender.send(frame(i)).await.unwrap();
                bench.settle().await;
            }
            // One more is waiting for space
            let sender = bench.sender;
            let mut waiting = pin!(sender.send(frame(12)));
            assert_eq!(poll_times(waiting.as_mut(), 1), None);

            bench.sim.bus_off();
            bench.settle().await;
            assert!(!bench.sender.is_on_bus());
            assert_eq!(waiting.await, Err(OffBus));
            assert_eq!(bench.sender.send(frame(0)).await, Err(OffBus));
            assert_eq!(bench.sender.try_send(frame(0)), Err(TrySendError::OffBus));

            bench.pass_time(2000).await;
            bench.sim.set_bus_busy(false);
            assert!(bench.sender.is_on_bus());
            bench.sender.send(frame(99)).await.unwrap();
            bench.settle().await;
            assert_eq!(bench.sent(), [99]);
        });
    }

    #[test]
    fn impossible_frames_are_skipped() {
        run(CONFIG, async |bench| {
            let too_long = TxFrame::fd(Id::Standard(1), &[0; 12], false).unwrap();
            for frame in [frame(1), too_long, frame(2)] {
                bench.sender.try_send(frame).unwrap();
            }
            bench.settle().await;
            assert_eq!(bench.sent(), [1, 2]);
        });
    }

    /// Frames in both directions at full speed, with one interrupt for several.
    #[test]
    fn continuous_traffic_takes_few_transactions() {
        let config = Config {
            operation: Operation::InternalLoopback,
            rx_fifo0: RxFifo {
                watermark: 4,
                ..RxFifo::new(8, DataSize::Bytes8)
            },
            timeout: Some(Timeout {
                source: TimeoutSource::RxFifo0,
                period: 1000,
            }),
            ..CONFIG
        };
        run(config, async |mut bench| {
            bench.sim.set_bus_busy(true);
            let mut next = 0;
            let mut received = vec![];
            let before = bench.sim.traffic().0;
            while received.len() < 200 {
                while next < 200 && bench.sender.try_send(frame(next)).is_ok() {
                    next += 1;
                }
                bench.settle().await;
                bench.sim.send_frames(1);
                bench.settle().await;
                if bench.sim.reg(regs::TXBRP) == 0 {
                    bench.sim.expire_timeout();
                    bench.settle().await;
                }
                received.extend(bench.take_received());
            }
            assert_eq!(received, Vec::from_iter(0..200));
            let transactions = bench.sim.traffic().0 - before;
            assert!(transactions < 200 * 7 / 2, "{transactions}");
        });
    }

    #[test]
    fn the_runner_can_be_stopped_and_continued() {
        let sim = Sim::new();
        let time = Time(Rc::new(Cell::new(0)));
        let mut queues = Queues::<NoopRawMutex, 4, 4>::new();
        let (mut runner, sender, mut receiver) = split(
            sim.async_driver(CONFIG.validated()),
            &mut queues,
            Pin(sim.clone()),
            time.clone(),
            || time.0.get(),
        );
        for i in 0..20 {
            let wanted = i % 4 != 3;
            poll_times(runner.controller().set_bus_wanted(wanted), 1000).unwrap();
            let stop = async {
                for _ in 0..200 {
                    time.0.set(time.0.get() + 2);
                    yield_now().await;
                }
                assert_eq!(sender.try_send(frame(i)).is_ok(), wanted);
                if wanted {
                    sim.receive(0x700, &[i]);
                }
                for _ in 0..20 {
                    yield_now().await;
                }
                7
            };
            let mut on_event = |_: Event<'_>| {};
            let run = runner.run_until(stop, &mut on_event);
            assert_eq!(poll_times(run, 1_000_000), Some(7));
            assert_eq!(receiver.try_receive().is_some(), wanted);
        }
        assert_eq!(sim.sent().len(), 15);
        assert!(!runner.into_device().refill_interrupts);
        assert!(!sender.is_on_bus());
    }

    #[test]
    fn handles_can_be_used_by_different_tasks() {
        fn assert_send<T: Send>(_: T) {}

        let mut queues = Queues::<CriticalSectionRawMutex, 4, 4>::new();
        let sim = Sim::new();
        let device = sim.async_driver(CONFIG.validated());
        let (_, sender, mut receiver) = split(device, &mut queues, (), (), || 0);
        assert_send(sender.send(frame(0)));
        assert_send(receiver.receive());
        assert_send(sender);
        assert_send(receiver);
    }

    #[test]
    fn spi_failure_does_not_stop_the_traffic() {
        for executed in [false, true] {
            for n in 0.. {
                let has_failed = Cell::new(false);
                run(CONFIG, async |mut bench| {
                    bench.sim.fail_after(n, executed);
                    let mut received = vec![];
                    for i in 0..10 {
                        // Fails while the runner does not know whether the device is on the bus
                        let _ = bench.sender.try_send(frame(i));
                        bench.sim.receive(0x700, &[i]);
                        bench.settle().await;
                        received.append(&mut bench.take_received());
                    }
                    has_failed.set(bench.sim.has_failed());
                    for _ in 0..10 {
                        bench.pass_time(100).await;
                        received.append(&mut bench.take_received());
                    }
                    assert_eq!(received, Vec::from_iter(0..10), "transaction {n}");

                    assert!(bench.sender.is_on_bus());
                    bench.sender.send(frame(99)).await.unwrap();
                    bench.settle().await;
                    let sent = bench.sent();
                    assert_eq!(sent.last(), Some(&99));
                    assert!(sent.is_sorted_by(|a, b| a < b), "{sent:?}");
                });
                if !has_failed.get() {
                    assert!(n > 30);
                    break;
                }
            }
        }
    }

    #[test]
    fn errors_have_a_description() {
        assert_eq!(std::format!("{OffBus}"), "not on the bus");
        let texts = [TrySendError::OffBus, TrySendError::Full].map(|error| std::format!("{error}"));
        assert_eq!(texts, ["not on the bus", "the queue is full"]);
    }
}

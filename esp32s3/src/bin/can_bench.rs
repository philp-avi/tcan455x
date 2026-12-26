//! Measures how fast the TCAN455x driver can move CAN FD frames with 64 data bytes. The device is in internal loopback
//! mode: it receives its own frames and sends nothing on the bus, so no other node is needed. It does need 12 V.
//!
//! Every frame is both written and read over SPI, twice the work of only receiving. It compares an interrupt per frame
//! with one per several frames, and calling the driver directly with using its queues. Run it with
//! `cargo run --release --bin can_bench`.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use embassy_executor::Spawner;
use embassy_futures::{select::select3, yield_now};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use embedded_hal::spi::{ErrorType, Operation as SpiOperation};
use embedded_hal_async::spi::SpiDevice;
use esp_backtrace as _;
use esp_hal::gpio::{Input, Output};
use log::{error, info};
use tcan455x::{
    CanInterrupts, Config, Error, Event, Id, Mode, Queues, RxFrame, RxSource, Tcan455x, TxFrame,
    config::{
        BitTiming, Clock, DataSize, Fd, Operation, RxFifo, Timeout, TimeoutSource, TxBuffers,
        TxOrder,
    },
    split,
};
use tcan455x_esp32s3::board::{Board, SpiBus, SpiError, spi_config};

esp_bootloader_esp_idf::esp_app_desc!();

type Device = Tcan455x<Spi2, Output<'static>, Delay, 1012>;

const TX_BUFFERS: u8 = 14;
const MEASURING_TIME: Duration = Duration::from_secs(2);

/// 0 for an interrupt per frame.
const WATERMARKS: [u8; 3] = [0, 4, 7];

/// Shorter transfers are done by the processor: none, or only registers. The best one for each watermark.
const DMA_SIZES: [usize; 3] = [0, 16, 16];

/// Received frames in memory, in addition to those in the device.
const RX_QUEUE: usize = 16;

const fn config(data_bit_rate: u32, watermark: u8) -> Config {
    let timing = BitTiming::data(Clock::Mhz40, data_bit_rate, 750).unwrap();
    Config {
        operation: Operation::InternalLoopback,
        timing: BitTiming::nominal(Clock::Mhz40, 1_000_000, 800).unwrap(),
        fd: Some(Fd {
            delay_compensation: None, // There is no transceiver delay in loopback
            ..Fd::new(timing)
        }),
        rx_fifo0: RxFifo {
            watermark,
            ..RxFifo::new(TX_BUFFERS, DataSize::Bytes64) // So it cannot overflow
        },
        // 7 of these frames have about 5000 bits
        timeout: Some(Timeout {
            source: TimeoutSource::RxFifo0,
            period: 8000,
        }),
        tx_buffers: TxBuffers {
            dedicated: 0,
            shared: TX_BUFFERS,
            order: TxOrder::Fifo,
            data_size: DataSize::Bytes64,
        },
        ..Config::DEFAULT
    }
    .validated()
}

const CONFIGS: [(u32, [Config; 3]); 3] = [
    (2, configs(2_000_000)),
    (5, configs(5_000_000)),
    (8, configs(8_000_000)),
];

const fn configs(data_bit_rate: u32) -> [Config; 3] {
    [
        config(data_bit_rate, WATERMARKS[0]),
        config(data_bit_rate, WATERMARKS[1]),
        config(data_bit_rate, WATERMARKS[2]),
    ]
}

/// The SPI device, with a DMA size that can be changed while the driver owns it.
struct Spi2 {
    device: SpiBus,
    dma_size: usize,
}

static DMA_SIZE: AtomicUsize = AtomicUsize::new(0);
static TRANSACTIONS: AtomicU32 = AtomicU32::new(0);

impl ErrorType for Spi2 {
    type Error = SpiError;
}

impl SpiDevice for Spi2 {
    async fn transaction(
        &mut self,
        operations: &mut [SpiOperation<'_, u8>],
    ) -> Result<(), SpiError> {
        let dma_size = DMA_SIZE.load(Ordering::Relaxed);
        if dma_size != self.dma_size {
            self.device
                .bus_mut()
                .apply_config(&spi_config(dma_size))
                .expect("only the DMA size differs");
            self.dma_size = dma_size;
        }
        TRANSACTIONS.fetch_add(1, Ordering::Relaxed);
        self.device.transaction(operations).await
    }
}

/// Counts how often the processor has nothing better to do.
static IDLE_COUNT: AtomicU32 = AtomicU32::new(0);

#[embassy_executor::task]
async fn idle() -> ! {
    loop {
        IDLE_COUNT.fetch_add(1, Ordering::Relaxed);
        yield_now().await;
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let Board {
        spi,
        reset,
        wake: _wake,
        mut interrupt,
        ..
    } = Board::init(0);
    let spi = Spi2 {
        device: spi,
        dma_size: 0,
    };
    let mut device = Tcan455x::new(spi, reset, Delay, CONFIGS[0].1[0]).with_buffer::<1012>();

    spawner.spawn(idle().unwrap());
    Timer::after_secs(2).await; // Time to connect the monitor
    IDLE_COUNT.store(0, Ordering::Relaxed);
    Timer::after(MEASURING_TIME).await;
    let idle_count = IDLE_COUNT.load(Ordering::Relaxed);

    loop {
        info!("Mbps  frames/IRQ  queues  frames/s  lost  wrong  transfers/frame  CPU %");
        for (data_bit_rate, configs) in CONFIGS {
            for ((watermark, config), dma_size) in
                WATERMARKS.into_iter().zip(configs).zip(DMA_SIZES)
            {
                device.set_config(config);
                DMA_SIZE.store(dma_size, Ordering::Relaxed);
                for queues in [false, true] {
                    let result = if queues {
                        let result;
                        (device, result) = measure_queues(device, &mut interrupt).await;
                        Ok(result)
                    } else {
                        measure(&mut device, &mut interrupt).await
                    };
                    match result {
                        Ok(result) => {
                            let ms = MEASURING_TIME.as_millis() as u32;
                            let idle = result.idle_count / (idle_count / 100).max(1);
                            let transfers = result.transactions * 10 / result.received.max(1);
                            info!(
                                "{data_bit_rate:4}  {:10}  {:>6}  {:8}  {:4}  {:5}  {:13}.{}  {:5}",
                                watermark.max(1),
                                if queues { "yes" } else { "no" },
                                result.received * 1000 / ms,
                                result.lost,
                                result.wrong,
                                transfers / 10,
                                transfers % 10,
                                100 - idle.min(100),
                            );
                        }
                        Err(error) => error!("failed: {error:X?}"),
                    }
                }
            }
        }
        Timer::after_secs(5).await;
    }
}

#[derive(Default)]
struct Measurement {
    next: u32,
    received: u32,
    lost: u32,
    wrong: u32,
    transactions: u32,
    idle_count: u32,
}

impl Measurement {
    fn count(&mut self, frame: &RxFrame) {
        if let Id::Extended(number) = frame.id {
            self.lost += number.wrapping_sub(self.next);
            self.next = number + 1;
            self.received += 1;
            self.wrong += u32::from(frame.data() != [number as u8; 64]);
        }
    }
}

/// As [`measure`], with sending and receiving independent of each other.
async fn measure_queues(device: Device, interrupt: &mut Input<'static>) -> (Device, Measurement) {
    let mut queues = Queues::<NoopRawMutex, { TX_BUFFERS as usize }, RX_QUEUE>::new();
    let now_ms = || Instant::now().as_millis();
    let (mut runner, sender, mut receiver) = split(device, &mut queues, interrupt, Delay, now_ms);
    runner.controller().set_bus_wanted(true).await;
    let mut on_event = |event: Event<'_>| {
        if let Event::Interrupts(flags) = event
            && flags.intersects(CanInterrupts::BUS_OFF)
        {
            error!("bus off");
        }
    };
    // Configures the device and goes on the bus
    let on_bus = async {
        while !sender.is_on_bus() {
            Timer::after_millis(10).await;
        }
    };
    runner.run_until(on_bus, &mut on_event).await;

    let mut result = Measurement::default();
    TRANSACTIONS.store(0, Ordering::Relaxed);
    IDLE_COUNT.store(0, Ordering::Relaxed);
    let send = async {
        let mut number = 0;
        loop {
            if sender.send(numbered_frame(number)).await.is_err() {
                error!("off the bus");
                Timer::after_millis(100).await;
            }
            number += 1;
        }
    };
    let receive = async {
        loop {
            result.count(&receiver.receive().await);
        }
    };
    let run = runner.run_until(Timer::after(MEASURING_TIME), &mut on_event);
    select3(run, send, receive).await;
    result.idle_count = IDLE_COUNT.load(Ordering::Relaxed);
    result.transactions = TRANSACTIONS.load(Ordering::Relaxed);
    (runner.into_device(), result)
}

/// Send numbered frames as fast as possible and check what comes back.
async fn measure(
    device: &mut Device,
    interrupt: &mut Input<'static>,
) -> Result<Measurement, Error<SpiError>> {
    device.configure().await?;
    device.set_mode(Mode::Normal).await?;

    let mut result = Measurement::default();
    let mut frames = core::array::from_fn::<_, { TX_BUFFERS as usize }, _>(|_| numbered_frame(0));
    let mut next_sent = 0;
    TRANSACTIONS.store(0, Ordering::Relaxed);
    IDLE_COUNT.store(0, Ordering::Relaxed);
    let end = Instant::now() + MEASURING_TIME;
    while Instant::now() < end {
        // Only prepare as many as there is room for
        let free = u32::from(TX_BUFFERS).saturating_sub(next_sent - result.next);
        let frames = &mut frames[..free as usize];
        for (frame, number) in frames.iter_mut().zip(next_sent..) {
            *frame = numbered_frame(number);
        }
        next_sent += device.queue_all(frames).await? as u32;

        // Timing out would mean that a frame did not come back
        let _ = with_timeout(Duration::from_millis(20), interrupt.wait_for_low()).await;
        if device
            .take_interrupts()
            .await?
            .intersects(CanInterrupts::BUS_OFF)
        {
            error!("bus off");
        }
        device
            .receive_all(RxSource::Fifo0, &mut |frame| result.count(frame))
            .await?;
    }
    result.idle_count = IDLE_COUNT.load(Ordering::Relaxed);
    result.transactions = TRANSACTIONS.load(Ordering::Relaxed);
    Ok(result)
}

fn numbered_frame(number: u32) -> TxFrame {
    TxFrame::fd(Id::Extended(number), &[number as u8; 64], true)
        .expect("the ID and the length are valid")
}

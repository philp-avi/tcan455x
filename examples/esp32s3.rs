//! Sends every received frame back with the next higher ID, on an ESP32-S3 with esp-hal and Embassy. Receiving and
//! sending are in a task of their own, and the driver runs in another.
//!
//! Change the pins to those of your board. The dependencies are `embassy-executor`, `embassy-sync`, `embassy-time`,
//! `embedded-hal-bus` with `async`, `esp-backtrace`, `esp-bootloader-esp-idf`, `esp-hal` with `unstable`, `esp-rtos` with
//! `embassy`, `log`, `static_cell` and `tcan455x` with `log`. Add a logger, such as `esp-println`, to see what happens.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Delay, Instant};
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    spi::{
        Mode,
        master::{Config as SpiConfig, Spi},
    },
    time::Rate,
    timer::timg::TimerGroup,
};
use log::{info, warn};
use static_cell::StaticCell;
use tcan455x::{
    Config, Event, Id, Queues, Receiver, Sender, Tcan455x, TxFrame,
    config::{DataSize, RxFifo, Timeout, TimeoutSource, TxBuffers, TxOrder},
    split,
};

esp_bootloader_esp_idf::esp_app_desc!();

/// 500 kbps and 2 Mbps with a 40 MHz crystal, and an interrupt for every 7 frames or after 8000 bit times.
const CONFIG: Config = Config {
    rx_fifo0: RxFifo {
        watermark: 7,
        ..RxFifo::new(14, DataSize::Bytes64)
    },
    timeout: Some(Timeout {
        source: TimeoutSource::RxFifo0,
        period: 8000,
    }),
    tx_buffers: TxBuffers {
        dedicated: 0,
        shared: 14,
        order: TxOrder::Fifo,
        data_size: DataSize::Bytes64,
    },
    ..Config::DEFAULT
}
.validated();

const TX_QUEUE: usize = 16;
const RX_QUEUE: usize = 32;

#[embassy_executor::task]
async fn echo(
    sender: Sender<'static, NoopRawMutex, TX_QUEUE>,
    mut receiver: Receiver<'static, NoopRawMutex, RX_QUEUE>,
) {
    sender.wait_until_on_bus().await;
    loop {
        let frame = receiver.receive().await;
        let id = match frame.id {
            Id::Standard(id) => Id::Standard((id + 1) & 0x7FF),
            Id::Extended(id) => Id::Extended((id + 1) & 0x1FFF_FFFF),
        };
        let answer = if frame.fd {
            TxFrame::fd(id, frame.data(), frame.bit_rate_switched)
        } else {
            TxFrame::classic(id, frame.data())
        };
        if let Some(answer) = answer
            && sender.send(answer).await.is_err()
        {
            warn!("not on the bus");
        }
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let timers = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timers.timer0);

    // The device allows at most 18 MHz
    let spi_config = SpiConfig::default()
        .with_frequency(Rate::from_mhz(16))
        .with_mode(Mode::_0)
        .with_min_async_transfer_size(16);
    let bus = Spi::new(peripherals.SPI2, spi_config)
        .expect("the SPI configuration is valid")
        .with_sck(peripherals.GPIO6)
        .with_mosi(peripherals.GPIO5)
        .with_miso(peripherals.GPIO4)
        .with_dma(peripherals.DMA_CH0)
        .into_async();
    let output = OutputConfig::default();
    let chip_select = Output::new(peripherals.GPIO3, Level::High, output);
    let Ok(spi) = ExclusiveDevice::new_no_delay(bus, chip_select);
    let reset = Output::new(peripherals.GPIO9, Level::Low, output);
    let pull_up = InputConfig::default().with_pull(Pull::Up);
    let interrupt = Input::new(peripherals.GPIO2, pull_up);

    static QUEUES: StaticCell<Queues<NoopRawMutex, TX_QUEUE, RX_QUEUE>> = StaticCell::new();
    let queues = QUEUES.init(Queues::new());
    let device = Tcan455x::new(spi, reset, Delay, CONFIG).with_buffer::<1012>();
    let now_ms = || Instant::now().as_millis();
    let (mut runner, sender, receiver) = split(device, queues, interrupt, Delay, now_ms);
    spawner.spawn(echo(sender, receiver).expect("there is only one"));

    runner.controller().set_bus_wanted(true).await;
    runner
        .run(&mut |event| {
            if let Event::Woken(source) = event {
                info!("woken by {source:?}");
            }
        })
        .await;
}

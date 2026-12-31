//! Tests the TCAN455x driver on the board, with the real device. It needs 12 V. Run it with
//! `cargo run --release --bin can_test`. It ends with a line that starts with `test result`.
//!
//! By default nothing is sent on the CAN bus: the device receives its own frames through its internal loopback, or only
//! listens. To include the tests that do send, disconnect everything from the bus and set the environment variable
//! `CAN_TEST_BUS=1` when building. These disturb every other node: one holds the bus dominant.
//!
//! `CAN_TEST_LONG=1` adds the tests of the fail-safe, which take about 10 minutes.

#![no_std]
#![no_main]

extern crate alloc;

use alloc::{boxed::Box, vec::Vec};
use core::cell::Cell;

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select, select3};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use embedded_hal::spi::{ErrorType, Operation as SpiOperation};
use embedded_hal_async::spi::SpiDevice;
use esp_backtrace as _;
use esp_hal::gpio::{Input, Level, Output};
use log::{LevelFilter, error, info};
use tcan455x::{
    Action, CanInterrupts, Config, Controller, DeviceInterrupts, Error, Event, ExtendedFilter, Id,
    Mode, OffBus, Queues, RxFrame, RxSource, SendError, SpiErrors, StandardFilter, Tcan455x,
    TrySendError, TxFrame, WakeSource, blocking,
    config::{
        BitTiming, Clock, DataSize, DelayCompensation, Fd, Gpio1, Gpo2, Operation, Pins, RxBuffers,
        RxFifo, Timeout, TimeoutSource, Timestamps, TransmitOutput, TxBuffers, TxEvents, TxOrder,
        Unmatched, WakePin, Watchdog, WatchdogAction, WatchdogTimeout,
    },
    filter::DebugMessage,
    split,
    status::{Activity, BusError, HighPriorityStorage, PinTest, TxStatus},
};
use tcan455x_esp32s3::{
    board::{Board, SpiBus, SpiError},
    check, check_eq,
    testing::{
        Device, Events, Failed, Summary, TestController, TestResult, controller_on_bus, device,
        now_ms, on_bus, service_until,
    },
};

esp_bootloader_esp_idf::esp_app_desc!();

/// Whether to run the tests that send on the bus.
const WITH_BUS: bool = option_env!("CAN_TEST_BUS").is_some();

/// Whether to run the tests that take minutes.
const WITH_LONG: bool = option_env!("CAN_TEST_LONG").is_some();

const TEST_TIMEOUT: Duration = Duration::from_secs(10);
const LONG_TEST_TIMEOUT: Duration = Duration::from_secs(8 * 60);

/// Registers that the driver does not have a function for.
const SCRATCH_PAD: u16 = 0x0808;
const TX_REQUESTS: u16 = 0x10CC;
const MODES: u16 = 0x0800;
const MODE_BITS: u32 = 0b11 << 6;
const DEVICE_FLAGS: u16 = 0x0820;
const MESSAGE_RAM: u16 = 0x8000;

/// 1 Mbps and 2 Mbps in internal loopback, with two dedicated and eight shared TX buffers and eight events.
const BASE: Config = Config {
    retransmit: false,
    operation: Operation::InternalLoopback,
    timing: BitTiming::nominal(Clock::Mhz40, 1_000_000, 800).unwrap(),
    fd: Some(Fd {
        delay_compensation: None, // There is no transceiver delay in loopback
        ..Fd::new(BitTiming::data(Clock::Mhz40, 2_000_000, 800).unwrap())
    }),
    rx_fifo0: RxFifo::new(12, DataSize::Bytes64),
    tx_buffers: TxBuffers {
        dedicated: 2,
        shared: 8,
        order: TxOrder::Fifo,
        data_size: DataSize::Bytes64,
    },
    tx_events: TxEvents {
        elements: 8,
        watermark: 0,
    },
    pins: Pins {
        nwkrq_open_drain: true, // The ESP32-S3 pulls it up to VIO
        ..Config::DEFAULT.pins
    },
    ..Config::DEFAULT
}
.validated();

/// A frame with 64 data bytes takes about 5 ms, so there is time to do something while it is pending.
const SLOW: Config = Config {
    timing: BitTiming::nominal(Clock::Mhz40, 125_000, 800).unwrap(),
    ..BASE
}
.validated();

const FAIL_SAFE: Config = Config {
    fail_safe: true,
    ..BASE
}
.validated();

fn standard(id: u16, data: &[u8]) -> TxFrame {
    TxFrame::classic(Id::Standard(id), data).unwrap()
}

/// 64 bytes that depend on the number, which is also the ID.
fn long(number: u32) -> TxFrame {
    TxFrame::fd(Id::Extended(number), &[number as u8; 64], false).unwrap()
}

/// An empty frame with an event. Its ID is the number, and the marker the lowest byte of that.
fn short(number: u32) -> TxFrame {
    let frame = TxFrame::classic(Id::Extended(number), &[]).unwrap();
    frame.with_event(number as u8)
}

/// Wait until this many frames have been received, and make sure that there are not more.
async fn receive(
    device: &mut Device<'_>,
    source: RxSource,
    count: usize,
) -> TestResult<Vec<RxFrame>> {
    let mut frames = Vec::new();
    let end = Instant::now() + Duration::from_millis(500);
    while frames.len() < count && Instant::now() < end {
        device
            .receive_all(source, &mut |frame| frames.push(frame.clone()))
            .await?;
    }
    Timer::after_micros(300).await;
    device
        .receive_all(source, &mut |frame| frames.push(frame.clone()))
        .await?;
    check_eq!(frames.len(), count, source);
    Ok(frames)
}

/// Send a frame and check that it comes back unchanged.
async fn round_trip(device: &mut Device<'_>, frame: &TxFrame) -> TestResult<RxFrame> {
    device.queue(frame).await?;
    let received = receive(device, RxSource::Fifo0, 1).await?.remove(0);
    check_eq!(TxFrame::from(&received), *frame);
    Ok(received)
}

async fn wait_until_sent(device: &mut Device<'_>) -> TestResult {
    let end = Instant::now() + Duration::from_millis(500);
    while device.read_register(TX_REQUESTS).await? != 0 {
        check!(Instant::now() < end);
    }
    Ok(())
}

/// Read a word without the driver. Returns the first byte that the device sends, its global status, as well.
async fn read_raw(spi: &mut SpiBus, address: u16) -> TestResult<(u8, u32)> {
    let [high, low] = address.to_be_bytes();
    let mut bytes = [0x41, high, low, 1, 0, 0, 0, 0];
    check!(spi.transfer_in_place(&mut bytes).await.is_ok());
    let [status, _, _, _, value @ ..] = bytes;
    Ok((status, u32::from_be_bytes(value)))
}

fn ids(frames: &[RxFrame]) -> Vec<Id> {
    frames.iter().map(|frame| frame.id).collect()
}

// The device itself

async fn identity(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    check_eq!(device.device_id().await?, *b"TCAN4550");
    check!(device.is_responding().await?);
    let revision = device.revision().await?;
    info!("  {revision:X?}");
    check!(revision.major > 0 && revision.core != 0);
    Ok(())
}

async fn configuration_and_software_reset(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    check!(device.is_configured().await?);
    check_eq!(device.mode().await?, Mode::Standby);
    device.software_reset().await?;
    check!(!device.is_configured().await?);
    device.configure().await?;
    check!(device.is_configured().await?);
    device.set_config(SLOW);
    check!(!device.is_configured().await?);
    device.configure().await?;
    check!(device.is_configured().await?);
    Ok(())
}

async fn modes(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    for mode in [Mode::Normal, Mode::Standby, Mode::Normal, Mode::Normal] {
        device.set_mode(mode).await?;
        check_eq!(device.mode().await?, mode);
        check!(device.is_configured().await?);
    }
    Ok(())
}

async fn registers_and_scratch_pad(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    for value in [0x1234, 0xFFFF, 0, 0xA55A] {
        device.set_scratch_pad(value).await?;
        check_eq!(device.scratch_pad().await?, value);
        check_eq!(device.read_register(SCRATCH_PAD).await?, u32::from(value));
        device
            .write_register(SCRATCH_PAD, u32::from(!value))
            .await?;
        check_eq!(device.scratch_pad().await?, !value);
    }
    Ok(())
}

async fn spi_errors_are_reported(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    device.take_device_interrupts().await?;
    // An opcode that does not exist
    let sent = board.spi.write(&[0x99, 0, 0, 1, 0, 0, 0, 0]).await;
    check!(sent.is_ok());
    let mut device = self::device(&mut board.spi, &mut board.reset, BASE);
    check!(board.interrupt.is_low());
    let (flags, errors) = device.take_device_interrupts().await?;
    check!(flags.intersects(DeviceInterrupts::SPI_ERROR));
    check!(errors.intersects(SpiErrors::INVALID_COMMAND));
    let (flags, _) = device.take_device_interrupts().await?;
    check!(!flags.intersects(DeviceInterrupts::SPI_ERROR));
    check!(board.interrupt.is_high());
    Ok(())
}

// Frames

async fn classic_frames(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    let data = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF];
    for id in [
        Id::Standard(0),
        Id::Standard(0x7FF),
        Id::Extended(0),
        Id::Extended(0x1FFF_FFFF),
        Id::Extended(0x1555_5555),
    ] {
        for length in 0..=8 {
            let frame = TxFrame::classic(id, &data[..length]).unwrap();
            let received = round_trip(&mut device, &frame).await?;
            check_eq!((received.length, received.fd), (length, false));
            check_eq!(received.filter, None);
        }
    }
    Ok(())
}

async fn fd_frames(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    let data: [u8; 64] = core::array::from_fn(|i| i as u8 * 3 + 1);
    // Every length, also those that are filled up with zeros
    for length in 0..=64 {
        for bit_rate_switch in [false, true] {
            let id = Id::Extended(length as u32);
            let frame = TxFrame::fd(id, &data[..length], bit_rate_switch).unwrap();
            let received = round_trip(&mut device, &frame).await?;
            check!(received.fd && !received.is_truncated());
            check_eq!(received.bit_rate_switched, bit_rate_switch);
            check_eq!(received.data()[..length], data[..length]);
            check!(received.data()[length..].iter().all(|byte| *byte == 0));
        }
    }
    Ok(())
}

async fn remote_frames(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    for length in 0..=8 {
        let frame = TxFrame::remote(Id::Standard(0x123), length).unwrap();
        let received = round_trip(&mut device, &frame).await?;
        check!(received.remote && received.data().is_empty());
        check_eq!(received.length, length);
    }
    Ok(())
}

async fn error_passive_indicator(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    let received = round_trip(&mut device, &long(1).with_error_passive_indicator()).await?;
    check!(received.error_passive);
    let received = round_trip(&mut device, &long(1)).await?;
    check!(!received.error_passive);
    Ok(())
}

async fn bit_rates(board: &mut Board) -> TestResult {
    for nominal in [125_000, 250_000, 500_000, 1_000_000] {
        for data in [1_000_000, 2_000_000, 4_000_000, 5_000_000, 8_000_000] {
            let timing = BitTiming::data(Clock::Mhz40, data, 750).unwrap();
            let config = Config {
                timing: BitTiming::nominal(Clock::Mhz40, nominal, 800).unwrap(),
                fd: Some(Fd {
                    timing,
                    ..BASE.fd.unwrap()
                }),
                ..BASE
            };
            let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
            for i in 0..4 {
                let frame = TxFrame::fd(Id::Extended(i), &[0x55 ^ i as u8; 64], true).unwrap();
                round_trip(&mut device, &frame).await?;
            }
            check_eq!(device.error_counters().await?.logged, 0, (nominal, data));
        }
    }
    Ok(())
}

async fn truncated_frames(board: &mut Board) -> TestResult {
    let config = Config {
        rx_fifo0: RxFifo::new(4, DataSize::Bytes12),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.queue(&long(7)).await?;
    let frame = receive(&mut device, RxSource::Fifo0, 1).await?.remove(0);
    check!(frame.is_truncated());
    check_eq!((frame.length, frame.data()), (64, &[7; 12][..]));
    Ok(())
}

async fn impossible_requests_are_refused(board: &mut Board) -> TestResult {
    let config = Config {
        fd: None,
        tx_events: TxEvents {
            elements: 0,
            watermark: 0,
        },
        tx_buffers: TxBuffers {
            data_size: DataSize::Bytes8,
            ..BASE.tx_buffers
        },
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let fd = TxFrame::fd(Id::Standard(1), &[1], false).unwrap();
    check_eq!(device.queue(&fd).await, Err(Error::InvalidFrame));
    let with_event = standard(1, &[]).with_event(1);
    check_eq!(device.queue(&with_event).await, Err(Error::InvalidFrame));
    let frame = standard(1, &[]);
    // Shared TX buffers in a FIFO cannot be chosen
    check_eq!(device.transmit(2, &frame).await, Err(Error::InvalidBuffer));
    check_eq!(device.tx_status(10).await, Err(Error::InvalidBuffer));
    check_eq!(device.cancel(10).await, Err(Error::InvalidBuffer));
    check_eq!(
        device.receive(RxSource::Fifo1).await,
        Err(Error::InvalidBuffer)
    );
    check_eq!(
        device.receive(RxSource::Buffer(0)).await,
        Err(Error::InvalidBuffer)
    );
    check!(receive(&mut device, RxSource::Fifo0, 0).await?.is_empty());
    Ok(())
}

// Sending

async fn dedicated_tx_buffers(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, SLOW).await?;
    check_eq!(device.tx_status(1).await?, TxStatus::Unused);
    device.transmit(1, &long(1)).await?;
    check_eq!(device.tx_status(1).await?, TxStatus::Pending);
    check_eq!(device.transmit(1, &long(2)).await, Err(Error::TxPending));
    device.transmit(0, &long(3)).await?;
    let frames = receive(&mut device, RxSource::Fifo0, 2).await?;
    check_eq!(ids(&frames), [Id::Extended(1), Id::Extended(3)]);
    check_eq!(device.tx_status(0).await?, TxStatus::Sent);
    check_eq!(device.tx_status(1).await?, TxStatus::Sent);
    Ok(())
}

async fn tx_fifo_fills_up_and_keeps_the_order(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, SLOW).await?;
    // The IDs go down, so this is not the order of priority
    let frames: Vec<_> = (0..10).map(|i| long(100 - i)).collect();
    check_eq!(device.queue_all(&frames).await?, 8);
    check_eq!(device.queue(&long(1)).await, Err(Error::TxFull));
    check_eq!(device.queue_all(&frames).await?, 0);
    let received = receive(&mut device, RxSource::Fifo0, 8).await?;
    let received: Vec<_> = received.iter().map(TxFrame::from).collect();
    check_eq!(received[..], frames[..8]);
    // The FIFO wraps around
    check_eq!(device.queue_all(&frames[..5]).await?, 5);
    receive(&mut device, RxSource::Fifo0, 5).await?;
    Ok(())
}

async fn tx_priority_queue(board: &mut Board) -> TestResult {
    let config = Config {
        tx_buffers: TxBuffers {
            order: TxOrder::Priority,
            ..BASE.tx_buffers
        },
        ..SLOW
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let frames = [5, 3, 9, 1, 7].map(long);
    check_eq!(device.queue_all(&frames).await?, 5);
    // Shared buffers can be chosen in this order
    device.transmit(9, &long(4)).await?;
    let received = receive(&mut device, RxSource::Fifo0, 6).await?;
    check_eq!(ids(&received), [1, 3, 4, 5, 7, 9].map(Id::Extended));
    Ok(())
}

async fn cancelling(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, SLOW).await?;
    let frames = [1, 2, 3, 4].map(long);
    let first = device.queue(&frames[0]).await?;
    let second = device.queue(&frames[1]).await?;
    device.queue(&frames[2]).await?;
    device.cancel(second).await?;
    let received = receive(&mut device, RxSource::Fifo0, 2).await?;
    check_eq!(ids(&received), [1, 3].map(Id::Extended));
    check_eq!(device.tx_status(first).await?, TxStatus::Sent);
    check_eq!(device.tx_status(second).await?, TxStatus::NotSent);

    device.queue_all(&frames).await?;
    device.cancel_transmissions().await?;
    wait_until_sent(&mut device).await?;
    check!(device.cancel_transmissions().await?);
    // The first one may have been on its way
    let mut count = 0;
    device
        .receive_all(RxSource::Fifo0, &mut |_| count += 1)
        .await?;
    check!(count <= 1);
    Ok(())
}

async fn tx_events(board: &mut Board) -> TestResult {
    let config = Config {
        timestamps: Timestamps::BitTimes,
        retransmit: true, // Without it, every event has `despite_cancellation` set
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    check_eq!(device.take_tx_event().await?, None);
    device.queue(&long(5).with_event(0xAB)).await?;
    device.queue(&long(6)).await?; // Without an event
    device.queue(&standard(7, &[1, 2, 3]).with_event(0)).await?;
    let frames = receive(&mut device, RxSource::Fifo0, 3).await?;

    let event = device.take_tx_event().await?;
    check!(event.is_some());
    let event = event.unwrap();
    check_eq!((event.id, event.marker), (Id::Extended(5), 0xAB));
    check!(event.fd && !event.remote && !event.bit_rate_switched);
    check!(!event.despite_cancellation);
    check_eq!(event.length, 64);
    check_eq!(event.timestamp, frames[0].timestamp);

    let mut events = Vec::new();
    let count = device
        .take_tx_events(&mut |event| events.push(event))
        .await?;
    check_eq!((count, events.len()), (1, 1));
    check_eq!((events[0].id, events[0].marker), (Id::Standard(7), 0));
    check!(!events[0].fd);
    check_eq!(events[0].length, 3);
    Ok(())
}

async fn tx_event_fifo_limits(board: &mut Board) -> TestResult {
    let config = Config {
        tx_events: TxEvents {
            elements: 4,
            watermark: 3,
        },
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.take_interrupts().await?;
    let mut seen = Vec::new();
    for marker in 0..6 {
        let frame = standard(1, &[]).with_event(marker);
        round_trip_with_event(&mut device, &frame).await?;
        let flags = device.take_interrupts().await?;
        seen.push([
            flags.intersects(CanInterrupts::TX_EVENT_WATERMARK),
            flags.intersects(CanInterrupts::TX_EVENT_FULL),
            flags.intersects(CanInterrupts::TX_EVENT_LOST),
        ]);
    }
    check_eq!(seen[1], [false; 3]);
    check_eq!(seen[2], [true, false, false]);
    check!(seen[3][1] && !seen[3][2]);
    check!(seen[4][2] && seen[5][2]);
    let mut markers = Vec::new();
    device
        .take_tx_events(&mut |event| markers.push(event.marker))
        .await?;
    check_eq!(markers, [0, 1, 2, 3]);
    Ok(())
}

async fn round_trip_with_event(device: &mut Device<'_>, frame: &TxFrame) -> TestResult {
    device.queue(frame).await?;
    receive(device, RxSource::Fifo0, 1).await?;
    Ok(())
}

// Receiving

async fn rx_fifo_full_and_lost(board: &mut Board) -> TestResult {
    let config = Config {
        rx_fifo0: RxFifo::new(3, DataSize::Bytes64),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let status = device.rx_fifo_status(RxSource::Fifo0).await?;
    check_eq!(
        (status.fill_level, status.full, status.lost),
        (0, false, false)
    );
    device.queue_all(&[0, 1, 2].map(long)).await?;
    wait_until_sent(&mut device).await?;
    let status = device.rx_fifo_status(RxSource::Fifo0).await?;
    check_eq!(
        (status.fill_level, status.full, status.lost),
        (3, true, false)
    );
    device.queue_all(&[3, 4].map(long)).await?;
    wait_until_sent(&mut device).await?;
    check!(device.rx_fifo_status(RxSource::Fifo0).await?.lost);
    let flags = device.take_interrupts().await?;
    check!(flags.intersects(CanInterrupts::RX_FIFO0_LOST));
    check!(!device.rx_fifo_status(RxSource::Fifo0).await?.lost);
    let frames = receive(&mut device, RxSource::Fifo0, 3).await?;
    check_eq!(ids(&frames), [0, 1, 2].map(Id::Extended));
    Ok(())
}

async fn rx_fifo_overwrites(board: &mut Board) -> TestResult {
    let config = Config {
        rx_fifo0: RxFifo {
            overwrite: true,
            ..RxFifo::new(3, DataSize::Bytes64)
        },
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.queue_all(&[0, 1, 2, 3, 4].map(long)).await?;
    wait_until_sent(&mut device).await?;
    let frames = receive(&mut device, RxSource::Fifo0, 3).await?;
    check_eq!(ids(&frames), [2, 3, 4].map(Id::Extended));
    Ok(())
}

async fn receive_one_at_a_time(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    device.queue_all(&[0, 1, 2].map(long)).await?;
    wait_until_sent(&mut device).await?;
    for number in 0..3 {
        let frame = device.receive(RxSource::Fifo0).await?;
        check_eq!(frame.map(|frame| frame.id), Some(Id::Extended(number)));
        let status = device.rx_fifo_status(RxSource::Fifo0).await?;
        check_eq!(u32::from(status.fill_level), 2 - number);
    }
    check_eq!(device.receive(RxSource::Fifo0).await?, None);
    Ok(())
}

async fn watermark_and_timeout(board: &mut Board) -> TestResult {
    let config = Config {
        rx_fifo0: RxFifo {
            watermark: 4,
            ..BASE.rx_fifo0
        },
        timeout: Some(Timeout {
            source: TimeoutSource::RxFifo0,
            period: 10_000,
        }),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.take_interrupts().await?;

    device.queue_all(&[0, 1, 2].map(long)).await?;
    wait_until_sent(&mut device).await?;
    check!(board.interrupt.is_high());
    device.queue(&long(3)).await?;
    wait_until_sent(&mut device).await?;
    check!(board.interrupt.is_low());
    let flags = device.take_interrupts().await?;
    check!(flags.intersects(CanInterrupts::RX_FIFO0_WATERMARK));
    receive(&mut device, RxSource::Fifo0, 4).await?;
    device.take_interrupts().await?;

    // Fewer frames are reported after 10 ms
    let start = Instant::now();
    device.queue(&standard(1, &[])).await?;
    let interrupt = with_timeout(Duration::from_millis(50), board.interrupt.wait_for_low());
    check!(interrupt.await.is_ok());
    let ms = start.elapsed().as_millis();
    check!((9..=12).contains(&ms));
    let flags = device.take_interrupts().await?;
    check!(flags.intersects(CanInterrupts::TIMEOUT));
    receive(&mut device, RxSource::Fifo0, 1).await?;
    Ok(())
}

/// The other FIFOs whose frames or events the timeout can report.
async fn timeouts_of_the_other_fifos(board: &mut Board) -> TestResult {
    for source in [TimeoutSource::RxFifo1, TimeoutSource::TxEvents] {
        let is_fifo1 = source == TimeoutSource::RxFifo1;
        let config = Config {
            rx_fifo0: RxFifo {
                watermark: 4, // So that a single frame does not raise an interrupt
                ..BASE.rx_fifo0
            },
            rx_fifo1: RxFifo {
                watermark: 2,
                ..RxFifo::new(4, DataSize::Bytes64)
            },
            tx_events: TxEvents {
                elements: 4,
                watermark: 3,
            },
            unmatched_extended: if is_fifo1 {
                Unmatched::StoreInFifo1
            } else {
                Unmatched::StoreInFifo0
            },
            timeout: Some(Timeout {
                source,
                period: 10_000,
            }),
            ..BASE
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        device.take_interrupts().await?;
        device.take_device_interrupts().await?;
        let start = Instant::now();
        device.queue(&short(5)).await?;
        let interrupt = with_timeout(Duration::from_millis(50), board.interrupt.wait_for_low());
        check!(interrupt.await.is_ok());
        let ms = start.elapsed().as_millis();
        check!((9..=12).contains(&ms));
        let flags = device.take_interrupts().await?;
        check!(flags.intersects(CanInterrupts::TIMEOUT));
        if is_fifo1 {
            receive(&mut device, RxSource::Fifo1, 1).await?;
        }
        let event = device.take_tx_event().await?;
        check_eq!(event.map(|event| event.marker), Some(5));
    }
    Ok(())
}

async fn bulk_transfers(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    let mut sent = 0;
    let mut numbers = Vec::new();
    while numbers.len() < 1000 {
        let frames: Vec<_> = (sent..sent + 8).map(long).collect();
        // Not more than fit in the FIFO
        let room = 12 - (sent as usize - numbers.len());
        sent += device.queue_all(&frames[..room.min(8)]).await? as u32;
        let mut is_right = true;
        device
            .receive_all(RxSource::Fifo0, &mut |frame| {
                let number = numbers.len() as u32;
                is_right &= TxFrame::from(frame) == long(number);
                numbers.push(number);
            })
            .await?;
        check!(is_right);
    }
    Ok(())
}

async fn smallest_transfer_buffer(board: &mut Board) -> TestResult {
    let device = Tcan455x::new(&mut board.spi, &mut board.reset, Delay, BASE);
    let mut device = device.with_buffer::<76>();
    device.configure().await?;
    device.set_mode(Mode::Normal).await?;
    let frames = [0, 1, 2, 3, 4].map(long);
    check_eq!(device.queue_all(&frames).await?, 5);
    Timer::after_millis(5).await;
    let mut received = Vec::new();
    let count = device
        .receive_all(RxSource::Fifo0, &mut |frame| {
            received.push(TxFrame::from(frame))
        })
        .await?;
    check_eq!(count, 5);
    check_eq!(received[..], frames[..]);
    Ok(())
}

// Filters

const STANDARD_FILTERS: &[StandardFilter] = &[
    StandardFilter::exact(0x100, Action::StoreInFifo0),
    StandardFilter::either(0x200, 0x300, Action::StoreInFifo1),
    StandardFilter::range(0x400, 0x40F, Action::StoreInFifo0),
    StandardFilter::mask(0x500, 0x7F0, Action::StoreInFifo1),
    StandardFilter::exact(0x408, Action::StoreInFifo1), // The one before takes it first
    StandardFilter::exact(0x600, Action::Reject),
    StandardFilter::exact(0x601, Action::Disabled),
    StandardFilter::range(0x600, 0x60F, Action::StoreInFifo0),
];

const EXTENDED_FILTERS: &[ExtendedFilter] = &[
    ExtendedFilter::exact(0x100, Action::StoreInFifo0),
    ExtendedFilter::either(0x200, 0x300, Action::StoreInFifo1),
    ExtendedFilter::range(0x400, 0x40F, Action::StoreInFifo0),
    ExtendedFilter::mask(0x500, 0xFFFF_FFF0 & 0x1FFF_FFFF, Action::StoreInFifo1),
    ExtendedFilter::range_unmasked(0x1000_0800, 0x1000_08FF, Action::StoreInFifo0),
];

/// Where a frame is stored, and the filter that matched.
type Match = (RxSource, Option<u8>);

/// Send frames with these IDs, and check in which FIFO they end up and which filter matched.
async fn check_filters(device: &mut Device<'_>, cases: &[(Id, Option<Match>)]) -> TestResult {
    for (id, expected) in cases {
        device.queue(&TxFrame::classic(*id, &[]).unwrap()).await?;
        wait_until_sent(device).await?;
        Timer::after_micros(50).await;
        let mut found = Vec::new();
        for source in [RxSource::Fifo0, RxSource::Fifo1] {
            device
                .receive_all(source, &mut |frame| {
                    found.push((frame.source, frame.filter))
                })
                .await?;
        }
        check_eq!(found, Vec::from_iter(*expected), id);
    }
    Ok(())
}

async fn standard_filters(board: &mut Board) -> TestResult {
    let config = Config {
        standard_filters: STANDARD_FILTERS,
        unmatched_standard: Unmatched::Reject,
        rx_fifo1: RxFifo::new(2, DataSize::Bytes64),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let fifo0 = |filter| Some((RxSource::Fifo0, Some(filter)));
    let fifo1 = |filter| Some((RxSource::Fifo1, Some(filter)));
    let cases = [
        (0x100, fifo0(0)),
        (0x101, None),
        (0x200, fifo1(1)),
        (0x300, fifo1(1)),
        (0x250, None),
        (0x3FF, None),
        (0x400, fifo0(2)),
        (0x408, fifo0(2)),
        (0x40F, fifo0(2)),
        (0x410, None),
        (0x500, fifo1(3)),
        (0x50F, fifo1(3)),
        (0x510, None),
        (0x600, None),
        (0x601, fifo0(7)),
    ];
    check_filters(&mut device, &cases.map(|(id, to)| (Id::Standard(id), to))).await
}

async fn extended_filters(board: &mut Board) -> TestResult {
    let config = Config {
        extended_filters: EXTENDED_FILTERS,
        extended_id_mask: 0x00FF_FFFF,
        unmatched_extended: Unmatched::Reject,
        rx_fifo1: RxFifo::new(2, DataSize::Bytes64),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let fifo0 = |filter| Some((RxSource::Fifo0, Some(filter)));
    let fifo1 = |filter| Some((RxSource::Fifo1, Some(filter)));
    let cases = [
        (0x100, fifo0(0)),
        (0x1200_0100, fifo0(0)), // The mask hides the difference
        (0x101, None),
        (0x300, fifo1(1)),
        (0x40F, fifo0(2)),
        (0x410, None),
        (0x505, fifo1(3)),
        (0x1000_0800, fifo0(4)), // Not masked
        (0x800, None),
    ];
    check_filters(&mut device, &cases.map(|(id, to)| (Id::Extended(id), to))).await
}

async fn unmatched_and_remote_frames(board: &mut Board) -> TestResult {
    let config = Config {
        unmatched_standard: Unmatched::StoreInFifo1,
        unmatched_extended: Unmatched::StoreInFifo0,
        reject_remote_standard: true,
        rx_fifo1: RxFifo::new(2, DataSize::Bytes64),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let cases = [
        (Id::Standard(0x100), Some((RxSource::Fifo1, None))),
        (Id::Extended(0x100), Some((RxSource::Fifo0, None))),
    ];
    check_filters(&mut device, &cases).await?;
    let remote = TxFrame::remote(Id::Standard(0x100), 2).unwrap();
    device.queue(&remote).await?;
    let remote = TxFrame::remote(Id::Extended(0x100), 2).unwrap();
    device.queue(&remote).await?;
    let frames = receive(&mut device, RxSource::Fifo0, 1).await?;
    check!(frames[0].remote);
    receive(&mut device, RxSource::Fifo1, 0).await?;
    Ok(())
}

async fn rx_buffers(board: &mut Board) -> TestResult {
    const FILTERS: &[StandardFilter] = &[
        StandardFilter::to_buffer(0x10, 0),
        StandardFilter::to_buffer(0x11, 3),
        StandardFilter::to_buffer(0x12, 39),
    ];
    let config = Config {
        standard_filters: FILTERS,
        rx_fifo0: RxFifo::new(4, DataSize::Bytes8),
        rx_buffers: RxBuffers {
            count: 40,
            data_size: DataSize::Bytes8,
        },
        interrupts: CanInterrupts::RX_BUFFER_NEW,
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    check_eq!(device.new_rx_buffers().await?, 0);
    device.queue(&standard(0x12, &[1])).await?;
    device.queue(&standard(0x11, &[2])).await?;
    wait_until_sent(&mut device).await?;
    let flags = device.take_interrupts().await?;
    check!(flags.intersects(CanInterrupts::RX_BUFFER_NEW));
    check_eq!(device.new_rx_buffers().await?, 1 << 39 | 1 << 3);
    for (buffer, value) in [(3, 2), (39, 1)] {
        let source = RxSource::Buffer(buffer);
        let frame = device.receive(source).await?;
        check!(frame.is_some_and(|frame| frame.data() == [value] && frame.source == source));
        check_eq!(device.receive(source).await?, None);
    }
    check_eq!(device.new_rx_buffers().await?, 0);
    check_eq!(device.receive(RxSource::Fifo0).await?, None);
    Ok(())
}

/// The device does not overwrite the frame. The next one goes on to the other filters, as if this one did not match.
async fn rx_buffer_keeps_an_unread_frame(board: &mut Board) -> TestResult {
    const TO_BUFFER: StandardFilter = StandardFilter::to_buffer(0x10, 0);
    const ALONE: &[StandardFilter] = &[TO_BUFFER];
    const WITH_ANOTHER: &[StandardFilter] =
        &[TO_BUFFER, StandardFilter::exact(0x10, Action::StoreInFifo1)];
    let fifos = [RxSource::Fifo0, RxSource::Fifo1];
    for (standard_filters, unmatched_standard, next) in [
        (
            WITH_ANOTHER,
            Unmatched::Reject,
            Some((RxSource::Fifo1, Some(1))),
        ),
        (
            ALONE,
            Unmatched::StoreInFifo0,
            Some((RxSource::Fifo0, None)),
        ),
        (ALONE, Unmatched::Reject, None),
    ] {
        let config = Config {
            standard_filters,
            unmatched_standard,
            rx_fifo1: RxFifo::new(4, DataSize::Bytes8),
            rx_buffers: RxBuffers {
                count: 1,
                data_size: DataSize::Bytes8,
            },
            ..BASE
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        // Reading the buffer makes room for the next frame
        for round in 0..3 {
            for number in 1..=3 {
                device.queue(&standard(0x10, &[round, number])).await?;
            }
            wait_until_sent(&mut device).await?;
            Timer::after_micros(50).await;
            check_eq!(device.new_rx_buffers().await?, 1);
            let frame = device.receive(RxSource::Buffer(0)).await?;
            check!(frame.is_some_and(|frame| frame.data() == [round, 1]));
            check_eq!(device.receive(RxSource::Buffer(0)).await?, None);
            for source in fifos {
                let filter = next.and_then(|(to, filter)| (to == source).then_some(filter));
                let count = if filter.is_some() { 2 } else { 0 };
                let frames = receive(&mut device, source, count).await?;
                for (frame, number) in frames.iter().zip([2, 3]) {
                    check_eq!(frame.data(), [round, number]);
                    check_eq!(Some(frame.filter), filter);
                }
            }
        }
    }
    Ok(())
}

async fn debug_messages(board: &mut Board) -> TestResult {
    const FILTERS: &[StandardFilter] = &[
        StandardFilter::to_debug_buffer(0x20, DebugMessage::A, 0),
        StandardFilter::to_debug_buffer(0x21, DebugMessage::B, 1),
        StandardFilter::to_debug_buffer(0x22, DebugMessage::C, 2),
    ];
    let config = Config {
        standard_filters: FILTERS,
        rx_buffers: RxBuffers {
            count: 3,
            data_size: DataSize::Bytes8,
        },
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    check_eq!(device.debug_messages().await?, 0);
    for (id, count) in [(0x20, 1), (0x21, 2), (0x22, 3)] {
        device.queue(&standard(id, &[])).await?;
        wait_until_sent(&mut device).await?;
        Timer::after_micros(50).await;
        check_eq!(device.debug_messages().await?, count, id);
    }
    Ok(())
}

async fn high_priority(board: &mut Board) -> TestResult {
    const STANDARD: &[StandardFilter] = &[
        StandardFilter::exact(0x30, Action::HighPriorityInFifo0),
        StandardFilter::exact(0x31, Action::HighPriorityInFifo1),
        StandardFilter::exact(0x32, Action::HighPriority),
    ];
    const EXTENDED: &[ExtendedFilter] = &[ExtendedFilter::exact(0x30, Action::HighPriorityInFifo0)];
    let config = Config {
        standard_filters: STANDARD,
        extended_filters: EXTENDED,
        rx_fifo1: RxFifo::new(2, DataSize::Bytes64),
        interrupts: CanInterrupts::HIGH_PRIORITY,
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    use HighPriorityStorage as S;
    for (id, extended, filter, storage) in [
        (Id::Standard(0x30), false, 0, S::Fifo0(0)),
        (Id::Standard(0x31), false, 1, S::Fifo1(0)),
        (Id::Standard(0x32), false, 2, S::NotInFifo),
        (Id::Extended(0x30), true, 0, S::Fifo0(1)),
    ] {
        device.take_interrupts().await?;
        device.queue(&TxFrame::classic(id, &[]).unwrap()).await?;
        wait_until_sent(&mut device).await?;
        Timer::after_micros(50).await;
        let flags = device.take_interrupts().await?;
        check!(flags.intersects(CanInterrupts::HIGH_PRIORITY));
        let status = device.high_priority_status().await?;
        let found = (status.extended_filter, status.filter, status.storage);
        check_eq!(found, (extended, filter, storage), id);
    }
    Ok(())
}

// Counters and the watchdog

/// How far the timestamp counter gets in 20 ms.
async fn timestamp_rate(device: &mut Device<'_>) -> TestResult<u32> {
    device.reset_timestamp().await?;
    let start = Instant::now();
    let first = device.timestamp().await?;
    Timer::after_millis(20).await;
    let last = device.timestamp().await?;
    let us = start.elapsed().as_micros() as u32;
    Ok(u32::from(last.wrapping_sub(first)) * 20_000 / us)
}

async fn timestamps(board: &mut Board) -> TestResult {
    let mut results = Vec::new();
    for (timestamps, counter_bit_times) in [
        (Timestamps::Off, 1),
        (Timestamps::BitTimes, 1),
        (Timestamps::BitTimes, 16),
        (Timestamps::Clock { prescaler: 100 }, 1),
    ] {
        let config = Config {
            timestamps,
            counter_bit_times,
            ..BASE
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        results.push(timestamp_rate(&mut device).await?);

        device.queue_all(&[long(1), long(2)]).await?;
        let frames = receive(&mut device, RxSource::Fifo0, 2).await?;
        let difference = frames[1].timestamp.wrapping_sub(frames[0].timestamp);
        check_eq!(difference > 0, timestamps != Timestamps::Off);
    }
    info!("  counts in 20 ms: {results:?}");
    check_eq!(results[0], 0);
    check!(results[1].abs_diff(20_000) < 300);
    check!(results[2].abs_diff(1_250) < 30);
    check!(results[3].abs_diff(1_000) < 30);
    Ok(())
}

async fn continuous_timeout(board: &mut Board) -> TestResult {
    let config = Config {
        timeout: Some(Timeout {
            source: TimeoutSource::Continuous,
            period: 20_000,
        }),
        interrupts: CanInterrupts::TIMEOUT,
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.restart_timeout().await?;
    device.take_interrupts().await?;
    for _ in 0..3 {
        Timer::after_millis(12).await;
        let left = device.timeout_counter().await?;
        check!((6_000..=8_200).contains(&left));
        device.restart_timeout().await?;
        check!(device.timeout_counter().await? > 19_000);
    }
    check!(
        !device
            .take_interrupts()
            .await?
            .intersects(CanInterrupts::TIMEOUT)
    );
    Timer::after_millis(25).await;
    let flags = device.take_interrupts().await?;
    check!(flags.intersects(CanInterrupts::TIMEOUT));
    Ok(())
}

fn with_watchdog(action: WatchdogAction, gpio1: Gpio1, gpo2: Gpo2) -> Config {
    Config {
        watchdog: Some(Watchdog {
            timeout: WatchdogTimeout::Ms60,
            action,
        }),
        pins: Pins {
            gpio1,
            gpo2,
            ..BASE.pins
        },
        ..BASE
    }
}

async fn watchdog_timed_out(device: &mut Device<'_>) -> TestResult<bool> {
    let (flags, _) = device.take_device_interrupts().await?;
    Ok(flags.intersects(DeviceInterrupts::WATCHDOG_TIMEOUT))
}

async fn watchdog(board: &mut Board) -> TestResult {
    let config = with_watchdog(WatchdogAction::InterruptOnly, Gpio1::CanLine1, Gpo2::Unused);
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    Timer::after_millis(100).await;
    check!(!watchdog_timed_out(&mut device).await?); // Not started
    for _ in 0..5 {
        device.feed_watchdog().await?;
        Timer::after_millis(30).await;
        check!(!watchdog_timed_out(&mut device).await?);
    }
    Timer::after_millis(60).await;
    check!(watchdog_timed_out(&mut device).await?);
    Ok(())
}

async fn watchdog_output_on_gpo2(board: &mut Board) -> TestResult {
    let config = with_watchdog(
        WatchdogAction::PulseGpo2,
        Gpio1::CanLine1,
        Gpo2::WatchdogOutput,
    );
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    check!(board.gpo2.is_high());
    device.feed_watchdog().await?;
    let pulse = with_timeout(Duration::from_millis(150), board.gpo2.wait_for_low()).await;
    check!(pulse.is_ok());
    let start = Instant::now();
    let end = with_timeout(Duration::from_millis(600), board.gpo2.wait_for_high()).await;
    check!(end.is_ok());
    let ms = start.elapsed().as_millis();
    info!("  pulse of {ms} ms");
    check!((200..=400).contains(&ms));
    check!(watchdog_timed_out(&mut device).await?);
    Ok(())
}

async fn watchdog_input_on_gpio1(board: &mut Board) -> TestResult {
    let config = with_watchdog(
        WatchdogAction::InterruptOnly,
        Gpio1::WatchdogInput,
        Gpo2::Unused,
    );
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    board.gpio1.set_high();
    board.gpio1.set_output_enable(true);
    for _ in 0..6 {
        board.gpio1.toggle();
        Timer::after_millis(30).await;
        check!(!watchdog_timed_out(&mut device).await?);
    }
    Timer::after_millis(60).await;
    check!(watchdog_timed_out(&mut device).await?);
    Ok(())
}

// Pins

async fn interrupt_pin(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    device.take_interrupts().await?;
    device.take_device_interrupts().await?;
    check!(board.interrupt.is_high());
    device.queue(&standard(1, &[])).await?;
    let interrupt = with_timeout(Duration::from_millis(5), board.interrupt.wait_for_low());
    check!(interrupt.await.is_ok());
    let flags = device.take_interrupts().await?;
    check!(flags.intersects(CanInterrupts::RX_FIFO0_NEW));
    Timer::after_micros(20).await;
    check!(board.interrupt.is_high());
    Ok(())
}

async fn interrupt_lines_on_the_other_pins(board: &mut Board) -> TestResult {
    let config = Config {
        line1_interrupts: CanInterrupts::RX_FIFO0_NEW,
        pins: Pins {
            gpio1: Gpio1::CanLine1,
            gpo2: Gpo2::CanLine0,
            ..BASE.pins
        },
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.take_interrupts().await?;
    check!(board.gpio1.is_high() && board.gpo2.is_high());
    device.queue(&standard(1, &[])).await?;
    receive(&mut device, RxSource::Fifo0, 1).await?;
    check!(board.gpio1.is_low() && board.gpo2.is_high());
    check!(board.interrupt.is_low());
    device.take_interrupts().await?;
    device.queue(&standard(1, &[]).with_event(1)).await?;
    receive(&mut device, RxSource::Fifo0, 1).await?;
    check!(board.gpio1.is_low() && board.gpo2.is_low());
    device.take_interrupts().await?;
    Timer::after_micros(20).await;
    check!(board.gpio1.is_high() && board.gpo2.is_high());

    let config = Config {
        pins: Pins {
            gpo2: Gpo2::Interrupt,
            ..BASE.pins
        },
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    device.take_interrupts().await?;
    device.take_device_interrupts().await?;
    Timer::after_micros(20).await;
    check!(board.gpo2.is_high());
    device.queue(&standard(1, &[])).await?;
    receive(&mut device, RxSource::Fifo0, 1).await?;
    check!(board.gpo2.is_low());
    Ok(())
}

/// The pins drive the CAN controller instead of the transceiver, so this does not reach the bus.
async fn pin_test(board: &mut Board) -> TestResult {
    let config = Config {
        operation: Operation::ListenOnly,
        ..BASE
    };
    let mut device = device(&mut board.spi, &mut board.reset, config);
    device.configure().await?;
    device.set_pin_test(Some(PinTest::Controller)).await?;
    board.gpio1.set_high();
    board.gpio1.set_output_enable(true);
    for level in [true, false, true] {
        board.gpio1.set_level(level.into());
        Timer::after_micros(20).await;
        check_eq!(device.is_bus_recessive().await?, level);
    }
    board.gpio1.set_output_enable(false);
    device.set_pin_test(None).await?;
    Ok(())
}

// Sleep

async fn sleep_until_configured(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    check!(board.nwkrq.is_low()); // As INH
    device.sleep().await?;
    check!(!device.is_responding().await?);
    Timer::after_millis(10).await;
    check!(board.nwkrq.is_high());
    let result = device.set_mode(Mode::Normal).await;
    check!(result.is_err());
    device.configure().await?;
    check!(device.is_configured().await?);
    check!(board.nwkrq.is_low());
    device.set_mode(Mode::Normal).await?;
    round_trip(&mut device, &long(1)).await?;
    Ok(())
}

/// After normal mode, the registers and SPI stay on until the bus has been silent for tSILENCE, 0.6 to 1.2 s (DS figure
/// 17). This fails if another node sends meanwhile.
async fn sleep_after_normal_mode(board: &mut Board) -> TestResult {
    for (normal_ms, answers) in [(0, true), (300, true), (1300, false)] {
        let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
        let start = Instant::now();
        Timer::after_millis(normal_ms).await;
        let modes = device.read_register(MODES).await?;
        device.write_register(MODES, modes & !MODE_BITS).await?;
        Timer::after_millis(2).await;
        check!(board.nwkrq.is_high());
        check_eq!(device.is_responding().await?, answers, normal_ms);
        if answers {
            check_eq!(device.mode().await?, Mode::Sleep);
            check!(device.is_configured().await?);
            // Only a reset or a wake-up ends this
            check_eq!(device.set_mode(Mode::Normal).await, Err(Error::ModeRefused));
            while device.is_responding().await? {
                Timer::after_millis(5).await;
            }
            let ms = start.elapsed().as_millis();
            info!("  off {ms} ms after entering normal mode");
            check!((600..=1200).contains(&ms));
        }
    }
    Ok(())
}

/// The device needs longer to start after a longer sleep.
async fn repeated_sleep(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    for _ in 0..30 {
        device.configure().await?;
        device.sleep().await?;
        Timer::after_millis(20).await;
    }
    device.configure().await?;
    Ok(())
}

async fn wake_pin(board: &mut Board) -> TestResult {
    // The ESP32 pin is inverted: high pulls WAKE low
    for (setting, level, wakes) in [
        (WakePin::BothEdges, Level::High, true),
        (WakePin::BothEdges, Level::Low, true),
        (WakePin::Falling, Level::High, true),
        (WakePin::Rising, Level::High, false),
        (WakePin::Rising, Level::Low, true),
        (WakePin::Falling, Level::Low, false),
        (WakePin::Disabled, Level::High, false),
    ] {
        board.wake.set_level(!level);
        let config = Config {
            pins: Pins {
                wake: setting,
                ..BASE.pins
            },
            ..BASE
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        device.set_scratch_pad(0x5AA5).await?;
        Timer::after_millis(5).await;
        device.sleep().await?;
        Timer::after_millis(5).await;
        check!(!device.is_responding().await?);
        board.wake.set_level(level);
        Timer::after_millis(10).await;
        check_eq!(device.is_responding().await?, wakes, (setting, level));
        if wakes {
            check!(board.interrupt.is_low());
            let (flags, _) = device.take_device_interrupts().await?;
            check!(flags.intersects(DeviceInterrupts::LOCAL_WAKE));
            check!(!device.is_configured().await?);
            check_eq!(device.mode().await?, Mode::Standby);
            check_eq!(device.scratch_pad().await?, 0x5AA5);
        }
    }
    Ok(())
}

// Status and self-tests

async fn status(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    device.protocol_status().await?; // Resets some fields
    let frame = TxFrame::fd(Id::Standard(1), &[1; 8], true).unwrap();
    round_trip(&mut device, &frame).await?;
    let status = device.protocol_status().await?;
    info!("  {status:?}");
    // After a bit rate switch, the result is that of the data phase
    check_eq!(status.last_data_error, BusError::None);
    round_trip(&mut device, &standard(1, &[])).await?;
    let status = device.protocol_status().await?;
    check_eq!(status.last_error, BusError::None);
    check_eq!(status.activity, Activity::Idle);
    check!(!status.bus_off && !status.error_passive && !status.error_warning);
    let counters = device.error_counters().await?;
    check_eq!((counters.transmit, counters.receive), (0, 0));
    check!(!counters.receive_passive);
    Ok(())
}

async fn ecc_errors(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    device.take_interrupts().await?;
    check!(!device.ecc_error_detected().await?);
    for bit in [0, 17, 31, 38] {
        device.force_ecc_error(Some(bit)).await?;
        device.queue(&long(9)).await?;
        device.force_ecc_error(None).await?;
        // The error is corrected
        let frame = receive(&mut device, RxSource::Fifo0, 1).await?.remove(0);
        check_eq!(TxFrame::from(&frame), long(9), bit);
        let flags = device.take_interrupts().await?;
        check!(flags.intersects(CanInterrupts::RAM_ERROR_CORRECTED));
        check!(!flags.intersects(CanInterrupts::RAM_ERROR_UNCORRECTED));
    }
    Ok(())
}

/// The memory has random content after a sleep, so many words have an error that cannot be corrected. The device only
/// notices that when the word is read. The global status shows it from the next transaction on.
async fn uncorrectable_memory_errors(board: &mut Board) -> TestResult {
    const ECC_ERROR: u32 = 1 << 16;
    const WORDS: u16 = 512;
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    device.sleep().await?;
    Timer::after_secs(3).await;
    board.wake.set_high();
    Timer::after_millis(10).await;

    let mut errors = 0;
    for address in (MESSAGE_RAM..).step_by(4).take(usize::from(WORDS)) {
        let mut device = self::device(&mut board.spi, &mut board.reset, BASE);
        device.take_device_interrupts().await?;
        let (status, flags) = read_raw(&mut board.spi, DEVICE_FLAGS).await?;
        check_eq!((status & 0x81, flags & ECC_ERROR), (0, 0), address);
        let (status, _) = read_raw(&mut board.spi, address).await?;
        check_eq!(status & 0x81, 0, address);
        let (status, flags) = read_raw(&mut board.spi, DEVICE_FLAGS).await?;
        let has_error = flags & ECC_ERROR != 0;
        check_eq!(status & 0x81, if has_error { 0x81 } else { 0 }, address);
        errors += u32::from(has_error);
    }
    info!("  {errors} of {WORDS} words");
    check!(errors > 0);

    // Configuring the device overwrites the whole memory
    let mut device = self::device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    device.take_device_interrupts().await?;
    for address in (MESSAGE_RAM..).step_by(4).take(usize::from(WORDS)) {
        check_eq!(device.read_register(address).await?, 0, address);
    }
    let (flags, _) = device.take_device_interrupts().await?;
    check!(!flags.intersects(DeviceInterrupts::RAM_ERROR_UNCORRECTED));
    Ok(())
}

/// How many milliseconds it takes until the device reports a silent bus. This clears the flag.
async fn until_silent(device: &mut Device<'_>, with_frames: bool) -> TestResult<Option<u64>> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(1500) {
        let (flags, _) = device.take_device_interrupts().await?;
        if flags.intersects(DeviceInterrupts::CAN_SILENT) {
            return Ok(Some(start.elapsed().as_millis()));
        }
        if with_frames {
            round_trip(device, &long(1)).await?;
        }
        Timer::after_millis(5).await;
    }
    Ok(None)
}

/// The device reports a silence once, counted from entering normal mode. This fails if another node sends meanwhile.
async fn silent_bus(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    check_eq!(until_silent(&mut device, false).await?, None);
    // Frames in internal loopback are not on the bus
    for with_frames in [false, true] {
        device.set_mode(Mode::Normal).await?;
        let ms = until_silent(&mut device, with_frames).await?;
        info!("  after {ms:?} ms");
        check!(ms.is_some_and(|ms| (600..=1200).contains(&ms)));
        check_eq!(until_silent(&mut device, with_frames).await?, None);
        device.set_mode(Mode::Standby).await?;
    }
    // Also if it has left normal mode since
    device.set_mode(Mode::Normal).await?;
    device.set_mode(Mode::Standby).await?;
    let ms = until_silent(&mut device, false).await?;
    check!(ms.is_some_and(|ms| (600..=1200).contains(&ms)));
    Ok(())
}

/// These never make the bus dominant.
async fn silent_operations(board: &mut Board) -> TestResult {
    let config = Config {
        operation: Operation::ListenOnly,
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let buffer = device.queue(&standard(1, &[])).await?;
    Timer::after_millis(5).await;
    check!(device.tx_status(buffer).await? != TxStatus::Sent);
    device.cancel_transmissions().await?;

    let config = Config {
        operation: Operation::TransmitOutput(TransmitOutput::Recessive),
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    check_eq!(device.mode().await?, Mode::Normal);
    Ok(())
}

// Cancellation

async fn interrupted_calls_lose_nothing(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, BASE).await?;
    let frames: Vec<_> = (0..8).map(|i| long(i).with_event(i as u8)).collect();
    let mut interrupted = 0;
    for us in (2..700).step_by(7) {
        device.take_interrupts().await?;
        check_eq!(device.queue_all(&frames).await?, 8);
        wait_until_sent(&mut device).await?;
        Timer::after_micros(50).await;

        let (mut numbers, mut markers) = (Vec::new(), Vec::new());
        let mut flags = CanInterrupts::NONE;
        for attempt in 0..2 {
            let calls = async {
                flags = flags | device.take_interrupts().await?;
                device
                    .receive_all(RxSource::Fifo0, &mut |frame| numbers.push(frame.id))
                    .await?;
                device
                    .take_tx_events(&mut |event| markers.push(event.marker))
                    .await?;
                TestResult::Ok(())
            };
            if attempt == 1 {
                calls.await?;
            } else {
                match select(calls, Timer::after_micros(us)).await {
                    Either::First(result) => result?,
                    Either::Second(()) => interrupted += 1,
                }
            }
        }
        check!(flags.intersects(CanInterrupts::RX_FIFO0_NEW));
        check_eq!(numbers, Vec::from_iter((0..8).map(Id::Extended)), us);
        check_eq!(markers, Vec::from_iter(0..8), us);
    }
    info!("  interrupted {interrupted} times");
    check!(interrupted >= 20);
    Ok(())
}

// Without async

async fn blocking_driver(board: &mut Board) -> TestResult {
    let delay = esp_hal::delay::Delay::new();
    let mut device = blocking::Tcan455x::new(&mut board.spi, &mut board.reset, delay, BASE)
        .with_buffer::<1012>();
    device.configure()?;
    device.set_mode(Mode::Normal)?;
    let frames = [1, 2, 3, 4].map(long);
    check_eq!(device.queue_all(&frames)?, 4);
    delay.delay_millis(4);
    let mut received = Vec::new();
    device.receive_all(RxSource::Fifo0, &mut |frame| {
        received.push(TxFrame::from(frame))
    })?;
    check_eq!(received[..], frames[..]);

    // The traits of embedded-can
    use embedded_can::{Frame, StandardId, blocking::Can as Blocking, nb::Can as NonBlocking};
    let empty = NonBlocking::receive(&mut device);
    check!(matches!(empty, Err(nb::Error::WouldBlock)));
    let id = StandardId::new(0x123).unwrap();
    let frame = <TxFrame as Frame>::new(id, &[1, 2, 3]).unwrap();
    for _ in 0..20 {
        Blocking::transmit(&mut device, &frame)?;
        check_eq!(Blocking::receive(&mut device)?, frame);
    }
    Ok(())
}

async fn blocking_controller(board: &mut Board) -> TestResult {
    let delay = esp_hal::delay::Delay::new();
    let device = blocking::Tcan455x::new(&mut board.spi, &mut board.reset, delay, BASE);
    let mut controller = blocking::Controller::start(device, now_ms());
    check!(controller.is_configured() && !controller.is_on_bus());
    controller.set_bus_wanted(true);
    let mut received = 0;
    let end = Instant::now() + Duration::from_secs(1);
    while received < 10 {
        check!(Instant::now() < end);
        if controller.is_on_bus() {
            check!(controller.queue(&standard(1, &[1])).is_ok());
        }
        controller.service(now_ms(), &mut || board.interrupt.is_low(), &mut |event| {
            received += u32::from(matches!(event, Event::Received(_)));
        });
        delay.delay_millis(1);
    }
    Ok(())
}

// The controller

async fn controller(board: &mut Board) -> TestResult {
    let device = device(&mut board.spi, &mut board.reset, BASE);
    let mut controller = Controller::start(device, now_ms()).await;
    let frame = standard(0x111, &[1]);
    check!(!controller.is_on_bus());
    check_eq!(controller.transmit(0, &frame).await, Err(SendError::OffBus));
    check_eq!(controller.queue(&frame).await, Err(SendError::OffBus));

    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let interrupt = &board.interrupt;
    let mut controller = controller_on_bus(spi, reset, interrupt, BASE).await?;
    let mut events = Events::default();
    check_eq!(
        controller.transmit(9, &frame).await,
        Err(SendError::InvalidBuffer)
    );
    check!(controller.transmit(0, &frame).await.is_ok());
    check!(
        service_until(&mut controller, interrupt, &mut events, 100, |_, events| {
            events.received == [Id::Standard(0x111)]
        })
        .await
    );
    check!(events.can.intersects(CanInterrupts::RX_FIFO0_NEW));

    let marked = standard(0x112, &[]).with_event(42);
    check!(controller.queue(&marked).await.is_ok());
    check!(
        service_until(&mut controller, interrupt, &mut events, 100, |_, events| {
            events.sent == [42] && events.received.len() == 2
        })
        .await
    );

    let frames = [1, 2, 3].map(long);
    check_eq!(controller.queue_all(&frames).await, Ok(3));
    check!(
        service_until(&mut controller, interrupt, &mut events, 100, |_, events| {
            events.received.len() == 5
        })
        .await
    );

    controller.set_bus_wanted(false).await;
    check!(!controller.is_on_bus());
    check_eq!(controller.device().mode().await?, Mode::Standby);
    Ok(())
}

async fn controller_restores_a_lost_configuration(board: &mut Board) -> TestResult {
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let interrupt = &board.interrupt;
    let mut controller = controller_on_bus(spi, reset, interrupt, BASE).await?;
    controller.device().software_reset().await?;
    let mut events = Events::default();
    let start = now_ms();
    check!(
        service_until(
            &mut controller,
            interrupt,
            &mut events,
            1500,
            |controller, _| { !controller.is_configured() }
        )
        .await
    );
    check!(
        service_until(
            &mut controller,
            interrupt,
            &mut events,
            3000,
            |controller, _| { controller.is_on_bus() }
        )
        .await
    );
    info!("  back on the bus after {} ms", now_ms() - start);
    check!(controller.queue(&long(1)).await.is_ok());
    check!(
        service_until(&mut controller, interrupt, &mut events, 100, |_, events| {
            events.received == [Id::Extended(1)]
        })
        .await
    );
    Ok(())
}

/// After a fault the device goes to sleep by itself, but keeps its configuration until the bus has been silent.
async fn controller_wakes_a_device_that_fell_asleep(board: &mut Board) -> TestResult {
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let interrupt = &board.interrupt;
    let mut controller = controller_on_bus(spi, reset, interrupt, BASE).await?;
    for (wanted, silent) in [(true, false), (true, true), (false, false)] {
        let mut events = Events::default();
        if silent {
            service_until(&mut controller, interrupt, &mut events, 1300, |_, _| false).await;
        }
        controller.set_bus_wanted(wanted).await;
        let modes = controller.device().read_register(MODES).await?;
        let sleep = modes & !MODE_BITS;
        controller.device().write_register(MODES, sleep).await?;
        Timer::after_millis(2).await;
        if silent {
            check!(!controller.device().is_responding().await?);
        } else {
            check_eq!(controller.device().mode().await?, Mode::Sleep);
        }
        // Lost registers are read twice before the device is configured again
        service_until(&mut controller, interrupt, &mut events, 600, |_, _| false).await;
        check_eq!(controller.is_on_bus(), wanted);
        let mode = if wanted { Mode::Normal } else { Mode::Standby };
        check_eq!(controller.device().mode().await?, mode);
    }
    Ok(())
}

async fn controller_goes_on_the_bus_at_once(board: &mut Board) -> TestResult {
    let device = device(&mut board.spi, &mut board.reset, BASE);
    let mut controller = Controller::start(device, now_ms()).await;
    controller.set_bus_wanted(true).await;
    let mut asserted = || board.interrupt.is_low();
    controller
        .service(now_ms(), &mut asserted, &mut |_| {})
        .await;
    check!(controller.is_on_bus());
    Ok(())
}

async fn controller_reconfigures(board: &mut Board) -> TestResult {
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let interrupt = &board.interrupt;
    let mut controller = controller_on_bus(spi, reset, interrupt, BASE).await?;
    let config = Config {
        unmatched_extended: Unmatched::Reject,
        ..SLOW
    };
    check!(controller.reconfigure(config).await);
    let mut events = Events::default();
    check!(
        service_until(
            &mut controller,
            interrupt,
            &mut events,
            1000,
            |controller, _| { controller.is_on_bus() }
        )
        .await
    );
    check!(controller.queue(&long(1)).await.is_ok());
    check!(controller.queue(&standard(2, &[])).await.is_ok());
    check!(
        service_until(&mut controller, interrupt, &mut events, 100, |_, events| {
            events.received == [Id::Standard(2)]
        })
        .await
    );
    Ok(())
}

async fn controller_sleeps_and_wakes(board: &mut Board) -> TestResult {
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let interrupt = &board.interrupt;
    board.wake.set_low();
    let mut controller = controller_on_bus(spi, reset, interrupt, BASE).await?;
    check!(controller.sleep().await);
    check!(controller.is_asleep() && !controller.is_on_bus());
    let mut events = Events::default();
    let is_awake = |controller: &TestController<'_>, _: &Events| !controller.is_asleep();
    check!(!service_until(&mut controller, interrupt, &mut events, 600, is_awake).await);
    board.wake.set_high();
    check!(
        service_until(
            &mut controller,
            interrupt,
            &mut events,
            1000,
            |_, events| { events.woken.is_some() }
        )
        .await
    );
    check_eq!(events.woken, Some(WakeSource::WakePin));
    check!(controller.is_configured() && !controller.is_on_bus());

    check!(controller.sleep().await);
    controller.wake().await;
    check!(!controller.is_asleep() && controller.is_configured());
    Ok(())
}

async fn controller_watchdog(board: &mut Board) -> TestResult {
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let interrupt = &board.interrupt;
    let config = with_watchdog(WatchdogAction::InterruptOnly, Gpio1::CanLine1, Gpo2::Unused);
    let mut controller = controller_on_bus(spi, reset, interrupt, config).await?;
    let mut events = Events::default();
    let timed_out = |_: &TestController<'_>, events: &Events| {
        events.device.intersects(DeviceInterrupts::WATCHDOG_TIMEOUT)
    };
    for _ in 0..4 {
        controller.feed_watchdog().await;
        check!(!service_until(&mut controller, interrupt, &mut events, 30, timed_out).await);
    }
    check!(service_until(&mut controller, interrupt, &mut events, 200, timed_out).await);
    Ok(())
}

// Sending and receiving in different tasks

async fn queues(board: &mut Board) -> TestResult {
    const COUNT: u32 = 2000;
    let config = Config {
        rx_fifo0: RxFifo {
            watermark: 5,
            ..BASE.rx_fifo0
        },
        timeout: Some(Timeout {
            source: TimeoutSource::RxFifo0,
            period: 8000,
        }),
        ..BASE
    };
    let mut queues = Queues::<NoopRawMutex, 8, 16>::new();
    let device = device(&mut board.spi, &mut board.reset, config);
    let (mut runner, sender, mut receiver) =
        split(device, &mut queues, &mut board.interrupt, Delay, now_ms);
    check_eq!(sender.try_send(long(0)), Err(TrySendError::OffBus));
    check_eq!(sender.send(long(0)).await, Err(OffBus));
    runner.controller().set_bus_wanted(true).await;
    let has_interrupts = Cell::new(false);
    let on_event = &mut |event: Event<'_>| {
        if matches!(event, Event::Interrupts(_)) {
            has_interrupts.set(true);
        }
    };
    runner.run_until(sender.wait_until_on_bus(), on_event).await;

    // Without the runner, only the queue takes frames
    for number in 0..8 {
        check_eq!(sender.try_send(long(number)), Ok(()));
    }
    check_eq!(sender.try_send(long(8)), Err(TrySendError::Full));

    let mut wrong = 0;
    let send = async {
        for number in 8..COUNT {
            // Pauses, so that the timeout is needed as well
            if number % 500 == 0 {
                Timer::after_millis(20).await;
            }
            if sender.send(long(number)).await.is_err() {
                break;
            }
        }
        core::future::pending::<()>().await;
    };
    let receive = async {
        for number in 0..COUNT {
            let frame = receiver.receive().await;
            wrong += u32::from(TxFrame::from(&frame) != long(number));
        }
    };
    runner.run_until(select(send, receive), on_event).await;
    check_eq!(wrong, 0);
    check!(has_interrupts.get());
    check!(receiver.try_receive().is_none());

    // Off the bus and back on it
    runner.controller().set_bus_wanted(false).await;
    runner.run_until(Timer::after_millis(20), on_event).await;
    check!(!sender.is_on_bus());
    runner.controller().set_bus_wanted(true).await;
    let again = async {
        while sender.send(long(7)).await.is_err() {
            sender.wait_until_on_bus().await;
        }
        receiver.receive().await
    };
    let frame = runner.run_until(again, on_event).await;
    check_eq!(TxFrame::from(&frame), long(7));

    // The device can be used differently afterwards
    let mut device = runner.into_device();
    device.set_config(BASE);
    device.configure().await?;
    device.set_mode(Mode::Normal).await?;
    device.queue(&long(1)).await?;
    Timer::after_millis(3).await;
    check!(device.receive(RxSource::Fifo0).await?.is_some());
    Ok(())
}

async fn several_senders(board: &mut Board) -> TestResult {
    let mut queues = Queues::<NoopRawMutex, 4, 8>::new();
    let device = device(&mut board.spi, &mut board.reset, BASE);
    let (mut runner, sender, mut receiver) =
        split(device, &mut queues, &mut board.interrupt, Delay, now_ms);
    runner.controller().set_bus_wanted(true).await;
    let send = async |first: u32| {
        sender.wait_until_on_bus().await;
        for number in 0..200 {
            _ = sender.send(long(first + number)).await;
        }
        core::future::pending::<()>().await;
    };
    let mut next = [1000, 2000];
    let mut wrong = 0;
    let receive = async {
        for _ in 0..400 {
            let Id::Extended(id) = receiver.receive().await.id else {
                wrong += 1;
                continue;
            };
            // Each sender's frames stay in order
            let next = &mut next[usize::from(id >= 2000)];
            wrong += u32::from(id != *next);
            *next = id + 1;
        }
    };
    let all = select3(send(1000), send(2000), receive);
    runner.run_until(all, &mut |_| {}).await;
    check_eq!((wrong, next), (0, [1200, 2200]));
    Ok(())
}

// SPI failures

/// What goes wrong in one SPI transaction.
#[derive(Clone, Copy, Debug)]
enum Fault {
    /// It fails before the device gets it.
    NotSent,
    /// It fails, but the device did get it.
    Executed,
    /// The device does not get it, and nothing notices. Every byte that is read has this value.
    NoAnswer(u8),
}

const FAILURES: [Fault; 2] = [Fault::NotSent, Fault::Executed];

#[derive(Default)]
struct Faults {
    /// What goes wrong, after this many more transactions.
    next: Cell<Option<(usize, Fault)>>,
    /// Every transaction fails.
    is_disconnected: Cell<bool>,
}

impl Faults {
    fn arm(&self, transactions: usize, fault: Fault) {
        self.next.set(Some((transactions, fault)));
    }

    /// Whether the fault has happened. If not, it no longer will.
    fn disarm(&self) -> bool {
        self.next.take().is_none()
    }

    fn take(&self) -> Option<Fault> {
        if self.is_disconnected.get() {
            return Some(Fault::NotSent);
        }
        let (left, fault) = self.next.take()?;
        if left == 0 {
            return Some(fault);
        }
        self.next.set(Some((left - 1, fault)));
        None
    }
}

/// The SPI device, with faults.
struct FaultySpi<'a> {
    spi: &'a mut SpiBus,
    faults: &'a Faults,
}

impl ErrorType for FaultySpi<'_> {
    type Error = SpiError;
}

impl SpiDevice for FaultySpi<'_> {
    async fn transaction(
        &mut self,
        operations: &mut [SpiOperation<'_, u8>],
    ) -> Result<(), SpiError> {
        const ERROR: SpiError = SpiError::Spi(esp_hal::spi::Error::Unknown);
        match self.faults.take() {
            None => self.spi.transaction(operations).await,
            Some(Fault::NotSent) => Err(ERROR),
            Some(Fault::Executed) => {
                self.spi.transaction(operations).await?;
                Err(ERROR)
            }
            Some(Fault::NoAnswer(level)) => {
                for operation in operations {
                    match operation {
                        SpiOperation::Read(bytes)
                        | SpiOperation::Transfer(bytes, _)
                        | SpiOperation::TransferInPlace(bytes) => bytes.fill(level),
                        _ => {}
                    }
                }
                Ok(())
            }
        }
    }
}

/// Without logging the errors that the test causes. It would take most of the time.
async fn quietly<T>(future: impl Future<Output = T>) -> T {
    log::set_max_level(LevelFilter::Off);
    let result = future.await;
    log::set_max_level(LevelFilter::Info);
    result
}

/// Without this, the 250 ms between the controller's checks would make these tests take minutes.
const CHECK_INTERVAL_MS: u64 = 250;

/// A controller with SPI faults and its own time.
struct FaultyController<'a> {
    controller: Controller<FaultySpi<'a>, &'a mut Output<'static>, Delay, 1012>,
    interrupt: &'a Input<'static>,
    now_ms: u64,
    events: Events,
}

impl<'a> FaultyController<'a> {
    async fn start(
        spi: &'a mut SpiBus,
        reset: &'a mut Output<'static>,
        interrupt: &'a Input<'static>,
        faults: &'a Faults,
        config: Config,
    ) -> Self {
        let device = Tcan455x::new(FaultySpi { spi, faults }, reset, Delay, config).with_buffer();
        Self {
            controller: quietly(Controller::start(device, 0)).await,
            interrupt,
            now_ms: 0,
            events: Events::default(),
        }
    }

    async fn service_after(&mut self, ms: u64) {
        self.now_ms += ms;
        let events = &mut self.events;
        quietly(self.controller.service(
            self.now_ms,
            &mut || self.interrupt.is_low(),
            &mut |event| match event {
                Event::Received(frame) => events.received.push(frame.id),
                Event::Sent(event) => events.sent.push(event.marker),
                Event::Woken(source) => events.woken = Some(source),
                _ => {}
            },
        ))
        .await;
    }

    /// Queue a frame, wait until it has been received, and handle that. Returns whether queueing it succeeded.
    async fn send(&mut self, number: u32) -> bool {
        let is_queued = quietly(self.controller.queue(&short(number))).await.is_ok();
        Timer::after_micros(100).await;
        self.service_after(0).await;
        is_queued
    }

    /// Let time pass until the controller is on the bus, for at most two seconds of its time.
    async fn wait_until_on_bus(&mut self) -> bool {
        for _ in 0..8 {
            self.service_after(CHECK_INTERVAL_MS).await;
            if self.controller.is_on_bus() {
                return true;
            }
        }
        false
    }

    /// Whether it is on the bus soon, and then sends and receives.
    async fn works(&mut self) -> bool {
        if !self.wait_until_on_bus().await {
            return false;
        }
        // What a fault may have left behind
        self.service_after(CHECK_INTERVAL_MS).await;
        self.events = Events::default();
        let is_queued = self.send(77).await;
        self.service_after(CHECK_INTERVAL_MS).await;
        is_queued && self.events.received == [Id::Extended(77)] && self.events.sent == [77]
    }
}

/// Without room for a delay: reading must continue at once after a failure.
const TIGHT: Config = Config {
    rx_fifo0: RxFifo {
        watermark: 3,
        ..RxFifo::new(4, DataSize::Bytes64)
    },
    tx_events: TxEvents {
        elements: 4,
        watermark: 3,
    },
    ..BASE
}
.validated();

/// Let every transaction fail in turn, those of the regular checks included, while frames arrive one by one.
async fn spi_failures_lose_nothing(board: &mut Board) -> TestResult {
    // The interrupt of every frame, and watermarks with little room behind them
    for config in [BASE, TIGHT] {
        let faults = Faults::default();
        let (spi, reset) = (&mut board.spi, &mut board.reset);
        let mut test = FaultyController::start(spi, reset, &board.interrupt, &faults, config).await;
        test.controller.set_bus_wanted(true).await;
        check!(test.wait_until_on_bus().await);
        for fault in FAILURES {
            let mut count = 0;
            loop {
                let context = (count, fault);
                test.events = Events::default();
                let mut expected = Vec::new();
                let mut unsure = Vec::new();
                faults.arm(count, fault);
                for number in 0..12 {
                    let is_armed = faults.next.get().is_some();
                    let is_queued = test.send(number).await;
                    if !is_queued {
                        // It may have been sent all the same. Only the failure itself is a reason for this.
                        check!(is_armed);
                        unsure.push(Id::Extended(number));
                    }
                    expected.push(Id::Extended(number));
                    if number == 1 {
                        test.service_after(CHECK_INTERVAL_MS).await;
                    }
                    check!(test.controller.is_on_bus());
                }
                let has_failed = faults.disarm();
                test.service_after(CHECK_INTERVAL_MS).await;
                expected.retain(|id| !unsure.contains(id) || test.events.received.contains(id));
                check_eq!(test.events.received, expected, context);
                let markers = expected.iter().map(|id| match id {
                    Id::Extended(number) => *number as u8,
                    Id::Standard(_) => u8::MAX,
                });
                check_eq!(test.events.sent, Vec::from_iter(markers), context);
                if !has_failed {
                    break;
                }
                count += 1;
            }
            info!("  {count} transactions, {fault:?}");
            check!(count >= 40);
        }
    }
    Ok(())
}

/// Let any transaction be missed without an error, as with a bad contact.
async fn missing_answers_are_recovered_from(board: &mut Board) -> TestResult {
    let faults = Faults::default();
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let mut test = FaultyController::start(spi, reset, &board.interrupt, &faults, TIGHT).await;
    test.controller.set_bus_wanted(true).await;
    check!(test.wait_until_on_bus().await);
    for fault in [Fault::NoAnswer(0xFF), Fault::NoAnswer(0)] {
        let mut count = 0;
        loop {
            faults.arm(count, fault);
            for number in 0..4 {
                test.send(number).await;
            }
            test.service_after(CHECK_INTERVAL_MS).await;
            let has_failed = faults.disarm();
            if !test.works().await {
                error!("  does not work after {fault:?} in transaction {count}");
                return Err(Failed);
            }
            if !has_failed {
                break;
            }
            count += 1;
        }
        info!("  {count} transactions, {fault:?}");
        check!(count >= 20);
    }
    Ok(())
}

async fn spi_outage_is_survived(board: &mut Board) -> TestResult {
    let faults = Faults::default();
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let mut test = FaultyController::start(spi, reset, &board.interrupt, &faults, BASE).await;
    test.controller.set_bus_wanted(true).await;
    check!(test.wait_until_on_bus().await);
    check!(test.controller.queue(&short(1)).await.is_ok());
    Timer::after_micros(100).await;

    faults.is_disconnected.set(true);
    for _ in 0..40 {
        test.service_after(CHECK_INTERVAL_MS).await;
        check!(!test.controller.is_on_bus());
    }
    let result = quietly(test.controller.queue(&short(2))).await;
    check_eq!(result, Err(SendError::OffBus));
    faults.is_disconnected.set(false);

    check!(test.wait_until_on_bus().await);
    // A reset would have cleared it
    check_eq!(test.events.received, [Id::Extended(1)]);
    check_eq!(test.events.sent, [1]);
    check!(test.works().await);
    Ok(())
}

async fn spi_failures_while_configuring(board: &mut Board) -> TestResult {
    for fault in FAILURES {
        let mut count = 0;
        loop {
            let faults = Faults::default();
            faults.arm(count, fault);
            let (spi, reset) = (&mut board.spi, &mut board.reset);
            let mut test =
                FaultyController::start(spi, reset, &board.interrupt, &faults, BASE).await;
            let has_failed = faults.disarm();
            check_eq!(test.controller.is_configured(), !has_failed, (count, fault));
            quietly(test.controller.set_bus_wanted(true)).await;
            check!(test.works().await);
            if !has_failed {
                break;
            }
            count += 1;
        }
        info!("  {count} transactions, {fault:?}");
        check!(count >= 60);
    }
    Ok(())
}

async fn spi_failures_while_falling_asleep(board: &mut Board) -> TestResult {
    let faults = Faults::default();
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let mut test = FaultyController::start(spi, reset, &board.interrupt, &faults, BASE).await;
    for fault in FAILURES {
        let mut count = 0;
        loop {
            check!(test.controller.is_configured());
            faults.arm(count, fault);
            let is_asleep = quietly(test.controller.sleep()).await;
            let has_failed = faults.disarm();
            check_eq!(is_asleep, !has_failed, (count, fault));
            check_eq!(test.controller.is_asleep(), is_asleep);
            if !has_failed {
                quietly(test.controller.wake()).await;
                break;
            }
            // Configured again, also if it did fall asleep
            for _ in 0..2 {
                test.service_after(CHECK_INTERVAL_MS).await;
            }
            check_eq!(test.controller.device().mode().await?, Mode::Standby);
            count += 1;
        }
        info!("  {count} transactions, {fault:?}");
        check!(count >= 60);
    }
    Ok(())
}

async fn spi_failures_while_waking_up(board: &mut Board) -> TestResult {
    let faults = Faults::default();
    let (spi, reset) = (&mut board.spi, &mut board.reset);
    let wake = &mut board.wake;
    let mut test = FaultyController::start(spi, reset, &board.interrupt, &faults, BASE).await;
    for fault in FAILURES {
        let mut count = 0;
        loop {
            wake.set_low();
            Timer::after_millis(1).await;
            check!(quietly(test.controller.sleep()).await);
            Timer::after_millis(1).await;
            wake.set_high();
            Timer::after_millis(5).await;
            test.events = Events::default();
            faults.arm(count, fault);
            test.service_after(CHECK_INTERVAL_MS).await;
            let has_failed = faults.disarm();
            for _ in 0..3 {
                test.service_after(CHECK_INTERVAL_MS).await;
            }
            check_eq!(test.events.woken, Some(WakeSource::WakePin), (count, fault));
            check!(test.controller.is_configured() && !test.controller.is_asleep());
            if !has_failed {
                break;
            }
            count += 1;
        }
        info!("  {count} transactions, {fault:?}");
        check!(count >= 60);
    }
    Ok(())
}

/// The kind of an SPI error is not lost if clearing it fails.
async fn spi_failures_do_not_hide_spi_errors(board: &mut Board) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, BASE);
    device.configure().await?;
    device.take_device_interrupts().await?;
    for fault in FAILURES {
        let mut count = 0;
        loop {
            // An opcode that does not exist
            let sent = board.spi.write(&[0x99, 0, 0, 1, 0, 0, 0, 0]).await;
            check!(sent.is_ok());
            let faults = Faults::default();
            let spi = FaultySpi {
                spi: &mut board.spi,
                faults: &faults,
            };
            let mut device = Tcan455x::new(spi, &mut board.reset, Delay, BASE);
            faults.arm(count, fault);
            let first = device.take_device_interrupts().await;
            let has_failed = faults.disarm();
            check_eq!(first.is_err(), has_failed, (count, fault));
            let (flags, errors) = match first {
                Ok(result) => result,
                Err(_) => device.take_device_interrupts().await?,
            };
            check!(flags.intersects(DeviceInterrupts::SPI_ERROR));
            check!(errors.intersects(SpiErrors::INVALID_COMMAND));
            let (flags, errors) = device.take_device_interrupts().await?;
            check!(!flags.intersects(DeviceInterrupts::SPI_ERROR));
            check_eq!(errors, SpiErrors::NONE);
            check!(board.interrupt.is_high());
            if !has_failed {
                break;
            }
            count += 1;
        }
        check!(count >= 3);
    }
    Ok(())
}

// These send on the bus

async fn external_loopback(board: &mut Board) -> TestResult {
    let config = Config {
        operation: Operation::ExternalLoopback,
        ..BASE
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    for number in 0..20 {
        round_trip(&mut device, &long(number)).await?;
    }
    Ok(())
}

/// In normal mode the device sees its own bits through the transceiver, unlike in loopback. Without another node the
/// acknowledgement is missing, but that comes after the data phase.
///
/// Not at 4 or 5 Mbps: with nothing connected there is no termination, and the bus returns to recessive too slowly.
async fn delay_compensation(board: &mut Board) -> TestResult {
    for (data, bit_length) in [(2_000_000, 20), (2_500_000, 16)] {
        let fd = Fd::new(BitTiming::data(Clock::Mhz40, data, 750).unwrap());
        let compensation = fd.delay_compensation.unwrap();
        // The second one looks at the next bit
        for (offset, is_right) in [(compensation.offset, true), (bit_length + 2, false)] {
            let config = Config {
                operation: Operation::Normal,
                fd: Some(Fd {
                    delay_compensation: Some(DelayCompensation {
                        offset,
                        ..compensation
                    }),
                    ..fd
                }),
                ..BASE
            };
            let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
            device.protocol_status().await?;
            let frame = TxFrame::fd(Id::Extended(1), &[0x55; 64], true).unwrap();
            device.queue(&frame).await?;
            wait_until_sent(&mut device).await?;
            let status = device.protocol_status().await?;
            let ns = u32::from(status.delay_compensation.saturating_sub(offset)) * 25;
            info!("  {ns} ns at {data} bit/s, {:?}", status.last_data_error);
            check!((50..=255).contains(&ns)); // Of the transceiver, both ways
            // After a bit rate switch this has the result of the whole frame. A bit that is sampled at the wrong time
            // is another error, before the acknowledgement.
            let is_complete = status.last_data_error == BusError::Acknowledge;
            check_eq!(is_complete, is_right, (data, offset));
            device.set_mode(Mode::Standby).await?;
        }
    }
    Ok(())
}

async fn dominant_and_recessive_output(board: &mut Board) -> TestResult {
    for (output, recessive) in [
        (TransmitOutput::Recessive, true),
        (TransmitOutput::Dominant, false),
    ] {
        let config = Config {
            operation: Operation::TransmitOutput(output),
            ..BASE
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        check_eq!(device.is_bus_recessive().await?, recessive);
        Timer::after_millis(10).await;
        // The transceiver ends the dominant level by itself
        check!(device.is_bus_recessive().await?);
        device.set_mode(Mode::Standby).await?;
    }
    Ok(())
}

async fn missing_acknowledgement(board: &mut Board) -> TestResult {
    for retransmit in [false, true] {
        let config = Config {
            operation: Operation::Normal,
            retransmit,
            ..BASE
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        device.protocol_status().await?;
        let buffer = device.queue(&standard(1, &[])).await?;
        Timer::after_millis(30).await;
        let status = device.protocol_status().await?;
        let counters = device.error_counters().await?;
        info!("  {counters:?}");
        check_eq!(status.last_error, BusError::Acknowledge);
        check!(!status.bus_off); // Missing acknowledgements alone do not cause it
        if retransmit {
            check!(status.error_passive && counters.transmit >= 128);
            check_eq!(device.tx_status(buffer).await?, TxStatus::Pending);
        } else {
            check!(counters.transmit > 0 && counters.transmit < 96);
            check_eq!(device.tx_status(buffer).await?, TxStatus::NotSent);
        }
        device.set_mode(Mode::Standby).await?;
    }
    Ok(())
}

// These take minutes

/// The device goes to sleep if the silent flag stays set for tINACTIVE, 2 to 6 minutes (DS 8.4.5). This and the next one
/// fail if another node sends meanwhile.
async fn fail_safe_ends_a_long_silence(board: &mut Board) -> TestResult {
    let _device = on_bus(&mut board.spi, &mut board.reset, FAIL_SAFE).await?;
    let start = Instant::now();
    board.nwkrq.wait_for_high().await;
    let seconds = start.elapsed().as_secs();
    info!("  asleep after {seconds} s");
    check!((120..=360).contains(&seconds));
    Ok(())
}

/// The flag is not set again during the same silence, so clearing it once turns the fail-safe off until there has been
/// traffic.
async fn fail_safe_ends_with_the_silent_flag(board: &mut Board) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, FAIL_SAFE).await?;
    check!(until_silent(&mut device, false).await?.is_some());
    let asleep = with_timeout(Duration::from_secs(370), board.nwkrq.wait_for_high()).await;
    check!(asleep.is_err());
    check_eq!(device.mode().await?, Mode::Normal);
    Ok(())
}

macro_rules! run {
    ($summary:ident, $board:ident: $($test:ident,)*) => {
        $(
            // Not driven while the device may drive it
            $board.gpio1.set_output_enable(false);
            $board.wake.set_low();
            $summary.run(stringify!($test), Box::pin($test(&mut $board))).await;
        )*
    };
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let mut board = Board::init(16);
    esp_alloc::heap_allocator!(size: 64 * 1024);

    Timer::after_secs(2).await; // Time to connect the monitor
    let mut summary = Summary::new(TEST_TIMEOUT);
    run!(summary, board:
        identity,
        configuration_and_software_reset,
        modes,
        registers_and_scratch_pad,
        spi_errors_are_reported,
        classic_frames,
        fd_frames,
        remote_frames,
        error_passive_indicator,
        bit_rates,
        truncated_frames,
        impossible_requests_are_refused,
        dedicated_tx_buffers,
        tx_fifo_fills_up_and_keeps_the_order,
        tx_priority_queue,
        cancelling,
        tx_events,
        tx_event_fifo_limits,
        rx_fifo_full_and_lost,
        rx_fifo_overwrites,
        receive_one_at_a_time,
        watermark_and_timeout,
        timeouts_of_the_other_fifos,
        bulk_transfers,
        smallest_transfer_buffer,
        standard_filters,
        extended_filters,
        unmatched_and_remote_frames,
        rx_buffers,
        rx_buffer_keeps_an_unread_frame,
        debug_messages,
        high_priority,
        timestamps,
        continuous_timeout,
        watchdog,
        watchdog_output_on_gpo2,
        watchdog_input_on_gpio1,
        interrupt_pin,
        interrupt_lines_on_the_other_pins,
        pin_test,
        sleep_until_configured,
        sleep_after_normal_mode,
        repeated_sleep,
        wake_pin,
        status,
        ecc_errors,
        uncorrectable_memory_errors,
        silent_bus,
        silent_operations,
        interrupted_calls_lose_nothing,
        blocking_driver,
        blocking_controller,
        controller,
        controller_restores_a_lost_configuration,
        controller_wakes_a_device_that_fell_asleep,
        controller_goes_on_the_bus_at_once,
        controller_reconfigures,
        controller_sleeps_and_wakes,
        controller_watchdog,
        queues,
        several_senders,
        spi_failures_lose_nothing,
        missing_answers_are_recovered_from,
        spi_outage_is_survived,
        spi_failures_while_configuring,
        spi_failures_while_falling_asleep,
        spi_failures_while_waking_up,
        spi_failures_do_not_hide_spi_errors,
    );
    if WITH_BUS {
        run!(summary, board:
            external_loopback,
            delay_compensation,
            dominant_and_recessive_output,
            missing_acknowledgement,
        );
    } else {
        info!("skipped the tests that send on the bus, see CAN_TEST_BUS");
    }

    // Leave the device off the bus
    let _ = device(&mut board.spi, &mut board.reset, BASE)
        .configure()
        .await;
    if WITH_LONG {
        summary.timeout = LONG_TEST_TIMEOUT;
        run!(summary, board:
            fail_safe_ends_a_long_silence,
            fail_safe_ends_with_the_silent_flag,
        );
    }
    summary.finish();
    core::future::pending::<()>().await;
}

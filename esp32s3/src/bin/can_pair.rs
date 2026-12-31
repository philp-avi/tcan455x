//! Tests the TCAN455x driver with real traffic between two boards. Connect their CANH, CANL and GND, with 120 ohm at both
//! ends and **nothing else on the bus**: some tests hold it dominant or use the wrong bit rate. Run this program on both.
//! They find each other, whichever starts first, start every test together and exchange the results. Then they change
//! roles and repeat it all. Each ends with a line that starts with `test result`. If one of them is restarted meanwhile,
//! both start again.
//!
//! `CAN_PAIR_SECONDS=86400` when building sets how long the last test sends as fast as it can. The default is 5 seconds.

#![no_std]
#![no_main]

extern crate alloc;

use alloc::{boxed::Box, vec::Vec};
use core::{cell::Cell, pin::pin};

use embassy_executor::Spawner;
use embassy_futures::{
    join::join,
    select::{Either, select},
};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Delay, Duration, Instant, Timer};
use esp_backtrace as _;
use esp_hal::{efuse::base_mac_address, rng::Rng};
use log::{error, info};
use tcan455x::{
    CanInterrupts, Config, Error, Event, Id, Mode, Queues, RxFrame, RxSource, SendError, TxFrame,
    WakeSource,
    config::{
        DataSize, Fd, Operation, Pins, RxFifo, Timeout, TimeoutSource, Timestamps, TransmitOutput,
        TxBuffers, TxEvents, TxOrder,
    },
    split,
    status::{Activity, BusError, TxStatus},
};
use tcan455x_esp32s3::{
    board::Board,
    check, check_eq,
    testing::{
        Device, Events, Failed, Summary, TestController, TestResult, controller_on_bus, device,
        now_ms, on_bus, service_until,
    },
};

esp_bootloader_esp_idf::esp_app_desc!();

/// How long the test with the most traffic takes.
const SECONDS: u64 = match option_env!("CAN_PAIR_SECONDS") {
    Some(text) => match u64::from_str_radix(text, 10) {
        Ok(seconds) => seconds,
        Err(_) => panic!("CAN_PAIR_SECONDS is not a number"),
    },
    None => 5,
};

const TEST_TIMEOUT: Duration = Duration::from_secs(15);
/// Longer than a test takes, as the other board may still be in one that failed on this board.
const MEETING_TIMEOUT: Duration = Duration::from_secs(20);

const HELLO_INTERVAL: Duration = Duration::from_millis(20);
const REMINDER_INTERVAL: Duration = Duration::from_secs(10);

/// After going on the bus, until the other board certainly is as well.
const SETTLING_MS: u64 = 20;

const MODES: u16 = 0x0800;
const MODE_BITS: u32 = 0b11 << 6;

/// 500 kbps and 2 Mbps. The boards also meet with this.
const LINK: Config = Config {
    rx_fifo0: RxFifo::new(12, DataSize::Bytes64),
    tx_buffers: TxBuffers {
        dedicated: 2,
        shared: 8,
        order: TxOrder::Fifo,
        data_size: DataSize::Bytes64,
    },
    tx_events: TxEvents {
        elements: 16,
        watermark: 0,
    },
    pins: Pins {
        nwkrq_open_drain: true, // The ESP32-S3 pulls it up to VIO
        ..Config::DEFAULT.pins
    },
    ..Config::DEFAULT
}
.validated();

const FAST: Config = LINK.with_bit_rates(1_000_000, Some(5_000_000)).validated();

/// A frame with 64 data bytes takes about 5 ms, so there is time to do something meanwhile.
const SLOW: Config = Config {
    timestamps: Timestamps::BitTimes,
    ..LINK
}
.with_bit_rates(125_000, Some(500_000))
.validated();

/// For as many frames as possible.
const TRAFFIC: Config = Config {
    rx_fifo0: RxFifo {
        watermark: 5,
        ..RxFifo::new(14, DataSize::Bytes64)
    },
    timeout: Some(Timeout {
        source: TimeoutSource::RxFifo0,
        period: 8000,
    }),
    tx_buffers: TxBuffers {
        dedicated: 0,
        shared: 12,
        ..LINK.tx_buffers
    },
    ..FAST
}
.validated();

const fn once(config: Config) -> Config {
    Config {
        retransmit: false,
        ..config
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Role {
    Leader,
    Follower,
}

use Role::{Follower, Leader};

impl Role {
    fn other(self) -> Self {
        match self {
            Leader => Follower,
            Follower => Leader,
        }
    }
}

// Meeting the other board

const HELLO: u32 = 0x1000_0000;
const START: u32 = 0x1100_0000;
const READY: u32 = 0x1200_0000;

/// The ID of a HELLO, the number of the board that sent it, and the number that this board has received, or 0.
fn decode_hello(frame: &RxFrame) -> Option<(u32, u32, u32)> {
    let Id::Extended(id @ HELLO..START) = frame.id else {
        return None;
    };
    let (number, received) = frame.data().split_first_chunk()?;
    let received = received.first_chunk()?;
    Some((
        id,
        u32::from_be_bytes(*number),
        u32::from_be_bytes(*received),
    ))
}

/// Wait for the other board, which may start earlier or later. The one with the lower MAC address leads first.
///
/// An acknowledgement does not show that the other board is there. If it was restarted, its CAN controller is still on
/// the bus until the program resets it, and what it receives is lost. So each board has a number that is new after every
/// start, and waits until the other one has returned it.
async fn find_partner(board: &mut Board) -> TestResult<Link> {
    let [.., a, b, c] = *base_mac_address().as_bytes() else {
        return Err(Failed);
    };
    let own_id = HELLO | u32::from_be_bytes([0, a, b, c]);
    let own_number = Rng::new().random() | 1; // Not 0
    let mut device = on_bus(&mut board.spi, &mut board.reset, LINK).await?;
    let (mut other_id, mut other_number, mut returned) = (0, 0, 0);
    let mut last_returned = 0; // By this board, in its last HELLO
    let mut next_hello = Instant::now();
    let mut next_reminder = Instant::now() + REMINDER_INTERVAL;
    loop {
        if let Some(frame) = device.receive(RxSource::Fifo0).await?
            && let Some(hello) = decode_hello(&frame)
        {
            (other_id, other_number, returned) = hello;
        }
        if device.tx_status(0).await? != TxStatus::Pending {
            // Both know each other's number
            if returned == own_number && last_returned == other_number {
                return Ok(Link {
                    role: if own_id < other_id { Leader } else { Follower },
                    other_number,
                    has_restarted: false,
                    test: 0,
                    step: 0,
                    has_passed: true,
                });
            }
            if Instant::now() >= next_hello {
                let data = (u64::from(own_number) << 32 | u64::from(other_number)).to_be_bytes();
                let hello = TxFrame::classic(Id::Extended(own_id), &data).unwrap();
                device.transmit(0, &hello).await?;
                last_returned = other_number;
                next_hello = Instant::now() + HELLO_INTERVAL;
            }
        }
        if Instant::now() >= next_reminder {
            info!("still waiting, start or restart the other board as well");
            next_reminder += REMINDER_INTERVAL;
        }
        Timer::after_millis(1).await;
    }
}

struct Link {
    role: Role,
    /// What the other board sent in its HELLO.
    other_number: u32,
    /// The other board was restarted, and is looking for this one.
    has_restarted: bool,
    /// Rises with each test.
    test: u32,
    /// The meeting within the test.
    step: u32,
    has_passed: bool,
}

impl Link {
    /// Wait until the other board gets here as well. Returns whether it passed the previous test. Both leave within a
    /// millisecond, and have to configure the device again.
    async fn meet(&mut self, board: &mut Board) -> TestResult<bool> {
        let number = self.test << 8 | self.step;
        self.step += 1;
        let frame = |kind| {
            let id = Id::Extended(kind | number);
            TxFrame::classic(id, &[u8::from(self.has_passed)]).unwrap()
        };
        let end = Instant::now() + MEETING_TIMEOUT;
        let mut device = on_bus(&mut board.spi, &mut board.reset, LINK).await?;
        loop {
            check!(Instant::now() < end);
            if self.role == Leader {
                // Repeated, as the other board may have taken it while it waited for an earlier one
                match device.transmit(0, &frame(START)).await {
                    Ok(()) | Err(Error::TxPending) => {}
                    Err(error) => return Err(error.into()),
                }
            }
            for _ in 0..100 {
                if let Some(received) = device.receive(RxSource::Fifo0).await?
                    && let Id::Extended(id) = received.id
                {
                    if decode_hello(&received).is_some_and(|hello| hello.1 != self.other_number) {
                        self.has_restarted = true;
                        return Err(Failed);
                    }
                    let has_passed = received.data().first() == Some(&1);
                    match self.role {
                        Leader if id == READY | number => return Ok(has_passed),
                        Follower if id == START | number => {
                            device.transmit(0, &frame(READY)).await?;
                            while device.tx_status(0).await? != TxStatus::Sent {
                                check!(Instant::now() < end);
                            }
                            return Ok(has_passed);
                        }
                        // It is already at a later test
                        Follower if (START | number..READY).contains(&id) => return Err(Failed),
                        _ => {}
                    }
                }
                Timer::after_micros(200).await;
            }
        }
    }
}

// Frames

/// Random, but the same for a number on both boards.
fn random(seed: u32) -> impl FnMut() -> u32 {
    let mut state = seed.wrapping_mul(0x9E37_79B9) | 1;
    move || {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        state
    }
}

/// The low bit is the board. The lower number wins the arbitration, so neither board gets ahead.
fn numbered_id(role: Role, number: u32) -> u32 {
    (number << 1 | u32::from(role == Follower)) & 0x1FFF_FFFF
}

/// The frame with this number: any kind of data frame, of any length.
fn mixed(role: Role, number: u32) -> TxFrame {
    let id = numbered_id(role, number);
    let mut random = random(id);
    let mut data = [0; 64];
    for word in data.as_chunks_mut::<4>().0 {
        word.copy_from_slice(&random().to_le_bytes());
    }
    let choice = random();
    let length = [
        0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64, 64, 64, 64, 64,
    ][(choice >> 8) as usize % 20];
    match choice >> 24 & 3 {
        0 => TxFrame::classic(Id::Extended(id), &data[..length.min(8)]),
        kind => TxFrame::fd(Id::Extended(id), &data[..length], kind != 1),
    }
    .unwrap()
}

/// The longest frame that the configuration allows, with data that is hard on the bit timing: an edge at every bit, as
/// few edges as possible, or random.
fn longest(role: Role, number: u32, config: &Config) -> TxFrame {
    let id = numbered_id(role, number);
    let mut random = random(id);
    let data = core::array::from_fn::<u8, 64, _>(|_| match number % 4 {
        0 => 0x55,
        1 => 0x00,
        2 => 0xFF,
        _ => random() as u8,
    });
    match config.fd {
        Some(fd) => TxFrame::fd(Id::Extended(id), &data, fd.bit_rate_switch),
        None => TxFrame::classic(Id::Extended(id), &data[..8]),
    }
    .unwrap()
}

fn standard(id: u16, data: &[u8]) -> TxFrame {
    TxFrame::classic(Id::Standard(id), data).unwrap()
}

/// 64 bytes, without switching the bit rate.
fn slow_frame(id: u16) -> TxFrame {
    TxFrame::fd(Id::Standard(id), &[id as u8; 64], false).unwrap()
}

/// 64 bytes.
fn fast_frame(id: u16) -> TxFrame {
    TxFrame::fd(Id::Standard(id), &[id as u8; 64], true).unwrap()
}

/// What arrives within this time, except that the other board may already be waiting for the next meeting.
async fn receive_for(device: &mut Device<'_>, ms: u64) -> TestResult<Vec<RxFrame>> {
    let mut frames = Vec::new();
    let end = Instant::now() + Duration::from_millis(ms);
    while Instant::now() < end {
        device
            .receive_all(RxSource::Fifo0, &mut |frame| {
                if !matches!(frame.id, Id::Extended(START..READY)) {
                    frames.push(frame.clone());
                }
            })
            .await?;
    }
    Ok(frames)
}

fn as_sent(frames: &[RxFrame]) -> Vec<TxFrame> {
    frames.iter().map(TxFrame::from).collect()
}

fn ids(frames: &[RxFrame]) -> Vec<Id> {
    frames.iter().map(|frame| frame.id).collect()
}

/// Queue a frame, waiting until there is space.
async fn queue(device: &mut Device<'_>, frame: &TxFrame) -> TestResult<u8> {
    let end = Instant::now() + Duration::from_millis(500);
    loop {
        match device.queue(frame).await {
            Err(Error::TxFull) => check!(Instant::now() < end),
            result => return Ok(result?),
        }
    }
}

async fn wait_until_done(device: &mut Device<'_>, buffer: u8) -> TestResult<TxStatus> {
    let end = Instant::now() + Duration::from_millis(1000);
    loop {
        match device.tx_status(buffer).await? {
            TxStatus::Pending => check!(Instant::now() < end),
            status => return Ok(status),
        }
    }
}

async fn wait_for_activity(device: &mut Device<'_>, activity: Activity) -> TestResult {
    let end = Instant::now() + Duration::from_millis(500);
    while device.protocol_status().await?.activity != activity {
        check!(Instant::now() < end);
    }
    Ok(())
}

/// The device has not seen a single bus error since the last time.
async fn check_no_errors(device: &mut Device<'_>) -> TestResult {
    let counters = device.error_counters().await?;
    let status = device.protocol_status().await?;
    let is_fine = counters.transmit == 0 && counters.receive == 0 && counters.logged == 0;
    if !is_fine {
        error!("  {counters:?}, {status:?}");
    }
    check!(is_fine);
    Ok(())
}

// Frames of one board at a time

/// Data frames of each kind and length, and remote frames, all with their event.
async fn every_kind_of_frame(board: &mut Board, link: &mut Link) -> TestResult {
    let data = core::array::from_fn::<u8, 64, _>(|i| i as u8 ^ 0xA5);
    let mut frames = Vec::new();
    for id in [
        Id::Standard(0),
        Id::Standard(0x7FF),
        Id::Extended(0),
        Id::Extended(0x1FFF_FFFF),
    ] {
        for length in 0..=8 {
            frames.push(TxFrame::classic(id, &data[..length]).unwrap());
            frames.push(TxFrame::remote(id, length).unwrap());
        }
        for length in [0, 1, 7, 8, 12, 16, 20, 24, 32, 48, 64] {
            for bit_rate_switch in [false, true] {
                frames.push(TxFrame::fd(id, &data[..length], bit_rate_switch).unwrap());
            }
        }
    }
    let mut device = on_bus(&mut board.spi, &mut board.reset, LINK).await?;
    if link.role == Leader {
        Timer::after_millis(SETTLING_MS).await;
        let mut events = Vec::new();
        for (number, frame) in frames.iter().enumerate() {
            queue(&mut device, &frame.clone().with_event(number as u8)).await?;
            device
                .take_tx_events(&mut |event| events.push(event))
                .await?;
        }
        Timer::after_millis(20).await;
        device
            .take_tx_events(&mut |event| events.push(event))
            .await?;
        check_eq!(events.len(), frames.len());
        for (number, (event, frame)) in events.iter().zip(&frames).enumerate() {
            check_eq!(usize::from(event.marker), number);
            check_eq!((event.id, event.fd), (frame.id(), frame.is_fd()));
        }
    } else {
        let received = as_sent(&receive_for(&mut device, 300).await?);
        check_eq!(received.len(), frames.len());
        for (received, frame) in received.iter().zip(&frames) {
            check_eq!(received, frame);
        }
    }
    check_no_errors(&mut device).await
}

/// Who acknowledges, and who really never sends.
async fn operations(board: &mut Board, link: &mut Link) -> TestResult {
    const COUNT: usize = 5;
    for (operation, acknowledges) in [
        (Operation::Normal, true),
        (Operation::Restricted, true),
        (Operation::ListenOnly, false),
    ] {
        link.meet(board).await?;
        if link.role == Leader {
            let mut device = on_bus(&mut board.spi, &mut board.reset, once(LINK)).await?;
            Timer::after_millis(SETTLING_MS).await;
            for _ in 0..COUNT {
                device.protocol_status().await?;
                let buffer = device.queue(&standard(0x100, &[1, 2, 3])).await?;
                let status = wait_until_done(&mut device, buffer).await?;
                let error = device.protocol_status().await?.last_error;
                let expected = if acknowledges {
                    (TxStatus::Sent, BusError::None)
                } else {
                    (TxStatus::NotSent, BusError::Acknowledge)
                };
                check_eq!((status, error), expected, operation);
            }
            check!(receive_for(&mut device, 20).await?.is_empty());
        } else {
            let config = Config { operation, ..LINK };
            let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
            let mut buffer = None;
            if operation != Operation::Normal {
                buffer = Some(device.queue(&standard(0x001, &[])).await?);
            }
            let received = receive_for(&mut device, 80).await?;
            // Without an acknowledgement no frame is valid, not even for the one that only listens
            check_eq!(received.len(), if acknowledges { COUNT } else { 0 });
            if let Some(buffer) = buffer {
                check!(device.tx_status(buffer).await? != TxStatus::Sent);
            }
        }
    }
    Ok(())
}

/// Frames wait until another node is there. Meanwhile the missing acknowledgements make the sender error passive, which
/// the other node sees in the first frame.
async fn frames_wait_for_the_other_node(board: &mut Board, link: &mut Link) -> TestResult {
    let mut device = device(&mut board.spi, &mut board.reset, LINK);
    device.configure().await?;
    if link.role == Leader {
        device.set_mode(Mode::Normal).await?;
        device.queue(&fast_frame(1)).await?;
        let last = device.queue(&fast_frame(2)).await?;
        Timer::after_millis(60).await;
        let counters = device.error_counters().await?;
        check!(device.protocol_status().await?.error_passive);
        check_eq!(counters.transmit, 128);
        check_eq!(device.tx_status(last).await?, TxStatus::Pending);
        check_eq!(wait_until_done(&mut device, last).await?, TxStatus::Sent);
        check!(!device.protocol_status().await?.error_passive);
        // Each frame that was sent lowers it by one
        check_eq!(device.error_counters().await?.transmit, 126);
    } else {
        Timer::after_millis(100).await;
        device.set_mode(Mode::Normal).await?;
        let received = receive_for(&mut device, 100).await?;
        check_eq!(ids(&received), [Id::Standard(1), Id::Standard(2)]);
        let passive: Vec<_> = received.iter().map(|frame| frame.error_passive).collect();
        check_eq!(passive, [true, false]);
    }
    Ok(())
}

/// Different settings of the other node, and which frames nevertheless arrive: classic ones, and CAN FD without and
/// with bit rate switching.
async fn mismatched_settings(board: &mut Board, link: &mut Link) -> TestResult {
    const FD: Fd = LINK.fd.unwrap();
    const COUNT: usize = 3;
    let cases = [
        ("the same", LINK, [true, true, true]),
        (
            "classic only",
            Config { fd: None, ..LINK },
            [true, false, false],
        ),
        (
            "other data bit rate",
            LINK.with_bit_rates(500_000, Some(1_000_000)),
            [true, true, false],
        ),
        (
            "not ISO",
            Config {
                fd: Some(Fd {
                    non_iso: true,
                    ..FD
                }),
                ..LINK
            },
            [true, false, false],
        ),
        (
            "other bit rate",
            LINK.with_bit_rates(250_000, Some(2_000_000)),
            [false, false, false],
        ),
    ];
    for (name, config, arrives) in cases {
        link.meet(board).await?;
        let frames = [
            standard(0x155, &[0x55; 8]),
            slow_frame(0x155),
            fast_frame(0x155),
        ];
        if link.role == Leader {
            let mut device = on_bus(&mut board.spi, &mut board.reset, once(LINK)).await?;
            Timer::after_millis(SETTLING_MS).await;
            for (frame, arrives) in frames.iter().zip(arrives) {
                for _ in 0..COUNT {
                    device.protocol_status().await?;
                    let buffer = device.queue(frame).await?;
                    let status = wait_until_done(&mut device, buffer).await?;
                    let protocol = device.protocol_status().await?;
                    if !arrives {
                        info!(
                            "  {name}: {:?}, data phase: {:?}",
                            protocol.last_error, protocol.last_data_error
                        );
                    }
                    check_eq!(status == TxStatus::Sent, arrives, (name, frame.is_fd()));
                    Timer::after_millis(1).await;
                }
            }
        } else {
            let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
            let received = receive_for(&mut device, 100).await?;
            let count = COUNT * arrives.iter().filter(|arrives| **arrives).count();
            check_eq!(received.len(), count, name);
            let counters = device.error_counters().await?;
            info!("  {name}: {counters:?}");
            check!(!device.protocol_status().await?.bus_off);
        }
    }
    Ok(())
}

/// The time between frames is the same on both boards.
async fn timestamps_agree(board: &mut Board, link: &mut Link) -> TestResult {
    const COUNT: usize = 8;
    const CONFIG: Config = Config {
        timestamps: Timestamps::Clock { prescaler: 5 }, // 1 us
        ..LINK
    }
    .validated();
    let mut device = on_bus(&mut board.spi, &mut board.reset, CONFIG).await?;
    let mut times = Vec::new();
    if link.role == Leader {
        Timer::after_millis(SETTLING_MS).await;
        for number in 0..COUNT {
            let frame = standard(number as u16, &[]).with_event(0);
            device.queue(&frame).await?;
            Timer::after_millis(1 + 2 * number as u64).await;
        }
        device
            .take_tx_events(&mut |event| times.push(event.timestamp))
            .await?;
        check_eq!(times.len(), COUNT);
        let received = receive_for(&mut device, 150).await?;
        check_eq!(received.len(), 1);
        for (own, other) in times.iter().zip(received[0].data().as_chunks::<2>().0) {
            let other = u16::from_le_bytes(*other);
            let own = own.wrapping_sub(times[0]);
            check!(own.abs_diff(other) <= 5);
        }
        info!(
            "  the last one after {} us",
            times[COUNT - 1].wrapping_sub(times[0])
        );
    } else {
        for frame in receive_for(&mut device, 120).await? {
            times.push(frame.timestamp);
        }
        check_eq!(times.len(), COUNT);
        let data: Vec<_> = times
            .iter()
            .flat_map(|time| time.wrapping_sub(times[0]).to_le_bytes())
            .collect();
        let frame = TxFrame::fd(Id::Standard(1), &data, true).unwrap();
        let buffer = device.queue(&frame).await?;
        check_eq!(wait_until_done(&mut device, buffer).await?, TxStatus::Sent);
    }
    check_no_errors(&mut device).await
}

// Both at the same time

/// Both start a frame at the end of a long one. The lower ID wins, 11 bits win over 29, and data over a request.
/// Without retransmission the other frame is lost, see also [`one_shot_erratum`].
async fn arbitration(board: &mut Board, link: &mut Link) -> TestResult {
    let extended = |id| TxFrame::classic(Id::Extended(id), &[7; 8]).unwrap();
    let request = TxFrame::remote(Id::Standard(0x100), 0).unwrap();
    // The frames of the leader and the follower, and whether that of the leader wins
    let cases = [
        (standard(0x180, &[1]), standard(0x100, &[2]), false),
        (standard(0x100, &[1]), standard(0x101, &[2]), true),
        (standard(0x100, &[1]), extended(0x100 << 18), true),
        (extended(0x1000_0001), extended(0x1000_0000), false),
        (request, standard(0x100, &[]), false),
        (fast_frame(0x0FF), standard(0x100, &[2]), true),
    ];
    for retransmit in [false, true] {
        for (number, (leaders, followers, leader_wins)) in cases.iter().enumerate() {
            link.meet(board).await?;
            let config = Config { retransmit, ..SLOW };
            let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
            let (own, other, activity) = if link.role == Leader {
                Timer::after_millis(SETTLING_MS).await;
                device.queue(&slow_frame(0x7FF)).await?;
                (leaders, followers, Activity::Transmitting)
            } else {
                (followers, leaders, Activity::Receiving)
            };
            let wins = (link.role == Leader) == *leader_wins;
            wait_for_activity(&mut device, activity).await?;
            device.reset_timestamp().await?;
            device.transmit(0, &own.clone().with_event(0)).await?;
            let mut received = receive_for(&mut device, 25).await?;
            if link.role == Follower {
                check!(
                    received
                        .first()
                        .is_some_and(|frame| frame.id == Id::Standard(0x7FF))
                );
                received.remove(0);
            }

            let is_sent = device.tx_status(0).await? == TxStatus::Sent;
            let event = device.take_tx_event().await?;
            check_eq!(is_sent, wins || retransmit, (number, retransmit));
            let expected = usize::from(!wins || retransmit);
            check_eq!(received.len(), expected, (number, retransmit));
            if let Some(frame) = received.first() {
                check_eq!(TxFrame::from(frame), *other);
            }
            if let Some(event) = event
                && let Some(frame) = received.first()
            {
                check_eq!(event.timestamp < frame.timestamp, wins, number);
            }
            check_no_errors(&mut device).await?; // Losing is none
        }
    }
    Ok(())
}

/// A known erratum of the Bosch M_CAN core: a frame that loses at one of the first two bits of the ID is repeated once,
/// although retransmission is off.
async fn one_shot_erratum(board: &mut Board, link: &mut Link) -> TestResult {
    for (losing_id, is_repeated) in [(0x400, true), (0x200, true), (0x100, false), (0x001, false)] {
        link.meet(board).await?;
        let mut device = on_bus(&mut board.spi, &mut board.reset, once(SLOW)).await?;
        if link.role == Leader {
            Timer::after_millis(SETTLING_MS).await;
            device.queue(&slow_frame(0x7FF)).await?;
            wait_for_activity(&mut device, Activity::Transmitting).await?;
            device.transmit(0, &standard(losing_id, &[])).await?;
            let received = receive_for(&mut device, 25).await?;
            check_eq!(ids(&received), [Id::Standard(0)]);
            let is_sent = device.tx_status(0).await? == TxStatus::Sent;
            check_eq!(is_sent, is_repeated, losing_id);
        } else {
            wait_for_activity(&mut device, Activity::Receiving).await?;
            device.transmit(0, &standard(0, &[])).await?;
            let received = receive_for(&mut device, 25).await?;
            check_eq!(received.len(), 1 + usize::from(is_repeated), losing_id);
            check_eq!(device.tx_status(0).await?, TxStatus::Sent);
        }
    }
    Ok(())
}

/// Another erratum of the core, which does not show here: while the first frame of the TX FIFO is losing the
/// arbitration, a more important one is requested from a dedicated TX buffer. The second one in the FIFO may then be sent
/// before the first.
async fn fifo_order_with_a_dedicated_buffer(board: &mut Board, link: &mut Link) -> TestResult {
    const TX_REQUEST: u16 = 0x10D0;
    const TRIALS: u8 = 40;
    let mut device = on_bus(&mut board.spi, &mut board.reset, SLOW).await?;
    if link.role == Leader {
        Timer::after_millis(SETTLING_MS).await;
        // Once, so that it only has to be requested later
        device.transmit(0, &standard(0x0FF, &[])).await?;
        for trial in 0..TRIALS {
            wait_for_activity(&mut device, Activity::Receiving).await?;
            let frames = [0, 1, 2].map(|number| standard(0x101, &[trial, number]));
            check_eq!(device.queue_all(&frames).await?, frames.len());
            while device.protocol_status().await?.activity == Activity::Receiving {}
            // The next frame starts after 24 us, and its ID ends 88 us later
            Timer::after_micros(u64::from(trial) * 3).await;
            device.write_register(TX_REQUEST, 1).await?;
            check_eq!(receive_for(&mut device, 14).await?.len(), 2);
        }
        Timer::after_millis(20).await; // The other board still listens
    } else {
        check_eq!(receive_for(&mut device, 40).await?.len(), 1);
        for trial in 0..TRIALS {
            let blocker = slow_frame(0x100);
            device.queue_all(&[blocker.clone(), blocker]).await?;
            let received = receive_for(&mut device, 25).await?;
            let order: Vec<_> = received
                .iter()
                .filter_map(|frame| frame.data().get(1))
                .collect();
            check_eq!(order, [&0, &1, &2], trial);
        }
    }
    check_no_errors(&mut device).await
}

/// Many frames both ways at each bit rate.
async fn bit_rates(board: &mut Board, link: &mut Link) -> TestResult {
    const COUNT: u32 = 200;
    let rates = [
        (125_000, Some(500_000)),
        (250_000, Some(1_000_000)),
        (500_000, Some(2_000_000)),
        (1_000_000, Some(2_000_000)),
        (1_000_000, Some(4_000_000)),
        (1_000_000, Some(5_000_000)),
        (1_000_000, Some(8_000_000)),
        (1_000_000, None),
    ];
    let mut has_failed = false;
    for (nominal, data) in rates {
        link.meet(board).await?;
        let config = LINK.with_bit_rates(nominal, data);
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        Timer::after_millis(SETTLING_MS).await;
        let start = Instant::now();
        let (mut sent, mut received, mut wrong) = (0, 0, 0);
        while (sent < COUNT || received < COUNT) && start.elapsed() < Duration::from_secs(1) {
            if sent < COUNT {
                match device.queue(&longest(link.role, sent, &config)).await {
                    Ok(_) => sent += 1,
                    Err(Error::TxFull) => {}
                    Err(error) => return Err(error.into()),
                }
            }
            device
                .receive_all(RxSource::Fifo0, &mut |frame| {
                    let expected = longest(link.role.other(), received, &config);
                    wrong += u32::from(TxFrame::from(frame) != expected);
                    received += 1;
                })
                .await?;
        }
        let ms = start.elapsed().as_millis();
        Timer::after_millis(10).await; // The other board may not have received the last ones yet
        let counters = device.error_counters().await?;
        let status = device.protocol_status().await?;
        info!(
            "  {nominal} and {data:?} bit/s: {sent} sent, {received} received, {wrong} wrong, {} errors, {ms} ms",
            counters.logged
        );
        if (sent, received, wrong, counters.logged) != (COUNT, COUNT, 0, 0) {
            error!("  {counters:?}, {status:?}");
            has_failed = true;
        }
    }
    check!(!has_failed);
    Ok(())
}

/// The pause after each frame lets another node in between, even if its frame has a higher ID.
async fn transmit_pause(board: &mut Board, link: &mut Link) -> TestResult {
    for transmit_pause in [false, true] {
        link.meet(board).await?;
        let config = Config {
            transmit_pause,
            ..SLOW
        };
        let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
        if link.role == Leader {
            Timer::after_millis(SETTLING_MS).await;
            device.reset_timestamp().await?;
            let frames: [_; 6] = core::array::from_fn(|n| slow_frame(0x100).with_event(n as u8));
            check_eq!(device.queue_all(&frames).await?, frames.len());
            let received = receive_for(&mut device, 60).await?;
            check_eq!(ids(&received), [Id::Standard(0x200)]);
            let mut sent_before = 0;
            device
                .take_tx_events(&mut |event| {
                    sent_before += usize::from(event.timestamp < received[0].timestamp);
                })
                .await?;
            info!("  pause: {transmit_pause}, {sent_before} frames before that of the other node");
            check!(if transmit_pause {
                sent_before <= 2
            } else {
                sent_before == frames.len()
            });
        } else {
            wait_for_activity(&mut device, Activity::Receiving).await?;
            let buffer = device.queue(&standard(0x200, &[])).await?;
            check_eq!(receive_for(&mut device, 60).await?.len(), 6);
            check_eq!(device.tx_status(buffer).await?, TxStatus::Sent);
        }
        check_no_errors(&mut device).await?;
    }
    Ok(())
}

/// A frame that waits for the bus is not sent. One that is being sent is completed.
async fn cancelling(board: &mut Board, link: &mut Link) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, SLOW).await?;
    if link.role == Leader {
        Timer::after_millis(SETTLING_MS).await;
        let buffer = device.queue(&slow_frame(1)).await?;
        wait_for_activity(&mut device, Activity::Transmitting).await?;
        device.cancel(buffer).await?;
        check_eq!(wait_until_done(&mut device, buffer).await?, TxStatus::Sent);
        check!(receive_for(&mut device, 30).await?.is_empty());
    } else {
        wait_for_activity(&mut device, Activity::Receiving).await?;
        let buffer = device.queue(&standard(2, &[])).await?;
        device.cancel(buffer).await?;
        check_eq!(device.tx_status(buffer).await?, TxStatus::NotSent);
        let received = receive_for(&mut device, 30).await?;
        check_eq!(ids(&received), [Id::Standard(1)]);
    }
    check_no_errors(&mut device).await
}

// Sleeping, and a silent bus

/// Asleep until the first frame, which arrives once the device is on the bus again.
async fn waking_by_the_bus(board: &mut Board, link: &mut Link) -> TestResult {
    const PAUSE_MS: u64 = 700;
    if link.role == Leader {
        let mut device = on_bus(&mut board.spi, &mut board.reset, LINK).await?;
        Timer::after_millis(PAUSE_MS).await;
        let buffer = device.queue(&standard(0x123, &[])).await?;
        check_eq!(wait_until_done(&mut device, buffer).await?, TxStatus::Sent);
        return Ok(());
    }
    let interrupt = &board.interrupt;
    let mut controller =
        controller_on_bus(&mut board.spi, &mut board.reset, interrupt, LINK).await?;
    check!(controller.sleep().await);
    let mut events = Events::default();
    let start = now_ms();
    let is_woken = |_: &TestController<'_>, events: &Events| events.woken.is_some();
    check!(service_until(&mut controller, interrupt, &mut events, 2000, is_woken).await);
    let ms = now_ms() - start;
    check_eq!(events.woken, Some(WakeSource::Bus));
    check!(controller.is_configured() && !controller.is_on_bus());
    controller.set_bus_wanted(true).await;
    let has_received = |_: &TestController<'_>, events: &Events| !events.received.is_empty();
    check!(service_until(&mut controller, interrupt, &mut events, 500, has_received).await);
    info!(
        "  woken after {ms} ms, received after {} ms",
        now_ms() - start
    );
    check!(ms + 100 >= PAUSE_MS);
    check_eq!(events.received, [Id::Standard(0x123)]);
    Ok(())
}

/// Wins every arbitration.
const STOP: Id = Id::Standard(0);

/// Send as much as possible until the other board has had enough.
async fn send_until_stopped(board: &mut Board, config: Config) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    let mut number = 0;
    loop {
        match device.queue(&mixed(Leader, number)).await {
            Ok(_) => number += 1,
            Err(Error::TxFull) => {}
            Err(error) => return Err(error.into()),
        }
        if let Some(frame) = device.receive(RxSource::Fifo0).await? {
            check_eq!(frame.id, STOP);
            info!("  {number} frames");
            return Ok(());
        }
    }
}

async fn stop_the_other(
    controller: &mut TestController<'_>,
    interrupt: &esp_hal::gpio::Input<'static>,
) -> TestResult {
    check!(
        controller
            .queue(&standard(0, &[]).with_event(9))
            .await
            .is_ok()
    );
    let events = &mut Events::default();
    check!(
        service_until(controller, interrupt, events, 500, |_, events| {
            events.sent == [9]
        })
        .await
    );
    Ok(())
}

/// Going to sleep while the other node keeps sending: it is woken again at once.
async fn falling_asleep_during_traffic(board: &mut Board, link: &mut Link) -> TestResult {
    if link.role == Leader {
        return send_until_stopped(board, LINK).await;
    }
    let interrupt = &board.interrupt;
    let mut controller =
        controller_on_bus(&mut board.spi, &mut board.reset, interrupt, LINK).await?;
    let has_received = |_: &TestController<'_>, events: &Events| events.received.len() >= 20;
    let is_awake = |controller: &TestController<'_>, _: &Events| {
        controller.is_configured() && !controller.is_asleep()
    };
    let (mut asleep, mut woken, mut longest) = (0, 0, 0);
    for _ in 0..30 {
        controller.set_bus_wanted(true).await;
        let events = &mut Events::default();
        check!(service_until(&mut controller, interrupt, events, 500, has_received).await);

        let events = &mut Events::default();
        let start = now_ms();
        asleep += u32::from(controller.sleep().await);
        check!(service_until(&mut controller, interrupt, events, 1000, is_awake).await);
        // One more for the event
        service_until(&mut controller, interrupt, events, 5, |_, _| false).await;
        woken += u32::from(events.woken == Some(WakeSource::Bus));
        longest = longest.max(now_ms() - start);
    }
    info!("  asleep {asleep} times, woken {woken} times, at most {longest} ms");
    check_eq!((asleep, woken), (30, 30));
    controller.set_bus_wanted(true).await;
    let events = &mut Events::default();
    check!(service_until(&mut controller, interrupt, events, 500, has_received).await);
    stop_the_other(&mut controller, interrupt).await
}

/// As after a fault: the device enters sleep mode by itself while there is traffic.
async fn sleep_mode_during_traffic(board: &mut Board, link: &mut Link) -> TestResult {
    if link.role == Leader {
        return send_until_stopped(board, LINK).await;
    }
    let interrupt = &board.interrupt;
    let mut controller =
        controller_on_bus(&mut board.spi, &mut board.reset, interrupt, LINK).await?;
    let has_received = |_: &TestController<'_>, events: &Events| events.received.len() >= 20;
    for ms in [2, 200, 1200] {
        let events = &mut Events::default();
        check!(service_until(&mut controller, interrupt, events, 500, has_received).await);
        let modes = controller.device().read_register(MODES).await?;
        controller
            .device()
            .write_register(MODES, modes & !MODE_BITS)
            .await?;
        Timer::after_millis(ms).await;
        let device = controller.device();
        let (responds, configured) = (device.is_responding().await?, device.is_configured().await?);
        info!(
            "  after {ms} ms: responds: {responds}, configured: {configured}, {:?}",
            device.mode().await?
        );
        let start = now_ms();
        let events = &mut Events::default();
        check!(service_until(&mut controller, interrupt, events, 2000, has_received).await);
        info!("  receives again after {} ms", now_ms() - start);
        check!(controller.is_on_bus());
    }
    stop_the_other(&mut controller, interrupt).await
}

/// How many milliseconds it takes until the device reports a silent bus. This clears the flag.
async fn until_silent(device: &mut Device<'_>) -> TestResult<Option<u64>> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(1500) {
        let (flags, _) = device.take_device_interrupts().await?;
        if flags.intersects(tcan455x::DeviceInterrupts::CAN_SILENT) {
            return Ok(Some(start.elapsed().as_millis()));
        }
        Timer::after_millis(2).await;
    }
    Ok(None)
}

/// A silence is reported once. After a frame, sent or received, the next one is reported as well.
async fn silence_after_traffic(board: &mut Board, link: &mut Link) -> TestResult {
    let mut device = on_bus(&mut board.spi, &mut board.reset, LINK).await?;
    check!(until_silent(&mut device).await?.is_some());
    check_eq!(until_silent(&mut device).await?, None);
    for _ in 0..2 {
        if link.role == Leader {
            Timer::after_millis(50).await;
            let buffer = device.queue(&standard(1, &[])).await?;
            check_eq!(wait_until_done(&mut device, buffer).await?, TxStatus::Sent);
        } else {
            let end = Instant::now() + Duration::from_secs(1);
            while device.receive(RxSource::Fifo0).await?.is_none() {
                check!(Instant::now() < end);
            }
        }
        let ms = until_silent(&mut device).await?;
        info!("  {ms:?} ms after a frame");
        check!(ms.is_some_and(|ms| (600..=1200).contains(&ms)));
        check_eq!(until_silent(&mut device).await?, None);
    }
    Ok(())
}

// Errors

/// Hold the bus dominant until the transceiver ends that, after a few milliseconds.
async fn hold_dominant(board: &mut Board) -> TestResult {
    let config = Config {
        operation: Operation::TransmitOutput(TransmitOutput::Dominant),
        ..FAST
    };
    let mut device = on_bus(&mut board.spi, &mut board.reset, config).await?;
    Timer::after_millis(5).await;
    Ok(device.set_mode(Mode::Standby).await?)
}

/// The controller goes back on the bus a second after a bus-off, and does not send the frames from before it.
async fn bus_off(board: &mut Board, link: &mut Link) -> TestResult {
    if link.role == Follower {
        Timer::after_millis(50).await;
        for _ in 0..3 {
            hold_dominant(board).await?;
        }
        let mut device = on_bus(&mut board.spi, &mut board.reset, FAST).await?;
        let start = Instant::now();
        let received = loop {
            if let Some(frame) = device.receive(RxSource::Fifo0).await? {
                break frame;
            }
            check!(start.elapsed() < Duration::from_secs(4));
        };
        info!("  the first frame after {} ms", start.elapsed().as_millis());
        check_eq!(received.id, Id::Standard(0x123));
        let buffer = device.queue(&standard(0x124, &[])).await?;
        check_eq!(wait_until_done(&mut device, buffer).await?, TxStatus::Sent);
        return check_no_errors(&mut device).await;
    }

    let interrupt = &board.interrupt;
    let mut controller =
        controller_on_bus(&mut board.spi, &mut board.reset, interrupt, FAST).await?;
    let mut events = Events::default();
    let start = now_ms();
    let is_off = |controller: &TestController<'_>, events: &Events| {
        events.can.intersects(CanInterrupts::BUS_OFF) && !controller.is_on_bus()
    };
    loop {
        // Always more to send
        let result = controller.queue(&fast_frame(0x200)).await;
        check!(result.is_ok() || result == Err(SendError::Full) || !controller.is_on_bus());
        if service_until(&mut controller, interrupt, &mut events, 1, is_off).await {
            break;
        }
        check!(now_ms() - start < 1000);
    }
    let status = controller.device().protocol_status().await?;
    check!(status.bus_off);
    check!(events.can.intersects(CanInterrupts::ERROR_PASSIVE));
    let frame = standard(0x123, &[]).with_event(5);
    check_eq!(controller.queue(&frame).await, Err(SendError::OffBus));

    let start = now_ms();
    let is_on_bus = |controller: &TestController<'_>, _: &Events| controller.is_on_bus();
    check!(service_until(&mut controller, interrupt, &mut events, 3000, is_on_bus).await);
    let ms = now_ms() - start;
    check!((900..=1300).contains(&ms));
    check!(controller.queue(&frame).await.is_ok());
    let is_done = |_: &TestController<'_>, events: &Events| {
        events.sent == [5] && events.received == [Id::Standard(0x124)]
    };
    check!(service_until(&mut controller, interrupt, &mut events, 500, is_done).await);
    info!(
        "  back after {ms} ms, and sent after {} ms",
        now_ms() - start
    );
    let counters = controller.device().error_counters().await?;
    check_eq!(counters.transmit, 0);
    Ok(())
}

/// What arrives from the other board while it sends numbered frames.
struct Incoming {
    from: Role,
    /// The number of the next frame.
    next: u32,
    frames: u32,
    lost: u32,
    /// Changed, repeated or out of order.
    wrong: u32,
    /// How many frames the other board sent, once it is finished.
    total: Option<u32>,
}

fn last_id(role: Role) -> Id {
    Id::Standard(0x7FE | u16::from(role == Follower))
}

/// Comes after the numbered frames, with their number.
fn last(role: Role, count: u32) -> TxFrame {
    TxFrame::classic(last_id(role), &count.to_le_bytes()).unwrap()
}

impl Incoming {
    fn new(from: Role) -> Self {
        Self {
            from,
            next: 0,
            frames: 0,
            lost: 0,
            wrong: 0,
            total: None,
        }
    }

    fn take(&mut self, frame: &RxFrame) {
        let number = match frame.id {
            id if id == last_id(self.from) => {
                let total = frame.data().try_into().map_or(0, u32::from_le_bytes);
                self.total = Some(total);
                total
            }
            Id::Extended(id) => {
                self.frames += 1;
                id >> 1 | self.next & !0x0FFF_FFFF // Without the highest bits
            }
            Id::Standard(_) => {
                self.wrong += 1;
                return;
            }
        };
        let mut expected = mixed(self.from, number);
        if frame.error_passive {
            expected = expected.with_error_passive_indicator(); // After missing acknowledgements
        }
        let is_right = self.total.is_some() || TxFrame::from(frame) == expected;
        if number < self.next || !is_right {
            self.wrong += 1;
            if self.wrong <= 3 {
                error!(
                    "  expected frame {}, received {number}: {frame:?}",
                    self.next
                );
            }
            return;
        }
        self.lost += number - self.next;
        self.next = number + 1;
    }
}

/// How often one of the boards resets its device while frames are being sent.
const RESET_INTERVAL: Duration = Duration::from_millis(250);

/// The receiving node is reset again and again. It only loses what it had not read yet, and the sender goes on.
async fn receiver_resets(board: &mut Board, link: &mut Link) -> TestResult {
    if link.role == Leader {
        let mut queues = Queues::<NoopRawMutex, 16, 1>::new();
        let device = device(&mut board.spi, &mut board.reset, TRAFFIC);
        let (mut runner, sender, _receiver) =
            split(device, &mut queues, &mut board.interrupt, Delay, now_ms);
        runner.controller().set_bus_wanted(true).await;
        let has_been_off = Cell::new(false);
        let on_event = &mut |event: Event<'_>| {
            if let Event::Interrupts(flags) = event
                && flags.intersects(CanInterrupts::BUS_OFF)
            {
                has_been_off.set(true);
            }
        };
        let mut failed = 0;
        let send = async {
            sender.wait_until_on_bus().await;
            let end = Instant::now() + Duration::from_secs(3);
            let mut number = 0;
            while Instant::now() < end {
                failed += u32::from(sender.send(mixed(Leader, number)).await.is_err());
                number += 1;
            }
            failed += u32::from(sender.send(last(Leader, number)).await.is_err());
            Timer::after_millis(200).await;
            number
        };
        let count = runner.run_until(send, on_event).await;
        info!("  {count} frames sent");
        check_eq!(failed, 0);
        check!(!has_been_off.get());
        return Ok(());
    }

    let interrupt = &board.interrupt;
    let mut controller =
        controller_on_bus(&mut board.spi, &mut board.reset, interrupt, TRAFFIC).await?;
    let mut incoming = Incoming::new(Leader);
    let mut resets = 0;
    let mut last_reset = Instant::now();
    while incoming.total.is_none() {
        controller
            .service(now_ms(), &mut || interrupt.is_low(), &mut |event| {
                if let Event::Received(frame) = event {
                    incoming.take(frame);
                }
            })
            .await;
        if last_reset.elapsed() > RESET_INTERVAL {
            check!(controller.reconfigure(TRAFFIC).await);
            resets += 1;
            last_reset = Instant::now();
        }
        Timer::after_micros(100).await;
    }
    let Incoming {
        frames,
        lost,
        wrong,
        ..
    } = incoming;
    info!("  {resets} resets: {frames} frames, {lost} lost, {wrong} wrong");
    check!(resets >= 10 && wrong == 0);
    // What was in the FIFO, and one that was only acknowledged
    check!(lost <= resets * 15);
    Ok(())
}

/// The sending node is reset again and again. It only loses what it had not sent yet, and the receiver never gets
/// anything damaged.
async fn sender_resets(board: &mut Board, link: &mut Link) -> TestResult {
    let mut queues = Queues::<NoopRawMutex, 16, 32>::new();
    let device = device(&mut board.spi, &mut board.reset, TRAFFIC);
    let (mut runner, sender, mut receiver) =
        split(device, &mut queues, &mut board.interrupt, Delay, now_ms);
    runner.controller().set_bus_wanted(true).await;
    let on_event = &mut |_: Event<'_>| {};
    if link.role == Follower {
        let mut incoming = Incoming::new(Leader);
        let receive = async {
            while incoming.total.is_none() {
                incoming.take(&receiver.receive().await);
            }
        };
        runner.run_until(receive, on_event).await;
        let status = runner.controller().device().protocol_status().await?;
        let Incoming {
            frames,
            lost,
            wrong,
            ..
        } = incoming;
        info!("  {frames} frames, {lost} lost, {wrong} wrong, {status:?}");
        check!(frames > 1000 && wrong == 0);
        check!(lost <= 12 * (12 + 16 + 1)); // The TX buffers, the queue, and one that waited for it
        return Ok(());
    }

    let mut send = pin!(async {
        let end = Instant::now() + Duration::from_secs(3);
        let mut number = 0;
        while Instant::now() < end {
            if sender.send(mixed(Leader, number)).await.is_err() {
                sender.wait_until_on_bus().await;
            }
            number += 1;
        }
        while sender.send(last(Leader, number)).await.is_err() {
            sender.wait_until_on_bus().await;
        }
    });
    let mut resets = 0;
    loop {
        let stop = select(send.as_mut(), Timer::after(RESET_INTERVAL));
        if let Either::First(()) = runner.run_until(stop, on_event).await {
            break;
        }
        check!(runner.controller().reconfigure(TRAFFIC).await);
        resets += 1;
    }
    info!("  {resets} resets");
    runner.run_until(Timer::after_millis(100), on_event).await;
    Ok(())
}

/// Going to standby in the middle of a frame.
async fn leaving_the_bus_while_sending(board: &mut Board, link: &mut Link) -> TestResult {
    if link.role == Follower {
        let mut device = on_bus(&mut board.spi, &mut board.reset, SLOW).await?;
        let mut incoming = Incoming::new(Leader);
        let mut errors = 0;
        while incoming.total.is_none() {
            device
                .receive_all(RxSource::Fifo0, &mut |frame| incoming.take(frame))
                .await?;
            errors += u32::from(device.error_counters().await?.logged);
        }
        let Incoming {
            frames,
            lost,
            wrong,
            ..
        } = incoming;
        info!("  {frames} frames, {lost} not sent, {wrong} wrong, {errors} bus errors");
        check_eq!(wrong, 0);
        check!(!device.protocol_status().await?.error_passive);
        return Ok(());
    }

    let interrupt = &board.interrupt;
    let mut controller =
        controller_on_bus(&mut board.spi, &mut board.reset, interrupt, SLOW).await?;
    Timer::after_millis(SETTLING_MS).await;
    let mut events = Events::default();
    let is_on_bus = |controller: &TestController<'_>, _: &Events| controller.is_on_bus();
    let mut number = 0;
    for round in 0..20 {
        while controller.queue(&mixed(Leader, number)).await.is_ok() {
            number += 1;
        }
        service_until(
            &mut controller,
            interrupt,
            &mut events,
            3 + round,
            |_, _| false,
        )
        .await;
        controller.set_bus_wanted(false).await;
        check!(!controller.is_on_bus());
        Timer::after_millis(5).await;
        controller.set_bus_wanted(true).await;
        check!(service_until(&mut controller, interrupt, &mut events, 100, is_on_bus).await);
    }
    check!(
        controller
            .queue(&last(Leader, number).with_event(1))
            .await
            .is_ok()
    );
    let is_sent = |_: &TestController<'_>, events: &Events| events.sent == [1];
    check!(service_until(&mut controller, interrupt, &mut events, 200, is_sent).await);
    Ok(())
}

// All at once

/// Both send as fast as they can, with every kind of data frame.
async fn traffic_both_ways(board: &mut Board, link: &mut Link) -> TestResult {
    let mut queues = Queues::<NoopRawMutex, 16, 32>::new();
    let device = device(&mut board.spi, &mut board.reset, TRAFFIC);
    let (mut runner, sender, mut receiver) =
        split(device, &mut queues, &mut board.interrupt, Delay, now_ms);
    runner.controller().set_bus_wanted(true).await;
    let flags = Cell::new(CanInterrupts::NONE);
    let on_event = &mut |event: Event<'_>| {
        if let Event::Interrupts(new) = event {
            flags.set(flags.get() | new);
        }
    };
    runner.run_until(sender.wait_until_on_bus(), on_event).await;
    let settle = Timer::after_millis(SETTLING_MS);
    runner.run_until(settle, on_event).await;

    let start = Instant::now();
    let sent = Cell::new(0_u32);
    let refused = Cell::new(0_u32);
    let incoming = core::cell::RefCell::new(Incoming::new(link.role.other()));
    let send = async {
        while start.elapsed() < Duration::from_secs(SECONDS) {
            if sender.send(mixed(link.role, sent.get())).await.is_err() {
                refused.set(refused.get() + 1);
                sender.wait_until_on_bus().await;
            }
            sent.set(sent.get() + 1);
        }
        while sender.send(last(link.role, sent.get())).await.is_err() {
            sender.wait_until_on_bus().await;
        }
    };
    let receive = async {
        while incoming.borrow().total.is_none() {
            let frame = receiver.receive().await;
            incoming.borrow_mut().take(&frame);
        }
    };
    let mut both = pin!(join(send, receive));
    let mut errors = 0;
    let mut seconds = 0_u64;
    let mut is_done = false;
    while !is_done {
        let stop = select(both.as_mut(), Timer::after_secs(1));
        is_done = matches!(runner.run_until(stop, on_event).await, Either::First(_));
        errors += u32::from(runner.controller().device().error_counters().await?.logged);
        seconds += 1;
        if is_done || seconds.is_multiple_of(60) {
            let incoming = incoming.borrow();
            info!(
                "  {} s: {} sent, {} received, {} lost, {} wrong, {} refused, {errors} bus errors",
                start.elapsed().as_secs(),
                sent.get(),
                incoming.frames,
                incoming.lost,
                incoming.wrong,
                refused.get()
            );
        }
    }
    // Until the last ones have been sent
    runner.run_until(Timer::after_millis(200), on_event).await;
    let incoming = incoming.borrow();
    check_eq!(
        (incoming.lost, incoming.wrong, refused.get(), errors),
        (0, 0, 0, 0)
    );
    check!(incoming.frames > 1000 * SECONDS as u32);
    let problems = CanInterrupts::BUS_OFF | CanInterrupts::ERROR_PASSIVE;
    check!(!flags.get().intersects(problems));
    Ok(())
}

struct Tests {
    summary: Summary,
    link: Link,
    previous: &'static str,
    /// Tests that failed on the other board.
    failed_there: Vec<&'static str>,
    is_alone: bool,
}

impl Tests {
    /// Meet the other board for the next test. Returns whether it is there.
    async fn next(&mut self, board: &mut Board, name: &'static str) -> bool {
        if self.is_alone || self.link.has_restarted {
            return false;
        }
        self.link.test += 1;
        self.link.step = 0;
        match self.link.meet(board).await {
            Ok(true) => {}
            Ok(false) => {
                error!("{} failed on the other board", self.previous);
                self.failed_there.push(self.previous);
            }
            Err(Failed) if self.link.has_restarted => return false,
            Err(Failed) => {
                error!("the other board does not answer, restart both");
                self.summary.failed.push("meeting the other board");
                self.is_alone = true;
            }
        }
        self.previous = name;
        !self.is_alone
    }
}

macro_rules! run {
    ($tests:ident, $board:ident: $($test:ident,)*) => {
        $(
            if $tests.next($board, stringify!($test)).await {
                let test = Box::pin($test($board, &mut $tests.link));
                $tests.link.has_passed = $tests.summary.run(stringify!($test), test).await;
            }
        )*
    };
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let mut board = Board::init(16);
    esp_alloc::heap_allocator!(size: 96 * 1024);

    Timer::after_secs(2).await; // Time to connect the monitor
    while !run_all(&mut board).await {
        info!("the other board was restarted, so this one starts again as well");
    }
    core::future::pending::<()>().await;
}

/// Returns false if the other board was restarted meanwhile.
async fn run_all(board: &mut Board) -> bool {
    info!("waiting for the other board");
    let link = loop {
        if let Ok(link) = find_partner(board).await {
            break link;
        }
        Timer::after_secs(1).await;
    };
    let role = link.role;
    let mut tests = Tests {
        summary: Summary::new(TEST_TIMEOUT),
        link,
        previous: "",
        failed_there: Vec::new(),
        is_alone: false,
    };
    for role in [role, role.other()] {
        info!("as the {role:?}");
        run!(tests, board:
            every_kind_of_frame,
            operations,
            frames_wait_for_the_other_node,
            mismatched_settings,
            timestamps_agree,
            arbitration,
            one_shot_erratum,
            fifo_order_with_a_dedicated_buffer,
            bit_rates,
            transmit_pause,
            cancelling,
            waking_by_the_bus,
            falling_asleep_during_traffic,
            sleep_mode_during_traffic,
            silence_after_traffic,
            bus_off,
            receiver_resets,
            sender_resets,
            leaving_the_bus_while_sending,
        );
        tests.link.role = role.other();
    }
    tests.summary.timeout = Duration::from_secs(SECONDS + 15);
    run!(tests, board: traffic_both_ways,);
    tests.next(board, "").await; // For the last result
    if tests.link.has_restarted {
        return false;
    }

    // Leave the device off the bus
    let _ = device(&mut board.spi, &mut board.reset, LINK)
        .configure()
        .await;
    for name in &tests.failed_there {
        error!("failed on the other board: {name}");
    }
    tests.summary.finish();
    true
}

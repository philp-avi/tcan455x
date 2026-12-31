# tcan455x

A `no_std` driver for the Texas Instruments TCAN455x, SPI to CAN FD controllers with an integrated transceiver. It is
tested with the TCAN4550. The TCAN4551 should work, but [is not tested](#supported-devices).

- Async, using the [`embedded-hal-async`](https://docs.rs/embedded-hal-async/1.0.0) 1.0 traits, so it works with any
  executor and microcontroller. It does not allocate. The `blocking` module is for `embedded-hal`.
- Moves several frames per SPI transaction, for continuous CAN FD traffic.
- Sends and receives classic CAN and CAN FD frames, with 11-bit and 29-bit IDs, and classic remote frames.
- Checks the configuration, including the message RAM layout, at compile time.
- Recovers from bus-off, power loss, SPI errors and message RAM errors.

## Supported devices

| Device | Tested | Differences |
|---|---|---|
| TCAN4550, TCAN4550-Q1 | TCAN4550, revision 2.1 | |
| TCAN4551-Q1 | No | No watchdog and no VIO undervoltage flag. GPIO1 is only an output |

Also written as TCAN 4550 and TCAN 4551, or TCAN-4550 and TCAN-4551.

The TCAN4551-Q1 should work, as it has the same CAN controller and SPI protocol. The registers in its
[datasheet, SLLSEZ4A](https://www.ti.com/lit/ds/symlink/tcan4551-q1.pdf) fit the default configuration. Leave
`Config::watchdog` at `None` and do not use `Gpio1::WatchdogInput`, or configuring fails with `Error::Verify`. If you use
one, please report how it went.

Two TCAN4550 have been tested on one bus, with classic CAN and CAN FD at up to 8 Mbps, bus-off, waking up from traffic,
and resets while the other one sends. The driver also works as expected in a vehicle: polling a 2025 Toyota 4Runner
through its OBD-II port, with classic CAN. These have not been tested with a real device:

- CAN FD traffic with CAN controllers of other manufacturers.
- Traffic with more than two nodes. The OBD-II port may only connect to a gateway.
- Undervoltage and thermal shutdown, only with the simulated device.
- The watchdog action that pulses INH, only with the simulated device.

Where the documentation says TCAN4550, it is about that device: its documents, or what was measured on it.

## Documents

The documentation and the code comments refer to these documents by their short names.

| Name | Document | Used for |
|---|---|---|
| DS | [TCAN4550 datasheet, SLLSF91A](https://www.ti.com/lit/ds/symlink/tcan4550.pdf) | Pins, modes, timing and registers |
| UG | [TCAN45xx Software User's Guide, SLLU270](https://www.ti.com/lit/pdf/sllu270) | Bit timing, message RAM, filters and frame layout |
| SLLA455 | [TCAN4550 Watchdog Configuration Guide](https://www.ti.com/lit/pdf/slla455) | Watchdog |
| SLLA549 | [TCAN455x Clock Optimization and Design Guidelines](https://www.ti.com/lit/pdf/slla549) | Choosing the crystal and its components |
| SLLSEZ5D | [TCAN4550-Q1 datasheet](https://www.ti.com/lit/ds/symlink/tcan4550-q1.pdf) | The SPI error mask register, which the DS mentions but does not describe |

This crate is not affiliated with Texas Instruments.

## Features

None is on by default.

| Feature | Effect |
|---|---|
| `log` | Log with the [`log`](https://docs.rs/log) crate |
| `defmt` | Log with the [`defmt`](https://docs.rs/defmt) crate, and implement its `Format` for the public types |

Switch one of them on, as `Controller` and `Runner` log errors instead of returning them.

With [`embedded-can`](https://docs.rs/embedded-can), `TxFrame` implements `Frame`, and `blocking::Tcan455x` both the
`nb` and the `blocking` version of `Can`. Everything that takes an `Id` also takes the ones of `embedded-can`.

## Connections

| Pin | Requirement | Reference |
|---|---|---|
| SCLK, SDI, SDO, nCS | SPI mode 0, at most 18 MHz. nCS must stay low for the whole transaction | DS 8.5.1 |
| RST | An output, active high, that is low when the driver is created | DS 8.3.8 |
| nINT | An input with a pull-up to VIO, active low. The driver does not own it: the application passes its level | DS 8.3.11 |
| OSC1, OSC2 | A 20 or 40 MHz crystal or clock. TI recommends 40 MHz for CAN FD | DS 8.3.9, SLLA549 |
| nWKRQ | If it has a pull-up, set `Pins::nwkrq_open_drain` | DS 8.3.10 |

The device needs its VSUP supply to answer on SPI. Without it, configuring fails with `Error::NotResponding`.

For an example with an ESP32-S3, see the
[schematic of the test board](https://github.com/philp-avi/tcan455x/tree/main/esp32s3#connections).

## Which type to use

- **`Controller`** is for most applications. It configures the device, retries when that fails, checks regularly that
  the configuration is still there, handles the interrupts and reports what happened as `Event`s. Errors are logged
  and handled rather than returned.
- **`split`** makes a `Sender` and a `Receiver` for use in different tasks, and a `Runner` with a `Controller` that
  serves them. It is the best choice for continuous traffic in both directions.
- **`Tcan455x`** is the register-level driver. Every operation returns its error, and recovery is up to the
  application. `Controller::device` gives access to the one that a controller uses.

## Getting started

`examples/esp32s3.rs` in this crate is a complete program for an ESP32-S3, with the queues of `split`. The following
shows the `Controller` alone, for any microcontroller.

This keeps the device on the bus, sends a frame every second and prints what is received. The default configuration is
for a 40 MHz clock. The bit rates are those of the arbitration phase and of the data of CAN FD frames.

```rust
use core::convert::Infallible;

use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::{delay::DelayNs, digital::Wait, spi::SpiDevice};
use tcan455x::{Config, Controller, Event, Id, Tcan455x, TxFrame};

const CONFIG: Config = Config::DEFAULT
    .with_bit_rates(500_000, Some(2_000_000))
    .validated();

async fn run<INT: InputPin<Error = Infallible> + Wait>(
    spi: impl SpiDevice,
    reset: impl OutputPin<Error = Infallible>,
    delay: impl DelayNs,
    mut interrupt: INT,
    now_ms: impl Fn() -> u64,
    // Your executor's timeout, which drops the future after 50 ms
    timeout: impl AsyncFn(&mut INT),
) -> ! {
    let device = Tcan455x::new(spi, reset, delay, CONFIG);
    let mut controller = Controller::start(device, now_ms()).await;
    // Until this call the device stays in standby, neither sending nor acknowledging anything
    controller.set_bus_wanted(true).await;

    let request = TxFrame::classic(Id::Standard(0x123), &[1, 2, 3]).unwrap();
    let mut next_request_ms = 0;
    loop {
        let now = now_ms();
        controller
            .service(
                now,
                &mut || interrupt.is_low().unwrap(),
                &mut |event| match event {
                    Event::Received(frame) => log::info!("{:?}: {:02X?}", frame.id, frame.data()),
                    event => log::info!("{event:?}"),
                },
            )
            .await;

        // Fails while the device is off the bus or the TX buffers are all in use
        if now >= next_request_ms && controller.queue(&request).await.is_ok() {
            next_request_ms = now + 1000;
        }

        // With Embassy: with_timeout(Duration::from_millis(50), interrupt.wait_for_low()).await
        timeout(&mut interrupt).await;
    }
}
```

Call `service` when nINT is low, and at least every 100 ms for the periodic checks. It returns `false` when waiting for
nINT is pointless, and the application should then just wait for the time.

## Sending and receiving in different tasks

`split` puts a queue in each direction between the tasks and the device. Its `Runner` waits for nINT and for frames to
send, so there is no loop to write:

```rust
use core::convert::Infallible;

use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::{delay::DelayNs, digital::Wait, spi::SpiDevice};
use tcan455x::{Config, Id, Queues, Receiver, Sender, Tcan455x, TxFrame, split};

const CONFIG: Config = Config::DEFAULT.validated();

async fn answer(sender: Sender<'_, NoopRawMutex, 8>, mut receiver: Receiver<'_, NoopRawMutex, 32>) {
    loop {
        let request = receiver.receive().await;
        if let Some(response) = TxFrame::classic(Id::Standard(0x123), &request.data()[..1]) {
            // Waits while the queue is full. Fails if the device is not on the bus.
            let _ = sender.send(response).await;
        }
    }
}

async fn run(
    spi: impl SpiDevice,
    reset: impl OutputPin<Error = Infallible>,
    delay: impl DelayNs,
    interrupt: impl InputPin<Error = Infallible> + Wait,
    timer: impl DelayNs,
    now_ms: impl Fn() -> u64,
) {
    // For tasks of their own, put this in a `StaticCell`
    let mut queues = Queues::new();
    let device = Tcan455x::new(spi, reset, delay, CONFIG);
    let (mut runner, sender, receiver) = split(device, &mut queues, interrupt, timer, &now_ms);
    runner.controller().set_bus_wanted(true).await;

    // Until `answer` returns, which this one never does
    runner
        .run_until(answer(sender, receiver), &mut |event| log::info!("{event:?}"))
        .await;
}
```

- The runner refills the TX buffers when half of them are empty. Sending therefore does not wait for the `watermark` of
  the received frames.
- Where code runs from external flash, such as on an ESP32, this code does not fit in the instruction cache along with
  the SPI driver and the executor. On an ESP32-S3, continuous 64-byte frames both ways then took up to four times the
  processor time, and some were lost at 8 Mbps. With the busiest 21 KB in RAM, it kept up with 8 Mbps. The
  linker script `examples/esp32s3_ram.x` does that for esp-hal.
- Frames in the queue are dropped when the device leaves the bus, as they would otherwise be sent late. After an
  `OffBus` error, use `Sender::wait_until_on_bus` before trying again. This is also useful at the start.
- While the receive queue is full, frames stay in the device's FIFO, and are lost when that is full too.
- To change something, such as leaving the bus, let `run_until` end and use `Runner::controller`. Then run it again.
- Without tasks of their own, the future given to `run_until` is only polled while the runner waits.

## Without async

The `blocking` module has the same types and methods for blocking `embedded-hal` drivers. Leave out the `.await`s and
call `service` in a loop:

```rust
use core::convert::Infallible;

use embedded_hal::{
    delay::DelayNs,
    digital::{InputPin, OutputPin},
    spi::SpiDevice,
};
use tcan455x::{
    Config, Event,
    blocking::{Controller, Tcan455x},
};

const CONFIG: Config = Config::DEFAULT.validated();

fn run(
    spi: impl SpiDevice,
    reset: impl OutputPin<Error = Infallible>,
    delay: impl DelayNs,
    mut interrupt: impl InputPin<Error = Infallible>,
    now_ms: impl Fn() -> u64,
) -> ! {
    let device = Tcan455x::new(spi, reset, delay, CONFIG);
    let mut controller = Controller::start(device, now_ms());
    controller.set_bus_wanted(true);
    loop {
        controller.service(
            now_ms(),
            &mut || interrupt.is_low().unwrap(),
            &mut |event| {
                if let Event::Received(frame) = event {
                    log::info!("{:?}: {:02X?}", frame.id, frame.data());
                }
            },
        );
    }
}
```

Transfers and the delays after a reset or a mode change then block. Configuring the device takes a few milliseconds.

## High throughput

A frame with 64 data bytes takes about 140 us at 1 and 5 Mbps. To keep up with continuous traffic:

- **Use bulk transfers.** `receive_all` reads as many frames per transaction as fit in the transfer buffer (UG 5.3), and
  `queue_all` writes several and requests them together (DS 8.6.4.43). `Controller::service` uses the former.
- **Enlarge the transfer buffer.** By default it holds 4 frames with 64 data bytes. `with_buffer::<1012>()` makes that
  14, the most that one transaction allows.
- **Enlarge the FIFO.** The 2 KB message RAM holds at most 28 elements with 64 data bytes for everything together. With
  24 in a FIFO, the application must react within about 3.4 ms at 5 Mbps.
- **Read several frames per interrupt.** With `watermark` set, a FIFO raises an interrupt at that fill level instead of
  for every frame, and a `Timeout` on the same FIFO makes sure that fewer frames do not wait for long. This takes far
  less processor time. The timeout has to be longer than it takes to receive that many frames.
- **Do not choose a larger `DataSize` than needed.** Elements are read whole, whatever the length of the frame in them.
- **Use a fast SPI driver:** as close to 18 MHz as possible, with DMA, and with little time around each transaction
  (UG 5.1). Most transactions have only 8 to 12 bytes. On an ESP32-S3, doing these without DMA was better when reading
  several frames per interrupt, and worse with an interrupt per frame. For esp-hal, set `min_async_transfer_size`.

```rust
use tcan455x::{
    Config, Tcan455x,
    config::{DataSize, RxFifo, Timeout, TimeoutSource, TxBuffers, TxOrder},
};

const CONFIG: Config = Config {
    rx_fifo0: RxFifo {
        watermark: 8,
        ..RxFifo::new(24, DataSize::Bytes64)
    },
    // In bit times. 8 frames with 64 data bytes have about 6000, and at 500 kbps this is at most 16 ms.
    timeout: Some(Timeout {
        source: TimeoutSource::RxFifo0,
        period: 8000,
    }),
    tx_buffers: TxBuffers {
        dedicated: 0,
        shared: 4,
        order: TxOrder::Fifo,
        data_size: DataSize::Bytes64,
    },
    ..Config::DEFAULT
}
.validated();

fn new_device<SPI, RST, D>(spi: SPI, reset: RST, delay: D) -> Tcan455x<SPI, RST, D, 1012> {
    Tcan455x::new(spi, reset, delay, CONFIG).with_buffer()
}
```

## Performance

On an ESP32-S3 with 16 MHz SPI, the driver both sends and receives continuous 64-byte frames at over 99% of what the bus
allows, without losing any. With the best settings for each data bit rate, this takes 13% of the processor time at
2 Mbps, 38% at 5 Mbps and 39% at 8 Mbps. See the
[measurements](https://github.com/philp-avi/tcan455x/blob/main/BENCHMARKS.md).

## Cancellation

The futures can be dropped at any point, for example by a timeout.

- `Controller::service`, `receive_all` and `take_tx_events` neither lose nor repeat a frame or event. The exceptions are
  RX buffers and a FIFO with a single element, from which a frame may be repeated.
- `receive` and `take_tx_event` return their result, so it is lost if they are dropped at the last moment.
- `Runner::run` may lose the frames that it is just handing over. `Runner::run_until` ends without this.
- Whether frames were sent is not known if `transmit`, `queue` or `queue_all` is dropped.
- After dropping `Tcan455x::configure`, call it again. `Controller` does so by itself.

Dropping the future of an SPI driver may leave chip select asserted. The driver then first makes an empty transaction,
which releases it.

## Configuration

Start from `Config::DEFAULT` and change what is needed. `validated` panics on settings that the device does not support,
which in a `const` is a compile error. `with_bit_rates` sets both bit rates with sample points at 80%, and the following
shows how to set others. After changing `clock`, set the bit rates too. The device itself does not check for overlapping
message RAM sections (UG 4.2); the driver places the sections and checks that they fit in the 2 KB.

```rust
use tcan455x::{
    Action, Config, ExtendedFilter, StandardFilter,
    config::{BitTiming, Clock, DataSize, Fd, RxFifo, Unmatched},
};

const CLOCK: Clock = Clock::Mhz40;

const CONFIG: Config = Config {
    clock: CLOCK,
    // The sample point is in tenths of a percent
    timing: BitTiming::nominal(CLOCK, 250_000, 875).unwrap(),
    fd: Some(Fd::new(BitTiming::data(CLOCK, 1_000_000, 800).unwrap())),
    retransmit: false,

    // The first filter that matches decides
    standard_filters: &[
        StandardFilter::exact(0x100, Action::Reject),
        StandardFilter::range(0x100, 0x1FF, Action::StoreInFifo0),
    ],
    extended_filters: &[ExtendedFilter::mask(
        0x18DA_0000,
        0x1FFF_0000,
        Action::StoreInFifo1,
    )],
    unmatched_standard: Unmatched::Reject,
    unmatched_extended: Unmatched::Reject,

    rx_fifo0: RxFifo::new(16, DataSize::Bytes8),
    rx_fifo1: RxFifo::new(8, DataSize::Bytes64),
    ..Config::DEFAULT
}
.validated();

assert_eq!(CONFIG.timing.bit_rate(CLOCK), 250_000);
```

| Setting | Reference |
|---|---|
| Bit timing | UG 4.1, DS 8.6.4.4 and 8.6.4.8 |
| Message RAM sections | UG 4.2.1 and 4.2.2 |
| Filters | UG 4.2.3 and 4.2.4 |
| Pins, watchdog and wake-up | DS 8.6.2.1 |
| Operation, such as listen-only and loopback | DS 8.6.4.5 and 8.6.4.7 |

By default the device repeats a frame until another node acknowledges it. Without `retransmit` it is sent once, and lost
if that fails or if another node sends one with a higher priority at the same time. Because of an erratum of the CAN
controller, a frame that loses to another one at the first or second bit of its ID is nevertheless repeated once.

If `fd` is `None`, CAN FD frames from other nodes count as errors. Leave it set on a bus that carries them, even if the
application only uses classic frames.

## Frames

The constructors return `None` if the ID is out of range or there is too much data.

```rust
use tcan455x::{Id, TxFrame};

// Classic CAN, up to 8 bytes
let classic = TxFrame::classic(Id::Standard(0x7E0), &[0x02, 0x01, 0x0C]);
assert!(classic.is_some());

// CAN FD, up to 64 bytes. The last argument selects the higher bit rate for the data
let fd = TxFrame::fd(Id::Extended(0x18DA_10F1), &[0x55; 64], true);
assert!(fd.is_some());

// A request for 8 bytes
let remote = TxFrame::remote(Id::Standard(0x7E0), 8);
assert!(remote.is_some());

assert!(TxFrame::classic(Id::Standard(0x800), &[]).is_none());
assert!(TxFrame::classic(Id::Standard(0x7E0), &[0; 9]).is_none());
```

`queue` uses the next free shared buffer. `transmit` uses the buffer the application chooses, which also makes it
possible to follow or cancel that frame. With a `Controller`, both return a `SendError` that tells apart a device that is
off the bus, buffers in use, and a frame that the configuration never allows.

## Using the device directly

Without a `Controller`, configure the device, select normal mode, and read the interrupt flags before the frames.

```rust
use core::convert::Infallible;

use embedded_hal::digital::OutputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use tcan455x::{Error, Id, Mode, RxSource, Tcan455x, TxFrame, status::TxStatus};

async fn exchange<SPI: SpiDevice>(
    device: &mut Tcan455x<SPI, impl OutputPin<Error = Infallible>, impl DelayNs>,
) -> Result<(), Error<SPI::Error>> {
    device.configure().await?;
    device.set_mode(Mode::Normal).await?;

    let frame = TxFrame::classic(Id::Standard(0x123), &[1, 2, 3]).unwrap();
    device.transmit(0, &frame).await?;
    // It takes a while to be sent. This one is given no time at all
    if device.tx_status(0).await? == TxStatus::Pending {
        device.cancel(0).await?;
    }

    // Clears the flags, which releases nINT
    let interrupts = device.take_interrupts().await?;
    let (device_interrupts, spi_errors) = device.take_device_interrupts().await?;
    log::info!("{interrupts:?}, {device_interrupts:?}, {spi_errors:?}");

    device
        .receive_all(RxSource::Fifo0, &mut |frame| {
            log::info!("{:?}: {:02X?}", frame.id, frame.data());
        })
        .await?;

    log::info!("{:?}", device.protocol_status().await?);
    log::info!("{:?}", device.error_counters().await?);
    Ok(())
}
```

`read_register` and `write_register` reach any register that has no method of its own.

## Self-test without a bus

In internal loopback the device receives the frames it sends (DS 8.6.4.5), which checks the SPI connection and the
settings without another node.

```rust
use core::convert::Infallible;

use embedded_hal::digital::OutputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use tcan455x::{Config, Error, Id, Mode, RxSource, Tcan455x, TxFrame, config::Operation};

const LOOPBACK: Config = Config {
    operation: Operation::InternalLoopback,
    ..Config::DEFAULT
}
.validated();

async fn self_test<SPI: SpiDevice>(
    spi: SPI,
    reset: impl OutputPin<Error = Infallible>,
    mut delay: impl DelayNs + Clone,
) -> Result<bool, Error<SPI::Error>> {
    let mut device = Tcan455x::new(spi, reset, delay.clone(), LOOPBACK);
    device.configure().await?;
    device.set_mode(Mode::Normal).await?;

    let frame = TxFrame::fd(Id::Extended(0x123_4567), &[0xA5; 64], true).unwrap();
    device.queue(&frame).await?;
    delay.delay_ms(5).await;
    let received = device.receive(RxSource::Fifo0).await?;
    Ok(received.is_some_and(|frame| frame.data() == [0xA5; 64]))
}
```

## Sleep and wake-up

In sleep mode the device loses its configuration and does not answer on SPI (DS 8.4.3). Traffic on the bus or an edge on
the WAKE pin wakes it. `service` notices this, configures the device again and reports `Event::Woken`. The device
then stays in standby until the application wants to be on the bus.

After normal mode, the registers and SPI stay on in sleep mode until the bus has been silent for about a second (DS
figure 17). `sleep` therefore resets and configures the device first, so that it sleeps at once.

While other nodes are sending, the next frame wakes the device again at once. `sleep` still returns true, and the next
call of `service` reports `Event::Woken`. For a longer sleep, the other nodes have to stop sending first.

```rust
use core::convert::Infallible;

use embedded_hal::digital::OutputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use tcan455x::{Controller, Event};

async fn sleep_until_woken(
    controller: &mut Controller<
        impl SpiDevice,
        impl OutputPin<Error = Infallible>,
        impl DelayNs,
    >,
    interrupt_asserted: &mut impl FnMut() -> bool,
    now_ms: impl Fn() -> u64,
) {
    if !controller.sleep().await {
        return; // Not configured, or it failed, which has been logged
    }
    while controller.is_asleep() {
        // Wait for nINT or 50 ms here
        controller
            .service(now_ms(), interrupt_asserted, &mut |event| {
                if let Event::Woken(source) = event {
                    log::info!("Woken by {source:?}");
                }
            })
            .await;
    }
    controller.set_bus_wanted(true).await;
}
```

INH goes off in sleep mode. If it enables the microcontroller's supply, the application stops there and starts again
after the wake-up (DS 8.3.5).

The device also goes to sleep by itself if it is not configured within about 4 minutes of being powered (DS 8.4.5). Keep
calling `service` while waiting for something else.

## Watchdog

The watchdog acts when the microcontroller stops working (DS 8.4.6.1, SLLA455). It starts at the first
`feed_watchdog`. The driver never feeds it by itself, as that would not show that the application still works.

```rust
use tcan455x::{
    Config,
    config::{Watchdog, WatchdogAction, WatchdogTimeout},
};

const CONFIG: Config = Config {
    watchdog: Some(Watchdog {
        timeout: WatchdogTimeout::S3,
        // Power-cycles whatever INH supplies
        action: WatchdogAction::PulseInhibit,
    }),
    ..Config::DEFAULT
}
.validated();

// Then regularly, well within the timeout:
// controller.feed_watchdog().await;
```

## Where the documents differ

- **Watchdog action:** the example in UG 3.1.1 uses code 2 for pulsing INH. DS table 15, SLLA455 and TI's own driver use
  1, and 2 for the output pin. The driver follows these.
- **Extended filter type 3:** UG describes it like the standard one, as disabled. In TI's driver it is a range that
  ignores the global mask, which is what `ExtendedFilter::range_unmasked` uses. Filters are disabled by their action.
- **Unread RX buffers:** according to UG 4.2.6, a new frame overwrites an unread one. According to Bosch, whose CAN
  controller is inside the TCAN4550, the unread one stays and the new one goes on to the next filters. Revision 2.1 does
  the latter. Without another filter for it, the new one is stored or rejected like any frame that matches none.
- **Delay compensation:** it is only used with a data prescaler of 1 or 2. That rule also comes from Bosch, and is not in
  TI's documents.

## Tests

The tests run on the PC against a simulated device. The snippets above are compiled as part of them. Run them with
`cargo test`.

The simulated device follows the documents above, and what was measured where the real one differs from them. A test
fails if the driver does something that they do not allow, such as writing a locked register. Where they say nothing, it
cannot show how the real device behaves. For that,
[`esp32s3/`](https://github.com/philp-avi/tcan455x/tree/main/esp32s3) in the repository tests the driver with the real
device on an ESP32-S3, and with two of them on one bus.

## Minimum supported Rust version

Rust 1.88. A higher one is a minor version change.

## License

MIT, see the file `LICENSE`.

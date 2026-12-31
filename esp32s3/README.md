# Tests on an ESP32-S3

These programs run the driver with a real TCAN4550. They are not part of the published crate. They are written for this
board, which plugs into an OBD-II port. For another one, change the [connections](#connections).

<img src="images/photo.jpg" width="400" alt="The board, with an OBD-II plug, a USB-C port, the ESP32-S3 module and the TCAN4550">

| Program | What it does |
|---|---|
| `can_test` | Tests every feature of the driver. Ends with a line that starts with `test result` |
| `can_pair` | Tests traffic between two boards that both run it. Ends with the same line |
| `can_bench` | Measures the speed and the processor load, see the [results](../BENCHMARKS.md) |
| `can_echo` | [`examples/esp32s3.rs`](../examples/esp32s3.rs): sends every received frame back with the next higher ID |

`can_test` and `can_bench` send nothing on the CAN bus, unless `can_test` is built with `CAN_TEST_BUS=1`. That adds
four tests which disturb every other node, so disconnect everything from the bus first. `can_echo` does send.

`can_test` also lets every SPI transaction fail in turn: while frames arrive, while configuring the device, and while it
falls asleep and wakes up. Building it with `CAN_TEST_LONG=1` adds the tests of the fail-safe, which take about 10
minutes. It does not test an undervoltage.

What the documents leave open, or describe differently, is tested as well, as the simulated device of the unit tests
relies on it: what happens to an unread frame in an RX buffer, when a silent bus and a memory error are reported, and
how long the device answers in sleep mode. Some of these tests fail if another node sends meanwhile.

## Two boards

`can_pair` needs two boards with CANH, CANL and GND connected, 120 ohm at both ends of the bus, and **nothing else on
it**: some of its tests hold the bus dominant or use the wrong bit rate. Run it on both, each in its own terminal, with
the ports that `espflash list-ports` shows:

```text
cargo run --release --bin can_pair -- --port COM3
cargo run --release --bin can_pair -- --port COM4
```

The order does not matter: each board waits for the other one. They start each test together, and exchange the results.
Then they change roles and repeat all tests. That takes about a minute. To run it again, restart both boards with Ctrl+R.
If one of them is restarted during the tests, the other one starts again by itself.

It tests:

- Every kind and length of frame, and arbitration between the two.
- Bit rates from 125 kbps to 1 Mbps, and up to 8 Mbps for the data.
- Nodes with other settings, nodes that only listen, and a node that joins later.
- Waking up by the bus, falling asleep during traffic, and when a silent bus is reported.
- Bus-off, and resets of one board while the other one sends.
- Two errata of the CAN controller, of which one affects this device.
- At the end, both boards sending as fast as they can. `CAN_PAIR_SECONDS=86400` when building makes that last a day
  instead of 5 seconds, with a line in the log every minute.

Both boards have the same CAN controller and the same driver, so a mistake that both make in the same way does not show.

## Running

Install the `esp` toolchain with [espup](https://github.com/esp-rs/espup), and
[espflash](https://github.com/esp-rs/espflash). Then, in this folder:

```text
cargo run --release --bin can_test
```

## Connections

They are in `src/board.rs`, and those of `can_echo` in the example itself.

| TCAN4550 | ESP32-S3 | |
|---|---|---|
| SCLK | GPIO6 | |
| SDI | GPIO5 | |
| SDO | GPIO4 | |
| nCS | GPIO3 | |
| nINT | GPIO2 | |
| RST | GPIO9 | |
| WAKE | GPIO10 | Through an inverter: low holds WAKE high. Only for `can_test` |
| GPIO1 | GPIO7 | Only for `can_test` |
| GPO2 | GPIO1 | Only for `can_test` |
| nWKRQ | GPIO8 | With the internal pull-up of the ESP32-S3. Only for `can_test` |

The device has a 40 MHz crystal and needs its VSUP supply, such as 12 V. The log goes to the USB port of the ESP32-S3
itself. GPIO12 and GPIO13 control the relay outputs of the board, and are held low.

![Schematic of the connections between the CAN bus, the TCAN4550 and the ESP32-S3](images/schematic.png)

This is only a part of the schematic. Among other things, it does not show the power supply and the connectors.

The solder jumpers JP1 and JP2, marked TERM on the board, connect 120 ohm between CANH and CANL. Close both of them for
`can_pair`. Leave them open on a bus that already has 120 ohm at both ends, such as in a vehicle.

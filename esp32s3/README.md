# Tests on an ESP32-S3

These programs run the driver with a real TCAN4550. They are not part of the published crate.

| Program | What it does |
|---|---|
| `can_test` | Tests every feature of the driver. Ends with a line that starts with `test result` |
| `can_bench` | Measures the speed and the processor load, see the [results](../BENCHMARKS.md) |
| `can_echo` | [`examples/esp32s3.rs`](../examples/esp32s3.rs): sends every received frame back with the next higher ID |

`can_test` and `can_bench` send nothing on the CAN bus, unless `can_test` is built with `CAN_TEST_BUS=1`. That adds
four tests which disturb every other node, so disconnect everything from the bus first. `can_echo` does send.

`can_test` also lets every SPI transaction fail in turn: while frames arrive, while configuring the device, and while it
falls asleep and wakes up. It does not test bus-off, an undervoltage, waking up by the bus, or traffic with another node.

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
| nWKRQ | GPIO8 | With a pull-up to VIO. Only for `can_test` |

The device has a 40 MHz crystal and needs its VSUP supply, such as 12 V. The log goes to the USB port of the ESP32-S3
itself. GPIO12 and GPIO13 are held low for other parts of the board used here.

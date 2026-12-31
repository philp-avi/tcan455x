# Changelog

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.4] - 2026-12-31

- Documentation: the driver has been tested in a vehicle, through the OBD-II port with classic CAN, and there is a
  schematic of the test board. The code has not changed.

## [0.1.3] - 2026-12-30

### Changed

- `Controller::is_on_bus` is false during bus-off, as `Sender::is_on_bus` already was. `transmit`, `queue` and
  `queue_all` of `Controller` then return `SendError::OffBus`. They used to accept frames that the recovery dropped.
- After `Tcan455x::set_config`, sending, receiving and reading TX events fail with the new `Error::NotConfigured` until
  `configure` has succeeded, and `is_configured` returns false. They used to access the wrong part of the message RAM.

### Fixed

- After a single failed SPI transaction, `Controller::service` could stop receiving, or refuse to send, for up to 250 ms.
  With a FIFO watermark, it could also leave frames or TX events in the FIFO for that long. Either could make a FIFO
  overflow. It now repeats the read at once.
- `Tcan455x::take_device_interrupts` lost the `SpiErrors` if it failed or was dropped while clearing them.
- While other nodes are sending, the next frame wakes the device as soon as it is asleep. `Tcan455x::sleep` took that for
  a failure and returned `Error::ModeRefused`. `Controller::sleep` logged an error and returned false, and there was no
  `Event::Woken`. Now both succeed, and the wake-up is reported as usual.

### Documentation

- Panics, errors, limits and side effects of the public functions.
- Examples for the main types, and an overview of them on the front page.
- The methods of the `blocking` module have a summary and a link to the async version.
- `Action::HighPriority` leaves storing the frame to the filters after it.
- What prevents normal mode, what happens to a frame if its RX buffer still has an unread one, and when `fail_safe` has
  no effect.
- Which frames are repeated although `retransmit` is off.
- What has been tested with two real devices on one bus.
- The measurements have moved from the README to `BENCHMARKS.md`.

## [0.1.2] - 2026-12-26

- Documentation: the supported devices are the TCAN4550 and the TCAN4551. The TCAN4552 and TCAN4553 are no longer listed.
  The code has not changed.

## [0.1.1] - 2026-12-26

- Documentation: other ways to write the device names, so that searches find the crate. The code has not changed.

## [0.1.0] - 2026-12-26

The first version, for the TCAN455x. Tested with the TCAN4550 only.

- `Tcan455x`, the register-level driver, with bulk transfers.
- `Controller`, which configures the device, keeps it on the bus and recovers from faults.
- `split`, for sending and receiving in different tasks.
- `blocking`, the same without async.
- The traits of `embedded-can`.
- Logging with `log` or `defmt`.

[0.1.4]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.4
[0.1.3]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.3
[0.1.2]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.2
[0.1.1]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.1
[0.1.0]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.0

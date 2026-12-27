# Changelog

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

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

[0.1.2]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.2
[0.1.1]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.1
[0.1.0]: https://github.com/philp-avi/tcan455x/releases/tag/v0.1.0

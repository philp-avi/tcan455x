//! Tests of what the datasheet and the user's guide describe, with the driver and the simulated device together. The
//! addresses and values are copied from the documents.

use std::{boxed::Box, vec, vec::Vec};

use crate::{
    Config, Error, Id, Mode, RxSource, TxFrame,
    config::{
        DataSize, Gpio1, Gpo2, Operation, Pins, RxBuffers, RxFifo, Timeout, TimeoutSource,
        Timestamps, TransmitOutput, TxBuffers, TxEvents, TxOrder, Unmatched, WakePin, Watchdog,
        WatchdogAction, WatchdogTimeout,
    },
    filter::{Action, DebugMessage, ExtendedFilter, StandardFilter},
    flags::{CanInterrupts, DeviceInterrupts, SpiErrors},
    sim::{BusFrame, Driver, Sim, on_bus},
    status::{Activity, BusError, HighPriorityStorage, PinTest, TxStatus},
};

const STANDARD: Id = Id::Standard(0x700);

fn classic(id: Id, data: &[u8]) -> TxFrame {
    TxFrame::classic(id, data).unwrap()
}

fn device_flags(tcan: &mut Driver) -> DeviceInterrupts {
    tcan.take_device_interrupts().unwrap().0
}

fn receive(tcan: &mut Driver) -> Option<Id> {
    let frame = tcan.receive(RxSource::Fifo0).unwrap();
    frame.map(|frame| frame.id)
}

/// Modes, supply and wake-up (DS 8.4).
mod modes {
    use super::*;

    /// Longer than tINACTIVE can be before the device falls asleep.
    const INACTIVE_MS: u64 = 121_000;

    /// DS 6.8 and table 15: until the change is complete, the old mode is read.
    #[test]
    fn mode_changes_are_waited_for() {
        let sim = Sim::new();
        let mut tcan = sim.driver();
        tcan.configure().unwrap();
        for (mode, time) in [(Mode::Normal, 70), (Mode::Standby, 200), (Mode::Normal, 70)] {
            let start = sim.now_us();
            tcan.set_mode(mode).unwrap();
            assert!((time..time + 100).contains(&(sim.now_us() - start)));
            assert_eq!(tcan.mode(), Ok(mode));
        }

        let modes = tcan.read_register(0x0800).unwrap();
        tcan.write_register(0x0800, modes & !0xC0 | 0x40).unwrap();
        assert_eq!(tcan.mode(), Ok(Mode::Normal));
        sim.pass_time(1);
        assert_eq!(tcan.mode(), Ok(Mode::Standby));
    }

    /// DS 8.4.6.6: it lasts for at least 300 ms, during which only sleep mode is accepted.
    #[test]
    fn thermal_shutdown_only_allows_sleep() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.set_hot(true);
        assert!(sim.interrupt_asserted());
        assert_eq!(
            device_flags(&mut tcan),
            DeviceInterrupts::THERMAL_SHUTDOWN
                | DeviceInterrupts::VTWD
                | DeviceInterrupts::GLOBAL_ERROR
        );
        assert_eq!(tcan.mode(), Ok(Mode::Standby));
        assert!(tcan.is_configured().unwrap());
        sim.pass_time(1000);
        assert_eq!(tcan.set_mode(Mode::Normal), Err(Error::ModeRefused));
        sim.set_hot(false);
        sim.pass_time(300);
        tcan.set_mode(Mode::Normal).unwrap();

        sim.set_hot(true);
        sim.set_hot(false);
        assert_eq!(tcan.set_mode(Mode::Normal), Err(Error::ModeRefused));
        tcan.sleep().unwrap();
        assert!(sim.is_asleep());
    }

    /// DS 8.4.1, 8.4.6.7.1 and 8.4.6.7.3.
    #[test]
    fn undervoltage_flag_has_to_be_cleared_before_normal_mode() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.set_bus_busy(true);
        tcan.queue(&classic(STANDARD, &[1])).unwrap();
        sim.undervoltage();
        assert!(sim.interrupt_asserted());
        sim.set_bus_busy(false);
        assert_eq!(tcan.mode(), Ok(Mode::Standby));
        assert!(tcan.is_configured().unwrap());
        assert_eq!(tcan.set_mode(Mode::Normal), Err(Error::ModeRefused));
        assert_eq!(
            device_flags(&mut tcan),
            DeviceInterrupts::UNDERVOLTAGE_VSUP
                | DeviceInterrupts::VTWD
                | DeviceInterrupts::GLOBAL_ERROR
        );
        assert!(sim.sent().is_empty());
        // The frame that was pending is sent now
        tcan.set_mode(Mode::Normal).unwrap();
        assert_eq!(sim.sent().len(), 1);
    }

    /// DS 8.4.6.7.2 and figure 23.
    #[test]
    fn low_vio_loses_the_configuration() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.set_vio_low(true);
        assert!(!tcan.is_responding().unwrap());
        sim.pass_time(50);
        sim.set_vio_low(false);
        assert!(tcan.is_responding().unwrap() && sim.interrupt_asserted());
        assert!(!tcan.is_configured().unwrap());
        assert_eq!(tcan.set_mode(Mode::Normal), Err(Error::ModeRefused));
        assert!(device_flags(&mut tcan).intersects(DeviceInterrupts::UNDERVOLTAGE_VIO));
        tcan.configure().unwrap();
        tcan.set_mode(Mode::Normal).unwrap();

        // If it stays low, the device goes to sleep and forgets the flag
        sim.set_vio_low(true);
        sim.pass_time(1000);
        sim.set_vio_low(false);
        assert!(!tcan.is_responding().unwrap());
        sim.wake(false);
        assert_eq!(
            device_flags(&mut tcan),
            DeviceInterrupts::FAULT_SLEEP
                | DeviceInterrupts::LOCAL_WAKE
                | DeviceInterrupts::WAKE_REQUEST
        );
        assert!(!tcan.is_configured().unwrap());

        // During a thermal shutdown this happens at once
        tcan.configure().unwrap();
        sim.set_hot(true);
        sim.set_vio_low(true);
        sim.pass_time(10);
        assert!(sim.is_asleep());
    }

    /// DS 8.4.5, figure 32. SWE_DIS has no effect on this.
    #[test]
    fn device_goes_to_sleep_unless_it_is_configured() {
        for wake_timeout in [true, false] {
            let sim = Sim::new();
            let mut tcan = sim.driver_with(Config {
                wake_timeout,
                ..Config::DEFAULT
            });
            assert_eq!(device_flags(&mut sim.driver()), DeviceInterrupts::POWER_ON);
            sim.power_cycle();
            sim.pass_time(INACTIVE_MS);
            assert!(!tcan.is_responding().unwrap());

            // The next wake-up tells (DS table 19, WKERR)
            sim.wake(true);
            assert_eq!(
                device_flags(&mut tcan),
                DeviceInterrupts::WAKE_ERROR
                    | DeviceInterrupts::FAULT_SLEEP
                    | DeviceInterrupts::CAN_WAKE
                    | DeviceInterrupts::WAKE_REQUEST
                    | DeviceInterrupts::GLOBAL_ERROR
            );
            tcan.configure().unwrap();
            sim.pass_time(2 * INACTIVE_MS);
            assert!(tcan.is_configured().unwrap());
        }
    }

    /// DS 8.4.2 and table 15, SWE_DIS.
    #[test]
    fn wake_up_has_to_be_handled_in_time() {
        for wake_timeout in [true, false] {
            for is_handled in [true, false] {
                let (sim, mut tcan) = on_bus(Config {
                    wake_timeout,
                    ..Config::DEFAULT
                });
                tcan.sleep().unwrap();
                sim.wake(true);
                if is_handled {
                    device_flags(&mut tcan);
                }
                sim.pass_time(INACTIVE_MS);
                assert_eq!(sim.is_asleep(), wake_timeout && !is_handled);
            }
        }
    }

    /// DS 8.4.5, figure 33. As measured, the silent flag is set once per silence, also if it is cleared.
    #[test]
    fn fail_safe_goes_to_sleep_on_a_silent_bus() {
        for fail_safe in [true, false] {
            let config = Config {
                fail_safe,
                ..Config::DEFAULT
            };
            let (sim, mut tcan) = on_bus(config);
            sim.pass_time(1000 + INACTIVE_MS);
            assert_eq!(sim.is_asleep(), fail_safe);
            if !fail_safe {
                assert_eq!(tcan.mode(), Ok(Mode::Normal));
            }

            // Not if the flag is cleared
            let (sim, mut tcan) = on_bus(config);
            sim.pass_time(1000);
            assert!(device_flags(&mut tcan).intersects(DeviceInterrupts::CAN_SILENT));
            sim.pass_time(2 * INACTIVE_MS);
            assert!(!device_flags(&mut tcan).intersects(DeviceInterrupts::CAN_SILENT));
            assert_eq!(tcan.mode(), Ok(Mode::Normal));

            // Nor if there is traffic, which starts the next silence
            for _ in 0..INACTIVE_MS / 500 {
                sim.receive(0x700, &[]);
                sim.pass_time(500);
            }
            assert_eq!(tcan.mode(), Ok(Mode::Normal));
            assert!(!device_flags(&mut tcan).intersects(DeviceInterrupts::CAN_SILENT));
            sim.pass_time(1000 + INACTIVE_MS);
            assert_eq!(sim.is_asleep(), fail_safe);
        }
    }

    /// Measured: the timer starts with normal mode, but the flag is also set if the device has left it since.
    #[test]
    fn silent_bus_is_flagged_after_normal_mode() {
        let sim = Sim::new();
        let mut tcan = sim.driver();
        tcan.configure().unwrap();
        sim.pass_time(5000);
        assert!(!device_flags(&mut tcan).intersects(DeviceInterrupts::CAN_SILENT));
        tcan.set_mode(Mode::Normal).unwrap();
        for expected in [true, false] {
            tcan.set_mode(Mode::Standby).unwrap();
            sim.pass_time(1200);
            let flags = device_flags(&mut tcan);
            assert_eq!(flags.intersects(DeviceInterrupts::CAN_SILENT), expected);
        }
    }

    /// DS figure 17: after normal mode, the registers and SPI stay on until tSILENCE has expired.
    #[test]
    fn device_answers_in_sleep_mode_until_the_bus_is_silent() {
        for normal_ms in [0, 300, 1300] {
            let (sim, mut tcan) = on_bus(Config::DEFAULT);
            sim.pass_time(normal_ms);
            let modes = tcan.read_register(0x0800).unwrap();
            tcan.write_register(0x0800, modes & !0xC0).unwrap();
            sim.pass_time(10);
            assert_eq!(sim.is_asleep(), normal_ms > 1200);
            if !sim.is_asleep() {
                assert_eq!(tcan.mode(), Ok(Mode::Sleep));
                assert!(tcan.is_configured().unwrap());
                assert_eq!(tcan.set_mode(Mode::Normal), Err(Error::ModeRefused));
                sim.pass_time(1200);
                assert!(sim.is_asleep());
            }
            assert!(!tcan.is_responding().unwrap());
        }
    }

    /// DS 8.4.3.2 and table 15, WAKE_CONFIG.
    #[test]
    fn chosen_edges_of_the_wake_pin_end_sleep() {
        for (wake, rising, falling) in [
            (WakePin::Disabled, false, false),
            (WakePin::Rising, true, false),
            (WakePin::Falling, false, true),
            (WakePin::BothEdges, true, true),
        ] {
            for (is_rising, wakes) in [(true, rising), (false, falling)] {
                let (sim, mut tcan) = on_bus(Config {
                    pins: Pins {
                        wake,
                        ..Config::DEFAULT.pins
                    },
                    ..Config::DEFAULT
                });
                tcan.sleep().unwrap();
                sim.wake_pin_edge(is_rising);
                assert_eq!(sim.is_asleep(), !wakes, "{wake:?}");
                if wakes {
                    assert_eq!(
                        device_flags(&mut tcan),
                        DeviceInterrupts::LOCAL_WAKE | DeviceInterrupts::WAKE_REQUEST
                    );
                }
                // The bus always works
                tcan.configure().unwrap();
                tcan.sleep().unwrap();
                sim.wake(true);
                assert!(tcan.is_responding().unwrap());
            }
        }
    }

    /// DS 8.4.2 and the text under table 19.
    #[test]
    fn standby_flags_only_the_first_wake_up() {
        let sim = Sim::new();
        let mut tcan = sim.driver_with(Config::DEFAULT);
        tcan.configure().unwrap();
        let wake_up = |by_bus: bool| {
            if by_bus {
                sim.receive(0x700, &[1]);
            } else {
                sim.wake_pin_edge(true);
            }
        };
        for by_bus in [true, false] {
            wake_up(by_bus);
            wake_up(!by_bus);
            let flag = if by_bus {
                DeviceInterrupts::CAN_WAKE
            } else {
                DeviceInterrupts::LOCAL_WAKE
            };
            let expected = flag | DeviceInterrupts::WAKE_REQUEST;
            assert_eq!(device_flags(&mut tcan), expected);
            wake_up(by_bus);
            wake_up(!by_bus);
            assert!(device_flags(&mut tcan).is_empty());

            // Possible again after another mode, and not in normal mode
            tcan.set_mode(Mode::Normal).unwrap();
            wake_up(false);
            assert!(device_flags(&mut tcan).is_empty());
            tcan.set_mode(Mode::Standby).unwrap();
        }
        // The frames were not received
        assert_eq!(receive(&mut tcan), None);
    }

    /// DS 8.5: the length in the header is 0 for 256 words.
    #[test]
    fn largest_transactions_are_possible() {
        let sim = Sim::new();
        let config = Config {
            tx_buffers: TxBuffers {
                dedicated: 0,
                shared: 10,
                order: TxOrder::Fifo,
                data_size: DataSize::Bytes64,
            },
            ..Config::DEFAULT
        };
        let mut tcan = sim.driver_with(config).with_buffer::<1028>();
        let bytes_before = sim.traffic().1;
        tcan.configure().unwrap();
        assert_eq!(sim.corrupted_words(), 0);
        assert!(sim.traffic().1 - bytes_before > 2 * 1028);

        // More than fit in one transaction, with every buffer size
        let frames: Vec<_> = (0..10)
            .map(|i| TxFrame::fd(STANDARD, &[i; 64], true).unwrap())
            .collect();
        let expected: Vec<_> = (0..10).map(|i| BusFrame::fd(STANDARD, &[i; 64])).collect();
        tcan.set_mode(Mode::Normal).unwrap();
        assert_eq!(tcan.queue_all(&frames), Ok(10));
        assert_eq!(sim.sent(), expected);
        let (sim, mut tcan) = on_bus(config);
        assert_eq!(tcan.queue_all(&frames), Ok(10));
        assert_eq!(sim.sent(), expected);
    }
}

/// The watchdog (DS 8.4.6.1 and table 15, UG 3).
mod watchdog {
    use super::*;

    fn config(timeout: WatchdogTimeout, action: WatchdogAction) -> Config {
        Config {
            watchdog: Some(Watchdog { timeout, action }),
            pins: Pins {
                gpo2: Gpo2::WatchdogOutput,
                ..Config::DEFAULT.pins
            },
            ..Config::DEFAULT
        }
    }

    fn has_timed_out(tcan: &mut Driver) -> bool {
        device_flags(tcan).intersects(DeviceInterrupts::WATCHDOG_TIMEOUT)
    }

    #[test]
    fn it_triggers_after_its_timeout() {
        for (timeout, ms) in [
            (WatchdogTimeout::Ms60, 60),
            (WatchdogTimeout::Ms600, 600),
            (WatchdogTimeout::S3, 3000),
            (WatchdogTimeout::S6, 6000),
        ] {
            let (sim, mut tcan) = on_bus(config(timeout, WatchdogAction::InterruptOnly));
            sim.pass_time(10_000); // It does not run until it is fed
            assert!(!has_timed_out(&mut tcan));
            for _ in 0..3 {
                tcan.feed_watchdog().unwrap();
                sim.pass_time(ms - 10);
                assert!(!sim.interrupt_asserted(), "{timeout:?}");
            }
            sim.pass_time(10);
            assert!(sim.interrupt_asserted(), "{timeout:?}");
            assert!(has_timed_out(&mut tcan));
            assert!(!sim.interrupt_asserted());

            tcan.feed_watchdog().unwrap();
            sim.pass_time(ms);
            assert!(has_timed_out(&mut tcan));
            assert_eq!(sim.watchdog_feeds(), 4);
        }
    }

    #[test]
    fn it_does_what_was_chosen() {
        for action in [
            WatchdogAction::InterruptOnly,
            WatchdogAction::PulseInhibit,
            WatchdogAction::PulseGpo2,
        ] {
            let (sim, mut tcan) = on_bus(config(WatchdogTimeout::Ms60, action));
            tcan.feed_watchdog().unwrap();
            assert!(sim.inhibit_is_high());
            assert_eq!(sim.gpo2_asserted(), Some(false));

            sim.pass_time(60);
            let is_inhibited = action == WatchdogAction::PulseInhibit;
            for _ in 0..2 {
                assert_eq!(sim.inhibit_is_high(), !is_inhibited);
                assert_eq!(sim.gpo2_asserted(), Some(!is_inhibited));
                sim.pass_time(140);
            }
            let mode = if is_inhibited {
                Mode::Standby
            } else {
                Mode::Normal
            };
            assert_eq!(tcan.mode(), Ok(mode));

            // The pulses last 300 ms, and the pin shows the interrupt until it is cleared
            sim.pass_time(20);
            assert!(sim.inhibit_is_high());
            let is_interrupt = action == WatchdogAction::InterruptOnly;
            assert_eq!(sim.gpo2_asserted(), Some(is_interrupt));
            assert!(has_timed_out(&mut tcan));
            assert_eq!(sim.gpo2_asserted(), Some(false));
        }
    }

    #[test]
    fn edges_on_gpio1_feed_it() {
        for gpio1 in [Gpio1::WatchdogInput, Gpio1::CanLine1] {
            let mut config = config(WatchdogTimeout::Ms60, WatchdogAction::InterruptOnly);
            config.pins.gpio1 = gpio1;
            let (sim, mut tcan) = on_bus(config);
            for _ in 0..5 {
                sim.toggle_gpio1();
                sim.pass_time(50);
            }
            assert!(!has_timed_out(&mut tcan));
            sim.pass_time(10);
            assert_eq!(has_timed_out(&mut tcan), gpio1 == Gpio1::WatchdogInput);
        }
    }

    #[test]
    fn it_is_off_in_sleep_mode_and_if_not_configured() {
        let (sim, mut tcan) = on_bus(config(WatchdogTimeout::Ms60, WatchdogAction::PulseInhibit));
        tcan.feed_watchdog().unwrap();
        tcan.sleep().unwrap();
        sim.pass_time(1000);
        sim.wake(true);
        assert!(!has_timed_out(&mut tcan));

        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        tcan.feed_watchdog().unwrap();
        sim.pass_time(1000);
        assert!(!has_timed_out(&mut tcan));
    }
}

/// Pins and interrupts (DS 8.3.9 to 8.3.13, tables 1, 15 and 21).
mod pins {
    use super::*;

    #[test]
    fn inhibit_and_wake_request_follow_the_mode() {
        for (inhibit, nwkrq_wake_request) in
            [(true, false), (true, true), (false, false), (false, true)]
        {
            let (sim, mut tcan) = on_bus(Config {
                pins: Pins {
                    inhibit,
                    nwkrq_wake_request,
                    ..Config::DEFAULT.pins
                },
                ..Config::DEFAULT
            });
            assert_eq!(sim.inhibit_is_high(), inhibit);
            assert_eq!(sim.wake_request_asserted(), !nwkrq_wake_request);
            tcan.sleep().unwrap();
            assert!(!sim.inhibit_is_high() && !sim.wake_request_asserted());
            assert!(!sim.interrupt_asserted());

            sim.wake(true);
            assert_eq!(sim.inhibit_is_high(), inhibit);
            assert!(sim.wake_request_asserted() && sim.interrupt_asserted());
            device_flags(&mut tcan);
            assert_eq!(sim.wake_request_asserted(), !nwkrq_wake_request);
            assert!(!sim.interrupt_asserted());
        }
    }

    /// What happens, and whether each function of a pin shows it.
    type Case<const N: usize> = (fn(&Sim, &mut Driver), [bool; N]);

    /// Receiving is on line 1, and sending on line 0.
    fn with_pins(gpio1: Gpio1, gpo2: Gpo2) -> (Sim, Driver) {
        on_bus(Config {
            interrupts: CanInterrupts::TX_COMPLETE,
            line1_interrupts: CanInterrupts::RX_FIFO0_NEW,
            pins: Pins {
                gpio1,
                gpo2,
                ..Config::DEFAULT.pins
            },
            ..Config::DEFAULT
        })
    }

    #[test]
    fn gpio1_shows_what_was_chosen() {
        const FUNCTIONS: [Gpio1; 3] = [
            Gpio1::SpiError,
            Gpio1::CanLine1,
            Gpio1::VoltageOrTemperature,
        ];
        let cases: [Case<3>; 5] = [
            (|sim, _| sim.spi_error(), [true, false, false]),
            (|sim, _| sim.receive(0x700, &[]), [false, true, false]),
            (
                |_, tcan| tcan.queue(&classic(STANDARD, &[])).map(drop).unwrap(),
                [false, false, false],
            ),
            (|sim, _| sim.undervoltage(), [false, false, true]),
            (|sim, _| sim.set_hot(true), [false, false, true]),
        ];
        for (i, gpio1) in FUNCTIONS.into_iter().enumerate() {
            let (sim, mut tcan) = with_pins(gpio1, Gpo2::Unused);
            for (event, expected) in cases {
                assert_eq!(sim.gpio1_asserted(), Some(false));
                assert!(!sim.interrupt_asserted());
                event(&sim, &mut tcan);
                assert_eq!(sim.gpio1_asserted(), Some(expected[i]), "{gpio1:?}");
                assert!(sim.interrupt_asserted()); // nINT shows all of them
                tcan.take_interrupts().unwrap();
                device_flags(&mut tcan);
            }
        }
        let (sim, _) = with_pins(Gpio1::WatchdogInput, Gpo2::Unused);
        assert_eq!(sim.gpio1_asserted(), None);
    }

    #[test]
    fn gpo2_shows_what_was_chosen() {
        const FUNCTIONS: [Gpo2; 3] = [Gpo2::Unused, Gpo2::CanLine0, Gpo2::Interrupt];
        let cases: [Case<3>; 3] = [
            (|sim, _| sim.spi_error(), [false, false, true]),
            (|sim, _| sim.receive(0x700, &[]), [false, false, true]),
            (
                |_, tcan| tcan.queue(&classic(STANDARD, &[])).map(drop).unwrap(),
                [false, true, true],
            ),
        ];
        for (i, gpo2) in FUNCTIONS.into_iter().enumerate() {
            let (sim, mut tcan) = with_pins(Gpio1::CanLine1, gpo2);
            for (event, expected) in cases {
                assert_eq!(sim.gpo2_asserted(), Some(false));
                event(&sim, &mut tcan);
                assert_eq!(sim.gpo2_asserted(), Some(expected[i]), "{gpo2:?}");
                tcan.take_interrupts().unwrap();
                device_flags(&mut tcan);
            }
        }
    }

    #[test]
    fn only_enabled_device_interrupts_assert_nint() {
        type Event = fn(&Sim, &mut Driver);
        let events: [(DeviceInterrupts, Event); 4] = [
            (DeviceInterrupts::CAN_SILENT, |sim, _| sim.pass_time(600)),
            (DeviceInterrupts::CAN_STUCK_DOMINANT, |sim, _| {
                sim.set_bus_dominant(true);
            }),
            (DeviceInterrupts::CAN_WAKE, |sim, tcan| {
                tcan.set_mode(Mode::Standby).unwrap();
                sim.receive(0x700, &[]);
            }),
            (DeviceInterrupts::LOCAL_WAKE, |sim, tcan| {
                tcan.set_mode(Mode::Standby).unwrap();
                sim.wake_pin_edge(true);
            }),
        ];
        for (flag, event) in events {
            for device_interrupts in [flag, DeviceInterrupts::NONE] {
                let (sim, mut tcan) = on_bus(Config {
                    device_interrupts,
                    ..Config::DEFAULT
                });
                assert!(!sim.interrupt_asserted());
                event(&sim, &mut tcan);
                assert_eq!(sim.interrupt_asserted(), !device_interrupts.is_empty());
                let flags = device_flags(&mut tcan);
                assert!(flags.intersects(flag));
                // The flag that sums it up
                let is_bus_error = flag.intersects(
                    DeviceInterrupts::CAN_SILENT | DeviceInterrupts::CAN_STUCK_DOMINANT,
                );
                assert_eq!(flags.intersects(DeviceInterrupts::CAN_ERROR), is_bus_error);
                assert_eq!(
                    flags.intersects(DeviceInterrupts::WAKE_REQUEST),
                    !is_bus_error
                );
            }
        }
    }

    /// SLLSEZ5D table 8-14, DS 8.6.3.1.
    #[test]
    fn masked_spi_errors_are_ignored() {
        // The simulated error is both of these
        let both = SpiErrors::NOT_BYTE_ALIGNED | SpiErrors::READ_UNDERFLOW;
        for (masked_spi_errors, is_shown) in [
            (SpiErrors::NONE, true),
            (SpiErrors::READ_UNDERFLOW, true),
            (both, false),
        ] {
            let (sim, mut tcan) = on_bus(Config {
                masked_spi_errors,
                pins: Pins {
                    gpio1: Gpio1::SpiError,
                    ..Config::DEFAULT.pins
                },
                ..Config::DEFAULT
            });
            sim.spi_error();
            assert_eq!(sim.interrupt_asserted(), is_shown);
            assert_eq!(sim.gpio1_asserted(), Some(is_shown));
            let flags = device_flags(&mut tcan);
            assert_eq!(flags.intersects(DeviceInterrupts::SPI_ERROR), is_shown);
        }
    }

    /// DS 8.4.4.
    #[test]
    fn pin_test_takes_the_pins() {
        let (sim, mut tcan) = with_pins(Gpio1::SpiError, Gpo2::Interrupt);
        for test in [PinTest::Transceiver, PinTest::Controller] {
            tcan.set_pin_test(Some(test)).unwrap();
            sim.spi_error();
            assert!(!sim.interrupt_asserted());
            assert_eq!((sim.gpio1_asserted(), sim.gpo2_asserted()), (None, None));
            tcan.set_pin_test(None).unwrap();
            assert!(sim.interrupt_asserted());
            assert_eq!(sim.gpio1_asserted(), Some(true));
            device_flags(&mut tcan);
        }
    }
}

/// Bus errors, counters and test modes (DS 8.6.4.5 to 8.6.4.18).
mod controller {
    use super::*;

    /// DS tables 38, 39 and 42.
    #[test]
    fn receive_errors_lead_to_the_passive_state() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        let mut errors = |count: usize| {
            (0..count).for_each(|_| sim.bus_error(1, false));
            let status = tcan.protocol_status().unwrap();
            let counters = tcan.error_counters().unwrap();
            assert_eq!(usize::from(counters.logged), count.min(255));
            assert_eq!(counters.receive_passive, status.error_passive);
            let flags = tcan.take_interrupts().unwrap();
            (
                counters.receive,
                status.error_warning,
                status.error_passive,
                flags,
            )
        };
        let error = CanInterrupts::PROTOCOL_ERROR_ARBITRATION;
        assert_eq!(errors(95), (95, false, false, error));
        let warning = error | CanInterrupts::ERROR_WARNING;
        assert_eq!(errors(1), (96, true, false, warning));
        assert_eq!(errors(31), (127, true, false, error));
        let passive = error | CanInterrupts::ERROR_PASSIVE;
        assert_eq!(errors(1), (127, true, true, passive));
        assert_eq!(errors(255), (127, true, true, error));
        let overflow = error | CanInterrupts::ERROR_LOG_OVERFLOW;
        assert_eq!(errors(256), (127, true, true, overflow));

        // Leaving the states is flagged too
        sim.receive(0x700, &[]);
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::ERROR_PASSIVE));
        assert!(!flags.intersects(CanInterrupts::ERROR_WARNING));
        for _ in 0..32 {
            sim.receive(0x700, &[]);
        }
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::ERROR_WARNING));
        assert_eq!(tcan.error_counters().unwrap().receive, 95);
    }

    /// Without another node there is no acknowledgement, which alone never leads to bus-off (ISO 11898-1).
    #[test]
    fn missing_acknowledgement_leads_to_the_passive_state() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.set_bus_busy(true);
        let buffer = tcan.queue(&classic(STANDARD, &[1])).unwrap();
        for attempt in 1..=40 {
            assert!(sim.start_frame());
            sim.end_frame(false);
            let status = tcan.protocol_status().unwrap();
            assert_eq!(status.last_error, BusError::Acknowledge);
            assert_eq!(status.error_warning, attempt >= 12);
            assert_eq!(status.error_passive, attempt >= 16);
            assert!(!status.bus_off);
            let transmit = tcan.error_counters().unwrap().transmit;
            assert_eq!(transmit, attempt.min(16) * 8);
            assert_eq!(tcan.tx_status(buffer), Ok(TxStatus::Pending));
        }
        assert!(sim.start_frame());
        let activity = tcan.protocol_status().unwrap().activity;
        assert_eq!(activity, Activity::Transmitting);
        sim.end_frame(true);
        assert_eq!(tcan.tx_status(buffer), Ok(TxStatus::Sent));
        assert_eq!(tcan.error_counters().unwrap().transmit, 127);
        assert!(!tcan.protocol_status().unwrap().error_passive);
    }

    /// The notes under DS table 39.
    #[test]
    fn bus_off_ends_after_129_idle_periods() {
        const INIT: u32 = 1 << 0;
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.set_bus_busy(true);
        tcan.queue(&classic(STANDARD, &[1])).unwrap();
        sim.bus_off();
        sim.set_bus_busy(false);
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::BUS_OFF));
        assert!(tcan.protocol_status().unwrap().bus_off);

        // It stays off until CCCR.INIT is cleared
        sim.pass_time(1000);
        assert!(tcan.protocol_status().unwrap().bus_off);
        let control = tcan.read_register(0x1018).unwrap();
        assert_eq!(control & INIT, INIT);
        tcan.write_register(0x1018, control & !INIT).unwrap();

        // Each period of 11 bits is counted and shown as a bit 0 error
        let start = sim.now_us();
        while sim.now_us() - start < 2700 {
            tcan.device_id().unwrap();
        }
        let status = tcan.protocol_status().unwrap();
        assert!(status.bus_off && status.last_error == BusError::Bit0);
        assert!((115..=127).contains(&tcan.error_counters().unwrap().receive));
        assert!(sim.sent().is_empty());
        while sim.now_us() - start < 2900 {
            tcan.device_id().unwrap();
        }
        assert!(!tcan.protocol_status().unwrap().bus_off);
        let counters = tcan.error_counters().unwrap();
        assert_eq!((counters.receive, counters.transmit), (0, 0));
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::BUS_OFF));
        assert_eq!(sim.sent().len(), 1);
    }

    /// DS table 39, the access types X and S.
    #[test]
    fn reading_the_protocol_status_resets_parts_of_it() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.receive_frame(&BusFrame {
            esi: true,
            ..BusFrame::fd(STANDARD, &[1])
        });
        sim.protocol_exception();
        let status = tcan.protocol_status().unwrap();
        assert!(status.received_fd && status.received_bit_rate_switched);
        assert!(status.received_error_passive && status.protocol_exception);
        // With bit rate switching, only the code of the data phase tells
        assert_eq!(status.last_data_error, BusError::None);
        assert_eq!(status.last_error, BusError::NoChange);
        assert_eq!(status.activity, Activity::Idle);

        let status = tcan.protocol_status().unwrap();
        assert!(!status.received_fd && !status.received_bit_rate_switched);
        assert!(!status.received_error_passive && !status.protocol_exception);
        assert_eq!(status.last_data_error, BusError::NoChange);

        sim.receive(0x700, &[]);
        sim.bus_error(6, true);
        let status = tcan.protocol_status().unwrap();
        assert_eq!(status.last_error, BusError::None);
        assert_eq!(status.last_data_error, BusError::Crc);
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::PROTOCOL_ERROR_DATA));
        assert!(!flags.intersects(CanInterrupts::PROTOCOL_ERROR_ARBITRATION));
    }

    /// DS table 31, FDOE.
    #[test]
    fn classic_controller_answers_fd_frames_with_an_error() {
        let (sim, mut tcan) = on_bus(Config::DEFAULT.with_bit_rates(500_000, None));
        sim.receive_frame(&BusFrame::fd(STANDARD, &[1]));
        assert_eq!(receive(&mut tcan), None);
        let status = tcan.protocol_status().unwrap();
        assert_eq!(status.last_error, BusError::Form);
        sim.receive(0x700, &[1]);
        assert_eq!(receive(&mut tcan), Some(STANDARD));
    }

    /// DS tables 29 and 31.
    #[test]
    fn operations_differ_in_what_they_send_and_receive() {
        for (operation, sends, receives, receives_own) in [
            (Operation::Normal, true, true, false),
            (Operation::ListenOnly, false, true, false),
            (Operation::Restricted, false, true, false),
            (Operation::InternalLoopback, false, false, true),
            (Operation::ExternalLoopback, true, false, true),
        ] {
            let (sim, mut tcan) = on_bus(Config {
                operation,
                ..Config::DEFAULT
            });
            sim.receive(0x123, &[]);
            let expected = receives.then_some(Id::Standard(0x123));
            assert_eq!(receive(&mut tcan), expected, "{operation:?}");
            tcan.queue(&classic(STANDARD, &[])).unwrap();
            assert_eq!(!sim.sent().is_empty(), sends, "{operation:?}");
            let expected = receives_own.then_some(STANDARD);
            assert_eq!(receive(&mut tcan), expected, "{operation:?}");
        }
    }

    /// DS table 29, TX and RX.
    #[test]
    fn output_level_can_be_held() {
        for (output, is_recessive) in [
            (TransmitOutput::SamplePoint, true),
            (TransmitOutput::Dominant, false),
            (TransmitOutput::Recessive, true),
        ] {
            let (sim, mut tcan) = on_bus(Config {
                operation: Operation::TransmitOutput(output),
                ..Config::DEFAULT
            });
            assert_eq!(tcan.is_bus_recessive(), Ok(is_recessive), "{output:?}");
            tcan.queue(&classic(STANDARD, &[])).unwrap();
            assert!(sim.sent().is_empty());
        }
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        assert_eq!(tcan.is_bus_recessive(), Ok(true));
        sim.set_bus_dominant(true);
        assert_eq!(tcan.is_bus_recessive(), Ok(false));
        sim.set_bus_dominant(false);
        assert_eq!(tcan.is_bus_recessive(), Ok(true));
    }

    /// DS tables 16, 33 and 34.
    #[test]
    fn timestamps_come_from_the_chosen_counter() {
        let timestamp = |tcan: &mut Driver| {
            let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            frame.timestamp
        };
        for timestamps in [Timestamps::BitTimes, Timestamps::Clock { prescaler: 3 }] {
            let (sim, mut tcan) = on_bus(Config {
                timestamps,
                ..Config::DEFAULT
            });
            sim.set_timestamp(0xFFFE);
            sim.receive(0x700, &[]);
            assert!(!sim.reg(0x1050) & 1 << 16 != 0);
            sim.set_timestamp(2);
            sim.receive(0x700, &[]);
            let flags = tcan.take_interrupts().unwrap();
            assert!(flags.intersects(CanInterrupts::TIMESTAMP_WRAPPED));
            assert_eq!([timestamp(&mut tcan), timestamp(&mut tcan)], [0xFFFE, 2]);
            assert_eq!(tcan.timestamp(), Ok(2));
            tcan.reset_timestamp().unwrap();
            assert_eq!(tcan.timestamp(), Ok(0));
        }
        let (sim, mut tcan) = on_bus(Config::DEFAULT);
        sim.receive(0x700, &[]);
        assert_eq!(timestamp(&mut tcan), 0);
    }

    /// DS table 35.
    #[test]
    fn timeout_follows_its_fifo() {
        for source in [
            TimeoutSource::Continuous,
            TimeoutSource::TxEvents,
            TimeoutSource::RxFifo0,
            TimeoutSource::RxFifo1,
        ] {
            let (sim, mut tcan) = on_bus(Config {
                standard_filters: const { &[StandardFilter::exact(0x101, Action::StoreInFifo1)] },
                rx_fifo1: RxFifo::new(2, DataSize::Bytes8),
                tx_events: TxEvents {
                    elements: 2,
                    watermark: 0,
                },
                timeout: Some(Timeout {
                    source,
                    period: 1000,
                }),
                ..Config::DEFAULT
            });
            let mut expires = || {
                sim.expire_timeout();
                let flags = tcan.take_interrupts().unwrap();
                let counter = tcan.timeout_counter().unwrap();
                assert_eq!(counter, if counter == 0 { 0 } else { 1000 });
                flags.intersects(CanInterrupts::TIMEOUT)
            };
            // Nothing is waiting
            assert_eq!(expires(), source == TimeoutSource::Continuous);
            sim.receive(0x100, &[]);
            assert_eq!(expires(), source == TimeoutSource::RxFifo0);
            sim.receive(0x101, &[]);
            assert_eq!(expires(), source == TimeoutSource::RxFifo1);
            tcan.queue(&classic(STANDARD, &[]).with_event(1)).unwrap();
            sim.expire_timeout();
            let flags = tcan.take_interrupts().unwrap();
            let is_from_events = source == TimeoutSource::TxEvents;
            assert_eq!(flags.intersects(CanInterrupts::TIMEOUT), is_from_events);

            // Emptying the FIFO sets the counter to its start value, and so does the driver's method
            assert_eq!(tcan.timeout_counter(), Ok(0));
            tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            tcan.receive(RxSource::Fifo1).unwrap().unwrap();
            tcan.take_tx_event().unwrap().unwrap();
            let is_continuous = source == TimeoutSource::Continuous;
            let expected = if is_continuous { 0 } else { 1000 };
            assert_eq!(tcan.timeout_counter(), Ok(expected));
            let before = sim.traffic();
            tcan.restart_timeout().unwrap();
            assert_eq!(sim.traffic() != before, is_continuous); // Otherwise it is controlled by the FIFO
            assert_eq!(tcan.timeout_counter(), Ok(1000));
        }
    }
}

/// Filters and receiving (UG 4.2.3 to 4.2.6, DS 8.6.4.23 to 8.6.4.37).
mod receiving {
    use super::*;

    fn with_standard(filters: Vec<StandardFilter>) -> (Sim, Driver) {
        on_bus(Config {
            standard_filters: Box::leak(filters.into_boxed_slice()),
            unmatched_standard: Unmatched::Reject,
            ..Config::DEFAULT
        })
    }

    fn with_extended(filters: Vec<ExtendedFilter>) -> (Sim, Driver) {
        on_bus(Config {
            extended_filters: Box::leak(filters.into_boxed_slice()),
            unmatched_extended: Unmatched::Reject,
            ..Config::DEFAULT
        })
    }

    fn is_received(sim: &Sim, tcan: &mut Driver, id: Id) -> bool {
        sim.receive_frame(&BusFrame::classic(id, &[]));
        receive(tcan) == Some(id)
    }

    /// UG table 10.
    #[test]
    fn user_guide_mask_examples_work_as_documented() {
        for (filter, mask, id, expected) in [
            (0x12F, 0x0FF, 0x11F, false),
            (0x12F, 0x0FF, 0x12F, true),
            (0x12F, 0x0EF, 0x13F, true),
            (0x000, 0x008, 0x008, false),
            (0x000, 0x008, 0x7F7, true),
        ] {
            let action = Action::StoreInFifo0;
            let (sim, mut tcan) = with_standard(vec![StandardFilter::mask(filter, mask, action)]);
            let result = is_received(&sim, &mut tcan, Id::Standard(id));
            assert_eq!(result, expected, "{id:#X}");
            let filter = ExtendedFilter::mask(filter.into(), mask.into(), action);
            let (sim, mut tcan) = with_extended(vec![filter]);
            let result = is_received(&sim, &mut tcan, Id::Extended(id.into()));
            assert_eq!(result, expected, "{id:#X}");
        }
    }

    /// UG tables 9 and 11.
    #[test]
    fn every_type_of_filter_matches_as_documented() {
        let action = Action::StoreInFifo0;
        for id in 0x0FE..=0x106 {
            for (standard, extended, expected) in [
                (
                    StandardFilter::range(0x100, 0x104, action),
                    ExtendedFilter::range(0x100, 0x104, action),
                    (0x100..=0x104).contains(&id),
                ),
                (
                    StandardFilter::range(0x100, 0x104, action),
                    ExtendedFilter::range_unmasked(0x100, 0x104, action),
                    (0x100..=0x104).contains(&id),
                ),
                (
                    StandardFilter::either(0x100, 0x104, action),
                    ExtendedFilter::either(0x100, 0x104, action),
                    id == 0x100 || id == 0x104,
                ),
                (
                    StandardFilter::exact(0x100, action),
                    ExtendedFilter::exact(0x100, action),
                    id == 0x100,
                ),
                (
                    StandardFilter::range(0x100, 0x104, Action::Disabled),
                    ExtendedFilter::range(0x100, 0x104, Action::Disabled),
                    false,
                ),
            ] {
                let (sim, mut tcan) = with_standard(vec![standard]);
                let result = is_received(&sim, &mut tcan, Id::Standard(id));
                assert_eq!(result, expected, "{standard:?}, {id:#X}");
                let (sim, mut tcan) = with_extended(vec![extended]);
                let result = is_received(&sim, &mut tcan, Id::Extended(id.into()));
                assert_eq!(result, expected, "{extended:?}, {id:#X}");
            }
        }
    }

    /// The first filter that matches decides.
    #[test]
    fn filters_apply_in_their_order() {
        let (sim, mut tcan) = with_standard(vec![
            StandardFilter::exact(0x100, Action::Disabled),
            StandardFilter::exact(0x101, Action::Reject),
            StandardFilter::range(0x100, 0x1FF, Action::StoreInFifo0),
            StandardFilter::exact(0x102, Action::Reject),
        ]);
        for (id, expected) in [
            (0x100, Some(2)),
            (0x101, None),
            (0x102, Some(2)),
            (0x200, None),
        ] {
            sim.receive(id, &[]);
            let frame = tcan.receive(RxSource::Fifo0).unwrap();
            assert_eq!(frame.and_then(|frame| frame.filter), expected, "{id:#X}");
        }
    }

    /// DS table 47, RRFS and RRFE.
    #[test]
    fn remote_frames_are_rejected_by_id_type() {
        for (standard, extended) in [(false, false), (true, false), (false, true), (true, true)] {
            let (sim, mut tcan) = on_bus(Config {
                reject_remote_standard: standard,
                reject_remote_extended: extended,
                ..Config::DEFAULT
            });
            for (id, is_rejected) in [(STANDARD, standard), (Id::Extended(0x700), extended)] {
                sim.receive_frame(&BusFrame {
                    remote: true,
                    ..BusFrame::classic(id, &[0; 2])
                });
                let expected = (!is_rejected).then_some(id);
                assert_eq!(receive(&mut tcan), expected);
                assert!(is_received(&sim, &mut tcan, id)); // A data frame
            }
        }
    }

    /// DS tables 55 and 56.
    #[test]
    fn full_fifo_loses_new_frames_or_overwrites_old_ones() {
        for overwrite in [false, true] {
            let (sim, mut tcan) = on_bus(Config {
                rx_fifo0: RxFifo {
                    overwrite,
                    ..RxFifo::new(3, DataSize::Bytes8)
                },
                ..Config::DEFAULT
            });
            for i in 0..3 {
                let status = tcan.rx_fifo_status(RxSource::Fifo0).unwrap();
                assert_eq!((status.fill_level, status.full), (i, false));
                sim.receive(0x700, &[i]);
            }
            let status = tcan.rx_fifo_status(RxSource::Fifo0).unwrap();
            assert!(status.full && !status.lost);
            assert_eq!(
                tcan.take_interrupts().unwrap(),
                CanInterrupts::RX_FIFO0_NEW | CanInterrupts::RX_FIFO0_FULL
            );

            sim.receive(0x700, &[3]);
            let status = tcan.rx_fifo_status(RxSource::Fifo0).unwrap();
            assert_eq!((status.fill_level, status.lost), (3, !overwrite));
            let flags = tcan.take_interrupts().unwrap();
            let is_lost = flags.intersects(CanInterrupts::RX_FIFO0_LOST);
            assert_eq!(is_lost, !overwrite);
            assert!(!tcan.rx_fifo_status(RxSource::Fifo0).unwrap().lost);
            let mut received = vec![];
            tcan.receive_all(RxSource::Fifo0, &mut |frame| received.push(frame.data()[0]))
                .unwrap();
            assert_eq!(received, if overwrite { [1, 2, 3] } else { [0, 1, 2] });
        }
    }

    /// DS tables 53 and 54. As measured, a frame that has not been read stays, and the next one goes on to the other
    /// filters. UG 4.2.6 says that it is overwritten.
    #[test]
    fn rx_buffers_keep_an_unread_frame() {
        let (sim, mut tcan) = on_bus(Config {
            standard_filters: const {
                &[
                    StandardFilter::to_buffer(0x100, 0),
                    StandardFilter::to_buffer(0x101, 31),
                    StandardFilter::to_buffer(0x102, 32),
                    StandardFilter::to_buffer(0x103, 63),
                ]
            },
            rx_buffers: RxBuffers {
                count: 64,
                data_size: DataSize::Bytes8,
            },
            ..Config::DEFAULT
        });
        for (id, buffer) in [(0x100, 0), (0x101, 31), (0x102, 32), (0x103, 63)] {
            assert_eq!(tcan.receive(RxSource::Buffer(buffer)), Ok(None));
            sim.receive(id, &[1; 8]);
            sim.receive(id, &[2; 5]);
            let flags = tcan.take_interrupts().unwrap();
            let expected = CanInterrupts::RX_BUFFER_NEW | CanInterrupts::RX_FIFO0_NEW;
            assert_eq!(flags, expected);
            assert_eq!(tcan.new_rx_buffers(), Ok(1 << buffer));
            let frame = tcan.receive(RxSource::Buffer(buffer)).unwrap().unwrap();
            assert_eq!((frame.id, frame.data()), (Id::Standard(id), &[1; 8][..]));
            assert_eq!(tcan.new_rx_buffers(), Ok(0));
            // No other filter matches
            let frame = tcan.receive(RxSource::Fifo0).unwrap().unwrap();
            assert_eq!((frame.filter, frame.data()), (None, &[2; 5][..]));

            sim.receive(id, &[3]);
            let frame = tcan.receive(RxSource::Buffer(buffer)).unwrap().unwrap();
            assert_eq!(frame.data(), [3]);
        }
    }

    /// DS table 49, for both lists of filters.
    #[test]
    fn high_priority_status_tells_the_filter_and_the_place() {
        let (sim, mut tcan) = on_bus(Config {
            standard_filters: const { &[StandardFilter::exact(0x100, Action::HighPriorityInFifo1)] },
            extended_filters: const {
                &[
                    ExtendedFilter::exact(1, Action::StoreInFifo0),
                    ExtendedFilter::exact(2, Action::HighPriorityInFifo0),
                    ExtendedFilter::exact(3, Action::HighPriority),
                ]
            },
            unmatched_extended: Unmatched::Reject,
            rx_fifo0: RxFifo::new(2, DataSize::Bytes8),
            rx_fifo1: RxFifo::new(1, DataSize::Bytes8),
            ..Config::DEFAULT
        });
        for (id, expected) in [
            (Id::Extended(1), None),
            (
                Id::Extended(2),
                Some((true, 1, HighPriorityStorage::Fifo0(1))),
            ),
            (Id::Extended(2), Some((true, 1, HighPriorityStorage::Lost))),
            (
                Id::Extended(3),
                Some((true, 2, HighPriorityStorage::NotInFifo)),
            ),
            (
                Id::Standard(0x100),
                Some((false, 0, HighPriorityStorage::Fifo1(0))),
            ),
        ] {
            sim.receive_frame(&BusFrame::classic(id, &[]));
            let flags = tcan.take_interrupts().unwrap();
            let is_flagged = flags.intersects(CanInterrupts::HIGH_PRIORITY);
            assert_eq!(is_flagged, expected.is_some(), "{id:?}");
            let status = tcan.high_priority_status().unwrap();
            if let Some(expected) = expected {
                let status = (status.extended_filter, status.filter, status.storage);
                assert_eq!(status, expected, "{id:?}");
            }
        }
    }

    /// DS table 60, DMS. They have no new data flag.
    #[test]
    fn debug_messages_are_counted_in_their_order() {
        let (sim, mut tcan) = on_bus(Config {
            standard_filters: const {
                &[
                    StandardFilter::to_debug_buffer(0x100, DebugMessage::A, 0),
                    StandardFilter::to_debug_buffer(0x101, DebugMessage::B, 1),
                    StandardFilter::to_debug_buffer(0x102, DebugMessage::C, 2),
                ]
            },
            rx_buffers: RxBuffers {
                count: 3,
                data_size: DataSize::Bytes8,
            },
            ..Config::DEFAULT
        });
        let mut send = |id| {
            sim.receive(id, &[1]);
            assert_eq!(tcan.new_rx_buffers(), Ok(0));
            tcan.debug_messages().unwrap()
        };
        assert_eq!(send(0x101), 0);
        assert_eq!([send(0x100), send(0x102)], [1, 0]);
        assert_eq!([send(0x100), send(0x101), send(0x102)], [1, 2, 3]);
    }
}

/// Sending (UG 4.2.8, DS 8.6.4.39 to 8.6.4.43).
mod sending {
    use super::*;

    fn with_buffers(dedicated: u8, shared: u8, order: TxOrder) -> Config {
        Config {
            tx_buffers: TxBuffers {
                dedicated,
                shared,
                order,
                data_size: DataSize::Bytes8,
            },
            tx_events: TxEvents {
                elements: 2,
                watermark: 0,
            },
            ..Config::DEFAULT
        }
    }

    fn sent_ids(sim: &Sim) -> Vec<Id> {
        sim.sent().iter().map(|frame| frame.id).collect()
    }

    /// As on the bus: the lowest ID first, and an 11-bit ID before a 29-bit one that starts with the same bits.
    #[test]
    fn queue_sends_the_lowest_id_first() {
        use Id::{Extended, Standard};
        let (sim, mut tcan) = on_bus(with_buffers(1, 5, TxOrder::Priority));
        sim.set_bus_busy(true);
        for id in [
            Extended(0x123 << 18),
            Standard(0x7FF),
            Standard(0x123),
            Extended(0),
            Standard(0),
        ] {
            tcan.queue(&classic(id, &[])).unwrap();
        }
        tcan.transmit(0, &classic(Standard(0x122), &[])).unwrap();
        sim.set_bus_busy(false);
        assert_eq!(
            sent_ids(&sim),
            [
                Standard(0),
                Extended(0),
                Standard(0x122),
                Standard(0x123),
                Extended(0x123 << 18),
                Standard(0x7FF),
            ]
        );
    }

    /// The oldest frame of the FIFO competes with the dedicated buffers.
    #[test]
    fn fifo_keeps_its_order_next_to_dedicated_buffers() {
        let (sim, mut tcan) = on_bus(with_buffers(1, 3, TxOrder::Fifo));
        sim.set_bus_busy(true);
        for id in [0x300, 0x100, 0x400] {
            tcan.queue(&classic(Id::Standard(id), &[])).unwrap();
        }
        tcan.transmit(0, &classic(Id::Standard(0x200), &[]))
            .unwrap();
        sim.set_bus_busy(false);
        assert_eq!(
            sent_ids(&sim),
            [0x200, 0x300, 0x100, 0x400].map(Id::Standard)
        );
    }

    /// DS tables 66 to 70.
    #[test]
    fn frame_on_the_bus_cannot_be_cancelled() {
        for is_acknowledged in [true, false] {
            let (sim, mut tcan) = on_bus(with_buffers(0, 2, TxOrder::Fifo));
            sim.set_bus_busy(true);
            for marker in [1, 2] {
                tcan.queue(&classic(STANDARD, &[]).with_event(marker))
                    .unwrap();
            }
            assert!(sim.start_frame());
            assert_eq!(tcan.cancel_transmissions(), Ok(false));
            assert_eq!(tcan.tx_status(0), Ok(TxStatus::Pending));
            assert_eq!(tcan.tx_status(1), Ok(TxStatus::NotSent));
            let flags = tcan.take_interrupts().unwrap();
            assert!(flags.intersects(CanInterrupts::TX_CANCELLED));

            sim.end_frame(is_acknowledged);
            assert_eq!(tcan.cancel_transmissions(), Ok(true));
            let event = tcan.take_tx_event().unwrap();
            let flags = tcan.take_interrupts().unwrap();
            assert!(flags.intersects(CanInterrupts::TX_CANCELLED));
            assert_eq!(
                flags.intersects(CanInterrupts::TX_COMPLETE),
                is_acknowledged
            );
            if is_acknowledged {
                assert_eq!(tcan.tx_status(0), Ok(TxStatus::Sent));
                let event = event.unwrap();
                assert!(event.marker == 1 && event.despite_cancellation);
            } else {
                assert_eq!(tcan.tx_status(0), Ok(TxStatus::NotSent));
                assert_eq!(event, None);
            }
            assert_eq!(sim.sent().len(), usize::from(is_acknowledged));
            // The buffers can be used again
            sim.set_bus_busy(false);
            assert_eq!(tcan.queue_all(&vec![classic(STANDARD, &[]); 2]), Ok(2));
        }
    }

    #[test]
    fn single_buffer_can_be_cancelled() {
        let (sim, mut tcan) = on_bus(with_buffers(0, 4, TxOrder::Priority));
        sim.set_bus_busy(true);
        for i in 0..4 {
            tcan.queue(&classic(Id::Standard(i), &[])).unwrap();
        }
        tcan.cancel(2).unwrap();
        sim.set_bus_busy(false);
        assert_eq!(sent_ids(&sim), [0, 1, 3].map(Id::Standard));
        assert_eq!(tcan.tx_status(2), Ok(TxStatus::NotSent));
    }

    /// DS table 31, DAR. The type of the event is as measured.
    #[test]
    fn failed_frame_is_repeated_if_configured() {
        for retransmit in [true, false] {
            let (sim, mut tcan) = on_bus(Config {
                retransmit,
                ..with_buffers(0, 1, TxOrder::Fifo)
            });
            let frame = classic(STANDARD, &[]).with_event(1);
            sim.set_bus_busy(true);
            tcan.queue(&frame).unwrap();
            assert!(sim.start_frame());
            sim.end_frame(false);
            assert_eq!(sim.start_frame(), retransmit);
            if retransmit {
                assert_eq!(tcan.tx_status(0), Ok(TxStatus::Pending));
                sim.end_frame(true);
            } else {
                assert_eq!(tcan.tx_status(0), Ok(TxStatus::NotSent));
                assert_eq!(tcan.take_tx_event(), Ok(None));
                sim.set_bus_busy(false);
                tcan.queue(&frame).unwrap();
            }
            assert_eq!(tcan.tx_status(0), Ok(TxStatus::Sent));
            assert_eq!(sim.sent().len(), 1);
            let event = tcan.take_tx_event().unwrap().unwrap();
            assert_eq!(event.despite_cancellation, !retransmit);
        }
    }

    /// DS table 42, TFE and TEF.
    #[test]
    fn empty_fifo_and_lost_events_are_flagged() {
        let (sim, mut tcan) = on_bus(with_buffers(0, 3, TxOrder::Fifo));
        sim.set_bus_busy(true);
        let frame = |marker| classic(STANDARD, &[]).with_event(marker);
        assert_eq!(tcan.queue_all(&[1, 2, 3].map(frame)), Ok(3));
        for (sent, expected) in [
            (1, CanInterrupts::TX_EVENT_NEW),
            (
                2,
                CanInterrupts::TX_EVENT_NEW | CanInterrupts::TX_EVENT_FULL,
            ),
            (
                3,
                CanInterrupts::TX_EVENT_LOST | CanInterrupts::TX_FIFO_EMPTY,
            ),
        ] {
            sim.send_frames(1);
            assert_eq!(sim.sent().len(), sent);
            let flags = tcan.take_interrupts().unwrap();
            assert_eq!(flags.without(CanInterrupts::TX_COMPLETE), expected);
        }
        let mut markers = vec![];
        tcan.take_tx_events(&mut |event| markers.push(event.marker))
            .unwrap();
        assert_eq!(markers, [1, 2]);
    }

    /// DS 8.5: also for a frame without data, two words have to be written.
    #[test]
    fn short_frames_do_not_leave_unwritten_words() {
        let config = with_buffers(1, 0, TxOrder::Fifo);
        let (sim, mut tcan) = on_bus(config);
        for word in 0..4 {
            sim.corrupt_memory(0x8000 + config.layout().tx_buffers + 4 * word);
        }
        tcan.transmit(0, &classic(STANDARD, &[])).unwrap();
        assert_eq!(tcan.tx_status(0), Ok(TxStatus::Sent));
    }

    /// DS table 18, and table 42, BEC and BEU.
    #[test]
    fn message_ram_errors_are_corrected_or_stop_the_controller() {
        let config = with_buffers(1, 0, TxOrder::Fifo);
        let (sim, mut tcan) = on_bus(config);
        tcan.force_ecc_error(Some(38)).unwrap();
        tcan.transmit(0, &classic(STANDARD, &[1, 2, 3])).unwrap();
        assert_eq!(sim.sent()[0].data, [1, 2, 3]);
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::RAM_ERROR_CORRECTED));
        assert!(!flags.intersects(CanInterrupts::RAM_ERROR_UNCORRECTED));
        tcan.force_ecc_error(None).unwrap();

        sim.set_bus_busy(true);
        tcan.transmit(0, &classic(STANDARD, &[])).unwrap();
        sim.corrupt_memory(0x8000 + config.layout().tx_buffers);
        sim.set_bus_busy(false);
        assert_eq!(sim.sent().len(), 1);
        assert_eq!(tcan.tx_status(0), Ok(TxStatus::Pending));
        assert_eq!(tcan.read_register(0x1018).unwrap() & 1, 1); // CCCR.INIT
        let flags = tcan.take_interrupts().unwrap();
        assert!(flags.intersects(CanInterrupts::RAM_ERROR_UNCORRECTED));
        let flags = device_flags(&mut tcan);
        assert!(flags.intersects(DeviceInterrupts::RAM_ERROR_UNCORRECTED));
        assert!(flags.intersects(DeviceInterrupts::VTWD));
    }
}

/// The examples of UG 4.3, down to the addresses and words.
mod user_guide {
    use super::*;

    const ID: Id = Id::Extended(0x1234_5678);
    const DATA: [u8; 7] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
    const TX_ELEMENT: [u32; 4] = [0x5234_5678, 0x01B7_0000, 0x4433_2211, 0x0077_6655];
    /// Tables 18 and 19 have the second word of the sent frame here as well. Its bit 23 requests an event, but is
    /// reserved in a received frame (UG table 13).
    const RX_ELEMENT: [u32; 4] = [0x5234_5678, 0x0137_0000, 0x4433_2211, 0x0077_6655];

    /// The memory of UG 4.2.2, tables 5 to 7. The examples give filter 1 for the frame, so there are two for 29-bit IDs
    /// instead of one for them and two for 11-bit IDs, which take the same space.
    const CONFIG: Config = Config {
        extended_filters: &[
            ExtendedFilter::exact(1, Action::Reject),
            ExtendedFilter::exact(0x1234_5678, Action::StoreInFifo1),
        ],
        rx_fifo0: RxFifo::new(4, DataSize::Bytes48),
        rx_fifo1: RxFifo::new(5, DataSize::Bytes64),
        tx_events: TxEvents {
            elements: 3,
            watermark: 0,
        },
        tx_buffers: TxBuffers {
            dedicated: 0,
            shared: 10,
            order: TxOrder::Fifo,
            data_size: DataSize::Bytes64,
        },
        ..Config::DEFAULT
    }
    .validated();

    /// Without the last byte, which the frame does not have.
    fn words(sim: &Sim, address: u16) -> [u32; 4] {
        let mut words = [0, 4, 8, 12].map(|offset| sim.reg(address + offset));
        words[3] &= 0x00FF_FFFF;
        words
    }

    /// UG 4.3.1, tables 16 and 17. The guide calculates the address from the wrong start 0x8264: its own tables 6 and 7
    /// give 0x8270, so buffer 3 is at 0x8348 and not at 0x833C.
    #[test]
    fn frame_is_sent_as_documented() {
        let (sim, mut tcan) = on_bus(CONFIG);
        for _ in 0..3 {
            tcan.queue(&classic(STANDARD, &[])).unwrap();
        }
        assert_eq!(sim.reg(0x10C4), 0x0003_030A); // TXFQS
        let frame = TxFrame::fd(ID, &DATA, true).unwrap().with_event(1);
        assert_eq!(tcan.queue(&frame), Ok(3));
        assert_eq!(words(&sim, 0x8348), TX_ELEMENT);
        assert_eq!(sim.reg(0x10D8) & 1 << 3, 1 << 3); // TXBTO
        assert_eq!(sim.sent()[3], BusFrame::fd(ID, &DATA));
        let event = tcan.take_tx_event().unwrap().unwrap();
        assert_eq!((event.id, event.marker, event.length), (ID, 1, 7));
    }

    /// UG 4.3.2, table 18.
    #[test]
    fn frame_is_received_from_a_fifo_as_documented() {
        let (sim, mut tcan) = on_bus(CONFIG);
        let frame = BusFrame::fd(ID, &DATA);
        for _ in 0..3 {
            sim.receive_frame(&frame);
            tcan.receive(RxSource::Fifo1).unwrap().unwrap();
        }
        tcan.take_interrupts().unwrap();
        device_flags(&mut tcan);

        sim.receive_frame(&frame);
        assert_eq!(sim.reg(0x0820), 0x8000_0082);
        assert_eq!(sim.reg(0x1050), 0x0000_0010); // IR
        assert_eq!(sim.reg(0x10B4), 0x0004_0301); // RXF1S
        assert_eq!(words(&sim, 0x81C8), RX_ELEMENT);

        let flags = tcan.take_interrupts().unwrap();
        assert_eq!(flags, CanInterrupts::RX_FIFO1_NEW);
        let frame = tcan.receive(RxSource::Fifo1).unwrap().unwrap();
        assert_eq!((frame.id, frame.data()), (ID, &DATA[..]));
        assert_eq!(frame.filter, Some(1));
        assert_eq!(sim.reg(0x10B4), 0x0004_0400); // Released
    }

    /// UG 4.3.3, table 19: 5 buffers with 32 bytes, starting at 0x8100.
    #[test]
    fn frame_is_received_from_a_buffer_as_documented() {
        let (sim, mut tcan) = on_bus(Config {
            extended_filters: const {
                &[
                    ExtendedFilter::exact(1, Action::Reject),
                    ExtendedFilter::to_buffer(0x1234_5678, 2),
                ]
            },
            rx_fifo0: RxFifo::new(15, DataSize::Bytes8),
            rx_buffers: RxBuffers {
                count: 5,
                data_size: DataSize::Bytes32,
            },
            ..Config::DEFAULT
        });
        assert_eq!(sim.reg(0x10AC), 0x0100); // RXBC
        sim.receive_frame(&BusFrame::fd(ID, &DATA));
        assert_eq!(sim.reg(0x0820), 0x8000_0082);
        assert_eq!(sim.reg(0x1050), 0x0008_0000); // IR
        assert_eq!(sim.reg(0x1098), 0x0000_0004); // NDAT1
        assert_eq!(words(&sim, 0x8150), RX_ELEMENT);
        let frame = tcan.receive(RxSource::Buffer(2)).unwrap().unwrap();
        assert_eq!((frame.id, frame.data()), (ID, &DATA[..]));
        assert_eq!(sim.reg(0x1098), 0);
    }
}

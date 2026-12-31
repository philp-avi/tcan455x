//! Sets of interrupt and error flags.

use core::{fmt, ops::BitOr};

macro_rules! flags {
    ($(#[$doc:meta])* $name:ident { $($(#[$flag_doc:meta])* $flag:ident = $bit:literal,)* }) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Default, PartialEq, Eq)]
        pub struct $name(u32);

        impl $name {
            $($(#[$flag_doc])* pub const $flag: Self = Self(1 << $bit);)*

            /// No flags.
            pub const NONE: Self = Self(0);

            const NAMES: &[(&str, Self)] = &[$((stringify!($flag), Self::$flag)),*];

            /// From register bits.
            pub const fn from_bits(bits: u32) -> Self {
                Self(bits)
            }

            /// The register bits.
            pub const fn bits(self) -> u32 {
                self.0
            }

            /// Whether no flag is set.
            pub const fn is_empty(self) -> bool {
                self.0 == 0
            }

            /// Whether any of the given flags is set.
            pub const fn intersects(self, other: Self) -> bool {
                self.0 & other.0 != 0
            }

            /// Same as `|`, but usable in a `const`.
            pub const fn union(self, other: Self) -> Self {
                Self(self.0 | other.0)
            }

            /// The flags that are in both sets.
            pub const fn intersection(self, other: Self) -> Self {
                Self(self.0 & other.0)
            }

            /// The flags that are not in the other set.
            pub const fn without(self, other: Self) -> Self {
                Self(self.0 & !other.0)
            }
        }

        impl BitOr for $name {
            type Output = Self;

            fn bitor(self, other: Self) -> Self {
                self.union(other)
            }
        }

        /// The names of the set flags.
        #[cfg(feature = "defmt")]
        impl defmt::Format for $name {
            fn format(&self, f: defmt::Formatter<'_>) {
                let mut separator = "";
                for (name, flag) in Self::NAMES {
                    if self.intersects(*flag) {
                        defmt::write!(f, "{=str}{=str}", separator, *name);
                        separator = " | ";
                    }
                }
                if separator.is_empty() {
                    defmt::write!(f, "NONE");
                }
            }
        }

        /// The names of the set flags.
        impl fmt::Debug for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                let mut separator = "";
                for (name, flag) in Self::NAMES {
                    if self.intersects(*flag) {
                        write!(f, "{separator}{name}")?;
                        separator = " | ";
                    }
                }
                if separator.is_empty() {
                    write!(f, "NONE")?;
                }
                Ok(())
            }
        }
    };
}

flags! {
    /// Interrupts of the CAN controller (IR, IE and ILS registers, DS 8.6.4.18).
    CanInterrupts {
        /// A frame was stored in RX FIFO 0.
        RX_FIFO0_NEW = 0,
        /// RX FIFO 0 reached its watermark.
        RX_FIFO0_WATERMARK = 1,
        /// RX FIFO 0 is full.
        RX_FIFO0_FULL = 2,
        /// A frame was lost because RX FIFO 0 was full.
        RX_FIFO0_LOST = 3,
        /// A frame was stored in RX FIFO 1.
        RX_FIFO1_NEW = 4,
        /// RX FIFO 1 reached its watermark.
        RX_FIFO1_WATERMARK = 5,
        /// RX FIFO 1 is full.
        RX_FIFO1_FULL = 6,
        /// A frame was lost because RX FIFO 1 was full.
        RX_FIFO1_LOST = 7,
        /// A frame matched a high priority filter.
        HIGH_PRIORITY = 8,
        /// A frame was sent.
        TX_COMPLETE = 9,
        /// The cancellation of a frame is finished.
        TX_CANCELLED = 10,
        /// The shared TX buffers are empty.
        TX_FIFO_EMPTY = 11,
        /// An event was stored in the TX event FIFO.
        TX_EVENT_NEW = 12,
        /// The TX event FIFO reached its watermark.
        TX_EVENT_WATERMARK = 13,
        /// The TX event FIFO is full.
        TX_EVENT_FULL = 14,
        /// An event was lost because the TX event FIFO was full.
        TX_EVENT_LOST = 15,
        /// The timestamp counter started again from 0.
        TIMESTAMP_WRAPPED = 16,
        /// The controller could not access the message RAM in time.
        RAM_ACCESS_FAILURE = 17,
        /// The timeout counter reached 0.
        TIMEOUT = 18,
        /// A frame was stored in an RX buffer.
        RX_BUFFER_NEW = 19,
        /// A bit error in the message RAM was corrected.
        RAM_ERROR_CORRECTED = 20,
        /// The message RAM has an error that cannot be corrected.
        RAM_ERROR_UNCORRECTED = 21,
        /// The counter of logged errors overflowed.
        ERROR_LOG_OVERFLOW = 22,
        /// The error passive state changed: it was entered or left.
        ERROR_PASSIVE = 23,
        /// The error warning state changed: it was entered or left.
        ERROR_WARNING = 24,
        /// The bus-off state changed: it was entered or left.
        BUS_OFF = 25,
        /// The message RAM did not answer in time.
        RAM_WATCHDOG = 26,
        /// There was a bus error at the nominal bit rate.
        PROTOCOL_ERROR_ARBITRATION = 27,
        /// There was a bus error at the data bit rate.
        PROTOCOL_ERROR_DATA = 28,
        /// A reserved register address was accessed.
        RESERVED_ADDRESS = 29,
    }
}

flags! {
    /// Interrupts of the device (0x0820 and 0x0830 registers, DS 8.6.3).
    DeviceInterrupts {
        /// Any of the voltage, temperature, watchdog and ECC flags.
        VTWD = 0,
        /// Any enabled interrupt of the CAN controller.
        CAN_CONTROLLER = 1,
        /// There was an SPI error, see [`SpiErrors`].
        SPI_ERROR = 3,
        /// Any of `CAN_SILENT` and `CAN_STUCK_DOMINANT`.
        CAN_ERROR = 5,
        /// Any of `CAN_WAKE`, `LOCAL_WAKE` and `WAKE_ERROR`.
        WAKE_REQUEST = 6,
        /// Any of the faults.
        GLOBAL_ERROR = 7,
        /// The bus stays dominant.
        CAN_STUCK_DOMINANT = 8,
        /// There has been no traffic on the bus for a while.
        CAN_SILENT = 10,
        /// The device went back to sleep because the wake-up was not handled in time.
        WAKE_ERROR = 13,
        /// Woken by the WAKE pin.
        LOCAL_WAKE = 14,
        /// Woken by a wake-up pattern on the bus.
        CAN_WAKE = 15,
        /// The message RAM has an error that cannot be corrected.
        RAM_ERROR_UNCORRECTED = 16,
        /// The watchdog was not fed in time.
        WATCHDOG_TIMEOUT = 18,
        /// The device is too hot and switched its transceiver off.
        THERMAL_SHUTDOWN = 19,
        /// The device was powered on.
        POWER_ON = 20,
        /// The voltage on VIO is too low.
        UNDERVOLTAGE_VIO = 21,
        /// Undervoltage on VSUP or VCCOUT.
        UNDERVOLTAGE_VSUP = 22,
        /// A fault put the device in sleep mode.
        FAULT_SLEEP = 23,
        /// Not an interrupt: the bus has been seen working since entering normal mode.
        CAN_BUS_NORMAL = 31,
    }
}

impl DeviceInterrupts {
    /// The interrupts that can be enabled or masked. The others always assert nINT (DS Table 21).
    pub const MASKABLE: Self = Self::UNDERVOLTAGE_VSUP
        .union(Self::UNDERVOLTAGE_VIO)
        .union(Self::THERMAL_SHUTDOWN)
        .union(Self::RAM_ERROR_UNCORRECTED)
        .union(Self::CAN_WAKE)
        .union(Self::LOCAL_WAKE)
        .union(Self::CAN_SILENT)
        .union(Self::CAN_STUCK_DOMINANT);
}

flags! {
    /// SPI errors (0x000C register, DS 8.6.1.4).
    SpiErrors {
        /// A read ended before all of its data was transferred.
        READ_UNDERFLOW = 16,
        /// A read continued after all of its data was transferred.
        READ_OVERFLOW = 17,
        /// A write ended before all of its data was transferred.
        WRITE_UNDERFLOW = 18,
        /// A write continued after all of its data was transferred.
        WRITE_OVERFLOW = 19,
        /// The opcode is unknown.
        INVALID_COMMAND = 20,
        /// A transaction did not end after a whole byte.
        NOT_BYTE_ALIGNED = 21,
        /// The internal write FIFO overflowed.
        WRITE_FIFO_OVERFLOW = 24,
        /// The internal read FIFO was empty for the first word.
        READ_FIFO_EMPTY = 25,
        /// The internal read FIFO was empty for a later word.
        READ_FIFO_UNDERFLOW = 26,
        /// Something was written to the internal error log.
        INTERNAL_LOG_WRITE = 27,
        /// An internal write failed.
        INTERNAL_WRITE = 28,
        /// An internal read failed.
        INTERNAL_READ = 29,
    }
}

impl SpiErrors {
    pub(crate) const ALL: Self = Self(0x3F3F_0000);
}

#[cfg(test)]
mod tests {
    use std::format;

    use super::*;

    #[test]
    fn names_of_the_set_flags_are_shown() {
        let flags = CanInterrupts::BUS_OFF | CanInterrupts::RX_FIFO0_NEW;
        assert_eq!(format!("{flags:?}"), "RX_FIFO0_NEW | BUS_OFF");
        let flags = flags.without(CanInterrupts::BUS_OFF);
        assert_eq!(format!("{flags:?}"), "RX_FIFO0_NEW");
        assert_eq!(format!("{:?}", DeviceInterrupts::NONE), "NONE");
        assert_eq!(format!("{:?}", SpiErrors::INTERNAL_READ), "INTERNAL_READ");
    }

    /// DS table 42, and 43 to 45 for enabling them and choosing the line.
    #[test]
    fn can_interrupts_are_those_of_the_datasheet() {
        let expected = [
            ("RF0N", 0, CanInterrupts::RX_FIFO0_NEW),
            ("RF0W", 1, CanInterrupts::RX_FIFO0_WATERMARK),
            ("RF0F", 2, CanInterrupts::RX_FIFO0_FULL),
            ("RF0L", 3, CanInterrupts::RX_FIFO0_LOST),
            ("RF1N", 4, CanInterrupts::RX_FIFO1_NEW),
            ("RF1W", 5, CanInterrupts::RX_FIFO1_WATERMARK),
            ("RF1F", 6, CanInterrupts::RX_FIFO1_FULL),
            ("RF1L", 7, CanInterrupts::RX_FIFO1_LOST),
            ("HPM", 8, CanInterrupts::HIGH_PRIORITY),
            ("TC", 9, CanInterrupts::TX_COMPLETE),
            ("TCF", 10, CanInterrupts::TX_CANCELLED),
            ("TFE", 11, CanInterrupts::TX_FIFO_EMPTY),
            ("TEFN", 12, CanInterrupts::TX_EVENT_NEW),
            ("TEFW", 13, CanInterrupts::TX_EVENT_WATERMARK),
            ("TEFF", 14, CanInterrupts::TX_EVENT_FULL),
            ("TEFL", 15, CanInterrupts::TX_EVENT_LOST),
            ("TSW", 16, CanInterrupts::TIMESTAMP_WRAPPED),
            ("MRAF", 17, CanInterrupts::RAM_ACCESS_FAILURE),
            ("TOO", 18, CanInterrupts::TIMEOUT),
            ("DRX", 19, CanInterrupts::RX_BUFFER_NEW),
            ("BEC", 20, CanInterrupts::RAM_ERROR_CORRECTED),
            ("BEU", 21, CanInterrupts::RAM_ERROR_UNCORRECTED),
            ("ELO", 22, CanInterrupts::ERROR_LOG_OVERFLOW),
            ("EP", 23, CanInterrupts::ERROR_PASSIVE),
            ("EW", 24, CanInterrupts::ERROR_WARNING),
            ("BO", 25, CanInterrupts::BUS_OFF),
            ("WDI", 26, CanInterrupts::RAM_WATCHDOG),
            ("PEA", 27, CanInterrupts::PROTOCOL_ERROR_ARBITRATION),
            ("PED", 28, CanInterrupts::PROTOCOL_ERROR_DATA),
            ("ARA", 29, CanInterrupts::RESERVED_ADDRESS),
        ];
        for (symbol, bit, flag) in expected {
            assert_eq!(flag.bits(), 1 << bit, "{symbol}");
        }
        assert_eq!(CanInterrupts::NAMES.len(), expected.len());
    }

    /// DS tables 19 and 21.
    #[test]
    fn device_interrupts_are_those_of_the_datasheet() {
        let expected = [
            ("VTWD", 0, DeviceInterrupts::VTWD),
            ("M_CAN_INT", 1, DeviceInterrupts::CAN_CONTROLLER),
            ("SPIERR", 3, DeviceInterrupts::SPI_ERROR),
            ("CANERR", 5, DeviceInterrupts::CAN_ERROR),
            ("WKRQ", 6, DeviceInterrupts::WAKE_REQUEST),
            ("GLOBALERR", 7, DeviceInterrupts::GLOBAL_ERROR),
            ("CANDOM", 8, DeviceInterrupts::CAN_STUCK_DOMINANT),
            ("CANSLNT", 10, DeviceInterrupts::CAN_SILENT),
            ("WKERR", 13, DeviceInterrupts::WAKE_ERROR),
            ("LWU", 14, DeviceInterrupts::LOCAL_WAKE),
            ("CANINT", 15, DeviceInterrupts::CAN_WAKE),
            ("ECCERR", 16, DeviceInterrupts::RAM_ERROR_UNCORRECTED),
            ("WDTO", 18, DeviceInterrupts::WATCHDOG_TIMEOUT),
            ("TSD", 19, DeviceInterrupts::THERMAL_SHUTDOWN),
            ("PWRON", 20, DeviceInterrupts::POWER_ON),
            ("UVIO", 21, DeviceInterrupts::UNDERVOLTAGE_VIO),
            ("UVSUP", 22, DeviceInterrupts::UNDERVOLTAGE_VSUP),
            ("SMS", 23, DeviceInterrupts::FAULT_SLEEP),
            ("CANBUSNOM", 31, DeviceInterrupts::CAN_BUS_NORMAL),
        ];
        for (symbol, bit, flag) in expected {
            assert_eq!(flag.bits(), 1 << bit, "{symbol}");
        }
        assert_eq!(DeviceInterrupts::NAMES.len(), expected.len());
        // UVSUP, UVIO, TSD, ECCERR, CANINT, LWU, CANSLNT and CANDOM
        assert_eq!(DeviceInterrupts::MASKABLE.bits(), 0x0069_C500);
    }

    /// DS table 13.
    #[test]
    fn spi_errors_are_those_of_the_datasheet() {
        let expected = [
            ("Read_underflow", 16, SpiErrors::READ_UNDERFLOW),
            ("Read_overflow", 17, SpiErrors::READ_OVERFLOW),
            ("Write_underflow", 18, SpiErrors::WRITE_UNDERFLOW),
            ("Write_overflow", 19, SpiErrors::WRITE_OVERFLOW),
            ("Invalid_command", 20, SpiErrors::INVALID_COMMAND),
            ("SPI_end_error", 21, SpiErrors::NOT_BYTE_ALIGNED),
            ("Write_fifo_overflow", 24, SpiErrors::WRITE_FIFO_OVERFLOW),
            ("Read_fifo_empty", 25, SpiErrors::READ_FIFO_EMPTY),
            ("Read_fifo_underflow", 26, SpiErrors::READ_FIFO_UNDERFLOW),
            ("Internal_error_log", 27, SpiErrors::INTERNAL_LOG_WRITE),
            ("Internal_write_error", 28, SpiErrors::INTERNAL_WRITE),
            ("Internal_read_error", 29, SpiErrors::INTERNAL_READ),
        ];
        let mut all = 0;
        for (symbol, bit, flag) in expected {
            assert_eq!(flag.bits(), 1 << bit, "{symbol}");
            all |= flag.bits();
        }
        assert_eq!(SpiErrors::ALL.bits(), all);
        assert_eq!(SpiErrors::NAMES.len(), expected.len());
    }

    #[test]
    fn sets_can_be_combined() {
        let (new, full) = (CanInterrupts::RX_FIFO0_NEW, CanInterrupts::RX_FIFO0_FULL);
        let both = new | full;
        assert_eq!(both, new.union(full));
        assert_eq!(both.bits(), 0b101);
        assert_eq!(CanInterrupts::from_bits(0b101), both);
        assert!(both.intersects(new) && !new.intersects(full));
        assert_eq!(both.intersection(full), full);
        assert_eq!(both.without(full), new);
        assert!(new.without(both).is_empty() && !both.is_empty());
    }
}

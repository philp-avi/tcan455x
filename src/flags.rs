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
}

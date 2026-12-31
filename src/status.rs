//! Decoded status registers.

use crate::regs;

/// The type of a bus error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusError {
    /// The last frame was fine.
    None,
    /// More than 5 equal bits in a row.
    Stuff,
    /// A part of the frame with a fixed format had an invalid bit.
    Form,
    /// No other node acknowledged the sent frame.
    Acknowledge,
    /// Sent a recessive bit but read a dominant one.
    Bit1,
    /// Sent a dominant bit but read a recessive one.
    Bit0,
    /// The checksum was wrong.
    Crc,
    /// Nothing happened since the last read.
    NoChange,
}

impl BusError {
    fn decode(code: u32) -> Self {
        match code & 7 {
            0 => Self::None,
            1 => Self::Stuff,
            2 => Self::Form,
            3 => Self::Acknowledge,
            4 => Self::Bit1,
            5 => Self::Bit0,
            6 => Self::Crc,
            _ => Self::NoChange,
        }
    }
}

/// What the CAN controller is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Activity {
    /// It waits for the bus to be idle, for example after it was started.
    Synchronizing,
    /// It is neither sending nor receiving.
    Idle,
    /// It receives a frame.
    Receiving,
    /// It sends a frame.
    Transmitting,
}

/// The protocol status register (PSR). Reading it resets the errors and the `received` and `exception` fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ProtocolStatus {
    /// The last error in a classic frame or the arbitration phase.
    pub last_error: BusError,
    /// The last error in the data phase of a CAN FD frame with bit rate switching.
    pub last_data_error: BusError,
    /// What the CAN controller is doing.
    pub activity: Activity,
    /// An error counter reached 128, so the controller may no longer send active error frames.
    pub error_passive: bool,
    /// An error counter reached 96.
    pub error_warning: bool,
    /// The transmit error counter exceeded 255, so the controller left the bus.
    pub bus_off: bool,
    /// A CAN FD frame was received, whether or not a filter accepted it.
    pub received_fd: bool,
    /// The data of a CAN FD frame was received at the data bit rate.
    pub received_bit_rate_switched: bool,
    /// The last received CAN FD frame was from an error passive node.
    pub received_error_passive: bool,
    /// A frame of a later protocol was seen.
    pub protocol_exception: bool,
    /// Position of the second sample point, in clock periods.
    pub delay_compensation: u8,
}

impl ProtocolStatus {
    pub(crate) fn decode(value: u32) -> Self {
        let bit = |n: u32| value & 1 << n != 0;
        Self {
            last_error: BusError::decode(value),
            last_data_error: BusError::decode(value >> 8),
            activity: match value >> 3 & 0b11 {
                0 => Activity::Synchronizing,
                1 => Activity::Idle,
                2 => Activity::Receiving,
                _ => Activity::Transmitting,
            },
            error_passive: bit(5),
            error_warning: bit(6),
            bus_off: bit(7),
            received_error_passive: bit(11),
            received_bit_rate_switched: bit(12),
            received_fd: bit(13),
            protocol_exception: bit(14),
            delay_compensation: (value >> 16 & 0x7F) as u8,
        }
    }
}

/// The error counter register (ECR). Reading it resets `logged`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ErrorCounters {
    /// The transmit error counter.
    pub transmit: u8,
    /// Up to 127, see `receive_passive`.
    pub receive: u8,
    /// The receive error counter reached 128, the error passive level.
    pub receive_passive: bool,
    /// Errors since the last read, at most 255.
    pub logged: u8,
}

impl ErrorCounters {
    pub(crate) fn decode(value: u32) -> Self {
        Self {
            transmit: value as u8,
            receive: (value >> 8 & 0x7F) as u8,
            receive_passive: value & 1 << 15 != 0,
            logged: (value >> 16) as u8,
        }
    }
}

/// The last frame that matched a high priority filter (HPMS).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HighPriorityStatus {
    /// The filter is in the list for 29-bit IDs.
    pub extended_filter: bool,
    /// The index of the filter in its list.
    pub filter: u8,
    /// Where the frame was stored.
    pub storage: HighPriorityStorage,
}

/// Where a high priority frame was stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum HighPriorityStorage {
    /// Not in a FIFO.
    NotInFifo,
    /// In none, as the FIFO was full.
    Lost,
    /// Index of the element in RX FIFO 0.
    Fifo0(u8),
    /// Index of the element in RX FIFO 1.
    Fifo1(u8),
}

impl HighPriorityStatus {
    pub(crate) fn decode(value: u32) -> Self {
        let index = (value & 0x3F) as u8;
        Self {
            extended_filter: value & 1 << 15 != 0,
            filter: (value >> 8 & 0x7F) as u8,
            storage: match value >> 6 & 0b11 {
                0 => HighPriorityStorage::NotInFifo,
                1 => HighPriorityStorage::Lost,
                2 => HighPriorityStorage::Fifo0(index),
                _ => HighPriorityStorage::Fifo1(index),
            },
        }
    }
}

/// The last request of a TX buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxStatus {
    /// Nothing was requested since the configuration.
    Unused,
    /// Waiting to be sent.
    Pending,
    /// Sent, possibly after its cancellation was requested.
    Sent,
    /// Not sent: cancelled, or failed without automatic retransmission.
    NotSent,
}

/// Fill state of an RX or TX event FIFO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FifoStatus {
    /// The number of elements in use.
    pub fill_level: u8,
    /// All elements are in use.
    pub full: bool,
    /// An element was lost since the lost interrupt was last cleared.
    pub lost: bool,
}

impl FifoStatus {
    pub(crate) fn decode(value: u32) -> Self {
        Self {
            fill_level: (value & 0x7F) as u8,
            full: value & 1 << 24 != 0,
            lost: value & 1 << 25 != 0,
        }
    }
}

/// How many of the debug messages A, B and C have been received in order (RXF1S).
pub(crate) fn debug_messages(rxf1s: u32) -> u8 {
    (rxf1s >> 30) as u8
}

/// Chip and CAN core versions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Revision {
    /// The version of the SPI interface.
    pub spi: u8,
    /// The major version of the chip.
    pub major: u8,
    /// The minor version of the chip.
    pub minor: u8,
    /// The CAN core release register (CREL), coded in decimal digits: release, step, substep, year, month, day.
    pub core: u32,
}

impl Revision {
    pub(crate) fn decode(revision: u32, core: u32) -> Self {
        let [spi, _, major, minor] = revision.to_be_bytes();
        Self {
            spi,
            major,
            minor,
            core,
        }
    }
}

/// Which internal signals the pin test mode connects to GPIO1 and GPO2 (DS 8.4.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PinTest {
    /// GPIO1 drives the transceiver, GPO2 shows what it receives, and nINT is an input: high for normal mode.
    Transceiver,
    /// GPIO1 drives the CAN controller's input and GPO2 shows its output.
    Controller,
}

impl PinTest {
    pub(crate) fn bits(self) -> u32 {
        match self {
            Self::Transceiver => regs::modes::TEST_MODE,
            Self::Controller => regs::modes::TEST_MODE | regs::modes::TEST_CONTROLLER,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protocol_status_is_decoded() {
        let status = ProtocolStatus::decode(0x0000_0707); // The reset value
        assert_eq!(status.last_error, BusError::NoChange);
        assert_eq!(status.last_data_error, BusError::NoChange);
        assert_eq!(status.activity, Activity::Synchronizing);
        assert!(!status.bus_off && !status.error_passive && !status.error_warning);

        let status = ProtocolStatus::decode(0x0012_2EB3);
        assert_eq!(status.last_error, BusError::Acknowledge);
        assert_eq!(status.last_data_error, BusError::Crc);
        assert_eq!(status.activity, Activity::Receiving);
        assert!(status.bus_off && status.error_passive && !status.error_warning);
        assert!(status.received_fd && status.received_error_passive);
        assert!(!status.received_bit_rate_switched && !status.protocol_exception);
        assert_eq!(status.delay_compensation, 0x12);
    }

    #[test]
    fn counters_and_priority_are_decoded() {
        assert_eq!(
            ErrorCounters::decode(0x0012_FF34),
            ErrorCounters {
                transmit: 0x34,
                receive: 127,
                receive_passive: true,
                logged: 0x12
            }
        );
        assert_eq!(
            HighPriorityStatus::decode(0x85C3),
            HighPriorityStatus {
                extended_filter: true,
                filter: 5,
                storage: HighPriorityStorage::Fifo1(3)
            }
        );
        assert_eq!(debug_messages(0xC000_0000), 3);
        let status = FifoStatus::decode(0x0200_0340);
        assert_eq!(
            (status.fill_level, status.full, status.lost),
            (64, false, true)
        );
        assert!(FifoStatus::decode(0x0100_0000).full);
    }

    #[test]
    fn every_error_and_activity_is_decoded() {
        use BusError as E;
        let errors = [
            E::None,
            E::Stuff,
            E::Form,
            E::Acknowledge,
            E::Bit1,
            E::Bit0,
            E::Crc,
            E::NoChange,
        ];
        for (code, error) in (0..).zip(errors) {
            let status = ProtocolStatus::decode(code | (7 - code) << 8);
            assert_eq!(status.last_error, error);
            assert_eq!(status.last_data_error, errors[7 - code as usize]);
        }
        use Activity as A;
        let activities = [A::Synchronizing, A::Idle, A::Receiving, A::Transmitting];
        for (code, activity) in (0..).zip(activities) {
            assert_eq!(ProtocolStatus::decode(code << 3).activity, activity);
        }
    }

    #[test]
    fn every_storage_of_a_priority_frame_is_decoded() {
        use HighPriorityStorage as S;
        let storages = [S::NotInFifo, S::Lost, S::Fifo0(5), S::Fifo1(5)];
        for (code, storage) in (0..).zip(storages) {
            let status = HighPriorityStatus::decode(code << 6 | 5);
            assert_eq!(status.storage, storage);
        }
    }

    /// DS table 39: every bit on its own.
    #[test]
    fn every_protocol_status_bit_is_decoded() {
        let none = ProtocolStatus {
            last_error: BusError::None,
            last_data_error: BusError::None,
            activity: Activity::Synchronizing,
            error_passive: false,
            error_warning: false,
            bus_off: false,
            received_fd: false,
            received_bit_rate_switched: false,
            received_error_passive: false,
            protocol_exception: false,
            delay_compensation: 0,
        };
        assert_eq!(ProtocolStatus::decode(0), none);
        type Set = fn(&mut ProtocolStatus);
        let bits: [(u32, Set); 8] = [
            (5, |status| status.error_passive = true),
            (6, |status| status.error_warning = true),
            (7, |status| status.bus_off = true),
            (11, |status| status.received_error_passive = true),
            (12, |status| status.received_bit_rate_switched = true),
            (13, |status| status.received_fd = true),
            (14, |status| status.protocol_exception = true),
            (22, |status| status.delay_compensation = 64),
        ];
        for (bit, set) in bits {
            let mut expected = none;
            set(&mut expected);
            assert_eq!(ProtocolStatus::decode(1 << bit), expected, "bit {bit}");
        }
    }

    /// DS tables 12 and 25.
    #[test]
    fn revision_is_decoded() {
        assert_eq!(
            Revision::decode(0x0711_0201, 0x3238_0608),
            Revision {
                spi: 7,
                major: 2,
                minor: 1,
                core: 0x3238_0608
            }
        );
    }

    /// DS table 38: the bit next to the receive error counter is not a part of it.
    #[test]
    fn passive_receive_counter_is_a_flag() {
        let counters = ErrorCounters::decode(0x00FF_8000);
        assert_eq!((counters.receive, counters.receive_passive), (0, true));
        assert_eq!((counters.transmit, counters.logged), (0, 255));
        assert!(!ErrorCounters::decode(0x0000_7FFF).receive_passive);
    }

    /// DS table 15, bits 21 and 0.
    #[test]
    fn pin_tests_are_encoded() {
        assert_eq!(PinTest::Transceiver.bits(), 0x0020_0000);
        assert_eq!(PinTest::Controller.bits(), 0x0020_0001);
    }
}

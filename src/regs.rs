//! Register addresses and bits.

pub const DEVICE_ID: u16 = 0x0000;
pub const REVISION: u16 = 0x0008;
pub const SPI_STATUS: u16 = 0x000C;
/// Only described in the TCAN4550-Q1 datasheet (SLLSEZ5D 8.6.1.5). DS 8.6.3.1 refers to it.
pub const SPI_ERROR_MASK: u16 = 0x0010;
pub const MODES: u16 = 0x0800;
pub const TIMESTAMP_PRESCALER: u16 = 0x0804;
pub const SCRATCH_PAD: u16 = 0x0808;
pub const ECC_TEST: u16 = 0x080C;
pub const DEV_IR: u16 = 0x0820;
pub const DEV_IE: u16 = 0x0830;
pub const CREL: u16 = 0x1000;
pub const DBTP: u16 = 0x100C;
pub const TEST: u16 = 0x1010;
pub const RWD: u16 = 0x1014;
pub const CCCR: u16 = 0x1018;
pub const NBTP: u16 = 0x101C;
pub const TSCC: u16 = 0x1020;
pub const TSCV: u16 = 0x1024;
pub const TOCC: u16 = 0x1028;
pub const TOCV: u16 = 0x102C;
pub const ECR: u16 = 0x1040;
pub const PSR: u16 = 0x1044;
pub const TDCR: u16 = 0x1048;
pub const IR: u16 = 0x1050;
pub const IE: u16 = 0x1054;
pub const ILS: u16 = 0x1058;
pub const ILE: u16 = 0x105C;
pub const GFC: u16 = 0x1080;
pub const SIDFC: u16 = 0x1084;
pub const XIDFC: u16 = 0x1088;
pub const XIDAM: u16 = 0x1090;
pub const HPMS: u16 = 0x1094;
pub const NDAT1: u16 = 0x1098;
pub const NDAT2: u16 = 0x109C;
pub const RXF0C: u16 = 0x10A0;
pub const RXF0S: u16 = 0x10A4;
pub const RXF0A: u16 = 0x10A8;
pub const RXBC: u16 = 0x10AC;
pub const RXF1C: u16 = 0x10B0;
pub const RXF1S: u16 = 0x10B4;
pub const RXF1A: u16 = 0x10B8;
pub const RXESC: u16 = 0x10BC;
pub const TXBC: u16 = 0x10C0;
pub const TXFQS: u16 = 0x10C4;
pub const TXESC: u16 = 0x10C8;
pub const TXBRP: u16 = 0x10CC;
pub const TXBAR: u16 = 0x10D0;
pub const TXBCR: u16 = 0x10D4;
pub const TXBTO: u16 = 0x10D8;
pub const TXBCF: u16 = 0x10DC;
pub const TXBTIE: u16 = 0x10E0;
pub const TXBCIE: u16 = 0x10E4;
pub const TXEFC: u16 = 0x10F0;
pub const TXEFS: u16 = 0x10F4;
pub const TXEFA: u16 = 0x10F8;

pub const MRAM: u16 = 0x8000;
pub const MRAM_SIZE: u16 = 2048;

/// CCCR bits.
pub mod cccr {
    pub const INIT: u32 = 1 << 0;
    pub const CCE: u32 = 1 << 1;
    /// Restricted operation mode.
    pub const ASM: u32 = 1 << 2;
    pub const CSA: u32 = 1 << 3;
    pub const CSR: u32 = 1 << 4;
    /// Bus monitoring mode.
    pub const MON: u32 = 1 << 5;
    /// Disable automatic retransmission.
    pub const DAR: u32 = 1 << 6;
    /// Enable the TEST register.
    pub const TEST: u32 = 1 << 7;
    pub const FDOE: u32 = 1 << 8;
    pub const BRSE: u32 = 1 << 9;
    /// Disable protocol exception handling.
    pub const PXHD: u32 = 1 << 12;
    /// Edge filtering during bus integration.
    pub const EFBI: u32 = 1 << 13;
    /// Transmitter pause.
    pub const TXP: u32 = 1 << 14;
    /// Non-ISO CAN FD.
    pub const NISO: u32 = 1 << 15;
    /// Bits that are not configuration. CSR must never be written as 1 (DS note under Table 31).
    pub const NON_CONFIG: u32 = 0xFFFF_0C00 | CSR | CSA | CCE | INIT;
}

/// Bits of the modes of operation and pin configuration register.
pub mod modes {
    /// Test mode: test the CAN controller rather than the transceiver.
    pub const TEST_CONTROLLER: u32 = 1 << 0;
    pub const SWE_DIS: u32 = 1 << 1;
    pub const DEVICE_RESET: u32 = 1 << 2;
    pub const WD_EN: u32 = 1 << 3;
    /// Reserved bit that must be written as 1.
    pub const FORCED_SET: u32 = 1 << 5;
    pub const MODE_MASK: u32 = 0b11 << 6;
    pub const MODE_SLEEP: u32 = 0b00 << 6;
    pub const MODE_STANDBY: u32 = 0b01 << 6;
    pub const MODE_NORMAL: u32 = 0b10 << 6;
    pub const NWKRQ_WAKE_REQUEST: u32 = 1 << 8;
    pub const INH_DIS: u32 = 1 << 9;
    pub const GPO1_SHIFT: u32 = 10;
    pub const FAIL_SAFE: u32 = 1 << 13;
    pub const GPIO1_WATCHDOG_INPUT: u32 = 0b10 << 14;
    pub const WD_ACTION_SHIFT: u32 = 16;
    /// Writing 1 resets the watchdog timer. It reads 1 after a timeout.
    pub const WD_BIT_SET: u32 = 1 << 18;
    pub const NWKRQ_VIO: u32 = 1 << 19;
    pub const TEST_MODE: u32 = 1 << 21;
    pub const GPO2_SHIFT: u32 = 22;
    pub const CLK_REF_40MHZ: u32 = 1 << 27;
    pub const WD_TIMER_SHIFT: u32 = 28;
    pub const WAKE_SHIFT: u32 = 30;
    /// Bits that trigger an action when written as 1, so a read value must not be written back.
    pub const ACTIONS: u32 = DEVICE_RESET | WD_BIT_SET;
    /// Every field the configuration sets. The device mode is not one of them.
    pub const CONFIG_MASK: u32 = TEST_CONTROLLER
        | SWE_DIS
        | ACTIONS
        | WD_EN
        | NWKRQ_WAKE_REQUEST
        | INH_DIS
        | 0b11 << GPO1_SHIFT
        | FAIL_SAFE
        | 0b11 << 14 // GPIO1 mode
        | 0b11 << WD_ACTION_SHIFT
        | NWKRQ_VIO
        | TEST_MODE
        | 0b11 << GPO2_SHIFT
        | CLK_REF_40MHZ
        | 0b11 << WD_TIMER_SHIFT
        | 0b11 << WAKE_SHIFT;
}

/// TEST: loop back mode.
pub const TEST_LBCK: u32 = 1 << 4;
pub const TEST_TX_SHIFT: u32 = 5;
/// TEST: the level at the CAN controller's receive input, 1 for recessive.
pub const TEST_RX: u32 = 1 << 7;
/// ECC_TEST: a single bit error was detected.
pub const ECC_TEST_CHECK: u32 = 1 << 11;
/// ECC_TEST: force a single bit error.
pub const ECC_TEST_FORCE: u32 = 1 << 12;
pub const ECC_TEST_BIT_SHIFT: u32 = 16;
/// ILE: route line 0 to nINT.
pub const ILE_EINT0: u32 = 1 << 0;
pub const ILE_EINT1: u32 = 1 << 1;
/// RXF0C and RXF1C: overwrite mode.
pub const RXFC_OVERWRITE: u32 = 1 << 31;
/// TXBC: TX queue mode.
pub const TXBC_TFQM: u32 = 1 << 30;
/// TXFQS: FIFO or queue full.
pub const TXFQS_FULL: u32 = 1 << 21;
/// DBTP: transmitter delay compensation.
pub const DBTP_TDC: u32 = 1 << 23;

/// The simulated device uses the constants above, so it would not notice a wrong one. These numbers are copied from the
/// datasheet.
#[cfg(test)]
mod tests {
    use super::*;

    /// DS 8.6.1 to 8.6.3, tables 14 and 23.
    #[test]
    fn addresses_are_those_of_the_datasheet() {
        for (name, address, expected) in [
            ("DEVICE_ID1", DEVICE_ID, 0x0000),
            ("Revision", REVISION, 0x0008),
            ("Status", SPI_STATUS, 0x000C),
            ("SPI error mask", SPI_ERROR_MASK, 0x0010),
            ("Modes of operation", MODES, 0x0800),
            ("Timestamp prescaler", TIMESTAMP_PRESCALER, 0x0804),
            ("Scratch pad", SCRATCH_PAD, 0x0808),
            ("Test register", ECC_TEST, 0x080C),
            ("Interrupts", DEV_IR, 0x0820),
            ("Interrupt enables", DEV_IE, 0x0830),
            ("CREL", CREL, 0x1000),
            ("DBTP", DBTP, 0x100C),
            ("TEST", TEST, 0x1010),
            ("RWD", RWD, 0x1014),
            ("CCCR", CCCR, 0x1018),
            ("NBTP", NBTP, 0x101C),
            ("TSCC", TSCC, 0x1020),
            ("TSCV", TSCV, 0x1024),
            ("TOCC", TOCC, 0x1028),
            ("TOCV", TOCV, 0x102C),
            ("ECR", ECR, 0x1040),
            ("PSR", PSR, 0x1044),
            ("TDCR", TDCR, 0x1048),
            ("IR", IR, 0x1050),
            ("IE", IE, 0x1054),
            ("ILS", ILS, 0x1058),
            ("ILE", ILE, 0x105C),
            ("GFC", GFC, 0x1080),
            ("SIDFC", SIDFC, 0x1084),
            ("XIDFC", XIDFC, 0x1088),
            ("XIDAM", XIDAM, 0x1090),
            ("HPMS", HPMS, 0x1094),
            ("NDAT1", NDAT1, 0x1098),
            ("NDAT2", NDAT2, 0x109C),
            ("RXF0C", RXF0C, 0x10A0),
            ("RXF0S", RXF0S, 0x10A4),
            ("RXF0A", RXF0A, 0x10A8),
            ("RXBC", RXBC, 0x10AC),
            ("RXF1C", RXF1C, 0x10B0),
            ("RXF1S", RXF1S, 0x10B4),
            ("RXF1A", RXF1A, 0x10B8),
            ("RXESC", RXESC, 0x10BC),
            ("TXBC", TXBC, 0x10C0),
            ("TXFQS", TXFQS, 0x10C4),
            ("TXESC", TXESC, 0x10C8),
            ("TXBRP", TXBRP, 0x10CC),
            ("TXBAR", TXBAR, 0x10D0),
            ("TXBCR", TXBCR, 0x10D4),
            ("TXBTO", TXBTO, 0x10D8),
            ("TXBCF", TXBCF, 0x10DC),
            ("TXBTIE", TXBTIE, 0x10E0),
            ("TXBCIE", TXBCIE, 0x10E4),
            ("TXEFC", TXEFC, 0x10F0),
            ("TXEFS", TXEFS, 0x10F4),
            ("TXEFA", TXEFA, 0x10F8),
            ("Message RAM", MRAM, 0x8000),
            ("Its size", MRAM_SIZE, 2048),
        ] {
            assert_eq!(address, expected, "{name}");
        }
    }

    /// DS table 15, by the lowest bit of each field.
    #[test]
    fn mode_bits_are_those_of_the_datasheet() {
        use modes::*;
        for (name, value, expected) in [
            ("WAKE_CONFIG", 0b11 << WAKE_SHIFT, 0b11 << 30),
            ("WD_TIMER", 0b11 << WD_TIMER_SHIFT, 0b11 << 28),
            ("CLK_REF", CLK_REF_40MHZ, 1 << 27),
            ("GPO2_CONFIG", 0b11 << GPO2_SHIFT, 0b11 << 22),
            ("TEST_MODE_EN", TEST_MODE, 1 << 21),
            ("nWKRQ_VOLTAGE", NWKRQ_VIO, 1 << 19),
            ("WD_BIT_SET", WD_BIT_SET, 1 << 18),
            ("WD_ACTION", 0b11 << WD_ACTION_SHIFT, 0b11 << 16),
            ("GPIO1_CONFIG", GPIO1_WATCHDOG_INPUT, 0b10 << 14),
            ("FAIL_SAFE_EN", FAIL_SAFE, 1 << 13),
            ("GPIO1_GPO_CONFIG", 0b11 << GPO1_SHIFT, 0b11 << 10),
            ("INH_DIS", INH_DIS, 1 << 9),
            ("nWKRQ_CONFIG", NWKRQ_WAKE_REQUEST, 1 << 8),
            ("MODE_SEL", MODE_MASK, 0xC0),
            ("Sleep", MODE_SLEEP, 0x00),
            ("Standby", MODE_STANDBY, 0x40),
            ("Normal", MODE_NORMAL, 0x80),
            ("RSVD, must be 1", FORCED_SET, 1 << 5),
            ("WD_EN", WD_EN, 1 << 3),
            ("DEVICE_RESET", DEVICE_RESET, 1 << 2),
            ("SWE_DIS", SWE_DIS, 1 << 1),
            ("TEST_MODE_CONFIG", TEST_CONTROLLER, 1 << 0),
            // Everything but MODE_SEL and the reserved bits 26:24, 20, 12, 5 and 4
            ("Settings", CONFIG_MASK, 0xF8EF_EF0F),
        ] {
            assert_eq!(value, expected, "{name}");
        }
    }

    /// DS tables 31, 29, 18, 45, 55, 63, 64 and 28.
    #[test]
    fn controller_bits_are_those_of_the_datasheet() {
        for (name, value, expected) in [
            ("CCCR.NISO", cccr::NISO, 1 << 15),
            ("CCCR.TXP", cccr::TXP, 1 << 14),
            ("CCCR.EFBI", cccr::EFBI, 1 << 13),
            ("CCCR.PXHD", cccr::PXHD, 1 << 12),
            ("CCCR.BRSE", cccr::BRSE, 1 << 9),
            ("CCCR.FDOE", cccr::FDOE, 1 << 8),
            ("CCCR.TEST", cccr::TEST, 1 << 7),
            ("CCCR.DAR", cccr::DAR, 1 << 6),
            ("CCCR.MON", cccr::MON, 1 << 5),
            ("CCCR.CSR", cccr::CSR, 1 << 4),
            ("CCCR.CSA", cccr::CSA, 1 << 3),
            ("CCCR.ASM", cccr::ASM, 1 << 2),
            ("CCCR.CCE", cccr::CCE, 1 << 1),
            ("CCCR.INIT", cccr::INIT, 1 << 0),
            ("TEST.RX", TEST_RX, 1 << 7),
            ("TEST.TX", 0b11 << TEST_TX_SHIFT, 0b11 << 5),
            ("TEST.LBCK", TEST_LBCK, 1 << 4),
            ("ECC_ERR_FORCE_BIT_SEL", 1 << ECC_TEST_BIT_SHIFT, 1 << 16),
            ("ECC_ERR_FORCE", ECC_TEST_FORCE, 1 << 12),
            ("ECC_ERR_CHECK", ECC_TEST_CHECK, 1 << 11),
            ("ILE.EINT1", ILE_EINT1, 1 << 1),
            ("ILE.EINT0", ILE_EINT0, 1 << 0),
            ("RXF0C.F0OM", RXFC_OVERWRITE, 1 << 31),
            ("TXBC.TFQM", TXBC_TFQM, 1 << 30),
            ("TXFQS.TFQF", TXFQS_FULL, 1 << 21),
            ("DBTP.TDC", DBTP_TDC, 1 << 23),
        ] {
            assert_eq!(value, expected, "{name}");
        }
    }
}

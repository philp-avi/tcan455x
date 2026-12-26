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

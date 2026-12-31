//! Simulated TCAN4550 for the tests: the registers, message RAM, filters, timers and pins. It decodes the registers and
//! message RAM on its own, from the bit positions in DS 8.6 and UG 4.2, so that a mistake in the driver's encoding is not
//! repeated here.
//!
//! It panics if the driver does what the documents forbid, or uses an address that does not exist. Where the real device
//! was found to behave differently, it does as measured, which the comments say.

use core::{
    convert::Infallible,
    future::Future,
    pin::pin,
    task::{Context, Poll, Waker},
};
use std::{
    cell::RefCell,
    collections::{HashMap, HashSet},
    rc::Rc,
    vec,
    vec::Vec,
};

use embedded_hal::{
    delay::DelayNs,
    digital::{ErrorType as PinErrorType, OutputPin},
    spi::{ErrorType as SpiErrorType, Operation, SpiDevice},
};

use crate::{
    Mode,
    blocking::Tcan455x,
    config::{Config, Pins, Unmatched},
    filter::{Action, StandardFilter},
    flags::CanInterrupts,
    frame::Id,
    regs::{self, cccr, modes},
};

/// The settings of a simple application: classic requests, and two IDs to receive.
pub const CONFIG: Config = Config {
    standard_filters: &[
        StandardFilter::exact(0x708, Action::StoreInFifo0),
        StandardFilter::exact(0x758, Action::StoreInFifo0),
    ],
    unmatched_standard: Unmatched::Reject,
    unmatched_extended: Unmatched::Reject,
    reject_remote_standard: true,
    reject_remote_extended: true,
    retransmit: false,
    interrupts: CanInterrupts::TX_COMPLETE,
    pins: Pins {
        nwkrq_open_drain: true,
        ..Config::DEFAULT.pins
    },
    ..Config::DEFAULT
}
.validated();

// Interrupt flags of the CAN controller, from DS table 42. Those of the FIFOs follow from `Fifo::flags`.
const IR_HPM: u32 = 1 << 8;
const IR_TC: u32 = 1 << 9;
const IR_TCF: u32 = 1 << 10;
const IR_TFE: u32 = 1 << 11;
const IR_TSW: u32 = 1 << 16;
const IR_MRAF: u32 = 1 << 17;
const IR_TOO: u32 = 1 << 18;
const IR_DRX: u32 = 1 << 19;
const IR_BEC: u32 = 1 << 20;
const IR_BEU: u32 = 1 << 21;
const IR_ELO: u32 = 1 << 22;
const IR_EP: u32 = 1 << 23;
const IR_EW: u32 = 1 << 24;
const IR_BO: u32 = 1 << 25;
const IR_PEA: u32 = 1 << 27;
const IR_PED: u32 = 1 << 28;

// Interrupt flags of the device, from DS table 19
const DEV_VTWD: u32 = 1 << 0;
const DEV_M_CAN_INT: u32 = 1 << 1;
const DEV_SPIERR: u32 = 1 << 3;
const DEV_CANERR: u32 = 1 << 5;
const DEV_WKRQ: u32 = 1 << 6;
const DEV_GLOBALERR: u32 = 1 << 7;
const DEV_CANDOM: u32 = 1 << 8;
const DEV_CANSLNT: u32 = 1 << 10;
const DEV_WKERR: u32 = 1 << 13;
const DEV_LWU: u32 = 1 << 14;
const DEV_CANINT: u32 = 1 << 15;
const DEV_ECCERR: u32 = 1 << 16;
const DEV_WDTO: u32 = 1 << 18;
const DEV_TSD: u32 = 1 << 19;
const DEV_PWRON: u32 = 1 << 20;
const DEV_UVIO: u32 = 1 << 21;
const DEV_UVSUP: u32 = 1 << 22;
const DEV_SMS: u32 = 1 << 23;
const DEV_CANBUSNOM: u32 = 1 << 31;

/// The SPI errors in 0x000C (DS table 13).
const SPI_ERRORS: u32 = 0x3F3F_0000;
/// Interrupts of 0x0820 that can be disabled. The other bits of 0x0830 always read 1 (DS table 21).
const DEV_MASKABLE: u32 = 0x0069_C500;
/// The CAN controller's own copy of its interrupt flags in the device's registers (DS 8.6.3.2).
const DEV_CAN_IR: u16 = 0x0824;
const ENDN: u16 = 0x1004;
const CUST: u16 = 0x1008;

const PSR_ACT_IDLE: u32 = 0b01 << 3;
const PSR_ACT_TRANSMITTER: u32 = 0b11 << 3;
const PSR_EP: u32 = 1 << 5;
const PSR_EW: u32 = 1 << 6;
const PSR_BO: u32 = 1 << 7;
const PSR_RESI: u32 = 1 << 11;
const PSR_RBRS: u32 = 1 << 12;
const PSR_RFDF: u32 = 1 << 13;
const PSR_PXE: u32 = 1 << 14;
/// The receive error counter reached 128.
const ECR_RP: u32 = 1 << 15;
const TOCC_ETOC: u32 = 1 << 0;

const US: u64 = 1000;
const MS: u64 = 1000 * US;
/// RST must be high for this long (DS 6.7, tPULSE_WIDTH).
const RESET_PULSE_NS: u64 = 30 * US;
/// The device must not be accessed for this long after a reset (DS 8.3.8).
const RESET_NS: u64 = 700 * US;
/// As measured: if RST ends sleep mode, what is written is lost for this long.
const RESET_FROM_SLEEP_NS: u64 = 1400 * US;
/// From standby to normal mode, and all other changes (DS 6.8).
const TO_NORMAL_NS: u64 = 70 * US;
const MODE_CHANGE_NS: u64 = 200 * US;
/// The shortest bus silence that is flagged (DS 6.9, tSILENCE).
const SILENCE_NS: u64 = 600 * MS;
/// The shortest time after which the device goes to sleep by itself (DS 6.9, tINACTIVE).
const INACTIVE_NS: u64 = 120 * 1000 * MS;
/// How long VIO can be low before the device falls asleep. The documents do not give this time (DS 8.4.6.7.2, tUV).
const VIO_LOW_NS: u64 = 300 * MS;
/// How long a thermal shutdown lasts at least (DS 8.4.6.6).
const THERMAL_SHUTDOWN_NS: u64 = 300 * MS;
/// How long INH or GPO2 is low after a watchdog timeout (DS table 15).
const WATCHDOG_PULSE_NS: u64 = 300 * MS;
/// 11 recessive bits at 500 kbps, and the 129 times that this is needed after a bus-off (DS 8.6.4.15).
const BUS_IDLE_NS: u64 = 22 * US;
const BUS_OFF_RECOVERY_NS: u64 = 129 * BUS_IDLE_NS;

const LENGTHS: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
const ELEMENT_DATA: [u16; 8] = [8, 12, 16, 20, 24, 32, 48, 64];

/// A FIFO that the device fills. Its status register follows the one with its configuration.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Fifo {
    control: u16,
    status: u16,
    /// The number of its first interrupt flag. The four are for a new element, the watermark, a full FIFO and a lost
    /// element.
    flags: u32,
    largest: u32,
}

const RX_FIFOS: [Fifo; 2] = [
    Fifo {
        control: regs::RXF0C,
        status: regs::RXF0S,
        flags: 0,
        largest: 64,
    },
    Fifo {
        control: regs::RXF1C,
        status: regs::RXF1S,
        flags: 4,
        largest: 64,
    },
];

const EVENT_FIFO: Fifo = Fifo {
    control: regs::TXEFC,
    status: regs::TXEFS,
    flags: 12,
    largest: 32,
};

/// A frame on the simulated bus.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BusFrame {
    pub id: Id,
    pub remote: bool,
    pub fd: bool,
    pub brs: bool,
    pub esi: bool,
    pub data: Vec<u8>,
}

impl BusFrame {
    pub fn classic(id: Id, data: &[u8]) -> Self {
        Self {
            id,
            remote: false,
            fd: false,
            brs: false,
            esi: false,
            data: data.to_vec(),
        }
    }

    pub fn fd(id: Id, data: &[u8]) -> Self {
        Self {
            fd: true,
            brs: true,
            ..Self::classic(id, data)
        }
    }
}

/// The bits of a register that can be written, from its table in DS 8.6. `None` if it is read-only or does not exist.
fn writable_bits(address: u16) -> Option<u32> {
    Some(match address {
        regs::SPI_STATUS => SPI_ERRORS,
        regs::SPI_ERROR_MASK => SPI_ERRORS, // SLLSEZ5D table 8-14
        regs::MODES => 0xF8EF_EFEF,         // Bit 5 must be written, but always reads 1
        regs::TIMESTAMP_PRESCALER => 0xFF,
        regs::SCRATCH_PAD => 0xFFFF_FFFF,
        regs::ECC_TEST => 0x003F_1800,
        regs::DEV_IR => 0x00FD_E500,
        regs::DEV_IE => DEV_MASKABLE,
        regs::DBTP => 0x009F_1FFF,
        regs::TEST => 0x70,
        regs::RWD => 0xFF,
        regs::CCCR => 0xF3F7,
        regs::NBTP => 0xFFFF_FF7F,
        regs::TSCC => 0x000F_0003,
        regs::TOCC => 0xFFFF_0007,
        regs::TSCV | regs::TOCV => 0xFFFF, // Any value has the same effect
        regs::TDCR => 0x7F7F,
        regs::IR | regs::IE | regs::ILS => 0x3FFF_FFFF,
        regs::ILE => 0b11,
        regs::GFC => 0x3F,
        regs::SIDFC => 0x00FF_FFFC,
        regs::XIDFC => 0x007F_FFFC,
        regs::XIDAM => 0x1FFF_FFFF,
        regs::NDAT1 | regs::NDAT2 => 0xFFFF_FFFF,
        regs::RXF0C | regs::RXF1C => 0xFF7F_FFFC,
        regs::RXF0A | regs::RXF1A => 0x3F,
        regs::RXBC => 0xFFFC,
        regs::RXESC => 0x777,
        regs::TXBC => 0x7F3F_FFFC,
        regs::TXESC => 0b111,
        regs::TXBAR | regs::TXBCR | regs::TXBTIE | regs::TXBCIE => 0xFFFF_FFFF,
        regs::TXEFC => 0x3F3F_FFFC,
        regs::TXEFA => 0x1F,
        _ => return None,
    })
}

fn is_read_only(address: u16) -> bool {
    const DEVICE_ID_2: u16 = regs::DEVICE_ID + 4;
    matches!(
        address,
        regs::DEVICE_ID
            | DEVICE_ID_2
            | regs::REVISION
            | DEV_CAN_IR
            | regs::CREL
            | ENDN
            | CUST
            | regs::ECR
            | regs::PSR
            | regs::HPMS
            | regs::RXF0S
            | regs::RXF1S
            | regs::TXFQS
            | regs::TXBRP
            | regs::TXBTO
            | regs::TXBCF
            | regs::TXEFS
    )
}

/// Whether CCCR.CCE and CCCR.INIT must be set for writing this register, `P` in DS table 23.
fn is_protected(address: u16) -> bool {
    matches!(
        address,
        regs::DBTP
            | regs::TEST
            | regs::RWD
            | regs::NBTP
            | regs::TSCC
            | regs::TOCC
            | regs::TDCR
            | regs::GFC
            | regs::SIDFC
            | regs::XIDFC
            | regs::XIDAM
            | regs::RXF0C
            | regs::RXBC
            | regs::RXF1C
            | regs::RXESC
            | regs::TXBC
            | regs::TXESC
            | regs::TXEFC
    )
}

/// The register with the new data flag of an RX buffer.
fn new_data_register(buffer: u32) -> u16 {
    if buffer < 32 {
        regs::NDAT1
    } else {
        regs::NDAT2
    }
}

/// The registers whose value after a reset is not 0 (DS 8.6).
const RESET_VALUES: [(u16, u32); 15] = [
    (regs::DEVICE_ID, 0x4E41_4354),
    (regs::DEVICE_ID + 4, 0x3035_3534),
    (regs::REVISION, 0x0011_0201),
    (regs::MODES, 0xC800_0468),
    (regs::TIMESTAMP_PRESCALER, 2),
    (regs::DEV_IR, DEV_PWRON),
    (regs::DEV_IE, 0xFFFF_FFFF),
    (regs::CREL, 0x3238_0608),
    (ENDN, 0x8765_4321),
    (regs::CCCR, 0x0000_0019),
    (regs::NBTP, 0x0600_0A03),
    (regs::DBTP, 0x0000_0A33),
    (regs::PSR, 0x0000_0707),
    (regs::TOCC, 0xFFFF_0000),
    (regs::XIDAM, 0x1FFF_FFFF),
];

#[derive(Default)]
struct State {
    /// Registers and message RAM words that are not 0. Some registers also have bits that [`State::get`] works out.
    regs: HashMap<u16, u32>,
    /// Message RAM words with an uncorrectable error, such as those not written since the last reset (DS 8.5).
    corrupted: HashSet<u16>,
    /// Message RAM words with a single wrong bit, which is corrected when they are read.
    flipped: HashSet<u16>,

    /// In ns.
    now: u64,
    /// RST is high since then.
    reset_since: Option<u64>,
    /// The device must not be accessed before this.
    ready_at: u64,
    /// The mode that the device is changing to, and when it gets there.
    next_mode: Option<(u32, u64)>,

    /// Unpowered: every read returns this byte and writes are lost.
    unpowered: Option<u8>,
    /// SDO is stuck: every read returns this byte.
    stuck_output: Option<u8>,
    asleep: bool,
    /// It has been in normal mode since the last reset.
    was_normal: bool,
    refuse_sleep: bool,
    /// The flag of a wake-up that follows as soon as the device is asleep.
    wake_at_once: Option<u32>,
    is_hot: bool,
    /// Thermal shutdown, until the temperature is checked again at this time.
    shut_down_until: Option<u64>,
    vio_low_since: Option<u64>,

    /// A wake-up was flagged since the device entered standby mode, so further ones are not.
    is_wake_flagged: bool,
    /// PWRON or a wake-up flag is waiting to be cleared since then.
    inactive_since: Option<u64>,
    /// The device fell asleep because that did not happen.
    wake_error: bool,
    /// The last traffic on the bus.
    silent_since: u64,
    silence_flagged_at: Option<u64>,
    /// A frame was seen in normal mode.
    is_bus_normal: bool,
    /// Another node or a short circuit holds the bus dominant.
    is_bus_dominant: bool,
    watchdog_since: Option<u64>,
    watchdog_feeds: usize,
    /// The watchdog timed out then.
    watchdog_pulse_since: Option<u64>,

    /// The buffer whose frame is on the bus.
    transmitting: Option<u32>,
    /// Cancelled while on the bus, one bit per buffer.
    cancelling: u32,
    /// The next buffer of the TX FIFO, counted from its first one.
    put_index: u32,
    /// Counting idle periods after a bus-off, until then.
    recovering_until: Option<u64>,
    /// How many of the debug messages A, B and C arrived in this order.
    debug_messages: u32,
    /// The bus does not take any frames, so they stay pending.
    bus_busy: bool,
    sent: Vec<BusFrame>,

    /// The SPI transaction with this number fails, after the device has executed it or without that.
    failure: Option<(usize, bool)>,
    /// Every SPI transaction fails.
    is_disconnected: bool,
    /// Bits that read as this value, whatever was written: address to mask and value.
    stuck: HashMap<u16, (u32, u32)>,
    /// Chip select was left asserted by an interrupted transaction.
    selected: bool,
    /// Frames that arrive after the transaction with this number.
    arriving: Vec<(usize, BusFrame)>,
    /// SPI transactions and bytes so far.
    traffic: (usize, usize),
    resets: usize,
}

#[derive(Clone)]
pub struct Sim(Rc<RefCell<State>>);

/// Registers and power.
impl State {
    /// All registers get their reset value, and the message RAM has to be written again (DS 8.5).
    fn reset(&mut self) {
        self.regs.retain(|&address, _| address >= regs::MRAM);
        self.regs.extend(RESET_VALUES);
        self.reset_controller();
        self.asleep = false;
        self.was_normal = false;
        self.next_mode = None;
        self.watchdog_since = None;
        self.is_wake_flagged = false;
        self.inactive_since = Some(self.now);
        self.wake_error = false;
        self.silent_since = self.now;
        self.silence_flagged_at = None;
        if self.is_hot {
            self.set_bits(regs::DEV_IR, DEV_TSD);
        }
    }

    /// The CAN controller and the message RAM lose their contents.
    fn reset_controller(&mut self) {
        self.regs
            .retain(|&address, _| !(regs::CREL..regs::MRAM).contains(&address));
        let values = RESET_VALUES
            .into_iter()
            .filter(|(address, _)| *address >= regs::CREL);
        self.regs.extend(values);
        self.regs.insert(regs::TOCV, 0xFFFF);
        self.corrupted = (regs::MRAM..regs::MRAM + regs::MRAM_SIZE)
            .step_by(4)
            .collect();
        self.flipped.clear();
        self.transmitting = None;
        self.cancelling = 0;
        self.put_index = 0;
        self.recovering_until = None;
        self.debug_messages = 0;
        self.is_bus_normal = false;
    }

    /// The registers lose their power, except for these bits (DS 8.6.2, 8.6.2.3).
    fn power_down(&mut self) {
        const KEPT: [(u16, u32); 4] = [
            (regs::MODES, 0xC0E8_EF03),
            (regs::DEV_IR, DEV_WDTO | DEV_TSD | DEV_UVIO),
            (regs::DEV_IE, DEV_LWU | DEV_CANINT),
            (regs::SCRATCH_PAD, 0xFFFF),
        ];
        let kept = KEPT.map(|(address, mask)| (address, mask, self.get(address) & mask));
        self.reset();
        for (address, mask, value) in kept {
            self.clear_bits(address, mask);
            self.set_bits(address, value);
        }
        // Going to sleep clears it (DS table 19)
        self.clear_bits(regs::DEV_IR, DEV_PWRON);
        self.inactive_since = None;
        self.asleep = true;
    }

    /// The value as it is read.
    fn get(&self, address: u16) -> u32 {
        let value = self.raw(address);
        match address {
            regs::SPI_STATUS => {
                // The read-only state at the end: an SPI error, and the interrupt level
                value
                    | u32::from(self.has_spi_error()) << 1
                    | u32::from(self.is_interrupt_asserted())
            }
            regs::MODES => value | modes::FORCED_SET,
            regs::DEV_IR => self.device_flags(),
            regs::DEV_IE => value | !DEV_MASKABLE,
            DEV_CAN_IR => self.raw(regs::IR),
            // Outside of normal mode the clock is stopped, which also stops the controller (DS table 31)
            regs::CCCR if self.mode() != modes::MODE_NORMAL => {
                value | cccr::INIT | cccr::CSA | cccr::CSR
            }
            regs::TEST => {
                let is_dominant = self.is_bus_dominant || value >> 5 & 0b11 == 0b10;
                value | u32::from(!is_dominant) << 7
            }
            regs::PSR => {
                value
                    | match self.transmitting {
                        Some(_) => PSR_ACT_TRANSMITTER,
                        None if self.is_running() => PSR_ACT_IDLE,
                        None => 0, // Synchronizing
                    }
            }
            regs::RXF0S => self.fifo_status(RX_FIFOS[0]),
            regs::RXF1S => self.debug_messages << 30 | self.fifo_status(RX_FIFOS[1]),
            regs::TXEFS => self.fifo_status(EVENT_FIFO),
            regs::TXFQS => self.tx_queue_status(),
            regs::TXBCR => self.cancelling,
            _ => value,
        }
    }

    fn raw(&self, address: u16) -> u32 {
        self.regs.get(&address).copied().unwrap_or(0)
    }

    fn set_bits(&mut self, address: u16, bits: u32) {
        *self.regs.entry(address).or_default() |= bits;
    }

    fn clear_bits(&mut self, address: u16, bits: u32) {
        *self.regs.entry(address).or_default() &= !bits;
    }

    /// Any of the unmasked SPI status flags (DS table 19).
    fn has_spi_error(&self) -> bool {
        self.raw(regs::SPI_STATUS) & !self.raw(regs::SPI_ERROR_MASK) & SPI_ERRORS != 0
    }

    /// The device's interrupt flags with the bits that sum them up (DS table 19 and the text under it).
    fn device_flags(&self) -> u32 {
        let flags = self.raw(regs::DEV_IR);
        let when = |condition: bool, bit: u32| if condition { bit } else { 0 };
        let voltage = DEV_UVSUP | DEV_UVIO | DEV_TSD | DEV_WDTO | DEV_ECCERR;
        let controller = when(self.raw(regs::IR) & self.raw(regs::IE) != 0, DEV_M_CAN_INT);
        let faults = when(flags & voltage != 0, DEV_VTWD)
            | when(self.has_spi_error(), DEV_SPIERR)
            | when(flags & (DEV_CANSLNT | DEV_CANDOM) != 0, DEV_CANERR)
            | controller // As in UG table 18, where a new frame gives 0x80000082
            | flags & DEV_WKERR;
        let wake = DEV_CANINT | DEV_LWU | DEV_WKERR;
        flags
            | faults
            | when(flags & wake != 0, DEV_WKRQ)
            | when(faults != 0, DEV_GLOBALERR)
            | when(self.is_bus_normal, DEV_CANBUSNOM)
    }

    /// The interrupts of the CAN controller on line 0 or 1.
    fn controller_line(&self, line: u32) -> bool {
        let lines = self.raw(regs::ILS);
        let selected = if line == 0 { !lines } else { lines };
        self.raw(regs::ILE) & 1 << line != 0
            && self.raw(regs::IR) & self.raw(regs::IE) & selected != 0
    }

    /// The level of nINT, which test mode uses for something else (DS 8.4.4).
    fn is_interrupt_asserted(&self) -> bool {
        const ALWAYS_ON: u32 = DEV_PWRON | DEV_WDTO | DEV_WKERR; // These cannot be disabled (DS table 21)
        let enabled = self.raw(regs::DEV_IE) & DEV_MASKABLE | ALWAYS_ON;
        self.is_answering()
            && self.raw(regs::MODES) & modes::TEST_MODE == 0
            && (self.controller_line(0)
                || self.controller_line(1)
                || self.has_spi_error()
                || self.raw(regs::DEV_IR) & enabled != 0)
    }

    /// Whether the SPI interface is on.
    fn is_answering(&self) -> bool {
        self.unpowered.is_none() && !self.asleep && self.vio_low_since.is_none()
    }

    fn mode(&self) -> u32 {
        self.raw(regs::MODES) & modes::MODE_MASK
    }

    fn write(&mut self, address: u16, value: u32) {
        const UNLOCKED: u32 = cccr::CCE | cccr::INIT;
        let unlocked = self.get(regs::CCCR) & UNLOCKED == UNLOCKED;
        if address >= regs::MRAM {
            return self.store_word(address - regs::MRAM, value);
        }
        let writable = writable_bits(address);
        let value = value & writable.unwrap_or_else(|| panic!("cannot write {address:#06X}"));
        assert!(
            unlocked || !is_protected(address),
            "write to locked register {address:#06X}"
        );

        match address {
            regs::SPI_STATUS | regs::IR | regs::NDAT1 | regs::NDAT2 => {
                self.clear_bits(address, value);
            }
            regs::DEV_IR => {
                self.clear_bits(address, value);
                if self.raw(address) & (DEV_PWRON | DEV_CANINT | DEV_LWU) == 0 {
                    self.inactive_since = None;
                }
            }
            regs::MODES => self.write_modes(value),
            // Also resets the counter (DS 8.6.2.2)
            regs::TIMESTAMP_PRESCALER => {
                self.regs.insert(address, value);
                if self.timestamp_source() == 0b10 {
                    self.regs.insert(regs::TSCV, 0);
                }
            }
            regs::CCCR => {
                assert_eq!(value & cccr::CSR, 0, "CSR must never be written as 1");
                // The configuration bits are protected, but some can always be cleared
                let old = self.raw(address);
                let clearable = cccr::TEST | cccr::MON | cccr::ASM;
                let config = if unlocked {
                    value
                } else {
                    old & (value | !clearable)
                };
                self.regs
                    .insert(address, config & !cccr::NON_CONFIG | value & UNLOCKED);
                if self.get(address) & cccr::INIT == 0 {
                    self.clear_bits(address, cccr::CCE);
                    if self.raw(regs::PSR) & PSR_BO != 0 && self.recovering_until.is_none() {
                        self.recovering_until = Some(self.now + BUS_OFF_RECOVERY_NS);
                    }
                } else {
                    self.halt();
                }
                if value & cccr::TEST == 0 {
                    self.regs.insert(regs::TEST, 0);
                }
                self.send_pending();
            }
            regs::TEST => {
                assert_ne!(self.raw(regs::CCCR) & cccr::TEST, 0, "TEST is locked");
                self.regs.insert(address, value);
            }
            regs::TSCC => {
                self.regs.insert(address, value);
                self.regs.insert(regs::TSCV, 0);
            }
            // Only the internal counter can be reset like this (DS table 34)
            regs::TSCV => {
                if self.timestamp_source() == 0b01 {
                    self.regs.insert(address, 0);
                }
            }
            regs::TOCC => {
                self.regs.insert(address, value);
                self.preset_timeout();
            }
            // Otherwise an empty FIFO presets it (DS table 35)
            regs::TOCV => {
                if self.timeout_fifo().is_none() {
                    self.preset_timeout();
                }
            }
            regs::RXF0A => self.acknowledge(RX_FIFOS[0], value),
            regs::RXF1A => self.acknowledge(RX_FIFOS[1], value),
            regs::TXEFA => self.acknowledge(EVENT_FIFO, value),
            regs::TXBC => {
                self.regs.insert(address, value);
                self.put_index = 0;
            }
            regs::TXBAR => self.request_transmission(value),
            regs::TXBCR => self.request_cancellation(value),
            _ => {
                self.regs.insert(address, value);
            }
        }
    }

    fn write_modes(&mut self, value: u32) {
        assert_ne!(
            value & modes::FORCED_SET,
            0,
            "the reserved bit must be written as 1"
        );
        if value & modes::DEVICE_RESET != 0 {
            self.reset();
            self.ready_at = self.now + RESET_NS;
            return;
        }
        let old = self.raw(regs::MODES);
        // The watchdog must be off while its timer or action changes (DS 8.4.6.1)
        let settings = 0b11 << 28 | 0b11 << 16;
        if (old | value) & modes::WD_EN != 0 {
            assert_eq!(old & settings, value & settings, "watchdog is on");
        }
        for (reserved, field) in [(0b11, 16), (0b01, 14), (0b11, 14), (0b11, 10), (0b11, 6)] {
            assert_ne!(value >> field & 0b11, reserved, "reserved, bit {field}");
        }
        let mode = value & modes::MODE_MASK;
        self.regs
            .insert(regs::MODES, value & !modes::MODE_MASK | self.mode());
        // The bit clears itself (DS table 15)
        if value & modes::WD_BIT_SET != 0 {
            self.feed_watchdog();
        }
        if value & modes::WD_EN == 0 {
            self.watchdog_since = None;
        }

        let is_refused = match mode {
            modes::MODE_SLEEP => self.refuse_sleep,
            // Undervoltage flags must be cleared first (DS 8.4.1)
            modes::MODE_NORMAL => {
                self.shut_down_until.is_some()
                    || self.raw(regs::DEV_IR) & (DEV_UVSUP | DEV_UVIO) != 0
            }
            _ => false,
        };
        // As measured, only a reset or a wake-up ends sleep mode if the device still answers
        if mode == self.mode() || self.mode() == modes::MODE_SLEEP {
            self.next_mode = None;
        } else if !is_refused {
            let time = if mode == modes::MODE_NORMAL {
                TO_NORMAL_NS
            } else {
                MODE_CHANGE_NS
            };
            self.next_mode = Some((mode, self.now + time));
        }
    }

    fn enter_mode(&mut self, mode: u32) {
        let old = self.mode();
        self.next_mode = None;
        self.watchdog_since = self.watchdog_since.filter(|_| mode != modes::MODE_SLEEP);
        // Measured: after normal mode, the registers and SPI stay on until the bus is silent (DS figure 17)
        if mode == modes::MODE_SLEEP && (!self.was_normal || self.is_bus_silent()) {
            return self.power_down();
        }
        self.clear_bits(regs::MODES, modes::MODE_MASK);
        self.set_bits(regs::MODES, mode);
        self.is_wake_flagged = false;
        if mode != modes::MODE_STANDBY {
            self.clear_bits(regs::DEV_IR, DEV_CANINT | DEV_LWU | DEV_PWRON);
            self.inactive_since = None;
        }
        if mode == modes::MODE_NORMAL {
            self.check_memory_layout();
            self.was_normal = true;
            self.clear_bits(regs::CCCR, cccr::INIT | cccr::CCE);
            self.restart_silence_timer();
            self.send_pending();
        } else if old == modes::MODE_NORMAL {
            self.halt();
            self.set_bits(regs::CCCR, cccr::INIT);
            self.is_bus_normal = false;
        }
    }

    /// The bus or the WAKE pin asks for attention. Outside of sleep mode only the first one is flagged (DS 8.4.2).
    fn wake(&mut self, flag: u32) {
        if self.is_wake_flagged || self.mode() == modes::MODE_NORMAL {
            return;
        }
        if self.asleep {
            self.asleep = false;
            self.silent_since = self.now; // This timer starts as well (DS 8.4.5)
            if self.raw(regs::MODES) & modes::SWE_DIS == 0 {
                self.inactive_since = Some(self.now);
            }
            if core::mem::take(&mut self.wake_error) {
                self.set_bits(regs::DEV_IR, DEV_WKERR | DEV_SMS);
            }
        }
        if self.mode() == modes::MODE_SLEEP {
            self.enter_mode(modes::MODE_STANDBY);
        }
        self.set_bits(regs::DEV_IR, flag);
        self.is_wake_flagged = true;
    }

    fn feed_watchdog(&mut self) {
        self.clear_bits(regs::MODES, modes::WD_BIT_SET);
        self.watchdog_feeds += 1;
        if self.raw(regs::MODES) & modes::WD_EN != 0 {
            self.watchdog_since = Some(self.now);
        }
    }

    fn is_bus_silent(&self) -> bool {
        self.now - self.silent_since >= SILENCE_NS
    }

    fn restart_silence_timer(&mut self) {
        self.silent_since = self.now;
        self.silence_flagged_at = None;
    }

    /// Time passes, and what waited for it happens.
    fn pass(&mut self, ns: u64) {
        self.now += ns;
        let now = self.now;
        let is_over =
            |since: Option<u64>, time: u64| since.is_some_and(|since| now - since >= time);
        if self.unpowered.is_some() {
            return;
        }
        if self.shut_down_until.is_some_and(|at| now >= at) {
            self.shut_down_until = self.is_hot.then_some(now + THERMAL_SHUTDOWN_NS);
        }
        let is_low_and_hot = self.vio_low_since.is_some() && self.shut_down_until.is_some();
        if (is_over(self.vio_low_since, VIO_LOW_NS) || is_low_and_hot) && !self.asleep {
            // As registers are cleared, the UVIO flag is lost (DS 8.4.6.7.2)
            self.power_down();
            self.clear_bits(regs::DEV_IR, DEV_UVIO);
            self.set_bits(regs::DEV_IR, DEV_SMS);
        }
        if self.asleep || self.vio_low_since.is_some() || self.reset_since.is_some() {
            return;
        }

        if let Some((mode, at)) = self.next_mode
            && now >= at
        {
            self.enter_mode(mode);
            if self.asleep
                && let Some(flag) = self.wake_at_once
            {
                self.wake(flag);
            }
        }
        if self.mode() == modes::MODE_SLEEP && self.is_bus_silent() {
            return self.power_down();
        }
        let modes = self.raw(regs::MODES);
        let timeout = [60, 600, 3000, 6000][(modes >> 28 & 0b11) as usize] * MS;
        if is_over(self.watchdog_since, timeout) {
            self.watchdog_since = None;
            self.watchdog_pulse_since = Some(now);
            self.set_bits(regs::DEV_IR, DEV_WDTO);
            self.set_bits(regs::MODES, modes::WD_BIT_SET);
            if modes >> 16 & 0b11 == 0b01 {
                self.enter_mode(modes::MODE_STANDBY);
            }
        }
        match self.recovering_until {
            Some(at) if now >= at => {
                self.recovering_until = None;
                self.regs.insert(regs::ECR, 0);
                self.update_error_state();
                self.send_pending();
            }
            // ECR.REC counts the idle periods, each of which is shown as a bit 0 error (note under DS table 39)
            Some(at) => {
                let count = (BUS_OFF_RECOVERY_NS - (at - now)) / BUS_IDLE_NS;
                if count > 0 && !self.is_bus_dominant {
                    self.regs.insert(regs::ECR, (count as u32 & 0x7F) << 8);
                    self.clear_bits(regs::PSR, 0b111);
                    self.set_bits(regs::PSR, 5);
                }
            }
            None => {}
        }

        // Measured: once per silence, also if the flag is cleared, and only after normal mode. Unlike in DS 8.4.5,
        // not after a wake-up.
        if self.was_normal && self.is_bus_silent() && self.silence_flagged_at.is_none() {
            self.silence_flagged_at = Some(now);
            self.set_bits(regs::DEV_IR, DEV_CANSLNT);
        }
        if modes & modes::FAIL_SAFE != 0
            && self.raw(regs::DEV_IR) & DEV_CANSLNT != 0
            && is_over(self.silence_flagged_at, INACTIVE_NS)
        {
            self.enter_mode(modes::MODE_SLEEP);
        } else if is_over(self.inactive_since, INACTIVE_NS) {
            self.power_down();
            self.wake_error = true;
        }
    }
}

/// Sending.
impl State {
    fn dedicated_tx_buffers(&self) -> u32 {
        self.raw(regs::TXBC) >> 16 & 0x3F
    }

    fn shared_tx_buffers(&self) -> u32 {
        self.raw(regs::TXBC) >> 24 & 0x3F
    }

    fn is_tx_queue(&self) -> bool {
        self.raw(regs::TXBC) & 1 << 30 != 0
    }

    /// The buffers of the TX FIFO, starting with the next to be written.
    fn tx_fifo(&self) -> impl Iterator<Item = u32> + use<> {
        let (first, put, shared) = (
            self.dedicated_tx_buffers(),
            self.put_index,
            self.shared_tx_buffers(),
        );
        (0..shared).map(move |i| first + (put + i) % shared)
    }

    /// DS table 64. The free level and the get index are only given for a FIFO.
    fn tx_queue_status(&self) -> u32 {
        let pending = self.raw(regs::TXBRP);
        let is_free = |buffer: &u32| pending & 1 << buffer == 0;
        if self.shared_tx_buffers() == 0 {
            return 0;
        }
        if self.is_tx_queue() {
            let first = self.dedicated_tx_buffers();
            let free = (first..first + self.shared_tx_buffers()).find(is_free);
            return free.map_or(1 << 21, |buffer| buffer << 16);
        }
        let put = self.tx_fifo().next().unwrap();
        let free = self.tx_fifo().take_while(is_free).count() as u32;
        let get = self.tx_fifo().find(|b| !is_free(b)).unwrap_or(put);
        u32::from(free == 0) << 21 | put << 16 | get << 8 | free
    }

    fn request_transmission(&mut self, buffers: u32) {
        let end = self.dedicated_tx_buffers() + self.shared_tx_buffers();
        assert_eq!(u64::from(buffers) >> end, 0, "no such buffer");
        assert_eq!(self.raw(regs::TXBRP) & buffers, 0, "buffer in use");
        // The buffers of a FIFO have to be requested in turn
        let shared = buffers >> self.dedicated_tx_buffers() << self.dedicated_tx_buffers();
        if shared != 0 && !self.is_tx_queue() {
            let count = shared.count_ones();
            let turn: u32 = self.tx_fifo().take(count as usize).map(|b| 1 << b).sum();
            assert_eq!(shared, turn, "out of turn");
            self.put_index = (self.put_index + count) % self.shared_tx_buffers();
        }
        self.set_bits(regs::TXBRP, buffers);
        self.clear_bits(regs::TXBTO, buffers);
        self.clear_bits(regs::TXBCF, buffers);
        self.send_pending();
    }

    /// A frame that is on the bus is completed first (DS table 66).
    fn request_cancellation(&mut self, buffers: u32) {
        let end = self.dedicated_tx_buffers() + self.shared_tx_buffers();
        let buffers = buffers & ((1_u64 << end) - 1) as u32; // The others are ignored (DS table 68)
        let sending = self.transmitting.map_or(0, |buffer| 1 << buffer);
        self.cancelling |= buffers & sending;
        self.finish_cancellation(buffers & !sending);
    }

    fn finish_cancellation(&mut self, buffers: u32) {
        self.cancelling &= !buffers;
        self.clear_bits(regs::TXBRP, buffers);
        self.set_bits(regs::TXBCF, buffers);
        if self.raw(regs::TXBCIE) & buffers != 0 {
            self.set_bits(regs::IR, IR_TCF);
        }
    }

    /// Whether the controller takes part in the bus.
    fn is_running(&self) -> bool {
        self.get(regs::CCCR) & cccr::INIT == 0 && self.raw(regs::PSR) & PSR_BO == 0
    }

    fn is_loopback(&self) -> bool {
        self.raw(regs::TEST) & 1 << 4 != 0
    }

    fn can_transmit(&self) -> bool {
        let control = self.raw(regs::CCCR);
        self.is_running()
            && control & cccr::ASM == 0
            && (control & cccr::MON == 0 || self.is_loopback())
            && self.raw(regs::TEST) >> 5 & 0b11 == 0
    }

    /// The buffer that is sent next: the lowest ID of the dedicated buffers and the queue or, of a FIFO, the oldest
    /// frame (UG 4.2.8, DS table 66). With the same ID, the lowest buffer.
    fn next_to_send(&self) -> Option<u32> {
        let pending = self.raw(regs::TXBRP);
        let is_pending = |buffer: &u32| pending & 1 << buffer != 0;
        let first = self.dedicated_tx_buffers();
        let shared: Vec<u32> = if self.is_tx_queue() {
            (first..first + self.shared_tx_buffers()).collect()
        } else {
            self.tx_fifo().find(is_pending).into_iter().collect()
        };
        (0..first)
            .chain(shared)
            .filter(is_pending)
            .min_by_key(|&buffer| {
                let word = self.raw(regs::MRAM + self.tx_buffer_offset(buffer));
                // As in arbitration: the first 11 bits, and then an 11-bit ID wins
                let is_extended = word & 1 << 30 != 0;
                let rest = if is_extended { word & 0x3_FFFF } else { 0 };
                (word >> 18 & 0x7FF, is_extended, rest, buffer)
            })
    }

    fn tx_buffer_offset(&self, buffer: u32) -> u16 {
        let size = 8 + ELEMENT_DATA[(self.raw(regs::TXESC) & 7) as usize];
        self.raw(regs::TXBC) as u16 + buffer as u16 * size
    }

    /// The frame in a TX buffer with its message marker, if there is to be an event for it. `None` if the message RAM
    /// has an error.
    fn load_tx_buffer(&mut self, buffer: u32) -> Option<(BusFrame, Option<u32>)> {
        let offset = self.tx_buffer_offset(buffer);
        let header = [self.load_word(offset)?, self.load_word(offset + 4)?];
        let is_fd = header[1] & 1 << 21 != 0;
        let control = self.raw(regs::CCCR);
        assert!(!is_fd || control & cccr::FDOE != 0, "CAN FD is off");
        let brs = is_fd && header[1] & 1 << 20 != 0;
        assert!(
            !brs || control & cccr::BRSE != 0,
            "bit rate switching is off"
        );

        let code = (header[1] >> 16 & 0xF) as usize;
        let length = if is_fd {
            LENGTHS[code]
        } else {
            LENGTHS[code].min(8)
        };
        // At least two data words must have been written, or their ECC is not valid (DS 8.5)
        let words = length.div_ceil(4).max(2) as u16;
        let mut data = Vec::new();
        for word in 0..words {
            data.extend(self.load_word(offset + 8 + word * 4)?.to_le_bytes());
        }
        data.truncate(length);
        let frame = BusFrame {
            id: if header[0] & 1 << 30 != 0 {
                Id::Extended(header[0] & 0x1FFF_FFFF)
            } else {
                Id::Standard((header[0] >> 18 & 0x7FF) as u16)
            },
            remote: header[0] & 1 << 29 != 0,
            fd: is_fd,
            brs,
            esi: is_fd && (header[0] & 1 << 31 != 0 || self.raw(regs::PSR) & PSR_EP != 0),
            data,
        };
        assert!(!(is_fd && frame.remote), "CAN FD has no remote frames");
        Some((frame, (header[1] & 1 << 23 != 0).then_some(header[1] >> 24)))
    }

    fn send_pending(&mut self) {
        if !self.bus_busy {
            self.send_up_to(32);
        }
    }

    fn send_up_to(&mut self, limit: usize) {
        for _ in 0..limit {
            if !self.start_transmission() {
                return;
            }
            self.end_transmission(true);
        }
    }

    /// Returns whether a frame is on the bus.
    fn start_transmission(&mut self) -> bool {
        if self.transmitting.is_none() && self.can_transmit() {
            self.transmitting = self.next_to_send();
        }
        self.transmitting.is_some()
    }

    fn end_transmission(&mut self, is_acknowledged: bool) {
        let buffer = self.transmitting.take().expect("a frame is on the bus");
        let bit = 1 << buffer;
        // If not successful, it is not repeated in this case (DS table 66)
        let is_single_shot = self.raw(regs::CCCR) & cccr::DAR != 0;
        let is_cancelled = self.cancelling & bit != 0;
        // A message RAM error stops the controller, and the frame stays pending
        let Some((frame, marker)) = self.load_tx_buffer(buffer) else {
            return;
        };
        if !is_acknowledged {
            self.bus_error(3, true, false);
            if is_cancelled || is_single_shot {
                self.finish_cancellation(bit);
            }
            return;
        }

        self.clear_bits(regs::TXBRP, bit);
        self.set_bits(regs::TXBTO, bit);
        if self.raw(regs::TXBTIE) & bit != 0 {
            self.set_bits(regs::IR, IR_TC);
        }
        if is_cancelled {
            self.finish_cancellation(bit);
        }
        if buffer >= self.dedicated_tx_buffers()
            && !self.is_tx_queue()
            && self.raw(regs::TXBRP) >> self.dedicated_tx_buffers() == 0
        {
            self.set_bits(regs::IR, IR_TFE);
        }
        self.frame_completed(&frame, true);
        if let Some(marker) = marker {
            // Without retransmission it is always marked as sent despite a cancellation (UG table 14, also measured)
            let kind = if is_cancelled || is_single_shot {
                0b10
            } else {
                0b01
            };
            self.store_event(&frame, marker << 24 | kind << 22);
        }
        if self.is_loopback() {
            self.filter(&frame);
        }
        // The internal loopback leaves the bus alone (DS table 31, MON)
        if self.raw(regs::CCCR) & cccr::MON == 0 {
            self.sent.push(frame);
        }
    }

    /// The controller stops. A frame that is on the bus is aborted.
    fn halt(&mut self) {
        if self.transmitting.take().is_some() {
            self.finish_cancellation(self.cancelling);
        }
    }

    fn store_event(&mut self, frame: &BusFrame, header1: u32) {
        if let Some(index) = self.push(EVENT_FIFO) {
            let offset = self.raw(regs::TXEFC) as u16 + index * 8;
            self.store_header(offset, frame, header1);
        }
    }
}

/// Bus errors.
impl State {
    /// A frame was sent or received without error (DS table 39).
    fn frame_completed(&mut self, frame: &BusFrame, is_transmitter: bool) {
        // Measured: nothing of the internal loopback reaches the bus
        if !(self.is_loopback() && self.raw(regs::CCCR) & cccr::MON != 0) {
            self.restart_silence_timer();
            self.is_bus_normal = true;
        }
        self.clear_bits(regs::PSR, if frame.brs { 0b111 << 8 } else { 0b111 });
        if frame.fd && !is_transmitter {
            self.clear_bits(regs::PSR, PSR_RBRS | PSR_RESI);
            let flags = u32::from(frame.brs) << 12 | u32::from(frame.esi) << 11;
            self.set_bits(regs::PSR, PSR_RFDF | flags);
        }
        let (counter, shift) = if is_transmitter { (0xFF, 0) } else { (0x7F, 8) };
        let counters = self.raw(regs::ECR);
        if !is_transmitter && counters & ECR_RP != 0 {
            self.clear_bits(regs::ECR, ECR_RP); // From 128 to 127
        } else if counters >> shift & counter > 0 {
            self.regs.insert(regs::ECR, counters - (1 << shift));
        }
        self.update_error_state();
    }

    /// An error with this code (DS table 39).
    fn bus_error(&mut self, code: u32, is_transmitter: bool, is_data_phase: bool) {
        let (shift, flag) = if is_data_phase {
            (8, IR_PED)
        } else {
            (0, IR_PEA)
        };
        self.clear_bits(regs::PSR, 0b111 << shift);
        self.set_bits(regs::PSR, code << shift);
        self.set_bits(regs::IR, flag);
        self.restart_silence_timer();

        let counters = self.raw(regs::ECR);
        let (mut transmit, mut receive) = (counters & 0xFF, counters >> 8 & 0x7F);
        let logged = counters >> 16 & 0xFF;
        if logged == 0xFF {
            self.set_bits(regs::IR, IR_ELO);
        }
        // In restricted operation the first two do not count (note under DS table 38). A missing acknowledgement alone
        // does not lead to bus-off.
        let is_passive = self.raw(regs::PSR) & PSR_EP != 0;
        let mut receive_passive = counters & ECR_RP;
        if self.raw(regs::CCCR) & cccr::ASM == 0 {
            if !is_transmitter {
                // At 128 it stays at 127 and the bit next to it is set (DS table 38)
                if receive == 127 {
                    receive_passive = ECR_RP;
                }
                receive = (receive + 1).min(127);
            } else if !(code == 3 && is_passive) {
                transmit += 8;
            }
        }
        let logged = (logged + 1).min(0xFF);
        if transmit > 0xFF {
            return self.go_bus_off();
        }
        let counters = logged << 16 | receive_passive | receive << 8 | transmit;
        self.regs.insert(regs::ECR, counters);
        self.update_error_state();
    }

    /// Set the state that follows from the error counters, and flag the changes (DS tables 39 and 42).
    fn update_error_state(&mut self) {
        let counters = self.raw(regs::ECR);
        let (transmit, receive) = (counters & 0xFF, counters >> 8 & 0x7F);
        let is_passive = transmit >= 128 || counters & ECR_RP != 0;
        self.set_error_state(false, is_passive, transmit >= 96 || receive >= 96);
    }

    fn set_error_state(&mut self, is_off: bool, is_passive: bool, is_warning: bool) {
        for (is_set, state, flag) in [
            (is_off, PSR_BO, IR_BO),
            (is_passive, PSR_EP, IR_EP),
            (is_warning, PSR_EW, IR_EW),
        ] {
            if is_set != (self.raw(regs::PSR) & state != 0) {
                self.set_bits(regs::IR, flag);
            }
            self.clear_bits(regs::PSR, state);
            self.set_bits(regs::PSR, if is_set { state } else { 0 });
        }
    }

    /// The controller stops by itself, until CCCR.INIT is cleared (note under DS table 39).
    fn go_bus_off(&mut self) {
        self.set_error_state(true, true, true);
        self.halt();
        self.set_bits(regs::CCCR, cccr::INIT);
        self.is_bus_normal = false;
    }
}

/// Message RAM and FIFOs.
impl State {
    /// Write a word at an offset in the message RAM.
    fn store_word(&mut self, offset: u16, value: u32) {
        // The real device continues at the start (UG 4.2)
        assert!(
            offset < regs::MRAM_SIZE,
            "past the message RAM: {offset:#X}"
        );
        let address = regs::MRAM + offset;
        self.regs.insert(address, value);
        self.corrupted.remove(&address);
        self.flipped.remove(&address);
        let test = self.raw(regs::ECC_TEST);
        if test & 1 << 12 != 0 {
            assert!(test >> 16 & 0x3F <= 38, "no such bit");
            self.flipped.insert(address);
        }
    }

    /// The CAN controller reads a word. An uncorrectable error stops it (DS table 42, BEU).
    fn load_word(&mut self, offset: u16) -> Option<u32> {
        assert!(
            offset < regs::MRAM_SIZE,
            "past the message RAM: {offset:#X}"
        );
        let address = regs::MRAM + offset;
        self.check_word(address);
        if self.flipped.contains(&address) {
            self.set_bits(regs::IR, IR_BEC);
        }
        if self.corrupted.contains(&address) {
            self.set_bits(regs::IR, IR_BEU);
            self.set_bits(regs::CCCR, cccr::INIT);
            self.halt();
            return None;
        }
        Some(self.raw(address))
    }

    /// What reading a word flags in the device's registers.
    fn check_word(&mut self, address: u16) {
        if self.corrupted.contains(&address) {
            self.set_bits(regs::DEV_IR, DEV_ECCERR);
        }
        if self.flipped.contains(&address) {
            self.set_bits(regs::ECC_TEST, 1 << 11);
        }
    }

    /// The start and length of each section of the message RAM (UG 4.2). The number of RX buffers is not in a register.
    fn memory_sections(&self) -> Vec<(u32, u32)> {
        let data = |register: u16, shift: u32| {
            8 + u32::from(ELEMENT_DATA[(self.raw(register) >> shift & 7) as usize])
        };
        let section = |register: u16, largest: u32, bytes: u32| {
            let value = self.raw(register);
            let count = value >> 16 & 0xFF;
            assert!(count <= largest, "too many elements, {register:#06X}");
            (value & 0xFFFC, count * bytes)
        };
        let buffers = self.dedicated_tx_buffers() + self.shared_tx_buffers();
        assert!(buffers <= 32, "too many TX buffers");
        let mut sections = vec![
            section(regs::SIDFC, 128, 4),
            section(regs::XIDFC, 64, 8),
            section(regs::RXF0C, 64, data(regs::RXESC, 0)),
            section(regs::RXF1C, 64, data(regs::RXESC, 4)),
            section(regs::TXEFC, 32, 8),
            (
                self.raw(regs::TXBC) & 0xFFFC,
                buffers * data(regs::TXESC, 0),
            ),
        ];
        sections.retain(|(_, length)| *length > 0);
        sections
    }

    /// The device does not check this, and would overwrite one section with another (UG 4.2).
    fn check_memory_layout(&self) {
        let mut sections = self.memory_sections();
        sections.sort_unstable();
        sections.push((regs::MRAM_SIZE.into(), 0));
        for pair in sections.windows(2) {
            let (start, length) = pair[0];
            assert!(start + length <= pair[1].0, "sections overlap: {pair:?}");
        }
    }

    /// DS tables 56, 60 and 74. Only the get index and the fill level are stored.
    fn fifo_status(&self, fifo: Fifo) -> u32 {
        let value = self.raw(fifo.status);
        let size = self.raw(fifo.control) >> 16 & 0x7F;
        let (get, fill) = (value >> 8 & 0x3F, value & 0x7F);
        let is_lost = self.raw(regs::IR) >> (fifo.flags + 3) & 1;
        let is_full = size > 0 && fill == size;
        let put = if size > 0 { (get + fill) % size } else { 0 };
        is_lost << 25 | u32::from(is_full) << 24 | put << 16 | value
    }

    /// Reserve an element in a FIFO.
    fn push(&mut self, fifo: Fifo) -> Option<u16> {
        let control = self.raw(fifo.control);
        let (size, watermark) = (control >> 16 & 0x7F, control >> 24 & 0x7F);
        let value = self.raw(fifo.status);
        let (mut get, mut fill) = (value >> 8 & 0x3F, value & 0x7F);
        if fill >= size {
            let is_overwriting = control & regs::RXFC_OVERWRITE != 0;
            if size == 0 || !is_overwriting {
                self.set_bits(regs::IR, 1 << (fifo.flags + 3));
                return None;
            }
            get = (get + 1) % size;
            fill -= 1;
        } else {
            // Flagged when the level is reached, but not while it stays above
            let is_reached = |level: u32| u32::from(level > 0 && fill + 1 == level);
            let flags = is_reached(watermark) << 1 | is_reached(size) << 2;
            self.set_bits(regs::IR, flags << fifo.flags);
        }
        self.set_bits(regs::IR, 1 << fifo.flags);
        self.regs.insert(fifo.status, get << 8 | (fill + 1));
        Some(((get + fill) % size) as u16)
    }

    /// Release the elements of a FIFO up to this one.
    fn acknowledge(&mut self, fifo: Fifo, index: u32) {
        let value = self.raw(fifo.status);
        let (get, fill) = (value >> 8 & 0x3F, value & 0x7F);
        let size = self.raw(fifo.control) >> 16 & 0x7F;
        let count = (index + size - get) % size + 1;
        assert!(count <= fill, "released more than there is");
        self.regs
            .insert(fifo.status, ((index + 1) % size) << 8 | (fill - count));
        if fill == count && self.timeout_fifo() == Some(fifo) {
            self.preset_timeout();
        }
    }

    /// The FIFO that controls the timeout counter.
    fn timeout_fifo(&self) -> Option<Fifo> {
        match self.raw(regs::TOCC) >> 1 & 0b11 {
            0b00 => None,
            0b01 => Some(EVENT_FIFO),
            fifo => Some(RX_FIFOS[fifo as usize - 2]),
        }
    }

    fn preset_timeout(&mut self) {
        let period = self.raw(regs::TOCC) >> 16;
        self.regs.insert(regs::TOCV, period);
    }

    /// 0b01 for the bit time counter and 0b10 for the prescaler. Otherwise all timestamps are 0 (DS table 33).
    fn timestamp_source(&self) -> u32 {
        self.raw(regs::TSCC) & 0b11
    }

    /// The first two words of an RX or TX event element, with the timestamp (UG tables 10 and 14).
    fn store_header(&mut self, offset: u16, frame: &BusFrame, header1: u32) {
        let (id, extended) = match frame.id {
            Id::Standard(id) => (u32::from(id) << 18, 0),
            Id::Extended(id) => (id, 1 << 30),
        };
        let flags = u32::from(frame.remote) << 29 | u32::from(frame.esi) << 31;
        self.store_word(offset, id | extended | flags);
        let length = LENGTHS.iter().position(|&l| l == frame.data.len()).unwrap() as u32;
        let flags = u32::from(frame.fd) << 21 | u32::from(frame.brs) << 20 | length << 16;
        self.store_word(offset + 4, header1 | flags | self.raw(regs::TSCV));
    }
}

/// Receiving.
impl State {
    /// A frame from another node.
    fn receive(&mut self, frame: &BusFrame) {
        if self.unpowered.is_some() || self.vio_low_since.is_some() {
            return;
        }
        if self.mode() != modes::MODE_NORMAL {
            self.silent_since = self.now;
            self.silence_flagged_at = None;
            return self.wake(DEV_CANINT);
        }
        if !self.is_running() || self.is_loopback() {
            return;
        }
        if frame.fd && self.raw(regs::CCCR) & cccr::FDOE == 0 {
            return self.bus_error(2, false, false); // Answered with an error frame (DS table 31)
        }
        self.frame_completed(frame, false);
        self.filter(frame);
    }

    /// Store a frame where the filters say.
    fn filter(&mut self, frame: &BusFrame) {
        let gfc = self.raw(regs::GFC);
        let (extended, id) = match frame.id {
            Id::Standard(id) => (false, u32::from(id)),
            Id::Extended(id) => (true, id),
        };
        if frame.remote && gfc & (if extended { 1 } else { 2 }) != 0 {
            return;
        }

        let list = self.raw(if extended { regs::XIDFC } else { regs::SIDFC });
        let mut priority = false;
        for index in 0..(list >> 16) as u16 {
            let offset = list as u16 + index * if extended { 8 } else { 4 };
            let Some(word) = self.load_word(offset) else {
                return;
            };
            let (kind, action, id1, id2) = if extended {
                let Some(word1) = self.load_word(offset + 4) else {
                    return;
                };
                let (id1, id2) = (word & 0x1FFF_FFFF, word1 & 0x1FFF_FFFF);
                (word1 >> 30, word >> 29, id1, id2)
            } else {
                let id1 = word >> 16 & 0x7FF;
                (word >> 30, word >> 27 & 7, id1, word & 0x7FF)
            };
            let masked = if extended {
                id & self.raw(regs::XIDAM)
            } else {
                id
            };
            let matches = match (action, kind) {
                (0, _) => false,
                // Measured: a buffer with an unread frame is locked, as Bosch describes it. UG 4.2.6 says that the
                // frame is overwritten.
                (7, _) => masked == id1 && !self.is_unread(id2 & 0x3F),
                (_, 0) => (id1..=id2).contains(&masked),
                (_, 1) => masked == id1 || masked == id2,
                (_, 2) => masked & id2 == id1 & id2,
                _ => extended && (id1..=id2).contains(&id),
            };
            if !matches {
                continue;
            }
            priority |= (4..=6).contains(&action);
            let header1 = u32::from(index) << 24;
            let stored = match action {
                1 | 5 => self.store(frame, header1, 0),
                2 | 6 => self.store(frame, header1, 1),
                3 => return,
                7 => return self.store_in_buffer(frame, header1, id2),
                _ => {
                    self.set_priority(extended, index, 0);
                    continue;
                }
            };
            if priority {
                self.set_priority(extended, index, stored);
            }
            return;
        }

        let fifo = gfc >> (if extended { 2 } else { 4 }) & 0b11;
        if fifo <= 1 {
            self.store(frame, 1 << 31, fifo);
        }
    }

    fn set_priority(&mut self, extended: bool, filter: u16, storage: u32) {
        let value = u32::from(extended) << 15 | u32::from(filter) << 8 | storage;
        self.regs.insert(regs::HPMS, value);
        self.set_bits(regs::IR, IR_HPM);
    }

    /// Returns the storage indicator and index as in HPMS.
    fn store(&mut self, frame: &BusFrame, header1: u32, number: u32) -> u32 {
        let fifo = RX_FIFOS[number as usize];
        let Some(index) = self.push(fifo) else {
            return 0b01 << 6;
        };
        let size = ELEMENT_DATA[(self.raw(regs::RXESC) >> (4 * number) & 7) as usize];
        let offset = self.raw(fifo.control) as u16 + index * (8 + size);
        self.store_at(offset, frame, header1, size);
        (0b10 + number) << 6 | u32::from(index)
    }

    /// Whether an RX buffer has a frame that has not been read (DS table 53).
    fn is_unread(&self, buffer: u32) -> bool {
        self.raw(new_data_register(buffer)) & 1 << (buffer % 32) != 0
    }

    fn store_in_buffer(&mut self, frame: &BusFrame, header1: u32, id2: u32) {
        let index = id2 & 0x3F;
        let size = ELEMENT_DATA[(self.raw(regs::RXESC) >> 8 & 7) as usize];
        let start = (self.raw(regs::RXBC) & 0xFFFC) + index * u32::from(8 + size);
        let end = start + u32::from(8 + size);
        let is_free = |&(other, length): &(u32, u32)| end <= other || other + length <= start;
        assert!(
            self.memory_sections().iter().all(is_free),
            "RX buffer {index} overlaps another section"
        );
        self.store_at(start as u16, frame, header1, size);
        // Debug message A, B or C, which are counted in this order instead of having a new data flag (DS table 60)
        let message = id2 >> 9 & 0b11;
        if message != 0 {
            self.debug_messages = match message {
                1 => 1,
                _ if message == self.debug_messages + 1 => message,
                _ => 0,
            };
            return;
        }
        self.set_bits(new_data_register(index), 1 << (index % 32));
        self.set_bits(regs::IR, IR_DRX);
    }

    fn store_at(&mut self, offset: u16, frame: &BusFrame, header1: u32, size: u16) {
        self.store_header(offset, frame, header1);
        if frame.remote {
            return;
        }
        let mut data = frame.data.clone();
        data.truncate(size.into());
        data.resize(data.len().next_multiple_of(4), 0xEE); // Bytes past the length are undefined
        for (word, bytes) in (8..).step_by(4).zip(data.as_chunks::<4>().0) {
            self.store_word(offset + word, u32::from_le_bytes(*bytes));
        }
    }
}

pub type Driver = Tcan455x<SimSpi, SimReset, SimDelay>;

/// A configured device in normal mode.
pub fn on_bus(config: Config) -> (Sim, Driver) {
    let sim = Sim::new();
    let mut tcan = sim.driver_with(config);
    tcan.configure().unwrap();
    tcan.set_mode(Mode::Normal).unwrap();
    (sim, tcan)
}

impl Sim {
    /// A device that was just powered on.
    pub fn new() -> Self {
        let mut state = State::default();
        state.reset();
        Self(Rc::new(RefCell::new(state)))
    }

    pub fn driver(&self) -> Driver {
        self.driver_with(CONFIG)
    }

    pub fn driver_with(&self, config: Config) -> Driver {
        Tcan455x::new(
            SimSpi(self.clone()),
            SimReset(self.clone()),
            SimDelay(self.clone()),
            config,
        )
    }

    /// A driver whose transactions wait both before and after the device executes them.
    pub fn async_driver(&self, config: Config) -> crate::Tcan455x<AsyncSim, SimReset, AsyncSim> {
        let device = AsyncSim(self.clone());
        let delay = AsyncSim(self.clone());
        crate::Tcan455x::new(device, SimReset(self.clone()), delay, config)
    }

    /// The numbers of SPI transactions and bytes so far.
    pub fn traffic(&self) -> (usize, usize) {
        self.0.borrow().traffic
    }

    /// The value that reading a register or message RAM word gives, without the effects of reading it.
    pub fn reg(&self, address: u16) -> u32 {
        self.0.borrow().get(address)
    }

    /// Set the stored value of a register, which may be different from what is read.
    pub fn set_reg(&self, address: u16, value: u32) {
        self.0.borrow_mut().regs.insert(address, value);
    }

    /// The time in microseconds that the driver has waited or used for SPI transactions, or that was passed.
    pub fn now_us(&self) -> u64 {
        self.0.borrow().now / US
    }

    /// Time passes on the device, without the driver doing anything.
    pub fn pass_time(&self, ms: u64) {
        let mut state = self.0.borrow_mut();
        // Short enough steps for the timers that start when another one ends
        for _ in 0..ms.div_ceil(10) {
            state.pass(10 * MS);
        }
    }

    /// Cut the power, or turn it on again, after which the configuration is lost.
    pub fn set_unpowered(&self, level: Option<u8>) {
        let mut state = self.0.borrow_mut();
        state.unpowered = level;
        if level.is_none() {
            state.reset();
        }
    }

    /// Every read returns this byte, but writes work.
    pub fn set_stuck_output(&self, level: Option<u8>) {
        self.0.borrow_mut().stuck_output = level;
    }

    /// Too hot, or no longer. The thermal shutdown ends normal mode and prevents it for at least 300 ms (DS 8.4.6.6).
    pub fn set_hot(&self, hot: bool) {
        let mut state = self.0.borrow_mut();
        state.is_hot = hot;
        if hot {
            state.shut_down_until = Some(state.now + THERMAL_SHUTDOWN_NS);
            state.set_bits(regs::DEV_IR, DEV_TSD);
            state.next_mode = None;
            if state.mode() == modes::MODE_NORMAL {
                state.enter_mode(modes::MODE_STANDBY);
            }
        }
    }

    pub fn set_refuse_sleep(&self, refuse: bool) {
        self.0.borrow_mut().refuse_sleep = refuse;
    }

    /// After this many more transactions one fails, either after the device has `executed` it or without that.
    pub fn fail_after(&self, transactions: usize, executed: bool) {
        let mut state = self.0.borrow_mut();
        state.failure = Some((state.traffic.0 + transactions + 1, executed));
    }

    /// Whether the transaction chosen with [`fail_after`](Self::fail_after) has failed. If not, it no longer will.
    pub fn has_failed(&self) -> bool {
        self.0.borrow_mut().failure.take().is_none()
    }

    pub fn set_disconnected(&self, disconnected: bool) {
        self.0.borrow_mut().is_disconnected = disconnected;
    }

    /// The driver reads these bits of a register as in `value`, whatever it writes. An empty mask ends this.
    pub fn set_stuck(&self, address: u16, mask: u32, value: u32) {
        self.0.borrow_mut().stuck.insert(address, (mask, value));
    }

    /// While the bus is busy, frames to send stay pending.
    pub fn set_bus_busy(&self, busy: bool) {
        let mut state = self.0.borrow_mut();
        state.bus_busy = busy;
        state.send_pending();
    }

    /// The bus takes this many frames, even if it is busy otherwise.
    pub fn send_frames(&self, count: usize) {
        self.0.borrow_mut().send_up_to(count);
    }

    /// The next frame starts, even if the bus is busy otherwise. Returns whether there is one.
    pub fn start_frame(&self) -> bool {
        self.0.borrow_mut().start_transmission()
    }

    /// The frame on the bus ends, acknowledged by another node or not.
    pub fn end_frame(&self, acknowledged: bool) {
        self.0.borrow_mut().end_transmission(acknowledged);
    }

    pub fn sent(&self) -> Vec<BusFrame> {
        self.0.borrow().sent.clone()
    }

    /// The timestamp counter reaches this value, after a wraparound if it was past it.
    pub fn set_timestamp(&self, timestamp: u16) {
        let mut state = self.0.borrow_mut();
        assert!(
            matches!(state.timestamp_source(), 0b01 | 0b10),
            "timestamps are off"
        );
        if u32::from(timestamp) < state.raw(regs::TSCV) {
            state.set_bits(regs::IR, IR_TSW);
        }
        state.regs.insert(regs::TSCV, timestamp.into());
    }

    /// Enough time passes for the timeout counter to reach zero, if it is running (DS table 35).
    pub fn expire_timeout(&self) {
        let mut state = self.0.borrow_mut();
        assert_ne!(
            state.raw(regs::TOCC) & TOCC_ETOC,
            0,
            "there is a timeout counter"
        );
        let is_empty = state
            .timeout_fifo()
            .is_some_and(|fifo| state.raw(fifo.status) & 0x7F == 0);
        if !is_empty && state.raw(regs::TOCV) != 0 {
            state.regs.insert(regs::TOCV, 0);
            state.set_bits(regs::IR, IR_TOO);
        }
    }

    /// How many times RST was pulsed.
    pub fn resets(&self) -> usize {
        self.0.borrow().resets
    }

    pub fn watchdog_feeds(&self) -> usize {
        self.0.borrow().watchdog_feeds
    }

    /// The microcontroller changes the level of GPIO1, which can be the input of the watchdog (DS 8.4.6.1).
    pub fn toggle_gpio1(&self) {
        let mut state = self.0.borrow_mut();
        if state.raw(regs::MODES) >> 14 & 0b11 == 0b10 {
            state.feed_watchdog();
        }
    }

    /// Power-cycle the device: the configuration is lost.
    pub fn power_cycle(&self) {
        self.0.borrow_mut().reset();
    }

    /// Whether it is in sleep mode with SPI off.
    pub fn is_asleep(&self) -> bool {
        self.0.borrow().asleep
    }

    /// Wake the device from sleep, by the bus or the WAKE pin.
    pub fn wake(&self, by_bus: bool) {
        assert!(self.is_asleep());
        if by_bus {
            self.receive(0x7FF, &[]);
        } else {
            self.wake_pin_edge(true);
        }
        assert!(!self.is_asleep());
    }

    /// From now on, the bus or the WAKE pin wakes the device as soon as it is asleep. Measured with a TCAN4550 while
    /// another node was sending: it never stopped answering for long enough to notice.
    pub fn set_wake_at_once(&self, by_bus: bool) {
        let flag = if by_bus { DEV_CANINT } else { DEV_LWU };
        self.0.borrow_mut().wake_at_once = Some(flag);
    }

    /// The level at the WAKE pin changes (DS table 15, WAKE_CONFIG).
    pub fn wake_pin_edge(&self, is_rising: bool) {
        let mut state = self.0.borrow_mut();
        let edges = state.raw(regs::MODES) >> 30;
        if edges & if is_rising { 0b01 } else { 0b10 } != 0 {
            state.wake(DEV_LWU);
        }
    }

    /// A VSUP dip: the device drops to standby and flags it, but keeps its configuration (DS 8.4.6.7.1).
    pub fn undervoltage(&self) {
        let mut state = self.0.borrow_mut();
        state.set_bits(regs::DEV_IR, DEV_UVSUP);
        state.enter_mode(modes::MODE_STANDBY);
    }

    /// VIO is too low: SPI is off and the CAN controller loses its configuration (DS 8.4.6.7.2, note in figure 23).
    pub fn set_vio_low(&self, low: bool) {
        let mut state = self.0.borrow_mut();
        if low {
            state.enter_mode(modes::MODE_STANDBY);
            state.reset_controller();
            state.vio_low_since = Some(state.now);
        } else {
            state.vio_low_since = None;
            state.watchdog_since = state.watchdog_since.map(|_| state.now);
            if !state.asleep {
                state.set_bits(regs::DEV_IR, DEV_UVIO);
            }
        }
    }

    /// The device goes to sleep because of a fault.
    pub fn fall_asleep(&self) {
        let mut state = self.0.borrow_mut();
        state.enter_mode(modes::MODE_SLEEP);
        state.set_bits(regs::DEV_IR, DEV_SMS);
    }

    /// Too many errors while sending.
    pub fn bus_off(&self) {
        self.0.borrow_mut().go_bus_off();
    }

    /// An error on the bus, with its code (DS table 39), while another node sends.
    pub fn bus_error(&self, code: u32, is_data_phase: bool) {
        self.0.borrow_mut().bus_error(code, false, is_data_phase);
    }

    /// The device receives a frame of a protocol that it does not know (DS table 39, PXE).
    pub fn protocol_exception(&self) {
        self.0.borrow_mut().set_bits(regs::PSR, PSR_PXE);
    }

    /// The bus is held dominant, or no longer.
    pub fn set_bus_dominant(&self, dominant: bool) {
        let mut state = self.0.borrow_mut();
        state.is_bus_dominant = dominant;
        if dominant {
            state.set_bits(regs::DEV_IR, DEV_CANDOM);
        }
    }

    /// The controller could not read a frame to send in time, and restricted itself (DS table 42, MRAF).
    pub fn ram_access_failure(&self) {
        let mut state = self.0.borrow_mut();
        state.set_bits(regs::CCCR, cccr::ASM);
        state.set_bits(regs::IR, IR_MRAF);
    }

    /// The device saw malformed SPI transactions.
    pub fn spi_error(&self) {
        self.0
            .borrow_mut()
            .set_bits(regs::SPI_STATUS, 1 << 21 | 1 << 16);
    }

    /// Give a message RAM word an uncorrectable error.
    pub fn corrupt_memory(&self, address: u16) {
        self.0.borrow_mut().corrupted.insert(address);
    }

    pub fn corrupted_words(&self) -> usize {
        self.0.borrow().corrupted.len()
    }

    /// The device reports an uncorrectable error, without the CAN controller having read the word.
    pub fn ecc_error(&self) {
        self.0.borrow_mut().set_bits(regs::DEV_IR, DEV_ECCERR);
    }

    /// A classic frame with an 11-bit ID arrives on the bus.
    pub fn receive(&self, id: u16, data: &[u8]) {
        self.receive_frame(&BusFrame::classic(Id::Standard(id), data));
    }

    pub fn receive_frame(&self, frame: &BusFrame) {
        self.0.borrow_mut().receive(frame);
    }

    /// A frame arrives after this many more transactions.
    pub fn receive_after(&self, transactions: usize, frame: BusFrame) {
        let mut state = self.0.borrow_mut();
        let at = state.traffic.0 + transactions;
        state.arriving.push((at, frame));
    }

    /// Whether nINT is asserted (low).
    pub fn interrupt_asserted(&self) -> bool {
        self.0.borrow().is_interrupt_asserted()
    }

    /// Whether GPIO1 is low, as an output (DS table 15 and its notes). `None` if it is an input or used by test mode.
    pub fn gpio1_asserted(&self) -> Option<bool> {
        let state = self.0.borrow();
        let modes = state.raw(regs::MODES);
        if modes >> 14 & 0b11 != 0 || modes & modes::TEST_MODE != 0 {
            return None;
        }
        if !state.is_answering() {
            return Some(false); // Off (DS table 1)
        }
        let voltage = DEV_UVSUP | DEV_UVIO | DEV_TSD;
        Some(match modes >> 10 & 0b11 {
            0b00 => state.has_spi_error(),
            0b01 => state.controller_line(1),
            0b10 => state.raw(regs::DEV_IR) & state.raw(regs::DEV_IE) & voltage != 0,
            _ => unreachable!("reserved"),
        })
    }

    /// Whether GPO2 is low (DS table 15). `None` if it is used by test mode.
    pub fn gpo2_asserted(&self) -> Option<bool> {
        let state = self.0.borrow();
        let modes = state.raw(regs::MODES);
        (modes & modes::TEST_MODE == 0).then(|| match modes >> 22 & 0b11 {
            _ if !state.is_answering() => false, // Off (DS table 1)
            0b00 => false,
            0b01 => state.controller_line(0),
            0b10 => match modes >> 16 & 0b11 {
                // Low as an interrupt
                0b00 => state.raw(regs::DEV_IR) & DEV_WDTO != 0,
                0b10 => state.is_watchdog_pulse(),
                _ => false,
            },
            _ => state.is_interrupt_asserted(),
        })
    }

    /// Whether INH is high, which keeps an external supply on (DS table 15).
    pub fn inhibit_is_high(&self) -> bool {
        let state = self.0.borrow();
        let modes = state.raw(regs::MODES);
        let is_pulsed = modes >> 16 & 0b11 == 0b01 && state.is_watchdog_pulse();
        modes & modes::INH_DIS == 0 && state.is_awake() && !is_pulsed
    }

    /// Whether nWKRQ is low: like INH, or only for wake-up requests (DS table 15).
    pub fn wake_request_asserted(&self) -> bool {
        let state = self.0.borrow();
        if state.raw(regs::MODES) & modes::NWKRQ_WAKE_REQUEST == 0 {
            state.is_awake()
        } else {
            state.get(regs::DEV_IR) & DEV_WKRQ != 0
        }
    }

    fn transaction(&self, bytes: &mut [u8]) -> Result<(), SimError> {
        let mut state = self.0.borrow_mut();
        assert!(!state.selected, "the previous transaction has not ended");
        state.traffic.0 += 1;
        state.traffic.1 += bytes.len();
        // At 18 MHz, the fastest
        state.pass(bytes.len() as u64 * 8 * 1000 / 18);
        let mut result = Ok(());
        if state.is_disconnected {
            return Err(SimError);
        }
        if let Some((number, executed)) = state.failure
            && number == state.traffic.0
        {
            state.failure = None;
            result = Err(SimError);
            if !executed {
                return result;
            }
        }
        if !state.is_answering() {
            bytes.fill(state.unpowered.unwrap_or(0xFF));
            return result;
        }
        state.execute(bytes);
        if let Some(level) = state.stuck_output {
            bytes.fill(level);
        }

        let now = state.traffic.0;
        for (_, frame) in state
            .arriving
            .extract_if(.., |(at, _)| *at <= now)
            .collect::<Vec<_>>()
        {
            state.receive(&frame);
        }
        result
    }
}

impl State {
    fn is_watchdog_pulse(&self) -> bool {
        self.watchdog_pulse_since
            .is_some_and(|since| self.now - since < WATCHDOG_PULSE_NS)
    }

    /// Not in sleep mode, or in the one in which the registers are kept.
    fn is_awake(&self) -> bool {
        !self.asleep && self.mode() != modes::MODE_SLEEP
    }

    /// An SPI transaction (DS 8.5.1, UG 5).
    fn execute(&mut self, bytes: &mut [u8]) {
        assert!(self.reset_since.is_none(), "accessed while RST is high");
        assert!(self.now >= self.ready_at, "accessed too soon after a reset");
        let (header, data) = bytes.split_at_mut(4);
        let address = u16::from_be_bytes([header[1], header[2]]);
        let words = if header[3] == 0 {
            256
        } else {
            header[3].into()
        };
        assert_eq!(data.len(), words * 4, "length does not match the header");
        assert_eq!(address % 4, 0);
        let opcode = header[0];
        // The first byte that comes back is the end of the interrupt register. What follows is not described.
        header.copy_from_slice(&[self.device_flags() as u8, 0xA5, 0x5A, 0xA5]);

        for (address, word) in (address..).step_by(4).zip(data.as_chunks_mut::<4>().0) {
            match opcode {
                0x41 => *word = self.read(address).to_be_bytes(),
                0x61 => {
                    let value = u32::from_be_bytes(*word);
                    // What was there before
                    *word = self.get(address).to_be_bytes();
                    self.write(address, value);
                }
                opcode => panic!("bad opcode {opcode:#04X}"),
            }
        }
    }

    /// Read a register or message RAM word over SPI, which changes some of them.
    fn read(&mut self, address: u16) -> u32 {
        if address >= regs::MRAM {
            let offset = address - regs::MRAM;
            assert!(
                offset < regs::MRAM_SIZE,
                "past the message RAM: {offset:#X}"
            );
            self.check_word(address);
        } else {
            let exists = writable_bits(address).is_some() || is_read_only(address);
            assert!(exists, "no such register: {address:#06X}");
        }
        let (mask, stuck) = self.stuck.get(&address).copied().unwrap_or_default();
        let mut value = self.get(address) & !mask | stuck & mask;
        // Measured: a word that cannot be corrected is returned with its errors
        if self.corrupted.contains(&address) {
            value ^= 0b11;
        }
        match address {
            regs::PSR => {
                self.clear_bits(address, PSR_PXE | PSR_RFDF | PSR_RBRS | PSR_RESI);
                self.set_bits(address, 0x0707);
            }
            regs::ECR => self.clear_bits(address, 0xFF << 16),
            _ => {}
        }
        value
    }
}

/// The error of the simulated SPI driver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SimError;

impl embedded_hal::spi::Error for SimError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

pub struct SimSpi(Sim);
pub struct SimReset(Sim);
pub struct SimDelay(Sim);

impl SpiErrorType for SimSpi {
    type Error = SimError;
}

impl SpiDevice for SimSpi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), SimError> {
        match operations {
            [Operation::Write(bytes)] => self.0.transaction(&mut bytes.to_vec()),
            [Operation::TransferInPlace(bytes)] => self.0.transaction(bytes),
            _ => panic!("the driver uses single-operation transactions"),
        }
    }
}

impl PinErrorType for SimReset {
    type Error = Infallible;
}

impl OutputPin for SimReset {
    fn set_high(&mut self) -> Result<(), Infallible> {
        let mut state = self.0.0.borrow_mut();
        state.resets += 1;
        // Until it is low again
        state.reset_since = state.reset_since.or(Some(state.now));
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), Infallible> {
        let mut state = self.0.0.borrow_mut();
        let since = state.reset_since.take().expect("RST was high");
        assert!(
            state.now - since >= RESET_PULSE_NS,
            "the pulse on RST is too short"
        );
        let time = if state.is_awake() {
            RESET_NS
        } else {
            RESET_FROM_SLEEP_NS
        };
        state.ready_at = state.now + time;
        state.reset();
        Ok(())
    }
}

impl DelayNs for SimDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.0.0.borrow_mut().pass(ns.into());
    }
}

/// SPI and delay for [`Sim::async_driver`].
pub struct AsyncSim(Sim);

impl SpiErrorType for AsyncSim {
    type Error = SimError;
}

impl embedded_hal_async::spi::SpiDevice for AsyncSim {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), SimError> {
        if !operations.is_empty() {
            yield_now().await;
            SimSpi(self.0.clone()).transaction(operations)?;
            // Like the SPI drivers that do not deassert chip select if they are dropped
            self.0.0.borrow_mut().selected = true;
            yield_now().await;
        }
        self.0.0.borrow_mut().selected = false;
        Ok(())
    }
}

impl embedded_hal_async::delay::DelayNs for AsyncSim {
    async fn delay_ns(&mut self, ns: u32) {
        yield_now().await;
        SimDelay(self.0.clone()).delay_ns(ns);
    }
}

pub async fn yield_now() {
    let mut yielded = false;
    core::future::poll_fn(|_| {
        if core::mem::replace(&mut yielded, true) {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await;
}

/// Poll a future at most this many times, then drop it. Returns its output if it completed.
pub fn poll_times<F: Future>(future: F, times: usize) -> Option<F::Output> {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    for _ in 0..times {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return Some(output);
        }
    }
    None
}

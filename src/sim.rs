//! Simulated TCAN4550 for the tests: the registers, message RAM, filters and pins the driver relies on. It decodes
//! the registers and message RAM on its own, from the bit positions in DS 8.6 and UG 4.2, so that a mistake in the
//! driver's encoding is not repeated here. Reset values are from DS 8.6.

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

// Interrupt flags, from DS tables 19 and 42
const IR_HPM: u32 = 1 << 8;
const IR_TC: u32 = 1 << 9;
const IR_TCF: u32 = 1 << 10;
const IR_TEFN: u32 = 1 << 12;
const IR_TEFW: u32 = 1 << 13;
const IR_TOO: u32 = 1 << 18;
const IR_TEFL: u32 = 1 << 15;
const IR_MRAF: u32 = 1 << 17;
const IR_DRX: u32 = 1 << 19;
const IR_BEU: u32 = 1 << 21;
const IR_BO: u32 = 1 << 25;
const DEV_SPIERR: u32 = 1 << 3;
const DEV_CANSLNT: u32 = 1 << 10;
const DEV_LWU: u32 = 1 << 14;
const DEV_CANINT: u32 = 1 << 15;
const DEV_ECCERR: u32 = 1 << 16;
const DEV_WDTO: u32 = 1 << 18;
const DEV_PWRON: u32 = 1 << 20;
const DEV_UVSUP: u32 = 1 << 22;

const PSR_BO: u32 = 1 << 7;
const LENGTHS: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
const ELEMENT_DATA: [u16; 8] = [8, 12, 16, 20, 24, 32, 48, 64];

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

struct State {
    regs: HashMap<u16, u32>,
    /// Message RAM words with an uncorrectable error. Only writing them repairs them, not a reset.
    corrupted: HashSet<u16>,
    /// Unpowered: every read returns this byte and writes are lost.
    unpowered: Option<u8>,
    asleep: bool,
    /// It has been in normal mode since the last reset.
    was_normal: bool,
    refuse_normal: bool,
    refuse_sleep: bool,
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
    /// The bus does not take any frames, so they stay pending.
    bus_busy: bool,
    sent: Vec<BusFrame>,
    resets: usize,
    watchdog_feeds: usize,
    timestamp: u16,
}

#[derive(Clone)]
pub struct Sim(Rc<RefCell<State>>);

impl State {
    fn reset(&mut self) {
        self.asleep = false;
        self.was_normal = false;
        self.regs = HashMap::from([
            (regs::DEVICE_ID, 0x4E41_4354),
            (regs::DEVICE_ID + 4, 0x3035_3534),
            (regs::REVISION, 0x0011_0201),
            (regs::MODES, 0xC800_0468),
            (regs::TIMESTAMP_PRESCALER, 2),
            (regs::DEV_IR, DEV_PWRON),
            (regs::DEV_IE, 0xFFFF_FFFF),
            (regs::CCCR, 0x0000_0019),
            (regs::NBTP, 0x0600_0A03),
            (regs::DBTP, 0x0000_0A33),
            (regs::PSR, 0x0000_0707),
            (regs::TOCC, 0xFFFF_0000),
            (regs::TOCV, 0x0000_FFFF),
            (regs::XIDAM, 0x1FFF_FFFF),
        ]);
    }

    fn get(&self, address: u16) -> u32 {
        let value = self.regs.get(&address).copied().unwrap_or(0);
        match address {
            // SPIERR follows the unmasked SPI status flags
            regs::DEV_IR
                if self.get(regs::SPI_STATUS) & !self.get(regs::SPI_ERROR_MASK) & 0x7FFF_0000
                    != 0 =>
            {
                value | DEV_SPIERR
            }
            regs::TXFQS => self.tx_queue_status(),
            _ => value,
        }
    }

    fn set_bits(&mut self, address: u16, bits: u32) {
        *self.regs.entry(address).or_default() |= bits;
    }

    fn clear_bits(&mut self, address: u16, bits: u32) {
        *self.regs.entry(address).or_default() &= !bits;
    }

    fn mode(&self) -> u32 {
        self.get(regs::MODES) & modes::MODE_MASK
    }

    fn dedicated_tx_buffers(&self) -> u32 {
        self.get(regs::TXBC) >> 16 & 0x3F
    }

    fn shared_tx_buffers(&self) -> u32 {
        self.get(regs::TXBC) >> 24 & 0x3F
    }

    fn is_tx_queue(&self) -> bool {
        self.get(regs::TXBC) & 1 << 30 != 0
    }

    fn tx_queue_status(&self) -> u32 {
        let first = self.dedicated_tx_buffers();
        let end = first + self.shared_tx_buffers();
        let pending = self.get(regs::TXBRP);
        let free: Vec<u32> = (first..end).filter(|i| pending & 1 << i == 0).collect();
        if free.is_empty() {
            return 1 << 21;
        }
        // A FIFO uses its buffers in turn
        let next = self
            .regs
            .get(&regs::TXFQS)
            .copied()
            .unwrap_or(first)
            .max(first);
        let index = if self.is_tx_queue() { free[0] } else { next };
        index << 16 | free.len() as u32
    }

    fn write(&mut self, address: u16, value: u32) {
        const UNLOCKED: u32 = cccr::CCE | cccr::INIT;
        let unlocked = self.get(regs::CCCR) & UNLOCKED == UNLOCKED;
        self.corrupted.remove(&address);

        match address {
            regs::DEVICE_ID..=0x0008
            | regs::CREL
            | regs::ECR
            | regs::PSR
            | regs::HPMS
            | regs::RXF0S
            | regs::RXF1S
            | regs::TXFQS
            | regs::TXBRP
            | regs::TXBTO
            | regs::TXBCF
            | regs::TXEFS => panic!("write to read-only register {address:#06X}"),
            regs::SPI_STATUS | regs::DEV_IR | regs::IR | regs::NDAT1 | regs::NDAT2 => {
                self.clear_bits(address, value);
            }
            regs::MODES => self.write_modes(value),
            regs::CCCR => {
                assert_eq!(value & cccr::CSR, 0, "CSR must never be written as 1");
                // The configuration bits are protected, but some can always be cleared. CSR reads 1 in standby.
                let old = self.get(address);
                let clearable = cccr::TEST | cccr::MON | cccr::ASM;
                let config = if unlocked {
                    value
                } else {
                    old & (value | !clearable)
                };
                let standby = self.mode() == modes::MODE_STANDBY;
                let csr = if standby { cccr::CSR } else { 0 };
                self.regs
                    .insert(address, config & !cccr::NON_CONFIG | value & UNLOCKED | csr);
                if self.get(address) & cccr::TEST == 0 {
                    self.regs.insert(regs::TEST, 0);
                }
            }
            regs::TEST => {
                assert!(unlocked && self.get(regs::CCCR) & cccr::TEST != 0);
                self.regs.insert(address, value);
            }
            regs::NBTP
            | regs::DBTP
            | regs::TDCR
            | regs::RWD
            | regs::TSCC
            | regs::TOCC
            | regs::GFC
            | regs::XIDAM
            | regs::SIDFC
            | regs::XIDFC
            | regs::RXF0C
            | regs::RXF1C
            | regs::RXBC
            | regs::RXESC
            | regs::TXBC
            | regs::TXESC
            | regs::TXEFC => {
                assert!(unlocked, "write to locked register {address:#06X}");
                self.regs.insert(address, value);
            }
            regs::TSCV => {
                self.regs.insert(address, 0);
            }
            regs::TOCV => {
                let period = self.get(regs::TOCC) >> 16;
                self.regs.insert(address, period);
            }
            regs::RXF0A => self.acknowledge(regs::RXF0S, regs::RXF0C, value),
            regs::RXF1A => self.acknowledge(regs::RXF1S, regs::RXF1C, value),
            regs::TXEFA => self.acknowledge(regs::TXEFS, regs::TXEFC, value),
            regs::TXBAR => {
                let first = self.dedicated_tx_buffers();
                let shared = self.shared_tx_buffers();
                assert_eq!(u64::from(value) >> (first + shared), 0, "no such buffer");
                assert_eq!(self.get(regs::TXBRP) & value, 0, "buffer in use");
                self.set_bits(regs::TXBRP, value);
                self.clear_bits(regs::TXBTO, value);
                self.clear_bits(regs::TXBCF, value);
                // The shared buffers have to be requested in turn
                let count = (value >> first).count_ones();
                if count > 0 && !self.is_tx_queue() {
                    let next = self.regs.get(&regs::TXFQS).copied().unwrap_or(first);
                    let turn: u32 = (0..count)
                        .map(|i| 1 << (first + (next.max(first) - first + i) % shared))
                        .sum();
                    assert_eq!(value >> first << first, turn, "out of turn");
                    let next = first + (next.max(first) - first + count) % shared;
                    self.regs.insert(regs::TXFQS, next);
                }
                self.send_pending();
            }
            regs::TXBCR => {
                self.clear_bits(regs::TXBRP, value);
                self.set_bits(regs::TXBCF, value);
                if self.get(regs::TXBCIE) & value != 0 {
                    self.set_bits(regs::IR, IR_TCF);
                }
            }
            _ => {
                self.regs.insert(address, value);
            }
        }
    }

    fn write_modes(&mut self, value: u32) {
        assert_ne!(value & 1 << 5, 0, "the reserved bit must be written as 1");
        if value & modes::DEVICE_RESET != 0 {
            return self.reset();
        }
        let old = self.get(regs::MODES);
        // The watchdog must be off while its timer or action changes (DS 8.4.6.1)
        let settings = 0b11 << 28 | 0b11 << 16;
        if (old | value) & modes::WD_EN != 0 {
            assert_eq!(old & settings, value & settings, "watchdog is on");
        }
        if value & modes::WD_BIT_SET != 0 {
            self.watchdog_feeds += 1;
        }

        let mut value = value & !modes::WD_BIT_SET;
        let mode = value & modes::MODE_MASK;
        if self.refuse_sleep && mode == modes::MODE_SLEEP {
            return;
        }
        // The real device keeps its registers and SPI on in this case
        if mode == modes::MODE_SLEEP && !self.was_normal {
            // The registers lose their power
            let kept = 0b11 << 14; // The wake-up interrupt enables (DS 8.6.2)
            let enabled = self.get(regs::DEV_IE) & kept;
            let scratch_pad = self.get(regs::SCRATCH_PAD);
            self.reset();
            self.regs.insert(regs::SCRATCH_PAD, scratch_pad);
            self.regs.insert(regs::DEV_IE, !kept | enabled);
            self.regs.insert(regs::DEV_IR, 0);
            self.asleep = true;
            return;
        }
        // As measured, only a reset or a wake-up ends that sleep mode
        if self.mode() == modes::MODE_SLEEP {
            value &= !modes::MODE_MASK;
        }
        if self.refuse_normal && mode == modes::MODE_NORMAL {
            value = value & !modes::MODE_MASK | self.mode();
        }
        self.was_normal |= value & modes::MODE_MASK == modes::MODE_NORMAL;
        self.regs.insert(regs::MODES, value);
        if old & modes::MODE_MASK != modes::MODE_NORMAL && self.mode() == modes::MODE_NORMAL {
            self.clear_bits(regs::CCCR, cccr::INIT | cccr::CSR);
            self.clear_bits(regs::DEV_IR, DEV_CANINT | DEV_LWU);
        }
        self.send_pending();
    }

    /// Release the elements of a FIFO up to this one.
    fn acknowledge(&mut self, status: u16, control: u16, index: u32) {
        let value = self.get(status);
        let (get, fill) = (value >> 8 & 0x3F, value & 0x7F);
        let size = self.get(control) >> 16 & 0x7F;
        let count = (index + size - get) % size + 1;
        assert!(count <= fill, "released more than there is");
        self.regs
            .insert(status, ((index + 1) % size) << 8 | (fill - count));
        // Only an empty FIFO presets its timeout counter
        if fill == count && self.timeout_fifo() == Some(status) {
            let period = self.get(regs::TOCC) >> 16;
            self.regs.insert(regs::TOCV, period);
        }
    }

    fn write_element(&mut self, address: u16, frame: &BusFrame, header1: u32) {
        let (id, xtd) = match frame.id {
            Id::Standard(id) => (u32::from(id) << 18, 0),
            Id::Extended(id) => (id, 1 << 30),
        };
        let header0 = id | xtd | u32::from(frame.remote) << 29 | u32::from(frame.esi) << 31;
        let length = LENGTHS.iter().position(|&l| l == frame.data.len()).unwrap() as u32;
        let flags = u32::from(frame.fd) << 21 | u32::from(frame.brs) << 20 | length << 16;
        self.regs.insert(address, header0);
        self.regs.insert(address + 4, header1 | flags);
    }

    fn send_pending(&mut self) {
        if !self.bus_busy {
            self.send_up_to(32);
        }
    }

    fn send_up_to(&mut self, limit: usize) {
        let control = self.get(regs::CCCR);
        let test = self.get(regs::TEST);
        let loopback = test & 1 << 4 != 0;
        if self.mode() != modes::MODE_NORMAL
            || control & (cccr::INIT | cccr::ASM) != 0
            || control & cccr::MON != 0 && !loopback
        {
            return;
        }
        let pending = self.get(regs::TXBRP);
        let size = 8 + ELEMENT_DATA[(self.get(regs::TXESC) & 7) as usize];
        // A FIFO sends its buffers in turn, and the oldest pending one follows the put index
        let first = self.dedicated_tx_buffers();
        let end = first + self.shared_tx_buffers();
        let next = self.regs.get(&regs::TXFQS).copied().unwrap_or(first);
        let next = if self.is_tx_queue() {
            first
        } else {
            next.max(first)
        };
        let buffers = (0..first).chain(next..end).chain(first..next);
        let buffers: Vec<_> = buffers
            .filter(|i| pending & 1 << i != 0)
            .take(limit)
            .collect();
        let completed: u32 = buffers.iter().map(|i| 1 << i).sum();
        for buffer in buffers {
            let buffer = buffer as u16;
            let element = regs::MRAM + self.get(regs::TXBC) as u16 + buffer * size;
            let words = [self.get(element), self.get(element + 4)];
            // At least two data words must have been written, or their ECC is not valid (DS 8.5)
            assert!(self.regs.contains_key(&(element + 12)));

            let length = LENGTHS[(words[1] >> 16 & 0xF) as usize];
            let remote = words[0] & 1 << 29 != 0;
            let mut data: Vec<u8> = (0..length.next_multiple_of(4) as u16)
                .step_by(4)
                .flat_map(|offset| self.get(element + 8 + offset).to_le_bytes())
                .collect();
            data.truncate(length);
            let frame = BusFrame {
                id: if words[0] & 1 << 30 != 0 {
                    Id::Extended(words[0] & 0x1FFF_FFFF)
                } else {
                    Id::Standard((words[0] >> 18 & 0x7FF) as u16)
                },
                remote,
                fd: words[1] & 1 << 21 != 0,
                brs: words[1] & 1 << 20 != 0,
                esi: words[0] & 1 << 31 != 0,
                data,
            };
            if words[1] & 1 << 23 != 0 {
                self.store_event(&frame, words[1] >> 24);
            }
            if loopback {
                self.receive(&frame);
            }
            self.sent.push(frame);
        }
        self.regs.insert(regs::TXBRP, pending & !completed);
        self.set_bits(regs::TXBTO, completed);
        if completed & self.get(regs::TXBTIE) != 0 {
            self.set_bits(regs::IR, IR_TC);
        }
    }

    fn store_event(&mut self, frame: &BusFrame, marker: u32) {
        let control = self.get(regs::TXEFC);
        let Some(index) = self.push(regs::TXEFS, control >> 16 & 0x3F) else {
            return self.set_bits(regs::IR, IR_TEFL);
        };
        let address = regs::MRAM + control as u16 + index * 8;
        let header1 = marker << 24 | 0b01 << 22 | u32::from(self.timestamp);
        self.write_element(address, frame, header1);
        self.set_bits(regs::IR, IR_TEFN);
        self.check_watermark(regs::TXEFS, control >> 24 & 0x3F, IR_TEFW);
    }

    /// The status register of the FIFO that controls the timeout counter.
    fn timeout_fifo(&self) -> Option<u16> {
        match self.get(regs::TOCC) & 7 {
            0b011 => Some(regs::TXEFS),
            0b101 => Some(regs::RXF0S),
            0b111 => Some(regs::RXF1S),
            _ => None,
        }
    }

    /// Raise the watermark flag when the fill level gets there, but not while it stays above.
    fn check_watermark(&mut self, status: u16, watermark: u32, flag: u32) {
        if watermark > 0 && self.get(status) & 0x7F == watermark {
            self.set_bits(regs::IR, flag);
        }
    }

    /// Reserve an element in a FIFO.
    fn push(&mut self, status: u16, size: u32) -> Option<u16> {
        let value = self.get(status);
        let (get, fill) = (value >> 8 & 0x3F, value & 0x7F);
        if fill >= size {
            return None;
        }
        self.regs.insert(status, get << 8 | (fill + 1));
        Some(((get + fill) % size) as u16)
    }

    /// Filter and store a frame from the bus.
    fn receive(&mut self, frame: &BusFrame) {
        let gfc = self.get(regs::GFC);
        let (extended, id) = match frame.id {
            Id::Standard(id) => (false, u32::from(id)),
            Id::Extended(id) => (true, id),
        };
        if frame.remote && gfc & (if extended { 1 } else { 2 }) != 0 {
            return;
        }

        let list = self.get(if extended { regs::XIDFC } else { regs::SIDFC });
        let start = regs::MRAM + list as u16;
        let mut priority = false;
        for index in 0..(list >> 16) as u16 {
            let address = start + index * if extended { 8 } else { 4 };
            if self.corrupted.contains(&address) {
                self.set_bits(regs::CCCR, cccr::INIT);
                self.set_bits(regs::IR, IR_BEU);
                self.set_bits(regs::DEV_IR, DEV_ECCERR);
                return;
            }
            let word = self.get(address);
            let (kind, action, id1, id2, all) = if extended {
                let word1 = self.get(address + 4);
                let id2 = word1 & 0x1FFF_FFFF;
                (
                    word1 >> 30,
                    word >> 29,
                    word & 0x1FFF_FFFF,
                    id2,
                    0x1FFF_FFFF,
                )
            } else {
                let id1 = word >> 16 & 0x7FF;
                (word >> 30, word >> 27 & 7, id1, word & 0x7FF, 0x7FF)
            };
            let masked = if extended {
                id & self.get(regs::XIDAM)
            } else {
                id
            };
            let matches = match (action, kind) {
                (0, _) => false,
                (7, _) => masked == id1 & all,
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
    fn store(&mut self, frame: &BusFrame, header1: u32, fifo: u32) -> u32 {
        let (control, status, flags) =
            [(regs::RXF0C, regs::RXF0S, 0), (regs::RXF1C, regs::RXF1S, 4)][fifo as usize];
        let config = self.get(control);
        let Some(index) = self.push(status, config >> 16 & 0x7F) else {
            self.set_bits(regs::IR, 1 << (3 + flags));
            return 0b01 << 6;
        };
        let size = ELEMENT_DATA[(self.get(regs::RXESC) >> flags & 7) as usize];
        let address = regs::MRAM + config as u16 + index * (8 + size);
        self.store_at(address, frame, header1, size);
        self.set_bits(regs::IR, 1 << flags);
        self.check_watermark(status, config >> 24 & 0x7F, 1 << (1 + flags));
        (0b10 + fifo) << 6 | u32::from(index)
    }

    fn store_in_buffer(&mut self, frame: &BusFrame, header1: u32, id2: u32) {
        let index = id2 & 0x3F;
        let size = ELEMENT_DATA[(self.get(regs::RXESC) >> 8 & 7) as usize];
        let address = regs::MRAM + self.get(regs::RXBC) as u16 + index as u16 * (8 + size);
        self.store_at(address, frame, header1, size);
        let register = [regs::NDAT1, regs::NDAT2][(index / 32) as usize];
        self.set_bits(register, 1 << (index % 32));
        self.set_bits(regs::IR, IR_DRX);
    }

    fn store_at(&mut self, address: u16, frame: &BusFrame, header1: u32, size: u16) {
        self.write_element(address, frame, header1 | u32::from(self.timestamp));
        if frame.remote {
            return;
        }
        let mut data = frame.data.clone();
        data.truncate(size.into());
        data.resize(data.len().next_multiple_of(4), 0xEE); // Bytes past the length are undefined
        for (offset, word) in (8..).step_by(4).zip(data.as_chunks::<4>().0) {
            self.regs
                .insert(address + offset, u32::from_le_bytes(*word));
        }
    }
}

impl Sim {
    pub fn new() -> Self {
        let mut state = State {
            regs: HashMap::new(),
            // The ECC is not valid until a word has been written (DS 8.5)
            corrupted: (0..regs::MRAM_SIZE)
                .step_by(4)
                .map(|i| regs::MRAM + i)
                .collect(),
            unpowered: None,
            asleep: false,
            was_normal: false,
            refuse_normal: false,
            refuse_sleep: false,
            failure: None,
            is_disconnected: false,
            stuck: HashMap::new(),
            selected: false,
            arriving: Vec::new(),
            traffic: (0, 0),
            bus_busy: false,
            sent: vec![],
            resets: 0,
            watchdog_feeds: 0,
            timestamp: 0,
        };
        state.reset();
        Self(Rc::new(RefCell::new(state)))
    }

    pub fn driver(&self) -> Tcan455x<SimSpi, SimReset, SimDelay> {
        self.driver_with(CONFIG)
    }

    pub fn driver_with(&self, config: Config) -> Tcan455x<SimSpi, SimReset, SimDelay> {
        Tcan455x::new(
            SimSpi(self.clone()),
            SimReset(self.clone()),
            SimDelay,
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

    pub fn reg(&self, address: u16) -> u32 {
        self.0.borrow().get(address)
    }

    pub fn set_reg(&self, address: u16, value: u32) {
        self.0.borrow_mut().regs.insert(address, value);
    }

    pub fn set_unpowered(&self, level: Option<u8>) {
        self.0.borrow_mut().unpowered = level;
    }

    pub fn set_refuse_normal(&self, refuse: bool) {
        self.0.borrow_mut().refuse_normal = refuse;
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

    pub fn set_timestamp(&self, timestamp: u16) {
        self.0.borrow_mut().timestamp = timestamp;
    }

    /// The bus takes this many frames, even if it is busy otherwise.
    pub fn send_frames(&self, count: usize) {
        self.0.borrow_mut().send_up_to(count);
    }

    pub fn sent(&self) -> Vec<BusFrame> {
        self.0.borrow().sent.clone()
    }

    /// How many times RST was pulsed.
    pub fn resets(&self) -> usize {
        self.0.borrow().resets
    }

    pub fn watchdog_feeds(&self) -> usize {
        self.0.borrow().watchdog_feeds
    }

    /// Power-cycle the device: the configuration is lost.
    pub fn power_cycle(&self) {
        self.0.borrow_mut().reset();
    }

    pub fn is_asleep(&self) -> bool {
        self.0.borrow().asleep
    }

    /// Wake the device from sleep, by the bus or the WAKE pin.
    pub fn wake(&self, by_bus: bool) {
        let mut state = self.0.borrow_mut();
        assert!(state.asleep);
        let enabled = state.get(regs::DEV_IE);
        let scratch_pad = state.get(regs::SCRATCH_PAD);
        state.reset();
        state.regs.insert(regs::SCRATCH_PAD, scratch_pad);
        state.regs.insert(regs::DEV_IE, enabled);
        let flag = if by_bus { DEV_CANINT } else { DEV_LWU };
        state.regs.insert(regs::DEV_IR, flag);
    }

    /// A supply dip: the device drops to standby and flags it, but keeps its configuration.
    pub fn undervoltage(&self) {
        self.drop_to_standby(DEV_UVSUP);
    }

    /// The watchdog timed out, with the action that puts the device in standby.
    pub fn watchdog_timeout(&self) {
        self.drop_to_standby(DEV_WDTO);
        self.0.borrow_mut().set_bits(regs::MODES, modes::WD_BIT_SET);
    }

    fn drop_to_standby(&self, flag: u32) {
        let mut state = self.0.borrow_mut();
        let modes = state.get(regs::MODES) & !modes::MODE_MASK | modes::MODE_STANDBY;
        state.regs.insert(regs::MODES, modes);
        state.set_bits(regs::DEV_IR, flag);
    }

    /// The device goes to sleep because of a fault. After normal mode it keeps its registers and SPI on.
    pub fn fall_asleep(&self) {
        let mut state = self.0.borrow_mut();
        assert!(state.was_normal);
        let modes = state.get(regs::MODES) & !modes::MODE_MASK;
        state.regs.insert(regs::MODES, modes);
    }

    /// The bus has been silent for a while.
    pub fn bus_silent(&self) {
        self.0.borrow_mut().set_bits(regs::DEV_IR, DEV_CANSLNT);
    }

    pub fn bus_off(&self) {
        let mut state = self.0.borrow_mut();
        state.set_bits(regs::CCCR, cccr::INIT);
        state.set_bits(regs::PSR, PSR_BO);
        state.set_bits(regs::IR, IR_BO);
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

    /// Enough time passes for the timeout counter to reach zero, if it is running.
    pub fn expire_timeout(&self) {
        let mut state = self.0.borrow_mut();
        let fifo = state.timeout_fifo().expect("a FIFO controls the timeout");
        if state.get(fifo) & 0x7F != 0 && state.get(regs::TOCV) != 0 {
            state.regs.insert(regs::TOCV, 0);
            state.set_bits(regs::IR, IR_TOO);
        }
    }

    /// A frame arrives after this many more transactions.
    pub fn receive_after(&self, transactions: usize, frame: BusFrame) {
        let mut state = self.0.borrow_mut();
        let at = state.traffic.0 + transactions;
        state.arriving.push((at, frame));
    }

    /// Whether nINT is asserted (low).
    pub fn interrupt_asserted(&self) -> bool {
        let state = self.0.borrow();
        let ile = state.get(regs::ILE);
        let ils = state.get(regs::ILS);
        let ir = state.get(regs::IR) & state.get(regs::IE);
        let lines =
            if ile & 1 != 0 { ir & !ils } else { 0 } | if ile & 2 != 0 { ir & ils } else { 0 };
        let device_enabled = state.get(regs::DEV_IE) | DEV_PWRON | DEV_SPIERR | DEV_WDTO;
        state.unpowered.is_none()
            && !state.asleep
            && (lines != 0 || state.get(regs::DEV_IR) & device_enabled != 0)
    }

    fn transaction(&self, bytes: &mut [u8]) -> Result<(), SimError> {
        let mut state = self.0.borrow_mut();
        assert!(!state.selected, "the previous transaction has not ended");
        state.traffic.0 += 1;
        state.traffic.1 += bytes.len();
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
        if state.unpowered.is_some() || state.asleep {
            bytes.fill(state.unpowered.unwrap_or(0xFF));
            return result;
        }
        let (header, data) = bytes.split_at_mut(4);
        let address = u16::from_be_bytes([header[1], header[2]]);
        let words = if header[3] == 0 {
            256
        } else {
            header[3].into()
        };
        assert_eq!(data.len(), words * 4, "length does not match the header");
        assert_eq!(address % 4, 0);

        for (address, word) in (address..).step_by(4).zip(data.as_chunks_mut::<4>().0) {
            match header[0] {
                0x41 => {
                    let (mask, value) = state.stuck.get(&address).copied().unwrap_or_default();
                    let value = state.get(address) & !mask | value & mask;
                    word.copy_from_slice(&value.to_be_bytes());
                }
                0x61 => state.write(address, u32::from_be_bytes(*word)),
                opcode => panic!("bad opcode {opcode:#04X}"),
            }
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
pub struct SimDelay;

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
        state.reset();
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

impl DelayNs for SimDelay {
    fn delay_ns(&mut self, _ns: u32) {}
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
    async fn delay_ns(&mut self, _ns: u32) {
        yield_now().await;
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

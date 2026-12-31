//! CAN frames and their message RAM elements (UG 4.2.5 to 4.2.8).

use core::fmt;

/// Header of an RX or TX element, and the whole of a TX event element.
pub(crate) const HEADER_BYTES: usize = 8;

/// The most data bytes in a classic CAN frame.
pub const CLASSIC_MAX_BYTES: usize = 8;
/// The most data bytes in a CAN FD frame.
pub const FD_MAX_BYTES: usize = 64;

const ERROR_PASSIVE: u32 = 1 << 31;
const EXTENDED: u32 = 1 << 30;
const REMOTE: u32 = 1 << 29;
const FD: u32 = 1 << 21;
const BIT_RATE_SWITCH: u32 = 1 << 20;
/// TX: store an event in the TX event FIFO.
const STORE_EVENT: u32 = 1 << 23;
/// RX: the frame matched no filter.
const NO_FILTER: u32 = 1 << 31;

/// A CAN ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Id {
    /// 11 bits.
    Standard(u16),
    /// 29 bits.
    Extended(u32),
}

/// An [`Id`] with more bits than it can have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct InvalidId;

impl fmt::Display for InvalidId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("the CAN ID is out of range")
    }
}

impl core::error::Error for InvalidId {}

impl Id {
    /// Whether it has no more bits than it can have.
    pub const fn is_valid(self) -> bool {
        match self {
            Self::Standard(id) => id <= 0x7FF,
            Self::Extended(id) => id <= 0x1FFF_FFFF,
        }
    }

    fn encode(self) -> u32 {
        match self {
            Self::Standard(id) => u32::from(id) << 18,
            Self::Extended(id) => EXTENDED | id,
        }
    }

    fn decode(word: u32) -> Self {
        if word & EXTENDED != 0 {
            Self::Extended(word & 0x1FFF_FFFF)
        } else {
            Self::Standard((word >> 18 & 0x7FF) as u16)
        }
    }
}

/// A frame to send.
///
/// ```
/// use tcan455x::{Id, TxFrame};
///
/// let frame = TxFrame::classic(Id::Standard(0x123), &[1, 2, 3]).unwrap();
/// assert_eq!(frame.data(), [1, 2, 3]);
///
/// // CAN FD has no frames of 9 bytes, so this one is sent with 12
/// let frame = TxFrame::fd(Id::Extended(0x18DA_10F1), &[0xFF; 9], true).unwrap();
/// assert_eq!(frame.data().len(), 12);
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxFrame {
    id: Id,
    remote: bool,
    fd: bool,
    bit_rate_switch: bool,
    error_passive: bool,
    marker: Option<u8>,
    data: [u8; FD_MAX_BYTES],
    len: usize,
}

impl TxFrame {
    /// A classic CAN data frame. `None` if the ID is out of range or there are more than 8 bytes.
    pub fn classic(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        if data.len() > CLASSIC_MAX_BYTES {
            return None;
        }
        Self::new(id.into(), data)
    }

    /// A CAN FD data frame, with its data sent at the data bit rate if `bit_rate_switch` is set. `None` if the ID
    /// is out of range or there are more than 64 bytes. CAN FD has no frames of, for example, 9 bytes: the data is
    /// followed by zeros up to the next possible length.
    pub fn fd(id: impl Into<Id>, data: &[u8], bit_rate_switch: bool) -> Option<Self> {
        let mut frame = Self::new(id.into(), data)?;
        frame.fd = true;
        frame.bit_rate_switch = bit_rate_switch;
        frame.len = dlc_to_bytes(bytes_to_dlc(data.len()));
        Some(frame)
    }

    /// A classic CAN remote frame, requesting `len` bytes. `None` if the ID or the length is out of range.
    pub fn remote(id: impl Into<Id>, len: usize) -> Option<Self> {
        if len > CLASSIC_MAX_BYTES {
            return None;
        }
        let mut frame = Self::new(id.into(), &[])?;
        frame.remote = true;
        frame.len = len;
        Some(frame)
    }

    fn new(id: Id, data: &[u8]) -> Option<Self> {
        if !id.is_valid() {
            return None;
        }
        let mut buffer = [0; FD_MAX_BYTES];
        buffer.get_mut(..data.len())?.copy_from_slice(data);
        Some(Self {
            id,
            remote: false,
            fd: false,
            bit_rate_switch: false,
            error_passive: false,
            marker: None,
            data: buffer,
            len: data.len(),
        })
    }

    /// Have a [`TxEvent`] with this marker stored once the frame has been sent. Needs
    /// [`Config::tx_events`](crate::Config::tx_events), without which sending the frame fails.
    pub fn with_event(mut self, marker: u8) -> Self {
        self.marker = Some(marker);
        self
    }

    /// Send the CAN FD error state indicator as error passive, for example in a gateway that forwards the frame of
    /// an error passive node.
    pub fn with_error_passive_indicator(mut self) -> Self {
        self.error_passive = true;
        self
    }

    /// The ID.
    pub fn id(&self) -> Id {
        self.id
    }

    /// The data, or nothing for a remote frame.
    pub fn data(&self) -> &[u8] {
        if self.remote {
            &[]
        } else {
            &self.data[..self.len]
        }
    }

    /// The data length code. Above 8 bytes it is not the length itself.
    pub fn dlc(&self) -> usize {
        bytes_to_dlc(self.len)
    }

    /// Whether it requests data instead of having some.
    pub fn is_remote(&self) -> bool {
        self.remote
    }

    /// Whether it is a CAN FD frame.
    pub fn is_fd(&self) -> bool {
        self.fd
    }

    /// Whether its data is sent at the data bit rate.
    pub fn is_bit_rate_switched(&self) -> bool {
        self.bit_rate_switch
    }

    /// Whether sending it stores an event.
    pub fn has_event(&self) -> bool {
        self.marker.is_some()
    }

    /// The length in the frame, for a remote frame the requested one.
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    /// Write the message RAM element. Returns its length, which includes at least 8 data bytes: an unwritten word
    /// has an invalid ECC and would stop the CAN controller (DS 8.5).
    pub(crate) fn encode(&self, element: &mut [u8]) -> usize {
        let flag = |set, bit| if set { bit } else { 0 };
        let word0 =
            self.id.encode() | flag(self.error_passive, ERROR_PASSIVE) | flag(self.remote, REMOTE);
        let word1 = u32::from(self.marker.unwrap_or(0)) << 24
            | flag(self.has_event(), STORE_EVENT)
            | flag(self.fd, FD)
            | flag(self.bit_rate_switch, BIT_RATE_SWITCH)
            | (bytes_to_dlc(self.len) as u32) << 16;

        element[..4].copy_from_slice(&word0.to_be_bytes());
        element[4..HEADER_BYTES].copy_from_slice(&word1.to_be_bytes());
        let length = self.len.max(CLASSIC_MAX_BYTES).next_multiple_of(4);
        let data = &mut element[HEADER_BYTES..HEADER_BYTES + length];
        data.copy_from_slice(&self.data[..length]);
        swap_words(data);
        HEADER_BYTES + length
    }
}

/// To forward a frame. Data that did not fit in the configured data size, see [`RxFrame::is_truncated`], becomes zeros.
impl From<&RxFrame> for TxFrame {
    fn from(frame: &RxFrame) -> Self {
        Self {
            id: frame.id,
            remote: frame.remote,
            fd: frame.fd,
            bit_rate_switch: frame.bit_rate_switched,
            error_passive: frame.error_passive,
            marker: None,
            data: frame.data,
            len: frame.length,
        }
    }
}

/// Where a frame was received.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RxSource {
    /// RX FIFO 0.
    Fifo0,
    /// RX FIFO 1.
    Fifo1,
    /// The RX buffer with this index.
    Buffer(u8),
}

/// A received frame.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxFrame {
    /// Where it was received.
    pub source: RxSource,
    /// The ID.
    pub id: Id,
    /// It requests data instead of having some.
    pub remote: bool,
    /// It is a CAN FD frame.
    pub fd: bool,
    /// The data was sent at the data bit rate.
    pub bit_rate_switched: bool,
    /// The sender of this CAN FD frame is error passive.
    pub error_passive: bool,
    /// The length in the frame. For a remote frame this is the requested length and there is no data.
    pub length: usize,
    /// Index of the matching filter in the list for the frame's ID type, or `None` if it matched none.
    pub filter: Option<u8>,
    /// The timestamp counter at the start of the frame, see [`Config::timestamps`](crate::Config::timestamps).
    pub timestamp: u16,
    data: [u8; FD_MAX_BYTES],
    stored: usize,
}

impl RxFrame {
    /// The received data, or nothing for a remote frame.
    pub fn data(&self) -> &[u8] {
        &self.data[..self.stored]
    }

    /// Whether data was lost because the frame is longer than the configured data size.
    pub fn is_truncated(&self) -> bool {
        !self.remote && self.stored < self.length
    }

    /// Decode an element as read from the message RAM. Bytes past the length are undefined (UG 4.2.5).
    pub(crate) fn decode(source: RxSource, element: &[u8]) -> Self {
        let (header, data) = element.split_at(HEADER_BYTES);
        let [word0, word1] = header_words(header);
        let remote = word0 & REMOTE != 0;
        let fd = word1 & FD != 0;
        let mut length = dlc_to_bytes((word1 >> 16 & 0x0F) as usize);
        if !fd {
            length = length.min(CLASSIC_MAX_BYTES);
        }
        let stored = if remote { 0 } else { length.min(data.len()) };
        let mut frame = Self {
            source,
            id: Id::decode(word0),
            remote,
            fd,
            bit_rate_switched: word1 & BIT_RATE_SWITCH != 0,
            error_passive: word0 & ERROR_PASSIVE != 0,
            length,
            filter: (word1 & NO_FILTER == 0).then_some((word1 >> 24 & 0x7F) as u8),
            timestamp: word1 as u16,
            data: [0; FD_MAX_BYTES],
            stored,
        };
        let words = stored.next_multiple_of(4);
        frame.data[..words].copy_from_slice(&data[..words]);
        swap_words(&mut frame.data[..words]);
        frame.data[stored..].fill(0);
        frame
    }
}

/// The record of a sent frame, stored if it was requested with [`TxFrame::with_event`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxEvent {
    /// The ID of the frame.
    pub id: Id,
    /// It was a remote frame.
    pub remote: bool,
    /// It was a CAN FD frame.
    pub fd: bool,
    /// Its data was sent at the data bit rate.
    pub bit_rate_switched: bool,
    /// It was sent with the error passive indicator.
    pub error_passive: bool,
    /// The length in the frame.
    pub length: usize,
    /// The marker that was given to [`TxFrame::with_event`].
    pub marker: u8,
    /// The timestamp counter at the start of the frame, see [`Config::timestamps`](crate::Config::timestamps).
    pub timestamp: u16,
    /// The frame was sent although its cancellation had been requested. Without
    /// [`Config::retransmit`](crate::Config::retransmit) this is always set, as the controller then requests it itself.
    pub despite_cancellation: bool,
}

impl TxEvent {
    pub(crate) fn decode(element: &[u8]) -> Self {
        let [word0, word1] = header_words(element);
        let fd = word1 & FD != 0;
        let length = dlc_to_bytes((word1 >> 16 & 0x0F) as usize);
        Self {
            id: Id::decode(word0),
            remote: word0 & REMOTE != 0,
            fd,
            bit_rate_switched: word1 & BIT_RATE_SWITCH != 0,
            error_passive: word0 & ERROR_PASSIVE != 0,
            length: if fd {
                length
            } else {
                length.min(CLASSIC_MAX_BYTES)
            },
            marker: (word1 >> 24) as u8,
            timestamp: word1 as u16,
            despite_cancellation: word1 >> 22 & 0b11 == 0b10,
        }
    }
}

fn header_words(element: &[u8]) -> [u32; 2] {
    let words = element.as_chunks::<4>().0;
    [u32::from_be_bytes(words[0]), u32::from_be_bytes(words[1])]
}

/// Convert between data byte order and message RAM order: data byte 0 is in the least significant byte of each
/// word, and words are transferred most significant byte first.
fn swap_words(data: &mut [u8]) {
    for word in data.as_chunks_mut::<4>().0 {
        word.reverse();
    }
}

const DLC_BYTES: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

fn dlc_to_bytes(dlc: usize) -> usize {
    DLC_BYTES[dlc]
}

/// The smallest length code that fits this many bytes, at most 64.
fn bytes_to_dlc(bytes: usize) -> usize {
    DLC_BYTES.partition_point(|&length| length < bytes)
}

#[cfg(test)]
mod tests {
    use std::vec::Vec;

    use super::*;

    fn encode(frame: &TxFrame) -> (u32, u32, usize) {
        let mut element = [0; 72];
        let length = frame.encode(&mut element);
        let word = |i: usize| u32::from_be_bytes(element[i..i + 4].try_into().unwrap());
        (word(0), word(4), length)
    }

    /// The example of UG 4.3.1, tables 16 and 17.
    #[test]
    fn user_guide_example_is_encoded_as_documented() {
        let data = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
        let frame = TxFrame::fd(Id::Extended(0x1234_5678), &data, true)
            .unwrap()
            .with_event(1);
        let mut element = [0; 72];
        assert_eq!(frame.encode(&mut element), 16);
        // The guide's 0x01B70000: marker 1, event, FD, bit rate switch, 7 bytes
        assert_eq!(
            element[..16],
            [
                0x52, 0x34, 0x56, 0x78, 0x01, 0xB7, 0x00, 0x00, 0x44, 0x33, 0x22, 0x11, 0x00, 0x77,
                0x66, 0x55
            ]
        );
    }

    #[test]
    fn classic_and_remote_frames_are_encoded() {
        let frame = TxFrame::classic(Id::Standard(0x7FF), &[1]).unwrap();
        // At least 8 data bytes are written, whatever the length (DS 8.5)
        assert_eq!(encode(&frame), (0x7FF << 18, 1 << 16, 16));
        let frame = TxFrame::remote(Id::Standard(0x123), 5).unwrap();
        assert_eq!(encode(&frame), (1 << 29 | 0x123 << 18, 5 << 16, 16));
        let frame = TxFrame::fd(Id::Standard(0), &[0; 64], false)
            .unwrap()
            .with_error_passive_indicator();
        assert_eq!(encode(&frame), (1 << 31, 1 << 21 | 15 << 16, 72));
    }

    /// Otherwise two frames that are the same could compare as different.
    #[test]
    fn undefined_bytes_after_the_data_are_cleared() {
        let element = [0, 0, 0, 0, 0, 5, 0, 0, 4, 3, 2, 1, 0xEE, 0xEE, 0xEE, 5];
        let frame = RxFrame::decode(RxSource::Fifo0, &element);
        assert_eq!(frame.data(), [1, 2, 3, 4, 5]);
        assert_eq!(frame.data[5..], [0; 59]);
    }

    #[test]
    fn fd_lengths_are_rounded_up() {
        for (bytes, length) in [
            (0, 0),
            (8, 8),
            (9, 12),
            (12, 12),
            (13, 16),
            (25, 32),
            (33, 48),
            (49, 64),
        ] {
            let frame = TxFrame::fd(Id::Standard(1), &[0xAA; 64][..bytes], false).unwrap();
            assert_eq!(frame.len(), length);
        }
    }

    #[test]
    fn largest_frames_are_possible() {
        for id in [Id::Standard(0x7FF), Id::Extended(0x1FFF_FFFF)] {
            assert_eq!(TxFrame::classic(id, &[1; 8]).unwrap().data(), [1; 8]);
            assert_eq!(TxFrame::fd(id, &[1; 64], true).unwrap().data(), [1; 64]);
            assert_eq!(TxFrame::remote(id, 8).unwrap().len(), 8);
        }
    }

    #[test]
    fn invalid_frames_are_refused() {
        assert_eq!(TxFrame::classic(Id::Standard(0x800), &[]), None);
        assert_eq!(TxFrame::classic(Id::Extended(0x2000_0000), &[]), None);
        assert_eq!(TxFrame::classic(Id::Standard(1), &[0; 9]), None);
        assert_eq!(TxFrame::fd(Id::Standard(1), &[0; 65], false), None);
        assert_eq!(TxFrame::remote(Id::Standard(1), 9), None);
    }

    fn element(word0: u32, word1: u32, data_bytes: usize) -> Vec<u8> {
        let mut element = [word0.to_be_bytes(), word1.to_be_bytes()].concat();
        element.resize(8 + data_bytes, 0);
        element
    }

    #[test]
    fn received_header_is_decoded() {
        let frame = RxFrame::decode(RxSource::Fifo1, &element(0x5234_5678, 0x01B7_0000, 64));
        assert_eq!(frame.id, Id::Extended(0x1234_5678));
        assert!(frame.fd && frame.bit_rate_switched && !frame.remote && !frame.error_passive);
        assert_eq!((frame.length, frame.filter), (7, Some(1)));

        let frame = RxFrame::decode(
            RxSource::Fifo0,
            &element(1 << 31 | 1 << 29 | 0x123 << 18, 0x800F_BEEF, 8),
        );
        assert_eq!(frame.id, Id::Standard(0x123));
        assert!(frame.remote && frame.error_passive && !frame.fd && !frame.is_truncated());
        // A classic frame with a length code above 8 has 8 bytes
        assert_eq!((frame.length, frame.filter), (8, None));
        assert_eq!((frame.timestamp, frame.data()), (0xBEEF, &[][..]));

        let frame = RxFrame::decode(RxSource::Fifo0, &element(0, 1 << 21 | 15 << 16, 8));
        assert!(frame.is_truncated());
        assert_eq!((frame.length, frame.data().len()), (64, 8));
    }

    #[test]
    fn event_is_decoded() {
        let event = TxEvent::decode(&element(1 << 31 | 0x123 << 18, 0xA5BF_1234, 0));
        assert_eq!(event.id, Id::Standard(0x123));
        assert!(event.fd && event.bit_rate_switched && event.error_passive);
        assert_eq!((event.length, event.marker), (64, 0xA5));
        assert!(event.despite_cancellation);
        assert_eq!(event.timestamp, 0x1234);
        assert!(!TxEvent::decode(&element(0, 0x0048_0000, 0)).despite_cancellation);
    }

    #[test]
    fn invalid_id_has_a_description() {
        assert_eq!(std::format!("{InvalidId}"), "the CAN ID is out of range");
    }

    /// The element of UG 4.3.2 and 4.3.3, tables 18 and 19, whose first data byte is 0x11 and last one 0x77.
    #[test]
    fn user_guide_example_is_decoded_as_documented() {
        let words = [0x5234_5678, 0x01B7_0000, 0x4433_2211, 0x0077_6655_u32];
        let element: Vec<u8> = words.iter().flat_map(|word| word.to_be_bytes()).collect();
        for source in [RxSource::Fifo1, RxSource::Buffer(2)] {
            let frame = RxFrame::decode(source, &element);
            assert_eq!(frame.source, source);
            assert_eq!(frame.id, Id::Extended(0x1234_5678));
            assert_eq!(frame.data(), [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]);
            assert!(frame.fd && frame.bit_rate_switched);
            // Forwarding it gives the element of table 17, apart from the event
            let mut forwarded = [0; 72];
            assert_eq!(TxFrame::from(&frame).encode(&mut forwarded), 16);
            assert_eq!(forwarded[..4], element[..4]);
            assert_eq!(forwarded[4..8], [0x00, 0x37, 0x00, 0x00]);
            assert_eq!(forwarded[8..16], element[8..]);
        }
    }

    /// Codes 9 to 15 stand for 12, 16, 20, 24, 32, 48 and 64 bytes in CAN FD, and for 8 in classic CAN.
    #[test]
    fn every_length_has_its_code() {
        const LONG: [usize; 7] = [12, 16, 20, 24, 32, 48, 64];
        for bytes in 0..=64 {
            let frame = TxFrame::fd(Id::Standard(1), &[0xAA; 64][..bytes], false).unwrap();
            let (code, length) = match LONG.iter().position(|&length| bytes <= length) {
                Some(i) if bytes > 8 => (i + 9, LONG[i]),
                _ => (bytes, bytes),
            };
            assert_eq!((frame.dlc(), frame.data().len()), (code, length));
            assert_eq!(encode(&frame).1 >> 16 & 0xF, code as u32);
            // Padded with zeros
            assert!(frame.data()[..bytes].iter().all(|&byte| byte == 0xAA));
            assert!(frame.data()[bytes..].iter().all(|&byte| byte == 0));
        }
        for code in 0..16 {
            let length = |fd: u32| {
                let element = element(0, fd << 21 | code << 16, 64);
                RxFrame::decode(RxSource::Fifo0, &element).length
            };
            let code = code as usize;
            assert_eq!(length(0), code.min(8));
            assert_eq!(length(1), if code > 8 { LONG[code - 9] } else { code });
        }
    }

    /// UG tables 13 and 15: every field on its own.
    #[test]
    fn every_flag_of_a_frame_has_its_bit() {
        const ID: Id = Id::Standard(0);
        let classic = TxFrame::classic(ID, &[]).unwrap();
        assert_eq!(encode(&classic), (0, 0, 16));
        assert_eq!(encode(&classic.clone().with_event(0)).1, 1 << 23);
        assert_eq!(encode(&classic.with_event(0xA5)).1, 0xA5 << 24 | 1 << 23);
        assert_eq!(encode(&TxFrame::remote(ID, 0).unwrap()).0, 1 << 29);
        let fd = |brs| TxFrame::fd(ID, &[], brs).unwrap();
        assert_eq!(encode(&fd(false)), (0, 1 << 21, 16));
        assert_eq!(encode(&fd(true)), (0, 1 << 21 | 1 << 20, 16));
        let passive = fd(false).with_error_passive_indicator();
        assert_eq!(encode(&passive), (1 << 31, 1 << 21, 16));
        let id = |id| encode(&TxFrame::classic(id, &[]).unwrap()).0;
        assert_eq!(id(Id::Standard(0x7FF)), 0x1FFC_0000);
        assert_eq!(id(Id::Extended(0)), 1 << 30);
        assert_eq!(id(Id::Extended(0x1FFF_FFFF)), 0x5FFF_FFFF);

        let decode = |word0, word1| RxFrame::decode(RxSource::Fifo0, &element(word0, word1, 8));
        let none = decode(0, 0);
        assert!(!none.remote && !none.fd && !none.bit_rate_switched && !none.error_passive);
        assert_eq!((none.id, none.filter), (ID, Some(0)));
        assert!(decode(1 << 31, 0).error_passive && decode(1 << 29, 0).remote);
        assert!(decode(0, 1 << 21).fd && decode(0, 1 << 20).bit_rate_switched);
        assert_eq!(decode(1 << 30 | 5, 0).id, Id::Extended(5));
        assert_eq!(decode(0, 0x7F00_0000).filter, Some(127));
        assert_eq!(decode(0, 0x8000_0000).filter, None);

        let decode = |word0, word1| TxEvent::decode(&element(word0, word1, 0));
        let none = decode(0, 1 << 22);
        assert!(!none.remote && !none.fd && !none.bit_rate_switched && !none.error_passive);
        assert!(decode(1 << 31, 0).error_passive && decode(1 << 29, 0).remote);
        assert!(decode(0, 1 << 21).fd && decode(0, 1 << 20).bit_rate_switched);
        assert!(decode(0, 2 << 22).despite_cancellation);
        assert_eq!(decode(0, 15 << 16).length, 8); // A classic frame
        assert_eq!(decode(0, 0xFF00_0000).marker, 255);
    }
}

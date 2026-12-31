//! Acceptance filters (UG 4.2.3 and 4.2.4). A frame is handled by the first filter that matches it, except that
//! [`Action::HighPriority`] leaves storing it to the filters after that one.

/// What to do with a matching frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Action {
    /// The filter matches nothing.
    Disabled,
    /// Store it in RX FIFO 0.
    StoreInFifo0,
    /// Store it in RX FIFO 1.
    StoreInFifo1,
    /// Ignore it.
    Reject,
    /// Raise the high priority interrupt, without deciding where the frame is stored. That is up to the filters after
    /// this one or, if none matches, [`Config::unmatched_standard`](crate::Config::unmatched_standard) or
    /// [`Config::unmatched_extended`](crate::Config::unmatched_extended) (UG table 11).
    HighPriority,
    /// Raise the high priority interrupt and store it in RX FIFO 0.
    HighPriorityInFifo0,
    /// Raise the high priority interrupt and store it in RX FIFO 1.
    HighPriorityInFifo1,
}

/// How a debug message is marked, for a filter that stores it in an RX buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DebugMessage {
    /// The first one.
    A = 1,
    /// The second one.
    B = 2,
    /// The third one.
    C = 3,
}

/// Action code for storing in an RX buffer. The filter type is ignored.
const STORE_IN_BUFFER: u32 = 7;

const RANGE: u32 = 0;
const EITHER: u32 = 1;
const MASK: u32 = 2;
/// For extended IDs. The guide does not describe it, but TI's driver has it (`XID_EFT_RANGENOMASK`).
const RANGE_UNMASKED: u32 = 3;

/// What a filter needs from the rest of the configuration.
pub(crate) struct Needs {
    pub fifo0: bool,
    pub fifo1: bool,
    pub buffer: Option<u8>,
}

const fn needs(action: u32, id2: u32) -> Needs {
    Needs {
        fifo0: action == Action::StoreInFifo0 as u32
            || action == Action::HighPriorityInFifo0 as u32,
        fifo1: action == Action::StoreInFifo1 as u32
            || action == Action::HighPriorityInFifo1 as u32,
        buffer: if action == STORE_IN_BUFFER {
            Some((id2 & 0x3F) as u8)
        } else {
            None
        },
    }
}

macro_rules! filter {
    ($(#[$doc:meta])* $name:ident, $id:ty, $max:literal) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $name {
            kind: u32,
            action: u32,
            id1: $id,
            id2: $id,
        }

        impl $name {
            const fn new(kind: u32, action: Action, id1: $id, id2: $id) -> Self {
                assert!(id1 <= $max && id2 <= $max, "filter ID out of range");
                Self { kind, action: action as u32, id1, id2 }
            }

            /// Match one ID.
            ///
            /// # Panics
            ///
            /// If the ID is out of range.
            pub const fn exact(id: $id, action: Action) -> Self {
                Self::mask(id, $max, action)
            }

            /// Match two IDs.
            ///
            /// # Panics
            ///
            /// If an ID is out of range.
            pub const fn either(id1: $id, id2: $id, action: Action) -> Self {
                Self::new(EITHER, action, id1, id2)
            }

            /// Match the IDs from `first` to `last`, both included.
            ///
            /// # Panics
            ///
            /// If an ID is out of range, or `first` is above `last`.
            pub const fn range(first: $id, last: $id, action: Action) -> Self {
                assert!(first <= last, "filter range is reversed");
                Self::new(RANGE, action, first, last)
            }

            /// Match the IDs that equal `id` in the bits that are 1 in `mask`.
            ///
            /// # Panics
            ///
            /// If the ID or the mask is out of range.
            pub const fn mask(id: $id, mask: $id, action: Action) -> Self {
                Self::new(MASK, action, id, mask)
            }

            /// Store the frames with this ID in an RX buffer. While that has a frame that has not been read yet, this
            /// filter matches no other frame, so the next one goes on to the filters after this. The buffer has to be
            /// one of [`Config::rx_buffers`](crate::Config::rx_buffers).
            ///
            /// # Panics
            ///
            /// If the ID is out of range, or the buffer is above 63.
            pub const fn to_buffer(id: $id, buffer: u8) -> Self {
                assert!(id <= $max && buffer < 64, "filter ID or buffer out of range");
                Self { kind: RANGE, action: STORE_IN_BUFFER, id1: id, id2: buffer as $id }
            }

            /// Store the frames with this ID in an RX buffer as a debug message.
            ///
            /// # Panics
            ///
            /// As [`to_buffer`](Self::to_buffer).
            pub const fn to_debug_buffer(id: $id, message: DebugMessage, buffer: u8) -> Self {
                let mut filter = Self::to_buffer(id, buffer);
                filter.id2 |= (message as $id) << 9;
                filter
            }

            pub(crate) const fn needs(&self) -> Needs {
                needs(self.action, self.id2 as u32)
            }
        }
    };
}

filter!(
    /// A filter for frames with an 11-bit ID. The constructors panic if an ID is out of range: use them in a
    /// `const` to check at compile time.
    ///
    /// ```
    /// use tcan455x::{Action, Config, StandardFilter, config::Unmatched};
    ///
    /// const CONFIG: Config = Config {
    ///     standard_filters: &[
    ///         StandardFilter::exact(0x7DF, Action::StoreInFifo0),
    ///         // 0x120 to 0x12F
    ///         StandardFilter::mask(0x120, 0x7F0, Action::StoreInFifo0),
    ///     ],
    ///     // Otherwise the other frames are stored too
    ///     unmatched_standard: Unmatched::Reject,
    ///     ..Config::DEFAULT
    /// }
    /// .validated();
    /// ```
    StandardFilter,
    u16,
    0x7FF
);
filter!(
    /// A filter for frames with a 29-bit ID. The received ID is first masked with
    /// [`Config::extended_id_mask`](crate::Config::extended_id_mask). The constructors panic if an ID is out of
    /// range: use them in a `const` to check at compile time.
    ExtendedFilter,
    u32,
    0x1FFF_FFFF
);

impl StandardFilter {
    pub(crate) const BYTES: u16 = 4;

    pub(crate) fn encode(&self) -> u32 {
        self.kind << 30 | self.action << 27 | u32::from(self.id1) << 16 | u32::from(self.id2)
    }
}

impl ExtendedFilter {
    pub(crate) const BYTES: u16 = 8;

    /// Same as [`range`](Self::range), but without applying the global mask to the received ID.
    ///
    /// # Panics
    ///
    /// If an ID is out of range, or `first` is above `last`.
    pub const fn range_unmasked(first: u32, last: u32, action: Action) -> Self {
        assert!(first <= last, "filter range is reversed");
        Self::new(RANGE_UNMASKED, action, first, last)
    }

    pub(crate) fn encode(&self) -> [u32; 2] {
        [self.action << 29 | self.id1, self.kind << 30 | self.id2]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_filters_are_encoded() {
        use StandardFilter as F;
        for (filter, word) in [
            (F::exact(0x708, Action::StoreInFifo0), 0x8F08_07FF_u32),
            (F::either(0x123, 0x456, Action::StoreInFifo1), 0x5123_0456),
            (F::range(0x100, 0x1FF, Action::Reject), 0x1900_01FF),
            (F::mask(0x120, 0x7F0, Action::HighPriority), 0xA120_07F0),
            (F::exact(1, Action::HighPriorityInFifo0), 0xA801_07FF),
            (F::exact(1, Action::HighPriorityInFifo1), 0xB001_07FF),
            (F::to_buffer(0x123, 5), 0x3923_0005),
            (F::to_debug_buffer(0x123, DebugMessage::C, 5), 0x3923_0605),
        ] {
            assert_eq!(filter.encode(), word, "{filter:?}");
        }
        // No action bits: disabled, whatever the type
        assert_eq!(F::exact(1, Action::Disabled).encode() >> 27 & 7, 0);
    }

    #[test]
    fn extended_filters_are_encoded() {
        use ExtendedFilter as F;
        let id = 0x1234_5678;
        for (filter, words) in [
            (
                F::exact(id, Action::StoreInFifo0),
                [0x3234_5678, 0x9FFF_FFFF],
            ),
            (
                F::either(id, 1, Action::StoreInFifo1),
                [0x5234_5678, 0x4000_0001],
            ),
            (F::range(1, id, Action::Reject), [0x6000_0001, 0x1234_5678]),
            (
                F::range_unmasked(1, id, Action::StoreInFifo0),
                [0x2000_0001, 0xD234_5678],
            ),
            (F::to_buffer(id, 63), [0xF234_5678, 63]),
        ] {
            assert_eq!(filter.encode(), words, "{filter:?}");
        }
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn out_of_range_id_is_refused() {
        StandardFilter::exact(0x800, Action::Reject);
    }

    /// UG tables 9, 11 and 12: every code, for both ID types.
    #[test]
    fn every_action_and_type_has_its_code() {
        for (action, code) in [
            (Action::Disabled, 0),
            (Action::StoreInFifo0, 1),
            (Action::StoreInFifo1, 2),
            (Action::Reject, 3),
            (Action::HighPriority, 4),
            (Action::HighPriorityInFifo0, 5),
            (Action::HighPriorityInFifo1, 6),
        ] {
            let filter = StandardFilter::range(0, 0, action);
            assert_eq!(filter.encode(), code << 27, "{action:?}");
            let filter = ExtendedFilter::range(0, 0, action);
            assert_eq!(filter.encode(), [code << 29, 0], "{action:?}");
            let needs = filter.needs();
            assert_eq!((needs.fifo0, needs.fifo1), (code % 4 == 1, code % 4 == 2));
            assert_eq!(needs.buffer, None);
        }
        for (message, code) in [
            (DebugMessage::A, 0b01),
            (DebugMessage::B, 0b10),
            (DebugMessage::C, 0b11),
        ] {
            let filter = StandardFilter::to_debug_buffer(0, message, 63);
            assert_eq!(filter.encode(), 7 << 27 | code << 9 | 63);
            assert_eq!(filter.needs().buffer, Some(63));
            let filter = ExtendedFilter::to_debug_buffer(0, message, 63);
            assert_eq!(filter.encode(), [7 << 29, code << 9 | 63]);
            assert_eq!(filter.needs().buffer, Some(63));
        }
    }

    #[test]
    fn impossible_filters_are_refused() {
        const LAST: u16 = 0x7FF;
        const LAST_EXTENDED: u32 = 0x1FFF_FFFF;
        let action = Action::Reject;
        StandardFilter::range(LAST, LAST, action);
        ExtendedFilter::range_unmasked(LAST_EXTENDED, LAST_EXTENDED, action);
        let refused: [(&str, fn()); 9] = [
            ("filter ID", || {
                StandardFilter::either(1, LAST + 1, Action::Reject);
            }),
            ("filter ID", || {
                StandardFilter::mask(1, LAST + 1, Action::Reject);
            }),
            ("filter ID", || {
                ExtendedFilter::exact(LAST_EXTENDED + 1, Action::Reject);
            }),
            ("filter ID", || {
                ExtendedFilter::range_unmasked(1, LAST_EXTENDED + 1, Action::Reject);
            }),
            ("reversed", || {
                StandardFilter::range(2, 1, Action::Reject);
            }),
            ("reversed", || {
                ExtendedFilter::range(2, 1, Action::Reject);
            }),
            ("reversed", || {
                ExtendedFilter::range_unmasked(2, 1, Action::Reject);
            }),
            ("or buffer", || {
                StandardFilter::to_buffer(1, 64);
            }),
            ("or buffer", || {
                StandardFilter::to_buffer(LAST + 1, 0);
            }),
        ];
        for (reason, filter) in refused {
            let error = std::panic::catch_unwind(filter).expect_err(reason);
            assert!(error.downcast_ref::<&str>().unwrap().contains(reason));
        }
    }
}

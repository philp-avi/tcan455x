//! The traits of the `embedded-can` crate.

use core::{convert::Infallible, fmt::Debug};

use embedded_can::{ErrorKind, ExtendedId, Frame, StandardId};
use embedded_hal::{delay::DelayNs, digital::OutputPin, spi::SpiDevice};

use crate::{
    blocking,
    device::Error,
    frame::{Id, InvalidId, RxSource, TxFrame},
};

impl From<StandardId> for Id {
    fn from(id: StandardId) -> Self {
        Self::Standard(id.as_raw())
    }
}

impl From<ExtendedId> for Id {
    fn from(id: ExtendedId) -> Self {
        Self::Extended(id.as_raw())
    }
}

impl From<embedded_can::Id> for Id {
    fn from(id: embedded_can::Id) -> Self {
        match id {
            embedded_can::Id::Standard(id) => id.into(),
            embedded_can::Id::Extended(id) => id.into(),
        }
    }
}

impl TryFrom<Id> for embedded_can::Id {
    type Error = InvalidId;

    fn try_from(id: Id) -> Result<Self, InvalidId> {
        match id {
            Id::Standard(id) => StandardId::new(id).map(Self::Standard),
            Id::Extended(id) => ExtendedId::new(id).map(Self::Extended),
        }
        .ok_or(InvalidId)
    }
}

/// `new` and `new_remote` make classic CAN frames. For a CAN FD frame, `dlc` is the code for the length, which is not
/// the length itself above 8 bytes.
impl Frame for TxFrame {
    fn new(id: impl Into<embedded_can::Id>, data: &[u8]) -> Option<Self> {
        Self::classic(id.into(), data)
    }

    fn new_remote(id: impl Into<embedded_can::Id>, dlc: usize) -> Option<Self> {
        Self::remote(id.into(), dlc)
    }

    fn is_extended(&self) -> bool {
        matches!(self.id(), Id::Extended(_))
    }

    fn is_remote_frame(&self) -> bool {
        self.is_remote()
    }

    fn id(&self) -> embedded_can::Id {
        // Checked when the frame was made
        self.id().try_into().expect("frames have valid IDs")
    }

    fn dlc(&self) -> usize {
        self.dlc()
    }

    fn data(&self) -> &[u8] {
        self.data()
    }
}

impl<E: Debug> embedded_can::Error for Error<E> {
    fn kind(&self) -> ErrorKind {
        // None of these are errors on the bus
        ErrorKind::Other
    }
}

/// Uses the shared TX buffers and both RX FIFOs. The device must be configured and in normal mode. A received frame
/// becomes a [`TxFrame`], without what only an [`RxFrame`](crate::RxFrame) has, such as its timestamp.
impl<SPI, RST, D, const N: usize> embedded_can::nb::Can for blocking::Tcan455x<SPI, RST, D, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
{
    type Frame = TxFrame;
    type Error = Error<SPI::Error>;

    /// Never replaces a frame, so the result is always `Ok(None)`, or `WouldBlock` if there is no free buffer.
    fn transmit(&mut self, frame: &TxFrame) -> nb::Result<Option<TxFrame>, Self::Error> {
        match self.queue(frame) {
            Ok(_) => Ok(None),
            Err(Error::TxFull) => Err(nb::Error::WouldBlock),
            Err(error) => Err(nb::Error::Other(error)),
        }
    }

    fn receive(&mut self) -> nb::Result<TxFrame, Self::Error> {
        let config = self.config();
        let fifos = [
            (RxSource::Fifo0, config.rx_fifo0.elements),
            (RxSource::Fifo1, config.rx_fifo1.elements),
        ];
        for (source, elements) in fifos {
            if elements > 0
                && let Some(frame) = self.receive(source).map_err(nb::Error::Other)?
            {
                return Ok((&frame).into());
            }
        }
        Err(nb::Error::WouldBlock)
    }
}

/// As the implementation of [`embedded_can::nb::Can`], but asks the device again and again until it is done.
impl<SPI, RST, D, const N: usize> embedded_can::blocking::Can for blocking::Tcan455x<SPI, RST, D, N>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    D: DelayNs,
{
    type Frame = TxFrame;
    type Error = Error<SPI::Error>;

    fn transmit(&mut self, frame: &TxFrame) -> Result<(), Self::Error> {
        nb::block!(embedded_can::nb::Can::transmit(self, frame)).map(|_| ())
    }

    fn receive(&mut self) -> Result<TxFrame, Self::Error> {
        nb::block!(embedded_can::nb::Can::receive(self))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        config::{Config, DataSize, Operation, RxFifo, TxBuffers, TxOrder},
        device::Mode,
        sim::Sim,
    };

    const CONFIG: Config = Config {
        operation: Operation::Normal,
        rx_fifo0: RxFifo::new(4, DataSize::Bytes64),
        rx_fifo1: RxFifo::new(0, DataSize::Bytes64),
        tx_buffers: TxBuffers {
            dedicated: 0,
            shared: 2,
            order: TxOrder::Fifo,
            data_size: DataSize::Bytes64,
        },
        ..Config::DEFAULT
    }
    .validated();

    #[test]
    fn ids_are_converted() {
        let standard = StandardId::new(0x123).unwrap();
        let extended = ExtendedId::new(0x1234_5678).unwrap();
        assert_eq!(Id::from(standard), Id::Standard(0x123));
        assert_eq!(Id::from(extended), Id::Extended(0x1234_5678));
        for id in [Id::Standard(0x7FF), Id::Extended(0x1FFF_FFFF)] {
            assert_eq!(Id::from(embedded_can::Id::try_from(id).unwrap()), id);
        }
        for id in [Id::Standard(0x800), Id::Extended(0x2000_0000)] {
            assert_eq!(embedded_can::Id::try_from(id), Err(InvalidId));
        }
    }

    #[test]
    fn frame_trait() {
        let id = ExtendedId::new(0x123).unwrap();
        let frame = <TxFrame as Frame>::new(id, &[1, 2, 3]).unwrap();
        assert_eq!(Some(&frame), TxFrame::classic(id, &[1, 2, 3]).as_ref());
        assert!(frame.is_extended() && !frame.is_remote_frame() && frame.is_data_frame());
        assert_eq!(Frame::id(&frame), embedded_can::Id::Extended(id));
        assert_eq!(
            (Frame::dlc(&frame), Frame::data(&frame)),
            (3, &[1, 2, 3][..])
        );

        let id = StandardId::new(0x123).unwrap();
        let remote = TxFrame::new_remote(id, 5).unwrap();
        assert!(remote.is_remote_frame() && remote.is_standard());
        assert_eq!((Frame::dlc(&remote), Frame::data(&remote)), (5, &[][..]));

        assert_eq!(<TxFrame as Frame>::new(id, &[0; 9]), None);
        assert_eq!(TxFrame::new_remote(id, 9), None);
        let fd = TxFrame::fd(id, &[7; 64], false).unwrap();
        assert_eq!((Frame::dlc(&fd), Frame::data(&fd)), (15, &[7; 64][..]));
    }

    #[test]
    fn can_traits() {
        let sim = Sim::new();
        let mut can = sim.driver_with(CONFIG);
        can.configure().unwrap();
        can.set_mode(Mode::Normal).unwrap();
        assert!(matches!(
            embedded_can::nb::Can::receive(&mut can),
            Err(nb::Error::WouldBlock)
        ));

        sim.set_bus_busy(true);
        let id = StandardId::new(0x123).unwrap();
        let frame = <TxFrame as Frame>::new(id, &[1]).unwrap();
        for _ in 0..2 {
            assert_eq!(embedded_can::nb::Can::transmit(&mut can, &frame), Ok(None));
        }
        assert_eq!(
            embedded_can::nb::Can::transmit(&mut can, &frame),
            Err(nb::Error::WouldBlock)
        );
        sim.set_bus_busy(false);
        embedded_can::blocking::Can::transmit(&mut can, &frame).unwrap();

        sim.receive(0x700, &[4, 5]);
        let received: TxFrame = embedded_can::blocking::Can::receive(&mut can).unwrap();
        assert_eq!(
            received,
            TxFrame::classic(Id::Standard(0x700), &[4, 5]).unwrap()
        );
    }

    #[test]
    fn other_errors_are_returned() {
        let mut can = Sim::new().driver_with(CONFIG);
        can.configure().unwrap();
        let id = StandardId::new(0x123).unwrap();
        let frame = TxFrame::classic(id, &[]).unwrap().with_event(1); // There is no FIFO for it
        let error = embedded_can::blocking::Can::transmit(&mut can, &frame).unwrap_err();
        assert_eq!(error, Error::InvalidFrame);
        assert_eq!(embedded_can::Error::kind(&error), ErrorKind::Other);
    }
}

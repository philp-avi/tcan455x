#![doc = include_str!("../README.md")]
#![no_std]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

#[macro_use]
mod logging;

pub mod blocking;
pub mod config;
mod controller;
mod device;
mod embedded_can;
pub mod filter;
mod flags;
mod frame;
mod queues;
mod regs;
#[cfg(test)]
mod sim;
pub mod status;

pub use config::Config;
pub use controller::{Controller, Event, SendError, WakeSource};
pub use device::{DEFAULT_BUFFER_BYTES, Error, Mode, Tcan455x};
pub use filter::{Action, ExtendedFilter, StandardFilter};
pub use flags::{CanInterrupts, DeviceInterrupts, SpiErrors};
pub use frame::{
    CLASSIC_MAX_BYTES, FD_MAX_BYTES, Id, InvalidId, RxFrame, RxSource, TxEvent, TxFrame,
};
pub use queues::{OffBus, Queues, Receiver, Runner, Sender, TrySendError, split};

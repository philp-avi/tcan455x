//! What the programs have in common. To use another board, change the pins in [`board`].

#![no_std]

extern crate alloc;

use esp_alloc as _; // The allocator, also for the programs that do not allocate

pub mod board;
mod logger;
pub mod testing;

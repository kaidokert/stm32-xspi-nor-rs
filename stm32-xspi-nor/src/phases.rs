//! Shared CCR phase encodings for STM32 QUADSPI and OCTOSPI.

use crate::{Addressing, Command};

/// Bus lines used by a command phase; `None` omits the phase.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[repr(u8)]
pub(crate) enum Lines {
    None = 0b00,
    One = 0b01,
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[repr(u8)]
pub(crate) enum AddressSize {
    /// Reset value written when there is no address phase.
    Bits8 = 0b00,
    Bits24 = 0b10,
    Bits32 = 0b11,
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub(crate) struct Phases {
    pub instruction: Lines,
    pub address: Lines,
    pub address_size: AddressSize,
    pub data: Lines,
}

impl Phases {
    pub(crate) const fn of(command: &Command, data_len: usize) -> Self {
        let (address, address_size) = match command.address {
            None => (Lines::None, AddressSize::Bits8),
            Some((_, Addressing::ThreeByte)) => (Lines::One, AddressSize::Bits24),
            Some((_, Addressing::FourByte)) => (Lines::One, AddressSize::Bits32),
        };
        Self {
            instruction: Lines::One,
            address,
            address_size,
            data: if data_len == 0 {
                Lines::None
            } else {
                Lines::One
            },
        }
    }
}

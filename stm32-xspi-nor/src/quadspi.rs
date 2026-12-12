//! STM32 QUADSPI (F7, L4) in single-line indirect mode using direct MMIO register access.
//!
//! Clocks and GPIO alternate functions must be configured before calling [`Quadspi::configure`].
//! Assumes `BASE` points to an STM32 QUADSPI register block with exclusive peripheral ownership.
//! Direct register access covers both STM32F7 and STM32L4 without per-chip PAC features.

use core::ptr::{read_volatile, write_volatile};

use crate::phases::{AddressSize, Lines, Phases};
use crate::{Command, Controller, NorError, NorPart, Opcode};

/// Maximum status-register polls per wait loop.
const POLL_MAX: u32 = 1_000_000;

/// Register offsets in the QUADSPI peripheral block.
#[derive(Copy, Clone)]
#[repr(usize)]
enum Reg {
    Cr = 0x00,
    Dcr = 0x04,
    Sr = 0x08,
    Fcr = 0x0C,
    Dlr = 0x10,
    Ccr = 0x14,
    Ar = 0x18,
    Dr = 0x20,
}

struct Cr;

impl Cr {
    const EN: u32 = 1 << 0;
    const ABORT: u32 = 1 << 1;
    const PRESCALER_SHIFT: u32 = 24;
}

struct Dcr;

impl Dcr {
    const FSIZE_SHIFT: u32 = 16;
    /// `CSHT`: eight cycles of chip-select high between commands, the field's most. The
    /// MT25Q family needs 50 ns after a command other than a read (tSHSL2, MT25QL512ABB
    /// datasheet Rev. F, AC Characteristics); eight cycles give that for a bus clock up
    /// to 160 MHz, and 148 ns at 54 MHz.
    const CSHT_8: u32 = 7 << 8;
}

#[derive(Copy, Clone)]
struct Sr(u32);

impl Sr {
    const fn tef(self) -> bool {
        self.0 & (1 << 0) != 0
    }

    const fn tcf(self) -> bool {
        self.0 & (1 << 1) != 0
    }

    const fn ftf(self) -> bool {
        self.0 & (1 << 2) != 0
    }

    const fn busy(self) -> bool {
        self.0 & (1 << 5) != 0
    }
}

struct Fcr;

impl Fcr {
    const CTEF: u32 = 1 << 0;
    const CTCF: u32 = 1 << 1;
}

/// `QUADSPI_CCR.FMODE` values.
#[derive(Copy, Clone)]
#[repr(u8)]
enum Fmode {
    IndirectWrite = 0b00,
    IndirectRead = 0b01,
}

/// `QUADSPI_CCR` builder masking each field to its width so fields cannot overlap.
#[derive(Copy, Clone)]
struct Ccr(u32);

impl Ccr {
    const fn field(self, offset: u32, width: u32, value: u8) -> Self {
        let mask = ((1 << width) - 1) << offset;
        Self((self.0 & !mask) | ((value as u32) << offset & mask))
    }

    const fn instruction(self, opcode: Opcode) -> Self {
        self.field(0, 8, opcode.code())
    }

    const fn imode(self, lines: Lines) -> Self {
        self.field(8, 2, lines as u8)
    }

    const fn admode(self, lines: Lines) -> Self {
        self.field(10, 2, lines as u8)
    }

    const fn adsize(self, size: AddressSize) -> Self {
        self.field(12, 2, size as u8)
    }

    const fn dmode(self, lines: Lines) -> Self {
        self.field(24, 2, lines as u8)
    }

    const fn fmode(self, mode: Fmode) -> Self {
        self.field(26, 2, mode as u8)
    }

    const fn of(command: &Command, mode: Fmode, data_len: usize) -> Self {
        let phases = Phases::of(command, data_len);
        Self(0)
            .instruction(command.instruction)
            .imode(phases.instruction)
            .admode(phases.address)
            .adsize(phases.address_size)
            .dmode(phases.data)
            .fmode(mode)
    }
}

/// STM32 QUADSPI controller at register base address `BASE`.
///
/// Direct transfers require a handle acquired during configuration.
///
/// ```compile_fail
/// use stm32_xspi_nor::{Controller, Command, Opcode, quadspi::Quadspi};
/// Quadspi::<1>::write(Command::bare(Opcode::WriteEnable), &[]).unwrap();
/// ```
pub struct Quadspi<const BASE: usize> {
    _private: (),
}

/// STM32F7 and STM32L4 QUADSPI peripheral at `0xA000_1000`.
pub type QuadspiA0001000 = Quadspi<0xA000_1000>;

impl<const BASE: usize> Quadspi<BASE> {
    /// Configures QUADSPI for part `D` in single-line indirect mode with bus clock
    /// `kernel_clock / (prescaler + 1)`.
    ///
    /// Aborts any active or memory-mapped transfer before modifying `DCR` and `CR`.
    /// Clocks and pins must already be configured. Returns [`NorError::Timeout`] if the
    /// controller remains busy after aborting, leaving `DCR` and prescaler unchanged.
    ///
    /// # Safety
    ///
    /// The register block must be valid, aligned, clocked and exclusively owned
    /// for the lifetime of the returned handle, including interrupt and DMA access.
    /// No code or data may rely on memory mapping while this controller is in use.
    /// `BASE` must be the address of the supported QUADSPI block.
    pub unsafe fn configure<D: NorPart>(prescaler: u8) -> Result<Self, NorError> {
        const {
            assert!(D::CAPACITY.is_power_of_two() && D::CAPACITY >= 2);
            assert!(D::CAPACITY as u64 <= 1 << 32);
        };
        let fsize = D::CAPACITY.trailing_zeros() - 1;
        let cr = Self::reg(Reg::Cr);
        // SAFETY: 32-bit MMIO access to QUADSPI_CR at BASE under exclusive ownership per module docs.
        unsafe { write_volatile(cr, read_volatile(cr) | Cr::ABORT) };
        if !(0..POLL_MAX).any(|_| !Self::status().busy()) {
            return Err(NorError::Timeout);
        }
        // Controller is idle, so DCR and prescaler may be updated while disabled.
        // SAFETY: 32-bit MMIO accesses to QUADSPI CR/DCR at BASE under exclusive ownership per module docs.
        unsafe {
            write_volatile(cr, 0);
            write_volatile(Self::reg(Reg::Dcr), fsize << Dcr::FSIZE_SHIFT | Dcr::CSHT_8);
            write_volatile(cr, u32::from(prescaler) << Cr::PRESCALER_SHIFT | Cr::EN);
        }
        Ok(Self { _private: () })
    }

    fn reg(reg: Reg) -> *mut u32 {
        (BASE + reg as usize) as *mut u32
    }

    fn status() -> Sr {
        // SAFETY: 32-bit MMIO read of QUADSPI_SR at BASE under exclusive ownership per module docs.
        Sr(unsafe { read_volatile(Self::reg(Reg::Sr)) })
    }

    fn wait_not_busy() -> Result<(), NorError> {
        for _ in 0..POLL_MAX {
            if !Self::status().busy() {
                return Ok(());
            }
        }
        Self::abort();
        Err(NorError::Timeout)
    }

    /// Aborts a stalled command so subsequent commands do not keep timing out on `BUSY`.
    fn abort() {
        let cr = Self::reg(Reg::Cr);
        // SAFETY: 32-bit MMIO access to QUADSPI_CR at BASE under exclusive ownership per module docs.
        unsafe { write_volatile(cr, read_volatile(cr) | Cr::ABORT) };
        for _ in 0..POLL_MAX {
            if !Self::status().busy() {
                break;
            }
        }
    }

    fn wait_flag(done: fn(Sr) -> bool) -> Result<(), NorError> {
        for _ in 0..POLL_MAX {
            let status = Self::status();
            if status.tef() {
                return Err(NorError::Bus);
            }
            if done(status) {
                return Ok(());
            }
        }
        Self::abort();
        Err(NorError::Timeout)
    }

    /// Starts one indirect command (`CCR` triggers with no address and no write data;
    /// `AR` triggers with an address; the first `DR` byte triggers indirect writes with data).
    fn start(command: Command, mode: Fmode, data_len: usize) -> Result<(), NorError> {
        let dl = if data_len != 0 {
            Some(u32::try_from(data_len - 1).map_err(|_| NorError::OutOfBounds)?)
        } else {
            None
        };
        Self::wait_not_busy()?;
        let ccr = Ccr::of(&command, mode, data_len);
        // Clear stale TEF/TCF before starting the command.
        // SAFETY: 32-bit MMIO writes to QUADSPI FCR/DLR/CCR/AR at BASE under exclusive ownership per module docs.
        unsafe {
            write_volatile(Self::reg(Reg::Fcr), Fcr::CTEF | Fcr::CTCF);
            if let Some(dl) = dl {
                write_volatile(Self::reg(Reg::Dlr), dl);
            }
            write_volatile(Self::reg(Reg::Ccr), ccr.0);
            if let Some((address, _)) = command.address {
                write_volatile(Self::reg(Reg::Ar), address);
            }
        }
        Ok(())
    }

    fn data_register() -> *mut u8 {
        // A byte access moves one byte through the FIFO.
        Self::reg(Reg::Dr) as *mut u8
    }
}

impl<const BASE: usize> Controller for Quadspi<BASE> {
    fn read(&mut self, command: Command, buf: &mut [u8]) -> Result<(), NorError> {
        Self::start(command, Fmode::IndirectRead, buf.len())?;
        for slot in buf.iter_mut() {
            Self::wait_flag(Sr::ftf)?;
            // SAFETY: `data_register()` is the 1-byte MMIO view of `DR` at `BASE` under exclusive ownership per module docs.
            *slot = unsafe { read_volatile(Self::data_register()) };
        }
        Self::wait_flag(Sr::tcf)
    }

    fn write(&mut self, command: Command, data: &[u8]) -> Result<(), NorError> {
        Self::start(command, Fmode::IndirectWrite, data.len())?;
        for &byte in data {
            Self::wait_flag(Sr::ftf)?;
            // SAFETY: `data_register()` is the 1-byte MMIO view of `DR` at `BASE` under exclusive ownership per module docs.
            unsafe { write_volatile(Self::data_register(), byte) };
        }
        Self::wait_flag(Sr::tcf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Addressing;

    #[test]
    fn a_three_byte_read_matches_the_reference_manual_encoding() {
        let command = Command {
            instruction: Opcode::Read,
            address: Some((0, Addressing::ThreeByte)),
        };
        // IMODE=01, ADMODE=01, ADSIZE=10, DMODE=01, FMODE=01, INSTRUCTION=0x03.
        assert_eq!(
            Ccr::of(&command, Fmode::IndirectRead, 4).0,
            0b01 << 26 | 0b01 << 24 | 0b10 << 12 | 0b01 << 10 | 0b01 << 8 | 0x03
        );
    }

    #[test]
    fn a_bare_write_enable_has_only_an_instruction_phase() {
        let command = Command {
            instruction: Opcode::WriteEnable,
            address: None,
        };
        assert_eq!(
            Ccr::of(&command, Fmode::IndirectWrite, 0).0,
            0b01 << 8 | 0x06
        );
    }

    #[test]
    fn a_four_byte_program_uses_a_32_bit_address() {
        let command = Command {
            instruction: Opcode::PageProgram4,
            address: Some((0, Addressing::FourByte)),
        };
        assert_eq!(
            Ccr::of(&command, Fmode::IndirectWrite, 1).0,
            0b01 << 24 | 0b11 << 12 | 0b01 << 10 | 0b01 << 8 | 0x12
        );
    }
}

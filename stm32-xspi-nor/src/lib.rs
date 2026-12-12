#![no_std]
#![deny(unsafe_code)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(missing_docs)]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

//! `embedded-storage` NOR flash driver for serial NOR parts on STM32 QUADSPI (F7, L4)
//! and OCTOSPI (H735) in single-line (1-1-1) indirect mode.
//!
//! [`Controller`] executes a single indirect-mode transfer: [`quadspi`] accesses the
//! F7/L4 QUADSPI register block directly, and `octospi` (enabled with the `octospi-h735`
//! feature) drives STM32H735 OCTOSPI1 through the `stm32h7` PAC. [`Nor`] implements the
//! flash protocol: JEDEC ID check, status polling, page-split programming, sector erase,
//! reads, and vendor fail-flag checks. [`Window`] exposes one sector-aligned subrange of
//! a flash as its own [`NorFlash`].
//!
//! Callers describe the fitted part with [`NorPart`] and provide a monotonic clock and
//! idle hook via [`Pace`]. Peripheral clocks and GPIO alternate functions must be
//! configured before calling [`quadspi::Quadspi::configure`] or
//! `octospi::Octospi1::configure` (`octospi::start` also enables the OCTOSPI1 and I/O
//! manager clocks in RCC). While waiting for a program or erase to complete, [`Nor`]
//! calls [`Pace::idle`] between busy-status polls.
//!
//! # Example
//!
//! ```no_run
//! use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
//! use stm32_xspi_nor::quadspi::QuadspiA0001000;
//! use stm32_xspi_nor::{Addressing, MacronixSecurity, Nor, NorPart, Pace};
//!
//! struct FlashPart;
//! impl NorPart for FlashPart {
//!     const CAPACITY: usize = 8 * 1024 * 1024;
//!     const SECTOR: usize = 4096;
//!     const PAGE: usize = 256;
//!     const JEDEC: [u8; 3] = [0xc2, 0x20, 0x17];
//!     const ADDRESSING: Addressing = Addressing::ThreeByte;
//!     type Fail = MacronixSecurity;
//! }
//!
//! struct Millis;
//! impl Pace for Millis {
//!     const TICK_US: u32 = 1_000;
//!     fn now() -> u64 {
//!         todo!()
//!     }
//!     fn idle() {}
//! }
//!
//! // SAFETY: board startup has enabled clocks and pins, and reserves this valid
//! // QUADSPI block exclusively for this handle, including across interrupts.
//! let controller = unsafe { QuadspiA0001000::configure::<FlashPart>(3) }.unwrap();
//! let mut flash = Nor::<_, Millis, FlashPart>::new(controller);
//! flash.check_part().unwrap();
//!
//! let mut buf = [0u8; 16];
//! flash.read(0, &mut buf).unwrap();
//! flash.erase(0, 4096).unwrap();
//! flash.write(0, &[1, 2, 3, 4]).unwrap();
//! ```

use core::marker::PhantomData;

use embedded_storage::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash, check_erase, check_read,
    check_write,
};

#[cfg(feature = "octospi-h735")]
#[allow(unsafe_code)]
pub mod octospi;
#[allow(unsafe_code)]
pub mod quadspi;

mod phases;

/// Serial NOR flash opcodes issued by [`Nor`].
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[repr(u8)]
pub enum Opcode {
    /// RDID: read three-byte JEDEC identity.
    ReadId = 0x9F,
    /// RDSR: read status register.
    ReadStatus = 0x05,
    /// WREN: set write-enable latch before program or erase.
    WriteEnable = 0x06,
    /// RDFSR: read Micron flag status register.
    ReadFlagStatus = 0x70,
    /// CLFSR: clear Micron flag status register error bits.
    ClearFlagStatus = 0x50,
    /// RDSCUR: read Macronix security register (`P_FAIL` / `E_FAIL`).
    ReadSecurity = 0x2B,
    /// READ: read data with 3-byte address.
    Read = 0x03,
    /// READ4B: read data with 4-byte address.
    Read4 = 0x13,
    /// PP: page program with 3-byte address.
    PageProgram = 0x02,
    /// PP4B: page program with 4-byte address.
    PageProgram4 = 0x12,
    /// SE (4 KiB): sector erase with 3-byte address.
    SectorErase = 0x20,
    /// SE4B (4 KiB): sector erase with 4-byte address.
    SectorErase4 = 0x21,
}

impl Opcode {
    /// Returns the instruction byte sent on the bus.
    pub const fn code(self) -> u8 {
        self as u8
    }
}

const SR_WEL: u8 = 0x02;
const SR_WIP: u8 = 0x01;
const SCUR_P_FAIL: u8 = 1 << 5;
const SCUR_E_FAIL: u8 = 1 << 6;
/// Micron flag status register erase (bit 5), program (bit 4), and protection (bit 1) error bits.
const FSR_ERRORS: u8 = (1 << 5) | (1 << 4) | (1 << 1);

/// Maximum busy wait before reporting [`NorError::Timeout`].
/// A 4 KiB sector erase on typical serial NOR parts completes in under 400 ms.
const WIP_DEADLINE_MS: u64 = 2_000;

/// Address width encoded into flash commands.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum Addressing {
    /// 3-byte address opcodes, for parts up to 16 MiB.
    ThreeByte,
    /// Explicit 4-byte address opcodes, independent of the part's address-mode register.
    FourByte,
}

impl Addressing {
    const fn read(self) -> Opcode {
        match self {
            Self::ThreeByte => Opcode::Read,
            Self::FourByte => Opcode::Read4,
        }
    }

    const fn program(self) -> Opcode {
        match self {
            Self::ThreeByte => Opcode::PageProgram,
            Self::FourByte => Opcode::PageProgram4,
        }
    }

    const fn sector_erase(self) -> Opcode {
        match self {
            Self::ThreeByte => Opcode::SectorErase,
            Self::FourByte => Opcode::SectorErase4,
        }
    }

    /// Maximum addressable byte capacity for this address width.
    const fn reach(self) -> u64 {
        match self {
            Self::ThreeByte => 1 << 24,
            Self::FourByte => 1 << 32,
        }
    }
}

/// Program or erase operation verified by [`FailCheck`].
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum Mutation {
    /// Page program (`PP` / `PP4B`).
    Program,
    /// Sector erase (`SE` / `SE4B`).
    Erase,
}

/// Vendor-specific check for program/erase failure after the busy bit clears.
///
/// Busy-clear alone cannot detect a rejected program or erase on a protected sector.
pub trait FailCheck {
    /// Clears stale error flags once the part is ready, before issuing a program or erase.
    fn prepare<C: Controller>(_controller: &mut C) -> Result<(), NorError> {
        Ok(())
    }

    /// Checks whether `mutation` succeeded after the busy bit clears.
    fn check<C: Controller>(controller: &mut C, mutation: Mutation) -> Result<(), NorError>;
}

/// No vendor fail-flag check; any completed command is treated as applied.
pub struct NoFlags;

impl FailCheck for NoFlags {
    fn check<C: Controller>(_: &mut C, _: Mutation) -> Result<(), NorError> {
        Ok(())
    }
}

/// Macronix security register (`RDSCUR`) `P_FAIL` and `E_FAIL` check.
///
/// Each flag clears only on a subsequent success of the same operation kind, so
/// programs check `P_FAIL` and erases check `E_FAIL`.
pub struct MacronixSecurity;

impl FailCheck for MacronixSecurity {
    fn check<C: Controller>(controller: &mut C, mutation: Mutation) -> Result<(), NorError> {
        let flag = match mutation {
            Mutation::Program => SCUR_P_FAIL,
            Mutation::Erase => SCUR_E_FAIL,
        };
        let mut security = [0; 1];
        controller.read(Command::bare(Opcode::ReadSecurity), &mut security)?;
        if security[0] & flag != 0 {
            Err(NorError::Rejected)
        } else {
            Ok(())
        }
    }
}

/// Micron flag status register (`RDFSR`) erase, program, and protection error check.
///
/// Flags remain latched until `CLFSR`, so [`FailCheck::prepare`] clears them before
/// every program or erase, and [`FailCheck::check`] clears them again after a failure.
pub struct MicronFlagStatus;

impl FailCheck for MicronFlagStatus {
    fn prepare<C: Controller>(controller: &mut C) -> Result<(), NorError> {
        controller.write(Command::bare(Opcode::ClearFlagStatus), &[])
    }

    fn check<C: Controller>(controller: &mut C, _: Mutation) -> Result<(), NorError> {
        let mut flags = [0; 1];
        controller.read(Command::bare(Opcode::ReadFlagStatus), &mut flags)?;
        if flags[0] & FSR_ERRORS == 0 {
            return Ok(());
        }
        // Return the failure even if CLFSR fails; the next operation's `prepare` clears it again.
        let _ = controller.write(Command::bare(Opcode::ClearFlagStatus), &[]);
        Err(NorError::Rejected)
    }
}

/// Geometry, identity, addressing, and fail-flag policy for a serial NOR flash part.
pub trait NorPart {
    /// Total capacity in bytes; must be a power of two within [`Self::ADDRESSING`].
    const CAPACITY: usize;
    /// Erase size in bytes. The supported 0x20 and 0x21 commands erase exactly 4096 bytes.
    const SECTOR: usize;
    /// Program page size in bytes; must be a power of two `<= SECTOR`.
    const PAGE: usize;
    /// Expected three-byte `RDID` response.
    const JEDEC: [u8; 3];
    /// Command addressing mode.
    const ADDRESSING: Addressing;
    /// Program/erase failure check implementation.
    type Fail: FailCheck;
}

/// Monotonic clock and idle hook used while polling flash busy status.
pub trait Pace {
    /// Microseconds per tick of [`Self::now`]; must be non-zero.
    const TICK_US: u32;
    /// Current monotonic tick count in units of [`Self::TICK_US`].
    fn now() -> u64;
    /// Called between busy-status reads (yield or spin).
    fn idle();
}

/// Error returned by [`Nor`] and [`Controller`] operations.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum NorError {
    /// Controller reported a bus transfer error.
    Bus,
    /// Offset or length was not aligned to the required boundary.
    NotAligned,
    /// Offset or range exceeded flash or window capacity.
    OutOfBounds,
    /// Controller or flash did not become ready before the timeout.
    Timeout,
    /// Write enable did not latch, or the flash reported a program or erase failure.
    Rejected,
}

/// Error returned by [`Nor::check_part`].
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum PartCheckError {
    /// Waiting for ready or reading `RDID` failed.
    ReadFailed(NorError),
    /// `RDID` returned a JEDEC ID that did not match [`NorPart::JEDEC`].
    Mismatch {
        /// Three-byte JEDEC ID read from the device.
        fitted: [u8; 3],
    },
}

impl NorFlashError for NorError {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Self::NotAligned => NorFlashErrorKind::NotAligned,
            Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            Self::Bus | Self::Timeout | Self::Rejected => NorFlashErrorKind::Other,
        }
    }
}

impl From<NorFlashErrorKind> for NorError {
    fn from(kind: NorFlashErrorKind) -> Self {
        match kind {
            NorFlashErrorKind::NotAligned => Self::NotAligned,
            NorFlashErrorKind::OutOfBounds => Self::OutOfBounds,
            _ => Self::Bus,
        }
    }
}

/// Single-line indirect-mode command consisting of an instruction and optional address.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Command {
    /// Opcode transmitted during the instruction phase.
    pub instruction: Opcode,
    /// Optional byte address and address width.
    pub address: Option<(u32, Addressing)>,
}

impl Command {
    /// Creates a command with an instruction phase and no address phase.
    pub const fn bare(instruction: Opcode) -> Self {
        Self {
            instruction,
            address: None,
        }
    }

    /// Creates a command with an instruction phase and an address phase.
    pub const fn at(instruction: Opcode, address: u32, addressing: Addressing) -> Self {
        Self {
            instruction,
            address: Some((address, addressing)),
        }
    }
}

/// Low-level controller executing single-line indirect-mode transfers.
///
/// Implementations bound every status poll and abort any timed-out command so later
/// commands can proceed.
pub trait Controller {
    /// Runs `command` and reads `buf.len()` bytes (`buf` is non-empty).
    fn read(&mut self, command: Command, buf: &mut [u8]) -> Result<(), NorError>;
    /// Runs `command` and writes `data` (which may be empty).
    fn write(&mut self, command: Command, data: &[u8]) -> Result<(), NorError>;
}

/// NOR flash owning its controller for the entire command sequence.
pub struct Nor<C, P, D> {
    controller: C,
    part: PhantomData<(P, D)>,
}

impl<C: Controller, P: Pace, D: NorPart> Nor<C, P, D> {
    /// Takes ownership of the configured controller.
    pub const fn new(controller: C) -> Self {
        let () = Self::GEOMETRY;
        Self {
            controller,
            part: PhantomData,
        }
    }

    const GEOMETRY: () = {
        assert!(D::CAPACITY.is_power_of_two());
        assert!(D::CAPACITY as u64 <= D::ADDRESSING.reach());
        assert!(D::SECTOR == 4096 && D::SECTOR <= D::CAPACITY);
        assert!(D::PAGE.is_power_of_two() && D::PAGE <= D::SECTOR);
    };

    /// [`WIP_DEADLINE_MS`] converted to [`Pace`] ticks to avoid dividing on each poll.
    const WIP_DEADLINE: u64 = {
        assert!(P::TICK_US > 0);
        (WIP_DEADLINE_MS * 1_000).div_ceil(P::TICK_US as u64)
    };

    /// Reads the three-byte JEDEC identity (`RDID`).
    pub fn read_id(&mut self) -> Result<[u8; 3], NorError> {
        let () = Self::GEOMETRY;
        let mut id = [0; 3];
        self.controller
            .read(Command::bare(Opcode::ReadId), &mut id)?;
        Ok(id)
    }

    /// Waits for the flash to become idle and verifies its JEDEC ID matches [`NorPart::JEDEC`].
    ///
    /// A microcontroller reset does not stop an in-progress flash erase, and a busy part
    /// ignores `RDID`, so this polls the status register until idle before reading the ID.
    pub fn check_part(&mut self) -> Result<(), PartCheckError> {
        let () = Self::GEOMETRY;
        self.wait_ready().map_err(PartCheckError::ReadFailed)?;
        let id = self.read_id().map_err(PartCheckError::ReadFailed)?;
        if id == D::JEDEC {
            Ok(())
        } else {
            Err(PartCheckError::Mismatch { fitted: id })
        }
    }

    fn wait_ready(&mut self) -> Result<(), NorError> {
        let start = P::now();
        loop {
            let mut status = [0; 1];
            self.controller
                .read(Command::bare(Opcode::ReadStatus), &mut status)?;
            if status[0] & SR_WIP == 0 {
                return Ok(());
            }
            if P::now().wrapping_sub(start) >= Self::WIP_DEADLINE {
                return Err(NorError::Timeout);
            }
            P::idle();
        }
    }

    fn mutate(
        &mut self,
        command: Command,
        data: &[u8],
        mutation: Mutation,
    ) -> Result<(), NorError> {
        self.wait_ready()?;
        D::Fail::prepare(&mut self.controller)?;
        self.controller
            .write(Command::bare(Opcode::WriteEnable), &[])?;
        // A completed transfer does not mean the part accepted WREN.
        let mut status = [0; 1];
        self.controller
            .read(Command::bare(Opcode::ReadStatus), &mut status)?;
        if status[0] & SR_WEL == 0 {
            return Err(NorError::Rejected);
        }
        self.controller.write(command, data)?;
        self.wait_ready()?;
        D::Fail::check(&mut self.controller, mutation)
    }
}

impl<C, P, D> ErrorType for Nor<C, P, D> {
    type Error = NorError;
}

impl<C: Controller, P: Pace, D: NorPart> ReadNorFlash for Nor<C, P, D> {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        check_read(self, offset, bytes.len()).map_err(NorError::from)?;
        if bytes.is_empty() {
            return Ok(());
        }
        // A prior timeout can leave the flash busy, and a busy part ignores reads.
        self.wait_ready()?;
        self.controller.read(
            Command::at(D::ADDRESSING.read(), offset, D::ADDRESSING),
            bytes,
        )
    }

    fn capacity(&self) -> usize {
        let () = Self::GEOMETRY;
        D::CAPACITY
    }
}

impl<C: Controller, P: Pace, D: NorPart> NorFlash for Nor<C, P, D> {
    const WRITE_SIZE: usize = 1;
    const ERASE_SIZE: usize = D::SECTOR;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        check_erase(self, from, to).map_err(NorError::from)?;
        let erase = D::ADDRESSING.sector_erase();
        let mut address = from;
        while address < to {
            self.mutate(
                Command::at(erase, address, D::ADDRESSING),
                &[],
                Mutation::Erase,
            )?;
            address += D::SECTOR as u32;
        }
        Ok(())
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        check_write(self, offset, bytes.len()).map_err(NorError::from)?;
        let program = D::ADDRESSING.program();
        let mut address = offset as usize;
        let mut rest = bytes;
        while !rest.is_empty() {
            // Page program wraps within its page, so split writes at page boundaries.
            let len = (D::PAGE - (address % D::PAGE)).min(rest.len());
            let Some((chunk, tail)) = rest.split_at_checked(len) else {
                break;
            };
            self.mutate(
                Command::at(program, address as u32, D::ADDRESSING),
                chunk,
                Mutation::Program,
            )?;
            address += len;
            rest = tail;
        }
        Ok(())
    }
}

/// Sector-aligned subrange of a [`NorFlash`], translating window-relative offsets.
pub struct Window<F> {
    flash: F,
    base: u32,
    size: u32,
}

impl<F: NorFlash> Window<F> {
    /// Creates a window of `size` bytes starting at `base`.
    ///
    /// Returns `None` if the range overflows, exceeds `flash.capacity()`, or is not
    /// aligned to `F::ERASE_SIZE`.
    pub fn new(flash: F, base: u32, size: u32) -> Option<Self> {
        let erase = F::ERASE_SIZE as u32;
        let end = base.checked_add(size)?;
        let fits = end as usize <= flash.capacity()
            && base.is_multiple_of(erase)
            && size.is_multiple_of(erase);
        fits.then_some(Self { flash, base, size })
    }
}

impl<C, P, D: NorPart> Window<Nor<C, P, D>> {
    /// Creates a window of `SIZE` bytes starting at `BASE`, checked at compile time.
    pub const fn of<const BASE: u32, const SIZE: u32>(flash: Nor<C, P, D>) -> Self {
        const {
            assert!(BASE as u64 + SIZE as u64 <= D::CAPACITY as u64);
            assert!(BASE as u64 + SIZE as u64 <= u32::MAX as u64);
            assert!(
                (BASE as usize).is_multiple_of(D::SECTOR)
                    && (SIZE as usize).is_multiple_of(D::SECTOR)
            );
        }
        Self {
            flash,
            base: BASE,
            size: SIZE,
        }
    }
}

impl<F: ErrorType> ErrorType for Window<F> {
    type Error = F::Error;
}

impl<F: ReadNorFlash> ReadNorFlash for Window<F>
where
    F::Error: From<NorFlashErrorKind>,
{
    const READ_SIZE: usize = F::READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        check_read(self, offset, bytes.len())?;
        self.flash.read(self.base + offset, bytes)
    }

    fn capacity(&self) -> usize {
        self.size as usize
    }
}

impl<F: NorFlash> NorFlash for Window<F>
where
    F::Error: From<NorFlashErrorKind>,
{
    const WRITE_SIZE: usize = F::WRITE_SIZE;
    const ERASE_SIZE: usize = F::ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        check_erase(self, from, to)?;
        self.flash.erase(self.base + from, self.base + to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        check_write(self, offset, bytes.len())?;
        self.flash.write(self.base + offset, bytes)
    }
}

#[cfg(test)]
mod tests;

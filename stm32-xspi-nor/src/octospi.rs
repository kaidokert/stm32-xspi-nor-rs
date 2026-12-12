//! STM32H735 OCTOSPI1 in single-line indirect mode via the `stm32h7` PAC.
//!
//! Assumes exclusive access to the `OCTOSPI1` peripheral while [`Octospi1`] is used.

use core::ptr::{addr_of, read_volatile, write_volatile};

use stm32h7::stm32h735::{OCTOSPI1, RCC, octospi1::RegisterBlock, octospi1::sr};

use crate::phases::Phases;
use crate::{Command, Controller, NorError, NorPart};

/// `DCR1.CSHT`: two cycles of chip-select high between commands.
const CSHT: u8 = 1;

/// Maximum status-register polls per wait loop.
const POLL_MAX: u32 = 1_000_000;

/// `CR.FMODE` values.
#[derive(Copy, Clone)]
#[repr(u8)]
enum Fmode {
    IndirectWrite = 0b00,
    IndirectRead = 0b01,
}

/// `DCR1.DEVSIZE`: flash size is `2^(DEVSIZE + 1)` bytes.
const fn devsize<D: NorPart>() -> u8 {
    assert!(D::CAPACITY.is_power_of_two() && D::CAPACITY >= 2);
    assert!(D::CAPACITY as u64 <= 1 << 32);
    (D::CAPACITY.trailing_zeros() - 1) as u8
}

/// Enables the OCTOSPI1 and OCTOSPI I/O manager clocks in RCC, then calls
/// [`Octospi1::configure`] for part `D`.
///
/// The clock tree and OCTOSPI GPIO alternate functions must already be configured.
/// The OCTOSPI I/O manager reset state routes port 1 to OCTOSPI1, so only its clock is
/// enabled here.
///
/// # Safety
///
/// The caller must have exclusive access to RCC AHB3ENR during this call and
/// uphold [`Octospi1::configure`] requirements throughout use of the handle.
pub unsafe fn start<D: NorPart>(prescaler: u8) -> Result<Octospi1, NorError> {
    // SAFETY: caller guarantees exclusive access to RCC.
    let rcc = unsafe { &*RCC::ptr() };
    rcc.ahb3enr
        .modify(|_, w| w.octospi1en().set_bit().iomngren().set_bit());
    // Read back so the clock is active before the first peripheral register write.
    let _ = rcc.ahb3enr.read();
    // SAFETY: the caller reserves OCTOSPI1 and its pins.
    unsafe { Octospi1::configure::<D>(prescaler) }
}

/// Register operations for [`configure_with`], abstracted so the sequence runs in host tests.
trait ConfigRegisters {
    fn abort(&mut self);
    fn busy(&mut self) -> bool;
    fn disable(&mut self);
    fn write_dcr1(&mut self, devsize: u8, csht: u8);
    fn write_dcr2(&mut self, prescaler: u8);
    fn clear_dummy_cycles(&mut self);
    /// `DCR3` and `DCR4` back to their reset values: no chip-select boundary, transfer
    /// limit or refresh. This driver doesn't use them, but an earlier owner may have.
    fn reset_boundary_and_refresh(&mut self);
    fn enable(&mut self);
}

struct Registers;

impl ConfigRegisters for Registers {
    fn abort(&mut self) {
        regs().cr.modify(|_, w| w.abort().set_bit());
    }

    fn busy(&mut self) -> bool {
        regs().sr.read().busy().bit_is_set()
    }

    fn disable(&mut self) {
        regs().cr.write(|w| w.en().clear_bit());
    }

    fn write_dcr1(&mut self, devsize: u8, csht: u8) {
        // SAFETY: called only from `configure_with`; `devsize <= 31` (5-bit), `csht == 1`
        // (3-bit), and `mtyp == 0` (3-bit) fit their `DCR1` fields.
        regs().dcr1.write(|w| unsafe {
            w.devsize()
                .bits(devsize)
                .csht()
                .bits(csht)
                .mtyp()
                .bits(0)
                // Bypass delay block; DQS is unused in single-line mode.
                .dlybyp()
                .set_bit()
        });
    }

    fn write_dcr2(&mut self, prescaler: u8) {
        // SAFETY: every 8-bit value is a valid prescaler.
        regs()
            .dcr2
            .write(|w| unsafe { w.prescaler().bits(prescaler) });
    }

    fn clear_dummy_cycles(&mut self) {
        // SAFETY: zero is a valid DCYC value. Keep the board's sampling settings.
        regs().tcr.modify(|_, w| unsafe { w.dcyc().bits(0) });
    }

    fn reset_boundary_and_refresh(&mut self) {
        regs().dcr3.reset();
        regs().dcr4.reset();
    }

    fn enable(&mut self) {
        regs().cr.write(|w| w.en().set_bit());
    }
}

/// Leaves the configuration registers untouched on timeout because they may only be
/// modified while idle.
fn configure_with<D: NorPart>(
    regs: &mut impl ConfigRegisters,
    prescaler: u8,
) -> Result<(), NorError> {
    let devsize = const { devsize::<D>() };
    regs.abort();
    if !(0..POLL_MAX).any(|_| !regs.busy()) {
        return Err(NorError::Timeout);
    }
    regs.disable();
    regs.write_dcr1(devsize, CSHT);
    regs.write_dcr2(prescaler);
    // A previous memory-mapped read may have used dummy clocks.
    regs.clear_dummy_cycles();
    regs.reset_boundary_and_refresh();
    regs.enable();
    Ok(())
}

fn regs() -> &'static RegisterBlock {
    // SAFETY: fixed OCTOSPI1 MMIO block; relies on exclusive OCTOSPI1 ownership per module docs.
    unsafe { &*OCTOSPI1::ptr() }
}

fn data_register() -> *mut u8 {
    // A byte access moves one byte through the FIFO; the PAC's word access moves four.
    addr_of!(regs().dr) as *mut u8
}

/// STM32H735 OCTOSPI1 controller.
pub struct Octospi1 {
    _private: (),
}

impl Octospi1 {
    /// Configures OCTOSPI1 for part `D` in single-line indirect mode with bus clock
    /// `kernel_clock / (prescaler + 1)`.
    ///
    /// Aborts any active or memory-mapped transfer, then writes `DCR1` and `DCR2`, clears
    /// `TCR.DCYC` and resets `DCR3` and `DCR4`, so settings an earlier owner left behind
    /// don't carry over. `TCR`'s sampling settings are kept. Clocks and pins must already
    /// be configured. Returns [`NorError::Timeout`] if the controller remains busy after
    /// aborting, leaving every register unchanged.
    ///
    /// # Safety
    ///
    /// The register block must be valid, aligned, clocked and exclusively owned
    /// for the lifetime of the returned handle, including interrupt and DMA access.
    /// No code or data may rely on memory mapping while this controller is in use.
    pub unsafe fn configure<D: NorPart>(prescaler: u8) -> Result<Self, NorError> {
        configure_with::<D>(&mut Registers, prescaler)?;
        Ok(Self { _private: () })
    }

    fn wait_not_busy() -> Result<(), NorError> {
        for _ in 0..POLL_MAX {
            if regs().sr.read().busy().bit_is_clear() {
                return Ok(());
            }
        }
        Self::abort();
        Err(NorError::Timeout)
    }

    /// Aborts a stalled command so subsequent commands do not keep timing out on `BUSY`.
    fn abort() {
        regs().cr.modify(|_, w| w.abort().set_bit());
        for _ in 0..POLL_MAX {
            if regs().sr.read().busy().bit_is_clear() {
                break;
            }
        }
    }

    fn wait_flag(done: fn(&sr::R) -> bool) -> Result<(), NorError> {
        for _ in 0..POLL_MAX {
            let status = regs().sr.read();
            if status.tef().bit_is_set() {
                return Err(NorError::Bus);
            }
            if done(&status) {
                return Ok(());
            }
        }
        Self::abort();
        Err(NorError::Timeout)
    }

    /// Starts one indirect command (`IR` triggers when there is no address phase; `AR`
    /// triggers with an address; the first `DR` byte triggers indirect writes with data).
    fn start(command: Command, mode: Fmode, data_len: usize) -> Result<(), NorError> {
        let dl = if data_len != 0 {
            Some(u32::try_from(data_len - 1).map_err(|_| NorError::OutOfBounds)?)
        } else {
            None
        };
        Self::wait_not_busy()?;
        let regs = regs();
        let phases = Phases::of(&command, data_len);
        regs.fcr.write(|w| w.ctef().set_bit().ctcf().set_bit());
        // SAFETY: enum discriminants match register field encodings; DLR, IR, and AR accept all values.
        unsafe {
            regs.cr.modify(|_, w| w.fmode().bits(mode as u8));
            if let Some(dl) = dl {
                regs.dlr.write(|w| w.dl().bits(dl));
            }
            regs.ccr.write(|w| {
                w.imode()
                    .bits(phases.instruction as u8)
                    .admode()
                    .bits(phases.address as u8)
                    .adsize()
                    .bits(phases.address_size as u8)
                    .dmode()
                    .bits(phases.data as u8)
            });
            regs.ir
                .write(|w| w.instruction().bits(u32::from(command.instruction.code())));
            if let Some((address, _)) = command.address {
                regs.ar.write(|w| w.address().bits(address));
            }
        }
        Ok(())
    }
}

impl Controller for Octospi1 {
    fn read(&mut self, command: Command, buf: &mut [u8]) -> Result<(), NorError> {
        Self::start(command, Fmode::IndirectRead, buf.len())?;
        for slot in buf.iter_mut() {
            Self::wait_flag(|sr| sr.ftf().bit_is_set())?;
            // SAFETY: `data_register()` is the 1-byte MMIO view of `DR` under exclusive OCTOSPI1 ownership.
            *slot = unsafe { read_volatile(data_register()) };
        }
        Self::wait_flag(|sr| sr.tcf().bit_is_set())
    }

    fn write(&mut self, command: Command, data: &[u8]) -> Result<(), NorError> {
        Self::start(command, Fmode::IndirectWrite, data.len())?;
        for &byte in data {
            Self::wait_flag(|sr| sr.ftf().bit_is_set())?;
            // SAFETY: `data_register()` is the 1-byte MMIO view of `DR` under exclusive OCTOSPI1 ownership.
            unsafe { write_volatile(data_register(), byte) };
        }
        Self::wait_flag(|sr| sr.tcf().bit_is_set())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;
    use crate::{Addressing, NoFlags};

    /// MX25LM51245G (64 MiB).
    struct Mx25lm51245g;

    impl NorPart for Mx25lm51245g {
        const CAPACITY: usize = 64 * 1024 * 1024;
        const SECTOR: usize = 4096;
        const PAGE: usize = 256;
        const JEDEC: [u8; 3] = [0xc2, 0x85, 0x3a];
        const ADDRESSING: Addressing = Addressing::FourByte;
        type Fail = NoFlags;
    }

    #[derive(Debug, PartialEq)]
    enum Step {
        Abort,
        Disable,
        Dcr1 { devsize: u8, csht: u8 },
        Dcr2 { prescaler: u8 },
        ClearDummyCycles,
        ResetBoundaryAndRefresh,
        Enable,
    }

    struct Fake {
        steps: Vec<Step>,
        busy_reads: u32,
        tcr: u32,
    }

    impl ConfigRegisters for Fake {
        fn abort(&mut self) {
            self.steps.push(Step::Abort);
        }

        fn busy(&mut self) -> bool {
            assert_eq!(self.steps, [Step::Abort], "status read before abort");
            let busy = self.busy_reads > 0;
            self.busy_reads = self.busy_reads.saturating_sub(1);
            busy
        }

        fn disable(&mut self) {
            self.steps.push(Step::Disable);
        }

        fn write_dcr1(&mut self, devsize: u8, csht: u8) {
            self.steps.push(Step::Dcr1 { devsize, csht });
        }

        fn write_dcr2(&mut self, prescaler: u8) {
            self.steps.push(Step::Dcr2 { prescaler });
        }

        fn clear_dummy_cycles(&mut self) {
            self.steps.push(Step::ClearDummyCycles);
            self.tcr &= !0x1f;
        }

        fn reset_boundary_and_refresh(&mut self) {
            self.steps.push(Step::ResetBoundaryAndRefresh);
        }

        fn enable(&mut self) {
            self.steps.push(Step::Enable);
        }
    }

    fn run(busy_reads: u32, prescaler: u8) -> (Result<(), NorError>, Vec<Step>) {
        let mut fake = Fake {
            steps: Vec::new(),
            busy_reads,
            tcr: (1 << 30) | (1 << 28) | 8,
        };
        let result = configure_with::<Mx25lm51245g>(&mut fake, prescaler);
        let expected_dummy = if result.is_ok() { 0 } else { 8 };
        assert_eq!(fake.tcr, (1 << 30) | (1 << 28) | expected_dummy);
        (result, fake.steps)
    }

    #[test]
    fn configure_aborts_then_sets_size_prescaler_and_resets_owner_state_while_disabled() {
        let (result, steps) = run(3, 7);
        assert_eq!(result, Ok(()));
        assert_eq!(
            steps,
            [
                Step::Abort,
                Step::Disable,
                // 64 MiB = 2^(25 + 1) bytes.
                Step::Dcr1 {
                    devsize: 25,
                    csht: CSHT
                },
                Step::Dcr2 { prescaler: 7 },
                Step::ClearDummyCycles,
                Step::ResetBoundaryAndRefresh,
                Step::Enable,
            ]
        );
    }

    #[test]
    fn a_controller_still_busy_after_the_abort_is_left_as_it_was() {
        let (result, steps) = run(u32::MAX, 7);
        assert_eq!(result, Err(NorError::Timeout));
        assert_eq!(steps, [Step::Abort]);
    }
}

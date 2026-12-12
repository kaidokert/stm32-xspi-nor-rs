extern crate std;

use std::cell::RefCell;
use std::vec::Vec;

use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};

use super::*;

/// Simulated NOR flash: erases to `0xff`, page programs AND bits and wrap within a page,
/// and stays busy for `busy_polls` status reads per mutation.
struct Sim {
    memory: Vec<u8>,
    write_enabled: bool,
    ignore_wren: bool,
    busy_polls: u32,
    busy_left: u32,
    protected: Option<(u32, u32)>,
    security: u8,
    flag_status: u8,
    jedec: [u8; 3],
    status_fails: bool,
    log: Vec<(Opcode, Option<u32>, usize)>,
    now_ms: u64,
}

std::thread_local! {
    static SIM: RefCell<Sim> = RefCell::new(Sim::new());
}

impl Sim {
    fn new() -> Self {
        Self {
            memory: std::vec![0xff; TestPart::CAPACITY],
            write_enabled: false,
            ignore_wren: false,
            busy_polls: 0,
            busy_left: 0,
            protected: None,
            security: 0,
            flag_status: 0,
            jedec: TestPart::JEDEC,
            status_fails: false,
            log: Vec::new(),
            now_ms: 0,
        }
    }

    fn with<R>(f: impl FnOnce(&mut Sim) -> R) -> R {
        SIM.with(|sim| f(&mut sim.borrow_mut()))
    }

    fn reset() {
        Self::with(|sim| *sim = Sim::new());
    }

    fn blocked(&self, address: u32) -> bool {
        self.protected
            .is_some_and(|(from, to)| (from..to).contains(&address))
    }
}

struct FakeController;

impl Controller for FakeController {
    fn read(&mut self, command: Command, buf: &mut [u8]) -> Result<(), NorError> {
        Sim::with(|sim| {
            sim.log
                .push((command.instruction, command.address.map(|a| a.0), buf.len()));
            match command.instruction {
                Opcode::ReadId => buf.copy_from_slice(&sim.jedec),
                Opcode::ReadStatus if sim.status_fails => return Err(NorError::Bus),
                Opcode::ReadStatus => {
                    buf[0] = if sim.busy_left > 0 {
                        sim.busy_left -= 1;
                        SR_WIP
                    } else if sim.write_enabled {
                        SR_WEL
                    } else {
                        0
                    }
                }
                Opcode::ReadSecurity => buf[0] = sim.security,
                Opcode::ReadFlagStatus => buf[0] = sim.flag_status,
                Opcode::Read | Opcode::Read4 => {
                    let (address, addressing) = command.address.unwrap();
                    let expected = if command.instruction == Opcode::Read {
                        Addressing::ThreeByte
                    } else {
                        Addressing::FourByte
                    };
                    assert_eq!(addressing, expected);
                    let at = address as usize;
                    buf.copy_from_slice(&sim.memory[at..at + buf.len()]);
                }
                other => panic!("unexpected read command {other:?}"),
            }
            Ok(())
        })
    }

    fn write(&mut self, command: Command, data: &[u8]) -> Result<(), NorError> {
        Sim::with(|sim| {
            sim.log.push((
                command.instruction,
                command.address.map(|a| a.0),
                data.len(),
            ));
            match command.instruction {
                Opcode::WriteEnable => sim.write_enabled = !sim.ignore_wren,
                Opcode::ClearFlagStatus => sim.flag_status = 0,
                Opcode::PageProgram
                | Opcode::SectorErase
                | Opcode::PageProgram4
                | Opcode::SectorErase4 => {
                    assert!(sim.write_enabled, "program or erase without WREN");
                    assert_eq!(sim.busy_left, 0, "command while busy");
                    sim.write_enabled = false;
                    sim.busy_left = sim.busy_polls;
                    let address = command.address.unwrap().0;
                    // Each Macronix flag tracks its own operation kind and clears on that
                    // kind's next success.
                    let program = matches!(
                        command.instruction,
                        Opcode::PageProgram | Opcode::PageProgram4
                    );
                    let flag = if program { SCUR_P_FAIL } else { SCUR_E_FAIL };
                    if sim.blocked(address) {
                        sim.security |= flag;
                        // Micron sets the operation error bit and protection bit until CLFSR.
                        sim.flag_status |= if program { 1 << 4 } else { 1 << 5 } | 1 << 1;
                        return Ok(());
                    }
                    sim.security &= !flag;
                    if !program {
                        let at = address as usize & !(TestPart::SECTOR - 1);
                        sim.memory[at..at + TestPart::SECTOR].fill(0xff);
                    } else {
                        let page = address as usize & !(TestPart::PAGE - 1);
                        for (i, byte) in data.iter().enumerate() {
                            let at = page + (address as usize + i) % TestPart::PAGE;
                            sim.memory[at] &= byte;
                        }
                    }
                }
                other => panic!("unexpected write command {other:?}"),
            }
            Ok(())
        })
    }
}

struct TestPace;

struct TickPace;

impl Pace for TickPace {
    const TICK_US: u32 = 200;

    fn now() -> u64 {
        Sim::with(|sim| sim.now_ms)
    }

    fn idle() {
        Sim::with(|sim| sim.now_ms += 1);
    }
}

struct FourBytePart;

impl NorPart for FourBytePart {
    const CAPACITY: usize = TestPart::CAPACITY;
    const SECTOR: usize = TestPart::SECTOR;
    const PAGE: usize = TestPart::PAGE;
    const JEDEC: [u8; 3] = TestPart::JEDEC;
    const ADDRESSING: Addressing = Addressing::FourByte;
    type Fail = NoFlags;
}

impl Pace for TestPace {
    const TICK_US: u32 = 1_000;

    fn now() -> u64 {
        Sim::with(|sim| sim.now_ms)
    }

    fn idle() {
        Sim::with(|sim| sim.now_ms += 1);
    }
}

struct TestPart;

impl NorPart for TestPart {
    const CAPACITY: usize = 64 * 1024;
    const SECTOR: usize = 4096;
    const PAGE: usize = 256;
    const JEDEC: [u8; 3] = [0xc2, 0x28, 0x17];
    const ADDRESSING: Addressing = Addressing::ThreeByte;
    type Fail = MacronixSecurity;
}

type TestNor = Nor<FakeController, TestPace, TestPart>;

#[test]
fn the_declared_part_passes_its_check() {
    Sim::reset();
    assert_eq!(TestNor::new(FakeController).check_part(), Ok(()));
}

#[test]
fn a_write_across_pages_lands_whole() {
    Sim::reset();
    let mut nor = TestNor::new(FakeController);
    let data: Vec<u8> = (0..600u32).map(|i| i as u8).collect();
    nor.write(200, &data).unwrap();
    let mut back = std::vec![0; 600];
    nor.read(200, &mut back).unwrap();
    assert_eq!(back, data);
    let programs: Vec<_> = Sim::with(|sim| {
        sim.log
            .iter()
            .filter(|entry| entry.0 == Opcode::PageProgram)
            .map(|entry| (entry.1.unwrap(), entry.2))
            .collect()
    });
    assert_eq!(programs, [(200, 56), (256, 256), (512, 256), (768, 32)]);
}

#[test]
fn another_part_fails_its_check() {
    Sim::reset();
    Sim::with(|sim| sim.jedec = [0xef, 0x40, 0x18]);
    assert_eq!(
        TestNor::new(FakeController).check_part(),
        Err(PartCheckError::Mismatch {
            fitted: [0xef, 0x40, 0x18]
        })
    );
}

#[test]
fn the_part_check_waits_out_a_busy_part() {
    Sim::reset();
    Sim::with(|sim| sim.busy_left = 3);
    assert_eq!(TestNor::new(FakeController).check_part(), Ok(()));
    let first_rdid = Sim::with(|sim| sim.log.iter().position(|entry| entry.0 == Opcode::ReadId));
    assert_eq!(first_rdid, Some(4));
}

#[test]
fn a_failed_status_read_is_not_ready() {
    Sim::reset();
    Sim::with(|sim| sim.status_fails = true);
    let mut nor = TestNor::new(FakeController);
    assert_eq!(nor.write(0, &[0]), Err(NorError::Bus));
    assert!(Sim::with(|sim| sim
        .log
        .iter()
        .all(|entry| entry.0 != Opcode::PageProgram)));
}

#[test]
fn an_erase_waits_out_the_busy_part() {
    Sim::reset();
    Sim::with(|sim| sim.busy_polls = 5);
    let mut nor = TestNor::new(FakeController);
    nor.write(0, &[0; 16]).unwrap();
    nor.write(TestPart::SECTOR as u32, &[0; 16]).unwrap();
    nor.erase(0, 2 * TestPart::SECTOR as u32).unwrap();
    let erases = Sim::with(|sim| {
        sim.log
            .iter()
            .filter(|entry| entry.0 == Opcode::SectorErase)
            .count()
    });
    assert_eq!(erases, 2);
    assert!(Sim::with(|sim| sim.memory[..2 * TestPart::SECTOR]
        .iter()
        .all(|&byte| byte == 0xff)));
}

#[test]
fn a_wedged_part_times_out() {
    Sim::reset();
    Sim::with(|sim| sim.busy_polls = u32::MAX);
    let mut nor = TestNor::new(FakeController);
    assert_eq!(nor.write(0, &[0]), Err(NorError::Timeout));
}

#[test]
fn the_deadline_is_counted_in_pace_ticks() {
    Sim::reset();
    Sim::with(|sim| sim.busy_polls = u32::MAX);
    let mut nor = Nor::<FakeController, TickPace, TestPart>::new(FakeController);
    assert_eq!(nor.write(0, &[0]), Err(NorError::Timeout));
    // 2 s at 200 µs per tick.
    assert_eq!(Sim::with(|sim| sim.now_ms), 10_000);
}

#[test]
fn a_four_byte_part_uses_the_four_byte_opcodes() {
    Sim::reset();
    let mut nor = Nor::<FakeController, TestPace, FourBytePart>::new(FakeController);
    nor.erase(0, 4096).unwrap();
    nor.write(8, &[1, 2, 3]).unwrap();
    let mut back = [0; 3];
    nor.read(8, &mut back).unwrap();
    assert_eq!(back, [1, 2, 3]);
    let opcodes: Vec<Opcode> = Sim::with(|sim| sim.log.iter().map(|entry| entry.0).collect());
    assert!(
        opcodes.contains(&Opcode::SectorErase4)
            && opcodes.contains(&Opcode::PageProgram4)
            && opcodes.contains(&Opcode::Read4)
    );
    assert!(!opcodes.contains(&Opcode::ReadSecurity));
}

#[test]
fn a_protected_sector_is_rejected() {
    Sim::reset();
    Sim::with(|sim| sim.protected = Some((4096, 8192)));
    let mut nor = TestNor::new(FakeController);
    assert_eq!(nor.write(4096, &[0]), Err(NorError::Rejected));
    assert_eq!(nor.erase(4096, 8192), Err(NorError::Rejected));
    assert_eq!(nor.write(0, &[0]), Ok(()));
}

#[test]
fn a_failed_erase_does_not_fail_a_later_program() {
    Sim::reset();
    Sim::with(|sim| sim.protected = Some((4096, 8192)));
    let mut nor = TestNor::new(FakeController);
    assert_eq!(nor.erase(4096, 8192), Err(NorError::Rejected));
    assert_eq!(nor.write(0, &[0]), Ok(()));
    assert_eq!(nor.erase(0, 4096), Ok(()));
}

#[test]
fn a_window_is_offset_and_bounded() {
    Sim::reset();
    assert!(Window::new(TestNor::new(FakeController), 100, 4096).is_none());
    assert!(Window::new(TestNor::new(FakeController), 61440, 8192).is_none());
    let mut window = Window::new(TestNor::new(FakeController), 8192, 8192).unwrap();
    assert_eq!(window.capacity(), 8192);
    window.write(4, &[0x5a]).unwrap();
    assert_eq!(Sim::with(|sim| sim.memory[8196]), 0x5a);
    assert_eq!(window.write(8192, &[0]), Err(NorError::OutOfBounds));
    assert_eq!(window.erase(0, 12288), Err(NorError::OutOfBounds));
    window.erase(4096, 8192).unwrap();
    assert_eq!(
        Sim::with(|sim| sim.log.last().copied()),
        Some((Opcode::ReadSecurity, None, 1))
    );
    let erased_at = Sim::with(|sim| {
        sim.log
            .iter()
            .rev()
            .find(|entry| entry.0 == Opcode::SectorErase)
            .and_then(|entry| entry.1)
    });
    assert_eq!(erased_at, Some(12288));
    assert!(Window::new(TestNor::new(FakeController), u32::MAX - 4095, 8192).is_none());
    let fixed = Window::<TestNor>::of::<8192, 8192>(TestNor::new(FakeController));
    assert_eq!(fixed.capacity(), 8192);
}

struct MicronPart;

impl NorPart for MicronPart {
    const CAPACITY: usize = TestPart::CAPACITY;
    const SECTOR: usize = TestPart::SECTOR;
    const PAGE: usize = TestPart::PAGE;
    const JEDEC: [u8; 3] = [0x20, 0xba, 0x18];
    const ADDRESSING: Addressing = Addressing::ThreeByte;
    type Fail = MicronFlagStatus;
}

type MicronNor = Nor<FakeController, TestPace, MicronPart>;

fn opcodes() -> Vec<Opcode> {
    Sim::with(|sim| sim.log.iter().map(|entry| entry.0).collect())
}

#[test]
fn a_micron_failure_is_reported_once_and_cleared() {
    Sim::reset();
    Sim::with(|sim| sim.protected = Some((4096, 8192)));
    let mut nor = MicronNor::new(FakeController);
    assert_eq!(nor.write(4096, &[0]), Err(NorError::Rejected));
    assert!(opcodes().contains(&Opcode::ClearFlagStatus));
    assert_eq!(Sim::with(|sim| sim.flag_status), 0);
    assert_eq!(nor.write(0, &[0]), Ok(()));
    assert_eq!(nor.erase(4096, 8192), Err(NorError::Rejected));
    assert_eq!(nor.erase(0, 4096), Ok(()));
}

#[test]
fn a_micron_part_never_reads_the_macronix_register() {
    Sim::reset();
    let mut nor = MicronNor::new(FakeController);
    nor.erase(0, 4096).unwrap();
    nor.write(0, &[1, 2, 3]).unwrap();
    let opcodes = opcodes();
    assert!(opcodes.contains(&Opcode::ReadFlagStatus));
    assert!(!opcodes.contains(&Opcode::ReadSecurity));
    for (i, op) in opcodes.iter().enumerate() {
        if *op == Opcode::WriteEnable {
            assert_eq!(opcodes[i - 1], Opcode::ClearFlagStatus);
        }
    }
}

#[test]
fn a_micron_failure_left_set_does_not_fail_the_next_operation() {
    Sim::reset();
    Sim::with(|sim| sim.flag_status = 1 << 4 | 1 << 1);
    let mut nor = MicronNor::new(FakeController);
    assert_eq!(nor.write(0, &[0]), Ok(()));
    assert_eq!(nor.erase(0, 4096), Ok(()));
}

#[test]
fn parts_from_two_vendors_take_their_own_checks_in_one_build() {
    Sim::reset();
    TestNor::new(FakeController).write(0, &[0]).unwrap();
    MicronNor::new(FakeController).write(1, &[0]).unwrap();
    let opcodes = opcodes();
    let security = opcodes.iter().position(|op| *op == Opcode::ReadSecurity);
    let flag_status = opcodes.iter().position(|op| *op == Opcode::ReadFlagStatus);
    assert!(security.unwrap() < flag_status.unwrap());
}

#[test]
fn ignored_write_enable_stops_program_and_erase() {
    Sim::reset();
    Sim::with(|sim| sim.ignore_wren = true);
    let mut nor = TestNor::new(FakeController);
    assert_eq!(nor.write(0, &[0]), Err(NorError::Rejected));
    assert_eq!(nor.erase(0, 4096), Err(NorError::Rejected));
    assert!(
        !opcodes()
            .iter()
            .any(|op| matches!(op, Opcode::PageProgram | Opcode::SectorErase))
    );
}

#[test]
fn window_erase_leaves_both_neighbors_intact() {
    Sim::reset();
    Sim::with(|sim| sim.memory.fill(0));
    let mut window = Window::new(TestNor::new(FakeController), 4096, 4096).unwrap();
    window.erase(0, 4096).unwrap();
    Sim::with(|sim| {
        assert_eq!(sim.memory[4095], 0);
        assert!(sim.memory[4096..8192].iter().all(|&b| b == 0xff));
        assert_eq!(sim.memory[8192], 0);
    });
}

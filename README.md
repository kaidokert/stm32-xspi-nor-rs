# stm32-xspi-nor-rs

[![Rust](https://github.com/kaidokert/stm32-xspi-nor-rs/actions/workflows/rust.yml/badge.svg)](https://github.com/kaidokert/stm32-xspi-nor-rs/actions/workflows/rust.yml)

A minimal [`embedded-storage`](https://crates.io/crates/embedded-storage) NOR flash driver for STM32 QUADSPI and OCTOSPI peripherals.

## Overview

`stm32-xspi-nor` implements `ReadNorFlash` and `NorFlash` with 3-byte or 4-byte addressing and optional Macronix/Micron program/erase error checks. Peripheral clock and GPIO alternate-function setup remain the caller's responsibility.

This is a simple blocking driver: features such as multi-line I/O, DMA, memory-mapped mode, power-down, and protection are not implemented.

| Module | Feature | Peripheral |
| --- | --- | --- |
| `quadspi` | always | STM32F7 / STM32L4 `QUADSPI` |
| `octospi` | `octospi-h735` | STM32H735 `OCTOSPI1` |

## Controller ownership

Board startup must reserve the controller exclusively, including across interrupts and DMA. The unsafe configuration call returns a handle. Pass it to `Nor::new` once and serialize access to the resulting flash for the entire operation. On H735, `octospi::start` also enables the peripheral clocks and requires access to RCC. Use `Octospi1::configure` if the clocks are already enabled.

Only parts with 4096-byte erase commands (`0x20` or `0x21`) are supported. Programs and erases return `NorError::Rejected` if the write-enable latch stays clear.

## Example

```rust
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use stm32_xspi_nor::quadspi::QuadspiA0001000;
use stm32_xspi_nor::{Addressing, MacronixSecurity, Nor, NorPart, Pace};

struct FlashPart;
impl NorPart for FlashPart {
    const CAPACITY: usize = 8 * 1024 * 1024;
    const SECTOR: usize = 4096;
    const PAGE: usize = 256;
    const JEDEC: [u8; 3] = [0xc2, 0x20, 0x17];
    const ADDRESSING: Addressing = Addressing::ThreeByte;
    type Fail = MacronixSecurity;
}

struct Millis;
impl Pace for Millis {
    const TICK_US: u32 = 1_000;
    fn now() -> u64 {
        todo!()
    }
    fn idle() {}
}

// SAFETY: board startup has enabled clocks and pins, and reserves this valid
// QUADSPI block exclusively for this handle, including across interrupts.
let controller = unsafe { QuadspiA0001000::configure::<FlashPart>(3) }.unwrap();
let mut flash = Nor::<_, Millis, FlashPart>::new(controller);
flash.check_part().unwrap();

let mut buf = [0u8; 16];
flash.read(0, &mut buf).unwrap();
flash.erase(0, 4096).unwrap();
flash.write(0, &[1, 2, 3, 4]).unwrap();
```

## License

Apache-2.0; see [`LICENSE`](LICENSE) for details.

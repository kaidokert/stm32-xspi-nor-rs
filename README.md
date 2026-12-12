# stm32-xspi-nor-rs

[![Rust](https://github.com/kaidokert/stm32-xspi-nor-rs/actions/workflows/rust.yml/badge.svg)](https://github.com/kaidokert/stm32-xspi-nor-rs/actions/workflows/rust.yml)

A `no_std` [`embedded-storage`](https://crates.io/crates/embedded-storage) NOR flash driver for STM32 QUADSPI and OCTOSPI peripherals in single-line indirect mode.

## Overview

`stm32-xspi-nor` implements `ReadNorFlash` and `NorFlash` with 3-byte or 4-byte addressing and optional Macronix/Micron program/erase error checks. Peripheral clock and GPIO alternate-function setup remain the caller's responsibility.

| Module | Feature | Peripheral |
| --- | --- | --- |
| `quadspi` | always | STM32F7 / STM32L4 `QUADSPI` |
| `octospi` | `octospi-h735` | STM32H735 `OCTOSPI1` |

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

// Configure peripheral clocks and GPIO alternate functions first.
QuadspiA0001000::configure::<FlashPart>(3).unwrap();
let mut flash = Nor::<QuadspiA0001000, Millis, FlashPart>::new();
flash.check_part().unwrap();

let mut buf = [0u8; 16];
flash.read(0, &mut buf).unwrap();
flash.erase(0, 4096).unwrap();
flash.write(0, &[1, 2, 3, 4]).unwrap();
```

## License

Apache 2.0; see [`LICENSE`](LICENSE) for details.

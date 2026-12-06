//! The OpenSeplos bootloader's shared definitions: the flash layout, the
//! record formats, CRC-32 and the Seplos update frame. `no_std`, no
//! dependencies, host-testable; used by stage 0, the Rust bootloader, the
//! firmware's update channel and (as the reference for) the Python tools.
//!
//! Design: `bootloader/DESIGN.md`. Every record is a fixed little-endian
//! byte layout with its own CRC-32, encoded and decoded field by field (no
//! transmutes), so host and target read the same bytes.
//!
//! | Where | What |
//! |---|---|
//! | 0x08000000-0x08001A2B | the Seplos bootloader (pages 0-3), untouched |
//! | 0x08001C00-0x08001C2B | the boot window (`tools/seplos_bl`); the install zeroes 2 half-words of it |
//! | 0x08001C2C-0x08001FFF | stage 0 ([`layout::STAGE0`]), written once |
//! | 0x08002000-0x080047FF | slot A (pages 4-8) |
//! | 0x08004800-0x08006FFF | slot B (pages 9-13) |
//! | 0x08007000 / 0x08007800 | the record page of slot A / B (pages 14 / 15) |
//! | 0x08008000-0x0803CFFF | the application |
//! | 0x0803D000 | the marker page: Seplos "BOOT" at +0, [`app::AppRecord`] at +0x20 |
#![no_std]

pub mod app;
pub mod bkp;
pub mod crc;
pub mod frame;
pub mod install;
pub mod layout;
pub mod pack;
pub mod session;
pub mod slot;

/// Board and MCU this image is for: DEV_ID 0x418 (STM32F105/107, the
/// GD32 clone reads the same) and the Seplos 48200 V3 board.
pub const BOARD_ID: u32 = 0x0418_4820;

/// The MCU this image is for: DEV_ID 0x418 (DBGMCU_IDCODE & 0xFFF), 256 KB
/// (F_SIZE, the u16 at 0x1FFFF7E0) and an ARM Cortex-M3 or M4 core (CPUID
/// part 0xC23 / 0xC24: the development pack's clone reads 0x410FC241). A genuine
/// STM32F105 reads DBGMCU_IDCODE as 0 without a debugger (ES0096): IDCODE 0
/// is accepted with a Cortex-M3.
pub fn mcu_ok(idcode: u32, cpuid: u32, flash_kb: u16) -> bool {
    let implementer = cpuid >> 24;
    let part = (cpuid >> 4) & 0xFFF;
    let core = implementer == 0x41 && (part == 0xC23 || part == 0xC24);
    let dev = idcode & 0xFFF == BOARD_ID >> 16 || (idcode == 0 && part == 0xC23);
    core && dev && flash_kb == 256
}

/// Little-endian reads that never panic (0 past the end): stage 0 links
/// no panic path.
pub(crate) fn rd32(b: &[u8], at: usize) -> u32 {
    match b.get(at..at + 4) {
        Some(&[x0, x1, x2, x3]) => u32::from_le_bytes([x0, x1, x2, x3]),
        _ => 0,
    }
}

pub(crate) fn rd16(b: &[u8], at: usize) -> u16 {
    match b.get(at..at + 2) {
        Some(&[x0, x1]) => u16::from_le_bytes([x0, x1]),
        _ => 0,
    }
}

pub(crate) fn wr32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

pub(crate) fn wr16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mcu_rule() {
        assert!(mcu_ok(0x2104_0418, 0x410F_C241, 256)); // the development pack (clone, M4)
        assert!(mcu_ok(0x1000_0418, 0x411F_C231, 256)); // a genuine F105 under a debugger
        assert!(mcu_ok(0, 0x411F_C231, 256)); // a genuine F105, no debugger
        assert!(!mcu_ok(0, 0x410F_C241, 256)); // IDCODE 0 is only excused on an M3
        assert!(!mcu_ok(0x2104_0414, 0x410F_C241, 256)); // F103 high density
        assert!(!mcu_ok(0x2104_0418, 0x410F_C241, 128));
        assert!(!mcu_ok(0x2104_0418, 0x410F_C601, 256)); // M0+
    }
}

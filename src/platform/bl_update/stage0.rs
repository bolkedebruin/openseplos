//! The one-time stage-0 install (feature `stage0-install`: the installer
//! image, flashed once through the Seplos bootloader and replaced by the
//! normal image right after; never in a normal build): the firmware side of
//! `bootimage::install`, which holds the plan, the checks, the guard and
//! their tests (`bootloader/DESIGN.md`, "The zero-erase install").
//!
//! Two Seplos bootloaders are taken, each by its CRC-32 fingerprints
//! ([`Variant`]): the boot-window one (`tools/seplos_bl`, the developer's
//! pack) and the stock one as from the factory. Anything else is refused
//! before a single write. No page is erased; every program goes into
//! erased flash or writes 0x0000; until the last one (the marker's low
//! half) a start with "BOOT" runs the application as before.
//!
//! Here: the stage 0 this firmware installs ([`STAGE0_LEN`],
//! [`STAGE0_CRC`]: sent over Modbus, checked) and the record for the
//! application in flash.

pub use bootimage::install::{done_steps, plan, run, variant, InstallError, Variant, Write, STAGE0_MAX as MAX};
use bootimage::app::{AppRecord, Source, RECORD_LEN};
use bootimage::layout::{APP_BASE, STAGE0};
use bootimage::slot::SlotState;
use bootimage::BOARD_ID;

pub use super::guard::View;
use super::guard::FlashView;

/// FC10 0xB070: the install's own unlock, "S0IN".
pub const KEY: [u16; 2] = [0x5330, 0x494E];
/// The one stage 0 this firmware installs (`osbl.py build`,
/// `target/osbl/stage0.bin`): its length and CRC32. Any other bytes are
/// refused; a rebuild of stage 0 must reproduce these. Since 2026-12-06
/// the stage 0 that starts the IWDG on a slot's trial start (968 bytes,
/// SHA-256 29b067ddcd138d71...); the development pack holds the one before
/// (installed 2026-12-02: 948 bytes, CRC32 0x3B82385E, SHA-256
/// 5270585b0820a530..., no watchdog), which nothing can replace.
pub const STAGE0_LEN: usize = 968;
pub const STAGE0_CRC: u32 = 0x36EA_EE16;

/// The record for the application in flash: `len` bytes from 0x08008000.
pub fn app_record(app: &[u8], crc32: impl Fn(&[u8]) -> u32) -> AppRecord {
    AppRecord { source: Source::Installer, len: app.len() as u32, crc: crc32(app), board: BOARD_ID, flags: 0 }
}

/// `stage0` is the one this firmware installs (tests take any).
pub fn expected(stage0: &[u8], crc32: impl Fn(&[u8]) -> u32) -> bool {
    cfg!(test) || (stage0.len() == STAGE0_LEN && crc32(stage0) == STAGE0_CRC)
}

/// The state before the install: the stage 0 sent, then
/// `bootimage::install::check`. Ok: the bootloader's variant.
pub fn check(
    f: &impl FlashView,
    stage0: &[u8],
    record: &[u8; RECORD_LEN],
    slots: &[SlotState; 2],
    crc32: impl Fn(&[u8]) -> u32,
) -> Result<Variant, InstallError> {
    if stage0.is_empty() || stage0.len() > MAX || stage0.len() % 2 != 0 {
        return Err(InstallError::Size);
    }
    if !expected(stage0, crc32) {
        return Err(InstallError::Stage0);
    }
    bootimage::install::check(&View(f), stage0, record, slots)
}

/// The stage 0 in flash when it is this firmware's (for the status before
/// one is sent), else empty.
pub fn stage0_in_flash(f: &impl FlashView, crc32: impl Fn(&[u8]) -> u32) -> &[u8] {
    let b = f.bytes(STAGE0, STAGE0_LEN);
    if crc32(b) == STAGE0_CRC {
        b
    } else {
        &[]
    }
}

/// The application's image in flash (`APP_BASE` .. `end`).
pub fn app_len(end: u32) -> usize {
    (end - APP_BASE) as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::bl_update::channel::crc32;

    /// The real stage 0 (when built) has the fingerprint compiled in.
    #[test]
    fn the_stage0_fingerprint() {
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/target/osbl/stage0.bin");
        let Ok(b) = std::fs::read(p) else { return };
        assert_eq!((b.len(), crc32(&b)), (STAGE0_LEN, STAGE0_CRC), "stage 0 rebuilt with other bytes");
    }

    /// The host's flash view (erased pages 0-15): no known bootloader.
    #[test]
    fn erased_flash_is_refused() {
        let rec = app_record(&[0u8; 512], crc32).encode();
        let slots = crate::platform::bl_update::channel::slot_states(&crate::platform::bl_update::Mapped);
        let s0 = [0u8; 968];
        assert_eq!(check(&crate::platform::bl_update::Mapped, &s0, &rec, &slots, crc32), Err(InstallError::Bootloader));
        assert_eq!(check(&crate::platform::bl_update::Mapped, &[], &rec, &slots, crc32), Err(InstallError::Size));
        assert_eq!(variant(&View(&crate::platform::bl_update::Mapped)), None);
    }
}

//! Backup registers (BKP_DRx, 16 bits each, keep their value over a system
//! reset; cleared at power-on unless VBAT is powered) between the
//! bootloader and the application. The C firmware never touches BKP (the
//! board dump of 2026-11-25: all 42 zero).
//!
//! | Register | Written by | What |
//! |---|---|---|
//! | DR34-DR38 | bootloader | the application last started: [`app_cache`] (its record, so an idle download mode the application asked for by mistake can start it again) |
//! | DR39 | bootloader (fault handler, hang) | `0xFA0n`: bootloader faults in a row; stage 0 skips its slot at 3 |
//! | DR40 | bootloader | `0xB0__`: hand-over: bit 0-1 the slot (0 A, 1 B), bit 2 the boot window was open, bit 3 started after a download, bit 4 the slot is on trial (the application confirms it, [`HANDOFF_TRIAL`]); `0xB1__` ([`running`]) while the bootloader itself runs (since 1.1.0) |
//! | DR42 | bootloader, application | `0xBC0n`: failed starts in a row; the application writes [`BOOT_COUNT_GOOD`] after 60 s |
//!
//! RCC_CSR is only read, never cleared (no RMVF), as the Seplos bootloader
//! leaves it: OpenSeplos reads the power-on flag itself and clears the
//! flags (`platform::boot`). The C firmware never clears them, so under C
//! a power-on flag stays set over every later reset and every C restart
//! opens the (addressed) boot window.

pub const BKP_BASE: u32 = 0x4000_6C00;

/// The address of BKP_DRn (1..=42, connectivity line).
pub const fn dr(n: u32) -> u32 {
    if n <= 10 {
        BKP_BASE + 4 * n
    } else {
        BKP_BASE + 0x40 + 4 * (n - 11)
    }
}

pub const DR_BL_FAULTS: u32 = 39;
pub const DR_HANDOFF: u32 = 40;
pub const DR_BOOT_COUNT: u32 = 42;

pub const HANDOFF_TAG: u16 = 0xB000;
pub const HANDOFF_TAG_MASK: u16 = 0xFF00;
pub const HANDOFF_SLOT_MASK: u16 = 0x0003;
pub const HANDOFF_WINDOW: u16 = 1 << 2;
pub const HANDOFF_AFTER_DOWNLOAD: u16 = 1 << 3;
/// The slot that started the application is on its trial (stage 0 marked
/// it tried, nothing has confirmed it yet): the application confirms it
/// once it has run healthy (`platform::bl_update::confirm`), else stage 0
/// skips the slot at the next start. Set by bootloaders from 1.1.0.
pub const HANDOFF_TRIAL: u16 = 1 << 4;

/// DR40 while the bootloader runs (since 1.1.0): set at its start, replaced
/// by the hand-over when it starts the application, cleared before any
/// deliberate reset and by its fault handler. Found again at the next start
/// together with an IWDG reset: the bootloader hung ([`bl_hung`]).
pub const RUNNING_TAG: u16 = 0xB100;

pub const fn running(slot: u8) -> u16 {
    RUNNING_TAG | (slot as u16 & HANDOFF_SLOT_MASK)
}

/// At the bootloader's start: the last reset was the IWDG's, and DR40 still
/// says the bootloader in `slot` was running (it never reached the
/// application, a deliberate reset or its fault handler): it hung, a fault
/// like any other for [`DR_BL_FAULTS`]. RCC_CSR is never cleared under the
/// C firmware, so an old IWDG flag can stay set; DR40 is what ties it to
/// this run.
pub const fn bl_hung(csr: u32, dr40: u16, slot: u8) -> bool {
    csr & csr::IWDGRSTF != 0 && dr40 == running(slot)
}

/// Whether the bootloader starts the independent watchdog at this start
/// (since 1.1.0). Once started it cannot be stopped until a reset, and the
/// C firmware never feeds it: so only when the slot is on its trial (a hang
/// must fall back to the other slot), or when the application in flash
/// feeds it (it confirms its starts: OpenSeplos, which reprograms it to
/// ~4 s at once), or when there is no application record (download mode).
/// `app_flags`: the [`crate::app::AppRecord`]'s flags if one parses.
/// Before an application without the flag (C) starts with the watchdog
/// running, the bootloader resets instead (the next start runs without
/// it), except on the slot's trial: then it starts, OpenSeplos with an
/// installer's record (no flag) feeds the watchdog and confirms the slot,
/// and C is reset once by it and the slot falls back.
pub const fn watchdog_at_start(trial: bool, app_flags: Option<u32>) -> bool {
    trial
        || match app_flags {
            Some(f) => f & crate::app::FLAG_CONFIRMS_BOOT != 0,
            None => true,
        }
}

/// DR39: faults of the bootloader since its last good start (`0xFA0n`).
/// Its fault handler counts up and resets (from 1.1.0 also a hang that its
/// watchdog ended, [`bl_hung`]); stage 0 skips the slot after
/// [`MAX_BL_FAULTS`]. The bootloader clears it when it starts the
/// application (1.0.0 also when it entered download mode or accepted an
/// RFL: a download path that faults every time then never reached three).
pub const BL_FAULTS_TAG: u16 = 0xFA00;
pub const MAX_BL_FAULTS: u16 = 3;

pub const fn bl_faults(v: u16) -> u16 {
    if v & 0xFF00 == BL_FAULTS_TAG {
        v & 0x00FF
    } else {
        0
    }
}

pub const BOOT_COUNT_TAG: u16 = 0xBC00;
/// What the application writes once it has run 60 s, and before a
/// deliberate reset (Modbus 0x1518, also from its safe mode).
pub const BOOT_COUNT_GOOD: u16 = BOOT_COUNT_TAG;
/// Unconfirmed starts in a row (of an application that confirms) before
/// the bootloader holds download mode. OpenSeplos's own safe mode comes
/// first (`platform::boot`: its 4th start after 3 failed ones) and gets
/// three starts of its own: starts 1-3 the application, 4-6 its safe mode
/// (which never confirms by itself), the 7th the bootloader's hold. A
/// power-on clears both counts; so does a deliberate reset (0x1518).
pub const MAX_FAILED_STARTS: u16 = 6;

/// DR34-DR38: the record of the application last started (tag, length,
/// CRC). Kept over a system reset, so after an application's 0x1519 (which
/// erases the record with the marker page) the bootloader can still check
/// it and start it again when no download follows.
pub const DR_APP_CACHE: u32 = 34;
pub const APP_CACHE_TAG: u16 = 0xA000;

pub fn app_cache(r: &crate::app::AppRecord) -> [u16; 5] {
    [
        APP_CACHE_TAG | ((r.source as u16) << 8) | (r.flags as u16 & 0xFF),
        r.len as u16,
        (r.len >> 16) as u16,
        r.crc as u16,
        (r.crc >> 16) as u16,
    ]
}

pub fn app_from_cache(v: [u16; 5]) -> Option<crate::app::AppRecord> {
    use crate::app::{AppRecord, Source};
    if v[0] & 0xF000 != APP_CACHE_TAG {
        return None;
    }
    let source = match (v[0] >> 8) & 0xF {
        1 => Source::Trailer,
        2 => Source::Written,
        3 => Source::Installer,
        _ => return None,
    };
    let len = v[1] as u32 | (v[2] as u32) << 16;
    if len < 0x100 || len > crate::layout::APP_MAX {
        return None;
    }
    Some(AppRecord { source, len, crc: v[3] as u32 | (v[4] as u32) << 16, board: crate::BOARD_ID, flags: (v[0] & 0xFF) as u32 })
}

/// The count in a DR42 value (anything without the tag counts as 0).
pub const fn boot_count(v: u16) -> u16 {
    if v & 0xFF00 == BOOT_COUNT_TAG {
        v & 0x00FF
    } else {
        0
    }
}

pub const fn handoff(slot: u8, window: bool, after_download: bool, trial: bool) -> u16 {
    HANDOFF_TAG
        | (slot as u16 & HANDOFF_SLOT_MASK)
        | if window { HANDOFF_WINDOW } else { 0 }
        | if after_download { HANDOFF_AFTER_DOWNLOAD } else { 0 }
        | if trial { HANDOFF_TRIAL } else { 0 }
}

/// RCC_CSR reset flags (bits 26-31).
pub mod csr {
    pub const PINRSTF: u32 = 1 << 26;
    pub const PORRSTF: u32 = 1 << 27;
    pub const SFTRSTF: u32 = 1 << 28;
    pub const IWDGRSTF: u32 = 1 << 29;
    pub const WWDGRSTF: u32 = 1 << 30;
    pub const LPWRRSTF: u32 = 1 << 31;
    /// Every internal reset also pulls NRST and sets PINRSTF.
    pub const INTERNAL: u32 = SFTRSTF | IWDGRSTF | WWDGRSTF | LPWRRSTF;
}

/// Open the boot window for this start: a power-on, or the reset pin with
/// no internal cause. Crash, watchdog and software (0x1518) restarts skip
/// it.
pub const fn window_start(csr: u32) -> bool {
    csr & csr::PORRSTF != 0 || (csr & csr::PINRSTF != 0 && csr & csr::INTERNAL == 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registers_and_values() {
        assert_eq!(dr(1), 0x4000_6C04);
        assert_eq!(dr(10), 0x4000_6C28);
        assert_eq!(dr(11), 0x4000_6C40);
        assert_eq!(dr(42), 0x4000_6CBC);
        assert_eq!(boot_count(0xBC02), 2);
        assert_eq!(boot_count(0), 0);
        assert_eq!(boot_count(0x1203), 0);
        assert_eq!(handoff(1, true, false, false), 0xB005);
        assert_eq!(handoff(0, false, true, true), 0xB018);
        // The running tag is not a hand-over (the application ignores it).
        assert_ne!(running(1) & HANDOFF_TAG_MASK, HANDOFF_TAG);
        let r = crate::app::AppRecord { source: crate::app::Source::Trailer, len: 174_048, crc: 0x6C53_8650, board: crate::BOARD_ID, flags: 1 };
        assert_eq!(app_from_cache(app_cache(&r)), Some(r));
        assert_eq!(app_from_cache([0; 5]), None);
        assert_eq!(app_from_cache([0xA100, 0x10, 0, 0, 0]), None); // too short
    }

    #[test]
    fn a_hung_bootloader_is_its_own_watchdog_reset() {
        use csr::*;
        assert!(bl_hung(IWDGRSTF | PINRSTF, running(1), 1));
        assert!(!bl_hung(IWDGRSTF | PINRSTF, running(0), 1), "the other slot's run");
        assert!(!bl_hung(IWDGRSTF | PINRSTF, handoff(1, false, false, false), 1), "the application hung");
        assert!(!bl_hung(SFTRSTF | PINRSTF, running(1), 1), "not the watchdog");
        assert!(!bl_hung(IWDGRSTF, 0, 1), "a fault handler or a deliberate reset cleared DR40");
    }

    #[test]
    fn the_watchdog_only_for_what_feeds_it() {
        use crate::app::FLAG_CONFIRMS_BOOT;
        assert!(watchdog_at_start(true, Some(0)), "a trial, even before C");
        assert!(watchdog_at_start(false, Some(FLAG_CONFIRMS_BOOT)), "OpenSeplos feeds it");
        assert!(watchdog_at_start(false, None), "download mode");
        assert!(!watchdog_at_start(false, Some(0)), "C never feeds it");
    }

    #[test]
    fn window_only_after_power_on_or_pin() {
        use csr::*;
        assert!(window_start(PORRSTF | PINRSTF));
        assert!(window_start(PINRSTF));
        assert!(!window_start(PINRSTF | SFTRSTF)); // 0x1518, a crash handler's reset
        assert!(!window_start(PINRSTF | IWDGRSTF));
        assert!(window_start(PORRSTF | PINRSTF | SFTRSTF)); // flags not cleared since power-on
        assert!(!window_start(0));
    }
}

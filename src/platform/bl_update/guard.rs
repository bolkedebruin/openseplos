//! The address guards: the only flash one bootloader update may erase or
//! program is the target slot's five pages and the target's record page.
//! Never pages 0-3 (the Seplos bootloader, the boot window, stage 0),
//! never the other slot (the one stage 0 boots) or its record page, never
//! the application, the marker page or the config pages from 0x08008000 on.
//!
//! Two layers, independent of each other: [`Guarded`], through which the
//! write sequence (`channel`) does every erase and program, refuses an
//! address outside the target's window and records it (error `Guard`); and
//! the hardware routines (`hal`) check again against the slot armed for
//! the running job (`hal::ARMED`, none outside a job) right before they
//! touch the flash controller.

use bootimage::layout::{Slot, APP_BASE, PAGE_SIZE, SLOT_SIZE, STAGE0_END};

/// Pages 0-3 end here: never written by the update.
pub const PROTECTED_END: u32 = STAGE0_END;
/// The application (and the marker and config pages after it) from here on.
pub const APP_START: u32 = APP_BASE;

// The slots and record pages lie in pages 4-15, apart from each other.
const _: () = {
    let (a, b) = (Slot::A, Slot::B);
    assert!(a.base() >= PROTECTED_END && a.base() + SLOT_SIZE <= APP_START);
    assert!(b.base() >= PROTECTED_END && b.base() + SLOT_SIZE <= APP_START);
    assert!(a.record() >= PROTECTED_END && a.record() + PAGE_SIZE <= APP_START);
    assert!(b.record() >= PROTECTED_END && b.record() + PAGE_SIZE <= APP_START);
    assert!(a.base() + SLOT_SIZE <= b.base() || b.base() + SLOT_SIZE <= a.base());
    assert!(a.record() != b.record());
    assert!(a.base() % PAGE_SIZE == 0 && b.base() % PAGE_SIZE == 0);
    assert!(a.record() % PAGE_SIZE == 0 && b.record() % PAGE_SIZE == 0);
};

/// `len` bytes at `addr` lie inside the window of an update of `target`:
/// its slot pages or its record page; never the other slot, its record
/// page, pages 0-3 or the application.
pub fn allowed(target: Slot, addr: u32, len: u32) -> bool {
    let Some(end) = addr.checked_add(len) else { return false };
    if len == 0 || addr < PROTECTED_END || end > APP_START {
        return false;
    }
    let within = |lo: u32, n: u32| addr >= lo && end <= lo + n;
    let overlaps = |lo: u32, n: u32| addr < lo + n && end > lo;
    let other = target.other();
    (within(target.base(), SLOT_SIZE) || within(target.record(), PAGE_SIZE))
        && !overlaps(other.base(), SLOT_SIZE)
        && !overlaps(other.record(), PAGE_SIZE)
}

/// A page erase at `page` (page-aligned) for an update of `target`.
pub fn erase_allowed(target: Slot, page: u32) -> bool {
    page % PAGE_SIZE == 0 && allowed(target, page, PAGE_SIZE)
}

/// A half-word program at `addr` (aligned) for an update of `target`.
pub fn program_allowed(target: Slot, addr: u32) -> bool {
    addr % 2 == 0 && allowed(target, addr, 2)
}

/// The flash as the update reads it.
pub trait FlashView {
    /// `len` bytes at `addr` (memory-mapped on the chip).
    fn bytes(&self, addr: u32, len: usize) -> &[u8];
}

/// The flash through the firmware's [`FlashView`], as `bootimage` reads it
/// (read only: its erase and program refuse).
pub struct View<'a, F: FlashView>(pub &'a F);

impl<F: FlashView> bootimage::session::Flash for View<'_, F> {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        self.0.bytes(addr, len)
    }
    fn erase(&mut self, _: u32) -> bool {
        false
    }
    fn program(&mut self, _: u32, _: &[u8]) -> bool {
        false
    }
}

/// The flash operations the update needs.
pub trait SlotFlash: FlashView {
    /// Erase the 2 KB page at `page`. False on an error.
    fn erase(&mut self, page: u32) -> bool;
    /// Program the half-word at `addr`. False on an error.
    fn program(&mut self, addr: u32, half: u16) -> bool;
}

/// The write sequence's flash: every erase and program through the guard;
/// a refused address is kept in `refused` and the operation fails.
pub struct Guarded<'a, F: SlotFlash> {
    flash: &'a mut F,
    target: Slot,
    pub refused: Option<u32>,
}

impl<'a, F: SlotFlash> Guarded<'a, F> {
    pub fn new(flash: &'a mut F, target: Slot) -> Self {
        Self { flash, target, refused: None }
    }

    pub fn erase(&mut self, page: u32) -> bool {
        if !erase_allowed(self.target, page) {
            self.refused.get_or_insert(page);
            return false;
        }
        self.flash.erase(page)
    }

    pub fn program(&mut self, addr: u32, half: u16) -> bool {
        if !program_allowed(self.target, addr) {
            self.refused.get_or_insert(addr);
            return false;
        }
        self.flash.program(addr, half)
    }
}

impl<F: SlotFlash> FlashView for Guarded<'_, F> {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        self.flash.bytes(addr, len)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_window_of_each_target() {
        for t in Slot::ALL {
            let o = t.other();
            // Its own pages and its record page, first and last byte.
            assert!(erase_allowed(t, t.base()));
            assert!(erase_allowed(t, t.base() + SLOT_SIZE - PAGE_SIZE));
            assert!(erase_allowed(t, t.record()));
            assert!(program_allowed(t, t.base()));
            assert!(program_allowed(t, t.base() + SLOT_SIZE - 2));
            assert!(program_allowed(t, t.record() + PAGE_SIZE - 2));
            // Never the other slot or its record page.
            for a in (o.base()..o.base() + SLOT_SIZE).step_by(2) {
                assert!(!program_allowed(t, a), "{t:?}: other slot {a:#x}");
            }
            for a in (o.record()..o.record() + PAGE_SIZE).step_by(2) {
                assert!(!program_allowed(t, a), "{t:?}: other record {a:#x}");
            }
            assert!(!erase_allowed(t, o.base()) && !erase_allowed(t, o.record()));
            // Ranges that straddle the window's edges.
            assert!(!allowed(t, t.base() - 2, 4));
            assert!(!allowed(t, t.base() + SLOT_SIZE - 2, 4));
            assert!(!allowed(t, t.record() + PAGE_SIZE - 2, 4));
            // Misaligned.
            assert!(!erase_allowed(t, t.base() + 2));
            assert!(!program_allowed(t, t.base() + 1));
        }
    }

    #[test]
    fn never_the_bootloader_the_app_or_the_config() {
        use bootimage::layout::{CONFIG, MARKER, STAGE0, WINDOW_BCC, WINDOW_POP};
        for t in Slot::ALL {
            for page in (0x0800_0000..PROTECTED_END).step_by(PAGE_SIZE as usize) {
                assert!(!erase_allowed(t, page), "{page:#x}");
            }
            for a in (0x0800_0000..PROTECTED_END).step_by(2) {
                assert!(!program_allowed(t, a));
            }
            for page in (APP_START..0x0804_0000).step_by(PAGE_SIZE as usize) {
                assert!(!erase_allowed(t, page), "{page:#x}");
                assert!(!program_allowed(t, page));
            }
            for a in [APP_BASE, MARKER, MARKER + 0x20, CONFIG, 0x0803_F800, STAGE0, WINDOW_BCC, WINDOW_POP] {
                assert!(!program_allowed(t, a) && !erase_allowed(t, a & !(PAGE_SIZE - 1)), "{a:#x}");
            }
            // RAM, peripherals, the system memory, wrap-around.
            for a in [0, 0x1FFF_B000, 0x2000_0000, 0x4002_2000, 0xFFFF_FFFE] {
                assert!(!program_allowed(t, a) && !erase_allowed(t, a & !(PAGE_SIZE - 1)));
            }
            assert!(!allowed(t, 0xFFFF_F000, 0x2000));
            assert!(!allowed(t, t.base(), 0));
        }
    }

    /// Every half-word of the flash: allowed exactly in the target's
    /// window, and the two windows never meet.
    #[test]
    fn whole_flash_sweep() {
        let mut n = [0u32; 2];
        for a in (0x0800_0000u32..0x0804_0000).step_by(2) {
            let (ia, ib) = (program_allowed(Slot::A, a), program_allowed(Slot::B, a));
            assert!(!(ia && ib), "{a:#x} in both windows");
            n[0] += ia as u32;
            n[1] += ib as u32;
            if ia {
                assert!(bootimage::layout::slot_pages(Slot::A).any(|p| p == a & !(PAGE_SIZE - 1)));
            }
            if ib {
                assert!(bootimage::layout::slot_pages(Slot::B).any(|p| p == a & !(PAGE_SIZE - 1)));
            }
        }
        assert_eq!(n, [(SLOT_SIZE + PAGE_SIZE) / 2; 2]);
    }

    struct Nop(u32);
    impl FlashView for Nop {
        fn bytes(&self, _: u32, _: usize) -> &[u8] {
            &[]
        }
    }
    impl SlotFlash for Nop {
        fn erase(&mut self, _: u32) -> bool {
            self.0 += 1;
            true
        }
        fn program(&mut self, _: u32, _: u16) -> bool {
            self.0 += 1;
            true
        }
    }

    #[test]
    fn guarded_refuses_and_records() {
        let mut f = Nop(0);
        let mut g = Guarded::new(&mut f, Slot::B);
        assert!(g.erase(Slot::B.base()));
        assert!(!g.erase(Slot::A.base()));
        assert!(!g.program(APP_BASE, 0));
        assert_eq!(g.refused, Some(Slot::A.base()), "the first refused address");
        assert_eq!(f.0, 1, "refused operations never reach the flash");
    }
}

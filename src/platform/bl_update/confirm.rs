//! The application confirms the bootloader slot that started it on its
//! trial (`bootimage::slot`, bootloader 1.1.0 and later).
//!
//! Stage 0 (fixed on the development pack) gives a new slot exactly one start:
//! it marks the slot tried before it jumps, and a slot tried but not
//! confirmed by the next start is skipped for good. A bootloader 1.0.0
//! confirmed itself at once; from 1.1.0 it confirms itself only after a
//! download it wrote and checked, and otherwise tells the application
//! (`bkp::HANDOFF_TRIAL` in the hand-over, DR40) that the slot is on its
//! trial. The application confirms it here once its own start is good (60
//! s healthy, `boot::confirm_to_bootloader`): a slot whose application
//! never runs healthy, or that hangs or faults before, falls back to the
//! other one at the next start.
//!
//! **The second exception** to "nothing writes the slot stage 0 starts"
//! (after `packlog`), as narrow:
//! - one half-word: the confirm mark (record + 0x22) of the slot named in
//!   the hand-over, with the trial bit;
//! - only when stage 0's own check of that slot fails on nothing but the
//!   pending trial ([`SlotFault::FailedTrial`]: commit record, CRC, header
//!   and vectors valid, tried, not confirmed), and the half-word reads
//!   erased;
//! - programmed once, read back; a guard ([`allowed`], and in the flash
//!   routine against the slot armed for it, `hal::ARMED_CONFIRM`) admits
//!   exactly that half-word; never an erase.
//!
//! A cut during the program leaves a value that is not [`CONFIRM_MARK`]:
//! the slot counts as failed (the old one runs), as a cut during its
//! trial always did; committing it again recovers.

use bootimage::bkp;
use bootimage::layout::{Slot, SLOT_SIZE};
use bootimage::slot::{self, SlotFault, CONFIRM_MARK, REC_CONFIRM, REC_PACK_LOG};

use super::channel::crc32;
use super::guard::FlashView;

/// The guard: exactly `s`'s confirm mark.
pub fn allowed(s: Slot, addr: u32) -> bool {
    addr == s.record() + REC_CONFIRM
}

/// The slot the hand-over (DR40 as read at start, `boot::HANDOVER`) says
/// is on its trial, if any.
pub fn slot_on_trial(handover: u16) -> Option<Slot> {
    if handover & bkp::HANDOFF_TAG_MASK != bkp::HANDOFF_TAG || handover & bkp::HANDOFF_TRIAL == 0 {
        return None;
    }
    Slot::from_index((handover & bkp::HANDOFF_SLOT_MASK) as u8)
}

/// Programming the confirm mark.
pub trait ConfirmFlash: FlashView {
    fn program_confirm(&mut self, addr: u32, half: u16) -> bool;
}

/// Why the mark was not written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "hal", derive(defmt::Format))]
pub enum ConfirmError {
    /// The half-word is neither erased nor the mark (a cut earlier).
    NotErased(u32),
    /// It did not read back as the mark.
    Program(u32),
}

/// Confirm `s` if it is on its trial and otherwise valid: true when the
/// mark was written, false when there was nothing to do (already
/// confirmed, never tried, or not valid for stage 0 anyway).
pub fn confirm(f: &mut impl ConfirmFlash, s: Slot) -> Result<bool, ConfirmError> {
    let st = slot::check(s, f.bytes(s.record(), REC_PACK_LOG as usize), f.bytes(s.base(), SLOT_SIZE as usize), crc32);
    if st.fault != Some(SlotFault::FailedTrial) {
        return Ok(false);
    }
    let at = s.record() + REC_CONFIRM;
    if !allowed(s, at) {
        return Ok(false);
    }
    if half(f, at) != 0xFFFF {
        return Err(ConfirmError::NotErased(at));
    }
    if !f.program_confirm(at, CONFIRM_MARK) || half(f, at) != CONFIRM_MARK {
        return Err(ConfirmError::Program(at));
    }
    Ok(true)
}

fn half(f: &impl FlashView, a: u32) -> u16 {
    let b = f.bytes(a, 2);
    u16::from_le_bytes([b[0], b[1]])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::bl_update::channel::tests::{image, install, FakeFlash};
    use crate::platform::bl_update::channel::{selected, slot_states};
    use crate::platform::bl_update::guard::SlotFlash;
    use bootimage::slot::{REC_TRIAL, TRIAL_MARK};

    impl ConfirmFlash for FakeFlash {
        fn program_confirm(&mut self, addr: u32, v: u16) -> bool {
            SlotFlash::program(self, addr, v)
        }
    }

    /// A confirmed and a newer slot B that stage 0 has just tried.
    fn on_trial() -> FakeFlash {
        let mut f = FakeFlash::with_stage0();
        install(&mut f, &image(Slot::A, 3008, 1), 1, true);
        install(&mut f, &image(Slot::B, 3008, 2), 2, false);
        f.load(Slot::B.record() + REC_TRIAL, &TRIAL_MARK.to_le_bytes());
        f
    }

    #[test]
    fn the_handover_names_the_slot() {
        assert_eq!(slot_on_trial(bkp::handoff(1, false, false, true)), Some(Slot::B));
        assert_eq!(slot_on_trial(bkp::handoff(0, true, false, true)), Some(Slot::A));
        assert_eq!(slot_on_trial(bkp::handoff(1, true, true, false)), None, "1.0.0, or confirmed");
        assert_eq!(slot_on_trial(bkp::running(1) | bkp::HANDOFF_TRIAL), None);
        assert_eq!(slot_on_trial(0), None, "started by the Seplos bootloader");
    }

    #[test]
    fn the_trial_slot_becomes_the_selected_one() {
        let mut f = on_trial();
        assert_eq!(selected(&slot_states(&f)), Some(Slot::A), "a pending trial looks failed to stage 0");
        assert_eq!(confirm(&mut f, Slot::B), Ok(true));
        assert_eq!(selected(&slot_states(&f)), Some(Slot::B));
        assert_eq!(confirm(&mut f, Slot::B), Ok(false), "once");
        let ops = f.ops;
        assert_eq!(confirm(&mut f, Slot::A), Ok(false), "A was confirmed long ago");
        assert_eq!(f.ops, ops, "nothing written");
    }

    #[test]
    fn only_a_valid_slot_on_its_trial() {
        // Never tried: stage 0 has not started it (installed meanwhile).
        let mut f = on_trial();
        f.load(Slot::B.record() + REC_TRIAL, &[0xFF, 0xFF]);
        assert_eq!(confirm(&mut f, Slot::B), Ok(false));
        // Its image damaged: stays failed.
        let mut f = on_trial();
        let b = f.bytes(Slot::B.base() + 100, 1)[0];
        f.load(Slot::B.base() + 100, &[b ^ 1]);
        assert_eq!(confirm(&mut f, Slot::B), Ok(false));
        assert!(f.log.is_empty());
        // A half-done mark from an earlier cut: refused, not overwritten.
        let mut f = on_trial();
        f.load(Slot::B.record() + REC_CONFIRM, &(CONFIRM_MARK | 0x0100).to_le_bytes());
        assert_eq!(confirm(&mut f, Slot::B), Err(ConfirmError::NotErased(Slot::B.record() + REC_CONFIRM)));
    }

    /// A cut during the program: the mark is not the mark, the slot stays
    /// failed (A runs), nothing else changed.
    #[test]
    fn a_cut_leaves_the_old_slot() {
        for clean in [false, true] {
            let mut f = on_trial();
            let before: Vec<u8> = f.mem.clone();
            f.cut = Some(f.ops);
            f.cut_clean = clean;
            let r = confirm(&mut f, Slot::B);
            f.cut = None;
            let at = (Slot::B.record() + REC_CONFIRM - 0x0800_0000) as usize;
            for (k, (x, y)) in before.iter().zip(f.mem.iter()).enumerate() {
                assert!(x == y || k == at || k == at + 1, "byte 0x{k:X} changed");
            }
            if clean {
                assert_eq!(r, Ok(true));
                assert_eq!(selected(&slot_states(&f)), Some(Slot::B));
            } else {
                assert!(r.is_err());
                assert_eq!(selected(&slot_states(&f)), Some(Slot::A));
            }
        }
    }

    #[test]
    fn the_guard() {
        for s in Slot::ALL {
            assert!(allowed(s, s.record() + REC_CONFIRM));
            assert!(!allowed(s, s.record() + REC_TRIAL));
            assert!(!allowed(s, s.other().record() + REC_CONFIRM));
            assert!(!allowed(s, s.record()));
        }
    }
}

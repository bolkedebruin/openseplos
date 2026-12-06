//! The pack log (`bootimage::pack`): the address the Rust bootloader's
//! boot window answers to, kept in the record page of the slot stage 0
//! starts. The application appends an entry when that address changes
//! (bank mode claims or loses an address, bank mode is switched).
//!
//! **The single exception** to "the update never touches the slot stage 0
//! starts" (agreed with the lead and bl-core), and narrow:
//! - append only, into the record page's log area (record + 0x040 ..
//!   0x7FF), never the commit record or the trial and confirm marks
//!   (record + 0x000 .. 0x03F) and never an erase;
//! - every half-word of the entry reads erased (0xFFFF) before it is
//!   programmed, and is read back;
//! - each entry carries its own check (`pack::decode`), so a cut in the
//!   middle of an append leaves an entry the bootloader skips, and the
//!   next append goes after it;
//! - a third guard ([`allowed`], and again in the flash routine against
//!   the slot armed for the append, `hal::ARMED_LOG`) admits exactly that
//!   area;
//! - only when the address differs from the log's last valid entry.
//!
//! A full log (496 entries) stops the appends (reported); the next slot
//! install starts the new slot's log with the current address.

use bootimage::layout::{Slot, PAGE_SIZE};
use bootimage::pack::{self, ENTRY_LEN};
use bootimage::slot::REC_PACK_LOG;

use super::guard::FlashView;

/// The log area of `s`'s record page: [start, end).
pub const fn area(s: Slot) -> (u32, u32) {
    (s.record() + REC_PACK_LOG, s.record() + PAGE_SIZE)
}

/// The third guard: an aligned half-word in `selected`'s log area.
pub fn allowed(selected: Slot, addr: u32) -> bool {
    let (lo, hi) = area(selected);
    addr % 2 == 0 && addr >= lo && addr + 2 <= hi
}

/// What an append of `addr` to the log `log` (the area's bytes, from
/// `base`) does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plan {
    /// The log's address is already `addr` (no entry: standalone, 0).
    Unchanged,
    /// No erased entry left.
    Full,
    /// The entry and where it goes.
    At(u32, [u8; ENTRY_LEN]),
}

pub fn plan(log: &[u8], base: u32, addr: u8) -> Plan {
    let st = pack::scan(log);
    if st.address() == addr {
        return Plan::Unchanged;
    }
    match st.next {
        Some(off) => Plan::At(base + off as u32, pack::encode(addr)),
        None => Plan::Full,
    }
}

/// Why an append stopped (nothing else written).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "hal", derive(defmt::Format))]
pub enum AppendError {
    Full,
    /// The half-word at the address did not read erased.
    NotErased(u32),
    /// The half-word did not read back as programmed.
    Program(u32),
    /// The guard refused the address (a bug).
    Guard(u32),
}

/// Programming one half-word for an append.
pub trait LogFlash: FlashView {
    fn program_log(&mut self, addr: u32, half: u16) -> bool;
}

fn half(f: &impl FlashView, a: u32) -> u16 {
    let b = f.bytes(a, 2);
    u16::from_le_bytes([b[0], b[1]])
}

/// The log's address in `s`'s record page (`pack::STANDALONE` without an
/// entry).
pub fn current(f: &impl FlashView, s: Slot) -> u8 {
    let (lo, hi) = area(s);
    pack::scan(f.bytes(lo, (hi - lo) as usize)).address()
}

/// Append `addr` to the log of `selected` when it differs: true when an
/// entry was written.
pub fn append(f: &mut impl LogFlash, selected: Slot, addr: u8) -> Result<bool, AppendError> {
    let (lo, hi) = area(selected);
    let p = plan(f.bytes(lo, (hi - lo) as usize), lo, addr);
    let (at, entry) = match p {
        Plan::Unchanged => return Ok(false),
        Plan::Full => return Err(AppendError::Full),
        Plan::At(at, e) => (at, e),
    };
    for (k, w) in entry.chunks(2).enumerate() {
        let a = at + 2 * k as u32;
        if !allowed(selected, a) {
            return Err(AppendError::Guard(a));
        }
        if half(f, a) != 0xFFFF {
            return Err(AppendError::NotErased(a));
        }
        let v = u16::from_le_bytes([w[0], w[1]]);
        if !f.program_log(a, v) || half(f, a) != v {
            return Err(AppendError::Program(a));
        }
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::bl_update::channel::tests::{image, install, FakeFlash};
    use crate::platform::bl_update::channel::{selected, slot_states};
    use crate::platform::bl_update::guard::SlotFlash;
    use bootimage::slot::{COMMIT_LEN, REC_COMMIT};

    impl LogFlash for FakeFlash {
        fn program_log(&mut self, addr: u32, v: u16) -> bool {
            SlotFlash::program(self, addr, v)
        }
    }

    fn flash() -> FakeFlash {
        let mut f = FakeFlash::new();
        install(&mut f, &image(Slot::A, 3008, 1), 1, true);
        install(&mut f, &image(Slot::B, 3008, 2), 2, true);
        f
    }

    #[test]
    fn the_third_guard() {
        for s in Slot::ALL {
            let (lo, hi) = area(s);
            assert!(allowed(s, lo) && allowed(s, hi - 2));
            assert!(!allowed(s, lo - 2), "the confirm mark and below");
            assert!(!allowed(s, s.record() + REC_COMMIT) && !allowed(s, hi) && !allowed(s, lo + 1));
            assert!(!allowed(s, area(s.other()).0), "the other slot's log");
            assert!(!allowed(s, s.base()) && !allowed(s, 0x0800_8000));
        }
    }

    #[test]
    fn only_when_the_address_changes() {
        let mut f = flash();
        let sel = selected(&slot_states(&f)).unwrap();
        assert_eq!(sel, Slot::B);
        assert_eq!(append(&mut f, sel, 0), Ok(false), "no entry is standalone");
        assert_eq!(append(&mut f, sel, 3), Ok(true));
        assert_eq!(append(&mut f, sel, 3), Ok(false));
        assert_eq!(append(&mut f, sel, pack::NO_ADDRESS), Ok(true));
        assert_eq!(append(&mut f, sel, 0), Ok(true));
        assert_eq!(current(&f, sel), 0);
        assert_eq!(current(&f, Slot::A), 0, "the other slot's log untouched");
        // Full: every entry used.
        let (lo, hi) = area(sel);
        let n = (hi - lo) as usize / ENTRY_LEN;
        for k in 3..n {
            assert_eq!(append(&mut f, sel, (k % 2 + 1) as u8), Ok(true), "entry {k}");
        }
        assert_eq!(append(&mut f, sel, 9), Err(AppendError::Full));
        assert_eq!(append(&mut f, sel, ((n - 1) % 2 + 1) as u8), Ok(false));
    }

    /// A cut inside, or a reset after, every half-word of an append: the
    /// commit record, the marks and the slot's validity are untouched;
    /// the log reads the old address or the new one, never another; the
    /// next append works.
    #[test]
    fn a_cut_during_an_append() {
        for clean in [false, true] {
            for cut in 0..ENTRY_LEN as u32 / 2 + 1 {
                let mut f = flash();
                let sel = Slot::B;
                append(&mut f, sel, 3).unwrap();
                let head: Vec<u8> = f.bytes(sel.record(), REC_PACK_LOG as usize).to_vec();
                let before = slot_states(&f);
                f.cut = Some(f.ops + cut);
                f.cut_clean = clean;
                let _ = append(&mut f, sel, 7);
                f.cut = None;
                assert_eq!(f.bytes(sel.record(), REC_PACK_LOG as usize), &head[..], "cut {cut}");
                assert_eq!(slot_states(&f), before, "cut {cut}");
                assert!(head[..COMMIT_LEN].iter().any(|&b| b != 0xFF));
                let now = current(&f, sel);
                assert!(now == 3 || now == 7, "cut {cut}: {now}");
                assert_eq!(append(&mut f, sel, 9), Ok(true), "cut {cut}: the next append");
                assert_eq!(current(&f, sel), 9);
            }
        }
    }

    #[test]
    fn never_over_programmed_flash() {
        let mut f = flash();
        let (lo, _) = area(Slot::B);
        f.load(lo, &[0x12, 0x34]); // not an entry, not erased: skipped
        assert_eq!(append(&mut f, Slot::B, 5), Ok(true));
        assert_eq!(current(&f, Slot::B), 5);
        assert_eq!(f.bytes(lo, 2), &[0x12, 0x34]);
    }
}

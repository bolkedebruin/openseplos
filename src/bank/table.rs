//! The bank table: what every pack last said, by address. Every pack keeps
//! the whole table (16 entries), so a new master has the bank at once.
//!
//! An entry belongs to one sender: a frame whose identity (NAME bits 0..12:
//! the tag and 5 aux bits) or a heartbeat whose rank (NAME bits 16..63)
//! differs from the entry's starts it afresh, so the values of two packs that used one address are never
//! mixed. A pack that moved to another address is removed from its old
//! one when its heartbeat arrives from the new one.
//!
//! An entry counts in the bank's n (`aggregate`) only once its claim of
//! the address was heard (`Entry::claimed`): a CLAIM from that address
//! with the entry's NAME, at its join or in its refresh every
//! [`CLAIM_REFRESH_PERIODS`](super::node::CLAIM_REFRESH_PERIODS) heartbeats
//! (CAN); on RS485 a heartbeat is its sender's claim (`Timing::hb_is_claim`).
//! Frames from addresses beyond the link's (`Timing::addrs`) are ignored.

use super::status::{Cells, CfgPage, Heartbeat, Limits, Meas, PageData, SysPage, Temps};
use super::{age, index, Timing, ADDR_COUNT};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Entry {
    /// A sender holds this address (since the entry's last reset).
    pub used: bool,
    /// Its NAME bits 0..12 (`name::ident`).
    pub ident: u16,
    /// Its NAME bits 16..63, from its heartbeats (or its claim).
    pub rank_name: Option<u64>,
    /// Its claim of this address was heard (a CLAIM with its NAME): only
    /// then does it count in the bank's n (`aggregate`). Kept while the
    /// same pack holds the address, a silence included.
    pub claimed: bool,
    /// Its last heartbeat ...
    pub hb: Option<Heartbeat>,
    /// ... and when it arrived.
    pub hb_at: u32,
    /// Silent past its grace: `hb_at` is history (`expire`), so the
    /// wrapping clock cannot make it look recent 49.7 days later.
    pub expired: bool,
    /// Online at some time since the reset (for the offline count).
    pub seen: bool,
    pub limits: Option<Limits>,
    /// When the LIMITS page arrived.
    pub limits_at: u32,
    /// It arrived within `LIMITS_MAX_AGE` (kept by `expire`).
    pub limits_fresh: bool,
    /// Two live packs used this address with one identity (an address conflict
    /// before the claim settles it): their pages cannot be told apart, so
    /// none counts for `PACK_TIMEOUT` after the last switch.
    pub conflict_at: Option<u32>,
    pub meas: Option<Meas>,
    pub cells: Option<Cells>,
    pub temps: Option<Temps>,
    pub cfg: Option<CfgPage>,
    /// When the CONFIG page arrived.
    pub cfg_at: u32,
    pub sys: Option<SysPage>,
}

impl Entry {
    fn fresh(ident: u16) -> Entry {
        Entry { used: true, ident, ..Entry::default() }
    }

    /// A page into the entry, with the times the pages carry (one place for
    /// other packs' pages and this pack's own: `set_self` did not stamp
    /// `cfg_at`, harmless only because `sysconfig` skips the own entry).
    fn store(&mut self, now: u32, page: &PageData) {
        match *page {
            PageData::Limits(v) => {
                self.limits = Some(v);
                self.limits_at = now;
                self.limits_fresh = true;
            }
            PageData::Meas(v) => self.meas = Some(v),
            PageData::Cells(v) => self.cells = Some(v),
            PageData::Temps(v) => self.temps = Some(v),
            PageData::Config(v) => {
                self.cfg = Some(v);
                self.cfg_at = now;
            }
            PageData::System(v) => self.sys = Some(v),
        }
    }

    /// A heartbeat within the pack timeout.
    pub fn online(&self, now: u32, t: &Timing) -> bool {
        self.hb_age(now).is_some_and(|a| a < t.pack_timeout)
    }

    /// Milliseconds since its last heartbeat; None without one, or past its
    /// grace.
    pub fn hb_age(&self, now: u32) -> Option<u32> {
        (self.hb.is_some() && !self.expired).then(|| age(now, self.hb_at))
    }

    /// A LIMITS page within `limits_max_age`.
    pub fn limits_now(&self, now: u32, t: &Timing) -> Option<Limits> {
        self.limits.filter(|_| self.limits_fresh && age(now, self.limits_at) < t.limits_max_age && !self.conflicted(now, t))
    }

    /// Within `pack_timeout` of a switch between two live senders.
    pub fn conflicted(&self, now: u32, t: &Timing) -> bool {
        self.conflict_at.is_some_and(|c| age(now, c) < t.pack_timeout)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BankTable {
    pub entries: [Entry; ADDR_COUNT],
    /// The node's timing (the timeouts above).
    pub t: Timing,
    /// This pack's address: its entry is written only by `set_self`.
    self_addr: Option<u8>,
    /// The last pack that moved: (its rank, the address it left, when).
    last_move: Option<(u64, u8, u32)>,
    /// A rank came back to the address it had just left: two packs with
    /// one NAME (taken by `take_duplicate`).
    duplicate: bool,
}

impl Default for BankTable {
    fn default() -> Self {
        Self::new()
    }
}

impl BankTable {
    /// CAN's timing.
    pub const fn new() -> Self {
        Self::with_timing(Timing::CAN)
    }

    pub const fn with_timing(t: Timing) -> Self {
        BankTable {
            t,
            entries: [Entry {
                used: false,
                ident: 0,
                rank_name: None,
                claimed: false,
                hb: None,
                hb_at: 0,
                expired: false,
                seen: false,
                limits: None,
                limits_at: 0,
                limits_fresh: false,
                conflict_at: None,
                meas: None,
                cells: None,
                temps: None,
                cfg: None,
                cfg_at: 0,
                sys: None,
            }; ADDR_COUNT],
            self_addr: None,
            last_move: None,
            duplicate: false,
        }
    }

    pub fn entry(&self, addr: u8) -> Option<&Entry> {
        index(addr).map(|i| &self.entries[i])
    }

    pub fn self_addr(&self) -> Option<u8> {
        self.self_addr
    }

    /// The entry of a frame from `src` with `ident`, started afresh if it
    /// belonged to another sender. None for our own address or one out of
    /// range.
    fn identify(&mut self, src: u8, ident: u16) -> Option<&mut Entry> {
        if Some(src) == self.self_addr || src > self.t.addrs {
            return None;
        }
        let e = &mut self.entries[index(src)?];
        if !e.used || e.ident != ident {
            *e = Entry::fresh(ident);
        }
        Some(e)
    }

    pub fn on_heartbeat(&mut self, now: u32, src: u8, ident: u16, hb: &Heartbeat) {
        if Some(src) == self.self_addr || index(src).is_none() || src > self.t.addrs {
            return;
        }
        // The same pack at another address: it moved. One that comes
        // back to the address it left within the pack timeout never moved:
        // two packs with one NAME (a pack moves only after losing its
        // address to a lower NAME, which still holds it).
        for (i, e) in self.entries.iter_mut().enumerate() {
            let a = super::addr_of(i);
            if a != src && Some(a) != self.self_addr && e.rank_name == Some(hb.rank_name) {
                *e = Entry::default();
                if self.last_move.is_some_and(|(r, from, at)| r == hb.rank_name && from == src && age(now, at) < self.t.pack_timeout) {
                    self.duplicate = true;
                }
                self.last_move = Some((hb.rank_name, a, now));
            }
        }
        let pack_timeout = self.t.pack_timeout;
        let hb_is_claim = self.t.hb_is_claim;
        let Some(e) = self.identify(src, ident) else { return };
        if e.rank_name.is_some_and(|r| r != hb.rank_name) {
            // Another pack: a switch between two live ones is a conflict.
            let live = e.hb_age(now).is_some_and(|a| a < pack_timeout);
            let conflict_at = if live { Some(now) } else { e.conflict_at };
            *e = Entry { conflict_at, ..Entry::fresh(ident) };
        }
        // Back after a silence (a reboot): what it said before is history.
        if e.hb.is_some() && (e.expired || age(now, e.hb_at) >= pack_timeout) {
            let (ident, rank, seen, claimed) = (e.ident, e.rank_name, e.seen, e.claimed);
            *e = Entry { rank_name: rank, seen, claimed, ..Entry::fresh(ident) };
        }
        // RS485: two holders of one address send in its turn, so a
        // heartbeat is its sender's claim (`Timing::hb_is_claim`).
        e.claimed |= hb_is_claim;
        e.rank_name = Some(hb.rank_name);
        e.hb = Some(*hb);
        e.hb_at = now;
        e.expired = false;
        e.seen = true;
    }

    /// A CLAIM from `src` with the NAME's identity and rank: the entry of
    /// that pack counts in the bank's n. A claim from another pack than
    /// the live one holding the entry is the claim protocol's to settle
    /// (it changes nothing here); one for an address nobody holds starts
    /// the entry, so the claim before a joining pack's first heartbeat
    /// counts.
    pub fn on_claim(&mut self, now: u32, src: u8, ident: u16, rank: u64) {
        let t = self.t;
        if Some(src) == self.self_addr || src > t.addrs {
            return;
        }
        let Some(i) = index(src) else { return };
        let e = &mut self.entries[i];
        if e.used && e.ident == ident && e.rank_name.map_or(true, |r| r == rank) {
            e.rank_name = Some(rank);
            e.claimed = true;
        } else if !e.online(now, &t) {
            let seen = e.seen && e.rank_name == Some(rank);
            *e = Entry { rank_name: Some(rank), claimed: true, seen, ..Entry::fresh(ident) };
        }
    }

    pub fn on_page(&mut self, now: u32, src: u8, ident: u16, page: &PageData) {
        let t = self.t;
        let Some(e) = self.identify(src, ident) else { return };
        if e.conflicted(now, &t) {
            return;
        }
        e.store(now, page);
    }

    /// This pack's own entry, fresh at every tick.
    pub fn set_self(&mut self, now: u32, addr: u8, ident: u16, hb: Heartbeat, pages: &[PageData]) {
        let Some(i) = index(addr) else { return };
        if self.self_addr != Some(addr) {
            if let Some(old) = self.self_addr.and_then(index) {
                self.entries[old] = Entry::default();
            }
            self.self_addr = Some(addr);
            self.entries[i] = Entry::fresh(ident);
        }
        let e = &mut self.entries[i];
        e.used = true;
        e.ident = ident;
        e.claimed = true;
        e.rank_name = Some(hb.rank_name);
        e.hb = Some(hb);
        e.hb_at = now;
        e.expired = false;
        e.seen = true;
        for p in pages {
            e.store(now, p);
        }
    }

    /// Marks the times that are past their use, every tick: a timestamp
    /// left alone would look recent again when the clock wraps.
    pub fn expire(&mut self, now: u32) {
        let t = self.t;
        for e in &mut self.entries {
            if e.hb.is_some() && age(now, e.hb_at) >= t.pack_timeout + t.grace {
                e.expired = true;
            }
            if e.limits_fresh && age(now, e.limits_at) >= t.limits_max_age {
                e.limits_fresh = false;
            }
            if e.conflict_at.is_some_and(|c| age(now, c) >= t.pack_timeout) {
                e.conflict_at = None;
            }
        }
    }

    /// The link talks again after a pause: every pack online gets a whole
    /// timeout to be heard again.
    pub fn resumed(&mut self, now: u32) {
        let t = self.t;
        for e in &mut self.entries {
            if e.hb.is_some() && age(now, e.hb_at) < t.pack_timeout {
                e.hb_at = now;
            }
        }
    }

    /// The pack at `addr` left (an update or a reset went to it): its
    /// entry goes now, not after its timeout. Not our own.
    pub fn forget(&mut self, addr: u8) {
        if Some(addr) != self.self_addr {
            if let Some(i) = index(addr) {
                self.entries[i] = Entry::default();
            }
        }
    }

    /// Two packs with one NAME were seen (once).
    pub fn take_duplicate(&mut self) -> bool {
        core::mem::take(&mut self.duplicate)
    }

    /// This pack lost its address: its entry goes.
    pub fn drop_self(&mut self) {
        if let Some(i) = self.self_addr.and_then(index) {
            self.entries[i] = Entry::default();
        }
        self.self_addr = None;
    }

    /// Addresses with an online pack, this one included.
    pub fn online(&self, now: u32) -> impl Iterator<Item = (u8, &Entry)> {
        let t = self.t;
        self.entries.iter().enumerate().map(|(i, e)| (super::addr_of(i), e)).filter(move |(_, e)| e.online(now, &t))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::status::HbRole;
    use crate::bank::timing::*;
    const C: &Timing = &Timing::CAN;

    fn hb(rank: u64) -> Heartbeat {
        Heartbeat { role: HbRole::Follower, rank_name: rank, ..Heartbeat::default() }
    }

    fn limits(ccl: u16) -> PageData {
        PageData::Limits(Limits { cvl_10mv: 5600, ccl_da: ccl, dcl_da: 0, alarms: 0 })
    }

    #[test]
    fn a_pack_goes_offline_after_the_timeout() {
        let mut t = BankTable::new();
        t.on_heartbeat(100, 3, 0xAA, &hb(1));
        let e = t.entry(3).unwrap();
        assert!(e.online(100 + PACK_TIMEOUT - 1, C));
        assert!(!e.online(100 + PACK_TIMEOUT, C));
        assert!(e.seen);
    }

    #[test]
    fn another_identity_starts_the_entry_afresh() {
        let mut t = BankTable::new();
        t.on_heartbeat(0, 3, 0xAA, &hb(1));
        t.on_page(0, 3, 0xAA, &limits(100));
        t.on_page(0, 3, 0xBB, &limits(200));
        let e = t.entry(3).unwrap();
        assert_eq!(e.ident, 0xBB);
        assert!(e.hb.is_none(), "the new sender's data only");
        assert_eq!(e.limits.unwrap().ccl_da, 200);
    }

    #[test]
    fn another_rank_with_the_same_identity_starts_afresh() {
        let mut t = BankTable::new();
        t.on_heartbeat(0, 3, 0xAA, &hb(1));
        t.on_page(0, 3, 0xAA, &limits(100));
        t.on_heartbeat(10, 3, 0xAA, &hb(2));
        let e = t.entry(3).unwrap();
        assert_eq!(e.rank_name, Some(2));
        assert!(e.limits.is_none());
    }

    #[test]
    fn a_pack_back_after_a_silence_starts_without_its_old_pages() {
        let mut t = BankTable::new();
        t.on_heartbeat(0, 3, 0xAA, &hb(1));
        t.on_page(0, 3, 0xAA, &limits(800));
        t.on_heartbeat(PACK_TIMEOUT - 1, 3, 0xAA, &hb(1));
        assert!(t.entry(3).unwrap().limits.is_some(), "no silence yet");
        t.on_heartbeat(2 * PACK_TIMEOUT, 3, 0xAA, &hb(1));
        let e = t.entry(3).unwrap();
        assert!(e.limits.is_none(), "found by the simulator: a rebooted pack's limits from before");
        assert!(e.seen && e.online(2 * PACK_TIMEOUT, C));
    }

    #[test]
    fn a_pack_silent_for_49_days_does_not_come_back_when_the_clock_wraps() {
        let mut t = BankTable::new();
        t.on_heartbeat(0, 3, 0xAA, &hb(1));
        t.on_page(0, 3, 0xAA, &limits(800));
        // The node ticks on; the clock wraps 2^32 ms later.
        t.expire(PACK_TIMEOUT + GRACE);
        let wrapped = 100u32;
        let e = t.entry(3).unwrap();
        assert!(!e.online(wrapped, C));
        assert_eq!(e.hb_age(wrapped), None);
        assert_eq!(e.limits_now(wrapped, C), None);
        assert!(e.seen, "still counted offline");
    }

    #[test]
    fn two_live_packs_on_one_address_with_one_identity_count_no_pages() {
        // Found by the simulator (5 seeds in 100k, with the 8-bit tag as the
        // identity): both claimed one address (their claims lost), same
        // tag, a lost heartbeat; pages of one were filed under the other's
        // rank.
        let mut t = BankTable::new();
        t.on_heartbeat(0, 3, 0xAA, &hb(1));
        t.on_page(0, 3, 0xAA, &limits(800));
        t.on_heartbeat(50, 3, 0xAA, &hb(2));
        t.on_page(60, 3, 0xAA, &limits(100));
        let e = t.entry(3).unwrap();
        assert!(e.conflicted(60, C));
        assert_eq!(e.limits, None, "pages dropped while conflicted");
        assert!(e.online(60, C), "still online: its FETs count");
        // One of them moves away; the other settles after PACK_TIMEOUT.
        for now in (250..=50 + PACK_TIMEOUT).step_by(200) {
            t.on_heartbeat(now, 3, 0xAA, &hb(2));
        }
        t.expire(50 + PACK_TIMEOUT);
        t.on_page(50 + PACK_TIMEOUT, 3, 0xAA, &limits(100));
        assert_eq!(t.entry(3).unwrap().limits_now(50 + PACK_TIMEOUT, C).map(|l| l.ccl_da), Some(100));
    }

    #[test]
    fn a_pack_that_moved_leaves_its_old_address() {
        let mut t = BankTable::new();
        t.on_heartbeat(0, 3, 0xAA, &hb(7));
        t.on_page(0, 3, 0xAA, &limits(100));
        t.on_heartbeat(10, 5, 0xAA, &hb(7));
        assert!(!t.entry(3).unwrap().used);
        assert!(t.entry(5).unwrap().online(10, C));
        assert_eq!(t.online(10).count(), 1);
    }

    #[test]
    fn a_pack_counts_as_claimed_only_after_its_claim() {
        let mut t = BankTable::new();
        // Its claim first (a pack joining), then its heartbeats.
        t.on_claim(0, 3, 0xAA, 7);
        t.on_heartbeat(300, 3, 0xAA, &hb(7));
        assert!(t.entry(3).unwrap().claimed && t.entry(3).unwrap().online(300, C));
        // A contender's claim for a live pack's address changes nothing.
        t.on_claim(310, 3, 0xCC, 1);
        let e = t.entry(3).unwrap();
        assert_eq!((e.ident, e.claimed, e.rank_name), (0xAA, true, Some(7)));
        // Heartbeats only (a pack we never heard claim, or a fake).
        t.on_heartbeat(300, 5, 0xBB, &hb(8));
        assert!(!t.entry(5).unwrap().claimed);
        // Its refresh claim.
        t.on_claim(400, 5, 0xBB, 8);
        assert!(t.entry(5).unwrap().claimed);
        // A silence (lost frames, a reboot) keeps it: the same pack.
        t.on_heartbeat(300 + 3 * PACK_TIMEOUT, 5, 0xBB, &hb(8));
        assert!(t.entry(5).unwrap().claimed);
        // Another pack at the address starts afresh, unclaimed.
        t.on_heartbeat(400 + 3 * PACK_TIMEOUT, 5, 0xBB, &hb(9));
        assert!(!t.entry(5).unwrap().claimed);
    }

    #[test]
    fn frames_beyond_the_links_addresses_are_ignored() {
        let mut t = BankTable::with_timing(Timing { addrs: 8, ..Timing::CAN });
        t.on_heartbeat(0, 9, 0xAA, &hb(1));
        t.on_page(0, 9, 0xAA, &limits(100));
        t.on_claim(0, 9, 0xAA, 1);
        assert!(!t.entry(9).unwrap().used);
        t.on_heartbeat(0, 8, 0xAA, &hb(1));
        assert!(t.entry(8).unwrap().used);
    }

    #[test]
    fn on_rs485_a_heartbeat_is_a_claim() {
        let mut t = BankTable::with_timing(Timing { hb_is_claim: true, ..Timing::CAN });
        t.on_heartbeat(0, 3, 0xAA, &hb(1));
        assert!(t.entry(3).unwrap().claimed);
    }

    #[test]
    fn a_name_at_two_addresses_at_once_is_a_duplicate() {
        let mut t = BankTable::new();
        // A real move: from 3 to 5, never back.
        t.on_heartbeat(0, 3, 0xAA, &hb(7));
        t.on_heartbeat(300, 5, 0xAA, &hb(7));
        t.on_heartbeat(500, 5, 0xAA, &hb(7));
        assert!(!t.take_duplicate());
        // Two packs with one NAME at 8 and 9: their heartbeats alternate.
        for k in 0..4u32 {
            t.on_heartbeat(1000 + 200 * k, 8, 0xBB, &hb(9));
            t.on_heartbeat(1100 + 200 * k, 9, 0xBB, &hb(9));
        }
        assert!(t.take_duplicate());
        assert!(!t.take_duplicate(), "once");
    }

    #[test]
    fn frames_from_our_own_address_do_not_touch_our_entry() {
        let mut t = BankTable::new();
        t.set_self(0, 4, 0x11, hb(9), &[limits(50)]);
        t.on_heartbeat(5, 4, 0x22, &hb(8));
        t.on_page(0, 4, 0x22, &limits(999));
        let e = t.entry(4).unwrap();
        assert_eq!(e.ident, 0x11);
        assert_eq!(e.limits.unwrap().ccl_da, 50);
        // A pack with our rank at another address does not remove us.
        t.on_heartbeat(5, 6, 0x11, &hb(9));
        assert!(t.entry(4).unwrap().used);
    }

    #[test]
    fn moving_our_own_address_clears_the_old_entry() {
        let mut t = BankTable::new();
        t.set_self(0, 4, 0x11, hb(9), &[]);
        t.set_self(10, 6, 0x11, hb(9), &[]);
        assert!(!t.entry(4).unwrap().used);
        assert_eq!(t.self_addr(), Some(6));
        t.drop_self();
        assert!(!t.entry(6).unwrap().used);
    }
}

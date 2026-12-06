//! Bootloader slots: the header inside each image, the commit record in the
//! slot's record page, and the choice stage 0 makes between the two slots.
//!
//! A slot is usable when its commit record is valid, its image matches the
//! record (length, CRC-32, header, vector table) and it has not failed a
//! trial: stage 0 marks a slot "tried" before it first starts it, and it
//! must be "confirmed" before the next start passes stage 0. A slot tried
//! but never confirmed is skipped. Of the usable slots the one with the
//! higher sequence number runs.
//!
//! Who confirms (the trial is exactly one start, stage 0 is fixed): a
//! bootloader 1.0.0 confirmed itself as soon as it entered download mode or
//! started the application. From 1.1.0 the trial proves more: the
//! bootloader confirms itself only after a download it wrote and checked
//! (the update path works), and otherwise hands the application the trial
//! (`bkp::HANDOFF_TRIAL`): the application confirms the slot once it has
//! run healthy for 60 s (`platform::bl_update::confirm`). A slot whose
//! application never runs healthy, or that hangs (its watchdog), faults, or
//! loses power before that, falls back to the other slot.
//!
//! Record page (2 KB, [`crate::layout::Slot::record`]), written from the
//! erased state only, never rewritten in place:
//!
//! | Offset | What | Written by |
//! |---|---|---|
//! | 0x000 | [`SlotCommit`] (32 bytes) | the installer, after writing and verifying the image |
//! | 0x020 | trial mark (u16): anything but 0xFFFF = tried | stage 0, before the first start |
//! | 0x022 | confirm mark (u16): exactly [`CONFIRM_MARK`] = confirmed | the bootloader in this slot (1.1.0: after a download), or the application it started (after 60 s healthy) |
//! | 0x040-0x7FF | the pack config log ([`crate::pack`]) | the application, the installer |

use crate::layout::{Slot, APP_BASE, RAM_BASE, RAM_END, SLOT_SIZE};
use crate::{crc, rd16, rd32, wr16, wr32, BOARD_ID};

/// The header every slot image carries at [`HEADER_OFFSET`] (right after
/// the 16 core exception vectors).
pub const HEADER_OFFSET: usize = 0x40;
pub const HEADER_LEN: usize = 32;
pub const HEADER_MAGIC: u32 = u32::from_le_bytes(*b"OSBH");
pub const HEADER_FORMAT: u16 = 1;

pub const COMMIT_LEN: usize = 32;
pub const COMMIT_MAGIC: u32 = u32::from_le_bytes(*b"OSBC");
pub const COMMIT_FORMAT: u16 = 1;

/// Offsets in the record page.
pub const REC_COMMIT: u32 = 0x000;
pub const REC_TRIAL: u32 = 0x020;
pub const REC_CONFIRM: u32 = 0x022;
pub const REC_PACK_LOG: u32 = 0x040;
/// What stage 0 programs at [`REC_TRIAL`] (any value but 0xFFFF counts,
/// so a half-done write counts as tried).
pub const TRIAL_MARK: u16 = 0x0000;
/// What the bootloader or the application programs at [`REC_CONFIRM`]
/// (only this exact value counts, so a half-done write does not).
pub const CONFIRM_MARK: u16 = 0xC0F1;

/// The smallest image: vectors, header and some code.
pub const MIN_IMAGE: u32 = (HEADER_OFFSET + HEADER_LEN) as u32 + 0x20;

/// [`HEADER_OFFSET`] in a slot image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotHeader {
    /// The address the image is linked for: [`Slot::base`].
    pub link: u32,
    pub board: u32,
    /// major << 16 | minor << 8 | patch.
    pub version: u32,
    pub flags: u32,
}

impl SlotHeader {
    pub fn parse(b: &[u8]) -> Option<SlotHeader> {
        if b.len() < HEADER_LEN
            || rd32(b, 0) != HEADER_MAGIC
            || rd16(b, 4) != HEADER_FORMAT
            || rd16(b, 6) as usize != HEADER_LEN
        {
            return None;
        }
        Some(SlotHeader { link: rd32(b, 8), board: rd32(b, 12), version: rd32(b, 16), flags: rd32(b, 20) })
    }

    pub fn encode(&self) -> [u8; HEADER_LEN] {
        let mut b = [0u8; HEADER_LEN];
        wr32(&mut b, 0, HEADER_MAGIC);
        wr16(&mut b, 4, HEADER_FORMAT);
        wr16(&mut b, 6, HEADER_LEN as u16);
        wr32(&mut b, 8, self.link);
        wr32(&mut b, 12, self.board);
        wr32(&mut b, 16, self.version);
        wr32(&mut b, 20, self.flags);
        b
    }
}

/// The commit record at the start of a slot's record page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotCommit {
    pub slot: Slot,
    /// Higher = newer. 1 for the first install, the other slot's + 1 after.
    pub seq: u32,
    /// Bytes of the image the CRC covers (from the slot's base; the image
    /// without its trailer).
    pub len: u32,
    pub crc: u32,
    pub board: u32,
    /// The image header's version, for reports.
    pub version: u32,
}

impl SlotCommit {
    /// The record, if its magic, format, CRC, board and bounds hold. The
    /// image is not looked at.
    pub fn parse(b: &[u8]) -> Option<SlotCommit> {
        if b.len() < COMMIT_LEN || rd32(b, 0) != COMMIT_MAGIC || rd16(b, 4) != COMMIT_FORMAT {
            return None;
        }
        if crc::crc32(&b[..28]) != rd32(b, 28) {
            return None;
        }
        let slot = Slot::from_index(b[6])?;
        let (seq, len, board) = (rd32(b, 8), rd32(b, 12), rd32(b, 20));
        if b[7] != 0 || seq == 0 || seq == u32::MAX || board != BOARD_ID {
            return None;
        }
        #[allow(clippy::manual_range_contains)] // smaller in stage 0
        if len < MIN_IMAGE || len > SLOT_SIZE || len % 4 != 0 {
            return None;
        }
        Some(SlotCommit { slot, seq, len, crc: rd32(b, 16), board, version: rd32(b, 24) })
    }

    pub fn encode(&self) -> [u8; COMMIT_LEN] {
        let mut b = [0u8; COMMIT_LEN];
        wr32(&mut b, 0, COMMIT_MAGIC);
        wr16(&mut b, 4, COMMIT_FORMAT);
        b[6] = self.slot.index();
        b[7] = 0;
        wr32(&mut b, 8, self.seq);
        wr32(&mut b, 12, self.len);
        wr32(&mut b, 16, self.crc);
        wr32(&mut b, 20, self.board);
        wr32(&mut b, 24, self.version);
        let c = crc::crc32(&b[..28]);
        wr32(&mut b, 28, c);
        b
    }
}

/// Why a slot is not usable (for reports and tests).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlotFault {
    NoCommit,
    WrongSlot,
    Crc,
    Header,
    Vectors,
    /// Tried once and never confirmed: it failed its first start.
    FailedTrial,
}

/// A slot as stage 0 sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotState {
    pub slot: Slot,
    pub commit: Option<SlotCommit>,
    pub fault: Option<SlotFault>,
    pub tried: bool,
    pub confirmed: bool,
}

impl SlotState {
    pub fn usable(&self) -> bool {
        self.fault.is_none() && self.commit.is_some()
    }

    pub fn seq(&self) -> u32 {
        match self.commit {
            Some(c) => c.seq,
            None => 0,
        }
    }
}

/// Look at one slot: `record` is (at least the first 0x24 bytes of) its
/// record page, `image` its 10 KB, `crc32` the CRC-32 to use over the image.
pub fn check(slot: Slot, record: &[u8], image: &[u8], crc32: impl Fn(&[u8]) -> u32) -> SlotState {
    let tried = rd16(record, REC_TRIAL as usize) != 0xFFFF;
    let confirmed = rd16(record, REC_CONFIRM as usize) == CONFIRM_MARK;
    let v = verdict(slot, record, image, crc32);
    let commit = match v {
        Ok(c) => Some(c),
        Err((_, c)) => c,
    };
    SlotState { slot, commit, fault: v.err().map(|(f, _)| f), tried, confirmed }
}

/// [`check`]'s core (what stage 0 runs): the commit record when the slot
/// is usable, else why not (with the record, if it parsed).
pub fn verdict(
    slot: Slot,
    record: &[u8],
    image: &[u8],
    crc32: impl Fn(&[u8]) -> u32,
) -> Result<SlotCommit, (SlotFault, Option<SlotCommit>)> {
    let c = SlotCommit::parse(record).ok_or((SlotFault::NoCommit, None))?;
    let fail = |f| Err((f, Some(c)));
    if c.slot != slot {
        return fail(SlotFault::WrongSlot);
    }
    let Some(img) = image.get(..c.len as usize) else { return fail(SlotFault::Crc) };
    if crc32(img) != c.crc {
        return fail(SlotFault::Crc);
    }
    match SlotHeader::parse(img.get(HEADER_OFFSET..).unwrap_or(&[])) {
        Some(h) if h.link == slot.base() && h.board == BOARD_ID => {}
        _ => return fail(SlotFault::Header),
    }
    let (sp, reset) = (rd32(img, 0), rd32(img, 4));
    let code = slot.base() + (HEADER_OFFSET + HEADER_LEN) as u32;
    if sp & 7 != 0 || sp <= RAM_BASE || sp > RAM_END || reset & 1 == 0 || reset < code || reset >= slot.base() + c.len {
        return fail(SlotFault::Vectors);
    }
    if rd16(record, REC_TRIAL as usize) != 0xFFFF && rd16(record, REC_CONFIRM as usize) != CONFIRM_MARK {
        return fail(SlotFault::FailedTrial);
    }
    Ok(c)
}

/// The slot is on its trial: tried, not (yet) confirmed. `record`: at
/// least the first 0x24 bytes of its record page.
pub fn on_trial(record: &[u8]) -> bool {
    rd16(record, REC_TRIAL as usize) != 0xFFFF && rd16(record, REC_CONFIRM as usize) != CONFIRM_MARK
}

/// A bootloader version may be installed: not older than the one stage 0
/// starts now (`running`: its commit record's version; None: no slot runs,
/// anything goes). Versions are `major << 16 | minor << 8 | patch`, so the
/// integer order is the version order. `allow_older`: a deliberate
/// downgrade (the update channel's own unlock key, `blupdate.py send
/// --allow-older`). Stage 0 does not check versions (it is fixed); the
/// update channel does, before anything is written.
pub const fn version_ok(new: u32, running: Option<u32>, allow_older: bool) -> bool {
    match running {
        Some(v) => allow_older || new >= v,
        None => true,
    }
}

/// Which slot to start: the usable one with the higher sequence number (A
/// on a tie, which an installer never writes). `None`: neither.
pub fn select(a: &SlotState, b: &SlotState) -> Option<Slot> {
    let seq = |s: &SlotState| if s.usable() { Some(s.seq()) } else { None };
    choose(seq(a), seq(b))
}

/// [`select`] on the sequence numbers of the usable slots (stage 0's form).
pub fn choose(a: Option<u32>, b: Option<u32>) -> Option<Slot> {
    match (a, b) {
        (Some(x), Some(y)) => Some(if y > x { Slot::B } else { Slot::A }),
        (Some(_), None) => Some(Slot::A),
        (None, Some(_)) => Some(Slot::B),
        (None, None) => None,
    }
}

/// Where an installer writes a new bootloader: the slot not selected now
/// (the running one stays as the fallback), and the sequence number to give
/// it.
pub fn install_target(a: &SlotState, b: &SlotState) -> (Slot, u32) {
    let next = a.seq().max(b.seq()).saturating_add(1).min(u32::MAX - 1);
    match select(a, b) {
        Some(s) => (s.other(), next),
        None => (Slot::A, next),
    }
}

/// The address range a slot image may cover (for tools).
pub const fn image_range(slot: Slot) -> (u32, u32) {
    (slot.base(), slot.base() + SLOT_SIZE)
}

// The application starts above the record pages.
const _: () = assert!(crate::layout::RECORD_B + crate::layout::PAGE_SIZE == APP_BASE);

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    fn image(slot: Slot, len: usize) -> Vec<u8> {
        let mut img = std::vec![0u8; SLOT_SIZE as usize];
        for (i, b) in img.iter_mut().enumerate() {
            *b = (i * 13 + 5) as u8;
        }
        img[0..4].copy_from_slice(&0x2000_8000u32.to_le_bytes());
        img[4..8].copy_from_slice(&(slot.base() + 0x101).to_le_bytes());
        let h = SlotHeader { link: slot.base(), board: BOARD_ID, version: 0x0001_0000, flags: 0 };
        img[HEADER_OFFSET..HEADER_OFFSET + HEADER_LEN].copy_from_slice(&h.encode());
        img.truncate(SLOT_SIZE as usize);
        img[len..].fill(0xFF);
        img
    }

    fn record(slot: Slot, seq: u32, img: &[u8], len: usize) -> Vec<u8> {
        let mut r = std::vec![0xFFu8; 2048];
        let c = SlotCommit { slot, seq, len: len as u32, crc: crc::crc32(&img[..len]), board: BOARD_ID, version: 0x0001_0000 };
        r[..COMMIT_LEN].copy_from_slice(&c.encode());
        r
    }

    fn st(slot: Slot, rec: &[u8], img: &[u8]) -> SlotState {
        check(slot, rec, img, crc::crc32)
    }

    #[test]
    fn commit_round_trip_and_damage() {
        let c = SlotCommit { slot: Slot::B, seq: 7, len: 4096, crc: 0x1234_5678, board: BOARD_ID, version: 3 };
        let b = c.encode();
        assert_eq!(SlotCommit::parse(&b), Some(c));
        for i in 0..COMMIT_LEN {
            let mut d = b;
            d[i] ^= 0x10;
            assert_eq!(SlotCommit::parse(&d), None, "byte {i}");
        }
        assert_eq!(SlotCommit::parse(&[0xFF; 32]), None);
        let h = SlotHeader { link: 0x0800_2000, board: BOARD_ID, version: 0x0001_0203, flags: 0 };
        assert_eq!(SlotHeader::parse(&h.encode()), Some(h));
    }

    #[test]
    fn valid_slots_and_selection() {
        let (ia, ib) = (image(Slot::A, 6000), image(Slot::B, 7000));
        let (ra, rb) = (record(Slot::A, 1, &ia, 6000), record(Slot::B, 2, &ib, 7000));
        let (a, b) = (st(Slot::A, &ra, &ia), st(Slot::B, &rb, &ib));
        assert!(a.usable() && b.usable(), "{a:?} {b:?}");
        assert_eq!(select(&a, &b), Some(Slot::B));
        assert_eq!(install_target(&a, &b), (Slot::A, 3));
        // Erased record pages: nothing.
        let e = std::vec![0xFFu8; 2048];
        let (ea, eb) = (st(Slot::A, &e, &ia), st(Slot::B, &e, &ib));
        assert_eq!(ea.fault, Some(SlotFault::NoCommit));
        assert_eq!(select(&ea, &eb), None);
        assert_eq!(install_target(&ea, &eb), (Slot::A, 1));
        assert_eq!(select(&a, &eb), Some(Slot::A));
        assert_eq!(install_target(&a, &eb), (Slot::B, 2));
    }

    #[test]
    fn damaged_images_are_refused() {
        let ia = image(Slot::A, 6000);
        let ra = record(Slot::A, 1, &ia, 6000);
        // One flipped byte anywhere in the covered image.
        for at in [0usize, 4, 0x40, 0x5F, 3000, 5999] {
            let mut d = ia.clone();
            d[at] ^= 1;
            assert_eq!(st(Slot::A, &ra, &d).fault, Some(SlotFault::Crc), "at {at}");
        }
        // Half-written image: the tail still erased.
        let mut half = ia.clone();
        half[3000..].fill(0xFF);
        assert_eq!(st(Slot::A, &ra, &half).fault, Some(SlotFault::Crc));
        // An image linked for the other slot, in this slot (with its own valid record).
        let ib = image(Slot::B, 6000);
        let rb_in_a = record(Slot::A, 1, &ib, 6000);
        assert_eq!(st(Slot::A, &rb_in_a, &ib).fault, Some(SlotFault::Header));
        // A record for the other slot.
        let r_other = record(Slot::B, 1, &ia, 6000);
        assert_eq!(st(Slot::A, &r_other, &ia).fault, Some(SlotFault::WrongSlot));
        // Bad vectors: reset handler outside the image, SP outside RAM.
        let mut v = ia.clone();
        v[4..8].copy_from_slice(&(Slot::A.base() + 7001).to_le_bytes());
        let rv = record(Slot::A, 1, &v, 6000);
        assert_eq!(st(Slot::A, &rv, &v).fault, Some(SlotFault::Vectors));
        let mut v = ia.clone();
        v[0..4].copy_from_slice(&0x2001_0008u32.to_le_bytes());
        let rv = record(Slot::A, 1, &v, 6000);
        assert_eq!(st(Slot::A, &rv, &v).fault, Some(SlotFault::Vectors));
    }

    #[test]
    fn trial_and_confirm() {
        let (ia, ib) = (image(Slot::A, 6000), image(Slot::B, 7000));
        let mut ra = record(Slot::A, 1, &ia, 6000);
        let mut rb = record(Slot::B, 2, &ib, 7000);
        // A confirmed; B new: B runs (its first start, a trial).
        ra[REC_TRIAL as usize..][..2].copy_from_slice(&TRIAL_MARK.to_le_bytes());
        ra[REC_CONFIRM as usize..][..2].copy_from_slice(&CONFIRM_MARK.to_le_bytes());
        let a = st(Slot::A, &ra, &ia);
        assert!(a.usable() && a.confirmed);
        assert_eq!(select(&a, &st(Slot::B, &rb, &ib)), Some(Slot::B));
        // B tried, not confirmed (it hung): A again.
        rb[REC_TRIAL as usize] = 0x00;
        rb[REC_TRIAL as usize + 1] = 0xF7; // a half-done trial mark counts
        let b = st(Slot::B, &rb, &ib);
        assert_eq!(b.fault, Some(SlotFault::FailedTrial));
        assert_eq!(select(&a, &b), Some(Slot::A));
        // The next install goes to B again (A runs), with seq 3.
        assert_eq!(install_target(&a, &b), (Slot::B, 3));
        // A half-done confirm mark does not count.
        rb[REC_CONFIRM as usize..][..2].copy_from_slice(&(CONFIRM_MARK | 0x0100).to_le_bytes());
        assert_eq!(st(Slot::B, &rb, &ib).fault, Some(SlotFault::FailedTrial));
        rb[REC_CONFIRM as usize..][..2].copy_from_slice(&CONFIRM_MARK.to_le_bytes());
        assert_eq!(select(&a, &st(Slot::B, &rb, &ib)), Some(Slot::B));
    }

    #[test]
    fn trial_state() {
        let mut r = std::vec![0xFFu8; 0x40];
        assert!(!on_trial(&r), "never started");
        r[REC_TRIAL as usize..][..2].copy_from_slice(&TRIAL_MARK.to_le_bytes());
        assert!(on_trial(&r), "started once, not confirmed");
        r[REC_CONFIRM as usize..][..2].copy_from_slice(&(CONFIRM_MARK & 0xFF0F).to_le_bytes());
        assert!(on_trial(&r), "a half-done confirm mark");
        r[REC_CONFIRM as usize..][..2].copy_from_slice(&CONFIRM_MARK.to_le_bytes());
        assert!(!on_trial(&r));
    }

    #[test]
    fn versions_only_forward_unless_asked() {
        let v = |a: u32, b: u32, c: u32| a << 16 | b << 8 | c;
        assert!(version_ok(v(1, 1, 0), Some(v(1, 0, 0)), false));
        assert!(version_ok(v(1, 0, 0), Some(v(1, 0, 0)), false), "the same again (a failed trial recommitted)");
        assert!(!version_ok(v(1, 0, 0), Some(v(1, 1, 0)), false), "a rollback");
        assert!(!version_ok(v(0, 255, 255), Some(v(1, 0, 0)), false));
        assert!(version_ok(v(1, 0, 0), Some(v(1, 1, 0)), true), "a deliberate downgrade");
        assert!(version_ok(v(0, 1, 0), None, false), "no slot runs");
    }
}

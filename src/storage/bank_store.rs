//! The bank protocol's persisted state (not in C): the pack's claimed
//! address and its copy of the bank's system block (`bank::node::Persisted`,
//! `bank/DESIGN.md` "Configuration replication").
//!
//! **Where:** two slots in the EEPROM, the unused tails of history slots 5
//! and 6 ([`SLOT_ADDRS`]; `history`: bytes 80..128 of each 128-byte slot
//! are OpenSeplos's, slots 0-4 are taken). Each record fits one 128-byte
//! EEPROM page, so it is written in one page write.
//! **Format** ([`RECORD_LEN`] bytes): "BK", version 1, the address (0 =
//! none), a sequence number (u32 LE), the block (system id u32, epoch u32,
//! 13 fields u16, all LE), and a CRC-32 (IEEE, `bank::sysconfig::crc32`)
//! over the 42 bytes before it.
//! **Atomic:** a save goes to the slot that does not hold the newest valid
//! record, with the next sequence number. A write cut short fails its CRC
//! and the other slot stays the newest; a start reads both and takes the
//! valid one with the higher sequence number.
//!
//! `main` reads the slots at start-up, before the CAN task starts, only in
//! bank mode (`persist_task::bank_at_boot`); the CAN task asks for a save
//! ([`request_save`]) when the node claims an address or its block
//! changes, and the persist task (owner of the EEPROM bus) writes it.

use crate::bank::sysconfig::{crc32, SystemBlock, FIELDS};
use crate::shared::Shared;
use core::sync::atomic::{AtomicBool, Ordering};

/// The EEPROM addresses of the two slots: the tails of history slots 5 and 6.
pub const SLOT_ADDRS: [u16; 2] = [5 * 128 + 80, 6 * 128 + 80];
pub const RECORD_LEN: usize = 46;
/// 2 since the system block's 13th field (the limiter current).
const VERSION: u8 = 2;
const CRC_AT: usize = RECORD_LEN - 4;
const _: () = assert!(RECORD_LEN <= 48 && 8 + 8 + 2 * FIELDS == CRC_AT);

/// What a slot holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    pub seq: u32,
    pub address: Option<u8>,
    pub block: SystemBlock,
}

impl Record {
    pub fn encode(&self) -> [u8; RECORD_LEN] {
        let mut r = [0u8; RECORD_LEN];
        r[..3].copy_from_slice(&[b'B', b'K', VERSION]);
        r[3] = self.address.unwrap_or(0);
        r[4..8].copy_from_slice(&self.seq.to_le_bytes());
        r[8..12].copy_from_slice(&self.block.system_id.to_le_bytes());
        r[12..16].copy_from_slice(&self.block.epoch.to_le_bytes());
        for (i, f) in self.block.fields.iter().enumerate() {
            r[16 + 2 * i..18 + 2 * i].copy_from_slice(&f.to_le_bytes());
        }
        let c = crc32(&r[..CRC_AT]);
        r[CRC_AT..].copy_from_slice(&c.to_le_bytes());
        r
    }

    /// None for an erased or torn slot, another version, a bad CRC, an
    /// address outside 1-16, or a block the protocol would not accept.
    pub fn decode(r: &[u8; RECORD_LEN]) -> Option<Record> {
        let le32 = |i: usize| u32::from_le_bytes([r[i], r[i + 1], r[i + 2], r[i + 3]]);
        if r[..3] != [b'B', b'K', VERSION] || le32(CRC_AT) != crc32(&r[..CRC_AT]) {
            return None;
        }
        let address = match r[3] {
            0 => None,
            a if (crate::bank::ADDR_MIN..=crate::bank::ADDR_MAX).contains(&a) => Some(a),
            _ => return None,
        };
        let mut block = SystemBlock { system_id: le32(8), epoch: le32(12), fields: [0; FIELDS] };
        for (i, f) in block.fields.iter_mut().enumerate() {
            *f = u16::from_le_bytes([r[16 + 2 * i], r[17 + 2 * i]]);
        }
        block.valid().then_some(Record { seq: le32(4), address, block })
    }
}

/// The newest of the two slots' records, and the slot index the next save
/// goes to (the other one; slot 0 when neither is valid).
pub fn newest(slots: [Option<Record>; 2]) -> (Option<Record>, usize) {
    match crate::storage::copies::newest(slots.map(|r| r.map(|r| r.seq))) {
        Some(k) => (slots[k], 1 - k),
        None => (None, 0),
    }
}

/// The record to save next, and where (set by [`request_save`], taken by
/// the persist task).
pub struct Pending {
    pub record: Record,
    pub slot: usize,
}

/// What the persist task writes next; the slot and sequence number of the
/// last save, so the next goes to the other slot.
struct Store {
    pending: Option<Pending>,
    /// Taken by the persist task, not known written yet ([`saved`]).
    writing: Option<Pending>,
    next_slot: usize,
    seq: u32,
}

static STORE: Shared<Store> = Shared::new(Store { pending: None, writing: None, next_slot: 0, seq: 0 });
/// A save is pending (`STORE.pending`).
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);

/// Where the start-up read left off: the newest record's sequence number
/// and the slot for the next save.
pub fn loaded(newest: Option<Record>, next_slot: usize) {
    STORE.with(|s| {
        s.seq = newest.map_or(0, |r| r.seq);
        s.next_slot = next_slot;
    });
}

/// Save this address and block (the CAN task, on a claim or a new block).
/// A save not written yet is replaced: only the latest state matters.
pub fn request_save(address: Option<u8>, block: SystemBlock) {
    STORE.with(|s| {
        let pending_seq = s.pending.as_ref().map(|p| p.record.seq);
        let seq = pending_seq.unwrap_or(s.seq.wrapping_add(1));
        let slot = s.pending.as_ref().map_or(s.next_slot, |p| p.slot);
        s.pending = Some(Pending { record: Record { seq, address, block }, slot });
    });
    SAVE_REQ.store(true, Ordering::Release);
}

/// The pending save, for the persist task: (EEPROM address, bytes). The
/// sequence number and the slot move on only when the write succeeded
/// ([`saved`]): after a failed write the next save went to the slot that
/// held the newest good record, and a power cut during it left only the
/// older one (or none).
pub fn take_save() -> Option<(u16, [u8; RECORD_LEN])> {
    STORE.with(|s| {
        let p = s.pending.take()?;
        let out = (SLOT_ADDRS[p.slot], p.record.encode());
        s.writing = Some(p);
        Some(out)
    })
}

/// The persist task's write of [`take_save`]'s record: done (`ok`), or it
/// failed and is tried again with the next pass, unless a newer save came.
pub fn saved(ok: bool) {
    let retry = STORE.with(|s| {
        let Some(w) = s.writing.take() else { return false };
        if ok {
            s.seq = w.record.seq;
            s.next_slot = 1 - w.slot;
            // A save requested while this one was written numbered itself
            // from the old state: after this one.
            if let Some(p) = s.pending.as_mut() {
                p.record.seq = s.seq.wrapping_add(1);
                p.slot = s.next_slot;
            }
            false
        } else if s.pending.is_none() {
            s.pending = Some(w);
            true
        } else {
            false
        }
    });
    if retry {
        SAVE_REQ.store(true, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(seq: u32, addr: Option<u8>) -> Record {
        let mut block = SystemBlock::defaults(0x1234_5678);
        block.epoch = 7;
        Record { seq, address: addr, block }
    }

    #[test]
    fn round_trip_and_rejects() {
        for r in [rec(1, Some(3)), rec(u32::MAX, None), rec(0, Some(16))] {
            assert_eq!(Record::decode(&r.encode()), Some(r));
        }
        assert_eq!(Record::decode(&[0xFF; RECORD_LEN]), None, "erased");
        let mut torn = rec(5, Some(2)).encode();
        torn[20] ^= 0x40;
        assert_eq!(Record::decode(&torn), None, "a torn write fails its CRC");
        let mut bad = rec(5, None);
        bad.block.fields[3] = 9999; // absorption out of bounds
        assert_eq!(Record::decode(&bad.encode()), None);
        let mut b = rec(5, None).encode();
        b[3] = 17;
        let c = crc32(&b[..CRC_AT]);
        b[CRC_AT..].copy_from_slice(&c.to_le_bytes());
        assert_eq!(Record::decode(&b), None, "address 17");
    }

    #[test]
    fn the_newest_slot_wins_and_the_next_save_goes_to_the_other() {
        let (a, b) = (rec(4, Some(1)), rec(5, Some(2)));
        assert_eq!(newest([Some(a), Some(b)]), (Some(b), 0));
        assert_eq!(newest([Some(b), Some(a)]), (Some(b), 1));
        assert_eq!(newest([None, Some(a)]), (Some(a), 0));
        assert_eq!(newest([Some(a), None]), (Some(a), 1));
        assert_eq!(newest([None, None]), (None, 0));
        // Across the wrap.
        let (x, y) = (rec(u32::MAX, None), rec(0, None));
        assert_eq!(newest([Some(x), Some(y)]).0, Some(y));
    }

    #[test]
    fn saves_alternate_slots_and_a_torn_one_keeps_the_last() {
        let mut eeprom = [[0xFFu8; RECORD_LEN]; 2];
        loaded(None, 0);
        let mut block = SystemBlock::defaults(9);
        for i in 0..5u8 {
            block.epoch = i as u32;
            request_save(Some(1 + i), block);
            request_save(Some(2 + i), block); // replaces the pending one
            let (addr, bytes) = take_save().unwrap();
            let slot = SLOT_ADDRS.iter().position(|a| *a == addr).unwrap();
            assert_eq!(slot, i as usize % 2);
            eeprom[slot] = bytes;
            saved(true);
            let read = newest(eeprom.map(|b| Record::decode(&b)));
            assert_eq!(read.0.map(|r| (r.address, r.block.epoch)), Some((Some(2 + i), i as u32)));
        }
        assert!(take_save().is_none());
        // A save cut short: the slot it went to fails, the other is the last good one.
        request_save(Some(9), block);
        let (addr, mut bytes) = take_save().unwrap();
        bytes[30] ^= 1;
        let slot = SLOT_ADDRS.iter().position(|a| *a == addr).unwrap();
        eeprom[slot] = bytes;
        saved(true);
        assert_eq!(newest(eeprom.map(|b| Record::decode(&b))).0.map(|r| r.address), Some(Some(6)));
        // (In this test: STORE is global, so one test for all of it.)
        // A failed write does not move the slot or the sequence on, and is
        // tried again; a save requested during a write goes after it.
        loaded(Some(rec(4, Some(1))), 1);
        request_save(Some(2), SystemBlock::defaults(1));
        let (addr, _) = take_save().unwrap();
        assert_eq!(addr, SLOT_ADDRS[1]);
        saved(false);
        assert!(SAVE_REQ.swap(false, Ordering::AcqRel), "retried");
        let (addr, bytes) = take_save().unwrap();
        assert_eq!((addr, Record::decode(&bytes).unwrap().seq), (SLOT_ADDRS[1], 5), "same slot, same seq");
        request_save(Some(3), SystemBlock::defaults(1));
        saved(true);
        let (addr, bytes) = take_save().unwrap();
        assert_eq!((addr, Record::decode(&bytes).unwrap().seq), (SLOT_ADDRS[0], 6), "after the written one");
        saved(true);
        assert!(take_save().is_none());
        SAVE_REQ.store(false, Ordering::Release);
    }
}

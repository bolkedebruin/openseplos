//! Two copies of a small EEPROM record (not in C; `src/IMPROVEMENTS.md` 30).
//!
//! The settings (`storage::settings`), the SOC learning's record
//! (`soc::learn`), the SOH record (`soc::soh`), the balancing record
//! (`outputs::balance_learn`) and the charge limit's record (`charge::ccl`)
//! are each kept twice, in different
//! EEPROM pages (the map: `storage::history`). Each copy carries a
//! **trailer**: a sequence number (u32 LE) and a CRC-32 (IEEE) of every byte
//! before the CRC ([`seal`]). A save goes to the copy that does not hold
//! the record in use, with the next sequence number ([`copy_of`]: copy
//! `seq & 1`); a start reads both and takes the valid one with the higher
//! sequence number, wrapping ([`load`]). A save cut short by a power cut
//! fails its CRC, and the other copy, one save older, is used.
//!
//! **The records before the second copy** (one copy at copy 0's address,
//! without a trailer, or with zeros where it is now): [`load`] takes copy 0
//! by the record's own check when neither copy is valid, and asks for the
//! other copy to be written ([`Loaded::copy_needed`]); the old record is not
//! written over until a copy with a trailer exists. The bank record
//! (`bank_store`) has had two copies from the start, in its own format; it
//! shares [`newest`].

use crate::bank::sysconfig::crc32;

/// The trailer: the sequence number, then the CRC-32.
pub const TRAILER: usize = 8;
/// The free tail of a history slot (bytes 80..128 of a 128-byte EEPROM
/// page, `storage::history`): a record longer than this is written in
/// pieces of this size, one page write each.
pub const TAIL: usize = 48;

/// Write the trailer into the last [`TRAILER`] bytes of `b`.
pub fn seal(b: &mut [u8], seq: u32) {
    let n = b.len();
    b[n - TRAILER..n - 4].copy_from_slice(&seq.to_le_bytes());
    let c = crc32(&b[..n - 4]);
    b[n - 4..].copy_from_slice(&c.to_le_bytes());
}

/// The sequence number of `b` sealed by [`seal`]; None when the CRC fails
/// (erased, torn, never sealed).
pub fn seq_of(b: &[u8]) -> Option<u32> {
    let n = b.len();
    let le = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    (le(n - 4) == crc32(&b[..n - 4])).then(|| le(n - TRAILER))
}

/// `rec` followed by a trailer: a copy of `M` = `rec.len()` + [`TRAILER`]
/// bytes.
pub fn sealed<const M: usize>(rec: &[u8], seq: u32) -> [u8; M] {
    let mut b = [0u8; M];
    b[..M - TRAILER].copy_from_slice(rec);
    seal(&mut b, seq);
    b
}

/// The newer of the two copies by their sequence numbers (None: not
/// valid); wrapping (a sequence number never gets near 2^31 saves); a tie:
/// copy 0.
pub fn newest(seqs: [Option<u32>; 2]) -> Option<usize> {
    match seqs {
        [Some(a), Some(b)] => Some(((b.wrapping_sub(a) as i32) > 0) as usize),
        [Some(_), None] => Some(0),
        [None, Some(_)] => Some(1),
        [None, None] => None,
    }
}

/// The copy a save with this sequence number goes to.
pub const fn copy_of(seq: u32) -> usize {
    (seq & 1) as usize
}

/// What the start-up read found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Loaded {
    /// The copy holding the record to use; None: neither (the defaults).
    pub copy: Option<usize>,
    /// The sequence number of the next save: its copy ([`copy_of`]) is
    /// never the one in use.
    pub next_seq: u32,
    /// Only one copy holds the record (the other torn, or never written: a
    /// record from before the second copy): write the other.
    pub copy_needed: bool,
}

/// The copy to use of `copies`, read at start-up. `end`: where the trailer
/// ends in a copy (it is `copy[end - 8..end]`); `ok`: the record's own
/// checks (version, check byte, bounds). A copy is valid when its trailer's
/// CRC and `ok` hold. With neither valid, copy 0 when `ok` holds for it: a
/// record written before the second copy (see the module).
pub fn load<const N: usize>(copies: &[[u8; N]; 2], end: usize, ok: impl Fn(&[u8; N]) -> bool) -> Loaded {
    let seqs = [0, 1].map(|k| seq_of(&copies[k][..end]).filter(|_| ok(&copies[k])));
    match newest(seqs) {
        Some(k) => {
            let mut next_seq = seqs[k].unwrap_or(0).wrapping_add(1);
            if copy_of(next_seq) == k {
                next_seq = next_seq.wrapping_add(1);
            }
            Loaded { copy: Some(k), next_seq, copy_needed: seqs[1 - k].is_none() }
        }
        None if ok(&copies[0]) => Loaded { copy: Some(0), next_seq: 1, copy_needed: true },
        None => Loaded { copy: None, next_seq: 1, copy_needed: false },
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A record for the tests: "TR", a value, a check byte (as the old
    /// single-copy records), then the trailer.
    fn rec(v: u8) -> [u8; 4] {
        [b'T', b'R', v, crate::storage::check_byte(&[b'T', b'R', v])]
    }
    fn ok(b: &[u8; 12]) -> bool {
        b[..2] == [b'T', b'R'] && b[3] == crate::storage::check_byte(&b[..3])
    }

    #[test]
    fn seal_and_seq() {
        let b: [u8; 12] = sealed(&rec(7), 0xDEAD_BEEF);
        assert_eq!(seq_of(&b), Some(0xDEAD_BEEF));
        assert_eq!(seq_of(&[0xFF; 12]), None);
        for i in 0..12 {
            let mut t = b;
            t[i] ^= 0x10;
            assert_eq!(seq_of(&t), None, "byte {i}");
        }
    }

    #[test]
    fn newest_wraps() {
        assert_eq!(newest([Some(4), Some(5)]), Some(1));
        assert_eq!(newest([Some(5), Some(4)]), Some(0));
        assert_eq!(newest([Some(u32::MAX), Some(0)]), Some(1));
        assert_eq!(newest([Some(0), Some(u32::MAX)]), Some(0));
        assert_eq!(newest([Some(3), Some(3)]), Some(0));
        assert_eq!(newest([None, Some(3)]), Some(1));
        assert_eq!(newest([None, None]), None);
    }

    /// Saves alternate, a save never goes to the copy in use, and a save
    /// cut short at any byte leaves the copy before it.
    #[test]
    fn saves_alternate_and_a_torn_save_keeps_the_last() {
        let mut e = [[0xFFu8; 12]; 2];
        let mut l = load(&e, 12, ok);
        assert_eq!(l, Loaded { copy: None, next_seq: 1, copy_needed: false });
        for v in 0..6u8 {
            let k = copy_of(l.next_seq);
            assert_ne!(Some(k), l.copy);
            let new: [u8; 12] = sealed(&rec(v), l.next_seq);
            // Torn at every byte: the copy in use stays.
            for cut in 0..12 {
                let mut t = e;
                t[k][..cut].copy_from_slice(&new[..cut]);
                let lt = load(&t, 12, ok);
                if v > 0 {
                    assert_eq!(t[lt.copy.unwrap()][2], v - 1, "torn at {cut}");
                    assert_eq!(lt.next_seq, l.next_seq, "the same copy again");
                }
            }
            e[k] = new;
            l = load(&e, 12, ok);
            assert_eq!((l.copy, e[k][2]), (Some(k), v));
            assert_eq!(l.copy_needed, v == 0);
        }
    }

    #[test]
    fn sequence_wrap() {
        let mut e = [sealed::<12>(&rec(1), u32::MAX - 1), sealed::<12>(&rec(2), u32::MAX)];
        let l = load(&e, 12, ok);
        assert_eq!((l.copy, l.next_seq), (Some(1), 0));
        e[0] = sealed(&rec(3), 0);
        let l = load(&e, 12, ok);
        assert_eq!((l.copy, l.next_seq), (Some(0), 1));
        e[1] = sealed(&rec(4), 1);
        assert_eq!(e[load(&e, 12, ok).copy.unwrap()][2], 4);
    }

    /// A copy in the wrong place (the same parity as the newest) does not
    /// make the next save go over the newest.
    #[test]
    fn the_next_save_never_goes_over_the_newest() {
        for (a, b) in [(2, 4), (4, 2), (3, 5), (5, 3), (6, 6), (7, 7)] {
            let e = [sealed::<12>(&rec(0), a), sealed::<12>(&rec(1), b)];
            let l = load(&e, 12, ok);
            assert_ne!(Some(copy_of(l.next_seq)), l.copy, "{a} {b}");
        }
    }

    /// A record from before the second copy: copy 0 by its own check, the
    /// next save to copy 1; both invalid: the defaults.
    #[test]
    fn single_copy_record_and_none() {
        let mut old = [0xFFu8; 12];
        old[..4].copy_from_slice(&rec(9));
        let e = [old, [0xFF; 12]];
        assert_eq!(load(&e, 12, ok), Loaded { copy: Some(0), next_seq: 1, copy_needed: true });
        // Copy 1 written from it: copy 1 from then on, the old one next.
        let e = [old, sealed(&rec(9), 1)];
        assert_eq!(load(&e, 12, ok), Loaded { copy: Some(1), next_seq: 2, copy_needed: true });
        // An old record in copy 1's place counts for nothing.
        let e = [[0xFF; 12], old];
        assert_eq!(load(&e, 12, ok).copy, None);
        let mut bad = old;
        bad[2] ^= 1;
        assert_eq!(load(&[bad, [0; 12]], 12, ok).copy, None);
    }
}

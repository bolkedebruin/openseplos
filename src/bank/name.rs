//! The pack's identity: a 64-bit NAME (J1939's term) from the MCU's 96-bit
//! unique ID (0x1FFFF7E8) and the calibration-page serial. The serial is
//! mixed in because the UID's uniqueness on the clone MCU is unverified
//! (`TODO.md`, test plan layer 0). The lower NAME ranks better.
//!
//! Where the bits go: bits 0..7 are the tag in every ID; bits 8..15 the
//! aux byte of a claim and a heartbeat (so contenders for one address differ
//! in 16 ID bits), bits 8..12 also in the aux byte of a status page and a
//! block frame; bits 16..63 the rank in every heartbeat. Tag and bits 8..12
//! are the 13-bit identity that keeps the table's entries apart
//! (`ident`).

use super::ADDR_COUNT;

pub type Name = u64;

/// splitmix64's finalizer: every input bit reaches every output bit.
const fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// The NAME of a pack: FNV-1a over the UID, a separator and the serial,
/// then mixed. Never 0 or all ones (kept free as markers).
pub fn name_from(uid: &[u8; 12], serial: &[u8]) -> Name {
    let mut h: u64 = 0xCBF2_9CE4_8422_2325;
    let mut feed = |b: u8| {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01B3);
    };
    for &b in uid {
        feed(b);
    }
    feed(0xFF);
    for &b in serial {
        feed(b);
    }
    let n = mix(h);
    if n == 0 || n == u64::MAX {
        0x5A5A_5A5A_5A5A_5A5A
    } else {
        n
    }
}

/// NAME bits 0..7: the tag in every private ID.
pub const fn tag(n: Name) -> u8 {
    n as u8
}

/// NAME bits 8..15: the aux byte of a claim.
pub const fn claim_aux(n: Name) -> u8 {
    (n >> 8) as u8
}

/// NAME bits 0..7 and 8..12: the identity a heartbeat, a status page and a
/// block frame carry (tag, and aux bits).
pub const fn ident(n: Name) -> u16 {
    (n & 0x1FFF) as u16
}

/// The identity from a frame's tag and its 5 aux bits.
pub const fn ident_of(tag: u8, bits8_12: u8) -> u16 {
    tag as u16 | ((bits8_12 & 0x1F) as u16) << 8
}

/// NAME bits 16..63: the rank part a heartbeat carries.
pub const fn rank_bits(n: Name) -> u64 {
    n >> 16
}

/// The address a fresh pack (none persisted) tries first: spread by NAME
/// over `ADDR_MIN..=addrs` (the link's addresses, at most `ADDR_COUNT`).
pub const fn default_preferred(n: Name, addrs: u8) -> u8 {
    let addrs = if addrs == 0 || addrs as usize > ADDR_COUNT { ADDR_COUNT as u64 } else { addrs as u64 };
    super::ADDR_MIN + (mix(n) % addrs) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_name_depends_on_the_uid_and_the_serial() {
        let uid = [1u8; 12];
        let a = name_from(&uid, b"SP05B2401010042");
        assert_ne!(a, name_from(&uid, b"SP05B2401010043"));
        let mut uid2 = uid;
        uid2[11] ^= 1;
        assert_ne!(a, name_from(&uid2, b"SP05B2401010042"));
        // Stable: the same inputs give the same NAME.
        assert_eq!(a, name_from(&uid, b"SP05B2401010042"));
    }

    #[test]
    fn blank_uids_still_differ_by_serial() {
        let blank = [0xFFu8; 12];
        assert_ne!(name_from(&blank, b"A"), name_from(&blank, b"B"));
        assert_ne!(name_from(&blank, b""), 0);
    }

    #[test]
    fn default_preferred_is_an_address() {
        for i in 0..1000u64 {
            let p = default_preferred(mix(i), 16);
            assert!((super::super::ADDR_MIN..=super::super::ADDR_MAX).contains(&p));
            assert!((1..=4).contains(&default_preferred(mix(i), 4)));
        }
    }
}

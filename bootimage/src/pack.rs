//! The pack config log: the update address the bootloader answers in its
//! boot window. An append-only log of 4-byte entries in a slot's record
//! page ([`crate::slot::REC_PACK_LOG`] to the page's end), written by the
//! application (when its bank address changes) and by the installer (the
//! current value, first entry of a newly written slot). The bootloader
//! reads its own slot's page; the last valid entry wins.
//!
//! Entry: `[0x5A, addr, !addr, crc8]`, crc8 = CRC-8/SMBUS (poly 0x07,
//! init 0) of the first three bytes; programmed as two half-words, so a
//! cut leaves an entry that does not check (with the second half-word
//! still erased, `!addr` 0xFF needs addr 0, whose CRC is 0x50, not 0xFF). Address 0 =
//! standalone (answers UpdateBMS's RFL, whose ADR field is 0); 1-253 = the
//! pack's bank address (answers only an RFL whose ADR field is that
//! address); [`NO_ADDRESS`] = in a bank without an address yet (the window
//! answers no RFL; download mode the application asked for still answers
//! ADR 0). No entry = standalone.

pub const ENTRY_LEN: usize = 4;
pub const TAG: u8 = 0x5A;
pub const STANDALONE: u8 = 0;
/// In a bank, no address claimed: no RFL matches in the boot window.
pub const NO_ADDRESS: u8 = 0xFE;

/// CRC-8/SMBUS (poly 0x07, init 0, no reflection, no final XOR).
pub fn crc8(data: &[u8]) -> u8 {
    let mut c = 0u8;
    for &b in data {
        c ^= b;
        for _ in 0..8 {
            c = if c & 0x80 != 0 { (c << 1) ^ 0x07 } else { c << 1 };
        }
    }
    c
}

pub fn encode(addr: u8) -> [u8; ENTRY_LEN] {
    let e = [TAG, addr, !addr];
    [e[0], e[1], e[2], crc8(&e)]
}

pub fn decode(e: &[u8]) -> Option<u8> {
    match e {
        [TAG, a, na, c, ..] if a ^ na == 0xFF && *a != 0xFF && crc8(&[TAG, *a, *na]) == *c => Some(*a),
        _ => None,
    }
}

/// What the log holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LogState {
    /// The last valid entry's address (`None`: no entry, standalone).
    pub addr: Option<u8>,
    /// Offset (in the log) where the next entry goes; `None`: full.
    pub next: Option<usize>,
}

impl LogState {
    pub fn address(&self) -> u8 {
        self.addr.unwrap_or(STANDALONE)
    }
}

/// Scan a log (the bytes from [`crate::slot::REC_PACK_LOG`] to the page end).
/// Invalid entries (a half-done write) are skipped; the first erased entry
/// ends the log.
pub fn scan(log: &[u8]) -> LogState {
    let mut st = LogState { addr: None, next: None };
    for (k, e) in log.as_chunks::<ENTRY_LEN>().0.iter().enumerate() {
        if *e == [0xFF; ENTRY_LEN] {
            st.next = Some(k * ENTRY_LEN);
            break;
        }
        if let Some(a) = decode(e) {
            st.addr = Some(a);
        }
    }
    st
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn log_scan() {
        let mut log = [0xFFu8; 64];
        assert_eq!(scan(&log), LogState { addr: None, next: Some(0) });
        assert_eq!(scan(&log).address(), STANDALONE);
        log[0..4].copy_from_slice(&encode(3));
        log[4..8].copy_from_slice(&encode(0));
        assert_eq!(scan(&log), LogState { addr: Some(0), next: Some(8) });
        // A half-done entry (only the first half-word): skipped, its place used.
        log[8..10].copy_from_slice(&encode(7)[..2]);
        assert_eq!(scan(&log), LogState { addr: Some(0), next: None.or(Some(12)) });
        log[12..16].copy_from_slice(&encode(9));
        assert_eq!(scan(&log).addr, Some(9));
        // Full log.
        let full: [u8; 16] = core::array::from_fn(|i| encode(5)[i % 4]);
        assert_eq!(scan(&full), LogState { addr: Some(5), next: None });
        // Address 0 with an erased second half-word is not an entry.
        assert_eq!(decode(&[TAG, 0, 0xFF, 0xFF]), None);
        // CRC-8/SMBUS check value, and every single-bit error refused.
        assert_eq!(crc8(b"123456789"), 0xF4);
        for a in [0u8, 1, 5, 16, NO_ADDRESS] {
            let e = encode(a);
            assert_eq!(decode(&e), Some(a));
            for bit in 0..32 {
                let mut d = e;
                d[bit / 8] ^= 1 << (bit % 8);
                assert_eq!(decode(&d), None, "addr {a} bit {bit}");
            }
        }
    }
}

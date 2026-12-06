//! CRC-32 (IEEE 802.3, reflected 0xEDB88320, init and final XOR 0xFFFFFFFF):
//! Python's `zlib.crc32`, the CRC `tools/mkimage.py` prints.
//!
//! Two implementations with the same result: [`crc32`] bit by bit (small,
//! for stage 0 and records) and [`Table`] (256 entries, for the
//! application's 200 KB at every start).

const POLY: u32 = 0xEDB8_8320;

/// Continue a CRC over `data` from `state` (start from `!0`, finish with `!state`).
pub fn update(mut state: u32, data: &[u8]) -> u32 {
    for &b in data {
        state ^= b as u32;
        for _ in 0..8 {
            let mask = (state & 1).wrapping_neg();
            state = (state >> 1) ^ (POLY & mask);
        }
    }
    state
}

/// CRC-32 of `data`.
pub fn crc32(data: &[u8]) -> u32 {
    !update(!0, data)
}

/// Half-byte table (64 bytes of flash): about half the speed of [`Table`]
/// without its kilobyte (the bootloader's RAM is the Seplos bootloader's
/// 6.5 KB).
const NIBBLE: [u32; 16] = {
    let mut t = [0u32; 16];
    let mut i = 0;
    while i < 16 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 4 {
            c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
};

pub fn update_nibble(mut state: u32, data: &[u8]) -> u32 {
    for &b in data {
        state ^= b as u32;
        state = NIBBLE[(state & 0xF) as usize] ^ (state >> 4);
        state = NIBBLE[(state & 0xF) as usize] ^ (state >> 4);
    }
    state
}

pub fn crc32_nibble(data: &[u8]) -> u32 {
    !update_nibble(!0, data)
}

/// The byte-wise table.
pub struct Table(pub [u32; 256]);

impl Table {
    pub const fn new() -> Table {
        let mut t = [0u32; 256];
        let mut i = 0;
        while i < 256 {
            let mut c = i as u32;
            let mut k = 0;
            while k < 8 {
                c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
                k += 1;
            }
            t[i] = c;
            i += 1;
        }
        Table(t)
    }

    /// Fill an existing table (in RAM, without a 1 KB constant in flash).
    pub fn fill(&mut self) {
        *self = Table::new();
    }

    pub fn update(&self, mut state: u32, data: &[u8]) -> u32 {
        for &b in data {
            state = self.0[((state ^ b as u32) & 0xFF) as usize] ^ (state >> 8);
        }
        state
    }

    pub fn crc32(&self, data: &[u8]) -> u32 {
        !self.update(!0, data)
    }
}

impl Default for Table {
    fn default() -> Self {
        Table::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_values() {
        assert_eq!(crc32(b""), 0);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(&[0xFF; 4]), 0xFFFF_FFFF);
        let t = Table::new();
        assert_eq!(t.crc32(b"123456789"), 0xCBF4_3926);
        let data: [u8; 300] = core::array::from_fn(|i| (i * 7 + 3) as u8);
        assert_eq!(t.crc32(&data), crc32(&data));
        assert_eq!(crc32_nibble(&data), crc32(&data));
        assert_eq!(crc32_nibble(b"123456789"), 0xCBF4_3926);
        // Split updates give the same result.
        assert_eq!(!t.update(update(!0, &data[..100]), &data[100..]), crc32(&data));
    }
}

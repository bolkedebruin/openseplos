/// Primary config block: bms_config_t (56 data words + 1 checksum = 228 bytes)
pub const PRIMARY_CONFIG_ADDR: u32 = bootimage::layout::CONFIG;
pub const PRIMARY_CONFIG_WORDS: usize = 57; // 56 data + 1 checksum
pub const PRIMARY_DATA_WORDS: usize = 56;

/// Secondary config block (37 words: 36 data + 1 checksum = 148 bytes)
pub const SECONDARY_CONFIG_ADDR: u32 = 0x0803_F000;
pub const SECONDARY_CONFIG_WORDS: usize = 37;
pub const SECONDARY_DATA_WORDS: usize = 36;

/// Compute flash config checksum over a slice of u32 words.
/// Formula: `(!sum).wrapping_sub(1)` — ones' complement negation minus 1.
/// This matches the original firmware's `flash_checksum_calculate`.
pub fn compute_checksum(words: &[u32]) -> u32 {
    let sum: u32 = words.iter().copied().fold(0u32, |acc, w| acc.wrapping_add(w));
    (!sum).wrapping_sub(1)
}

/// Verify that the last word matches the checksum of all preceding words.
pub fn verify_checksum(words: &[u32]) -> bool {
    if words.len() < 2 {
        return false;
    }
    let (data, tail) = words.split_at(words.len() - 1);
    compute_checksum(data) == tail[0]
}

/// Verify a primary config block (57 words).
pub fn verify_primary_config(words: &[u32; PRIMARY_CONFIG_WORDS]) -> bool {
    verify_checksum(words)
}

/// Verify a secondary config block (37 words).
pub fn verify_secondary_config(words: &[u32; SECONDARY_CONFIG_WORDS]) -> bool {
    verify_checksum(words)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_checksum_known() {
        let data = [0x11111111u32; 36];
        let checksum = compute_checksum(&data);
        // sum = 0x11111111 * 36 = 0x66666664 (wrapping u32)
        // !0x66666664 = 0x9999999B, then - 1 = 0x9999999A
        assert_eq!(checksum, 0x9999999A);
    }

    #[test]
    fn test_checksum_roundtrip_secondary() {
        let data = [0xDEADBEEFu32; SECONDARY_DATA_WORDS];
        let checksum = compute_checksum(&data);
        let mut words = [0u32; SECONDARY_CONFIG_WORDS];
        words[..SECONDARY_DATA_WORDS].copy_from_slice(&data);
        words[SECONDARY_DATA_WORDS] = checksum;
        assert!(verify_secondary_config(&words));
    }

    #[test]
    fn test_checksum_roundtrip_primary() {
        let data = [0xCAFEBABEu32; PRIMARY_DATA_WORDS];
        let checksum = compute_checksum(&data);
        let mut words = [0u32; PRIMARY_CONFIG_WORDS];
        words[..PRIMARY_DATA_WORDS].copy_from_slice(&data);
        words[PRIMARY_DATA_WORDS] = checksum;
        assert!(verify_primary_config(&words));
    }

    #[test]
    fn test_checksum_mismatch() {
        let mut words = [0u32; SECONDARY_CONFIG_WORDS];
        words[SECONDARY_DATA_WORDS] = 0xDEAD; // wrong checksum
        assert!(!verify_secondary_config(&words));
    }

    #[test]
    fn test_checksum_matches_emulator() {
        // Cross-validate with the Python emulator's build_flash_config output.
        // An all-zero primary config should have checksum = (!0).wrapping_sub(1) = 0xFFFFFFFE
        let data = [0u32; PRIMARY_DATA_WORDS];
        assert_eq!(compute_checksum(&data), 0xFFFF_FFFE);
    }

    /// The development pack's page (`testdata/pack_config_page.bin`) passes; one flipped
    /// bit does not (then `main` uses the C factory defaults).
    #[test]
    fn real_pack_page() {
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let mut words = [0u32; PRIMARY_CONFIG_WORDS];
        for (i, w) in words.iter_mut().enumerate() {
            let o = 4 * i;
            *w = u32::from_le_bytes(flash[o..o + 4].try_into().unwrap());
        }
        assert!(verify_primary_config(&words));
        words[3] ^= 0x10;
        assert!(!verify_primary_config(&words));
    }
}

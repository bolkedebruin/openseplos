//! Secondary config block: 37 words (148 bytes) at flash `0x0803F000`.
//!
//! Loaded at boot by the C firmware's `0x0800A5D0` (called from
//! `flash_config_verify_and_restore`, 0x08010E84) into RAM `0x2000323C`:
//! copy 0x25 words from flash, verify `flash_checksum_calculate` over the
//! first 0x24 words against word 0x24 (byte 0x90), and on mismatch restore
//! the built-in defaults from `0x0801E540` (then rewrite flash).
//!
//! Bytes `0x28..0x8E` (0x33 words) are the product identity that Modbus
//! FC04/FC10 `0x1700` reads and writes via `modbus_read_registers_le`
//! (0x08011F1A): manufacturer, model and serial number as raw ASCII. The
//! Seplos PC tool reads this block first when it scans for a BMS.

use crate::config::flash::{compute_checksum, SECONDARY_CONFIG_WORDS, SECONDARY_DATA_WORDS};

pub const SECONDARY_BYTES: usize = SECONDARY_CONFIG_WORDS * 4; // 148

/// +0x00: sixteen u16 cell voltage gains (x / 5000), C 0x0800C650.
pub const CELL_GAINS: usize = 0x00;
/// +0x20: i16 current offset, raw gauge counts (Modbus 0x150D), C 0x080119EC.
pub const CURRENT_OFFSET: usize = 0x20;
/// +0x22: u16 current gain (x / [`crate::board::CURRENT_DIVISOR`], Modbus 0x150E).
pub const CURRENT_GAIN: usize = 0x22;
/// +0x24: i16 0 and +0x26: u16 10000 in the defaults; use not traced.
pub const UNTRACED_24: usize = 0x24;
/// Byte offset of the 0x1700 identity block inside the secondary config.
pub const IDENTITY_OFFSET: usize = 0x28;
/// The model, 20 bytes into the identity block.
pub const MODEL: usize = IDENTITY_OFFSET + 0x14;
/// The serial number, 40 bytes into the identity block; its first two
/// characters are the firmware version ([`SERIAL_PREFIX`]).
pub const SERIAL: usize = IDENTITY_OFFSET + 0x28;
const _: () = assert!(SERIAL == 0x50);
/// Size of the 0x1700 identity block in Modbus words (C: `movs r2, #0x33`).
pub const IDENTITY_WORDS: usize = 0x33;

/// Built-in defaults, verbatim from V1.43l flash `0x0801E540` (148 bytes).
/// The checksum word (byte 0x90) is zero here; `load` recomputes it.
pub const SECONDARY_DEFAULTS: [u8; SECONDARY_BYTES] = {
    let mut d = [0u8; SECONDARY_BYTES];
    // Cell gains: sixteen u16 = 5000 (0x1388)
    let mut i = CELL_GAINS;
    while i < CURRENT_OFFSET {
        d[i] = 0x88;
        d[i + 1] = 0x13;
        i += 2;
    }
    // Current offset 0, current gain 20000 (0x4E20; V10 23800,
    // `board::DEFAULT_CURRENT_GAIN`); +0x24: i16 0, u16 10000 (0x2710).
    let gain = crate::board::DEFAULT_CURRENT_GAIN.to_le_bytes();
    d[CURRENT_GAIN] = gain[0];
    d[CURRENT_GAIN + 1] = gain[1];
    d[UNTRACED_24 + 2] = 0x10;
    d[UNTRACED_24 + 3] = 0x27;
    // Identity block
    let manufacturer = b"XZH-ElecTech Co.,Ltd"; // 20 bytes
    let model = b"XZH16S100A-TEST01"; // padded to 20 bytes
    let serial = b"1500000000000000000000"; // 22 bytes
    let mut j = 0;
    while j < manufacturer.len() {
        d[IDENTITY_OFFSET + j] = manufacturer[j];
        j += 1;
    }
    j = 0;
    while j < model.len() {
        d[MODEL + j] = model[j];
        j += 1;
    }
    j = 0;
    while j < serial.len() {
        d[SERIAL + j] = serial[j];
        j += 1;
    }
    d
};

fn words_le(bytes: &[u8; SECONDARY_BYTES]) -> [u32; SECONDARY_CONFIG_WORDS] {
    let mut w = [0u32; SECONDARY_CONFIG_WORDS];
    let mut i = 0;
    while i < SECONDARY_CONFIG_WORDS {
        w[i] = u32::from_le_bytes([bytes[i * 4], bytes[i * 4 + 1], bytes[i * 4 + 2], bytes[i * 4 + 3]]);
        i += 1;
    }
    w
}

/// Select the secondary block the way the C firmware does at boot: the flash
/// copy if its checksum verifies, otherwise the defaults (with a fresh
/// checksum). Returns `(block, from_flash)`.
///
/// Unlike the C firmware, this does not rewrite flash on fallback (see
/// `config::store` for the backup copy that is tried first).
pub fn load(flash: &[u8; SECONDARY_BYTES]) -> ([u8; SECONDARY_BYTES], bool) {
    let w = words_le(flash);
    if compute_checksum(&w[..SECONDARY_DATA_WORDS]) == w[SECONDARY_DATA_WORDS] {
        return (*flash, true);
    }
    (with_checksum(&SECONDARY_DEFAULTS), false)
}

/// The block with its checksum word (byte 0x90) recomputed, as C's save
/// 0x0800A634 programs it.
pub fn with_checksum(block: &[u8; SECONDARY_BYTES]) -> [u8; SECONDARY_BYTES] {
    let mut d = *block;
    let sum = compute_checksum(&words_le(&d)[..SECONDARY_DATA_WORDS]);
    d[SECONDARY_DATA_WORDS * 4..].copy_from_slice(&sum.to_le_bytes());
    d
}

/// The 37-word page C's save 0x0800A634 programs at 0x0803F000.
pub fn page(block: &[u8; SECONDARY_BYTES]) -> [u32; SECONDARY_CONFIG_WORDS] {
    words_le(&with_checksum(block))
}

/// The block from its page words.
pub fn from_page(words: &[u32; SECONDARY_CONFIG_WORDS]) -> [u8; SECONDARY_BYTES] {
    let mut d = [0u8; SECONDARY_BYTES];
    for (i, w) in words.iter().enumerate() {
        d[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    d
}

/// The serial's first two characters (+0x50, Modbus 0x1700): the firmware
/// version. C writes its own ("15" in V1.43l and V1.5D, from its defaults
/// 0x0801E540 / 0x08020458 + 0x50); Rust writes [`crate::FW_VERSION`],
/// major and minor, one digit each: "20" for 2.0.x. A two-digit major or
/// minor fails the build here (decide then what the two characters say).
pub const SERIAL_PREFIX: [u8; 2] = [b'0' + crate::FW_VERSION[0], b'0' + crate::FW_VERSION[1]];
const _: () = assert!(crate::FW_VERSION[0] < 10 && crate::FW_VERSION[1] < 10, "0x1700 has one digit each");

/// C apply_config_changes (V1.43l 0x080144FE, V1.5D 0x08014C7E; at every
/// start and after config writes): if serial bytes +0x50/+0x51 differ from
/// the firmware's, C puts its own there and saves the page (0x0800A634 /
/// 0x0800A830). True if the block changed (and must be saved).
pub fn fix_serial_prefix(block: &mut [u8; SECONDARY_BYTES]) -> bool {
    if block[SERIAL..SERIAL + 2] == SERIAL_PREFIX {
        return false;
    }
    block[SERIAL..SERIAL + 2].copy_from_slice(&SERIAL_PREFIX);
    true
}

/// Bounds of the calibrations (OpenSeplos; C has none, IMPROVEMENTS.md 33).
/// C's checks bound one calibration only, so repeating one moved a
/// reading without end (0x150F about 50 mV a round, persisted). A result
/// outside them answers exception 03 and changes nothing.
pub mod bounds {
    /// Each cell gain (x / 5000): +-10 %.
    pub const CELL_GAIN: core::ops::RangeInclusive<u16> = 4500..=5500;
    /// The current gain (x / the board's divisor): half to twice the
    /// board's default (`board::DEFAULT_CURRENT_GAIN`: 48200 V11 20000, so
    /// 10000..=40000; 48200 V10 23800; 48100 10000, so 5000..=20000, which
    /// holds a 48100 V10 near 6250). It is per board (the development
    /// pack's: 25364), so no tighter window fits every board;
    /// [`CURRENT_GAIN_STEP_PERCENT`] bounds each round instead.
    pub const CURRENT_GAIN: core::ops::RangeInclusive<u16> =
        crate::board::DEFAULT_CURRENT_GAIN / 2..=crate::board::DEFAULT_CURRENT_GAIN.saturating_mul(2);
    /// The current gain calibration: the real current within this many
    /// percent of the measured one (C: within 40 A, up to 67 % at 60 A).
    pub const CURRENT_GAIN_STEP_PERCENT: i32 = 10;
    /// Zero current: at most this much flowing (10 mA; C +-39.99 A), and
    /// the offset it stores worth at most this much at the board's gain.
    pub const ZERO_CURRENT_10MA: i32 = 200;
}

/// Modbus 0x150D "zero current" (C 0x0800A714): only while the filtered
/// current rt+0x8B (10 mA) is within +-2 A ([`bounds::ZERO_CURRENT_10MA`];
/// C: +-39.99 A), else exception 03. With cfg+0xD9 bit5 set, C then stores
/// the raw gauge reading rt+0x9A as the offset (+0x20), saves this page,
/// clears rt+0x65 bit5 and saves the config page; with bit5 clear it does
/// nothing and answers OK.
///
/// Deliberate difference: C zeroes the current with up to 40 A flowing,
/// and each zeroing adds to the last, so the offset could be walked to any
/// value (the pack then reads 0 A with 40 A, or more, flowing).
pub fn zero_current_allowed(filtered_10ma: i16) -> bool {
    (filtered_10ma as i32).abs() <= bounds::ZERO_CURRENT_10MA
}

/// The block with the current offset set to `raw` (0x150D); `None` when
/// that offset is worth more than [`bounds::ZERO_CURRENT_10MA`] at the
/// block's gain (deliberate difference: C stores any reading).
pub fn zero_current(block: &[u8; SECONDARY_BYTES], raw: i16) -> Option<[u8; SECONDARY_BYTES]> {
    let gain = current_calibration(block).1;
    if (raw as i32 * gain as i32 / crate::board::CURRENT_DIVISOR).abs() > bounds::ZERO_CURRENT_10MA {
        return None;
    }
    let mut d = *block;
    d[CURRENT_OFFSET..CURRENT_OFFSET + 2].copy_from_slice(&raw.to_le_bytes());
    Some(with_checksum(&d))
}

/// Modbus 0x150E current gain calibration (C 0x0800A6C4): `actual` is the
/// real current in 10 mA, a discharge of 0.3 to 0.7 times the board's rated
/// current (48200: 60..140 A, -14000..-6000; 48100: 30..70 A, C 0x0800A6C0),
/// within 0.2 times it of the filtered current rt+0x8B (40 A, 20 A); then
/// gain = actual x gain / measured (signed, truncating). `None` = exception 03.
///
/// Deliberate differences ([`bounds`]): `actual` within 10 % of the
/// measured current, and the new gain within [`bounds::CURRENT_GAIN`].
pub fn calibrate_current_gain(block: &[u8; SECONDARY_BYTES], actual: i16, filtered_10ma: i16) -> Option<[u8; SECONDARY_BYTES]> {
    // 48200: actual + 14000 within 0..=8000 (0x36B0, 0x1F40); diff < 4000 (0xFA0)
    let rated = crate::board::RATED_CURRENT_A as i32;
    if (actual as i32 + 70 * rated) as u32 > (40 * rated) as u32 {
        return None;
    }
    let diff = (filtered_10ma as i32 - actual as i32).unsigned_abs() as u16;
    if diff as i32 >= 20 * rated {
        return None;
    }
    if 100 * diff as i32 > bounds::CURRENT_GAIN_STEP_PERCENT * (actual as i32).abs() {
        return None;
    }
    let gain = u16::from_le_bytes([block[CURRENT_GAIN], block[CURRENT_GAIN + 1]]);
    let new = (actual as i32 * gain as i32) / filtered_10ma as i32; // sdiv
    if !(*bounds::CURRENT_GAIN.start() as i32..=*bounds::CURRENT_GAIN.end() as i32).contains(&new) {
        return None;
    }
    let mut d = *block;
    d[CURRENT_GAIN..CURRENT_GAIN + 2].copy_from_slice(&(new as u16).to_le_bytes());
    Some(with_checksum(&d))
}

/// Modbus 0x150F cell voltage calibration (C 0x0800A774): `actual` mV for
/// every cell; each of the `cells` displayed voltages (rt+0x24, cfg+0x02
/// of them) must be within 50 mV, then gain_i = (gain_i x actual +
/// cell/2) / cell. `None` = exception 03.
///
/// Deliberate difference: every new gain within [`bounds::CELL_GAIN`]
/// (+-10 %), else exception 03 and nothing changed. C's 50 mV bound one
/// round only: repeated, it moved the cells about 50 mV a round, without
/// end, and saved it.
pub fn calibrate_cells(block: &[u8; SECONDARY_BYTES], actual: u16, cells: &[u16]) -> Option<[u8; SECONDARY_BYTES]> {
    if cells.iter().any(|&v| v.abs_diff(actual) > 50) {
        return None;
    }
    let mut d = *block;
    for (i, &v) in cells.iter().enumerate().take(16) {
        let at = CELL_GAINS + 2 * i;
        let g = u16::from_le_bytes([d[at], d[at + 1]]) as u32;
        // udiv by 0 gives 0 on the Cortex-M3/M4 (DIV_0_TRP clear).
        let new = (g * actual as u32 + (v as u32 >> 1)).checked_div(v as u32).unwrap_or(0);
        if !(*bounds::CELL_GAIN.start() as u32..=*bounds::CELL_GAIN.end() as u32).contains(&new) {
            return None;
        }
        d[at..at + 2].copy_from_slice(&(new as u16).to_le_bytes());
    }
    Some(with_checksum(&d))
}

/// Per-cell voltage gains (x / 5000), C 0x0800C650.
pub fn cell_gain(block: &[u8; SECONDARY_BYTES], cell: usize) -> u16 {
    let at = CELL_GAINS + 2 * cell;
    u16::from_le_bytes([block[at], block[at + 1]])
}

/// Current offset (raw gauge counts) and gain (x / 5000), C 0x080119EC.
/// Per board, from the factory; survives firmware updates.
pub fn current_calibration(block: &[u8; SECONDARY_BYTES]) -> (i16, u16) {
    (
        i16::from_le_bytes([block[CURRENT_OFFSET], block[CURRENT_OFFSET + 1]]),
        u16::from_le_bytes([block[CURRENT_GAIN], block[CURRENT_GAIN + 1]]),
    )
}

/// The 0x1700 identity block (0x33 words, raw memory order).
pub fn identity(block: &[u8; SECONDARY_BYTES]) -> &[u8] {
    &block[IDENTITY_OFFSET..IDENTITY_OFFSET + IDENTITY_WORDS * 2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_fits_inside_block() {
        assert_eq!(IDENTITY_OFFSET + IDENTITY_WORDS * 2, 0x8E);
        assert!(0x8E <= SECONDARY_DATA_WORDS * 4);
    }

    #[test]
    fn invalid_flash_falls_back_to_defaults() {
        let erased = [0xFFu8; SECONDARY_BYTES];
        let (blk, from_flash) = load(&erased);
        assert!(!from_flash);
        let id = identity(&blk);
        assert_eq!(&id[..20], b"XZH-ElecTech Co.,Ltd");
        assert_eq!(&id[0x14..0x14 + 17], b"XZH16S100A-TEST01");
        assert_eq!(&id[0x28..0x28 + 22], b"1500000000000000000000");
        // fallback block carries a valid checksum
        assert!(load(&blk).1);
    }

    #[test]
    fn valid_flash_copy_is_used() {
        let mut blk = SECONDARY_DEFAULTS;
        blk[IDENTITY_OFFSET..IDENTITY_OFFSET + 6].copy_from_slice(b"SEPLOS");
        let sum = compute_checksum(&words_le(&blk)[..SECONDARY_DATA_WORDS]);
        blk[0x90..].copy_from_slice(&sum.to_le_bytes());
        let (got, from_flash) = load(&blk);
        assert!(from_flash);
        assert_eq!(&identity(&got)[..6], b"SEPLOS");
    }

    /// Calibrations as C computes them (the development pack's page as start).
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn calibrations_like_c() {
        let mut blk = SECONDARY_DEFAULTS;
        blk[0x22..0x24].copy_from_slice(&25364u16.to_le_bytes());
        // +-2 A (C: +-39.99 A, deliberate difference).
        assert!(zero_current_allowed(200) && zero_current_allowed(-200) && zero_current_allowed(0));
        assert!(!zero_current_allowed(201) && !zero_current_allowed(-201) && !zero_current_allowed(3999));
        let z = zero_current(&blk, -7).unwrap();
        assert_eq!(current_calibration(&z), (-7, 25364));
        assert!(load(&z).1, "checksum");
        // Real -100.00 A, measured -98.00 A: 25364 * 10000 / 9800 = 25881.
        let g = calibrate_current_gain(&blk, -10000, -9800).unwrap();
        assert_eq!(current_calibration(&g).1, 25881);
        assert!(calibrate_current_gain(&blk, -5999, -5999).is_none(), "below 60 A");
        assert!(calibrate_current_gain(&blk, -14001, -14001).is_none(), "above 140 A");
        assert!(calibrate_current_gain(&blk, -10000, -6000).is_none(), "40 A off");
        // C takes up to 40 A off; OpenSeplos 10 %.
        assert!(calibrate_current_gain(&blk, -10000, -9000).is_some());
        assert!(calibrate_current_gain(&blk, -10000, -8999).is_none(), "more than 10 % off");
        // Cells: 3300 mV real, cells at 3290..3305
        let cells = [3290u16, 3300, 3305, 3299];
        let c = calibrate_cells(&blk, 3300, &cells).unwrap();
        assert_eq!(cell_gain(&c, 0), ((5000u32 * 3300 + 1645) / 3290) as u16); // 5015
        assert_eq!(cell_gain(&c, 1), 5000);
        assert_eq!(cell_gain(&c, 2), ((5000u32 * 3300 + 1652) / 3305) as u16);
        assert_eq!(cell_gain(&c, 4), 5000, "cells past the count untouched");
        assert!(calibrate_cells(&blk, 3300, &[3300, 3249]).is_none());
        assert!(load(&c).1);
    }

    /// Repeated calibrations stop at the bounds: 0x150F at +50 mV a round,
    /// 0x150E at +10 %, 0x150D with 2 A flowing each time.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn repeated_calibrations_are_bounded() {
        let mut blk = SECONDARY_DEFAULTS;
        let mut rounds = 0;
        // Displayed = raw x gain / 5000 with raw 3300; "actual" 50 mV above.
        while let Some(b) = calibrate_cells(&blk, (3300 * cell_gain(&blk, 0) as u32 / 5000 + 50) as u16, &[(3300 * cell_gain(&blk, 0) as u32 / 5000) as u16; 16]) {
            blk = b;
            rounds += 1;
            assert!(rounds < 100);
        }
        assert!(bounds::CELL_GAIN.contains(&cell_gain(&blk, 0)) && cell_gain(&blk, 0) > 5400, "{}", cell_gain(&blk, 0));
        assert!(calibrate_cells(&SECONDARY_DEFAULTS, 0, &[0]).is_none(), "gain 0");

        let mut blk = SECONDARY_DEFAULTS;
        blk[CURRENT_GAIN..CURRENT_GAIN + 2].copy_from_slice(&25364u16.to_le_bytes());
        let mut rounds = 0;
        // Real 100 A each time, measured 10 % less.
        while let Some(b) = calibrate_current_gain(&blk, -10000, -9000) {
            blk = b;
            rounds += 1;
            assert!(rounds < 100);
        }
        assert!(bounds::CURRENT_GAIN.contains(&current_calibration(&blk).1));
        let mut rounds = 0;
        while let Some(b) = calibrate_current_gain(&blk, -9000, -10000) {
            blk = b;
            rounds += 1;
            assert!(rounds < 100);
        }
        assert!(bounds::CURRENT_GAIN.contains(&current_calibration(&blk).1));

        // Zero: the offset is the raw reading, at most 2 A worth.
        // V11: gain 20000 / 5000, 1 count = 40 mA, 50 counts = 2.00 A; V10:
        // 23800 / 10000, 23.8 mA, 84 counts = 1.99 A.
        let max = if crate::board::IS_48200_V10 { 84 } else { 50 };
        let mut blk = SECONDARY_DEFAULTS;
        blk = zero_current(&blk, max).unwrap();
        assert!(zero_current(&blk, max + 1).is_none());
        assert!(zero_current(&blk, -max - 1).is_none());
    }

    #[test]
    fn serial_prefix_restored() {
        let mut blk = SECONDARY_DEFAULTS; // C's "15"
        assert!(fix_serial_prefix(&mut blk));
        assert_eq!(blk[0x50..0x52], SERIAL_PREFIX);
        // Major and minor as two digits: "20" for 2.0.x.
        let [major, minor] = crate::FW_VERSION;
        assert_eq!(std::str::from_utf8(&SERIAL_PREFIX).unwrap(), std::format!("{major}{minor}"));
        assert!(!fix_serial_prefix(&mut blk));
    }

    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn defaults_match_c_firmware_bytes() {
        // Spot-check against the V1.43l dump of 0x0801E540 (V10: V1.18c's,
        // gain 23800 = 0x5CF8).
        let gain: [u8; 2] = if crate::board::IS_48200_V10 { [0xF8, 0x5C] } else { [0x20, 0x4E] };
        assert_eq!(&SECONDARY_DEFAULTS[0x20..0x28], &[0, 0, gain[0], gain[1], 0, 0, 0x10, 0x27]);
        assert_eq!(SECONDARY_DEFAULTS[0x3C], b'X');
        assert_eq!(SECONDARY_DEFAULTS[0x50], b'1');
        assert!(SECONDARY_DEFAULTS[0x66..].iter().all(|&b| b == 0));
    }
}

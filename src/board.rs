//! The board the build is for. OpenSeplos runs on the Seplos BMS 3.0 16S
//! 200 A board ("48200"); the V10 and V11 revisions differ only in the
//! current shunt (Seplos: V10 boards were made before October 2023, 8 shunts
//! beside the terminals; V11 has 2 between them). Seplos ships a build for
//! each, and so does OpenSeplos: the default build for the V11, `--features
//! v10` for the V10. The firmware cannot tell them apart (no strap pin, no
//! gauge register, overlapping calibrations), so the build decides. The
//! wrong one reads the current 2x (a V10 board under the V11 build) or 0.5x
//! (a V11 board under the V10 build): Seplos's "current displayed as double".
//!
//! The constants come from the board's file in `boards/` (`48200-v11.json`,
//! `48200-v10.json`; the schema `boards/board.schema.json`), which the
//! emulator reads too (`--board`): `build.rs` generates them.
//!
//! - [`CURRENT_DIVISOR`], [`DEFAULT_CURRENT_GAIN`]: the current is
//!   `(raw - offset) x gain / divisor`, C 0x080119EC (V1.43l), with offset
//!   and gain from the board's calibration page and the divisor built in
//!   (48200 V11: 5000, default gain 20000, Seplos V1.30g/V1.42d/V1.43l/V1.5D;
//!   48200 V10: 10000, 23800, V1.18b/V1.18c).
//! - [`MAX_CHARGE_CURRENT_A`]: the most the configured charge request
//!   (cfg+0xCC, `config::write`) and DVCC's charge limit (CAN 0x351 CCL,
//!   `comms::can::limits`) may be, and the top of C's charge curve
//!   (`charge::derating`, rt+0x1E; Seplos 100 A on the 48100, 200 A on the
//!   48200).
//! - [`RATED_CURRENT_A`]: the same for the discharge request (cfg+0xCE) and
//!   the DCL, and the C-rate of the cell filter's step limit
//!   (`measure::cell_filter`; Seplos 100000 / 200000).
//!
//! Everything else (pins, the AFE, the protections, the gain calibration
//! window) is the same bytes in Seplos's V10 and V11 builds. The 48100
//! (100 A) board is not supported yet (TODO.md, "A board profile"): it also
//! differs in the calibration windows and the default capacities.

include!(concat!(env!("OUT_DIR"), "/board.rs"));

/// Modbus FC04 0xA00F (the version flags) bit 1: a V10 build.
pub const IS_V10: bool = cfg!(feature = "v10");

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_build_board() {
        // Seplos's defaults: 48200 V11 40 mA a count (20000 / 5000 x 10 mA),
        // V10 23.8 mA (23800 / 10000 x 10 mA).
        let ua_per_count = DEFAULT_CURRENT_GAIN as i32 * 10_000 / CURRENT_DIVISOR;
        if IS_V10 {
            assert_eq!((FILE, NAME, ua_per_count), ("48200-v10", "48200 V10", 23_800));
        } else {
            assert_eq!((FILE, NAME, ua_per_count), ("48200-v11", "48200 V11", 40_000));
        }
        assert_eq!((RATED_CURRENT_A, MAX_CHARGE_CURRENT_A), (200, 200));
    }
}

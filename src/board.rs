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
//! Seplos's builds (TODO.md, "Board variants"): the current is
//! `(raw - offset) x gain / divisor`, C 0x080119EC (V1.43l), with offset and
//! gain from the board's calibration page and the divisor built in:
//!
//! | Board | Divisor | Default gain (calibration page +0x22) |
//! |---|---|---|
//! | 48200 V11 (V1.30g, V1.42d, V1.43l, V1.5D) | 5000 | 20000 |
//! | 48200 V10 (V1.18b, V1.18c) | 10000 | 23800 |
//!
//! Everything else (pins, the AFE, the rated current, the protections, the
//! gain calibration window) is the same bytes in both. The 48100 (100 A)
//! board is not supported yet (TODO.md, "A board profile").

/// The current divisor: current (10 mA) = (raw - offset) x gain / this.
#[cfg(not(feature = "v10"))]
pub const CURRENT_DIVISOR: i32 = 5000;
/// The current divisor: current (10 mA) = (raw - offset) x gain / this.
#[cfg(feature = "v10")]
pub const CURRENT_DIVISOR: i32 = 10_000;

/// The calibration page's default current gain (when the factory page is
/// missing or fails its checksum), as Seplos's builds for the board.
#[cfg(not(feature = "v10"))]
pub const DEFAULT_CURRENT_GAIN: u16 = 20_000;
/// The calibration page's default current gain (when the factory page is
/// missing or fails its checksum), as Seplos's builds for the board.
#[cfg(feature = "v10")]
pub const DEFAULT_CURRENT_GAIN: u16 = 23_800;

/// The board, as the boot log and the release names say it.
#[cfg(not(feature = "v10"))]
pub const NAME: &str = "48200 V11";
/// The board, as the boot log and the release names say it.
#[cfg(feature = "v10")]
pub const NAME: &str = "48200 V10";

/// Modbus FC04 0xA00F (the version flags) bit 1: a V10 build.
pub const IS_V10: bool = cfg!(feature = "v10");

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_gain_per_count() {
        // Seplos's defaults: 48200 V11 40 mA a count (20000 / 5000 x 10 mA),
        // V10 23.8 mA (23800 / 10000 x 10 mA).
        let ua_per_count = DEFAULT_CURRENT_GAIN as i32 * 10_000 / CURRENT_DIVISOR;
        if IS_V10 {
            assert_eq!(ua_per_count, 23_800);
        } else {
            assert_eq!(ua_per_count, 40_000);
        }
    }
}

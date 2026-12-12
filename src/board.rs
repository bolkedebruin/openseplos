//! The board the build is for: the Seplos BMS 3.0 16S 200 A board
//! ("48200") or the 100 A board ("48100"). The 48200's V10 and V11
//! revisions differ only in the current shunt (Seplos: V10 boards were made
//! before October 2023, 8 shunts beside the terminals; V11 has 2 between
//! them), and Seplos ships a build for each; so does OpenSeplos, one build
//! per board, named alike everywhere (the feature `board-<name>`, the
//! release files' suffix, the boot log, the tools): `48200-v11` (also the
//! build without a board feature), `48200-v10`, `48100-v11` and
//! `48100-v10`. The two 48100 builds differ only in the default gain, used
//! without a calibration page (the factory's gain on the page holds
//! either way). The firmware cannot tell the boards apart (no strap
//! pin, no gauge register, overlapping calibrations), so the build decides.
//! The wrong one reads the current 2x or 0.5x (Seplos's "current displayed
//! as double") and asks the inverter for the wrong currents.
//!
//! The constants come from the board file in `boards/` whose
//! "openseplos_build" names the build (the schema `boards/board.schema.json`),
//! which the emulator reads too (`--board`): `build.rs` generates them.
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
//!   (`measure::cell_filter`; Seplos 100000 / 200000), and the gain
//!   calibration's window (`config::secondary`; Seplos -140..-60 A within
//!   40 A on the 48200, -70..-30 A within 20 A on the 48100).
//! - [`DEFAULT_CAPACITY_AH`], [`DEFAULT_CURRENT_TEMP_COEFF`]: the factory
//!   config's capacities (cfg+0xB0/0xB2, half of it at 0xB4) and cfg+0xD2
//!   (`config::defaults::FACTORY_PRIMARY`).
//!
//! Everything else (pins, the AFE, the protections) is the same bytes in
//! Seplos's builds for the boards (TODO.md, "Board variants").

include!(concat!(env!("OUT_DIR"), "/board.rs"));

/// Modbus FC04 0xA00F (the version flags) bit 1: a V10 board's build
/// (48200-v10, 48100-v10).
pub const IS_V10: bool = cfg!(any(feature = "board-48200-v10", feature = "board-48100-v10"));
/// Modbus FC04 0xA00F bit 2: a 48100 build (48100-v11, 48100-v10; 2.2.1's
/// single 48100 build set this bit alone). Neither bit: the 48200-v11 build
/// (as every build before 2.2.0).
pub const IS_48100: bool = cfg!(any(feature = "board-48100-v11", feature = "board-48100-v10"));
/// The 48200-v10 build.
pub const IS_48200_V10: bool = IS_V10 && !IS_48100;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_build_board() {
        // Seplos's defaults: 48200 V11 40 mA a count (20000 / 5000 x 10 mA),
        // V10 23.8 mA (23800 / 10000 x 10 mA).
        let ua_per_count = DEFAULT_CURRENT_GAIN as i32 * 10_000 / CURRENT_DIVISOR;
        // 48100: 10 mA (10000 / 10000 x 10 mA).
        let ratings = (RATED_CURRENT_A, MAX_CHARGE_CURRENT_A, DEFAULT_CAPACITY_AH, DEFAULT_CURRENT_TEMP_COEFF);
        if IS_48100 && IS_V10 {
            assert_eq!((NAME, BOARDS, ua_per_count), ("48100-v10", &["48100-v10"][..], 6_250));
            assert_eq!(ratings, (100, 100, 100, 6));
        } else if IS_48100 {
            assert_eq!((NAME, BOARDS, ua_per_count), ("48100-v11", &["48100-v11"][..], 10_000));
            assert_eq!(ratings, (100, 100, 100, 6));
        } else if IS_48200_V10 {
            assert_eq!((NAME, BOARDS, ua_per_count), ("48200-v10", &["48200-v10"][..], 23_800));
            assert_eq!(ratings, (200, 200, 200, 8));
        } else {
            assert_eq!((NAME, BOARDS, ua_per_count), ("48200-v11", &["48200-v11"][..], 40_000));
            assert_eq!(ratings, (200, 200, 200, 8));
        }
    }
}

/// The 48100 build: what differs from the 48200's (the 48200 builds run
/// the tests with the 48200's numbers, which this build ignores).
#[cfg(all(test, any(feature = "board-48100-v11", feature = "board-48100-v10")))]
mod tests_48100 {
    use crate::config::defaults::FACTORY_PRIMARY;
    use crate::config::secondary::{self, bounds, calibrate_current_gain, SECONDARY_DEFAULTS};
    use crate::config::types::BmsConfig;
    use crate::config::write::{check, config_bytes, config_from_bytes, Rule};
    use crate::comms::can::limits::dvcc_config;
    use crate::storage::settings::Settings;

    #[test]
    fn the_current_divides_by_10000() {
        // Seplos's 48100 builds (V1.18b ... V1.5D, C 0x080119EC): 4000
        // counts at gain 10000 = 40 A; a V10 board's gain 6250 x 1.6
        // counts per 10 mA, the same 40 A.
        assert_eq!(crate::measure::current::calibrate_current(4000, 0, 10000, 0, 0), 4000);
        assert_eq!(crate::measure::current::calibrate_current(6400, 0, 6250, 0, 0), 4000);
    }

    #[test]
    fn c_curve_tops_at_100_a() {
        use crate::charge::derating::{interpolate_derating_curve, DERATING_CURVE_LIFEPO4};
        assert_eq!(interpolate_derating_curve(3000, &DERATING_CURVE_LIFEPO4), 100);
        assert_eq!(interpolate_derating_curve(3450, &DERATING_CURVE_LIFEPO4), 50);
    }

    #[test]
    fn dvcc_asks_for_at_most_100_a() {
        // The development pack's 180 A config on a 48100: CCL and DCL at
        // most 100 A (0.1 A units)
        let mut c = BmsConfig::c_factory_default();
        c.charge_request_current_a = 180;
        c.discharge_request_current_a = (-180i16) as u16;
        let d = dvcc_config(&c, &Settings::DEFAULT);
        assert_eq!((d.max_charge_current, d.max_discharge_current), (1000, 1000));
        c.charge_request_current_a = 80;
        c.discharge_request_current_a = (-90i16) as u16;
        let d = dvcc_config(&c, &Settings::DEFAULT);
        assert_eq!((d.max_charge_current, d.max_discharge_current), (800, 900));
    }

    #[test]
    fn config_writes_above_100_a_are_refused() {
        let old = FACTORY_PRIMARY;
        let cells = [3300u16; 16];
        let with = |chg: u16, dsg: i16| {
            let mut c: BmsConfig = config_from_bytes(&old);
            c.charge_request_current_a = chg;
            c.discharge_request_current_a = dsg as u16;
            check(&old, &config_bytes(&c), &cells)
        };
        assert_eq!(with(100, -100), Ok(()));
        assert_eq!(with(101, -80), Err(Rule::RequestCurrent));
        assert_eq!(with(80, -101), Err(Rule::RequestCurrent));
    }

    #[test]
    fn gain_calibration_window_30_to_70_a() {
        // C 0x0800A6C0 on the 48100: a discharge of 30..70 A, within 20 A
        let blk = SECONDARY_DEFAULTS;
        assert!(calibrate_current_gain(&blk, -5000, -4800).is_some());
        assert!(calibrate_current_gain(&blk, -2900, -2900).is_none(), "below 30 A");
        assert!(calibrate_current_gain(&blk, -7100, -7100).is_none(), "above 70 A");
        // A V10 board's gain (about 6250) is within the bounds
        assert!(bounds::CURRENT_GAIN.contains(&6250) && bounds::CURRENT_GAIN.contains(&10000));
        assert_eq!(secondary::current_calibration(&blk).1, crate::board::DEFAULT_CURRENT_GAIN);
        assert_eq!(crate::board::DEFAULT_CURRENT_GAIN, if crate::board::IS_V10 { 6250 } else { 10000 });
    }

    #[test]
    fn factory_capacities_100_ah() {
        let c: BmsConfig = config_from_bytes(&FACTORY_PRIMARY);
        assert_eq!(({ c.rated_capacity_ah100 }, { c.charge_capacity_ah100 }, { c.current_temp_coeff }), (10000, 10000, 6));
    }
}

//! C's charge curves and limit code (`compute_charge_discharge_limits`,
//! 0x08014AC8), and the curve DVCC's charge current limit follows
//! ([`ChargeCurve`]).
//!
//! C's curve (100 % up to 3420 mV, 50 % at 3450, 20 % at 3500, 0 at 3550
//! for LFP; of 200 A, the 48200 board's rating, whatever the pack) stays
//! in force in every build for what C does with it in the 100 ms pass: the
//! charge limit in the runtime (rt+0x1E) and the cells-full latch at its
//! 0 A point (`charge::cells_full`). The CCL sent to the inverter follows
//! it only in the `c-limits` build ([`ChargeCurve::C`]); the default
//! build's DVCC takes [`ChargeCurve::Backstop`] instead, derived from the
//! pack (`can::limits::dvcc_config`).

use crate::config::status_bits::{failure, mosfet};

/// Derating lookup table entry (4 bytes).
/// Used for both temperature and voltage derating curves.
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct DeratingEntry {
    pub threshold: i16,
    pub factor: u16,
}

/// C's chemistry test (0x08014B2A, 0x0800D0E0): a cell over-voltage
/// protection of 4100 mV (0x1004) or more is Li-ion, below it LFP.
pub const fn is_li_ion(cell_ov_protection_mv: u16) -> bool {
    cell_ov_protection_mv >= 0x1004
}

/// The charge curve C uses for this chemistry ([`is_li_ion`]).
pub const fn curve_for(cell_ov_protection_mv: u16) -> &'static [DeratingEntry; 4] {
    if is_li_ion(cell_ov_protection_mv) { &DERATING_CURVE_LI_ION } else { &DERATING_CURVE_LIFEPO4 }
}

/// The backstop's shape: (mV below the cell stop, ‰ of its full current
/// [`BACKSTOP_CRATE_PERMILLE`]), the room falling, linear between the
/// points; full from the first point down, 0 at the stop and above. Both
/// chemistries. Why these points: [`ChargeCurve`].
pub const BACKSTOP_POINTS: [(u16, u32); 4] = [(100, 1000), (50, 300), (10, 100), (0, 0)];
/// The backstop's full current: this C-rate (‰ of the rated capacity per
/// hour; 1000 = 1C).
pub const BACKSTOP_CRATE_PERMILLE: u32 = 1000;

/// The charge current limit by a cell voltage that DVCC never exceeds
/// (`DvccConfig::charge_curve`), and that `charge::ccl` also evaluates on
/// the voltage less I x R.
///
/// **The backstop** (not in C; the default build): a C-rate of the rated
/// capacity (cfg+0xB0) by the room below the cell stop
/// (`DvccConfig::cell_stop_mv`: 15 mV below the lower of the cell
/// high-voltage alarm and C's 0 A point; 3535 mV on the development pack),
/// [`BACKSTOP_POINTS`]: 1C from 100 mV below the stop down, 0.3C 50 mV
/// below, 0.1C 10 mV below, 0 at the stop. Why:
/// - **A ceiling, not a working limiter.** In a normal charge the
///   configured current, DVCC's OVP taper (of the configured current, from
///   200 mV below the cell OVP), the top-cell regulation (CVL; the highest
///   cell 15 mV below the stop) and the state-of-power limit (5 mV below
///   it) set the current; the backstop binds only when they misbehave near
///   the top, or as the fallback while no resistance is believed
///   (`charge::ccl`). Real pack, 180 A configured: the OVP taper is the
///   lower down to ~55 mV below the stop (3480 mV).
/// - **0 at the cell stop**, where DVCC floats: the CCL alone never takes a
///   cell past the stop, so never to the alarm or C's cells-full point.
/// - **A C-rate, not amps of a board.** I x R scales with the current per
///   Ah (a cell's resistance x Ah is about the same across sizes,
///   `ccl::R_AH_RANGE`), so the same C-rate keeps the same distance to the
///   stop on a 100, 200 or 290 Ah pack. C's percentages of 200 A gave a
///   100 Ah pack twice the C-rate of a 200 Ah one, and mean nothing on a
///   48100 board (100 A). 1C is the most large prismatic LFP cells allow
///   (EVE LF280K: 0.5C standard, 1C maximum): the full level binds on the
///   plateau only for a pack configured above 1C.
/// - **1C to 0.3C over the knee** (100 to 50 mV below the stop), where the
///   OVP taper usually binds first.
/// - **0.3C to 0.1C where the top-cell regulation works** (50 to 10 mV
///   below): 0.005C per mV (1.45 A/mV on 290 Ah; C's curve there 0.8 A/mV,
///   the linear 1C per 100 mV 2.9 A/mV), gentle enough that the CCL does
///   not fight the inverter's voltage loop: with 1C per 100 mV a MultiPlus
///   (3 s dead time) regulating a cell 2 % ahead cycled 33 times an hour
///   and the cell reached the stop (`dvcc_sim` "TOP MultiPlus, +2 %"; 2 an
///   hour with these points). 0.125C at the top-cell target.
/// - **Above the tail current up to the state-of-power target**: 0.1C to
///   0 over the last 10 mV is 0.05C (C/20, `DvccConfig::tail_current_da`)
///   5 mV below the stop. DVCC counts the tail current only while its CCL
///   is above it (a derated CCL also gives a small current at CVL), so a
///   backstop below C/20 where the regulation holds a cell would hide the
///   end of the charge (`dvcc_sim` "CCL bulk 180 A, cell +3 %": absorption
///   to its time limit, the first float 1.4 h later, with 0.2C at 50 mV
///   linear to 0).
///
/// On the development pack (290 Ah): 290 A to 3435 mV, 229 A at 3450 (C 100 A),
/// 87 A at 3485 (C 58 A), 65 A at 3500 (C 40 A), 36 A at 3520 (C 24 A),
/// 14.5 A at 3530 (C 16 A), 0 at 3535 (C 12 A).
#[derive(Clone, Copy)]
pub enum ChargeCurve {
    /// C's curve ([`curve_for`], A 0..200 by the highest cell): the
    /// `c-limits` build, and parity runs.
    C(&'static [DeratingEntry; 4]),
    /// [`BACKSTOP_POINTS`] of `full_da` (0.1 A) by the room below `stop_mv`
    /// (mV); 0 at `stop_mv` and above.
    Backstop { stop_mv: u16, full_da: u16 },
}

impl ChargeCurve {
    /// The backstop for a cell stop (mV) and a rated capacity (cfg+0xB0,
    /// Ah x 100): [`BACKSTOP_CRATE_PERMILLE`] of it; with no capacity
    /// configured, `fallback_da` (the configured charge current).
    pub fn backstop(stop_mv: u16, rated_ah100: u16, fallback_da: u16) -> Self {
        // Ah x 100 x ‰ / 10_000 = 0.1 A.
        let full = rated_ah100 as u32 * BACKSTOP_CRATE_PERMILLE / 10_000;
        let full_da = if full == 0 { fallback_da } else { full.min(u16::MAX as u32 - 1) as u16 };
        ChargeCurve::Backstop { stop_mv, full_da }
    }

    /// The limit (0.1 A) at a cell voltage (mV).
    pub fn limit_da(&self, v_mv: u16) -> u16 {
        match *self {
            ChargeCurve::C(table) => interpolate_derating_curve(v_mv, table) * 10,
            ChargeCurve::Backstop { stop_mv, full_da } => {
                // ‰ of full_da by the room below the stop, linear between
                // the points (BACKSTOP_POINTS: room falling, ‰ falling).
                let room = stop_mv.saturating_sub(v_mv);
                let p = &BACKSTOP_POINTS;
                let mut permille = p[0].1;
                for w in p.windows(2) {
                    let ((r0, k0), (r1, k1)) = (w[0], w[1]);
                    if room < r0 {
                        permille = k1 + (k0 - k1) * (room.max(r1) - r1) as u32 / (r0 - r1) as u32;
                    }
                }
                (full_da as u32 * permille / 1000) as u16
            }
        }
    }
}

/// Charge current derating curve for LiFePO4 chemistry (cell OV threshold < 4100mV).
/// Thresholds are cell voltages in mV. As voltage rises past thresholds,
/// the derating factor (permille) decreases from 1000 (100%) toward 0 (charging disabled).
///
/// Firmware address: 0x0801DC2E (ptr_init_lookup_table_2)
pub const DERATING_CURVE_LIFEPO4: [DeratingEntry; 4] = [
    DeratingEntry { threshold: 3420, factor: 1000 },
    DeratingEntry { threshold: 3450, factor:  500 },
    DeratingEntry { threshold: 3500, factor:  200 },
    DeratingEntry { threshold: 3550, factor:    0 },
];

/// Charge current derating curve for Li-ion chemistry (cell OV threshold >= 4100mV).
/// Thresholds are cell voltages in mV. Li-ion cells have higher nominal voltage
/// so derating starts at higher thresholds than LiFePO4.
///
/// Firmware address: 0x0801DC3E (ptr_init_lookup_table_1)
pub const DERATING_CURVE_LI_ION: [DeratingEntry; 4] = [
    DeratingEntry { threshold: 4080, factor: 1000 },
    DeratingEntry { threshold: 4115, factor:  800 },
    DeratingEntry { threshold: 4135, factor:  200 },
    DeratingEntry { threshold: 4150, factor:    0 },
];

/// Interpolates a 4-entry derating curve and converts the factor to a permille
/// percentage scaled by 200/1000 (i.e. a 0..200 range representing 0..100%).
///
/// Used by `compute_charge_discharge_limits` to determine the charge current limit
/// based on the maximum cell voltage (and, in the `c-limits` build, DVCC's,
/// [`ChargeCurve::C`]). The table is selected by the cell OV protection:
/// - cell OV threshold < 4100mV → `DERATING_CURVE_LIFEPO4` (LiFePO4 chemistry)
/// - cell OV threshold >= 4100mV → `DERATING_CURVE_LI_ION` (Li-ion chemistry)
///
/// The input `voltage_mv` is compared as unsigned against each threshold (also
/// treated as unsigned u16 mV values). The function linearly interpolates between
/// the two surrounding entries.
///
/// The table factor is a permille value (0..1000 = 0..100%), which is then scaled
/// by `* 200 / 1000` to produce a 0..200 result. The caller uses this result
/// to limit the configured charge current (from config offset 0xCC).
///
/// Returns a scaled value 0..200, where:
/// - 200 = 100% of configured charge current (factor = 1000)
/// - 100 = 50% of configured charge current (factor = 500)
/// - 0 = charging disabled (factor = 0, voltage too high)
///
/// Edge cases:
/// - Below all thresholds → first entry's factor (scaled)
/// - Above all thresholds → last entry's factor (scaled)
///
/// Reverse-engineered from firmware function at 0x0801515e.
pub fn interpolate_derating_curve(voltage_mv: u16, table: &[DeratingEntry; 4]) -> u16 {
    let mut factor: u16 = 0;

    for i in 0..4usize {
        // Firmware treats thresholds as unsigned u16 (cell voltages are always positive)
        let threshold = table[i].threshold as u16;
        if voltage_mv < threshold {
            if i == 0 {
                factor = table[0].factor;
            } else {
                let prev_thresh = table[i - 1].threshold as u16 as u32;
                let curr_thresh = threshold as u32;
                let prev_factor = table[i - 1].factor as u32;
                let curr_factor = table[i].factor as u32;

                let delta_factor = prev_factor - curr_factor;
                let delta_thresh = curr_thresh - prev_thresh;
                let offset = voltage_mv as u32 - prev_thresh;

                // Linear interpolation between entries [i-1] and [i],
                // matching firmware's u16 truncation of the numerator
                factor = (prev_factor - (delta_factor * offset & 0xFFFF) / delta_thresh) as u16;
            }
            break;
        }

        // Past all thresholds: use the last entry's factor
        if i == 3 {
            factor = table[3].factor;
        }
    }

    // Scale from 0..1000 to 0..200 A (firmware does: result * 200 / 1000;
    // 100 on the 48100): the board's charge current
    (factor as u32 * crate::board::MAX_CHARGE_CURRENT_A as u32 / 1000) as u16
}

/// Result of computing charge/discharge limits.
pub struct ChargeDischargeLimits {
    /// Charge current limit (0..200 scaled value, 0 = charging disabled)
    pub charge_limit: u16,
    /// Discharge current limit (negative of configured value, or 0 if force-off)
    pub discharge_limit: i16,
    /// The curve itself gave 0 A (no fault forcing it): C sets the cells-full
    /// latch here (`crate::charge::cells_full`, C 0x08014B46).
    pub cells_full: bool,
}

/// Computes charge and discharge current limits based on cell voltage derating
/// and fault state.
///
/// Logic:
/// 1. Discharge limit = negated configured discharge current, or 0 if force-off (bit5)
/// 2. Charge limit is determined by interpolating a voltage derating curve:
///    - LiFePO4 curve if cell OV config < 4100mV, Li-ion curve otherwise
///    - Set to 0 if the charge MOSFET is forced off, the cells-full latch is set, or an AFE / cell difference failure is active
/// 3. If derating returns 0 (cells at full voltage), SOC is forced to 1000 permille
/// 4. Final charge limit = min(configured_limit, derated_limit)
///
/// Reverse-engineered from firmware function at 0x08014AC8.
/// Failures that hold the charge limit at 0.
const CHARGE_BLOCKING_FAILURES: u8 = failure::AFE | failure::CELL_DIFFERENCE;

pub fn compute_charge_discharge_limits(
    mosfet_flags: u8,           // runtime offset 0x67: status_bits::mosfet
    failure_flags: u8,          // runtime offset 0x69: status_bits::failure
    cells_full_latched: bool,   // runtime offset 0xDE: shutdown::CELLS_FULL
    max_cell_voltage_mv: u16,   // runtime offset 0x14: max cell voltage
    config_charge_limit: u16,   // config offset 0xCC: configured charge current limit
    config_discharge_limit: i16,// config offset 0xCE: configured discharge current limit
    cell_ov_protection_mv: u16,  // config offset 0x1A: cell overvoltage threshold
) -> ChargeDischargeLimits {
    // Note: firmware also uses soc_permille (coulomb_state+0x12) and
    // capacity_per_tick (coulomb_state+0x20) to force SOC=1000 and recalculate
    // remaining capacity when cells_full. That side effect is left to the caller.
    // Discharge limit: negate configured value unless force-off
    let discharge_limit = if mosfet_flags & mosfet::DISCHARGE_FORCED_OFF == 0 {
        -config_discharge_limit
    } else {
        0
    };

    // Charge limit computation
    let mut charge_limit: u16;

    if mosfet_flags & mosfet::CHARGE_FORCED_OFF != 0 || cells_full_latched {
        // Charge MOSFET forced off or cells full: no charging
        charge_limit = 0;
    } else if failure_flags & CHARGE_BLOCKING_FAILURES != 0 {
        // AFE or cell difference failure: no charging
        charge_limit = 0;
    } else {
        // Select derating curve based on battery chemistry
        charge_limit = interpolate_derating_curve(max_cell_voltage_mv, curve_for(cell_ov_protection_mv));
    }

    // Cells full detection: derating returned 0
    let cells_full = charge_limit == 0
        && mosfet_flags & mosfet::CHARGE_FORCED_OFF == 0
        && !cells_full_latched
        && failure_flags & CHARGE_BLOCKING_FAILURES == 0;

    // Cap charge limit to configured maximum
    if charge_limit > config_charge_limit {
        charge_limit = config_charge_limit;
    }

    ChargeDischargeLimits {
        charge_limit,
        discharge_limit,
        cells_full,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_struct_size() {
        assert_eq!(core::mem::size_of::<DeratingEntry>(), 4);
    }

    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn test_derating_curve_below_all() {
        // Below first threshold: returns first factor scaled to 200 range
        // 1000 * 200 / 1000 = 200
        assert_eq!(interpolate_derating_curve(3000, &DERATING_CURVE_LIFEPO4), 200);
    }

    #[test]
    fn test_derating_curve_above_all() {
        // Above last threshold: returns last factor scaled
        // 0 * 200 / 1000 = 0
        assert_eq!(interpolate_derating_curve(3600, &DERATING_CURVE_LIFEPO4), 0);
    }

    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn test_derating_curve_high_capacity_full() {
        // Below 4080mV: full current, 1000 * 200 / 1000 = 200
        assert_eq!(interpolate_derating_curve(4000, &DERATING_CURVE_LI_ION), 200);
    }

    #[test]
    fn test_derating_curve_high_capacity_cutoff() {
        // Above 4150mV: no current, 0 * 200 / 1000 = 0
        assert_eq!(interpolate_derating_curve(4200, &DERATING_CURVE_LI_ION), 0);
    }

    /// The backstop: 1C up to 100 mV below the stop, 0.3C at 50, 0.1C at
    /// 10, 0 at the stop and above, linear between; a C-rate of the
    /// capacity (100 / 200 / 290 Ah: 100 / 200 / 290 A full), the
    /// configured current only with no capacity.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn backstop_shape() {
        for (ah100, full) in [(10_000u16, 1000u32), (20_000, 2000), (29_000, 2900)] {
            let b = ChargeCurve::backstop(3535, ah100, 1800);
            let at = |permille: u32| (full * permille / 1000) as u16;
            assert_eq!([3000, 3435, 3460, 3485, 3520, 3525, 3530, 3534, 3535, 3600].map(|v| b.limit_da(v)),
                       [at(1000), at(1000), at(650), at(300), at(125), at(100), at(50), at(10), 0, 0], "{ah100}");
            // Never rising with the voltage.
            assert!((3300..3600).all(|v| b.limit_da(v + 1) <= b.limit_da(v)));
        }
        assert_eq!(ChargeCurve::backstop(3535, 0, 1800).limit_da(3485), 540, "no capacity: the configured current");
        assert_eq!(ChargeCurve::backstop(3535, u16::MAX, 0).limit_da(3000), 6553);
        // C's curve through the same call: A x 10.
        assert_eq!(ChargeCurve::C(&DERATING_CURVE_LIFEPO4).limit_da(3450), 1000);
        // Li-ion: the same shape below its own stop.
        assert_eq!(ChargeCurve::backstop(4135, 10_000, 0).limit_da(4085), 300);
    }

    #[test]
    fn test_charge_limit_normal_lifepo4() {
        // Normal operation, LiFePO4 cell at 3300mV (below derating)
        let result = compute_charge_discharge_limits(
            0x00, 0x00, false, 3300, 100, 100, 3500,
        );
        assert_eq!(result.charge_limit, 100); // capped to config limit
        assert_eq!(result.discharge_limit, -100);
        assert!(!result.cells_full);
    }

    #[test]
    fn test_charge_limit_cells_full() {
        // LiFePO4 cell at 3600mV (above all thresholds, derating = 0)
        let result = compute_charge_discharge_limits(
            0x00, 0x00, false, 3600, 100, 100, 3500,
        );
        assert_eq!(result.charge_limit, 0);
        assert!(result.cells_full);
    }

    #[test]
    fn test_charge_limit_mosfet_force_off() {
        // MOSFET force-off bit4 set: charge = 0, discharge = 0
        let result = compute_charge_discharge_limits(
            0x30, 0x00, false, 3300, 100, 100, 3500,
        );
        assert_eq!(result.charge_limit, 0);
        assert_eq!(result.discharge_limit, 0); // bit5 also set
        assert!(!result.cells_full);
    }

    #[test]
    fn test_charge_limit_cell_alarm() {
        // Cell alarm bit1 set: charge disabled
        let result = compute_charge_discharge_limits(
            0x00, 0x02, false, 3300, 100, 100, 3500,
        );
        assert_eq!(result.charge_limit, 0);
        assert!(!result.cells_full); // alarm, not cells full
    }

    #[test]
    fn test_discharge_limit_force_off() {
        // Bit5 set: discharge limit = 0
        let result = compute_charge_discharge_limits(
            0x20, 0x00, false, 3300, 100, 100, 3500,
        );
        assert_eq!(result.discharge_limit, 0);
    }
}

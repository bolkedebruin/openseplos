//! The charge and discharge limits in 0x351, from DVCC.
//!
//! The default build sends DVCC's limits (`crate::charge::dvcc`) in both protocols:
//! a charge voltage that follows the cells (absorption, then float), and
//! current limits that taper near full, near empty and at the temperature
//! limits. The C firmware sends a fixed charge voltage instead (57.6 V) and
//! only tapers the charge current (`frames::build_limits_frame`, with
//! `--features c-limits`). Design and results: `VICTRON_CVL.md`.
//!
//! This module turns the BMS config into DVCC's parameters, so a value
//! changed in BMS-Studio also changes DVCC, and DVCC never asks for more
//! than the BMS's own limits. [`gate_limits`] then applies the BMS's hard
//! stops.

use crate::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use crate::charge::dvcc::{DvccConfig, DvccInputs};
use crate::storage::settings::Settings;
use crate::config::status_bits::{failure, mosfet, shutdown};

use super::frames::amps_to_da;

/// Float voltage per cell (mV): 54.0 V for 16 LFP cells.
pub const DVCC_FLOAT_CELL_MV: u16 = 3375;

/// Absorption voltage per cell (mV) when the cell alarm leaves room for it:
/// 56.0 V for 16 LFP cells.
pub const DVCC_ABSORPTION_CELL_MV: u16 = 3500;

/// The discharge current limit reaches 0 this far above the cell
/// under-voltage protection (cfg+0x22, mV), so the inverter stops before the
/// discharge MOSFET opens. The taper starts 200 mV higher (2950 mV on the
/// development pack, just above its 2900 mV alarm).
pub const DVCC_DCL_MARGIN_MV: u16 = 50;

/// With "Under SOC protect" on, DCL reaches 0 this far
/// (permille) above the SOC low protection and tapers from
/// `dvcc::DCL_SOC_TAPER_PERMILLE` above that, so an inverter that follows
/// DCL stops before the protection opens the discharge MOSFET
/// (IMPROVEMENTS.md 51, pack_sim F1: on the LFP curve 2 % rests near 2.98 V, above the cell taper's
/// 2750 mV zero, so the SOC protection came first). 1 % covers the
/// inverter's lag (at 1C a pack loses 1 % in 36 s, and the DCL is a quarter
/// of the maximum 1 % above the zero point) and a few permille of jitter
/// in the SOC estimate.
pub const DVCC_DCL_SOC_MARGIN_PERMILLE: u16 = 10;

/// DVCC keeps every cell this far (mV) below the lower of the cell
/// high-voltage alarm (cfg+0x16) and the point where C's charge curve
/// reaches 0 A: the cell stop, where the backstop reaches 0 A. The alarm
/// would reach the GX (0x35A); the curve's end would latch C's cells-full
/// stop.
pub const DVCC_CEILING_MARGIN_MV: u16 = 15;

/// A full charge (balanced, or down to the tail current) is due after this
/// many days. When the BMS also asks the inverter for one is a setting
/// (`storage::settings`, 15 days by default, 0 = never).
pub const FULL_CHARGE_INTERVAL_DAYS: u32 = 14;
/// After a CCL decrease, hold it this long before it may rise
/// (`DvccConfig::ccl_rise_hold_secs`).
pub const CCL_RISE_HOLD_SECS: u16 = 30;

/// The temperatures (0.1 °C) where a DVCC current limit reaches 0: the
/// config's alarm pair (0.1 K), kept inside `lfp` (the chemistry's own
/// limits). A pair less than 20 °C apart (an empty or broken config) gives
/// `lfp`.
fn temp_window(low_k10: u16, high_k10: u16, lfp: (i16, i16)) -> (i16, i16) {
    let dc = |k: u16| crate::measure::ntc::k10_to_dc(k).clamp(-1000, 1000);
    let (lo, hi) = (dc(low_k10).max(lfp.0), dc(high_k10).min(lfp.1));
    if hi - lo < 200 { lfp } else { (lo, hi) }
}

/// The board's rated current (A, `config::write::bounds::BOARD_RATED_A`:
/// the 48200; the 48100 is 100 A and reads the current 2x high, TODO.md
/// "Board variants"). C's charge curve topped out at it (0x0801515E).
/// DVCC never asks for more in either direction, whatever the configured
/// currents say; `config::write::check` refuses them above it too.
pub const BOARD_RATED_A: u16 = crate::config::write::bounds::BOARD_RATED_A;
/// The most the board may be charged with (A,
/// `config::write::bounds::BOARD_CHARGE_A`, `board::MAX_CHARGE_CURRENT_A`):
/// DVCC's charge limit never asks for more.
pub const BOARD_CHARGE_A: u16 = crate::config::write::bounds::BOARD_CHARGE_A;

/// The cell stop (mV): no cell should pass it in a normal charge. 15 mV
/// below the cell high-voltage alarm (3550 mV on the development pack, 3500
/// factory) or the point where C's charge curve reaches 0 A (3550 mV for
/// LFP), whichever is lower. C picks the curve by chemistry: a cell OV
/// protection below 4100 mV means LFP (0x08014B2A). Its 0 A point still
/// latches C's cells-full stop in the 100 ms pass (`charge::cells_full`),
/// in every build.
pub fn dvcc_ceiling_mv(cfg: &BmsConfig) -> u16 {
    let curve = crate::charge::derating::curve_for(cfg.cell_ov_protection_mv);
    { cfg.cell_high_alarm_mv }
        .min(curve[3].threshold as u16)
        .saturating_sub(DVCC_CEILING_MARGIN_MV)
}

/// DVCC's absorption voltage per cell (mV) from the BMS config:
/// [`DVCC_ABSORPTION_CELL_MV`] where the cell stop leaves 35 mV of room,
/// else 35 mV below the cell stop, at least float + 50 mV. 3500 mV on the
/// development pack, 3450 mV with Seplos's factory config. The one rule for
/// [`dvcc_config`] and the SOC's full anchor ([`charge_cell_mv`]).
pub fn dvcc_absorption_cell_mv(cfg: &BmsConfig) -> u16 {
    DVCC_ABSORPTION_CELL_MV
        .min(dvcc_ceiling_mv(cfg).saturating_sub(35))
        .max(DVCC_FLOAT_CELL_MV + 50)
}

/// The charge voltage per cell (mV) this build asks the inverter for at the
/// top of a charge: DVCC's absorption ([`dvcc_absorption_cell_mv`]); with
/// `c-limits`, C's CVL (cfg+0xCA, 0.01 V for the pack, 57.6 V factory) over
/// the cells in series. The SOC's full anchor follows it
/// (`soc::system::full_anchor_mv`).
pub fn charge_cell_mv(cfg: &BmsConfig) -> u16 {
    #[cfg(not(feature = "c-limits"))]
    return dvcc_absorption_cell_mv(cfg);
    #[cfg(feature = "c-limits")]
    return ({ cfg.charge_request_voltage_10mv } as u32 * 10 / ({ cfg.cells_in_series } as u32).max(1))
        .min(u16::MAX as u32) as u16;
}

/// DVCC's parameters from the BMS config (the fields BMS-Studio edits) and
/// the OpenSeplos settings (`storage::settings`, Modbus 0xA000).
pub fn dvcc_config(cfg: &BmsConfig, settings: &Settings) -> DvccConfig {
    let discharge_request = { cfg.discharge_request_current_a } as i16; // stored negative
    let balance_window = { cfg.balance_stop_diff_mv };
    // C's charge curve, by chemistry (`dvcc_ceiling_mv`).
    #[cfg(feature = "c-limits")]
    let curve = crate::charge::derating::curve_for(cfg.cell_ov_protection_mv);
    let ceiling = dvcc_ceiling_mv(cfg);
    let max_charge = amps_to_da({ cfg.charge_request_current_a }.min(BOARD_CHARGE_A));
    // What CCL never exceeds on the highest cell: C's curve in the parity
    // build; else the backstop, 1C of the rated capacity to 0 A at the
    // ceiling (`derating::ChargeCurve`), not C's percentages of the 48200
    // board's 200 A.
    #[cfg(feature = "c-limits")]
    let charge_curve = crate::charge::derating::ChargeCurve::C(curve);
    #[cfg(not(feature = "c-limits"))]
    let charge_curve = crate::charge::derating::ChargeCurve::backstop(ceiling, cfg.rated_capacity_ah100, max_charge);
    let absorption = dvcc_absorption_cell_mv(cfg);
    DvccConfig {
        cells_in_series: { cfg.cells_in_series },
        max_cell_voltage_mv: absorption, // 3500 mV on the development pack, 3450 factory
        float_cell_voltage_mv: DVCC_FLOAT_CELL_MV,
        // Float after 15 min balanced (dbus-serialbattery: 900 s); back to
        // bulk below 90 % SOC (dbus-serialbattery 80 %, REC/diyBMS 95-96 %).
        float_transition_secs: 900,
        float_reset_soc: 900,
        max_charge_current: max_charge,
        max_discharge_current: amps_to_da(discharge_request.unsigned_abs().min(BOARD_RATED_A)),
        cell_ovp_mv: { cfg.cell_ov_protection_mv },
        cell_uvp_mv: { cfg.cell_uv_protection_mv }.saturating_add(DVCC_DCL_MARGIN_MV),
        cvl_ramp_per_sec: 10,
        ccl_ramp_per_sec: 50,
        ccl_rise_hold_secs: CCL_RISE_HOLD_SECS,
        dcl_ramp_per_sec: 50,
        float_max_spread_mv: if balance_window == 0 { 30 } else { balance_window },
        soc_taper: false, // near full, the cell curve and float limit the current
        max_absorption_secs: 7200,
        // Float as soon as the highest cell reaches the ceiling (3535 mV on
        // the development pack), before the alarm and C's cells-full stop.
        cell_stop_mv: ceiling,
        cell_stop_hold_secs: 600,
        charge_curve: Some(charge_curve),
        // CVL holds a runaway cell 15 mV below the ceiling: 3520 mV on the
        // development pack, Victron's own top-cell target (dbus-systemcalc dvcc.py,
        // Pylontech). In dvcc_sim a solar charger that runs 0.4 V above CVL
        // and ignores CCL (ESS feed-in) overshoots it by up to 9 mV.
        top_cell_target_mv: ceiling.saturating_sub(15),
        // C/20 from the rated capacity (cfg+0xB0, Ah × 100 -> 0.1 A).
        tail_current_da: ({ cfg.rated_capacity_ah100 } / 200) as u16,
        full_charge_interval_secs: FULL_CHARGE_INTERVAL_DAYS * 86_400,
        full_charge_request_secs: settings.full_charge_request_secs(),
        // The current limits reach 0 at the BMS's temperature alarms
        // (`alarms::temperature`), so DVCC stops before the BMS raises them,
        // and never later than the LFP limits (charge 0..55 °C, discharge
        // -20..65 °C). Real pack: charge 2.0 / 50.0 °C, discharge
        // -10.0 / 55.0 °C.
        charge_temp_zero_dc: temp_window(
            cfg.charge_temp_low_alarm,    // cfg+0x68
            cfg.charge_temp_high_alarm, // cfg+0x60
            (0, 550),
        ),
        discharge_temp_zero_dc: temp_window(
            cfg.discharge_temp_low_alarm,  // cfg+0x78
            cfg.discharge_temp_high_alarm, // cfg+0x70
            (-200, 650),
        ),
        dcl_soc_zero_permille: if cfg.function_switches & crate::config::switches::function::SOC_LOW_PROTECTION != 0 {
            { cfg.soc_low_protection }.saturating_add(DVCC_DCL_SOC_MARGIN_PERMILLE)
        } else {
            0
        },
    }
}

/// The system block's DVCC fields (bank mode, `bank::sysconfig::field`)
/// from a pack's DVCC config: what a new bank's block starts with
/// (`bank_link::fresh_block`), so turning bank mode on does not change how
/// the founding pack charges. Clamped into the block's bounds, which hold
/// every value `dvcc_config` derives for an LFP pack (a Li-ion config's
/// targets would be clamped; `dvcc_block_round_trips` checks the LFP ones).
pub fn dvcc_block_fields(d: &DvccConfig) -> [(u8, u16); 7] {
    use crate::bank::sysconfig::field;
    let absorption = d.max_cell_voltage_mv.clamp(3400, 3650);
    [
        (field::ABSORPTION_CELL_MV, absorption),
        (field::FLOAT_CELL_MV, d.float_cell_voltage_mv.clamp(3300, 3450.min(absorption - 1))),
        (field::ABSORPTION_MAX_MIN, (d.max_absorption_secs / 60).clamp(10, crate::bank::sysconfig::ABSORPTION_MAX_MIN_LIMIT)),
        (field::FLOAT_AFTER_BALANCED_S, d.float_transition_secs.min(3600)),
        (field::TAIL_CURRENT_DA, d.tail_current_da.min(500)),
        (field::TOP_CELL_TARGET_MV, if d.top_cell_target_mv == 0 { 0 } else { d.top_cell_target_mv.clamp(3400, 3650) }),
        (field::FLAGS, d.soc_taper as u16),
    ]
}

/// Bank mode: the system block's DVCC fields in force over what the pack
/// derives from its config. The rest stays the pack's own: the current
/// limits and their curve, the cell stop below its own alarm, the
/// temperature windows, the protection (`dvcc_config`).
///
/// The voltages are kept inside this pack's own limits, as `dvcc_config`
/// derives them: absorption at most 35 mV below its cell stop (the block
/// allows 3650 mV: CVL 58.4 V on 16 cells, above a 3600 mV cell OVP), float
/// at most the absorption, and the top-cell target at most 15 mV below the
/// cell stop; a target of 0 (no regulation) takes that value, so a block
/// cannot turn this pack's runaway-cell regulation off. "DVCC never asks for
/// more than the BMS's own limits" (`VICTRON_CVL.md`).
pub fn apply_dvcc_block(d: &mut DvccConfig, f: &[u16; crate::bank::sysconfig::FIELDS]) {
    use crate::bank::sysconfig::field;
    let at = |k: u8| f[k as usize];
    let absorption_max = d.cell_stop_mv.saturating_sub(35);
    let target_max = d.cell_stop_mv.saturating_sub(15);
    d.max_cell_voltage_mv = at(field::ABSORPTION_CELL_MV).min(absorption_max);
    d.float_cell_voltage_mv = at(field::FLOAT_CELL_MV).min(d.max_cell_voltage_mv);
    // Minutes; DVCC counts u16 seconds (the block allows 24 h, DVCC 18.2 h).
    d.max_absorption_secs = (at(field::ABSORPTION_MAX_MIN) as u32 * 60).min(u16::MAX as u32) as u16;
    d.float_transition_secs = at(field::FLOAT_AFTER_BALANCED_S);
    d.tail_current_da = at(field::TAIL_CURRENT_DA);
    d.top_cell_target_mv = match at(field::TOP_CELL_TARGET_MV) {
        0 => target_max,
        t => t.min(target_max),
    };
    d.soc_taper = at(field::FLAGS) & 1 != 0;
}

/// DVCC's inputs: cell, temperature, SOC and pack readings from the
/// runtime, and what the inverter sent.
pub fn dvcc_inputs(rt: &BmsRuntimeState, fb: &InverterFeedback) -> DvccInputs {
    let k10_to_dc = crate::measure::ntc::k10_to_dc_wrapping;
    DvccInputs::from_feedback(
        rt.max_cell_voltage,
        rt.min_cell_voltage,
        k10_to_dc(rt.min_temperature),
        k10_to_dc(rt.max_temperature),
        rt.soc_permille.clamp(0, 1000) as u16,
        fb,
    )
    .with_pack(
        rt.pack_voltage,
        rt.filtered_current_10ma / 10,
    )
}

/// The BMS's hard stops on top of DVCC, as C's limit code
/// (`compute_charge_discharge_limits`, 0x08014AC8):
/// - before the start-up window is over: no current at all (the MOSFETs
///   are off and the first readings may not be in; V1.5D sends 0 / 0 too);
/// - no charging while the charge MOSFET is forced off, the cells-full
///   latch is set, or an AFE or cell-difference failure is active;
/// - no discharging while the discharge MOSFET is forced off.
///
/// Tighter than C (it only lowers limits, the MOSFETs are as C's):
/// - no charging during any failure but the discharge-MOSFET one, no
///   discharging during any failure but the charge-MOSFET one: the failures
///   the fault evaluation forces that side off for (`protection::faults`).
///   C's charge curve stops only for AFE and cell difference; but C also
///   freezes the pack state during a failure, and a failure that starts
///   while discharging leaves the charge side unweighed (the charge MOSFET
///   on) until the state moves (`faults::update_charge_state`) or the pack
///   shuts down after 60 s: an NTC or aerosol failure did not stop CCL;
/// - `afe_stale` (`measure::afe::STALE`): no good cell read for 2 s, the
///   cell voltages are frozen; C's AFE failure follows only after ten
///   restarts and its 5 s delay, about 25 s.
pub fn gate_limits(rt: &BmsRuntimeState, ccl: u16, dcl: u16, afe_stale: bool) -> (u16, u16) {
    let m = rt.mosfet_flags;
    if m & mosfet::STARTUP_COMPLETE == 0 || afe_stale {
        return (0, 0);
    }
    let cells_full = rt.shutdown_flags & shutdown::CELLS_FULL != 0;
    let fail = rt.failure_flags;
    let ccl = if m & mosfet::CHARGE_FORCED_OFF != 0 || cells_full || fail & !failure::DISCHARGE_MOSFET != 0 {
        0
    } else {
        ccl
    };
    let dcl = if m & mosfet::DISCHARGE_FORCED_OFF != 0 || fail & !failure::CHARGE_MOSFET != 0 { 0 } else { dcl };
    (ccl, dcl)
}

#[cfg(test)]
mod tests {

    /// DVCC never asks for more than the board's rated current, whatever
    /// the configured currents say.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn board_rating_caps_the_configured_currents() {
        let mut c = BmsConfig::c_factory_default();
        c.charge_request_current_a = 180;
        c.discharge_request_current_a = (-180i16) as u16;
        let d = dvcc_config(&c, &Settings::DEFAULT);
        assert_eq!((d.max_charge_current, d.max_discharge_current), (1800, 1800));
        c.charge_request_current_a = 300;
        c.discharge_request_current_a = (-320i16) as u16;
        let d = dvcc_config(&c, &Settings::DEFAULT);
        assert_eq!((d.max_charge_current, d.max_discharge_current), (2000, 2000));
    }
    use super::*;
    use crate::comms::can::frames::tests::c_runtime;

    #[test]
    fn dvcc_config_follows_bms_config() {
        // Cell high-voltage alarm 3500 (C factory): ceiling 3485, absorption 3450.
        let d = dvcc_config(&BmsConfig::c_factory_default(), &Settings::DEFAULT);
        assert_eq!(d.max_charge_current, 800);
        assert_eq!(d.max_discharge_current, 800);
        assert_eq!(d.max_cell_voltage_mv, 3450);
        assert_eq!((d.cell_stop_mv, d.top_cell_target_mv), (3485, 3470));
        assert_eq!(d.float_max_spread_mv, 30);
        assert!(!d.soc_taper);
    }

    /// The SOC's full anchor follows the charge voltage: DVCC's absorption
    /// less 50 mV, from the same rule `dvcc_config` uses. Seplos's factory
    /// config (cell high-voltage alarm 3500): absorption 3450, anchor 3400;
    /// the development pack (alarm 3550): 3500, 3450, as the fixed anchor
    /// was. A BMS-Studio write of the alarm moves both.
    #[cfg(not(feature = "c-limits"))]
    #[test]
    fn full_anchor_follows_absorption() {
        use crate::soc::system::full_anchor_mv;
        let mut c = BmsConfig::c_factory_default();
        assert_eq!({ c.cell_high_alarm_mv }, 3500);
        assert_eq!(charge_cell_mv(&c), dvcc_config(&c, &Settings::DEFAULT).max_cell_voltage_mv);
        assert_eq!((charge_cell_mv(&c), full_anchor_mv(&c)), (3450, 3400));
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let real: BmsConfig = crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()]);
        assert_eq!(charge_cell_mv(&real), dvcc_config(&real, &Settings::DEFAULT).max_cell_voltage_mv);
        assert_eq!((charge_cell_mv(&real), full_anchor_mv(&real)), (3500, 3450));
        // The alarm written: 3480 -> absorption 3430, anchor 3380; 3650 ->
        // absorption 3500 (DVCC's most), anchor 3450; an empty config ->
        // absorption float + 50 = 3425, anchor 3375 (the lower bound).
        for (alarm, absorption, anchor) in [(3480, 3430, 3380), (3650, 3500, 3450), (0, 3425, 3375)] {
            c.cell_high_alarm_mv = alarm;
            assert_eq!((charge_cell_mv(&c), full_anchor_mv(&c)), (absorption, anchor), "alarm {alarm}");
        }
    }

    /// With `c-limits` the charge voltage is Seplos's CVL (57.6 V factory,
    /// 3600 per cell): the anchor stays at its upper bound, 3450.
    #[cfg(feature = "c-limits")]
    #[test]
    fn full_anchor_from_c_cvl() {
        let mut c = BmsConfig::c_factory_default();
        assert_eq!((charge_cell_mv(&c), crate::soc::system::full_anchor_mv(&c)), (3600, 3450));
        c.charge_request_voltage_10mv = 5520; // 55.2 V: 3450 per cell
        assert_eq!((charge_cell_mv(&c), crate::soc::system::full_anchor_mv(&c)), (3450, 3400));
        c.cells_in_series = 0;
        assert_eq!(crate::soc::system::full_anchor_mv(&c), 3450);
    }

    /// The development pack's config page (2026-11-25): alarm 3550, so absorption
    /// 3500 (56.0 V), stop 3535, top-cell target 3520, all below the alarm.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn dvcc_config_real_pack() {
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let cfg: BmsConfig = crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()]);
        assert_eq!({ cfg.cell_high_alarm_mv }, 3550);
        let d = dvcc_config(&cfg, &Settings::DEFAULT);
        assert_eq!(d.max_cell_voltage_mv, 3500);
        assert_eq!((d.cell_stop_mv, d.top_cell_target_mv), (3535, 3520));
        assert_eq!((d.max_charge_current, d.max_discharge_current), (1800, 1800));
        assert_eq!(d.tail_current_da, 145);
        assert_eq!(d.ccl_rise_hold_secs, 30);
        assert_eq!(d.cell_uvp_mv, 2750); // DCL 0 at 2750, taper from 2950
        assert_eq!(d.charge_temp_zero_dc, (20, 500));
        assert_eq!(d.discharge_temp_zero_dc, (-100, 550));
        let mut st = crate::charge::dvcc::DvccState::new();
        st.init(&d);
        assert_eq!(st.cvl, 560);
    }

    /// The charge curve DVCC never exceeds: the backstop from the pack (0 A
    /// at the cell stop, a C-rate of the rated capacity), not the board.
    /// 100 / 200 / 290 Ah: 100 / 200 / 290 A full, 30 / 60 / 87 A (0.3C)
    /// 50 mV below the stop; a 48100 board's 100 A configured changes only
    /// the configured maximum, not the backstop. No capacity: the
    /// configured current.
    #[cfg(not(feature = "c-limits"))]
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn dvcc_backstop_from_the_pack() {
        use crate::charge::derating::ChargeCurve;
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let real: BmsConfig = crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()]);
        let at = |cfg: &BmsConfig, mv: u16| {
            let d = dvcc_config(cfg, &Settings::DEFAULT);
            let Some(ChargeCurve::Backstop { stop_mv, full_da }) = d.charge_curve else { panic!("not the backstop") };
            assert_eq!(stop_mv, d.cell_stop_mv);
            (full_da, d.charge_curve.unwrap().limit_da(mv), d.max_charge_current)
        };
        assert_eq!(at(&real, 3485), (2900, 870, 1800));
        assert_eq!(at(&real, 3535), (2900, 0, 1800), "0 at the cell stop");
        for (ah100, board_a, want) in [(10_000u16, 100u16, (1000, 300, 1000)), (10_000, 200, (1000, 300, 2000)),
                                       (20_000, 100, (2000, 600, 1000)), (29_000, 100, (2900, 870, 1000))] {
            let mut c = real;
            c.rated_capacity_ah100 = ah100;
            c.charge_request_current_a = board_a;
            assert_eq!(at(&c, 3485), want, "{ah100} Ah x 100, {board_a} A");
        }
        let mut c = real;
        c.rated_capacity_ah100 = 0;
        assert_eq!(at(&c, 3485), (1800, 540, 1800));
        // The factory config: stop 3485 (alarm 3500).
        let d = dvcc_config(&BmsConfig::c_factory_default(), &Settings::DEFAULT);
        assert_eq!(d.charge_curve.unwrap().limit_da(d.cell_stop_mv), 0);
    }

    /// The parity build keeps C's curve.
    #[cfg(feature = "c-limits")]
    #[test]
    fn dvcc_c_curve_in_the_parity_build() {
        let d = dvcc_config(&BmsConfig::c_factory_default(), &Settings::DEFAULT);
        assert!(matches!(d.charge_curve, Some(crate::charge::derating::ChargeCurve::C(_))));
        assert_eq!(d.charge_curve.unwrap().limit_da(3450), 1000);
    }

    /// A block's voltages never take a pack past its own limits.
    #[test]
    fn dvcc_block_stays_inside_the_pack() {
        use crate::bank::sysconfig::{field, SystemBlock};
        let d = dvcc_config(&BmsConfig::c_factory_default(), &Settings::DEFAULT);
        let b = SystemBlock::defaults(1)
            .with_field(field::ABSORPTION_CELL_MV, 3650).unwrap()
            .with_field(field::TOP_CELL_TARGET_MV, 0).unwrap();
        let mut got = d;
        apply_dvcc_block(&mut got, &b.fields);
        assert_eq!(got.max_cell_voltage_mv, d.cell_stop_mv - 35);
        assert!(got.max_cell_voltage_mv < d.cell_ovp_mv);
        assert_eq!(got.top_cell_target_mv, d.cell_stop_mv - 15, "0 does not turn the regulation off");
        assert!(got.float_cell_voltage_mv <= got.max_cell_voltage_mv);
    }

    /// pack_sim F1: with "Under SOC protect" on (the development pack: the
    /// SOC low protection at 2 %, release 5 %), DVCC's DCL reaches 0 above
    /// the protection, so an inverter that follows DCL never trips it; off
    /// (the Seplos factory config), no SOC limit. The pack's own value
    /// stays in bank mode (`apply_dvcc_block` does not touch it; the bank's
    /// DCL is the lowest pack's, `bank::aggregate`).
    #[test]
    fn dcl_reaches_zero_above_the_soc_protection() {
        use crate::charge::dvcc::{DvccInputs, DvccState, DCL_SOC_TAPER_PERMILLE, DCL_SOC_RELEASE_PERMILLE};
        use crate::config::switches::function::SOC_LOW_PROTECTION;
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let real: BmsConfig = crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()]);
        assert_ne!(real.function_switches & SOC_LOW_PROTECTION, 0);
        let prot = { real.soc_low_protection };
        let d = dvcc_config(&real, &Settings::DEFAULT);
        let zero = prot + DVCC_DCL_SOC_MARGIN_PERMILLE;
        assert_eq!(d.dcl_soc_zero_permille, zero);
        let factory = BmsConfig::c_factory_default();
        assert_eq!(factory.function_switches & SOC_LOW_PROTECTION, 0);
        assert_eq!(dvcc_config(&factory, &Settings::DEFAULT).dcl_soc_zero_permille, 0);

        // Cells well above the voltage taper, 25 °C: only the SOC limits.
        let mut st = DvccState::new();
        st.init(&d);
        let max = d.max_discharge_current;
        let dcl = |st: &mut DvccState, soc: u16, current_da: i16| {
            let i = DvccInputs::from_feedback(3250, 3250, 250, 250, soc, &InverterFeedback::new()).with_pack(5200, current_da);
            for _ in 0..120 {
                st.update(&d, &i);
            }
            st.dcl
        };
        assert_eq!(dcl(&mut st, 500, 0), max);
        assert_eq!(dcl(&mut st, zero + DCL_SOC_TAPER_PERMILLE, -100), max);
        assert_eq!(dcl(&mut st, zero + DCL_SOC_TAPER_PERMILLE / 2, -100), max / 2);
        assert_eq!(dcl(&mut st, zero + 1, -10), max / DCL_SOC_TAPER_PERMILLE);
        assert_eq!(dcl(&mut st, zero, -10), 0);
        // Below the zero point, and above the protection, DCL is 0.
        assert_eq!(dcl(&mut st, prot, 0), 0);
        // Held at 0 while the estimate creeps up at rest...
        assert_eq!(dcl(&mut st, zero + DCL_SOC_RELEASE_PERMILLE - 1, 0), 0);
        // ...until it is clearly back up, or the pack charges.
        assert!(dcl(&mut st, zero + DCL_SOC_RELEASE_PERMILLE, 0) > 0);
        assert_eq!(dcl(&mut st, zero, 0), 0);
        assert!(dcl(&mut st, zero + 5, 50) > 0);

        // Bank mode keeps the pack's own SOC zero point.
        let mut got = d;
        apply_dvcc_block(&mut got, &crate::bank::sysconfig::SystemBlock::defaults(1).fields);
        assert_eq!(got.dcl_soc_zero_permille, zero);
    }

    /// A new bank's block from the pack's own DVCC config, put back over
    /// it: the same config, so turning bank mode on changes nothing (the
    /// factory config, the development pack's page).
    #[test]
    fn dvcc_block_round_trips() {
        use crate::bank::sysconfig::SystemBlock;
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let real: BmsConfig = crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()]);
        for cfg in [BmsConfig::c_factory_default(), real] {
            let d = dvcc_config(&cfg, &Settings::DEFAULT);
            let mut b = SystemBlock::defaults(1);
            for (f, v) in dvcc_block_fields(&d) {
                b = b.with_field(f, v).expect("in the block's bounds");
            }
            let mapped = |d: &DvccConfig| {
                (d.max_cell_voltage_mv, d.float_cell_voltage_mv, d.max_absorption_secs, d.float_transition_secs,
                 d.tail_current_da, d.top_cell_target_mv, d.soc_taper)
            };
            let mut back = d;
            back.max_cell_voltage_mv = 0;
            back.float_cell_voltage_mv = 0;
            back.max_absorption_secs = 0;
            back.float_transition_secs = 0;
            back.top_cell_target_mv = 0;
            back.tail_current_da = 0;
            back.soc_taper = true;
            apply_dvcc_block(&mut back, &b.fields);
            assert_eq!(mapped(&back), mapped(&d), "round trip");
        }
        let d = dvcc_config(&real, &Settings::DEFAULT);
        let f = dvcc_block_fields(&d);
        assert_eq!(f.map(|x| x.1), [3500, 3375, 120, 900, 145, 3520, 0], "the development pack: absorption 3500, not 3650");
    }

    #[test]
    fn temp_window_falls_back_on_a_broken_config() {
        assert_eq!(temp_window(2751, 3231, (0, 550)), (20, 500));
        assert_eq!(temp_window(2631, 3381, (0, 550)), (0, 550)); // clamped to LFP
        assert_eq!(temp_window(0, 0, (0, 550)), (0, 550));
        assert_eq!(temp_window(3000, 3010, (0, 550)), (0, 550)); // < 20 °C apart
    }

    #[test]
    fn dvcc_idle_limits_and_gates() {
        let cfg = dvcc_config(&BmsConfig::c_factory_default(), &Settings::DEFAULT);
        let mut st = crate::charge::dvcc::DvccState::new();
        st.init(&cfg);
        let mut rt = c_runtime();
        st.update(&cfg, &dvcc_inputs(&rt, &InverterFeedback::new()));
        assert_eq!((st.cvl, st.ccl, st.dcl), (552, 800, 800)); // 55.2 V absorption, 80 A
        rt.mosfet_flags = 0;
        assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false), (0, 0), "start-up window not over");
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false), (800, 800));
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::CHARGE_FORCED_OFF;
        assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false), (0, 800));
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::DISCHARGE_FORCED_OFF;
        assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false), (800, 0));
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.shutdown_flags = shutdown::CELLS_FULL;
        assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false), (0, 800), "cells full");
        rt.shutdown_flags = 0;
        rt.failure_flags = failure::AFE;
        assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false), (0, 0), "AFE failure");
    }

    /// Tighter than C: every failure stops the side the fault evaluation
    /// stops for it, whatever the pack state; a stale AFE stops both.
    #[test]
    fn failures_and_a_stale_afe_zero_the_limits() {
        let mut rt = c_runtime();
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.pack_state = crate::config::status_bits::state::DISCHARGING;
        assert_eq!(gate_limits(&rt, 800, 800, false), (800, 800));
        assert_eq!(gate_limits(&rt, 800, 800, true), (0, 0), "AFE stale");
        for (f, want) in [
            (failure::NTC, (0, 0)),
            (failure::AEROSOL, (0, 0)),
            (failure::CELL_DIFFERENCE, (0, 0)),
            (failure::CHARGE_MOSFET, (0, 800)),
            (failure::DISCHARGE_MOSFET, (800, 0)),
        ] {
            rt.failure_flags = f;
            assert_eq!(gate_limits(&rt, 800, 800, false), want, "failure {f:#04x}");
        }
    }

    /// The cold limit (`charge::ccl::cold_limit_da`) next to DVCC's
    /// temperature window on the development pack (0 A at its 2 °C alarm, full 10
    /// °C above, of 180 A; 290 Ah), at 1-15 °C: the window is the lower
    /// everywhere (by 1 A from 5 to 10 °C), so on this pack the cold limit
    /// changes nothing; it binds with a colder alarm, a higher configured
    /// current or a smaller capacity.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn the_cold_limit_and_the_temperature_window() {
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(p).unwrap();
        let cfg: BmsConfig = crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()]);
        let d = dvcc_config(&cfg, &Settings::DEFAULT);
        use crate::charge::dvcc::ccl_part::{COLD, TEMPERATURE};
        let mut got = std::vec::Vec::new();
        for t in [10i16, 30, 50, 80, 100, 120, 150] {
            let mut st = crate::charge::dvcc::DvccState::new();
            st.init(&d);
            let mut rt = c_runtime();
            rt.min_temperature = (2731 + t) as u16;
            rt.max_temperature = (2731 + t) as u16;
            let mut i = dvcc_inputs(&rt, &InverterFeedback::new());
            i.ccl_cold_da = crate::charge::ccl::cold_limit_da(t, cfg.rated_capacity_ah100);
            st.update(&d, &i);
            got.push((t, st.ccl_parts[TEMPERATURE as usize], st.ccl_parts[COLD as usize]));
        }
        assert_eq!(got, [(10, 0, 348), (30, 180, 464), (50, 540, 580), (80, 1080, 1102), (100, 1440, 1450), (120, 1800, 2030), (150, 1800, u16::MAX)]);
    }

    #[test]
    fn dvcc_blocks_charging_below_zero_celsius() {
        let cfg = dvcc_config(&BmsConfig::c_factory_default(), &Settings::DEFAULT);
        let mut st = crate::charge::dvcc::DvccState::new();
        st.init(&cfg);
        let mut rt = c_runtime();
        rt.max_cell_voltage = 3300;
        rt.min_cell_voltage = 3290;
        rt.min_temperature = 2721; // -1.0 °C
        rt.max_temperature = 2741;
        for _ in 0..30 {
            st.update(&cfg, &dvcc_inputs(&rt, &InverterFeedback::new()));
        }
        assert_eq!(st.ccl, 0);
        assert!(st.dcl > 0);
    }
}

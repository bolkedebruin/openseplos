//! Scenarios for `charge::ccl` with the learner and DVCC in the loop (host
//! tests; `src/charge/CCL_TESTPLAN.md`): faulty learner inputs, and the
//! limit chain as the CAN task runs it (`ccl::Runner`, `dvcc`,
//! `can::limits::gate_limits`).

use crate::charge::ccl::{self, reason, state, Runner};
use crate::charge::dvcc::{ccl_part, DvccState};
use crate::comms::can::limits::{dvcc_config, dvcc_inputs, gate_limits};
use crate::config::status_bits::{mosfet, voltage};
use crate::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use crate::outputs::balance_learn::{rejected, t_band, Learned, Learner, Sample, UNKNOWN_I16};

/// The development pack's config page (16S, 290 Ah, 180 A, OVP 3600, top-cell
/// target 3520, cell stop 3535).
fn pack() -> BmsConfig {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
    let flash = std::fs::read(p).unwrap();
    crate::shared::from_bytes(&flash[..core::mem::size_of::<BmsConfig>()])
}

/// What a fault does to one second's reading: (cells mV, current 10 mA).
type Fault<'a> = &'a dyn Fn(u32, &mut [u16; 16], &mut i32);

/// The learner over `windows` 600 s windows on the plateau at 12 °C: 16
/// cells of `r_uohm` (cell c `rel[c]` more), +40 A for 37 s and -10 A for
/// 23 s each minute, the charge moving them up 1 mV per 4000 A·s; `fault`
/// changes what the BMS reads, `paused` / `bleeding` per second.
fn learn(windows: u32, r_uohm: &dyn Fn(u32) -> f64, rel: [f64; 16], fault: Fault, paused: &dyn Fn(u32) -> bool, bleeding: &dyn Fn(u32) -> u16) -> Learned {
    let mut l = Learner::new();
    l.restore(None);
    let mut q = 0i64;
    for t in 0..windows * 600 + 1 {
        let mut i = if t % 60 < 37 { 4000 } else { -1000 };
        q += i as i64;
        let drift = (q / 400_000) as f64;
        let r = r_uohm(t / 600);
        let mut cells: [u16; 16] = core::array::from_fn(|c| (3300.0 + drift + i as f64 * (r + rel[c]) / 100_000.0).round() as u16);
        fault(t, &mut cells, &mut i);
        l.tick(&Sample { t, current_10ma: i, cells_mv: &cells, bleeding: bleeding(t), epoch: None, temp_deci_c: Some(120), paused: paused(t) });
    }
    *l.learned()
}

fn rel() -> [f64; 16] {
    core::array::from_fn(|c| [-30.0, 20.0, 0.0, 50.0, -20.0, 10.0, -40.0, 120.0, 60.0, -10.0, 0.0, -50.0, 10.0, 0.0, -90.0, -30.0][c])
}

const NONE: Fault = &|_, _, _| {};
const NO: &dyn Fn(u32) -> bool = &|_| false;
const NO_BLEED: &dyn Fn(u32) -> u16 = &|_| 0;

fn model(l: &Learned) -> ccl::RModel {
    let mut m = ccl::RModel::new();
    let mut base = [UNKNOWN_I16; 16];
    m.update(l, 29_000, Some(t_band(120)), Some(&mut base));
    m
}

/// The reference: 1000 µΩ, the band Active within a few %, every cell's
/// relative resistance close.
#[test]
fn clean_learning() {
    let l = learn(12, &|_| 1000.0, rel(), NONE, NO, NO_BLEED);
    let m = model(&l);
    let b = m.bands[2];
    assert_eq!((b.state, b.reasons), (state::ACTIVE, 0), "{b:?}");
    assert!((b.applied as i32 - 1000).abs() < 30, "{b:?}");
    for c in 0..16 {
        let want = rel()[c] - rel().iter().sum::<f64>() / 16.0;
        assert!((l.r_uohm[c] as f64 - want).abs() < 15.0, "cell {c}: {} vs {want}", l.r_uohm[c]);
        assert_eq!(m.cell_state[c], state::ACTIVE);
    }
    assert_eq!(l.rejected, [0; 4]);
}

/// A cell that reads 20 mV high all the time: no resistance (the slope
/// against current does not see an offset).
#[test]
fn an_offset_is_not_resistance() {
    let l = learn(12, &|_| 1000.0, rel(), &|_, c, _| c[4] += 20, NO, NO_BLEED);
    let clean = learn(12, &|_| 1000.0, rel(), NONE, NO, NO_BLEED);
    assert!((l.r_uohm[4] - clean.r_uohm[4]).abs() <= 3, "{} vs {}", l.r_uohm[4], clean.r_uohm[4]);
    assert!((l.r_abs_uohm[2] as i32 - clean.r_abs_uohm[2] as i32).abs() <= 5);
    assert_eq!(model(&l).cell_state[4], state::ACTIVE);
}

/// A current reading 10 % high: every resistance 9 % low (the safe side
/// for the correction), still believed; the correction stays within the
/// cap whatever the gain.
#[test]
fn a_current_gain_error_scales_the_resistance() {
    let l = learn(12, &|_| 1000.0, rel(), &|_, _, i| *i = *i * 11 / 10, NO, NO_BLEED);
    let r = l.r_abs_uohm[2] as f64;
    assert!((r - 1000.0 / 1.1).abs() < 30.0, "{r}");
    assert_eq!(model(&l).bands[2].state, state::ACTIVE);
}

/// A stuck cell voltage: its relative resistance is minus the average
/// cell's, beyond half of it: that cell is Rejected, the others not.
#[test]
fn a_stuck_cell_is_rejected() {
    let l = learn(12, &|_| 1000.0, rel(), &|_, c, _| c[6] = 3300, NO, NO_BLEED);
    let m = model(&l);
    assert!(l.r_uohm[6] < -800, "{}", l.r_uohm[6]);
    assert_eq!((m.cell_state[6], m.cell_reasons[6]), (state::REJECTED, reason::OUT_OF_RANGE));
    assert_eq!(m.cell_state[7], state::ACTIVE);
}

/// Windows that scatter (0.5, 1.5, 0.5 ... mΩ): the band's spread is
/// beyond 25 %: Rejected (inconsistent), and the limit is the backstop on
/// the raw voltage.
#[test]
fn scattered_windows_are_not_believed() {
    let l = learn(12, &|w| if w % 2 == 0 { 500.0 } else { 1500.0 }, [0.0; 16], NONE, NO, NO_BLEED);
    let m = model(&l);
    assert_eq!(m.bands[2].state, state::REJECTED, "{:?} spread {}", m.bands[2], l.r_abs_spread_uohm[2]);
    assert_ne!(m.bands[2].reasons & reason::INCONSISTENT, 0);
    let cfg = ccl::Config { ir: ccl::IrMode::Auto, curve: Some(crate::charge::ccl::tests::BACKSTOP), top_target_mv: 3520, sop_target_mv: 3530, max_da: 1800 };
    let o = ccl::limits(&cfg, &ccl::Inputs { cells_mv: &[3450; 16], current_da: 1000, temp_mean_dc: Some(120), paused: false, pending_dmv: 0 }, &m);
    assert_eq!((o.curve, o.sop, o.mode), (o.raw, u16::MAX, ccl::mode::RAW));
}

/// A band that jumps from 1.0 to 1.6 mΩ (a loosened busbar on every cell,
/// or a sensor fault): the learner's median follows after 5 windows, the
/// model holds the old value 2 windows more and flags it.
#[test]
fn a_band_that_jumps() {
    let mut m = ccl::RModel::new();
    let mut l = Learner::new();
    l.restore(None);
    let mut q = 0i64;
    let mut seen = Vec::new();
    for t in 0..24 * 600 + 1u32 {
        let i = if t % 60 < 37 { 4000 } else { -1000 };
        q += i as i64;
        let r = if t / 600 < 12 { 1000.0 } else { 1600.0 };
        // The charge moves the cells 1 mV per 40 000 A·s here, so 24
        // windows stay on the plateau.
        let cells = [(3300.0 + (q / 4_000_000) as f64 + i as f64 * r / 100_000.0).round() as u16; 16];
        l.tick(&Sample { t, current_10ma: i, cells_mv: &cells, bleeding: 0, epoch: None, temp_deci_c: Some(120), paused: false });
        if t % 600 == 1 {
            m.update(l.learned(), 29_000, Some(2), None);
            seen.push((l.learned().r_abs_uohm[2], m.bands[2].applied, m.bands[2].reasons & reason::CHANGED_FAST != 0));
        }
    }
    let first_new = seen.iter().position(|s| s.0 > 1300).unwrap();
    let applied_new = seen.iter().position(|s| s.1 > 1300).unwrap();
    assert_eq!(applied_new - first_new, 2, "{seen:?}");
    assert!(seen[first_new].2 && seen[first_new + 1].2, "flagged while held: {seen:?}");
    assert_eq!(m.bands[2].state, state::ACTIVE);
}

/// Windows during a protection, or with a cell bleeding, are dropped and
/// counted.
#[test]
fn paused_and_bleeding_windows_are_dropped() {
    let l = learn(6, &|_| 1000.0, rel(), NONE, &|t| (600..1200).contains(&t), &|t| if (1800..1900).contains(&t) { 1 << 5 } else { 0 });
    assert_eq!((l.rejected[rejected::PAUSED], l.rejected[rejected::BLEEDING]), (1, 1), "{:?}", l.rejected);
    assert_eq!(l.r_abs_windows, 4);
}

/// The CAN task's chain at 100 and 150 A on the plateau (1.0 mΩ learned,
/// the development pack's config): the new CCL is above the old (the OVP taper
/// and the backstop on the raw voltage: 153 A by the OVP taper, 107.3 A by
/// the backstop at 3480 mV); at 150 A the OVP taper on the voltage less the
/// cap (30 mV) holds it below 180 A. (With C's curve on the raw voltage,
/// before the backstop: 153 / 64 A, and 180 / 100 A compensated.)
#[cfg(not(feature = "c-limits"))] // the default build's backstop (`dvcc_config`)
#[test]
#[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
fn high_current_bulk() {
    let cfg = pack();
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let l = crate::charge::ccl::tests::learned(16, &[(2, 1000)], &[0; 16]);
    // Old at 150 A: the top-cell curve on the raw 3480 mV (no I x R known).
    for (amps, old_want, new_want) in [(100i32, 1530, 1800), (150, 306, 1350)] {
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.cell_voltages = [(3330 + amps) as u16; 16]; // OCV 3330 + I x 1 mΩ
        rt.max_cell_voltage = rt.cell_voltages[0];
        rt.min_cell_voltage = rt.cell_voltages[0];
        (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (2851, 2851, 2851); // 12 °C
        rt.pack_current = (amps * 100) as i16;
        rt.filtered_current_10ma = rt.pack_current;
        rt.soc_permille = 700;
        let fb = InverterFeedback::new();
        let mut ccls = [0u16; 2];
        // Old: the backstop on the raw voltage (IR mode off: what DVCC does
        // without the runner's limits); new: the runner (auto). Not by
        // `IR_MODE`: the tests run in parallel and the others read it.
        let mut r = Runner::new();
        r.step(&rt, &l, &d, cfg.rated_capacity_ah100, false, 0, None);
        for (k, i) in [dvcc_inputs(&rt, &fb), r.apply(dvcc_inputs(&rt, &fb))].into_iter().enumerate() {
            let mut st = DvccState::new();
            st.init(&d);
            st.update(&d, &i);
            ccls[k] = gate_limits(&rt, st.ccl, st.dcl, false).0;
        }
        assert_eq!(ccls, [old_want, new_want], "{amps} A");
    }
}

/// A protection: CCL 0 whatever the limits, and no correction (paused).
#[test]
fn protection_gives_zero() {
    let cfg = pack();
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let l = crate::charge::ccl::tests::learned(16, &[(2, 1000)], &[0; 16]);
    let mut rt: BmsRuntimeState = crate::shared::zeroed();
    rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::CHARGE_FORCED_OFF;
    rt.voltage_flags = voltage::CELL_OVER_VOLTAGE;
    rt.cell_voltages = [3400; 16];
    (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (2851, 2851, 2851);
    rt.pack_current = 5000;
    let mut r = Runner::new();
    r.step(&rt, &l, &d, cfg.rated_capacity_ah100, false, 0, None);
    assert_eq!(r.out.mode, ccl::mode::RAW, "paused: the backstop on the raw voltage");
    let mut st = DvccState::new();
    st.init(&d);
    st.update(&d, &r.apply(dvcc_inputs(&rt, &InverterFeedback::new())));
    assert_eq!(gate_limits(&rt, st.ccl, st.dcl, false).0, 0);
    // A stale AFE: no correction either, and 0.
    rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
    rt.voltage_flags = 0;
    r.step(&rt, &l, &d, cfg.rated_capacity_ah100, true, 0, None);
    assert_eq!(r.out.mode, ccl::mode::RAW);
    assert_eq!(gate_limits(&rt, 1800, 1800, true), (0, 0));
}

/// No data in the band (or none at all): the backstop on the raw voltage
/// (3460 mV: 75 mV below the stop, 0.65C = 188.5 A).
#[cfg(not(feature = "c-limits"))] // the default build's backstop (`dvcc_config`)
#[test]
fn no_data_falls_back_to_the_backstop() {
    let cfg = pack();
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let mut rt: BmsRuntimeState = crate::shared::zeroed();
    rt.cell_voltages = [3460; 16];
    (rt.avg_temperature, rt.min_temperature) = (2851, 2851);
    rt.pack_current = 10_000;
    for l in [Learned { cells: 16, ..Learned::EMPTY }, crate::charge::ccl::tests::learned(16, &[(4, 900)], &[0; 16])] {
        let mut r = Runner::new();
        r.step(&rt, &l, &d, cfg.rated_capacity_ah100, false, 0, None);
        assert_eq!((r.out.curve, r.out.raw, r.out.sop, r.out.mode), (1885, 1885, u16::MAX, ccl::mode::RAW));
    }
}

/// The cold limit through the runner: 0, 5, 10, 15 °C on 290 Ah, and a
/// DVCC limiter of its own.
#[test]
fn cold_pack() {
    let cfg = pack();
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let l = Learned { cells: 16, ..Learned::EMPTY };
    let mut got = Vec::new();
    for t in [0i16, 50, 100, 150] {
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.cell_voltages = [3300; 16];
        let k = (2731 + t) as u16;
        (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (k, k, k);
        let mut r = Runner::new();
        r.step(&rt, &l, &d, cfg.rated_capacity_ah100, false, 0, None);
        got.push(r.out.cold);
    }
    assert_eq!(got, [290, 580, 1450, u16::MAX]);
    // A pack with its charge low alarm at 0 °C and 1C configured: at 5 °C
    // the cold limit binds.
    let mut d0 = d;
    d0.charge_temp_zero_dc = (0, 500);
    d0.max_charge_current = 2900;
    let mut rt: BmsRuntimeState = crate::shared::zeroed();
    rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
    rt.cell_voltages = [3300; 16];
    (rt.max_cell_voltage, rt.min_cell_voltage) = (3300, 3300);
    (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (2781, 2781, 2781);
    rt.soc_permille = 500;
    let mut r = Runner::new();
    r.step(&rt, &l, &d0, cfg.rated_capacity_ah100, false, 0, None);
    let mut st = DvccState::new();
    st.init(&d0);
    st.update(&d0, &r.apply(dvcc_inputs(&rt, &InverterFeedback::new())));
    assert_eq!((st.ccl_binding, st.ccl), (ccl_part::COLD, 580));
}

/// One 600 s window of the plateau cycle (+40 A 37 s, -10 A 23 s each
/// minute) at `r_uohm` per cell, 12 °C, from `*t` on; the model looks once
/// a second.
fn window(l: &mut Learner, m: &mut ccl::RModel, t: &mut u32, r_uohm: f64) {
    for _ in 0..600 {
        let i = if *t % 60 < 37 { 4000 } else { -1000 };
        let cells = [(3300.0 + i as f64 * r_uohm / 100_000.0).round() as u16; 16];
        l.tick(&Sample { t: *t, current_10ma: i, cells_mv: &cells, bleeding: 0, epoch: None, temp_deci_c: Some(120), paused: false });
        m.update(l.learned(), 29_000, Some(2), None);
        *t += 1;
    }
}

/// Finding 1 (review 2026-12-06): the band's lifetime count (u8) saturates
/// at 255 windows (two weeks in the development pack's 10-15 °C band); the model
/// must still see each new window, so a move of the learner's median is
/// held and flagged ("changed fast") and then followed.
#[test]
fn a_saturated_band_still_follows() {
    let mut stored = Learned { cells: 16, r_windows: 300, ..Learned::EMPTY };
    (stored.r_abs_uohm[2], stored.r_abs_count[2], stored.r_abs_spread_uohm[2]) = (1000, 250, 40);
    stored.r_uohm = [0; 16];
    let mut l = Learner::new();
    l.restore(Some(stored));
    let mut m = ccl::RModel::new();
    let mut t = 0;
    for _ in 0..12 {
        window(&mut l, &mut m, &mut t, 1000.0);
    }
    assert_eq!(l.learned().r_abs_count[2], 255, "saturated");
    assert_eq!(m.bands[2].state, state::ACTIVE);
    assert!((m.bands[2].applied as i32 - 1000).abs() < 30, "{:?}", m.bands[2]);
    let mut flagged = false;
    for _ in 0..12 {
        window(&mut l, &mut m, &mut t, 1500.0);
        flagged |= m.bands[2].reasons & reason::CHANGED_FAST != 0;
    }
    assert_eq!(l.learned().r_abs_count[2], 255);
    assert!(flagged, "the jump is flagged");
    assert!((m.bands[2].applied as i32 - 1500).abs() < 45, "followed: {:?}", m.bands[2]);
}

/// Finding 2 (review 2026-12-06): after a restart (or a firmware update)
/// the learner's median is the stored value plus the few new windows. The
/// band and the cells stay Learning (the backstop on the raw voltage) until
/// 9 windows of this run are in, also for a record from before the spread
/// was stored (spread 0); then Active on what this run measured.
#[test]
fn a_restart_relearns_before_it_is_believed() {
    for spread in [40, 0] {
        let mut stored = Learned { cells: 16, r_windows: 50, ..Learned::EMPTY };
        (stored.r_abs_uohm[2], stored.r_abs_count[2], stored.r_abs_spread_uohm[2]) = (1000, 50, spread);
        stored.r_uohm = core::array::from_fn(|c| [10, -10][c % 2]);
        let mut l = Learner::new();
        l.restore(Some(stored));
        let mut m = ccl::RModel::new();
        m.update(l.learned(), 29_000, Some(2), None);
        assert_eq!(m.bands[2].state, state::LEARNING, "spread {spread}: the stored value alone");
        let mut t = 0;
        for w in 0..=9 {
            // (The w-th window closes in the next call's first second.)
            window(&mut l, &mut m, &mut t, 1400.0);
            assert_eq!(l.learned().r_abs_fresh[2], w);
            let want = if w < 9 { state::LEARNING } else { state::ACTIVE };
            assert_eq!(m.bands[2].state, want, "spread {spread}, window {w}: {:?}", m.bands[2]);
            assert_eq!(m.cell_state[0], want, "spread {spread}, window {w}");
            if w < 9 {
                let o = ccl::limits(&crate::charge::ccl::tests::cfg(),
                    &ccl::Inputs { cells_mv: &[3450; 16], current_da: 1000, temp_mean_dc: Some(120), paused: false, pending_dmv: 0 }, &m);
                assert_eq!((o.curve, o.sop, o.mode), (o.raw, u16::MAX, ccl::mode::RAW));
            }
        }
        assert!((m.bands[2].applied as i32 - 1400).abs() < 40, "{:?}", m.bands[2]);
    }
}

/// Finding 4 (review 2026-12-06): the reset (Modbus 0xA00B, after a busbar
/// repair) with a CAN step between the Modbus write and the BMS task's
/// pass. The CAN step must not take the old relative resistances as new
/// baselines: the reset forgets the learner's values and the baselines in
/// one step, so afterwards both are gone and stay gone until 9 new
/// windows.
#[test]
fn a_reset_forgets_the_baselines_too() {
    use crate::outputs::balance_learn::REPORT;
    let _g = crate::shared::test_statics(); // balance_learn::REPORT, ccl::BASELINE
    let cfg = pack();
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let mut l = Learner::new();
    l.restore(None);
    let mut m = ccl::RModel::new();
    let mut t = 0;
    let mut rel = [0.0; 16];
    rel[5] = 300.0; // a loose busbar on cell 6, repaired below
    for _ in 0..11 {
        for _ in 0..600 {
            let i = if t % 60 < 37 { 4000 } else { -1000 };
            let cells: [u16; 16] = core::array::from_fn(|c| (3300.0 + i as f64 * (1000.0 + rel[c]) / 100_000.0).round() as u16);
            l.tick(&Sample { t, current_10ma: i, cells_mv: &cells, bleeding: 0, epoch: None, temp_deci_c: Some(120), paused: false });
            t += 1;
        }
    }
    m.update(l.learned(), 29_000, Some(2), None);
    assert_eq!(m.cell_state[5], state::ACTIVE);
    let mut rt: BmsRuntimeState = crate::shared::zeroed();
    rt.cell_voltages = [3350; 16];
    (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (2851, 2851, 2851);
    let mut r = Runner::new();
    // The CAN task's step (`can::task::ccl_step`).
    let can_step = |r: &mut Runner| {
        let rep = REPORT.get();
        if ccl::BASELINE.with(|b| r.step(&rt, &rep, &d, cfg.rated_capacity_ah100, false, 0, Some(b))) {
            ccl::SAVE_REQ.store(true, core::sync::atomic::Ordering::Release);
        }
    };
    // Before the repair: the baselines are the loose busbar's.
    REPORT.set(*l.learned());
    ccl::BASELINE.set([UNKNOWN_I16; 16]);
    can_step(&mut r);
    let before = ccl::BASELINE.get();
    assert!(before[5] > 200, "{before:?}");
    // The Modbus write, then a CAN step before the BMS task's pass, then the
    // pass, then CAN steps.
    ccl::request_reset();
    can_step(&mut r);
    assert!(ccl::reset_resistance(&mut l));
    assert!(!ccl::reset_resistance(&mut l), "once");
    for _ in 0..3 {
        can_step(&mut r);
    }
    assert_eq!(ccl::BASELINE.get(), [UNKNOWN_I16; 16], "no old value taken as a baseline");
    assert!(ccl::SAVE_REQ.load(core::sync::atomic::Ordering::Acquire), "saved");
    assert_eq!((r.model.cell_state[5], r.model.bands[2].state), (state::LEARNING, state::LEARNING));
}

/// The current and the cells through the BMS's own filters (the 2 s
/// current mean `measure::current::CurrentFilter`, the flow bits, the cell
/// chain `measure::cell_filter` with its step limits) every 100 ms, the
/// runner once a second, for a profile of current steps (A, seconds) at
/// OCV 3400 mV, 1 mΩ per cell, 12 °C. `filtered`: the runner given the
/// filtered current rt+0x8B in place of rt+0x02 (the same mean, but 0
/// while the pack state is not charging or discharging). Gives, over the profile, the most the state-of-power
/// limit was above the one from the true OCV (0.1 A, both under the cap)
/// and the seconds it was more than 2 A above, and the most the
/// correction took off beyond the I x R in the cell seen (mV; with 950 of
/// 1000 µΩ it takes off less when the two agree).
fn skew(profile: &[(i32, u32)], filtered: bool) -> (i32, u32, i32) {
    use crate::measure::cell_filter::CellFilter;
    use crate::measure::current::{CurrentFilter, CurrentFlow};
    use crate::config::status_bits::state;
    let mut cfg = pack();
    (cfg.comp_res_lo_mohm, cfg.comp_res_hi_mohm) = (0, 0);
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let l = crate::charge::ccl::tests::learned(16, &[(2, 1000)], &[0; 16]);
    let mut rt: BmsRuntimeState = crate::shared::zeroed();
    (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (2851, 2851, 2851);
    rt.pack_state = state::IDLE;
    let (mut cf, mut flow, mut cells) = (CurrentFilter::new(), CurrentFlow::new(), CellFilter::new());
    let mut states = crate::protection::faults::ChargeStateCounters::default();
    let mut r = Runner::new();
    let (ocv, r_uohm) = (3400i32, 1000i32);
    let (mut worst_sop, mut over_s, mut worst_comp) = (i32::MIN, 0, i32::MIN);
    let mut tick = 0u32;
    for &(amps, secs) in profile {
        for _ in 0..secs * 10 {
            let i = amps * 100; // 10 mA
            rt.raw_cell_voltages = [(ocv + i * r_uohm / 100_000) as u16; 16];
            rt.current_cal_10ma = i as i16;
            let f = cf.update(i as i16, rt.pack_state & state::ACTIVE != 0);
            (rt.pack_current, rt.filtered_current_10ma) = (f.pack_current, f.filtered_current_10ma);
            cells.tick(&mut crate::alarms::Regs { rt: &mut rt, cfg: &cfg }, &[5000; 16]);
            // `BmsProcessor::track_current`: the pack state, the flow bits.
            let mut st = rt.pack_state;
            crate::protection::faults::update_charge_state(&mut st, rt.filtered_current_10ma, 0, &mut states);
            rt.pack_state = st;
            flow.tick(&mut crate::alarms::Regs { rt: &mut rt, cfg: &cfg });
            tick += 1;
            if tick % 10 != 0 {
                continue;
            }
            let mut seen = rt;
            if filtered {
                seen.pack_current = rt.filtered_current_10ma;
            }
            r.step(&seen, &l, &d, cfg.rated_capacity_ah100, false, 0, None);
            let o = r.out;
            if o.sop != u16::MAX {
                let room = (d.cell_stop_mv - ccl::SOP_MARGIN_MV) as i32 * 1000 - ocv * 1000;
                let truth = (room * 10 / 1050).clamp(0, o.sop_cap as i32);
                let over = o.sop as i32 - truth;
                worst_sop = worst_sop.max(over);
                over_s += (over > 20) as u32;
            }
            if o.v_comp_mv != 0 {
                let seen_ir = (rt.cell_voltages[o.comp_cell as usize] as i32 - ocv).max(0);
                worst_comp = worst_comp.max(o.comp_mv as i32 - seen_ir);
            }
        }
    }
    (worst_sop, over_s, worst_comp)
}

/// Finding 6 (review 2026-12-06): the current and the cell voltages out of
/// step. The review took rt+0x02 for an instantaneous current and asked
/// for the filtered one (rt+0x8B, DVCC's and the cell chain's). It is the
/// same 2 s mean (`measure::current::CurrentFilter`), only 0 while the
/// pack state is not charging or discharging, and that is the second in
/// which the cell chain's step limit holds the voltages back (5 mV a pass
/// while the state is idle, `cell_filter::step_limits`): where the
/// current turns from discharge (or rest) to charge, rt+0x02 gives no
/// correction then, the filtered current takes I x R off a voltage that
/// does not have it yet. So the runner keeps rt+0x02; this pins why.
#[test]
#[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
fn current_and_voltage_skew() {
    // The steps: from rest to 100 A, down to 20 A, up to 120 A, from -50 A
    // discharge to +120 A, off (the cells stay below the stop).
    let profile = [(0, 30), (100, 30), (20, 30), (120, 30), (-50, 30), (120, 30), (0, 30)];
    let now = skew(&profile, false);
    let filtered = skew(&profile, true);
    println!("SoP above the true OCV's (0.1 A, s > 2 A), correction beyond the I x R seen (mV): rt+0x02 {now:?}, rt+0x8B {filtered:?}");
    // rt+0x02: where the current turns from discharge to charge the state
    // of power is up to ~18 A high for one second (the voltage still
    // lags; DVCC ramps a rise, the cap holds); the correction never takes
    // off more than the I x R in the cell seen.
    assert!(now.0 <= 200 && now.1 <= 1 && now.2 <= 0, "{now:?}");
    // rt+0x8B: ~50 A high, and the full cap (30 mV) taken off a cell that
    // does not carry it.
    assert!(filtered.0 > now.0 && filtered.2 > 0, "{filtered:?}");
}

/// DVCC's target (the lowest limiter) for `rt`: with the runner `r`
/// (stepped already) or, with None, the curve on the raw voltage (IR mode
/// off) and the cold limit of `cold`.
fn target(d: &crate::charge::dvcc::DvccConfig, rt: &BmsRuntimeState, r: Option<&Runner>, cold: u16) -> u16 {
    let mut i = dvcc_inputs(rt, &InverterFeedback::new());
    match r {
        Some(r) => i = r.apply(i),
        None => i.ccl_cold_da = cold,
    }
    let mut st = DvccState::new();
    st.init(d);
    st.update(d, &i);
    *st.ccl_parts.iter().min().unwrap()
}

/// The property, on random packs (200 000 cases, a fixed seed): cells,
/// current, a learned model (any R, spread and relative R, Active),
/// any polarization. From the top-cell target up DVCC's target with
/// `ccl` is never above the one on the raw voltage (the backstop; C's
/// curve in the `c-limits` build); below it never above the one on the
/// cells 30 mV lower (the cap).
#[test]
fn random_never_above_the_backstop() {
    let cfg = pack();
    let d = dvcc_config(&cfg, &crate::storage::settings::Settings::DEFAULT);
    let mut seed: u64 = 0x1234_5678;
    let mut rnd = |n: u64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed % n
    };
    let (mut at_top, mut below) = (0, 0);
    for case in 0..200_000 {
        let rel: [i16; 16] = core::array::from_fn(|_| rnd(1200) as i16 - 600);
        let r = 100 + rnd(5000) as u16;
        let mut l = crate::charge::ccl::tests::learned(16, &[(2, r)], &rel);
        l.r_abs_spread_uohm[2] = rnd(r as u64 / 4 + 1) as u16 + 1;
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        let base = 3300 + rnd(320) as u16;
        rt.cell_voltages = core::array::from_fn(|_| base + rnd(40) as u16);
        let cv = rt.cell_voltages;
        let (mx, mn) = (*cv.iter().max().unwrap(), *cv.iter().min().unwrap());
        (rt.max_cell_voltage, rt.min_cell_voltage) = (mx, mn);
        let k = 2731 + 100 + rnd(50) as u16; // 10-15 °C: band 2
        (rt.avg_temperature, rt.min_temperature, rt.max_temperature) = (k, k, k);
        rt.pack_current = (rnd(40_000) as i32 - 10_000) as i16;
        rt.filtered_current_10ma = rt.pack_current;
        rt.soc_permille = 800;
        let pol = rnd(1 << 32) as u32;
        let mut run = Runner::new();
        run.step(&rt, &l, &d, cfg.rated_capacity_ah100, false, pol, None);
        let new = target(&d, &rt, Some(&run), 0);
        let ctx = || format!("case {case}: cells {cv:?} i {} r {r} rel {rel:?} pol {pol:#x}", { rt.pack_current });
        if mx >= d.top_cell_target_mv {
            let old = target(&d, &rt, None, run.out.cold);
            assert!(new <= old, "{}: {new} > {old}", ctx());
            at_top += 1;
        } else {
            let mut low = rt;
            low.cell_voltages = cv.map(|v| v - ccl::CAP_MV);
            (low.max_cell_voltage, low.min_cell_voltage) = (mx - ccl::CAP_MV, mn - ccl::CAP_MV);
            let bound = target(&d, &low, None, run.out.cold);
            assert!(new <= bound, "{}: {new} > {bound}", ctx());
            below += 1;
        }
    }
    assert!(at_top > 1000 && below > 100_000, "{at_top} / {below}");
}

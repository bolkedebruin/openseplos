//! Closed-loop check of the DVCC charge control: 16 LiFePO4 cells, a
//! Victron-like charger that follows CVL/CCL, PV by day and a load at night,
//! and the firmware's whole limit chain on the BMS side.
//!
//!   cargo run --release --example dvcc_sim
//!   cargo run --release --example dvcc_sim -- -v   (per-day log)
//!
//! The replay (`soc-replay`) can only show what DVCC would have *said* on
//! recorded data (the battery followed C's limits). This closes the loop:
//! the charger obeys the 0x351 the firmware would send, the cells react,
//! the firmware sees the result.
//!
//! **Config**: the development pack's config page (testdata/pack_config_page.bin,
//! flash 0x0803E000: 16S 290 Ah, cell alarm 3550 / release 3500, OV
//! protection 3600 / release 3500, balancing from 3400 mV at > 10 mV), and
//! the C factory defaults (`config::defaults`) as a second set.
//!
//! **BMS side, as the firmware** (`bms_task`, `can::task`): the C limit
//! function and its cells-full latch (`derating`, `cells_full`, incl. the
//! at-rest latch and the V1.5D release), `dvcc_config` + `DvccState`, then
//! `gate_limits`; the cell OV protection (cfg+0x1A / release cfg+0x18)
//! opens the charge FET; C's balancing candidates (`balance::candidates`,
//! cfg+0xA0/0xA4, neighbour skipping) bleed `BLEED_A`. Measured cells carry
//! +-2 mV noise.
//!
//! **Cells**: OCV from `soc::ekf::LIFEPO4_OCV_TABLE` plus a knee above 98.5 %
//! (3.49 V at 100 %, 3.6 V at 100.5 %), R0 0.48 mOhm and an RC branch
//! 0.10 mOhm / 60 s (fitted to the development pack), 290 Ah.
//!
//! **Charger**: regulates its own terminal voltage (battery + cable drop) to
//! CVL + `overshoot` with a 3 s lag, never above CCL or the PV surplus; it
//! never discharges to reach CVL (ESS with PV: it just stops charging).
//!
//! Pass criteria per scenario: no cell OV protection, no cell high-V alarm
//! (cfg+0x16: the GX shows it), every summer day ends in float or the C
//! latch (never stuck in absorption), absorption <= 3 h, CCL does not hunt,
//! and the SOC-error / winter cases still behave.

use openseplos::alarms::Regs;
use openseplos::outputs::balance;
use openseplos::comms::can::limits::{dvcc_config, gate_limits};
use openseplos::charge::cells_full::CellsFull;
use openseplos::config::status_bits::{current_flow, mosfet, shutdown::CELLS_FULL};
use openseplos::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use openseplos::charge::derating::compute_charge_discharge_limits;
use openseplos::charge::dvcc::{DvccInputs, DvccState, FloatReason};
use openseplos::soc::ekf::LIFEPO4_OCV_TABLE;

const CAP_AS: f64 = 290.0 * 3600.0;
const R0: f64 = 0.00048;
const R1: f64 = 0.00010;
const TAU: f64 = 60.0;
const R_CABLE: f64 = 0.0015;
const BLEED_A: f64 = 0.15;

fn ocv(soc: f64) -> f64 {
    let p = (soc * 1000.0).clamp(0.0, 1000.0); // table range; knees below
    let t = &LIFEPO4_OCV_TABLE;
    let mut v = t[t.len() - 1].1 as f64;
    for w in t.windows(2) {
        let ((s0, v0), (s1, v1)) = ((w[0].0 as f64, w[0].1 as f64), (w[1].0 as f64, w[1].1 as f64));
        if p <= s1 {
            v = v0 + (v1 - v0) * (p - s0) / (s1 - s0);
            break;
        }
    }
    let x = (soc - 0.985) / 0.015;
    let knee = if x > 0.0 { 0.142 * x * x } else { 0.0 };
    // Knee at empty: 0.4 V lower at 0 %, steeper below.
    let y = (0.03 - soc) / 0.03;
    let empty = if y > 0.0 { 0.4 * y * y } else { 0.0 };
    v / 1000.0 + knee - empty
}

fn pack_config() -> BmsConfig {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
    let flash = std::fs::read(path).expect("testdata/pack_config_page.bin");
    let page = &flash[..core::mem::size_of::<BmsConfig>()];
    unsafe { core::ptr::read_unaligned(page.as_ptr() as *const BmsConfig) }
}

fn default_config() -> BmsConfig {
    let mut c = BmsConfig::c_factory_default();
    c.rated_capacity_ah100 = 29000;
    c.charge_request_current_a = 180;
    c.discharge_request_current_a = (-180i16) as u16;
    c
}

#[derive(Clone, Copy)]
struct Scenario {
    name: &'static str,
    cfg: fn() -> BmsConfig,
    /// SOC offset of cell 0 (fraction).
    offset: f64,
    /// Capacity factor of cell 1 (a weak cell, 1.0 = none).
    weak: f64,
    days: u32,
    pv_max: f64,
    /// Charger regulates this much above CVL (V).
    overshoot: f64,
    /// SOC estimate minus true SOC (permille).
    soc_bias: i32,
    winter: bool,
    /// Load while there is no PV (A); 15 A normally.
    night_load: f64,
    /// Start SOC of all cells.
    start_soc: f64,
    /// Victron ESS with DC-coupled PV feed-in, export limited: the solar
    /// chargers run at CVL + 0.4 V and ignore CCL (GX manual DVCC 12.4.1,
    /// 12.6).
    ess_mppt: bool,
    /// ESS feed-in holding the battery at CVL: the Multi discharges the
    /// battery into the grid (up to 50 A) whenever it is above CVL.
    ess_hold: bool,
    /// Charger current lag (s, first order) and dead time (s): 3 / 0 is
    /// the idealised charger; a MultiPlus on DVCC reacted to CVL/CCL steps
    /// about 3 s late and over 5-10 s (2026-11-28, `TOP` scenarios).
    lag_s: f64,
    dead_s: usize,
    /// Charger current rise limit (A/s, 0 = the first-order lag both ways):
    /// the real MultiPlus fell within 1-2 s but rose at ~8 A/s after 2-4 s
    /// (batlog 2026-11-28 09:40-09:45).
    rise_a_s: f64,
    /// RC branch of the cells (Ohm, s). At the knee the development pack relaxed
    /// 30-35 mV within ~10 s after a 23 A step (2026-11-28).
    r1: f64,
    tau1: f64,
    /// Grid charging at this current all the time (A, 0 = PV only), and a
    /// run of this many hours instead of `days`.
    grid_a: f64,
    hours: u64,
    /// A full charge requested by hand at the start (0xA003).
    due: bool,
    /// A constant supply (A) at any hour instead of the PV day: PV through
    /// the MultiPlus, the surplus limiting the current (12:04 2026-11-28:
    /// ~19-25 A).
    flat_a: f64,
    /// `charge::ccl` in the chain (`IrMode` as u8; None: DVCC's charge
    /// curve on the raw voltage), with the resistance known: the cells' R0
    /// + R1 as the average cell's, in the band of `temp_k10`, 9 windows, 5 %
    /// spread.
    ccl: Option<u8>,
    /// DVCC's charge curve is C's (as before 2026-12-06, and the `c-limits`
    /// curve) instead of the backstop (`derating::ChargeCurve`).
    c_curve: bool,
    /// The cell temperature (0.1 K; 2981 = 25 °C): DVCC's window and the
    /// cold limit.
    temp_k10: u16,
}

#[derive(Default)]
struct Res {
    max_cell: f64,
    alarm_s: u32,
    alarms: u32,
    ovp: u32,
    reasons: Vec<FloatReason>,
    latches: u32,
    days_without_end: u32,
    max_absorb_h: f64,
    ccl_toggles: u32,
    rebulks: u32,
    end_spread_mv: f64,
    first_spread_mv: f64,
    requests_h: Option<f64>,
    min_cell: f64,
    uvp: u32,
    dcl_toggles: u32,
    /// Ah the ESS discharged into the grid to bring the pack down to CVL.
    dumped_ah: f64,
    /// While absorbing: how often the CVL sent turned from rising to
    /// falling (one per regulation cycle), and the current's swing within
    /// a minute (A, max - min; the median over the absorption).
    cvl_cycles: u32,
    absorb_i_swing: f64,
    absorb_s: u64,
    /// Hours to the first float, and the charge in by then (Ah).
    first_float_h: f64,
    charged_ah: f64,
    /// Seconds the CCL sent was below what the supply offered (the limit
    /// held the charge) while the highest cell's OCV was below 3.40 V.
    ccl_held_s: u32,
    /// While held: which DVCC limiter set the target (`dvcc::ccl_part`),
    /// seconds, and the seconds the CCL sent was below its target (ramp).
    held_by: [u32; 9],
}

fn run(s: &Scenario, verbose: bool) -> Res {
    let cfg_s = (s.cfg)();
    let mut dcfg = dvcc_config(&cfg_s, &openseplos::storage::settings::Settings::DEFAULT);
    if s.c_curve {
        use openseplos::charge::derating::{curve_for, ChargeCurve};
        dcfg.charge_curve = Some(ChargeCurve::C(curve_for(cfg_s.cell_ov_protection_mv)));
    }
    dcfg.full_charge_request_secs = if s.winter { dcfg.full_charge_interval_secs } else { 0 };
    let mut dvcc = DvccState::new();
    dvcc.init(&dcfg);
    if s.due {
        dvcc.set_manual_request(true, &dcfg);
    }
    let mut fb = InverterFeedback::new();
    fb.handle_keepalive();
    let mut rt_s: BmsRuntimeState = unsafe { core::mem::zeroed() };
    let mut latch = CellsFull::new();
    let cells_n = 16usize;
    let ov_thr = { cfg_s.cell_ov_protection_mv } as f64 / 1000.0;
    let ov_rel = { cfg_s.cell_ov_protection_release_mv } as f64 / 1000.0;
    let alarm_thr = { cfg_s.cell_high_alarm_mv } as f64 / 1000.0;

    let mut soc = vec![s.start_soc; cells_n];
    let uv_thr = { cfg_s.cell_uv_protection_mv } as f64 / 1000.0;
    let uv_rel = { cfg_s.cell_uv_protection_release_mv } as f64 / 1000.0;
    let mut uvp_on = false;
    let mut dcl_on = true;
    let mut cap = vec![CAP_AS; cells_n];
    soc[0] += s.offset;
    cap[1] *= s.weak;
    let mut vrc = vec![0.0f64; cells_n];
    let mut i = 0.0f64;
    let mut ovp_on = false;
    let mut alarm_on = false;
    let mut ccl_on = true;
    let mut ended_today = false;
    let mut absorb_start: Option<u64> = None;
    let mut res = Res { first_spread_mv: f64::NAN, min_cell: 9.0, ..Default::default() };
    let mut noise: u32 = 12345;

    let end = if s.hours > 0 { s.hours * 3600 } else { s.days as u64 * 86400 };
    let mut delay = std::collections::VecDeque::from(vec![0.0f64; s.dead_s + 1]);
    let (mut last_cvl, mut cvl_rising) = (0u16, false);
    let (mut i_lo, mut i_hi, mut i_n) = (f64::MAX, f64::MIN, 0u32);
    let mut swings: Vec<f64> = Vec::new();
    // `charge::ccl`: the learner's report as if it had learned the cells.
    let mut runner = openseplos::charge::ccl::Runner::new();
    let learned = {
        use openseplos::outputs::balance_learn::{t_band, Learned};
        let mut l = Learned { cells: cells_n as u8, r_windows: 9, r_fresh: 9, ..Learned::EMPTY };
        let b = t_band(openseplos::measure::ntc::k10_to_dc(s.temp_k10));
        let r = ((R0 + s.r1) * 1e6) as u16;
        (l.r_abs_uohm[b], l.r_abs_count[b], l.r_abs_fresh[b], l.r_abs_spread_uohm[b]) = (r, 9, 9, r / 20);
        l.r_uohm = [0; 16];
        l
    };
    res.first_float_h = f64::NAN;
    for t in 0..end {
        let hour = (t % 86400) as f64 / 3600.0;
        let pv = if (8.0..16.0).contains(&hour) { s.pv_max } else { 0.0 };
        let load = if pv > 0.0 { 5.0 } else { s.night_load };
        if t % 86400 == 0 && t > 0 {
            if !ended_today && !s.winter {
                res.days_without_end += 1;
            }
            ended_today = false;
        }

        // True and measured cell voltages.
        let v: Vec<f64> = (0..cells_n).map(|k| ocv(soc[k]) + vrc[k] + R0 * i).collect();
        // Regulation quality while absorbing.
        if !dvcc.in_float && dvcc.absorb_secs > 0 {
            res.absorb_s += 1;
            if dvcc.cvl > last_cvl {
                cvl_rising = true;
            } else if dvcc.cvl < last_cvl && cvl_rising {
                cvl_rising = false;
                res.cvl_cycles += 1;
            }
            i_lo = i_lo.min(i);
            i_hi = i_hi.max(i);
            i_n += 1;
            if i_n == 60 {
                swings.push(i_hi - i_lo);
                i_lo = f64::MAX;
                i_hi = f64::MIN;
                i_n = 0;
            }
        } else {
            i_lo = f64::MAX;
            i_hi = f64::MIN;
            i_n = 0;
        }
        last_cvl = dvcc.cvl;
        if let Ok(tr) = std::env::var("SIM_TRACE") {
            let vm = v.iter().cloned().fold(0.0, f64::max);
            if s.name.contains(tr.as_str()) && vm > 3.512 && !dvcc.in_float {
                println!(
                    "  t {:6} vmax {:.4} cvl {} reg {} acc {} i {:6.1} pack {:.2} near {}",
                    t, vm, dvcc.cvl, dvcc.cvl_reg, dvcc.reg_acc, i, v.iter().sum::<f64>(), dvcc.near_stop_secs
                );
            }
        }
        let mut mv = [0u16; 16];
        for k in 0..cells_n {
            noise = noise.wrapping_mul(1103515245).wrapping_add(12345);
            let n = ((noise >> 16) % 5) as f64 - 2.0;
            mv[k] = (v[k] * 1000.0 + n).round() as u16;
        }
        let vmax = v.iter().cloned().fold(0.0, f64::max);
        let vmin = v.iter().cloned().fold(9.0, f64::min);
        res.min_cell = res.min_cell.min(vmin);
        if vmin < uv_thr && !uvp_on {
            uvp_on = true;
            res.uvp += 1;
        } else if vmin > uv_rel {
            uvp_on = false;
        }
        res.max_cell = res.max_cell.max(vmax);
        let soc_true = soc.iter().sum::<f64>() / cells_n as f64;
        let soc_est = ((soc_true * 1000.0) as i32 + s.soc_bias).clamp(0, 1000) as u16;
        let pack_10mv = (v.iter().sum::<f64>() * 100.0) as u16;

        // Cell OV protection (alarms::voltage b1): charge FET off.
        if vmax > ov_thr && !ovp_on {
            ovp_on = true;
            res.ovp += 1;
        } else if vmax < ov_rel {
            ovp_on = false;
        }
        if vmax > alarm_thr {
            res.alarm_s += 1;
            if !alarm_on {
                res.alarms += 1;
            }
            alarm_on = true;
        } else if vmax < { cfg_s.cell_high_alarm_release_mv } as f64 / 1000.0 {
            alarm_on = false;
        }

        // The runtime fields the firmware's limit chain reads.
        let mask: u16;
        {
            let rt = &mut rt_s;
            for k in 0..cells_n {
                rt.cell_voltages[k] = mv[k];
            }
            rt.pack_voltage = pack_10mv;
            rt.soc_permille = soc_est as i16;
            rt.max_temperature = s.temp_k10;
            rt.min_temperature = s.temp_k10;
            rt.avg_temperature = s.temp_k10;
            rt.pack_current = (i * 100.0) as i16;
            rt.mosfet_flags = mosfet::STARTUP_COMPLETE
                | if ovp_on { mosfet::CHARGE_FORCED_OFF } else { 0 }
                | if uvp_on { mosfet::DISCHARGE_FORCED_OFF } else { 0 };
            rt.current_flow =
                if i > 0.21 { current_flow::CHARGING } else if i < -0.21 { current_flow::DISCHARGING } else { 0 };
            rt.total_cell_voltage_mv = mv.iter().map(|&x| x as u32).sum();
            rt.filtered_current_10ma = (i * 100.0) as i16;
            let mut r = Regs { rt, cfg: &cfg_s };
            let order = balance::sort_cells(&mut r);
            mask = if i >= -0.21 { balance::candidates(&r, &order) } else { 0 };
            for _ in 0..10 {
                latch.rest_check(&mut r);
                latch.release_check(&mut r);
            }
            let l = compute_charge_discharge_limits(
                r.rt.mosfet_flags, 0, r.rt.shutdown_flags & CELLS_FULL != 0, r.rt.max_cell_voltage,
                cfg_s.charge_request_current_a, cfg_s.discharge_request_current_a as i16,
                cfg_s.cell_ov_protection_mv,
            );
            let was = r.rt.shutdown_flags & CELLS_FULL != 0;
            latch.on_curve_zero(&mut r, l.cells_full);
            if !was && r.rt.shutdown_flags & CELLS_FULL != 0 {
                res.latches += 1;
                ended_today = true;
            }
        }
        let max_mv = *mv.iter().max().unwrap();
        let min_mv = *mv.iter().min().unwrap();
        let temp_dc = s.temp_k10 as i16 - 2731;
        let mut inputs = DvccInputs::from_feedback(max_mv, min_mv, temp_dc, temp_dc, soc_est, &fb)
            .with_pack(pack_10mv, (i * 10.0) as i16);
        if let Some(mode) = s.ccl {
            openseplos::charge::ccl::IR_MODE.store(mode, std::sync::atomic::Ordering::Relaxed);
            // The EKF's polarization: V_rc (mean) and R1·I - V_rc, 0.1 mV.
            let vrc_mean = vrc.iter().sum::<f64>() / cells_n as f64;
            let d = |x: f64| (x * 1e4) as i16 as u16 as u32;
            let pol = d(vrc_mean) << 16 | d(s.r1 * i - vrc_mean);
            runner.step(&rt_s, &learned, &dcfg, { cfg_s.rated_capacity_ah100 }, false, pol, None);
            inputs = runner.apply(inputs);
        }
        let was_float = dvcc.in_float;
        dvcc.update(&dcfg, &inputs);
        let (ccl_g, dcl_g) = gate_limits(&rt_s, dvcc.ccl, dvcc.dcl, false);
        // On/off cycles: off below 5 A, on again above 20 A (the taper's
        // last amps wobble with the +-2 mV noise; that is not hunting).
        let on = if dcl_on { dcl_g >= 50 } else { dcl_g > 200 };
        if on != dcl_on {
            res.dcl_toggles += 1;
            dcl_on = on;
        }
        if dvcc.full_charge_request(&dcfg) && res.requests_h.is_none() {
            res.requests_h = Some(t as f64 / 3600.0);
        }
        if dvcc.in_float && !was_float {
            if res.first_float_h.is_nan() {
                res.first_float_h = t as f64 / 3600.0;
            }
            res.reasons.push(dvcc.float_reason);
            ended_today = true;
            if res.first_spread_mv.is_nan() {
                res.first_spread_mv = (max_mv - min_mv) as f64;
            }
            res.end_spread_mv = (max_mv - min_mv) as f64;
            if let Some(a) = absorb_start.take() {
                res.max_absorb_h = res.max_absorb_h.max((t - a) as f64 / 3600.0);
            }
            if verbose {
                println!("  {:6.1} h float {:?} max {} min {} soc {}", t as f64 / 3600.0, dvcc.float_reason, max_mv, min_mv, soc_est);
            }
        }
        if was_float && !dvcc.in_float {
            res.rebulks += 1;
        }
        // Absorption: from the first second the pack is at CVL (or CVL is
        // regulated down) until float.
        let cvl = dvcc.cvl as f64 / 10.0;
        if !dvcc.in_float && absorb_start.is_none() && v.iter().sum::<f64>() > cvl - 0.2 && i > 0.0 {
            absorb_start = Some(t);
        }
        if dvcc.in_float {
            absorb_start = None;
        }
        let on = if ccl_on { ccl_g >= 50 } else { ccl_g > 200 };
        if on != ccl_on {
            res.ccl_toggles += 1;
            ccl_on = on;
        }

        // Charger.
        let ccl = ccl_g as f64 / 10.0;
        let ocv_pack: f64 = (0..cells_n).map(|k| ocv(soc[k]) + vrc[k]).sum();
        let offset = s.overshoot + if s.ess_mppt { 0.4 } else { 0.0 };
        let i_cv = ((cvl + offset - ocv_pack) / (16.0 * R0 + R_CABLE)).max(0.0);
        let ccl = if s.ess_mppt { 1000.0 } else { ccl }; // CCL not applied to the MPPTs
        let supply = if s.flat_a > 0.0 {
            s.flat_a + load
        } else if s.grid_a > 0.0 {
            // The GX charges from the grid while the BMS asks (as on the
            // development pack 2026-11-28), then stops.
            if dvcc.full_charge_request(&dcfg) || !dvcc.in_float && dvcc.full_charge_due { s.grid_a + load } else { 0.0 }
        } else if s.winter && dvcc.full_charge_request(&dcfg) {
            pv.max(60.0 + load)
        } else {
            pv
        };
        // Discharge: never above DCL (the rest comes from the grid).
        let dcl = dcl_g as f64 / 10.0;
        let mut want = if supply > load { (supply - load).min(ccl).min(i_cv) } else { -(load - supply).min(dcl) };
        let ocv_max = (0..cells_n).map(|k| ocv(soc[k])).fold(0.0, f64::max);
        let cfg_max = { cfg_s.charge_request_current_a } as f64;
        if supply > load && ccl + 1.0 < (supply - load).min(i_cv).min(cfg_max) && ocv_max < 3.40 {
            res.ccl_held_s += 1;
            let k = if (dvcc.ccl as usize) < dvcc.ccl_parts[dvcc.ccl_binding as usize] as usize { 8 } else { dvcc.ccl_binding as usize };
            res.held_by[k] += 1;
            if k == 6 && std::env::var("CCL_TRACE").is_ok() && res.held_by[6] % 300 == 1 {
                let o = &runner.out;
                println!("  t {t} i {i:.1} ocv_max {ocv_max:.4} vmax {} sop {} cap {} comp {} raw {} parts {:?} pend {} r {}-{}",
                    max_mv, o.sop, o.sop_cap, o.comp, o.raw, dvcc.ccl_parts, runner.pending_dmv, o.r_lo, o.r_hi);
            }
        }
        if res.first_float_h.is_nan() && i > 0.0 {
            res.charged_ah += i / 3600.0;
        }
        if s.ess_hold && supply <= load {
            // Feed-in holds the battery at CVL: discharge into the grid.
            let dump = ((ocv_pack - cvl) / (16.0 * R0 + R_CABLE)).clamp(0.0, 50.0);
            if dump > 0.0 {
                want -= dump;
                res.dumped_ah += dump / 3600.0;
            }
        }
        if uvp_on && want < 0.0 {
            want = 0.0; // discharge FET open
        }
        if ovp_on && want > 0.0 {
            want = 0.0; // charge FET open
        }
        delay.push_back(want);
        let want = delay.pop_front().unwrap();
        if s.rise_a_s > 0.0 && want > i {
            i = (i + s.rise_a_s).min(want);
        } else {
            i += (want - i) / s.lag_s;
        }
        for k in 0..cells_n {
            let bleed = if mask & (1 << k) != 0 { BLEED_A } else { 0.0 };
            soc[k] += (i - bleed) / cap[k];
            vrc[k] += (s.r1 * i - vrc[k]) / s.tau1;
        }
    }
    swings.sort_by(|a, b| a.partial_cmp(b).unwrap());
    res.absorb_i_swing = swings.get(swings.len() / 2).copied().unwrap_or(0.0);
    if let Some(a) = absorb_start {
        res.max_absorb_h = res.max_absorb_h.max((s.days as u64 * 86400 - a) as f64 / 3600.0);
    }
    res
}

fn main() {
    let verbose = std::env::args().any(|a| a == "-v");
    let base = Scenario {
        name: "",
        cfg: pack_config,
        offset: 0.0,
        weak: 1.0,
        days: 6,
        pv_max: 120.0,
        overshoot: 0.0,
        soc_bias: 0,
        winter: false,
        night_load: 15.0,
        start_soc: 0.60,
        ess_mppt: false,
        ess_hold: false,
        lag_s: 3.0,
        dead_s: 0,
        rise_a_s: 0.0,
        r1: R1,
        tau1: TAU,
        grid_a: 0.0,
        hours: 0,
        due: false,
        flat_a: 0.0,
        ccl: None,
        c_curve: false,
        temp_k10: 2981,
    };
    let summer = [
        Scenario { name: "pack: balanced", ..base },
        Scenario { name: "pack: cell +1 %", offset: 0.01, ..base },
        Scenario { name: "pack: cell +3 %", offset: 0.03, ..base },
        Scenario { name: "pack: cell +6 %", offset: 0.06, days: 10, ..base },
        Scenario { name: "pack: weak cell -5 % cap", weak: 0.95, ..base },
        Scenario { name: "pack: 180 A PV", pv_max: 200.0, offset: 0.01, ..base },
        Scenario { name: "pack: charger +0.2 V", overshoot: 0.2, offset: 0.01, ..base },
        Scenario { name: "pack: SOC est -8 %", soc_bias: -80, offset: 0.01, ..base },
        Scenario { name: "pack: SOC est +8 %", soc_bias: 80, offset: 0.01, ..base },
        Scenario { name: "factory cfg: cell +1 %", cfg: default_config, offset: 0.01, ..base },
        Scenario { name: "ESS MPPT +0.4 V, no CCL", ess_mppt: true, offset: 0.01, ..base },
        Scenario { name: "ESS MPPT, cell +3 %", ess_mppt: true, offset: 0.03, ..base },
        Scenario { name: "ESS hold at CVL, +3 %", ess_hold: true, offset: 0.03, ..base },
    ];
    let mut ok = true;
    for s in &summer {
        if verbose {
            println!("{}", s.name);
        }
        let r = run(s, verbose);
        let pass = r.ovp == 0
            && r.alarms == 0
            && r.days_without_end == 0
            && r.max_absorb_h <= 3.0
            && r.ccl_toggles < 30
            && r.dumped_ah < 1.0 * s.days as f64;
        ok &= pass;
        println!(
            "{:26} max cell {:.3} V, alarms {} ({} s), OVP {}, ends {:?}, C latch {}, days w/o end {}, max absorption {:.1} h, \
             spread at first/last float {:.0}/{:.0} mV, re-bulks {}, CCL on/off {}, dumped {:.1} Ah  {}",
            s.name, r.max_cell, r.alarms, r.alarm_s, r.ovp, r.reasons, r.latches, r.days_without_end, r.max_absorb_h,
            r.first_spread_mv, r.end_spread_mv, r.rebulks, r.ccl_toggles, r.dumped_ah, if pass { "ok" } else { "FAIL" }
        );
    }
    // The top of a grid charge as on the development pack 2026-11-28: 62 A from
    // the grid, a full charge due, a MultiPlus that reacts ~3 s late over
    // ~6 s, cells that relax ~30 mV within ~10 s, a cell 2-3 % ahead.
    // Pass: no alarm or OVP, the regulation settles (few CVL cycles per
    // hour, current steady over the last 30 min of absorption).
    for (name, offset, lag, dead, rise, r1, tau1) in [
        ("TOP ideal charger, +1 %", 0.01, 3.0, 0usize, 0.0, R1, TAU),
        ("TOP MultiPlus, +1 %", 0.01, 6.0, 3, 0.0, 0.0013, 12.0),
        ("TOP MultiPlus, +2 %", 0.02, 6.0, 3, 0.0, 0.0013, 12.0),
        // As measured on the development pack 2026-11-28: down in ~1.5 s, up at
        // 8 A/s after 3 s.
        ("TOP measured MP, +1 %", 0.01, 1.5, 3, 8.0, 0.0013, 12.0),
        ("TOP measured MP, +2 %", 0.02, 1.5, 3, 8.0, 0.0013, 12.0),
        ("TOP PV 22 A, measured MP, +1 %", 0.01, 1.5, 3, 8.0, 0.0013, 12.0),
        ("TOP PV 22 A, measured MP, +2 %", 0.02, 1.5, 3, 8.0, 0.0013, 12.0),
        ("TOP slow MultiPlus, +2 %", 0.02, 10.0, 5, 0.0, 0.0013, 12.0),
        ("TOP slow MP, feed-in, +2 %", 0.02, 10.0, 5, 0.0, 0.0013, 12.0),
    ] {
        let s = Scenario {
            name, offset, lag_s: lag, dead_s: dead, rise_a_s: rise, r1, tau1, grid_a: 62.0, hours: 8, start_soc: 0.90, pv_max: 0.0,
            night_load: 3.0, due: !name.contains("PV"), ess_hold: name.contains("feed-in"),
            flat_a: if name.contains("PV") { 22.0 } else { 0.0 }, ..base
        };
        let r = run(&s, verbose);
        let per_h = r.cvl_cycles as f64 / (r.absorb_s.max(1) as f64 / 3600.0);
        // The slow MultiPlus (5 s dead time + 10 s lag) is a known limit:
        // it still cycles and ends on a cell stop. It must stay safe.
        let settles = per_h < 20.0 && r.absorb_i_swing < 10.0 && !r.reasons.contains(&FloatReason::CellStop);
        let pass = r.ovp == 0 && r.alarms == 0 && (settles || name.contains("slow"));
        ok &= pass;
        println!(
            "{:26} max cell {:.3} V, alarms {}, OVP {}, ends {:?}, absorbed {:.1} h, CVL cycles {:.0}/h, \
             current swing in a minute (median) {:.1} A, spread at float {:.0} mV, dumped {:.1} Ah  {}",
            s.name, r.max_cell, r.alarms, r.ovp, r.reasons, r.absorb_s as f64 / 3600.0, per_h, r.absorb_i_swing,
            r.end_spread_mv, r.dumped_ah, if !pass { "FAIL" } else if settles { "ok" } else { "ok (known limit: cycles)" }
        );
    }
    // `charge::ccl` closed loop (CCL_TESTPLAN.md): C's curve on the raw
    // voltage (before 2026-12-06), the backstop on the raw voltage (the
    // fallback with no resistance believed) and the compensated backstop +
    // state of power (auto), the same pack and supply, from 30 % SOC. Pass:
    // no OVP, no alarm, every day ends in float; with ccl no more time held
    // by the CCL below what the supply, the CVL and the configured current
    // allow while the highest cell's OCV is below 3.40 V than with C's
    // curve, and the first float no later.
    for (name, pv, offset, temp_k10, lag, dead, r1, tau1) in [
        ("CCL bulk 180 A PV", 200.0, 0.01, 2981u16, 3.0, 0usize, R1, TAU),
        ("CCL bulk 120 A PV", 135.0, 0.01, 2981, 3.0, 0, R1, TAU),
        ("CCL bulk 180 A, cell +3 %", 200.0, 0.03, 2981, 3.0, 0, R1, TAU),
        ("CCL 180 A measured MP +2 %", 200.0, 0.02, 2981, 1.5, 3, 0.0013, 12.0),
        ("CCL 180 A at 12 degC", 200.0, 0.01, 2851, 3.0, 0, R1, TAU),
        ("CCL 180 A at 6 degC", 200.0, 0.01, 2791, 3.0, 0, R1, TAU),
    ] {
        let mut line = std::vec::Vec::new();
        for (ccl, c_curve) in [(None, true), (None, false), (Some(0u8), false)] {
            let s = Scenario { name, pv_max: pv, offset, temp_k10, lag_s: lag, dead_s: dead, rise_a_s: if dead > 0 { 8.0 } else { 0.0 }, r1, tau1, days: 3, start_soc: 0.30, ccl, c_curve, ..base };
            let r = run(&s, verbose);
            let pass = r.ovp == 0 && r.alarms == 0 && r.days_without_end == 0;
            ok &= pass;
            line.push((r, pass));
        }
        let ((a, pa), (raw, praw), (b, pb)) = (&line[0], &line[1], &line[2]);
        // Not held longer below 3.40 V (60 s of noise), and the first
        // float no later. (The absorption as measured here, from the pack
        // within 0.2 V of CVL, can be longer: a higher current reaches
        // CVL earlier, by its I x R.)
        let better = b.ccl_held_s <= a.ccl_held_s + 60 && b.first_float_h <= a.first_float_h + 0.1;
        ok &= better;
        println!(
            "{:26} C raw: first float {:.2} h ({:.0} Ah), held {} s, max cell {:.3} V, max absorption {:.2} h {} | \
             backstop raw: {:.2} h, held {} s, max cell {:.3} V, alarms {}, OVP {}, max absorption {:.2} h {} | \
             ccl: {:.2} h ({:.0} Ah), held {} s, max cell {:.3} V, alarms {}, OVP {}, ends {:?}, max absorption {:.2} h  {}",
            name, a.first_float_h, a.charged_ah, a.ccl_held_s, a.max_cell, a.max_absorb_h, if *pa { "ok" } else { "FAIL" },
            raw.first_float_h, raw.ccl_held_s, raw.max_cell, raw.alarms, raw.ovp, raw.max_absorb_h, if *praw { "ok" } else { "FAIL" },
            b.first_float_h, b.charged_ah, b.ccl_held_s, b.max_cell, b.alarms, b.ovp, b.reasons, b.max_absorb_h,
            if *pb && better { "ok" } else { "FAIL" }
        );
        if verbose {
            println!("  held by (max, OVP taper, temperature, SOC, GX, curve, SoP, cold, ramp): C raw {:?}, backstop raw {:?}, ccl {:?}",
                a.held_by, raw.held_by, b.held_by);
        }
    }
    openseplos::charge::ccl::IR_MODE.store(0, std::sync::atomic::Ordering::Relaxed);
    for load in [60.0, 150.0] {
        // Discharge to empty: no PV, a heavy load from 40 %.
        let s = Scenario { name: "", offset: -0.03, pv_max: 0.0, days: 2, night_load: load, start_soc: 0.40, ..base };
        let r = run(&s, false);
        let pass = r.uvp == 0 && r.dcl_toggles < 30;
        ok &= pass;
        println!(
            "discharge {:4.0} A load      min cell {:.3} V, UV protection {}, DCL on/off {}  {}",
            load, r.min_cell, r.uvp, r.dcl_toggles, if pass { "ok" } else { "FAIL" }
        );
    }
    for grid in [false, true] {
        let s = Scenario { name: if grid { "winter grid" } else { "winter no grid" }, offset: 0.01, days: 20, pv_max: 30.0, winter: grid, ..base };
        let r = run(&s, false);
        let pass = r.ovp == 0 && r.alarms == 0;
        ok &= pass;
        println!(
            "{:26} request after {:6.1} h, ends {:?}, max cell {:.3} V, alarms {}, OVP {}  {}",
            s.name, r.requests_h.unwrap_or(f64::NAN), r.reasons, r.max_cell, r.alarms, r.ovp, if pass { "ok" } else { "FAIL" }
        );
    }
    if !ok {
        std::process::exit(1);
    }
}

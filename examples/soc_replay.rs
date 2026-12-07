//! Replay a batlog recording (tools/batlog) through the firmware's SOC
//! estimator on the host and compare it with the C firmware and with plain
//! coulomb counting.
//!
//!   zcat batlog-*.jsonl.gz | cargo soc-replay [--capacity-ah 290] [--every 60]
//!
//! Inputs (sample-and-hold, stepped every second like a slowed-down soc_task):
//!   current      battery/512/Dc/0/Current   (BMS shunt via CAN, A, + = charge)
//!   cell voltage battery/512/Dc/0/Voltage / 16 (pack average)
//!   temperature  battery/512/Dc/0/Temperature (°C)
//! References:
//!   soc_c        battery/512/Soc (C V1.43l over CAN, whole %)
//!   cc_bms       coulomb count of the BMS current from the first C SOC
//!   cc_vebus     coulomb count of the MultiPlus DC current (vebus/275/Dc/0/Current)
//!   cc_ref       BMS coulomb count re-anchored to 100 % whenever C reports
//!                100 % (full detection); the reference for both estimators
//!
//! Charge current limit (CCL), compared with what C sent the GX:
//!   ccl_c        battery/512/Info/MaxChargeCurrent (C V1.43l over CAN, A)
//!   ccl_rust     what the `c-limits` build sends: derating::compute_charge_
//!                discharge_limits on battery/512/System/MaxCellVoltage,
//!                capped at --ccl-max (cfg+0xCC), with the cells-full latch
//!                (cells_full.rs, released as V1.5D: top cell below
//!                --ov-recovery-mv, cfg+0x18, and SOC below --release-soc,
//!                cfg+0xA6; fed with the EKF SOC as in the firmware)
//!
//! DVCC (the default firmware limits), open loop: what DVCC would have sent
//! on the same measurements (the recorded battery followed C's limits, so
//! this shows decisions, not the closed-loop result). Config as the development pack:
//! absorption 3500 mV, stop 3550 mV, CCL/DCL --ccl-max, balance window 30 mV.
//!
//! Modbus (batlog's `q`/`r` records, adapter on RS485-1, from 2026-11-24):
//!   0x1000       C SOC at 0.1 %, max/min cell (mV), current, CCL
//!   0x1100       the 16 cell voltages (spread = max - min)
//!   0x1200       state (runtime+0x60), FET flags (+0x67), failures (+0x69)
//!   Where fresh (< 5 s), the C SOC at 0.1 % replaces the whole-% CAN value
//!   in the comparisons; the summary gets a Modbus section.
//!
//! Full charge (summary "cells-full latch"): the EKF SOC when the latch
//! sets, the latched time with the EKF below 100 % / below --release-soc,
//! and the syncs to 100 % (jumps beyond what the current explains). The EKF
//! syncs on the latch as soc_task does; --no-latch-sync turns that off.
//!
//! State of health (`soc::soh`, summary "SOH"): every capacity estimate
//! with its span's temperatures, whether it qualified, the SOH after it;
//! at the end the SOH reported, its source, the measured capacity and the
//! qualified estimates' spread. The cycle model counts from
//! `--discharged-ah` (C's "Total discharge capacity" at the start of the
//! recording, default 0) plus the discharge replayed. The RTC time is the
//! recording's. A data gap (no current for over `--gap-s`, default 300 s:
//! the current is held over it) in an estimate's span is shown.
//!
//! The plateau step (`soc::step`, summary "SOH: plateau step"): every run
//! (the full anchor, the result or why it was aborted), `Q_top` as
//! measured and at 25 °C with the run's temperature and current, the
//! `Q_top`/`Q_low` rings, the fused capacity and the SOH every 30 days, and
//! at the end the statistics the design asks for: the results' median and
//! robust spread, a least-squares fit of `Q_top` on temperature and
//! current (to refit `step::K_T_PERMILLE_PER_C`), the fused capacity's
//! range after the first `Q_low` calibration. `--step-mv` replaces the
//! threshold (`step::STEP_MV`); `--drop-gap-estimates` keeps the capacity
//! estimates that span a recording gap (over `--gap-s`) out of the SOH, as
//! the firmware, which counts without gaps, would never have them.
//!
//! Output: CSV on stdout every `--every` seconds, summary on stderr.

use std::io::{self, BufRead, Write};

use openseplos::config::types::{BmsConfig, BmsRuntimeState};
use openseplos::soc::system::SocSystem;
use openseplos::config::status_bits::{current_flow, shutdown::CELLS_FULL};

#[derive(Default, Clone, Copy)]
struct Inputs {
    i_a: Option<f64>,
    v: Option<f64>,
    t_c: Option<f64>,
    soc_c: Option<f64>,
    i_vebus: Option<f64>,
    max_cell_v: Option<f64>,
    min_cell_v: Option<f64>,
    ccl_c: Option<f64>,
    /// Modbus: C SOC (%, 0.1 % steps), max / min cell (mV), and the time
    /// of the last 0x1000 reply.
    mb_soc: Option<f64>,
    mb_max_mv: Option<f64>,
    mb_min_mv: Option<f64>,
    mb_t: f64,
    /// Modbus 0x1100: cell spread (mV); 0x1200: state, FET flags, failures.
    mb_spread_mv: Option<f64>,
    mb_state: Option<u8>,
    mb_fets: Option<u8>,
    mb_fail: Option<u8>,
}

/// Decode one batlog Modbus record into replay events
/// (`mb/...` pseudo-topics). Bad or unknown replies give nothing.
fn modbus_events(t: f64, q: &str, r: &str, ev: &mut Vec<(f64, String, f64)>) {
    let hex = |s: &str| -> Option<Vec<u8>> {
        (0..s.len() / 2).map(|i| u8::from_str_radix(s.get(2 * i..2 * i + 2)?, 16).ok()).collect()
    };
    let (Some(q), Some(r)) = (hex(q), hex(r)) else { return };
    if q.len() < 6 || r.len() < 5 || r[1] != q[1] || r.len() != 5 + r[2] as usize {
        return;
    }
    let reg = u16::from_be_bytes([q[2], q[3]]);
    let d = &r[3..3 + r[2] as usize];
    let w = |i: usize| u16::from_be_bytes([d[2 * i], d[2 * i + 1]]);
    let mut push = |m: &str, v: f64| ev.push((t, m.to_string(), v));
    match (q[1], reg) {
        (4, 0x1000) if d.len() >= 36 => {
            push("mb/soc", w(5) as f64 / 10.0);
            push("mb/max_cell_mv", w(10) as f64);
            push("mb/min_cell_mv", w(11) as f64);
            push("mb/current_a", w(1) as i16 as f64 / 100.0);
            push("mb/ccl_a", w(16) as f64);
        }
        (4, 0x1100) if d.len() >= 32 => {
            let cells: Vec<u16> = (0..16).map(w).collect();
            let (mx, mn) = (*cells.iter().max().unwrap(), *cells.iter().min().unwrap());
            push("mb/spread_mv", (mx - mn) as f64);
        }
        (1, 0x1200) if d.len() >= 18 => {
            push("mb/state", d[8] as f64);
            push("mb/fets", d[15] as f64);
            push("mb/fail", d[17] as f64);
        }
        _ => {}
    }
}

/// Minimal field extraction for batlog's flat JSON lines.
fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let k = format!("\"{}\":", key);
    let start = line.find(&k)? + k.len();
    let rest = &line[start..];
    let end = if rest.starts_with('"') {
        return rest[1..].find('"').map(|e| &rest[1..1 + e]);
    } else {
        rest.find([',', '}']).unwrap_or(rest.len())
    };
    Some(rest[..end].trim())
}

/// Statistics over the seconds with fresh Modbus data.
#[derive(Default)]
struct MbStats {
    n: u64,
    ekf_vs_c: Vec<f64>,   // |EKF - C SOC at 0.1 %|
    spread: Vec<f64>,     // cell spread, mV
    gx_max_diff: Vec<f64>, // |GX max cell - BMS max cell|, mV
    gx_min_diff: Vec<f64>,
    top_cell_mv: f64,
    states: std::collections::BTreeMap<(u8, u8), u64>, // (state, FET flags) -> seconds
    fail_s: u64,
}

/// Full-charge behaviour of the EKF against the cells-full latch.
#[derive(Default)]
struct FullStats {
    /// EKF SOC (%) when the latch sets, and (t, SOC, top cell mV, avg mV, A).
    set_soc: Vec<f64>,
    set_info: Vec<(f64, f64, f64, i16, f64)>,
    /// Latched seconds with the EKF below 100 % / below the release SOC
    /// (cfg+0xA6: C's 0x66 bit5 clears there).
    latched_below_100: u64,
    latched_below_release: u64,
    /// Syncs to 100 %: (t, jump %, latched before, top cell mV, A).
    syncs: Vec<(f64, f64, bool, f64, f64)>,
}

#[derive(Default)]
struct DvccStats {
    n: u64,
    float: u64,
    absorb: u64,
    by_balanced: u64,
    by_time: u64,
    by_stop: u64,
    by_tail: u64,
    rebulk: u64,
    c_latched: u64,
    c_latched_float: u64,
    above_c: u64,
    cvl_sum: f64,
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |name: &str, def: f64| -> f64 {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .and_then(|v| v.parse().ok())
            .unwrap_or(def)
    };
    let cap_ah = arg("--capacity-ah", 290.0);
    let every = arg("--every", 60.0) as u64;
    let ccl_max = arg("--ccl-max", 180.0) as u16;
    let cell_ov_mv = arg("--cell-ov-mv", 3650.0) as u16;
    let release_soc = arg("--release-soc", 96.0);
    let ov_recovery_mv = arg("--ov-recovery-mv", 3500.0) as u16;
    let discharged_ah0 = arg("--discharged-ah", 0.0);
    let gap_s = arg("--gap-s", 300.0);
    // As the firmware: the EKF syncs to 100 % when the latch sets.
    let latch_sync = !args.iter().any(|a| a == "--no-latch-sync");
    let step_mv = arg("--step-mv", openseplos::soc::step::STEP_MV as f64) as i16;
    let step_debug = args.iter().any(|a| a == "--step-debug");
    let drop_gap = args.iter().any(|a| a == "--drop-gap-estimates");

    // Load (t, topic, value) events: MQTT values and decoded Modbus replies.
    let mut ev: Vec<(f64, String, f64)> = Vec::new();
    for line in io::stdin().lock().lines().map_while(Result::ok) {
        if let (Some(q), Some(r), Some(t)) = (field(&line, "q"), field(&line, "r"), field(&line, "t")) {
            if let Ok(t) = t.parse::<f64>() {
                modbus_events(t, q, r, &mut ev);
            }
            continue;
        }
        let (Some(m), Some(v), Some(t)) = (field(&line, "m"), field(&line, "v"), field(&line, "t")) else {
            continue;
        };
        if let (Ok(v), Ok(t)) = (v.parse::<f64>(), t.parse::<f64>()) {
            ev.push((t, m.to_string(), v));
        }
    }
    ev.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    if ev.is_empty() {
        eprintln!("no MQTT values in input");
        return;
    }

    let mut inp = Inputs::default();
    let mut sys = SocSystem::new((cap_ah * 1000.0) as i32);
    // Tuning overrides
    if let Some(v) = args.iter().position(|a| a == "--q-soc").and_then(|i| args.get(i + 1)).and_then(|v| v.parse().ok()) {
        sys.ekf.process_noise.soc = v;
    }
    if let Some(v) = args.iter().position(|a| a == "--r-v").and_then(|i| args.get(i + 1)).and_then(|v| v.parse().ok()) {
        sys.ekf.measurement_noise.voltage = v;
    }
    sys.step.step_mv = step_mv;
    let mut started = false;
    // The plateau step: results (t, Q_top raw Ah, T °C, I A, Q_top at
    // 25 °C Ah), the SOH every 30 days, the fused capacity (t, Ah, source)
    // after each change, the reported SOH's largest move per day.
    let mut steps: Vec<(f64, f64, f64, f64, f64)> = Vec::new();
    let mut fused: Vec<(f64, f64, openseplos::soc::soh::Source)> = Vec::new();
    let mut first_cal: Option<f64> = None;
    let mut next_month = 0.0f64;
    let (mut soh_day, mut soh_day_t, mut soh_max_move) = (0u16, 0.0f64, 0u16);
    // SOH: the discharge counted (Ah), the longest gap in the current
    // since the last anchor (s), the estimates (t, Ah, t_min, t_max,
    // qualified, gap s).
    let mut discharged_ah = discharged_ah0;
    let (mut last_i_t, mut span_gap) = (0.0f64, 0.0f64);
    let mut soh_est: Vec<(f64, f64, f64, f64, bool, f64)> = Vec::new();
    let mut soh_report = openseplos::soc::soh::Report::DEFAULT;
    const UNIX_2000: f64 = 946_684_800.0;
    let (cap_mah, rated_ah100) = ((cap_ah * 1000.0) as i32, (cap_ah * 100.0) as u16);
    let (mut cc_bms, mut cc_vebus) = (0.0f64, 0.0f64);
    let mut stats = (0u64, 0.0f64, 0.0f64); // samples, sum |ekf-c|, max |ekf-c|
    let mut cc_ref: Option<f64> = None;
    let mut cc_raw = 0.0f64; // unclamped count since the last full anchor
    let mut prev_soc_c = 0.0f64;
    let mut anchor_err: Vec<f64> = Vec::new(); // cc_ref - 100 when C hits 100 again
    let mut err_ekf: Vec<f64> = Vec::new(); // |EKF - ref|
    let mut err_c: Vec<f64> = Vec::new(); // |C - ref|
    let mut err_ccl: Vec<f64> = Vec::new(); // |Rust CCL - C CCL|, A
    let mut ccl_worst: Vec<(f64, f64, f64, f64)> = Vec::new(); // t, cell V, C, Rust
    // DVCC, configured like the development pack.
    let dvcc_cfg = {
        let mut c = unsafe { core::mem::MaybeUninit::<openseplos::config::types::BmsConfig>::zeroed().assume_init() };
        c.cells_in_series = 16;
        c.cell_high_alarm_mv = 3500;
        c.cell_ov_protection_mv = cell_ov_mv;
        c.cell_uv_protection_mv = 2500;
        c.charge_request_current_a = ccl_max;
        c.discharge_request_current_a = (-(ccl_max as i16)) as u16;
        c.balance_stop_diff_mv = 30;
        c.rated_capacity_ah100 = (cap_ah * 100.0) as u16;
        openseplos::comms::can::limits::dvcc_config(&c, &openseplos::storage::settings::Settings::DEFAULT)
    };
    // Cells-full latch on its own runtime struct and config.
    let mut cf = openseplos::charge::cells_full::CellsFull::new();
    let mut cf_rt: BmsRuntimeState = openseplos::shared::zeroed();
    let mut cf_cfg: BmsConfig = openseplos::shared::zeroed();
    cf_cfg.cells_in_series = 16;
    cf_cfg.cell_high_alarm_mv = 3550;
    cf_cfg.cell_ov_protection_release_mv = ov_recovery_mv;
    cf_cfg.cell_ov_protection_mv = cell_ov_mv;
    cf_cfg.full_release_soc = (release_soc * 10.0) as u16;
    cf_cfg.charge_request_voltage_10mv = 5760;
    let mut latched_s = 0u64;
    let mut fs = FullStats::default();
    let mut prev_latched = false;
    let mut dvcc = openseplos::charge::dvcc::DvccState::new();
    dvcc.init(&dvcc_cfg);
    let mut fb = openseplos::config::types::InverterFeedback::new();
    fb.handle_keepalive();
    use openseplos::charge::dvcc::FloatReason;
    let mut dv = DvccStats::default();

    let out = io::stdout();
    let mut out = out.lock();
    writeln!(out, "t,soc_c,soc_ekf,cc_ref,cc_bms,cc_vebus,current_a,cell_mv,temp_c,unc,pred_mv,max_cell_mv,ccl_c,ccl_rust,mb_soc,mb_max_mv,mb_min_mv,mb_spread_mv,mb_state,mb_fets").unwrap();
    let mut mb = MbStats::default();

    let t0 = ev[0].0.floor();
    let t_end = ev.last().unwrap().0;
    let mut k = 0usize;
    let mut t = t0;
    let mut step = 0u64;
    while t <= t_end {
        while k < ev.len() && ev[k].0 <= t {
            let (_, ref m, v) = ev[k];
            match m.as_str() {
                "battery/512/Dc/0/Current" => {
                    inp.i_a = Some(v);
                    if last_i_t > 0.0 {
                        span_gap = span_gap.max(ev[k].0 - last_i_t);
                    }
                    last_i_t = ev[k].0;
                }
                "battery/512/Dc/0/Voltage" => inp.v = Some(v),
                "battery/512/Dc/0/Temperature" => inp.t_c = Some(v),
                "battery/512/Soc" => inp.soc_c = Some(v),
                "vebus/275/Dc/0/Current" => inp.i_vebus = Some(v),
                "battery/512/System/MaxCellVoltage" => inp.max_cell_v = Some(v),
                "battery/512/System/MinCellVoltage" => inp.min_cell_v = Some(v),
                "battery/512/Info/MaxChargeCurrent" => inp.ccl_c = Some(v),
                "mb/soc" => {
                    inp.mb_soc = Some(v);
                    inp.mb_t = ev[k].0;
                }
                "mb/max_cell_mv" => inp.mb_max_mv = Some(v),
                "mb/min_cell_mv" => inp.mb_min_mv = Some(v),
                "mb/spread_mv" => inp.mb_spread_mv = Some(v),
                "mb/state" => inp.mb_state = Some(v as u8),
                "mb/fets" => inp.mb_fets = Some(v as u8),
                "mb/fail" => inp.mb_fail = Some(v as u8),
                _ => {}
            }
            k += 1;
        }
        // C SOC at 0.1 % (Modbus) where fresh, else the whole % from CAN.
        let mb_fresh = inp.mb_soc.is_some() && t - inp.mb_t < 5.0;
        let soc_c_best = if mb_fresh { inp.mb_soc } else { inp.soc_c };
        if let (Some(i), Some(v), Some(tc), Some(soc_c)) = (inp.i_a, inp.v, inp.t_c, soc_c_best) {
            let cell_mv = (v * 1000.0 / 16.0).round() as i16;
            let temp01 = (tc * 10.0).round() as i16;
            if !started {
                sys.init_from_soc((soc_c * 10.0) as i16, temp01);
                cc_bms = soc_c;
                cc_vebus = soc_c;
                started = true;
            }
            let prev_soc = sys.ekf.state.soc_permille as f64;
            let was_latched = prev_latched;
            if latch_sync {
                sys.cells_full(was_latched);
            }
            let depth_before = sys.step.depth();
            let bins_before = sys.step.bins();
            let r = sys.update((i * 1000.0).round() as i32, cell_mv, temp01, 1000);
            // A step to 100 % beyond what the current explains: a full sync.
            let expected = prev_soc + i / 3600.0 / cap_ah * 1000.0;
            if r.soc_permille == 1000 && prev_soc < 1000.0 && 1000.0 - expected > 2.0 {
                fs.syncs.push((t, (1000.0 - expected) / 10.0, was_latched, inp.max_cell_v.unwrap_or(0.0) * 1000.0, i));
            }
            // The SOH as the SOC task runs it (RTC time: the recording's).
            if i < 0.0 {
                discharged_ah += -i / 3600.0;
            }
            let total_10ah = (discharged_ah / 10.0).clamp(0.0, 65_535.0) as u16;
            let qualified = sys.soh.qualified;
            let cycles = openseplos::soc::soh::equivalent_cycles(total_10ah, rated_ah100);
            if r.capacity_updated && drop_gap && span_gap > gap_s {
                sys.drop_estimate();
                eprintln!("  t={:.0} capacity estimate {:.1} Ah across a {:.0} s gap: not given to the SOH", t, sys.capacity.last_estimate_mah as f64 / 1000.0, span_gap);
            }
            let anchored = sys.capacity.full_anchor;
            let step_ev = sys.step_pending;
            soh_report = sys.health(Some((t - UNIX_2000) as u32), cycles);
            if anchored {
                eprintln!("  t={:.0} step: the capacity learning's full anchor ({:.1} °C)", t, tc);
            }
            if let Some(e) = step_ev {
                use openseplos::soc::step::Event;
                let ah = |p: u16| p as f64 * cap_ah / 1000.0;
                match e {
                    Event::Done(d) => {
                        let c = openseplos::soc::step::corrected(d.q_top, d.temp_01c);
                        eprintln!(
                            "  t={:.0} step: Q_top {:.1} Ah ({:.1} Ah at 25 °C), {:.1} °C, {:.1} A",
                            t, ah(d.q_top), ah(c), d.temp_01c as f64 / 10.0, d.current_da as f64 / 10.0
                        );
                        steps.push((t, ah(d.q_top), d.temp_01c as f64 / 10.0, d.current_da as f64 / 10.0, ah(c)));
                    }
                    Event::Aborted(why) => {
                        eprintln!("  t={:.0} step: aborted, {:?} at {} ‰ ({:.1} °C)", t, why, depth_before, tc);
                        if step_debug {
                            let b: Vec<String> = bins_before.iter().map(|&v| if v == i16::MIN { "-".into() } else { v.to_string() }).collect();
                            eprintln!("      bins (newest first): {}", b.join(" "));
                        }
                    }
                }
            }
            {
                let st = &soh_report.state;
                if first_cal.is_none() && st.f.low_n > 0 {
                    first_cal = Some(t);
                }
                if let Some((c, src)) = st.target_raw() {
                    let ah = c as f64 * cap_ah / 1000.0;
                    if fused.last().map_or(true, |f| (f.1 - ah).abs() > 1e-6 || f.2 != src) {
                        fused.push((t, ah, src));
                    }
                }
                if t >= next_month {
                    let q = st.f.q_low();
                    eprintln!(
                        "  t={:.0} month: SOH {:.1} % ({:?}), target {}, Q_top median {} (n {}), Q_low {} ({}), anchors {} (n {}), model {:.1} % (calendar {:.1} %, {:.0} days)",
                        t, soh_report.soh as f64 / 10.0, soh_report.source,
                        st.target_raw().map_or("none".into(), |x| format!("{:.1} Ah", x.0 as f64 * cap_ah / 1000.0)),
                        st.f.top_median().map_or("none".into(), |x| format!("{:.1} Ah", x as f64 * cap_ah / 1000.0)), st.f.top_n,
                        q.map_or("none".into(), |x| format!("{:.1} Ah", x.0 as f64 * cap_ah / 1000.0)),
                        q.map_or("-".into(), |x| if x.1 == 0 { "prior".to_string() } else { format!("{} calibrations", x.1) }),
                        st.anchor_median().map_or("none".into(), |x| format!("{:.1} Ah", x as f64 * cap_ah / 1000.0)), st.n,
                        soh_report.model as f64 / 10.0, soh_report.calendar as f64 / 10.0, st.f.cal.age_eff_mh() as f64 / 24_000.0
                    );
                    next_month = t + 30.0 * 86_400.0;
                }
                if t - soh_day_t >= 86_400.0 {
                    if soh_day != 0 {
                        soh_max_move = soh_max_move.max(soh_report.soh.abs_diff(soh_day));
                    }
                    (soh_day, soh_day_t) = (soh_report.soh, t);
                }
            }
            if r.capacity_updated {
                let (tmin, tmax) = sys.capacity.last_span_temp;
                let q = sys.soh.qualified != qualified;
                let est = sys.capacity.last_estimate_mah as f64 / 1000.0;
                eprintln!(
                    "  t={:.0} capacity estimate {:.1} Ah (moving average {:.1}), span {:.1}..{:.1} °C, longest gap {:.0} s: {}; SOH {:.1} % ({:?})",
                    t, est, r.capacity_mah as f64 / 1000.0, tmin as f64 / 10.0, tmax as f64 / 10.0, span_gap,
                    if q { "qualified" } else { "not qualified" }, soh_report.soh as f64 / 10.0, soh_report.source
                );
                soh_est.push((t, est, tmin as f64 / 10.0, tmax as f64 / 10.0, q, span_gap));
            }
            if sys.capacity.anchor_state().map(|a| a.since_uah) == Some(0) {
                span_gap = 0.0; // a new anchor: a new span
            }
            cc_bms += i / 3600.0 / cap_ah * 100.0;
            cc_vebus += inp.i_vebus.unwrap_or(i) / 3600.0 / cap_ah * 100.0;
            let ekf = r.soc_permille as f64 / 10.0;
            if soc_c >= 100.0 && prev_soc_c < 100.0 {
                if cc_ref.is_some() {
                    anchor_err.push(cc_raw - 100.0);
                }
                cc_ref = Some(100.0);
                cc_raw = 100.0;
            } else if let Some(c) = cc_ref.as_mut() {
                let d = i / 3600.0 / cap_ah * 100.0;
                cc_raw += d; // unclamped, for the drift-at-full statistic
                *c = (*c + d).clamp(0.0, 100.0); // a full pack can't go above 100 %
            }
            prev_soc_c = soc_c;
            if let Some(c) = cc_ref {
                err_ekf.push((ekf - c).abs());
                err_c.push((soc_c - c).abs());
            }
            // The latch, 10 x 100 ms per replayed second, as the BMS task.
            {
                cf_rt.pack_voltage = (v * 100.0).round() as u16;
                cf_rt.soc_permille = r.soc_permille.clamp(0, 1000);
                cf_rt.max_cell_voltage = inp.max_cell_v.map_or(3300, |x| (x * 1000.0).round() as u16);
                cf_rt.min_cell_voltage = inp.min_cell_v.map_or(3300, |x| (x * 1000.0).round() as u16);
                cf_rt.filtered_current_10ma = (i * 100.0).round() as i16;
                cf_rt.current_flow =
                    if i > 0.5 { current_flow::CHARGING } else if i < -0.5 { current_flow::DISCHARGING } else { 0 };
                cf_rt.total_cell_voltage_mv = (v * 1000.0).round() as u32;
                for _ in 0..10 {
                    let mut rg = openseplos::alarms::Regs { rt: &mut cf_rt, cfg: &cf_cfg };
                    cf.rest_check(&mut rg);
                    cf.release_check(&mut rg);
                }
            }
            let latched = cf_rt.shutdown_flags & CELLS_FULL != 0;
            if latched { latched_s += 1; }
            if latched && ekf < 100.0 { fs.latched_below_100 += 1; }
            if latched && ekf < release_soc { fs.latched_below_release += 1; }
            let ccl_rust = inp.max_cell_v.map(|mv| {
                let l = openseplos::charge::derating::compute_charge_discharge_limits(
                    0, 0, latched, (mv * 1000.0).round() as u16, ccl_max, -(ccl_max as i16), cell_ov_mv,
                );
                cf.on_curve_zero(&mut openseplos::alarms::Regs { rt: &mut cf_rt, cfg: &cf_cfg }, l.cells_full);
                l.charge_limit as f64
            });
            if let (Some(a), Some(b), Some(mv)) = (inp.ccl_c, ccl_rust, inp.max_cell_v) {
                let e = (a - b).abs();
                err_ccl.push(e);
                if e >= 5.0 && ccl_worst.last().map_or(true, |w| t - w.0 > 600.0) {
                    ccl_worst.push((t, mv, a, b));
                }
            }
            if let (Some(mx), Some(mn)) = (inp.max_cell_v, inp.min_cell_v) {
                let (mx, mn) = ((mx * 1000.0).round() as u16, (mn * 1000.0).round() as u16);
                let inputs = openseplos::charge::dvcc::DvccInputs::from_feedback(
                    mx, mn, temp01, temp01, r.soc_permille.clamp(0, 1000) as u16, &fb,
                )
                .with_pack((v * 100.0).round() as u16, (i * 10.0).round() as i16);
                let was_float = dvcc.in_float;
                dvcc.update(&dvcc_cfg, &inputs);
                dv.n += 1;
                if dvcc.in_float { dv.float += 1; }
                if dvcc.in_float && !was_float {
                    match dvcc.float_reason {
                        FloatReason::Balanced => dv.by_balanced += 1,
                        FloatReason::AbsorptionTime => dv.by_time += 1,
                        FloatReason::CellStop => dv.by_stop += 1,
                        FloatReason::TailCurrent | FloatReason::TopCellTail => dv.by_tail += 1,
                        FloatReason::None => {}
                    }
                }
                if was_float && !dvcc.in_float { dv.rebulk += 1; }
                // DVCC's charge curve (the backstop; C's with `c-limits`).
                let curve = dvcc_cfg.charge_curve.map_or(u16::MAX, |c| c.limit_da(mx));
                if dvcc.ccl > curve.min(ccl_max * 10) { dv.above_c += 1; }
                if let Some(cc) = inp.ccl_c {
                    if cc == 0.0 {
                        dv.c_latched += 1;
                        if dvcc.in_float { dv.c_latched_float += 1; }
                    }
                }
                if mx >= 3500 && !dvcc.in_float { dv.absorb += 1; }
                dv.cvl_sum += dvcc.cvl as f64;
            }
            let now_latched = cf_rt.shutdown_flags & CELLS_FULL != 0;
            if now_latched && !prev_latched {
                fs.set_soc.push(ekf);
                fs.set_info.push((t, ekf, inp.max_cell_v.unwrap_or(0.0) * 1000.0, cell_mv, i));
            }
            prev_latched = now_latched;
            let d = (ekf - soc_c).abs();
            stats = (stats.0 + 1, stats.1 + d, stats.2.max(d));
            if mb_fresh {
                mb.n += 1;
                mb.ekf_vs_c.push(d);
                if let Some(sp) = inp.mb_spread_mv { mb.spread.push(sp); }
                if let (Some(g), Some(b)) = (inp.max_cell_v, inp.mb_max_mv) {
                    mb.gx_max_diff.push((g * 1000.0 - b).abs());
                    mb.top_cell_mv = mb.top_cell_mv.max(b);
                }
                if let (Some(g), Some(b)) = (inp.min_cell_v, inp.mb_min_mv) {
                    mb.gx_min_diff.push((g * 1000.0 - b).abs());
                }
                if let (Some(st), Some(f)) = (inp.mb_state, inp.mb_fets) {
                    *mb.states.entry((st, f)).or_default() += 1;
                }
                if inp.mb_fail.unwrap_or(0) != 0 { mb.fail_s += 1; }
            }
            if step % every == 0 {
                let o = |x: Option<f64>| x.filter(|_| mb_fresh).unwrap_or(f64::NAN);
                writeln!(
                    out,
                    "{:.0},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{},{:.1},{:.1},{},{:.0},{:.0},{:.0},{:.1},{:.0},{:.0},{:.0},{},{}",
                    t, soc_c, ekf, cc_ref.unwrap_or(f64::NAN), cc_bms, cc_vebus, i, cell_mv, tc,
                    r.uncertainty_permille as f64 / 10.0, r.predicted_voltage_mv,
                    inp.max_cell_v.map_or(f64::NAN, |v| v * 1000.0),
                    inp.ccl_c.unwrap_or(f64::NAN), ccl_rust.unwrap_or(f64::NAN),
                    o(inp.mb_soc), o(inp.mb_max_mv), o(inp.mb_min_mv), o(inp.mb_spread_mv),
                    inp.mb_state.filter(|_| mb_fresh).map_or(String::new(), |x| format!("0x{x:02X}")),
                    inp.mb_fets.filter(|_| mb_fresh).map_or(String::new(), |x| format!("0x{x:02X}"))
                )
                .unwrap();
            }
        }
        t += 1.0;
        step += 1;
    }
    let summary = |name: &str, v: &mut Vec<f64>| {
        if v.is_empty() {
            return;
        }
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mean = v.iter().sum::<f64>() / v.len() as f64;
        eprintln!(
            "  {:<22} mean {:5.1}  p50 {:5.1}  p95 {:5.1}  max {:5.1}  (n={})",
            name, mean, v[v.len() / 2], v[v.len() * 95 / 100], v[v.len() - 1], v.len()
        );
    };
    eprintln!("vs anchored coulomb reference (%-points):");
    summary("|EKF - ref|", &mut err_ekf);
    summary("|C - ref|", &mut err_c);
    if !err_ccl.is_empty() {
        let n = err_ccl.len() as f64;
        let within = |a: f64| err_ccl.iter().filter(|&&e| e <= a).count() as f64 / n * 100.0;
        eprintln!("CCL Rust vs C (A): exact {:.1} %, within 1 A {:.1} %, within 5 A {:.1} %",
            within(0.0), within(1.0), within(5.0));
        summary("|CCL Rust - C|", &mut err_ccl);
        for (t, mv, a, b) in ccl_worst.iter().take(12) {
            eprintln!("    t={:.0} max cell {:.3} V: C {:.0} A, Rust {:.0} A", t, mv, a, b);
        }
        if ccl_worst.len() > 12 {
            eprintln!("    ... {} more episodes with |diff| >= 5 A", ccl_worst.len() - 12);
        }
    }
    if dv.n > 0 {
        let pct = |x: u64| x as f64 / dv.n as f64 * 100.0;
        eprintln!("DVCC (open loop): float {:.1} % of the time, absorption (top cell >= 3.5 V) {:.2} %, mean CVL {:.2} V",
            pct(dv.float), pct(dv.absorb), dv.cvl_sum / dv.n as f64 / 10.0);
        eprintln!("  float entries: {} balanced, {} tail current, {} absorption time, {} cell stop; {} re-bulks; full charge due at the end: {}",
            dv.by_balanced, dv.by_tail, dv.by_time, dv.by_stop, dv.rebulk, dvcc.full_charge_due);
        eprintln!("  while C held CCL 0: DVCC in float {:.1} % of that time",
            if dv.c_latched > 0 { dv.c_latched_float as f64 / dv.c_latched as f64 * 100.0 } else { 0.0 });
        eprintln!("  CCL above the charge curve (the backstop): {} s (must be 0)", dv.above_c);
    }
    let mut abs_anchor: Vec<f64> = anchor_err.iter().map(|x| x.abs()).collect();
    summary("|ref drift at full|", &mut abs_anchor);
    if !anchor_err.is_empty() {
        eprintln!("  mean signed drift at full: {:+.1} % ({} cycles)",
            anchor_err.iter().sum::<f64>() / anchor_err.len() as f64, anchor_err.len());
    }
    if mb.n > 0 {
        eprintln!("Modbus ({:.1} h with fresh BMS data):", mb.n as f64 / 3600.0);
        summary("|EKF - C 0.1 %|", &mut mb.ekf_vs_c);
        summary("cell spread mV", &mut mb.spread);
        summary("|GX - BMS| max cell mV", &mut mb.gx_max_diff);
        summary("|GX - BMS| min cell mV", &mut mb.gx_min_diff);
        eprintln!("  highest cell {:.0} mV; failure bits set {} s", mb.top_cell_mv, mb.fail_s);
        let tot: u64 = mb.states.values().sum();
        for ((st, f), n) in &mb.states {
            eprintln!("  state 0x{st:02X} FETs 0x{f:02X}: {:5.1} %", *n as f64 * 100.0 / tot as f64);
        }
    }
    eprintln!("cells-full latch (Rust c-limits): held {:.1} % of the time", latched_s as f64 * 100.0 / stats.0.max(1) as f64);
    {
        let n = fs.set_soc.len();
        let below = fs.set_soc.iter().filter(|&&x| x < 99.95).count();
        eprintln!("  {} latch sets, EKF below 100 % at {} of them; latched with EKF < 100 %: {} s, < {:.0} %: {} s",
            n, below, fs.latched_below_100, release_soc, fs.latched_below_release);
        for (t, soc, top, avg, a) in fs.set_info.iter().filter(|x| x.1 < 99.95).take(10) {
            eprintln!("    t={:.0} EKF {:.1} %, top cell {:.0} mV, avg {} mV, {:+.1} A", t, soc, top, avg, a);
        }
        let mut jumps: Vec<f64> = fs.syncs.iter().map(|s| s.1).collect();
        eprintln!("  syncs to 100 %: {} ({} on the latch)", fs.syncs.len(), fs.syncs.iter().filter(|s| s.2).count());
        summary("sync jump %", &mut jumps);
        for (t, j, l, top, a) in fs.syncs.iter().filter(|s| s.1 >= 3.0).take(10) {
            eprintln!("    t={:.0} jump {:.1} %, latched {}, top cell {:.0} mV, {:+.1} A", t, j, l, top, a);
        }
    }
    eprintln!("capacity: tracker {} mAh, EKF {} mAh, {} estimates",
        sys.capacity.capacity_mah, sys.ekf.params.capacity_mah, sys.capacity.estimate_count);
    {
        let r = &soh_report;
        let st = &r.state;
        eprintln!(
            "SOH: {:.1} % ({:?}); cycle model {:.1} % at {} cycles (equivalent full, {:.0} Ah discharged); measured {}",
            r.soh as f64 / 10.0, r.source, r.cycle_model as f64 / 10.0,
            openseplos::soc::soh::equivalent_cycles((discharged_ah / 10.0).clamp(0.0, 65_535.0) as u16, rated_ah100),
            discharged_ah,
            if st.measured != 0 { format!("{:.1} %", st.measured as f64 / 10.0) } else { "not yet".into() }
        );
        eprintln!(
            "  estimates: {} qualified, {} not (temperature); median of the last {}: {}",
            st.qualified, st.rejected, st.n,
            st.median().map_or("none".into(), |m| format!("{:.1} Ah ({:.1} %)", st.ah100(m) as f64 / 100.0, m as f64 / 10.0))
        );
        let q: Vec<f64> = soh_est.iter().filter(|e| e.4).map(|e| e.1).collect();
        if !q.is_empty() {
            let mean = q.iter().sum::<f64>() / q.len() as f64;
            let sd = (q.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / q.len() as f64).sqrt();
            let (lo, hi) = q.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
            eprintln!("  qualified: mean {:.1} Ah, sd {:.1} Ah, range {:.1}..{:.1} Ah (of {:.0} rated)", mean, sd, lo, hi, cap_mah as f64 / 1000.0);
        }
        // The firmware counts without gaps: the same estimates without
        // those across a recording gap, through the SOH again.
        let mut clean = openseplos::soc::soh::Soh::new(rated_ah100);
        for (t, ah, lo, hi, _, _) in soh_est.iter().filter(|e| e.5 <= gap_s) {
            let now = Some((t - UNIX_2000) as u32);
            clean.tick(now);
            clean.estimate((ah * 1000.0) as i32, cap_mah, (lo * 10.0).round() as i16, (hi * 10.0).round() as i16, 1000, now);
        }
        clean.tick(Some((t - UNIX_2000) as u32));
        let (soh, src) = clean.reported(r.cycle_model);
        eprintln!(
            "  without estimates across a recording gap over {:.0} s: {} qualified, median {}; SOH {:.1} % ({:?})",
            gap_s, clean.qualified,
            clean.median().map_or("none".into(), |m| format!("{:.1} Ah", clean.ah100(m) as f64 / 100.0)),
            soh as f64 / 10.0, src
        );
        for (t, ah, lo, hi, q, gap) in &soh_est {
            eprintln!("    t={:.0} {:.1} Ah, {:.1}..{:.1} °C, gap {:.0} s{}", t, ah, lo, hi, gap, if *q { "" } else { "  (not qualified)" });
        }
    }
    {
        let st = &sys.step;
        eprintln!(
            "SOH: plateau step (threshold {} mV): {} runs started (to the first bin), {} completed, aborted: {} recharge, {} temperature, {} timeout, {} no crossing",
            st.step_mv, st.started, st.completed, st.aborted[0], st.aborted[1], st.aborted[2], st.aborted[3]
        );
        let stat = |v: &mut Vec<f64>| -> (f64, f64, f64) {
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let n = v.len();
            let med = if n % 2 == 1 { v[n / 2] } else { (v[n / 2 - 1] + v[n / 2]) / 2.0 };
            let mean = v.iter().sum::<f64>() / n as f64;
            let sd = (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n as f64).sqrt();
            let mut dev: Vec<f64> = v.iter().map(|x| (x - med).abs()).collect();
            dev.sort_by(|a, b| a.partial_cmp(b).unwrap());
            (med, 1.4826 * dev[n / 2], sd)
        };
        if !steps.is_empty() {
            let (m, r, sd) = stat(&mut steps.iter().map(|x| x.1).collect());
            let (mc, rc, sdc) = stat(&mut steps.iter().map(|x| x.4).collect());
            eprintln!("  Q_top as measured: n {}, median {:.1} Ah, robust sd {:.1} Ah ({:.1} %), sd {:.1} Ah", steps.len(), m, r, r / cap_ah * 100.0, sd);
            eprintln!("  Q_top at 25 °C:    median {:.1} Ah, robust sd {:.1} Ah ({:.1} %), sd {:.1} Ah", mc, rc, rc / cap_ah * 100.0, sdc);
            if steps.len() >= 4 {
                // Least squares Q = a + b (T - 25) + c (I - mean I).
                let n = steps.len() as f64;
                let im = steps.iter().map(|x| x.3).sum::<f64>() / n;
                let (mut s11, mut s12, mut s22, mut s1y, mut s2y, mut sy) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
                let (mut st1, mut st2) = (0.0, 0.0);
                for x in &steps {
                    let (a, b, y) = (x.2 - 25.0, x.3 - im, x.1);
                    s11 += a * a; s12 += a * b; s22 += b * b; s1y += a * y; s2y += b * y; sy += y; st1 += a; st2 += b;
                }
                // Centre the columns.
                let (s11, s12, s22) = (s11 - st1 * st1 / n, s12 - st1 * st2 / n, s22 - st2 * st2 / n);
                let (s1y, s2y) = (s1y - st1 * sy / n, s2y - st2 * sy / n);
                let det = s11 * s22 - s12 * s12;
                let slope_t = if s11 > 0.0 { s1y / s11 } else { f64::NAN };
                if det.abs() > 1e-9 {
                    let b = (s1y * s22 - s2y * s12) / det;
                    let c = (s2y * s11 - s1y * s12) / det;
                    eprintln!("  fit: {:+.2} Ah per °C, {:+.2} Ah per A (temperature alone: {:+.2} Ah per °C = {:+.2} ‰ of rated per °C; the firmware's K_T {} ‰)",
                        b, c, slope_t, slope_t / cap_ah * 1000.0, openseplos::soc::step::K_T_PERMILLE_PER_C);
                }
            }
        }
        if let Some(t0) = first_cal {
            let after: Vec<f64> = fused.iter().filter(|f| f.0 >= t0).map(|f| f.1).collect();
            let (lo, hi) = after.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
            eprintln!("  fused capacity after the first Q_low calibration (t={:.0}): {:.1}..{:.1} Ah ({} changes)", t0, lo, hi, after.len());
        } else {
            eprintln!("  no Q_low calibration (no anchor estimate spanning 50 % with 3 Q_tops before it)");
        }
        for (t, ah, src) in &fused {
            eprintln!("    t={:.0} target {:.1} Ah ({:?})", t, ah, src);
        }
        eprintln!("  the reported SOH's largest move in a day: {:.1} %", soh_max_move as f64 / 10.0);
        let r = &soh_report;
        eprintln!("  end: SOH {:.1} % ({:?}), confidence {:#06x}, model {:.1} %", r.soh as f64 / 10.0, r.source, r.confidence, r.model as f64 / 10.0);
    }
    if stats.0 > 0 {
        eprintln!(
            "{:.1} h replayed: |EKF - C| mean {:.1} %, max {:.1} %; end EKF {:.1} %, C {:.0} %, cc_bms {:.1} %, cc_vebus {:.1} %",
            stats.0 as f64 / 3600.0,
            stats.1 / stats.0 as f64,
            stats.2,
            sys.ekf.state.soc_permille as f64 / 10.0,
            inp.soc_c.unwrap_or(0.0),
            cc_bms,
            cc_vebus
        );
    }
}

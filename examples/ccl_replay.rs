//! Replay batlog recordings (tools/batlog) through the charge current limit:
//! the balancing learner (`outputs::balance_learn`), the EKF's polarization
//! (`soc::system`), `charge::ccl` and DVCC, once a second, as the firmware
//! runs them, for six variants side by side:
//!
//! | variant | IR mode (0xA009) | cold limit (0xA00A) |
//! |---|---|---|
//! | `C` | off, and C's curve in place of the backstop (the firmware before 2026-12-06; the `c-limits` curve) | off |
//! | `raw` | off: the backstop on the raw voltage | off |
//! | `comp` | the compensated curve only | off |
//! | `sop` | the state-of-power limit only | off |
//! | `cold` | off | on |
//! | `all` | auto (both) | on (the default) |
//!
//!   (gzcat batlog-*.jsonl.gz; cat batlog-today.jsonl) | cargo ccl-replay [--prime] [--json out.json] [-v]
//!
//! `--prime`: run the learner over the whole recording first and go on with
//! it (as a pack that has learned for days, not restarted; the default starts
//! empty, so the first days run on the backstop on the raw voltage until
//! the bands are Active). `-v`: the learning state changes as they happen.
//!
//! The reference for "extra", "cut" and "held" is `C`, the limit the
//! recorded current followed; `over@top` counts the samples at or above the
//! top-cell target where a variant is above `raw` (the backstop on the raw
//! voltage: must be none), `>C@top` those where it is above `C`.
//!
//! **Open loop**: the recorded current followed the limits of the firmware
//! that ran then, not these. The replay shows what each variant would have
//! *sent* for the same cells and current: where it would have allowed more
//! (an upper bound on the extra charge: the charger and the sun may not
//! have had it), where it would have cut, and that no limit exceeds the
//! backstop on the raw voltage near the top. It cannot show how the cells
//! would have moved under the higher current (`dvcc_sim` closes the loop).
//! See `src/charge/CCL_TESTPLAN.md`.
//!
//! Samples as `learn_replay`: the cells from FC04 0x1100, the current and
//! temperatures from FC04 0x1000 of the same second (or one next to it),
//! the status bytes rt+0x58..0x69 from FC01 0x1200 (balance mask, alarm,
//! protection, MOSFET and failure bits). The config is the development pack's page
//! (testdata/pack_config_page.bin): 16S, 290 Ah, 180 A, OVP 3600 mV, top-cell
//! target 3520 mV.

use std::collections::BTreeMap;
use std::io::{self, BufRead, Write};
use std::sync::atomic::Ordering;

use openseplos::charge::ccl::{self, Runner};
use openseplos::charge::dvcc::{DvccState, CCL_PARTS};
use openseplos::comms::can::limits::{dvcc_config, dvcc_inputs, gate_limits};
use openseplos::config::status_bits::mosfet;
use openseplos::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use openseplos::outputs::balance_learn::{Learner, Sample, T_BANDS};
use openseplos::soc::system::{polarization_word, SocSystem};

fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let k = format!("\"{}\":", key);
    let rest = &line[line.find(&k)? + k.len()..];
    if let Some(r) = rest.strip_prefix('"') {
        return r.find('"').map(|e| &r[..e]);
    }
    Some(rest[..rest.find([',', '}']).unwrap_or(rest.len())].trim())
}

fn hex(s: &str) -> Option<Vec<u8>> {
    (0..s.len() / 2).map(|i| u8::from_str_radix(s.get(2 * i..2 * i + 2)?, 16).ok()).collect()
}

const Y2000: i64 = 946_684_800;
/// (name, IR mode, cold mode, C's curve in place of the backstop).
const VARIANTS: [(&str, u8, u8, bool); 6] =
    [("C", 1, 1, true), ("raw", 1, 1, false), ("comp", 2, 1, false), ("sop", 3, 1, false), ("cold", 1, 0, false), ("all", 0, 0, false)];
/// The backstop on the raw voltage: nothing above it at the top.
const RAW: usize = 1;
const NV: usize = VARIANTS.len();
/// A charge: from the current above 5 A until 30 min without 2 A.
const CHARGE_ON_DA: i32 = 50;
const CHARGE_OFF_DA: i32 = 20;
const CHARGE_END_SECS: i64 = 1800;

#[derive(Clone, Copy, Default)]
struct Pack {
    current_10ma: i16,
    temp: [u16; 3], // avg, max, min (0.1 K)
    pack_10mv: u16,
    soc: u16,
}

#[derive(Clone, Default)]
struct Charge {
    start: i64,
    end: i64,
    secs: u64,
    ah: f64,
    vmax: u16,
    above_3450_s: u64,
    above_3500_s: u64,
    allowance_ah: [f64; NV],
    /// Seconds C's limit held the recorded current (within 2 A).
    old_held_s: u64,
    /// In those seconds, what each variant would have allowed more (Ah,
    /// an upper bound).
    extra_ah: [f64; NV],
    /// Where a variant is below the recorded current and below C's
    /// limit: what it would have cut (Ah).
    cut_ah: [f64; NV],
    /// Samples with the highest cell at or above the top-cell target where
    /// a variant is above the backstop on the raw voltage (must be none),
    /// and where it is above C's curve.
    over_at_top: [u64; NV],
    over_c_at_top: [u64; NV],
    /// What bound the `all` variant, seconds per code (`ccl::binding`).
    binding: [u64; 11],
    /// Seconds each variant had the IR correction in force.
    ir_on_s: [u64; NV],
    min_temp_dc: i16,
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let json = args.iter().skip_while(|a| *a != "--json").nth(1).cloned();
    let prime = args.iter().any(|a| a == "--prime");
    let verbose = args.iter().any(|a| a == "-v");
    let (mut pack, mut cells, mut flags) = (BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
    for line in io::stdin().lock().lines().map_while(Result::ok) {
        let (Some(q), Some(r), Some(t)) = (field(&line, "q"), field(&line, "r"), field(&line, "t")) else { continue };
        let (Some(r), Ok(t)) = (hex(r), t.parse::<f64>()) else { continue };
        if r.len() < 5 || r[2] as usize != r.len() - 5 {
            continue;
        }
        let (d, t) = (&r[3..r.len() - 2], t.round() as i64);
        let w = |k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        if q.starts_with("00041000") && d.len() == 36 {
            pack.insert(t, Pack { current_10ma: w(1) as i16, temp: [w(9), w(12), w(13)], pack_10mv: w(0), soc: w(5) });
        } else if q.starts_with("00041100") && d.len() == 52 {
            cells.insert(t, core::array::from_fn::<u16, 16, _>(w));
        } else if q.starts_with("00011200") && d.len() == 18 {
            flags.insert(t, <[u8; 18]>::try_from(d).unwrap());
        }
    }
    let near = |t: i64| pack.get(&t).or_else(|| pack.get(&(t - 1))).or_else(|| pack.get(&(t + 1))).copied();
    let near_flags = |t: i64| flags.get(&t).or_else(|| flags.get(&(t - 1))).or_else(|| flags.get(&(t + 1))).copied();

    let flash = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin")).expect("testdata/pack_config_page.bin");
    let cfg: BmsConfig = unsafe { core::ptr::read_unaligned(flash[..].as_ptr() as *const BmsConfig) };
    let dcfg = dvcc_config(&cfg, &openseplos::storage::settings::Settings::DEFAULT);
    let mut dcfg_c = dcfg;
    dcfg_c.charge_curve = Some(openseplos::charge::derating::ChargeCurve::C(openseplos::charge::derating::curve_for(cfg.cell_ov_protection_mv)));
    let dcfg_of = |k: usize| if VARIANTS[k].3 { &dcfg_c } else { &dcfg };
    let rated = { cfg.rated_capacity_ah100 };
    let fb = InverterFeedback::new();

    // The samples, as the firmware sees them once a second.
    let mut samples: Vec<(i64, BmsRuntimeState)> = Vec::new();
    for (&t, c) in &cells {
        let Some(p) = near(t) else { continue };
        let mut rt: BmsRuntimeState = unsafe { core::mem::zeroed() };
        rt.cell_voltages = *c;
        rt.max_cell_voltage = *c.iter().max().unwrap();
        rt.min_cell_voltage = *c.iter().filter(|&&v| v > 0).min().unwrap_or(&0);
        rt.pack_current = p.current_10ma;
        rt.filtered_current_10ma = p.current_10ma;
        (rt.avg_temperature, rt.max_temperature, rt.min_temperature) = (p.temp[0], p.temp[1], p.temp[2]);
        rt.pack_voltage = p.pack_10mv;
        rt.soc_permille = p.soc as i16;
        if let Some(f) = near_flags(t) {
            let b = |off: usize| f[off - 0x58];
            rt.balance_mask = b(0x5E) as u16 | (b(0x5F) as u16) << 8;
            rt.voltage_flags = b(0x61);
            rt.temperature_flags = b(0x62);
            rt.ambient_flags = b(0x63);
            rt.current_flags = b(0x64) as u16 | (b(0x65) as u16) << 8;
            rt.soc_balance_flags = b(0x66);
            rt.mosfet_flags = b(0x67);
            rt.failure_flags = b(0x69);
        }
        rt.mosfet_flags |= mosfet::STARTUP_COMPLETE;
        samples.push((t, rt));
    }
    if samples.is_empty() {
        eprintln!("no samples (batlog FC04 0x1000 / 0x1100 lines on stdin)");
        std::process::exit(1);
    }
    let t0 = samples[0].0;
    let sample = |t: i64, rt: &BmsRuntimeState| -> ([u16; 16], i32, Option<i16>, bool) {
        let temp = match rt.avg_temperature {
            0 => None,
            k => Some(openseplos::measure::ntc::k10_to_dc(k)),
        };
        let _ = t;
        (rt.cell_voltages, rt.pack_current as i32, temp, ccl::learning_paused(rt))
    };
    let mut learner = Learner::new();
    learner.restore(None);
    // The learner's clock: primed, the replay runs on after the priming
    // pass (an hour's gap), the same learner, as a pack that has run for
    // days without a restart (a restored record is not believed until 9
    // windows of the new run, `ccl::MIN_WINDOWS`).
    let mut t_learn = -t0;
    if prime {
        for (t, rt) in &samples {
            let (c, i, temp, paused) = sample(*t, rt);
            learner.tick(&Sample { t: (t + t_learn) as u32, current_10ma: i, cells_mv: &c, bleeding: rt.balance_mask, epoch: Some((t - Y2000) as u32), temp_deci_c: temp, paused });
        }
        t_learn += samples[samples.len() - 1].0 - t0 + 3600;
    }

    let mut soc = SocSystem::new(rated as i32 * 10);
    {
        let (_, avg, temp) = SocSystem::read_inputs(&samples[0].1);
        soc.init_from_ocv(avg, temp);
    }
    let mut runners: Vec<Runner> = (0..NV).map(|_| Runner::new()).collect();
    let mut dvcc: Vec<DvccState> = (0..NV).map(|k| {
        let mut d = DvccState::new();
        d.init(dcfg_of(k));
        d
    }).collect();
    let top_target = dcfg.top_cell_target_mv;
    let mut charges: Vec<Charge> = Vec::new();
    let mut cur: Option<Charge> = None;
    let mut quiet_since = 0i64;
    let mut rows = String::new();
    let mut last_t = None;
    let mut totals = Charge { min_temp_dc: i16::MAX, ..Default::default() };
    // (highest cell mV, all / raw, all / C, current 0.1 A, all 0.1 A, the
    // lower of raw and C 0.1 A)
    let mut ratios: Vec<(u16, f64, f64, i32, i32, i32)> = Vec::new();
    for (t, rt) in &samples {
        let (t, rt) = (*t, rt);
        let dt: i64 = last_t.map_or(1, |p: i64| (t - p).clamp(1, 30));
        last_t = Some(t);
        let (c, i, temp, paused) = sample(t, rt);
        learner.tick(&Sample { t: (t + t_learn) as u32, current_10ma: i, cells_mv: &c, bleeding: rt.balance_mask, epoch: Some((t - Y2000) as u32), temp_deci_c: temp, paused });
        let l = *learner.learned();
        let (ima, avg, tc) = SocSystem::read_inputs(rt);
        soc.update(ima, avg, tc, dt as i32 * 1000);
        let pol = polarization_word(&soc.ekf, ima);
        let mut ccl_v = [0u16; NV];
        let mut parts = [[0u16; CCL_PARTS]; NV];
        for (k, &(_, ir, cold, _)) in VARIANTS.iter().enumerate() {
            ccl::IR_MODE.store(ir, Ordering::Relaxed);
            ccl::COLD_MODE.store(cold, Ordering::Relaxed);
            let r = &mut runners[k];
            let before = r.out.mode;
            r.step(rt, &l, dcfg_of(k), rated, false, pol, None);
            if verbose && k == NV - 1 {
                for (idx, st, why) in r.model.changes() {
                    let what = if idx < T_BANDS { format!("band {}-{} °C", 5 * idx, 5 * idx + 5) } else { format!("cell {}", idx - T_BANDS + 1) };
                    println!("{t}: {what} -> {} (reasons {why:#x})", ["learning", "active", "rejected", "?"][st as usize]);
                }
                if r.out.mode != before {
                    println!("{t}: mode in force {} (band {}, R {}-{} µΩ)", r.out.mode, r.out.band, r.out.r_lo, r.out.r_hi);
                }
            }
            let inputs = r.apply(dvcc_inputs(rt, &fb));
            dvcc[k].update(dcfg_of(k), &inputs);
            ccl_v[k] = gate_limits(rt, dvcc[k].ccl, dvcc[k].dcl, false).0;
            parts[k] = dvcc[k].ccl_parts;
        }
        let i_da = i / 10;
        let vmax = rt.max_cell_voltage;
        // `all` against `raw` and `C`, per sample (the ratio table).
        if ccl_v[RAW] > 0 && ccl_v[0] > 0 {
            ratios.push((vmax, ccl_v[NV - 1] as f64 / ccl_v[RAW] as f64, ccl_v[NV - 1] as f64 / ccl_v[0] as f64, i_da, ccl_v[NV - 1] as i32,
                ccl_v[RAW].min(ccl_v[0]) as i32));
        }
        // The charges.
        if cur.is_none() && i_da > CHARGE_ON_DA {
            cur = Some(Charge { start: t, vmax: 0, min_temp_dc: i16::MAX, ..Default::default() });
        }
        if i_da > CHARGE_OFF_DA {
            quiet_since = t;
        }
        for ch in cur.iter_mut().chain(std::iter::once(&mut totals)) {
            ch.end = t;
            ch.secs += dt as u64;
            ch.ah += (i_da.max(0) as f64 / 10.0) * dt as f64 / 3600.0;
            ch.vmax = ch.vmax.max(vmax);
            ch.min_temp_dc = ch.min_temp_dc.min(rt.min_temperature as i16 - 2731);
            if vmax >= 3450 {
                ch.above_3450_s += dt as u64;
            }
            if vmax >= 3500 {
                ch.above_3500_s += dt as u64;
            }
            let old = ccl_v[0] as i32;
            let held = i_da > 0 && i_da + 20 >= old && old + 10 < dcfg.max_charge_current as i32;
            if held {
                ch.old_held_s += dt as u64;
            }
            for k in 0..NV {
                let v = ccl_v[k] as i32;
                ch.allowance_ah[k] += v as f64 / 10.0 * dt as f64 / 3600.0;
                if held && v > old {
                    ch.extra_ah[k] += (v - old) as f64 / 10.0 * dt as f64 / 3600.0;
                }
                if v < old && i_da > v {
                    ch.cut_ah[k] += (i_da.min(old) - v) as f64 / 10.0 * dt as f64 / 3600.0;
                }
                if vmax >= top_target && v > ccl_v[RAW] as i32 {
                    ch.over_at_top[k] += 1;
                }
                if vmax >= top_target && v > old {
                    ch.over_c_at_top[k] += 1;
                }
                if runners[k].out.mode != ccl::mode::RAW {
                    ch.ir_on_s[k] += dt as u64;
                }
            }
            let w = ccl::report(&runners[NV - 1], &parts[NV - 1], ccl_v[NV - 1], &l, &[i16::MIN; 16]);
            ch.binding[(w[3] as usize).min(10)] += dt as u64;
        }
        if let Some(ch) = cur.take() {
            if t - quiet_since >= CHARGE_END_SECS {
                if ch.ah >= 5.0 {
                    charges.push(ch);
                }
            } else {
                cur = Some(ch);
            }
        }
        if json.is_some() && (t - t0) % 10 == 0 {
            let o = &runners[NV - 1].out;
            let n = |v: u16| if v == u16::MAX { "null".to_string() } else { format!("{:.1}", v as f64 / 10.0) };
            rows += &format!(
                "{{\"t\": {t}, \"i\": {:.1}, \"vmax\": {vmax}, \"ccl\": [{}], \"raw\": {}, \"comp\": {}, \"sop\": {}, \"cold\": {}, \"mode\": {}, \"r_lo\": {}, \"pending_mv\": {:.1}}},\n",
                i as f64 / 100.0,
                ccl_v.iter().map(|&v| n(v)).collect::<Vec<_>>().join(", "),
                n(o.raw), n(o.comp), n(o.sop), n(o.cold), o.mode, o.r_lo, runners[NV - 1].pending_dmv as f64 / 10.0
            );
        }
    }
    if let Some(ch) = cur.take() {
        if ch.ah >= 5.0 {
            charges.push(ch);
        }
    }

    let le = *learner.learned();
    println!("{} samples, {} charges of 5 Ah or more{}", samples.len(), charges.len(), if prime { " (learner primed)" } else { "" });
    let bands: Vec<String> = (0..T_BANDS)
        .filter(|&k| le.r_abs_uohm[k] != 0)
        .map(|k| format!("{}-{} °C {} µΩ ± {} ({} windows, {})", 5 * k, 5 * k + 5, le.r_abs_uohm[k], le.r_abs_spread_uohm[k], le.r_abs_count[k],
            ["learning", "active", "rejected", "?"][runners[NV - 1].model.bands[k].state as usize]))
        .collect();
    println!("resistance at the end: {}; windows dropped {:?} (paused, bleeding, trend, range)", bands.join(", "), le.rejected);
    let names: Vec<&str> = VARIANTS.iter().map(|v| v.0).collect();
    let print = |label: String, ch: &Charge| {
        println!("{label}: {:.1} h, {:.0} Ah in, highest cell {} mV, >= 3450 mV {:.0} min, >= 3500 mV {:.0} min, lowest {:.1} °C",
            ch.secs as f64 / 3600.0, ch.ah, ch.vmax, ch.above_3450_s as f64 / 60.0, ch.above_3500_s as f64 / 60.0, ch.min_temp_dc as f64 / 10.0);
        println!("  {:>5} {:>11} {:>9} {:>8} {:>8} {:>8} {:>7}", "", "allowed Ah", "extra Ah", "cut Ah", "IR on h", "over@top", ">C@top");
        for k in 0..NV {
            println!("  {:>5} {:>11.0} {:>9.1} {:>8.1} {:>8.1} {:>8} {:>7}", names[k], ch.allowance_ah[k], ch.extra_ah[k], ch.cut_ah[k],
                ch.ir_on_s[k] as f64 / 3600.0, ch.over_at_top[k], ch.over_c_at_top[k]);
        }
        let b: Vec<String> = ch.binding.iter().enumerate().filter(|(_, &s)| s > 0)
            .map(|(k, &s)| format!("{} {:.0} min", ["max", "OVP taper", "temperature", "SOC", "GX", "backstop", "compensated", "SoP", "cold", "hard stop", "ramp"][k], s as f64 / 60.0))
            .collect();
        println!("  C's limit held the current {:.0} min; what bound `all`: {}", ch.old_held_s as f64 / 60.0, b.join(", "));
    };
    for (n, ch) in charges.iter().enumerate() {
        print(format!("charge {} ({}..{})", n + 1, ch.start, ch.end), ch);
    }
    print("all samples".to_string(), &totals);
    // Per sample, `all` against the reference by the highest cell: the
    // lowest ratio and the 5th percentile (every sample, and charging
    // above 2 A); the least room above the recorded charge current on the
    // plateau; the lowest highest cell where `all` cut the recorded current
    // (below it, where neither `raw` nor `C` was).
    println!("all / reference per sample by the highest cell (lowest, 5th percentile; charging > 2 A: lowest, 5th percentile, samples):");
    for (name, pick) in [("raw", 1usize), ("C", 2)] {
        for lim in [3350u16, 3380, 3400] {
            let stat = |charging: bool| {
                let mut v: Vec<f64> = ratios.iter().filter(|x| x.0 < lim && (!charging || x.3 > 20)).map(|x| if pick == 1 { x.1 } else { x.2 }).collect();
                v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                if v.is_empty() { (f64::NAN, f64::NAN, 0) } else { (v[0], v[v.len() / 20], v.len()) }
            };
            let (a, b) = (stat(false), stat(true));
            println!("  {name:>3} < {lim} mV: {:.2} / {:.2}; charging {:.2} / {:.2} ({} samples)", a.0, a.1, b.0, b.1, b.2);
        }
    }
    let room = ratios.iter().filter(|x| x.0 < 3400 && x.3 > 20).map(|x| x.4 - x.3).min();
    let cut_from = ratios.iter().filter(|x| x.3 > 0 && x.4 < x.3.min(x.5)).map(|x| x.0).min();
    println!("  least room above the recorded charge current below 3400 mV: {}; `all` cut the recorded current (below it where raw and C were not) from a highest cell of {} mV",
        room.map_or("-".into(), |r| format!("{:.1} A", r as f64 / 10.0)), cut_from.map_or("-".into(), |v| v.to_string()));
    if let Some(p) = json {
        let mut f = std::fs::File::create(&p).expect("--json file");
        let ch: Vec<String> = charges.iter().map(|c| format!(
            "{{\"start\": {}, \"end\": {}, \"ah\": {:.1}, \"vmax\": {}, \"min_3450\": {:.1}, \"min_3500\": {:.1}, \"allowed_ah\": {:?}, \"extra_ah\": {:?}, \"cut_ah\": {:?}, \"over_at_top\": {:?}, \"over_c_at_top\": {:?}, \"binding_s\": {:?}}}",
            c.start, c.end, c.ah, c.vmax, c.above_3450_s as f64 / 60.0, c.above_3500_s as f64 / 60.0,
            c.allowance_ah.map(|x| (x * 10.0).round() / 10.0), c.extra_ah.map(|x| (x * 10.0).round() / 10.0),
            c.cut_ah.map(|x| (x * 10.0).round() / 10.0), c.over_at_top, c.over_c_at_top, c.binding)).collect();
        writeln!(f, "{{\"variants\": {:?}, \"charges\": [{}], \"rows\": [\n{}]}}", names, ch.join(", "), rows.trim_end().trim_end_matches(',')).unwrap();
        println!("JSON: {p}");
    }
}

//! Replay batlog recordings (tools/batlog) through `outputs::balance_learn`,
//! to compare it with `tools/balance_analysis.py` on the same data.
//!
//!   (zcat batlog-*.jsonl.gz; cat batlog-today.jsonl) | cargo learn-replay [-v] [--json out.json]
//!
//! `-v`: each window that gave the average cell's resistance.
//!
//! One sample per second of recording, built as balance_analysis.py's
//! `load` does: the cells from FC04 0x1100, the current from the FC04
//! 0x1000 reply of the same second (or the one before or after), the
//! balance mask (runtime+0x5E) from FC01 0x1200, the cells' mean
//! temperature from 0x1000 word 9 (0.1 K). The RTC time is the recording's.

use std::collections::BTreeMap;
use std::io::{self, BufRead, Write};

use openseplos::outputs::balance_learn::{Event, Learner, Sample, NO_CROSSING, T_BANDS, UNKNOWN_I16};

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

/// Seconds from 1970 to 2000 (the BMS clock's epoch).
const Y2000: i64 = 946_684_800;

fn main() {
    let json = std::env::args().skip_while(|a| a != "--json").nth(1);
    let verbose = std::env::args().any(|a| a == "-v");
    let (mut current, mut cells, mut mask, mut temp) = (BTreeMap::new(), BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
    for line in io::stdin().lock().lines().map_while(Result::ok) {
        let (Some(q), Some(r), Some(t)) = (field(&line, "q"), field(&line, "r"), field(&line, "t")) else { continue };
        let (Some(r), Ok(t)) = (hex(r), t.parse::<f64>()) else { continue };
        if r.len() < 5 || r[2] as usize != r.len() - 5 {
            continue;
        }
        let (d, t) = (&r[3..r.len() - 2], t.round() as i64);
        let w = |k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        if q.starts_with("00041000") && d.len() == 36 {
            current.insert(t, w(1) as i16 as i32);
            temp.insert(t, w(9) as i32 - 2731);
        } else if q.starts_with("00041100") && d.len() == 52 {
            cells.insert(t, (0..16).map(w).filter(|&v| v > 0).collect::<Vec<u16>>());
        } else if q.starts_with("00011200") && d.len() == 18 {
            mask.insert(t, d[6] as u16 | (d[7] as u16) << 8);
        }
    }
    let near = |m: &BTreeMap<i64, i32>, t: i64| m.get(&t).or_else(|| m.get(&(t - 1))).or_else(|| m.get(&(t + 1))).copied();
    let near_mask = |t: i64| mask.get(&t).or_else(|| mask.get(&(t - 1))).or_else(|| mask.get(&(t + 1))).copied().unwrap_or(0);
    let mut l = Learner::new();
    l.restore(None);
    let mut charges = Vec::new();
    let (mut n_samples, mut first_t) = (0u64, None);
    for (&t, c) in &cells {
        let Some(i) = near(&current, t) else { continue };
        first_t.get_or_insert(t);
        n_samples += 1;
        let before = l.learned().charges;
        let temp_deci_c = near(&temp, t).map(|k| k as i16);
        let windows = l.learned().r_abs_windows;
        let ev = l.tick(&Sample { t: (t - first_t.unwrap()) as u32, current_10ma: i, cells_mv: c, bleeding: near_mask(t), epoch: Some((t - Y2000) as u32), temp_deci_c, paused: false });
        if verbose && l.learned().r_abs_windows != windows {
            let le = l.learned();
            println!("window ending {t}: average cell {} µΩ at {:.1} °C", le.r_abs_last_uohm, le.r_abs_last_deci_c as f64 / 10.0);
        }
        if ev == Event::Save && l.learned().charges != before {
            charges.push((t, l.learned().lag_mah, l.learned().balance_ma, l.learned().pairs));
        }
    }
    let le = *l.learned();
    let n = le.cells as usize;
    println!("{n_samples} samples, {n} cells, {} resistance windows, {} knee charges", le.r_windows, le.charges);
    let r: Vec<String> = (0..n)
        .map(|c| if le.r_uohm[c] == UNKNOWN_I16 { "-".into() } else { format!("{:.3}", le.r_uohm[c] as f64 / 1000.0) })
        .collect();
    println!("relative resistance (mΩ): {}", r.join(" "));
    let bands: Vec<String> = (0..T_BANDS)
        .filter(|&k| le.r_abs_uohm[k] != 0)
        .map(|k| format!("{}..{} °C: {:.3} mΩ ({} windows)", 5 * k, 5 * k + 5, le.r_abs_uohm[k] as f64 / 1000.0, le.r_abs_count[k]))
        .collect();
    println!("average cell resistance, {} windows: {}", le.r_abs_windows, bands.join(", "));
    for (t, lag, ma, pairs) in &charges {
        let lag: Vec<String> = (0..n).map(|c| if lag[c] == NO_CROSSING { "-".into() } else { format!("{:.2}", lag[c] as f64 / 1000.0) }).collect();
        println!("knee charge ending {t}: lag (Ah) {}; balance current {ma} mA after {pairs} pairs", lag.join(" "));
    }
    let leak: Vec<String> = (0..n).map(|c| if le.leak_ua[c] == UNKNOWN_I16 { "-".into() } else { le.leak_ua[c].to_string() }).collect();
    println!("relative leakage (µA): {}", leak.join(" "));
    println!("bleed minutes since the last knee charge: {:?}", &le.bleed_min[..n]);
    if let Some(p) = json {
        let mut f = std::fs::File::create(p).expect("--json file");
        let lags: Vec<String> = charges
            .iter()
            .map(|(t, lag, _, _)| {
                let v: Vec<String> = (0..n).map(|c| if lag[c] == NO_CROSSING { "null".into() } else { format!("{:.3}", lag[c] as f64 / 1000.0) }).collect();
                format!("{{\"end\": {t}, \"lag_ah\": [{}]}}", v.join(", "))
            })
            .collect();
        let rr: Vec<String> = (0..n).map(|c| if le.r_uohm[c] == UNKNOWN_I16 { "null".into() } else { format!("{:.4}", le.r_uohm[c] as f64 / 1000.0) }).collect();
        writeln!(f, "{{\"r_mohm\": [{}], \"knee\": [{}]}}", rr.join(", "), lags.join(", ")).unwrap();
    }
}

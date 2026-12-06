//! Replay a batlog recording (tools/batlog, Modbus on RS485-1) through
//! `balance.rs` and compare its cell mask and state with what the C
//! firmware on the pack reported.
//!
//!   (zcat batlog-*.jsonl.gz; cat batlog-today.jsonl) | cargo balance-replay
//!
//! Per FC01 0x1200 poll (runtime+0x58..0x69): the C mask rt+0x5E/0x5F and
//! state rt+0x68, its state rt+0x60 and failures rt+0x69. The cells come
//! from the last FC04 0x1100 reply, the balancing config from the last
//! FC04 0x1300 (cfg 0x02, 0x9A..0xA4) and FC01 0x1400 (cfg+0xDB) replies.
//! The ambient temperature (rt+0x54) is not polled; it is set to 25 °C, so
//! the temperature window (rt+0x68 bit3) is never replayed.
//!
//! Between two polls the Rust side runs one 100 ms tick per 100 ms of
//! recording (sort, then tick, as the BMS task), on the held inputs.

use std::io::{self, BufRead};

use openseplos::alarms::Regs;
use openseplos::config::offsets::{cfg, rt};
use openseplos::config::types::{BmsConfig, BmsRuntimeState};
use openseplos::outputs::balance::Balance;
use openseplos::shared::{bytes_mut, zeroed};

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

fn cells_of(m: u16) -> String {
    (0..16).filter(|i| m >> i & 1 != 0).map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(",")
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}

/// Byte `at` of the runtime in a 0x1200 coil reply (runtime+0x58.. raw).
fn coil_byte(d: &[u8], at: usize) -> u8 {
    d[at - rt::CELL_LOW_MAP]
}

fn main() {
    let mut rt: BmsRuntimeState = zeroed();
    let mut cfg: BmsConfig = zeroed();
    rt.avg_ambient_temp = 2981;
    let mut bal = Balance::new();
    let (mut have_cells, mut have_cfg, mut have_flags) = (false, false, false);
    let mut last_t: Option<f64> = None;
    let (mut n, mut same_mask, mut same_state) = (0u64, 0u64, 0u64);
    let (mut c_on, mut r_on, mut both_on) = (0u64, 0u64, 0u64);
    let mut diffs: Vec<(f64, u16, u16, u8, u8, u16, u16)> = Vec::new();
    let mut in_diff = false;

    for line in io::stdin().lock().lines().map_while(Result::ok) {
        let (Some(q), Some(r), Some(t)) = (field(&line, "q"), field(&line, "r"), field(&line, "t")) else {
            continue;
        };
        let (Some(q), Some(r), Ok(t)) = (hex(q), hex(r), t.parse::<f64>()) else { continue };
        if q.len() < 6 || r.len() < 5 || r[1] != q[1] || r.len() != 5 + r[2] as usize {
            continue;
        }
        let reg = u16::from_be_bytes([q[2], q[3]]);
        let d = &r[3..3 + r[2] as usize];
        let w = |i: usize| u16::from_be_bytes([d[2 * i], d[2 * i + 1]]);
        match (q[1], reg) {
            (4, 0x1100) if d.len() >= 32 => {
                for c in 0..16 {
                    rt.cell_voltages[c] = w(c);
                }
                have_cells = true;
            }
            (4, 0x1300) if d.len() >= 0xA6 => {
                // Register k = cfg u16 at 2k (big-endian on the wire).
                let config = bytes_mut(&mut cfg);
                for o in [
                    cfg::CELLS_IN_SERIES,
                    cfg::BALANCE_TEMP_HIGH,
                    cfg::BALANCE_TEMP_LOW,
                    cfg::STATIC_BALANCE_TIME,
                    cfg::BALANCE_START,
                    cfg::BALANCE_OPEN_DIFF,
                    cfg::BALANCE_STOP_DIFF,
                ] {
                    put16(config, o, w(o / 2));
                }
                // Static balancing limit in 100 ms ticks (C 0x0800A8xx:
                // cfg+0x9E hours -> rt+0x7D).
                rt.static_balance_ticks = cfg.static_balance_time_h as u32 * 36_000;
                have_cfg = true;
            }
            (1, 0x1400) if d.len() >= 8 => {
                cfg.balance_switches = d[cfg::BALANCE_SWITCHES - cfg::VOLTAGE_SWITCHES];
                have_flags = true;
            }
            (1, 0x1200) if d.len() >= 18 => {
                if !(have_cells && have_cfg && have_flags) {
                    continue;
                }
                rt.pack_state = coil_byte(d, rt::STATE);
                rt.failure_flags = coil_byte(d, rt::FAILURE);
                let ticks = last_t.map_or(1, |l| (((t - l) * 10.0).round() as i64).clamp(1, 600));
                last_t = Some(t);
                for _ in 0..ticks {
                    let mut g = Regs { rt: &mut rt, cfg: &cfg };
                    bal.sort(&mut g);
                    bal.tick(&mut g);
                }
                let c_mask = u16::from_le_bytes([coil_byte(d, rt::BALANCE_MASK), coil_byte(d, rt::BALANCE_MASK + 1)]);
                let c_state = coil_byte(d, rt::BALANCE);
                let r_mask = rt.balance_mask;
                let r_state = rt.balance_flags;
                n += 1;
                same_mask += (c_mask == r_mask) as u64;
                same_state += (c_state == r_state) as u64;
                c_on += (c_mask != 0) as u64;
                r_on += (r_mask != 0) as u64;
                both_on += (c_mask != 0 && r_mask != 0) as u64;
                let differ = c_mask != r_mask || c_state != r_state;
                if differ && !in_diff {
                    let cells = rt.cell_voltages;
                    let (mx, mn) = (*cells.iter().max().unwrap(), *cells.iter().min().unwrap());
                    diffs.push((t, c_mask, r_mask, c_state, r_state, mx, mn));
                }
                in_diff = differ;
            }
            _ => {}
        }
    }
    if n == 0 {
        eprintln!("no 0x1200 polls with cells and config");
        return;
    }
    println!(
        "config: start {} mV, margin {} mV, spread trigger {} mV, temp {}..{} (0.1 K), static {} h, cfg+0xDB 0x{:02X}",
        { cfg.balance_start_mv },
        { cfg.balance_stop_diff_mv },
        { cfg.balance_open_diff_mv },
        { cfg.balance_temp_low_k10 },
        { cfg.balance_temp_high_k10 },
        { cfg.static_balance_time_h },
        cfg.balance_switches
    );
    let pct = |x: u64| x as f64 * 100.0 / n as f64;
    println!("{n} polls: mask equal {:.2} %, state equal {:.2} %", pct(same_mask), pct(same_state));
    println!("balancing polls: C {c_on}, Rust {r_on}, both {both_on}");
    println!("{} differing stretches (first 25):", diffs.len());
    for (t, cm, rm, cs, rs, mx, mn) in diffs.iter().take(25) {
        println!(
            "  t={t:.0} C [{}] 0x{cs:02X}  Rust [{}] 0x{rs:02X}  cells {mn}..{mx} mV",
            cells_of(*cm),
            cells_of(*rm)
        );
    }
}

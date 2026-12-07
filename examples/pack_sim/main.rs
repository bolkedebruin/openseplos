//! Closed-loop pack simulator: the firmware's protection, limits and SOC
//! code against a simulated 16S LFP pack, its sensors and an inverter, in
//! seeded adversarial scenarios, with safety invariants checked every step.
//!
//!   cargo pack-sim [seeds] [first-seed]       seeds over all scenarios (default 210 from 1)
//!   cargo pack-sim --scenario NAME[,NAME] ... only these scenarios
//!   cargo pack-sim --seed S --scenario NAME [--verbose]   replay one run
//!   cargo pack-sim --hours H ...              every run this long
//!   cargo pack-sim --jobs N ...               worker processes (default: the CPUs)
//!   cargo pack-sim --self-test                the invariants catch broken loops
//!   cargo pack-sim --list                     the scenarios
//!
//! Seed `s` runs scenario `s mod n` of the list (all, or `--scenario`); a
//! run is a function of its seed and its scenario. The summary has one line
//! per scenario (runs, violations, known findings, what fired), the
//! closest approach to each timed invariant, the coverage of the
//! protections, and every violation with its seed and a state dump. The
//! exit code is 1 on a violation that is not a known finding. The model,
//! the invariants and their sources, the findings:
//! `examples/pack_sim/README.md`.

mod fw;
mod inverter;
mod plant;
mod rng;
mod scenario;
mod sim;

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Write};
use std::process::{Command, Stdio};

use scenario::NAMES;
use sim::{Sabotage, Sim, EVENTS, MARGINS};

struct Args {
    seeds: u64,
    first: u64,
    scenarios: Vec<&'static str>,
    one: Option<u64>,
    verbose: bool,
    hours: Option<f64>,
    jobs: usize,
    worker: Option<(u64, u64)>,
    self_test: bool,
}

fn parse() -> Args {
    let mut a = Args {
        seeds: 210,
        first: 1,
        scenarios: NAMES.to_vec(),
        one: None,
        verbose: false,
        hours: None,
        jobs: std::thread::available_parallelism().map_or(1, |n| n.get()),
        worker: None,
        self_test: false,
    };
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut pos = Vec::new();
    let mut k = 0;
    while k < argv.len() {
        let v = |k: usize| argv.get(k + 1).unwrap_or_else(|| usage(&format!("{} needs a value", argv[k]))).clone();
        match argv[k].as_str() {
            "--scenario" => {
                let list = v(k);
                a.scenarios = list
                    .split(',')
                    .map(|n| *NAMES.iter().find(|x| **x == n).unwrap_or_else(|| usage(&format!("unknown scenario {n} (--list)"))))
                    .collect();
                k += 1;
            }
            "--seed" => {
                a.one = Some(v(k).parse().unwrap_or_else(|_| usage("--seed S")));
                k += 1;
            }
            "--hours" => {
                a.hours = Some(v(k).parse().unwrap_or_else(|_| usage("--hours H")));
                k += 1;
            }
            "--jobs" => {
                a.jobs = v(k).parse().unwrap_or_else(|_| usage("--jobs N"));
                k += 1;
            }
            "--worker" => {
                let w = v(k);
                let (i, n) = w.split_once('/').unwrap_or_else(|| usage("--worker I/N"));
                a.worker = Some((i.parse().unwrap(), n.parse().unwrap()));
                k += 1;
            }
            "--verbose" | "-v" => a.verbose = true,
            "--self-test" => a.self_test = true,
            "--list" => {
                for n in NAMES {
                    println!("{n}");
                }
                std::process::exit(0);
            }
            "--help" | "-h" => usage(""),
            s if s.starts_with('-') => usage(&format!("unknown option {s}")),
            s => pos.push(s.parse::<u64>().unwrap_or_else(|_| usage(&format!("not a number: {s}")))),
        }
        k += 1;
    }
    if let Some(&n) = pos.first() {
        a.seeds = n;
    }
    if let Some(&f) = pos.get(1) {
        a.first = f;
    }
    a
}

fn usage(msg: &str) -> ! {
    if !msg.is_empty() {
        eprintln!("pack_sim: {msg}");
    }
    eprintln!("usage: cargo pack-sim [seeds] [first-seed] [--scenario NAME[,NAME]] [--seed S [--verbose]] [--hours H] [--jobs N] [--list] [--self-test]");
    std::process::exit(2);
}

/// The scenario of seed `s`.
fn scenario_of(a: &Args, s: u64) -> &'static str {
    a.scenarios[(s % a.scenarios.len() as u64) as usize]
}

/// One run; its result as lines for the parent.
fn run_one(a: &Args, s: u64) -> Vec<String> {
    let name = scenario_of(a, s);
    let mut rng = rng::Rng::new(s);
    let sc = scenario::make(name, &mut rng);
    let duration = a.hours.map_or(sc.duration_s, |h| h * 3600.0);
    let started = std::time::Instant::now();
    let out = Sim::new(sc, s, a.verbose, None).run(duration);
    let mut lines = vec![format!(
        "R {s} {name} {} {} {:.4},{:.4} {:.4} {:.1} {:.1} {:.0} {:.3}",
        out.violations.len(),
        out.fired.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","),
        out.max_cell_v,
        out.max_inner_v,
        out.min_cell_v,
        out.max_cell_c,
        out.max_fet_c,
        out.sim_s,
        started.elapsed().as_secs_f64()
    )];
    lines.push(format!("M {s} {} {:.3}", out.closest.iter().map(|x| format!("{x:.3}")).collect::<Vec<_>>().join(","), out.cold_ah));
    for v in &out.violations {
        lines.push(format!("V {s} {name} {} {:.1} {}", v.name, v.t, v.msg));
        for d in v.dump.lines() {
            lines.push(format!("D {s} {d}"));
        }
    }
    lines
}

#[derive(Default)]
struct PerScenario {
    runs: u64,
    violations: u64,
    known: u64,
    fired_runs: [u64; EVENTS.len()],
    max_cell_v: f64,
    max_inner_v: f64,
    min_cell_v: f64,
    max_cell_c: f64,
    max_fet_c: f64,
    sim_h: f64,
}

/// Known findings: violations the simulator found in the firmware, written
/// up in `examples/pack_sim/README.md` ("Findings") and kept visible in
/// every summary; they do not fail the run. Anything else does.
fn known(name: &str, msg: &str) -> Option<&'static str> {
    // F1: DVCC gives the full DCL until the SOC estimate trips the SOC low
    // protection (`function_switches` "Under SOC protect", on in the
    // development pack's config).
    if name == "quiet" && msg.starts_with("SOC low prot") {
        return Some("F1");
    }
    // F2: a current reading off toward discharge (charge) holds the state
    // at discharging (charging), where `mosfet_drive::control` switches the
    // charge (discharge) MOSFET on, also in the start-up window.
    if name == "forced_off_cuts" && (msg.contains("start-up window, state 0x01") || msg.contains("start-up window, state 0x02")) {
        return Some("F2");
    }
    None
}

/// Each sabotage on its scenario until an expected invariant fires.
fn self_test() -> ! {
    let mut failed = false;
    for (mode, name, expected) in Sabotage::ALL {
        let mut caught = None;
        for s in 1..=20u64 {
            let mut rng = rng::Rng::new(s);
            let sc = scenario::make(name, &mut rng);
            let d = sc.duration_s;
            let out = Sim::new(sc, s, false, Some(mode)).run(d);
            if let Some(v) = out.violations.iter().find(|v| expected.contains(&v.name)) {
                caught = Some((s, v.name, v.msg.clone()));
                break;
            }
        }
        match caught {
            Some((s, inv, msg)) => println!("self-test {mode:?} ({name}): caught by {inv} at seed {s}: {msg}"),
            None => {
                failed = true;
                println!("self-test {mode:?} ({name}): NOT caught in 20 seeds (expected {expected:?})");
            }
        }
    }
    std::process::exit(failed as i32);
}

fn main() {
    let a = parse();
    if a.self_test {
        self_test();
    }
    let seeds: Vec<u64> = match a.one {
        Some(s) => vec![s],
        None => (a.first..a.first + a.seeds).collect(),
    };

    if let Some((i, n)) = a.worker {
        let out = std::io::stdout();
        let mut out = out.lock();
        for (k, &s) in seeds.iter().enumerate() {
            if k as u64 % n == i {
                for l in run_one(&a, s) {
                    writeln!(out, "{l}").unwrap();
                }
                out.flush().unwrap();
            }
        }
        return;
    }

    let started = std::time::Instant::now();
    let mut lines: Vec<String> = Vec::new();
    if a.one.is_some() || a.jobs <= 1 || seeds.len() == 1 {
        for &s in &seeds {
            let l = run_one(&a, s);
            if a.one.is_some() {
                for x in &l {
                    if !x.starts_with('R') {
                        println!("{x}");
                    }
                }
            }
            lines.extend(l);
        }
    } else {
        // Worker processes: the firmware keeps its state in statics, so
        // one run at a time per process.
        let exe = std::env::current_exe().expect("current_exe");
        let base: Vec<String> = std::env::args().skip(1).filter(|x| x != "--verbose" && x != "-v").collect();
        let jobs = a.jobs.min(seeds.len());
        let children: Vec<_> = (0..jobs)
            .map(|i| {
                Command::new(&exe)
                    .args(&base)
                    .args(["--worker", &format!("{i}/{jobs}")])
                    .stdout(Stdio::piped())
                    .spawn()
                    .expect("spawn a worker")
            })
            .collect();
        let readers: Vec<_> = children
            .into_iter()
            .map(|mut c| {
                std::thread::spawn(move || {
                    let out = c.stdout.take().unwrap();
                    let l: Vec<String> = BufReader::new(out).lines().map_while(Result::ok).collect();
                    let ok = c.wait().map(|s| s.success()).unwrap_or(false);
                    (l, ok)
                })
            })
            .collect();
        for r in readers {
            let (l, ok) = r.join().unwrap();
            if !ok {
                eprintln!("pack_sim: a worker failed");
                std::process::exit(3);
            }
            lines.extend(l);
        }
    }

    // The summary.
    let mut per: BTreeMap<&str, PerScenario> = BTreeMap::new();
    let mut fired_total = [0u64; EVENTS.len()];
    let mut violations: Vec<(u64, String)> = Vec::new();
    let mut dumps: BTreeMap<u64, Vec<String>> = BTreeMap::new();
    let mut cpu = 0.0;
    let mut closest = [(0.0f64, 0u64); MARGINS.len()];
    let mut cold_ah = (0.0f64, 0u64);
    let mut done = 0;
    for l in &lines {
        let f: Vec<&str> = l.splitn(11, ' ').collect();
        match f[0] {
            "R" => {
                done += 1;
                let name = NAMES.iter().find(|n| **n == f[2]).unwrap();
                let p = per.entry(name).or_insert_with(|| PerScenario { min_cell_v: 9.0, max_cell_c: -99.0, max_fet_c: -99.0, ..Default::default() });
                p.runs += 1;
                for (k, x) in f[4].split(',').enumerate() {
                    if x != "0" {
                        p.fired_runs[k] += 1;
                        fired_total[k] += 1;
                    }
                }
                let (v, inner) = f[5].split_once(',').unwrap();
                p.max_cell_v = p.max_cell_v.max(v.parse().unwrap());
                p.max_inner_v = p.max_inner_v.max(inner.parse().unwrap());
                p.min_cell_v = p.min_cell_v.min(f[6].parse().unwrap());
                p.max_cell_c = p.max_cell_c.max(f[7].parse().unwrap());
                p.max_fet_c = p.max_fet_c.max(f[8].parse().unwrap());
                p.sim_h += f[9].parse::<f64>().unwrap() / 3600.0;
                cpu += f[10].parse::<f64>().unwrap();
            }
            "M" => {
                let seed: u64 = f[1].parse().unwrap();
                let cold: f64 = f[3].parse().unwrap();
                if cold > cold_ah.0 {
                    cold_ah = (cold, seed);
                }
                for (k, x) in f[2].split(',').enumerate() {
                    let x: f64 = x.parse().unwrap();
                    if x > closest[k].0 {
                        closest[k] = (x, seed);
                    }
                }
            }
            "V" => {
                let p = per.entry(NAMES.iter().find(|n| **n == f[2]).unwrap()).or_insert_with(|| PerScenario { min_cell_v: 9.0, max_cell_c: -99.0, max_fet_c: -99.0, ..Default::default() });
                if known(f[3], l.splitn(6, ' ').nth(5).unwrap_or("")).is_some() {
                    p.known += 1;
                } else {
                    p.violations += 1;
                }
                violations.push((f[1].parse().unwrap(), l[2..].to_string()));
            }
            "D" => dumps.entry(f[1].parse().unwrap()).or_default().push(l.splitn(3, ' ').nth(2).unwrap_or("").to_string()),
            _ => {}
        }
    }
    if a.one.is_none() {
        println!("pack-sim: {done} runs (seeds {}..{}), {:.1} s wall, {:.1} s CPU", a.first, a.first + a.seeds - 1, started.elapsed().as_secs_f64(), cpu);
    }
    println!("{:<17} {:>5} {:>5} {:>5} {:>6} {:>6} {:>6} {:>6} {:>6} {:>6}  fired (runs)", "scenario", "runs", "viol", "known", "sim h", "max V", "OCV+", "min V", "max°C", "FET°C");
    for (name, p) in &per {
        let fired: Vec<String> = EVENTS.iter().zip(p.fired_runs.iter()).filter(|(_, n)| **n > 0).map(|(e, n)| format!("{e} {n}")).collect();
        println!(
            "{:<17} {:>5} {:>5} {:>5} {:>6.1} {:>6.3} {:>6.3} {:>6.3} {:>6.1} {:>6.1}  {}",
            name, p.runs, p.violations, p.known, p.sim_h, p.max_cell_v, p.max_inner_v, p.min_cell_v, p.max_cell_c, p.max_fet_c, fired.join(", ")
        );
    }
    let c: Vec<String> = MARGINS.iter().zip(closest.iter()).map(|(n, (x, s))| if *x > 0.0 { format!("{n} {:.0} % (seed {s})", x * 100.0) } else { format!("{n} -") }).collect();
    println!("closest approach (longest time with the current still flowing, of each bound): {}", c.join(", "));
    if cold_ah.0 > 0.0 {
        println!("most charge taken in below 0 °C (a cell): {:.2} Ah (seed {})", cold_ah.0, cold_ah.1);
    }
    let never: Vec<&str> = EVENTS.iter().zip(fired_total.iter()).filter(|(_, n)| **n == 0).map(|(e, _)| *e).collect();
    println!("coverage: {} of {} protections and events fired in at least one run; never: {}", EVENTS.len() - never.len(), EVENTS.len(), if never.is_empty() { "-".to_string() } else { never.join(", ") });
    violations.sort_by_key(|v| v.0);
    let is_known = |v: &str| {
        let f: Vec<&str> = v.splitn(5, ' ').collect();
        known(f[2], f.get(4).copied().unwrap_or(""))
    };
    let (known_v, new_v): (Vec<_>, Vec<_>) = violations.iter().partition(|(_, v)| is_known(v).is_some());
    if !known_v.is_empty() {
        let mut by: BTreeMap<&str, (std::collections::BTreeSet<u64>, &str)> = BTreeMap::new();
        for (seed, v) in &known_v {
            let e = by.entry(is_known(v).unwrap()).or_insert_with(|| (Default::default(), v.as_str()));
            e.0.insert(*seed);
        }
        println!("known findings (README.md, \"Findings\"; they do not fail the run):");
        for (id, (seeds, first)) in by {
            let list: Vec<String> = seeds.iter().take(8).map(|s| s.to_string()).collect();
            println!("  {id}: {} runs (seeds {}{}), e.g. seed {first}", seeds.len(), list.join(", "), if seeds.len() > 8 { ", ..." } else { "" });
        }
    }
    if new_v.is_empty() {
        println!("invariant violations: 0");
        return;
    }
    println!("invariant violations: {} (replay: cargo pack-sim --seed S --scenario NAME{} --verbose)", new_v.len(), a.hours.map_or(String::new(), |h| format!(" --hours {h}")));
    let mut shown = std::collections::BTreeSet::new();
    for (s, v) in &new_v {
        println!("  seed {v}");
        if shown.insert(*s) {
            for d in dumps.get(s).into_iter().flatten() {
                println!("    {d}");
            }
        }
    }
    std::process::exit(1);
}

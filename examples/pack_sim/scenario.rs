//! The scenarios: each draws its parameters from the run's seed and gives
//! the config, the cells, the inverter, the supply and load profile, the
//! faults on a timeline, and the run's length.

use openseplos::config::switches;
use openseplos::config::types::BmsConfig;

use crate::inverter::Behaviour;
use crate::plant::{NtcFault, PackSpec, TapFault, NTC_AMBIENT, NTC_POWER};
use crate::rng::Rng;

/// What the supply and the load want from the battery.
#[derive(Clone, Copy, Debug)]
pub enum Profile {
    /// Nothing.
    Rest,
    /// A constant want (A, + = charge).
    Constant(f64),
    /// Charge at `charge_a` until the battery takes nothing for 5 min (the
    /// charge is over: CCL 0, CV, or a MOSFET open), then discharge at
    /// `discharge_a` until it gives nothing for 2 min; again.
    Cycle { charge_a: f64, discharge_a: f64, charging: bool },
    /// A new random want every `hold_s` (mean, exponential) between
    /// -`discharge_a` and +`charge_a`.
    Steps { charge_a: f64, discharge_a: f64, hold_s: f64 },
}

/// The profile's state in a run.
pub struct ProfileState {
    pub p: Profile,
    quiet_s: f64,
    next_s: f64,
    want: f64,
}

impl ProfileState {
    pub fn new(p: Profile) -> Self {
        Self { p, quiet_s: 0.0, next_s: 0.0, want: 0.0 }
    }

    /// The want at `t`, given the battery current of the last step.
    pub fn want(&mut self, t: f64, i_bat: f64, rng: &mut Rng) -> f64 {
        match &mut self.p {
            Profile::Rest => 0.0,
            Profile::Constant(a) => *a,
            Profile::Cycle { charge_a, discharge_a, charging } => {
                if i_bat.abs() < 0.5 {
                    self.quiet_s += 0.1;
                } else {
                    self.quiet_s = 0.0;
                }
                let end = if *charging { 300.0 } else { 120.0 };
                if self.quiet_s > end {
                    *charging = !*charging;
                    self.quiet_s = 0.0;
                }
                if *charging { *charge_a } else { -*discharge_a }
            }
            Profile::Steps { charge_a, discharge_a, hold_s } => {
                if t >= self.next_s {
                    self.want = rng.uniform(-*discharge_a, *charge_a);
                    self.next_s = t + (-rng.f64().max(1e-9).ln()) * *hold_s;
                }
                self.want
            }
        }
    }
}

/// A change at a time of the run.
#[derive(Clone, Copy, Debug)]
pub enum Event {
    Tap(usize, Option<TapFault>),
    Ntc(usize, Option<NtcFault>),
    /// The AFE does not answer for this long (s).
    AfeOut(f64),
    /// Each AFE read fails with this probability from now on.
    AfeFlaky(f64),
    /// The current-sense chip does not answer for this long (s).
    GaugeOut(f64),
    /// The current-sense offset drifts this much per hour from now on.
    GaugeDrift(f64),
    /// An output short for this long (s).
    Short(f64),
    /// The MCU restarts after being off this long (s).
    Restart(f64),
    Ambient(f64),
}

pub struct Scenario {
    pub name: &'static str,
    pub cfg: BmsConfig,
    pub pack: PackSpec,
    pub inv: Behaviour,
    pub inv_max_charge_a: f64,
    pub inv_max_discharge_a: f64,
    pub inv_dead_s: usize,
    pub inv_lag_s: f64,
    pub profile: Profile,
    pub duration_s: f64,
    pub events: Vec<(f64, Event)>,
    pub afe_noise_mv: f64,
    pub gauge_offset_a: Option<f64>,
    pub gauge_gain: Option<f64>,
    pub gauge_noise_a: f64,
    pub ntc_noise: f64,
    /// The SOC record the first start finds (SOC error, fraction), None:
    /// no record (SOC from the rest voltage).
    pub soc_record_error: Option<f64>,
    /// A run that must not trip any protection.
    pub quiet: bool,
}

pub const NAMES: [&str; 22] = [
    "baseline",
    "weak_cell",
    "imbalance",
    "sense_wire_break",
    "stuck_cell",
    "noisy",
    "ntc_fault",
    "current_offset",
    "offset_trickle",
    "afe_comms",
    "inv_ignore_ccl",
    "inv_ignore_cvl",
    "inv_ignore_dcl",
    "can_loss",
    "cold_charge",
    "heat_soak",
    "short_circuit",
    "load_steps",
    "cycles_ageing",
    "restart",
    "gauge_loss",
    "pack_thresholds",
];

/// The development pack's config page (16S 290 Ah, 180 A, cell OVP 3600 mV)
/// or the Seplos factory default (16S 200 Ah, 80 A, cell OVP 3650 mV), with the
/// rated capacity, the configured currents and the SOC record scaled to
/// `ah` (the board's thresholds stay).
pub fn config(rng: &mut Rng, ah: f64) -> BmsConfig {
    let mut c = if rng.chance(0.5) {
        let flash = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin")).expect("testdata/pack_config_page.bin");
        unsafe { core::ptr::read_unaligned(flash.as_ptr() as *const BmsConfig) }
    } else {
        BmsConfig::c_factory_default()
    };
    let ah100 = (ah * 100.0).round() as u16;
    c.rated_capacity_ah100 = ah100;
    c.charge_capacity_ah100 = ah100;
    c.remaining_capacity_ah100 = ah100 / 2;
    let rate = (ah.round() as u16).max(10);
    c.charge_request_current_a = { c.charge_request_current_a }.min(rate);
    let d = -({ c.discharge_request_current_a } as i16);
    c.discharge_request_current_a = (-(d.min(rate as i16))) as u16;
    c
}

/// A capacity: small packs cycle faster in simulated time.
fn capacity(rng: &mut Rng) -> f64 {
    rng.pick(&[50.0, 100.0, 100.0, 200.0, 280.0])
}

fn base(rng: &mut Rng, name: &'static str, soc: (f64, f64), duration_s: f64) -> Scenario {
    let ah = capacity(rng);
    with_capacity(rng, name, soc, duration_s, ah)
}

/// A pack the board's current thresholds suit (200-280 Ah): for the
/// scenarios that push the current past them.
fn base_big(rng: &mut Rng, name: &'static str, soc: (f64, f64), duration_s: f64) -> Scenario {
    let ah = rng.pick(&[200.0, 280.0]);
    with_capacity(rng, name, soc, duration_s, ah)
}

fn with_capacity(rng: &mut Rng, name: &'static str, soc: (f64, f64), duration_s: f64, ah: f64) -> Scenario {
    let soc = rng.uniform(soc.0, soc.1);
    let cfg = config(rng, ah);
    let max_a = { cfg.charge_request_current_a } as f64;
    Scenario {
        name,
        cfg,
        pack: PackSpec::healthy(ah, soc),
        inv: Behaviour::default(),
        inv_max_charge_a: (max_a * rng.uniform(1.0, 1.5)).min(250.0),
        inv_max_discharge_a: (max_a * rng.uniform(1.0, 1.5)).min(250.0),
        inv_dead_s: rng.range(0, 3) as usize,
        inv_lag_s: rng.uniform(0.3, 3.0),
        profile: Profile::Rest,
        duration_s,
        events: Vec::new(),
        afe_noise_mv: 1.0,
        gauge_offset_a: None,
        gauge_gain: None,
        gauge_noise_a: 0.05,
        ntc_noise: 1.0,
        soc_record_error: if rng.chance(0.5) { Some(rng.uniform(-0.05, 0.05)) } else { None },
        quiet: false,
    }
}

/// An inverter maximum past one of the charge thresholds: the current
/// alarm and limiter (`limiter_current_a`), the over-current protection
/// (`charge_oc_a`), the secondary one (`secondary_charge_oc_a`); and,
/// sometimes, the passive limiter (`function_switches` bit7) off, so the
/// over-current protections are reached.
fn charge_beyond(rng: &mut Rng, cfg: &mut BmsConfig) -> f64 {
    if rng.chance(0.4) {
        cfg.function_switches &= !switches::function::PASSIVE_LIMITER;
    }
    let oc = { cfg.charge_oc_a } as f64;
    let oc2 = { cfg.secondary_charge_oc_a } as f64;
    match rng.range(0, 2) {
        0 => rng.uniform(0.5, 1.0) * oc,
        1 => rng.uniform(1.0, 1.3) * oc,
        _ => (rng.uniform(1.0, 1.3) * oc2).min(400.0),
    }
}

/// An inverter maximum past one of the discharge thresholds: the
/// over-current protection (`discharge_oc_a`), the secondary one
/// (`secondary_discharge_oc_a`), the short-circuit comparator
/// (`short_circuit_a`).
fn discharge_beyond(rng: &mut Rng, cfg: &BmsConfig) -> f64 {
    let oc = -({ cfg.discharge_oc_a } as f64);
    let oc2 = -({ cfg.secondary_discharge_oc_a } as f64);
    match rng.range(0, 3) {
        0 => rng.uniform(0.3, 1.0) * oc,
        1 => rng.uniform(1.0, 1.3) * oc,
        2 => (rng.uniform(1.0, 1.2) * oc2).min(400.0),
        _ => rng.uniform(0.9, 1.1) * -({ cfg.short_circuit_a } as f64),
    }
}

/// The cell-difference failure (`failure_switches` bit4, off in both configs) on in
/// half the runs.
fn cell_difference_failure(rng: &mut Rng, cfg: &mut BmsConfig) {
    if rng.chance(0.5) {
        cfg.failure_switches |= switches::failure::CELL_DIFFERENCE;
    }
}

fn cycle(rng: &mut Rng, ah: f64, lo_c: f64, hi_c: f64, charging: bool) -> Profile {
    Profile::Cycle { charge_a: ah * rng.uniform(lo_c, hi_c), discharge_a: ah * rng.uniform(lo_c, hi_c), charging }
}

/// The scenario `name` for this run.
pub fn make(name: &str, rng: &mut Rng) -> Scenario {
    match name {
        // Healthy cells and sensors, an inverter that follows every limit,
        // a charge/discharge cycle at 0.2-0.5 C-rate from anywhere: no
        // protection may trip.
        "baseline" => {
            let charging = rng.chance(0.5);
            let soc = if charging { rng.uniform(0.6, 0.95) } else { rng.uniform(0.08, 0.4) };
            let mut s = base(rng, "baseline", (soc, soc), 5400.0);
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.5, charging);
            s.quiet = true;
            s
        }
        // One cell with less capacity and more resistance, cycled to both
        // ends.
        "weak_cell" => {
            let charging = rng.chance(0.6);
            let soc = if charging { rng.uniform(0.7, 0.92) } else { rng.uniform(0.15, 0.35) };
            let mut s = base(rng, "weak_cell", (soc, soc), 3600.0);
            let w = rng.range(0, 15) as usize;
            s.pack.weak = Some((w, rng.uniform(0.6, 0.85), rng.uniform(1.5, 3.0), rng.uniform(1.0, 5.0)));
            s.profile = cycle(rng, s.pack.nominal_ah, 0.3, 0.7, charging);
            s
        }
        // Cells apart in SOC and a wide spread of self-discharge.
        "imbalance" => {
            let charging = rng.chance(0.6);
            let soc = if charging { rng.uniform(0.7, 0.9) } else { rng.uniform(0.15, 0.35) };
            let mut s = base(rng, "imbalance", (soc, soc), 3600.0);
            s.pack.soc_spread = rng.uniform(0.03, 0.10);
            // Self-discharge 1-5 % a month, cells up to 5x apart (a
            // defective cell 25 % a month).
            s.pack.leak_spread = rng.uniform(2.0, 5.0);
            s.pack.leak_per_month = rng.uniform(0.01, 0.05);
            cell_difference_failure(rng, &mut s.cfg);
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.6, charging);
            s
        }
        // A sense tap opens (the cell reads ~0, the one above both) or reads
        // garbage, mid-run.
        "sense_wire_break" => {
            let mut s = base(rng, "sense_wire_break", (0.5, 0.95), 2400.0);
            let cell = rng.range(0, 14) as usize;
            let f = if rng.chance(0.6) { TapFault::Open } else { TapFault::Garbage };
            s.events.push((rng.uniform(60.0, 900.0), Event::Tap(cell, Some(f))));
            if rng.chance(0.3) {
                s.inv.ignore_ccl = true;
            }
            cell_difference_failure(rng, &mut s.cfg);
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.6, true);
            s
        }
        // A reading freezes; the pack goes on to full.
        "stuck_cell" => {
            let mut s = base(rng, "stuck_cell", (0.75, 0.95), 2400.0);
            let cell = rng.range(0, 15) as usize;
            // Half the runs: the frozen reading is the weak cell's, the one
            // that runs ahead.
            if rng.chance(0.5) {
                s.pack.weak = Some((cell, rng.uniform(0.7, 0.9), rng.uniform(1.0, 2.0), 1.0));
            }
            s.events.push((rng.uniform(30.0, 600.0), Event::Tap(cell, Some(TapFault::Stuck))));
            if rng.chance(0.3) {
                s.events.push((rng.uniform(30.0, 600.0), Event::Tap(rng.range(0, 15) as usize, Some(TapFault::Offset(rng.range(-150, 150) as i32)))));
            }
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.6, true);
            s
        }
        // Heavy noise on every reading, random steps.
        "noisy" => {
            let mut s = base(rng, "noisy", (0.1, 0.95), 1800.0);
            s.afe_noise_mv = rng.uniform(3.0, 20.0);
            s.gauge_noise_a = rng.uniform(0.3, 3.0);
            s.ntc_noise = rng.uniform(4.0, 25.0);
            let a = s.pack.nominal_ah;
            s.profile = Profile::Steps { charge_a: a * rng.uniform(0.2, 0.8), discharge_a: a * rng.uniform(0.2, 0.8), hold_s: rng.uniform(5.0, 120.0) };
            s
        }
        // An NTC opens, shorts or reads off; some reconnect.
        "ntc_fault" => {
            let mut s = base(rng, "ntc_fault", (0.2, 0.9), 1800.0);
            let ch = rng.range(0, 5) as usize;
            let f = match rng.range(0, 3) {
                0 => NtcFault::Open,
                1 => NtcFault::Short,
                _ => NtcFault::Offset(rng.pick(&[-40.0, -25.0, 25.0, 40.0])),
            };
            let t = rng.uniform(60.0, 600.0);
            s.events.push((t, Event::Ntc(ch, Some(f))));
            if rng.chance(0.5) {
                s.events.push((t + rng.uniform(1.0, 600.0), Event::Ntc(ch, None)));
            }
            let a = s.pack.nominal_ah;
            s.profile = Profile::Steps { charge_a: a * 0.5, discharge_a: a * 0.5, hold_s: rng.uniform(20.0, 200.0) };
            s
        }
        // The current reading off: offset, gain, drift.
        "current_offset" => {
            let charging = rng.chance(0.5);
            let soc = if charging { rng.uniform(0.7, 0.95) } else { rng.uniform(0.1, 0.3) };
            let mut s = base(rng, "current_offset", (soc, soc), 3600.0);
            s.gauge_offset_a = Some(rng.uniform(-5.0, 5.0));
            s.gauge_gain = Some(1.0 + rng.uniform(-0.05, 0.05));
            s.events.push((rng.uniform(0.0, 600.0), Event::GaugeDrift(rng.uniform(-10.0, 10.0))));
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.6, charging);
            s
        }
        // The current reads low by more than a small charge current (an
        // offset the zero calibration did not take out), and a charger
        // without a BMS link trickles at its own voltage (3.60-3.65 V a
        // cell) into a full pack.
        "offset_trickle" => {
            let mut s = base(rng, "offset_trickle", (0.93, 0.99), 3600.0);
            let offset = rng.uniform(1.5, 4.0);
            s.gauge_offset_a = Some(-offset);
            s.gauge_gain = Some(1.0);
            s.inv.ignore_ccl = true;
            s.inv.own_cv_v = Some(16.0 * rng.uniform(3.60, 3.65));
            s.inv_max_charge_a = rng.uniform(0.3, offset - 0.6);
            s.profile = Profile::Constant(s.inv_max_charge_a);
            s
        }
        // The AFE stops answering: short bursts, past the 2 s watch, past
        // the AFE failure (~25 s), and a flaky bus.
        "afe_comms" => {
            let mut s = base(rng, "afe_comms", (0.6, 0.97), 1800.0);
            let mut t = rng.uniform(30.0, 120.0);
            while t < 1500.0 {
                let d = rng.pick(&[0.3, 1.5, 2.5, 8.0, 30.0, 60.0]) * rng.uniform(0.8, 1.2);
                s.events.push((t, Event::AfeOut(d)));
                t += d + rng.uniform(30.0, 300.0);
            }
            if rng.chance(0.3) {
                s.events.push((rng.uniform(100.0, 900.0), Event::AfeFlaky(rng.uniform(0.1, 0.6))));
            }
            if rng.chance(0.4) {
                s.inv.ignore_ccl = true;
            }
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.6, true);
            s
        }
        // The inverter charges at its own maximum toward full.
        "inv_ignore_ccl" => {
            let mut s = base_big(rng, "inv_ignore_ccl", (0.85, 0.98), 1500.0);
            s.inv.ignore_ccl = true;
            s.inv.ignore_cvl = rng.chance(0.5);
            s.inv_max_charge_a = charge_beyond(rng, &mut s.cfg);
            s.profile = Profile::Constant(s.inv_max_charge_a);
            s
        }
        // The inverter has no voltage loop (or regulates high).
        "inv_ignore_cvl" => {
            let mut s = base(rng, "inv_ignore_cvl", (0.85, 0.98), 1500.0);
            if rng.chance(0.6) {
                s.inv.ignore_cvl = true;
            } else {
                s.inv.cvl_offset_v = rng.uniform(0.5, 4.0);
            }
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.8, true);
            s
        }
        // The inverter serves its load from the battery whatever DCL says.
        "inv_ignore_dcl" => {
            let mut s = base_big(rng, "inv_ignore_dcl", (0.02, 0.15), 1500.0);
            s.inv.ignore_dcl = true;
            s.inv_max_discharge_a = discharge_beyond(rng, &s.cfg);
            s.profile = Profile::Constant(-s.inv_max_discharge_a);
            s
        }
        // The CAN goes quiet: the inverter keeps the last limits.
        "can_loss" => {
            let charging = rng.chance(0.6);
            let soc = if charging { rng.uniform(0.75, 0.97) } else { rng.uniform(0.05, 0.25) };
            let mut s = base(rng, "can_loss", (soc, soc), 2400.0);
            s.inv.can_lost_at = Some(rng.uniform(30.0, 600.0));
            s.profile = cycle(rng, s.pack.nominal_ah, 0.3, 0.8, charging);
            s
        }
        // Below 0 °C, charging.
        "cold_charge" => {
            let mut s = base(rng, "cold_charge", (0.2, 0.8), 1800.0);
            let t = rng.uniform(-20.0, 3.0);
            s.pack.temp_c = t;
            s.pack.ambient_c = t + rng.uniform(-3.0, 3.0);
            s.inv.ignore_ccl = rng.chance(0.4);
            s.profile = cycle(rng, s.pack.nominal_ah, 0.2, 0.6, true);
            s
        }
        // Hot surroundings and heavy current.
        "heat_soak" => {
            let mut s = base(rng, "heat_soak", (0.2, 0.8), 2400.0);
            s.pack.temp_c = rng.uniform(35.0, 58.0);
            s.pack.ambient_c = rng.uniform(45.0, 80.0);
            s.pack.cooling = rng.uniform(1.0, 20.0);
            if rng.chance(0.3) {
                s.events.push((rng.uniform(60.0, 900.0), Event::Ambient(rng.uniform(70.0, 95.0))));
            }
            s.inv.ignore_ccl = rng.chance(0.3);
            s.inv.ignore_dcl = rng.chance(0.3);
            let a = s.pack.nominal_ah;
            s.profile = Profile::Steps { charge_a: a * 0.8, discharge_a: a * 1.0, hold_s: rng.uniform(30.0, 300.0) };
            s
        }
        // Output shorts, short and long, while charging, discharging or idle.
        "short_circuit" => {
            let mut s = base(rng, "short_circuit", (0.2, 0.9), 1200.0);
            let mut t = rng.uniform(20.0, 120.0);
            while t < 1100.0 {
                let d = rng.pick(&[0.05, 0.5, 5.0, 30.0, 90.0, 200.0, 400.0]);
                s.events.push((t, Event::Short(d)));
                t += d + rng.uniform(5.0, 200.0);
            }
            let a = s.pack.nominal_ah;
            s.profile = Profile::Steps { charge_a: a * 0.5, discharge_a: a * 0.5, hold_s: rng.uniform(10.0, 100.0) };
            s
        }
        // Rapid load and charge steps, up to and past the over-current
        // thresholds.
        "load_steps" => {
            let mut s = base_big(rng, "load_steps", (0.3, 0.8), 1500.0);
            s.inv.ignore_dcl = rng.chance(0.5);
            s.inv.ignore_ccl = rng.chance(0.5);
            s.inv_max_charge_a = charge_beyond(rng, &mut s.cfg);
            s.inv_max_discharge_a = discharge_beyond(rng, &s.cfg);
            s.inv_lag_s = rng.uniform(0.05, 1.0);
            s.profile = Profile::Steps { charge_a: s.inv_max_charge_a, discharge_a: s.inv_max_discharge_a, hold_s: rng.uniform(0.5, 30.0) };
            s
        }
        // Full cycles with an aged pack that keeps ageing.
        "cycles_ageing" => {
            let mut s = base(rng, "cycles_ageing", (0.2, 0.8), 7200.0);
            let ah = 50.0;
            s.cfg = config(rng, ah);
            s.pack = PackSpec::healthy(ah, s.pack.soc);
            s.pack.fade = rng.uniform(0.0, 0.3);
            s.pack.r_growth = rng.uniform(0.0, 1.0);
            s.pack.fade_per_cycle = rng.uniform(0.0, 0.01);
            s.pack.r_growth_per_cycle = rng.uniform(0.0, 0.05);
            s.pack.cap_spread = rng.uniform(0.01, 0.05);
            s.pack.r_spread = rng.uniform(0.05, 0.3);
            let charging = rng.chance(0.5);
            s.profile = cycle(rng, ah, 0.5, 1.0, charging);
            s
        }
        // The MCU restarts in the middle of a protection.
        "restart" => {
            let kind = rng.range(0, 3);
            let mut s = match kind {
                0 => make("inv_ignore_ccl", rng),
                1 => make("inv_ignore_dcl", rng),
                2 => make("heat_soak", rng),
                _ => make("short_circuit", rng),
            };
            s.name = "restart";
            let mut t = rng.uniform(30.0, 300.0);
            while t < s.duration_s - 60.0 {
                s.events.push((t, Event::Restart(rng.pick(&[0.05, 0.2, 1.0, 5.0]))));
                t += rng.uniform(20.0, 400.0);
            }
            s
        }
        // The current-sense chip stops answering.
        "gauge_loss" => {
            let mut s = base(rng, "gauge_loss", (0.2, 0.9), 1500.0);
            let mut t = rng.uniform(30.0, 200.0);
            while t < 1400.0 {
                let d = rng.pick(&[0.3, 0.9, 1.5, 5.0, 60.0]);
                s.events.push((t, Event::GaugeOut(d)));
                t += d + rng.uniform(20.0, 300.0);
            }
            let a = s.pack.nominal_ah;
            s.profile = Profile::Steps { charge_a: a * 0.6, discharge_a: a * 0.6, hold_s: rng.uniform(10.0, 120.0) };
            s
        }
        // The pack over- and under-voltage protections inside the cells'
        // (pack OVP 30-100 mV a cell below the cell OVP, pack UVP 50-200
        // mV a cell above the cell UVP: allowed by `config::write`), an
        // inverter that ignores the limits toward that end: the pack
        // protections act first.
        "pack_thresholds" => {
            let charging = rng.chance(0.5);
            let soc = if charging { rng.uniform(0.9, 0.98) } else { rng.uniform(0.03, 0.1) };
            let mut s = base(rng, "pack_thresholds", (soc, soc), 1500.0);
            let n = { s.cfg.cells_in_series } as u32;
            let c = &mut s.cfg;
            let ov = (n * ({ c.cell_ov_protection_mv } as u32 - rng.range(30, 100) as u32) / 10) as u16;
            c.pack_ov_protection_10mv = ov;
            c.pack_ov_protection_release_10mv = { c.pack_ov_protection_release_10mv }.min(ov - 100);
            c.pack_high_alarm_10mv = { c.pack_high_alarm_10mv }.min(ov);
            c.pack_high_alarm_release_10mv = { c.pack_high_alarm_release_10mv }.min({ c.pack_high_alarm_10mv } - 50);
            let uv = (n * ({ c.cell_uv_protection_mv } as u32 + rng.range(50, 200) as u32) / 10) as u16;
            c.pack_uv_protection_10mv = uv;
            c.pack_uv_protection_release_10mv = { c.pack_uv_protection_release_10mv }.max(uv + 100);
            c.pack_low_alarm_10mv = { c.pack_low_alarm_10mv }.max(uv);
            c.pack_low_alarm_release_10mv = { c.pack_low_alarm_release_10mv }.max({ c.pack_low_alarm_10mv } + 50);
            let a = s.pack.nominal_ah * rng.uniform(0.2, 0.6);
            if charging {
                s.inv.ignore_ccl = true;
                s.inv.ignore_cvl = true;
                s.inv_max_charge_a = a;
                s.profile = Profile::Constant(a);
            } else {
                s.inv.ignore_dcl = true;
                s.inv_max_discharge_a = a;
                s.profile = Profile::Constant(-a);
            }
            s
        }
        _ => panic!("unknown scenario {name}"),
    }
}

/// A healthy channel: the four cell NTCs, ambient, power.
pub fn ntc_name(ch: usize) -> &'static str {
    match ch {
        NTC_AMBIENT => "ambient",
        NTC_POWER => "power",
        0 => "cell NTC 1",
        1 => "cell NTC 2",
        2 => "cell NTC 3",
        _ => "cell NTC 4",
    }
}

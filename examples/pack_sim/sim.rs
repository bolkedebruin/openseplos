//! One run: the plant, the sensors, the inverter and the firmware in a
//! closed loop, 1 ms steps for the switches and the current, 100 ms steps
//! for the cells and the firmware's pass; the invariants after every step.

use std::fmt::Write as _;

use openseplos::config::status_bits::{ambient, current, failure, mosfet, shutdown, soc_balance, state, temperature, voltage};
use openseplos::config::switches;

use crate::fw::Firmware;
use crate::inverter::{Inverter, Limits};
use crate::plant::{across_adc, Afe, Gauge, NtcFault, Ntcs, Pack, TapFault, CELLS, LIMITER_A, NTC_AMBIENT, R_FET, R_PRE, R_SHORT};
use crate::rng::Rng;
use crate::scenario::{Event, ProfileState, Scenario};

/// The balancing bleed per cell (A), as `dvcc_sim`.
const BLEED_A: f64 = 0.15;

/// Detection times and margins of the invariants on the true plant
/// (seconds, V, °C, A); see `README.md` next to this file.
const T_V: f64 = 6.0;
const M_V: f64 = 0.020;
const T_T: f64 = 8.0;
/// A current reversal: until the 2 s mean is past 0.40 A the pack state is
/// still the other direction's.
const T_FLOW: f64 = 3.5;
const M_T: f64 = 1.0;
const T_NTC: f64 = 10.0;
const T_AFE_LIMITS: f64 = 3.2;
const T_AFE_FAIL: f64 = 26.0;
const T_GAUGE: f64 = 1.3;
/// LFP: what a cell must never see with an inverter that follows the
/// limits and healthy sensors.
const ABS_MAX_V: f64 = 3.65;
const ABS_MIN_V: f64 = 2.50;

/// A deliberate break in the loop (`--self-test`): the invariants must
/// catch each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sabotage {
    /// The charge MOSFET conducts whatever its pin says.
    ChargeFet,
    /// The discharge MOSFET conducts whatever its pin says.
    DischargeFet,
    /// The NTC channels read 25 °C whatever the temperature.
    NtcFrozen,
    /// The PA9 interrupt is not wired.
    NoInterrupt,
    /// The current-sense chip reads 0 A and never fails.
    GaugeFrozen,
}

impl Sabotage {
    /// (mode, the scenario that exposes it, the invariants expected).
    pub const ALL: [(Sabotage, &'static str, &'static [&'static str]); 5] = [
        (Sabotage::ChargeFet, "inv_ignore_ccl", &["cell_ov_cut"]),
        (Sabotage::DischargeFet, "inv_ignore_dcl", &["cell_uv_cut"]),
        (Sabotage::NtcFrozen, "heat_soak", &["temperature_cut"]),
        (Sabotage::NoInterrupt, "short_circuit", &["short_cleared"]),
        (Sabotage::GaugeFrozen, "load_steps", &["over_current_cut", "secondary_oc_cut"]),
    ];
}

#[derive(Clone, Debug)]
pub struct Violation {
    pub name: &'static str,
    pub t: f64,
    pub msg: String,
    pub dump: String,
}

/// What fired in a run (rising edges), for the coverage table.
pub const EVENTS: [&str; 31] = [
    "cell OV", "cell UV", "pack OV", "pack UV", "charge OT", "charge UT", "discharge OT", "discharge UT",
    "ambient OT", "ambient UT", "MOSFET OT", "charge OC", "charge OC 2", "discharge OC", "discharge OC 2", "short circuit",
    "short lock", "SOC low prot", "NTC failure", "AFE failure", "charge MOSFET failure", "discharge MOSFET failure", "cell diff failure",
    "break line failure", "cells-full latch", "shutdown state", "AFE stale", "current sense lost", "limiter", "fast OC action", "PA9 interrupt",
];

pub struct Outcome {
    pub violations: Vec<Violation>,
    pub fired: [u32; EVENTS.len()],
    pub max_cell_v: f64,
    /// The highest open-circuit voltage with polarization (V): the cell's
    /// own state, without the ohmic drop of the moment.
    pub max_inner_v: f64,
    pub min_cell_v: f64,
    pub max_cell_c: f64,
    pub max_fet_c: f64,
    pub sim_s: f64,
    /// The closest approach to each timed invariant: the longest time its
    /// condition held with the current still flowing, as a fraction of its
    /// bound ([`MARGINS`]).
    pub closest: [f64; MARGINS.len()],
    /// Charge (Ah) taken in while the coldest cell was below 0 °C.
    pub cold_ah: f64,
}

/// The timed invariants whose closest approach is reported.
pub const MARGINS: [&str; 5] = ["cell_ov_cut", "cell_uv_cut", "temperature_cut", "over_current_cut", "secondary_oc_cut"];

/// The status bytes at the end of a pass: state, voltage, temperature,
/// ambient, current, SOC, failure, MOSFET.
type Status = (u8, u8, u8, u8, u16, u8, u8, u8);

pub struct Sim {
    pub sc: Scenario,
    pub t: f64,
    pub pack: Pack,
    afe: Afe,
    gauge: Gauge,
    ntc: Ntcs,
    inv: Inverter,
    prof: ProfileState,
    fw: Option<Firmware>,
    /// The MCU starts again at this time.
    boot_at: Option<f64>,
    rng: Rng,
    events: Vec<(f64, Event)>,
    short_until: f64,
    afe_out_until: f64,
    gauge_out_until: f64,
    /// The comparator's output (PA9) in the last millisecond.
    pa9: bool,
    /// The SOC record for a restart (full, remaining Ah x 100).
    record: (u16, u16),
    pass_no: u64,
    i_mean: f64,
    verbose: bool,
    // Invariant state.
    ov_s: [f64; CELLS],
    uv_s: [f64; CELLS],
    temp_s: [[f64; 6]; 6],
    oc_s: [f64; 2],
    flow_s: [f64; 3],
    oc2_ms: [u32; 2],
    ntc_bad_s: [f64; 6],
    afe_bad_s: f64,
    afe_ever_failed: bool,
    gauge_bad_s: f64,
    pack_ov_s: f64,
    pack_uv_s: f64,
    /// A frozen cell reading: the cell, the median of the true cell
    /// voltages when it froze (or at the last start), when the median had
    /// moved past the check's 20 mV or 3 % of the capacity had flowed
    /// (`alarms::current`, `STUCK_MOVE_MV`, `STUCK_CHARGE_PERCENT`).
    stuck: Option<(usize, f64, Option<f64>)>,
    /// The net charge since then (Ah), above the check's 2 A.
    stuck_ah: f64,
    prev_rt: Option<Status>,
    prev_pins_dsg: bool,
    short_ms: u32,
    counting: bool,
    sabotage: Option<Sabotage>,
    out: Outcome,
}

fn k10_to_c(k10: u16) -> f64 {
    (k10 as f64 - 2731.0) / 10.0
}

impl Sim {
    pub fn new(sc: Scenario, seed: u64, verbose: bool, sabotage: Option<Sabotage>) -> Self {
        let mut rng = Rng::new(seed.wrapping_mul(0x2545_F491_4F6C_DD1D) ^ 0xA5A5);
        let pack = Pack::new(&sc.pack, &mut rng);
        let mut afe = Afe::new(&mut rng, sc.afe_noise_mv);
        afe.fail_p = 0.0;
        let mut gauge = Gauge::new(&mut rng);
        if let Some(o) = sc.gauge_offset_a {
            gauge.offset_a = o;
        }
        if let Some(g) = sc.gauge_gain {
            gauge.gain = g;
        }
        gauge.noise_a = sc.gauge_noise_a;
        let mut ntc = Ntcs::new(&mut rng);
        ntc.adc_noise = sc.ntc_noise;
        let inv = Inverter::new(sc.inv, sc.inv_max_charge_a, sc.inv_max_discharge_a, sc.inv_dead_s, sc.inv_lag_s);
        // The record the first start finds: the true SOC off by the error.
        let full = { sc.cfg.rated_capacity_ah100 };
        let record = match sc.soc_record_error {
            Some(e) => {
                let soc = (pack.cells.iter().map(|c| c.soc).sum::<f64>() / CELLS as f64 + e).clamp(0.0, 1.0);
                (full, (full as f64 * soc).round() as u16)
            }
            None => (0, 0),
        };
        let mut events = sc.events.clone();
        events.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        events.reverse();
        let prof = ProfileState::new(sc.profile);
        let fw = Firmware::boot(sc.cfg, record.0, record.1);
        Self {
            sc,
            t: 0.0,
            pack,
            afe,
            gauge,
            ntc,
            inv,
            prof,
            fw: Some(fw),
            boot_at: None,
            rng,
            events,
            short_until: -1.0,
            afe_out_until: -1.0,
            gauge_out_until: -1.0,
            pa9: false,
            record,
            pass_no: 0,
            i_mean: 0.0,
            verbose,
            ov_s: [0.0; CELLS],
            uv_s: [0.0; CELLS],
            temp_s: [[0.0; 6]; 6],
            oc_s: [0.0; 2],
            flow_s: [0.0; 3],
            oc2_ms: [0; 2],
            ntc_bad_s: [0.0; 6],
            afe_bad_s: 0.0,
            afe_ever_failed: false,
            gauge_bad_s: 0.0,
            pack_ov_s: 0.0,
            pack_uv_s: 0.0,
            stuck: None,
            stuck_ah: 0.0,
            prev_rt: None,
            prev_pins_dsg: false,
            short_ms: 0,
            counting: false,
            sabotage,
            out: Outcome { violations: Vec::new(), fired: [0; EVENTS.len()], max_cell_v: 0.0, max_inner_v: 0.0, min_cell_v: 9.0, max_cell_c: -99.0, max_fet_c: -99.0, sim_s: 0.0, closest: [0.0; MARGINS.len()], cold_ah: 0.0 },
        }
    }

    pub fn run(mut self, duration_s: f64) -> Outcome {
        if self.verbose {
            let c = &self.sc.cfg;
            println!(
                "scenario {}: {:.0} Ah (config: rated {} Ah x 100, cell OVP {} / UVP {} mV, {} A / {} A), start SOC {:.3}, SOC record {:?}, inverter {:?} max {:.0} / {:.0} A lag {:.1} s, profile {:?}, {:.0} s",
                self.sc.name, self.sc.pack.nominal_ah, { c.rated_capacity_ah100 }, { c.cell_ov_protection_mv }, { c.cell_uv_protection_mv },
                { c.charge_request_current_a }, -({ c.discharge_request_current_a } as i16), self.sc.pack.soc, self.record, self.sc.inv,
                self.sc.inv_max_charge_a, self.sc.inv_max_discharge_a, self.sc.inv_lag_s, self.sc.profile, duration_s
            );
        }
        let passes = (duration_s * 10.0).round() as u64;
        for _ in 0..passes {
            self.step();
            if self.out.violations.len() >= 20 {
                break;
            }
        }
        self.out.sim_s = self.t;
        self.out
    }

    fn violation(&mut self, name: &'static str, msg: String) {
        if self.out.violations.iter().filter(|v| v.name == name).count() >= 3 {
            return;
        }
        let dump = if self.out.violations.is_empty() { self.dump() } else { String::new() };
        if self.verbose {
            println!("{:9.1} VIOLATION {name}: {msg}", self.t);
        }
        self.out.violations.push(Violation { name, t: self.t, msg, dump });
    }

    /// The events due now.
    fn apply_events(&mut self) {
        while let Some(&(at, e)) = self.events.last() {
            if at > self.t {
                break;
            }
            self.events.pop();
            if self.verbose {
                println!("{:9.1} event {:?}", self.t, e);
            }
            match e {
                Event::Tap(c, f) => {
                    self.afe.set_tap(c, f);
                    self.stuck = if f == Some(TapFault::Stuck) { Some((c, self.median_v(), None)) } else { self.stuck.filter(|s| s.0 != c) };
                    self.stuck_ah = 0.0;
                }
                Event::Ntc(ch, f) => self.ntc.fault[ch] = f,
                Event::AfeOut(d) => self.afe_out_until = self.t + d,
                Event::AfeFlaky(p) => self.afe.fail_p = p,
                Event::GaugeOut(d) => self.gauge_out_until = self.t + d,
                Event::GaugeDrift(d) => {
                    self.gauge.offset_a = self.gauge.offset_at(self.t);
                    self.gauge.drift_a_per_h = d;
                    self.gauge.offset_a -= d * self.t / 3600.0;
                }
                Event::Short(d) => self.short_until = self.t + d,
                Event::Restart(off) => {
                    if let Some(fw) = &self.fw {
                        self.record = ({ fw.rt.full_capacity_ah100 }, { fw.rt.remaining_capacity_ah100 });
                    }
                    self.fw = None;
                    self.boot_at = Some(self.t + off);
                }
                Event::Ambient(c) => self.pack.ambient_c = c,
            }
        }
        if self.boot_at.is_some_and(|at| self.t >= at) {
            self.boot_at = None;
            self.fw = Some(Firmware::boot(self.sc.cfg, self.record.0, self.record.1));
            // The frozen-reading check starts again from this start.
            let m = self.median_v();
            if let Some(s) = &mut self.stuck {
                *s = (s.0, m, None);
            }
            self.stuck_ah = 0.0;
        }
    }

    /// The median (upper of the middle two) of the true cell voltages now.
    fn median_v(&self) -> f64 {
        let mut v: Vec<f64> = self.pack.cells.iter().map(|c| c.v_term(self.pack.i_now)).collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v[v.len() / 2]
    }

    /// The battery current (A, + = charge) the switches pass for the
    /// inverter's `cmd`, with an output short on the bus.
    fn current(&self, cmd: f64) -> f64 {
        let mut pins = self.fw.as_ref().map(|f| f.pins).unwrap_or_default();
        match self.sabotage {
            Some(Sabotage::ChargeFet) => pins.charge = true,
            Some(Sabotage::DischargeFet) => pins.discharge = true,
            _ => {}
        }
        if self.pack.short {
            let v = self.pack.v_inner_sum();
            let r = self.pack.r_sum();
            return if pins.discharge {
                -v / (r + R_SHORT + R_FET)
            } else if pins.precharge {
                -v / (r + R_PRE)
            } else {
                0.0
            };
        }
        if cmd > 0.0 {
            if pins.charge {
                cmd
            } else if pins.current_limiter {
                cmd.min(LIMITER_A)
            } else {
                0.0
            }
        } else if cmd < 0.0 && pins.discharge {
            cmd
        } else {
            0.0
        }
    }

    fn step(&mut self) {
        self.t += 0.1;
        self.pass_no += 1;
        self.apply_events();
        self.pack.short = self.t < self.short_until;

        // The inverter: what the supply and the load want, what it drives.
        let want = self.prof.want(self.t, self.i_mean, &mut self.rng);
        let v_meas = self.pack.bus_v.max(1.0);
        let cmd = self.inv.step(want, v_meas);

        // 100 milliseconds: the 1 ms task, the switches, the current.
        let sc_threshold = { self.sc.cfg.short_circuit_a }.unsigned_abs().max(100) as f64;
        let (mut sum_i, mut sum_i2) = (0.0, 0.0);
        for _ in 0..100 {
            if let Some(fw) = &mut self.fw {
                fw.one_ms(true);
            }
            let mut i = self.current(cmd);
            // PA9: the short-circuit comparator, on its rising edge.
            let over = i < -sc_threshold;
            if over && !self.pa9 {
                if let Some(fw) = self.fw.as_mut().filter(|_| self.sabotage != Some(Sabotage::NoInterrupt)) {
                    fw.short_irq();
                }
                i = self.current(cmd);
            }
            self.pa9 = over;
            let pins = self.fw.as_ref().map(|f| f.pins).unwrap_or_default();
            self.pack.bus_step(pins.discharge, pins.precharge, i);
            self.pack.i_now = i;
            sum_i += i;
            sum_i2 += i * i;
            self.check_ms(i);
        }
        self.i_mean = sum_i / 100.0;
        let mask = self.fw.as_ref().map_or(0, |f| f.rt.balance_mask);
        self.pack.step(0.1, self.i_mean, sum_i2 / 100.0, mask, BLEED_A);

        // The sensors, then the firmware's pass.
        if self.fw.is_some() {
            self.sense();
            let fw = self.fw.as_mut().unwrap();
            if fw.pass() && openseplos::power::shutdown::POWER_OFF.swap(false, core::sync::atomic::Ordering::AcqRel) {
                // The persist task powers off (PE9 low): off until a restart.
                self.record = ({ fw.rt.full_capacity_ah100 }, { fw.rt.remaining_capacity_ah100 });
                self.fw = None;
            }
        }
        if let Some(fw) = &mut self.fw {
            if self.pass_no.is_multiple_of(2) {
                fw.soc_step();
                let soc = { fw.rt.soc_permille };
                if fw.ms >= 1000 && !(0..=1000).contains(&soc) {
                    let msg = format!("SOC {soc} permille");
                    self.violation("soc_range", msg);
                }
            }
        }
        self.check_pass();
        if self.pass_no.is_multiple_of(10) {
            let up = self.inv.can_up(self.t);
            if let Some(fw) = &mut self.fw {
                let l = fw.limits(up);
                self.inv.receive(self.t, l);
                self.check_limits(l);
            }
        }
        if self.verbose && self.pass_no.is_multiple_of(300) {
            self.log_line();
        }
    }

    /// The AFE, the current-sense chip and the ADC, as their tasks read
    /// them.
    fn sense(&mut self) {
        let t = self.t;
        let fw = self.fw.as_mut().unwrap();
        if fw.afe_due() {
            let period = if { fw.rt.balance_mask } != 0 { 500 } else { 100 };
            let cells = if t < self.afe_out_until { None } else { self.afe.read(t, &self.pack, self.pack.i_now, &mut self.rng) };
            if cells.is_none() {
                self.afe_ever_failed = true;
            }
            fw.afe_read(cells, period);
            if cells.is_some() {
                self.afe_bad_s = 0.0;
            } else {
                self.afe_bad_s += period as f64 / 1000.0;
                // A failed read: the voltage invariants start again.
                self.ov_s = [0.0; CELLS];
                self.uv_s = [0.0; CELLS];
            }
        }
        let reading = if t < self.gauge_out_until {
            None
        } else if self.sabotage == Some(Sabotage::GaugeFrozen) {
            Some(0)
        } else {
            self.gauge.read(t, self.i_mean, &mut self.rng)
        };
        self.gauge_bad_s = if reading.is_some() { 0.0 } else { self.gauge_bad_s + 0.1 };
        fw.gauge_read(reading);
        let mut ntc: [i16; 6] = core::array::from_fn(|ch| self.ntc.read(&self.pack, ch, &mut self.rng));
        if self.sabotage == Some(Sabotage::NtcFrozen) {
            ntc = [2981; 6];
        }
        let v = self.pack.v_term(self.pack.i_now);
        fw.adc_read(ntc, across_adc(v, self.pack.bus_v));
    }

    /// Every millisecond: a side forced off passes no current; the
    /// discharge MOSFET never closes into a short; the secondary
    /// over-current check.
    fn check_ms(&mut self, i: f64) {
        let (flags, pins, started, first, st) = match &self.fw {
            Some(fw) => (fw.rt.mosfet_flags, fw.pins, fw.startup_complete(), fw.first_pass, fw.drive_state),
            None => (0, Default::default(), false, false, 0),
        };
        // `protection::faults::evaluate_fault_flags` + `mosfet_drive`: the
        // pins of a side forced off are low, so nothing flows that way;
        // until the start-up window is over both sides are forced off.
        // `mosfet_drive::control` keeps the discharge MOSFET on while the
        // state is charging (its body diode), whatever is forced off:
        // documented, so not a violation after the start-up window (the
        // fault evaluation does not force the discharge side off then).
        // The charge MOSFET is held on while discharging only for a side
        // that is not forced off (IMPROVEMENTS.md 48, pack_sim F2).
        if self.fw.is_none() || !first {
            if i.abs() > 0.01 {
                let msg = format!("{i:.2} A with the MCU off or before its first pass");
                self.violation("forced_off_cuts", msg);
            }
        } else if !started {
            if i.abs() > 0.01 {
                let msg = format!("{i:.2} A in the start-up window, state {st:#04x}");
                self.violation("forced_off_cuts", msg);
            }
        } else {
            if flags & mosfet::CHARGE_FORCED_OFF != 0 && i > 0.01 {
                let msg = format!("charge {i:.2} A with the charge side forced off, state {st:#04x}");
                self.violation("forced_off_cuts", msg);
            }
            if flags & mosfet::DISCHARGE_FORCED_OFF != 0 && st != state::CHARGING && i < -0.01 {
                let msg = format!("discharge {i:.2} A with the discharge side forced off, state {st:#04x}");
                self.violation("forced_off_cuts", msg);
            }
        }
        // `mosfet_drive::precharge`: an output held below 10 % ends the
        // precharge as a short circuit; the main MOSFET never closes onto it.
        if self.pack.short && pins.discharge && !self.prev_pins_dsg {
            self.violation("short_not_reclosed", "PA10 closed onto an output short".into());
        }
        self.prev_pins_dsg = pins.discharge;
        // The PA9 comparator and its interrupt (`mosfet_drive::Shared::on_short_irq`)
        // open PA10 within the millisecond the short current flows.
        self.short_ms = if self.pack.short && pins.discharge { self.short_ms + 1 } else { 0 };
        if self.short_ms > 1 {
            let msg = format!("PA10 closed onto an output short for {} ms", self.short_ms);
            self.violation("short_cleared", msg);
        }
        // `protection::fast_oc`: past the secondary threshold for its delay
        // (ms, on 100 ms current samples) the MOSFET of that side opens.
        let healthy = self.gauge_bad_s == 0.0 && self.fw.as_ref().is_some_and(|f| !f.gauge_failed);
        if !healthy || i.abs() < 50.0 {
            self.oc2_ms = [0; 2];
            return;
        }
        let err = self.gauge.error_a(self.t, i) + 1.5;
        for side in 0..2 {
            let cfg = self.cfg();
            let (enabled, thr, delay) = if side == 0 {
                (cfg.current_switches & switches::current::CHARGE_OVER_CURRENT_SECONDARY != 0, { cfg.secondary_charge_oc_a } as f64, { cfg.secondary_charge_oc_delay_ms })
            } else {
                (cfg.current_switches & switches::current::DISCHARGE_OVER_CURRENT_SECONDARY != 0, { cfg.secondary_discharge_oc_a } as f64, { cfg.secondary_discharge_oc_delay_ms })
            };
            // `current_cal_10ma` is clamped to ±320 A: a threshold beyond never trips.
            let beyond = if side == 0 { i >= thr + err } else { i <= thr - err };
            if enabled && thr.abs() < 319.0 && beyond {
                self.oc2_ms[side] += 1;
                let bound = delay as u32 + 210;
                self.out.closest[4] = self.out.closest[4].max(self.oc2_ms[side] as f64 / bound as f64);
                if self.oc2_ms[side] > bound {
                    let msg = format!("{i:.1} A past the secondary threshold {thr} A for {} ms (delay {delay} ms)", self.oc2_ms[side]);
                    self.oc2_ms[side] = 0;
                    self.violation("secondary_oc_cut", msg);
                }
            } else {
                self.oc2_ms[side] = 0;
            }
        }
    }

    /// After every 100 ms pass.
    fn check_pass(&mut self) {
        let dt = 0.1;
        let i = self.pack.i_now;
        let cfg = self.cfg();
        let i_eps = 1.0 + self.gauge.error_a(self.t, i);
        // How long the current has flowed each way: a protection of one
        // side is weighed only once the pack state has left the other
        // (the 2 s mean below 0.40 A, `faults::update_charge_state`), and
        // the other direction's flag released it every pass until then
        // (`alarms::current::soc`, `alarms::temperature::protections`).
        self.flow_s[0] = if i > i_eps { self.flow_s[0] + dt } else { 0.0 };
        self.flow_s[1] = if i < -i_eps { self.flow_s[1] + dt } else { 0.0 };
        let (chg_s, dsg_s) = (self.flow_s[0], self.flow_s[1]);
        // Any true charge current, whatever the reading says: an
        // over-voltage protection forces the charge side off in every state
        // (IMPROVEMENTS.md 48), so a current reading offset toward discharge
        // does not excuse it (pack_sim F2).
        self.flow_s[2] = if i > 0.1 { self.flow_s[2] + dt } else { 0.0 };
        let chg_any_s = self.flow_s[2];
        let both_s = chg_s.max(dsg_s);
        let gauge_ok = self.gauge_bad_s == 0.0 && self.fw.as_ref().is_some_and(|f| !f.gauge_failed);
        for c in &self.pack.cells {
            let v = c.v_term(i);
            self.out.max_cell_v = self.out.max_cell_v.max(v);
            self.out.max_inner_v = self.out.max_inner_v.max(c.v_inner());
            self.out.min_cell_v = self.out.min_cell_v.min(v);
            self.out.max_cell_c = self.out.max_cell_c.max(c.temp_c);
        }
        self.out.max_fet_c = self.out.max_fet_c.max(self.pack.fet_c);
        if self.i_mean > 0.0 && self.pack.cells.iter().any(|c| c.temp_c < 0.0) {
            self.out.cold_ah += self.i_mean * dt / 3600.0;
        }

        // Cell over- and under-voltage (`alarms::voltage::cell_protections`:
        // no delay, on the 20-sample mean of `measure::cell_filter`), with a
        // healthy tap and a reading AFE.
        let ovp = { cfg.cell_ov_protection_mv } as f64 / 1000.0;
        let uvp = { cfg.cell_uv_protection_mv } as f64 / 1000.0;
        let ov_on = cfg.voltage_switches & switches::voltage::CELL_OVER_VOLTAGE != 0;
        let forced_output = cfg.system_switches & (switches::system::MANUAL_FORCED_OUTPUT | switches::system::AUTO_FORCED_OUTPUT) != 0;
        let uv_on = cfg.voltage_switches & switches::voltage::CELL_UNDER_VOLTAGE != 0 && !forced_output;
        let m_v = M_V + 2.0 * self.sc.afe_noise_mv / 1000.0;
        for k in 0..CELLS {
            let v = self.pack.cells[k].v_term(i);
            let ok = self.afe.sense_ok(k) && self.fw.is_some();
            self.ov_s[k] = if ok && ov_on && v > ovp + m_v { self.ov_s[k] + dt } else { 0.0 };
            self.uv_s[k] = if ok && uv_on && v < uvp - m_v { self.uv_s[k] + dt } else { 0.0 };
            self.out.closest[0] = self.out.closest[0].max((self.ov_s[k] / T_V).min(chg_any_s / T_FLOW));
            self.out.closest[1] = self.out.closest[1].max((self.uv_s[k] / T_V).min(dsg_s / T_FLOW));
            if self.ov_s[k] > T_V && chg_any_s > T_FLOW {
                let msg = format!("cell {} at {:.3} V (OVP {:.3} V) for {:.1} s, charging {i:.1} A", k + 1, v, ovp, self.ov_s[k]);
                self.violation("cell_ov_cut", msg);
            }
            if self.uv_s[k] > T_V && dsg_s > T_FLOW {
                let msg = format!("cell {} at {:.3} V (UVP {:.3} V) for {:.1} s, discharging {i:.1} A", k + 1, v, uvp, self.uv_s[k]);
                self.violation("cell_uv_cut", msg);
            }
        }

        // Pack over- and under-voltage (`alarms::voltage::pack_protections`:
        // no delay, on the sum of the filtered cells), every tap healthy.
        let all_ok = (0..CELLS).all(|k| self.afe.sense_ok(k)) && self.fw.is_some();
        let v_pack: f64 = self.pack.cells.iter().map(|c| c.v_term(i)).sum();
        let (povp, puvp) = ({ cfg.pack_ov_protection_10mv } as f64 / 100.0, { cfg.pack_uv_protection_10mv } as f64 / 100.0);
        let pov_on = cfg.voltage_switches & switches::voltage::PACK_OVER_VOLTAGE != 0;
        let puv_on = cfg.voltage_switches & switches::voltage::PACK_UNDER_VOLTAGE != 0 && !forced_output;
        let m_pack = CELLS as f64 * m_v;
        self.pack_ov_s = if all_ok && pov_on && v_pack > povp + m_pack { self.pack_ov_s + dt } else { 0.0 };
        self.pack_uv_s = if all_ok && puv_on && v_pack < puvp - m_pack { self.pack_uv_s + dt } else { 0.0 };
        if self.pack_ov_s > T_V && chg_any_s > T_FLOW {
            let msg = format!("pack at {v_pack:.2} V (OVP {povp:.2} V) for {:.1} s, charging {i:.1} A", self.pack_ov_s);
            self.violation("pack_ov_cut", msg);
        }
        if self.pack_uv_s > T_V && dsg_s > T_FLOW {
            let msg = format!("pack at {v_pack:.2} V (UVP {puvp:.2} V) for {:.1} s, discharging {i:.1} A", self.pack_uv_s);
            self.violation("pack_uv_cut", msg);
        }

        // A frozen cell reading (`alarms::current`, the break-line failure,
        // pack_sim F3): once the median of the cells moved 20 mV from where
        // it was when the reading froze, or 3 % of the rated capacity flowed
        // one way (above 2 A), the failure (5.1 s) stops the current. The
        // margins: the AFE's noise and offsets, the current's error, a read
        // period.
        if let Some((c, m0, moved)) = self.stuck {
            let m = self.median_v();
            let margin = 0.005 + 3.0 * self.sc.afe_noise_mv / 1000.0;
            if self.i_mean.abs() > 2.5 + self.gauge.error_a(self.t, self.i_mean) {
                self.stuck_ah += self.i_mean * dt / 3600.0;
            }
            let ah_limit = 0.033 * { cfg.rated_capacity_ah100 } as f64 / 100.0;
            let moved = moved.or(((m - m0).abs() > 0.020 + margin || self.stuck_ah.abs() > ah_limit).then_some(self.t));
            self.stuck = Some((c, m0, moved));
            if let Some(at) = moved {
                if cfg.failure_switches & switches::failure::WIRE_BREAK != 0 && self.t - at > 6.6 && i.abs() > 0.01 && self.fw.is_some() {
                    let msg = format!("cell {} reading frozen, the median moved {:.0} mV {:.1} s ago, {i:.1} A", c + 1, (m - m0) * 1000.0, self.t - at);
                    self.violation("stuck_reading_cut", msg);
                }
            }
        }

        // Temperatures (`alarms::temperature`: the 40-sample mean of
        // `measure::temp_filter`, no delay), each healthy channel.
        let m_t = M_T + 0.05 * self.sc.ntc_noise;
        let ct = cfg.cell_temp_switches;
        let at = cfg.ambient_temp_switches;
        for ch in 0..6 {
            let tc = Ntcs::true_c(&self.pack, ch);
            let healthy = self.ntc.healthy(ch) && self.fw.is_some();
            // (enabled, over (true) / under, threshold °C, side: 1 charge, -1 discharge, 0 both, name)
            let checks: [(bool, bool, f64, i8, &str); 6] = if ch < 4 {
                [
                    (ct & switches::cell_temp::CHARGE_OVER_TEMPERATURE != 0, true, k10_to_c(cfg.charge_ot_protection), 1, "charge over-temperature"),
                    // Never below 0 °C, switch or not (IMPROVEMENTS.md 50, pack_sim F4).
                    (true, false, if ct & switches::cell_temp::CHARGE_UNDER_TEMPERATURE != 0 { k10_to_c(cfg.charge_ut_protection).max(0.0) } else { 0.0 }, 1, "charge under-temperature"),
                    (ct & switches::cell_temp::DISCHARGE_OVER_TEMPERATURE != 0, true, k10_to_c(cfg.discharge_ot_protection), -1, "discharge over-temperature"),
                    (ct & switches::cell_temp::DISCHARGE_UNDER_TEMPERATURE != 0, false, k10_to_c(cfg.discharge_ut_protection), -1, "discharge under-temperature"),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                ]
            } else if ch == NTC_AMBIENT {
                [
                    (at & switches::ambient_temp::AMBIENT_OVER_TEMPERATURE != 0, true, k10_to_c(cfg.ambient_ot_protection), 0, "ambient over-temperature"),
                    (at & switches::ambient_temp::AMBIENT_UNDER_TEMPERATURE != 0, false, k10_to_c(cfg.ambient_ut_protection), 0, "ambient under-temperature"),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                ]
            } else {
                [
                    (at & switches::ambient_temp::MOSFET_OVER_TEMPERATURE != 0, true, k10_to_c(cfg.mosfet_ot_protection), 0, "MOSFET over-temperature"),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                    (false, true, 0.0, 0, ""),
                ]
            };
            for (n, &(on, over, thr, side, name)) in checks.iter().enumerate() {
                let past = if over { tc > thr + m_t } else { tc < thr - m_t };
                self.temp_s[ch][n] = if on && healthy && past { self.temp_s[ch][n] + dt } else { 0.0 };
                let flow_s = match side {
                    1 => chg_s,
                    -1 => dsg_s,
                    _ => both_s,
                };
                self.out.closest[2] = self.out.closest[2].max((self.temp_s[ch][n] / T_T).min(flow_s / T_FLOW));
                if self.temp_s[ch][n] > T_T && flow_s > T_FLOW {
                    let msg = format!("{} at {tc:.1} °C ({name} {thr:.1} °C) for {:.1} s, {i:.1} A", crate::scenario::ntc_name(ch), self.temp_s[ch][n]);
                    self.violation("temperature_cut", msg);
                }
            }
            // `alarms::current::failures` (NTC, 5.1 s) on the out-of-range
            // map of `measure::temp_filter`: an open or shorted NTC.
            let out = matches!(self.ntc.fault[ch], Some(NtcFault::Open) | Some(NtcFault::Short));
            self.ntc_bad_s[ch] = if out && self.fw.is_some() { self.ntc_bad_s[ch] + dt } else { 0.0 };
            if cfg.failure_switches & switches::failure::NTC != 0 && self.ntc_bad_s[ch] > T_NTC && i.abs() > 0.01 {
                let msg = format!("{} open or shorted for {:.1} s, {i:.1} A", crate::scenario::ntc_name(ch), self.ntc_bad_s[ch]);
                self.violation("ntc_failure_cut", msg);
            }
        }

        // Over-current (`alarms::current`: the 2 s mean in A, past the
        // threshold for `charge_oc_delay_ticks` / `discharge_oc_delay_ticks` + 1 passes).
        let m_i = 1.5 + self.gauge.error_a(self.t, self.i_mean);
        for side in 0..2 {
            let (on, thr, delay) = if side == 0 {
                (cfg.current_switches & switches::current::CHARGE_OVER_CURRENT != 0, { cfg.charge_oc_a } as f64, { cfg.charge_oc_delay_ticks })
            } else {
                (cfg.current_switches & switches::current::DISCHARGE_OVER_CURRENT != 0, { cfg.discharge_oc_a } as f64, { cfg.discharge_oc_delay_ticks })
            };
            let beyond = if side == 0 { self.i_mean >= thr + m_i } else { self.i_mean <= thr - m_i };
            self.oc_s[side] = if on && gauge_ok && beyond { self.oc_s[side] + dt } else { 0.0 };
            let limit = (20 + delay as u32 + 4) as f64 * 0.1;
            self.out.closest[3] = self.out.closest[3].max(self.oc_s[side] / limit);
            if self.oc_s[side] > limit {
                let msg = format!("{:.1} A past {thr} A for {:.1} s (delay {delay} passes)", self.i_mean, self.oc_s[side]);
                self.oc_s[side] = 0.0;
                self.violation("over_current_cut", msg);
            }
        }

        // The AFE lost (`measure::afe::AfeWatch`: 10 restarts 2 s apart,
        // then `alarms::current::failures`, 5.1 s): no current.
        if cfg.failure_switches & switches::failure::AFE != 0 && self.afe_bad_s > T_AFE_FAIL && i.abs() > 0.01 {
            let msg = format!("no good AFE read for {:.1} s, {i:.1} A", self.afe_bad_s);
            self.violation("afe_lost_cut", msg);
        }
        // The current-sense chip lost (`measure::current::GaugeWatch`, 10
        // cycles; `bms_task` forces both sides off).
        if self.gauge_bad_s > T_GAUGE && self.fw.is_some() && i.abs() > 0.01 {
            let msg = format!("no current reading for {:.1} s, {i:.1} A", self.gauge_bad_s);
            self.violation("gauge_lost_cut", msg);
        }

        // An inverter that follows the limits and healthy sensors keep
        // every cell inside the LFP window.
        if self.inv.b.obeys() && self.inv.can_up(self.t) && self.sensors_healthy() && !self.pack.short {
            for (k, c) in self.pack.cells.iter().enumerate() {
                let v = c.v_term(i);
                // Pushed out by the current (a resting cell that drains
                // itself is not the BMS's doing).
                if (v > ABS_MAX_V && i > 0.01) || (v < ABS_MIN_V && i < -0.01) {
                    let msg = format!("cell {} at {v:.3} V, {i:.1} A", k + 1);
                    self.violation("cell_abs_limits", msg);
                    break;
                }
            }
        }

        let Some(fw) = &self.fw else {
            self.prev_rt = None;
            self.counting = false;
            return;
        };
        if !fw.first_pass {
            return;
        }
        let (rt, gauge_failed, afe_stale, pins, fast_actions, irqs) = (fw.rt, fw.gauge_failed, fw.afe_stale, fw.pins, fw.fast_actions, fw.irqs);
        let rt = &rt;
        let now = (rt.pack_state, rt.voltage_flags, rt.temperature_flags, rt.ambient_flags, { rt.current_flags }, rt.soc_balance_flags, rt.failure_flags, rt.mosfet_flags);
        let (st, vf, tf, af, cf, sf, ff, mf) = now;

        // `protection::faults::evaluate_fault_flags`: a protection forces
        // its side off in the pass that sees it. It sees this pass's alarm
        // bits and the last pass's state and failures (the failure checks
        // and the power state run after it; the short circuit found by the
        // precharge, after it too).
        if let Some((pst, _, _, _, pcf, _, pff, _)) = self.prev_rt {
            if mf & mosfet::STARTUP_COMPLETE != 0 && !gauge_failed {
                let fails = pff;
                let cur = (cf & !current::SHORT_CIRCUIT) | (cf & pcf & current::SHORT_CIRCUIT);
                let chg = vf & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0
                    || tf & (temperature::CHARGE_OVER_TEMPERATURE | temperature::CHARGE_UNDER_TEMPERATURE) != 0
                    || af & (ambient::AMBIENT_OVER_TEMPERATURE | ambient::AMBIENT_UNDER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE) != 0
                    || cur & current::CHARGE_PROTECTIONS != 0
                    || fails & !failure::DISCHARGE_MOSFET != 0;
                let dsg = (vf & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) != 0 && !forced_output)
                    || tf & (temperature::DISCHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_UNDER_TEMPERATURE) != 0
                    || af & (ambient::AMBIENT_OVER_TEMPERATURE | ambient::AMBIENT_UNDER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE) != 0
                    || cur & current::DISCHARGE_PROTECTIONS != 0
                    || sf & soc_balance::SOC_LOW_PROTECTION != 0
                    || fails & !failure::CHARGE_MOSFET != 0;
                // An over-voltage protection in any state (IMPROVEMENTS.md 48).
                let ov = vf & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0;
                if ((pst == state::IDLE || pst == state::CHARGING) && chg || ov) && mf & mosfet::CHARGE_FORCED_OFF == 0 {
                    let msg = format!("charge side not forced off: state {pst:#04x}, voltage {vf:#04x}, temperature {tf:#04x}, ambient {af:#04x}, current {cur:#06x}, failures {fails:#04x}");
                    self.violation("protection_forces_off", msg);
                }
                if (pst == state::IDLE || pst == state::DISCHARGING) && dsg && mf & mosfet::DISCHARGE_FORCED_OFF == 0 {
                    let msg = format!("discharge side not forced off: state {pst:#04x}, voltage {vf:#04x}, temperature {tf:#04x}, ambient {af:#04x}, current {cur:#06x}, SOC {sf:#04x}, failures {fails:#04x}");
                    self.violation("protection_forces_off", msg);
                }
            }
        }

        // The SOC alarm and protection wait for the first estimate (the
        // record at start, or the SOC task's first step; pack_sim F5).
        if !openseplos::soc::system::ESTIMATED.load(core::sync::atomic::Ordering::Acquire) && sf & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION) != 0 {
            let msg = format!("SOC flags {sf:#04x} before the first SOC estimate (SOC {})", { rt.soc_permille });
            self.violation("soc_before_estimate", msg);
        }

        // What fired (rising edges).
        let prev = self.prev_rt.unwrap_or((0, 0, 0, 0, 0, 0, 0, 0));
        let edges: [(u32, u32); EVENTS.len()] = [
            (vf as u32 & voltage::CELL_OVER_VOLTAGE as u32, prev.1 as u32 & voltage::CELL_OVER_VOLTAGE as u32),
            (vf as u32 & voltage::CELL_UNDER_VOLTAGE as u32, prev.1 as u32 & voltage::CELL_UNDER_VOLTAGE as u32),
            (vf as u32 & voltage::PACK_OVER_VOLTAGE as u32, prev.1 as u32 & voltage::PACK_OVER_VOLTAGE as u32),
            (vf as u32 & voltage::PACK_UNDER_VOLTAGE as u32, prev.1 as u32 & voltage::PACK_UNDER_VOLTAGE as u32),
            (tf as u32 & temperature::CHARGE_OVER_TEMPERATURE as u32, prev.2 as u32 & temperature::CHARGE_OVER_TEMPERATURE as u32),
            (tf as u32 & temperature::CHARGE_UNDER_TEMPERATURE as u32, prev.2 as u32 & temperature::CHARGE_UNDER_TEMPERATURE as u32),
            (tf as u32 & temperature::DISCHARGE_OVER_TEMPERATURE as u32, prev.2 as u32 & temperature::DISCHARGE_OVER_TEMPERATURE as u32),
            (tf as u32 & temperature::DISCHARGE_UNDER_TEMPERATURE as u32, prev.2 as u32 & temperature::DISCHARGE_UNDER_TEMPERATURE as u32),
            (af as u32 & ambient::AMBIENT_OVER_TEMPERATURE as u32, prev.3 as u32 & ambient::AMBIENT_OVER_TEMPERATURE as u32),
            (af as u32 & ambient::AMBIENT_UNDER_TEMPERATURE as u32, prev.3 as u32 & ambient::AMBIENT_UNDER_TEMPERATURE as u32),
            (af as u32 & ambient::MOSFET_OVER_TEMPERATURE as u32, prev.3 as u32 & ambient::MOSFET_OVER_TEMPERATURE as u32),
            (cf as u32 & current::CHARGE_OVER_CURRENT as u32, prev.4 as u32 & current::CHARGE_OVER_CURRENT as u32),
            (cf as u32 & current::CHARGE_OVER_CURRENT_SECONDARY as u32, prev.4 as u32 & current::CHARGE_OVER_CURRENT_SECONDARY as u32),
            (cf as u32 & current::DISCHARGE_OVER_CURRENT as u32, prev.4 as u32 & current::DISCHARGE_OVER_CURRENT as u32),
            (cf as u32 & current::DISCHARGE_OVER_CURRENT_SECONDARY as u32, prev.4 as u32 & current::DISCHARGE_OVER_CURRENT_SECONDARY as u32),
            (cf as u32 & current::SHORT_CIRCUIT as u32, prev.4 as u32 & current::SHORT_CIRCUIT as u32),
            (cf as u32 & current::SHORT_CIRCUIT_LOCK as u32, prev.4 as u32 & current::SHORT_CIRCUIT_LOCK as u32),
            (sf as u32 & soc_balance::SOC_LOW_PROTECTION as u32, prev.5 as u32 & soc_balance::SOC_LOW_PROTECTION as u32),
            (ff as u32 & failure::NTC as u32, prev.6 as u32 & failure::NTC as u32),
            (ff as u32 & failure::AFE as u32, prev.6 as u32 & failure::AFE as u32),
            (ff as u32 & failure::CHARGE_MOSFET as u32, prev.6 as u32 & failure::CHARGE_MOSFET as u32),
            (ff as u32 & failure::DISCHARGE_MOSFET as u32, prev.6 as u32 & failure::DISCHARGE_MOSFET as u32),
            (ff as u32 & failure::CELL_DIFFERENCE as u32, prev.6 as u32 & failure::CELL_DIFFERENCE as u32),
            (ff as u32 & failure::WIRE_BREAK as u32, prev.6 as u32 & failure::WIRE_BREAK as u32),
            ((rt.shutdown_flags & shutdown::CELLS_FULL) as u32, 0),
            ((st == state::SHUTDOWN) as u32, (prev.0 == state::SHUTDOWN) as u32),
            (afe_stale as u32, 0),
            (gauge_failed as u32, 0),
            (pins.current_limiter as u32, 0),
            (fast_actions, 0),
            (irqs, 0),
        ];
        // Counted from the end of the start-up window (before it both sides
        // are off); a protection already on then counts.
        let counting = prev.7 & mosfet::STARTUP_COMPLETE != 0;
        let first_counted = counting && !self.counting;
        self.counting = counting;
        for (n, (a, b)) in edges.iter().enumerate() {
            if !counting {
                break;
            }
            if n >= 24 {
                // Levels and counters: count once a run.
                if *a != 0 && self.out.fired[n] == 0 {
                    self.out.fired[n] = 1;
                }
            } else if *a != 0 && (*b == 0 || first_counted) {
                self.out.fired[n] += 1;
                if self.sc.quiet {
                    let msg = format!("{} in a run that must not trip any", EVENTS[n]);
                    self.violation("quiet", msg);
                }
            }
        }
        self.prev_rt = Some(now);
    }

    /// The config in force: the firmware's (after `apply_config_changes`),
    /// the scenario's while the MCU is off.
    fn cfg(&self) -> openseplos::config::types::BmsConfig {
        self.fw.as_ref().map_or(self.sc.cfg, |f| f.cfg)
    }

    fn sensors_healthy(&self) -> bool {
        (0..CELLS).all(|k| self.afe.sense_ok(k))
            && !self.afe_ever_failed
            && self.ntc.fault.iter().all(|f| f.is_none())
            && self.gauge_bad_s == 0.0
            && self.sc.gauge_offset_a.is_none()
            && self.sc.afe_noise_mv <= 2.0
    }

    /// Every 0x351 (once a second): the hard stops (`gate_limits`) and
    /// DVCC's bounds (`charge::dvcc`, `comms::can::limits`).
    fn check_limits(&mut self, l: Limits) {
        let Some(fw) = &self.fw else { return };
        let (rt, d, afe_stale) = (fw.rt, fw.dcfg, fw.afe_stale);
        let (rt, d) = (&rt, &d);
        let m = rt.mosfet_flags;
        let f = rt.failure_flags;
        let mut bad: Vec<String> = Vec::new();
        if (m & mosfet::STARTUP_COMPLETE == 0 || afe_stale) && (l.ccl_da, l.dcl_da) != (0, 0) {
            bad.push(format!("CCL {} / DCL {} before the start-up window or with the AFE stale", l.ccl_da, l.dcl_da));
        }
        if l.ccl_da != 0 && (m & mosfet::CHARGE_FORCED_OFF != 0 || rt.shutdown_flags & shutdown::CELLS_FULL != 0 || f & !failure::DISCHARGE_MOSFET != 0) {
            bad.push(format!("CCL {} with the charge side blocked (MOSFET flags {m:#04x}, failures {f:#04x})", l.ccl_da));
        }
        if l.dcl_da != 0 && (m & mosfet::DISCHARGE_FORCED_OFF != 0 || f & !failure::CHARGE_MOSFET != 0) {
            bad.push(format!("DCL {} with the discharge side blocked (MOSFET flags {m:#04x}, failures {f:#04x})", l.dcl_da));
        }
        for b in bad {
            self.violation("limits_gated", b);
        }
        let mut bad: Vec<String> = Vec::new();
        let cfg = self.cfg();
        let cells = { cfg.cells_in_series } as u32;
        if l.cvl_dv as u32 * 100 > cells * { cfg.cell_ov_protection_mv } as u32 {
            bad.push(format!("CVL {} dV above {} x cell OVP {} mV", l.cvl_dv, cells, { cfg.cell_ov_protection_mv }));
        }
        if l.ccl_da > d.max_charge_current || l.dcl_da > d.max_discharge_current {
            bad.push(format!("CCL {} / DCL {} above the configured {} / {}", l.ccl_da, l.dcl_da, d.max_charge_current, d.max_discharge_current));
        }
        if m & mosfet::STARTUP_COMPLETE != 0 {
            let (tmin, tmax) = (openseplos::measure::ntc::k10_to_dc_wrapping(rt.min_temperature), openseplos::measure::ntc::k10_to_dc_wrapping(rt.max_temperature));
            if l.ccl_da != 0 && rt.max_cell_voltage >= d.cell_stop_mv {
                bad.push(format!("CCL {} with the highest cell {} mV at or above the cell stop {} mV", l.ccl_da, { rt.max_cell_voltage }, d.cell_stop_mv));
            }
            if l.dcl_da != 0 && rt.min_cell_voltage <= d.cell_uvp_mv {
                bad.push(format!("DCL {} with the lowest cell {} mV at or below {} mV", l.dcl_da, { rt.min_cell_voltage }, d.cell_uvp_mv));
            }
            // "Under SOC protect": DCL 0 above the SOC low protection
            // (`limits::dvcc_config`, pack_sim F1).
            if d.dcl_soc_zero_permille != 0 && l.dcl_da != 0 && rt.soc_permille <= d.dcl_soc_zero_permille as i16 {
                bad.push(format!("DCL {} at SOC {} permille, at or below its zero point {}", l.dcl_da, { rt.soc_permille }, d.dcl_soc_zero_permille));
            }
            let (lo, hi) = d.charge_temp_zero_dc;
            if l.ccl_da != 0 && (tmin <= lo || tmax >= hi) {
                bad.push(format!("CCL {} at {tmin}..{tmax} (0.1 °C) outside the charge window {lo}..{hi}", l.ccl_da));
            }
            let (lo, hi) = d.discharge_temp_zero_dc;
            if l.dcl_da != 0 && (tmin <= lo || tmax >= hi) {
                bad.push(format!("DCL {} at {tmin}..{tmax} (0.1 °C) outside the discharge window {lo}..{hi}", l.dcl_da));
            }
        }
        for b in bad {
            self.violation("dvcc_bounds", b);
        }
        // No good AFE read for 2 s: `measure::afe::STALE`, CCL and DCL 0.
        if self.afe_bad_s > T_AFE_LIMITS && (l.ccl_da, l.dcl_da) != (0, 0) {
            let msg = format!("CCL {} / DCL {} with no good AFE read for {:.1} s", l.ccl_da, l.dcl_da, self.afe_bad_s);
            self.violation("afe_lost_cut", msg);
        }
    }

    fn log_line(&self) {
        let Some(fw) = &self.fw else {
            println!("{:9.1} MCU off", self.t);
            return;
        };
        let rt = &fw.rt;
        let v: Vec<f64> = self.pack.cells.iter().map(|c| c.v_term(self.pack.i_now)).collect();
        let vmax = v.iter().cloned().fold(0.0, f64::max);
        let vmin = v.iter().cloned().fold(9.0, f64::min);
        println!(
            "{:9.1} st {:#04x} I {:7.1} A ({:7.1}) cells {:.3}..{:.3} V (fw {}..{}) soc {:.3} (fw {}) T {:.1} °C fet {:.1} | 0x351 {} {} {} | V {:#04x} T {:#04x} A {:#04x} C {:#06x} F {:#04x} M {:#04x}",
            self.t, rt.pack_state, self.i_mean, { rt.filtered_current_10ma } as f64 / 100.0, vmin, vmax, { rt.min_cell_voltage }, { rt.max_cell_voltage },
            self.pack.cells.iter().map(|c| c.soc).sum::<f64>() / CELLS as f64, { rt.soc_permille },
            self.pack.cells.iter().map(|c| c.temp_c).fold(-99.0, f64::max), self.pack.fet_c,
            fw.sent.cvl_dv, fw.sent.ccl_da, fw.sent.dcl_da,
            rt.voltage_flags, rt.temperature_flags, rt.ambient_flags, { rt.current_flags }, rt.failure_flags, rt.mosfet_flags
        );
    }

    /// The state at a violation.
    fn dump(&self) -> String {
        let mut s = String::new();
        let i = self.pack.i_now;
        let _ = writeln!(s, "  t {:.1} s, scenario {}, current {:.2} A (100 ms mean {:.2}), bus {:.2} V, short {}", self.t, self.sc.name, i, self.i_mean, self.pack.bus_v, self.pack.short);
        let _ = writeln!(s, "  inverter: {:?}, limits in force {:?}, command {:.1} A", self.inv.b, self.inv.limits, self.inv.i_cmd);
        let v: Vec<String> = self.pack.cells.iter().map(|c| format!("{:.0}", c.v_term(i) * 1000.0)).collect();
        let _ = writeln!(s, "  cells true (mV): {}", v.join(" "));
        let soc: Vec<String> = self.pack.cells.iter().map(|c| format!("{:.3}", c.soc)).collect();
        let _ = writeln!(s, "  cells SOC: {}", soc.join(" "));
        let tc: Vec<String> = self.pack.cells.iter().map(|c| format!("{:.1}", c.temp_c)).collect();
        let _ = writeln!(s, "  cells °C: {} | ambient {:.1} MOSFETs {:.1}", tc.join(" "), self.pack.ambient_c, self.pack.fet_c);
        let _ = writeln!(s, "  AFE taps {:?}, NTC faults {:?}, AFE out {:.1} s, gauge out {:.1} s", self.afe.tap, self.ntc.fault, self.afe_bad_s, self.gauge_bad_s);
        match &self.fw {
            None => {
                let _ = writeln!(s, "  MCU off");
            }
            Some(fw) => {
                let rt = &fw.rt;
                let c = rt.cell_voltages;
                let _ = writeln!(s, "  firmware cells (mV): {:?}", c);
                let r = rt.raw_cell_voltages;
                let _ = writeln!(s, "  AFE raw (mV): {:?}", r);
                let _ = writeln!(
                    s,
                    "  state {:#04x}, current 0x98 {} 0x8B {} (10 mA), temps max {} min {} ambient {} power {} (0.1 K), SOC {} permille",
                    rt.pack_state, { rt.current_cal_10ma }, { rt.filtered_current_10ma }, { rt.max_temperature }, { rt.min_temperature }, { rt.avg_ambient_temp }, { rt.avg_power_temp }, { rt.soc_permille }
                );
                let _ = writeln!(
                    s,
                    "  flags: voltage {:#04x} temperature {:#04x} ambient {:#04x} current {:#06x} SOC {:#04x} MOSFET {:#04x} failure {:#04x} direction {:#04x} shutdown {:#04x}",
                    rt.voltage_flags, rt.temperature_flags, rt.ambient_flags, { rt.current_flags }, rt.soc_balance_flags, rt.mosfet_flags, rt.failure_flags, rt.direction_flags, rt.shutdown_flags
                );
                let _ = writeln!(s, "  pins {:?}, AFE stale {}, current sense lost {}, 0x351 {:?}", fw.pins, fw.afe_stale, fw.gauge_failed, fw.sent);
            }
        }
        s
    }
}

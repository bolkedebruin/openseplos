//! Equivalence harness for refactors of the alarm, protection and output
//! code (`alarms::Regs` and the modules that take it): run it on the old
//! and the new code and compare the two files.
//!
//!   cargo regs-equiv <out-file> [passes] [seed]
//!
//! From a fixed seed it runs episodes, each a power-up with a random config
//! (the C factory config, `C_FACTORY_PRIMARY`, with thresholds, delays and
//! switches randomised, then `apply_config_changes`; some switch bytes are
//! changed past it, and some thresholds again during the episode). Every
//! 100 ms step is the 1 ms task's work 100 times (`power::key`,
//! `FastOc::tick`, the LED blinker), then one `BmsProcessor::tick`. The
//! inputs are random walks that cross the alarm and protection thresholds
//! both ways: the raw cell voltages, the current, the raw temperatures, the
//! output voltage (precharge), the SOC, and Modbus requests, AFE faults,
//! PA9 short-circuit events, the power button and the external switch. An
//! episode ends at a power-off or after its random length.
//!
//! `<out-file>` gets one line per 100 ms step: its number and a hash of the
//! runtime bytes after every 1 ms tick and after the pass, the FastOc and
//! blinker results, the MOSFET pins and the alarm outputs. stdout gets the
//! hash over all steps and coverage counters: how often each status bit
//! was set, and how often it came on and went off.

use std::io::Write;

use openseplos::alarms::Regs;
use openseplos::bms_task::BmsProcessor;
use openseplos::config::apply::apply_config_changes;
use openseplos::config::defaults::C_FACTORY_PRIMARY;
use openseplos::config::status_bits::{misc, request, shutdown, soc_balance, task};
use openseplos::config::types::{BmsConfig, BmsRuntimeState};
use openseplos::config::write::config_from_bytes;
use openseplos::outputs::alarm_outputs::Outputs;
use openseplos::outputs::led::Blinker;
use openseplos::power::key::{Keys, PowerKey};
use openseplos::protection::fast_oc::FastOc;
use openseplos::shared::{bytes, zeroed};
use std::sync::atomic::Ordering;

/// The `Regs` of the 1 ms code and the shadow alarm outputs: the one line
/// that follows the `Regs` type.
fn regs<'a>(rt: &'a mut BmsRuntimeState, cfg: &'a BmsConfig) -> Regs<'a> {
    Regs { rt, cfg }
}

/// splitmix64.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// lo..=hi.
    fn range(&mut self, lo: i64, hi: i64) -> i64 {
        lo + (self.next() % (hi - lo + 1) as u64) as i64
    }
    /// One in `n`.
    fn one_in(&mut self, n: u64) -> bool {
        self.next() % n == 0
    }
    /// Percent.
    fn pct(&mut self) -> u64 {
        self.next() % 100
    }
}

/// A hash over words (FxHash-like); only equality matters.
#[derive(Clone, Copy)]
struct Hash(u64);

impl Hash {
    const K: u64 = 0x517C_C1B7_2722_0A95;
    fn word(&mut self, w: u64) {
        self.0 = (self.0.rotate_left(5) ^ w).wrapping_mul(Self::K);
    }
    fn bytes(&mut self, b: &[u8]) {
        let mut chunks = b.chunks_exact(8);
        for c in &mut chunks {
            self.word(u64::from_le_bytes(c.try_into().unwrap()));
        }
        let mut last = [0u8; 8];
        last[..chunks.remainder().len()].copy_from_slice(chunks.remainder());
        self.word(u64::from_le_bytes(last) ^ (b.len() as u64) << 56);
    }
}

/// A value that moves toward a target, which is drawn again now and then.
struct Walk {
    v: i64,
    target: i64,
    speed: i64,
}

impl Walk {
    fn new(v: i64) -> Self {
        Self { v, target: v, speed: 1 }
    }
    fn step(&mut self, rng: &mut Rng, retarget_one_in: u64, max_speed: i64, noise: i64, draw: impl FnOnce(&mut Rng) -> i64) -> i64 {
        if rng.one_in(retarget_one_in) {
            self.target = draw(rng);
            self.speed = rng.range(1, max_speed);
        }
        self.v += (self.target - self.v).clamp(-self.speed, self.speed) + rng.range(-noise, noise);
        self.v
    }
}

fn jitter16(rng: &mut Rng, v: u16, d: i64) -> u16 {
    (v as i64 + rng.range(-d, d)).clamp(0, 0xFFFF) as u16
}

fn jitter16s(rng: &mut Rng, v: i16, d: i64) -> i16 {
    (v as i64 + rng.range(-d, d)).clamp(i16::MIN as i64, i16::MAX as i64) as i16
}

/// A switch byte: the factory value, some bits flipped, or random.
fn switch_byte(rng: &mut Rng, v: u8) -> u8 {
    match rng.pct() {
        0..=39 => v,
        40..=74 => v ^ (rng.next() as u8 & rng.next() as u8),
        _ => rng.next() as u8,
    }
}

/// Swap a set/release pair now and then (a misconfigured pack).
fn pair(rng: &mut Rng, set: &mut u16, rel: &mut u16) {
    if rng.one_in(12) {
        core::mem::swap(set, rel);
    }
}

/// The thresholds and delays, randomised around the factory values.
fn random_thresholds(rng: &mut Rng, c: &mut BmsConfig) {
    macro_rules! j {
        ($f:ident, $d:expr) => {
            c.$f = jitter16(rng, c.$f, $d)
        };
    }
    macro_rules! js {
        ($f:ident, $d:expr) => {
            c.$f = jitter16s(rng, c.$f, $d)
        };
    }
    macro_rules! p {
        ($s:ident, $r:ident) => {{
            let (mut s, mut r) = (c.$s, c.$r);
            pair(rng, &mut s, &mut r);
            c.$s = s;
            c.$r = r;
        }};
    }
    j!(pack_high_alarm_release_10mv, 300);
    j!(pack_high_alarm_10mv, 300);
    j!(pack_ov_protection_release_10mv, 300);
    j!(pack_ov_protection_10mv, 300);
    j!(pack_low_alarm_release_10mv, 300);
    j!(pack_low_alarm_10mv, 300);
    j!(pack_uv_protection_release_10mv, 300);
    j!(pack_uv_protection_10mv, 300);
    p!(pack_high_alarm_10mv, pack_high_alarm_release_10mv);
    p!(pack_uv_protection_10mv, pack_uv_protection_release_10mv);
    j!(cell_high_alarm_release_mv, 150);
    j!(cell_high_alarm_mv, 150);
    j!(cell_ov_protection_release_mv, 150);
    j!(cell_ov_protection_mv, 250);
    j!(cell_low_alarm_release_mv, 150);
    j!(cell_low_alarm_mv, 150);
    j!(cell_uv_protection_release_mv, 150);
    j!(cell_uv_protection_mv, 150);
    p!(cell_high_alarm_mv, cell_high_alarm_release_mv);
    p!(cell_low_alarm_mv, cell_low_alarm_release_mv);
    p!(cell_ov_protection_mv, cell_ov_protection_release_mv);
    j!(cell_uv_failure_mv, 500);
    j!(cell_diff_failure_mv, 150);
    j!(cell_diff_failure_release_mv, 80);
    js!(charge_current_alarm_release_a, 40);
    js!(charge_current_alarm_a, 40);
    js!(charge_oc_a, 40);
    c.charge_oc_delay_ticks = rng.range(0, 150) as u16;
    c.secondary_charge_oc_a = rng.range(60, 330) as i16;
    c.secondary_charge_oc_delay_ms = rng.range(0, 600) as u16;
    js!(discharge_current_alarm_release_a, 40);
    js!(discharge_current_alarm_a, 40);
    js!(discharge_oc_a, 40);
    c.discharge_oc_delay_ticks = rng.range(0, 150) as u16;
    c.secondary_discharge_oc_a = rng.range(-330, -60) as i16;
    c.secondary_discharge_oc_delay_ms = rng.range(0, 600) as u16;
    c.short_circuit_delay_us = rng.range(0, 400) as u16;
    c.oc_release_delay_ticks = rng.range(0, 900) as u16;
    c.oc_lock_count = rng.range(0, 8) as u16;
    c.limiter_on_ticks = rng.range(0, 4000) as u16;
    c.limiter_current_a = rng.range(10, 150) as i16;
    c.limiter_delay_ticks = rng.range(0, 50) as u16;
    j!(float_lock_mv, 200);
    j!(float_release_mv, 200);
    c.short_circuit_precharge_rate = rng.range(0, 400) as u16;
    c.normal_precharge_rate_permille = rng.range(0, 1000) as u16;
    c.abnormal_precharge_rate_permille = rng.range(0, 800) as u16;
    c.precharge_timeout_100ms = rng.range(0, 80) as u16;
    j!(charge_temp_high_alarm_release, 100);
    j!(charge_temp_high_alarm, 100);
    j!(charge_ot_protection_release, 100);
    j!(charge_ot_protection, 100);
    j!(charge_temp_low_alarm_release, 100);
    j!(charge_temp_low_alarm, 100);
    j!(charge_ut_protection_release, 100);
    j!(charge_ut_protection, 100);
    j!(discharge_temp_high_alarm_release, 100);
    j!(discharge_temp_high_alarm, 100);
    j!(discharge_ot_protection_release, 100);
    j!(discharge_ot_protection, 100);
    j!(discharge_temp_low_alarm_release, 100);
    j!(discharge_temp_low_alarm, 100);
    j!(discharge_ut_protection_release, 100);
    j!(discharge_ut_protection, 100);
    p!(charge_temp_low_alarm, charge_temp_low_alarm_release);
    p!(discharge_ot_protection, discharge_ot_protection_release);
    j!(ambient_temp_high_alarm_release, 100);
    j!(ambient_temp_high_alarm, 100);
    j!(ambient_ot_protection_release, 100);
    j!(ambient_ot_protection, 100);
    j!(ambient_temp_low_alarm_release, 100);
    j!(ambient_temp_low_alarm, 100);
    j!(ambient_ut_protection_release, 100);
    j!(ambient_ut_protection, 100);
    j!(mosfet_temp_high_alarm_release, 100);
    j!(mosfet_temp_high_alarm, 100);
    j!(mosfet_ot_protection_release, 100);
    j!(mosfet_ot_protection, 100);
    c.temp_regulate_off = rng.range(2600, 3200) as u16;
    c.temp_regulate_on = rng.range(2600, 3200) as u16;
    j!(balance_temp_high_k10, 150);
    j!(balance_temp_low_k10, 150);
    c.static_balance_time_h = rng.range(0, 1) as u16;
    c.balance_start_mv = rng.range(2900, 3600) as u16;
    c.balance_open_diff_mv = rng.range(0, 120) as u16;
    c.balance_stop_diff_mv = rng.range(0, 80) as u16;
    c.full_release_soc = rng.range(700, 1000) as u16;
    j!(soc_low_alarm_release, 100);
    j!(soc_low_alarm, 100);
    j!(soc_low_protection_release, 100);
    j!(soc_low_protection, 100);
    c.standby_time_h = rng.range(0, 1) as u16;
    c.forced_output_delay = rng.range(0, 300) as u16;
    c.forced_output_max_count = rng.range(0, 12) as u16;
    c.comp_cell_lo = rng.range(0, 9) as u16;
    c.comp_res_lo_mohm = rng.range(0, 20) as u16;
    c.comp_cell_hi = rng.range(6, 17) as u16;
    c.comp_res_hi_mohm = rng.range(0, 20) as u16;
    c.cell_diff_alarm_mv = rng.range(30, 400) as u16;
    c.cell_diff_alarm_release_mv = rng.range(20, 300) as u16;
    j!(charge_request_voltage_10mv, 300);
    c.charge_request_current_a = rng.range(0, 200) as u16;
    c.discharge_request_current_a = rng.range(-200, 0) as i16 as u16;
}

fn random_config(rng: &mut Rng) -> BmsConfig {
    let mut c = config_from_bytes(&C_FACTORY_PRIMARY);
    c.cells_in_series = match rng.pct() {
        0..=84 => 16,
        85..=96 => rng.range(1, 15) as u16,
        _ => rng.range(0, 40) as u16,
    };
    c.temp_sensor_count = rng.range(0, 10) as u16;
    random_thresholds(rng, &mut c);
    c.voltage_switches = switch_byte(rng, c.voltage_switches);
    c.cell_temp_switches = switch_byte(rng, c.cell_temp_switches);
    c.ambient_temp_switches = switch_byte(rng, c.ambient_temp_switches);
    c.extra_switches = switch_byte(rng, c.extra_switches);
    c.current_switches = switch_byte(rng, c.current_switches);
    c.lock_switches = switch_byte(rng, c.lock_switches);
    c.function_switches = switch_byte(rng, c.function_switches);
    c.balance_switches = switch_byte(rng, c.balance_switches);
    c.system_switches = switch_byte(rng, c.system_switches);
    c.failure_switches = switch_byte(rng, c.failure_switches);
    c
}

/// Bit counters of one status byte or word.
#[derive(Default, Clone, Copy)]
struct BitCount {
    set: [u64; 16],
    on: [u64; 16],
    off: [u64; 16],
}

impl BitCount {
    fn count(&mut self, prev: u16, now: u16) {
        for b in 0..16 {
            let (p, n) = (prev >> b & 1 != 0, now >> b & 1 != 0);
            self.set[b] += n as u64;
            self.on[b] += (!p && n) as u64;
            self.off[b] += (p && !n) as u64;
        }
    }
}

/// The status bytes counted: name, value.
fn status(rt: &BmsRuntimeState) -> [(&'static str, u16); 17] {
    [
        ("rt+0x60 pack_state", rt.pack_state as u16),
        ("rt+0x61 voltage_flags", rt.voltage_flags as u16),
        ("rt+0x62 temperature_flags", rt.temperature_flags as u16),
        ("rt+0x63 ambient_flags", rt.ambient_flags as u16),
        ("rt+0x64 current_flags", rt.current_flags),
        ("rt+0x66 soc_balance_flags", rt.soc_balance_flags as u16),
        ("rt+0x67 mosfet_flags", rt.mosfet_flags as u16),
        ("rt+0x68 balance_flags", rt.balance_flags as u16),
        ("rt+0x69 failure_flags", rt.failure_flags as u16),
        ("rt+0x6A request_flags", rt.request_flags as u16),
        ("rt+0x6B cooling_flags", rt.cooling_flags as u16),
        ("rt+0x6F direction_flags", rt.direction_flags as u16),
        ("rt+0x8D current_flow", rt.current_flow as u16),
        ("rt+0xDC task_flags", rt.task_flags as u16),
        ("rt+0xDD misc_flags", rt.misc_flags as u16),
        ("rt+0xDE shutdown_flags", rt.shutdown_flags as u16),
        ("rt+0x5C/5D temp sensor maps", rt.low_temp_sensors as u16 | (rt.high_temp_sensors as u16) << 8),
    ]
}

#[derive(Default)]
struct Coverage {
    bits: [BitCount; 17],
    episodes: u64,
    power_offs: u64,
    fast_discharge_off: u64,
    fast_charge_off: u64,
    fast_to_limiter: u64,
    blinker_writes: u64,
    cell_low_map: u64,
    cell_high_map: u64,
    balance_mask: u64,
    ntc_fault_map: u64,
    precharging: u64,
    forced_output_window: u64,
    forced_output_count: u64,
    discharge_counts: u64,
    cvl_changes: u64,
    pins_discharge: u64,
    pins_charge: u64,
    pins_precharge: u64,
    pins_heater: u64,
    pins_limiter: u64,
    alarm_out: u64,
    fault_out: u64,
    buzzer_on: u64,
    long_press: u64,
    external_off: u64,
}

/// Raw cell voltages, current, temperatures, output voltage and SOC.
struct Inputs {
    base_mv: Walk,
    cell_off: [Walk; 16],
    glitch: (usize, u16, u32),
    current: Walk,
    temp_base: Walk,
    temp_off: [Walk; 10],
    temp_glitch: (usize, i16, u32),
    across: Walk,
    soc: Walk,
    button_ms: u32,
    switch_off_ms: u32,
    activation_ms: u32,
}

impl Inputs {
    fn new(rng: &mut Rng) -> Self {
        Self {
            base_mv: Walk::new(rng.range(2600, 3600)),
            cell_off: core::array::from_fn(|_| Walk::new(0)),
            glitch: (0, 0, 0),
            current: Walk::new(0),
            temp_base: Walk::new(rng.range(2600, 3200)),
            temp_off: core::array::from_fn(|_| Walk::new(0)),
            temp_glitch: (0, 0, 0),
            across: Walk::new(0),
            soc: Walk::new(rng.range(0, 1000)),
            button_ms: 0,
            switch_off_ms: 0,
            // An outside source on the output terminals at power-up (most
            // episodes), or not: then the start-up window ends in 0x20.
            activation_ms: if rng.pct() < 85 { rng.range(200, 6000) as u32 } else { 0 },
        }
    }

    /// The inputs of one 100 ms step, into the runtime struct.
    fn step(&mut self, rng: &mut Rng, rt: &mut BmsRuntimeState) {
        let base = self.base_mv.step(rng, 400, 20, 2, |r| match r.pct() {
            0..=14 => r.range(1500, 2700),
            15..=29 => r.range(2700, 3000),
            30..=59 => r.range(3000, 3400),
            60..=79 => r.range(3400, 3600),
            80..=94 => r.range(3600, 3800),
            _ => r.range(3800, 4600),
        });
        if self.glitch.2 == 0 && rng.one_in(20_000) {
            self.glitch = (rng.range(0, 15) as usize, if rng.pct() < 50 { 0 } else { rng.range(5000, 9000) as u16 }, rng.range(1, 300) as u32);
        }
        let mut cells = [0u16; 16];
        for (c, off) in self.cell_off.iter_mut().enumerate() {
            let o = off.step(rng, 800, 10, 1, |r| match r.pct() {
                0..=69 => r.range(-20, 20),
                70..=89 => r.range(-150, 150),
                _ => r.range(-600, 600),
            });
            cells[c] = (base + o).clamp(0, 0xFFFF) as u16;
        }
        if self.glitch.2 > 0 {
            self.glitch.2 -= 1;
            cells[self.glitch.0] = self.glitch.1;
        }
        rt.raw_cell_voltages = cells;

        let i = self.current.step(rng, 300, 3000, 5, |r| match r.pct() {
            0..=29 => r.range(-30, 30),
            30..=54 => r.range(-3000, 3000),
            55..=74 => r.range(-12000, 12000),
            75..=89 => if r.pct() < 50 { r.range(10000, 16000) } else { r.range(-16000, -10000) },
            _ => if r.pct() < 50 { r.range(18000, 33000) } else { r.range(-33000, -18000) },
        });
        rt.current_cal_10ma = i.clamp(-32000, 32000) as i16;

        let t = self.temp_base.step(rng, 600, 20, 1, |r| r.range(2231, 3631));
        if self.temp_glitch.2 == 0 && rng.one_in(30_000) {
            let v = match rng.pct() {
                0..=39 => rng.range(1500, 2331),
                40..=79 => rng.range(3931, 4400),
                _ => rng.range(-200, 0),
            };
            self.temp_glitch = (rng.range(0, 9) as usize, v as i16, rng.range(10, 2000) as u32);
        }
        let mut temps = [0i16; 10];
        for (ch, off) in self.temp_off.iter_mut().enumerate() {
            let o = off.step(rng, 1000, 5, 0, |r| r.range(-100, 100));
            temps[ch] = (t + o).clamp(i16::MIN as i64, i16::MAX as i64) as i16;
        }
        if self.temp_glitch.2 > 0 {
            self.temp_glitch.2 -= 1;
            temps[self.temp_glitch.0] = self.temp_glitch.1;
        }
        let mut cell_temps = [0i16; 8];
        cell_temps.copy_from_slice(&temps[..8]);
        rt.raw_cell_temperatures = cell_temps;
        rt.raw_ambient_temp = temps[8];
        rt.raw_power_temp = temps[9];

        let a = self.across.step(rng, 50, 4000, 0, |r| match r.pct() {
            0..=39 => r.range(0, 100),
            40..=59 => r.range(100, 700),
            60..=79 => r.range(700, 2500),
            _ => r.range(2500, 4095),
        });
        openseplos::outputs::mosfet_drive::ACROSS_FET_RAW.store(a.clamp(0, 4095) as u16, Ordering::Release);

        let soc = self.soc.step(rng, 1000, 5, 0, |r| match r.pct() {
            0..=2 => r.range(-50, 0),
            3..=5 => r.range(1000, 1100),
            _ => r.range(0, 1000),
        });
        rt.soc_permille = soc.clamp(-100, 1200) as i16;

        // Modbus commands, the AFE fault flag, the aerosol bus level, the
        // buzzer request, the shutdown command, the counter clears.
        if rng.one_in(3000) {
            const BITS: [u8; 7] = [
                request::DISCHARGE_FETS_OFF,
                request::CHARGE_FETS_OFF,
                request::LIMITER_OFF,
                request::TIMED_RECORDING,
                request::HEATER_ON,
                request::PRECHARGE_ON,
                request::CHARGE_FETS_ON,
            ];
            rt.request_flags |= BITS[rng.range(0, 6) as usize];
        }
        if rng.one_in(40_000) {
            rt.request_flags |= request::POWER_OFF;
        }
        if rt.task_flags & task::AFE_FAULT != 0 {
            if rng.one_in(200) {
                rt.task_flags &= !task::AFE_FAULT;
            }
        } else if rng.one_in(20_000) {
            rt.task_flags |= task::AFE_FAULT;
        }
        if rng.one_in(10_000) {
            rt.misc_flags = (rt.misc_flags & !misc::BUS_LEVEL) | misc::BUS_UPDATED | if rng.pct() < 50 { misc::BUS_LEVEL } else { 0 };
        }
        if rng.one_in(20_000) {
            rt.shutdown_flags |= shutdown::BEEP;
        }
        if rng.one_in(50_000) {
            rt.shutdown_command_state = rng.range(1, 2) as u16;
        }
        if rng.one_in(50_000) {
            openseplos::soc::discharge_counter::CLEAR_REQ.store(rng.range(1, 2) as u8, Ordering::Release);
        }
        if self.button_ms == 0 && rng.one_in(20_000) {
            self.button_ms = rng.range(100, 4000) as u32;
        }
        // C's coulomb counter sets 0x66 bits 0/1 (not ported; module docs
        // of `alarms::current`): as inputs here.
        if rng.one_in(20_000) {
            rt.soc_balance_flags |= if rng.pct() < 50 { soc_balance::SOC_FORCED_FULL } else { soc_balance::SOC_FORCED_EMPTY };
        }
        if self.switch_off_ms == 0 && rng.one_in(5_000) {
            self.switch_off_ms = rng.range(500, 3000) as u32;
        }
    }

    /// The start-up inputs for one 1 ms tick.
    fn keys(&mut self) -> Keys {
        let k = Keys { button_pressed: self.button_ms > 0, switch_on: self.switch_off_ms == 0, activation: self.activation_ms > 0 };
        self.button_ms = self.button_ms.saturating_sub(1);
        self.switch_off_ms = self.switch_off_ms.saturating_sub(1);
        self.activation_ms = self.activation_ms.saturating_sub(1);
        k
    }
}

/// The 1 ms task's start-up window, power button and external switch (as
/// `one_ms_task::power_inputs`, without the log).
fn power_inputs(rt: &mut BmsRuntimeState, key: &mut PowerKey, keys: Keys, function_switches: u8, cov: &mut Coverage) -> u64 {
    let (mut mosfet, mut misc, mut state) = (rt.mosfet_flags, rt.misc_flags, rt.pack_state);
    let held = key.tick(keys, function_switches, &mut mosfet, &mut misc, &mut state);
    if held {
        openseplos::power::key::raise_request();
        cov.long_press += 1;
    }
    let off = key.external_switch_tick(!keys.switch_on, function_switches, mosfet, rt.parallel_role);
    if off {
        openseplos::power::key::EXTERNAL_OFF.store(true, Ordering::Release);
        cov.external_off += 1;
    }
    (rt.mosfet_flags, rt.misc_flags, rt.pack_state) = (mosfet, misc, state);
    key.take_led().map_or(0x100, |m| m as u64) | (held as u64) << 9 | (off as u64) << 10
}

fn reset_globals() {
    use openseplos::protection::fast_oc::LIMIT_REQUEST;
    LIMIT_REQUEST.store(0, Ordering::Release);
    openseplos::power::key::REQUEST.store(0, Ordering::Release);
    openseplos::power::key::EXTERNAL_OFF.store(false, Ordering::Release);
    openseplos::power::shutdown::POWER_OFF.store(false, Ordering::Release);
    openseplos::storage::history::SAVE_REQ.store(false, Ordering::Release);
    openseplos::soc::discharge_counter::CLEAR_REQ.store(0, Ordering::Release);
    openseplos::comms::modbus::system::REST_CELL_MV.store(0, Ordering::Release);
    openseplos::outputs::mosfet_drive::SHARED.on_glitch();
    // The SOC here is a random input from the first pass on: an estimate
    // (`soc::system::ESTIMATED`), so the SOC alarm and protection run.
    openseplos::soc::system::ESTIMATED.store(true, Ordering::Release);
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let Some(path) = args.get(1) else {
        eprintln!("usage: regs_equiv <out-file> [passes] [seed]");
        std::process::exit(2);
    };
    let passes: u64 = args.get(2).map_or(1_000_000, |s| s.parse().expect("passes"));
    let seed: u64 = args.get(3).map_or(0x5E9105, |s| s.parse().expect("seed"));
    let mut out = std::io::BufWriter::new(std::fs::File::create(path).expect("out-file"));
    let mut rng = Rng(seed);
    let mut cov = Coverage::default();
    let mut total = Hash(0);
    let mut pass: u64 = 0;

    while pass < passes {
        cov.episodes += 1;
        reset_globals();
        let mut config = random_config(&mut rng);
        let mut runtime: BmsRuntimeState = zeroed();
        runtime.total_discharge_10ah = if rng.pct() < 10 { rng.range(0xFFF0, 0xFFFF) as u16 } else { rng.range(0, 3000) as u16 };
        runtime.charge_voltage_limit_10mv = config.charge_request_voltage_10mv;
        runtime.parallel_role = (rng.pct() < 10) as u8;
        apply_config_changes(&mut config, &mut runtime);
        // Past `apply_config_changes`: switch bits it clears (cfg+0xDC
        // bit3), short standby/static balancing times.
        if rng.pct() < 35 {
            config.system_switches = rng.next() as u8;
            config.function_switches = switch_byte(&mut rng, config.function_switches);
        }
        if rng.pct() < 30 {
            runtime.standby_timeout_ticks = rng.range(0, 3000) as u32;
        }
        if rng.pct() < 30 {
            runtime.static_balance_ticks = rng.range(0, 3000) as u32;
        }
        let mut bms = BmsProcessor::new();
        let mut fast = FastOc::new();
        let mut blinker = Blinker::new();
        let mut key = PowerKey::new();
        let mut shadow = Outputs::new();
        let mut inputs = Inputs::new(&mut rng);
        let length = rng.range(500, 25_000) as u64;

        let mut prev = runtime;
        for _ in 0..length {
            if pass >= passes {
                break;
            }
            // A Modbus config write now and then.
            if rng.one_in(8_000) {
                random_thresholds(&mut rng, &mut config);
            }
            inputs.step(&mut rng, &mut runtime);

            let mut h = Hash(pass);
            for _ in 0..100 {
                let keys = inputs.keys();
                h.word(power_inputs(&mut runtime, &mut key, keys, config.function_switches, &mut cov));
                if rng.one_in(200_000) {
                    openseplos::outputs::mosfet_drive::SHARED.on_short_irq();
                }
                if rng.one_in(200_000) {
                    openseplos::outputs::mosfet_drive::SHARED.on_glitch();
                }
                let mut r = regs(&mut runtime, &config);
                let act = fast.tick(&mut r);
                let led = blinker.tick(&mut r);
                h.word(act.discharge_off as u64 | (act.charge_off as u64) << 1 | (act.to_limiter as u64) << 2 | led.map_or(0x100, |m| m as u64) << 3);
                cov.fast_discharge_off += act.discharge_off as u64;
                cov.fast_charge_off += act.charge_off as u64;
                cov.fast_to_limiter += act.to_limiter as u64;
                cov.blinker_writes += led.is_some() as u64;
                h.bytes(bytes(&runtime));
            }

            bms.tick(&mut runtime, &config);
            h.bytes(bytes(&runtime));
            let pins = bms.mosfet_pins();
            h.word(
                pins.discharge as u64
                    | (pins.charge as u64) << 1
                    | (pins.precharge as u64) << 2
                    | (pins.precharging as u64) << 3
                    | (pins.heater as u64) << 4
                    | (pins.current_limiter as u64) << 5,
            );
            let mut copy = runtime;
            let out_pins = shadow.tick(&mut regs(&mut copy, &config));
            h.word(out_pins.alarm as u64 | (out_pins.fault as u64) << 1 | out_pins.buzzer.map_or(0x10, |b| b as u64) << 2);
            h.word(openseplos::comms::modbus::system::REST_CELL_MV.load(Ordering::Acquire) as u64);
            h.word(openseplos::protection::fast_oc::LIMIT_REQUEST.load(Ordering::Acquire) as u64);
            h.word(openseplos::power::key::REQUEST.load(Ordering::Acquire) as u64);
            h.word(openseplos::storage::history::SAVE_REQ.swap(false, Ordering::AcqRel) as u64);
            let power_off = openseplos::power::shutdown::POWER_OFF.swap(false, Ordering::AcqRel);
            h.word(power_off as u64);
            writeln!(out, "{pass} {:016x}", h.0).unwrap();
            total.word(h.0);

            for (b, ((_, p), (_, n))) in cov.bits.iter_mut().zip(status(&prev).into_iter().zip(status(&runtime))) {
                b.count(p, n);
            }
            cov.cell_low_map += ({ runtime.cell_low_map } != 0) as u64;
            cov.cell_high_map += ({ runtime.cell_high_map } != 0) as u64;
            cov.balance_mask += ({ runtime.balance_mask } != 0) as u64;
            cov.ntc_fault_map += ({ runtime.ntc_fault_map } != 0) as u64;
            cov.precharging += pins.precharging as u64;
            cov.forced_output_window += ({ runtime.forced_output_ticks } < { config.forced_output_delay }) as u64;
            cov.forced_output_count += ({ runtime.forced_output_count } != 0) as u64;
            cov.discharge_counts += ({ runtime.total_discharge_10ah } != { prev.total_discharge_10ah }) as u64;
            cov.cvl_changes += ({ runtime.charge_voltage_limit_10mv } != { prev.charge_voltage_limit_10mv }) as u64;
            cov.pins_discharge += pins.discharge as u64;
            cov.pins_charge += pins.charge as u64;
            cov.pins_precharge += pins.precharge as u64;
            cov.pins_heater += pins.heater as u64;
            cov.pins_limiter += pins.current_limiter as u64;
            cov.alarm_out += out_pins.alarm as u64;
            cov.fault_out += out_pins.fault as u64;
            cov.buzzer_on += (out_pins.buzzer == Some(true)) as u64;
            prev = runtime;
            pass += 1;
            if power_off {
                cov.power_offs += 1;
                break;
            }
        }
    }
    out.flush().unwrap();

    println!("passes {pass}, seed {seed}, hash {:016x}", total.0);
    println!("episodes {}, power-offs {}", cov.episodes, cov.power_offs);
    println!(
        "fast_oc: discharge off {}, charge off {}, to limiter {}; blinker writes {}",
        cov.fast_discharge_off, cov.fast_charge_off, cov.fast_to_limiter, cov.blinker_writes
    );
    println!(
        "passes with: cell low map {}, cell high map {}, balance mask {}, NTC fault map {}, precharging {}, forced output window {}, forced output count {}",
        cov.cell_low_map, cov.cell_high_map, cov.balance_mask, cov.ntc_fault_map, cov.precharging, cov.forced_output_window, cov.forced_output_count
    );
    println!("discharge counter steps {}, CVL changes {}", cov.discharge_counts, cov.cvl_changes);
    println!(
        "pins (passes high): discharge {}, charge {}, precharge {}, heater {}, limiter {}; alarm out {}, fault out {}, buzzer on {}",
        cov.pins_discharge, cov.pins_charge, cov.pins_precharge, cov.pins_heater, cov.pins_limiter, cov.alarm_out, cov.fault_out, cov.buzzer_on
    );
    println!("power key: long-press ms {}, external switch off requests {}", cov.long_press, cov.external_off);
    println!("status bits: passes set / came on / went off");
    let names = status(&zeroed());
    for ((name, _), b) in names.iter().zip(cov.bits.iter()) {
        let width = if name.contains("current_flags") || name.contains("maps") { 16 } else { 8 };
        let cells: Vec<String> = (0..width).map(|i| format!("b{i} {}/{}/{}", b.set[i], b.on[i], b.off[i])).collect();
        println!("  {name}: {}", cells.join(", "));
    }
}

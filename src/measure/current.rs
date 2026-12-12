//! Current: from the current-sense chip to the runtime struct.
//!
//! - [`calibrate_current`] (C 0x080119EC, current-sense task, every 100 ms):
//!   the raw reading with the board's offset and gain, and optionally the
//!   temperature compensation ([`temp_comp_ppm`]), to rt+0x98 (10 mA).
//! - [`CurrentFilter`] (C 0x0800C85C, BMS tick): the mean of the last 20
//!   values to rt+0x8B (10 mA) and rt+0x85 (A), and the pack current
//!   rt+0x02.
//! - [`CurrentFlow`] (C 0x0800AAAC, protection batch): the debounced
//!   charging / discharging bits rt+0x8D.
//!
//! - [`GaugeWatch`] (not in C): consecutive failed reads of the chip; after
//!   [`GAUGE_FAIL_CYCLES`] the current counts as lost ([`GAUGE_FAILED`]).
//!
//! Deliberate difference (IMPROVEMENTS.md 24): rt+0x02 is the filtered
//! current as measured. C reports it 1 A lower while charging through the
//! current limiter at 11.51..12.49 A (C 0x0800C8EA).

use core::sync::atomic::AtomicBool;

use crate::config::status_bits::{current_flow, state, SetBits};

/// Read cycles of the current-sense task (one every ~100 ms: register 1
/// and register 2) that must fail in a row before the current counts as
/// lost: about 1 s.
pub const GAUGE_FAIL_CYCLES: u8 = 10;
/// Good read cycles in a row before a lost current counts as back: about
/// 1 s, so a bus that fails most of the time does not switch the MOSFETs
/// on and off.
pub const GAUGE_RECOVER_CYCLES: u8 = 10;

/// The current-sense chip has not been read for [`GAUGE_FAIL_CYCLES`]
/// cycles (set by `fuel_gauge_task` from its [`GaugeWatch`], read by the BMS
/// task before each pass: `bms_task::BmsProcessor::set_current_sense_failed`).
pub static GAUGE_FAILED: AtomicBool = AtomicBool::new(false);

/// Consecutive failed reads of the current-sense chip (not in C).
///
/// C V1.43l does not notice a failed read (0x080119EC): rt+0x98 keeps its
/// last value, and with it the pack state, the current direction and the
/// MOSFETs. A frozen discharge current holds the state at discharging,
/// where the charge MOSFET is kept on and the charge-side faults are not
/// evaluated, and the discharge direction releases the over-voltage
/// protections every pass: an overcharge until a restart. OpenSeplos counts
/// read cycles (a cycle fails if either register read fails); after
/// [`GAUGE_FAIL_CYCLES`] failed ones the current is lost until
/// [`GAUGE_RECOVER_CYCLES`] good ones in a row. What the BMS task then does
/// (current 0, state idle, failure bit) is `bms_task::BmsProcessor`.
#[derive(Default)]
pub struct GaugeWatch {
    fails: u8,
    goods: u8,
    failed: bool,
}

impl GaugeWatch {
    pub const fn new() -> Self {
        Self { fails: 0, goods: 0, failed: false }
    }

    /// One read cycle; `ok`: both reads succeeded. Returns whether the
    /// current is lost now.
    pub fn cycle(&mut self, ok: bool) -> bool {
        if ok {
            self.fails = 0;
            if self.failed {
                self.goods += 1;
                if self.goods >= GAUGE_RECOVER_CYCLES {
                    self.failed = false;
                    self.goods = 0;
                }
            }
        } else {
            self.goods = 0;
            if !self.failed {
                self.fails += 1;
                if self.fails >= GAUGE_FAIL_CYCLES {
                    self.failed = true;
                    self.fails = 0;
                }
            }
        }
        self.failed
    }

    pub fn failed(&self) -> bool {
        self.failed
    }
}

/// Current-sense chip (INA226-like, I2C 0x40 on PC7/PC8) configuration
/// register 0, written once at start (C 0x0800FD60, from .data 0x20000532).
pub const GAUGE_CONFIG: u16 = 0x0725;

/// Raw gauge reading (register 1) -> pack current in 10 mA, as C
/// 0x080119EC: `(raw - offset) * gain / divisor + zero`, clamped to +-32000;
/// the divisor is the board's ([`crate::board::CURRENT_DIVISOR`]: 5000 on a
/// V11, 10000 on a V10).
/// `offset`/`gain` are the board's calibration
/// (`config::secondary::current_calibration`), `zero` is rt+0x9C (never
/// written in V1.43l: 0). Integer steps as C (32-bit wrapping multiply,
/// division truncating toward zero).
///
/// Then the temperature compensation `comp_ppm` ([`temp_comp_ppm`], 0 =
/// none): the current divided by `1 + comp_ppm / 1e6`, rounded, clamped to
/// +-32000 again.
pub fn calibrate_current(raw: i16, offset: i16, gain: u16, zero: i16, comp_ppm: i32) -> i16 {
    let mut x = (raw as i32 - offset as i32).wrapping_mul(gain as i32) / crate::board::CURRENT_DIVISOR + zero as i32;
    x = x.clamp(-32000, 32000);
    if comp_ppm != 0 {
        let num = x as i64 * 1_000_000;
        let den = 1_000_000 + comp_ppm as i64; // 900000..=1100000
        let half = if num < 0 { -den / 2 } else { den / 2 };
        x = ((num + half) / den).clamp(-32000, 32000) as i32;
    }
    x as i16
}

/// Reference temperature of the compensation: 25 °C, in 0.1 K. A
/// temperature coefficient is given against it, and the board was
/// calibrated near it.
pub const COMP_REFERENCE_K10: u16 = 2981;
/// Largest compensation, ppm (+-10 %): a wrong coefficient cannot do more.
pub const COMP_LIMIT_PPM: i32 = 100_000;

/// Current temperature compensation (OpenSeplos, IMPROVEMENTS.md 23): the
/// shunt and the sense chip drift with temperature, so the current reads
/// `1 + tc * (T - 25 °C)` times too high; [`calibrate_current`] divides it
/// out. Returns that drift in ppm, 0 when the compensation is off:
///
/// - `system`: cfg+0xDC; on with bit7, "Current detector temperature
///   compensation" (off in the factory defaults and on the development pack).
/// - `tc_ppm_per_k`: cfg+0xD2, the coefficient in ppm/K. C reads this field
///   differently (a "correction factor"); C's slope with its default 8 is
///   783 ppm/K.
/// - `power_k10`: the power-board temperature rt+0x56 (0.1 K), the NTC next
///   to the MOSFETs and the shunt.
/// - `ntc_faults`: rt+0x75; no compensation while the power NTC is out of
///   range (bit9), as C.
///
/// Limited to +-[`COMP_LIMIT_PPM`].
pub fn temp_comp_ppm(system: u8, tc_ppm_per_k: u16, power_k10: u16, ntc_faults: u16) -> i32 {
    if system & crate::config::switches::system::CURRENT_TEMP_COMPENSATION == 0
        || ntc_faults & crate::measure::temp_filter::POWER_NTC_FAULT != 0
    {
        return 0;
    }
    let delta_k10 = power_k10 as i32 - COMP_REFERENCE_K10 as i32;
    (tc_ppm_per_k as i32 * delta_k10 / 10).clamp(-COMP_LIMIT_PPM, COMP_LIMIT_PPM)
}

/// Values averaged by [`CurrentFilter`].
const HISTORY_SIZE: usize = 20;

/// C 0x0800C85C: the last 20 calibrated currents (C 0x20001072), oldest
/// first; fewer right after start-up.
pub struct CurrentFilter {
    history: [i16; HISTORY_SIZE],
    count: u8,
}

/// What [`CurrentFilter::update`] gives the runtime struct.
pub struct FilteredCurrent {
    /// rt+0x8B: the mean, 10 mA, truncated.
    pub filtered_current_10ma: i16,
    /// rt+0x85: the mean in A (the 10 mA mean / 100), truncated.
    pub filtered_current_a: i16,
    /// rt+0x02: the mean while charging or discharging (rt+0x60), else 0.
    pub pack_current: i16,
}

impl FilteredCurrent {
    pub const ZERO: Self = Self { filtered_current_10ma: 0, filtered_current_a: 0, pack_current: 0 };
}

impl CurrentFilter {
    pub const fn new() -> Self {
        Self { history: [0; HISTORY_SIZE], count: 0 }
    }

    /// One BMS tick (100 ms): `calibrated_10ma` is rt+0x98, `active` the
    /// pack state charging or discharging.
    pub fn update(&mut self, calibrated_10ma: i16, active: bool) -> FilteredCurrent {
        if (self.count as usize) < HISTORY_SIZE {
            self.history[self.count as usize] = calibrated_10ma;
            self.count += 1;
        } else {
            self.history.copy_within(1.., 0);
            self.history[HISTORY_SIZE - 1] = calibrated_10ma;
        }
        let n = self.count as usize;
        let sum: i32 = self.history[..n].iter().map(|&v| v as i32).sum();
        let mean = (sum / n as i32) as i16;
        FilteredCurrent {
            filtered_current_10ma: mean,
            filtered_current_a: mean / 100,
            pack_current: if active { mean } else { 0 },
        }
    }
}

/// The filtered current (rt+0x8B, 10 mA) beyond which [`CurrentFlow`]
/// counts (0.20 A), and within which it clears (0.15 A).
const FLOW_ON_10MA: i16 = 20;
const FLOW_OFF_10MA: i16 = 15;
/// Ticks beyond [`FLOW_ON_10MA`] before a bit sets (the tenth).
const FLOW_TICKS: u8 = 9;

/// What a debounced threshold does this tick ([`debounce`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Debounced {
    Set,
    Clear,
    Hold,
}

/// C's current debounce (the charge state, the current direction and the
/// current flow, both sides each): while `on`, count up to `limit`, then
/// set (the tick after the limit-th); else the count restarts, and `off`
/// clears. The caller applies it with its own guard.
pub fn debounce(ctr: &mut u8, limit: u8, on: bool, off: bool) -> Debounced {
    if on {
        if *ctr < limit {
            *ctr += 1;
            Debounced::Hold
        } else {
            Debounced::Set
        }
    } else {
        *ctr = 0;
        if off { Debounced::Clear } else { Debounced::Hold }
    }
}

/// rt+0x8D, C 0x0800AAAC (protection batch, after `update_charge_state`):
/// [`current_flow::CHARGING`] after the filtered current was above 0.20 A
/// for 10 ticks, cleared below 0.15 A; [`current_flow::DISCHARGING`] the
/// same below -0.20 A, cleared above -0.15 A. Both cleared while a failure
/// (rt+0x69) is set or the pack is off.
#[derive(Default)]
pub struct CurrentFlow {
    /// C 0x20000004 +5 / +6: ticks beyond the threshold.
    charge: u8,
    discharge: u8,
}

impl CurrentFlow {
    pub const fn new() -> Self {
        Self { charge: 0, discharge: 0 }
    }

    pub fn tick(&mut self, r: &mut crate::alarms::Regs) {
        if r.rt.failure_flags != 0 || r.rt.pack_state & state::SHUTDOWN != 0 {
            self.charge = 0;
            self.discharge = 0;
            r.rt.current_flow.set_bits(current_flow::ANY, false);
            return;
        }
        let i = r.rt.filtered_current_10ma;
        for (ctr, bit, on, off) in [
            (&mut self.charge, current_flow::CHARGING, i > FLOW_ON_10MA, i < FLOW_OFF_10MA),
            (&mut self.discharge, current_flow::DISCHARGING, i < -FLOW_ON_10MA, i > -FLOW_OFF_10MA),
        ] {
            match debounce(ctr, FLOW_TICKS, on, off) {
                Debounced::Set => r.rt.current_flow.set_bits(bit, true),
                Debounced::Clear => r.rt.current_flow.set_bits(bit, false),
                Debounced::Hold => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::status_bits::failure;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    fn flow_run(d: &mut CurrentFlow, rt: &mut BmsRuntimeState, cfg: &BmsConfig, i: i16, n: usize) {
        rt.filtered_current_10ma = i;
        for _ in 0..n {
            d.tick(&mut crate::alarms::Regs { rt: &mut *rt, cfg });
        }
    }

    #[test]
    fn current_flow_like_c() {
        let (mut rt, cfg) = crate::alarms::test_util::structs();
        let mut d = CurrentFlow::new();
        flow_run(&mut d, &mut rt, &cfg, 21, 9);
        assert_eq!(rt.current_flow, 0);
        flow_run(&mut d, &mut rt, &cfg, 21, 1);
        assert_eq!(rt.current_flow, current_flow::CHARGING, "tenth tick");
        flow_run(&mut d, &mut rt, &cfg, 15, 5);
        assert_eq!(rt.current_flow, current_flow::CHARGING, "hysteresis");
        flow_run(&mut d, &mut rt, &cfg, 14, 1);
        assert_eq!(rt.current_flow, 0);
        // -0.20 A is not discharging in C, -0.21 A is.
        flow_run(&mut d, &mut rt, &cfg, -20, 20);
        assert_eq!(rt.current_flow, 0);
        flow_run(&mut d, &mut rt, &cfg, -21, 10);
        assert_eq!(rt.current_flow, current_flow::DISCHARGING);
        // A failure clears both at once.
        rt.failure_flags = failure::AFE;
        flow_run(&mut d, &mut rt, &cfg, -21, 1);
        assert_eq!(rt.current_flow, 0);
    }

    /// Ten failed cycles in a row lose the current; a good one in between
    /// starts the count again; ten good ones in a row bring it back.
    #[test]
    fn gauge_watch_fails_after_ten_and_recovers_after_ten() {
        let mut w = GaugeWatch::new();
        for _ in 0..9 {
            assert!(!w.cycle(false));
        }
        assert!(!w.cycle(true), "a good read resets the count");
        for _ in 0..9 {
            assert!(!w.cycle(false));
        }
        assert!(w.cycle(false), "tenth failure in a row");
        // Mostly failing: stays lost.
        for _ in 0..5 {
            for _ in 0..9 {
                assert!(w.cycle(true));
            }
            assert!(w.cycle(false));
        }
        for _ in 0..9 {
            assert!(w.cycle(true));
        }
        assert!(!w.cycle(true), "tenth good read in a row");
        assert!(!w.failed());
    }

    #[test]
    fn filter_like_c() {
        let mut f = CurrentFilter::new();
        // Fewer than 20 values: the mean of what is there.
        let a = f.update(100, true);
        assert_eq!((a.filtered_current_10ma, a.pack_current), (100, 100));
        let a = f.update(-199, true);
        assert_eq!(a.filtered_current_10ma, -49, "truncated toward zero");
        // Full: the last 20 values only.
        for _ in 0..20 {
            f.update(1234, false);
        }
        let a = f.update(1234, false);
        assert_eq!((a.filtered_current_10ma, a.filtered_current_a), (1234, 12));
        assert_eq!(a.pack_current, 0, "not charging or discharging");
        assert_eq!(f.update(-1234, true).filtered_current_a, (19 * 1234 - 1234) / 20 / 100);
    }

    /// A gain given for a /5000 board, for this build's divisor.
    fn g(gain_5000: u32) -> u16 {
        (gain_5000 * crate::board::CURRENT_DIVISOR as u32 / 5000) as u16
    }

    #[test]
    fn calibration_like_c() {
        // The gains as for a /5000 board; g() scales them to this build's
        // divisor, so the readings are the same on a V10 build.
        // Default calibration: gain 20000 = x4.
        assert_eq!(calibrate_current(500, 0, g(20000), 0, 0), 2000);
        assert_eq!(calibrate_current(-500, 0, g(20000), 0, 0), -2000);
        // Unity gain, offset subtracted first, truncation toward zero.
        assert_eq!(calibrate_current(103, 3, g(5000), 0, 0), 100);
        assert_eq!(calibrate_current(-7, 0, g(4999), 0, 0), -6);
        // Clamp at +-320 A.
        assert_eq!(calibrate_current(10000, 0, g(20000), 0, 0), 32000);
        assert_eq!(calibrate_current(-10000, 0, g(20000), 0, 0), -32000);
    }

    #[test]
    fn temperature_compensation_relative_to_25_c() {
        // Gains as for a /5000 board (g(), see calibration_like_c).
        use crate::config::switches::system::CURRENT_TEMP_COMPENSATION as ON;
        use crate::measure::temp_filter::POWER_NTC_FAULT;
        let k = |c: i32| (2731 + 10 * c) as u16;
        // Off (the switch), at the reference, or with a faulty power NTC: none.
        assert_eq!(temp_comp_ppm(0, 783, k(45), 0), 0);
        assert_eq!(temp_comp_ppm(ON, 783, k(25), 0), 0);
        assert_eq!(temp_comp_ppm(ON, 783, k(45), POWER_NTC_FAULT), 0);
        // 783 ppm/K (C's slope): +20 K reads 1.566 % high, -20 K as much low.
        assert_eq!(temp_comp_ppm(ON, 783, k(45), 0), 15_660);
        assert_eq!(temp_comp_ppm(ON, 783, k(5), 0), -15_660);
        assert_eq!(calibrate_current(2500, 0, g(20000), 0, 15_660), 9846); // 100 A -> 98.46 A
        assert_eq!(calibrate_current(-2500, 0, g(20000), 0, 15_660), -9846);
        assert_eq!(calibrate_current(2500, 0, g(20000), 0, -15_660), 10159);
        // Limited to +-10 %.
        assert_eq!(temp_comp_ppm(ON, 65535, k(60), 0), COMP_LIMIT_PPM);
        assert_eq!(temp_comp_ppm(ON, 65535, k(-30), 0), -COMP_LIMIT_PPM);
        assert_eq!(calibrate_current(8000, 0, g(20000), 0, -COMP_LIMIT_PPM), 32000); // clamped
        // The factory coefficient 8 read as ppm/K: next to nothing.
        assert_eq!(temp_comp_ppm(ON, 8, k(60), 0), 280);
    }
}

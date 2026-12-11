//! The plateau step: capacity from the charge between a full anchor and the
//! graphite stage transition (OpenSeplos; Seplos has nothing like it,
//! `src/IMPROVEMENTS.md` 11, `src/soc/SOH.md`).
//!
//! An LFP/graphite cell discharges on two plateaus, an upper one (~3.32-3.33
//! V at rest) and a lower one (~3.28-3.29 V), with a step between them where
//! the graphite passes its stage 2 -> 1 transition, near 67 % SOC (the OCV
//! table's 600 ‰ 3293 mV -> 700 ‰ 3326 mV). The charge from a full charge
//! to that step (`Q_top`) is set by the cyclable lithium; loss of lithium
//! inventory, the main way these cells fade, shortens it one for one. The
//! charge below the step (`Q_low`) changes with the graphite only, late in
//! life. So capacity = `Q_low` + `Q_top`: `soc::soh` keeps the `Q_top`s,
//! calibrates `Q_low` from the anchor-pair estimates and adds them.
//!
//! The detector ([`StepTracker`]), each SOC pass:
//! 1. **Arms** at the end of a charge with a CV tail: the full anchor's
//!    condition (mean cell at least the EKF's anchor voltage,
//!    [`Input::full_anchor_mv`], while charging below C/20) for
//!    [`TAIL_MIN_MS`], then again at every pass it holds,
//!    so the anchor is where the tail ends; also at the capacity learning's
//!    full anchor (the same condition held 3 min). Not the cells-full latch:
//!    a charge stopped at a cell limit at high current (Seplos stopped at
//!    50-61 A) ends several Ah short of full and has no tail. Not the 3 min
//!    hold alone either: Seplos's charge curve cuts the current within 1-2
//!    min of the tail, and on the development pack's 4 months the hold was
//!    met 6 times where 50 charges tapered below C/20 at the top for 30 s.
//! 2. **Depth**: the charge counted since the anchor, ‰ of the rated
//!    capacity, by its running maximum. Bins of [`BIN_PERMILLE`] from
//!    [`FIRST_BIN_PERMILLE`] on.
//! 3. **A sample** counts in its bin when the pack discharges at
//!    0.01C-0.1C, the current steady (within 25 % + 1 A of its 60 s mean),
//!    no recharge back from the running maximum (3 ‰ at most), learning not
//!    paused (a failure, a protection, a stale AFE, `charge::ccl::
//!    learning_paused`). The value is the EKF's open-circuit voltage of the
//!    mean cell (`SocEkf::rest_ocv_mv`: R0·I, V_rc, hysteresis and the
//!    temperature offset taken off).
//! 4. **A bin** closes when the depth leaves it: its mean, if it holds at
//!    least [`MIN_BIN_MS`] of samples, else empty.
//! 5. **The crossing**: the first closed bin below [`STEP_MV`] right after
//!    one at or above it, with at least 3 non-empty bins among the 8 before
//!    and all of them above; then the next [`CONFIRM_BINS`] non-empty bins
//!    must be below too (else it was a dip, and the search goes on). The depth is
//!    interpolated inside the bin pair.
//! 6. **Aborts** ([`Abort`]): a recharge of more than
//!    [`RECHARGE_PERMILLE`] below the running maximum, the mean cell
//!    temperature outside 15-35 °C, more than 72 h since the anchor, past
//!    [`MAX_DEPTH_PERMILLE`] without a crossing. A restart ends a run (it
//!    lasts hours; nothing saved).
//! 7. **The result** ([`Done`]): `Q_top` (‰ of rated), the run's mean
//!    temperature (anchor to crossing) and mean discharge current (the
//!    samples). `soc::soh` corrects it to 25 °C ([`corrected`]).
//!
//! Development pack (290 Ah, 4 months of Home Assistant history): 9 runs
//! completed of 44 started (35 recharged before the step), `Q_top` at
//! 25 °C median 101.2 Ah, sd 3.0 Ah (`src/soc/SOH.md`). The crossing does
//! not depend on the sampling (1 Hz to every 30 s) or the resolution
//! (0.6-5 mV): the noise is the load, not the ADC. It moves ~1.2 Ah per mV
//! of threshold, so the threshold is a constant, never learned per pack.
//! The charge side (the step crossed going up) is left out: rarely clean
//! with solar charging.

/// The step threshold on the open-circuit voltage, mV. The EKF's
/// open-circuit voltage of the development pack's discharges sits at
/// 3326-3333 mV on the upper plateau and 3293-3298 mV on the lower one;
/// the OCV table's step middle (650 ‰) is 3311. Fixed from `cargo
/// soc-replay --step-mv` over 3298-3314 mV on the pack's 4 months: 3305
/// kept the most results (9) without an outlier (sd of `Q_top` at 25 °C
/// 3.0 Ah of 290); at 3311 and 3314 a run at 0.04C and 16 °C gave 77-78 Ah
/// (90.8 here): what polarization remains lowers both plateaus, and a
/// threshold near the upper one cuts the step early (`src/soc/SOH.md`).
pub const STEP_MV: i16 = 3305;
/// The CV tail before a run arms (ms): the full anchor's condition held
/// this long; a current that only passes through C/20 on its way down from
/// a cell-limit stop does not.
pub const TAIL_MIN_MS: u32 = 30_000;
/// Bin width and the first bin's start, ‰ of rated.
pub const BIN_PERMILLE: i32 = 10;
pub const FIRST_BIN_PERMILLE: i32 = 150;
/// No crossing by this depth: the run ends (‰ of rated).
pub const MAX_DEPTH_PERMILLE: i32 = 600;
/// A recharge this far below the running maximum ends the run (‰): the
/// hysteresis moves the step.
pub const RECHARGE_PERMILLE: i32 = 10;
/// Samples taken this far below the running maximum do not count (‰).
const CLEAN_PERMILLE: i32 = 3;
/// A bin needs this much sample time (ms).
pub const MIN_BIN_MS: u32 = 60_000;
/// A run lasts at most this long (ms).
pub const MAX_RUN_MS: u32 = 72 * 3_600_000;
/// The mean cell temperature window (0.1 °C).
pub const TEMP_MIN_01C: i16 = 150;
pub const TEMP_MAX_01C: i16 = 350;
/// The temperature correction to 25 °C, ‰ of rated per °C: `Q_top` rose
/// 0.5-0.65 Ah per °C over 14 events at 16-26 °C on the development pack
/// (confounded with the night load; `src/soc/SOH.md`).
pub const K_T_PERMILLE_PER_C: i32 = 2;
/// Non-empty bins below the threshold after a crossing that confirm it.
pub const CONFIRM_BINS: u8 = 2;
/// The steady-current mean's time constant (ms).
const EMA_TAU_MS: f32 = 60_000.0;
/// Closed bins kept: the 8 before a crossing, the pair, room to confirm.
const BINS: usize = 12;
const EMPTY: i16 = i16::MIN;

/// Why a run ended without a result (Modbus 0xA0CD..0xA0D0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Abort {
    Recharge = 0,
    Temperature = 1,
    Timeout = 2,
    NoCrossing = 3,
}

/// A run's result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Done {
    /// The charge from the full anchor to the crossing, ‰ of rated.
    pub q_top: u16,
    /// The mean cell temperature from the anchor to the crossing, 0.1 °C.
    pub temp_01c: i16,
    /// The mean discharge current of the samples, 0.1 A (positive).
    pub current_da: u16,
}

/// What a pass gave.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Done(Done),
    Aborted(Abort),
}

/// `Q_top` (‰) at a run's mean temperature (0.1 °C), corrected to 25 °C.
pub fn corrected(q_top: u16, temp_01c: i16) -> u16 {
    (q_top as i32 + K_T_PERMILLE_PER_C * (250 - temp_01c as i32) / 10).clamp(0, u16::MAX as i32) as u16
}

/// Where a run stands (Modbus 0xA0D1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Idle = 0,
    /// Armed, not yet at the first bin.
    Armed = 1,
    Binning = 2,
    /// A crossing found, waiting for the next two bins.
    Confirming = 3,
}

/// One pass's inputs.
#[derive(Clone, Copy, Debug)]
pub struct Input {
    /// The capacity learning took a full anchor in this pass.
    pub full_anchor: bool,
    /// The mean cell voltage (mV), for the tail.
    pub cell_mv: i16,
    /// The full anchor's voltage (mV, the EKF's
    /// `BatteryParams::full_anchor_mv`): the tail is at or above it.
    pub full_anchor_mv: i16,
    /// The capacity learning's charge counter, µAh.
    pub charge_uah: i64,
    /// The measured current (mA, + = charge).
    pub current_ma: i32,
    /// The mean cell's open-circuit voltage (mV, `SocEkf::rest_ocv_mv`).
    pub ocv_mv: i16,
    /// The mean cell temperature, 0.1 °C.
    pub temp_01c: i16,
    pub dt_ms: i32,
    /// No samples now (`charge::ccl::learning_paused`, a stale AFE).
    pub paused: bool,
    /// The rated capacity, mAh.
    pub nominal_mah: i32,
}

/// The detector (see the module docs). RAM only.
#[derive(Clone, Copy, Debug)]
pub struct StepTracker {
    /// The threshold (mV): [`STEP_MV`]; a replay may try others.
    pub step_mv: i16,
    pub phase: Phase,
    anchor_uah: i64,
    /// The running maximum depth (‰ of rated) and the run's time (ms).
    max_depth: i32,
    run_ms: u32,
    /// The open bin's index (from [`FIRST_BIN_PERMILLE`]): its samples'
    /// sum of (mV - 3000), count, time.
    bin: i32,
    sum: u32,
    n: u32,
    ms: u32,
    /// Closed bins' means, newest first ([`EMPTY`]: too few samples).
    bins: [i16; BINS],
    /// The steady-current filter (mA).
    ema_ma: f32,
    /// Temperature x time (0.1 °C·s) and time (s) since the anchor; the
    /// samples' current sum (mA) and count.
    temp_sum: i64,
    temp_ms: u32,
    i_sum: i64,
    i_n: u32,
    /// The crossing waiting for confirmation, and the non-empty bins below
    /// the threshold since.
    candidate: Option<Done>,
    confirmed: u8,
    /// Time in the tail of the charge now (ms).
    tail_ms: u32,
    /// Runs since the start: started (reached the first bin), completed,
    /// aborted by [`Abort`]. A run that ends before its first bin (a
    /// recharge after a short discharge, the daily case) is not counted.
    pub started: u16,
    pub completed: u16,
    pub aborted: [u16; 4],
}

impl StepTracker {
    pub const fn new() -> Self {
        Self {
            step_mv: STEP_MV,
            phase: Phase::Idle,
            anchor_uah: 0,
            max_depth: 0,
            run_ms: 0,
            bin: 0,
            sum: 0,
            n: 0,
            ms: 0,
            bins: [EMPTY; BINS],
            ema_ma: 0.0,
            temp_sum: 0,
            temp_ms: 0,
            i_sum: 0,
            i_n: 0,
            candidate: None,
            confirmed: 0,
            tail_ms: 0,
            started: 0,
            completed: 0,
            aborted: [0; 4],
        }
    }

    /// The closed bins' means, newest first (mV, `i16::MIN` empty; a
    /// replay's diagnostics).
    pub fn bins(&self) -> [i16; BINS] {
        self.bins
    }

    /// The running maximum depth of the run now, ‰ (0 idle).
    pub fn depth(&self) -> i32 {
        if self.phase == Phase::Idle { 0 } else { self.max_depth }
    }

    /// The run ends: an abort counts once it started (its first bin).
    fn end(&mut self, why: Abort) -> Option<Event> {
        let started = matches!(self.phase, Phase::Binning | Phase::Confirming);
        self.phase = Phase::Idle;
        started.then(|| {
            self.aborted[why as usize] = self.aborted[why as usize].saturating_add(1);
            Event::Aborted(why)
        })
    }

    /// One pass (see the module docs): a result or an abort when a run ends.
    pub fn update(&mut self, i: &Input) -> Option<Event> {
        let nominal = i.nominal_mah.max(1) as i64;
        let dt = i.dt_ms.max(0) as u32;
        let cur = i.current_ma as i64;
        if i.cell_mv >= i.full_anchor_mv && cur > 0 && cur * 20 < nominal {
            self.tail_ms = self.tail_ms.saturating_add(dt);
        } else if cur * 100 <= -nominal || cur * 20 >= nominal {
            // A discharge or a bulk charge: the tail is over.
            self.tail_ms = 0;
        }
        let warm = (TEMP_MIN_01C..=TEMP_MAX_01C).contains(&i.temp_01c);
        if i.full_anchor || self.tail_ms >= TAIL_MIN_MS && cur > 0 && i.cell_mv >= i.full_anchor_mv {
            // A new anchor (one in the same tail moves it); a run that
            // started ends. Outside the temperature window none arms.
            let ev = if self.max_depth >= RECHARGE_PERMILLE { self.end(Abort::Recharge) } else { None };
            let (started, completed, aborted, step_mv, tail_ms) = (self.started, self.completed, self.aborted, self.step_mv, self.tail_ms);
            *self = Self { started, completed, aborted, step_mv, tail_ms, ..Self::new() };
            if warm {
                self.phase = Phase::Armed;
                self.anchor_uah = i.charge_uah;
                self.ema_ma = i.current_ma as f32;
            }
            return ev;
        }
        if self.phase == Phase::Idle {
            return None;
        }
        self.run_ms = self.run_ms.saturating_add(dt);
        if !warm {
            return self.end(Abort::Temperature);
        }
        if self.run_ms > MAX_RUN_MS {
            return self.end(Abort::Timeout);
        }
        let depth = ((self.anchor_uah - i.charge_uah) / nominal) as i32;
        if depth < self.max_depth - RECHARGE_PERMILLE {
            return self.end(Abort::Recharge);
        }
        self.max_depth = self.max_depth.max(depth);
        if self.max_depth > MAX_DEPTH_PERMILLE {
            return self.end(Abort::NoCrossing);
        }
        if self.candidate.is_none() {
            self.temp_sum += i.temp_01c as i64 * dt as i64;
            self.temp_ms = self.temp_ms.saturating_add(dt);
        }
        let tau = EMA_TAU_MS;
        self.ema_ma += (i.current_ma as f32 - self.ema_ma) * dt as f32 / (tau + dt as f32);
        if self.max_depth < FIRST_BIN_PERMILLE {
            return None;
        }
        let bin = (self.max_depth - FIRST_BIN_PERMILLE) / BIN_PERMILLE;
        let mut ev = None;
        if self.phase == Phase::Armed {
            self.phase = Phase::Binning;
            self.started = self.started.saturating_add(1);
            self.bin = bin;
        }
        while self.bin < bin && ev.is_none() {
            ev = self.close();
        }
        if ev.is_some() || self.phase == Phase::Idle {
            return ev;
        }
        self.bin = bin;
        // A sample: discharging at 0.01C-0.1C, steady, clean, not paused.
        let steady = (i.current_ma as f32 - self.ema_ma).abs() <= 0.25 * self.ema_ma.abs() + 1000.0;
        if !i.paused && steady && depth >= self.max_depth - CLEAN_PERMILLE && -cur * 100 >= nominal && -cur * 10 <= nominal {
            self.sum += (i.ocv_mv as i32 - 3000).clamp(0, 2000) as u32;
            self.n += 1;
            self.ms = self.ms.saturating_add(dt);
            if self.candidate.is_none() {
                self.i_sum -= cur;
                self.i_n += 1;
            }
        }
        None
    }

    /// The open bin closes: its mean into the ring, then the crossing.
    fn close(&mut self) -> Option<Event> {
        let mean = if self.ms >= MIN_BIN_MS && self.n > 0 { (3000 + self.sum / self.n) as i16 } else { EMPTY };
        let b = self.bin;
        self.bin += 1;
        (self.sum, self.n, self.ms) = (0, 0, 0);
        self.bins.copy_within(0..BINS - 1, 1);
        self.bins[0] = mean;
        if mean == EMPTY {
            return None;
        }
        let th = self.step_mv;
        if let Some(c) = self.candidate {
            if mean < th {
                self.confirmed += 1;
                if self.confirmed >= CONFIRM_BINS {
                    self.completed = self.completed.saturating_add(1);
                    self.phase = Phase::Idle;
                    return Some(Event::Done(c));
                }
                return None;
            }
            // Back above: a dip, not the step.
            self.candidate = None;
            self.phase = Phase::Binning;
            return None;
        }
        let (m0, m1) = (self.bins[0], self.bins[1]);
        if !(m0 < th && m1 != EMPTY && m1 >= th) {
            return None;
        }
        let before = &self.bins[1..9];
        let above = before.iter().filter(|&&v| v != EMPTY).count();
        if above < 3 || before.iter().any(|&v| v != EMPTY && v < th) {
            return None;
        }
        // Between the centres of bins b - 1 and b.
        let c1 = FIRST_BIN_PERMILLE as f32 + ((b - 1) * BIN_PERMILLE) as f32 + BIN_PERMILLE as f32 / 2.0;
        let q = c1 + BIN_PERMILLE as f32 * (m1 - th) as f32 / (m1 - m0) as f32;
        let t_mean = if self.temp_ms > 0 { (self.temp_sum / self.temp_ms as i64) as i16 } else { 250 };
        let i_mean = if self.i_n > 0 { (self.i_sum / self.i_n as i64 / 100) as u16 } else { 0 };
        self.candidate = Some(Done { q_top: (q + 0.5) as u16, temp_01c: t_mean, current_da: i_mean });
        self.confirmed = 0;
        self.phase = Phase::Confirming;
        None
    }
}

impl Default for StepTracker {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::ekf::ocv_from_soc_permille;

    const NOM: i32 = 290_000;

    /// A discharge from full at `amps` (A, positive), the OCV from the
    /// table with the step put at `step_permille` of depth (where the
    /// table crosses [`STEP_MV`] moved there), plus `noise` (mV, a fixed pattern) and load
    /// steps of `+-step_a` every `every_s` seconds lasting 20 s; 1 s
    /// passes; temperature `temp`. Runs until an event or `max_s`.
    struct Run {
        amps: f32,
        step_permille: i32,
        noise: i16,
        step_a: f32,
        every_s: u32,
        temp: i16,
        quant: i16,
        max_s: u32,
    }

    impl Run {
        const DEFAULT: Run = Run { amps: 12.0, step_permille: 330, noise: 0, step_a: 0.0, every_s: 0, temp: 250, quant: 1, max_s: 200_000 };

        fn ocv_at(&self, depth_permille: f32) -> i16 {
            // The table shifted so that it crosses STEP_MV at the step's depth.
            let at = crate::soc::ekf::ocv_to_soc_permille(STEP_MV) as f32;
            let soc = at + (self.step_permille as f32 - depth_permille);
            ocv_from_soc_permille(soc.clamp(0.0, 1000.0) as i16)
        }

        fn go(&self, t: &mut StepTracker) -> (Option<Event>, f32) {
            let mut q_uah: i64 = 1_000_000_000;
            let base = Input {
                full_anchor: true,
                cell_mv: 3500,
                charge_uah: q_uah,
                current_ma: 3000,
                ocv_mv: 3400,
                full_anchor_mv: crate::soc::ekf::FULL_ANCHOR_DEFAULT_MV,
                temp_01c: self.temp,
                dt_ms: 1000,
                paused: false,
                nominal_mah: NOM,
            };
            assert_eq!(t.update(&base), None);
            for s in 0..self.max_s {
                let mut a = self.amps;
                if self.every_s > 0 && s % self.every_s < 20 {
                    a += if (s / self.every_s) % 2 == 0 { self.step_a } else { -self.step_a };
                }
                let ma = -(a * 1000.0) as i32;
                q_uah += ma as i64 * 1000 / 3600;
                let depth = (1_000_000_000 - q_uah) as f32 / NOM as f32;
                let n = if self.noise == 0 { 0 } else { [0, 1, -1, 2, -2, 1, 0, -1][s as usize % 8] * self.noise / 2 };
                let v = (self.ocv_at(depth) + n) / self.quant * self.quant;
                let i = Input { full_anchor: false, cell_mv: v, charge_uah: q_uah, current_ma: ma, ocv_mv: v, ..base };
                if let Some(e) = t.update(&i) {
                    return (Some(e), depth);
                }
            }
            (None, 0.0)
        }
    }

    fn q_of(e: Option<Event>) -> i32 {
        match e {
            Some(Event::Done(d)) => d.q_top as i32,
            e => panic!("{e:?}"),
        }
    }

    /// The crossing within 10 ‰ of where the step was put, at several
    /// depths, currents and resolutions.
    #[test]
    fn finds_the_step() {
        for (step, amps, quant) in [(330, 12.0, 1), (280, 5.0, 1), (400, 25.0, 1), (330, 12.0, 5), (250, 3.5, 1)] {
            let mut t = StepTracker::new();
            let r = Run { step_permille: step, amps, quant, ..Run::DEFAULT };
            let (e, _) = r.go(&mut t);
            let q = q_of(e);
            assert!((q - step).abs() <= 10, "step {step} at {amps} A, {quant} mV: {q}");
            assert_eq!((t.started, t.completed, t.phase), (1, 1, Phase::Idle));
        }
    }

    /// Noise and load steps of +-60 A: the steps' samples are not steady
    /// and do not count; the crossing holds.
    #[test]
    fn load_steps_and_noise() {
        let mut t = StepTracker::new();
        let r = Run { noise: 4, step_a: 60.0, every_s: 300, ..Run::DEFAULT };
        let q = q_of(r.go(&mut t).0);
        assert!((q - 330).abs() <= 10, "{q}");
        // Mostly unsteady (a step every 30 s): empty bins, still found or
        // given up, never a wrong value.
        let mut t = StepTracker::new();
        let r = Run { noise: 4, step_a: 60.0, every_s: 30, ..Run::DEFAULT };
        if let (Some(Event::Done(d)), _) = r.go(&mut t) {
            assert!((d.q_top as i32 - 330).abs() <= 10, "{d:?}");
        }
    }

    /// Too fast (above 0.1C) or too slow (below 0.01C): no samples, no
    /// crossing; the run ends at 600 ‰, or after 72 h.
    #[test]
    fn current_window() {
        let mut t = StepTracker::new();
        let (e, d) = Run { amps: 35.0, ..Run::DEFAULT }.go(&mut t);
        assert_eq!(e, Some(Event::Aborted(Abort::NoCrossing)));
        assert!(d > 600.0);
        let mut t = StepTracker::new();
        let (e, d) = Run { amps: 2.0, max_s: 300_000, ..Run::DEFAULT }.go(&mut t);
        assert_eq!(e, Some(Event::Aborted(Abort::Timeout)));
        assert!((490.0..500.0).contains(&d), "{d}");
        assert_eq!(t.aborted, [0, 0, 1, 0]);
    }

    /// The temperature window, a recharge, a new anchor.
    #[test]
    fn aborts() {
        // Too cold or too hot at the anchor: nothing arms.
        for temp in [140, 360] {
            let mut t = StepTracker::new();
            assert_eq!(Run { temp, max_s: 50_000, ..Run::DEFAULT }.go(&mut t).0, None);
            assert_eq!((t.phase, t.started), (Phase::Idle, 0));
        }
        // A recharge of 3 Ah (> 10 ‰) halfway.
        let mut t = StepTracker::new();
        let mut q: i64 = 0;
        let inp = |q: i64, ma: i32, full: bool| Input {
            full_anchor: full,
            cell_mv: 3320,
            charge_uah: q,
            current_ma: ma,
            ocv_mv: 3320,
            full_anchor_mv: crate::soc::ekf::FULL_ANCHOR_DEFAULT_MV,
            temp_01c: 250,
            dt_ms: 1000,
            paused: false,
            nominal_mah: NOM,
        };
        t.update(&inp(q, 3000, true));
        for _ in 0..3600 * 6 {
            q -= 12_000_000 / 3600;
            assert_eq!(t.update(&inp(q, -12_000, false)), None);
        }
        assert_eq!(t.phase, Phase::Binning);
        let mut ev = None;
        for _ in 0..3600 {
            q += 4_000_000 / 3600;
            ev = ev.or(t.update(&inp(q, 4000, false)));
        }
        assert_eq!(ev, Some(Event::Aborted(Abort::Recharge)));
        // The temperature leaving the window in a started run.
        let mut t = StepTracker::new();
        t.update(&inp(0, 3000, true));
        let mut q = 0;
        for _ in 0..3600 * 6 {
            q -= 12_000_000 / 3600;
            t.update(&inp(q, -12_000, false));
        }
        let cold = Input { temp_01c: 149, ..inp(q, -12_000, false) };
        assert_eq!(t.update(&cold), Some(Event::Aborted(Abort::Temperature)));
        assert_eq!((t.started, t.aborted), (1, [0, 1, 0, 0]));
        // A new anchor right after the last (no discharge): no abort.
        let mut t = StepTracker::new();
        t.update(&inp(0, 3000, true));
        t.update(&inp(-1000, -1000, false));
        assert_eq!(t.update(&inp(0, 3000, true)), None);
        assert_eq!((t.started, t.aborted), (0, [0; 4]), "the anchor moves, no new run");
        // ... but one after a discharge past the first bin ends that run.
        for k in 1..3600 {
            t.update(&inp(-k * 20_000, -36_000, false));
        }
        assert_eq!(t.update(&inp(0, 3000, true)), Some(Event::Aborted(Abort::Recharge)));
        assert_eq!(t.phase, Phase::Armed);
    }

    /// A dip below the threshold that comes back is not the step.
    #[test]
    fn a_dip_is_not_the_step() {
        let mut t = StepTracker::new();
        let mut q: i64 = 0;
        let inp = |q: i64, v: i16, full: bool| Input {
            full_anchor: full,
            cell_mv: v,
            charge_uah: q,
            current_ma: if full { 3000 } else { -12_000 },
            ocv_mv: v,
            full_anchor_mv: crate::soc::ekf::FULL_ANCHOR_DEFAULT_MV,
            temp_01c: 200,
            dt_ms: 1000,
            paused: false,
            nominal_mah: NOM,
        };
        t.update(&inp(q, 3400, true));
        let mut got = None;
        for _ in 0..3600 * 20 {
            q -= 12_000_000 / 3600;
            let depth = -q / NOM as i64;
            // Above to 200 ‰, a dip of one bin, above again to 330, below.
            let v = if (200..210).contains(&depth) || depth >= 330 { 3290 } else { 3325 };
            if let Some(e) = t.update(&inp(q, v, false)) {
                got = Some(e);
                break;
            }
        }
        let Some(Event::Done(d)) = got else { panic!("{got:?}") };
        assert!((d.q_top as i32 - 330).abs() <= 6, "{d:?}");
        assert_eq!(d.temp_01c, 200);
        assert_eq!(d.current_da, 120);
    }

    /// The tail arms (30 s at the top below C/20), and keeps moving the
    /// anchor while it lasts; a current that passes C/20 on its way down
    /// from a cell-limit stop (a few seconds) does not.
    #[test]
    fn the_tail_arms() {
        let inp = |q: i64, v: i16, ma: i32| Input {
            full_anchor: false,
            cell_mv: v,
            charge_uah: q,
            current_ma: ma,
            ocv_mv: 3330,
            full_anchor_mv: crate::soc::ekf::FULL_ANCHOR_DEFAULT_MV,
            temp_01c: 250,
            dt_ms: 1000,
            paused: false,
            nominal_mah: NOM,
        };
        let mut t = StepTracker::new();
        // Bulk at 60 A to the top, cut to 0 within 5 s: no tail.
        for k in 0..100 {
            t.update(&inp(k * 16_667, 3460, 60_000));
        }
        for ma in [40_000, 20_000, 10_000, 5_000, 0] {
            t.update(&inp(1_700_000, 3460, ma));
        }
        assert_eq!((t.phase, t.started), (Phase::Idle, 0));
        // (A discharge ends what little tail there was.)
        t.update(&inp(1_700_000, 3400, -5_000));
        // A tail: 10 A for 2 min, armed after 30 s, the anchor at its end.
        let mut q = 0;
        for k in 0..120 {
            q += 2778;
            t.update(&inp(q, 3480, 10_000));
            assert_eq!(t.phase == Phase::Armed, k >= 29, "{k}");
        }
        assert_eq!((t.started, t.anchor_uah), (0, q), "a run starts at its first bin");
        // Rest, then the discharge: the tail is over, depth from its end.
        t.update(&inp(q, 3400, 0));
        t.update(&inp(q - 2_900_000, 3330, -12_000));
        assert_eq!((t.phase, t.depth(), t.tail_ms), (Phase::Armed, 10, 0));
    }

    #[test]
    fn temperature_correction() {
        assert_eq!(corrected(330, 250), 330);
        assert_eq!(corrected(330, 150), 350);
        assert_eq!(corrected(330, 300), 320);
    }
}

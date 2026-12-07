//! State of health from the measured capacity, and the cycle count
//! (OpenSeplos; both replace C's linear model, `cycles_and_soh` 0x0800D448,
//! `src/IMPROVEMENTS.md` 11).
//!
//! C counts cycles = 1.25 x discharged Ah / rated Ah and reports SOH = 100
//! % - 0.1 % per 10 of those cycles, a count of the discharge only.
//! OpenSeplos counts equivalent full cycles ([`equivalent_cycles`]: the
//! cycle count it reports, and the cycle model's input) and reports what
//! the pack holds:
//!
//! **SOH = the measured capacity / the rated capacity** (cfg+0xB0), where
//! the measured capacity comes from the plateau step (below) or the median
//! of the last [`RING`] qualified capacity estimates:
//!
//! - **An estimate** is one the capacity learning takes (`soc::capacity`:
//!   the charge counted between two SOC anchors at least 30 % apart, a full
//!   charge or a 30 min rest low on the OCV curve, within 50-110 % of rated).
//!   The raw estimate, not the moving average the EKF runs on.
//! - **Qualified**: the pack's mean cell temperature stayed within
//!   [`MIN_TEMP_01C`]..=[`MAX_TEMP_01C`] over the whole span between the two
//!   anchors. In the cold an LFP cell measures low: its resistance rises
//!   (roughly doubling from 25 to 5 °C), so the full anchor's tail current
//!   comes at a lower true SOC, and it relaxes slower, so a 30 min rest
//!   leaves more polarization in the rest voltage that sets the low anchor.
//!   Datasheet capacity at 0.2-0.5 C for the prismatic LFP cells these packs
//!   use (EVE LF280K/LF304, CATL, CALB class) is about 100 % at 25 °C, 97-99
//!   % at 15 °C, 93-95 % at 10 °C and 85-90 % at 0 °C. 15 °C keeps that bias
//!   within the estimates' own scatter (a few %); below it the bias grows
//!   faster than the scatter. Excluding beats normalising: a correction
//!   curve would be fitted to one cell type, and a cold estimate taken
//!   anyway makes the SOH dip every winter and come back in spring. A pack
//!   that sits below 15 °C (an unheated room in winter) keeps the SOH it has
//!   until it is warm again; aging is slow enough for that. Above 45 °C the
//!   pack is outside its normal range: no estimate either. The temperature
//!   is tracked since the anchor; across a restart, from the start (the
//!   anchor is restored only after a deliberate restart of at most 1 h,
//!   `soc::learn`).
//! - **Robust**: the median of the last [`RING`] qualified estimates (up to
//!   three bad ones change nothing), once there are [`MIN_QUALIFIED`],
//!   weighted by span (below).
//! - **Bounded rate**: the SOH reported moves toward that median at most
//!   [`DOWN_PER_30D`] ‰ down or [`UP_PER_30D`] ‰ up per 30 days, by the RTC
//!   (real LFP fade is 1-4 % a year: 2 % a month is ample to follow it and
//!   small against a run of bad estimates; up is allowed, slower, since a
//!   low early median must be able to recover). Time not spent moving is
//!   not saved up beyond [`MAX_BUDGET_SECS`], so no step is larger than a
//!   week's worth. Without a clock it does not move.
//! - **Band**: [`MIN_SOH`]..=[`MAX_SOH`]: a pack does not report more than
//!   100 % (new cells often hold 2-5 % over rated; the capacity register
//!   shows that), and below 50 % an estimate is not one (`soc::capacity`'s
//!   bounds).
//! - **The switch**: with fewer than [`MIN_QUALIFIED`] qualified estimates
//!   and fewer than [`MIN_TOP`] step results (a new pack, a pack that
//!   rarely rests low, a cold one) the SOH comes from the **model**
//!   ([`model`]): the **cycle model** ([`cycle_model`]): equivalent full cycles
//!   ([`equivalent_cycles`], the cycle count reported) and a
//!   generic LFP fade of 20 % in [`FADE_CYCLES`] cycles, linear. 3000 is the
//!   low end of the cycle ratings these cells carry (3000-6000 cycles to 80
//!   % at 25 °C, 0.5 C, full depth): no knee (it comes below 80 %, past the
//!   model's working range); less the calendar term (below). Not C's model: it counts a cycle per 80 % of
//!   rated discharged (factor 1.25), and 0.1 % per 10 such cycles is 20 %
//!   in 1600 full cycles, below any datasheet. Once there is a target (below),
//!   the measured SOH starts at it (it is the better value; the model's
//!   error would take months to walk off at the bounded rate) and is rate
//!   limited from then on. 0xA052 says which is in use.
//!
//! **More estimates: the plateau step** (`soc::step`, `src/soc/SOH.md`):
//! the charge from a full anchor to the graphite stage-transition step on
//! the next discharge, `Q_top` (corrected to 25 °C, [`Features::top`], the
//! last [`TOP_RING`]); the charge below the step, `Q_low`, from the anchor
//! estimates: one spanning at least [`CAL_MIN_SPAN`] gives `Q_low` = its
//! capacity less the median `Q_top` ([`Features::low`], the last
//! [`LOW_RING`]). Before the first such estimate a **prior**: the capacity
//! in force when the third `Q_top` came (the anchors' median, else the
//! measured SOH, else the model) less the median `Q_top`, taken once, so
//! the step-based capacity starts where the SOH stands and then follows
//! `Q_top`. **The target** the measured SOH moves toward: with 3 `Q_top`s
//! and a `Q_low`, `Q_low` + the median `Q_top` ([`Source::Step`]); else
//! with 3 qualified estimates, their median ([`Source::Measured`]); else
//! nothing (the model). On the development pack's 4 months the step gave 9
//! results (robust spread 0.6 % of rated at 25 °C), the anchors 4.
//!
//! **The anchors' median is weighted** by the square of each estimate's
//! SOC span (the weight of a total-least-squares fit when the SOC error
//! dominates, Plett 2011): a 90 % span counts 9 times a 30 % one.
//!
//! **The model** (fewer estimates than that): the cycle model's loss and
//! a calendar term (`soc::aging`: √ of a temperature- and SOC-weighted
//! age), 100 % less both, within the band.
//!
//! **Confidence** ([`Soh::confidence`], Modbus 0xA0DD): bits 0-1 the level
//! (0 the model; 1 measured but stale or scattered; 2 measured, recent and
//! consistent; 3 both sources within 3 %), bit 4 the sources more than 5 %
//! apart, bit 5 no step result in 90 days, bit 6 the resistance growth at
//! 130 % or more, bit 7 a cell's resistance rising, bit 8 the features
//! record not restored at this start.
//!
//! **What it feeds**: the SOH only (rt+0x0C: Modbus 0x1006 and the system
//! block, CAN 0x355, the display, BLE, the bank's status and aggregate).
//! Nothing in the protection, the charge limits or the SOC uses it; the
//! capacity the EKF counts with stays the capacity learning's moving
//! average (`soc::capacity`). The cycle count (rt+0x0E, 0x1007) is the
//! equivalent full cycles, written by the SOC task with the SOH.
//!
//! **The record** ([`Soh`], [`RECORD_LEN`] bytes, two copies at
//! [`COPY_ADDRS`], `storage::copies`): read once at start-up (`main`, so
//! the first SOH sent is already the right one), written when a qualified
//! estimate goes in or the measured SOH moves. A pack without one (the
//! first start of this build, a new pack) starts with no estimates: the
//! cycle model until three qualified ones; earlier estimates were never
//! checked for temperature and are not taken over. A record for another
//! rated capacity (cfg+0xB0 changed: another pack, or the setting fixed) is
//! not used either.
//!
//! **The features record** ([`Features`], [`F_LEN`] bytes in two pieces,
//! two copies at [`F_COPY_ADDRS`]): the `Q_top`s and `Q_low`s, the prior,
//! the anchors' spans, the step counts and the last result, the calendar
//! clock, the resistance baselines (`soc::aging`). Written when one of
//! them changes (the calendar once a day). A pack without it (an update
//! from a build before it) keeps its v1 record's measured SOH and starts
//! the features empty; the anchors kept there count with the smallest span.

use crate::outputs::balance_learn::T_BANDS;
use crate::shared::Shared;
use crate::soc::aging::{self, Calendar, GrowthReport};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8};

/// Qualified estimates kept for the median.
pub const RING: usize = 7;
/// Qualified estimates needed before the SOH is the measured one.
pub const MIN_QUALIFIED: u8 = 3;
/// The temperature window over an estimate's whole span, 0.1 °C.
pub const MIN_TEMP_01C: i16 = 150;
pub const MAX_TEMP_01C: i16 = 450;
/// The SOH reported stays within these, ‰.
pub const MIN_SOH: u16 = 500;
pub const MAX_SOH: u16 = 1000;
/// The most the measured SOH moves per 30 days, ‰: down, up.
pub const DOWN_PER_30D: u32 = 20;
pub const UP_PER_30D: u32 = 10;
const MONTH_SECS: u32 = 30 * 86_400;
/// Time not spent moving counts at most this much (s).
pub const MAX_BUDGET_SECS: u32 = 7 * 86_400;
/// The cycle model: 20 % lost in this many equivalent full cycles.
pub const FADE_CYCLES: u32 = 3000;

/// `Q_top`s kept (‰ of rated, corrected to 25 °C), and needed for the
/// step-based capacity.
pub const TOP_RING: usize = 7;
pub const MIN_TOP: u8 = 3;
/// `Q_low` calibrations kept.
pub const LOW_RING: usize = 5;
/// An anchor estimate calibrates `Q_low` when its SOC span is at least
/// this (‰).
pub const CAL_MIN_SPAN: i16 = 500;
/// `Q_low` believed within this (‰ of rated; the step sits near 67 %).
pub const Q_LOW_RANGE: (u16, u16) = (400, 900);
/// The two sources agree within this (confidence level 3) and disagree
/// beyond that (bit 4), ‰ of rated.
pub const AGREE_PERMILLE: u16 = 30;
pub const DISAGREE_PERMILLE: u16 = 50;
/// A ring's spread (half the interquartile range) above this is
/// scattered, ‰ of rated.
pub const SPREAD_PERMILLE: u16 = 30;
/// The last estimate of the source in use older than this: stale.
pub const STALE_SECS: u32 = 180 * 86_400;
/// No step result for this long: confidence bit 5.
pub const NO_STEP_SECS: u32 = 90 * 86_400;
/// The smallest span an estimate can have (%): the weight of one stored
/// before the spans were kept.
const MIN_SPAN_PCT: u8 = 30;

/// The cycle count's ceiling, as C's (0x0800D448).
pub const MAX_CYCLES: u16 = 65_000;

/// **The cycle count** OpenSeplos reports everywhere (rt+0x0E: Modbus
/// 0x1007 "Cycle times", the system block 0x2000/0x2100, the display and
/// BLE, which read those) and the cycle model's input: equivalent full
/// cycles, discharged Ah / rated Ah, whole cycles completed (rounded down),
/// at most [`MAX_CYCLES`]. `total_10ah`: C's total-discharge counter
/// (rt+0x08, 10 Ah, `soc::discharge_counter`); `rated_ah100`: cfg+0xB0.
/// No rated capacity: 0.
///
/// Deliberately not Seplos's count (C V1.43l `cycles_and_soh` 0x0800D448,
/// V1.5D 0x0800D7BC): `total x 5/4 / (rated / 10 Ah)`, 1.25 x discharged Ah
/// / rated Ah, a cycle per 80 % of the rated capacity discharged (the
/// development pack: 224 against 179 here). Its ceiling, units and field
/// stay (rt+0x0E u16, at most 65000); C's division by whole 10 Ah of rated
/// capacity (a pack under 10 Ah counts none) is not kept: a cycle here is
/// the rated capacity exactly. Equivalent full cycles are what cell
/// datasheets rate cycle life in (and the [`cycle_model`] uses), so the
/// number compares with them directly. `src/IMPROVEMENTS.md` 11.
pub fn equivalent_cycles(total_10ah: u16, rated_ah100: u16) -> u16 {
    if rated_ah100 == 0 {
        return 0;
    }
    (total_10ah as u32 * 1000 / rated_ah100 as u32).min(MAX_CYCLES as u32) as u16
}

/// The cycle model's SOH (‰) at `cycles` equivalent full cycles
/// ([`equivalent_cycles`]): 100 % less 20 % per [`FADE_CYCLES`], rounded,
/// within [`MIN_SOH`]..=[`MAX_SOH`].
pub fn cycle_model(cycles: u16) -> u16 {
    let loss = (cycles as u32 * 200 + FADE_CYCLES / 2) / FADE_CYCLES;
    (MAX_SOH as u32).saturating_sub(loss).max(MIN_SOH as u32) as u16
}

/// The model SOH (‰): 100 % less the cycle model's loss and the calendar
/// loss (`soc::aging::calendar_loss`), within the band.
pub fn model(cycle_model: u16, calendar_loss: u16) -> u16 {
    cycle_model.saturating_sub(calendar_loss).max(MIN_SOH)
}

/// Where the SOH reported comes from (0xA052).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// The model (cycles and calendar): nothing measured yet.
    CycleModel = 0,
    /// The measured capacity: the anchors' weighted median.
    Measured = 1,
    /// The plateau step: `Q_low` + the median `Q_top`.
    Step = 2,
}

/// What a capacity estimate was, for the SOH.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    Qualified,
    /// Outside the temperature window (or its temperature not known).
    Temperature,
}

/// The weighted median of `v` (weights `w`, at least 1 each; at most
/// [`RING`] values): the value where the weight below and above meet, the
/// mean of two when they meet between them. With equal weights the plain
/// median. None for none.
pub fn wmedian(v: &[u16], w: &[u32]) -> Option<u16> {
    let n = v.len().min(RING);
    if n == 0 {
        return None;
    }
    let mut p = [(0u16, 0u32); RING];
    for k in 0..n {
        p[k] = (v[k], w.get(k).copied().unwrap_or(1).max(1));
    }
    let s = &mut p[..n];
    // Insertion sort: seven values (core's sort costs kilobytes of flash).
    for i in 1..n {
        let mut j = i;
        while j > 0 && s[j - 1].0 > s[j].0 {
            s.swap(j - 1, j);
            j -= 1;
        }
    }
    let total: u32 = s.iter().map(|x| x.1).sum();
    let mut acc = 0;
    for k in 0..n {
        acc += s[k].1;
        if 2 * acc == total {
            return Some(((s[k].0 as u32 + s[k + 1].0 as u32) / 2) as u16);
        }
        if 2 * acc > total {
            return Some(s[k].0);
        }
    }
    None
}

/// Half the interquartile range of `v` (at most [`RING`] values), 0 for
/// fewer than 3.
fn spread(v: &[u16]) -> u16 {
    let n = v.len().min(RING);
    if n < 3 {
        return 0;
    }
    let mut s = [0u16; RING];
    s[..n].copy_from_slice(&v[..n]);
    let s = &mut s[..n];
    for i in 1..n {
        let mut j = i;
        while j > 0 && s[j - 1] > s[j] {
            s.swap(j - 1, j);
            j -= 1;
        }
    }
    (s[3 * n / 4] - s[n / 4]) / 2
}

/// `v` into a ring of `n` kept, the next at `head`.
fn push<const N: usize>(ring: &mut [u16; N], n: &mut u8, head: &mut u8, v: u16) -> usize {
    let k = *head as usize % N;
    ring[k] = v;
    *head = ((k + 1) % N) as u8;
    *n = (*n + 1).min(N as u8);
    k
}

/// The SOH's features beyond the v1 record (the "SF" record,
/// [`Features::encode`]): the plateau step's results and `Q_low`, the
/// anchors' spans, the calendar clock and the resistance baselines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Features {
    /// The last `Q_top`s, ‰ of rated, at 25 °C (`soc::step::corrected`).
    pub top: [u16; TOP_RING],
    pub top_n: u8,
    pub top_head: u8,
    /// The `Q_low` calibrations (‰ of rated) and their anchor estimates'
    /// spans (%).
    pub low: [u16; LOW_RING],
    pub low_span: [u8; LOW_RING],
    pub low_n: u8,
    pub low_head: u8,
    /// The prior `Q_low` (‰, 0 none).
    pub q_low0: u16,
    /// Per slot of the v1 ring, that estimate's SOC span (%; 0 not known).
    pub span: [u8; RING],
    /// Step runs completed and aborted (since the record began).
    pub steps_done: u16,
    pub steps_aborted: u16,
    /// The last `Q_top` as measured (‰, 0 none), its run's mean
    /// temperature (0.1 °C) and discharge current (0.1 A), its RTC time.
    pub last_top: u16,
    pub last_top_temp: i16,
    pub last_top_da: u16,
    pub last_top_at: u32,
    pub cal: Calendar,
    /// The resistance baselines per band, µΩ (`soc::aging::Growth`).
    pub band_base: [u16; T_BANDS],
}

impl Features {
    pub const NEW: Features = Features {
        top: [0; TOP_RING],
        top_n: 0,
        top_head: 0,
        low: [0; LOW_RING],
        low_span: [0; LOW_RING],
        low_n: 0,
        low_head: 0,
        q_low0: 0,
        span: [0; RING],
        steps_done: 0,
        steps_aborted: 0,
        last_top: 0,
        last_top_temp: i16::MIN,
        last_top_da: 0,
        last_top_at: 0,
        cal: Calendar::NEW,
        band_base: [0; T_BANDS],
    };

    /// The median `Q_top` (‰), None for none.
    pub fn top_median(&self) -> Option<u16> {
        wmedian(&self.top[..(self.top_n as usize).min(TOP_RING)], &[1; TOP_RING])
    }

    /// `Q_low` in use (‰) and the calibrations behind it (0: the prior).
    pub fn q_low(&self) -> Option<(u16, u8)> {
        let n = (self.low_n as usize).min(LOW_RING);
        if n > 0 {
            let w: [u32; LOW_RING] = core::array::from_fn(|k| weight(self.low_span[k]));
            wmedian(&self.low[..n], &w[..n]).map(|v| (v, n as u8))
        } else {
            (self.q_low0 != 0).then_some((self.q_low0, 0))
        }
    }

    /// The step-based capacity (‰ of rated): `Q_low` + the median `Q_top`,
    /// once there are [`MIN_TOP`] `Q_top`s.
    pub fn capacity(&self) -> Option<u16> {
        if self.top_n < MIN_TOP {
            return None;
        }
        Some(self.q_low()?.0 + self.top_median()?)
    }
}

/// An estimate's weight: its span (%) squared, an unknown span the
/// smallest.
fn weight(span_pct: u8) -> u32 {
    let s = span_pct.max(MIN_SPAN_PCT) as u32;
    s * s
}

/// The SOH's learned state; also the record ([`Self::encode`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Soh {
    /// The rated capacity the estimates are relative to (cfg+0xB0, Ah x 100).
    pub rated_ah100: u16,
    /// The last qualified estimates, ‰ of rated; `n` of them, the next at
    /// `head`.
    pub ring: [u16; RING],
    pub n: u8,
    pub head: u8,
    /// Qualified estimates taken, and estimates not qualified (temperature).
    pub qualified: u16,
    pub rejected: u16,
    /// The measured SOH, ‰ (0: not yet), and the RTC time it last moved
    /// or was found at its target (s since 2000; 0 not known).
    pub measured: u16,
    pub measured_at: u32,
    /// The last qualified estimate: ‰ of rated (0: none), the lowest mean
    /// cell temperature over its span (0.1 °C), its RTC time (0 not known).
    pub last: u16,
    pub last_temp_01c: i16,
    pub last_at: u32,
    /// Something to save (not in the record).
    pub changed: bool,
    /// The features (their own record) and something of them to save.
    pub f: Features,
    pub f_changed: bool,
}

impl Soh {
    /// Nothing learned yet, for a pack of this rated capacity.
    pub const fn new(rated_ah100: u16) -> Self {
        Self {
            rated_ah100,
            ring: [0; RING],
            n: 0,
            head: 0,
            qualified: 0,
            rejected: 0,
            measured: 0,
            measured_at: 0,
            last: 0,
            last_temp_01c: i16::MIN,
            last_at: 0,
            changed: false,
            f: Features::NEW,
            f_changed: false,
        }
    }

    /// A capacity estimate (mAh) of a pack rated `nominal_mah`, the lowest
    /// and highest mean cell temperature over its span (0.1 °C), its SOC
    /// span (‰), at RTC time `now`. A qualified one goes into the median;
    /// one spanning [`CAL_MIN_SPAN`] also calibrates `Q_low`.
    pub fn estimate(&mut self, capacity_mah: i32, nominal_mah: i32, t_min: i16, t_max: i16, span_permille: i16, now: Option<u32>) -> Verdict {
        if t_min > t_max || t_min < MIN_TEMP_01C || t_max > MAX_TEMP_01C {
            self.rejected = self.rejected.saturating_add(1);
            self.changed = true;
            return Verdict::Temperature;
        }
        let permille = (capacity_mah.max(0) as i64 * 1000 / nominal_mah.max(1) as i64).clamp(0, u16::MAX as i64) as u16;
        let k = push(&mut self.ring, &mut self.n, &mut self.head, permille);
        let span_pct = (span_permille.clamp(0, 1000) / 10) as u8;
        self.f.span[k] = span_pct;
        self.qualified = self.qualified.saturating_add(1);
        self.last = permille;
        self.last_temp_01c = t_min;
        self.last_at = now.unwrap_or(0);
        self.changed = true;
        self.f_changed = true;
        if span_permille >= CAL_MIN_SPAN && self.f.top_n >= MIN_TOP {
            if let Some(q) = self.f.top_median().map(|m| permille.saturating_sub(m)) {
                if (Q_LOW_RANGE.0..=Q_LOW_RANGE.1).contains(&q) {
                    let k = push(&mut self.f.low, &mut self.f.low_n, &mut self.f.low_head, q);
                    self.f.low_span[k] = span_pct;
                }
            }
        }
        self.switch(now);
        Verdict::Qualified
    }

    /// A plateau-step result (`soc::step`) at RTC time `now`, with the
    /// model SOH (‰) for the prior.
    pub fn step_done(&mut self, d: &crate::soc::step::Done, now: Option<u32>, model: u16) {
        let f = &mut self.f;
        push(&mut f.top, &mut f.top_n, &mut f.top_head, crate::soc::step::corrected(d.q_top, d.temp_01c));
        f.steps_done = f.steps_done.saturating_add(1);
        (f.last_top, f.last_top_temp, f.last_top_da, f.last_top_at) = (d.q_top, d.temp_01c, d.current_da, now.unwrap_or(0));
        self.f_changed = true;
        if self.f.top_n >= MIN_TOP && self.f.q_low().is_none() {
            // The prior: the capacity in force now less the median Q_top.
            let base = self.anchor_median().filter(|_| self.n >= MIN_QUALIFIED).unwrap_or(if self.measured != 0 { self.measured } else { model });
            let q = base.saturating_sub(self.f.top_median().unwrap_or(0));
            if (Q_LOW_RANGE.0..=Q_LOW_RANGE.1).contains(&q) {
                self.f.q_low0 = q;
            }
        }
        self.switch(now);
    }

    /// A step run aborted: counted, saved with the next save.
    pub fn step_aborted(&mut self) {
        self.f.steps_aborted = self.f.steps_aborted.saturating_add(1);
    }

    /// The switch from the model: the target at once, the first time there
    /// is one.
    fn switch(&mut self, now: Option<u32>) {
        if self.measured == 0 {
            if let Some(t) = self.target() {
                self.measured = t;
                self.measured_at = now.unwrap_or(0);
                self.changed = true;
            }
        }
    }

    /// The anchors' weighted median, ‰ of rated (None: none).
    pub fn anchor_median(&self) -> Option<u16> {
        let n = (self.n as usize).min(RING);
        let w: [u32; RING] = core::array::from_fn(|k| weight(self.f.span[k]));
        wmedian(&self.ring[..n], &w[..n])
    }

    /// The plain median of the estimates kept, ‰ of rated (None: none).
    pub fn median(&self) -> Option<u16> {
        wmedian(&self.ring[..(self.n as usize).min(RING)], &[1; RING])
    }

    /// The capacity the measured SOH moves toward (‰ of rated, not
    /// clamped) and where it comes from: the step, else the anchors.
    pub fn target_raw(&self) -> Option<(u16, Source)> {
        if let Some(c) = self.f.capacity() {
            return Some((c, Source::Step));
        }
        (self.n >= MIN_QUALIFIED).then(|| self.anchor_median()).flatten().map(|m| (m, Source::Measured))
    }

    /// Where the measured SOH goes: [`Self::target_raw`] within the band.
    fn target(&self) -> Option<u16> {
        self.target_raw().map(|(m, _)| m.clamp(MIN_SOH, MAX_SOH))
    }

    /// The measured SOH toward its target at the bounded rate, at RTC time
    /// `now` (None: not known, no move).
    pub fn tick(&mut self, now: Option<u32>) {
        let (Some(target), Some(now)) = (self.target(), now) else { return };
        if self.measured == 0 {
            return;
        }
        if target == self.measured || now < self.measured_at || self.measured_at == 0 {
            // At the target, the clock set back, or no time yet: start
            // counting from now (in RAM: saved with the next change).
            self.measured_at = now;
            return;
        }
        let secs = (now - self.measured_at).min(MAX_BUDGET_SECS) as u64;
        let down = target < self.measured;
        let rate = if down { DOWN_PER_30D } else { UP_PER_30D } as u64;
        let budget = (secs * rate / MONTH_SECS as u64) as u16;
        if budget == 0 {
            return;
        }
        let step = budget.min(self.measured.abs_diff(target));
        self.measured = if down { self.measured - step } else { self.measured + step };
        self.measured_at = now;
        self.changed = true;
    }

    /// The SOH to report (‰) and where it comes from, with the model's
    /// value ([`model`]).
    pub fn reported(&self, model: u16) -> (u16, Source) {
        if self.measured != 0 {
            (self.measured.clamp(MIN_SOH, MAX_SOH), self.target_raw().map_or(Source::Measured, |t| t.1))
        } else {
            (model, Source::CycleModel)
        }
    }

    /// The confidence word (module docs; Modbus 0xA0DD) at RTC time `now`,
    /// with the resistance growth summary (‰, 0 none), the cells flagged
    /// rising and whether the features record was restored at this start.
    pub fn confidence(&self, now: Option<u32>, growth: u16, rising_cells: u8, restored: bool) -> u16 {
        let older = |at: u32, secs: u32| match now {
            Some(t) => at == 0 || t.saturating_sub(at) > secs,
            None => at == 0,
        };
        let anchors = (self.n >= MIN_QUALIFIED).then(|| self.anchor_median()).flatten();
        let step = self.f.capacity();
        let mut w = 0u16;
        if self.measured != 0 {
            let (sp, at) = match self.target_raw() {
                Some((_, Source::Step)) => (spread(&self.f.top[..(self.f.top_n as usize).min(TOP_RING)]), self.f.last_top_at),
                _ => (spread(&self.ring[..(self.n as usize).min(RING)]), self.last_at),
            };
            w = if older(at, STALE_SECS) || sp > SPREAD_PERMILLE { 1 } else { 2 };
            if let (Some(a), Some(s), 2) = (anchors, step, w) {
                if a.abs_diff(s) <= AGREE_PERMILLE {
                    w = 3;
                }
            }
        }
        if let (Some(a), Some(s)) = (anchors, step) {
            if a.abs_diff(s) > DISAGREE_PERMILLE {
                w |= 1 << 4;
            }
        }
        if older(self.f.last_top_at, NO_STEP_SECS) {
            w |= 1 << 5;
        }
        if growth >= aging::RISING_PERMILLE {
            w |= 1 << 6;
        }
        if rising_cells > 0 {
            w |= 1 << 7;
        }
        if !restored {
            w |= 1 << 8;
        }
        w
    }

    /// ‰ of rated as Ah x 100 (saturating).
    pub fn ah100(&self, permille: u16) -> u16 {
        (permille as u32 * self.rated_ah100 as u32 / 1000).min(u16::MAX as u32) as u16
    }

    /// A record read at start-up for a pack rated `rated_ah100`: its state
    /// and what was found.
    pub fn restored(rec: Option<&Soh>, rated_ah100: u16) -> (Soh, Restore) {
        match rec {
            None => (Soh::new(rated_ah100), Restore::NoRecord),
            Some(r) if r.rated_ah100 != rated_ah100 => (Soh::new(rated_ah100), Restore::OtherRating),
            Some(r) => (Soh { changed: false, f_changed: false, ..*r }, Restore::Restored),
        }
    }

    /// The features record read at start-up ([`pick_features`]: its rated
    /// capacity and content) into this state: in force when it is for this
    /// rated capacity; what was found.
    pub fn with_features(&mut self, rec: Option<&(u16, Features)>) -> Restore {
        match rec {
            None => Restore::NoRecord,
            Some((rated, _)) if *rated != self.rated_ah100 => Restore::OtherRating,
            Some((_, f)) => {
                self.f = *f;
                Restore::Restored
            }
        }
    }

    /// The copy saved with this sequence number (`storage::copies`).
    /// "SH", version, the estimates kept (n); +4 rated (Ah x 100), +6
    /// qualified, +8 rejected, +10 measured (‰), +12 its time (u32), +16
    /// the last estimate's time (u32), +20 the last estimate (‰), +22 its
    /// temperature (0.1 °C, i16), +24 head, +25 0, +26 the ring (7 x u16),
    /// 0 to +40, the trailer: sequence number +40, CRC-32 of 0..44 at +44.
    pub fn encode(&self, seq: u32) -> [u8; RECORD_LEN] {
        let mut b = [0u8; RECORD_LEN];
        b[..3].copy_from_slice(&MAGIC);
        b[3] = self.n;
        let mut put = |at: usize, v: &[u8]| b[at..at + v.len()].copy_from_slice(v);
        put(4, &self.rated_ah100.to_le_bytes());
        put(6, &self.qualified.to_le_bytes());
        put(8, &self.rejected.to_le_bytes());
        put(10, &self.measured.to_le_bytes());
        put(12, &self.measured_at.to_le_bytes());
        put(16, &self.last_at.to_le_bytes());
        put(20, &self.last.to_le_bytes());
        put(22, &self.last_temp_01c.to_le_bytes());
        put(24, &[self.head]);
        for (k, v) in self.ring.iter().enumerate() {
            put(26 + 2 * k, &v.to_le_bytes());
        }
        crate::storage::copies::seal(&mut b, seq);
        b
    }

    /// None for an erased or foreign block, a bad CRC, another version or
    /// fields out of bounds.
    pub fn decode(b: &[u8; RECORD_LEN]) -> Option<Soh> {
        let le16 = |at: usize| u16::from_le_bytes([b[at], b[at + 1]]);
        let le32 = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        if b[..3] != MAGIC || crate::storage::copies::seq_of(b).is_none() {
            return None;
        }
        let mut ring = [0u16; RING];
        for (k, v) in ring.iter_mut().enumerate() {
            *v = le16(26 + 2 * k);
        }
        let s = Soh {
            rated_ah100: le16(4),
            ring,
            n: b[3],
            head: b[24],
            qualified: le16(6),
            rejected: le16(8),
            measured: le16(10),
            measured_at: le32(12),
            last: le16(20),
            last_temp_01c: le16(22) as i16,
            last_at: le32(16),
            changed: false,
            f: Features::NEW,
            f_changed: false,
        };
        let ok = s.n as usize <= RING
            && (s.head as usize) < RING
            && (s.measured == 0 || (MIN_SOH..=MAX_SOH).contains(&s.measured));
        ok.then_some(s)
    }
}

// ─── The record ──────────────────────────────────────────────────────────────

/// The EEPROM addresses of the record's two copies: bytes 80..128 of
/// history slots 18 and 19 (`storage::history` has the map).
pub const COPY_ADDRS: [u16; 2] = [18 * 128 + 80, 19 * 128 + 80];
pub const RECORD_LEN: usize = 48;
const MAGIC: [u8; 3] = [b'S', b'H', 1];

/// The record to use of the two copies read at start-up, and what the read
/// found (`storage::copies::load`).
pub fn pick(c: &[[u8; RECORD_LEN]; 2]) -> (Option<Soh>, crate::storage::copies::Loaded) {
    let l = crate::storage::copies::load(c, RECORD_LEN, |b| Soh::decode(b).is_some());
    (l.copy.and_then(|k| Soh::decode(&c[k])), l)
}

/// The features record's two copies, each in two pieces: the tails of
/// history slots 20 and 21 (copy 0), 22 and 23 (copy 1).
pub const F_COPY_ADDRS: [[u16; 2]; 2] = [[20 * 128 + 80, 21 * 128 + 80], [22 * 128 + 80, 23 * 128 + 80]];
pub const F_LEN: usize = 2 * crate::storage::copies::TAIL;
const F_MAGIC: [u8; 3] = [b'S', b'F', 1];

impl Features {
    /// The copy saved with this sequence number (`storage::copies`), for a
    /// pack rated `rated_ah100`. Little-endian: "SF", version 1, 0; +4 the
    /// rated capacity (Ah x 100); +6 the `Q_top`s kept (low nibble) and the
    /// next slot (high), +7 the same for `Q_low`; +8 the `Q_top`s (7 x u16,
    /// ‰ of rated at 25 °C); +22 the `Q_low`s (5 x u16, ‰); +32 their spans
    /// (5 x u8, %); +37 the prior `Q_low` (‰, 0 none); +39 the anchors'
    /// spans (7 x u8, %, by the v1 ring's slots); +46 step runs completed,
    /// +48 aborted; +50 the last `Q_top` as measured (‰), +52 its mean
    /// temperature (0.1 °C, i16), +54 its current (0.1 A), +56 its RTC time
    /// (u32); the calendar: +60 the age counted (milli-hours, u32), +64 the
    /// RTC time counted to (u32), +68 in service since, +70 the first
    /// count's day (days since 2000); +72 the resistance baselines (8 x
    /// u16, µΩ); +88 the sequence number, +92 the CRC-32 of 0..92.
    pub fn encode(&self, rated_ah100: u16, seq: u32) -> [u8; F_LEN] {
        let mut b = [0u8; F_LEN];
        b[..3].copy_from_slice(&F_MAGIC);
        let mut put = |at: usize, v: &[u8]| b[at..at + v.len()].copy_from_slice(v);
        put(4, &rated_ah100.to_le_bytes());
        put(6, &[self.top_n | self.top_head << 4, self.low_n | self.low_head << 4]);
        for (k, v) in self.top.iter().enumerate() {
            put(8 + 2 * k, &v.to_le_bytes());
        }
        for (k, v) in self.low.iter().enumerate() {
            put(22 + 2 * k, &v.to_le_bytes());
        }
        put(32, &self.low_span);
        put(37, &self.q_low0.to_le_bytes());
        put(39, &self.span);
        put(46, &self.steps_done.to_le_bytes());
        put(48, &self.steps_aborted.to_le_bytes());
        put(50, &self.last_top.to_le_bytes());
        put(52, &self.last_top_temp.to_le_bytes());
        put(54, &self.last_top_da.to_le_bytes());
        put(56, &self.last_top_at.to_le_bytes());
        put(60, &self.cal.age_mh.to_le_bytes());
        put(64, &self.cal.at.to_le_bytes());
        put(68, &self.cal.in_service.to_le_bytes());
        put(70, &self.cal.start_day.to_le_bytes());
        for (k, v) in self.band_base.iter().enumerate() {
            put(72 + 2 * k, &v.to_le_bytes());
        }
        crate::storage::copies::seal(&mut b, seq);
        b
    }

    /// The rated capacity and the features; None for an erased or foreign
    /// block, a bad CRC, another version or rings out of bounds.
    pub fn decode(b: &[u8; F_LEN]) -> Option<(u16, Features)> {
        let le16 = |at: usize| u16::from_le_bytes([b[at], b[at + 1]]);
        let le32 = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        if b[..3] != F_MAGIC || crate::storage::copies::seq_of(b).is_none() {
            return None;
        }
        let f = Features {
            top: core::array::from_fn(|k| le16(8 + 2 * k)),
            top_n: b[6] & 0xF,
            top_head: b[6] >> 4,
            low: core::array::from_fn(|k| le16(22 + 2 * k)),
            low_span: core::array::from_fn(|k| b[32 + k]),
            low_n: b[7] & 0xF,
            low_head: b[7] >> 4,
            q_low0: le16(37),
            span: core::array::from_fn(|k| b[39 + k]),
            steps_done: le16(46),
            steps_aborted: le16(48),
            last_top: le16(50),
            last_top_temp: le16(52) as i16,
            last_top_da: le16(54),
            last_top_at: le32(56),
            cal: Calendar { age_mh: le32(60), at: le32(64), in_service: le16(68), start_day: le16(70) },
            band_base: core::array::from_fn(|k| le16(72 + 2 * k)),
        };
        let ok = (f.top_n as usize) <= TOP_RING
            && (f.top_head as usize) < TOP_RING
            && (f.low_n as usize) <= LOW_RING
            && (f.low_head as usize) < LOW_RING;
        ok.then_some((le16(4), f))
    }
}

/// The features record to use of the two copies read at start-up, and
/// what the read found.
pub fn pick_features(c: &[[u8; F_LEN]; 2]) -> (Option<(u16, Features)>, crate::storage::copies::Loaded) {
    let l = crate::storage::copies::load(c, F_LEN, |b| Features::decode(b).is_some());
    (l.copy.and_then(|k| Features::decode(&c[k])), l)
}

/// What the start-up read found (0xA05F).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Restore {
    /// No valid record: nothing learned yet.
    NoRecord = 1,
    /// The record, in force.
    Restored = 2,
    /// A record for another rated capacity: not used.
    OtherRating = 3,
}

// ─── Between the tasks ───────────────────────────────────────────────────────

/// The plateau step's run now (this start's counts; `soc::step`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepNow {
    /// `soc::step::Phase` as a number, the run's depth (‰ of rated).
    pub phase: u8,
    pub depth: u16,
    /// Runs aborted this start by `soc::step::Abort`.
    pub aborted: [u16; 4],
}

/// What the SOH is now (Modbus 0xA050, 0xA0C0), published by the SOC task.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// The SOH reported (rt+0x0C), ‰, and its source.
    pub soh: u16,
    pub source: Source,
    /// The cycle model's SOH, ‰.
    pub cycle_model: u16,
    /// Whole days since the last qualified estimate (0xFFFF none, or no
    /// clock).
    pub age_days: u16,
    pub state: Soh,
    /// The calendar loss (‰) and the model SOH (cycles and calendar, ‰).
    pub calendar: u16,
    pub model: u16,
    /// The resistance growth and the cells flagged rising.
    pub growth: GrowthReport,
    pub rising_cells: u8,
    pub step: StepNow,
    /// [`Soh::confidence`].
    pub confidence: u16,
    /// Whole days since the last `Q_top` (0xFFFF none, or no clock).
    pub top_age_days: u16,
}

impl Report {
    pub const DEFAULT: Report = Report {
        soh: MAX_SOH,
        source: Source::CycleModel,
        cycle_model: MAX_SOH,
        age_days: 0xFFFF,
        state: Soh::new(0),
        calendar: 0,
        model: MAX_SOH,
        growth: GrowthReport { band: [0; T_BANDS], summary: 0, top_band: 0xFF, top_now: 0, top_base: 0 },
        rising_cells: 0,
        step: StepNow { phase: 0, depth: 0, aborted: [0; 4] },
        confidence: 0,
        top_age_days: 0xFFFF,
    };

    /// The report for `state` at `cycles` equivalent full cycles
    /// ([`equivalent_cycles`]), at RTC time `now`; the growth, the step's
    /// run and the confidence are the caller's (`soc::system`).
    pub fn new(state: &Soh, cycles: u16, now: Option<u32>) -> Report {
        let cycle_model = cycle_model(cycles);
        let calendar = aging::calendar_loss(state.f.cal.age_eff_mh());
        let model = model(cycle_model, calendar);
        let (soh, source) = state.reported(model);
        let days = |at: u32| match now {
            Some(now) if at != 0 && now >= at => ((now - at) / 86_400).min(0xFFFE) as u16,
            _ => 0xFFFF,
        };
        let age_days = if state.n > 0 { days(state.last_at) } else { 0xFFFF };
        let top_age_days = if state.f.last_top != 0 { days(state.f.last_top_at) } else { 0xFFFF };
        Report { soh, source, cycle_model, age_days, state: *state, calendar, model, top_age_days, ..Report::DEFAULT }
    }

    /// Word `off` of the block 0xA050..0xA05F (REGISTERS.md "State of
    /// health"); `restored`: [`RESTORED`]. 0xA05C held the equivalent full
    /// cycles until they became the cycle count (0x1007): reserved, 0.
    pub fn word(&self, restored: u8, off: u16) -> u16 {
        let s = &self.state;
        match off {
            0 => 1,
            1 => self.soh,
            2 => self.source as u16,
            3 => self.cycle_model,
            4 => s.measured,
            5 => s.anchor_median().map_or(0, |m| s.ah100(m)),
            6 => s.qualified,
            7 => s.n as u16,
            8 => s.rejected,
            9 => s.ah100(s.last),
            0xA if s.last != 0 => s.last_temp_01c as u16,
            0xA => 0x8000,
            0xB => self.age_days,
            0xF => restored as u16,
            _ => 0,
        }
    }

    /// Word `off` of the block 0xA0C0..0xA0EF (REGISTERS.md "State of
    /// health: its parts"); `restored`: [`RESTORED_F`].
    pub fn part(&self, restored: u8, off: u16) -> u16 {
        let s = &self.state;
        let f = &s.f;
        let ah = |v: Option<u16>| v.map_or(0, |m| s.ah100(m));
        let g = &self.growth;
        match off {
            0 => 1,
            1 => ah(s.target_raw().map(|t| t.0)),
            2 => ah(f.top_median()),
            3 => f.top_n as u16,
            4 => ah(f.q_low().map(|q| q.0)),
            5 => f.q_low().map_or(0, |q| q.1 as u16),
            6 => ah((f.last_top != 0).then_some(f.last_top)),
            7 => ah((f.last_top != 0).then(|| crate::soc::step::corrected(f.last_top, f.last_top_temp))),
            8 if f.last_top != 0 => f.last_top_temp as u16,
            8 => 0x8000,
            9 => f.last_top_da,
            0xA => self.top_age_days,
            0xB => f.steps_done,
            0xC => f.steps_aborted,
            0xD..=0x10 => self.step.aborted[(off - 0xD) as usize],
            0x11 => self.step.phase as u16,
            0x12 => self.step.depth,
            0x13 => ah(s.anchor_median()),
            0x14 => self.model,
            0x15 => self.calendar,
            0x16 => MAX_SOH - self.cycle_model,
            0x17 => (f.cal.age_eff_mh() / 24_000).min(u16::MAX as u32) as u16,
            0x18 => g.summary,
            0x19 if g.top_band == 0xFF => 0xFFFF,
            0x19 => g.top_band as u16,
            0x1A => g.top_now,
            0x1B => g.top_base,
            0x1C => self.rising_cells as u16,
            0x1D => self.confidence,
            0x1E => f.cal.in_service,
            0x1F => restored as u16,
            0x20..=0x27 => g.band[(off - 0x20) as usize],
            0x28..=0x2F => f.band_base[(off - 0x28) as usize],
            _ => 0,
        }
    }
}

/// The parts block's length (0xA0C0..0xA0F0).
pub const PARTS_LEN: u16 = 0x30;

/// The SOH as it stands, published by the SOC task every step.
pub static REPORT: Shared<Report> = Shared::new(Report::DEFAULT);
/// The SOC task asks for a save of [`REPORT`]'s state: the v1 record, the
/// features record.
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);
pub static SAVE_F_REQ: AtomicBool = AtomicBool::new(false);
/// The records read at start-up (v1, features), set once by `main` for
/// the SOC task. Never set when a read failed: then nothing is saved this
/// run, so a good record is not overwritten.
static RESTORE: Shared<Option<Restored>> = Shared::new(None);
/// What the start found (0xA05F, 0xA0DF): 0 the read failed (nothing saved
/// this run), else [`Restore`] as a number.
pub static RESTORED: AtomicU8 = AtomicU8::new(0);
pub static RESTORED_F: AtomicU8 = AtomicU8::new(0);
/// The learned resistances were forgotten (Modbus 0xA00B,
/// `charge::ccl::reset_resistance`): the SOC task clears the baselines.
pub static RESISTANCE_RESET: AtomicBool = AtomicBool::new(false);
/// "In service since" written (Modbus 0xA0DE): `1 << 16 | days since
/// 2000`; the SOC task takes it.
pub static IN_SERVICE_REQ: AtomicU32 = AtomicU32::new(0);

/// The records read at start-up: the v1 record, the features record (its
/// rated capacity and content); None each where nothing valid was found.
pub type Restored = (Option<Soh>, Option<(u16, Features)>);

pub fn set_restore(rec: Option<Soh>, f: Option<(u16, Features)>) {
    RESTORE.set(Some((rec, f)));
}

/// The records from the EEPROM, once: None when a read failed.
pub fn take_restore() -> Option<Restored> {
    RESTORE.with(|r| r.take())
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATED: u16 = 29_000;
    const NOM: i32 = 290_000;
    const DAY: u32 = 86_400;
    const T0: u32 = 900_000_000;

    fn est(s: &mut Soh, ah: f64, t: i16, now: u32) -> Verdict {
        s.estimate((ah * 1000.0) as i32, NOM, t, t + 20, 800, Some(now))
    }

    /// The cycle count: equivalent full cycles, whole ones, at most 65000.
    #[test]
    fn cycle_model_and_cycles() {
        // The development pack: 5213 x 10 Ah = 52130 Ah discharged, 290 Ah
        // rated: 179.76 full cycles, 179 reported (Seplos's count: 224);
        // the cycle model 1.2 % lost.
        assert_eq!(equivalent_cycles(5213, RATED), 179);
        assert_eq!(cycle_model(179), 988);
        // C V1.43l in the emulator: 420 Ah of 200 Ah rated, 2 either way.
        assert_eq!(equivalent_cycles(42, 20_000), 2);
        // A cycle is the rated capacity exactly, rounded down: 290 Ah out
        // is one, 280 Ah none yet.
        assert_eq!(equivalent_cycles(29, RATED), 1);
        assert_eq!(equivalent_cycles(28, RATED), 0);
        // C's ceiling; no rating: none; a pack under 10 Ah counts (C: 0).
        assert_eq!(equivalent_cycles(60_000, 1000), 60_000);
        assert_eq!(equivalent_cycles(u16::MAX, 1000), MAX_CYCLES);
        assert_eq!(equivalent_cycles(u16::MAX, 1), MAX_CYCLES);
        assert_eq!(equivalent_cycles(100, 0), 0);
        assert_eq!(equivalent_cycles(10, 999), 10);
        // 1500 full cycles: 90 % (80 % at 3000); never below 50 %.
        assert_eq!(cycle_model(equivalent_cycles(1500 * 29, RATED)), 900);
        assert_eq!(cycle_model(3000), 800);
        assert_eq!(cycle_model(MAX_CYCLES), MIN_SOH);
        assert_eq!((equivalent_cycles(0, RATED), cycle_model(0)), (0, 1000));
    }

    #[test]
    fn temperature_qualifies() {
        let mut s = Soh::new(RATED);
        assert_eq!(s.estimate(280_000, NOM, 149, 220, 800, Some(T0)), Verdict::Temperature, "below 15 °C once");
        assert_eq!(s.estimate(280_000, NOM, 200, 451, 800, Some(T0)), Verdict::Temperature, "above 45 °C");
        assert_eq!(s.estimate(280_000, NOM, i16::MAX, i16::MIN, 800, Some(T0)), Verdict::Temperature, "not known");
        assert_eq!((s.rejected, s.qualified, s.n), (3, 0, 0));
        assert_eq!(s.estimate(280_000, NOM, 150, 450, 800, Some(T0)), Verdict::Qualified);
        assert_eq!((s.qualified, s.n, s.last, s.last_temp_01c), (1, 1, 965, 150));
    }

    /// The cycle model until three qualified estimates, then their median
    /// at once.
    #[test]
    fn switch_over() {
        let mut s = Soh::new(RATED);
        let model = cycle_model(equivalent_cycles(5213, RATED));
        est(&mut s, 270.0, 200, T0);
        est(&mut s, 200.0, 100, T0); // cold: not counted
        est(&mut s, 275.0, 200, T0 + DAY);
        assert_eq!(s.reported(model), (988, Source::CycleModel));
        est(&mut s, 250.0, 200, T0 + 2 * DAY);
        // Median of 270, 275, 250: 270 Ah = 931 ‰.
        assert_eq!(s.reported(model), (931, Source::Measured));
        assert_eq!(s.measured_at, T0 + 2 * DAY);
    }

    /// One bad estimate in three, three in seven: the median does not move.
    #[test]
    fn outliers_rejected() {
        let mut s = Soh::new(RATED);
        for (k, ah) in [280.0, 160.0, 281.0, 279.0, 315.0, 150.0, 282.0].into_iter().enumerate() {
            est(&mut s, ah, 200, T0 + k as u32 * DAY);
        }
        assert_eq!(s.median(), Some(965)); // 280 Ah
        // Older ones drop out: seven more at 260 Ah.
        for k in 0..7 {
            est(&mut s, 260.0, 200, T0 + (10 + k) * DAY);
        }
        assert_eq!((s.median(), s.n, s.qualified), (Some(896), 7, 14));
        // An even count takes the mean of the middle two.
        let mut s = Soh::new(RATED);
        est(&mut s, 280.0, 200, T0);
        est(&mut s, 270.0, 200, T0);
        assert_eq!(s.median(), Some(948));
    }

    /// Down at most 2 % per 30 days, up at most 1 %; time at the target is
    /// not saved up; no clock, no move.
    #[test]
    fn rate_limited() {
        let mut s = Soh::new(RATED);
        for k in 0..3 {
            est(&mut s, 290.0, 200, T0 + k);
        }
        assert_eq!(s.measured, 1000);
        // Real fade to 250 Ah (862 ‰): four more estimates move the median.
        for k in 0..4 {
            est(&mut s, 250.0, 200, T0 + 10 + k);
        }
        assert_eq!(s.median(), Some(862));
        let mut now = T0 + 3;
        for _ in 0..30 * 24 {
            now += 3600;
            s.tick(Some(now));
        }
        assert_eq!(s.measured, 980, "2 % in 30 days");
        s.tick(None);
        assert_eq!(s.measured, 980);
        // A long gap counts as a week at most: 20 x 7 / 30 = 4 ‰.
        s.tick(Some(now + 200 * DAY));
        assert_eq!(s.measured, 976);
        // Up: 1 % per 30 days.
        let mut s2 = s;
        for k in 0..7 {
            est(&mut s2, 300.0, 200, now + k);
        }
        let mut t = now + 200 * DAY;
        for _ in 0..30 {
            t += DAY;
            s2.tick(Some(t));
        }
        assert_eq!(s2.measured, 986);
        assert_eq!(s2.reported(0), (986, Source::Measured));
        // At the target: no budget builds up.
        let mut s3 = Soh::new(RATED);
        for k in 0..3 {
            est(&mut s3, 280.0, 200, T0 + k);
        }
        for d in 1..=60 {
            s3.tick(Some(T0 + d * DAY));
        }
        assert_eq!(s3.measured_at, T0 + 60 * DAY);
        for k in 0..4 {
            est(&mut s3, 200.0, 200, T0 + 60 * DAY + k);
        }
        s3.tick(Some(T0 + 61 * DAY));
        assert_eq!(s3.measured, 965, "a day's worth is 0.67 ‰: not yet a step");
        // Clock set back: no move, counting starts again.
        s3.tick(Some(T0));
        assert_eq!((s3.measured, s3.measured_at), (965, T0));
    }

    #[test]
    fn band() {
        let mut s = Soh::new(RATED);
        for k in 0..3 {
            est(&mut s, 310.0, 200, T0 + k); // 107 %: 100 % reported
        }
        assert_eq!(s.reported(900), (1000, Source::Measured));
        assert_eq!(s.ah100(s.median().unwrap()), 30_972);
    }

    #[test]
    fn record_round_trip_migration_and_copies() {
        let mut s = Soh::new(RATED);
        for (k, ah) in [280.0, 281.0, 279.0, 278.0].into_iter().enumerate() {
            est(&mut s, ah, 210, T0 + k as u32);
        }
        est(&mut s, 200.0, 50, T0 + 9);
        let b = s.encode(7);
        assert_eq!(&b[..3], b"SH\x01");
        let d = Soh::decode(&b).unwrap();
        assert_eq!(d, Soh { changed: false, f: Features::NEW, f_changed: false, ..s });
        assert_eq!(Soh::decode(&[0xFF; RECORD_LEN]), None);
        assert_eq!(Soh::decode(&[0; RECORD_LEN]), None);
        let mut bad = b;
        bad[30] ^= 1;
        assert_eq!(Soh::decode(&bad), None, "CRC");
        let wild = Soh { n: 8, ..s };
        assert_eq!(Soh::decode(&wild.encode(0)), None);
        let wild = Soh { measured: 300, ..s };
        assert_eq!(Soh::decode(&wild.encode(0)), None);
        // What a start finds.
        assert_eq!(Soh::restored(None, RATED), (Soh::new(RATED), Restore::NoRecord));
        assert_eq!(Soh::restored(Some(&d), RATED).1, Restore::Restored);
        assert_eq!(Soh::restored(Some(&d), 28_000), (Soh::new(28_000), Restore::OtherRating));
        // The two copies: the newer valid one; a torn save keeps the last.
        use crate::storage::copies::copy_of;
        let mut e = [[0xFF; RECORD_LEN]; 2];
        let (r, l) = pick(&e);
        assert_eq!((r, l.copy), (None, None));
        let mut seq = l.next_seq;
        let mut cur = None;
        for k in 0..4u16 {
            let new = Soh { qualified: 10 + k, ..d };
            let nb = new.encode(seq);
            let c = copy_of(seq);
            let mut t = e;
            t[c][..20].copy_from_slice(&nb[..20]);
            assert_eq!(pick(&t).0, cur, "torn");
            e[c] = nb;
            let (r, l) = pick(&e);
            assert_eq!(r, Some(new));
            cur = r;
            seq = l.next_seq;
        }
    }

    #[test]
    fn report_words() {
        let mut s = Soh::new(RATED);
        for (k, ah) in [280.0, 281.0, 279.0].into_iter().enumerate() {
            est(&mut s, ah, 210, T0 + k as u32);
        }
        est(&mut s, 250.0, 40, T0 + 5);
        let r = Report::new(&s, equivalent_cycles(5213, RATED), Some(T0 + 3 * DAY + 5));
        let w: [u16; 16] = core::array::from_fn(|k| r.word(2, k as u16));
        // 0xA05C (word 12): reserved, 0 (the cycles are 0x1007's).
        assert_eq!(w, [1, 965, 1, 988, 965, 27_985, 3, 3, 1, 27_898, 210, 3, 0, 0, 0, 2]);
        // Nothing yet: the cycle model, none in the i16 and age words.
        let r = Report::new(&Soh::new(RATED), 179, None);
        let w: [u16; 16] = core::array::from_fn(|k| r.word(1, k as u16));
        assert_eq!(w, [1, 988, 0, 988, 0, 0, 0, 0, 0, 0, 0x8000, 0xFFFF, 0, 0, 0, 1]);
    }

    use crate::soc::step::Done;

    /// A plateau-step result of `ah` (Ah of 290) at `t` (0.1 °C).
    fn top(s: &mut Soh, ah: f64, t: i16, now: u32, model: u16) {
        s.step_done(&Done { q_top: (ah / 0.29).round() as u16, temp_01c: t, current_da: 80 }, Some(now), model);
    }

    #[test]
    fn weighted_median() {
        assert_eq!(wmedian(&[], &[]), None);
        assert_eq!(wmedian(&[5], &[1]), Some(5));
        // Equal weights: the plain median (odd, even).
        assert_eq!(wmedian(&[3, 1, 2], &[1, 1, 1]), Some(2));
        assert_eq!(wmedian(&[4, 1, 3, 2], &[1; 4]), Some(2));
        // A heavy value wins; a tie in weight between two values: their mean.
        assert_eq!(wmedian(&[280, 300, 310], &[8100, 900, 900]), Some(280));
        assert_eq!(wmedian(&[280, 300], &[900, 900]), Some(290));
        assert_eq!(spread(&[100, 104, 96, 110, 90]), 4);
        // The anchors: a 90 % span counts 9 times a 30 % one; an unknown
        // span (an estimate from before the spans were kept) as 30 %.
        let mut s = Soh::new(RATED);
        s.estimate(280_000, NOM, 200, 220, 900, Some(T0));
        s.estimate(300_000, NOM, 200, 220, 300, Some(T0));
        s.estimate(310_000, NOM, 200, 220, 300, Some(T0));
        assert_eq!((s.median(), s.anchor_median()), (Some(1034), Some(965)));
        s.f.span = [0; RING];
        assert_eq!(s.anchor_median(), Some(1034));
    }

    /// The step's capacity: the prior at the third `Q_top` (where the SOH
    /// stands), `Q_low` from an anchor estimate spanning 50 %, the source.
    #[test]
    fn step_fusion() {
        let mut s = Soh::new(RATED);
        top(&mut s, 100.0, 250, T0, 988);
        top(&mut s, 98.0, 250, T0 + DAY, 988);
        assert_eq!((s.reported(988), s.f.q_low()), ((988, Source::CycleModel), None));
        // Corrected to 25 °C: 15 °C reads 2 ‰ per °C low.
        top(&mut s, 93.2, 150, T0 + 2 * DAY, 988);
        assert_eq!(s.f.top[2], 341);
        // The prior: 988 - the median 341 (99 Ah); the SOH stays where it was.
        assert_eq!(s.f.q_low(), Some((647, 0)));
        assert_eq!((s.reported(988), s.measured_at), ((988, Source::Step), T0 + 2 * DAY));
        // A 40 % span does not calibrate; an 80 % one does: 300 Ah = 1034 ‰,
        // Q_low 693, the target 1034 (the SOH 100 % at most).
        est(&mut s, 300.0, 200, T0 + 3 * DAY);
        s.estimate(300_000, NOM, 200, 220, 400, Some(T0 + 3 * DAY));
        assert_eq!(s.f.q_low(), Some((693, 1)));
        assert_eq!(s.target_raw(), Some((1034, Source::Step)));
        assert_eq!(s.f.low_span[0], 80);
        // A Q_low out of the believed range is not taken.
        let before = s.f;
        s.estimate(150_000, NOM, 200, 220, 900, Some(T0 + 4 * DAY));
        assert_eq!((s.f.low_n, s.f.q_low()), (before.low_n, before.q_low()));
        // The report: the parts block.
        let r = Report::new(&s, 179, Some(T0 + 5 * DAY));
        let p: [u16; PARTS_LEN as usize] = core::array::from_fn(|k| r.part(2, k as u16));
        assert_eq!(p[..0xB], [1, s.ah100(1034), s.ah100(341), 3, s.ah100(693), 1, s.ah100(321), s.ah100(341), 150, 80, 3]);
        assert_eq!((p[0xB], p[0x13], p[0x14], p[0x16], p[0x19], p[0x1F]), (3, s.ah100(s.anchor_median().unwrap()), 988, 12, 0xFFFF, 2));
        assert_eq!(r.word(2, 2), Source::Step as u16);
    }

    /// Anchors first: the prior is their median, so the switch to the step
    /// moves nothing.
    #[test]
    fn step_after_anchors() {
        let mut s = Soh::new(RATED);
        for (k, ah) in [292.0, 296.0, 294.0].into_iter().enumerate() {
            s.estimate((ah * 1000.0) as i32, NOM, 200, 220, 400, Some(T0 + k as u32));
        }
        assert_eq!(s.target_raw(), Some((1013, Source::Measured)));
        for k in 0..3 {
            top(&mut s, 98.0, 250, T0 + (k + 1) * DAY, 900);
        }
        assert_eq!(s.target_raw(), Some((1013, Source::Step)));
        assert_eq!(s.f.q_low(), Some((1013 - 338, 0)));
    }

    #[test]
    fn confidence_word() {
        let s = Soh::new(RATED);
        // The model, no step result, nothing restored.
        assert_eq!(s.confidence(Some(T0), 0, 0, false), 0x120);
        let mut s = Soh::new(RATED);
        for k in 0..3 {
            top(&mut s, 98.0 + k as f64, 250, T0 + k * DAY, 1000);
        }
        // Measured (the step), recent, consistent.
        assert_eq!(s.confidence(Some(T0 + 3 * DAY), 0, 0, true), 2);
        // Stale after 180 days (and no step in 90).
        assert_eq!(s.confidence(Some(T0 + 200 * DAY), 0, 0, true), 0x21);
        // The anchors agree within 3 %: level 3; 5 % apart: bit 4.
        for k in 0..3 {
            s.estimate(292_000, NOM, 200, 220, 800, Some(T0 + k));
        }
        assert_eq!(s.confidence(Some(T0 + 3 * DAY), 0, 0, true), 3);
        let mut d = s;
        d.ring = [900; RING];
        assert_eq!(d.confidence(Some(T0 + 3 * DAY), 0, 0, true), 0x12);
        // Resistance growth at 130 %, a cell rising.
        assert_eq!(s.confidence(Some(T0 + 3 * DAY), 1300, 2, true), 0xC3);
        // Scattered Q_tops: level 1.
        let mut w = Soh::new(RATED);
        for (k, ah) in [80.0, 100.0, 120.0].into_iter().enumerate() {
            top(&mut w, ah, 250, T0 + k as u32 * DAY, 1000);
        }
        assert_eq!(w.confidence(Some(T0 + 3 * DAY), 0, 0, true) & 3, 1);
    }

    /// The model: the cycle model less the calendar loss, within the band.
    #[test]
    fn model_soh() {
        assert_eq!(model(988, 28), 960);
        assert_eq!(model(520, 40), MIN_SOH);
        let mut s = Soh::new(RATED);
        s.f.cal = Calendar { age_mh: 2 * 8_766_000, at: T0, start_day: 1, in_service: 0 };
        let r = Report::new(&s, 179, Some(T0));
        assert_eq!((r.soh, r.source, r.model, r.calendar, r.cycle_model), (960, Source::CycleModel, 960, 28, 988));
        assert_eq!((r.part(0, 0x14), r.part(0, 0x15), r.part(0, 0x16), r.part(0, 0x17)), (960, 28, 12, 730));
    }

    /// The features record: round trip, a torn copy, another rating, an
    /// EEPROM with the v1 record only (an update from a build before it).
    #[test]
    fn features_record() {
        let mut s = Soh::new(RATED);
        for k in 0..4 {
            top(&mut s, 97.0 + k as f64, 180, T0 + k * DAY, 988);
        }
        s.estimate(295_000, NOM, 200, 220, 850, Some(T0 + 5 * DAY));
        s.step_aborted();
        s.f.cal = Calendar { age_mh: 1_234_567, at: T0 + 9, start_day: 10_000, in_service: 9_000 };
        s.f.band_base = [0, 0, 1189, 896, 0, 0, 0, 0];
        let f = s.f;
        let b = f.encode(RATED, 4);
        assert_eq!(&b[..3], b"SF\x01");
        assert_eq!(Features::decode(&b), Some((RATED, f)));
        assert_eq!(Features::decode(&[0xFF; F_LEN]), None);
        let mut bad = b;
        bad[60] ^= 1;
        assert_eq!(Features::decode(&bad), None, "CRC");
        let wild = Features { top_n: 8, ..f };
        assert_eq!(Features::decode(&wild.encode(RATED, 0)), None);
        // A start: the features for this rating; another rating: not used.
        let v1 = Soh::decode(&s.encode(3)).unwrap();
        let (mut r, kind) = Soh::restored(Some(&v1), RATED);
        assert_eq!((kind, r.with_features(Some(&(RATED, f)))), (Restore::Restored, Restore::Restored));
        assert_eq!((r.f, r.target_raw()), (f, s.target_raw()));
        let (mut o, _) = Soh::restored(Some(&v1), RATED);
        assert_eq!(o.with_features(Some(&(28_000, f))), Restore::OtherRating);
        assert_eq!(o.f, Features::NEW);
        // v1 only: the measured SOH carries over, the features start empty
        // (the anchors count with the smallest span).
        let (mut u, _) = Soh::restored(Some(&v1), RATED);
        assert_eq!(u.with_features(None), Restore::NoRecord);
        assert_eq!((u.measured, u.f.top_n, u.reported(900).1), (s.measured, 0, Source::Measured));
        // Two copies, two pieces each: the newer valid one; a torn save
        // (its first piece only) keeps the last.
        use crate::storage::copies::copy_of;
        let mut e = [[0xFF; F_LEN]; 2];
        let (r0, l) = pick_features(&e);
        assert_eq!(r0, None);
        let mut seq = l.next_seq;
        let mut cur = None;
        for k in 0..4u16 {
            let new = Features { steps_done: 10 + k, ..f };
            let nb = new.encode(RATED, seq);
            let c = copy_of(seq);
            let mut t = e;
            t[c][..48].copy_from_slice(&nb[..48]);
            assert_eq!(pick_features(&t).0, cur, "torn");
            e[c] = nb;
            let (r, l) = pick_features(&e);
            assert_eq!(r, Some((RATED, new)));
            cur = r;
            seq = l.next_seq;
        }
    }

    /// Fade by loss of lithium: `Q_top` shrinks, `Q_low` stays. A pack of
    /// 295 Ah losing 25 Ah over 700 days (0.36 % a month: faster than LFP
    /// in home storage, 1-4 % a year), a step result every 2 days (+-1.5 %
    /// of the capacity), an anchor estimate spanning 80 % every 10 days
    /// (+-2 %): the SOH reported follows the true capacity within 1 % once
    /// 7 results are in, and never moves more than the slew limit allows.
    #[test]
    fn ageing_by_lithium_loss() {
        let noise = |k: u32, pct: f64| [0.0, 1.0, -1.0, 0.5, -0.5, 0.8, -0.8][k as usize % 7] * pct / 100.0;
        let q_low = 194.0;
        let cap = |d: u32| 295.0 - 25.0 * d.min(700) as f64 / 700.0;
        let mut s = Soh::new(RATED);
        let (mut last, mut n_top) = (0u16, 0);
        for d in 0..800u32 {
            let now = T0 + d * DAY;
            let c = cap(d);
            if d % 2 == 0 {
                top(&mut s, (c - q_low) * (1.0 + noise(d / 2, 1.5) * c / (c - q_low)), 250, now, 990);
                n_top += 1;
            }
            if d % 10 == 5 {
                s.estimate((c * (1.0 + noise(d / 10, 2.0)) * 1000.0) as i32, NOM, 200, 220, 800, Some(now));
            }
            for h in 0..24 {
                s.tick(Some(now + h * 3600));
            }
            let (soh, src) = s.reported(990);
            if last != 0 {
                assert!(soh.abs_diff(last) <= 1, "day {d}: {last} -> {soh}");
            }
            last = soh;
            if n_top >= 7 {
                assert_eq!(src, Source::Step);
                let truth = ((c / 0.29) as u16).min(1000);
                assert!(soh.abs_diff(truth) <= 10, "day {d}: SOH {soh}, true {truth}, target {:?}, q_low {:?}, top {:?}", s.target_raw(), s.f.q_low(), s.f.top_median());
            }
        }
        assert!(last < 940);
    }

    /// Fade by loss of graphite: `Q_low` shrinks, `Q_top` stays; only the
    /// anchors see it, through the `Q_low` calibrations (the last 5): the
    /// SOH follows within 2 % by the end, with the anchors' lag.
    #[test]
    fn ageing_by_graphite_loss() {
        let q_top = 100.0;
        let cap = |d: u32| 290.0 - 20.0 * d.min(100) as f64 / 100.0;
        let mut s = Soh::new(RATED);
        for d in 0..240u32 {
            let now = T0 + d * DAY;
            if d % 2 == 0 {
                top(&mut s, q_top, 250, now, 1000);
            }
            if d % 10 == 5 {
                s.estimate((cap(d) * 1000.0) as i32, NOM, 200, 220, 800, Some(now));
            }
            for h in 0..24 {
                s.tick(Some(now + h * 3600));
            }
        }
        let truth = (cap(240) / 0.29) as u16;
        assert!(s.reported(1000).0.abs_diff(truth) <= 20, "{} vs {truth}", s.reported(1000).0);
    }
}

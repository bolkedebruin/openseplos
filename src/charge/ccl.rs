//! Charge current limits that allow for the cell's resistance (not in C).
//!
//! DVCC's charge curve (`derating::ChargeCurve`) cuts the current by the
//! highest cell's **raw** voltage: the backstop, a C-rate of the rated
//! capacity by the room below the cell stop (1C from 100 mV below it down,
//! 0.3C at 50 mV, 0.1C at 10 mV, 0 at the stop: 3435-3535 mV on the real
//! pack; C's curve, 100 % of 200 A up to 3420 mV, 0 at 3550, before
//! 2026-12-06 and in the `c-limits` build). Under current a cell
//! reads high by I x R (about 1 mΩ per cell with its connections: ~100 mV
//! at 100 A), so a curve on the raw voltage cuts the current while the
//! cells are far from full. This module gives DVCC (`charge::dvcc`) what
//! replaces it, from the resistances the balancing learner measures
//! (`outputs::balance_learn`):
//!
//! - **The compensated curve**: the backstop's shape on each cell's voltage
//!   less I x R of that cell (the average cell's R for the temperature band
//!   now, plus the cell's relative R), only while charging, the correction
//!   at most [`CAP_MV`], fading to 0 as the cell nears the top-cell target
//!   (at and above it the curve is the backstop on the raw voltage).
//!
//!   DVCC's own taper to the cell OVP (`dvcc::cell_voltage_charge_derating`,
//!   linear from 200 mV below OVP) takes the same compensated voltage. On
//!   the raw voltage (before 2026-12-06; IR mode off) it starts at 3400 mV
//!   on the development pack (OVP 3600 mV) and held the charge at ~144 A of the
//!   configured 180 A on the plateau (`dvcc_sim`).
//! - **The state-of-power limit**: per cell the largest current that keeps
//!   it at or below the cell stop less [`SOP_MARGIN_MV`] once the
//!   polarization has settled, from its open-circuit voltage (the cell
//!   less I x R) and the EKF's polarization still to come.
//! - **The cold limit** ([`COLD_CRATE`]): a C-rate cap by the lowest cell
//!   temperature against lithium plating, from the rated capacity.
//!
//! The resistance is used only when it is believed ([`RModel`]): per
//! temperature band and per cell a state, Learning (fewer than 9 windows
//! of this run: after a restart the stored median is not enough),
//! Active or Rejected (out of range, inconsistent windows, a warmer band
//! reading higher than a colder one), and a changed value only after it
//! held [`CHANGE_WINDOWS`] windows. Otherwise the limit is the backstop on
//! the raw voltage. The learner drops a window in which any cell bled,
//! for all cells. The last band (from 35 °C) applies R learned near 35 °C
//! to hotter cells: an overestimate, within the cap. Whatever was learned:
//! nothing exceeds the backstop
//! [`CAP_MV`] lower (the backstop itself from the top-cell target up) nor
//! the configured current; the cell stop, OVP, the cells-full latch and
//! the top-cell CVL regulation stay on the raw voltage.
//!
//! Design, parameters and test results: `src/comms/can/VICTRON_CVL.md`
//! ("Charge limits that allow for the cell's resistance") and
//! `src/charge/CCL_TESTPLAN.md`.

use crate::charge::derating::ChargeCurve;
use crate::config::status_bits::{ambient, current, soc_balance, temperature, voltage};
use crate::config::types::BmsRuntimeState;
use crate::outputs::balance_learn::{t_band, Learned, MAX_CELLS, T_BANDS, UNKNOWN_I16};
use crate::shared::Shared;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

/// The most the compensated curve takes off a cell's voltage (mV).
pub const CAP_MV: u16 = 30;
/// A band or the cells' relative resistances count from this many windows
/// of this run (the learner keeps the median of the last 9; after a
/// restart the stored median is one of them until 9 new ones push it out,
/// `Learned::r_abs_fresh`, `Learned::r_fresh`).
pub const MIN_WINDOWS: u8 = 9;
/// The range of resistance x capacity believed for one cell with its
/// connections (µΩ·Ah). Basis: large prismatic LFP cells, EVE LF280 (AC
/// 1 kHz ≤ 0.25 mΩ at 280 Ah: 70 mΩ·Ah) and LF304 (AC 0.16 ± 0.05 mΩ, DC
/// 10 s ≤ 1.2 mΩ at 25 °C, 304 Ah: 33..365 mΩ·Ah). The low end is a fresh
/// cell's AC resistance, which nothing measured over minutes can be
/// below; the high end four times the 25 °C DC limit, for the cold (LFP
/// resistance about doubles per 15 °C down) and the busbars.
pub const R_AH_RANGE: (u64, u64) = (30_000, 1_500_000);
/// A band's windows must agree: half their interquartile range at most
/// this share of the median (%).
pub const SPREAD_MAX_PCT: u32 = 25;
/// A cell's relative resistance at most this share of the average cell's
/// (%): a stuck or offset reading gives -100 %.
pub const REL_MAX_PCT: i32 = 50;
/// A band's new value more than this far from the one in use (%) ...
pub const CHANGE_PCT: u32 = 20;
/// ... is used only after it held this many new windows.
pub const CHANGE_WINDOWS: u8 = 3;
/// A band whose resistance is more than this above the next colder band's
/// (%) is not believed (LFP resistance falls with temperature).
pub const NEIGHBOUR_PCT: u32 = 15;
/// A cell's relative resistance rose this far above where it was first
/// believed: a diagnostic (a loosening connection), no limit changes.
/// The larger of this share of the average cell's (%) and the floor (µΩ).
pub const RISE_PCT: i32 = 10;
pub const RISE_MIN_UOHM: i32 = 50;

/// [`RModel`] states.
pub mod state {
    pub const LEARNING: u8 = 0;
    pub const ACTIVE: u8 = 1;
    pub const REJECTED: u8 = 2;
}

/// Why a band or a cell is flagged (bits; [`RModel`]).
pub mod reason {
    /// Outside [`super::R_AH_RANGE`] (band) or [`super::REL_MAX_PCT`] (cell).
    pub const OUT_OF_RANGE: u8 = 1;
    /// The band's windows disagree ([`super::SPREAD_MAX_PCT`]).
    pub const INCONSISTENT: u8 = 2;
    /// The band's value moved more than [`super::CHANGE_PCT`]: the old one
    /// stays until the new one held [`super::CHANGE_WINDOWS`] windows.
    pub const CHANGED_FAST: u8 = 4;
    /// Band: above the next colder band's ([`super::NEIGHBOUR_PCT`]). Cell:
    /// its relative resistance rose ([`super::RISE_PCT`]).
    pub const NEIGHBOUR_OR_RISING: u8 = 8;
}

/// What replaces the backstop on the raw voltage (Modbus 0xA009;
/// `storage::settings`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum IrMode {
    /// Both, the compensated curve and the state-of-power limit, while the
    /// band is Active; else the backstop on the raw voltage.
    Auto = 0,
    /// The backstop on the raw voltage (C's curve there before the
    /// backstop, 2026-12-06).
    Off = 1,
    /// The compensated curve only.
    Compensated = 2,
    /// The state-of-power limit only (under the backstop 30 mV lower).
    StateOfPower = 3,
}

impl IrMode {
    pub fn from_u8(v: u8) -> Option<IrMode> {
        match v {
            0 => Some(IrMode::Auto),
            1 => Some(IrMode::Off),
            2 => Some(IrMode::Compensated),
            3 => Some(IrMode::StateOfPower),
            _ => None,
        }
    }
}

/// No resistance learning now, and no correction (`balance_learn::Sample::
/// paused`, [`limits`]): a failure, any protection (voltage, temperature,
/// current, SOC), the current zero not calibrated.
pub fn learning_paused(rt: &BmsRuntimeState) -> bool {
    use temperature::*;
    let temp = CHARGE_OVER_TEMPERATURE | CHARGE_UNDER_TEMPERATURE | DISCHARGE_OVER_TEMPERATURE | DISCHARGE_UNDER_TEMPERATURE;
    let volt = voltage::CELL_OVER_VOLTAGE | voltage::CELL_UNDER_VOLTAGE | voltage::PACK_OVER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE;
    let amb = ambient::AMBIENT_OVER_TEMPERATURE | ambient::AMBIENT_UNDER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE;
    let cur = current::CHARGE_PROTECTIONS | current::DISCHARGE_PROTECTIONS | current::ZERO_NOT_CALIBRATED;
    rt.failure_flags != 0
        || rt.voltage_flags & volt != 0
        || rt.temperature_flags & temp != 0
        || rt.ambient_flags & amb != 0
        || { rt.current_flags } & cur != 0
        || rt.soc_balance_flags & soc_balance::SOC_LOW_PROTECTION != 0
}

/// One temperature band as [`RModel`] sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Band {
    pub state: u8,
    pub reasons: u8,
    /// The resistance in use (µΩ, the learner's median once it held), 0 = none.
    pub applied: u16,
    /// The spread of its windows (µΩ, 0 = not known).
    pub spread: u16,
    /// New windows since the median moved out of [`CHANGE_PCT`].
    pending: u8,
    /// The learner's window sequence last seen (`Learned::r_abs_seq`,
    /// wrapping: the saturating count would stop telling new windows).
    seen: u16,
}

impl Band {
    const EMPTY: Band = Band { state: state::LEARNING, reasons: 0, applied: 0, spread: 0, pending: 0, seen: 0 };

    /// The low (median - spread) and high (median + spread) resistance,
    /// µΩ, when Active.
    pub fn r_lo_hi(&self) -> Option<(u16, u16)> {
        (self.state == state::ACTIVE).then(|| (self.applied.saturating_sub(self.spread), self.applied.saturating_add(self.spread)))
    }
}

/// Whether the resistance the learner reports is believed (see the module
/// docs), per temperature band and per cell. Updated once a second from
/// `balance_learn::REPORT`.
#[derive(Clone, Copy, Debug)]
pub struct RModel {
    pub bands: [Band; T_BANDS],
    pub cell_state: [u8; MAX_CELLS],
    pub cell_reasons: [u8; MAX_CELLS],
    /// Relative resistance per cell in use (µΩ; 0 for a cell not Active).
    pub rel: [i16; MAX_CELLS],
    pub cells: usize,
    /// (state | reasons << 2) per band then cell at the last [`Self::changes`].
    last: [u8; T_BANDS + MAX_CELLS],
}

impl RModel {
    pub const fn new() -> Self {
        Self {
            bands: [Band::EMPTY; T_BANDS],
            cell_state: [state::LEARNING; MAX_CELLS],
            cell_reasons: [0; MAX_CELLS],
            rel: [0; MAX_CELLS],
            cells: 0,
            last: [0; T_BANDS + MAX_CELLS],
        }
    }

    /// From the learner's report, the rated capacity (cfg+0xB0, Ah x 100;
    /// the range check scales with it) and the band of the temperature now
    /// (the cells' reference). `baseline` (the relative resistance per cell
    /// when it was first believed, [`UNKNOWN_I16`] none; kept in the
    /// EEPROM): a newly believed cell's value is put there. True when
    /// `baseline` changed.
    pub fn update(&mut self, l: &Learned, rated_ah100: u16, band_now: Option<usize>, baseline: Option<&mut [i16; MAX_CELLS]>) -> bool {
        let in_range = |r: u16| {
            let x = r as u64 * rated_ah100 as u64 / 100;
            r > 0 && (R_AH_RANGE.0..=R_AH_RANGE.1).contains(&x)
        };
        for k in 0..T_BANDS {
            let b = &mut self.bands[k];
            let (seq, m) = (l.r_abs_seq[k], l.r_abs_uohm[k]);
            if m == 0 {
                *b = Band { seen: seq, ..Band::EMPTY }; // reset (Modbus 0xA00B) or nothing yet
            }
            // The first value seen (the stored one after a restart), then
            // each new window.
            if m != 0 && (b.applied == 0 || seq != b.seen) {
                let new = seq.wrapping_sub(b.seen).clamp(1, u8::MAX as u16) as u8;
                let near = (m as u32).abs_diff(b.applied as u32) * 100 <= CHANGE_PCT * b.applied as u32;
                if b.applied == 0 || near {
                    b.applied = m;
                    b.pending = 0;
                    b.reasons &= !reason::CHANGED_FAST;
                } else {
                    b.pending = b.pending.saturating_add(new);
                    b.reasons |= reason::CHANGED_FAST;
                    if b.pending >= CHANGE_WINDOWS {
                        b.applied = m;
                        b.pending = 0;
                    }
                }
                b.seen = seq;
            }
            b.spread = l.r_abs_spread_uohm[k];
        }
        let enough = |k: usize| l.r_abs_count[k] >= MIN_WINDOWS;
        for k in 0..T_BANDS {
            let colder = if k > 0 && enough(k - 1) { Some(self.bands[k - 1]) } else { None };
            let b = &mut self.bands[k];
            let r = b.applied as u32;
            let mut why = b.reasons & reason::CHANGED_FAST;
            if !in_range(b.applied) {
                why |= reason::OUT_OF_RANGE;
            }
            if b.spread as u32 * 100 > SPREAD_MAX_PCT * r {
                why |= reason::INCONSISTENT;
            }
            if let Some(c) = colder.filter(|c| in_range(c.applied)) {
                if r * 100 > c.applied as u32 * (100 + NEIGHBOUR_PCT) {
                    why |= reason::NEIGHBOUR_OR_RISING;
                }
            }
            b.reasons = why;
            // Learning until 9 windows of this run are in the median: after
            // a restart the learner's median is the stored value and the
            // few new windows (`Learned::r_abs_fresh`).
            b.state = if l.r_abs_fresh[k] < MIN_WINDOWS || b.applied == 0 || b.spread == 0 {
                b.reasons = why & reason::CHANGED_FAST;
                state::LEARNING
            } else if why & !reason::CHANGED_FAST != 0 {
                state::REJECTED
            } else {
                state::ACTIVE
            };
        }
        // The cells against the band now, else the Active band with the
        // most windows.
        let active = |k: usize| self.bands[k].state == state::ACTIVE;
        let reference = band_now
            .filter(|&k| k < T_BANDS && active(k))
            .or_else(|| (0..T_BANDS).filter(|&k| active(k)).max_by_key(|&k| l.r_abs_count[k]))
            .map(|k| self.bands[k].applied as i32);
        let n = (l.cells as usize).min(MAX_CELLS);
        self.cells = n;
        let mut changed = false;
        let mut baseline = baseline;
        for c in 0..MAX_CELLS {
            let v = l.r_uohm[c];
            let (mut st, mut why) = (state::LEARNING, 0);
            if let (Some(r_avg), true) = (reference, c < n && v != UNKNOWN_I16 && l.r_fresh >= MIN_WINDOWS) {
                if (v as i32).abs() * 100 > REL_MAX_PCT * r_avg {
                    (st, why) = (state::REJECTED, reason::OUT_OF_RANGE);
                } else {
                    st = state::ACTIVE;
                    if let Some(base) = baseline.as_deref_mut() {
                        if base[c] == UNKNOWN_I16 {
                            base[c] = v;
                            changed = true;
                        } else if v as i32 - base[c] as i32 > RISE_MIN_UOHM.max(r_avg * RISE_PCT / 100) {
                            why = reason::NEIGHBOUR_OR_RISING;
                        }
                    }
                }
            }
            self.cell_state[c] = st;
            self.cell_reasons[c] = why;
            self.rel[c] = if st == state::ACTIVE { v } else { 0 };
        }
        changed
    }

    /// The bands' and cells' (state, reasons) that changed since the last
    /// call, for the log: index < [`T_BANDS`] is a band, else cell
    /// index - [`T_BANDS`].
    pub fn changes(&mut self) -> impl Iterator<Item = (usize, u8, u8)> + '_ {
        let now: [u8; T_BANDS + MAX_CELLS] = core::array::from_fn(|i| {
            let (s, r) = if i < T_BANDS {
                (self.bands[i].state, self.bands[i].reasons)
            } else {
                (self.cell_state[i - T_BANDS], self.cell_reasons[i - T_BANDS])
            };
            s | r << 2
        });
        let last = core::mem::replace(&mut self.last, now);
        (0..T_BANDS + MAX_CELLS).filter(move |&i| last[i] != now[i]).map(move |i| (i, now[i] & 3, now[i] >> 2))
    }

    /// The cells' relative resistance to use, (low, high): an Active cell's
    /// own; for any other cell the lowest and the highest of the Active
    /// ones, with 0 in the range (the safe side for each use). Once a
    /// step, for all cells.
    fn rel_lo_hi(&self) -> [(i32, i32); MAX_CELLS] {
        let (mut lo, mut hi) = (0, 0);
        for k in 0..self.cells.min(MAX_CELLS) {
            if self.cell_state[k] == state::ACTIVE {
                (lo, hi) = (lo.min(self.rel[k] as i32), hi.max(self.rel[k] as i32));
            }
        }
        core::array::from_fn(|c| if self.cell_state[c] == state::ACTIVE { (self.rel[c] as i32, self.rel[c] as i32) } else { (lo, hi) })
    }
}

impl Default for RModel {
    fn default() -> Self {
        Self::new()
    }
}

/// [`limits`]' parameters.
#[derive(Clone, Copy)]
pub struct Config {
    pub ir: IrMode,
    /// DVCC's charge curve (`DvccConfig::charge_curve`: the backstop); None:
    /// no curve, nothing here.
    pub curve: Option<ChargeCurve>,
    /// The top-cell target (`DvccConfig::top_cell_target_mv`): the
    /// correction fades to 0 there, so at and above it nothing exceeds the
    /// curve on the raw voltage.
    pub top_target_mv: u16,
    /// The state-of-power limit keeps every cell at or below this (mV).
    pub sop_target_mv: u16,
    /// The configured charge current (0.1 A): the most it asks for.
    pub max_da: u16,
}

/// [`limits`]' inputs.
#[derive(Clone, Copy)]
pub struct Inputs<'a> {
    /// The cells in series (mV).
    pub cells_mv: &'a [u16],
    /// Pack current, 0.1 A, + = charge.
    pub current_da: i16,
    /// The cells' mean temperature (0.1 °C), when known: the band.
    pub temp_mean_dc: Option<i16>,
    /// [`learning_paused`] or a stale AFE: no correction.
    pub paused: bool,
    /// The polarization still to come at this current (0.1 mV; the EKF's
    /// R1·I - V_rc, `soc::system::POLARIZATION`); clamped to 0..[`PEND_MAX_MV`].
    pub pending_dmv: i16,
}

/// What [`limits`] gives (0.1 A; `u16::MAX` = no limit).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Out {
    /// The curve (the backstop) on the raw highest cell.
    pub raw: u16,
    /// The curve on the compensated cells (= `raw` when not in force).
    pub comp: u16,
    /// The state-of-power limit (`u16::MAX` when not in force), and the
    /// most it may be: the curve at the raw voltage less the cap (fading at
    /// the top-cell target), at most the configured current.
    pub sop: u16,
    pub sop_cap: u16,
    /// The cold limit ([`cold_limit_da`]; `u16::MAX` none or off).
    pub cold: u16,
    /// What DVCC takes in place of the curve on the raw voltage.
    pub curve: u16,
    /// What is in force ([`mode`]).
    pub mode: u8,
    /// The band used (0xFF none) and its low / high resistance (µΩ).
    pub band: u8,
    pub r_lo: u16,
    pub r_hi: u16,
    /// The cell (0-based) whose compensated voltage set `comp`, and the
    /// correction taken off it (mV).
    pub comp_cell: u8,
    pub comp_mv: u16,
    /// That cell's compensated voltage (mV), for DVCC's taper to the cell
    /// OVP; 0 when the compensated curve is not in force (the raw voltage).
    pub v_comp_mv: u16,
    /// The cell (0-based) whose state-of-power limit is lowest.
    pub sop_cell: u8,
}

impl Out {
    pub const NONE: Out = Out {
        raw: u16::MAX,
        comp: u16::MAX,
        sop: u16::MAX,
        sop_cap: u16::MAX,
        cold: u16::MAX,
        curve: u16::MAX,
        mode: mode::RAW,
        band: 0xFF,
        r_lo: 0,
        r_hi: 0,
        comp_cell: 0,
        comp_mv: 0,
        v_comp_mv: 0,
        sop_cell: 0,
    };
}

/// [`Out::mode`]: what replaces the curve on the raw voltage now (bit 0
/// the compensated curve, bit 1 the state-of-power limit).
pub mod mode {
    /// The curve (the backstop) on the raw voltage (mode off, band not
    /// Active, paused).
    pub const RAW: u8 = 0;
    pub const COMPENSATED: u8 = 1;
    pub const SOP: u8 = 2;
    pub const BOTH: u8 = 3;
}

/// The state-of-power limit holds the highest cell this far below the
/// cell stop (mV): above the top-cell target, so the CVL regulation stays
/// the first to act, at the near-stop threshold (`dvcc::CELL_STOP_MARGIN_MV`
/// is 10), so a cell held there still floats after `cell_stop_hold_secs`.
pub const SOP_MARGIN_MV: u16 = 5;
/// [`Runner`] passes a decrease of the state-of-power limit on only when
/// it is more than this (0.1 A).
pub const SOP_DEADBAND_DA: u16 = 20;
/// The polarization still to come is taken as at most this (mV).
pub const PEND_MAX_MV: i64 = 50;

/// The limits from the cells, the current and the resistance model (see
/// the module docs). Integer arithmetic only: no input makes it NaN, and
/// one out of range gives the curve on the raw voltage or 0, never more.
pub fn limits(cfg: &Config, inp: &Inputs, model: &RModel) -> Out {
    let cells = &inp.cells_mv[..inp.cells_mv.len().min(MAX_CELLS)];
    let (raw_cell, raw_max) = cells.iter().copied().enumerate().max_by_key(|&(_, v)| v).unwrap_or((0, 0));
    let Some(curve) = cfg.curve else { return Out::NONE };
    let raw = curve.limit_da(raw_max);
    let band = inp.temp_mean_dc.map(t_band);
    let lo_hi = band.and_then(|k| model.bands[k].r_lo_hi()).filter(|&(lo, _)| lo > 0);
    let mut out = Out {
        raw,
        comp: raw,
        curve: raw,
        band: band.map_or(0xFF, |k| k as u8),
        r_lo: lo_hi.map_or(0, |x| x.0),
        r_hi: lo_hi.map_or(0, |x| x.1),
        comp_cell: raw_cell as u8,
        ..Out::NONE
    };
    let Some((r_lo, r_hi)) = lo_hi else { return out };
    if cfg.ir == IrMode::Off || inp.paused || raw_max == 0 {
        return out;
    }
    let i = inp.current_da as i64;
    // The correction fades to 0 at the top-cell target.
    let fade = |v: u16| cfg.top_target_mv.saturating_sub(v) as i64;
    let cap = |v: u16| if i > 0 { (CAP_MV as i64).min(fade(v)) } else { 0 };
    let pend_uv = (inp.pending_dmv as i64).clamp(0, PEND_MAX_MV * 10) * 100;
    let mut worst = (raw_cell, 0, 0u16);
    let mut sop = (raw_cell, i64::MAX);
    let rel = model.rel_lo_hi();
    for (c, &v) in cells.iter().enumerate() {
        // The low resistance for the correction and the open-circuit
        // voltage while charging (less correction, a higher OCV); the high
        // one for the step to the target and the OCV while discharging.
        let lo = (r_lo as i64 + rel[c].0 as i64).max(0);
        let hi = (r_hi as i64 + rel[c].1 as i64).max(1);
        // 0.1 A x µΩ / 10_000 = mV.
        let corr = (i * lo / 10_000).min(cap(v)).max(0) as u16;
        let vc = v - corr.min(v);
        if vc > worst.1 {
            worst = (c, vc, corr);
        }
        // State of power: the OCV (µV; 0.1 A x µΩ / 10 = µV), then the
        // current that brings the cell to the target once the polarization
        // has settled (µV / µΩ = A, x 10 = 0.1 A).
        let ocv = v as i64 * 1000 - i * if i > 0 { lo } else { hi } / 10;
        let room = cfg.sop_target_mv as i64 * 1000 - ocv - pend_uv;
        let imax = if room <= 0 { 0 } else { room * 10 / hi };
        if imax < sop.1 {
            sop = (c, imax);
        }
    }
    out.comp = curve.limit_da(worst.1);
    out.comp_cell = worst.0 as u8;
    out.comp_mv = worst.2;
    // Never above the curve the cap allows (the curve on the raw voltage
    // from the top-cell target up), nor the configured current.
    let envelope = curve.limit_da(raw_max.saturating_sub(cap(raw_max) as u16));
    out.sop_cell = sop.0 as u8;
    out.sop_cap = envelope.min(cfg.max_da);
    let sop = sop.1.clamp(0, out.sop_cap as i64) as u16;
    (out.curve, out.sop, out.mode) = match cfg.ir {
        IrMode::Compensated => (out.comp, u16::MAX, mode::COMPENSATED),
        IrMode::StateOfPower => (envelope, sop, mode::SOP),
        _ => (out.comp, sop, mode::BOTH),
    };
    if out.mode & mode::COMPENSATED != 0 {
        out.v_comp_mv = worst.1;
    }
    out
}

/// The IR mode in force ([`IrMode`] as u8; Modbus 0xA009, kept in the
/// EEPROM, `storage::settings`).
pub static IR_MODE: AtomicU8 = AtomicU8::new(IrMode::Auto as u8);
/// The cold limit: 0 on (the default), 1 off (Modbus 0xA00A, kept with
/// [`IR_MODE`]).
pub static COLD_MODE: AtomicU8 = AtomicU8::new(0);

/// The cold charge limit (lithium plating): the most C-rate (‰ of the
/// rated capacity per hour) by the lowest cell temperature (0.1 °C),
/// linear between the points; none from the last one up, 0 below 0 °C.
///
/// Generic LFP, not fitted to a pack, and conservative: cell datasheets
/// allow charging from 0 °C (EVE LF280: 0-55 °C, at most 1C from 0 to 45
/// °C), but the warning signs of plating at low temperature lead battery
/// makers to recommend less in the cold (a 12.8 V 300 Ah LFP battery,
/// S12-300LFP datasheet: 0.2C at 0-10 °C, 0.5C at 10-35 °C). Here 0.1C at
/// 0 °C, 0.2C at 5 °C, 0.5C at 10 °C, 1C at 15 °C. DVCC's temperature
/// window (`dvcc::temperature_charge_derating`, 0 A at the config's
/// charge low alarm, full 10 °C above) is a share of the configured
/// current and stays; the lower of the two applies.
pub const COLD_CRATE: [(i16, u32); 4] = [(0, 100), (50, 200), (100, 500), (150, 1000)];

/// [`COLD_CRATE`] as a current (0.1 A) for `rated_ah100` (cfg+0xB0, Ah x
/// 100); `u16::MAX` from the last point up, or with no capacity.
pub fn cold_limit_da(min_temp_dc: i16, rated_ah100: u16) -> u16 {
    let t = &COLD_CRATE;
    if rated_ah100 == 0 || min_temp_dc >= t[t.len() - 1].0 {
        return u16::MAX;
    }
    if min_temp_dc < t[0].0 {
        return 0;
    }
    let mut permille = t[0].1;
    for w in t.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if min_temp_dc < t1 {
            permille = c0 + (c1 - c0) * (min_temp_dc - t0) as u32 / (t1 - t0) as u32;
            break;
        }
    }
    // Ah x 100 x ‰ / 10_000 = 0.1 A.
    (rated_ah100 as u32 * permille / 10_000).min(u16::MAX as u32 - 1) as u16
}

/// The CAN task's part (`comms::can::task::Limits`): the model and the
/// limits, once a DVCC step. Also run by `examples/ccl_replay.rs`.
pub struct Runner {
    pub model: RModel,
    pub out: Out,
    /// The EKF's polarization used in the last step (0.1 mV): V_rc, and
    /// what is still to come (`soc::system::POLARIZATION`).
    pub v_rc_dmv: i16,
    pub pending_dmv: i16,
}

impl Runner {
    pub const fn new() -> Self {
        Self { model: RModel::new(), out: Out::NONE, v_rc_dmv: 0, pending_dmv: 0 }
    }

    /// One step: the model from the learner's report `l`, then the limits
    /// from the runtime (the cells, the current rt+0x02, the mean cell
    /// temperature rt+0x12), DVCC's config (`d`: the cells, the curve, the
    /// top-cell target, the cell stop, the configured current) and the
    /// EKF's `polarization` (`soc::system::POLARIZATION`); `rated_ah100`
    /// cfg+0xB0; `afe_stale` (`measure::afe::STALE`). `baseline`: see
    /// [`RModel::update`]. Then [`Self::apply`] puts the result into
    /// DVCC's inputs.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        rt: &BmsRuntimeState,
        l: &Learned,
        d: &crate::charge::dvcc::DvccConfig,
        rated_ah100: u16,
        afe_stale: bool,
        polarization: u32,
        baseline: Option<&mut [i16; MAX_CELLS]>,
    ) -> bool {
        let temp_mean_dc = match rt.avg_temperature {
            0 => None,
            k => Some(crate::measure::ntc::k10_to_dc(k)),
        };
        let changed = self.model.update(l, rated_ah100, temp_mean_dc.map(t_band), baseline);
        let cells = rt.cell_voltages; // a copy: the struct is packed
        let n = (d.cells_in_series as usize).clamp(1, MAX_CELLS);
        let cfg = Config {
            ir: IrMode::from_u8(IR_MODE.load(Ordering::Relaxed)).unwrap_or(IrMode::Auto),
            curve: d.charge_curve,
            top_target_mv: if d.top_cell_target_mv == 0 { d.cell_stop_mv.saturating_sub(15) } else { d.top_cell_target_mv },
            sop_target_mv: d.cell_stop_mv.saturating_sub(SOP_MARGIN_MV),
            max_da: d.max_charge_current,
        };
        (self.v_rc_dmv, self.pending_dmv) = ((polarization >> 16) as i16, polarization as i16);
        let inp = Inputs {
            cells_mv: &cells[..n],
            // rt+0x02 (10 mA -> 0.1 A): the 2 s mean, as rt+0x8B, but 0
            // while the pack state is not charging or discharging, the
            // second in which the cell chain holds the voltages back
            // (`ccl_scenarios::current_and_voltage_skew`: rt+0x8B here took
            // I x R off a voltage that did not carry it yet).
            current_da: rt.pack_current / 10,
            temp_mean_dc,
            paused: afe_stale || learning_paused(rt),
            pending_dmv: self.pending_dmv,
        };
        let last_sop = self.out.sop;
        self.out = limits(&cfg, &inp, &self.model);
        // A decrease of the state-of-power limit by at most SOP_DEADBAND_DA
        // is not passed on: it follows the current and the cells' noise,
        // and each decrease holds DVCC's CCL for 30 s (replay: twice the
        // decreases of C's curve, in force then, without it). At most that
        // much above it, never above its cap; a rise passes at once (DVCC
        // ramps it).
        let s = self.out.sop;
        if last_sop != u16::MAX && s != u16::MAX && s > 0 && s < last_sop && last_sop - s <= SOP_DEADBAND_DA {
            self.out.sop = last_sop.min(self.out.sop_cap);
        }
        self.out.cold = match rt.min_temperature {
            0 => u16::MAX, // no NTC read yet
            _ if COLD_MODE.load(Ordering::Relaxed) != 0 => u16::MAX,
            k => cold_limit_da(crate::measure::ntc::k10_to_dc(k), rated_ah100),
        };
        changed
    }

    /// DVCC's inputs with this step's limits.
    pub fn apply(&self, mut i: crate::charge::dvcc::DvccInputs) -> crate::charge::dvcc::DvccInputs {
        i.ccl_curve_da = self.out.curve;
        i.ccl_sop_da = self.out.sop;
        i.ccl_cold_da = self.out.cold;
        i.ovp_taper_mv = self.out.v_comp_mv;
        i
    }
}

/// The relative resistance per cell when it was first believed (µΩ,
/// [`UNKNOWN_I16`] none): the reference for "resistance rising" (a
/// loosening connection). Kept in the EEPROM ([`Record`]); written by the
/// CAN task (only once [`LOADED`]), cleared by the reset (0xA00B,
/// [`reset_resistance`]).
pub static BASELINE: Shared<[i16; MAX_CELLS]> = Shared::new([UNKNOWN_I16; MAX_CELLS]);

/// Modbus 0xA00B (forget the resistances, e.g. after a busbar repair):
/// only a request; the BMS task carries it out ([`reset_resistance`]).
pub fn request_reset() {
    crate::outputs::balance_learn::RESET_REQ.store(true, Ordering::Release);
}

/// The BMS task, each pass: a requested reset, whole, in one synchronous
/// step: the learner forgets, the baselines go, the learner's report
/// (`balance_learn::REPORT`, what the CAN task's model reads) follows, and
/// the record is saved. True when it ran. (Review 2026-12-06: the Modbus
/// task cleared the baselines at once and the learner forgot only at the
/// BMS task's next pass; a CAN step in between took the old relative
/// resistances as new baselines, and the save kept them.)
pub fn reset_resistance(learner: &mut crate::outputs::balance_learn::Learner) -> bool {
    use crate::outputs::balance_learn::{REPORT, RESET_REQ};
    if !RESET_REQ.swap(false, Ordering::AcqRel) {
        return false;
    }
    learner.reset_resistance();
    BASELINE.set([UNKNOWN_I16; MAX_CELLS]);
    REPORT.set(*learner.learned());
    SAVE_REQ.store(true, Ordering::Release);
    // The SOH's resistance baselines go too (`soc::aging`).
    crate::soc::soh::RESISTANCE_RESET.store(true, Ordering::Release);
    true
}
/// The record was read at start-up (the persist task): the CAN task may
/// set baselines, and a save does not overwrite one not read.
pub static LOADED: AtomicBool = AtomicBool::new(false);
/// A mode or a baseline changed: the persist task writes [`Record`].
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);

/// The persist task: the copy to write when a save is due ([`SAVE_REQ`],
/// only once [`LOADED`]), with its sequence number (`storage::copies`);
/// then [`saved`] with how it went.
pub fn take_save(seq: u32) -> Option<[u8; RECORD_LEN]> {
    (LOADED.load(Ordering::Acquire) && SAVE_REQ.swap(false, Ordering::AcqRel)).then(|| Record::now().encode(seq))
}

/// The write of [`take_save`]'s record: a failed one is tried again at the
/// persist task's next pass (with what is in force then).
pub fn saved(ok: bool) {
    if !ok {
        SAVE_REQ.store(true, Ordering::Release);
    }
}

/// The EEPROM record (not in C): 48 bytes, kept twice ([`COPY_ADDRS`],
/// `storage::copies`), in the unused tails of history slots 8 and 11
/// (`storage::history`: bytes 80..128 of each slot are OpenSeplos's; the
/// map is there): "CL", version 1, the IR mode (0xA009), the cold mode
/// (0xA00A), 0, the baselines (16 x i16 LE) to byte 38; the trailer
/// (`storage::copies`): the save's sequence number (u32 LE) at 38, the
/// CRC-32 of bytes 0..42 at 42; 0 at 46; a check byte
/// (`storage::check_byte`) at 47. The modes are not in the settings record
/// (`storage::settings`): its 8 bytes are all used, and its reserved bits
/// make an older build run no bank.
///
/// Builds before the second copy wrote copy 0 only, with 0 in 38..47 and
/// the check byte: a start takes it when neither copy is valid
/// ([`pick`]) and writes copy 1; older builds read the new copy 0 by its
/// check byte as before.
pub const COPY_ADDRS: [u16; 2] = [8 * 128 + 80, 11 * 128 + 80];
pub const RECORD_LEN: usize = 48;
const RECORD_VERSION: u8 = 1;
/// Where the trailer ends: the check byte stays last, for older builds.
const TRAILER_END: usize = 46;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    pub ir_mode: u8,
    pub cold_mode: u8,
    pub baseline: [i16; MAX_CELLS],
}

impl Record {
    pub const DEFAULT: Record = Record { ir_mode: IrMode::Auto as u8, cold_mode: 0, baseline: [UNKNOWN_I16; MAX_CELLS] };

    /// What is in force now.
    pub fn now() -> Record {
        Record { ir_mode: IR_MODE.load(Ordering::Relaxed), cold_mode: COLD_MODE.load(Ordering::Relaxed), baseline: BASELINE.get() }
    }

    /// The copy saved with this sequence number (`storage::copies`).
    pub fn encode(&self, seq: u32) -> [u8; RECORD_LEN] {
        let mut b = [0u8; RECORD_LEN];
        b[..5].copy_from_slice(&[b'C', b'L', RECORD_VERSION, self.ir_mode, self.cold_mode]);
        for c in 0..MAX_CELLS {
            b[6 + 2 * c..8 + 2 * c].copy_from_slice(&self.baseline[c].to_le_bytes());
        }
        crate::storage::copies::seal(&mut b[..TRAILER_END], seq);
        b[RECORD_LEN - 1] = crate::storage::check_byte(&b[..RECORD_LEN - 1]);
        b
    }

    /// None for an erased or foreign block, a bad check, another version
    /// or a mode no build sets.
    pub fn decode(b: &[u8; RECORD_LEN]) -> Option<Record> {
        if b[..3] != [b'C', b'L', RECORD_VERSION] || b[RECORD_LEN - 1] != crate::storage::check_byte(&b[..RECORD_LEN - 1]) {
            return None;
        }
        IrMode::from_u8(b[3])?;
        if b[4] > 1 {
            return None;
        }
        Some(Record { ir_mode: b[3], cold_mode: b[4], baseline: core::array::from_fn(|c| i16::from_le_bytes([b[6 + 2 * c], b[7 + 2 * c]])) })
    }

    /// The record to use of the two copies read at start-up, and what the
    /// read found (`storage::copies::load`).
    pub fn pick(c: &[[u8; RECORD_LEN]; 2]) -> (Option<Record>, crate::storage::copies::Loaded) {
        let l = crate::storage::copies::load(c, TRAILER_END, |b| Record::decode(b).is_some());
        (l.copy.and_then(|k| Record::decode(&c[k])), l)
    }

    /// Put it in force (the persist task, at start-up).
    pub fn apply(&self) {
        IR_MODE.store(self.ir_mode, Ordering::Relaxed);
        COLD_MODE.store(self.cold_mode, Ordering::Relaxed);
        BASELINE.set(self.baseline);
    }
}

/// The report for Modbus FC04 0xA060 ([`REPORT_LEN`] words, layout in
/// `comms::modbus::REGISTERS.md`), written by the CAN task after each DVCC
/// step; all 0 (version 0) while DVCC does not run.
pub const REPORT_LEN: usize = 0x48;
pub static REPORT: Shared<[u16; REPORT_LEN]> = Shared::new([0; REPORT_LEN]);

/// [`report`]'s binding codes (word 3): the DVCC limiters 0-4
/// (`dvcc::ccl_part`), then these.
pub mod binding {
    /// The backstop on the raw voltage (C's curve before 2026-12-06).
    pub const BACKSTOP: u16 = 5;
    /// The backstop's shape on the compensated voltage.
    pub const COMPENSATED: u16 = 6;
    pub const SOP: u16 = 7;
    pub const COLD: u16 = 8;
    /// The CCL sent is 0 by a hard stop (`can::limits::gate_limits`:
    /// protection, failure, cells-full latch, start-up, stale AFE).
    pub const HARD_STOP: u16 = 9;
    /// The CCL sent is below the target: it rises at its ramp, or holds
    /// after a decrease.
    pub const RAMP: u16 = 10;
    /// C/25 for the rest of a due full charge's absorption, after the
    /// top-cell regulation (`dvcc::regulated_absorption_ccl`).
    pub const REGULATED: u16 = 11;
}

/// The report words: DVCC's limiters (`parts`, `dvcc::ccl_part` order),
/// the CCL sent (after the hard stops), the runner's step, the learner's
/// rejected windows, the modes, the bands' resistance in use and the
/// baselines.
pub fn report(r: &Runner, parts: &[u16; crate::charge::dvcc::CCL_PARTS], sent: u16, l: &Learned, baseline: &[i16; MAX_CELLS]) -> [u16; REPORT_LEN] {
    let mut w = [0u16; REPORT_LEN];
    let (k, target) = parts.iter().copied().enumerate().min_by_key(|&(_, v)| v).unwrap_or((0, 0));
    let o = &r.out;
    let code = match k as u16 {
        5 if o.curve == o.raw => binding::BACKSTOP,
        5 => binding::COMPENSATED,
        6 => binding::SOP,
        7 => binding::COLD,
        8 => binding::REGULATED,
        k => k,
    };
    let code = if sent == 0 && target > 0 {
        binding::HARD_STOP
    } else if sent < target {
        binding::RAMP
    } else {
        code
    };
    let m = &r.model;
    let mut summary = 0;
    for b in 0..T_BANDS {
        let band = &m.bands[b];
        w[0x16] |= (band.state as u16) << (2 * b);
        w[0x17 + b / 4] |= (band.reasons as u16 & 0xF) << (4 * (b % 4));
        w[0x26 + b] = band.applied;
        w[0x40 + b] = band.spread;
        if band.state == state::REJECTED {
            summary |= 1;
        }
        if band.reasons & reason::CHANGED_FAST != 0 {
            summary |= 8;
        }
    }
    for c in 0..MAX_CELLS {
        w[0x19 + c / 8] |= (m.cell_state[c] as u16) << (2 * (c % 8));
        w[0x1B + c / 4] |= (m.cell_reasons[c] as u16 & 0xF) << (4 * (c % 4));
        w[0x2E + c] = baseline[c] as u16;
        if m.cell_state[c] == state::REJECTED {
            summary |= 2;
        }
        if m.cell_reasons[c] & reason::NEIGHBOUR_OR_RISING != 0 {
            summary |= 4;
        }
    }
    // Each limiter as it can take effect: at most the configured current
    // (which DVCC already holds to the board's rating), so a pack-scaled
    // value (the backstop at 1C of 290 Ah, the cold limit) never shows more
    // than the hardware carries. `u16::MAX` (not in force) stays as it is.
    // The binding code above is from the uncapped values.
    let max = parts[0];
    let shown = |v: u16| if v == u16::MAX { v } else { v.min(max) };
    w[..0x16].copy_from_slice(&[
        1,
        sent,
        target,
        code,
        parts[0],
        shown(parts[1]),
        shown(parts[2]),
        shown(parts[3]),
        shown(parts[4]),
        shown(o.raw),
        shown(o.comp),
        shown(o.sop),
        shown(o.cold),
        o.mode as u16,
        if o.band == 0xFF { 0xFFFF } else { o.band as u16 },
        o.r_lo,
        o.r_hi,
        o.comp_cell as u16 + 1,
        o.comp_mv,
        if o.sop == u16::MAX { 0 } else { o.sop_cell as u16 + 1 },
        r.v_rc_dmv as u16,
        r.pending_dmv as u16,
    ]);
    w[0x1F] = summary;
    w[0x20..0x24].copy_from_slice(&l.rejected);
    w[0x24] = IR_MODE.load(Ordering::Relaxed) as u16;
    w[0x25] = COLD_MODE.load(Ordering::Relaxed) as u16;
    w
}

impl Default for Runner {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The development pack's backstop: stop 3535 mV, 290 Ah (1C 290 A).
    pub(crate) const BACKSTOP: ChargeCurve = ChargeCurve::Backstop { stop_mv: 3535, full_da: 2900 };

    /// A learner report: `cells` cells, every band given gets `r` µΩ
    /// with 9 windows and a 5 % spread, the relative resistances `rel`.
    pub(crate) fn learned(cells: usize, bands: &[(usize, u16)], rel: &[i16]) -> Learned {
        let mut l = Learned { cells: cells as u8, r_windows: 9, r_fresh: 9, ..Learned::EMPTY };
        for &(k, r) in bands {
            l.r_abs_uohm[k] = r;
            l.r_abs_count[k] = 9;
            l.r_abs_seq[k] = 9;
            l.r_abs_fresh[k] = 9;
            l.r_abs_spread_uohm[k] = r / 20;
        }
        for (c, &v) in rel.iter().enumerate() {
            l.r_uohm[c] = v;
        }
        l
    }

    pub(crate) fn model(l: &Learned) -> RModel {
        let mut m = RModel::new();
        m.update(l, 29_000, Some(2), None);
        m
    }

    pub(crate) fn cfg() -> Config {
        Config { ir: IrMode::Auto, curve: Some(BACKSTOP), top_target_mv: 3520, sop_target_mv: 3530, max_da: 1800 }
    }

    fn inp(cells: &[u16], current_da: i16) -> Inputs<'_> {
        Inputs { cells_mv: cells, current_da, temp_mean_dc: Some(120), paused: false, pending_dmv: 0 }
    }

    #[test]
    fn band_states() {
        let mut l = learned(16, &[(2, 1000)], &[0; 16]);
        let mut m = model(&l);
        assert_eq!(m.bands[2].state, state::ACTIVE);
        assert_eq!(m.bands[2].r_lo_hi(), Some((950, 1050)));
        assert_eq!(m.bands[3].state, state::LEARNING);
        // Too few windows (of this run): Learning.
        l.r_abs_fresh[2] = 8;
        let mut m2 = RModel::new();
        m2.update(&l, 29_000, Some(2), None);
        assert_eq!(m2.bands[2].state, state::LEARNING);
        // Spread too large: Rejected, inconsistent.
        (l.r_abs_count[2], l.r_abs_fresh[2]) = (10, 10);
        l.r_abs_spread_uohm[2] = 300;
        m.update(&l, 29_000, Some(2), None);
        assert_eq!((m.bands[2].state, m.bands[2].reasons), (state::REJECTED, reason::INCONSISTENT));
        // Out of the R x Ah range: 30 µΩ on 290 Ah = 8.7 mΩ·Ah.
        let l = learned(16, &[(2, 30)], &[0; 16]);
        assert_eq!(model(&l).bands[2].reasons, reason::OUT_OF_RANGE);
        let l = learned(16, &[(2, 6000)], &[0; 16]);
        assert_eq!(model(&l).bands[2].state, state::REJECTED);
        // A warmer band reading higher than the colder one.
        let l = learned(16, &[(2, 1000), (3, 1200)], &[0; 16]);
        let m = model(&l);
        assert_eq!((m.bands[2].state, m.bands[3].state, m.bands[3].reasons), (state::ACTIVE, state::REJECTED, reason::NEIGHBOUR_OR_RISING));
        let l = learned(16, &[(2, 1000), (3, 900)], &[0; 16]);
        assert_eq!(model(&l).bands[3].state, state::ACTIVE);
    }

    /// A band that jumps: the old value stays for 2 windows, the new one
    /// is used from the third.
    #[test]
    fn a_jump_holds_three_windows() {
        let mut l = learned(16, &[(2, 1000)], &[0; 16]);
        let mut m = model(&l);
        for (w, want) in [(10, 1000), (11, 1000), (12, 1500)] {
            l.r_abs_uohm[2] = 1500;
            l.r_abs_spread_uohm[2] = 60;
            (l.r_abs_count[2], l.r_abs_seq[2]) = (w, w as u16);
            m.update(&l, 29_000, Some(2), None);
            assert_eq!(m.bands[2].applied, want, "window {w}");
            assert_ne!(m.bands[2].reasons & reason::CHANGED_FAST, 0);
            assert_eq!(m.bands[2].state, state::ACTIVE);
        }
        l.r_abs_uohm[2] = 1450;
        (l.r_abs_count[2], l.r_abs_seq[2]) = (13, 13);
        m.update(&l, 29_000, Some(2), None);
        assert_eq!((m.bands[2].applied, m.bands[2].reasons), (1450, 0));
        // A reset (count back to 0): Learning, nothing applied.
        let l = Learned { cells: 16, ..Learned::EMPTY };
        m.update(&l, 29_000, Some(2), None);
        assert_eq!((m.bands[2].state, m.bands[2].applied), (state::LEARNING, 0));
    }

    /// Cells: a relative resistance beyond half the average cell's (a stuck
    /// reading gives -100 %) is Rejected; a rise from the baseline flagged.
    #[test]
    fn cell_states_and_rising() {
        let mut rel = [0i16; 16];
        rel[3] = -1000; // stuck: no resistance at all
        rel[5] = 300;
        let l = learned(16, &[(2, 1000)], &rel);
        let mut m = RModel::new();
        let mut base = [UNKNOWN_I16; 16];
        assert!(m.update(&l, 29_000, Some(2), Some(&mut base)));
        assert_eq!((m.cell_state[3], m.cell_reasons[3]), (state::REJECTED, reason::OUT_OF_RANGE));
        assert_eq!((m.cell_state[5], base[5], base[3]), (state::ACTIVE, 300, UNKNOWN_I16));
        let mut rel2 = rel;
        rel2[5] = 420; // +120 µΩ: above 10 % of 1000
        let l2 = learned(16, &[(2, 1000)], &rel2);
        assert!(!m.update(&l2, 29_000, Some(2), Some(&mut base)));
        assert_eq!((m.cell_state[5], m.cell_reasons[5], base[5]), (state::ACTIVE, reason::NEIGHBOUR_OR_RISING, 300));
        let ch: Vec<_> = m.changes().collect();
        assert!(ch.contains(&(T_BANDS + 5, state::ACTIVE, reason::NEIGHBOUR_OR_RISING)), "{ch:?}");
        assert_eq!(m.changes().count(), 0);
    }

    /// 100 A, 1 mΩ per cell: the raw highest cell 3480 mV gives the
    /// backstop 107.3 A (55 mV below the stop); compensated by the 30 mV
    /// cap, 3450 mV: 229.1 A.
    #[test]
    fn compensated_curve_at_high_current() {
        let l = learned(16, &[(2, 1000)], &[0; 16]);
        let m = model(&l);
        let cells = [3480u16; 16];
        let o = limits(&cfg(), &inp(&cells, 1000), &m);
        assert_eq!((o.raw, o.comp, o.curve, o.mode, o.comp_mv), (1073, 2291, 2291, mode::BOTH, 30));
        // 20 A: 19 mV (the low resistance, 950 µΩ).
        let o = limits(&cfg(), &inp(&cells, 200), &m);
        assert_eq!(o.comp_mv, 19);
        // Not charging, off, paused, no band: the backstop on the raw voltage.
        for (c, i, p, t) in [(cfg(), -500, false, Some(120)), (Config { ir: IrMode::Off, ..cfg() }, 1000, false, Some(120)),
                             (cfg(), 1000, true, Some(120)), (cfg(), 1000, false, Some(220)), (cfg(), 1000, false, None)] {
            let o = limits(&c, &Inputs { cells_mv: &cells, current_da: i, temp_mean_dc: t, paused: p, pending_dmv: 0 }, &m);
            assert_eq!(o.curve, 1073);
        }
    }

    /// At and above the top-cell target, never more than the backstop on
    /// the raw voltage.
    #[test]
    fn no_more_than_raw_at_the_top() {
        let l = learned(16, &[(2, 1000)], &[0; 16]);
        let m = model(&l);
        for top in 3480..3560u16 {
            let mut cells = [3400u16; 16];
            cells[7] = top;
            let o = limits(&cfg(), &inp(&cells, 1500), &m);
            if top >= 3520 {
                assert_eq!(o.curve, o.raw, "{top}");
            }
            assert!(o.curve >= o.raw);
            assert!(o.comp_mv <= CAP_MV && o.comp_mv as i32 <= (3520 - top as i32).max(0), "{top}: {o:?}");
        }
    }

    /// The cell whose compensated voltage is highest binds: a cell with a
    /// high relative resistance reads high only for its I x R.
    #[test]
    fn the_cell_with_more_resistance() {
        let mut rel = [0i16; 16];
        rel[4] = 400;
        let l = learned(16, &[(2, 800)], &rel);
        let m = model(&l);
        let mut cells = [3420u16; 16];
        cells[4] = 3435; // 15 mV more at 40 A = 375 µΩ more
        cells[9] = 3428; // runs ahead
        // 20 A: cell 4 3435 - 20 x 1160 µΩ = 3412; cell 9 3428 - 20 x
        // 760 µΩ = 3413 binds.
        let o = limits(&cfg(), &inp(&cells, 200), &m);
        assert_eq!((o.comp_cell, o.comp_mv), (9, 15));
    }

    /// State of power at 100 A on the plateau, 1 mΩ ± 5 %: the OCV is
    /// 3450 - 100 A x 950 µΩ = 3355 mV, 175 mV below the target 3530: 175
    /// mV / 1050 µΩ = 166.6 A more than nothing; under the cap's curve
    /// (the backstop at 3420 mV, 290 A) and the configured 180 A.
    #[test]
    fn state_of_power_on_the_plateau() {
        let l = learned(16, &[(2, 1000)], &[0; 16]);
        let m = model(&l);
        let cells = [3450u16; 16];
        let o = limits(&cfg(), &inp(&cells, 1000), &m);
        assert_eq!((o.sop, o.mode), (1666, mode::BOTH));
        // The polarization still to come at this current (10 mV) lowers it.
        let o = limits(&cfg(), &Inputs { pending_dmv: 100, ..inp(&cells, 1000) }, &m);
        assert_eq!(o.sop, 1571);
        // Near the top: 3510 at 20 A, OCV 3510 - 19 = 3491, (3530 - 3491)
        // / 1050 µΩ = 37.1 A; the backstop 10 mV lower (the cap fades)
        // 65.2 A, on the raw voltage 50.7 A.
        let mut cells = [3400u16; 16];
        cells[6] = 3510;
        let o = limits(&cfg(), &inp(&cells, 200), &m);
        assert_eq!((o.sop, o.sop_cell, o.raw, o.curve, o.sop_cap), (371, 6, 507, 652, 652));
        // At the top-cell target: the backstop on the raw voltage (36.2 A)
        // is the most; the state of power (27.6 A) is below it.
        cells[6] = 3520;
        let o = limits(&cfg(), &inp(&cells, 200), &m);
        assert_eq!((o.sop, o.raw, o.curve, o.sop_cap), (276, 362, 362, 362));
        // Above the target: less than the current now.
        cells[6] = 3540;
        let o = limits(&cfg(), &inp(&cells, 200), &m);
        assert!(o.sop < 200, "{o:?}");
    }

    /// A runaway cell with 0.4 mΩ more than the others binds the state of
    /// power.
    #[test]
    fn state_of_power_binds_on_the_cell_with_more_resistance() {
        let mut rel = [-25i16; 16];
        rel[11] = 400;
        let l = learned(16, &[(2, 900)], &rel);
        let m = model(&l);
        let mut cells = [3380u16; 16];
        cells[11] = 3440;
        let o = limits(&cfg(), &inp(&cells, 1200), &m);
        assert_eq!(o.sop_cell, 11);
        // OCV 3440 - 120 x 1255 µΩ = 3289.4; (3530 - 3289.4) / 1345 = 178.9 A.
        assert_eq!(o.sop, 1788);
    }

    /// Corrupt inputs never give more: a huge polarization is clamped (50
    /// mV), a negative one is 0, no or a zero resistance gives the backstop
    /// on the raw voltage, no cells nothing, a paused BMS the backstop on
    /// the raw voltage.
    #[test]
    fn corrupt_inputs() {
        let l = learned(16, &[(2, 1000)], &[0; 16]);
        let m = model(&l);
        let cells = [3450u16; 16];
        let base = limits(&cfg(), &inp(&cells, 1000), &m);
        for p in [i16::MAX, 500] {
            let o = limits(&cfg(), &Inputs { pending_dmv: p, ..inp(&cells, 1000) }, &m);
            assert_eq!(o.sop, 1190, "{p}"); // (175 - 50) mV / 1050 µΩ
        }
        let o = limits(&cfg(), &Inputs { pending_dmv: i16::MIN, ..inp(&cells, 1000) }, &m);
        assert_eq!(o.sop, base.sop);
        for r in [0u16, 1, u16::MAX] {
            let l = learned(16, &[(2, r)], &[0; 16]);
            let o = limits(&cfg(), &inp(&cells, 1000), &model(&l));
            assert_eq!((o.curve, o.sop, o.mode), (o.raw, u16::MAX, mode::RAW), "R {r}");
        }
        let o = limits(&cfg(), &inp(&[], 1000), &m);
        assert_eq!((o.curve, o.sop), (2900, u16::MAX), "no cells: the curve at 0 mV, no state of power");
        let o = limits(&cfg(), &Inputs { paused: true, ..inp(&cells, 1000) }, &m);
        assert_eq!((o.curve, o.sop), (2291, u16::MAX));
        // A NaN polarization from the EKF reads 0.
        let mut ekf = crate::soc::ekf::SocEkf::new();
        ekf.init_from_soc(500);
        assert_eq!(crate::soc::system::polarization_word(&ekf, 0), 0);
        // (`polarization_word` converts with `as`: NaN 0, inf saturates.)
        assert_eq!([f32::NAN, f32::INFINITY, -f32::INFINITY].map(|x| (x * 10.0) as i16), [0, i16::MAX, i16::MIN]);
        // Every cell voltage (from 0: a highest cell of 1-29 mV while
        // charging underflowed the cap's envelope) and current: never
        // above the configured current, never above the backstop 30 mV
        // lower; from the top-cell target up never above the backstop on
        // the raw voltage, 0 from the cell stop up.
        for v in (0..3700).step_by(7) {
            for i in (-2000..2000).step_by(97) {
                let o = limits(&cfg(), &inp(&[v; 16], i), &m);
                let env = BACKSTOP.limit_da(v.saturating_sub(CAP_MV));
                assert!(o.sop == u16::MAX || o.sop <= 1800.min(env));
                assert!(o.curve >= o.raw && o.curve <= env && o.raw == BACKSTOP.limit_da(v));
                if v >= 3520 {
                    assert!(o.curve == o.raw && (o.sop == u16::MAX || o.sop <= o.raw), "{v} {i}: {o:?}");
                }
                if v >= 3535 {
                    assert!(o.curve == 0 && (o.sop == u16::MAX || o.sop == 0), "{v} {i}: {o:?}");
                }
            }
        }
    }

    /// The modes: off is the backstop on the raw voltage; compensated only
    /// no state of power; state of power only under the cap's curve.
    #[test]
    fn modes() {
        let l = learned(16, &[(2, 1000)], &[0; 16]);
        let m = model(&l);
        let cells = [3470u16; 16];
        let at = |ir| limits(&Config { ir, ..cfg() }, &inp(&cells, 1000), &m);
        let (off, comp, sop, both) = (at(IrMode::Off), at(IrMode::Compensated), at(IrMode::StateOfPower), at(IrMode::Auto));
        assert_eq!((off.curve, off.sop, off.mode), (off.raw, u16::MAX, mode::RAW));
        assert_eq!((comp.curve, comp.sop, comp.mode), (comp.comp, u16::MAX, mode::COMPENSATED));
        assert_eq!((sop.curve, sop.mode), (BACKSTOP.limit_da(3440), mode::SOP));
        assert_eq!((both.curve, both.sop), (comp.curve, sop.sop));
        assert!(off.raw < comp.comp);
    }

    /// The cold limit on 290 Ah: 0 below 0 °C, 29 A at 0, 58 A at 5,
    /// 145 A at 10, 217.5 A at 12.5, none from 15 °C; 0 Ah: none.
    #[test]
    fn cold_limit() {
        let at = |t| cold_limit_da(t, 29_000);
        assert_eq!([-200, -1, 0, 25, 50, 100, 125, 149, 150, 400].map(at), [0, 0, 290, 435, 580, 1450, 2175, 2871, u16::MAX, u16::MAX]);
        assert_eq!(cold_limit_da(0, 0), u16::MAX);
        assert_eq!(cold_limit_da(100, 10_000), 500, "100 Ah at 10 °C: 0.5C");
        assert_eq!(cold_limit_da(140, u16::MAX), (65_535u32 * 900 / 10_000) as u16);
    }

    #[test]
    fn record_round_trip() {
        let mut r = Record { ir_mode: 3, cold_mode: 1, ..Record::DEFAULT };
        r.baseline[4] = -120;
        assert_eq!(Record::decode(&r.encode(7)), Some(r));
        assert_eq!(Record::decode(&Record::DEFAULT.encode(0)), Some(Record::DEFAULT));
        assert_eq!(Record::decode(&[0xFF; RECORD_LEN]), None);
        let mut b = r.encode(1);
        b[10] ^= 1;
        assert_eq!(Record::decode(&b), None, "bad check");
        let mut b = Record { ir_mode: 4, ..r }.encode(1);
        b[RECORD_LEN - 1] = crate::storage::check_byte(&b[..RECORD_LEN - 1]);
        assert_eq!(Record::decode(&b), None, "a mode no build sets");
    }

    /// A record of a build before the second copy (0 in 38..47) is taken
    /// when neither copy is valid; saves alternate; a save cut short at any
    /// byte leaves the one before; older builds read the new copies.
    #[test]
    fn copies_and_the_old_record() {
        use crate::storage::copies::{copy_of, Loaded};
        let old_build = |r: &Record| {
            let mut b = r.encode(0);
            b[38..47].fill(0);
            b[47] = crate::storage::check_byte(&b[..47]);
            b
        };
        let mut r0 = Record { ir_mode: 2, cold_mode: 1, ..Record::DEFAULT };
        r0.baseline[3] = 140;
        let mut e = [old_build(&r0), [0xFF; RECORD_LEN]];
        assert_eq!(Record::pick(&e), (Some(r0), Loaded { copy: Some(0), next_seq: 1, copy_needed: true }));
        let mut cur = r0;
        let mut seq = 1;
        for n in 1..6i16 {
            let mut new = cur;
            new.baseline[n as usize] = 100 + n;
            let k = copy_of(seq);
            let b = new.encode(seq);
            for cut in 0..RECORD_LEN {
                let mut t = e;
                t[k][..cut].copy_from_slice(&b[..cut]);
                let (rt, lt) = Record::pick(&t);
                // From byte 46 on the record and its trailer are complete,
                // only the older builds' check byte may be stale: the new
                // record if that matches by chance, else the one before.
                if cut < TRAILER_END || rt != Some(new) {
                    assert_eq!((rt, lt.next_seq), (Some(cur), seq), "cut at {cut}");
                }
            }
            e[k] = b;
            let (rt, lt) = Record::pick(&e);
            assert_eq!((rt, lt.copy, lt.copy_needed), (Some(new), Some(k), n == 1));
            // An older build's decode is this one without the trailer:
            // version, modes and check byte.
            assert!(Record::decode(&e[0]).is_some(), "an older build reads copy 0");
            cur = new;
            seq = lt.next_seq;
        }
        assert_eq!(Record::pick(&[[0xFF; RECORD_LEN]; 2]).0, None);
    }

    /// Finding 5 (review 2026-12-06): a failed EEPROM write is tried again
    /// at the next pass (the request was cleared before the write and not
    /// set again).
    #[test]
    fn a_failed_save_is_tried_again() {
        let _g = crate::shared::test_statics(); // SAVE_REQ, LOADED, BASELINE
        LOADED.store(true, Ordering::Release);
        SAVE_REQ.store(true, Ordering::Release);
        assert!(take_save(1).is_some());
        assert!(take_save(1).is_none(), "one write per request");
        saved(false);
        assert_eq!(take_save(1).map(|b| Record::decode(&b).is_some()), Some(true), "tried again");
        saved(true);
        assert!(take_save(2).is_none());
        // Not before the record was read.
        SAVE_REQ.store(true, Ordering::Release);
        LOADED.store(false, Ordering::Release);
        assert!(take_save(2).is_none());
        SAVE_REQ.store(false, Ordering::Release);
    }

    #[test]
    fn report_words() {
        let mut rel = [0i16; 16];
        rel[2] = -600; // rejected
        let mut l = learned(16, &[(2, 1000)], &rel);
        l.rejected = [3, 1, 4, 0];
        let mut r = Runner::new();
        r.model = model(&l);
        let cells = [3450u16; 16];
        r.out = limits(&cfg(), &inp(&cells, 1000), &r.model);
        r.v_rc_dmv = -5;
        let mut base = [UNKNOWN_I16; 16];
        base[1] = 30;
        // DVCC: max 180 A, the curve (compensated) 290 A, SoP 166.6 A binds.
        let parts = [1800, 1800, 1800, 1800, 1800, r.out.curve, r.out.sop, u16::MAX, u16::MAX];
        let w = report(&r, &parts, 1666, &l, &base);
        assert_eq!(&w[..4], &[1, 1666, 1666, binding::SOP]);
        // The backstop on the raw and compensated voltage (229.1 / 290 A)
        // shown at most the configured 180 A; the binding code is from the
        // uncapped values.
        assert_eq!((r.out.raw, r.out.comp), (2291, 2900));
        assert_eq!((w[9], w[10], w[11], w[12], w[13], w[14]), (1800, 1800, 1666, u16::MAX, mode::BOTH as u16, 2));
        assert_eq!((w[15], w[16], w[0x14]), (950, 1050, (-5i16) as u16));
        assert_eq!(w[0x16], 1 << 4, "band 2 active, the others learning");
        assert_eq!((w[0x19] >> 4) & 3, state::REJECTED as u16, "cell 3");
        assert_eq!((w[0x1B] >> 8) & 0xF, reason::OUT_OF_RANGE as u16);
        assert_eq!((w[0x1F], &w[0x20..0x24]), (2, &[3, 1, 4, 0][..]));
        assert_eq!((w[0x28], w[0x2F], w[0x2E], w[0x42]), (1000, 30, 0x8000, 50));
        // Sent below the target: ramp; 0 with a target: a hard stop.
        assert_eq!(report(&r, &parts, 900, &l, &base)[3], binding::RAMP);
        assert_eq!(report(&r, &parts, 0, &l, &base)[3], binding::HARD_STOP);
        let raw = [1800, 1800, 1800, 1800, 1800, 1000, u16::MAX, u16::MAX, u16::MAX];
        r.out.curve = r.out.raw;
        assert_eq!(report(&r, &raw, 1000, &l, &base)[3], binding::BACKSTOP);
        // C/25 after the regulation in a due full charge.
        let reg = [1800, 1800, 1800, 1800, 1800, 2900, u16::MAX, u16::MAX, 116];
        assert_eq!(report(&r, &reg, 116, &l, &base)[3], binding::REGULATED);
    }

    /// The runner's deadband: a state-of-power decrease of up to 2 A is
    /// not passed on, never above its cap; a rise is.
    #[test]
    fn state_of_power_deadband() {
        let l = learned(16, &[(2, 1000)], &[0; 16]);
        let d = crate::comms::can::limits::dvcc_config(&crate::config::types::BmsConfig::c_factory_default(), &crate::storage::settings::Settings::DEFAULT);
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.avg_temperature = 2851; // 12 °C
        rt.min_temperature = 2851;
        // Factory config: SoP target 3480 mV, 80 A, the backstop (stop 3485)
        // above the SoP here.
        rt.cell_voltages = [3445; 16];
        rt.pack_current = 5000; // 50 A
        let mut r = Runner::new();
        r.step(&rt, &l, &d, 29_000, false, 0, None);
        let first = r.out.sop;
        assert!(first < r.out.sop_cap && first > 0, "{:?}", r.out);
        rt.cell_voltages[3] = 3446; // 1 mV: about 1 A less
        r.step(&rt, &l, &d, 29_000, false, 0, None);
        assert_eq!(r.out.sop, first);
        rt.cell_voltages[3] = 3451; // 6 mV: about 6 A less
        r.step(&rt, &l, &d, 29_000, false, 0, None);
        assert!(r.out.sop < first - 20);
        // Above the top-cell target the cap (the backstop on the raw
        // voltage) still holds.
        rt.cell_voltages[3] = 3475; // the factory target is 3470
        r.step(&rt, &l, &d, 29_000, false, 0, None);
        assert!(r.out.sop <= r.out.raw, "{:?}", r.out);
    }
}

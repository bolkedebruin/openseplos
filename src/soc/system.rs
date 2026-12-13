//! The SOC task: the EKF (`soc::ekf`) and the capacity learning
//! (`soc::capacity`) together, every 200 ms.
//!
//! - Start: SOC from the EEPROM capacity record main() loaded (rt+0x04 /
//!   rt+0x06, remaining / full as C 0x0800A894), its full capacity as the
//!   learned one; without a usable record, SOC from the rest voltage.
//! - Inputs: the pack current rt+0x02, the mean of the cells, the mean cell
//!   temperature rt+0x12.
//! - Outputs: SOC rt+0x0A, full / remaining capacity rt+0x04 / rt+0x06
//!   (Ah x 100); cycles rt+0x0E, equivalent full cycles from the total
//!   discharge; SOH rt+0x0C from the measured capacity, or before there is
//!   one from a cycle model on those cycles (`soc::soh`; neither is C's).
//! - Full anchor: the mean cell 50 mV below the charge voltage the BMS
//!   asks for ([`full_anchor_mv`], from the config at every step), the same
//!   value for the EKF's full sync, the capacity learning and the plateau
//!   step ([`SocSystem::set_full_anchor`]).
//! - Also: the cells-full latch sets 100 % ([`SocSystem::cells_full`]); a
//!   capacity written over Modbus restarts from it ([`request_capacity`]);
//!   after a config reload (`config::status_bits::task::RELOAD_SOC`) SOC
//!   restarts from the rest voltage, as C 0x0800D848.
//! - Learned across restarts (`soc::learn`): the standby drain the count
//!   adds (learned at each full sync), the capacity learning's last anchor
//!   and estimate count. The record comes from the persist task at start-up
//!   ([`SocSystem::restore_learned`]); the task publishes
//!   [`SocSystem::snapshot`] every step for saves and Modbus 0xA040.

use core::sync::atomic::{AtomicBool, Ordering};

use crate::soc::capacity::{AnchorState, CapacityTracker};
use crate::config::types::BmsRuntimeState;
use crate::soc::ekf::SocEkf;
use crate::soc::learn::{self, DrainLearner, Record};
use crate::soc::aging::{self, ResistanceIn};
use crate::soc::soh::{self, Soh};
use crate::soc::step::{self, StepTracker};

/// What one [`SocSystem::update`] gives.
#[derive(Clone, Copy, Debug)]
pub struct SocResult {
    /// State of charge in permille (0–1000).
    pub soc_permille: i16,
    /// The cell voltage the model expects now (mV).
    pub predicted_voltage_mv: i16,
    /// SOC uncertainty (1σ), ‰.
    pub uncertainty_permille: i16,
    /// The learned capacity, mAh.
    pub capacity_mah: i32,
    /// The capacity's moving average / rated capacity, ‰ (logged; the SOH
    /// reported is `soc::soh`'s).
    pub soh_permille: i16,
    /// A new capacity was learned in this step.
    pub capacity_updated: bool,
    /// SOC was set to 100 % in this step (full anchor or cells-full latch).
    pub synced: bool,
    /// A new standby drain was learned in this step (mA).
    pub drain_learned: Option<i32>,
}

/// The EKF and the capacity learning, kept in step.
pub struct SocSystem {
    pub ekf: SocEkf,
    pub capacity: CapacityTracker,
    /// The standby drain, learned at full syncs.
    pub learn: DrainLearner,
    /// The SOH from the measured capacity (`soc::soh`).
    pub soh: Soh,
    /// A capacity estimate (mAh), its span's temperatures and its SOC
    /// span (‰), for the SOH at the next [`Self::health`].
    soh_pending: Option<(i32, (i16, i16), i16)>,
    /// The plateau step (`soc::step`) and its last event, for the SOH at
    /// the next [`Self::health`].
    pub step: StepTracker,
    pub step_pending: Option<step::Event>,
    /// No step samples now (`charge::ccl::learning_paused`, a stale AFE):
    /// the task sets it before [`Self::update`].
    pub paused: bool,
    /// The resistance growth's run state (`soc::aging`; the baselines are
    /// in the SOH's features).
    pub growth: aging::Growth,
    /// The features record was restored at this start (confidence bit 8),
    /// and the calendar clock's time at its last save.
    f_restored: bool,
    cal_saved_at: u32,
    /// The cells-full latch (runtime+0xDE bit4) at the last update.
    latched: bool,
    /// Something learned changed since the last [`Self::take_save`].
    save: bool,
}

impl SocSystem {
    /// With the rated capacity (cfg+0xB0, in mAh).
    pub fn new(nominal_capacity_mah: i32) -> Self {
        let mut ekf = SocEkf::new();
        ekf.params.capacity_mah = nominal_capacity_mah;
        Self {
            ekf,
            capacity: CapacityTracker::new(nominal_capacity_mah),
            learn: DrainLearner::new(),
            soh: Soh::new((nominal_capacity_mah / 10).clamp(0, u16::MAX as i32) as u16),
            soh_pending: None,
            step: StepTracker::new(),
            step_pending: None,
            paused: false,
            growth: aging::Growth::new(),
            f_restored: false,
            cal_saved_at: 0,
            latched: false,
            save: false,
        }
    }

    /// The full anchor's voltage (mean cell, mV, [`full_anchor_mv`]) for
    /// the EKF's full sync, the capacity learning's full anchor and the
    /// plateau step's tail: one value, kept in the EKF's parameters
    /// (`BatteryParams::full_anchor_mv`) and handed to the other two at each
    /// [`Self::update`]. True if it changed.
    pub fn set_full_anchor(&mut self, mv: i16) -> bool {
        let changed = self.ekf.params.full_anchor_mv != mv;
        self.ekf.params.full_anchor_mv = mv;
        changed
    }

    /// Start from the rest voltage (mean cell, mV).
    pub fn init_from_ocv(&mut self, cell_voltage_mv: i16, temp_01c: i16) {
        self.ekf.set_temperature(temp_01c);
        self.ekf.init_from_ocv(cell_voltage_mv);
    }

    /// Start from a stored full capacity (mAh), for the EKF and the
    /// capacity learning; false (ignored) outside 50-110 % of rated.
    pub fn restore_capacity(&mut self, capacity_mah: i32) -> bool {
        if self.capacity.restore(capacity_mah) {
            self.ekf.params.capacity_mah = capacity_mah;
            true
        } else {
            false
        }
    }

    /// Start from a known SOC (‰), e.g. the EEPROM record's.
    pub fn init_from_soc(&mut self, soc_permille: i16, temp_01c: i16) {
        self.ekf.set_temperature(temp_01c);
        self.ekf.init_from_soc(soc_permille);
    }

    /// One step, `dt_ms` after the last: the EKF (counting the standby
    /// drain), the drain learning at a full sync, then the capacity
    /// learning on the same count; a new capacity goes straight into the
    /// EKF.
    pub fn update(&mut self, current_ma: i32, cell_voltage_mv: i16, temp_01c: i16, dt_ms: i32) -> SocResult {
        self.ekf.set_temperature(temp_01c);
        self.ekf.params.drain_ma = self.learn.drain_ma;
        // What the EKF counts (µA): the charge efficiency on charge, the
        // drain all the time.
        let eta = if current_ma > 0 { self.ekf.params.efficiency_permille as i64 } else { 1000 };
        let counted_ua = current_ma as i64 * eta - self.learn.drain_ma as i64 * 1000;
        let soc = self.ekf.update(current_ma, cell_voltage_mv, dt_ms);
        let synced = self.ekf.take_synced();
        self.learn.count(current_ma, counted_ua, dt_ms);
        let drain_learned = if synced { self.learn.full_sync(self.ekf.params.capacity_mah) } else { None };
        // A rest anchor from the open-circuit voltage the EKF sees, once its
        // hysteresis follows the charge history.
        let rest_ocv = self.ekf.hysteresis_settled().then(|| self.ekf.rest_ocv_mv(cell_voltage_mv, current_ma));
        self.capacity.temperature(temp_01c);
        // The full anchor's voltage: the EKF's, the one value for all three.
        let full_anchor_mv = self.ekf.params.full_anchor_mv;
        let learned = self.capacity.update_counted(current_ma, counted_ua, cell_voltage_mv, rest_ocv, full_anchor_mv, dt_ms);
        if let Some(capacity_mah) = learned {
            self.ekf.params.capacity_mah = capacity_mah;
            self.soh_pending = Some((self.capacity.last_estimate_mah, self.capacity.last_span_temp, self.capacity.last_span_permille));
        }
        // The plateau step, on the same count and the EKF's open-circuit
        // voltage.
        let si = step::Input {
            full_anchor: self.capacity.full_anchor,
            cell_mv: cell_voltage_mv,
            full_anchor_mv,
            charge_uah: self.capacity.charge_uah(),
            current_ma,
            ocv_mv: self.ekf.rest_ocv_mv(cell_voltage_mv, current_ma),
            temp_01c,
            dt_ms,
            paused: self.paused,
            nominal_mah: self.capacity_nominal_mah(),
        };
        if let Some(e) = self.step.update(&si) {
            self.step_pending = Some(e);
        }
        if learned.is_some() || core::mem::take(&mut self.learn.changed) {
            self.save = true;
        }
        SocResult {
            soc_permille: soc,
            predicted_voltage_mv: self.ekf.predicted_voltage_mv(current_ma),
            uncertainty_permille: self.ekf.soc_uncertainty_permille(),
            capacity_mah: self.capacity.capacity_mah,
            soh_permille: self.capacity.soh_permille,
            capacity_updated: learned.is_some(),
            synced,
            drain_learned,
        }
    }

    /// The record as it stands (`soc::learn`), without the clean flag and
    /// the time (the persist task's).
    pub fn snapshot(&self) -> Record {
        let l = &self.learn;
        let (est, err, secs) = l.last.unwrap_or((learn::NONE_I16 as i32, learn::NONE_I16 as i32 * 10, 0));
        let anchor = self.capacity.anchor_state();
        let iv = l.interval;
        let sat16 = |v: i64| v.clamp(i16::MIN as i64 + 1, i16::MAX as i64) as i16;
        let sat32 = |v: i64| v.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
        Record {
            flags: if iv.is_some() { learn::flag::INTERVAL } else { 0 },
            drain_ma: l.drain_ma.clamp(0, learn::DRAIN_MAX_MA) as u16,
            drain_estimates: l.estimates,
            last_estimate_ma: if l.last.is_some() { sat16(est as i64) } else { learn::NONE_I16 },
            last_error_10mah: if l.last.is_some() { sat16(err as i64 / 10) } else { learn::NONE_I16 },
            last_interval_h10: (secs / 360).min(u16::MAX as u32) as u16,
            capacity_estimates: self.capacity.estimate_count,
            anchor_soc: anchor.map_or(learn::NO_ANCHOR, |a| a.soc_permille as u16),
            anchor_since_mah: anchor.map_or(0, |a| sat32(a.since_uah / 1000)),
            interval_charge_mah: iv.map_or(0, |i| sat32(i.charge_uah / 1000)),
            interval_secs: iv.map_or(0, |i| (i.ms / 1000).min(u32::MAX as u64) as u32),
            interval_discharge_mah: iv.map_or(0, |i| (i.discharge_uah / 1000).min(u32::MAX as u64) as u32),
            epoch: 0,
            last_capacity_ah100: (self.capacity.last_estimate_mah.max(0) / 10).min(u16::MAX as i32) as u16,
        }
    }

    /// The record read at start-up and how much of it holds
    /// (`learn::restore_kind`): the drain and the counts of what was
    /// learned from any valid record; with [`learn::Restore::Full`] also
    /// the open interval and the capacity learning's last anchor. A clean
    /// record is saved again (as not clean) at once, so a crash later does
    /// not bring back counts that are old by then.
    pub fn restore_learned(&mut self, rec: Option<&Record>, kind: learn::Restore) {
        let full = kind == learn::Restore::Full;
        self.learn.restore(rec, full);
        if let Some(r) = rec {
            self.capacity.estimate_count = self.capacity.estimate_count.max(r.capacity_estimates);
            if self.capacity.last_estimate_mah == 0 {
                self.capacity.last_estimate_mah = r.last_capacity_ah100 as i32 * 10;
            }
            if full && r.anchor_soc != learn::NO_ANCHOR {
                self.capacity.restore_anchor(AnchorState {
                    soc_permille: r.anchor_soc.min(1000) as i16,
                    since_uah: r.anchor_since_mah as i64 * 1000,
                });
            }
            if r.flags & learn::flag::CLEAN != 0 {
                self.save = true;
            }
        }
        self.ekf.params.drain_ma = self.learn.drain_ma;
    }

    /// The SOH records read at start-up (`soc::soh`: v1, features): in
    /// force if they are for this rated capacity; what was found of each.
    pub fn restore_soh(&mut self, rec: Option<&Soh>, f: Option<&(u16, soh::Features)>) -> (soh::Restore, soh::Restore) {
        let (s, kind) = Soh::restored(rec, self.soh.rated_ah100);
        self.soh = s;
        let fk = self.soh.with_features(f);
        self.f_restored = fk == soh::Restore::Restored;
        self.cal_saved_at = self.soh.f.cal.at;
        (kind, fk)
    }

    /// Forget the capacity estimate of the last [`Self::update`] before the
    /// SOH takes it (a replay: an estimate across a recording gap).
    pub fn drop_estimate(&mut self) {
        self.soh_pending = None;
    }

    /// The resistance as the charge limit's model and the learner report
    /// it (`soc::aging::ResistanceIn`), before [`Self::health`]: a band
    /// newly believed takes its baseline.
    pub fn resistance(&mut self, r: &ResistanceIn) {
        if self.growth.update(&mut self.soh.f.band_base, r) {
            self.soh.f_changed = true;
        }
    }

    /// The learned resistances were forgotten (Modbus 0xA00B): so are the
    /// baselines.
    pub fn reset_resistance(&mut self) {
        self.growth.reset(&mut self.soh.f.band_base);
        self.soh.f_changed = true;
    }

    /// "In service since" (days since 2000, 0 unset; Modbus 0xA0DE).
    pub fn in_service(&mut self, days: u16) {
        self.soh.f.cal.in_service = days;
        self.soh.f_changed = true;
    }

    /// The SOH after the last [`Self::update`], at RTC time `now` (s since
    /// 2000, None: not known), with the cycle count (rt+0x0E,
    /// [`soh::equivalent_cycles`]) for the model: a new capacity estimate
    /// goes in (qualified or not), a step result or abort, the calendar
    /// clock counts, the measured SOH moves toward its target.
    pub fn health(&mut self, now: Option<u32>, cycles: u16) -> soh::Report {
        let nominal = self.capacity_nominal_mah();
        let model = soh::model(soh::cycle_model(cycles), aging::calendar_loss(self.soh.f.cal.age_eff_mh()));
        if let Some((mah, (t_min, t_max), span)) = self.soh_pending.take() {
            self.soh.estimate(mah, nominal, t_min, t_max, span, now);
        }
        match self.step_pending.take() {
            Some(step::Event::Done(d)) => self.soh.step_done(&d, now, model),
            Some(step::Event::Aborted(_)) => self.soh.step_aborted(),
            None => {}
        }
        if let Some(t) = now {
            let cal = &mut self.soh.f.cal;
            if cal.advance(t, self.ekf.temp_01c, self.ekf.state.soc_permille) && cal.at.wrapping_sub(self.cal_saved_at) >= 86_400 {
                self.cal_saved_at = cal.at;
                self.soh.f_changed = true;
            }
        }
        self.soh.tick(now);
        let mut r = soh::Report::new(&self.soh, cycles, now);
        r.growth = self.growth.report(&self.soh.f.band_base);
        r.rising_cells = self.growth.now.rising_cells;
        r.step = soh::StepNow { phase: self.step.phase as u8, depth: self.step.depth().clamp(0, u16::MAX as i32) as u16, aborted: self.step.aborted };
        r.confidence = self.soh.confidence(now, r.growth.summary, r.rising_cells, self.f_restored);
        r
    }

    /// The rated capacity the SOH is relative to, mAh.
    fn capacity_nominal_mah(&self) -> i32 {
        self.soh.rated_ah100 as i32 * 10
    }

    /// The SOH records changed: save them (v1, features).
    pub fn take_soh_save(&mut self) -> (bool, bool) {
        (core::mem::take(&mut self.soh.changed), core::mem::take(&mut self.soh.f_changed))
    }

    /// Something learned changed (or a clean record was consumed): save the
    /// record.
    pub fn take_save(&mut self) -> bool {
        core::mem::take(&mut self.save)
    }

    /// The cells-full latch (runtime+0xDE bit4, [`crate::charge::cells_full`]):
    /// SOC 100 % when it sets. Call before [`Self::update`].
    pub fn cells_full(&mut self, latched: bool) {
        if latched && !self.latched {
            self.ekf.sync_full();
        }
        self.latched = latched;
    }

}

// ─── Runtime helpers ─────────────────────────────────────────────────────────

/// The full anchor's voltage (mean cell, mV) from the BMS config: 50 mV
/// below the charge voltage per cell the BMS asks the inverter for
/// (`comms::can::limits::charge_cell_mv`: DVCC's absorption, the rule DVCC
/// itself uses; Seplos's CVL over the cells with `c-limits`), within
/// 3375..=3450 mV (`ekf::full_anchor_mv`). 3450 mV on the development pack
/// (absorption 3500 mV), 3400 mV with Seplos's factory config (cell
/// high-voltage alarm 3500 mV, absorption 3450 mV). The SOC task sets it at
/// every step ([`SocSystem::set_full_anchor`]), so a config written from
/// BMS-Studio moves it at once. In bank mode the system block can set
/// another absorption (`limits::apply_dvcc_block`); the anchor follows the
/// pack's own config.
pub fn full_anchor_mv(cfg: &crate::config::types::BmsConfig) -> i16 {
    crate::soc::ekf::full_anchor_mv(crate::comms::can::limits::charge_cell_mv(cfg))
}

/// (full, remaining) capacity in Ah×100 from capacity (mAh) and SOC (‰).
pub fn capacity_ah100(capacity_mah: i32, soc_permille: i16) -> (u16, u16) {
    let full = (capacity_mah.max(0) / 10).min(u16::MAX as i32);
    let rem = (full as i64 * soc_permille.clamp(0, 1000) as i64 + 500) / 1000;
    (full as u16, rem as u16)
}

/// Initial SOC from the capacity record as C does (0x0800A894):
/// (remaining × 1000 + full/2) / full. `None` if the record is unusable.
pub fn soc_from_record(full_ah100: u16, remaining_ah100: u16) -> Option<i16> {
    if full_ah100 == 0 || remaining_ah100 > full_ah100 {
        return None;
    }
    Some(((remaining_ah100 as u32 * 1000 + full_ah100 as u32 / 2) / full_ah100 as u32) as i16)
}

impl SocSystem {
    /// (current mA, mean cell mV, temperature 0.1 °C) from the runtime
    /// struct: rt+0x02, the mean of the non-zero cells (rt+0x10 if none),
    /// rt+0x12 (25 °C if implausible).
    pub fn read_inputs(rt: &BmsRuntimeState) -> (i32, i16, i16) {
        let current_ma = { rt.pack_current } as i32 * 10;
        let cells: [u16; 16] = { rt.cell_voltages };
        let mut sum = 0i32;
        let mut count = 0i32;
        for &v in &cells {
            if v > 0 {
                sum += v as i32;
                count += 1;
            }
        }
        let avg_mv = if count > 0 {
            (sum / count) as i16
        } else {
            ({ rt.avg_cell_voltage }) as i16
        };

        // Temperature: average cell NTC (rt 0x12) is 0.1 K; the EKF wants
        // 0.1 °C. (Reading the 0.1 K value as °C put the OCV curve ~190 mV
        // low and drove SOC up at rest.) Fall back to 25 °C if implausible.
        let temp_k10 = { rt.avg_temperature } as i32;
        let temp_01c = match temp_k10 - crate::measure::ntc::ZERO_C_K10 as i32 {
            t @ -400..=1000 => t as i16,
            _ => 250,
        };

        (current_ma, avg_mv, temp_01c)
    }

    /// SOC and the capacities to the runtime struct. (rt+0x0C, the SOH, is
    /// [`Self::health`]'s.) From here on the SOC is an estimate
    /// ([`ESTIMATED`]).
    pub fn write_outputs(rt: &mut BmsRuntimeState, result: &SocResult) {
        rt.soc_permille = result.soc_permille;
        ESTIMATED.store(true, Ordering::Release);
        // Remaining/full capacity in Ah×100 (10 mAh), the unit C, the
        // EEPROM record and Modbus 0x1002/0x1003 use.
        let (full, remaining) = capacity_ah100(result.capacity_mah, result.soc_permille);
        rt.full_capacity_ah100 = full;
        rt.remaining_capacity_ah100 = remaining;
    }
}

/// The SOC in rt+0x0A is an estimate: `main` set it from the capacity
/// record at start, or the SOC task wrote its first step. Until then it
/// reads 0 (no record: the task starts from the rest voltage 1 s after the
/// start), and the SOC alarm and protection wait for it
/// (`alarms::current::CurrentState::soc`, IMPROVEMENTS.md 52). Not in C, which starts its SOC
/// from the record too but evaluates the SOC protection on whatever
/// rt+0x0A holds.
pub static ESTIMATED: AtomicBool = AtomicBool::new(false);

/// The EKF's polarization for `charge::ccl` (the CAN task reads it): V_rc
/// (high half) and what is still to come at the current now, R1·I - V_rc
/// (low half), each 0.1 mV as i16. Written by the SOC task only, every
/// 200 ms ([`polarization_word`]); 0 until its first step.
pub static POLARIZATION: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// [`POLARIZATION`]'s word from the EKF at `current_ma` (a NaN reads 0,
/// beyond ±3276 mV saturates; `charge::ccl` clamps it again).
pub fn polarization_word(ekf: &SocEkf, current_ma: i32) -> u32 {
    let (vrc, settled) = ekf.polarization_mv(current_ma);
    let d = |x: f32| (x * 10.0) as i16 as u16 as u32;
    d(vrc) << 16 | d(settled - vrc)
}

/// New full / remaining capacity (Ah x 100) from a Modbus config write:
/// `full << 16 | remaining`, 0 = none. C puts cfg+0xB2/+0xB4 into the
/// capacity record (0x0801239C) and recomputes capacity and SOC from it in
/// apply_config_changes (0x0800A894: SOC = remaining x 1000 / full); the
/// SOC task does the same with its estimator.
pub static CAPACITY_REQ: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Ask the SOC task to restart from these capacities.
pub fn request_capacity(full_ah100: u16, remaining_ah100: u16) {
    let v = (full_ah100 as u32) << 16 | remaining_ah100 as u32;
    CAPACITY_REQ.store(v, core::sync::atomic::Ordering::Release);
}


// ─── Embassy task ────────────────────────────────────────────────────────────

#[cfg(feature = "hal")]
mod hal_task {
    use super::*;
    use crate::config::types::BmsConfig;
    use embassy_time::{Duration, Timer};

    /// The SOC task (see the module docs), every 200 ms.
    #[embassy_executor::task]
    pub async fn soc_task(
        runtime: &'static crate::shared::Shared<BmsRuntimeState>,
        config: &'static crate::shared::Shared<BmsConfig>,
    ) {
        // Rated capacity cfg+0xB0, Ah x 100 -> mAh.
        let nominal_mah = config.with(|c| c.rated_capacity_ah100) as i32 * 10;
        let mut sys = SocSystem::new(if nominal_mah > 0 { nominal_mah } else { crate::board::DEFAULT_CAPACITY_AH as i32 * 1000 });

        // Let the first measurements arrive.
        Timer::after(Duration::from_millis(1000)).await;

        // Start from the EEPROM capacity record main() loaded into rt
        // 0x04/0x06 (Ah×100): its full capacity is the last learned one, and
        // SOC = remaining/full as C computes it. Without a usable record,
        // start from OCV.
        runtime.with(|runtime| {
            let full = { runtime.full_capacity_ah100 };
            let rem = { runtime.remaining_capacity_ah100 };
            if !sys.restore_capacity(full as i32 * 10) && full != 0 {
                defmt::warn!("EEPROM capacity {} (Ah×100) implausible, using rated", full);
            }
            let (_, avg_mv, temp_01c) = SocSystem::read_inputs(runtime);
            match soc_from_record(full, rem) {
                Some(soc) => {
                    sys.init_from_soc(soc, temp_01c);
                    defmt::info!("SOC from EEPROM record: {}/{} → {}‰", rem, full, soc);
                }
                None => {
                    sys.init_from_ocv(avg_mv, temp_01c);
                    defmt::info!("SOC from OCV: {}mV → {}‰", avg_mv, sys.ekf.state.soc_permille);
                }
            }
        });

        // The SOH records `main` read (`soc::soh`); a failed read: nothing
        // saved this run.
        let soh_loaded = match crate::soc::soh::take_restore() {
            Some((rec, f)) => {
                let (kind, fkind) = sys.restore_soh(rec.as_ref(), f.as_ref());
                crate::soc::soh::RESTORED.store(kind as u8, core::sync::atomic::Ordering::Release);
                crate::soc::soh::RESTORED_F.store(fkind as u8, core::sync::atomic::Ordering::Release);
                true
            }
            None => false,
        };

        // Saves of the learned record only after the record was read: a
        // failed read must not lead to an overwrite (`learn::RESTORE`).
        let mut restored = false;
        // Every 200 ms, as `step` counts (dt 200 ms), not 200 ms after it;
        // after a stall of a period or more the missed steps are dropped,
        // not run back to back with no current integrated between them
        // (`platform::cadence`).
        let mut ticker = crate::platform::cadence::Cadence::every(Duration::from_millis(200), 1);
        loop {
            ticker.tick().await;
            crate::platform::watchdog::alive(crate::platform::watchdog::Task::Soc);
            if let Some((rec, kind)) = crate::soc::learn::take_restore() {
                sys.restore_learned(rec.as_ref(), kind);
                restored = true;
                crate::soc::learn::RESTORED.store(kind as u8, core::sync::atomic::Ordering::Release);
                defmt::info!(
                    "SOC learning: {=str}, drain {} mA ({} estimates)",
                    match kind {
                        crate::soc::learn::Restore::Defaults => "no record, defaults",
                        crate::soc::learn::Restore::Learned => "learned values restored, interval and anchor start again",
                        crate::soc::learn::Restore::Full => "restored with interval and anchor",
                    },
                    sys.learn.drain_ma,
                    sys.learn.estimates
                );
            }
            // One synchronous step (`shared`).
            runtime.with(|runtime| config.with(|config| step(&mut sys, runtime, config)));
            crate::soc::learn::REPORT.set(sys.snapshot());
            if sys.take_save() && restored {
                crate::soc::learn::SAVE_REQ.store(true, core::sync::atomic::Ordering::Release);
            }
            let (v1, f) = sys.take_soh_save();
            if v1 && soh_loaded {
                crate::soc::soh::SAVE_REQ.store(true, core::sync::atomic::Ordering::Release);
            }
            if f && soh_loaded {
                crate::soc::soh::SAVE_F_REQ.store(true, core::sync::atomic::Ordering::Release);
            }
        }
    }

    /// What the SOH needs from outside the SOC task, before its step: the
    /// resistance the charge limit believes (`charge::ccl::REPORT`, the
    /// learner's `balance_learn::REPORT`), a reset of it (Modbus 0xA00B),
    /// "in service since" (0xA0DE, at most today).
    fn health_inputs(sys: &mut SocSystem, now: Option<u32>) {
        use core::sync::atomic::Ordering;
        if crate::soc::soh::RESISTANCE_RESET.swap(false, Ordering::AcqRel) {
            sys.reset_resistance();
        }
        let req = crate::soc::soh::IN_SERVICE_REQ.swap(0, Ordering::AcqRel);
        if req != 0 {
            let days = req as u16;
            if now.is_none_or(|t| days as u32 <= t / 86_400) {
                sys.in_service(days);
            }
        }
        let l = crate::outputs::balance_learn::REPORT.with(|l| (l.r_abs_seq, l.r_abs_fresh, l.r_abs_count));
        let r = crate::charge::ccl::REPORT.with(|w| crate::soc::aging::resistance_in(w, l.0, l.1, l.2));
        sys.resistance(&r);
    }

    /// One 200 ms step of the SOC task.
    fn step(sys: &mut SocSystem, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        let (current_ma, avg_mv, temp_01c) = SocSystem::read_inputs(runtime);
        // A capacity written over Modbus (0x1359/0x135A, 0x151B).
        let req = CAPACITY_REQ.swap(0, core::sync::atomic::Ordering::AcqRel);
        if req != 0 {
            let (full, rem) = ((req >> 16) as u16, req as u16);
            sys.restore_capacity(full as i32 * 10);
            if let Some(soc) = soc_from_record(full, rem) {
                sys.init_from_soc(soc, temp_01c);
            }
            defmt::info!("SOC: capacity set to {}/{} (Ah×100)", rem, full);
        }
        // SOC from the cell voltage after a config reload (C 0x0800D848).
        if runtime.task_flags & crate::config::status_bits::task::RELOAD_SOC != 0 {
            runtime.task_flags &= !crate::config::status_bits::task::RELOAD_SOC;
            sys.init_from_ocv(avg_mv, temp_01c);
            defmt::info!("SOC from OCV after a config reload: {}mV → {}‰", avg_mv, sys.ekf.state.soc_permille);
        }
        // The full anchor from the config (DVCC's absorption less 50 mV);
        // a BMS-Studio write moves it at the next step.
        let anchor = full_anchor_mv(config);
        if sys.set_full_anchor(anchor) {
            defmt::info!("SOC full anchor: {} mV", anchor);
        }
        sys.cells_full({ runtime.shutdown_flags } & crate::config::status_bits::shutdown::CELLS_FULL != 0);
        // The plateau step takes no samples while the resistance learning
        // would not (a failure, a protection, a stale AFE).
        sys.paused = crate::measure::afe::STALE.load(core::sync::atomic::Ordering::Relaxed) || crate::charge::ccl::learning_paused(runtime);
        let result = sys.update(current_ma, avg_mv, temp_01c, 200);
        POLARIZATION.store(polarization_word(&sys.ekf, current_ma), core::sync::atomic::Ordering::Relaxed);

        SocSystem::write_outputs(runtime, &result);
        // Cycles (rt+0x0E): equivalent full cycles from the total-discharge
        // counter (rt+0x08) and the rated capacity (cfg+0xB0), where C
        // 0x0800D448 counts 1.25 x those (deliberate, `soc::soh`); the SOH
        // (rt+0x0C) from the measured capacity, else the cycle model on the
        // same cycles (IMPROVEMENTS.md 11).
        let cycles = soh::equivalent_cycles(runtime.total_discharge_10ah, config.rated_capacity_ah100);
        runtime.cycles = cycles;
        let qualified = sys.soh.qualified;
        let now = crate::storage::full_charge::epoch_secs(&crate::storage::rtc::TIME.load());
        health_inputs(sys, now);
        let step_ev = sys.step_pending;
        let health = sys.health(now, cycles);
        runtime.soh_permille = health.soh;
        crate::soc::soh::REPORT.set(health);
        match step_ev {
            Some(crate::soc::step::Event::Done(d)) => defmt::info!(
                "SOH step: Q_top {} permille at {} 0.1C, {} 0.1A; capacity target {} permille",
                d.q_top,
                d.temp_01c,
                d.current_da,
                sys.soh.target_raw().map_or(0, |t| t.0)
            ),
            Some(crate::soc::step::Event::Aborted(why)) => defmt::info!("SOH step: run aborted ({})", why as u8),
            None => {}
        }

        if result.capacity_updated {
            defmt::info!(
                "Capacity updated: {}mAh (estimate {}mAh, {} to {} 0.1°C: {=str}); SOH {}‰ ({=str})",
                result.capacity_mah,
                sys.capacity.last_estimate_mah,
                sys.capacity.last_span_temp.0,
                sys.capacity.last_span_temp.1,
                if sys.soh.qualified != qualified { "qualified" } else { "not qualified, temperature" },
                health.soh,
                if health.source == crate::soc::soh::Source::Measured { "measured" } else { "cycle model" }
            );
        }
        if let Some(drain) = result.drain_learned {
            if let Some((est, err, secs)) = sys.learn.last {
                defmt::info!("SOC drain learned: {} mA (estimate {} mA, count {} mAh off after {} h)", drain, est, err, secs / 3600);
            }
        }
    }
}

#[cfg(feature = "hal")]
pub use hal_task::soc_task;

// ─── Tests ───────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    /// Regression: the emulator pack (cells 3318 mV avg, 0 A, 25 °C stored
    /// as 2982 in 0.1 K) drifted from 80 % to 89.8 % in 15 s because the
    /// 0.1 K temperature was read as 0.1 °C. At rest the EKF must stay
    /// where its OCV table puts 3318 mV (~790 ‰).
    #[test]
    fn rest_soc_does_not_drift_with_kelvin_temperature() {
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.avg_temperature = 2982;
        rt.cell_voltages = [3318; 16];
        let (i_ma, v_mv, t) = SocSystem::read_inputs(&rt);
        assert_eq!((i_ma, v_mv, t), (0, 3318, 251));

        let mut sys = SocSystem::new(200_000);
        sys.init_from_soc(800, t);
        let mut soc = 0;
        for _ in 0..3000 {
            soc = sys.update(i_ma, v_mv, t, 200).soc_permille;
        }
        assert!((780..=805).contains(&soc), "soc {}", soc);
    }

    #[test]
    fn capacity_written_in_ah100() {
        // 200 Ah at 89.8 %: 200.00 Ah full, 179.60 Ah remaining (was Wh)
        assert_eq!(capacity_ah100(200_000, 898), (20000, 17960));
        assert_eq!(capacity_ah100(102_400, 750), (10240, 7680));
    }

    #[test]
    fn initial_soc_and_capacity_from_record_like_c() {
        assert_eq!(soc_from_record(10240, 7680), Some(750));
        assert_eq!(soc_from_record(0, 0), None);
        assert_eq!(soc_from_record(100, 200), None);
        let mut sys = SocSystem::new(200_000);
        assert!(sys.restore_capacity(190_000));
        assert_eq!((sys.ekf.params.capacity_mah, sys.capacity.soh_permille), (190_000, 950));
        // below 50 % of nominal: ignored
        assert!(!sys.restore_capacity(90_000));
        assert_eq!(sys.ekf.params.capacity_mah, 190_000);
    }

    use super::*;
    use crate::soc::ekf::ocv_from_soc_permille;
    use crate::soc::learn::{self, Record};

    #[test]
    fn system_init_and_update() {
        let mut sys = SocSystem::new(200_000);
        sys.init_from_ocv(3326, 250); // ~70% at 25°C

        let r = sys.update(0, 3326, 250, 200);
        assert!(r.soc_permille >= 680 && r.soc_permille <= 720);
        assert_eq!(r.capacity_mah, 200_000);
        assert_eq!(r.soh_permille, 1000);
        assert!(!r.capacity_updated);
    }

    #[test]
    fn system_charge_discharge_cycle() {
        let mut sys = SocSystem::new(200_000);
        sys.init_from_soc(500, 250);

        // Charge
        for _ in 0..500 {
            let v = sys.ekf.predicted_voltage_mv(50_000);
            sys.update(50_000, v, 250, 200);
        }
        let soc_after_charge = sys.ekf.state.soc_permille;
        assert!(soc_after_charge > 500, "SOC should increase: {soc_after_charge}");

        // Discharge
        for _ in 0..1000 {
            let v = sys.ekf.predicted_voltage_mv(-50_000);
            sys.update(-50_000, v, 250, 200);
        }
        let soc_after_discharge = sys.ekf.state.soc_permille;
        assert!(
            soc_after_discharge < soc_after_charge,
            "SOC should decrease: {soc_after_charge} -> {soc_after_discharge}"
        );
    }

    /// The development pack on 2026-12-11, 13 days after its last full
    /// charge: 290 Ah, the count at 81.5 % in the morning, 58.5 Ah of sun at
    /// about 20 A, the cells up to 3.43 V (below the full anchor). The count
    /// reached 100 % at 13:45 with the cells still charging; it holds at
    /// 99.9 % now, the remaining capacity with it, until the cells-full latch
    /// (or the full anchor) shows the pack full.
    #[test]
    fn a_count_that_runs_ahead_holds_at_99_until_the_pack_is_full() {
        let mut sys = SocSystem::new(290_000);
        sys.init_from_soc(815, 120);
        let mut top = 0;
        for k in 0..58_500 * 3600 * 5 / 20_000 {
            // 20 A for 2 h 55 min at 200 ms; the cells from 3.36 to 3.43 V.
            let v = 3360 + (k / 750).min(70) as i16;
            let r = sys.update(20_000, v, 120, 200);
            top = top.max(r.soc_permille);
            assert!(!r.synced);
        }
        assert_eq!(top, 999, "the count alone stops at 99.9 %");
        let (full, rem) = capacity_ah100(sys.ekf.params.capacity_mah, sys.ekf.state.soc_permille);
        assert_eq!((full, rem), (29_000, 28_971));
        // The cells-full latch sets: 100 %.
        sys.cells_full(true);
        let r = sys.update(2_000, 3460, 120, 200);
        assert!(r.synced);
        assert_eq!(r.soc_permille, 1000);
    }

    #[test]
    fn system_capacity_feedback() {
        let mut sys = SocSystem::new(200_000);
        sys.init_from_soc(950, 250);

        // Full anchor (CV tail, held)
        for _ in 0..crate::soc::ekf::FULL_HOLD_MS / 1000 {
            sys.update(5_000, 3500, 250, 1000);
        }

        // Discharge 160 Ah
        for _ in 0..5760 {
            sys.update(-100_000, 3250, 250, 1000);
        }

        // Rest at 20 % → second anchor, capacity estimate
        let v20 = ocv_from_soc_permille(200);
        let mut got_update = false;
        for _ in 0..1860 {
            let r = sys.update(0, v20, 250, 1000);
            if r.capacity_updated {
                got_update = true;
                assert_eq!(sys.ekf.params.capacity_mah, r.capacity_mah);
            }
        }
        assert!(got_update, "Should have produced a capacity update");
    }

    /// Full anchor, `before` Ah out, a restart (`restart`: how much of the
    /// record holds, None: no restart), `after` Ah out, 31 min at rest at
    /// the voltage of 20 % (after a discharge: 8 mV of hysteresis below):
    /// the capacity estimate (mAh), if any.
    fn anchor_run(before: i32, restart: Option<learn::Restore>, after: i32) -> Option<i32> {
        let mut sys = SocSystem::new(200_000);
        sys.init_from_soc(950, 250);
        for _ in 0..crate::soc::ekf::FULL_HOLD_MS / 1000 {
            sys.update(5_000, 3500, 250, 1000); // the full anchor
        }
        for _ in 0..before * 36 {
            sys.update(-100_000, 3250, 250, 1000);
        }
        if let Some(kind) = restart {
            let mut rec = sys.snapshot();
            rec.flags |= learn::flag::CLEAN;
            let rec = Record::decode(&rec.encode(0)).unwrap();
            let soc = sys.ekf.state.soc_permille;
            sys = SocSystem::new(200_000);
            sys.init_from_soc(soc, 250);
            sys.restore_learned(Some(&rec), kind);
            assert!(sys.take_save(), "a clean record is consumed");
        }
        for _ in 0..after * 36 {
            sys.update(-100_000, 3250, 250, 1000);
        }
        let v = ocv_from_soc_permille(200) - 8;
        let mut got = None;
        for _ in 0..1860 {
            if sys.update(0, v, 250, 1000).capacity_updated {
                got = Some(sys.capacity.last_estimate_mah);
            }
        }
        got
    }

    #[test]
    fn capacity_anchor_survives_a_clean_restart() {
        let straight = anchor_run(120, None, 40).expect("estimate without a restart");
        assert!((straight - 200_000).abs() < 3_000, "{straight}");
        // Restarted after 120 of the 160 Ah: the same estimate (to a mAh).
        let restarted = anchor_run(120, Some(learn::Restore::Full), 40).expect("estimate across the restart");
        assert!((restarted - straight).abs() <= 2, "{restarted} vs {straight}");
        // Not clean (or too old): the anchor is gone, no estimate.
        assert_eq!(anchor_run(120, Some(learn::Restore::Learned), 40), None);
        // Right after a restart the hysteresis is not known: no rest anchor
        // until 4 % moved (here 1 % only), so no estimate either.
        assert_eq!(anchor_run(158, Some(learn::Restore::Full), 2), None);
    }

    #[test]
    fn the_drain_is_counted_and_restored() {
        let mut sys = SocSystem::new(290_000);
        sys.init_from_soc(500, 250);
        // Flat part of the curve, at rest: only the drain moves SOC. 24 h
        // of 50 mA is 1.2 Ah, 4.1 ‰ of 290 Ah, at the firmware's 200 ms.
        let v = ocv_from_soc_permille(500);
        for _ in 0..24 * 3600 * 5 {
            sys.update(0, v, 250, 200);
        }
        assert_eq!(sys.ekf.state.soc_permille, 496);
        // A record with a learned drain: in force after the restore.
        let rec = Record { drain_ma: 80, drain_estimates: 3, ..Record::DEFAULT };
        let mut sys = SocSystem::new(290_000);
        sys.init_from_soc(500, 250);
        sys.restore_learned(Some(&rec), learn::Restore::Learned);
        assert!(!sys.take_save(), "nothing to save: not a clean record");
        sys.update(0, v, 250, 200);
        assert_eq!((sys.learn.drain_ma, sys.ekf.params.drain_ma), (80, 80));
        assert_eq!(sys.snapshot().drain_estimates, 3);
    }

    /// Full, 160 Ah out, a rest at 20 %: one estimate (200 Ah of 200) with
    /// the pack at `temp` (0.1 °C) all the way, and `dip` for an hour in
    /// the discharge; what the SOH made of it.
    fn soh_run(sys: &mut SocSystem, temp: i16, dip: i16, now: u32) -> crate::soc::soh::Report {
        sys.init_from_soc(950, temp);
        for _ in 0..crate::soc::ekf::FULL_HOLD_MS / 1000 {
            sys.update(5_000, 3500, temp, 1000);
        }
        for k in 0..5760 {
            sys.update(-100_000, 3250, if (2000..5600).contains(&k) { dip } else { temp }, 1000);
        }
        let v = ocv_from_soc_permille(200) - 8;
        for _ in 0..1860 {
            sys.update(0, v, temp, 1000);
        }
        sys.health(Some(now), 0)
    }

    /// A capacity estimate reaches the SOH with its span's temperatures: a
    /// cold hour in the span is enough to leave it out; three warm ones
    /// switch the SOH from the cycle model to the measured capacity. The
    /// EKF's capacity is the moving average either way.
    #[test]
    fn soh_from_qualified_estimates() {
        use crate::soc::soh::Source;
        let mut sys = SocSystem::new(200_000);
        let r = soh_run(&mut sys, 250, 120, 1_000_000);
        assert_eq!((sys.capacity.estimate_count, r.state.rejected, r.state.qualified), (1, 1, 0));
        assert_eq!(sys.capacity.last_span_temp.0, 120);
        assert_eq!((r.soh, r.source), (1000, Source::CycleModel));
        assert_eq!(sys.take_soh_save(), (true, false), "a rejected estimate is counted and saved");
        for k in 0..3 {
            let r = soh_run(&mut sys, 250, 250, 1_000_000 + k * 86_400);
            assert_eq!(r.state.qualified, k as u16 + 1);
        }
        let r = sys.health(Some(1_300_000), 0);
        assert_eq!(r.source, Source::Measured);
        assert!((r.soh as i32 - 1000).abs() <= 15, "{}", r.soh);
        assert_eq!(sys.ekf.params.capacity_mah, sys.capacity.capacity_mah);
        // A restart: the record restores it; another rating does not.
        let rec = crate::soc::soh::Soh::decode(&sys.soh.encode(3)).unwrap();
        let mut b = SocSystem::new(200_000);
        assert_eq!(b.restore_soh(Some(&rec), None).0, crate::soc::soh::Restore::Restored);
        assert_eq!(b.health(None, 0).soh, r.soh);
        let mut c = SocSystem::new(280_000);
        assert_eq!(c.restore_soh(Some(&rec), None).0, crate::soc::soh::Restore::OtherRating);
        assert_eq!(c.health(None, 0).source, Source::CycleModel);
    }

    /// The plateau step end to end, on a simulated pack whose capacity
    /// fades by loss of lithium (`Q_low` 191 Ah stays, `Q_top` 99 -> 90 ->
    /// 81 Ah) while its resistance grows (x1.0, x1.15, x1.3 of the EKF's
    /// R0): a charge with a CV tail, a discharge at 10 A to 40 %, a rest,
    /// 5 s passes. Every discharge gives a `Q_top` within 10 ‰ of the
    /// truth, and the capacity the SOH moves toward follows the fade
    /// within 10 ‰ once the 7 kept are from the same level.
    #[test]
    fn step_follows_fade_end_to_end() {
        use crate::soc::ekf::{ocv_from_soc_permille, ocv_to_soc_permille};
        use crate::soc::step::{Event, STEP_MV};
        const Q_LOW: f64 = 191.0;
        let at = ocv_to_soc_permille(STEP_MV) as f64;
        // The rest voltage by the charge left (Ah): the table, stretched
        // so that it crosses STEP_MV with Q_LOW left.
        let ocv = |left: f64, q_top: f64| {
            let soc = if left <= Q_LOW { at * left / Q_LOW } else { at + (1000.0 - at) * ((left - Q_LOW) / q_top).min(1.0) };
            ocv_from_soc_permille(soc as i16) as f64
        };
        let mut sys = SocSystem::new(290_000);
        sys.init_from_soc(400, 250);
        let mut t = 1_000_000u32;
        let mut results = 0;
        for (q_top, r_mult) in [(99.0, 1.0), (90.0, 1.15), (81.0, 1.3)] {
            let cap = Q_LOW + q_top;
            let mut left = 0.4 * cap;
            let mut pass = |sys: &mut SocSystem, left: &mut f64, ma: i32, cell: Option<f64>| -> Option<Event> {
                *left += ma as f64 / 1000.0 * 5.0 / 3600.0;
                let hyst = if ma > 0 { 8.0 } else if ma < 0 { -8.0 } else { 0.0 };
                let v = cell.unwrap_or(ocv(*left, q_top) + hyst + 0.48 * r_mult * ma as f64 / 1000.0);
                sys.update(ma, v.round() as i16, 250, 5000);
                t += 5;
                let e = sys.step_pending;
                sys.health(Some(t), 0);
                e
            };
            for _cycle in 0..7 {
                // Bulk at 40 A to 1 Ah short of full, then the CV tail at
                // 3.5 V and 8 A, a rest.
                while left < cap - 1.0 {
                    pass(&mut sys, &mut left, 40_000, None);
                }
                while left < cap {
                    pass(&mut sys, &mut left, 8_000, Some(3500.0));
                }
                for _ in 0..120 {
                    pass(&mut sys, &mut left, 0, None);
                }
                // 10 A down to 40 % of the capacity.
                let mut got = None;
                while left > 0.4 * cap {
                    if let Some(e) = pass(&mut sys, &mut left, -10_000, None) {
                        got = Some(e);
                    }
                }
                let Some(Event::Done(d)) = got else { panic!("Q_top {q_top}: {got:?}") };
                let truth = q_top / 0.29;
                assert!((d.q_top as f64 - truth).abs() <= 10.0, "Q_top {q_top} Ah, R x{r_mult}: {} ‰ vs {truth:.0}", d.q_top);
                results += 1;
                for _ in 0..720 {
                    pass(&mut sys, &mut left, 0, None);
                }
            }
            let (c, src) = sys.soh.target_raw().unwrap();
            let truth = cap / 0.29;
            assert_eq!(src, crate::soc::soh::Source::Step);
            assert!((c as f64 - truth).abs() <= 10.0, "capacity {cap} Ah: target {c} ‰ vs {truth:.0}");
        }
        assert_eq!((results, sys.step.completed, sys.soh.f.steps_done), (21, 21, 21));
    }

    #[test]
    fn system_temperature_changes() {
        // Same rest voltage at 5 °C and 45 °C reads as different SOC once the
        // rest correction applies (20 %: steep part of the curve).
        let v = ocv_from_soc_permille(200);
        let run = |t: i16| {
            let mut sys = SocSystem::new(200_000);
            sys.init_from_soc(200, t);
            let mut soc = 0;
            for _ in 0..2400 {
                soc = sys.update(0, v, t, 1000).soc_permille;
            }
            soc
        };
        let (cold, hot) = (run(50), run(450));
        assert_ne!(cold, hot, "Temperature should affect SOC: cold={cold}, hot={hot}");
    }


    /// A pack on Seplos's factory config (cell high-voltage alarm 3500 mV:
    /// DVCC's absorption 3450 mV, 55.2 V) at the end of a charge: the
    /// inverter holds 55.2 V, the current tapers below C/20, and the mean
    /// cell reads 2-8 mV below 3450 (the inverter regulates at its own
    /// terminals; top-cell regulation lowers the CVL when one cell runs
    /// ahead). The anchor from the config (3400 mV) syncs SOC to 100 % after
    /// the 3 min hold, and the capacity learning and the plateau step take
    /// their full anchor in the same charge. The fixed anchor (3450 mV, as
    /// before 2026-12-11) never sees a sample at 3450 and leaves SOC at the
    /// 99.9 % hold. (The `c-limits` build charges to Seplos's 57.6 V: its
    /// anchor is 3450, `limits::tests::full_anchor_from_c_cvl`.)
    #[cfg(not(feature = "c-limits"))]
    fn factory_cv_tail(anchor: Option<i16>) -> (SocSystem, bool, bool) {
        let cfg = crate::config::types::BmsConfig::c_factory_default();
        let nominal = { cfg.rated_capacity_ah100 } as i32 * 10;
        let mut sys = SocSystem::new(nominal);
        sys.init_from_soc(990, 250);
        let tail_ma = nominal / 40; // C/40, below C/20
        let (mut synced, mut capacity_anchor) = (false, false);
        for k in 0..crate::soc::ekf::FULL_HOLD_MS / 200 + 5 {
            // As the SOC task: the anchor from the config at every step
            // (Some: a fixed one).
            sys.set_full_anchor(anchor.unwrap_or_else(|| full_anchor_mv(&cfg)));
            let v = [3448, 3446, 3444, 3442, 3445, 3447][k as usize % 6];
            let r = sys.update(tail_ma, v, 250, 200);
            synced |= r.synced;
            capacity_anchor |= sys.capacity.full_anchor;
        }
        (sys, synced, capacity_anchor)
    }

    #[cfg(not(feature = "c-limits"))]
    #[test]
    fn factory_config_syncs_full_at_its_absorption() {
        assert_eq!(full_anchor_mv(&crate::config::types::BmsConfig::c_factory_default()), 3400);
        let (sys, synced, capacity_anchor) = factory_cv_tail(None);
        assert!(synced);
        assert_eq!(sys.ekf.state.soc_permille, 1000);
        assert!(capacity_anchor, "the capacity learning's full anchor");
        assert_eq!(sys.step.phase, step::Phase::Armed, "the plateau step armed");
        // The old fixed anchor: no sync, SOC below the hold (99.9 %), no anchors.
        let (sys, synced, capacity_anchor) = factory_cv_tail(Some(crate::soc::ekf::FULL_ANCHOR_DEFAULT_MV));
        assert!(!synced && !capacity_anchor);
        assert!(sys.ekf.state.soc_permille < 1000);
        assert_eq!(sys.step.phase, step::Phase::Idle);
    }

    /// The EKF, the capacity learning and the plateau step use the one
    /// anchor set: 1 mV below it none of them fires, at it all three.
    #[test]
    fn one_anchor_for_all_three() {
        for anchor in [3375, 3400, 3450] {
            for (v, fires) in [(anchor - 1, false), (anchor, true)] {
                let mut sys = SocSystem::new(200_000);
                sys.init_from_soc(990, 250);
                sys.set_full_anchor(anchor);
                let (mut synced, mut cap) = (false, false);
                for _ in 0..crate::soc::ekf::FULL_HOLD_MS / 200 + 1 {
                    let r = sys.update(5_000, v, 250, 200);
                    synced |= r.synced;
                    cap |= sys.capacity.full_anchor;
                }
                let armed = sys.step.phase == step::Phase::Armed;
                assert_eq!((synced, cap, armed), (fires, fires, fires), "anchor {anchor}, mean cell {v}");
            }
        }
    }
}

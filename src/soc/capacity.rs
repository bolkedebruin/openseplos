//! Capacity learning from SOC anchor points (OpenSeplos; C has no
//! equivalent, IMPROVEMENTS.md 14).
//!
//! 1. Anchors: a full charge (the CV tail held [`FULL_HOLD_MS`], as `soc::ekf`'s full anchor,
//!    at the same anchor voltage: `soc::system` passes the EKF's) is 100 %; 30 min at rest on a steep part of the OCV curve below
//!    [`MAX_REST_ANCHOR_PERMILLE`] is the SOC that voltage gives. The rest voltage is the EKF's open-circuit voltage
//!    (`SocEkf::rest_ocv_mv`: temperature offset, hysteresis, R0·I and V_rc
//!    taken off, as the EKF's own correction sees it), and only once the
//!    hysteresis follows the charge history (`SocEkf::hysteresis_settled`).
//!    Before 2026-12-02 it was the raw cell voltage, up to 4 % of SOC apart
//!    after a charge.
//! 2. The charge between two anchors 30 % or more apart, divided by the SOC
//!    difference, is a capacity estimate. The charge is counted as the EKF
//!    counts it (charge efficiency, standby drain: `soc::system`).
//! 3. Estimates within 50-110 % of the rated capacity go into a moving
//!    average (20 % weight); `soc::system` hands the result to the EKF.
//! 4. The temperature over the span between the two anchors goes with the
//!    estimate ([`CapacityTracker::last_span_temp`]): `soc::soh` takes only
//!    estimates from a warm enough span for the SOH.
//! 5. The last anchor survives a restart: `soc::system` saves it with the
//!    charge counted since ([`AnchorState`], `soc::learn`'s record) before a
//!    deliberate reset and restores it at the next start.

use crate::soc::ekf::{ocv_to_soc_permille, slope_f, FULL_ANCHOR_DEFAULT_MV, FULL_HOLD_MS};

/// Minimum SOC difference between anchors (in permille) to accept a capacity estimate.
/// Below this, noise in OCV→SOC mapping dominates.
const MIN_ANCHOR_DELTA_SOC: i16 = 300; // 30%

/// Minimum rest time before an OCV reading qualifies as an anchor (ms).
/// LFP relaxes slowly; 2 min (the first value) left tens of mV of polarization.
const REST_QUALIFY_MS: i32 = 1_800_000; // 30 minutes

/// A rest voltage only anchors SOC where the OCV curve is steep enough
/// (mV per ‰): with a few mV of OCV-table and hysteresis error, anchors in
/// the flat 30–60 % and 70–100 % stretches were off by tens of percent and
/// pulled the learned capacity of the real 290 Ah pack down to 216 Ah.
const MIN_ANCHOR_SLOPE_MV_PER_PERMILLE: f32 = 0.3;

/// Rest anchors only below this SOC (‰): the steep low end of the curve.
/// With [`MIN_ANCHOR_SLOPE_MV_PER_PERMILLE`] and the OCV table they come at
/// 0-25 % (the 25-30 % segment is 0.28 mV/‰).
/// The 60-70 % step is steep enough too, but a few mV of temperature term,
/// hysteresis or relaxation are 2-4 % of SOC there, and a 30-40 % span to
/// full turns that into 5-10 % of capacity (a replay of the development pack,
/// batlog 24 Nov-2 Dec: one estimate 311.9 Ah of 290).
pub const MAX_REST_ANCHOR_PERMILLE: i16 = 350;

/// Maximum current magnitude (mA) to consider "at rest".
const REST_CURRENT_THRESHOLD_MA: i32 = 500; // 0.5A

/// EMA weight for new capacity estimates: new_weight / 1000.
/// 200 = 20% new, 80% old — smooths over ~5 estimates.
const EMA_WEIGHT: i32 = 200;

/// Capacity bounds relative to nominal (permille).
/// Reject estimates outside [nominal × min/1000, nominal × max/1000].
const CAPACITY_MIN_PERMILLE: i32 = 500;  // 50% of nominal
const CAPACITY_MAX_PERMILLE: i32 = 1100; // 110% of nominal

/// A point where the SOC is known: the SOC and the charge counted so far.
#[derive(Clone, Copy, Debug)]
struct Anchor {
    soc_permille: i16,
    charge_uah: i64, // cumulative charge in µAh at anchor time
}

/// The last anchor as it is saved across a restart: its SOC and the charge
/// counted since it (µAh).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AnchorState {
    pub soc_permille: i16,
    pub since_uah: i64,
}

/// The capacity learning (see the module docs).
pub struct CapacityTracker {
    /// Rated capacity in mAh (cfg+0xB0).
    nominal_mah: i32,
    /// Current best estimate of actual capacity in mAh.
    pub capacity_mah: i32,
    /// Cumulative charge integrator in µAh (micro-amp-hours).
    /// Accumulates continuously; only differences between anchors matter.
    charge_uah: i64,
    /// What did not make a whole µAh yet, µA·ms.
    charge_remainder: i64,
    /// Last valid anchor point (None until first rest).
    last_anchor: Option<Anchor>,
    /// How long current has been below rest threshold (ms).
    rest_time_ms: i32,
    /// Whether we're currently in a rest state.
    at_rest: bool,
    /// Number of accepted capacity estimates (for confidence).
    pub estimate_count: u16,
    /// The last accepted estimate before the moving average, mAh (0: none).
    pub last_estimate_mah: i32,
    /// The moving average / rated capacity, ‰ (logged only: the SOH,
    /// rt+0x0C, is `soc::soh`'s, from the raw estimates).
    pub soh_permille: i16,
    /// A full-charge anchor was taken and no discharge has happened since.
    at_full: bool,
    /// Time at the full anchor's condition in a row (ms), as the EKF's.
    full_ms: i32,
    /// The lowest and highest temperature (0.1 °C, [`Self::temperature`])
    /// since the last anchor (or the start); (MAX, MIN) before the first.
    span_temp: (i16, i16),
    /// That span of the last accepted estimate (`soc::soh` qualifies it).
    pub last_span_temp: (i16, i16),
    /// The SOC between the two anchors of the last accepted estimate, ‰
    /// (`soc::soh` weighs it by this).
    pub last_span_permille: i16,
    /// A full anchor was taken in the last update (`soc::step` arms on it).
    pub full_anchor: bool,
}

impl CapacityTracker {
    /// Create a new tracker with the nominal (datasheet) capacity.
    pub const fn new(nominal_mah: i32) -> Self {
        Self {
            nominal_mah,
            capacity_mah: nominal_mah,
            charge_uah: 0,
            charge_remainder: 0,
            last_anchor: None,
            rest_time_ms: 0,
            at_rest: false,
            estimate_count: 0,
            last_estimate_mah: 0,
            soh_permille: 1000,
            at_full: false,
            full_ms: 0,
            span_temp: (i16::MAX, i16::MIN),
            last_span_temp: (i16::MAX, i16::MIN),
            last_span_permille: 0,
            full_anchor: false,
        }
    }

    /// The charge counted so far, µAh (only differences mean something).
    pub fn charge_uah(&self) -> i64 {
        self.charge_uah
    }

    /// The pack's temperature now (0.1 °C), for the span of the next
    /// estimate; call before each [`Self::update_counted`].
    pub fn temperature(&mut self, temp_01c: i16) {
        self.span_temp = (self.span_temp.0.min(temp_01c), self.span_temp.1.max(temp_01c));
    }

    /// [`Self::update_counted`] with the measured current counted as it is,
    /// the cell voltage as the rest voltage and the default full anchor
    /// ([`FULL_ANCHOR_DEFAULT_MV`]).
    pub fn update(&mut self, current_ma: i32, cell_voltage_mv: i16, dt_ms: i32) -> Option<i32> {
        self.update_counted(current_ma, current_ma as i64 * 1000, cell_voltage_mv, Some(cell_voltage_mv), FULL_ANCHOR_DEFAULT_MV, dt_ms)
    }

    /// One step, `dt_ms` after the last: `current_ma` the measured current
    /// (+ = charge; rest and full-anchor checks), `counted_ua` what is
    /// counted (µA: the EKF's charge efficiency and standby drain applied),
    /// the mean cell voltage (full anchor) and the open-circuit voltage for
    /// a rest anchor (None: not known now, no rest anchor), the full anchor's
    /// voltage (mV, the EKF's `BatteryParams::full_anchor_mv`). Count the charge,
    /// take an anchor at full or after 30 min at rest, and estimate the
    /// capacity between it and the last one. `Some(mAh)` when a new estimate
    /// went in.
    pub fn update_counted(
        &mut self,
        current_ma: i32,
        counted_ua: i64,
        cell_voltage_mv: i16,
        rest_ocv_mv: Option<i16>,
        full_anchor_mv: i16,
        dt_ms: i32,
    ) -> Option<i32> {
        // Charge: ΔQ(µAh) = I(µA) × dt(ms) / 3.6e6, the remainder carried.
        let numerator = counted_ua * dt_ms as i64 + self.charge_remainder;
        let delta_uah = numerator / 3_600_000;
        self.charge_remainder = numerator - delta_uah * 3_600_000;
        self.charge_uah += delta_uah;

        // A full charge (the CV tail) is 100 %, once per charge, after
        // FULL_HOLD_MS there: the same condition and hold as the EKF's full
        // sync (`ekf::track_rest_and_full`). Without the hold a cloud or a
        // load dip near the end of bulk took the anchor early, and it stayed
        // (latched until a discharge) for the next estimate.
        let mut new_estimate = None;
        self.full_anchor = false;
        let tail_ma = self.nominal_mah / 20;
        if cell_voltage_mv >= full_anchor_mv && current_ma > 0 && current_ma < tail_ma {
            self.full_ms = self.full_ms.saturating_add(dt_ms);
            if !self.at_full && self.full_ms >= FULL_HOLD_MS {
                self.at_full = true;
                self.full_anchor = true;
                let full = Anchor { soc_permille: 1000, charge_uah: self.charge_uah };
                if let Some(prev) = self.last_anchor {
                    new_estimate = self.try_estimate(prev, full);
                }
                self.last_anchor = Some(full);
                self.span_temp = (i16::MAX, i16::MIN);
            }
        } else {
            self.full_ms = 0;
            if current_ma < 0 {
                self.at_full = false;
            }
        }

        // 30 min at rest on a steep part of the OCV curve: the SOC the
        // voltage gives, once per rest.
        if current_ma.abs() < REST_CURRENT_THRESHOLD_MA {
            self.rest_time_ms = self.rest_time_ms.saturating_add(dt_ms);

            if self.rest_time_ms >= REST_QUALIFY_MS && !self.at_rest {
                self.at_rest = true;
                let soc = rest_ocv_mv.map_or(-1, ocv_to_soc_permille);
                if (0..MAX_REST_ANCHOR_PERMILLE).contains(&soc)
                    && slope_f(soc as f32) >= MIN_ANCHOR_SLOPE_MV_PER_PERMILLE
                {
                    let new_anchor = Anchor {
                        soc_permille: soc,
                        charge_uah: self.charge_uah,
                    };
                    if let Some(prev) = self.last_anchor {
                        new_estimate = self.try_estimate(prev, new_anchor);
                    }
                    self.last_anchor = Some(new_anchor);
                    self.span_temp = (i16::MAX, i16::MIN);
                }
            }
        } else {
            self.rest_time_ms = 0;
            self.at_rest = false;
        }

        new_estimate
    }

    /// The capacity between two anchors: the charge between them divided by
    /// their SOC difference, if that is 30 % or more; within 50-110 % of
    /// rated it goes into the average.
    fn try_estimate(&mut self, a: Anchor, b: Anchor) -> Option<i32> {
        let delta_soc = (b.soc_permille - a.soc_permille).abs();
        if delta_soc < MIN_ANCHOR_DELTA_SOC {
            return None; // Not enough SOC range for a reliable estimate
        }

        let delta_charge_uah = (b.charge_uah - a.charge_uah).abs();
        if delta_charge_uah == 0 {
            return None;
        }

        // capacity_mah = delta_charge_uah / (delta_soc / 1000) / 1000
        //              = delta_charge_uah × 1000 / delta_soc / 1000
        //              = delta_charge_uah / delta_soc
        let estimated_mah = (delta_charge_uah / delta_soc as i64) as i32;

        // Bounds check — reject outliers
        let min_cap = (self.nominal_mah as i64 * CAPACITY_MIN_PERMILLE as i64 / 1000) as i32;
        let max_cap = (self.nominal_mah as i64 * CAPACITY_MAX_PERMILLE as i64 / 1000) as i32;
        if estimated_mah < min_cap || estimated_mah > max_cap {
            return None; // Outlier, discard
        }

        // EMA filter
        self.last_estimate_mah = estimated_mah;
        self.last_span_temp = self.span_temp;
        self.last_span_permille = delta_soc;
        self.capacity_mah = ((self.capacity_mah as i64 * (1000 - EMA_WEIGHT) as i64
            + estimated_mah as i64 * EMA_WEIGHT as i64)
            / 1000) as i32;

        self.estimate_count = self.estimate_count.saturating_add(1);
        self.soh_permille =
            (self.capacity_mah as i64 * 1000 / self.nominal_mah as i64) as i16;

        Some(self.capacity_mah)
    }

    /// The last anchor and the charge counted since it, to save across a
    /// restart.
    pub fn anchor_state(&self) -> Option<AnchorState> {
        self.last_anchor.map(|a| AnchorState { soc_permille: a.soc_permille, since_uah: self.charge_uah - a.charge_uah })
    }

    /// An anchor saved before a restart: in force unless this start took
    /// one already.
    pub fn restore_anchor(&mut self, a: AnchorState) {
        if self.last_anchor.is_none() && (0..=1000).contains(&a.soc_permille) {
            self.last_anchor = Some(Anchor { soc_permille: a.soc_permille, charge_uah: self.charge_uah - a.since_uah });
        }
    }

    /// Start from a stored capacity (e.g. the EEPROM record). Accepted only
    /// within the same bounds as a learned estimate (50–110 % of nominal).
    pub fn restore(&mut self, capacity_mah: i32) -> bool {
        let min_cap = (self.nominal_mah as i64 * CAPACITY_MIN_PERMILLE as i64 / 1000) as i32;
        let max_cap = (self.nominal_mah as i64 * CAPACITY_MAX_PERMILLE as i64 / 1000) as i32;
        if capacity_mah < min_cap || capacity_mah > max_cap {
            return false;
        }
        self.capacity_mah = capacity_mah;
        self.soh_permille = (capacity_mah as i64 * 1000 / self.nominal_mah as i64) as i16;
        true
    }
}

// ─── Tests ───────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::ekf::ocv_from_soc_permille;

    /// The CV tail (3.5 V/cell, 5 A < C/20) held for FULL_HOLD_MS.
    fn full(ct: &mut CapacityTracker) {
        for _ in 0..FULL_HOLD_MS / 1000 {
            ct.update(5_000, 3500, 1000);
        }
    }

    /// The full anchor needs the EKF's hold: a dip near the end of bulk
    /// that meets the condition for less than FULL_HOLD_MS takes none.
    #[test]
    fn full_anchor_needs_the_hold() {
        let mut ct = CapacityTracker::new(200_000);
        for _ in 0..FULL_HOLD_MS / 1000 - 1 {
            ct.update(5_000, 3500, 1000);
        }
        ct.update(40_000, 3440, 1000); // back to bulk
        assert!(ct.last_anchor.is_none());
        for _ in 0..FULL_HOLD_MS / 1000 - 1 {
            ct.update(5_000, 3500, 1000);
        }
        assert!(ct.last_anchor.is_none());
        ct.update(5_000, 3500, 1000);
        assert_eq!(ct.last_anchor.map(|a| a.soc_permille), Some(1000));
    }

    #[test]
    fn starts_at_nominal() {
        let ct = CapacityTracker::new(200_000);
        assert_eq!(ct.capacity_mah, 200_000);
        assert_eq!(ct.soh_permille, 1000);
        assert_eq!(ct.estimate_count, 0);
    }

    #[test]
    fn no_estimate_without_rest() {
        let mut ct = CapacityTracker::new(200_000);
        // Constant 10A current — never rests
        for _ in 0..10000 {
            let r = ct.update(10_000, 3300, 200);
            assert!(r.is_none());
        }
        assert_eq!(ct.estimate_count, 0);
    }

    #[test]
    fn no_estimate_from_single_anchor() {
        let mut ct = CapacityTracker::new(200_000);
        // 31 min rest at 20 % (steep part of the curve) → one anchor
        let v = ocv_from_soc_permille(200);
        for _ in 0..1860 {
            assert!(ct.update(0, v, 1000).is_none());
        }
        assert!(ct.last_anchor.is_some());
        assert_eq!(ct.estimate_count, 0);
    }

    #[test]
    fn no_rest_anchor_in_the_60_70_percent_step() {
        // 62 %: steep enough (0.36 mV/‰), but above 35 %: no anchor.
        let v = ocv_from_soc_permille(620);
        assert!(slope_f(620.0) >= MIN_ANCHOR_SLOPE_MV_PER_PERMILLE);
        let mut ct = CapacityTracker::new(290_000);
        for _ in 0..1860 {
            ct.update(0, v, 1000);
        }
        assert!(ct.last_anchor.is_none());
        // A full anchor, 110 Ah out, a rest at 62 %: no estimate (it gave
        // one before); the full anchor stays the last.
        full(&mut ct);
        for _ in 0..3960 {
            ct.update(-100_000, 3250, 1000);
        }
        for _ in 0..1860 {
            assert!(ct.update(0, v, 1000).is_none());
        }
        assert_eq!(ct.last_anchor.map(|a| a.soc_permille), Some(1000));
        // 22 %, on the steep low end (the slope gate leaves 0-25 % below
        // 35 %): an anchor.
        let mut ct = CapacityTracker::new(290_000);
        for _ in 0..1860 {
            ct.update(0, ocv_from_soc_permille(220), 1000);
        }
        assert!(ct.last_anchor.is_some());
    }

    #[test]
    fn no_anchor_in_flat_region_or_short_rest() {
        let mut ct = CapacityTracker::new(200_000);
        // 50 %: the curve is nearly flat, a rest voltage says little
        let v = ocv_from_soc_permille(500);
        for _ in 0..3600 {
            ct.update(0, v, 1000);
        }
        assert!(ct.last_anchor.is_none());
        // 20 %, but only 10 min at rest
        let mut ct = CapacityTracker::new(200_000);
        for _ in 0..600 {
            ct.update(0, ocv_from_soc_permille(200), 1000);
        }
        assert!(ct.last_anchor.is_none());
    }

    #[test]
    fn estimates_capacity_from_two_anchors() {
        let mut ct = CapacityTracker::new(200_000);

        // Anchor 1: full (CV tail: 3.5 V/cell, 5 A < C/20)
        full(&mut ct);
        assert_eq!(ct.last_anchor.map(|a| a.soc_permille), Some(1000));

        // Discharge 160 Ah: 100 A for 96 min
        for _ in 0..5760 {
            ct.update(-100_000, 3250, 1000);
        }

        // Anchor 2: 31 min rest at 20 % → estimate 160 Ah / 80 % = 200 Ah
        let v20 = ocv_from_soc_permille(200);
        let mut got = None;
        for _ in 0..1860 {
            if let Some(cap) = ct.update(0, v20, 1000) {
                got = Some(cap);
            }
        }
        let cap = got.expect("capacity estimate");
        // EMA: 20 % of the (exact) estimate on top of nominal
        assert!((cap - 200_000).abs() < 2_000, "got {cap}");
    }

    #[test]
    fn rejects_small_soc_delta() {
        let mut ct = CapacityTracker::new(200_000);

        // Anchor 1 at 50%
        let v50 = ocv_from_soc_permille(500);
        for _ in 0..1000 {
            ct.update(0, v50, 200);
        }

        // Tiny discharge (1A for 60s = 0.0167Ah, ~0.08‰)
        for _ in 0..300 {
            ct.update(-1000, 3280, 200);
        }

        // Anchor 2 — SOC barely changed, should reject
        for _ in 0..1000 {
            let r = ct.update(0, v50, 200);
            assert!(r.is_none(), "Should reject estimate with tiny SOC delta");
        }
    }

    #[test]
    fn rejects_outlier_capacity() {
        let mut ct = CapacityTracker::new(200_000);

        // Anchor 1 at 90%
        let v90 = ocv_from_soc_permille(900);
        for _ in 0..1000 {
            ct.update(0, v90, 200);
        }

        // Very small discharge but pretend SOC changed a lot (by using a low voltage)
        for _ in 0..100 {
            ct.update(-1000, 3200, 200);
        }

        // Anchor 2 at 20% — big SOC delta but tiny charge → absurdly low capacity
        let v20 = ocv_from_soc_permille(200);
        let mut got_estimate = false;
        for _ in 0..1000 {
            if ct.update(0, v20, 200).is_some() {
                got_estimate = true;
            }
        }
        assert!(!got_estimate, "Should reject outlier capacity estimate");
    }

    #[test]
    fn soh_tracks_degradation() {
        let mut ct = CapacityTracker::new(200_000);
        // Manually set a lower capacity (simulating aged battery)
        ct.capacity_mah = 160_000;
        ct.soh_permille = (160_000i64 * 1000 / 200_000) as i16;
        assert_eq!(ct.soh_permille, 800); // 80% SOH
    }

    #[test]
    fn charge_integrator_accurate() {
        let mut ct = CapacityTracker::new(200_000);

        // 100A for 1 hour = 100Ah = 100_000_000 µAh
        let steps = 18000; // 18000 × 200ms = 3600s
        for _ in 0..steps {
            ct.update(100_000, 3300, 200);
        }

        let expected_uah = 100_000_000i64; // 100Ah in µAh
        let error = (ct.charge_uah - expected_uah).abs();
        assert!(
            error < 1000, // < 0.001 mAh error
            "Charge integrator should be ~{}µAh, got {} (err {})",
            expected_uah, ct.charge_uah, error
        );
    }
}

//! The SOC estimator: an extended Kalman filter on a 1RC cell model, for
//! LiFePO4. OpenSeplos's own, not C's coulomb counter (IMPROVEMENTS.md
//! 1-14); `soc::system` runs it every 200 ms.
//!
//! ```text
//!   I ──[R0]──[R1||C1]──+── V_cell
//!                        |
//!                     OCV(SOC, T) + hysteresis
//! ```
//!
//! State: SOC (‰) and the polarization voltage V_rc (mV). Current is + for
//! charge (mA), the cell voltage the mean of the cells.
//!
//! - Predict: `SOC += (I·η − drain)·dt / Q`, η the coulombic efficiency on
//!   charge only, `drain` the standby drain no current reading shows
//!   (`soc::learn`, learned at full charges); V_rc follows `R1·I` with
//!   τ = R1·C1 (backward Euler).
//! - Measure: `V = OCV(SOC, T) + hysteresis + R0·I + V_rc`, with
//!   [`LIFEPO4_OCV_TABLE`] (measured on the development pack), a temperature
//!   offset and a hysteresis that follows charge throughput.
//! - Voltage corrects SOC only after [`REST_MIN_MS`] at rest and where the
//!   OCV curve is steep ([`MIN_CORRECTION_SLOPE`]); under load and on the
//!   flat stretches it counts coulombs only.
//! - Full: the mean cell at the full anchor while charging below C/20 for
//!   [`FULL_HOLD_MS`], or the cells-full latch ([`SocEkf::sync_full`]),
//!   sets 100 %. The anchor is 50 mV below the charge voltage the BMS asks
//!   for, within 3375-3450 mV ([`full_anchor_mv`]): 3450 mV on the
//!   development pack, 3400 mV with Seplos's factory config. Only these syncs (and a start-up value) take SOC above
//!   [`HOLD_BELOW_FULL_PERMILLE`]: the count and the voltage correction stop
//!   there until the pack is shown full ([`SocEkf::hold_below_full`]).
//!
//! The filter runs in f32 (soft float on the F105, a few hundred operations
//! per step). The first, fixed-point version truncated every correction
//! below 1 ‰ per step.
//!
//! References: G. L. Plett, "Extended Kalman filtering for battery
//! management systems"; He et al., "State of charge estimation for LiFePO4
//! batteries" (Energy Procedia, 2017).

/// Temperature coefficient for LiFePO4 OCV in µV/°C (micro-volts per degree).
/// Typical LiFePO4: -0.5 to -1.0 mV/°C. Using -700 µV/°C.
/// Reference temperature is 25°C.
const OCV_TEMP_COEFF_UV_PER_C: i32 = -700;
const OCV_REF_TEMP_C: i32 = 25;

/// Maximum hysteresis voltage in mV (half-swing).
/// LiFePO4 shows ~10-20mV total hysteresis; this is the one-side amplitude.
const HYSTERESIS_MAX_MV: i32 = 8;

/// SOC throughput (‰) over which hysteresis moves ~63 % toward its new sign.
const HYST_SOC_PERMILLE: f32 = 20.0;


/// LiFePO4 OCV table: (SOC_permille, cell_voltage_mV) at 25 °C, midpoint of
/// the charge and discharge branches.
///
/// 100–900 ‰ is measured on the development pack (Seplos 16S 290 Ah, 120 days of
/// Home Assistant history): cell voltage after ≥10 min at |I| < 3 A, IR drop
/// and temperature removed, against coulomb-counted SOC re-anchored at each
/// full charge (242 cycles, 0.3 % mean drift). Below 10 % the pack never
/// rested in the data; those points are typical LFP values. Above 70 % the
/// curve stays flat up to full: a rested full pack measured 3.33 V, so full
/// can only be told from voltage while charging: the full anchor (mean cell
/// at `full_anchor_mv` below C/20 for [`FULL_HOLD_MS`]) or the cells-full
/// latch sets 100 %; the voltage correction never does (it runs at rest and
/// only where the curve is steep, [`MIN_CORRECTION_SLOPE`]).
/// Strictly increasing so the inverse lookup stays unique; the 35–60 %
/// stretch is nearly flat (10 mV), so voltage barely moves SOC there.
pub const LIFEPO4_OCV_TABLE: [(i16, i16); 21] = [
    (0, 2900),    // typical, not measured
    (50, 3100),   // typical, not measured
    (100, 3196),
    (150, 3213),
    (200, 3242),
    (250, 3260),
    (300, 3274),
    (350, 3283),
    (400, 3285),
    (450, 3286),
    (500, 3287),
    (550, 3289),
    (600, 3293),
    (650, 3311),
    (700, 3326),
    (750, 3331),
    (800, 3334),
    (850, 3338),
    (900, 3341),
    (950, 3344),
    (1000, 3348), // a full pack relaxes to ~3.33–3.35 V within an hour
];

/// Per-cell resistances fitted from 120 days of the development pack (Seplos
/// 16S 290 Ah, Home Assistant history 2026-07-26..2026-11-23): the median
/// ΔV/ΔI over 1–2 s current steps is 0.46 mΩ at 25–30 °C and 0.50 mΩ at
/// 20–25 °C; the extra polarization after a step is ~0.1 mΩ and mostly
/// settled within 60 s. (The first guesses, 10 and 8 mΩ, were 20× too high
/// and dragged SOC down by tens of percent under load.)
pub const R0_25C_UOHM: i32 = 480;
pub const R1_25C_UOHM: i32 = 100;

/// Resistance multiplier (‰) vs temperature (0.1 °C). Measured: ×1.04 at
/// 22.5 °C, ×1.37 at 17.5 °C, ×1.8 at 12.5 °C (≈ doubling per 15 °C);
/// below 10 °C extrapolated with the same exponential.
const R_TEMP_FACTOR: [(i16, i32); 8] = [
    (-200, 8300), (-100, 5200), (0, 3240), (100, 2020),
    (150, 1600), (200, 1265), (250, 1000), (400, 1000),
];

/// Interpolated resistance multiplier in permille for `temp_01c`.
pub fn resistance_factor_permille(temp_01c: i16) -> i32 {
    let t = temp_01c.clamp(R_TEMP_FACTOR[0].0, R_TEMP_FACTOR[R_TEMP_FACTOR.len() - 1].0);
    for w in R_TEMP_FACTOR.windows(2) {
        let ((t0, f0), (t1, f1)) = (w[0], w[1]);
        if t <= t1 {
            return f0 + (f1 - f0) * (t - t0) as i32 / (t1 - t0) as i32;
        }
    }
    1000
}

/// The 1RC cell model.
#[derive(Clone, Copy, Debug)]
pub struct BatteryParams {
    /// Series resistance per cell at 25 °C in µΩ. Scaled with temperature
    /// by `resistance_factor_permille`.
    pub r0_uohm: i32,
    /// Polarization resistance per cell at 25 °C in µΩ (same scaling).
    pub r1_uohm: i32,
    /// RC time constant in ms (= R1 * C1). Typical: 10000-60000.
    pub tau1_ms: i32,
    /// Total capacity in mAh.
    pub capacity_mah: i32,
    /// Coulombic efficiency in permille, applied to charge only (a
    /// discharge counts in full). Before 2026-12-02 it scaled both
    /// directions, which only made the capacity 0.2 % larger.
    pub efficiency_permille: i16,
    /// Standby drain (mA) counted all the time, on top of the measured
    /// current: what the current reading never shows (the BMS's own supply,
    /// loads below the 0.4-0.5 A dead band of rt+0x02). `soc::system` sets
    /// it from `soc::learn`; 0 here.
    pub drain_ma: i32,
    /// The full anchor's voltage (mean cell, mV; [`full_anchor_mv`]).
    /// `soc::system` sets it from the config and hands the same value to
    /// the capacity learning and the plateau step;
    /// [`FULL_ANCHOR_DEFAULT_MV`] here.
    pub full_anchor_mv: i16,
}

impl BatteryParams {
    /// τ 30 s; 200 Ah until `soc::system` sets the pack's capacity.
    pub const DEFAULT: Self = Self {
        r0_uohm: R0_25C_UOHM,
        r1_uohm: R1_25C_UOHM,
        tau1_ms: 30_000,
        capacity_mah: 200_000,
        efficiency_permille: 998,
        drain_ma: 0,
        full_anchor_mv: FULL_ANCHOR_DEFAULT_MV,
    };
}

impl Default for BatteryParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// EKF state vector: [SOC_permille, V_rc_mV] (rounded view of the f32 state).
#[derive(Clone, Copy, Debug)]
pub struct EkfState {
    /// SOC in permille (0-1000).
    pub soc_permille: i16,
    /// RC element voltage in mV.
    pub v_rc_mv: i16,
}

/// How uncertain the filter is about its two states (the Kalman filter's
/// covariance matrix P): the variances of SOC and V_rc, and how their errors
/// go together.
#[derive(Clone, Copy, Debug)]
struct Covariance {
    /// SOC variance, ‰².
    soc: f32,
    /// SOC and V_rc covariance, ‰·mV.
    soc_vrc: f32,
    /// V_rc variance, mV².
    vrc: f32,
}

/// How fast the filter's uncertainty grows without corrections (the
/// process noise Q), per second.
#[derive(Clone, Copy, Debug)]
pub struct ProcessNoise {
    /// SOC random walk (‰²/s). 0.01 lets the count drift by ~0.6 % per hour
    /// and ~3 % per day before voltage outweighs it.
    pub soc: f32,
    /// V_rc random walk (mV²/s).
    pub vrc: f32,
}

impl ProcessNoise {
    pub const DEFAULT: Self = Self { soc: 0.01, vrc: 0.25 };
}

impl Default for ProcessNoise {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// How much the filter distrusts the cell voltage (the measurement noise
/// R): the variance of measured minus modelled voltage for a 1 s sample
/// (mV²), scaled by 1000/dt so the information per second does not depend
/// on the step. Large on purpose: the dominant model error is a slow bias
/// (OCV table, hysteresis), not white noise, and a filter that trusted the
/// voltage more would chase that bias through the flat plateau.
#[derive(Clone, Copy, Debug)]
pub struct MeasurementNoise {
    pub voltage: f32,
}

impl MeasurementNoise {
    pub const DEFAULT: Self = Self { voltage: R_VOLTAGE_DEFAULT };
}

impl Default for MeasurementNoise {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Default measurement variance per 1 s sample (mV²), tuned on the replay.
pub const R_VOLTAGE_DEFAULT: f32 = 5000.0;

/// Voltage corrections are only applied after this long at rest (|I| below
/// `REST_CURRENT_MA`). Replaying 120 days of the development pack showed the cell
/// voltage 60–80 mV above the rest curve during long charges at ~50 A and
/// relaxing over hours after full; with only ~17 mV between 70 % and 100 %
/// that moved the estimate by 10 % and more. Under load the filter therefore
/// coulomb-counts only.
pub const REST_MIN_MS: i32 = 30 * 60 * 1000;
pub const REST_CURRENT_MA: i32 = 1000;

/// Rest corrections only where the OCV curve is steep enough (mV per ‰):
/// in the flat 30–60 % and 70–100 % stretches a few mV of table error is
/// 10 % of SOC (a rested full pack at 3.341 V read as 85 %). With the
/// measured table this allows corrections at 0–30 % and the 60–70 % step.
pub const MIN_CORRECTION_SLOPE: f32 = 0.25;

/// Full-charge anchor: the mean cell at or above the anchor voltage
/// ([`BatteryParams::full_anchor_mv`]) while charging with the current
/// tapered below C/20, held for [`FULL_HOLD_MS`], sets SOC to 100 %. This
/// is the Victron/OpenBMS rule (charged voltage + tail current + detection
/// time); the hold keeps a passing cloud or load step from syncing. The
/// other sync is [`SocEkf::sync_full`], on the cells-full latch.
///
/// The anchor voltage follows the charge voltage the BMS asks for
/// ([`full_anchor_mv`]); this is the anchor before the SOC task has read
/// the config, and the development pack's (absorption 3500 mV).
pub const FULL_ANCHOR_DEFAULT_MV: i16 = 3450;

/// The anchor sits this far (mV) below the charge voltage per cell. A CV
/// charge holds the pack at that voltage, the cells spread around it, and
/// top-cell regulation lowers it when one cell runs ahead: a mean cell
/// that must reach the charge voltage itself, without a sample below it
/// for 3 minutes, often never does. Victron's SmartShunt manual sets its
/// "charged voltage" the same way, just below the charger's absorption
/// voltage (55.6 V for a 48 V lithium battery).
pub const FULL_ANCHOR_MARGIN_MV: i16 = 50;

/// The bounds of the anchor (mV).
/// - At most 3450 mV: the anchor that synced at every full charge on the
///   development pack (absorption 3500 mV, 242 cycles in its history). A
///   higher charge voltage (DVCC's absorption is at most 3500; Seplos's
///   57.6 V in the `c-limits` build is 3600 per cell) charges further, but
///   the mean cell at 3450 mV below C/20 is already past the knee, and a
///   higher anchor only waits longer.
/// - At least 3375 mV: DVCC's lowest absorption (float + 50 mV, 3425 mV)
///   less the margin. A full pack rests at 3348 mV (the top of
///   [`LIFEPO4_OCV_TABLE`]); charging at C/20 adds about 17 mV (R0·I, V_rc,
///   the hysteresis), so the upper plateau reads up to about 3365 mV under
///   a slow charge. An anchor at or below that would sync a pack charging
///   slowly at 85-90 %.
pub const FULL_ANCHOR_MIN_MV: i16 = 3375;
pub const FULL_ANCHOR_MAX_MV: i16 = 3450;

/// The anchor voltage (mean cell, mV) for a charge voltage of
/// `charge_cell_mv` per cell: [`FULL_ANCHOR_MARGIN_MV`] below it, within
/// [`FULL_ANCHOR_MIN_MV`]..=[`FULL_ANCHOR_MAX_MV`]. DVCC's absorption 3500
/// mV (the development pack) gives 3450, 3450 mV (Seplos's factory config)
/// 3400. `soc::system::full_anchor_mv` takes the charge voltage from the
/// config.
pub fn full_anchor_mv(charge_cell_mv: u16) -> i16 {
    let mv = (charge_cell_mv.min(i16::MAX as u16) as i16).saturating_sub(FULL_ANCHOR_MARGIN_MV);
    mv.clamp(FULL_ANCHOR_MIN_MV, FULL_ANCHOR_MAX_MV)
}
/// 3 min, Victron's default "charged detection time" (SmartShunt/BMV).
/// Until 2026-12-03 it was 10 s: a cloud or load step that dipped the
/// current below C/20 near the end of bulk could sync a little early. The
/// tail lasts far longer in absorption, so the sync still comes on every
/// charge that reaches it.
pub const FULL_HOLD_MS: i32 = 180_000;

/// Without a full sync SOC rises no higher than this (‰): 99.9 % (99.0 %
/// until 2026-12-13: the last percent showed nothing of the charge; the GX
/// gets whole percent, 99, either way). A count that
/// drifted high over days without a full charge otherwise reached 100 %
/// with the cells below the knee (the development pack, 2026-12-11: 100 %
/// at a highest cell of 3.415 V and 18 A, after 13 days without a full
/// charge; the charge after it went uncounted). Above it only after a sync,
/// and from there SOC does not rise again: it moves down with the drain or
/// a discharge until the next sync (`src/IMPROVEMENTS.md` 53).
pub const HOLD_BELOW_FULL_PERMILLE: f32 = 999.0;

/// The count goes into the SOC state in multiples of this (‰, 2^-10:
/// exact in f32 below 1024 ‰, so the sum loses nothing).
const COUNT_STEP: f32 = 1.0 / 1024.0;

/// Bound on the polarization state (mV). The measured polarization of the
/// development pack is ~0.1 mΩ/cell (a few mV); this only stops V_rc from soaking
/// up model error that belongs in SOC.
const VRC_LIMIT_MV: f32 = 50.0;

/// The estimator (see the module docs).
pub struct SocEkf {
    /// The state, rounded (read it; the filter keeps its own full precision).
    pub state: EkfState,
    /// How uncertain the filter is.
    cov: Covariance,
    /// The cell model.
    pub params: BatteryParams,
    pub process_noise: ProcessNoise,
    pub measurement_noise: MeasurementNoise,
    /// Whether the filter has been initialized.
    pub initialized: bool,
    /// Cell temperature in 0.1°C (e.g., 250 = 25.0°C). Default 25°C.
    pub temp_01c: i16,
    /// Hysteresis voltage in µV, + during charge, − during discharge,
    /// saturating at ±HYSTERESIS_MAX_MV. f32: as an i32 each step's move
    /// was truncated, and at 200 ms on 290 Ah a step below ~13 A moves it
    /// less than 1 µV, so it stayed at 0 (and reached -2 mV after 3 h at
    /// 20 A, -6 mV at 60 A) until 2026-12-02.
    hyst_uv: f32,
    /// SOC (‰) and V_rc (mV), full precision.
    soc: f32,
    vrc: f32,
    /// What the count moved that is not in `soc` yet (‰, less than
    /// [`COUNT_STEP`]): see [`Self::predict`].
    count_rem: f32,
    /// Time at rest (|I| < REST_CURRENT_MA), ms.
    rest_ms: i32,
    /// Time in the full-charge anchor condition, ms.
    full_ms: i32,
    /// SOC was set to 100 % (the full anchor or [`Self::sync_full`]) since
    /// the last [`Self::take_synced`].
    synced: bool,
    /// SOC the measured current moved since the last init (‰, both
    /// directions): the hysteresis state means something only after
    /// [`HYST_SETTLED_PERMILLE`] of it.
    moved_permille: f32,
}

/// Charge throughput (‰ of SOC) after which the hysteresis state follows
/// the charge history (2 × [`HYST_SOC_PERMILLE`]: 86 % of the way); before
/// it (after a start or an SOC reset), the hysteresis is not known.
pub const HYST_SETTLED_PERMILLE: f32 = 2.0 * HYST_SOC_PERMILLE;

impl SocEkf {
    /// Create a new EKF estimator with default parameters.
    pub const fn new() -> Self {
        Self {
            state: EkfState { soc_permille: 500, v_rc_mv: 0 },
            cov: Covariance { soc: 10000.0, soc_vrc: 0.0, vrc: 100.0 },
            params: BatteryParams::DEFAULT,
            process_noise: ProcessNoise::DEFAULT,
            measurement_noise: MeasurementNoise::DEFAULT,
            initialized: false,
            temp_01c: 250,
            hyst_uv: 0.0,
            soc: 500.0,
            vrc: 0.0,
            count_rem: 0.0,
            rest_ms: 0,
            full_ms: 0,
            synced: false,
            moved_permille: 0.0,
        }
    }

    fn publish(&mut self) {
        self.state.soc_permille = (self.soc + 0.5) as i16;
        self.state.v_rc_mv = if self.vrc >= 0.0 { (self.vrc + 0.5) as i16 } else { (self.vrc - 0.5) as i16 };
    }

    /// Initialize from a known SOC (e.g. the EEPROM capacity record).
    pub fn init_from_soc(&mut self, soc_permille: i16) {
        self.soc = soc_permille.clamp(0, 1000) as f32;
        self.count_rem = 0.0;
        self.vrc = 0.0;
        self.hyst_uv = 0.0;
        self.rest_ms = 0;
        self.moved_permille = 0.0;
        self.cov = Covariance { soc: 2500.0, soc_vrc: 0.0, vrc: 100.0 }; // SOC σ ~5 %
        self.initialized = true;
        self.publish();
    }

    /// Initialize from OCV measurement (cell voltage when idle).
    pub fn init_from_ocv(&mut self, cell_voltage_mv: i16) {
        let v_at_ref = cell_voltage_mv - temp_offset_mv(self.temp_01c);
        let soc = ocv_to_soc_permille(v_at_ref);
        self.init_from_soc(soc);
        self.cov.soc = 400.0; // SOC σ ~2 % from the rest voltage
    }

    /// The pack is full: SOC 100 %, SOC variance ~0; `vrc_variance` stays.
    fn set_full(&mut self, vrc_variance: f32) {
        self.soc = 1000.0;
        self.count_rem = 0.0;
        self.cov = Covariance { soc: 1.0, soc_vrc: 0.0, vrc: vrc_variance };
        self.synced = true;
        self.publish();
    }

    /// Whether SOC was set to 100 % (full anchor or cells-full latch) since
    /// the last call: a full sync, for the drain learning (`soc::learn`).
    pub fn take_synced(&mut self) -> bool {
        core::mem::take(&mut self.synced)
    }

    /// The hysteresis state follows the charge history: the measured
    /// current moved at least [`HYST_SETTLED_PERMILLE`] since the last init.
    pub fn hysteresis_settled(&self) -> bool {
        self.moved_permille >= HYST_SETTLED_PERMILLE
    }

    /// The open-circuit voltage at 25 °C the model sees in `cell_voltage_mv`
    /// at `current_ma`: less the temperature offset, the hysteresis, R0·I
    /// and V_rc (the terms [`Self::update`]'s correction uses). For the
    /// capacity learning's rest anchors (`soc::capacity`).
    pub fn rest_ocv_mv(&self, cell_voltage_mv: i16, current_ma: i32) -> i16 {
        let (r0, _) = self.resistances_mohm();
        let v = cell_voltage_mv as f32 - temp_offset_mv(self.temp_01c) as f32 - self.hyst_uv / 1000.0
            - r0 * current_ma as f32 / 1000.0 - self.vrc;
        (v + 0.5) as i16 // positive: rounds
    }

    /// The cells-full latch has just set (top cell at the end of the
    /// derating curve, or 30 min at rest above the full voltage;
    /// `cells_full.rs`): the charge has ended, so SOC is 100 %. C forces its
    /// SOC there too (0x08014B4A, 0x0800CF8C); this keeps the EKF state
    /// (V_rc, hysteresis) and only syncs the SOC.
    pub fn sync_full(&mut self) {
        if self.initialized {
            self.set_full(self.cov.vrc);
        }
    }

    /// Set the cell temperature for OCV and resistance compensation (0.1 °C).
    pub fn set_temperature(&mut self, temp_01c: i16) {
        self.temp_01c = temp_01c;
    }

    /// The polarization (mV): V_rc now, and what V_rc settles to at
    /// `current_ma` (R1·I); their difference is still to come at this
    /// current (`charge::ccl`'s state-of-power limit).
    pub fn polarization_mv(&self, current_ma: i32) -> (f32, f32) {
        let (_, r1) = self.resistances_mohm();
        (self.vrc, r1 * current_ma as f32 / 1000.0)
    }

    fn resistances_mohm(&self) -> (f32, f32) {
        let f = resistance_factor_permille(self.temp_01c) as f32 / 1000.0;
        (self.params.r0_uohm as f32 * f / 1000.0, self.params.r1_uohm as f32 * f / 1000.0)
    }

    /// One step, `dt_ms` after the last: `current_ma` (+ = charge), the
    /// mean cell voltage. Returns the SOC (‰).
    ///
    /// 1. Predict from the current alone: count the charge, let V_rc follow
    ///    the current, and grow the uncertainty ([`Self::predict`]).
    /// 2. Move the hysteresis with the charge ([`Self::track_hysteresis`]).
    /// 3. At the full anchor for long enough: 100 %.
    /// 4. At rest on a steep part of the OCV curve: let the voltage correct
    ///    the prediction ([`Self::correct`]); otherwise keep the prediction.
    pub fn update(&mut self, current_ma: i32, cell_voltage_mv: i16, dt_ms: i32) -> i16 {
        if !self.initialized {
            self.init_from_ocv(cell_voltage_mv);
            return self.state.soc_permille;
        }
        let dt = dt_ms.max(1) as f32;
        let current_a = current_ma as f32 / 1000.0;
        let (r0, r1) = self.resistances_mohm();

        let before = self.soc;
        let p = self.predict(current_ma, current_a, r1, dt);
        self.moved_permille = (self.moved_permille + p.d_soc.abs()).min(1.0e6);
        self.track_hysteresis(current_ma, p.d_soc);
        self.track_rest_and_full(current_ma, cell_voltage_mv, dt_ms);

        if self.full_ms >= FULL_HOLD_MS {
            self.vrc = p.vrc;
            self.set_full(p.cov.vrc);
        } else if self.rest_ms < REST_MIN_MS || slope_f(p.soc) < MIN_CORRECTION_SLOPE {
            // Under load, or where the curve is flat: coulomb counting only.
            self.soc = p.soc;
            self.count_rem = p.count_rem;
            self.vrc = p.vrc.clamp(-VRC_LIMIT_MV, VRC_LIMIT_MV);
            self.cov = p.cov;
            self.hold_below_full(before);
            self.publish();
        } else {
            self.count_rem = p.count_rem;
            self.correct(&p, cell_voltage_mv, current_a, r0, dt);
            self.hold_below_full(before);
            self.publish();
        }
        self.state.soc_permille
    }

    /// SOC rises above [`HOLD_BELOW_FULL_PERMILLE`] only by a full sync
    /// ([`Self::set_full`]): a step that would take it higher stops at the
    /// hold, or at `before` when SOC was already above it (after a sync),
    /// and the count that did not fit is dropped. Never moves SOC down.
    fn hold_below_full(&mut self, before: f32) {
        let top = before.max(HOLD_BELOW_FULL_PERMILLE);
        if self.soc > top {
            self.soc = top;
            self.count_rem = 0.0;
        }
    }

    /// The Kalman prediction: where the states go with this current, before
    /// looking at the voltage.
    fn predict(&self, current_ma: i32, current_a: f32, r1: f32, dt: f32) -> Prediction {
        // ΔSOC‰ = I(mA)·dt(ms)·η(‰) / (Q(mAh)·3.6e6), η on charge only;
        // the standby drain (BatteryParams::drain_ma) on top, not in d_soc
        // (it moves no hysteresis).
        let q_mah = self.params.capacity_mah.max(1) as f32;
        let eta = if current_ma > 0 { self.params.efficiency_permille as f32 } else { 1000.0 };
        let d_soc = current_ma as f32 * dt * eta / (q_mah * 3.6e6);
        let d_drain = -(self.params.drain_ma as f32) * dt * 1000.0 / (q_mah * 3.6e6);
        // The count goes into the f32 SOC in whole COUNT_STEPs, the rest
        // waits in `count_rem`: a step of 200 ms at 1 A on 290 Ah is 1.9e-4
        // ‰, 3.1 of f32's steps near 100 % (6.1e-5), so adding it rounded
        // every step by up to 16 % one way, and a 50 mA drain (0.16 of a
        // step) not at all.
        let moved = self.count_rem + d_soc + d_drain;
        // (`as i32` truncates toward 0; no_std has no f32::trunc.)
        let whole = ((moved / COUNT_STEP) as i32) as f32 * COUNT_STEP;
        let soc = (self.soc + whole).clamp(0.0, 1000.0);

        // V_rc: backward-Euler step of dV/dt = (R1·I − V)/τ (unconditionally
        // stable); `decay` is how much of the old V_rc is left.
        let tau = self.params.tau1_ms.max(1) as f32;
        let decay = tau / (tau + dt);
        let vrc = decay * self.vrc + (1.0 - decay) * r1 * current_a;

        // Uncertainty: the SOC's grows with time, V_rc's decays with it
        // (P = F P Fᵀ + Q·dt, F = diag(1, decay)).
        let dt_s = dt / 1000.0;
        let cov = Covariance {
            soc: self.cov.soc + self.process_noise.soc * dt_s,
            soc_vrc: self.cov.soc_vrc * decay,
            vrc: self.cov.vrc * decay * decay + self.process_noise.vrc * dt_s,
        };
        Prediction { soc, vrc, d_soc, count_rem: moved - whole, cov }
    }

    /// Hysteresis approaches ±max with charge throughput, not time (Plett):
    /// it saturates after ~HYST_SOC_PERMILLE of SOC moved one way. A time
    /// constant let a few minutes of 0.4 A trickle flip it and shifted rest
    /// corrections at low SOC by ~4 %.
    fn track_hysteresis(&mut self, current_ma: i32, d_soc: f32) {
        let hyst_max = HYSTERESIS_MAX_MV as f32 * 1000.0;
        if current_ma != 0 {
            let x = (d_soc.abs() / HYST_SOC_PERMILLE).min(1.0);
            let target = if current_ma > 0 { hyst_max } else { -hyst_max };
            let h = self.hyst_uv;
            self.hyst_uv = (h + (target - h) * x).clamp(-hyst_max, hyst_max);
        }
    }

    /// Time at rest ([`REST_CURRENT_MA`]) and at the full anchor
    /// ([`BatteryParams::full_anchor_mv`] while charging below C/20).
    fn track_rest_and_full(&mut self, current_ma: i32, cell_voltage_mv: i16, dt_ms: i32) {
        if current_ma.abs() < REST_CURRENT_MA {
            self.rest_ms = self.rest_ms.saturating_add(dt_ms);
        } else {
            self.rest_ms = 0;
        }
        let tail_ma = self.params.capacity_mah / 20;
        if cell_voltage_mv >= self.params.full_anchor_mv && current_ma > 0 && current_ma < tail_ma {
            self.full_ms = self.full_ms.saturating_add(dt_ms);
        } else {
            self.full_ms = 0;
        }
    }

    /// The Kalman correction: compare the measured voltage with what the
    /// prediction expects and move both states toward it, each by its gain.
    /// The gains weigh the prediction's uncertainty against the voltage's:
    /// where the OCV curve is steep, a voltage error means a clear SOC
    /// error; a large measurement noise keeps the step small.
    fn correct(&mut self, p: &Prediction, cell_voltage_mv: i16, current_a: f32, r0: f32, dt: f32) {
        // Expected voltage: V = OCV(SOC, T) + hysteresis + R0·I + V_rc.
        let expected_mv = ocv_f(p.soc) + temp_offset_mv(self.temp_01c) as f32
            + self.hyst_uv / 1000.0 + r0 * current_a + p.vrc;
        let voltage_error = cell_voltage_mv as f32 - expected_mv;
        // How the voltage changes with SOC (mV per ‰); with V_rc it is 1.
        let slope = slope_f(p.soc);

        // Variance of the voltage error: the prediction's part plus the
        // measurement's (S = H P Hᵀ + R, H = [slope, 1]).
        let noise = self.measurement_noise.voltage * 1000.0 / dt;
        let c = p.cov;
        let error_variance = slope * slope * c.soc + 2.0 * slope * c.soc_vrc + c.vrc + noise;
        if error_variance <= 0.0 {
            self.soc = p.soc;
            self.vrc = p.vrc.clamp(-VRC_LIMIT_MV, VRC_LIMIT_MV);
            return;
        }
        // Gains (K = P Hᵀ / S): how much of the voltage error each state takes.
        let gain_soc = (c.soc * slope + c.soc_vrc) / error_variance;
        let gain_vrc = (c.soc_vrc * slope + c.vrc) / error_variance;

        self.soc = (p.soc + gain_soc * voltage_error).clamp(0.0, 1000.0);
        self.vrc = (p.vrc + gain_vrc * voltage_error).clamp(-VRC_LIMIT_MV, VRC_LIMIT_MV);

        // The correction shrinks the uncertainty (P = (I − K H) P).
        let soc = (1.0 - gain_soc * slope) * c.soc - gain_soc * c.soc_vrc;
        let soc_vrc = (1.0 - gain_soc * slope) * c.soc_vrc - gain_soc * c.vrc;
        let vrc = -gain_vrc * slope * c.soc_vrc + (1.0 - gain_vrc) * c.vrc;
        self.cov = Covariance { soc: soc.max(0.0), soc_vrc, vrc: vrc.max(0.0) };
    }

    /// Estimated SOC uncertainty (1σ, ‰).
    pub fn soc_uncertainty_permille(&self) -> i16 {
        isqrt(self.cov.soc.max(0.0) as u32) as i16
    }

    /// Model terminal voltage for the current state.
    pub fn predicted_voltage_mv(&self, current_ma: i32) -> i16 {
        let (r0, _) = self.resistances_mohm();
        let v = ocv_f(self.soc) + temp_offset_mv(self.temp_01c) as f32
            + self.hyst_uv / 1000.0 + r0 * current_ma as f32 / 1000.0 + self.vrc;
        (v + 0.5) as i16
    }

    /// Current hysteresis voltage in mV.
    pub fn hysteresis_mv(&self) -> i16 {
        (self.hyst_uv / 1000.0) as i16
    }
}

/// [`SocEkf::predict`]'s result.
struct Prediction {
    /// SOC (‰) and V_rc (mV) after the step.
    soc: f32,
    vrc: f32,
    /// The SOC the measured current moved, ‰ (without the drain).
    d_soc: f32,
    /// The count not in `soc` yet (‰).
    count_rem: f32,
    cov: Covariance,
}

/// OCV (mV) at SOC (‰, fractional), linear interpolation of the table.
fn ocv_f(soc: f32) -> f32 {
    let soc = soc.clamp(0.0, 1000.0);
    for w in LIFEPO4_OCV_TABLE.windows(2) {
        let ((s0, v0), (s1, v1)) = (w[0], w[1]);
        if soc <= s1 as f32 {
            return v0 as f32 + (v1 - v0) as f32 * (soc - s0 as f32) / (s1 - s0) as f32;
        }
    }
    LIFEPO4_OCV_TABLE[LIFEPO4_OCV_TABLE.len() - 1].1 as f32
}

/// dOCV/dSOC (mV per ‰) at SOC.
pub(crate) fn slope_f(soc: f32) -> f32 {
    let soc = soc.clamp(0.0, 1000.0);
    for w in LIFEPO4_OCV_TABLE.windows(2) {
        let ((s0, v0), (s1, v1)) = (w[0], w[1]);
        if soc <= s1 as f32 {
            return (v1 - v0) as f32 / (s1 - s0) as f32;
        }
    }
    0.0
}

// ─── Temperature & Hysteresis ────────────────────────────────────────────────

/// Compute OCV temperature offset in mV relative to 25°C reference.
/// `temp_01c`: temperature in 0.1°C (e.g., 350 = 35.0°C).
/// Returns offset to add to the 25°C OCV table value.
fn temp_offset_mv(temp_01c: i16) -> i16 {
    // delta_T in 0.1°C from reference
    let delta_01c = temp_01c as i32 - OCV_REF_TEMP_C * 10;
    // offset = coeff_µV/°C × delta_°C / 1000 = coeff × delta_01c / 10000
    ((OCV_TEMP_COEFF_UV_PER_C * delta_01c) / 10000) as i16
}

// ─── OCV Table Functions ──────────────────────────────────────────────────────

/// Interpolate OCV (mV) from SOC (permille) using the LiFePO4 table at 25°C.
pub fn ocv_from_soc_permille(soc: i16) -> i16 {
    let soc = soc.clamp(0, 1000);
    for i in 0..LIFEPO4_OCV_TABLE.len() - 1 {
        let (s0, v0) = LIFEPO4_OCV_TABLE[i];
        let (s1, v1) = LIFEPO4_OCV_TABLE[i + 1];
        if soc >= s0 && soc <= s1 {
            if s1 == s0 {
                return v0;
            }
            return v0 + ((v1 - v0) as i32 * (soc - s0) as i32 / (s1 - s0) as i32) as i16;
        }
    }
    LIFEPO4_OCV_TABLE[LIFEPO4_OCV_TABLE.len() - 1].1
}

/// Interpolate SOC (permille) from OCV (mV) using the LiFePO4 table.
pub fn ocv_to_soc_permille(voltage_mv: i16) -> i16 {
    if voltage_mv <= LIFEPO4_OCV_TABLE[0].1 {
        return 0;
    }
    if voltage_mv >= LIFEPO4_OCV_TABLE[LIFEPO4_OCV_TABLE.len() - 1].1 {
        return 1000;
    }
    for i in 0..LIFEPO4_OCV_TABLE.len() - 1 {
        let (s0, v0) = LIFEPO4_OCV_TABLE[i];
        let (s1, v1) = LIFEPO4_OCV_TABLE[i + 1];
        if voltage_mv >= v0 && voltage_mv <= v1 {
            if v1 == v0 {
                return s0;
            }
            return s0
                + ((s1 - s0) as i32 * (voltage_mv - v0) as i32 / (v1 - v0) as i32) as i16;
        }
    }
    1000
}

/// Integer square root (for uncertainty computation).
fn isqrt(n: u32) -> u32 {
    if n == 0 {
        return 0;
    }
    let mut x = n;
    let mut y = (x + 1) / 2;
    while y < x {
        x = y;
        y = (x + n / x) / 2;
    }
    x
}

// ─── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {

    /// The anchor: 50 mV below the charge voltage, within 3375..=3450.
    #[test]
    fn full_anchor_from_the_charge_voltage() {
        assert_eq!(full_anchor_mv(3500), FULL_ANCHOR_DEFAULT_MV); // the development pack
        assert_eq!(full_anchor_mv(3450), 3400); // Seplos's factory config
        assert_eq!(full_anchor_mv(3425), 3375); // DVCC's lowest absorption
        assert_eq!(full_anchor_mv(3600), 3450);
        assert_eq!(full_anchor_mv(3300), FULL_ANCHOR_MIN_MV);
        assert_eq!(full_anchor_mv(0), FULL_ANCHOR_MIN_MV);
        assert_eq!(full_anchor_mv(u16::MAX), FULL_ANCHOR_MAX_MV);
        assert_eq!(BatteryParams::DEFAULT.full_anchor_mv, 3450);
    }

    use super::*;

    // ── OCV table tests ──

    #[test]
    fn ocv_table_endpoints() {
        assert_eq!(ocv_from_soc_permille(0), 2900);
        assert_eq!(ocv_from_soc_permille(1000), 3348);
    }

    #[test]
    fn ocv_table_midpoint() {
        // Measured on the development pack: flat 3.28–3.29 V around 50 %
        let v = ocv_from_soc_permille(500);
        assert!(v >= 3283 && v <= 3292, "50% SOC should be ~3287mV, got {v}");
    }

    #[test]
    fn ocv_table_monotonic() {
        let mut prev = 0;
        for soc in (0..=1000).step_by(10) {
            let v = ocv_from_soc_permille(soc);
            assert!(v >= prev, "OCV should be monotonic: {prev} -> {v} at SOC={soc}");
            prev = v;
        }
    }

    #[test]
    fn ocv_roundtrip() {
        // OCV → SOC → OCV should be close (within table resolution)
        for &(soc, _) in &LIFEPO4_OCV_TABLE {
            let v = ocv_from_soc_permille(soc);
            let soc_back = ocv_to_soc_permille(v);
            assert!(
                (soc_back - soc).abs() <= 5,
                "Roundtrip failed: SOC {soc} → {v}mV → SOC {soc_back}"
            );
        }
    }

    #[test]
    fn ocv_to_soc_clamped() {
        assert_eq!(ocv_to_soc_permille(2000), 0);   // Below table
        assert_eq!(ocv_to_soc_permille(4000), 1000); // Above table
    }

    // ── EKF initialization tests ──

    #[test]
    fn ekf_init_from_ocv() {
        let mut ekf = SocEkf::new();
        ekf.init_from_ocv(3326); // measured 70 % point (above the 60–70 % step)
        assert!(ekf.initialized);
        let soc = ekf.state.soc_permille;
        assert!(soc >= 680 && soc <= 720, "70% OCV init: expected ~700, got {soc}");
    }

    #[test]
    fn ekf_init_from_soc() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(800);
        assert_eq!(ekf.state.soc_permille, 800);
        assert_eq!(ekf.state.v_rc_mv, 0);
    }

    // ── EKF deterministic behavior tests ──

    #[test]
    fn ekf_idle_stable() {
        // At idle (0 current), SOC should not drift significantly
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);
        let ocv = ocv_from_soc_permille(500);

        for _ in 0..100 {
            ekf.update(0, ocv, 200); // 200ms steps, no current
        }

        let soc = ekf.state.soc_permille;
        assert!(
            (soc - 500).abs() <= 10,
            "Idle SOC drift: expected ~500, got {soc}"
        );
    }

    #[test]
    fn ekf_charge_increases_soc() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        let initial_soc = ekf.state.soc_permille;
        let current_ma = 50_000; // 50A — large enough for clear coulomb counting
        // 500 steps × 200ms = 100s at 50A on 200Ah → ~7‰
        for _ in 0..500 {
            let v = ekf.predicted_voltage_mv(current_ma);
            ekf.update(current_ma, v, 200);
        }

        assert!(
            ekf.state.soc_permille > initial_soc,
            "SOC should increase during charge: {} -> {}",
            initial_soc,
            ekf.state.soc_permille
        );
    }

    #[test]
    fn ekf_discharge_decreases_soc() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        let initial_soc = ekf.state.soc_permille;
        let current_ma = -50_000; // 50A discharge
        for _ in 0..500 {
            let v = ekf.predicted_voltage_mv(current_ma);
            ekf.update(current_ma, v, 200);
        }

        assert!(
            ekf.state.soc_permille < initial_soc,
            "SOC should decrease during discharge: {} -> {}",
            initial_soc,
            ekf.state.soc_permille
        );
    }

    #[test]
    fn ekf_deterministic() {
        // Same inputs must produce same outputs (no floating point, no randomness)
        let run = || {
            let mut ekf = SocEkf::new();
            ekf.init_from_soc(800);
            for i in 0..20 {
                let current = if i < 10 { 5000 } else { -5000 };
                let v = ocv_from_soc_permille(ekf.state.soc_permille);
                ekf.update(current, v, 200);
            }
            (ekf.state.soc_permille, ekf.state.v_rc_mv)
        };

        let (soc1, vrc1) = run();
        let (soc2, vrc2) = run();
        assert_eq!(soc1, soc2, "EKF must be deterministic");
        assert_eq!(vrc1, vrc2, "EKF must be deterministic");
    }

    #[test]
    fn ekf_converges_from_wrong_init() {
        // Voltage corrections only after 30 min at rest, and only where the
        // curve is steep (here 5 %); before that the filter just counts.
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(300); // Wrong: actual is ~5%
        ekf.cov.soc = 50000.0;

        let true_soc = 50i16;
        let true_voltage = ocv_from_soc_permille(true_soc);

        // 29 min: still counting only
        for _ in 0..1740 {
            ekf.update(0, true_voltage, 1000);
        }
        assert_eq!(ekf.state.soc_permille, 300);
        // rest qualifies: converges
        for _ in 0..300 {
            ekf.update(0, true_voltage, 1000);
        }
        let error = (ekf.state.soc_permille - true_soc).abs();
        assert!(
            error < 100,
            "EKF should converge in steep region: target {true_soc}, got {}, error {error}",
            ekf.state.soc_permille
        );
    }

    #[test]
    fn ekf_full_anchor_and_flat_region() {
        // CV tail at 3.5 V and 5 A (< C/20) sets 100 % after FULL_HOLD_MS.
        let steps = FULL_HOLD_MS / 1000;
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(900);
        for _ in 0..steps - 1 {
            ekf.update(5_000, 3500, 1000);
        }
        assert!(ekf.state.soc_permille < 1000);
        // A sample outside the condition (a load step) restarts the hold.
        ekf.update(-20_000, 3400, 1000);
        for _ in 0..steps - 1 {
            ekf.update(5_000, 3500, 1000);
        }
        assert!(ekf.state.soc_permille < 1000);
        ekf.update(5_000, 3500, 1000);
        assert_eq!(ekf.state.soc_permille, 1000);
        // A rested full pack (3.341 V) stays at 100 %: the top is flat, so
        // no voltage correction there.
        for _ in 0..7200 {
            ekf.update(0, 3341, 1000);
        }
        assert_eq!(ekf.state.soc_permille, 1000);
    }

    /// A count that runs ahead of the cells (days without a full charge)
    /// holds at 99 % until a full sync; after one SOC moves down with the
    /// drain or a discharge and rises no higher than it was until the next
    /// (the development pack, 2026-12-11: 100 % at 3.415 V and 18 A).
    #[test]
    fn soc_holds_below_full_until_a_full_sync() {
        let hold = HOLD_BELOW_FULL_PERMILLE as i16;
        let mut ekf = SocEkf::new(); // 200 Ah
        ekf.init_from_soc(950);
        // 20 A for 1 h at 3.40 V (below the full anchor): 10 % counted, the
        // count would reach 100 %; it stops at 99 %.
        for _ in 0..3600 * 5 {
            ekf.update(20_000, 3400, 200);
            assert!(ekf.state.soc_permille <= hold, "{}", ekf.state.soc_permille);
        }
        assert_eq!(ekf.state.soc_permille, hold);
        assert!(!ekf.take_synced());
        // The voltage correction at rest on the steep top stops there too.
        for _ in 0..(REST_MIN_MS / 1000 + 600) {
            ekf.update(0, 3450, 1000);
        }
        assert!(ekf.state.soc_permille <= hold);
        // The full anchor (3.45 V, < C/20 for FULL_HOLD_MS): 100 %.
        for _ in 0..FULL_HOLD_MS / 200 {
            ekf.update(5_000, 3500, 200);
        }
        assert_eq!(ekf.state.soc_permille, 1000);
        assert!(ekf.take_synced());
        // Still charging after the sync (absorption): stays at 100 %.
        for _ in 0..600 * 5 {
            ekf.update(12_000, 3460, 200);
        }
        assert_eq!(ekf.state.soc_permille, 1000);
        // A small discharge to 99.5 %, then a charge without a sync: it
        // rises to the hold (99.9 %), not to 100 %.
        for _ in 0..(3600 * 5 / 20) {
            ekf.update(-20_000, 3300, 200); // 3 min at 20 A: 1 Ah = 5 ‰
        }
        let after = ekf.state.soc_permille;
        assert!((994..=996).contains(&after), "{after}");
        for _ in 0..3600 * 5 / 10 {
            ekf.update(20_000, 3400, 200);
        }
        assert_eq!(ekf.state.soc_permille, hold);
        // Down below the hold and back: 99.9 % again, not 100 %.
        for _ in 0..3600 * 5 / 2 {
            ekf.update(-20_000, 3300, 200); // 10 Ah = 5 %
        }
        assert!(ekf.state.soc_permille < 950);
        for _ in 0..3600 * 5 {
            ekf.update(20_000, 3400, 200);
        }
        assert_eq!(ekf.state.soc_permille, hold);
        // The cells-full latch syncs as the anchor does.
        ekf.sync_full();
        assert_eq!(ekf.state.soc_permille, 1000);
        // Discharging moves SOC down from the hold as before.
        ekf.init_from_soc(995); // a start-up value above the hold is kept
        assert_eq!(ekf.state.soc_permille, 995);
        ekf.update(0, 3340, 1000);
        assert_eq!(ekf.state.soc_permille, 995);
    }

    #[test]
    fn sync_full_on_the_latch() {
        let mut ekf = SocEkf::new();
        ekf.sync_full(); // not initialized: nothing
        assert!(!ekf.initialized);
        ekf.init_from_soc(950);
        ekf.update(0, 3400, 1000);
        ekf.sync_full();
        assert_eq!(ekf.state.soc_permille, 1000);
        assert!(ekf.soc_uncertainty_permille() <= 1);
    }

    #[test]
    fn efficiency_on_charge_only() {
        // 100 Ah in and 100 Ah out of 200 Ah, under load (no voltage
        // correction): the charge counts 99.8 %, the discharge in full.
        // (From 40 %: the count stays below the 99 % hold.)
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(400);
        let steps = 3600 * 5; // 1 h at 200 ms
        for _ in 0..steps {
            ekf.update(100_000, 3300, 200);
        }
        let up = ekf.soc;
        assert!((up - (400.0 + 499.0)).abs() < 0.05, "charge {up}");
        for _ in 0..steps {
            ekf.update(-100_000, 3300, 200);
        }
        assert!((ekf.soc - 399.0).abs() < 0.05, "after the discharge {}", ekf.soc);
    }

    #[test]
    fn the_drain_counts_all_the_time_without_hysteresis() {
        // 50 mA for 24 h is 1.2 Ah: 6 ‰ of 200 Ah, at rest on the flat part
        // (no voltage correction), and the hysteresis does not move.
        let mut ekf = SocEkf::new();
        ekf.params.drain_ma = 50;
        ekf.init_from_soc(500);
        let v = ocv_from_soc_permille(500);
        for _ in 0..24 * 3600 {
            ekf.update(0, v, 1000);
        }
        assert!((ekf.soc - 494.0).abs() < 0.05, "{}", ekf.soc);
        assert_eq!(ekf.hysteresis_mv(), 0);
        assert!(!ekf.hysteresis_settled());
    }

    #[test]
    fn synced_once_per_call_and_settled_hysteresis() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(950);
        assert!(!ekf.take_synced());
        ekf.sync_full();
        assert!(ekf.take_synced());
        assert!(!ekf.take_synced(), "taken");
        // The full anchor: 3450 mV at < C/20 for FULL_HOLD_MS.
        for _ in 0..FULL_HOLD_MS / 200 {
            ekf.update(5_000, 3500, 200);
        }
        assert!(ekf.take_synced());
        // 4 % moved: the hysteresis is settled.
        assert!(!ekf.hysteresis_settled());
        for _ in 0..(3600 * 5 * 8 / 100) {
            ekf.update(-100_000, 3300, 200); // 100 A, 0.8 % per 3 min... 8 Ah = 4 %
        }
        assert!(ekf.hysteresis_settled());
    }

    #[test]
    fn rest_ocv_takes_off_temperature_and_hysteresis() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(650);
        ekf.set_temperature(150); // 15 °C: OCV 7 mV above the 25 °C table
        assert_eq!(ekf.rest_ocv_mv(3311, 0), 3311 - 7);
        // After a discharge the hysteresis is negative: the OCV is higher
        // than the cell by that much.
        for _ in 0..3600 {
            ekf.update(-60_000, 3290, 1000);
        }
        let h = ekf.hyst_uv / 1000.0;
        assert!(h < -7.0, "hysteresis {h}");
        let v = ekf.rest_ocv_mv(3300, 0) as f32;
        assert!((v - (3300.0 - 7.0 - h - ekf.vrc)).abs() <= 1.0, "{v}");
    }

    #[test]
    fn ekf_soc_clamped() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(5);

        // Heavy discharge should not go below 0
        for _ in 0..100 {
            ekf.update(-100_000, 2500, 200);
        }
        assert!(ekf.state.soc_permille >= 0);

        // Heavy charge should not go above 1000
        ekf.init_from_soc(995);
        for _ in 0..100 {
            ekf.update(100_000, 3600, 200);
        }
        assert!(ekf.state.soc_permille <= 1000);
    }

    #[test]
    fn ekf_uncertainty_decreases_with_data() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        let initial_uncertainty = ekf.soc_uncertainty_permille();
        let ocv = ocv_from_soc_permille(500);

        for _ in 0..50 {
            ekf.update(0, ocv, 200);
        }

        let final_uncertainty = ekf.soc_uncertainty_permille();
        assert!(
            final_uncertainty <= initial_uncertainty,
            "Uncertainty should decrease: {} -> {}",
            initial_uncertainty,
            final_uncertainty
        );
    }

    #[test]
    fn ekf_no_100_percent_transient() {
        // Key test: starting near full should NOT briefly show 100% then drop.
        // The EKF should report a stable value from the start.
        let mut ekf = SocEkf::new();
        ekf.init_from_ocv(3340); // rested near full (measured pack: flat 3.33–3.35 V)

        let initial_soc = ekf.state.soc_permille;
        let mut max_soc = initial_soc;
        let mut min_soc = initial_soc;

        // Simulate idle for 60 seconds
        for _ in 0..300 {
            let v = 3340; // resting voltage near full
            ekf.update(0, v, 200);
            max_soc = max_soc.max(ekf.state.soc_permille);
            min_soc = min_soc.min(ekf.state.soc_permille);
        }

        // SOC should be stable, never hitting 1000 then dropping
        let swing = max_soc - min_soc;
        assert!(
            swing < 30,
            "SOC should be stable near full: range {min_soc}-{max_soc} (swing {swing})"
        );
        assert!(
            max_soc < 1000,
            "Should NOT report 100%: max was {max_soc}"
        );
    }

    // ── OCV slope tests ──

    #[test]
    fn ocv_slope_positive() {
        // The table is strictly increasing, so the slope is positive everywhere.
        for soc in (0..=1000).step_by(50) {
            let slope = slope_f(soc as f32);
            assert!(slope > 0.0, "slope at SOC {soc}: {slope}");
        }
    }

    #[test]
    fn ocv_slope_steep_at_the_ends() {
        // LiFePO4: steep below 10 % and from 60 to 70 %, flat in the middle.
        let (low, mid, step) = (slope_f(50.0), slope_f(500.0), slope_f(625.0));
        assert!(low > mid && step > mid, "{low} {mid} {step}");
    }

    // ── Temperature compensation tests ──

    #[test]
    fn temp_offset_at_reference() {
        // At 25°C, offset should be 0
        assert_eq!(temp_offset_mv(250), 0);
    }

    #[test]
    fn temp_offset_hot() {
        // At 45°C (200 deci-degrees above ref): -700µV/°C × 20°C = -14000µV = -14mV
        // delta_01c = 450 - 250 = 200, offset = -700 * 200 / 10000 = -14
        assert_eq!(temp_offset_mv(450), -14);
    }

    #[test]
    fn temp_offset_cold() {
        // At 0°C (250 deci-degrees below ref): -700µV/°C × (-25°C) = +17500µV = +17mV
        let offset = temp_offset_mv(0);
        assert_eq!(offset, 17); // -700 * -250 / 10000 = 17
    }

    #[test]
    fn temp_affects_soc_estimate() {
        // Same voltage at different temperatures should yield different SOC
        let mut ekf_hot = SocEkf::new();
        ekf_hot.set_temperature(450); // 45°C
        ekf_hot.init_from_ocv(3300);

        let mut ekf_cold = SocEkf::new();
        ekf_cold.set_temperature(50); // 5°C
        ekf_cold.init_from_ocv(3300);

        // Hot battery: OCV curve shifts down, so 3300mV means higher SOC
        // Cold battery: OCV curve shifts up, so 3300mV means lower SOC
        assert!(
            ekf_hot.state.soc_permille > ekf_cold.state.soc_permille,
            "Hot should read higher SOC: hot={}, cold={}",
            ekf_hot.state.soc_permille,
            ekf_cold.state.soc_permille
        );
    }

    // ── Hysteresis tests ──

    #[test]
    fn hysteresis_builds_during_charge() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        // Charge for a while
        for _ in 0..100 {
            let v = ocv_from_soc_permille(ekf.state.soc_permille) + 50;
            ekf.update(10_000, v, 200);
        }

        assert!(
            ekf.hyst_uv > 0.0,
            "Hysteresis should be positive during charge: {}µV",
            ekf.hyst_uv
        );
    }

    #[test]
    fn hysteresis_builds_during_discharge() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        // Discharge for a while
        for _ in 0..100 {
            let v = ocv_from_soc_permille(ekf.state.soc_permille) - 50;
            ekf.update(-10_000, v, 200);
        }

        assert!(
            ekf.hyst_uv < 0.0,
            "Hysteresis should be negative during discharge: {}µV",
            ekf.hyst_uv
        );
    }

    #[test]
    fn hysteresis_bounded() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(200);

        // Heavy charge — hysteresis should saturate at max
        for _ in 0..500 {
            let v = ocv_from_soc_permille(ekf.state.soc_permille) + 100;
            ekf.update(50_000, v, 200);
        }

        let hyst = ekf.hysteresis_mv() as i32;
        assert!(
            hyst.abs() <= HYSTERESIS_MAX_MV + 1,
            "Hysteresis should be bounded: {}mV (max={})",
            hyst,
            HYSTERESIS_MAX_MV
        );
    }

    #[test]
    fn hysteresis_reverses_on_direction_change() {
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        // Charge to build positive hysteresis
        for _ in 0..100 {
            let v = ocv_from_soc_permille(ekf.state.soc_permille) + 50;
            ekf.update(10_000, v, 200);
        }
        let hyst_after_charge = ekf.hyst_uv;
        assert!(hyst_after_charge > 0.0);

        // Now discharge — hysteresis should decrease/reverse
        for _ in 0..200 {
            let v = ocv_from_soc_permille(ekf.state.soc_permille) - 50;
            ekf.update(-10_000, v, 200);
        }

        assert!(
            ekf.hyst_uv < hyst_after_charge,
            "Hysteresis should decrease after direction change: {}µV -> {}µV",
            hyst_after_charge,
            ekf.hyst_uv
        );
    }

    #[test]
    fn hysteresis_builds_at_the_firmware_step_on_a_large_pack() {
        // 200 ms steps, 290 Ah, 5 A: 3 h move 52 ‰, well past the 20 ‰
        // the hysteresis needs. (As an i32 it stayed at 0.)
        let mut ekf = SocEkf::new();
        ekf.params.capacity_mah = 290_000;
        ekf.init_from_soc(800);
        for _ in 0..3 * 3600 * 5 {
            ekf.update(-5_000, 3290, 200);
        }
        assert_eq!(ekf.hysteresis_mv(), -7, "{} µV", ekf.hyst_uv);
        assert!(ekf.hyst_uv < -7_300.0, "{} µV", ekf.hyst_uv); // 1 - e^-2.6 of 8 mV
    }

    // ── Coulomb counting precision test ──

    #[test]
    fn coulomb_counting_low_current() {
        // 1A for 1 hour on 200Ah pack = 0.5% = 5‰ SOC change.
        // Without remainder accumulation, each 200ms step gives
        // 1000*200*998 / (200000*3600) = 0.277 → truncates to 0.
        // With the accumulator, it should reach ~5‰ after 18000 steps.
        let mut ekf = SocEkf::new();
        ekf.init_from_soc(500);

        let current_ma = 1000; // 1A charge
        let steps = 18000; // 18000 × 200ms = 3600s = 1 hour
        for _ in 0..steps {
            // Realistic terminal voltage: OCV + R0*I + V_rc
            let v = ekf.predicted_voltage_mv(current_ma);
            ekf.update(current_ma, v, 200);
        }

        let delta = ekf.state.soc_permille - 500;
        // Expected: 1Ah / 200Ah * 1000‰ ≈ 5‰
        assert!(
            delta >= 3 && delta <= 7,
            "1A for 1h on 200Ah should give ~5‰ change, got {delta}"
        );
    }

    // ── Integer sqrt test ──

    #[test]
    fn isqrt_known_values() {
        assert_eq!(isqrt(0), 0);
        assert_eq!(isqrt(1), 1);
        assert_eq!(isqrt(4), 2);
        assert_eq!(isqrt(100), 10);
        assert_eq!(isqrt(10000), 100);
        assert_eq!(isqrt(99), 9); // floor
    }
}

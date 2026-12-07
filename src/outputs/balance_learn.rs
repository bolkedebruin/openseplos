//! Balancing, learned per pack, step 2 (TODO "Balancing by charge, learned
//! per pack"; open-source goal: nothing fitted to one pack). Report-only:
//! the learner measures and publishes; balancing (`outputs::balance`) does
//! not use it yet.
//!
//! Once a second (the BMS task, [`Learner::tick`]) it gets the cell
//! voltages, the pack current and the balance mask, and keeps:
//! - **relative resistance** per cell (the cell and its connections, minus
//!   the cells' average): in 600 s windows on the plateau (every cell below
//!   3400 mV) with at least 20 A of current swing, the slope of (cell -
//!   mean of cells) against current; the median of the last 9 windows;
//! - **the average cell's resistance** (absolute, for a charge limit that
//!   allows for the voltage the current adds; cell c's is this plus its
//!   relative resistance): in the same windows, the slope of the sum of
//!   the cells against current with a time trend (the charge the current
//!   moves), when the current does not just follow time; per 5 °C band of
//!   the cells' mean temperature, the median of its last 9 windows, each
//!   scaled to the band's centre temperature (5 % per °C, `normalized`;
//!   since 2026-12-07, `src/soc/SOH.md`) (LFP
//!   resistance falls with temperature: on the development pack 0.96 mΩ at 13 °C,
//!   0.64 mΩ at 18 °C, batlog 24-28 Nov 2026). It covers the minutes after
//!   a current change, not only the instant step;
//! - **knee lag** per charge: a charge (above 2 A) that brings the highest
//!   cell to 3390..3430 mV starts a run, which lasts until the pack
//!   discharges (below -2 A) or a 30 s gap; each cell's voltage, less its
//!   relative resistance times the current, crosses 3450 mV at some point,
//!   and its lag is the charge (mAh) that flowed after the first cell
//!   crossed until it did (0xFFFF if it did not within the run). A run
//!   is a knee charge only when at least 3/4 of the cells crossed in it;
//!   one that stopped with fewer is ignored (no lags, no count, the bleed
//!   time runs on), as what the few lags show is how the charge stopped
//!   (replay 23-28 Nov: a run in which cells 8 and 9 crossed, paired with
//!   a full one, gave +-7652 µA of leakage);
//! - **bleed time** per cell since the last knee charge (minutes);
//! - from two knee charges in a row: the **balance current** (one value
//!   for all cells, which share one resistor value) and each cell's
//!   **relative leakage** (µA, + = loses charge faster than the average).
//!   Bleeding a cell for t hours at I mA leaves it I*t mAh emptier, so it
//!   crosses I*t mAh later; what bleeding does not explain over the time
//!   between the charges is leakage.
//!
//! **Windows that are not believed** (2026-12-06, `charge::ccl` uses the
//! resistance for the charge limit): a window during which the BMS had a
//! failure, a protection, a stale AFE, no current reading or an
//! uncalibrated current zero ([`Sample::paused`]), or in which any cell
//! bled (the bleed current runs through the sense wires and moves that
//! cell's reading), is dropped whole, for every cell; so are windows whose average-cell fit the
//! current's trend or the range rejects. Each kind is counted
//! ([`Learned::rejected`], since the start). Per band the spread of the
//! kept windows (half the interquartile range, [`Learned::r_abs_spread_uohm`])
//! is kept with the median, for `charge::ccl`'s checks.
//!
//! The first two follow `tools/balance_analysis.py` (`cargo learn-replay`
//! runs this code on the same batlog recordings). [`Learned`] goes to the
//! EEPROM (two copies, [`COPY_ADDRS`], in the unused tails of history
//! slots 1-4 and 12-17, `storage::copies`) after
//! each knee charge and every hour, is read back at start-up, and is
//! published over Modbus FC04 0xA100 (`comms::modbus::openseplos`).

use crate::shared::Shared;
use core::sync::atomic::AtomicBool;

pub const MAX_CELLS: usize = 16;

/// The learner's results, copied by the BMS task (which owns the learner)
/// for Modbus FC04 0xA100 and the persist task.
pub static REPORT: Shared<Learned> = Shared::new(Learned::EMPTY);
/// The learner asks for a save: the persist task writes [`REPORT`].
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);
/// A Modbus write asked to forget the resistances (0xA00B): the BMS task
/// carries it out (`charge::ccl::reset_resistance`: the learner's and the
/// charge limit's baselines in one step).
pub static RESET_REQ: AtomicBool = AtomicBool::new(false);
/// The EEPROM record for the BMS task, set once by the persist task (inner
/// None: nothing valid stored). Never set when the read failed: then the
/// learner stays off, so a save cannot overwrite a good record.
static RESTORE: Shared<Option<Option<Learned>>> = Shared::new(None);

pub fn set_restore(stored: Option<Learned>) {
    RESTORE.set(Some(stored));
}

/// The record from the EEPROM, once.
pub fn take_restore() -> Option<Option<Learned>> {
    RESTORE.with(|r| r.take())
}

/// The top knee (LFP), mV.
pub const KNEE_MV: u16 = 3450;
/// A run starts with the highest cell in [KNEE - 60, KNEE - 20) mV.
const RUN_ENTRY_MV: (u16, u16) = (KNEE_MV - 60, KNEE_MV - 20);
/// Charging: above 2 A; a run ends below -2 A (10 mA).
const CHARGE_10MA: i32 = 200;
const DISCHARGE_10MA: i32 = -200;
/// A gap in the samples this long ends a run (a restart, a replay gap).
const RUN_GAP_SECS: u32 = 30;
/// A run is a knee charge when at least this share of the cells crossed
/// (numerator, denominator).
const RUN_MIN_CROSSED: (usize, usize) = (3, 4);

/// Relative resistance windows.
const R_WINDOW_SECS: u32 = 600;
const R_MIN_SAMPLES: u32 = R_WINDOW_SECS / 2;
const R_MIN_SWING_10MA: i32 = 2000;
const R_PLATEAU_MV: u16 = 3400;
const R_KEEP: usize = 9;

/// The average cell's resistance is kept per band of the cells' mean
/// temperature: band k covers [5k, 5k + 5) °C, band 0 also everything
/// below, the last everything from 35 °C ([`t_band`]; `charge::ccl` then
/// applies R learned near 35 °C to hotter cells, an overestimate within
/// its cap).
pub const T_BANDS: usize = 8;
const T_BAND_DECI_C: i16 = 50;
/// A window counts for it only when the current does not just follow time
/// (r² of current against time at most this): a ramp cannot tell the
/// resistance from the charge it moves (batlog 24-28 Nov: 7 of 154 windows).
const R_ABS_MAX_TREND_R2: f32 = 0.5;
/// A window's resistance is scaled to its band's centre temperature by
/// this much per °C (1 + this x (T - centre), within the band; LFP's
/// resistance falls ~5 % per °C near 12 °C: Ea 35 kJ/mol at 285 K, the
/// development pack's windows fit 33-47 kJ/mol). Before 2026-12-07 the
/// windows went into the band's median as measured, so the median moved
/// with where in the band the season put the cells (up to +-12 % across 5
/// °C); now it is the centre's value. Within +-2.5 °C the result hardly
/// depends on the activation energy (`src/soc/SOH.md`).
const R_PER_C: f32 = 0.05;

/// `r` (µΩ) measured at `deci_c`, at its band's centre ([`R_PER_C`]); the
/// open bands (below 5 °C, from 35 °C) are scaled only from their edge.
fn normalized(r: f32, deci_c: i16) -> f32 {
    let b = t_band(deci_c) as i16;
    let lo = b * T_BAND_DECI_C;
    let d = deci_c.clamp(lo, lo + T_BAND_DECI_C) - (lo + T_BAND_DECI_C / 2);
    r * (1.0 + R_PER_C * d as f32 / 10.0)
}

/// A window's value outside this (µΩ) is not believed (the development pack's
/// windows: 570..1330).
const R_ABS_RANGE_UOHM: (f32, f32) = (100.0, 5000.0);

/// A pair of knee charges needs this much bleed contrast (sum over cells
/// of (bleed hours - mean)^2) for a balance current, and this long between
/// them for leakage.
const PAIR_MIN_CONTRAST_H2: f32 = 0.25;
const PAIR_MIN_HOURS: f32 = 24.0;
/// A balance current outside this range (mA) is not believed.
const BALANCE_MA_RANGE: (f32, f32) = (5.0, 500.0);
/// Running average over at most this many pairs.
const AVERAGE_PAIRS: f32 = 8.0;

/// Save at least this often (the bleed minutes move on).
const SAVE_EVERY_SECS: u32 = 3600;
/// A new resistance window is saved once this long after the last save
/// (windows come at most every `R_WINDOW_SECS`): a restart or a flash then
/// loses at most this much of what was learned, not up to an hour
/// (2026-11-28: a flash 36 min after the first window lost it).
const SAVE_NEW_SECS: u32 = 600;

/// "Unknown" in the i16 / u16 arrays.
pub const UNKNOWN_I16: i16 = i16::MIN;
pub const NO_CROSSING: u16 = 0xFFFF;

/// One second's inputs.
pub struct Sample<'a> {
    /// Seconds (uptime, or the recording's time in a replay).
    pub t: u32,
    /// Pack current, 10 mA, + = charge.
    pub current_10ma: i32,
    /// The cells in series, mV.
    pub cells_mv: &'a [u16],
    /// Bit c: cell c bleeds (runtime+0x5E).
    pub bleeding: u16,
    /// The RTC time, seconds since 2000 (`storage::full_charge::epoch_secs`),
    /// when it is valid.
    pub epoch: Option<u32>,
    /// The cells' mean temperature (rt+0x12), 0.1 °C, when known.
    pub temp_deci_c: Option<i16>,
    /// No resistance learning now: a failure, a protection, a stale AFE,
    /// no current reading, the current zero not calibrated
    /// (`charge::ccl::learning_paused`). The window it falls in is dropped.
    pub paused: bool,
}

/// Why a resistance window was dropped ([`Learned::rejected`]).
pub mod rejected {
    /// The BMS was not in a state to measure ([`super::Sample::paused`]).
    pub const PAUSED: usize = 0;
    /// A cell bled during the window.
    pub const BLEEDING: usize = 1;
    /// The average cell's fit: the current only followed time.
    pub const TREND: usize = 2;
    /// The average cell's fit: outside the range believed.
    pub const RANGE: usize = 3;
}

/// The temperature band ([`T_BANDS`]) of a temperature in 0.1 °C.
pub fn t_band(deci_c: i16) -> usize {
    (deci_c.max(0) / T_BAND_DECI_C).min(T_BANDS as i16 - 1) as usize
}

/// What is kept and reported.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Learned {
    pub cells: u8,
    /// Resistance windows used (saturating).
    pub r_windows: u16,
    /// Knee charges seen.
    pub charges: u16,
    /// Charge pairs that gave a balance current.
    pub pairs: u16,
    /// The balance current, mA (0 = not known yet).
    pub balance_ma: u16,
    /// RTC seconds since 2000 at the last knee charge (0 = unknown).
    pub last_charge_epoch: u32,
    /// Relative resistance, µΩ ([`UNKNOWN_I16`] until a window).
    pub r_uohm: [i16; MAX_CELLS],
    /// The last knee charge's lag per cell, mAh ([`NO_CROSSING`]).
    pub lag_mah: [u16; MAX_CELLS],
    /// Bleed minutes per cell since the last knee charge.
    pub bleed_min: [u16; MAX_CELLS],
    /// Relative leakage, µA ([`UNKNOWN_I16`] until a pair a day apart).
    pub leak_ua: [i16; MAX_CELLS],
    /// Windows that gave the average cell's resistance (saturating).
    pub r_abs_windows: u16,
    /// The last of them: the average cell's resistance (µΩ, 0 = none yet)
    /// and the cells' mean temperature in it (0.1 °C).
    pub r_abs_last_uohm: u16,
    pub r_abs_last_deci_c: i16,
    /// Per temperature band ([`t_band`]): the average cell's resistance
    /// (µΩ, 0 = no window yet) and the windows it has seen (saturating).
    pub r_abs_uohm: [u16; T_BANDS],
    pub r_abs_count: [u8; T_BANDS],
    /// Per temperature band, the spread of its kept windows: half their
    /// interquartile range (µΩ, at least 1; 0 = not known: fewer than 3
    /// windows since the start and none stored, or a record from before
    /// 2026-12-06).
    pub r_abs_spread_uohm: [u16; T_BANDS],
    /// Per temperature band, its windows since the start, wrapping (not
    /// stored): a new one is told by a change (`charge::ccl::RModel`;
    /// [`Self::r_abs_count`] saturates and is stored).
    pub r_abs_seq: [u16; T_BANDS],
    /// Windows kept since the start or a reset (saturating, not stored):
    /// the relative resistance's, and per band the average cell's. After a
    /// restart the median is the stored value until new windows push it
    /// out of the last 9: `charge::ccl` believes neither before 9 of this
    /// run (review 2026-12-06: one new window could move it 20 %).
    pub r_fresh: u8,
    pub r_abs_fresh: [u8; T_BANDS],
    /// Resistance windows dropped since the start, by [`rejected`] reason
    /// (saturating; not stored).
    pub rejected: [u16; 4],
}

/// The EEPROM image: 192 bytes, "BL", version, ..., check byte last. The
/// average cell's resistance (bytes 144..174, 2026-11-28) and its spread
/// per band (174..190, 2026-12-06) came later in version 1's unused bytes,
/// which older images hold as 0 = not known, so what they learned is kept.
pub const RECORD_LEN: usize = 192;
const VERSION: u8 = 1;
const R_ABS_AT: usize = 144;
const R_MAD_AT: usize = R_ABS_AT + 6 + 3 * T_BANDS;
const _: () = assert!(R_MAD_AT + 2 * T_BANDS < RECORD_LEN);
/// The image is kept twice (`storage::copies`), each copy the image and a
/// trailer (sequence number, CRC-32 of the image and the sequence number).
pub const COPY_LEN: usize = RECORD_LEN + crate::storage::copies::TRAILER;
/// Where each copy's pieces go, one page write each: the image in four
/// 48-byte pieces in the unused tails of history slots (bytes 80..128 of a
/// 128-byte slot; C never touches them; the map is in `storage::history`),
/// then the trailer in a tail of its own. Copy 0's image is where builds
/// before the second copy kept the record alone (slots 1-4), and they read
/// it as before; a start takes that record when neither copy is valid and
/// writes copy 1 from it ([`pick`]).
pub const COPY_ADDRS: [[u16; 5]; 2] = [
    [128 + 80, 2 * 128 + 80, 3 * 128 + 80, 4 * 128 + 80, 16 * 128 + 80],
    [12 * 128 + 80, 13 * 128 + 80, 14 * 128 + 80, 15 * 128 + 80, 17 * 128 + 80],
];
const _: () = assert!(4 * crate::storage::copies::TAIL == RECORD_LEN);

/// The image in a copy.
pub fn image(c: &[u8; COPY_LEN]) -> &[u8; RECORD_LEN] {
    c.first_chunk().unwrap()
}

/// What to restore of the two copies read at start-up, and what the read
/// found (`storage::copies::load`).
pub fn pick(c: &[[u8; COPY_LEN]; 2]) -> (Option<Learned>, crate::storage::copies::Loaded) {
    let l = crate::storage::copies::load(c, COPY_LEN, |b| Learned::decode(image(b)).is_some());
    (l.copy.and_then(|k| Learned::decode(image(&c[k]))), l)
}

impl Learned {
    pub const EMPTY: Learned = Learned {
        cells: 0,
        r_windows: 0,
        charges: 0,
        pairs: 0,
        balance_ma: 0,
        last_charge_epoch: 0,
        r_uohm: [UNKNOWN_I16; MAX_CELLS],
        lag_mah: [NO_CROSSING; MAX_CELLS],
        bleed_min: [0; MAX_CELLS],
        leak_ua: [UNKNOWN_I16; MAX_CELLS],
        r_abs_windows: 0,
        r_abs_last_uohm: 0,
        r_abs_last_deci_c: 0,
        r_abs_uohm: [0; T_BANDS],
        r_abs_count: [0; T_BANDS],
        r_abs_spread_uohm: [0; T_BANDS],
        r_abs_seq: [0; T_BANDS],
        r_fresh: 0,
        r_abs_fresh: [0; T_BANDS],
        rejected: [0; 4],
    };

    pub fn encode(&self) -> [u8; RECORD_LEN] {
        let mut b = [0u8; RECORD_LEN];
        b[0] = b'B';
        b[1] = b'L';
        b[2] = VERSION;
        b[3] = self.cells;
        b[4..6].copy_from_slice(&self.r_windows.to_le_bytes());
        b[6..8].copy_from_slice(&self.charges.to_le_bytes());
        b[8..10].copy_from_slice(&self.pairs.to_le_bytes());
        b[10..12].copy_from_slice(&self.balance_ma.to_le_bytes());
        b[12..16].copy_from_slice(&self.last_charge_epoch.to_le_bytes());
        for c in 0..MAX_CELLS {
            b[16 + 2 * c..18 + 2 * c].copy_from_slice(&self.r_uohm[c].to_le_bytes());
            b[48 + 2 * c..50 + 2 * c].copy_from_slice(&self.lag_mah[c].to_le_bytes());
            b[80 + 2 * c..82 + 2 * c].copy_from_slice(&self.bleed_min[c].to_le_bytes());
            b[112 + 2 * c..114 + 2 * c].copy_from_slice(&self.leak_ua[c].to_le_bytes());
        }
        let a = R_ABS_AT;
        b[a..a + 2].copy_from_slice(&self.r_abs_windows.to_le_bytes());
        b[a + 2..a + 4].copy_from_slice(&self.r_abs_last_uohm.to_le_bytes());
        b[a + 4..a + 6].copy_from_slice(&self.r_abs_last_deci_c.to_le_bytes());
        for k in 0..T_BANDS {
            b[a + 6 + 2 * k..a + 8 + 2 * k].copy_from_slice(&self.r_abs_uohm[k].to_le_bytes());
            b[a + 6 + 2 * T_BANDS + k] = self.r_abs_count[k];
            b[R_MAD_AT + 2 * k..R_MAD_AT + 2 * k + 2].copy_from_slice(&self.r_abs_spread_uohm[k].to_le_bytes());
        }
        b[RECORD_LEN - 1] = check(&b[..RECORD_LEN - 1]);
        b
    }

    /// None for an erased or foreign block, a bad check or another version.
    pub fn decode(b: &[u8; RECORD_LEN]) -> Option<Learned> {
        if b[0] != b'B' || b[1] != b'L' || b[2] != VERSION || b[RECORD_LEN - 1] != check(&b[..RECORD_LEN - 1]) {
            return None;
        }
        let u16_at = |at: usize| u16::from_le_bytes([b[at], b[at + 1]]);
        let mut l = Learned::EMPTY;
        l.cells = b[3].min(MAX_CELLS as u8);
        l.r_windows = u16_at(4);
        l.charges = u16_at(6);
        l.pairs = u16_at(8);
        l.balance_ma = u16_at(10);
        l.last_charge_epoch = u32::from_le_bytes([b[12], b[13], b[14], b[15]]);
        for c in 0..MAX_CELLS {
            l.r_uohm[c] = u16_at(16 + 2 * c) as i16;
            l.lag_mah[c] = u16_at(48 + 2 * c);
            l.bleed_min[c] = u16_at(80 + 2 * c);
            l.leak_ua[c] = u16_at(112 + 2 * c) as i16;
        }
        let a = R_ABS_AT;
        l.r_abs_windows = u16_at(a);
        l.r_abs_last_uohm = u16_at(a + 2);
        l.r_abs_last_deci_c = u16_at(a + 4) as i16;
        for k in 0..T_BANDS {
            l.r_abs_uohm[k] = u16_at(a + 6 + 2 * k);
            l.r_abs_count[k] = b[a + 6 + 2 * T_BANDS + k];
            l.r_abs_spread_uohm[k] = u16_at(R_MAD_AT + 2 * k);
        }
        Some(l)
    }
}

use crate::storage::check_byte as check;

/// One resistance window's sums: current i (10 mA) and, per cell,
/// d = n * cell - sum of cells (mV, scaled by n to stay integer); for the
/// average cell, the time t (s into the window) and the sum of the cells
/// s (mV); the temperature (0.1 °C) of the samples that have one.
#[derive(Clone, Copy)]
struct RWindow {
    start: Option<u32>,
    n: i64,
    si: i64,
    sii: i64,
    min_i: i32,
    max_i: i32,
    sd: [i64; MAX_CELLS],
    sid: [i64; MAX_CELLS],
    st: i64,
    stt: i64,
    sti: i64,
    ss: i64,
    sts: i64,
    sis: i64,
    stemp: i64,
    ntemp: i64,
    /// A sample in it was [`Sample::paused`].
    paused: bool,
    /// A cell bled in it.
    bled: bool,
}

impl RWindow {
    const EMPTY: RWindow = RWindow {
        start: None,
        n: 0,
        si: 0,
        sii: 0,
        min_i: i32::MAX,
        max_i: i32::MIN,
        sd: [0; MAX_CELLS],
        sid: [0; MAX_CELLS],
        st: 0,
        stt: 0,
        sti: 0,
        ss: 0,
        sts: 0,
        sis: 0,
        stemp: 0,
        ntemp: 0,
        paused: false,
        bled: false,
    };

    fn counts(&self) -> bool {
        self.n >= R_MIN_SAMPLES as i64 && self.max_i - self.min_i >= R_MIN_SWING_10MA
    }

    /// The average cell's resistance (µΩ) and the window's mean temperature
    /// (0.1 °C), if the window counts for it: the slope of the cell sum
    /// against current with time held (least squares on 1, t, i), so the
    /// charge the current moves in the window does not count as resistance.
    /// `Err(Some(reason))` for a window the fit rejects ([`rejected`]),
    /// `Err(None)` for one that does not count.
    fn absolute(&self, cells: usize) -> Result<(f32, i16), Option<usize>> {
        if !self.counts() || self.ntemp == 0 {
            return Err(None);
        }
        let n = self.n;
        // n² times the covariances: exact in i64 for a 600 s window.
        let ctt = (n * self.stt - self.st * self.st) as f32;
        let cti = (n * self.sti - self.st * self.si) as f32;
        let cii = (n * self.sii - self.si * self.si) as f32;
        let cts = (n * self.sts - self.st * self.ss) as f32;
        let cis = (n * self.sis - self.si * self.ss) as f32;
        if ctt <= 0.0 || cii <= 0.0 {
            return Err(None);
        }
        if cti * cti > R_ABS_MAX_TREND_R2 * ctt * cii {
            return Err(Some(rejected::TREND));
        }
        // mV (of the sum) per 10 mA -> per cell, mΩ -> µΩ.
        let slope = (ctt * cis - cti * cts) / (ctt * cii - cti * cti);
        let r = slope / cells as f32 * 100.0 * 1000.0;
        let temp = round(self.stemp as f32 / self.ntemp as f32) as i16;
        if (R_ABS_RANGE_UOHM.0..=R_ABS_RANGE_UOHM.1).contains(&r) { Ok((r, temp)) } else { Err(Some(rejected::RANGE)) }
    }

    /// Per cell, the slope of d against i as µΩ, if the window counts.
    fn slopes(&self, cells: usize) -> Option<[f32; MAX_CELLS]> {
        if !self.counts() {
            return None;
        }
        let den = (self.n * self.sii - self.si * self.si) as f32;
        if den <= 0.0 {
            return None;
        }
        let mut out = [0.0; MAX_CELLS];
        for c in 0..cells {
            let num = (self.n * self.sid[c] - self.si * self.sd[c]) as f32;
            // (mV * n) per 10 mA -> mV per A = mΩ -> µΩ.
            out[c] = num / den / cells as f32 * 100.0 * 1000.0;
        }
        Some(out)
    }
}

/// A knee run: charge integrated in 10 mA·s, each cell's crossing.
#[derive(Clone, Copy)]
struct Run {
    charge_10mas: i64,
    first: Option<i64>,
    cross: [Option<i64>; MAX_CELLS],
}

pub struct Learner {
    learned: Learned,
    restored: bool,
    last_t: Option<u32>,
    window: RWindow,
    slopes: [[i16; R_KEEP]; MAX_CELLS],
    slope_count: usize,
    /// The average cell's resistance per temperature band: the last
    /// windows (µΩ) and how many since the start (the stored value counts
    /// as one).
    abs_hist: [[i16; R_KEEP]; T_BANDS],
    abs_kept: [usize; T_BANDS],
    run: Option<Run>,
    bleed_secs: [u32; MAX_CELLS],
    since_save: u32,
    /// A resistance window was learned since the last save.
    unsaved_window: bool,
}

/// What a tick asks of the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    None,
    /// Save [`Learner::learned`] (hourly, or a knee charge just ended).
    Save,
}

impl Learner {
    pub const fn new() -> Self {
        Self {
            learned: Learned::EMPTY,
            restored: false,
            last_t: None,
            window: RWindow::EMPTY,
            slopes: [[0; R_KEEP]; MAX_CELLS],
            slope_count: 0,
            abs_hist: [[0; R_KEEP]; T_BANDS],
            abs_kept: [0; T_BANDS],
            run: None,
            bleed_secs: [0; MAX_CELLS],
            since_save: 0,
            unsaved_window: false,
        }
    }

    pub fn learned(&self) -> &Learned {
        &self.learned
    }

    /// Forget the resistances (relative per cell, the average cell's per
    /// band, their spread), e.g. after a busbar repair (Modbus 0xA00B,
    /// [`RESET_REQ`]); the knee lags, bleed time and leakage stay. Saved at
    /// the next tick.
    pub fn reset_resistance(&mut self) {
        let l = &mut self.learned;
        l.r_windows = 0;
        l.r_uohm = [UNKNOWN_I16; MAX_CELLS];
        l.r_abs_windows = 0;
        l.r_abs_last_uohm = 0;
        l.r_abs_last_deci_c = 0;
        l.r_abs_uohm = [0; T_BANDS];
        l.r_abs_count = [0; T_BANDS];
        l.r_abs_spread_uohm = [0; T_BANDS];
        l.r_fresh = 0;
        l.r_abs_fresh = [0; T_BANDS];
        self.slope_count = 0;
        self.abs_kept = [0; T_BANDS];
        self.window = RWindow::EMPTY;
        self.unsaved_window = true;
        self.since_save = SAVE_NEW_SECS;
    }

    /// What the EEPROM held (None: nothing valid). Until this is called,
    /// ticks are ignored, so a later save never drops what was learned.
    pub fn restore(&mut self, learned: Option<Learned>) {
        if let Some(l) = learned {
            self.learned = Learned { r_abs_seq: [0; T_BANDS], r_fresh: 0, r_abs_fresh: [0; T_BANDS], ..l };
            for c in 0..MAX_CELLS {
                self.bleed_secs[c] = l.bleed_min[c] as u32 * 60;
                if l.r_uohm[c] != UNKNOWN_I16 {
                    self.slopes[c][0] = l.r_uohm[c];
                }
            }
            self.slope_count = if l.r_uohm.iter().any(|&r| r != UNKNOWN_I16) { 1 } else { 0 };
            for k in 0..T_BANDS {
                let r = l.r_abs_uohm[k];
                self.abs_kept[k] = (r != 0) as usize;
                self.abs_hist[k][0] = r.min(i16::MAX as u16) as i16;
            }
        }
        self.restored = true;
    }

    pub fn tick(&mut self, s: &Sample) -> Event {
        let n = s.cells_mv.len().min(MAX_CELLS);
        if !self.restored || n == 0 {
            return Event::None;
        }
        if self.learned.cells as usize != n {
            // Another cell count (or the first sample): nothing carries over.
            self.learned = Learned { cells: n as u8, ..Learned::EMPTY };
            self.slope_count = 0;
            self.abs_kept = [0; T_BANDS];
            self.bleed_secs = [0; MAX_CELLS];
            self.run = None;
        }
        let dt = match self.last_t {
            Some(p) if s.t > p => s.t - p,
            _ => 0,
        };
        let gap = dt >= RUN_GAP_SECS;
        self.last_t = Some(s.t);
        let mut event = Event::None;

        let windows = self.learned.r_windows;
        self.resistance(s, n);
        if self.knee(s, n, dt, gap) {
            event = Event::Save;
        }
        if self.learned.r_windows != windows {
            self.unsaved_window = true;
        }
        for c in 0..n {
            if s.bleeding >> c & 1 != 0 {
                self.bleed_secs[c] = self.bleed_secs[c].saturating_add(dt.min(5));
            }
            self.learned.bleed_min[c] = (self.bleed_secs[c] / 60).min(u16::MAX as u32) as u16;
        }
        self.since_save += dt;
        if self.since_save >= SAVE_EVERY_SECS || (self.unsaved_window && self.since_save >= SAVE_NEW_SECS) {
            event = Event::Save;
        }
        if event == Event::Save {
            self.since_save = 0;
            self.unsaved_window = false;
        }
        event
    }

    fn resistance(&mut self, s: &Sample, n: usize) {
        let start = *self.window.start.get_or_insert(s.t);
        if s.t.wrapping_sub(start) >= R_WINDOW_SECS {
            let w = self.window;
            let drop = if w.paused { Some(rejected::PAUSED) } else if w.bled { Some(rejected::BLEEDING) } else { None };
            if let Some(why) = drop.filter(|_| w.counts()) {
                let r = &mut self.learned.rejected[why];
                *r = r.saturating_add(1);
            } else if let Some(sl) = self.window.slopes(n) {
                let k = self.slope_count % R_KEEP;
                for c in 0..n {
                    self.slopes[c][k] = sl[c].clamp(-30_000.0, 30_000.0) as i16;
                }
                self.slope_count += 1;
                self.learned.r_windows = self.learned.r_windows.saturating_add(1);
                self.learned.r_fresh = self.learned.r_fresh.saturating_add(1);
                let kept = self.slope_count.min(R_KEEP);
                for c in 0..n {
                    let mut v = [0i16; R_KEEP];
                    v[..kept].copy_from_slice(&self.slopes[c][..kept]);
                    self.learned.r_uohm[c] = median(&mut v[..kept]);
                }
            }
            match if drop.is_some() { Err(None) } else { self.window.absolute(n) } {
                Err(Some(why)) => {
                    let r = &mut self.learned.rejected[why];
                    *r = r.saturating_add(1);
                }
                Err(None) => {}
                Ok((r_raw, temp)) => {
                    let b = t_band(temp);
                    let r = normalized(r_raw, temp);
                    let k = self.abs_kept[b] % R_KEEP;
                    self.abs_hist[b][k] = round(r) as i16;
                    self.abs_kept[b] += 1;
                    let kept = self.abs_kept[b].min(R_KEEP);
                    let mut v = [0i16; R_KEEP];
                    v[..kept].copy_from_slice(&self.abs_hist[b][..kept]);
                    let l = &mut self.learned;
                    let m = median(&mut v[..kept]);
                    l.r_abs_uohm[b] = m as u16;
                    // (`median` sorted `v`.) Half the interquartile range:
                    // unlike the median absolute deviation it sees windows
                    // that split into two groups (4 of 9 at half the value).
                    if kept >= 3 {
                        let spread = (v[3 * kept / 4] - v[kept / 4]) / 2;
                        l.r_abs_spread_uohm[b] = (spread as u16).max(1);
                    }
                    l.r_abs_count[b] = l.r_abs_count[b].saturating_add(1);
                    l.r_abs_seq[b] = l.r_abs_seq[b].wrapping_add(1);
                    l.r_abs_fresh[b] = l.r_abs_fresh[b].saturating_add(1);
                    l.r_abs_windows = l.r_abs_windows.saturating_add(1);
                    l.r_abs_last_uohm = round(r_raw) as u16;
                    l.r_abs_last_deci_c = temp;
                }
            }
            self.window = RWindow { start: Some(s.t), ..RWindow::EMPTY };
        }
        if s.cells_mv[..n].iter().any(|&v| v >= R_PLATEAU_MV) {
            return;
        }
        let w = &mut self.window;
        w.paused |= s.paused;
        w.bled |= s.bleeding & ((1u32 << n) - 1) as u16 != 0;
        let i = s.current_10ma as i64;
        let t = s.t.wrapping_sub(w.start.unwrap_or(s.t)) as i64;
        let sum: i64 = s.cells_mv[..n].iter().map(|&v| v as i64).sum();
        w.n += 1;
        w.si += i;
        w.sii += i * i;
        w.min_i = w.min_i.min(s.current_10ma);
        w.max_i = w.max_i.max(s.current_10ma);
        for c in 0..n {
            let d = n as i64 * s.cells_mv[c] as i64 - sum;
            w.sd[c] += d;
            w.sid[c] += i * d;
        }
        w.st += t;
        w.stt += t * t;
        w.sti += t * i;
        w.ss += sum;
        w.sts += t * sum;
        w.sis += i * sum;
        if let Some(temp) = s.temp_deci_c {
            w.stemp += temp as i64;
            w.ntemp += 1;
        }
    }

    /// True when a knee charge just ended with a result.
    fn knee(&mut self, s: &Sample, n: usize, dt: u32, gap: bool) -> bool {
        let mut done = false;
        if let Some(run) = self.run.as_mut() {
            if s.current_10ma <= DISCHARGE_10MA || gap {
                let run = *run;
                self.run = None;
                done = self.finish(run, n, s.epoch);
            } else {
                run.charge_10mas += s.current_10ma as i64 * dt as i64;
                Self::crossings(run, s, n, &self.learned.r_uohm);
            }
        }
        if self.run.is_none() && s.current_10ma > CHARGE_10MA {
            let max = s.cells_mv[..n].iter().copied().max().unwrap_or(0);
            if (RUN_ENTRY_MV.0..RUN_ENTRY_MV.1).contains(&max) {
                let mut run = Run { charge_10mas: 0, first: None, cross: [None; MAX_CELLS] };
                Self::crossings(&mut run, s, n, &self.learned.r_uohm);
                self.run = Some(run);
            }
        }
        done
    }

    fn crossings(run: &mut Run, s: &Sample, n: usize, r_uohm: &[i16; MAX_CELLS]) {
        for c in 0..n {
            if run.cross[c].is_some() {
                continue;
            }
            let r = if r_uohm[c] == UNKNOWN_I16 { 0 } else { r_uohm[c] as i64 };
            // mV - (10 mA * µΩ = 10 nV) / 100_000.
            let comp = s.cells_mv[c] as i64 * 100_000 - s.current_10ma as i64 * r;
            if comp >= KNEE_MV as i64 * 100_000 {
                run.cross[c] = Some(run.charge_10mas);
                run.first.get_or_insert(run.charge_10mas);
            }
        }
    }

    /// A run ended: its lags, then the pair with the previous charge.
    fn finish(&mut self, run: Run, n: usize, epoch: Option<u32>) -> bool {
        let Some(first) = run.first else { return false };
        let crossed = run.cross[..n].iter().filter(|x| x.is_some()).count();
        if crossed * RUN_MIN_CROSSED.1 < n * RUN_MIN_CROSSED.0 {
            return false;
        }
        // 10 mA·s -> mAh: * 10 / 3600.
        let mut lag = [NO_CROSSING; MAX_CELLS];
        for c in 0..n {
            if let Some(x) = run.cross[c] {
                lag[c] = ((x - first) * 10 / 3600).clamp(0, NO_CROSSING as i64 - 1) as u16;
            }
        }
        let prev = self.learned;
        let hours = match (epoch, prev.last_charge_epoch) {
            (Some(now), last) if last != 0 && now > last => Some((now - last) as f32 / 3600.0),
            _ => None,
        };
        if prev.charges > 0 {
            self.pair(&prev.lag_mah, &lag, n, hours);
        }
        self.learned.lag_mah = lag;
        self.learned.charges = self.learned.charges.saturating_add(1);
        self.learned.last_charge_epoch = epoch.unwrap_or(0);
        self.bleed_secs = [0; MAX_CELLS];
        true
    }

    /// Balance current and leakage from two charges' lags and the bleed
    /// time between them, as deviations from the cells' mean (so it does
    /// not matter which cell crossed first).
    fn pair(&mut self, before: &[u16; MAX_CELLS], after: &[u16; MAX_CELLS], n: usize, hours: Option<f32>) {
        let both: [bool; MAX_CELLS] = core::array::from_fn(|c| c < n && before[c] != NO_CROSSING && after[c] != NO_CROSSING);
        let k = both.iter().filter(|&&b| b).count();
        if k < 2 {
            return;
        }
        let mean = |f: &dyn Fn(usize) -> f32| (0..n).filter(|&c| both[c]).map(f).sum::<f32>() / k as f32;
        let (mb, ma) = (mean(&|c| before[c] as f32), mean(&|c| after[c] as f32));
        let bleed_h = |c: usize| self.bleed_secs[c] as f32 / 3600.0;
        let mt = mean(&bleed_h);
        let delta = |c: usize| (after[c] as f32 - ma) - (before[c] as f32 - mb);
        let (mut sbb, mut sdb) = (0.0, 0.0);
        for c in (0..n).filter(|&c| both[c]) {
            let b = bleed_h(c) - mt;
            sbb += b * b;
            sdb += delta(c) * b;
        }
        let l = &mut self.learned;
        let weight = |pairs: u16| (pairs as f32).min(AVERAGE_PAIRS - 1.0);
        let mut current = if l.balance_ma > 0 { Some(l.balance_ma as f32) } else { None };
        if sbb >= PAIR_MIN_CONTRAST_H2 {
            let i = sdb / sbb;
            if (BALANCE_MA_RANGE.0..=BALANCE_MA_RANGE.1).contains(&i) {
                let w = weight(l.pairs);
                let avg = current.map_or(i, |old| (old * w + i) / (w + 1.0));
                l.balance_ma = round(avg) as u16;
                l.pairs = l.pairs.saturating_add(1);
                current = Some(avg);
            }
        }
        let (Some(h), Some(i)) = (hours, current.or(if sbb < PAIR_MIN_CONTRAST_H2 { Some(0.0) } else { None })) else {
            return;
        };
        if h < PAIR_MIN_HOURS {
            return;
        }
        for c in (0..n).filter(|&c| both[c]) {
            let ua = (delta(c) - i * (bleed_h(c) - mt)) / h * 1000.0;
            let ua = ua.clamp(-30_000.0, 30_000.0);
            l.leak_ua[c] = if l.leak_ua[c] == UNKNOWN_I16 {
                round(ua) as i16
            } else {
                let w = weight(l.pairs.max(1));
                round((l.leak_ua[c] as f32 * w + ua) / (w + 1.0)) as i16
            };
        }
    }
}

impl Default for Learner {
    fn default() -> Self {
        Self::new()
    }
}

/// Nearest integer (`f32::round` needs std).
fn round(x: f32) -> i64 {
    if x < 0.0 { (x - 0.5) as i64 } else { (x + 0.5) as i64 }
}

fn median(v: &mut [i16]) -> i16 {
    v.sort_unstable();
    let m = v.len() / 2;
    if v.len() % 2 == 1 { v[m] } else { ((v[m - 1] as i32 + v[m] as i32) / 2) as i16 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn learner() -> Learner {
        let mut l = Learner::new();
        l.restore(None);
        l
    }

    fn tick(l: &mut Learner, t: u32, i_10ma: i32, cells: &[u16], bleeding: u16, epoch: Option<u32>) -> Event {
        l.tick(&Sample { t, current_10ma: i_10ma, cells_mv: cells, bleeding, epoch, temp_deci_c: Some(130), paused: false })
    }

    #[test]
    fn record_round_trip() {
        let mut l = Learned { cells: 16, r_windows: 7, charges: 3, pairs: 2, balance_ma: 42, last_charge_epoch: 123_456, ..Learned::EMPTY };
        l.r_uohm[3] = -250;
        l.lag_mah[5] = 1160;
        l.bleed_min[9] = 600;
        l.leak_ua[1] = 75;
        l.r_abs_windows = 300;
        l.r_abs_last_uohm = 644;
        l.r_abs_last_deci_c = -15;
        l.r_abs_uohm[2] = 960;
        l.r_abs_count[2] = 255;
        l.r_abs_count[7] = 1;
        assert_eq!(Learned::decode(&l.encode()), Some(l));
        assert_eq!(Learned::decode(&[0xFF; RECORD_LEN]), None);
        let mut b = l.encode();
        b[20] ^= 1;
        assert_eq!(Learned::decode(&b), None);
    }

    /// The record of a build before the second copy (the image alone in
    /// copy 0's pieces) is taken when neither copy is valid; saves
    /// alternate; a save cut short at any byte (of any of its five pieces)
    /// leaves the one before; copy 0's image stays what older builds read.
    #[test]
    fn copies_and_the_old_record() {
        use crate::storage::copies::{copy_of, Loaded};
        let l0 = Learned { cells: 16, r_windows: 10, charges: 3, ..Learned::EMPTY };
        let mut e = [[0xFFu8; COPY_LEN]; 2];
        e[0][..RECORD_LEN].copy_from_slice(&l0.encode());
        assert_eq!(pick(&e), (Some(l0), Loaded { copy: Some(0), next_seq: 1, copy_needed: true }));
        let mut cur = l0;
        let mut seq = 1;
        for n in 1..5u16 {
            let new = Learned { r_windows: 10 + n, ..l0 };
            let k = copy_of(seq);
            let b = crate::storage::copies::sealed::<COPY_LEN>(&new.encode(), seq);
            for cut in 0..COPY_LEN {
                let mut t = e;
                t[k][..cut].copy_from_slice(&b[..cut]);
                let (rt, lt) = pick(&t);
                assert_eq!((rt, lt.next_seq), (Some(cur), seq), "cut at {cut}");
            }
            e[k] = b;
            let (rt, lt) = pick(&e);
            assert_eq!((rt, lt.copy, lt.copy_needed), (Some(new), Some(k), n == 1));
            assert!(Learned::decode(image(&e[0])).is_some(), "an older build reads copy 0");
            cur = new;
            seq = lt.next_seq;
        }
        assert_eq!(pick(&[[0xFF; COPY_LEN]; 2]).0, None);
    }

    /// A record from before the average cell's resistance (its bytes 0)
    /// still decodes, with that not known.
    #[test]
    fn older_record_keeps_what_it_learned() {
        let mut l = Learned { cells: 16, r_windows: 10, charges: 3, ..Learned::EMPTY };
        l.r_uohm[7] = 148;
        let mut b = l.encode();
        assert!(b[R_ABS_AT..RECORD_LEN - 1].iter().all(|&x| x == 0));
        b[RECORD_LEN - 1] = check(&b[..RECORD_LEN - 1]);
        let d = Learned::decode(&b).unwrap();
        assert_eq!((d.r_windows, d.r_uohm[7], d.r_abs_windows, d.r_abs_uohm), (10, 148, 0, [0; T_BANDS]));
    }

    /// To the band's centre, 5 % per °C; the open bands from their edge.
    #[test]
    fn normalized_to_the_band_centre() {
        assert_eq!(normalized(1000.0, 125), 1000.0);
        assert_eq!(normalized(1000.0, 145), 1100.0);
        assert_eq!(normalized(1000.0, 100), 875.0);
        assert_eq!(normalized(1000.0, -100), 875.0, "below 5 °C: from 0 °C");
        assert_eq!(normalized(1000.0, 500), 1125.0, "from 35 °C: from 40 °C");
    }

    #[test]
    fn temperature_bands() {
        assert_eq!([-100, 0, 49, 50, 130, 185, 349, 350, 600].map(t_band), [0, 0, 0, 1, 2, 3, 6, 7, 7]);
    }

    /// Cells of 0.9 mΩ each (on 3300 mV) while the current swings, and a
    /// charge drift of 1 mV per 100 s on every cell that follows the
    /// charge: the time trend keeps the drift out, so 900 µΩ at 13 °C,
    /// 922.5 at the 10-15 °C band's centre (`normalized`); a window at
    /// 18.5 °C goes to its own band.
    #[test]
    fn average_cell_resistance_per_temperature_band() {
        let mut l = learner();
        let mut ah = 0i64; // 10 mA·s
        let mut sample = |l: &mut Learner, t: u32, temp: i16| {
            // +40 A for 37 s, -10 A for 23 s: the mean moves charge in.
            let i = if t % 60 < 37 { 4000 } else { -1000 };
            ah += i as i64;
            let drift = (ah / 400_000) as i32; // 1 mV per 4000 A·s
            let v = (3300 + drift + i * 9 / 1000) as u16; // i(10 mA) * 0.9 mΩ = i * 0.009 mV
            l.tick(&Sample { t, current_10ma: i, cells_mv: &[v; 4], bleeding: 0, epoch: None, temp_deci_c: Some(temp), paused: false });
        };
        for t in 0..1300u32 {
            sample(&mut l, t, 130);
        }
        let le = *l.learned();
        assert!(le.r_abs_windows >= 2, "{le:?}");
        assert!((le.r_abs_uohm[2] as i32 - 922).abs() <= 15, "{:?}", le.r_abs_uohm);
        assert!((le.r_abs_last_uohm as i32 - 900).abs() <= 15, "the window as measured: {le:?}");
        assert_eq!((le.r_abs_count[2], le.r_abs_uohm[3]), (le.r_abs_windows as u8, 0));
        assert_eq!(le.r_abs_last_deci_c, 130);
        for t in 1300..2000u32 {
            sample(&mut l, t, 185);
        }
        let le = *l.learned();
        // The window across the change averages 17.6 °C: band 3.
        assert!(le.r_abs_uohm[3] > 0 && t_band(le.r_abs_last_deci_c) == 3, "{le:?}");
        // Restored: each band starts from what was stored.
        let mut m = Learner::new();
        m.restore(Learned::decode(&le.encode()));
        assert_eq!(m.learned().r_abs_uohm, le.r_abs_uohm);
        assert_eq!(m.abs_kept[2], 1);
    }

    /// A current that only ramps with time gives nothing: its slope could
    /// as well be the charge it moves.
    #[test]
    fn a_ramp_is_not_resistance() {
        let mut l = learner();
        for t in 0..1300u32 {
            let i = ((t % 600) * 10) as i32; // 0 .. 60 A in each window
            let v = 3300 + (t % 600) as u16 / 20;
            l.tick(&Sample { t, current_10ma: i, cells_mv: &[v; 4], bleeding: 0, epoch: None, temp_deci_c: Some(130), paused: false });
        }
        assert!(l.learned().r_windows >= 1);
        assert_eq!(l.learned().r_abs_windows, 0);
    }

    #[test]
    fn ignores_ticks_until_restored() {
        let mut l = Learner::new();
        assert_eq!(tick(&mut l, 0, 0, &[3300; 4], 0xF, None), Event::None);
        assert_eq!(l.learned().cells, 0);
    }

    /// Cell 2 has 0.5 mΩ more than the others: its relative resistance is
    /// 0.5 * 3/4 above the mean, the others 0.5 / 4 below.
    #[test]
    fn relative_resistance_from_current_swing() {
        let mut l = learner();
        for t in 0..1300u32 {
            let i = if (t / 60) % 2 == 0 { 3000 } else { -1000 }; // +30 A / -10 A
            let mut cells = [3300u16; 4];
            cells[2] = (3300 + i * 5 / 1000) as u16; // + i(A) * 0.5 mΩ = i_10ma * 0.005 mV
            tick(&mut l, t, i, &cells, 0, None);
        }
        let r = l.learned().r_uohm;
        assert!(l.learned().r_windows >= 2);
        assert!((r[2] - 375).abs() <= 10, "{r:?}");
        assert!((r[0] + 125).abs() <= 10, "{r:?}");
    }

    /// A charge past the knee: cells 0..3 cross 3450 mV one after another,
    /// one every 100 s at 10 A (278 mAh each); cell 3 never does.
    fn knee_charge(l: &mut Learner, t0: u32, epoch: Option<u32>) -> Event {
        let mut ev = Event::None;
        for k in 0..600u32 {
            let base = 3400 + (k / 4).min(100) as u16; // 3400 .. 3500
            let cells = [base, base.saturating_sub(4), base.saturating_sub(8), 3300];
            let cells = cells.map(|v| v.min(3460));
            if tick(l, t0 + k, 1000, &cells, 0, epoch) == Event::Save {
                ev = Event::Save;
            }
        }
        // The charge ends: discharge.
        if tick(l, t0 + 600, -1000, &[3400, 3400, 3400, 3300], 0, epoch) == Event::Save {
            ev = Event::Save;
        }
        ev
    }

    #[test]
    fn knee_lags_per_cell() {
        let mut l = learner();
        assert_eq!(knee_charge(&mut l, 0, None), Event::Save);
        let lag = l.learned().lag_mah;
        // Cell 0 crosses at k = 200, cell 1 at 216, cell 2 at 232: 16 s at
        // 10 A = 44 mAh apart.
        assert_eq!((lag[0], lag[1], lag[2], lag[3]), (0, 44, 88, NO_CROSSING));
        assert_eq!(l.learned().charges, 1);
    }

    /// A run that stops with only one of four cells across the knee is no
    /// knee charge: the last full one stays the reference, and the bleed
    /// time since it runs on.
    #[test]
    fn a_partial_run_is_ignored() {
        let mut l = learner();
        knee_charge(&mut l, 0, Some(1_000_000));
        let before = *l.learned();
        for t in 0..600u32 {
            tick(&mut l, 1000 + t, 0, &[3350, 3350, 3350, 3300], 0b0001, Some(1_001_000 + t));
        }
        let mut ev = Event::None;
        for k in 0..300u32 {
            let base = 3400 + (k / 4).min(60) as u16; // cell 0 to 3460, the others below 3450
            let cells = [base, base.saturating_sub(15), base.saturating_sub(20), 3300];
            if tick(&mut l, 2000 + k, 1000, &cells, 0, Some(1_002_000 + k)) == Event::Save {
                ev = Event::Save;
            }
        }
        if tick(&mut l, 2300, -1000, &[3400, 3400, 3400, 3300], 0, Some(1_002_300)) == Event::Save {
            ev = Event::Save;
        }
        let le = l.learned();
        assert_eq!(ev, Event::None);
        assert_eq!((le.charges, le.lag_mah, le.last_charge_epoch), (before.charges, before.lag_mah, before.last_charge_epoch));
        assert_eq!(le.bleed_min[0], 10);
    }

    /// Bleeding cell 0 for 4 h at 50 mA before the second charge makes it
    /// cross 200 mAh later; the learner finds 50 mA.
    #[test]
    fn balance_current_from_two_charges() {
        let mut l = learner();
        knee_charge(&mut l, 0, Some(1_000_000));
        // 4 h of bleeding cell 0 (and none of the others).
        for t in 0..4 * 3600u32 {
            tick(&mut l, 1000 + t, 0, &[3350, 3350, 3350, 3300], 0b0001, Some(1_000_000 + t));
        }
        // The second charge: cell 0 is 200 mAh emptier, i.e. its curve is
        // shifted by 72 s at 10 A (200 mAh / 10 A).
        let t0 = 1000 + 4 * 3600;
        for k in 0..800u32 {
            let base = |shift: u32| 3400 + (k.saturating_sub(shift) / 4).min(100) as u16;
            let cells = [base(72), base(0).saturating_sub(4), base(0).saturating_sub(8), 3300].map(|v| v.min(3460));
            tick(&mut l, t0 + k, 1000, &cells, 0, Some(1_000_000 + 4 * 3600 + k));
        }
        tick(&mut l, t0 + 800, -1000, &[3400, 3400, 3400, 3300], 0, Some(1_000_000 + 5 * 3600));
        let le = l.learned();
        assert_eq!(le.charges, 2);
        assert_eq!(le.pairs, 1);
        assert!((le.balance_ma as i32 - 50).abs() <= 3, "{}", le.balance_ma);
    }

    /// A new resistance window is saved within `SAVE_NEW_SECS` of the last
    /// save, not only at the hour: a restart soon after loses nothing.
    #[test]
    fn saves_a_new_window_soon() {
        let mut l = learner();
        let mut first_save = None;
        for t in 1..1300u32 {
            let i = if (t / 60) % 2 == 0 { 3000 } else { -1000 };
            let mut cells = [3300u16; 4];
            cells[2] = (3300 + i * 5 / 1000) as u16;
            if tick(&mut l, t, i, &cells, 0, None) == Event::Save && first_save.is_none() {
                first_save = Some((t, l.learned().r_windows));
            }
        }
        let (t, windows) = first_save.expect("no save");
        assert!(windows >= 1 && t <= R_WINDOW_SECS + SAVE_NEW_SECS, "saved at {t} with {windows} windows");
    }

    #[test]
    fn saves_hourly_and_restores() {
        let mut l = learner();
        // The first tick has no time step: 7200 s from t = 1 to 7201.
        let saves = (1..=7201u32).filter(|&t| tick(&mut l, t, 0, &[3300; 4], 0b0010, None) == Event::Save).count();
        assert_eq!(saves, 2);
        assert_eq!(l.learned().bleed_min[1], 120);
        let stored = Learned::decode(&l.learned().encode());
        let mut m = Learner::new();
        m.restore(stored);
        tick(&mut m, 0, 0, &[3300; 4], 0b0010, None);
        tick(&mut m, 60, 0, &[3300; 4], 0b0010, None); // dt capped at 5 s
        assert_eq!(m.learned().bleed_min[1], 120);
    }
}

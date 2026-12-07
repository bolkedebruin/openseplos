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
//! the measured capacity is the median of the last [`RING`] qualified
//! capacity estimates:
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
//!   three bad ones change nothing), once there are [`MIN_QUALIFIED`].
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
//!   (a new pack, a pack that rarely rests low, a cold one) the SOH comes
//!   from the **cycle model** ([`cycle_model`]): equivalent full cycles
//!   ([`equivalent_cycles`], the cycle count reported) and a
//!   generic LFP fade of 20 % in [`FADE_CYCLES`] cycles, linear. 3000 is the
//!   low end of the cycle ratings these cells carry (3000-6000 cycles to 80
//!   % at 25 °C, 0.5 C, full depth): no knee (it comes below 80 %, past the
//!   model's working range), no calendar term (no reliable age); the low end
//!   leaves room for both. Not C's model: it counts a cycle per 80 % of
//!   rated discharged (factor 1.25), and 0.1 % per 10 such cycles is 20 %
//!   in 1600 full cycles, below any datasheet. Once [`MIN_QUALIFIED`] estimates
//!   exist, the measured SOH starts at their median (it is the better value;
//!   the cycle model's error would take months to walk off at the bounded
//!   rate) and is rate limited from then on. 0xA052 says which is in use.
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

use crate::shared::Shared;
use core::sync::atomic::{AtomicBool, AtomicU8};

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

/// Where the SOH reported comes from (0xA052).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// The cycle model: fewer than [`MIN_QUALIFIED`] qualified estimates.
    CycleModel = 0,
    /// The measured capacity.
    Measured = 1,
}

/// What a capacity estimate was, for the SOH.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    Qualified,
    /// Outside the temperature window (or its temperature not known).
    Temperature,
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
        }
    }

    /// A capacity estimate (mAh) of a pack rated `nominal_mah`, the lowest
    /// and highest mean cell temperature over its span (0.1 °C), at RTC
    /// time `now`. A qualified one goes into the median.
    pub fn estimate(&mut self, capacity_mah: i32, nominal_mah: i32, t_min: i16, t_max: i16, now: Option<u32>) -> Verdict {
        if t_min > t_max || t_min < MIN_TEMP_01C || t_max > MAX_TEMP_01C {
            self.rejected = self.rejected.saturating_add(1);
            self.changed = true;
            return Verdict::Temperature;
        }
        let permille = (capacity_mah.max(0) as i64 * 1000 / nominal_mah.max(1) as i64).clamp(0, u16::MAX as i64) as u16;
        self.ring[self.head as usize % RING] = permille;
        self.head = ((self.head as usize + 1) % RING) as u8;
        self.n = (self.n + 1).min(RING as u8);
        self.qualified = self.qualified.saturating_add(1);
        self.last = permille;
        self.last_temp_01c = t_min;
        self.last_at = now.unwrap_or(0);
        self.changed = true;
        if self.measured == 0 && self.n >= MIN_QUALIFIED {
            // The switch from the cycle model: the median at once.
            self.measured = self.target().unwrap_or(MAX_SOH);
            self.measured_at = now.unwrap_or(0);
        }
        Verdict::Qualified
    }

    /// The median of the estimates kept, ‰ of rated (None: none).
    pub fn median(&self) -> Option<u16> {
        let n = (self.n as usize).min(RING);
        if n == 0 {
            return None;
        }
        let mut v = self.ring;
        let s = &mut v[..n];
        // Insertion sort: seven values (core's sort costs kilobytes of flash).
        for i in 1..n {
            let mut j = i;
            while j > 0 && s[j - 1] > s[j] {
                s.swap(j - 1, j);
                j -= 1;
            }
        }
        Some(if n % 2 == 1 { s[n / 2] } else { ((s[n / 2 - 1] as u32 + s[n / 2] as u32) / 2) as u16 })
    }

    /// Where the measured SOH goes: the median within the band, once there
    /// are [`MIN_QUALIFIED`] estimates.
    fn target(&self) -> Option<u16> {
        (self.n >= MIN_QUALIFIED).then(|| self.median()).flatten().map(|m| m.clamp(MIN_SOH, MAX_SOH))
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

    /// The SOH to report (‰) and where it comes from, with the cycle
    /// model's value.
    pub fn reported(&self, cycle_model: u16) -> (u16, Source) {
        if self.measured != 0 {
            (self.measured.clamp(MIN_SOH, MAX_SOH), Source::Measured)
        } else {
            (cycle_model, Source::CycleModel)
        }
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
            Some(r) => (Soh { changed: false, ..*r }, Restore::Restored),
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

/// What the SOH is now (Modbus 0xA050), published by the SOC task.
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
}

impl Report {
    pub const DEFAULT: Report = Report {
        soh: MAX_SOH,
        source: Source::CycleModel,
        cycle_model: MAX_SOH,
        age_days: 0xFFFF,
        state: Soh::new(0),
    };

    /// The report for `state` at `cycles` equivalent full cycles
    /// ([`equivalent_cycles`]), at RTC time `now`.
    pub fn new(state: &Soh, cycles: u16, now: Option<u32>) -> Report {
        let cycle_model = cycle_model(cycles);
        let (soh, source) = state.reported(cycle_model);
        let age_days = match now {
            Some(now) if state.n > 0 && state.last_at != 0 && now >= state.last_at => {
                ((now - state.last_at) / 86_400).min(0xFFFE) as u16
            }
            _ => 0xFFFF,
        };
        Report { soh, source, cycle_model, age_days, state: *state }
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
            5 => s.median().map_or(0, |m| s.ah100(m)),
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
}

/// The SOH as it stands, published by the SOC task every step.
pub static REPORT: Shared<Report> = Shared::new(Report::DEFAULT);
/// The SOC task asks for a save of [`REPORT`]'s state.
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);
/// The record read at start-up, set once by `main` for the SOC task.
/// Never set when the read failed: then nothing is saved this run, so a
/// good record is not overwritten.
static RESTORE: Shared<Option<Option<Soh>>> = Shared::new(None);
/// What the start found (0xA05F): 0 the read failed (nothing saved this
/// run), else [`Restore`] as a number.
pub static RESTORED: AtomicU8 = AtomicU8::new(0);

pub fn set_restore(rec: Option<Soh>) {
    RESTORE.set(Some(rec));
}

/// The record from the EEPROM, once: None when the read failed.
pub fn take_restore() -> Option<Option<Soh>> {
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
        s.estimate((ah * 1000.0) as i32, NOM, t, t + 20, Some(now))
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
        assert_eq!(s.estimate(280_000, NOM, 149, 220, Some(T0)), Verdict::Temperature, "below 15 °C once");
        assert_eq!(s.estimate(280_000, NOM, 200, 451, Some(T0)), Verdict::Temperature, "above 45 °C");
        assert_eq!(s.estimate(280_000, NOM, i16::MAX, i16::MIN, Some(T0)), Verdict::Temperature, "not known");
        assert_eq!((s.rejected, s.qualified, s.n), (3, 0, 0));
        assert_eq!(s.estimate(280_000, NOM, 150, 450, Some(T0)), Verdict::Qualified);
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
        assert_eq!(d, Soh { changed: false, ..s });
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
}

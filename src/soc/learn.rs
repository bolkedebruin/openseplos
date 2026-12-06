//! What the SOC estimator learns and keeps across restarts (OpenSeplos; C
//! has no equivalent): the standby drain, and the record that also carries
//! the capacity learning's last anchor (`soc::capacity`).
//!
//! **The standby drain.** The current reading misses a small steady
//! discharge: the BMS's own supply (C V1.5D counts 50 mA for it in its
//! discharge counter, 0x0800F45A), loads below rt+0x02's 0.4-0.5 A dead band
//! (`protection::faults::update_charge_state`), the current sense's offset.
//! A plain count therefore reads high: on the development pack (Seplos 16S 290 Ah,
//! HA history Jul-Nov 2026, 41 clean full-to-full cycles) by 1.0-1.2 Ah a
//! day, about 0.4 % of SOC; batlog 24-28 Nov 2026: 1.44 Ah/day. The EKF
//! counts a drain all the time (`ekf::BatteryParams::drain_ma`), starting at
//! [`DEFAULT_DRAIN_MA`], and learns it from each full sync:
//!
//! - an interval runs from one full sync (the EKF's full anchor or the
//!   cells-full latch) to the next; it counts the charge as the EKF counts
//!   it (charge efficiency, drain), its running time and the discharge;
//! - at the next full sync the pack is where it was, so the charge counted
//!   is the count's error: `estimate = drain + error / time`, limited to
//!   0..[`DRAIN_MAX_MA`], into a moving average weighted by the interval's
//!   length ([`weight`]), the drain moving at most [`MAX_STEP_MA`] per
//!   estimate: one bad interval (a full sync at another point of the
//!   charge) moves it little, a real change takes a few full charges;
//! - only from a clean interval: at least [`MIN_INTERVAL_MS`] of running
//!   time and [`MIN_DISCHARGE_PERMILLE`] of the capacity discharged (a sync
//!   that fails these is ignored and the interval runs on: one estimate per
//!   interval), and no restart without its state restored in between (a
//!   start without a clean record waits for the next sync).
//!
//! Why all the time and not only at rest, and why no term in the charge
//! throughput: in those 41 cycles (Jul-Nov, `src/IMPROVEMENTS.md` 26) the
//! error per cycle follows the time (1.01 Ah/day, leave-one-out RMS 1.01
//! Ah) and not the time at rest (cycles with 0.2-0.8 h at rest gained
//! 1.2-1.6 Ah: RMS 1.57 Ah); a second term in the discharge throughput
//! fitted no better (RMS 1.03 Ah) and could not be told from the time
//! (correlation 0.98, its 90 % interval -0.2..1.3 %). The charge efficiency
//! (0.998, charge only) is the only throughput term. It is also what the
//! sources do: the BMS's own supply never passes the shunt, at rest or
//! not, and the reading's offset (+43 mA against the MultiPlus, batlog 24
//! Nov-2 Dec) runs whenever current flows, which a drain at rest only
//! would never cover.
//!
//! **The record** ([`Record`], 48 bytes): the learned drain, the capacity
//! learning's estimate count and last anchor, the open interval; in the
//! EEPROM twice ([`COPY_ADDRS`], the unused tails of history slots 7 and
//! 10; `storage::history`), version 1, a sequence number and CRC-32 last
//! (`storage::copies`: a save goes to the older copy, a start takes the
//! newer valid one, [`pick`]). The persist task reads it
//! once at start-up and writes it when the learner asks ([`SAVE_REQ`]: a
//! new drain or capacity estimate, a consumed clean record) and before a
//! deliberate reset or power-off, then marked [`flag::CLEAN`]. Only a clean
//! record no more than [`MAX_RESTORE_GAP_SECS`] old by the RTC restores the
//! interval and the anchor ([`restore_kind`]); any other valid record
//! restores the learned values only, none at all the defaults. Older
//! builds never read or write those bytes.

use crate::shared::Shared;
use core::sync::atomic::{AtomicBool, AtomicU8};

/// The drain counted until one is learned (C V1.5D's standby tick,
/// `soc::discharge_counter::REST_TICK`), mA.
pub const DEFAULT_DRAIN_MA: i32 = 50;
/// The largest drain counted, mA.
pub const DRAIN_MAX_MA: i32 = 300;
/// An interval needs this much running time (12 h)...
pub const MIN_INTERVAL_MS: u64 = 12 * 3_600_000;
/// ...and this much of the capacity discharged (‰).
pub const MIN_DISCHARGE_PERMILLE: i64 = 100;
/// Weight of an estimate in the moving average: 0.2 per day of interval,
/// within these bounds (‰). On the development pack a day's estimate is good to
/// about ±40 mA (the full point varies by ±1 Ah); a two-week one to ±3 mA.
const WEIGHT_PER_DAY_PERMILLE: u64 = 200;
const WEIGHT_MIN_PERMILLE: u64 = 100;
const WEIGHT_MAX_PERMILLE: u64 = 500;
/// The most one estimate moves the drain, mA. A replay of the HA history
/// with its recording gaps left in (intervals that lost tens of Ah, as a
/// bad interval would) took the drain up to 151 mA on the way and SOC 2.0 %
/// low at a full charge without the limit; with it, 79 mA and 0.9 %
/// (clean: 68 mA, 0.6 %).
pub const MAX_STEP_MA: i64 = 25;

/// The interval since the last full sync.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Interval {
    /// Charge counted, µAh (+ = in).
    pub charge_uah: i64,
    /// Running time, ms.
    pub ms: u64,
    /// Measured discharge, µAh.
    pub discharge_uah: u64,
    /// What did not make a whole µAh yet (µA·ms), counted and discharge.
    rem: i64,
    rem_dis: u64,
}

/// The weight (‰) of an estimate from an interval of `ms`.
pub fn weight(ms: u64) -> u64 {
    (ms * WEIGHT_PER_DAY_PERMILLE / 86_400_000).clamp(WEIGHT_MIN_PERMILLE, WEIGHT_MAX_PERMILLE)
}

/// The drain learning (see the module docs).
#[derive(Clone, Copy, Debug)]
pub struct DrainLearner {
    /// The drain counted now, mA.
    pub drain_ma: i32,
    /// Estimates taken.
    pub estimates: u16,
    /// The last estimate (mA, before the average), the count's error then
    /// (mAh, + = read high) and its interval (s).
    pub last: Option<(i32, i32, u32)>,
    /// The open interval; None until a full sync opens one (after a start
    /// without a restored one).
    pub interval: Option<Interval>,
    /// The interval counts from this start only, until the record is read
    /// ([`Self::restore`]): merged with a restored one, else dropped.
    provisional: bool,
    /// Something to save.
    pub changed: bool,
}

impl DrainLearner {
    pub const fn new() -> Self {
        Self {
            drain_ma: DEFAULT_DRAIN_MA,
            estimates: 0,
            last: None,
            interval: Some(Interval { charge_uah: 0, ms: 0, discharge_uah: 0, rem: 0, rem_dis: 0 }),
            provisional: true,
            changed: false,
        }
    }

    /// One step: `measured_ma` (+ = charge), `counted_ua` the current as
    /// the EKF counts it (µA), `dt_ms` since the last step.
    pub fn count(&mut self, measured_ma: i32, counted_ua: i64, dt_ms: i32) {
        let Some(iv) = self.interval.as_mut() else { return };
        let dt = dt_ms.max(0) as i64;
        let n = counted_ua * dt + iv.rem;
        let d = n / 3_600_000;
        iv.rem = n - d * 3_600_000;
        iv.charge_uah += d;
        iv.ms += dt as u64;
        if measured_ma < 0 {
            let n = (-(measured_ma as i64) * 1000 * dt) as u64 + iv.rem_dis;
            iv.discharge_uah += n / 3_600_000;
            iv.rem_dis = n % 3_600_000;
        }
    }

    /// A full sync (SOC set to 100 %), with the capacity counted (mAh).
    /// Closes a clean interval with an estimate (the new drain, `Some`) and
    /// opens the next; a sync too soon after the last is ignored.
    pub fn full_sync(&mut self, capacity_mah: i32) -> Option<i32> {
        let iv = match self.interval {
            Some(iv) if !self.provisional => iv,
            _ => {
                self.open();
                return None;
            }
        };
        let min_dis = capacity_mah.max(1) as u64 * MIN_DISCHARGE_PERMILLE as u64; // µAh
        if iv.ms < MIN_INTERVAL_MS || iv.discharge_uah < min_dis {
            return None;
        }
        // Error / time: mAh per h = mA.
        let error_mah = iv.charge_uah / 1000;
        // µAh / ms x 3600 = mA (|charge| < 10^12 µAh fits after x 3600).
        let per_hour = iv.charge_uah.clamp(-1_000_000_000_000, 1_000_000_000_000) * 3_600 / iv.ms as i64;
        let estimate = (self.drain_ma as i64 + per_hour).clamp(0, DRAIN_MAX_MA as i64) as i32;
        let w = weight(iv.ms) as i64;
        let step = (estimate - self.drain_ma) as i64 * w;
        let step = ((step + if step >= 0 { 500 } else { -500 }) / 1000).clamp(-MAX_STEP_MA, MAX_STEP_MA);
        let new = self.drain_ma as i64 + step;
        self.drain_ma = new.clamp(0, DRAIN_MAX_MA as i64) as i32;
        self.estimates = self.estimates.saturating_add(1);
        self.last = Some((estimate, error_mah.clamp(i32::MIN as i64, i32::MAX as i64) as i32, (iv.ms / 1000) as u32));
        self.changed = true;
        self.open();
        Some(self.drain_ma)
    }

    fn open(&mut self) {
        self.interval = Some(Interval::default());
        self.provisional = false;
    }

    /// The record read at start-up ([`restore_kind`]): the learned values
    /// from any valid one; with `full` also its interval, which goes on
    /// with what this start counted. Without one (or not `full`) an
    /// interval of this start only is dropped: the next sync opens one.
    pub fn restore(&mut self, rec: Option<&Record>, full: bool) {
        if let Some(r) = rec {
            self.drain_ma = (r.drain_ma as i32).clamp(0, DRAIN_MAX_MA);
            self.estimates = r.drain_estimates;
            self.last = (r.last_estimate_ma != NONE_I16).then(|| {
                (r.last_estimate_ma as i32, r.last_error_10mah as i32 * 10, r.last_interval_h10 as u32 * 360)
            });
        }
        if !self.provisional {
            return; // a sync since the start opened an interval of its own
        }
        self.provisional = false;
        match (rec, full) {
            (Some(r), true) if r.flags & flag::INTERVAL != 0 => {
                let mine = self.interval.unwrap_or_default();
                self.interval = Some(Interval {
                    charge_uah: r.interval_charge_mah as i64 * 1000 + mine.charge_uah,
                    ms: r.interval_secs as u64 * 1000 + mine.ms,
                    discharge_uah: r.interval_discharge_mah as u64 * 1000 + mine.discharge_uah,
                    rem: mine.rem,
                    rem_dis: mine.rem_dis,
                });
            }
            _ => self.interval = None,
        }
    }
}

impl Default for DrainLearner {
    fn default() -> Self {
        Self::new()
    }
}

// ─── The record ──────────────────────────────────────────────────────────────

/// The EEPROM addresses of the record's two copies (`storage::copies`):
/// bytes 80..128 of history slots 7 and 10 (`storage::history` has the
/// map; C never touches the tails). Builds before the second copy wrote
/// copy 0 only, with 0 where the sequence number is now: that record is a
/// valid copy 0 with sequence number 0, and older builds read the new
/// copy 0 as before.
pub const COPY_ADDRS: [u16; 2] = [7 * 128 + 80, 10 * 128 + 80];
pub const RECORD_LEN: usize = 48;
const VERSION: u8 = 1;
/// "None" in the i16 fields.
pub const NONE_I16: i16 = i16::MIN;
/// "None" for the anchor's SOC.
pub const NO_ANCHOR: u16 = 0xFFFF;

/// The record's flags (byte 3).
pub mod flag {
    /// Saved before a deliberate reset or power-off: the counts are those
    /// of that moment.
    pub const CLEAN: u8 = 1 << 0;
    /// An interval is open (its counts in the record).
    pub const INTERVAL: u8 = 1 << 1;
}

/// The record ([`RECORD_LEN`] bytes, little-endian): "SL", version, flags;
/// drain (mA, u16) +4, drain estimates +6, the last estimate (mA, i16) +8,
/// the count's error then (10 mAh, i16) +10, that interval (0.1 h) +12;
/// capacity estimates +14, the last anchor's SOC (‰, 0xFFFF none) +16, the
/// charge counted since it (mAh, i32) +18; the open interval: charge
/// counted (mAh, i32) +22, running time (s, u32) +26, discharge (mAh, u32)
/// +30; the RTC time of the save (s since 2000, 0 not known) +34; the last
/// capacity estimate (Ah x 100, 0 none) +38; 0 to +40; the trailer
/// (`storage::copies`): the save's sequence number (u32) +40, CRC-32
/// (IEEE) of bytes 0..44 at +44.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    pub flags: u8,
    pub drain_ma: u16,
    pub drain_estimates: u16,
    pub last_estimate_ma: i16,
    pub last_error_10mah: i16,
    pub last_interval_h10: u16,
    pub capacity_estimates: u16,
    pub anchor_soc: u16,
    pub anchor_since_mah: i32,
    pub interval_charge_mah: i32,
    pub interval_secs: u32,
    pub interval_discharge_mah: u32,
    pub epoch: u32,
    pub last_capacity_ah100: u16,
}

impl Record {
    /// What a start without a record runs with.
    pub const DEFAULT: Record = Record {
        flags: 0,
        drain_ma: DEFAULT_DRAIN_MA as u16,
        drain_estimates: 0,
        last_estimate_ma: NONE_I16,
        last_error_10mah: NONE_I16,
        last_interval_h10: 0,
        capacity_estimates: 0,
        anchor_soc: NO_ANCHOR,
        anchor_since_mah: 0,
        interval_charge_mah: 0,
        interval_secs: 0,
        interval_discharge_mah: 0,
        epoch: 0,
        last_capacity_ah100: 0,
    };

    /// The copy saved with this sequence number (`storage::copies`).
    pub fn encode(&self, seq: u32) -> [u8; RECORD_LEN] {
        let mut b = [0u8; RECORD_LEN];
        b[0] = b'S';
        b[1] = b'L';
        b[2] = VERSION;
        b[3] = self.flags;
        b[4..6].copy_from_slice(&self.drain_ma.to_le_bytes());
        b[6..8].copy_from_slice(&self.drain_estimates.to_le_bytes());
        b[8..10].copy_from_slice(&self.last_estimate_ma.to_le_bytes());
        b[10..12].copy_from_slice(&self.last_error_10mah.to_le_bytes());
        b[12..14].copy_from_slice(&self.last_interval_h10.to_le_bytes());
        b[14..16].copy_from_slice(&self.capacity_estimates.to_le_bytes());
        b[16..18].copy_from_slice(&self.anchor_soc.to_le_bytes());
        b[18..22].copy_from_slice(&self.anchor_since_mah.to_le_bytes());
        b[22..26].copy_from_slice(&self.interval_charge_mah.to_le_bytes());
        b[26..30].copy_from_slice(&self.interval_secs.to_le_bytes());
        b[30..34].copy_from_slice(&self.interval_discharge_mah.to_le_bytes());
        b[34..38].copy_from_slice(&self.epoch.to_le_bytes());
        b[38..40].copy_from_slice(&self.last_capacity_ah100.to_le_bytes());
        crate::storage::copies::seal(&mut b, seq);
        b
    }

    /// None for an erased or foreign block, a bad CRC, another version or a
    /// drain out of bounds.
    pub fn decode(b: &[u8; RECORD_LEN]) -> Option<Record> {
        let le32 = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        let le16 = |at: usize| u16::from_le_bytes([b[at], b[at + 1]]);
        if b[..3] != [b'S', b'L', VERSION] || crate::storage::copies::seq_of(b).is_none() {
            return None;
        }
        let r = Record {
            flags: b[3],
            drain_ma: le16(4),
            drain_estimates: le16(6),
            last_estimate_ma: le16(8) as i16,
            last_error_10mah: le16(10) as i16,
            last_interval_h10: le16(12),
            capacity_estimates: le16(14),
            anchor_soc: le16(16),
            anchor_since_mah: le32(18) as i32,
            interval_charge_mah: le32(22) as i32,
            interval_secs: le32(26),
            interval_discharge_mah: le32(30),
            epoch: le32(34),
            last_capacity_ah100: le16(38),
        };
        (r.drain_ma as i32 <= DRAIN_MAX_MA).then_some(r)
    }
}

/// The record to use of the two copies read at start-up, and what the read
/// found (`storage::copies::load`).
pub fn pick(c: &[[u8; RECORD_LEN]; 2]) -> (Option<Record>, crate::storage::copies::Loaded) {
    let l = crate::storage::copies::load(c, RECORD_LEN, |b| Record::decode(b).is_some());
    (l.copy.and_then(|k| Record::decode(&c[k])), l)
}

/// A clean record restores its counts only if saved at most this long
/// before the start, by the RTC (a flash takes minutes; the pack carries
/// no current while the BMS is down). Longer (a power-off, an older build
/// that ran in between and did not count): the learned values only.
pub const MAX_RESTORE_GAP_SECS: u32 = 3600;

/// How much of a record a start restores.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Restore {
    /// No valid record: the defaults.
    Defaults = 1,
    /// The learned values; the interval and the anchor start again.
    Learned = 2,
    /// All of it: saved clean, [`MAX_RESTORE_GAP_SECS`] or less ago.
    Full = 3,
}

/// What a start restores from `rec` at RTC time `now` (s since 2000; None:
/// not known).
pub fn restore_kind(rec: Option<&Record>, now: Option<u32>) -> Restore {
    match (rec, now) {
        (None, _) => Restore::Defaults,
        (Some(r), Some(now))
            if r.flags & flag::CLEAN != 0 && r.epoch != 0 && now >= r.epoch && now - r.epoch <= MAX_RESTORE_GAP_SECS =>
        {
            Restore::Full
        }
        _ => Restore::Learned,
    }
}

// ─── Between the tasks ───────────────────────────────────────────────────────

/// The record as it stands now, published by the SOC task every step
/// (without [`flag::CLEAN`] and the time: the persist task sets them).
pub static REPORT: Shared<Record> = Shared::new(Record::DEFAULT);
/// The SOC task asks for a save of [`REPORT`].
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);
/// The record read at start-up for the SOC task, set once by the persist
/// task, with how much of it to restore. Never set when the read failed:
/// then nothing is saved this run, so a good record is not overwritten.
static RESTORE: Shared<Option<(Option<Record>, Restore)>> = Shared::new(None);
/// What this start restored (Modbus 0xA04F): 0 not read yet, else
/// [`Restore`] as a number.
pub static RESTORED: AtomicU8 = AtomicU8::new(0);

pub fn set_restore(rec: Option<Record>, kind: Restore) {
    RESTORE.set(Some((rec, kind)));
}

/// The record from the EEPROM, once.
pub fn take_restore() -> Option<(Option<Record>, Restore)> {
    RESTORE.with(|r| r.take())
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAP: i32 = 290_000;

    /// Run `hours` at `ma` measured, counted with `drain` (mA) on top.
    fn run(l: &mut DrainLearner, ma: i32, drain: i32, hours: f64) {
        let steps = (hours * 3600.0 / 0.2) as usize;
        for _ in 0..steps {
            l.count(ma, (ma - drain) as i64 * 1000, 200);
        }
    }

    /// A day: 100 Ah out and back in, `missed_ma` (a real drain the count
    /// does not see) on top of what the learner counts.
    fn day(l: &mut DrainLearner, missed_ma: i32) {
        let d = l.drain_ma;
        run(l, -10_000, d, 10.0);
        run(l, 0, d, 4.0);
        // What the pack really lost to the unseen drain comes back in the
        // charge: the count sees that as charge in.
        let back = missed_ma as f64 * 24.0 / 1000.0; // Ah
        run(l, 10_000, d, 10.0 + back / 10.0);
    }

    #[test]
    fn learns_the_drain_from_full_syncs() {
        let mut l = DrainLearner::new();
        l.restore(None, false);
        assert_eq!(l.interval, None, "no record: wait for a sync");
        assert_eq!(l.full_sync(CAP), None, "the first sync opens an interval");
        for _ in 0..30 {
            day(&mut l, 80); // the pack really loses 80 mA
            l.full_sync(CAP);
        }
        assert!((l.drain_ma - 80).abs() <= 3, "drain {}", l.drain_ma);
        assert_eq!(l.estimates, 30);
        // The count with the learned drain: no error left.
        let (est, err, secs) = l.last.unwrap();
        assert!((est - 80).abs() <= 3 && err.abs() < 100 && secs > 23 * 3600, "{:?}", l.last);
    }

    #[test]
    fn bounded() {
        let mut l = DrainLearner::new();
        l.restore(None, false);
        l.full_sync(CAP);
        // A count 28.65 Ah high in 27 h: the estimate (1111 mA) limited to
        // 300; weight 0.225 (27 h): 0.225 x 250 = 56, one step at most 25.
        run(&mut l, -10_000, 50, 12.0);
        run(&mut l, 10_000, 50, 15.0);
        assert_eq!(l.full_sync(CAP), Some(75));
        assert_eq!(l.last.unwrap().0, 300);
        // Reads low: estimate 0, the drain goes down to the rounding step.
        for _ in 0..40 {
            let d = l.drain_ma;
            run(&mut l, -10_000, d, 12.0);
            run(&mut l, 10_000, d, 10.0);
            l.full_sync(CAP);
        }
        assert!(l.drain_ma <= 3, "drain {}", l.drain_ma);
        assert_eq!(l.last.unwrap().0, 0);
    }

    #[test]
    fn one_estimate_per_clean_interval() {
        let mut l = DrainLearner::new();
        l.restore(None, false);
        l.full_sync(CAP);
        // A second sync in the same charge: ignored.
        assert_eq!(l.full_sync(CAP), None);
        // 20 Ah out and back in 2 h: too little discharge (< 29 Ah).
        run(&mut l, -20_000, 50, 1.0);
        run(&mut l, 20_000, 50, 1.0);
        assert_eq!(l.full_sync(CAP), None);
        // 80 Ah out in all, but 8 h: too short; the interval runs on.
        run(&mut l, -20_000, 50, 3.0);
        run(&mut l, 20_000, 50, 3.0);
        assert_eq!(l.full_sync(CAP), None);
        assert_eq!(l.interval.unwrap().ms, 8 * 3_600_000);
        assert_eq!(l.interval.unwrap().discharge_uah, 80_000_000);
        // 13 h: one estimate, and the next interval opens.
        run(&mut l, 0, 50, 5.0);
        assert!(l.full_sync(CAP).is_some());
        assert_eq!(l.estimates, 1);
        assert_eq!(l.interval.unwrap().ms, 0);
        assert_eq!(l.full_sync(CAP), None);
        assert_eq!(l.estimates, 1);
    }

    #[test]
    fn restart_rules() {
        // A clean restore merges the saved interval with what this start
        // counted before the record came.
        let mut l = DrainLearner::new();
        run(&mut l, -10_000, 50, 1.0);
        let rec = Record {
            flags: flag::CLEAN | flag::INTERVAL,
            drain_ma: 70,
            drain_estimates: 4,
            interval_charge_mah: -20_000,
            interval_secs: 20 * 3600,
            interval_discharge_mah: 60_000,
            ..Record::DEFAULT
        };
        l.restore(Some(&rec), true);
        assert_eq!((l.drain_ma, l.estimates), (70, 4));
        let iv = l.interval.unwrap();
        assert_eq!(iv.ms, 21 * 3_600_000);
        assert_eq!(iv.discharge_uah, 70_000_000);
        assert_eq!(iv.charge_uah, -20_000_000 - 10_050_000);
        // Not clean (or too old): the learned values, no interval.
        let mut l = DrainLearner::new();
        l.restore(Some(&rec), false);
        assert_eq!((l.drain_ma, l.interval), (70, None));
        // A sync before the record came: its interval stays.
        let mut l = DrainLearner::new();
        l.full_sync(CAP);
        run(&mut l, -10_000, 50, 1.0);
        l.restore(Some(&rec), true);
        assert_eq!(l.interval.unwrap().ms, 3_600_000);
        assert_eq!(l.drain_ma, 70);
    }

    #[test]
    fn restore_kind_by_flag_and_age() {
        let clean = Record { flags: flag::CLEAN | flag::INTERVAL, epoch: 1_000_000, ..Record::DEFAULT };
        assert_eq!(restore_kind(None, Some(1_000_100)), Restore::Defaults);
        assert_eq!(restore_kind(Some(&clean), Some(1_000_100)), Restore::Full);
        assert_eq!(restore_kind(Some(&clean), Some(1_000_000 + MAX_RESTORE_GAP_SECS + 1)), Restore::Learned, "too old");
        assert_eq!(restore_kind(Some(&clean), Some(999_999)), Restore::Learned, "clock behind");
        assert_eq!(restore_kind(Some(&clean), None), Restore::Learned, "no clock");
        let dirty = Record { flags: flag::INTERVAL, ..clean };
        assert_eq!(restore_kind(Some(&dirty), Some(1_000_100)), Restore::Learned, "not clean");
        let no_time = Record { epoch: 0, ..clean };
        assert_eq!(restore_kind(Some(&no_time), Some(100)), Restore::Learned);
    }

    #[test]
    fn record_round_trip_and_rejects() {
        let r = Record {
            flags: flag::CLEAN | flag::INTERVAL,
            drain_ma: 42,
            drain_estimates: 7,
            last_estimate_ma: -3,
            last_error_10mah: -150,
            last_interval_h10: 245,
            capacity_estimates: 2,
            anchor_soc: 612,
            anchor_since_mah: -101_234,
            interval_charge_mah: 1_234,
            interval_secs: 86_400 * 3,
            interval_discharge_mah: 400_000,
            epoch: 0x1234_5678,
            last_capacity_ah100: 28_750,
        };
        let b = r.encode(0);
        assert_eq!(Record::decode(&b), Some(r));
        assert_eq!(&b[..3], b"SL\x01");
        assert_eq!(Record::decode(&Record::DEFAULT.encode(0)), Some(Record::DEFAULT));
        assert_eq!(Record::decode(&[0xFF; RECORD_LEN]), None, "erased");
        assert_eq!(Record::decode(&[0; RECORD_LEN]), None);
        let mut bad = b;
        bad[20] ^= 1;
        assert_eq!(Record::decode(&bad), None, "CRC");
        let mut v2 = b;
        v2[2] = 2;
        assert_eq!(Record::decode(&v2), None, "another version");
        let big = Record { drain_ma: 301, ..r };
        assert_eq!(Record::decode(&big.encode(0)), None, "drain out of bounds");
    }

    /// An older build's record (0 where the sequence number is) is a valid
    /// copy 0; saves alternate; a save cut short at any byte leaves the one
    /// before; older builds read the new copies.
    #[test]
    fn copies_and_the_old_record() {
        use crate::storage::copies::{copy_of, Loaded};
        let old_build = |r: &Record| {
            // The encoding before the second copy: CRC of 0..44 with 0 at 40..44.
            let mut b = r.encode(0);
            b[40..44].fill(0);
            let c = crate::bank::sysconfig::crc32(&b[..44]);
            b[44..].copy_from_slice(&c.to_le_bytes());
            b
        };
        let r0 = Record { drain_ma: 47, drain_estimates: 9, last_capacity_ah100: 28_750, ..Record::DEFAULT };
        assert_eq!(old_build(&r0), r0.encode(0), "the same bytes");
        let mut e = [old_build(&r0), [0xFF; RECORD_LEN]];
        let (r, l) = pick(&e);
        assert_eq!((r, l), (Some(r0), Loaded { copy: Some(0), next_seq: 1, copy_needed: true }));
        let mut cur = r0;
        let mut seq = l.next_seq;
        for n in 1..6u16 {
            let new = Record { drain_estimates: 9 + n, ..r0 };
            let k = copy_of(seq);
            let b = new.encode(seq);
            for cut in 0..RECORD_LEN {
                let mut t = e;
                t[k][..cut].copy_from_slice(&b[..cut]);
                let (rt, lt) = pick(&t);
                assert_eq!((rt, lt.next_seq), (Some(cur), seq), "cut at {cut}");
            }
            e[k] = b;
            let (rt, lt) = pick(&e);
            assert_eq!((rt, lt.copy), (Some(new), Some(k)));
            // What an older build's decode checked: the CRC of 0..44.
            let c = crate::bank::sysconfig::crc32(&e[0][..44]);
            assert_eq!(e[0][44..], c.to_le_bytes());
            cur = new;
            seq = lt.next_seq;
        }
        // Neither valid: the defaults.
        assert_eq!(pick(&[[0xFF; RECORD_LEN]; 2]).0, None);
    }
}

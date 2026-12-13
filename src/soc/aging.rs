//! What the SOH adds to the measured capacity (OpenSeplos;
//! `src/IMPROVEMENTS.md` 11, `src/soc/SOH.md`): the calendar model and the
//! resistance growth. Pure; `soc::soh` keeps their state in its features
//! record, `soc::system` drives them.
//!
//! **The calendar model** ([`calendar_loss`]): the model SOH before
//! anything is measured is 100 % less the cycle model's loss (`soc::soh::
//! cycle_model`) less `K_CAL · √(age_eff / 1 year)`, [`K_CAL_PERMILLE`]
//! = 20 ‰: 2 % after a year at 25 °C and 50 % SOC, 2.8 % after two. The
//! published LFP/graphite models disagree by 2x on this term (NREL
//! BLAST-Lite `Lfp_Gr_250AhPrismatic` 1.6 %, Schimpe et al. 2018 4.9 % for
//! two years at 25 °C): a middle value, not a fit. `age_eff` advances once
//! an hour by the RTC, by [`f_temp`] (Arrhenius, 25 kJ/mol, a table, no
//! libm) times [`f_soc`] (1.0 below 60 %, 1.15 to 90 %, 1.5 above). A pack
//! with an unknown past counts from this build's first start; an "in
//! service since" date (Modbus 0xA0DD) adds the days before that at 20 °C
//! and mid SOC (0.84 a day). Time while the BMS is off counts at the
//! temperature and SOC found at the next start, at most [`MAX_GAP_SECS`].
//!
//! **Resistance growth** ([`Growth`]): from the average cell's resistance
//! per 5 °C band that `outputs::balance_learn` learns and `charge::ccl::
//! RModel` believes (Active). Per band a **baseline**: the value in use
//! when the band is first Active (0 = none), kept in the features record,
//! cleared by the reset of the learned resistances (Modbus 0xA00B: a
//! baseline learned with a loose busbar is wrong). The growth per band is
//! the value now over the baseline (‰), once the band has seen
//! [`MIN_WINDOWS_SINCE`] windows after its baseline (or the baseline is
//! from an earlier start); the summary is the mean of the bands' growth
//! weighted by their windows. Within a band only: the activation energy
//! fitted on the development pack was 33-47 kJ/mol depending on the range
//! and the window, 18 % apart from 13 to 25 °C. 1000 ‰ is the pack as
//! OpenSeplos first learned it, not as new; datasheets end a cell's life at
//! 150 % of its initial resistance; [`RISING_PERMILLE`] flags 130 %. LFP's
//! resistance grows slowly (+4 % at 12 % capacity loss, Schimpe 2018): a
//! fault and plausibility signal, never folded into the SOH.

use crate::outputs::balance_learn::T_BANDS;

/// The calendar term after a year at 25 °C and 50 % SOC, ‰.
pub const K_CAL_PERMILLE: u32 = 20;
/// One year in milli-hours (365.25 days).
const YEAR_MH: u64 = 8_766_000;
/// A gap in the RTC time (the BMS off, a clock set forward) counts at most
/// this much.
pub const MAX_GAP_SECS: u32 = 92 * 86_400;
/// The aging rate relative to 25 °C (‰) at 5, 10, ... 45 °C: Arrhenius
/// with 25 kJ/mol.
const F_TEMP: [u16; 9] = [480, 590, 700, 840, 1000, 1180, 1390, 1620, 1890];
/// An "in service since" day before the first start counts this much
/// (‰ of a day at 25 °C): 20 °C, below 60 % SOC.
const SEED_PER_DAY_MH: u32 = 24 * 840;

/// [`F_TEMP`] at `temp_01c` (linear between, clamped to 5..45 °C).
pub fn f_temp(temp_01c: i16) -> u32 {
    let t = (temp_01c as i32).clamp(50, 450) - 50;
    let k = (t / 50) as usize;
    if k >= F_TEMP.len() - 1 {
        return F_TEMP[F_TEMP.len() - 1] as u32;
    }
    let (a, b) = (F_TEMP[k] as i32, F_TEMP[k + 1] as i32);
    (a + (b - a) * (t % 50) / 50) as u32
}

/// The aging rate by SOC (‰ of SOC in, ‰ out).
pub fn f_soc(soc_permille: i16) -> u32 {
    match soc_permille {
        s if s > 900 => 1500,
        s if s >= 600 => 1150,
        _ => 1000,
    }
}

/// The calendar loss (‰) after `age_mh` effective milli-hours.
pub fn calendar_loss(age_mh: u32) -> u16 {
    // 100 x loss = 100 K √(a / Y) = √(10^4 K² a / Y).
    let x = age_mh as u64 * (10_000 * K_CAL_PERMILLE as u64 * K_CAL_PERMILLE as u64) / YEAR_MH;
    let r = isqrt(x.min(u32::MAX as u64) as u32);
    ((r + 50) / 100).min(1000) as u16
}

fn isqrt(n: u32) -> u32 {
    if n == 0 {
        return 0;
    }
    let (mut x, mut y) = (n, n / 2 + 1);
    while y < x {
        x = y;
        y = (x + n / x) / 2;
    }
    x
}

/// The calendar clock (part of the features record).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calendar {
    /// Effective age counted since this build's first start, milli-hours.
    pub age_mh: u32,
    /// The RTC time counted up to (s since 2000; 0 not started).
    pub at: u32,
    /// The RTC day of the first count (days since 2000; 0 not started).
    pub start_day: u16,
    /// "In service since" (days since 2000; 0 not set).
    pub in_service: u16,
}

impl Calendar {
    pub const NEW: Calendar = Calendar { age_mh: 0, at: 0, start_day: 0, in_service: 0 };

    /// Count whole hours up to RTC time `now` at this temperature and SOC.
    /// True when a day or more was added since `saved_at` (the caller's
    /// last save of it).
    pub fn advance(&mut self, now: u32, temp_01c: i16, soc_permille: i16) -> bool {
        if self.at == 0 || now < self.at {
            // The first count, or the clock set back: count from now.
            if self.at == 0 {
                self.start_day = (now / 86_400) as u16;
            }
            self.at = now;
            return false;
        }
        let gap = (now - self.at).min(MAX_GAP_SECS);
        let hours = gap / 3600;
        if hours == 0 {
            return false;
        }
        let rate = f_temp(temp_01c) * f_soc(soc_permille) / 1000;
        self.age_mh = self.age_mh.saturating_add(hours * rate);
        self.at = if now - self.at > MAX_GAP_SECS { now } else { self.at + hours * 3600 };
        true
    }

    /// The effective age, milli-hours: the count, and the days between
    /// "in service since" and the first count.
    pub fn age_eff_mh(&self) -> u32 {
        let seed = if self.in_service != 0 && self.start_day > self.in_service {
            (self.start_day - self.in_service) as u32 * SEED_PER_DAY_MH
        } else {
            0
        };
        self.age_mh.saturating_add(seed)
    }
}

/// The growth flag: 130 % of the baseline.
pub const RISING_PERMILLE: u16 = 1300;
/// A band's growth counts after this many windows since its baseline.
pub const MIN_WINDOWS_SINCE: u16 = 9;
/// Baseline taken in an earlier start (not a window sequence).
const EARLIER: u16 = u16::MAX;

/// One band as the charge limit's model and the learner report it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BandIn {
    /// `charge::ccl::RModel`'s state is Active and the learner holds 9
    /// windows of this run (`Learned::r_abs_fresh`).
    pub active: bool,
    /// The resistance in use, µΩ (`charge::ccl::Band::applied`).
    pub applied: u16,
    /// The learner's windows: this run's sequence (`Learned::r_abs_seq`)
    /// and the stored count (`Learned::r_abs_count`, the weight).
    pub seq: u16,
    pub count: u8,
}

/// The bands, and cells flagged rising (`charge::ccl::reason::
/// NEIGHBOUR_OR_RISING`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ResistanceIn {
    pub bands: [BandIn; T_BANDS],
    pub rising_cells: u8,
}

/// The bands and the cells as the charge limit's report (`charge::ccl::
/// report`, Modbus 0xA060: the band states at word 0x16, the cells'
/// reasons from 0x1B, the bands' resistance in use from 0x26) and the
/// learner's window counts (`Learned::r_abs_seq`, `r_abs_fresh`,
/// `r_abs_count`) give them: a band counts as Active once the learner
/// holds 9 windows of this run in it (a stale report right after a reset
/// takes no baseline).
pub fn resistance_in(w: &[u16; crate::charge::ccl::REPORT_LEN], seq: [u16; T_BANDS], fresh: [u8; T_BANDS], count: [u8; T_BANDS]) -> ResistanceIn {
    use crate::charge::ccl::{reason, state, MIN_WINDOWS};
    let mut r = ResistanceIn::default();
    for k in 0..T_BANDS {
        let active = (w[0x16] >> (2 * k)) & 3 == state::ACTIVE as u16;
        r.bands[k] = BandIn { active: active && fresh[k] >= MIN_WINDOWS, applied: w[0x26 + k], seq: seq[k], count: count[k] };
    }
    for c in 0..crate::outputs::balance_learn::MAX_CELLS {
        if (w[0x1B + c / 4] >> (4 * (c % 4))) as u8 & reason::NEIGHBOUR_OR_RISING != 0 {
            r.rising_cells += 1;
        }
    }
    r
}

/// The resistance growth (see the module docs): this start's part; the
/// baselines (per band, µΩ, 0 none) are the caller's, kept in the features
/// record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Growth {
    /// The learner's window sequence when a band's baseline was taken this
    /// run ([`EARLIER`]: before this start).
    base_seq: [u16; T_BANDS],
    /// The last input.
    pub now: ResistanceIn,
}

/// What the growth says now.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GrowthReport {
    /// Per band, R now / baseline, ‰ (0 none).
    pub band: [u16; T_BANDS],
    /// The windows-weighted mean of those (‰, 0 none).
    pub summary: u16,
    /// The band with the most windows among them (0xFF none), its R now
    /// and baseline (µΩ).
    pub top_band: u8,
    pub top_now: u16,
    pub top_base: u16,
}

impl Growth {
    pub const fn new() -> Self {
        const NONE: BandIn = BandIn { active: false, applied: 0, seq: 0, count: 0 };
        Growth { base_seq: [EARLIER; T_BANDS], now: ResistanceIn { bands: [NONE; T_BANDS], rising_cells: 0 } }
    }

    /// A pass's input: a newly Active band without a baseline takes one.
    /// True when a baseline changed (save it).
    pub fn update(&mut self, baseline: &mut [u16; T_BANDS], r: &ResistanceIn) -> bool {
        self.now = *r;
        let mut changed = false;
        for (k, b) in r.bands.iter().enumerate() {
            if b.active && b.applied != 0 && baseline[k] == 0 {
                baseline[k] = b.applied;
                self.base_seq[k] = b.seq;
                changed = true;
            }
        }
        changed
    }

    /// The learned resistances were forgotten (0xA00B): the baselines go.
    pub fn reset(&mut self, baseline: &mut [u16; T_BANDS]) {
        *self = Growth::new();
        *baseline = [0; T_BANDS];
    }

    pub fn report(&self, baseline: &[u16; T_BANDS]) -> GrowthReport {
        let mut g = GrowthReport { top_band: 0xFF, ..GrowthReport::default() };
        let (mut sum, mut wsum, mut best) = (0u32, 0u32, 0u8);
        for (k, b) in self.now.bands.iter().enumerate() {
            let base = baseline[k];
            let since = self.base_seq[k] == EARLIER || b.seq.wrapping_sub(self.base_seq[k]) >= MIN_WINDOWS_SINCE;
            if !(b.active && base != 0 && b.applied != 0 && since) {
                continue;
            }
            let v = (b.applied as u32 * 1000 / base as u32).min(u16::MAX as u32);
            g.band[k] = v as u16;
            let w = b.count.max(1) as u32;
            sum += v * w;
            wsum += w;
            if g.top_band == 0xFF || b.count > best {
                (g.top_band, g.top_now, g.top_base, best) = (k as u8, b.applied, base, b.count);
            }
        }
        if let Some(m) = (sum + wsum / 2).checked_div(wsum) {
            g.summary = m.min(u16::MAX as u32) as u16;
        }
        g
    }
}

impl Default for Growth {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DAY: u32 = 86_400;
    const T0: u32 = 900_000_000;

    #[test]
    fn tables_and_sqrt() {
        assert_eq!((f_temp(250), f_temp(50), f_temp(450), f_temp(-100), f_temp(600)), (1000, 480, 1890, 480, 1890));
        assert_eq!((f_temp(225), f_temp(175)), (920, 770));
        assert_eq!((f_soc(500), f_soc(600), f_soc(900), f_soc(901)), (1000, 1150, 1150, 1500));
        assert_eq!((isqrt(0), isqrt(99), isqrt(100), isqrt(u32::MAX)), (0, 9, 10, 65535));
        // A year: 20 ‰; two: 28; four: 40; a month 5.8.
        assert_eq!(calendar_loss(8_766_000), 20);
        assert_eq!(calendar_loss(2 * 8_766_000), 28);
        assert_eq!(calendar_loss(4 * 8_766_000), 40);
        assert_eq!(calendar_loss(730_500), 6);
        assert_eq!(calendar_loss(0), 0);
        assert!(calendar_loss(u32::MAX) > 400);
    }

    /// A year at 25 °C and 50 % SOC is 20 ‰; at 15 °C less, full more; a
    /// gap counts at most 92 days; the clock set back restarts the count.
    #[test]
    fn calendar_counts() {
        let year = |t: i16, soc: i16| {
            let mut c = Calendar::NEW;
            assert!(!c.advance(T0, t, soc));
            assert_eq!(c.start_day, (T0 / DAY) as u16);
            for h in 1..=8766 {
                c.advance(T0 + h * 3600 + 7, t, soc);
            }
            c
        };
        let c = year(250, 500);
        assert_eq!((c.age_mh, calendar_loss(c.age_eff_mh())), (8_766_000, 20));
        assert_eq!(calendar_loss(year(150, 500).age_mh), 17);
        assert_eq!(calendar_loss(year(250, 950).age_mh), 24);
        // Half an hour: nothing; a 200-day gap: 92 days.
        let mut c = Calendar::NEW;
        c.advance(T0, 250, 500);
        assert!(!c.advance(T0 + 1800, 250, 500));
        assert!(c.advance(T0 + 200 * DAY, 250, 500));
        assert_eq!((c.age_mh, c.at), (92 * 24_000, T0 + 200 * DAY));
        c.advance(T0, 250, 500);
        assert_eq!((c.at, c.age_mh), (T0, 92 * 24_000));
        // In service a year before the first count: + 0.84 of a year.
        let c = Calendar { in_service: (T0 / DAY) as u16 - 365, ..year(250, 500) };
        assert_eq!(c.age_eff_mh(), 8_766_000 + 365 * 24 * 840);
        assert_eq!(calendar_loss(c.age_eff_mh()), 27);
        // A date after the first count adds nothing.
        let c = Calendar { in_service: (T0 / DAY) as u16 + 3, ..c };
        assert_eq!(c.age_eff_mh(), 8_766_000);
    }

    fn band(active: bool, applied: u16, seq: u16, count: u8) -> BandIn {
        BandIn { active, applied, seq, count }
    }

    /// A baseline once per band, the growth after 9 windows, the weighted
    /// summary, the reset.
    #[test]
    fn growth() {
        let (mut g, mut base) = (Growth::new(), [0u16; T_BANDS]);
        let mut r = ResistanceIn::default();
        r.bands[2] = band(true, 1000, 20, 30);
        r.bands[3] = band(false, 800, 5, 5);
        // Baselines from an earlier start count at once: none here yet.
        assert!(g.update(&mut base, &r));
        assert_eq!(base, [0, 0, 1000, 0, 0, 0, 0, 0]);
        assert!(!g.update(&mut base, &r), "taken once");
        assert_eq!(g.report(&base).summary, 0, "no windows since yet");
        r.bands[2] = band(true, 1100, 29, 39);
        g.update(&mut base, &r);
        let rep = g.report(&base);
        assert_eq!((rep.band[2], rep.summary, rep.top_band, rep.top_now, rep.top_base), (1100, 1100, 2, 1100, 1000));
        // A second band, from an earlier start: weighted by windows.
        let (mut g, mut base) = (Growth::new(), [0, 0, 1000, 800, 0, 0, 0, 0]);
        r.bands[3] = band(true, 1200, 0, 13);
        assert!(!g.update(&mut base, &r));
        let rep = g.report(&base);
        assert_eq!(rep.band[..4], [0, 0, 1100, 1500]);
        assert_eq!(rep.summary, (1100 * 39 + 1500 * 13 + 26) / 52);
        assert_eq!(rep.top_band, 2);
        assert!(rep.band[3] >= RISING_PERMILLE);
        // Not Active (learning after a restart, rejected): not counted.
        r.bands[3].active = false;
        g.update(&mut base, &r);
        assert_eq!(g.report(&base).summary, 1100);
        g.reset(&mut base);
        assert_eq!((base, g.report(&base)), ([0; T_BANDS], GrowthReport { top_band: 0xFF, ..GrowthReport::default() }));
    }

    /// Resistance growth end to end, through the charge limit's model and
    /// report: band 2's average cell 1000 µΩ for 20 windows, then +30 %
    /// over 200 windows (the learner's median moves a little each window,
    /// as aging does). The baseline is the first believed value, the
    /// growth follows R / 1000 within 2 %, the flag comes at 130 %; the
    /// reset forgets the baseline and a new one is the value then.
    #[test]
    fn growth_through_the_charge_limit_model() {
        use crate::charge::ccl::{self, Runner};
        use crate::outputs::balance_learn::Learned;
        let mut l = Learned { cells: 16, ..Learned::EMPTY };
        let mut run = Runner::new();
        let (mut g, mut base) = (Growth::new(), [0u16; T_BANDS]);
        let mut step = |l: &Learned, g: &mut Growth, base: &mut [u16; T_BANDS]| {
            run.model.update(l, 29_000, Some(2), None);
            let w = ccl::report(&run, &[1800; crate::charge::dvcc::CCL_PARTS], 1800, l, &[crate::outputs::balance_learn::UNKNOWN_I16; 16]);
            g.update(base, &resistance_in(&w, l.r_abs_seq, l.r_abs_fresh, l.r_abs_count));
            g.report(base)
        };
        let mut window = |l: &mut Learned, r: u16| {
            l.r_abs_uohm[2] = r;
            l.r_abs_spread_uohm[2] = r / 20;
            l.r_abs_seq[2] = l.r_abs_seq[2].wrapping_add(1);
            l.r_abs_fresh[2] = l.r_abs_fresh[2].saturating_add(1);
            l.r_abs_count[2] = l.r_abs_count[2].saturating_add(1);
        };
        for k in 0..20 {
            window(&mut l, 1000);
            let rep = step(&l, &mut g, &mut base);
            // Active from the 9th window: the baseline; growth after 9 more.
            assert_eq!(base[2], if k >= 8 { 1000 } else { 0 }, "{k}");
            assert_eq!(rep.summary, if k >= 17 { 1000 } else { 0 }, "{k}");
        }
        for k in 1..=200u32 {
            let r = (1000 + 300 * k / 200) as u16;
            window(&mut l, r);
            let rep = step(&l, &mut g, &mut base);
            assert!((rep.summary as i32 - r as i32).abs() <= 20, "{k}: {} vs {r}", rep.summary);
            assert_eq!(rep.band[2] >= RISING_PERMILLE, r >= 1300, "{k}");
        }
        assert_eq!((base[2], g.report(&base).top_band, g.report(&base).top_now), (1000, 2, 1300));
        // The reset (0xA00B): the learner forgets, the baselines go; the
        // next believed value (after 9 windows) is the new baseline.
        g.reset(&mut base);
        l.r_abs_uohm = [0; T_BANDS];
        l.r_abs_fresh = [0; T_BANDS];
        step(&l, &mut g, &mut base);
        assert_eq!(base, [0; T_BANDS]);
        for _ in 0..9 {
            window(&mut l, 1250);
            step(&l, &mut g, &mut base);
        }
        assert_eq!(base[2], 1250);
    }
}

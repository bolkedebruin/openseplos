//! The bank values for the inverter: one pure function of the table
//! (`DESIGN.md`, "Aggregation"). Every pack computes it every tick, so a new
//! master has the values at once.
//!
//! - CVL: the minimum.
//! - A pack's charge path is **full** (charge FET on), **limited** (its
//!   current limiter on, the charge FET off: it takes at most what the
//!   limiter circuit passes) or **blocked** (both off). Only blocked counts
//!   as blocking.
//! - CCL: `n_full × min(CCL of the full packs)`, never a sum of unequal
//!   limits (parallel packs do not share current evenly), plus for each
//!   limited pack `min(limiter current, its CCL, the charge current it
//!   measures)`. The limiter current is a block field, 0 by default: a
//!   limited pack then adds nothing. The measured current (only while a
//!   full pack is charging too) keeps the full packs at their minimum when
//!   a limited pack takes less than the field says: they carry what the
//!   limited packs do not. DCL: `n × min(DCL)` over the packs with the
//!   discharge FET on (the limiter is on the charge path only).
//! - A pack that asks for 0 A with its path open stops the bank (policy).
//! - An online pack with its path open but no LIMITS page yet (or none for
//!   `LIMITS_MAX_AGE`) counts as a full pack at 0.
//! - A stale pack's last limits stay in the minimum for `GRACE`, so losing
//!   a pack never raises the bank's limits; only n drops at once. Past the
//!   grace, a pack lost with its charge path open (claimed, its last
//!   heartbeat said so) stops the bank's charging (`BankValues::lost`)
//!   until it is heard again or forgotten (`table::forget`): it may still
//!   be on the DC bus, its state unknown; its last CVL and DCL stay in the
//!   minimums. One that went with its FETs off (switched off) drops out.
//! - n counts only packs whose claim of their address was heard
//!   (`table::Entry::claimed`), at most `Caps::max_packs` (the chain's
//!   count): a pack that only sends heartbeats and pages (a fake, a device
//!   gone wrong) takes part in every minimum but never multiplies it.
//! - SOC and SOH weighted by capacity; current summed; voltage the mean;
//!   alarms and protections ORed; the extremes with their pack.

use super::table::BankTable;
use super::addr_of;
use super::status::alarm::CHARGE_LIMITED;

/// A lowest or highest value and where it is.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Extreme {
    pub value: i16,
    /// The pack's address (0: none).
    pub addr: u8,
    /// The cell or sensor index in that pack.
    pub index: u8,
}

/// What the master tells the inverter.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct BankValues {
    /// 0x372: modules online, blocking charge, blocking discharge, offline.
    pub online: u8,
    pub blocking_charge: u8,
    pub blocking_discharge: u8,
    pub offline: u8,
    /// Online packs with the charge FET on (full): the CCL's n; and with
    /// the discharge FET on: the DCL's n.
    pub n_charge: u8,
    pub n_discharge: u8,
    /// Online packs charging through their current limiter (limited).
    pub n_limited: u8,
    /// Every pack whose charge path is open is limited, and the limiter
    /// current is 0 (not set): the CCL is 0 because of it.
    pub limited_zero: bool,
    /// Packs lost (past their grace) whose last heartbeat had the charge
    /// path open: the CCL is 0 because of them.
    pub lost: u8,
    /// Two packs with one NAME on the bus (`node`): the CCL is 0.
    pub duplicate: bool,
    pub cvl_10mv: u16,
    pub ccl_da: u16,
    pub dcl_da: u16,
    pub soc_permille: u16,
    pub soh_permille: u16,
    /// Sum, 0.1 A.
    pub current_da: i32,
    /// Mean, 10 mV.
    pub voltage_10mv: u16,
    /// Sum, 0.1 Ah.
    pub capacity_dah: u32,
    /// mV.
    pub cell_min: Extreme,
    pub cell_max: Extreme,
    /// 0.1 °C.
    pub temp_min: Extreme,
    pub temp_max: Extreme,
    pub alarms: u16,
    pub protections: u16,
}

/// The bank-wide caps from the system block (0.1 A, 0 = none), and the
/// current one pack's limiter passes (0.1 A, 0 = not known).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Caps {
    pub ccl_da: u16,
    pub dcl_da: u16,
    pub limiter_da: u16,
    /// The most packs n may count (0: no bound): the pack count of this
    /// pack's own chain while it is Ready (`node`), from the wires, which
    /// no frame can forge.
    pub max_packs: u8,
}

fn capped(n: u8, min: u16, cap: u16) -> u16 {
    let v = (n as u32 * min as u32).min(u16::MAX as u32) as u16;
    if cap != 0 {
        v.min(cap)
    } else {
        v
    }
}

/// Lower value wins; on a tie the lower address (the table order).
fn lower(cur: &mut Option<Extreme>, x: Extreme) {
    if cur.map_or(true, |c| x.value < c.value) {
        *cur = Some(x);
    }
}

fn higher(cur: &mut Option<Extreme>, x: Extreme) {
    if cur.map_or(true, |c| x.value > c.value) {
        *cur = Some(x);
    }
}

/// `acc` = the minimum of `acc` and `v` (None: nothing yet).
fn min_in<T: Ord + Copy>(acc: &mut Option<T>, v: T) {
    *acc = Some(acc.map_or(v, |c| c.min(v)));
}

pub fn aggregate(table: &BankTable, now: u32, caps: Caps) -> BankValues {
    let mut v = BankValues::default();
    let mut cvl: Option<u16> = None;
    let mut ccl: Option<u16> = None;
    let mut dcl: Option<u16> = None;
    // Limited packs: the lowest CCL among them (a 0 stops the bank), and
    // per pack its CCL and measured charge current.
    let mut lim_min: Option<u16> = None;
    // An online full pack, counted in n or not.
    let mut any_full = false;
    let mut limited: [(u16, u16); super::ADDR_COUNT] = [(0, 0); super::ADDR_COUNT];
    // SOC/SOH: weighted (Σ value × capacity, Σ capacity) and plain.
    let (mut w_soc, mut w_soh, mut w_cap) = (0u64, 0u64, 0u64);
    let (mut p_soc, mut p_soh, mut p_n) = (0u64, 0u64, 0u64);
    let (mut v_sum, mut v_n) = (0u64, 0u64);
    let (mut cmin, mut cmax, mut tmin, mut tmax) = (None, None, None, None);

    let t = &table.t;
    for (i, e) in table.entries.iter().enumerate() {
        let Some(hb) = e.hb else { continue };
        // Past its grace: offline, nothing else.
        let a = e.hb_age(now).unwrap_or(u32::MAX);
        let addr = addr_of(i);
        if a >= t.pack_timeout {
            if e.seen {
                v.offline += 1;
            }
            // Within grace its last limits stay in the minimum (a limited
            // pack's CCL is not a full pack's: it adds, it does not limit).
            if a < t.pack_timeout.saturating_add(t.grace) {
                if let Some(l) = e.limits {
                    min_in(&mut cvl, l.cvl_10mv);
                    if hb.charge_on && l.alarms & CHARGE_LIMITED == 0 {
                        min_in(&mut ccl, l.ccl_da);
                    }
                    if hb.discharge_on {
                        min_in(&mut dcl, l.dcl_da);
                    }
                }
            } else if e.claimed && (hb.charge_on || hb.discharge_on) {
                // Lost with a path open: it may still be on the DC bus, in
                // a state nobody knows. Its last CVL and DCL stay in the
                // minimums; with its charge path open the bank stops
                // charging (an unknown state lowers the limits, never
                // raises them) until it is heard again or forgotten.
                if let Some(l) = e.limits {
                    if hb.charge_on {
                        min_in(&mut cvl, l.cvl_10mv);
                    }
                    if hb.discharge_on {
                        min_in(&mut dcl, l.dcl_da);
                    }
                }
                v.lost += hb.charge_on as u8;
            }
            continue;
        }
        v.online += 1;
        // CVL and alarms from the last LIMITS page; the currents only from
        // a recent one.
        if let Some(l) = e.limits {
            min_in(&mut cvl, l.cvl_10mv);
            v.alarms |= l.alarms;
        }
        let l = e.limits_now(now, t);
        // Its limits count in every minimum; it adds to n only once its
        // claim was heard.
        let counted = e.claimed;
        if !hb.charge_on {
            v.blocking_charge += 1;
        } else if let Some(l) = l.filter(|l| l.alarms & CHARGE_LIMITED != 0) {
            if counted {
                let measured = e.meas.map_or(0, |m| m.current_da.max(0) as u16);
                limited[v.n_limited as usize] = (l.ccl_da, measured);
                v.n_limited += 1;
            }
            min_in(&mut lim_min, l.ccl_da);
        } else {
            // Full, or no recent LIMITS page: a full pack at 0.
            any_full = true;
            v.n_charge += counted as u8;
            let x = l.map_or(0, |l| l.ccl_da);
            min_in(&mut ccl, x);
        }
        if hb.discharge_on {
            v.n_discharge += counted as u8;
            let x = l.map_or(0, |l| l.dcl_da);
            min_in(&mut dcl, x);
        } else {
            v.blocking_discharge += 1;
        }
        let cap = e.cells.map_or(0, |c| c.capacity_dah as u64);
        if let Some(m) = e.meas {
            v.current_da += m.current_da as i32;
            v_sum += m.voltage_10mv as u64;
            v_n += 1;
            p_soc += m.soc_permille as u64;
            p_soh += m.soh_permille as u64;
            p_n += 1;
            if cap > 0 {
                w_soc += m.soc_permille as u64 * cap;
                w_soh += m.soh_permille as u64 * cap;
                w_cap += cap;
            }
        }
        if let Some(c) = e.cells {
            v.capacity_dah += c.capacity_dah as u32;
            lower(&mut cmin, Extreme { value: c.min_mv.min(i16::MAX as u16) as i16, addr, index: c.min_idx });
            higher(&mut cmax, Extreme { value: c.max_mv.min(i16::MAX as u16) as i16, addr, index: c.max_idx });
        }
        if let Some(t) = e.temps {
            v.protections |= t.protections;
            lower(&mut tmin, Extreme { value: t.min_dc, addr, index: t.min_idx });
            higher(&mut tmax, Extreme { value: t.max_dc, addr, index: t.max_idx });
        }
    }

    v.cvl_10mv = cvl.unwrap_or(0);
    // No more packs than the chain has (full ones first, then limited).
    if caps.max_packs > 0 {
        v.n_charge = v.n_charge.min(caps.max_packs);
        v.n_limited = v.n_limited.min(caps.max_packs - v.n_charge);
        v.n_discharge = v.n_discharge.min(caps.max_packs);
    }
    // One pack at 0 (full or limited) stops the bank, counted in n or not.
    let stop = (any_full && ccl.unwrap_or(0) == 0) || lim_min == Some(0) || v.lost > 0;
    let full = if v.n_charge == 0 { 0 } else { v.n_charge as u32 * ccl.unwrap_or(0) as u32 };
    // Each limited pack: at most the limiter current and its own CCL, and,
    // while full packs charge too, at most what it measures, so the full
    // packs never carry what a limited pack does not take. Without a full
    // pack nothing else can be overloaded (and no current would flow to be
    // measured).
    let lim: u32 = limited[..v.n_limited as usize]
        .iter()
        .map(|&(c, m)| {
            let x = caps.limiter_da.min(c);
            (if any_full { x.min(m) } else { x }) as u32
        })
        .sum();
    let total = if stop { 0 } else { full + lim };
    v.ccl_da = if caps.ccl_da != 0 { total.min(caps.ccl_da as u32) } else { total }.min(u16::MAX as u32) as u16;
    v.limited_zero = !any_full && v.n_limited > 0 && caps.limiter_da == 0;
    v.dcl_da = if v.n_discharge == 0 { 0 } else { capped(v.n_discharge, dcl.unwrap_or(0), caps.dcl_da) };
    // Rounded: the result stays within the lowest and highest pack value.
    if w_cap > 0 {
        v.soc_permille = ((w_soc + w_cap / 2) / w_cap) as u16;
        v.soh_permille = ((w_soh + w_cap / 2) / w_cap) as u16;
    } else if p_n > 0 {
        v.soc_permille = ((p_soc + p_n / 2) / p_n) as u16;
        v.soh_permille = ((p_soh + p_n / 2) / p_n) as u16;
    }
    if v_n > 0 {
        v.voltage_10mv = ((v_sum + v_n / 2) / v_n) as u16;
    }
    v.cell_min = cmin.unwrap_or_default();
    v.cell_max = cmax.unwrap_or_default();
    v.temp_min = tmin.unwrap_or_default();
    v.temp_max = tmax.unwrap_or_default();
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::status::*;
    use crate::bank::timing::*;

    fn status(ccl: u16, dcl: u16, cvl: u16, soc: u16, cap: u16) -> PackStatus {
        PackStatus {
            cvl_10mv: cvl,
            ccl_da: ccl,
            dcl_da: dcl,
            alarms: 0,
            protections: 0,
            voltage_10mv: 5300,
            current_da: 100,
            soc_permille: soc,
            soh_permille: 1000,
            cell_min_mv: 3300,
            cell_max_mv: 3320,
            cell_min_idx: 1,
            cell_max_idx: 2,
            capacity_dah: cap,
            temp_min_dc: 200,
            temp_max_dc: 250,
            temp_min_idx: 0,
            temp_max_idx: 1,
            charge_on: true,
            charge_limited: false,
            discharge_on: true,
        }
    }

    fn pages(s: &PackStatus) -> [PageData; 4] {
        [PageData::Limits(s.limits()), PageData::Meas(s.meas()), PageData::Cells(s.cells()), PageData::Temps(s.temps())]
    }

    fn add(t: &mut BankTable, now: u32, addr: u8, s: &PackStatus) {
        let hb = Heartbeat {
            role: HbRole::Follower,
            charge_on: s.charge_on,
            discharge_on: s.discharge_on,
            rank_name: addr as u64,
            ..Heartbeat::default()
        };
        t.on_claim(now, addr, addr as u16, addr as u64);
        t.on_heartbeat(now, addr, addr as u16, &hb);
        for p in pages(s) {
            t.on_page(now, addr, addr as u16, &p);
        }
    }

    /// A pack whose claim was never heard: heartbeats and pages only.
    fn add_unclaimed(t: &mut BankTable, now: u32, addr: u8, s: &PackStatus) {
        let hb = Heartbeat { role: HbRole::Follower, charge_on: s.charge_on, discharge_on: s.discharge_on, rank_name: addr as u64, ..Heartbeat::default() };
        t.on_heartbeat(now, addr, addr as u16, &hb);
        for p in pages(s) {
            t.on_page(now, addr, addr as u16, &p);
        }
    }

    /// Red team: heartbeats and LIMITS pages from addresses nobody claimed
    /// (any rank, both FETs on) multiplied the bank's CCL and DCL. Such a
    /// pack takes part in every minimum but not in n.
    #[test]
    fn a_pack_never_heard_claiming_does_not_multiply_the_limits() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(800, 900, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(800, 900, 5600, 500, 2000));
        for a in 10..=12 {
            add_unclaimed(&mut t, 0, a, &status(3000, 3000, 5600, 500, 2000));
        }
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!((v.online, v.n_charge, v.n_discharge, v.ccl_da, v.dcl_da), (5, 2, 2, 1600, 1800));
        // Lower limits of such a pack still count (the minimum only falls).
        add_unclaimed(&mut t, 0, 13, &status(100, 200, 5400, 500, 2000));
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!((v.ccl_da, v.dcl_da, v.cvl_10mv), (200, 400, 5400));
        // At 0 with its FET on it stops the bank, as any pack.
        add_unclaimed(&mut t, 0, 14, &status(0, 900, 5600, 500, 2000));
        assert_eq!(aggregate(&t, 0, Caps::default()).ccl_da, 0);
    }

    /// n at most the chain's count (a forger that claims as well).
    #[test]
    fn n_is_at_most_the_chains_count() {
        let mut t = BankTable::new();
        for a in 1..=5 {
            add(&mut t, 0, a, &status(800, 900, 5600, 500, 2000));
        }
        let c = Caps { max_packs: 3, ..Caps::default() };
        let v = aggregate(&t, 0, c);
        assert_eq!((v.online, v.n_charge, v.n_discharge, v.ccl_da, v.dcl_da), (5, 3, 3, 2400, 2700));
        // Limited packs fill what the full ones leave.
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(800, 900, 5600, 500, 2000));
        add(&mut t, 0, 2, &limited(800, 30));
        add(&mut t, 0, 3, &limited(800, 30));
        let v = aggregate(&t, 0, Caps { max_packs: 2, ..caps(40) });
        assert_eq!((v.n_charge, v.n_limited, v.ccl_da), (1, 1, 800 + 300));
    }

    /// A pack charging through its current limiter, measuring `amps` A.
    fn limited(ccl: u16, amps: i16) -> PackStatus {
        PackStatus { charge_limited: true, current_da: 10 * amps, ..status(ccl, 800, 5600, 500, 2000) }
    }

    fn caps(limiter_a: u16) -> Caps {
        Caps { limiter_da: 10 * limiter_a, ..Caps::default() }
    }

    fn bank(packs: &[PackStatus], c: Caps) -> BankValues {
        let mut t = BankTable::new();
        for (k, s) in packs.iter().enumerate() {
            add(&mut t, 0, k as u8 + 1, s);
        }
        aggregate(&t, 0, c)
    }

    /// During an update's pause the node's clock stands still: the other
    /// packs' last values stay (their limits included), but the master's own
    /// entry is written every tick, so a fall in its own limits reaches the
    /// bank's minimum (CVL, the per-pack CCL and DCL) at once.
    #[test]
    fn a_paused_master_own_fall_reaches_the_minimum_at_once() {
        let mut t = BankTable::new();
        let frozen = 50_000;
        add(&mut t, frozen - 300, 2, &status(800, 900, 5600, 500, 2000));
        let hb = Heartbeat { role: HbRole::Master, charge_on: true, discharge_on: true, rank_name: 1, ..Heartbeat::default() };
        t.set_self(frozen, 1, 1, hb, &pages(&status(800, 900, 5600, 500, 2000)));
        let v = aggregate(&t, frozen, Caps::default());
        assert_eq!((v.online, v.ccl_da, v.dcl_da, v.cvl_10mv), (2, 1600, 1800, 5600));
        // Its own limits fall (a cell high, a temperature): the same frozen
        // time, the bank's values follow.
        t.set_self(frozen, 1, 1, hb, &pages(&status(100, 300, 5400, 500, 2000)));
        let v = aggregate(&t, frozen, Caps::default());
        assert_eq!((v.online, v.ccl_da, v.dcl_da, v.cvl_10mv), (2, 200, 600, 5400));
    }

    #[test]
    fn a_limited_pack_adds_only_the_limiter_current_it_takes() {
        let full = status(800, 800, 5600, 500, 2000);
        // The limiter current not set (0): the two full packs only.
        let v = bank(&[full, full, limited(800, 9)], caps(0));
        assert_eq!((v.ccl_da, v.n_charge, v.n_limited, v.blocking_charge), (1600, 2, 1, 0));
        assert!(!v.limited_zero);
        assert_eq!(v.dcl_da, 2400, "the limiter is on the charge path only");
        // 10 A set: what it measures (9 A), at most 10 A, at most its CCL.
        assert_eq!(bank(&[full, full, limited(800, 9)], caps(10)).ccl_da, 1600 + 90);
        assert_eq!(bank(&[full, full, limited(800, 15)], caps(10)).ccl_da, 1600 + 100);
        assert_eq!(bank(&[full, full, limited(50, 15)], caps(10)).ccl_da, 1600 + 50);
        // Taking nothing (or discharging): nothing; the full packs keep their minimum.
        assert_eq!(bank(&[full, full, limited(800, 0)], caps(10)).ccl_da, 1600);
        assert_eq!(bank(&[full, full, limited(800, -20)], caps(10)).ccl_da, 1600);
        // A limited pack's CCL is not a full pack's minimum.
        assert_eq!(bank(&[full, limited(100, 20)], caps(0)).ccl_da, 800);
        // One pack asking for 0 stops the bank, limited or full.
        assert_eq!(bank(&[full, full, limited(0, 5)], caps(10)).ccl_da, 0);
        assert_eq!(bank(&[status(0, 800, 5600, 500, 2000), full, limited(800, 5)], caps(10)).ccl_da, 0);
        // A blocked pack blocks; a limited one does not.
        let blocked = PackStatus { charge_on: false, ..full };
        let v = bank(&[full, blocked, limited(800, 5)], caps(0));
        assert_eq!((v.ccl_da, v.blocking_charge, v.n_limited), (800, 1, 1));
        // The bank cap still caps.
        assert_eq!(bank(&[full, full, limited(800, 15)], Caps { ccl_da: 1000, ..caps(10) }).ccl_da, 1000);
    }

    #[test]
    fn every_pack_on_the_limiter() {
        // The limiter current not set: 0, and said so.
        let v = bank(&[limited(800, 5), limited(800, 5)], caps(0));
        assert_eq!((v.ccl_da, v.n_charge, v.n_limited), (0, 0, 2));
        assert!(v.limited_zero);
        // Set: nothing else to overload, so no measured cap (nothing flows yet).
        let v = bank(&[limited(800, 0), limited(60, 0)], caps(10));
        assert_eq!(v.ccl_da, 100 + 60);
        assert!(!v.limited_zero);
    }

    #[test]
    fn a_stale_limited_pack_does_not_lower_the_full_minimum() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(800, 800, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(800, 800, 5600, 500, 2000));
        add(&mut t, 0, 3, &limited(100, 5));
        // Packs 1 and 2 stay online; pack 3 goes stale (within its grace).
        let later = PACK_TIMEOUT + 100;
        for a in [1u8, 2] {
            add(&mut t, later, a, &status(800, 800, 5600, 500, 2000));
        }
        let v = aggregate(&t, later, caps(0));
        assert_eq!((v.online, v.n_limited, v.ccl_da), (2, 0, 1600));
    }

    #[test]
    fn a_single_pack_is_its_own_bank() {
        let s = status(1234, 1500, 5600, 873, 2000);
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &s);
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!((v.cvl_10mv, v.ccl_da, v.dcl_da), (5600, 1234, 1500));
        assert_eq!(v.soc_permille, 873);
        assert_eq!(v.soh_permille, 1000);
        assert_eq!(v.current_da, 100);
        assert_eq!(v.voltage_10mv, 5300);
        assert_eq!(v.capacity_dah, 2000);
        assert_eq!((v.online, v.blocking_charge, v.blocking_discharge, v.offline), (1, 0, 0, 0));
        assert_eq!(v.cell_min, Extreme { value: 3300, addr: 1, index: 1 });
        assert_eq!(v.temp_max, Extreme { value: 250, addr: 1, index: 1 });
    }

    #[test]
    fn ccl_is_n_times_the_most_limited_never_a_sum() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(300, 1800, 5550, 500, 2000));
        add(&mut t, 0, 3, &status(800, 900, 5700, 500, 2000));
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!(v.ccl_da, 3 * 300);
        assert_eq!(v.dcl_da, 3 * 900);
        assert_eq!(v.cvl_10mv, 5550);
    }

    #[test]
    fn each_direction_counts_its_own_fet() {
        let mut t = BankTable::new();
        let mut blocked = status(100, 1800, 5600, 500, 2000);
        blocked.charge_on = false;
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &blocked);
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!((v.n_charge, v.blocking_charge), (1, 1));
        assert_eq!(v.ccl_da, 1000, "the blocked pack's 10 A does not limit");
        assert_eq!(v.dcl_da, 2 * 1800);
    }

    #[test]
    fn a_pack_at_zero_stops_the_bank() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(0, 2000, 5600, 500, 2000));
        assert_eq!(aggregate(&t, 0, Caps::default()).ccl_da, 0);
    }

    #[test]
    fn an_online_pack_without_limits_counts_as_zero() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        let hb = Heartbeat { role: HbRole::Follower, charge_on: true, discharge_on: true, rank_name: 9, ..Heartbeat::default() };
        t.on_heartbeat(0, 2, 2u16, &hb);
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!((v.ccl_da, v.dcl_da, v.online), (0, 0, 2));
        assert_eq!(v.cvl_10mv, 5600, "no CVL of its own: the others' minimum");
    }

    #[test]
    fn old_limits_of_an_online_pack_count_as_none() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(1000, 2000, 5600, 500, 2000));
        // Pack 2's heartbeats arrive, its LIMITS pages do not.
        let hb = Heartbeat { role: HbRole::Follower, charge_on: true, discharge_on: true, rank_name: 2, ..Heartbeat::default() };
        for now in (100..=LIMITS_MAX_AGE).step_by(100) {
            add(&mut t, now, 1, &status(1000, 2000, 5600, 500, 2000));
            t.on_heartbeat(now, 2, 2u16, &hb);
        }
        let v = aggregate(&t, LIMITS_MAX_AGE, Caps::default());
        assert_eq!((v.online, v.ccl_da, v.dcl_da), (2, 0, 0));
        assert_eq!(v.cvl_10mv, 5600, "its CVL still counts");
    }

    #[test]
    fn a_stale_pack_goes_offline_and_keeps_its_limits_for_the_grace() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(200, 1500, 5500, 500, 2000));
        // Pack 1 keeps talking, pack 2 goes silent.
        let later = PACK_TIMEOUT + 10;
        add(&mut t, later, 1, &status(1000, 2000, 5600, 500, 2000));
        let v = aggregate(&t, later, Caps::default());
        assert_eq!((v.online, v.offline), (1, 1));
        assert_eq!(v.ccl_da, 200, "n drops to 1, the minimum keeps the lost pack's 20 A");
        assert_eq!(v.cvl_10mv, 5500);
        // Red team: past the grace it left the minimum, while it may still
        // be on the DC bus taking current. Lost with its FETs on, it stops
        // the bank's charging; its CVL and DCL stay in the minimums.
        let after = PACK_TIMEOUT + GRACE;
        t.expire(after);
        add(&mut t, after, 1, &status(1000, 2000, 5600, 500, 2000));
        let v = aggregate(&t, after, Caps::default());
        assert_eq!((v.ccl_da, v.dcl_da, v.cvl_10mv, v.offline, v.lost), (0, 1500, 5500, 1, 1));
        // Heard again (a new entry after the silence): back in the bank.
        add(&mut t, after + 5000, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, after + 5000, 2, &status(1000, 2000, 5600, 500, 2000));
        let v = aggregate(&t, after + 5000, Caps::default());
        assert_eq!((v.ccl_da, v.lost, v.online), (2000, 0, 2));
        // Forgotten (an update or a reset went to it): gone.
        let mut t2 = t;
        t2.forget(2);
        add(&mut t2, after + 5000, 1, &status(1000, 2000, 5600, 500, 2000));
        assert_eq!(aggregate(&t2, after + 5000, Caps::default()).ccl_da, 1000);
    }

    /// A pack that went with its FETs off (switched off: the off state
    /// opens them seconds before the power goes), or one never heard
    /// claiming, drops out after the grace.
    #[test]
    fn a_pack_that_went_with_its_fets_off_drops_out() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &PackStatus { charge_on: false, discharge_on: false, ..status(200, 2000, 5500, 500, 2000) });
        add_unclaimed(&mut t, 0, 3, &status(200, 2000, 5500, 500, 2000));
        let after = PACK_TIMEOUT + GRACE;
        t.expire(after);
        add(&mut t, after, 1, &status(1000, 2000, 5600, 500, 2000));
        let v = aggregate(&t, after, Caps::default());
        assert_eq!((v.ccl_da, v.cvl_10mv, v.offline, v.lost), (1000, 5600, 2, 0));
    }

    #[test]
    fn soc_is_weighted_by_capacity_and_stays_within_the_packs() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 900, 3000));
        add(&mut t, 0, 2, &status(1000, 2000, 5600, 100, 1000));
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!(v.soc_permille, 700);
        assert_eq!(v.current_da, 200);
        assert_eq!(v.capacity_dah, 4000);
        // Rounding never leaves [min, max].
        for (a, b, ca, cb) in [(999u16, 1000u16, 1u16, 65535u16), (0, 1, 65535, 1), (500, 501, 3, 3)] {
            let mut t = BankTable::new();
            add(&mut t, 0, 1, &status(1, 1, 1, a, ca));
            add(&mut t, 0, 2, &status(1, 1, 1, b, cb));
            let s = aggregate(&t, 0, Caps::default()).soc_permille;
            assert!(a.min(b) <= s && s <= a.max(b), "{a} {b} -> {s}");
        }
    }

    #[test]
    fn alarms_and_protections_are_ored() {
        let mut t = BankTable::new();
        let mut a = status(1, 1, 1, 1, 1);
        a.alarms = alarm::CELL_HIGH;
        let mut b = status(1, 1, 1, 1, 1);
        b.alarms = alarm::TEMP_LOW;
        b.protections = alarm::CHARGE_OC;
        add(&mut t, 0, 1, &a);
        add(&mut t, 0, 2, &b);
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!(v.alarms, alarm::CELL_HIGH | alarm::TEMP_LOW);
        assert_eq!(v.protections, alarm::CHARGE_OC);
    }

    #[test]
    fn extremes_name_their_pack() {
        let mut t = BankTable::new();
        let mut a = status(1, 1, 1, 1, 1);
        a.cell_min_mv = 3100;
        a.cell_min_idx = 7;
        let mut b = status(1, 1, 1, 1, 1);
        b.temp_max_dc = 450;
        b.temp_max_idx = 3;
        add(&mut t, 0, 4, &a);
        add(&mut t, 0, 9, &b);
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!(v.cell_min, Extreme { value: 3100, addr: 4, index: 7 });
        assert_eq!(v.temp_max, Extreme { value: 450, addr: 9, index: 3 });
    }

    #[test]
    fn the_bank_caps_apply() {
        let mut t = BankTable::new();
        add(&mut t, 0, 1, &status(1000, 2000, 5600, 500, 2000));
        add(&mut t, 0, 2, &status(1000, 2000, 5600, 500, 2000));
        let v = aggregate(&t, 0, Caps { ccl_da: 1500, ..Caps::default() });
        assert_eq!((v.ccl_da, v.dcl_da), (1500, 4000));
    }

    #[test]
    fn sixteen_packs_saturate_instead_of_wrapping() {
        let mut t = BankTable::new();
        for a in 1..=16 {
            add(&mut t, 0, a, &status(60000, 60000, 5600, 500, 2000));
        }
        let v = aggregate(&t, 0, Caps::default());
        assert_eq!(v.ccl_da, u16::MAX);
        assert_eq!(v.online, 16);
    }
}

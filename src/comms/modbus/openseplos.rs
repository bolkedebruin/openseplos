//! OpenSeplos's own registers (not in C, which answers them with exception
//! 02): settings and status at FC04 / FC10 0xA000 ([`map::openseplos`]).
//!
//! | Register | Access | What |
//! |---|---|---|
//! | 0xA000 | R/W | full-charge request after this many days without one, 0 = never (`storage::settings`, default 15, at most 365) |
//! | 0xA001 | R | whole days since the last full charge (0xFFFF: not known yet) |
//! | 0xA002 | R | 1 while the BMS asks the inverter for a full charge |
//! | 0xA003 | R/W | a manual full-charge trigger: write 1 to start, 0 to stop; reads 1 until the full charge it asks for ends (`storage::full_charge`) |
//! | 0xA004 | R | DVCC's phase: 0 bulk, 1 absorption, 2 float (`charge::dvcc_log`) |
//! | 0xA005 | R | why the last float started: 0 none yet, 1 balanced, 2 absorption time, 3 cell stop, 4 tail current, 5 top-cell tail |
//! | 0xA006 | R/W | bank mode and its link: 0 off, 3 on RS485 #1 (UART4, shared with the PC), or with the Cargo feature `bank-can` 1 on CAN (`storage::settings::BANK_ON_BUILT`), in force at the next start |
//! | 0xA007 | R/W | the RS485 bank's slots: 0 (16) or 2-16, in force at the next start |
//! | 0xA008 | R/W | the UART4 baud / 100: 192 or 1152 (`storage::settings`), in force at the next start; safe mode 19200 |
//! | 0xA009 | R/W | what replaces the backstop on the raw voltage: 0 auto, 1 off (the backstop on the raw voltage), 2 the compensated curve only, 3 the state-of-power limit only (`charge::ccl`) |
//! | 0xA00A | R/W | the cold C-rate limit: 0 on, 1 off |
//! | 0xA00B | W | 1: forget the learned resistances (after a busbar repair); reads 0 |
//! | 0xA00C..0xA00F | R | this firmware's version: major, minor, patch, flags (bit 0 pre-release, bit 1 a V10 board's build, bit 2 a 48100 build) (`crate::fw_version_words`; Cargo.toml) |
//! | 0xA010..0xA029 | R | bank status (`comms::can::bank_link::STATUS`; layout at [`reg::BANK_STATUS`]) |
//! | 0xA02A | R | the inverter on CAN: bit 0 connected (keepalive within 10 min; the standby time waits), bit 1 heard since the start (`power::shutdown::inverter_word`) |
//! | 0xA030..0xA03C | R/W | the bank's system block (`bank::sysconfig`); writes go to the master. Bank mode only |
//! | 0xA040..0xA04F | R | what the SOC estimator learned: standby drain, the open interval, capacity estimates and anchor (`soc::learn`; layout at [`reg::SOC_LEARNED`]) |
//! | 0xA050..0xA05F | R | the state of health: SOH, its source, the measured capacity, the qualified estimates (`soc::soh`; layout at [`reg::SOH`]) |
//! | 0xA060..0xA0A7 | R | the charge current limit and its limiters, the resistance in use and its learning state (`charge::ccl::report`) |
//! | 0xA0C0..0xA0EF | R | the state of health's parts: the plateau step, `Q_low`, the anchors, the model, the resistance growth, the confidence (`soc::soh`; layout at [`reg::SOH_PARTS`]); 0xA0DE also W: "in service since" |
//! | 0xA100..0xA15F | R | balancing and resistance learned per pack (`outputs::balance_learn`; layout at [`reg::LEARNED`]) |

use super::map::openseplos as reg;
use crate::charge::dvcc_log;
use crate::comms::can::bank_link;
use crate::storage::{full_charge, settings};
use core::sync::atomic::Ordering;

/// An FC04 read of `count` registers from `addr` into `data` (big-endian
/// words): their byte count, or the exception code. A read stays within
/// one block (settings and status, or the learned block).
pub fn read(addr: u16, count: u16, data: &mut [u8]) -> Result<usize, u8> {
    let end = addr as u32 + count as u32;
    let within = |lo: u16, hi: u16| addr >= lo && end <= hi as u32;
    if count == 0 || data.len() < 2 * count as usize {
        return Err(super::map::exception::ILLEGAL_DATA_ADDRESS);
    }
    if within(reg::SOC_LEARNED, reg::SOC_LEARNED_END) {
        let r = crate::soc::learn::REPORT.get();
        let restored = crate::soc::learn::RESTORED.load(Ordering::Relaxed) as u16;
        for (k, a) in (addr..end as u16).enumerate() {
            data[2 * k..2 * k + 2].copy_from_slice(&soc_learned_word(&r, restored, a - reg::SOC_LEARNED).to_be_bytes());
        }
        return Ok(2 * count as usize);
    }
    if within(reg::SOH, reg::SOH_END) {
        let r = crate::soc::soh::REPORT.get();
        let restored = crate::soc::soh::RESTORED.load(Ordering::Relaxed);
        for (k, a) in (addr..end as u16).enumerate() {
            data[2 * k..2 * k + 2].copy_from_slice(&r.word(restored, a - reg::SOH).to_be_bytes());
        }
        return Ok(2 * count as usize);
    }
    if within(reg::SOH_PARTS, reg::SOH_PARTS_END) {
        let r = crate::soc::soh::REPORT.get();
        let restored = crate::soc::soh::RESTORED_F.load(Ordering::Relaxed);
        for (k, a) in (addr..end as u16).enumerate() {
            data[2 * k..2 * k + 2].copy_from_slice(&r.part(restored, a - reg::SOH_PARTS).to_be_bytes());
        }
        return Ok(2 * count as usize);
    }
    if within(reg::CCL, reg::CCL_END) {
        let w = crate::charge::ccl::REPORT.get();
        for (k, a) in (addr..end as u16).enumerate() {
            data[2 * k..2 * k + 2].copy_from_slice(&w[(a - reg::CCL) as usize].to_be_bytes());
        }
        return Ok(2 * count as usize);
    }
    if within(reg::LEARNED, reg::LEARNED_END) {
        let l = crate::outputs::balance_learn::REPORT.get();
        for (k, a) in (addr..end as u16).enumerate() {
            data[2 * k..2 * k + 2].copy_from_slice(&learned_word(&l, a - reg::LEARNED).to_be_bytes());
        }
        return Ok(2 * count as usize);
    }
    if !within(reg::FULL_CHARGE_REQUEST_DAYS, reg::END) {
        return Err(super::map::exception::ILLEGAL_DATA_ADDRESS);
    }
    let bank = if end > reg::BANK_STATUS as u32 {
        let mut s = bank_link::STATUS.get();
        if super::bus::unreadable_alarm() {
            s.alarms |= bank_link::alarm_bit::UART4_UNREADABLE;
        }
        Some(s)
    } else {
        None
    };
    for (k, a) in (addr..end as u16).enumerate() {
        let v = match a {
            reg::FULL_CHARGE_REQUEST_DAYS => settings::get().full_charge_request_days,
            reg::DAYS_SINCE_FULL => match full_charge::SINCE_FULL_SECS.load(Ordering::Relaxed) {
                u32::MAX => 0xFFFF,
                s => (s / 86_400).min(0xFFFE) as u16,
            },
            reg::REQUEST_ACTIVE => full_charge::REQUEST_ACTIVE.load(Ordering::Relaxed) as u16,
            reg::MANUAL_REQUEST => full_charge::MANUAL_REQUEST.load(Ordering::Relaxed) as u16,
            reg::DVCC_PHASE => dvcc_log::PHASE.load(Ordering::Relaxed),
            reg::FLOAT_REASON => dvcc_log::FLOAT_REASON.load(Ordering::Relaxed),
            reg::BANK_MODE => settings::bank_byte() as u16,
            reg::BANK_SLOTS => settings::bank_slots() as u16,
            reg::UART4_BAUD => (settings::uart4_baud() / 100) as u16,
            reg::IR_MODE => crate::charge::ccl::IR_MODE.load(Ordering::Relaxed) as u16,
            reg::COLD_MODE => crate::charge::ccl::COLD_MODE.load(Ordering::Relaxed) as u16,
            a @ reg::FW_VERSION..=0xA00F => crate::fw_version_words()[(a - reg::FW_VERSION) as usize],
            reg::INVERTER => crate::power::shutdown::inverter_word(),
            a if a >= reg::BANK_STATUS => bank.as_ref().map_or(0, |s| bank_word(s, a - reg::BANK_STATUS)),
            _ => 0,
        };
        data[2 * k..2 * k + 2].copy_from_slice(&v.to_be_bytes());
    }
    Ok(2 * count as usize)
}

/// Word `off` of the bank status and system block ([`reg::BANK_STATUS`],
/// [`reg::BANK_FIELDS`]); all 0 with bank mode off.
fn bank_word(s: &bank_link::Status, off: u16) -> u16 {
    if !s.on {
        return 0;
    }
    let hi = |v: u32| (v >> 16) as u16;
    let lo = |v: u32| v as u16;
    let fields = reg::BANK_FIELDS - reg::BANK_STATUS;
    match off {
        0 => s.role,
        1 => s.address as u16,
        2..=5 => (s.name >> (16 * (5 - off))) as u16,
        6 => s.master as u16,
        7 => s.online as u16,
        8 => s.offline as u16,
        9 => hi(s.epoch),
        10 => lo(s.epoch),
        11 => hi(s.crc),
        12 => lo(s.crc),
        13 => hi(s.system_id),
        14 => lo(s.system_id),
        15 => s.flags,
        16 => s.write,
        17 => s.cvl_10mv,
        18 => s.ccl_da,
        19 => s.dcl_da,
        20 => s.soc_permille,
        21 => s.alarms,
        22 => s.link,
        23 => s.link_state,
        24 => s.link_errors,
        25 => s.link_collisions,
        o if o >= fields => s.fields.get((o - fields) as usize).copied().unwrap_or(0),
        _ => 0,
    }
}

/// Word `off` of the SOC learning block ([`reg::SOC_LEARNED`]).
fn soc_learned_word(r: &crate::soc::learn::Record, restored: u16, off: u16) -> u16 {
    use crate::soc::learn::flag;
    let s16 = |v: i64| v.clamp(i16::MIN as i64 + 1, i16::MAX as i64) as i16 as u16;
    let open = r.flags & flag::INTERVAL != 0;
    match off {
        0 => 1,
        1 => r.drain_ma,
        2 => r.drain_estimates,
        3 => r.last_estimate_ma as u16,
        4 => r.last_error_10mah as u16,
        5 => r.last_interval_h10,
        6 => open as u16,
        7 if open => (r.interval_secs / 360).min(0xFFFF) as u16,
        8 if open => s16(r.interval_charge_mah as i64 / 10),
        9 if open => (r.interval_discharge_mah / 1000).min(0xFFFF) as u16,
        0xA => r.capacity_estimates,
        0xB => r.last_capacity_ah100,
        0xC => r.anchor_soc,
        0xD if r.anchor_soc != crate::soc::learn::NO_ANCHOR => s16(r.anchor_since_mah as i64 / 10),
        0xF => restored,
        _ => 0,
    }
}

/// Word `off` of the learned block ([`reg::LEARNED`]).
fn learned_word(l: &crate::outputs::balance_learn::Learned, off: u16) -> u16 {
    let c = (off & 0xF) as usize;
    match off {
        0 => 1,
        1 => l.cells as u16,
        2 => l.r_windows,
        3 => l.charges,
        4 => l.pairs,
        5 => l.balance_ma,
        6 => (l.last_charge_epoch >> 16) as u16,
        7 => l.last_charge_epoch as u16,
        8 => l.r_abs_windows,
        9 => l.r_abs_last_uohm,
        0xA => l.r_abs_last_deci_c as u16,
        0x10..=0x1F => l.r_uohm[c] as u16,
        0x20..=0x2F => l.lag_mah[c],
        0x30..=0x3F => l.bleed_min[c],
        0x40..=0x4F => l.leak_ua[c] as u16,
        0x50..=0x57 => l.r_abs_uohm[c],
        0x58..=0x5F => l.r_abs_count[c - 8] as u16,
        _ => 0,
    }
}

/// An FC10 write ([`write`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Write {
    /// 0xA000: new settings.
    Settings(settings::Settings),
    /// 0xA003: start (`true`) or stop a manual full-charge trigger.
    ManualRequest(bool),
    /// 0xA006: the bank byte (`settings::bank_byte_ok`), from the next start.
    BankMode(u8),
    /// 0xA007: the RS485 bank's slots (`settings::slots_ok`), from the next start.
    BankSlots(u8),
    /// 0xA008: the UART4 baud (from the next start).
    Uart4Baud(u32),
    /// 0xA009: what replaces the backstop on the raw voltage (`charge::ccl::IrMode`).
    IrMode(u8),
    /// 0xA00A: the cold limit on (0) or off (1).
    ColdMode(u8),
    /// 0xA00B: forget the learned resistances.
    ResetResistance,
    /// 0xA0DE: "in service since", days since 2000 (0 not set).
    InService(u16),
    /// A system block field (0xA030 + field, or 0xA000 in bank mode): to
    /// the bank's master (`bank_link::queue_write`).
    BankField(u8, u16),
}

/// An FC10 write of one register: 0xA000 (0..365), 0xA003 (0 or 1),
/// 0xA006 (`settings::bank_byte_ok`), 0xA007 (0, 2-16), 0xA008 (192 or
/// 1152), 0xA009 (0-3), 0xA00A (0 or 1), 0xA00B (1), 0xA0DE (0-36524), and in bank mode
/// 0xA031..0xA03C. (Not over BLE: `handler::refuse_on_port`.)
/// The write, or the exception code (02 for another address or count, 03
/// for a value out of bounds, 06 while a bank write still waits).
pub fn write(addr: u16, count: u16, data: &[u8]) -> Result<Write, u8> {
    use super::map::exception::ILLEGAL_DATA_ADDRESS;
    if count != 1 || data.len() < 2 {
        return Err(ILLEGAL_DATA_ADDRESS);
    }
    write_in(addr, data, &bank_link::STATUS.get(), bank_link::WRITE.with(|w| w.is_some()))
}

/// [`write`] with the bank status and whether a bank write is still
/// waiting (`bank_link::WRITE`), for the tests.
fn write_in(addr: u16, data: &[u8], bank: &bank_link::Status, busy: bool) -> Result<Write, u8> {
    use super::map::exception::{ILLEGAL_DATA_ADDRESS, ILLEGAL_DATA_VALUE};
    let v = u16::from_be_bytes([data[0], data[1]]);
    let bank_write = |field: u8, v: u16| bank_write(bank, busy, field, v);
    match addr {
        // In bank mode the full-charge request days are the bank's (block
        // field 2): the write goes to the master, as 0xA032.
        reg::FULL_CHARGE_REQUEST_DAYS if bank.on => bank_write(crate::bank::sysconfig::field::FULL_CHARGE_REQUEST_DAYS, v),
        reg::FULL_CHARGE_REQUEST_DAYS => {
            let s = settings::Settings { full_charge_request_days: v };
            if s.valid() { Ok(Write::Settings(s)) } else { Err(ILLEGAL_DATA_VALUE) }
        }
        reg::MANUAL_REQUEST if v <= 1 => Ok(Write::ManualRequest(v == 1)),
        reg::MANUAL_REQUEST => Err(ILLEGAL_DATA_VALUE),
        reg::BANK_MODE if settings::bank_byte_ok(v) => Ok(Write::BankMode(v as u8)),
        reg::BANK_SLOTS if settings::slots_ok(v) => Ok(Write::BankSlots(v as u8)),
        reg::BANK_MODE | reg::BANK_SLOTS => Err(ILLEGAL_DATA_VALUE),
        reg::UART4_BAUD if settings::UART4_BAUDS.contains(&(v as u32 * 100)) => Ok(Write::Uart4Baud(v as u32 * 100)),
        reg::UART4_BAUD => Err(ILLEGAL_DATA_VALUE),
        reg::IR_MODE if crate::charge::ccl::IrMode::from_u8(v as u8).is_some() && v <= 3 => Ok(Write::IrMode(v as u8)),
        reg::COLD_MODE if v <= 1 => Ok(Write::ColdMode(v as u8)),
        reg::RESET_RESISTANCE if v == 1 => Ok(Write::ResetResistance),
        reg::IR_MODE | reg::COLD_MODE | reg::RESET_RESISTANCE => Err(ILLEGAL_DATA_VALUE),
        // Days since 2000: 0 (not set) or from 2000 to 2099.
        reg::IN_SERVICE if v <= 36_524 => Ok(Write::InService(v)),
        reg::IN_SERVICE => Err(ILLEGAL_DATA_VALUE),
        // Field 0 (the layout version) is read only.
        a if bank.on && a > reg::BANK_FIELDS && a < reg::END => bank_write((a - reg::BANK_FIELDS) as u8, v),
        _ => Err(ILLEGAL_DATA_ADDRESS),
    }
}

/// A write of a system block field: exception 03 for a value the block
/// would not take, 06 while the last write still waits for the CAN task.
fn bank_write(bank: &bank_link::Status, busy: bool, field: u8, v: u16) -> Result<Write, u8> {
    use super::map::exception::{ILLEGAL_DATA_VALUE, SLAVE_BUSY};
    if !bank_link::write_ok(bank, field, v) {
        Err(ILLEGAL_DATA_VALUE)
    } else if busy {
        Err(SLAVE_BUSY)
    } else {
        Ok(Write::BankField(field, v))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::modbus::map::exception::{ILLEGAL_DATA_ADDRESS, ILLEGAL_DATA_VALUE};

    #[test]
    fn read_settings_and_status() {
        let _l = crate::shared::test_statics(); // full_charge, dvcc_log, the settings in force
        let mut d = [0u8; 8];
        full_charge::SINCE_FULL_SECS.store(3 * 86_400 + 5, Ordering::Relaxed);
        full_charge::REQUEST_ACTIVE.store(true, Ordering::Relaxed);
        full_charge::MANUAL_REQUEST.store(true, Ordering::Relaxed);
        assert_eq!(read(0xA000, 4, &mut d), Ok(8));
        let days = settings::get().full_charge_request_days;
        assert_eq!(&d[..8], &[(days >> 8) as u8, days as u8, 0, 3, 0, 1, 0, 1]);
        full_charge::MANUAL_REQUEST.store(false, Ordering::Relaxed);
        dvcc_log::PHASE.store(1, Ordering::Relaxed);
        dvcc_log::FLOAT_REASON.store(4, Ordering::Relaxed);
        let mut d6 = [0u8; 12];
        assert_eq!(read(0xA000, 6, &mut d6), Ok(12));
        assert_eq!(&d6[8..], &[0, 1, 0, 4]);
        assert_eq!(read(0xA001, 1, &mut d), Ok(2));
        assert_eq!(&d[..2], &[0, 3]);
        assert_eq!(read(0xA008, 1, &mut d), Ok(2));
        assert!([192, 1152].contains(&u16::from_be_bytes([d[0], d[1]])), "the UART4 baud / 100");
        full_charge::SINCE_FULL_SECS.store(u32::MAX, Ordering::Relaxed);
        full_charge::REQUEST_ACTIVE.store(false, Ordering::Relaxed);
        assert_eq!(read(0xA001, 2, &mut d), Ok(4));
        assert_eq!(&d[..4], &[0xFF, 0xFF, 0, 0]);
        for (a, n) in [(0xA000, 0), (0xA000, 0x3E), (0xA03D, 1), (0x9FFF, 1)] {
            assert_eq!(read(a, n, &mut d), Err(ILLEGAL_DATA_ADDRESS), "{a:#x} n={n}");
        }
    }

    /// 0xA00C-0xA00F: the version from Cargo.toml, read only; also in a
    /// read of 0xA000 x 16 (batlog's).
    #[test]
    fn read_the_version() {
        let _l = crate::shared::test_statics();
        let mut d = [0u8; 32];
        assert_eq!(read(0xA00C, 4, &mut d), Ok(8));
        let [major, minor] = crate::FW_VERSION;
        let flags = crate::fw_flags() as u8;
        assert_eq!(&d[..8], &[0, major, 0, minor, 0, crate::FW_VERSION_PATCH, 0, flags]);
        assert_eq!(read(0xA000, 16, &mut d), Ok(32));
        assert_eq!(&d[24..32], &[0, major, 0, minor, 0, crate::FW_VERSION_PATCH, 0, flags]);
        let off = bank_link::Status::default();
        for a in 0xA00C..=0xA00F {
            assert_eq!(write_in(a, &[0, 1], &off, false), Err(ILLEGAL_DATA_ADDRESS), "{a:#x}");
        }
    }

    /// The charge limit's modes and reset (0xA009-0xA00B) and its report
    /// block (0xA060).
    #[test]
    fn charge_limit_registers() {
        let _l = crate::shared::test_statics(); // ccl::REPORT
        let off = bank_link::Status::default();
        let w = |a: u16, v: u16| write_in(a, &v.to_be_bytes(), &off, false);
        assert_eq!(w(0xA009, 3), Ok(Write::IrMode(3)));
        assert_eq!(w(0xA009, 4), Err(ILLEGAL_DATA_VALUE));
        assert_eq!(w(0xA00A, 1), Ok(Write::ColdMode(1)));
        assert_eq!(w(0xA00A, 2), Err(ILLEGAL_DATA_VALUE));
        assert_eq!(w(0xA00B, 1), Ok(Write::ResetResistance));
        assert_eq!(w(0xA00B, 0), Err(ILLEGAL_DATA_VALUE));
        let mut d = [0u8; 0x80];
        assert_eq!(read(0xA009, 3, &mut d), Ok(6));
        assert_eq!(&d[..6], &[0, 0, 0, 0, 0, 0], "auto, cold on, reset reads 0");
        let mut words = [0u16; crate::charge::ccl::REPORT_LEN];
        words[0] = 1;
        words[0x47] = 0xBEEF;
        crate::charge::ccl::REPORT.set(words);
        let mut d = [0u8; 0x90];
        assert_eq!(read(0xA060, 0x48, &mut d), Ok(0x90));
        assert_eq!((&d[..2], &d[0x8E..0x90]), (&[0, 1][..], &[0xBE, 0xEF][..]));
        assert_eq!(read(0xA0A7, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(0xA05F, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        crate::charge::ccl::REPORT.set([0; crate::charge::ccl::REPORT_LEN]);
    }

    #[test]
    fn read_the_soc_learned_block() {
        let _l = crate::shared::test_statics(); // learn::REPORT, RESTORED
        use crate::soc::learn::{flag, Record, REPORT, RESTORED};
        REPORT.set(Record {
            flags: flag::INTERVAL,
            drain_ma: 47,
            drain_estimates: 6,
            last_estimate_ma: 52,
            last_error_10mah: -31,
            last_interval_h10: 243,
            capacity_estimates: 2,
            last_capacity_ah100: 28_760,
            anchor_soc: 1000,
            anchor_since_mah: -95_432,
            interval_charge_mah: 1_234,
            interval_secs: 30 * 3600,
            interval_discharge_mah: 150_400,
            ..Record::DEFAULT
        });
        RESTORED.store(3, Ordering::Relaxed);
        let mut d = [0u8; 32];
        assert_eq!(read(0xA040, 0x10, &mut d), Ok(32));
        let w = |k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        assert_eq!((0..16).map(w).collect::<Vec<_>>(), [
            1, 47, 6, 52, (-31i16) as u16, 243, 1, 300, 123, 150, 2, 28_760, 1000, (-9543i16) as u16, 0, 3
        ]);
        // No interval, no anchor, no estimate yet.
        REPORT.set(Record::DEFAULT);
        assert_eq!(read(0xA040, 0x10, &mut d), Ok(32));
        let w = |k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        assert_eq!((w(1), w(3), w(4), w(6), w(7), w(0xC), w(0xD)), (50, 0x8000, 0x8000, 0, 0, 0xFFFF, 0));
        assert_eq!(read(0xA04F, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(0xA03C, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        RESTORED.store(0, Ordering::Relaxed);
    }

    /// The SOH block (0xA050): the published report, within its block.
    #[test]
    fn read_the_soh_block() {
        let _l = crate::shared::test_statics(); // soh::REPORT, RESTORED
        use crate::soc::soh::{Report, Soh, REPORT, RESTORED};
        let mut s = Soh::new(29_000);
        for (k, mah) in [280_000, 282_000, 279_000].into_iter().enumerate() {
            s.estimate(mah, 290_000, 180, 230, 800, Some(1000 + k as u32));
        }
        REPORT.set(Report::new(&s, crate::soc::soh::equivalent_cycles(5213, 29_000), Some(1000 + 86_400)));
        RESTORED.store(2, Ordering::Relaxed);
        let mut d = [0u8; 32];
        assert_eq!(read(0xA050, 0x10, &mut d), Ok(32));
        let w = |k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        assert_eq!((0..16).map(w).collect::<Vec<_>>(), [
            1, 965, 1, 988, 965, 27_985, 3, 3, 0, 27_898, 180, 0, 0, 0, 0, 2
        ]);
        assert_eq!(read(0xA05F, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(0xA04F, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(0xA05F, 1, &mut d), Ok(2));
        REPORT.set(Report::DEFAULT);
        RESTORED.store(0, Ordering::Relaxed);
    }

    /// The SOH's parts (0xA0C0): the published report, within its block;
    /// 0xA0DE ("in service since") is the one word written.
    #[test]
    fn read_the_soh_parts() {
        let _l = crate::shared::test_statics(); // soh::REPORT, RESTORED_F
        use crate::soc::soh::{Report, Soh, REPORT, RESTORED_F};
        use crate::soc::step::Done;
        let mut s = Soh::new(29_000);
        for k in 0..3 {
            s.step_done(&Done { q_top: 340 + k, temp_01c: 200, current_da: 75 }, Some(1000 + k as u32), 988);
        }
        s.f.cal.in_service = 9000;
        s.f.band_base[2] = 1189;
        let mut r = Report::new(&s, 179, Some(1000 + 86_400));
        r.confidence = 0x22;
        r.growth.band[2] = 1050;
        REPORT.set(r);
        RESTORED_F.store(2, Ordering::Relaxed);
        let mut d = [0u8; 96];
        assert_eq!(read(0xA0C0, 0x30, &mut d), Ok(96));
        let w = |k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        // The target: the prior (988 - 351) + the median 351 (at 25 °C).
        assert_eq!((w(0), w(1), w(3), w(5), w(8), w(9), w(0xA), w(0xB)), (1, 28_652, 3, 0, 200, 75, 0, 3));
        assert_eq!((w(0x1D), w(0x1E), w(0x1F), w(0x22), w(0x2A)), (0x22, 9000, 2, 1050, 1189));
        assert_eq!(read(0xA0EF, 1, &mut d), Ok(2));
        for (a, n) in [(0xA0EF, 2), (0xA0BF, 2), (0xA0F0, 1)] {
            assert_eq!(read(a, n, &mut d), Err(ILLEGAL_DATA_ADDRESS), "{a:#x} n={n}");
        }
        REPORT.set(Report::DEFAULT);
        RESTORED_F.store(0, Ordering::Relaxed);
        let off = bank_link::Status::default();
        assert_eq!(write_in(0xA0DE, &[0x23, 0x28], &off, false), Ok(Write::InService(9000)));
        assert_eq!(write_in(0xA0DE, &[0, 0], &off, false), Ok(Write::InService(0)));
        assert_eq!(write_in(0xA0DE, &[0x8E, 0xAD], &off, false), Err(ILLEGAL_DATA_VALUE));
        assert_eq!(write_in(0xA0DD, &[0, 1], &off, false), Err(ILLEGAL_DATA_ADDRESS));
    }

    #[test]
    fn read_the_learned_block() {
        let _l = crate::shared::test_statics(); // balance_learn::REPORT
        use crate::outputs::balance_learn::{Learned, REPORT};
        let mut l = Learned { cells: 16, r_windows: 5, charges: 2, balance_ma: 48, last_charge_epoch: 0x0102_0304, ..Learned::EMPTY };
        l.r_uohm[0] = -120;
        l.lag_mah[15] = 1160;
        l.r_abs_windows = 12;
        l.r_abs_last_uohm = 644;
        l.r_abs_last_deci_c = -15;
        l.r_abs_uohm[2] = 960;
        l.r_abs_count[2] = 9;
        REPORT.set(l);
        let mut d = [0u8; 192];
        assert_eq!(read(0xA100, 0x50, &mut d), Ok(160));
        let w = |d: &[u8], k: usize| u16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
        assert_eq!([0, 1, 2, 3, 5, 6, 7].map(|k| w(&d, k)), [1, 16, 5, 2, 48, 0x0102, 0x0304]);
        assert_eq!((w(&d, 0x10) as i16, w(&d, 0x11), w(&d, 0x2F), w(&d, 0x20)), (-120, 0x8000, 1160, 0xFFFF));
        assert_eq!((w(&d, 8), w(&d, 9), w(&d, 0xA) as i16, w(&d, 0xB)), (12, 644, -15, 0));
        // The temperature bands, also read on their own.
        assert_eq!(read(0xA150, 0x10, &mut d), Ok(32));
        assert_eq!((w(&d, 0), w(&d, 2), w(&d, 8), w(&d, 10), w(&d, 15)), (0, 960, 0, 9, 0));
        assert_eq!(read(0xA100, 0x60, &mut d), Ok(192));
        assert_eq!(read(0xA15F, 2, &mut d), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(0xA002, 0x100, &mut [0u8; 512]), Err(ILLEGAL_DATA_ADDRESS));
        REPORT.set(Learned::EMPTY);
    }

    #[test]
    fn write_one_register_in_bounds() {
        let days = |r: Result<Write, u8>| match r {
            Ok(Write::Settings(s)) => Ok(s.full_charge_request_days),
            Ok(w) => panic!("{w:?}"),
            Err(e) => Err(e),
        };
        assert_eq!(days(write(0xA000, 1, &[0, 30])), Ok(30));
        assert_eq!(days(write(0xA000, 1, &[0, 0])), Ok(0));
        assert_eq!(write(0xA000, 1, &[0x01, 0x6E]), Err(ILLEGAL_DATA_VALUE)); // 366
        assert_eq!(write(0xA003, 1, &[0, 1]), Ok(Write::ManualRequest(true)));
        assert_eq!(write(0xA003, 1, &[0, 0]), Ok(Write::ManualRequest(false)));
        assert_eq!(write(0xA003, 1, &[0, 2]), Err(ILLEGAL_DATA_VALUE));
        for a in [0xA001, 0xA002, 0xA004, 0xA005, 0xA00C, 0xA010, 0xA030, 0xA032] {
            assert_eq!(write(a, 1, &[0, 1]), Err(ILLEGAL_DATA_ADDRESS), "{a:#x}");
        }
        // The link this build carries: RS485 (3), or CAN (1) with `bank-can`.
        let (built, other) = if cfg!(feature = "bank-can") { (1, 0b011) } else { (0b011, 1) };
        assert_eq!(write(0xA006, 1, &[0, built]), Ok(Write::BankMode(built)));
        assert_eq!(write(0xA006, 1, &[0, 0]), Ok(Write::BankMode(0)));
        assert_eq!(write(0xA006, 1, &[0, other]), Err(ILLEGAL_DATA_VALUE), "the other build's link");
        assert_eq!(write(0xA006, 1, &[0, 2]), Err(ILLEGAL_DATA_VALUE));
        assert_eq!(write(0xA006, 1, &[0, 0b111]), Err(ILLEGAL_DATA_VALUE), "no link 3");
        assert_eq!(write(0xA006, 1, &[0, 0b1001]), Err(ILLEGAL_DATA_VALUE), "reserved bits");
        assert_eq!(write(0xA007, 1, &[0, 8]), Ok(Write::BankSlots(8)));
        assert_eq!(write(0xA007, 1, &[0, 1]), Err(ILLEGAL_DATA_VALUE));
        assert_eq!(write(0xA008, 1, &1152u16.to_be_bytes()), Ok(Write::Uart4Baud(115_200)));
        assert_eq!(write(0xA008, 1, &192u16.to_be_bytes()), Ok(Write::Uart4Baud(19_200)));
        for v in [0u16, 1, 384, 576, 1153] {
            assert_eq!(write(0xA008, 1, &v.to_be_bytes()), Err(ILLEGAL_DATA_VALUE), "{v}");
        }
        assert_eq!(write(0xA000, 2, &[0, 1, 0, 0]), Err(ILLEGAL_DATA_ADDRESS));
    }

    fn bank_on() -> bank_link::Status {
        bank_link::Status {
            on: true,
            role: 4,
            address: 3,
            modbus_address: 3,
            name: 0x0102_0304_0506_0708,
            master: 3,
            online: 2,
            offline: 1,
            system_id: 0xAABB_CCDD,
            epoch: 0x0001_0002,
            crc: 0x1122_3344,
            flags: bank_link::flag::CONFIG_REPLACED,
            write: bank_link::write_code::DONE,
            cvl_10mv: 5520,
            ccl_da: 1600,
            dcl_da: 2000,
            soc_permille: 875,
            fields: crate::bank::sysconfig::DEFAULTS,
            alarms: bank_link::alarm_bit::UNSAVED | bank_link::alarm_bit::CANNOT_CLAIM,
            link: 1,
            link_state: 0x0101,
            link_errors: 16,
            link_collisions: 7,
        }
    }

    #[test]
    fn the_bank_status_words() {
        let s = bank_on();
        let words: Vec<u16> = (0..0x2D).map(|o| bank_word(&s, o)).collect();
        assert_eq!(&words[..0x16], &[
            4, 3, 0x0102, 0x0304, 0x0506, 0x0708, 3, 2, 1, 0x0001, 0x0002, 0x1122, 0x3344, 0xAABB, 0xCCDD,
            1, 2, 5520, 1600, 2000, 875, 5,
        ]);
        assert_eq!(&words[0x16..0x1A], &[1, 0x0101, 16, 7], "the link: RS485 #2, active with an echo, errors, collisions");
        assert!(words[0x1A..0x20].iter().all(|w| *w == 0));
        assert_eq!(&words[0x20..], &crate::bank::sysconfig::DEFAULTS);
        let off = bank_link::Status { on: false, ..s };
        assert!((0..0x2D).all(|o| bank_word(&off, o) == 0), "bank mode off: zeros");
    }

    #[test]
    fn bank_writes_go_to_the_master() {
        use crate::bank::sysconfig::field;
        let s = bank_on();
        assert_eq!(write_in(0xA000, &[0, 30], &s, false), Ok(Write::BankField(field::FULL_CHARGE_REQUEST_DAYS, 30)));
        assert_eq!(write_in(0xA032, &[0, 30], &s, false), Ok(Write::BankField(field::FULL_CHARGE_REQUEST_DAYS, 30)));
        assert_eq!(write_in(0xA033, &3500u16.to_be_bytes(), &s, false), Ok(Write::BankField(field::ABSORPTION_CELL_MV, 3500)));
        assert_eq!(write_in(0xA039, &2000u16.to_be_bytes(), &s, false), Ok(Write::BankField(field::BANK_CCL_CAP_DA, 2000)));
        assert_eq!(write_in(0xA000, &[0x01, 0x6E], &s, false), Err(ILLEGAL_DATA_VALUE), "366 days");
        assert_eq!(write_in(0xA034, &3500u16.to_be_bytes(), &s, false), Err(ILLEGAL_DATA_VALUE), "float above absorption");
        assert_eq!(write_in(0xA030, &[0, 1], &s, false), Err(ILLEGAL_DATA_ADDRESS), "the version");
        assert_eq!(write_in(0xA03C, &[0, 10], &s, false), Ok(Write::BankField(field::LIMITER_CURRENT_A, 10)));
        assert_eq!(write_in(0xA03C, &[0, 101], &s, false), Err(ILLEGAL_DATA_VALUE), "limiter above 100 A");
        assert_eq!(write_in(0xA03D, &[0, 1], &s, false), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(write_in(0xA032, &[0, 30], &s, true), Err(crate::comms::modbus::map::exception::SLAVE_BUSY));
        // Bank mode off: 0xA000 is the pack's own setting.
        let off = bank_link::Status { on: false, ..s };
        assert!(matches!(write_in(0xA000, &[0, 30], &off, false), Ok(Write::Settings(_))));
    }
}

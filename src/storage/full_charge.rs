//! The time of the last full charge, kept across restarts (not in C).
//!
//! DVCC asks for a full charge (long absorption, `dvcc::LONG_ABSORPTION_SECS`)
//! when none happened for `can::limits::FULL_CHARGE_INTERVAL_DAYS`. Its counter
//! lived in RAM only, so every restart or firmware update started the
//! interval again. Now the RTC time of each full charge is written to the
//! EEPROM, and at start-up the counter resumes from it.
//!
//! **Where:** 8 bytes at EEPROM address 80, the unused tail of history slot
//! 0 (slots are 128 bytes, C and Rust write 80-byte records,
//! `history::RECORD_BYTES`). C never reads or writes those bytes.
//! **Format:** "FC", the time as seconds since 2000-01-01 (u32 LE), a
//! check byte (XOR of the six bytes before it ^ 0x5A), 0.
//!
//! Without a valid record, or with the RTC behind it, the counter starts at
//! 0 and that start is saved as the record ([`restore`]): until the first
//! full charge the count then runs from the first start, and restarts no
//! longer begin it again (before, a pack that never reached full and
//! restarted now and then never got to the request). Not with a clock
//! before [`START_FLOOR`]: that clock was reset (C writes 2021-09-07,
//! `rtc::DEFAULT_TIME`), and a start saved with it would make the request
//! go out at once when the clock is set right.
//!
//! A request can also be started manually (Modbus 0xA003,
//! [`command_request`]): the CAN task, which owns DVCC, takes it.

use crate::storage::rtc::{bcd2bin, BcdTime};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

/// 2026-01-01 00:00 in seconds since 2000: an RTC before it was reset.
pub const START_FLOOR: u32 = 9_497 * 86_400;

/// EEPROM address of the record.
pub const EEPROM_ADDR_OFFSET: u16 = 80;
pub const RECORD_LEN: usize = 8;

/// Seconds since the last full charge, from the EEPROM at start-up, for the
/// CAN task to take once. `u32::MAX`: not known yet.
static RESTORE: AtomicU32 = AtomicU32::new(u32::MAX);
/// A full charge just ended: the EEPROM task writes the time.
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);

/// Published by the CAN task every second for Modbus 0xA001 / 0xA002
/// (`comms::modbus::openseplos`): DVCC's seconds since the last full charge
/// (`u32::MAX` while DVCC does not run), and whether it asks the inverter
/// for one now.
pub static SINCE_FULL_SECS: AtomicU32 = AtomicU32::new(u32::MAX);
pub static REQUEST_ACTIVE: AtomicBool = AtomicBool::new(false);

/// A manual full-charge trigger, from Modbus 0xA003 for the CAN task:
/// 0 none, 1 stop, 2 start.
static REQUEST_CMD: AtomicU8 = AtomicU8::new(0);
/// Published by the CAN task: a manual trigger is pending (0xA003
/// reads it; DVCC's `manual_request`).
pub static MANUAL_REQUEST: AtomicBool = AtomicBool::new(false);

/// Start (`true`) or stop a manual full-charge trigger.
pub fn command_request(on: bool) {
    REQUEST_CMD.store(1 + on as u8, Ordering::Release);
}

/// The last request command, once.
pub fn take_request_cmd() -> Option<bool> {
    match REQUEST_CMD.swap(0, Ordering::AcqRel) {
        0 => None,
        c => Some(c == 2),
    }
}

pub fn set_restore(secs: u32) {
    RESTORE.store(secs.min(u32::MAX - 1), Ordering::Release);
}

/// The restored count, once (`None` before the EEPROM was read, or after).
pub fn take_restore() -> Option<u32> {
    match RESTORE.swap(u32::MAX, Ordering::AcqRel) {
        u32::MAX => None,
        s => Some(s),
    }
}

/// Seconds since 2000-01-01 00:00 for an RTC time (BCD: sec, min, hour,
/// weekday, day, month, year 00-99 = 2000-2099). `None` if invalid.
pub fn epoch_secs(t: &BcdTime) -> Option<u32> {
    let (s, mi, h) = (bcd2bin(t[0])? as u32, bcd2bin(t[1])? as u32, bcd2bin(t[2])? as u32);
    let (d, mo, y) = (bcd2bin(t[4])? as u32, bcd2bin(t[5])? as u32, bcd2bin(t[6])? as u32);
    if s > 59 || mi > 59 || h > 23 || d == 0 || d > 31 || mo == 0 || mo > 12 || y > 99 {
        return None;
    }
    const DAYS_BEFORE: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    let leap_days = (y + 3) / 4; // leap years 2000..y-1 (2000 is one)
    let mut days = y * 365 + leap_days + DAYS_BEFORE[mo as usize - 1] + d - 1;
    if mo > 2 && y % 4 == 0 {
        days += 1;
    }
    Some(((days * 24 + h) * 60 + mi) * 60 + s)
}

use crate::storage::check_byte as check;

pub fn encode(stamp: u32) -> [u8; RECORD_LEN] {
    let mut r = [0u8; RECORD_LEN];
    r[..2].copy_from_slice(b"FC");
    r[2..6].copy_from_slice(&stamp.to_le_bytes());
    r[6] = check(&r[..6]);
    r
}

pub fn decode(r: &[u8; RECORD_LEN]) -> Option<u32> {
    (&r[..2] == b"FC" && r[6] == check(&r[..6])).then(|| u32::from_le_bytes([r[2], r[3], r[4], r[5]]))
}

/// At start-up: the seconds since the full charge in `record` at time
/// `now`, and whether to save `now` as the record (the count starts here).
/// 0 and save without a valid record or with the clock behind it; 0 and no
/// save without a valid time or with one before [`START_FLOOR`].
pub fn restore(record: &[u8; RECORD_LEN], now: &BcdTime) -> (u32, bool) {
    match (decode(record), epoch_secs(now)) {
        (Some(stamp), Some(now)) if now >= stamp => (now - stamp, false),
        (_, Some(now)) => (0, now >= START_FLOOR),
        (_, None) => (0, false),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn epoch() {
        assert_eq!(epoch_secs(&[0, 0, 0, 6, 0x01, 0x01, 0x00]), Some(0));
        // 2000-03-01: 31 + 29 days.
        assert_eq!(epoch_secs(&[0, 0, 0, 3, 0x01, 0x03, 0x00]), Some(60 * 86_400));
        // 2026-11-26 12:34:56 (Unix 1795696496 - 946684800).
        assert_eq!(epoch_secs(&[0x56, 0x34, 0x12, 4, 0x26, 0x11, 0x26]), Some(1_795_696_496 - 946_684_800));
        assert_eq!(epoch_secs(&[0, 0, 0x24, 0, 1, 1, 0]), None);
    }

    #[test]
    fn record_round_trip_and_restore() {
        assert_eq!(epoch_secs(&[0, 0, 0, 4, 0x01, 0x01, 0x26]), Some(START_FLOOR));
        let then = [0, 0, 0x12, 1, 0x10, 0x11, 0x26];
        let rec = encode(epoch_secs(&then).unwrap());
        assert_eq!(&rec[..2], b"FC");
        assert_eq!(restore(&rec, &[0, 0, 0x12, 1, 0x24, 0x11, 0x26]), (14 * 86_400, false));
        // Clock behind the record, reset to C's 2021 default: 0, no save
        // (set right, the clock makes the record count again).
        assert_eq!(restore(&rec, &crate::storage::rtc::DEFAULT_TIME), (0, false));
        // Clock set back, still a real time: the count starts now.
        assert_eq!(restore(&rec, &[0, 0, 0x12, 1, 0x09, 0x11, 0x26]), (0, true));
        // Erased EEPROM, a history record's bytes, a bad check byte: the
        // count starts now, and is saved.
        assert_eq!(restore(&[0xFF; 8], &then), (0, true));
        let mut bad = rec;
        bad[3] ^= 1;
        assert_eq!(restore(&bad, &then), (0, true));
        // No record and a reset clock: 0, no save.
        assert_eq!(restore(&[0xFF; 8], &crate::storage::rtc::DEFAULT_TIME), (0, false));
        assert_eq!(restore(&rec, &[0; 7]), (0, false));
    }

    #[test]
    fn restore_once() {
        set_restore(42);
        assert_eq!(take_restore(), Some(42));
        assert_eq!(take_restore(), None);
    }

    #[test]
    fn request_command_once() {
        assert_eq!(take_request_cmd(), None);
        command_request(true);
        assert_eq!(take_request_cmd(), Some(true));
        assert_eq!(take_request_cmd(), None);
        command_request(true);
        command_request(false); // the last one counts
        assert_eq!(take_request_cmd(), Some(false));
    }
}

//! History log, as C V1.43l keeps it (BMS-Studio "History" screen, Modbus
//! FC04 0x1600).
//!
//! **Storage.** Records sit in an I2C EEPROM (24C512-type, address 0xA0 =
//! 7-bit 0x50) on the PE2/PE3 bus shared with the RTC:
//! - a ring of [`SLOTS`] slots of [`SLOT_BYTES`] bytes, [`RECORD_BYTES`]
//!   used each;
//! - the ring state (count, head) is the first two u16 of the 12-byte block
//!   in the RTC SRAM at register 0x14, C RAM 0x200033B4;
//! - each slot's tail (bytes 80..128) is OpenSeplos's (C never touches
//!   it); the records there, most kept twice (`storage::copies`: copy 0
//!   where the record was before it had two, copy 1 in a page of its own;
//!   a sequence number and CRC-32 per copy, the newer valid one is used):
//!
//! | Slot (page) tail | Address | What |
//! |---|---|---|
//! | 0 | 80..88 | the last full charge (`full_charge`, one copy) |
//! | 0 | 88..104 | the settings (`settings`), copy 0 (88..96: the record older builds read) |
//! | 1-4 | 208, 336, 464, 592 (48 each) | the balancing record (`outputs::balance_learn`), copy 0's image |
//! | 5, 6 | 720, 848 (46 each) | the bank record (`bank_store`), its two slots |
//! | 7 | 976..1024 | the SOC learning's record (`soc::learn`), copy 0 |
//! | 8 | 1104..1152 | the charge limit's record (`charge::ccl::Record`), copy 0 |
//! | 9 | 1232..1248 | the settings, copy 1 |
//! | 10 | 1360..1408 | the SOC learning's record, copy 1 |
//! | 11 | 1488..1536 | the charge limit's record, copy 1 |
//! | 12-15 | 1616, 1744, 1872, 2000 (48 each) | the balancing record, copy 1's image |
//! | 16 | 2128..2136 | the balancing record, copy 0's trailer |
//! | 17 | 2256..2264 | the balancing record, copy 1's trailer |
//! | 18 | 2384..2432 | the SOH record (`soc::soh`), copy 0 |
//! | 19 | 2512..2560 | the SOH record, copy 1 |
//! | 20, 21 | 2640..2688, 2768..2816 | the SOH's features record (`soc::soh::Features`), copy 0, in two pieces |
//! | 22, 23 | 2896..2944, 3024..3072 | the SOH's features record, copy 1 |
//! | 0 (104..128), 24-511 | | free |
//!
//!   A record never crosses a page, and no page holds both copies of one
//!   (a write cut short in a page, or a chip that rewrites the whole page,
//!   harms one copy at most); `tests::eeprom_map` checks it.
//!
//! **Writing** (once a second, C main loop 0x08019F38, only with cfg+0xDA
//! bit4):
//! - when to write ([`Trigger`], C 0x0800EA98): every 3600 s, or as soon as
//!   the state/alarm snapshot changes;
//! - what to write ([`build_record`], C 0x08015468): time, state and alarm
//!   bytes, pack values, cells, temperatures;
//! - where ([`Ring::slot_addr`], C 0x08010850): at `head * 128`; then the
//!   ring and the RTC block are updated.
//!
//! **Reading** ([`Cursor::request`], C 0x080176AC):
//! - the register count is a command: 0x55AA = newest record, 0xAA55 = the
//!   one before;
//! - each reply carries the number of records still left (big-endian u32)
//!   in place of the record's first four bytes;
//! - exception 0x81 when there is nothing (more) to read, 5 when the EEPROM
//!   read fails;
//! - with cfg+0xDA bit4 clear the group answers "illegal function" (C
//!   0x0801205E).
//!
//! **Timed mode** (runtime+0x6A bit4, set by FC10 0x1504, C 0x0801245A;
//! [`Schedule`]):
//! - records every `interval` seconds while the time is after `start` and
//!   up to `end`, instead of hourly / on change;
//! - once the time is past `end`, bit4 is cleared and the normal mode
//!   resumes;
//! - like C, the schedule lives in RAM only (C 0x200034A0 + 7 / +0xE /
//!   +0x15): a reset ends it.

use crate::config::offsets::{cfg, rt};
use crate::config::status_bits::{ambient, current, request, soc_balance, state};
use core::sync::atomic::{AtomicU16, AtomicU32, Ordering};

use crate::storage::rtc::{bcd2bin, cmp_time, BcdTime, TimeSlot};

/// EEPROM I2C address (7-bit).
pub const EEPROM_ADDR: u8 = 0x50;
/// Ring size (records).
pub const SLOTS: u16 = 0x200;
/// Bytes per slot in the EEPROM.
pub const SLOT_BYTES: u16 = 128;
/// Bytes per record (C 0x2000402C + 8).
pub const RECORD_BYTES: usize = 80;
/// FC04 0x1600 register count: first (newest) record.
pub const CMD_FIRST: u16 = 0x55AA;
/// FC04 0x1600 register count: next (older) record.
pub const CMD_NEXT: u16 = 0xAA55;
/// Modbus exception: no (more) records.
pub const EXC_NO_HISTORY: u8 = 0x81;
/// Modbus exception: EEPROM read failed (C stores 5).
pub const EXC_READ_FAILED: u8 = 0x05;

const PERIOD_S: u16 = 3600;
const TEMP_PAD: u16 = 0x0AAB; // 0 °C in 0.1 K

/// Ring state (count, head), C 0x200033B4 +0 / +2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ring {
    /// Records stored, up to [`SLOTS`].
    pub count: u16,
    /// Next slot to write, 0..=[`SLOTS`] (0x200 aliases slot 0, as in C).
    pub head: u16,
}

impl Ring {
    /// EEPROM byte address of `slot`, as C (`slot << 7`, 16 bits).
    pub fn slot_addr(slot: u32) -> u16 {
        (slot << 7) as u16
    }

    /// After a record was written at [`Ring::head`] (C 0x0801568E).
    pub fn advance(&mut self) {
        self.count = if self.count < SLOTS { self.count + 1 } else { SLOTS };
        self.head = if self.head < SLOTS { self.head + 1 } else { 0 };
    }
}

/// The ring state shared between the persist task (writer, owner of the
/// bus) and the Modbus tasks (readers).
pub struct SharedRing {
    count: AtomicU16,
    head: AtomicU16,
}

impl SharedRing {
    pub const fn new() -> Self {
        Self { count: AtomicU16::new(0), head: AtomicU16::new(0) }
    }
    pub fn load(&self) -> Ring {
        Ring { count: self.count.load(Ordering::Acquire), head: self.head.load(Ordering::Acquire) }
    }
    pub fn store(&self, r: Ring) {
        self.head.store(r.head, Ordering::Release);
        self.count.store(r.count, Ordering::Release);
    }
}

pub static RING: SharedRing = SharedRing::new();

/// Modbus 0x1516 ("Running Data Clear"): the persist task empties the ring.
pub static CLEAR_REQ: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// The persist task saves the RTC block (ring state, capacities, discharge
/// counter) now instead of at its next 30 s save: after a Modbus clear, as
/// C saves it inside the command (0x080127EC, 0x08014652).
pub static SAVE_REQ: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Largest interval C accepts (s) when start <= end.
pub const MAX_INTERVAL_S: u16 = 14_400;

/// The timed-mode schedule (C 0x200034A0 + 7 / +0xE / +0x15).
pub struct Schedule {
    start: TimeSlot,
    end: TimeSlot,
    interval: AtomicU16,
}

impl Schedule {
    pub const fn new() -> Self {
        Self { start: TimeSlot::new(), end: TimeSlot::new(), interval: AtomicU16::new(0) }
    }
    pub fn store(&self, start: &BcdTime, end: &BcdTime, interval: u16) {
        self.start.store(start);
        self.end.store(end);
        self.interval.store(interval, Ordering::Release);
    }
    pub fn start(&self) -> BcdTime {
        self.start.load()
    }
    pub fn end(&self) -> BcdTime {
        self.end.load()
    }
    pub fn interval(&self) -> u16 {
        self.interval.load(Ordering::Acquire)
    }
}

pub static SCHEDULE: Schedule = Schedule::new();

/// FC10 0x1504 (C 0x0801245A), registers `offset..offset+count` of a
/// 13-register image (0x1500..0x150C); 0x1504.. holds start time (4 regs,
/// 0x1500 format), end time (4 regs) and the interval (1 reg, its two
/// bytes taken little-endian, as C). Words not written read as 0 (C: stack
/// left-overs). `None`: out of range (C exception 02).
pub fn parse_schedule(offset: u16, count: u16, data: &[u8]) -> Option<(BcdTime, BcdTime, u16)> {
    if count == 0 || offset + count > 13 || data.len() < 2 * count as usize {
        return None;
    }
    let mut img = [0u8; 26];
    let at = 2 * offset as usize;
    img[at..at + 2 * count as usize].copy_from_slice(&data[..2 * count as usize]);
    let time = |o: usize| {
        let mut d = [0u8; 8];
        d.copy_from_slice(&img[o..o + 8]);
        crate::storage::rtc::from_modbus(&d)
    };
    Some((time(8), time(16), u16::from_le_bytes([img[24], img[25]])))
}

/// After storing a schedule: `Ok(active)` to set (true) or clear runtime+0x6A
/// bit4, or `Err(())` for C's exception 03 (start <= end and the interval
/// above [`MAX_INTERVAL_S`]; the schedule stays stored, bit4 unchanged).
pub fn schedule_verdict(start: &BcdTime, end: &BcdTime, interval: u16) -> Result<bool, ()> {
    if cmp_time(start, end) != core::cmp::Ordering::Greater && interval > MAX_INTERVAL_S {
        return Err(());
    }
    Ok(interval != 0)
}

/// What [`Trigger::tick`] asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Due {
    Nothing,
    Record,
    /// Timed mode is over: clear runtime+0x6A bit4.
    EndTimed,
}

/// When to write a record, C 0x0800EA98, called once a second.
#[derive(Default)]
pub struct Trigger {
    /// C 0x20000004 +0x1C: seconds since the last record.
    secs: u16,
    /// C 0x20000030: last snapshot.
    last: [u8; 8],
}

/// The status bits whose change triggers a record (C 0x0800EAF8), besides
/// the whole failure, voltage and temperature bytes: the low byte of the
/// current bits, its high byte but these, and the SOC / cell difference
/// alarms.
const SNAPSHOT_CURRENT_LOW: u16 = current::CHARGE_HIGH
    | current::CHARGE_OVER_CURRENT
    | current::CHARGE_OVER_CURRENT_SECONDARY
    | current::DISCHARGE_HIGH
    | current::DISCHARGE_OVER_CURRENT
    | current::DISCHARGE_OVER_CURRENT_SECONDARY
    | current::SHORT_CIRCUIT;
const SNAPSHOT_CURRENT_IGNORED: u16 = current::FLOAT_LOCK | current::ZERO_POINT_UNCALIBRATED | 1 << 15;
const SNAPSHOT_SOC_BALANCE: u8 = soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION | soc_balance::CELL_DIFFERENCE_HIGH;
const _: () = assert!(SNAPSHOT_CURRENT_LOW == 0x7F && SNAPSHOT_CURRENT_IGNORED == 0xD000 && SNAPSHOT_SOC_BALANCE == 0x1C);

impl Trigger {
    pub const fn new() -> Self {
        Self { secs: 0, last: [0; 8] }
    }

    /// Once a second: `rt` the runtime bytes, `now` the RTC time.
    pub fn tick(&mut self, rt: &[u8], now: &BcdTime, schedule: &Schedule) -> Due {
        if rt[rt::REQUEST] & request::TIMED_RECORDING != 0 {
            // 0x0800EAA4: every `interval` s inside (start, end].
            self.secs = self.secs.wrapping_add(1);
            if schedule.interval() > self.secs {
                return Due::Nothing;
            }
            self.secs = 0;
            if cmp_time(now, &schedule.start()) != core::cmp::Ordering::Greater {
                return Due::Nothing;
            }
            if cmp_time(now, &schedule.end()) != core::cmp::Ordering::Greater {
                return Due::Record;
            }
            return Due::EndTimed;
        }
        if self.normal(rt) { Due::Record } else { Due::Nothing }
    }

    /// 0x0800EAF8: hourly, or when the snapshot changes.
    fn normal(&mut self, rt: &[u8]) -> bool {
        self.secs += 1;
        if self.secs >= PERIOD_S {
            self.secs = 0;
            return true;
        }
        let p64 = u16::from_le_bytes([rt[rt::CURRENT], rt[rt::CURRENT_HI]]);
        let snap = [
            rt[rt::STATE] & state::ALL,
            rt[rt::FAILURE],
            rt[rt::VOLTAGE],
            rt[rt::TEMPERATURE],
            rt[rt::AMBIENT] & ambient::ALARMS,
            (p64 & SNAPSHOT_CURRENT_LOW) as u8,
            ((p64 & !SNAPSHOT_CURRENT_IGNORED) >> 8) as u8,
            rt[rt::SOC_BALANCE] & SNAPSHOT_SOC_BALANCE,
        ];
        if snap != self.last {
            self.last = snap;
            self.secs = 0;
            return true;
        }
        false
    }
}

/// One record, C 0x08015468 (`rt`: runtime bytes, `cfg`: config bytes).
///
/// Layout: 4 bytes 0 (the remaining count goes here on reads); year (LE
/// u16), month, day, hour, minute, second; 0xFF; runtime 0x60..0x69; then
/// big-endian: pack voltage, current, remaining capacity, 16 cells, the
/// cfg+0x00 cell temperatures padded to 8 with 0 °C, ambient (0x54) and
/// power (0x56) temperature.
pub fn build_record(rt: &[u8], cfg: &[u8], time: &BcdTime) -> [u8; RECORD_BYTES] {
    let mut r = [0u8; RECORD_BYTES];
    let bin = |i: usize| bcd2bin(time[i]).unwrap_or(0);
    r[4..6].copy_from_slice(&(2000u16 + bin(6) as u16).to_le_bytes());
    r[6] = bin(5);
    r[7] = bin(4);
    r[8] = bin(2);
    r[9] = bin(1);
    r[10] = bin(0);
    r[11] = 0xFF;
    r[12..22].copy_from_slice(&rt[rt::STATE..rt::FAILURE + 1]);
    let mut i = 22;
    let mut put = |r: &mut [u8; RECORD_BYTES], v: u16| {
        r[i..i + 2].copy_from_slice(&v.to_be_bytes());
        i += 2;
    };
    let rt16 = |o: usize| u16::from_le_bytes([rt[o], rt[o + 1]]);
    put(&mut r, rt16(rt::PACK_VOLTAGE));
    put(&mut r, rt16(rt::PACK_CURRENT));
    put(&mut r, rt16(rt::REMAINING_CAPACITY));
    for c in 0..16 {
        put(&mut r, rt16(rt::CELL_VOLTAGES + 2 * c));
    }
    // C writes cfg+0x00 temperatures; apply_config_changes clamps it (to 4).
    let ntc = (u16::from_le_bytes([cfg[cfg::TEMP_SENSOR_COUNT], cfg[cfg::TEMP_SENSOR_COUNT + 1]]) as usize).min(8);
    for t in 0..ntc {
        put(&mut r, rt16(rt::CELL_TEMPERATURES + 2 * t));
    }
    for _ in ntc..8 {
        put(&mut r, TEMP_PAD);
    }
    put(&mut r, rt16(rt::AVG_AMBIENT_TEMP));
    put(&mut r, rt16(rt::AVG_POWER_TEMP));
    r
}

/// Read position, C 0x2000402C (+0 slot, +4 records left).
pub struct Cursor {
    slot: AtomicU32,
    left: AtomicU32,
}

impl Cursor {
    pub const fn new() -> Self {
        Self { slot: AtomicU32::new(0), left: AtomicU32::new(0) }
    }

    /// Handle a 0x1600 read with register count `cmd`: the slot to read and
    /// the "records left" value for the reply, or an exception code.
    pub fn request(&self, ring: Ring, cmd: u16) -> Result<(u16, u32), u8> {
        if ring.count == 0 {
            return Err(EXC_NO_HISTORY);
        }
        let mut slot = self.slot.load(Ordering::Relaxed);
        let mut left = self.left.load(Ordering::Relaxed);
        match cmd {
            CMD_FIRST => {
                slot = if ring.head != 0 { ring.head as u32 - 1 } else { SLOTS as u32 - 1 };
                left = ring.count as u32 - 1;
            }
            CMD_NEXT => {
                slot = if slot != 0 { slot - 1 } else { SLOTS as u32 - 1 };
                if left == 0 {
                    self.slot.store(slot, Ordering::Relaxed);
                    return Err(EXC_NO_HISTORY);
                }
                left -= 1;
            }
            _ => {} // C re-reads the current record
        }
        self.slot.store(slot, Ordering::Relaxed);
        self.left.store(left, Ordering::Relaxed);
        Ok((Ring::slot_addr(slot), left))
    }
}

pub static CURSOR: Cursor = Cursor::new();

/// The FC04 reply data: `left` (big-endian u32) and record bytes 4..80.
pub fn reply_data(record: &[u8; RECORD_BYTES], left: u32) -> [u8; RECORD_BYTES] {
    let mut d = *record;
    d[..4].copy_from_slice(&left.to_be_bytes());
    d
}

/// The 12-byte RTC SRAM block (register 0x14, C 0x200033B4).
pub fn rtc_block(ring: Ring, full_ah100: u16, rem_ah100: u16, total_discharge_10ah: u16) -> [u8; 12] {
    let mut b = [0u8; 12];
    b[0..2].copy_from_slice(&ring.count.to_le_bytes());
    b[2..4].copy_from_slice(&ring.head.to_le_bytes());
    b[4..6].copy_from_slice(&full_ah100.to_le_bytes());
    b[6..8].copy_from_slice(&rem_ah100.to_le_bytes());
    b[8..10].copy_from_slice(&total_discharge_10ah.to_le_bytes());
    b[11] = 0xA5;
    b
}

/// The ring state stored in an RTC block, clamped to valid values.
pub fn ring_from_block(b: &[u8; 12]) -> Ring {
    let count = u16::from_le_bytes([b[0], b[1]]);
    let head = u16::from_le_bytes([b[2], b[3]]);
    Ring { count: count.min(SLOTS), head: head.min(SLOTS) }
}

/// EEPROM read request from a Modbus task to the persist task (the bus
/// owner): the byte address; the answer comes back in [`READ_DONE`].
#[cfg(feature = "hal")]
pub static READ_REQ: embassy_sync::signal::Signal<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    u16,
> = embassy_sync::signal::Signal::new();
/// The record read, or `None` when the EEPROM did not answer.
#[cfg(feature = "hal")]
pub static READ_DONE: embassy_sync::signal::Signal<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    Option<[u8; RECORD_BYTES]>,
> = embassy_sync::signal::Signal::new();

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::status_bits::{mosfet, voltage};

    /// Zeroed runtime (0xDF bytes) and config (0xE0 bytes): the record
    /// works on the C byte offsets.
    fn bufs() -> ([u8; 0xDF], [u8; 0xE0]) {
        ([0u8; 0xDF], [0u8; 0xE0])
    }

    #[test]
    fn record_matches_the_c_reply() {
        // C V1.43l in the emulator, first record (BMS-Studio parity run).
        let c = "000001ffe507090714071eff1000000000000030000014bd00001e000cf80cf50cf9\
                 0cf30cfd0cee0cf60cf80cf40cfa0cef0cfd0cf10cf80cf30cfb0ba50ba80ba40ba7\
                 0aab0aab0aab0aab0bc30ba1";
        let want: Vec<u8> = (0..c.len() / 2).map(|i| u8::from_str_radix(&c[2 * i..2 * i + 2], 16).unwrap()).collect();
        let (mut rt, mut cfg) = bufs();
        cfg[0] = 4;
        rt[rt::STATE] = 0x10;
        rt[rt::MOSFET] = mosfet::CHARGE_FORCED_OFF | mosfet::DISCHARGE_FORCED_OFF;
        rt[rt::PACK_VOLTAGE..rt::PACK_VOLTAGE + 2].copy_from_slice(&0x14BDu16.to_le_bytes());
        rt[rt::REMAINING_CAPACITY..rt::REMAINING_CAPACITY + 2].copy_from_slice(&0x1E00u16.to_le_bytes());
        let cells = [0xcf8u16, 0xcf5, 0xcf9, 0xcf3, 0xcfd, 0xcee, 0xcf6, 0xcf8, 0xcf4, 0xcfa, 0xcef, 0xcfd, 0xcf1, 0xcf8, 0xcf3, 0xcfb];
        for (i, c) in cells.iter().enumerate() {
            rt[rt::CELL_VOLTAGES + 2 * i..rt::CELL_VOLTAGES + 2 * i + 2].copy_from_slice(&c.to_le_bytes());
        }
        for (i, t) in [0xba5u16, 0xba8, 0xba4, 0xba7].iter().enumerate() {
            rt[rt::CELL_TEMPERATURES + 2 * i..rt::CELL_TEMPERATURES + 2 * i + 2].copy_from_slice(&t.to_le_bytes());
        }
        rt[rt::AVG_AMBIENT_TEMP..rt::AVG_AMBIENT_TEMP + 2].copy_from_slice(&0x0bc3u16.to_le_bytes());
        rt[rt::AVG_POWER_TEMP..rt::AVG_POWER_TEMP + 2].copy_from_slice(&0x0ba1u16.to_le_bytes());
        let rec = build_record(&rt, &cfg, &crate::storage::rtc::DEFAULT_TIME);
        assert_eq!(reply_data(&rec, 0x1FF).as_slice(), want.as_slice());
    }

    #[test]
    fn cursor_walks_back_through_the_ring() {
        let cur = Cursor::new();
        let ring = Ring { count: 3, head: 3 };
        assert_eq!(cur.request(ring, CMD_FIRST), Ok((2 * 128, 2)));
        assert_eq!(cur.request(ring, CMD_NEXT), Ok((128, 1)));
        assert_eq!(cur.request(ring, CMD_NEXT), Ok((0, 0)));
        assert_eq!(cur.request(ring, CMD_NEXT), Err(EXC_NO_HISTORY));
        assert_eq!(cur.request(Ring::default(), CMD_FIRST), Err(EXC_NO_HISTORY));
        // First again restarts from the newest.
        assert_eq!(cur.request(ring, CMD_FIRST), Ok((2 * 128, 2)));
    }

    #[test]
    fn full_ring_wraps_like_c() {
        let cur = Cursor::new();
        // head 0 after a wrap: newest is slot 0x1FF.
        let ring = Ring { count: SLOTS, head: 0 };
        assert_eq!(cur.request(ring, CMD_FIRST), Ok((0x1FF * 128, 0x1FF)));
        let ring = Ring { count: SLOTS, head: 1 };
        assert_eq!(cur.request(ring, CMD_FIRST), Ok((0, 0x1FF)));
        assert_eq!(cur.request(ring, CMD_NEXT), Ok((0x1FF * 128, 0x1FE)));
        // head 0x200 writes at 0x10000 & 0xFFFF = slot 0, then resets.
        let mut r = Ring { count: SLOTS, head: SLOTS };
        assert_eq!(Ring::slot_addr(r.head as u32), 0);
        r.advance();
        assert_eq!(r, Ring { count: SLOTS, head: 0 });
        let mut r = Ring { count: 0, head: 0 };
        r.advance();
        assert_eq!(r, Ring { count: 1, head: 1 });
    }

    #[test]
    fn trigger_on_change_and_hourly() {
        let (mut rt, _) = bufs();
        let (sch, now) = (Schedule::new(), crate::storage::rtc::DEFAULT_TIME);
        let mut t = Trigger::new();
        let mut tick = |rt: &[u8]| t.tick(rt, &now, &sch) == Due::Record;
        rt[rt::STATE] = 0x10;
        assert!(tick(&rt)); // first second: snapshot differs from zero
        assert!(!tick(&rt));
        rt[rt::VOLTAGE] = voltage::CELL_HIGH;
        assert!(tick(&rt)); // alarm change
        rt[rt::MOSFET] = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET; // not in the snapshot
        rt[rt::STATE] = 0x10 | 0x40; // masked off (0x3F)
        for _ in 0..3599 {
            assert!(!tick(&rt));
        }
        assert!(tick(&rt)); // the 3600th second after the last record
    }

    /// BCD time for a day and an hour:minute of 2025-06.
    fn t(day: u8, h: u8, m: u8, sec: u8) -> BcdTime {
        use crate::storage::rtc::bin2bcd;
        [bin2bcd(sec), bin2bcd(m), bin2bcd(h), 2, bin2bcd(day), 0x06, 0x25]
    }

    #[test]
    fn timed_mode_records_every_interval_inside_the_window() {
        let (mut rt, _) = bufs();
        let sch = Schedule::new();
        sch.store(&t(1, 10, 0, 0), &t(1, 10, 1, 0), 10);
        rt[rt::REQUEST] = request::TIMED_RECORDING;
        let mut tr = Trigger::new();
        // Before the start: the interval elapses but nothing is written.
        for _ in 0..10 {
            assert_eq!(tr.tick(&rt, &t(1, 9, 59, 50), &sch), Due::Nothing);
        }
        // Inside: one record every 10 s; changes do not trigger extra ones.
        let mut records = 0;
        for s in 0..60u8 {
            rt[rt::VOLTAGE] = s & 1;
            if tr.tick(&rt, &t(1, 10, 0, s), &sch) == Due::Record {
                records += 1;
            }
        }
        assert_eq!(records, 6);
        // The end itself still counts; past it the mode ends.
        for _ in 0..9 {
            tr.tick(&rt, &t(1, 10, 1, 0), &sch);
        }
        assert_eq!(tr.tick(&rt, &t(1, 10, 1, 0), &sch), Due::Record);
        for _ in 0..9 {
            tr.tick(&rt, &t(1, 10, 1, 5), &sch);
        }
        assert_eq!(tr.tick(&rt, &t(1, 10, 1, 5), &sch), Due::EndTimed);
    }

    #[test]
    fn schedule_write_like_c() {
        // 0x1504 n=9: start, end (0x1500 format: year LE, M, D, h, m, s, 0xFF), interval LE.
        let mut d = [0u8; 18];
        d[..8].copy_from_slice(&[0xE9, 0x07, 6, 1, 10, 0, 0, 0xFF]);
        d[8..16].copy_from_slice(&[0xE9, 0x07, 6, 1, 11, 0, 0, 0xFF]);
        d[16..18].copy_from_slice(&60u16.to_le_bytes());
        let (start, end, iv) = parse_schedule(4, 9, &d).unwrap();
        assert_eq!(start, t(1, 10, 0, 0));
        assert_eq!(end, t(1, 11, 0, 0));
        assert_eq!(iv, 60);
        assert_eq!(schedule_verdict(&start, &end, iv), Ok(true));
        assert_eq!(schedule_verdict(&start, &end, 0), Ok(false));
        assert_eq!(schedule_verdict(&start, &end, 14_401), Err(()));
        // start > end: no range check, as C.
        assert_eq!(schedule_verdict(&end, &start, 14_401), Ok(true));
        assert_eq!(parse_schedule(4, 10, &[0; 20]), None);
        assert_eq!(parse_schedule(4, 0, &[]), None);
    }

    #[test]
    fn rtc_block_round_trip() {
        let b = rtc_block(Ring { count: 7, head: 9 }, 20000, 10000, 3);
        assert_eq!(b, [7, 0, 9, 0, 0x20, 0x4E, 0x10, 0x27, 3, 0, 0, 0xA5]);
        assert_eq!(ring_from_block(&b), Ring { count: 7, head: 9 });
    }

    /// The records in the slots' tails (the map in the module's doc): each
    /// piece inside a tail, clear of the history record and of every other
    /// piece; the two copies of a record in different pages.
    #[test]
    fn eeprom_map() {
        use crate::charge::ccl;
        use crate::outputs::balance_learn as bl;
        use crate::soc::learn;
        use crate::storage::copies::TAIL;
        use crate::storage::{bank_store, full_charge, settings};
        // (record, copy, address, length)
        let mut p: std::vec::Vec<(&str, usize, u16, usize)> = vec![("full charge", 0, full_charge::EEPROM_ADDR_OFFSET, full_charge::RECORD_LEN)];
        for k in 0..2 {
            p.push(("settings", k, settings::COPY_ADDRS[k], settings::COPY_LEN));
            p.push(("soc learn", k, learn::COPY_ADDRS[k], learn::RECORD_LEN));
            p.push(("soh", k, crate::soc::soh::COPY_ADDRS[k], crate::soc::soh::RECORD_LEN));
            for (i, a) in crate::soc::soh::F_COPY_ADDRS[k].iter().enumerate() {
                p.push(("soh features", k, *a, (crate::soc::soh::F_LEN - i * TAIL).min(TAIL)));
            }
            p.push(("ccl", k, ccl::COPY_ADDRS[k], ccl::RECORD_LEN));
            p.push(("bank", k, bank_store::SLOT_ADDRS[k], bank_store::RECORD_LEN));
            for (i, a) in bl::COPY_ADDRS[k].iter().enumerate() {
                p.push(("balance", k, *a, (bl::COPY_LEN - i * TAIL).min(TAIL)));
            }
        }
        assert_eq!(settings::COPY_ADDRS[0], 88, "older builds' settings");
        assert_eq!(learn::COPY_ADDRS[0], 7 * 128 + 80, "older builds' SOC learning");
        assert_eq!(ccl::COPY_ADDRS[0], 8 * 128 + 80, "older builds' charge limit");
        assert_eq!(bl::COPY_ADDRS[0][..4], [208, 336, 464, 592], "older builds' balancing");
        assert_eq!(crate::soc::soh::COPY_ADDRS, [2384, 2512], "older builds' SOH");
        for &(r, k, a, n) in &p {
            let at = a as usize % SLOT_BYTES as usize;
            assert!(at >= RECORD_BYTES && at + n <= SLOT_BYTES as usize, "{r} copy {k} at {a}");
            for &(r2, k2, a2, n2) in &p {
                if (r, k, a) == (r2, k2, a2) {
                    continue;
                }
                let (a, a2) = (a as usize, a2 as usize);
                assert!(a + n <= a2 || a2 + n2 <= a, "{r} copy {k} and {r2} copy {k2}");
                if r == r2 && k != k2 {
                    assert_ne!(a / 128, a2 / 128, "{r}: both copies in one page");
                }
            }
        }
    }
}

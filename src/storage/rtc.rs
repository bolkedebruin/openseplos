//! Real-time clock (SD2405-style, I2C address 0x32 on the PE2/PE3 bus that
//! also holds the "EEPROM" SRAM at register 0x14).
//!
//! Ported from C V1.43l:
//! - `rtc_read_time` 0x08012CE4: read regs 0x00..0x06 (sec, min, hour,
//!   weekday, day, month, year; BCD), mask, validate, copy to the time cache
//!   at RAM 0x200034A0. (C reads the chip only once a minute and counts the
//!   seconds in software in between; Rust simply reads it every second.)
//! - `rtc_write_time` 0x08013B94: unlock (0x10=0xF4, 0x0F=0xFF), write the 7
//!   time regs with hour bit7 (24 h mode), relock (0x0F=0x7B, 0x10=0x74).
//! - `rtc_init_and_validate` 0x08012BD4: at boot write the default time
//!   (0x0801E82E) when the chip's time is invalid or earlier than it.
//! - Modbus 0x1500 conversion: `0x08012A44` (cache -> reply) and
//!   `0x08012A92` (request -> cache).

use core::cmp::Ordering;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering as AO};

/// I2C address (7-bit) of the RTC.
pub const RTC_ADDR: u8 = 0x32;

/// Time in the chip's register order, BCD: sec, min, hour, weekday, day, month, year.
pub type BcdTime = [u8; 7];

/// C default, flash 0x0801E82E: 2021-09-07 20:07:30, weekday 2.
pub const DEFAULT_TIME: BcdTime = [0x30, 0x07, 0x20, 0x02, 0x07, 0x09, 0x21];

/// Register masks applied after a read (0x08012D28..0x08012D58).
const MASKS: [u8; 7] = [0x7F, 0x7F, 0x3F, 0x0F, 0x3F, 0x1F, 0xFF];

/// 0x080161C4: BCD -> binary, `None` if a nibble is > 9.
pub fn bcd2bin(b: u8) -> Option<u8> {
    let (hi, lo) = (b >> 4, b & 0x0F);
    if hi > 9 || lo > 9 {
        None
    } else {
        Some(hi * 10 + lo)
    }
}

/// 0x08019210: binary -> BCD.
pub fn bin2bcd(v: u8) -> u8 {
    ((v / 10) << 4) | (v % 10)
}

/// Mask and validate raw time registers (0x08012D28..0x08012DE0).
/// Returns the masked BCD time if every field is in range.
pub fn decode(raw: &[u8; 7]) -> Option<BcdTime> {
    let mut t = [0u8; 7];
    let mut b = [0u8; 7];
    for i in 0..7 {
        t[i] = raw[i] & MASKS[i];
        b[i] = bcd2bin(t[i])?;
    }
    let ok = b[0] <= 59 && b[1] <= 59 && b[2] <= 23 && b[3] <= 6
        && b[4] <= 31 && b[5] <= 12 && b[6] <= 99 && b[4] != 0 && b[5] != 0;
    if ok { Some(t) } else { None }
}

/// 0x0800A808: compare year, month, day, hour, min, sec (weekday ignored).
pub fn cmp_time(a: &BcdTime, b: &BcdTime) -> Ordering {
    for i in [6, 5, 4, 2, 1, 0] {
        match a[i].cmp(&b[i]) {
            Ordering::Equal => continue,
            o => return o,
        }
    }
    Ordering::Equal
}

/// Whether the boot check must (re)write the default time (0x08012BF6..0x08012C04).
pub fn needs_default(read: Option<&BcdTime>) -> bool {
    match read {
        None => true,
        Some(t) => cmp_time(t, &DEFAULT_TIME) == Ordering::Less,
    }
}

/// 0x08012A44: cache -> Modbus FC04 0x1500 reply
/// `[year LE, month, day, hour, min, sec, sec]` (weekday dropped; the last
/// byte is left over from the shift and repeats the seconds).
pub fn to_modbus(t: &BcdTime) -> [u8; 8] {
    let bin = |i: usize| bcd2bin(t[i]).unwrap_or(0);
    let year = 2000u16 + bin(6) as u16;
    let y = year.to_le_bytes();
    [y[0], y[1], bin(5), bin(4), bin(2), bin(1), bin(0), bin(0)]
}

/// 0x08012A92: Modbus FC10 0x1500 data `[year LE, month, day, hour, min,
/// sec, 0xFF]` -> BCD cache. C always stores weekday 2.
pub fn from_modbus(d: &[u8; 8]) -> BcdTime {
    let year = u16::from_le_bytes([d[0], d[1]]).wrapping_sub(2000) as u8;
    [bin2bcd(d[6]), bin2bcd(d[5]), bin2bcd(d[4]), 2, bin2bcd(d[3]), bin2bcd(d[2]), bin2bcd(year)]
}

/// I2C payload that writes the time registers (register 0, hour | 0x80).
pub fn write_payload(t: &BcdTime) -> [u8; 8] {
    [0x00, t[0], t[1], t[2] | 0x80, t[3], t[4], t[5], t[6]]
}

/// Unlock / relock writes around a time write (control register, value).
/// The 12-byte user SRAM at register 0x14 (history count/head, capacities,
/// cycles, magic 0xA5; `history::rtc_block`).
pub const SRAM_REG: u8 = 0x14;

/// A boot read gave a valid SRAM block (or C's defaults were written):
/// only then may the SRAM be written. A failed read must not lead to an
/// overwrite with zeros 30 s later.
pub static SRAM_OK: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// C's check of the boot read (0x08009064, the same in V1.5D): magic, full
/// capacity set and not below the remaining one.
pub fn sram_valid(b: &[u8; 12]) -> bool {
    let full = u16::from_le_bytes([b[4], b[5]]);
    let rem = u16::from_le_bytes([b[6], b[7]]);
    b[11] == 0xA5 && full != 0 && full >= rem
}

/// What C writes when the check fails (0x08009064): full 200.00 Ah,
/// remaining 100.00 Ah, no cycles, empty history.
pub const SRAM_DEFAULT: [u8; 12] = [0, 0, 0, 0, 0x20, 0x4E, 0x10, 0x27, 0, 0, 0, 0xA5];

/// Unlock/relock around every write (C 0x08013B94 time, 0x08013C3C SRAM):
/// the SD2405AL-type chip's WRTC1-3 bits protect registers 0x00..0x1F,
/// the user SRAM at 0x14..0x1F included. A locked write is most likely
/// acknowledged and dropped.
pub const UNLOCK: [[u8; 2]; 2] = [[0x10, 0xF4], [0x0F, 0xFF]];
pub const RELOCK: [[u8; 2]; 2] = [[0x0F, 0x7B], [0x10, 0x74]];

/// Lock-free 7-byte time slot shared between tasks.
pub struct TimeSlot {
    lo: AtomicU32,
    hi: AtomicU32,
}

impl TimeSlot {
    pub const fn new() -> Self {
        Self { lo: AtomicU32::new(0), hi: AtomicU32::new(0) }
    }
    pub fn store(&self, t: &BcdTime) {
        self.lo.store(u32::from_le_bytes([t[0], t[1], t[2], t[3]]), AO::Relaxed);
        self.hi.store(u32::from_le_bytes([t[4], t[5], t[6], 0]), AO::Release);
    }
    pub fn load(&self) -> BcdTime {
        let hi = self.hi.load(AO::Acquire).to_le_bytes();
        let lo = self.lo.load(AO::Relaxed).to_le_bytes();
        [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1], hi[2]]
    }
}

/// Last valid time read from the chip (C: RAM 0x200034A0). Zero until the
/// first read, like C's .bss.
pub static TIME: TimeSlot = TimeSlot::new();
/// Time to write to the chip, set by Modbus 0x1500; `SET_PENDING` flags it.
pub static SET_TIME: TimeSlot = TimeSlot::new();
pub static SET_PENDING: AtomicBool = AtomicBool::new(false);

/// Accept a new time from Modbus: update the cache at once (as C does) and
/// ask the RTC task to write it to the chip.
pub fn request_set(t: &BcdTime) {
    TIME.store(t);
    SET_TIME.store(t);
    SET_PENDING.store(true, AO::Release);
}

/// A time read from the chip, into the cache unless a Modbus set is still
/// waiting to be written: the persist task's once-a-second read awaits the
/// bus after its EEPROM steps, and a set that lands meanwhile would
/// otherwise be overwritten with the chip's old time until the next read,
/// up to 1 s later (a 0x1500 readback right after the set got the old
/// time). C writes the chip inside the Modbus handler (0x08012426 ->
/// 0x08012A92 -> rtc_write_time 0x08013B94), so its cache never goes
/// back. All tasks share one executor: no set can land between the check
/// and the store.
pub fn chip_read(t: &BcdTime) {
    if !SET_PENDING.load(AO::Acquire) {
        TIME.store(t);
    }
}

#[cfg(feature = "hal")]
mod bus {
    use super::*;
    use crate::shared::NoInline;
    use core::future::Future;
    use embedded_hal_async::i2c::I2c;

    /// Read and validate the time registers. `Ok(None)` = invalid time.
    // The bus steps return `NoInline` futures: one copy each instead of
    // one per caller (`crate::shared::NoInline`).

    pub fn read_time<'a, I: I2c>(i2c: &'a mut I) -> NoInline<impl Future<Output = Result<Option<BcdTime>, I::Error>> + 'a> {
        NoInline(async move {
            let mut raw = [0u8; 7];
            i2c.write_read(RTC_ADDR, &[0x00], &mut raw).await?;
            Ok(decode(&raw))
        })
    }

    pub fn write_time<'a, I: I2c>(i2c: &'a mut I, t: &'a BcdTime) -> NoInline<impl Future<Output = Result<(), I::Error>> + 'a> {
        NoInline(async move {
            for w in UNLOCK {
                i2c.write(RTC_ADDR, &w).await?;
            }
            // Relock also after a failed write (as `write_sram`), so an I2C
            // error does not leave the chip write-enabled.
            let r = i2c.write(RTC_ADDR, &write_payload(t)).await;
            for w in RELOCK {
                i2c.write(RTC_ADDR, &w).await?;
            }
            r
        })
    }

    pub fn read_sram<'a, I: I2c>(i2c: &'a mut I) -> NoInline<impl Future<Output = Result<[u8; 12], I::Error>> + 'a> {
        NoInline(async move {
            let mut b = [0u8; 12];
            i2c.write_read(RTC_ADDR, &[SRAM_REG], &mut b).await?;
            Ok(b)
        })
    }

    /// Write the SRAM block as C 0x08013C3C (unlock, write, relock) and
    /// read it back. Ok(false): written but it reads back different.
    pub fn write_sram<'a, I: I2c>(i2c: &'a mut I, block: &'a [u8; 12]) -> NoInline<impl Future<Output = Result<bool, I::Error>> + 'a> {
        NoInline(async move {
            for w in UNLOCK {
                i2c.write(RTC_ADDR, &w).await?;
            }
            let mut buf = [0u8; 13];
            buf[0] = SRAM_REG;
            buf[1..].copy_from_slice(block);
            let r = i2c.write(RTC_ADDR, &buf).await;
            for w in RELOCK {
                i2c.write(RTC_ADDR, &w).await?;
            }
            r?;
            Ok(read_sram(i2c).await? == *block)
        })
    }

    /// Boot check (0x08012BD4): up to 5 reads; write the default time when
    /// the chip's time is invalid or older than the default. Returns false
    /// if the chip never answered (C sets runtime 0xDC bit3 then).
    pub async fn init<I: I2c>(i2c: &mut I) -> bool {
        for _ in 0..5 {
            if let Ok(t) = read_time(i2c).await {
                if needs_default(t.as_ref()) {
                    for _ in 0..5 {
                        if write_time(i2c, &DEFAULT_TIME).await.is_ok() {
                            // C leaves the cache empty until the next read
                            // (~1 s); filling it now avoids a year-2000 reply.
                            TIME.store(&DEFAULT_TIME);
                            break;
                        }
                    }
                } else if let Some(t) = t {
                    TIME.store(&t);
                }
                return true;
            }
        }
        false
    }
}

#[cfg(feature = "hal")]
pub use bus::{init, read_sram, read_time, write_sram, write_time};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_time_reads_like_c() {
        // C V1.43l in the emulator after boot: e5 07 09 07 14 07 1e 1e
        let mut t = DEFAULT_TIME;
        assert_eq!(to_modbus(&t), [0xE5, 0x07, 0x09, 0x07, 0x14, 0x07, 0x1E, 0x1E]);
        t[0] = 0x31;
        assert_eq!(to_modbus(&t)[6..], [0x1F, 0x1F]);
    }

    #[test]
    fn modbus_set_round_trips_like_c() {
        // BMS-Studio ReqSetBoardTimeFrame(2026-11-23 09:30:00); C reads back
        // ea 07 0b 17 09 1e 00 00.
        let req = [0xEA, 0x07, 11, 23, 9, 30, 0, 0xFF];
        let t = from_modbus(&req);
        assert_eq!(t, [0x00, 0x30, 0x09, 0x02, 0x23, 0x11, 0x26]);
        assert_eq!(to_modbus(&t), [0xEA, 0x07, 0x0B, 0x17, 0x09, 0x1E, 0x00, 0x00]);
        assert_eq!(write_payload(&t), [0x00, 0x00, 0x30, 0x89, 0x02, 0x23, 0x11, 0x26]);
    }

    #[test]
    fn validation_matches_c_ranges() {
        assert_eq!(decode(&DEFAULT_TIME), Some(DEFAULT_TIME));
        // hour bit7 (24 h flag) is masked off
        let mut raw = DEFAULT_TIME;
        raw[2] |= 0x80;
        assert_eq!(decode(&raw), Some(DEFAULT_TIME));
        assert_eq!(decode(&[0; 7]), None); // day/month 0: emulator's blank chip
        let mut bad = DEFAULT_TIME;
        bad[1] = 0x60;
        assert_eq!(decode(&bad), None);
        bad = DEFAULT_TIME;
        bad[0] = 0x1A; // not BCD
        assert_eq!(decode(&bad), None);
    }

    #[test]
    fn boot_writes_default_when_older_or_invalid() {
        assert!(needs_default(None));
        let mut older = DEFAULT_TIME;
        older[6] = 0x20;
        assert!(needs_default(Some(&older)));
        assert!(!needs_default(Some(&DEFAULT_TIME)));
        let mut newer = DEFAULT_TIME;
        newer[6] = 0x26;
        newer[3] = 0x00; // weekday is not compared
        assert!(!needs_default(Some(&newer)));
    }

    /// A set that lands while the persist task reads the chip: the cache
    /// keeps the requested time (0x1500 reads it back at once), and the
    /// chip's time is taken again once the set is written.
    #[test]
    fn chip_read_does_not_undo_a_pending_set() {
        let _l = crate::shared::test_statics(); // TIME, SET_TIME, SET_PENDING
        let old = DEFAULT_TIME;
        let new = [0x00, 0x30, 0x09, 0x02, 0x23, 0x11, 0x26];
        SET_PENDING.store(false, AO::Release);
        chip_read(&old);
        assert_eq!(TIME.load(), old);
        request_set(&new);
        chip_read(&old); // the read that started before the set
        assert_eq!(TIME.load(), new);
        assert_eq!(to_modbus(&TIME.load()), [0xEA, 0x07, 0x0B, 0x17, 0x09, 0x1E, 0x00, 0x00]);
        // The persist task writes it (`SET_PENDING` taken), then reads.
        assert!(SET_PENDING.swap(false, AO::AcqRel));
        assert_eq!(SET_TIME.load(), new);
        let mut later = new;
        later[0] = 0x01;
        chip_read(&later);
        assert_eq!(TIME.load(), later);
    }

    #[test]
    fn time_slot_round_trips() {
        let s = TimeSlot::new();
        s.store(&DEFAULT_TIME);
        assert_eq!(s.load(), DEFAULT_TIME);
    }
}

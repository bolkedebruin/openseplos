//! OpenSeplos settings (not in C): kept in the EEPROM, read and set over
//! Modbus FC04 / FC10 0xA000 (`comms::modbus::openseplos`).
//!
//! **Where:** two copies ([`COPY_ADDRS`], `storage::copies`), each the
//! 8-byte record and a trailer (sequence number, CRC-32): copy 0 at EEPROM
//! address 88..104, right after the full-charge record
//! (`storage::full_charge`, 80..88), in the unused tail of history slot 0;
//! copy 1 in the tail of history slot 9 (slots are 128 bytes, records 80,
//! `history::RECORD_BYTES`). C never reads or writes those bytes. Builds
//! before the second copy kept the record alone at 88 and read only those
//! 8 bytes: a start takes that record when neither copy is valid and
//! writes copy 1 from it ([`pick`]).
//! **Format:** "ST", version 1, the full-charge request days (u16 LE), the
//! bank byte (bits 0-2, below; older builds wrote 0 and ignore it), byte 6
//! (bits 0-5: the RS485 bank's slots, bits 6-7: the UART4 baud, below;
//! older builds wrote 0 and ignore it), a check byte (XOR of the seven
//! bytes before it ^ 0x5A). Without a valid record the defaults apply.
//!
//! **Bank mode** (byte 5, Modbus 0xA006, off by default): the pack-to-pack
//! protocol (`crate::bank`, `comms::can::bank_task`). Bit 0 on; bits 1-2 the
//! link ([`BankLink`]): 0 CAN (CAN2, with the inverter), 1 RS485 on UART4
//! (RS485 #1, the bus the packs share with the PC, at the UART4 baud
//! below); 2 (RS485 on USART2, a split from the PC tools) is reserved, not
//! built; bits 3-7 reserved, 0 (a byte with any of them set, or link 2 or
//! 3, runs no bank). Byte 6 bits 0-5 (Modbus 0xA007): the RS485 bank's
//! slots, the most packs it holds (0 = 16, 2-16). Every pack of a bank
//! needs the same link, slots and baud. **A build carries one link**
//! ([`BANK_ON_BUILT`]): RS485 (byte 3) by default, CAN (byte 1) with the
//! Cargo feature `bank-can`; a write of the other is refused, and a record
//! holding it (written by the other build) runs no bank and reads as 0
//! ([`foreign_link`]; the next save writes 0). It takes effect
//! at the next start: `main` reads it before the CAN task starts
//! ([`bank_link_of`]), so a pack in a bank never sends a single pack's
//! inverter frames, and a pack with it off starts exactly as before.
//!
//! **UART4 baud** (byte 6 bits 6-7, Modbus 0xA008): the PC port, RS485 #1,
//! the bus the packs of a bank share with the PC: 0 = 19200 (the default,
//! C's and the bootloader's), 1 = 115200 (BMS-Studio works at it); 2 and 3
//! are not used (19200). Read at start-up before UART4 opens
//! ([`uart4_baud_of`], `persist_task::bank_at_boot`), in force from the next
//! start. **Safe mode always runs UART4 at 19200** (`main::safe_mode_run`
//! never reads the record), so a wrong setting cannot lock the PC out of a
//! pack in trouble; the other ways back are BLE Modbus (any baud setting)
//! and the Seplos bootloader, fixed at 19200 (its 1 s window at every
//! start, `fake_updater.py --catch`).
//!
//! The persist task (owner of the EEPROM bus) reads the record at start-up
//! ([`loaded`]) and writes it after a change ([`SAVE_REQ`]). A change also
//! bumps `config::GENERATION`, so the CAN task re-reads its DVCC config.

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

/// Byte 5 of the record: the bank byte.
const BANK_BYTE: usize = 5;
/// Bit 0 of the bank byte: bank mode on.
const BANK_ON: u8 = 1 << 0;
/// Byte 6 bits 0-5: the RS485 bank's slots.
const SLOTS_BYTE: usize = 6;
const SLOTS_MASK: u8 = 0x3F;

/// The link a bank runs on (the bank byte's bits 1-2, byte 6 bits 0-5).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BankLink {
    Can,
    /// On UART4 (RS485 #1, both internal link jacks), shared with Modbus
    /// and the PC tools (`comms::modbus::bus`), at the UART4 baud
    /// ([`uart4_baud`]).
    Rs485 { slots: u8 },
}

impl BankLink {
    /// The link of a bank byte and the record's byte 6: None when bank mode
    /// is off or the bank byte is not one a write may set ([`bank_byte_ok`]).
    pub fn of(bank: u8, byte6: u8) -> Option<BankLink> {
        if !bank_byte_ok(bank as u16) || bank & BANK_ON == 0 {
            return None;
        }
        let slots = match byte6 & SLOTS_MASK {
            0 => 16,
            n => n.min(16),
        };
        Some(if bank >> 1 & 3 == 0 { BankLink::Can } else { BankLink::Rs485 { slots } })
    }
}

/// The bank byte for "on" with the one link this build carries: 1 (CAN)
/// with the Cargo feature `bank-can`, else 3 (RS485 on UART4).
pub const BANK_ON_BUILT: u8 = if cfg!(feature = "bank-can") { 0b001 } else { 0b011 };
/// The other link's "on": a byte the other build writes.
const BANK_ON_OTHER: u8 = BANK_ON_BUILT ^ 0b010;

/// A bank byte a write may set: 0 off, or on with this build's link
/// ([`BANK_ON_BUILT`]).
pub const fn bank_byte_ok(v: u16) -> bool {
    v == 0 || v == BANK_ON_BUILT as u16
}

/// A valid record with bank mode on the link this build does not carry
/// (written by the other build): its name, for the log. It runs no bank.
pub fn foreign_link(r: &[u8; RECORD_LEN]) -> Option<&'static str> {
    if Settings::decode(r).is_none() || r[BANK_BYTE] != BANK_ON_OTHER {
        return None;
    }
    Some(if BANK_ON_OTHER == 0b001 { "CAN" } else { "RS485" })
}

/// Slots a write may set: 0 (16) or 2-16.
pub const fn slots_ok(v: u16) -> bool {
    v == 0 || (v >= 2 && v <= 16)
}
/// Byte 6 of the record, bits 6-7: the UART4 baud's code ([`UART4_BAUDS`]).
const UART4_BYTE: usize = 6;
const UART4_SHIFT: u8 = 6;
const UART4_MASK: u8 = 0b11 << UART4_SHIFT;

/// The UART4 bauds, by their code in the record: what a write may set.
pub const UART4_BAUDS: [u32; 2] = [19_200, 115_200];
/// C's, the bootloader's and safe mode's.
pub const DEFAULT_UART4_BAUD: u32 = UART4_BAUDS[0];

/// The EEPROM addresses of the record's two copies (`storage::copies`):
/// the place of older builds' record (88) and the tail of history slot 9.
pub const COPY_ADDRS: [u16; 2] = [88, 9 * 128 + 80];
pub const RECORD_LEN: usize = 8;
/// A copy: the record, then the trailer.
pub const COPY_LEN: usize = RECORD_LEN + crate::storage::copies::TRAILER;

/// The record in a copy.
fn record_of(c: &[u8; COPY_LEN]) -> &[u8; RECORD_LEN] {
    c.first_chunk().unwrap()
}

/// The record to use of the two copies read at start-up, and what the read
/// found (`copies::load`). With neither valid, the old record at 88 if it
/// decodes, else an erased record (every reader takes it as no record).
pub fn pick(c: &[[u8; COPY_LEN]; 2]) -> ([u8; RECORD_LEN], crate::storage::copies::Loaded) {
    let l = crate::storage::copies::load(c, COPY_LEN, |b| Settings::decode(record_of(b)).is_some());
    (l.copy.map_or([0xFF; RECORD_LEN], |k| *record_of(&c[k])), l)
}
const VERSION: u8 = 1;

/// Ask the inverter for a full charge when the last one is this many days
/// ago (`charge::dvcc`, Victron 0x360 / Pylon 0x35C bit 3); 0 = never.
pub const DEFAULT_FULL_CHARGE_REQUEST_DAYS: u16 = 15;
/// The largest value a write may set.
pub const MAX_FULL_CHARGE_REQUEST_DAYS: u16 = 365;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// See [`DEFAULT_FULL_CHARGE_REQUEST_DAYS`].
    pub full_charge_request_days: u16,
}

impl Settings {
    pub const DEFAULT: Settings = Settings { full_charge_request_days: DEFAULT_FULL_CHARGE_REQUEST_DAYS };

    /// Within the bounds a write may set.
    pub fn valid(&self) -> bool {
        self.full_charge_request_days <= MAX_FULL_CHARGE_REQUEST_DAYS
    }

    /// The full-charge request threshold for `charge::dvcc` (0 = off).
    pub fn full_charge_request_secs(&self) -> u32 {
        self.full_charge_request_days as u32 * 86_400
    }

    /// The record, with the bank byte, the slots and the UART4 baud saved
    /// now ([`bank_byte`], [`bank_slots`], [`uart4_baud`]).
    pub fn encode(&self) -> [u8; RECORD_LEN] {
        with_uart4_baud(self.encode_bank(bank_byte(), bank_slots()), uart4_baud())
    }

    /// The record with this bank byte and slots (byte 6 bits 0-5; its bits
    /// 6-7, the UART4 baud, 0: [`with_uart4_baud`] sets them).
    pub fn encode_bank(&self, bank: u8, slots: u8) -> [u8; RECORD_LEN] {
        let mut r = self.encode_with(false);
        r[BANK_BYTE] = bank;
        r[SLOTS_BYTE] = slots & SLOTS_MASK;
        r[7] = check(&r[..7]);
        r
    }

    /// The record with this bank mode.
    pub fn encode_with(&self, bank: bool) -> [u8; RECORD_LEN] {
        let d = self.full_charge_request_days.to_le_bytes();
        let mut r = [b'S', b'T', VERSION, d[0], d[1], 0, 0, 0];
        r[BANK_BYTE] = if bank { BANK_ON } else { 0 };
        r[7] = check(&r[..7]);
        r
    }

    /// None for no record, a bad check, another version or a value out of
    /// bounds.
    pub fn decode(r: &[u8; RECORD_LEN]) -> Option<Settings> {
        if r[0] != b'S' || r[1] != b'T' || r[2] != VERSION || r[7] != check(&r[..7]) {
            return None;
        }
        let s = Settings { full_charge_request_days: u16::from_le_bytes([r[3], r[4]]) };
        s.valid().then_some(s)
    }
}

use crate::storage::check_byte as check;

/// A record with this UART4 baud (its check byte again); an unknown baud
/// is written as the default.
pub fn with_uart4_baud(mut r: [u8; RECORD_LEN], baud: u32) -> [u8; RECORD_LEN] {
    let code = UART4_BAUDS.iter().position(|b| *b == baud).unwrap_or(0) as u8;
    r[UART4_BYTE] = r[UART4_BYTE] & !UART4_MASK | code << UART4_SHIFT;
    r[7] = check(&r[..7]);
    r
}

/// The UART4 baud of a record: the default without a valid record, or for
/// a code no build sets.
pub fn uart4_baud_of(r: &[u8; RECORD_LEN]) -> u32 {
    if Settings::decode(r).is_none() {
        return DEFAULT_UART4_BAUD;
    }
    let code = ((r[UART4_BYTE] & UART4_MASK) >> UART4_SHIFT) as usize;
    UART4_BAUDS.get(code).copied().unwrap_or(DEFAULT_UART4_BAUD)
}

/// The UART4 baud saved in the EEPROM (Modbus 0xA008). The baud running
/// is the one read at start-up (or 19200 in safe mode).
static UART4_BAUD: AtomicU32 = AtomicU32::new(DEFAULT_UART4_BAUD);

pub fn uart4_baud() -> u32 {
    UART4_BAUD.load(Ordering::Acquire)
}

/// A Modbus write set the UART4 baud since the start: a record read later
/// (the persist task's own read) must not undo it.
static UART4_WRITTEN: AtomicBool = AtomicBool::new(false);

/// The UART4 baud of a record read at start-up (`persist_task`), unless a
/// write came first.
pub fn uart4_baud_loaded(r: &[u8; RECORD_LEN]) {
    if !UART4_WRITTEN.load(Ordering::Acquire) {
        UART4_BAUD.store(uart4_baud_of(r), Ordering::Release);
    }
}

/// A new UART4 baud over Modbus: saved, in force at the next start. False
/// (nothing changed) for a baud not in [`UART4_BAUDS`].
pub fn set_uart4_baud(baud: u32) -> bool {
    if !UART4_BAUDS.contains(&baud) {
        return false;
    }
    UART4_BAUD.store(baud, Ordering::Release);
    UART4_WRITTEN.store(true, Ordering::Release);
    SAVE_REQ.store(true, Ordering::Release);
    true
}

/// The bank mode of a record: on only in a valid record with the bit set
/// (no record, a bad check: off).
pub fn bank_mode_of(r: &[u8; RECORD_LEN]) -> bool {
    Settings::decode(r).is_some() && r[BANK_BYTE] & BANK_ON != 0
}

/// The bank link of a record: bank mode on only in a valid record with
/// the bit set and a link a write may set (no record, a bad check: off).
pub fn bank_link_of(r: &[u8; RECORD_LEN]) -> Option<BankLink> {
    Settings::decode(r)?;
    BankLink::of(r[BANK_BYTE], r[SLOTS_BYTE])
}

/// The bank byte and slots saved in the EEPROM (Modbus 0xA006, 0xA007):
/// read at start-up by `main`, changed by a write. The mode running is the
/// one read at start-up (`comms::can::bank_link::STATUS`).
static BANK_BYTE_NOW: AtomicU8 = AtomicU8::new(0);
static BANK_SLOTS: AtomicU8 = AtomicU8::new(0);

pub fn bank_mode() -> bool {
    bank_byte() & BANK_ON != 0
}

pub fn bank_byte() -> u8 {
    BANK_BYTE_NOW.load(Ordering::Acquire)
}

pub fn bank_slots() -> u8 {
    BANK_SLOTS.load(Ordering::Acquire)
}

/// The bank byte and slots of the record read at start-up (a record that
/// does not decode: 0, 0; a bank byte this build does not take, the other
/// link's: 0).
pub fn bank_loaded(r: &[u8; RECORD_LEN]) {
    let ok = Settings::decode(r).is_some();
    let bank = if ok && bank_byte_ok(r[BANK_BYTE] as u16) { r[BANK_BYTE] } else { 0 };
    BANK_BYTE_NOW.store(bank, Ordering::Release);
    BANK_SLOTS.store(if ok { r[SLOTS_BYTE] & SLOTS_MASK } else { 0 }, Ordering::Release);
}

/// A new bank byte over Modbus ([`bank_byte_ok`]): saved, in force at the
/// next start.
pub fn set_bank_byte(v: u8) {
    BANK_BYTE_NOW.store(v, Ordering::Release);
    SAVE_REQ.store(true, Ordering::Release);
}

/// New slots over Modbus ([`slots_ok`]): saved, in force at the next start.
pub fn set_bank_slots(v: u8) {
    BANK_SLOTS.store(v & SLOTS_MASK, Ordering::Release);
    SAVE_REQ.store(true, Ordering::Release);
}

static REQUEST_DAYS: AtomicU16 = AtomicU16::new(DEFAULT_FULL_CHARGE_REQUEST_DAYS);
/// A setting changed: the persist task writes the record.
pub static SAVE_REQ: AtomicBool = AtomicBool::new(false);

/// The settings in force.
pub fn get() -> Settings {
    Settings { full_charge_request_days: REQUEST_DAYS.load(Ordering::Acquire) }
}

/// The record read at start-up (None: none valid, the defaults stay).
pub fn loaded(s: Option<Settings>) {
    if let Some(s) = s {
        apply(s);
    }
}

/// New settings over Modbus: in force at once and saved. False (nothing
/// changed) when out of bounds.
pub fn set(s: Settings) -> bool {
    if !s.valid() {
        return false;
    }
    apply(s);
    SAVE_REQ.store(true, Ordering::Release);
    true
}

/// New settings in force, not saved: a pack in bank mode for this run
/// only (its settings record could not be read, `comms::can::bank_task`).
pub fn set_unsaved(s: Settings) -> bool {
    if !s.valid() {
        return false;
    }
    apply(s);
    true
}

fn apply(s: Settings) {
    if REQUEST_DAYS.swap(s.full_charge_request_days, Ordering::AcqRel) != s.full_charge_request_days {
        crate::config::GENERATION.fetch_add(1, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_round_trip_and_rejects() {
        for days in [0, 1, 15, 365] {
            let s = Settings { full_charge_request_days: days };
            assert_eq!(Settings::decode(&s.encode()), Some(s));
        }
        assert_eq!(Settings::decode(&[0xFF; RECORD_LEN]), None, "erased EEPROM");
        let mut r = Settings::DEFAULT.encode();
        r[3] ^= 1;
        assert_eq!(Settings::decode(&r), None, "bad check");
        let mut r = Settings { full_charge_request_days: 366 }.encode();
        r[7] = check(&r[..7]);
        assert_eq!(Settings::decode(&r), None, "out of bounds");
    }

    #[test]
    fn the_bank_byte() {
        let s = Settings { full_charge_request_days: 20 };
        let on = s.encode_with(true);
        assert!(bank_mode_of(&on));
        assert_eq!(Settings::decode(&on), Some(s), "older builds read it as before");
        assert!(!bank_mode_of(&s.encode_with(false)));
        // A record of an older build (byte 5 = 0), no record, a bad check.
        assert!(!bank_mode_of(&[b'S', b'T', 1, 20, 0, 0, 0, check(&[b'S', b'T', 1, 20, 0, 0, 0])]));
        assert!(!bank_mode_of(&[0xFF; RECORD_LEN]));
        let mut bad = on;
        bad[3] ^= 1;
        assert!(!bank_mode_of(&bad));
    }

    #[test]
    fn the_bank_link() {
        let _l = crate::shared::test_statics(); // BANK_BYTE_NOW
        let s = Settings { full_charge_request_days: 20 };
        assert_eq!(bank_link_of(&s.encode_with(false)), None);
        // The link this build carries: on; the other build's: off, named.
        let (built, other) = if cfg!(feature = "bank-can") {
            (BankLink::Can, s.encode_bank(0b011, 0))
        } else {
            (BankLink::Rs485 { slots: 16 }, s.encode_with(true))
        };
        assert_eq!(bank_link_of(&s.encode_bank(BANK_ON_BUILT, 0)), Some(built));
        assert_eq!(foreign_link(&s.encode_bank(BANK_ON_BUILT, 0)), None);
        assert_eq!(bank_link_of(&other), None);
        assert_eq!(foreign_link(&other), Some(if cfg!(feature = "bank-can") { "RS485" } else { "CAN" }));
        assert!(!bank_byte_ok(BANK_ON_OTHER as u16));
        bank_loaded(&other);
        assert_eq!(bank_byte(), 0, "reads as off");
        bank_loaded(&s.encode_bank(BANK_ON_BUILT, 0));
        assert_eq!(bank_byte(), BANK_ON_BUILT);
        BANK_BYTE_NOW.store(0, Ordering::Release);
        // The UART4 baud in byte 6 bits 6-7 leaves the slots alone, and back.
        let r = with_uart4_baud(s.encode_bank(0b011, 4), 115_200);
        if !cfg!(feature = "bank-can") {
            assert_eq!(bank_link_of(&r), Some(BankLink::Rs485 { slots: 4 }));
        }
        assert_eq!(uart4_baud_of(&r), 115_200);
        assert_eq!(r[SLOTS_BYTE], 1 << 6 | 4);
        // Reserved bits, link 2 (USART2, not built) or 3: no bank.
        for bad in [0b010u8, 0b101, 0b111, 0b1001, 0x21, 0xFF] {
            assert_eq!(bank_link_of(&s.encode_bank(bad, 0)), None, "{bad:#b}");
            assert_eq!(foreign_link(&s.encode_bank(bad, 0)), None, "{bad:#b}");
            assert!(!bank_byte_ok(bad as u16));
        }
        assert!(bank_byte_ok(0) && bank_byte_ok(BANK_ON_BUILT as u16));
        assert!(slots_ok(0) && slots_ok(2) && slots_ok(16) && !slots_ok(1) && !slots_ok(17));
    }

    #[test]
    fn the_uart4_baud() {
        let s = Settings { full_charge_request_days: 20 };
        for bank in [false, true] {
            let fast = with_uart4_baud(s.encode_with(bank), 115_200);
            assert_eq!(uart4_baud_of(&fast), 115_200);
            assert_eq!(Settings::decode(&fast), Some(s), "older builds read it as before");
            assert_eq!(bank_mode_of(&fast), bank, "the bank byte stays");
            assert_eq!(fast[UART4_BYTE], 1 << 6);
            assert_eq!(uart4_baud_of(&with_uart4_baud(fast, 19_200)), 19_200);
        }
        // A record of an older build (byte 6 = 0), no record, a bad check,
        // a code no build sets, an unknown baud.
        assert_eq!(uart4_baud_of(&s.encode_with(false)), 19_200);
        assert_eq!(uart4_baud_of(&[0xFF; RECORD_LEN]), 19_200);
        let mut bad = with_uart4_baud(s.encode_with(false), 115_200);
        bad[3] ^= 1;
        assert_eq!(uart4_baud_of(&bad), 19_200);
        let mut r = s.encode_with(false);
        r[UART4_BYTE] = 3 << 6;
        r[7] = check(&r[..7]);
        assert_eq!(uart4_baud_of(&r), 19_200);
        assert_eq!(uart4_baud_of(&with_uart4_baud(s.encode_with(false), 57_600)), 19_200);
        // Bits 0-5 of byte 6 are not ours: kept.
        let mut r = s.encode_with(false);
        r[UART4_BYTE] = 0x15;
        assert_eq!(with_uart4_baud(r, 115_200)[UART4_BYTE], 0x55);
    }

    #[test]
    fn set_uart4_baud_validates() {
        let _l = crate::shared::test_statics(); // UART4_BAUD, SAVE_REQ
        assert!(!set_uart4_baud(57_600));
        assert_eq!(uart4_baud(), DEFAULT_UART4_BAUD);
        assert!(set_uart4_baud(115_200));
        assert_eq!(uart4_baud(), 115_200);
        assert_eq!(uart4_baud_of(&Settings::DEFAULT.encode()), 115_200);
        // The persist task's read after the write does not undo it.
        uart4_baud_loaded(&Settings::DEFAULT.encode_with(false));
        assert_eq!(uart4_baud(), 115_200);
        // SAVE_REQ stays set: `set_validates_and_bumps_generation` runs
        // at the same time and takes it.
        assert!(set_uart4_baud(19_200));
    }

    /// The two copies: the newer valid one; a save cut short at any byte
    /// leaves the one before; the old single record at 88 is kept and
    /// copied; nothing valid gives the defaults (bank off, 19200).
    #[test]
    fn copies_and_the_old_record() {
        use crate::storage::copies::{copy_of, Loaded};
        // A copy as the persist task saves it: the record, sealed.
        let copy_bytes = |r: &[u8; RECORD_LEN], seq| crate::storage::copies::sealed::<COPY_LEN>(r, seq);
        let s = |d| Settings { full_charge_request_days: d };
        let erased = [[0xFFu8; COPY_LEN]; 2];
        let (r, l) = pick(&erased);
        assert_eq!((Settings::decode(&r), bank_link_of(&r), uart4_baud_of(&r)), (None, None, 19_200));
        assert_eq!(l, Loaded { copy: None, next_seq: 1, copy_needed: false });
        // A record from before the second copy (the development pack's kind:
        // request days 20, bank off, 115200), its trailer bytes erased.
        let old = with_uart4_baud(s(20).encode_bank(0, 0), 115_200);
        let mut e = erased;
        e[0][..RECORD_LEN].copy_from_slice(&old);
        let (r, l) = pick(&e);
        assert_eq!((r, l), (old, Loaded { copy: Some(0), next_seq: 1, copy_needed: true }));
        // The start writes copy 1 from it; one cut short keeps the old one.
        let c1 = copy_bytes(&r, l.next_seq);
        assert_eq!(copy_of(l.next_seq), 1);
        for cut in 0..COPY_LEN {
            let mut t = e;
            t[1][..cut].copy_from_slice(&c1[..cut]);
            assert_eq!(pick(&t).0, old, "cut at {cut}");
        }
        e[1] = c1;
        let (r, l) = pick(&e);
        assert_eq!((r, l.copy, l.next_seq, l.copy_needed), (old, Some(1), 2, true));
        // Saves alternate; a save cut short at any byte leaves the one before.
        let mut seq = l.next_seq;
        for d in [30u16, 40, 50] {
            let k = copy_of(seq);
            let new = copy_bytes(&with_uart4_baud(s(d).encode_bank(BANK_ON_BUILT, 4), 115_200), seq);
            for cut in 0..COPY_LEN {
                let mut t = e;
                t[k][..cut].copy_from_slice(&new[..cut]);
                let (r, lt) = pick(&t);
                assert_eq!(r, *record_of(&e[1 - k]), "cut at {cut}");
                assert_eq!(lt.next_seq, seq, "the same copy again");
            }
            e[k] = new;
            let (r, l) = pick(&e);
            assert_eq!((Settings::decode(&r), uart4_baud_of(&r), l.copy, l.copy_needed), (Some(s(d)), 115_200, Some(k), false));
            assert!(bank_link_of(&r).is_some());
            // Older builds read the 8 bytes at 88: copy 0 is their record.
            assert_eq!(Settings::decode(record_of(&e[0])).is_some(), true);
            seq = l.next_seq;
        }
    }

    #[test]
    fn set_validates_and_bumps_generation() {
        let _l = crate::shared::test_statics(); // the settings in force, SAVE_REQ
        let g = crate::config::GENERATION.load(Ordering::Acquire);
        assert!(!set(Settings { full_charge_request_days: 400 }));
        assert!(set(Settings { full_charge_request_days: 30 }));
        assert_eq!(get().full_charge_request_days, 30);
        assert!(crate::config::GENERATION.load(Ordering::Acquire) > g);
        assert!(SAVE_REQ.swap(false, Ordering::AcqRel));
        assert!(set(Settings::DEFAULT));
        assert_eq!(get().full_charge_request_secs(), 15 * 86_400);
        SAVE_REQ.store(false, Ordering::Release);
    }
}

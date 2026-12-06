//! FC04 0x1800 "PCS-Control-Info" and the LCD's protocol-list query: what
//! OpenSeplos runs, in C V1.5D's block format and with C's numbers.
//!
//! **Deliberate difference** (IMPROVEMENTS.md 25): C reports its table of
//! 25 inverter models (flash 0x0801FB80, `PROTOCOLS.md`); OpenSeplos runs
//! two protocols and every block says which ([`protocol`]): Victron CAN
//! for cfg+0xD0 = 5, Pylon CAN for every other value, C's RS485 entries
//! (8-15, 17, 18) included: OpenSeplos has no RS485 inverter protocol (the
//! Seplos ASCII one is retired, `attic/rs485_ascii.rs`). The LCD's list is
//! entries 0-5, then C's end marker:
//!
//! | Entry | Model ("N:") | Protocol ("P:") |
//! |---|---|---|
//! | 0 | Pylon inverters | Pylon CAN 1.2 |
//! | 1-4 | runs as Pylon | Pylon CAN 1.2 |
//! | 5 | Victron GX | Victron CAN 3.85 |
//! | 6 | over cnt | over cnt |
//!
//! The entry numbers stay C's numbers (cfg+0xD0) everywhere: the LCD
//! downloads the list only when it powers up, and flashing the BMS does not
//! power it up, so after a flash it keeps the previous firmware's list and
//! writes that list's numbers. (A 0-2 list for the three protocols, with
//! the LCD's writes translated, ran on the development pack on 2026-11-26: the LCD
//! still held C's 25 entries and wrote 5 for Victron, which the
//! translation refused; a 2 for its "Goodwe" would have stored the RS485
//! protocol.) C reads the same config page after a downgrade, and
//! BMS-Studio writes C's numbers too.
//!
//! Only the LCD downloads the list. BMS-Studio's protocol dropdown is its
//! own table (`ProtocolRtu_BMS.dat`, an Access database, table `PCT`: 19
//! entries, IDs 0-18 = C's numbers, in the copy decompiled here); it reads
//! the current block (index into its list, model, name, version shown as
//! "x.y") and writes the chosen number (`ReqPCSControlFrame`,
//! `SetPCSProtocolFrame`).
//!
//! The block, read raw (memory order): +0 u16 protocol number (LE), +2 CAN
//! bit rate in kbit/s or RS485 baud (BE), +4 model (32 B), +0x24 protocol
//! name (32 B), +0x44 version (2 ASCII digits), +0x46 flag word. As in C:
//!
//! - **Current block** (C RAM 0x20001142): cfg+0xD0 and what runs for it.
//! - **Query** (FC10 0x1823 = n from the LCD, C 0x08013106 / scheduler
//!   0x08011E64): the block for entry n: cfg+0xD0, then entry n's bit rate,
//!   model, name and version, and flag word 0x0080. Past the end of the
//!   list the block is zeroed and gets "over cnt\r\n" (C RAM 0x2000036C) at
//!   +4 and +0x24: the LCD walks the list from 0 at its power-up and stops
//!   there (that is how one LCD handles V1.43l's 21 entries and V1.5D's
//!   25). FC04 0x1800 from the LCD port then returns that block (C
//!   0x080127A4); every other port gets the current block.
//! - **Select** (FC10 0x1800 = n, `handler`): cfg+0xD0 = n from every port.
//!
//! Names: the LCD shows 18 characters of the model and 17 of the name. The
//! version in the name is what the frames were checked against: Victron
//! has no versioned public spec, so 3.85 is the Venus OS release whose
//! CAN-bus BMS decoder `VICTRON_GX.md` was read from; Pylon 1.2 is the
//! Pylontech low-voltage CAN spec ("CAN-Bus-protocol-PYLON-low-voltage-
//! V1.2-20180408", as Pylontech's LV-Hub manuals cite it). The Pylon frames
//! follow C's entry 0 and what the Venus OS decoder reads; they have not
//! been checked against the V1.2 document itself.
//!
//! Rust takes "from the LCD port" as slave address 0xE0 (C's parser
//! accepts 0xE0 on USART2 and on the BLE/UART5 contexts too).

use core::sync::atomic::{AtomicU16, Ordering};

use crate::comms::can::victron::VICTRON_PROTOCOL_INDEX;

pub const BLOCK: usize = 0x48;
/// Block layout: +0 protocol number, +2 bit rate, then these.
const MODEL: usize = 0x04;
const NAME: usize = 0x24;
const VERSION: usize = 0x44;
const FLAGS: usize = 0x46;
const NONE: u16 = 0xFFFF;
/// C V1.5D RAM 0x2000036C.
const OVER: &[u8; 10] = b"over cnt\r\n";
/// The LCD's list: entries 0 to 5, so that it reaches Victron.
pub const LCD_ENTRIES: u16 = VICTRON_PROTOCOL_INDEX + 1;
/// C's table size: a 0x1800 write below it re-initialises the protocol
/// (V1.43l 0x0801168C), which ends a query.
const C_PROTOCOLS: u16 = 25;

/// What a block says about a protocol.
pub struct Protocol {
    /// CAN bit rate in kbit/s, or the RS485 baud.
    pub rate: u16,
    pub model: &'static str,
    pub name: &'static str,
    /// Two ASCII digits, as C's table ("12" = 1.2); NUL: none.
    pub version: [u8; 2],
}

pub const PYLON: Protocol = Protocol { rate: 500, model: "Pylon inverters", name: "Pylon CAN 1.2", version: *b"12" };
/// The other CAN entries: Pylon too.
pub const AS_PYLON: Protocol = Protocol { model: "runs as Pylon", ..PYLON };
pub const VICTRON: Protocol = Protocol { rate: 500, model: "Victron GX", name: "Victron CAN 3.85", version: [0, 0] };

static QUERY: AtomicU16 = AtomicU16::new(NONE);

/// What OpenSeplos runs for cfg+0xD0 = `index` (as `main.rs` and the CAN
/// task pick it).
pub fn protocol(index: u16) -> &'static Protocol {
    if index == VICTRON_PROTOCOL_INDEX {
        &VICTRON
    } else if index == 0 {
        &PYLON
    } else {
        &AS_PYLON
    }
}

/// The block for protocol `p` with `number` in the first word.
fn block(p: &Protocol, number: u16) -> [u8; BLOCK] {
    let mut b = [0u8; BLOCK];
    b[0..2].copy_from_slice(&number.to_le_bytes());
    b[2..4].copy_from_slice(&p.rate.to_be_bytes());
    b[MODEL..MODEL + p.model.len()].copy_from_slice(p.model.as_bytes());
    b[NAME..NAME + p.name.len()].copy_from_slice(p.name.as_bytes());
    b[VERSION..FLAGS].copy_from_slice(&p.version);
    b
}

/// The current block while cfg+0xD0 = `index`.
pub fn current_block(index: u16) -> [u8; BLOCK] {
    block(protocol(index), index)
}

/// FC10 0x1823 = value from the LCD port: query entry `value & 0x7F`.
pub fn query(value: u16) {
    QUERY.store(value & 0x7F, Ordering::Relaxed);
}

/// FC04 0x1800 for a request to `slave` while cfg+0xD0 = `index`.
pub fn read_block(slave: u8, index: u16) -> [u8; BLOCK] {
    let q = QUERY.load(Ordering::Relaxed);
    if slave != crate::comms::modbus::DISPLAY_BUS_ADDR || q == NONE {
        return current_block(index);
    }
    let mut b;
    if q < LCD_ENTRIES {
        b = block(protocol(q), index);
    } else {
        b = [0u8; BLOCK];
        b[MODEL..MODEL + OVER.len()].copy_from_slice(OVER);
        b[NAME..NAME + OVER.len()].copy_from_slice(OVER);
    }
    b[FLAGS] = 0x80;
    b
}

/// FC10 0x1800 = `value` with cfg+0xD0 `old` before it (C V1.5D
/// 0x080130C4). From the LCD port C sets the switch flag (current block
/// +0x46 |= 0x80 with the index), which its scheduler (0x08011E64) turns
/// into the query block for that entry; when the index changed and is in
/// C's table, the protocol re-init (V1.43l 0x0801168C) then copies the
/// current block over the query block, so reads get the current one again.
pub fn select(old: u16, value: u16, from_lcd: bool) {
    if from_lcd {
        query(value);
    }
    if value != old && value < C_PROTOCOLS {
        reset_query();
    }
}

/// No query: FC04 0x1800 reads the current block.
pub fn reset_query() {
    QUERY.store(NONE, Ordering::Relaxed);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the LCD shows: 18 characters of the model, 17 of the name; the
    /// fields are NUL-padded.
    #[test]
    fn names_fit_the_lcd() {
        for p in [&PYLON, &AS_PYLON, &VICTRON] {
            assert!(p.model.len() <= 18 && p.name.len() <= 17, "{}", p.model);
        }
    }

    /// cfg+0xD0 in the first word, what runs for it in the rest.
    #[test]
    fn current_block_says_what_runs() {
        let v = current_block(5);
        assert_eq!(&v[..4], &[5, 0, 0x01, 0xF4]);
        assert_eq!(&v[4..15], b"Victron GX\0");
        assert_eq!(&v[0x24..0x35], b"Victron CAN 3.85\0");
        assert_eq!(&v[0x44..0x48], &[0, 0, 0, 0]);
        let p = current_block(0);
        assert_eq!(&p[..4], &[0, 0, 0x01, 0xF4]);
        assert_eq!(&p[4..20], b"Pylon inverters\0");
        assert_eq!(&p[0x24..0x32], b"Pylon CAN 1.2\0");
        assert_eq!(&p[0x44..0x46], b"12");
        let a = current_block(2);
        assert_eq!((&a[..4], &a[4..18], &a[0x24..0x31]), (&[2u8, 0, 0x01, 0xF4][..], &b"runs as Pylon\0"[..], &b"Pylon CAN 1.2"[..]));
        // C's RS485 entries run as Pylon CAN too (no RS485 inverter protocol).
        let r = current_block(13);
        assert_eq!((&r[..4], &r[4..18], &r[0x24..0x31]), (&[13u8, 0, 0x01, 0xF4][..], &b"runs as Pylon\0"[..], &b"Pylon CAN 1.2"[..]));
        for i in 0..30u16 {
            let want = match i {
                5 => "Victron CAN 3.85",
                _ => "Pylon CAN 1.2",
            };
            assert_eq!(protocol(i).name, want, "{i}");
        }
    }

    #[test]
    fn lcd_query_walks_the_list() {
        let _l = crate::shared::test_statics(); // the query state
        reset_query();
        assert_eq!(read_block(0xE0, 5), current_block(5)); // no query yet
        query(0);
        let b = read_block(0xE0, 5);
        assert_eq!(&b[0..4], &[5, 0, 0x01, 0xF4]); // the active protocol
        assert_eq!(&b[4..19], b"Pylon inverters");
        assert_eq!(&b[0x24..0x31], b"Pylon CAN 1.2");
        assert_eq!(&b[0x44..0x48], &[b'1', b'2', 0x80, 0]);
        query(3);
        assert_eq!(&read_block(0xE0, 5)[4..17], b"runs as Pylon");
        query(5);
        let b = read_block(0xE0, 0);
        assert_eq!((&b[0..2], &b[0x24..0x34], b[0x46]), (&[0u8, 0][..], &b"Victron CAN 3.85"[..], 0x80));
        // The end of the list.
        for n in [6, 8, 25] {
            query(n);
            let b = read_block(0xE0, 5);
            assert_eq!((&b[0..4], &b[4..14], &b[0x24..0x2E], b[0x46]), (&[0u8; 4][..], &OVER[..], &OVER[..], 0x80));
        }
        // Other ports always get the current block.
        assert_eq!(read_block(0x00, 5), current_block(5));
        reset_query();
    }

    /// 0x1800 from the LCD: a new protocol ends the query, the same one
    /// leaves the queried entry.
    #[test]
    fn lcd_select() {
        let _l = crate::shared::test_statics(); // the query state
        reset_query();
        select(5, 0, true);
        assert_eq!(read_block(0xE0, 0), current_block(0));
        select(0, 0, true);
        assert_eq!(read_block(0xE0, 0)[0x46], 0x80);
        select(0, 5, false);
        assert_eq!(read_block(0xE0, 5), current_block(5));
        reset_query();
    }
}

//! The update session of the Rust bootloader: the Seplos protocol
//! (RFL/WFE/WFD/WFG, `frame`), over any [`Flash`]. Pure logic: the
//! bootloader runs it on the chip's flash controller, the tests on a
//! simulated flash with the F1 programming rules.
//!
//! Differences from the Seplos bootloader (0x08000580), all on the safe side:
//!
//! - **Addressed listening** ([`Listen::Addressed`]: the boot window, and
//!   download mode the application did not ask for): only an RFL whose ADR
//!   field is this pack's address is answered; everything else stays
//!   unanswered until then, so packs sharing a bus stay silent.
//! - WFE invalidates the application (erases the marker page with the
//!   [`crate::app::AppRecord`]) instead of nothing.
//! - WFD writes only into the application area; a page is erased once per
//!   session, the first time a packet touches it (the Seplos bootloader
//!   erases the packet's page every time, so a packet smaller than a page
//!   wipes its neighbours); a packet already in flash is not written again.
//! - WFG starts the application only when it checks out: every byte from
//!   0x08008000 to the end of what was written came from a packet of this
//!   session (no gap keeping an old application's bytes or the erased
//!   0xFF of a lost packet); the trailer (end-to-end CRC), required when
//!   the image claims one (`app::claimed_trailer`), or without one a
//!   recorded CRC; and the vector table. Otherwise 'N' 2 and download mode
//!   stays.

use crate::app::{self, AppRecord};
use crate::frame::{self, err, BadFrame};
use crate::layout::{page_of, APP_BASE, APP_END, APP_RECORD, FLASH_BASE, FLASH_SIZE, MARKER, PAGE_SIZE};

/// The flash, as the session needs it.
pub trait Flash {
    /// `len` bytes at `addr` (memory-mapped on the chip).
    fn bytes(&self, addr: u32, len: usize) -> &[u8];
    /// Erase the page at `page`; false on a controller error.
    fn erase(&mut self, page: u32) -> bool;
    /// Program `data` (even length) at `addr` (even), half-word by
    /// half-word; false on a controller error.
    fn program(&mut self, addr: u32, data: &[u8]) -> bool;
}

pub fn blank(f: &impl Flash, addr: u32, len: usize) -> bool {
    f.bytes(addr, len).iter().all(|&b| b == 0xFF)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Listen {
    /// Only an RFL with ADR = this pack's address; silent otherwise.
    Addressed,
    /// The application asked for download mode (or there is none): RFL
    /// with ADR 0 or this pack's address; errors answered as the Seplos
    /// bootloader answers them.
    Open,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum State {
    Idle,
    /// An RFL was accepted.
    Ready,
    /// WFE accepted: WFD may write.
    Writing,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Nothing to send.
    Silent,
    /// Send the reply (`out[..n]`).
    Reply(usize),
    /// Send the reply, then start the application.
    ReplyAndStart(usize),
}

const APP_PAGES: usize = ((APP_END - APP_BASE) / PAGE_SIZE) as usize;

pub struct Session {
    /// This pack's update address (`crate::pack`).
    pub addr: u8,
    pub listen: Listen,
    state: State,
    /// Application pages erased in this session.
    erased: [u32; APP_PAGES.div_ceil(32)],
    /// The end of what WFD wrote (0: nothing).
    end: u32,
    /// The end of what WFD wrote without a gap from [`APP_BASE`]: packets
    /// in order, or again (a retry). WFG needs it to reach `end`.
    contig: u32,
    /// A WFE was accepted: the application is being replaced.
    started: bool,
    /// A WFG wrote the record of what this session downloaded.
    installed: bool,
}

impl Session {
    pub fn new(addr: u8, listen: Listen) -> Session {
        Session {
            addr,
            listen,
            state: State::Idle,
            erased: [0; APP_PAGES.div_ceil(32)],
            end: 0,
            contig: APP_BASE,
            started: false,
            installed: false,
        }
    }

    /// A WFE was accepted in this session (the marker page was erased and
    /// pages may have been written): an idle download mode then switches
    /// the pack off instead of starting the application.
    pub fn started_writing(&self) -> bool {
        self.started
    }

    /// A WFG wrote the record for an application this session downloaded
    /// and checked: the update path works end to end.
    pub fn installed(&self) -> bool {
        self.installed
    }

    /// An RFL was accepted: the session is in download mode proper.
    pub fn accepted(&self) -> bool {
        self.state != State::Idle
    }

    /// Answer errors (checksum, unknown command): open listening or an
    /// accepted RFL.
    fn talks(&self) -> bool {
        self.listen == Listen::Open || self.accepted()
    }

    fn page_bit(page: u32) -> (usize, u32) {
        let k = ((page - APP_BASE) / PAGE_SIZE) as usize;
        (k / 32, 1 << (k % 32))
    }

    /// Handle one complete frame body (CID1..CHK). `out` takes the reply
    /// (at least `frame::MAX_DATA + 17` bytes).
    pub fn handle(&mut self, body: &[u8], flash: &mut impl Flash, out: &mut [u8], crc32: impl Fn(&[u8]) -> u32) -> Outcome {
        let req = match frame::parse(body) {
            Ok(r) => r,
            Err(BadFrame::Checksum { cid }) | Err(BadFrame::Length { cid }) => {
                return if self.talks() { Outcome::Reply(frame::nak(out, cid, err::CHECKSUM)) } else { Outcome::Silent };
            }
        };
        let cid2 = [req.cid[0], req.cid[1]];
        let nak = |out: &mut [u8], code| Outcome::Reply(frame::nak(out, cid2, code));
        let ok = |out: &mut [u8]| Outcome::Reply(frame::ok(out, cid2, &[]));
        match &req.cid {
            b"RFL" | b"REL" => {
                let mine = (req.adr == self.addr as u16 && self.addr != crate::pack::NO_ADDRESS)
                    || (self.listen == Listen::Open && req.adr == 0);
                if !mine {
                    return Outcome::Silent;
                }
                // As the Seplos bootloader: an RFL (re)starts the session.
                self.state = State::Ready;
                Outcome::Reply(frame::ok(out, cid2, &frame::PACKET.to_be_bytes()))
            }
            _ if !self.talks() => Outcome::Silent,
            b"WFE" | b"WEE" => {
                if self.state == State::Idle {
                    return nak(out, err::SEQUENCE);
                }
                // From here on the application is being replaced: no record.
                if !blank(flash, MARKER, PAGE_SIZE as usize) && (!flash.erase(MARKER) || !blank(flash, MARKER, PAGE_SIZE as usize)) {
                    return nak(out, err::VERIFY);
                }
                self.state = State::Writing;
                self.started = true;
                self.erased = [0; APP_PAGES.div_ceil(32)];
                self.end = 0;
                self.contig = APP_BASE;
                ok(out)
            }
            b"WFD" => {
                if self.state != State::Writing {
                    return nak(out, err::COMMAND);
                }
                let (addr, data) = (req.address(), req.data);
                let n = data.len() as u32;
                if n == 0 || addr < APP_BASE || addr + n > APP_END {
                    return nak(out, err::SEQUENCE);
                }
                // Already written in this session (a retry after a lost
                // reply): leave it. Otherwise write, erasing each page the
                // first time (a packet that happens to match the old
                // application is written too: a later packet's first erase
                // of its page would wipe it).
                let again = self.all_erased(addr, n) && flash.bytes(addr, data.len()) == data;
                if !again && !self.write(flash, addr, data) {
                    return nak(out, err::VERIFY);
                }
                self.end = self.end.max(addr + n);
                if addr <= self.contig {
                    self.contig = self.contig.max(addr + n);
                }
                ok(out)
            }
            b"WFG" => {
                if self.state != State::Writing || self.end == 0 {
                    // Nothing written: leave download mode if the application is good.
                    return if app_valid(flash, &crc32).is_some() {
                        Outcome::ReplyAndStart(frame::ok(out, cid2, &[]))
                    } else {
                        nak(out, err::SEQUENCE)
                    };
                }
                // A gap (a packet lost, or sent out of order and the gap
                // never filled): old or erased bytes inside the image.
                if self.contig != self.end {
                    return nak(out, err::VERIFY);
                }
                let image = flash.bytes(APP_BASE, (self.end - APP_BASE) as usize);
                let rec = match app::record_after_download(image, &crc32) {
                    Ok(r) => r,
                    Err(_) => return nak(out, err::VERIFY),
                };
                if !write_record(flash, &rec) {
                    return nak(out, err::VERIFY);
                }
                self.installed = true;
                self.state = State::Ready;
                Outcome::ReplyAndStart(frame::ok(out, cid2, &[]))
            }
            b"RFD" => {
                // Read back (the emulator model's command; fake_updater --readback).
                let len = if req.data.len() >= 2 { u16::from_be_bytes([req.data[0], req.data[1]]) as usize } else { 0 };
                let addr = req.address();
                if len > frame::MAX_DATA || addr + len as u32 > FLASH_BASE + FLASH_SIZE {
                    return nak(out, err::LENGTH);
                }
                let data = flash.bytes(addr, len);
                Outcome::Reply(frame::build(out, *b"RFD", req.adr, data))
            }
            _ => nak(out, err::COMMAND),
        }
    }

    fn all_erased(&self, addr: u32, n: u32) -> bool {
        let mut page = page_of(addr);
        while page <= page_of(addr + n - 1) {
            let (w, bit) = Self::page_bit(page);
            if self.erased[w] & bit == 0 {
                return false;
            }
            page += PAGE_SIZE;
        }
        true
    }

    /// Write a packet: erase each page the first time this session touches
    /// it, and again if the target is not blank (the same packet sent with
    /// other data); program; verify.
    fn write(&mut self, flash: &mut impl Flash, addr: u32, data: &[u8]) -> bool {
        let n = data.len() as u32;
        let (first, last) = (page_of(addr), page_of(addr + n - 1));
        let mut page = first;
        while page <= last {
            let (w, bit) = Self::page_bit(page);
            if self.erased[w] & bit == 0 {
                if !flash.erase(page) {
                    return false;
                }
                self.erased[w] |= bit;
            }
            page += PAGE_SIZE;
        }
        if !blank(flash, addr, data.len()) {
            let mut page = first;
            while page <= last {
                if !flash.erase(page) {
                    return false;
                }
                page += PAGE_SIZE;
            }
        }
        // Half-words: an odd last byte goes with 0xFF.
        let even = data.len() & !1;
        if even > 0 && !flash.program(addr, &data[..even]) {
            return false;
        }
        if even < data.len() && !flash.program(addr + even as u32, &[data[even], 0xFF]) {
            return false;
        }
        flash.bytes(addr, data.len()) == data
    }
}

/// Program an [`AppRecord`] into the marker page (erased first if it is
/// not blank there) and check it reads back.
pub fn write_record(flash: &mut impl Flash, rec: &AppRecord) -> bool {
    let b = rec.encode();
    if !blank(flash, APP_RECORD, b.len()) && !flash.erase(MARKER) {
        return false;
    }
    flash.program(APP_RECORD, &b) && AppRecord::parse(flash.bytes(APP_RECORD, b.len())) == Some(*rec)
}

/// The application's record, if it is valid and the application matches it.
pub fn app_valid(flash: &impl Flash, crc32: impl Fn(&[u8]) -> u32) -> Option<AppRecord> {
    let rec = AppRecord::parse(flash.bytes(APP_RECORD, app::RECORD_LEN))?;
    rec.matches(flash.bytes(APP_BASE, rec.len as usize), crc32).then_some(rec)
}

/// Modbus FC10 0x1519 = 0x55AA (UpdateBMS's "enter the bootloader"), as the
/// Seplos bootloader recognises it in its byte stream (0x0800163C, template
/// 0x080017CE): any address, then the fixed bytes, then a valid CRC.
pub struct EnterBootMatcher {
    last: [u8; 11],
    n: usize,
}

pub const ENTER_BOOT: [u8; 8] = [0x10, 0x15, 0x19, 0x00, 0x01, 0x02, 0x55, 0xAA];

impl Default for EnterBootMatcher {
    fn default() -> Self {
        Self::new()
    }
}

impl EnterBootMatcher {
    pub const fn new() -> Self {
        EnterBootMatcher { last: [0; 11], n: 0 }
    }

    /// Feed one byte; `Some(addr)` when the last 11 bytes are the request.
    pub fn push(&mut self, b: u8) -> Option<u8> {
        self.last.copy_within(1.., 0);
        self.last[10] = b;
        self.n = (self.n + 1).min(11);
        if self.n == 11 && self.last[1..9] == ENTER_BOOT && modbus_crc(&self.last[..9]) == [self.last[9], self.last[10]] {
            self.n = 0;
            return Some(self.last[0]);
        }
        None
    }
}

/// The echo the Seplos bootloader sends (0x08001714): the first 6 bytes and their CRC.
pub fn enter_boot_echo(addr: u8) -> [u8; 8] {
    let mut e = [addr, 0x10, 0x15, 0x19, 0x00, 0x01, 0, 0];
    let c = modbus_crc(&e[..6]);
    e[6..].copy_from_slice(&c);
    e
}

pub fn modbus_crc(b: &[u8]) -> [u8; 2] {
    let mut c: u16 = 0xFFFF;
    for &x in b {
        c ^= x as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xA001 } else { c >> 1 };
        }
    }
    c.to_le_bytes()
}

#[cfg(test)]
pub mod sim {
    //! A flash with the F1 rules (RM0008): a half-word programs only over
    //! 0xFFFF, or to 0x0000 over anything.
    extern crate std;
    use super::Flash;
    use crate::layout::{FLASH_BASE, FLASH_SIZE, PAGE_SIZE};
    use std::vec::Vec;

    pub struct SimFlash {
        pub mem: Vec<u8>,
        pub zero_ok: bool,
        pub ops: usize,
        /// Stop working (a power cut) after this many operations.
        pub cut_after: Option<usize>,
        pub erases: Vec<u32>,
    }

    impl SimFlash {
        #[allow(clippy::new_without_default)]
        pub fn new() -> SimFlash {
            SimFlash { mem: std::vec![0xFF; FLASH_SIZE as usize], zero_ok: true, ops: 0, cut_after: None, erases: Vec::new() }
        }

        fn off(&self, addr: u32) -> usize {
            (addr - FLASH_BASE) as usize
        }

        pub fn put(&mut self, addr: u32, data: &[u8]) {
            let o = self.off(addr);
            self.mem[o..o + data.len()].copy_from_slice(data);
        }

        fn alive(&mut self) -> bool {
            self.ops += 1;
            self.cut_after.is_none_or(|c| self.ops <= c)
        }
    }

    impl Default for SimFlash {
        fn default() -> Self {
            Self::new()
        }
    }

    impl Flash for SimFlash {
        fn bytes(&self, addr: u32, len: usize) -> &[u8] {
            let o = self.off(addr);
            &self.mem[o..o + len]
        }

        fn erase(&mut self, page: u32) -> bool {
            assert_eq!(page % PAGE_SIZE, 0);
            if !self.alive() {
                return false;
            }
            self.erases.push(page);
            let o = self.off(page);
            self.mem[o..o + PAGE_SIZE as usize].fill(0xFF);
            true
        }

        fn program(&mut self, addr: u32, data: &[u8]) -> bool {
            assert!(addr.is_multiple_of(2) && data.len().is_multiple_of(2));
            for (k, hw) in data.chunks(2).enumerate() {
                if !self.alive() {
                    return false;
                }
                let o = self.off(addr) + 2 * k;
                let old = u16::from_le_bytes([self.mem[o], self.mem[o + 1]]);
                let new = u16::from_le_bytes([hw[0], hw[1]]);
                if old != 0xFFFF && !(new == 0 && self.zero_ok) {
                    return false; // PGERR
                }
                self.mem[o..o + 2].copy_from_slice(hw);
            }
            true
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::sim::SimFlash;
    use super::*;
    use crate::app::{Kind, Trailer, FLAG_CONFIRMS_BOOT};
    use crate::crc::crc32;
    use crate::layout::MARKER_BOOT;
    use crate::BOARD_ID;
    use std::vec::Vec;

    fn image(len: usize, trailer: bool) -> Vec<u8> {
        let mut a: Vec<u8> = (0..len).map(|i| (i * 31 + 7) as u8).collect();
        a[0..4].copy_from_slice(&0x2000_FFE0u32.to_le_bytes());
        a[4..8].copy_from_slice(&(APP_BASE + 0x201).to_le_bytes());
        if trailer {
            let t = Trailer { kind: Kind::App, len: len as u32, crc: crc32(&a), board: BOARD_ID, flags: FLAG_CONFIRMS_BOOT, base: APP_BASE };
            a.extend_from_slice(&t.encode());
        }
        a
    }

    fn req(cid: &[u8; 3], adr: u16, data: &[u8]) -> Vec<u8> {
        let mut out = std::vec![0u8; data.len() + 17];
        let n = frame::build(&mut out, *cid, adr, data);
        out[4..n - 4].to_vec()
    }

    struct Run {
        s: Session,
        f: SimFlash,
        out: Vec<u8>,
    }

    impl Run {
        fn new(addr: u8, listen: Listen) -> Run {
            Run { s: Session::new(addr, listen), f: SimFlash::new(), out: std::vec![0; frame::BUF_LEN + 17] }
        }

        /// The reply's CID3 ('B'/'N'/'D') and first data byte, or None for silence.
        fn send(&mut self, cid: &[u8; 3], adr: u16, data: &[u8]) -> Option<(u8, Option<u8>, bool)> {
            let body = req(cid, adr, data);
            let (n, start) = match self.s.handle(&body, &mut self.f, &mut self.out, crc32) {
                Outcome::Silent => return None,
                Outcome::Reply(n) => (n, false),
                Outcome::ReplyAndStart(n) => (n, true),
            };
            let r = frame::parse(&self.out[4..n - 4]).unwrap();
            Some((r.cid[2], r.data.first().copied(), start))
        }

        fn download(&mut self, img: &[u8], packet: usize) -> Option<(u8, Option<u8>, bool)> {
            assert_eq!(self.send(b"RFL", 0, &[]), Some((b'B', Some(0x08), false)));
            assert_eq!(self.send(b"WFE", 0, &[]), Some((b'B', None, false)));
            for (k, chunk) in img.chunks(packet).enumerate() {
                let addr = APP_BASE + (k * packet) as u32;
                assert_eq!(self.send(b"WFD", ((addr & 0xFFFFF) >> 4) as u16, chunk), Some((b'B', None, false)));
            }
            self.send(b"WFG", 0, &[])
        }
    }

    #[test]
    fn update_with_trailer_writes_the_record() {
        let mut r = Run::new(0, Listen::Open);
        // An old application and its "BOOT"-less marker page with a record.
        r.f.put(APP_BASE, &[0x11; 9000]);
        r.f.put(APP_RECORD, &[0u8; 8]);
        let img = image(20_000, true);
        assert_eq!(r.download(&img, 2048), Some((b'B', None, true)));
        assert_eq!(r.f.bytes(APP_BASE, img.len()), &img[..]);
        let rec = app_valid(&r.f, crc32).expect("record");
        assert_eq!((rec.source, rec.len, rec.flags), (app::Source::Trailer, 20_000, FLAG_CONFIRMS_BOOT));
        // Marker word 0 stays erased: the Seplos bootloader does not jump past us.
        assert_eq!(r.f.bytes(MARKER, 4), &[0xFF; 4]);
        // Each page erased once (10 pages) plus the marker page at WFE.
        assert_eq!(r.f.erases.len(), 11);
    }

    #[test]
    fn small_and_repeated_packets() {
        let mut r = Run::new(0, Listen::Open);
        let img = image(5000, false);
        // Old contents: the same as the new image in its first 512 bytes, then other.
        r.f.put(APP_BASE, &[0x11; 8192]);
        r.f.put(APP_BASE, &img[..512]);
        assert_eq!(r.send(b"RFL", 0, &[]).unwrap().0, b'B');
        assert_eq!(r.send(b"WFE", 0, &[]).unwrap().0, b'B');
        // 512-byte packets (a page takes 4): earlier packets of a page survive.
        for (k, chunk) in img.chunks(512).enumerate() {
            let adr = ((APP_BASE + 512 * k as u32) & 0xFFFFF) >> 4;
            assert_eq!(r.send(b"WFD", adr as u16, chunk).unwrap().0, b'B');
            // The same packet twice (a retry after a lost reply): fine, not rewritten.
            assert_eq!(r.send(b"WFD", adr as u16, chunk).unwrap().0, b'B');
        }
        assert_eq!(r.f.bytes(APP_BASE, img.len()), &img[..]);
        // The page the image ends in was erased, beyond the image: 0xFF.
        assert_eq!(r.f.bytes(APP_BASE + 5000, 4), &[0xFF; 4]);
        // A packet sent again with other data: its page is erased again and rewritten.
        let mut other = img[..512].to_vec();
        other[100] ^= 0xFF;
        assert_eq!(r.send(b"WFD", ((APP_BASE & 0xFFFFF) >> 4) as u16, &other).unwrap().0, b'B');
        assert_eq!(r.f.bytes(APP_BASE, 512), &other[..]);
        // Without a trailer the record holds the CRC of what is there.
        let (c, _, start) = r.send(b"WFG", 0, &[]).unwrap();
        assert!(c == b'B' && start);
        let rec = app_valid(&r.f, crc32).unwrap();
        assert_eq!((rec.source, rec.len), (app::Source::Written, 5000));
    }

    #[test]
    fn errors_as_the_seplos_bootloader() {
        let mut r = Run::new(0, Listen::Open);
        assert_eq!(r.send(b"WFE", 0, &[]), Some((b'N', Some(err::SEQUENCE), false))); // no RFL
        assert_eq!(r.send(b"WFD", 0x800, &[1, 2]), Some((b'N', Some(err::COMMAND), false))); // no WFE
        assert_eq!(r.send(b"XYZ", 0, &[]), Some((b'N', Some(err::COMMAND), false)));
        // A damaged frame: N 1.
        let mut body = req(b"RFL", 0, &[]);
        body[3] ^= 0; // LEN fine
        let l = body.len();
        body[l - 1] ^= 1;
        assert!(matches!(r.s.handle(&body, &mut r.f, &mut r.out, crc32), Outcome::Reply(_)));
        // Outside the application area: refused, nothing written.
        r.send(b"RFL", 0, &[]);
        r.send(b"WFE", 0, &[]);
        assert_eq!(r.send(b"WFD", 0x0000, &[0; 16]), Some((b'N', Some(err::SEQUENCE), false))); // the Seplos bootloader
        assert_eq!(r.send(b"WFD", ((MARKER & 0xFFFFF) >> 4) as u16, &[0; 16]), Some((b'N', Some(err::SEQUENCE), false)));
        assert_eq!(r.send(b"WFD", (((APP_END - 16) & 0xFFFFF) >> 4) as u16, &[0; 32]), Some((b'N', Some(err::SEQUENCE), false)));
        // WFG with nothing valid: N.
        assert_eq!(r.send(b"WFG", 0, &[]).unwrap().0, b'N');
    }

    #[test]
    fn bad_downloads_keep_download_mode() {
        // A damaged byte in flash under a trailer: WFG refuses.
        let mut r = Run::new(0, Listen::Open);
        let mut img = image(6000, true);
        img[3000] ^= 1; // the trailer's CRC no longer matches
        assert_eq!(r.download(&img, 2048), Some((b'N', Some(err::VERIFY), false)));
        assert!(app_valid(&r.f, crc32).is_none());
        // A vector table the jump would not survive.
        let mut r = Run::new(0, Listen::Open);
        let mut img = image(6000, false);
        img[0..4].copy_from_slice(&0x2001_0000u32.to_le_bytes());
        assert_eq!(r.download(&img, 2048), Some((b'N', Some(err::VERIFY), false)));
        // Erased marker page after WFE even if the update stops there.
        let mut r = Run::new(0, Listen::Open);
        r.f.put(APP_BASE, &image(6000, true));
        let rec = app::record_after_download(r.f.bytes(APP_BASE, 6032), crc32).unwrap();
        assert!(write_record(&mut r.f, &rec));
        assert!(app_valid(&r.f, crc32).is_some());
        r.send(b"RFL", 0, &[]);
        r.send(b"WFE", 0, &[]);
        assert!(app_valid(&r.f, crc32).is_none());
        assert!(r.s.started_writing());
        // WFG without data: the application is invalid now: N.
        assert_eq!(r.send(b"WFG", 0, &[]).unwrap().0, b'N');
    }

    #[test]
    fn a_gap_or_a_truncated_image_is_refused() {
        let send_all = |r: &mut Run, img: &[u8], skip: Option<usize>| {
            r.send(b"RFL", 0, &[]);
            r.send(b"WFE", 0, &[]);
            for (k, chunk) in img.chunks(2048).enumerate() {
                if Some(k) == skip {
                    continue;
                }
                let adr = ((APP_BASE + 2048 * k as u32) & 0xFFFFF) >> 4;
                assert_eq!(r.send(b"WFD", adr as u16, chunk).unwrap().0, b'B');
            }
            r.send(b"WFG", 0, &[]).unwrap()
        };
        // An old application in flash; the new one (no trailer, C-like)
        // with one packet missing in the middle: the old bytes of that page
        // would be inside the CRC. Refused, no record, no start.
        let old = image(20_000, false);
        let new: Vec<u8> = image(16_000, false).iter().map(|b| b ^ 0x5A).collect::<Vec<u8>>();
        let mut new = new;
        new[0..8].copy_from_slice(&old[0..8]); // valid vectors
        for skip in [1usize, 3, 6] {
            let mut r = Run::new(0, Listen::Open);
            r.f.put(APP_BASE, &old);
            let (c, d, start) = send_all(&mut r, &new, Some(skip));
            assert_eq!((c, d, start), (b'N', Some(err::VERIFY), false), "skip {skip}");
            assert!(app_valid(&r.f, crc32).is_none());
            assert!(!r.s.installed());
            // The missing packet sent late fills the gap: then it checks out.
            let adr = ((APP_BASE + 2048 * skip as u32) & 0xFFFFF) >> 4;
            let chunk = new.chunks(2048).nth(skip).unwrap();
            assert_eq!(r.send(b"WFD", adr as u16, chunk).unwrap().0, b'B');
            // (contig stops at the gap: a late packet does not reconnect
            // what was written after it.)
            assert_eq!(r.send(b"WFG", 0, &[]).unwrap().0, b'N');
        }
        // A last packet lost after the 0x1519 of an OpenSeplos image (the
        // claim in its vectors): refused although no gap is left.
        let claimed = crate::app::tests::claimed(9000, FLAG_CONFIRMS_BOOT);
        let mut r = Run::new(0, Listen::Open);
        let n = claimed.len().div_ceil(2048);
        let (c, d, _) = send_all(&mut r, &claimed[..(n - 1) * 2048], None);
        assert_eq!((c, d), (b'N', Some(err::VERIFY)));
        // Complete: accepted, and the session says it installed it.
        let mut r = Run::new(0, Listen::Open);
        assert_eq!(send_all(&mut r, &claimed, None), (b'B', None, true));
        assert!(r.s.installed());
        assert_eq!(app_valid(&r.f, crc32).unwrap().len, 9000);
        // C V1.43l's shape (no trailer, no claim) whole: accepted, as before.
        let mut r = Run::new(0, Listen::Open);
        assert_eq!(send_all(&mut r, &new, None), (b'B', None, true));
        assert_eq!(app_valid(&r.f, crc32).unwrap().source, app::Source::Written);
    }

    #[test]
    fn addressed_listening_stays_silent() {
        let mut r = Run::new(5, Listen::Addressed);
        // UpdateBMS's RFL (ADR 0), another pack's, and its update traffic: silence.
        assert_eq!(r.send(b"RFL", 0, &[]), None);
        assert_eq!(r.send(b"RFL", 4, &[]), None);
        assert_eq!(r.send(b"WFE", 0, &[]), None);
        assert_eq!(r.send(b"WFD", 0x800, &[0; 16]), None);
        assert_eq!(r.send(b"WFG", 0, &[]), None);
        assert_eq!(r.send(b"RFD", 0x800, &[0, 16]), None);
        let mut body = req(b"RFL", 0, &[]);
        let l = body.len();
        body[l - 1] ^= 1;
        assert_eq!(r.s.handle(&body, &mut r.f, &mut r.out, crc32), Outcome::Silent);
        assert!(!r.s.accepted());
        assert_eq!(r.f.ops, 0);
        // Its own address: answered, then a normal session.
        assert_eq!(r.send(b"RFL", 5, &[]), Some((b'B', Some(0x08), false)));
        assert!(r.s.accepted());
        assert_eq!(r.send(b"WFE", 0, &[]).unwrap().0, b'B');
        // A standalone pack (address 0) in its window takes UpdateBMS's RFL.
        let mut r = Run::new(0, Listen::Addressed);
        assert_eq!(r.send(b"RFL", 0, &[]).unwrap().0, b'B');
        // In a bank without an address: nothing in the window, not even ADR 0xFE.
        let mut r = Run::new(crate::pack::NO_ADDRESS, Listen::Addressed);
        assert_eq!(r.send(b"RFL", 0, &[]), None);
        assert_eq!(r.send(b"RFL", 0xFE, &[]), None);
        // Open listening (asked for download mode) in a bank: ADR 0 or its own.
        let mut r = Run::new(5, Listen::Open);
        assert_eq!(r.send(b"RFL", 4, &[]), None);
        assert_eq!(r.send(b"RFL", 0, &[]).unwrap().0, b'B');
    }

    #[test]
    fn power_cut_at_every_operation_never_leaves_a_valid_record_for_a_bad_image() {
        let img = image(7000, true);
        let old = image(9000, true);
        let mut cuts = 0;
        for cut in 0..60 {
            let mut r = Run::new(0, Listen::Open);
            r.f.put(APP_BASE, &old);
            let rec = app::record_after_download(&old, crc32).unwrap();
            assert!(write_record(&mut r.f, &rec));
            r.f.ops = 0;
            r.f.cut_after = Some(cut);
            r.send(b"RFL", 0, &[]);
            r.send(b"WFE", 0, &[]);
            for (k, chunk) in img.chunks(2048).enumerate() {
                let adr = ((APP_BASE + 2048 * k as u32) & 0xFFFFF) >> 4;
                r.send(b"WFD", adr as u16, chunk);
            }
            r.send(b"WFG", 0, &[]);
            // After power returns: either the new image complete with its record, the old one intact, or no record.
            match app_valid(&r.f, crc32) {
                Some(rec) if rec.len == 7000 => assert_eq!(r.f.bytes(APP_BASE, 7000), &img[..7000]),
                Some(rec) => {
                    assert_eq!(rec.len, 9000);
                    assert_eq!(r.f.bytes(APP_BASE, 9000), &old[..9000]);
                }
                None => cuts += 1,
            }
        }
        assert!(cuts > 0);
    }

    #[test]
    fn enter_boot_frame_and_echo() {
        // fake_updater's ENTER_BOOT / ENTER_BOOT_ACK for address 0.
        let q = [0u8, 16, 21, 25, 0, 1, 2, 85, 170, 82, 39];
        let mut m = EnterBootMatcher::new();
        let mut got = None;
        for &b in [0x01, 0x03].iter().chain(q.iter()) {
            got = m.push(b).or(got);
        }
        assert_eq!(got, Some(0));
        assert_eq!(enter_boot_echo(0), [0, 16, 21, 25, 0, 1, 213, 211]);
        let mut bad = q;
        bad[10] ^= 1;
        let mut m = EnterBootMatcher::new();
        assert!(bad.iter().all(|&b| m.push(b).is_none()));
        let _ = MARKER_BOOT;
    }
}

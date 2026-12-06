//! The application image: its trailer (added by `tools/mkimage.py`) and the
//! record the bootloader keeps for it in the marker page.
//!
//! **Trailer** (32 bytes, the last bytes of an image, 16-byte aligned):
//! states the image's length and CRC-32, so the bootloader can check end to
//! end, at WFG, that what the build made is what is in flash. Slot images
//! carry one too (kind [`Kind::Bootloader`]), for the tools. The C firmware
//! has none: the bootloader then records the CRC of what it wrote.
//!
//! **Trailer claim** (`tools/mkimage.py` since 2026-12-06): an image with
//! a trailer also says so at its start, in two reserved vector-table words
//! that the core never reads: word 7 (+0x1C) [`TRAILER_MAGIC`], word 8
//! (+0x20) the trailer's address. A download whose start claims a trailer
//! must end with exactly that trailer, valid: a truncated OpenSeplos image
//! is no longer taken for a C image without one. The C firmware's words
//! 7-10 are 0 (V1.43l, V1.5D), so it claims nothing; images made before the
//! claim are still accepted as before (their truncation goes unseen).
//!
//! **AppRecord** (32 bytes at [`crate::layout::APP_RECORD`], in the Seplos
//! marker page): written by the bootloader after a download (WFG) or by the
//! installer; erased with the page whenever an application asks for
//! download mode (Modbus 0x1519). The bootloader starts the application
//! only when the record is valid and the application's CRC matches it.

use crate::layout::{APP_BASE, APP_MAX, APP_SP_MAX, RAM_BASE};
use crate::{crc, rd16, rd32, wr16, wr32, BOARD_ID};

pub const TRAILER_LEN: usize = 32;
pub const TRAILER_MAGIC: u32 = u32::from_le_bytes(*b"OSTR");
pub const TRAILER_FORMAT: u16 = 1;

pub const RECORD_LEN: usize = 32;
pub const RECORD_MAGIC: u32 = u32::from_le_bytes(*b"OSAP");
pub const RECORD_FORMAT: u16 = 1;

/// The trailer claim in the image's vector table (reserved words 7 and 8).
pub const CLAIM_MAGIC_AT: usize = 0x1C;
pub const CLAIM_ADDR_AT: usize = 0x20;

/// The trailer address an image claims at its start, if it claims one.
pub fn claimed_trailer(img: &[u8]) -> Option<u32> {
    (rd32(img, CLAIM_MAGIC_AT) == TRAILER_MAGIC).then(|| rd32(img, CLAIM_ADDR_AT))
}

/// Trailer flag: the application confirms a good start (it clears
/// [`crate::bkp::DR_BOOT_COUNT`] after 60 s), so the bootloader counts
/// failed starts. Without it nothing is counted (the C firmware).
pub const FLAG_CONFIRMS_BOOT: u32 = 1 << 0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    App = 1,
    Bootloader = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trailer {
    pub kind: Kind,
    /// Bytes before the trailer, from `base`.
    pub len: u32,
    pub crc: u32,
    pub board: u32,
    pub flags: u32,
    /// Where the image starts: [`APP_BASE`], or a slot's base.
    pub base: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrailerError {
    /// No trailer magic: an image without one (the C firmware).
    Absent,
    /// The magic is there but the trailer is not valid: a damaged image.
    Damaged,
}

impl Trailer {
    pub fn parse(b: &[u8]) -> Result<Trailer, TrailerError> {
        if b.len() < TRAILER_LEN || rd32(b, 0) != TRAILER_MAGIC {
            return Err(TrailerError::Absent);
        }
        if rd16(b, 4) != TRAILER_FORMAT || b[7] != 0 || crc::crc32(&b[..28]) != rd32(b, 28) {
            return Err(TrailerError::Damaged);
        }
        let kind = match b[6] {
            1 => Kind::App,
            2 => Kind::Bootloader,
            _ => return Err(TrailerError::Damaged),
        };
        Ok(Trailer { kind, len: rd32(b, 8), crc: rd32(b, 12), board: rd32(b, 16), flags: rd32(b, 20), base: rd32(b, 24) })
    }

    pub fn encode(&self) -> [u8; TRAILER_LEN] {
        let mut b = [0u8; TRAILER_LEN];
        wr32(&mut b, 0, TRAILER_MAGIC);
        wr16(&mut b, 4, TRAILER_FORMAT);
        b[6] = self.kind as u8;
        wr32(&mut b, 8, self.len);
        wr32(&mut b, 12, self.crc);
        wr32(&mut b, 16, self.board);
        wr32(&mut b, 20, self.flags);
        wr32(&mut b, 24, self.base);
        let c = crc::crc32(&b[..28]);
        wr32(&mut b, 28, c);
        b
    }
}

/// How the record's CRC was obtained.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// From the image's trailer, checked against flash.
    Trailer = 1,
    /// Computed over what the download wrote (an image without a trailer).
    Written = 2,
    /// Written by the installer for the application already in flash.
    Installer = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AppRecord {
    pub source: Source,
    /// Bytes from [`APP_BASE`] the CRC covers.
    pub len: u32,
    pub crc: u32,
    pub board: u32,
    /// The trailer's flags ([`FLAG_CONFIRMS_BOOT`]); 0 without a trailer.
    pub flags: u32,
}

impl AppRecord {
    pub fn parse(b: &[u8]) -> Option<AppRecord> {
        if b.len() < RECORD_LEN || rd32(b, 0) != RECORD_MAGIC || rd16(b, 4) != RECORD_FORMAT || b[7] != 0 {
            return None;
        }
        if crc::crc32(&b[..28]) != rd32(b, 28) {
            return None;
        }
        let source = match b[6] {
            1 => Source::Trailer,
            2 => Source::Written,
            3 => Source::Installer,
            _ => return None,
        };
        let (len, board) = (rd32(b, 8), rd32(b, 16));
        #[allow(clippy::manual_range_contains)] // smaller in stage 0
        if len < 0x100 || len > APP_MAX || board != BOARD_ID {
            return None;
        }
        Some(AppRecord { source, len, crc: rd32(b, 12), board, flags: rd32(b, 20) })
    }

    pub fn encode(&self) -> [u8; RECORD_LEN] {
        let mut b = [0xFFu8; RECORD_LEN];
        wr32(&mut b, 0, RECORD_MAGIC);
        wr16(&mut b, 4, RECORD_FORMAT);
        b[6] = self.source as u8;
        b[7] = 0;
        wr32(&mut b, 8, self.len);
        wr32(&mut b, 12, self.crc);
        wr32(&mut b, 16, self.board);
        wr32(&mut b, 20, self.flags);
        let c = crc::crc32(&b[..28]);
        wr32(&mut b, 28, c);
        b
    }

    pub fn confirms_boot(&self) -> bool {
        self.flags & FLAG_CONFIRMS_BOOT != 0
    }

    /// The application in flash (`app`: from [`APP_BASE`], at least `len`
    /// bytes) matches this record.
    pub fn matches(&self, app: &[u8], crc32: impl Fn(&[u8]) -> u32) -> bool {
        match app.get(..self.len as usize) {
            Some(img) => vectors_ok(img) && crc32(img) == self.crc,
            None => false,
        }
    }
}

/// The application's vector table: an initial SP the Seplos jump accepts
/// (0x08000CE0: `sp & 0x2FFE0000 == 0x20000000`) with 16 bytes above it in
/// RAM (the jump pops them), a Thumb reset handler inside the image.
pub fn vectors_ok(img: &[u8]) -> bool {
    if img.len() < 0x100 {
        return false;
    }
    let (sp, reset) = (rd32(img, 0), rd32(img, 4));
    let end = APP_BASE + img.len() as u32;
    sp & 0x2FFE_0000 == RAM_BASE && sp > RAM_BASE && sp <= APP_SP_MAX && sp & 3 == 0 && reset & 1 == 1 && reset >= APP_BASE + 8 && reset < end
}

/// Why a download cannot be started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DownloadError {
    /// Nothing from 0x08008000 was written, or too little.
    Empty,
    /// The image's trailer is damaged or does not match flash.
    Trailer,
    /// The vector table is not one the start contract accepts.
    Vectors,
}

/// After a download (WFG): the record for the application in flash.
/// `app` is the flash from [`APP_BASE`] up to the end of what the download
/// wrote (the session has checked that all of it was written). With a
/// trailer at its end the trailer must match (end-to-end check); without
/// one, the CRC of what is there, unless the image claims a trailer
/// ([`claimed_trailer`]): then it must end with that trailer.
pub fn record_after_download(app: &[u8], crc32: impl Fn(&[u8]) -> u32) -> Result<AppRecord, DownloadError> {
    let n = app.len();
    if n < 0x100 || n > APP_MAX as usize {
        return Err(DownloadError::Empty);
    }
    let claim = claimed_trailer(app);
    if claim.is_some_and(|at| n < TRAILER_LEN + 0x100 || at != APP_BASE + (n - TRAILER_LEN) as u32) {
        return Err(DownloadError::Trailer);
    }
    let rec = if n >= TRAILER_LEN + 0x100 {
        match Trailer::parse(&app[n - TRAILER_LEN..]) {
            Ok(t) => {
                let len = (n - TRAILER_LEN) as u32;
                if t.kind != Kind::App || t.base != APP_BASE || t.board != BOARD_ID || t.len != len {
                    return Err(DownloadError::Trailer);
                }
                if crc32(&app[..len as usize]) != t.crc {
                    return Err(DownloadError::Trailer);
                }
                Some(AppRecord { source: Source::Trailer, len, crc: t.crc, board: BOARD_ID, flags: t.flags })
            }
            Err(TrailerError::Damaged) => return Err(DownloadError::Trailer),
            Err(TrailerError::Absent) if claim.is_some() => return Err(DownloadError::Trailer),
            Err(TrailerError::Absent) => None,
        }
    } else {
        None
    };
    let rec = match rec {
        Some(r) => r,
        None => AppRecord { source: Source::Written, len: n as u32, crc: crc32(app), board: BOARD_ID, flags: 0 },
    };
    if !vectors_ok(&app[..rec.len as usize]) {
        return Err(DownloadError::Vectors);
    }
    Ok(rec)
}

#[cfg(test)]
pub(crate) mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    fn app(len: usize, trailer: Option<u32>) -> Vec<u8> {
        let mut a: Vec<u8> = (0..len).map(|i| (i * 31 + 7) as u8).collect();
        a[0..4].copy_from_slice(&0x2000_FFE0u32.to_le_bytes());
        a[4..8].copy_from_slice(&(APP_BASE + 0x235).to_le_bytes());
        a[0x1C..0x2C].fill(0); // reserved vectors, as C and cortex-m-rt leave them
        if let Some(flags) = trailer {
            let t = Trailer { kind: Kind::App, len: len as u32, crc: crc::crc32(&a), board: BOARD_ID, flags, base: APP_BASE };
            a.extend_from_slice(&t.encode());
        }
        a
    }

    #[test]
    fn records_round_trip() {
        let r = AppRecord { source: Source::Trailer, len: 160_000, crc: 0xDEAD_BEEF, board: BOARD_ID, flags: 1 };
        let b = r.encode();
        assert_eq!(AppRecord::parse(&b), Some(r));
        for i in 0..RECORD_LEN {
            let mut d = b;
            d[i] ^= 0x40;
            assert_eq!(AppRecord::parse(&d), None, "byte {i}");
        }
        assert_eq!(AppRecord::parse(&[0xFF; 32]), None);
        let t = Trailer { kind: Kind::Bootloader, len: 9000, crc: 5, board: BOARD_ID, flags: 0, base: 0x0800_4800 };
        assert_eq!(Trailer::parse(&t.encode()), Ok(t));
        assert_eq!(Trailer::parse(&[0xFF; 32]), Err(TrailerError::Absent));
        let mut d = t.encode();
        d[9] ^= 1;
        assert_eq!(Trailer::parse(&d), Err(TrailerError::Damaged));
    }

    #[test]
    fn download_with_trailer() {
        let a = app(4096, Some(FLAG_CONFIRMS_BOOT));
        let r = record_after_download(&a, crc::crc32).unwrap();
        assert_eq!((r.source, r.len, r.flags), (Source::Trailer, 4096, FLAG_CONFIRMS_BOOT));
        assert!(r.confirms_boot());
        assert!(r.matches(&a, crc::crc32));
        // One byte of the image wrong in flash: refused.
        let mut d = a.clone();
        d[2000] ^= 1;
        assert_eq!(record_after_download(&d, crc::crc32), Err(DownloadError::Trailer));
        // The trailer damaged.
        let mut d = a.clone();
        let n = d.len();
        d[n - 20] ^= 1;
        assert_eq!(record_after_download(&d, crc::crc32), Err(DownloadError::Trailer));
        // A later byte changed after the record: no longer matches.
        let mut d = a.clone();
        d[100] ^= 1;
        assert!(!r.matches(&d, crc::crc32));
    }

    /// As `tools/mkimage.py` makes it: the claim in words 7-8, then the trailer.
    pub(crate) fn claimed(len: usize, flags: u32) -> Vec<u8> {
        let mut a = app(len, None);
        a[CLAIM_MAGIC_AT..][..4].copy_from_slice(&TRAILER_MAGIC.to_le_bytes());
        a[CLAIM_ADDR_AT..][..4].copy_from_slice(&(APP_BASE + len as u32).to_le_bytes());
        let t = Trailer { kind: Kind::App, len: len as u32, crc: crc::crc32(&a), board: BOARD_ID, flags, base: APP_BASE };
        a.extend_from_slice(&t.encode());
        a
    }

    #[test]
    fn a_claimed_trailer_must_be_there() {
        let a = claimed(8192, FLAG_CONFIRMS_BOOT);
        assert_eq!(claimed_trailer(&a), Some(APP_BASE + 8192));
        let r = record_after_download(&a, crc::crc32).unwrap();
        assert_eq!((r.source, r.len), (Source::Trailer, 8192));
        // Truncated anywhere (the last packets lost, WFG sent anyway):
        // refused, not taken for an image without a trailer.
        for cut in [16usize, 32, 48, 2048, 4096, 8192 - 0x100] {
            assert_eq!(record_after_download(&a[..a.len() - cut], crc::crc32), Err(DownloadError::Trailer), "cut {cut}");
        }
        // Something written after the trailer: not where the claim says.
        let mut longer = a.clone();
        longer.extend_from_slice(&[0u8; 16]);
        assert_eq!(record_after_download(&longer, crc::crc32), Err(DownloadError::Trailer));
        // The claim points elsewhere than the trailer found at the end.
        let mut wrong = a.clone();
        wrong[CLAIM_ADDR_AT] ^= 0x10;
        assert_eq!(record_after_download(&wrong, crc::crc32), Err(DownloadError::Trailer));
        // No claim (C, or an image made before the claim): as before.
        assert_eq!(claimed_trailer(&app(5000, None)), None);
        assert_eq!(record_after_download(&app(5000, None), crc::crc32).unwrap().source, Source::Written);
        assert_eq!(record_after_download(&app(5000, Some(0)), crc::crc32).unwrap().source, Source::Trailer);
    }

    #[test]
    fn download_without_trailer_and_bad_vectors() {
        let a = app(5000, None);
        let r = record_after_download(&a, crc::crc32).unwrap();
        assert_eq!((r.source, r.len, r.flags), (Source::Written, 5000, 0));
        assert!(!r.confirms_boot());
        let mut d = a.clone();
        d[0..4].copy_from_slice(&0x2000_FFF4u32.to_le_bytes()); // 16 bytes above it leave RAM
        assert_eq!(record_after_download(&d, crc::crc32), Err(DownloadError::Vectors));
        let mut d = a.clone();
        d[4..8].copy_from_slice(&(APP_BASE + 0x234).to_le_bytes()); // ARM, not Thumb
        assert_eq!(record_after_download(&d, crc::crc32), Err(DownloadError::Vectors));
        assert_eq!(record_after_download(&a[..0x80], crc::crc32), Err(DownloadError::Empty));
    }
}

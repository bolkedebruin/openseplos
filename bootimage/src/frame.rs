//! The Seplos bootloader's update frame (UpdateBMS "Online Upgrade"), as the
//! real bootloader receives and answers it (`firmware/seplos_bootloader.bin`:
//! collector 0x080011F4, handler 0x08000580, reply 0x08000940).
//!
//! ```text
//! "::::" CID1 CID2 CID3 LEN(u16 BE) ADR(u16 BE) DATA[LEN] CHK(u16 BE) "\r\r\r\r"
//! ```
//! CHK: the two's complement of the 16-bit byte sum of CID1..DATA. A frame
//! starts with the first byte that is not ':' after at least four ':' and
//! is complete after LEN + 13 bytes ending in four '\r' (so data may hold
//! "\r\r\r\r"). Replies: CID1 CID2, then 'B' with data, or 'N' with one
//! error byte; ADR 0.
//!
//! Requests: RFL/REL (packet size), WFE/WEE (start: needs a valid RFL
//! first), WFD (ADR = address >> 4 from 0x08000000, the data), WFG (start
//! the application). Not in the Seplos bootloader, from the emulator's
//! model (`emulator/bridge/bootloader_emu.py`): RFD, read back.
//!
//! OpenSeplos addition: in the boot window an RFL is answered only when its
//! ADR field is this pack's update address ([`crate::pack`]); UpdateBMS
//! sends 0, a standalone pack's address.

pub const SOI: u8 = b':';
pub const EOI: u8 = b'\r';
/// The packet size RFL answers (one flash page, as the Seplos bootloader).
pub const PACKET: u16 = 2048;
/// The largest DATA the receiver takes.
pub const MAX_DATA: usize = 2048;
/// CID1..CHK of the largest frame plus the EOI.
pub const BUF_LEN: usize = 9 + MAX_DATA + 4;

/// Error codes of an 'N' reply (`bootloader_emu.py`; the Seplos bootloader
/// uses 1, 2, 4 and 6).
pub mod err {
    pub const CHECKSUM: u8 = 1;
    pub const VERIFY: u8 = 2;
    pub const LENGTH: u8 = 3;
    pub const COMMAND: u8 = 4;
    pub const FORMAT: u8 = 5;
    pub const SEQUENCE: u8 = 6;
}

pub fn checksum(body: &[u8]) -> u16 {
    let mut s: u16 = 0;
    for &b in body {
        s = s.wrapping_add(b as u16);
    }
    (!s).wrapping_add(1)
}

/// A request, checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    pub cid: [u8; 3],
    pub adr: u16,
    pub data: &'a [u8],
}

impl Request<'_> {
    /// The flash address of a WFD/RFD: 0x08000000 + ADR * 16.
    pub fn address(&self) -> u32 {
        0x0800_0000 | ((self.adr as u32) << 4)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BadFrame {
    /// LEN does not match the frame's size.
    Length { cid: [u8; 2] },
    Checksum { cid: [u8; 2] },
}

/// Check a complete frame's body (CID1..CHK, as [`Receiver::push`] returns it).
pub fn parse(body: &[u8]) -> Result<Request<'_>, BadFrame> {
    if body.len() < 9 {
        return Err(BadFrame::Length { cid: [body.first().copied().unwrap_or(0), body.get(1).copied().unwrap_or(0)] });
    }
    let cid = [body[0], body[1], body[2]];
    let n = u16::from_be_bytes([body[3], body[4]]) as usize;
    if body.len() != 9 + n {
        return Err(BadFrame::Length { cid: [cid[0], cid[1]] });
    }
    let chk = u16::from_be_bytes([body[7 + n], body[8 + n]]);
    if checksum(&body[..7 + n]) != chk {
        return Err(BadFrame::Checksum { cid: [cid[0], cid[1]] });
    }
    Ok(Request { cid, adr: u16::from_be_bytes([body[5], body[6]]), data: &body[7..7 + n] })
}

/// Write a frame into `out`; returns its length (`out` must hold
/// `data.len() + 17` bytes).
pub fn build(out: &mut [u8], cid: [u8; 3], adr: u16, data: &[u8]) -> usize {
    let n = data.len();
    out[..4].fill(SOI);
    out[4..7].copy_from_slice(&cid);
    out[7..9].copy_from_slice(&(n as u16).to_be_bytes());
    out[9..11].copy_from_slice(&adr.to_be_bytes());
    out[11..11 + n].copy_from_slice(data);
    let c = checksum(&out[4..11 + n]);
    out[11 + n..13 + n].copy_from_slice(&c.to_be_bytes());
    out[13 + n..17 + n].fill(EOI);
    17 + n
}

/// 'B' (ok) reply with data.
pub fn ok(out: &mut [u8], cid: [u8; 2], data: &[u8]) -> usize {
    build(out, [cid[0], cid[1], b'B'], 0, data)
}

/// 'N' reply with an error code.
pub fn nak(out: &mut [u8], cid: [u8; 2], code: u8) -> usize {
    build(out, [cid[0], cid[1], b'N'], 0, &[code])
}

/// Byte-by-byte frame collector (the Seplos UART interrupt's, 0x080011F4).
pub struct Receiver {
    colons: u8,
    active: bool,
    n: usize,
    want: usize,
    pub buf: [u8; BUF_LEN],
}

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver {
    pub const fn new() -> Receiver {
        Receiver { colons: 0, active: false, n: 0, want: 0, buf: [0; BUF_LEN] }
    }

    /// Drop a frame being collected (the line went quiet in the middle).
    pub fn reset(&mut self) {
        self.colons = 0;
        self.active = false;
        self.n = 0;
    }

    /// In the middle of a frame.
    pub fn busy(&self) -> bool {
        self.active
    }

    /// Feed one byte; `Some(len)`: a frame's body (CID1..CHK) is complete in
    /// `buf[..len]` (valid until the next `push`).
    pub fn push(&mut self, b: u8) -> Option<usize> {
        if !self.active {
            if b == SOI {
                self.colons = self.colons.saturating_add(1);
            } else if self.colons >= 4 {
                self.colons = 0;
                self.active = true;
                self.buf[0] = b;
                self.n = 1;
                self.want = 0;
            } else {
                self.colons = 0;
            }
            return None;
        }
        self.buf[self.n] = b;
        self.n += 1;
        if self.n == 5 {
            let len = u16::from_be_bytes([self.buf[3], self.buf[4]]) as usize;
            if len > MAX_DATA {
                self.reset();
                return None;
            }
            self.want = len + 13;
        }
        if self.want != 0 && self.n == self.want {
            let n = self.n;
            self.reset();
            if self.buf[n - 4..n] == [EOI; 4] {
                return Some(n - 4);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    fn frame(cid: &[u8; 3], adr: u16, data: &[u8]) -> Vec<u8> {
        let mut out = std::vec![0u8; data.len() + 17];
        let n = build(&mut out, *cid, adr, data);
        out.truncate(n);
        out
    }

    fn feed(rx: &mut Receiver, bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut got = Vec::new();
        for &b in bytes {
            if let Some(n) = rx.push(b) {
                got.push(rx.buf[..n].to_vec());
            }
        }
        got
    }

    #[test]
    fn known_frames() {
        // RFL as UpdateBMS / fake_updater sends it (bootloader_emu.build).
        let rfl = frame(b"RFL", 0, &[]);
        assert_eq!(rfl, b"::::RFL\x00\x00\x00\x00\xFF\x1C\r\r\r\r");
        // The Seplos reply to RFL: 'B' with 0x0800.
        let mut out = [0u8; 32];
        let n = ok(&mut out, *b"RF", &PACKET.to_be_bytes());
        assert_eq!(&out[..n], b"::::RFB\x00\x02\x00\x00\x08\x00\xFF\x1C\r\r\r\r");
        let n = nak(&mut out, *b"WF", err::SEQUENCE);
        let r = parse(&out[4..n - 4]).unwrap();
        assert_eq!((r.cid, r.data), (*b"WFN", &[6u8][..]));
    }

    #[test]
    fn receiver_takes_frames_with_eoi_and_soi_in_data() {
        let mut rx = Receiver::new();
        let data: Vec<u8> = b"\r\r\r\r::::\r\r\r\rxyz".to_vec();
        let wfd = frame(b"WFD", 0x0800, &data);
        let mut bytes = b"\x01\x04junk::".to_vec(); // noise, a short run of colons
        bytes.extend_from_slice(&wfd);
        bytes.extend_from_slice(&frame(b"WFG", 0, &[]));
        let got = feed(&mut rx, &bytes);
        assert_eq!(got.len(), 2);
        let r = parse(&got[0]).unwrap();
        assert_eq!((r.cid, r.adr, r.data), (*b"WFD", 0x0800, &data[..]));
        assert_eq!(r.address(), 0x0800_8000);
        assert_eq!(parse(&got[1]).unwrap().cid, *b"WFG");
    }

    #[test]
    fn receiver_full_packet_and_damage() {
        let mut rx = Receiver::new();
        let data: Vec<u8> = (0..2048u32).map(|i| (i * 7) as u8).collect();
        let f = frame(b"WFD", 0x8080, &data);
        let got = feed(&mut rx, &f);
        assert_eq!(parse(&got[0]).unwrap().data, &data[..]);
        // A flipped data byte: checksum error, with the CIDs for the 'N' reply.
        let mut d = f.clone();
        d[100] ^= 1;
        let got = feed(&mut rx, &d);
        assert_eq!(parse(&got[0]), Err(BadFrame::Checksum { cid: *b"WF" }));
        // A missing byte: no EOI where LEN puts it, dropped; the next frame is taken.
        let mut d = f.clone();
        d.remove(500);
        d.extend_from_slice(&frame(b"RFL", 3, &[]));
        let got = feed(&mut rx, &d);
        assert!(got.iter().all(|g| parse(g).map(|r| r.cid != *b"WFD").unwrap_or(true)));
        // LEN beyond the buffer: dropped at once.
        let mut big = b"::::WFD\x08\x01".to_vec();
        big.extend_from_slice(&frame(b"RFL", 0, &[]));
        let got = feed(&mut Receiver::new(), &big);
        assert_eq!(got.len(), 1);
        assert_eq!(parse(&got[0]).unwrap().cid, *b"RFL");
    }
}

//! CAN frames and the private 29-bit identifier layout (`DESIGN.md`,
//! "CAN identifiers"):
//!
//! ```text
//! bit 28      1           the private range: the 11-bit base is 0x400-0x7FF
//! bits 27..24 type        lower = more urgent
//! bits 23..16 aux         per type
//! bits 15..8  tag         NAME bits 0..7 of the sender
//! bits  7..0  source      the sender's address
//! ```

/// A CAN data frame: an 11-bit (`ext` false) or 29-bit identifier.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Frame {
    pub id: u32,
    pub ext: bool,
    pub len: u8,
    pub data: [u8; 8],
}

impl Frame {
    /// An 8-byte frame with an 11-bit ID.
    pub const fn std(id: u16, data: [u8; 8]) -> Frame {
        Frame { id: id as u32, ext: false, len: 8, data }
    }

    /// A frame with a 29-bit ID.
    pub const fn ext(id: u32, data: [u8; 8], len: u8) -> Frame {
        Frame { id, ext: true, len, data }
    }

    /// The 11-bit arbitration base: the whole ID of a standard frame, the
    /// top 11 bits of an extended one.
    pub fn base(&self) -> u32 {
        if self.ext {
            self.id >> 18
        } else {
            self.id
        }
    }

    /// The arbitration key: lower wins. A standard frame beats an extended
    /// frame with the same base (its RTR bit meets the extended frame's
    /// recessive SRR bit).
    pub fn priority(&self) -> u64 {
        if self.ext {
            (self.base() as u64) << 20 | 1 << 19 | (self.id & 0x3FFFF) as u64
        } else {
            (self.id as u64) << 20
        }
    }
}

/// The standard IDs the bank protocol reads.
pub mod inverter {
    /// The GX's (and Pylon inverters') keepalive.
    pub const KEEPALIVE: u16 = 0x305;
    /// The GX's "...VIC" frame.
    pub const VIC: u16 = 0x307;
    /// The limits a master sends; heard from anyone else: another master.
    pub const LIMITS: u16 = 0x351;
    /// The alarm frame (a GX keepalive too).
    pub const ALARMS: u16 = 0x35A;
}

/// Set in every private ID: the 11-bit base is 0x400 or more.
pub const PRIVATE_BIT: u32 = 1 << 28;

/// The message types; the value is the priority (lower first).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Kind {
    Claim = 0,
    Heartbeat = 1,
    Write = 2,
    Ack = 3,
    BlockReq = 4,
    Status = 5,
    Block = 6,
}

impl Kind {
    fn from_u8(v: u8) -> Option<Kind> {
        Some(match v {
            0 => Kind::Claim,
            1 => Kind::Heartbeat,
            2 => Kind::Write,
            3 => Kind::Ack,
            4 => Kind::BlockReq,
            5 => Kind::Status,
            6 => Kind::Block,
            _ => return None,
        })
    }
}

/// A private identifier, decoded.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PrivId {
    pub kind: Kind,
    pub aux: u8,
    pub tag: u8,
    pub src: u8,
}

impl PrivId {
    pub const fn encode(&self) -> u32 {
        PRIVATE_BIT | (self.kind as u32) << 24 | (self.aux as u32) << 16 | (self.tag as u32) << 8 | self.src as u32
    }

    /// None for a standard frame, an ID outside the private range or an
    /// unknown type (a newer protocol version: ignored).
    pub fn decode(f: &Frame) -> Option<PrivId> {
        if !f.ext || f.id > 0x1FFF_FFFF || f.id & PRIVATE_BIT == 0 {
            return None;
        }
        Some(PrivId {
            kind: Kind::from_u8((f.id >> 24 & 0xF) as u8)?,
            aux: (f.id >> 16) as u8,
            tag: (f.id >> 8) as u8,
            src: f.id as u8,
        })
    }

    /// The 8-byte frame with this ID.
    pub const fn frame(&self, data: [u8; 8]) -> Frame {
        Frame::ext(self.encode(), data, 8)
    }
}

/// Frames to send, in order (fixed capacity, no alloc).
#[derive(Clone, Copy, Debug)]
pub struct FrameBuf {
    frames: [Frame; FrameBuf::CAP],
    len: usize,
}

impl Default for FrameBuf {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameBuf {
    /// More than one tick can produce: a claim, a heartbeat and a page, a
    /// block (5), a write or ack or request.
    pub const CAP: usize = 16;

    pub const fn new() -> Self {
        FrameBuf { frames: [Frame { id: 0, ext: false, len: 0, data: [0; 8] }; FrameBuf::CAP], len: 0 }
    }

    /// False (and dropped) when full.
    pub fn push(&mut self, f: Frame) -> bool {
        if self.len == Self::CAP {
            return false;
        }
        self.frames[self.len] = f;
        self.len += 1;
        true
    }

    pub fn as_slice(&self) -> &[Frame] {
        &self.frames[..self.len]
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Little-endian helpers for the frame payloads.
pub(crate) fn le16(d: &[u8; 8], i: usize) -> u16 {
    u16::from_le_bytes([d[i], d[i + 1]])
}

pub(crate) fn le32(d: &[u8; 8], i: usize) -> u32 {
    u32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]])
}

pub(crate) fn put16(d: &mut [u8; 8], i: usize, v: u16) {
    d[i..i + 2].copy_from_slice(&v.to_le_bytes());
}

pub(crate) fn put32(d: &mut [u8; 8], i: usize, v: u32) {
    d[i..i + 4].copy_from_slice(&v.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn private_ids_round_trip_and_sit_above_the_inverter_range() {
        for kind in [Kind::Claim, Kind::Heartbeat, Kind::Write, Kind::Ack, Kind::BlockReq, Kind::Status, Kind::Block] {
            for (aux, tag, src) in [(0u8, 0u8, 0u8), (0xFF, 0xFF, 0xFF), (3, 0x5A, 16)] {
                let id = PrivId { kind, aux, tag, src };
                let f = id.frame([0; 8]);
                assert_eq!(PrivId::decode(&f), Some(id));
                assert!(f.id <= 0x1FFF_FFFF);
                assert!((0x400..=0x7FF).contains(&f.base()), "base {:#x}", f.base());
                // Every inverter frame (up to 0x385, the GX's highest) wins.
                for inv in [0x305u16, 0x307, 0x351, 0x35A, 0x385, 0x3FF] {
                    assert!(Frame::std(inv, [0; 8]).priority() < f.priority());
                }
            }
        }
    }

    #[test]
    fn the_type_orders_arbitration() {
        let claim = PrivId { kind: Kind::Claim, aux: 0xFF, tag: 0xFF, src: 0xFF }.frame([0; 8]);
        let hb = PrivId { kind: Kind::Heartbeat, aux: 0, tag: 0, src: 1 }.frame([0; 8]);
        let block = PrivId { kind: Kind::Block, aux: 0, tag: 0, src: 1 }.frame([0; 8]);
        assert!(claim.priority() < hb.priority());
        assert!(hb.priority() < block.priority());
    }

    #[test]
    fn a_standard_frame_beats_an_extended_frame_with_its_base() {
        let ext = Frame::ext(0x400 << 18, [0; 8], 8);
        assert!(Frame::std(0x400, [0; 8]).priority() < ext.priority());
        assert!(ext.priority() < Frame::std(0x401, [0; 8]).priority());
    }

    #[test]
    fn foreign_and_standard_frames_do_not_decode() {
        assert_eq!(PrivId::decode(&Frame::std(0x351, [0; 8])), None);
        // Pylon HV style extended IDs (bit 28 clear).
        assert_eq!(PrivId::decode(&Frame::ext(0x4210, [0; 8], 8)), None);
        // A type this version does not know.
        assert_eq!(PrivId::decode(&Frame::ext(PRIVATE_BIT | 0xF << 24, [0; 8], 8)), None);
    }

    #[test]
    fn framebuf_drops_past_capacity() {
        let mut b = FrameBuf::new();
        for _ in 0..FrameBuf::CAP {
            assert!(b.push(Frame::default()));
        }
        assert!(!b.push(Frame::default()));
        assert_eq!(b.len(), FrameBuf::CAP);
    }
}

//! The RS485 link (`DESIGN.md`, "The RS485 link"): the bank's private
//! frames on a half-duplex multi-drop bus, with no arbitration and no ACK.
//! Pure (time passed in as wrapping `u32` µs), used by the firmware's bank
//! task (`comms::can::bank_task`) and the simulator.
//!
//! **Frame:** [`MARK`], COBS(ID u32 LE ‖ data 8 ‖ CRC-16 LE) and a 0x00:
//! 17 bytes; the CRC is Modbus's over the 12 bytes. The mark is a Modbus
//! address no slave takes (248-255 are reserved), so no Modbus slave on the
//! wire (a pack with bank mode off, a C pack, anything else) ever answers
//! or acts on a bank frame, even one whose bytes pass a Modbus CRC; and a
//! receiver tells a bank frame by its first byte. Only private frames
//! travel (the inverter's stay on each pack's own CAN2). A **burst** is up
//! to [`TURN_FRAMES`] frames of one sender, back to back: every frame
//! starts with the mark, after the previous one's 0x00.
//!
//! **Media access: turns keyed to the last burst.** Position p (address
//! p + 1; the last position, `slots`, is for packs without an address) may
//! start a burst `gap + d × mini` after the end of the last burst, d = the
//! positions between the last sender and p (`(p - q - 1) mod (slots + 1)`),
//! and only before `mini - 2 bytes` more have passed: the next position's
//! window. Every burst resynchronises everybody, so there is no clock or
//! phase to keep and no master needed; an unused turn costs one `mini`.
//! After a full round of silence (or a burst nobody could decode) the
//! round starts again at position 0. Before it sends, a pack listens
//! (`bus_idle`): a turn that comes late (the executor was busy) is skipped
//! when another pack has started.
//!
//! **Collisions** (two packs that disagree on the turn, two that claim one
//! address, a heal): the transceiver hears its own bytes; an echo that
//! differs is a collision. Its frames are sent again after a random 0-3 of
//! its turns (the back-off), and an error counter as CAN's (+8, -1 per good
//! echo) gives the link state: error-passive at 128, bus-off at 256 (silent
//! for [`Mac::busoff_ms`], then active). A board whose receiver does not
//! hear its own transmission (the echo never seen) counts any bytes heard
//! while it sends as a collision. Collisions in its own turn, several in a
//! row, are reported (`take_conflict`): another pack holds its address.

use crate::bank::frame::{Frame, Kind, PrivId};
use crate::bank::{Timing, ADDR_NULL};
use crate::comms::modbus::crc::modbus_crc16;

/// A frame before COBS: ID, data, CRC.
const RAW: usize = 14;
/// The first byte of every bank frame: a reserved Modbus address
/// (248-255), so no Modbus slave takes a bank frame for its own; not a
/// pattern a slower baud's bytes or a break leave (0xF8, 0xFC, 0xFE, 0xFF).
pub const MARK: u8 = 0xFA;
/// A frame on the wire: the mark, COBS's one byte more, the delimiter.
pub const WIRE: usize = RAW + 3;
/// The most frames one turn carries. A master's turn after a write holds
/// more (a heartbeat, a page and a block broadcast's six,
/// `sysconfig::send_block`): what does not fit waits for its next turn.
pub const TURN_FRAMES: usize = 6;
/// The longest burst: `TURN_FRAMES` frames.
pub const BURST_MAX: usize = WIRE * TURN_FRAMES;
/// Frames waiting.
const QUEUE: usize = 24;
/// Collisions in our own turn in a row before we report a conflict.
const CONFLICT_AFTER: u8 = 3;
/// The bank's share of the line at most (every slot sending its heartbeat
/// and a page each period): the rest is the PC tools'.
pub const LOAD_PERCENT: u32 = 35;
/// After it starts a pack listens this long before its first burst (no
/// claim, no heartbeat): longer than the Seplos bootloader's pause between
/// two data packets (about 1 s) and fake_updater's retry pause (a 3 s
/// timeout and 1.5 s: rs485-hub saw a claim at 2.5 s land in it), so a pack
/// that starts during another's update hears the update
/// (`comms::modbus::bus`) before it could garble it. The node's address
/// listen is at least this long too.
pub const LISTEN_MS: u32 = 5000;

/// The bytes of a burst at the start of `b`: 17-byte frames (the mark, 15
/// bytes without a zero, a 0x00); 0 when `b` does not start with one. The
/// structure only (the frames' CRC is checked when they are decoded):
/// `comms::modbus::bus` cuts a received chunk with it.
pub fn burst_len(b: &[u8]) -> usize {
    let mut n = 0;
    while n + WIRE <= b.len() && b[n] == MARK && b[n + WIRE - 1] == 0 && !b[n..n + WIRE - 1].contains(&0) {
        n += WIRE;
    }
    n
}

/// Encodes one frame (its 29-bit ID and 8 bytes): the mark, COBS, the 0x00.
#[inline(never)]
pub fn encode(f: &Frame, out: &mut [u8; WIRE]) {
    let mut raw = [0u8; RAW];
    raw[..4].copy_from_slice(&f.id.to_le_bytes());
    raw[4..12].copy_from_slice(&f.data);
    let crc = modbus_crc16(&raw[..12]);
    raw[12..].copy_from_slice(&crc.to_le_bytes());
    // COBS: each block is a code (1 + the bytes up to the next zero) and
    // those bytes; the frame is shorter than 254, so one pass.
    out[0] = MARK;
    let (mut code_at, mut o, mut code) = (1usize, 2usize, 1u8);
    for &b in &raw {
        if b == 0 {
            out[code_at] = code;
            code_at = o;
            o += 1;
            code = 1;
        } else {
            out[o] = b;
            o += 1;
            code += 1;
        }
    }
    out[code_at] = code;
    out[WIRE - 1] = 0;
}

/// Decodes one COBS block (without delimiters): a private frame whose CRC
/// matches, or None.
#[inline(never)]
pub fn decode(chunk: &[u8]) -> Option<Frame> {
    if chunk.len() != RAW + 1 {
        return None;
    }
    let mut raw = [0u8; RAW];
    let (mut i, mut o) = (0usize, 0usize);
    while i < chunk.len() {
        let code = chunk[i] as usize;
        if code == 0 || i + code > chunk.len() {
            return None;
        }
        for k in 1..code {
            *raw.get_mut(o)? = chunk[i + k];
            o += 1;
        }
        i += code;
        if i < chunk.len() {
            *raw.get_mut(o)? = 0;
            o += 1;
        }
    }
    if o != RAW || modbus_crc16(&raw[..12]) != u16::from_le_bytes([raw[12], raw[13]]) {
        return None;
    }
    let id = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
    let mut data = [0u8; 8];
    data.copy_from_slice(&raw[4..12]);
    let f = Frame::ext(id, data, 8);
    PrivId::decode(&f).map(|_| f)
}

/// The frames of a burst: each block between zeros, its mark checked and
/// the rest decoded; `bad` counts the blocks that did not decode.
pub struct Frames<'a> {
    rest: &'a [u8],
    pub bad: u8,
}

impl<'a> Frames<'a> {
    pub fn new(burst: &'a [u8]) -> Self {
        Frames { rest: burst, bad: 0 }
    }
}

impl Iterator for Frames<'_> {
    type Item = Frame;

    fn next(&mut self) -> Option<Frame> {
        loop {
            if self.rest.is_empty() {
                return None;
            }
            let end = self.rest.iter().position(|&b| b == 0).unwrap_or(self.rest.len());
            let (chunk, rest) = self.rest.split_at(end);
            self.rest = rest.get(1..).unwrap_or(&[]);
            if chunk.is_empty() {
                continue;
            }
            let f = match chunk.split_first() {
                Some((&MARK, cobs)) => decode(cobs),
                _ => None,
            };
            match f {
                Some(f) => return Some(f),
                None => self.bad = self.bad.saturating_add(1),
            }
        }
    }
}

/// The link's numbers for a baud rate and a number of addresses.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Params {
    pub baud: u32,
    /// Addresses 1..=slots (the bank's packs at most); positions `slots + 1`.
    pub slots: u8,
    /// One byte on the wire (8N1: 10 bits), µs.
    pub byte_us: u32,
    /// After a burst, before the next turn may start, µs: the receivers'
    /// idle detection (a byte) and a byte's margin, and 1 ms to decode it.
    pub gap_us: u32,
    /// An unused turn, µs: 4 ms of start-up latency (the executor's other
    /// tasks: 99.98 % of wake-ups within 2 ms, `DESIGN.md`) and two bytes, so
    /// the next position hears our first byte before its window opens.
    pub mini_us: u32,
    /// The heartbeat period, ms: a round of every position with a turn of
    /// two frames, 25 % more, at least CAN's 200 ms, and long enough to
    /// keep the bank's share of the line at most [`LOAD_PERCENT`].
    pub period_ms: u32,
    /// The master's heartbeat period, ms: the round bound alone (at least
    /// 200 ms). Where the load bound makes the period longer (19200 with
    /// many slots) the master's heartbeat comes more often than the others',
    /// and the master timeout is 5 of these: a takeover within the GX's
    /// 5 s where more than one pack reaches the inverter.
    pub master_hb_ms: u32,
}

impl Params {
    pub const fn new(baud: u32, slots: u8) -> Params {
        let baud = if baud < 1200 { 1200 } else { baud };
        let slots = if slots < 1 { 1 } else if slots > 16 { 16 } else { slots };
        let byte_us = (10_000_000 + baud - 1) / baud;
        let gap_us = 2 * byte_us + 1000;
        let mini_us = 4000 + 2 * byte_us;
        // A round: every address with a turn of two frames (a heartbeat and
        // a page) started 1 ms late, and the free position unused.
        let two = 2 * WIRE as u32 * byte_us;
        let turn = gap_us + 1000 + two;
        let round_us = slots as u32 * turn + mini_us;
        let p_round = (round_us + round_us / 4 + 9_999) / 10_000 * 10;
        // The bank's share of the line at most `LOAD_PERCENT` with every
        // slot's two frames once a period: room for the PC tools on UART4.
        let load_ms = slots as u32 * two * 100 / LOAD_PERCENT / 1000;
        let p_load = (load_ms + 9) / 10 * 10;
        let p = if p_round > p_load { p_round } else { p_load };
        let period_ms = if p < 200 { 200 } else { p };
        let master_hb_ms = if p_round < 200 { 200 } else { p_round };
        Params { baud, slots, byte_us, gap_us, mini_us, period_ms, master_hb_ms }
    }

    /// Positions in a round: the addresses and one for packs without one.
    pub const fn positions(&self) -> u32 {
        self.slots as u32 + 1
    }

    /// A round of silence, µs.
    pub const fn round_us(&self) -> u32 {
        self.positions() * self.mini_us
    }

    /// A burst of `frames` frames on the wire, µs.
    pub const fn burst_us(&self, frames: usize) -> u32 {
        (WIRE * frames) as u32 * self.byte_us
    }

    /// The node's timing on this link: CAN's numbers scaled to the
    /// heartbeat period P (CAN's P is 200 ms); those of the inverter on the
    /// pack's own CAN2 (INV, 0x351) as CAN's, pre-emption faster. A frame waits up to a round
    /// for its turn, so what CAN waits for a frame's trip (the stagger, the
    /// loser's wait, the claim) is at least a period here.
    #[inline(never)]
    pub const fn timing(&self) -> Timing {
        let p = self.period_ms;
        let mut t = Timing::CAN;
        t.hb_period = p;
        t.pack_timeout = 5 * p;
        t.master_hb = self.master_hb_ms;
        t.master_timeout = 5 * self.master_hb_ms;
        // The takeover's steps go by the master's heartbeat (a candidate
        // that becomes master sends at that rate too).
        let m = self.master_hb_ms;
        t.witness = m + m / 4;
        t.stagger = m + m / 2;
        t.settled = 15 * p;
        t.burst_gap = p;
        t.addr_listen = if 3 * p > LISTEN_MS { 3 * p } else { LISTEN_MS };
        t.claim_wait = 3 * p;
        t.lose_settle = p;
        t.contender_keep = 3 * p + p / 2;
        t.elect_listen = 2 * p;
        t.addr_stale = 10 * p;
        t.cannot_claim_retry = 25 * p;
        t.defend_min = p;
        t.grace = 50 * p;
        // Only the master on the inverter's pack reaches it: a follower
        // that hears it pre-empts a master that does not after 2 s, not
        // CAN's 5 s (where any master reaches the inverter); it hears it
        // after 2 s (three of the GX's frames), so its heartbeat shows INV
        // when it takes over and the old master yields to it.
        t.inv_stable = 2000;
        t.preempt = 2000;
        t.limits_max_age = 10 * p;
        t.block_req_retry = 5 * p / 2;
        // A broadcast takes a turn or two: not again before it is out.
        t.block_min_interval = 5 * p / 2;
        t.push_interval = 6 * p;
        t.write_retry = 3 * p / 2;
        t.write_timeout = 15 * p;
        t.cold_wait = 25 * p / 2;
        t.fetch_retry = 3 * p;
        t.addrs = self.slots;
        t.hb_is_claim = true;
        t
    }
}

/// A frame waiting: it, when queued (ms), its place in the queue.
#[derive(Clone, Copy, Debug, Default)]
struct Waiting {
    f: Frame,
    at: u32,
    seq: u32,
}

/// A private frame's type (`Kind`): the ID's bits 24..27.
fn kind(f: &Frame) -> u32 {
    f.id >> 24 & 0xF
}

/// The queue number of the waiting frame `f` (1 + its `seq`; 0 none).
fn best_seq(q: &[Waiting], f: &Frame) -> u32 {
    q.iter().find(|w| w.f == *f).map_or(0, |w| w.seq.wrapping_add(1))
}

/// Our burst on the wire, until its echo is checked (its bytes are in
/// `Mac::sent`).
#[derive(Clone, Copy, Debug)]
struct InFlight {
    start: u32,
    end: u32,
    frames: [Waiting; TURN_FRAMES],
    n: usize,
    pos: u8,
}

/// Counters for the status and the simulator.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub bursts_sent: u32,
    pub frames_sent: u32,
    pub echo_ok: u32,
    pub collisions: u32,
    pub echo_missing: u32,
    pub bursts_heard: u32,
    pub garbled: u32,
    pub frames_heard: u32,
    pub expired: u32,
    pub busy_turns: u32,
    pub skipped_turns: u32,
}

/// The link's media access (module docs). One per pack.
#[derive(Clone, Debug)]
pub struct Mac {
    p: Params,
    t: Timing,
    /// The end of the last activity on the bus (ours too), µs.
    anchor: u32,
    /// The position of the last burst, when it decoded.
    last: Option<u8>,
    queue: [Waiting; QUEUE],
    queued: usize,
    seq: u32,
    flight: Option<InFlight>,
    /// Our last burst, to recognise a late echo.
    sent: ([u8; BURST_MAX], usize),
    /// Turns to let pass (the back-off).
    skip: u8,
    /// A window of ours we let pass (backing off, or the bus was busy).
    passed: Option<u32>,
    errors: u16,
    busoff_until: Option<u32>,
    echo_seen: bool,
    own_collisions: u8,
    conflict: bool,
    collided_flag: bool,
    /// A claim, or any burst after a collision of ours, waits a random part
    /// of its window (two packs on one address share the window): (the
    /// window, its start time).
    claim_at: Option<(u32, u32)>,
    /// The claim waiting (its queue number) and the rounds it still waits.
    claim_skip: (u32, u8),
    /// When we last sent, or started to wait with nothing waiting before
    /// (the node's ms).
    progress: u32,
    /// No burst before this (µs): the listen after start ([`LISTEN_MS`]).
    quiet_until: u32,
    rng: u32,
    pub stats: Stats,
}

/// A collision costs this, a good echo gives back 1 (CAN's TEC).
const ERR_STEP: u16 = 8;
const PASSIVE: u16 = 128;
const BUSOFF: u16 = 256;

impl Mac {
    /// `now` µs; `seed` differs between packs (the UID).
    pub fn new(p: Params, now: u32, seed: u32) -> Mac {
        Mac {
            p,
            t: p.timing(),
            anchor: now,
            last: None,
            queue: [Waiting { f: Frame { id: 0, ext: false, len: 0, data: [0; 8] }, at: 0, seq: 0 }; QUEUE],
            queued: 0,
            seq: 0,
            flight: None,
            sent: ([0; BURST_MAX], 0),
            skip: 0,
            passed: None,
            errors: 0,
            busoff_until: None,
            echo_seen: false,
            own_collisions: 0,
            conflict: false,
            collided_flag: false,
            claim_at: None,
            claim_skip: (0, 0),
            progress: 0,
            quiet_until: now.wrapping_add(LISTEN_MS * 1000),
            rng: seed | 1,
            stats: Stats::default(),
        }
    }

    pub fn params(&self) -> &Params {
        &self.p
    }

    /// The node's state of this link at `now_ms` (the node's clock).
    pub fn state(&self, now_ms: u32) -> crate::bank::node::LinkState {
        use crate::bank::node::LinkState;
        let blocked = self.waiting() > 0 && now_ms.wrapping_sub(self.progress) > self.blocked_ms();
        if self.busoff_until.is_some() {
            LinkState::BusOff
        } else if self.errors >= PASSIVE {
            LinkState::Passive
        } else if blocked {
            LinkState::Blocked
        } else {
            LinkState::Active
        }
    }

    pub fn errors(&self) -> u16 {
        self.errors
    }

    /// The tests' Mac: sends from its start.
    #[cfg(test)]
    fn without_listen(mut self) -> Self {
        self.quiet_until = self.anchor;
        self
    }

    /// The echo of our own bytes has been heard (the transceiver's receiver
    /// stays on while it sends).
    pub fn echo_seen(&self) -> bool {
        self.echo_seen
    }

    /// Bus-off lasts this long (ms): two periods, as a quick reboot.
    pub fn busoff_ms(&self) -> u32 {
        2 * self.p.period_ms
    }

    /// Frames have waited this long without a turn (the bus jammed: noise,
    /// a pack stuck sending): the link is `Blocked`, so no pack takes over
    /// a master it cannot hear, and the master stays.
    fn blocked_ms(&self) -> u32 {
        2 * self.p.period_ms
    }

    fn random(&mut self) -> u32 {
        // xorshift32
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        x
    }

    /// A ring position of a sender address: 1..=slots -> 0.., no address ->
    /// the last; None outside (another bank's numbering).
    pub fn position(&self, src: u8) -> Option<u8> {
        if src == ADDR_NULL {
            Some(self.p.slots)
        } else if (1..=self.p.slots).contains(&src) {
            Some(src - 1)
        } else {
            None
        }
    }

    /// How long a frame is worth sending (as the CAN task's queue).
    fn max_age(&self, f: &Frame) -> u32 {
        match kind(f) {
            0 => self.t.claim_wait,
            1 | 5 => self.t.hb_period,
            2 | 3 => self.t.write_retry,
            4 => self.t.block_req_retry,
            _ => self.t.push_interval,
        }
    }

    /// A frame of the node's to send (`now_ms`: the node's clock). A newer
    /// heartbeat or status page replaces the one still waiting; a frame the
    /// queue holds already (a block frame of a broadcast not yet out) is
    /// not queued twice; when the queue is full the oldest goes.
    pub fn push(&mut self, f: Frame, now_ms: u32) {
        if self.queued == 0 {
            self.progress = now_ms;
        }
        self.seq = self.seq.wrapping_add(1);
        let w = Waiting { f, at: now_ms, seq: self.seq };
        let k = kind(&f);
        for q in &mut self.queue[..self.queued] {
            if (k == 1 || k == 5) && q.f.id == f.id {
                *q = w;
                return;
            }
            if q.f == f {
                return;
            }
        }
        self.add(w);
    }

    /// Into the queue; when it is full the oldest goes.
    fn add(&mut self, w: Waiting) {
        if self.queued == QUEUE {
            self.stats.expired += 1;
            let oldest = (0..QUEUE).min_by_key(|&i| self.queue[i].seq).unwrap_or(0);
            self.remove(oldest);
        }
        self.queue[self.queued] = w;
        self.queued += 1;
    }

    fn remove(&mut self, i: usize) {
        self.queued -= 1;
        self.queue[i] = self.queue[self.queued];
    }

    /// The address changed: nothing of the old one goes out.
    pub fn abort(&mut self) {
        self.queued = 0;
    }

    fn expire(&mut self, now_ms: u32) {
        let mut i = 0;
        while i < self.queued {
            let w = self.queue[i];
            if now_ms.wrapping_sub(w.at) > self.max_age(&w.f) {
                self.remove(i);
                self.stats.expired += 1;
            } else {
                i += 1;
            }
        }
    }

    /// Keeps the anchor within two rounds of now (the schedule repeats every
    /// round after the first one), so the wrapping clock cannot alias it.
    fn normalize(&mut self, now: u32) {
        let round = self.p.round_us();
        let a = now.wrapping_sub(self.anchor);
        if a > self.p.gap_us + 2 * round && a < 1 << 31 {
            let k = (a - self.p.gap_us - round) / round;
            self.anchor = self.anchor.wrapping_add(k * round);
            self.last = None;
        }
    }

    /// The window of position `p` that is open at `now` or opens next:
    /// (start, last start) µs.
    #[inline(never)]
    pub fn window(&self, now: u32, p: u8) -> (u32, u32) {
        let (gap, mini, round, m) = (self.p.gap_us, self.p.mini_us, self.p.round_us(), self.p.positions());
        let open = mini - 2 * self.p.byte_us;
        let a = now.wrapping_sub(self.anchor);
        let a = if (a as i32) < 0 { 0 } else { a };
        if let Some(q) = self.last {
            let d = (p as u32 + m - q as u32 - 1) % m;
            let w = gap + d * mini;
            if a < w + open {
                return (self.anchor.wrapping_add(w), self.anchor.wrapping_add(w + open));
            }
        }
        // The rounds after a silent one (or an unknown sender) start at 0.
        let first = gap + round + p as u32 * mini;
        let w = if a < first + open { first } else { first + (a - first - open) / round * round + round };
        (self.anchor.wrapping_add(w), self.anchor.wrapping_add(w + open))
    }

    /// The next frame to go out, of sender `src` (or any): by type (as
    /// CAN's arbitration: a claim, a heartbeat before a block), then first
    /// queued first, so a broadcast's later frames are not passed by the
    /// next broadcast's first ones.
    #[inline(never)]
    fn best_of(&self, src: Option<u8>) -> Option<usize> {
        let mut best: Option<(usize, u32)> = None;
        for (i, w) in self.queue[..self.queued].iter().enumerate() {
            let key = kind(&w.f) << 28 | w.seq & 0x0FFF_FFFF;
            if src.map_or(true, |s| w.f.id as u8 == s) && best.map_or(true, |(_, k)| key < k) {
                best = Some((i, key));
            }
        }
        best.map(|b| b.0)
    }

    fn best(&self) -> Option<Frame> {
        self.best_of(None).map(|i| self.queue[i].f)
    }

    /// When to call [`poll`](Self::poll) next (µs): our next window (after
    /// the one we let pass), the echo's deadline; None with nothing to send.
    pub fn next_wake(&self, now: u32) -> Option<u32> {
        if let Some(f) = self.flight {
            return Some(f.end.wrapping_add(self.echo_slack()));
        }
        let f = self.best()?;
        if (now.wrapping_sub(self.quiet_until) as i32) < 0 {
            return Some(self.quiet_until);
        }
        let p = self.position(f.id as u8)?;
        let (w, last) = self.window(now, p);
        Some(match self.claim_at {
            _ if self.passed == Some(w) => last.wrapping_add(1),
            Some((cw, at)) if cw == w => at,
            _ => w,
        })
    }

    /// How long after our burst's end its echo may come (the receiver's
    /// idle detection and its task's latency).
    fn echo_slack(&self) -> u32 {
        self.p.gap_us + 4 * self.p.mini_us
    }

    /// Advances time: the echo's deadline, bus-off, expiry. `now` µs,
    /// `now_ms` the node's clock.
    #[inline(never)]
    pub fn tick(&mut self, now: u32, now_ms: u32) {
        self.normalize(now);
        self.expire(now_ms);
        if let Some(until) = self.busoff_until {
            if (now_ms.wrapping_sub(until) as i32) >= 0 {
                self.busoff_until = None;
                self.errors = 0;
            }
        }
        if let Some(f) = self.flight {
            if now.wrapping_sub(f.end) as i32 >= self.echo_slack() as i32 {
                // No echo: a board without one, or our receiver missed it.
                self.flight = None;
                if self.echo_seen {
                    self.stats.echo_missing += 1;
                    self.error(now_ms);
                }
                self.own_collisions = 0;
            }
        }
    }

    /// Our burst, if it is our turn now and the bus is idle (`bus_idle`: no
    /// byte since the last burst's end, from the UART). The caller sends
    /// the bytes at once, then reports what it hears.
    pub fn poll(&mut self, now: u32, now_ms: u32, bus_idle: bool, out: &mut [u8; BURST_MAX]) -> Option<usize> {
        self.tick(now, now_ms);
        if self.flight.is_some() || self.busoff_until.is_some() || (now.wrapping_sub(self.quiet_until) as i32) < 0 {
            return None;
        }
        let best = self.best()?;
        let src = best.id as u8;
        let pos = self.position(src)?;
        // The window open now or the next (one we woke too late for has
        // passed: the positions after ours may be talking).
        let (w, _) = self.window(now, pos);
        if (now.wrapping_sub(w) as i32) < 0 || self.passed == Some(w) {
            return None;
        }
        let claim = kind(&best) == Kind::Claim as u32;
        if self.skip > 0 && !claim {
            self.passed = Some(w);
            self.skip -= 1;
            self.stats.skipped_turns += 1;
            return None;
        }
        if claim && self.claim_skip.0 != best_seq(&self.queue[..self.queued], &best) {
            // A new claim: 0-2 rounds first, at random. Two packs that
            // claim one address at once (their NAMEs prefer it, a bank's
            // first start) claim in one turn otherwise, collide where
            // neither hears it (the transceivers do not hear themselves),
            // and both hold the address: two packs answering one Modbus
            // address. In different rounds the later hears the earlier's
            // claim, and the NAMEs decide. (The node's claim wait, 3 P,
            // outlasts two rounds.)
            self.claim_skip = (best_seq(&self.queue[..self.queued], &best), (self.random() % 3) as u8);
        }
        if claim && self.claim_skip.1 > 0 {
            self.passed = Some(w);
            self.claim_skip.1 -= 1;
            return None;
        }
        {
            // Every burst starts at a random point of the window's first
            // part (`mini` less 4 bytes): of two packs on one address the
            // later one hears the other start, keeps out, and decodes its
            // heartbeat, a claim of the address (`Timing::hb_is_claim`).
            // A claim does not back off (it settles who holds the turn).
            let at = match self.claim_at {
                Some((cw, at)) if cw == w => at,
                _ => {
                    // (4000 - 2 bytes: none left at 5000 baud or below,
                    // which only `bank_sim --rs485` can ask for.)
                    let span = self.p.mini_us.saturating_sub(4 * self.p.byte_us).max(1);
                    let at = w.wrapping_add(self.random() % span);
                    self.claim_at = Some((w, at));
                    at
                }
            };
            if (now.wrapping_sub(at) as i32) < 0 {
                return None;
            }
        }
        if !bus_idle {
            // Another pack started (a late turn of ours, or a disagreement):
            // its burst's end gives the next turns.
            self.passed = Some(w);
            self.stats.busy_turns += 1;
            return None;
        }
        // The burst: our frames of this address in order.
        let mut fl = InFlight { start: now, end: now, frames: [Waiting::default(); TURN_FRAMES], n: 0, pos };
        let mut len = 0;
        while fl.n < TURN_FRAMES {
            let Some(i) = self.best_of(Some(src)) else { break };
            let w = self.queue[i];
            self.remove(i);
            let mut wire = [0u8; WIRE];
            encode(&w.f, &mut wire);
            out[len..len + WIRE].copy_from_slice(&wire);
            len += WIRE;
            fl.frames[fl.n] = w;
            fl.n += 1;
        }
        fl.end = now.wrapping_add(len as u32 * self.p.byte_us);
        self.sent.0[..len].copy_from_slice(&out[..len]);
        self.sent.1 = len;
        self.stats.bursts_sent += 1;
        self.stats.frames_sent += fl.n as u32;
        self.progress = now_ms;
        self.flight = Some(fl);
        Some(len)
    }

    fn error(&mut self, now_ms: u32) {
        self.errors = (self.errors + ERR_STEP).min(BUSOFF);
        if self.errors >= BUSOFF && self.busoff_until.is_none() {
            self.busoff_until = Some(now_ms.wrapping_add(self.busoff_ms()));
            self.abort();
        }
    }

    /// Our burst has left the transmitter (`end` µs): the next turns count
    /// from it, unless a later burst was heard already.
    pub fn on_sent(&mut self, end: u32) {
        if let Some(f) = self.flight {
            if (end.wrapping_sub(self.anchor) as i32) > 0 {
                self.anchor = end;
                self.last = Some(f.pos);
            }
        }
    }

    /// A collision of our burst: its frames again after 0-3 of our turns.
    fn collided(&mut self, f: InFlight, now_ms: u32) {
        self.stats.collisions += 1;
        self.error(now_ms);
        if self.busoff_until.is_none() {
            for w in &f.frames[..f.n] {
                if now_ms.wrapping_sub(w.at) <= self.max_age(&w.f) {
                    self.add(*w);
                }
            }
        }
        self.skip = (self.random() % 4) as u8;
        self.collided_flag = true;
        self.own_collisions = self.own_collisions.saturating_add(1);
        if self.own_collisions >= CONFLICT_AFTER && f.pos < self.p.slots {
            self.own_collisions = 0;
            self.conflict = true;
        }
    }

    /// A burst heard (bytes between two idle lines), ending at `end` µs:
    /// ours (its echo, checked) or another pack's. Returns the frames for
    /// the node, none of them ours. `err`: the UART saw a framing or noise
    /// error in it.
    pub fn on_burst<'a>(&mut self, end: u32, now_ms: u32, bytes: &'a [u8], err: bool) -> Frames<'a> {
        let none = Frames::new(&[]);
        if let Some(f) = self.flight {
            // Our bytes exactly (the echo, however late it is handed over),
            // or anything heard while we sent: it started before our burst
            // ended (the next turn starts a gap after it).
            let copy = !err && bytes == &self.sent.0[..self.sent.1];
            let started = end.wrapping_sub(bytes.len() as u32 * self.p.byte_us);
            let ours = copy
                || (started.wrapping_sub(f.end) as i32) < 0
                    && (end.wrapping_sub(f.start) as i32) >= 0
                    && (end.wrapping_sub(f.end) as i32) <= self.echo_slack() as i32;
            if ours {
                self.flight = None;
                self.anchor = end;
                if copy {
                    self.echo_seen = true;
                    self.stats.echo_ok += 1;
                    self.errors = self.errors.saturating_sub(1);
                    self.last = Some(f.pos);
                    self.own_collisions = 0;
                } else {
                    // Another pack sent too (or noise): nobody could read it.
                    self.last = None;
                    self.collided(f, now_ms);
                }
                return none;
            }
        }
        self.anchor = end;
        self.stats.bursts_heard += 1;
        if bytes == &self.sent.0[..self.sent.1] && !err {
            // Our own echo, later than we waited for it.
            self.last = None;
            return none;
        }
        // The sender's position: every block decoded, one sender.
        let mut it = Frames::new(bytes);
        let mut src = None;
        let mut mixed = false;
        let mut n = 0u32;
        for f in &mut it {
            let s = f.id as u8;
            n += 1;
            if src.is_some_and(|x| x != s) {
                mixed = true;
            }
            src = Some(s);
        }
        let clean = !err && it.bad == 0 && n > 0 && !mixed;
        self.last = if clean { src.and_then(|s| self.position(s)) } else { None };
        if !clean {
            self.stats.garbled += 1;
        }
        self.stats.frames_heard += n;
        Frames::new(bytes)
    }

    /// Our own turn collided `CONFLICT_AFTER` times in a row: another pack
    /// uses our address (`Node::on_link_conflict`), once.
    pub fn take_conflict(&mut self) -> bool {
        core::mem::take(&mut self.conflict)
    }

    /// One of our bursts collided since the last call
    /// (`Node::on_link_collision`: a claim nobody heard does not count).
    pub fn take_collision(&mut self) -> bool {
        core::mem::take(&mut self.collided_flag)
    }

    /// Frames waiting to be sent.
    pub fn waiting(&self) -> usize {
        self.queued
    }
}

/// The node's clock while the PC tools hold the bus for an update
/// (`DESIGN.md`, "Updating one pack inside a bank"): the link is paused,
/// not lost. While paused the node's time stands still, so nothing ages:
/// no pack goes offline, no master times out, no address goes stale, and
/// when the bank talks again everyone is where they were. A pause longer
/// than [`PauseClock::MAX_MS`] lets the time run again (the tables age out
/// as for a bus that is gone). The caller feeds it the wall time (ms) and
/// whether the bus watch holds (`bus::update_in_progress`).
#[derive(Clone, Copy, Debug, Default)]
pub struct PauseClock {
    /// The wall time the pause began.
    since: Option<u32>,
    /// The pauses before, ms.
    offset: u32,
}

impl PauseClock {
    /// The longest pause the node's time stands still for: an update at
    /// 19200 (about 2 minutes) and its 20 s hold, with room.
    pub const MAX_MS: u32 = 300_000;

    /// Paused (or not) from `wall` on.
    pub fn set(&mut self, wall: u32, paused: bool) {
        match (self.since, paused) {
            (None, true) => self.since = Some(wall),
            (Some(s), false) => {
                self.offset = self.offset.wrapping_add(wall.wrapping_sub(s).min(Self::MAX_MS));
                self.since = None;
            }
            _ => {}
        }
    }

    pub fn paused(&self) -> bool {
        self.since.is_some()
    }

    /// The node's time at `wall`: the wall time less the pauses.
    pub fn now(&self, wall: u32) -> u32 {
        let held = self.since.map_or(0, |s| wall.wrapping_sub(s).min(Self::MAX_MS));
        wall.wrapping_sub(self.offset).wrapping_sub(held)
    }
}

/// The bank side of sharing UART4 with the PC tools (`DESIGN.md`, "Sharing
/// UART4 with the PC"): when a bank burst may start. Fed with what the
/// Modbus task's bus watch saw (`comms::modbus::bus`); times are the
/// node's ms.
///
/// - After any frame that is not the bank's (a request, a reply, the
///   bootloader, noise) the bank waits [`Coexist::HOLD_MS`]: longer than a
///   tool's gap between its requests, so a tool's poll runs undisturbed.
/// - A tool that polls on a period (batlog: once a second) is learned: the
///   starts of its sessions (traffic after [`Coexist::SESSION_GAP_MS`] of
///   none), three intervals within 5 % of their mean (batlog sleeps to the
///   next second: a few ms of jitter; a retry after a lost reply comes
///   about half a period off, and must not look periodic). The bank then keeps
///   out of the line from `lead` before the next start is due until the
///   tool has started (or [`Coexist::WAIT_MS`] has passed), so its first
///   request does not meet a bank burst either. A start within 10 % of the
///   period from its due time sets the next; a session in between (a retry
///   after a lost reply, another tool) leaves the period alone, but is
///   remembered: when the due start then does not come, the tool has
///   shifted (batlog after a poll that overran its second) and the period
///   follows the start in between. A due start that does not come is
///   waited for again at the next period, and the period forgotten after
///   [`Coexist::MISSES`] in a row.
/// - The caller adds what the bus watch knows outright: an update or a
///   reset under way, a request waiting for its reply, a reply of ours owed
///   (`bank_rs485::pc_quiet`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Coexist {
    /// The end of the last external frame.
    last: Option<u32>,
    /// The starts of the last sessions, newest last, and how many.
    starts: [u32; 4],
    n: usize,
    /// The next session's start, while the period holds, and the period.
    due: Option<u32>,
    period: u32,
    /// Due starts that did not come, in a row.
    misses: u8,
    /// A session start between two due ones (the phase, if the tool
    /// shifted).
    between: Option<u32>,
    /// Keep out of the line this long before `due` (ms): the longest burst
    /// and a margin.
    lead: u32,
}

impl Coexist {
    /// After an external frame, no burst for this long.
    pub const HOLD_MS: u32 = 100;
    /// Traffic after this much silence starts a session.
    pub const SESSION_GAP_MS: u32 = 300;
    /// A due session that does not come frees the line this long after.
    pub const WAIT_MS: u32 = 200;
    /// Due sessions missed in a row before the period is forgotten.
    pub const MISSES: u8 = 3;

    pub fn new(p: &Params) -> Coexist {
        Coexist { lead: p.burst_us(TURN_FRAMES) / 1000 + 30, ..Coexist::default() }
    }

    /// The bus watch's "last external frame ended at" (`now` minus its
    /// `since_external_ms`), whenever the caller looks.
    pub fn external(&mut self, end: u32) {
        let new_session = match self.last {
            Some(l) if end == l => return,
            Some(l) => end.wrapping_sub(l) >= Self::SESSION_GAP_MS && (end.wrapping_sub(l) as i32) > 0,
            None => true,
        };
        self.last = Some(end);
        if !new_session {
            return;
        }
        if let Some(due) = self.due {
            // On time: its phase gives the next; between two: not the
            // periodic tool's, the period stays.
            if (end.wrapping_sub(due) as i32).unsigned_abs() * 100 <= self.period * 10 {
                self.due = Some(end.wrapping_add(self.period));
                self.misses = 0;
                self.between = None;
            } else {
                self.between = Some(end);
            }
            return;
        }
        if self.n == self.starts.len() {
            self.starts.copy_within(1.., 0);
            self.n -= 1;
        }
        self.starts[self.n] = end;
        self.n += 1;
        if self.n == self.starts.len() {
            let d = [0, 1, 2].map(|k| self.starts[k + 1].wrapping_sub(self.starts[k]));
            let mean = (d[0] + d[1] + d[2]) / 3;
            let steady = (200..=10_000).contains(&mean) && d.iter().all(|x| x.abs_diff(mean) * 100 <= mean * 5);
            if steady {
                self.due = Some(end.wrapping_add(mean));
                self.period = mean;
                self.misses = 0;
            }
        }
    }

    /// A burst may start now, as far as the PC tools go.
    pub fn may_send(&mut self, now: u32) -> bool {
        if let Some(l) = self.last {
            if now.wrapping_sub(l) < Self::HOLD_MS {
                return false;
            }
        }
        while let Some(due) = self.due {
            let to = due.wrapping_sub(now) as i32;
            if to > self.lead as i32 {
                break;
            }
            if to >= -(Self::WAIT_MS as i32) {
                return false;
            }
            // It did not come: the tool shifted to the start in between,
            // or wait for the next; forget it after `MISSES`.
            self.misses += 1;
            if self.misses >= Self::MISSES {
                self.due = None;
                self.n = 0;
            } else {
                self.due = Some(self.between.take().unwrap_or(due).wrapping_add(self.period));
            }
        }
        true
    }

    /// A periodic tool is known (its next start, ms).
    pub fn due(&self) -> Option<u32> {
        self.due
    }

    /// How long before a due start the bank keeps out (ms).
    pub fn lead_ms(&self) -> u32 {
        self.lead
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::node::LinkState;
    use std::vec::Vec;

    fn hb(src: u8, k: u8) -> Frame {
        PrivId { kind: Kind::Heartbeat, aux: 0x12, tag: 0x34, src }.frame([k, 0, 0, 0, 0, 0, 0, 0])
    }

    fn page(src: u8, page: u8) -> Frame {
        PrivId { kind: Kind::Status, aux: page, tag: 0x34, src }.frame([0; 8])
    }

    #[test]
    fn frames_round_trip_through_cobs() {
        for (id, data) in [
            (PrivId { kind: Kind::Claim, aux: 0, tag: 0, src: 0 }.encode(), [0u8; 8]),
            (PrivId { kind: Kind::Block, aux: 0xFF, tag: 0xFF, src: 16 }.encode(), [0xFF; 8]),
            (PrivId { kind: Kind::Heartbeat, aux: 1, tag: 0, src: 3 }.encode(), [0, 1, 0, 2, 0, 0, 3, 0]),
        ] {
            let f = Frame::ext(id, data, 8);
            let mut w = [0u8; WIRE];
            encode(&f, &mut w);
            assert_eq!((w[0], w[WIRE - 1]), (MARK, 0));
            assert!(w[..WIRE - 1].iter().all(|&b| b != 0), "{w:02x?}");
            assert_eq!(decode(&w[1..WIRE - 1]), Some(f));
            assert_eq!(Frames::new(&w).collect::<Vec<_>>(), [f]);
            // Any one byte changed (the mark too): not a frame.
            for i in 0..WIRE - 1 {
                let mut bad = w;
                bad[i] ^= 0x41;
                if bad[i] != 0 {
                    let mut it = Frames::new(&bad);
                    assert_eq!(it.next(), None, "byte {i}");
                    assert_eq!(it.bad, 1);
                }
            }
        }
        // Inverter frames (standard IDs) never travel.
        let std = Frame::ext(0x351, [0; 8], 8);
        let mut w = [0u8; WIRE];
        encode(&std, &mut w);
        assert_eq!(decode(&w[1..WIRE - 1]), None);
    }

    /// No bank frame of any type or length begins with a Modbus address a
    /// slave could take (0-247): every frame, so every burst, starts with
    /// the mark (248-255), and the bus watch sees the burst as the bank's.
    #[test]
    fn every_frame_and_burst_starts_with_a_reserved_address() {
        use crate::comms::modbus::bus::{next_piece, Chunk};
        assert!(MARK >= 248);
        let mut seed = 0x1234_5678u32;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        for kind in [Kind::Claim, Kind::Heartbeat, Kind::Write, Kind::Ack, Kind::BlockReq, Kind::Status, Kind::Block] {
            for _ in 0..2000 {
                let r = rnd();
                let id = PrivId { kind, aux: r as u8, tag: (r >> 8) as u8, src: (r >> 16) as u8 % 18 };
                let d = [rnd(), rnd()];
                let mut data = [0u8; 8];
                data[..4].copy_from_slice(&d[0].to_le_bytes());
                data[4..].copy_from_slice(&d[1].to_le_bytes());
                if r & 0x0300_0000 == 0 {
                    data = [0; 8]; // zeros: COBS's busiest case
                }
                let f = id.frame(data);
                let mut w = [0u8; WIRE];
                encode(&f, &mut w);
                assert!(w[0] >= 248, "{kind:?}: {w:02x?}");
                assert_eq!(Frames::new(&w).collect::<Vec<_>>(), [f]);
            }
        }
        // Bursts of every length the Mac sends.
        let p = Params::new(115200, 4);
        for n in 1..=TURN_FRAMES as u8 {
            let mut m = Mac::new(p, 0, 9).without_listen();
            m.push(hb(2, 0), 0);
            for k in 1..n {
                m.push(page(2, k), 0);
            }
            let mut out = [0u8; BURST_MAX];
            let mut now = 0u32;
            let len = loop {
                if let Some(len) = m.poll(now, now / 1000, true, &mut out) {
                    break len;
                }
                now += 100;
                assert!(now < 10_000_000, "never sent");
            };
            assert_eq!(len, n as usize * WIRE);
            for k in 0..n as usize {
                assert_eq!(out[k * WIRE], MARK, "frame {k} of {n}");
            }
            assert_eq!(burst_len(&out[..len]), len);
            assert_eq!(next_piece(&out[..len], Some(burst_len)), (Chunk::Bank, len));
            assert_eq!(Frames::new(&out[..len]).count(), n as usize);
        }
    }

    #[test]
    fn a_burst_splits_into_its_frames_and_counts_the_bad_ones() {
        let mut b = Vec::new();
        for f in [hb(3, 1), page(3, 0)] {
            let mut w = [0u8; WIRE];
            encode(&f, &mut w);
            b.extend_from_slice(&w);
        }
        let got: Vec<Frame> = Frames::new(&b).collect();
        assert_eq!(got, [hb(3, 1), page(3, 0)]);
        b[5] ^= 0x10;
        let mut it = Frames::new(&b);
        assert_eq!(it.by_ref().count(), 1);
        assert_eq!(it.bad, 1);
    }

    #[test]
    fn the_numbers() {
        let p = Params::new(19200, 16);
        assert_eq!((p.byte_us, p.gap_us, p.mini_us), (521, 2042, 5042));
        assert_eq!(p.period_ms, 810, "the bank's share at most 35 %");
        assert_eq!(Params::new(19200, 8).period_ms, 410);
        assert_eq!(Params::new(19200, 4).period_ms, 210);
        assert_eq!(Params::new(115200, 16).period_ms, 200);
        let t = p.timing();
        assert_eq!((t.hb_period, t.pack_timeout, t.addrs), (810, 4050, 16));
        assert_eq!((t.inv_gap, t.inv_stable, t.preempt), (Timing::CAN.inv_gap, 2000, 2000));
        assert!(t.preempt >= t.inv_stable, "a pre-empting master shows INV");
        // The master's heartbeat and timeout: the round bound, not the load
        // bound (a takeover within the GX's 5 s at 19200 with 16 slots).
        assert_eq!((p.master_hb_ms, t.master_hb, t.master_timeout), (430, 430, 2150));
        assert_eq!(Params::new(115200, 16).timing().master_timeout, 1000, "CAN's where the period is the round's");
        assert_eq!(Timing::CAN.master_hb, Timing::CAN.hb_period);
    }

    /// Positions follow the last sender; a silent round restarts at 0.
    #[test]
    fn turns_follow_the_last_burst() {
        let p = Params::new(19200, 4);
        let mut m = Mac::new(p, 0, 1).without_listen();
        let (g, t, r) = (p.gap_us, p.mini_us, p.round_us());
        // Nothing heard yet: the restart schedule from boot.
        assert_eq!(m.window(0, 0).0, g + r);
        assert_eq!(m.window(0, 2).0, g + r + 2 * t);
        // A burst from address 2 (position 1) ends at 100_000.
        let mut b = Vec::new();
        let mut w = [0u8; WIRE];
        encode(&hb(2, 0), &mut w);
        b.extend_from_slice(&w);
        assert_eq!(m.on_burst(100_000, 100, &b, false).count(), 1);
        assert_eq!(m.window(100_000, 2).0, 100_000 + g, "position 2 is next");
        assert_eq!(m.window(100_000, 3).0, 100_000 + g + t);
        assert_eq!(m.window(100_000, 0).0, 100_000 + g + 3 * t, "after the free position");
        assert_eq!(m.window(100_000, 1).0, 100_000 + g + 4 * t, "the sender itself last");
        // Past the first round: from position 0, every round.
        let late = 100_000 + g + 5 * t;
        assert_eq!(m.window(late, 0).0, 100_000 + g + r);
        assert_eq!(m.window(100_000 + g + r + t, 0).0, 100_000 + g + 2 * r);
        // A garbled burst: unknown sender, the restart schedule.
        m.on_burst(200_000, 200, &[1, 2, 3], false);
        assert_eq!(m.window(200_000, 2).0, 200_000 + g + r + 2 * t);
    }

    /// Two macs on an ideal bus: a turn each, the echo checked.
    #[test]
    fn two_packs_take_turns_and_check_their_echo() {
        let p = Params::new(19200, 4);
        let mut a = Mac::new(p, 0, 1).without_listen();
        let mut b = Mac::new(p, 0, 2).without_listen();
        a.push(hb(1, 0), 0);
        b.push(hb(2, 0), 0);
        b.push(page(2, 0), 0);
        let mut now = 0u32;
        let mut sent = Vec::new();
        let mut busy_until = 0u32;
        while now < 200_000 {
            for (k, m) in [&mut a, &mut b].into_iter().enumerate() {
                let mut out = [0u8; BURST_MAX];
                if let Some(n) = m.poll(now, now / 1000, now >= busy_until, &mut out) {
                    sent.push((k, now, n));
                    busy_until = now + n as u32 * p.byte_us;
                }
            }
            if let Some(&(k, t0, n)) = sent.last() {
                let end = t0 + n as u32 * p.byte_us;
                if now == end {
                    let bytes = if k == 0 { a.sent.0 } else { b.sent.0 }[..n].to_vec();
                    if k == 0 { a.on_sent(end) } else { b.on_sent(end) }
                    a.on_burst(end, end / 1000, &bytes, false);
                    b.on_burst(end, end / 1000, &bytes, false);
                }
            }
            now += 1;
        }
        assert_eq!(sent.iter().map(|s| s.0).collect::<Vec<_>>(), [0, 1], "address 1, then 2");
        assert_eq!(sent[1].2, 2 * WIRE, "both of b's frames in one turn");
        // A frame already waiting is not queued twice.
        a.push(page(1, 3), 0);
        a.push(page(1, 3), 0);
        assert_eq!(a.waiting(), 1);
        assert_eq!((a.stats.echo_ok, b.stats.echo_ok, a.errors(), b.errors()), (1, 1, 0, 0));
        assert!(a.echo_seen() && b.echo_seen());
        assert_eq!(a.stats.frames_heard, 2, "a heard b's two frames");
    }

    #[test]
    fn a_collision_costs_errors_requeues_and_backs_off() {
        let p = Params::new(19200, 4);
        let mut m = Mac::new(p, 0, 7).without_listen();
        m.echo_seen = true;
        let mut out = [0u8; BURST_MAX];
        let mut collisions = 0;
        let mut now = 0u32;
        while collisions < 32 {
            m.push(hb(1, 0), now / 1000);
            if let Some(n) = m.poll(now, now / 1000, true, &mut out) {
                let end = now + n as u32 * p.byte_us;
                let mut garbled = out[..n].to_vec();
                garbled[3] ^= 0xFF;
                m.on_burst(end, end / 1000, &garbled, false);
                collisions += 1;
                if collisions < 32 {
                    assert_eq!(m.waiting(), 1, "sent again");
                }
                now = end;
            }
            now += 100;
            if collisions == 16 {
                assert_eq!(m.state(now / 1000), LinkState::Passive);
            }
        }
        assert_eq!(m.state(now / 1000), LinkState::BusOff);
        assert!(m.take_conflict(), "our own turn collided again and again");
        assert_eq!(m.waiting(), 0, "bus-off drops everything");
    }

    #[test]
    fn a_late_wakeup_waits_for_the_next_turn_and_a_busy_bus_defers() {
        let p = Params::new(19200, 4);
        let mut m = Mac::new(p, 0, 3).without_listen();
        m.push(hb(1, 0), 0);
        let (w, last) = m.window(0, 0);
        let mut out = [0u8; BURST_MAX];
        assert_eq!(m.poll(last + 1, 0, true, &mut out), None, "too late");
        let (w2, _) = m.window(last + 1, 0);
        assert_eq!(w2, w + p.round_us());
        assert_eq!(m.next_wake(last + 1), Some(w2));
        // Its start is a random point of the window's first part.
        let _ = m.poll(w2, 0, true, &mut out);
        let at = m.next_wake(w2).unwrap();
        assert!(at >= w2 && at < w2 + p.mini_us - 4 * p.byte_us);
        assert_eq!(m.poll(at, 0, false, &mut out), None, "someone is talking");
        assert_eq!(m.poll(at + 10, 0, true, &mut out), None, "that window has passed");
        assert!(m.next_wake(at + 10).is_some_and(|t| t > at + 10));
        let (w3, _) = m.window(w2 + p.mini_us, 0);
        let mut t = w3;
        while m.poll(t, 0, true, &mut out).is_none() {
            t += 50;
            assert!(t < w3 + p.mini_us, "sent in its window");
        }
    }

    #[test]
    fn a_pause_stops_the_node_clock() {
        let mut c = PauseClock::default();
        assert_eq!(c.now(1000), 1000);
        c.set(1000, false);
        c.set(2000, true);
        assert!(c.paused());
        assert_eq!(c.now(2000), 2000);
        assert_eq!(c.now(90_000), 2000, "time stands still");
        c.set(92_000, false);
        assert_eq!(c.now(92_000), 2000, "and goes on from there");
        assert_eq!(c.now(93_000), 3000);
        // A pause past MAX_MS: time runs again after it.
        let mut c = PauseClock::default();
        c.set(u32::MAX - 10, true);
        assert_eq!(c.now((u32::MAX - 10).wrapping_add(PauseClock::MAX_MS)), u32::MAX - 10);
        assert_eq!(c.now((u32::MAX - 10).wrapping_add(PauseClock::MAX_MS + 500)), (u32::MAX - 10).wrapping_add(500));
        c.set((u32::MAX - 10).wrapping_add(PauseClock::MAX_MS + 1000), false);
        assert_eq!(c.now((u32::MAX - 10).wrapping_add(PauseClock::MAX_MS + 1000)), (u32::MAX - 10).wrapping_add(1000));
    }

    /// After its start a pack sends nothing for `LISTEN_MS`, whatever it
    /// has queued; the node's address listen is at least as long.
    #[test]
    fn a_pack_listens_before_its_first_burst() {
        for (baud, slots) in [(115200, 16), (115200, 4), (19200, 16), (19200, 4)] {
            let p = Params::new(baud, slots);
            assert!(p.timing().addr_listen >= LISTEN_MS, "{baud} {slots}");
            let start = 77_000u32;
            let mut m = Mac::new(p, start, 5);
            m.push(hb(2, 0), start / 1000);
            let mut out = [0u8; BURST_MAX];
            let mut now = start;
            let first = loop {
                if (now - start) % 100_000 < 250 {
                    m.push(hb(2, 0), now / 1000); // the node's, every period
                }
                if m.poll(now, now / 1000, true, &mut out).is_some() {
                    break now;
                }
                now += 250;
            };
            assert!(first.wrapping_sub(start) >= LISTEN_MS * 1000, "{baud} {slots}: {}", first - start);
            assert!(first.wrapping_sub(start) < LISTEN_MS * 1000 + 2 * p.round_us(), "then at its turn");
        }
        assert_eq!(Timing::CAN.addr_listen, crate::bank::timing::ADDR_LISTEN, "CAN keeps its listen");
    }

    #[test]
    fn burst_len_finds_the_burst_at_the_start() {
        let mut b = Vec::new();
        for f in [hb(3, 1), page(3, 0)] {
            let mut w = [0u8; WIRE];
            encode(&f, &mut w);
            b.extend_from_slice(&w);
        }
        let n = b.len();
        b.extend_from_slice(&[0x01, 0x04, 0x10, 0x00]); // a Modbus request after it
        assert_eq!(burst_len(&b), n);
        assert_eq!(burst_len(&b[1..]), 0, "not at a mark");
        assert_eq!(burst_len(&[0, 1, 2]), 0, "no whole frame");
    }

    #[test]
    fn an_exact_echo_counts_however_late() {
        let p = Params::new(115200, 4);
        let mut m = Mac::new(p, 0, 3).without_listen();
        m.push(hb(1, 0), 0);
        let mut out = [0u8; BURST_MAX];
        let mut now = 0;
        let n = loop {
            if let Some(n) = m.poll(now, now / 1000, true, &mut out) {
                break n;
            }
            now += 10;
        };
        let end = now + n as u32 * p.byte_us;
        // Handed over 3 ms after the burst ended: still our echo.
        m.on_burst(end + 3000, end / 1000, &out[..n].to_vec(), false);
        assert_eq!((m.stats.echo_ok, m.errors()), (1, 0));
    }

    #[test]
    fn the_pc_tools_get_the_line() {
        let mut c = Coexist::new(&Params::new(19200, 16));
        assert!(c.may_send(0));
        c.external(1000);
        assert!(!c.may_send(1050), "within the hold");
        assert!(c.may_send(1000 + Coexist::HOLD_MS));
        // A poll every second, learned after four sessions.
        for k in 1..4 {
            c.external(1000 + k * 1000);
            c.external(1000 + k * 1000 + 40);
        }
        assert_eq!(c.due(), Some(5000));
        assert!(c.may_send(4500));
        assert!(!c.may_send(4950), "the next poll is due");
        c.external(5005);
        assert!(!c.may_send(5050));
        assert!(c.may_send(5200));
        assert_eq!(c.due(), Some(6005));
        // A retry in between (a reply lost, 500 ms of silence) is not the
        // poller's start: the period stays.
        c.external(5600);
        assert_eq!(c.due(), Some(6005));
        // A start 8 % late still is: it sets the phase.
        c.external(6085);
        assert_eq!(c.due(), Some(7085));
        // It stops: the line is free after each wait, the start expected
        // again a period later, forgotten after three misses.
        assert!(!c.may_send(7200));
        assert!(c.may_send(7400));
        assert_eq!(c.due(), Some(8085));
        assert!(!c.may_send(8100));
        // A wake-up after a whole missed period: the next due is checked
        // too (here within its wait: no burst).
        assert!(!c.may_send(9200));
        assert_eq!(c.due(), Some(9085));
        assert!(c.may_send(9400));
        assert_eq!(c.due(), None);
        assert!(c.may_send(10_100));
        // The poller shifts by 400 ms (a poll overran its second): the due
        // start does not come, the one in between gives the new phase.
        let mut c = Coexist::new(&Params::new(19200, 16));
        for k in 0..4 {
            c.external(k * 1000);
        }
        assert_eq!(c.due(), Some(4000));
        c.external(4400);
        assert_eq!(c.due(), Some(4000), "between: the period stays");
        assert!(!c.may_send(4450), "the hold");
        assert!(c.may_send(4520));
        assert_eq!(c.due(), Some(5400));
        assert!(!c.may_send(5350));
        c.external(5402);
        assert_eq!(c.due(), Some(6402));
        // A retry pattern (a lost reply every poll: starts 520 ms after the
        // poll's) is not learned as a period.
        let mut c = Coexist::new(&Params::new(19200, 16));
        for k in 0..6 {
            c.external(k * 1000 + 5);
            c.external(k * 1000 + 525);
        }
        assert_eq!(c.due(), None);
    }

    #[test]
    fn the_period_keeps_the_bank_within_its_share() {
        for (baud, slots) in [(19200, 16), (19200, 8), (115200, 16)] {
            let p = Params::new(baud, slots);
            let line = slots as u32 * p.burst_us(2) / 10 / p.period_ms;
            assert!(line <= LOAD_PERCENT, "{baud} {slots}: {line} %");
        }
    }

    #[test]
    fn no_echo_hardware_sends_without_errors() {
        let p = Params::new(115200, 4);
        let mut m = Mac::new(p, 0, 3).without_listen();
        let mut out = [0u8; BURST_MAX];
        let mut now = 0u32;
        let mut sent = 0;
        while sent < 5 {
            m.push(hb(2, 0), now / 1000);
            if m.poll(now, now / 1000, true, &mut out).is_some() {
                sent += 1;
            }
            now += 50;
        }
        m.tick(now + 100_000, now / 1000 + 100);
        assert_eq!((m.errors(), m.stats.echo_missing, m.echo_seen()), (0, 0, false));
    }
}

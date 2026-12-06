//! Chain position from the parallel-link pins (PD3-PD6): where this pack sits
//! in a chain of packs linked port to port, and how many packs the chain
//! has. Hints for the bank protocol, never needed by it. The design, C's
//! scheme for reference, the faults and the proposal for the bank:
//! `CHAIN.md` next to this file.
//!
//! **Wiring** (Seplos 3.0, two internal RS485 ports per pack): the top
//! pack's RS485A ("middle") port goes to the PC; each pack's RS485B
//! ("right") port goes to the next pack's RS485A port, straight cable.
//! - Flag PD6 low: **a pack above**. Its RS485B pin 3 is GND, read on our
//!   RS485A pin 3 (Seplos: "master flag enable").
//! - Flag PD5 low: **a pack below**. Its RS485A pin 6 is GND, read on our
//!   RS485B pin 6 ("slave flag enable").
//! - Line PD3 (RS485A pin 4): to the pack above; line PD4 (RS485B pin 4):
//!   to the pack below. Open drain, wired-AND: a pack releases a line as an
//!   input with pull-up and pulls it low as an open-drain output, never
//!   drives it high.
//!
//! C V1.43l reads the same flags (0x08010A18, every 1 ms, low for 100 ms to
//! set, high to clear): neither = standalone (address 0); PD5 only = master
//! (address 1); both = middle slave; PD6 only = end slave. Its addresses
//! 2-20 come from a TIM4-timed pulse exchange on PD3/PD4 (EXTI3 0x0800B4D4,
//! EXTI4 0x0800B6DC, TIM4 0x08014C28; 5 ms per pack, every 500 ms). This
//! scheme is our own, not C's: the two do not understand each other.
//!
//! **The pulse code.** A value v (1-16) is a low pulse of `v × Q` (Q =
//! 12 ms), decoded within ±4 ms; anything else is a bad pulse. Every 1 s the
//! top sends 1 down. A pack that receives v from above has position v + 1
//! and sends v + 1 down; the end pack (no pack below) answers 1 up, and a
//! middle pack sends what it receives from below + 1 up: the tail, the
//! packs from it to the end. So the top's count is 1 + tail, a middle
//! pack's its position + tail, the end's its position: every pack learns
//! the count.
//! - **Pipelined relay.** A pack starts its outgoing pulse 3 ms after the
//!   incoming one starts and times its width itself, from its own start:
//!   the whole chain is crossed in about 16 × 4 ms + 16 Q each way, and
//!   width errors never add up along the chain.
//! - **Bad stays bad.** A pack that relays a bad or stuck pulse holds its
//!   own for `POISON` (beyond every code), so the packs below see a bad
//!   pulse too, never a wrong value. A sample that came too late (a flash
//!   erase stops the CPU) taints the pulse it measured, and a pulse
//!   released too late becomes `POISON` long: a stall costs a cycle, never
//!   a wrong value.
//! - **Locked to the cycle.** Values are confirmed on a grid: the top's
//!   1 s cycle for pulses from above, the delay after our own pulse for
//!   answers from below (`LOCK_TOL`). A pulse off the grid never counts
//!   toward a value, and alone changes nothing: noise between the cycles
//!   is ignored. Two that agree on a new grid (a new top, packs added or
//!   removed below) clear the value and start over there.
//!
//! **Never two packs on one position silently.**
//! - A value is taken after `CONFIRM` (4) equal pulses in a row on one
//!   grid; it is cleared at the first or second pulse of a change, or by
//!   `HOLD`. Every pack relays every pulse, so a change reaches all packs
//!   below in the same cycle: the pack that held a position drops it at
//!   least a cycle before another can take it, even with one pulse lost.
//! - A pack that had a pack above and lost it (a cable pulled, the pack
//!   above unpowered) does not become the top: position unknown until a
//!   pack above is back, or a restart.
//! - A pack without the pack-above flag that receives a valid pulse from
//!   above (a broken flag input, a pack being added above) is not the top
//!   either, for `HOLD` (`Conflict`). Not any low: the PC cable on the
//!   top's RS485A port may put anything on pin 4.
//! - A new top sends after `TOP_SETTLE` but claims position 1 only after
//!   `TOP_CLAIM` without a pulse from above: longer than an old top takes
//!   to see a pack added above it, and longer than a top that started with
//!   it takes to reach a pack whose pack-above flag is broken.
//! - What the pins cannot tell: a chain cut at boot (or a middle pack
//!   unpowered, if its ground is not common) is two chains with two tops.
//!   Each chain is right in itself; the bank sees two tops and counts that
//!   do not match its online count (`CHAIN.md`, "Proposal").
//!
//! Pure logic: `Chain::step` takes the sampled pin levels and the time (ms,
//! wrapping) every 1 ms and returns what to drive; `chain_task` (hal) runs
//! it from TIM2's 1 ms interrupt, as C runs 0x08010A18 from its 1 ms tick,
//! so a busy executor never delays a sample. The result is published in
//! `CHAIN` for the bank (`info`).

use core::sync::atomic::{AtomicU32, Ordering};

use super::{age, reached, ADDR_MAX};

/// The code's times in ms.
pub mod timing {
    /// One unit of the pulse code.
    pub const Q: u32 = 12;
    /// A pulse decodes as v when its width is within `v × Q ± TOL`.
    pub const TOL: u32 = 4;
    /// A low shorter than this is a glitch; a relay starts after it.
    pub const START: u32 = 3;
    /// Two samples further apart than this (a stall: a flash erase stops
    /// the CPU): the pulse being measured is bad, a pulse released this
    /// late is held to `POISON`, a cycle this late is skipped.
    pub const MAX_GAP: u32 = 3;
    /// A bad pulse's relay: longer than every code (16 Q + TOL).
    pub const POISON: u32 = 20 * Q;
    /// A low longer than this is stuck (a shorted line, an unpowered pack).
    pub const STUCK: u32 = 320;
    /// The top sends a cycle this often.
    pub const PERIOD: u32 = 1000;
    /// A pulse from above is on the grid this close to the top's cycle (a
    /// multiple of `PERIOD` after the last valid one); an answer from below
    /// this close to the last valid one's delay (`Confirm`).
    pub const LOCK_TOL: u32 = 20;
    /// An answer from below counts only this soon after our own pulse.
    pub const UP_WINDOW: u32 = 600;
    /// The end pack answers this long after the pulse from above ended.
    pub const UP_GAP: u32 = 6;
    /// Equal pulses in a row on one grid before a value is taken (see
    /// `Confirm`: four, so a change is safe with one pulse lost).
    pub const CONFIRM: u8 = 4;
    /// No valid pulse for this long: the value is unknown (2.5 cycles).
    pub const HOLD: u32 = 2500;
    /// A flag must hold a new level this long (C 0x08010A18: 100 ms).
    pub const FLAG_DEBOUNCE: u32 = 100;
    /// A new top starts sending after this.
    pub const TOP_SETTLE: u32 = 500;
    /// ... and takes position 1 after this without a valid pulse from above
    /// (one makes it `Conflict` for `HOLD`): longer than the first pulses of
    /// a top that started with it take to reach it.
    pub const TOP_CLAIM: u32 = 2000;
}
use timing::*;

/// The sampled levels, `true` = low.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Pins {
    /// PD6: a pack above.
    pub above: bool,
    /// PD5: a pack below.
    pub below: bool,
    /// PD3: the line to the pack above.
    pub up: bool,
    /// PD4: the line to the pack below.
    pub down: bool,
}

/// The lines to pull low (`false`: released, input with pull-up).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Drive {
    /// PD3.
    pub up: bool,
    /// PD4.
    pub down: bool,
}

/// Why the position is what it is (logs, the bank's diagnostics).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "hal", derive(defmt::Format))]
#[repr(u8)]
pub enum Status {
    /// The driver does not run (bank mode off).
    Off = 0,
    /// No pack above or below: not in a chain.
    Alone = 1,
    /// Waiting for `CONFIRM` equal pulses (or `TOP_CLAIM`).
    Settling = 2,
    /// Position known.
    Ready = 3,
    /// A pack above, but no valid pulse from it for `HOLD`: unpowered, not
    /// running this code, a broken line, or noise.
    Silent = 4,
    /// The pack above went away while running: not the top until it is
    /// back, or a restart.
    LostAbove = 5,
    /// A valid pulse from above without the pack-above flag, within `HOLD`.
    Conflict = 6,
}

impl Status {
    fn from_bits(b: u32) -> Status {
        match b {
            1 => Status::Alone,
            2 => Status::Settling,
            3 => Status::Ready,
            4 => Status::Silent,
            5 => Status::LostAbove,
            6 => Status::Conflict,
            _ => Status::Off,
        }
    }
}

/// What the chain says about this pack.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChainInfo {
    /// A pack above (PD6, debounced).
    pub above: bool,
    /// A pack below (PD5, debounced).
    pub below: bool,
    /// 1 = top; `None` while unknown.
    pub position: Option<u8>,
    /// Packs in the chain, once this pack has heard the tail from below
    /// (every pack of a healthy chain does, not only the top).
    pub count: Option<u8>,
    /// The top: no pack above, a pack below, claimed (position 1).
    pub top: bool,
    pub status: Status,
}

impl ChainInfo {
    pub const OFF: ChainInfo =
        ChainInfo { above: false, below: false, position: None, count: None, top: false, status: Status::Off };

    /// Packed for `CHAIN`: bit 0 above, 1 below, 2 top, 4-7 status, 8-15
    /// position, 16-23 count (0 = unknown).
    pub fn to_bits(self) -> u32 {
        self.above as u32
            | (self.below as u32) << 1
            | (self.top as u32) << 2
            | (self.status as u32) << 4
            | (self.position.unwrap_or(0) as u32) << 8
            | (self.count.unwrap_or(0) as u32) << 16
    }

    pub fn from_bits(b: u32) -> ChainInfo {
        let opt = |v: u32| (v != 0).then_some(v as u8);
        ChainInfo {
            above: b & 1 != 0,
            below: b & 2 != 0,
            top: b & 4 != 0,
            status: Status::from_bits((b >> 4) & 0xF),
            position: opt((b >> 8) & 0xFF),
            count: opt((b >> 16) & 0xFF),
        }
    }
}

/// The chain as the driver last saw it (`ChainInfo::to_bits`); 0 (`Off`)
/// while the driver does not run. Written by `chain_task` only.
pub static CHAIN: AtomicU32 = AtomicU32::new(0);

/// The bank's view: what `chain_task` published last.
pub fn info() -> ChainInfo {
    ChainInfo::from_bits(CHAIN.load(Ordering::Acquire))
}

pub fn publish(i: ChainInfo) {
    CHAIN.store(i.to_bits(), Ordering::Release);
}

/// The value of a pulse `w` ms wide: `v × Q ± TOL`, v in 1..=16.
pub fn decode(w: u32) -> Option<u8> {
    let v = (w + Q / 2) / Q;
    if (1..=ADDR_MAX as u32).contains(&v) && w.abs_diff(v * Q) <= TOL {
        Some(v as u8)
    } else {
        None
    }
}

/// A value to send: `None` (bad, or past 16) is poison.
fn width(v: Option<u8>) -> u32 {
    match v {
        Some(v @ 1..=ADDR_MAX) => v as u32 * Q,
        _ => POISON,
    }
}

/// A flag, debounced both ways.
#[derive(Clone, Copy, Default, Debug)]
struct Flag {
    on: bool,
    since: Option<u32>,
}

impl Flag {
    #[inline(never)]
    fn feed(&mut self, now: u32, raw: bool) -> bool {
        if raw == self.on {
            self.since = None;
        } else if let Some(t) = self.since {
            if age(now, t) >= FLAG_DEBOUNCE {
                self.on = raw;
                self.since = None;
            }
        } else {
            self.since = Some(now);
        }
        self.on
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxEvent {
    None,
    /// Low for `START` since t0: a pulse, not a glitch.
    Start(u32),
    /// The pulse from t0 ended (or got stuck: `None`), decoded.
    End(u32, Option<u8>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxState {
    Idle,
    /// Low since, not yet `START`.
    Low(u32),
    /// A pulse since.
    Pulse(u32),
    /// Stuck low: wait for high.
    Wait,
}

/// Measures the pulses on one line.
#[derive(Clone, Copy, Debug)]
struct Rx {
    state: RxState,
    /// A sample gap past `MAX_GAP` during this pulse.
    tainted: bool,
}

impl Rx {
    const NEW: Rx = Rx { state: RxState::Idle, tainted: false };

    #[inline(never)]
    fn step(&mut self, now: u32, low: bool, late: bool) -> RxEvent {
        self.tainted |= late;
        match self.state {
            RxState::Idle => {
                if low {
                    self.state = RxState::Low(now);
                    self.tainted = late;
                }
            }
            RxState::Low(t0) => {
                if !low {
                    self.state = RxState::Idle;
                } else if age(now, t0) >= START {
                    self.state = RxState::Pulse(t0);
                    return RxEvent::Start(t0);
                }
            }
            RxState::Pulse(t0) => {
                let w = age(now, t0);
                if !low {
                    self.state = RxState::Idle;
                    return RxEvent::End(t0, if self.tainted { None } else { decode(w) });
                }
                if w > STUCK {
                    self.state = RxState::Wait;
                    return RxEvent::End(t0, None);
                }
            }
            RxState::Wait => {
                if !low {
                    self.state = RxState::Idle;
                }
            }
        }
        RxEvent::None
    }
}

/// Pulls one line low: open-ended from `start` until `finish` sets the width.
#[derive(Clone, Copy, Debug)]
struct Tx {
    on: bool,
    since: u32,
    until: Option<u32>,
    poisoned: bool,
}

impl Tx {
    const NEW: Tx = Tx { on: false, since: 0, until: None, poisoned: false };

    fn start(&mut self, now: u32) {
        *self = Tx { on: true, since: now, until: None, poisoned: false };
    }

    /// The width, from the start (a no-op when not pulling).
    fn finish(&mut self, v: Option<u8>) {
        if self.on && self.until.is_none() {
            self.poisoned = !matches!(v, Some(1..=ADDR_MAX));
            self.until = Some(self.since.wrapping_add(width(v)));
        }
    }

    fn pulse(&mut self, now: u32, v: u8) {
        self.start(now);
        self.finish(Some(v));
    }

    /// True when a valid pulse ended now.
    #[inline(never)]
    fn step(&mut self, now: u32) -> bool {
        if !self.on {
            return false;
        }
        match self.until {
            Some(u) if reached(now, u) => {
                if !self.poisoned && age(now, u) > MAX_GAP {
                    // Released too late: the width would be wrong.
                    self.poisoned = true;
                    let p = self.since.wrapping_add(POISON);
                    self.until = Some(p);
                    self.on = !reached(now, p);
                    false
                } else {
                    self.on = false;
                    !self.poisoned
                }
            }
            // Never open-ended for long (an input stuck low ends its relay
            // with `End(_, None)` at `STUCK`).
            None if age(now, self.since) > STUCK + POISON => {
                self.on = false;
                false
            }
            _ => false,
        }
    }
}

/// A value taken after `CONFIRM` equal ones in a row on one grid: the
/// top's cycle (a pulse from above starts a multiple of `PERIOD` after the
/// last valid one) or the answer's delay after our own pulse.
/// - On the grid, another value clears ours at once and starts over.
/// - Off the grid, a pulse never counts toward a value: alone it changes
///   nothing (noise between the cycles), and only a second one that agrees
///   with it on a new grid clears ours and starts over there (a new top, a
///   change below). Our own value on a new grid moves the grid (the top
///   restarted).
/// - `HOLD` without a valid pulse on the grid clears everything.
///
/// Every value is cleared at the first or second pulse of a change, or by
/// `HOLD` (2.5 cycles), and confirmed at the fourth at the earliest: a
/// pack never takes a value before the pack that held it has dropped it,
/// even when one pulse of the change is lost.
#[derive(Clone, Copy, Debug, Default)]
struct Confirm {
    value: Option<u8>,
    cand: u8,
    streak: u8,
    /// When the last valid one on the grid came.
    last: Option<u32>,
    /// Its grid: its start (position), its delay after our own pulse (tail).
    phase: u32,
    /// A valid one off the grid with another value: its phase and value.
    alt: Option<(u32, u8)>,
}

/// Phase b is on the grid of phase a: a cycle (a multiple of `PERIOD`
/// later) or a delay (the same).
fn fits(cycle: bool, a: u32, b: u32) -> bool {
    if cycle {
        let d = age(b, a);
        let k = (d + PERIOD / 2) / PERIOD;
        k >= 1 && d.abs_diff(k * PERIOD) <= LOCK_TOL
    } else {
        a.abs_diff(b) <= LOCK_TOL
    }
}

impl Confirm {
    /// A valid v at `phase`. True when it counted (on the grid, or our
    /// value on a new one).
    #[inline(never)]
    fn feed(&mut self, now: u32, v: u8, phase: u32, cycle: bool) -> bool {
        if self.last.is_none() || fits(cycle, self.phase, phase) {
            if v == self.cand && self.last.is_some() {
                self.streak = self.streak.saturating_add(1);
            } else {
                self.cand = v;
                self.streak = 1;
                self.value = None;
            }
            if self.streak >= CONFIRM {
                self.value = Some(v);
            }
        } else if self.value != Some(v) {
            if !self.alt.is_some_and(|(p, a)| a == v && fits(cycle, p, phase)) {
                self.alt = Some((phase, v));
                return false;
            }
            self.cand = v;
            self.streak = 1;
            self.value = None;
        }
        self.alt = None;
        self.last = Some(now);
        self.phase = phase;
        true
    }

    fn tick(&mut self, now: u32) {
        if self.last.is_some_and(|t| age(now, t) > HOLD) {
            *self = Confirm::default();
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Role {
    /// No flag.
    Alone,
    Top,
    Middle,
    End,
    /// The pack above went away, or a valid pulse from above without its
    /// flag within `HOLD`.
    Blocked,
}

/// One pack's chain logic.
#[derive(Clone, Debug)]
pub struct Chain {
    above: Flag,
    below: Flag,
    had_above: bool,
    /// A valid pulse from above without the pack-above flag came then.
    conflict_at: Option<u32>,
    role: Role,
    role_since: u32,
    /// The role is `TOP_CLAIM` old (latched: no time looks recent again
    /// when the clock wraps).
    claimed: bool,
    /// The role is `HOLD` old (latched).
    waited: bool,
    last_step: Option<u32>,
    /// PD3: down pulses from above in, up pulses out.
    rx_up: Rx,
    tx_up: Tx,
    /// PD4: down pulses out, up pulses from below in.
    rx_down: Rx,
    tx_down: Tx,
    /// The pulse from below now on PD4 is the answer, this long after ours.
    up_ok: Option<u32>,
    /// Our last valid pulse down ended then: the answer is due.
    up_from: Option<u32>,
    /// The end's answer.
    up_at: Option<u32>,
    /// The top's next cycle.
    next_cycle: u32,
    /// Position from above.
    pos: Confirm,
    /// Tail from below.
    tail: Confirm,
}

impl Chain {
    pub fn new(now: u32) -> Chain {
        Chain {
            above: Flag::default(),
            below: Flag::default(),
            had_above: false,
            conflict_at: None,
            role: Role::Alone,
            role_since: now,
            claimed: false,
            waited: false,
            last_step: None,
            rx_up: Rx::NEW,
            tx_up: Tx::NEW,
            rx_down: Rx::NEW,
            tx_down: Tx::NEW,
            up_ok: None,
            up_from: None,
            up_at: None,
            next_cycle: now,
            pos: Confirm::default(),
            tail: Confirm::default(),
        }
    }

    /// One sample (every 1 ms): the levels the pins had with the last
    /// `Drive` applied; returns the next `Drive`.
    pub fn step(&mut self, now: u32, pins: Pins) -> Drive {
        let late = self.last_step.is_some_and(|t| age(now, t) > MAX_GAP);
        self.last_step = Some(now);

        let (was_above, was_below) = (self.above.on, self.below.on);
        let above = self.above.feed(now, pins.above);
        let below = self.below.feed(now, pins.below);
        if above != was_above {
            self.pos = Confirm::default();
        }
        if below != was_below {
            self.tail = Confirm::default();
        }
        if above {
            self.had_above = true;
            self.conflict_at = None;
        }
        if self.conflict_at.is_some_and(|t| age(now, t) > HOLD) {
            self.conflict_at = None;
        }

        // Our own pulls read as released.
        let ev_up = self.rx_up.step(now, pins.up && !self.tx_up.on, late);
        let ev_down = self.rx_down.step(now, pins.down && !self.tx_down.on, late);
        if !above && matches!(ev_up, RxEvent::End(_, Some(_))) {
            self.conflict_at = Some(now);
        }

        let role = if (self.had_above && !above) || self.conflict_at.is_some() {
            Role::Blocked
        } else {
            match (above, below) {
                (false, false) => Role::Alone,
                (false, true) => Role::Top,
                (true, true) => Role::Middle,
                (true, false) => Role::End,
            }
        };
        if role != self.role {
            self.role = role;
            self.role_since = now;
            self.claimed = false;
            self.waited = false;
            self.tx_up = Tx::NEW;
            self.tx_down = Tx::NEW;
            self.up_ok = None;
            self.up_from = None;
            self.up_at = None;
            self.next_cycle = now.wrapping_add(TOP_SETTLE);
        }

        // Down pulses from above: position, relayed down + 1 (all of them:
        // each pack judges them itself). The end answers those on the cycle.
        if matches!(role, Role::Middle | Role::End) {
            match ev_up {
                RxEvent::Start(_) if role == Role::Middle => self.tx_down.start(now),
                RxEvent::End(t0, v) => {
                    let p = v.map(|v| v + 1).filter(|&p| p <= ADDR_MAX);
                    let counted = p.is_some_and(|p| self.pos.feed(now, p, t0, true));
                    if role == Role::Middle {
                        self.tx_down.finish(p);
                    } else if counted {
                        self.up_at = Some(now.wrapping_add(UP_GAP));
                    }
                }
                _ => {}
            }
        }
        // The answer from below, at its delay after our pulse: the tail,
        // relayed up + 1.
        if matches!(role, Role::Top | Role::Middle) {
            match ev_down {
                RxEvent::Start(t0) => {
                    self.up_ok = self.up_from.map(|r| age(t0, r)).filter(|&d| d <= UP_WINDOW);
                    if self.up_ok.is_some() {
                        self.up_from = None;
                        if role == Role::Middle {
                            self.tx_up.start(now);
                        }
                    }
                }
                RxEvent::End(_, v) => {
                    if let Some(d) = self.up_ok.take() {
                        if let Some(v) = v.filter(|&v| v < ADDR_MAX) {
                            self.tail.feed(now, v, d, false);
                        }
                        self.tx_up.finish(v.map(|v| v + 1));
                    }
                }
                RxEvent::None => {}
            }
        }
        // The end answers 1; the top sends 1 every cycle, on its grid (a
        // late cycle is skipped: off the grid, the packs below ignore it).
        if let Some(t) = self.up_at {
            if reached(now, t) {
                self.up_at = None;
                self.tx_up.pulse(now, 1);
            }
        }
        if role == Role::Top && reached(now, self.next_cycle) {
            if age(now, self.next_cycle) <= MAX_GAP {
                self.tx_down.pulse(now, 1);
            }
            self.next_cycle = self.next_cycle.wrapping_add(PERIOD);
            if reached(now, self.next_cycle) {
                self.next_cycle = now.wrapping_add(PERIOD);
            }
        }

        self.tx_up.step(now);
        if self.tx_down.step(now) {
            self.up_from = Some(now);
        } else if self.up_from.is_some_and(|r| age(now, r) > UP_WINDOW) {
            self.up_from = None;
        }
        self.claimed |= age(now, self.role_since) >= TOP_CLAIM;
        self.waited |= age(now, self.role_since) >= HOLD;
        self.pos.tick(now);
        self.tail.tick(now);
        Drive { up: self.tx_up.on, down: self.tx_down.on }
    }

    pub fn info(&self) -> ChainInfo {
        let position = match self.role {
            Role::Top => self.claimed.then_some(1),
            Role::Middle | Role::End => self.pos.value,
            Role::Alone | Role::Blocked => None,
        };
        let count = position.and_then(|p| match self.role {
            Role::End => Some(p),
            _ => self.tail.value.map(|t| p + t).filter(|&c| c <= ADDR_MAX),
        });
        let status = match self.role {
            Role::Alone => Status::Alone,
            Role::Blocked if self.conflict_at.is_some() => Status::Conflict,
            Role::Blocked => Status::LostAbove,
            _ if position.is_some() => Status::Ready,
            Role::Top => Status::Settling,
            _ if self.pos.last.is_some() || !self.waited => Status::Settling,
            _ => Status::Silent,
        };
        ChainInfo {
            above: self.above.on,
            below: self.below.on,
            position,
            count,
            top: position == Some(1),
            status,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    #[test]
    fn decode_windows() {
        assert_eq!(decode(5), None);
        assert_eq!(decode(7), None);
        for v in 1..=16u32 {
            for w in v * Q - TOL..=v * Q + TOL {
                assert_eq!(decode(w), Some(v as u8), "w {w}");
            }
            // The guard band between two codes.
            for w in v * Q + TOL + 1..(v + 1) * Q - TOL {
                assert_eq!(decode(w), None, "w {w}");
            }
        }
        assert_eq!(decode(17 * Q), None);
        assert_eq!(decode(POISON), None);
        assert_eq!(decode(POISON - 3 * MAX_GAP), None);
    }

    #[test]
    fn info_bits_round_trip() {
        assert_eq!(ChainInfo::from_bits(0), ChainInfo::OFF);
        let i = ChainInfo { above: true, below: false, position: Some(16), count: Some(16), top: false, status: Status::Ready };
        assert_eq!(ChainInfo::from_bits(i.to_bits()), i);
        let t = ChainInfo { above: false, below: true, position: Some(1), count: None, top: true, status: Status::Ready };
        assert_eq!(ChainInfo::from_bits(t.to_bits()), t);
        for s in [Status::Alone, Status::Settling, Status::Silent, Status::LostAbove, Status::Conflict] {
            let i = ChainInfo { status: s, ..ChainInfo::OFF };
            assert_eq!(ChainInfo::from_bits(i.to_bits()), i);
        }
    }

    /// xorshift32, for repeatable noise.
    struct Rng(u32);
    impl Rng {
        fn next(&mut self) -> u32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 17;
            self.0 ^= self.0 << 5;
            self.0
        }
        fn below(&mut self, n: u32) -> u32 {
            self.next() % n
        }
    }

    /// Packs wired port to port, simulated in 0.1 ms steps; each pack samples
    /// every 1 ms on its own phase and clock.
    struct Sim {
        nodes: Vec<Chain>,
        drive: Vec<Drive>,
        powered: Vec<bool>,
        /// Clock offset per pack (its own wrapping ms clock).
        clock: Vec<u32>,
        /// Sampling phase per pack, 0..10 (0.1 ms).
        phase: Vec<u32>,
        /// Links (upper, lower): upper's PD4/PD5 to lower's PD3/PD6.
        links: Vec<(usize, usize)>,
        /// An unpowered pack's GND still pulls the flags (common ground).
        flags_when_off: bool,
        /// An unpowered pack clamps its lines low.
        line_low_when_off: bool,
        /// A pack whose PD6 input is broken (always reads high).
        broken_above: Vec<bool>,
        /// Stall (ms) per pack: it skips samples while > 0.
        stall_until: Vec<Option<u64>>,
        /// Noise: a line forced low until this tick, per (link index).
        noise_until: Vec<u64>,
        /// Tick, 0.1 ms.
        t: u64,
        rng: Rng,
    }

    impl Sim {
        fn new(n: usize, clock0: u32) -> Sim {
            let mut rng = Rng(0x1234_5678 ^ n as u32 ^ clock0);
            let clock = (0..n).map(|_| clock0.wrapping_add(rng.below(100_000))).collect();
            let phase = (0..n).map(|_| rng.below(10)).collect();
            let mut s = Sim {
                nodes: Vec::new(),
                drive: vec![Drive::default(); n],
                powered: vec![true; n],
                clock,
                phase,
                links: (0..n.saturating_sub(1)).map(|i| (i, i + 1)).collect(),
                flags_when_off: true,
                line_low_when_off: false,
                broken_above: vec![false; n],
                stall_until: vec![None; n],
                noise_until: Vec::new(),
                t: 0,
                rng,
            };
            s.nodes = (0..n).map(|i| Chain::new(s.now(i))).collect();
            s.noise_until = vec![0; s.links.len()];
            s
        }

        fn n(&self) -> usize {
            self.nodes.len()
        }

        fn now(&self, i: usize) -> u32 {
            self.clock[i].wrapping_add(((self.t + self.phase[i] as u64) / 10) as u32)
        }

        fn link_above(&self, i: usize) -> Option<(usize, usize)> {
            self.links.iter().enumerate().find(|(_, l)| l.1 == i).map(|(k, l)| (k, l.0))
        }

        fn link_below(&self, i: usize) -> Option<(usize, usize)> {
            self.links.iter().enumerate().find(|(_, l)| l.0 == i).map(|(k, l)| (k, l.1))
        }

        fn pulls(&self, j: usize, d: Drive) -> (bool, bool) {
            if self.powered[j] {
                (d.up, d.down)
            } else {
                (self.line_low_when_off, self.line_low_when_off)
            }
        }

        fn pins(&self, i: usize) -> Pins {
            let mut p = Pins { up: self.drive[i].up, down: self.drive[i].down, ..Pins::default() };
            if let Some((k, a)) = self.link_above(i) {
                p.above = !self.broken_above[i] && (self.powered[a] || self.flags_when_off);
                p.up |= self.pulls(a, self.drive[a]).1 || self.t < self.noise_until[k];
            }
            if let Some((k, b)) = self.link_below(i) {
                p.below = self.powered[b] || self.flags_when_off;
                p.down |= self.pulls(b, self.drive[b]).0 || self.t < self.noise_until[k];
            }
            p
        }

        /// One 0.1 ms tick: the packs whose sample falls on it step.
        fn tick(&mut self) {
            let due: Vec<usize> = (0..self.n())
                .filter(|&i| self.powered[i] && (self.t + self.phase[i] as u64) % 10 == 0)
                .filter(|&i| self.stall_until[i].is_none_or(|u| self.t >= u))
                .collect();
            let pins: Vec<Pins> = due.iter().map(|&i| self.pins(i)).collect();
            for (&i, p) in due.iter().zip(pins) {
                let now = self.now(i);
                self.drive[i] = self.nodes[i].step(now, p);
                self.stall_until[i] = None;
            }
            self.t += 1;
        }

        fn run_ms(&mut self, ms: u32, mut check: impl FnMut(&Sim)) {
            for _ in 0..ms * 10 {
                self.tick();
                if self.t % 10 == 0 {
                    check(self);
                }
            }
        }

        fn info(&self, i: usize) -> ChainInfo {
            self.nodes[i].info()
        }

        fn positions(&self) -> Vec<Option<u8>> {
            (0..self.n()).map(|i| if self.powered[i] { self.info(i).position } else { None }).collect()
        }

        fn counts(&self) -> Vec<Option<u8>> {
            (0..self.n()).map(|i| if self.powered[i] { self.info(i).count } else { None }).collect()
        }

        fn power(&mut self, i: usize, on: bool) {
            self.powered[i] = on;
            self.drive[i] = Drive::default();
            if on {
                self.nodes[i] = Chain::new(self.now(i));
            }
        }
    }

    /// No two powered packs share a position.
    fn no_duplicates(s: &Sim) {
        let p = s.positions();
        for i in 0..p.len() {
            for j in i + 1..p.len() {
                if p[i].is_some() {
                    assert_ne!(p[i], p[j], "packs {i} and {j} at t {} ms: {p:?}", s.t / 10);
                }
            }
        }
    }

    fn expect_chain(s: &Sim, order: &[usize]) {
        for (k, &i) in order.iter().enumerate() {
            let info = s.info(i);
            assert_eq!(info.position, Some(k as u8 + 1), "pack {i}: {info:?}");
            assert_eq!(info.count, Some(order.len() as u8), "pack {i}: {info:?}");
            assert_eq!(info.top, k == 0, "pack {i}");
            assert_eq!(info.status, Status::Ready, "pack {i}");
            assert_eq!(info.above, k > 0);
            assert_eq!(info.below, k + 1 < order.len());
        }
    }

    fn settle(n: usize) -> u32 {
        // Debounce, settle, four cycles, and a margin.
        let _ = n;
        FLAG_DEBOUNCE + TOP_SETTLE + 4 * PERIOD + 600
    }

    #[test]
    fn alone_drives_nothing() {
        let mut s = Sim::new(1, 0);
        s.run_ms(5000, |s| assert_eq!(s.drive[0], Drive::default()));
        let i = s.info(0);
        assert_eq!(i, ChainInfo { status: Status::Alone, ..ChainInfo::OFF });
    }

    #[test]
    fn chains_of_2_to_16_settle() {
        for n in [2usize, 3, 5, 8, 16] {
            let mut s = Sim::new(n, 1000);
            s.run_ms(settle(n), no_duplicates);
            let order: Vec<usize> = (0..n).collect();
            expect_chain(&s, &order);
            // And stay so.
            s.run_ms(10_000, |s| {
                no_duplicates(s);
                assert!((0..s.n()).all(|i| s.info(i).status == Status::Ready));
            });
        }
    }

    #[test]
    fn settles_within_four_cycles() {
        let mut s = Sim::new(4, 7);
        let mut ready_at = None;
        s.run_ms(6000, |s| {
            if ready_at.is_none() && (0..4).all(|i| s.info(i).status == Status::Ready && s.info(i).count == Some(4)) {
                ready_at = Some(s.t / 10);
            }
        });
        let t = ready_at.expect("never ready");
        assert!(t <= (FLAG_DEBOUNCE + TOP_SETTLE + 3 * PERIOD + 300) as u64, "ready at {t} ms");
    }

    #[test]
    fn clocks_across_the_wrap() {
        let mut s = Sim::new(5, u32::MAX - 150_000);
        s.run_ms(settle(5) + 200_000, no_duplicates);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
    }

    #[test]
    fn a_17th_pack_has_no_position_and_no_count_reaches_anyone() {
        let mut s = Sim::new(17, 0);
        s.run_ms(settle(17), no_duplicates);
        for i in 0..16 {
            assert_eq!(s.info(i).position, Some(i as u8 + 1));
            assert_eq!(s.info(i).count, None);
        }
        assert_eq!(s.info(16).position, None);
        assert_eq!(s.info(16).status, Status::Silent);
    }

    #[test]
    fn cable_cut_mid_chain_while_running() {
        let mut s = Sim::new(5, 0);
        s.run_ms(settle(5), no_duplicates);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
        // Cut between packs 2 and 3.
        s.links.retain(|&l| l != (2, 3));
        s.noise_until = vec![0; s.links.len()];
        s.run_ms(3 * PERIOD + HOLD, no_duplicates);
        expect_chain(&s, &[0, 1, 2]);
        assert_eq!(s.info(3).status, Status::LostAbove);
        assert_eq!(s.info(3).position, None);
        assert_eq!(s.info(4).status, Status::Silent);
        assert_eq!(s.info(4).position, None);
        assert!(s.drive[3] == Drive::default() && s.drive[4] == Drive::default());
        // Mended: back to five (the tail's delay changed: HOLD first).
        s.links.push((2, 3));
        s.noise_until = vec![0; s.links.len()];
        s.run_ms(settle(5) + HOLD, no_duplicates);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
    }

    #[test]
    fn cable_cut_at_boot_is_two_chains_with_two_tops() {
        // What the pins cannot tell: the bank catches it (two tops, counts
        // below its online count).
        let mut s = Sim::new(5, 0);
        s.links.retain(|&l| l != (2, 3));
        s.noise_until = vec![0; s.links.len()];
        s.run_ms(settle(5), |_| {});
        expect_chain(&s, &[0, 1, 2]);
        expect_chain(&s, &[3, 4]);
        assert!(s.info(0).top && s.info(3).top);
    }

    #[test]
    fn middle_pack_unpowered_common_ground() {
        for line_low in [false, true] {
            let mut s = Sim::new(5, 0);
            s.line_low_when_off = line_low;
            s.run_ms(settle(5), no_duplicates);
            s.power(2, false);
            s.run_ms(HOLD + 3 * PERIOD, no_duplicates);
            for i in [0, 1] {
                assert_eq!(s.info(i).position, Some(i as u8 + 1));
                // The tail cannot pass the unpowered pack.
                assert_eq!(s.info(i).count, None, "pack {i}, line low {line_low}");
            }
            for i in [3, 4] {
                assert_eq!(s.info(i).position, None, "pack {i}, line low {line_low}");
                assert_eq!(s.info(i).status, Status::Silent);
            }
            s.power(2, true);
            s.run_ms(settle(5) + HOLD, no_duplicates);
            expect_chain(&s, &[0, 1, 2, 3, 4]);
        }
    }

    #[test]
    fn middle_pack_unpowered_without_common_ground() {
        let mut s = Sim::new(5, 0);
        s.flags_when_off = false;
        s.run_ms(settle(5), no_duplicates);
        s.power(2, false);
        s.run_ms(HOLD + 3 * PERIOD, no_duplicates);
        // Pack 1 is the end now; pack 3 lost its pack above.
        expect_chain(&s, &[0, 1]);
        assert_eq!(s.info(3).status, Status::LostAbove);
        assert_eq!(s.info(4).status, Status::Silent);
        s.power(2, true);
        s.run_ms(settle(5) + HOLD, no_duplicates);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
    }

    #[test]
    fn top_unpowered_and_back() {
        let mut s = Sim::new(3, 0);
        s.run_ms(settle(3), no_duplicates);
        s.power(0, false);
        s.run_ms(HOLD + 2 * PERIOD, no_duplicates);
        assert_eq!(s.positions(), vec![None, None, None]);
        s.power(0, true);
        s.run_ms(settle(3), no_duplicates);
        expect_chain(&s, &[0, 1, 2]);
    }

    #[test]
    fn pack_added_at_the_end() {
        let mut s = Sim::new(4, 0);
        s.links.retain(|&l| l != (2, 3));
        s.noise_until = vec![0; s.links.len()];
        s.power(3, false);
        s.run_ms(settle(3), no_duplicates);
        expect_chain(&s, &[0, 1, 2]);
        s.power(3, true);
        s.links.push((2, 3));
        s.noise_until = vec![0; s.links.len()];
        s.run_ms(settle(4) + HOLD, no_duplicates);
        expect_chain(&s, &[0, 1, 2, 3]);
    }

    #[test]
    fn pack_inserted_in_the_middle_while_running() {
        // Physical order 0, 1, X=4, 2, 3: X joins between 1 and 2.
        for unplug_first in [true, false] {
            let mut s = Sim::new(5, 0);
            s.links = vec![(0, 1), (1, 2), (2, 3)];
            s.noise_until = vec![0; 3];
            s.run_ms(settle(4), no_duplicates);
            expect_chain(&s, &[0, 1, 2, 3]);
            s.links.retain(|&l| l != (1, 2));
            s.noise_until = vec![0; s.links.len()];
            if unplug_first {
                s.run_ms(HOLD, no_duplicates);
            }
            s.links.push((1, 4));
            s.links.push((4, 2));
            s.noise_until = vec![0; s.links.len()];
            s.run_ms(settle(5) + HOLD, no_duplicates);
            expect_chain(&s, &[0, 1, 4, 2, 3]);
        }
    }

    #[test]
    fn pack_removed_from_the_middle_while_running() {
        let mut s = Sim::new(5, 0);
        s.run_ms(settle(5), no_duplicates);
        // Pack 2 out, 1 linked to 3.
        s.links.retain(|&l| l != (1, 2) && l != (2, 3));
        s.power(2, false);
        s.noise_until = vec![0; s.links.len()];
        s.run_ms(500, no_duplicates);
        s.links.push((1, 3));
        s.noise_until = vec![0; s.links.len()];
        s.run_ms(settle(4) + HOLD, no_duplicates);
        expect_chain(&s, &[0, 1, 3, 4]);
    }

    #[test]
    fn pack_added_above_the_top_never_two_tops() {
        let mut s = Sim::new(4, 0);
        s.links = vec![(1, 2), (2, 3)];
        s.noise_until = vec![0; 2];
        s.run_ms(settle(3), no_duplicates);
        expect_chain(&s, &[1, 2, 3]);
        s.links.insert(0, (0, 1));
        s.noise_until = vec![0; 3];
        s.run_ms(settle(4) + HOLD, |s| {
            no_duplicates(s);
            assert!((0..4).filter(|&i| s.info(i).top).count() <= 1);
        });
        expect_chain(&s, &[0, 1, 2, 3]);
    }

    /// Pack 0 joins above the top of 1-2-3-4; noise on link `k` from
    /// `from` ms after the plug, `len` ms long. Returns when pack 3 dropped
    /// its old position (ms after the plug).
    fn join_above(k: usize, from: u32, len: u32) -> u64 {
        let mut s = Sim::new(5, 0);
        s.links = vec![(1, 2), (2, 3), (3, 4)];
        s.noise_until = vec![0; 3];
        s.run_ms(settle(4), no_duplicates);
        expect_chain(&s, &[1, 2, 3, 4]);
        s.links.insert(0, (0, 1));
        s.noise_until = vec![0; 4];
        let plug = s.t;
        let dropped = core::cell::Cell::new(None);
        let check = |s: &Sim| {
            no_duplicates(s);
            assert!((0..5).filter(|&i| s.info(i).top).count() <= 1);
            if dropped.get().is_none() && s.info(3).position != Some(3) {
                dropped.set(Some((s.t - plug) / 10));
            }
        };
        s.run_ms(from, check);
        s.noise_until[k] = s.t + len as u64 * 10;
        s.run_ms(settle(5) + 2 * HOLD, check);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
        dropped.get().unwrap()
    }

    #[test]
    fn pack_added_above_the_top_with_pulses_lost_below() {
        // Without a loss pack 3 drops at the new top's second pulse (p2,
        // ~1.6 s after the plug); the fourth (p4), the first that can
        // confirm a position, comes 2 s later.
        let base = join_above(1, 0, 0);
        assert!((1500..1800).contains(&base), "dropped at {base} ms");
        // p2 lost above pack 3 (link 1 or 2), or p2 and p3: it drops later
        // (at p3, or by HOLD), always before p4. No duplicate meanwhile
        // (checked every ms in `join_above`).
        for (k, len) in [(1, 400), (2, 400), (1, 1400)] {
            let t = join_above(k, 1450, len);
            assert!(t > base + 100 && t < base + 2 * PERIOD as u64 - 300, "link {k}, {len} ms: dropped at {t} ms");
        }
    }

    #[test]
    fn top_reboot_keeps_the_others() {
        let mut s = Sim::new(4, 0);
        s.run_ms(settle(4), no_duplicates);
        s.power(0, false);
        s.run_ms(300, no_duplicates);
        s.power(0, true);
        // The others follow the top's new grid without dropping.
        s.run_ms(settle(4), |s| {
            no_duplicates(s);
            assert!((1..4).all(|i| s.info(i).status == Status::Ready), "t {}", s.t / 10);
        });
        expect_chain(&s, &[0, 1, 2, 3]);
    }

    #[test]
    fn broken_pack_above_flag_is_not_a_second_top() {
        let mut s = Sim::new(4, 0);
        s.broken_above[2] = true;
        s.run_ms(settle(4) + HOLD, |s| {
            no_duplicates(s);
            assert!(!s.info(2).top);
        });
        assert_eq!(s.info(2).status, Status::Conflict);
        assert_eq!(s.info(3).status, Status::Silent);
        assert_eq!(s.positions(), vec![Some(1), Some(2), None, None]);
    }

    /// Every powered pack's position and count are right or unknown.
    fn never_wrong(s: &Sim, order: &[usize]) {
        for (k, &i) in order.iter().enumerate() {
            let info = s.info(i);
            assert!(info.position.is_none() || info.position == Some(k as u8 + 1), "pack {i}: {info:?}");
            assert!(info.count.is_none() || info.count == Some(order.len() as u8), "pack {i}: {info:?}");
        }
    }

    #[test]
    fn short_glitches_change_nothing() {
        let mut s = Sim::new(4, 0);
        s.run_ms(settle(4), no_duplicates);
        for _ in 0..600_000 {
            // A 0.1-2.5 ms low on a random link every 20 ms on average.
            if s.rng.below(200) == 0 {
                let k = s.rng.below(s.links.len() as u32) as usize;
                s.noise_until[k] = s.t + 1 + s.rng.below(25) as u64;
            }
            s.tick();
            if s.t % 10 == 0 {
                no_duplicates(&s);
                assert!((0..4).all(|i| s.info(i).status == Status::Ready), "t {}", s.t / 10);
            }
        }
        expect_chain(&s, &[0, 1, 2, 3]);
    }

    /// Lows of 3-40 ms on random links, at random times.
    fn noisy(s: &mut Sim, ticks: u32, every: u32, check: impl Fn(&Sim)) {
        for _ in 0..ticks {
            if s.rng.below(every) == 0 {
                let k = s.rng.below(s.links.len() as u32) as usize;
                s.noise_until[k] = s.t + 30 + s.rng.below(370) as u64;
            }
            s.tick();
            if s.t % 10 == 0 {
                check(s);
            }
        }
    }

    #[test]
    fn rare_long_noise_costs_little() {
        // One 3-40 ms low every 2 s on average: rarely unknown.
        let mut s = Sim::new(5, 0);
        s.run_ms(settle(5), no_duplicates);
        let unknown = core::cell::Cell::new(0u32);
        noisy(&mut s, 1_200_000, 20_000, |s| {
            no_duplicates(s);
            never_wrong(s, &[0, 1, 2, 3, 4]);
            unknown.set(unknown.get() + (0..5).filter(|&i| s.info(i).position.is_none()).count() as u32);
        });
        assert!(unknown.get() < 5 * 120_000 / 100, "unknown {} of {}", unknown.get(), 5 * 120_000);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
    }

    #[test]
    fn heavy_noise_recovers() {
        // A 3-40 ms low every 50 ms on average (on each link every 200 ms):
        // far beyond a real line; positions drop, and come back after.
        for seed in 0..4u32 {
            let mut s = Sim::new(5, seed * 7919);
            s.run_ms(settle(5), no_duplicates);
            noisy(&mut s, 300_000, 500, |_| {});
            s.run_ms(settle(5) + HOLD, no_duplicates);
            expect_chain(&s, &[0, 1, 2, 3, 4]);
        }
    }

    /// `cargo test-host --release bank::chain::tests::survey -- --ignored
    /// --nocapture`: how often heavy noise (as `heavy_noise_recovers`) gives
    /// a wrong value at some pack within a minute, over 200 runs. Measured
    /// 2026-12-01: a wrong position in 2 runs, a wrong count in 20 (four
    /// pulses on the grid in a row, each stretched by noise to the same
    /// wrong code). Never under `rare_long_noise_costs_little`.
    #[test]
    #[ignore]
    fn survey_heavy_noise() {
        let (mut wrong_pos, mut wrong_cnt, mut runs) = (0, 0, 0);
        for seed in 0..200u32 {
            let mut s = Sim::new(5, seed * 7919 + 13);
            s.rng = Rng(seed.wrapping_mul(2654435761) | 1);
            s.run_ms(settle(5), |_| {});
            let wp = core::cell::Cell::new(false);
            let wc = core::cell::Cell::new(false);
            noisy(&mut s, 600_000, 500, |s| {
                for k in 0..5 {
                    let i = s.info(k);
                    if i.position.is_some() && i.position != Some(k as u8 + 1) { wp.set(true); }
                    if i.count.is_some() && i.count != Some(5) { wc.set(true); }
                }
            });
            runs += 1;
            wrong_pos += wp.get() as u32;
            wrong_cnt += wc.get() as u32;
        }
        std::println!("runs {runs}: wrong position in {wrong_pos}, wrong count in {wrong_cnt}");
        assert!(wrong_pos <= 6 && wrong_cnt <= 40);
    }

    /// A random pack stops sampling for a while (a flash erase stops the CPU).
    fn stalls(s: &mut Sim, ticks: u32, every: u32, max: u32, check: impl Fn(&Sim)) {
        for _ in 0..ticks {
            if s.rng.below(every) == 0 {
                let i = s.rng.below(s.n() as u32) as usize;
                s.stall_until[i] = Some(s.t + 20 + s.rng.below(max * 10) as u64);
            }
            s.tick();
            if s.t % 10 == 0 {
                check(s);
            }
        }
    }

    #[test]
    fn flash_stalls_cost_little() {
        // A 2-40 ms stall of a random pack every 2 s on average.
        let mut s = Sim::new(5, 0);
        s.run_ms(settle(5), no_duplicates);
        let unknown = core::cell::Cell::new(0u32);
        stalls(&mut s, 1_200_000, 20_000, 40, |s| {
            no_duplicates(s);
            never_wrong(s, &[0, 1, 2, 3, 4]);
            unknown.set(unknown.get() + (0..5).filter(|&i| s.info(i).position.is_none()).count() as u32);
        });
        assert!(unknown.get() < 5 * 120_000 / 100, "unknown {} of {}", unknown.get(), 5 * 120_000);
    }

    #[test]
    fn heavy_stalls_never_give_a_wrong_position() {
        // A 2-30 ms stall every 20 ms on average.
        let mut s = Sim::new(5, 0);
        s.run_ms(settle(5), no_duplicates);
        stalls(&mut s, 600_000, 200, 30, |s| {
            no_duplicates(s);
            never_wrong(s, &[0, 1, 2, 3, 4]);
        });
        s.run_ms(settle(5) + HOLD, no_duplicates);
        expect_chain(&s, &[0, 1, 2, 3, 4]);
    }

    #[test]
    fn floating_flag_is_debounced() {
        let mut s = Sim::new(2, 0);
        s.run_ms(settle(2), no_duplicates);
        // Pack 1's flag input chatters: 0-60 ms runs of the wrong level
        // never last the debounce.
        let mut c = Chain::new(0);
        let mut now = 0u32;
        let mut rng = Rng(99);
        let mut level = false;
        let mut run = 0;
        for _ in 0..20_000 {
            if run == 0 {
                level = !level;
                run = if level { 1 + rng.below(60) } else { 1 + rng.below(5) };
            }
            run -= 1;
            c.step(now, Pins { above: level, ..Pins::default() });
            assert!(!c.info().above);
            now += 1;
        }
    }

    #[test]
    fn a_c_firmware_master_above_is_silent() {
        // C V1.43l's master pulses PD4 low for 5 ms every 500 ms.
        let mut c = Chain::new(0);
        for now in 0..10_000u32 {
            let d = c.step(now, Pins { above: true, up: now % 500 < 5, ..Pins::default() });
            assert_eq!(d, Drive::default());
        }
        assert_eq!(c.info().status, Status::Silent);
    }
}

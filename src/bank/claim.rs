//! Address claim, J1939-81 style (`DESIGN.md`, "Identity and address
//! claim"): listen, claim the preferred address if it is free (else the next
//! free one), wait 250 ms for a contender; the lower NAME keeps an address.
//!
//! States: `Listen → Claiming → Claimed`, and `CannotClaim` when every
//! address is held (a 17th pack). A claimed address is defended: against a
//! claim with a higher NAME by our own claim, and lost to a lower one. A
//! frame from our own address (we never receive our own) means a second
//! holder: our claim goes out again and the NAMEs decide.

use super::frame::{FrameBuf, Kind, PrivId};
use super::name::{claim_aux, tag, Name};
use super::{age, index, reached, Timing, ADDR_COUNT, ADDR_MIN, ADDR_NULL};
#[cfg(test)]
use super::timing::{ADDR_LISTEN, ADDR_STALE, CANNOT_CLAIM_RETRY, CLAIM_WAIT, DEFEND_MIN};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClaimState {
    Listen { until: u32 },
    Claiming { addr: u8, until: u32 },
    Claimed { addr: u8 },
    CannotClaim { retry_at: u32 },
}

#[derive(Clone, Copy, Debug)]
struct Contender {
    addr: u8,
    name: Name,
    at: u32,
}

/// Contenders remembered for the losers' spreading.
const CONTENDERS: usize = 8;

/// A pack in a chain (a pack above or below) whose position is still
/// settling waits this long after its start for it before its first claim
/// (the position is Ready at about 3.7 s, `chain`).
pub const CHAIN_WAIT_MS: u32 = 5000;

#[derive(Clone, Debug)]
pub struct AddressClaim {
    t: Timing,
    name: Name,
    preferred: u8,
    state: ClaimState,
    /// The last frame from each address (never ours).
    seen: [Option<u32>; ADDR_COUNT],
    contenders: [Option<Contender>; CONTENDERS],
    next_contender: usize,
    /// Send our claim at the next tick (a contention: at once).
    claim_now: bool,
    /// Send it when `DEFEND_MIN` allows (a frame from our address).
    defend: bool,
    last_sent: Option<u32>,
    cannot_now: bool,
    duplicate_name: bool,
    claimed_event: Option<u8>,
    lost_event: bool,
    /// The address just lost: the next claim spreads from it.
    lost_addr: Option<u8>,
    /// The claim goes out a second time halfway through the wait, so two
    /// packs claiming one address must both lose two frames to miss each
    /// other (the simulator found double claims with one lost frame each).
    second_at: Option<u32>,
    /// `preferred` is the address we had (persisted, or held since), not
    /// the NAME's.
    had: bool,
    /// When we started (the chain's wait counts from it).
    started: u32,
    /// The chain position while it is Ready, and whether to wait for it
    /// ([`set_chain`](Self::set_chain)).
    chain_pos: Option<u8>,
    chain_wait: bool,
    /// The position goes before the address we had: the first claim after
    /// a power-on ([`after_power_on`](Self::after_power_on)) whose listen
    /// no update paused.
    chain_first: bool,
}

#[cfg(test)]
use super::timing::LOSE_SETTLE;

impl AddressClaim {
    /// Starts listening (CAN's timing). `preferred`: the persisted address
    /// (None: spread by NAME).
    pub fn new(now: u32, name: Name, preferred: Option<u8>) -> Self {
        Self::with_timing(now, name, preferred, Timing::CAN)
    }

    /// Starts listening, with the link's timing and address range.
    pub fn with_timing(now: u32, name: Name, preferred: Option<u8>, t: Timing) -> Self {
        let had = preferred.filter(|a| (ADDR_MIN..=t.addrs).contains(a));
        let preferred = had.unwrap_or(super::name::default_preferred(name, t.addrs));
        AddressClaim {
            t,
            name,
            preferred,
            state: ClaimState::Listen { until: now.wrapping_add(t.addr_listen) },
            seen: [None; ADDR_COUNT],
            contenders: [None; CONTENDERS],
            next_contender: 0,
            claim_now: false,
            defend: false,
            last_sent: None,
            cannot_now: false,
            duplicate_name: false,
            claimed_event: None,
            lost_event: false,
            lost_addr: None,
            second_at: None,
            had: had.is_some(),
            started: now,
            chain_pos: None,
            chain_wait: false,
            chain_first: false,
        }
    }

    /// The chain (`DESIGN.md`, "The chain position"): `position` while it
    /// is Ready, preferred at a claim over the NAME's address, and over the
    /// address we had after a power-on; `wait`: in a chain, still settling,
    /// so a claim that would put the position first waits for it until
    /// `CHAIN_WAIT_MS` after the start.
    pub fn set_chain(&mut self, position: Option<u8>, wait: bool) {
        self.chain_pos = position.filter(|a| (ADDR_MIN..=self.t.addrs).contains(a));
        self.chain_wait = wait;
    }

    /// This start was a power-on (RCC_CSR PORRSTF): a bank switched on, so
    /// the first claim puts the chain position before the address we had
    /// and the addresses follow the cabling. Any other start (an update's
    /// bootloader, a crash, the watchdog, a Modbus reset) is a pack
    /// rejoining a running bank: it keeps its address, which the PC tools
    /// and the packs an update paused expect (they resume when they hear it).
    pub fn after_power_on(&mut self) {
        self.chain_first = true;
    }

    /// The chain position goes first at our next claim.
    fn position_first(&self) -> bool {
        self.chain_first || !self.had
    }

    pub fn state(&self) -> ClaimState {
        self.state
    }

    /// The address we hold (data may use it).
    pub fn address(&self) -> Option<u8> {
        match self.state {
            ClaimState::Claimed { addr } => Some(addr),
            _ => None,
        }
    }

    /// The address our claim frames carry.
    pub fn claiming(&self) -> Option<u8> {
        match self.state {
            ClaimState::Claiming { addr, .. } | ClaimState::Claimed { addr } => Some(addr),
            _ => None,
        }
    }

    /// A listen in progress starts over (the link was paused: the packs
    /// were silent, their addresses unheard).
    pub fn listen_again(&mut self, now: u32) {
        if let ClaimState::Listen { .. } = self.state {
            self.state = ClaimState::Listen { until: now.wrapping_add(self.t.addr_listen) };
            // The bank may still be paused (silent) when we claim: the
            // address we had first, not a position a silent pack may hold.
            self.chain_first = false;
        }
    }

    /// After a long bus-off: listen again, preferring the address we had.
    pub fn relisten(&mut self, now: u32) {
        if let Some(a) = self.claiming() {
            self.preferred = a;
            self.had = true;
            self.chain_first = false;
            self.lost_event |= matches!(self.state, ClaimState::Claimed { .. });
        }
        self.state = ClaimState::Listen { until: now.wrapping_add(self.t.addr_listen) };
        self.lost_addr = None;
    }

    /// After a short bus-off: claim our address again at once.
    pub fn reclaim(&mut self, now: u32) {
        if let Some(addr) = self.claiming() {
            self.lost_event |= matches!(self.state, ClaimState::Claimed { .. });
            self.state = ClaimState::Claiming { addr, until: now.wrapping_add(self.t.claim_wait) };
            self.claim_now = true;
            self.second_at = Some(now.wrapping_add(self.t.claim_wait / 2));
        }
    }

    fn free(&self, now: u32, a: u8) -> bool {
        a <= self.t.addrs && index(a).is_some_and(|i| self.seen[i].map_or(true, |t| age(now, t) >= self.t.addr_stale))
    }

    /// The k-th free address after `start` (cyclic, `start` excluded); past
    /// the last free one it wraps around them.
    fn kth_free_after(&self, now: u32, start: u8, k: usize) -> Option<u8> {
        let mut free = [0u8; ADDR_COUNT];
        let mut n = 0;
        for off in 1..ADDR_COUNT {
            let a = ADDR_MIN + ((start - ADDR_MIN) as usize + off).rem_euclid(ADDR_COUNT) as u8;
            if self.free(now, a) {
                free[n] = a;
                n += 1;
            }
        }
        (n > 0).then(|| free[(k.max(1) - 1) % n])
    }

    /// The first free of the chain position and the preferred address (in
    /// [`position_first`](Self::position_first)'s order), else the next free
    /// one after the first.
    fn start_claim(&mut self, now: u32) {
        let (first, second) = match self.chain_pos {
            Some(p) if self.position_first() => (p, self.preferred),
            Some(p) => (self.preferred, p),
            None => (self.preferred, self.preferred),
        };
        let pick = [first, second].into_iter().find(|&a| self.free(now, a)).or_else(|| self.kth_free_after(now, first, 1));
        self.go_claim(now, pick);
    }

    fn go_claim(&mut self, now: u32, pick: Option<u8>) {
        match pick {
            Some(addr) => {
                self.state = ClaimState::Claiming { addr, until: now.wrapping_add(self.t.claim_wait) };
                self.claim_now = true;
                self.second_at = Some(now.wrapping_add(self.t.claim_wait / 2));
            }
            None => {
                self.state = ClaimState::CannotClaim { retry_at: now.wrapping_add(self.t.cannot_claim_retry) };
                self.cannot_now = true;
            }
        }
    }

    /// Lost `addr` to a lower NAME: after `LOSE_SETTLE`, the k-th free
    /// address after it, k = the contenders with a lower NAME than ours, so
    /// the losers of one round spread out.
    fn lose(&mut self, now: u32, addr: u8) {
        self.lost_event |= matches!(self.state, ClaimState::Claimed { .. });
        self.lost_addr = Some(addr);
        self.state = ClaimState::Listen { until: now.wrapping_add(self.t.lose_settle) };
    }

    fn claim_after_loss(&mut self, now: u32, addr: u8) {
        let k = self
            .contenders
            .iter()
            .flatten()
            .filter(|c| c.addr == addr && c.name < self.name && age(now, c.at) <= self.t.contender_keep)
            .count();
        let pick = self.kth_free_after(now, addr, k);
        self.go_claim(now, pick);
    }

    /// A CLAIM from `src` with the NAME `other`.
    pub fn on_claim(&mut self, now: u32, src: u8, other: Name) {
        let Some(i) = index(src) else { return };
        if other == self.name {
            // Ours are never received: a second pack with our NAME.
            self.duplicate_name = true;
            return;
        }
        self.seen[i] = Some(now);
        self.contenders[self.next_contender] = Some(Contender { addr: src, name: other, at: now });
        self.next_contender = (self.next_contender + 1) % CONTENDERS;
        if self.claiming() == Some(src) {
            if other < self.name {
                self.lose(now, src);
            } else {
                self.claim_now = true;
            }
        }
    }

    /// Our claim may not have been heard (the link saw it collide): the
    /// wait starts again from its next sending, which the link retries.
    pub fn on_collision(&mut self, now: u32) {
        if let ClaimState::Claiming { addr, .. } = self.state {
            self.state = ClaimState::Claiming { addr, until: now.wrapping_add(self.t.claim_wait) };
            self.second_at = Some(now.wrapping_add(self.t.claim_wait / 2));
        }
    }

    /// Any other private frame from `src`.
    pub fn on_frame(&mut self, now: u32, src: u8) {
        let Some(i) = index(src) else { return };
        self.seen[i] = Some(now);
        if self.claiming() == Some(src) {
            self.defend = true;
        }
    }

    /// Drops the times past their use (they would look recent again when
    /// the clock wraps).
    fn expire(&mut self, now: u32) {
        for s in &mut self.seen {
            if s.is_some_and(|t| age(now, t) >= self.t.addr_stale) {
                *s = None;
            }
        }
        for c in &mut self.contenders {
            if c.is_some_and(|c| age(now, c.at) > self.t.contender_keep) {
                *c = None;
            }
        }
        if self.last_sent.is_some_and(|t| age(now, t) >= self.t.defend_min) {
            self.last_sent = None;
        }
    }

    /// Advances the state and adds our claim frames to `out`.
    pub fn tick(&mut self, now: u32, out: &mut FrameBuf) {
        self.expire(now);
        match self.state {
            ClaimState::Listen { until }
                if reached(now, until)
                    && !(self.chain_wait && self.position_first() && age(now, self.started) < CHAIN_WAIT_MS) =>
            {
                match self.lost_addr.take() {
                    Some(a) => self.claim_after_loss(now, a),
                    None => self.start_claim(now),
                }
            }
            ClaimState::Claiming { addr, until } if reached(now, until) => {
                self.state = ClaimState::Claimed { addr };
                self.preferred = addr;
                self.had = true;
                self.chain_first = false;
                self.claimed_event = Some(addr);
            }
            ClaimState::CannotClaim { retry_at } if reached(now, retry_at) => self.start_claim(now),
            _ => {}
        }
        match self.state {
            ClaimState::Claiming { .. } => {
                if self.second_at.is_some_and(|t| reached(now, t)) {
                    self.second_at = None;
                    self.claim_now = true;
                }
            }
            _ => self.second_at = None,
        }
        let defend_ok = self.defend && self.last_sent.map_or(true, |t| age(now, t) >= self.t.defend_min);
        if self.claim_now || defend_ok {
            if let Some(a) = self.claiming() {
                out.push(self.claim_frame(a));
                self.last_sent = Some(now);
            }
            self.claim_now = false;
            self.defend = false;
        }
        if self.cannot_now {
            out.push(self.claim_frame(ADDR_NULL));
            self.cannot_now = false;
        }
    }

    /// Our claim of the address we hold again (the refresh, `node`), so
    /// packs that started after our claim count us (`table::Entry::claimed`).
    pub fn refresh_frame(&self) -> Option<super::frame::Frame> {
        self.address().map(|a| self.claim_frame(a))
    }

    fn claim_frame(&self, src: u8) -> super::frame::Frame {
        PrivId { kind: Kind::Claim, aux: claim_aux(self.name), tag: tag(self.name), src }.frame(self.name.to_le_bytes())
    }

    /// The address just claimed (to persist), once.
    pub fn take_claimed(&mut self) -> Option<u8> {
        self.claimed_event.take()
    }

    /// The claimed address was given up, once.
    pub fn take_lost(&mut self) -> bool {
        core::mem::take(&mut self.lost_event)
    }

    /// Another pack sent a claim with our NAME, once.
    pub fn take_duplicate(&mut self) -> bool {
        core::mem::take(&mut self.duplicate_name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::frame::Frame;

    fn claims(out: &FrameBuf) -> impl Iterator<Item = (u8, Name)> + '_ {
        out.as_slice().iter().filter_map(|f| {
            let id = PrivId::decode(f)?;
            (id.kind == Kind::Claim).then(|| (id.src, u64::from_le_bytes(f.data)))
        })
    }

    fn run(c: &mut AddressClaim, from: u32, to: u32) -> FrameBuf {
        let mut out = FrameBuf::new();
        let mut t = from;
        while t <= to {
            c.tick(t, &mut out);
            t += 10;
        }
        out
    }

    #[test]
    fn listens_then_claims_the_preferred_address() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        let out = run(&mut c, 0, ADDR_LISTEN - 10);
        assert_eq!(out.len(), 0, "silent while listening");
        let out = run(&mut c, ADDR_LISTEN, ADDR_LISTEN);
        assert_eq!(claims(&out).collect::<Vec<_>>(), [(5, 100)]);
        assert_eq!(c.address(), None, "not before the claim wait");
        let out = run(&mut c, ADDR_LISTEN + 10, ADDR_LISTEN + CLAIM_WAIT);
        assert_eq!(claims(&out).collect::<Vec<_>>(), [(5, 100)], "once more halfway");
        assert_eq!(c.address(), Some(5));
        assert_eq!(c.take_claimed(), Some(5));
        assert_eq!(c.take_claimed(), None);
    }

    /// The chain: its position (while Ready) is preferred over the
    /// persisted address after a power-on, after it otherwise; a chained
    /// pack still settling waits for it, up to `CHAIN_WAIT_MS` after its
    /// start, when the position would go first.
    #[test]
    fn the_chain_position_is_preferred_and_waited_for() {
        // After a power-on, Ready: position 3 over the persisted 5.
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.after_power_on();
        c.set_chain(Some(3), false);
        let out = run(&mut c, 0, ADDR_LISTEN);
        assert_eq!(claims(&out).collect::<Vec<_>>(), [(3, 100)]);
        // Any other start keeps the address it had; the position when that
        // is taken.
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.set_chain(Some(3), true);
        assert_eq!(claims(&run(&mut c, 0, ADDR_LISTEN)).collect::<Vec<_>>(), [(5, 100)], "no wait either");
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.on_frame(0, 5);
        c.set_chain(Some(3), false);
        assert_eq!(claims(&run(&mut c, 0, ADDR_LISTEN)).collect::<Vec<_>>(), [(3, 100)]);
        // A power-on whose position is taken: the address it had.
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.after_power_on();
        c.on_frame(0, 3);
        c.set_chain(Some(3), false);
        assert_eq!(claims(&run(&mut c, 0, ADDR_LISTEN)).collect::<Vec<_>>(), [(5, 100)]);
        // A power-on whose listen an update paused: the address it had.
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.after_power_on();
        c.set_chain(Some(3), false);
        c.listen_again(100);
        assert_eq!(claims(&run(&mut c, 100, 100 + ADDR_LISTEN)).collect::<Vec<_>>(), [(5, 100)]);
        // Settling: no claim at the listen's end; Ready at 3.7 s: position 2.
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.after_power_on();
        c.set_chain(None, true);
        assert_eq!(run(&mut c, 0, 3_600).len(), 0, "waits for the chain");
        c.set_chain(Some(2), false);
        assert_eq!(claims(&run(&mut c, 3_700, 3_700)).collect::<Vec<_>>(), [(2, 100)]);
        // Never Ready: claims the persisted address at 5 s.
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.after_power_on();
        c.set_chain(None, true);
        assert_eq!(run(&mut c, 0, CHAIN_WAIT_MS - 10).len(), 0);
        assert_eq!(claims(&run(&mut c, CHAIN_WAIT_MS, CHAIN_WAIT_MS)).collect::<Vec<_>>(), [(5, 100)]);
        // A position beyond the link's addresses is no hint.
        let mut c = AddressClaim::with_timing(0, 100, Some(3), Timing { addrs: 4, ..Timing::CAN });
        c.after_power_on();
        c.set_chain(Some(9), false);
        assert_eq!(claims(&run(&mut c, 0, ADDR_LISTEN)).collect::<Vec<_>>(), [(3, 100)]);
    }

    #[test]
    fn an_occupied_preferred_address_is_skipped() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.on_frame(0, 5);
        c.on_frame(0, 6);
        let out = run(&mut c, 0, ADDR_LISTEN);
        assert_eq!(claims(&out).next(), Some((7, 100)));
    }

    #[test]
    fn a_stale_address_is_free_again() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.on_frame(0, 5);
        let mut out = FrameBuf::new();
        c.relisten(ADDR_STALE);
        c.tick(ADDR_STALE + ADDR_LISTEN, &mut out);
        assert_eq!(claims(&out).next(), Some((5, 100)));
    }

    #[test]
    fn the_lower_name_wins_a_contention() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        run(&mut c, 0, ADDR_LISTEN);
        // A higher NAME contends: we answer with our claim at once.
        c.on_claim(ADDR_LISTEN + 20, 5, 200);
        let out = run(&mut c, ADDR_LISTEN + 30, ADDR_LISTEN + 30);
        assert_eq!(claims(&out).next(), Some((5, 100)));
        // A lower NAME: we move to the next free address.
        c.on_claim(ADDR_LISTEN + 40, 5, 50);
        let out = run(&mut c, ADDR_LISTEN + 50, ADDR_LISTEN + 50 + LOSE_SETTLE);
        assert_eq!(claims(&out).next(), Some((6, 100)));
        run(&mut c, ADDR_LISTEN + 80, ADDR_LISTEN + 80 + CLAIM_WAIT);
        assert_eq!(c.address(), Some(6));
    }

    #[test]
    fn losers_of_one_round_spread_out() {
        // Contenders 10 < 20 < 30 for address 1; we are 30: two lower NAMEs,
        // so the second free address after 1.
        let mut c = AddressClaim::new(0, 30, Some(1));
        run(&mut c, 0, ADDR_LISTEN);
        c.on_claim(ADDR_LISTEN + 1, 1, 20);
        c.on_claim(ADDR_LISTEN + 2, 1, 10);
        let out = run(&mut c, ADDR_LISTEN + 10, ADDR_LISTEN + 10 + LOSE_SETTLE);
        assert_eq!(claims(&out).next(), Some((3, 30)));
    }

    #[test]
    fn a_claimed_address_is_defended_and_lost_to_a_lower_name() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        run(&mut c, 0, ADDR_LISTEN + CLAIM_WAIT);
        assert_eq!(c.address(), Some(5));
        let t = ADDR_LISTEN + CLAIM_WAIT + 100;
        c.on_claim(t, 5, 300);
        assert_eq!(claims(&run(&mut c, t, t)).next(), Some((5, 100)));
        assert_eq!(c.address(), Some(5));
        c.on_claim(t + 20, 5, 1);
        assert!(c.take_lost());
        assert_eq!(c.address(), None);
        run(&mut c, t + 30, t + 30 + LOSE_SETTLE);
        assert!(matches!(c.state(), ClaimState::Claiming { addr: 6, .. }));
    }

    #[test]
    fn a_frame_from_our_address_makes_us_claim_again_rate_limited() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        let t0 = ADDR_LISTEN + CLAIM_WAIT;
        run(&mut c, 0, t0);
        c.on_frame(t0 + 10, 5);
        assert_eq!(claims(&run(&mut c, t0 + 10, t0 + 10)).count(), 1);
        c.on_frame(t0 + 20, 5);
        assert_eq!(claims(&run(&mut c, t0 + 20, t0 + 20)).count(), 0, "within DEFEND_MIN");
        assert_eq!(claims(&run(&mut c, t0 + 30, t0 + 10 + DEFEND_MIN)).count(), 1);
    }

    #[test]
    fn a_seventeenth_pack_cannot_claim_and_retries() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        let mut out = FrameBuf::new();
        for t in (0..ADDR_LISTEN).step_by(100) {
            for a in 1..=16 {
                c.on_frame(t, a);
            }
            c.tick(t, &mut out);
        }
        assert!(out.is_empty());
        let out = run(&mut c, ADDR_LISTEN, ADDR_LISTEN);
        assert_eq!(claims(&out).collect::<Vec<_>>(), [(ADDR_NULL, 100)]);
        assert!(matches!(c.state(), ClaimState::CannotClaim { .. }));
        // The others went silent: the retry finds an address.
        let out = run(&mut c, ADDR_LISTEN + 10, ADDR_LISTEN + CANNOT_CLAIM_RETRY);
        assert_eq!(claims(&out).next(), Some((5, 100)));
    }

    #[test]
    fn a_claim_that_collided_waits_again() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        run(&mut c, 0, ADDR_LISTEN);
        c.on_collision(ADDR_LISTEN + CLAIM_WAIT - 20);
        run(&mut c, ADDR_LISTEN + 10, ADDR_LISTEN + CLAIM_WAIT + 10);
        assert_eq!(c.address(), None, "not settled by the first wait");
        run(&mut c, ADDR_LISTEN + CLAIM_WAIT + 20, ADDR_LISTEN + 2 * CLAIM_WAIT);
        assert_eq!(c.address(), Some(5));
        c.on_collision(ADDR_LISTEN + 3 * CLAIM_WAIT);
        assert_eq!(c.address(), Some(5), "a claimed address stays");
    }

    #[test]
    fn a_claim_with_our_name_is_a_duplicate() {
        let mut c = AddressClaim::new(0, 100, Some(5));
        c.on_claim(10, 3, 100);
        assert!(c.take_duplicate());
        assert!(!c.take_duplicate());
    }

    #[test]
    fn the_claim_frame_carries_sixteen_name_bits_in_its_id() {
        let mut c = AddressClaim::new(0, 0x1234_5678_9ABC_DEF0, Some(2));
        let out = run(&mut c, 0, ADDR_LISTEN);
        let f: &Frame = &out.as_slice()[0];
        let id = PrivId::decode(f).unwrap();
        assert_eq!((id.aux, id.tag, id.src), (0xDE, 0xF0, 2));
    }

    #[test]
    fn the_clock_may_wrap() {
        let t0 = u32::MAX - 300;
        let mut c = AddressClaim::new(t0, 100, Some(5));
        let mut out = FrameBuf::new();
        let mut t = t0;
        for _ in 0..100 {
            c.tick(t, &mut out);
            t = t.wrapping_add(10);
        }
        assert_eq!(c.address(), Some(5));
    }
}

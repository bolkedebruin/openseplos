//! The sticky flying master (`DESIGN.md`, "Election").
//!
//! Rank, lower is better: `(not INV, UNSYNCED, not TOP, NAME bits 16..63)`
//! ([`Rank`]), all in
//! every heartbeat. An eligible pack takes over when the master has been
//! silent for `MASTER_TIMEOUT`, no 0x351 was heard for `INV_SILENT`, and no
//! other pack still follows a master (the witness rule); it waits
//! `p × STAGGER` first, p = the better-ranked candidates still online. A
//! healthy master is never deposed by a better pack that joins; only a
//! follower that hears the inverter pre-empts a master that has not for
//! `PREEMPT`. Two masters: the worse-ranked yields at once.

use super::status::{HbRole, Heartbeat};
use super::table::BankTable;
use super::{age, reached, Timing, NO_MASTER};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    /// After boot, a bus-off or a yield, or while no master is alive and
    /// this pack may not take over.
    Listen,
    Follower,
    /// Waiting its stagger before it takes over.
    Candidate,
    Master,
}

impl Role {
    pub fn hb(self) -> HbRole {
        match self {
            Role::Listen | Role::Candidate => HbRole::None,
            Role::Follower => HbRole::Follower,
            Role::Master => HbRole::Master,
        }
    }
}

/// A candidate's rank, lower is better; field order is the comparison
/// order: `(not INV, UNSYNCED, not TOP, NAME)`. TOP: the top of a chain
/// that is consistent (`Ctx::top`); it breaks ties when no pack hears the
/// inverter yet. The master rank has no TOP: it never deposes a master.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub struct Rank {
    pub no_inv: bool,
    pub unsynced: bool,
    pub no_top: bool,
    pub name: u64,
}

impl Rank {
    /// `top`: the pack is the consistent chain's top.
    pub fn of(hb: &Heartbeat, top: bool) -> Rank {
        Rank { no_inv: !hb.inv, unsynced: hb.unsynced, no_top: !top, name: hb.rank_name }
    }
}

/// Between two masters, lower is better: `(not INV, not settled, NAME)`.
/// A master is its own reference for the block, so UNSYNCED has no place;
/// a settled master beats a new one (`SETTLED`).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub struct MasterRank {
    pub no_inv: bool,
    pub fresh: bool,
    pub name: u64,
}

impl MasterRank {
    pub fn of(hb: &Heartbeat) -> MasterRank {
        MasterRank { no_inv: !hb.inv, fresh: !hb.settled, name: hb.rank_name }
    }
}

/// Whether the inverter is heard, and for how long without a gap.
#[derive(Clone, Copy, Debug, Default)]
pub struct InvTracker {
    last: Option<u32>,
    run_start: u32,
}

impl InvTracker {
    /// 0x305 or 0x307; `gap`: `Timing::inv_gap`.
    pub fn on_keepalive(&mut self, now: u32, gap: u32) {
        if self.last.map_or(true, |t| age(now, t) > gap) {
            self.run_start = now;
        }
        self.last = Some(now);
    }

    pub fn heard(&self, now: u32, gap: u32) -> bool {
        self.last.is_some_and(|t| age(now, t) <= gap)
    }

    /// Heard without a gap for this long (0 when not heard).
    pub fn run(&self, now: u32, gap: u32) -> u32 {
        if self.heard(now, gap) {
            age(now, self.run_start)
        } else {
            0
        }
    }
}

/// Why a master stopped being one.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum YieldReason {
    /// A better-ranked master's heartbeat.
    BetterMaster,
    /// A 0x351 from a better master, or from a sender it does not know.
    Limits,
    /// The link bus-off, or no address.
    Lost,
}

/// What the election needs from the rest of the node at a tick.
pub struct Ctx<'a> {
    pub now: u32,
    pub table: &'a BankTable,
    /// Our claimed address.
    pub addr: Option<u8>,
    /// We hold or are re-claiming an address (a master keeps its role).
    pub claiming: bool,
    /// The link error-active (CAN: error-active).
    pub can_active: bool,
    /// A master keeps its role on this link state: error-active or
    /// error-passive (not bus-off), or an RS485 link that cannot send for a
    /// jam (`LinkState::Blocked`).
    pub keep_master: bool,
    /// Our own measurements are valid.
    pub data_valid: bool,
    /// Our rank now.
    pub rank: Rank,
    /// The consistent chain's top (`node`'s check), for the rank.
    pub top: Option<u8>,
    /// Hold a takeover with no master alive (`node`: a chained pack's
    /// first, until the top's LEAD is heard). Never a pre-emption.
    pub hold: bool,
}

#[derive(Clone, Debug)]
pub struct Election {
    t: Timing,
    role: Role,
    /// Claimed and CAN error-active since ...
    ready_since: Option<u32>,
    /// ... for `ELECT_LISTEN` (kept, so the wrapping clock cannot undo it).
    listened: bool,
    data_valid: bool,
    /// The last heartbeat of another master.
    master_at: Option<u32>,
    master_addr: u8,
    master_rank: MasterRank,
    /// Its heartbeats have shown no INV since.
    master_no_inv_since: Option<u32>,
    last_351: Option<u32>,
    /// A 0x351 heard as master from no master we know: when.
    foreign_351: Option<u32>,
    cand_since: u32,
    inv: InvTracker,
    /// Our master rank as our last heartbeat advertised it.
    advertised: Option<MasterRank>,
    master_since: u32,
    /// Master for `SETTLED` (kept, as `listened`).
    settled: bool,
    burst_left: u8,
    next_burst: u32,
    hb_now: bool,
    became: bool,
    yielded: Option<YieldReason>,
}

impl Default for Election {
    fn default() -> Self {
        Self::new()
    }
}

impl Election {
    /// CAN's timing.
    pub const fn new() -> Self {
        Self::with_timing(Timing::CAN)
    }

    pub const fn with_timing(t: Timing) -> Self {
        Election {
            t,
            role: Role::Listen,
            ready_since: None,
            listened: false,
            data_valid: false,
            master_at: None,
            master_addr: NO_MASTER,
            master_rank: MasterRank { no_inv: true, fresh: true, name: u64::MAX },
            master_no_inv_since: None,
            last_351: None,
            foreign_351: None,
            cand_since: 0,
            inv: InvTracker { last: None, run_start: 0 },
            advertised: None,
            master_since: 0,
            settled: false,
            burst_left: 0,
            next_burst: 0,
            hb_now: false,
            became: false,
            yielded: None,
        }
    }

    pub fn role(&self) -> Role {
        self.role
    }

    /// INV: the inverter heard for at least `inv_stable`.
    pub fn inv_stable(&self, now: u32) -> bool {
        self.inv.run(now, self.t.inv_gap) >= self.t.inv_stable
    }

    /// 0x305/0x307 within `inv_gap` (not yet stable, maybe).
    pub fn inv_heard(&self, now: u32) -> bool {
        self.inv.heard(now, self.t.inv_gap)
    }

    /// May become master: claimed and error-active for `ELECT_LISTEN`, with
    /// valid data.
    pub fn eligible(&self, now: u32) -> bool {
        self.data_valid && self.ready_since.is_some_and(|t| self.listened || age(now, t) >= self.t.elect_listen)
    }

    /// The heartbeat's ELIGIBLE: claimed, error-active, valid data, without
    /// the listen. The others then count a pack that will be eligible in a
    /// moment, so at a cold start the first pack past its listen waits for
    /// a better one instead of racing it.
    pub fn eligible_flag(&self) -> bool {
        self.data_valid && self.ready_since.is_some()
    }

    /// Another master's heartbeat within `MASTER_TIMEOUT`.
    /// The link talks again after a pause: the master we follow gets a
    /// whole timeout to be heard (packs resume a frame or two apart).
    pub fn resumed(&mut self, now: u32) {
        if self.master_at.is_some() {
            self.master_at = Some(now);
        }
        // A candidate when the pause began (an update during an election)
        // waits its stagger again: the master just elected is heard first.
        if self.role == Role::Candidate {
            self.cand_since = now;
        }
    }

    fn master_alive(&self, now: u32) -> bool {
        self.master_at.is_some_and(|t| age(now, t) < self.t.master_timeout)
    }

    /// The live master's address: ours when master.
    pub fn master(&self, now: u32, addr: Option<u8>) -> Option<u8> {
        if self.role == Role::Master {
            addr
        } else if self.master_alive(now) {
            Some(self.master_addr)
        } else {
            None
        }
    }

    /// The heartbeat's master field.
    pub fn master_field(&self, now: u32, addr: Option<u8>) -> u8 {
        match self.role {
            Role::Master => addr.unwrap_or(NO_MASTER),
            Role::Follower => self.master(now, addr).unwrap_or(NO_MASTER),
            _ => NO_MASTER,
        }
    }

    /// Master for `SETTLED` or longer.
    pub fn settled(&self, now: u32) -> bool {
        self.role == Role::Master && (self.settled || age(now, self.master_since) >= self.t.settled)
    }

    /// The heartbeat we just sent: both masters of a conflict compare the
    /// heartbeats they exchanged.
    pub fn set_advertised(&mut self, hb: &Heartbeat) {
        self.advertised = Some(MasterRank::of(hb));
    }

    fn mine(&self) -> MasterRank {
        self.advertised.unwrap_or(MasterRank { no_inv: true, fresh: true, name: u64::MAX })
    }

    fn yield_role(&mut self, why: YieldReason) {
        self.role = Role::Listen;
        self.burst_left = 0;
        self.foreign_351 = None;
        self.yielded = Some(why);
    }

    /// 0x305 or 0x307.
    pub fn on_keepalive(&mut self, now: u32) {
        self.inv.on_keepalive(now, self.t.inv_gap);
    }

    /// A heartbeat from `src` (never from our own address).
    pub fn on_heartbeat(&mut self, now: u32, src: u8, hb: &Heartbeat, addr: Option<u8>) {
        if Some(src) == addr || hb.role != HbRole::Master {
            return;
        }
        let r = MasterRank::of(hb);
        if self.master_addr != src {
            self.master_no_inv_since = None;
        }
        self.master_at = Some(now);
        self.master_addr = src;
        self.master_rank = r;
        if hb.inv {
            self.master_no_inv_since = None;
        } else if self.master_no_inv_since.is_none() {
            self.master_no_inv_since = Some(now);
        }
        match self.role {
            Role::Master => {
                self.foreign_351 = None;
                if r < self.mine() {
                    self.yield_role(YieldReason::BetterMaster);
                } else {
                    // Let the other master learn sooner.
                    self.hb_now = true;
                }
            }
            Role::Candidate => self.role = Role::Follower,
            _ => {}
        }
    }

    /// A 0x351 (we never receive our own).
    pub fn on_limits_frame(&mut self, now: u32) {
        self.last_351 = Some(now);
        match self.role {
            Role::Master => {
                // A master we know: the rank decides. Otherwise a foreign
                // BMS, a master whose heartbeat has not arrived yet (two
                // masters meeting after a heal would both yield), or the last
                // frame of a master that just yielded to us: yield only when
                // another 0x351 follows without a heartbeat naming it.
                if self.master_alive(now) {
                    if self.master_rank < self.mine() {
                        self.yield_role(YieldReason::Limits);
                    }
                } else {
                    match self.foreign_351 {
                        Some(t) if age(now, t) >= self.t.foreign_confirm => self.yield_role(YieldReason::Limits),
                        Some(_) => {}
                        None => self.foreign_351 = Some(now),
                    }
                }
            }
            Role::Candidate => self.role = Role::Listen,
            _ => {}
        }
    }

    /// A pack that still follows a master heard within `WITNESS`.
    fn witness(&self, ctx: &Ctx) -> bool {
        ctx.table.entries.iter().enumerate().any(|(i, e)| {
            let a = super::addr_of(i);
            Some(a) != ctx.addr
                && e.hb.is_some_and(|hb| {
                    hb.role == HbRole::Follower && hb.master != NO_MASTER && Some(hb.master) != ctx.addr
                })
                && e.hb_age(ctx.now).is_some_and(|a| a < self.t.witness)
        })
    }

    /// Online eligible packs with a better rank.
    fn position(&self, ctx: &Ctx) -> u32 {
        ctx.table
            .entries
            .iter()
            .enumerate()
            .filter(|(i, e)| {
                Some(super::addr_of(*i)) != ctx.addr
                    && e.online(ctx.now, &ctx.table.t)
                    && e.hb.is_some_and(|hb| hb.eligible && Rank::of(&hb, ctx.top == Some(super::addr_of(*i))) < ctx.rank)
            })
            .count() as u32
    }

    fn preempt_ok(&self, now: u32) -> bool {
        self.inv.run(now, self.t.inv_gap) >= self.t.preempt && self.master_no_inv_since.is_some_and(|t| age(now, t) >= self.t.preempt)
    }

    fn candidate(&mut self, ctx: &Ctx) {
        if self.role != Role::Candidate {
            self.role = Role::Candidate;
            self.cand_since = ctx.now;
        }
        if age(ctx.now, self.cand_since) >= self.position(ctx) * self.t.stagger {
            self.role = Role::Master;
            self.master_since = ctx.now;
            self.settled = false;
            self.master_at = None;
            self.master_no_inv_since = None;
            self.burst_left = self.t.burst;
            self.next_burst = ctx.now;
            self.became = true;
        }
    }

    /// Drops or latches the times past their use: a timestamp left alone
    /// would look recent again when the clock wraps (49.7 days).
    fn expire(&mut self, now: u32) {
        if self.master_at.is_some_and(|t| age(now, t) >= self.t.master_timeout) {
            self.master_at = None;
            self.master_no_inv_since = None;
        }
        if self.master_no_inv_since.is_some_and(|t| age(now, t) >= self.t.preempt) {
            // Latched at PREEMPT: still "long enough" later.
            self.master_no_inv_since = Some(now.wrapping_sub(self.t.preempt));
        }
        if self.last_351.is_some_and(|t| age(now, t) >= self.t.inv_silent) {
            self.last_351 = None;
        }
        if self.role != Role::Master || self.foreign_351.is_some_and(|t| age(now, t) >= self.t.inv_silent) {
            self.foreign_351 = None;
        }
        if self.inv.last.is_some_and(|t| age(now, t) > self.t.inv_gap) {
            self.inv.last = None;
        }
        if self.inv.last.is_some() && age(now, self.inv.run_start) >= self.t.preempt {
            self.inv.run_start = now.wrapping_sub(self.t.preempt);
        }
        if self.ready_since.is_some_and(|t| age(now, t) >= self.t.elect_listen) {
            self.listened = true;
        }
        if self.role == Role::Master && age(now, self.master_since) >= self.t.settled {
            self.settled = true;
        }
    }

    pub fn tick(&mut self, ctx: &Ctx) -> Role {
        let now = ctx.now;
        self.expire(now);
        self.data_valid = ctx.data_valid;
        if self.role == Role::Master {
            if !ctx.keep_master || !ctx.claiming {
                self.yield_role(YieldReason::Lost);
            }
        }
        if ctx.addr.is_none() || !ctx.can_active {
            self.ready_since = None;
            self.listened = false;
            if self.role != Role::Master {
                self.role = Role::Listen;
            }
            return self.role;
        }
        if self.ready_since.is_none() {
            self.ready_since = Some(now);
        }
        if self.role == Role::Master {
            return self.role;
        }
        let eligible = self.eligible(now);
        let silent = self.last_351.map_or(true, |t| age(now, t) >= self.t.inv_silent);
        if self.master_alive(now) {
            if eligible && self.preempt_ok(now) {
                self.candidate(ctx);
            } else {
                self.role = Role::Follower;
            }
        } else if eligible && silent && !self.witness(ctx) && !ctx.hold {
            self.candidate(ctx);
        } else {
            self.role = Role::Listen;
        }
        self.role
    }

    /// An extra heartbeat is due now (the takeover burst, or another master
    /// to tell).
    pub fn hb_due(&mut self, now: u32) -> bool {
        if self.role == Role::Master && self.burst_left > 0 && reached(now, self.next_burst) {
            self.burst_left -= 1;
            self.next_burst = now.wrapping_add(self.t.burst_gap);
            self.hb_now = false;
            return true;
        }
        core::mem::take(&mut self.hb_now)
    }

    /// Became master at this tick, once.
    pub fn take_became_master(&mut self) -> bool {
        core::mem::take(&mut self.became)
    }

    /// Stopped being master, once.
    pub fn take_yielded(&mut self) -> Option<YieldReason> {
        self.yielded.take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::timing::*;

    const ME: u8 = 2;

    fn hb(role: HbRole, master: u8, rank: u64, inv: bool) -> Heartbeat {
        Heartbeat { role, master, rank_name: rank, inv, eligible: true, ..Heartbeat::default() }
    }

    fn rank(name: u64) -> Rank {
        Rank { no_inv: true, unsynced: false, no_top: true, name }
    }

    struct World {
        e: Election,
        t: BankTable,
        now: u32,
        rank: Rank,
    }

    impl World {
        fn new() -> Self {
            World { e: Election::new(), t: BankTable::new(), now: 0, rank: rank(50) }
        }

        fn tick(&mut self) -> Role {
            self.t.expire(self.now);
            let me_hb = Heartbeat { role: self.e.role().hb(), rank_name: self.rank.name, eligible: true, ..Heartbeat::default() };
            self.t.set_self(self.now, ME, 0, me_hb, &[]);
            let ctx = Ctx {
                now: self.now,
                table: &self.t,
                addr: Some(ME),
                claiming: true,
                can_active: true,
                keep_master: true,
                data_valid: true,
                rank: self.rank,
                top: None,
                hold: false,
            };
            let r = self.e.tick(&ctx);
            let hb = Heartbeat {
                role: self.e.role().hb(),
                inv: !self.rank.no_inv,
                settled: self.e.settled(self.now),
                rank_name: self.rank.name,
                ..Heartbeat::default()
            };
            self.e.set_advertised(&hb);
            r
        }

        /// Ticks every 10 ms until `to`, with `each` run before every tick.
        fn run_until(&mut self, to: u32, mut each: impl FnMut(&mut Self)) {
            while self.now < to {
                each(self);
                self.tick();
                self.now += 10;
            }
        }

        fn hear(&mut self, src: u8, h: Heartbeat) {
            self.t.on_heartbeat(self.now, src, src as u16, &h);
            self.e.on_heartbeat(self.now, src, &h, Some(ME));
        }
    }

    #[test]
    fn alone_it_becomes_master_after_listening() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN, |_| {});
        assert_ne!(w.e.role(), Role::Master);
        w.run_until(ELECT_LISTEN + 20, |_| {});
        assert_eq!(w.e.role(), Role::Master);
        assert!(w.e.take_became_master());
    }

    #[test]
    fn it_follows_a_live_master_and_never_takes_over() {
        let mut w = World::new();
        w.rank = rank(1); // better than the master
        w.run_until(10_000, |w| {
            if w.now % HB_PERIOD == 0 {
                w.hear(5, hb(HbRole::Master, 5, 99, false));
            }
        });
        assert_eq!(w.e.role(), Role::Follower);
        assert_eq!(w.e.master(w.now, Some(ME)), Some(5));
    }

    #[test]
    fn a_lost_master_is_replaced_after_the_timeout() {
        let mut w = World::new();
        w.run_until(2000, |w| {
            if w.now % HB_PERIOD == 0 {
                w.hear(5, hb(HbRole::Master, 5, 99, false));
            }
        });
        let lost = w.now;
        w.run_until(lost + MASTER_TIMEOUT - 200, |_| {});
        assert_eq!(w.e.role(), Role::Follower);
        w.run_until(lost + MASTER_TIMEOUT + 50, |_| {});
        assert_eq!(w.e.role(), Role::Master);
    }

    #[test]
    fn a_better_candidate_goes_first_by_the_stagger() {
        let mut w = World::new();
        w.run_until(2000, |w| {
            if w.now % HB_PERIOD == 0 {
                w.hear(5, hb(HbRole::Master, 5, 99, false));
                w.hear(7, hb(HbRole::Follower, 5, 10, false)); // better than us
            }
        });
        let lost = w.now - HB_PERIOD; // the master's last heartbeat
        // Pack 7 keeps its heartbeats as a candidate (follows nobody).
        let keep7 = |w: &mut World| {
            if w.now % HB_PERIOD == 0 {
                w.hear(7, hb(HbRole::None, NO_MASTER, 10, false));
            }
        };
        w.run_until(lost + MASTER_TIMEOUT + STAGGER - 30, keep7);
        assert_eq!(w.e.role(), Role::Candidate, "waits one stagger for pack 7");
        w.run_until(lost + MASTER_TIMEOUT + STAGGER + 30, keep7);
        assert_eq!(w.e.role(), Role::Master, "pack 7 did not take over");
    }

    #[test]
    fn the_better_candidate_taking_over_first_stops_us() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 100, |w| {
            if w.now % HB_PERIOD == 0 {
                w.hear(7, hb(HbRole::None, NO_MASTER, 10, false));
            }
        });
        assert_eq!(w.e.role(), Role::Candidate, "waits its stagger behind pack 7");
        w.hear(7, hb(HbRole::Master, 7, 10, false));
        w.tick();
        assert_eq!(w.e.role(), Role::Follower);
    }

    #[test]
    fn a_witness_vetoes_the_takeover() {
        let mut w = World::new();
        w.run_until(4000, |w| {
            // We miss the master; pack 7 still follows it.
            if w.now % HB_PERIOD == 0 {
                w.hear(7, hb(HbRole::Follower, 5, 900, false));
            }
        });
        assert_eq!(w.e.role(), Role::Listen);
        // The witness stops naming a master: we take over.
        w.run_until(4400, |w| {
            if w.now % HB_PERIOD == 0 {
                w.hear(7, hb(HbRole::None, NO_MASTER, 900, false));
            }
        });
        assert_eq!(w.e.role(), Role::Master);
    }

    #[test]
    fn a_recent_0x351_vetoes_the_takeover() {
        let mut w = World::new();
        w.run_until(3000, |w| {
            if w.now % 1000 == 0 {
                w.e.on_limits_frame(w.now);
            }
        });
        assert_eq!(w.e.role(), Role::Listen, "a foreign BMS talks to the inverter");
        w.run_until(3000 + INV_SILENT + 20, |_| {});
        assert_eq!(w.e.role(), Role::Master);
    }

    #[test]
    fn two_masters_the_worse_yields_the_better_answers() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        assert_eq!(w.e.role(), Role::Master);
        while w.e.hb_due(w.now) {}
        // A worse master: we stay and send an extra heartbeat.
        w.hear(9, hb(HbRole::Master, 9, 99, false));
        assert_eq!(w.e.role(), Role::Master);
        assert!(w.e.hb_due(w.now));
        // A better master: we yield at once.
        w.hear(3, hb(HbRole::Master, 3, 10, false));
        assert_eq!(w.e.role(), Role::Listen);
        assert_eq!(w.e.take_yielded(), Some(YieldReason::BetterMaster));
        w.tick();
        assert_eq!(w.e.role(), Role::Follower);
    }

    #[test]
    fn a_settled_master_keeps_its_role_against_a_new_better_one() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20 + SETTLED, |_| {});
        assert!(w.e.settled(w.now));
        w.tick();
        // A better NAME that just became master (a lossy pack's mistake).
        w.hear(3, hb(HbRole::Master, 3, 1, false));
        assert_eq!(w.e.role(), Role::Master);
        // A settled better one wins (two halves of a healed split).
        w.hear(3, Heartbeat { settled: true, ..hb(HbRole::Master, 3, 1, false) });
        assert_eq!(w.e.take_yielded(), Some(YieldReason::BetterMaster));
    }

    #[test]
    fn the_inverter_outranks_the_name_between_masters() {
        let mut w = World::new();
        w.rank = Rank { no_inv: false, unsynced: false, no_top: true, name: 99 };
        w.run_until(ELECT_LISTEN + 20, |_| {});
        assert_eq!(w.e.role(), Role::Master);
        w.hear(3, hb(HbRole::Master, 3, 1, false));
        assert_eq!(w.e.role(), Role::Master, "we hear the inverter, it does not");
    }

    #[test]
    fn a_foreign_0x351_makes_a_master_yield() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        // A foreign BMS: its 0x351 every second.
        let t = w.now;
        w.run_until(t + 2500, |w| {
            if (w.now - t) % 1000 == 0 {
                w.e.on_limits_frame(w.now);
            }
        });
        assert_eq!(w.e.take_yielded(), Some(YieldReason::Limits));
    }

    #[test]
    fn one_stray_0x351_does_not() {
        // The last frame of a master that just yielded to us.
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        w.e.on_limits_frame(w.now);
        let t = w.now;
        w.run_until(t + 5000, |_| {});
        assert_eq!(w.e.role(), Role::Master);
        assert_eq!(w.e.take_yielded(), None);
    }

    #[test]
    fn a_0x351_then_the_heartbeat_of_a_worse_master_keeps_us() {
        // Two masters meet after a heal: the 0x351 may arrive first.
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        w.e.on_limits_frame(w.now);
        w.hear(9, hb(HbRole::Master, 9, 99, false));
        let t = w.now;
        w.run_until(t + 2 * FOREIGN_CONFIRM, |_| {});
        assert_eq!(w.e.role(), Role::Master);
    }

    #[test]
    fn a_0x351_from_a_known_worse_master_does_not() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        w.hear(9, hb(HbRole::Master, 9, 99, false));
        w.e.on_limits_frame(w.now);
        assert_eq!(w.e.role(), Role::Master);
    }

    #[test]
    fn a_follower_that_hears_the_inverter_pre_empts_a_deaf_master() {
        let mut w = World::new();
        w.rank = Rank { no_inv: false, unsynced: false, no_top: true, name: 99 };
        w.run_until(PREEMPT + 2000, |w| {
            if w.now % 1000 == 0 {
                w.e.on_keepalive(w.now);
            }
            if w.now % HB_PERIOD == 0 {
                w.hear(5, hb(HbRole::Master, 5, 1, false));
            }
        });
        assert_eq!(w.e.role(), Role::Master);
    }

    #[test]
    fn no_pre_emption_while_the_master_hears_the_inverter() {
        let mut w = World::new();
        w.rank = Rank { no_inv: false, unsynced: false, no_top: true, name: 1 };
        w.run_until(20_000, |w| {
            if w.now % 1000 == 0 {
                w.e.on_keepalive(w.now);
            }
            if w.now % HB_PERIOD == 0 {
                w.hear(5, hb(HbRole::Master, 5, 99, true));
            }
        });
        assert_eq!(w.e.role(), Role::Follower);
    }

    #[test]
    fn a_master_yields_when_can_is_not_error_active() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        let ctx = Ctx { now: w.now, table: &w.t, addr: Some(ME), claiming: true, can_active: false, keep_master: false, data_valid: true, rank: w.rank, top: None, hold: false };
        assert_eq!(w.e.tick(&ctx), Role::Listen);
        assert_eq!(w.e.take_yielded(), Some(YieldReason::Lost));
    }

    #[test]
    fn a_master_keeps_its_role_while_it_re_claims_its_address() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        let ctx = Ctx { now: w.now, table: &w.t, addr: None, claiming: true, can_active: true, keep_master: true, data_valid: true, rank: w.rank, top: None, hold: false };
        assert_eq!(w.e.tick(&ctx), Role::Master);
    }

    #[test]
    fn the_burst_is_three_heartbeats() {
        let mut w = World::new();
        w.run_until(ELECT_LISTEN + 20, |_| {});
        let mut n = 0;
        for dt in (0..300).step_by(10) {
            n += w.e.hb_due(w.now + dt) as u32;
        }
        assert_eq!(n, BURST as u32);
    }

    #[test]
    fn nothing_comes_back_when_the_clock_wraps() {
        // A follower whose master and inverter went away, ticking on for
        // 2^32 ms: at the wrap no old time may look recent.
        let mut w = World::new();
        w.rank = Rank { no_inv: false, unsynced: false, no_top: true, name: 1 };
        w.run_until(10_000, |w| {
            if w.now % 1000 == 0 {
                w.e.on_keepalive(w.now);
                w.e.on_limits_frame(w.now);
            }
            if w.now % HB_PERIOD == 0 {
                w.hear(5, hb(HbRole::Master, 5, 99, true));
            }
        });
        assert_eq!(w.e.role(), Role::Follower);
        // Silence; the node keeps ticking (a tick now and then is enough)
        // past the wrap, to where the old times would look 0.5 s old.
        let t0 = w.now;
        w.tick();
        for k in 1..=2000u32 {
            w.now = t0.wrapping_add(k.wrapping_mul(2_147_483));
            w.tick();
        }
        w.now = t0.wrapping_add(500);
        w.tick();
        assert!(!w.e.inv_stable(w.now));
        assert_eq!(w.e.master(w.now, Some(ME)), Some(ME), "it took over long ago, alone");
        assert!(w.e.settled(w.now));
        assert!(w.e.eligible(w.now));
    }

    #[test]
    fn inv_needs_a_stable_run() {
        let mut e = Election::new();
        for t in (0..INV_STABLE).step_by(1000) {
            e.on_keepalive(t);
        }
        assert!(!e.inv_stable(INV_STABLE - 1));
        e.on_keepalive(INV_STABLE);
        assert!(e.inv_stable(INV_STABLE));
        // A gap restarts the run.
        e.on_keepalive(INV_STABLE + INV_GAP + 1);
        assert!(!e.inv_stable(INV_STABLE + INV_GAP + 1));
        assert!(e.inv_heard(INV_STABLE + INV_GAP + 1));
    }
}

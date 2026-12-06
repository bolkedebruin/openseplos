//! One pack in the bank: the address claim, the election, the table, the
//! aggregation and the replica behind two calls, so the firmware and the
//! simulator drive it the same way:
//!
//! - `on_frame(now, &frame)` for every received CAN frame (the private
//!   range, 0x305, 0x307 and 0x351);
//! - `tick(now, &inputs) -> Outputs` every 10-50 ms: the frames to send, the
//!   role, the address, the bank values, and events to act on.
//!
//! The firmware's CAN task in bank mode (`comms::can::bank_task`) sends the
//! inverter frames while `role == Master`, starting its cycle with 0x35A
//! and 0x351, and aborts them as soon as the role ends: a master yields
//! inside `on_frame`, so the task checks `role()` after every call. It
//! aborts the queued private frames on `abort_tx` and drops private frames
//! older than their period.

use super::aggregate::{aggregate, BankValues};
use super::claim::{AddressClaim, ClaimState};
use super::election::{self, Election, Rank, Role, YieldReason};
use super::frame::{inverter, Frame, FrameBuf, Kind, PrivId};
use super::name::{claim_aux, ident, ident_of, rank_bits, Name};
use super::chain::ChainInfo;
use super::status::{Heartbeat, Page, PageData, PackStatus, SysPage, ROTATION};
use super::sysconfig::{self, decode_ack, decode_req, decode_write, PackBlock, Replaced, Replica, SystemBlock, WriteResult};
use super::table::BankTable;
use super::{age, reached, Timing};

/// What the pack kept from its last run.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Persisted {
    pub address: Option<u8>,
    pub block: Option<SystemBlock>,
}

/// The link's state, as a CAN controller's fault confinement (bxCAN ESR):
/// error-active, error-passive (not eligible; a master keeps its role),
/// bus-off (silent, a master yields; after it the address is claimed
/// again). An RS485 link derives
/// it from its own error counter (`link::rs485`), and has one more.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LinkState {
    Active,
    Passive,
    BusOff,
    /// RS485 only: our frames have found no turn for a while (the bus
    /// jammed: noise, a pack stuck sending). Not eligible, so nobody takes
    /// over a master it cannot hear; a master keeps its role (its inverter
    /// frames go out on its own CAN2, from its table as it ages).
    Blocked,
}

/// The CAN link's name for [`LinkState`].
pub type CanState = LinkState;

/// The node's input at a tick.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Inputs {
    pub status: PackStatus,
    /// The pack's measurements are valid (not at boot, no AFE fault).
    pub data_valid: bool,
    /// The bank link's state.
    pub link: LinkState,
    /// A settings write (field, value) from Modbus or BLE.
    pub write: Option<(u8, u16)>,
    /// Where this pack sits in the chain (`bank::chain::info()`; `OFF`
    /// without a driver): hints only (`DESIGN.md`, "The chain position").
    pub chain: ChainInfo,
}

/// The SYSTEM page's chain bit 3 (unused by `ChainInfo`): the sender is the
/// top of a chain its own [`ChainCheck`] finds consistent, the candidates'
/// TOP (`DESIGN.md`, "The chain position").
pub const CHAIN_LEAD: u32 = 1 << 3;

/// The chain over the online packs (`DESIGN.md`, "The chain position").
/// Only `Consistent` lets the positions count: the top ranks before the
/// other candidates.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ChainCheck {
    /// No pack is in a chain (all `Off` or `Alone`): nothing to check.
    None,
    /// One top, every pack Ready with a count equal to the online packs
    /// and a distinct position 1..n.
    Consistent { top: u8, count: u8 },
    /// A pack's SYSTEM page not heard yet.
    Unknown,
    /// A pack in no chain, or not Ready (settling, silent, lost above, a
    /// conflict): a cable or a pack off the chain.
    NotReady { addr: u8 },
    /// Not exactly one top: a chain cut at boot (two), or none.
    Tops { n: u8 },
    /// A count other than the online packs: a pack in the chain is not on
    /// the bank link (above), or a cut or an unpowered pack (below).
    Count { count: u8, online: u8 },
    /// Positions repeated or beyond the count, or flags that do not fit
    /// the position (1: the top, below and nothing above; n: above and
    /// nothing below; between: both).
    Positions,
}

/// A consistent check that failed counts again only after this long
/// unchanged, and a check is logged only once it held this long
/// (bank-chain: a pack's own chain is up to HOLD, 2.5 s, stale after a
/// change, a SYSTEM page up to 2 s old; settling is no fault).
pub const CHAIN_HOLD_MS: u32 = 5000;

/// A chained pack's first takeover waits for the top's LEAD at most this
/// many heartbeat periods after its claim (4.4 s at 200 ms). The LEAD
/// normally comes within about 3 periods (the top needs every pack's
/// SYSTEM page, then one heartbeat of its own); the rest covers lost
/// pages until the rotation's next SYSTEM page (bank_sim's receivers lose
/// up to 30 %: a 1 s cap left the wrong first master in 34 of 1000 cold
/// starts without an inverter, 12 periods in 2 of 4000, 22 in none).
pub const CHAIN_LEAD_WAIT_PERIODS: u32 = 22;

/// The same while our chain's packs are not all online yet (their first
/// heartbeats a turn or two late at a cold start): shorter, so a bank
/// whose packs start seconds apart is not held past the no-master bound.
pub const CHAIN_JOIN_WAIT_PERIODS: u32 = 6;

/// A change of a pack's chain goes out in its SYSTEM page with this many
/// more heartbeats after the first (an RS485 page waits one period for its
/// turn, and a missed turn loses it).
pub const CHAIN_PAGE_REPEATS: u8 = 2;

/// On CAN a pack sends its CLAIM again every this many heartbeats (5 s
/// at 200 ms) in place of a status page other than LIMITS: a pack counts
/// in the bank's n only once its claim was heard (`table::Entry::claimed`),
/// and a pack that started after the others' claims hears them this way.
/// Not on RS485: a claim there waits 0-2 rounds for its turn and would
/// hold the heartbeat back; its heartbeat is its claim
/// (`Timing::hb_is_claim`).
pub const CLAIM_REFRESH_PERIODS: u8 = 25;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Event {
    /// Claimed this address: persist it.
    Address(u8),
    /// No address is free.
    CannotClaim,
    /// The system block changed: persist and apply it.
    Block(SystemBlock),
    Write(WriteResult),
    ConfigReplaced(Replaced),
    /// Another pack has our NAME.
    DuplicateName,
    BecameMaster,
    Yielded(YieldReason),
    /// The chain check over the online packs changed and held
    /// [`CHAIN_HOLD_MS`] (log it once).
    Chain(ChainCheck),
}

#[derive(Clone, Copy, Debug)]
pub struct Events {
    ev: [Option<Event>; 8],
    len: usize,
}

impl Events {
    fn push(&mut self, e: Event) {
        if self.len < self.ev.len() {
            self.ev[self.len] = Some(e);
            self.len += 1;
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = Event> + '_ {
        self.ev[..self.len].iter().flatten().copied()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Outputs {
    pub frames: FrameBuf,
    pub role: Role,
    pub address: Option<u8>,
    pub bank: BankValues,
    /// Abort the queued private frames (our address changed).
    pub abort_tx: bool,
    pub events: Events,
}

#[derive(Clone, Debug)]
pub struct Node {
    t: Timing,
    name: Name,
    /// NAME bits 0..12 (`name::ident`): the tag and the aux bits.
    ident: u16,
    rank_name: u64,
    claim: AddressClaim,
    election: Election,
    replica: Replica,
    table: BankTable,
    pack: PackBlock,
    next_hb: u32,
    /// The master's next heartbeat between the periodic ones.
    next_master_hb: u32,
    page: usize,
    link_prev: LinkState,
    busoff_since: u32,
    duplicate: bool,
    /// Another pack with our NAME was heard (latched out after the grace):
    /// our LIMITS page says CCL 0 meanwhile, so the bank stops charging.
    dup_at: Option<u32>,
    was_cannot: bool,
    /// Heartbeats since our last claim (the refresh).
    since_claim: u8,
    /// The chain as given last, as sent last in a SYSTEM page, and the
    /// check over the online packs.
    chain: ChainInfo,
    chain_sent: u32,
    /// The SYSTEM page again at the next heartbeats (a change).
    chain_again: u8,
    chain_check: ChainCheck,
    /// When `chain_check` last changed, and whether it held
    /// [`CHAIN_HOLD_MS`] since (latched: no time looks recent again when
    /// the clock wraps).
    chain_since: u32,
    chain_held: bool,
    /// A consistent check in use failed since our start: the next one
    /// counts only once it held (off fast, on slow).
    chain_dropped: bool,
    /// The check last logged.
    chain_logged: ChainCheck,
    /// The first takeover's hold for the top's LEAD
    /// ([`takeover_hold`](Self::takeover_hold)): from our first claim, and
    /// over (latched: its longest wait past, or a master heard or ours).
    lead_wait_from: Option<u32>,
    lead_wait_over: bool,
}

impl Node {
    /// On CAN (`Timing::CAN`). `seed` differs between boots (the RTC, ADC
    /// noise): write ids start there.
    pub fn new(now: u32, name: Name, persisted: Persisted, pack: PackBlock, seed: u32) -> Self {
        Self::with_timing(now, name, persisted, pack, seed, Timing::CAN)
    }

    /// On a link with this timing (`link::rs485::Params::timing`).
    pub fn with_timing(now: u32, name: Name, persisted: Persisted, pack: PackBlock, seed: u32, t: Timing) -> Self {
        Node {
            t,
            name,
            ident: ident(name),
            rank_name: rank_bits(name),
            claim: AddressClaim::with_timing(now, name, persisted.address, t),
            election: Election::with_timing(t),
            replica: Replica::new(name, persisted.block, seed),
            table: BankTable::with_timing(t),
            pack,
            next_hb: now,
            next_master_hb: now,
            page: 0,
            since_claim: 0,
            link_prev: LinkState::Active,
            busoff_since: now,
            duplicate: false,
            dup_at: None,
            was_cannot: false,
            chain: ChainInfo::OFF,
            chain_sent: 0,
            chain_again: 0,
            chain_check: ChainCheck::None,
            chain_since: now,
            chain_held: false,
            chain_dropped: false,
            chain_logged: ChainCheck::None,
            lead_wait_from: None,
            lead_wait_over: false,
        }
    }

    /// The chain check over the online packs (ours included), as computed
    /// this tick.
    pub fn chain_check(&self) -> ChainCheck {
        self.chain_check
    }

    /// The consistent chain in use, `(top, count)`: the check
    /// `Consistent`, at once the first time since our start, and only once
    /// it held [`CHAIN_HOLD_MS`] after one in use failed.
    pub fn chain_consistent(&self) -> Option<(u8, u8)> {
        match self.chain_check {
            ChainCheck::Consistent { top, count } if !self.chain_dropped || self.chain_held => Some((top, count)),
            _ => None,
        }
    }

    /// Our chain for the SYSTEM page: `ChainInfo::to_bits`, and
    /// [`CHAIN_LEAD`] while the consistent chain in use has us its top.
    fn chain_bits(&self) -> u32 {
        let lead = self.chain_consistent().is_some_and(|(top, _)| Some(top) == self.claim.address());
        self.chain.to_bits() & 0xFF_FFFF | if lead { CHAIN_LEAD } else { 0 }
    }

    /// The candidates' TOP: the one online pack (ours included) whose
    /// SYSTEM page says [`CHAIN_LEAD`]. Each judges itself, and every pack
    /// ranks by the same flag (judged by each, the tables' differences
    /// while packs come and go put several candidates first).
    fn chain_top(&self, now: u32) -> Option<u8> {
        let mut top = None;
        for (a, e) in self.table.online(now) {
            if e.sys.is_some_and(|s| s.chain & CHAIN_LEAD != 0) {
                if top.is_some() {
                    return None;
                }
                top = Some(a);
            }
        }
        top
    }

    /// A chained pack (a pack above or below) that has heard no master yet
    /// and does not hear the inverter holds its first takeover while the
    /// top's LEAD may still come: its own check `Consistent` with no LEAD
    /// heard, or `Unknown` (a SYSTEM page not heard yet) with every pack
    /// of its chain online, at most [`CHAIN_LEAD_WAIT_PERIODS`] after its
    /// claim; `Unknown` or counting more chain packs than are online (not
    /// all heard yet) at most [`CHAIN_JOIN_WAIT_PERIODS`]. At a cold start of a
    /// whole bank the election would otherwise come about half a second
    /// before the top's LEAD (emulator, 8 packs at 115200, no inverter).
    /// Never without a chain; never a pack with INV (it ranks first
    /// anyway), never a pre-emption.
    fn takeover_hold(&mut self, now: u32) -> bool {
        if self.lead_wait_over || !(self.chain.above || self.chain.below) || self.election.inv_stable(now) {
            return false;
        }
        let Some(from) = self.lead_wait_from else { return false };
        let waited = age(now, from);
        if waited >= CHAIN_LEAD_WAIT_PERIODS * self.t.hb_period {
            self.lead_wait_over = true;
            return false;
        }
        let all_in = self.chain.count.is_some_and(|c| self.table.online(now).count() == c as usize);
        let joining = waited < CHAIN_JOIN_WAIT_PERIODS * self.t.hb_period;
        match self.chain_check {
            // A SYSTEM page still to come.
            ChainCheck::Unknown => all_in || joining,
            // Our chain's packs not all heard yet.
            ChainCheck::Count { count, online } => count > online && joining,
            ChainCheck::Consistent { .. } => self.chain_top(now).is_none(),
            _ => false,
        }
    }

    #[inline(never)]
    fn check_chain(&self, now: u32) -> ChainCheck {
        use super::chain::Status;
        let online = || self.table.online(now);
        let n = online().count() as u8;
        let infos = || online().map(|(a, e)| (a, e.sys.map(|s| s.chain())));
        if infos().all(|(_, c)| c.is_some_and(|c| matches!(c.status, Status::Off | Status::Alone))) {
            return ChainCheck::None;
        }
        let mut tops = 0u8;
        let mut top = 0u8;
        let mut seen = 0u32;
        let mut count = None;
        for (a, c) in infos() {
            let Some(c) = c else { return ChainCheck::Unknown };
            let (Status::Ready, Some(p), Some(k)) = (c.status, c.position, c.count) else {
                return ChainCheck::NotReady { addr: a };
            };
            if k != n {
                return ChainCheck::Count { count: k, online: n };
            }
            count = Some(k);
            if c.top {
                tops += 1;
                top = a;
            }
            // The flags fit the position (bank-chain): the top first, a
            // pack above all but the top, below all but the last.
            let fits = c.top == (p == 1) && c.above == (p > 1) && c.below == (p < n);
            if p == 0 || p > n || seen & 1 << p != 0 || !fits {
                return ChainCheck::Positions;
            }
            seen |= 1 << p;
        }
        match (tops, count) {
            (1, Some(k)) => ChainCheck::Consistent { top, count: k },
            _ => ChainCheck::Tops { n: tops },
        }
    }

    pub fn name(&self) -> Name {
        self.name
    }

    pub fn role(&self) -> Role {
        self.election.role()
    }

    pub fn address(&self) -> Option<u8> {
        self.claim.address()
    }

    pub fn claim_state(&self) -> ClaimState {
        self.claim.state()
    }

    pub fn table(&self) -> &BankTable {
        &self.table
    }

    pub fn block(&self) -> &SystemBlock {
        self.replica.block()
    }

    /// The pack block: read only, never sent.
    pub fn pack_block(&self) -> &PackBlock {
        &self.pack
    }

    /// The live master's address (ours when master).
    pub fn master(&self, now: u32) -> Option<u8> {
        self.election.master(now, self.claim.address())
    }

    pub fn eligible(&self, now: u32) -> bool {
        self.election.eligible(now)
    }

    pub fn inv(&self, now: u32) -> bool {
        self.election.inv_stable(now)
    }

    /// 0x305/0x307 heard within `inv_gap` (on this pack's own CAN2: with an
    /// RS485 link, only the pack wired to the inverter).
    pub fn inv_heard(&self, now: u32) -> bool {
        self.election.inv_heard(now)
    }

    pub fn timing(&self) -> &Timing {
        &self.t
    }

    /// This start was a power-on (RCC_CSR PORRSTF): the first claim puts
    /// the chain position before the persisted address
    /// ([`AddressClaim::after_power_on`]).
    pub fn after_power_on(&mut self) {
        self.claim.after_power_on();
    }

    /// The link was paused (an update) and talks again. The packs resume a
    /// frame or two apart (each when it hears the updated pack, or its
    /// hold runs out): the master and every pack online get a whole
    /// timeout to be heard again, so nobody takes over from a master that
    /// resumes a moment later. A pack still in its address listen (it
    /// started during the pause) listens a whole listen more, so it hears
    /// every pack before it claims and joins like any new pack, taking no
    /// address a silent pack held.
    pub fn on_link_resumed(&mut self, now: u32) {
        self.claim.listen_again(now);
        self.election.resumed(now);
        self.table.resumed(now);
    }

    /// The pack at `addr` left on purpose (an update or a reset went to it,
    /// `comms::modbus::bus`): it stops counting at once, as a pack whose
    /// heartbeat timed out; the others only paused.
    pub fn on_pack_left(&mut self, addr: u8) {
        self.table.forget(addr);
    }

    /// The link saw its own frames collide again and again where only this
    /// address may send (an RS485 slot): another holder of the address,
    /// whose frames it cannot decode. As a frame from our own address on
    /// CAN: our claim goes out again (rate limited) and the NAMEs decide.
    pub fn on_link_conflict(&mut self, now: u32) {
        if let Some(a) = self.claim.address() {
            self.claim.on_frame(now, a);
        }
    }

    /// The link saw one of our frames collide (an RS485 echo that differed):
    /// a claim of ours nobody may have heard is not settled by its wait
    /// (on CAN, two claims for one address arbitrate and both are heard).
    pub fn on_link_collision(&mut self, now: u32) {
        self.claim.on_collision(now);
    }

    pub fn unsynced(&self) -> bool {
        self.replica.unsynced(self.role() == Role::Master)
    }

    /// A block of this pack's was replaced (the heartbeat's CONFIG_FLAG).
    pub fn config_flag(&self) -> bool {
        self.replica.flag()
    }

    pub fn on_frame(&mut self, now: u32, f: &Frame) {
        if !f.ext {
            match f.id as u16 {
                inverter::KEEPALIVE | inverter::VIC => self.election.on_keepalive(now),
                inverter::LIMITS => self.election.on_limits_frame(now),
                _ => {}
            }
            return;
        }
        let Some(id) = PrivId::decode(f) else { return };
        if id.kind == Kind::Claim {
            let name = u64::from_le_bytes(f.data);
            if name != self.name {
                self.table.on_claim(now, id.src, ident(name), rank_bits(name));
            }
            self.claim.on_claim(now, id.src, name);
            return;
        }
        self.claim.on_frame(now, id.src);
        if self.t.hb_is_claim && id.kind == Kind::Heartbeat && self.claim.claiming() == Some(id.src) {
            // Its heartbeat has its whole NAME: as its claim.
            let hb = Heartbeat::decode(&f.data);
            let other = hb.rank_name << 16 | (id.aux as u64) << 8 | id.tag as u64;
            if other != self.name {
                self.claim.on_claim(now, id.src, other);
            }
        }
        let my = self.claim.address();
        if Some(id.src) == my {
            return; // another holder of our address: the claim settles it
        }
        let is_master = self.election.role() == Role::Master;
        match id.kind {
            Kind::Heartbeat => {
                let hb = Heartbeat::decode(&f.data);
                if hb.rank_name == self.rank_name {
                    self.duplicate = true;
                    return;
                }
                self.table.on_heartbeat(now, id.src, ident_of(id.tag, id.aux), &hb);
                self.election.on_heartbeat(now, id.src, &hb, my);
            }
            Kind::Status => {
                let Some(page) = Page::from_u8(id.aux & 7) else { return };
                let pd = PageData::decode(page, &f.data);
                self.table.on_page(now, id.src, ident_of(id.tag, id.aux >> 3), &pd);
                if let PageData::Config(c) = pd {
                    if self.master(now) == Some(id.src) {
                        self.replica.on_master_cfg(id.src, c);
                    }
                }
            }
            Kind::Block => {
                let master = self.master(now);
                self.replica.on_block_frame(id.src, ident_of(id.tag, id.aux >> 3), id.aux & 7, &f.data, master, is_master);
            }
            Kind::BlockReq if my.is_some() && Some(id.aux) == my => self.replica.on_block_req(is_master, decode_req(&f.data)),
            Kind::Write if my.is_some() && Some(id.aux) == my => {
                // Only from a pack of the bank: online, its claim of the
                // address heard, its identity (red team: any source
                // address 1-16 was taken, unknown or silent).
                let t = self.t;
                let known = self.table.entry(id.src).is_some_and(|e| e.claimed && e.online(now, &t) && e.ident as u8 == id.tag);
                if known {
                    let (req, field, value) = decode_write(&f.data);
                    self.replica.on_write(id.src, id.tag, req, field, value, is_master);
                }
            }
            Kind::Ack if my.is_some() && Some(id.aux) == my => {
                let (req, ok, epoch) = decode_ack(&f.data);
                self.replica.on_ack(req, ok, epoch);
            }
            _ => {}
        }
    }

    fn heartbeat(&self, now: u32, role: Role, s: &PackStatus) -> Heartbeat {
        let addr = self.claim.address();
        Heartbeat {
            role: role.hb(),
            inv: self.election.inv_stable(now),
            eligible: self.election.eligible_flag(),
            charge_on: s.charge_on,
            discharge_on: s.discharge_on,
            unsynced: self.replica.unsynced(role == Role::Master),
            config_flag: self.replica.flag(),
            settled: self.election.settled(now),
            master: self.election.master_field(now, addr),
            rank_name: self.rank_name,
        }
    }

    fn rank(&self, now: u32, role: Role) -> Rank {
        let top = self.chain_top(now);
        Rank {
            no_inv: !self.election.inv_stable(now),
            unsynced: self.replica.unsynced(role == Role::Master),
            no_top: top.is_none() || top != self.claim.address(),
            name: self.rank_name,
        }
    }

    fn pages(&self, s: &PackStatus, valid: bool) -> ([PageData; 6], usize) {
        let b = self.replica.block();
        let all = [
            PageData::Config(b.id()),
            PageData::System(SysPage { chain: self.chain_bits(), ..b.sys() }),
            PageData::Limits(s.limits()),
            PageData::Meas(s.meas()),
            PageData::Cells(s.cells()),
            PageData::Temps(s.temps()),
        ];
        (all, if valid { 6 } else { 2 })
    }

    pub fn tick(&mut self, now: u32, inputs: &Inputs) -> Outputs {
        let mut out = Outputs {
            frames: FrameBuf::new(),
            role: Role::Listen,
            address: None,
            bank: BankValues::default(),
            abort_tx: false,
            events: Events { ev: [None; 8], len: 0 },
        };
        // The link: after a bus-off, re-claim at once if it was short.
        if inputs.link == LinkState::BusOff && self.link_prev != LinkState::BusOff {
            self.busoff_since = now;
        }
        if inputs.link != LinkState::BusOff && self.link_prev == LinkState::BusOff {
            if age(now, self.busoff_since) < self.t.addr_stale {
                self.claim.reclaim(now);
            } else {
                self.claim.relisten(now);
            }
        }
        self.link_prev = inputs.link;
        if let Some((f, v)) = inputs.write {
            self.replica.start_write(now, f, v);
        }

        // Address.
        if inputs.link != LinkState::BusOff {
            self.claim.tick(now, &mut out.frames);
        }
        if self.claim.take_lost() {
            out.abort_tx = true;
            self.table.drop_self();
        }
        if let Some(a) = self.claim.take_claimed() {
            if self.lead_wait_from.is_none() {
                self.lead_wait_from = Some(now);
            }
            out.events.push(Event::Address(a));
            self.next_hb = now;
            self.page = 0;
            self.since_claim = 0;
        }
        let cannot = matches!(self.claim.state(), ClaimState::CannotClaim { .. });
        if cannot && !self.was_cannot {
            out.events.push(Event::CannotClaim);
        }
        self.was_cannot = cannot;
        // Another pack with our NAME (the same UID and serial): the packs
        // cannot tell the two apart, their pages mix in every table. Both
        // say CCL 0 in their LIMITS pages while it lasts, so the bank stops
        // charging whoever is master (red team: they and third packs only
        // dropped each other's heartbeats). Logged once per detection.
        if self.dup_at.is_some_and(|d| age(now, d) >= self.t.grace) {
            self.dup_at = None;
        }
        if self.claim.take_duplicate() || core::mem::take(&mut self.duplicate) {
            if self.dup_at.is_none() {
                out.events.push(Event::DuplicateName);
            }
            self.dup_at = Some(now);
        }
        // Two other packs with one NAME (their entries flap between two
        // addresses): the same, without the event (not our NAME).
        if self.table.take_duplicate() {
            self.dup_at = Some(now);
        }
        // (Its charge path open too: two packs with one NAME on one
        // address are one table entry, and the heartbeat of the one with
        // its charge FET off must not hide the other's.)
        let dup = self.dup_at.is_some();
        let status = PackStatus { ccl_da: if dup { 0 } else { inputs.status.ccl_da }, charge_on: inputs.status.charge_on || dup, ..inputs.status };
        let inputs = &Inputs { status, ..*inputs };
        let addr = self.claim.address();

        // The chain: the preferred address while Ready, a wait while a
        // chained pack's position settles.
        self.chain = inputs.chain;
        {
            use super::chain::Status;
            let c = inputs.chain;
            let pos = if c.status == Status::Ready { c.position } else { None };
            self.claim.set_chain(pos, (c.above || c.below) && c.status == Status::Settling);
        }

        // Our own entry, then the election on the table.
        self.table.expire(now);
        let role0 = self.election.role();
        let (pages, n) = self.pages(&inputs.status, inputs.data_valid);
        if let Some(a) = addr {
            let hb = self.heartbeat(now, role0, &inputs.status);
            self.table.set_self(now, a, self.ident, hb, &pages[..n]);
        }
        let hold = self.takeover_hold(now);
        let ctx = election::Ctx {
            now,
            table: &self.table,
            addr,
            claiming: matches!(self.claim.state(), ClaimState::Claiming { .. } | ClaimState::Claimed { .. }),
            can_active: inputs.link == LinkState::Active,
            // Error-passive too: a node whose own frames keep failing goes
            // bus-off within a few frames (TEC + 8 each, retried at once);
            // passive and not bus-off, its frames get through. Red team: a
            // noisy node drove every pack error-passive, the master yielded
            // and nobody was eligible to take over: the GX lost the battery.
            keep_master: matches!(inputs.link, LinkState::Active | LinkState::Passive | LinkState::Blocked),
            data_valid: inputs.data_valid,
            rank: self.rank(now, role0),
            top: self.chain_top(now),
            hold,
        };
        let role = self.election.tick(&ctx);
        if self.election.master(now, addr).is_some() {
            self.lead_wait_over = true;
        }
        let became = self.election.take_became_master();
        if became {
            out.events.push(Event::BecameMaster);
        }
        if let Some(why) = self.election.take_yielded() {
            out.events.push(Event::Yielded(why));
        }

        // Configuration.
        let master = self.election.master(now, addr);
        let rctx = sysconfig::Ctx { now, is_master: role == Role::Master, became_master: became, addr, ident: self.ident, master, table: &self.table };
        self.replica.tick(&rctx, &mut out.frames);
        if self.replica.take_changed() {
            out.events.push(Event::Block(*self.replica.block()));
        }
        if let Some(r) = self.replica.take_replaced() {
            out.events.push(Event::ConfigReplaced(r));
        }
        if let Some(r) = self.replica.take_result() {
            out.events.push(Event::Write(r));
        }
        if self.replica.take_busy() {
            out.events.push(Event::Write(WriteResult::Busy));
        }

        // Heartbeat (and the next page), extra heartbeats.
        if let (Some(a), true) = (addr, inputs.link != LinkState::BusOff) {
            let periodic = reached(now, self.next_hb);
            let extra = self.election.hb_due(now);
            // A master (or candidate) whose heartbeat period is shorter
            // than the others' (RS485 at 19200) sends one in between too.
            let fast = matches!(role, Role::Master | Role::Candidate) && self.t.master_hb < self.t.hb_period && reached(now, self.next_master_hb);
            if periodic || extra || fast {
                self.next_master_hb = now.wrapping_add(self.t.master_hb);
                let hb = self.heartbeat(now, role, &inputs.status);
                let aux = claim_aux(self.name);
                out.frames.push(PrivId { kind: Kind::Heartbeat, aux, tag: self.ident as u8, src: a }.frame(hb.encode()));
                self.election.set_advertised(&hb);
            }
            if periodic {
                // A change of our chain goes out at once and with the
                // next `CHAIN_PAGE_REPEATS` heartbeats (the SYSTEM page
                // comes every 10 periods otherwise): an RS485 page waits
                // one period for its turn, and a missed turn loses it (a
                // cold start's LEAD needs every pack's).
                let chain = self.chain_bits();
                self.since_claim = self.since_claim.saturating_add(1);
                // Our claim again, in place of a page other than LIMITS
                // (CAN; on RS485 the heartbeat is the claim).
                let refresh = !self.t.hb_is_claim && self.since_claim >= CLAIM_REFRESH_PERIODS && ROTATION[self.page] != Page::Limits && chain == self.chain_sent && self.chain_again == 0;
                let page = if refresh {
                    if let Some(f) = self.claim.refresh_frame() {
                        out.frames.push(f);
                    }
                    self.since_claim = 0;
                    None
                } else if chain != self.chain_sent {
                    self.chain_again = CHAIN_PAGE_REPEATS;
                    Some(Page::System)
                } else if self.chain_again > 0 {
                    self.chain_again -= 1;
                    Some(Page::System)
                } else {
                    let p = ROTATION[self.page];
                    self.page = (self.page + 1) % ROTATION.len();
                    Some(p)
                };
                if page == Some(Page::System) {
                    self.chain_sent = chain;
                }
                if let Some(pd) = page.and_then(|page| pages[..n].iter().find(|p| p.page() == page)) {
                    let aux = pd.page() as u8 | ((self.ident >> 8) as u8) << 3;
                    out.frames.push(PrivId { kind: Kind::Status, aux, tag: self.ident as u8, src: a }.frame(pd.encode()));
                }
                self.next_hb = self.next_hb.wrapping_add(self.t.hb_period);
                if reached(now, self.next_hb) {
                    // Fell behind (a long tick gap): resynchronise.
                    self.next_hb = now.wrapping_add(self.t.hb_period);
                }
            }
        }

        // The chain check over the online packs, for the next tick's
        // rank; a change is logged once it held.
        let check = self.check_chain(now);
        if check != self.chain_check {
            self.chain_dropped |= self.chain_consistent().is_some();
            self.chain_check = check;
            self.chain_since = now;
            self.chain_held = false;
        }
        if !self.chain_held && age(now, self.chain_since) >= CHAIN_HOLD_MS {
            self.chain_held = true;
        }
        if self.chain_held && check != self.chain_logged {
            self.chain_logged = check;
            out.events.push(Event::Chain(check));
        }

        out.role = role;
        out.address = addr;
        // n at most our chain's count while it is Ready (the wires: no
        // frame can raise it).
        let mut caps = self.replica.block().caps();
        if self.chain.status == super::chain::Status::Ready {
            caps.max_packs = self.chain.count.unwrap_or(0);
        }
        out.bank = aggregate(&self.table, now, caps);
        if self.dup_at.is_some() {
            out.bank.duplicate = true;
            out.bank.ccl_da = 0;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::sysconfig::field;
    use crate::bank::timing::{MASTER_TIMEOUT, PACK_TIMEOUT};
    use super::ChainCheck;
    use std::vec::Vec;

    fn status(ccl: u16) -> PackStatus {
        PackStatus {
            cvl_10mv: 5600,
            ccl_da: ccl,
            dcl_da: 1000,
            voltage_10mv: 5300,
            soc_permille: 500,
            soh_permille: 1000,
            capacity_dah: 2000,
            charge_on: true,
            discharge_on: true,
            ..PackStatus::default()
        }
    }

    /// An ideal bus: every frame reaches every other powered node at once.
    struct Bank {
        nodes: Vec<Option<Node>>,
        ccl: Vec<u16>,
        deaf: Vec<bool>,
        now: u32,
        inverter: bool,
        out: Vec<Option<Outputs>>,
        events: Vec<(usize, Event)>,
        /// Each pack's chain (`OFF`: no driver).
        chain: Vec<ChainInfo>,
        /// Frames lost: (from, to, frame, now) -> lost.
        lose: Option<fn(usize, usize, &Frame, u32) -> bool>,
    }

    impl Bank {
        fn new(names: &[u64], persisted: &[Persisted]) -> Bank {
            let nodes = names.iter().zip(persisted).map(|(n, p)| Some(Node::new(0, *n, *p, PackBlock::default(), 0))).collect();
            Bank {
                nodes,
                ccl: names.iter().map(|_| 1000).collect(),
                deaf: names.iter().map(|_| false).collect(),
                now: 0,
                inverter: true,
                out: names.iter().map(|_| None).collect(),
                events: Vec::new(),
                chain: names.iter().map(|_| ChainInfo::OFF).collect(),
                lose: None,
            }
        }

        fn fresh(n: usize) -> Bank {
            let names: Vec<u64> = (0..n as u64).map(|i| 0x1000_0000_0000 * (i + 1) + i).collect();
            Bank::new(&names, &vec![Persisted::default(); n])
        }

        fn step(&mut self, writes: &[(usize, u8, u16)]) {
            let now = self.now;
            let mut sent: Vec<(usize, Frame)> = Vec::new();
            for i in 0..self.nodes.len() {
                let Some(n) = self.nodes[i].as_mut() else { continue };
                let write = writes.iter().find(|w| w.0 == i).map(|w| (w.1, w.2));
                let inputs = Inputs { status: status(self.ccl[i]), data_valid: true, link: LinkState::Active, write, chain: self.chain[i] };
                let o = n.tick(now, &inputs);
                for f in o.frames.as_slice() {
                    sent.push((i, *f));
                }
                // The CAN task's 0x351, once a second.
                if o.role == Role::Master && now % 1000 == 500 {
                    sent.push((i, Frame::std(inverter::LIMITS, [0; 8])));
                }
                for e in o.events.iter() {
                    self.events.push((i, e));
                }
                self.out[i] = Some(o);
            }
            if self.inverter && now % 1000 == 0 {
                sent.push((usize::MAX, Frame::std(inverter::KEEPALIVE, [0; 8])));
            }
            for (from, f) in sent {
                for j in 0..self.nodes.len() {
                    if j == from || (from == usize::MAX && self.deaf[j]) || self.lose.is_some_and(|l| l(from, j, &f, now)) {
                        continue;
                    }
                    if let Some(n) = self.nodes[j].as_mut() {
                        n.on_frame(now, &f);
                    }
                }
            }
            self.now += 10;
        }

        fn run(&mut self, ms: u32) {
            let end = self.now + ms;
            while self.now < end {
                self.step(&[]);
            }
        }

        fn masters(&self) -> Vec<usize> {
            (0..self.nodes.len()).filter(|i| self.nodes[*i].as_ref().is_some_and(|n| n.role() == Role::Master)).collect()
        }

        fn addrs(&self) -> Vec<Option<u8>> {
            self.nodes.iter().map(|n| n.as_ref().and_then(|n| n.address())).collect()
        }
    }

    /// A chain of `n` in this order (`order[0]` the top), Ready.
    fn chained(b: &mut Bank, order: &[usize]) {
        use crate::bank::chain::Status;
        let n = order.len();
        for (k, &i) in order.iter().enumerate() {
            b.chain[i] = ChainInfo {
                above: k > 0,
                below: k + 1 < n,
                position: Some(k as u8 + 1),
                count: Some(n as u8),
                top: k == 0,
                status: Status::Ready,
            };
        }
    }

    /// The chain: addresses follow the positions, the check finds it
    /// consistent, and the top is master when nobody hears the inverter (on
    /// INV the inverter's pack still wins); two tops (a chain cut at boot)
    /// make every position count for nothing.
    #[test]
    fn the_chain_numbers_the_packs_and_hints_the_master() {
        let order = [3usize, 0, 4, 1, 2];
        let mut b = Bank::fresh(5);
        b.inverter = false;
        chained(&mut b, &order);
        b.run(6000);
        for (k, &i) in order.iter().enumerate() {
            assert_eq!(b.addrs()[i], Some(k as u8 + 1), "pack {i} at position {}", k + 1);
        }
        assert_eq!(b.masters(), [3], "the top, though pack 0 has the lowest NAME");
        let top = b.addrs()[3].unwrap();
        for i in 0..5 {
            assert_eq!(b.nodes[i].as_ref().unwrap().chain_check(), ChainCheck::Consistent { top, count: 5 });
        }
        // The inverter heard by pack 2 only (its own CAN2): it ranks first.
        let mut b = Bank::fresh(5);
        b.inverter = true;
        b.deaf = vec![true, true, false, true, true];
        chained(&mut b, &order);
        b.run(8000);
        assert_eq!(b.masters(), [2], "INV first, the top after it");
        // A chain cut at boot: two tops, the positions ignored.
        let mut b = Bank::fresh(5);
        b.inverter = false;
        chained(&mut b, &order[..2]);
        let mut second = Bank::fresh(3);
        chained(&mut second, &[0, 1, 2]);
        for (k, &i) in order[2..].iter().enumerate() {
            b.chain[i] = second.chain[k];
        }
        b.run(8000);
        for i in 0..5 {
            assert_eq!(b.nodes[i].as_ref().unwrap().chain_check(), ChainCheck::Count { count: 2, online: 5 }, "pack {i}");
        }
        let mut a: Vec<u8> = b.addrs().into_iter().map(|a| a.unwrap()).collect();
        a.sort();
        a.dedup();
        assert_eq!(a.len(), 5, "unique addresses: the NAMEs settle the two position 1s");
        assert_eq!(b.masters(), [0], "no top hint: the lowest NAME");
    }

    /// A consistent chain counts at once the first time, drops at once on
    /// a failure, and counts again only once it held 5 s; a failure
    /// shorter than that is not logged. Flags that do not fit the
    /// position make it inconsistent.
    #[test]
    fn the_chain_check_drops_fast_and_comes_back_slowly() {
        use crate::bank::chain::Status;
        let order = [2usize, 0, 3, 1];
        let mut b = Bank::fresh(4);
        b.inverter = false;
        chained(&mut b, &order);
        b.run(6000);
        let used = |b: &Bank| (0..4).filter(|&i| b.nodes[i].as_ref().unwrap().chain_consistent().is_some()).count();
        assert_eq!(used(&b), 4, "the first time: at once");
        assert_eq!(b.masters(), [2], "the top");
        let logged = |b: &Bank| b.events.iter().filter(|(_, e)| matches!(e, Event::Chain(ChainCheck::NotReady { .. }))).count();
        // Pack 3 settles again for 1 s.
        b.chain[3].status = Status::Settling;
        b.run(500);
        assert_eq!(used(&b), 0, "off at once");
        b.run(500);
        b.chain = vec![ChainInfo::OFF; 4];
        chained(&mut b, &order);
        b.run(1000);
        assert!((0..4).all(|i| matches!(b.nodes[i].as_ref().unwrap().chain_check(), ChainCheck::Consistent { .. })));
        assert_eq!(used(&b), 0, "consistent, not yet held");
        b.run(4500);
        assert_eq!(used(&b), 4, "held 5 s");
        assert_eq!(logged(&b), 0, "a 1 s failure is not logged");
        // The second pack without its pack below: the flags do not fit.
        b.chain[0].below = false;
        b.run(1000);
        assert!((0..4).all(|i| b.nodes[i].as_ref().unwrap().chain_check() == ChainCheck::Positions));
        b.run(5000);
        assert!(b.events.iter().any(|(_, e)| *e == Event::Chain(ChainCheck::Positions)), "logged once it held");
        assert_eq!(b.masters(), [2], "the master stays");
    }

    /// A SYSTEM page (status page 5).
    fn is_system(f: &Frame) -> bool {
        PrivId::decode(f).is_some_and(|id| id.kind == Kind::Status && id.aux & 7 == Page::System as u8)
    }

    /// A cold start without an inverter: the first takeover waits for the
    /// top's LEAD (`takeover_hold`), here late because the top loses one
    /// pack's SYSTEM pages for 3 s; for good, the hold ends at its cap and
    /// the NAME decides.
    #[test]
    fn a_chained_cold_start_waits_for_the_tops_lead() {
        let order = [3usize, 0, 4, 1, 2];
        let mut b = Bank::fresh(5);
        b.inverter = false;
        chained(&mut b, &order);
        b.lose = Some(|from, to, f, now| from == 1 && to == 3 && now < 3000 && is_system(f));
        b.run(3000);
        assert_eq!(b.masters(), [] as [usize; 0], "held: no LEAD yet");
        b.run(3000);
        assert_eq!(b.masters(), [3], "the top, though pack 0 has the lowest NAME");
        // The LEAD never comes: the hold ends 22 periods after the claims.
        let mut b = Bank::fresh(5);
        b.inverter = false;
        chained(&mut b, &order);
        b.lose = Some(|from, to, f, _| from == 1 && to == 3 && is_system(f));
        b.run(5000);
        assert_eq!(b.masters(), [] as [usize; 0], "held");
        b.run(2000);
        assert_eq!(b.masters(), [0], "the cap: the lowest NAME");
        // A pack that hears the inverter is never held.
        let mut b = Bank::fresh(5);
        b.deaf = vec![true, true, false, true, true];
        chained(&mut b, &order);
        b.lose = Some(|from, to, f, _| from == 1 && to == 3 && is_system(f));
        b.run(5000);
        assert_eq!(b.masters(), [2], "INV, not held");
    }

    #[test]
    fn a_cold_start_settles_addresses_and_one_master() {
        let mut b = Bank::fresh(5);
        b.run(4000);
        let mut a: Vec<u8> = b.addrs().into_iter().map(|a| a.unwrap()).collect();
        a.sort();
        a.dedup();
        assert_eq!(a.len(), 5, "unique addresses");
        assert_eq!(b.masters(), [0], "the lowest NAME");
        let v = b.out[3].unwrap().bank;
        assert_eq!((v.online, v.ccl_da, v.cvl_10mv), (5, 5000, 5600));
        // Everyone computes the same bank.
        assert!(b.out.iter().all(|o| o.unwrap().bank == v));
    }

    #[test]
    fn persisted_addresses_are_kept() {
        let names = [10u64 << 16, 20 << 16, 30 << 16];
        let p = [3, 1, 2].map(|a| Persisted { address: Some(a), block: None });
        let mut b = Bank::new(&names, &p);
        b.run(2000);
        assert_eq!(b.addrs(), [Some(3), Some(1), Some(2)]);
    }

    #[test]
    fn two_packs_with_one_persisted_address_settle_by_name() {
        let names = [20u64 << 16, 10 << 16];
        let p = [Persisted { address: Some(4), block: None }; 2];
        let mut b = Bank::new(&names, &p);
        b.run(2000);
        assert_eq!(b.addrs()[1], Some(4), "the lower NAME keeps it");
        assert!(b.addrs()[0].is_some_and(|a| a != 4));
    }

    #[test]
    fn a_lost_master_is_replaced_and_does_not_take_back_its_role() {
        let mut b = Bank::fresh(3);
        b.run(4000);
        assert_eq!(b.masters(), [0]);
        let gone = b.nodes[0].take();
        b.run(MASTER_TIMEOUT + 1000);
        assert_eq!(b.masters(), [1]);
        let v = b.out[2].unwrap().bank;
        assert_eq!((v.online, v.offline), (2, 1));
        // The better pack comes back: it follows.
        let name = gone.unwrap().name();
        b.nodes[0] = Some(Node::new(b.now, name, Persisted::default(), PackBlock::default(), 1));
        b.run(10_000);
        assert_eq!(b.masters(), [1]);
        assert_eq!(b.nodes[0].as_ref().unwrap().role(), Role::Follower);
    }

    #[test]
    fn a_write_on_a_follower_reaches_every_pack() {
        let mut b = Bank::fresh(4);
        b.run(4000);
        b.step(&[(2, field::FULL_CHARGE_REQUEST_DAYS, 30)]);
        b.run(1000);
        let ids: Vec<_> = b.nodes.iter().map(|n| n.as_ref().unwrap().block().id()).collect();
        assert!(ids.iter().all(|i| *i == ids[0]));
        assert_eq!(b.nodes[1].as_ref().unwrap().block().fields[2], 30);
        assert!(b.events.iter().any(|(i, e)| *i == 2 && matches!(e, Event::Write(WriteResult::Done { .. }))));
        // A bad value is rejected.
        b.step(&[(3, field::FULL_CHARGE_REQUEST_DAYS, 999)]);
        b.run(1000);
        assert!(b.events.iter().any(|(i, e)| *i == 3 && *e == Event::Write(WriteResult::Rejected)));
    }

    #[test]
    fn a_joining_pack_with_a_newer_foreign_block_adopts_the_banks() {
        let mut b = Bank::fresh(3);
        b.run(4000);
        b.step(&[(1, field::FULL_CHARGE_REQUEST_DAYS, 40)]);
        b.run(1000);
        let bank = *b.nodes[0].as_ref().unwrap().block();
        let mut foreign = SystemBlock::defaults(0xF00D);
        foreign.epoch = 1000;
        let name = b.nodes[2].as_ref().unwrap().name();
        b.nodes[2] = Some(Node::new(b.now, name, Persisted { address: None, block: Some(foreign) }, PackBlock::default(), 7));
        b.run(5000);
        assert!(b.nodes.iter().all(|n| *n.as_ref().unwrap().block() == bank));
        assert!(b.events.iter().any(|(i, e)| *i == 2 && *e == Event::ConfigReplaced(Replaced::Foreign)));
    }

    #[test]
    fn a_cold_start_keeps_the_newest_block() {
        let mut old = SystemBlock::defaults(77);
        old.epoch = 4;
        let mut newer = old.with_field(field::FULL_CHARGE_REQUEST_DAYS, 60).unwrap();
        newer.epoch = 5;
        // Only the worst-ranked pack got epoch 5 before the power cut.
        let names = [1u64 << 16, 2 << 16, 3 << 16];
        let p = [Some(old), Some(old), Some(newer)].map(|blk| Persisted { address: None, block: blk });
        let mut b = Bank::new(&names, &p);
        b.run(8000);
        assert_eq!(b.masters(), [0]);
        assert!(b.nodes.iter().all(|n| *n.as_ref().unwrap().block() == newer));
    }

    #[test]
    fn a_stale_pack_drops_out_of_the_bank() {
        let mut b = Bank::fresh(3);
        b.run(4000);
        b.ccl[2] = 100;
        b.run(1000);
        assert_eq!(b.out[0].unwrap().bank.ccl_da, 300);
        let (name, addr) = { let n = b.nodes[2].as_ref().unwrap(); (n.name(), n.address()) };
        b.nodes[2] = None;
        b.run(PACK_TIMEOUT + 20);
        let v = b.out[0].unwrap().bank;
        assert_eq!((v.online, v.ccl_da), (2, 200), "n drops at once, the lost pack's limit stays");
        // Past the grace: lost with its FETs on, no charging until it is
        // heard again.
        b.run(crate::bank::timing::GRACE);
        let v = b.out[0].unwrap().bank;
        assert_eq!((v.online, v.lost, v.ccl_da), (2, 1, 0));
        b.nodes[2] = Some(Node::new(b.now, name, Persisted { address: addr, block: None }, PackBlock::default(), 9));
        b.run(3000);
        let v = b.out[0].unwrap().bank;
        assert_eq!((v.online, v.lost, v.ccl_da), (3, 0, 300));
    }

    #[test]
    fn a_follower_that_hears_the_inverter_takes_over_from_a_deaf_master() {
        let mut b = Bank::fresh(3);
        b.run(6000);
        assert_eq!(b.masters(), [0]);
        b.deaf[0] = true;
        b.run(15_000);
        assert_eq!(b.masters(), [1]);
    }

    /// RS485: a heartbeat from our own address settles the conflict as a
    /// claim would (two holders of one address collide in their turn); on
    /// CAN it only makes us defend.
    #[test]
    fn rs485_a_heartbeat_from_our_address_is_a_claim() {
        let p = crate::bank::link::rs485::Params::new(19200, 16);
        for (t, loses) in [(p.timing(), true), (Timing::CAN, false)] {
            let me = 0x5000_0000_0000_0099u64;
            let mut n = Node::with_timing(0, me, Persisted { address: Some(4), block: None }, PackBlock::default(), 1, t);
            let mut now = 0;
            while n.address().is_none() {
                n.tick(now, &Inputs { status: status(1000), data_valid: true, link: LinkState::Active, write: None, chain: ChainInfo::OFF });
                now += 10;
            }
            let other = 0x1000_0000_0000_0011u64;
            let hb = Heartbeat { role: crate::bank::status::HbRole::Follower, rank_name: rank_bits(other), ..Heartbeat::default() };
            let f = PrivId { kind: Kind::Heartbeat, aux: claim_aux(other), tag: other as u8, src: 4 }.frame(hb.encode());
            n.on_frame(now, &f);
            assert_eq!(n.address().is_none(), loses, "lower NAME's heartbeat, rs485 {loses}");
        }
    }

    /// A jammed RS485 link (`Blocked`) and an error-passive one keep a
    /// master; a bus-off does not.
    #[test]
    fn a_blocked_link_keeps_the_master() {
        let mut b = Bank::fresh(1);
        b.run(3000);
        assert_eq!(b.masters(), [0]);
        let n = b.nodes[0].as_mut().unwrap();
        for (k, (link, master)) in [(LinkState::Blocked, true), (LinkState::Passive, true), (LinkState::BusOff, false)].into_iter().enumerate() {
            let o = n.tick(3000 + k as u32 * 10, &Inputs { status: status(1000), data_valid: true, link, write: None, chain: ChainInfo::OFF });
            assert_eq!(o.role == Role::Master, master, "{link:?}");
        }
    }

    /// Red team: a WRITE to the master from an address no pack holds (no
    /// claim, no heartbeat) changed the bank's block. Only a pack of the
    /// bank (online, heard claiming, its identity) may write.
    #[test]
    fn a_write_from_no_pack_of_the_bank_is_ignored() {
        let mut b = Bank::fresh(3);
        b.run(5000);
        let m = b.masters()[0];
        let maddr = b.nodes[m].as_ref().unwrap().address().unwrap();
        let before = *b.nodes[m].as_ref().unwrap().block();
        let write = |src: u8, tag: u8, req: u16| {
            let mut d = [0u8; 8];
            d[..2].copy_from_slice(&req.to_le_bytes());
            d[2] = field::FULL_CHARGE_REQUEST_DAYS;
            d[4..6].copy_from_slice(&3u16.to_le_bytes());
            PrivId { kind: Kind::Write, aux: maddr, tag, src }.frame(d)
        };
        // From an unused address, and from a pack's address with another tag.
        let other = (0..3).find(|&i| i != m).unwrap();
        let (oaddr, otag) = { let n = b.nodes[other].as_ref().unwrap(); (n.address().unwrap(), ident(n.name()) as u8) };
        for (k, f) in [write(15, 0x5A, 1), write(oaddr, otag ^ 1, 2)].iter().enumerate() {
            let now = b.now;
            b.nodes[m].as_mut().unwrap().on_frame(now, f);
            b.run(1000);
            assert_eq!(*b.nodes[m].as_ref().unwrap().block(), before, "case {k}");
        }
        // The development pack's write goes through.
        let now = b.now;
        b.nodes[m].as_mut().unwrap().on_frame(now, &write(oaddr, otag, 3));
        b.run(1000);
        assert_eq!(b.nodes[m].as_ref().unwrap().block().fields[field::FULL_CHARGE_REQUEST_DAYS as usize], 3);
    }

    /// A pack that starts after the others' claims counts them in n once
    /// their refresh (every `CLAIM_REFRESH_PERIODS` heartbeats) comes; a
    /// sender of heartbeats and pages alone never.
    #[test]
    fn a_late_pack_counts_the_others_after_their_claim_refresh() {
        let mut b = Bank::fresh(3);
        let late = b.nodes[2].take();
        b.run(1200);
        b.nodes[2] = late.map(|_| Node::new(b.now, 0x3000_0000_0000_0002, Persisted::default(), PackBlock::default(), 7));
        b.run(2000);
        let v = b.out[2].unwrap().bank;
        assert_eq!((v.online, v.n_charge), (3, 1), "only itself, before the others' refresh");
        assert_eq!(b.out[0].unwrap().bank.n_charge, 3, "the others heard its claim");
        b.run(CLAIM_REFRESH_PERIODS as u32 * crate::bank::timing::HB_PERIOD + 400);
        assert_eq!(b.out[2].unwrap().bank.n_charge, 3);
        // A sender of heartbeats and LIMITS pages that never claims.
        let fake = 0x0000_1111_2222_3333u64;
        for k in 0..20 {
            let now = b.now;
            let hb = Heartbeat { role: crate::bank::status::HbRole::Follower, charge_on: true, discharge_on: true, master: crate::bank::NO_MASTER, rank_name: rank_bits(fake), ..Heartbeat::default() };
            let lim = PageData::Limits(crate::bank::status::Limits { cvl_10mv: 5600, ccl_da: 3000, dcl_da: 3000, alarms: 0 });
            for n in b.nodes.iter_mut().flatten() {
                n.on_frame(now, &PrivId { kind: Kind::Heartbeat, aux: claim_aux(fake), tag: fake as u8, src: 16 }.frame(hb.encode()));
                n.on_frame(now, &PrivId { kind: Kind::Status, aux: Page::Limits as u8 | ((ident(fake) >> 8) as u8) << 3, tag: fake as u8, src: 16 }.frame(lim.encode()));
            }
            b.run(200);
            if k > 2 {
                let v = b.out[0].unwrap().bank;
                assert_eq!((v.online, v.n_charge, v.ccl_da), (4, 3, 3000), "the fake online, not in n");
            }
        }
    }

    /// Red team: two packs with one NAME (the same UID and serial) dropped
    /// each other's heartbeats and third packs' entries flapped, while the
    /// bank charged. Both now say CCL 0, so the master stops charging.
    #[test]
    fn two_packs_with_one_name_stop_the_banks_charging() {
        let n = 0x2000_0000_0000_0001u64;
        let names = [0x1000_0000_0000_0000u64, n, n];
        let persisted = [Persisted::default(), Persisted { address: Some(5), block: None }, Persisted { address: Some(9), block: None }];
        let mut b = Bank::new(&names, &persisted);
        b.run(6000);
        let m = b.masters();
        assert_eq!(m.len(), 1);
        assert_eq!(b.out[m[0]].unwrap().bank.ccl_da, 0);
        let dup_events = b.events.iter().filter(|(_, e)| *e == Event::DuplicateName).count();
        assert!((2..=4).contains(&dup_events), "once per detection, not per heartbeat: {dup_events}");
        // One of them leaves: after the grace the bank charges again.
        b.nodes[2] = None;
        b.run(crate::bank::timing::GRACE + 3000);
        let m = b.masters()[0];
        assert!(b.out[m].unwrap().bank.ccl_da > 0);
    }

    #[test]
    fn a_single_pack_is_master_of_itself() {
        let mut b = Bank::fresh(1);
        b.run(3000);
        assert_eq!(b.masters(), [0]);
        let v = b.out[0].unwrap().bank;
        assert_eq!((v.online, v.ccl_da, v.dcl_da, v.cvl_10mv, v.soc_permille), (1, 1000, 1000, 5600, 500));
    }
}

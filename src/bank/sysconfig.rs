//! Configuration (`DESIGN.md`, "Configuration replication").
//!
//! - The **system block** is the bank's: replicated by the master, writable
//!   from any pack. `{system id, epoch, 12 fields}` and a CRC-32 over them.
//!   `(epoch, CRC)` names a version, the system id its lineage.
//! - The **pack block** (protection, calibration) is never sent: the node
//!   holds it read-only, no frame can change it.
//!
//! A write goes to the master, which applies it, bumps the epoch,
//! broadcasts and acks; followers adopt whatever block their master sends,
//! so a joining pack never changes a running bank. A master that was never
//! synced since its boot (a cold start) first picks the bank's newest block
//! from every pack's config pages.

use super::frame::{le16, le32, put16, put32, Frame, FrameBuf, Kind, PrivId};
use super::name::Name;
use super::status::{CfgPage, SysPage};
use super::table::BankTable;
use super::{addr_of, age, index, reached, ADDR_COUNT};

/// Fields in the system block (u16 each; frames 1-4, room for 14).
pub const FIELDS: usize = 13;
/// The block layout (field 0): 2 since the limiter current (field 12).
pub const VERSION: u16 = 2;

/// The system block's fields.
pub mod field {
    /// The layout version (read only).
    pub const VERSION: u8 = 0;
    /// The inverter protocol (C's table index): one per bank, since any
    /// pack may become master.
    pub const PROTOCOL: u8 = 1;
    /// Modbus 0xA000 (`storage::settings`).
    pub const FULL_CHARGE_REQUEST_DAYS: u8 = 2;
    /// `DvccConfig::max_cell_voltage_mv`.
    pub const ABSORPTION_CELL_MV: u8 = 3;
    /// `float_cell_voltage_mv`; below the absorption voltage.
    pub const FLOAT_CELL_MV: u8 = 4;
    /// `max_absorption_secs` / 60.
    pub const ABSORPTION_MAX_MIN: u8 = 5;
    /// `float_transition_secs`.
    pub const FLOAT_AFTER_BALANCED_S: u8 = 6;
    /// `tail_current_da` (per pack).
    pub const TAIL_CURRENT_DA: u8 = 7;
    /// `top_cell_target_mv`, 0 = off.
    pub const TOP_CELL_TARGET_MV: u8 = 8;
    /// A bank-wide CCL cap, 0.1 A, 0 = none (the inverter's or the cabling's).
    pub const BANK_CCL_CAP_DA: u8 = 9;
    pub const BANK_DCL_CAP_DA: u8 = 10;
    /// Bit 0: SOC taper.
    pub const FLAGS: u8 = 11;
    /// The current one pack's charge current limiter passes, A, 0 = not
    /// known (`aggregate`: a limited pack then adds nothing to the CCL).
    /// At most the measured limiter current: `DESIGN.md`, "Aggregation".
    pub const LIMITER_CURRENT_A: u8 = 12;
}

/// The longest absorption a block may set (field 5, min): DVCC's own long
/// absorption for a due full charge (`LONG_ABSORPTION_SECS`, 6 h). Up to
/// 2026-12-06 1440 (24 h; DVCC counted at most 18.2 h): within bounds a
/// forged or mistaken write held every pack at absorption voltage all day.
pub const ABSORPTION_MAX_MIN_LIMIT: u16 = crate::charge::dvcc::LONG_ABSORPTION_SECS / 60;

/// The bounds of each field.
const BOUNDS: [(u16, u16); FIELDS] = [
    (VERSION, VERSION),
    (0, 20),
    (0, 365),
    (3400, 3650),
    (3300, 3450),
    (10, ABSORPTION_MAX_MIN_LIMIT),
    (0, 3600),
    (0, 500),
    (0, 3650),
    (0, 60000),
    (0, 60000),
    (0, 1),
    (0, 100),
];

/// The defaults: `DvccConfig::default_lifepo4_16s`, Victron (entry 5, the
/// development pack's), 15 full-charge request days.
pub const DEFAULTS: [u16; FIELDS] = [VERSION, 5, 15, 3650, 3375, 120, 300, 0, 0, 0, 0, 1, 0];

/// CRC-32 (IEEE 802.3, reflected, as zlib): the bootloader formats' own
/// (`bootimage::crc`, 64-byte nibble table). Software: the STM32's CRC unit
/// computes another variant (CRC-32/MPEG-2), and 36 bytes take microseconds.
/// Not inlined: LTO would otherwise turn the loop into a 1 KB byte table
/// in every caller.
#[inline(never)]
pub fn crc32(data: &[u8]) -> u32 {
    bootimage::crc::crc32_nibble(data)
}

/// Where field `i` sits in the BLOCK frames: (frame, byte offset). Fields
/// 0-1 after the system id in frame 1, then four per frame from frame 2.
const fn slot(i: usize) -> (usize, usize) {
    if i < 2 { (1, 4 + 2 * i) } else { (2 + (i - 2) / 4, 2 * ((i - 2) % 4)) }
}
const _: () = assert!(slot(FIELDS - 1).0 <= 4, "the block's fields fit frames 1-4");

/// The system id of a block a pack creates: a hash of its NAME.
pub fn system_id_for(name: Name) -> u32 {
    let h = crc32(&name.to_le_bytes());
    if h == 0 {
        1
    } else {
        h
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SystemBlock {
    pub system_id: u32,
    pub epoch: u32,
    pub fields: [u16; FIELDS],
}

impl SystemBlock {
    pub const fn defaults(system_id: u32) -> SystemBlock {
        SystemBlock { system_id, epoch: 0, fields: DEFAULTS }
    }

    pub fn crc(&self) -> u32 {
        let mut b = [0u8; 8 + 2 * FIELDS];
        b[..4].copy_from_slice(&self.system_id.to_le_bytes());
        b[4..8].copy_from_slice(&self.epoch.to_le_bytes());
        for (i, f) in self.fields.iter().enumerate() {
            b[8 + 2 * i..10 + 2 * i].copy_from_slice(&f.to_le_bytes());
        }
        crc32(&b)
    }

    pub fn id(&self) -> CfgPage {
        CfgPage { epoch: self.epoch, crc: self.crc() }
    }

    pub fn sys(&self) -> SysPage {
        SysPage { system_id: self.system_id, version: self.fields[0] as u8, chain: 0 }
    }

    /// Every field within its bounds, the top-cell target 0 or a voltage,
    /// float below absorption.
    pub fn valid(&self) -> bool {
        let f = &self.fields;
        f.iter().zip(BOUNDS).all(|(v, (lo, hi))| (lo..=hi).contains(v))
            && (f[field::TOP_CELL_TARGET_MV as usize] == 0 || f[field::TOP_CELL_TARGET_MV as usize] >= 3400)
            && f[field::FLOAT_CELL_MV as usize] < f[field::ABSORPTION_CELL_MV as usize]
    }

    /// The block with one field changed (same epoch), if the result is valid.
    pub fn with_field(&self, field: u8, value: u16) -> Option<SystemBlock> {
        if field == field::VERSION || field as usize >= FIELDS {
            return None;
        }
        let mut b = *self;
        b.fields[field as usize] = value;
        b.valid().then_some(b)
    }

    /// The bank caps and the limiter current for `aggregate`.
    pub fn caps(&self) -> super::aggregate::Caps {
        super::aggregate::Caps {
            ccl_da: self.fields[field::BANK_CCL_CAP_DA as usize],
            dcl_da: self.fields[field::BANK_DCL_CAP_DA as usize],
            limiter_da: self.fields[field::LIMITER_CURRENT_A as usize] * 10,
            max_packs: 0,
        }
    }

    /// The five BLOCK frames: 0 epoch and CRC, 1 system id and fields 0-1,
    /// 2-4 fields 2-12 (4 each). The aux byte: the index, and NAME bits 8..12 of the
    /// sender's `ident` above it.
    pub fn frames(&self, ident: u16, src: u8) -> [Frame; 5] {
        let mut d = [[0u8; 8]; 5];
        put32(&mut d[0], 0, self.epoch);
        put32(&mut d[0], 4, self.crc());
        put32(&mut d[1], 0, self.system_id);
        for (i, f) in self.fields.iter().enumerate() {
            let (frame, off) = slot(i);
            put16(&mut d[frame], off, *f);
        }
        let (tag, hi) = (ident as u8, ((ident >> 8) as u8 & 0x1F) << 3);
        core::array::from_fn(|i| PrivId { kind: Kind::Block, aux: i as u8 | hi, tag, src }.frame(d[i]))
    }

    fn from_frames(d: &[[u8; 8]; 5]) -> Option<SystemBlock> {
        let mut b = SystemBlock { system_id: le32(&d[1], 0), epoch: le32(&d[0], 0), fields: [0; FIELDS] };
        for i in 0..FIELDS {
            let (frame, off) = slot(i);
            b.fields[i] = le16(&d[frame], off);
        }
        (b.crc() == le32(&d[0], 4) && b.valid()).then_some(b)
    }
}

/// The pack's own block: never replicated. The node holds it read-only.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PackBlock {
    pub cell_ov_mv: u16,
    pub cell_uv_mv: u16,
    pub pack_ov_10mv: u16,
    pub pack_uv_10mv: u16,
    pub charge_ot_dc: i16,
    pub discharge_ot_dc: i16,
    pub charge_oc_da: u16,
    pub discharge_oc_da: u16,
    pub current_gain: u16,
    pub current_offset: i16,
    pub capacity_dah: u16,
}

/// Why a follower's block was replaced by its master's (`Event::ConfigReplaced`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Replaced {
    /// Another system id: the pack came from another bank.
    Foreign,
    /// Same system, a higher epoch: written during a split, or elsewhere.
    Newer,
    /// Same system and epoch, another CRC: both sides of a split wrote.
    Conflict,
}

/// A write's outcome (`Event::Write`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum WriteResult {
    /// In this pack's block with this epoch.
    Done { epoch: u32 },
    /// Applied at `epoch`, but the bank holds another value now (a later
    /// write, or the other side's block after a split healed).
    Superseded { epoch: u32 },
    /// A field or value the block does not accept.
    Rejected,
    /// No ack, or no sync, in time.
    Timeout,
    /// A write was still pending.
    Busy,
}

#[derive(Clone, Copy, Debug)]
struct Pending {
    req: u16,
    field: u8,
    value: u16,
    started: u32,
    next_send: u32,
    acked: Option<u32>,
}

/// The master's memory of each writer's last write.
#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    used: bool,
    tag: u8,
    req: u16,
    field: u8,
    value: u16,
    ok: bool,
    epoch: u32,
}

#[derive(Clone, Copy, Debug)]
struct Ack {
    dest: u8,
    req: u16,
    ok: bool,
    epoch: u32,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Cold {
    Off,
    Choosing { since: u32 },
    Fetching { from: u8, target: CfgPage, tries: u8, next: u32 },
}

#[derive(Clone, Copy, Debug)]
struct Assembly {
    from: u8,
    ident: u16,
    have: u8,
    f: [[u8; 8]; 5],
}

impl Assembly {
    const NONE: Assembly = Assembly { from: 0, ident: 0, have: 0, f: [[0; 8]; 5] };

    /// A complete block whose CRC matches, once.
    fn put(&mut self, src: u8, ident: u16, idx: u8, data: &[u8; 8]) -> Option<SystemBlock> {
        let i = idx as usize;
        if i >= 5 {
            return None;
        }
        if self.from != src || self.ident != ident {
            *self = Assembly { from: src, ident, ..Assembly::NONE };
        }
        if i == 0 && self.have & 1 != 0 && self.f[0] != *data {
            self.have = 0; // a new block
        }
        self.f[i] = *data;
        self.have |= 1 << i;
        if self.have != 0x1F {
            return None;
        }
        self.have = 0;
        SystemBlock::from_frames(&self.f)
    }
}

/// What the replica needs at a tick.
pub struct Ctx<'a> {
    pub now: u32,
    pub is_master: bool,
    pub became_master: bool,
    pub addr: Option<u8>,
    /// Our `name::ident`; its low byte is the tag.
    pub ident: u16,
    /// The live master's address.
    pub master: Option<u8>,
    pub table: &'a BankTable,
}

/// This pack's copy of the system block and the replication state.
#[derive(Clone, Debug)]
pub struct Replica {
    block: SystemBlock,
    synced_once: bool,
    /// The current master's advertised `(epoch, CRC)` and its address.
    master_cfg: Option<(u8, CfgPage)>,
    asm: Assembly,
    /// The last BLOCK_REQ (None: long enough ago).
    last_req: Option<u32>,
    broadcast: bool,
    last_broadcast: Option<u32>,
    holder_broadcast: bool,
    seen: [Seen; ADDR_COUNT],
    acks: [Option<Ack>; 4],
    cold: Cold,
    pending: Option<Pending>,
    next_req_id: u16,
    flag: bool,
    // Events, taken once.
    changed: bool,
    replaced: Option<Replaced>,
    result: Option<WriteResult>,
    /// A write came while one was pending (its own flag: the pending one may
    /// finish in the same tick).
    busy: bool,
}

impl Replica {
    /// `block`: the persisted one (its storage CRC checked by the caller);
    /// None or invalid: the defaults of a new system. `seed`: differs
    /// between boots (the write ids start there).
    pub fn new(name: Name, block: Option<SystemBlock>, seed: u32) -> Self {
        let block = block.filter(|b| b.valid()).unwrap_or(SystemBlock::defaults(system_id_for(name)));
        Replica {
            block,
            synced_once: false,
            master_cfg: None,
            asm: Assembly::NONE,
            last_req: None,
            broadcast: false,
            last_broadcast: None,
            holder_broadcast: false,
            seen: [Seen::default(); ADDR_COUNT],
            acks: [None; 4],
            cold: Cold::Off,
            pending: None,
            next_req_id: (seed ^ (name as u32) ^ (name >> 32) as u32) as u16,
            flag: false,
            changed: false,
            replaced: None,
            result: None,
            busy: false,
        }
    }

    pub fn block(&self) -> &SystemBlock {
        &self.block
    }

    /// A block of this pack's was replaced (sticky until the next write).
    pub fn flag(&self) -> bool {
        self.flag
    }

    /// The heartbeat's UNSYNCED: not the master's block (or none known).
    pub fn unsynced(&self, is_master: bool) -> bool {
        !is_master && self.master_cfg.map_or(true, |(_, c)| c != self.block.id())
    }

    /// The master is choosing its block (a cold start).
    pub fn choosing(&self) -> bool {
        self.cold != Cold::Off
    }

    /// The live master's CONFIG page.
    pub fn on_master_cfg(&mut self, master: u8, cfg: CfgPage) {
        self.master_cfg = Some((master, cfg));
        if cfg == self.block.id() {
            self.synced_once = true;
        }
    }

    /// A BLOCK frame: `ident` the sender's identity, `idx` the frame index.
    pub fn on_block_frame(&mut self, src: u8, ident: u16, idx: u8, data: &[u8; 8], master: Option<u8>, is_master: bool) {
        let fetching = match self.cold {
            Cold::Fetching { from, target, .. } => (from == src).then_some(target),
            _ => None,
        };
        let from_master = !is_master && master == Some(src);
        if !from_master && fetching.is_none() {
            return;
        }
        if from_master && idx == 0 {
            // Frame 0 names the master's block: a follower that misses the
            // rest knows it is behind before the next CONFIG page.
            self.master_cfg = Some((src, CfgPage { epoch: le32(data, 0), crc: le32(data, 4) }));
        }
        let Some(b) = self.asm.put(src, ident, idx, data) else { return };
        if from_master {
            self.adopt(src, b);
        } else if fetching == Some(b.id()) {
            if b != self.block {
                self.block = b;
                self.changed = true;
            }
            self.cold = Cold::Off;
            self.synced_once = true;
            self.broadcast = true;
        }
    }

    /// A follower takes its master's block, whatever its own epoch.
    fn adopt(&mut self, master: u8, b: SystemBlock) {
        self.master_cfg = Some((master, b.id()));
        self.synced_once = true;
        if b == self.block {
            return;
        }
        let own = self.block;
        // A block never written (epoch 0) is not worth a flag.
        let why = if own.epoch == 0 {
            None
        } else if own.system_id != b.system_id {
            Some(Replaced::Foreign)
        } else if own.epoch > b.epoch {
            Some(Replaced::Newer)
        } else if own.epoch == b.epoch {
            Some(Replaced::Conflict)
        } else {
            None
        };
        if why.is_some() {
            self.flag = true;
            self.replaced = why;
        }
        self.block = b;
        self.changed = true;
    }

    /// A BLOCK_REQ addressed to us, from a pack holding `theirs`.
    pub fn on_block_req(&mut self, is_master: bool, theirs: CfgPage) {
        if is_master {
            // A pack that holds our block asked only because it had no
            // CONFIG page of ours yet.
            if theirs != self.block.id() {
                self.broadcast = true;
            }
        } else {
            // A cold-start master fetching our block.
            self.holder_broadcast = true;
        }
    }

    /// A WRITE addressed to us.
    pub fn on_write(&mut self, src: u8, tag: u8, req: u16, field: u8, value: u16, is_master: bool) {
        let Some(i) = index(src) else { return };
        if !is_master || self.cold != Cold::Off {
            return; // the writer retries
        }
        let s = self.seen[i];
        let (ok, epoch) = if s.used && s.tag == tag && s.req == req && s.field == field && s.value == value {
            (s.ok, s.epoch)
        } else {
            let r = self.apply(field, value);
            self.seen[i] = Seen { used: true, tag, req, field, value, ok: r.is_some(), epoch: r.unwrap_or(0) };
            (r.is_some(), r.unwrap_or(0))
        };
        if let Some(slot) = self.acks.iter_mut().find(|a| a.is_none()) {
            *slot = Some(Ack { dest: src, req, ok, epoch });
        }
    }

    /// The master applies a write: the new epoch, or None if rejected. An
    /// unchanged value keeps the epoch.
    fn apply(&mut self, field: u8, value: u16) -> Option<u32> {
        let nb = self.block.with_field(field, value)?;
        if nb == self.block {
            return Some(self.block.epoch);
        }
        self.block = SystemBlock { epoch: self.block.epoch.wrapping_add(1), ..nb };
        self.changed = true;
        self.broadcast = true;
        self.flag = false;
        Some(self.block.epoch)
    }

    /// An ACK addressed to us.
    pub fn on_ack(&mut self, req: u16, ok: bool, epoch: u32) {
        let Some(p) = &mut self.pending else { return };
        if p.req != req {
            return;
        }
        if ok {
            p.acked = Some(epoch);
        } else {
            self.pending = None;
            self.result = Some(WriteResult::Rejected);
        }
    }

    /// A write from Modbus or BLE on this pack.
    pub fn start_write(&mut self, now: u32, field: u8, value: u16) {
        if self.pending.is_some() {
            self.busy = true;
            return;
        }
        let req = self.next_req_id;
        self.next_req_id = self.next_req_id.wrapping_add(1);
        self.pending = Some(Pending { req, field, value, started: now, next_send: now, acked: None });
    }

    /// The cold-start choice: the system id most packs hold (a tie: ours,
    /// else the lowest), in it the highest epoch (then the most holders,
    /// then the lowest CRC), and the lowest address that holds it.
    fn choose(&self, table: &BankTable, now: u32) -> (CfgPage, u32, u8) {
        let mut sys = [(0u32, 0u8); ADDR_COUNT];
        let mut n = 0;
        let held = || table.entries.iter().enumerate().filter_map(|(i, e)| Some((addr_of(i), e.cfg?, e.sys?, e.online(now, &table.t))));
        for (_, _, s, on) in held() {
            if !on {
                continue;
            }
            match sys[..n].iter_mut().find(|(id, _)| *id == s.system_id) {
                Some(x) => x.1 += 1,
                None => {
                    sys[n] = (s.system_id, 1);
                    n += 1;
                }
            }
        }
        let own = self.block.system_id;
        let best = sys[..n]
            .iter()
            .copied()
            .max_by(|a, b| a.1.cmp(&b.1).then((a.0 == own).cmp(&(b.0 == own))).then(b.0.cmp(&a.0)))
            .map_or(own, |s| s.0);
        let mut pick: Option<(CfgPage, u8, u8)> = None; // block, holders, lowest holder
        for (addr, c, s, on) in held() {
            if !on || s.system_id != best {
                continue;
            }
            let holders = held().filter(|(_, c2, s2, on2)| *on2 && s2.system_id == best && *c2 == c).count() as u8;
            let better = match pick {
                None => true,
                Some((p, ph, _)) => {
                    (c.epoch, holders, core::cmp::Reverse(c.crc)) > (p.epoch, ph, core::cmp::Reverse(p.crc))
                }
            };
            if better {
                pick = Some((c, holders, addr));
            }
        }
        match pick {
            Some((c, _, addr)) => (c, best, addr),
            None => (self.block.id(), own, 0),
        }
    }

    pub fn tick(&mut self, ctx: &Ctx, out: &mut FrameBuf) {
        let now = ctx.now;
        let t = &ctx.table.t;
        // Times past their use go, so the wrapping clock cannot revive them.
        if self.last_req.is_some_and(|r| age(now, r) >= t.block_req_retry) {
            self.last_req = None;
        }
        if self.last_broadcast.is_some_and(|b| age(now, b) >= t.push_interval) {
            self.last_broadcast = None;
        }
        let Some(addr) = ctx.addr else { return };
        if ctx.became_master {
            self.cold = if self.synced_once { Cold::Off } else { Cold::Choosing { since: now } };
        }
        if !ctx.is_master {
            self.cold = Cold::Off;
        }
        // Forget writers that went offline (a rebooted writer starts anew).
        for (i, s) in self.seen.iter_mut().enumerate() {
            if s.used && !ctx.table.entries[i].online(now, t) && Some(addr_of(i)) != ctx.addr {
                *s = Seen::default();
            }
        }
        if let Cold::Choosing { since } = self.cold {
            let all_in = ctx.table.entries.iter().all(|e| !e.online(now, t) || (e.cfg.is_some() && e.sys.is_some()));
            if all_in || age(now, since) >= t.cold_wait {
                let (target, _, holder) = self.choose(ctx.table, now);
                if target == self.block.id() || holder == 0 || holder == addr {
                    self.cold = Cold::Off;
                    self.synced_once = true;
                    self.broadcast = true;
                } else {
                    self.cold = Cold::Fetching { from: holder, target, tries: 0, next: now };
                }
            }
        }
        match self.cold {
            Cold::Fetching { from, target, tries, next } if reached(now, next) => {
                if tries >= t.fetch_tries {
                    self.cold = Cold::Off;
                    self.synced_once = true;
                    self.broadcast = true;
                } else {
                    out.push(req_frame(ctx.ident as u8, addr, from, self.block.id()));
                    self.cold = Cold::Fetching { from, target, tries: tries + 1, next: now.wrapping_add(t.fetch_retry) };
                }
            }
            _ => {}
        }
        // A follower whose CONFIG page, newer than our last broadcast, shows
        // another block missed it: send it again (at most every second).
        if ctx.is_master && self.cold == Cold::Off && !self.broadcast {
            let own = self.block.id();
            let since = self.last_broadcast.map(|b| age(now, b));
            let behind = ctx.table.entries.iter().enumerate().any(|(i, e)| {
                Some(addr_of(i)) != ctx.addr
                    && e.online(now, t)
                    && e.cfg.is_some_and(|c| c != own)
                    && since.map_or(true, |s| age(now, e.cfg_at) < s)
            });
            if behind && since.map_or(true, |s| s >= t.push_interval) {
                self.broadcast = true;
            }
        }
        let may_send = self.last_broadcast.map_or(true, |b| age(now, b) >= t.block_min_interval);
        let master_sends = ctx.is_master && self.broadcast && self.cold == Cold::Off;
        let holder_sends = !ctx.is_master && self.holder_broadcast;
        if (master_sends || holder_sends) && may_send {
            self.send_block(ctx.ident, addr, out);
            self.last_broadcast = Some(now);
            self.broadcast = false;
            self.holder_broadcast = false;
        }
        for a in self.acks.iter_mut() {
            if let Some(k) = a.take() {
                let mut d = [0u8; 8];
                put16(&mut d, 0, k.req);
                d[2] = (!k.ok) as u8;
                put32(&mut d, 4, k.epoch);
                out.push(PrivId { kind: Kind::Ack, aux: k.dest, tag: ctx.ident as u8, src: addr }.frame(d));
            }
        }
        // A follower out of date asks its master, and so does one that has
        // no CONFIG page of its master yet (a lossy receiver, a new master).
        if !ctx.is_master {
            if let Some(m) = ctx.master {
                let behind = match self.master_cfg {
                    Some((ma, cfg)) => ma != m || cfg != self.block.id(),
                    None => true,
                };
                if behind && self.last_req.is_none() {
                    out.push(req_frame(ctx.ident as u8, addr, m, self.block.id()));
                    self.last_req = Some(now);
                }
            }
        }
        self.tick_write(ctx, out);
    }

    fn tick_write(&mut self, ctx: &Ctx, out: &mut FrameBuf) {
        let now = ctx.now;
        let Some(p) = self.pending else { return };
        if ctx.is_master && self.cold == Cold::Off {
            self.pending = None;
            self.result = Some(match self.apply(p.field, p.value) {
                Some(epoch) => WriteResult::Done { epoch },
                None => WriteResult::Rejected,
            });
            return;
        }
        if let Some(e) = p.acked {
            if !self.unsynced(false) && self.block.epoch >= e {
                self.pending = None;
                self.result = Some(if self.block.fields[p.field as usize] == p.value {
                    WriteResult::Done { epoch: e }
                } else {
                    WriteResult::Superseded { epoch: e }
                });
                return;
            }
        }
        let limit = if p.acked.is_some() { 2 * ctx.table.t.write_timeout } else { ctx.table.t.write_timeout };
        if age(now, p.started) >= limit {
            self.pending = None;
            self.result = Some(WriteResult::Timeout);
            return;
        }
        if p.acked.is_none() && reached(now, p.next_send) && !ctx.is_master {
            if let (Some(m), Some(addr)) = (ctx.master, ctx.addr) {
                let mut d = [0u8; 8];
                put16(&mut d, 0, p.req);
                d[2] = p.field;
                put16(&mut d, 4, p.value);
                out.push(PrivId { kind: Kind::Write, aux: m, tag: ctx.ident as u8, src: addr }.frame(d));
                self.pending = Some(Pending { next_send: now.wrapping_add(ctx.table.t.write_retry), ..p });
            }
        }
    }

    /// The six frames of a broadcast: frame 0 (epoch and CRC) twice. The
    /// other frames add up across broadcasts, frame 0 is needed to check
    /// them: the simulator found a lossy follower that missed it 8 times
    /// in a row.
    fn send_block(&self, ident: u16, addr: u8, out: &mut FrameBuf) {
        let fs = self.block.frames(ident, addr);
        for f in fs {
            out.push(f);
        }
        out.push(fs[0]);
    }

    /// The block changed (persist and apply it), once.
    pub fn take_changed(&mut self) -> bool {
        core::mem::take(&mut self.changed)
    }

    pub fn take_replaced(&mut self) -> Option<Replaced> {
        self.replaced.take()
    }

    pub fn take_result(&mut self) -> Option<WriteResult> {
        self.result.take()
    }

    /// A write was refused because one was pending (`WriteResult::Busy`).
    pub fn take_busy(&mut self) -> bool {
        core::mem::take(&mut self.busy)
    }
}

fn req_frame(tag: u8, src: u8, dest: u8, own: CfgPage) -> Frame {
    let mut d = [0u8; 8];
    put32(&mut d, 0, own.epoch);
    put32(&mut d, 4, own.crc);
    PrivId { kind: Kind::BlockReq, aux: dest, tag, src }.frame(d)
}

/// A WRITE's payload: request id, field, value.
pub fn decode_write(d: &[u8; 8]) -> (u16, u8, u16) {
    (le16(d, 0), d[2], le16(d, 4))
}

/// An ACK's payload: request id, ok, epoch.
pub fn decode_ack(d: &[u8; 8]) -> (u16, bool, u32) {
    (le16(d, 0), d[2] == 0, le32(d, 4))
}

/// A BLOCK_REQ's payload: the requester's block.
pub fn decode_req(d: &[u8; 8]) -> CfgPage {
    CfgPage { epoch: le32(d, 0), crc: le32(d, 4) }
}

/// How often what a new block changes may be saved (`comms::can::bank_task`:
/// the EEPROM record and settings, cfg+0xD0 in flash). Red team: blocks
/// toggled at the broadcast rate (forged writes, forged blocks) made every
/// pack erase its config page twice per change, a CPU stall each time (the
/// 1 ms over-current check late) and page wear. A value is saved once it
/// held `settle` ms unchanged and the last save is `interval` ms ago; the
/// latest value then, so a burst of changes is one save and a block a
/// master's push replaces at once (a forged one) is none. The RAM applies
/// at once.
#[derive(Clone, Copy, Debug)]
pub struct SaveGate {
    settle: u32,
    interval: u32,
    /// Changed at (not saved yet).
    dirty: Option<u32>,
    /// The last save, while within `interval` (latched out: the wrapping
    /// clock cannot bring it back).
    last: Option<u32>,
}

impl SaveGate {
    pub const fn new(settle: u32, interval: u32) -> Self {
        SaveGate { settle, interval, dirty: None, last: None }
    }

    /// The value changed (again).
    pub fn changed(&mut self, now: u32) {
        self.dirty = Some(now);
    }

    /// A save made outside the gate (at the start): the interval runs.
    pub fn saved(&mut self, now: u32) {
        self.last = Some(now);
    }

    /// Save now: once per change, `settle` after its last change and
    /// `interval` after the last save. Call every tick.
    pub fn due(&mut self, now: u32) -> bool {
        if self.last.is_some_and(|l| age(now, l) >= self.interval) {
            self.last = None;
        }
        match self.dirty {
            Some(d) if age(now, d) >= self.settle && self.last.is_none() => {
                self.dirty = None;
                self.last = Some(now);
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::timing::*;

    #[test]
    fn the_longest_absorption_is_dvccs_long_one() {
        let b = SystemBlock::defaults(1);
        assert_eq!(ABSORPTION_MAX_MIN_LIMIT, 360);
        assert!(b.with_field(field::ABSORPTION_MAX_MIN, 360).is_some());
        assert!(b.with_field(field::ABSORPTION_MAX_MIN, 361).is_none());
        assert!(b.with_field(field::ABSORPTION_MAX_MIN, 1440).is_none());
    }

    #[test]
    fn a_save_gate_coalesces_a_burst_and_spaces_saves() {
        let mut g = SaveGate::new(3000, 10_000);
        assert!(!g.due(0), "nothing changed");
        g.changed(0);
        assert!(!g.due(2999));
        assert!(g.due(3000), "settled");
        assert!(!g.due(3010), "once");
        // A forger toggling every 250 ms: no save while it lasts ...
        let mut saves = 0;
        let mut now = 4000;
        while now < 64_000 {
            g.changed(now);
            saves += g.due(now) as u32;
            now += 250;
        }
        assert_eq!(saves, 0);
        // ... then one, of the latest value.
        let mut t = now;
        while !g.due(t) {
            t += 10;
        }
        assert_eq!(t, now - 250 + 3000);
        // Settled changes 1 s apart: one save per interval.
        let mut saves = 0;
        for k in 0..60u32 {
            let at = t + 1000 + 4000 * k;
            g.changed(at);
            for s in (at..at + 4000).step_by(10) {
                saves += g.due(s) as u32;
            }
        }
        assert!((18..=24).contains(&saves), "{saves} saves in 240 s");
        // Across the clock's wrap.
        let mut g = SaveGate::new(3000, 10_000);
        g.saved(u32::MAX - 100);
        g.changed(u32::MAX - 50);
        assert!(!g.due(5000));
        assert!(g.due(10_000));
    }

    #[test]
    fn crc32_is_zlibs() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
        // The bit-at-a-time definition, on every byte value.
        let bitwise = |d: &[u8]| {
            let mut c = !0u32;
            for &b in d {
                c ^= b as u32;
                for _ in 0..8 {
                    c = if c & 1 != 0 { c >> 1 ^ 0xEDB8_8320 } else { c >> 1 };
                }
            }
            !c
        };
        let all: std::vec::Vec<u8> = (0..=255).collect();
        assert_eq!(crc32(&all), bitwise(&all));
    }
    use crate::bank::status::{Heartbeat, HbRole, PageData};

    #[test]
    fn crc32_is_the_ieee_one() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn the_defaults_are_valid_and_writes_are_checked() {
        let b = SystemBlock::defaults(7);
        assert!(b.valid());
        assert_eq!(b.with_field(field::FULL_CHARGE_REQUEST_DAYS, 30).unwrap().fields[2], 30);
        assert_eq!(b.with_field(field::FULL_CHARGE_REQUEST_DAYS, 366), None);
        assert_eq!(b.with_field(field::VERSION, 1), None, "read only");
        assert_eq!(b.with_field(13, 0), None);
        assert_eq!(b.with_field(field::LIMITER_CURRENT_A, 10).unwrap().caps().limiter_da, 100);
        assert_eq!(b.with_field(field::LIMITER_CURRENT_A, 101), None);
        assert_eq!(b.with_field(field::FLOAT_CELL_MV, 3450).unwrap().fields[4], 3450);
        let low = b.with_field(field::ABSORPTION_CELL_MV, 3400).unwrap();
        assert_eq!(low.with_field(field::FLOAT_CELL_MV, 3400), None, "float below absorption");
        assert_eq!(b.with_field(field::TOP_CELL_TARGET_MV, 3000), None);
        assert!(b.with_field(field::TOP_CELL_TARGET_MV, 0).is_some());
    }

    #[test]
    fn block_frames_round_trip_and_a_bad_crc_is_dropped() {
        let mut b = SystemBlock::defaults(0x1234);
        b.epoch = 77;
        b.fields[9] = 1500;
        let fs = b.frames(0xAB, 3);
        let mut a = Assembly::NONE;
        let mut got = None;
        for (i, f) in fs.iter().enumerate() {
            got = a.put(3, 0xAB, i as u8, &f.data);
        }
        assert_eq!(got, Some(b));
        let mut bad = fs;
        bad[3].data[0] ^= 1;
        let mut a = Assembly::NONE;
        let got = bad.iter().enumerate().map(|(i, f)| a.put(3, 0xAB, i as u8, &f.data)).last().unwrap();
        assert_eq!(got, None);
    }

    #[test]
    fn frames_of_two_blocks_never_mix() {
        let mut b1 = SystemBlock::defaults(1);
        b1.epoch = 1;
        let mut b2 = b1.with_field(field::BANK_DCL_CAP_DA, 99).unwrap(); // in frame 4
        b2.epoch = 2;
        let (f1, f2) = (b1.frames(1, 1), b2.frames(1, 1));
        let mut a = Assembly::NONE;
        // Frame 0 of b1, then b2 entirely: only b2 comes out.
        assert_eq!(a.put(1, 1, 0, &f1[0].data), None);
        let mut got = None;
        for (i, f) in f2.iter().enumerate() {
            got = got.or(a.put(1, 1, i as u8, &f.data));
        }
        assert_eq!(got, Some(b2));
        // b1's frames 0-3 then b2's frame 4: the CRC rejects the mix.
        let mut a = Assembly::NONE;
        let mix = [f1[0], f1[1], f1[2], f1[3], f2[4]];
        assert!(mix.iter().enumerate().all(|(i, f)| a.put(1, 1, i as u8, &f.data).is_none()));
    }

    fn ctx<'a>(table: &'a BankTable, now: u32, is_master: bool, became: bool, master: Option<u8>) -> Ctx<'a> {
        Ctx { now, is_master, became_master: became, addr: Some(2), ident: 0x22, master, table }
    }

    fn kinds(out: &FrameBuf) -> Vec<(Kind, u8)> {
        out.as_slice().iter().map(|f| PrivId::decode(f).map(|i| (i.kind, i.aux)).unwrap()).collect()
    }

    #[test]
    fn a_follower_adopts_its_masters_block_whatever_its_epoch() {
        let mut own = SystemBlock::defaults(5);
        own.epoch = 50;
        let mut r = Replica::new(1, Some(own), 0);
        let mut bank = SystemBlock::defaults(5);
        bank.epoch = 9;
        for (i, f) in bank.frames(0x33, 3).iter().enumerate() {
            r.on_block_frame(3, 0x33, i as u8, &f.data, Some(3), false);
        }
        assert_eq!(*r.block(), bank);
        assert!(r.take_changed());
        assert_eq!(r.take_replaced(), Some(Replaced::Newer));
        assert!(r.flag());
        assert!(!r.unsynced(false));
    }

    #[test]
    fn blocks_from_a_non_master_are_ignored() {
        let mut r = Replica::new(1, None, 0);
        let before = *r.block();
        let mut other = SystemBlock::defaults(9);
        other.epoch = 3;
        for (i, f) in other.frames(0x33, 3).iter().enumerate() {
            r.on_block_frame(3, 0x33, i as u8, &f.data, Some(4), false);
        }
        assert_eq!(*r.block(), before);
    }

    #[test]
    fn a_foreign_or_conflicting_block_is_flagged_a_fresh_one_is_not() {
        let mut own = SystemBlock::defaults(5);
        own.epoch = 9;
        let mut bank = SystemBlock::defaults(6);
        bank.epoch = 9;
        let mut r = Replica::new(1, Some(own), 0);
        r.adopt(3, bank);
        assert_eq!(r.take_replaced(), Some(Replaced::Foreign));
        let mut r = Replica::new(1, Some(own), 0);
        r.adopt(3, SystemBlock { system_id: 5, ..bank }.with_field(2, 1).unwrap());
        assert_eq!(r.take_replaced(), Some(Replaced::Conflict));
        let mut r = Replica::new(1, None, 0);
        r.adopt(3, bank);
        assert_eq!(r.take_replaced(), None);
        assert!(!r.flag());
    }

    #[test]
    fn the_master_applies_a_write_acks_and_broadcasts() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        r.tick(&ctx(&t, 0, true, true, Some(2)), &mut FrameBuf::new());
        r.on_master_cfg(2, r.block().id()); // irrelevant for a master
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, true, false, Some(2)), &mut out);
        r.on_write(7, 0x77, 41, field::FULL_CHARGE_REQUEST_DAYS, 30, true);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 300, true, false, Some(2)), &mut out);
        assert_eq!(r.block().fields[2], 30);
        assert_eq!(r.block().epoch, 1);
        let k = kinds(&out);
        assert!(k.contains(&(Kind::Ack, 7)));
        assert_eq!(k.iter().filter(|(k, _)| *k == Kind::Block).count(), 6);
        // A duplicate is re-acked, not applied again.
        r.on_write(7, 0x77, 41, field::FULL_CHARGE_REQUEST_DAYS, 30, true);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 400, true, false, Some(2)), &mut out);
        assert_eq!(r.block().epoch, 1);
        let ack = out.as_slice().iter().find(|f| PrivId::decode(f).unwrap().kind == Kind::Ack).unwrap();
        assert_eq!(decode_ack(&ack.data), (41, true, 1));
        // An invalid value is rejected.
        r.on_write(7, 0x77, 42, field::FULL_CHARGE_REQUEST_DAYS, 999, true);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 500, true, false, Some(2)), &mut out);
        let ack = out.as_slice().iter().find(|f| PrivId::decode(f).unwrap().kind == Kind::Ack).unwrap();
        assert_eq!(decode_ack(&ack.data).1, false);
    }

    #[test]
    fn a_writer_retries_until_acked_and_reports_once_synced() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        r.on_master_cfg(3, r.block().id());
        r.start_write(0, field::FULL_CHARGE_REQUEST_DAYS, 20);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, false, false, Some(3)), &mut out);
        assert_eq!(kinds(&out), [(Kind::Write, 3)]);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 100, false, false, Some(3)), &mut out);
        assert!(out.is_empty());
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, WRITE_RETRY, false, false, Some(3)), &mut out);
        assert_eq!(kinds(&out), [(Kind::Write, 3)]);
        let req = decode_write(&out.as_slice()[0].data).0;
        r.on_ack(req, true, 1);
        r.tick(&ctx(&t, 400, false, false, Some(3)), &mut FrameBuf::new());
        assert_eq!(r.take_result(), None, "not before its own block has it");
        let mut nb = r.block().with_field(2, 20).unwrap();
        nb.epoch = 1;
        for (i, f) in nb.frames(0x33, 3).iter().enumerate() {
            r.on_block_frame(3, 0x33, i as u8, &f.data, Some(3), false);
        }
        r.tick(&ctx(&t, 450, false, false, Some(3)), &mut FrameBuf::new());
        assert_eq!(r.take_result(), Some(WriteResult::Done { epoch: 1 }));
    }

    #[test]
    fn a_write_without_ack_times_out_and_a_second_is_busy() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        r.start_write(0, 2, 20);
        r.start_write(0, 2, 21);
        assert!(r.take_busy());
        assert_eq!(r.take_result(), None);
        r.tick(&ctx(&t, WRITE_TIMEOUT, false, false, Some(3)), &mut FrameBuf::new());
        assert_eq!(r.take_result(), Some(WriteResult::Timeout));
    }

    #[test]
    fn an_out_of_date_follower_asks_its_master() {
        // Any clock value, also past 2^31 (found by the simulator: a timer
        // that started at 0 never fired there).
        for t0 in [0u32, 0x9000_0000, u32::MAX - 100, u32::MAX - 300] {
            let t = BankTable::new();
            let mut r = Replica::new(1, None, 0);
            r.on_master_cfg(3, CfgPage { epoch: 9, crc: 1 });
            assert!(r.unsynced(false));
            let mut out = FrameBuf::new();
            r.tick(&ctx(&t, t0, false, false, Some(3)), &mut out);
            assert_eq!(kinds(&out), [(Kind::BlockReq, 3)]);
            let mut out = FrameBuf::new();
            r.tick(&ctx(&t, t0.wrapping_add(BLOCK_REQ_RETRY - 10), false, false, Some(3)), &mut out);
            assert!(out.is_empty());
            let mut out = FrameBuf::new();
            r.tick(&ctx(&t, t0.wrapping_add(BLOCK_REQ_RETRY), false, false, Some(3)), &mut out);
            assert_eq!(kinds(&out), [(Kind::BlockReq, 3)]);
        }
    }

    fn table_with(blocks: &[(u8, SystemBlock)], now: u32) -> BankTable {
        let mut t = BankTable::new();
        for (a, b) in blocks {
            let hb = Heartbeat { role: HbRole::Follower, rank_name: *a as u64, ..Heartbeat::default() };
            t.on_heartbeat(now, *a, *a as u16, &hb);
            t.on_page(now, *a, *a as u16, &PageData::Config(b.id()));
            t.on_page(now, *a, *a as u16, &PageData::System(b.sys()));
        }
        t
    }

    #[test]
    fn cold_start_picks_the_newest_block_of_the_majority_system() {
        let mut e7 = SystemBlock::defaults(5);
        e7.epoch = 7;
        let mut e8 = e7.with_field(2, 40).unwrap();
        e8.epoch = 8;
        let mut foreign = SystemBlock::defaults(9);
        foreign.epoch = 1000;
        // We (2) hold e7; packs 3 and 4 hold e7 and e8; 5 is foreign.
        let t = table_with(&[(2, e7), (3, e7), (4, e8), (5, foreign)], 0);
        let r = Replica::new(1, Some(e7), 0);
        let (target, sys, holder) = r.choose(&t, 0);
        assert_eq!((target, sys, holder), (e8.id(), 5, 4));
    }

    #[test]
    fn cold_start_ties_go_to_our_own_system() {
        let a = SystemBlock::defaults(5);
        let b = SystemBlock::defaults(6);
        let t = table_with(&[(2, a), (3, b)], 0);
        let r = Replica::new(1, Some(a), 0);
        assert_eq!(r.choose(&t, 0).1, 5);
        let r = Replica::new(1, Some(b), 0);
        assert_eq!(r.choose(&t, 0).1, 6);
    }

    #[test]
    fn a_cold_start_master_fetches_then_broadcasts() {
        let own = SystemBlock::defaults(5);
        let mut newer = own.with_field(2, 40).unwrap();
        newer.epoch = 3;
        let t = table_with(&[(2, own), (4, newer)], 0);
        let mut r = Replica::new(1, Some(own), 0);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, true, true, Some(2)), &mut out);
        assert_eq!(kinds(&out), [(Kind::BlockReq, 4)]);
        assert!(r.choosing());
        // While choosing it answers no requests.
        r.on_block_req(true, CfgPage::default());
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 10, true, false, Some(2)), &mut out);
        assert!(out.is_empty());
        for (i, f) in newer.frames(0x44, 4).iter().enumerate() {
            r.on_block_frame(4, 0x44, i as u8, &f.data, Some(2), true);
        }
        assert_eq!(*r.block(), newer);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 20, true, false, Some(2)), &mut out);
        assert_eq!(kinds(&out).iter().filter(|(k, _)| *k == Kind::Block).count(), 6);
    }

    #[test]
    fn a_failover_master_keeps_its_block() {
        let own = SystemBlock::defaults(5);
        let mut newer = own.with_field(2, 40).unwrap();
        newer.epoch = 3;
        let t = table_with(&[(2, own), (4, newer)], 0);
        let mut r = Replica::new(1, Some(own), 0);
        r.on_master_cfg(9, own.id()); // synced with the old master
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, true, true, Some(2)), &mut out);
        assert!(!r.choosing());
        assert!(!kinds(&out).iter().any(|(k, _)| *k == Kind::BlockReq), "no fetch");
        assert_eq!(*r.block(), own, "pack 4 gets ours instead");
    }

    #[test]
    fn the_master_ignores_a_request_from_a_pack_with_its_block() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        r.tick(&ctx(&t, 0, true, true, Some(2)), &mut FrameBuf::new());
        r.tick(&ctx(&t, 1000, true, false, Some(2)), &mut FrameBuf::new());
        r.on_block_req(true, r.block().id());
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 2000, true, false, Some(2)), &mut out);
        assert!(out.is_empty());
        r.on_block_req(true, CfgPage { epoch: 99, crc: 1 });
        r.tick(&ctx(&t, 3000, true, false, Some(2)), &mut out);
        assert_eq!(kinds(&out).iter().filter(|(k, _)| *k == Kind::Block).count(), 6);
    }

    #[test]
    fn the_master_pushes_its_block_to_a_follower_that_shows_another() {
        let own = SystemBlock::defaults(5);
        let mut old = own;
        old.epoch = 7;
        let mut r = Replica::new(1, Some(own), 0);
        let t0 = table_with(&[], 0);
        r.tick(&ctx(&t0, 0, true, true, Some(2)), &mut FrameBuf::new()); // broadcasts at 0
        // Pack 4's CONFIG page, after that broadcast, still shows its old block.
        let t = table_with(&[(4, old)], 500);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 600, true, false, Some(2)), &mut out);
        assert!(out.is_empty(), "not within PUSH_INTERVAL");
        r.tick(&ctx(&t, PUSH_INTERVAL, true, false, Some(2)), &mut out);
        assert_eq!(kinds(&out).iter().filter(|(k, _)| *k == Kind::Block).count(), 6);
        // A page older than that broadcast does not ask again.
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 2 * PUSH_INTERVAL + 10, true, false, Some(2)), &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn a_write_replaced_before_the_writer_saw_it_is_superseded() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        r.on_master_cfg(3, r.block().id());
        r.start_write(0, field::FULL_CHARGE_REQUEST_DAYS, 20);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, false, false, Some(3)), &mut out);
        let req = decode_write(&out.as_slice()[0].data).0;
        r.on_ack(req, true, 1);
        // The bank moved on: epoch 2 holds another value.
        let mut nb = r.block().with_field(2, 25).unwrap();
        nb.epoch = 2;
        for (i, f) in nb.frames(0x33, 3).iter().enumerate() {
            r.on_block_frame(3, 0x33, i as u8, &f.data, Some(3), false);
        }
        r.tick(&ctx(&t, 100, false, false, Some(3)), &mut FrameBuf::new());
        assert_eq!(r.take_result(), Some(WriteResult::Superseded { epoch: 1 }));
    }

    #[test]
    fn frame_0_alone_tells_a_follower_it_is_behind() {
        let mut r = Replica::new(1, None, 0);
        r.on_master_cfg(3, r.block().id());
        assert!(!r.unsynced(false));
        let mut nb = r.block().with_field(2, 25).unwrap();
        nb.epoch = 1;
        let f0 = nb.frames(0x33, 3)[0];
        r.on_block_frame(3, 0x33, 0, &f0.data, Some(3), false);
        assert!(r.unsynced(false));
    }

    #[test]
    fn a_follower_without_a_config_page_asks() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, false, false, Some(3)), &mut out);
        assert_eq!(kinds(&out), [(Kind::BlockReq, 3)]);
    }

    #[test]
    fn a_holder_answers_a_fetch() {
        let t = BankTable::new();
        let mut r = Replica::new(1, None, 0);
        r.on_block_req(false, CfgPage::default());
        let mut out = FrameBuf::new();
        r.tick(&ctx(&t, 0, false, false, Some(3)), &mut out);
        assert_eq!(kinds(&out).iter().filter(|(k, _)| *k == Kind::Block).count(), 6);
    }
}

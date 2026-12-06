//! The bank protocol: 2-16 packs in parallel on the inverter's CAN bus, or
//! on an RS485 bus between their link jacks (`link`).
//! The spec, with the reason for every number, is `DESIGN.md` next to this
//! file. Pure state machines: no hardware, no alloc, time passed in as a
//! wrapping `u32` in ms. The firmware drives it in bank mode (Modbus 0xA006,
//! `comms::can::bank_task`, `comms::can::bank_link`); `examples/bank_sim.rs`
//! drives it on a simulated bus with seeded faults.
//!
//! | Module | What |
//! |---|---|
//! | `frame` | CAN frames, the private 29-bit ID layout |
//! | `name` | the 64-bit NAME from the MCU UID and the serial |
//! | `status` | heartbeat and status page encodings, the pack's own values |
//! | `table` | the bank table: what every pack last said |
//! | `aggregate` | the bank values for the inverter, from the table |
//! | `claim` | address claim (J1939-81 style) |
//! | `election` | the sticky flying master |
//! | `sysconfig` | the replicated system block, the local pack block |
//! | `node` | one pack: all of the above behind `on_frame` and `tick` |
//! | `link` | the links under the node: `link::rs485` (framing, turns, echo) |
//! | `chain` | chain position from the parallel-link pins PD3-PD6 (hints for the claim and the election) |
//! | `chain_task` | its driver (hal, the one hardware module here): TIM2's 1 ms interrupt on the pins |

pub mod frame;
pub mod name;
pub mod status;
pub mod table;
pub mod aggregate;
pub mod claim;
pub mod election;
pub mod sysconfig;
pub mod node;
pub mod link;
pub mod chain;
#[cfg(feature = "hal")]
pub mod chain_task;

/// The lowest pack address.
pub const ADDR_MIN: u8 = 1;
/// The highest pack address: 16 packs, as C's multi-pack mode.
pub const ADDR_MAX: u8 = 16;
/// Number of addresses (and table entries).
pub const ADDR_COUNT: usize = (ADDR_MAX - ADDR_MIN + 1) as usize;
/// The source address of a pack without one (its cannot-claim frame).
pub const ADDR_NULL: u8 = 0xFE;
/// "No master" in a heartbeat.
pub const NO_MASTER: u8 = 0xFF;

/// The protocol's times in ms (`DESIGN.md`, "Summary of the numbers"):
/// CAN's. A node runs on a [`Timing`]: [`Timing::CAN`] (these), or an RS485
/// link's, scaled to its heartbeat period (`link::rs485::Params::timing`).
pub mod timing {
    /// Heartbeat period.
    pub const HB_PERIOD: u32 = 200;
    /// A pack without a heartbeat for this long is offline (5 periods).
    pub const PACK_TIMEOUT: u32 = 1000;
    /// No master heartbeat for this long: the master is lost.
    pub const MASTER_TIMEOUT: u32 = 1000;
    /// No 0x351 for this long before a takeover (the inverter cycle is 1 s).
    pub const INV_SILENT: u32 = 1500;
    /// A follower's heartbeat this recent that names a master vetoes a takeover.
    pub const WITNESS: u32 = 250;
    /// Takeover delay per better-ranked candidate.
    pub const STAGGER: u32 = 150;
    /// A master is settled after this long; between two masters a settled
    /// one beats a new one (after the inverter, before the NAME), so a pack
    /// that took over by mistake (a lossy receiver, a takeover just before
    /// a heal) gives the role back.
    pub const SETTLED: u32 = 3000;
    /// Heartbeats a new master sends at once, and their spacing.
    pub const BURST: u8 = 3;
    pub const BURST_GAP: u32 = 50;
    /// Listen before claiming an address.
    pub const ADDR_LISTEN: u32 = 600;
    /// J1939-81's claim contention window.
    pub const CLAIM_WAIT: u32 = 250;
    /// A loser waits this long for the other contenders' claims (they arrive
    /// within a few frame times) before it picks its next address.
    pub const LOSE_SETTLE: u32 = 20;
    /// Contenders' claims are remembered this long (the losers' spreading).
    pub const CONTENDER_KEEP: u32 = CLAIM_WAIT + 100;
    /// After the claim, before the pack ranks itself as a candidate.
    pub const ELECT_LISTEN: u32 = 400;
    /// An address without frames for this long is free for a new claim.
    pub const ADDR_STALE: u32 = 2000;
    /// A pack that cannot claim tries again after this.
    pub const CANNOT_CLAIM_RETRY: u32 = 5000;
    /// At most one defending claim per this (frames from our address).
    pub const DEFEND_MIN: u32 = 100;
    /// The inverter is heard: 0x305/0x307 with no gap longer than this ...
    pub const INV_GAP: u32 = 2500;
    /// ... for at least this long.
    pub const INV_STABLE: u32 = 3000;
    /// A master without the inverter for this long is pre-empted by a
    /// follower that hears it.
    pub const PREEMPT: u32 = 5000;
    /// A stale pack's limits stay in the bank's minimum for this long.
    pub const GRACE: u32 = 10_000;
    /// An online pack's LIMITS page older than this counts as none (0 A
    /// with its FET on): 5 pages lost in a row.
    pub const LIMITS_MAX_AGE: u32 = 2000;
    /// A master that hears 0x351 from no master it knows yields when another
    /// one follows at least this much later (within `INV_SILENT`) and no
    /// heartbeat named the sender meanwhile: a foreign BMS repeats its 0x351
    /// every second; a stray one from a master that just yielded does not
    /// come again. More than a heartbeat period.
    pub const FOREIGN_CONFIRM: u32 = 300;
    /// A follower out of date asks for the block again after this.
    pub const BLOCK_REQ_RETRY: u32 = 500;
    /// The master broadcasts the block at most this often.
    pub const BLOCK_MIN_INTERVAL: u32 = 250;
    /// The master sends its block again, at most this often, while a
    /// follower's CONFIG page shows another one (a follower that missed
    /// both the broadcast and the master's CONFIG pages).
    pub const PUSH_INTERVAL: u32 = 1000;
    /// A write is sent again after this without an ack ...
    pub const WRITE_RETRY: u32 = 300;
    /// ... and given up after this.
    pub const WRITE_TIMEOUT: u32 = 3000;
    /// A cold-start master waits this long at most for every pack's config pages.
    pub const COLD_WAIT: u32 = 2500;
    /// A cold-start fetch is tried this often, this many times.
    pub const FETCH_RETRY: u32 = 600;
    pub const FETCH_TRIES: u8 = 3;
}

/// The times a node runs on (ms, the meaning of each in [`timing`]) and the
/// addresses it may claim. All packs of a bank use the same: they follow
/// from the link (`DESIGN.md`, "Links").
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Timing {
    pub hb_period: u32,
    /// The master's heartbeat period (CAN: `hb_period`; RS485 at 19200
    /// with many slots: shorter, `link::rs485::Params::master_hb_ms`).
    pub master_hb: u32,
    pub pack_timeout: u32,
    pub master_timeout: u32,
    pub inv_silent: u32,
    pub witness: u32,
    pub stagger: u32,
    pub settled: u32,
    pub burst: u8,
    pub burst_gap: u32,
    pub addr_listen: u32,
    pub claim_wait: u32,
    pub lose_settle: u32,
    pub contender_keep: u32,
    pub elect_listen: u32,
    pub addr_stale: u32,
    pub cannot_claim_retry: u32,
    pub defend_min: u32,
    pub inv_gap: u32,
    pub inv_stable: u32,
    pub preempt: u32,
    pub grace: u32,
    pub limits_max_age: u32,
    pub foreign_confirm: u32,
    pub block_req_retry: u32,
    pub block_min_interval: u32,
    pub push_interval: u32,
    pub write_retry: u32,
    pub write_timeout: u32,
    pub cold_wait: u32,
    pub fetch_retry: u32,
    pub fetch_tries: u8,
    /// Addresses `ADDR_MIN..=addrs` may be claimed: 16 on CAN, the RS485
    /// link's slots.
    pub addrs: u8,
    /// A heartbeat from our own address counts as its sender's claim (it
    /// carries the whole NAME). On RS485 two holders of one address send in
    /// the same turn and collide: they seldom hear each other's claim, but
    /// the first heartbeat one of them hears settles it. Off on CAN (its
    /// frames arbitrate; the defending claim settles it).
    pub hb_is_claim: bool,
}

impl Timing {
    /// The CAN link's: the constants of [`timing`], 16 addresses.
    pub const CAN: Timing = {
        use timing::*;
        Timing {
            hb_period: HB_PERIOD,
            master_hb: HB_PERIOD,
            pack_timeout: PACK_TIMEOUT,
            master_timeout: MASTER_TIMEOUT,
            inv_silent: INV_SILENT,
            witness: WITNESS,
            stagger: STAGGER,
            settled: SETTLED,
            burst: BURST,
            burst_gap: BURST_GAP,
            addr_listen: ADDR_LISTEN,
            claim_wait: CLAIM_WAIT,
            lose_settle: LOSE_SETTLE,
            contender_keep: CONTENDER_KEEP,
            elect_listen: ELECT_LISTEN,
            addr_stale: ADDR_STALE,
            cannot_claim_retry: CANNOT_CLAIM_RETRY,
            defend_min: DEFEND_MIN,
            inv_gap: INV_GAP,
            inv_stable: INV_STABLE,
            preempt: PREEMPT,
            grace: GRACE,
            limits_max_age: LIMITS_MAX_AGE,
            foreign_confirm: FOREIGN_CONFIRM,
            block_req_retry: BLOCK_REQ_RETRY,
            block_min_interval: BLOCK_MIN_INTERVAL,
            push_interval: PUSH_INTERVAL,
            write_retry: WRITE_RETRY,
            write_timeout: WRITE_TIMEOUT,
            cold_wait: COLD_WAIT,
            fetch_retry: FETCH_RETRY,
            fetch_tries: FETCH_TRIES,
            addrs: ADDR_MAX,
            hb_is_claim: false,
        }
    };
}

impl Default for Timing {
    fn default() -> Self {
        Timing::CAN
    }
}

/// Milliseconds from `then` to `now` on the wrapping clock.
#[inline]
pub fn age(now: u32, then: u32) -> u32 {
    now.wrapping_sub(then)
}

/// `now` is at or past `t` (they are less than 24 days apart).
#[inline]
pub fn reached(now: u32, t: u32) -> bool {
    (now.wrapping_sub(t) as i32) >= 0
}

/// The table index of a pack address (any of the 16).
#[inline]
pub fn index(addr: u8) -> Option<usize> {
    (ADDR_MIN..=ADDR_MAX).contains(&addr).then(|| (addr - ADDR_MIN) as usize)
}

/// The address of a table index.
#[inline]
pub fn addr_of(index: usize) -> u8 {
    ADDR_MIN + index as u8
}

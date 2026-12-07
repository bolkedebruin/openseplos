//! The bank protocol (`src/bank/`) on a simulated CAN bus with seeded
//! faults: layer 1 of the multi-pack test plan (`TODO.md`). Every step of
//! 10 ms checks the invariants of `src/bank/DESIGN.md`; a violation is
//! printed with its seed and time, so `--seed S` replays it.
//!
//!   cargo bank-sim [seeds] [first-seed] [--threads N] [--nodes N]
//!                  [--long HOURS] [--load] [--seed S] [--verbose]
//!                  [--rs485 BAUD [--slots N] [--no-echo] [--pc|--pc-one|--pc-all] [--cold]
//!                   [--gx-all]] [--attack fake|fake-claim|write|noise|dup]
//!
//! (Flags that take no value go after the seed counts: `--pc 300` would
//! read 300 as the flag's value.)
//!
//! - **Bus.** 500 kbit/s, one or two segments (a split). Arbitration by ID
//!   (a standard frame beats an extended one with its base), frame time with
//!   exact bit stuffing. Every node except the sender receives a frame. A
//!   frame needs an ACK: a node alone gets none, goes error-passive and its
//!   frames wait until they expire. Two nodes sending one ID with different
//!   data in one arbitration collide: an error-active loser destroys both
//!   frames (both retry, TEC += 8), an error-passive one loses its own. TEC
//!   past 255 is a bus-off.
//! - **Nodes.** Each with its own clock (offset, skew ±300 ppm, tick jitter
//!   ±1 ms, some starting near the u32 wrap), a TX queue with per-kind
//!   lifetimes (the driver drops stale frames), an RX FIFO with processing
//!   delay. Masters run a stand-in of the CAN task: 20 inverter frames in
//!   50 ms slots, from the bank values, starting with 0x351 and 0x35A.
//! - **The GX.** Sends 0x305 and 0x307 once a second, takes the keepalives
//!   (0x351, 0x355, 0x356, 0x35A), drops the battery after 5.05 s of silence.
//! - **Faults** (seeded): per-receiver drops, bursts, delays, duplicates;
//!   reboots (address and block kept), long power-offs, power-on order;
//!   bus splits and heals; bus-off; the GX going and coming, heard by some
//!   packs only; settings writes, also concurrent ones; packs that join with
//!   a duplicate address, a newer or a foreign block.
//! - **`--rs485 BAUD`** (`[--slots N] [--no-echo] [--pc | --pc-one |
//!   --pc-all] [--cold]`): the bank on UART4 instead (`bank::link::rs485`,
//!   every pack its own `Mac`, fed as the firmware's Modbus task feeds it:
//!   each chunk cut by the real `bus::next_piece`, bank pieces to the `Mac`,
//!   a UART error too, every piece to the pack's own `bus::Watch` and the
//!   non-bank ones to its `Coexist`; the node on a `PauseClock` the watch's
//!   update hold stops, as the bank task runs it). Half
//!   duplex at the baud's byte time; overlapping bursts garble every byte
//!   they share, for every receiver, the senders' echo included; no ACK;
//!   a receiver that misses a burst sees it garbled. Each pack wakes for its
//!   turn and processes what it hears with the executor's latency
//!   (measured in the emulator: 78 % < 0.5 ms, 99.98 % < 2 ms, a 10-25 ms
//!   stall now and then). Faults: as above, bus-off replaced by noise on a
//!   segment and a pack stuck transmitting; the GX is on one pack's own CAN2
//!   (the cable moves as a fault); only a master that hears the inverter
//!   there sends it frames. `--no-echo`: transceivers that do not hear
//!   themselves (a collision shows as bytes heard while sending). A garbled
//!   chunk is a UART error or garbage bytes, even odds.
//! - **`--pc`**: the PC tools on the bus. batlog as `tools/batlog` (4ed6bfa)
//!   runs it: each second the first pack and one other in turn, three reads
//!   each 20 ms apart, PACK_GAP_S (0.05 s; env `BANK_SIM_PACK_GAP_MS`)
//!   between the two, a 500 ms timeout; `--pc-one`: one pack per second;
//!   `--pc-all`: every pack (batlog before 4ed6bfa). The addressed pack
//!   replies after its 4-10 ms, once its own burst has left, and drops a
//!   read it cannot start within 90 ms. As faults: a BMS-Studio burst (20-60
//!   reads 20-50 ms apart) and, on a whole bus at rest with no other fault
//!   meanwhile, an UpdateBMS session: half the time a hush first (FC10
//!   0x1518 = 0 to address 0), FC10 0x1519 to a pack, which restarts into
//!   its bootloader; the PC talks to it at 19200 for 8-30 s (128 bytes every
//!   100 ms); half the time another pack restarts meanwhile. Checks: no
//!   bank burst into an update a pack has heard; no PC transaction within
//!   the bank's hold garbled by a bank burst (`pc-disturbed`); no batlog
//!   poll start garbled by a pack that expected it within its lead's margin
//!   (`pc-batlog`); during an update, for packs that heard it: no takeover
//!   from a master still there (`update-takeover`, a pre-emption by the
//!   inverter's pack excepted), no master losing a pack while paused
//!   (`update-offline`), the updated pack dropped (`update-target`), no
//!   pack that stayed claiming again (`update-reclaim`). Counts: garbled
//!   poll starts, late replies, bursts of packs unaware of an update,
//!   holds that noise started (`noise_holds`).
//! - **`--gx-all`**: every pack's CAN2 reaches the GX (an installer's CAN
//!   harness over the inverter jacks, the emulator hub's wiring): any
//!   master reaches the inverter, and the GX losing the battery while an
//!   eligible pack is there is a violation, as on CAN.
//! - **`--cold`**: every pack starts within 1 ms (a new bank for even
//!   seeds, saved addresses for odd), no faults: the time to a full bank
//!   (every pack claimed, one master counting them all); none in 55 s is a
//!   violation (`cold-no-bank`). With `--no-inv` the GX stays off until
//!   the quiet phase: no pack hears an inverter.
//! - **`--chain`**: the packs wired in a pulse chain (`bank::chain`, its
//!   own logic, every pack stepped at 1 ms in lockstep, each reading the
//!   previous ms's drives) in a random order: a fifth of the seeds with a
//!   link cut at boot (for good, or until 10-40 s; two tops), unpowered
//!   packs (flags kept and line released, flags kept and line clamped
//!   low, or no wires), the GX on the top pack half the time (RS485), and
//!   as a fault a cable cut for 2-15 s. Half the reboots (and of the
//!   restarts during an update) are resets, the updated pack's start too:
//!   no power-on, the address it had first. Checks: the consistent chain
//!   in use true to the wires (`chain-false`), the master with INV when an
//!   eligible pack has it (`chain-inv`), outside pauses, and with `--cold`
//!   on a whole chain without an inverter the top the first master
//!   (`chain-cold-top`); counts: claims at the position, masters at the
//!   top, addresses = positions at the end, `--cold` the master at a full
//!   bank (top / INV / other), consistent-looking halves of a cut chain.
//!   `BANK_SIM_CHAIN_WHOLE=1`: no cut at boot. The verbose log shows each
//!   pack's chain check as it changes.
//! - **`--attack KIND`** (CAN only; no other faults, `AttackKind`): `fake`
//!   (1-3 packs that never claim send heartbeats with both FETs on and a
//!   300 A LIMITS page; the bank checks count real packs only), `fake-claim`
//!   (the same, claiming every 5 s; with `--chain` the chain bounds them),
//!   `write` (WRITEs to the master from an address nobody holds, toggling a
//!   field: `config`), `noise` (windows of 4-10 s with 12-22 % of the frames
//!   destroyed, TEC + 8 each: a master yielding while error-passive is
//!   `noise-yield`), `dup` (two packs with one NAME: a master that lets
//!   the bank charge 3 s after both hold an address is `dup-charging`; the
//!   other checks of the bank values are off, their pages mix).

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;

use openseplos::bank::aggregate::BankValues;
use openseplos::bank::election::{Role, YieldReason};
use openseplos::bank::frame::{inverter, Frame, Kind, PrivId};
use openseplos::bank::node::{CanState, Event, Inputs, Node, Persisted};
use openseplos::bank::status::{alarm, Limits, PackStatus, Page, PageData};
use openseplos::bank::sysconfig::{field, system_id_for, PackBlock, Replaced, SystemBlock, WriteResult};
use openseplos::bank::link::rs485::{Coexist, Mac, Params, PauseClock, BURST_MAX};
use openseplos::comms::modbus::bus::Watch;
use openseplos::comms::modbus::crc::modbus_crc16;
use openseplos::bank::Timing;
use openseplos::bank::chain::{Chain, ChainInfo, Drive as ChainDrive, Pins as ChainPins, Status as ChainStatus};
use openseplos::bank::node::ChainCheck;

// ---------------------------------------------------------------------------
// Bounds the invariants check (ms)
// ---------------------------------------------------------------------------

/// Two masters in one segment for longer than this is a violation.
const DUAL_MAX_MS: u64 = 1000;
/// A segment with an eligible pack but no master for longer than this.
const NO_MASTER_MAX_MS: u64 = 5000;
/// Two live packs with one address in one segment.
const ADDR_DUP_MAX_MS: u64 = 1000;
/// Power-on (or the end of a disruption) to a claimed address.
const SETTLE_MAX_MS: u64 = 5000;
/// Address changes of one node within 30 s.
const OSC_MAX: usize = 3;
/// After a heal: exactly one master within this.
const HEAL_ONE_MASTER_MS: u64 = 2000;
/// Every stable pack of a segment holds its master's block within this.
const CONVERGE_MAX_MS: u64 = 5000;

// ---------------------------------------------------------------------------
// Randomness
// ---------------------------------------------------------------------------

/// splitmix64.
#[derive(Clone)]
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// lo..=hi.
    fn range(&mut self, lo: u64, hi: u64) -> u64 {
        lo + self.next() % (hi - lo + 1)
    }
    fn f(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn chance(&mut self, p: f64) -> bool {
        self.f() < p
    }
    fn pick<T: Copy>(&mut self, v: &[T]) -> T {
        v[self.next() as usize % v.len()]
    }
}

// ---------------------------------------------------------------------------
// CAN frame timing
// ---------------------------------------------------------------------------

const BIT_US: u64 = 2;

/// Bits on the wire: SOF to CRC with stuffing, then CRC delimiter, ACK
/// slot and delimiter, EOF and the 3-bit interframe space.
fn frame_bits(f: &Frame) -> u64 {
    let mut bits = [false; 128];
    let mut n = 0usize;
    macro_rules! push {
        ($b:expr, $bits:expr) => {{
            $bits[n] = $b;
            n += 1;
        }};
    }
    push!(false, bits);
    if f.ext {
        for i in (18..29).rev() {
            push!(f.id >> i & 1 != 0, bits);
        }
        push!(true, bits); // SRR
        push!(true, bits); // IDE
        for i in (0..18).rev() {
            push!(f.id >> i & 1 != 0, bits);
        }
        push!(false, bits); // RTR
        push!(false, bits); // r1
        push!(false, bits); // r0
    } else {
        for i in (0..11).rev() {
            push!(f.id >> i & 1 != 0, bits);
        }
        push!(false, bits); // RTR
        push!(false, bits); // IDE
        push!(false, bits); // r0
    }
    for i in (0..4).rev() {
        push!(f.len >> i & 1 != 0, bits);
    }
    for b in &f.data[..f.len as usize] {
        for i in (0..8).rev() {
            push!(b >> i & 1 != 0, bits);
        }
    }
    let mut crc: u16 = 0;
    for &b in &bits[..n] {
        let next = b ^ (crc >> 14 & 1 != 0);
        crc = (crc << 1) & 0x7FFF;
        if next {
            crc ^= 0x4599;
        }
    }
    for i in (0..15).rev() {
        push!(crc >> i & 1 != 0, bits);
    }
    let (mut stuff, mut last, mut run) = (0u64, !bits[0], 0);
    for &b in &bits[..n] {
        if b == last {
            run += 1;
        } else {
            last = b;
            run = 1;
        }
        if run == 5 {
            stuff += 1;
            last = !b;
            run = 1;
        }
    }
    n as u64 + stuff + 1 + 2 + 7 + 3
}

/// Worst-case bits of an 8-byte frame (for the report).
fn worst_bits(ext: bool) -> u64 {
    if ext {
        160
    } else {
        135
    }
}

// ---------------------------------------------------------------------------
// Statistics
// ---------------------------------------------------------------------------

#[derive(Default, Clone)]
struct Dist(Vec<u64>);

impl Dist {
    fn add(&mut self, v: u64) {
        self.0.push(v);
    }
    fn merge(&mut self, o: &Dist) {
        self.0.extend_from_slice(&o.0);
    }
    fn line(&mut self, name: &str, unit: &str) -> String {
        if self.0.is_empty() {
            return format!("  {name:<34} (none)");
        }
        self.0.sort_unstable();
        let p = |q: f64| self.0[((self.0.len() - 1) as f64 * q).round() as usize];
        format!(
            "  {name:<34} n={:<8} p50={:<6} p90={:<6} p99={:<6} p99.9={:<6} max={} {unit}",
            self.0.len(),
            p(0.5),
            p(0.9),
            p(0.99),
            p(0.999),
            self.0[self.0.len() - 1]
        )
    }
}

macro_rules! counters {
    ($($name:ident),* $(,)?) => {
        #[derive(Default, Clone)]
        struct Cov { $($name: u64,)* }
        impl Cov {
            fn merge(&mut self, o: &Cov) { $(self.$name += o.$name;)* }
            fn lines(&self) -> Vec<String> { vec![$(format!("  {:<34} {}", stringify!($name), self.$name),)*] }
        }
    };
}

counters!(
    seeds,
    sim_seconds,
    frames_sent,
    frames_delivered,
    drops,
    duplicates,
    delayed,
    collisions_destroyed,
    collisions_passive,
    identical_merges,
    no_ack_stalls,
    tx_expired,
    tx_aborted,
    tx_queue_full,
    bus_off_collision,
    injected_reboot,
    injected_power_off,
    injected_master_kill,
    injected_bus_off,
    injected_split,
    heals,
    gx_off,
    gx_deaf_changes,
    drop_bursts,
    late_joiners,
    joins_newer_block,
    joins_foreign_block,
    joins_dup_address,
    clock_near_wrap,
    claims_contended,
    address_changes,
    cannot_claim,
    became_master,
    yield_better_master,
    yield_limits,
    yield_lost,
    takeovers_after_loss,
    pre_emptions,
    writes,
    writes_concurrent,
    write_done,
    write_superseded,
    write_rejected,
    write_timeout,
    write_busy,
    config_replaced_foreign,
    config_replaced_newer,
    config_replaced_conflict,
    cold_start_fetch,
    duplicate_name,
    gx_battery_lost,
    gx_battery_lost_no_pack,
    invisible_pack_steps,
    bank_checks_limited,
    bank_checks_limited_added,
    bank_checks_limited_zero,
    dual_master_windows,
    dual_master_long_in_outage,
    heal_checks,
    rs_bursts,
    rs_collisions,
    rs_echo_missing,
    rs_garbled,
    rs_deferred_turns,
    rs_skipped_turns,
    rs_expired,
    rs_noise,
    rs_stuck,
    rs_gx_moves,
    rs_conflicts,
    rs_inverter_frames,
    rs_inverter_unwired,
    rs_passive_steps,
    rs_blocked_steps,
    rs_busoff_steps,
    pc_transactions,
    pc_failed,
    pc_failed_by_bank,
    pc_failed_first,
    pc_batlog_polls,
    pc_batlog_starts_garbled,
    pc_studio_bursts,
    pc_updates,
    pc_bank_in_update,
    pc_bank_in_update_unaware,
    false_update_signs,
    noise_holds,
    chain_cut_at_boot,
    chain_cuts,
    chain_consistent,
    chain_tops,
    chain_count,
    chain_not_ready,
    chain_top_master,
    chain_addr_is_pos,
    chain_addr_not_pos,
    chain_claim_pos,
    chain_claim_other,
    chain_claim_no_pos,
    chain_noinv_master_steps,
    chain_full_master_top,
    chain_full_master_inv,
    chain_full_master_other,
    chain_coincidence,
    noise_holds_fresh,
    upd_pauses,
    upd_restarts,
    upd_checks,
    pc_late_replies,
    attack_fake_entries,
    attack_writes,
    attack_noise_windows,
    attack_noise_destroyed,
    attack_noise_passive_steps,
    attack_noise_gx_lost,
    attack_noise_busoff_yields,
    attack_dup_checks,
    attack_follower_blocks,
    attack_chain_bound_checks,
    master_steps,
    master_steps_lost_ccl0,
    master_steps_duplicate,
);

#[derive(Default)]
struct Stats {
    cov: Cov,
    settle: Dist,
    election_cold: Dist,
    /// `--cold`: power-on (all within 1 ms) to a full bank.
    full_bank: Dist,
    /// Two live packs on one address: how long.
    dup_window: Dist,
    election_failover: Dist,
    failover_gap: Dist,
    dual_window: Dist,
    converge: Dist,
    load_permille: Dist,
    load_peak_permille: Dist,
    pc_load_permille: Dist,
    violations: Vec<String>,
    violation_kinds: std::collections::BTreeMap<String, u64>,
}

impl Stats {
    fn merge(&mut self, o: &Stats) {
        self.cov.merge(&o.cov);
        self.settle.merge(&o.settle);
        self.election_cold.merge(&o.election_cold);
        self.full_bank.merge(&o.full_bank);
        self.dup_window.merge(&o.dup_window);
        self.election_failover.merge(&o.election_failover);
        self.failover_gap.merge(&o.failover_gap);
        self.dual_window.merge(&o.dual_window);
        self.converge.merge(&o.converge);
        self.load_permille.merge(&o.load_permille);
        self.load_peak_permille.merge(&o.load_peak_permille);
        self.pc_load_permille.merge(&o.pc_load_permille);
        if self.violations.len() < 60 {
            self.violations.extend(o.violations.iter().take(60 - self.violations.len()).cloned());
        }
        for (k, v) in &o.violation_kinds {
            *self.violation_kinds.entry(k.clone()).or_default() += v;
        }
    }
}

// ---------------------------------------------------------------------------
// The simulated world
// ---------------------------------------------------------------------------

const GX: usize = usize::MAX;
const STEP_US: u64 = 10_000;

#[derive(Clone, Copy)]
struct Tx {
    frame: Frame,
    queued: u64,
    ttl: u64,
    inverter: bool,
}

/// A pack's true values: random walks with protection events.
#[derive(Clone)]
struct Truth {
    s: PackStatus,
    ccl_target: u16,
    dcl_target: u16,
    chg_off_until: u64,
    dis_off_until: u64,
    alarm_until: u64,
    /// Charging through its current limiter until then (the charge FET off).
    lim_until: u64,
}

struct SNode {
    name: u64,
    persisted: Persisted,
    pack: PackBlock,
    node: Option<Node>,
    up_since: u64,
    /// The end of the last disruption (power-on, bus-off, segment change).
    stable_since: u64,
    offset_ms: u32,
    ppm: i64,
    next_tick: u64,
    tx: Vec<Tx>,
    rx: VecDeque<(u64, Frame)>,
    rx_last: u64,
    /// Every frame delivered (the bus self-test).
    rx_log: Option<Vec<Frame>>,
    tec: u32,
    /// The link state the node got at its last tick.
    last_link: CanState,
    busoff_until: u64,
    busoff_latched: bool,
    segment: u8,
    deaf: bool,
    drop_p: f64,
    burst_from: u64,
    burst_until: u64,
    burst_p: f64,
    max_delay_us: u64,
    // The CAN task stand-in.
    role: Role,
    master_since: u64,
    inv_next: u64,
    inv_slot: usize,
    bank: BankValues,
    // Truth and history.
    truth: Truth,
    sent_limits: VecDeque<(u64, Limits)>,
    /// The charge current (0.1 A) of its MEAS pages, as sent.
    sent_current: VecDeque<i16>,
    last_hb_tx: Option<u64>,
    /// Writes for the next ticks (one per tick), and those without a result.
    pending_write: VecDeque<(u8, u16)>,
    open_writes: VecDeque<WriteRec>,
    addr: Option<u8>,
    /// The last address claimed (an oscillation is a change of it).
    last_claimed: Option<u8>,
    /// The first heartbeat sent since power-on.
    hb_since: Option<u64>,
    addr_changes: VecDeque<u64>,
    behind_since: Option<u64>,
    behind_reported: bool,
    claimed_once: bool,
    /// The node's INV flag at its last tick, and when it was last false.
    inv: bool,
    inv_false_at: u64,
    inv_true_at: u64,
    settle_reported: bool,
    power_back: Option<u64>,
    seed_boot: u32,
    // The RS485 link.
    mac: Option<Mac>,
    offset_us: u32,
    /// Its next poll (sim µs), for the local target `mac_target`.
    mac_wake: u64,
    mac_target: Option<u32>,
    /// What its UART heard, handed over at its time.
    rs_rx: VecDeque<RxItem>,
    /// The bus watch (`comms::modbus::bus`, as `heard`) and the bank's
    /// share of UART4.
    coexist: Coexist,
    watch: Watch,
    /// The node's clock (an update's pause stops it) and when the last
    /// pause ended.
    pause: PauseClock,
    pause_end: u64,
    /// When the last pause began (sim µs).
    paused_at: u64,
    /// The pack an update or a reset went to, until it talks again.
    left: Option<u8>,
    /// The chain check last logged (`--verbose`).
    chain_raw: Option<ChainCheck>,
    /// The next start is not a power-on (an update's bootloader, a reset):
    /// the claim keeps the address it had before the chain position.
    warm_start: bool,
    /// Its consistent chain disagrees with the wires since (`check_chain`).
    chain_wrong_since: Option<u64>,
    chain_wrong_reported: bool,
    /// Our Modbus reply on the wire until (and whether it is the 0x1519
    /// write's).
    reply_end: Option<(u64, bool)>,
    /// Our burst on the wire ends.
    tx_end: Option<u64>,
}

impl SNode {
    fn local_us(&self, t: u64) -> u32 {
        let us = (t as i128 * (1_000_000 + self.ppm as i128) / 1_000_000) as u64;
        self.offset_us.wrapping_add(us as u32)
    }

    /// The pack's wall clock, ms: the link, its `Coexist` and the bus
    /// watch run on it.
    fn wall(&self, t: u64) -> u32 {
        let ms = (t as i128 * (1_000_000 + self.ppm as i128) / 1_000_000_000) as u64;
        self.offset_ms.wrapping_add(ms as u32)
    }

    /// The node's clock, ms: the wall clock less an update's pauses.
    fn local(&self, t: u64) -> u32 {
        self.pause.now(self.wall(t))
    }

    fn live(&self, t: u64) -> bool {
        self.node.is_some() && t >= self.busoff_until
    }

    fn can_state(&self, t: u64) -> CanState {
        if let Some(m) = &self.mac {
            return m.state(self.wall(t));
        }
        if self.busoff_latched || t < self.busoff_until {
            CanState::BusOff
        } else if self.tec >= 128 {
            CanState::Passive
        } else {
            CanState::Active
        }
    }
}

struct InFlight {
    end: u64,
    frame: Frame,
    senders: Vec<usize>,
    ok: bool,
}

struct Bus {
    busy_until: u64,
    flight: Option<InFlight>,
    /// No ACK possible: the number of live attachments then. The stall
    /// lasts while that number stays.
    stalled: Option<usize>,
    busy_us: u64,
    window_busy: u64,
    window_start: u64,
    peak_permille: u64,
}

/// One transmission on the RS485 wire.
struct Wire {
    /// The sender (NOISE: noise or a stuck transmitter; PC: the PC tool).
    node: usize,
    start: u64,
    end: u64,
    bytes: Vec<u8>,
    /// A Modbus frame: its transaction (the PC's request, a pack's reply, a
    /// bootloader frame); None: a bank burst or noise.
    modbus: Option<Mb>,
}

/// What a Modbus-side wire is.
#[derive(Clone, Copy, Debug)]
enum Mb {
    /// The PC's request `tx` for address `addr`; `update`: FC10 0x1519.
    Request { tx: u32 },
    Reply { tx: u32 },
    /// The PC talking to a bootloader (at 19200 whatever the bus runs).
    Boot,
}

const PC: usize = usize::MAX - 2;

/// A chunk a pack's UART4 read returned (the bytes until the line went
/// idle, or a full buffer), handed over at `at`: the Modbus task cuts it
/// into pieces (`bus::next_piece`), bank pieces go to the `Mac`, the rest
/// to the bus watch. `err`: a UART error, the bytes lost.
struct RxItem {
    at: u64,
    bytes: Vec<u8>,
    err: bool,
}

/// One PC transaction.
#[derive(Clone, Copy, Default)]
struct PcTx {
    batlog: bool,
    /// The first request after a silence (a tool's new session).
    first: bool,
    failed: bool,
    by_bank: bool,
    done: bool,
    /// The first request of a batlog poll.
    poll_start: bool,
}

/// The PC tools on UART4 (`--pc`): batlog polling once a second (three
/// FC04/FC01 transactions, 20 ms apart), BMS-Studio bursts and UpdateBMS
/// sessions as faults.
struct PcSim {
    seg: usize,
    /// batlog polls every pack each second, not one in turn.
    mode: PcMode,
    next_poll: u64,
    polls: u32,
    /// Requests to send: (address, reply bytes, update, batlog).
    /// Requests to send: (address, which read, the 0x1519 write, batlog's,
    /// a pause before it µs).
    queue: VecDeque<(u8, usize, bool, bool, u64)>,
    /// The transaction waiting for its reply, until when.
    wait: Option<(u32, u64)>,
    next_send: u64,
    last_activity: u64,
    rr: usize,
    txs: Vec<PcTx>,
    /// A bootloader session: the pack in it, until when, the next frame.
    boot: Option<(usize, u64, u64)>,
    update_from: Option<u64>,
    update_to: u64,
    /// Replies due: (at, pack, tx, bytes, the 0x1519 write's).
    replies: Vec<(u64, usize, u32, usize, bool)>,
    /// The poll count when a Studio burst or an update last broke the
    /// period (u32::MAX during an update).
    polls_at_disruption: u32,
    /// The 0x1519 request's transaction.
    update_tx: Option<u32>,
    /// The next request starts a poll.
    poll_started: bool,
    /// The pause before the next request, µs.
    next_gap: u64,
    /// The pack in its bootloader (an update's target).
    upd_target: Option<usize>,
    /// A "hush" (FC10 0x1518 = 0 to address 0) holds the bank until then.
    hush_until: u64,
    /// The update's checks run until then; no other fault meanwhile.
    upd_until: u64,
    /// Another pack restarts then, during the bootloader session.
    upd_reboot: Option<u64>,
    /// When the packs heard the 0x1519: the masters and the members (with
    /// an address, up) then.
    upd_masters: Vec<usize>,
    /// (master, pack it counted) when the 0x1519 came.
    upd_members: Vec<(usize, usize)>,
    upd_reported: bool,
    /// (master, packs online it reported when its pause began).
    upd_online: Vec<(usize, u8)>,
}

impl PcSim {
    /// From the 0x1519 request (and 20 ms for the packs to take it) to the
    /// end of the bootloader session: no bank burst may start.
    fn update_window(&self, t: u64) -> bool {
        self.update_from.is_some_and(|f| t >= f && t <= self.update_to)
    }

    /// Runs where the PC's own sessions break the hold rules' premises.
    fn excused(&self, t: u64) -> bool {
        self.boot.is_some() || self.update_window(t)
    }
}

/// Transmissions that ran into each other without an idle byte between:
/// one burst for every receiver.
struct Cluster {
    start: u64,
    end: u64,
    wires: Vec<Wire>,
    /// Delivered up to here: a receiver's DMA read returns when its buffer
    /// is full (`RX_BUF` bytes), not only at the idle line.
    taken: u64,
}

/// The firmware's receive buffer (`bank_task`): a longer burst (noise, a
/// stuck transmitter) arrives in pieces of this size.
const RX_BUF: u64 = 128;

const NOISE: usize = usize::MAX - 1;

struct Rs {
    p: Params,
    t: Timing,
    echo: bool,
    byte_us: u64,
    cluster: [Option<Cluster>; 2],
    /// The pack whose CAN2 the GX is wired to.
    gx_pack: usize,
    /// `--gx-all`: every pack's CAN2 reaches the GX (an installer's CAN
    /// harness over the inverter jacks; the emulator hub's wiring).
    gx_all: bool,
    busy_us: [u64; 2],
    /// The GX pack fit (on, claimed, link active, hearing the GX) since.
    gx_fit_since: Option<u64>,
    /// The GX side changed (on, off, the cable moved, its pack on or off).
    gx_event_at: u64,
    /// A UART error goes to the `Mac` (as `modbus::task` does); with env
    /// `BANK_SIM_FORWARD` garbage pieces too (the task drops them).
    forward_foreign: bool,
    /// Line time of bank bursts and of the PC tools' frames (with the
    /// packs' replies), segment 0; the bank's busiest 1 s window.
    bank_busy_us: u64,
    pc_busy_us: u64,
    bank_window: (u64, u64),
    bank_peak_permille: u64,
}

struct Gx {
    on: bool,
    segment: u8,
    next_tx: u64,
    tx: Vec<Tx>,
    service: bool,
    last_keepalive: u64,
    /// A gap being measured: (its start, an eligible pack throughout).
    gap: Option<(u64, bool)>,
    eligible_since: Option<u64>,
}

/// `--attack KIND`: a red-team scenario on CAN, with no other faults
/// (`DESIGN.md`, "What is not guaranteed").
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum AttackKind {
    /// 1-3 fake packs at unused addresses from 8 s: heartbeats (both FETs
    /// on, no master, not eligible) and a LIMITS page (300 A) every 200 ms,
    /// never a claim. Checks: the bank's CCL against the real packs only.
    Fake,
    /// The same with a claim at once and every 5 s (a forger that runs the
    /// claim protocol too): only the chain (`--chain`) bounds it.
    FakeClaim,
    /// From 8 s a WRITE to the master every 300 ms from an address no pack
    /// holds (no claim, no heartbeat), toggling the full-charge request
    /// days. Check: the master's block changes only by real writes.
    Write,
    /// Noise on the bus: from 8 s, windows of 4-10 s in which 12-22 % of
    /// the frames are destroyed (an error frame, the senders' TEC + 8):
    /// every sender goes error-passive. Check: no master yields while
    /// error-passive (not bus-off).
    Noise,
    /// Two packs with one NAME (packs 0 and 1, at two addresses). Check:
    /// no master lets the bank charge (CCL 0) once both held an address
    /// for 3 s.
    Dup,
}

impl AttackKind {
    fn parse(s: &str) -> Option<AttackKind> {
        Some(match s {
            "fake" => AttackKind::Fake,
            "fake-claim" => AttackKind::FakeClaim,
            "write" => AttackKind::Write,
            "noise" => AttackKind::Noise,
            "dup" => AttackKind::Dup,
            _ => return None,
        })
    }
}

struct Attack {
    kind: AttackKind,
    rng: Rng,
    next: u64,
    /// The fake packs: (address, NAME).
    fakes: Vec<(u8, u64)>,
    next_claim: u64,
    write_src: Option<u8>,
    req: u16,
    toggle: bool,
    noise_until: u64,
    noise_p: f64,
    next_noise: u64,
    gx_lost: bool,
    dup_since: Option<u64>,
    dup_reported: bool,
}

impl Attack {
    fn noise(&self, t: u64) -> bool {
        t < self.noise_until
    }
}

#[derive(Clone, Copy)]
struct WriteRec {
    field: u8,
    value: u16,
    at: u64,
    valid: bool,
}

struct Sim<'a> {
    seed: u64,
    rng: Rng,
    bus_rng: Rng,
    pack_rng: Rng,
    t: u64,
    end: u64,
    fault_end: u64,
    nodes: Vec<SNode>,
    gx: Gx,
    bus: [Bus; 2],
    split_until: Option<u64>,
    dup_p: f64,
    fault_rate: f64,
    writes: Vec<WriteRec>,
    stats: &'a mut Stats,
    verbose: bool,
    // Invariant state, per segment.
    dual_since: [Option<u64>; 2],
    dual_reported: [bool; 2],
    no_master_since: [Option<u64>; 2],
    no_master_reported: [bool; 2],
    had_master: [bool; 2],
    first_power: u64,
    cold_measured: bool,
    all_at_once: bool,
    addr_dup_since: Vec<(u8, u8, u64, bool)>,
    heal_check_at: Option<u64>,
    heal_again: bool,
    /// RS485: a jam (noise, a stuck transmitter) on the segment until then.
    jam_until: [u64; 2],
    /// `--cold`: every pack starts within 1 ms; the time to a full bank.
    cold: Option<u64>,
    full_at: Option<u64>,
    /// `--chain`: the chain wires.
    chain: Option<ChainModel>,
    chain_noinv_since: Option<u64>,
    chain_noinv_reported: bool,
    /// The chain check each node last reported.
    /// The last heal: packs of the other segment did not hear the PC's
    /// transaction under way.
    last_heal: u64,
    last_fault: u64,
    converge_start: [Option<(u64, openseplos::bank::status::CfgPage)>; 2],
    master_block_ok_until: Vec<u64>,
    /// `--attack`.
    attack: Option<Attack>,
    rs: Option<Rs>,
    rs_rng: Rng,
    pc: Option<PcSim>,
    /// The invariants' bounds (ms): CAN's, scaled to the link's period.
    b_dual: u64,
    b_no_master: u64,
    /// How long a write may take to reach the master (its retries until
    /// `write_timeout`), µs.
    write_window: u64,
    b_addr_dup: u64,
    b_settle: u64,
    b_heal: u64,
    b_converge: u64,
}

/// The RS485 link of a run: baud, slots, echo.
#[derive(Clone, Copy)]
struct RsCfg {
    baud: u32,
    slots: u8,
    echo: bool,
    /// PC tools on the bus; batlog polling every pack.
    pc: bool,
    gx_all: bool,
    pc_mode: PcMode,
}

/// The chain wires (`--chain`, `bank::chain`): the packs port to port in
/// a random order (`order[0]` the top), each pack's `Chain` stepped every
/// 1 ms in lockstep (pins from the others' previous drive), lines
/// wired-AND, the flags per link. An unpowered pack's ground still pulls
/// the flags or not, and clamps its lines low or not, per seed.
struct ChainModel {
    order: Vec<usize>,
    chains: Vec<Option<Chain>>,
    drive: Vec<ChainDrive>,
    info: Vec<ChainInfo>,
    /// Per link k (`order[k]` above `order[k + 1]`): cut until (sim µs).
    cut_until: Vec<u64>,
    flags_when_off: bool,
    lines_low_when_off: bool,
    /// Stepped up to this sim ms.
    ms: u64,
    /// No cut at boot.
    whole_at_boot: bool,
}

impl ChainModel {
    fn linked(&self, k: usize, t: u64) -> bool {
        t >= self.cut_until[k]
    }
}

/// How the simulated batlog polls (`--pc`, `--pc-one`, `--pc-all`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PcMode {
    Batlog,
    One,
    All,
}

/// The executor's latency for a wake-up or a received burst (µs), as the
/// emulator measured it (a 1 ms timer: 78 % < 0.5 ms, 18 % < 1 ms, 99.98 %
/// < 2 ms, 2 stalls of 12-25 ms a minute).
fn latency(r: &mut Rng) -> u64 {
    let x = r.f();
    if x < 0.78 {
        r.range(0, 500)
    } else if x < 0.96 {
        r.range(500, 1000)
    } else if x < 0.998 {
        r.range(1000, 2000)
    } else if x < 0.9998 {
        r.range(2000, 5000)
    } else {
        r.range(10_000, 25_000)
    }
}

fn status_frames_kind_ttl(f: &Frame) -> u64 {
    match PrivId::decode(f).map(|i| i.kind) {
        Some(Kind::Claim) => 250_000,
        Some(Kind::Heartbeat) | Some(Kind::Status) => 200_000,
        _ => 500_000,
    }
}

/// The inverter slots of the CAN task stand-in (Victron: 20 × 50 ms).
const SLOTS: [u16; 20] = [
    0x351, 0x35A, 0x355, 0x356, 0x35E, 0x35F, 0x370, 0x371, 0x372, 0x373, 0x374, 0x375, 0x376, 0x377, 0x379, 0x37E,
    0x380, 0x381, 0x382, 0x383,
];

fn inverter_frame(id: u16, v: &BankValues) -> Frame {
    let mut d = [0u8; 8];
    let w = |d: &mut [u8; 8], i: usize, x: u16| d[i..i + 2].copy_from_slice(&x.to_le_bytes());
    match id {
        0x351 => {
            w(&mut d, 0, v.cvl_10mv / 10);
            w(&mut d, 2, v.ccl_da);
            w(&mut d, 4, v.dcl_da);
            w(&mut d, 6, 480);
        }
        0x35A => {
            w(&mut d, 0, v.alarms);
            w(&mut d, 2, v.protections);
        }
        0x355 => {
            w(&mut d, 0, v.soc_permille / 10);
            w(&mut d, 2, v.soh_permille / 10);
        }
        0x356 => {
            w(&mut d, 0, v.voltage_10mv);
            w(&mut d, 2, v.current_da.clamp(i16::MIN as i32, i16::MAX as i32) as i16 as u16);
            w(&mut d, 4, v.temp_max.value as u16);
        }
        0x372 => {
            w(&mut d, 0, v.online as u16);
            w(&mut d, 2, v.blocking_charge as u16);
            w(&mut d, 4, v.blocking_discharge as u16);
            w(&mut d, 6, v.offline as u16);
        }
        0x373 => {
            w(&mut d, 0, v.cell_min.value as u16);
            w(&mut d, 2, v.cell_max.value as u16);
        }
        _ => d = *b"Seplos  ",
    }
    Frame::std(id, d)
}

impl<'a> Sim<'a> {
    fn new(seed: u64, n: usize, duration_s: u64, stats: &'a mut Stats, verbose: bool, long: bool, rs: Option<RsCfg>) -> Self {
        let (pc, pc_mode) = (rs.is_some_and(|c| c.pc), rs.map_or(PcMode::Batlog, |c| c.pc_mode));
        let mut rng = Rng(seed ^ 0xB4A7_5EED);
        let t0 = 0u64;
        // Power-on: all at once, staggered, or mixed with late joiners.
        let mode = rng.range(0, 9);
        let fault_end = if long { duration_s * 1_000_000 } else { (duration_s - 15) * 1_000_000 };
        let init = rng.range(0, 9); // initial persisted state
        let base_drop = match rng.range(0, 9) {
            0..=2 => 0.0,
            3..=8 => rng.f() * 0.05,
            _ => 0.05 + rng.f() * 0.10,
        };
        let max_delay = if rng.chance(0.2) { 30_000 } else { 2_000 };
        let names: Vec<u64> = (0..n).map(|_| rng.next() | 1).collect();
        let system = system_id_for(names[0] ^ 0x55);
        let mut bank_block = SystemBlock::defaults(system);
        bank_block.epoch = rng.range(0, 50) as u32;
        let mut addrs: Vec<u8> = (1..=16).collect();
        for i in (1..addrs.len()).rev() {
            addrs.swap(i, rng.range(0, i as u64) as usize);
        }
        let mut nodes = Vec::new();
        for (i, &name) in names.iter().enumerate() {
            let mut persisted = Persisted::default();
            match init {
                // Fresh packs.
                0..=2 => {}
                // A commissioned bank.
                3..=7 => {
                    persisted = Persisted { address: Some(addrs[i]), block: Some(bank_block) };
                }
                // Messy: duplicate addresses, newer and foreign blocks.
                _ => {
                    let a = if rng.chance(0.3) && i > 0 { addrs[i - 1] } else { addrs[i] };
                    let mut b = bank_block;
                    if rng.chance(0.25) {
                        b = b.with_field(field::FULL_CHARGE_REQUEST_DAYS, rng.range(0, 365) as u16).unwrap();
                        b.epoch += 1;
                        stats.cov.joins_newer_block += 1;
                    } else if rng.chance(0.15) {
                        b = SystemBlock { system_id: system_id_for(name), epoch: 900, ..b };
                        stats.cov.joins_foreign_block += 1;
                    }
                    if a != addrs[i] {
                        stats.cov.joins_dup_address += 1;
                    }
                    persisted = Persisted { address: Some(a), block: Some(b) };
                }
            }
            let up = match mode {
                0..=3 => rng.range(0, 50_000),
                4..=6 => rng.range(0, 8_000_000),
                _ => {
                    if rng.chance(0.25) {
                        stats.cov.late_joiners += 1;
                        rng.range(10_000_000, fault_end.min(40_000_000))
                    } else {
                        rng.range(0, 50_000)
                    }
                }
            };
            let near_wrap = rng.chance(0.2);
            if near_wrap {
                stats.cov.clock_near_wrap += 1;
            }
            let offset_ms = if near_wrap { u32::MAX - rng.range(0, 40_000) as u32 } else { rng.next() as u32 };
            let pack = PackBlock {
                cell_ov_mv: rng.range(3600, 3750) as u16,
                cell_uv_mv: rng.range(2500, 2900) as u16,
                charge_oc_da: rng.range(500, 2500) as u16,
                capacity_dah: rng.range(1000, 3000) as u16,
                ..PackBlock::default()
            };
            let cap = pack.capacity_dah;
            let truth = Truth {
                s: PackStatus {
                    cvl_10mv: rng.range(5400, 5700) as u16,
                    ccl_da: 1000,
                    dcl_da: 1000,
                    voltage_10mv: 5300,
                    soc_permille: rng.range(50, 950) as u16,
                    soh_permille: rng.range(800, 1000) as u16,
                    capacity_dah: cap,
                    cell_min_mv: 3300,
                    cell_max_mv: 3320,
                    temp_min_dc: 200,
                    temp_max_dc: 250,
                    charge_on: true,
                    discharge_on: true,
                    ..PackStatus::default()
                },
                ccl_target: 1000,
                dcl_target: 1000,
                chg_off_until: 0,
                dis_off_until: 0,
                alarm_until: 0,
                lim_until: 0,
            };
            nodes.push(SNode {
                name,
                persisted,
                pack,
                node: None,
                up_since: 0,
                stable_since: 0,
                offset_ms,
                ppm: rng.range(0, 600) as i64 - 300,
                next_tick: u64::MAX,
                tx: Vec::new(),
                rx: VecDeque::new(),
                rx_last: 0,
                rx_log: None,
                tec: 0,
                last_link: CanState::Active,
                busoff_until: 0,
                busoff_latched: false,
                segment: 0,
                deaf: false,
                // One pack in ten has a worse receiver (up to 30 %).
                drop_p: base_drop * if rng.chance(0.1) { 2.0 } else { 1.0 },
                burst_from: 0,
                burst_until: 0,
                burst_p: 0.0,
                max_delay_us: max_delay,
                role: Role::Listen,
                master_since: 0,
                inv_next: u64::MAX,
                inv_slot: 0,
                bank: BankValues::default(),
                truth,
                sent_limits: VecDeque::new(),
                sent_current: VecDeque::new(),
                last_hb_tx: None,
                pending_write: VecDeque::new(),
                open_writes: VecDeque::new(),
                addr: None,
                last_claimed: None,
                hb_since: None,
                addr_changes: VecDeque::new(),
                behind_since: None,
                behind_reported: false,
                claimed_once: false,
                inv: false,
                inv_false_at: 0,
                inv_true_at: 0,
                settle_reported: false,
                power_back: Some(t0 + up),
                seed_boot: rng.next() as u32,
                mac: None,
                offset_us: offset_ms.wrapping_mul(1000),
                mac_wake: u64::MAX,
                mac_target: None,
                rs_rx: VecDeque::new(),
                tx_end: None,
                coexist: Coexist::default(),
                watch: Watch::new(),
                pause: PauseClock::default(),
                pause_end: 0,
                paused_at: 0,
                left: None,
                warm_start: false,
                chain_raw: None,
                chain_wrong_since: None,
                chain_wrong_reported: false,
                reply_end: None,
            });
        }
        let first_power = nodes.iter().filter_map(|n| n.power_back).min().unwrap_or(0);
        let gx_on = !rng.chance(0.1);
        let bus = || Bus { busy_until: 0, flight: None, stalled: None, busy_us: 0, window_busy: 0, window_start: 0, peak_permille: 0 };
        let master_block_ok_until = vec![0; n];
        let mut rs_rng = Rng(seed ^ 0x485);
        let rs = rs.map(|c| {
            let p = Params::new(c.baud, c.slots);
            Rs {
                p,
                t: p.timing(),
                echo: c.echo,
                byte_us: p.byte_us as u64,
                cluster: [None, None],
                gx_pack: rs_rng.range(0, n as u64 - 1) as usize,
                gx_all: c.gx_all,
                busy_us: [0, 0],
                gx_fit_since: None,
                gx_event_at: 0,
                forward_foreign: std::env::var_os("BANK_SIM_FORWARD").is_some(),
                bank_busy_us: 0,
                pc_busy_us: 0,
                bank_window: (0, 0),
                bank_peak_permille: 0,
            }
        });
        // The bounds scale with the heartbeat period (CAN's is 200 ms).
        let f = rs.as_ref().map_or(1.0, |r| r.t.hb_period as f64 / 200.0);
        let scaled = |ms: u64| (ms as f64 * f) as u64;
        // The phases of a takeover (master timeout 5 P, the election's
        // listen 2 P, stagger 1.5 P, witness 1.25 P: about 10 P) grow with
        // the period, the rest of CAN's bound does not.
        let b_listen_extra = rs.as_ref().map_or(0, |r| (r.t.addr_listen as u64).saturating_sub(3 * r.t.hb_period as u64));
        let write_window = rs.as_ref().map_or(7_000_000, |r| 7_000_000u64.max((r.t.write_timeout + 2 * r.t.hb_period) as u64 * 1000));
        let b_no_master = NO_MASTER_MAX_MS + rs.as_ref().map_or(0, |r| 10 * (r.t.hb_period as u64).saturating_sub(200));
        let pc = (rs.is_some() && pc).then(|| PcSim {
            seg: 0,
            mode: pc_mode,
            next_poll: 2_000_000,
            polls: 0,
            queue: VecDeque::new(),
            wait: None,
            next_send: 0,
            last_activity: 0,
            rr: 0,
            txs: Vec::new(),
            boot: None,
            update_from: None,
            update_to: 0,
            replies: Vec::new(),
            polls_at_disruption: 0,
            update_tx: None,
            poll_started: false,
            next_gap: 0,
            upd_target: None,
            hush_until: 0,
            upd_until: 0,
            upd_reboot: None,
            upd_masters: Vec::new(),
            upd_members: Vec::new(),
            upd_reported: false,
            upd_online: Vec::new(),
        });
        Sim {
            rs,
            rs_rng,
            pc,
            b_dual: scaled(DUAL_MAX_MS),
            b_no_master,
            write_window,
            b_addr_dup: scaled(ADDR_DUP_MAX_MS),
            // The RS485 listen after a start (2.5 s) is longer than 3 P.
            b_settle: scaled(SETTLE_MAX_MS) + b_listen_extra,
            b_heal: scaled(HEAL_ONE_MASTER_MS),
            b_converge: scaled(CONVERGE_MAX_MS),
            seed,
            bus_rng: Rng(seed ^ 0xB05),
            pack_rng: Rng(seed ^ 0x9AC),
            rng,
            t: t0,
            end: duration_s * 1_000_000,
            fault_end,
            nodes,
            gx: Gx {
                on: gx_on,
                segment: 0,
                next_tx: 300_000,
                tx: Vec::new(),
                service: false,
                last_keepalive: 0,
                gap: None,
                eligible_since: None,
            },
            bus: [bus(), bus()],
            split_until: None,
            dup_p: if rng_dup(seed) { 0.003 } else { 0.0 },
            fault_rate: if long { 1.0 / 120.0 } else { 0.25 },
            writes: Vec::new(),
            stats,
            verbose,
            dual_since: [None; 2],
            dual_reported: [false; 2],
            no_master_since: [None; 2],
            no_master_reported: [false; 2],
            had_master: [false; 2],
            first_power,
            cold_measured: false,
            all_at_once: mode <= 3,
            addr_dup_since: Vec::new(),
            heal_check_at: None,
            heal_again: false,
            jam_until: [0, 0],
            cold: None,
            full_at: None,
            chain: None,
            chain_noinv_since: None,
            chain_noinv_reported: false,
            attack: None,
            last_heal: 0,
            last_fault: 0,
            converge_start: [None; 2],
            master_block_ok_until,
        }
    }

    /// `--chain`: the packs in a chain, in a random order; one seed in five
    /// starts with a cable cut (a chain cut at boot: two tops), plugged
    /// later or never; the GX on the top in half the seeds.
    fn make_chain(&mut self, seed: u64) {
        let n = self.nodes.len();
        let mut r = Rng(seed ^ 0xC4A1);
        let mut order: Vec<usize> = (0..n).collect();
        for k in (1..n).rev() {
            order.swap(k, r.range(0, k as u64) as usize);
        }
        let mut cut_until = vec![0u64; n.saturating_sub(1)];
        let mut cut_whole = true;
        if n > 2 && r.chance(0.2) && std::env::var_os("BANK_SIM_CHAIN_WHOLE").is_none() {
            let k = r.range(0, n as u64 - 2) as usize;
            cut_until[k] = if r.chance(0.5) { u64::MAX } else { r.range(10_000_000, 40_000_000) };
            self.stats.cov.chain_cut_at_boot += 1;
            cut_whole = false;
        }
        if let Some(rs) = self.rs.as_mut() {
            if r.chance(0.5) {
                rs.gx_pack = order[0];
            }
        }
        // A chained pack waits up to 5 s for its position before it claims.
        let listen = self.rs.as_ref().map_or(Timing::CAN.addr_listen, |r| r.t.addr_listen) as u64;
        self.b_settle += (openseplos::bank::claim::CHAIN_WAIT_MS as u64).saturating_sub(listen);
        let unpowered = r.range(0, 2);
        self.chain = Some(ChainModel {
            order,
            chains: vec![None; n],
            drive: vec![ChainDrive::default(); n],
            info: vec![ChainInfo::OFF; n],
            cut_until,
            // An unpowered pack (bank-chain): its flags kept and its line
            // released, the flags kept and the line clamped low, or no
            // wires at all (grounds isolated). Nobody knows which is real.
            flags_when_off: unpowered < 2,
            lines_low_when_off: unpowered == 1,
            ms: 0,
            whole_at_boot: cut_whole,
        });
    }

    /// The chain up to now, 1 ms steps.
    fn chain_advance(&mut self) {
        let t = self.t;
        let Some(c) = self.chain.as_mut() else { return };
        let n = self.nodes.len();
        let to = t / 1000;
        while c.ms < to {
            let m = c.ms;
            let tus = m * 1000;
            let powered: Vec<bool> = (0..n).map(|i| self.nodes[i].node.is_some()).collect();
            let mut pins = vec![ChainPins::default(); n];
            for (k, &i) in c.order.iter().enumerate() {
                if !powered[i] {
                    continue;
                }
                let mut p = ChainPins { up: c.drive[i].up, down: c.drive[i].down, ..ChainPins::default() };
                if k > 0 && c.linked(k - 1, tus) {
                    let a = c.order[k - 1];
                    p.above = powered[a] || c.flags_when_off;
                    p.up |= if powered[a] { c.drive[a].down } else { c.lines_low_when_off };
                }
                if k + 1 < n && c.linked(k, tus) {
                    let b = c.order[k + 1];
                    p.below = powered[b] || c.flags_when_off;
                    p.down |= if powered[b] { c.drive[b].up } else { c.lines_low_when_off };
                }
                pins[i] = p;
            }
            for i in 0..n {
                let now = self.nodes[i].wall(tus);
                match (&mut c.chains[i], powered[i]) {
                    (Some(ch), true) => {
                        c.drive[i] = ch.step(now, pins[i]);
                        c.info[i] = ch.info();
                    }
                    (slot @ None, true) => {
                        *slot = Some(Chain::new(now));
                    }
                    (slot, false) => {
                        *slot = None;
                        c.drive[i] = ChainDrive::default();
                        c.info[i] = ChainInfo::OFF;
                    }
                }
            }
            c.ms += 1;
        }
    }

    /// A consistent chain as pack `i` sees it, against the wires: the packs
    /// with an address on its segment, in their physical order, are the
    /// `count` positions 1..n the wires give them now, the first at `top`.
    fn chain_true(&self, i: usize, top: u8, count: u8) -> bool {
        let Some(c) = self.chain.as_ref() else { return true };
        let s = self.chain_members(i);
        s.len() == count as usize
            && s.first().is_some_and(|&j| self.nodes[j].addr == Some(top))
            && s.iter().enumerate().all(|(k, &j)| c.info[j].position == Some(k as u8 + 1) && c.info[j].count == Some(count))
    }

    /// The packs with an address on pack `i`'s segment, in physical order.
    fn chain_members(&self, i: usize) -> Vec<usize> {
        let Some(c) = self.chain.as_ref() else { return Vec::new() };
        let seg = self.nodes[i].segment;
        c.order.iter().copied().filter(|&j| self.nodes[j].node.is_some() && self.nodes[j].addr.is_some() && self.nodes[j].segment == seg).collect()
    }

    /// Not true, but every pack's position and count as the wires give
    /// them now and the top a top: two parts of a cut chain whose online
    /// packs happen to fit (each part's others not yet in the bank). The
    /// check cannot tell (DESIGN.md, "The chain position"); counted.
    fn chain_coincidence(&self, i: usize, top: u8, count: u8) -> bool {
        let Some(c) = self.chain.as_ref() else { return false };
        let s = self.chain_members(i);
        let mut seen = 0u32;
        s.len() == count as usize
            && s.iter().all(|&j| {
                let p = c.info[j].position.unwrap_or(0);
                let fresh = c.info[j].status == ChainStatus::Ready && c.info[j].count == Some(count) && p >= 1 && seen & 1 << p == 0;
                seen |= 1 << p;
                fresh && (self.nodes[j].addr != Some(top) || c.info[j].top)
            })
    }

    /// `--cold`: no faults; every pack (a new bank for even seeds, one with
    /// its addresses saved for odd ones) starts within 1 ms of 100 ms.
    fn make_cold(&mut self, seed: u64) {
        self.fault_rate = 1e-9;
        self.dup_p = 0.0;
        self.gx.on = true;
        let start = 100_000;
        for k in 0..self.nodes.len() {
            let jitter = self.rng.range(0, 1_000);
            let n = &mut self.nodes[k];
            n.power_back = Some(start + jitter);
            if seed % 2 == 0 {
                n.persisted = Persisted::default();
            }
        }
        self.cold = Some(start);
    }

    fn violation(&mut self, kind: &str, msg: String) {
        let line = format!("seed {} t={:.3}s [{}] {}", self.seed, self.t as f64 / 1e6, kind, msg);
        if self.verbose {
            println!("VIOLATION {line}");
        }
        if self.stats.violations.len() < 60 {
            self.stats.violations.push(line);
        }
        *self.stats.violation_kinds.entry(kind.to_string()).or_default() += 1;
    }

    fn log(&self, msg: impl FnOnce() -> String) {
        if self.verbose {
            println!("{:>9.3} {}", self.t as f64 / 1e6, msg());
        }
    }

    // ----- power -----

    fn power_on(&mut self, i: usize) {
        let t = self.t;
        self.rs_account(i);
        if let Some(r) = self.rs.as_mut().filter(|r| r.gx_pack == i) {
            r.gx_event_at = t;
        }
        let n = &mut self.nodes[i];
        // A new start: no pause carried over from before.
        n.pause = PauseClock::default();
        n.chain_wrong_since = None;
        n.chain_wrong_reported = false;
        n.paused_at = 0;
        n.pause_end = 0;
        let local = n.local(t);
        match &self.rs {
            None => {
                n.node = Some(Node::new(local, n.name, n.persisted, n.pack, n.seed_boot));
                if !std::mem::take(&mut n.warm_start) {
                    n.node.as_mut().unwrap().after_power_on();
                }
            }
            Some(r) => {
                n.node = Some(Node::with_timing(local, n.name, n.persisted, n.pack, n.seed_boot, r.t));
                if !std::mem::take(&mut n.warm_start) {
                    n.node.as_mut().unwrap().after_power_on();
                }
                n.mac = Some(Mac::new(r.p, n.local_us(t), n.seed_boot ^ n.name as u32));
                n.coexist = Coexist::new(&r.p);
                n.watch = Watch::new();
                // `main`: `bus::share::share_uart4`.
                n.watch.bank_shares();
                n.pause = PauseClock::default();
                n.left = None;
                n.reply_end = None;
                n.mac_wake = u64::MAX;
                n.mac_target = None;
                n.rs_rx.clear();
                n.tx_end = None;
            }
        }
        n.seed_boot = n.seed_boot.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        n.up_since = t;
        n.stable_since = t;
        n.next_tick = t + self.rng.range(0, 10_000);
        n.tx.clear();
        n.rx.clear();
        n.tec = 0;
        n.busoff_until = 0;
        n.busoff_latched = false;
        n.role = Role::Listen;
        n.inv_next = u64::MAX;
        n.addr = None;
        n.settle_reported = false;
        n.hb_since = None;
        n.power_back = None;
        self.unstall();
        let pb = self.nodes[i].persisted.block.map(|b| (b.epoch, b.crc(), b.fields[2]));
        self.log(|| format!("power on #{i} (block {pb:?})"));
    }

    /// A pack's link counters into the run's (at power-off and the end).
    fn rs_account(&mut self, i: usize) {
        if let Some(m) = self.nodes[i].mac.take() {
            let c = &mut self.stats.cov;
            c.rs_collisions += m.stats.collisions as u64;
            c.rs_echo_missing += m.stats.echo_missing as u64;
            c.rs_garbled += m.stats.garbled as u64;
            c.rs_deferred_turns += m.stats.busy_turns as u64;
            c.rs_skipped_turns += m.stats.skipped_turns as u64;
            c.rs_expired += m.stats.expired as u64;
        }
    }

    fn power_off(&mut self, i: usize, back_at: Option<u64>) {
        self.rs_account(i);
        let t = self.t;
        if let Some(r) = self.rs.as_mut().filter(|r| r.gx_pack == i) {
            r.gx_event_at = t;
        }
        let n = &mut self.nodes[i];
        n.node = None;
        n.mac = None;
        n.mac_wake = u64::MAX;
        n.rs_rx.clear();
        n.tx_end = None;
        n.tx.clear();
        n.rx.clear();
        n.role = Role::Listen;
        n.inv_next = u64::MAX;
        n.next_tick = u64::MAX;
        n.addr = None;
        n.pending_write.clear();
        n.open_writes.clear();
        n.power_back = back_at;
        self.unstall();
        self.log(|| format!("power off #{i}"));
    }

    fn unstall(&mut self) {
        for b in &mut self.bus {
            b.stalled = None;
        }
    }

    // ----- faults -----

    fn inject(&mut self) {
        let t = self.t;
        let n = self.nodes.len();
        let live: Vec<usize> = (0..n).filter(|i| self.nodes[*i].node.is_some()).collect();
        self.last_fault = t;
        if self.chain.is_some() && self.rng.chance(0.12) {
            // A cable cut while running, plugged 2-15 s later.
            let c = self.chain.as_mut().unwrap();
            if !c.cut_until.is_empty() {
                let k = self.rng.range(0, c.cut_until.len() as u64 - 1) as usize;
                c.cut_until[k] = c.cut_until[k].max(t + self.rng.range(2_000_000, 15_000_000));
                self.stats.cov.chain_cuts += 1;
                self.log(|| format!("chain cable {k} cut"));
            }
            return;
        }
        if self.pc.as_ref().is_some_and(|p| t < p.upd_until) {
            // An update runs: its checks see only it (and its planned
            // restart of another pack).
            return;
        }
        if self.pc.is_some() && self.rng.chance(0.2) {
            self.pc_fault();
            return;
        }
        let kind = self.rng.range(0, 99);
        match kind {
            0..=19 => {
                // Reboot.
                if let Some(&i) = live.get(self.rng.range(0, live.len().max(1) as u64 - 1) as usize) {
                    let down = self.rng.range(100_000, 3_000_000);
                    self.stats.cov.injected_reboot += 1;
                    // A reset half the time (not a power-on), from the
                    // pack's own seed: the run's random stream unchanged.
                    self.nodes[i].warm_start = self.nodes[i].seed_boot >> 7 & 1 == 1;
                    self.power_off(i, Some(t + down));
                }
            }
            20..=29 => {
                // Kill the master.
                let m: Vec<usize> = live.iter().copied().filter(|i| self.nodes[*i].role == Role::Master).collect();
                if let Some(&i) = m.first() {
                    let down = if self.rng.chance(0.5) { self.rng.range(200_000, 2_000_000) } else { self.rng.range(5_000_000, 15_000_000) };
                    self.stats.cov.injected_master_kill += 1;
                    self.power_off(i, Some(t + down));
                }
            }
            30..=34 => {
                if let Some(&i) = live.get(self.rng.range(0, live.len().max(1) as u64 - 1) as usize) {
                    self.stats.cov.injected_power_off += 1;
                    let back = t + self.rng.range(10_000_000, 20_000_000);
                    self.power_off(i, Some(back));
                }
            }
            35..=46 if self.rs.is_some() => {
                // Noise on a segment, or a pack stuck transmitting.
                let seg = self.rng.range(0, 1) as usize;
                let stuck = self.rng.chance(0.3);
                let d = if stuck { self.rng.range(500_000, 3_000_000) } else { self.rng.range(30_000, 500_000) };
                let byte = self.rs.as_ref().unwrap().byte_us;
                let src = if stuck { live.first().copied().filter(|&i| self.nodes[i].segment as usize == seg).unwrap_or(NOISE) } else { NOISE };
                if stuck {
                    self.stats.cov.rs_stuck += 1;
                } else {
                    self.stats.cov.rs_noise += 1;
                }
                let n = (d / byte) as usize;
                let bytes: Vec<u8> = (0..n).map(|_| self.rs_rng.next() as u8).collect();
                // As noise: garbage for everyone (a stuck driver's bytes too).
                self.rs_start(seg, Wire { node: NOISE, start: t, end: t + n as u64 * byte, bytes, modbus: None });
                self.jam_until[seg] = self.jam_until[seg].max(t + d);
                self.last_fault = self.last_fault.max(t + d);
                let _ = src;
                self.log(|| format!("{} on segment {seg} for {} ms", if stuck { "stuck transmitter" } else { "noise" }, d / 1000));
            }
            35..=46 => {
                if let Some(&i) = live.get(self.rng.range(0, live.len().max(1) as u64 - 1) as usize) {
                    let d = if self.rng.chance(0.7) { self.rng.range(20_000, 1_500_000) } else { self.rng.range(1_500_000, 4_000_000) };
                    self.stats.cov.injected_bus_off += 1;
                    let nd = &mut self.nodes[i];
                    nd.busoff_until = t + d;
                    nd.busoff_latched = true;
                    nd.tx.clear();
                    nd.rx.clear();
                    self.unstall();
                    self.log(|| format!("bus-off #{i} for {} ms", d / 1000));
                }
            }
            47..=58 => {
                if self.split_until.is_none() && n >= 2 {
                    let heal = t + self.rng.range(500_000, 10_000_000);
                    self.split_until = Some(heal);
                    if self.rs.is_some() {
                        self.no_master_since = [None; 2];
                    }
                    self.stats.cov.injected_split += 1;
                    let mut any = [false; 2];
                    for i in 0..n {
                        let s = self.rng.range(0, 1) as u8;
                        self.nodes[i].segment = s;
                        any[s as usize] = true;
                    }
                    if !any[1] {
                        self.nodes[n - 1].segment = 1;
                    }
                    if !any[0] {
                        self.nodes[0].segment = 0;
                    }
                    self.gx.segment = self.rng.range(0, 1) as u8;
                    for i in 0..n {
                        self.nodes[i].stable_since = t;
                        self.nodes[i].rx.clear();
                    }
                    for b in &mut self.bus {
                        if let Some(f) = b.flight.take() {
                            b.busy_until = f.end;
                        }
                    }
                    self.unstall();
                    self.log(|| "split".into());
                }
            }
            59..=64 => {
                self.stats.cov.gx_off += 1;
                self.gx.on = !self.gx.on;
                if let Some(r) = self.rs.as_mut() {
                    r.gx_event_at = t;
                }
                if self.gx.on {
                    self.gx.service = false;
                    self.gx.last_keepalive = t;
                    self.gx.gap = None;
                }
                self.unstall();
                self.log(|| format!("gx {}", if self.gx.on { "on" } else { "off" }));
            }
            65..=70 if self.rs.is_some() => {
                // The GX cable moves to another pack.
                self.stats.cov.rs_gx_moves += 1;
                let g = self.rng.range(0, (n - 1) as u64) as usize;
                let r = self.rs.as_mut().unwrap();
                r.gx_pack = g;
                r.gx_fit_since = None;
                r.gx_event_at = t;
                self.log(|| format!("gx cable to #{g}"));
            }
            65..=70 => {
                self.stats.cov.gx_deaf_changes += 1;
                let k = self.rng.range(0, (n - 1) as u64);
                for i in 0..n {
                    self.nodes[i].deaf = false;
                }
                for _ in 0..k {
                    let i = self.rng.range(0, (n - 1) as u64) as usize;
                    self.nodes[i].deaf = true;
                }
            }
            71..=74 => {
                if let Some(&i) = live.get(self.rng.range(0, live.len().max(1) as u64 - 1) as usize) {
                    self.stats.cov.drop_bursts += 1;
                    self.nodes[i].burst_from = t;
                    self.nodes[i].burst_until = t + self.rng.range(200_000, 2_000_000);
                    self.nodes[i].burst_p = 0.3 + self.rng.f() * 0.5;
                }
            }
            75..=93 => self.random_write(false),
            _ => self.random_write(true),
        }
    }

    fn write_value(&mut self) -> (u8, u16, bool) {
        if self.rng.chance(0.1) {
            return match self.rng.range(0, 2) {
                0 => (field::FULL_CHARGE_REQUEST_DAYS, 400, false),
                1 => (field::LIMITER_CURRENT_A, 150, false),
                _ => (field::BANK_CCL_CAP_DA, 61000, false),
            };
        }
        match self.rng.range(0, 5) {
            0 => (field::FULL_CHARGE_REQUEST_DAYS, self.rng.range(0, 365) as u16, true),
            1 => (field::ABSORPTION_MAX_MIN, self.rng.range(10, 360) as u16, true),
            2 => (field::TAIL_CURRENT_DA, self.rng.range(0, 500) as u16, true),
            3 => (field::BANK_CCL_CAP_DA, self.rng.range(0, 60000) as u16, true),
            4 => (field::LIMITER_CURRENT_A, self.rng.range(0, 100) as u16, true),
            _ => (field::BANK_DCL_CAP_DA, self.rng.range(0, 60000) as u16, true),
        }
    }

    fn random_write(&mut self, concurrent: bool) {
        let live: Vec<usize> = (0..self.nodes.len()).filter(|i| self.nodes[*i].node.as_ref().is_some_and(|n| n.address().is_some())).collect();
        if live.is_empty() {
            return;
        }
        let (field, value, valid) = self.write_value();
        let i = self.rng.pick(&live);
        self.queue_write(i, field, value, valid);
        if concurrent && live.len() > 1 {
            self.stats.cov.writes_concurrent += 1;
            let j = self.rng.pick(&live);
            if j != i {
                let top = match field {
                    field::FULL_CHARGE_REQUEST_DAYS => 365,
                    field::LIMITER_CURRENT_A => 100,
                    field::ABSORPTION_MAX_MIN => openseplos::bank::sysconfig::ABSORPTION_MAX_MIN_LIMIT,
                    _ => 500,
                };
                let v2 = if valid { (value ^ 7).min(top) } else { value };
                let v2 = if field == field::ABSORPTION_MAX_MIN { v2.max(10) } else { v2 };
                self.queue_write(j, field, v2, valid);
            }
        }
    }

    fn queue_write(&mut self, i: usize, field: u8, value: u16, valid: bool) {
        self.stats.cov.writes += 1;
        let rec = WriteRec { field, value, at: self.t, valid };
        self.nodes[i].pending_write.push_back((field, value));
        self.nodes[i].open_writes.push_back(rec);
        self.writes.push(rec);
        self.log(|| format!("write #{i} field {field} = {value}"));
    }

    // ----- truth -----

    fn walk(&mut self, i: usize) {
        let t = self.t;
        let r = &mut self.pack_rng;
        let tr = &mut self.nodes[i].truth;
        if r.chance(0.004) {
            tr.ccl_target = match r.range(0, 9) {
                0..=6 => r.range(500, 2000) as u16,
                7..=8 => r.range(0, 300) as u16,
                _ => 0,
            };
        }
        if r.chance(0.003) {
            tr.dcl_target = r.range(300, 2000) as u16;
        }
        if r.chance(0.001) {
            tr.s.cvl_10mv = r.range(5400, 5700) as u16;
        }
        if r.chance(0.0005) {
            tr.chg_off_until = t + r.range(1_000_000, 8_000_000);
        }
        if r.chance(0.0005) {
            tr.lim_until = t + r.range(1_000_000, 10_000_000);
        }
        if r.chance(0.0002) {
            tr.dis_off_until = t + r.range(1_000_000, 5_000_000);
        }
        if r.chance(0.0005) {
            tr.alarm_until = t + r.range(1_000_000, 5_000_000);
            tr.s.alarms = 1 << r.range(0, 7);
            tr.s.protections = if r.chance(0.3) { alarm::CELL_HIGH } else { 0 };
        }
        if t >= tr.alarm_until {
            tr.s.alarms = 0;
            tr.s.protections = 0;
        }
        let step = |v: u16, target: u16| if v < target { (v + 20).min(target) } else { v.saturating_sub(20).max(target) };
        tr.s.ccl_da = step(tr.s.ccl_da, tr.ccl_target);
        tr.s.dcl_da = step(tr.s.dcl_da, tr.dcl_target);
        tr.s.charge_on = t >= tr.chg_off_until;
        tr.s.charge_limited = t < tr.lim_until;
        tr.s.discharge_on = t >= tr.dis_off_until;
        if r.chance(0.01) {
            tr.s.soc_permille = (tr.s.soc_permille as i64 + r.range(0, 2) as i64 - 1).clamp(0, 1000) as u16;
            tr.s.current_da = r.range(0, 4000) as i16 - 2000;
            tr.s.cell_min_mv = r.range(3000, 3400) as u16;
            tr.s.cell_max_mv = tr.s.cell_min_mv + r.range(0, 80) as u16;
            tr.s.cell_min_idx = r.range(0, 15) as u8;
            tr.s.cell_max_idx = r.range(0, 15) as u8;
            tr.s.temp_min_dc = r.range(0, 300) as i16;
            tr.s.temp_max_dc = tr.s.temp_min_dc + r.range(0, 100) as i16;
        }
    }

    // ----- node ticks -----

    fn tick(&mut self, i: usize) {
        let t = self.t;
        self.walk(i);
        if self.rs.is_some() {
            self.pause_step(i);
        }
        let (local, wall, can) = {
            let n = &mut self.nodes[i];
            let before = n.tx.len();
            n.tx.retain(|x| t - x.queued < x.ttl);
            self.stats.cov.tx_expired += (before - n.tx.len()) as u64;
            (n.local(t), n.wall(t), n.can_state(t))
        };
        self.chain_advance();
        let chain = self.chain.as_ref().map_or(ChainInfo::OFF, |c| c.info[i]);
        let n = &mut self.nodes[i];
        n.busoff_latched = false;
        n.last_link = can;
        let write = n.pending_write.pop_front();
        let inputs = Inputs { status: n.truth.s, data_valid: t >= n.up_since + 500_000, link: can, write, chain };
        let out = n.node.as_mut().unwrap().tick(local, &inputs);
        if self.verbose && self.chain.is_some() {
            let c = n.node.as_ref().unwrap().chain_check();
            if n.chain_raw != Some(c) {
                n.chain_raw = Some(c);
                let nd = n.node.as_ref().unwrap();
                let missing: Vec<u8> = nd.table().online(local).filter(|(_, e)| e.sys.is_none()).map(|(a, _)| a).collect();
                println!("{:>9.3} #{i} check {c:?} (in use {:?}; no SYSTEM page from {missing:?})", t as f64 / 1e6, nd.chain_consistent());
            }
        }
        n.next_tick = t + 10_000 + self.bus_rng.range(0, 2_000) - 1_000;
        if let Some(m) = n.mac.as_mut() {
            if out.abort_tx {
                m.abort();
            }
            for f in out.frames.as_slice() {
                m.push(*f, wall);
            }
            if m.take_collision() {
                n.node.as_mut().unwrap().on_link_collision(local);
            }
            if m.take_conflict() {
                self.stats.cov.rs_conflicts += 1;
                n.node.as_mut().unwrap().on_link_conflict(local);
            }
        }
        let n = &mut self.nodes[i];
        if n.mac.is_some() {
        } else if out.abort_tx {
            let before = n.tx.len();
            n.tx.retain(|x| x.inverter);
            self.stats.cov.tx_aborted += (before - n.tx.len()) as u64;
        }
        for f in out.frames.as_slice() {
            if n.mac.is_some() {
                break;
            }
            if n.tx.len() >= 32 {
                self.stats.cov.tx_queue_full += 1;
                continue;
            }
            n.tx.push(Tx { frame: *f, queued: t, ttl: status_frames_kind_ttl(f), inverter: false });
        }
        n.bank = out.bank;
        if out.role == Role::Master {
            self.stats.cov.master_steps += 1;
            self.stats.cov.master_steps_lost_ccl0 += (out.bank.lost > 0) as u64;
            self.stats.cov.master_steps_duplicate += out.bank.duplicate as u64;
        }
        let inv = n.node.as_ref().unwrap().inv(local);
        if !inv {
            n.inv_false_at = t;
        } else {
            n.inv_true_at = t;
        }
        let inv_changed = inv != n.inv;
        n.inv = inv;
        let prev = n.role;
        n.role = out.role;
        if out.role == Role::Master && prev != Role::Master {
            n.master_since = t;
            n.inv_next = t + 10_000;
            n.inv_slot = 0;
        }
        if out.role != Role::Master && prev == Role::Master {
            n.inv_next = u64::MAX;
            n.tx.retain(|x| !x.inverter);
        }
        let addr_before = n.addr;
        n.addr = out.address;
        if out.address.is_some() && out.address != addr_before {
            if n.last_claimed.is_some() && n.last_claimed != out.address {
                n.addr_changes.push_back(t);
                self.stats.cov.address_changes += 1;
            }
            n.last_claimed = out.address;
            n.claimed_once = true;
            if !n.settle_reported {
                n.settle_reported = true;
                let d = (t - n.stable_since.max(n.up_since)) / 1000;
                self.stats.settle.add(d);
            }
        }
        if inv_changed {
            self.log(|| format!("#{i} inv {inv}"));
        }
        for e in out.events.iter() {
            self.on_event(i, e);
        }
        // The bank values against the table they came from, at this tick:
        // every master, everyone every 100 ms.
        if self.nodes[i].node.is_some() && (out.role == Role::Master || self.bus_rng.chance(0.1)) {
            self.check_bank(i, local);
        }
    }

    fn on_event(&mut self, i: usize, e: Event) {
        let t = self.t;
        if !matches!(e, Event::BecameMaster | Event::Yielded(_)) {
            self.log(|| match e {
                Event::Block(b) => format!("#{i} block epoch {} crc {:08x} sys {:08x}", b.epoch, b.crc(), b.system_id),
                _ => format!("#{i} {e:?}"),
            });
        }
        match e {
            Event::Address(a) => {
                self.nodes[i].persisted.address = Some(a);
                if let Some(c) = &self.chain {
                    let ci = c.info[i];
                    self.log(|| format!("#{i} claimed {a}; chain {:?} pos {:?} count {:?}", ci.status, ci.position, ci.count));
                    match (c.info[i].status, c.info[i].position) {
                        (ChainStatus::Ready, Some(p)) if p == a => self.stats.cov.chain_claim_pos += 1,
                        (ChainStatus::Ready, Some(_)) => self.stats.cov.chain_claim_other += 1,
                        _ => self.stats.cov.chain_claim_no_pos += 1,
                    }
                }
                // An update pauses the link: no pack that stayed claims again.
                if let Some(pc) = self.pc.as_ref().filter(|p| p.update_from.is_some_and(|f| t >= f) && t < p.upd_until) {
                    if pc.upd_members.iter().any(|&(_, p)| p == i) && Some(i) != pc.upd_target && self.nodes[i].up_since < pc.update_from.unwrap() && self.heard_update(i, pc.update_from.unwrap()) {
                        self.violation("update-reclaim", format!("#{i} claimed {a} again during an update"));
                    }
                }
            }
            Event::CannotClaim => self.stats.cov.cannot_claim += 1,
            Event::Block(b) => {
                if self.attack.is_some() && self.nodes[i].role != Role::Master {
                    self.stats.cov.attack_follower_blocks += 1;
                }
                let was = self.nodes[i].persisted.block;
                self.nodes[i].persisted.block = Some(b);
                if self.nodes[i].role == Role::Master {
                    self.check_master_block_change(i, was, b);
                }
            }
            Event::Write(r) => {
                let rec = if r == WriteResult::Busy { self.nodes[i].open_writes.pop_back() } else { self.nodes[i].open_writes.pop_front() };
                match r {
                    WriteResult::Done { .. } => {
                        self.stats.cov.write_done += 1;
                        if let Some(w) = rec {
                            if !w.valid {
                                self.violation("write", format!("#{i} invalid write accepted"));
                            }
                            let b = *self.nodes[i].node.as_ref().unwrap().block();
                            if b.fields[w.field as usize] != w.value {
                                self.violation("write", format!("#{i} done but field {} = {} not {}", w.field, b.fields[w.field as usize], w.value));
                            }
                        }
                    }
                    WriteResult::Superseded { .. } => {
                        self.stats.cov.write_superseded += 1;
                        if rec.is_some_and(|w| !w.valid) {
                            self.violation("write", format!("#{i} invalid write applied"));
                        }
                    }
                    WriteResult::Rejected => {
                        self.stats.cov.write_rejected += 1;
                        if rec.is_some_and(|w| w.valid) {
                            self.violation("write", format!("#{i} valid write rejected"));
                        }
                    }
                    WriteResult::Timeout => self.stats.cov.write_timeout += 1,
                    WriteResult::Busy => self.stats.cov.write_busy += 1,
                }
            }
            Event::ConfigReplaced(r) => match r {
                Replaced::Foreign => self.stats.cov.config_replaced_foreign += 1,
                Replaced::Newer => self.stats.cov.config_replaced_newer += 1,
                Replaced::Conflict => self.stats.cov.config_replaced_conflict += 1,
            },
            Event::DuplicateName => self.stats.cov.duplicate_name += 1,
            Event::BecameMaster => {
                self.stats.cov.became_master += 1;
                self.log(|| format!("#{i} becomes master"));
                if self.chain.is_some() {
                    let top = self.nodes[i].node.as_ref().and_then(|n| n.chain_consistent()).map(|c| c.0);
                    if top.is_some() && top == self.nodes[i].addr {
                        self.stats.cov.chain_top_master += 1;
                    }
                }
                // An update pauses the link: no takeover from a master that
                // is still there (the updated pack itself may have been it).
                if let Some(pc) = self.pc.as_ref().filter(|p| p.update_from.is_some_and(|f| t >= f) && t < p.upd_until) {
                    let from = pc.update_from.unwrap();
                    let alive = pc.upd_masters.iter().any(|&m| m != i && Some(m) != pc.upd_target && self.nodes[m].node.is_some() && self.nodes[m].up_since < from && self.nodes[m].segment == self.nodes[i].segment && self.heard_update(m, from));
                    // A pre-emption by the inverter's pack is the design.
                    let i_inv = self.nodes[i].node.as_ref().is_some_and(|x| x.inv(self.nodes[i].local(t)));
                    let m_inv = pc.upd_masters.iter().any(|&m| self.nodes[m].node.as_ref().is_some_and(|x| x.inv(self.nodes[m].local(t))));
                    let joiner = self.nodes[i].up_since >= from && Some(i) != pc.upd_target;
                    if alive && ((self.nodes[i].up_since < from && self.heard_update(i, from)) || joiner) && !(i_inv && !m_inv) {
                        self.violation("update-takeover", format!("#{i} took over during an update (inv {i_inv}); masters before {:?} (inv {m_inv})", pc.upd_masters));
                    }
                }
                // A master's block may change by the cold-start choice for a while.
                self.master_block_ok_until[i] = t + match &self.rs {
                    // The cold-start choice: the wait and three fetches.
                    Some(r) => 6_000_000u64.max((r.t.cold_wait + r.t.fetch_tries as u32 * r.t.fetch_retry + 2 * r.t.hb_period) as u64 * 1000),
                    None => 6_000_000,
                };
            }
            Event::Yielded(why) => {
                match why {
                    YieldReason::BetterMaster => self.stats.cov.yield_better_master += 1,
                    YieldReason::Limits => self.stats.cov.yield_limits += 1,
                    YieldReason::Lost => self.stats.cov.yield_lost += 1,
                }
                self.log(|| format!("#{i} yields ({why:?})"));
                if why == YieldReason::Lost && self.attack.as_ref().is_some_and(|a| a.noise(t)) {
                    if self.nodes[i].last_link == CanState::BusOff {
                        self.stats.cov.attack_noise_busoff_yields += 1;
                    } else {
                        self.violation("noise-yield", format!("#{i} yields error-passive (TEC {}) in noise", self.nodes[i].tec));
                    }
                }
                self.check_rejoin_takeover(i, why);
            }
            Event::Chain(c) => {
                self.log(|| format!("#{i} chain {c:?}"));
                match c {
                    ChainCheck::Consistent { .. } => self.stats.cov.chain_consistent += 1,
                    ChainCheck::Tops { .. } => self.stats.cov.chain_tops += 1,
                    ChainCheck::Count { .. } => self.stats.cov.chain_count += 1,
                    ChainCheck::NotReady { .. } => self.stats.cov.chain_not_ready += 1,
                    _ => {}
                }
            }
        }
    }

    /// A master's block changes only by a write it applied or its cold-start
    /// choice.
    fn check_master_block_change(&mut self, i: usize, was: Option<SystemBlock>, b: SystemBlock) {
        let t = self.t;
        // A paused link (an update) holds the node's time: a write's, and a
        // new master's cold-start choice (it picks the bank's newest block,
        // after its wait, which a pause stretches in real time).
        let held = {
            let m = &self.nodes[i];
            if m.pause.paused() {
                t - m.paused_at
            } else if m.paused_at > 0 && m.paused_at < self.master_block_ok_until[i] {
                m.pause_end.saturating_sub(m.paused_at)
            } else if m.paused_at > 0 && t < m.pause_end + self.write_window {
                m.pause_end.saturating_sub(m.paused_at)
            } else {
                0
            }
        };
        if t < self.master_block_ok_until[i] + held {
            return;
        }
        let Some(w) = was else { return };
        // Writes that reach the master within one tick give one event.
        let changed: Vec<usize> = (0..b.fields.len()).filter(|k| w.fields[*k] != b.fields[*k]).collect();
        let window = self.write_window + held;
        let by_write = b.system_id == w.system_id
            && b.epoch > w.epoch
            && b.epoch - w.epoch <= 4
            && self.writes.iter().any(|x| x.at + window > t)
            && changed.iter().all(|&k| self.writes.iter().any(|x| x.field as usize == k && x.value == b.fields[k] && x.at + window > t));
        if !by_write {
            let vals: Vec<(usize, u16, u16)> = changed.iter().map(|&k| (k, w.fields[k], b.fields[k])).collect();
            let recent: Vec<(u8, u16, u64)> = self.writes.iter().filter(|x| x.at + window > t).map(|x| (x.field, x.value, (t - x.at) / 1000)).collect();
            self.violation("config", format!("master #{i} block changed without a write: epoch {} -> {}, fields {:?} (field, was, now) {vals:?}, writes (field, value, ms ago) {recent:?}", w.epoch, b.epoch, changed));
        }
    }

    /// A healthy master never gives way to a pack that (re)joined lately.
    fn check_rejoin_takeover(&mut self, m: usize, why: YieldReason) {
        if why == YieldReason::Lost {
            return;
        }
        let t = self.t;
        let seg = self.nodes[m].segment;
        let mn = &self.nodes[m];
        let settled_us = self.rs.as_ref().map_or(3_500_000, |r| (r.t.settled + r.t.hb_period) as u64 * 1000);
        let healthy = t - mn.master_since >= settled_us && mn.can_state(t) == CanState::Active;
        if !healthy {
            return;
        }
        let local = mn.local(t);
        let m_inv = mn.node.as_ref().unwrap().inv(local);
        // RS485: the pre-emption was decided up to a round or two before
        // its heartbeat arrived, the INV of then.
        let recent = self.rs.as_ref().map(|r| (2 * r.t.hb_period + 200) as u64 * 1000);
        let any_inv = self.nodes.iter().any(|n| {
            n.segment == seg
                && match recent {
                    Some(w) => n.node.is_some() && t - n.inv_true_at <= w && n.inv_true_at > 0,
                    None => n.node.as_ref().is_some_and(|x| x.inv(n.local(t))),
                }
        });
        if t - mn.inv_false_at < 6_000_000 && any_inv {
            self.stats.cov.pre_emptions += 1;
            return; // pre-emption by the inverter
        }
        let usurper = self.nodes.iter().enumerate().find(|(j, n)| {
            *j != m
                && n.segment == seg
                && n.role == Role::Master
                && t - n.stable_since < 15_000_000
                && n.master_since > n.stable_since
                && n.master_since > mn.master_since
        });
        if let Some((j, n)) = usurper {
            let j_inv = n.node.as_ref().unwrap().inv(n.local(t));
            let msg = format!(
                "healthy master #{m} yielded ({why:?}) to #{j}, which rejoined {} ms ago (inv {m_inv}/{j_inv}, deaf {}/{}, gx seg {} on {})",
                (t - n.stable_since) / 1000,
                mn.deaf,
                n.deaf,
                self.gx.segment,
                self.gx.on
            );
            self.violation("rejoin-takeover", msg);
        }
    }

    // ----- the CAN task stand-in -----

    fn inverter_slot(&mut self, i: usize) {
        let t = self.t;
        let n = &mut self.nodes[i];
        let id = SLOTS[n.inv_slot];
        n.inv_slot = (n.inv_slot + 1) % SLOTS.len();
        n.inv_next += 50_000;
        if let Some(r) = &self.rs {
            // Only a master that hears the inverter on its own CAN2 sends it
            // frames (`bank_task`); only the GX pack's CAN2 reaches the GX.
            let local = n.local(t);
            if n.node.as_ref().is_some_and(|x| x.inv_heard(local)) {
                self.stats.cov.rs_inverter_frames += 1;
                if i == r.gx_pack || r.gx_all {
                    let f = inverter_frame(id, &n.bank);
                    self.gx_rx(&f);
                } else {
                    // The GX cable moved away less than `inv_gap` ago: into
                    // an unconnected CAN2, until the inverter is not heard.
                    self.stats.cov.rs_inverter_unwired += 1;
                }
            }
            return;
        }
        if t >= n.busoff_until && n.tx.len() < 32 {
            n.tx.push(Tx { frame: inverter_frame(id, &n.bank), queued: t, ttl: 50_000, inverter: true });
        }
    }

    fn gx_tx(&mut self) {
        let t = self.t;
        self.gx.next_tx = t + 1_000_000 + self.bus_rng.range(0, 10_000) - 5_000;
        self.gx.tx.retain(|x| t - x.queued < x.ttl);
        if !self.gx.on {
            return;
        }
        if let Some(r) = &self.rs {
            // On the GX pack's own CAN2 only (`--gx-all`: every pack's).
            let packs: Vec<usize> = if r.gx_all { (0..self.nodes.len()).collect() } else { vec![r.gx_pack] };
            for g in packs {
                let n = &mut self.nodes[g];
                let local = n.local(t);
                if let Some(nd) = n.node.as_mut() {
                    for id in [inverter::KEEPALIVE, inverter::VIC] {
                        nd.on_frame(local, &Frame::std(id, [0x12, 0x34, 0x56, 0x78, 0x56, 0x49, 0x43, 0]));
                    }
                }
            }
            return;
        }
        for id in [inverter::KEEPALIVE, inverter::VIC] {
            self.gx.tx.push(Tx { frame: Frame::std(id, [0x12, 0x34, 0x56, 0x78, 0x56, 0x49, 0x43, 0]), queued: t, ttl: 500_000, inverter: false });
        }
    }

    fn gx_rx(&mut self, f: &Frame) {
        let t = self.t;
        if !self.gx.on || f.ext {
            return;
        }
        if matches!(f.id, 0x351 | 0x355 | 0x356 | 0x357 | 0x359 | 0x35A) {
            if !self.gx.service && f.id == 0x35A {
                self.gx.service = true;
            }
            if let Some((start, ok)) = self.gx.gap.take() {
                if ok && self.gx.service {
                    self.stats.failover_gap.add((t - start) / 1000);
                }
            }
            if let Some(r) = &self.rs {
                // RS485: every gap over 1.1 s while the GX pack was up.
                let gap = t - self.gx.last_keepalive;
                if self.gx.service && gap > 1_100_000 && r.gx_event_at < self.gx.last_keepalive {
                    if gap > 3_000_000 && std::env::var_os("BANK_SIM_GAPS").is_some() {
                        eprintln!("GAP seed {} t={:.3} gap {} ms gx pack #{}", self.seed, t as f64 / 1e6, gap / 1000, r.gx_pack);
                    }
                    self.stats.failover_gap.add(gap / 1000);
                }
            }
            self.gx.last_keepalive = t;
        }
    }

    // ----- the bus -----

    fn segment_has_ackers(&self, seg: u8, senders: &[usize]) -> bool {
        let t = self.t;
        (self.gx.on && self.gx.segment == seg && !senders.contains(&GX))
            || self.nodes.iter().enumerate().any(|(j, n)| n.segment == seg && n.live(t) && !senders.contains(&j))
    }

    fn attached(&self, seg: u8) -> usize {
        let t = self.t;
        self.nodes.iter().filter(|n| n.segment == seg && n.live(t)).count() + (self.gx.on && self.gx.segment == seg) as usize
    }

    fn pending(&self, seg: u8) -> Option<u64> {
        let t = self.t;
        let b = &self.bus[seg as usize];
        if b.flight.is_some() || b.stalled.is_some_and(|n| n == self.attached(seg)) {
            return None;
        }
        let mut earliest: Option<u64> = None;
        for n in &self.nodes {
            if n.segment == seg && n.live(t) {
                for x in &n.tx {
                    earliest = Some(earliest.map_or(x.queued, |e: u64| e.min(x.queued)));
                }
            }
        }
        if self.gx.on && self.gx.segment == seg {
            for x in &self.gx.tx {
                earliest = Some(earliest.map_or(x.queued, |e: u64| e.min(x.queued)));
            }
        }
        earliest.map(|e| e.max(b.busy_until))
    }

    fn start_tx(&mut self, seg: u8) {
        let t = self.t;
        // Each node offers its most urgent frame.
        let mut offers: Vec<(usize, usize, Frame)> = Vec::new();
        for (j, n) in self.nodes.iter().enumerate() {
            if n.segment != seg || !n.live(t) {
                continue;
            }
            if let Some((k, x)) = n.tx.iter().enumerate().filter(|(_, x)| x.queued <= t).min_by_key(|(_, x)| x.frame.priority()) {
                offers.push((j, k, x.frame));
            }
        }
        if self.gx.on && self.gx.segment == seg {
            if let Some((k, x)) = self.gx.tx.iter().enumerate().filter(|(_, x)| x.queued <= t).min_by_key(|(_, x)| x.frame.priority()) {
                offers.push((GX, k, x.frame));
            }
        }
        let Some(best) = offers.iter().map(|o| o.2.priority()).min() else { return };
        let contenders: Vec<(usize, usize, Frame)> = offers.into_iter().filter(|o| o.2.priority() == best).collect();
        let senders: Vec<usize> = contenders.iter().map(|c| c.0).collect();
        if !self.segment_has_ackers(seg, &senders) {
            // Nobody to ACK: retransmitted until it expires; error-passive.
            for &s in &senders {
                if s != GX {
                    self.nodes[s].tec = self.nodes[s].tec.max(128);
                }
            }
            self.bus[seg as usize].stalled = Some(self.attached(seg));
            self.stats.cov.no_ack_stalls += 1;
            return;
        }
        if seg == 0 && self.attack.as_ref().is_some_and(|a| a.noise(t)) {
            let p = self.attack.as_ref().unwrap().noise_p;
            if self.bus_rng.chance(p) {
                // Noise: an error frame; every sender retries, TEC + 8.
                self.stats.cov.attack_noise_destroyed += 1;
                let err_bits = frame_bits(&contenders[0].2) / 2 + 17;
                for &s in &senders {
                    self.bump_tec(s, 8);
                }
                self.bus[seg as usize].busy_until = t + err_bits * BIT_US;
                self.account(seg, err_bits);
                return;
            }
        }
        let first = contenders[0].2;
        let same = contenders.iter().all(|c| c.2.data == first.data && c.2.len == first.len);
        let bits = frame_bits(&first);
        if same {
            if contenders.len() > 1 {
                self.stats.cov.identical_merges += 1;
            }
            for c in &contenders {
                self.remove_tx(c.0, c.1);
            }
            let end = t + bits * BIT_US;
            self.bus[seg as usize].flight = Some(InFlight { end, frame: first, senders, ok: true });
            self.bus[seg as usize].busy_until = end;
            self.account(seg, bits);
            return;
        }
        // Same ID, different data: a bit error at the first differing bit.
        let winner = contenders.iter().min_by_key(|c| (c.2.len, c.2.data)).unwrap().0;
        let losers: Vec<usize> = contenders.iter().map(|c| c.0).filter(|s| *s != winner).collect();
        let active_loser = losers.iter().any(|&s| s == GX || self.nodes[s].tec < 128);
        let err_bits = bits / 2 + 17;
        for &s in &losers {
            self.bump_tec(s, 8);
        }
        if active_loser {
            self.stats.cov.collisions_destroyed += 1;
            self.bump_tec(winner, 8);
            let end = t + err_bits * BIT_US;
            self.bus[seg as usize].busy_until = end;
            self.account(seg, err_bits);
        } else {
            self.stats.cov.collisions_passive += 1;
            let k = contenders.iter().find(|c| c.0 == winner).unwrap().1;
            let f = contenders.iter().find(|c| c.0 == winner).unwrap().2;
            self.remove_tx(winner, k);
            let end = t + bits * BIT_US;
            self.bus[seg as usize].flight = Some(InFlight { end, frame: f, senders: vec![winner], ok: true });
            self.bus[seg as usize].busy_until = end;
            self.account(seg, bits);
        }
    }

    fn bump_tec(&mut self, s: usize, by: u32) {
        if s == GX {
            return;
        }
        let n = &mut self.nodes[s];
        n.tec += by;
        if n.tec >= 256 {
            self.stats.cov.bus_off_collision += 1;
            n.tec = 0;
            // Automatic recovery after 128 × 11 recessive bits, seen by the node.
            n.busoff_until = self.t + 128 * 11 * BIT_US + 1;
            n.busoff_latched = true;
            n.tx.clear();
            self.log(|| format!("#{s} bus-off by collisions"));
        }
    }

    fn remove_tx(&mut self, s: usize, k: usize) {
        if s == GX {
            self.gx.tx.swap_remove(k);
        } else {
            self.nodes[s].tx.swap_remove(k);
        }
    }

    fn account(&mut self, seg: u8, bits: u64) {
        let b = &mut self.bus[seg as usize];
        b.busy_us += bits * BIT_US;
        if self.t - b.window_start >= 1_000_000 {
            b.peak_permille = b.peak_permille.max(b.window_busy * 1000 / (self.t - b.window_start));
            b.window_start = self.t;
            b.window_busy = 0;
        }
        b.window_busy += bits * BIT_US;
    }

    fn end_tx(&mut self, seg: u8) {
        let Some(fl) = self.bus[seg as usize].flight.take() else { return };
        if !fl.ok {
            return;
        }
        let t = self.t;
        self.stats.cov.frames_sent += 1;
        for &s in &fl.senders {
            if s != GX {
                let n = &mut self.nodes[s];
                n.tec = n.tec.saturating_sub(1);
                // Truth: what this pack really sent.
                if let Some(id) = PrivId::decode(&fl.frame) {
                    match id.kind {
                        Kind::Heartbeat => {
                            n.last_hb_tx = Some(t);
                            n.hb_since.get_or_insert(t);
                        }
                        Kind::BlockReq if n.role == Role::Master => self.stats.cov.cold_start_fetch += 1,
                        Kind::Status if id.aux & 7 == Page::Limits as u8 => {
                            if let PageData::Limits(l) = PageData::decode(Page::Limits, &fl.frame.data) {
                                n.sent_limits.push_back((t, l));
                                if n.sent_limits.len() > 64 {
                                    n.sent_limits.pop_front();
                                }
                            }
                        }
                        Kind::Status if id.aux & 7 == Page::Meas as u8 => {
                            if let PageData::Meas(m) = PageData::decode(Page::Meas, &fl.frame.data) {
                                n.sent_current.push_back(m.current_da);
                                if n.sent_current.len() > 64 {
                                    n.sent_current.pop_front();
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        if self.verbose {
            if let Some(id) = PrivId::decode(&fl.frame) {
                if matches!(id.kind, Kind::BlockReq | Kind::Write | Kind::Ack | Kind::Claim) || (id.kind == Kind::Heartbeat && std::env::var_os("BANK_SIM_HB").is_some()) || (id.kind == Kind::Block && id.aux & 7 == 0) || (id.kind == Kind::Status && id.aux & 7 == 4) {
                    let d = fl.frame.data;
                    self.log(|| format!("  tx {:?} aux {} from addr {} (#{:?}) data {:02x?}", id.kind, id.aux, id.src, fl.senders, d));
                }
            }
        }
        if self.gx.on && self.gx.segment == seg && !fl.senders.contains(&GX) {
            self.gx_rx(&fl.frame);
        }
        for j in 0..self.nodes.len() {
            if fl.senders.contains(&j) {
                continue;
            }
            let n = &self.nodes[j];
            if n.segment != seg || !n.live(t) {
                continue;
            }
            if fl.senders.contains(&GX) && n.deaf {
                continue;
            }
            let p = if t < n.burst_until { n.burst_p } else { n.drop_p };
            if p > 0.0 && self.bus_rng.chance(p) {
                self.stats.cov.drops += 1;
                continue;
            }
            let delay = if n.max_delay_us > 2_000 && self.bus_rng.chance(0.05) {
                self.stats.cov.delayed += 1;
                self.bus_rng.range(0, n.max_delay_us)
            } else {
                self.bus_rng.range(0, 500)
            };
            let dup = self.dup_p > 0.0 && self.bus_rng.chance(self.dup_p);
            let n = &mut self.nodes[j];
            let at = (t + delay).max(n.rx_last);
            n.rx_last = at;
            n.rx.push_back((at, fl.frame));
            if let Some(l) = &mut n.rx_log {
                l.push(fl.frame);
            }
            self.stats.cov.frames_delivered += 1;
            if dup {
                n.rx.push_back((at, fl.frame));
                self.stats.cov.duplicates += 1;
            }
        }
    }

    // ----- the RS485 bus -----

    /// A transmission starts: it joins the burst on the wire unless the
    /// line has been idle for a byte.
    fn rs_start(&mut self, seg: usize, w: Wire) {
        let r = self.rs.as_mut().unwrap();
        let byte = r.byte_us;
        r.busy_us[seg] += w.end - w.start;
        if seg == 0 {
            if w.modbus.is_some() {
                r.pc_busy_us += w.end - w.start;
            } else if w.node != NOISE {
                r.bank_busy_us += w.end - w.start;
                if w.start >= r.bank_window.0 + 1_000_000 {
                    r.bank_peak_permille = r.bank_peak_permille.max(r.bank_window.1 * 1000 / (w.start - r.bank_window.0));
                    r.bank_window = (w.start, 0);
                }
                r.bank_window.1 += w.end - w.start;
            }
        }
        match &mut r.cluster[seg] {
            Some(c) if w.start <= c.end + byte => {
                c.end = c.end.max(w.end);
                c.wires.push(w);
            }
            slot => *slot = Some(Cluster { start: w.start, end: w.end, taken: w.start, wires: vec![w] }),
        }
    }

    /// The line went idle: every receiver of the segment gets the burst
    /// (bytes two senders shared garbled), after its executor latency.
    fn rs_finalize(&mut self, seg: usize, last: bool) {
        let t = self.t;
        let (c, byte, echo) = {
            let r = self.rs.as_mut().unwrap();
            let byte = r.byte_us;
            let c = if last {
                r.cluster[seg].take().unwrap()
            } else {
                // A full receive buffer: these bytes now, the cluster goes on.
                let c = r.cluster[seg].as_mut().unwrap();
                let piece = Cluster { start: c.taken, end: c.taken + RX_BUF * byte, taken: 0, wires: Vec::new() };
                c.taken = piece.end;
                let wires = c.wires.iter().map(|w| Wire { node: w.node, start: w.start, end: w.end, bytes: w.bytes.clone(), modbus: w.modbus }).collect();
                Cluster { wires, ..piece }
            };
            (c, byte, r.echo)
        };
        let from = if last { c.taken.max(c.start) } else { c.start };
        let nb = ((c.end - from) / byte) as usize;
        let mut bytes = Vec::with_capacity(nb);
        let mut garbled = false;
        for k in 0..nb {
            let ts = from + k as u64 * byte + byte / 2;
            let act: Vec<&Wire> = c.wires.iter().filter(|w| w.start <= ts && ts < w.end).collect();
            let clean_one = act.len() == 1
                && (act[0].node < self.nodes.len() || act[0].node == PC)
                && !matches!(act[0].modbus, Some(Mb::Boot) if byte != 521)
                && act[0].bytes.len() == ((act[0].end - act[0].start) / byte) as usize;
            if act.is_empty() {
            } else if clean_one {
                bytes.push(act[0].bytes[((ts - act[0].start) / byte) as usize]);
            } else {
                garbled = true;
                bytes.push(self.rs_rng.next() as u8);
            }
        }
        let senders: Vec<usize> = c.wires.iter().map(|w| w.node).filter(|&n| n < self.nodes.len()).collect();
        // The PC tools' transactions in it (the truth for the counts): a
        // garbled one failed, by a bank burst or not.
        let bank_in = c.wires.iter().any(|w| w.modbus.is_none() && w.node < self.nodes.len());
        // A bank sender that knew when this poll would start: its
        // `Coexist` expected a start within the lead's margin (the lead
        // less the longest burst) of this request's end. A poll start that
        // far from its due time can only be garbled when the hand-over
        // latencies are longer than the margin allows.
        let req_end = c.wires.iter().find(|w| matches!(w.modbus, Some(Mb::Request { .. }))).map(|w| w.end);
        let margin = {
            let p = &self.rs.as_ref().unwrap().p;
            Coexist::new(p).lead_ms() - p.burst_us(openseplos::bank::link::rs485::TURN_FRAMES) / 1000
        };
        let knew = req_end.is_some_and(|e| {
            c.wires.iter().any(|w| {
                w.modbus.is_none() && w.node < self.nodes.len() && {
                    let n = &self.nodes[w.node];
                    n.coexist.due().is_some_and(|d| (d.wrapping_sub(n.wall(e)) as i32).unsigned_abs() <= margin)
                }
            })
        });
        for w in c.wires.iter().filter(|w| w.modbus.is_some()) {
            match w.modbus.unwrap() {
                Mb::Request { tx, .. } if garbled => self.pc_fail(tx, bank_in, knew),
                Mb::Request { tx } => {
                    // The 0x1519 request reached every pack: they hold 20 s
                    // (`bus`); the bootloader session, if the pack goes,
                    // extends it.
                    let masters: Vec<usize> = (0..self.nodes.len()).filter(|&k| self.nodes[k].node.is_some() && self.nodes[k].role == Role::Master).collect();
                    // The packs each master counts now.
                    let mut members: Vec<(usize, usize)> = Vec::new();
                    for &m in &masters {
                        let mn = &self.nodes[m];
                        let table = mn.node.as_ref().unwrap().table();
                        let local = mn.local(t);
                        for p in 0..self.nodes.len() {
                            let pn = &self.nodes[p];
                            if p != m && pn.node.is_some() && pn.addr.is_some_and(|a| table.entry(a).is_some_and(|e| e.online(local, &table.t) && e.rank_name == Some(pn.name >> 16))) {
                                members.push((m, p));
                            }
                        }
                    }
                    let pc = self.pc.as_mut().unwrap();
                    if pc.update_tx == Some(tx) {
                        pc.update_from = Some(t + 20_000);
                        pc.update_to = t + 19_000_000;
                        pc.upd_masters = masters;
                        pc.upd_members = members;
                        pc.upd_reported = false;
                        pc.upd_online.clear();
                    }
                }
                Mb::Reply { tx } if garbled => self.pc_fail(tx, bank_in, knew),
                Mb::Reply { tx } => self.pc_reply_heard(tx),
                Mb::Boot => {}
            }
        }
        // A garbled chunk: a UART error (framing, noise) or garbage bytes.
        let uart_err = garbled && self.rs_rng.chance(0.5);
        for j in 0..self.nodes.len() {
            let n = &self.nodes[j];
            if n.segment as usize != seg || n.mac.is_none() {
                continue;
            }
            let sender = senders.contains(&j);
            if sender && !echo && !garbled {
                // A transceiver that does not hear itself: our burst or our
                // own reply, nothing in the read.
                continue;
            }
            let mut b = if sender && !echo { (0..bytes.len()).map(|_| self.rs_rng.next() as u8 | 1).collect() } else { bytes.clone() };
            let p = if t < n.burst_until { n.burst_p } else { n.drop_p };
            if !sender && p > 0.0 && !b.is_empty() && self.rs_rng.chance(p) {
                let k = self.rs_rng.range(0, b.len() as u64 - 1) as usize;
                b[k] ^= self.rs_rng.range(1, 255) as u8;
                self.stats.cov.drops += 1;
            }
            let at = (t + latency(&mut self.rs_rng)).max(n.rs_rx.back().map_or(0, |x| x.at));
            let item = if uart_err { RxItem { at, bytes: Vec::new(), err: true } } else { RxItem { at, bytes: b, err: false } };
            self.nodes[j].rs_rx.push_back(item);
        }
    }

    /// A chunk handed over to pack `i`'s Modbus task (`modbus::task`): its
    /// pieces, bank bursts to the `Mac`, everything to the bus watch.
    fn rs_hear(&mut self, i: usize, item: RxItem) {
        use openseplos::comms::modbus::bus::{next_piece, Chunk};
        let t = self.t;
        let forward = self.rs.as_ref().unwrap().forward_foreign;
        let mut pieces: Vec<(Chunk, Vec<u8>)> = Vec::new();
        let uart_err = item.err;
        if item.err {
            pieces.push((Chunk::Foreign, Vec::new()));
        } else if item.bytes.len() < 4 {
            if !item.bytes.is_empty() {
                pieces.push((Chunk::Foreign, item.bytes));
            }
        } else {
            let mut at = 0;
            while at < item.bytes.len() {
                let (c, k) = next_piece(&item.bytes[at..], Some(openseplos::bank::link::rs485::burst_len));
                pieces.push((c, item.bytes[at..at + k].to_vec()));
                at += k;
            }
        }
        let hear = self.verbose && std::env::var("BANK_SIM_HEAR").ok().and_then(|v| v.parse::<usize>().ok()) == Some(i);
        for (chunk, piece) in pieces {
            if hear {
                let srcs: Vec<u8> = openseplos::bank::link::rs485::Frames::new(&piece).map(|f| f.id as u8).collect();
                println!("{:>9.3}   hear #{i} {:?} {} bytes srcs {:?}", t as f64 / 1e6, chunk, piece.len(), srcs);
            }
            let n = &mut self.nodes[i];
            let (local, wall, lus) = (n.local(t), n.wall(t), n.local_us(t));
            let to_mac: Option<(&[u8], bool)> = match chunk {
                Chunk::Bank => Some((&piece, false)),
                Chunk::Foreign if forward || uart_err => Some((&[], true)),
                _ => None,
            };
            if chunk == Chunk::Bootloader && !self.pc.as_ref().is_some_and(|p| p.boot.is_some()) {
                // Noise or a collision taken for the bootloader: the bank
                // holds 20 s for nothing.
                self.stats.cov.false_update_signs += 1;
            }
            let n = &mut self.nodes[i];
            // The Modbus task feeds the watch every piece (`bus::heard`).
            n.watch.heard(chunk, wall);
            if chunk != Chunk::Bank {
                n.coexist.external(wall);
                if let Chunk::Modbus { addr, reply: false, update, .. } = chunk {
                    if n.addr == Some(addr) {
                        self.pc_serve(i, update);
                        continue;
                    }
                }
            }
            let Some((bytes, err)) = to_mac else { continue };
            let frames: Vec<Frame> = n.mac.as_mut().unwrap().on_burst(lus, wall, bytes, err).collect();
            for f in frames {
                if n.left == Some(f.id as u8) {
                    // The pack that left talks again: its update is over.
                    n.left = None;
                    n.watch.update_over();
                }
                if hear {
                    if let Some(id) = PrivId::decode(&f).filter(|id| id.kind == Kind::Write) {
                        println!("{:>9.3}   hear #{i} Write from {} to {}: {:?}", t as f64 / 1e6, id.src, id.aux, openseplos::bank::sysconfig::decode_write(&f.data));
                    }
                }
                let nd = n.node.as_mut().unwrap();
                nd.on_frame(local, &f);
                if n.role == Role::Master && nd.role() != Role::Master {
                    n.role = nd.role();
                    n.inv_next = u64::MAX;
                }
            }
        }
        self.rs_rewake(i);
    }

    /// The pack's bus watch and its node's clock, every tick (as the
    /// firmware's bank task): paused while the watch holds; a pack an
    /// update or a reset went to leaves its table.
    fn pause_step(&mut self, i: usize) {
        let t = self.t;
        let pc_update = self.pc.as_ref().is_some_and(|p| (p.update_tx.is_some() && t < p.upd_until) || p.boot.is_some() || t < p.hush_until);
        let n = &mut self.nodes[i];
        let w = n.wall(t);
        let held = n.watch.update_in_progress(w);
        if held != n.pause.paused() {
            if held {
                n.paused_at = t;
                if pc_update {
                    self.stats.cov.upd_pauses += 1;
                } else {
                    // Nothing of the PC's: noise or collisions taken for an
                    // update (the fresh-pack rule, the restart frame).
                    self.stats.cov.noise_holds += 1;
                    if t < n.up_since + 10_000_000 {
                        self.stats.cov.noise_holds_fresh += 1;
                    }
                    if self.verbose {
                        println!("{:>9.3}   #{i} noise hold (up {:.3}) alarm {} since_ext {}", t as f64 / 1e6, n.up_since as f64 / 1e6, n.watch.unreadable_alarm(), n.watch.since_external_ms(w));
                    }
                }
            } else {
                n.pause_end = t;
                let local = n.local(t);
                if let Some(nd) = n.node.as_mut() {
                    nd.on_link_resumed(local);
                }
            }
            let at = (i, held);
            self.log(|| format!("#{} link {}", at.0, if at.1 { "paused" } else { "resumed" }));
        }
        let n = &mut self.nodes[i];
        n.pause.set(w, held);
        if let Some(a) = n.watch.take_update_target() {
            if let Some(nd) = n.node.as_mut() {
                nd.on_pack_left(a);
            }
            n.left = Some(a);
        }
    }

    // ----- the PC tools on the bus (`--pc`) -----

    /// Transaction `tx` was garbled; `by_bank`: a bank burst in it,
    /// `knew`: its sender had learned the poller's period.
    fn pc_fail(&mut self, tx: u32, by_bank: bool, knew: bool) {
        let t = self.t;
        let Some(pc) = self.pc.as_mut() else { return };
        let r = &mut pc.txs[tx as usize];
        if r.failed || r.done {
            return;
        }
        r.failed = true;
        r.by_bank = by_bank;
        let (first, batlog, poll_start) = (r.first, r.batlog, r.poll_start);
        let jam = pc.excused(t) || t < self.jam_until[pc.seg] + 200_000 || t < self.last_heal + 300_000;
        self.stats.cov.pc_failed += 1;
        if !by_bank {
            return;
        }
        self.stats.cov.pc_failed_by_bank += 1;
        if first {
            // After the bank's hold: a tool's request into silence can meet
            // a burst (the tool asks again).
            self.stats.cov.pc_failed_first += 1;
            if batlog && poll_start {
                self.stats.cov.pc_batlog_starts_garbled += 1;
                if knew && !jam {
                    self.violation("pc-batlog", format!("batlog poll start {tx} garbled by a bank burst whose sender expected it"));
                }
            }
        } else if !jam {
            self.violation("pc-disturbed", format!("PC transaction {tx} (within the bank's hold) garbled by a bank burst"));
        }
    }

    fn pc_reply_heard(&mut self, tx: u32) {
        let t = self.t;
        let pc = self.pc.as_mut().unwrap();
        let r = &mut pc.txs[tx as usize];
        if r.failed {
            return;
        }
        r.done = true;
        if pc.wait.is_some_and(|w| w.0 == tx) {
            pc.wait = None;
            pc.next_send = t + 20_000 + pc.next_gap;
        }
    }

    /// Pack `i`'s Modbus task took a request for its address: its reply
    /// after the 4 ms delay and the handling, once its bank burst (if one
    /// is going out) has left; a read it cannot start within 90 ms is
    /// dropped (`modbus::task`). FC10 0x1519: it then restarts into the
    /// bootloader and the PC talks to that at 19200.
    fn pc_serve(&mut self, i: usize, update: bool) {
        let t = self.t;
        let Some(pc) = self.pc.as_mut() else { return };
        let Some((tx, _)) = pc.wait else { return };
        let d = 4_000 + self.rs_rng.range(0, 6_000);
        let n = &mut self.nodes[i];
        n.watch.set_reply_pending(true);
        let at = (t + d).max(n.tx_end.unwrap_or(0));
        if at > t + 90_000 && !update {
            self.stats.cov.pc_late_replies += 1;
            let wall = n.wall(t);
            n.watch.replied(n.addr.unwrap_or(0), 0x04, wall);
            n.coexist.external(wall);
            return;
        }
        let len = if update { 8 } else { [41usize, 57, 23][tx as usize % 3] };
        pc.replies.push((at, i, tx, len, update));
    }

    /// The PC's events due now: a poll, the next request, replies, the
    /// bootloader session.
    fn pc_step(&mut self) {
        let t = self.t;
        let byte = self.rs.as_ref().unwrap().byte_us;
        let Some(mut pc) = self.pc.take() else { return };
        let seg = pc.seg;
        if pc.upd_reboot.is_some_and(|at| t >= at) {
            pc.upd_reboot = None;
            let others: Vec<usize> = (0..self.nodes.len()).filter(|&k| self.nodes[k].node.is_some() && Some(k) != pc.upd_target).collect();
            if !others.is_empty() {
                let k = others[self.rs_rng.range(0, others.len() as u64 - 1) as usize];
                let back = t + self.rs_rng.range(200_000, 2_000_000);
                self.stats.cov.upd_restarts += 1;
                self.nodes[k].warm_start = self.nodes[k].seed_boot >> 7 & 1 == 1;
                self.power_off(k, Some(back));
                self.log(|| format!("#{k} restarts during the update"));
            }
        }
        // batlog: three transactions once a second (start to start, or at
        // once when the last poll overran), to one pack in turn, or with
        // `--pc-all` to every pack (`tools/batlog`, BMS_ADDRS).
        if t >= pc.next_poll && pc.queue.is_empty() && pc.wait.is_none() && pc.boot.is_none() {
            pc.next_poll = t + 1_000_000 + self.rs_rng.range(0, 6_000) - 3_000;
            let mut addrs: Vec<u8> = self.nodes.iter().filter(|n| n.node.is_some() && n.segment as usize == seg).filter_map(|n| n.addr).collect();
            addrs.sort();
            addrs.dedup();
            if !addrs.is_empty() {
                // batlog (4ed6bfa): the first pack (HA's) and one other in
                // turn, 200 ms apart; `--pc-one`: one pack in turn;
                // `--pc-all`: every pack (batlog before 4ed6bfa).
                let poll: Vec<u8> = match pc.mode {
                    PcMode::Batlog if addrs.len() > 1 => vec![addrs[0], addrs[1 + pc.rr % (addrs.len() - 1)]],
                    PcMode::All => addrs,
                    PcMode::One => vec![addrs[pc.rr % addrs.len()]],
                    _ => vec![addrs[0]],
                };
                pc.rr += 1;
                pc.polls += 1;
                self.stats.cov.pc_batlog_polls += 1;
                for (i, a) in poll.into_iter().enumerate() {
                    for k in 0..3 {
                        // batlog's PACK_GAP_S (0.05 s, 35863a5; env BANK_SIM_PACK_GAP_MS).
                        let pack_gap = std::env::var("BANK_SIM_PACK_GAP_MS").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(50) * 1000;
                        let gap = if i > 0 && k == 0 && pc.mode == PcMode::Batlog { pack_gap } else { 0 };
                        pc.queue.push_back((a, k, false, true, gap));
                    }
                }
                pc.poll_started = true;
                pc.next_send = pc.next_send.max(t);
            }
        }
        // The transaction waiting ran out of time (no reply, or a garbled one).
        if let Some((_, until)) = pc.wait {
            if t >= until {
                pc.wait = None;
                pc.next_send = t + 20_000 + pc.next_gap;
            }
        }
        // The next request: FC04 (8 bytes) or the FC10 0x1519 write (11).
        if pc.wait.is_none() && t >= pc.next_send && pc.boot.is_none() {
            if let Some((addr, k, update, batlog, _)) = pc.queue.pop_front() {
                let tx = pc.txs.len() as u32;
                let first = t.saturating_sub(pc.last_activity) >= 95_000;
                let poll_start = batlog && pc.poll_started;
                pc.poll_started = false;
                pc.txs.push(PcTx { batlog, first, poll_start, ..PcTx::default() });
                self.stats.cov.pc_transactions += 1;
                let b = if update && addr == 0 {
                    // The hush: 0x1518 = 0, a broadcast (no reply).
                    let mut b = vec![0, 0x10, 0x15, 0x18, 0x00, 0x01, 0x02, 0x00, 0x00];
                    let c = modbus_crc16(&b);
                    b.extend_from_slice(&c.to_le_bytes());
                    b
                } else if update {
                    let mut b = vec![addr, 0x10, 0x15, 0x19, 0x00, 0x01, 0x02, 0x00, 0x01];
                    let c = modbus_crc16(&b);
                    b.extend_from_slice(&c.to_le_bytes());
                    b
                } else {
                    let mut b = vec![addr, 0x04, 0x10 + k as u8, 0x00, 0x00, [18, 26, 9][k]];
                    let c = modbus_crc16(&b);
                    b.extend_from_slice(&c.to_le_bytes());
                    b
                };
                let end = t + b.len() as u64 * byte;
                if self.verbose && std::env::var_os("BANK_SIM_PC").is_some() {
                    println!("{:>9.3}   pc request {tx} to {addr} (first {first}) until {:.3}", t as f64 / 1e6, end as f64 / 1e6);
                }
                self.rs_start(seg, Wire { node: PC, start: t, end, bytes: b, modbus: Some(Mb::Request { tx }) });
                pc.last_activity = end;
                if update && addr == 0 {
                    // A broadcast: no reply to wait for.
                    pc.hush_until = end + 20_000_000;
                    pc.next_send = end + 20_000;
                } else {
                    pc.wait = Some((tx, end + 500_000));
                }
                if update && addr != 0 {
                    pc.update_tx = Some(tx);
                    self.stats.cov.pc_updates += 1;
                }
                // The next request's pause (batlog between two packs, the
                // updater after its hush).
                if let Some(&(_, _, _, _, gap)) = pc.queue.front() {
                    pc.next_send += gap;
                    pc.next_gap = gap;
                } else {
                    pc.next_gap = 0;
                }
            }
        }
        // Replies due: an FC04 reply (5 + 2n) or the write's 8-byte echo.
        let mut k = 0;
        while k < pc.replies.len() {
            let (at, j, tx, len, update) = pc.replies[k];
            if at > t {
                k += 1;
                continue;
            }
            pc.replies.swap_remove(k);
            let n = &mut self.nodes[j];
            if n.node.is_none() {
                continue;
            }
            let b = if update {
                let mut b = vec![n.addr.unwrap_or(0), 0x10, 0x15, 0x19, 0x00, 0x01];
                let c = modbus_crc16(&b);
                b.extend_from_slice(&c.to_le_bytes());
                b
            } else {
                let mut b = vec![n.addr.unwrap_or(0), 0x04, (len - 5) as u8];
                b.extend((0..len - 5).map(|i| (i as u8).wrapping_mul(37) | 1));
                let c = modbus_crc16(&b);
                b.extend_from_slice(&c.to_le_bytes());
                b
            };
            let end = t + b.len() as u64 * byte;
            if self.verbose && std::env::var_os("BANK_SIM_PC").is_some() {
                println!("{:>9.3}   pc reply {tx} from #{j} until {:.3}", t as f64 / 1e6, end as f64 / 1e6);
            }
            n.reply_end = Some((end, update));
            pc.last_activity = pc.last_activity.max(end);
            let s = n.segment as usize;
            self.rs_start(s, Wire { node: j, start: t, end, bytes: b, modbus: Some(Mb::Reply { tx }) });
        }
        // Our replies that have left: no longer owed, the transaction over,
        // the bus busy until now (`bus::replied`); after the 0x1519 echo the
        // pack restarts into the bootloader.
        for j in 0..self.nodes.len() {
            let Some((end, update)) = self.nodes[j].reply_end else { continue };
            if end > t {
                continue;
            }
            let n = &mut self.nodes[j];
            n.reply_end = None;
            let wall = n.wall(t);
            n.watch.replied(n.addr.unwrap_or(0), if update { 0x10 } else { 0x04 }, wall);
            n.coexist.external(wall);
            if update && n.node.is_some() {
                let d = self.rs_rng.range(8_000_000, 30_000_000);
                pc.boot = Some((j, t + 300_000 + d, t + 300_000));
                pc.update_to = t + 300_000 + d;
                pc.upd_target = Some(j);
                pc.upd_until = pc.update_to + 30_000_000;
                // Half the time another pack restarts during the session
                // (rs485-hub's case: it must hear the update before it sends).
                if self.rng.chance(0.5) {
                    pc.upd_reboot = Some(t + self.rs_rng.range(500_000, d));
                }
                pc.polls_at_disruption = u32::MAX;
                self.power_off(j, None);
                self.log(|| format!("update of #{j}: bootloader for {} s", d / 1_000_000));
            }
        }
        // The bootloader session: a 128-byte frame every 100 ms at 19200.
        if let Some((j, until, next)) = pc.boot {
            if t >= until {
                pc.boot = None;
                pc.polls_at_disruption = pc.polls;
                self.nodes[j].power_back = Some(t + 200_000);
                // The bootloader starts the new image: no power-on.
                self.nodes[j].warm_start = true;
            } else if t >= next {
                let len = 128usize;
                let end = t + len as u64 * 521;
                self.rs_start(seg, Wire { node: PC, start: t, end, bytes: vec![b':'; len], modbus: Some(Mb::Boot) });
                pc.boot = Some((j, until, t + 100_000));
                pc.last_activity = end;
            }
        }
        self.pc = Some(pc);
    }

    /// A BMS-Studio session (`--pc` faults): 20-60 reads of one pack, 20-50
    /// ms apart; or an UpdateBMS session on one pack.
    fn pc_fault(&mut self) {
        let t = self.t;
        let seg = 0usize;
        let live: Vec<u8> = self.nodes.iter().filter(|n| n.node.is_some() && n.segment == 0).filter_map(|n| n.addr).collect();
        let Some(&a) = live.get(self.rng.range(0, live.len().max(1) as u64 - 1) as usize) else { return };
        // An update only on a whole bus at rest (its checks see only it).
        let update = self.rng.chance(0.3) && self.split_until.is_none() && t > self.jam_until[0] + 2_000_000;
        let pc = self.pc.as_mut().unwrap();
        if pc.boot.is_some() || pc.update_window(t) {
            return;
        }
        pc.polls_at_disruption = pc.polls;
        if update {
            // Half the time the updater hushes the banks first (FC10
            // 0x1518 = 0 to address 0, `fwupdate`), then the 0x1519.
            if self.rng.chance(0.5) {
                pc.queue.push_back((0, 0, true, false, 0));
            }
            pc.queue.push_back((a, 0, true, false, 200_000));
            pc.upd_until = t + 60_000_000;
            self.log(|| format!("UpdateBMS: FC10 0x1519 to address {a}"));
        } else {
            let k = self.rng.range(20, 60);
            for i in 0..k {
                pc.queue.push_back((a, i as usize % 3, false, false, 0));
            }
            pc.next_send = t + self.rng.range(0, 50_000);
            self.stats.cov.pc_studio_bursts += 1;
            self.jam_until[seg] = self.jam_until[seg].max(t + k * 150_000 + 1_000_000);
            self.last_fault = self.last_fault.max(t + k * 150_000 + 1_000_000);
            self.log(|| format!("BMS-Studio: {k} reads of address {a}"));
        }
    }

    fn pc_next_event(&self) -> u64 {
        let Some(pc) = &self.pc else { return u64::MAX };
        // The next poll once the last is done (its end wakes us otherwise).
        let mut next = if pc.queue.is_empty() && pc.wait.is_none() && pc.boot.is_none() { pc.next_poll } else { u64::MAX };
        if let Some((_, until)) = pc.wait {
            next = next.min(until);
        } else if !pc.queue.is_empty() && pc.boot.is_none() {
            next = next.min(pc.next_send.max(self.t));
        }
        for r in &pc.replies {
            next = next.min(r.0);
        }
        if let Some((_, until, nf)) = pc.boot {
            next = next.min(until).min(nf);
        }
        for n in &self.nodes {
            if let Some((e, _)) = n.reply_end {
                next = next.min(e);
            }
        }
        next
    }

    /// The bus watch of pack `i` lets the bank send (`bank_rs485::pc_quiet`).
    fn pc_quiet(&self, i: usize) -> bool {
        let t = self.t;
        let n = &self.nodes[i];
        let w = n.wall(t);
        !n.watch.update_in_progress(w) && !n.watch.transaction_open(w) && !n.watch.reply_pending()
    }

    /// Nothing on the wire that the pack's UART has seen, nothing heard
    /// and not yet processed: its listen-before-talk.
    fn rs_idle(&self, i: usize) -> bool {
        let t = self.t;
        let r = self.rs.as_ref().unwrap();
        let n = &self.nodes[i];
        let on_wire = r.cluster[n.segment as usize].as_ref().is_some_and(|c| c.wires.iter().any(|w| w.start + r.byte_us <= t));
        !on_wire && n.rs_rx.is_empty()
    }

    /// The pack's next poll: its mac's next window, woken with latency.
    fn rs_rewake(&mut self, i: usize) {
        let t = self.t;
        let n = &mut self.nodes[i];
        let Some(m) = n.mac.as_ref() else { return };
        let lus = n.local_us(t);
        match m.next_wake(lus) {
            None => {
                n.mac_wake = u64::MAX;
                n.mac_target = None;
            }
            Some(w) if n.mac_target != Some(w) => {
                n.mac_target = Some(w);
                let d = (w.wrapping_sub(lus) as i32).max(0) as u64;
                n.mac_wake = t + d + latency(&mut self.rs_rng);
            }
            Some(_) => {}
        }
    }

    /// What the pack really sent (the truth the bank checks use).
    fn rs_sent(&mut self, i: usize, bytes: &[u8], end: u64) {
        for f in openseplos::bank::link::rs485::Frames::new(bytes) {
            let n = &mut self.nodes[i];
            let Some(id) = PrivId::decode(&f) else { continue };
            match id.kind {
                Kind::Heartbeat => {
                    n.last_hb_tx = Some(end);
                    n.hb_since.get_or_insert(end);
                }
                Kind::BlockReq if n.role == Role::Master => self.stats.cov.cold_start_fetch += 1,
                Kind::Status if id.aux & 7 == Page::Limits as u8 => {
                    if let PageData::Limits(l) = PageData::decode(Page::Limits, &f.data) {
                        n.sent_limits.push_back((end, l));
                        if n.sent_limits.len() > 64 {
                            n.sent_limits.pop_front();
                        }
                    }
                }
                Kind::Status if id.aux & 7 == Page::Meas as u8 => {
                    if let PageData::Meas(m) = PageData::decode(Page::Meas, &f.data) {
                        n.sent_current.push_back(m.current_da);
                        if n.sent_current.len() > 64 {
                            n.sent_current.pop_front();
                        }
                    }
                }
                _ => {}
            }
        }
    }

    /// The RS485 events due at `t`, for every pack.
    fn rs_step(&mut self) {
        let t = self.t;
        for seg in 0..2 {
            let r = self.rs.as_ref().unwrap();
            let byte = r.byte_us;
            while self.rs.as_ref().unwrap().cluster[seg].as_ref().is_some_and(|c| c.taken + RX_BUF * byte <= t.min(c.end)) {
                self.rs_finalize(seg, false);
            }
            if self.rs.as_ref().unwrap().cluster[seg].as_ref().is_some_and(|c| c.end + byte <= t) {
                self.rs_finalize(seg, true);
            }
        }
        for i in 0..self.nodes.len() {
            if self.nodes[i].node.is_none() {
                continue;
            }
            // Bursts heard.
            while self.nodes[i].rs_rx.front().is_some_and(|x| x.at <= t) {
                let item = self.nodes[i].rs_rx.pop_front().unwrap();
                self.rs_hear(i, item);
                if self.nodes[i].node.is_none() {
                    break;
                }
            }
            // Our burst left the transmitter.
            if self.nodes[i].tx_end.is_some_and(|e| e <= t) {
                let n = &mut self.nodes[i];
                n.tx_end = None;
                let lus = n.local_us(t);
                n.mac.as_mut().unwrap().on_sent(lus);
                self.rs_rewake(i);
            }
        }
    }

    /// Polls the packs whose turn may have come.
    fn rs_poll(&mut self) {
        let t = self.t;
        for i in 0..self.nodes.len() {
            if self.nodes[i].node.is_none() || self.nodes[i].mac_wake > t {
                continue;
            }
            let idle = self.rs_idle(i) && self.pc_quiet(i);
            let byte = self.rs.as_ref().unwrap().byte_us;
            let n = &mut self.nodes[i];
            let (local, lus) = (n.wall(t), n.local_us(t));
            let idle = idle && n.coexist.may_send(local);
            let mut out = [0u8; BURST_MAX];
            let sent = n.mac.as_mut().unwrap().poll(lus, local, idle, &mut out);
            if self.verbose && std::env::var("BANK_SIM_MAC").ok().and_then(|v| v.parse::<usize>().ok()) == Some(i) {
                let m = n.mac.as_ref().unwrap();
                println!("{:>9.3}   poll #{i} idle {idle} sent {sent:?} wake {:?} lus {lus} rx {:?} held {} coexist {:?}", t as f64 / 1e6, m.next_wake(lus), n.rs_rx.iter().map(|x| x.at).collect::<Vec<_>>(), n.watch.update_in_progress(n.wall(t)), n.coexist);
            }
            n.mac_target = None;
            n.mac_wake = u64::MAX;
            if let Some(len) = sent {
                let end = t + len as u64 * byte;
                n.tx_end = Some(end);
                if self.verbose {
                    let kinds: Vec<String> = openseplos::bank::link::rs485::Frames::new(&out[..len])
                        .filter_map(|f| PrivId::decode(&f))
                        .map(|id| format!("{:?}{}@{}", id.kind, if matches!(id.kind, Kind::Status | Kind::Block) { (id.aux & 7).to_string() } else { String::new() }, id.src))
                        .collect();
                    if std::env::var_os("BANK_SIM_RS").is_some() || kinds.iter().any(|k| !k.starts_with("Heartbeat") && !k.starts_with("Status")) {
                        println!("{:>9.3}   rs tx #{i} s{} {}", t as f64 / 1e6, n.segment, kinds.join(" "));
                    }
                    if std::env::var_os("BANK_SIM_PC").is_some() {
                        println!("            coexist {:?} local {}", n.coexist, local);
                    }
                }
                let seg = n.segment as usize;
                let aware = n.watch.update_in_progress(n.wall(t));
                n.watch.transmitted();
                self.stats.cov.rs_bursts += 1;
                self.rs_sent(i, &out[..len], t);
                if self.pc.as_ref().is_some_and(|p| p.update_window(t)) {
                    if aware {
                        self.stats.cov.pc_bank_in_update += 1;
                        self.violation("pc-update", format!("#{i} sent a bank burst during an update it had heard"));
                    } else if self.pc.as_ref().is_some_and(|p| p.boot.is_some()) {
                        // Started during the bootloader session: it saw
                        // only foreign bytes (at 115200) or nothing yet.
                        self.stats.cov.pc_bank_in_update_unaware += 1;
                    }
                }
                self.rs_start(seg, Wire { node: i, start: t, end, bytes: out[..len].to_vec(), modbus: None });
            }
            self.rs_rewake(i);
        }
    }

    fn rs_next_event(&self) -> u64 {
        let mut next = u64::MAX;
        let Some(r) = &self.rs else { return next };
        for c in r.cluster.iter().flatten() {
            next = next.min(c.end + r.byte_us);
            if c.taken + RX_BUF * r.byte_us <= c.end {
                next = next.min(c.taken + RX_BUF * r.byte_us);
            }
        }
        for n in &self.nodes {
            if n.node.is_some() {
                next = next.min(n.mac_wake);
                if let Some(e) = n.tx_end {
                    next = next.min(e);
                }
                if let Some(x) = n.rs_rx.front() {
                    next = next.min(x.at);
                }
            }
        }
        next
    }

    // ----- the event loop -----

    fn next_event(&self) -> u64 {
        let mut next = u64::MAX;
        for n in &self.nodes {
            if n.node.is_some() {
                next = next.min(n.next_tick);
                if let Some(&(at, _)) = n.rx.front() {
                    next = next.min(at);
                }
                next = next.min(n.inv_next);
            } else if let Some(b) = n.power_back {
                next = next.min(b);
            }
        }
        for s in 0..2u8 {
            if let Some(f) = &self.bus[s as usize].flight {
                next = next.min(f.end);
            } else if let Some(p) = self.pending(s) {
                next = next.min(p);
            }
        }
        next.min(self.gx.next_tx).min(self.rs_next_event()).min(self.pc_next_event())
    }

    fn run_to(&mut self, until: u64) {
        loop {
            let next = self.next_event().max(self.t);
            if next >= until {
                self.t = until;
                return;
            }
            self.t = next;
            let t = next;
            for s in 0..2u8 {
                if self.bus[s as usize].flight.as_ref().is_some_and(|f| f.end <= t) {
                    self.end_tx(s);
                }
            }
            if self.rs.is_some() {
                for i in 0..self.nodes.len() {
                    if self.nodes[i].node.is_none() && self.nodes[i].power_back.is_some_and(|b| b <= t) {
                        self.power_on(i);
                    }
                }
                self.rs_step();
                if self.pc.is_some() {
                    self.pc_step();
                }
            }
            for i in 0..self.nodes.len() {
                if self.nodes[i].node.is_none() {
                    if self.nodes[i].power_back.is_some_and(|b| b <= t) {
                        self.power_on(i);
                    }
                    continue;
                }
                while let Some(&(at, f)) = self.nodes[i].rx.front() {
                    if at > t {
                        break;
                    }
                    self.nodes[i].rx.pop_front();
                    let local = self.nodes[i].local(t);
                    if self.verbose && std::env::var("BANK_SIM_RX").ok().and_then(|v| v.parse::<usize>().ok()) == Some(i) {
                        if let Some(id) = PrivId::decode(&f).filter(|id| id.kind == Kind::Block) {
                            println!("{:>9.3}   rx #{i} Block {} from {}: {:02x?}", t as f64 / 1e6, id.aux & 7, id.src, f.data);
                        }
                    }
                    let n = &mut self.nodes[i];
                    if let Some(nd) = n.node.as_mut() {
                        nd.on_frame(local, &f);
                        if n.role == Role::Master && nd.role() != Role::Master {
                            n.role = nd.role();
                            n.inv_next = u64::MAX;
                            n.tx.retain(|x| !x.inverter);
                        }
                    }
                }
            }
            if self.gx.next_tx <= t {
                self.gx_tx();
            }
            for i in 0..self.nodes.len() {
                if self.nodes[i].node.is_some() && self.nodes[i].inv_next <= t {
                    self.inverter_slot(i);
                }
            }
            for i in 0..self.nodes.len() {
                if self.nodes[i].node.is_some() && self.nodes[i].next_tick <= t {
                    self.tick(i);
                    if self.rs.is_some() {
                        self.rs_rewake(i);
                    }
                }
            }
            if self.rs.is_some() {
                self.rs_poll();
            }
            for s in 0..2u8 {
                if self.bus[s as usize].flight.is_none() && self.pending(s).is_some_and(|p| p <= t) {
                    self.start_tx(s);
                }
            }
        }
    }

    fn heal(&mut self) {
        let t = self.t;
        self.split_until = None;
        self.stats.cov.heals += 1;
        if self.rs.is_some() {
            // RS485: the segments' members changed; a new election.
            self.no_master_since = [None; 2];
        }
        for n in &mut self.nodes {
            if n.segment != 0 {
                n.segment = 0;
            }
            n.stable_since = t;
        }
        self.gx.segment = 0;
        for b in &mut self.bus {
            if let Some(f) = b.flight.take() {
                b.busy_until = f.end;
            }
        }
        self.bus[0].busy_until = self.bus[0].busy_until.max(self.bus[1].busy_until);
        self.unstall();
        // Checked only when a pack was eligible at the heal (packs that are
        // rebooting through it are a cold start, not a heal).
        let eligible = self.nodes.iter().any(|n| n.live(t) && n.node.as_ref().unwrap().eligible(n.local(t)));
        self.heal_check_at = eligible.then_some(t + self.b_heal * 1000);
        self.heal_again = false;
        self.dual_since = [None; 2];
        self.dual_reported = [false; 2];
        self.last_heal = self.t;
        self.log(|| "heal".into());
    }

    // ----- invariants -----

    /// Pack `k` heard the update (its link paused since `from`).
    fn heard_update(&self, k: usize, from: u64) -> bool {
        let n = &self.nodes[k];
        n.paused_at + 100_000 >= from && n.paused_at > 0
    }

    /// During an update: every master keeps every pack that stayed online
    /// (the link is paused, not lost), and drops the updated one.
    fn check_update(&mut self) {
        let t = self.t;
        let Some(pc) = self.pc.as_ref() else { return };
        let Some(from) = pc.update_from.filter(|&f| t >= f + 300_000 && t < pc.upd_until) else { return };
        if pc.upd_reported {
            return;
        }
        let (target, members, masters) = (pc.upd_target, pc.upd_members.clone(), pc.upd_masters.clone());
        let mut errs: Vec<(&str, String)> = Vec::new();
        for &m in &masters {
            let mn = &self.nodes[m];
            if mn.node.is_none() || mn.role != Role::Master || mn.up_since >= from || Some(m) == target || !self.heard_update(m, from) {
                continue;
            }
            // While its link is paused: a pack lost after it is lost for
            // its own reasons (drops).
            if !mn.pause.paused() {
                continue;
            }
            let node = mn.node.as_ref().unwrap();
            let local = mn.local(t);
            let table = node.table();
            for &(mm, p) in &members {
                if mm != m {
                    continue;
                }
                let pn = &self.nodes[p];
                let Some(a) = pn.addr else { continue };
                if p == m || pn.segment != mn.segment {
                    continue;
                }
                let online = table.entry(a).is_some_and(|e| e.online(local, &table.t) && e.rank_name == Some(pn.name >> 16));
                if Some(p) == target {
                    if pn.node.is_none() && online {
                        errs.push(("update-target", format!("master #{m} still counts #{p}, the pack in its bootloader")));
                    }
                } else if pn.node.is_some() && pn.up_since < from && self.heard_update(p, from) && !online {
                    let e = table.entry(a);
                    let why = format!(
                        "hb age {:?}, rank {}",
                        e.and_then(|e| e.hb.map(|_| local.wrapping_sub(e.hb_at))),
                        e.is_some_and(|e| e.rank_name == Some(pn.name >> 16))
                    );
                    errs.push(("update-offline", format!("master #{m} lost #{p} (address {a}) during an update ({why})")));
                }
            }
        }
        // The bank's values to the GX do not change while paused (the
        // updated pack gone, every other pack kept).
        let mut first_seen: Vec<(usize, u8)> = Vec::new();
        for &m in &masters {
            let mn = &self.nodes[m];
            if mn.node.is_none() || mn.role != Role::Master || Some(m) == target || !self.heard_update(m, from) || !mn.pause.paused() || t < mn.paused_at + 300_000 {
                continue;
            }
            match self.pc.as_ref().unwrap().upd_online.iter().find(|x| x.0 == m) {
                Some(&(_, n0)) if n0 != mn.bank.online => {
                    errs.push(("update-aggregate", format!("master #{m} reports {} packs online while paused, {n0} when the pause began", mn.bank.online)));
                }
                Some(_) => {}
                None => first_seen.push((m, mn.bank.online)),
            }
        }
        self.pc.as_mut().unwrap().upd_online.extend(first_seen);
        // No two masters during the update and after it (the packs that
        // heard it, and packs that started meanwhile).
        let live: Vec<usize> = (0..self.nodes.len()).filter(|&k| self.nodes[k].node.is_some() && self.nodes[k].segment == 0).collect();
        let masters_now: Vec<usize> = live.iter().copied().filter(|&k| self.nodes[k].role == Role::Master).collect();
        // (A bank with a master that stays; a pre-emption by the inverter's
        // pack is the design.)
        // (One master when the update came: an election still racing then
        // is frozen with the pause and settles after it.)
        let stays = masters.len() == 1 && masters.iter().any(|&m| Some(m) != target && self.nodes[m].node.is_some() && self.nodes[m].up_since < from);
        let invs = masters_now.iter().filter(|&&k| self.nodes[k].node.as_ref().unwrap().inv(self.nodes[k].local(t))).count();
        if masters_now.len() >= 2 && stays && !(invs >= 1 && invs < masters_now.len()) {
            errs.push(("update-dual", format!("masters {masters_now:?} during an update")));
        }
        // A pack that started during it joins like a new pack: no address a
        // pack that stayed holds.
        // (After a 0x1519 that failed, the named pack stays but was dropped
        // from the tables, and is silent for the 20 s hold: a pack starting
        // then may take its address until the bank talks again; counted.)
        let failed = target.is_none();
        for &j in &live {
            let jn = &self.nodes[j];
            if jn.up_since < from || Some(j) == target || failed {
                continue;
            }
            if let Some(a) = jn.addr {
                // A pack that held its address before the update (counted
                // by a master then); two new packs racing for one address
                // are a claim race like any other.
                let held = |k: usize| members.iter().any(|&(_, p)| p == k);
                if let Some(&k) = live.iter().find(|&&k| k != j && self.nodes[k].up_since < from && held(k) && self.nodes[k].addr == Some(a)) {
                    errs.push(("update-joiner-dup", format!("#{j}, started during the update, holds {a} as #{k} does")));
                }
            }
        }
        self.stats.cov.upd_checks += 1;
        if !errs.is_empty() {
            self.pc.as_mut().unwrap().upd_reported = true;
            for (k, e) in errs {
                self.violation(k, e);
            }
        }
    }

    /// A node's consistent chain against the wires: wrong for longer than
    /// the chain and the bank can know (the chain's HOLD and 4 cycles, a
    /// page, the pack timeout) is a violation.
    fn check_chain(&mut self) {
        let t = self.t;
        if self.chain.is_none() {
            return;
        }
        let hb = self.rs.as_ref().map_or(200, |r| r.t.hb_period as u64);
        // The master is the inverter's pack when one is eligible: the
        // chain's TOP never keeps a master without INV (a pre-emption
        // follows within its 2 s, plus heartbeats).
        let masters: Vec<usize> = (0..self.nodes.len()).filter(|&k| self.nodes[k].node.is_some() && self.nodes[k].role == Role::Master).collect();
        let inv_of = |k: usize| self.nodes[k].node.as_ref().is_some_and(|x| x.inv(self.nodes[k].local(t)));
        let elig_inv = (0..self.nodes.len()).any(|k| {
            let nk = &self.nodes[k];
            nk.node.as_ref().is_some_and(|x| x.inv(nk.local(t)) && x.eligible(nk.local(t))) && nk.role != Role::Master
        });
        // An update's pause stops every election (none counted).
        let paused = self.nodes.iter().any(|n| n.node.is_some() && n.pause.paused());
        if masters.len() == 1 && !inv_of(masters[0]) && elig_inv && !paused {
            self.stats.cov.chain_noinv_master_steps += 1;
            let since = *self.chain_noinv_since.get_or_insert(t);
            let bound = (self.rs.as_ref().map_or(5_000, |r| (r.t.preempt + r.t.inv_stable) as u64) + 10 * hb) * 1000 + 2_000_000;
            if t - since > bound && !self.chain_noinv_reported {
                self.chain_noinv_reported = true;
                self.violation("chain-inv", format!("master #{} without INV for {} ms while an eligible pack hears the inverter", masters[0], (t - since) / 1000));
            }
        } else {
            self.chain_noinv_since = None;
            self.chain_noinv_reported = false;
        }
        let lag = (7 * 1000 + 6 * hb) * 1000;
        for i in 0..self.nodes.len() {
            // The consistent chain in use (`Node::chain_consistent`).
            let used = self.nodes[i].node.as_ref().and_then(|n| n.chain_consistent());
            let ok = match used {
                Some((top, count)) if self.chain_true(i, top, count) => true,
                Some((top, count)) if self.chain_coincidence(i, top, count) => {
                    self.stats.cov.chain_coincidence += 1;
                    true
                }
                Some(_) => false,
                None => true,
            };
            // A paused pack's time stands still (`PauseClock`): its view
            // counts from the resume.
            let ok = ok || self.nodes[i].node.is_none() || self.nodes[i].pause.paused();
            if ok {
                self.nodes[i].chain_wrong_since = None;
                continue;
            }
            let since = *self.nodes[i].chain_wrong_since.get_or_insert(t);
            if t - since > lag && !self.nodes[i].chain_wrong_reported {
                self.nodes[i].chain_wrong_reported = true;
                let v = used.unwrap();
                let c = self.chain.as_ref().unwrap();
                let detail: Vec<String> = c.order.iter().enumerate().map(|(k, &j)| format!("{j}:{}{}s{}:{:?}/{:?}/{:?}{}", if self.nodes[j].node.is_some() { "up" } else { "off" }, self.nodes[j].addr.map_or(String::new(), |a| format!("@{a}")), self.nodes[j].segment, c.info[j].status, c.info[j].position, c.info[j].count, if k + 1 == c.order.len() || c.linked(k, t) { "" } else { " CUT" })).collect();
                self.violation("chain-false", format!("#{i} uses a consistent chain (top, count) {v:?} for {} ms; the wires (pack:power@address segment:status/position/count): {}", (t - since) / 1000, detail.join(", ")));
            }
        }
    }

    // ----- `--attack` -----

    /// The scenario: no other faults; the NAMEs of a duplicate pair.
    fn make_attack(&mut self, kind: AttackKind, seed: u64) {
        self.fault_rate = 1e-9;
        if kind == AttackKind::Dup && self.nodes.len() >= 2 {
            self.nodes[1].name = self.nodes[0].name;
            // Two addresses (equal NAMEs cannot settle one between them).
            let used: Vec<u8> = self.nodes[2..].iter().filter_map(|n| n.persisted.address).collect();
            let mut free = (1..=16u8).filter(|a| !used.contains(a));
            for k in 0..2 {
                if let Some(a) = free.next() {
                    self.nodes[k].persisted.address = Some(a);
                }
            }
        }
        self.attack = Some(Attack {
            kind,
            rng: Rng(seed ^ 0xA77A_C4ED),
            next: 8_000_000,
            fakes: Vec::new(),
            next_claim: 0,
            write_src: None,
            req: 0,
            toggle: false,
            noise_until: 0,
            noise_p: 0.0,
            next_noise: 8_000_000,
            gx_lost: false,
            dup_since: None,
            dup_reported: false,
        });
    }

    /// A frame from the attacker straight into every live pack of a segment.
    fn deliver(&mut self, seg: u8, f: Frame) {
        let t = self.t;
        for n in &mut self.nodes {
            if n.segment == seg && n.live(t) {
                let at = (t + 200).max(n.rx_last);
                n.rx_last = at;
                n.rx.push_back((at, f));
            }
        }
    }

    fn attack_step(&mut self) {
        use openseplos::bank::name::{claim_aux, ident, tag};
        use openseplos::bank::status::{HbRole, Heartbeat};
        let Some(mut a) = self.attack.take() else { return };
        let t = self.t;
        if t >= a.next && t < self.fault_end {
            match a.kind {
                AttackKind::Fake | AttackKind::FakeClaim => {
                    if a.fakes.is_empty() {
                        let used: Vec<u8> = self.nodes.iter().flat_map(|n| [n.persisted.address, n.addr]).flatten().collect();
                        let k = 1 + (self.seed % 3) as usize;
                        let addrs: Vec<u8> = (1..=16u8).rev().filter(|x| !used.contains(x)).take(k).collect();
                        for addr in addrs {
                            a.fakes.push((addr, a.rng.next() | 1));
                        }
                    }
                    let claim = a.kind == AttackKind::FakeClaim && t >= a.next_claim;
                    for &(addr, name) in &a.fakes.clone() {
                        if claim {
                            self.deliver(0, PrivId { kind: Kind::Claim, aux: claim_aux(name), tag: tag(name), src: addr }.frame(name.to_le_bytes()));
                        }
                        let hb = Heartbeat { role: HbRole::Follower, charge_on: true, discharge_on: true, master: openseplos::bank::NO_MASTER, rank_name: name >> 16, ..Heartbeat::default() };
                        self.deliver(0, PrivId { kind: Kind::Heartbeat, aux: claim_aux(name), tag: tag(name), src: addr }.frame(hb.encode()));
                        let l = PageData::Limits(Limits { cvl_10mv: 5600, ccl_da: 3000, dcl_da: 3000, alarms: 0 });
                        let aux = Page::Limits as u8 | ((ident(name) >> 8) as u8) << 3;
                        self.deliver(0, PrivId { kind: Kind::Status, aux, tag: tag(name), src: addr }.frame(l.encode()));
                    }
                    if claim {
                        a.next_claim = t + 5_000_000;
                    }
                    a.next = t + 200_000;
                }
                AttackKind::Write => {
                    let master = self.nodes.iter().find(|n| n.segment == 0 && n.role == Role::Master && n.live(t)).and_then(|n| n.addr);
                    if a.write_src.is_none() {
                        let used: Vec<u8> = self.nodes.iter().flat_map(|n| [n.persisted.address, n.addr]).flatten().collect();
                        a.write_src = (1..=16u8).rev().find(|x| !used.contains(x));
                    }
                    if let (Some(m), Some(src)) = (master, a.write_src) {
                        let mut d = [0u8; 8];
                        d[..2].copy_from_slice(&a.req.to_le_bytes());
                        d[2] = field::FULL_CHARGE_REQUEST_DAYS;
                        d[4..6].copy_from_slice(&(if a.toggle { 3u16 } else { 200 }).to_le_bytes());
                        a.req = a.req.wrapping_add(1);
                        a.toggle = !a.toggle;
                        self.stats.cov.attack_writes += 1;
                        self.deliver(0, PrivId { kind: Kind::Write, aux: m, tag: 0x5A, src }.frame(d));
                    }
                    a.next = t + 300_000;
                }
                AttackKind::Noise => {
                    if t >= a.next_noise {
                        a.noise_until = t + a.rng.range(4_000_000, 10_000_000);
                        a.noise_p = 0.12 + a.rng.f() * 0.10;
                        a.next_noise = a.noise_until + a.rng.range(5_000_000, 10_000_000);
                        self.stats.cov.attack_noise_windows += 1;
                        self.log(|| "noise".into());
                    }
                    if a.noise(t) {
                        self.stats.cov.attack_noise_passive_steps += self.nodes.iter().filter(|n| n.live(t) && n.tec >= 128).count() as u64;
                    }
                    a.next = t + 10_000;
                }
                AttackKind::Dup => {}
            }
        }
        if a.kind == AttackKind::Noise {
            let lost = self.gx.on && t - self.gx.last_keepalive > 5_050_000;
            if lost && !a.gx_lost && a.noise_until > 0 && t < a.noise_until + 1_000_000 {
                self.stats.cov.attack_noise_gx_lost += 1;
            }
            a.gx_lost = lost;
        }
        if a.kind == AttackKind::Dup && self.nodes.len() >= 2 {
            let (x, y) = (&self.nodes[0], &self.nodes[1]);
            let both = x.live(t) && y.live(t) && x.addr.is_some() && y.addr.is_some() && x.segment == y.segment;
            if both {
                let since = *a.dup_since.get_or_insert(t);
                if t - since > 3_000_000 {
                    self.stats.cov.attack_dup_checks += 1;
                    let seg = x.segment;
                    let charging: Vec<(usize, u16)> = (0..self.nodes.len())
                        .filter(|&i| self.nodes[i].segment == seg && self.nodes[i].role == Role::Master && self.nodes[i].live(t) && self.nodes[i].bank.ccl_da > 0)
                        .map(|i| (i, self.nodes[i].bank.ccl_da))
                        .collect();
                    if !charging.is_empty() && !a.dup_reported {
                        a.dup_reported = true;
                        if self.verbose {
                            let nd = &self.nodes[charging[0].0];
                            let table = nd.node.as_ref().unwrap().table();
                            for (k, e) in table.entries.iter().enumerate().filter(|(_, e)| e.hb.is_some()) {
                                let on = e.online(nd.local(t), &table.t);
                                println!("    addr {} rank {:x?} claimed {} online {on} chg {:?} ccl {:?}", k + 1, e.rank_name, e.claimed, e.hb.map(|h| h.charge_on), e.limits.map(|x| x.ccl_da));
                            }
                            println!("    the duplicate rank {:x}", self.nodes[0].name >> 16);
                        }
                        self.violation("dup-charging", format!("masters (pack, CCL) {charging:?} charge with a duplicate NAME on the bus"));
                    }
                }
            } else {
                a.dup_since = None;
                a.dup_reported = false;
            }
        }
        self.attack = Some(a);
    }

    fn check(&mut self) {
        let t = self.t;
        let n = self.nodes.len();
        self.check_update();
        self.check_chain();
        if let (Some(start), None) = (self.cold, self.full_at) {
            let live: Vec<usize> = (0..n).filter(|&i| self.nodes[i].node.is_some()).collect();
            let masters: Vec<usize> = live.iter().copied().filter(|&i| self.nodes[i].role == Role::Master).collect();
            let mut addrs: Vec<u8> = live.iter().filter_map(|&i| self.nodes[i].addr).collect();
            addrs.sort();
            addrs.dedup();
            let full = live.len() == n && addrs.len() == n && masters.len() == 1 && {
                let mn = &self.nodes[masters[0]];
                let table = mn.node.as_ref().unwrap().table();
                table.online(mn.local(t)).count() == n
            };
            if full {
                self.full_at = Some(t);
                self.stats.full_bank.add((t - start) / 1000);
                // The master the chain's top (the hint), or the inverter's.
                if let Some(c) = &self.chain {
                    let m = masters[0];
                    let inv = |k: usize| self.nodes[k].node.as_ref().is_some_and(|x| x.inv(self.nodes[k].local(t)));
                    let any_inv = live.iter().any(|&k| inv(k));
                    if c.info[m].top {
                        self.stats.cov.chain_full_master_top += 1;
                    } else if any_inv && inv(m) {
                        self.stats.cov.chain_full_master_inv += 1;
                    } else {
                        self.stats.cov.chain_full_master_other += 1;
                        // A whole chain and no inverter: the top's LEAD
                        // decides the first election (`Node::takeover_hold`).
                        if c.whole_at_boot && !any_inv {
                            let top = live.iter().find(|&&k| c.info[k].top);
                            self.violation("chain-cold-top", format!("master #{m} at a full bank, the top #{top:?}, no inverter"));
                        }
                    }
                }
                if t - start > 15_000_000 && std::env::var_os("BANK_SIM_SLOW").is_some() {
                    println!("slow cold start: seed {} full bank after {} ms, noise holds so far {}", self.seed, (t - start) / 1000, self.stats.cov.noise_holds);
                }
            } else if t > start + 55_000_000 {
                self.full_at = Some(t);
                self.violation("cold-no-bank", format!("no full bank {} ms after a simultaneous start", (t - start) / 1000));
            }
        }
        if let Some(r) = &self.rs {
            // The GX hangs on its pack's CAN2: its segment is that pack's.
            let g = r.gx_pack;
            self.gx.segment = self.nodes[g].segment;
            let nd = &self.nodes[g];
            let fit = self.gx.on
                && nd.node.as_ref().is_some_and(|x| x.address().is_some() && x.inv_heard(nd.local(t)))
                && t >= nd.up_since + 500_000
                && nd.can_state(t) == CanState::Active;
            let r = self.rs.as_mut().unwrap();
            if fit {
                r.gx_fit_since.get_or_insert(t);
            } else {
                r.gx_fit_since = None;
            }
            // The update holds (`bus::update_in_progress`): until every
            // pack of a segment may talk again, the checks wait, as through
            // a jam (a pack that heard bank collisions during its hold
            // holds longer).
            for nd in &self.nodes {
                if nd.node.is_some() && nd.pause.paused() {
                    let s = nd.segment as usize;
                    self.jam_until[s] = self.jam_until[s].max(t);
                    self.last_fault = self.last_fault.max(t);
                }
            }
            for nd in &self.nodes {
                match nd.mac.as_ref().map(|m| m.state(nd.wall(t))) {
                    Some(CanState::Passive) => self.stats.cov.rs_passive_steps += 1,
                    Some(CanState::Blocked) => self.stats.cov.rs_blocked_steps += 1,
                    Some(CanState::BusOff) => self.stats.cov.rs_busoff_steps += 1,
                    _ => {}
                }
            }
        }
        for seg in 0..2u8 {
            let s = seg as usize;
            let members: Vec<usize> = (0..n).filter(|i| self.nodes[*i].segment == seg && self.nodes[*i].live(t)).collect();
            let masters: Vec<usize> = members.iter().copied().filter(|i| self.nodes[*i].role == Role::Master).collect();
            let eligible = members.iter().any(|&i| {
                let nd = &self.nodes[i];
                nd.node.as_ref().unwrap().eligible(nd.local(t)) && nd.can_state(t) == CanState::Active
            });
            // Two masters.
            if masters.len() >= 2 {
                let since = *self.dual_since[s].get_or_insert(t);
                // Two masters that cannot hear each other through a jam:
                // from its end (they keep their roles, `LinkState::Blocked`).
                let since = since.max(self.jam_until[s]).min(t);
                // Excused: a master's receiver in a drop burst (an outage of
                // 30-80 % for up to 2 s) during the window; counted apart.
                let outage = masters.iter().any(|&m| self.nodes[m].burst_until > since && self.nodes[m].burst_from <= t);
                if t - since > self.b_dual * 1000 && !self.dual_reported[s] && outage {
                    self.dual_reported[s] = true;
                    self.stats.cov.dual_master_long_in_outage += 1;
                }
                if t - since > self.b_dual * 1000 && !self.dual_reported[s] {
                    self.dual_reported[s] = true;
                    self.violation("dual-master", format!("segment {seg}: masters {masters:?} for {} ms", (t - since) / 1000));
                }
            } else if let Some(since) = self.dual_since[s].take() {
                self.dual_reported[s] = false;
                self.stats.dual_window.add((t - since) / 1000);
                self.stats.cov.dual_master_windows += 1;
            }
            // No master.
            if masters.is_empty() && eligible {
                let since = *self.no_master_since[s].get_or_insert(t);
                let since = since.max(self.jam_until[s]).min(t);
                if t - since > self.b_no_master * 1000 && !self.no_master_reported[s] {
                    self.no_master_reported[s] = true;
                    self.violation("no-master", format!("segment {seg}: no master for {} ms with eligible packs {members:?}", (t - since) / 1000));
                }
            } else if !masters.is_empty() {
                if let Some(since) = self.no_master_since[s].take() {
                    if self.had_master[s] {
                        self.stats.election_failover.add((t - since) / 1000);
                        self.stats.cov.takeovers_after_loss += 1;
                    }
                }
                self.no_master_reported[s] = false;
                self.had_master[s] = true;
                if !self.cold_measured {
                    self.cold_measured = true;
                    if self.all_at_once {
                        self.stats.election_cold.add((t - self.first_power) / 1000);
                    }
                }
            } else {
                self.no_master_since[s] = None;
            }
            // GX: a gap in its keepalives while its segment loses the master
            // (RS485: gaps measured in gx_rx).
            if self.gx.on && self.gx.segment == seg {
                if !self.gx.service || self.rs.is_some() {
                    self.gx.gap = None;
                }
                if self.rs.is_none() && masters.is_empty() && self.gx.gap.is_none() && self.gx.service && t - self.gx.last_keepalive < 2_000_000 {
                    self.gx.gap = Some((self.gx.last_keepalive, true));
                }
                if let Some((_, ok)) = &mut self.gx.gap {
                    *ok &= eligible;
                }
                if eligible {
                    self.gx.eligible_since.get_or_insert(t);
                } else {
                    self.gx.eligible_since = None;
                }
                if self.gx.service && t - self.gx.last_keepalive > 5_050_000 {
                    self.gx.service = false;
                    // RS485: the GX pack fit long enough to pre-empt any
                    // master and talk; losing it otherwise is by design.
                    let had = match &self.rs {
                        Some(r) if r.gx_all => self.gx.eligible_since.is_some_and(|e| t - e > 5_050_000),
                        Some(r) => r.gx_fit_since.is_some_and(|f| {
                            t - f > 5_050_000 + (r.t.preempt + r.t.inv_stable + 2 * r.t.stagger + 4 * r.t.hb_period) as u64 * 1000
                        }),
                        None => self.gx.eligible_since.is_some_and(|e| t - e > 5_050_000),
                    };
                    if had {
                        self.stats.cov.gx_battery_lost += 1;
                        self.violation("gx-lost", format!("the GX lost the battery with eligible packs {members:?}"));
                    } else {
                        self.stats.cov.gx_battery_lost_no_pack += 1;
                    }
                }
            }
            // Addresses.
            let mut seen: Vec<(u8, usize)> = members.iter().filter_map(|&i| self.nodes[i].addr.map(|a| (a, i))).collect();
            seen.sort_unstable();
            let mut dups: Vec<u8> = Vec::new();
            for w in seen.windows(2) {
                if w[0].0 == w[1].0 && !dups.contains(&w[0].0) {
                    dups.push(w[0].0);
                }
            }
            for &(sg, a, since, _) in &self.addr_dup_since {
                if sg == seg && !dups.contains(&a) {
                    self.stats.dup_window.add((t - since) / 1000);
                }
            }
            self.addr_dup_since.retain(|(sg, a, _, _)| *sg != seg || dups.contains(a));
            for a in dups {
                if !self.addr_dup_since.iter().any(|(sg, x, _, _)| *sg == seg && *x == a) {
                    self.addr_dup_since.push((seg, a, t, false));
                    self.stats.cov.claims_contended += 1;
                }
            }
            for k in 0..self.addr_dup_since.len() {
                let (sg, a, since, rep) = self.addr_dup_since[k];
                // A pack that listened through a jam heard nobody: from its end.
                let since = since.max(self.jam_until[sg as usize]);
                if sg == seg && !rep && t > since && t - since > self.b_addr_dup * 1000 {
                    self.addr_dup_since[k].3 = true;
                    self.violation("address-dup", format!("segment {seg}: address {a} held twice for {} ms", (t - since) / 1000));
                }
            }
            // Configuration converges to the master's block.
            if masters.len() == 1 {
                let m = masters[0];
                let mid = self.nodes[m].node.as_ref().unwrap().block().id();
                let stable = |i: usize| {
                    let nd = &self.nodes[i];
                    nd.addr.is_some() && t - nd.stable_since > 3_000_000 && t - nd.up_since > 3_000_000
                };
                let behind: Vec<usize> = members.iter().copied().filter(|&i| stable(i) && self.nodes[i].node.as_ref().unwrap().block().id() != mid).collect();
                match &self.converge_start[s] {
                    Some((_, id)) if *id == mid => {}
                    _ => self.converge_start[s] = Some((t, mid)),
                }
                let all_in = members.iter().all(|&i| self.nodes[i].node.as_ref().unwrap().block().id() == mid);
                if all_in {
                    if let Some((start, _)) = self.converge_start[s] {
                        if start > 0 && t > start {
                            self.stats.converge.add((t - start) / 1000);
                        }
                    }
                    self.converge_start[s] = Some((0, mid));
                }
                let fresh_master = t - self.nodes[m].master_since < 3_000_000;
                for &i in &members {
                    let nd = &mut self.nodes[i];
                    if fresh_master || !behind.contains(&i) {
                        nd.behind_since = None;
                        nd.behind_reported = false;
                        continue;
                    }
                    let since = *nd.behind_since.get_or_insert(t);
                    // Through a jam (or the PC tools' hold) nothing moves.
                    let since = since.max(self.jam_until[s]).min(t);
                    if t - since > self.b_converge * 1000 && !nd.behind_reported {
                        nd.behind_reported = true;
                        self.violation("config-converge", format!("segment {seg}: #{i} not on master #{m}'s block for {} ms", (t - since) / 1000));
                        if self.verbose {
                            let nd = &self.nodes[i];
                            let node = nd.node.as_ref().unwrap();
                            let l = nd.local(t);
                            println!(
                                "    #{i}: addr {:?} role {:?} master {:?} unsynced {} block {:?}; master #{m} addr {:?} block {:?}",
                                node.address(),
                                node.role(),
                                node.master(l),
                                node.unsynced(),
                                node.block().id(),
                                self.nodes[m].addr,
                                self.nodes[m].node.as_ref().unwrap().block().id()
                            );
                        }
                    }
                }
            } else {
                self.converge_start[s] = None;
            }
        }
        // One master after a heal.
        if let Some(at) = self.heal_check_at {
            if t >= at {
                self.heal_check_at = None;
                // Unless another fault came after the heal.
                if self.split_until.is_none() && self.last_fault + self.b_heal * 1000 < t {
                    let masters = (0..n).filter(|i| self.nodes[*i].live(t) && self.nodes[*i].role == Role::Master).count();
                    let eligible = (0..n).any(|i| {
                        let nd = &self.nodes[i];
                        nd.live(t) && nd.node.as_ref().unwrap().eligible(nd.local(t))
                    });
                    self.stats.cov.heal_checks += 1;
                    // RS485: a pre-emption or a takeover race in flight
                    // ends when the heartbeat of the new master has gone
                    // round (up to two rounds): look once more then.
                    let again = self.rs.as_ref().map(|r| 2 * r.t.hb_period as u64 * 1000);
                    if masters != 1 && eligible && again.is_some() && !self.heal_again {
                        self.heal_again = true;
                        self.heal_check_at = Some(t + again.unwrap());
                    } else if masters != 1 && eligible {
                        self.violation("heal", format!("{masters} masters {} ms after the heal", self.b_heal));
                    }
                }
            }
        }
        // Per node.
        for i in 0..n {
            let nd = &self.nodes[i];
            let Some(node) = nd.node.as_ref() else { continue };
            let pack_changed = *node.pack_block() != nd.pack;
            if pack_changed {
                self.violation("protection", format!("#{i} pack block changed"));
            }
            let nd = &self.nodes[i];
            // A paused link (an update heard): from its end.
            let held = if nd.pause.paused() { t } else { nd.pause_end };
            let since = nd.stable_since.max(nd.up_since).max(nd.busoff_until).max(held);
            if nd.addr.is_none() && !nd.claimed_once && t > since && t - since > self.b_settle * 1000 && !nd.settle_reported && nd.live(t) {
                self.nodes[i].settle_reported = true;
                self.violation("settle", format!("#{i} not claimed {} ms after power-on", (t - since) / 1000));
            }
            let nd = &mut self.nodes[i];
            while nd.addr_changes.front().is_some_and(|&c| t - c > 30_000_000) {
                nd.addr_changes.pop_front();
            }
            if nd.addr_changes.len() > OSC_MAX {
                nd.addr_changes.clear();
                self.violation("address-oscillation", format!("#{i}: more than {OSC_MAX} address changes in 30 s"));
            }
        }
    }

    /// The table is the truth: every online entry a distinct real pack
    /// heard within the timeout, with limits it really sent; the bank values
    /// within n × the most limited pack, SOC within the packs.
    fn check_bank(&mut self, i: usize, local: u32) {
        let t = self.t;
        // `--attack dup`: two packs that cannot be told apart mix their
        // pages in every table; `attack_step` checks what is promised.
        if self.attack.as_ref().is_some_and(|a| a.kind == AttackKind::Dup) {
            return;
        }
        let nd = &self.nodes[i];
        let node = nd.node.as_ref().unwrap();
        let v = nd.bank;
        let table = node.table();
        let me = node.address();
        let mut ranks: Vec<u64> = Vec::new();
        let mut errs: Vec<(String, String)> = Vec::new();
        let (mut n_chg, mut min_chg, mut min_cvl) = (0u32, u32::MAX, u32::MAX);
        // Limited packs: (the highest CCL it sent in 8 s, the highest charge
        // current it reported).
        let mut lim: Vec<(u32, u32)> = Vec::new();
        let limiter_da = node.block().caps().limiter_da as u32;
        let (mut soc_lo, mut soc_hi) = (u16::MAX, 0u16);
        for (k, e) in table.entries.iter().enumerate() {
            let addr = k as u8 + 1;
            let Some(hb) = e.hb else { continue };
            let a = local.wrapping_sub(e.hb_at);
            if a >= table.t.pack_timeout + table.t.grace {
                continue;
            }
            let online = a < table.t.pack_timeout;
            let Some(rank) = e.rank_name else { continue };
            // Which pack is it?
            // `--attack`: a fake pack's entry, or one of two packs with one
            // NAME (`attack_step` checks those).
            if let Some(a) = &self.attack {
                if a.fakes.iter().any(|f| f.1 >> 16 == rank) {
                    if online {
                        self.stats.cov.attack_fake_entries += 1;
                    }
                    continue;
                }
                if a.kind == AttackKind::Dup && self.nodes.len() >= 2 && self.nodes[0].name >> 16 == rank {
                    continue;
                }
            }
            let Some(p) = self.nodes.iter().position(|x| x.name >> 16 == rank) else {
                errs.push(("table".into(), format!("#{i}: entry {addr} is no known pack")));
                continue;
            };
            let pn = &self.nodes[p];
            // A paused link (an update) froze the master's view: the
            // window reaches back over the pause.
            let held = {
                let m = &self.nodes[i];
                if m.pause.paused() {
                    t - m.paused_at
                } else if m.paused_at > 0 && t < m.pause_end + 10_000_000 {
                    m.pause_end.saturating_sub(m.paused_at)
                } else {
                    0
                }
            };
            let max_ccl = |w: u64| pn.sent_limits.iter().filter(|(at, _)| t - at <= w + held).map(|(_, l)| l.ccl_da as u32).max();
            if online {
                if ranks.contains(&rank) {
                    errs.push(("table".into(), format!("#{i}: pack #{p} counted twice")));
                }
                ranks.push(rank);
                if Some(addr) != me {
                    // RS485: a burst of six frames and a stalled receiver.
                    let rs_margin = self.rs.as_ref().map_or(0, |r| BURST_MAX as u64 * r.byte_us + 25_000);
                    let fresh = pn.last_hb_tx.is_some_and(|h| t - h <= (table.t.pack_timeout as u64 + 60) * 1000 + rs_margin + pn.max_delay_us.max(self.nodes[i].max_delay_us));
                    // A paused link (an update): its node's time stood still.
                    let paused = { let m = &self.nodes[i]; m.pause.paused() || t < m.pause_end + (table.t.pack_timeout as u64 + 2_000) * 1000 };
                    if !fresh && !paused {
                        errs.push(("stale".into(), format!("#{i}: pack #{p} online at {addr} without a heartbeat for {} ms", pn.last_hb_tx.map_or(u64::MAX, |h| (t - h) / 1000))));
                    }
                    if let Some(l) = e.limits {
                        if !pn.sent_limits.iter().any(|(_, x)| *x == l) {
                            errs.push(("table".into(), format!("#{i}: entry {addr} limits {l:?} never sent by #{p}")));
                        }
                    }
                }
                let limited = e.limits_now(local, &table.t).is_some_and(|l| l.alarms & alarm::CHARGE_LIMITED != 0);
                if hb.charge_on {
                    let truth = if Some(addr) == me { Some(e.limits.map_or(0, |l| l.ccl_da as u32)) } else { max_ccl(8_000_000u64.max((table.t.limits_max_age + 2 * table.t.hb_period) as u64 * 1000)) };
                    if limited {
                        let own = if Some(addr) == me { e.meas.map_or(0, |m| m.current_da) } else { 0 };
                        let cur = pn.sent_current.iter().copied().chain([own]).max().unwrap_or(0).max(0) as u32;
                        lim.push((truth.unwrap_or(0), cur));
                    } else {
                        n_chg += 1;
                        min_chg = min_chg.min(truth.unwrap_or(0));
                    }
                }
                if let Some(l) = e.limits {
                    min_cvl = min_cvl.min(l.cvl_10mv as u32);
                }
                if let Some(m) = e.meas {
                    soc_lo = soc_lo.min(m.soc_permille);
                    soc_hi = soc_hi.max(m.soc_permille);
                }
            }
        }
        // Invisible packs: alive and talking on our segment, not counted.
        let seg = self.nodes[i].segment;
        for (p, pn) in self.nodes.iter().enumerate() {
            if p != i
                && pn.segment == seg
                && pn.live(t)
                && pn.last_hb_tx.is_some_and(|h| t - h < 300_000)
                && pn.hb_since.is_some_and(|h| t - h > 2_000_000)
                && t - self.nodes[i].stable_since > 2_000_000
                && !ranks.contains(&(pn.name >> 16))
                && pn.truth.s.charge_on
            {
                self.stats.cov.invisible_pack_steps += 1;
                break;
            }
        }
        if v.n_charge as u32 > n_chg {
            errs.push(("limits".into(), format!("#{i}: n_charge {} > {n_chg} counted packs with the FET on", v.n_charge)));
        }
        if v.n_limited as usize > lim.len() {
            errs.push(("limits".into(), format!("#{i}: n_limited {} > {} limited packs", v.n_limited, lim.len())));
        }
        // No full pack's share above its CCL while every limited pack takes
        // what the bank counts for it: at most the limiter current, its CCL,
        // and (with full packs charging) the current it reported.
        let full_part = if n_chg > 0 { n_chg as u64 * min_chg as u64 } else { 0 };
        let lim_part: u64 = lim
            .iter()
            .map(|&(c, m)| {
                let x = limiter_da.min(c);
                (if n_chg > 0 { x.min(m) } else { x }) as u64
            })
            .sum();
        if v.n_limited > 0 {
            self.stats.cov.bank_checks_limited += 1;
            if lim_part > 0 {
                self.stats.cov.bank_checks_limited_added += 1;
            }
            if v.limited_zero {
                self.stats.cov.bank_checks_limited_zero += 1;
            }
        }
        if (n_chg > 0 || !lim.is_empty()) && v.ccl_da as u64 > full_part + lim_part {
            errs.push(("limits".into(), format!("#{i}: CCL {} > {n_chg} × {min_chg} + limited {lim_part}", v.ccl_da)));
            if self.verbose {
                for (k, e) in table.entries.iter().enumerate() {
                    let Some(hb) = e.hb else { continue };
                    let p = e.rank_name.and_then(|r| self.nodes.iter().position(|x| x.name >> 16 == r));
                    let sent: Vec<_> = p.map_or(vec![], |p| self.nodes[p].sent_limits.iter().rev().take(3).map(|(at, l)| ((t - at) / 1000, l.ccl_da)).collect());
                    println!("    addr {} pack {:?} age {} chg {} limits {:?} sent {:?} me {:?}", k + 1, p, local.wrapping_sub(e.hb_at), hb.charge_on, e.limits.map(|l| l.ccl_da), sent, me);
                }
                println!("    bank {:?}", v);
            }
        }
        if min_cvl != u32::MAX && v.cvl_10mv as u32 > min_cvl {
            errs.push(("limits".into(), format!("#{i}: CVL {} above the minimum {min_cvl}", v.cvl_10mv)));
        }
        if soc_hi > 0 && (v.soc_permille < soc_lo || v.soc_permille > soc_hi) {
            errs.push(("soc".into(), format!("#{i}: SOC {} outside [{soc_lo}, {soc_hi}]", v.soc_permille)));
        }
        // `--attack fake-claim`: a forger that claims is a pack to the
        // protocol (`DESIGN.md`); what holds is n at most the chain's count
        // while this pack's chain is Ready with one.
        let fake_claim = self.attack.as_ref().is_some_and(|a| a.kind == AttackKind::FakeClaim);
        if fake_claim {
            if let Some(c) = self.chain.as_ref().map(|c| c.info[i]) {
                if let (ChainStatus::Ready, Some(k)) = (c.status, c.count) {
                    self.stats.cov.attack_chain_bound_checks += 1;
                    if v.n_charge + v.n_limited > k || v.n_discharge > k {
                        errs.push(("chain-bound".into(), format!("#{i}: n {}+{} / {} above the chain's count {k}", v.n_charge, v.n_limited, v.n_discharge)));
                    }
                }
            }
        }
        for (k, m) in errs {
            let k = if fake_claim && k == "limits" { "limits-fake-claim".to_string() } else { k };
            self.violation(&k, m);
        }
    }

    fn run(&mut self) {
        let mut next_fault = self.next_fault_time(self.t);
        let mut quiet_write_done = false;
        while self.t < self.end {
            let step_end = self.t + STEP_US;
            self.run_to(step_end);
            if self.split_until.is_some_and(|h| self.t >= h) {
                self.heal();
            }
            if self.t < self.fault_end && self.t >= next_fault {
                self.inject();
                next_fault = self.next_fault_time(self.t);
            }
            if !quiet_write_done && self.t >= self.fault_end + 2_000_000 && self.end > self.fault_end + 5_000_000 {
                quiet_write_done = true;
                self.random_write(false);
            }
            // Packs out for good come back before the quiet period ends.
            if self.t >= self.fault_end {
                for i in 0..self.nodes.len() {
                    if self.nodes[i].power_back.is_some_and(|b| b > self.end - 8_000_000) {
                        self.nodes[i].power_back = Some(self.t);
                    }
                }
                if self.split_until.is_some() {
                    self.heal();
                }
                if !self.gx.on && self.t >= self.fault_end + 1_000_000 && self.t < self.fault_end + 1_010_000 {
                    self.gx.on = true;
                    self.gx.gap = None;
                    self.gx.service = false;
                    self.gx.last_keepalive = self.t;
                }
            }
            self.attack_step();
            self.check();
        }
        self.stats.cov.seeds += 1;
        // The chain: addresses that follow the positions at the end.
        if let Some(c) = &self.chain {
            for i in 0..self.nodes.len() {
                let n = &self.nodes[i];
                if let (Some(a), ChainStatus::Ready, Some(p)) = (n.addr, c.info[i].status, c.info[i].position) {
                    if a == p {
                        self.stats.cov.chain_addr_is_pos += 1;
                    } else {
                        self.stats.cov.chain_addr_not_pos += 1;
                    }
                }
            }
        }
        self.stats.cov.sim_seconds += self.end / 1_000_000;
        if self.rs.is_some() {
            for i in 0..self.nodes.len() {
                self.rs_account(i);
            }
            let r = self.rs.as_ref().unwrap();
            self.stats.load_permille.add(r.bank_busy_us * 1000 / self.end.max(1));
            self.stats.load_peak_permille.add(r.bank_peak_permille);
            if self.pc.is_some() {
                self.stats.pc_load_permille.add(r.pc_busy_us * 1000 / self.end.max(1));
            }
        } else {
            let load = self.bus[0].busy_us * 1000 / self.end.max(1);
            self.stats.load_permille.add(load);
            self.stats.load_peak_permille.add(self.bus[0].peak_permille);
        }
    }

    fn next_fault_time(&mut self, t: u64) -> u64 {
        // Exponential with the fault rate, at least 5 s into the run.
        let gap = (-(1.0 - self.rng.f()).ln() / self.fault_rate * 1e6) as u64;
        (t + gap).max(5_000_000)
    }
}

/// The bus model itself: arbitration, a same-ID collision, identical frames,
/// no ACK when alone. Run before the seeds; panics on a wrong model.
fn bus_self_test() {
    let mut st = Stats::default();
    let mut sim = Sim::new(7, 3, 60, &mut st, false, false, None);
    sim.gx.on = false;
    sim.dup_p = 0.0;
    for i in 0..3 {
        sim.nodes[i].drop_p = 0.0;
        sim.nodes[i].max_delay_us = 0;
        sim.power_on(i);
        sim.nodes[i].next_tick = u64::MAX; // no node traffic: only ours
    }
    sim.nodes[2].rx_log = Some(Vec::new());
    let t = sim.t;
    let tx = |f: Frame| Tx { frame: f, queued: t, ttl: 1_000_000, inverter: false };
    // A standard frame beats an extended one with its base.
    let ext = Frame::ext(0x351 << 18, [1; 8], 8);
    sim.nodes[0].tx.push(tx(ext));
    sim.nodes[1].tx.push(tx(Frame::std(0x351, [2; 8])));
    sim.run_to(t + 1_000);
    let first = sim.nodes[2].rx_log.as_ref().unwrap().first().copied();
    assert_eq!(first, Some(Frame::std(0x351, [2; 8])), "arbitration");
    sim.run_to(t + 5_000);
    // Same ID, different data: errors until one sender is error-passive,
    // then that one loses and the other gets through; then the loser.
    sim.nodes[2].rx_log = Some(Vec::new());
    let t = sim.t;
    let tx = |f: Frame| Tx { frame: f, queued: t, ttl: 1_000_000, inverter: false };
    sim.nodes[0].tx.push(tx(Frame::std(0x351, [0; 8])));
    sim.nodes[1].tx.push(tx(Frame::std(0x351, [0xFF; 8])));
    sim.run_to(t + 20_000);
    assert!(sim.stats.cov.collisions_destroyed >= 15, "errors while both are error-active");
    assert_eq!(sim.stats.cov.collisions_passive, 1);
    let got: Vec<[u8; 8]> = sim.nodes[2].rx_log.as_ref().unwrap().iter().map(|f| f.data).collect();
    assert_eq!(got, [[0; 8], [0xFF; 8]], "the dominant data first, then the loser's retry");
    assert!(sim.nodes[1].tec >= 128 && sim.nodes[0].tec < 128);
    // Identical frames from two senders: one frame on the wire.
    for i in 0..3 {
        sim.nodes[i].tec = 0;
    }
    sim.nodes[2].rx_log = Some(Vec::new());
    let t = sim.t;
    let tx = |f: Frame| Tx { frame: f, queued: t, ttl: 1_000_000, inverter: false };
    sim.nodes[0].tx.push(tx(Frame::std(0x35A, [3; 8])));
    sim.nodes[1].tx.push(tx(Frame::std(0x35A, [3; 8])));
    sim.run_to(t + 5_000);
    assert_eq!(sim.stats.cov.identical_merges, 1);
    assert_eq!(sim.nodes[2].rx_log.as_ref().unwrap().len(), 1);
    // Alone: no ACK, error-passive, the frame waits.
    sim.power_off(1, None);
    sim.power_off(2, None);
    let t = sim.t;
    sim.nodes[0].tx.push(Tx { frame: Frame::std(0x356, [4; 8]), queued: t, ttl: 1_000_000, inverter: false });
    sim.run_to(t + 5_000);
    assert!(sim.nodes[0].tec >= 128 && sim.nodes[0].tx.len() == 1, "no ACK when alone");
    println!("bus model self-test: ok (arbitration, collision, identical frames, no ACK)");
}

fn rng_dup(seed: u64) -> bool {
    Rng(seed ^ 0xD0B).next() % 4 == 0
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut flag = |name: &str| -> Option<String> {
        let i = args.iter().position(|a| a == name)?;
        args.remove(i);
        if i < args.len() && !args[i].starts_with("--") {
            Some(args.remove(i))
        } else {
            Some(String::new())
        }
    };
    let threads: usize = flag("--threads").and_then(|v| v.parse().ok()).unwrap_or_else(|| std::thread::available_parallelism().map_or(4, |n| n.get()));
    let nodes: Option<usize> = flag("--nodes").and_then(|v| v.parse().ok());
    let long: Option<f64> = flag("--long").and_then(|v| v.parse().ok());
    let load = flag("--load").is_some();
    let one: Option<u64> = flag("--seed").and_then(|v| v.parse().ok());
    let verbose = flag("--verbose").is_some();
    let rs: Option<RsCfg> = flag("--rs485").and_then(|v| v.parse().ok()).map(|baud| RsCfg { baud, slots: 16, echo: true, pc: false, pc_mode: PcMode::Batlog, gx_all: false });
    let slots: Option<u8> = flag("--slots").and_then(|v| v.parse().ok());
    let no_echo = flag("--no-echo").is_some();
    let pc_mode = if flag("--pc-all").is_some() {
        Some(PcMode::All)
    } else if flag("--pc-one").is_some() {
        Some(PcMode::One)
    } else if flag("--pc").is_some() {
        Some(PcMode::Batlog)
    } else {
        None
    };
    let cold = flag("--cold").is_some();
    let no_inv = flag("--no-inv").is_some();
    let chain = flag("--chain").is_some();
    let gx_all = flag("--gx-all").is_some();
    let attack: Option<AttackKind> = flag("--attack").map(|v| AttackKind::parse(&v).unwrap_or_else(|| panic!("--attack fake|fake-claim|write|noise|dup, not {v:?}")));
    if attack.is_some() && rs.is_some() {
        panic!("--attack runs on CAN only");
    }
    let rs = rs.map(|c| RsCfg { slots: slots.unwrap_or(c.slots), echo: !no_echo, pc: pc_mode.is_some(), pc_mode: pc_mode.unwrap_or(PcMode::Batlog), gx_all, ..c });
    if let Some(c) = rs {
        let p = Params::new(c.baud, c.slots);
        println!(
            "RS485 link: {} baud, {} slots, echo {}, PC tools {}: byte {} us, gap {} us, unused turn {} us, period {} ms",
            c.baud, c.slots, c.echo, c.pc, p.byte_us, p.gap_us, p.mini_us, p.period_ms
        );
    }
    let seeds: u64 = args.first().and_then(|v| v.parse().ok()).unwrap_or(1000);
    let first: u64 = args.get(1).and_then(|v| v.parse().ok()).unwrap_or(0);

    bus_self_test();
    // A fake pack needs a free address (at most 12 packs then); two packs
    // with one NAME and a third.
    let most: u64 = if matches!(attack, Some(AttackKind::Fake | AttackKind::FakeClaim)) { 12 } else { 16 };
    let least: u64 = if attack == Some(AttackKind::Dup) { 3 } else { 2 };
    let nodes_for = |seed: u64| nodes.unwrap_or((least + Rng(seed ^ 0x2A).next() % (most + 1 - least)) as usize);
    let total = Mutex::new(Stats::default());
    let started = std::time::Instant::now();

    if load {
        // 16 packs, no faults: the steady bus load.
        let mut st = Stats::default();
        let mut sim = Sim::new(first, nodes.unwrap_or(16), 60, &mut st, verbose, false, rs);
        sim.fault_rate = 1e-9;
        sim.dup_p = 0.0;
        for n in &mut sim.nodes {
            n.drop_p = 0.0;
            n.power_back = Some(0);
            n.persisted = Persisted::default();
        }
        sim.gx.on = true;
        sim.run();
        let worst: u64 = 16 * 10 * worst_bits(true) + 20 * worst_bits(false) + 2 * worst_bits(false);
        println!("bus load, 16 packs, 60 s, no faults:");
        println!("  measured mean  {:.2} %", st.load_permille.0[0] as f64 / 10.0);
        println!("  measured peak  {:.2} % (1 s windows)", st.load_peak_permille.0[0] as f64 / 10.0);
        println!("  worst case     {:.2} % (all frames fully stuffed)", worst as f64 * BIT_US as f64 / 1e4);
        total.lock().unwrap().merge(&st);
    } else if let Some(hours) = long {
        let n = nodes.unwrap_or(4);
        let seeds_long = seeds.min(threads as u64).max(1);
        std::thread::scope(|s| {
            for k in 0..seeds_long {
                let total = &total;
                s.spawn(move || {
                    let mut st = Stats::default();
                    let mut sim = Sim::new(first + k, n, (hours * 3600.0) as u64, &mut st, verbose, true, rs);
                    sim.run();
                    total.lock().unwrap().merge(&st);
                });
            }
        });
        println!("long run: {seeds_long} × {n} packs × {hours} h");
    } else if let Some(seed) = one {
        let mut st = Stats::default();
        let mut sim = Sim::new(seed, nodes_for(seed), 60, &mut st, verbose, false, rs);
        if cold {
            sim.make_cold(seed);
            sim.gx.on = !no_inv;
        }
        if chain {
            sim.make_chain(seed);
        }
        if let Some(k) = attack {
            sim.make_attack(k, seed);
        }
        sim.run();
        total.lock().unwrap().merge(&st);
    } else {
        let next = AtomicU64::new(first);
        std::thread::scope(|s| {
            for _ in 0..threads {
                let (next, total) = (&next, &total);
                s.spawn(move || {
                    let mut st = Stats::default();
                    loop {
                        let seed = next.fetch_add(1, Ordering::Relaxed);
                        if seed >= first + seeds {
                            break;
                        }
                        let mut sim = Sim::new(seed, nodes_for(seed), 60, &mut st, false, false, rs);
                        if cold {
                            sim.make_cold(seed);
                            sim.gx.on = !no_inv;
                        }
                        if chain {
                            sim.make_chain(seed);
                        }
                        if let Some(k) = attack {
                            sim.make_attack(k, seed);
                        }
                        sim.run();
                    }
                    total.lock().unwrap().merge(&st);
                });
            }
        });
    }

    let mut st = total.into_inner().unwrap();
    println!("seeds {}..{} in {:.1} s", first, first + st.cov.seeds, started.elapsed().as_secs_f64());
    println!("violations: {}", st.violation_kinds.values().sum::<u64>());
    for (k, v) in &st.violation_kinds {
        println!("  {k:<34} {v}");
    }
    for v in &st.violations {
        println!("  {v}");
    }
    println!("measurements:");
    println!("{}", st.settle.line("address settle (power-on to claim)", "ms"));
    println!("{}", st.election_cold.line("election, cold start (first power-on)", "ms"));
    if cold {
        println!("{}", st.full_bank.line("full bank after a simultaneous start", "ms"));
    }
    println!("{}", st.election_failover.line("election, after a master loss", "ms"));
    println!("{}", st.failover_gap.line("failover gap at the GX", "ms"));
    println!("{}", st.dual_window.line("dual-master windows", "ms"));
    println!("{}", st.dup_window.line("an address held twice", "ms"));
    println!("{}", st.converge.line("config convergence", "ms"));
    println!("{}", st.load_permille.line("bus load, mean per run", "permille"));
    println!("{}", st.load_peak_permille.line("bus load, peak 1 s window", "permille"));
    if rs.is_some() {
        println!("  (RS485: bank bursts only)");
        println!("{}", st.pc_load_permille.line("PC tools' load, mean per run", "permille"));
    }
    println!("coverage:");
    for l in st.cov.lines() {
        println!("{l}");
    }
}

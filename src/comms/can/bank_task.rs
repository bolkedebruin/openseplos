//! The CAN task in bank mode (`storage::settings`, read at start-up):
//! drives `bank::Node` on CAN2 (`bank/DESIGN.md`). `main` spawns it instead
//! of `task::can_task` (which stays exactly as it was for a single pack).
//!
//! - **Receive** (buffered, so 16 packs' traffic never overruns the 3-frame
//!   FIFO): the private 29-bit range and 0x305/0x307/0x351 only (filters
//!   below). Every frame goes to `Node::on_frame`; the role is checked
//!   after each one: a master that yields stops its inverter frames at
//!   once, aborting the ones queued in the mailboxes (bxCAN ABRQ), so the
//!   other master never takes a late 0x351 of ours for a foreign BMS. The
//!   inverter's 0x305/0x307 feed DVCC's keepalive (`InverterFeedback`); not
//!   0x35E, which on a shared bus is the master's own frame.
//! - **Every 10 ms** `Node::tick` with the pack's own values
//!   (`bank_link::pack_status`), the link's state and a settings write
//!   from Modbus/BLE (`bank_link::WRITE`); its frames go to the link.
//! - **Every second** DVCC for the pack's own limits (`Limits::own`), sent
//!   in its LIMITS page whatever its role.
//! - **As master only** the inverter frames, one per slot as the single
//!   pack (Victron 20 x 50 ms, Pylon 14 x 71 ms), from the bank's values
//!   (`bank_link::BankFrames`); the cycle starts at slot 0 when the pack
//!   becomes master. A follower sends no 11-bit frame at all.
//! - **Events:** the address goes to the EEPROM (`storage::bank_store`)
//!   at once; a new block applies its full-charge request days
//!   (`storage::settings`), its DVCC fields (`Limits::apply_block`) and,
//!   when this pack is not master, its inverter protocol in RAM at once,
//!   and is saved rate-limited (`Saves`: the EEPROM once it held 3 s and at
//!   most every 10 s, cfg+0xD0 in flash at most once an hour); role
//!   changes, claims and write results are logged.
//! - **The inverter protocol and cfg+0xD0:** a BMS-Studio write of
//!   cfg+0xD0 (Modbus 0x1800, or the config page) on this pack becomes a
//!   write of block field 1; cfg+0xD0 mirrors the block (written as a
//!   Modbus write would, `mirror_protocol`), and goes back to it when such a
//!   write fails.
//!
//! - **The link**, one per build (`Link`): RS485 by default (`bank_rs485`,
//!   `bank::link::rs485`): the private frames go through the link's `Mac`
//!   on UART4, received by the Modbus task; CAN2 then carries only the
//!   inverter's frames (filter bank 15 only), and the node runs on the
//!   link's timing and state. With the Cargo feature `bank-can`, CAN2
//!   itself (`bank_can`: a queue into at most two of the three mailboxes,
//!   so an inverter frame always finds the third; filter bank 14 for the
//!   private range). With RS485 only the pack wired to the inverter reaches it: a
//!   master sends its inverter frames only while it hears the inverter
//!   (0x305/0x307 within 2.5 s) on its own CAN2, so a pack whose CAN2 hangs
//!   free (or on something else) never sends any; when the pack on the
//!   inverter is off, the inverter loses the battery (`DESIGN.md`).
//!
//! No `pack_address < 2` gate (C's parallel slave): the node decides.

use embassy_futures::select::{select, Either};
use embassy_stm32::can::{frame::Frame as HwFrame, BufferedCanRx, Can, CanTx, Id, Mailbox, RxBuf};
use embassy_time::{Duration, Instant, Timer};
use static_cell::StaticCell;

use super::bank_link::{self, BankFrames, OwnLimits, STATUS};
// The link this build carries (`storage::settings::BANK_ON_BUILT`).
#[cfg(feature = "bank-can")]
use super::bank_can as built_link;
#[cfg(not(feature = "bank-can"))]
use super::bank_rs485 as built_link;
pub use built_link::LinkConfig;
use super::task::{Limits, BITRATE};
use crate::bank::election::{Role, YieldReason};
use crate::bank::frame::{inverter, Frame};
use crate::bank::node::{Event, Inputs, Node, Persisted};
use crate::bank::sysconfig::{field, PackBlock, Replaced, SaveGate, SystemBlock, WriteResult};
use crate::bank::ADDR_NULL;
use crate::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use crate::shared::Shared;
use crate::storage::{bank_store, settings};

/// `Node::tick` period.
const TICK_MS: u64 = 10;
/// DVCC's step (the single pack's runs once per 1 s cycle too).
const DVCC_MS: u64 = 1000;
/// Received frames buffered between two polls of the task: 16 packs send
/// about 160 frames/s.
const RX_BUF: usize = 32;
/// A new block is saved once it held this long (a block the master's push
/// replaces at once, a forged one, never is) ...
const BLOCK_SETTLE_MS: u32 = 3000;
/// ... to the EEPROM (the bank record, the settings) at most this often ...
const EEPROM_SAVE_MS: u32 = 10_000;
/// ... and cfg+0xD0 to flash (two page erases, the CPU stalled) at most
/// this often: 10 000 erase cycles last over a year even then.
const FLASH_SAVE_MS: u32 = 3_600_000;

/// What a new block changes, saved rate-limited (`SaveGate`; red team:
/// a block toggled at the broadcast rate erased the config page twice per
/// change on every pack). The RAM takes a block at once.
struct Saves {
    eeprom: SaveGate,
    flash: SaveGate,
    /// The bank record last requested, the request days in the settings
    /// record, the protocol in the config page.
    record: Option<(Option<u8>, SystemBlock)>,
    days: u16,
    flash_protocol: u16,
}

/// CAN2's filters in bank mode: bank 15 (16-bit list) the standard IDs
/// 0x305, 0x307 and 0x351; with the CAN link (`bank-can`) also bank 14
/// (32-bit mask): extended data frames with ID bit 28 set, the private
/// range. Into FIFO 0. The banks live in CAN1's register block (see
/// `task.rs`, `can2_accept_all`).
pub(super) fn can2_bank_filters() {
    use embassy_stm32::pac::{can::regs, CAN1};
    const PRIV: usize = 14;
    const STD: usize = 15;
    CAN1.fmr().modify(|w| {
        w.set_can2sb(PRIV as u8);
        w.set_finit(true);
    });
    CAN1.fa1r().modify(|w| {
        w.set_fact(PRIV, false);
        w.set_fact(STD, false);
    });
    CAN1.fm1r().modify(|w| {
        w.set_fbm(PRIV, false); // mask
        w.set_fbm(STD, true); // list
    });
    CAN1.fs1r().modify(|w| {
        w.set_fsc(PRIV, true); // 32-bit
        w.set_fsc(STD, false); // 16-bit
    });
    if built_link::PRIVATE_ON_CAN {
        // 32-bit layout: STID[10:0] EXID[17:0] IDE RTR 0; ID bit 28 is bit 31.
        const IDE: u32 = 1 << 2;
        const RTR: u32 = 1 << 1;
        CAN1.fb(PRIV).fr1().write_value(regs::Fr1(1 << 31 | IDE));
        CAN1.fb(PRIV).fr2().write_value(regs::Fr2(1 << 31 | IDE | RTR));
    }
    // 16-bit layout: STID[10:0] RTR IDE EXID[17:15].
    let std = |id: u16| (id as u32) << 5;
    CAN1.fb(STD).fr1().write_value(regs::Fr1(std(inverter::VIC) << 16 | std(inverter::KEEPALIVE)));
    CAN1.fb(STD).fr2().write_value(regs::Fr2(std(inverter::LIMITS) << 16 | std(inverter::LIMITS)));
    CAN1.ffa1r().modify(|w| {
        w.set_ffa(PRIV, false);
        w.set_ffa(STD, false);
    });
    CAN1.fa1r().modify(|w| {
        w.set_fact(PRIV, built_link::PRIVATE_ON_CAN);
        w.set_fact(STD, true);
    });
    CAN1.fmr().modify(|w| w.set_finit(false));
}

/// Milliseconds on the node's wrapping clock.
pub(super) fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

pub(super) fn mailbox(i: usize) -> Mailbox {
    match i {
        0 => Mailbox::Mailbox0,
        1 => Mailbox::Mailbox1,
        _ => Mailbox::Mailbox2,
    }
}

/// The mailboxes: what each holds, for the inverter frames and the CAN
/// link's private ones (`bank_can`).
pub(super) struct Mailboxes {
    /// (private, queued at, max age) or an inverter frame (private false).
    pub(super) mb: [Option<(bool, u32, u32)>; 3],
    skipped: u32,
}

impl Mailboxes {
    fn new() -> Self {
        Mailboxes { mb: [None; 3], skipped: 0 }
    }

    /// Forget mailboxes the hardware has emptied (sent or aborted).
    pub(super) fn sync(&mut self) {
        let tsr = embassy_stm32::pac::CAN2.tsr().read();
        for i in 0..3 {
            if tsr.tme(i) {
                self.mb[i] = None;
            }
        }
    }

    /// Abort the pending frames of one kind: private (`ext`) or inverter.
    pub(super) fn abort(&mut self, tx: &mut CanTx<'static>, ext: bool) {
        for i in 0..3 {
            let tir = embassy_stm32::pac::CAN2.tx(i).tir().read();
            if tir.txrq() && (tir.ide() == embassy_stm32::pac::can::vals::Ide::EXTENDED) == ext {
                tx.abort(mailbox(i));
            }
        }
        self.sync();
    }

    /// An inverter frame into a free mailbox; skipped when there is none
    /// (no ACK: the next cycle sends fresh data, as the single pack).
    fn send_inverter(&mut self, tx: &mut CanTx<'static>, f: super::frames::CanFrame) {
        self.sync();
        let Ok(hw) = HwFrame::new_standard(f.id, &f.data[..f.dlc as usize]) else { return };
        if self.mb.iter().all(|m| m.is_some()) {
            self.skipped = self.skipped.wrapping_add(1);
            if self.skipped == 1 || self.skipped % 1000 == 0 {
                defmt::warn!("bank: no free mailbox (no ACK?), {} inverter frames skipped", self.skipped);
            }
            return;
        }
        match tx.try_write(&hw) {
            Ok(st) => self.mb[st.mailbox() as usize] = Some((false, 0, 0)),
            Err(_) => self.skipped = self.skipped.wrapping_add(1),
        }
    }
}

/// A received frame for the node.
fn to_node(f: &HwFrame) -> Frame {
    let mut data = [0u8; 8];
    let len = f.data().len().min(8);
    data[..len].copy_from_slice(&f.data()[..len]);
    match f.id() {
        Id::Standard(id) => Frame { id: id.as_raw() as u32, ext: false, len: len as u8, data },
        Id::Extended(id) => Frame { id: id.as_raw(), ext: true, len: len as u8, data },
    }
}

fn role_name(r: Role) -> &'static str {
    match r {
        Role::Listen => "listening",
        Role::Follower => "follower",
        Role::Candidate => "candidate",
        Role::Master => "master",
    }
}

fn yield_name(r: YieldReason) -> &'static str {
    match r {
        YieldReason::BetterMaster => "a better master",
        YieldReason::Limits => "another master's 0x351",
        YieldReason::Lost => "CAN error or no address",
    }
}

fn replaced_name(r: Replaced) -> &'static str {
    match r {
        Replaced::Foreign => "foreign",
        Replaced::Newer => "newer",
        Replaced::Conflict => "conflicting",
    }
}

static NODE: StaticCell<Node> = StaticCell::new();

static RX_BUFFER: StaticCell<RxBuf<RX_BUF>> = StaticCell::new();

/// The CAN task in bank mode. `record`: the bank record read at start-up
/// (`persist_task::bank_at_boot`); `persist`: save the address, the block
/// and the bank's settings (false: bank mode for this run only, its
/// settings record unreadable, `bank_can::bank_probe_task`); `link`: the
/// link this build carries (`bank_rs485::LinkConfig`, `bank_can::LinkConfig`).
#[embassy_executor::task]
#[allow(clippy::too_many_arguments)]
pub async fn bank_can_task(
    mut can: Can<'static>,
    runtime: &'static Shared<BmsRuntimeState>,
    feedback: &'static mut InverterFeedback,
    config: &'static Shared<BmsConfig>,
    secondary: &'static Shared<[u8; crate::config::secondary::SECONDARY_BYTES]>,
    dvl_pack_10mv: u16,
    record: Option<bank_store::Record>,
    persist: bool,
    link: LinkConfig,
) {
    use core::sync::atomic::Ordering;
    let mut limits = Limits::new(&config.get(), dvl_pack_10mv);
    let mut generation = crate::config::GENERATION.load(Ordering::Acquire);

    // Identity and the persisted state.
    let uid = embassy_stm32::pac::UID;
    let uid = [uid.uid(0).read(), uid.uid(1).read(), uid.uid(2).read()];
    let name = bank_link::name_of(uid, &secondary.get());
    let block = match record {
        Some(r) => r.block,
        None => {
            let (cfg, s) = (config.get(), settings::get());
            bank_link::fresh_block(name, cfg.protocol_index, s.full_charge_request_days, &super::limits::dvcc_config(&cfg, &s))
        }
    };
    let persisted = Persisted { address: record.and_then(|r| r.address), block: Some(block) };
    let seed = uid[0] ^ uid[1].rotate_left(11) ^ uid[2].rotate_left(22) ^ Instant::now().as_ticks() as u32;
    // The node's clock is the link's (`Link::now`): the wall clock, stopped
    // while an update pauses the RS485 link.
    let mut link = built_link::Link::new(link, seed);
    let node = NODE.init(Node::with_timing(now_ms(), name, persisted, PackBlock::default(), seed, link.timing()));
    if crate::platform::boot::power_on_reset() {
        node.after_power_on();
    }
    // The bank's DVCC targets over the pack's own (the same for the pack
    // that founds the bank); cfg+0xD0 shows the bank's protocol.
    limits.apply_block(&node.block().fields);
    let mut saves = Saves {
        eeprom: SaveGate::new(BLOCK_SETTLE_MS, EEPROM_SAVE_MS),
        flash: SaveGate::new(BLOCK_SETTLE_MS, FLASH_SAVE_MS),
        record: record.map(|r| (r.address, r.block)),
        days: settings::get().full_charge_request_days,
        flash_protocol: config.with(|c| c.protocol_index),
    };
    // At the start at once, if it differs (one save per boot at most).
    let differs = saves.flash_protocol != node.block().fields[field::PROTOCOL as usize];
    let mut cfg_protocol = mirror_protocol(runtime, config, secondary, node.block(), persist, differs);
    if persist && differs {
        saves.flash_protocol = cfg_protocol;
        saves.flash.saved(now_ms());
    }
    let mut frames = BankFrames::new(node.block().fields[field::PROTOCOL as usize]);
    defmt::info!(
        "Bank mode: NAME {=u64:016x}, address {} preferred, block epoch {} ({}), {} protocol",
        name,
        persisted.address.unwrap_or(0),
        block.epoch,
        if record.is_some() { "saved" } else { "new" },
        frames.name()
    );
    STATUS.with(|s| {
        s.on = true;
        s.name = name;
        s.role = bank_link::role_code(Role::Listen);
        s.link = built_link::CODE;
    });

    // CAN2 up: bank filters, bit rate, enable (watchdog fed while the bus
    // is not idle, as `task::start`).
    can2_bank_filters();
    super::task::set_bit_timing(&mut can);
    {
        let ticker = async {
            loop {
                crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
                Timer::after(Duration::from_millis(100)).await;
            }
        };
        if let Either::Second(()) = select(can.enable(), ticker).await {
            unreachable!()
        }
    }
    let (mut tx, rx) = can.split();
    let mut rx: BufferedCanRx<'static, RX_BUF> = rx.buffered(RX_BUFFER.init(RxBuf::new()));
    defmt::info!("CAN2 bank mode at {} bit/s", BITRATE);

    let mut q = Mailboxes::new();
    let mut role = Role::Listen;
    let mut own = OwnLimits::default();
    let mut slot: u8 = 0;
    let mut next_slot: Option<Instant> = None;
    let mut next_tick = Instant::now();
    let mut next_dvcc = Instant::now();
    let mut last_published = Instant::now();
    let mut bank = crate::bank::aggregate::BankValues::default();

    loop {
        let mut wake = next_slot.map_or(next_tick.min(next_dvcc), |s| s.min(next_tick).min(next_dvcc));
        if let Some(w) = link.wake() {
            wake = wake.min(w);
        }
        // Every received frame, the role after each (a master yields
        // inside `on_frame`).
        match embassy_futures::select::select3(rx.read(), built_link::Link::receive(), Timer::at(wake)).await {
            embassy_futures::select::Either3::First(Ok(env)) => {
                let mut env = Some(env);
                while let Some(e) = env.take() {
                    let f = to_node(&e.frame);
                    if !f.ext && (f.id as u16 == inverter::KEEPALIVE || f.id as u16 == inverter::VIC) {
                        feedback.handle_keepalive();
                    }
                    // With an RS485 link CAN2 carries only the inverter's frames.
                    if built_link::PRIVATE_ON_CAN || !f.ext {
                        node.on_frame(link.now(now_ms()), &f);
                    }
                    if role == Role::Master && node.role() != Role::Master {
                        q.abort(&mut tx, false);
                        next_slot = None;
                    }
                    env = rx.try_read().ok();
                }
            }
            embassy_futures::select::Either3::Second(b) => {
                if link.heard(node, b) && role == Role::Master {
                    q.abort(&mut tx, false);
                    next_slot = None;
                }
            }
            _ => {}
        }
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
        let now = Instant::now();

        // Copies for this pass (`shared`), dropped before the next await.
        let (rt, cfg) = (runtime.get(), config.get());

        if now >= next_dvcc {
            let g = crate::config::GENERATION.load(Ordering::Acquire);
            if g != generation {
                generation = g;
                limits.reload(&cfg);
                limits.apply_block(&node.block().fields);
            }
            if feedback.tick(DVCC_MS as u32) {
                defmt::warn!("CAN: inverter keepalive lost (count={})", feedback.comm_loss_count);
            }
            // The standby time waits while an inverter is connected
            // (`power::shutdown`); a pack that does not hear it counts as
            // before (TODO.md).
            if crate::power::shutdown::set_inverter(feedback.gx_alive, feedback.has_received_keepalive) == Some(true) {
                defmt::info!("CAN: inverter connected (keepalive), the standby time waits");
            }
            own = limits.own(&rt, feedback);
            next_dvcc += Duration::from_millis(DVCC_MS);
            if next_dvcc <= now {
                next_dvcc = now + Duration::from_millis(DVCC_MS);
            }
        }

        if now >= next_tick {
            let wall = now_ms();
            link.before_tick(node, wall);
            let ms = link.now(wall);
            let inputs = Inputs {
                status: bank_link::pack_status(&rt, &cfg, &own),
                data_valid: bank_link::data_valid(&rt),
                link: link.state(wall),
                write: bank_link::WRITE.with(|w| w.take()),
                chain: crate::bank::chain::info(),
            };
            let out = node.tick(ms, &inputs);
            if out.bank.limited_zero && !bank.limited_zero {
                defmt::warn!("bank: charge limit 0: every charging pack is on its current limiter and the limiter current (0xA03C) is not set");
            }
            if out.bank.duplicate != bank.duplicate {
                if out.bank.duplicate {
                    defmt::error!("bank: charge limit 0: two packs with one NAME on the bus (0xA025 bit 1)");
                } else {
                    defmt::info!("bank: no duplicate NAME heard for 10 s");
                }
            }
            if out.bank.lost != bank.lost {
                if out.bank.lost > 0 {
                    defmt::warn!("bank: charge limit 0: {} pack(s) lost with the charge path open (0xA025 bit 5)", out.bank.lost);
                } else {
                    defmt::info!("bank: no pack lost with the charge path open");
                }
            }
            bank = out.bank;
            link.queue(node, &out, wall, ms, &mut q, &mut tx);
            for e in out.events.iter() {
                handle_event(e, node, &mut frames, role, persist);
                match e {
                    Event::Address(a) => saves.record = Some((Some(a), *node.block())),
                    Event::Block(b) => {
                        limits.apply_block(&b.fields);
                        saves.eeprom.changed(ms);
                    }
                    // A protocol write that did not make it: cfg+0xD0 back
                    // to the bank's (RAM at once, flash rate-limited).
                    Event::Write(r) if !matches!(r, WriteResult::Done { .. }) => {
                        cfg_protocol = mirror_protocol(runtime, config, secondary, node.block(), persist, false);
                        saves.flash.changed(ms);
                    }
                    _ => {}
                }
            }
            // The block that held: the EEPROM (only what changed), cfg+0xD0
            // in RAM; and then in flash, at most once an hour.
            if saves.eeprom.due(ms) {
                let b = *node.block();
                if persist {
                    if saves.record != Some((node.address(), b)) {
                        bank_store::request_save(node.address(), b);
                        saves.record = Some((node.address(), b));
                    }
                    let days = settings::get().full_charge_request_days;
                    if saves.days != days {
                        settings::set(settings::get());
                        saves.days = days;
                    }
                }
                cfg_protocol = mirror_protocol(runtime, config, secondary, &b, persist, false);
                if persist && saves.flash_protocol != b.fields[field::PROTOCOL as usize] {
                    saves.flash.changed(ms);
                }
            }
            if saves.flash.due(ms) && persist {
                let p = node.block().fields[field::PROTOCOL as usize];
                if saves.flash_protocol != p {
                    cfg_protocol = mirror_protocol(runtime, config, secondary, node.block(), persist, true);
                    saves.flash_protocol = p;
                }
            }
            // A new cfg+0xD0 from BMS-Studio (Modbus 0x1800 or the config
            // page) on this pack: a write of the bank's protocol (field 1),
            // through the master like any block write.
            let p = config.with(|c| c.protocol_index); // not the copy: a mirror above changed it
            if p != cfg_protocol {
                if p == node.block().fields[field::PROTOCOL as usize] {
                    cfg_protocol = p;
                } else if node.block().with_field(field::PROTOCOL, p).is_none() {
                    // (Its own write saved it to flash.)
                    saves.flash_protocol = p;
                    cfg_protocol = mirror_protocol(runtime, config, secondary, node.block(), persist, false);
                    saves.flash.changed(ms);
                } else if bank_link::queue_write(field::PROTOCOL, p) {
                    saves.flash_protocol = p;
                    defmt::info!("bank: inverter protocol {} set on this pack, written to the bank", p);
                    cfg_protocol = p;
                }
                // Else a write still waits: again at the next tick.
            }
            if out.role != role {
                if role == Role::Master {
                    q.abort(&mut tx, false);
                    next_slot = None;
                }
                match out.role {
                    Role::Master => {
                        // The cycle starts at the next tick, after the new
                        // master's first heartbeat, with slot 0 (Victron
                        // 0x35A, then 0x351).
                        slot = 0;
                        next_slot = Some(now + Duration::from_millis(TICK_MS));
                        defmt::info!("bank: master (address {}, {} protocol)", out.address.unwrap_or(0), frames.name());
                    }
                    Role::Follower => defmt::info!(
                        "bank: follower of address {}",
                        node.master(ms).unwrap_or(0)
                    ),
                    r => defmt::debug!("bank: {}", role_name(r)),
                }
                role = out.role;
            }
            // The protocol of the block, while no inverter frame goes out.
            let want = node.block().fields[field::PROTOCOL as usize];
            if role != Role::Master && (want == super::victron::VICTRON_PROTOCOL_INDEX) != frames.victron {
                frames = BankFrames::new(want);
                defmt::info!("bank: inverter protocol now {}", frames.name());
            }
            // Status for Modbus, at most every 100 ms.
            if now.saturating_duration_since(last_published) >= Duration::from_millis(100) || out.events.iter().next().is_some() {
                last_published = now;
                publish(node, ms, &out.bank, role, &frames);
                publish_modbus_address(node.address(), ms, link.modbus_wait(node));
                link.publish(wall);
            }
            next_tick += Duration::from_millis(TICK_MS);
            if next_tick <= now {
                next_tick = now + Duration::from_millis(TICK_MS);
            }
        }

        if let Some(at) = next_slot {
            if now >= at && node.role() == Role::Master {
                let sec = secondary.get();
                // RS485: only to an inverter this pack hears on its CAN2.
                if !built_link::INVERTER_HEARD_ONLY || node.inv_heard(link.now(now_ms())) {
                    if let Some(f) = frames.frame(slot, &rt, &sec, &bank, limits.dvl_dv()) {
                        q.send_inverter(&mut tx, f);
                    }
                }
                let (slot_ms, slots) = frames.timing();
                slot = (slot + 1) % slots;
                let next = at + Duration::from_millis(slot_ms);
                next_slot = Some(if next <= now { now + Duration::from_millis(slot_ms) } else { next });
            }
        }

        // The link's frames out: CAN2's mailboxes, or our RS485 turn.
        link.send(&mut q, &mut tx).await;
    }
}

/// An event of the node: persist, apply, log.
fn handle_event(e: Event, node: &Node, frames: &mut BankFrames, role: Role, persist: bool) {
    match e {
        Event::Address(a) => {
            defmt::info!("bank: address {} claimed", a);
            if persist {
                bank_store::request_save(Some(a), *node.block());
            }
        }
        Event::CannotClaim => defmt::warn!(
            "bank: no address free (a 17th pack?): silent, FETs on, its current not counted by the bank (0xA025 bit 0)"
        ),
        Event::Block(b) => {
            defmt::info!("bank: system block epoch {}, CRC {=u32:08x}", b.epoch, b.crc());
            apply_block(&b, frames, role);
        }
        Event::Write(r) => {
            STATUS.with(|s| s.write = bank_link::write_code_of(r));
            match r {
                WriteResult::Done { epoch } => defmt::info!("bank: settings write done, epoch {}", epoch),
                WriteResult::Superseded { epoch } => defmt::warn!("bank: settings write superseded (epoch {})", epoch),
                WriteResult::Rejected => defmt::warn!("bank: settings write rejected"),
                WriteResult::Timeout => defmt::warn!("bank: settings write timed out"),
                WriteResult::Busy => defmt::warn!("bank: settings write busy"),
            }
        }
        Event::ConfigReplaced(r) => defmt::warn!("bank: own system block replaced by the master's ({})", replaced_name(r)),
        Event::DuplicateName => {
            defmt::error!("bank: another pack has this NAME");
            STATUS.with(|s| s.flags |= bank_link::flag::DUPLICATE_NAME);
        }
        Event::BecameMaster => {}
        Event::Yielded(why) => defmt::info!("bank: no longer master ({})", yield_name(why)),
        Event::Chain(c) => log_chain(c),
    }
}

/// The chain check over the online packs, once per change.
#[inline(never)]
fn log_chain(c: crate::bank::node::ChainCheck) {
    use crate::bank::node::ChainCheck as C;
    match c {
        C::None => defmt::info!("bank: no pack in a chain"),
        C::Consistent { top, count } => defmt::info!("bank: chain consistent: {} packs, top at address {}", count, top),
        C::Unknown => defmt::info!("bank: chain: a pack's position not heard yet"),
        C::NotReady { addr } => defmt::warn!("bank: chain ignored: address {} has no position (off the chain, settling, a cable or a pack off)", addr),
        C::Tops { n } => defmt::warn!("bank: chain ignored: {} tops (a chain cut at boot?)", n),
        C::Count { count, online } => defmt::warn!(
            "bank: chain ignored: count {} against {} packs on the bank link (a chain pack off the link, or a cut or an unpowered pack)",
            count,
            online
        ),
        C::Positions => defmt::warn!("bank: chain ignored: positions repeated or beyond the count"),
    }
}

/// cfg+0xD0 as the block's inverter protocol: the config page written as a
/// Modbus write of 0x1800 would (`config::runtime::Ram::set_config`), in
/// RAM when it differs, and saved to flash with `save` (the caller's
/// `Saves` keeps that to once an hour); not for a bank member for this run
/// only (`persist` false: nothing of the bank is saved). The protocol
/// cfg+0xD0 holds now.
fn mirror_protocol(
    runtime: &'static Shared<BmsRuntimeState>,
    config: &'static Shared<BmsConfig>,
    secondary: &'static Shared<[u8; crate::config::secondary::SECONDARY_BYTES]>,
    block: &SystemBlock,
    persist: bool,
    save: bool,
) -> u16 {
    use crate::config::offsets::cfg;
    use crate::config::write as cfgw;
    let p = block.fields[field::PROTOCOL as usize];
    let old = config.with(|c| c.protocol_index);
    if !persist {
        return old;
    }
    if old != p || save {
        let mut c = cfgw::live_config_bytes(&config.get(), &runtime.get());
        c[cfg::PROTOCOL_INDEX..cfg::PROTOCOL_INDEX + 2].copy_from_slice(&p.to_le_bytes());
        if old != p {
            crate::comms::modbus::pcs::select(old, p, false);
        }
        crate::config::runtime::Ram::new(config, runtime, secondary).set_config(&c, save);
        defmt::info!("bank: cfg+0xD0 = {} (the bank's inverter protocol), saved {}", p, save);
    }
    p
}

/// A new block in force: the full-charge request days (`storage::settings`,
/// in RAM; saved by `Saves`); the inverter protocol only when this pack
/// sends no inverter frames (the task switches it at its next tick). The
/// DVCC fields (3-8, 11) go to DVCC in the task (`Limits::apply_block`).
fn apply_block(b: &SystemBlock, frames: &BankFrames, role: Role) {
    let days = b.fields[field::FULL_CHARGE_REQUEST_DAYS as usize];
    if settings::get().full_charge_request_days != days {
        settings::set_unsaved(settings::Settings { full_charge_request_days: days });
    }
    let p = b.fields[field::PROTOCOL as usize];
    if role == Role::Master && (p == super::victron::VICTRON_PROTOCOL_INDEX) != frames.victron {
        defmt::warn!("bank: inverter protocol {} from the next start (or master change)", p);
    }
}

/// Our address and since when we hold it (the node's ms).
static HELD: (core::sync::atomic::AtomicU8, core::sync::atomic::AtomicU32) = (core::sync::atomic::AtomicU8::new(0), core::sync::atomic::AtomicU32::new(0));

/// The address UART4's Modbus answers: ours once held for `wait` ms
/// (`bank_link::Status::modbus_address`).
#[inline(never)]
fn publish_modbus_address(addr: Option<u8>, ms: u32, wait: u32) {
    let a = addr.unwrap_or(0);
    if HELD.0.swap(a, core::sync::atomic::Ordering::Relaxed) != a {
        HELD.1.store(ms, core::sync::atomic::Ordering::Relaxed);
    }
    let a = if ms.wrapping_sub(HELD.1.load(core::sync::atomic::Ordering::Relaxed)) >= wait { a } else { 0 };
    STATUS.with(|s| s.modbus_address = a);
}

fn publish(node: &Node, now: u32, bank: &crate::bank::aggregate::BankValues, role: Role, frames: &BankFrames) {
    use bank_link::flag;
    let b = *node.block();
    let id = b.id();
    let addr = match node.claim_state() {
        crate::bank::claim::ClaimState::CannotClaim { .. } => ADDR_NULL,
        _ => node.address().unwrap_or(0),
    };
    let mut flags = 0;
    let mut set = |on: bool, f: u16| {
        if on {
            flags |= f;
        }
    };
    set(node.config_flag(), flag::CONFIG_REPLACED);
    set(node.unsynced(), flag::UNSYNCED);
    set(addr == ADDR_NULL, flag::CANNOT_CLAIM);
    set(node.inv(now), flag::INVERTER);
    set(
        (b.fields[field::PROTOCOL as usize] == super::victron::VICTRON_PROTOCOL_INDEX) != frames.victron,
        flag::PROTOCOL_PENDING,
    );
    STATUS.with(|s| {
        s.role = bank_link::role_code(role);
        s.address = addr;
        s.master = node.master(now).unwrap_or(0);
        s.online = bank.online;
        s.offline = bank.offline;
        s.system_id = b.system_id;
        s.epoch = id.epoch;
        s.crc = id.crc;
        s.flags = flags | (s.flags & flag::DUPLICATE_NAME);
        let mut alarms = s.alarms & bank_link::alarm_bit::UNSAVED;
        if addr == ADDR_NULL {
            alarms |= bank_link::alarm_bit::CANNOT_CLAIM;
        }
        if s.flags & flag::DUPLICATE_NAME != 0 || bank.duplicate {
            alarms |= bank_link::alarm_bit::DUPLICATE_NAME;
        }
        if bank.limited_zero {
            alarms |= bank_link::alarm_bit::LIMITED_ZERO;
        }
        if bank.lost > 0 {
            alarms |= bank_link::alarm_bit::LOST_PACK;
        }
        s.alarms = alarms;
        s.cvl_10mv = bank.cvl_10mv;
        s.ccl_da = bank.ccl_da;
        s.dcl_da = bank.dcl_da;
        s.soc_permille = bank.soc_permille;
        s.fields = b.fields;
    });
}

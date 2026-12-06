//! The bank's CAN link (`bank/DESIGN.md`, "Links"): the private frames on
//! CAN2 itself, with the inverter's; built with the Cargo feature
//! `bank-can` only (the default build carries the RS485 link,
//! `bank_rs485`). [`Link`] has the RS485 link's interface for the bank task.
//!
//! - **Receive:** the bank task's own CAN2 reads; CAN2 filter bank 14 takes
//!   the private range (`bank_task::can2_bank_filters`).
//! - **Send:** a queue, lowest ID first (a heartbeat before a block), into at
//!   most two of the three mailboxes, so an inverter frame always finds the
//!   third; a frame older than its period is dropped, in the queue or in a
//!   mailbox (a stale heartbeat is worse than none), and all are dropped
//!   when the address changes (`Outputs::abort_tx`).
//! - **Settings unreadable** at start-up: [`bank_probe_task`] listens for
//!   a bank on CAN2 first.

use embassy_futures::select::{select, Either};
use embassy_stm32::can::{frame::Frame as HwFrame, Can, CanTx, Id};
use embassy_time::{Duration, Instant, Timer};

use super::bank_link::{self, STATUS};
use super::bank_task::{bank_can_task, can2_bank_filters, mailbox, now_ms, Mailboxes};
use crate::bank::frame::{Frame, Kind, PrivId};
use crate::bank::node::{CanState, LinkState, Node, Outputs};
use crate::bank::{timing, Timing};
use crate::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use crate::shared::Shared;

/// Private frames waiting for a mailbox.
const QUEUE: usize = 24;
/// Mailboxes private frames may take; the third stays for the inverter.
const PRIVATE_MAILBOXES: usize = 2;

/// The CAN link: nothing to configure.
pub struct LinkConfig;

/// What the link hands the task apart from CAN2's reads: nothing ever
/// comes ([`Link::receive`]).
pub(super) type Heard = ();
/// The link in the bank status (Modbus 0xA026).
pub(super) const CODE: u16 = 0;
/// The private frames come on CAN2.
pub(super) const PRIVATE_ON_CAN: bool = true;
/// Every pack hears the inverter: a master sends to it whatever it heard.
pub(super) const INVERTER_HEARD_ONLY: bool = false;

/// The controller's error state (ESR).
fn can_state() -> CanState {
    let esr = embassy_stm32::pac::CAN2.esr().read();
    if esr.boff() {
        CanState::BusOff
    } else if esr.epvf() {
        CanState::Passive
    } else {
        CanState::Active
    }
}

/// How long a private frame may wait before it is worth nothing.
fn max_age(f: &Frame) -> u32 {
    match PrivId::decode(f).map(|p| p.kind) {
        Some(Kind::Claim) => timing::CLAIM_WAIT,
        Some(Kind::Heartbeat | Kind::Status) => timing::HB_PERIOD,
        Some(Kind::Write | Kind::Ack) => timing::WRITE_RETRY,
        Some(Kind::BlockReq) => timing::BLOCK_REQ_RETRY,
        _ => timing::PUSH_INTERVAL,
    }
}

/// The private frames waiting for a mailbox.
pub(super) struct Link {
    /// Waiting frames and when they were queued; sent lowest ID first, as
    /// bus arbitration would order them (a heartbeat before a block).
    queue: [(Frame, u32); QUEUE],
    len: usize,
    dropped: u32,
}

impl Link {
    pub(super) fn new(_: LinkConfig, _seed: u32) -> Self {
        Link { queue: [(Frame::default(), 0); QUEUE], len: 0, dropped: 0 }
    }

    /// The node's times on this link: the constants.
    pub(super) fn timing(&self) -> Timing {
        Timing::CAN
    }

    /// Frames wait for a mailbox: look again in 1 ms (a frame takes about
    /// 0.25 ms on the wire).
    pub(super) fn wake(&self) -> Option<Instant> {
        (self.len > 0).then(|| Instant::now() + Duration::from_millis(1))
    }

    /// Nothing comes but through CAN2.
    pub(super) async fn receive() -> Heard {
        core::future::pending().await
    }

    /// The node's clock: the wall clock.
    pub(super) fn now(&self, wall: u32) -> u32 {
        wall
    }

    pub(super) fn heard(&mut self, _node: &mut Node, _: Heard) -> bool {
        false
    }

    pub(super) fn before_tick(&mut self, _node: &mut Node, _wall: u32) {}

    /// The controller's error state.
    pub(super) fn state(&self, _wall: u32) -> LinkState {
        can_state()
    }

    /// The node's frames of a tick into the queue; all of them out on
    /// `abort_tx` (the address changed: nothing of the old one goes out).
    pub(super) fn queue(&mut self, _node: &mut Node, out: &Outputs, _wall: u32, ms: u32, mb: &mut Mailboxes, tx: &mut CanTx<'static>) {
        if out.abort_tx {
            mb.abort(tx, true);
            self.dropped += self.len as u32;
            self.len = 0;
        }
        for f in out.frames.as_slice() {
            self.push(*f, ms);
        }
    }

    /// Nothing of the link's own in the bank status (0xA027-0xA029 stay 0).
    pub(super) fn publish(&self, _ms: u32) {}

    /// UART4's Modbus answers a new address at once.
    pub(super) fn modbus_wait(&self, _node: &Node) -> u32 {
        0
    }

    /// Queue -> mailboxes.
    pub(super) async fn send(&mut self, mb: &mut Mailboxes, tx: &mut CanTx<'static>) {
        self.feed(mb, tx, now_ms());
    }

    fn push(&mut self, f: Frame, now: u32) {
        if self.len == QUEUE {
            // Full: the oldest goes.
            let oldest = (0..self.len).max_by_key(|&i| now.wrapping_sub(self.queue[i].1)).unwrap_or(0);
            self.queue[oldest] = self.queue[self.len - 1];
            self.len -= 1;
            self.dropped += 1;
        }
        self.queue[self.len] = (f, now);
        self.len += 1;
    }

    /// The waiting frame with the lowest ID, dropping the stale ones.
    fn take(&mut self, now: u32) -> Option<(Frame, u32, u32)> {
        let mut i = 0;
        while i < self.len {
            if now.wrapping_sub(self.queue[i].1) > max_age(&self.queue[i].0) {
                self.queue[i] = self.queue[self.len - 1];
                self.len -= 1;
                self.dropped += 1;
            } else {
                i += 1;
            }
        }
        let best = (0..self.len).min_by_key(|&i| self.queue[i].0.id)?;
        let (f, at) = self.queue[best];
        self.queue[best] = self.queue[self.len - 1];
        self.len -= 1;
        Some((f, at, max_age(&f)))
    }

    /// Queue -> mailboxes: drop what is stale, keep a mailbox free.
    fn feed(&mut self, mb: &mut Mailboxes, tx: &mut CanTx<'static>, now: u32) {
        mb.sync();
        for i in 0..3 {
            if let Some((true, at, age)) = mb.mb[i] {
                if now.wrapping_sub(at) > age {
                    tx.abort(mailbox(i));
                    self.dropped += 1;
                }
            }
        }
        mb.sync();
        loop {
            let private = mb.mb.iter().filter(|m| matches!(m, Some((true, ..)))).count();
            if private >= PRIVATE_MAILBOXES || mb.mb.iter().all(|m| m.is_some()) {
                return;
            }
            let Some((f, at, age)) = self.take(now) else { return };
            let Ok(hw) = HwFrame::new_extended(f.id, &f.data[..f.len as usize]) else { continue };
            match tx.try_write(&hw) {
                Ok(st) => mb.mb[st.mailbox() as usize] = Some((true, at, age)),
                Err(_) => {
                    // The same ID is still pending: next round.
                    self.push(f, at);
                    return;
                }
            }
        }
    }
}

/// How long a pack whose settings record could not be read listens for a
/// bank: 10 heartbeat periods of every pack.
const PROBE_MS: u64 = 2000;

/// A frame is a bank heartbeat (an extended frame of the private range, type 1).
fn is_heartbeat(f: &HwFrame) -> bool {
    matches!(f.id(), Id::Extended(id) if id.as_raw() & crate::bank::frame::PRIVATE_BIT != 0
        && (id.as_raw() >> 24 & 0xF) as u8 == Kind::Heartbeat as u8)
}

/// The settings record could not be read at start-up, so bank mode is
/// unknown (`persist_task::BankBoot::Unreadable`): listen `PROBE_MS` on
/// CAN2, sending nothing. Bank heartbeats heard: this run as a bank member,
/// with nothing saved (no bank record, the bank's settings not written);
/// none: the single pack's CAN task, as with bank mode off. Logged either
/// way (the read error is logged by `bank_at_boot`).
#[embassy_executor::task]
pub async fn bank_probe_task(
    spawner: embassy_executor::Spawner,
    mut can: Can<'static>,
    runtime: &'static Shared<BmsRuntimeState>,
    feedback: &'static mut InverterFeedback,
    config: &'static Shared<BmsConfig>,
    secondary: &'static Shared<[u8; crate::config::secondary::SECONDARY_BYTES]>,
    dvl_pack_10mv: u16,
) {
    can2_bank_filters();
    super::task::set_bit_timing(&mut can);
    let end = Instant::now() + Duration::from_millis(PROBE_MS);
    let heard = {
        let listen = async {
            can.enable().await;
            loop {
                if let Ok(env) = can.read().await {
                    if is_heartbeat(&env.frame) {
                        return true;
                    }
                }
            }
        };
        let ticker = async {
            while Instant::now() < end {
                crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
                Timer::after(Duration::from_millis(100)).await;
            }
            false
        };
        match select(listen, ticker).await {
            Either::First(h) | Either::Second(h) => h,
        }
    };
    if heard {
        defmt::warn!("bank: settings unreadable, bank heartbeats heard: a bank member for this run (not saved)");
        STATUS.with(|s| s.alarms |= bank_link::alarm_bit::UNSAVED);
        spawner.spawn(bank_can_task(can, runtime, feedback, config, secondary, dvl_pack_10mv, None, false, LinkConfig).unwrap());
    } else {
        defmt::warn!("bank: settings unreadable, no bank heard in {} ms: single pack", PROBE_MS);
        // The single pack's task sets its own filter (bank 14); bank 15 off.
        {
            use embassy_stm32::pac::CAN1;
            CAN1.fmr().modify(|w| w.set_finit(true));
            CAN1.fa1r().modify(|w| w.set_fact(15, false));
            CAN1.fmr().modify(|w| w.set_finit(false));
        }
        spawner.spawn(super::task::can_task(can, runtime, feedback, config, secondary, dvl_pack_10mv).unwrap());
    }
}

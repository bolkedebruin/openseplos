//! The bank's RS485 link on the board (`bank::link::rs485`, `bank/DESIGN.md`,
//! "The RS485 link"): on UART4 (RS485 #1, both internal link jacks), the
//! wire it shares with Modbus and the PC tools (`comms::modbus::bus`), at
//! the UART4 baud (`storage::settings`), 8N1.
//!
//! - **Receive:** the Modbus task owns the receiver and hands the bank's
//!   bursts to `bus::share::BANK_RX`, each stamped with the time its read
//!   returned.
//! - **Send:** the bank task writes a burst through `bus::share::UART4_TX`
//!   when its `Mac` says so, after a listen ([`quiet`]) and only while the
//!   PC tools leave the bus to the bank ([`pc_quiet`], `rs485::Coexist`).
//! - **In the bank task:** [`Link`], the `Mac` and the PC tools' share of
//!   UART4, with the interface the CAN link's has (`bank_can`): the default
//!   build carries this link, a `bank-can` build that one.
//! - **Direction** (DE/RE): automatic on this board (C drives no DE pin for
//!   UART4: init 0x0800FF38, send 0x08013A60), nothing to switch. Most
//!   likely the transceiver does not hear itself; the link does not need it.

use embassy_stm32::can::CanTx;
use embassy_time::{Duration, Instant};

use super::bank_link::STATUS;
use super::bank_task::{now_ms, Mailboxes};
use crate::bank::link::rs485::{Coexist, Mac, Params, PauseClock, BURST_MAX};
use crate::bank::node::{LinkState, Node, Outputs};
use crate::bank::Timing;
use crate::comms::modbus::bus;
use crate::comms::modbus::bus::share::{Burst, BANK_RX, UART4_TX};

/// The link's microsecond clock (wraps after 71 minutes; the `Mac` only
/// takes differences).
pub fn now_us() -> u32 {
    Instant::now().as_micros() as u32
}

/// Nothing received that the bank task has not had: no byte in the read in
/// progress or in the UART, the channel empty. The listen before a turn (a
/// pack whose turn came late hears the next one start).
pub fn quiet() -> bool {
    !bus::share::receiving() && BANK_RX.is_empty()
}

/// The PC tools leave UART4 to the bank (the bus watch): no update or reset
/// under way, no request waiting for its reply, no reply of ours owed.
pub fn pc_quiet(now_ms: u32) -> bool {
    !bus::update_in_progress(now_ms) && !bus::transaction_open(now_ms) && !bus::reply_pending()
}

/// The RS485 link of a bank (`storage::settings::BankLink::Rs485`): on
/// UART4, shared with the Modbus task (`comms::modbus::bus::share`), at
/// its baud.
pub struct LinkConfig {
    pub baud: u32,
    pub slots: u8,
}

/// What the link hands the task: a burst heard on UART4.
pub(super) type Heard = Burst;
/// The link in the bank status (Modbus 0xA026).
pub(super) const CODE: u16 = 1;
/// CAN2 carries only the inverter's frames: private frames on it are ignored.
pub(super) const PRIVATE_ON_CAN: bool = false;
/// A master sends its inverter frames only while it hears the inverter on
/// its own CAN2 (0x305/0x307 within 2.5 s).
pub(super) const INVERTER_HEARD_ONLY: bool = true;

/// The link in the task: the `Mac`, the PC tools' share of UART4, and the
/// node's clock (stopped while an update pauses the link).
pub(super) struct Link {
    mac: Mac,
    coexist: Coexist,
    out: [u8; BURST_MAX],
    /// The pack an update or a reset went to, until it is heard again.
    left: Option<u8>,
    pause: PauseClock,
    timing: Timing,
}

/// A µs time of the link's clock as an `Instant` (at once if past).
fn at_us(t: u32) -> Instant {
    let d = t.wrapping_sub(now_us()) as i32;
    Instant::now() + Duration::from_micros(d.max(0) as u64)
}

impl Link {
    pub(super) fn new(c: LinkConfig, seed: u32) -> Self {
        let p = Params::new(c.baud, c.slots);
        defmt::info!(
            "Bank link: RS485 on UART4 (shared) at {} baud, {} slots, heartbeat every {} ms",
            p.baud,
            p.slots,
            p.period_ms
        );
        Link {
            mac: Mac::new(p, now_us(), seed),
            coexist: Coexist::new(&p),
            out: [0; BURST_MAX],
            left: None,
            pause: PauseClock::default(),
            timing: p.timing(),
        }
    }

    /// The node's times on this link.
    pub(super) fn timing(&self) -> Timing {
        self.timing
    }

    /// When the `Mac` wants to run next.
    pub(super) fn wake(&self) -> Option<Instant> {
        self.mac.next_wake(now_us()).map(at_us)
    }

    /// The next burst heard (the Modbus task's channel).
    pub(super) async fn receive() -> Heard {
        BANK_RX.receive().await
    }

    /// The node's clock at `wall` ms: the wall clock, stopped while an
    /// update pauses the link.
    pub(super) fn now(&self, wall: u32) -> u32 {
        self.pause.now(wall)
    }

    /// A burst heard, and the others waiting: their frames to the node.
    /// True when the node stopped being master on one of them.
    #[inline(never)]
    pub(super) fn heard(&mut self, node: &mut Node, first: Heard) -> bool {
        let was = node.role() == crate::bank::election::Role::Master;
        let mut b = Some(first);
        while let Some(burst) = b.take() {
            let ms = now_ms();
            for f in self.mac.on_burst(burst.t_us, ms, &burst.bytes[..burst.len as usize], burst.err) {
                // The pack that left talks again: its update is over.
                if self.left == Some(f.id as u8) {
                    self.left = None;
                    bus::update_over();
                }
                node.on_frame(self.pause.now(ms), &f);
            }
            b = BANK_RX.try_receive().ok();
        }
        was && node.role() != crate::bank::election::Role::Master
    }

    /// An update's pause (`DESIGN.md`, "Updating one pack inside a bank"):
    /// while the bus watch holds, the node's clock stands still; the pack
    /// the update or reset went to leaves at once. Before each tick.
    #[inline(never)]
    pub(super) fn before_tick(&mut self, node: &mut Node, wall: u32) {
        let held = bus::update_in_progress(wall);
        if held != self.pause.paused() {
            defmt::info!("bank: RS485 link {} (an update or a reset on UART4)", if held { "paused" } else { "resumed" });
            if !held {
                node.on_link_resumed(self.pause.now(wall));
            }
        }
        self.pause.set(wall, held);
        if let Some(a) = bus::take_update_target() {
            defmt::info!("bank: pack {} leaves (an update or a reset went to it)", a);
            node.on_pack_left(a);
            self.left = Some(a);
        }
    }

    /// The link's state for the node.
    pub(super) fn state(&self, wall: u32) -> LinkState {
        self.mac.state(wall)
    }

    /// The node's frames of a tick into the queue (`wall` ms: the link's
    /// clock); a collision or a conflict the link saw to the node (`ms`:
    /// its clock, which an update's pause stops).
    #[inline(never)]
    pub(super) fn queue(&mut self, node: &mut Node, out: &Outputs, wall: u32, ms: u32, _mb: &mut Mailboxes, _tx: &mut CanTx<'static>) {
        if out.abort_tx {
            self.mac.abort();
        }
        for f in out.frames.as_slice() {
            self.mac.push(*f, wall);
        }
        if self.mac.take_collision() {
            node.on_link_collision(ms);
        }
        if self.mac.take_conflict() {
            defmt::warn!("bank: RS485 turns collide again and again: another pack on address {}?", out.address.unwrap_or(0));
            node.on_link_conflict(ms);
        }
    }

    /// The link's state for Modbus 0xA027-0xA029.
    #[inline(never)]
    pub(super) fn publish(&self, ms: u32) {
        let st = match self.mac.state(ms) {
            LinkState::Active => 0,
            LinkState::Passive => 1,
            LinkState::BusOff => 2,
            LinkState::Blocked => 3,
        } | (self.mac.echo_seen() as u16) << 8;
        let (errors, collisions) = (self.mac.errors(), self.mac.stats.collisions as u16);
        STATUS.with(|s| {
            s.link_state = st;
            s.link_errors = errors;
            s.link_collisions = collisions;
        });
    }

    /// How long UART4's Modbus waits before it answers a new address
    /// (`bank_link::Status::modbus_address`): 5 heartbeat periods.
    pub(super) fn modbus_wait(&self, node: &Node) -> u32 {
        5 * node.timing().hb_period
    }

    /// Our burst, if our turn has come, after a listen: one write through
    /// the Modbus task's sending half.
    pub(super) async fn send(&mut self, _mb: &mut Mailboxes, _tx: &mut CanTx<'static>) {
        if let Some(n) = self.turn() {
            if let Some(tx) = UART4_TX.lock().await.as_mut() {
                let _ = tx.write(&self.out[..n]).await;
            }
            self.mac.on_sent(now_us());
            bus::transmitted();
        }
    }

    /// Our burst, if our turn has come and the bus is ours: quiet, and on
    /// UART4 left to the bank by the PC tools.
    #[inline(never)]
    fn turn(&mut self) -> Option<usize> {
        let (us, ms) = (now_us(), now_ms());
        self.coexist.external(ms.wrapping_sub(bus::since_external_ms(ms)));
        let pc = pc_quiet(ms) && self.coexist.may_send(ms);
        if !self.mac.next_wake(us).is_some_and(|w| (us.wrapping_sub(w) as i32) >= 0) {
            return None;
        }
        self.mac.poll(us, ms, pc && quiet(), &mut self.out)
    }
}

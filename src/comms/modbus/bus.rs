//! UART4 (RS485 #1, the PC port) as a shared bus: the PC tools (BMS-Studio,
//! UpdateBMS, batlog) and, in bank mode, every pack of the bank on one pair
//! of wires (not in C). Pure logic and atomics, host-tested; the Modbus
//! task (`task`) feeds it with every chunk it receives on UART4.
//!
//! **The Modbus address** ([`uart4_address`]): with bank mode off, rt+0x70
//! as today (0 for a single pack). With bank mode running, the pack's bank
//! address (1-16, claimed by the bank node, `bank_link::STATUS`), and
//! nothing at all before the claim or with no address free (0xFE): several
//! packs answering 0 at once would collide, and 0 is Modbus's broadcast
//! address. So in bank mode a broadcast (address 0) is neither answered nor
//! acted on, nor is a frame for another pack. BLE keeps rt+0x70 (one phone,
//! one pack) and safe mode, which runs no bank, answers rt+0x70 at 19200.
//!
//! **Pieces.** A chunk (the bytes until the line went idle) can hold more
//! than one frame: the receive DMA keeps filling the buffer until the task
//! takes it, 1-9 ms late when the executor is busy (measured). So a bank
//! burst and the PC's request right after it arrive as one chunk;
//! [`next_piece`] cuts them apart (a Modbus frame by its own length and
//! CRC, a bank burst by the bank link's `burst_len`).
//!
//! **The bus watch** (for the bank's RS485 link, which keeps its frames out
//! of the PC's way), from every piece ([`heard`]):
//! - [`since_external_ms`]: since the last piece on UART4 that is not a bank
//!   burst: a Modbus frame to or from any address, a bootloader frame,
//!   noise, a UART error.
//! - [`transaction_open`]: a Modbus request was seen and its reply (the
//!   addressed pack's frame with the same function) not yet, for at most
//!   [`REPLY_WINDOW_MS`]. A pack in bank mode drops a read reply it could
//!   not start within [`REPLY_DEADLINE_MS`] of the request (`task`), so no
//!   OpenSeplos read reply comes after the window.
//! - [`update_in_progress`]: an FC10 0x1518 (reset) or 0x1519 (bootloader)
//!   to any address, or a bootloader frame ("::::" frames, UpdateBMS's
//!   ASCII restart), and then any piece that is neither Modbus nor bank
//!   (the PC talks to the bootloader at 19200; at 115200 that is noise and
//!   framing errors), for [`UPDATE_HOLD_MS`] after the last one. The bank
//!   sends nothing then. Noise alone is no update (a jam stays a jam),
//!   except for a pack that has heard nothing readable since its start and
//!   then gets it without a pause ([`NOISE_PIECES`] within
//!   [`NOISE_WINDOW_MS`]): one that restarted during an update at 115200,
//!   which hears the bootloader's 19200 bytes only as errors. And on a bus
//!   the bank's link shares ([`share::share_uart4`]), a pack that has not
//!   sent yet and hears other packs answer the PC but no bank burst for
//!   [`SILENT_BANK_MS`] takes the bank as holding: it started during a hold
//!   whose signs it did not hear (an update that failed, a reset), and a
//!   bank of its own would be a second master once the hold ends.
//! - [`reply_pending`]: this pack owes a reply (from the request to the end
//!   of its reply's last stop bit, [`replied`], which also closes the
//!   transaction: a pack does not hear its own reply).
//!
//! - [`unreadable_alarm`]: only unreadable traffic for 5 minutes, longer
//!   than any update: the wrong baud, most likely (logged once, bank
//!   status 0xA025 bit 4).
//!
//! Times are `u32` ms of the caller's clock (`embassy_time` in the task); a
//! bus quiet for 49.7 days looks busy for one window, once.
//!
//! **Sharing UART4 with the bank's link** (hardware, [`share`]): the bank
//! side registers its `burst_len` before the UART4 Modbus task starts; the
//! task then keeps the receive half, hands bank pieces to
//! [`share::BANK_RX`], and puts the send half in [`share::UART4_TX`] for
//! both (its replies, the bank's bursts).

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

use super::crc::modbus_crc16;
use super::map::{command, fc};

/// What one piece of a chunk is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chunk {
    /// A Modbus RTU frame with a good CRC: `reply` when its shape is a
    /// reply's ([`modbus_len`]), `update` for an FC10 of 0x1518 / 0x1519.
    Modbus { addr: u8, fc: u8, reply: bool, update: bool },
    /// The Seplos bootloader's protocol: "::::" frames, UpdateBMS's ASCII
    /// restart ([`is_ascii_restart`]).
    Bootloader,
    /// A burst of the bank's RS485 link (its `burst_len` said so).
    Bank,
    /// Anything else: noise, a collision, a frame at another baud.
    Foreign,
}


/// The first piece of `b` and its length (> 0 for a non-empty `b`).
/// `bank_len`: the bytes of a bank burst at the start of `b` (0: none),
/// asked first. A Modbus frame is cut at its own length when its CRC holds
/// there; the bootloader's frames and anything else take the rest.
pub fn next_piece(b: &[u8], bank_len: Option<fn(&[u8]) -> usize>) -> (Chunk, usize) {
    let k = bank_len.map_or(0, |f| f(b)).min(b.len());
    if k > 0 {
        return (Chunk::Bank, k);
    }
    if b.starts_with(b"::::") || is_ascii_restart(b) {
        return (Chunk::Bootloader, b.len());
    }
    match modbus_len(b) {
        Some((n, reply)) => {
            let f = b[1] & !fc::EXCEPTION;
            let reg = u16::from_be_bytes([b[2], b[3]]);
            let update = f == fc::WRITE_REGISTERS && (reg == command::SYSTEM_RESET || reg == command::ONLINE_UPGRADE);
            (Chunk::Modbus { addr: b[0], fc: f, reply, update }, n)
        }
        None => (Chunk::Foreign, b.len()),
    }
}

/// UpdateBMS's restart in the ASCII protocol (YD/T 1363 framing), sent
/// after the 0x1519 echo for older firmware: '~', at least 16 uppercase hex
/// digits, CR ("~260046450006010600FD25\r"). Not just a leading '~': noise
/// starts with one in 256 pieces.
pub fn is_ascii_restart(b: &[u8]) -> bool {
    let n = b.len();
    n >= 18 && b[0] == b'~' && b[n - 1] == b'\r' && b[1..n - 1].iter().all(|c| matches!(c, b'0'..=b'9' | b'A'..=b'F'))
}

/// The Modbus RTU frame at the start of `b`: its length and whether it is
/// a reply, when its CRC holds at a length its function gives. A request:
/// a read or single write is 8 bytes, a multiple write `9 + count`. A
/// reply: an exception is 5, a read `5 + count`, a write's echo 8. An
/// 8-byte read that could be either (count 3: register 0x03xx, which no
/// tool reads) counts as a request. Other functions: the whole of `b`.
pub fn modbus_len(b: &[u8]) -> Option<(usize, bool)> {
    if b.len() < 4 {
        return None;
    }
    let f = b[1];
    let lens = if f & fc::EXCEPTION != 0 {
        [0, 5]
    } else {
        match f {
            fc::READ_COILS | 0x02 | 0x03 | fc::READ_INPUT_REGISTERS => [8, 5 + b[2] as usize],
            0x05 | 0x06 => [8, 0],
            fc::WRITE_COILS | fc::WRITE_REGISTERS => [b.get(6).map_or(0, |c| 9 + *c as usize), 8],
            _ => [b.len(), 0],
        }
    };
    lens.iter().position(|n| crc_at(b, *n)).map(|i| (lens[i], i == 1))
}

/// `b[..n]` is a frame whose last two bytes are its CRC.
#[inline(never)]
fn crc_at(b: &[u8], n: usize) -> bool {
    n >= 4 && n <= b.len() && modbus_crc16(&b[..n - 2]) == u16::from_le_bytes([b[n - 2], b[n - 1]])
}

/// The UART4 Modbus address: `None` = answer nothing. Bank mode off:
/// rt+0x70 (`pack_address`). Bank mode running: the claimed bank address
/// 1-16 (`bank_address`; 0 none yet, 0xFE none free: `None`).
pub fn uart4_address(bank_on: bool, bank_address: u8, pack_address: u8) -> Option<u8> {
    match (bank_on, bank_address) {
        (false, _) => Some(pack_address),
        (true, a @ 1..=16) => Some(a),
        (true, _) => None,
    }
}

/// How long after a request its reply may start, as the bank sees it:
/// [`REPLY_DEADLINE_MS`] and the replying pack's wake-up delay (measured up
/// to 9 ms) with a margin.
pub const REPLY_WINDOW_MS: u32 = 120;
/// The latest a pack in bank mode starts a read reply, from when its task
/// took the request (the 4 ms reply delay included); later it sends none
/// and the PC asks again. Measured in the emulator: p99 12 ms, history
/// reads (FC04 0x1600, the EEPROM) up to 66 ms.
pub const REPLY_DEADLINE_MS: u32 = 90;
/// How long the bus belongs to an update after its last sign: longer than
/// the bootloader's quiet erase (WFE) and the pack's restart into it.
pub const UPDATE_HOLD_MS: u32 = 20_000;
/// Unreadable pieces (or UART errors) within [`NOISE_WINDOW_MS`] that are an
/// update sign for a pack that has heard nothing readable since its start.
pub const NOISE_PIECES: u8 = 3;
pub const NOISE_WINDOW_MS: u32 = 500;
/// A pack that has not sent yet and has heard no bank burst for this long
/// after its first readable piece, but other packs' replies to the PC (a
/// running bank's packs, which answer only once they hold a bank address),
/// takes the bank as holding: a running bank's packs send every period,
/// and its master times out in 2.15 s at most (19200, 16 slots). Within
/// the 5 s listen after a start when batlog polls each second.
pub const SILENT_BANK_MS: u32 = 2_500;

/// Unreadable traffic only, for longer than any update: more likely the
/// wrong baud on this pack (or on the PC) than an update ([`check_unreadable`]).
pub const UNREADABLE_ALARM_MS: u32 = 300_000;
/// A pause longer than this ends a run of unreadable traffic.
pub const UNREADABLE_GAP_MS: u32 = 60_000;

/// The watch's state: one per bus ([`WATCH`] for UART4; the tests make
/// their own).
pub struct Watch {
    /// The end of the last non-bank piece.
    last_external: AtomicU32,
    /// The open request: (address << 8 | function) and until when; `open`
    /// false once its reply came or a later request replaced it.
    open: AtomicBool,
    open_key: AtomicU16,
    open_until: AtomicU32,
    /// The last sign of an update; `update` false when none was seen.
    update: AtomicBool,
    update_at: AtomicU32,
    reply_pending: AtomicBool,
    /// The address an FC10 0x1518 / 0x1519 request went to, or its echo came
    /// from (1-247; 0 none
    /// since the last [`Watch::take_update_target`]): the pack that restarts
    /// (bank-rs485: it leaves the bank; the others only pause).
    target: AtomicU8,
    /// A Modbus frame or a bank burst was heard since the start.
    readable: AtomicBool,
    /// The hold running was started by a fresh-pack rule (noise, a silent
    /// bank), no real sign since: the first bank burst ends it (bank-rs485).
    noise_hold: AtomicBool,
    /// The first readable piece since the start (`readable` set then).
    readable_at: AtomicU32,
    /// A bank burst was heard since the start.
    bank_heard: AtomicBool,
    /// The bank's link shares this bus ([`share::share_uart4`]): the silent
    /// bank rule applies.
    bank_shares: AtomicBool,
    /// This pack's bank link has sent a burst since the start: the
    /// fresh-pack rule is over (bank-rs485; its listen after the start,
    /// 5 s, is when it must catch an update running).
    talked: AtomicBool,
    /// Unreadable pieces in a row (for [`NOISE_PIECES`]) and when the first
    /// of them came.
    noise_n: AtomicU16,
    noise_at: AtomicU32,
    /// The run of unreadable traffic since the last readable piece: whether
    /// there is one, when it began, its last piece, and whether
    /// [`Watch::check_unreadable`] has reported it.
    run: AtomicBool,
    run_since: AtomicU32,
    run_last: AtomicU32,
    run_alarm: AtomicBool,
    run_reported: AtomicBool,
}

/// UART4's watch, fed by its Modbus task.
pub static WATCH: Watch = Watch::new();

impl Watch {
    pub const fn new() -> Self {
        Self {
            last_external: AtomicU32::new(0),
            open: AtomicBool::new(false),
            open_key: AtomicU16::new(0),
            open_until: AtomicU32::new(0),
            update: AtomicBool::new(false),
            update_at: AtomicU32::new(0),
            reply_pending: AtomicBool::new(false),
            target: AtomicU8::new(0),
            readable: AtomicBool::new(false),
            noise_hold: AtomicBool::new(false),
            readable_at: AtomicU32::new(0),
            bank_heard: AtomicBool::new(false),
            bank_shares: AtomicBool::new(false),
            talked: AtomicBool::new(false),
            noise_n: AtomicU16::new(0),
            noise_at: AtomicU32::new(0),
            run: AtomicBool::new(false),
            run_since: AtomicU32::new(0),
            run_last: AtomicU32::new(0),
            run_alarm: AtomicBool::new(false),
            run_reported: AtomicBool::new(false),
        }
    }

    /// A piece heard at `now` (its end, as far as the task knows).
    #[inline(never)]
    pub fn heard(&self, chunk: Chunk, now: u32) {
        if chunk == Chunk::Foreign {
            self.unreadable(now);
        } else {
            if !self.readable.swap(true, Ordering::AcqRel) {
                self.readable_at.store(now, Ordering::Release);
            }
            self.run.store(false, Ordering::Release);
            self.run_alarm.store(false, Ordering::Release);
            // A hold that only noise started ends at the first bank burst:
            // the bank's packs talking mean no update holds them. Else a
            // fresh pack whose first traffic was a cold start's collisions
            // would hold for as long as collisions keep coming, 20 s apart
            // at most. Not at the PC's frames: the bank may hold still
            // (the updated pack not back yet). A real sign makes it a real
            // hold.
            let sign = matches!(chunk, Chunk::Bootloader | Chunk::Modbus { update: true, .. });
            if sign {
                self.noise_hold.store(false, Ordering::Release);
            } else if chunk == Chunk::Bank && self.noise_hold.swap(false, Ordering::AcqRel) {
                self.update.store(false, Ordering::Release);
            }
        }
        match chunk {
            Chunk::Bank => {
                self.bank_heard.store(true, Ordering::Release);
                return;
            }
            Chunk::Modbus { addr, fc: f, reply, update } => {
                let key = (addr as u16) << 8 | f as u16;
                if reply {
                    if self.open.load(Ordering::Acquire) && self.open_key.load(Ordering::Acquire) == key {
                        self.open.store(false, Ordering::Release);
                    }
                    if !update && self.silent_bank(now) {
                        if !self.update_hold(now) {
                            self.noise_hold.store(true, Ordering::Release);
                        }
                        self.update_sign(now);
                    }
                } else {
                    self.open_key.store(key, Ordering::Release);
                    self.open_until.store(now.wrapping_add(REPLY_WINDOW_MS), Ordering::Release);
                    // A broadcast gets no reply: nothing to wait for.
                    self.open.store(addr != 0, Ordering::Release);
                }
                if update {
                    self.update_sign(now);
                    // The request or its echo (a pack that missed one hears
                    // the other): both name the pack.
                    if (1..=247).contains(&addr) {
                        self.target.store(addr, Ordering::Release);
                    }
                }
            }
            Chunk::Bootloader => self.update_sign(now),
            Chunk::Foreign => {
                if self.update_hold(now) {
                    self.update_sign(now);
                } else if self.noise_without_pause(now) {
                    self.update_sign(now);
                    self.noise_hold.store(true, Ordering::Release);
                }
            }
        }
        self.last_external.store(now, Ordering::Release);
    }

    /// The run of unreadable traffic goes on (or starts after a pause).
    fn unreadable(&self, now: u32) {
        if !self.run.load(Ordering::Acquire) || now.wrapping_sub(self.run_last.load(Ordering::Acquire)) >= UNREADABLE_GAP_MS {
            self.run_since.store(now, Ordering::Release);
            self.run_reported.store(false, Ordering::Release);
            self.run.store(true, Ordering::Release);
        }
        self.run_last.store(now, Ordering::Release);
    }

    /// One more unreadable piece; true when it makes [`NOISE_PIECES`]
    /// within [`NOISE_WINDOW_MS`] and nothing readable was ever heard.
    fn noise_without_pause(&self, now: u32) -> bool {
        if self.readable.load(Ordering::Acquire) || self.talked.load(Ordering::Acquire) {
            return false;
        }
        let mut n = self.noise_n.load(Ordering::Acquire);
        if n == 0 || now.wrapping_sub(self.noise_at.load(Ordering::Acquire)) >= NOISE_WINDOW_MS {
            self.noise_at.store(now, Ordering::Release);
            n = 0;
        }
        n += 1;
        self.noise_n.store(n, Ordering::Release);
        n >= NOISE_PIECES as u16
    }

    /// Another pack's reply to the PC at `now` shows a bank that holds: the
    /// bank shares this bus, this pack has not sent yet, and no bank burst
    /// came in the [`SILENT_BANK_MS`] since its first readable piece. Only
    /// within [`UPDATE_HOLD_MS`] of that piece: a bank's hold ends 20 s
    /// after its last sign, which came before this pack's start, so a bus
    /// whose other packs never send a burst (bank mode off on them) holds
    /// this pack 40 s at most. (This pack's own replies, [`Watch::replied`],
    /// come only after its claim, its first burst.)
    fn silent_bank(&self, now: u32) -> bool {
        if !self.bank_shares.load(Ordering::Acquire) || self.talked.load(Ordering::Acquire) || self.bank_heard.load(Ordering::Acquire) {
            return false;
        }
        let since = now.wrapping_sub(self.readable_at.load(Ordering::Acquire));
        (SILENT_BANK_MS..UPDATE_HOLD_MS).contains(&since)
    }

    /// The bank's RS485 link shares this bus ([`share::share_uart4`]).
    pub fn bank_shares(&self) {
        self.bank_shares.store(true, Ordering::Release);
    }

    fn update_sign(&self, now: u32) {
        self.update_at.store(now, Ordering::Release);
        self.update.store(true, Ordering::Release);
    }

    pub fn since_external_ms(&self, now: u32) -> u32 {
        now.wrapping_sub(self.last_external.load(Ordering::Acquire))
    }

    pub fn transaction_open(&self, now: u32) -> bool {
        self.open.load(Ordering::Acquire) && (self.open_until.load(Ordering::Acquire).wrapping_sub(now) as i32) > 0
    }

    /// An update's hold, or the unreadable alarm (the wrong baud: quiet is
    /// the safe side).
    pub fn update_in_progress(&self, now: u32) -> bool {
        self.update_hold(now) || self.run_alarm.load(Ordering::Acquire)
    }

    fn update_hold(&self, now: u32) -> bool {
        self.update.load(Ordering::Acquire) && now.wrapping_sub(self.update_at.load(Ordering::Acquire)) < UPDATE_HOLD_MS
    }

    pub fn reply_pending(&self) -> bool {
        self.reply_pending.load(Ordering::Acquire)
    }

    /// The bank's link sent a burst: noise is no update sign any more for
    /// this pack (it listened 5 s first). A cold start of a whole bank
    /// collides only after every pack has started to send, so its
    /// collisions do not hold the bank for 20 s.
    pub fn transmitted(&self) {
        self.talked.store(true, Ordering::Release);
    }

    /// The update is over before its hold ran out: the pack it went to is
    /// back on the bank's link (bank-rs485 heard it). The bank need not sit
    /// out the rest of the 20 s, during which the returned pack, hearing
    /// nobody, would found a bank of its own.
    pub fn update_over(&self) {
        self.update.store(false, Ordering::Release);
    }

    /// The pack an update or a reset went to since the last call (its
    /// address), once.
    pub fn take_update_target(&self) -> Option<u8> {
        match self.target.swap(0, Ordering::AcqRel) {
            0 => None,
            a => Some(a),
        }
    }

    pub fn set_reply_pending(&self, on: bool) {
        self.reply_pending.store(on, Ordering::Release);
    }

    pub fn replied(&self, addr: u8, f: u8, now: u32) {
        self.heard(Chunk::Modbus { addr, fc: f & !fc::EXCEPTION, reply: true, update: false }, now);
        self.set_reply_pending(false);
    }

    /// Unreadable traffic has gone on for [`UNREADABLE_ALARM_MS`] with no
    /// readable piece and no pause of [`UNREADABLE_GAP_MS`]: sets the alarm
    /// ([`Watch::unreadable_alarm`]; a readable piece clears it) and is true
    /// once per run, for the log. Called now and then (the task's minute).
    pub fn check_unreadable(&self, now: u32) -> bool {
        let on = self.run.load(Ordering::Acquire)
            && now.wrapping_sub(self.run_last.load(Ordering::Acquire)) < UNREADABLE_GAP_MS
            && now.wrapping_sub(self.run_since.load(Ordering::Acquire)) >= UNREADABLE_ALARM_MS;
        self.run_alarm.store(on, Ordering::Release);
        on && !self.run_reported.swap(true, Ordering::AcqRel)
    }

    pub fn unreadable_alarm(&self) -> bool {
        self.run_alarm.load(Ordering::Acquire)
    }
}

/// A piece heard on UART4 at `now`.
pub fn heard(chunk: Chunk, now: u32) {
    WATCH.heard(chunk, now);
}

/// A UART error on UART4 (framing, noise, overrun): traffic we could not
/// read.
pub fn error(now: u32) {
    WATCH.heard(Chunk::Foreign, now);
}

/// Milliseconds since the last piece on UART4 that was not a bank burst
/// (since the start before the first one: the bus counts as busy then).
pub fn since_external_ms(now: u32) -> u32 {
    WATCH.since_external_ms(now)
}

/// A request on UART4 still waits for its reply.
pub fn transaction_open(now: u32) -> bool {
    WATCH.transaction_open(now)
}

/// A firmware update (or a remote reset) owns UART4.
pub fn update_in_progress(now: u32) -> bool {
    WATCH.update_in_progress(now)
}

/// UART4's [`Watch::transmitted`].
pub fn transmitted() {
    WATCH.transmitted()
}

/// UART4's [`Watch::update_over`].
pub fn update_over() {
    WATCH.update_over()
}

/// UART4's [`Watch::take_update_target`].
pub fn take_update_target() -> Option<u8> {
    WATCH.take_update_target()
}

/// This pack owes a Modbus reply on UART4.
pub fn reply_pending() -> bool {
    WATCH.reply_pending()
}

/// From the request to the end of the reply's transmission (`task`).
pub fn set_reply_pending(on: bool) {
    WATCH.set_reply_pending(on);
}

/// This pack's reply to a request for `addr` with function `f` has gone,
/// or none will: no longer pending, the transaction over (this pack does
/// not hear its own reply), and the bus busy until now.
pub fn replied(addr: u8, f: u8, now: u32) {
    WATCH.replied(addr, f, now);
}

/// UART4 has carried only unreadable traffic for 5 minutes: the wrong baud
/// here or on the PC, most likely (bank status 0xA025 bit 4). While it is
/// on, [`update_in_progress`] is too: the pack keeps its bank frames off
/// the bus, the safe side.
pub fn unreadable_alarm() -> bool {
    WATCH.unreadable_alarm()
}

/// See [`Watch::check_unreadable`] (UART4's task, once a minute).
pub fn check_unreadable(now: u32) -> bool {
    WATCH.check_unreadable(now)
}

/// UART4 shared with the bank's RS485 link (hardware only).
#[cfg(feature = "hal")]
pub mod share {
    #[cfg(not(feature = "bank-can"))]
    use core::cell::Cell;
    use embassy_stm32::mode::Async;
    use embassy_stm32::usart::UartTx;
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    #[cfg(not(feature = "bank-can"))]
    use embassy_sync::blocking_mutex::Mutex as CellMutex;
    use embassy_sync::channel::Channel;
    use embassy_sync::mutex::Mutex;

    /// A bank burst's bytes at most (the link's longest is 97).
    pub const BURST_LEN: usize = 128;

    /// A bank piece heard on UART4: when the task took its chunk
    /// (`Instant` µs), its bytes, or a UART error (`err`: framing, noise,
    /// overrun; the bytes unknown).
    pub struct Burst {
        pub t_us: u32,
        pub len: u8,
        pub err: bool,
        pub bytes: [u8; BURST_LEN],
    }

    /// Bank pieces for the bank task (full: the newest is dropped).
    pub static BANK_RX: Channel<CriticalSectionRawMutex, Burst, 4> = Channel::new();

    /// UART4's send half while shared: the Modbus task's replies and the
    /// bank's bursts, one write per lock.
    pub static UART4_TX: Mutex<CriticalSectionRawMutex, Option<UartTx<'static, Async>>> = Mutex::new(None);

    #[cfg(not(feature = "bank-can"))]
    static BURST_LEN_FN: CellMutex<CriticalSectionRawMutex, Cell<Option<fn(&[u8]) -> usize>>> =
        CellMutex::new(Cell::new(None));

    /// The bank's link runs on UART4: `burst_len` gives the bytes of a
    /// burst at the start of a chunk (0: none). Before the UART4 Modbus
    /// task starts (`main`); without it the task keeps UART4 to itself.
    #[cfg(not(feature = "bank-can"))]
    pub fn share_uart4(burst_len: fn(&[u8]) -> usize) {
        BURST_LEN_FN.lock(|f| f.set(Some(burst_len)));
        super::WATCH.bank_shares();
    }

    /// The bank link's `burst_len` when it shares UART4.
    #[cfg(not(feature = "bank-can"))]
    pub fn burst_len() -> Option<fn(&[u8]) -> usize> {
        BURST_LEN_FN.lock(|f| f.get())
    }

    /// A `bank-can` build carries no RS485 link: UART4 is never shared, and
    /// the Modbus task's sharing code folds away.
    #[cfg(feature = "bank-can")]
    pub const fn burst_len() -> Option<fn(&[u8]) -> usize> {
        None
    }

    /// The receive buffer of the UART4 Modbus task (its DMA count starts
    /// here).
    pub const RX_LEN: usize = 256;

    /// Bytes are coming in: the UART4 receive DMA (DMA2 channel 3, RM0008
    /// 13.3.7) has taken some for the read in progress, or the UART holds
    /// one. The listen before a bank turn.
    pub fn receiving() -> bool {
        use embassy_stm32::pac;
        let ch = pac::DMA2.ch(2);
        (ch.cr().read().en() && ch.ndtr().read().ndt() as usize != RX_LEN) || pac::UART4.sr().read().rxne()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(b: &[u8]) -> Vec<u8> {
        let mut v = b.to_vec();
        v.extend_from_slice(&modbus_crc16(b).to_le_bytes());
        v
    }

    const NO_BANK: Option<fn(&[u8]) -> usize> = None;
    /// The bank link's own: a burst is 17-byte frames, each the mark (a
    /// reserved Modbus address), 15 bytes with no zero, a 0x00.
    const BANK: Option<fn(&[u8]) -> usize> = Some(crate::bank::link::rs485::burst_len);

    fn burst(frames: usize) -> Vec<u8> {
        let mut v = Vec::new();
        for k in 0..frames {
            v.push(crate::bank::link::rs485::MARK);
            v.extend((1..=15).map(|i| (i + k) as u8));
            v.push(0);
        }
        v
    }

    fn one(b: &[u8]) -> Chunk {
        let (c, n) = next_piece(b, NO_BANK);
        assert_eq!(n, b.len());
        c
    }

    #[test]
    fn requests_and_replies() {
        let rd = frame(&[2, 4, 0x10, 0, 0, 0x12]);
        assert_eq!(one(&rd), Chunk::Modbus { addr: 2, fc: 4, reply: false, update: false });
        let mut r = vec![2, 4, 36];
        r.extend_from_slice(&[0x11; 36]);
        assert_eq!(one(&frame(&r)), Chunk::Modbus { addr: 2, fc: 4, reply: true, update: false });
        let coils = frame(&[2, 1, 18, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert!(matches!(one(&coils), Chunk::Modbus { fc: 1, reply: true, .. }));
        let wr = frame(&[3, 0x10, 0xA0, 0, 0, 1, 2, 0, 30]);
        assert!(matches!(one(&wr), Chunk::Modbus { reply: false, update: false, .. }));
        let echo = frame(&[3, 0x10, 0xA0, 0, 0, 1]);
        assert!(matches!(one(&echo), Chunk::Modbus { reply: true, .. }));
        let exc = frame(&[3, 0x84, 2]);
        assert_eq!(one(&exc), Chunk::Modbus { addr: 3, fc: 4, reply: true, update: false });
        // UpdateBMS's 0x1519 = 0x55AA to address 0, its echo; 0x1518.
        let boot = [0, 16, 21, 25, 0, 1, 2, 85, 170, 82, 39];
        assert_eq!(one(&boot), Chunk::Modbus { addr: 0, fc: 0x10, reply: false, update: true });
        assert!(matches!(one(&[0, 16, 21, 25, 0, 1, 213, 211]), Chunk::Modbus { reply: true, update: true, .. }));
        assert!(matches!(one(&frame(&[5, 0x10, 0x15, 0x18, 0, 1, 2, 0x55, 0xAA])), Chunk::Modbus { update: true, .. }));
    }

    #[test]
    fn the_rest() {
        let rfl = b"::::RFL\x00\x00\x00\x00\xFF\x22\r\r\r\r";
        assert_eq!(one(rfl), Chunk::Bootloader);
        assert_eq!(one(b"~260046450006010600FD25\r"), Chunk::Bootloader);
        // A leading '~' alone is noise (1 piece in 256).
        for noise in [&b"~"[..], b"~\r", b"~2600464500\r", b"~260046450006010600fd25\r", b"~260046450006010600FD25", b"~\x00\x13\xff\x80\x41\x41\x41\x41\x41\x41\x41\x41\x41\x41\x41\x41\r"] {
            assert_eq!(one(noise), Chunk::Foreign, "{noise:?}");
        }
        let mut bad = frame(&[2, 4, 0x10, 0, 0, 0x12]);
        bad[7] ^= 1;
        assert_eq!(one(&bad), Chunk::Foreign);
        assert_eq!(one(&[0, 0, 0]), Chunk::Foreign);
        assert_eq!(one(&[0; 300]), Chunk::Foreign);
        assert_eq!(next_piece(&burst(2), NO_BANK), (Chunk::Foreign, 34), "no bank link: noise");
        // The bank link decides first, even on a Modbus-valid start.
        assert_eq!(next_piece(&burst(1), BANK), (Chunk::Bank, 17));
    }

    /// Chunks the DMA joined: cut at each frame's end.
    #[test]
    fn joined_chunks() {
        let rd = frame(&[2, 4, 0x10, 0, 0, 0x12]);
        let mut c = burst(3);
        c.extend_from_slice(&rd);
        assert_eq!(next_piece(&c, BANK), (Chunk::Bank, 51));
        assert_eq!(next_piece(&c[51..], BANK), (Chunk::Modbus { addr: 2, fc: 4, reply: false, update: false }, 8));
        let mut c = rd.clone();
        c.extend_from_slice(&burst(1));
        assert_eq!(next_piece(&c, BANK).1, 8);
        assert_eq!(next_piece(&c[8..], BANK), (Chunk::Bank, 17));
        // A reply, then a burst; a write request, then a burst.
        let mut r = vec![2, 4, 4, 1, 2, 3, 4];
        r = frame(&r);
        let mut c = r.clone();
        c.extend_from_slice(&burst(2));
        assert_eq!(next_piece(&c, BANK), (Chunk::Modbus { addr: 2, fc: 4, reply: true, update: false }, 9));
        let wr = frame(&[3, 0x10, 0xA0, 0, 0, 1, 2, 0, 30]);
        let mut c = wr.clone();
        c.extend_from_slice(&burst(1));
        assert_eq!(next_piece(&c, BANK).1, 11);
        // A frame cut short: noise for the rest.
        assert_eq!(next_piece(&rd[..6], BANK), (Chunk::Foreign, 6));
    }

    #[test]
    fn addresses() {
        assert_eq!(uart4_address(false, 0, 0), Some(0), "a single pack: rt+0x70, as today");
        assert_eq!(uart4_address(false, 5, 0), Some(0));
        assert_eq!(uart4_address(true, 0, 0), None, "no address claimed yet: silent");
        assert_eq!(uart4_address(true, 0xFE, 0), None, "none free: silent");
        assert_eq!(uart4_address(true, 1, 0), Some(1));
        assert_eq!(uart4_address(true, 16, 0), Some(16));
        assert_eq!(uart4_address(true, 17, 0), None);
    }

    fn req(a: u8) -> Chunk {
        Chunk::Modbus { addr: a, fc: 4, reply: false, update: false }
    }

    fn rsp(a: u8) -> Chunk {
        Chunk::Modbus { addr: a, fc: 4, reply: true, update: false }
    }

    /// What the UART4 task feeds the watch for a chunk: its pieces.
    fn feed(w: &Watch, b: &[u8], now: u32) {
        let mut at = 0;
        while at < b.len() {
            let (c, k) = next_piece(&b[at..], NO_BANK);
            w.heard(c, now);
            at += k;
        }
    }

    #[test]
    fn transactions() {
        let w = Watch::new();
        let t = 1_000_000u32;
        // A request opens a transaction; the addressed pack's reply ends it.
        w.heard(req(3), t);
        assert_eq!(w.since_external_ms(t + 7), 7);
        assert!(w.transaction_open(t + 5));
        w.heard(rsp(2), t + 6);
        assert!(w.transaction_open(t + 6), "another pack's frame");
        w.heard(rsp(3), t + 8);
        assert!(!w.transaction_open(t + 8));
        // No reply: open for the window only.
        w.heard(req(4), t + 10);
        assert!(w.transaction_open(t + 10 + REPLY_WINDOW_MS - 1));
        assert!(!w.transaction_open(t + 10 + REPLY_WINDOW_MS));
        // A later request replaces it; a broadcast opens none.
        w.heard(req(5), t + 200);
        w.heard(req(0), t + 201);
        assert!(!w.transaction_open(t + 202));
        // Bank bursts are not external.
        w.heard(Chunk::Bank, t + 300);
        assert_eq!(w.since_external_ms(t + 300), 99);
        // This pack's own request: pending until its reply has gone.
        w.heard(req(6), t + 1000);
        w.set_reply_pending(true);
        assert!(w.reply_pending() && w.transaction_open(t + 1001));
        w.replied(6, 4, t + 1010);
        assert!(!w.reply_pending() && !w.transaction_open(t + 1010));
        assert_eq!(w.since_external_ms(t + 1012), 2);
        // Wrapping clock.
        w.heard(Chunk::Foreign, u32::MAX - 5);
        assert_eq!(w.since_external_ms(4), 10);
        w.heard(req(9), u32::MAX - 5);
        assert!(w.transaction_open(10));
        assert!(!w.transaction_open(REPLY_WINDOW_MS));
    }

    #[test]
    fn updates() {
        let w = Watch::new();
        let t = 1_000_000u32;
        w.heard(Chunk::Bank, t);
        // 0x1519 to any address is an update, and the bootloader's traffic
        // at another baud (noise, errors) keeps it.
        w.heard(Chunk::Modbus { addr: 7, fc: 0x10, reply: false, update: true }, t + 500);
        assert!(w.update_in_progress(t + 500));
        // Pack 7 restarts: the bank's link takes it as leaving, once; its
        // echo names it too; a broadcast (the "hush" to address 0) nobody.
        assert_eq!(w.take_update_target(), Some(7));
        assert_eq!(w.take_update_target(), None);
        let w3 = Watch::new();
        w3.heard(Chunk::Modbus { addr: 9, fc: 0x10, reply: true, update: true }, t);
        assert_eq!(w3.take_update_target(), Some(9), "the echo alone");
        let w2 = Watch::new();
        w2.heard(Chunk::Bootloader, t);
        w2.update_over();
        assert!(!w2.update_in_progress(t + 1), "the updated pack is back");
        w.heard(Chunk::Modbus { addr: 0, fc: 0x10, reply: false, update: true }, t + 700);
        assert_eq!(w.take_update_target(), None);
        w.heard(Chunk::Foreign, t + 15_000);
        w.heard(Chunk::Foreign, t + 30_000);
        assert!(w.update_in_progress(t + 30_000 + UPDATE_HOLD_MS - 1));
        assert!(!w.update_in_progress(t + 30_000 + UPDATE_HOLD_MS));
        // Over: noise is noise again; a bootloader frame is a sign.
        w.heard(Chunk::Foreign, t + 60_000);
        assert!(!w.update_in_progress(t + 60_000));
        w.heard(Chunk::Bootloader, t + 70_000);
        assert!(w.update_in_progress(t + 71_000));
    }

    /// Noise that starts with '~' (one piece in 256) is no update sign, for
    /// a running pack or a fresh one.
    #[test]
    fn tilde_noise_is_no_update() {
        for fresh in [false, true] {
            let w = Watch::new();
            if !fresh {
                w.heard(rsp(1), 0);
            }
            feed(&w, b"~\x13\xa7\x00\xfe", 100);
            feed(&w, b"~\r", 1_000);
            feed(&w, b"~2600464\r", 2_000);
            assert!(!w.update_in_progress(2_000), "fresh {fresh}");
        }
    }

    /// The restart frame exactly: '~', 16 or more uppercase hex digits, CR.
    #[test]
    fn ascii_restart_edges() {
        assert!(is_ascii_restart(b"~260046450006010600FD25\r"), "UpdateBMS's");
        assert!(is_ascii_restart(b"~0123456789ABCDEF\r"), "16 digits, 18 bytes");
        assert!(!is_ascii_restart(b"~0123456789ABCDE\r"), "15 digits");
        assert!(!is_ascii_restart(b"~260046450006010600fd25\r"), "lowercase hex");
        assert!(!is_ascii_restart(b"~260046450006010600FD25"), "no CR");
        assert!(!is_ascii_restart(b"~260046450006010600FD25\n"), "LF, not CR");
        assert!(!is_ascii_restart(b"~2600464500060106G0FD25\r"), "not hex");
        assert!(!is_ascii_restart(b" 260046450006010600FD25\r"), "no '~'");
        assert!(!is_ascii_restart(b"~"));
        assert!(!is_ascii_restart(b"~\r"));
        assert!(!is_ascii_restart(b""));
    }

    /// The fresh-pack rule's edges: 3 unreadable pieces, the third less than
    /// 500 ms after the first; never once anything readable was heard.
    #[test]
    fn noise_threshold_edges() {
        let fresh = |times: &[u32]| {
            let w = Watch::new();
            for &t in times {
                w.heard(Chunk::Foreign, t);
            }
            w.update_in_progress(*times.last().unwrap())
        };
        assert!(!fresh(&[0, 100]), "2 pieces");
        assert!(fresh(&[0, 100, 200]), "3 within 0.2 s");
        assert!(fresh(&[0, 250, 499]), "the third at 499 ms");
        assert!(!fresh(&[0, 250, 500]), "the third at 500 ms starts a new count");
        assert!(fresh(&[0, 250, 500, 600, 700]), "... which 600 and 700 complete");
        assert!(!fresh(&[0, 400, 800, 1200, 1600]), "one every 400 ms: never 3 in 0.5 s");
        // A UART error is heard as an unreadable piece (`error`).
        let w = Watch::new();
        w.heard(Chunk::Foreign, 10);
        w.heard(Chunk::Foreign, 20);
        assert!(!w.update_in_progress(20));
        w.heard(Chunk::Foreign, 30);
        assert!(w.update_in_progress(30));
        // One readable piece (a Modbus frame, a bank burst) and the same
        // noise is no sign.
        for first in [rsp(1), Chunk::Bank] {
            let w = Watch::new();
            w.heard(first, 0);
            for t in [10, 20, 30, 40, 50] {
                w.heard(Chunk::Foreign, t);
            }
            assert!(!w.update_in_progress(50), "{first:?}");
        }
    }

    /// After its first burst a pack's noise is no update sign.
    #[test]
    fn noise_after_our_first_burst_is_no_sign() {
        let w = Watch::new();
        w.transmitted();
        for t in [0, 100, 200, 300] {
            w.heard(Chunk::Foreign, t);
        }
        assert!(!w.update_in_progress(300));
        // A real sign still is.
        w.heard(Chunk::Bootloader, 400);
        assert!(w.update_in_progress(400));
    }

    /// A hold the fresh-pack rule started (a cold start's collisions look
    /// like it) ends at the first bank burst; more noise or the PC's frames
    /// keep it, as a real sign does.
    #[test]
    fn a_noise_hold_ends_at_readable_traffic() {
        let noisy = || {
            let w = Watch::new();
            for t in [0, 100, 200] {
                w.heard(Chunk::Foreign, t);
            }
            assert!(w.update_in_progress(200));
            w
        };
        let w = noisy();
        w.heard(Chunk::Foreign, 5_000);
        assert!(w.update_in_progress(20_000), "noise keeps it");
        w.heard(rsp(1), 20_500);
        assert!(w.update_in_progress(20_500), "the PC's frames do not end it");
        w.heard(Chunk::Bank, 21_000);
        assert!(!w.update_in_progress(21_000), "the bank talking does");
        w.heard(Chunk::Foreign, 21_100);
        assert!(!w.update_in_progress(21_100), "and noise is noise again");
        // A real sign during it: a real hold, which readable traffic keeps.
        for sign in [Chunk::Bootloader, Chunk::Modbus { addr: 3, fc: 0x10, reply: false, update: true }] {
            let w = noisy();
            w.heard(sign, 1_000);
            w.heard(Chunk::Bank, 2_000);
            assert!(w.update_in_progress(2_000), "{sign:?}");
        }
    }

    /// A pack that starts while the bank holds for an update whose signs it
    /// did not hear (a 0x1519 that failed: no bootloader traffic follows)
    /// hears batlog's polls answered and no bank burst: it holds too, until
    /// the bank talks again (bank-sim `--rs485 115200 --pc`, seed 108: the
    /// pack founded a bank of its own, a second master beside the paused
    /// one).
    #[test]
    fn a_silent_bank_holds_a_fresh_pack() {
        let fresh = || {
            let w = Watch::new();
            w.bank_shares();
            w
        };
        let t = 1_000u32;
        let w = fresh();
        w.heard(req(11), t);
        w.heard(rsp(11), t + 10);
        w.heard(rsp(1), t + SILENT_BANK_MS - 1);
        assert!(!w.update_in_progress(t + SILENT_BANK_MS - 1), "not yet");
        w.heard(rsp(1), t + SILENT_BANK_MS);
        assert!(w.update_in_progress(t + SILENT_BANK_MS));
        // More replies keep it, as noise keeps a noise hold.
        w.heard(rsp(3), t + 10_000);
        assert!(w.update_in_progress(t + 10_000 + UPDATE_HOLD_MS - 1));
        // The bank talking ends it.
        w.heard(Chunk::Bank, t + 12_000);
        assert!(!w.update_in_progress(t + 12_000));
        w.heard(rsp(3), t + 13_000);
        assert!(!w.update_in_progress(t + 13_000), "a bank was heard");
        // Bounded: no sign later than UPDATE_HOLD_MS after the first
        // readable piece (other packs in bank mode off never send a burst).
        let w = fresh();
        w.heard(req(1), t);
        w.heard(rsp(1), t + 5_000);
        w.heard(rsp(1), t + UPDATE_HOLD_MS - 1);
        w.heard(rsp(1), t + UPDATE_HOLD_MS);
        assert!(w.update_in_progress(t + 2 * UPDATE_HOLD_MS - 2));
        assert!(!w.update_in_progress(t + 2 * UPDATE_HOLD_MS - 1));
        // Not after a bank burst, not once this pack has sent, not with bank
        // mode off (the bus not shared: a single pack's bootloader update
        // channel checks the watch too).
        for k in 0..3 {
            let w = if k == 2 { Watch::new() } else { fresh() };
            match k {
                0 => w.heard(Chunk::Bank, t),
                1 => w.transmitted(),
                _ => {}
            }
            w.heard(req(1), t + 1);
            w.heard(rsp(1), t + 5_000);
            assert!(!w.update_in_progress(t + 5_000), "case {k}");
        }
        // A real sign during it makes it a real hold: a bank burst (a pack
        // that missed the update) does not end it.
        let w = fresh();
        w.heard(rsp(1), t);
        w.heard(rsp(1), t + 3_000);
        w.heard(Chunk::Bootloader, t + 3_500);
        w.heard(Chunk::Bank, t + 4_000);
        assert!(w.update_in_progress(t + 4_000));
        // ... nor do the replies weaken a real hold.
        let w = fresh();
        w.heard(Chunk::Modbus { addr: 0, fc: 0x10, reply: false, update: true }, t);
        w.heard(rsp(1), t + 3_000);
        w.heard(Chunk::Bank, t + 4_000);
        assert!(w.update_in_progress(t + 4_000));
    }

    /// UpdateBMS's ASCII restart after the 0x1519 echo is an update sign.
    #[test]
    fn the_ascii_restart_is_an_update() {
        let w = Watch::new();
        w.heard(rsp(1), 0);
        feed(&w, b"~260046450006010600FD25\r", 100);
        assert!(w.update_in_progress(100 + UPDATE_HOLD_MS - 1));
    }

    /// A pack that starts (or restarts) during an update while UART4 runs
    /// at 115200 hears the bootloader's 19200 bytes only as UART errors and
    /// noise: with nothing readable heard since its start it keeps quiet,
    /// for as long as that traffic goes on.
    #[test]
    fn fresh_pack_hears_19200_bootloader_at_115200() {
        let w = Watch::new();
        let mut t = 50;
        for _ in 0..3 {
            w.heard(Chunk::Foreign, t);
            t += 40;
        }
        assert!(w.update_in_progress(t));
        // A WFD packet a second for two minutes (errors), the erase's quiet
        // seconds before them.
        t += 5_000;
        for _ in 0..120 {
            w.heard(Chunk::Foreign, t);
            assert!(w.update_in_progress(t));
            t += 1_000;
        }
        // WFG: the bus is quiet, the hold runs out.
        assert!(w.update_in_progress(t + UPDATE_HOLD_MS - 1_001));
        assert!(!w.update_in_progress(t + UPDATE_HOLD_MS));
        // Sparse noise before anything readable: pauses, no update.
        let w = Watch::new();
        for k in 0..5 {
            w.heard(Chunk::Foreign, 1_000 * k);
        }
        assert!(!w.update_in_progress(4_000));
    }

    /// A pack that has heard readable traffic never takes noise as an
    /// update: a jam stays a jam.
    #[test]
    fn running_pack_with_noise() {
        let w = Watch::new();
        w.heard(Chunk::Bank, 0);
        for k in 0..2_400 {
            w.heard(Chunk::Foreign, 10 + k);
        }
        assert!(!w.update_in_progress(2_410));
        w.heard(req(3), 3_000);
        feed(&w, &[0x7E; 40], 3_100);
        assert!(!w.update_in_progress(3_100));
    }

    /// Only unreadable traffic for 5 minutes: the alarm, reported once;
    /// cleared by a readable piece; a pause starts a new run.
    #[test]
    fn unreadable_for_5_minutes() {
        let w = Watch::new();
        let mut t = 0u32;
        let mut reports = 0;
        while t <= UNREADABLE_ALARM_MS + 120_000 {
            w.heard(Chunk::Foreign, t);
            if t % 60_000 == 0 {
                reports += w.check_unreadable(t) as u32;
                assert_eq!(w.unreadable_alarm(), t >= UNREADABLE_ALARM_MS, "{t}");
            }
            t += 1_000;
        }
        assert_eq!(reports, 1, "logged once");
        assert!(w.update_in_progress(t), "and quiet while it is on");
        w.heard(rsp(1), t);
        assert!(!w.unreadable_alarm() && !w.update_in_progress(t));
        assert!(!w.check_unreadable(t));
        // Noise after a pause of more than a minute is a new run.
        let w = Watch::new();
        w.heard(Chunk::Foreign, 0);
        w.heard(Chunk::Foreign, 200_000);
        assert!(!w.check_unreadable(UNREADABLE_ALARM_MS + 1));
        // The bus going quiet ends it too.
        let w = Watch::new();
        for k in 0..=300 {
            w.heard(Chunk::Foreign, 1_000 * k);
        }
        assert!(w.check_unreadable(300_000));
        assert!(!w.check_unreadable(300_000 + UNREADABLE_GAP_MS));
        assert!(!w.unreadable_alarm());
    }

    /// The free functions are UART4's watch.
    #[test]
    fn the_uart4_watch() {
        set_reply_pending(true);
        assert!(reply_pending());
        replied(1, 4, 5);
        assert!(!reply_pending());
    }
}

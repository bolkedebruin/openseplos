//! The Modbus RTU slave task, one per RS485 port, and the write actions.
//!
//! Each request is parsed and answered by `handler` (pure, host-tested);
//! what a write changes is returned as a [`WriteAction`] and run here:
//! parameter saves before the reply (as C, which saves inside the request
//! handler), everything else after it (a reset must come after the reply).

use embassy_stm32::mode::Async;
use embassy_stm32::usart::{Uart, UartRx, UartTx};

use crate::config::types::BmsRuntimeState;
use crate::comms::modbus::handler::{serve, Port, SharedState, WriteAction};
use crate::comms::modbus::map::{exception, fc, group, group_of};
use crate::comms::modbus::bus::{self, share, Chunk};
use crate::comms::modbus::rtu::{build_error_response, build_read_response, parse_request, ModbusRequest, RtuError};
use embassy_time::{Duration, Instant};

pub use super::DISPLAY_BUS_ADDR;

/// Modbus RTU slave on one RS485 port, the same register handler on each, as
/// C (byte parser 0x080136C8, one context per port):
/// - UART4 (RS485 #1, the PC port: BMS-Studio, UpdateBMS), `fixed_addr =
///   None`: at `runtime.pack_address` (0 for a standalone pack), in bank
///   mode at the bank address ([`uart4_address`]); every chunk it hears
///   feeds the bus watch (`bus`). When the bank's link shares UART4
///   (`bus::share`), chunks are cut into pieces, bank pieces go to the
///   bank task and the send half is shared;
/// - USART2 (RS485 #2) in "LCD display" mode at [`DISPLAY_BUS_ADDR`].
#[embassy_executor::task(pool_size = 2)]
pub async fn modbus_task(
    uart: Uart<'static, Async>,
    state: &'static SharedState,
    port: &'static str,
    fixed_addr: Option<u8>,
) {
    let mut rx_buf = [0u8; share::RX_LEN];
    defmt::info!("Modbus slave on {}", port);
    let (tx, mut rx) = uart.split();
    let burst_len = if fixed_addr.is_none() { share::burst_len() } else { None };
    let mut tx = match burst_len {
        Some(_) => {
            *share::UART4_TX.lock().await = Some(tx);
            defmt::info!("Modbus {}: shared with the bank's link", port);
            Tx::Shared
        }
        None => Tx::Own(tx),
    };
    let mut tx_buf = [0u8; 256];
    // Per-port counts, logged once a minute (instead of one line per bad
    // frame: the updater's bootloader frames used to fill the log ring).
    let mut stats = PortStats::default();
    let mut log = RequestLog::new();
    let mut next_report = Instant::now() + REPORT_EVERY;
    let watch = fixed_addr.is_none();

    loop {
        let Some(n) = read_request(&mut rx, &mut rx_buf, &mut stats, &mut next_report, port, watch, burst_len.is_some()).await else {
            continue;
        };
        let taken = Instant::now();
        let mut at = 0;
        while at < n {
            let rest = &rx_buf[at..n];
            // Pieces only when the bank's link shares UART4; otherwise the
            // chunk is one request, as before.
            let (chunk, k) = match (watch, burst_len) {
                (false, _) => (Chunk::Foreign, rest.len()),
                (true, None) => (bus::next_piece(rest, None).0, rest.len()),
                (true, Some(_)) => bus::next_piece(rest, burst_len),
            };
            at += k;
            let frame = &rest[..k];
            if watch {
                bus::heard(chunk, now_ms());
            }
            if chunk == Chunk::Bank {
                to_bank(frame, taken, false);
                continue;
            }
            if burst_len.is_some() && !matches!(chunk, Chunk::Modbus { .. }) {
                stats.bad += 1;
                continue;
            }
            // Slave address: fixed (display bus), or runtime+0x70
            // (pack_address), as in the C byte parser; the bank address in
            // bank mode.
            let (slave_addr, bank_on) = match fixed_addr {
                Some(a) => (Some(a), false),
                None => uart4_address(state),
            };
            let Some(slave_addr) = slave_addr else {
                stats.other_address += 1;
                continue;
            };
            // In bank mode the bank's link waits for this reply (`bus`).
            let owed = bank_on && matches!(chunk, Chunk::Modbus { addr, reply: false, .. } if addr == slave_addr);
            if owed {
                bus::set_reply_pending(true);
            }
            let (tx_len, action) = match serve_frame(state, frame, slave_addr, Port::Wired, &mut tx_buf).await {
                Ok(reply) => {
                    stats.requests += 1;
                    log.note(port, frame, &tx_buf, reply.0);
                    reply
                }
                Err(RtuError::AddressMismatch) => {
                    stats.other_address += 1;
                    (0, WriteAction::None)
                }
                Err(e) => {
                    stats.bad += 1;
                    stats.last_error = Some(e);
                    (0, WriteAction::None)
                }
            };
            let mut tx_len = if silenced(&tx_buf[..tx_len]) { 0 } else { tx_len };
            // Flash writes before the reply, as C (it saves inside the
            // request handler and answers afterwards): the master does not
            // send its next request into the ~0.1 s the save blocks this
            // port.
            let action = before_reply(action, state);
            // On a shared bus a late read reply is dropped (the PC asks
            // again): the other packs' bank links wait only
            // `bus::REPLY_WINDOW_MS` for it. A write's reply always goes.
            if owed && is_read(frame[1]) && Instant::now().saturating_duration_since(taken) > LATE {
                stats.late += 1;
                tx_len = 0;
            }
            if tx_len > 0 {
                send_reply(&mut tx, &tx_buf[..tx_len], &mut stats, port, taken, owed).await;
            }
            if owed {
                // Sent, dropped or none (an exception 03, an unknown
                // function): the request is over either way.
                bus::replied(slave_addr, frame[1], now_ms());
            }
            execute_write_action(action, state);
        }
    }
}

/// A bank piece (or a UART error) for the bank task (`bus::share`).
#[inline(never)]
fn to_bank(piece: &[u8], taken: Instant, err: bool) {
    let n = piece.len().min(share::BURST_LEN);
    let mut b = share::Burst { t_us: taken.as_micros() as u32, len: n as u8, err, bytes: [0; share::BURST_LEN] };
    b.bytes[..n].copy_from_slice(&piece[..n]);
    let _ = share::BANK_RX.try_send(b);
}

/// The port's send half: its own, or UART4's shared with the bank's link.
enum Tx {
    Own(UartTx<'static, Async>),
    Shared,
}

impl Tx {
    /// Writes `b` (at most 500 ms); with `flush`, until its last stop bit.
    async fn send(&mut self, b: &[u8], flush: bool) -> bool {
        let mut shared = None;
        let tx = match self {
            Tx::Own(tx) => tx,
            Tx::Shared => match shared.insert(share::UART4_TX.lock().await).as_mut() {
                Some(tx) => tx,
                None => return false,
            },
        };
        if embassy_time::with_timeout(Duration::from_millis(500), tx.write(b)).await.is_err() {
            return false;
        }
        if flush {
            // On a shared bus the reply ends with its last stop bit, not
            // when the DMA has handed over the last byte
            // (`bus::reply_pending`): at most two characters, 1 ms at 19200.
            for _ in 0..crate::cycles_us(1_200) / 8 {
                if embassy_stm32::pac::UART4.sr().read().tc() {
                    break;
                }
            }
        }
        true
    }
}

/// The UART4 address and whether bank mode runs (`bus::uart4_address`):
/// rt+0x70, or the bank address (`bank_link::STATUS`, set by the bank task
/// before it first awaits, so before this task takes its first request).
#[inline(never)]
pub fn uart4_address(state: &SharedState) -> (Option<u8>, bool) {
    let (on, address) = crate::comms::can::bank_link::STATUS.with(|s| (s.on, s.modbus_address));
    (bus::uart4_address(on, address, pack_address(state)), on)
}

/// The bus watch's clock.
fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

/// FC01 / FC04: a read, safe to drop and ask again.
fn is_read(f: u8) -> bool {
    f == fc::READ_COILS || f == fc::READ_INPUT_REGISTERS
}

/// A read reply that cannot start within `bus::REPLY_DEADLINE_MS` of the
/// request, with the reply delay still to come, is late.
const LATE: Duration = Duration::from_millis(bus::REPLY_DEADLINE_MS as u64 - REPLY_DELAY.as_millis());

/// One chunk (DMA until the line is idle), its length when it can be a
/// frame (4 bytes or more); or, at `next_report`, the minute's counts in
/// the log. `watch`: UART4, whose chunks feed the bus watch; `bank`: its
/// UART errors go to the bank task too.
async fn read_request(
    rx: &mut UartRx<'static, Async>,
    rx_buf: &mut [u8; share::RX_LEN],
    stats: &mut PortStats,
    next_report: &mut Instant,
    port: &str,
    watch: bool,
    bank: bool,
) -> Option<usize> {
    use embassy_futures::select::{select, Either};
    match select(rx.read_until_idle(rx_buf), embassy_time::Timer::at(*next_report)).await {
        Either::First(Ok(n)) if n >= 4 => {
            stats.bytes += n as u32;
            Some(n)
        }
        Either::First(Ok(n)) => {
            stats.bytes += n as u32;
            stats.bad += 1;
            if watch && n > 0 {
                bus::heard(Chunk::Foreign, now_ms());
            }
            None
        }
        Either::First(Err(_)) => {
            stats.read_errors += 1;
            if watch {
                bus::error(now_ms());
            }
            if bank {
                to_bank(&[], Instant::now(), true);
            }
            None
        }
        Either::Second(()) => {
            if watch && bus::check_unreadable(now_ms()) {
                defmt::warn!("UART4: only unreadable traffic for 5 min: baud mismatch?");
            }
            stats.report(port);
            *stats = PortStats::default();
            *next_report += REPORT_EVERY;
            None
        }
    }
}

/// C sends nothing at all when the answer is exception 3 ("illegal data
/// value"): V1.5D 0x08010CC6 (USART2) and 0x08013CBC (UART4).
fn silenced(reply: &[u8]) -> bool {
    reply.len() >= 3 && reply[1] & fc::EXCEPTION != 0 && reply[2] == exception::ILLEGAL_DATA_VALUE
}

/// The reply, after at least 3.5 character times of silence (Modbus RTU:
/// 1.8 ms at 19200). read_until_idle returns one character time after the
/// request; answering at once can hit a master whose transceiver has not
/// released the bus yet (the LCD on RS485-2 showed only zeros under Rust,
/// 2026-11-25). C answers from its main loop, several ms later. The DMA
/// write is bounded: a reply of 256 bytes takes 133 ms at 19200, and a
/// transmitter that never completes must not hold this port (RS485-1 is the
/// way to update and reset the BMS remotely).
async fn send_reply(tx: &mut Tx, reply: &[u8], stats: &mut PortStats, port: &str, taken: Instant, shared: bool) {
    embassy_time::Timer::after(REPLY_DELAY).await;
    stats.replies += 1;
    stats.reply_max_ms = stats.reply_max_ms.max(Instant::now().saturating_duration_since(taken).as_millis() as u16);
    if !tx.send(reply, shared).await {
        defmt::error!("Modbus {}: reply not sent within 500 ms", port);
    }
}

/// Raw request/reply pairs in the log: the first frame of every distinct
/// request (function, register, count; the first DISTINCT kinds), and one
/// every 10 minutes (SAMPLES of them right after the start) -- to see
/// everything a master such as the LCD asks for, its start-up included.
struct RequestLog {
    seen: [(u8, u16, u16); DISTINCT],
    seen_n: usize,
    sampled: u8,
    next_sample: embassy_time::Instant,
}

/// Raw request/reply pairs logged after a start.
const SAMPLES: u8 = 6;
/// Distinct request kinds logged once each.
const DISTINCT: usize = 24;

impl RequestLog {
    fn new() -> Self {
        Self {
            seen: [(0, 0, 0); DISTINCT],
            seen_n: 0,
            // Only the 10-minute samples (plus new kinds).
            sampled: SAMPLES,
            next_sample: embassy_time::Instant::now() + embassy_time::Duration::from_secs(600),
        }
    }

    fn note(&mut self, port: &str, rx: &[u8], tx: &[u8; 256], tx_len: usize) {
        let n = rx.len();
        if n < 6 {
            return;
        }
        let kind = (rx[1], u16::from_be_bytes([rx[2], rx[3]]), u16::from_be_bytes([rx[4], rx[5]]));
        let new_kind = !self.seen[..self.seen_n].contains(&kind) && self.seen_n < DISTINCT;
        if new_kind {
            self.seen[self.seen_n] = kind;
            self.seen_n += 1;
        }
        if new_kind || self.sample_due() {
            defmt::debug!(
                "Modbus {} sample: rx {=[u8]:02x} -> tx {=[u8]:02x} ({} B)",
                port, &rx[..n.min(16)], &tx[..tx_len.min(16)], tx_len
            );
        }
    }

    fn sample_due(&mut self) -> bool {
        let now = embassy_time::Instant::now();
        if self.sampled < SAMPLES {
            self.sampled += 1;
            self.next_sample = now + embassy_time::Duration::from_secs(600);
            return true;
        }
        if now >= self.next_sample {
            self.next_sample = now + embassy_time::Duration::from_secs(600);
            return true;
        }
        false
    }
}

/// Silence before a reply (Modbus RTU t3.5 is 1.8 ms at 19200).
const REPLY_DELAY: embassy_time::Duration = embassy_time::Duration::from_millis(4);
/// How often each port logs its counts.
const REPORT_EVERY: embassy_time::Duration = embassy_time::Duration::from_secs(60);

#[derive(Default)]
struct PortStats {
    bytes: u32,
    requests: u32,
    replies: u32,
    other_address: u32,
    bad: u32,
    read_errors: u32,
    last_error: Option<RtuError>,
    /// Read replies dropped as late (bank mode).
    late: u32,
    /// The longest from taking a request to starting its reply.
    reply_max_ms: u16,
}

impl PortStats {
    fn report(&self, port: &str) {
        if self.bytes == 0 {
            defmt::debug!("Modbus {}: nothing received in 60 s", port);
            return;
        }
        defmt::debug!(
            "Modbus {}: 60 s: {} B, {} requests, {} replies (max {} ms after the request, {} late), {} for other addresses, {} bad ({:?}), {} read errors",
            port, self.bytes, self.requests, self.replies, self.reply_max_ms, self.late, self.other_address, self.bad,
            self.last_error, self.read_errors
        );
    }
}

/// One request frame: the reply length in `tx` and the write action, or
/// why the frame is not answered (another address, a bad frame). Shared by
/// the RS485 ports and the BLE port (C byte parser 0x080136C8 and
/// dispatcher 0x0800A004 on every port context); on BLE, reads only
/// (`handler::refuse_on_port`).
pub async fn serve_frame(
    state: &SharedState,
    rx: &[u8],
    slave_addr: u8,
    port: Port,
    tx: &mut [u8],
) -> Result<(usize, WriteAction), RtuError> {
    let req = parse_request(rx, slave_addr)?;
    // History reads wait for the EEPROM task; everything else is answered
    // from RAM at once.
    if req.function_code == fc::READ_INPUT_REGISTERS && group_of(req.register_addr) == group::HISTORY {
        let comm = state.config.with(|c| c.function_switches);
        return Ok((read_history(&req, comm, tx).await, WriteAction::None));
    }
    Ok(answer(&req, port, state, tx))
}

/// A request answered from a snapshot. Not async, so the snapshot lives on
/// the stack for this call only, not in the task's future.
fn answer(req: &ModbusRequest<'_>, port: Port, state: &SharedState, tx: &mut [u8]) -> (usize, WriteAction) {
    let snap = state.snapshot();
    let safe_mode = crate::platform::boot::SAFE_MODE.load(core::sync::atomic::Ordering::Relaxed);
    serve(req, port, safe_mode, &snap.view(), tx)
}

/// runtime+0x70, the pack's Modbus address on the PC and BLE ports.
pub fn pack_address(state: &SharedState) -> u8 {
    state.runtime.with(|rt| rt.pack_address)
}

/// One history read at a time: the request/reply signals (`history::
/// READ_REQ`, `READ_DONE`) are single, shared by UART4, USART2 and BLE.
/// Two ports reading at once made the first time out or get the second's
/// record. A second port waits for the first read (at most its 300 ms).
static HISTORY_READ: embassy_sync::mutex::Mutex<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, ()> =
    embassy_sync::mutex::Mutex::new(());

/// FC04 0x1600, history (C 0x0801205E -> 0x080176AC). The EEPROM read is
/// done by the persist task, which owns the bus (`history::READ_REQ`).
async fn read_history(req: &ModbusRequest<'_>, function_switches: u8, out: &mut [u8]) -> usize {
    use crate::storage::history;
    if function_switches & crate::config::switches::function::HISTORY == 0 {
        return build_error_response(req.slave_addr, req.function_code, exception::ILLEGAL_FUNCTION, out);
    }
    let _one_at_a_time = HISTORY_READ.lock().await;
    let (addr, left) = match history::CURSOR.request(history::RING.load(), req.register_count) {
        Ok(v) => v,
        Err(code) => return build_error_response(req.slave_addr, req.function_code, code, out),
    };
    history::READ_DONE.reset();
    history::READ_REQ.signal(addr);
    let rec = match embassy_time::with_timeout(Duration::from_millis(300), history::READ_DONE.wait()).await {
        Ok(Some(rec)) => rec,
        _ => return build_error_response(req.slave_addr, req.function_code, history::EXC_READ_FAILED, out),
    };
    build_read_response(req.slave_addr, req.function_code, &history::reply_data(&rec, left), out)
}

/// Run the parameter writes (RAM, flash, apply) now and return None for
/// them; any other action is returned to run after the reply.
pub fn before_reply(action: WriteAction, state: &SharedState) -> WriteAction {
    match action {
        WriteAction::Config { .. }
        | WriteAction::Secondary { .. }
        | WriteAction::ZeroCurrent { .. }
        | WriteAction::FactoryReset { .. }
        | WriteAction::OpenSeplos(_) => {
            execute_write_action(action, state);
            WriteAction::None
        }
        other => other,
    }
}

/// Execute a write action returned by the command handler.
pub fn execute_write_action(action: WriteAction, state: &SharedState) {
    let ram = crate::config::runtime::Ram::new(state.config, state.runtime, state.secondary);
    let rt = |f: &mut dyn FnMut(&mut BmsRuntimeState)| state.runtime.with(|r| f(r));
    match action {
        WriteAction::None => {}
        WriteAction::OpenSeplos(w) => {
            use crate::comms::modbus::openseplos::Write;
            use core::sync::atomic::Ordering;
            match w {
                Write::Settings(settings) => {
                    crate::storage::settings::set(settings);
                }
                Write::ManualRequest(on) => crate::storage::full_charge::command_request(on),
                Write::BankMode(value) => crate::storage::settings::set_bank_byte(value),
                Write::BankSlots(value) => crate::storage::settings::set_bank_slots(value),
                Write::Uart4Baud(baud) => {
                    crate::storage::settings::set_uart4_baud(baud);
                }
                Write::BankField(field, value) => {
                    crate::comms::can::bank_link::queue_write(field, value);
                }
                Write::IrMode(m) => {
                    use crate::charge::ccl;
                    if ccl::IR_MODE.swap(m, Ordering::Relaxed) != m {
                        defmt::info!("Charge limit: IR mode {} over Modbus (0 auto, 1 off, 2 compensated, 3 state of power)", m);
                    }
                    ccl::SAVE_REQ.store(true, Ordering::Release);
                }
                Write::ColdMode(m) => {
                    use crate::charge::ccl;
                    if ccl::COLD_MODE.swap(m, Ordering::Relaxed) != m {
                        defmt::info!("Charge limit: cold limit {=str} over Modbus", if m == 0 { "on" } else { "off" });
                    }
                    ccl::SAVE_REQ.store(true, Ordering::Release);
                }
                Write::ResetResistance => {
                    // Only a request: the BMS task forgets the learner's
                    // resistances and the baselines in one step (it logs).
                    crate::charge::ccl::request_reset();
                }
                Write::InService(days) => {
                    // The SOC task takes it (`soc::soh`), saved there.
                    crate::soc::soh::IN_SERVICE_REQ.store(1 << 16 | days as u32, Ordering::Release);
                    defmt::info!("SOH: in service since day {} (since 2000) over Modbus", days);
                }
            }
        }
        WriteAction::Config { cfg, save } => ram.set_config(&cfg, save),
        WriteAction::Secondary { block } => ram.set_secondary(&block),
        WriteAction::ZeroCurrent { block } => ram.zero_current(&block),
        WriteAction::FactoryReset { cfg } => ram.factory_reset(&cfg),
        WriteAction::RuntimeFlags { set, clear } => rt(&mut |r| r.request_flags = (r.request_flags | set) & !clear),
        WriteAction::MaintenanceMode { set, clear, enter } => rt(&mut |r| {
            r.request_flags = (r.request_flags | set) & !clear;
            r.shutdown_command_state = enter as u16;
        }),
        WriteAction::PowerOff => rt(&mut |r| {
            // C 0x08012786: the power-off request bit and
            // shutdown_command_state = 2. The BMS task's emergency shutdown
            // check acts on the bit (`protection::faults::emergency_shutdown_check`).
            r.request_flags |= crate::config::status_bits::request::POWER_OFF;
            r.shutdown_command_state = 2;
        }),
        WriteAction::SaveCapacityAndReset | WriteAction::SaveCycleCountAndReset => {
            // 0x1519 (UpdateBMS "Online Upgrade"): also erase the bootloader
            // marker page, as C 0x08012858, so the reset lands in the
            // bootloader's download mode (src/platform/boot.rs).
            if matches!(action, WriteAction::SaveCycleCountAndReset) {
                crate::platform::boot::ERASE_MARKER.store(true, core::sync::atomic::Ordering::Release);
            }
            // The EEPROM task owns the RTC/EEPROM bus: it saves, then resets.
            crate::comms::modbus::handler::SAVE_AND_RESET.store(true, core::sync::atomic::Ordering::Release);
        }
        WriteAction::AerosolBusLevel { level } => rt(&mut |r| {
            use crate::config::status_bits::misc::{BUS_LEVEL, BUS_UPDATED};
            let v = r.misc_flags | BUS_UPDATED;
            r.misc_flags = if level { v | BUS_LEVEL } else { v & !BUS_LEVEL };
        }),
        WriteAction::SetClock { time } => crate::storage::rtc::request_set(&time),
        WriteAction::SetHistorySchedule { start, end, interval, active } => {
            crate::storage::history::SCHEDULE.store(&start, &end, interval);
            if let Some(on) = active {
                let bit = crate::config::status_bits::request::TIMED_RECORDING;
                rt(&mut |r| r.request_flags = if on { r.request_flags | bit } else { r.request_flags & !bit });
            }
        }
        WriteAction::CapacityCycleReset => {
            // C 0x080127DC: the history ring (+0/+2), the discharge
            // counter (+8, its accumulator and rt+0x8E), then the RTC block
            // saved. Each through its owner: the ring by the EEPROM task, the
            // counter by the BMS task, which then has the block saved.
            use core::sync::atomic::Ordering;
            crate::storage::history::CLEAR_REQ.store(true, Ordering::Release);
            crate::soc::discharge_counter::CLEAR_REQ.store(crate::soc::discharge_counter::CLEAR_RUNNING_DATA, Ordering::Release);
        }
        WriteAction::BuzzerBeep => rt(&mut |r| r.shutdown_flags |= crate::config::status_bits::shutdown::BEEP),
    }
}

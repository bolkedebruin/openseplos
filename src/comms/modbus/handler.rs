//! The Modbus request handler: one parsed request in, the reply and a
//! [`WriteAction`] out. Pure and host-tested; `task` runs the actions.
//!
//! | FC | Registers | What |
//! |---|---|---|
//! | 04 | 0x1000, 0x1100, 0x1300 | copies of RAM structs (`registers`) |
//! | 04 | 0x2000, 0x2100, 0x2900 | system snapshot, SOC state (`system`) |
//! | 04 | 0x1500 | the clock |
//! | 04 | 0x1600 | history records (answered by `task`, it waits for the EEPROM) |
//! | 04 | 0x1700 | product identity (raw byte order) |
//! | 04 | 0x1800 | the inverter protocol (`pcs`) |
//! | 04 | 0x8000, 0x9000 | firmware log and crash record (OpenSeplos only, `debug_log`) |
//! | 04, 10 | 0xA000 | OpenSeplos settings, status and the manual full-charge trigger (`openseplos`) |
//! | 04 | 0xA060 | the charge current limit and its limiters (`openseplos`, `charge::ccl`) |
//! | 04 | 0xA100 | balancing learned per pack (`openseplos`, `outputs::balance_learn`) |
//! | 01 | 0x1200, 0x1400, 0x2200 | status bits, config switches, snapshot status |
//! | 10 | 0x1300, 0x1700, 0x1800 | parameter writes (`config::write`) |
//! | 10 | 0x1500-0x151D | clock, history schedule, calibrations, commands |
//! | 0F | 0x1400 | config switch writes |
//!
//! The register map and C references: `REGISTERS.md`.

use crate::config::secondary::{self, IDENTITY_OFFSET, IDENTITY_WORDS, SECONDARY_BYTES};
use crate::config::offsets::{cfg, rt};
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::shared::Shared;
use crate::config::write::{self as cfgw, CONFIG_BYTES};
use crate::comms::modbus::map::{self, command, exception::*, fc, group, group_of, offset_in_group, protocol};
use crate::comms::modbus::openseplos;
use crate::comms::modbus::pcs;
use crate::comms::modbus::registers;
use crate::comms::modbus::rtu::{
    build_error_response, build_read_response, build_write_response, ModbusRequest,
};

/// What one request is answered from: references into a [`Snapshot`].
pub struct ModbusState<'a> {
    pub runtime: &'a BmsRuntimeState,
    pub config: &'a BmsConfig,
    /// Secondary config block (flash 0x0803F000); 0x1700 reads its identity bytes.
    pub secondary: &'a [u8; SECONDARY_BYTES],
}

/// Copies of the shared state, taken for one request. Other tasks write
/// the statics; the handler reads these copies, so no Rust reference to
/// memory that changes is ever held.
pub struct Snapshot {
    pub runtime: BmsRuntimeState,
    pub config: BmsConfig,
    pub secondary: [u8; SECONDARY_BYTES],
}

impl Snapshot {
    pub fn view(&self) -> ModbusState<'_> {
        ModbusState { runtime: &self.runtime, config: &self.config, secondary: &self.secondary }
    }
}

/// Where the Modbus tasks find the shared state (`main.rs` statics, which
/// other tasks write). Reads go through [`SharedState::snapshot`]; the
/// write actions (`task.rs`) change single fields in one synchronous step
/// (`crate::shared`).
pub struct SharedState {
    pub runtime: &'static Shared<BmsRuntimeState>,
    pub config: &'static Shared<BmsConfig>,
    pub secondary: &'static Shared<[u8; SECONDARY_BYTES]>,
}

impl SharedState {
    pub fn snapshot(&self) -> Snapshot {
        Snapshot { runtime: self.runtime.get(), config: self.config.get(), secondary: self.secondary.get() }
    }
}

/// FC04 0x1800 "PCS-Control-Info": 0x24 words in raw memory order
/// (`crate::comms::modbus::pcs`).
pub const PCS_INFO_WORDS: usize = pcs::BLOCK / 2;

/// Set by Modbus 0x1518/0x1519 once the reply is sent; the EEPROM task
/// saves SOC/capacity/cycles and then resets the MCU (C: port ctx+0x100,
/// SYSRESETREQ at 0x08013650).
pub static SAVE_AND_RESET: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Actions that the caller must perform after sending the Modbus response.
/// Write commands can't directly mutate state (handler only has shared refs),
/// so they return an action for the task loop to execute.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteAction {
    /// No side effect needed.
    None,
    /// FC10 0xA000.. (not in C): an OpenSeplos settings write, the manual
    /// full-charge trigger, the bank settings or a system block field
    /// (`openseplos::Write`); carried out before the reply (`task`).
    OpenSeplos(openseplos::Write),
    /// runtime+0x6A = (runtime+0x6A | set) & !clear: the MOSFET test
    /// commands 0x1510-0x1515 ([`FET_COMMANDS`]).
    RuntimeFlags { set: u8, clear: u8 },
    /// 0x151A: [`FET_COMMANDS`]' bits, and runtime+0x90
    /// (`shutdown_command_state`) = 1 on enter, 0 on exit (C 0x08012878).
    MaintenanceMode { set: u8, clear: u8, enter: bool },
    /// "System Power Off" (0x1517): set request_flags bit0 and
    /// shutdown_command_state = 2 (C 0x08012786). No reset.
    PowerOff,
    /// Set the RTC (0x1500): new time in chip BCD order.
    SetClock { time: [u8; 7] },
    /// History timed recording (0x1504): store the schedule; `active` sets
    /// (Some(true)) or clears runtime+0x6A bit4, None leaves it (C stores
    /// the schedule even when it answers exception 03).
    SetHistorySchedule { start: [u8; 7], end: [u8; 7], interval: u16, active: Option<bool> },
    /// Aerosol contact level over the bus (0x151C), for config+0xDC bit1
    /// ("LCD display") setups: runtime+0xDD bit7 = updated, bit6 = level.
    /// 0x55AA = level 0, 0xAA55 = level 1. See `crate::protection::aerosol`.
    AerosolBusLevel { level: bool },
    /// New config bytes (FC10 0x1300, FC0F 0x1400): into RAM, then the
    /// flash page if `save`, then apply_config_changes, as C 0x0801235A /
    /// 0x080121D0.
    Config { cfg: [u8; CONFIG_BYTES], save: bool },
    /// New calibration/identity page (FC10 0x1700, 0x150E, 0x150F): into
    /// RAM and flash (C 0x0800A634).
    Secondary { block: [u8; SECONDARY_BYTES] },
    /// 0x150D with cfg+0xD9 bit5 (C 0x0800A714): the calibration page with
    /// the new current offset saved, rt+0x65 bit5 cleared, the config page
    /// saved.
    ZeroCurrent { block: [u8; SECONDARY_BYTES] },
    /// "Running Data Clear" (0x1516): zero total discharge capacity and
    /// cycle count, save EEPROM (C 0x080127BC).
    CapacityCycleReset,
    /// "System Reset" (0x1518): save remaining capacity to EEPROM, then
    /// reset once the reply is out (C 0x08012800 sets port ctx+0x100;
    /// 0x08013650 issues SYSRESETREQ after 100 ticks).
    SaveCapacityAndReset,
    /// 0x1519 (UpdateBMS "Online Upgrade"): like 0x1518, and the bootloader
    /// marker page 0x0803D000 is erased before the reset, so the bootloader
    /// waits for a download (C 0x08012838 -> page erase 0x0800C3F4;
    /// `crate::platform::boot`).
    SaveCycleCountAndReset,
    /// "Parameter Reset" (0x151B = 0x55AA, C 0x080128FE -> 0x08014614):
    /// these factory defaults into RAM and flash, the capacity record to
    /// its defaults, SOC from the cell voltage (rt+0xDC bit3), apply.
    FactoryReset { cfg: [u8; CONFIG_BYTES] },
    /// Buzzer beep test (0x151D): sets runtime+0xDE bit3 (one-shot).
    /// process_alarm_buzzer clears the bit and triggers a single beep cycle.
    /// Used to verify RS485 connectivity without changing BMS state.
    BuzzerBeep,
}

/// Process a parsed Modbus request and write the response into `out`.
/// Returns (bytes_written, action). The caller must execute the action
/// after transmitting the response (e.g., system reset must happen after
/// the response is on the wire).
pub fn handle_request(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    match req.function_code {
        fc::READ_COILS => (handle_read_coils(req, state, out), WriteAction::None),
        fc::READ_INPUT_REGISTERS => (handle_read_input_registers(req, state, out), WriteAction::None),
        fc::WRITE_COILS => handle_write_coils(req, state, out),
        fc::WRITE_REGISTERS => handle_write_registers(req, state, out),
        _ => (build_error_response(req.slave_addr, req.function_code, ILLEGAL_FUNCTION, out), WriteAction::None),
    }
}

/// The port a request came in on ([`serve`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    /// RS485 #1 (UART4, the PC port) and RS485 #2 (USART2, the display
    /// bus): every request, as C.
    Wired,
    /// The BLE module (USART3): reads only ([`refuse_on_port`]).
    Ble,
}

/// One request on `port`: the port filter ([`refuse_on_port`]), the
/// handler, then the safe-mode filter ([`refuse_in_safe_mode`]). The port
/// filter comes first: some writes act inside the handler (the bootloader
/// update channel takes its unlock and chunks there).
pub fn serve(req: &ModbusRequest, port: Port, safe_mode: bool, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    if let Some(n) = refuse_on_port(req, port, out) {
        return (n, WriteAction::None);
    }
    let reply = handle_request(req, state, out);
    refuse_in_safe_mode(req, safe_mode, reply, out)
}

/// BLE is read-only: FC01 and FC04 are answered as on the wired ports;
/// every other function code is exception 01 and nothing is done. The
/// module has no PIN or pairing (`comms::ble`), so anyone in radio range
/// would otherwise reach everything the PC port does: config and
/// calibration writes, factory reset, the MOSFET tests, power off, reset,
/// the bootloader entry 0x1519 and update channel 0xB000, the OpenSeplos
/// settings (bank mode, UART4 baud). The phone app's monitoring (FC04
/// 0x1000 / 0x1100, FC01 0x1200) is unchanged.
///
/// Deliberate difference: C serves BLE with the same dispatcher as its
/// RS485 ports (0x0800A004 on the BLE port context, after the AT sequence
/// 0x080093AC), every write included.
pub fn refuse_on_port(req: &ModbusRequest, port: Port, out: &mut [u8]) -> Option<usize> {
    let read = matches!(req.function_code, fc::READ_COILS | fc::READ_INPUT_REGISTERS);
    if port == Port::Ble && !read {
        Some(build_error_response(req.slave_addr, req.function_code, ILLEGAL_FUNCTION, out))
    } else {
        None
    }
}

/// Safe mode (`platform::boot`): the config pages are never loaded, so RAM
/// holds a zeroed config and the default calibration page. A config or
/// calibration write would save those to flash (BMS-Studio reading the
/// zeros and writing them back), so they are refused with exception 04 and
/// nothing is written. Reads, the log, 0x1518/0x1519 and the bootloader
/// channel (which refuses on its own) are unchanged. Not in C (no safe
/// mode there).
pub fn refuse_in_safe_mode(req: &ModbusRequest, safe_mode: bool, reply: (usize, WriteAction), out: &mut [u8]) -> (usize, WriteAction) {
    let writes_flash = matches!(
        reply.1,
        WriteAction::Config { .. } | WriteAction::Secondary { .. } | WriteAction::ZeroCurrent { .. } | WriteAction::FactoryReset { .. }
    );
    if safe_mode && writes_flash {
        (build_error_response(req.slave_addr, req.function_code, SLAVE_FAILURE, out), WriteAction::None)
    } else {
        reply
    }
}

/// FC04 — Read Input Registers
fn handle_read_input_registers(
    req: &ModbusRequest,
    state: &ModbusState,
    out: &mut [u8],
) -> usize {
    // OpenSeplos settings and status (not in C: exception 2 there).
    if (group::OPENSEPLOS..map::openseplos::LEARNED_END).contains(&req.register_addr) {
        let mut data = [0u8; 256];
        return match openseplos::read(req.register_addr, req.register_count, &mut data) {
            Ok(n) => build_read_response(req.slave_addr, req.function_code, &data[..n], out),
            Err(code) => build_error_response(req.slave_addr, req.function_code, code, out),
        };
    }
    // The bootloader update channel (not in C: exception 2 there).
    if crate::platform::bl_update::reg::ours(req.register_addr) {
        let mut data = [0u8; 250];
        return match crate::platform::bl_update::read(req.register_addr, req.register_count, state.runtime, state.config, &mut data) {
            Ok(n) => build_read_response(req.slave_addr, req.function_code, &data[..n], out),
            Err(code) => build_error_response(req.slave_addr, req.function_code, code, out),
        };
    }
    // The firmware log and crash record (not in C: exception 2 there).
    if req.register_addr >= group::LOG {
        let mut data = [0u8; 200];
        return match crate::platform::debug_log::read_registers(req.register_addr, req.register_count, &mut data) {
            Some(n) => build_read_response(req.slave_addr, req.function_code, &data[..n], out),
            None => build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out),
        };
    }
    let group_addr = group_of(req.register_addr);
    let start = offset_in_group(req.register_addr);
    let count = req.register_count as usize;
    if count == 0 {
        return build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out);
    }
    let mut data = [0u8; 256];
    let read = match registers::group(group_addr) {
        Some(g) => read_table_group(g, group_addr, start, count, state, &mut data),
        None => read_built_group(group_addr, start, count, req.slave_addr, state, &mut data),
    };
    match read {
        Ok(n) => build_read_response(req.slave_addr, req.function_code, &data[..n], out),
        Err(code) => build_error_response(req.slave_addr, req.function_code, code, out),
    }
}

/// A group in the register table (`registers`): `count` registers from
/// `start` into `data`, their byte count; or the exception code.
fn read_table_group(
    g: &registers::Group,
    group_addr: u16,
    start: usize,
    count: usize,
    state: &ModbusState,
    data: &mut [u8; 256],
) -> Result<usize, u8> {
    let src = registers::source_bytes(g.source, state.runtime, state.config);
    let n = registers::read_group(g, src, start, count, data).ok_or(ILLEGAL_DATA_ADDRESS)?;
    if group_addr == group::CONFIG {
        // C refreshes cfg 0xB2/0xB4 from the capacity record (boot,
        // 0x0800A8A6; every read, 0x08012022), so 0x1359/0x135A show the
        // live full and remaining capacity (Ah×100), not flash.
        let live = [
            (map::live_config::FULL_CAPACITY, { state.runtime.full_capacity_ah100 }),
            (map::live_config::REMAINING_CAPACITY, { state.runtime.remaining_capacity_ah100 }),
        ];
        for (reg, value) in live {
            if (start..start + count).contains(&reg) {
                let at = (reg - start) * 2;
                data[at..at + 2].copy_from_slice(&value.to_be_bytes());
            }
        }
    }
    Ok(n)
}

/// A group built here: the whole block, then the requested range into
/// `data`, its byte count; or the exception code.
fn read_built_group(
    group_addr: u16,
    start: usize,
    count: usize,
    slave_addr: u8,
    state: &ModbusState,
    data: &mut [u8; 256],
) -> Result<usize, u8> {
    use crate::comms::modbus::system;
    let mut full = [0u8; 256];
    let (full_bytes, group_words) = match group_addr {
        group::IDENTITY => {
            // Product identity (manufacturer/model/serial ASCII). C sends it
            // via modbus_read_registers_le, i.e. raw memory byte order, from
            // RAM 0x20003264 = secondary config + 0x28 (0x08011F8A..0x08012086).
            let id = secondary::identity(state.secondary);
            full[..id.len()].copy_from_slice(id);
            (id.len(), IDENTITY_WORDS)
        }
        group::COMMANDS => {
            // Board time, `[year LE, month, day, hour, min, sec, sec]` from
            // the RTC cache (C 0x0801203A -> 0x08012A44).
            if !rtc_enabled(state) {
                return Err(ILLEGAL_FUNCTION);
            }
            let t = crate::storage::rtc::to_modbus(&crate::storage::rtc::TIME.load());
            full[..8].copy_from_slice(&t);
            (8, 4)
        }
        // The system snapshot and the SOC state (`system`, C 0x08012002,
        // 0x08012012, 0x080120CC -> 0x08011EB8).
        group::SYSTEM | group::EXTREMES => {
            let snap = system::snapshot(state.runtime, state.config);
            let (at, words) = if group_addr == group::SYSTEM {
                (0, system::SYSTEM_WORDS)
            } else {
                (system::EXTREMES_OFFSET, system::EXTREMES_WORDS)
            };
            (system::words_be(&snap[at..at + 2 * words], &mut full), words)
        }
        group::SOC_STATE => (system::words_be(&system::soc_state(state.runtime), &mut full), system::SOC_WORDS),
        group::PROTOCOL => {
            // The active protocol (Victron for index 5, Pylon for any other),
            // or the LCD's queried entry (`pcs`, C V1.5D 0x080127A4).
            let blk = pcs::read_block(slave_addr, state.config.protocol_index);
            full[..blk.len()].copy_from_slice(&blk);
            (blk.len(), PCS_INFO_WORDS)
        }
        _ => return Err(ILLEGAL_DATA_ADDRESS),
    };
    if start + count > group_words || (start + count) * 2 > full_bytes {
        return Err(ILLEGAL_DATA_ADDRESS);
    }
    data[..count * 2].copy_from_slice(&full[start * 2..(start + count) * 2]);
    Ok(count * 2)
}

/// FC01 — Read Coils
fn handle_read_coils(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> usize {
    let group_addr = group_of(req.register_addr);
    let bit_offset = offset_in_group(req.register_addr);
    let bit_count = req.register_count as usize;

    let rt = crate::shared::bytes(state.runtime);
    let snap;
    let (src, max_bits): (&[u8], usize) = match group_addr {
        // The status bits: runtime+0x58..0x69 (`status_bits`), 144 coils.
        group::STATUS_BITS => (&rt[rt::CELL_LOW_MAP..rt::FAILURE + 1], (rt::FAILURE + 1 - rt::CELL_LOW_MAP) * 8),
        // The config switch bytes cfg+0xD4..0xDD, 80 coils.
        group::SWITCHES => (
            &crate::shared::bytes(state.config)[cfg::VOLTAGE_SWITCHES..cfg::FAILURE_SWITCHES + 1],
            (cfg::FAILURE_SWITCHES + 1 - cfg::VOLTAGE_SWITCHES) * 8,
        ),
        // The status bytes in the system snapshot (`system`, C 0x08011E5A).
        group::SYSTEM_STATUS => {
            snap = crate::comms::modbus::system::snapshot(state.runtime, state.config);
            (&snap[crate::comms::modbus::system::STATUS_OFFSET..], crate::comms::modbus::system::STATUS_COILS)
        }
        _ => {
            return build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out);
        }
    };

    // Count 0: exception 02, as C's bit reader (0x08011D80; emulator
    // 2026-12-06, V1.43l and V1.5D) and as FC04.
    if bit_count == 0 || bit_offset + bit_count > max_bits {
        return build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out);
    }

    // Pack coil bits into response bytes
    let response_bytes = (bit_count + 7) / 8;
    let mut coil_buf = [0u8; 32];

    for i in 0..bit_count {
        let src_bit = bit_offset + i;
        let src_byte_idx = src_bit / 8;
        let src_bit_idx = src_bit % 8;

        if src[src_byte_idx] & (1 << src_bit_idx) != 0 {
            let dst_byte_idx = i / 8;
            let dst_bit_idx = i % 8;
            coil_buf[dst_byte_idx] |= 1 << dst_bit_idx;
        }
    }

    build_read_response(
        req.slave_addr,
        req.function_code,
        &coil_buf[..response_bytes],
        out,
    )
}

/// FC10 — Write Multiple Registers
fn handle_write_registers(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    match group_of(req.register_addr) {
        group::CONFIG => handle_config_write(req, state, out),
        group::COMMANDS if req.register_addr == command::CLOCK => handle_set_clock(req, state, out),
        group::COMMANDS if req.register_addr == command::HISTORY_SCHEDULE => handle_history_schedule(req, state, out),
        group::COMMANDS => handle_command_registers(req, state, out),
        group::IDENTITY => handle_identity_write(req, state, out),
        group::PROTOCOL => handle_protocol_write(req, state, out),
        group::OPENSEPLOS => match openseplos::write(req.register_addr, req.register_count, req.data) {
            Ok(w) => cmd_ok(req, out, WriteAction::OpenSeplos(w)),
            Err(code) => (build_error_response(req.slave_addr, req.function_code, code, out), WriteAction::None),
        },
        // The bootloader update channel: carried out here, before the reply
        // (a chunk into RAM; a commit only queues the write for its task).
        _ if crate::platform::bl_update::reg::ours(req.register_addr) => {
            match crate::platform::bl_update::write(req.register_addr, req.register_count, req.data, state.runtime, state.config) {
                Ok(()) => cmd_ok(req, out, WriteAction::None),
                Err(code) => (build_error_response(req.slave_addr, req.function_code, code, out), WriteAction::None),
            }
        }
        _ => (build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out), WriteAction::None),
    }
}

/// The RAM config with the live capacities (`cfgw::live_config_bytes`).
fn live_config(state: &ModbusState) -> [u8; CONFIG_BYTES] {
    cfgw::live_config_bytes(state.config, state.runtime)
}


/// FC10 0x1300 (C 0x0801235A): exception 06 while rt+0xDC bit3 is set;
/// else the words, saved unless it is a single register, applied.
/// Deliberate difference (IMPROVEMENTS.md 18): a bad range answers exception
/// 02 and changes nothing; C still clamps, saves and applies.
fn handle_config_write(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    if state.runtime.task_flags & crate::config::status_bits::task::RELOAD_SOC != 0 {
        return (build_error_response(req.slave_addr, req.function_code, SLAVE_BUSY, out), WriteAction::None);
    }
    let old = live_config(state);
    let (cfg, ok) = cfgw::write_config_registers(&old, req.register_addr, req.register_count, req.data);
    if !ok {
        return rejected_or(req, out, ok, WriteAction::None);
    }
    checked(req, out, state, &old, &cfg, WriteAction::Config { cfg, save: req.register_count != 1 })
}

/// A write C answers with exception 02 changes nothing here (C still
/// saves and applies it: IMPROVEMENTS.md 18).
fn rejected_or(req: &ModbusRequest, out: &mut [u8], ok: bool, action: WriteAction) -> (usize, WriteAction) {
    if ok {
        cmd_ok(req, out, action)
    } else {
        (build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out), WriteAction::None)
    }
}

/// A config write whose result `new` breaks a rule `old` keeps
/// (`config::write::check`: the protections and their order, the cell
/// count against the AFE): exception 03, nothing changed. C takes every
/// value (IMPROVEMENTS.md 28). On the RS485 ports C's rule for 03 holds:
/// no reply at all (`task::silenced`).
fn checked(req: &ModbusRequest, out: &mut [u8], state: &ModbusState, old: &[u8; CONFIG_BYTES], new: &[u8; CONFIG_BYTES], action: WriteAction) -> (usize, WriteAction) {
    match cfgw::check(old, new, &{ state.runtime.raw_cell_voltages }) {
        Ok(()) => cmd_ok(req, out, action),
        Err(_rule) => {
            #[cfg(feature = "hal")]
            defmt::warn!("Config write {=u16:04X} n={} refused: {}", req.register_addr, req.register_count, _rule);
            cmd_err_val(req, out)
        }
    }
}

/// FC10 0x1700 (C 0x0801299A): identity words (raw byte order) into the
/// calibration page +0x28 and saved. Deliberate difference: after
/// exception 02 nothing is saved (C saves the page anyway).
fn handle_identity_write(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    let mut block = *state.secondary;
    let ok = cfgw::write_words_le(
        &mut block[IDENTITY_OFFSET..IDENTITY_OFFSET + IDENTITY_WORDS * 2],
        IDENTITY_WORDS,
        req.register_addr as u8,
        req.register_count,
        req.data,
    );
    rejected_or(req, out, ok, WriteAction::Secondary { block: secondary::with_checksum(&block) })
}

/// FC10 0x1800 / 0x1823, one register only, else exception 3 (C V1.5D
/// 0x080130C4, V1.43l 0x080129B0; `crate::comms::modbus::pcs`):
/// - 0x1800 = n: cfg+0xD0 = n, config page saved (0x08014E10), applied;
///   from the LCD port also the protocol-list query flag (see `pcs::select`).
/// - 0x1823 = n: the LCD's protocol-list query (from the LCD port only).
fn handle_protocol_write(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    let value = match get_write_value(req) {
        Some(v) if req.register_count == 1 => v,
        _ => return cmd_err_val(req, out),
    };
    let from_lcd = req.slave_addr == crate::comms::modbus::DISPLAY_BUS_ADDR;
    match req.register_addr {
        protocol::SELECT => {
            // Only cfg+0xD0 changes: no rule of `cfgw::check` reads it.
            let mut cfg = live_config(state);
            cfg[cfg::PROTOCOL_INDEX..cfg::PROTOCOL_INDEX + 2].copy_from_slice(&value.to_le_bytes());
            pcs::select(state.config.protocol_index, value, from_lcd);
            cmd_ok(req, out, WriteAction::Config { cfg, save: true })
        }
        protocol::LCD_QUERY => {
            if from_lcd {
                pcs::query(value);
            }
            cmd_ok(req, out, WriteAction::None)
        }
        _ => cmd_err_val(req, out),
    }
}

/// cfg+0xDA bit4 "History data recording": C rejects 0x1500 (RTC time)
/// reads and writes with exception 01 when it is clear (0x08012426,
/// 0x08011FB2).
fn rtc_enabled(state: &ModbusState) -> bool {
    state.config.function_switches & crate::config::switches::function::HISTORY != 0
}

/// FC10 0x1500 n=4 "Set / Synchronize Time": `[year LE, month, day, hour,
/// min, sec, 0xFF]` (C 0x08012426 -> 0x08012A92 -> rtc_write_time).
fn handle_set_clock(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    if !rtc_enabled(state) {
        return (build_error_response(req.slave_addr, req.function_code, ILLEGAL_FUNCTION, out), WriteAction::None);
    }
    if req.register_count != 4 || req.data.len() < 8 {
        return cmd_err_val(req, out);
    }
    let mut d = [0u8; 8];
    d.copy_from_slice(&req.data[..8]);
    cmd_ok(req, out, WriteAction::SetClock { time: crate::storage::rtc::from_modbus(&d) })
}

/// FC10 0x1504 n=9: history timed recording, start / end time and interval
/// (s) (C 0x0801245A, `crate::storage::history`).
fn handle_history_schedule(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    if !rtc_enabled(state) {
        return (build_error_response(req.slave_addr, req.function_code, ILLEGAL_FUNCTION, out), WriteAction::None);
    }
    let Some((start, end, interval)) =
        crate::storage::history::parse_schedule(offset_in_group(req.register_addr) as u16, req.register_count, req.data)
    else {
        return cmd_err_addr(req, out);
    };
    match crate::storage::history::schedule_verdict(&start, &end, interval) {
        Ok(active) => cmd_ok(req, out, WriteAction::SetHistorySchedule { start, end, interval, active: Some(active) }),
        Err(()) => (
            build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_VALUE, out),
            WriteAction::SetHistorySchedule { start, end, interval, active: None },
        ),
    }
}

/// Extract a big-endian u16 value from the FC10 data payload at register offset.
fn get_write_value(req: &ModbusRequest) -> Option<u16> {
    if req.data.len() >= 2 {
        Some((req.data[0] as u16) << 8 | req.data[1] as u16)
    } else {
        None
    }
}

/// Build a successful write response for a command register, paired with an action.
#[inline(never)]
fn cmd_ok(req: &ModbusRequest, out: &mut [u8], action: WriteAction) -> (usize, WriteAction) {
    (build_write_response(req.slave_addr, req.function_code, req.register_addr, req.register_count, out), action)
}

/// Build an ILLEGAL_DATA_VALUE error for a command register.
#[inline(never)]
fn cmd_err_val(req: &ModbusRequest, out: &mut [u8]) -> (usize, WriteAction) {
    (build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_VALUE, out), WriteAction::None)
}

/// Build an ILLEGAL_DATA_ADDRESS error for a command register.
#[inline(never)]
fn cmd_err_addr(req: &ModbusRequest, out: &mut [u8]) -> (usize, WriteAction) {
    (build_error_response(req.slave_addr, req.function_code, ILLEGAL_DATA_ADDRESS, out), WriteAction::None)
}

/// The MOSFET test commands: register, then the runtime+0x6A bits (set,
/// clear) for 0x55AA and for 0xAA55, as C V1.43l (0x08012572..0x08012784,
/// 0x08012878). BMS-Studio's buttons in the comments; each sends the value
/// named, the other value undoes it.
const FET_COMMANDS: [(u16, (u8, u8), (u8, u8)); 7] = {
    use crate::config::status_bits::request::*;
    const ALL_OFF: u8 = DISCHARGE_FETS_OFF | CHARGE_FETS_OFF | LIMITER_OFF;
    [
        // 0x55AA "Discharging FETs Off", 0xAA55 "Discharging FETs On".
        (command::DISCHARGE_FETS, (DISCHARGE_FETS_OFF, 0), (0, DISCHARGE_FETS_OFF)),
        // 0x55AA "Charging FETs Off".
        (command::CHARGE_FETS_OFF, (CHARGE_FETS_OFF, CHARGE_FETS_ON), (0, CHARGE_FETS_OFF | CHARGE_FETS_ON)),
        // 0x55AA "Current Limit FETs Off".
        (command::LIMITER_FETS_OFF, (LIMITER_OFF, 0), (0, LIMITER_OFF)),
        // 0xAA55 "Precharging FETs On" (hidden in BMS-Studio).
        (command::PRECHARGE_FETS_ON, (0, PRECHARGE_ON), (PRECHARGE_ON, 0)),
        // 0xAA55 "Heater FETs On".
        (command::HEATER_FETS_ON, (0, HEATER_ON), (HEATER_ON, 0)),
        // 0xAA55 "Charging FETs On".
        (command::CHARGE_FETS_ON, (0, CHARGE_FETS_ON | CHARGE_FETS_OFF), (CHARGE_FETS_ON, CHARGE_FETS_OFF)),
        // Not in BMS-Studio: the three "off" tests at once; also
        // runtime+0x90 = 1 / 0 (`WriteAction::MaintenanceMode`).
        (command::MAINTENANCE, (ALL_OFF, 0), (0, ALL_OFF)),
    ]
};

/// FC10 0x150D-0x151D: calibrations and commands (C V1.43l
/// 0x08012512..0x08012994). Each takes exactly one register, else
/// exception 02; a value it does not take: exception 03. The reply goes out
/// before the [`WriteAction`] is carried out.
fn handle_command_registers(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    use command::*;
    let reg = req.register_addr;
    if (ZERO_CURRENT..=BUZZER).contains(&reg) && req.register_count != 1 {
        return cmd_err_addr(req, out);
    }
    let Some(value) = get_write_value(req) else {
        return cmd_err_val(req, out);
    };
    match reg {
        ZERO_CURRENT | CURRENT_GAIN | CELL_VOLTAGE => handle_calibration(reg, value, req, state, out),
        DISCHARGE_FETS..=CHARGE_FETS_ON | MAINTENANCE => handle_fet_test(reg, value, req, out),
        RUNNING_DATA_CLEAR => on_enable(value, req, out, || WriteAction::CapacityCycleReset),
        // No reset (C 0x08012786).
        POWER_OFF => on_enable(value, req, out, || WriteAction::PowerOff),
        // Capacities saved, then the reset (C 0x08012800).
        SYSTEM_RESET => on_enable(value, req, out, || WriteAction::SaveCapacityAndReset),
        // The bootloader marker erased, saved, reset (C 0x08012838).
        ONLINE_UPGRADE => match value {
            ENABLE => cmd_ok(req, out, WriteAction::SaveCycleCountAndReset),
            // Emulator tests of src/platform/crash.rs only (`--features crash-test`).
            #[cfg(all(feature = "crash-test", feature = "hal"))]
            0xDEA0 => panic!("crash-test: panic on request"),
            #[cfg(all(feature = "crash-test", feature = "hal"))]
            0xDEA1 => cortex_m::asm::udf(),
            #[cfg(all(feature = "crash-test", feature = "hal"))]
            0xDEA2 => loop {
                cortex_m::asm::nop(); // hang with interrupts on: the watchdog
            },
            _ => cmd_err_val(req, out),
        },
        // C 0x080128DE.
        // C 0x080128DE; C's defaults pass `cfgw::check`, but a pack whose
        // cell count is not 16 keeps its config (`checked`).
        PARAMETER_RESET if value == ENABLE => {
            let old = live_config(state);
            let cfg = cfgw::factory_reset(&old);
            checked(req, out, state, &old, &cfg, WriteAction::FactoryReset { cfg })
        }
        PARAMETER_RESET => cmd_err_val(req, out),
        // The aerosol contact level from the bus (`protection::aerosol`, C
        // tail of 0x0800D0E0): runtime+0xDD bit7 = updated, bit6 = level.
        AEROSOL_LEVEL => match value {
            ENABLE => cmd_ok(req, out, WriteAction::AerosolBusLevel { level: false }),
            DISABLE => cmd_ok(req, out, WriteAction::AerosolBusLevel { level: true }),
            _ => cmd_err_val(req, out),
        },
        // One buzzer beep (rt+0xDE bit3) on DISABLE; every other value is
        // accepted with a normal echo and does nothing, as C V1.5D
        // 0x0801307A (no exception: the LCD on RS485-2 may write it).
        BUZZER => match value {
            DISABLE => cmd_ok(req, out, WriteAction::BuzzerBeep),
            _ => cmd_ok(req, out, WriteAction::None),
        },
        _ => cmd_err_addr(req, out),
    }
}

/// The calibrations, into the calibration page:
/// - zero current (C 0x0800A714): only near 0 A; stores the raw reading as
///   the offset when cfg+0xD9 bit5 is set, else just answers;
/// - current gain (C 0x0800A6C4): the real current in 10 mA, during a
///   60..140 A discharge;
/// - cell voltage (C 0x0800A774): the real cell voltage in mV, every cell
///   within 50 mV of it.
///
/// Deliberate difference: each bounded (`secondary::bounds`: zero at most
/// 2 A, current gain 10 % a round and 0.5-2x C's default, cell gains
/// +-10 %); out of bounds, exception 03 and nothing saved.
fn handle_calibration(reg: u16, value: u16, req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    let current = state.runtime.filtered_current_10ma;
    let block = match reg {
        command::ZERO_CURRENT => {
            if !secondary::zero_current_allowed(current) {
                return cmd_err_val(req, out);
            }
            if state.config.lock_switches & crate::config::switches::lock::ZERO_CALIBRATED == 0 {
                return cmd_ok(req, out, WriteAction::None);
            }
            return match secondary::zero_current(state.secondary, state.runtime.current_raw) {
                Some(block) => cmd_ok(req, out, WriteAction::ZeroCurrent { block }),
                None => cmd_err_val(req, out),
            };
        }
        command::CURRENT_GAIN => secondary::calibrate_current_gain(state.secondary, value as i16, current),
        _ => {
            let cells = { state.runtime.cell_voltages };
            let n = ({ state.config.cells_in_series } as usize).min(cells.len());
            secondary::calibrate_cells(state.secondary, value, &cells[..n])
        }
    };
    match block {
        Some(block) => cmd_ok(req, out, WriteAction::Secondary { block }),
        None => cmd_err_val(req, out),
    }
}

/// The MOSFET tests (C 0x08012572..0x08012784, 0x08012878): ENABLE applies
/// the test, DISABLE undoes it ([`FET_COMMANDS`]); MAINTENANCE also sets
/// runtime+0x90.
fn handle_fet_test(reg: u16, value: u16, req: &ModbusRequest, out: &mut [u8]) -> (usize, WriteAction) {
    let (_, on_enable, on_disable) = FET_COMMANDS.iter().find(|c| c.0 == reg).copied().unwrap();
    let ((set, clear), enter) = match value {
        command::ENABLE => (on_enable, true),
        command::DISABLE => (on_disable, false),
        _ => return cmd_err_val(req, out),
    };
    let action = if reg == command::MAINTENANCE {
        WriteAction::MaintenanceMode { set, clear, enter }
    } else {
        WriteAction::RuntimeFlags { set, clear }
    };
    cmd_ok(req, out, action)
}

/// A command that takes ENABLE (0x55AA) only; any other value: exception 03.
fn on_enable(value: u16, req: &ModbusRequest, out: &mut [u8], action: impl FnOnce() -> WriteAction) -> (usize, WriteAction) {
    if value == command::ENABLE {
        cmd_ok(req, out, action())
    } else {
        cmd_err_val(req, out)
    }
}

/// FC0F 0x1400: the switch bits cfg+0xD4..0xDD (C 0x080121D0). One coil:
/// RAM only; more: cfg+0xD9 bit5 kept, saved. Exception 02 for a bad
/// range, nothing changed (C applies the config, and saves it for n > 1).
fn handle_write_coils(req: &ModbusRequest, state: &ModbusState, out: &mut [u8]) -> (usize, WriteAction) {
    if group_of(req.register_addr) != group::SWITCHES {
        return cmd_err_addr(req, out);
    }
    let old = live_config(state);
    let (cfg, ok) = cfgw::write_config_coils(&old, req.register_addr, req.register_count, req.data);
    if !ok {
        return rejected_or(req, out, ok, WriteAction::None);
    }
    checked(req, out, state, &old, &cfg, WriteAction::Config { cfg, save: req.register_count != 1 })
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::switches;

    fn zeroed_runtime() -> BmsRuntimeState {
        crate::shared::zeroed()
    }

    fn zeroed_config() -> BmsConfig {
        crate::shared::zeroed()
    }

    static TEST_SECONDARY: [u8; SECONDARY_BYTES] = secondary::SECONDARY_DEFAULTS;

    #[test]
    fn test_fc04_1700_identity_block() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);
        // Exactly what the Seplos PC tool sends first: 01 04 1700 0033
        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x04,
            register_addr: 0x1700,
            register_count: 0x33,
            data: &[],
        };
        let mut out = [0u8; 256];
        let n = handle_read_input_registers(&req, &state, &mut out);
        assert_eq!(n, 3 + 0x66 + 2);
        assert_eq!(&out[..3], &[0x01, 0x04, 0x66]);
        assert_eq!(&out[3..23], b"XZH-ElecTech Co.,Ltd");
        // Partial read and out-of-range read
        let req2 = ModbusRequest { register_addr: 0x1732, register_count: 2, ..req };
        assert_eq!(handle_read_input_registers(&req2, &state, &mut out), 5); // exception
    }

    #[test]
    fn test_fc04_1800_pcs_info_c_format() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);
        // BMS-Studio "Acquire PCS-Control-Info": 00 04 1800 0023
        let req = ModbusRequest {
            slave_addr: 0,
            function_code: 0x04,
            register_addr: 0x1800,
            register_count: 0x23,
            data: &[],
        };
        let mut out = [0u8; 256];
        let n = handle_read_input_registers(&req, &state, &mut out);
        // Reply of C V1.43l in the emulator (CRC stripped)
        let c = concat!(
            "000446", "000001f4",
            "53554e2d332e364b2d5347303350312d45550000000000000000000000000000",
            "50796c6f6e2043414e2050726f746f636f6c0000000000000000000000000000",
            "3230",
        );
        let c: Vec<u8> = (0..c.len()).step_by(2).map(|i| u8::from_str_radix(&c[i..i + 2], 16).unwrap()).collect();
        // The same length, header, protocol number and bit rate; OpenSeplos's
        // model, name and version ("Pylon inverters", "Pylon CAN 1.2", "12")
        // in C's fields (`pcs`, IMPROVEMENTS.md 25).
        assert_eq!((n - 2, &out[..7]), (c.len(), &c[..7]));
        let mut want = c.clone();
        want[7..0x47].fill(0);
        want[7..7 + 15].copy_from_slice(b"Pylon inverters");
        want[0x27..0x27 + 13].copy_from_slice(b"Pylon CAN 1.2");
        want[0x47..0x49].copy_from_slice(b"12");
        assert_eq!(&out[..n - 2], &want[..]);
        // C rejects 0x1823 (offset 0x23 + 0x24 words runs past the block)
        let req2 = ModbusRequest { register_addr: 0x1823, register_count: 0x24, ..req };
        assert_eq!(handle_read_input_registers(&req2, &state, &mut out), 5);
    }

    /// Protocol index 5 reports OpenSeplos's Victron protocol in C's block
    /// format (C: its table entry 5, "MultiPlus-II 48/3000/35" / "Victron
    /// Can Protocol" v10; `pcs`).
    #[test]
    fn test_fc04_1800_pcs_info_victron() {
        let cfg = { let mut c = factory(); c.protocol_index = 5; c };
        let rt = zeroed_runtime();
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let n = handle_request(&req(0x04, 0x1800, 0x23, &[]), &state, &mut out).0;
        assert_eq!(n, 5 + 0x46);
        let d = &out[3..3 + 0x46];
        assert_eq!(&d[..4], &[5, 0, 0x01, 0xF4]);
        assert_eq!(&d[4..14], b"Victron GX");
        assert_eq!(&d[0x24..0x34], b"Victron CAN 3.85");
        assert!(d[14..0x24].iter().chain(&d[0x34..0x46]).all(|&b| b == 0));
    }

    /// C V1.43l in the emulator (EEPROM 7680/10240, counter 42, rated 200 Ah):
    /// 0x1007 "Cycle" = 2 (C: 1.25 x 2.1 = 2; OpenSeplos's equivalent full
    /// cycles 2.1 = 2 too), SOH 1000, 0x1359/0x135A = 10240/7680.
    #[test]
    fn test_cycles_and_live_capacity_like_c() {
        let cycles = crate::soc::soh::equivalent_cycles(42, 20000);
        assert_eq!((cycles, crate::soc::soh::cycle_model(cycles)), (2, 1000));

        let mut rt = zeroed_runtime();
        rt.full_capacity_ah100 = 10240;
        rt.remaining_capacity_ah100 = 7680;
        let mut cfg = zeroed_config();
        cfg.rated_capacity_ah100 = 20000;
        let state = make_state(&rt, &cfg);
        let req = ModbusRequest { slave_addr: 0, function_code: 0x04, register_addr: 0x1358, register_count: 3, data: &[] };
        let mut out = [0u8; 256];
        let n = handle_read_input_registers(&req, &state, &mut out);
        assert_eq!(&out[3..n - 2], &[0x4E, 0x20, 0x28, 0x00, 0x1E, 0x00]);
    }

    #[test]
    fn test_fc01_1400_does_not_read_past_config() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);
        let req = ModbusRequest { slave_addr: 0, function_code: 0x01, register_addr: 0x1400, register_count: 0x50, data: &[] };
        let mut out = [0u8; 64];
        let n = handle_read_coils(&req, &state, &mut out);
        assert_eq!(n, 3 + 10 + 2);
        assert_eq!(out[3 + 9], 0, "byte past BmsConfig must read 0 like the C firmware");
    }

    fn make_state<'a>(runtime: &'a BmsRuntimeState, config: &'a BmsConfig) -> ModbusState<'a> {
        ModbusState { runtime, config, secondary: &TEST_SECONDARY }
    }

    /// FC10 0xA000 answers like any FC10 and returns the settings; FC04
    /// 0xA000 reads the settings in force; a value out of bounds is
    /// exception 03 (which the RS485 ports then do not send, as C).
    #[test]
    fn test_openseplos_settings_write_and_read() {
        let _l = crate::shared::test_statics(); // the settings in force
        let (rt, cfg) = (zeroed_runtime(), zeroed_config());
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let w = ModbusRequest { slave_addr: 0, function_code: 0x10, register_addr: 0xA000, register_count: 1, data: &[0, 20] };
        let (n, action) = handle_request(&w, &state, &mut out);
        assert_eq!((n, out[1], &out[2..6]), (8, 0x10, &[0xA0, 0x00, 0x00, 0x01][..]));
        assert_eq!(action, WriteAction::OpenSeplos(openseplos::Write::Settings(crate::storage::settings::Settings { full_charge_request_days: 20 })));
        let r = ModbusRequest { slave_addr: 0, function_code: 0x04, register_addr: 0xA000, register_count: 1, data: &[] };
        let (n, _) = handle_request(&r, &state, &mut out);
        let days = crate::storage::settings::get().full_charge_request_days;
        assert_eq!(&out[..n - 2], &[0, 0x04, 2, (days >> 8) as u8, days as u8]);
        let bad = ModbusRequest { data: &[0x02, 0x00], ..w };
        let (_, action) = handle_request(&bad, &state, &mut out);
        assert_eq!((out[1], out[2], action), (0x90, ILLEGAL_DATA_VALUE, WriteAction::None));
        let start = ModbusRequest { register_addr: 0xA003, data: &[0, 1], ..w };
        let (n, action) = handle_request(&start, &state, &mut out);
        assert_eq!((n, &out[2..6], action), (8, &[0xA0, 0x03, 0x00, 0x01][..], WriteAction::OpenSeplos(openseplos::Write::ManualRequest(true))));
    }

    // ── FC04 Read Input Registers ──────────────────────────────────────

    #[test]
    fn test_fc04_basic_telemetry_full() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x04,
            register_addr: 0x1000,
            register_count: 18,
            data: &[],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        // Response: addr(1) + fc(1) + byte_count(1) + data(36) + crc(2) = 41
        assert_eq!(n, 41);
        assert_eq!(action, WriteAction::None);
        assert_eq!(out[0], 1); // slave addr
        assert_eq!(out[1], 0x04); // fc
        assert_eq!(out[2], 36); // byte count = 18 * 2
    }

    #[test]
    fn test_fc04_basic_telemetry_partial() {
        let mut rt = zeroed_runtime();
        rt.pack_voltage = 0x1234;
        rt.pack_current = -100; // 0xFF9C
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        // Read 2 registers starting at offset 0 within BasicTelemetry group
        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x04,
            register_addr: 0x1000,
            register_count: 2,
            data: &[],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        // Response: 1 + 1 + 1 + 4 + 2 = 9
        assert_eq!(n, 9);
        assert_eq!(out[2], 4); // byte count
        // First register: pack_voltage 0x1234 in BE
        assert_eq!(out[3], 0x12);
        assert_eq!(out[4], 0x34);
        // Second register: pack_current -100 = 0xFF9C in BE
        assert_eq!(out[5], 0xFF);
        assert_eq!(out[6], 0x9C);
    }

    /// A read of 0 registers is exception 02 in every group.
    #[test]
    fn test_fc04_zero_count() {
        let (rt, cfg) = (zeroed_runtime(), zeroed_config());
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        for addr in [0x1000, 0x1300, 0x1700, 0x1800] {
            let (n, _) = handle_request(&req(0x04, addr, 0, &[]), &state, &mut out);
            assert_eq!((n, out[1], out[2]), (5, 0x84, ILLEGAL_DATA_ADDRESS), "{addr:#x}");
        }
    }

    /// The runtime+0x6A bits of the MOSFET test commands, as C.
    #[test]
    fn fet_commands_like_c() {
        let (rt, cfg) = (zeroed_runtime(), zeroed_config());
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let expect = [
            // (register, 0x55AA: set/clear, 0xAA55: set/clear), from the C
            // disassembly 0x08012572..0x08012784.
            (0x1510, (0x02, 0x00), (0x00, 0x02)),
            (0x1511, (0x04, 0x80), (0x00, 0x84)),
            (0x1512, (0x08, 0x00), (0x00, 0x08)),
            (0x1513, (0x00, 0x40), (0x40, 0x00)),
            (0x1514, (0x00, 0x20), (0x20, 0x00)),
            (0x1515, (0x00, 0x84), (0x80, 0x04)),
        ];
        for (reg, a, b) in expect {
            for (value, (set, clear)) in [(0x55AAu16, a), (0xAA55, b)] {
                let v = value.to_be_bytes();
                let (_, action) = handle_request(&req(0x10, reg, 1, &v), &state, &mut out);
                assert_eq!(action, WriteAction::RuntimeFlags { set, clear }, "{reg:#x} = {value:#x}");
            }
            let (_, action) = handle_request(&req(0x10, reg, 1, &[0x12, 0x34]), &state, &mut out);
            assert_eq!((action, out[2]), (WriteAction::None, ILLEGAL_DATA_VALUE), "{reg:#x} bad value");
        }
        // 0x151A (C 0x08012878): bits 1-3, and runtime+0x90 = 1 / 0.
        let (_, a) = handle_request(&req(0x10, 0x151A, 1, &[0x55, 0xAA]), &state, &mut out);
        assert_eq!(a, WriteAction::MaintenanceMode { set: 0x0E, clear: 0, enter: true });
        let (_, a) = handle_request(&req(0x10, 0x151A, 1, &[0xAA, 0x55]), &state, &mut out);
        assert_eq!(a, WriteAction::MaintenanceMode { set: 0, clear: 0x0E, enter: false });
    }

    /// C V1.43l: each command 0x150D-0x151D takes one register, else 02.
    #[test]
    fn commands_need_one_register() {
        let (rt, cfg) = (zeroed_runtime(), zeroed_config());
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        for reg in 0x150D..=0x151D {
            let (n, action) = handle_request(&req(0x10, reg, 2, &[0x55, 0xAA, 0x55, 0xAA]), &state, &mut out);
            assert_eq!((n, out[2], action), (5, ILLEGAL_DATA_ADDRESS, WriteAction::None), "{reg:#x}");
        }
    }

    #[test]
    fn test_fc04_invalid_group() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x04,
            register_addr: 0x5000,
            register_count: 1,
            data: &[],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5); // error response
        assert_eq!(out[1], 0x84); // fc | 0x80
        assert_eq!(out[2], ILLEGAL_DATA_ADDRESS);
    }

    #[test]
    fn test_fc04_out_of_range_offset() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        // Request 10 registers starting at offset 15 in BasicTelemetry (18 words) -> 15+10=25 > 18
        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x04,
            register_addr: 0x100F,
            register_count: 10,
            data: &[],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5); // error response
        assert_eq!(out[2], ILLEGAL_DATA_ADDRESS);
    }

    /// 0x2000/0x2100/0x2900 and the 0x2200 coils: C's range checks
    /// (0x08011EB8, 0x08011D6A).
    #[test]
    fn system_groups_ranges_like_c() {
        let (rt, cfg) = (zeroed_runtime(), zeroed_config());
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        for (fc, addr, n, ok) in [
            (0x04, 0x2000, 26, true),
            (0x04, 0x2019, 2, false),
            (0x04, 0x2100, 22, true),
            (0x04, 0x2115, 11, false),
            (0x04, 0x2900, 10, true),
            (0x04, 0x2901, 10, false),
            (0x01, 0x2200, 0x50, true),
            (0x01, 0x224F, 2, false),
        ] {
            let (len, _) = handle_request(&req(fc, addr, n, &[]), &state, &mut out);
            let want = if ok { 3 + if fc == 0x04 { 2 * n as usize } else { (n as usize + 7) / 8 } + 2 } else { 5 };
            assert_eq!(len, want, "{addr:#x} n={n}");
        }
    }

    // ── FC01 Read Coils ────────────────────────────────────────────────

    #[test]
    fn test_fc01_coils() {
        let mut rt = zeroed_runtime();
        rt.cell_low_map = 0b10101010;
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x01,
            register_addr: 0x1200,
            register_count: 8,
            data: &[],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        // addr(1) + fc(1) + byte_count(1) + data(1) + crc(2) = 6
        assert_eq!(n, 6);
        assert_eq!(out[2], 1); // 1 byte for 8 coils
        assert_eq!(out[3], 0b10101010);
    }

    /// FC01 with quantity 0: exception 02, as C (emulator, both versions).
    #[test]
    fn test_fc01_count_zero_is_02() {
        let (rt, cfg) = (zeroed_runtime(), zeroed_config());
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        for reg in [0x1200, 0x1400] {
            let n = handle_request(&req(0x01, reg, 0, &[]), &state, &mut out).0;
            assert_eq!((n, out[1], out[2]), (5, 0x81, 0x02), "{reg:#x}");
        }
    }

    #[test]
    fn test_fc01_invalid_group() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x01,
            register_addr: 0x5000,
            register_count: 8,
            data: &[],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5);
        assert_eq!(out[1], 0x81);
        assert_eq!(out[2], ILLEGAL_DATA_ADDRESS);
    }

    // ── Parameter writes ──────────────────────────────────────────────

    fn factory() -> BmsConfig {
        BmsConfig::c_factory_default()
    }

    fn req<'a>(fc: u8, reg: u16, n: u16, data: &'a [u8]) -> ModbusRequest<'a> {
        ModbusRequest { slave_addr: 0, function_code: fc, register_addr: reg, register_count: n, data }
    }

    /// FC10 0x1300 as C 0x0801235A: n > 1 saves, n = 1 does not, a bad
    /// range answers 02 and still saves, rt+0xDC bit3 answers 06.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn fc10_1300_config_write() {
        let mut rt = zeroed_runtime();
        rt.full_capacity_ah100 = 18000;
        rt.remaining_capacity_ah100 = 9000;
        let cfg = factory();
        let mut out = [0u8; 256];
        let state = make_state(&rt, &cfg);
        let (n, action) = handle_request(&req(0x10, 0x130A, 2, &[0x0D, 0x7A, 0x0D, 0xDE]), &state, &mut out);
        assert_eq!(&out[..6], &[0, 0x10, 0x13, 0x0A, 0, 2]);
        assert_eq!(n, 8);
        let WriteAction::Config { cfg: c, save } = action else { panic!("{action:?}") };
        assert!(save);
        assert_eq!(&c[0x14..0x18], &[0x7A, 0x0D, 0xDE, 0x0D]);
        assert_eq!(cfgw::capacities(&c), (18000, 9000), "live capacities");
        let mut want = crate::config::defaults::FACTORY_PRIMARY;
        want[0x14..0x18].copy_from_slice(&[0x7A, 0x0D, 0xDE, 0x0D]);
        cfgw::set_capacities(&mut want, 18000, 9000);
        assert_eq!(c, want, "nothing else changes");

        let (_, action) = handle_request(&req(0x10, 0x1300, 1, &[0, 8]), &state, &mut out);
        assert!(matches!(action, WriteAction::Config { save: false, .. }));

        let (n, action) = handle_request(&req(0x10, 0x1369, 2, &[0; 4]), &state, &mut out);
        assert_eq!((n, out[1], out[2]), (5, 0x90, 0x02));
        // C still saves and applies; OpenSeplos changes nothing.
        assert!(matches!(action, WriteAction::None));

        rt.task_flags |= crate::config::status_bits::task::RELOAD_SOC;
        let state = make_state(&rt, &cfg);
        let (n, action) = handle_request(&req(0x10, 0x130A, 2, &[0; 4]), &state, &mut out);
        assert_eq!((n, out[1], out[2], action), (5, 0x90, 0x06, WriteAction::None));
    }

    /// FC0F 0x1400 as C 0x080121D0.
    #[test]
    fn fc0f_1400_switch_write() {
        let rt = zeroed_runtime();
        let cfg = factory();
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        // BMS-Studio writes all 0x50 bits; D4 off but for the cell OV,
        // pack OV and cell UV protections (`cfgw::check`)
        let mut bits = [0u8; 10];
        bits.copy_from_slice(&crate::config::defaults::C_FACTORY_PRIMARY[0xD4..0xDE]);
        bits[0] = 0x2A;
        bits[5] = 0; // D9 bit5 too: kept
        let (n, action) = handle_request(&req(0x0F, 0x1400, 0x50, &bits), &state, &mut out);
        assert_eq!((n, &out[..6]), (8, &[0u8, 0x0F, 0x14, 0, 0, 0x50][..]));
        let WriteAction::Config { cfg: c, save } = action else { panic!() };
        assert!(save);
        assert_eq!((c[cfg::VOLTAGE_SWITCHES], c[cfg::LOCK_SWITCHES]), (0x2A, 0x20));
        // Those three off: exception 03 (no reply on RS485), nothing done.
        for d4 in [0, 0xFD, 0xF7, 0xDF] {
            bits[0] = d4;
            let (n, action) = handle_request(&req(0x0F, 0x1400, 0x50, &bits), &state, &mut out);
            assert_eq!((n, out[1], out[2], action), (5, 0x8F, 0x03, WriteAction::None), "D4 = {d4:#x}");
        }
        let (n, _) = handle_request(&req(0x0F, 0x1401, 1, &[0]), &state, &mut out);
        assert_eq!((n, out[2]), (5, 0x03), "one coil: cell OV protection off");
        let (_, action) = handle_request(&req(0x0F, 0x1407, 1, &[0]), &state, &mut out);
        let WriteAction::Config { cfg: c, save } = action else { panic!() };
        assert!(!save);
        assert_eq!(c[cfg::VOLTAGE_SWITCHES], 0x7F);
        let (n, _) = handle_request(&req(0x0F, 0x1450, 1, &[1]), &state, &mut out);
        assert_eq!((n, out[1], out[2]), (5, 0x8F, 0x02));
        let (n, action) = handle_request(&req(0x0F, 0x1200, 8, &[0xFF]), &state, &mut out);
        assert_eq!((n, out[2], action), (5, 0x02, WriteAction::None));
    }

    /// FC10 0x1700: identity bytes in raw order, page saved.
    #[test]
    fn fc10_1700_identity_write() {
        let rt = zeroed_runtime();
        let cfg = factory();
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req(0x10, 0x170A, 3, b"SEPLOS"), &state, &mut out);
        assert_eq!(n, 8);
        let WriteAction::Secondary { block } = action else { panic!() };
        assert_eq!(&block[0x28 + 20..0x28 + 26], b"SEPLOS");
        assert!(secondary::load(&block).1, "checksum");
        let (n, action) = handle_request(&req(0x10, 0x1732, 2, b"XXXX"), &state, &mut out);
        assert_eq!((n, out[2]), (5, 0x02));
        assert!(matches!(action, WriteAction::None), "C saves anyway; OpenSeplos does not");
    }

    /// FC10 0x1800 as C V1.5D 0x080130C4: cfg+0xD0, saved.
    #[test]
    fn fc10_1800_protocol_select() {
        let _l = crate::shared::test_statics(); // the LCD's protocol query (`pcs`)
        pcs::reset_query();
        let rt = zeroed_runtime();
        let cfg = factory();
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req(0x10, 0x1800, 1, &[0, 5]), &state, &mut out);
        assert_eq!(n, 8);
        let WriteAction::Config { cfg: c, save } = action else { panic!() };
        assert!(save);
        assert_eq!(&c[cfg::PROTOCOL_INDEX..cfg::PROTOCOL_INDEX + 2], &[5, 0]);
        let mut want = cfgw::config_bytes(&cfg);
        want[0xD0] = 5;
        cfgw::set_capacities(&mut want, 0, 0);
        assert_eq!(c, want);
        for (reg, n) in [(0x1800, 2), (0x1801, 1), (0x1823, 2)] {
            let (len, action) = handle_request(&req(0x10, reg, n, &[0; 4]), &state, &mut out);
            assert_eq!((len, out[2], action), (5, 0x03, WriteAction::None), "0x{reg:04X} n={n}");
        }
        pcs::reset_query();
    }

    /// FC10 0x1800 from the LCD: C's number, stored as is, as from every
    /// port; the LCD may hold a list from before the last flash (`pcs`).
    #[test]
    fn fc10_1800_from_the_lcd_stores_the_number() {
        let _l = crate::shared::test_statics(); // the LCD's protocol query (`pcs`)
        pcs::reset_query();
        let rt = zeroed_runtime();
        let cfg = factory();
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        for n in [5u8, 2, 13, 0] {
            let w = ModbusRequest { slave_addr: 0xE0, function_code: 0x10, register_addr: 0x1800, register_count: 1, data: &[0, n] };
            let (len, action) = handle_request(&w, &state, &mut out);
            assert_eq!(len, 8);
            let WriteAction::Config { cfg: c, save: true } = action else { panic!() };
            assert_eq!(&c[cfg::PROTOCOL_INDEX..cfg::PROTOCOL_INDEX + 2], &[n, 0]);
        }
        pcs::reset_query();
    }

    /// 0x150D-0x150F calibrations and 0x151B.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn fc10_calibrations_and_parameter_reset() {
        let mut rt = zeroed_runtime();
        rt.current_raw = -12;
        rt.filtered_current_10ma = 150;
        rt.cell_voltages = [3300; 16];
        let mut cfg = factory();
        let mut out = [0u8; 256];
        // 0x150D: D9 bit5 set in the factory defaults
        let (n, action) = handle_request(&req(0x10, 0x150D, 1, &[0, 0]), &make_state(&rt, &cfg), &mut out);
        assert_eq!(n, 8);
        let WriteAction::ZeroCurrent { block } = action else { panic!() };
        assert_eq!(secondary::current_calibration(&block).0, -12);
        cfg.lock_switches &= !0x20;
        let (n, action) = handle_request(&req(0x10, 0x150D, 1, &[0, 0]), &make_state(&rt, &cfg), &mut out);
        assert_eq!((n, action), (8, WriteAction::None));
        rt.filtered_current_10ma = 4000;
        let (n, _) = handle_request(&req(0x10, 0x150D, 1, &[0, 0]), &make_state(&rt, &cfg), &mut out);
        assert_eq!((n, out[2]), (5, 0x03));
        // 0x150E at -100 A measured -98 A
        rt.filtered_current_10ma = -9800;
        let v = (-10000i16).to_be_bytes();
        let (_, action) = handle_request(&req(0x10, 0x150E, 1, &v), &make_state(&rt, &cfg), &mut out);
        let WriteAction::Secondary { block } = action else { panic!() };
        assert_eq!(secondary::current_calibration(&block).1, (crate::board::DEFAULT_CURRENT_GAIN as i32 * -10000 / -9800) as u16);
        // 0x150F
        cfg.cells_in_series = 16;
        let (_, action) = handle_request(&req(0x10, 0x150F, 1, &3310u16.to_be_bytes()), &make_state(&rt, &cfg), &mut out);
        assert!(matches!(action, WriteAction::Secondary { block } if secondary::cell_gain(&block, 15) == 5015));
        let (n, _) = handle_request(&req(0x10, 0x150F, 1, &3400u16.to_be_bytes()), &make_state(&rt, &cfg), &mut out);
        assert_eq!((n, out[2]), (5, 0x03));
        let (n, _) = handle_request(&req(0x10, 0x150F, 2, &[0; 4]), &make_state(&rt, &cfg), &mut out);
        assert_eq!((n, out[2]), (5, 0x02));
        // 0x151B
        cfg.cell_ov_protection_mv = 3600;
        let (n, action) = handle_request(&req(0x10, 0x151B, 1, &[0x55, 0xAA]), &make_state(&rt, &cfg), &mut out);
        assert_eq!(n, 8);
        let WriteAction::FactoryReset { cfg: c } = action else { panic!() };
        assert_eq!(c, cfgw::factory_reset(&cfgw::config_bytes(&cfg)));
        assert_eq!(c[cfg::LOCK_SWITCHES] & switches::lock::ZERO_CALIBRATED, 0, "D9 bit5 kept (clear here)");
        let (n, _) = handle_request(&req(0x10, 0x151B, 1, &[0xAA, 0x55]), &make_state(&rt, &cfg), &mut out);
        assert_eq!((n, out[2]), (5, 0x03));
    }

    /// Safe mode: every write that would save a config or calibration page
    /// answers 04 and does nothing; reads and other writes pass.
    #[test]
    fn safe_mode_refuses_flash_writes() {
        let _l = crate::shared::test_statics(); // its 0x1800 write ends an LCD protocol query (`pcs`)
        let mut rt = zeroed_runtime();
        rt.cell_voltages = [3300; 16];
        let mut cfg = factory();
        cfg.cells_in_series = 16;
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let writes: [(u16, u16, &[u8]); 7] = [
            (0x1300, 2, &[0, 4, 0, 16]),      // config, saved
            (0x1300, 1, &[0, 8]),             // config, RAM only
            (0x1700, 1, &[0x41, 0x42]),       // identity (secondary page)
            (0x150D, 1, &[0, 0]),             // zero current
            (0x150F, 1, &[0x0C, 0xEE]),       // cell gain 3310 mV
            (0x151B, 1, &[0x55, 0xAA]),       // factory reset
            (0x1800, 1, &[0, 5]),             // inverter protocol (config byte)
        ];
        for (reg, n, data) in writes {
            let r = req(0x10, reg, n, data);
            let reply = handle_request(&r, &state, &mut out);
            assert!(!matches!(reply.1, WriteAction::None), "{reg:#x} is a flash write outside safe mode");
            let normal = refuse_in_safe_mode(&r, false, handle_request(&r, &state, &mut out), &mut out);
            assert_eq!(normal, reply, "{reg:#x} unchanged outside safe mode");
            let (len, action) = refuse_in_safe_mode(&r, true, reply, &mut out);
            assert_eq!((len, out[1], out[2], action), (5, 0x90, SLAVE_FAILURE, WriteAction::None), "{reg:#x}");
        }
        // A read and a command that writes no page still pass.
        for r in [req(0x04, 0x1000, 4, &[]), req(0x10, 0x1518, 1, &[0x55, 0xAA])] {
            let want = handle_request(&r, &state, &mut out);
            let got = refuse_in_safe_mode(&r, true, handle_request(&r, &state, &mut out), &mut out);
            assert_eq!(got, want, "{:#x}", r.register_addr);
        }
    }

    /// The range check on the write paths (`cfgw::check`): BMS-Studio's
    /// whole page of the development pack passes, a page with a weakened
    /// protection answers 03 (no reply on RS485) and does nothing, a single
    /// register (RAM only) too; 0x151B on a pack whose AFE does not show 16
    /// cells keeps its config.
    #[test]
    fn config_writes_are_range_checked() {
        let real = cfgw::tests::real_pack_page();
        let cfg = cfgw::config_from_bytes(&real);
        let mut rt = zeroed_runtime();
        (rt.full_capacity_ah100, rt.remaining_capacity_ah100) = cfgw::capacities(&real);
        rt.raw_cell_voltages = [3300; 16];
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        let page = |c: &[u8; CONFIG_BYTES]| -> Vec<u8> { (0..cfgw::CONFIG_REG_WORDS).flat_map(|i| [c[2 * i + 1], c[2 * i]]).collect() };
        let data = page(&real);
        let (n, action) = handle_request(&req(0x10, 0x1300, 0x6A, &data), &state, &mut out);
        assert_eq!((n, action), (8, WriteAction::Config { cfg: real, save: true }));
        let mut bad = real;
        bad[cfg::CELL_OV_PROTECTION..cfg::CELL_OV_PROTECTION + 2].copy_from_slice(&4150u16.to_le_bytes());
        let (n, action) = handle_request(&req(0x10, 0x1300, 0x6A, &page(&bad)), &state, &mut out);
        assert_eq!((n, out[1], out[2], action), (5, 0x90, ILLEGAL_DATA_VALUE, WriteAction::None));
        let (n, action) = handle_request(&req(0x10, 0x130D, 1, &4150u16.to_be_bytes()), &state, &mut out);
        assert_eq!((n, out[2], action), (5, ILLEGAL_DATA_VALUE, WriteAction::None));
        let (n, _) = handle_request(&req(0x10, 0x1301, 1, &18u16.to_be_bytes()), &state, &mut out);
        assert_eq!((n, out[2]), (5, ILLEGAL_DATA_VALUE));
        // 0x151B: C's defaults on a 16-cell pack; refused on 15 cells.
        let (n, action) = handle_request(&req(0x10, 0x151B, 1, &[0x55, 0xAA]), &state, &mut out);
        assert_eq!(n, 8);
        assert!(matches!(action, WriteAction::FactoryReset { .. }));
        let mut fifteen = cfg;
        fifteen.cells_in_series = 15;
        fifteen.pack_ov_protection_10mv = 5400;
        (fifteen.pack_high_alarm_10mv, fifteen.pack_high_alarm_release_10mv, fifteen.pack_ov_protection_release_10mv) = (5325, 5250, 5250);
        fifteen.pack_uv_protection_10mv = 4050;
        rt.raw_cell_voltages[15] = 0;
        let (n, action) = handle_request(&req(0x10, 0x151B, 1, &[0x55, 0xAA]), &make_state(&rt, &fifteen), &mut out);
        assert_eq!((n, out[2], action), (5, ILLEGAL_DATA_VALUE, WriteAction::None));
    }

    /// BLE is read-only: every write, command and unknown function is
    /// exception 01 with no action; reads are answered as on the wired
    /// ports. The bootloader channel's unlock is refused before the handler
    /// (it acts inside it).
    #[test]
    fn ble_is_read_only() {
        let mut rt = zeroed_runtime();
        rt.cell_voltages = [3300; 16];
        let cfg = factory();
        let state = make_state(&rt, &cfg);
        let (mut out, mut wired) = ([0u8; 256], [0u8; 256]);
        let writes: [(u8, u16, u16, &[u8]); 16] = [
            (0x10, 0x1300, 2, &[0, 4, 0, 16]),  // config page
            (0x10, 0x130D, 1, &[0x10, 0x04]),   // cell OV protection, RAM
            (0x0F, 0x1400, 8, &[0]),            // switches
            (0x10, 0x1700, 1, &[0x41, 0x42]),   // identity
            (0x10, 0x1800, 1, &[0, 0]),         // inverter protocol
            (0x10, 0x150D, 1, &[0, 0]),         // zero current
            (0x10, 0x1510, 1, &[0x55, 0xAA]),   // discharge FETs off
            (0x10, 0x1517, 1, &[0x55, 0xAA]),   // power off
            (0x10, 0x1518, 1, &[0x55, 0xAA]),   // reset
            (0x10, 0x1519, 1, &[0x55, 0xAA]),   // bootloader
            (0x10, 0x151B, 1, &[0x55, 0xAA]),   // factory reset
            (0x10, 0x151C, 1, &[0x55, 0xAA]),   // aerosol level
            (0x10, 0xA006, 1, &[0, 1]),         // bank mode
            (0x10, 0xA008, 1, &[0, 192]),       // UART4 baud
            (0x10, 0xB040, 2, &[0, 0, 0, 0]),   // bootloader channel unlock
            (0x06, 0x1300, 1, &[0, 1]),         // FC06 (not served)
        ];
        for (f, reg, n, data) in writes {
            let r = req(f, reg, n, data);
            let (len, action) = serve(&r, Port::Ble, false, &state, &mut out);
            assert_eq!((len, out[1], out[2], action), (5, f | 0x80, ILLEGAL_FUNCTION, WriteAction::None), "{f:#x} {reg:#x}");
        }
        // The same config write is taken on the wired port.
        let r = req(0x10, 0x1510, 1, &[0x55, 0xAA]);
        assert_ne!(serve(&r, Port::Wired, false, &state, &mut out).1, WriteAction::None);
        // Reads: the same reply on both ports.
        for r in [req(0x04, 0x1000, 0x12, &[]), req(0x04, 0x1100, 0x1A, &[]), req(0x01, 0x1200, 0x90, &[]), req(0x04, 0x1700, 0x33, &[])] {
            let b = serve(&r, Port::Ble, false, &state, &mut out);
            let w = serve(&r, Port::Wired, false, &state, &mut wired);
            assert_eq!((b, &out[..b.0]), (w, &wired[..w.0]), "{:#x}", r.register_addr);
            assert_eq!(out[1], r.function_code, "answered");
        }
    }

    #[test]
    fn test_fc10_rtc_write() {
        let _l = crate::shared::test_statics(); // rtc::TIME
        let rt = zeroed_runtime();
        let mut cfg = zeroed_config();
        // BMS-Studio "Set": 2026-11-23 09:30:00
        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x1500,
            register_count: 4,
            data: &[0xEA, 0x07, 11, 23, 9, 30, 0, 0xFF],
        };
        let mut out = [0u8; 256];
        // RTC disabled (cfg 0xDA bit4 clear): exception 01, like C
        let (n, action) = handle_request(&req, &make_state(&rt, &cfg), &mut out);
        assert_eq!((n, out[1], out[2]), (5, 0x90, 0x01));
        assert_eq!(action, WriteAction::None);

        cfg.function_switches |= 0x10;
        let state = make_state(&rt, &cfg);
        let (n, action) = handle_request(&req, &state, &mut out);
        assert_eq!(n, 8);
        assert_eq!(action, WriteAction::SetClock { time: [0x00, 0x30, 0x09, 0x02, 0x23, 0x11, 0x26] });

        // FC04 0x1500 reads the cache
        crate::storage::rtc::TIME.store(&[0x00, 0x30, 0x09, 0x02, 0x23, 0x11, 0x26]);
        let rd = ModbusRequest { function_code: 0x04, data: &[], ..req };
        let n = handle_request(&rd, &state, &mut out).0;
        assert_eq!(&out[2..n - 2], &[8, 0xEA, 0x07, 0x0B, 0x17, 0x09, 0x1E, 0x00, 0x00]);
    }

    #[test]
    fn test_history_schedule_0x1504() {
        let rt = zeroed_runtime();
        let mut cfg = zeroed_config();
        // 2025-06-01 10:00:00 .. 11:00:00, every 60 s (interval bytes LE, as C).
        let mut data = [0u8; 18];
        data[..8].copy_from_slice(&[0xE9, 0x07, 6, 1, 10, 0, 0, 0xFF]);
        data[8..16].copy_from_slice(&[0xE9, 0x07, 6, 1, 11, 0, 0, 0xFF]);
        data[16..18].copy_from_slice(&[60, 0]);
        let req = ModbusRequest { slave_addr: 1, function_code: 0x10, register_addr: 0x1504, register_count: 9, data: &data };
        let mut out = [0u8; 256];
        let (_, action) = handle_request(&req, &make_state(&rt, &cfg), &mut out);
        assert_eq!((out[1], out[2], action), (0x90, 0x01, WriteAction::None), "history disabled");

        cfg.function_switches |= 0x10;
        let start = [0x00, 0x00, 0x10, 0x02, 0x01, 0x06, 0x25];
        let end = [0x00, 0x00, 0x11, 0x02, 0x01, 0x06, 0x25];
        let (n, action) = handle_request(&req, &make_state(&rt, &cfg), &mut out);
        assert_eq!(n, 8);
        assert_eq!(action, WriteAction::SetHistorySchedule { start, end, interval: 60, active: Some(true) });

        // Interval above 14400 s: exception 03, schedule still stored, bit4 untouched.
        let mut big = data;
        big[16..18].copy_from_slice(&14_401u16.to_le_bytes());
        let req = ModbusRequest { data: &big, ..req };
        let (_, action) = handle_request(&req, &make_state(&rt, &cfg), &mut out);
        assert_eq!((out[1], out[2]), (0x90, 0x03));
        assert_eq!(action, WriteAction::SetHistorySchedule { start, end, interval: 14_401, active: None });

        // Too many registers: exception 02.
        let req = ModbusRequest { register_count: 10, ..req };
        let (_, action) = handle_request(&req, &make_state(&rt, &cfg), &mut out);
        assert_eq!((out[1], out[2], action), (0x90, 0x02, WriteAction::None));
    }

    // ── FC10 Command Registers ──────────────────────────────────────────

    #[test]
    fn test_fc10_charge_enable() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x1510,
            register_count: 1,
            data: &[0x55, 0xAA],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 8);
        assert_eq!(action, WriteAction::RuntimeFlags { set: 0x02, clear: 0 });
    }

    #[test]
    fn test_fc10_charge_disable() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x1510,
            register_count: 1,
            data: &[0xAA, 0x55],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 8);
        assert_eq!(action, WriteAction::RuntimeFlags { set: 0, clear: 0x02 });
    }

    #[test]
    fn test_fc10_charge_bad_magic() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x1510,
            register_count: 1,
            data: &[0x12, 0x34],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5); // error
        assert_eq!(out[2], ILLEGAL_DATA_VALUE);
        assert_eq!(action, WriteAction::None);
    }

    /// BMS-Studio "System Power Off" (0x1517) and "System Reset" (0x1518),
    /// named after the app's SCA table and checked against C V1.43l in the
    /// emulator: 0x1517 enters shutdown (state 0x20), 0x1518 resets.
    #[test]
    fn test_fc10_power_off_and_reset() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);
        let mut out = [0u8; 256];
        for (reg, want) in [
            (0x1517, WriteAction::PowerOff),
            (0x1518, WriteAction::SaveCapacityAndReset),
            (0x1519, WriteAction::SaveCycleCountAndReset),
        ] {
            let req = ModbusRequest {
                slave_addr: 1,
                function_code: 0x10,
                register_addr: reg,
                register_count: 1,
                data: &[0x55, 0xAA],
            };
            let (n, action) = handle_request(&req, &state, &mut out);
            assert_eq!(n, 8, "0x{:04X}", reg);
            assert_eq!(action, want, "0x{:04X}", reg);
        }
    }

    /// The development pack's LCD (RS485-2, slave 0xE0), its whole cycle as sampled
    /// from C's context on 2026-11-25 (one request ~ every 100 ms):
    /// FC01 0x1200 x144, FC10 0x151C = 0x55AA (aerosol level 0), FC04 0x1000
    /// x18, FC04 0x1100 x26. C answered all without an exception.
    #[test]
    fn lcd_polling_cycle() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);
        let cycle: [(u8, u16, u16, &[u8], usize); 4] = [
            (0x01, 0x1200, 144, &[], 5 + 18),
            (0x10, 0x151C, 1, &[0x55, 0xAA], 8),
            (0x04, 0x1000, 18, &[], 5 + 36),
            (0x04, 0x1100, 26, &[], 5 + 52),
        ];
        for (fc, reg, count, data, want) in cycle {
            let req = ModbusRequest {
                slave_addr: crate::comms::modbus::DISPLAY_BUS_ADDR,
                function_code: fc,
                register_addr: reg,
                register_count: count,
                data,
            };
            let mut out = [0u8; 256];
            let (n, action) = handle_request(&req, &state, &mut out);
            assert_eq!(out[1], fc, "FC{fc:02X} 0x{reg:04X}: exception");
            assert_eq!(n, want, "FC{fc:02X} 0x{reg:04X}");
            if fc == 0x10 {
                assert_eq!(action, WriteAction::AerosolBusLevel { level: false });
            }
        }
    }

    /// The LCD's start-up: FC10 0x1823 = 0 from 0xE0 gets a normal echo
    /// (Rust answered illegal function, so the LCD repeated it forever), and
    /// its FC04 0x1800 then returns entry 0, Pylon, with the active
    /// protocol's number, 5 (`pcs`).
    #[test]
    fn lcd_protocol_query() {
        let _l = crate::shared::test_statics(); // the LCD's protocol query (`pcs`)
        crate::comms::modbus::pcs::reset_query();
        let rt = zeroed_runtime();
        let mut cfg = zeroed_config();
        cfg.protocol_index = 5;
        let state = make_state(&rt, &cfg);
        let w = ModbusRequest { slave_addr: 0xE0, function_code: 0x10, register_addr: 0x1823, register_count: 1, data: &[0, 0] };
        let mut out = [0u8; 256];
        let (n, _) = handle_request(&w, &state, &mut out);
        assert_eq!(&out[..6], &[0xE0, 0x10, 0x18, 0x23, 0x00, 0x01]);
        assert_eq!(n, 8);
        let r = ModbusRequest { slave_addr: 0xE0, function_code: 0x04, register_addr: 0x1800, register_count: 0x24, data: &[] };
        let (n, _) = handle_request(&r, &state, &mut out);
        assert_eq!(n, 5 + 0x48);
        assert_eq!(&out[3..7], &[5, 0, 0x01, 0xF4]);
        assert_eq!(&out[7..22], b"Pylon inverters");
        // A two-register write to 0x18xx: exception 3 (not answered by the port).
        let w2 = ModbusRequest { slave_addr: 0xE0, function_code: 0x10, register_addr: 0x1823, register_count: 2, data: &[0, 0, 0, 0] };
        handle_request(&w2, &state, &mut out);
        assert_eq!(&out[1..3], &[0x90, 0x03]);
        crate::comms::modbus::pcs::reset_query();
    }

    /// 0x151D: 0xAA55 beeps; any other value is a normal echo (C 0x0801307A).
    #[test]
    fn test_fc10_151d_any_value_echoes() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);
        for (v, want) in [([0xAA, 0x55], WriteAction::BuzzerBeep), ([0x12, 0x34], WriteAction::None)] {
            let req = ModbusRequest { slave_addr: 0xE0, function_code: 0x10, register_addr: 0x151D, register_count: 1, data: &v };
            let mut out = [0u8; 256];
            let (n, action) = handle_request(&req, &state, &mut out);
            assert_eq!((n, out[1], action), (8, 0x10, want));
        }
    }

    #[test]
    fn test_fc10_aerosol_bus_level_0() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x151C,
            register_count: 1,
            data: &[0x55, 0xAA],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 8);
        assert_eq!(action, WriteAction::AerosolBusLevel { level: false });
    }

    #[test]
    fn test_fc10_aerosol_bus_level_1() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x151C,
            register_count: 1,
            data: &[0xAA, 0x55],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 8);
        assert_eq!(action, WriteAction::AerosolBusLevel { level: true });
    }

    #[test]
    fn test_fc10_unknown_command_register() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x15FF,
            register_count: 1,
            data: &[0x55, 0xAA],
        };

        let mut out = [0u8; 256];
        let (n, action) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5);
        assert_eq!(out[2], ILLEGAL_DATA_ADDRESS);
        assert_eq!(action, WriteAction::None);
    }

    #[test]
    fn test_fc10_invalid_group() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x10,
            register_addr: 0x5000,
            register_count: 1,
            data: &[0x00, 0x01],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5);
        assert_eq!(out[2], ILLEGAL_DATA_ADDRESS);
    }

    // ── FC0F Write Coils ───────────────────────────────────────────────

    #[test]
    fn test_fc0f_invalid_group() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let state = make_state(&rt, &cfg);

        let req = ModbusRequest {
            slave_addr: 1,
            function_code: 0x0F,
            register_addr: 0x5000,
            register_count: 8,
            data: &[0xFF],
        };

        let mut out = [0u8; 256];
        let (n, _) = handle_request(&req, &state, &mut out);

        assert_eq!(n, 5);
        assert_eq!(out[2], ILLEGAL_DATA_ADDRESS);
    }
}


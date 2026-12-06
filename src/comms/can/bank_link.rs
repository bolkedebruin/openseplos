//! The firmware side of the bank protocol (`crate::bank`, `bank/DESIGN.md`):
//! what the CAN task in bank mode (`bank_task`) puts into `bank::Node` and
//! what it makes of the node's output. Pure, host-tested.
//!
//! - **In:** the pack's own values as a `PackStatus` ([`pack_status`]):
//!   measurements, extremes, capacity, FET states, the pack's own CVL/CCL/
//!   DCL (DVCC and the BMS's hard stops, as the single pack's 0x351), and
//!   its alarm and protection flags mapped to the bank's bits
//!   ([`alarm_bits`]). The NAME from the MCU UID and the serial
//!   ([`name_of`]).
//! - **Out, as master:** the inverter frames from the bank's values
//!   ([`BankFrames`]): the frames of the single pack ([`victron`],
//!   [`pylon`]) built from a runtime with the bank's values in it
//!   ([`bank_runtime`]), and the frames whose fields do not fit the runtime
//!   (sum current, capacity above 655 Ah, module counts, the pack of each
//!   extreme) built here. A single pack in bank mode sends its own values,
//!   apart from 0x374-0x377 (its address as the module number).
//! - **Status** for Modbus 0xA010.. ([`STATUS`]) and the settings writes
//!   from Modbus/BLE waiting for the node ([`WRITE`]).

use super::frames::{self, frame, pack_10mv_to_dv, CanFrame, CellIdStyle};
use super::{pylon, victron};
use crate::measure::ntc;
use crate::bank::aggregate::BankValues;
use crate::bank::election::Role;
use crate::bank::name::{name_from, Name};
use crate::bank::status::{alarm, PackStatus};
use crate::bank::sysconfig::{field, system_id_for, SystemBlock, WriteResult, FIELDS};
use crate::charge::dvcc::DvccConfig;
use crate::config::status_bits::{current, failure, mosfet, soc_balance, temperature, voltage};
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::shared::Shared;

/// The pack's own limits, as its single-pack 0x351 would carry them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OwnLimits {
    /// 10 mV.
    pub cvl_10mv: u16,
    /// 0.1 A.
    pub ccl_da: u16,
    pub dcl_da: u16,
    /// DVCC asks the inverter for a full charge.
    pub full_charge_request: bool,
}

/// The pack's alarms (warnings: "a limit is near") and protections ("a
/// MOSFET is off or the hardware is faulty") as the bank's bits, the same
/// split as the Victron 0x35A items (`victron::update_alarms`).
pub fn alarm_bits(rt: &BmsRuntimeState) -> (u16, u16) {
    use victron::Item;
    let (mut alarms, mut protections) = (0u16, 0u16);
    for (item, protection, warning) in victron::items(rt) {
        let b = match item {
            Item::HighCellVoltage => alarm::CELL_HIGH,
            Item::LowVoltage => alarm::CELL_LOW,
            Item::HighTemperature => alarm::TEMP_HIGH,
            Item::LowTemperature => alarm::TEMP_LOW,
            Item::HighChargeTemperature => alarm::CHARGE_TEMP_HIGH,
            Item::LowChargeTemperature => alarm::CHARGE_TEMP_LOW,
            Item::HighDischargeCurrent => alarm::DISCHARGE_OC,
            Item::HighChargeCurrent => alarm::CHARGE_OC,
            Item::ShortCircuit => alarm::SHORT_CIRCUIT,
            Item::InternalFailure => alarm::INTERNAL,
            Item::CellImbalance => alarm::IMBALANCE,
        };
        if protection {
            protections |= b;
        }
        if warning {
            alarms |= b;
        }
    }
    (alarms, protections)
}

/// The bank's bits back as runtime flags, one representative flag per bit,
/// chosen so the protocol builders raise the same item (`update_alarms`,
/// `PylonFlags::update`). ORed into the master's own flags.
fn set_flags(rt: &mut BmsRuntimeState, alarms: u16, protections: u16) {
    let on = |bits: u16, b: u16| bits & b != 0;
    let (mut v, mut t, mut i, mut fail, mut bal) = (0u8, 0u8, 0u16, 0u8, 0u8);
    for (bits, cell, under, t_hi, t_lo, ct_hi, ct_lo) in [
        (
            alarms,
            voltage::CELL_HIGH,
            voltage::CELL_LOW,
            temperature::DISCHARGE_HIGH,
            temperature::DISCHARGE_LOW,
            temperature::CHARGE_HIGH,
            temperature::CHARGE_LOW,
        ),
        (
            protections,
            voltage::CELL_OVER_VOLTAGE,
            voltage::CELL_UNDER_VOLTAGE,
            temperature::DISCHARGE_OVER_TEMPERATURE,
            temperature::DISCHARGE_UNDER_TEMPERATURE,
            temperature::CHARGE_OVER_TEMPERATURE,
            temperature::CHARGE_UNDER_TEMPERATURE,
        ),
    ] {
        if on(bits, alarm::CELL_HIGH) {
            v |= cell;
        }
        if on(bits, alarm::CELL_LOW) {
            v |= under;
        }
        if on(bits, alarm::TEMP_HIGH) {
            t |= t_hi;
        }
        if on(bits, alarm::TEMP_LOW) {
            t |= t_lo;
        }
        if on(bits, alarm::CHARGE_TEMP_HIGH) {
            t |= ct_hi;
        }
        if on(bits, alarm::CHARGE_TEMP_LOW) {
            t |= ct_lo;
        }
    }
    if on(alarms, alarm::CHARGE_OC) {
        i |= current::CHARGE_HIGH;
    }
    if on(alarms, alarm::DISCHARGE_OC) {
        i |= current::DISCHARGE_HIGH;
    }
    if on(alarms, alarm::IMBALANCE) {
        bal |= soc_balance::CELL_DIFFERENCE_HIGH;
    }
    if on(alarms, alarm::INTERNAL) {
        i |= current::ZERO_POINT_UNCALIBRATED;
    }
    if on(protections, alarm::CHARGE_OC) {
        i |= current::CHARGE_OVER_CURRENT;
    }
    if on(protections, alarm::DISCHARGE_OC) {
        i |= current::DISCHARGE_OVER_CURRENT;
    }
    if on(protections, alarm::SHORT_CIRCUIT) {
        i |= current::SHORT_CIRCUIT;
    }
    if on(protections, alarm::IMBALANCE) {
        fail |= failure::CELL_DIFFERENCE;
    }
    // A MOSFET failure stands for them all: Victron's InternalFailure takes
    // any failure, and Pylon's only protection item needs an over-voltage
    // with the charge-MOSFET failure (`PylonFlags::update`), so a
    // follower's over-voltage with a failure reaches it too (with NTC here
    // it was lost).
    if on(protections, alarm::INTERNAL) {
        fail |= failure::CHARGE_MOSFET;
    }
    rt.voltage_flags |= v;
    rt.temperature_flags |= t;
    rt.current_flags |= i;
    rt.failure_flags |= fail;
    rt.soc_balance_flags |= bal;
}


/// The pack's own values for the node.
pub fn pack_status(rt: &BmsRuntimeState, cfg: &BmsConfig, own: &OwnLimits) -> PackStatus {
    let (mut alarms, protections) = alarm_bits(rt);
    if own.full_charge_request {
        alarms |= alarm::FULL_CHARGE_REQUEST;
    }
    let cells = rt.cell_voltages;
    let temps = rt.cell_temperatures;
    let n_cells = (cfg.cells_in_series as usize).min(cells.len());
    let n_temps = (cfg.temp_sensor_count as usize).min(temps.len());
    let (vmax, vmin) = frames::extreme_indices(cells[..n_cells].iter().copied());
    let (tmax, tmin) = frames::extreme_indices(temps[..n_temps].iter().copied());
    PackStatus {
        cvl_10mv: own.cvl_10mv,
        ccl_da: own.ccl_da,
        dcl_da: own.dcl_da,
        alarms,
        protections,
        voltage_10mv: rt.pack_voltage,
        current_da: rt.pack_current / 10,
        soc_permille: (rt.soc_permille as i32).clamp(0, 1000) as u16,
        soh_permille: rt.soh_permille,
        cell_min_mv: rt.min_cell_voltage,
        cell_max_mv: rt.max_cell_voltage,
        cell_min_idx: vmin as u8,
        cell_max_idx: vmax as u8,
        // Ah × 100 -> 0.1 Ah.
        capacity_dah: (cfg.rated_capacity_ah100 / 10) as u16,
        temp_min_dc: ntc::k10_to_dc(rt.min_temperature),
        temp_max_dc: ntc::k10_to_dc(rt.max_temperature),
        temp_min_idx: tmin as u8,
        temp_max_idx: tmax as u8,
        // The charge path: full (charge FET on), limited (cfg+0xDA bit6 or
        // bit7: the current limiter on, the charge FET off while not
        // discharging, `outputs::mosfet_drive`) or blocked (both off). A
        // limited pack takes at most what the limiter passes, so it does
        // not count with its CCL (`bank::aggregate`).
        charge_on: rt.mosfet_flags & (mosfet::CHARGE_FET | mosfet::LIMITER_FET) != 0,
        charge_limited: rt.mosfet_flags & mosfet::CHARGE_FET == 0 && rt.mosfet_flags & mosfet::LIMITER_FET != 0,
        discharge_on: rt.mosfet_flags & mosfet::DISCHARGE_FET != 0,
    }
}

/// The pack's measurements are valid: the start-up window is over and the
/// AFE works (an eligible master needs them, `bank::election`).
pub fn data_valid(rt: &BmsRuntimeState) -> bool {
    rt.mosfet_flags & mosfet::STARTUP_COMPLETE != 0 && rt.failure_flags & failure::AFE == 0
}

/// The pack's NAME: the MCU's 96-bit unique ID (0x1FFFF7E8, three words,
/// little endian) and the serial.
pub fn name_of(uid: [u32; 3], secondary: &[u8]) -> Name {
    let mut b = [0u8; 12];
    for (k, w) in uid.iter().enumerate() {
        b[4 * k..4 * k + 4].copy_from_slice(&w.to_le_bytes());
    }
    name_from(&b, victron::serial(secondary))
}

/// The block a pack starts a new system with (none persisted), epoch 0
/// (never written): this pack's inverter protocol (cfg+0xD0; an index past
/// C's table is entry 0, as `comms::protocol::bus`), full-charge request
/// days (`storage::settings`) and the DVCC config it derives today
/// (`limits::dvcc_block_fields`), never the protocol's built-in defaults:
/// turning bank mode on does not change how the founding pack charges.
pub fn fresh_block(name: Name, protocol_index: u16, full_charge_request_days: u16, dvcc: &DvccConfig) -> SystemBlock {
    let mut b = SystemBlock::defaults(system_id_for(name));
    let protocol = if protocol_index > 20 { 0 } else { protocol_index };
    let own = [(field::PROTOCOL, protocol), (field::FULL_CHARGE_REQUEST_DAYS, full_charge_request_days)];
    for (f, v) in own.into_iter().chain(super::limits::dvcc_block_fields(dvcc)) {
        if let Some(x) = b.with_field(f, v) {
            b = x;
        }
    }
    b
}

/// A runtime with the bank's values in it, for the single pack's frame
/// builders: voltage (mean), SOC and SOH (capacity weighted), the cell and
/// temperature extremes, the current limits in A (Pylon's 0x35C enables),
/// and the bank's alarms ORed into the master's own flags. The rest stays
/// the master's own: the average temperature (0x356), the energy counter
/// (0x378), the name and serial.
pub fn bank_runtime(rt: &BmsRuntimeState, v: &BankValues) -> BmsRuntimeState {
    let mut b = *rt;
    b.pack_voltage = v.voltage_10mv;
    b.soc_permille = v.soc_permille.min(1000) as i16;
    b.soh_permille = v.soh_permille;
    b.min_cell_voltage = v.cell_min.value.max(0) as u16;
    b.max_cell_voltage = v.cell_max.value.max(0) as u16;
    let k10 = ntc::dc_to_k10;
    b.min_temperature = k10(v.temp_min.value);
    b.max_temperature = k10(v.temp_max.value);
    // Rounded up: 0.1-0.9 A is still "enabled" (0x351 carries it).
    b.charge_current_limit = v.ccl_da.div_ceil(10);
    b.discharge_current_limit = v.dcl_da.div_ceil(10) as i16;
    set_flags(&mut b, v.alarms, v.protections);
    b
}

/// 0x356 with the bank's mean voltage, summed current (0.1 A, clamped to
/// i16) and the master's own average temperature, as
/// `frames::build_measurements_frame`.
pub fn measurements_frame(v: &BankValues, avg_temperature_k10: u16) -> CanFrame {
    let current = v.current_da.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
    let temperature = ntc::k10_to_dc_wrapping(avg_temperature_k10);
    let mut d = [0u8; 8];
    d[0..2].copy_from_slice(&(v.voltage_10mv as i16).to_le_bytes());
    d[2..4].copy_from_slice(&current.to_le_bytes());
    d[4..6].copy_from_slice(&temperature.to_le_bytes());
    frame(frames::id::MEASUREMENTS, d)
}

/// 0x372: modules online, blocking charge, blocking discharge, offline
/// (u16 each). The blocking counts stay 0, as the single pack's (C's): the
/// GX raises /Alarms/ChargeBlocked or DischargeBlocked for any count above
/// 0 (`VICTRON_GX.md`), which for one pack with its FET open (a full pack
/// at the end of a charge) while the others still carry the current would
/// be a false alarm; CCL/DCL already count only the packs with that FET on.
pub fn modules_frame(v: &BankValues) -> CanFrame {
    frame(frames::id::MODULES, [v.online, 0, 0, 0, 0, 0, v.offline, 0])
}

/// The bank's capacity in Ah (u16): the online packs' rated capacities
/// (0x379, installed).
fn capacity_ah(v: &BankValues) -> [u8; 2] {
    ((v.capacity_dah / 10).min(u16::MAX as u32) as u16).to_le_bytes()
}

/// The bank's available capacity in Ah (u16): its capacity at the bank's
/// SOC (0x35F, as a single pack's remaining capacity, `victron.rs`).
fn available_ah(v: &BankValues) -> [u8; 2] {
    let dah = v.capacity_dah as u64 * v.soc_permille as u64 / 1000;
    (((dah + 5) / 10).min(u16::MAX as u64) as u16).to_le_bytes()
}

/// 0x374-0x377: the module (the pack's address) of the lowest cell (0),
/// the highest cell (1), the lowest temperature (2), the highest (3).
fn module_frame(v: &BankValues, which: u8, style: CellIdStyle) -> CanFrame {
    let (id, addr) = match which {
        0 => (frames::id::MIN_CELL_VOLTAGE_ID, v.cell_min.addr),
        1 => (frames::id::MAX_CELL_VOLTAGE_ID, v.cell_max.addr),
        2 => (frames::id::MIN_CELL_TEMPERATURE_ID, v.temp_min.addr),
        _ => (frames::id::MAX_CELL_TEMPERATURE_ID, v.temp_max.addr),
    };
    // `pack_id` numbers modules from a cell index, 16 cells per module.
    frames::pack_id(id, (addr.max(1) as u16 - 1) << 4, style)
}

/// The master's inverter frames from the bank's values, slot by slot, as
/// the single pack's CAN task (`task.rs`) with its protocol state.
pub struct BankFrames {
    pub victron: bool,
    /// Victron: the 0x35A bytes, recomputed at each cycle start.
    alarms: [u8; 8],
    /// Pylon: the flag bytes, recomputed at each cycle start.
    flags: pylon::PylonFlags,
}

impl BankFrames {
    pub fn new(protocol_index: u16) -> Self {
        BankFrames {
            victron: protocol_index == victron::VICTRON_PROTOCOL_INDEX,
            alarms: victron::ALARMS_INIT,
            flags: pylon::PylonFlags::default(),
        }
    }

    /// Slot length (ms) and slots per cycle.
    pub fn timing(&self) -> (u64, u8) {
        if self.victron {
            (victron::SLOT_MS, victron::SLOTS)
        } else {
            (pylon::SLOT_MS, pylon::SLOTS)
        }
    }

    pub fn name(&self) -> &'static str {
        if self.victron { "Victron" } else { "Pylon" }
    }

    /// The frame for `slot`. `rt` is the master's own runtime, `v` the
    /// bank, `dvl_dv` the master's discharge voltage limit (0.1 V).
    pub fn frame(&mut self, slot: u8, rt: &BmsRuntimeState, secondary: &[u8], v: &BankValues, dvl_dv: u16) -> Option<CanFrame> {
        // The slots of `victron::build_slot_frame` and
        // `pylon::build_slot_frame`, with their builders called directly
        // (an instance of those generic dispatchers would cost 2 KB of
        // flash); `a_single_pack_bank_sends_the_single_pack_frames` checks
        // the table against them.
        let view = bank_runtime(rt, v);
        let full_charge_request = v.alarms & alarm::FULL_CHARGE_REQUEST != 0;
        let cap = capacity_ah(v);
        let common = match (slot, self.victron) {
            (1, _) => Some(frames::build_limits_frame_values(pack_10mv_to_dv(v.cvl_10mv), v.ccl_da, v.dcl_da, dvl_dv)),
            (2, hires) => Some(frames::build_soc_frame(&view, hires)),
            (3, _) => Some(measurements_frame(v, rt.avg_temperature)),
            _ => None,
        };
        if common.is_some() {
            return common;
        }
        let capacity = frame(frames::id::CAPACITY, [cap[0], cap[1], 0, 0, 0, 0, 0, 0]);
        if self.victron {
            Some(match slot {
                0 => {
                    victron::update_alarms(&mut self.alarms, &view);
                    frame(victron::id::ALARMS, self.alarms)
                }
                4 => frame(victron::id::MANUFACTURER, victron::MANUFACTURER),
                5 => {
                    let ver = crate::FW_VERSION;
                    let avail = available_ah(v);
                    frame(victron::id::BATTERY_INFO, [0, 0, ver[0], ver[1], avail[0], avail[1], 0, 0])
                }
                6 | 7 => victron::build_name_frame(secondary, (slot - 6) as usize),
                8 => modules_frame(v),
                9 => frames::build_cell_extremes_frame(&view, false),
                10..=13 => module_frame(v, slot - 10, CellIdStyle::Victron),
                14 => victron::build_energy_frame(&view),
                15 => capacity,
                victron::FRAMES if full_charge_request => victron::build_charge_request_frame(),
                16 | 19 => victron::build_connection_info_frame((slot == 19) as usize),
                17 | 18 => victron::build_serial_frame(secondary, (slot - 17) as usize),
                _ => return None,
            })
        } else {
            Some(match slot {
                0 => {
                    self.flags.update(&view);
                    if full_charge_request {
                        self.flags.request |= pylon::request::FULL_CHARGE;
                    }
                    let p = self.flags.protection;
                    frame(pylon::id::PROTECTION, [p[0], p[1], p[2], p[3], v.online, cap[0], cap[1], 0])
                }
                4 => pylon::build_request_frame(&self.flags),
                5 => frame(pylon::id::MANUFACTURER, pylon::MANUFACTURER),
                6 => pylon::build_alarms_frame(&self.flags),
                7 => modules_frame(v),
                8 => frames::build_cell_extremes_frame(&view, true),
                9..=12 => module_frame(v, slot - 9, CellIdStyle::Pylon),
                13 => capacity,
                _ => return None,
            })
        }
    }
}

// ---------------------------------------------------------------------------
// Status (Modbus 0xA010..) and writes from Modbus/BLE
// ---------------------------------------------------------------------------

/// Bits of [`Status::flags`].
pub mod flag {
    /// A block of this pack's was replaced by the master's (foreign, newer
    /// or conflicting; the heartbeat's CONFIG_FLAG).
    pub const CONFIG_REPLACED: u16 = 1 << 0;
    /// Another pack has this pack's NAME.
    pub const DUPLICATE_NAME: u16 = 1 << 1;
    /// This pack's block is not the master's (yet).
    pub const UNSYNCED: u16 = 1 << 2;
    /// No address is free (a 17th pack): silent on the bus.
    pub const CANNOT_CLAIM: u16 = 1 << 3;
    /// The block's inverter protocol differs from the one running: it
    /// takes over when this pack is not master (at once for a follower,
    /// else at the next start or master change).
    pub const PROTOCOL_PENDING: u16 = 1 << 4;
    /// Hears the inverter (0x305/0x307, stable).
    pub const INVERTER: u16 = 1 << 5;
}

/// Bits of [`Status::alarms`] (Modbus 0xA025): conditions to show the
/// user (Home Assistant).
pub mod alarm_bit {
    /// No address is free (a 17th pack): this pack stays silent on the bus
    /// while its FETs stay on, so the master does not count its current,
    /// capacity or SOC (the bank's limits err low, the safe direction).
    pub const CANNOT_CLAIM: u16 = 1 << 0;
    /// Another pack has this pack's NAME (the same UID and serial; kept
    /// until a restart), or two packs on the bus share one (while the bank
    /// holds its charge limit at 0 for it).
    pub const DUPLICATE_NAME: u16 = 1 << 1;
    /// The bank's charge current limit is 0 because every pack whose
    /// charge path is open charges through its current limiter and the
    /// limiter current (block field 12, 0xA03C) is not set.
    pub const LIMITED_ZERO: u16 = 1 << 3;
    /// The settings record could not be read at start-up and a bank was
    /// heard: a bank member for this run, nothing of it saved.
    pub const UNSAVED: u16 = 1 << 2;
    /// UART4 has carried only unreadable traffic for 5 minutes: the wrong
    /// baud here or on the PC, most likely (`comms::modbus::bus`; added by
    /// the Modbus read, not by the bank task).
    pub const UART4_UNREADABLE: u16 = 1 << 4;
    /// A pack was lost (past its grace) with its charge path open: the
    /// bank's charge limit is 0 until it is heard again, an update or a
    /// reset goes to it, or the bank restarts (`aggregate`).
    pub const LOST_PACK: u16 = 1 << 5;
}

/// The last settings write's result (Modbus 0xA020).
pub mod write_code {
    pub const NONE: u16 = 0;
    pub const PENDING: u16 = 1;
    pub const DONE: u16 = 2;
    pub const SUPERSEDED: u16 = 3;
    pub const REJECTED: u16 = 4;
    pub const TIMEOUT: u16 = 5;
    pub const BUSY: u16 = 6;
}

pub fn write_code_of(r: WriteResult) -> u16 {
    match r {
        WriteResult::Done { .. } => write_code::DONE,
        WriteResult::Superseded { .. } => write_code::SUPERSEDED,
        WriteResult::Rejected => write_code::REJECTED,
        WriteResult::Timeout => write_code::TIMEOUT,
        WriteResult::Busy => write_code::BUSY,
    }
}

/// The role code of Modbus 0xA010: 0 bank mode off.
pub fn role_code(r: Role) -> u16 {
    match r {
        Role::Listen => 1,
        Role::Follower => 2,
        Role::Candidate => 3,
        Role::Master => 4,
    }
}

/// What the CAN task in bank mode publishes (read by Modbus 0xA010..).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// Bank mode runs (read at start-up).
    pub on: bool,
    /// [`role_code`].
    pub role: u16,
    /// 0 none yet, 1-16, 0xFE cannot claim.
    pub address: u8,
    pub name: Name,
    /// The live master's address, 0 none.
    pub master: u8,
    pub online: u8,
    pub offline: u8,
    pub system_id: u32,
    pub epoch: u32,
    pub crc: u32,
    /// [`flag`].
    pub flags: u16,
    /// [`write_code`].
    pub write: u16,
    /// The bank's values (what the master sends): CVL 10 mV, CCL and DCL
    /// 0.1 A, SOC 0.1 %.
    pub cvl_10mv: u16,
    pub ccl_da: u16,
    pub dcl_da: u16,
    pub soc_permille: u16,
    /// The block's fields.
    pub fields: [u16; FIELDS],
    /// [`alarm_bit`].
    pub alarms: u16,
    /// The link: 0 CAN, 1 RS485 on UART4 (Modbus 0xA026).
    pub link: u16,
    /// RS485: 0 active, 1 error-passive, 2 bus-off, 3 blocked (no turn
    /// for two periods); bit 8 the transceiver's echo heard.
    pub link_state: u16,
    /// RS485: the error counter (+8 a collision, -1 a good echo).
    pub link_errors: u16,
    /// RS485: collisions of our bursts since the start (wrapping).
    pub link_collisions: u16,
    /// The address UART4's Modbus answers in bank mode (`comms::modbus`):
    /// with an RS485 link only once it has been held for 5 heartbeat
    /// periods (0 before), so two packs that both took one address in a
    /// bank's first seconds (it lasts a second or two, simulator) do not
    /// both answer the PC.
    pub modbus_address: u8,
}

pub static STATUS: Shared<Status> = Shared::new(Status {
    on: false,
    role: 0,
    address: 0,
    name: 0,
    master: 0,
    online: 0,
    offline: 0,
    system_id: 0,
    epoch: 0,
    crc: 0,
    flags: 0,
    write: 0,
    cvl_10mv: 0,
    ccl_da: 0,
    dcl_da: 0,
    soc_permille: 0,
    fields: [0; FIELDS],
    alarms: 0,
    link: 0,
    link_state: 0,
    link_errors: 0,
    link_collisions: 0,
    modbus_address: 0,
});

/// A settings write (block field, value) from Modbus or BLE, waiting for
/// the CAN task to hand it to the node (`Inputs::write`).
pub static WRITE: Shared<Option<(u8, u16)>> = Shared::new(None);

/// Queue a write for the node. False while one is still waiting.
pub fn queue_write(field: u8, value: u16) -> bool {
    let queued = WRITE.with(|w| {
        if w.is_some() {
            return false;
        }
        *w = Some((field, value));
        true
    });
    if queued {
        STATUS.with(|s| s.write = write_code::PENDING);
    }
    queued
}

/// A write the node would accept as far as this pack can tell: a field 1-11
/// whose value fits the block this pack holds (the master checks again).
pub fn write_ok(status: &Status, field: u8, value: u16) -> bool {
    let b = SystemBlock { system_id: status.system_id, epoch: status.epoch, fields: status.fields };
    b.with_field(field, value).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bank::aggregate::{aggregate, Caps, Extreme};
    use crate::bank::status::{HbRole, Heartbeat, PageData};
    use crate::bank::table::BankTable;
    use crate::comms::can::frames::tests::{c_config, c_runtime, hex};
    use crate::config::status_bits::{ambient, current, failure, temperature, voltage};

    fn own() -> OwnLimits {
        OwnLimits { cvl_10mv: 5520, ccl_da: 800, dcl_da: 800, full_charge_request: false }
    }

    fn running(rt: &mut BmsRuntimeState) {
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::CHARGE_FET | mosfet::DISCHARGE_FET;
    }

    /// The table of a bank of these packs, as the node keeps it.
    fn bank_of(packs: &[(u8, PackStatus)]) -> BankValues {
        let mut t = BankTable::new();
        for (addr, s) in packs {
            let hb = Heartbeat {
                role: HbRole::Follower,
                charge_on: s.charge_on,
                discharge_on: s.discharge_on,
                rank_name: *addr as u64,
                ..Heartbeat::default()
            };
            t.on_claim(0, *addr, *addr as u16, *addr as u64);
            t.on_heartbeat(0, *addr, *addr as u16, &hb);
            for p in [PageData::Limits(s.limits()), PageData::Meas(s.meas()), PageData::Cells(s.cells()), PageData::Temps(s.temps())] {
                t.on_page(0, *addr, *addr as u16, &p);
            }
        }
        aggregate(&t, 0, Caps::default())
    }

    #[test]
    fn the_pack_status_from_the_runtime() {
        let mut rt = c_runtime();
        running(&mut rt);
        rt.pack_current = -1234; // -12.34 A
        let s = pack_status(&rt, &c_config(), &own());
        assert_eq!((s.cvl_10mv, s.ccl_da, s.dcl_da), (5520, 800, 800));
        assert_eq!((s.voltage_10mv, s.current_da, s.soc_permille, s.soh_permille), (5309, -123, 750, 1000));
        // c_runtime: lowest cell 3310 at index 5, highest 3325 first at 4.
        assert_eq!((s.cell_min_mv, s.cell_min_idx, s.cell_max_mv, s.cell_max_idx), (3310, 5, 3325, 4));
        assert_eq!((s.temp_min_dc, s.temp_max_dc, s.temp_min_idx, s.temp_max_idx), (249, 253, 2, 1));
        assert_eq!(s.capacity_dah, 2000);
        assert!(s.charge_on && s.discharge_on);
        assert_eq!((s.alarms, s.protections), (0, 0));
        assert!(data_valid(&rt));
        // The three charge paths: full, limited (through the current
        // limiter), blocked.
        let path = |rt: &BmsRuntimeState| {
            let s = pack_status(rt, &c_config(), &own());
            (s.charge_on, s.charge_limited)
        };
        assert_eq!(path(&rt), (true, false), "full");
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::LIMITER_FET | mosfet::DISCHARGE_FET;
        assert_eq!(path(&rt), (true, true), "limited");
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::DISCHARGE_FET;
        assert_eq!(path(&rt), (false, false), "blocked");
        rt.failure_flags = failure::AFE;
        assert!(!data_valid(&rt));
    }

    /// Every runtime flag the 0x35A builder reads raises, through the bank's
    /// bits and back, the same Victron item at the same level.
    #[test]
    fn alarms_survive_the_round_trip_through_the_bank() {
        let flags: &[fn(&mut BmsRuntimeState)] = &[
            |r| r.voltage_flags = voltage::CELL_HIGH,
            |r| r.voltage_flags = voltage::PACK_HIGH,
            |r| r.voltage_flags = voltage::CELL_OVER_VOLTAGE,
            |r| r.voltage_flags = voltage::PACK_UNDER_VOLTAGE,
            |r| r.voltage_flags = voltage::CELL_LOW,
            |r| r.temperature_flags = temperature::DISCHARGE_HIGH,
            |r| r.temperature_flags = temperature::DISCHARGE_UNDER_TEMPERATURE,
            |r| r.temperature_flags = temperature::CHARGE_OVER_TEMPERATURE,
            |r| r.temperature_flags = temperature::CHARGE_LOW,
            |r| r.ambient_flags = ambient::MOSFET_OVER_TEMPERATURE,
            |r| r.ambient_flags = ambient::AMBIENT_LOW,
            |r| r.current_flags = current::DISCHARGE_OVER_CURRENT,
            |r| r.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY_LOCK,
            |r| r.current_flags = current::SHORT_CIRCUIT_LOCK,
            |r| r.current_flags = current::CHARGE_HIGH,
            |r| r.current_flags = current::ZERO_POINT_UNCALIBRATED,
            |r| r.failure_flags = failure::AFE,
            |r| r.failure_flags = failure::CELL_DIFFERENCE,
            |r| r.soc_balance_flags = soc_balance::CELL_DIFFERENCE_HIGH,
        ];
        for (k, set) in flags.iter().enumerate() {
            let mut follower = c_runtime();
            set(&mut follower);
            let (a, p) = alarm_bits(&follower);
            assert!(a | p != 0, "case {k}: no bank bit");
            let mut direct = victron::ALARMS_INIT;
            victron::update_alarms(&mut direct, &follower);
            // The master (no flags of its own) with the follower's bits.
            let mut master = c_runtime();
            set_flags(&mut master, a, p);
            let mut via_bank = victron::ALARMS_INIT;
            victron::update_alarms(&mut via_bank, &master);
            assert_eq!(via_bank, direct, "case {k}");
        }
    }

    /// One pack in bank mode sends the frames of today's single pack, apart
    /// from 0x374-0x377 (its address as the module; address 1 here), in
    /// both protocols.
    #[test]
    fn a_single_pack_bank_sends_the_single_pack_frames() {
        let mut rt = c_runtime();
        running(&mut rt);
        let cfg = c_config();
        let mut sec = crate::config::secondary::SECONDARY_DEFAULTS;
        sec[victron::SERIAL_OFFSET..victron::SERIAL_OFFSET + 8].copy_from_slice(b"SP05B240");
        let o = own();
        let v = bank_of(&[(1, pack_status(&rt, &cfg, &o))]);
        let limits = || frames::build_limits_frame_values(552, 800, 800, 464);
        for victron_mode in [true, false] {
            let mut b = BankFrames::new(if victron_mode { 5 } else { 0 });
            let mut alarms = victron::ALARMS_INIT;
            let mut flags = pylon::PylonFlags::default();
            let (_, slots) = b.timing();
            for slot in 0..slots {
                let got = b.frame(slot, &rt, &sec, &v, 464).unwrap();
                let want = if victron_mode {
                    if slot == 0 {
                        victron::update_alarms(&mut alarms, &rt);
                    }
                    victron::build_slot_frame(slot, &rt, &cfg, &sec, &alarms, limits).unwrap()
                } else {
                    if slot == 0 {
                        flags.update(&rt);
                    }
                    pylon::build_slot_frame(slot, &rt, &cfg, &flags, limits)
                };
                assert_eq!((got.id, got.data), (want.id, want.data), "victron {victron_mode} slot {slot}");
            }
        }
    }

    #[test]
    fn a_bank_of_three() {
        let cfg = c_config();
        let mut packs = [c_runtime(), c_runtime(), c_runtime()];
        for (k, rt) in packs.iter_mut().enumerate() {
            running(rt);
            rt.pack_current = 10_000; // 100 A each
            rt.pack_voltage = 5300 + 10 * k as u16;
        }
        packs[1].min_cell_voltage = 3200;
        packs[2].max_temperature = 3131; // 40.0 °C
        packs[2].mosfet_flags &= !mosfet::CHARGE_FET;
        packs[2].voltage_flags = voltage::CELL_OVER_VOLTAGE;
        let mut lim = [own(); 3];
        lim[1].ccl_da = 500;
        lim[2].full_charge_request = true;
        let st: Vec<(u8, PackStatus)> =
            (0..3).map(|k| (k as u8 + 3, pack_status(&packs[k], &cfg, &lim[k]))).collect();
        let v = bank_of(&st);
        assert_eq!((v.online, v.blocking_charge, v.n_charge), (3, 1, 2));
        assert_eq!(v.ccl_da, 1000, "2 packs with the charge FET on x the lowest CCL 50 A");
        assert_eq!(v.current_da, 3000);
        let mut b = BankFrames::new(5);
        let sec = crate::config::secondary::SECONDARY_DEFAULTS;
        let f = |b: &mut BankFrames, slot| b.frame(slot, &packs[0], &sec, &v, 464).unwrap();
        assert_eq!(f(&mut b, 1).data, hex("2802e8036009d001"), "CVL 55.2 V, CCL 100 A, DCL 3 x 80 A");
        assert_eq!(f(&mut b, 3).data[..4], [0xBE, 0x14, 0xB8, 0x0B], "53.10 V mean, 300.0 A");
        assert_eq!(f(&mut b, 8).data, [3, 0, 0, 0, 0, 0, 0, 0], "online 3, no blocking count (a GX alarm)");
        assert_eq!(&f(&mut b, 10).data, b"Pack-04#", "the lowest cell is in the pack at address 4");
        assert_eq!(&f(&mut b, 13).data, b"Pack-05#", "the highest temperature: address 5");
        assert_eq!(f(&mut b, 15).data[..2], 600u16.to_le_bytes(), "3 x 200 Ah");
        assert_eq!(f(&mut b, 16).id, victron::id::CHARGE_REQUEST, "one pack asks for a full charge");
        let a = f(&mut b, 0).data;
        assert_eq!(a[0] >> 2 & 3, 0b01, "a follower's cell over-voltage: the HighCellVoltage alarm");
        let mut p = BankFrames::new(0);
        let d = p.frame(0, &packs[0], &sec, &v, 464).unwrap().data;
        assert_eq!(d[4], 3, "Pylon 0x359: modules online");
        assert_eq!(p.frame(4, &packs[0], &sec, &v, 464).unwrap().data[0] & pylon::request::FULL_CHARGE, pylon::request::FULL_CHARGE);
    }

    #[test]
    fn large_banks_do_not_overflow() {
        let v = BankValues {
            current_da: 16 * 2000 * 10,
            capacity_dah: 16 * 2900,
            voltage_10mv: 5300,
            online: 16,
            cell_max: Extreme { value: 3400, addr: 16, index: 15 },
            ..BankValues::default()
        };
        assert_eq!(measurements_frame(&v, 2981).data[2..4], i16::MAX.to_le_bytes());
        assert_eq!(capacity_ah(&v), 4640u16.to_le_bytes());
        assert_eq!(&module_frame(&v, 1, CellIdStyle::Victron).data, b"Pack-10#");
        assert_eq!(&module_frame(&v, 1, CellIdStyle::Pylon).data[..4], b"0110");
    }

    #[test]
    fn the_name_and_a_fresh_block() {
        let mut sec = crate::config::secondary::SECONDARY_DEFAULTS;
        sec[victron::SERIAL_OFFSET..victron::SERIAL_OFFSET + 16].copy_from_slice(b"SP05B2401010042 ");
        let a = name_of([1, 2, 3], &sec);
        assert_ne!(a, name_of([1, 2, 4], &sec));
        sec[victron::SERIAL_OFFSET + 3] = b'X';
        assert_ne!(a, name_of([1, 2, 3], &sec));
        let dvcc = super::super::limits::dvcc_config(&c_config(), &crate::storage::settings::Settings::DEFAULT);
        let b = fresh_block(a, 0, 30, &dvcc);
        assert_eq!((b.epoch, b.fields[field::PROTOCOL as usize], b.fields[field::FULL_CHARGE_REQUEST_DAYS as usize]), (0, 0, 30));
        assert!(b.valid());
        // The pack's own DVCC targets, not the protocol's defaults (3650 mV).
        assert_eq!(b.fields[field::ABSORPTION_CELL_MV as usize], dvcc.max_cell_voltage_mv);
        assert_eq!(b.fields[field::TOP_CELL_TARGET_MV as usize], dvcc.top_cell_target_mv);
        // An index past C's table is entry 0; days out of bounds keep 15.
        let b = fresh_block(a, 99, 400, &dvcc);
        assert_eq!((b.fields[1], b.fields[2]), (0, 15));
    }

    #[test]
    fn writes_queue_one_at_a_time() {
        WRITE.set(None);
        assert!(queue_write(2, 30));
        assert!(!queue_write(2, 31));
        assert_eq!(STATUS.get().write, write_code::PENDING);
        assert_eq!(WRITE.with(|w| w.take()), Some((2, 30)));
        let s = Status { fields: crate::bank::sysconfig::DEFAULTS, ..Status::default() };
        assert!(write_ok(&s, field::FULL_CHARGE_REQUEST_DAYS, 30));
        assert!(!write_ok(&s, field::FULL_CHARGE_REQUEST_DAYS, 366));
        assert!(!write_ok(&s, field::FLOAT_CELL_MV, 3460), "float above absorption");
        assert!(!write_ok(&s, 0, 1), "the version is read only");
        STATUS.with(|s| s.write = 0);
    }
}

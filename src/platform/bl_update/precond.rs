//! The pack's preconditions for writing a bootloader slot: nothing may cut
//! the power or reset the MCU while the slot is written, and the firmware
//! must be in its normal run. A failed write is safe (stage 0 keeps the old
//! slot), but a write that has no reason to fail should not be started.
//!
//! Checked when the commit is taken (Modbus answers exception 04, the bits
//! in 0xB003) and again by the update task before every step of the write
//! (it stops the write, the old slot stays active).
//!
//! The voltage margins: the BMS runs from the pack. A cell or pack under
//! voltage protection switches the pack off after 60 s
//! (`power::shutdown::PowerState::off_checks`) and then powers it off. So
//! the lowest cell must be at or above the cell low-voltage *alarm*
//! (cfg+0x1E, factory 2900 mV) and at least [`CELL_MARGIN_MV`] above the
//! cell under-voltage *protection* (cfg+0x22, factory 2500 mV), whichever
//! is higher; the pack likewise (cfg+0x0E 46.40 V, cfg+0x12 43.20 V plus
//! [`CELL_MARGIN_MV`] per cell). The alarm level alone would do with sane
//! settings; the margin covers alarms set at or below the protection.

use crate::config::status_bits::{mosfet, request, shutdown, state, task, voltage};
use crate::config::types::{BmsConfig, BmsRuntimeState};

/// Above the under-voltage protection, per cell.
pub const CELL_MARGIN_MV: u16 = 100;
/// The lowest cell a reading can be (below: no reading, or a broken wire).
pub const CELL_PLAUSIBLE_MV: u16 = 1000;

/// The failing preconditions, one bit each (Modbus 0xB003 / 0xB00F).
pub mod bit {
    /// Safe mode (`platform::boot`): outputs off, Modbus only.
    pub const SAFE_MODE: u16 = 1 << 0;
    /// A power-off is requested or under way (0x1517, the shutdown
    /// sequence, `power::shutdown::POWER_OFF`).
    pub const POWER_OFF: u16 = 1 << 1;
    /// The pack is switched off (state 0x20) or its shutdown flags are set.
    pub const SHUTDOWN: u16 = 1 << 2;
    /// A Modbus reset is pending (0x1518, 0x1519).
    pub const RESET: u16 = 1 << 3;
    /// The lowest cell is below the margin (or not read yet).
    pub const CELL_LOW: u16 = 1 << 4;
    /// The pack voltage is below the margin (or not read yet).
    pub const PACK_LOW: u16 = 1 << 5;
    /// A latched fault that switches the pack off after 60 s: cell or pack
    /// under-voltage protection, any hardware failure (rt+0x69), the AFE
    /// not answering.
    pub const FAULT: u16 = 1 << 6;
    /// The start-up window is not over (rt+0x67 bit6): the pack may still
    /// switch itself off.
    pub const STARTING: u16 = 1 << 7;
    /// An update on the shared bus: an FC10 0x1518 / 0x1519 to any pack or
    /// the bootloader's frames, within 20 s (`comms::modbus::bus`).
    pub const BUS_UPDATE: u16 = 1 << 8;
    /// The power hold (PE9) is not driven high.
    pub const POWER_HOLD: u16 = 1 << 9;
    /// The task watchdog has stopped feeding (a supervised task stalled):
    /// the IWDG resets within seconds.
    pub const WATCHDOG: u16 = 1 << 10;
    /// The update task does not run (not started yet, or safe mode).
    pub const NO_TASK: u16 = 1 << 11;
}

/// The bits that come from the system, not from the runtime struct
/// (gathered by the update task, `hal`).
pub const SYSTEM_BITS: u16 =
    bit::SAFE_MODE | bit::POWER_OFF | bit::RESET | bit::BUS_UPDATE | bit::POWER_HOLD | bit::WATCHDOG | bit::NO_TASK;

/// The failing preconditions from the runtime state and config, together
/// with the system bits `system` (already failing ones, [`SYSTEM_BITS`]).
pub fn failing(rt: &BmsRuntimeState, cfg: &BmsConfig, system: u16) -> u16 {
    let mut f = system & SYSTEM_BITS;
    if rt.request_flags & request::POWER_OFF != 0 || rt.shutdown_command_state == 2 {
        f |= bit::POWER_OFF;
    }
    if rt.pack_state & state::SHUTDOWN != 0
        || rt.shutdown_flags & (shutdown::SHUTDOWN | shutdown::DEEP_SLEEP | shutdown::EXTERNAL_SWITCH_OFF) != 0
    {
        f |= bit::SHUTDOWN;
    }
    let (min_cell, pack) = (rt.min_cell_voltage, rt.pack_voltage);
    if min_cell < cell_floor_mv(cfg) || min_cell < CELL_PLAUSIBLE_MV {
        f |= bit::CELL_LOW;
    }
    if pack < pack_floor_10mv(cfg) {
        f |= bit::PACK_LOW;
    }
    if rt.voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) != 0
        || rt.failure_flags != 0
        || rt.task_flags & task::AFE_FAULT != 0
    {
        f |= bit::FAULT;
    }
    if rt.mosfet_flags & mosfet::STARTUP_COMPLETE == 0 {
        f |= bit::STARTING;
    }
    f
}

/// The lowest cell voltage a write starts with, mV.
pub fn cell_floor_mv(cfg: &BmsConfig) -> u16 {
    let (alarm, protection) = (cfg.cell_low_alarm_mv, cfg.cell_uv_protection_mv);
    alarm.max(protection.saturating_add(CELL_MARGIN_MV))
}

/// The lowest pack voltage a write starts with, 10 mV.
pub fn pack_floor_10mv(cfg: &BmsConfig) -> u16 {
    let (alarm, protection, cells) = (cfg.pack_low_alarm_10mv, cfg.pack_uv_protection_10mv, cfg.cells_in_series);
    let cells = cells.clamp(1, 16);
    alarm.max(protection.saturating_add(cells * CELL_MARGIN_MV / 10))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::defaults::C_FACTORY_PRIMARY;
    use crate::config::status_bits::failure;

    /// A healthy pack on the factory config: 16 x 3300 mV, running.
    fn healthy() -> (BmsRuntimeState, BmsConfig) {
        let cfg = crate::config::write::config_from_bytes(&C_FACTORY_PRIMARY);
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.min_cell_voltage = 3300;
        rt.pack_voltage = 5280;
        rt.pack_state = state::IDLE;
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE | mosfet::DISCHARGE_FET | mosfet::CHARGE_FET;
        (rt, cfg)
    }

    #[test]
    fn factory_floors() {
        let (_, cfg) = healthy();
        assert_eq!(cell_floor_mv(&cfg), 2900, "the cell low alarm (UV protection 2500 + 100 is lower)");
        assert_eq!(pack_floor_10mv(&cfg), 4640, "the pack low alarm (UV protection 43.20 V + 1.60 V is lower)");
    }

    #[test]
    fn healthy_pack_passes() {
        let (rt, cfg) = healthy();
        assert_eq!(failing(&rt, &cfg, 0), 0);
    }

    #[test]
    fn each_condition_fails_alone() {
        let (base, cfg) = healthy();
        let cases: [(&dyn Fn(&mut BmsRuntimeState), u16); 13] = [
            (&|r| r.request_flags |= request::POWER_OFF, bit::POWER_OFF),
            (&|r| r.shutdown_command_state = 2, bit::POWER_OFF),
            (&|r| r.pack_state = state::SHUTDOWN, bit::SHUTDOWN),
            (&|r| r.shutdown_flags |= shutdown::SHUTDOWN, bit::SHUTDOWN),
            (&|r| r.shutdown_flags |= shutdown::EXTERNAL_SWITCH_OFF, bit::SHUTDOWN),
            (&|r| r.min_cell_voltage = 2899, bit::CELL_LOW),
            (&|r| r.min_cell_voltage = 0, bit::CELL_LOW),
            (&|r| r.pack_voltage = 4639, bit::PACK_LOW),
            (&|r| r.voltage_flags |= voltage::CELL_UNDER_VOLTAGE, bit::FAULT),
            (&|r| r.voltage_flags |= voltage::PACK_UNDER_VOLTAGE, bit::FAULT),
            (&|r| r.failure_flags |= failure::WIRE_BREAK, bit::FAULT),
            (&|r| r.task_flags |= task::AFE_FAULT, bit::FAULT),
            (&|r| r.mosfet_flags &= !mosfet::STARTUP_COMPLETE, bit::STARTING),
        ];
        for (k, (f, want)) in cases.iter().enumerate() {
            let mut rt = base;
            f(&mut rt);
            assert_eq!(failing(&rt, &cfg, 0), *want, "case {k}");
        }
        // Alarms and protections that do not cut the power do not count.
        let mut rt = base;
        rt.voltage_flags = voltage::CELL_LOW | voltage::CELL_OVER_VOLTAGE;
        rt.current_flags = crate::config::status_bits::current::SHORT_CIRCUIT_LOCK;
        rt.min_cell_voltage = 2900;
        assert_eq!(failing(&rt, &cfg, 0), 0);
        // Maintenance mode (0x151A: state 1) is not a power-off.
        rt.shutdown_command_state = 1;
        assert_eq!(failing(&rt, &cfg, 0), 0);
    }

    #[test]
    fn system_bits_pass_through() {
        let (rt, cfg) = healthy();
        for b in 0..16 {
            let s = 1u16 << b;
            assert_eq!(failing(&rt, &cfg, s), s & SYSTEM_BITS, "bit {b}");
        }
    }

    #[test]
    fn margin_when_the_alarm_sits_at_the_protection() {
        let (mut rt, mut cfg) = healthy();
        cfg.cell_low_alarm_mv = 2500;
        cfg.cell_uv_protection_mv = 2500;
        cfg.pack_low_alarm_10mv = 4000;
        cfg.pack_uv_protection_10mv = 4000;
        assert_eq!(cell_floor_mv(&cfg), 2600);
        assert_eq!(pack_floor_10mv(&cfg), 4160);
        rt.min_cell_voltage = 2599;
        rt.pack_voltage = 4159;
        assert_eq!(failing(&rt, &cfg, 0), bit::CELL_LOW | bit::PACK_LOW);
    }
}

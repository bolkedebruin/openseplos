//! Byte offsets of the config and runtime structs, by name, for the code
//! that really works on the C bytes: the Modbus register and coil maps
//! (`comms::modbus`), the config page writes (`config::write`), the history
//! record (`storage::history`). Typed code, `alarms::Regs` included, uses
//! the struct fields.
//!
//! Each constant is the C offset, checked against the struct field it
//! names (`config::types`, audited in `TYPES_AUDIT.md`). The config names
//! follow BMS-Studio's captions (`ProtocolRtu.dat`, tables SPA/SFA).

use super::types::{BmsConfig, BmsRuntimeState};
use core::mem::offset_of;

/// Config offsets (C RAM 0x200032D0, flash page 0x0803E000).
pub mod cfg {
    use super::*;
    /// number of NTC sensors (default 4)
    pub const TEMP_SENSOR_COUNT: usize = offset_of!(BmsConfig, temp_sensor_count);
    const _: () = assert!(TEMP_SENSOR_COUNT == 0x00);
    /// max 16
    pub const CELLS_IN_SERIES: usize = offset_of!(BmsConfig, cells_in_series);
    const _: () = assert!(CELLS_IN_SERIES == 0x02);
    /// Battery high voltage recovery — pack high-V alarm clears below
    pub const PACK_HIGH_ALARM_RELEASE: usize = offset_of!(BmsConfig, pack_high_alarm_release_10mv);
    const _: () = assert!(PACK_HIGH_ALARM_RELEASE == 0x04);
    /// Battery high voltage alarm — pack high-V alarm above
    pub const PACK_HIGH_ALARM: usize = offset_of!(BmsConfig, pack_high_alarm_10mv);
    const _: () = assert!(PACK_HIGH_ALARM == 0x06);
    /// Battery over voltage recovery — pack OV protection clears below
    pub const PACK_OV_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, pack_ov_protection_release_10mv);
    const _: () = assert!(PACK_OV_PROTECTION_RELEASE == 0x08);
    /// Battery over voltage protection — pack OV protection above
    pub const PACK_OV_PROTECTION: usize = offset_of!(BmsConfig, pack_ov_protection_10mv);
    const _: () = assert!(PACK_OV_PROTECTION == 0x0A);
    /// Battery low voltage recovery — pack low-V alarm clears above
    pub const PACK_LOW_ALARM_RELEASE: usize = offset_of!(BmsConfig, pack_low_alarm_release_10mv);
    const _: () = assert!(PACK_LOW_ALARM_RELEASE == 0x0C);
    /// Battery low voltage alarm — pack low-V alarm below (also C's DVL)
    pub const PACK_LOW_ALARM: usize = offset_of!(BmsConfig, pack_low_alarm_10mv);
    const _: () = assert!(PACK_LOW_ALARM == 0x0E);
    /// Battery under voltage recovery — pack UV protection clears above
    pub const PACK_UV_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, pack_uv_protection_release_10mv);
    const _: () = assert!(PACK_UV_PROTECTION_RELEASE == 0x10);
    /// Battery under voltage protection — pack UV protection below
    pub const PACK_UV_PROTECTION: usize = offset_of!(BmsConfig, pack_uv_protection_10mv);
    const _: () = assert!(PACK_UV_PROTECTION == 0x12);
    /// Cell high voltage recovery — cell high-V alarm clears below
    pub const CELL_HIGH_ALARM_RELEASE: usize = offset_of!(BmsConfig, cell_high_alarm_release_mv);
    const _: () = assert!(CELL_HIGH_ALARM_RELEASE == 0x14);
    /// Cell high voltage alarm — cell high-V alarm above
    pub const CELL_HIGH_ALARM: usize = offset_of!(BmsConfig, cell_high_alarm_mv);
    const _: () = assert!(CELL_HIGH_ALARM == 0x16);
    /// Cell over voltage recovery — cell OV protection clears below
    pub const CELL_OV_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, cell_ov_protection_release_mv);
    const _: () = assert!(CELL_OV_PROTECTION_RELEASE == 0x18);
    /// Cell over voltage protection — cell OV protection above; <4100 = LiFePO4
    pub const CELL_OV_PROTECTION: usize = offset_of!(BmsConfig, cell_ov_protection_mv);
    const _: () = assert!(CELL_OV_PROTECTION == 0x1A);
    /// Cell low voltage recovery — cell low-V alarm clears above
    pub const CELL_LOW_ALARM_RELEASE: usize = offset_of!(BmsConfig, cell_low_alarm_release_mv);
    const _: () = assert!(CELL_LOW_ALARM_RELEASE == 0x1C);
    /// Cell low voltage alarm — cell low-V alarm below
    pub const CELL_LOW_ALARM: usize = offset_of!(BmsConfig, cell_low_alarm_mv);
    const _: () = assert!(CELL_LOW_ALARM == 0x1E);
    /// Cell under voltage recovery — cell UV protection clears above
    pub const CELL_UV_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, cell_uv_protection_release_mv);
    const _: () = assert!(CELL_UV_PROTECTION_RELEASE == 0x20);
    /// Cell under voltage protection — cell UV protection below
    pub const CELL_UV_PROTECTION: usize = offset_of!(BmsConfig, cell_uv_protection_mv);
    const _: () = assert!(CELL_UV_PROTECTION == 0x22);
    /// Cell under voltage failure — min cell below it: discharge-MOSFET failure (0x0800D1A2), ends the UV override (0x0800E944); 2000
    pub const CELL_UV_FAILURE: usize = offset_of!(BmsConfig, cell_uv_failure_mv);
    const _: () = assert!(CELL_UV_FAILURE == 0x24);
    /// Cell diff pressure protection — cell spread above it latches failure 0x69 bit4 (0x0800D0F2); 200
    pub const CELL_DIFF_FAILURE: usize = offset_of!(BmsConfig, cell_diff_failure_mv);
    const _: () = assert!(CELL_DIFF_FAILURE == 0x26);
    /// Diff pressure protection recovery — unlatched below it; 100
    pub const CELL_DIFF_FAILURE_RELEASE: usize = offset_of!(BmsConfig, cell_diff_failure_release_mv);
    const _: () = assert!(CELL_DIFF_FAILURE_RELEASE == 0x28);
    /// 0x64 bit0 released below (0x0800E1D8); 103
    pub const CHARGE_CURRENT_ALARM_RELEASE: usize = offset_of!(BmsConfig, charge_current_alarm_release_a);
    const _: () = assert!(CHARGE_CURRENT_ALARM_RELEASE == 0x2A);
    /// 0x64 bit0 set at or above; 105
    pub const CHARGE_CURRENT_ALARM: usize = offset_of!(BmsConfig, charge_current_alarm_a);
    const _: () = assert!(CHARGE_CURRENT_ALARM == 0x2C);
    /// charge OC protection 0x64 bit1 (0x0800E050); 110
    pub const CHARGE_OC: usize = offset_of!(BmsConfig, charge_oc_a);
    const _: () = assert!(CHARGE_OC == 0x2E);
    /// 100 ms ticks; 100
    pub const CHARGE_OC_DELAY: usize = offset_of!(BmsConfig, charge_oc_delay_ticks);
    const _: () = assert!(CHARGE_OC_DELAY == 0x30);
    /// 1 ms check, 0x64 bit2 (0x0801189C, `fast_oc`); 200
    pub const SECONDARY_CHARGE_OC: usize = offset_of!(BmsConfig, secondary_charge_oc_a);
    const _: () = assert!(SECONDARY_CHARGE_OC == 0x32);
    /// ms; 300
    pub const SECONDARY_CHARGE_OC_DELAY: usize = offset_of!(BmsConfig, secondary_charge_oc_delay_ms);
    const _: () = assert!(SECONDARY_CHARGE_OC_DELAY == 0x34);
    /// 0x64 bit3 released above (0x0800E1D8); -103
    pub const DISCHARGE_CURRENT_ALARM_RELEASE: usize = offset_of!(BmsConfig, discharge_current_alarm_release_a);
    const _: () = assert!(DISCHARGE_CURRENT_ALARM_RELEASE == 0x36);
    /// 0x64 bit3 set at or below; -105
    pub const DISCHARGE_CURRENT_ALARM: usize = offset_of!(BmsConfig, discharge_current_alarm_a);
    const _: () = assert!(DISCHARGE_CURRENT_ALARM == 0x38);
    /// discharge OC protection 0x64 bit4 (0x0800E418); -110
    pub const DISCHARGE_OC: usize = offset_of!(BmsConfig, discharge_oc_a);
    const _: () = assert!(DISCHARGE_OC == 0x3A);
    /// 100 ms ticks; 100
    pub const DISCHARGE_OC_DELAY: usize = offset_of!(BmsConfig, discharge_oc_delay_ticks);
    const _: () = assert!(DISCHARGE_OC_DELAY == 0x3C);
    /// 1 ms check, 0x64 bit5 (0x0801189C); -250 (rt+0x98 tops out at +-320 A)
    pub const SECONDARY_DISCHARGE_OC: usize = offset_of!(BmsConfig, secondary_discharge_oc_a);
    const _: () = assert!(SECONDARY_DISCHARGE_OC == 0x3E);
    /// ms; 300
    pub const SECONDARY_DISCHARGE_OC_DELAY: usize = offset_of!(BmsConfig, secondary_discharge_oc_delay_ms);
    const _: () = assert!(SECONDARY_DISCHARGE_OC_DELAY == 0x40);
    /// Output short-circuit protection
    pub const SHORT_CIRCUIT: usize = offset_of!(BmsConfig, short_circuit_a);
    const _: () = assert!(SHORT_CIRCUIT == 0x42);
    /// Output short-circuit delay
    pub const SHORT_CIRCUIT_DELAY: usize = offset_of!(BmsConfig, short_circuit_delay_us);
    const _: () = assert!(SHORT_CIRCUIT_DELAY == 0x44);
    /// OC/SC protections auto-release after it (0x0800E050 / 0x0800E418); 600 = 60 s
    pub const OC_RELEASE_DELAY: usize = offset_of!(BmsConfig, oc_release_delay_ticks);
    const _: () = assert!(OC_RELEASE_DELAY == 0x46);
    /// releases before a lock (0x08019D14 / 0x08019DCC); 5
    pub const OC_LOCK_COUNT: usize = offset_of!(BmsConfig, oc_lock_count);
    const _: () = assert!(OC_LOCK_COUNT == 0x48);
    /// charge through the current limiter this long (0x0800DC30); 3000
    pub const LIMITER_ON: usize = offset_of!(BmsConfig, limiter_on_ticks);
    const _: () = assert!(LIMITER_ON == 0x4A);
    /// current-limit request at or above (0x0800E050, 0x200000F2 bit0); 100
    pub const LIMITER_CURRENT: usize = offset_of!(BmsConfig, limiter_current_a);
    const _: () = assert!(LIMITER_CURRENT == 0x4C);
    /// 100 ms ticks; 10
    pub const LIMITER_DELAY: usize = offset_of!(BmsConfig, limiter_delay_ticks);
    const _: () = assert!(LIMITER_DELAY == 0x4E);
    /// Float charge locking voltage — per cell: rt+0x65 bit4 while charging above it (0x0800E1D8); 3500
    pub const FLOAT_LOCK: usize = offset_of!(BmsConfig, float_lock_mv);
    const _: () = assert!(FLOAT_LOCK == 0x50);
    /// Float charge release voltage — released below it; 3400
    pub const FLOAT_RELEASE: usize = offset_of!(BmsConfig, float_release_mv);
    const _: () = assert!(FLOAT_RELEASE == 0x52);
    /// Float charge locking current
    pub const FLOAT_LOCK_CURRENT: usize = offset_of!(BmsConfig, float_lock_current);
    const _: () = assert!(FLOAT_LOCK_CURRENT == 0x54);
    /// Short-circuit precharge completion rate
    pub const SHORT_CIRCUIT_PRECHARGE_RATE: usize = offset_of!(BmsConfig, short_circuit_precharge_rate);
    const _: () = assert!(SHORT_CIRCUIT_PRECHARGE_RATE == 0x56);
    /// 0x132C "Normal precharge completion rate" (800)
    pub const NORMAL_PRECHARGE_RATE: usize = offset_of!(BmsConfig, normal_precharge_rate_permille);
    const _: () = assert!(NORMAL_PRECHARGE_RATE == 0x58);
    /// 0x132D "Abnormal precharge completion rate" (200)
    pub const ABNORMAL_PRECHARGE_RATE: usize = offset_of!(BmsConfig, abnormal_precharge_rate_permille);
    const _: () = assert!(ABNORMAL_PRECHARGE_RATE == 0x5A);
    /// 0x132E "Precharge over time" (30 = 3 s; C 0x0801058C counts it in 100 ms steps)
    pub const PRECHARGE_TIMEOUT: usize = offset_of!(BmsConfig, precharge_timeout_100ms);
    const _: () = assert!(PRECHARGE_TIMEOUT == 0x5C);
    /// Charge high temperature recovery — Kelvin×10
    pub const CHARGE_TEMP_HIGH_ALARM_RELEASE: usize = offset_of!(BmsConfig, charge_temp_high_alarm_release);
    const _: () = assert!(CHARGE_TEMP_HIGH_ALARM_RELEASE == 0x5E);
    /// Charge high temperature alarm
    pub const CHARGE_TEMP_HIGH_ALARM: usize = offset_of!(BmsConfig, charge_temp_high_alarm);
    const _: () = assert!(CHARGE_TEMP_HIGH_ALARM == 0x60);
    /// Charge over temperature recovery
    pub const CHARGE_OT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, charge_ot_protection_release);
    const _: () = assert!(CHARGE_OT_PROTECTION_RELEASE == 0x62);
    /// Charge over temperature protection
    pub const CHARGE_OT_PROTECTION: usize = offset_of!(BmsConfig, charge_ot_protection);
    const _: () = assert!(CHARGE_OT_PROTECTION == 0x64);
    /// Charge low temperature recovery
    pub const CHARGE_TEMP_LOW_ALARM_RELEASE: usize = offset_of!(BmsConfig, charge_temp_low_alarm_release);
    const _: () = assert!(CHARGE_TEMP_LOW_ALARM_RELEASE == 0x66);
    /// Charge low temperature alarm
    pub const CHARGE_TEMP_LOW_ALARM: usize = offset_of!(BmsConfig, charge_temp_low_alarm);
    const _: () = assert!(CHARGE_TEMP_LOW_ALARM == 0x68);
    /// Charge under temperature recovery
    pub const CHARGE_UT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, charge_ut_protection_release);
    const _: () = assert!(CHARGE_UT_PROTECTION_RELEASE == 0x6A);
    /// Charge under temperature protection
    pub const CHARGE_UT_PROTECTION: usize = offset_of!(BmsConfig, charge_ut_protection);
    const _: () = assert!(CHARGE_UT_PROTECTION == 0x6C);
    /// Discharge high temperature recovery
    pub const DISCHARGE_TEMP_HIGH_ALARM_RELEASE: usize = offset_of!(BmsConfig, discharge_temp_high_alarm_release);
    const _: () = assert!(DISCHARGE_TEMP_HIGH_ALARM_RELEASE == 0x6E);
    /// Discharge high temperature alarm
    pub const DISCHARGE_TEMP_HIGH_ALARM: usize = offset_of!(BmsConfig, discharge_temp_high_alarm);
    const _: () = assert!(DISCHARGE_TEMP_HIGH_ALARM == 0x70);
    /// Discharge over temperature recovery
    pub const DISCHARGE_OT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, discharge_ot_protection_release);
    const _: () = assert!(DISCHARGE_OT_PROTECTION_RELEASE == 0x72);
    /// Discharge over temperature protection
    pub const DISCHARGE_OT_PROTECTION: usize = offset_of!(BmsConfig, discharge_ot_protection);
    const _: () = assert!(DISCHARGE_OT_PROTECTION == 0x74);
    /// Discharge low temperature recovery
    pub const DISCHARGE_TEMP_LOW_ALARM_RELEASE: usize = offset_of!(BmsConfig, discharge_temp_low_alarm_release);
    const _: () = assert!(DISCHARGE_TEMP_LOW_ALARM_RELEASE == 0x76);
    /// Discharge low temperature alarm
    pub const DISCHARGE_TEMP_LOW_ALARM: usize = offset_of!(BmsConfig, discharge_temp_low_alarm);
    const _: () = assert!(DISCHARGE_TEMP_LOW_ALARM == 0x78);
    /// Discharge under temperature recovery
    pub const DISCHARGE_UT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, discharge_ut_protection_release);
    const _: () = assert!(DISCHARGE_UT_PROTECTION_RELEASE == 0x7A);
    /// Discharge under temperature protection
    pub const DISCHARGE_UT_PROTECTION: usize = offset_of!(BmsConfig, discharge_ut_protection);
    const _: () = assert!(DISCHARGE_UT_PROTECTION == 0x7C);
    /// High ambient temperature recovery
    pub const AMBIENT_TEMP_HIGH_ALARM_RELEASE: usize = offset_of!(BmsConfig, ambient_temp_high_alarm_release);
    const _: () = assert!(AMBIENT_TEMP_HIGH_ALARM_RELEASE == 0x7E);
    /// High ambient temperature alarm
    pub const AMBIENT_TEMP_HIGH_ALARM: usize = offset_of!(BmsConfig, ambient_temp_high_alarm);
    const _: () = assert!(AMBIENT_TEMP_HIGH_ALARM == 0x80);
    /// Over ambient temperature recovery
    pub const AMBIENT_OT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, ambient_ot_protection_release);
    const _: () = assert!(AMBIENT_OT_PROTECTION_RELEASE == 0x82);
    /// Over ambient temperature protection
    pub const AMBIENT_OT_PROTECTION: usize = offset_of!(BmsConfig, ambient_ot_protection);
    const _: () = assert!(AMBIENT_OT_PROTECTION == 0x84);
    /// Low ambient temperature recovery
    pub const AMBIENT_TEMP_LOW_ALARM_RELEASE: usize = offset_of!(BmsConfig, ambient_temp_low_alarm_release);
    const _: () = assert!(AMBIENT_TEMP_LOW_ALARM_RELEASE == 0x86);
    /// Low ambient temperature alarm
    pub const AMBIENT_TEMP_LOW_ALARM: usize = offset_of!(BmsConfig, ambient_temp_low_alarm);
    const _: () = assert!(AMBIENT_TEMP_LOW_ALARM == 0x88);
    /// Under ambient temperature recovery
    pub const AMBIENT_UT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, ambient_ut_protection_release);
    const _: () = assert!(AMBIENT_UT_PROTECTION_RELEASE == 0x8A);
    /// Under ambient temperature protection
    pub const AMBIENT_UT_PROTECTION: usize = offset_of!(BmsConfig, ambient_ut_protection);
    const _: () = assert!(AMBIENT_UT_PROTECTION == 0x8C);
    /// Power high temperature recovery — Kelvin×10
    pub const MOSFET_TEMP_HIGH_ALARM_RELEASE: usize = offset_of!(BmsConfig, mosfet_temp_high_alarm_release);
    const _: () = assert!(MOSFET_TEMP_HIGH_ALARM_RELEASE == 0x8E);
    /// Power high temperature alarm
    pub const MOSFET_TEMP_HIGH_ALARM: usize = offset_of!(BmsConfig, mosfet_temp_high_alarm);
    const _: () = assert!(MOSFET_TEMP_HIGH_ALARM == 0x90);
    /// Power over temperature recovery
    pub const MOSFET_OT_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, mosfet_ot_protection_release);
    const _: () = assert!(MOSFET_OT_PROTECTION_RELEASE == 0x92);
    /// Power over temperature protection
    pub const MOSFET_OT_PROTECTION: usize = offset_of!(BmsConfig, mosfet_ot_protection);
    const _: () = assert!(MOSFET_OT_PROTECTION == 0x94);
    /// Temperature regulate stop
    pub const TEMP_REGULATE_OFF: usize = offset_of!(BmsConfig, temp_regulate_off);
    const _: () = assert!(TEMP_REGULATE_OFF == 0x96);
    /// Temperature regulate open
    pub const TEMP_REGULATE_ON: usize = offset_of!(BmsConfig, temp_regulate_on);
    const _: () = assert!(TEMP_REGULATE_ON == 0x98);
    /// ambient above: no balancing (3 K hysteresis)
    pub const BALANCE_TEMP_HIGH: usize = offset_of!(BmsConfig, balance_temp_high_k10);
    const _: () = assert!(BALANCE_TEMP_HIGH == 0x9A);
    /// ambient below: no balancing
    pub const BALANCE_TEMP_LOW: usize = offset_of!(BmsConfig, balance_temp_low_k10);
    const _: () = assert!(BALANCE_TEMP_LOW == 0x9C);
    /// BMS-Studio 0x134F "Static equalization timing" (h)
    pub const STATIC_BALANCE_TIME: usize = offset_of!(BmsConfig, static_balance_time_h);
    const _: () = assert!(STATIC_BALANCE_TIME == 0x9E);
    /// a cell balances only above this (C 0x0800D878)
    pub const BALANCE_START: usize = offset_of!(BmsConfig, balance_start_mv);
    const _: () = assert!(BALANCE_START == 0xA0);
    /// Equalization open difference pressure — mV spread that starts balancing (rt+0x68 bit5)
    pub const BALANCE_OPEN_DIFF: usize = offset_of!(BmsConfig, balance_open_diff_mv);
    const _: () = assert!(BALANCE_OPEN_DIFF == 0xA2);
    /// Equalization stop difference pressure — mV a cell must be above the lowest (C 0x0800D878)
    pub const BALANCE_STOP_DIFF: usize = offset_of!(BmsConfig, balance_stop_diff_mv);
    const _: () = assert!(BALANCE_STOP_DIFF == 0xA4);
    /// Power supply SOC — Kelvin×10
    pub const FULL_RELEASE_SOC: usize = offset_of!(BmsConfig, full_release_soc);
    const _: () = assert!(FULL_RELEASE_SOC == 0xA6);
    /// SOC low recovery — permille
    pub const SOC_LOW_ALARM_RELEASE: usize = offset_of!(BmsConfig, soc_low_alarm_release);
    const _: () = assert!(SOC_LOW_ALARM_RELEASE == 0xA8);
    /// SOC low alarm
    pub const SOC_LOW_ALARM: usize = offset_of!(BmsConfig, soc_low_alarm);
    const _: () = assert!(SOC_LOW_ALARM == 0xAA);
    /// SOC protection recovery
    pub const SOC_LOW_PROTECTION_RELEASE: usize = offset_of!(BmsConfig, soc_low_protection_release);
    const _: () = assert!(SOC_LOW_PROTECTION_RELEASE == 0xAC);
    /// SOC low protection
    pub const SOC_LOW_PROTECTION: usize = offset_of!(BmsConfig, soc_low_protection);
    const _: () = assert!(SOC_LOW_PROTECTION == 0xAE);
    /// Ah × 100 (200Ah = 20000)
    pub const RATED_CAPACITY: usize = offset_of!(BmsConfig, rated_capacity_ah100);
    const _: () = assert!(RATED_CAPACITY == 0xB0);
    /// Ah × 100
    pub const CHARGE_CAPACITY: usize = offset_of!(BmsConfig, charge_capacity_ah100);
    const _: () = assert!(CHARGE_CAPACITY == 0xB2);
    /// live remaining capacity (C refreshes it from EEPROM
    pub const REMAINING_CAPACITY: usize = offset_of!(BmsConfig, remaining_capacity_ah100);
    const _: () = assert!(REMAINING_CAPACITY == 0xB4);
    /// BMS-Studio 0x135B "Stand-by time" (h), factory 48
    pub const STANDBY_TIME: usize = offset_of!(BmsConfig, standby_time_h);
    const _: () = assert!(STANDBY_TIME == 0xB6);
    /// Forced output delay — UV-protection override window, 100 ms ticks (0x0800E944); 60
    pub const FORCED_OUTPUT_DELAY: usize = offset_of!(BmsConfig, forced_output_delay);
    const _: () = assert!(FORCED_OUTPUT_DELAY == 0xB8);
    /// Forced output split — RTC wake interval of the UV Stop-mode sleep (0x080142E0, clamped to 255; unit not checked); 240
    pub const FORCED_OUTPUT_SPLIT: usize = offset_of!(BmsConfig, forced_output_split);
    const _: () = assert!(FORCED_OUTPUT_SPLIT == 0xBA);
    /// Number of forced output — override windows before giving up (rt+0x8E, 0x0800E944); 10
    pub const FORCED_OUTPUT_MAX_COUNT: usize = offset_of!(BmsConfig, forced_output_max_count);
    const _: () = assert!(FORCED_OUTPUT_MAX_COUNT == 0xBC);
    /// wire-drop compensation cell, 0..7 (0x0800C510, `cell_filter`)
    pub const COMP_CELL_LO: usize = offset_of!(BmsConfig, comp_cell_lo);
    const _: () = assert!(COMP_CELL_LO == 0xBE);
    /// its resistance, mOhm (not the chemistry: that is cfg+0x1A)
    pub const COMP_RES_LO_MOHM: usize = offset_of!(BmsConfig, comp_res_lo_mohm);
    const _: () = assert!(COMP_RES_LO_MOHM == 0xC0);
    /// second compensation cell, 8..15
    pub const COMP_CELL_HI: usize = offset_of!(BmsConfig, comp_cell_hi);
    const _: () = assert!(COMP_CELL_HI == 0xC2);
    /// its resistance, mOhm
    pub const COMP_RES_HI_MOHM: usize = offset_of!(BmsConfig, comp_res_hi_mohm);
    const _: () = assert!(COMP_RES_HI_MOHM == 0xC4);
    /// Cell diff pressure alarm — cell difference alarm (rt+0x66 bit4) above this, mV (C 0x0800DAEC)
    pub const CELL_DIFF_ALARM: usize = offset_of!(BmsConfig, cell_diff_alarm_mv);
    const _: () = assert!(CELL_DIFF_ALARM == 0xC6);
    /// Diff pressure alarm recovery — released below this, mV (C 0x0800DB02)
    pub const CELL_DIFF_ALARM_RELEASE: usize = offset_of!(BmsConfig, cell_diff_alarm_release_mv);
    const _: () = assert!(CELL_DIFF_ALARM_RELEASE == 0xC8);
    /// CAN CVL source (5760 = 57.6 V; BMS-Studio #102)
    pub const CHARGE_REQUEST_VOLTAGE: usize = offset_of!(BmsConfig, charge_request_voltage_10mv);
    const _: () = assert!(CHARGE_REQUEST_VOLTAGE == 0xCA);
    /// CCL cap, A (80; #103), compute_charge_discharge_limits input
    pub const CHARGE_REQUEST_CURRENT: usize = offset_of!(BmsConfig, charge_request_current_a);
    const _: () = assert!(CHARGE_REQUEST_CURRENT == 0xCC);
    /// DCL, A stored negative (-80; #104)
    pub const DISCHARGE_REQUEST_CURRENT: usize = offset_of!(BmsConfig, discharge_request_current_a);
    const _: () = assert!(DISCHARGE_REQUEST_CURRENT == 0xCE);
    /// CAN/RS485 protocol selection
    pub const PROTOCOL_INDEX: usize = offset_of!(BmsConfig, protocol_index);
    const _: () = assert!(PROTOCOL_INDEX == 0xD0);
    /// with cfg+0xDC bit7: the current temperature coefficient, ppm/K (current::temp_comp_ppm)
    pub const CURRENT_TEMP_COEFF: usize = offset_of!(BmsConfig, current_temp_coeff);
    const _: () = assert!(CURRENT_TEMP_COEFF == 0xD2);
    /// enables of the rt+0x61 voltage alarms/protections
    pub const VOLTAGE_SWITCHES: usize = offset_of!(BmsConfig, voltage_switches);
    const _: () = assert!(VOLTAGE_SWITCHES == 0xD4);
    /// enables of the rt+0x62 cell temperature alarms/protections
    pub const CELL_TEMP_SWITCHES: usize = offset_of!(BmsConfig, cell_temp_switches);
    const _: () = assert!(CELL_TEMP_SWITCHES == 0xD5);
    /// ambient/power temperature, cell heating, cell voltage fault
    pub const AMBIENT_TEMP_SWITCHES: usize = offset_of!(BmsConfig, ambient_temp_switches);
    const _: () = assert!(AMBIENT_TEMP_SWITCHES == 0xD6);
    /// bit1 heat dissipation, bit2 LED idle display
    pub const EXTRA_SWITCHES: usize = offset_of!(BmsConfig, extra_switches);
    const _: () = assert!(EXTRA_SWITCHES == 0xD7);
    /// current alarms/protections, short circuit
    pub const CURRENT_SWITCHES: usize = offset_of!(BmsConfig, current_switches);
    const _: () = assert!(CURRENT_SWITCHES == 0xD8);
    /// short-circuit/inverse-current/secondary OC locks, float lock, zero calibration
    pub const LOCK_SWITCHES: usize = offset_of!(BmsConfig, lock_switches);
    const _: () = assert!(LOCK_SWITCHES == 0xD9);
    /// SOC alarm/protection, intermittent charge, external switch, standby sleep, history, current limiter
    pub const FUNCTION_SWITCHES: usize = offset_of!(BmsConfig, function_switches);
    const _: () = assert!(FUNCTION_SWITCHES == 0xDA);
    /// balancing
    pub const BALANCE_SWITCHES: usize = offset_of!(BmsConfig, balance_switches);
    const _: () = assert!(BALANCE_SWITCHES == 0xDB);
    /// buzzer, LCD, forced output, UV recover, aerosol, current temperature compensation
    pub const SYSTEM_SWITCHES: usize = offset_of!(BmsConfig, system_switches);
    const _: () = assert!(SYSTEM_SWITCHES == 0xDC);
    pub const FAILURE_SWITCHES: usize = offset_of!(BmsConfig, failure_switches);
    const _: () = assert!(FAILURE_SWITCHES == 0xDD);
}

/// Runtime offsets (C RAM 0x200033C0). The status bytes are named after
/// their `crate::config::status_bits` modules (some struct field names are older).
pub mod rt {
    use super::*;
    /// 10 mV
    pub const PACK_VOLTAGE: usize = offset_of!(BmsRuntimeState, pack_voltage);
    const _: () = assert!(PACK_VOLTAGE == 0x00);
    /// 10 mA, + = charge
    pub const PACK_CURRENT: usize = offset_of!(BmsRuntimeState, pack_current);
    const _: () = assert!(PACK_CURRENT == 0x02);
    /// Ah×100 (BMS-Studio 0x1002 "Remaining capacity")
    pub const REMAINING_CAPACITY: usize = offset_of!(BmsRuntimeState, remaining_capacity_ah100);
    const _: () = assert!(REMAINING_CAPACITY == 0x04);
    /// Ah×100 (0x1003 "Total capacity")
    pub const FULL_CAPACITY: usize = offset_of!(BmsRuntimeState, full_capacity_ah100);
    const _: () = assert!(FULL_CAPACITY == 0x06);
    /// total discharge, 10 Ah (BMS-Studio "Total discharge capacity")
    pub const TOTAL_DISCHARGE: usize = offset_of!(BmsRuntimeState, total_discharge_10ah);
    const _: () = assert!(TOTAL_DISCHARGE == 0x08);
    /// 0.1 %
    pub const SOC: usize = offset_of!(BmsRuntimeState, soc_permille);
    const _: () = assert!(SOC == 0x0A);
    /// 0.1 %
    pub const SOH: usize = offset_of!(BmsRuntimeState, soh_permille);
    const _: () = assert!(SOH == 0x0C);
    /// equivalent full cycles from the total discharge ("Cycle times",
    /// soc::soh::equivalent_cycles; C counts 1.25 x)
    pub const CYCLES: usize = offset_of!(BmsRuntimeState, cycles);
    const _: () = assert!(CYCLES == 0x0E);
    /// mV
    pub const AVG_CELL_VOLTAGE: usize = offset_of!(BmsRuntimeState, avg_cell_voltage);
    const _: () = assert!(AVG_CELL_VOLTAGE == 0x10);
    /// 0.1 K, average of cell NTCs
    pub const AVG_TEMPERATURE: usize = offset_of!(BmsRuntimeState, avg_temperature);
    const _: () = assert!(AVG_TEMPERATURE == 0x12);
    /// mV
    pub const MAX_CELL_VOLTAGE: usize = offset_of!(BmsRuntimeState, max_cell_voltage);
    const _: () = assert!(MAX_CELL_VOLTAGE == 0x14);
    /// mV
    pub const MIN_CELL_VOLTAGE: usize = offset_of!(BmsRuntimeState, min_cell_voltage);
    const _: () = assert!(MIN_CELL_VOLTAGE == 0x16);
    /// 0.1 K
    pub const MAX_TEMPERATURE: usize = offset_of!(BmsRuntimeState, max_temperature);
    const _: () = assert!(MAX_TEMPERATURE == 0x18);
    /// 0.1 K
    pub const MIN_TEMPERATURE: usize = offset_of!(BmsRuntimeState, min_temperature);
    const _: () = assert!(MIN_TEMPERATURE == 0x1A);
    /// BMS-Studio "System events"; never written in C
    pub const SYSTEM_EVENTS: usize = offset_of!(BmsRuntimeState, system_events);
    const _: () = assert!(SYSTEM_EVENTS == 0x1C);
    /// A, = -(cfg+0xCE) (positive for -80 A config)
    pub const DISCHARGE_CURRENT_LIMIT: usize = offset_of!(BmsRuntimeState, discharge_current_limit);
    const _: () = assert!(DISCHARGE_CURRENT_LIMIT == 0x1E);
    /// A, = min(derating curve, cfg+0xCC)
    pub const CHARGE_CURRENT_LIMIT: usize = offset_of!(BmsRuntimeState, charge_current_limit);
    const _: () = assert!(CHARGE_CURRENT_LIMIT == 0x20);
    /// output voltage in permille of the cell sum (mosfet_drive::output_ratio_permille)
    pub const OUTPUT_RATIO: usize = offset_of!(BmsRuntimeState, output_ratio_permille);
    const _: () = assert!(OUTPUT_RATIO == 0x22);
    /// mV, all 16 cells contiguous
    pub const CELL_VOLTAGES: usize = offset_of!(BmsRuntimeState, cell_voltages);
    const _: () = assert!(CELL_VOLTAGES == 0x24);
    /// 0.1 K; unused sensors = 2731 (0 °C)
    pub const CELL_TEMPERATURES: usize = offset_of!(BmsRuntimeState, cell_temperatures);
    const _: () = assert!(CELL_TEMPERATURES == 0x44);
    /// 0.1 K
    pub const AVG_AMBIENT_TEMP: usize = offset_of!(BmsRuntimeState, avg_ambient_temp);
    const _: () = assert!(AVG_AMBIENT_TEMP == 0x54);
    /// 0.1 K
    pub const AVG_POWER_TEMP: usize = offset_of!(BmsRuntimeState, avg_power_temp);
    const _: () = assert!(AVG_POWER_TEMP == 0x56);
    /// per-cell low-voltage alarm bitmap, u16 (alarms::voltage)
    pub const CELL_LOW_MAP: usize = offset_of!(BmsRuntimeState, cell_low_map);
    const _: () = assert!(CELL_LOW_MAP == 0x58);
    /// per-cell high-voltage alarm bitmap, u16
    pub const CELL_HIGH_MAP: usize = offset_of!(BmsRuntimeState, cell_high_map);
    const _: () = assert!(CELL_HIGH_MAP == 0x5A);
    /// per-sensor low-temperature bitmap (alarms::temperature)
    pub const LOW_TEMP_SENSORS: usize = offset_of!(BmsRuntimeState, low_temp_sensors);
    const _: () = assert!(LOW_TEMP_SENSORS == 0x5C);
    /// per-sensor high-temperature bitmap
    pub const HIGH_TEMP_SENSORS: usize = offset_of!(BmsRuntimeState, high_temp_sensors);
    const _: () = assert!(HIGH_TEMP_SENSORS == 0x5D);
    /// cells being balanced, u16 (balance.rs, written to the AFE)
    pub const BALANCE_MASK: usize = offset_of!(BmsRuntimeState, balance_mask);
    const _: () = assert!(BALANCE_MASK == 0x5E);
    /// status_bits::state
    pub const STATE: usize = offset_of!(BmsRuntimeState, pack_state);
    const _: () = assert!(STATE == 0x60);
    /// status_bits::voltage
    pub const VOLTAGE: usize = offset_of!(BmsRuntimeState, voltage_flags);
    const _: () = assert!(VOLTAGE == 0x61);
    /// status_bits::temperature
    pub const TEMPERATURE: usize = offset_of!(BmsRuntimeState, temperature_flags);
    const _: () = assert!(TEMPERATURE == 0x62);
    /// status_bits::ambient
    pub const AMBIENT: usize = offset_of!(BmsRuntimeState, ambient_flags);
    const _: () = assert!(AMBIENT == 0x63);
    /// status_bits::current (u16)
    pub const CURRENT: usize = offset_of!(BmsRuntimeState, current_flags);
    const _: () = assert!(CURRENT == 0x64);
    /// the high byte of CURRENT (byte access: `storage::history`)
    pub const CURRENT_HI: usize = 0x65;
    /// status_bits::soc_balance
    pub const SOC_BALANCE: usize = offset_of!(BmsRuntimeState, soc_balance_flags);
    const _: () = assert!(SOC_BALANCE == 0x66);
    /// status_bits::mosfet; bits 0-3 the FETs on (mosfet_drive)
    pub const MOSFET: usize = offset_of!(BmsRuntimeState, mosfet_flags);
    const _: () = assert!(MOSFET == 0x67);
    /// status_bits::balance (balance.rs; BMS-Studio coils 0x1280..)
    pub const BALANCE: usize = offset_of!(BmsRuntimeState, balance_flags);
    const _: () = assert!(BALANCE == 0x68);
    /// status_bits::failure
    pub const FAILURE: usize = offset_of!(BmsRuntimeState, failure_flags);
    const _: () = assert!(FAILURE == 0x69);
    /// status_bits::request (Modbus commands)
    pub const REQUEST: usize = offset_of!(BmsRuntimeState, request_flags);
    const _: () = assert!(REQUEST == 0x6A);
    /// status_bits::cooling
    pub const COOLING: usize = offset_of!(BmsRuntimeState, cooling_flags);
    const _: () = assert!(COOLING == 0x6B);
    /// parallel packs: PD5/PD6 seen, address pulses decoded
    pub const PARALLEL_LINK_FLAGS: usize = offset_of!(BmsRuntimeState, parallel_link_flags);
    const _: () = assert!(PARALLEL_LINK_FLAGS == 0x6D);
    /// status_bits::direction (protection::faults::update_current_direction)
    pub const DIRECTION: usize = offset_of!(BmsRuntimeState, direction_flags);
    const _: () = assert!(DIRECTION == 0x6F);
    /// Modbus/parallel address (C byte parser 0x080136C8 compares the
    pub const PACK_ADDRESS: usize = offset_of!(BmsRuntimeState, pack_address);
    const _: () = assert!(PACK_ADDRESS == 0x70);
    /// parallel role (0/1 standalone or master)
    pub const PARALLEL_ROLE: usize = offset_of!(BmsRuntimeState, parallel_role);
    const _: () = assert!(PARALLEL_ROLE == 0x71);
    /// parallel packs: address handshake phase 0-5
    pub const ADDR_PULSE_PHASE: usize = offset_of!(BmsRuntimeState, addr_pulse_phase);
    const _: () = assert!(ADDR_PULSE_PHASE == 0x72);
    /// parallel packs in the chain (1 standalone)
    pub const PARALLEL_PACK_COUNT: usize = offset_of!(BmsRuntimeState, parallel_pack_count);
    const _: () = assert!(PARALLEL_PACK_COUNT == 0x73);
    /// parallel packs: slave RS485 state cleared
    pub const SLAVE_BUS_INIT_DONE: usize = offset_of!(BmsRuntimeState, slave_bus_init_done);
    const _: () = assert!(SLAVE_BUS_INIT_DONE == 0x74);
    /// NTCs out of range: bit n cell sensor n+1, bit8 ambient, bit9 power (temp_filter)
    pub const NTC_FAULT_MAP: usize = offset_of!(BmsRuntimeState, ntc_fault_map);
    const _: () = assert!(NTC_FAULT_MAP == 0x75);
    /// max - min cell (C 0x0800D910)
    pub const CELL_VOLTAGE_DIFF: usize = offset_of!(BmsRuntimeState, cell_voltage_diff_mv);
    const _: () = assert!(CELL_VOLTAGE_DIFF == 0x77);
    /// sum of cells, capped 65000 (C 0x0800C510)
    pub const TOTAL_CELL_VOLTAGE: usize = offset_of!(BmsRuntimeState, total_cell_voltage_mv);
    const _: () = assert!(TOTAL_CELL_VOLTAGE == 0x79);
    /// cfg+0x9E × 36000 (C 0x0801448C)
    pub const STATIC_BALANCE: usize = offset_of!(BmsRuntimeState, static_balance_ticks);
    const _: () = assert!(STATIC_BALANCE == 0x7D);
    /// cfg+0xB6 × 36000 (C 0x0801448C), read by 0x0800D798
    pub const STANDBY_TIMEOUT: usize = offset_of!(BmsRuntimeState, standby_timeout_ticks);
    const _: () = assert!(STANDBY_TIMEOUT == 0x81);
    pub const FILTERED_CURRENT_A: usize = offset_of!(BmsRuntimeState, filtered_current_a);
    const _: () = assert!(FILTERED_CURRENT_A == 0x85);
    /// forced output (UV override) window, 0..cfg+0xB8 (alarms::voltage, C 0x0800E944)
    pub const FORCED_OUTPUT: usize = offset_of!(BmsRuntimeState, forced_output_ticks);
    const _: () = assert!(FORCED_OUTPUT == 0x87);
    /// C 0x0801058C (0 off, 1-2 start, then steps; > timeout = done)
    pub const PRECHARGE_STEP_COUNTER: usize = offset_of!(BmsRuntimeState, precharge_step_counter);
    const _: () = assert!(PRECHARGE_STEP_COUNTER == 0x89);
    pub const FILTERED_CURRENT_10MA: usize = offset_of!(BmsRuntimeState, filtered_current_10ma);
    const _: () = assert!(FILTERED_CURRENT_10MA == 0x8B);
    /// status_bits::current_flow (current.rs, C 0x0800AAAC)
    pub const CURRENT_FLOW: usize = offset_of!(BmsRuntimeState, current_flow);
    const _: () = assert!(CURRENT_FLOW == 0x8D);
    /// completed forced output windows, up to cfg+0xBC (alarms::voltage)
    pub const FORCED_OUTPUT_COUNT: usize = offset_of!(BmsRuntimeState, forced_output_count);
    const _: () = assert!(FORCED_OUTPUT_COUNT == 0x8E);
    pub const SHUTDOWN_COMMAND_STATE: usize = offset_of!(BmsRuntimeState, shutdown_command_state);
    const _: () = assert!(SHUTDOWN_COMMAND_STATE == 0x90);
    /// parallel shutdown timer, ms
    pub const SHUTDOWN_PROGRESS: usize = offset_of!(BmsRuntimeState, shutdown_progress_ms);
    const _: () = assert!(SHUTDOWN_PROGRESS == 0x92);
    /// parallel shutdown: the slave being told (C 0x08012E48); the power-state code clears it
    pub const SHUTDOWN_SLAVE_ADDR: usize = offset_of!(BmsRuntimeState, shutdown_slave_addr);
    const _: () = assert!(SHUTDOWN_SLAVE_ADDR == 0x94);
    /// calibrated current, 10 mA (C 0x080119EC)
    pub const CURRENT_CAL_10MA: usize = offset_of!(BmsRuntimeState, current_cal_10ma);
    const _: () = assert!(CURRENT_CAL_10MA == 0x98);
    /// raw current-sense register 1
    pub const CURRENT_RAW: usize = offset_of!(BmsRuntimeState, current_raw);
    const _: () = assert!(CURRENT_RAW == 0x9A);
    /// added after calibration (never written in V1.43l)
    pub const CURRENT_ZERO_10MA: usize = offset_of!(BmsRuntimeState, current_zero_10ma);
    const _: () = assert!(CURRENT_ZERO_10MA == 0x9C);
    /// AFE raw cell readings
    pub const RAW_CELL_VOLTAGES: usize = offset_of!(BmsRuntimeState, raw_cell_voltages);
    const _: () = assert!(RAW_CELL_VOLTAGES == 0x9E);
    /// raw cell NTCs 1-8, 0.1 K; the ten raw channels of temp_filter run on into
    /// RAW_AMBIENT_TEMP and RAW_POWER_TEMP
    pub const RAW_CELL_TEMPERATURES: usize = offset_of!(BmsRuntimeState, raw_cell_temperatures);
    const _: () = assert!(RAW_CELL_TEMPERATURES == 0xBE);
    /// raw ambient NTC, 0.1 K (filtered into AVG_AMBIENT_TEMP)
    pub const RAW_AMBIENT_TEMP: usize = offset_of!(BmsRuntimeState, raw_ambient_temp);
    const _: () = assert!(RAW_AMBIENT_TEMP == 0xCE);
    /// raw power (MOSFET) NTC, 0.1 K (filtered into AVG_POWER_TEMP)
    pub const RAW_POWER_TEMP: usize = offset_of!(BmsRuntimeState, raw_power_temp);
    const _: () = assert!(RAW_POWER_TEMP == 0xD0);
    const _: () = assert!(RAW_AMBIENT_TEMP == RAW_CELL_TEMPERATURES + 16 && RAW_POWER_TEMP == RAW_CELL_TEMPERATURES + 18);
    /// current-sense chip bus voltage, mV
    pub const GAUGE_BUS_VOLTAGE: usize = offset_of!(BmsRuntimeState, gauge_bus_voltage_mv);
    const _: () = assert!(GAUGE_BUS_VOLTAGE == 0xD2);
    /// the current temperature compensation applied, 0.01 % (i16)
    pub const CURRENT_TEMP_COMP: usize = offset_of!(BmsRuntimeState, current_temp_comp);
    const _: () = assert!(CURRENT_TEMP_COMP == 0xD4);
    /// C's 1 ms SysTick count (not kept in Rust)
    pub const SYSTICK_MS: usize = offset_of!(BmsRuntimeState, systick_ms);
    const _: () = assert!(SYSTICK_MS == 0xD6);
    /// CAN CVL working copy of cfg+0xCA (C snapshots pack V here at cells-full)
    pub const CHARGE_VOLTAGE_LIMIT: usize = offset_of!(BmsRuntimeState, charge_voltage_limit_10mv);
    const _: () = assert!(CHARGE_VOLTAGE_LIMIT == 0xDA);
    /// status_bits::task
    pub const TASK_FLAGS: usize = offset_of!(BmsRuntimeState, task_flags);
    const _: () = assert!(TASK_FLAGS == 0xDC);
    /// status_bits::misc
    pub const MISC_FLAGS: usize = offset_of!(BmsRuntimeState, misc_flags);
    const _: () = assert!(MISC_FLAGS == 0xDD);
    /// status_bits::shutdown
    pub const SHUTDOWN: usize = offset_of!(BmsRuntimeState, shutdown_flags);
    const _: () = assert!(SHUTDOWN == 0xDE);
}

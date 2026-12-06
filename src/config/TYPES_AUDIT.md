# config/types.rs Audit Results

Verified via Ghidra decompilation of `48200_APP_V1.43l.hex` firmware.
16 verification agents total (10 initial + 6 retries). ALL COMPLETE.

## RESOLVED: Runtime 0x08-0x57 Layout Divergence

`BmsRuntimeState` 0x08..0x57 now follows the C layout, verified against a RAM
dump of `0x200033C0` from V1.43l in the emulator. Modbus 0x1000/0x1100 send
this memory raw, so the BMS-Studio PC tool decodes it directly. Golden tests:
`modbus::registers::tests::test_basic_telemetry_matches_c_firmware` and
`test_cell_data_temps_match_c_firmware`.

| Offset | C field | C dump | BMS-Studio label |
|--------|---------|--------|------------------|
| 0x08 | total_discharge_10ah (was cycle_count) | 42 | Total discharge capacity (x10 Ah) |
| 0x0C | soh_permille | 1000 | SOH |
| 0x0E | cycles (was aging_ratio) | 2 | Cycle times |
| 0x10 | avg_cell_voltage | 3318 | Average cell voltage |
| 0x12 | avg_temperature (0.1 K) | 2982 | Average cell temperature |
| 0x14 / 0x16 | max / min cell voltage | 3325 / 3310 | |
| 0x18 / 0x1A | max / min temperature (0.1 K) | 2984 / 2980 | |
| 0x1E / 0x20 | discharge / charge current limit | 0 / 0 | Max discharge / charge current |
| 0x22 | voltage_soc_ratio (unverified) | 1000 | |
| 0x44-0x53 | cell_temperatures[8] (0.1 K, unused = 2731) | | Cell temperature 1-4 |
| 0x54 | avg_ambient_temp | 3011 (sim 28.0 °C) | ambient (see the rename table below: the old names were swapped) |
| 0x56 | avg_power_temp | 2977 (sim 24.5 °C) | power (MOSFET) |

The Rust-only CAN values (CVL, CCL, DCL) are not in `BmsRuntimeState` (it
ends at 0xDF with C's region): the CAN task's DVCC state holds them
(`comms::can::task::Limits`). Pylon CAN frames were byte-identical across
that move.

## Status

| Region | Agent | Status |
|--------|-------|--------|
| BmsConfig 0x00-0x40 | config-verify-00-40 | COMPLETE |
| BmsConfig 0x42-0x56 | config-verify-42-56 | COMPLETE |
| BmsConfig 0x5E-0x9C | config-verify-5e-9c | COMPLETE |
| BmsConfig 0xA0-0xD2 | config-verify-a0-d2 | COMPLETE |
| BmsRuntime 0x00-0x46 | runtime-verify-00-46 | COMPLETE |
| BmsRuntime 0x48-0x97 | runtime-verify-48-97 | COMPLETE |
| BmsRuntime 0x58-0x6F | runtime-verify-58-6f | COMPLETE |
| BmsRuntime 0x98-0xDE | runtime-verify-98-de | COMPLETE |
| CoulombState + EEPROM | coulomb-eeprom-verify | COMPLETE |
| Emulator config xcheck | emulator-config-verify | COMPLETE |

## Verified Corrections Needed

### BmsConfig

| Offset | Current Name | Correct Name | Default | Confidence |
|--------|-------------|-------------|---------|------------|
| 0x04-0x22 | `{pack,cell}_{ov,uv}_*` | renamed 2026-11-25 to the C compares (`alarms::voltage`): per group alarm release, alarm, protection release, protection. The old names had alarm/release swapped, so DVCC took the cell high-V **alarm** (cfg+0x16) as its absorption voltage. (Emulator: injects 5440 at 0x04/0x08 vs firmware 5400.) | 5400/5600/5400/5760, 4800/4640/4800/4320, 3400/3500/3400/3650, 3100/2900/3100/2700 | DONE |
| 0xA0 | balance_start_mv (was config_a0) | `balance_min_voltage_mv` | 3400 | DONE (C 0x0800D878) |
| 0xA4 | balance_margin_mv (was config_a4) | `balance_window_mv` | 30 | DONE (C 0x0800D878) |
| 0xBA | sleep_wake_interval (was comm_retry) | `sleep_wakeup_interval` | 240 | DONE (C 0x080142E0) |
| 0xBC | uv_window_max_count (was config_bc) | `sleep_wakeup_max_cycles` | 10 | DONE (C 0x0800E944) |
| 0xBE | comp_cell_lo (was config_be) | `current_sense_cell_low` | 7 | DONE (C 0x0800C510) |
| 0xC0 | comp_res_lo_mohm (was battery_type) | `current_sense_resistance_low` | 0 | DONE (C 0x0800C510) |
| 0xC2 | comp_cell_hi (was config_c2) | `current_sense_cell_high` | 13 | DONE (C 0x0800C510) |
| 0xC4 | comp_res_hi_mohm (was config_c4) | `current_sense_resistance_high` | 0 | DONE (C 0x0800C510) |
| 0xC6 | cell_diff_alarm_threshold (was cell_high_warn_threshold) | `cell_vdiff_warn_threshold` | 500 | DONE (C 0x0800DAEC) |
| 0xC8 | cell_diff_alarm_release (was cell_high_warn_release) | `cell_vdiff_warn_release` | 300 | DONE (C 0x0800DB02) |
| 0xD2 | current_temp_coeff (was config_d2) | `current_temp_coeff` | 8 | DONE (C 0x080119EC) |

**Note:** Chemistry detection uses config[0x1A] (cell_ov_threshold < 4100 = LiFePO4),
NOT config[0xC0]. The field at 0xC0 is current sense shunt resistance compensation.

### BmsConfig (still need verification from rate-limited agents)

| Offset | Current Name | Suspected Correct Name | Needs Verification |
|--------|-------------|----------------------|-------------------|
| 0x44 | short_circuit_delay_us (was short_debounce_us, config_44) | PA9 short-circuit debounce, C 0x0800D4F4 | YES |
| 0x56 | short_circuit_precharge_rate (was short_debounce_after_precharge_us, short_precharge_rate_permille, config_56) | BMS-Studio 0x132B; C uses it as the PA9 debounce after a precharge (0x0800D51C) | DONE |
| 0x58 | normal_precharge_rate_permille (was precharge_voltage_min_10mv) | BMS-Studio 0x132C; used by C 0x0801058C | DONE |
| 0x5A | abnormal_precharge_rate_permille (was precharge_voltage_max_10mv) | BMS-Studio 0x132D; C 0x0801058C | DONE |
| 0x5C | precharge_timeout_100ms (was precharge_step_count) | BMS-Studio 0x132E; C 0x0801058C | DONE |

### BmsRuntimeState

| Offset | Current Name | Correct Name | Confidence |
|--------|-------------|-------------|------------|
| 0x44 | max_temp_value | `avg_temperatures[0]` (part of [u16; 8] array) | HIGH |
| 0x46 | avg_temperature | `avg_temperatures[1]` | HIGH |
| 0x48 | ext_reserved3 | `avg_temperatures[2]` | HIGH |
| 0x4A | temp_sensor_count | `avg_temperatures[3]` | HIGH |
| 0x4C-0x53 | ext_reserved4 | `avg_temperatures[4..7]` | HIGH |
| 0x54 | cell_voltage_diff | `avg_mosfet_temp` | HIGH |
| 0x56 | ext_reserved5 | `avg_ambient_temp` | HIGH |
| 0x58-0x59 | coil_status[0..1] | `cell_ov_alarm_bitmap: u16` | HIGH |
| 0x5A-0x5B | coil_status[2..3] | `cell_uv_alarm_bitmap: u16` | HIGH |
| 0x5C | coil_status[4] | `temp_low_alarm_bitmap: u8` | HIGH |
| 0x5D | coil_status[5] | `temp_high_alarm_bitmap: u8` | HIGH |
| 0x5E-0x5F | coil_status[6..7] | `balance_timer: u16` | HIGH |
| 0x68 | balance_state (was reserved_68) | `balance_control_flags: u8` | DONE (C 0x08016008) |
| 0x6A | eeprom_rtc_status | `modbus_command_flags: u8` | HIGH |
| 0x6B | gap_6b[0] | `voltage_imbalance_flag: u8` | HIGH |
| 0x6C | gap_6b[1] | `device_count: u8` | MEDIUM |
| 0x6E | gap_6e[0] | `_pad_6e: u8` (unused) | HIGH |
| 0x6F | gap_6e[1] | `overcurrent_level2_flags: u8` | HIGH |
| 0x70 | afe_address_mode | `afe_comm_mode` (rename) | HIGH |
| 0x71 | spi_chip_mode | `afe_chip_select` (rename) | HIGH |
| 0x73 | spi_ready_flag | `parallel_pack_count` | HIGH |
| 0x74 | gap_74[0] | `reporting_init_flag: u8` | DONE |
| 0x75 | gap_74[1..2] | `temp_alarm_bitmask: u16` (odd offset!) | DONE |
| 0x77 | gap_74[3..4] | `cell_voltage_diff_mv: u16` (the REAL one!) | DONE |
| 0x79 | ntc_reference_resistance | `total_cell_voltage_mv: u32` | DONE |
| 0x87 | uv_window_ticks (was soc_correction_voltage_step) | UV override window ticks (C 0x0800E944) | DONE |
| 0x89 | gap_87[2..3] | `precharge_step_counter: u16` | DONE |
| 0x8D | charge_state | `charge_direction_state` (rename) | HIGH |
| 0x8E | uv_window_count (was parallel_module_count) | completed UV override windows (C 0x0800E944) | DONE |
| 0x90 | gap_90[0..1] | `shutdown_command_state: u16` | HIGH |
| 0x92 | gap_90[2..3] | `shutdown_led_timer: u16` | HIGH |
| 0x94 | gap_90[4..5] | `slave_poll_index: u16` | HIGH |
| 0x96-0x97 | gap_90[6..7] | `_pad_96: [u8; 2]` (unused) | MEDIUM |

### Emulator Config Mismatches (2 fields)

| Offset | Field | Emulator | Firmware | Fix |
|--------|-------|----------|----------|-----|
| 0x04 | pack_ov_alarm | ncells*340=5440 | 5400 | Use literal 5400 |
| 0x08 | pack_ov_alarm2 | ncells*340=5440 | 5400 | Use literal 5400 |

## Still Needs Verification (rate-limited agents)

1. BmsConfig 0x00-0x40: protection thresholds, OC field units (10mA vs 100mA?)
2. BmsConfig 0x42-0x56: timing fields (emulator agent found many corrections here)
3. BmsConfig 0x5E-0x9C: temperature thresholds (naming pattern 0x6E-0x7C)
4. BmsRuntimeState 0x00-0x46: core telemetry field units and C firmware write patterns
5. BmsRuntimeState 0x98-0xDE: raw data fields, gap_c6, gap_d2, struct end
6. CoulombState: reserved field purposes
7. EepromData: field verification

## Balancing fields (2026-11-24, from C 0x08016008 / 0x0800D878)

| Offset | Rust name | Was | Evidence |
|---|---|---|---|
| cfg 0x9A | balance_temp_high_k10 | balance_start_voltage_mv | compared with ambient rt+0x54; emulator 3231 = 50 °C |
| cfg 0x9C | balance_temp_low_k10 | balance_stop_voltage_mv | same, lower bound; emulator 2731 = 0 °C |
| cfg 0xA0 | balance_start_mv | config_a0 | cell > it to balance |
| cfg 0xA4 | balance_margin_mv | config_a4 | cell - lowest > it to balance |
| rt 0x68 | balance_state | reserved_68 | bits 0/1/2/3/5, `balance.rs` |

## Current, cell-limit and UV-override fields (2026-11-24, from C V1.43l)

Factory defaults from 0x0801E5D4. The C function is the one that reads the
offset (config base 0x200032D0); the Rust code already used the raw offsets,
so these are renames only.

| Offset | Rust name | Was | Default | Evidence |
|---|---|---|---|---|
| 0x24 | cell_min_valid_mv | vdiff_protection_mv | 2000 | min cell compare, 0x0800D1A2 (discharge-MOSFET failure), 0x0800E944 (UV override) |
| 0x26 | cell_diff_fail_mv | vdiff_prot_threshold_mv | 200 | rt+0x77 latch, 0x0800D0F2 (failure 0x69 bit4) |
| 0x28 | cell_diff_fail_release_mv | vdiff_prot_release_mv | 100 | same, unlatch |
| 0x2A | charge_current_alarm_release_a (i16) | discharge_oc_release_10ma | 103 | 0x0800E1D8, 0x64 bit0 release, vs rt+0x85 (A) |
| 0x2C | charge_current_alarm_a (i16) | charge_oc_release_10ma | 105 | 0x0800E1D8, 0x64 bit0 set |
| 0x2E | charge_oc_a (i16) | charge_oc_threshold_10ma | 110 | 0x0800E050, 0x64 bit1 |
| 0x30 | charge_oc_delay_ticks | (same) | 100 | 0x0800E050 |
| 0x32 | secondary_charge_oc_a (i16) | discharge_oc_threshold_10ma | 200 | 0x0801189C, rt+0x98 / 100 |
| 0x34 | secondary_charge_oc_delay_ms | discharge_oc_delay_ticks | 300 | 0x0801189C, 1 ms counts |
| 0x36 | discharge_current_alarm_release_a (i16) | secondary_oc_threshold_10ma | -103 | 0x0800E1D8, 0x64 bit3 release |
| 0x38 | discharge_current_alarm_a (i16) | secondary_oc_delay | -105 | 0x0800E1D8, 0x64 bit3 set |
| 0x3A | discharge_oc_a (i16) | short_circuit_threshold_10ma | -110 | 0x0800E418, 0x64 bit4 |
| 0x3C | discharge_oc_delay_ticks | short_circuit_delay_ticks | 100 | 0x0800E418 |
| 0x3E | secondary_discharge_oc_a (i16) | discharge_oc2_threshold_10ma | -250 | 0x0801189C |
| 0x40 | secondary_discharge_oc_delay_ms | discharge_oc2_delay_ticks | 300 | 0x0801189C |
| 0x42 | unused_42 (i16) | config_42 | -300 | not read by C V1.43l (uncertain meaning) |
| 0x46 | oc_release_delay_ticks | fault_recovery_delay | 600 | 0x0800E050 / 0x0800E418 auto-release |
| 0x48 | oc_lock_count | protection_delay_ms | 5 | 0x08019D14 / 0x08019DCC release count before a lock |
| 0x4A | limiter_on_ticks | mosfet_retry_delay | 3000 | 0x0800DC30 limiter time |
| 0x4C | limiter_current_a (i16) | auto_recovery_oc_threshold | 100 | 0x0800E050 current-limit request |
| 0x4E | limiter_delay_ticks | auto_recovery_oc_delay | 10 | 0x0800E050 |
| 0x50 | charge_hv_flag_mv | config_50 | 3500 | 0x0800E1D8, rt+0x65 bit4 set (per cell, x cells for the pack) |
| 0x52 | charge_hv_flag_release_mv | config_52 | 3400 | same, release |
| 0x54 | unused_54 | config_54 | 1500 | not read by C V1.43l (uncertain meaning) |
| 0xB8 | uv_window_ticks | comm_timeout | 60 | 0x0800E944 / 0x08014720 UV-override window |

The emulator's config table (`seplos_emu.py`) labels 0x2A..0x54 one or two
slots off; its labels are not evidence for these offsets.

## Flash pages and the fields Modbus writes (2026-11-25)

From the parameter-write code of V1.43l (identical in V1.5D), see
`config/write.rs` and `comms/modbus/REGISTERS.md`:

| Page | Layout |
|------|--------|
| 0x0803E000 config | `BmsConfig` 0x00..0xDF as in RAM, word 0x38 (0xE0) = checksum 0x0801C6D0 over words 0..0x37. Written from RAM *before* apply_config_changes, so its clamps (cfg+0x00 <= 8, Rust <= 4 (IMPROVEMENTS.md 22), cfg+0xB8 <= 3000, cfg+0xDA bit7, cfg+0xDC bits 2/3) reach flash only with the next save. cfg+0xB2/+0xB4 hold the capacity record's values (refreshed on boot and on every 0x1300 read). |
| 0x0803F000 calibration | +0x00 16 x u16 cell gains (x/5000), +0x20 i16 current offset, +0x22 u16 current gain (x/5000), +0x24 i16 / +0x26 u16 (10000, use not traced), +0x28..0x8E identity (Modbus 0x1700; +0x50/+0x51 = firmware version digits), +0x90 checksum over words 0..0x23. |
| 0x0803E800 / 0x0803F800 | Rust only: backup copies of the two pages (`config::store`). Erased and unreferenced in C V1.43l / V1.5D. |

Runtime+0xDC bit3: "re-estimate SOC from the cell voltage" (set with the
factory defaults, 0x080145FE / 0x08014670; cleared by 0x0800D83C, which
runs 0x08010DE0). FC10 0x1300 answers exception 06 while it is set. Rust:
`status_bits::task::RELOAD_SOC`, cleared by the SOC task.

## CoulombState ptr+0x02..0x10 (2026-11-26)

Corrected from the C V1.43l disassembly and emulator runs (FC04 0x2900
reads ptr+0x00..0x13): ptr+0x02 average cell temperature, +0x04 / +0x06
lowest / highest cell (was "filtered_current"), +0x08 the average cell
voltage filtered at rest (was "cycle_count"), +0x0C / +0x0E / +0x10 the
temperature, current and combined factors of the SOC tick 0x0800EEF8.
Layout and size unchanged.

## Config field names from BMS-Studio (2026-11-26)

The BmsConfig fields are named after BMS-Studio's captions (ProtocolRtu.dat
tables SPA and SFA) where the old names were wrong or inconsistent: the
charge temperature pairs at 0x62/0x64 and 0x66/0x68 had threshold and
release swapped, 0x72..0x7C were called charge ("chg_temp_alarm") but are
the discharge protections, 0x7E..0x8C were called "vdiff" but are the
ambient temperature limits, 0xA6 ("soc_correction_temp") is BMS-Studio's
"Power supply SOC" (the SOC below which the cells-full latch and the OV
release by SOC act), 0xB8..0xBC are the "forced output" (UV override)
windows, 0x50..0x54 the float charge lock, 0x96/0x98 "Temperature
regulate", and the switch bytes 0xD4..0xDC are named by what they enable.
Pack values are in 10 mV (`_10mv`). `config::offsets::cfg` has one
constant per field, checked against the C offset; layout unchanged.

## Runtime field names (2026-11-26)

The `BmsRuntimeState` fields are named after what the C code does with them
(V1.43l disassembly, every access through the runtime base 0x200033C0;
V1.5D the same), and the status bytes after their `status_bits` module:

| Offset | Was | Now | Note |
|---|---|---|---|
| 0x1C | `reserved_1c` | `system_events` | BMS-Studio 0x100E "System events"; never written (0) |
| 0x22 | `voltage_soc_ratio` | `output_ratio_permille` | output voltage in permille of the cell sum (C 0x08008B98); BMS-Studio 0x1011 "Extern voltage" |
| 0x58..0x5F | `coil_status: [u8; 8]` | `cell_low_map`, `cell_high_map`, `low_temp_sensors`, `high_temp_sensors`, `balance_mask` | same bytes |
| 0x60..0x6A | `charge_discharge_state`, `fault_flags_1/2`, `warning_flags`, `protection_action_flags`, `protection_enable_status`, `mosfet_control_flags`, `balance_state`, `cell_alarm_flags`, `eeprom_rtc_status` | `pack_state`, `voltage_flags`, `temperature_flags`, `ambient_flags`, `current_flags`, `soc_balance_flags`, `mosfet_flags`, `balance_flags`, `failure_flags`, `request_flags` | `status_bits` |
| 0x6B / 0x6F | `gap_6b`, `gap_6e` | `cooling_flags`, `direction_flags` | 0x6C and 0x6E unused in C |
| 0x6D | `afe_link_status` | `parallel_link_flags` | parallel packs (C 0x08010A18, EXTI3/4): not the AFE |
| 0x71..0x74 | `spi_chip_mode`, `spi_transfer_phase`, `spi_ready_flag`, `reporting_init_flag` | `parallel_role`, `addr_pulse_phase`, `parallel_pack_count`, `slave_bus_init_done` | parallel packs: no SPI |
| 0x75 | `temp_alarm_bitmask` | `ntc_fault_map` | `temp_filter.rs` |
| 0x85 | `filtered_current_100ma` | `filtered_current_a` | the 10 mA mean / 100: amps, as the cfg thresholds it is compared with (renamed 2026-12-06) |
| 0x8D | `charge_state` | `current_flow` | `status_bits::current_flow` |
| 0x92..0x97 | `gap_92` | `shutdown_progress_ms`, `shutdown_slave_addr`, `gap_96` | parallel shutdown (C 0x08019B3C, 0x08012E48) |
| 0xBE..0xD1 | `ntc_temperatures: [i16; 4]`, `gap_c6`, `mosfet_temperature`, `ambient_temperature` | `raw_cell_temperatures: [i16; 8]`, `raw_ambient_temp`, `raw_power_temp` | the ten channels of the filter 0x0800F338; **0xCE is ambient and 0xD0 power** (the old names were swapped) |
| 0xD2..0xD9 | `gap_d2` | `gauge_bus_voltage_mv`, `current_temp_comp`, `systick_ms` | see below |
| 0xDC..0xDE | `task_scheduler_flags`, `misc_task_flags`, `shutdown_fault_flags` | `task_flags`, `misc_flags`, `shutdown_flags` | `status_bits` |

rt+0xD4 is the current temperature correction C computes in 0x0800E340
(main loop) and the current calibration 0x080119EC applies with cfg+0xDC
bit7. Rust keeps the compensation it applied there, in 0.01 %, from its own
model (IMPROVEMENTS.md 23). rt+0xD6 is C's 1 ms SysTick count.
Layout and size unchanged; `config::offsets::rt` names every field.

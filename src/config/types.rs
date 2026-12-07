/// BMS configuration stored in flash (bms_config_t)
/// Field layout verified against firmware factory defaults at 0x0801E5D4.
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct BmsConfig {
    pub temp_sensor_count: u16,         // 0x00 — number of NTC sensors (default 4)
    pub cells_in_series: u16,           // 0x02 — max 16
    // Pack and cell voltage alarms/protections (pack 10 mV, cell mV), as C
    // V1.43l compares them (`alarms::voltage`, 0x0800DA5C/0x0800EC2C): each
    // group is alarm release, alarm, protection release, protection. Real
    // pack (2026-11-25): 5600/5680/5600/5760, 4800/4640/4800/4320,
    // 3500/3550/3500/3600, 3100/2900/3100/2700.
    pub pack_high_alarm_release_10mv: u16, // 0x04 — Battery high voltage recovery — pack high-V alarm clears below
    pub pack_high_alarm_10mv: u16, // 0x06 — Battery high voltage alarm — pack high-V alarm above
    pub pack_ov_protection_release_10mv: u16, // 0x08 — Battery over voltage recovery — pack OV protection clears below
    pub pack_ov_protection_10mv: u16, // 0x0A — Battery over voltage protection — pack OV protection above
    pub pack_low_alarm_release_10mv: u16, // 0x0C — Battery low voltage recovery — pack low-V alarm clears above
    pub pack_low_alarm_10mv: u16, // 0x0E — Battery low voltage alarm — pack low-V alarm below (also C's DVL)
    pub pack_uv_protection_release_10mv: u16, // 0x10 — Battery under voltage recovery — pack UV protection clears above
    pub pack_uv_protection_10mv: u16, // 0x12 — Battery under voltage protection — pack UV protection below
    pub cell_high_alarm_release_mv: u16, // 0x14 — Cell high voltage recovery — cell high-V alarm clears below
    pub cell_high_alarm_mv: u16, // 0x16 — Cell high voltage alarm — cell high-V alarm above
    pub cell_ov_protection_release_mv: u16, // 0x18 — Cell over voltage recovery — cell OV protection clears below
    pub cell_ov_protection_mv: u16, // 0x1A — Cell over voltage protection — cell OV protection above; <4100 = LiFePO4
    pub cell_low_alarm_release_mv: u16, // 0x1C — Cell low voltage recovery — cell low-V alarm clears above
    pub cell_low_alarm_mv: u16, // 0x1E — Cell low voltage alarm — cell low-V alarm below
    pub cell_uv_protection_release_mv: u16, // 0x20 — Cell under voltage recovery — cell UV protection clears above
    pub cell_uv_protection_mv: u16, // 0x22 — Cell under voltage protection — cell UV protection below
    // Cell limits for the failure checks (C 0x0800D0E0) and the UV override
    pub cell_uv_failure_mv: u16, // 0x24 — Cell under voltage failure — min cell below it: discharge-MOSFET failure (0x0800D1A2), ends the UV override (0x0800E944); 2000
    pub cell_diff_failure_mv: u16, // 0x26 — Cell diff pressure protection — cell spread above it latches failure 0x69 bit4 (0x0800D0F2); 200
    pub cell_diff_failure_release_mv: u16, // 0x28 — Diff pressure protection recovery — unlatched below it; 100
    // Current alarms and protections, A (filtered current rt+0x85 = rt+0x8B / 100)
    pub charge_current_alarm_release_a: i16, // 0x2A — 0x64 bit0 released below (0x0800E1D8); 103
    pub charge_current_alarm_a: i16,    // 0x2C — 0x64 bit0 set at or above; 105
    pub charge_oc_a: i16,               // 0x2E — charge OC protection 0x64 bit1 (0x0800E050); 110
    pub charge_oc_delay_ticks: u16,     // 0x30 — 100 ms ticks; 100
    pub secondary_charge_oc_a: i16,     // 0x32 — 1 ms check, 0x64 bit2 (0x0801189C, `fast_oc`); 200
    pub secondary_charge_oc_delay_ms: u16, // 0x34 — ms; 300
    pub discharge_current_alarm_release_a: i16, // 0x36 — 0x64 bit3 released above (0x0800E1D8); -103
    pub discharge_current_alarm_a: i16, // 0x38 — 0x64 bit3 set at or below; -105
    pub discharge_oc_a: i16,            // 0x3A — discharge OC protection 0x64 bit4 (0x0800E418); -110
    pub discharge_oc_delay_ticks: u16,  // 0x3C — 100 ms ticks; 100
    pub secondary_discharge_oc_a: i16,  // 0x3E — 1 ms check, 0x64 bit5 (0x0801189C); -250 (rt+0x98 tops out at +-320 A)
    pub secondary_discharge_oc_delay_ms: u16, // 0x40 — ms; 300
    /// 0x42: -300 in the factory defaults; no code in C V1.43l reads it
    /// (possibly BMS-Studio's short-circuit current, handled by the PA9
    /// comparator in hardware).
    pub short_circuit_a: i16, // 0x42 — Output short-circuit protection
    /// 0x44: PA9 short-circuit debounce (us), C 0x0800D4F4.
    pub short_circuit_delay_us: u16, // 0x44 — Output short-circuit delay
    pub oc_release_delay_ticks: u16,    // 0x46 — OC/SC protections auto-release after it (0x0800E050 / 0x0800E418); 600 = 60 s
    pub oc_lock_count: u16,             // 0x48 — releases before a lock (0x08019D14 / 0x08019DCC); 5
    pub limiter_on_ticks: u16,          // 0x4A — charge through the current limiter this long (0x0800DC30); 3000
    pub limiter_current_a: i16,         // 0x4C — current-limit request at or above (0x0800E050, 0x200000F2 bit0); 100
    pub limiter_delay_ticks: u16,       // 0x4E — 100 ms ticks; 10
    pub float_lock_mv: u16, // 0x50 — Float charge locking voltage — per cell: rt+0x65 bit4 while charging above it (0x0800E1D8); 3500
    pub float_release_mv: u16, // 0x52 — Float charge release voltage — released below it; 3400
    /// 0x54: 1500 in the factory defaults; no code in C V1.43l reads it.
    pub float_lock_current: u16, // 0x54 — Float charge locking current
    /// 0x56: PA9 short-circuit debounce (us) within 10 s after a precharge
    /// (C 0x0800D51C, `mosfet_drive::debounce_count`); BMS-Studio 0x132B
    /// labels it "Short-circuit precharge completion rate".
    pub short_circuit_precharge_rate: u16, // 0x56 — Short-circuit precharge completion rate
    pub normal_precharge_rate_permille: u16,   // 0x58 — 0x132C "Normal precharge completion rate" (800)
    pub abnormal_precharge_rate_permille: u16, // 0x5A — 0x132D "Abnormal precharge completion rate" (200)
    pub precharge_timeout_100ms: u16,          // 0x5C — 0x132E "Precharge over time" (30 = 3 s; C 0x0801058C counts it in 100 ms steps)
    pub charge_temp_high_alarm_release: u16, // 0x5E — Charge high temperature recovery — Kelvin×10
    pub charge_temp_high_alarm: u16, // 0x60 — Charge high temperature alarm
    pub charge_ot_protection_release: u16, // 0x62 — Charge over temperature recovery
    pub charge_ot_protection: u16, // 0x64 — Charge over temperature protection
    pub charge_temp_low_alarm_release: u16, // 0x66 — Charge low temperature recovery
    pub charge_temp_low_alarm: u16, // 0x68 — Charge low temperature alarm
    pub charge_ut_protection_release: u16, // 0x6A — Charge under temperature recovery
    pub charge_ut_protection: u16, // 0x6C — Charge under temperature protection
    pub discharge_temp_high_alarm_release: u16, // 0x6E — Discharge high temperature recovery
    pub discharge_temp_high_alarm: u16, // 0x70 — Discharge high temperature alarm
    pub discharge_ot_protection_release: u16, // 0x72 — Discharge over temperature recovery
    pub discharge_ot_protection: u16, // 0x74 — Discharge over temperature protection
    pub discharge_temp_low_alarm_release: u16, // 0x76 — Discharge low temperature recovery
    pub discharge_temp_low_alarm: u16, // 0x78 — Discharge low temperature alarm
    pub discharge_ut_protection_release: u16, // 0x7A — Discharge under temperature recovery
    pub discharge_ut_protection: u16, // 0x7C — Discharge under temperature protection
    // Ambient temperature alarms and protections (0x7E-0x8C)
    pub ambient_temp_high_alarm_release: u16, // 0x7E — High ambient temperature recovery
    pub ambient_temp_high_alarm: u16, // 0x80 — High ambient temperature alarm
    pub ambient_ot_protection_release: u16, // 0x82 — Over ambient temperature recovery
    pub ambient_ot_protection: u16, // 0x84 — Over ambient temperature protection
    pub ambient_temp_low_alarm_release: u16, // 0x86 — Low ambient temperature recovery
    pub ambient_temp_low_alarm: u16, // 0x88 — Low ambient temperature alarm
    pub ambient_ut_protection_release: u16, // 0x8A — Under ambient temperature recovery
    pub ambient_ut_protection: u16, // 0x8C — Under ambient temperature protection
    // MOSFET + heating temperature (0x8E-0x98)
    pub mosfet_temp_high_alarm_release: u16, // 0x8E — Power high temperature recovery — Kelvin×10
    pub mosfet_temp_high_alarm: u16, // 0x90 — Power high temperature alarm
    pub mosfet_ot_protection_release: u16, // 0x92 — Power over temperature recovery
    pub mosfet_ot_protection: u16, // 0x94 — Power over temperature protection
    pub temp_regulate_off: u16, // 0x96 — Temperature regulate stop
    pub temp_regulate_on: u16, // 0x98 — Temperature regulate open
    // Balancing temperature window (C 0x08016008, with cfg+0xDB bit3)
    pub balance_temp_high_k10: u16,     // 0x9A — ambient above: no balancing (3 K hysteresis)
    pub balance_temp_low_k10: u16,      // 0x9C — ambient below: no balancing
    // Balance + SOC (0x9E-0xAE)
    pub static_balance_time_h: u16,     // 0x9E — BMS-Studio 0x134F "Static equalization timing" (h)
    pub balance_start_mv: u16,          // 0xA0 — a cell balances only above this (C 0x0800D878)
    pub balance_open_diff_mv: u16, // 0xA2 — Equalization open difference pressure — mV spread that starts balancing (rt+0x68 bit5)
    pub balance_stop_diff_mv: u16, // 0xA4 — Equalization stop difference pressure — mV a cell must be above the lowest (C 0x0800D878)
    pub full_release_soc: u16, // 0xA6 — Power supply SOC — permille (compared with the SOC, `alarms::current`)
    pub soc_low_alarm_release: u16, // 0xA8 — SOC low recovery — permille
    pub soc_low_alarm: u16, // 0xAA — SOC low alarm
    pub soc_low_protection_release: u16, // 0xAC — SOC protection recovery
    pub soc_low_protection: u16, // 0xAE — SOC low protection
    // Capacity and misc (0xB0-0xD3)
    pub rated_capacity_ah100: u16,      // 0xB0 — Ah × 100 (200Ah = 20000)
    pub charge_capacity_ah100: u16,     // 0xB2 — Ah × 100
    pub remaining_capacity_ah100: u16,  // 0xB4 — live remaining capacity (C refreshes it from EEPROM
                                        //        on Modbus 0x1300 reads; NOT a current limit)
    pub standby_time_h: u16,            // 0xB6 — BMS-Studio 0x135B "Stand-by time" (h), factory 48
    pub forced_output_delay: u16, // 0xB8 — Forced output delay — UV-protection override window, 100 ms ticks (0x0800E944); 60
    pub forced_output_split: u16, // 0xBA — Forced output split — RTC wake interval of the UV Stop-mode sleep (0x080142E0, clamped to 255; unit not checked); 240
    pub forced_output_max_count: u16, // 0xBC — Number of forced output — override windows before giving up (rt+0x8E, 0x0800E944); 10
    pub comp_cell_lo: u16,              // 0xBE — wire-drop compensation cell, 0..7 (0x0800C510, `cell_filter`)
    pub comp_res_lo_mohm: u16,          // 0xC0 — its resistance, mOhm (not the chemistry: that is cfg+0x1A)
    pub comp_cell_hi: u16,              // 0xC2 — second compensation cell, 8..15
    pub comp_res_hi_mohm: u16,          // 0xC4 — its resistance, mOhm
    pub cell_diff_alarm_mv: u16, // 0xC6 — Cell diff pressure alarm — cell difference alarm (rt+0x66 bit4) above this, mV (C 0x0800DAEC)
    pub cell_diff_alarm_release_mv: u16, // 0xC8 — Diff pressure alarm recovery — released below this, mV (C 0x0800DB02)
    pub charge_request_voltage_10mv: u16, // 0xCA — CAN CVL source (5760 = 57.6 V; BMS-Studio #102)
    pub charge_request_current_a: u16,  // 0xCC — CCL cap, A (80; #103), compute_charge_discharge_limits input
    pub discharge_request_current_a: u16, // 0xCE — DCL, A stored negative (-80; #104)
    pub protocol_index: u16,            // 0xD0 — CAN/RS485 protocol selection
    pub current_temp_coeff: u16,        // 0xD2 — Current detector correction factor (BMS-Studio 0x1369, hidden): with cfg+0xDC bit7 the
                                        //        current temperature coefficient, ppm/K (`current::temp_comp_ppm`; C: a factor, IMPROVEMENTS.md 23)
    // Flag bytes (0xD4-0xDC)
    pub voltage_switches: u8, // 0xD4 — enables of the rt+0x61 voltage alarms/protections
    pub cell_temp_switches: u8, // 0xD5 — enables of the rt+0x62 cell temperature alarms/protections
    pub ambient_temp_switches: u8, // 0xD6 — ambient/power temperature, cell heating, cell voltage fault
    pub extra_switches: u8, // 0xD7 — bit1 heat dissipation, bit2 LED idle display
    pub current_switches: u8, // 0xD8 — current alarms/protections, short circuit
    pub lock_switches: u8, // 0xD9 — short-circuit/inverse-current/secondary OC locks, float lock, zero calibration
    pub function_switches: u8, // 0xDA — SOC alarm/protection, intermittent charge, external switch, standby sleep, history, current limiter
    pub balance_switches: u8, // 0xDB — balancing
    pub system_switches: u8, // 0xDC — buzzer, LCD, forced output, UV recover, aerosol, current temperature compensation
    /// 0xDD: failure-check switches (BMS-Studio 0x1448..0x144F: NTC, AFE,
    /// charge/discharge MOSFET, cell diff, cell break, key failure).
    pub failure_switches: u8,           // 0xDD
    pub reserved_de: [u8; 2],           // 0xDE-0xDF (checksum follows at 0xE0)
}

/// BMS runtime state (bms_runtime_state_t), C V1.43l RAM 0x200033C0.
///
/// Bytes 0x00..0xDF mirror the C struct exactly. Modbus FC04 0x1000 sends
/// words 0x00..0x23 and 0x1100 sends 0x24..0x57 straight from this memory
/// (C `modbus_read_registers_be`), so the field order here *is* the wire
/// format the Seplos PC tool decodes. Offsets 0x08..0x57 were verified
/// against a C RAM dump in the emulator (see config/TYPES_AUDIT.md).
///
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct BmsRuntimeState {
    pub pack_voltage: u16,              // 0x00 — 10 mV
    pub pack_current: i16,              // 0x02 — 10 mA, + = charge
    pub remaining_capacity_ah100: u16,  // 0x04 — Ah×100 (BMS-Studio 0x1002 "Remaining capacity")
    pub full_capacity_ah100: u16,       // 0x06 — Ah×100 (0x1003 "Total capacity")
    pub total_discharge_10ah: u16,      // 0x08 — total discharge, 10 Ah (BMS-Studio 0x1004 "Total discharge capacity"; soc::discharge_counter)
    pub soc_permille: i16,              // 0x0A — 0.1 %
    pub soh_permille: u16,              // 0x0C — 0.1 % (soc::soh: the measured capacity; C: from the cycles)
    pub cycles: u16,                    // 0x0E — equivalent full cycles from the total discharge (0x1007 "Cycle times"; soc::soh::equivalent_cycles, C: 1.25 x)
    pub avg_cell_voltage: u16,          // 0x10 — mV
    pub avg_temperature: u16,           // 0x12 — 0.1 K, average of cell NTCs
    pub max_cell_voltage: u16,          // 0x14 — mV
    pub min_cell_voltage: u16,          // 0x16 — mV
    pub max_temperature: u16,           // 0x18 — 0.1 K
    pub min_temperature: u16,           // 0x1A — 0.1 K
    pub system_events: u16,             // 0x1C — BMS-Studio 0x100E "System events"; never written in C V1.43l (0)
    pub discharge_current_limit: i16,   // 0x1E — A, = -(cfg+0xCE) (positive for -80 A config)
    pub charge_current_limit: u16,      // 0x20 — A, = min(derating curve, cfg+0xCC)
    pub output_ratio_permille: u16,     // 0x22 — output voltage in permille of the cell sum, 1000 with the discharge FET off
                                        //        (C 0x08008B98, `mosfet_drive::output_ratio_permille`; BMS-Studio 0x1011 "Extern voltage")
    pub cell_voltages: [u16; 16],       // 0x24-0x43 — mV, all 16 cells contiguous
    pub cell_temperatures: [u16; 8],    // 0x44-0x53 — 0.1 K; unused sensors = 2731 (0 °C)
    pub avg_ambient_temp: u16,          // 0x54 — 0.1 K
    pub avg_power_temp: u16,            // 0x56 — 0.1 K
    // 0x58..0x69 are the Modbus coils 0x1200.. (BMS-Studio), bit for bit.
    // The status and flag bytes 0x60..0x6F, 0x8D and 0xDC..0xDE: `status_bits`, one module each.
    pub cell_low_map: u16,              // 0x58 — bit n: cell n+1 low-voltage alarm (alarms::voltage)
    pub cell_high_map: u16,             // 0x5A — bit n: cell n+1 high-voltage alarm
    pub low_temp_sensors: u8,           // 0x5C — bit n: sensor n+1 below a low-temperature limit (alarms::temperature)
    pub high_temp_sensors: u8,          // 0x5D — bit n: sensor n+1 above a high-temperature limit
    pub balance_mask: u16,              // 0x5E — cells being balanced (balance.rs; written to the AFE)
    pub pack_state: u8,                 // 0x60 — status_bits::state
    pub voltage_flags: u8,              // 0x61 — status_bits::voltage
    pub temperature_flags: u8,          // 0x62 — status_bits::temperature
    pub ambient_flags: u8,              // 0x63 — status_bits::ambient
    pub current_flags: u16,             // 0x64 — status_bits::current
    pub soc_balance_flags: u8,          // 0x66 — status_bits::soc_balance
    pub mosfet_flags: u8,               // 0x67 — status_bits::mosfet
    pub balance_flags: u8,              // 0x68 — status_bits::balance (C 0x08016008, `balance.rs`)
    pub failure_flags: u8,              // 0x69 — status_bits::failure
    pub request_flags: u8,              // 0x6A — status_bits::request (Modbus commands)
    pub cooling_flags: u8,              // 0x6B — status_bits::cooling
    pub gap_6c: u8,                     // 0x6C — unused in C
    pub parallel_link_flags: u8,        // 0x6D — parallel packs: PD5/PD6 seen, address pulses decoded (C 0x08010A18)
    pub gap_6e: u8,                     // 0x6E — unused in C
    pub direction_flags: u8,            // 0x6F — status_bits::direction
    pub pack_address: u8,               // 0x70 — Modbus/parallel address (C byte parser 0x080136C8 compares the
                                        //        RS485 #1 slave byte with it; set by the parallel-role state machine 0x08010A18, 0 standalone)
    pub parallel_role: u8,              // 0x71 — 0/1 standalone or master (parallel packs)
    pub addr_pulse_phase: u8,           // 0x72 — parallel packs: phase 0-5 of the address handshake on PD3/PD4
    pub parallel_pack_count: u8,        // 0x73 — parallel packs in the chain (1 standalone)
    pub slave_bus_init_done: u8,        // 0x74 — parallel packs: slave RS485 state cleared (C 0x0801356A)
    pub ntc_fault_map: u16,             // 0x75 — bit n cell sensor n+1, bit8 ambient, bit9 power: out of range (temp_filter.rs)
    pub cell_voltage_diff_mv: u16,      // 0x77 — max - min cell (C 0x0800D910)
    pub total_cell_voltage_mv: u32,     // 0x79 — sum of cells, capped 65000 (C 0x0800C510)
    pub static_balance_ticks: u32,      // 0x7D — cfg+0x9E × 36000 (C 0x0801448C)
    pub standby_timeout_ticks: u32,     // 0x81 — cfg+0xB6 × 36000 (C 0x0801448C), read by 0x0800D798
    pub filtered_current_a: i16,    // 0x85
    pub forced_output_ticks: u16,       // 0x87 — forced output (UV override) window, 0..cfg+0xB8 (alarms::voltage, C 0x0800E944)
    pub precharge_step_counter: u16,    // 0x89 — C 0x0801058C (0 off, 1-2 start, then steps; > timeout = done)
    pub filtered_current_10ma: i16,     // 0x8B
    pub current_flow: u8,               // 0x8D — status_bits::current_flow (current.rs, C 0x0800AAAC)
    pub forced_output_count: u16,       // 0x8E — completed forced output windows, up to cfg+0xBC (alarms::voltage)
    /// Shutdown / parallel power-off command state (1..4). Modbus 0x1517
    /// ("System Power Off") sets it to 2 (C 0x080127B2); the parallel master
    /// at 0x08012E68 broadcasts 0x1517 to the slaves from it.
    pub shutdown_command_state: u16,    // 0x90
    pub shutdown_progress_ms: u16,      // 0x92 — parallel shutdown timer, ms (LED blinker C 0x08019B3C)
    pub shutdown_slave_addr: u16,       // 0x94 — parallel shutdown: the slave being told (C 0x08012E48)
    pub gap_96: [u8; 2],                // 0x96-0x97 — unused in C
    pub current_cal_10ma: i16,          // 0x98 — calibrated current, 10 mA (C 0x080119EC)
    pub current_raw: i16,               // 0x9A — raw current-sense register 1
    pub current_zero_10ma: i16,         // 0x9C — added after calibration (never written in V1.43l)
    pub raw_cell_voltages: [u16; 16],   // 0x9E-0xBD — AFE raw cell readings
    // 0xBE..0xD1: the ten raw temperature channels (0.1 K) the filter averages
    // (temp_filter.rs, C 0x0800F338). The ADC task fills cells 1-4, ambient, power.
    pub raw_cell_temperatures: [i16; 8], // 0xBE-0xCD
    pub raw_ambient_temp: i16,          // 0xCE — filtered into 0x54
    pub raw_power_temp: i16,            // 0xD0 — filtered into 0x56
    pub gauge_bus_voltage_mv: i16,      // 0xD2 — current-sense chip register 2 x 125/100; nothing reads it
    pub current_temp_comp: i16,         // 0xD4 — the current temperature compensation applied, 0.01 % (cfg+0xDC bit7;
                                        //        `current::temp_comp_ppm`). C keeps its own correction term here (0x0800E340)
    pub systick_ms: u32,                // 0xD6 — C: +1 per 1 ms SysTick (0x08014851); not kept in Rust
    pub charge_voltage_limit_10mv: u16, // 0xDA — CAN CVL working copy of cfg+0xCA (C snapshots pack V here at cells-full)
    pub task_flags: u8,                 // 0xDC — status_bits::task
    pub misc_flags: u8,                 // 0xDD — status_bits::misc (LEDs, high-voltage latches, aerosol level from the bus)
    pub shutdown_flags: u8,             // 0xDE — status_bits::shutdown
}

/// Size of the C-compatible part of `BmsRuntimeState`.
pub const BMS_RUNTIME_C_SIZE: usize = 0xDF;

/// Coulomb counting state (coulomb_state_t)
#[repr(C, packed)]
#[derive(Clone, Copy)]
/// Coulomb counting state.
///
/// ptr_coulomb_state (0x200000A8) points to offset 0x18 within this struct.
/// The firmware uses BOTH positive and negative offsets from that pointer.
/// Absolute addresses: struct starts at 0x20000090.
///
/// Negative offsets (from ptr, = positive from struct start):
///   ptr-0x18 (abs 0x20000090): accumulated_charge (i32) — main charge integrator
///   ptr-0x14 (abs 0x20000094): accumulated_charge_hi (used as part of i32)
///   ptr-0x0C (abs 0x2000009C): charge_remainder (i32) — sub-tick accumulator
///
/// Positive offsets (from ptr):
///   ptr+0x00 .. +0x13: the 10 words Modbus FC04 0x2900 reads
///   (`modbus::system::soc_state`; confirmed in the C V1.43l emulator,
///   2026-11-26):
///   ptr+0x00 (abs 0x200000A8): charge_rate (i16) — charge per 100 ms tick, 10 mA
///   ptr+0x02: average cell temperature, 0.1 K (0x08014364)
///   ptr+0x04: lowest cell, mV; ptr+0x06: highest cell, mV (0x08014364)
///   ptr+0x08 (abs 0x200000B0): average cell voltage filtered at rest, mV (0x0800F0C0)
///   ptr+0x0C (abs 0x200000B4): temperature factor, ‰ (0x08010060)
///   ptr+0x0E (abs 0x200000B6): current factor, /10000 (0x0800FCB4)
///   ptr+0x10 (abs 0x200000B8): combined factor, ‰
///   ptr+0x12 (abs 0x200000BA): soc_permille (i16)
///   ptr+0x14 (abs 0x200000BC): soc_x_capacity (i32) — soc * capacity
///   ptr+0x18 (abs 0x200000C0): total_capacity_ticks (i32)
///   ptr+0x1C (abs 0x200000C4): energy_accumulator (i32)
///   ptr+0x20 (abs 0x200000C8): capacity_per_tick (i32)
///   ptr+0x24 (abs 0x200000CC): idle_discharge_timer (u32)
pub struct CoulombState {
    // Fields at negative offsets from ptr (struct start at abs 0x20000090)
    pub accumulated_charge: i32,        // abs 0x20000090 (ptr-0x18)
    pub reserved_n14: i32,              // abs 0x20000094 (ptr-0x14)
    pub reserved_n10: i32,              // abs 0x20000098 (ptr-0x10)
    pub charge_remainder: i32,          // abs 0x2000009C (ptr-0x0C)
    pub reserved_n08: i32,              // abs 0x200000A0 (ptr-0x08)
    pub reserved_n04: i32,              // abs 0x200000A4 (ptr-0x04)
    // ptr_coulomb_state points HERE (offset 0x18 in struct = abs 0x200000A8)
    pub charge_rate: i16,               // ptr+0x00 (abs 0x200000A8)
    pub avg_temperature: u16,           // ptr+0x02
    pub min_cell_mv: u16,               // ptr+0x04
    pub max_cell_mv: u16,               // ptr+0x06
    pub rest_cell_mv: u16,              // ptr+0x08 (was named cycle_count: wrong)
    pub reserved_0a: i16,               // ptr+0x0A (no writer found)
    pub temperature_factor: i16,        // ptr+0x0C
    pub current_factor: i16,            // ptr+0x0E
    pub combined_factor: i16,           // ptr+0x10
    pub soc_permille: i16,              // ptr+0x12
    pub soc_x_capacity: i32,            // ptr+0x14
    pub total_capacity_ticks: i32,      // ptr+0x18
    pub energy_accumulator: i32,        // ptr+0x1C
    pub capacity_per_tick: i32,         // ptr+0x20
    pub idle_discharge_timer: u32,      // ptr+0x24
}

/// EEPROM persistent data (eeprom_data_t)
///
/// Stored at RTC I2C register 0x14 (12 bytes). Validated by firmware:
///   - byte[11] must equal 0xA5 (magic sentinel)
///   - full_charge_capacity_wh must be > 0
///   - full_charge_capacity_wh must be >= remaining_capacity_wh
///
/// init_coulomb_state_from_eeprom (firmware 0x0800A894) reads:
///   +0x04 → full_charge_capacity_wh → runtime+0x06, config+0xB2
///   +0x06 → remaining_capacity_wh   → runtime+0x04, config+0xB4
///   SOC = remaining * 1000 / full_cap
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct EepromData {
    pub history_count: u16,             // 0x00 — history records stored (`crate::storage::history`; not the SOC)
    pub history_head: u16,              // 0x02 — next history slot
    pub full_charge_capacity_wh: u16,   // 0x04 — validated: must be > 0
    pub remaining_capacity_wh: u16,     // 0x06 — validated: must be <= full_cap
    pub total_discharge_10ah: u16,      // 0x08 — the total-discharge counter, 10 Ah (runtime+0x08)
    pub reserved: u8,                   // 0x0A
    pub magic: u8,                      // 0x0B — must be 0xA5
}

/// What the CAN task knows about the inverter: whether its keepalive frames
/// (0x305, 0x307; `can::task::process_rx_frame`) still arrive. DVCC halves
/// the charge current when they stop (`dvcc::DvccInputs::gx_comm_loss`).
/// Nothing the inverter sends can switch charging or discharging on or off.
#[derive(Clone, Copy)]
pub struct InverterFeedback {
    /// Keepalive received within the timeout.
    pub gx_alive: bool,
    /// Milliseconds since last GX keepalive (0x305)
    pub last_heartbeat_ms: u32,
    /// Total communication loss events (keepalive timeout exceeded)
    pub comm_loss_count: u16,
    /// Keepalive timeout threshold in milliseconds (default 600_000 = 10 min)
    pub keepalive_timeout_ms: u32,
    /// Whether we've ever received a 0x305 frame
    pub has_received_keepalive: bool,
}

impl InverterFeedback {
    /// No keepalive seen yet: no comm loss either.
    pub const fn new() -> Self {
        Self {
            gx_alive: false,
            last_heartbeat_ms: 0,
            comm_loss_count: 0,
            keepalive_timeout_ms: 600_000, // 10 minutes per Victron spec
            has_received_keepalive: false,
        }
    }

    /// Process a received 0x305 GX keepalive frame.
    pub fn handle_keepalive(&mut self) {
        self.has_received_keepalive = true;
        self.gx_alive = true;
        self.last_heartbeat_ms = 0;
    }

    /// Called every tick_ms milliseconds to update watchdog timers.
    /// Returns true if a comm loss event just occurred.
    pub fn tick(&mut self, tick_ms: u32) -> bool {
        if !self.has_received_keepalive {
            return false;
        }
        self.last_heartbeat_ms = self.last_heartbeat_ms.saturating_add(tick_ms);
        if self.gx_alive && self.last_heartbeat_ms > self.keepalive_timeout_ms {
            self.gx_alive = false;
            self.comm_loss_count = self.comm_loss_count.saturating_add(1);
            return true;
        }
        false
    }
}

// Compile-time size assertions
const _: () = assert!(core::mem::size_of::<BmsConfig>() == 0xE0);
const _: () = assert!(core::mem::size_of::<BmsRuntimeState>() == BMS_RUNTIME_C_SIZE);
const _: () = assert!(core::mem::offset_of!(BmsRuntimeState, charge_voltage_limit_10mv) == 0xDA);
const _: () = assert!(core::mem::offset_of!(BmsRuntimeState, cell_voltages) == 0x24);
const _: () = assert!(core::mem::offset_of!(BmsRuntimeState, cell_temperatures) == 0x44);
const _: () = assert!(core::mem::offset_of!(BmsRuntimeState, avg_power_temp) == 0x56);
const _: () = assert!(core::mem::offset_of!(BmsRuntimeState, cell_low_map) == 0x58);
const _: () = assert!(core::mem::size_of::<CoulombState>() == 0x40);
// Struct starts at abs 0x20000090, ptr_coulomb_state points to offset 0x18
const _: () = assert!(core::mem::size_of::<EepromData>() == 12);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_bms_config_struct_size() {
        assert_eq!(core::mem::size_of::<BmsConfig>(), 0xE0);
    }

    #[test]
    fn test_bms_runtime_struct_size() {
        assert_eq!(core::mem::size_of::<BmsRuntimeState>(), BMS_RUNTIME_C_SIZE);
    }

    #[test]
    fn test_bms_config_field_offsets() {
        assert_eq!(core::mem::offset_of!(BmsConfig, cells_in_series), 0x02);
        assert_eq!(core::mem::offset_of!(BmsConfig, cell_ov_protection_mv), 0x1A);
        assert_eq!(core::mem::offset_of!(BmsConfig, cell_uv_protection_mv), 0x22);
        assert_eq!(core::mem::offset_of!(BmsConfig, rated_capacity_ah100), 0xB0);
        assert_eq!(core::mem::offset_of!(BmsConfig, comp_res_lo_mohm), 0xC0);
        assert_eq!(core::mem::offset_of!(BmsConfig, cell_uv_failure_mv), 0x24);
        assert_eq!(core::mem::offset_of!(BmsConfig, charge_current_alarm_release_a), 0x2A);
        assert_eq!(core::mem::offset_of!(BmsConfig, secondary_charge_oc_a), 0x32);
        assert_eq!(core::mem::offset_of!(BmsConfig, secondary_discharge_oc_delay_ms), 0x40);
        assert_eq!(core::mem::offset_of!(BmsConfig, short_circuit_a), 0x42);
        assert_eq!(core::mem::offset_of!(BmsConfig, oc_release_delay_ticks), 0x46);
        assert_eq!(core::mem::offset_of!(BmsConfig, float_lock_current), 0x54);
        assert_eq!(core::mem::offset_of!(BmsConfig, forced_output_delay), 0xB8);
        assert_eq!(core::mem::offset_of!(BmsConfig, current_temp_coeff), 0xD2);
        assert_eq!(core::mem::offset_of!(BmsConfig, lock_switches), 0xD9);
        assert_eq!(core::mem::offset_of!(BmsConfig, function_switches), 0xDA);
    }

    // --- InverterFeedback ---

    #[test]
    fn test_inverter_feedback_defaults() {
        let inv = InverterFeedback::new();
        assert!(!inv.gx_alive);
        assert!(!inv.has_received_keepalive);
    }

    #[test]
    fn test_inverter_keepalive() {
        let mut inv = InverterFeedback::new();
        inv.handle_keepalive();
        assert!(inv.gx_alive);
        assert!(inv.has_received_keepalive);
        assert_eq!(inv.last_heartbeat_ms, 0);
    }

    #[test]
    fn test_inverter_keepalive_timeout() {
        let mut inv = InverterFeedback::new();
        inv.handle_keepalive();
        assert!(inv.gx_alive);

        // Tick past timeout
        for _ in 0..601 {
            inv.tick(1000);
        }
        assert!(!inv.gx_alive);
        assert_eq!(inv.comm_loss_count, 1);
    }

    #[test]
    fn test_inverter_keepalive_refresh() {
        let mut inv = InverterFeedback::new();
        inv.handle_keepalive();

        // Almost timeout
        for _ in 0..599 {
            inv.tick(1000);
        }
        assert!(inv.gx_alive);

        // Refresh
        inv.handle_keepalive();
        assert_eq!(inv.last_heartbeat_ms, 0);

        // Another 599 seconds — still alive
        for _ in 0..599 {
            inv.tick(1000);
        }
        assert!(inv.gx_alive);
        assert_eq!(inv.comm_loss_count, 0);
    }

    #[test]
    fn test_inverter_no_tick_before_first_keepalive() {
        let mut inv = InverterFeedback::new();
        // No keepalive received yet — tick should be no-op
        let loss = inv.tick(1_000_000);
        assert!(!loss);
        assert!(!inv.gx_alive); // stays false, no comm loss event
        assert_eq!(inv.comm_loss_count, 0);
    }

    #[test]
    fn test_comm_loss_count_saturates() {
        let mut inv = InverterFeedback::new();
        inv.comm_loss_count = u16::MAX;
        inv.handle_keepalive();
        inv.tick(700_000); // timeout
        assert_eq!(inv.comm_loss_count, u16::MAX); // no overflow
    }
}

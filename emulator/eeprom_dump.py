#!/usr/bin/env python3
"""
Seplos BMS EEPROM / Flash Config Dump Tool

Reads eeprom.bin and bms_config.json and displays all settings
in human-readable form. Can also edit values.

Usage:
    python3 eeprom_dump.py                     # dump all
    python3 eeprom_dump.py --eeprom eeprom.bin # dump EEPROM event log
    python3 eeprom_dump.py --flash             # dump flash config
    python3 eeprom_dump.py --set cell_ov_threshold_mv=3650
"""

import struct
import json
import sys
import os
import argparse
from datetime import datetime

# ============================================================================
# bms_config_t field definitions: (offset, size, name, unit, description)
# ============================================================================

CONFIG_FIELDS = [
    # Battery basics
    (0x00, 'H', 'battery_type',              '',      'Chemistry: 0=LiFePO4, 1=Li-ion'),
    (0x02, 'H', 'cells_in_series',           '',      'Number of cells in series (max 16)'),
    (0x04, 'H', 'temp_sensor_count',         '',      'Number of temperature sensors'),
    (0x06, 'H', 'config_06',                 '',      'Reserved'),

    # Pack voltage protection
    (0x08, 'H', 'pack_ov_release_mv',        'mV',    'Pack over-voltage release'),
    (0x0A, 'H', 'pack_ov_threshold_mv',      'mV',    'Pack over-voltage alarm'),
    (0x0C, 'H', 'pack_ov_protection_mv',     'mV',    'Pack over-voltage protection'),
    (0x0E, 'H', 'charge_voltage_limit_10mv', '×10mV', 'Charge voltage limit'),
    (0x10, 'H', 'pack_uv_release_mv',        'mV',    'Pack under-voltage release'),
    (0x12, 'H', 'pack_uv_threshold_mv',      'mV',    'Pack under-voltage alarm'),

    # Cell voltage protection
    (0x14, 'H', 'cell_uv_threshold_mv',      'mV',    'Cell under-voltage threshold'),
    (0x16, 'H', 'cell_uv_release_mv',        'mV',    'Cell under-voltage release'),
    (0x18, 'H', 'cell_uv_protection_mv',     'mV',    'Cell under-voltage protection'),
    (0x1A, 'H', 'cell_ov_threshold_mv',      'mV',    'Cell over-voltage threshold (<4100=LiFePO4)'),
    (0x1C, 'H', 'cell_ov_release_mv',        'mV',    'Cell over-voltage release'),
    (0x1E, 'H', 'cell_ov_protection_mv',     'mV',    'Cell over-voltage protection'),

    # Pack protection (extended)
    (0x20, 'H', 'pack_ov_prot_release_mv',   'mV',    'Pack OV protection release'),
    (0x22, 'H', 'pack_ov_prot_threshold_mv', 'mV',    'Pack OV protection threshold'),
    (0x24, 'H', 'pack_uv_prot_threshold_mv', 'mV',    'Pack UV protection threshold'),
    (0x26, 'H', 'vdiff_prot_threshold_mv',   'mV',    'Voltage diff protection threshold'),
    (0x28, 'H', 'vdiff_prot_release_mv',     'mV',    'Voltage diff protection release'),
    (0x2A, 'H', 'discharge_oc_release_10ma', '×10mA', 'Discharge over-current release'),
    (0x2C, 'H', 'charge_oc_release_10ma',    '×10mA', 'Charge over-current release'),

    # Over-current protection
    (0x2E, 'H', 'charge_oc_threshold_10ma',  '×10mA', 'Charge over-current threshold'),
    (0x30, 'H', 'charge_oc_delay_ticks',     'ticks',  'Charge OC debounce delay'),
    (0x32, 'H', 'discharge_oc_threshold_10ma','×10mA','Discharge over-current threshold'),
    (0x34, 'H', 'discharge_oc_delay_ticks',  'ticks',  'Discharge OC debounce delay'),
    (0x36, 'H', 'secondary_oc_threshold',    '×10mA', 'Secondary OC threshold'),
    (0x38, 'H', 'secondary_oc_delay',        'ticks',  'Secondary OC delay'),

    # Short circuit
    (0x3A, 'H', 'short_circuit_threshold_10ma','×10mA','Short circuit threshold'),
    (0x3C, 'H', 'short_circuit_delay_ticks', 'ticks',  'Short circuit debounce delay'),

    # Discharge OC level 2
    (0x3E, 'H', 'discharge_oc2_threshold_10ma','×10mA','Discharge OC level 2 threshold'),
    (0x40, 'H', 'discharge_oc2_delay_ticks', 'ticks',  'Discharge OC level 2 delay'),
    (0x42, 'H', 'config_42',                 '',       'Reserved'),
    (0x44, 'H', 'config_44',                 '',       'Reserved'),

    # Recovery and timing
    (0x46, 'H', 'fault_recovery_delay',      'ticks',  'Fault auto-recovery delay'),
    (0x48, 'H', 'protection_delay_ms',       'ms',     'Protection trigger delay'),
    (0x4A, 'H', 'mosfet_retry_delay',        'ticks',  'MOSFET retry delay'),
    (0x4C, 'H', 'auto_recovery_oc_threshold','×10mA', 'Auto-recovery OC threshold'),
    (0x4E, 'H', 'auto_recovery_oc_delay',    'ticks',  'Auto-recovery OC delay'),
    (0x50, 'H', 'config2_compare_1',         '',       'Flash config2 comparison byte 1'),
    (0x52, 'H', 'config2_compare_2',         '',       'Flash config2 comparison byte 2'),
    (0x54, 'H', 'config_54',                 '',       'Reserved'),
    (0x56, 'H', 'config_56',                 '',       'Reserved'),

    # Precharge
    (0x58, 'H', 'precharge_voltage_min_10mv','×10mV', 'Precharge minimum voltage'),
    (0x5A, 'H', 'precharge_voltage_max_10mv','×10mV', 'Precharge maximum voltage'),
    (0x5C, 'H', 'precharge_step_count',      '',       'Precharge step count'),

    # Charge temperature limits
    (0x5E, 'H', 'charge_temp_high_release',  'K×10',  'Charge high temp release'),
    (0x60, 'H', 'charge_temp_high_threshold','K×10',  'Charge high temp threshold'),
    (0x62, 'H', 'charge_temp_high_prot',     'K×10',  'Charge high temp protection'),
    (0x64, 'H', 'charge_temp_high_prot_rel', 'K×10',  'Charge high temp protection release'),
    (0x66, 'H', 'charge_temp_low_threshold', 'K×10',  'Charge low temp threshold'),
    (0x68, 'H', 'charge_temp_low_release',   'K×10',  'Charge low temp release'),
    (0x6A, 'H', 'charge_temp_low_prot',      'K×10',  'Charge low temp protection'),
    (0x6C, 'H', 'charge_temp_low_prot_rel',  'K×10',  'Charge low temp protection release'),

    # Discharge temperature limits
    (0x6E, 'H', 'discharge_temp_high_release','K×10', 'Discharge high temp release'),
    (0x70, 'H', 'discharge_temp_high_threshold','K×10','Discharge high temp threshold'),
    (0x72, 'H', 'chg_temp_alarm_high_release','K×10', 'Charge temp alarm high release'),
    (0x74, 'H', 'chg_temp_alarm_high_threshold','K×10','Charge temp alarm high threshold'),
    (0x76, 'H', 'discharge_temp_low_release','K×10',  'Discharge low temp release'),
    (0x78, 'H', 'discharge_temp_low_threshold','K×10','Discharge low temp threshold'),
    (0x7A, 'H', 'chg_temp_alarm_low_release','K×10',  'Charge temp alarm low release'),
    (0x7C, 'H', 'chg_temp_alarm_low_threshold','K×10','Charge temp alarm low threshold'),

    # Voltage difference alarms
    (0x7E, 'H', 'vdiff_alarm2_release_mv',   'mV',    'Voltage diff alarm L2 release'),
    (0x80, 'H', 'vdiff_alarm2_threshold_mv', 'mV',    'Voltage diff alarm L2 threshold'),
    (0x82, 'H', 'vdiff_alarm_release_mv',    'mV',    'Voltage diff alarm release'),
    (0x84, 'H', 'vdiff_alarm_threshold_mv',  'mV',    'Voltage diff alarm threshold'),
    (0x86, 'H', 'vdiff_warn2_release_mv',    'mV',    'Voltage diff warning L2 release'),
    (0x88, 'H', 'vdiff_warn2_threshold_mv',  'mV',    'Voltage diff warning L2 threshold'),
    (0x8A, 'H', 'vdiff_warn_release_mv',     'mV',    'Voltage diff warning release'),
    (0x8C, 'H', 'vdiff_warn_threshold_mv',   'mV',    'Voltage diff warning threshold'),

    # MOSFET / heating temperature
    (0x8E, 'H', 'mosfet_temp_warn_release',  'K×10',  'MOSFET temp warning release'),
    (0x90, 'H', 'mosfet_temp_warn_threshold','K×10',  'MOSFET temp warning threshold'),
    (0x92, 'H', 'mosfet_temp_alarm_release', 'K×10',  'MOSFET temp alarm release'),
    (0x94, 'H', 'mosfet_temp_alarm_threshold','K×10', 'MOSFET temp alarm threshold'),
    (0x96, 'H', 'heating_temp_release',      'K×10',  'Heating activation release'),
    (0x98, 'H', 'heating_temp_threshold',    'K×10',  'Heating activation threshold'),

    # Cell balancing
    (0x9A, 'H', 'balance_start_voltage_mv',  'mV',    'Cell balance start voltage'),
    (0x9C, 'H', 'balance_stop_voltage_mv',   'mV',    'Cell balance stop voltage'),

    # Capacity
    (0x9E, 'H', 'rated_capacity_ah',         'Ah',    'Rated discharge capacity'),
    (0xA0, 'H', 'config_a0',                 '',       'Reserved'),
    (0xA2, 'H', 'balance_vdiff_threshold',   'mV',    'Balance voltage diff activation'),
    (0xA4, 'H', 'config_a4',                 '',       'Reserved'),

    # SOC derating
    (0xA6, 'H', 'soc_correction_temp',       'K×10',  'SOC correction temperature threshold'),
    (0xA8, 'H', 'soc_low_alarm_release',     '‰',    'SOC low alarm release (permille)'),
    (0xAA, 'H', 'soc_low_alarm_threshold',   '‰',    'SOC low alarm threshold (permille)'),
    (0xAC, 'H', 'soc_low_prot_release',      '‰',    'SOC low protection release (permille)'),
    (0xAE, 'H', 'soc_low_prot_threshold',    '‰',    'SOC low protection threshold (permille)'),

    # Misc
    (0xB0, 'H', 'nominal_voltage_mv',        'mV',    'Nominal battery voltage'),
    (0xB2, 'H', 'remaining_capacity_wh',     'Wh',    'Remaining capacity (from EEPROM)'),
    (0xB4, 'H', 'eeprom_capacity_copy',      'Wh',    'EEPROM capacity copy'),
    (0xB6, 'H', 'charge_capacity_ah',        'Ah',    'Charge capacity'),
    (0xB8, 'H', 'max_balance_current_ma',    'mA',    'Max balance current (max 3000)'),
    (0xBA, 'H', 'config_ba',                 '',       'Reserved'),
    (0xBC, 'H', 'soc_correction_cycle_count','',       'SOC correction max cycle count'),
    (0xBE, 'H', 'config_be',                 '',       'Reserved'),
    (0xC0, 'H', 'config_c0',                 '',       'Reserved'),
    (0xC2, 'H', 'config_c2',                 '',       'Reserved'),
    (0xC4, 'H', 'config_c4',                 '',       'Reserved'),
    (0xC6, 'H', 'cell_high_warn_threshold',  'mV',    'Cell high voltage warning threshold'),
    (0xC8, 'H', 'cell_high_warn_release',    'mV',    'Cell high voltage warning release'),
    (0xCA, 'H', 'charge_current_limit_10ma', '×10mA', 'Charge current limit'),
    (0xCC, 'H', 'config_cc',                 '',       'Reserved'),
    (0xCE, 'H', 'config_ce',                 '',       'Reserved'),
    (0xD0, 'H', 'parallel_module_config',    '',       'Parallel module configuration'),
    (0xD2, 'H', 'config_d2',                 '',       'Reserved'),

    # Flag bytes
    (0xD4, 'B', 'alarm_enable_1',            'flags',  'Alarm enables 1 (UV/OV/OC/temp)'),
    (0xD5, 'B', 'alarm_enable_2',            'flags',  'Alarm enables 2 (temp alarms)'),
    (0xD6, 'B', 'warning_enable_1',          'flags',  'Warning enables (vdiff/mosfet/heating)'),
    (0xD7, 'B', 'warning_enable_2',          'flags',  'Warning enables 2 (imbalance)'),
    (0xD8, 'B', 'protection_config',         'flags',  'Protection config (OC/SC enables)'),
    (0xD9, 'B', 'system_enable',             'flags',  'System enables (recovery/invert)'),
    (0xDA, 'B', 'comm_config',               'flags',  'Comm config (SOC/precharge/auto)'),
    (0xDB, 'B', 'balance_config',            'flags',  'Balance config (enable/direction)'),
    (0xDC, 'B', 'advanced_config',           'flags',  'Advanced config (CAN2/DC/SOC)'),
    (0xDD, 'B', 'debug_flags',               'flags',  'Debug/bootloader flags'),
    (0xDE, 'B', 'config_de',                 'flags',  'Debug trigger flags'),
    (0xDF, 'B', 'config_df',                 '',       'Reserved'),

    # Checksum
    (0xE0, 'I', 'checksum',                  '',       'Config checksum (~sum-1 of 0x00-0xDF as u32)'),
]

# Flag bit definitions
FLAG_DEFS = {
    'alarm_enable_1': [
        (0, 'cell_UV'), (1, 'cell_OV'), (2, 'charge_OC'), (3, 'pack_OV'),
        (4, 'charge_OC_prot'), (5, 'pack_OV_prot'), (6, 'dchg_temp_lo'), (7, 'pack_UV_prot'),
    ],
    'protection_config': [
        (1, 'current_prot'), (2, 'discharge_OC'), (4, 'short_circuit'), (5, 'discharge_OC_L2'),
    ],
    'system_enable': [
        (0, 'fault_recovery'), (5, 'discharge_invert'),
    ],
    'comm_config': [
        (0, 'SOC_derating'), (1, 'current_derating'), (4, 'RTC_present'),
        (5, 'SOC_correction'), (6, 'precharge'), (7, 'auto_recovery'),
    ],
    'balance_config': [
        (0, 'balance_enable'), (1, 'balance_dir'), (2, 'idle_discharge'), (3, 'balance_vdiff'),
    ],
    'advanced_config': [
        (1, 'CAN2_RS485_2'), (2, 'DC_protection'), (3, 'SOC_volt_corr'),
        (4, 'pack_volt_mode'), (5, 'emergency_gpio'), (6, 'gpio_polarity'),
    ],
}


def kelvin10_to_celsius(val):
    """Convert kelvin-offset×10 to Celsius string."""
    if val == 0:
        return "0 (not set)"
    c = (val - 2731) / 10.0
    return f"{c:.1f}°C"


def format_flags(name, val):
    """Format flag byte with bit descriptions."""
    bits = FLAG_DEFS.get(name, [])
    active = []
    for bit, label in bits:
        if val & (1 << bit):
            active.append(label)
    if active:
        return f"0x{val:02X} [{', '.join(active)}]"
    return f"0x{val:02X}"


def dump_flash_config(data, show_zero=False):
    """Print flash config fields in human-readable form."""
    print("=" * 72)
    print("  BMS Flash Configuration (bms_config_t)")
    print("=" * 72)

    section = None
    for offset, fmt, name, unit, desc in CONFIG_FIELDS:
        val = struct.unpack_from(f'<{fmt}', data, offset)[0]

        if not show_zero and val == 0 and name.startswith('config_'):
            continue

        # Section headers
        new_section = None
        if offset == 0x00: new_section = "Battery"
        elif offset == 0x08: new_section = "Pack Voltage Protection"
        elif offset == 0x14: new_section = "Cell Voltage Protection"
        elif offset == 0x2E: new_section = "Over-Current Protection"
        elif offset == 0x3A: new_section = "Short Circuit"
        elif offset == 0x46: new_section = "Timing / Recovery"
        elif offset == 0x58: new_section = "Precharge"
        elif offset == 0x5E: new_section = "Temperature Limits (Charge)"
        elif offset == 0x6E: new_section = "Temperature Limits (Discharge)"
        elif offset == 0x7E: new_section = "Voltage Difference Alarms"
        elif offset == 0x8E: new_section = "MOSFET / Heating Temperature"
        elif offset == 0x9A: new_section = "Cell Balancing"
        elif offset == 0x9E: new_section = "Capacity"
        elif offset == 0xA6: new_section = "SOC Derating"
        elif offset == 0xB0: new_section = "Misc"
        elif offset == 0xD4: new_section = "Enable Flags"

        if new_section and new_section != section:
            section = new_section
            print(f"\n  --- {section} ---")

        # Format value
        if unit == 'flags':
            val_str = format_flags(name, val)
        elif unit.startswith('K'):
            val_str = f"{val} ({kelvin10_to_celsius(val)})"
        elif unit and val > 0:
            val_str = f"{val} {unit}"
        else:
            val_str = str(val)

        if not show_zero and val == 0:
            continue

        print(f"  0x{offset:02X}  {name:36s} = {val_str:20s}  {desc}")

    # Verify checksum: ~sum-1 of 32-bit words
    acc = 0
    for i in range(0, 0xE0, 4):
        acc = (acc + struct.unpack_from('<I', data, i)[0]) & 0xFFFFFFFF
    expected = (~acc - 1) & 0xFFFFFFFF
    actual = struct.unpack_from('<I', data, 0xE0)[0]
    ck = "OK" if expected == actual else f"MISMATCH (expected 0x{expected:08X})"
    print(f"\n  Checksum: 0x{actual:08X} — {ck}")
    print()


def dump_eeprom_data(data):
    """Print eeprom_data_t (12 bytes from RTC register 0x14)."""
    if len(data) < 12:
        print("  eeprom_data_t: insufficient data")
        return

    print("=" * 72)
    print("  EEPROM Runtime Data (eeprom_data_t, from RTC SRAM)")
    print("=" * 72)

    fields = [
        (0x00, 'H', 'log_count',           'Log entries written'),
        (0x02, 'H', 'log_write_index',     'Ring buffer write position'),
        (0x04, 'H', 'remaining_capacity_wh','Remaining capacity (Wh)'),
        (0x06, 'H', 'remaining_capacity_copy','Remaining capacity copy (Wh)'),
        (0x08, 'h', 'cycle_count',          'Battery cycle count'),
        (0x0A, 'H', 'reserved',             'Reserved'),
    ]
    for offset, fmt, name, desc in fields:
        val = struct.unpack_from(f'<{fmt}', data, offset)[0]
        print(f"  0x{offset:02X}  {name:28s} = {val:8d}  {desc}")
    print()


def dump_eeprom_event_log(eeprom_data, cells_in_series=8):
    """Parse and display EEPROM event log entries."""
    print("=" * 72)
    print("  EEPROM Event Log (24Cxx, 80-byte records)")
    print("=" * 72)

    # Each record is at (index * 128) bytes, up to 512 entries
    entry_count = 0
    for slot in range(512):
        base = slot * 128
        if base + 80 > len(eeprom_data):
            break

        record = eeprom_data[base:base + 80]

        # Check if slot has data (not all zeros/FF)
        if record == b'\x00' * 80 or record == b'\xFF' * 80:
            continue

        entry_count += 1

        # Parse timestamp (big-endian BCD)
        year = struct.unpack_from('>H', record, 0x04)[0]
        month = record[0x06]
        day = record[0x07]
        hour = record[0x08]
        minute = record[0x09]
        second = record[0x0A]
        marker = record[0x0B]

        # Parse BMS data (big-endian)
        pack_v = struct.unpack_from('>H', record, 0x16)[0]
        pack_i = struct.unpack_from('>h', record, 0x18)[0]
        remaining_wh = struct.unpack_from('>H', record, 0x1A)[0]
        full_wh = struct.unpack_from('>H', record, 0x1C)[0]
        cycles = struct.unpack_from('>H', record, 0x1E)[0]
        soc = struct.unpack_from('>H', record, 0x20)[0]

        # Fault flags (10 bytes at 0x0C)
        fault_bytes = record[0x0C:0x16]

        # Cell voltages (big-endian)
        cells = []
        for i in range(cells_in_series):
            if 0x42 + i * 2 + 2 <= len(record):
                cv = struct.unpack_from('>H', record, 0x42 + i * 2)[0]
                cells.append(cv)

        # Display
        ts = f"{year:04d}-{month:02d}-{day:02d} {hour:02d}:{minute:02d}:{second:02d}"
        print(f"\n  [{slot:3d}] {ts}")
        print(f"        Pack: {pack_v/100:.2f}V  {pack_i/100:.2f}A  "
              f"SOC={soc/10:.1f}%  {remaining_wh}Wh/{full_wh}Wh  "
              f"Cycles={cycles}")
        if any(c > 0 for c in cells):
            print(f"        Cells: {' '.join(f'{c}' for c in cells)} mV")
        if any(b != 0 for b in fault_bytes):
            print(f"        Faults: {fault_bytes.hex()}")

    if entry_count == 0:
        print("\n  (no event log entries)")
    else:
        print(f"\n  Total: {entry_count} entries")
    print()


def dump_eeprom_raw(eeprom_data, max_bytes=256):
    """Hex dump of raw EEPROM content."""
    print("=" * 72)
    print("  Raw EEPROM Content (first non-zero region)")
    print("=" * 72)

    # Find first non-zero region
    for i in range(0, min(len(eeprom_data), max_bytes), 16):
        line = eeprom_data[i:i+16]
        if any(b != 0 for b in line):
            hex_str = ' '.join(f'{b:02x}' for b in line)
            ascii_str = ''.join(chr(b) if 32 <= b < 127 else '.' for b in line)
            print(f"  {i:04x}: {hex_str:48s} {ascii_str}")
    print()


def load_flash_config_from_json(config_path):
    """Load bms_config.json and build flash config block."""
    if not os.path.exists(config_path):
        return None
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from seplos_emu import build_flash_config, load_bms_config
    cfg = load_bms_config(config_path)
    return build_flash_config(cfg)


def set_config_value(config_path, assignments):
    """Modify values in bms_config.json."""
    if not os.path.exists(config_path):
        print(f"Config file not found: {config_path}")
        return

    with open(config_path) as f:
        cfg = json.load(f)

    # Build field name → JSON path lookup
    json_paths = {
        'cells_in_series': ('battery', 'cells_in_series'),
        'battery_type': ('battery', 'battery_type'),
        'rated_capacity_ah': ('battery', 'rated_capacity_ah'),
        'charge_capacity_ah': ('battery', 'charge_capacity_ah'),
        'pack_ov_threshold_mv': ('protection', 'pack_ov_threshold_mv'),
        'pack_ov_release_mv': ('protection', 'pack_ov_release_mv'),
        'pack_uv_threshold_mv': ('protection', 'pack_uv_threshold_mv'),
        'pack_uv_release_mv': ('protection', 'pack_uv_release_mv'),
        'cell_ov_threshold_mv': ('protection', 'cell_ov_threshold_mv'),
        'cell_ov_release_mv': ('protection', 'cell_ov_release_mv'),
        'cell_uv_threshold_mv': ('protection', 'cell_uv_threshold_mv'),
        'cell_uv_release_mv': ('protection', 'cell_uv_release_mv'),
        'charge_oc_threshold_10ma': ('protection', 'charge_oc_threshold_10ma'),
        'discharge_oc_threshold_10ma': ('protection', 'discharge_oc_threshold_10ma'),
        'protection_delay_ms': ('protection', 'protection_delay_ms'),
        'vdiff_alarm_threshold_mv': ('protection', 'vdiff_alarm_threshold_mv'),
        'vdiff_alarm_release_mv': ('protection', 'vdiff_alarm_release_mv'),
        'vdiff_warn_threshold_mv': ('protection', 'vdiff_warn_threshold_mv'),
        'vdiff_warn_release_mv': ('protection', 'vdiff_warn_release_mv'),
        'max_balance_current_ma': ('protection', 'max_balance_current_ma'),
    }

    for assignment in assignments:
        if '=' not in assignment:
            print(f"Invalid assignment: {assignment} (use name=value)")
            continue
        name, val_str = assignment.split('=', 1)
        name = name.strip()
        try:
            value = int(val_str.strip())
        except ValueError:
            print(f"Invalid value: {val_str}")
            continue

        path = json_paths.get(name)
        if path:
            section, key = path
            if section not in cfg:
                cfg[section] = {}
            cfg[section][key] = value
            print(f"  Set {section}.{key} = {value}")
        else:
            # Try direct field name in protection section
            if 'protection' not in cfg:
                cfg['protection'] = {}
            cfg['protection'][name] = value
            print(f"  Set protection.{name} = {value}")

    with open(config_path, 'w') as f:
        json.dump(cfg, f, indent=4)
    print(f"\nSaved to {config_path}")


def main():
    parser = argparse.ArgumentParser(
        description="Seplos BMS EEPROM / Flash Config Dump Tool")
    parser.add_argument("--eeprom", default="eeprom.bin",
                        help="EEPROM binary file (default: eeprom.bin)")
    parser.add_argument("--config", "-c", default="bms_config.json",
                        help="BMS config JSON file (default: bms_config.json)")
    parser.add_argument("--flash", action="store_true",
                        help="Dump flash config (generated from JSON)")
    parser.add_argument("--log", action="store_true",
                        help="Dump EEPROM event log entries")
    parser.add_argument("--raw", action="store_true",
                        help="Hex dump of raw EEPROM content")
    parser.add_argument("--all-fields", action="store_true",
                        help="Show all fields including zero values")
    parser.add_argument("--set", nargs='+', metavar="NAME=VALUE",
                        help="Set config values (e.g. --set cell_ov_threshold_mv=3650)")
    args = parser.parse_args()

    # Handle --set
    if args.set:
        set_config_value(args.config, args.set)
        return

    # Default: show everything available
    show_all = not (args.flash or args.log or args.raw)

    # Flash config from JSON
    if args.flash or show_all:
        flash_data = load_flash_config_from_json(args.config)
        if flash_data:
            dump_flash_config(flash_data, show_zero=args.all_fields)
        elif show_all:
            print(f"  (no config file: {args.config})")

    # EEPROM data
    if os.path.exists(args.eeprom):
        eeprom_data = open(args.eeprom, 'rb').read()

        if args.raw or show_all:
            dump_eeprom_raw(eeprom_data)

        if args.log or show_all:
            dump_eeprom_event_log(eeprom_data)
    elif show_all:
        print(f"  (no EEPROM file: {args.eeprom})")


if __name__ == "__main__":
    main()

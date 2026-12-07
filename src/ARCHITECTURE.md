# Seplos BMS Firmware Architecture

Rust reimplementation of the Seplos 48200_APP_V1.43l firmware.
Target: STM32F105VC (connectivity line, 256K flash / 64K RAM; thumbv7m-none-eabi), no_std, Embassy async runtime.

## Communication Interfaces

> **Current Rust wiring (see `src/main.rs`):** the diagram below describes the
> original firmware's logical interfaces. The Rust port currently drives:
> Pylon or Victron CAN on **CAN2** (PB5/PB6, remapped), Modbus RTU on **UART4**
> (PC10/PC11, RS485 #1, the PC port, 19200, DMA2 CH3/CH5, pack address),
> RS485 #2 on PA2/PA3 by config+0xDC bit1 "LCD display" (set: **USART2**
> display bus, Modbus at 0xE0 only, as C 0x080104BC/0x080136C8; clear: no
> UART, the aerosol dry-contact input; the development pack's LCD), and the inverter
> RS485 port on **UART5** (PC12/PD2): off in OpenSeplos, which has no RS485
> inverter protocol (the ASCII one is retired to `attic/rs485_ascii.rs`; an RS485
> entry runs as Pylon CAN, `protocol.rs`). USART1 is not used by V1.43l; USART3 is not mapped yet.

The BMS runs two independent communication interfaces simultaneously on
separate peripherals:

```
                    ┌──────────────────────┐
                    │     Seplos BMS       │
                    │   (STM32F105VC)      │
                    │                      │
   RS485 #1 / BLE   │  ┌────────────────┐  │  CAN / RS485 #2
  ◄────────────────►│  │  Modbus RTU    │  │◄─────────────────►  Inverter
   (USART1)         │  │  (always on)   │  │  (CAN1/CAN2 or     or LCD
                    │  └────────────────┘  │   USART2)           display
                    │                      │
                    │  ┌────────────────┐  │
                    │  │  Protocol      │  │
                    │  │ Dispatch [0-20]│  │
                    │  └────────────────┘  │
                    └──────────────────────┘
```

### 1. Modbus RTU — Management Interface (always active)

- **Port:** RS485 #1 (USART1) + BLE bridge
- **Purpose:** Configuration, monitoring, and control
- **Direction:** Request/response (external master polls BMS)
- **Functions:**
  - FC 0x01: Read coils (status bits)
  - FC 0x04: Read input registers (telemetry, config readback)
  - FC 0x0F: Write coils (config bit writes)
  - FC 0x10: Write registers (config, commands 0x1500-0x151D)
- **Users:** Seplos mobile app (BLE), monitoring tools, integrators
- **Details:** [comms/modbus/REGISTERS.md](comms/modbus/REGISTERS.md)

### 2. Protocol Dispatch — Inverter/Display Interface (configurable)

- **Port:** CAN bus (CAN1/CAN2) or RS485 #2 (USART2)
- **Purpose:** Battery telemetry to inverter or LCD display
- **Selection:** `protocol_index` in config (0-20), applied at startup
- **Direction:** Depends on protocol (push or request/response)

The dispatch table at RAM 0x20000110 holds 21 protocol entries, each with
6 function pointers (24 bytes). The active protocol is called from:
- CAN RX ISR → `fn_rx_handler` (on every received CAN frame)
- Timer tick → `fn_telemetry_send` (periodic telemetry push)

| Index | Protocol | Bus | Baud |
|-------|----------|-----|------|
| 0-4 | Pylon CAN v2.0 (various inverters) | CAN | 500k |
| 5 | Victron CAN (MultiPlus-II) | CAN | 500k |
| 6 | Studer CAN | CAN | 500k |
| 7 | SMA CAN | CAN | 500k |
| 8-12 | Custom CAN (Growatt, Deye, etc.) | CAN | 250k |
| 13 | **XZH-LCD (Seplos ASCII over RS485)** | RS485 | 19.2k |
| 14-15 | Custom CAN (Hengrui, NPP) | CAN | 250k |
| 16 | Victron/MUST CAN | CAN | 100k |
| 17-18 | Custom CAN (Yang, M5000) | CAN | 250k |
| 19-20 | Pylon CAN (Goodwe, generic) | CAN | 500k |

- **Details:** [comms/can/PROTOCOLS.md](comms/can/PROTOCOLS.md)
- **XZH-LCD:** [comms/can/XZH_LCD.md](comms/can/XZH_LCD.md)

### Key Distinction

| | Modbus RTU | Protocol Dispatch |
|---|-----------|-------------------|
| **When** | Always active | Selected by config |
| **Where** | RS485 #1 / BLE | CAN or RS485 #2 |
| **Who** | App, tools, integrators | Inverter or LCD display |
| **What** | Read/write config + commands | Battery telemetry output |
| **How** | Standard Modbus RTU (binary, CRC-16) | Protocol-specific (CAN frames, Seplos ASCII, etc.) |

## Runtime Data Flow

```
  ┌─────────┐     ┌──────────────┐     ┌──────────────┐
  │  AFE /  │────►│  BmsRuntime  │────►│  Modbus RTU  │──► RS485 #1
  │  ADC    │     │  State       │     └──────────────┘
  └─────────┘     │  (0xDF bytes)│     ┌──────────────┐
                  │              │────►│  Protocol     │──► CAN / RS485 #2
  ┌─────────┐     │  - voltages  │     │  Dispatch     │
  │  Config  │────►│  - current   │     └──────────────┘
  │  (flash) │     │  - temps     │
  │  0xDD B  │     │  - SOC       │     ┌──────────────┐
  └─────────┘     │  - flags     │────►│  Protection  │──► MOSFET control
                  └──────────────┘     │  & Derating  │    Buzzer, LEDs
                                       └──────────────┘
  ┌─────────┐     ┌──────────────┐
  │  EEPROM  │◄──►│  Coulomb     │
  │  12 bytes│     │  Counting    │
  └─────────┘     │  (SOC/SOH)   │
                  └──────────────┘
```

### Core Data Structures

| Struct | Size | Location | Purpose |
|--------|------|----------|---------|
| `BmsConfig` | 0xDD (221 B) | Flash | Cell counts, thresholds, protection config |
| `BmsRuntimeState` | 0xDF (223 B) | RAM | Live telemetry, flags, MOSFET state |
| `CoulombState` | 0x28 (40 B) | RAM | Charge integration, SOC tracking |
| `EepromData` | 12 B | EEPROM | Persistent SOC, capacity, cycle count |

See [config/types.rs](config/types.rs) for struct definitions with field-level
offset comments.

### Key Runtime Flags

| Byte | Offset | Purpose |
|------|--------|---------|
| `request_flags` | +0x6A | Modbus commands: MOSFET tests, power off, timed recording (`status_bits::request`) |
| `misc_flags` | +0xDD | LED refresh, button at power-up, high-voltage latches, aerosol level from the bus (`status_bits::misc`) |
| `shutdown_flags` | +0xDE | Shutdown, deep sleep, external switch off, beep, cells full (`status_bits::shutdown`) |

All status and flag bytes: `src/config/status_bits.rs`; the config switch bytes
cfg+0xD4..0xDD: `src/config/switches.rs`.

Controlled by Modbus write commands 0x1510-0x151D. See
[comms/modbus/REGISTERS.md](comms/modbus/REGISTERS.md) for full flag documentation.

## Flash Memory Layout

```
0x08000000  ┌──────────────────┐
            │  Bootloader      │  32 KB (0x8000) — separate binary
0x08008000  ├──────────────────┤
            │  Application     │  ~87 KB — this firmware
            │                  │
            │  .text (code)    │
            │  .rodata         │
            │  .data (LZ comp) │  788 B compressed → 1428 B RAM
0x0801EB77  └──────────────────┘
```

The `.data` section is LZ-compressed in flash at 0x0801E864 and decompressed
to RAM at startup. It contains the protocol dispatch table, brand name strings,
CRC-8 lookup table, and cell index mappings.

## Module Map

One folder per area; each `mod.rs` has a table of its modules.

```
src/
├── lib.rs, main.rs      ← crate root; firmware init, statics, task spawning
├── bms_task.rs          ← the 100 ms processing loop (C main loop batches)
├── shared.rs            ← Shared<T>: state shared between tasks
├── ARCHITECTURE.md      ← this file
├── IMPROVEMENTS.md      ← C bugs, OpenSeplos's own, deliberate differences: index and status
├── config/              ← C memory map and config pages
│   ├── types.rs, offsets.rs, status_bits.rs, switches.rs, TYPES_AUDIT.md
│   └── flash.rs, store.rs, write.rs, apply.rs, defaults.rs, secondary.rs, runtime.rs
├── measure/             ← afe, adc_task, ntc, current, cell_filter, temp_filter
├── alarms/              ← voltage, temperature, current (the 0x61..0x66 bits)
├── protection/          ← faults (MOSFETs forced off), fast_oc, aerosol
├── power/               ← key (start-up, button), shutdown (off states, power-off)
├── outputs/             ← mosfet_drive, balance, led, alarm_outputs
├── charge/              ← dvcc, derating, cells_full
├── soc/                 ← ekf, system, capacity, learn, soh, discharge_counter
├── comms/
│   ├── can/             ← task, pylon, victron, frames, limits; PROTOCOLS.md, VICTRON_*.md
│   ├── modbus/          ← rtu, handler, registers, system, pcs, crc, task; REGISTERS.md
│   └── ble.rs, protocol.rs
├── storage/             ← rtc, history, full_charge
└── platform/            ← boot, crash, watchdog, debug_log, i2c_bitbang
```

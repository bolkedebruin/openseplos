# Inverter protocol table

The C firmware (48200_APP_V1.43l) supports 21 inverter protocols. BMS-Studio
selects one with config+0xD0 (`config.protocol_index`); the table is in the
`.data` section (LZ-compressed in flash at 0x0801E864, at RAM 0x20000110 at
run time).

## What OpenSeplos implements

| Index | Bus | OpenSeplos |
|---|---|---|
| 5 | CAN 500k | Victron protocol (`victron.rs`); the development pack uses it |
| any other CAN entry (0-4, 6, 7, 16, 19, 20) | CAN | Pylon protocol 0 (`pylon.rs`), at 500 kbit/s (also for 16, which C runs at 100 kbit/s). The other CAN entries' own layouts are not ported |
| any RS485 entry (8-15, 17, 18) | (CAN) | Pylon protocol 0 on CAN, as the other entries; UART5 stays off. OpenSeplos has no RS485 inverter protocol: the Seplos V2 ASCII one was retired on 2026-12-01 for flash space (`attic/rs485_ascii.rs`). C runs each entry's own protocol at its own baud (9600; entry 13 Modbus RTU at 19200) and stops CAN |
| ≥ 21 | | entry 0, as C (0x08011696) |

Which bus an entry uses: `src/comms/protocol.rs` (C 0x080116E6). In C, with an
RS485 entry CAN is off and UART5 runs; with a CAN entry UART5 is off. OpenSeplos
turns UART5 off for CAN entries as C, but with an RS485 entry it keeps sending
Pylon on CAN as well (TODO.md).

What OpenSeplos reports for these (Modbus 0x1800, the LCD's protocol list,
entries 0-5): what it runs, "Pylon CAN 1.2" or "Victron CAN 3.85", not C's
inverter models (`src/comms/modbus/pcs.rs`,
`REGISTERS.md`).

## Dispatch Structure

```c
struct ProtocolState {       // @ 0x20000110
    u8  state;               // +0x00: 0=idle, 2=active
    u8  _pad;
    u16 protocol_index;      // +0x02: selects entry (0-20)
    i16 timeout;             // +0x04
    u16 _pad2;
    ProtocolDescriptor descriptors[21];  // +0x08, 24 bytes each
};

struct ProtocolDescriptor {  // 24 bytes = 6 function pointers
    u32 flash_config_ptr;    // [0] pointer to 70-byte flash config
    u32 fn_tx_build_a;       // [1] TX frame builder A
    u32 fn_rx_handler;       // [2] RX message handler (called from CAN RX ISR)
    u32 fn_tx_build_b;       // [3] TX frame builder B (NULL = no bidirectional comms)
    u32 fn_rx_parser;        // [4] RX parser / filter setup
    u32 fn_telemetry_send;   // [5] periodic telemetry send (called from tick handler)
};
```

### Dispatch call sites

- **CAN RX ISR** (`can_rx_mailbox0_handler` / `can_rx_mailbox1_handler`):
  Calls `descriptors[index].fn_rx_handler()` on every received CAN frame.
- **Tick handler** (`timer_tick_handler`):
  Calls `descriptors[index].fn_telemetry_send()` periodically to push telemetry.
- Protocol index is set at startup from config and on `apply_config_changes()`.

## Flash Config (70 bytes per protocol)

```c
struct ProtocolFlashConfig {  // 70 bytes (0x46)
    u16 baud_prescaler;       // +0x00: byte-swapped: CAN kbit/s (0x64=100k, 0x1F4=500k) or RS485 baud (0x2580=9600, 0x4B00=19200)
    u16 flags;                // +0x02: 0x01=CAN bus, 0x00=RS485/serial
    char model[32];           // +0x04: model name string (null-terminated)
    char description[32];     // +0x24: protocol description string
    char version[2];          // +0x44: version string (e.g. "10", "20")
};
```

## Supported Protocols

The model and protocol names are the strings in each entry's flash config.
The bus and baud are C's (`src/comms/protocol.rs`, 0x080116E6); before
2026-12-06 this table read 0x2580 as 250k CAN for the RS485 entries.
The last column is the Ghidra label given to the entry's code; the labels
are guesses from the model names, not verified.

| # | Baud | Bus | Model | Protocol | Ghidra label |
|---|------|-----|-------|----------|---------|
| 0 | 500k | CAN | SUN-3.6K-SG03P1-EU | Pylon CAN v2.0 | pylon_compat_0 |
| 1 | 500k | CAN | SPF5000TL/SPH5000 | Pylon CAN v2.0 | pylon_compat_1 |
| 2 | 500k | CAN | GSSDWE EUROPE GMBH | Pylon CAN v2.0 | pylon_compat_2 |
| 3 | 500k | CAN | HYD 3000-ES | Pylon CAN v2.0 | hyd_3000 |
| 4 | 500k | CAN | SI8.0H-13 | Pylon CAN v2.0 | studer_si8 |
| 5 | 500k | CAN | MultiPlus-II 48/3000/35 | Victron CAN | multiplus_ii |
| 6 | 500k | CAN | Studer Innotec SA | Studer CAN | studer_innotec |
| 7 | 500k | CAN | RHI-5K-48ES | SMA CAN | sma_rhi |
| 8 | 9600 | **RS485** | Inverter 5KW III | Custom CAN | generic_5kw |
| 9 | 9600 | **RS485** | HF4850S80-H/HF4850S80-145 | Custom CAN | fh48_series |
| 10 | 9600 | **RS485** | Growatt SPF 3000-5000TL | Custom CAN | growatt_spf |
| 11 | 9600 | **RS485** | inverter 3K | Custom CAN | generic_3kw |
| 12 | 9600 | **RS485** | SUN-5K-SG03LP1-EU | Custom CAN | deye_sunsynk |
| 13 | 19.2k | **RS485** | XZH-LCD | Voltronic 485 | xzh_lcd_display |
| 14 | 9600 | **RS485** | HENGRUI Inverter | Custom CAN | hengrui |
| 15 | 9600 | **RS485** | NPP-IMB | Custom CAN | npp_imb |
| 16 | 100k | CAN | MUST-PV1800F | CAN protocol v1.0 | victron_must |
| 17 | 9600 | **RS485** | YNG-GT10 | Custom CAN | yang_gt10 |
| 18 | 9600 | **RS485** | M5000H-48BP | Custom CAN | m500_series |
| 19 | 500k | CAN | SUN-3.6K-SG03P1-EU | Pylon CAN v2.0 | goodwe_pylon |
| 20 | 500k | CAN | Inverter xx | Pylon CAN v1.0 | pylon_generic |

### Key firmware addresses

| Entry | fn_telemetry_send | fn_rx_handler |
|-------|-------------------|---------------|
| 5 (MultiPlus-II) | 0x0801CCDD | 0x0801D2BD |
| 7 (SMA) | 0x080178A5 (`sma_can_telemetry_send`) | 0x08017B75 |
| 13 (XZH-LCD) | 0x0801D5B9 | 0x0801D5FD |
| 16 (Victron/MUST) | 0x08019F85 (`victron_can_telemetry_send`) | 0x0801A161 |
| 19 (Goodwe) | 0x0801C6ED (`goodwe_can_telemetry_send`) | 0x0801CC99 |
| 20 (Pylon) | 0x08015B8D (`pylon_can_telemetry_send`) | 0x08015F51 |

### Bidirectional vs unidirectional

Entries with `fn_tx_build_b` = NULL (slot[3]) are **unidirectional** — the BMS only
sends telemetry frames. Entries with slot[3] populated support **bidirectional CAN**
(inverter sends requests, BMS responds).

- Unidirectional (NULL slot[3]): entries 0-7, 16, 19, 20 (the CAN entries)
- Bidirectional: entries 8-15, 17, 18 (the RS485 entries: the inverter
  polls, the BMS answers)

### Notes

- Entry 5 (MultiPlus-II) is the Victron CAN-bus BMS protocol at 500 kbit/s
  (`victron.rs`). Entry 16 (MUST-PV1800F) is a different CAN protocol at
  100 kbit/s, despite its Ghidra label (`attic/victron.rs` is an old port of
  it).
- Entry 13 ("XZH-LCD", "Voltronic 485") is an RS485 entry at 19200 baud on
  the **inverter** RS485 port (UART5), like the other RS485 entries. It is
  not the display: the LCD is a Modbus master on RS485-2 (USART2), whatever
  entry is selected (`src/comms/modbus/REGISTERS.md`).
- Entries 0-4 and 19 call themselves "Pylon CAN v2.0" in their config; only
  entry 0 is ported and checked against C. Entry 20 ("Pylon CAN v1.0") is a
  different, Seplos-specific 0x350-0x357 layout.

## Brand Name Table

Brand strings at RAM 0x20000310+, each 8 characters. The protocols send
them in 0x35E (protocol 0 sends "PYLON", protocol 5 "Victron"; OpenSeplos's
Victron protocol sends "Seplos" instead, `VICTRON_GX.md`). The 8 bytes after
some names are that protocol's initial 0x35A alarm bytes (two bits per item,
10 = ok; `victron::ALARMS_INIT`).

| Offset | Brand | Initial 0x35A bytes |
|--------|-------|-------------|
| 0x322 | PYLON | — |
| 0x354 | Goodwe | — |
| 0x36A | Sofar | AA AA AA 02 AA AA AA 02 |
| 0x384 | SMA | AA AA AA 02 AA AA AA 02 |
| 0x39C | Victron | AA AA AA 02 AA AA AA 0A |
| 0x3B4 | Studer | — |
| 0x3CA | PYLON | (second instance) |
| 0x400 | TBB | — |
| 0x416 | Afore | — |

## CRC-8 Table

A 256-byte CRC-8 lookup table at RAM offset 0x42E (0x2000042E) is used for
SMBus/battery protocol CRC calculations.

## Cell Index Mapping

Small lookup tables at RAM 0x20000580:
- `[02, 04, 06, 08]` — likely byte offsets for 4-cell voltage readings
- `[01, 02, 03, 04]` × 2 — cell/temp sensor index mappings
- `[06, 07, 08, 09]` — AFE channel indices

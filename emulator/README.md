# The board emulator

`seplos_emu.py` runs a firmware image for the Seplos BMS 3.0 board (an
STM32F105VC-compatible MCU) on a patched [Unicorn](https://github.com/unicorn-engine/unicorn)
engine, with models of the board around it. `cargo run-fw --release` runs
OpenSeplos in it; the C firmware runs too (an image from your own board).
The integration tests and CI use it; nothing here needs a Seplos binary.

## What it models

- **CPU and core**: Cortex-M (the board's clone reports a Cortex-M4 r0p1;
  `--cpuid`), NVIC, SysTick, WFI/WFE, system reset (the process re-executes
  itself with flash, RAM and the backup domain kept), IWDG and WWDG resets.
- **Clocks and timers**: RCC (HSE/PLL/PLL2 as both firmwares set them up,
  48 MHz), TIM2-4 on the engine's instruction clock; guest time is executed
  instructions, the same for every image.
- **Flash**: the 256 KB flash with the controller (unlock, erase, program,
  PGERR, lock), optionally typical/maximum timing, an operation log, a
  power cut or reset at operation N, and a flash file that persists over
  runs (`--flash-*`); the backup registers, optionally kept over power
  cycles (`--vbat`).
- **Peripherals**: GPIO/AFIO/EXTI, DMA1/DMA2, ADC1 (NTCs, pack voltage),
  USART2/USART3/UART4/UART5, bxCAN 1 and 2 (`bxcan.py`: filters, FIFOs,
  interrupts, error counters), I2C bit-bang buses.
- **Board devices**: the SH367309 AFE (cell voltages), the fuel gauge
  (current), the RTC and the 24C512 EEPROM (`--eeprom` file), the BLE module
  (`ble_module.py`, AT commands then Modbus), the LCD on USART2, the
  parallel address chain (`gpio_chain.py`); a battery model (`BatteryModel`,
  `scenarios.py`, `--scenario`; with `--fet-current` its current flows only
  through the MOSFETs the firmware has on), a CLI status line or a TUI
  (`--tui`).
- **Several boards**: `bridge/can_hub.py` runs boards in lock-step on one
  virtual CAN or RS485 bus (`can_hub_client.py` is the board side).

| File | What |
|---|---|
| `seplos_emu.py` | the emulator (`--help` lists every option) |
| `bxcan.py`, `gpio_chain.py`, `ble_module.py`, `can_hub_client.py` | CAN controllers, the address chain, the BLE module, the hub client |
| `display.py`, `tui.py`, `lcd_client.py`, `lcd_protocol.py` | status display, TUI, the LCD's bus |
| `scenarios.py`, `recorder.py`, `bms_config.json` | battery scenarios, recording, the default config for a C image |
| `gdbstub.py`, `elf2hex.py`, `eeprom_dump.py` | GDB remote stub (`--gdb PORT`), ELF to Intel HEX, EEPROM/config dump |
| `run.sh` | the cargo runner (`.cargo/config.toml`) |
| `engine/` | the Unicorn patch series and its build (`engine/README.md`) |
| `bootstub/` | the boot stand-in for 0x08000000 and the flash-file builder |
| `bridge/` | UART-to-TCP bridge, update tools, the CAN/RS485 hub, bank scenarios, a virtual Victron GX (`bridge/README.md`) |
| `ci/boot_scenarios.py` | the boot and update paths, pass/fail |
| `ci/fault_scenarios.py`, `ci/fault_probe.py`, `ci/fault_config.json` | the firmware's protections, pass/fail: battery scenarios and injected faults, checked from outside |
| `test_*.py`, `bridge/test_*.py` | unit tests (no CPU, no firmware) |

## Setup

Needs: git, CMake, a C compiler and pkg-config (Linux: `build-essential
cmake pkg-config`), Python 3.10+, [uv](https://docs.astral.sh/uv/), GNU
binutils for arm-none-eabi (the boot stand-in, `tools/mkimage.py`,
`tools/osbl/osbl.py`; Linux: `binutils-arm-none-eabi`), the Rust toolchain
of `rust-toolchain.toml` for the firmware, and `defmt-print` on PATH for the
firmware's log (`cargo install defmt-print --version 1.0.0 --locked`;
without it the RTT lines stay undecoded).

```sh
emulator/engine/build.sh                         # the engine: ~20 s on an M-series Mac
cd emulator
LIBUNICORN_PATH=$PWD/engine/build/lib uv sync    # the venv, with the engine's Python binding
```

`uv sync` needs `LIBUNICORN_PATH` set: the binding then installs without
building the C library again. Every run needs it too (the binding finds the
library only through it); `run.sh`, the cargo config and the tools default
to `emulator/engine/build/lib`. Run the emulator through the venv:
`uv run --project emulator --no-sync emulator/seplos_emu.py ...` (or `uv run
--no-sync ...` from `emulator/`).

## Running the firmware

```sh
cargo build-fw --release
cargo run-fw --release -- --stop-ms 20000          # 20 s of guest time, then exit 0
```

The runner is `emulator/run.sh`: the emulator with a GDB stub on port 1234
(`SEPLOS_GDB_PORT`, `off`) and the image at 0x08000000 from `SEPLOS_BOOT`:

| `SEPLOS_BOOT` | 0x08000000 |
|---|---|
| unset | `firmware/seplos_bootloader.bin` if you put your board's Seplos bootloader there, else nothing: the application starts directly (run.sh says so) |
| `stub` | the boot stand-in (built on demand) |
| `direct` | nothing |
| a path | that image |

A debug build does not fit the flash: use `--release`. Arguments after
`--` go to `seplos_emu.py`: `-p sma` (inverter protocol), `-v` (every CAN
frame), `--tui`, `--stop-ms MS`, `--flash-file F`, `--trace-boot`, ...

### Starting without the Seplos bootloader

On the board the Seplos bootloader (0x08000000-0x08007FFF) starts the
application with PRIMASK set, SysTick running at 1 kHz, its 48 MHz PLL on
and 16 bytes popped from the application's initial stack (CLAUDE.md). The
repository holds no Seplos code, so the emulator has two other ways:

- **Direct start** (no `--seplos-bootloader`): reset state, the CPU starts
  at the application's own vector table (copied to address 0). OpenSeplos's
  `boot::reset_core_state` copes with both states; the CAN frames of a 20 s
  run are the same as through the stand-in.
- **The boot stand-in** (`bootstub/bootstub.S`, MIT, built by
  `bootstub/build.sh` with GNU as/ld): our own code with the Seplos
  bootloader's *contract*, not its code. Start-up as the Seplos bootloader
  does it (the outputs safe, the power hold on, the LEDs off, the 48 MHz
  PLL, SysTick 1 kHz, UART4 19200), then the marker word at 0x0803D000:
  "BOOT" starts the application with the contract above (the pre-jump
  deinit, VTOR 0x08000000, PRIMASK, the 16-byte pop). It keeps the layout
  the OpenSeplos bootloader's install relies on (`bootloader/DESIGN.md`):
  the call of the window at 0x080017AA, the window at 0x08001C00 with its
  `pop {r4, pc}` at 0x08001C26, the marker check at 0x080002A8 and the
  deinit at 0x080002D8 that stage 0 and the landing pad call. So the
  zero-erase install applies to it unchanged: with the window's `pop`
  zeroed, a marker other than "BOOT" falls through into stage 0 with the
  window's frame {r4, lr} on the stack, exactly as on the real pack, and
  the firmware's update channel sees stage 0 as installed. Not modelled:
  the Seplos download mode and the boot window's listening; where the
  Seplos bootloader would run them the stand-in idles in a loop
  (0x08000340), and the emulator says so.

`bootstub/mkflash.py` builds a whole flash file in the installed state:

```sh
python3 tools/osbl/osbl.py build                  # stage 0, slot A/B into target/osbl
python3 tools/mkimage.py target/thumbv7m-none-eabi/release/openseplos app.ehex
python3 emulator/bootstub/mkflash.py --app app.ehex --out flash.bin   # [--slots ab] [--marker boot|erased] [--keep-window]
emulator/run.sh target/thumbv7m-none-eabi/release/openseplos \
    --seplos-bootloader emulator/bootstub/build/bootstub.bin --flash-file flash.bin --trace-boot
```

(`--trace-boot` names the region 0x08000000-0x08001C2B "Seplos bootloader"
whatever runs there.)

## Tests

```sh
cd emulator
uv run --no-sync python -m unittest discover -s . -p 'test_*.py'            # 100 tests, <1 s
cd bridge
uv run --project .. --no-sync python -m unittest discover -s . -p 'test_*.py'   # 71 tests, ~2 s
python3 test_serial_updater.py app.ehex     # fwupdate's serial mode over a pty, ~80 s
```

The boot and update paths, with the release ELF and `osbl.py build` done
(about 90 s on an M-series Mac):

```sh
python3 emulator/ci/boot_scenarios.py [--out DIR] [--only direct,stub,stage0,download,slot]
```

| Scenario | What it proves |
|---|---|
| `direct` | the application starts from its own vector table and runs (CAN frames) |
| `stub` | the stand-in starts it with the Seplos contract; the same CAN frames as `direct` |
| `stage0` | stand-in, window, stage 0, slot A, application (the installed state) |
| `download` | `bridge/fwupdate.py --enter-bootloader --verify` over the bridge: 0x1519, reset, slot A's download mode, RFL/WFE/WFD/WFG, the new application answers 0x1700 |
| `slot` | `tools/blupdate.py --tcp ... send`: slot B written by the running firmware after slot A confirmed; the next power-on starts slot B |
| `seplos` | local only, see below |

### Fault scenarios

The firmware's protections, pass/fail, with the release ELF (about 2 min
on an M-series Mac, the scenarios in parallel; the keepalive scenario's
640 s of guest time is most of it):

```sh
python3 emulator/ci/fault_scenarios.py [--out DIR] [--only NAME,..] [--jobs N] [--timeout S] [--list]
```

Each scenario is one emulator process, started directly, through
`ci/fault_probe.py`: seplos_emu with a probe that writes what the board
shows from outside as JSON lines in guest time (the gate pins, at the
time of the firmware's GPIO write, CAN2's frames, the status bits over Modbus FC01 0x1200 and the pack block FC04
0x1000 on UART4 every 100 ms, the scenario's steps, the AFE's balance
writes) and injects faults on a schedule: the AFE not acknowledging or
answering with a bad CRC, a cell reading frozen, the current sense not
acknowledging or reading off by an offset, an NTC open or shorted, an output short (the PA9 comparator and its interrupt,
no voltage at the output for the precharge), the inverter's keepalive
(0x305) and its end. The config page is `ci/fault_config.json`, the
firmware's factory defaults (`src/config/defaults.rs`), checked byte for
byte first; the battery scenarios are `scenarios.py`'s and
`ci/fault_battery.json`'s; the current flows only through closed MOSFETs
(`--fet-current`), so a scenario's current is an inverter that ignores the
limits. Victron protocol unless a scenario says Pylon. The
runner checks the gate pins, the status bits, 0x351 / 0x35A (Pylon
0x359 / 0x35C), the firmware's log lines, and the timing against the
configured delays; a table at the end, the logs kept on a failure (or in
`--out`).

| Scenario | What it proves |
|---|---|
| `idle`, `charge`, `discharge`, `full_cycle` | no protection, failure or warning in the log; the FETs stay on (charging through the passive limiter at 100 A) |
| `cell_ov` | cell 4 at 3650 mV: high alarm; at 3750 mV the charge FET opens (no delay counter), 0x35A HighCellVoltage, CCL 0; held at 3600 mV, released below 3400 mV |
| `cell_uv`, `cell_uv_pylon` | cell 6 at 2400 mV: the discharge FET opens, latched at rest, released by a charge current; Pylon: 0x359 LowVoltage, 0x35C discharge enable |
| `overcurrent_charge`, `overcurrent_discharge` | 150 A: the alarm at once, the limiter after 1.1 s (charge), the FET opens after 10.1 s, auto-release 60 s later |
| `short_circuit` | -500 A: the 1 ms secondary discharge over-current opens PA10 after 300 ms, released 60 s later |
| `output_short`, `output_short_precharge` | the PA9 interrupt: within 10 s of a precharge a short circuit at once; later back to precharge, which finds the output short |
| `high_temp`, `low_temp` | 65 °C: both FETs open, released at 35 °C; -12 °C: charging blocked, discharging allowed, released at 10 °C |
| `cold_charge` | a 30 A charge at -5 °C, above the config's -10 °C protection: charging blocked below 0 °C (`src/IMPROVEMENTS.md` 50), held at +1 °C, released at +3 °C |
| `offset_charge` | a 3 A charge the current sense reads as a 4 A discharge: the charge FET stays off in the start-up window; cell 4 at 3700 mV: OV protection, charge FET off in the discharging state, held while above 3650 mV, released below (`src/IMPROVEMENTS.md` 48) |
| `stuck_cell` | cell 5's reading frozen while the others move 40 mV: the break-line failure 5.1 s later, both FETs off, CCL/DCL 0; cleared when the reading moves (`src/IMPROVEMENTS.md` 49) |
| `imbalance` | only cell 1 balances (the neighbour rule), written to the AFE; the cell-difference alarm |
| `afe_nack_burst`, `afe_crc_burst` | 1 s without a good AFE read: retried, nothing stops |
| `afe_outage` | 3.5 s of bad CRCs: stale after 2 s, CCL/DCL 0, back with the next good read; the FETs stay on |
| `afe_fault` | the AFE gone: the AFE fault after ten 2 s restarts, failure and both FETs off 5.1 s later |
| `ntc_open`, `ntc_short` | a cell / the power NTC reads +125 °C: over-temperature, the NTC failure 5.1 s after its mean leaves the range; cleared when it is back |
| `current_sense_lost` | 1 s without current readings: both FETs off; back after 10 good readings |
| `keepalive_loss` | the inverter's keepalive stops: 600 s later the comm loss, CCL/DCL halved |

### Engine parity

The engine is deterministic: the same image, options and engine give the
same guest timeline. To check a rebuilt engine against another build, run
both and compare the CAN frames and the firmware's log lines (guest-time
stamped):

```sh
for L in /path/to/engine-a/lib /path/to/engine-b/lib; do
  LIBUNICORN_PATH=$L uv run --project emulator --no-sync emulator/seplos_emu.py ELF -v \
    --eeprom /tmp/ee.$RANDOM --stop-ms 20000 2>&1 | grep -E "CAN TX|RTT:" | md5
done
```

## Local only: images from your own board

The repository holds no Seplos binaries. With images read from your own
board in `firmware/` (ignored by git; never commit them), more runs:

- `firmware/seplos_bootloader.bin`: `cargo run-fw` starts through it (as on
  the board); `ci/boot_scenarios.py` runs its `seplos` scenario (skipped
  without it; `SEPLOS_BOOTLOADER=path` points elsewhere);
  `tools/osbl/osbl.py region/states` and `tools/bl_sweep.py` build the
  real install from it.
- The C firmware (`firmware/48200_APP_V1.43l.hex`, `.ehex`): runs like
  OpenSeplos (`seplos_emu.py image.hex`; the C-specific hooks switch on by
  its SHA-256); `tools/app_parity.py` compares both firmwares' Modbus
  answers.
- Seplos's other BMS 3.0 builds run too, with the C heuristics but no
  fixed-address hooks (`FW_IMAGES`: 48100 V1.18b V10, V1.30g V11, V1.5D;
  48200 V1.18b V10, V1.30g V11, "V1.50D V10"). `--cal-page erased` and
  `--cfg-page erased` start a build on its own defaults; `--cal-page FILE`
  and `--cfg-page FILE` load raw pages, e.g. one another build left.

## Boards

The firmware reads the current as raw × gain ÷ divisor: raw from the fuel
gauge, gain (and offset) from the calibration page, the divisor built in
(÷ 10000 in every 48100 build and the 48200 V10 builds, ÷ 5000 in the 48200
V11 builds and OpenSeplos's default build). A board is what the hardware
brings to that, apart from the build: a JSON file in the repository's
`boards/`, checked against `boards/board.schema.json` (JSON Schema 2020-12;
`board.py` checks it at load, `python3 board.py [FILE..]` by hand). The
firmware build reads the same files (`build.rs`, `src/board.rs`: each build
from the files whose `openseplos_build` names it; the 48100 build from both
48100 files, which must agree on what the firmware uses):

| Field | What |
|---|---|
| `openseplos_build` | the OpenSeplos build for the board: `48200-v11`, `48200-v10`, `48100` (both 48100 revisions) |
| `default_current_gain` | the gain the firmware uses without a calibration page (Seplos's current build for the board: 20000, 23800, 10000) |
| `rated_current_a` | the board's rated current: the most DCL (CAN 0x351) and the configured discharge request may be (firmware and `--board-limits`) |
| `max_charge_current_a` | the most the board may be charged with: the most CCL and the configured charge request may be, the top of C's charge curve (firmware and `--board-limits`); 100 A on the 48100, 200 A on the 48200 |
| `rated_capacity_ah` | the factory's default capacity, for the config page (cfg+0xB0/0xB2) when `--config` sets none |
| `current_divisor` | the divisor of the Seplos builds made for the board |
| `current_sense.counts_per_10ma` | the gauge's raw counts per 10 mA through the shunt (`--fg-scale`) |
| `calibration.current_gain`, `.current_offset`, `.model` | the factory calibration page: +0x22, +0x20, the model string +0x3C (`--cal-gain`, `--cal-offset`) |
| `seplos_builds` | the `FW_IMAGES` profiles of the Seplos builds that read the board true |

`--board NAME` takes one from `boards/` (`48100-v10`, `48100-v11`,
`48200-v10`, `48200-v11`, at the Seplos builds' default gains), `--board
FILE` your own (e.g. your board's real gain). `--fg-scale`, `--cal-gain`
and `--cal-offset` override the board's values. Without `--board`: scale 1,
gain 5000, reads true on a ÷ 5000 build.

With `--board` the emulator checks every CAN 0x351 the firmware sends
(`--board-limits`): CCL at most `max_charge_current_a` and the configured
charge request (cfg+0xCC), DCL at most `rated_current_a` and the configured
discharge request (cfg+0xCE). The first breach logs `BOARD LIMIT: ...` and,
with `error` (the default), ends the run with exit code 4; `warn` logs
only, `off` checks nothing. E.g. a build for the 200 A board with a config
of 180 A on `--board 48100-v11` stops at its first 0x351.

`ci/board_fixtures.py` runs every board with OpenSeplos's three builds
(48200-v11, 48200-v10, 48100; their ELFs from `cargo build-fw --release`,
`... --features board-48200-v10 --target-dir target/48200-v10`, `...
--features board-48100 --target-dir target/48100`) and the Seplos builds that matter for it (the
board's own, the cross-flashes), +40 A and -40 A, and checks the current
each reports over Modbus against its expected factor: 1× on the board's own
builds, 2× for a 48200 V10 under a ÷ 5000 build (Seplos's "double
current"), 0.5× for a 48200 V11 under a ÷ 10000 build. Every run
uses the development pack's config page (`testdata/pack_config_page.bin`,
180 A charge and discharge request) and the board limits: a build made for
the board must stay within them; OpenSeplos's builds (for the 200 A board)
on a 48100 must break them, and so do Seplos's own 48100 builds (DCL 180 A:
they pass the configured discharge request on unclamped).
`--summary FILE` appends the board × firmware matrix as Markdown; the
integration run puts it in its job summary. Locally every run starts
through the Seplos bootloader and needs Seplos's builds in `firmware/`
(`firmware/README.md`); CI runs OpenSeplos only.

## Runtime state

The emulator writes its board state next to where it runs: `eeprom.bin`
(`--eeprom`), `eeprom.bin.ble.json` (BLE module), recordings. They are
ignored by git. The engine build (`engine/build/`), the stand-in build
(`bootstub/build/`) and `.venv/` are too.

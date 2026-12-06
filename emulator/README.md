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
  `scenarios.py`, `--scenario`), a CLI status line or a TUI (`--tui`).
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
uv run --no-sync python -m unittest discover -s . -p 'test_*.py'            # 94 tests, <1 s
cd bridge
uv run --project .. --no-sync python -m unittest discover -s . -p 'test_*.py'   # 71 tests, ~2 s
python3 test_serial_updater.py app.ehex     # fake_updater's serial mode over a pty, ~80 s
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
| `download` | `bridge/fake_updater.py --enter-bootloader --verify` over the bridge: 0x1519, reset, slot A's download mode, RFL/WFE/WFD/WFG, the new application answers 0x1700 |
| `slot` | `tools/blupdate.py --tcp ... send`: slot B written by the running firmware after slot A confirmed; the next power-on starts slot B |
| `seplos` | local only, see below |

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

## Runtime state

The emulator writes its board state next to where it runs: `eeprom.bin`
(`--eeprom`), `eeprom.bin.ble.json` (BLE module), recordings. They are
ignored by git. The engine build (`engine/build/`), the stand-in build
(`bootstub/build/`) and `.venv/` are too.

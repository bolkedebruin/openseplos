# CLAUDE.md

**OpenSeplos**: a Rust (no_std, Embassy) reimplementation of the Seplos 48200
BMS firmware **V1.43l**, reverse-engineered from the original C binary with
Ghidra (`FW_NAME` / `FW_VERSION_STR` in `src/lib.rs`; the version is the
`openseplos` package version in `Cargo.toml`, 2.0.0: see "Releases" in `README.md`). The
development pack ran C V1.5D before it; in a few places the code
follows V1.5D instead, and a comment there says so.
The primary goal is **behavioral parity with the C firmware**. Improvements
are tracked separately and applied deliberately (see `src/IMPROVEMENTS.md`).

## Build, test, run

Aliases live in `.cargo/config.toml`. Always use them; there is no default target.
The toolchain is pinned in `rust-toolchain.toml` (rustup installs it on first use);
upgrade it in its own commit. Release builds are opt-level "s" with fat LTO and one
codegen unit (`Cargo.toml`: at 2 the bank code no longer fits; the flash budget is in `TODO.md`).

| Command | What it does |
|---|---|
| `cargo test-host` | Host unit tests (`--lib`, the host target, no `hal` feature) |
| `cargo check-fw` | Type-check firmware (`--features hal`, thumbv7m-none-eabi) |
| `cargo build-fw` | Build firmware |
| `cargo run-fw --release [-- ARGS]` | Run in the Unicorn-based emulator through `emulator/run.sh` (`seplos_emu.py --gdb 1234`, `SEPLOS_GDB_PORT`); always `--release` (a debug build does not fit the flash). At 0x08000000 (`SEPLOS_BOOT`): `firmware/seplos_bootloader.bin` when you have it (local only, `firmware/README.md`), else the application starts directly; `stub` = the boot stand-in (`emulator/bootstub/`), `direct`, or a path. `emulator/README.md` |
| `cargo build-fw --features bank-can` | The bank's pack-to-pack link on CAN2 instead of RS485 #1 (UART4), the default: a build carries one link, for flash (`src/bank/DESIGN.md`, "Links") |
| `cargo build-fw --features board-48200-v10` / `board-48100-v11` / `board-48100-v10` / `board-48200-v11` | The board the build is for, one per build, named alike in the feature, the release files' suffix, the boot log and the tools: `48200-v11` (also without a board feature), `48200-v10` (÷ 10000, default gain 23800), `48100-v11` (100 A, ÷ 10000, default gain 10000), `48100-v10` (the same, default gain 6250). `src/board.rs`; the numbers from the `boards/*.json` whose "openseplos_build" names the build. The wrong build reads the current 2x or 0.5x and can ask the inverter for more than the board takes. Host tests: `cargo test-host --features board-…` |
| `cargo build-fw --features c-limits` | Send the C firmware's CVL/CCL/DCL in 0x351 instead of the default DVCC limits (parity runs; see `src/comms/can/VICTRON_CVL.md`) |
| `python3 tools/mkimage.py <elf> out.ehex` | The update image for the Seplos bootloader (UpdateBMS / the emulator bridge's `fwupdate.py`): always through a flat binary, checked; writes the trailer claim (vector words 7-8); refuses an ELF built with a test-only feature (crash-test, wd-stall-test, no-power-off) unless `--allow-test-build`; the installer build (`--features stage0-install`) only with `--installer` into a file named `*installer*`. Keep the ELF of every flashed image |
| `tools/release_assets.sh [OUT_DIR]` | The release assets of this commit (what `.github/workflows/release.yml` publishes for a tag `vX.Y.Z` = the `Cargo.toml` version): the firmware (default, bank-can, c-limits; .ehex + .elf), the bootloader slots and stage 0, the installer pack zip, SHA256SUMS, release notes, into `target/release-assets/`; refuses a patched registry (use another `CARGO_HOME`). How to cut a release: README.md, "Releases" |
| `python3 tools/rust_log.py --serial /dev/ttyUSB0 --elf <elf> [-f] [--baud B] [--addr A]` | The firmware's log and last crash over Modbus (FC04 0x8000/0x9000, `src/platform/debug_log.rs`, `src/platform/crash.rs`) |
| `python3 tools/osettings.py --serial /dev/ttyUSB0 [--request-days N] [--request-now\|--request-stop] [--learned]` | OpenSeplos settings over Modbus (FC04/FC10 0xA000, `src/storage/settings.rs`): the full-charge request days (default 15, 0 = never); `--request-now`: ask the inverter for a full charge now (0xA003, until that charge ends); `--learned`: what the SOC learned (standby drain, capacity anchor; FC04 0xA040) and balancing learned per pack (FC04 0xA100) |
| `python3 tools/osettings.py --serial /dev/ttyUSB0 [--baud B] [--addr A] [--uart4-baud 19200\|115200] [--scan]` | The UART4 baud (Modbus 0xA008, from the next start; safe mode always 19200; batlog must follow it) and, in a bank, the packs' addresses (`--scan`, 1-16) |
| `python3 tools/osettings.py --serial /dev/ttyUSB0 --bank on\|off\|can [--bank-slots N]` | Bank mode (the pack-to-pack protocol, `src/bank/DESIGN.md`; Modbus 0xA006/0xA007, off by default) on the build's link: `on` (= `rs485`, 0xA006 = 3) RS485 on UART4 (#1, shared with the PC tools, at the UART4 baud) with a number of slots; `can` (1) only in a `bank-can` build; in force at the next start; with it running the tool also shows the bank status (0xA010) and the system block (0xA030) |
| `(zcat batlog-*.jsonl.gz) \| cargo learn-replay [--json out.json]` | The balancing learner (`src/outputs/balance_learn.rs`) on batlog recordings, to compare with `tools/balance_analysis.py` |
| `(zcat batlog-*.jsonl.gz) \| cargo ccl-replay [--prime] [--json out.json] [-v]` | The charge current limit (`src/charge/ccl.rs`: the learner, the EKF's polarization, DVCC, the hard stops) on batlog recordings, six variants side by side (C's curve, the backstop, ccl); `--prime`: as a pack that has learned. Test plan `src/charge/CCL_TESTPLAN.md` |
| `python3 tools/osettings.py --serial /dev/ttyUSB0 [--ccl] [--ir-mode auto\|off\|compensated\|sop] [--cold-limit on\|off] [--reset-resistance]` | The charge current limit over Modbus: its limiters and the resistance model (`--ccl`, FC04 0xA060), what replaces the backstop on the raw voltage (0xA009), the cold C-rate limit (0xA00A), forget the learned resistances after a busbar repair (0xA00B) |
| `python3 emulator/ci/fault_scenarios.py [--out DIR] [--only NAME,..] [--list]` | The protections in the emulator, pass/fail (`emulator/README.md`, "Fault scenarios"): battery scenarios and injected faults (AFE NACK/CRC, NTC open/short, current sense, output short, keepalive loss) against the release ELF, checked on the gate pins, Modbus status bits, CAN and the log; in the Integration workflow |
| `cargo regs-equiv <out-file> [passes] [seed]` | Equivalence check for refactors of the 100 ms pass and the 1 ms checks (`examples/regs_equiv.rs`): random-walk episodes through `BmsProcessor::tick` and `FastOc::tick`, one hash per pass to the file, coverage counters to stdout. Run it before and after, `cmp` the files |
| `cargo bank-sim [seeds] [first-seed]` | The pack-to-pack protocol (`src/bank/`; the firmware's bank mode) on a simulated CAN bus with seeded faults (`examples/bank_sim.rs`): invariants every 10 ms, a violation prints its seed. `--seed S --verbose` replays one, `--long HOURS`, `--load` (16 packs); `--rs485 BAUD [--slots N] [--no-echo] [--pc\|--pc-one\|--pc-all] [--cold]`: on UART4, with the PC tools (batlog, BMS-Studio, UpdateBMS), or 16 packs started at once; spec in `src/bank/DESIGN.md` |
| `cargo pack-sim [seeds] [first-seed]` | The firmware's protection, limits and SOC (`BmsProcessor::tick`, `FastOc`, `power::key`, the SOC task, DVCC and `gate_limits`) in a closed loop with a simulated 16S LFP pack, its sensors and an inverter (`examples/pack_sim/`): 21 seeded adversarial scenarios, safety invariants every 1 ms / 100 ms, a violation prints its seed and a state dump. `--scenario NAME[,NAME]`, `--seed S --scenario NAME --verbose` replays one, `--hours H`, `--self-test` (the invariants catch broken loops); model, invariants, findings in `examples/pack_sim/README.md` |
| `python3 tools/osbl/osbl.py build` | The Rust bootloader (`bootloader/`, `bootloader/DESIGN.md`): both slots and stage 0, checked, into `target/osbl/` (`slot_a.bin`/`slot_b.bin` = image + trailer, what the update channel sends); `region`/`flash`: bootloader regions and whole flash files for `seplos_emu --flash-file`; `install-ops`: the zero-erase install |
| `python3 tools/blupdate.py --serial /dev/ttyUSB0 [--baud B] [--addr A] status\|send IMG_A IMG_B\|abort` | A bootloader slot through the running firmware (Modbus 0xB000, `src/platform/bl_update/`): unlock, size and CRC, chunks, commit, verify; `send` picks the image for the inactive slot, never pages 0-3, and refuses a version older than the running slot's unless `--allow-older`; `--tcp PORT` for the emulator's bridge. Wired ports only: BLE is read-only |
| `python3 tools/osbl/osbl.py pack` / `python3 tools/install_openseplos.py --serial /dev/ttyUSB0 check\|install\|recover` | The installer pack for other owners (into `target/openseplos-installer/`: the normal and the installer image, the slots, stage 0, the driver, README, SHA256SUMS; no Seplos bytes) and its driver (stdlib, `--tcp PORT` for the emulator): from a stock Seplos bootloader (or the boot-window one) and the C or OpenSeplos firmware to OpenSeplos through the Rust bootloader, resumable; `check` changes nothing. Design: `bootloader/DESIGN.md`, "The install from a stock Seplos bootloader"; the plan and its tests: `bootimage::install` |
| `cargo test -p bootimage` / `cargo run -p bootimage --example inspect -- F` | The bootloader's formats, slot choice and update session on a simulated F1 flash / what a flash file holds as stage 0 and the bootloader see it |

- The thumbv7m runner is the **emulator**, not a probe. `[run] runner = probe-rs ...`
  exists but the target-specific runner takes precedence.
- Emulator runs need `patches/apply.sh` applied once after `cargo fetch`. It patches
  embassy-stm32 0.6.0 **in the cargo registry** (registry-wide, emulator-only;
  real hardware does not need it). Do not "fix" the volatile scratch writes it adds.
  Once applied, every later firmware build on that machine carries it, release images
  too. CI builds the images it uploads from an unpatched registry and patches only in
  the emulator job (`.github/workflows/ci.yml`, `integration.yml`).
- Env (`.cargo/config.toml`): `DEFMT_LOG=info,openseplos::comms::modbus=debug` and the bank modules at warn (the Modbus port counts at debug,
  shown apart in HA; the bank's role and address are in its status, Modbus 0xA010), `EMBASSY_EXECUTOR_TASK_ARENA_SIZE=32768`. Don't set `DEFMT_LOG` in the shell for a flash build:
  it overrides the config. `LIBUNICORN_PATH` (default `emulator/engine/build/lib`): the emulator's engine,
  upstream Unicorn at a pinned commit plus the patch series in `emulator/engine/patches/` (TIM2-4 on the exact clock,
  the wake deadline, peripheral interrupts as levels, a settable CPUID, the clone's timer quirk as an option
  (`seplos_emu --clone-timer-ug`), ...), built by `emulator/engine/build.sh` (Release, ARM only), then
  `cd emulator && LIBUNICORN_PATH=$PWD/engine/build/lib uv sync` (`emulator/engine/README.md`).
  Its clocks count executed instructions, the same for C and Rust; `tools/app_parity.py` waits in that guest time.
- CI (`.github/workflows/`): `ci.yml` on every push and pull request (host tests, the pack simulator, the firmware and its
  variants with the flash budget, the bootloader, the installer pack, the emulator's unit tests; artifacts
  per commit); `integration.yml` on `main` and by hand (`emulator/ci/boot_scenarios.py`, fwupdate's
  serial mode, short `bank-sim` and `regs-equiv` runs).

## Crate structure

- A Cargo workspace: the firmware is the root package (`openseplos`); `bootimage/` (no_std
  formats shared by the bootloader, the firmware's update channel and the tools, host-tested)
  and `bootloader/` (`openseplos-bl` and `stage0`, release builds only, opt-level "z") are
  members. The firmware's `-Tlink.x`/`-Tdefmt.x` come from the root `build.rs`
  (`rustc-link-arg-bins`), not from `.cargo/config.toml`.
- `src/lib.rs` is `no_std` except under `cfg(test)`. Pure logic (SOC, EKF,
  protection, derating, DVCC, Modbus/CAN encoding, config types) must stay
  host-testable.
- Modules are grouped by area, one folder each; each `mod.rs` lists its modules:

  | Folder | What |
  |---|---|
  | `config/` | the C memory map (`types`, `offsets`, `status_bits`, `switches`) and the config pages (`flash`, `store`, `write`, `apply`, `defaults`, `secondary`, `runtime`) |
  | `measure/` | cell voltages (`afe`, `afe_task`, `cell_filter`), current (`current`, `fuel_gauge_task`), temperatures (`adc_task`, `ntc`, `temp_filter`) |
  | `alarms/` | the alarm and protection bits: `voltage`, `temperature`, `current` |
  | `protection/` | what acts on them: `faults` (MOSFETs forced off, pack state), `fast_oc`, `aerosol` |
  | `power/` | `key` (start-up window, button), `shutdown` (off states, power-off) |
  | `outputs/` | `mosfet_drive`, `balance`, `balance_learn` (report-only), `led`, `alarm_outputs` |
  | `charge/` | `dvcc` (the limits OpenSeplos sends), `dvcc_log` (its phase changes: log, Modbus 0xA004/0xA005), `derating`, `cells_full` (C's) |
  | `soc/` | `ekf`, `system` (the SOC task), `capacity`, `learn` (the standby drain, the record kept across restarts), `soh` (the SOH and the cycle count), `step` (capacity from the plateau step), `aging` (the calendar model, the resistance growth); the Seplos `discharge_counter` |
  | `comms/` | `can/` (`task`, the single pack; `bank_task`/`bank_link`, bank mode; its link, one per build: `bank_rs485` (default) or `bank_can` (`bank-can`)), `modbus/`, `ble`, `ble_task`, `protocol` |
  | `storage/` | `rtc`, `history`, `full_charge`, `settings`, `bank_store` (RTC chip and EEPROM), `persist_task` (the task on their bus) |
  | `platform/` | `boot`, `crash`, `watchdog`, `debug_log`, `i2c_bitbang`, `flash` (the flash controller: unlock, erase, program; the firmware's flash writes go through it, behind its caller's guard), `cadence` (the periodic tasks' timing: missed passes after a stall are dropped, not run back to back) |
  | `bank/` | the pack-to-pack protocol, pure (`DESIGN.md`): `frame`, `name`, `status`, `table`, `aggregate`, `claim`, `election`, `sysconfig`, `node`, `link` (`link::rs485`: the RS485 link's framing and turns), `chain` (chain position from PD3-PD6, `CHAIN.md`), `chain_task` (its driver on TIM2); the firmware runs it in bank mode (`comms::can::bank_task`) |

  `bms_task.rs` (the 100 ms pass), `one_ms_task.rs` (the 1 ms task) and `shared.rs` sit at the top,
  with `board.rs`: the board the build is for, its constants generated by `build.rs` from the `boards/*.json`
  whose "openseplos_build" names the build (48200-v11, 48200-v10, 48100-v11, 48100-v10; the
  schema `boards/board.schema.json`, which the emulator's `--board` reads too). Change a board's numbers there,
  not in the code.
  Every task lives with its area (`*_task.rs`, `can/task.rs`, `modbus/task.rs`); `main.rs` only wires them.
- Hardware-only modules (`platform::i2c_bitbang`, the `*_task` modules) and all `defmt`
  use must be gated with `#[cfg(feature = "hal")]`. An ungated `defmt::` call
  in a lib module breaks `cargo test-host`.
- `src/main.rs` is firmware-only: the start-up steps (`start_core`, `load_config`,
  `restore_from_rtc`), pin init as C, the static state, and spawning the tasks.
- Shared state is `Shared<T>` statics (`BMS_RUNTIME`, `BMS_CONFIG`, `BMS_SECONDARY`,
  `src/shared.rs`), the structs laid out to match the C firmware's memory. A task
  gets `&'static Shared<T>` and touches the state only inside `with(|v| ...)`, one
  synchronous step: never hold a reference to it across an await, and never nest
  `with` on the same cell (it panics). Tasks write **non-overlapping field
  offsets**; each spawn site has a `SAFETY:` comment naming the offsets it writes.
  Keep those comments accurate when you change what a task writes.

## Hardware (as wired in `main.rs`)

MCU: **STM32F105VC-compatible** (connectivity line, LQFP100, 256K flash / 64K RAM)
on a Seplos BMS 3.0 48V 200A board. Read on the real board (2026-11-25, `tools/c_rombl`
diagnostic build): DBGMCU_IDCODE 0x21040418 (DEV_ID 0x418 = STM32F105/107), but CPUID
0x410FC241 is a **Cortex-M4 r0p1** (an STM32F105 is a Cortex-M3) and the system-memory
ROM is not ST's: a pin-compatible clone (GD32F305 likely, not confirmed). Build for
STM32F105 (embassy `stm32f105vc`, thumbv7m runs on the M4). **48 MHz** SYSCLK (APB1
24 MHz, APB2 48 MHz) in C and Rust (`clock_config`, `SYSCLK_HZ`; busy waits use
`cycles_us`). No read-out or write protection, software watchdog option.
The development pack's bootloader has a 1 s boot window since 2026-11-25 (`tools/seplos_bl`,
SHA ece138ee...): an update tool sending RFL then keeps it in download mode.
The Seplos bootloader (`firmware/seplos_bootloader.bin`) starts the application with
PRIMASK set, SysTick running and its 48 MHz PLL active, and pops 16 bytes from the app's
initial stack: `boot::reset_core_state` must stay the first call in `main`, and the initial
SP stays below the end of RAM (`memory.x`). The emulator runs this bootloader too when you have it (local only), else the boot stand-in with the same contract (`emulator/bootstub/`) or a direct start.
Don't confuse this board with the Seplos V2/10E (EMU1101), which uses a Synwit SWM181.
Flash starts at `0x08008000` (32K bootloader before it) and must end before `0x0803D000` (bootloader marker page). Config is in flash at `0x0803E000`.

| Function | Peripheral / pins |
|---|---|
| Inverter CAN (Pylon / Victron) | CAN2 **remapped to PB5 RX / PB6 TX** (C 0x0801157C, GPIO_Remap_CAN2 at 0x080115CE). CAN1 must be clocked too because it owns the shared filter banks. The left "CAN/485" jack: pin 4 CAN-H, 5 CAN-L, 3/6 ground, 1/8 and 2/7 the inverter RS485 (UART5); termination not documented |
| Modbus RTU (RS485 #1, PC port: BMS-Studio, UpdateBMS; both "Internal 485" jacks) | UART4, PC10 TX / PC11 RX, 19200 (OpenSeplos setting 0xA008: or 115200; safe mode and the bootloader always 19200), DMA2 CH3 (RX) / CH5 (TX), address `rt+0x70`. C's multi-pack master polls its slaves here (0x08012F24). In bank mode on RS485: shared with the bank's link (`comms::modbus::bus`), the pack answers its bank address 1-16 (none before its claim, never to address 0) |
| RS485 #2 (config+0xDC bit1 "LCD display") | set: USART2 display bus, PA2 TX / PA3 RX, 19200, DMA1 CH6/CH7, Modbus slave at 0xE0 only. Clear: no UART, PA2 high + PA3 pull-down = aerosol contact input. The development pack's LCD is here: a Modbus master polling 0xE0 (FC04 0x1000/0x1100 seen in C's RAM) |
| RS485 direction (DE/RE) | automatic on both ports: C drives no DE pin (UART4 init 0x0800FF38, USART2 0x0801039C, UART4 send 0x08013A60); most likely the transceivers do not hear themselves |
| Seplos bootloader | 0x08000000-0x08007FFF (not in our dumps; it uses 0x0000-0x1A2B, pages 0-3); marker page 0x0803D000, see `src/platform/boot.rs` |
| Rust bootloader (**installed on the development pack 2026-12-02**: slot A v1.0.0, stage 0 SHA 5270585b; every start and every update now goes through it. **Slot B v1.1.0 since 2026-12-06** (confirmed by app 8df316c, stage 0 starts B, A is the fallback). From 1.1.0 a new slot is confirmed by a download it wrote or by the app after 60 s healthy, `bl_update::confirm`: install the app first, then the slot) | After the zero-erase install: the Seplos bootloader and its boot window (two half-words zeroed), a landing pad 0x08001B24, stage 0 0x08001C2C, slots A 0x08002000 and B 0x08004800 (10 KB each), their record pages 0x08007000/0x08007800 (commit record, pack-address log); the app's record at 0x0803D020. Marker word 0 "BOOT" = Seplos starts the app itself; anything else = stage 0 and the Rust bootloader. App updates work as before (`fwupdate.py`, UpdateBMS: the same protocol, at 19200, a window only after a power-on or reset-pin start, `--addr` in a bank); a bootloader update goes into slot B through the firmware (`blupdate.py send`). Other packs (stock Seplos bootloader, the installer pack): the window written whole, a trampoline at 0x08001A2C, the Seplos download loop's `b.n` 0x080017BE and its data 0x080017C4-0x080019DB zeroed (the loop slides into the trampoline) |
| BLE module (HLK-B40 type, "XZH_B40"; AT commands, then Modbus) | USART3 full remap PD8 TX / PD9 RX, 115200; PB12 module RESET (active high), PC6 function key (active low; a 0.5-3 s press = AT command mode), PD14 sleep input (low), PB13/PD15 status outputs (unread); `src/comms/ble.rs` |
| Inverter RS485 port | UART5, PC12 TX / PD2 RX. C opens it only with an RS485 protocol entry (C 0x080116E6), else PC12/PD2 are pull-down inputs (C 0x0800B320). OpenSeplos has no RS485 inverter protocol (the ASCII one retired 2026-12-01 to `attic/rs485_ascii.rs`, for flash space): UART5 is always off, and an RS485 entry runs as Pylon CAN. Not the display |
| AFE (cell voltages) | bit-bang I2C, PC1/PC2; PC3 VPRO (high only during the AFE init), PC0 an AFE control line held high (MODE or SHIP, not known which) |
| Fuel gauge (current/voltage) | bit-bang I2C, PC8 SDA / PC7 SCL |
| RTC + EEPROM | bit-bang I2C, PE2/PE3: RTC 0x32 (time; SRAM reg 0x14 = history count/head, capacities, cycles, magic 0xA5) and a 64 KB EEPROM at 0xA0 (history ring, `src/storage/history.rs`) |
| NTC / pack-V ADC | ADC1 + DMA1 CH1: PA1, PA4–PA7, PB0, PB1 |
| LED bar | PE4–PE6, PC13–PC15 |
| Other outputs | PE9 power hold (high), PD11 alarm (C 0x080153B2), PC4 fault (C 0x08015436), PC5 buzzer |
| Power button + start-up inputs | PE8 (button, active low), PE10 (external switch, high = off), PE11 (activation, active low: an outside source on the output terminals, inferred): floating inputs (C 0x0800F664), `src/power/key.rs` |
| Parallel address chain (bank mode: `bank::chain_task`, its own scheme, not C's) | PD3 toward the master (pin 4 of the middle "Internal 485" jack, RS485A), PD4 to the next pack (pin 4 of the right jack, RS485B); pin 5 of each is ground. Pull-up inputs (C 0x0801A1E8), open-drain pulses in C (5 ms per pack); OpenSeplos: a counted pulse down and an answer up, so every pack learns its position and the count (`src/bank/CHAIN.md`) |
| Parallel presence flags (bank mode: `bank::chain_task`, sampled on TIM2's 1 ms interrupt) | PD6 "a pack above" (the middle jack's pin 3, grounded by the right jack of the pack above), PD5 "a pack below" (the right jack's pin 6, grounded by the middle jack of the pack below); read by C's parallel-role state machine 0x08010A18 (rt+0x6D) |
| MOSFET gates (`src/outputs/mosfet_drive.rs`, C 0x0801058C) | PA10 discharge, PA11 charge, PD0 precharge, PB11 high during precharge, PE12 heater, PE13 current limiter; push-pull, low at init |
| AFE chip | Sinowealth SH367309 (register map), I2C address 0x1A. C sets CONF=0x00, so the AFE does not switch the FETs itself |

## Working rules

- **Parity first.** When you change behavior, name the C firmware function or address
  you matched (e.g. `pylon_can2_tx_state_machine`, `0x0800b2a8`) in a comment or in
  the commit message. If the Rust version deliberately differs, document it next to
  the code and in the relevant `.md`. `src/comms/can/VICTRON_CVL.md` is the model for this.
- Struct field names and offsets were audited against Ghidra (`src/config/TYPES_AUDIT.md`).
  Don't rename or reorder fields without checking it. Typed code uses the struct fields,
  the alarm, protection and output code too (`alarms::Regs` holds the runtime and config
  structs: `r.rt.voltage_flags`, `r.cfg.cell_ov_protection_mv`). The names in
  `config::offsets` (`cfg::CELL_OV_PROTECTION`, `rt::VOLTAGE`) are for code that really
  works on the C bytes (the Modbus maps, the history record); never a bare hex offset. Bits
  go by their names: runtime bytes in `config::status_bits` (set and cleared with its
  `SetBits`, `r.rt.voltage_flags.set_bits(voltage::CELL_LOW, true)`), config switch bytes
  cfg+0xD4..0xDD in `config::switches`.
- Watch units. CAN and Modbus scaling varies by field (10 mV, 10 mA, 0.1 K, permille).
  Check the spec doc before you change any scaling.
- Keep debug `defmt` logging out of hot paths when you're done, and always gate it behind `hal`.
  The log is a 4 KB ring read over Modbus on the development pack (`src/platform/debug_log.rs`): a chatty
  line pushes out the ones that explain a crash.
- Crashes: our own panic/HardFault/DefaultHandler (`src/platform/crash.rs`) switch the outputs off and
  reset at once; 3 failed starts in a row (no 60 s of uptime) run **safe mode** (`src/platform/boot.rs`:
  outputs off, RS485-1 Modbus only). `--features crash-test` (Modbus 0x1519 = 0xDEA0/1/2:
  panic, fault, hang) exists for emulator tests only.

## Reference docs

- `src/ARCHITECTURE.md`: interfaces, protocol dispatch table (21 entries at RAM `0x20000110`)
- `src/comms/modbus/REGISTERS.md`: Modbus register map
- `src/comms/can/PROTOCOLS.md`, `src/comms/can/VICTRON_CVL.md`: CAN protocols, CVL/CCL/DCL behavior
- `src/comms/can/VICTRON_GX.md`: every CAN frame a Victron GX decodes (from Venus OS v3.85)
- `src/config/TYPES_AUDIT.md`: config/runtime struct layout audit
- `TODO.md`: open work and the multi-pack plan (current scope: one pack)
- `src/IMPROVEMENTS.md`: bugs found in the Seplos firmware ("Seplos" there: the original C firmware) and in OpenSeplos's own code, and the deliberate differences from it: an index with each entry's status (Fixed, Partly fixed, Open, Deliberate difference, Replaced), then per entry what Seplos does, what OpenSeplos does, what is still open, and a reference line naming the Seplos functions (descriptive names, no raw addresses; a new name goes in the table at the end with its V1.43l address). Entry numbers are stable (cited as "IMPROVEMENTS.md N"); new entries take the next number
- `firmware/`: files from your own board (`firmware/README.md`: the stock bootloader for the emulator and the
  bootloader tests; the `.data` section and dispatch table `tools/decompress_data.py` extracts from your own C image)
- `testdata/`: test fixtures (`pack_config_page.bin`: the development pack's config page, 0x0803E000, 228 bytes)
- `attic/`: retired code (old Victron and XZH LCD implementations). Reference only, not compiled.

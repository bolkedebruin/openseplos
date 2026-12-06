# OpenSeplos

[![CI](https://github.com/bolkedebruin/openseplos/actions/workflows/ci.yml/badge.svg)](https://github.com/bolkedebruin/openseplos/actions/workflows/ci.yml)
[![Integration](https://github.com/bolkedebruin/openseplos/actions/workflows/integration.yml/badge.svg)](https://github.com/bolkedebruin/openseplos/actions/workflows/integration.yml)

An open-source firmware for the **Seplos BMS 3.0, 48 V 200 A board
("48200", hardware V11)**, written in Rust (`no_std`, [Embassy]). It
reimplements Seplos's C firmware V1.43l, reverse-engineered from the binary,
with **behavioral parity** as the first goal: the same protections, alarms,
Modbus registers and inverter CAN protocols (Pylon, Victron, and the other
entries of the C protocol table). Deliberate improvements over the original
are listed in [`src/IMPROVEMENTS.md`](src/IMPROVEMENTS.md); the main ones are
dynamic charge limits for the inverter (DVCC, [`src/comms/can/VICTRON_CVL.md`](src/comms/can/VICTRON_CVL.md)),
an EKF state of charge, a balancing and resistance learner, and an optional
pack-to-pack protocol for several packs in parallel ("bank mode",
[`src/bank/DESIGN.md`](src/bank/DESIGN.md)).

The repository also holds a small A/B **bootloader** in Rust
([`bootloader/`](bootloader/DESIGN.md)) that installs next to the Seplos
bootloader without erasing it, an **installer** that moves a stock pack to
OpenSeplos over RS485, the PC tools, and an **emulator** of the board for
testing without hardware ([`emulator/`](emulator/)).

[Embassy]: https://embassy.dev

> **Not affiliated with Seplos.** This is an independent project. "Seplos"
> is a trademark of its owner and is used here only to say which hardware
> this firmware runs on. No Seplos code or binaries are included in this
> repository (see [`firmware/README.md`](firmware/README.md)).

## Status and caveats

**Experimental.** Read this before you put it on a battery.

- It has run on one development pack (16S LiFePO4, 290 Ah, Victron GX on
  CAN) since November 2026, first directly through the Seplos bootloader,
  then through the OpenSeplos bootloader. That is all the field
  experience there is.
- **One board only: the 48200 (V11).** The 48100 board uses the same
  source with different current scaling: OpenSeplos on a 48100 would read
  the current twice too high and ask the inverter for up to 200 A. Do not
  flash it on anything else (`TODO.md`, "board profile").
- The installer (stock Seplos bootloader to OpenSeplos bootloader) has been
  tested in the emulator only; it knows exactly two Seplos bootloader
  builds and refuses any other.
- Bank mode (several packs in parallel) is off by default and has only run
  in simulation and in the emulator.
- Some behavior is not verified on real hardware yet; `TODO.md` lists the
  open points.

## Safety

**Battery systems are dangerous.** A BMS is the device that keeps a battery
from being overcharged, overdischarged, shorted or overheated. A firmware
bug, a wrong setting or an interrupted update can disable that protection
and can lead to fire, damage to the battery and the equipment around it,
injury or worse. Use this only if you understand the risks, can recover a
pack that does not start (an SWD probe and a backup of your flash:
`tools/swd_backup.sh`), and have independent protection (fuses, breakers,
the inverter's own limits). Update only an idle pack.

This software is provided "as is", without warranty of any kind (see
[`LICENSE`](LICENSE)). You use it at your own risk.

## Build and test

The toolchain is pinned in `rust-toolchain.toml` (rustup installs it). The
cargo aliases are in `.cargo/config.toml`:

```sh
cargo test-host                 # host unit tests of the firmware's logic
cargo test -p bootimage         # the bootloader's formats, slot choice, install plan
cargo check-fw                  # type-check the firmware (thumbv7m-none-eabi)
cargo build-fw --release        # build the firmware ELF
python3 tools/osbl/osbl.py build   # the Rust bootloader: both slots and stage 0, into target/osbl/
```

`osbl.py` needs `arm-none-eabi-objcopy`/`nm` (the GNU Arm toolchain).
Release builds take `DEFMT_LOG` from `.cargo/config.toml`; do not set it in
your shell for an image you flash. More commands (replays of recorded
battery data, the bank simulator, the settings tools) are in
[`CLAUDE.md`](CLAUDE.md), the developer guide.

CI (`.github/workflows/ci.yml`) runs these on every push and pull request
and uploads the images of each commit (firmware ELF and `.ehex`, the
bootloader slots and stage 0, the installer pack) as build artifacts;
`integration.yml` runs the boot and update paths in the emulator on `main`.

A few tests use Seplos files you have to provide yourself (the stock
bootloader); without them they skip that part and say so. See
[`firmware/README.md`](firmware/README.md).

## Flashing

All updates go over the BMS's RS485 port (#1, the "Internal 485" jacks)
with a USB-RS485 adapter; no debugger is needed.

- **An update image** for the Seplos bootloader protocol (what Seplos's
  UpdateBMS sends): `python3 tools/mkimage.py target/thumbv7m-none-eabi/release/openseplos out.ehex`.
  Keep the ELF of every image you flash: the firmware's log
  (`tools/rust_log.py`) is decoded with it.
- **The installer pack** (`python3 tools/osbl/osbl.py pack`, into
  `target/openseplos-installer/`) moves a pack from the Seplos firmware to
  OpenSeplos together with the OpenSeplos bootloader:
  `python3 install_openseplos.py --serial /dev/ttyUSB0 check`, then
  `install`. Read its README ([`tools/osbl/pack_readme.md`](tools/osbl/pack_readme.md))
  first; it also explains how to go back to the Seplos firmware.
- **Bootloader updates** on a pack that has the OpenSeplos bootloader go
  through the running firmware: `tools/blupdate.py`.

## Emulator

The firmware can run without hardware in a Unicorn-based emulator of the
board (CAN, RS485, the AFE, the RTC/EEPROM, flash, the Seplos bootloader),
which is how most changes were tested before they went on the pack:
`cargo run-fw --release`. Setup and usage: [`emulator/README.md`](emulator/README.md).
Emulator runs also need `patches/apply.sh` once after `cargo fetch`. It
patches embassy-stm32 in your cargo registry (an emulator-only workaround),
so every later build on that machine carries it: build images for a pack
with another `CARGO_HOME`, or take them from CI.

## Repository layout

| Path | What |
|---|---|
| `src/` | the firmware (`src/ARCHITECTURE.md`; Modbus map `src/comms/modbus/REGISTERS.md`; CAN `src/comms/can/PROTOCOLS.md`) |
| `bootimage/`, `bootloader/` | the bootloader's shared formats (host-tested) and the bootloader itself (`bootloader/DESIGN.md`) |
| `examples/` | host programs: replays of recorded data, the bank simulator, equivalence checks |
| `tools/` | PC tools: image builder, installer, settings, log reader, battery logger (`tools/batlog/`) |
| `emulator/` | the board emulator |
| `testdata/` | test fixtures |
| `firmware/` | local-only Seplos files (not in the repository) |
| `attic/` | retired code, for reference |
| `TODO.md` | open work and the development history |

## Contributing

See [`CONTRIBUTING.md`](CONTRIBUTING.md).

## License

MIT, see [`LICENSE`](LICENSE).

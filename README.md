# OpenSeplos

[![CI](https://github.com/bolkedebruin/openseplos/actions/workflows/ci.yml/badge.svg)](https://github.com/bolkedebruin/openseplos/actions/workflows/ci.yml)
[![Integration](https://github.com/bolkedebruin/openseplos/actions/workflows/integration.yml/badge.svg)](https://github.com/bolkedebruin/openseplos/actions/workflows/integration.yml)

An open-source firmware for the **Seplos BMS 3.0 16S boards: the 48 V
200 A board ("48200") and the 100 A board ("48100"), each as hardware V10
and V11**,
one build per board, written in Rust (`no_std`, [Embassy]). It
reimplements Seplos's C firmware V1.43l, reverse-engineered from the binary,
with **behavioral parity** as the first goal: the same protections, alarms,
Modbus registers and inverter CAN protocols (Pylon, Victron, and the other
entries of the C protocol table). Deliberate improvements over the original
are listed in [`src/IMPROVEMENTS.md`](src/IMPROVEMENTS.md); the main ones are
dynamic charge limits for the inverter (DVCC, [`src/comms/can/VICTRON_CVL.md`](src/comms/can/VICTRON_CVL.md)),
an EKF state of charge, a balancing and resistance learner, and an optional
pack-to-pack protocol for several packs in parallel ("bank mode",
[`src/bank/DESIGN.md`](src/bank/DESIGN.md)). Connecting a pack to a Victron
GX, with the GX and ESS settings to use: [`docs/victron-gx.md`](docs/victron-gx.md).
How the pack estimates its state of charge: [`docs/soc.md`](docs/soc.md).
How the cells are balanced: [`docs/balancing.md`](docs/balancing.md).
When the pack switches itself off and how to switch it back on: [`docs/power.md`](docs/power.md).

The repository also holds a small A/B **bootloader** in Rust
([`bootloader/`](bootloader/DESIGN.md)) that installs next to the Seplos
bootloader without erasing it, an **installer** that moves a stock pack to
OpenSeplos over RS485, the PC tools, and an **emulator** of the board for
testing without hardware ([`emulator/`](emulator/)).

[Embassy]: https://embassy.dev

## Status and caveats

**Experimental.** Read this before you put it on a battery.

- It has run on one pack (16S LiFePO4, 290 Ah, Victron GX on
  CAN) since November 2026, first directly through the Seplos bootloader,
  then through the OpenSeplos bootloader. That is all the field
  experience there is.
- **One build per board.** The Seplos BMS 3.0 16S comes as the 48200
  (200 A) and the 48100 (100 A), the 48200 as V10 (made before October
  2023; 8 shunts beside the terminals) and V11 (2 between them). The
  firmware cannot tell them apart, so the build decides (`src/board.rs`,
  `boards/`). There are four builds, one per board, each named after it in
  every file and tool: **48200-v11**, **48200-v10**, **48100-v11** and
  **48100-v10**. The wrong build reads the current 2x or 0.5x and can ask
  the inverter for more than the board takes. (The two 48100 builds read a
  board the same while its factory calibration page holds; without it, the
  48100-v11 build reads a 48100 V10 1.6x.) Only the 48200 V11 build has run
  on a real pack; the others have run in the emulator only, against Seplos's own
  builds for those boards (`emulator/ci/board_fixtures.py`).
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
cargo pack-sim                  # the firmware against a simulated pack: adversarial scenarios, safety invariants
cargo check-fw                  # type-check the firmware (thumbv7m-none-eabi)
cargo build-fw --release        # build the firmware ELF (48200-v11; also --features board-48200-v11)
cargo build-fw --release --features board-48200-v10
cargo build-fw --release --features board-48100-v11
cargo build-fw --release --features board-48100-v10
python3 tools/osbl/osbl.py build   # the Rust bootloader: both slots and stage 0, into target/osbl/
```

The board's numbers (the current scaling, the charge and rated current,
the factory capacities) come from its file in [`boards/`](boards/) at build
time (`build.rs`, `src/board.rs`); the emulator reads the same files
(`--board`). `cargo test-host --features board-<board>` runs the host
tests for a build.

`osbl.py` needs `arm-none-eabi-objcopy`/`nm` (the GNU Arm toolchain).
Release builds take `DEFMT_LOG` from `.cargo/config.toml`; do not set it in
your shell for an image you flash. More commands (replays of recorded
battery data, the bank simulator, the settings tools) are in
[`CLAUDE.md`](CLAUDE.md), the developer guide.

CI (`.github/workflows/ci.yml`) runs these on every push and pull request
and uploads the images of each commit (firmware ELF and `.ehex`, the
bootloader slots and stage 0, the installer pack) as build artifacts;
`integration.yml` runs the boot and update paths and the protections in the
emulator on `main`, and each build on each board (`emulator/ci/board_fixtures.py`:
the current it reads and the most it asks the inverter for, as a matrix in
the run's summary);
`release.yml` makes the releases ("Releases" below).

A few tests also use the stock Seplos bootloader and Seplos's own builds
for each board, which the repository does not hold: a local run needs them
in `firmware/` and fails without them; CI skips those parts. See
[`firmware/README.md`](firmware/README.md).

## Flashing

All updates go over the BMS's RS485 port (#1, the "Internal 485" jacks)
with a USB-RS485 adapter; no debugger is needed.

**Take the image and the installer pack named after your board**
(`48200-v11`, `48200-v10`, `48100-v11`, `48100-v10`; "Status and caveats" above). A running
OpenSeplos says which build it is: the boot log and the tools name the board
after the version, e.g. "OpenSeplos 2.2.2 48200-v11" (Modbus 0xA00F). The
installer refuses a pack for another board on a pack that runs OpenSeplos
(`--change-board` replaces a wrong build on purpose).

- **An update image** for the Seplos bootloader protocol (what Seplos's
  UpdateBMS sends): `python3 tools/mkimage.py target/thumbv7m-none-eabi/release/openseplos out.ehex`.
  Keep the ELF of every image you flash: the firmware's log
  (`tools/rust_log.py`) is decoded with it.
- **The installer pack** (`python3 tools/osbl/osbl.py pack [--board 48200-v11|48200-v10|48100]`, into
  `target/openseplos-installer/`; one pack per board) moves a pack from the Seplos firmware to
  OpenSeplos together with the OpenSeplos bootloader:
  `python3 install_openseplos.py --serial /dev/ttyUSB0 check`, then
  `install`. Read its README ([`tools/osbl/pack_readme.md`](tools/osbl/pack_readme.md))
  first; it also explains how to go back to the Seplos firmware.
- **Bootloader updates** on a pack that has the OpenSeplos bootloader go
  through the running firmware: `tools/blupdate.py`.

## Releases

Released images are on the [Releases page](https://github.com/bolkedebruin/openseplos/releases),
built by `.github/workflows/release.yml` from the release tag with an
unpatched cargo registry. Each release has:

| File | What |
|---|---|
| `openseplos-installer-X.Y.Z-<board>.zip` | The installer pack for the board (`48200-v11`, `48200-v10`, `48100-v11`, `48100-v10`): start here for a pack that runs the Seplos firmware (its `README.md` says how) |
| `openseplos-X.Y.Z-<board>.ehex` | The firmware update image for the board, for a pack that runs OpenSeplos |
| `openseplos-X.Y.Z-48200-v11-bank-can.ehex`, `-48200-v11-c-limits.ehex` | The 48200-v11 build's variants: the bank link on CAN; the C firmware's charge limits |
| `openseplos-X.Y.Z*.elf` | The ELF of each image: keep the one you flash, the log is decoded with it |
| `openseplos-bootloader-A.B.C-slot_a.bin`, `-slot_b.bin`, `-stage0.bin` (+ `.elf`) | The OpenSeplos bootloader (its own version), for `tools/blupdate.py` |
| `SHA256SUMS` | Checksums of all of the above |

Check what you downloaded before you flash it:

```sh
sha256sum -c --ignore-missing SHA256SUMS     # macOS: shasum -a 256 -c --ignore-missing SHA256SUMS
gh attestation verify openseplos-X.Y.Z.ehex --repo bolkedebruin/openseplos   # build provenance
```

The firmware reports its version as "OpenSeplos X.Y.Z": in the boot log,
at Modbus FC04 0xA00C, and in the tools (`rust_log.py`, `osettings.py`,
Home Assistant), next to the build id (the git commit): "OpenSeplos 2.0.0
(build a2ccc70)". A Victron GX shows major and minor as the Firmware
version (v2.2) and the name with the start of the build id as the
connection information ("OpenSeplos a2ccc"). Images built
from a commit between releases (CI artifacts, your own builds) report the
version in `Cargo.toml` and differ from the release by their build id.
Changes per release: [`CHANGELOG.md`](CHANGELOG.md).

### Cutting a release

1. Set the version in `Cargo.toml` (`[package] version`, the one source:
   the firmware reports it), update `CHANGELOG.md`, run `cargo test-host`
   (it updates `Cargo.lock`), and commit. A pre-release is `X.Y.Z-rc.N`.
   The bootloader keeps its own version (`bootloader/Cargo.toml`).
2. Optionally a dry run: Actions, "Release", "Run workflow" on the branch
   (dry run is the default): it builds everything and attaches the assets
   to the run, without a release. `tools/release_assets.sh` does the same
   build locally (with a `CARGO_HOME` whose registry is not patched).
3. Tag and push the tag: `git tag -a vX.Y.Z -m "OpenSeplos X.Y.Z"` and
   `git push origin vX.Y.Z`. The workflow fails if the tag is not the
   `Cargo.toml` version, then builds, attests and publishes the release
   (a pre-release for `-rc.N` tags) with notes listing the commits since
   the previous tag.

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
| `docs/` | guides for owners: [`docs/victron-gx.md`](docs/victron-gx.md), connecting to a Victron GX; [`docs/soc.md`](docs/soc.md), how the state of charge is estimated; [`docs/balancing.md`](docs/balancing.md), cell balancing; [`docs/power.md`](docs/power.md), switching off and on |
| `src/` | the firmware (`src/ARCHITECTURE.md`; Modbus map `src/comms/modbus/REGISTERS.md`; CAN `src/comms/can/PROTOCOLS.md`) |
| `bootimage/`, `bootloader/` | the bootloader's shared formats (host-tested) and the bootloader itself (`bootloader/DESIGN.md`) |
| `examples/` | host programs: replays of recorded data, the bank and pack simulators (`examples/pack_sim/README.md`), equivalence checks |
| `tools/` | PC tools: image builder, installer, settings, log reader, battery logger (`tools/batlog/`) |
| `boards/` | the boards (48200 V10 and V11, 48100 V10 and V11) as JSON with a schema: the firmware build and the emulator read them |
| `emulator/` | the board emulator |
| `testdata/` | test fixtures |
| `firmware/` | your own board's files for the emulator and a few tests ([`firmware/README.md`](firmware/README.md)) |
| `attic/` | retired code, for reference |
| `TODO.md` | open work and the development history |

## Contributing

See [`CONTRIBUTING.md`](CONTRIBUTING.md).

## License

MIT, see [`LICENSE`](LICENSE).

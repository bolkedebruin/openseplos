# Contributing

Thanks for your interest. This firmware protects batteries, so changes are
held to a high bar: small, explained, and tested.

## Before you send a change

Run at least:

```sh
cargo test-host
cargo test -p bootimage
cargo check-fw
env -u DEFMT_LOG cargo build-fw --release
```

and, if you touched the bootloader or `bootimage/`, `python3 tools/osbl/osbl.py build`.
For refactors of the 100 ms pass or the 1 ms checks, run `cargo regs-equiv`
before and after and compare the outputs (`CLAUDE.md`). Changes to timing,
the bank protocol or the update paths should also be run in the emulator
(`emulator/README.md`) and, for the bank, `cargo bank-sim`.

## Parity first

The primary goal is behavioral parity with Seplos's C firmware V1.43l.

- When you change behavior, name the C function or address you matched
  (e.g. `0x0800B2A8`) in a comment or in the commit message.
- If the Rust code deliberately differs from C, document it next to the code
  and in the relevant `.md` (`src/comms/can/VICTRON_CVL.md` is the model),
  and list real improvements in `src/IMPROVEMENTS.md` (an index row and an
  entry with the next free number; entry numbers never change).
- Struct fields and offsets were audited against the binary
  (`src/config/TYPES_AUDIT.md`): don't rename or reorder them without
  checking it.
- Watch units: CAN and Modbus scaling differ per field.

`CLAUDE.md` is the full developer guide (build commands, crate structure,
hardware map, working rules).

## What not to contribute

- **No Seplos code or data.** Don't commit Seplos binaries, dumps of a
  board's flash, disassembly listings or byte arrays copied from them.
  Addresses, register maps, constants and descriptions of behavior are fine.
  Local Seplos files belong in `firmware/` (ignored, see
  `firmware/README.md`).
- **No personal data**: serial numbers of your pack, MCU unique IDs,
  hostnames, IP addresses, home paths, tokens.
- Don't flash test-only builds (`crash-test`, `wd-stall-test`,
  `no-power-off`, `stage0-install` outside the installer) on a battery in
  use; `tools/mkimage.py` refuses them unless told otherwise.

By contributing you agree that your contribution is licensed under the MIT
license of this repository.

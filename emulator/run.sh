#!/usr/bin/env bash
# The runner for thumbv7m (.cargo/config.toml): `cargo run-fw --release`
# runs the firmware here. Also usable by hand:
#
#   emulator/run.sh <firmware ELF/HEX/.ehex> [seplos_emu options]
#
# The engine: LIBUNICORN_PATH, default emulator/engine/build/lib (build it
# with emulator/engine/build.sh, then `uv sync` in emulator/, see README.md).
#
# The image at 0x08000000 (SEPLOS_BOOT):
#   unset    firmware/seplos_bootloader.bin if you put the Seplos bootloader
#            of your own board there (it is not in the repository), else
#            none: the application starts directly from its vector table
#   stub     the boot stand-in (emulator/bootstub, built on demand)
#   direct   none
#   <path>   that image
# GDB stub on port 1234 (SEPLOS_GDB_PORT; "off" for none).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"
export LIBUNICORN_PATH="${LIBUNICORN_PATH:-$HERE/engine/build/lib}"

if [ ! -d "$HERE/.venv" ]; then
    echo "run.sh: no emulator venv: emulator/engine/build.sh, then" \
         "(cd emulator && LIBUNICORN_PATH=\$PWD/engine/build/lib uv sync)" >&2
    exit 1
fi

boot=()
case "${SEPLOS_BOOT:-}" in
    "")
        if [ -f "$ROOT/firmware/seplos_bootloader.bin" ]; then
            boot=(--seplos-bootloader "$ROOT/firmware/seplos_bootloader.bin")
        else
            echo "run.sh: no firmware/seplos_bootloader.bin: the application starts directly" \
                 "(SEPLOS_BOOT=stub for the boot stand-in)" >&2
        fi
        ;;
    stub)
        bin="$HERE/bootstub/build/bootstub.bin"
        if [ ! -f "$bin" ] || [ "$HERE/bootstub/bootstub.S" -nt "$bin" ]; then
            "$HERE/bootstub/build.sh" >/dev/null
        fi
        boot=(--seplos-bootloader "$bin")
        ;;
    direct) ;;
    *) boot=(--seplos-bootloader "$SEPLOS_BOOT") ;;
esac

gdb=()
port="${SEPLOS_GDB_PORT:-1234}"
[ "$port" = "off" ] || gdb=(--gdb "$port")

exec uv run --project "$HERE" --no-sync "$HERE/seplos_emu.py" \
    ${gdb[@]+"${gdb[@]}"} ${boot[@]+"${boot[@]}"} "$@"

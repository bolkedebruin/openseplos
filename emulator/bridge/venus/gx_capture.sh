#!/bin/sh
# Run a firmware image in the emulator against a fresh virtual GX and dump
# what the GX made of it.
#   venus/gx_capture.sh <firmware> <out.txt> [seconds=120] [seplos_emu args, e.g. -p sma]
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
FW=$1; OUT=$2; SECS=${3:-120}; shift 3 || shift $#
"$HERE/venus_gx.sh" up >/dev/null
EMUDIR=$(cd "$HERE/../.." && pwd)
cd "$EMUDIR"
export LIBUNICORN_PATH=${LIBUNICORN_PATH:-$EMUDIR/engine/build/lib} DEFMT_LOG=${DEFMT_LOG:-info}
timeout "$SECS" uv run --no-sync "$HERE/../emu_bridge.py" "$FW" --can 127.0.0.1:2900 "$@" \
    > "$OUT.emu.log" 2>&1 &
EMU=$!
sleep $((SECS - 10))
"$HERE/venus_gx.sh" dump > "$OUT"
"$HERE/venus_gx.sh" dump com.victronenergy.system > "$OUT.system"
"$HERE/venus_gx.sh" log can-bus-bms > "$OUT.bms.log"
wait $EMU 2>/dev/null || true
echo "GX timeouts: $(grep -c 'bms timeout' "$OUT.bms.log" || true); emulated time: $(grep -oE '\[[0-9]+ms\]' "$OUT.emu.log" | tail -1)"

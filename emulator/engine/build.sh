#!/usr/bin/env bash
# The emulator's engine: upstream Unicorn at a pinned commit plus the patch
# series in patches/ (Cortex-M NVIC and exception model, the STM32 DMA,
# UART, ADC and timer models, the guest clock). See README.md.
#
#   emulator/engine/build.sh [OUT]       (default: emulator/engine/build)
#
# OUT/src   the upstream clone with the series applied (git am)
# OUT/lib   the CMake build: Release, ARM only (libunicorn.so / .dylib)
#
# Prints the library directory last: the value for LIBUNICORN_PATH.
# Rebuilds only what changed when OUT already holds this series (the
# applied series is recorded in OUT/series.sha256); a different series
# starts from a fresh clone.
set -euo pipefail

UPSTREAM_URL="https://github.com/unicorn-engine/unicorn.git"
UPSTREAM_COMMIT="7c5db94191defc1e04a4f66f4eb1220903cba837"   # unicorn master, 2026-02-17

for tool in git cmake pkg-config; do
    command -v "$tool" >/dev/null || { echo "build.sh: $tool not found" >&2; exit 1; }
done

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$HERE/build}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
SRC="$OUT/src"
LIB="$OUT/lib"

if command -v sha256sum >/dev/null 2>&1; then
    SERIES_SHA="$(cat "$HERE"/patches/*.patch | sha256sum | cut -d' ' -f1)"
else
    SERIES_SHA="$(cat "$HERE"/patches/*.patch | shasum -a 256 | cut -d' ' -f1)"
fi

if [ ! -f "$OUT/series.sha256" ] || [ "$(cat "$OUT/series.sha256")" != "$SERIES_SHA" ]; then
    rm -rf "$SRC" "$LIB" "$OUT/series.sha256"
    git init -q "$SRC"
    git -C "$SRC" remote add origin "$UPSTREAM_URL"
    git -C "$SRC" fetch -q --depth 1 origin "$UPSTREAM_COMMIT"
    git -C "$SRC" checkout -q --detach FETCH_HEAD
    # git am needs a committer; the patches keep their own author and date.
    git -C "$SRC" -c user.name="openseplos-build" -c user.email="build@localhost" \
        -c core.autocrlf=false am -q --keep-cr "$HERE"/patches/*.patch
    echo "$SERIES_SHA" > "$OUT/series.sha256"
fi

JOBS="$( (command -v nproc >/dev/null && nproc) || sysctl -n hw.ncpu 2>/dev/null || echo 4)"
# Configure once (QEMU's configure step regenerates headers: everything
# would compile again), then build what changed.
if ! { { [ -f "$LIB/CMakeCache.txt" ] || cmake -S "$SRC" -B "$LIB" -DCMAKE_BUILD_TYPE=Release \
             -DUNICORN_ARCH=arm -DUNICORN_BUILD_TESTS=OFF; } \
       && cmake --build "$LIB" -j "$JOBS"; } >"$OUT/build.log" 2>&1; then
    tail -40 "$OUT/build.log" >&2
    echo "unicorn build failed: $OUT/build.log" >&2
    exit 1
fi

ls "$LIB"/libunicorn.* >/dev/null
echo "$LIB"

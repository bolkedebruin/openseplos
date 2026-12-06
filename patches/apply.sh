#!/usr/bin/env bash
# Apply the embassy-stm32 TCG DCE workaround to the cargo registry.
#
# Why: the Unicorn-fork emulator's TCG DCE pass eliminates instructions in
# embassy's on_interrupt TX path, preventing UART TX from draining.  This
# patch inserts volatile scratch writes that TCG can't eliminate.
#
# Scope: PATCH IS REGISTRY-WIDE — affects every project using
# embassy-stm32 0.6.0 on this machine.  Revert with: cargo clean + re-fetch
# the crate.  Only needed for emulator testing; real firmware doesn't need
# this.
#
# Run once after `cargo fetch` in this project.

set -euo pipefail

PATCH_FILE="$(dirname "$0")/embassy-stm32-0.6.0-tcg-dce-workaround.patch"
REGISTRY_DIR="${CARGO_HOME:-$HOME/.cargo}/registry/src"

# Find the embassy-stm32-0.6.0 directory (registry hash varies per machine).
TARGET_DIR=$(find "$REGISTRY_DIR" -maxdepth 2 -type d -name 'embassy-stm32-0.6.0' 2>/dev/null | head -1)

if [[ -z "$TARGET_DIR" ]]; then
    echo "ERROR: embassy-stm32-0.6.0 not found in registry. Run 'cargo fetch' first." >&2
    exit 1
fi

echo "Target: $TARGET_DIR"

# Detect already-patched state (idempotent).
if grep -q 'Unicorn-fork TCG DCE' "$TARGET_DIR/src/usart/buffered.rs" 2>/dev/null; then
    echo "Already patched. Nothing to do."
    exit 0
fi

echo "Applying patch..."
patch -d "$TARGET_DIR" -p1 < "$PATCH_FILE"
echo "Done."

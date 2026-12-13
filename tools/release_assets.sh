#!/usr/bin/env bash
# The release assets of this commit, with versioned names, their
# SHA256SUMS and the release notes (.github/workflows/release.yml runs it;
# it runs the same on a developer's machine).
#
#     tools/release_assets.sh [OUT_DIR]          # default target/release-assets
#
# OUT_DIR/assets/: the firmware (default, bank-can, c-limits) as .ehex and
# .elf, the Rust bootloader (slots A and B, stage 0; .bin and .elf), the
# installer pack as a .zip, SHA256SUMS. OUT_DIR/notes.md: the release
# notes (safety, the CHANGELOG entry, assets, checksums, the commits since
# the previous tag).
# OUT_DIR/version: the version, for the workflow. The notes take the
# version's entry from CHANGELOG.md ("## X.Y.Z") when there is one.
#
# The version is the `openseplos` package version in Cargo.toml (the
# firmware reports it, src/lib.rs FW_VERSION_STR); RELEASE_TAG, when set,
# must equal "v" + that version. Images for a pack are built from an
# unpatched cargo registry (patches/apply.sh is for the emulator only): the
# script stops on a patched one. Build with another CARGO_HOME for a local
# run on a machine that runs the emulator. DEFMT_LOG is unset (the log
# levels come from .cargo/config.toml).
#
# Needs: cargo (rust-toolchain.toml), python3, arm-none-eabi-size/objcopy/nm,
# zip, sha256sum or shasum, git.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
OUT="${1:-target/release-assets}"
ASSETS="$OUT/assets"
# The app region: 0x08008000 up to the bootloader marker page 0x0803D000
# (memory.x, TODO.md "Flash budget").
FLASH_BUDGET="${FLASH_BUDGET:-217088}"
unset DEFMT_LOG

fail() { echo "::error::$*" >&2; exit 1; }
sha256() { if command -v sha256sum >/dev/null; then sha256sum "$@"; else shasum -a 256 "$@"; fi; }

# --- The version: Cargo.toml, and the tag if there is one -------------------
VERSION="$(cargo metadata --no-deps --format-version 1 --offline 2>/dev/null ||
           cargo metadata --no-deps --format-version 1)"
VERSION="$(printf '%s' "$VERSION" | python3 -c \
    'import json, sys; print(next(p["version"] for p in json.load(sys.stdin)["packages"] if p["name"] == "openseplos"))')"
[ -n "$VERSION" ] || fail "no openseplos package version in Cargo.toml"
if [ -n "${RELEASE_TAG:-}" ] && [ "${RELEASE_TAG#v}" != "$VERSION" ]; then
    fail "tag $RELEASE_TAG does not match the openseplos version in Cargo.toml ($VERSION): bump Cargo.toml and tag v$VERSION, or tag the commit that has it"
fi
case "$VERSION" in *-*) PRERELEASE=true ;; *) PRERELEASE=false ;; esac
BUILD="$(git rev-parse --short=7 HEAD)"
if ! git diff --quiet HEAD -- src Cargo.toml Cargo.lock memory.x bootloader bootimage tools; then
    [ -n "${CI:-}" ] && fail "the tree has changes: release assets are built from a commit"
    echo "WARNING: the tree has changes: the build id ends in '+'; not for a release" >&2
fi
echo "OpenSeplos $VERSION (build $BUILD), pre-release: $PRERELEASE"

# --- An unpatched cargo registry ---------------------------------------------
cargo fetch
if grep -rqs 'Unicorn-fork TCG DCE' "${CARGO_HOME:-$HOME/.cargo}"/registry/src/*/embassy-stm32-0.6.0/src/usart/buffered.rs; then
    fail "embassy-stm32 in the cargo registry carries patches/apply.sh (emulator only): build release images with another CARGO_HOME"
fi

rm -rf "$OUT"
mkdir -p "$ASSETS" "$OUT/elf"

# --- The firmware: one build per board (src/board.rs: 48200-v11, 48200-v10,
# 48100-v11, 48100-v10), each with its installer image; the variants bank-can and c-limits
# of the 48200-v11 build. Every file names its board. ---------------------------
for v in board-48200-v11 board-48200-v10 board-48100-v11 board-48100-v10 \
         board-48200-v11,bank-can board-48200-v11,c-limits \
         board-48200-v11,stage0-install board-48200-v10,stage0-install \
         board-48100-v11,stage0-install board-48100-v10,stage0-install; do
    cargo build-fw --release --features "$v"
    board="${v%%,*}"; board="${board#board-}"
    case "$v" in
        *,stage0-install) name="openseplos-installer-$VERSION-$board" ;;
        *,*) name="openseplos-$VERSION-$board-${v#*,}" ;;
        *) name="openseplos-$VERSION-$board" ;;
    esac
    cp target/thumbv7m-none-eabi/release/openseplos "$OUT/elf/$name.elf"
done

# The version the firmware reports (the boot log's FW_VERSION_STR) and the
# build in the Victron connection information ("OpenSeplos" and the first 5
# characters of the build id, CAN 0x383/0x384).
for elf in "$OUT"/elf/*.elf; do
    LC_ALL=C grep -a -q -F -- "$VERSION" "$elf" || fail "$(basename "$elf"): version $VERSION not in the ELF"
    LC_ALL=C grep -a -q -F -- "OpenSeplos ${BUILD:0:5}" "$elf" ||
        fail "$(basename "$elf"): no \"OpenSeplos ${BUILD:0:5}\" (CAN 0x383/0x384)"
done

# --- Flash budget -------------------------------------------------------------
summary="${GITHUB_STEP_SUMMARY:-/dev/null}"
{
    echo "### Flash budget (app region, $FLASH_BUDGET bytes)"
    echo
    echo "| Image | text + data | free |"
    echo "|---|---:|---:|"
} >> "$summary"
over=0
for elf in "$OUT"/elf/*.elf; do
    read -r text data _ < <(arm-none-eabi-size -B "$elf" | awk 'NR == 2 { print $1, $2, $3 }')
    used=$((text + data))
    free=$((FLASH_BUDGET - used))
    echo "$(basename "$elf"): $used bytes, $free free"
    echo "| $(basename "$elf" .elf) | $used | $free |" >> "$summary"
    if [ "$free" -lt 0 ]; then
        echo "::error::$(basename "$elf"): $used bytes, over the $FLASH_BUDGET-byte app region by $((-free))" >&2
        over=1
    fi
done
[ "$over" = 0 ] || exit 1

# --- Update images (the installer image goes only into the pack) -------------
for name in "openseplos-$VERSION-48200-v11" "openseplos-$VERSION-48200-v10" \
            "openseplos-$VERSION-48100-v11" "openseplos-$VERSION-48100-v10" \
            "openseplos-$VERSION-48200-v11-bank-can" "openseplos-$VERSION-48200-v11-c-limits"; do
    python3 tools/mkimage.py "$OUT/elf/$name.elf" "$ASSETS/$name.ehex"
    cp "$OUT/elf/$name.elf" "$ASSETS/$name.elf"
done

# --- The Rust bootloader ------------------------------------------------------
python3 tools/osbl/osbl.py build
BL_VERSION="$(python3 -c '
import struct, sys
v = struct.unpack_from("<I", open(sys.argv[1], "rb").read(), 0x40 + 16)[0]
print(f"{v >> 16}.{v >> 8 & 0xFF}.{v & 0xFF}")' target/osbl/slot_a.bin)"
for f in slot_a slot_b stage0; do
    cp "target/osbl/$f.bin" "$ASSETS/openseplos-bootloader-$BL_VERSION-$f.bin"
    cp "target/osbl/$f.elf" "$ASSETS/openseplos-bootloader-$BL_VERSION-$f.elf"
done

# --- The installer packs: one per board ---------------------------------------
for board in 48200-v11 48200-v10 48100-v11 48100-v10; do
    sfx="-$board"
    PACK="$OUT/openseplos-installer-$VERSION$sfx"
    python3 tools/osbl/osbl.py pack --no-build --out "$PACK" --board "$board" \
        --normal-elf "$OUT/elf/openseplos-$VERSION$sfx.elf" \
        --installer-elf "$OUT/elf/openseplos-installer-$VERSION$sfx.elf"
    python3 - "$PACK/manifest.json" "$VERSION" "$BL_VERSION" "$board" <<'EOF'
import json, sys
m = json.load(open(sys.argv[1]))
assert m["version"] == sys.argv[2], f"pack manifest version {m['version']} != {sys.argv[2]}"
assert m["bootloader_version"] == sys.argv[3], f"pack bootloader {m['bootloader_version']} != {sys.argv[3]}"
assert m["board"] == sys.argv[4], f"pack board {m['board']} != {sys.argv[4]}"
EOF
    (cd "$OUT" && rm -f "assets/openseplos-installer-$VERSION$sfx.zip" &&
        zip -q -r -X "assets/openseplos-installer-$VERSION$sfx.zip" "openseplos-installer-$VERSION$sfx")
done

# --- Checksums ----------------------------------------------------------------
(cd "$ASSETS" && sha256 -- * > ../SHA256SUMS && mv ../SHA256SUMS SHA256SUMS)

# --- Release notes ------------------------------------------------------------
REPO="${GITHUB_REPOSITORY:-bolkedebruin/openseplos}"
TAG="${RELEASE_TAG:-v$VERSION}"
PREV="$(git describe --tags --abbrev=0 --match 'v*.*.*' HEAD^ 2>/dev/null || true)"
{
    echo "OpenSeplos $VERSION (build $BUILD), the firmware for the Seplos BMS 3.0 16S boards (48200 V11, 48200 V10, 48100 V11, 48100 V10; one build per board), with the OpenSeplos bootloader $BL_VERSION."
    echo
    echo "> [!WARNING]"
    echo "> **Experimental firmware for a device that protects a battery.** A firmware bug, a wrong setting or an interrupted update can disable that protection and can lead to fire, damage or injury. **One build per board** (48200-v11, 48200-v10, 48100-v11, 48100-v10; every file names its board): the wrong one reads the current 2x or 0.5x and can ask the inverter for more than the board takes; only the 48200 V11 build has run on a real pack. Update only an idle pack, with independent protection (fuses, breakers, the inverter's own limits) and a way to recover a pack that does not start. Read the [Safety](https://github.com/$REPO/blob/$TAG/README.md#safety) and [Flashing](https://github.com/$REPO/blob/$TAG/README.md#flashing) sections of the README and the installer's [README](https://github.com/$REPO/blob/$TAG/tools/osbl/pack_readme.md) first. Provided as is, without warranty (MIT)."
    changes="$(awk -v v="## $VERSION" '$0 == v { on = 1; next } on && /^## / { exit } on' CHANGELOG.md 2>/dev/null || true)"
    if [ -n "$changes" ]; then
        echo
        echo "## What is in it (CHANGELOG.md)"
        printf '%s\n' "$changes"
    fi
    echo
    echo "## Assets"
    echo
    echo "| File | What |"
    echo "|---|---|"
    echo "| \`openseplos-installer-$VERSION-48200-v11.zip\` | **Start here** for a pack that runs the Seplos firmware, on a **48200 V11** (200 A, made from October 2023; 2 shunts between the terminals): the installer pack (\`install_openseplos.py\`, its README, the images, the bootloader, the ELFs, its own SHA256SUMS). Moves the pack to OpenSeplos and the OpenSeplos bootloader over RS485. |"
    echo "| \`openseplos-installer-$VERSION-48200-v10.zip\` | The same for a **48200 V10** (200 A, made before October 2023; 8 shunts beside the terminals). |"
    echo "| \`openseplos-installer-$VERSION-48100-v11.zip\` | The same for a **48100 V11** (100 A, made from October 2023). |"
    echo "| \`openseplos-installer-$VERSION-48100-v10.zip\` | The same for a **48100 V10** (100 A, made before October 2023). |"
    echo "| \`openseplos-$VERSION-48200-v11.ehex\`, \`-48200-v10.ehex\`, \`-48100-v11.ehex\`, \`-48100-v10.ehex\` | The firmware update image for each board (the DVCC limits, bank link on RS485), for the Seplos bootloader protocol (UpdateBMS, \`fwupdate.py\`) on a pack that runs OpenSeplos. The wrong board's image reads the current 2x or 0.5x and can ask the inverter for more than the board takes; \`install_openseplos.py\` refuses a pack for another board's build. |"
    echo "| \`openseplos-$VERSION-48200-v11-bank-can.ehex\` | The 48200-v11 build with the bank's pack-to-pack link on CAN2 instead of RS485. |"
    echo "| \`openseplos-$VERSION-48200-v11-c-limits.ehex\` | The 48200-v11 build sending the C firmware's CVL/CCL/DCL (parity runs). |"
    echo "| \`openseplos-$VERSION*.elf\` | The ELF of each image: keep the one you flash, the firmware's log (\`tools/rust_log.py\`, Home Assistant) is decoded with it. |"
    echo "| \`openseplos-bootloader-$BL_VERSION-slot_a.bin\`, \`-slot_b.bin\` | The OpenSeplos bootloader, one image per slot (image + trailer), for \`tools/blupdate.py send\` on a pack that has it. |"
    echo "| \`openseplos-bootloader-$BL_VERSION-stage0.bin\` | Stage 0 (installed once by the installer). |"
    echo "| \`openseplos-bootloader-$BL_VERSION-*.elf\` | Their ELFs. |"
    echo "| \`SHA256SUMS\` | The checksums below: \`sha256sum -c SHA256SUMS\` (macOS: \`shasum -a 256 -c SHA256SUMS\`). |"
    echo
    echo "The firmware reports its version as \"OpenSeplos $VERSION\" (boot log, Modbus FC04 0xA00C; a Victron GX shows major and minor); its build id is \`$BUILD\` (Modbus 0x8000, \`rust_log.py\`; on a Victron GX the connection information \"OpenSeplos ${BUILD:0:5}\")."
    echo
    echo "## Checksums"
    echo
    echo '```'
    cat "$ASSETS/SHA256SUMS"
    echo '```'
    echo
    if [ -n "$PREV" ]; then
        echo "## Changes since $PREV"
        range="$PREV..HEAD"
    else
        echo "## Changes"
        range="HEAD"
    fi
    echo
    git log --no-merges -n 300 --pretty='- %s (%h)' "$range"
    if [ -n "$PREV" ]; then
        echo
        echo "Full diff: https://github.com/$REPO/compare/$PREV...$TAG"
    fi
} > "$OUT/notes.md"
echo "$VERSION" > "$OUT/version"
echo "$PRERELEASE" > "$OUT/prerelease"
echo "$BL_VERSION" > "$OUT/bootloader_version"

echo
echo "Assets in $ASSETS (OpenSeplos $VERSION, bootloader $BL_VERSION):"
ls -l "$ASSETS"

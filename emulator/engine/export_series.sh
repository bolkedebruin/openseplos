#!/usr/bin/env bash
# Refresh patches/ from a Unicorn checkout with the engine's branch:
#
#   emulator/engine/export_series.sh UNICORN_DIR [BRANCH]   (default: arm-cortex-m-nvic-port)
#
# One patch per commit on top of the pinned upstream commit (build.sh's
# UPSTREAM_COMMIT; rebase the branch first to move the pin, and change it
# there). Left out: install/ (copies of upstream headers). The author is
# written as the project, and session trailers are dropped; review the
# series before committing it (git diff --stat, grep for paths and names),
# then run build.sh into a fresh directory.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$1"
BRANCH="${2:-arm-cortex-m-nvic-port}"
BASE="$(sed -n 's/^UPSTREAM_COMMIT="\([0-9a-f]*\)".*/\1/p' "$HERE/build.sh")"
git -C "$SRC" merge-base --is-ancestor "$BASE" "$BRANCH" || {
    echo "$BRANCH is not based on $BASE" >&2; exit 1; }
rm -f "$HERE"/patches/*.patch
git -C "$SRC" format-patch -q --no-signature -o "$HERE/patches" "$BASE..$BRANCH" -- . ':(exclude)install'
sed -i.bak -e 's/^From: .* <.*>$/From: OpenSeplos <openseplos@users.noreply.github.com>/' \
    -e '/^Claude-Session: /d' "$HERE"/patches/*.patch
rm -f "$HERE"/patches/*.bak
ls "$HERE"/patches/*.patch | wc -l

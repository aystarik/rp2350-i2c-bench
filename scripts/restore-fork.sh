#!/usr/bin/env bash
# Recreate third_party/fork at the revision Cargo.toml pins.
#
# The fork is the ONLY way to obtain a buildable rp2350-emu: it carries 27
# commits on top of upstream 0.2.6.
#
# Usage: scripts/restore-fork.sh [remote-url | --patch]
#   Default: clone the published fork at the pinned revision.
#   --patch: rebuild offline from upstream plus the tracked patch bundle.
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
FORK="$ROOT/third_party/fork"
PIN=$(grep -oE 'rev = "[0-9a-f]+"' "$ROOT/Cargo.toml" | head -1 | cut -d'"' -f2)
UPSTREAM_BASE=8e20a82e64ef0a416e21af20edd964138ecd41be
PATCH_BUNDLE="$ROOT/third_party/rp2350-i2c-bench.patch"
DEFAULT_REMOTE=https://github.com/aystarik/picoem.git

REMOTE="${1:-$DEFAULT_REMOTE}"

if [ "$REMOTE" != "--patch" ]; then
    rm -rf "$FORK"
    git clone "$REMOTE" "$FORK"
    git -C "$FORK" checkout "$PIN"
    echo "restored $FORK from $REMOTE at $PIN"
    exit 0
fi

if [ ! -f "$PATCH_BUNDLE" ]; then
    echo "error: $PATCH_BUNDLE missing; clone the published fork instead:" >&2
    echo "  scripts/restore-fork.sh $DEFAULT_REMOTE" >&2
    exit 1
fi

rm -rf "$FORK"
git clone https://github.com/0x4D44/picoem "$FORK"
git -C "$FORK" checkout "$UPSTREAM_BASE"
git -C "$FORK" apply "$PATCH_BUNDLE"
git -C "$FORK" add -A
git -C "$FORK" -c user.name="patch" -c user.email="patch@local" \
    commit -q -m "Apply the rp2350-i2c-bench patches"
GOT=$(git -C "$FORK" rev-parse HEAD)
GOT_TREE=$(git -C "$FORK" rev-parse HEAD^{tree})
echo "restored $FORK"
echo "  commit $GOT"
echo "  tree   $GOT_TREE"

# A rebuilt commit cannot reproduce the original sha, because committer identity
# and timestamps are part of the object. The TREE is stable and is what the
# patches actually determine, so that is the reproducibility check.
EXPECTED_TREE=e8dbe64658e76af0a391892baac6e154782cd60d
if [ "$GOT_TREE" != "$EXPECTED_TREE" ]; then
    echo "error: patched tree $GOT_TREE != expected $EXPECTED_TREE" >&2
    echo "       the patch bundle does not apply cleanly to this upstream base" >&2
    exit 1
fi
echo "  tree matches the expected patched tree"

if [ "$GOT" != "$PIN" ]; then
    echo
    echo "note: this rebuilt commit has a different sha from the published pin ($PIN)." >&2
    echo "      The tree matches, but Cargo cannot fetch this commit from the remote." >&2
    echo "      For an offline build, point the dependency at $FORK." >&2
fi

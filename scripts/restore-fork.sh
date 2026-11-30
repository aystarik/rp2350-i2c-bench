#!/usr/bin/env bash
# Recreate third_party/fork at the revision Cargo.toml pins.
#
# The fork is the ONLY way to obtain a buildable rp2350-emu: upstream 0.2.6 is
# missing 16 patches. Until it is pushed to a public remote, this script rebuilds
# it locally from upstream plus the patch commit in checkpoints/.
#
# Usage: scripts/restore-fork.sh [remote-url]
#   With a remote-url, clone that instead of rebuilding from upstream.
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
FORK="$ROOT/third_party/fork"
PIN=$(grep -oE 'rev = "[0-9a-f]+"' "$ROOT/Cargo.toml" | head -1 | cut -d'"' -f2)
UPSTREAM_BASE=8e20a82e64ef0a416e21af20edd964138ecd41be
PATCH_BUNDLE="$ROOT/third_party/rp2350-i2c-bench.patch"

if [ -n "${1:-}" ]; then
    rm -rf "$FORK"
    git clone "$1" "$FORK"
    git -C "$FORK" checkout "$PIN"
    echo "restored $FORK from $1 at $PIN"
    exit 0
fi

if [ ! -f "$PATCH_BUNDLE" ]; then
    echo "error: $PATCH_BUNDLE missing; pass a remote URL instead:" >&2
    echo "  scripts/restore-fork.sh https://github.com/<you>/picoem" >&2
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
EXPECTED_TREE=075bcfa41f8d242184af9d7b3e3a1a9e7bdd4789
if [ "$GOT_TREE" != "$EXPECTED_TREE" ]; then
    echo "error: patched tree $GOT_TREE != expected $EXPECTED_TREE" >&2
    echo "       the patch bundle does not apply cleanly to this upstream base" >&2
    exit 1
fi
echo "  tree matches the expected patched tree"

if [ "$GOT" != "$PIN" ]; then
    echo
    echo "note: Cargo.toml pins $PIN, which this rebuild cannot reproduce." >&2
    echo "      Re-pin with: sed -i \"s/rev = \\\"[0-9a-f]*\\\"/rev = \\\"$GOT\\\"/\" Cargo.toml" >&2
    echo "      then: cargo update -p rp2350-emu" >&2
fi

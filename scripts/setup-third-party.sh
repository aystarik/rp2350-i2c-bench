#!/usr/bin/env bash
# Fetch the third-party sources the firmware tests need and, optionally, build
# the images they load.
#
# Usage: scripts/setup-third-party.sh [--build]
#   --build  configure and build the bench firmware plus the two pico-examples
#            images used by tests/synthetic_boot.rs.
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
THIRD="$ROOT/third_party"

PICO_SDK_URL=https://github.com/raspberrypi/pico-sdk.git
PICO_SDK_REV=079c6f39023649b154152db30f1d781e884879bc
PICO_EXAMPLES_URL=https://github.com/raspberrypi/pico-examples.git
PICO_EXAMPLES_REV=0d62f75bafc2c8120d3276c3343d1a9195e909e9

need() {
    command -v "$1" >/dev/null 2>&1 || {
        echo "error: $1 not found" >&2
        exit 1
    }
}

clone_at() {
    local url=$1 dir=$2 rev=$3
    if [ ! -d "$dir/.git" ]; then
        git clone "$url" "$dir"
    fi
    git -C "$dir" fetch --tags origin
    git -C "$dir" checkout "$rev"
}

need git
clone_at "$PICO_SDK_URL" "$THIRD/pico-sdk" "$PICO_SDK_REV"
clone_at "$PICO_EXAMPLES_URL" "$THIRD/pico-examples" "$PICO_EXAMPLES_REV"

if [ ! -d "$THIRD/fork/.git" ]; then
    "$ROOT/scripts/restore-fork.sh"
fi

if [ "${1:-}" != "--build" ]; then
    echo "third-party sources ready; pass --build to build the firmware"
    exit 0
fi

need cmake
need ninja
need arm-none-eabi-gcc

build() {
    local src=$1 out=$2
    cmake -S "$src" -B "$out" -G Ninja \
        -DPICO_BOARD=pico2 \
        -DPICO_SDK_PATH="$THIRD/pico-sdk"
    ninja -C "$out"
}

build "$THIRD/i2c-build" "$THIRD/build-i2c"
build "$THIRD/i2c-bench-fw" "$THIRD/build-bench-fw"

cmake -S "$THIRD/pico-examples" -B "$THIRD/build-multicore" -G Ninja \
    -DPICO_BOARD=pico2 \
    -DPICO_SDK_PATH="$THIRD/pico-sdk"
ninja -C "$THIRD/build-multicore" hello_multicore hello_gpio_irq

echo "firmware built under $THIRD/build-*"

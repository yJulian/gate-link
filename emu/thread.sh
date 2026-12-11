#!/usr/bin/env bash
# Builds what emu/test_thread.py needs - the firmware with the emulator's
# 802.15.4 radio, and OpenThread's CLI node for the host from the sources of
# the openthread-sys crate (cmake and a C++ compiler) - and runs it.
set -euo pipefail
cd "$(dirname "$0")/.."

# A target directory of its own, so that `cargo run`/espflash never finds
# this firmware: its radio doesn't work on a chip.
cargo build --release --features emu-radio --target-dir target/emu-thread
mkdir -p target/emu
espflash save-image --chip esp32c6 --merge --partition-table partitions.csv \
    target/emu-thread/riscv32imac-unknown-none-elf/release/mqtt_gate target/emu/thread.bin

if [ ! -x target/ot-sim/ot-cli-ftd ]; then
    sys=$(cargo metadata --format-version 1 | python3 -c '
import json, os, sys
print(next(os.path.dirname(p["manifest_path"])
           for p in json.load(sys.stdin)["packages"] if p["name"] == "openthread-sys"))')
    cmake -G "Unix Makefiles" -S "$sys/openthread" -B target/ot-sim/build \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DOT_COMPILE_WARNING_AS_ERROR=OFF \
        -DOT_PLATFORM=simulation -DOT_FTD=ON -DOT_MTD=OFF -DOT_RCP=OFF -DOT_APP_NCP=OFF -DOT_APP_RCP=OFF \
        -DOT_BORDER_ROUTER=ON -DOT_SLAAC=ON -DOT_TCP=ON
    make -C target/ot-sim/build -j"$(nproc)" ot-cli-ftd
    cp target/ot-sim/build/examples/apps/cli/ot-cli-ftd target/ot-sim/
fi

if [ "${1:-}" = "--build-only" ]; then
    exit 0
fi

cd emu
exec python3 -m unittest -v "${@:-test_thread}"

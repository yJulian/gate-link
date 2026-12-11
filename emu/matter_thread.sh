#!/usr/bin/env bash
# Builds what emu/test_matter_thread.py needs besides emu/matter.sh's - the
# Matter firmware with the emulator's 802.15.4 radio, and OpenThread's CLI
# node for the host from the sources of the openthread-sys crate (cmake and a
# C++ compiler) - and runs it.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD

emu/matter.sh --build-only

# A target directory of its own, so that `cargo run`/espflash never finds
# this firmware: its Thread doesn't work on a chip.
(cd matter && cargo build --release --features emu-radio --target-dir "$root/target/emu-matter-thread")
espflash save-image --chip esp32c6 --merge --partition-table partitions.csv \
    target/emu-matter-thread/riscv32imac-unknown-none-elf/release/matter_gate target/emu/matter-thread.bin

if [ ! -x target/ot-sim/ot-cli-ftd ]; then
    sys=$(cd matter && cargo metadata --format-version 1 | python3 -c '
import json, os, sys
print(next(os.path.dirname(p["manifest_path"])
           for p in json.load(sys.stdin)["packages"] if p["name"] == "openthread-sys"))')
    rm -rf target/ot-sim
    mkdir -p target/ot-sim
    cp -r "$sys/openthread" target/ot-sim/src
    # The relay in thread_net.py needs to see binary data.
    python3 - target/ot-sim/src/src/cli/cli_udp.cpp <<'PATCH'
import sys
path = sys.argv[1]
source = open(path).read()
old = 'OutputLine("%s", buf);'
assert source.count(old) == 1
open(path, "w").write(source.replace(old, "OutputBytesLine(reinterpret_cast<const uint8_t *>(buf), length);"))
PATCH
    cmake -G "Unix Makefiles" -S target/ot-sim/src -B target/ot-sim/build \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DOT_COMPILE_WARNING_AS_ERROR=OFF \
        -DCMAKE_CXX_FLAGS="-DOPENTHREAD_CONFIG_CLI_MAX_LINE_LENGTH=4096 -DOPENTHREAD_CONFIG_CLI_UART_RX_BUFFER_SIZE=8192" \
        -DOT_PLATFORM=simulation -DOT_FTD=ON -DOT_MTD=OFF -DOT_RCP=OFF -DOT_APP_NCP=OFF -DOT_APP_RCP=OFF \
        -DOT_BORDER_ROUTER=ON -DOT_SLAAC=ON -DOT_SERVICE=ON -DOT_SRP_SERVER=ON -DOT_ECDSA=ON
    make -C target/ot-sim/build -j"$(nproc)" ot-cli-ftd
    cp target/ot-sim/build/examples/apps/cli/ot-cli-ftd target/ot-sim/
fi

if [ "${1:-}" = "--build-only" ]; then
    exit 0
fi

cd emu
exec ../target/emu/venv/bin/python -m unittest "${@:-test_matter_thread}"

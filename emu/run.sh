#!/usr/bin/env bash
# Build the firmware, turn it into a merged flash image and run the
# end-to-end tests against it in esp-emu (>= 1.3.0, for --cosim-tcp).
# Extra arguments go to unittest, e.g.:
#   emu/run.sh -v                 # everything (test_gate + test_network)
#   emu/run.sh test_gate.TestGate.test_push_button_opens
#   emu/run.sh --build-only       # just the image (emu/play.sh uses it)
set -euo pipefail
cd "$(dirname "$0")/.."

if ! command -v xtensa-esp32s3-elf-gcc >/dev/null && [ -f "$HOME/export-esp.sh" ]; then
    # shellcheck disable=SC1091
    . "$HOME/export-esp.sh"
fi

emu_version=$(esp-emu --version 2>/dev/null | awk '/^esp-emu/ {print $2}')
if [ -z "$emu_version" ] || [ "$(printf '%s\n' 1.3.0 "$emu_version" | sort -V | head -n1)" != 1.3.0 ]; then
    echo "need esp-emu >= 1.3.0 (found: ${emu_version:-none})" >&2
    exit 1
fi

cargo build --release
mkdir -p target/emu
espflash save-image --chip esp32s3 --merge --partition-table partitions.csv \
    target/xtensa-esp32s3-none-elf/release/mqtt_gate target/emu/flash.bin

if [ "${1:-}" = "--build-only" ]; then
    exit 0
fi

cd emu
exec python3 -m unittest "$@"   # no arguments: every test_*.py

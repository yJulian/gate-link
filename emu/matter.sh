#!/usr/bin/env bash
# Builds the Matter firmware, installs what emu/test_matter.py needs besides
# esp-emu - Bumble for Bluetooth (in a venv) and matter.js as the controller
# (node) - and runs it. Extra arguments go to unittest; --build-only stops
# before that.
set -euo pipefail
cd "$(dirname "$0")/.."

(cd matter && cargo build --release --features wifi)
mkdir -p target/emu
espflash save-image --chip esp32c6 --merge --partition-table partitions.csv \
    matter/target/riscv32imac-unknown-none-elf/release/matter_gate target/emu/matter.bin

venv=target/emu/venv
if ! "$venv/bin/python" -c "import bumble" 2>/dev/null; then
    python3 -m venv "$venv"
    "$venv/bin/pip" install --quiet bumble==0.0.236
fi
if [ emu/matter/package-lock.json -nt emu/matter/node_modules ]; then
    (cd emu/matter && npm ci --ignore-scripts --no-audit --no-fund)
    touch emu/matter/node_modules
fi

if [ "${1:-}" = "--build-only" ]; then
    exit 0
fi

cd emu
exec "../$venv/bin/python" -m unittest "${@:-test_matter}"

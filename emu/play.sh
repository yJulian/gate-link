#!/usr/bin/env bash
# Build the firmware image and run it in esp-emu in real time, with a web
# page to work the inputs by hand (emu/interactive.py). E.g.:
#   emu/play.sh                       # local control, provisioning mode
#   emu/play.sh --mqtt                # + mosquitto, ESP provisioned for it
#   emu/play.sh --mqtt --flash gate.bin   # keep the ESP's flash between runs
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/run.sh" --build-only
exec python3 "$here/interactive.py" "$@"

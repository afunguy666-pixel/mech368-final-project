#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
fqbn=arduino:mbed_nano:nano33ble
for sketch in firmware/robot firmware/remote firmware/revd/CarMain \
              firmware/revd/Remote firmware/pi_controller; do
  printf '== %s\n' "$sketch"
  arduino-cli compile --fqbn "$fqbn" --warnings all \
    --libraries libraries "$sketch"
done
# CarMain also builds for the perfboard (no J4 loop, x2 encoders).
printf '== %s (BOARD_PERFBOARD)\n' firmware/revd/CarMain
arduino-cli compile --fqbn "$fqbn" --warnings all \
  --build-property "compiler.cpp.extra_flags=-DBOARD=2" firmware/revd/CarMain

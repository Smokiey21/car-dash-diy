#!/usr/bin/env bash
# Builds the car knob firmware and puts it in firmware/release/, where the app's build.sh picks it up and bundles it for
# the in-app "Update knob" (Bluetooth). Bump FW_VER in src/main.cpp first.
# PIO = your PlatformIO command (default "pio"; e.g. PIO=~/.platformio/penv/bin/pio).
set -euo pipefail
cd "$(dirname "$0")/.."
PIO=${PIO:-pio}
$PIO run -e knob | tail -2
V=$(grep -o 'FW_VER\[4\] = {[0-9, ]*}' src/main.cpp | grep -o '[0-9][0-9, ]*' | tail -1 | tr -d ' ' | tr ',' '.')
mkdir -p release
cp .pio/build/knob/firmware.bin release/knob-fw.bin
printf '{"version":"%s"}\n' "$V" > release/knob-fw.json
grep -q TC-KNOB-FIRMWARE-V2 release/knob-fw.bin && echo "release: knob $V, $(stat -c %s release/knob-fw.bin) bytes, marker present"

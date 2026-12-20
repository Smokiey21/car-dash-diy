#!/bin/bash
# Build the native preview of the knob firmware and render every scene.  Usage: tools/preview/run.sh [prefix]
# Output: knob/screens/<prefix>-<scene>.png + <prefix>-sheet.png  (default prefix legibility-v303)
# Builds the car firmware's scenes AND the standalone (-DSOLO) build's ("solo-..."); runs the behaviour checks for both.
set -e
cd "$(dirname "$0")"
PREFIX=${1:-legibility-v303}
G=../../lib/GFX_Library_for_Arduino/src
B=build; mkdir -p $B
for f in Arduino_GFX.cpp Arduino_G.cpp canvas/Arduino_Canvas.cpp Arduino_DataBus.cpp; do
  o=$B/gfx_$(basename $f .cpp).o; [ -f $o ] || g++ -std=gnu++17 -O1 -w -c -Istubs -I$G $G/$f -o $o
done
rm -rf $B/ppm
for V in car solo; do
  D=; [ $V = solo ] && D=-DSOLO
  g++ -std=gnu++17 -O1 $D -Wall -Wno-unused-function -Wno-unused-variable -Wno-misleading-indentation -c -Istubs -I$G -I../../lib/tclink -I../../src preview.cpp -o $B/preview-$V.o
  g++ $B/preview-$V.o $B/gfx_*.o -o $B/preview-$V
  $B/preview-$V $B/ppm 2> $B/serial-$V.log || { cat $B/serial-$V.log; exit 1; }
  grep -v '^\[preview\]' $B/serial-$V.log | grep -i -E 'missing glyph' | sort | uniq -c || true
  g++ -std=gnu++17 -O1 $D -w -Istubs -I$G -I../../lib/tclink -I../../src behaviour_test.cpp $B/gfx_*.o -o $B/behaviour_test-$V
done
P=../../.pio/build/knob; $B/behaviour_test-car app:$P/firmware.bin full:$P/firmware.factory.bin full:$P/bootloader.bin
$B/behaviour_test-solo
python3 render.py $B/ppm ../../../screens "$PREFIX"

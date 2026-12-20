#!/usr/bin/env bash
# PC tests for the knob firmware's pure logic (no board, no PlatformIO). Run before every release.
set -euo pipefail
cd "$(dirname "$0")"
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
g++ -std=c++17 -Wall -Wextra -O1 -o "$OUT/ratio_guard_test" ratio_guard_test.cpp
"$OUT/ratio_guard_test"

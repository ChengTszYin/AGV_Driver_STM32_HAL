#!/usr/bin/env bash
# Host-side check of the wheel command group (no ST-Link needed).
#
# Compiles the REAL Core/Src/chassis.cpp against stub HAL/FreeRTOS headers,
# replaces the RTOS with a simulated microsecond clock and the UART writes with
# their real 868 us per frame, then measures:
#   1. how far apart the four wheel commands land in one group
#   2. whether a host frame arriving mid-group tears the group apart
#   3. how much speed each wheel integrates over a 500 ms mission
#      (any difference is the robot driving in an arc instead of straight)
#
# It also builds the version from git HEAD and runs the same test against it,
# so the numbers are an A/B, not a claim.  If HEAD already contains the fix the
# A/B compares the fix with itself - use a commit hash of the old code instead:
#   BASE=<hash> ./run.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$(cd "$HERE/../.." && pwd)"
BASE="${BASE:-HEAD}"
OUT="${OUT:-/tmp/motor_sync_test}"

rm -rf "$OUT"
mkdir -p "$OUT/stubs" "$OUT/base"

# the hand-written stubs, then the real headers (which shadow them by name)
cp "$HERE"/stubs/*.h "$OUT/stubs/"
cp "$FW/Core/Inc/chassis.hpp" "$FW/Core/Inc/ddsm_v2.hpp" "$OUT/stubs/"

git -C "$FW" show "$BASE":Core/Src/chassis.cpp > "$OUT/base/chassis.cpp"
git -C "$FW" show "$BASE":Core/Inc/chassis.hpp > "$OUT/base/chassis.hpp"

CXX="${CXX:-g++}"
FLAGS=(-std=gnu++14 -O0 -w)

"$CXX" "${FLAGS[@]}" -I"$OUT/stubs" "$HERE/test.cpp" \
       "$FW/Core/Src/chassis.cpp" -o "$OUT/fixed"
"$CXX" "${FLAGS[@]}" -DOLD_FW -I"$OUT/base" -I"$OUT/stubs" "$HERE/test.cpp" \
       "$OUT/base/chassis.cpp" -o "$OUT/base_run"

echo "### base ($BASE, pre-fix command path)"
"$OUT/base_run" || true
echo
echo "### working tree (current firmware)"
"$OUT/fixed"

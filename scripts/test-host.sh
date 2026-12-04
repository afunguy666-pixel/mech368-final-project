#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic \
  -I libraries/Mech368Safety/src tests/motion_safety_test.cpp \
  -o "$build_dir/motion_safety_test"
"$build_dir/motion_safety_test"
printf '%s\n' 'Host motion safety tests passed.'

# RevD left-outer line-sensor bench (2026-12-03): replay both CSVs through line.cpp.
for dark in 0 1; do
  "${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror \
    -DLINE_IS_DARK="$dark" -I tests/arduino_shim \
    tests/line_direction_replay_test.cpp firmware/revd/CarMain/line.cpp \
    -o "$build_dir/line_replay_$dark"
  "$build_dir/line_replay_$dark" tests/data/line-bench-20261203
done

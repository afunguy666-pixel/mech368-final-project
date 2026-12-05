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
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic \
  -I firmware/revd/CarMain tests/j4_speed_loop_test.cpp \
  -o "$build_dir/j4_speed_loop_test"
"$build_dir/j4_speed_loop_test"
printf '%s\n' 'Host J4 speed loop tests passed.'
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic \
  -I firmware/revd/Remote tests/tilt_drive_test.cpp \
  -o "$build_dir/tilt_drive_test"
"$build_dir/tilt_drive_test"
printf '%s\n' 'Host RevD tilt drive tests passed.'
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic \
  -I firmware/revd/RevD_IR_5s tests/revd_line_test.cpp -o "$build_dir/revd_line_test"
"$build_dir/revd_line_test"
printf '%s\n' 'RevD four-sensor trigger tests passed.'
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic \
  -I firmware/revd/RevD_IR_Calibration tests/revd_ir_calibration_test.cpp -o "$build_dir/revd_ir_calibration_test"
"$build_dir/revd_ir_calibration_test"
printf '%s\n' 'RevD IR calibration range tests passed.'
python3 tests/check_revd_ir_table.py

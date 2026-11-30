#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Builds and runs the firmware host tests with g++ and sanitizers: posture state machine, leg
# kinematics, the crawl gait, and the model on the Pi (URDF) against the firmware kinematics.
# The last one needs the xacro Python module (it comes with ROS 2, or: pip install xacro).
# Usage, from anywhere: firmware/test_host/run_tests.sh
set -eu
root="$(cd "$(dirname "$0")/../.." && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
build() {
  "${CXX:-g++}" -std=c++17 -O1 -g -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion \
    -Wshadow -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
    -I"$root/common/include" -I"$root/firmware/src" "$@"
}
build "$root/firmware/src/posture.cpp" "$root/firmware/test_host/test_posture.cpp" \
  -o "$out/test_posture"
build "$root/firmware/src/kinematics.cpp" "$root/firmware/test_host/test_kinematics.cpp" \
  -o "$out/test_kinematics"
build "$root/firmware/src/gait.cpp" "$root/firmware/src/kinematics.cpp" \
  "$root/firmware/test_host/test_gait.cpp" -o "$out/test_gait"
build "$root/firmware/src/gait.cpp" "$root/firmware/src/kinematics.cpp" \
  "$root/firmware/test_host/twin_poses.cpp" -o "$out/twin_poses"
"$out/test_posture"
"$out/test_kinematics"
"$out/test_gait"
"$out/twin_poses" | "${PYTHON:-python3}" "$root/firmware/test_host/check_twin.py"

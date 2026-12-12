#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SDK=/opt/unitree_robotics/unitree_sdk2
mkdir -p "$ROOT/build"
g++ -std=c++14 -O2 "$ROOT/native/right_arm_visual_calibration_vision05.cpp" \
 -I"$SDK/include" -I"$SDK/thirdparty/include" -I"$SDK/thirdparty/include/ddscxx" \
 -L"$SDK/lib/aarch64" -L"$SDK/thirdparty/lib/aarch64" \
 -Wl,-rpath,"$SDK/thirdparty/lib/aarch64" -lunitree_sdk2 -lddscxx -lddsc -lpthread \
 -o "$ROOT/build/right_arm_visual_calibration_vision05"
"$ROOT/build/right_arm_visual_calibration_vision05" --check

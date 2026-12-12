#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$ROOT/build"
g++ -std=c++11 -O2 "$ROOT/native/capture_rgbd.cpp" -I/usr/local/include -L/usr/local/lib \
  -Wl,-rpath,/usr/local/lib -lrealsense2 -pthread -o "$ROOT/build/capture_rgbd"
g++ -std=c++11 -O2 "$ROOT/native/stream_rgbd.cpp" -I/usr/local/include -L/usr/local/lib \
  -Wl,-rpath,/usr/local/lib -lrealsense2 -pthread -o "$ROOT/build/stream_rgbd"
echo '相机采集程序已编译；尚未启动相机或机器人控制。'

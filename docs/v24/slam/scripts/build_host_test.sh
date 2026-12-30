#!/bin/bash
set -e
cd "$(dirname "$0")/../../../.."
OUT=xunjing/android/build-logs/v24-slam/bin
mkdir -p "$OUT"
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Ixunjing/android/app/src/main/cpp/mono_vo/include $(pkg-config --cflags opencv4) docs/v24/slam/scripts/map_loop_host_test.cpp $(pkg-config --libs opencv4) -o "$OUT/map_loop_host_test" 2> xunjing/android/build-logs/v24-slam/host-test-build.log
echo BUILD_OK
ls -l "$OUT/map_loop_host_test"

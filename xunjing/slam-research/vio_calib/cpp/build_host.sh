#!/usr/bin/env bash
# Host build of xunjing_dyn_calib_cpp (Linux/WSL; g++ + Eigen3). Run from anywhere.
set -euo pipefail
ROOT="/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/cpp"
cd "$ROOT"
cmake -S . -B build_host -DCMAKE_BUILD_TYPE=Release -DDYN_CALIB_BUILD_CLI=ON -DDYN_CALIB_BUILD_JNI=OFF 2>&1 | tail -8
cmake --build build_host -j2 2>&1 | tee "$ROOT/build_host/build.log" | tail -40
ls -la build_host/dyn_calib_cli build_host/libdyn_calib_core.a 2>/dev/null || true

#!/usr/bin/env bash
# Host-side unit test of the pure C++17 nativeInfo layer (v0.3.0; no Android/JNI needed).
# Run from WSL/Linux:  bash scripts/host-native-test.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CPP="$ROOT/app/src/main/cpp"
BUILD="${TMPDIR:-/tmp}/xunjing-host-native-test"
mkdir -p "$BUILD"

echo "== host nativeInfo test =="
echo "root=$ROOT"
g++ --version | head -1

g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
  -ffunction-sections -fdata-sections \
  -DXUNJING_VERSION='"0.3.0"' -DXUNJING_ENGINE_VERSION='"0.1.0"' -DXUNJING_OPENCV_VERSION='"4.10.0"' -DXUNJING_BUILD_TYPE='"host-test"' \
  -I"$CPP/include" \
  "$CPP/tests/host_native_info_test.cpp" "$CPP/src/native_info.cpp" \
  -Wl,--gc-sections \
  -o "$BUILD/host_native_info_test"

"$BUILD/host_native_info_test"

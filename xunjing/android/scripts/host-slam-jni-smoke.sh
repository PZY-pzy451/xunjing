#!/usr/bin/env bash
# v0.2.0 real-JVM host smoke: Java -> JNI -> real stereo-inertial-iekf engine.
#
# Usage: bash scripts/host-slam-jni-smoke.sh <linux-jdk-dir> [output-json-path]
#   e.g. bash scripts/host-slam-jni-smoke.sh /tmp/xunjing-linux-jdk \
#           /mnt/d/视觉仓储/xunjing/android/build-logs/slam-0.2.0/host-selftest-result.json
#
# Builds the SAME NativeBridge.java + native bridge sources + copied engine
# sources for host x86_64 Linux (g++ 9.4, Eigen from third_party/eigen, no
# OpenCV), then executes runSyntheticSlamSelfTest() through a real JVM.
# This is a host x86_64 test harness — NOT the arm64 APK and NOT an Android run.
set -euo pipefail

JDK="${1:?usage: host-slam-jni-smoke.sh <linux-jdk-dir> [output-json-path]}"
OUT_JSON="${2:-}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CPP="$ROOT/app/src/main/cpp"
SLAM="$CPP/third_party/slam"
EIGEN="$CPP/third_party/eigen"
BUILD="${TMPDIR:-/tmp}/xunjing-host-slam-jni"

[ -x "$JDK/bin/java" ] || { echo "ERROR: $JDK/bin/java not executable" >&2; exit 2; }
[ -f "$JDK/include/jni.h" ] || { echo "ERROR: $JDK/include/jni.h missing" >&2; exit 2; }
[ -f "$SLAM/src/fusion/engine.cpp" ] || { echo "ERROR: copied SLAM engine missing: $SLAM" >&2; exit 2; }
[ -f "$EIGEN/Eigen/Core" ] || { echo "ERROR: vendored Eigen missing: $EIGEN" >&2; exit 2; }

rm -rf "$BUILD"
mkdir -p "$BUILD/classes" "$BUILD/native" "$BUILD/obj"

echo "== host SLAM JNI smoke (x86_64 Linux harness, NOT the arm64 APK) =="
echo "root=$ROOT"
echo "jdk=$JDK"
g++ --version | head -1
"$JDK/bin/java" -version 2>&1 | head -2

echo "-- compile engine (g++ -O2, vendored Eigen 3.3.7, OpenCV excluded) --"
g++ -std=c++17 -O2 -fPIC -fvisibility=hidden -ffunction-sections -fdata-sections \
  -I"$SLAM/include" -isystem "$EIGEN" \
  -c "$SLAM/src/fusion/engine.cpp" -o "$BUILD/obj/engine.o"
g++ -std=c++17 -O2 -fPIC -fvisibility=hidden -ffunction-sections -fdata-sections \
  -I"$SLAM/include" -isystem "$EIGEN" \
  -c "$SLAM/src/vision/sgbm_stereo.cpp" -o "$BUILD/obj/sgbm_stereo.o"

echo "-- compile JNI bridge + metadata (own sources, -Werror) --"
for src in native_info.cpp jni_bridge.cpp slam_bridge.cpp; do
  g++ -std=c++17 -O2 -fPIC -fvisibility=hidden -ffunction-sections -fdata-sections \
    -Wall -Wextra -Wpedantic -Werror \
    -DXUNJING_VERSION='"0.2.0"' -DXUNJING_BUILD_TYPE='"host-jni"' -DXUNJING_ENGINE_VERSION='"0.1.0"' \
    -I"$CPP/include" -I"$SLAM/include" -isystem "$EIGEN" \
    -I"$JDK/include" -I"$JDK/include/linux" \
    -c "$CPP/src/$src" -o "$BUILD/obj/${src%.cpp}.o"
done

echo "-- link host JNI shared library --"
g++ -shared -Wl,--gc-sections -Wl,-soname,libxunjing_slam.so \
  "$BUILD/obj/native_info.o" "$BUILD/obj/jni_bridge.o" "$BUILD/obj/slam_bridge.o" \
  "$BUILD/obj/engine.o" "$BUILD/obj/sgbm_stereo.o" \
  -o "$BUILD/native/libxunjing_slam.so"
ls -l "$BUILD/native/libxunjing_slam.so"
echo "-- exported dynamic symbols (expected: 5 Java_* JNI methods only) --"
nm -D --defined-only "$BUILD/native/libxunjing_slam.so" | grep -E 'Java_com_xunjing_slam_NativeBridge_' || true

echo "-- compile Java (NativeBridge + HostSlamJniSmoke) --"
"$JDK/bin/javac" -encoding UTF-8 -d "$BUILD/classes" \
  "$ROOT/app/src/main/java/com/xunjing/slam/NativeBridge.java" \
  "$ROOT/tests/host-jni/HostSlamJniSmoke.java"

echo "-- run real JVM -> JNI -> engine self-test --"
if [ -n "$OUT_JSON" ]; then
  "$JDK/bin/java" -Xmx512m -Djava.library.path="$BUILD/native" -cp "$BUILD/classes" \
    com.xunjing.slam.HostSlamJniSmoke "$OUT_JSON"
else
  "$JDK/bin/java" -Xmx512m -Djava.library.path="$BUILD/native" -cp "$BUILD/classes" \
    com.xunjing.slam.HostSlamJniSmoke
fi

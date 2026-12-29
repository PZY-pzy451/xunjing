#!/usr/bin/env bash
# Real-JVM smoke test of Java -> JNI -> C++17 on the Linux host.
#
# Usage: bash scripts/host-jni-smoke.sh <linux-jdk-dir>
#   e.g. bash scripts/host-jni-smoke.sh /tmp/xunjing-linux-jdk
#
# This builds the SAME NativeBridge.java + jni_bridge.cpp for host-x86_64 Linux
# and executes nativeInfo() through a real JVM. It is a host test harness only:
# the shipped APK contains the NDK-built arm64-v8a libxunjing_slam.so, which
# cannot execute on the x86_64 workstation.
set -euo pipefail

JDK="${1:?usage: host-jni-smoke.sh <linux-jdk-dir>}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CPP="$ROOT/app/src/main/cpp"
BUILD="${TMPDIR:-/tmp}/xunjing-host-jni"

[ -x "$JDK/bin/java" ] || { echo "ERROR: $JDK/bin/java not executable" >&2; exit 2; }
[ -f "$JDK/include/jni.h" ] || { echo "ERROR: $JDK/include/jni.h missing" >&2; exit 2; }

rm -rf "$BUILD"
mkdir -p "$BUILD/classes" "$BUILD/native"

echo "== host JNI smoke (x86_64 Linux harness, NOT the arm64 APK) =="
echo "jdk=$JDK"
g++ --version | head -1
"$JDK/bin/java" -version 2>&1 | head -2

g++ -std=c++17 -O2 -fPIC -shared -Wall -Wextra -Wpedantic -Werror \
  -fvisibility=hidden -fno-exceptions -fno-rtti \
  -ffunction-sections -fdata-sections \
  -DXUNJING_VERSION='"0.1.0"' -DXUNJING_BUILD_TYPE='"host-jni"' \
  -I"$CPP/include" -I"$JDK/include" -I"$JDK/include/linux" \
  "$CPP/src/native_info.cpp" "$CPP/src/jni_bridge.cpp" \
  -Wl,--gc-sections -Wl,--exclude-libs,ALL -Wl,-soname,libxunjing_slam.so \
  -o "$BUILD/native/libxunjing_slam.so"

echo "built host JNI library:"
ls -l "$BUILD/native/libxunjing_slam.so"

"$JDK/bin/javac" -encoding UTF-8 -d "$BUILD/classes" \
  "$ROOT/app/src/main/java/com/xunjing/slam/NativeBridge.java" \
  "$ROOT/tests/host-jni/HostJniSmoke.java"

"$JDK/bin/java" -Djava.library.path="$BUILD/native" -cp "$BUILD/classes" \
  com.xunjing.slam.HostJniSmoke

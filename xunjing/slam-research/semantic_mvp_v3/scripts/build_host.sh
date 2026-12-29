#!/bin/bash
# Build the host C++17/OpenCV DNN detector CLI + self-tests.
#
# Requires OpenCV 4.10 (the YOLOv8 ONNX export cannot be parsed by Ubuntu 20.04's
# stock OpenCV 4.2). Build a minimal OpenCV 4.10 first with:
#   bash scripts/build_opencv410_wsl.sh        (installs to /opt/opencv-4.10.0)
# Then:
#   bash scripts/build_host.sh
#
# Override OPENCV_PREFIX to use another OpenCV >= 4.8 installation.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PREFIX="${OPENCV_PREFIX:-/opt/opencv-4.10.0}"
INC="$PREFIX/include/opencv4"
LIB="$PREFIX/lib"
CXX="${CXX:-g++}"

if [ ! -f "$INC/opencv2/dnn.hpp" ]; then
  echo "OpenCV >= 4.8 dev files not found at $PREFIX (expected $INC/opencv2/dnn.hpp)." >&2
  echo "Run 'bash scripts/build_opencv410_wsl.sh' first, or set OPENCV_PREFIX." >&2
  exit 1
fi

mkdir -p "$ROOT/build"
CXXFLAGS=(-std=c++17 -O2 -Wall -Wextra -Wpedantic -pthread -I"$ROOT/include" -I"$INC")
LDFLAGS=(-L"$LIB" -Wl,-rpath,"$LIB" -lopencv_dnn -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -pthread)

echo "[build] compiling build/yolo_cli ..."
"$CXX" "${CXXFLAGS[@]}" "$ROOT/src/yolo_detector.cpp" "$ROOT/tools/yolo_cli.cpp" "${LDFLAGS[@]}" -o "$ROOT/build/yolo_cli"
echo "[build] compiling build/test_yolo ..."
"$CXX" "${CXXFLAGS[@]}" "$ROOT/src/yolo_detector.cpp" "$ROOT/tests/test_yolo.cpp" "${LDFLAGS[@]}" -o "$ROOT/build/test_yolo"
echo "[build] OK: $ROOT/build/yolo_cli $ROOT/build/test_yolo"
ldd "$ROOT/build/yolo_cli" | grep opencv | head -5 || true

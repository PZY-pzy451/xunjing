#!/bin/bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PREFIX="${OPENCV_PREFIX:-/opt/opencv-4.10.0}"
mkdir -p "$ROOT/build"
g++ -std=c++17 -O2 -Wall -Wextra -pthread -I"$PREFIX/include/opencv4" \
  "$ROOT/src/yolo_det_onnx_cli.cpp" -L"$PREFIX/lib" -Wl,-rpath,"$PREFIX/lib" \
  -lopencv_dnn -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -pthread \
  -o "$ROOT/build/yolo_det_onnx_cli"
echo "built $ROOT/build/yolo_det_onnx_cli"
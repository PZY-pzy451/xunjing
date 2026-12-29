#!/usr/bin/env bash
# Build dense_ondevice host CLI (WSL, g++ 9.4 + OpenCV 4.10 at /opt/opencv-4.10.0)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p build
OUT="${1:-/tmp/dense_ondevice_cli}"
g++ -std=c++17 -O2 -Wall -Wextra \
  -I/opt/opencv-4.10.0/include/opencv4 -Isrc \
  src/dense_ondevice.cpp \
  -L/opt/opencv-4.10.0/lib -Wl,-rpath,/opt/opencv-4.10.0/lib \
  -lopencv_dnn -lopencv_imgcodecs -lopencv_imgproc -lopencv_core \
  -o "$OUT" 2> build/host_compile.log
"$OUT" --version
echo "built: $OUT"

#!/bin/bash
set -e
cd "$(dirname "$0")"
ROOT=../../../..
CPP="$ROOT/xunjing/android/app/src/main/cpp"
OUT=../host
mkdir -p "$OUT"
g++ -std=c++17 -O2 -DNDEBUG "$CPP/semantic_seg_core.cpp" host_seg_cli.cpp \
  -I"$CPP" -I/opt/opencv-4.10.0/include/opencv4 \
  -L/opt/opencv-4.10.0-build/lib -Wl,-rpath,/opt/opencv-4.10.0-build/lib \
  -lopencv_dnn -lopencv_imgcodecs -lopencv_imgproc -lopencv_core \
  -o "$OUT/host_seg_cli" > ../host/build.log 2>&1
echo BUILT
EOF

#!/bin/bash
# Build a minimal OpenCV 4.10.0 (core, imgproc, imgcodecs, dnn) in WSL for host benchmarking.
# OpenCV 4.2 (Ubuntu 20.04 default) cannot parse current Ultralytics YOLOv8 ONNX exports.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CACHE="$SCRIPT_DIR/../.cache"
SRC_DIR=/opt/opencv-4.10.0-src
BUILD_DIR=/opt/opencv-4.10.0-build
INSTALL_DIR=/opt/opencv-4.10.0
JOBS="${JOBS:-2}"
if [ ! -f "$SRC_DIR/CMakeLists.txt" ]; then
  rm -rf "$SRC_DIR"
  mkdir -p "$SRC_DIR"
  python3 -c 'import sys,zipfile; z=zipfile.ZipFile(sys.argv[1]); z.extractall(sys.argv[2]); print("extracted", len(z.namelist()), "entries")' "$CACHE/opencv-4.10.0-src.zip" "$SRC_DIR"
fi
# the zip contains a top-level opencv-4.10.0 directory
if [ -f "$SRC_DIR/CMakeLists.txt" ]; then SRC_ROOT="$SRC_DIR"; else SRC_ROOT="$SRC_DIR/opencv-4.10.0"; fi
echo "SRC_ROOT=$SRC_ROOT"
test -f "$SRC_ROOT/CMakeLists.txt"
rm -rf "$BUILD_DIR"
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
cmake "$SRC_ROOT" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$INSTALL_DIR" \
  -DBUILD_LIST=core,imgproc,imgcodecs,dnn \
  -DBUILD_SHARED_LIBS=ON \
  -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
  -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_java=OFF -DBUILD_opencv_java_bindings_generator=OFF \
  -DWITH_OPENCL=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENBLAS=OFF -DWITH_LAPACK=OFF -DWITH_EIGEN=OFF \
  -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_V4L=OFF -DWITH_1394=OFF \
  -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_JASPER=OFF -DWITH_OPENJPEG=OFF -DWITH_ADE=OFF \
  -DWITH_OPENMP=OFF -DOPENCV_ENABLE_ALLOCATOR_STATS=OFF \
  -DCV_TRACE=OFF -DENABLE_PRECOMPILED_HEADERS=OFF \
  > cmake_configure.log 2>&1
echo "cmake configured"
make -j"$JOBS" > build.log 2>&1
echo "make done"
make install > install.log 2>&1
echo "install done"
ls "$INSTALL_DIR/lib" | head
echo "BUILD_OK"
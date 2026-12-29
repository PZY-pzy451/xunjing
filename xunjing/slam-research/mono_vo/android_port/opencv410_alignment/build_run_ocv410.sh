#!/usr/bin/env bash
# task-76: build minimal loop-closure runner against OpenCV 4.10 (WSL /opt/opencv-4.10.0-src) and run host600 demo.
# NOTE: /opt/opencv-4.10.0-build only had core,imgproc,imgcodecs,dnn (no calib3d/features2d/flann), so this
# configures a private minimal 4.10 build in /tmp (does NOT modify /opt build, system 4.2, source, old results, Android).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PORT="$(cd "$HERE/.." && pwd)"
OCV_SRC=/opt/opencv-4.10.0-src/opencv-4.10.0
OCV_BUILD=/tmp/ocv410_align_build
OCV_INSTALL=/tmp/ocv410_align_install
mkdir -p "$HERE/ocv410_run_output" "$HERE/lib410"
if [ ! -f "$OCV_INSTALL/lib/libopencv_calib3d.so" ]; then
  cmake -S "$OCV_SRC" -B "$OCV_BUILD" -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_LIST=core,imgproc,flann,features2d,calib3d \
    -DCMAKE_INSTALL_PREFIX="$OCV_INSTALL" \
    -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
    -DBUILD_opencv_python3=OFF -DBUILD_opencv_java=OFF -DBUILD_opencv_js=OFF \
    -DWITH_OPENCL=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_CUDA=OFF \
    -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_JPEG=OFF -DWITH_PNG=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF \
    -DWITH_OPENMP=OFF -DBUILD_SHARED_LIBS=ON > /tmp/ocv410_align_configure.log 2>&1
  cmake --build "$OCV_BUILD" --target opencv_calib3d -j2 > /tmp/ocv410_align_build.log 2>&1
  cmake --install "$OCV_BUILD" > /tmp/ocv410_align_install.log 2>&1
fi
# Copy runtime libs next to binary so binary is self-contained for handoff (rpath=$ORIGIN/lib410).
cp -a "$OCV_INSTALL"/lib/libopencv_*.so* "$HERE/lib410/" 2>/dev/null || true
g++ -O2 -std=c++17 -I "$PORT/cpp/include" -I /usr/include/eigen3 -I "$OCV_INSTALL/include/opencv4" \
  "$PORT/host_demo/run_loop_closure_demo.cpp" "$PORT/cpp/src/mono_vo_loop_closure.cpp" \
  -L"$HERE/lib410" -Wl,-rpath,'$ORIGIN/lib410' \
  -lopencv_calib3d -lopencv_features2d -lopencv_flann -lopencv_imgproc -lopencv_core \
  -o "$HERE/loop_closure_demo_ocv410" > "$HERE/build_ocv410.log" 2>&1
# Record linkage / versions
ldd "$HERE/loop_closure_demo_ocv410" > "$HERE/ldd_ocv410.txt"
"$HERE/loop_closure_demo_ocv410" 2>&1 | head -2 > "$HERE/version_probe.txt" || true
# Run on the same host600 demo four-piece set (outputs in ocv410_run_output)
"$HERE/loop_closure_demo_ocv410" "$PORT/demo_euroc600" "$HERE/ocv410_run_output" > "$HERE/run_ocv410.log" 2>&1
sha256sum "$HERE/ocv410_run_output/trajectory_tum.txt" "$HERE/ocv410_run_output/loopclosure_cpp.json" > "$HERE/ocv410_sha256.txt"
python3 "$HERE/compare_loops.py" > "$HERE/loop_set_comparison_stdout.txt"

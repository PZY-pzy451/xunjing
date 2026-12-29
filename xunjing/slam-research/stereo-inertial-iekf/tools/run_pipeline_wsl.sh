#!/usr/bin/env bash
# One-shot build + test + synthetic replay for the Xunjing stereo-inertial
# research pipeline prototype, intended for WSL:
#
#   wsl -d Codex-Calib-Noetic-20261109 -e bash \
#       "/mnt/d/视觉仓储/xunjing/slam-research/stereo-inertial-iekf/tools/run_pipeline_wsl.sh"
#
# Toolchain verified: Ubuntu 20.04, g++ 9.4.0, CMake 3.16.3, Eigen 3.3.7,
# OpenCV 4.2.0.  The default WSL distro on this machine is docker-desktop (no
# bash), so the distro must be selected explicitly.
#
# Steps:
#   1. copy CMakeLists.pipeline.txt to build/pipeline_build/_cmake_src (CMake
#      3.16 cannot select an alternate CMakeLists file name directly) and
#      configure with -DXUNJING_PROJECT_ROOT=<project root>;
#   2. build with -j1 (the WSL VM has limited RAM);
#   3. run test_pipeline -> build/pipeline_tests.log (exit non-zero stops here);
#   4. run replay_synthetic -> synthetic_traj.csv / synthetic_metrics.json /
#      synthetic_report.md (+ self-seeded ablation CSV).
set -euo pipefail

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$SRC/build/pipeline_build"
CMAKE_SRC="$BUILD/_cmake_src"
OUT="$SRC/build"

mkdir -p "$CMAKE_SRC" "$OUT"
cp "$SRC/CMakeLists.pipeline.txt" "$CMAKE_SRC/CMakeLists.txt"

# Remove stale outputs so a failed run cannot leave a previous report looking current.
rm -f "$OUT/pipeline_tests.log" "$OUT/synthetic_report.md" "$OUT/synthetic_metrics.json" \
      "$OUT/synthetic_traj.csv" "$OUT/synthetic_traj_self_seeded.csv"

cmake -S "$CMAKE_SRC" -B "$BUILD" \
      -DXUNJING_PROJECT_ROOT="$SRC" \
      -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" -j1

echo "== running test_pipeline -> build/pipeline_tests.log =="
if ! "$BUILD/test_pipeline" > "$OUT/pipeline_tests.log" 2>&1; then
  cat "$OUT/pipeline_tests.log"
  echo "ERROR: test_pipeline FAILED (see build/pipeline_tests.log); replay/report not generated." >&2
  exit 1
fi
cat "$OUT/pipeline_tests.log"

echo "== running replay_synthetic -> build/synthetic_{traj.csv,metrics.json,report.md} =="
"$BUILD/replay_synthetic" --out "$OUT" --test-log "$OUT/pipeline_tests.log"

echo "== done =="
ls -l "$OUT/pipeline_tests.log" "$OUT/synthetic_report.md" "$OUT/synthetic_metrics.json" \
      "$OUT/synthetic_traj.csv"

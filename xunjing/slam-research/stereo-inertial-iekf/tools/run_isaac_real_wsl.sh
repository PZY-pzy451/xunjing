#!/usr/bin/env bash
# Build + run the REAL-image Isaac P0 pipeline:
#   Isaac P0 RGB pairs (640x480, 100 frames) -> cv::StereoSGBM -> DepthFrontend
#   -> point-to-plane IESKF on ikd-Tree with real 200 Hz PhysX IMU.
#
# This script ONLY (re)builds the `replay_isaac_real` target and writes
# build/isaac_real_* files.  It does NOT rerun tools/run_pipeline_wsl.sh and does
# not delete or modify the frozen synthetic results (synthetic_* / pipeline_tests.log).
#
# Usage:
#   wsl -d Codex-Calib-Noetic-20261109 -e bash \
#       "/mnt/d/视觉仓储/xunjing/slam-research/stereo-inertial-iekf/tools/run_isaac_real_wsl.sh"
#   optional extra flags are forwarded to replay_isaac_real, e.g. --variants primary
set -euo pipefail

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$SRC/build/pipeline_build"
OUT="$SRC/build"
DATASET="$SRC/../isaac_sim/out/warehouse_smoke_01"
CMAKE_SRC="$BUILD/_cmake_src"

if [ ! -f "$DATASET/calib.json" ]; then
  echo "ERROR: Isaac P0 dataset not found at $DATASET" >&2
  exit 1
fi
mkdir -p "$CMAKE_SRC" "$OUT"
cp "$SRC/CMakeLists.pipeline.txt" "$CMAKE_SRC/CMakeLists.txt"

echo "== configure + build replay_isaac_real (build log: build/isaac_real_build.log) =="
if ! { cmake -S "$CMAKE_SRC" -B "$BUILD" -DXUNJING_PROJECT_ROOT="$SRC" -DCMAKE_BUILD_TYPE=Release \
         && cmake --build "$BUILD" --target replay_isaac_real -j1; } > "$OUT/isaac_real_build.log" 2>&1; then
  tail -n 60 "$OUT/isaac_real_build.log" >&2
  echo "ERROR: build failed (see build/isaac_real_build.log)" >&2
  exit 1
fi
tail -n 5 "$OUT/isaac_real_build.log"

echo "== run replay_isaac_real -> build/isaac_real_* (log: build/isaac_real_log.txt) =="
if ! "$BUILD/replay_isaac_real" --dataset "$DATASET" --out "$OUT" "$@" > "$OUT/isaac_real_log.txt" 2>&1; then
  cat "$OUT/isaac_real_log.txt" >&2
  echo "ERROR: replay_isaac_real failed (see build/isaac_real_log.txt)" >&2
  exit 1
fi
tail -n 30 "$OUT/isaac_real_log.txt"
echo "== done =="
ls -l "$OUT/isaac_real_report.md" "$OUT/isaac_real_metrics.json" "$OUT/isaac_real_traj.csv" \
      "$OUT/isaac_real_perframe.csv" "$OUT/isaac_real_log.txt" 2>/dev/null || true

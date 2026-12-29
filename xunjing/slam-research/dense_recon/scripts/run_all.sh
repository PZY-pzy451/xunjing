#!/usr/bin/env bash
# Reproduce task-26 host dense reconstruction (WSL, g++ 9.4, OpenCV 4.2 C++).
#
#   bash scripts/run_all.sh
#
# Steps: build C++ engine -> synthetic TSDF+MC selftest -> prepare undistorted
# keyframes + aligned depth + ROI from task-25 dense_depth -> TSDF fusion +
# Marching Cubes -> finalise PLY/OBJ/xmesh/meta/previews -> benchmark.json.
#
# Optional env overrides:
#   DENSE_DEPTH_OUT (task-25 out root), DEPTH_DIR (explicit depth dir),
#   FRAME_STEP (default 2), MAX_DIM (default 160), MIN_WEIGHT (3),
#   TRUNC_VOXELS (4), DEPTH_MAX (default 40), EXTRA_PREPARE_ARGS.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
BUILD="${XUNJING_DENSE_BUILD:-/tmp/xunjing_dense_recon}"
mkdir -p "$BUILD" build out out/preview work

echo "[run_all] 1/6 build dense_recon engine"
g++ -std=c++17 -O2 -Wall -Wextra -I/usr/include/opencv4 src/dense_recon.cpp \
  $(pkg-config --libs opencv4) -o "$BUILD/dense_recon" 2> build/compile.log
tail -n 2 build/compile.log || true

echo "[run_all] 2/6 synthetic TSDF + Marching Cubes selftest"
rm -rf out_selftest
"$BUILD/dense_recon" --selftest --out out_selftest | tee build/dense_selftest.log

echo "[run_all] 3/6 prepare keyframes / aligned depth / ROI (task-25 dense_depth)"
PREP_ARGS=(--out work --frame-step "${FRAME_STEP:-2}" --depth-max "${DEPTH_MAX:-40}")
if [ -n "${DENSE_DEPTH_OUT:-}" ]; then PREP_ARGS+=(--dense-depth-out "$DENSE_DEPTH_OUT"); fi
if [ -n "${DEPTH_DIR:-}" ]; then PREP_ARGS+=(--depth-dir "$DEPTH_DIR"); fi
if [ -n "${FRAME_STEP:-}" ]; then PREP_ARGS+=(--frame-step "$FRAME_STEP"); fi
# shellcheck disable=SC2206
if [ -n "${EXTRA_PREPARE_ARGS:-}" ]; then PREP_ARGS+=($EXTRA_PREPARE_ARGS); fi
python3 scripts/prepare_inputs.py "${PREP_ARGS[@]}" | tee build/prepare.log

echo "[run_all] 4/6 TSDF fusion + Marching Cubes + exports + previews"
"$BUILD/dense_recon" --scene work/scene.txt --out out \
  --max-dim "${MAX_DIM:-160}" --min-weight "${MIN_WEIGHT:-3}" \
  --trunc-voxels "${TRUNC_VOXELS:-4}" --depth-max "${DEPTH_MAX:-40}" \
  --name "EuRoC MH01 dense TSDF reconstruction (v4 host)" \
  --source "EuRoC MH01 120-frame replay + v3.1 mono VO poses (map_20261228_102517)" \
  --depth-source "task-25 dense_depth raw monocular depth, per-frame RANSAC aligned to VO map points (see depth_alignment.json)" \
  --license "Research prototype; EuRoC data per its license; depth model licenses per task-25 dense_depth" \
  --note "VO relative units; grayscale EuRoC; monocular depth not GT; TSDF+MC host reconstruction, not on-device" \
  | tee build/recon.log

echo "[run_all] 5/6 finalise metadata / verify PLY+XMSH / contact sheet"
python3 scripts/finalize_outputs.py --out out | tee build/finalize.log

echo "[run_all] 6/6 benchmark.json"
python3 scripts/make_benchmark.py | tee build/benchmark.log
echo "[run_all] done -> out/, out_selftest/, benchmark.json, build/"

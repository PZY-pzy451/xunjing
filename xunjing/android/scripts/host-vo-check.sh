#!/usr/bin/env bash
# Host check for the Android-copied stereo_vo.cpp + native vo_eval.cpp (task-12).
# Runs in WSL with host OpenCV (4.2) and produces build-logs/slam-0.3.0-vo/host-vo-check/*.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${TMPDIR:-/tmp}/xunjing-host-vo-check"
LOG="$ROOT/build-logs/slam-0.3.0-vo/host-vo-check"
DATA="/mnt/d/视觉仓储/xunjing/slam-research/isaac_sim/out/warehouse_smoke_01"
rm -rf "$OUT"
mkdir -p "$OUT" "$LOG/out"
echo "== host VO check (Android-copied stereo_vo.cpp, host OpenCV) =="
pkg-config --modversion opencv4 || true
g++ --version | head -1
g++ -std=c++17 -O2 -fPIC -ffunction-sections -fdata-sections \
  -Dmain=xunjing_stereo_vo_main \
  -I"$ROOT/app/src/main/cpp/third_party/eigen" \
  $(pkg-config --cflags opencv4) \
  -c "$ROOT/app/src/main/cpp/third_party/stereo_vo/stereo_vo.cpp" -o "$OUT/stereo_vo.o" 2> "$LOG/compile-stereo_vo.log"
g++ -std=c++17 -O2 -fPIC -ffunction-sections -fdata-sections \
  -I"$ROOT/app/src/main/cpp/src" -I"$ROOT/app/src/main/cpp/third_party/eigen" \
  -c "$ROOT/app/src/main/cpp/src/vo_eval.cpp" -o "$OUT/vo_eval.o" 2> "$LOG/compile-vo_eval.log"
g++ -std=c++17 -O2 -fPIC -ffunction-sections -fdata-sections \
  -I"$ROOT/app/src/main/cpp/src" -I"$ROOT/app/src/main/cpp/third_party/eigen" \
  -c "$ROOT/tests/host-vo/host_vo_check.cpp" -o "$OUT/host_vo_check.o" 2> "$LOG/compile-host_vo_check.log"
g++ -Wl,--gc-sections "$OUT/stereo_vo.o" "$OUT/vo_eval.o" "$OUT/host_vo_check.o" \
  $(pkg-config --libs opencv4) -o "$OUT/host_vo_check"
"$OUT/host_vo_check" "$DATA" "$LOG/out" 100 > "$LOG/host-vo-run.log" 2> "$LOG/host-vo-run.stderr.log"
tail -n 4 "$LOG/host-vo-run.log"
echo "-- compare copied-source trajectory with upstream host result --"
sha256sum "$LOG/out/trajectory_tum.txt" /mnt/d/视觉仓储/xunjing/slam-research/vio_eval/results/isaac_p0_vo/trajectory_tum.txt
echo "-- run upstream Python evaluator on this run --"
python3 /mnt/d/视觉仓储/xunjing/slam-research/vio_eval/stereo_vo/scripts/evaluate_vo.py \
  --dataset isaac --data-root "$DATA" --traj "$LOG/out/trajectory_tum.txt" \
  --calib "$LOG/out/calib_used.json" --out "$LOG/python-metrics.json" \
  > "$LOG/python-eval.log" 2>&1 || { cat "$LOG/python-eval.log"; exit 1; }
tail -n 6 "$LOG/python-eval.log"
echo "HOST_VO_CHECK_OK"

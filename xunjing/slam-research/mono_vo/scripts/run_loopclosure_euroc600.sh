#!/usr/bin/env bash
# task-49: record cross-segment ORB loop DB on EuRoC 600 (no online reloc / no loop correction),
# then run offline candidate filtering + PnP/Sim3 verification + Sim3 pose graph + before/after eval.
set -eu
cd "$(dirname "${BASH_SOURCE[0]}")/.."
D=../datasets/Euroc/MH_01_easy/mav0
OUT=results_loopclosure/euroc_600_loopdb
mkdir -p "$OUT"
./build/mono_vo_cli --dataset euroc --data-root "$D" --out "$OUT" --max-frames 600 \
  --loop-closure 1 --reloc-orb 600 --reloc-kf-every 6 > "$OUT/run_log.txt" 2>&1
echo "loop DB run done; sha trajectory:"
sha256sum "$OUT/trajectory_tum.txt" results_loop/euroc_600_noba_final/trajectory_tum.txt || true
python3 scripts/loop_closure_euroc.py
echo "pipeline done"

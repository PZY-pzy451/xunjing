#!/usr/bin/env bash
# task-15 tuning sweep for earlier Isaac P0 monocular initialization.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
B=./build/mono_vo_cli
D=../isaac_sim/out/warehouse_smoke_01
run_variant() {
  name="$1"; shift
  out="results/isaac_p0_mono_${name}"
  mkdir -p "$out"
  "$B" --dataset isaac --data-root "$D" --out "$out" --max-frames 100 "$@" > "$out/run_log.txt" 2>&1
  python3 scripts/evaluate_mono_vo.py --dataset isaac --data-root "$D" \
    --traj "$out/trajectory_tum.txt" --run "$out/mono_vo_run.json" --frames "$out/frames.csv" \
    --out "$out/metrics.json" > "$out/eval_log.txt" 2>&1
  echo "==== $name ===="
  tail -n 1 "$out/run_log.txt"
  grep -E "WHOLE|segment" "$out/eval_log.txt" || true
}
run_variant early1 --init-min-disparity 10 --init-min-angle 2.0 --init-min-points 40
run_variant early2 --init-min-disparity 12 --init-min-angle 2.5 --init-min-points 50

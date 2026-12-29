#!/usr/bin/env bash
# task-30: synthetic dynamic-occlusion stress on Isaac P0 (controlled; NOT real dynamics).
#  - overlaid frames: results_robust/isaac_dynstress (person patch moving across cam0)
#  - nomask: same overlaid frames, no dynamic mask
#  - mask:   same overlaid frames + oracle paste rectangle as dynamic boxes (pad 4)
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
B=./build/mono_vo_cli
D=../isaac_sim/out/warehouse_smoke_01
python3 scripts/make_isaac_dynamic_stress.py
for name in isaac_dynstress_nomask isaac_dynstress_mask; do
  out="results_robust/$name"
  mkdir -p "$out"
  if [ "$name" = "isaac_dynstress_mask" ]; then
    "$B" --dataset isaac --data-root results_robust/isaac_dynstress --out "$out" --max-frames 100 \
      --dynamic-boxes-file results_robust/isaac_dynstress_boxes.csv --dynamic-pad 4 > "$out/run_log.txt" 2>&1
  else
    "$B" --dataset isaac --data-root results_robust/isaac_dynstress --out "$out" --max-frames 100 \
      > "$out/run_log.txt" 2>&1
  fi
  python3 scripts/evaluate_mono_vo.py --dataset isaac --data-root "$D" \
    --traj "$out/trajectory_tum.txt" --run "$out/mono_vo_run.json" --frames "$out/frames.csv" \
    --out "$out/metrics.json" > "$out/eval_log.txt" 2>&1
  echo "== $name =="
  tail -n 2 "$out/run_log.txt"
  head -n 3 "$out/eval_log.txt"
done

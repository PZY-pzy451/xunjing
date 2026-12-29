#!/usr/bin/env bash
# task-15 tuning sweep on EuRoC MH01 first 600 frames (host).  Only parameter
# changes vs the EuRoC preset; all outputs go to results/sweep_*/.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
B=./build/mono_vo_cli
D=../datasets/Euroc/MH_01_easy/mav0
run_variant() {
  name="$1"; shift
  out="results/sweep_${name}"
  mkdir -p "$out"
  "$B" --dataset euroc --data-root "$D" --out "$out" --max-frames 600 "$@" > "$out/run_log.txt" 2>&1
  python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root "$D" \
    --traj "$out/trajectory_tum.txt" --run "$out/mono_vo_run.json" --frames "$out/frames.csv" \
    --out "$out/metrics.json" > "$out/eval_log.txt" 2>&1
  tail -n 2 "$out/run_log.txt"
}
# v1: relax KLT FB gate on fast EuRoC motion + allow more lost frames before reset
run_variant fb20_lost5 --fb-thresh 20 --max-lost 5
# v2: larger KLT window + very relaxed FB gate + more lost tolerance
run_variant fb25_win41_lost5 --fb-thresh 25 --klt-win 41 --max-lost 5
# v3: larger KLT window + anchor triangulation earlier / lower angle + more lost tolerance
run_variant win41_gap1_tri15_lost5 --fb-thresh 15 --klt-win 41 --max-lost 5 --tri-anchor-gap 1 --tri-angle 1.5
# v4: relax FB + lower tri angle + more target features + earlier triangulation
run_variant fb20_win41_tri15_t450 --fb-thresh 20 --klt-win 41 --max-lost 6 --tri-anchor-gap 1 --tri-angle 1.5 --target-features 450 --max-new 180

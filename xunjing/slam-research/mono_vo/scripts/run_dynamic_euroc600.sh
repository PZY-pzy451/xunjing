#!/usr/bin/env bash
# task-30: EuRoC MH01 first 600 frames, with/without YOLO dynamic boxes.
# Uses the same engine preset (monoVoPresetEuroc) for all runs; only the
# optional dynamic-box input differs.  Writes to results_robust/ (old results
# in results/ are NOT touched).  GT is read only by evaluate_mono_vo.py.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
B=./build/mono_vo_cli
D=../datasets/Euroc/MH_01_easy/mav0
Y=results_robust/yolo_euroc600
run_one() {
  name="$1"; shift
  out="results_robust/${name}"
  mkdir -p "$out"
  "$B" --dataset euroc --data-root "$D" --out "$out" --max-frames 600 "$@" > "$out/run_log.txt" 2>&1
  python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root "$D" \
    --traj "$out/trajectory_tum.txt" --run "$out/mono_vo_run.json" --frames "$out/frames.csv" \
    --out "$out/metrics.json" > "$out/eval_log.txt" 2>&1
  echo "== ${name} =="
  tail -n 1 "$out/run_log.txt"
  head -n 4 "$out/eval_log.txt"
}
run_one euroc_600_nomask
run_one euroc_600_mask_person25_pad8 --dynamic-boxes-file "$Y/yolo_boxes_person_animal_conf0.25.csv" --dynamic-pad 8
run_one euroc_600_mask_person35_pad8 --dynamic-boxes-file "$Y/yolo_boxes_person_animal_conf0.35.csv" --dynamic-pad 8
run_one euroc_600_mask_alldyn25_pad8 --dynamic-boxes-file "$Y/yolo_boxes_all_dynamic_conf0.25.csv" --dynamic-pad 8

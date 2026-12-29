#!/usr/bin/env bash
# task-15: build + host eval for the pure monocular VO engine.
#
#   bash scripts/run_host_eval.sh              # Isaac 100f + EuRoC 600f
#   EUROC_FULL=1 bash scripts/run_host_eval.sh # + EuRoC full 3682 frames (~2-3 min)
#
# Uses the same presets as Android (monoVoPresetIsaac / monoVoPresetEuroc);
# no parameter overrides, no GT in the engine.  GT is read only by
# scripts/evaluate_mono_vo.py.  Everything writes under mono_vo/results/.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
B=./build/mono_vo_cli
ISAAC=../isaac_sim/out/warehouse_smoke_01
EUROC=../datasets/Euroc/MH_01_easy/mav0

echo "== build =="
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release > /tmp/mono_vo_cmake.log 2>&1
cmake --build build -j1 > /tmp/mono_vo_build.log 2>&1
tail -n 2 /tmp/mono_vo_build.log

echo "== Isaac P0 100 frames (preset isaac) =="
mkdir -p results/isaac_p0_mono
"$B" --dataset isaac --data-root "$ISAAC" --out results/isaac_p0_mono --max-frames 100 \
    > results/isaac_p0_mono/run_log.txt 2>&1
python3 scripts/evaluate_mono_vo.py --dataset isaac --data-root "$ISAAC" \
    --traj results/isaac_p0_mono/trajectory_tum.txt --run results/isaac_p0_mono/mono_vo_run.json \
    --frames results/isaac_p0_mono/frames.csv --out results/isaac_p0_mono/metrics.json \
    --aligned-tum results/isaac_p0_mono/trajectory_aligned_tum.txt \
    > results/isaac_p0_mono/eval_log.txt 2>&1
tail -n 2 results/isaac_p0_mono/eval_log.txt

echo "== EuRoC MH01 first 600 frames (preset euroc) =="
mkdir -p results/euroc_mh01_mono
"$B" --dataset euroc --data-root "$EUROC" --out results/euroc_mh01_mono --max-frames 600 \
    > results/euroc_mh01_mono/run_log.txt 2>&1
python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root "$EUROC" \
    --traj results/euroc_mh01_mono/trajectory_tum.txt --run results/euroc_mh01_mono/mono_vo_run.json \
    --frames results/euroc_mh01_mono/frames.csv --out results/euroc_mh01_mono/metrics.json \
    --aligned-tum results/euroc_mh01_mono/trajectory_aligned_tum.txt \
    > results/euroc_mh01_mono/eval_log.txt 2>&1
head -n 3 results/euroc_mh01_mono/eval_log.txt

if [ "${EUROC_FULL:-0}" = "1" ]; then
  echo "== EuRoC MH01 full 3682 frames (preset euroc) =="
  mkdir -p results/euroc_mh01_mono_full
  "$B" --dataset euroc --data-root "$EUROC" --out results/euroc_mh01_mono_full --max-frames 0 \
      > results/euroc_mh01_mono_full/run_log.txt 2>&1
  python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root "$EUROC" \
      --traj results/euroc_mh01_mono_full/trajectory_tum.txt --run results/euroc_mh01_mono_full/mono_vo_run.json \
      --frames results/euroc_mh01_mono_full/frames.csv --out results/euroc_mh01_mono_full/metrics.json \
      --aligned-tum results/euroc_mh01_mono_full/trajectory_aligned_tum.txt \
      > results/euroc_mh01_mono_full/eval_log.txt 2>&1
  head -n 3 results/euroc_mh01_mono_full/eval_log.txt
fi

python3 scripts/summarize_host.py

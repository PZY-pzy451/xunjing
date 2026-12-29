#!/usr/bin/env bash
# task-11: build + run the self-developed minimal stereo VO / loose VIO and
# evaluate against GT.  Everything stays under xunjing/slam-research/vio_eval.
#
#   wsl -d Codex-Calib-Noetic-20261109 -e bash \
#       "/mnt/d/视觉仓储/xunjing/slam-research/vio_eval/stereo_vo/run_all_wsl.sh"
#
# Runs:
#   Isaac P0 (100 frames, 4.95 s): stereo VO, loose VIO (IMU + VO pose), pure IMU open loop
#   EuRoC MH_01_easy first 200 frames (10 s) and first 600 frames (30 s): stereo VO only
# Full EuRoC sequence (3682 frames, ~98 ms/frame -> ~6 min) is NOT run here.
set -euo pipefail
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"        # .../vio_eval/stereo_vo
VIO="$(cd "$SRC/.." && pwd)"                               # .../vio_eval
SLAM="$(cd "$VIO/.." && pwd)"                              # .../slam-research
ISAAC="$SLAM/isaac_sim/out/warehouse_smoke_01"
EUROC="$SLAM/datasets/Euroc/MH_01_easy/mav0"
B="$SRC/build"

cd "$SRC"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release > /tmp/xj_vio_cmake.log 2>&1
cmake --build build -j1 > /tmp/xj_vio_build.log 2>&1
tail -n 2 /tmp/xj_vio_build.log
cd "$VIO"
mkdir -p results/isaac_p0_vo results/isaac_p0_vio_loose results/euroc_mh01_vo results/euroc_mh01_vo_600

EVAL="python3 stereo_vo/scripts/evaluate_vo.py"
echo "== [1/6] Isaac P0 stereo VO =="
"$B/stereo_vo" --dataset isaac --data-root "$ISAAC" --out results/isaac_p0_vo \
    > results/isaac_p0_vo/vo_log.txt 2>&1
$EVAL --dataset isaac --data-root "$ISAAC" --traj results/isaac_p0_vo/trajectory_tum.txt \
    --calib results/isaac_p0_vo/calib_used.json --out results/isaac_p0_vo/metrics.json \
    --aligned-tum results/isaac_p0_vo/trajectory_aligned_tum.txt \
    --method "self-developed stereo feature-reprojection VO" > results/isaac_p0_vo/eval_log.txt 2>&1
tail -n 4 results/isaac_p0_vo/eval_log.txt

echo "== [2/6] Isaac P0 loose-coupled VIO + pure IMU open loop =="
"$B/vio_loose" --data-root "$ISAAC" --vo-traj results/isaac_p0_vo/trajectory_tum.txt \
    --out results/isaac_p0_vio_loose > results/isaac_p0_vio_loose/vio_log.txt 2>&1
$EVAL --dataset isaac --data-root "$ISAAC" --traj results/isaac_p0_vio_loose/trajectory_vio_tum.txt \
    --calib results/isaac_p0_vo/calib_used.json --out results/isaac_p0_vio_loose/metrics_vio.json \
    --aligned-tum results/isaac_p0_vio_loose/trajectory_vio_aligned_tum.txt \
    --method "loose-coupled VIO (IMU ESKF + VO 6-DoF pose measurements)" > results/isaac_p0_vio_loose/eval_vio_log.txt 2>&1
$EVAL --dataset isaac --data-root "$ISAAC" --traj results/isaac_p0_vio_loose/trajectory_vo_same_times.txt \
    --calib results/isaac_p0_vo/calib_used.json --out results/isaac_p0_vio_loose/metrics_vo.json \
    > results/isaac_p0_vio_loose/eval_vo_log.txt 2>&1
$EVAL --dataset isaac --data-root "$ISAAC" --traj results/isaac_p0_vio_loose/trajectory_imu_openloop_tum.txt \
    --calib results/isaac_p0_vo/calib_used.json --out results/isaac_p0_vio_loose/metrics_imu_openloop.json \
    > results/isaac_p0_vio_loose/eval_imu_log.txt 2>&1
grep -h "ATE RMSE" results/isaac_p0_vio_loose/eval_vio_log.txt results/isaac_p0_vio_loose/eval_vo_log.txt results/isaac_p0_vio_loose/eval_imu_log.txt || true

echo "== [3/6] EuRoC MH01 first 200 frames (10 s) stereo VO =="
"$B/stereo_vo" --dataset euroc --data-root "$EUROC" --out results/euroc_mh01_vo --max-frames 200 \
    --fb-thresh 12 --pnp-reproj 3.0 --keep-reproj 5.0 --target-features 400 --max-new 150 \
    > results/euroc_mh01_vo/vo_log.txt 2>&1
$EVAL --dataset euroc --data-root "$EUROC" --traj results/euroc_mh01_vo/trajectory_tum.txt \
    --calib results/euroc_mh01_vo/calib_used.json --out results/euroc_mh01_vo/metrics.json \
    --aligned-tum results/euroc_mh01_vo/trajectory_aligned_tum.txt \
    > results/euroc_mh01_vo/eval_log.txt 2>&1
tail -n 4 results/euroc_mh01_vo/eval_log.txt

echo "== [4/6] EuRoC MH01 first 600 frames (30 s) stereo VO =="
"$B/stereo_vo" --dataset euroc --data-root "$EUROC" --out results/euroc_mh01_vo_600 --max-frames 600 \
    --fb-thresh 12 --pnp-reproj 3.0 --keep-reproj 5.0 --target-features 400 --max-new 150 \
    > results/euroc_mh01_vo_600/vo_log.txt 2>&1
$EVAL --dataset euroc --data-root "$EUROC" --traj results/euroc_mh01_vo_600/trajectory_tum.txt \
    --calib results/euroc_mh01_vo_600/calib_used.json --out results/euroc_mh01_vo_600/metrics.json \
    --aligned-tum results/euroc_mh01_vo_600/trajectory_aligned_tum.txt \
    > results/euroc_mh01_vo_600/eval_log.txt 2>&1
tail -n 4 results/euroc_mh01_vo_600/eval_log.txt

echo "== [5/6] summary =="
python3 stereo_vo/scripts/summarize.py

echo "== [6/6] done: results under $VIO/results =="
ls -1 results/isaac_p0_vo results/isaac_p0_vio_loose results/euroc_mh01_vo results/euroc_mh01_vo_600

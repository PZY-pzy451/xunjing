#!/usr/bin/env bash
# Run C++ core on iekf-visual's monocular VO trajectory alternatives (Ekf/fallback check); fixture IMU/meta.
set +u
cd "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib" || exit 1
FIX="results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s"
HAND="/mnt/d/视觉仓储/xunjing/slam-research/mono_vo/results_dyncap/handoff"
for name in metaK ba_light; do
  if [ "$name" = "metaK" ]; then T="$HAND/mono_vo_metaK_trajectory_tum.txt"; OUT="results/ondevice_calib_cpp/run_monovo_metaK"; else T="$HAND/mono_vo_ba_light_trajectory_tum.txt"; OUT="results/ondevice_calib_cpp/run_monovo_ba_light"; fi
  echo "--- mono_vo $name ---"
  ./cpp/build_host/dyn_calib_cli --traj "$T" --imu "$FIX/imu.csv" --meta "$FIX/meta.json" --out "$OUT"
done

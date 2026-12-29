#!/usr/bin/env bash
# Moving-block bootstrap sensitivity run: run_ci_block.sh <out-root> <block-pairs> [n_boot]
set +u
VBASE="/mnt/d/视觉仓储/xunjing/slam-research/vio_calib"; XJ="/mnt/d/视觉仓储/xunjing"
FIX="$VBASE/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s"; IMU="$FIX/imu.csv"; META="$FIX/meta.json"
OUTROOT="$1"; BLOCK="${2:-8}"; NB="${3:-200}"; BIN="$VBASE/cpp/build_host/dyn_calib_cli"
mkdir -p "$OUTROOT"
run_case() {
  local name="$1" traj="$2" fscale="$3"
  local opt="{\"bootstrap_block_pairs\":$BLOCK,\"bootstrap_n\":$NB}"
  if [ "$fscale" != "0" ]; then opt="{\"f_scale_rad\":$fscale,\"bootstrap_block_pairs\":$BLOCK,\"bootstrap_n\":$NB}"; fi
  echo "=== $name block=$BLOCK ==="
  "$BIN" --traj "$traj" --imu "$IMU" --meta "$META" --out "$OUTROOT/$name" --options-json "$opt" 2>&1 | tail -1
}
run_case orb         "$VBASE/results/dynamic_capture_test/run_50hz_orb/camera_trajectory_tum.txt" 0
run_case device_klt  "$XJ/android/artifacts/v12.0.0-ondevice-orbcalib/device-run/camera_trajectory_tum_klt.txt" 0
run_case host_klt124 "$XJ/android/build-logs/slam-12.0.0-ondevice-orbcalib/out_klt_124/traj_klt.txt" 0
run_case g10_f002    "$VBASE/results/klt_diag/klt_g10_lag124/traj_klt.txt" 0.002
run_case g25_f002    "$XJ/android/build-logs/slam-12.0.0-ondevice-orbcalib/out_klt_g124_25/traj_klt.txt" 0.002

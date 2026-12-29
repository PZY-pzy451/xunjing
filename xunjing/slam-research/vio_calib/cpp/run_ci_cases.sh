#!/usr/bin/env bash
# Run the B10 td-CI validation cases. Usage: run_ci_cases.sh <out-root> [after|baseline]
# Datasets: ORB TUM, on-device KLT TUM (v12), host KLT124, host g10+f.002, host g25+f.002.
set +u
VBASE="/mnt/d/视觉仓储/xunjing/slam-research/vio_calib"
XJ="/mnt/d/视觉仓储/xunjing"
FIX="$VBASE/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s"
IMU="$FIX/imu.csv"; META="$FIX/meta.json"
OUTROOT="$1"
BIN="$VBASE/cpp/build_host/dyn_calib_cli"
[ -n "$2" ] && [ "$2" = "baseline" ] && BIN="$VBASE/cpp/build_host/dyn_calib_cli"
mkdir -p "$OUTROOT"
run_case() {
  local name="$1" traj="$2" options="$3"
  echo "=== $name ==="
  if [ -n "$options" ]; then
    "$BIN" --traj "$traj" --imu "$IMU" --meta "$META" --out "$OUTROOT/$name" --options-json "$options" 2>&1 | tail -2
  else
    "$BIN" --traj "$traj" --imu "$IMU" --meta "$META" --out "$OUTROOT/$name" 2>&1 | tail -2
  fi
}
run_case orb         "$VBASE/results/dynamic_capture_test/run_50hz_orb/camera_trajectory_tum.txt" ""
run_case device_klt  "$XJ/android/artifacts/v12.0.0-ondevice-orbcalib/device-run/camera_trajectory_tum_klt.txt" ""
run_case host_klt124 "$XJ/android/build-logs/slam-12.0.0-ondevice-orbcalib/out_klt_124/traj_klt.txt" ""
run_case g10_f002    "$VBASE/results/klt_diag/klt_g10_lag124/traj_klt.txt" '{"f_scale_rad":0.002}'
run_case g25_f002    "$XJ/android/build-logs/slam-12.0.0-ondevice-orbcalib/out_klt_g124_25/traj_klt.txt" '{"f_scale_rad":0.002}'

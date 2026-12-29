# xunjing_dyn_calib_cpp — on-device camera-IMU hand-eye core (C++17 + Eigen)

Portable core of the dynamic-capture calibration: **R_cam_imu + td + gyro bias + QC** (t_cam_imu NOT estimated).
Input: camera TUM `T_wc` + raw IMU CSV + meta. Output: one JSON (same schema as Python pipeline subset).
No OpenCV / Ceres / ROS / Python; Eigen3 header-only + C++17 stdlib only. Android JNI .so builds with NDK clang.

- Public API: `include/dyn_calib/dyn_calib.hpp`
- Core: `src/dyn_calib.cpp`
- CLI: `cli/dyn_calib_cli.cpp` → `build_host/dyn_calib_cli`
- JNI: `jni/dyn_calib_jni.cpp` + `android_api/DynCalibNative.java`
- Build: `build_host.sh` (WSL/Linux, g++ + /usr/include/eigen3) or `CMakeLists.txt`;
  Android: `build_android_jni.ps1` (NDK 26.2.11394342; arm64-v8a + x86_64 → `../results/ondevice_calib_cpp/android_jni/`).
- Full docs (conventions, JSON fields, QC rules, JNI integration, validation): `../docs/ANDROID_ONDEVICE_CALIB.md`.

Quick use (host):

```bash
./build_host/dyn_calib_cli --traj camera_trajectory_tum.txt --imu imu.csv --meta meta.json --out outdir
./build_host/dyn_calib_cli --selftest
# td uncertainty v2 (B18): default pair bootstrap B=200 + split-half td; legacy fields kept; options:
#   --bootstrap-n 200 (0 disables) --bootstrap-seed 20261229 --bootstrap-block-pairs 1 (8/16 = moving-block sensitivity)
# TUM as "t qx qy qz qw tx ty tz" or relative timestamps:
#   --tum-layout tqw    or    --tum-time-origin rel --traj-start-ns <first camera SENSOR_TIMESTAMP ns>
```

Conventions in one line: TUM = standard `t tx ty tz qx qy qz qw` = **T_wc** (camera→world), absolute elapsedRealtime ns or s;
R_cam_imu = **R_CI (cam←imu)**; `t_imu = t_cam_stamp + td`; Euler xyz deg = Rz·Ry·Rx; t not estimated.
Verified on EuRoC 40 s fixture + ORB mono TUM: R_err **0.2017°**, td **−0.2884 ms** (Python 0.2040° / −0.2838 ms); host 65–70 ms.

B18 (task-64): new `td_bootstrap_ci_ms` (pair bootstrap 95%, B=200), `td_split_half_diff_ms`, `td_uncertainty` (conservative AND gate; legacy `td_grid_heuristic_ci_ms` kept); see `../docs/ANDROID_ONDEVICE_CALIB.md` §10 and `../results/ondevice_calib_cpp/ci_bootstrap/REPORT.md`. New `.so`: `results/ondevice_calib_cpp/android_jni/{arm64-v8a,x86_64}/libdyn_calib_jni.so` (hashes in SHA256SUMS.txt); JNI signatures unchanged.

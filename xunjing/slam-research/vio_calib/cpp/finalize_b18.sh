#!/usr/bin/env bash
# B18 (task-64) artifact refresh: host binary copy, source/so hashes, selftest, bootstrap_n=0 sanity.
set +u
cd "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib" || exit 1
cp -f cpp/build_host/dyn_calib_cli results/ondevice_calib_cpp/bin/dyn_calib_cli_linux_x86_64
cp -f cpp/build_host/build.log results/ondevice_calib_cpp/logs/build_host.log
cat > results/ondevice_calib_cpp/bin/B18_README.txt << 'EOF'
B18 (task-64) host CLI for xunjing_dyn_calib_cpp (td bootstrap CI + split-half td; legacy fields unchanged).
Built in WSL Ubuntu 20.04 g++ 9.4 -O2, Eigen3 header-only; run: ./dyn_calib_cli --traj ... --imu ... --meta ... --out ...
New options: --bootstrap-n 200 (0 disables), --bootstrap-seed 20261229, --bootstrap-block-pairs 1.
EOF
sha256sum cpp/include/dyn_calib/dyn_calib.hpp cpp/src/dyn_calib.cpp cpp/cli/dyn_calib_cli.cpp cpp/jni/dyn_calib_jni.cpp cpp/android_api/DynCalibNative.java cpp/CMakeLists.txt cpp/build_host.sh cpp/build_android_jni.ps1 cpp/run_ci_cases.sh cpp/run_ci_block.sh cpp/finalize_b18.sh > results/ondevice_calib_cpp/source_sha256.txt
sha256sum results/ondevice_calib_cpp/android_jni/arm64-v8a/libdyn_calib_jni.so results/ondevice_calib_cpp/android_jni/x86_64/libdyn_calib_jni.so results/ondevice_calib_cpp/bin/dyn_calib_cli_linux_x86_64 > results/ondevice_calib_cpp/android_jni/SHA256SUMS.txt
echo '=== selftest ==='
./cpp/build_host/dyn_calib_cli --selftest
echo '=== bootstrap_n=0 ORB ==='
./cpp/build_host/dyn_calib_cli --traj results/dynamic_capture_test/run_50hz_orb/camera_trajectory_tum.txt \
  --imu results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s/imu.csv \
  --meta results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s/meta.json \
  --out results/ondevice_calib_cpp/ci_bootstrap/_b0_orb --options-json '{"bootstrap_n":0}' > /dev/null
python3 - << 'PY'
import json
h = json.load(open('results/ondevice_calib_cpp/ci_bootstrap/_b0_orb/result.json'))['handeye']
print('boot_ci', h['td_bootstrap_ci_ms'], 'half', h['td_split_half_diff_ms'], 'combined', h['td_uncertainty']['combined_span_ms'], 'pass', h['td_uncertainty']['pass_12ms'], 'ood', h['ci_ood'])
PY
echo '=== hashes ==='
cat results/ondevice_calib_cpp/android_jni/SHA256SUMS.txt

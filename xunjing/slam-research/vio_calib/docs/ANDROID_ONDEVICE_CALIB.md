# 手机端标定核心：xunjing_dyn_calib_cpp（C++17 + Eigen；手眼 R/td/bias + QC；JNI 可用）

**任务：** task-56（Round5，“calibrate_dynamic_capture 可以跑在手机端”）　**执行：** vio-calib
**范围：** 仅标定核心（**不含**采集、不含 ORB/mono_vo 轨迹、不含 t_cam_imu）。输入相机 TUM + gyro/accel CSV + meta；输出 R_cam_imu、td、gyro bias、残差、分半稳定性、QC JSON；**t 不估**（单目无米制）。
**状态：** ✅ host 数值与 Python 管道一致、GT 对照通过；✅ NDK 交叉编译 arm64-v8a + x86_64 `.so` 成功（仅依赖 liblog/libm/libdl/libc）；✅ 模拟 EuRoC 50Hz 夹具验证；✅ 真实 AVD run3 的 QC-only 行为正确；✅ **2026-12-29 首次设备 App 实跑成功**（android-build v11.0.0/code20，API35 x86_64 AVD；JNI 主引擎；TUM-override 与 host 完全一致；本机 mono_vo 全流程被页面更严 QC 正确拒绝；见 §9）；✅ **B18 新 CI `.so` 已在 v14.0.0/code23 设备实跑**（TUM-override PASS with new CI；gated g25+f.002 仍 FAIL；保守 AND 已落地；见 §10.6）；**Mi8SE 真机动态采集与真机轨迹仍待测**。

---

## 1. 文件与构建

```
vio_calib/cpp/
├─ include/dyn_calib/dyn_calib.hpp     # 公共 C++ API（Options / RunResult / run_from_strings / run_from_files / self_test）
├─ src/dyn_calib.cpp                   # 核心实现（JSON mini parser、TUM/IMU 解析、QC、手眼+td 网格+IRLS LM、分半、JSON 输出）
├─ cli/dyn_calib_cli.cpp               # 命令行：--traj --imu --meta --out [--lag --td-max-ms --tum-layout --tum-time-origin --traj-start-ns --options-json --selftest]
├─ jni/dyn_calib_jni.cpp               # JNI 桥（5 个 native 函数）
├─ android_api/DynCalibNative.java     # 直接拷入 app 的 Java 类（package com.xunjing.slam.calib）
├─ CMakeLists.txt                      # host/NDK 通用（-DDYN_CALIB_BUILD_JNI=ON 可构建 .so）
├─ build_host.sh                       # WSL/Linux 构建（g++ + Eigen3；已验证）
└─ build_android_jni.ps1               # NDK clang 直接交叉编译 .so（已验证，arm64-v8a + x86_64）
```

**已构建产物（可直接取用）：**

| 文件 | 说明 |
|---|---|
| `results/ondevice_calib_cpp/android_jni/arm64-v8a/libdyn_calib_jni.so` | 1,749,304 B；Mi8SE/arm64 用；sha256 见 `android_jni/SHA256SUMS.txt` |
| `results/ondevice_calib_cpp/android_jni/x86_64/libdyn_calib_jni.so` | 1,622,264 B；API35 AVD x86_64 用 |
| `results/ondevice_calib_cpp/bin/dyn_calib_cli_linux_x86_64` | host CLI（263,704 B；WSL 可直接跑） |

- **依赖：仅 Eigen3（header-only）+ C++17 标准库 + Android 自带 liblog/libm/libdl/libc**。无 OpenCV / Ceres / ROS / SciPy / Python。`llvm-readelf -d`：NEEDED 仅 `liblog.so, libm.so, libdl.so, libc.so`（`-static-libstdc++`，**无需打包 libc++_shared.so**）。
- **NDK 构建（已验证）：** NDK **26.2.11394342**（r26b），`aarch64-linux-android29-clang++` / `x86_64-linux-android29-clang++`，`-std=c++17 -O2 -fPIC -shared -fvisibility=hidden -static-libstdc++ -llog`；Eigen 用工程现有 `android/app/src/main/cpp/third_party/eigen`。复现：`powershell -ExecutionPolicy Bypass -File vio_calib\cpp\build_android_jni.ps1`（路径从脚本位置推导，无需改）。
- **CMake 可选：** `cmake -S cpp -B cpp/build_host -DDYN_CALIB_BUILD_CLI=ON`；NDK：`cmake -DCMAKE_TOOLCHAIN_FILE=$NDK/build/cmake/android.toolchain.cmake -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-29 -DEIGEN3_INCLUDE_DIR=<.../third_party/eigen> -DDYN_CALIB_BUILD_JNI=ON -DDYN_CALIB_BUILD_CLI=OFF`。
- **JNI 符号：** `Java_com_xunjing_slam_calib_DynCalibNative_native{Version,CalibrateFromStrings,CalibrateFromFiles,QcOnly,SelfTest}`（`llvm-nm -D` 已核对存在）。**保持 `com.xunjing.slam.calib.DynCalibNative` 类名/包名**，否则需同步改 `dyn_calib_jni.cpp` 符号或改用 RegisterNatives。

### host CLI 用法

```bash
./cpp/build_host/dyn_calib_cli \
  --traj <camera_trajectory_tum.txt> \
  --imu  <session/imu.csv> \
  --meta <session/meta.json> \
  --out  <outdir> \
  [--lag 0.2] [--td-max-ms 30] [--td-step-ms 1] \
  [--tum-layout tum|tqw] [--tum-time-origin abs|rel] [--traj-start-ns N] \
  [--options-json '{"lag_s":0.2,"tum_layout":"tum"}']
./cpp/build_host/dyn_calib_cli --selftest     # 内置合成数值自测（Rerr 0.017°, td −0.072 ms → pass）
# QC-only（无轨迹，只查 IMU+meta）：省略 --traj
```
输出：`<outdir>/result.json`（完整结果，含 qc/handeye）+ `run_meta.txt`。退出码：0=管线跑完（即使 QC fail；看 `status`）；2=输入错误；1=selftest 失败。

---

## 2. 输入约定（务必按此；也是给 android-build 的确认）

### 2.1 相机轨迹 TUM —— **标准 TUM，T_wc（camera→world）**

- 默认 `--tum-layout tum`：`timestamp tx ty tz qx qy qz qw`，**每行 = T_wc**（`p_world = R_wc·p_cam + t_wc`），与 ORB-SLAM3 `f_dyn.txt`、`mono_vo` `trajectory_tum.txt` 一致。
- 若你的落盘是 `timestamp qx qy qz qw tx ty tz`（android-build 问的另一种顺序）：导出前换序，或传 `--tum-layout tqw` / options `"tum_layout":"tqw"`（**已实测与标准序结果逐位一致**）。
- **时间戳时基：** 必须与 `imu.csv` 的 `SensorEvent.timestamp`（elapsedRealtime / REALTIME）**同一绝对 epoch**。单位可为**秒**（如 `92150.049999872`）或**整数 ns**（如 `92150049999872`）；核心自动识别（>1e11 当 ns，否则秒）。ORB-SLAM3 输出实际是 ns；`mono_vo` 为秒。
- 若轨迹时间戳是**相对 0 开始**：`--tum-time-origin rel --traj-start-ns <首帧 SENSOR_TIMESTAMP ns>`（options: `"tum_time_origin":"rel","traj_start_ns":92150049999872`）；已实测与绝对时间结果一致。
- 不要用 `System.currentTimeMillis()` 墙钟；不要用 `Image.getTimestamp()` 以外的系统接收时间做轨迹时间（除非确认同基）。
- **只使用旋转**做手眼（平移列不影响 R/td；但请保留正确格式）。TUM 必须单调递增（核心会排序/去重）；轨迹缺失/ORB 0 KFs → 无 TUM → `status=camera_traj_missing`。

### 2.2 IMU CSV

- **推荐直接传 session 的 `imu.csv`**：长表 `timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,...`（多余列忽略；`sensor=accel|gyro`）。核心只要求 `timestamp_ns,sensor,x,y,z`；gyro 必需、accel 可选（accel 仅用于 QC `excitation.accel_std_norm`/静止窗；没有则该项不检查）。
- 也支持：宽表 `timestamp_ns,ax,ay,az,gx,gy,gz`；或纯 gyro `timestamp_ns,gx,gy,gz`（列名 gx/gy/gz 或 wx/wy/wz）。
- 单位/坐标：原始 `SensorEvent.values`；accel **m/s² 含重力**；gyro **rad/s**；Android 设备系；**不要滤波/旋转/降采样/去偏**。`timestamp_ns` 为整数 ns（elapsedRealtime 时基）。
- 建议 gyro 覆盖相机首尾 ≥0.3 s（session 的 pre/post-roll 已满足：0.94/0.89 s）；≥100 Hz 良好（50 Hz 可用但 td 精度下降；实测 50 Hz vs 200 Hz 的 R/td 很接近，见 §5）。

### 2.3 meta.json（可选但强烈建议传 session 的 meta.json）

- 核心读取：`data_origin`、`is_real_mobile_capture`、`is_emulator`、`camera.timestamp_source`/`timestamp_source_name`、`schema`、`notes`、`app.version`；**K/D 不参与手眼**（供上游 ORB/mono_vo）。
- 若缺 meta：QC 会把 `timebase.camera_timestamp_source` 记为 warn（不 fail）；无 `data_origin` 则不标记 emulator。
- 时基 QC：`timestamp_source==1` 或 name 含 REALTIME → pass；否则 fail（td 不可信）。`capture_elapsed−sensor_ts` 与帧文件/CSV 检查在 **Python 包预检**（`calibrate_dynamic_capture.py`）里；C++ 核心只拿 TUM+IMU+meta，无 frames.csv。

### 2.4 推荐 Android 调用（v11 本机标定页）

1. 页面采集 → session 目录（frames/, frames.csv, imu.csv, meta.json）。
2. 用 **MonoSlamEngine / mono_vo** 在 frames 上得相机轨迹 `T_wc`；每帧时间戳用该帧 `SENSOR_TIMESTAMP`（绝对 ns）。若只能拿到相对时间 → 记下首帧 `sensor_timestamp_ns` 并传 `tum_time_origin:"rel", traj_start_ns`。
3. 若轨迹是 `t qx qy qz qw tx ty tz` 顺序 → 传 `tum_layout:"tqw"`（或先换序为标准 TUM）。
4. 调 `DynCalibNative.nativeCalibrateFromStrings(tumText, imuCsvText, metaJson, optionsJson)`（推荐，直接传文本；或 `nativeCalibrateFromFiles` 传路径）。**放后台线程**；host 40 s/799 poses 实测 **~65–82 ms**，手机预计 <0.5 s。
5. 解析返回 JSON：`status`、`qc.overall/ready_for_R_td/fails/checks`、`handeye.R_cam_imu/td_est_ms/gyro_bias_est_rad_s/residuals_deg/split_half`。**只有 `status=="ok"` 才展示 R/td；`qc_failed_no_calibration`/`camera_traj_missing` 展示 fail_reasons，不显示“标定成功”**；不要把 AVD 0KFs/静态 IMU 的包当作已标定。
6. **TUM override（仅手眼验证/联调）**：若 session 里有 `camera_trajectory_tum.txt`（如 EuRoC 模拟夹具的 ORB 轨迹），可用它替代本机轨迹跑手眼；报告/README 必须标明“轨迹 override / 仅手眼验证”。本机 live 与 override 结果分开显示/记录。

---

## 3. 输出 JSON（`result.json` / JNI 返回字符串）

**schema：`xunjing.dyncallib.result.v1`**；关键字段：

```jsonc
{
  "schema": "xunjing.dyncallib.result.v1",
  "core": "xunjing_dyn_calib_cpp 1.0.0 ...",
  "status": "ok",                 // ok | qc_failed_no_calibration | camera_traj_missing | input_error | handeye_failed
  "fail_reasons": [],             // 可读失败原因（字符串数组）
  "input": {"traj_source": "...", "n_cam_poses": 799, "n_gyro": 2028, "n_accel": 2028, "imu_format": "long",
            "traj_time_start_ns": ..., "traj_time_end_ns": ..., "imu_time_start_ns": ..., "imu_time_end_ns": ...},
  "options": {"lag_s": 0.2, "td_max_ms": 30, "td_step_ms": 1, "f_scale_rad": 0.02, "tum_layout": "tum", "tum_time_origin": "abs"},
  "meta": {"schema": "...", "data_origin": "synthetic_from_EuRoC_MH01", "is_real_mobile_capture": false, "is_emulator": false,
           "camera_timestamp_source": 1, "camera_timestamp_source_name": "REALTIME"},
  "qc": {
    "overall": "pass|warn|fail", "ready_for_R_td": true,
    "fails": [], "warns": ["imu.gyro_rate_hz", ...],
    "checks": [{"check": "excitation.gyro_p95_rad_s", "value": "0.538", "level": "pass", "msg": "..."}, ...],
    "summary": {"n_cam_poses": 799, "traj_fps": 20.0, "traj_duration_s": 39.9, "frame_gap_p50_ms": ..., "frame_gap_p95_ms": ...,
                "n_gyro": 2028, "n_accel": 2028, "gyro_rate_hz": 50.0, "accel_rate_hz": 50.0, "gyro_gap_max_ms": 20.0,
                "gyro_p95_rad_s": 0.538, "gyro_mean_rad_s": ..., "gyro_max_rad_s": ..., "gyro_axis_std": [..],
                "accel_norm_mean": 9.77, "accel_axis_std": [..], "margin_before_s": 0.005, "margin_after_s": 0.585},
    "static_window": {"found": true, "accepted": true, "start_s_rel": 27.1, "gyro_norm_std_rad_s": 0.0023, "gyro_mean_rad_s": [...], "accel_norm_median": 9.775},
    "timebase": {"camera_timestamp_source": 1, "camera_timestamp_source_name": "REALTIME", ...},
    "data_origin": "...", "is_real_mobile_capture": false, "is_emulator": false
  },
  "handeye": {                    // status != ok 时为 null
    "ok": true, "n_pairs": 292, "lag_s": 0.2, "pair_time_range_s": [0.05, 39.95],
    "R_cam_imu": [[...],[...],[...]],            // R_CI: p_cam = R_CI * p_imu; T_cam_imu = [R_CI | t]; t NOT estimated
    "R_cam_imu_euler_xyz_deg": [1.3659, -0.0714, -89.1085],   // R = Rz(z) Ry(y) Rx(x); deg
    "R_cam_imu_quat_xyzw": [...],
    "td_est_ms": -0.28836, "td_norm_est_ms": -1.0, "td_grid_heuristic_ci_ms": [-1.0, 1.0],
    "gyro_bias_est_rad_s": [-0.00329, 0.02238, 0.07899], "static_bias_init_rad_s": [...],
    "residuals_deg": {"median": 0.06683, "mean": 0.07824, "p90": 0.12285, "max": 1.41717, "frac_lt_2deg": 1.0},
    "split_half": {"R_diff_deg": 0.12389, "half_medians_deg": [0.06287, 0.06808], "td_grid_span_ms": 2.0},
    "converged": true, "iterations": ..., "final_robust_cost": ...,
    "td_convention": "t_imu = t_cam_stamp + td (VINS convention)",
    "R_convention": "R_cam_imu = R_CI (cam <- imu): p_cam = R_CI p_imu; T_cam_imu = [R_CI | t]; t NOT estimated"
  },
  "translation": null,
  "translation_note": "t_cam_imu NOT estimated: monocular camera trajectory has unknown metric scale; t needs a metric body trajectory (VIO/stereo/GT) and is exploratory even then.",
  "performance": {"elapsed_ms": 65, "host": "C++17 + Eigen (no OpenCV/scipy)"},
  "limitations": [...]
}
```
**符号/单位：** R_cam_imu = **R_CI（cam←imu）**；Euler xyz deg（R=Rz·Ry·Rx）；**td_ms：`t_imu = t_cam_stamp + td`**（与 VINS 同号；负值表示相机时间戳相对 IMU 超前）；gyro bias rad/s（加到原始 gyro 上即去偏：ω_true = ω_raw − bias）；残差/分半单位为 deg。**t 不估**（`translation=null`）。

---

## 4. QC 规则（C++ 核心，与 Python 包 QC 对齐的子集）

| check | pass | warn | fail | 说明 |
|---|---|---|---|---|
| `camera.poses` | ≥300 | ≥80 | <80 | 相机 TUM 位姿数 |
| `camera.fps` | ≥15 | ≥8 | <8 | 由 TUM 时间戳 |
| `camera.gap_p95_ms` | ≤150 | — | — | >150 仅 warn |
| `camera.duration_s` | ≥20 | ≥10 | <10 | |
| `imu.gyro_rate_hz` / `imu.accel_rate_hz` | ≥99 | ≥40 | <40 | 100 Hz 容差 99 |
| `imu.gyro_gap_max_ms` | ≤120 | ≤250 | >250 | |
| `imu.coverage_margin_before/after_s` | ≥0.3 | ≥0.0 | <0 | IMU 相对相机首尾余量 |
| `timebase.camera_timestamp_source` | REALTIME(1) | meta 未给 → warn | 非 REALTIME | 缺 meta 时 warn |
| `excitation.gyro_p95_rad_s` | ≥0.5 | ≥0.2 | <0.2 | R/td 不可观门槛 |
| `excitation.gyro_axes_std_gt_0.05` | ≥2 轴 | ≥1 轴 | 0 轴 | 三轴 std |
| `excitation.accel_std_norm` | ≥0.8 | ≥0.25 | <0.25 | 仅当 accel 提供 |
| `static.window_ge_1s` | 接受 | 否则 warn | — | gyro 1s 窗 norm std<0.08 rad/s（有 accel 时还要求 \|a\|≈9.81±1） |
| `meta.emulator_capture` | — | warn（emulator） | — | AVD 仅采集/格式验证 |
| `meta.non_real_capture` | — | warn（非真机且非 emulator） | — | fixture/模拟 |

`overall = fail`（任一 fail）→ `ready_for_R_td=false` → **不估 R/td**（`status="qc_failed_no_calibration"` 或 `camera_traj_missing`；`handeye=null`；`fail_reasons` 可读）。**不伪造**。
**与 Python 包预检差异：** C++ 核心无 frames.csv / capture_elapsed，故不做 `capture_elapsed−sensor_ts` 同钟检查、帧文件存在性/计数检查（这些由 `calibrate_dynamic_capture.py` 做）；C++ 额外多 `meta.emulator_capture` / `meta.non_real_capture` warn 与 `camera` 检查命名差异（`camera.poses` 等）。两者 `ready` 判定对同一 EuRoC 夹具一致（均 warn/ready=true；C++ 多 1 条 meta.non_real warn）。

---

## 5. 验证证据（`results/ondevice_calib_cpp/`；详见 `REPORT.md`、`validation_summary.json`）

**GT：** EuRoC MH01 `cam0/sensor.yaml T_BS` → `R_ci_gt = R_bc^T`、`t_ci_gt`；模拟 40 s 夹具（640×480 q82@20fps + 50 Hz IMU）；相机 TUM = `run_50hz_orb/camera_trajectory_tum.txt`（ORB-SLAM3 mono 799 poses，标准 TUM、T_wc、绝对 elapsed ns）；对照 Python `calibrate_dynamic_capture.py` 同输入结果。

| 输入 | pairs | C++ R_err vs GT | Python R_err vs GT | R C++ vs Py | td C++ / Py (ms) | td diff | bias diff | resid med diff | split diff | C++ 耗时 |
|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|
| **50 Hz IMU**（主） | 292 | **0.2017°** | 0.2040° | 0.0044° | **−0.2884 / −0.2838** | 0.0046 ms | 2.1e-5 | 0.00002° | 0.0019° | **65–70 ms** |
| 200 Hz IMU 对照 | 292 | 0.2087° | 0.2109° | — | −0.3831 / −0.3791 | 0.0041 ms | — | — | — | 82 ms |

- 全部数值检查 pass（n_pairs 相同、R 差 ≤0.02°、td 差 ≤0.05 ms、resid ≤0.005°、split ≤0.01°、bias ≤1e-4）。50 Hz 结果：Euler xyz = [1.3659, −0.0714, −89.1085]°，残差 median 0.06683° / p90 0.12285°，分半 R 差 0.12389°（Python 0.12580°），bias = [−0.00329, 0.02238, 0.07899] rad/s。
- **约定测试：** `--tum-layout tqw` 与 `--tum-time-origin rel --traj-start-ns 92150049999872` 与标准/绝对时间结果差异 <1e-6° / <0.01 ms → 均 pass。
- **内置自测（`--selftest`）：** 20 s 合成轨迹 + 100 Hz 陀螺，已知 R_ci/bias：Rerr **0.0173°**、td **−0.0718 ms**、bias err 3.3e-4 → pass。
- **真实 API35 AVD run3（QC-only，无 TUM）：** 输入真实 `imu.csv`+`meta.json` → `status=camera_traj_missing`, `qc=fail`, `ready=false`, `handeye=null`；excitation 3 项 fail 与 Python AVD 结果一致（另加 `camera.poses` 因无 TUM）；`fail_reasons` 可读；gyro_p95=0、accel 9.81/轴 std≈0 → **不估、不伪造**。
- **与 Python 差异：** C++ 自写 IRLS LM（soft_l1, f_scale 0.02 rad）+ 数值雅可比；td 网格 1 ms；`td_norm_est_ms`（角速度模长交叉检查）差 ~1 ms（网格 tie，不影响 headline td）；Euler 解析计算与 SciPy 一致；**t 不估**。R/td 主要差异来自 td 网格 1 ms 与数值收敛（0.005 ms / 0.004° 级）。
- 性能：host WSL x86_64 g++ -O2：40 s / 799 poses / 2028 gyro、61 点 td 网格 + joint LM + 分半 = **65–82 ms**（不含解析/IO），进程 RSS 约 <20 MB；C++ 库 <360 KB 静态、JNI .so 1.6–1.75 MB。手机端未实测（预计 <0.5 s；待 v11 真机/AVD 验证）。

### 5b. 轨迹质量敏感性 — 手眼 R/td 的上限由相机轨迹决定（iekf-visual task-57 对照）

同一 EuRoC 40 s 夹具、同一 50 Hz IMU；C++ 核心对 iekf-visual 的 mono_vo 轨迹实跑（`results/ondevice_calib_cpp/run_monovo_*`），对照其 Python 手眼结果：

| 相机轨迹（同一夹具） | R_err vs GT（C++） | iekf Python 参考 | td C++ / 参考 | resid median | **split-half R 差** | 结论 |
|---|---:|---:|---|---:|---:|---|
| **ORB-SLAM3 mono（799 poses）** | **0.2017°** | 0.2040° | −0.288 / −0.284 ms | 0.067° | **0.124°** | ✅ 主路径 |
| mono_vo metaK 默认（789 poses） | 3.502° | 4.343° | −3.394 / −3.30 ms | 0.412° | **8.29°** | ⚠️ 仅 coarse fallback |
| mono_vo metaK + light BA（794 poses） | 2.474° | 2.663° | −0.694 / −0.83 ms | 0.307° | **4.96°** | ⚠️ 仅 coarse fallback |

- **轨迹噪声大时 C++ 与 Python 的优化落点也会差更多**（R 差 0.2–0.84°，td 差 0.1–0.14 ms；多极小/权重差异）；两者都远差于 ORB。**不是 C++ 核心问题；是旋转轨迹精度问题**（ORB rotOA median 0.38° vs mono_vo 4.1–4.6°）。
- **可用的设备端可靠性旗标（C++ 已输出）：** `handeye.split_half.R_diff_deg`：ORB 0.12°（可信）；mono_vo 5.0–8.3°（不可信）；`residuals_deg.median`：ORB 0.067° vs mono_vo 0.31–0.41°。建议 UI/导出规则：**`split_half.R_diff_deg > 1–2°` 或 `residuals_deg.median > 0.3°` 或 `R_err` 预期>1° → 显示“R/td 仅供参考/需更好轨迹”，不要当精确标定**（仍可显示估计值与 QC warn）。
- **K 与帧率同样关键：** 夹具 `meta.camera.intrinsics` 是正确缩放 EuRoC K；若用 `assumed K (fx=fy=560,cx=320,cy=240,D=0)` → mono_vo rotOA 17.5°、R_err 17.9°；stride2(10fps) 失败（106/400、7 resets）。→ Android 端：**必须用与已存未旋转像素一致的 K/D**（AVD 的 assumed K 仅够跑通格式/ORB 演示；真机需真实标定 profile）；保持 20–30 fps。**若 MonoSlamEngine 给出的是 mono_vo 级旋转轨迹，手眼 R/td 只能粗估（度级），不能达到 ORB 的 0.2°。** 若要达 0.2° 级，需改进前端/BA，或改用 ORB mono / VIO 轨迹（但那是另一条集成路线）。
- 说明：以上 mono_vo 结果来自 iekf-visual（`mono_vo/REPORT_DYNCAP_TRAJ.md`、`results_dyncap/`），轨迹文件 `mono_vo/results_dyncap/handoff/*.txt`；C++ 复算在 `run_monovo_metaK/`、`run_monovo_ba_light/`；**synthetic 夹具，非真机**。

---

## 6. 限制（必须与结果一起读）

1. **只做 R_cam_imu + td + gyro bias + QC**；**t_cam_imu 不估**（单目未知尺度；t 需 VIO/立体/GT 米制 body，且本身探索性 z 弱可观）。
2. 依赖 **相机 TUM** 的质量：由 MonoSlamEngine/mono_vo/ORB 提供；轨迹初始化失败/漂移/时间戳不同基 → 无 R/td 或误差变大。**没有轨迹 → camera_traj_missing，不伪造**。
3. 需要足够**旋转激励**（gyro p95 ≥0.5 rad/s、≥2 轴）；静止/AVD 虚拟 IMU → QC fail；AVD 采集仅作格式/采集验证。
4. 真实 Android 轨迹（MonoSlamEngine 在真机/模拟器上的 T_wc）尚**未**喂给 C++ 核心实测；当前只用 EuRoC ORB TUM（ORB-SLAM3 mono 纯视觉）验证手眼；`iekf-visual` 的 mono_vo 轨迹接入后需复核（scale 无影响；旋转精度/时间戳是关键）。
5. 未在 Android 设备上 dlopen/JNI 实跑（已交叉编译 + 符号/依赖核对）；需 android-build v11 的 JNI 集成测试（建议先跑 `nativeSelfTest` / `nativeVersion`，再跑模拟夹具 50Hz TUM override 对 0.2017°/−0.288 ms，再真机）。
6. 未在 Mi8SE 真机采集动态数据上验证；AVD 不能作真实 R/td。
7. 时基/帧文件预检仍在 Python 包层；C++ 核心只处理 TUM+IMU+meta。建议 App 在调用前仍做 session 完整性/时基 QC（或保留 Python 包预检报告）。
8. 许可证/依赖：自研代码；Eigen MPL2（header-only）；NDK 构建使用工程现有 Eigen。

---

## 7. 给 android-build v11 的接入清单（最小步骤）

1. 拷 `cpp/android_api/DynCalibNative.java` → `app/src/main/java/com/xunjing/slam/calib/DynCalibNative.java`（保持包名 `com.xunjing.slam.calib`）。
2. 拷 `results/ondevice_calib_cpp/android_jni/{arm64-v8a,x86_64}/libdyn_calib_jni.so` → `app/src/main/jniLibs/<abi>/`；确认 `System.loadLibrary("dyn_calib_jni")` 可加载。
3. App 先调 `nativeVersion()` / `nativeSelfTest()` 验证 native 可用；再：
   - session 解析出 `imu.csv` 文本、`meta.json` 文本；
   - MonoSlamEngine/mono_vo 出 `T_wc` 轨迹 → 组装 **标准 TUM** 文本：`t_ns tx ty tz qx qy qz qw`（或 `tqw` + options `tum_layout`），时间戳用帧 `SENSOR_TIMESTAMP` 绝对 ns；若相对 → `tum_time_origin:"rel","traj_start_ns":首帧ns`；
   - `val res = DynCalibNative.nativeCalibrateFromStrings(tumText, imuText, metaText, "{}")`（后台线程）；
   - 按 `status`/`qc` 显示：ok → R/Euler/td/残差/分半；否则 fail_reasons。
4. **TUM override（可选，仅手眼联调/验证）**：session 放 `camera_trajectory_tum.txt` → 走同一接口，但 UI/导出 JSON/README 标明 **TUM override / 仅手眼验证**；本机轨迹结果另存，不混用。可用 EuRoC 夹具 TUM（见 §8）先验证：应得 R_err≈0.20°、td≈−0.29 ms。
5. 报告/README 如实：`status="ok"` 仅说明 R/td 数值由输入轨迹+gyro 估出；**不代表真机采集已标定**；AVD 只能验证采集/格式/流程；Mi8SE 真机未测；t 不估。

## 8. 联调用参考输入（可 adb push / 直接喂）

- **EuRoC 模拟 capture 夹具（无 GT，仅 frames/imu/meta/README）：** `results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s.zip`（46.2 MB；800 帧 640×480 q82@20fps + `imu.csv` 50Hz 长表 + `meta.json` + `README.txt`；`data_origin="synthetic_from_EuRoC_MH01"`, `is_real_mobile_capture=false`）。
- **参考 TUM（T_wc，标准 TUM，绝对 ns）：** `results/dynamic_capture_test/run_50hz_orb/camera_trajectory_tum.txt`（ORB-SLAM3 mono 799 poses）。
- **联调期望值（C++ 与 Python 实测）：** `status=ok`, `qc.overall=warn`, `ready_for_R_td=true`, pairs=292, R_err vs EuRoC GT **0.2017°**, td **−0.2884 ms**, resid median 0.0668°, split R 0.1239°, bias [−0.00329,0.02238,0.07899]；warn 含 `imu.gyro_rate_hz`、`imu.accel_rate_hz`、`imu.coverage_margin_before_s`、`meta.non_real_capture`。
- 若 session 是真实 AVD run3（imu+meta，无可视轨迹）：C++ 返回 `status=camera_traj_missing`, `qc=fail`, fail 含 3 项 excitation（+`camera.poses`）, `handeye=null` —— 与 Python AVD 结果一致。

---

## 9. 设备端首次实跑（android-build v11.0.0/code20，API35 x86_64 AVD；2026-12-29）与可靠性阈值

android-build 已将 `libdyn_calib_jni.so`（arm64 源 1,749,304 B sha `3a5eb9ad…`、x86_64 1,622,264 B sha `fb829315…`；APK strip 后 1,280,776 / 1,275,504 B）与 `DynCalibNative` 集成进 v11.0.0/code20，**JNI 首次在设备 App 实跑成功**（无 UnsatisfiedLinkError/符号冲突）。结构化记录：`results/ondevice_calib_cpp/on_device_validation.json`；归档：`xunjing/android/artifacts/v11.0.0-ondevice-calib/docs_reference/cpp_b10/`。

| 设备端场景 | C++ B10 输出 | 结论 |
|---|---|---|
| **TUM-override**（host ORB TUM 799 poses；仅手眼；合成夹具） | `ok_with_warnings`, qc=warn, ready=true；pairs **292**；总 **707 ms**；Euler **[1.36587, −0.0713535, −89.1085]°**；td **−0.28836 ms**；bias [−0.0032937,0.0223757,0.0789895]；resid 0.066833/0.122848/1.41717°；split 0.12389°；CI [−1,1] ms；converged | 与 host Python（Euler 最大差 **0.0032°**、td 差 **0.0046 ms**）及 host C++ 验证完全一致；`nativeSelfTest` 一致；C++ vs 同设备 Java R 差 0.00046°、td 差 3.8e−6 ms → **手眼数学/JNI 设备闭环通过**。轨迹来自 host ORB，**不代表本机 VO 全流程精度**。 |
| **本机全流程**（设备 JPEG→MonoSlamEngine mono_vo：796/800、0 resets、14 s） | pairs 282；Euler [−1.78309,−1.36544,−87.8683]°；td −3.917 ms；resid median 0.385237°/p90 0.891798°；**split 6.454°、td CI 16 ms**；C++ raw qc=warn/ready=true | **页面叠加更严可靠性阈值**（split>2°、td CI>12 ms；Java cross-impl split 6.481°）→ **`failed_no_calibration`, overall=fail, ready=false, handeye=null**；C++ raw 保留诊断（`cpp_b10_jni`），**不出假 R/td**。与 iekf-visual task-57 结论一致（mono_vo 度级、coarse fallback）。C++ vs 同设备 Java：R 差≈0°、td 差 −2.3e−5 ms、pairs 282/282。 |
| **AVD 静态 gyro=0** | 34 ms fail-fast | 无 R/td，不伪造。 |

### ⚠️ 可靠性语义（重要，后续集成必读）

- **C++ `qc.ready_for_R_td=true` 只表示输入 QC（相机/IMU 频率、激励、时基、覆盖、静止窗）通过、可以尝试估计 R/td；不等于 R/td 可信。** 手眼可信度还取决于**相机轨迹旋转精度**；C++ 核心看不到 GT，无法仅凭输入 QC 判断轨迹误差。
- **必须在页面/下游叠加以下可靠性阈值**（android-build v11 已实现，建议其他消费者照用）：
  * `handeye.split_half.R_diff_deg > ~2°` → 分半不稳定 → **拒绝/标不可信**（ORB 0.12° 好；mono_vo 5–8° 差）；
  * `handeye.td_grid_heuristic_ci_ms` 跨度 `> ~12 ms` → td 不可信；
  * `handeye.residuals_deg.median > ~0.3–0.4°` → 轨迹/模型不匹配（ORB 0.067°；mono_vo 0.31–0.41°）；
  * 若轨迹来自 mono_vo 级前端，预期 R_err 为度级（夹具上 2.5–4.3°），**不能达到 ORB 的 0.2°**；要 0.2° 级需 ORB mono / VIO 轨迹或改进前端/BA。
- TUM-override 结果仅证明**手眼数学 + C++ JNI 设备执行**正确；**不代表本机全流程已能标定**。本机全流程要得到可信 R/td，前提是 MonoSlamEngine/mono_vo 轨迹旋转精度提升到亚度级（当前 AVD 上未达到）。
- **仍未做：** Mi8SE 真机动态采集与真机轨迹实测；真实手机端 R/td 精度（无 GT）；t_cam_imu（不估）。AVD 仅验证采集/格式/手眼管线。

### 9.1 v12.0.0/code21 更新（2026-12-29）：KLT+relative rotation 主前端 → 仍 FAIL；B10 未改，回归 PASS

- **B10 核心/.so 未改**（arm64 `3a5eb9ad…`、x86_64 `fb829315…`；`nativeCalibrateFromStrings` 不变）；v12 把本机主前端从 mono_vo 换成 **KLT+relative rotation**（ORB 角点→KLT lags 1,2,4→essential→SO(3) 平均）；ORB+essential 直链按 iekf 负结果不集成；mono_vo 保留对照（同样 FAIL）。归档 `xunjing/android/artifacts/v12.0.0-ondevice-orbcalib/docs_reference/cpp_b10_*`。
- **本机 KLT 全流程**（800/800 poses、0 decode fail、总 91.4 s）：C++ B10 pairs **304**；Euler **[1.03513, −1.09141, −89.8085]°**；td **−5.0002 ms**；resid median **0.478858°** / **p90 3.58838°** / max 34.9888°；**split 2.24901°（>2°）**；**td CI [−28,17] = 45 ms（>12 ms）** → **页面 FAIL**（fails：split、CI、cross-impl；warns：p90、not_converged）→ **`failed_no_calibration`、`handeye=null`**（raw 仅诊断）；C++ vs 同设备 Java：R 差 0.000469°、td 差 −0.0002 ms、pairs 304/304。
- **页面 QC 更严（v12）：** 新增 `p90>4°`、`median>2°` 也作为 fail（连同 split>2°、td CI>12 ms）——非放宽；**可信仍建议：split≤~2°、CI 跨度≤~12 ms、p90≤~4°、median 越小越好（≤~0.3–0.4° 为佳；0.48° 的 KLT 仍因 split/CI 被拒）**。
- **TUM-override 回归仍 PASS**：292 pairs、Euler [1.36587,−0.0713535,−89.1085]°、td −0.28836 ms、split 0.12389°、CI 2 ms（本次总 1864 ms）→ B10 核心/JNI 未变、回归正常。**AVD 静态 gyro0：134 ms fail-fast**（首次含 JNI/类初始化）。
- **解读：** 换 KLT 前端后设备端旋转轨迹仍不足以可信 R/td（split 2.25°、CI 45 ms、p90 3.59°）；页面更严 QC 正确拒绝、不出假 R/td。要可信本机 R/td 需全局 BA/ORB-SLAM3 mono/VIO 级轨迹或真机好激励。**Mi8SE 真机仍待采。**

---

## 10. B18（task-64）：更严谨的 td 不确定性 — pair bootstrap 95% CI + 分半 td 差；旧 heuristic 保留

**动机：** `td_grid_heuristic_ci_ms`（cost ≤1.05×min 的网格宽度）对 KLT 给 44–45 ms（>12 fail），但实际 td 误差只有 ~0.3–5 ms；需更严谨的统计不确定性来判定（不降阈值/不伪造）。**B18 保留旧字段不变**，新增 bootstrap/分半 td；**默认 B=200 自动输出**（JNI/CLI 均含，无需 options）。

### 10.1 新字段（`handeye` 内；旧 `td_est_ms`/`td_grid_heuristic_ci_ms`/`split_half` 等原值不变）

| 字段 | 说明 |
|---|---|
| `td_bootstrap_ci_ms` | pair bootstrap 95% 百分位 CI `[lo, hi]`（ms）；`bootstrap_n=0` 时为 null |
| `td_bootstrap_ci_span_ms` | `hi − lo`（ms） |
| `td_bootstrap` | `{method, block_pairs, n_boot, valid, seed, ci95_ms, ci95_span_ms, median_ms, std_ms, min_ms, max_ms, elapsed_ms}` |
| `td_split_half` | `{method, td_half_ms:[h0,h1], diff_signed_ms, abs_diff_ms, half_pairs, elapsed_ms}`（两半各自 td 网格 + joint 7 参 LM 重估 td） |
| `td_split_half_diff_ms` | `|h0 − h1|`（ms），顶层便捷字段 |
| `ci_ood` / `ci_ood_reasons` | bootstrap OOD 标志：有效 replicate <80% 或 CI 超出 ±`td_max_ms` 或没有有效 CI → true（此时 td 判据自动 fail） |
| `td_ci_method` | 方法字符串 |
| `td_uncertainty` | `{rule, heuristic_span_ms, bootstrap95_span_ms, split_half_abs_diff_ms, combined_span_ms, combined_ci_ms:[lo,hi], pass_12ms, threshold_ms:12}` — `combined_span_ms=max(三者)`；**`pass_12ms` = 三者都 ≤12 且 !ci_ood（保守 AND）** |

**方法：** iid pair bootstrap（有放回重采样 N 个 pairs；每个 replicate warm-start 全量联合解，重拟合 **R/bg/td 7 参数** IRLS LM，soft_l1 同主拟合；25 iter）；`bootstrap_n` 默认 **200**，`bootstrap_seed` 默认 **20261229**（确定性可复现；记录在 JSON）；有效 replicate = finite 且 |td|≤1.5×`td_max_ms`。**moving-block bootstrap 敏感性**：`bootstrap_block_pairs=8/16`（连续 pairs 的 circular blocks，保留时间相关；此时 `td_bootstrap_ci_ms` 即 block CI，`td_bootstrap.block_pairs` 记录）。`bootstrap_n=0` 关闭新 CI（旧字段照旧）。

### 10.2 验证（ORB / device KLT / host KLT124 / g10+f.002 / g25+f.002；EuRoC 40 s 模拟夹具，真值 td=0；`results/ondevice_calib_cpp/ci_bootstrap/`）

| case | td_est | 旧 heuristic span | **bootstrap iid95 span** | block8 span | block16 span | 分半 td [h0,h1] | \|diff\| | 实际 \|td 误差\| | CI 含 0? iid/block16 |
|---|---:|---:|---:|---:|---:|---|---:|---:|---|
| ORB（参考） | −0.288 | 2 | **0.81** | 0.90 | 0.65 | [−0.219, −0.284] | 0.065 | 0.288 | — |
| **device KLT（v12）** | −5.000 | 45 | **6.98** | 9.51 | 8.71 | [−3.258, −6.341] | **3.08** | 5.00 | **否** / 否 |
| host KLT124 | −1.466 | 44 | **7.24** | 10.44 | **11.97** | [−5.639, +1.391] | 7.03 | 1.47 | 是 / 是 |
| g10+f.002 | −0.341 | 29 | 3.78 | 5.25 | 6.22 | [−2.251, +1.857] | 4.11 | 0.34 | 是 / 是 |
| g25+f.002 | +0.484 | 24 | 4.01 | 4.34 | 5.42 | [−0.239, +1.233] | 1.47 | 0.48 | 是 / 是 |

（单位 ms；B=200、seed 20261229；B=100 复现：device 7.04 / host 6.08 / g10 4.10 / g25 4.20 / ORB 0.79；旧字段与 baseline **逐位一致**，19 项 consistency 全 ok。）

### 10.3 结论（如实）

1. **KLT 的 td 统计不确定度确实 ≤12 ms，不是“确实宽”**：device KLT iid 95% span **6.98**（block8 9.51 / block16 8.71），分半 \|diff\| **3.08**；host KLT124 iid 7.24（block8 10.44 / **block16 11.97 贴边**），分半 7.03；g10 3.78/4.11；g25 4.01/1.47；ORB 0.81/0.065。
2. **旧 heuristic 44–45 ms 不是置信区间**，而是 soft_l1 cost 在 min 的 5% 平台宽度（KLT 轨迹噪声/离群使平台变平）；它比 bootstrap/分半宽 **4–6×**，**过保守**（ORB 旧 2 vs 新 0.8；g10 旧 29 vs 新 3.8）。保留它仅作**兼容与保守安全门**。
3. **但 precision ≠ accuracy，bootstrap CI 可能 overconfident**：device KLT iid CI **[−9.05, −2.07] 不含真值 0**（实际误差 −5.0 ms），block16 [−9.88, −1.17] 也不含 0；host KLT124 CI 含 0。pair resampling 只反映“重复性”，无法捕捉轨迹偏差/系统误差；iid 还忽略时间相关（block 8/16 变宽；host KLT124 block16 11.97 ms 贴阈值）。

### 10.4 与旧 CI 的合并规则（**保守 AND；v14 按此交付，行为不变**）

```
td_ok = (heuristic_span_ms <= 12) AND (bootstrap95_span_ms <= 12)
        AND (split_half_abs_diff_ms <= 12) AND (!ci_ood)
combined_span_ms = max(heuristic_span_ms, bootstrap95_span_ms, split_half_abs_diff_ms)
```
- **任一 >12 或 `ci_ood=true` → td FAIL / 仅诊断**；**不降阈值、不截断 CI、不选宽松方法**。
- 结果：**device KLT 仍 FAIL**（旧 45 ms；另有 split-R 2.249°>2°、p90 3.59° 等，页面 v12 已判 `failed_no_calibration`）；**g10/g25 host 仍因旧 29/24 ms 被挡**；ORB/TUM-override PASS。页面 PASS/FAIL 与 v12 一致，**没有新放宽**。
- **若 lead 后续明确批准改用“新 CI 判据”**：`td_ok = bootstrap95_span<=12 AND split_half_abs_diff<=12 AND !ci_ood`（旧 heuristic 降为 warn / `td_ci_disagreement` 诊断）——**字段已在 `.so` 中，无需再换**；但注意：device KLT 仍会因 split-R 2.249°>2° 总 FAIL；g10/g25 host 会解锁 td（仅 host；device gated 未测）；device KLT CI 不含真值 0 → 有 overconfident pass 风险。**当前不推荐**（除非加 bias 控制/更多真机验证）。

### 10.5 产物 / 构建 / 性能

- **B18 新 `.so`（NDK 26.2.11394342/API29；NEEDED 仍仅 liblog/libm/libdl/libc；5 个 JNI 符号已核对；JNI 签名/Java 不变；新字段自动输出）：**
  * arm64-v8a：`results/ondevice_calib_cpp/android_jni/arm64-v8a/libdyn_calib_jni.so` — **1,778,400 B**，sha256 `4f31613eef6b13cbb82e3cdbe7f03a29b3e4deba911108a72c4662ad7a2634b9`
  * x86_64：`.../x86_64/libdyn_calib_jni.so` — **1,658,256 B**，sha256 `b65ac8d0e71e0f400da1580e6ddfab7386b6d98797c12b5f24c75a14147b3313`
  * 旧 v11/v12 B10 `.so`（arm64 1,749,304 B `3a5eb9ad…`；x86_64 1,622,264 B `fb829315…`）**不再用于新字段**；v14 请换用 B18 `.so`。
- **options：** `{"bootstrap_n":200}`（默认）、`{"bootstrap_seed":20261229}`、`{"bootstrap_block_pairs":1}`（默认 iid；8/16 为 block 敏感性；写入 `td_bootstrap.block_pairs`）；`bootstrap_n=0` 关闭新 CI（旧字段照常；`td_uncertainty.pass_12ms` 仍为旧 heuristic 判定）。
- **host 耗时（B=200）：** ORB 770 ms、device KLT 1.10 s、host KLT124 1.0 s、g10/g25 1.5 s（baseline 65–120 ms；其中 bootstrap ~650–1250 ms、分半 td ~55–85 ms）；B=100：ORB 460 ms、device 660 ms、host 580 ms、g10 910 ms、g25 880 ms。设备端（AVD x86_64/arm64）未测，预计数秒；若页面需更快可传 `{"bootstrap_n":100}`（CI 与 200 接近；见上）。
- **验证：** host 全量 5 cases + block 8/16 + B=100 + `bootstrap_n=0` + `--selftest` pass；旧字段与 baseline 逐位一致；**B18 `.so` 已在 v14.0.0/code23 设备实跑**（见 §10.6）。**仍未做：** Mi8SE 真机；真实手机端 GT 对照。

### 10.6 设备实跑（android-build v14.0.0/code23，API35 x86_64 AVD；PASS 71/71；`on_device_validation.json → v14_b18_td_ci`）

**B18 `.so` 已集成并设备验证**（arm64 `4f31613e…` 1,778,400 B / x86_64 `b65ac8d0…` 1,658,256 B；旧字段逐位一致；新字段自动输出；JNI 签名/Java 不变；conservative AND 已在页面/JSON/TXT 落地：`old heuristic≤12 AND bootstrap95≤12 AND split-half≤12 AND !ci_ood`，`combined=max`，旧 heuristic 硬门，**未放宽/未截断**）。

| v14 设备场景（API35 AVD，无 GT） | 结果 |
|---|---|
| **gated g25 + f.002（主）** | 800 poses；pairs 304；Euler **[1.402, −0.798371, −89.4996]°**；td **−3.5414 ms**；old heuristic **[−21,13]=34 ms**；**bootstrap95 [−5.703,−1.003]=4.70 ms**（B=200/valid200/seed 20261229/block1；median −3.498/std 1.33/elapsed 2100ms）；split-half td **3.823 ms**（−1.073/−4.896；152/152）；combined 34 ms；ci_ood=false；`pass_12ms=false`；resid .465934°/p90 3.61532°；split-R **2.06058°**；converged true → **仍 FAIL**（split 2.061>2°、old CI 34>12ms、cross-impl）；**handeye=null**，诊断显示。 |
| **v13 配置对照（无 gate, f=.02，新 .so）** | pairs 304；Euler [1.03513,−1.09141,−89.8085]°；td −5.0002；old 45 [−28,17]；**bootstrap 7.883 [−9.423,−1.539]**；split-half td 3.083；combined 45；resid .478858/p90 3.58838；split-R 2.24901；converged false（与 v13 一致）。 |
| **TUM-override 回归** | **PASS**：pairs 292；Euler [1.36587,−0.0713535,−89.1085]°；td −0.28836；old 2；**bootstrap 0.8373**；**split-half td 0.06529**；combined 2；**pass_12ms=true**；ci_ood=false；总 **4,788 ms**（B=200 设备约 +3s；v13 1,744ms）。 |
| **AVD 静态 gyro0** | **113 ms fail-fast**（无 handeye/diagnostic；B10 未调用）。 |

- **与 host 预测一致：** device gated g25：bootstrap 4.70ms、split-half td 3.82ms（均 ≤12ms），old heuristic 34ms 仍宽 → 再次印证“KLT td 统计不确定度 ≤12ms、旧 heuristic 过保守”；v13 device：bootstrap 7.883ms / split-half 3.083ms / old 45ms。
- **precision ≠ accuracy 再证：** gated g25 bootstrap CI [−5.703,−1.003] **不含真值 0**（实际 −3.54ms）；仅作精度/重复性展示，非无偏；bootstrap 略乐观。
- **保守 AND 效果：** gated g25 仍因 old heuristic 34>12ms、split-R 2.061°>2°、cross-impl FAIL；TUM-override PASS。**未降阈值、无新放宽**；g10/g25 host 的新 CI 虽 ≤12ms，但在页面上仍被旧 heuristic 硬门挡住。
- 归档：`xunjing/android/artifacts/v14.0.0-ondevice-klt-gate/docs_reference/ci_bootstrap/`（含本目录 `ci_bootstrap/{REPORT.md,summary.json}`、更新后的 `ANDROID_ONDEVICE_CALIB.md`、`on_device_validation.json` 等；本文件更新后由 android-build 同步/重新归档）。**Mi8SE 真机仍待采。**

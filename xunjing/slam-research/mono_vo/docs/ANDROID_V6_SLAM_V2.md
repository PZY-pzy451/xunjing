# mono_vo 2.0.0 — 局部BA + ORB重定位：Android v6 集成说明（task-36）

> 版本 API **2.0.0**（major 2, minor 0）；向后兼容 1.2.0/1.1.0 调用。**旧 presets 保持 1.2 行为**（无 BA/reloc）。
> 本文件只写接口与已验证 host 事实；**回环/位姿图、地图持久化未实现**。**Android v6.0.0/code15 已由 android-build 集成并在 API35 AVD 做 120 帧 A/B（2026-12-29；无 GT；reloc 尝试路径未触发；真机/长序列未测），见 §7 与 `../REPORT_SLAM_LEVEL.md` §10**。完整数据见 `../REPORT_SLAM_LEVEL.md`，汇总 `../results_slam/summary_slam.json`。
> 复制清单仍是 2 个源文件：`include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`（另需 `tools/mono_vo_cli.cpp` 仅 host 用）。**新依赖：Eigen3 header-only + OpenCV features2d**（见 §1）。

## 1. 构建依赖（Android 必看）

`CMakeLists.txt` 已改：
```cmake
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d video imgcodecs features2d)
find_package(Eigen3 3.3 QUIET NO_MODULE)
```
- `xunjing_mono_vo` 链接 `${OpenCV_LIBS}`（含 `opencv_features2d`）并在用 Eigen3 时 `target_link_libraries(... Eigen3::Eigen)` 或加 `-I<eigen3>`。
- Android 工程已有 vendored Eigen（stereo_vo 用）与 OpenCV（`features2d` 模块需确认 `jniLibs`/`OpenCV-android-sdk` 的 `opencv_features2d` 在；若没有 features2d，**重定位无法编译/链接**，BA 不依赖 features2d）。
- 若 Android 不想引入 Eigen：BA 代码无法编译；可临时用 `#define` 屏蔽不可行（当前未加开关），故 v6 建议直接加 Eigen include path（头文件-only，无需新 .so）。
- host WSL：OpenCV 4.2（`libopencv_features2d.so`）、Eigen 3.3 `/usr/include/eigen3`；`cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1` 已过。
- 头文件不暴露 Eigen/ORB 类型（只 cpp 内用）；Java/JNI 接口不变。

## 2. 新配置 / presets（向后兼容）

```cpp
MonoVoConfig monoVoPresetEurocSlam(); // = euroc preset + enable_local_ba=true + enable_relocalization=true
MonoVoConfig monoVoPresetIsaacSlam(); // = isaac preset + 同上
// 默认值（旧 presets 均为 false → 1.2 行为逐位不变）：
bool   enable_local_ba = false;  int ba_window_frames = 24; int ba_every_n_frames = 2;
int    ba_max_iterations = 4;    double ba_huber_px = 2.0; double ba_damping = 1e-3; double ba_outlier_px = 20.0;
bool   enable_relocalization = false; int reloc_keyframe_every_frames = 6; int reloc_keyframe_max = 40;
int    reloc_orb_features = 1000; float reloc_orb_scale_factor = 1.2f; int reloc_orb_levels = 8;
int    reloc_orb_fast_threshold = 20; double reloc_ratio = 0.80;
int    reloc_min_matches = 12; int reloc_min_inliers = 10; double reloc_reproj_px = 4.0;
int    reloc_max_keyframes_try = 10;
```
- **重 preset（当前默认）**：`ba_window=24, ba_every=2, ba_iters=4`；**轻 preset**（host 600 帧更省/覆盖更好）：`--ba-window 16 --ba-every 4 --ba-iters 3`。
- 重定位只影响 PnP 失败后的 LOST 路径；正常跟踪帧只多关键帧 ORB（每 6 帧一次）。
- 与 task-30 动态 mask 可同时开（`process(gray, ts, boxes/mask)` + config 两套 flags）；**host 未测试 mask×BA 组合**，勿假设叠加收益。
- `monoVoVersion()` → `xunjing_mono_vo 2.0.0 (pure monocular, no IMU, OpenCV-only; local BA + ORB relocalization)`；`kMonoVoApiVersionMajor=2, Minor=0`。

## 3. 新统计字段（`MonoVoFrameStats`，逐帧 + 会话总）

新增（`dynamic_*`/`segment_*` 等 1.2 字段仍在）：
```
local_ba_ran, ba_iterations, ba_poses, ba_landmarks, ba_observations,
ba_cost_before, ba_cost_after, ba_ms, local_ba_runs_total, local_ba_ms_total,
reloc_attempted, relocalized, reloc_matches, reloc_inliers, reloc_keyframes_checked,
reloc_ms, reloc_attempts_total, reloc_successes_total, reloc_ms_total, keyframes_stored
```
`frames.csv` 已追加 18 列；`mono_vo_run.json` 新增：
```json
"slam_v2": {"local_ba_enabled": true, "relocalization_enabled": true, "local_ba_runs": 881,
            "local_ba_total_ms": 7914.0, "local_ba_mean_ms": 8.98,
            "reloc_attempts": 0, "reloc_successes": 0, "reloc_total_ms": 0, "keyframes_stored": 0},
"forced_skip": {"skip_after_frame": -1, "skip_count": 0}
```
`reset()` 重置 BA/reloc 会话计数与关键帧；`beginInit/clearMap` 清空 BA 窗口/关键帧库/位姿历史（**reset 后旧关键帧库不保留 → 重定位不能跨 reset/跨段**）。`segment_id` 语义不变；重定位成功不改变 `segment_id`（仍同段）。

### 建议的 Android 输出 header 扩展（在 v5 HDR=48 基础上 → 68；旧 0..47 不变）
| out idx | 字段 | | out idx | 字段 |
|---:|---|---|---:|---|
| 48 | local_ba_ran | | 58 | reloc_attempted |
| 49 | ba_iterations | | 59 | relocalized |
| 50 | ba_poses | | 60 | reloc_matches |
| 51 | ba_landmarks | | 61 | reloc_inliers |
| 52 | ba_observations | | 62 | reloc_keyframes_checked |
| 53 | ba_cost_before | | 63 | reloc_ms |
| 54 | ba_cost_after | | 64 | reloc_attempts_total |
| 55 | ba_ms | | 65 | reloc_successes_total |
| 56 | local_ba_runs_total | | 66 | reloc_ms_total |
| 57 | local_ba_ms_total | | 67 | keyframes_stored |
- `HDR=68`, `OFF2D=68`, `OFF3D=68+600*5=3068`, `CAPACITY=3068+12000*6=75068`；Java `HDR/OFF2D/OFF3D/CAPACITY` 同步；`Rwc/twc` 仍 28..39；`decode()` 多读 `hdr[48..67]`。
- 更简单替代：保持 HDR=48，新增 `nativeSlamStatsJson(handle)` 返回 `{"last":{...},"totals":{...}}`（由 C++ `engine->lastOutput().stats` / 上次 `process` 的 `MonoVoOutput` 拼 JSON；需要保存 last output stats）；但逐帧 UI 实时显示推荐 HDR=68。**android-build 可二选一；只要把 20 个字段暴露给 Java 即可。**

## 4. JNI / Java 适配要点

- 旧 `nativeProcess` / `nativeProcessWithBoxes`（v5）完全复用：`monoVoPreset*Slam()` 已是 `MonoVoConfig`，`process(...)` 调用签名不变；**只需把配置换成 Slam preset / 设置 new flags**。`ProcessWithBoxes` 仍可用（BA/reloc 与动态框独立）。
- `MonoSlamActivity`：在 engine 设置处加两个开关（建议 UI「局部BA（实验）」「重定位（实验）」，**默认 OFF**，因 host 结果混合且未 Android 实测；若要默认开，建议先 light BA + reloc 开关，后台 A/B 对比 TRACKING/ATE/耗时）。开启时用 `monoVoPresetEurocSlam()` / `IsaacSlam()`（或 `makeEurocConfig` 后设 `cfg.enable_local_ba=true; cfg.enable_relocalization=true;` 并调 `ba_*`，**必须在 `MonoVoEngine` 创建前设置**）。
- 耗时告警（host 2 vCPU，供量级参考）：600 帧 heavy BA mean_process **11.1→24.9 ms（2.24×）**；light BA **11.1→12.3 ms**；全序列 heavy **13.5→20.3 ms** 且 TRACKING 98.4→95.1%、resets 3→4；light 全序列 **13.4 ms（≈基线）**、TRACKING 98.5%，但 ATE 反而 1.55→2.36 m。**重定位 1000 ORB + 最近 10 关键帧 BF：单次尝试 ~82–126 ms（均值 101 ms）**；只在 PnP 失败帧触发；自然 LOST 可能连续触发 → 手机端会明显卡顿；建议降 `reloc_orb_features`(如 500–700)、`reloc_max_keyframes_try`(3–5)、`reloc_keyframe_max`(20)、`reloc_keyframe_every_frames`(10–15)，并在启用前实测（未在 Android 测）。
- **不要**把 `--skip-after/--skip-count`（host CLI 强制丢帧测试）作为产品接口；它不是引擎 API；重定位靠 LOST 自然触发。
- 重定位成功后：`prev_tracks` 由内点 seeds 重建 + top-up；`reloc_attempts/successes` 累计；`relocalized=true` 的那一帧 `state=Tracking`、位姿为该段世界；**同一 `segment_id`**；不产生 `reset_anchors`。
- 跟踪失败且重定位失败：按原逻辑 `lost_streak` → reset（新段；关键帧库清空；`resetAnchors` 仍只近似诊断）。
- 动态框/掩码：仍按 task-30 v5 文档；重定位 ORB 也会屏蔽动态区（`dyn_mask_undist` 有效时）；关键帧在 init 成功与每 6 跟踪帧记录，只在 `enable_relocalization=true` 时创建（不增加关闭时开销/内存）。
- 内存：关键帧最多 40 个、每个 1000 ORB 点+描述子（~40×~60 KB ≈ 2.5 MB 量级）+ BA 窗口 24 帧 obs；可接受但需在 Android 实测；`reloc_keyframe_max` 可降到 20。

## 5. Host 证据摘要（给 v6 决策；完整见 REPORT_SLAM_LEVEL.md）

1. **BA（重 preset w24/e2/i4）**：EuRoC 600：TRACKING 556→554、ATE **146.9→131.9 mm（−10%）**、RPE1s 84.1→61.3 mm（−27%）、mean_process 11.1→24.9 ms；同窗 W1–W6 ATE −20~−33%，**W8 +33% 变差**。全序列：ATE 1.547→**1.280 m（−17%）**、rotOA 27.6→13.2°；**但 TRACKING 3624→3501（−3.3 pp）、resets 3→4、init_frames 37→151、RPE1s 0.229→0.235、F7 71.7→247 mm、F8 8.3→42.2 mm 变差**；长移动窗 F5/F6 ATE **−44/−45%** 是主要收益；mean_process 13.5→20.3 ms。
2. **BA（轻 preset w16/e4/i3）**：600：ATE 126.4 mm（−14%）、RPE 59.3 mm（−29%）、TRACKING 553、mean_process 12.3 ms；全序列：TRACKING **3625（98.5%，≈基线）**、resets 3、init 37、mean_process 13.4 ms（≈基线），**但 ATE 2.356 m（比基线差 +52%）**、F5/F6 略差、F7/F8 变差；F3/F4 大幅改善。→ **BA 对配置敏感，两种配置各有胜负，不可宣称稳定 SLAM 级收益；建议 v6 默认 OFF/实验开关。**
3. **重定位**：强制丢帧 EuRoC 600（skip 151–160）：TRACKING **540→572/590**、resets **3→1**、ATE **0.190→0.125 m**、terminal **0.167→0.034 m**；27 次尝试、**15 次成功**、均值 **101 ms/次**、关键帧 40；但首次成功（151：31 matches/12 inliers）后 4 帧再失败仍 reset；多数成功仅 10–23 inliers、连续逐帧靠 reloc；**脆弱、昂贵**。自然 LOST/全序列/Android 未测。
4. **Isaac P0 100 帧**：无 BA 基线 64/100、ATE 4.2 mm；BA 64/100、ATE 5.6 mm（变差）、rotOA 0.42→0.14°、mean_process 6.3→9.8 ms（31 次、11.4 ms/次）；`--slam-v2` 同 BA（无 LOST → reloc 0 次、12 关键帧）。Isaac 无 BA 收益证据。
5. **未实现/未测**：回环检测+位姿图（**未实现、未测试**）；地图持久化/多段合并（**未实现**；仍 `segment_id` + 近似 `resetAnchors`，不可用于精度/跨段融合）；跨 reset 重定位（不支持）；自然 LOST 重定位统计；全序列 `--slam-v2`；动态 mask×BA；Android 端任何结果；ORB-SLAM3 本机复跑。
6. **无 BA/无 reloc 默认路径逐位不变**：最终二进制 600 帧 SHA=`b44ccde…`、Isaac SHA=`a9ca6043…` 与 task-15 相同；旧 `results/`、`results_robust/` 未改；新结果 `results_slam/`。

## 6. 集成检查清单（android-build）

1. 复制 `include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`；CMake 加 `features2d` + Eigen include/link；确认 vendored Eigen 路径；编译后 `monoVoVersion()` 含 `2.0.0`。
2. 旧默认/旧 presets 回归：Isaac/EuRoC 无 BA/reloc 轨迹应与 task-15/Android 现状一致（host SHA 已验证；Android 用自己的 GT/回放比对）。
3. 新 `MonoVoConfig` 字段能在 JNI 设置（或直接用 `monoVoPreset*Slam()`）；`mono_slam_jni.cpp` 的 config 拷贝/序列化别漏新字段。**默认保持 BA/reloc OFF**（或实验性开关），避免在未实测设备上默认掉跟踪/卡顿。
4. JNI 输出：按 §3 扩展 HDR=68（或 `nativeSlamStatsJson`）把 BA/reloc 统计给 Java；UI 显示 `local_ba_ms/ba_runs`、`reloc_attempts/successes/ms`、`keyframes_stored` 便于现场调参。
5. 现场/回放 A/B：无 BA/无 reloc vs light BA vs heavy BA vs reloc；记录 TRACKING、LOST、resets、ATE/RPE、mean_process、BA/reloc 耗时；**不要只看整段 ATE**（本任务看到整段与逐窗结论可相反）。
6. dense/地图仍按 `segment_id` 分段（task-30）；重定位成功仍同段；reset 后新段关键帧库清空；不要把 resetAnchors 当闭环。
7. 若要在 v6 宣称“SLAM 级”：**目前不满足**；需继续做回环/位姿图、边缘化/关键帧 BA、跨段重定位/持久化与 Android 实测，或引入 IMU/VIO。

## 7. Android v6.0.0/code15 集成实测（android-build，API35 AVD，120 帧 EuRoC 回放；2026-12-29，已核对 artifacts）

> 来源：`xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/README_V6_SEMANTIC_NEARFIELD.md` §4、`device-run/v60-session-slamv2.log`、`verification.json`（PASS **69/69**）。**仅 AVD x86_64、120 帧、无 Android GT/ATE/RPE；物理真机/arm64 运行未测**。以下数字为 android-build 实测，非 host。

| 运行（120 帧） | 开关 | 实际统计 | poses/tracking | map points | 回放 elapsed | on-device 重建 |
|---|---|---|---:|---:|---:|---|
| 基线 | `slamFlags=0`（默认 OFF） | 无 BA/reloc | 113 / 113 | 780（37 KF） | 2333 ms / 51.42 fps | 24,681V / 41,935T / 6,136 ms（=v5.0/v5.1 基线几何） |
| light BA | `slamFlags=1`（ba=1, w16/e4/i3） | **BA 25 次、158.7 ms（≈6.35 ms/次）**、ba_poses 14、最大 obs 3,463 | 113 / 113 | **752** | **2701 ms（+15.8%）/ 44.42 fps** | **23,941V / 41,448T / 7,444 ms**；voxel/inlier 变化（几何改变） |
| 降载 reloc | `slamFlags=2`（ORB 600 / try 5 / db 20 / every 8） | **kfStored=16；relocAtt=0 / ok=0**（120 帧无 LOST，未暴露强制丢帧） | 113 / 113 | 780 | **3011 ms（+29.0%）/ 39.85 fps** | 24,681V / 41,935T / 7,725 ms（几何=基线） |

- 集成方式：复制 2 文件 + Eigen3 header-only（`third_party/eigen`）+ features2d（既有 `libopencv_java4.so`）链接成功；**保留 HDR=48**，新增 `nativeCreate(..., preset, slamFlags)`（bit0=BA/bit1=reloc/0 旧路径）+ **`nativeSlamStatsJson(handle)`** 返回 20 个新统计（即 §3 的替代方案；已验证 20 字段完整）；旧 `nativeProcess`/`nativeProcessWithBoxes` 签名不变；UI 两个实验开关默认 OFF，切换重建引擎；新装默认 BA=关/reloc=关。默认 OFF 回放日志 `ENGINE_CREATED ... slamFlags=0`，无 SLAMV2 帧统计。
- **BA light**：AVD 上真实执行并改变几何；poses/tracking 保持；**无 GT 不能判断精度**；回放耗时 +15.8%、on-device +21%（单次 A/B，有噪声）。host light BA（600 ATE −14%、全序列 ATE +52% 更差）仍说明默认 OFF/实验合理。
- **reloc**：**0 次尝试/成功 → Android 端成功路径、恢复效果、耗时均未验证**；即使 0 尝试，enabled 时回放 elapsed **+29%**（关键帧 ORB/统计/切换成本）→ 真机若用需进一步降载（every 12–16、ORB 400–500、只在跟踪稳定时建库/延迟 ORB，或仅 LOST 时才建库）并做有 LOST 的实测。降载参数为 ORB 600/try 5/db 20/every 8；host 默认 1000/try10/db40/every6 的 ~100 ms/次是在大得多的尝试负载下，不能直接类推到该降载配置（但 Android 未测尝试耗时）。
- **android-build `not_tested` 明确包含**：reloc 尝试/成功与耗时；BA heavy/default/全序列；BA×reloc 同开；BA×动态 mask；GT ATE/RPE；回环/位姿图/持久化/跨 reset；物理真机/arm64 运行；长时热稳定。**因此仍不宣称 Android 端精度收益/SLAM 级**；`verification.json` 69/69 只证明构建/回归/集成/AVD 可运行与默认路径几何一致。
- 复现/证据：`xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/`（README §4、`device-run/v60-session-slamv2.log`、`ondevice_baseline|ba_light|reloc/`、`verification.json`）。

---
相关：`../REPORT_SLAM_LEVEL.md`（全表）、`../results_slam/README.md`、`../docs/ANDROID_V5_DYNAMIC_MASK.md`（v5 动态 mask，仍有效）、`../docs/ANDROID_API.md`。

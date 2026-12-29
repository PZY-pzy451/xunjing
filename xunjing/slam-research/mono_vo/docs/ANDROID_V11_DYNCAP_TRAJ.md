# Android v11 / 动态采集夹具：mono_vo host 轨迹与配置交接（task-57）

> **本轮（task-57）只做 host 验证，未改 Android/vio_calib，未跑 AVD/真机。** 夹具为 **SYNTHETIC**（EuRoC MH01 前 40 s→640×480 JPEG q82@20fps，800 帧 + IMU 50Hz；`data_origin=synthetic_from_EuRoC_MH01`, `is_real_mobile_capture=false`），**不是真实手机采集**。报告：`../REPORT_DYNCAP_TRAJ.md`；结果：`../results_dyncap/README.md`。

## 1. 给 android-build 的 TL;DR
- **必须用 meta K**：`fx=390.34383, fy=457.296, cx=312.5234, cy=248.375`，`D=[-0.28340811,0.07395907,0.00019359,1.76187114e-05,0]`（meta.json 的 `camera.intrinsics` 已是 EuRoC cam0 按 640×480 正确缩放 K）。**不要用 assumed K（560,560,320,240,D=0）**：host 上 assumed K 覆盖也高（99.2%）但 rotOA median 17.5°、max 24.6°、hand-eye R_err 17.9° → 完全不可用。
- **20 fps 全 800 帧直接跑；不要 stride=2**（host 10 fps：106/400 poses、7 resets、map 0、rotOA ~23° → 失败）。
- **MonoSlamEngine 2.1.0 与 host 2.2 默认 VO 相同**（2.2 只多 loop DB/统计，无在线闭环）；**不需新版 engine/无需新参数**；host 结果可作 2.1 默认行为参考（真机未测）。
- Host metaK 默认：**789/800 poses（98.6%）、first tracking 4、resets 0、mean 9.8 ms、wall 14.46 s**；**但旋转精度不够做手眼主路径**：rotOA median 4.60°/max 5.38°，RPE 旋转 median 0.09–0.18° 但 RMSE 1–1.5°，hand-eye R_err 4.34°、td_err −3.30 ms、t_err 21 cm。ORB 既有：rotOA median 0.378°/max 0.633°，R_err 0.204°、td_err −0.28 ms、t_err 1.1 cm。→ **手眼 R/td 主路径仍用 ORB；mono_vo 仅 coarse fallback / 独立对照**。若 MonoSlamEngine 仅能产出 mono_vo 轨迹，请明确标注为实验性/精度不足，不要等价于 ORB 结果。
- 可选 light BA 配置：`--local-ba 1 --ba-window 16 --ba-every 4 --ba-iters 3` → 794/800（99.2%）、R_err 2.66°、td_err −0.83 ms，但 max rot 8.11°、t_err 48.9 cm、ATE 71.8 mm；可按需 A/B，但**仍远差于 ORB**。
- C++/CLI 的 dyncap 支持只在 **mono_vo host CLI** 加了 `--dataset dyncap`；Android MonoSlamEngine 不经过该 CLI（由 android-build 端自己喂帧/自带 K），**本轮未改 Android**；host TUM 可直接作 `--camera-tum` 给 `calibrate_dynamic_capture.py` 手眼验证。

## 2. Host 输出约定（TUM / frames / K）
- TUM：**标准 8 列 `timestamp_ns tx ty tz qx qy qz qw`**；时间戳=夹具 `sensor_timestamp_ns`（**ns**；与既有 ORB `camera_trajectory_tum.txt` 同风格；`calibrate_cam_imu.load_tum` 自动 ns→s）；位姿=**T_wc（camera→world）**；四元数 **qx qy qz qw**；**只写 TRACKING/pose_valid 帧**（789 行 metaK 默认；相邻帧最大间隔 0.1 s；覆盖夹具 92150.2–92189.95 s）。`frames.csv` 含全部 800 fed 帧状态，其中 `t` 列仍是秒（mono_vo 既有约定）。
- 文件：
  * **推荐 fallback**：`results_dyncap/handoff/mono_vo_metaK_trajectory_tum.txt`（= `euroc_fixture_metaK_full/trajectory_tum.txt`，789 poses）；配置 `results_dyncap/handoff/mono_vo_metaK_run_config.json`；run `results_dyncap/euroc_fixture_metaK_full/`（`frames.csv`、`mono_vo_run.json`、`calib_used.json`、`dyncap_run_config.json`、`run_log.txt`）。
  * 可选 BA light：`results_dyncap/handoff/mono_vo_ba_light_trajectory_tum.txt`（794 poses）；配置 `handoff/mono_vo_ba_light_run_config.json`；run `euroc_fixture_metaK_ba_light/`。
  * 反面/消融：`euroc_fixture_assumedK_full/`、`euroc_fixture_metaK_tf600/`、`euroc_fixture_metaK_stride2/`。
  * 评测：`results_dyncap/eval_dyncap.json`、`eval_dyncap_log.txt`、`summary_dyncap.json`、`handeye_mono_*/`（R/td/t；用 oracle body GT）。
- `calibrate_dynamic_capture.py --camera-tum <上述 TUM>` 可直接消费（本报告 hand-eye 就是这样跑的；Windows Python/sciPy；WSL 无 scipy）。**TUM 位姿与 ORB 同为 T_wc**，不要转成 T_cw。

## 3. Host 指标（800 帧夹具；GT=body_gt_oracle×T_BS cam0，仅评测；单次）
| 运行 | poses/800 | GT匹配/800 | resets | rotOA med/p95/max(°) | RPErot 0.5s RMSE/med(°) | hand-eye R_err/td_err/t_err |
|---|---:|---:|---:|---|---|---|
| **mono_vo metaK 默认** | **789 (98.6%)** | 771 (96.4%) | 0 | 4.60 / 4.72 / 5.38 | 1.183 / 0.093 | 4.34° / −3.30 ms / 21.0 cm |
| mono_vo metaK + light BA | 794 (99.2%) | 776 (97.0%) | 0 | 4.13 / 4.29 / 8.11 | 0.894 / 0.076 | 2.66° / −0.83 ms / 48.9 cm |
| mono_vo metaK + tf600 | 787 (98.4%) | 769 (96.1%) | 1 | 25.63 / 27.15 / 30.43 | 1.469 / 0.080 | 1.33° / −1.95 ms / 78.6 cm |
| mono_vo assumedK 560 | 794 (99.2%) | 776 (97.0%) | 0 | 17.52 / 17.74 / 24.57 | 5.002 / 0.303 | 17.92° / −9.60 ms / 83.9 cm |
| mono_vo metaK stride2 (400 fed) | 106 (26.5%) | 99 (12.4%) | 7 | 23.20 / 26.00 / 26.95 | 3.137 / 1.293 | （轨迹不可用，未做手眼） |
| **ORB-SLAM3（既有）** | **799 (99.9%)** | 778 (97.3%) | — | **0.378 / 0.577 / 0.633** | **0.041 / 0.000** | **0.204° / −0.28 ms / 1.1 cm** |

- 位置 Sim3 ATE：mono metaK 57.9 mm（terminal 29.4）、BA light 71.8 mm（11.1）、tf600 153.6、assumedK 154.4、stride2 159.7；ORB 6.9 mm（单目尺度任意，仅看对齐后；meta scale 0.134 / ORB 3.155）。
- GT 从 1.075 s 开始，GT 覆盖上限 ~97%；mono metaK 在 GT 区间匹配 97.7%（771/789），ORB 97.4%（778/799）→ 覆盖不是问题，差在旋转。
- **手眼结论**：mono_vo metaK 的连续轨迹**覆盖率合格但旋转精度不足**（~4–5° 锚定偏移/漂移、RPE 尾 3–4°、R_err 4.34°、split-half 8.97°）→ 不推荐代替 ORB 做 R/td；tf600 的 R_err 1.33° 最低但全局 rotOA 25.6°、ATE 154 mm、1 reset → 不能作主轨迹；assumedK/stride2 失败。**纯单目无米制尺度，td/t 仅用 oracle body GT 验证，非手机可得。**

## 4. 最小建议给 MonoSlamEngine（若 v11 AVD 要跑该夹具）
1. **相机内参**：把 `cfg.camera` 设为夹具 meta K（fx 390.34383, fy 457.296, cx 312.5234, cy 248.375, D 上述；图像 640×480）；**不要沿用 assumed 560/560/320/240**。若当前 v10/v11 只支持 assumed K，这是**必须改动项**（否则轨迹不可用；host 证据 17.5° 朝向误差）。
2. 其余用 Euroc 默认参数（等价 host `monoVoPresetEuroc()`；2.1.0 即可）；**全 800 帧 @20fps**，**不要跳帧**；无需新增 engine 版本、无需 loop/BA 默认开启。
3. 期望 host 参考：~789–794/800 跟踪、0 resets、~10–11 ms/帧（host；Android 真机/AVD 未测）；轨迹连续 39.75 s；但旋转误差/hand-eye 精度差于 ORB（见上）；UI/报告须标注“合成夹具、纯单目 VO、实验性、非手眼主路径、非手机精度”。
4. AVD 验证建议：同一夹具用 MonoSlamEngine 跑出 TUM（ns/T_wc/TRACKING-only）→ 若要做手眼，走 `--camera-tum` 第二路径与 ORB 对照分开报告；若 AVD 采集包 K 是 assumed 560，先用正确 K 重跑；记录 `first tracking / poses / resets / rotOA / RPErot / R_err / td_err`；**无 GT 时不算精度、不宣称**。
5. 如 v11 需要“host TUM override”：**优先 ORB `vio_calib/.../run_50hz_orb/camera_trajectory_tum.txt`**（R_err 0.204°）；mono_vo TUM 仅作 fallback/对照（R_err 4.34°/2.66°），两者分开报告，不混为一谈。

## 5. 未做/限制
- 仅 host；**未 Android 构建/未 AVD/未真机**；未改 Android/vio_calib；夹具 synthetic（非 Mi8SE/真机数据）；单次 800 帧/40 s；纯单目 VO 无 IMU；无不同场景/重复；手眼 t 用 oracle body GT 仅验证；未做更系统参数 sweep；未达 SLAM 级。
- 代码改动：`mono_vo/tools/mono_vo_cli.cpp`（`--dataset dyncap`、`--assumed-k`/`--fx..`/`--stride`/`--meta`/`--frames-csv`、TUM ns = 本夹具专用；旧 EuRoC/Isaac 行为未变）；新脚本 `evaluate_dyncap.py`、`summarize_dyncap.py`；`engine` 未改。

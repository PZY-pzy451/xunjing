# vio_calib｜B2 单目惯性 VIO + 相机-IMU 标定（host EuRoC 实测；Round3 无争用全序列更新）

**完整报告：** [REPORT.md](REPORT.md)　**机器可读汇总：** [results/summary.json](results/summary.json)　**估算外参：** [results/calibration/estimated_extrinsic.json](results/calibration/estimated_extrinsic.json)
**Round3 更新（2026-12-29）：** 无争用 1.0× 完整 184 s 复测两次成功（`full_clean_base` ATE **0.1611 m**、`full_clean_tdonly` ATE **0.1504 m**、0 unstable）；旧 base 60.35 m 是 CPU 争用/1.5× 积压导致的发散，旧数据原样保留。
**Round4 更新（2026-12-29）：** 动态相机-IMU 采集包消费管线就绪：格式 [docs/DYNAMIC_CAPTURE_FORMAT.md](docs/DYNAMIC_CAPTURE_FORMAT.md)、脚本 `scripts/calibrate_dynamic_capture.py`、EuRoC 模拟 v10 布局验证 [results/dynamic_capture_test/README.md](results/dynamic_capture_test/README.md)（**synthetic，非真机**：R_err 0.204°、td −0.28 ms，oracle t 1.06 cm；50/200Hz 对照）。真实 Mi8SE 动态数据仍缺。
**Round4 真实 AVD 样本（2026-12-29 11:0x）：** 收到 android-build v10.0.0 真实 API35 AVD 采集 ZIP（`xunjing_dynamic_calib_20261229_030749.zip`，870 帧 @29.04 fps、IMU 100 Hz、3.58 MB）→ 解析/时间戳/CSV/meta/QC 全通过；**QC excitation fail（AVD gyro 全 0、accel 静止）且虚拟场景低纹理 → ORB mono 0 KFs 无轨迹 → 不估 R/td（不伪造）**；详见 `results/dynamic_capture_test/avd_api35_20261229_030749/` 与 README §6。**AVD 仅验证采集/格式；真实标定仍需 Mi8SE 真机。**
**最终 build run3 同脚本复验（2026-12-29 11:2x）：** `artifacts/v10.0.0-dynamic-calib/xunjing_dynamic_calib_20261229_031555.zip`（3,586,271 B，sha `b7c8979f…f2264`；871 帧 @29.07 fps、IMU 3176/3177 @100 Hz、unique JPEG **160/871**）→ 与 run2 相同：解析/QC 通过（仅 3 项激励 fail）、ORB mono 0 KFs、无 R/td/t；见 `results/dynamic_capture_test/avd_api35_20261229_031555/`。
**Round5 手机端 C++ 标定核心（task-56）：** `cpp/`（C++17+Eigen 库/CLI/JNI；`docs/ANDROID_ONDEVICE_CALIB.md`）；验证 `results/ondevice_calib_cpp/`：50Hz EuRoC 夹具 **R_err 0.2017°（Python 0.2040°）、td −0.2884 ms（Python −0.2838）、pairs 292、resid 0.0668°、split 0.124°、host 65–70 ms**；自测 Rerr 0.017°/td −0.072ms；NDK 交叉编译 **arm64-v8a + x86_64 `libdyn_calib_jni.so`**（仅 liblog/libm/libdl/libc；5 JNI 符号）；t 不估；**2026-12-29 首次设备 App 实跑成功（android-build v11.0.0/code20，API35 x86_64 AVD）**：TUM-override 707ms/292 pairs/Euler 与 host 差 0.0032°/td 差 0.0046ms → 与 host 完全一致；本机 mono_vo 全流程 split 6.454°/CI 16ms → 页面按更严阈值正确拒绝（handeye=null、raw 仅诊断）；AVD 静态 gyro0 34ms fail-fast；**`ready_for_R_td=true` 仅输入 QC 通过，≠R/td 可信**（须叠加 split≤~2°/CI≤~12ms/resid≤~0.3–0.4°）。轨迹敏感性：ORB TUM 0.20° vs mono_vo 2.5–4.3°（split 5–8°）→ mono_vo 仅 coarse fallback；Mi8SE 真机仍待测。**v12.0.0/code21（KLT+relative rotation 主前端，B10 未改）**：本机 KLT 全流程 pairs 304、Euler [1.03513,−1.09141,−89.8085]°、td −5.0002ms、resid median 0.478858°/p90 3.58838°、**split 2.24901°、td CI 45ms** → 页面更严 QC（CI>12ms、p90>4°、median>2°、split>2°）**仍 FAIL、handeye=null**；C++ vs Java R 差 0.000469°、td 差 −0.0002ms；TUM-override 回归 **PASS**（292 pairs、split 0.12389°、CI 2ms）；AVD 静态 134ms fail-fast → KLT 前端仍不足可信 R/td，需全局 BA/ORB-SLAM3/VIO 或真机好轨迹。
**Round8 B18（task-64，td 不确定性 v2）：** 新增 **pair bootstrap 95% CI（B=200，seed 20261229，全 7 参重拟合）+ 分半 td 差 + moving-block 敏感性**，保留旧 `td_grid_heuristic_ci_ms`；`results/ondevice_calib_cpp/ci_bootstrap/`（[REPORT.md](results/ondevice_calib_cpp/ci_bootstrap/REPORT.md)）、`docs/ANDROID_ONDEVICE_CALIB.md §10`；**新 `.so`** arm64 1,778,400 B `4f31613e…` / x86_64 1,658,256 B `b65ac8d0…`（JNI 签名不变、新字段自动输出）。数据：td_est / 旧span / **iid95 span** / 分半|diff|：ORB −0.288/2/**0.81**/0.065；device KLT −5.000/45/**6.98**/3.08；host KLT124 −1.466/44/**7.24**/7.03；g10 −0.341/29/**3.78**/4.11；g25 +0.484/24/**4.01**/1.47（ms；block8/16：device 9.51/8.71；host KLT124 10.44/**11.97 贴边**）。→ **KLT td 统计不确定度 ≤12ms（旧 heuristic 过保守 ~4–6×）；但 device KLT CI [−9.05,−2.07] 不含真值 0（误差 5ms），precision≠accuracy → 不放宽旧 heuristic**；**保守 AND**（heuristic≤12 AND bootstrap95≤12 AND split|diff|≤12 AND !ci_ood；combined=max）下行为不变：device KLT 仍 FAIL、g10/g25 仍被旧 heuristic 挡、ORB/override PASS。**v14.0.0/code23 设备验证（PASS 71/71）：** B18 `.so` 集成；**gated g25+f.002** pairs 304、td −3.5414ms、old 34ms、**bootstrap 4.70ms [−5.703,−1.003]**、split-half td 3.823ms、combined 34、split-R 2.06058° → **仍 FAIL**（split/old/cross-impl）、handeye=null；v13 对照 bootstrap 7.883/split-half 3.083/old 45；**TUM-override PASS**（old 2、bootstrap 0.8373、split-half 0.06529、combined 2、pass_12ms=true；总 4,788ms）；AVD 静态 113ms fail-fast；gated bootstrap CI 仍不含真值 0（−3.54ms）→ precision≠accuracy；归档 `v14.0.0-ondevice-klt-gate/docs_reference/ci_bootstrap/`。

## 结果速览（先看这里）

| 项 | 结果 | 结论/边界 |
|---|---|---|
| **Round3 VINS-Fusion mono+IMU，固定 EuRoC 外参 + td=0（clean 1.0× 全序列）** | **全 184 s：ATE 0.1611 m**（max 0.314，Sim3 0.154）；RPE1s **20.2 mm**/0.437°，RPE0.5s 11.7 mm/0.319°；**0 unstable**，1830 poses 无缺口 | ✅ 完整成功；`results/full_clean_base/` |
| **Round3 VINS-Fusion mono+IMU，固定外参 + 在线 td（clean 1.0× 全序列）** | **全 184 s：ATE 0.1504 m**（max 0.365，Sim3 0.149）；RPE1s **22.0 mm**/0.409°；**td→0.13–0.19 ms**；**0 unstable** | ✅ 完整成功；`results/full_clean_tdonly/`；td 收敛 0.13–0.19 ms |
| Round2 旧 VINS-Fusion mono+IMU，固定外参 + td=0（1.5×，CPU 争用） | 旧 0–120 s：ATE **0.1126 m**、RPE1s 19.3 mm/0.39°；**全 184 s：132 s 后发散**（ATE 60.35 m 作废，67 条 unstable） | 已确认根因为 CPU 争用+1.5× 积压（clean 前缀与旧前缀逐位一致）；旧数据保留不改 |
| Round2 旧 VINS-Fusion mono+IMU，在线 td（前 100 s） | 前 100 s：ATE **0.0685 m**（max 0.126），RPE1s 20.3 mm/0.54°，td→0.18 ms，0 unstable | 与 clean td-only 的 0–100 s 前缀 0.0685 m 一致 |
| VINS-Fusion mono+IMU，**在线 R/t/td** | ❌ 从 ~15 s 发散：R 误差 6.77°，t_est=(−49.3,0,0) m，td→4.3–5.1 ms，54 unstable | 该 build mono+IMU 在线 6DoF 外参不可用（负面结果） |
| **自估 R_cam_imu + td**（ORB-SLAM3 mono 相机轨迹 + 200 Hz 陀螺，对照 EuRoC） | **R 误差 0.171°**；**td = 0.00 ms**；bias 误差 ≤ 4.5×10⁻⁴ rad/s；±10 ms 时钟平移自检精确回收 ±10 ms | 自研 mono_vo 轨迹：R 0.285°、td −1.00 ms；oracle 自检 0.029° |
| **平移外参**（杠杆臂轨迹对齐，探索） | VINS-body+ORB：**5.66 cm**（x 1.7 / y 1.1 / **z 5.3** cm）；GT-body 自检 3.03 cm | ⚠️ z 弱可观；仅探索，不作生产标定 |
| **Mi8SE 包** | 18 张静态照片（67.2 s）+ **102.6 s 动态 49.4 Hz IMU**（gyro 75% >0.05、max 5.52 rad/s；不是纯静态）；**无连续图像流** | **td / t 不可观、未估**；R 仅既有探索值（0.38°/0.84°，引用）；需按 REPORT §4.3 采 90–120 s 动态包 |
| **Android** | 复用 `mono_vo`（Android-ready 前端）+ `stereo-inertial-iekf`（C++17/Eigen 后端）+ 已有 JNI；路线 A | 原型 ≈ **28–56 人日（6–11 人周）**；前置：连续相机 + 100–200 Hz IMU + 动态标定数据；VINS/ORB GPL 仅 host |
| **Round4 动态采集消费**（task-55） | 格式 v1 + `calibrate_dynamic_capture.py`：解析 ZIP/QC/ORB mono/手眼 R+td/t 探索/报告；EuRoC **模拟** v10 布局 40s@640×480 q82/20fps/50Hz IMU：ORB 799/800，**R 0.204°、td −0.28 ms**（GT 对照；200Hz 0.211°/−0.38 ms）；oracle body t 1.06 cm；QC warn 仅 50Hz rate/IMU 前余量 | **仅模拟验证**；真实 Mi8SE 动态数据未采；模拟器包只验证采集/格式；t 真机需 VIO/米制 body |
| **Round4 真实 API35 AVD v10 采集包** | 870 帧 @29.04 fps、IMU 100 Hz（accel 3168/gyro 3170）、REALTIME 同钟、pre/post-roll 0.94/0.83 s → 解析/QC 通过；但 **gyro 全 0 / accel 静止 → 激励 fail**；AVD 纯色低纹理场景 → ORB mono **0 KFs** → `camera_traj_failed`，**未估 R/td/t** | 验证采集/格式/ZIP/时间戳/解析；**不是标定**；AVD 做不了 R/td；真实标定需 Mi8SE 真机 |

## 目录

- `REPORT.md`：完整方法、数字、根因诊断、Mi8SE 结论与动态采集协议、Android 依赖/工时、限制。
- **`docs/DYNAMIC_CAPTURE_FORMAT.md`**：Android v10 动态采集包格式 v1（`frames/frame_%06d.jpg` + `frames.csv` + `imu.csv` 旧长表 + `meta.json`；时间戳/单位/meta 字段/QC/运动协议/大小/给 android-build 6 问答复）。
- **`results/dynamic_capture_test/`**：EuRoC 模拟 v10 夹具（`fixture/*.zip` 46.2 MB、`body_gt_oracle.tum`、`imu_200hz_support.csv`）+ `run_50hz_orb/`（report/result/qc/td_curve/ORB 轨迹）+ `run_200hz_support_tum/` + `README.md`。
- **`results/dynamic_capture_test/avd_api35_20261229_030749/`**：真实 API35 AVD v10 采集包实测（QC/result/report/orb log/`frame_samples/`）；`status=camera_traj_failed`，handeye=null（AVD 无激励+低纹理）；见 README §6。
- **`results/full_clean_base/`（Round3 ✅）**：无争用 1.0× 完整 184 s base；`vio.csv`(1830)、`metrics.json`、`diagnose.json`、`clean_analysis.json`、`vins_stdout.log`、`run_meta.txt`、`load_before.txt`。
- **`results/full_clean_tdonly/`（Round3 ✅）**：无争用 1.0× 完整 184 s td-only；同上 + td 收敛（`clean_analysis.json` → `td`）。
- `results/mh01_base/`：VINS mono+IMU 固定外参全序列（发散的原始 `vio.csv`、日志、`metrics.json`、`diagnose.json`、`vins_topics.bag`、`run_meta.txt`）。
- `results/mh01_tdonly/`：固定外参 + 在线 td 的前 100 s 干净运行（`vio.csv`、`metrics.json`、`td_analysis.json`）。
- `results/mh01_online/`：在线 R/t/td 失败运行（`extrinsic_parameter.csv`、`online_log_analysis.json`、`diagnose.json`、`vins_topics.bag`）。
- `results/mh01_base_partial_170/`、`results/mh01_base2_partial_492/`：被中断运行（base2 前 50 s 0 条 unstable）。
- `results/calibration/`：`calibration_summary.json`（R/td/bias + ±10 ms 自检 + td 曲线）、`translation_summary.json`（杠杆臂 t）、`estimated_extrinsic.json`（探索性完整 6DoF）、`td_curves.csv`。
- `results/mi8se_inspect/mi8se_inspect.json`：Mi8SE zip 实测（IMU 运动统计、照片间隔、时间基准）。
- `results/summary.json`、`results/metrics_summary.csv`：机器可读汇总 / 指标表。
- `configs/`：`euroc_mono_imu_mh01_{base,tdonly,online,extonly,perturbed}.yaml` + `cam0_mei.yaml`；运行配置仅改 `output_path / show_track / save_image`（base 系）。
- `configs/round3_{base,tdonly}_clean.yaml`：Round3 无争用配置（`estimate_extrinsic:0`，td 固定 0 / 在线估）。
- `wsl/run_vins_clean.sh`：Round3 无争用全序列封装（1.0×、`nice -5`、`OMP_NUM_THREADS=2`、不录 bag、新输出目录）；`wsl/run_vins_mh01.sh`：Round2 旧封装（端口 11321、rate/duration、topics 归档）。
- `scripts/`：`make_vins_configs.py`、`make_more_configs.py`、`make_round3_configs.py`、`calibrate_cam_imu.py`、`calib_translation_align.py`、`diagnose_vins_run.py`、`analyze_online.py`、`analyze_tdonly.py`、`analyze_clean_run.py`、`calibrate_dynamic_capture.py`、`make_euroc_dynamic_fixture.py`、`inspect_mi8se_package.py`、`build_final_summary.py`。

## 复现（最短路径）

```powershell
# 环境：WSL distro Codex-Calib-Noetic-20261109（ROS Noetic + 已构建 /root/slam_ws/devel/lib/vins/vins_node）
# 注意：2 vCPU，勿并行跑其他 WSL 作业；推荐 1.0–1.2x 单跑

# 1) Round3 无争用完整 184 s（推荐；先确认 WSL 无其它重任务，单任务顺序执行；每次约 3.5 min）
wsl -d Codex-Calib-Noetic-20261109 -- bash "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/wsl/run_vins_clean.sh" `
  full_clean_base "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/configs/round3_base_clean.yaml" 1.0
wsl -d Codex-Calib-Noetic-20261109 -- bash "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/wsl/run_vins_clean.sh" `
  full_clean_tdonly "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/configs/round3_tdonly_clean.yaml" 1.0
# 旧运行（保留）：run_vins_mh01.sh mh01_base ... 1.5 / mh01_tdonly ... 1.2 100 / mh01_online ... 1.5

# 2) 评测（GT 只用于此步）
python xunjing/slam-research/euroc_eval/scripts/evaluate_euroc.py `
  --gt xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv `
  --est xunjing/slam-research/vio_calib/results/full_clean_base/vio.csv --format vins --max-dt 0.02 `
  --out-json xunjing/slam-research/vio_calib/results/full_clean_base/metrics.json
python xunjing/slam-research/vio_calib/scripts/diagnose_vins_run.py `
  --vio xunjing/slam-research/vio_calib/results/full_clean_base/vio.csv `
  --out xunjing/slam-research/vio_calib/results/full_clean_base/diagnose.json
python xunjing/slam-research/vio_calib/scripts/analyze_clean_run.py `
  --run-dir xunjing/slam-research/vio_calib/results/full_clean_base

# 5) Round4 动态采集包消费（真实 v10 ZIP 到手后直接跑；以下是 synthetic 夹具示例）
python xunjing/slam-research/vio_calib/scripts/calibrate_dynamic_capture.py `
  --package xunjing/slam-research/vio_calib/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s.zip `
  --out xunjing/slam-research/vio_calib/results/dynamic_capture_test/run_50hz_orb --run-orb --lag 0.2 `
  --reference-tbs xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0/sensor.yaml `
  --body-tum xunjing/slam-research/vio_calib/results/dynamic_capture_test/fixture/body_gt_oracle.tum

# 3) 自研标定（Windows Python: numpy/scipy；约 70 s）
python xunjing/slam-research/vio_calib/scripts/calibrate_cam_imu.py --lag 0.2
python xunjing/slam-research/vio_calib/scripts/calib_translation_align.py `
  --vins-vio xunjing/slam-research/vio_calib/results/mh01_base/vio.csv --tmax 120
python xunjing/slam-research/vio_calib/scripts/build_final_summary.py
```

## 诚实边界（务必与结果一起读）

1. **Round3 已拿到无争用 1.0× 完整 184 s 成功样本（各 1 次）**：base ATE 0.1611 m、td-only ATE 0.1504 m、0 unstable；但未做多次重复统计/多 seed。旧 base 60.35 m 是 CPU 争用+1.5× 积压导致的发散（作废）；clean 前缀与旧前缀 0–120 s 逐位一致。
2. **VIO base/td-only 的外参/td 初值来自 EuRoC 官方 `sensor.yaml`**（非自估）；自估 R/td/t 是独立离线实验（§3），未回灌 VIO。
3. **平移外参仅探索性**（5.66 cm，z 5.3 cm）；在线 R/t/td 在 mono+IMU 上失败。不要把 `estimated_extrinsic.json` 当作生产标定。
4. **Mi8SE 现有包不能估 td/t**（无连续图像；IMU 虽有动态）；需用户按 REPORT §4.3 采动态包；不能伪造 t/td。
5. ORB-SLAM3 mono-inertial 未运行（可执行未构建）；未做真机 Android VIO；动态标定未实测（用户尚未提供动态数据）。
6. 既有 stereo+IMU 基线（ORB 0.0408 m / VINS stereo 0.2524 m）引自先前 `euroc_eval`，仅作上下文（不同任务/运行参数）；Round3 mono+IMU 0.150–0.161 m 已可作全序列对照，但仍非严格同条件排名。
7. Round3 未跑：ext-only（`estimate_extrinsic=1, estimate_td=0`）、`estimate_extrinsic=2`、ORB-SLAM3 mono-inertial（可执行未构建）、真机 Mi8SE、动态标定实测（用户尚未采动态数据）。
8. Round4 动态采集：消费管线仅在 **EuRoC 模拟 v10 布局** 上验证（640×480 q82@20fps、50Hz IMU、40s；**非真机**）；尚未收到 android-build 实际 v10 导出/模拟器包；真实 Mi8SE 动态数据未采；模拟器采集只能验证格式/QC，不能做真实 R/td；t 仅 oracle GT body 自检，真机需 VIO/米制 body。

*详细分析、公式、错误结构、采集协议、Android 依赖/工时、下一步见 [REPORT.md](REPORT.md)。*

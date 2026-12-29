# mono_vo 2.2 · task-57 报告：动态采集夹具（800 帧 640×480@20fps）host 相机轨迹 + 与 ORB/GT 对照

**日期：** 2026-12-29（task-57；时间盒 30–45 min）　**工作范围：** 仅写 `xunjing/slam-research/mono_vo/`（新 `results_dyncap/`、新脚本/文档）；**未改 Android、未改 vio_calib**（只读其夹具与 ORB 结果）。  
**夹具：** `xunjing/slam-research/vio_calib/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s/`（**SYNTHETIC**：EuRoC MH01 cam0 前 40 s，752×480→640×480 JPEG q82，20 fps，800 帧；IMU 50 Hz；伪 elapsed ns 起点 92,150,000,000,000；**不是真实 Android/Mi8SE 采集**）。  
**GT：** `fixture/body_gt_oracle.tum`（EuRoC GT body `T_wb`，7836 poses，92151.075–92190.25 s；oracle，仅评测/探索） × `T_BS`（EuRoC cam0 `sensor.yaml`）→ `T_wc_gt`。**GT 仅用于评测**；mono_vo 不读 GT。  
**ORB 对照：** 现有 `vio_calib/.../run_50hz_orb/camera_trajectory_tum.txt`（799 poses，640×480 ORB-SLAM3 mono，meta K）。  
**交付摘要：** 给 `mono_vo_cli` 增 `--dataset dyncap`（frames.csv 顺序 + sensor_timestamp_ns + meta K/D，`--assumed-k`/`--fx..`/`--stride` 覆写）；host 轨迹/TUM/配置在 `results_dyncap/`、`results_dyncap/handoff/`；Android v11 说明 `docs/ANDROID_V11_DYNCAP_TRAJ.md`；给 android-build / vio-calib 的 TUM 路径见 §5。

---

## 0. 结论（先看，含不利结果）

1. **meta K（正确缩放 EuRoC K）下 mono_vo 跟踪覆盖率很高**：800 帧全跑，**789/800 poses（98.6% TRACKING，first tracking frame=4，resets=0，init_restarts=0）**，39.75 s 连续，最大帧间隔 0.1 s；mean_proc **9.8 ms**，wall **14.46 s**。与 GT 有重叠的 771 帧（96.4%/800；GT 从 1.075 s 才开始，后 771 帧全部对齐；match/poses 97.7%）。**BA-light（见 §2）794/800（99.2%）、resets=0**。
2. **但旋转精度明显不如 ORB-SLAM3，不能作为手眼 R/td 的主轨迹；ORB 应继续做主路径**：
   - ORB：rotation-anchored 误差 median **0.378°**、p95 0.577°、max 0.633°；RPE 旋转 RMSE **0.04–0.06°**；hand-eye **R_err 0.204°**、td_err **−0.28 ms**、t_err **1.1 cm**；GT 覆盖 97.3%/800。
   - **mono_vo meta K（默认）**：rotation-anchored 误差 median **4.60°**（mean 3.52°，p95 4.72°，max 5.38°，last 4.63°）；RPE 旋转 **median 0.09–0.18°**（中位数小）但 **RMSE 0.96–1.53°**（p95 2.1–4.2°，有 3–4° 尾巴）；hand-eye **R_err 4.34°**、td_err **−3.30 ms**、t_err **21.0 cm**、split-half R 差 8.97°。
   - **mono_vo meta K + light BA**：794/800（99.2%），rotOA median 4.13°/max 8.11°，RPE 0.5 s RMSE 0.89°/median 0.076°，hand-eye R_err **2.66°**、td_err −0.83 ms、t_err 48.9 cm、split half 4.95°；比默认略好（覆盖率/median/R_err）但最大旋转误差 & ATE 更差。
   - **mono_vo meta K + target-features=600**：787/800、1 reset、rotOA median 25.6°、ATE 154 mm，但 hand-eye R_err 1.33°、td_err −1.95 ms、t_err 78.6 cm（相对旋转中位数好、全局/锚定漂移差）→ 不推荐；仅说明“相对旋转增量尚可、轨迹全局不可靠”。
   - **假定的 assumed K（560,560,320,240,D=0）**：覆盖 794/800、0 resets，但 **rotOA median 17.52°、max 24.57°，RPE RMSE 5–7°，ATE 154 mm，hand-eye R_err 17.92°、td_err −9.60 ms、t_err 83.9 cm** → **完全不可用**。**夹具 meta.json 的 camera.intrinsics 本来就是正确缩放 K（390.34/457.30/312.52/248.38 + D），不是 560**；560 是 Android AVD assumed K。**Android/MonoSlamEngine 必须用 meta K（或等效缩放 K）；不能用 assumed 560 跑该夹具。**
   - **降采样（每 2 帧，400 帧 fed，10 fps）**：灾难性失败——仅 106/400 poses（GT 匹配 99 → 12.4%/800），resets 7、init_restarts 24、map 0、rotOA median 23.2°/max 27.0°、ATE 160 mm → **不要降采样；20 fps 全跑**。
3. **对手眼 R/td 的可行性判断（如实）**：
   - mono_vo **能给出连续、高覆盖的相机轨迹**（98.6–99.2%），相对旋转中位数小（0.08–0.18°@0.5–2 s）；但存在 **~4–5° 全局朝向偏移/漂移与 3–4° 相对旋转尾巴**，使 hand-eye R_err 2.66–4.34°、td_err 0.83–3.3 ms、t_err 21–79 cm；**显著差于 ORB（0.204° / 0.28 ms / 1.1 cm）**。
   - 因此：**手眼 R/td 主路径仍用 ORB（或后续 VIO/IMU 融合）；mono_vo meta-K TUM 仅作 coarse fallback / 独立交叉检查**，不能用来替代 ORB 作为“足够准确的手眼旋转轨迹”。若 Android 端只跑 MonoSlamEngine 而没有 ORB，其 R/td 结果预计显著更差（本 host 结果可作上限参考，真机/AVD 未测）。
   - 对采集包本身：**夹具是单目视觉（纯 VO，无 IMU）**；纯单目无米制尺度、朝向漂移；**td（相机-IMU 时延）与 t（杠杆臂）需要 IMU/米制 body 轨迹；host 用 oracle body GT 仅用于验证**，不能当作手机端可得结果。
4. **与 ORB 的差异不是“覆盖”问题**：mono_vo 覆盖与 ORB 相当（98.6% vs 99.9%，GT 覆盖 96.4% vs 97.3%），差在旋转精度（~10×）与位置 Sim3 ATE（57.9 mm vs 6.9 mm；注意 ORB 的 Sim3 scale 3.155 vs mono 0.134，尺度任意仅看对齐后）。**不达 SLAM 级；纯单目 VO 对 40 s 手持 EuRoC 旋转仍漂移。**
5. **最佳 mono_vo 配置**：**meta K + 默认 Euroc preset**（最稳：rotOA max 5.38°、ATE 57.9 mm、0 reset、789 poses、14.5 s）作为 fallback；**可选 light BA**（`--local-ba 1 --ba-window 16 --ba-every 4 --ba-iters 3`）覆盖率 99.2%、R_err 2.66° 更好但 max rot 8.11°/ATE 71.8 mm 更差。**不推荐**：assumed K、stride2、tf600（作为主轨迹）。

---

## 1. mono_vo_cli `--dataset dyncap`（新增）

- 读 `--data-root` 目录：`frames.csv`（列 `frame_index,filename,sensor_timestamp_ns,...`，按行顺序；时间戳用 `sensor_timestamp_ns`，fallback `image_timestamp_ns`；路径 `root/filename`） + `meta.json` 的 `camera.intrinsics`（`fx,fy,cx,cy`, `distortion_coeffs`）与 `camera.width/height`。
- 新 flag：`--assumed-k`（560/560/320/240，D=0）；`--fx/--fy/--cx/--cy` 覆写；`--dist-zero`；`--stride N`；`--meta FILE`；`--frames-csv FILE`。默认用 meta K/D。`--max-frames` 计 fed 帧。
- 预设：`monoVoPresetEuroc()`（2.2.0 默认；与 2.1.0 VO 行为相同；2.2 只多 loop DB/统计）；覆盖 `cfg.camera` 为 meta K；动态物体/BA/reloc/loop 均未启用（纯 VO 默认）。
- 输出（每 run 目录）：`trajectory_tum.txt`、`frames.csv`、`mono_vo_run.json`、`calib_used.json`、`reset_anchors.json`、**`dyncap_run_config.json`**（K/D、stride、fed_frames、TUM 约定、engine 版本）、`run_log.txt`。
- **TUM 约定（重要）**：**标准 TUM 8 列：`timestamp_ns tx ty tz qx qy qz qw`**；时间戳=夹具 `sensor_timestamp_ns`（**ns**；与 ORB `camera_trajectory_tum.txt` 同风格，`calibrate_cam_imu.load_tum` 自动 ns→s）；位姿= **T_wc（camera→world）**，q=**qx qy qz qw**（xyzw）；**只写 TRACKING/pose_valid 帧**。`frames.csv` 的 `t` 仍为秒（既有 mono_vo 约定；含全部 fed 帧状态）；`dyncap_run_config.json` 标明 `tum_timestamp: ns`。consumers 用 `--camera-tum results_dyncap/euroc_fixture_metaK_full/trajectory_tum.txt` 可直接跑（已实测，见 §3）。
- 代码改动：`tools/mono_vo_cli.cpp`（dyncap loader/meta K/flags/config JSON/TUM ns）；**未改 engine**。新脚本 `scripts/evaluate_dyncap.py`（GT/ORB 评测）、`scripts/summarize_dyncap.py`。`results_dyncap/handoff/` 提供 TUM/配置副本。

## 2. Host 运行（EuRoC 夹具 800 帧；WSL；CPU；单次）

| 运行（K / 配置） | fed | poses | GT 匹配/800 | resets | mean_proc | wall | rotOA med/p95/max (°) | RPErot 0.5s RMSE/med (°) | RPErot 1s RMSE/med | pos Sim3 ATE / terminal (mm) |
|---|---:|---:|---:|---:|---:|---:|---|---|---|---|
| **metaK 默认**（推荐 fallback） | 800 | **789 (98.6%)** | 771 (96.4%) | 0 | 9.8 ms | 14.46 s | **4.60 / 4.72 / 5.38** (mean 3.52) | 1.183 / 0.093 | 1.525 / 0.121 | **57.9 / 29.4** |
| metaK + light BA | 800 | **794 (99.2%)** | 776 (97.0%) | 0 | 11.2 ms | 17.05 s | 4.13 / 4.29 / 8.11 (mean 3.45) | 0.894 / 0.076 | 1.238 / 0.095 | 71.8 / 11.1 |
| metaK + tf600 | 800 | 787 (98.4%) | 769 (96.1%) | 1 | 14.6 ms | 19.43 s | 25.63 / 27.15 / 30.43 (mean 17.39) | 1.469 / 0.080 | 3.750 / 0.114 | 153.6 / 87.7 |
| assumed K 560 | 800 | 794 (99.2%) | 776 (97.0%) | 0 | 9.6 ms | 13.76 s | **17.52 / 17.74 / 24.57** (mean 13.44) | 5.002 / 0.303 | 7.249 / 0.406 | 154.4 / 114.8 |
| metaK stride2 (10 fps) | 400 | **106 (26.5% of fed)** | 99 (12.4%) | **7** | 7.5 ms | 6.45 s | 23.20 / 26.00 / 26.95 | 3.137 / 1.293 | 5.792 / 1.932 | 159.7 / 246.6 |
| **ORB-SLAM3（既有）** | 800 | **799 (99.9%)** | 778 (97.3%) | — | — | — | **0.378 / 0.577 / 0.633** (mean 0.294) | **0.041 / 0.000** | **0.046 / 0.000** | **6.9 / 0.8** |

- 评测定义：GT `T_wc_gt = T_wb_gt(body_gt_oracle) × T_BS(cam0)`；GT 200 Hz；est 每 pose 匹配最近 GT（≤0.02 s）；**rotation-anchored**：首匹配帧对齐朝向 `R_ao=Rg0·Re0ᵀ`；**RPE 旋转**：固定 Δt=0.5/1/2 s 的相对旋转误差；**位置 Sim3**：est→GT 匹配相机中心 Umeyama（单目尺度任意；scale meta=0.134、ORB=3.155，不可直接互比）；GT path 7.46 m。ORB 7.47 m。
- 说明：GT 从夹具 1.075 s 才开始，故 `GT 匹配/800` 上限约 97%（ORB 97.3%）；mono_vo 在 GT 覆盖区间内匹配率 97.7%（771/789），与 ORB（778/799→97.4%）相当；**覆盖率不是瓶颈**。
- 失败/降级如实：`stride2` 不行（init 无法收敛：init_restarts 24、resets 7、map 0）；`tf600` 1 次 reset 且最大 gap 0.45 s、朝向漂移大；`assumedK` 覆盖高但几何错→朝向误差 17.5°、t 误差 84 cm；这些都在 `results_dyncap/eval_dyncap.json`/`summary_dyncap.json` 里。

## 3. 手眼 R/td 实测（用 vio_calib 既有 `calibrate_dynamic_capture.py --camera-tum`，oracle body GT；只读 vio_calib、不改它）

- 运行环境：Windows Python（有 scipy；WSL 无 scipy）；`--lag 0.2 --reference-tbs EuRoC cam0 sensor.yaml --body-tum fixture/body_gt_oracle.tum`；输出到 `results_dyncap/handeye_mono_*/`（`result.json/report.md/qc.json`），不改 vio_calib。**oracle body GT 仅用于 t 探索；mono_vo 纯视觉无 IMU/无米制尺度。**
- 对照（ORB 既有 `run_50hz_orb/result.json`）：

| 轨迹来源 | hand-eye pairs | 残差中位 (°) | split-half R 差 (°) | **R_err (°)** | **td_err (ms)** | **t_err (cm)** |
|---|---:|---:|---:|---:|---:|---:|
| **ORB-SLAM3（主路径）** | 292 | 0.067 | 0.13 | **0.204** | **−0.28** | **1.1** |
| mono_vo metaK 默认 | 253 | 0.451 | 8.97 | 4.343 | −3.30 | 21.0 |
| mono_vo metaK + light BA | 281 | 0.309 | 4.95 | 2.663 | −0.83 | 48.9 |
| mono_vo metaK + tf600 | 260 | 0.318 | 2.85 | **1.331** | −1.95 | 78.6 |
| mono_vo assumed K 560 | 269 | 2.739 | 147.99 | 17.916 | −9.60 | 83.9 |

- 解释：mono_vo 的**相对旋转多数时刻不错**（残差中位 0.31–0.45°，tf600 0.318°）→ hand-eye R 误差 1.3–4.3°；但 **split-half 不稳定（2.85–8.97° vs ORB 0.13°）**，且全局朝向 4–25°；td_err 0.8–3.3 ms（ORB 0.28 ms）；t_err 21–79 cm（ORB 1.1 cm，oracle）。→ **mono_vo 目前不适合作为手眼 R/td 主轨迹**；若必须用：默认 metaK 或 light BA 二选一（R_err 4.34°/2.66°、td_err −3.3/−0.83 ms），并明确是粗略/实验性；**不能用 assumed 560**。**这不是手机端可达精度**（合成夹具 + oracle body GT + host CPU）。

## 4. 限制 / 未做
- **合成夹具**（EuRoC MH01 40 s 缩放/压缩）；**非真实 Android/Mi8SE 采集**；`data_origin=synthetic_from_EuRoC_MH01`；`is_real_mobile_capture=false`。不能当作 Mi8SE/手机端精度或动态采集真机结论。
- 仅 800 帧/40 s、单次；无不同场景/多段/重复；纯单目 VO（无 IMU）；GT 只评测（oracle body GT 仅 t 探索）；ORB 对照为既有 640×480 运行（非本次重跑，未改）。
- mono_vo 旋转精度不足（4–5° 锚定、RPE 尾 3–4°、hand-eye R_err 2.7–4.3°）、位置 Sim3 ATE 58–72 mm；**未达 SLAM 级**；不能提供给手眼作主轨迹。
- **未测得**：Android v11/MonoSlamEngine 真机或 AVD 运行（本轮只 host）；手机端耗时/热/内存；手机 assumed K 与 meta K 的实际效果；120 帧短包（本夹具 800 帧）；真实手机采集数据。
- `--stride 2` 失败、tf600 全局差、assumedK 差均如实记录；未做更系统参数 sweep（时间盒）；未改引擎/未在线闭环（与 task-53 一致）；未改 Android/vio_calib。
- TUM 时间戳为 ns（本夹具）；旧 EuRoC/Isaac mono_vo TUM 仍为秒（既有行为未变）；`calibrate_cam_imu.load_tum` 两种都接受。
- 手眼脚本只在 Windows Python（scipy）跑；WSL python3 无 scipy；mono_vo 自身无 scipy 依赖。`handeye_mono_*` 内 `_work` 已删（仅留结果/报告）。

## 5. 产物 / 给 android-build & vio-calib 的交接
- **推荐 fallback 轨迹（meta K 默认，789 poses，R_err 4.343°）**：`results_dyncap/euroc_fixture_metaK_full/trajectory_tum.txt` → 副本 `results_dyncap/handoff/mono_vo_metaK_trajectory_tum.txt`；配置 `results_dyncap/handoff/mono_vo_metaK_run_config.json`；完整 run `results_dyncap/euroc_fixture_metaK_full/`（frames.csv、mono_vo_run.json、calib_used.json、dyncap_run_config.json、run_log.txt）。
- **可选 light BA 轨迹（794 poses，R_err 2.663°）**：`results_dyncap/euroc_fixture_metaK_ba_light/trajectory_tum.txt` → `handoff/mono_vo_ba_light_trajectory_tum.txt`；配置 `handoff/mono_vo_ba_light_run_config.json`。
- 其它：`euroc_fixture_assumedK_full/`（反面证据）、`euroc_fixture_metaK_tf600/`、`euroc_fixture_metaK_stride2/`；`eval_dyncap.json`、`eval_dyncap_log.txt`、`summary_dyncap.json`、`summarize_dyncap_log.txt`；`handeye_mono_*/`（R/td 结果）。
- Android v11 说明：`docs/ANDROID_V11_DYNCAP_TRAJ.md`；结果目录 `results_dyncap/README.md`；主页 `README.md`/`docs/ANDROID_API.md` 已更新。
- 复现：
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
FIX=../vio_calib/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s
./build/mono_vo_cli --dataset dyncap --data-root $FIX --out results_dyncap/euroc_fixture_metaK_full --max-frames 800
./build/mono_vo_cli --dataset dyncap --data-root $FIX --out results_dyncap/euroc_fixture_assumedK_full --max-frames 800 --assumed-k
./build/mono_vo_cli --dataset dyncap --data-root $FIX --out results_dyncap/euroc_fixture_metaK_ba_light --max-frames 800 --local-ba 1 --ba-window 16 --ba-every 4 --ba-iters 3
./build/mono_vo_cli --dataset dyncap --data-root $FIX --out results_dyncap/euroc_fixture_metaK_stride2 --max-frames 400 --stride 2
python3 scripts/evaluate_dyncap.py && python3 scripts/summarize_dyncap.py
# hand-eye (Windows Python with scipy):
python ../vio_calib/scripts/calibrate_dynamic_capture.py --package ../vio_calib/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s.zip \
  --out results_dyncap/handeye_mono_metaK --camera-tum results_dyncap/euroc_fixture_metaK_full/trajectory_tum.txt --lag 0.2 \
  --reference-tbs ../datasets/Euroc/MH_01_easy/mav0/cam0/sensor.yaml --body-tum ../vio_calib/results/dynamic_capture_test/fixture/body_gt_oracle.tum
```
- 关键给 android-build：**K 用 meta K（fx=390.34383, fy=457.296, cx=312.5234, cy=248.375, D=EuRoC）；不要 assumed 560；不要 stride2；全 20 fps 800 帧；MonoSlamEngine 2.1.0 与 host 2.2 默认 VO 相同，无需新 engine；期望覆盖 ~98–99%、resets 0；但旋转误差/手眼 R_err 明显差于 ORB（host R_err 4.34°/2.66° vs 0.204°）→ 手眼主路径仍 ORB，mono_vo 仅 fallback/对照；手机端未测，勿宣称精度。**

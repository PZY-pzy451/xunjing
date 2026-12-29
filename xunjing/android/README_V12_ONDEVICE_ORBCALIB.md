# 寻径 · 单目 SLAM v12.0.0 — 手机端 KLT+essential 相对旋转前端 → 本机标定（R/td/QC；实验）

> **版本 v12.0.0 / versionCode 21（code21）** — 基于 v11.0.0/code20（v11 = v10 采集 + 本机标定；v10 = v8 稳定 + 动态采集）。**v8 仍推荐稳定最新；v9 DeepLab 家庭语义分割不在本分支；v7/v8/v9/v10/v11 artifacts 全冻结未改。**
> **v12 变更**：本机标定全流程主前端从 mono_vo **换成 KLT 相对旋转**（ORB 角点检测 → KLT 亚像素跟踪 → essential 相对旋转 → 鲁棒 SO(3) 旋转平均 → 本机 T_wc → C++ B10 手眼 JNI → 页面 QC）；**mono_vo 保留为 v11 对照/fallback**；**ORB+essential 直接链式相对旋转（iekf task-59）经 host 验证不可用（R_err≈180°/split 8–14°）→ 不集成，仅引用负结果**。**页面 QC 未降阈值**（v12 起 `td CI>12ms`、`residual p90>4°`、split>2° 等计入 fail；v11 中 CI 仅检查级、未进入 fail 列表，本次修正为更严）。
> **本机 KLT 全流程实测结论（API35 AVD，EuRoC 模拟夹具，无 GT）**：800/800 帧 / 800 poses / 0 decode fail；总 **91.4 s**；B10 pairs 304；**residual median 0.479°（≤1° pass）、split-half 2.249°（>2° fail）、td CI 45 ms（>12 ms fail）** → **页面 QC FAIL：`failed_no_calibration`, handeye=null（未输出 R/td）**；C++ raw 仅诊断（Euler [1.03513, −1.09141, −89.8085]°、td −5.0002 ms）。**未 PASS；未降阈值硬过**；相比 v11 mono_vo（split 6.454°、CI 16 ms、pairs 282、796 poses）split 明显改善（6.454→2.249°）、覆盖 800/800，但**仍不足以可信输出 R/td**（且设备端结果比 host 原型 out_klt_124 的 split 0.658°/td −1.466 ms 差，host 原型仍 CI 44 ms）。**物理 Mi 8 SE/真机未测；t_cam_imu 不估；不写标定 profile；设备上不使用 GT。**

## 1. 交付物（`artifacts/v12.0.0-ondevice-orbcalib/`）
- **arm64 APK**：`xunjing-mono-slam-12.0.0-release.apk` — **151,403,383 B**，sha256 `d7f61c462075c5b0ad4815fb36a3ebcec75284311424b54054eb79cc38af2a77`（v11 151,370,601 → **+32,782 B**；含 `libmono_slam.so` 新增 `klt_relrot_jni.cpp` + Java `KltRelRotNative`/v12 页面；v11 全部功能/资产保留，含 C++ B10 `libdyn_calib_jni.so`、v10 采集、v8 家庭检测、仓库旧演示、v7 持久化、A 稠密、近场、v4、动态 mask、日志、BA/reloc；v9 DeepLab 不在）。
- **x86_64 bench**：`benchmark/xunjing-mono-slam-12.0.0-x86_64-bench.apk` — **185,628,088 B**，sha256 `f44ab4c2f77e114bd118a2751a7a6b1d6ae2d97386ed699c301d766b7d2fc8e4`（v11 185,595,320 → +32,768 B）。
- `README_V12_ONDEVICE_ORBCALIB.md`、`verification.json`、`BUILD_INFO.json`、`EVIDENCE_INDEX.md`、`SHA256SUMS.txt`；`device-run/`：7 截图（`v120-01-sessions`、`02-klt-running`、`03-klt-result`、`04-monovo-result`、`05-override-result`、`06-static-selected`、`07-static-fail`）；结果 JSON/TXT：`ondevice_calibration_klt.*`（本机 KLT 全流程）、`ondevice_calibration_full.*`（mono_vo 对照）、`ondevice_calibration_tumoverride.*`（回归）、`ondevice_calibration_static_klt.*`（静止）；`camera_trajectory_tum_ondevice.txt` + `camera_trajectory_tum_klt.txt`（800 行 TUM）；logcat×5；UI XML×7；`v120-meminfo.txt`；`v120-session-final.log`（session 041006，21 行 / ODC 11）；`logs_pulled/`；`ondevice_results/`；`docs_reference/`（`klt_host/` host 原型 TUM+B10 结果、`orb_relrot_negative/` iekf ORB 负结果与根因、B10 文档/validation）；`scripts/`。

## 2. v12 主前端：KLT 相对旋转（`klt_relrot`）
**本机 C++/OpenCV JNI**（`app/src/main/cpp/klt_relrot_jni.cpp`，编入 `libmono_slam.so`；Java `KltRelRotNative.java`；全部纯视觉、无 IMU、无 GT）：
1. Java 顺序解码 JPEG（RGB_565→灰度）→ `nativeStep` 逐帧喂入（native 保留最近 5 帧环形缓冲；最多 1200 帧；用 **meta K/D**：fx=390.34383, fy=457.296, cx=312.5234, cy=248.375, D5）。
2. 每帧 **ORB 角点检测**（仅 detect；nfeatures=800, scale 1.2, levels 8, edge 19, patch 31；不足 30 则 goodFeaturesToTrack 回退）→ 对 **lags 1,2,4 帧** 做 **KLT 直接跟踪**（win 21, levels 4, 30 iter/0.01；forward-backward ≤2.0 px；LK err ≤50）→ 去畸变 → `findEssentialMat` RANSAC **两阈值 1.5 / 2.7 px** 取 inlier 多者 → `recoverPose` → 相对旋转 **R_rel(cam_j←cam_i)**；inliers≥25、角度≤45° 接受为边（avg inliers 425 / avg angle 2.12°）。
3. `nativeFinish`：多 lag 边图 → BFS 链初始化 → **鲁棒 SO(3) 旋转平均**（Huber 1°、3 阶段×100 sweeps；每阶段剔除残差 > max(1.5°, 3×median) 的离群边）→ 800 帧 R_wc（gauge frame0=I；**t=0**，rotation-only）。edge residual 初始 **10.479°** → 最终 **0.346°**（active 1066 / 1195 边）。
4. Java 写标准 TUM（`timestamp_sec tx ty tz qx qy qz qw`，T_wc，秒=绝对 elapsedRealtime；`camera_trajectory_tum_ondevice.txt` 同时保留 `_klt.txt`）→ **C++ B10 JNI**（`DynCalibNative.nativeCalibrateFromStrings`）+ Java `OnDeviceHandEye` 回退/对照 → QC（页面阈值未降）→ 导出 `ondevice_calibration_klt.json/.txt` + `ondevice_results/`。
**UI**：「▶ KLT 相对旋转全流程（主）」（v12 新主按钮）；「▶ mono_vo 全流程（v11 对照/fallback）」；「▶ 仅手眼验证（host TUM）」保留；`frontend=klt_relrot|mono_vo|host_tum_override` 写入 JSON/TUM/日志；失败/QC fail 时 `handeye=null`（`cpp_b10_jni` 仅诊断）。**不估 t、不写 profile**。

## 3. API35 AVD 实测（x86_64 bench，1080×2340，2048MB；EuRoC 夹具 800帧/640×480@20fps + 50Hz IMU，**只 push frames/imu/meta/README，无 GT**）
### A) 本机 KLT 全流程 —— 页面 QC FAIL（未降阈值；未输出 R/td）
- 轨迹：**800/800 帧处理，800 poses（100%），decode_fail=0**；KLT 端到端 **88,529 ms**（avg **110.66 ms/帧**；其中 detect 3,374 ms、KLT+essential 79,061 ms）；B10/Java/导出后 **总 91,420 ms**；attempts 2393、edges 1195、active 1066、fail_essential 1198、fail_klt 0、fail_angle 0；avg inliers 425.1；avg angle 2.1164°；edgeRes 10.479°→0.346°。
- 手眼（C++ B10 主引擎）：pairs **304**；Euler **[1.03513, −1.09141, −89.8085]°**；td **−5.0002 ms**；残差 median **0.478858°** / mean 1.45337° / p90 **3.58838°** / max 34.9888° / <2°=87.5%；**split-half R 差 2.24901°**（half medians 0.41953/0.534019°）；**td 网格 CI [−28,17] = 45 ms**；C++ 核心 qc=warn/ready=true（其 QC 仅为输入子集）。
- Java 对照：split 2.25018°、resid 0.478857°、td −5.0000 ms、pairs 304；**C++ vs Java：R 差 0.000469°、td 差 −0.0002 ms**（两实现一致）。
- **页面 QC（未降阈值）→ FAIL**：`status=failed_no_calibration`、`overall=fail`、`ready_for_R_td=false`、**`handeye=null`**（UI 明示「手眼计算完成但因 QC 失败被隐藏（不输出假 R/td）」）；fails：`handeye.split_half_R_diff_deg: 2.249°（>2°）`、`handeye.td_ci_ms: 45.0 ms（>12 ms）`、`handeye.cross_impl_qc`（Java split 2.250°）；warns：`handeye.residual_p90_deg: 3.588°（>2°）`、`handeye.not_converged`。`cpp_b10_jni` 原始结果仅诊断，**不是标定结果**。
- **与 host 原型对比（同一算法/参数；host WSL OpenCV 4.2）**：out_klt_124：800 poses、edges 1207/active 1091、edgeRes 0.355°、pairs 308、Euler [1.09587,−1.14459,−89.2182]°、td −1.4656 ms、resid median 0.476736° / p90 3.0517° / max 15.70° / <2° 84.4%、split **0.658212°**、CI [−24,20]=44 ms；**host GT 离线对照：R_err≈0.986°、td err≈−1.466 ms**（由 lead/iekf 以 GT 计算，仅 host 原型；**设备上未使用/未读取 GT**）。→ host 原型 split 可达标但 CI 仍 44 ms；**设备端 OpenCV 4.10/CPU/RANSAC 差异使 split 2.249°、td −5.0 ms，更差**；设备实测为准，如实报告，不以 host 数字冒充设备。**页面/README 不宣称真机或设备 R/td 可信**。
- 其他 host 试验（供参考/未采用）：ORB 描述子+essential+SO(3)平均（step1, minInl10）：pairs 293、resid 1.556°、split 5.45°、CI 50 ms；step2 仅 224 poses（camera.fps 5.6 → B10 fail）；KLT lags 2,3,4：resid 0.439°、split 1.21°、CI 44 ms；KLT lags 2,4：split 1.14°、CI 48 ms；KLT 4-only：奇偶链不连通、B10 p90 5.86°；gyro 幅值门控 2.5°：CI 31–32 ms 但 split 2.10–2.36° 变差；homography-polar：R_err≈14.5°/split 10.9°（失败）。**均未达 page 全部门槛（尤其 CI）**。
### B) ORB+essential 直接链式前端（iekf task-59）—— 负结果，不集成
- 覆盖可到 799/799 直连、800 poses（E-inlier 门限+低视差 fallback），但链式漂移：**rotOA median 22.78°/max 49.45°**；B10 **R_err 179.85°**、td +0.679 ms、CI 60 ms、resid 1.598°、split 11.08°、pairs 333 → 失败；step4_egate（0.2s 直连）：rotOA 23.66°/50.20°，**R_err 179.85°**、td −0.060 ms、CI 58 ms、resid 1.305°、split 8.07°、pairs 289 → 失败。step2/短+长 lag rotavg/无畸变/homography 均失败。
- 根因：相邻帧低视差/近纯旋转 → E-inlier 高但 cheirality 0–30、平移方向不可观 → 相对旋转系统过转 1.32–1.41×（累计角 385–411° vs GT 291.5°、ORB-SLAM3 318.2°）→ 链式线性漂移；多 lag SO(3) avg 无法消一致偏差；需 ORB-SLAM3 式全局 BA/地图点。**故 v12 采用 KLT+relative rotation 为主前端；ORB+essential 直链不集成**；其源码/负结果 docs 在 `docs_reference/orb_relrot_negative/`（`ORB_RELROT_FRONTEND.md`、`summary_orb_relrot.json` 等）。
### C) mono_vo 全流程（v11 对照/fallback；v12 build 重测）
- 800 处理 / 796 TRACKING（99.5%）/ first=4 / resets=0；VO **23,747 ms**（avg 26.30 ms；本次 AVD 较慢，v11 同代码 13,934 ms/15.38 ms；仅记录、不作性能对比）；总 26,336 ms；pairs 282；split **6.454°**、td CI 16 ms、resid 0.385° → fails：split、CI、cross-impl（Java 6.481°）→ `failed_no_calibration`、handeye=null；同 v11 结论。**KLT 对比：poses 796→800、split 6.454→2.249°、pairs 282→304、resid 0.385→0.479°、CI 16→45 ms、耗时 26.3→91.4 s；KLT split 改善但仍未过 page QC，未降阈值。**
### D) TUM-override 回归（host ORB TUM 799 poses；仅手眼）
- **PASS（回归保持）**：`status=ok_with_warnings`、overall=warn、ready=true、engine=C++ B10；pairs 292；Euler **[1.36587, −0.0713535, −89.1085]°**、td **−0.28836 ms**、resid median **0.066833°**、split **0.12389°**、CI [−1,1] ms；总 1,864 ms（v11 707 ms；AVD 负载/时序差异；仍 pass）。**仅手眼/回归，不是本机全流程**。
### E) AVD 静态采集（20261229_031555；gyro 全 0）
- **134 ms fail-fast**（首次调用含 JNI/类初始化；v11 34 ms）：`failed_no_calibration`、handeye=null；fail `excitation.gyro: gyro 三轴 std 最大=0.0000 rad/s，p95|g|=0.0000 → 激励不足…无法标定；已跳过 KLT`；未运行 KLT、无 R/td。**无假 R/td**。
- 内存：`v120-meminfo.txt` **PSS 90,827 kB / RSS 138,032 kB**（全部运行后；swap PSS 42,168）；logcat 无 FATAL/OOM；截图 1080×2340。
- 开发/集成记录：host 原型（WSL OpenCV 4.2）调参得 lags 1,2,4、nfeat 800、FB 2px、ransac 1.5/2.7、minInl 25、sweeps 300、huber 1°；随后移植到 Android JNI（OpenCV 4.10）→ 设备实测 800 poses、88.5 s、split 2.249°/CI 45 ms → 页面 FAIL。v12 同时修正页面 QC：`td_ci_ms>12`、`residual_p90>4°`、`residual_median>2°`、`split>2°` 均进入 fails（v11 仅 CI 检查级、未进 fail 列表 → v12 更严，非放宽）。**未降任何阈值。**

## 4. 保留 / 旧 artifacts
- v11 全部功能：本机标定页（session 列表/手眼/override/导出）、v10 动态采集、v8 家庭检测、仓库旧演示、v7 持久化/重定位、A 稠密、近场、v4、动态 mask、日志、BA/reloc、C++ B10 JNI、Java HandEye 均保留；仅新增 KLT 前端/按钮/文案/结果区分。
- **旧 artifacts 全冻结**：v0.2–v4.1 **317/317**、v5 76/76、v5.1 57/57、v6 84/84、v7 75/75、v8 57/57、v9 57/57、v10 65/65、**v11 69/69**；v8/v9/v10/v11 APK+bench sha 未变；v7 APK 未变；research 只读引用/复制（iekf task-59 ORB 负结果、vio_calib B10、host KLT 原型）。

## 5. 未测 / 限制（如实）
- **物理 Mi 8 SE/任何真机未测**；arm64 release 未安装运行（clean 构建+签名/ABI/JNI 符号校验）；API29/1080×2244 未测。
- **本机 KLT 全流程未通过页面 QC**（split 2.249°>2°、td CI 45 ms>12 ms；residual median 0.479° pass、p90 3.588° warn、pairs 304、800 poses；td −5.0 ms）；**未输出可信 R/td**；host 原型 out_klt_124 的 R_err≈0.986°/td err≈−1.466 ms 仅 host+GT 离线，**不是设备实测精度**；设备实际与 host 有差异（OpenCV 版本/CPU/RANSAC/解码），以设备为准。**未 PASS 可信 R/td**。
- ORB+essential 直链（host）失败（R_err≈180°/split 8–14°），未集成；homography-polar 失败；gyro 门控/多 lag 等未改善至 page 全部阈值；未在设备测 mono_vo BA-light/ORB TUM 以外前端；场景仅 EuRoC 模拟夹具（640×480 JPEG q82、50Hz IMU、无 GT push）≠真机。
- 未测：60–120s 标定（上限 1200 帧；仅 800 帧夹具/871 帧静态）；KLT 长时热/多次稳定性；真机相机纹理/运动/滚动快门/曝光；ORB 特征参数/essential 参数在设备上的系统扫参（按 lead 要求停止调参收尾）；t_cam_imu（不估）；不写 profile；不用于在线 SLAM；v8/v9/v10/v11 页面回归（v12 仅回归 override/static/mono_vo；v11 已测其余）。
- 页面 QC 说明：`qc.ready_for_R_td` 通过 required 输入 QC 且页面 fails 为空；v12 KLT 的 split/CI 失败已如实拒绝；不将 `cpp_b10_jni` 原始诊断当标定结果。

## 6. 复现 / 证据
- 证据：`artifacts/v12.0.0-ondevice-orbcalib/device-run/`（4 路径 JSON/TXT、7 截图、KLT TUM 800 行、logcat、UI XML、meminfo、session 041006）；`docs_reference/`；`scripts/`；`verification.json`。
- 复现：安装 bench → fixture 解压到 `calib_dynamic/xunjing_dynamic_calib_synthetic_euroc_40s/`（只 frames/imu/meta/README）→ 更多 → 本机标定 → 选 fixture →「▶ KLT 相对旋转全流程（主）」→ 约 91 s → 页面显示 QC fail/split 2.249/CI 45ms；「▶ mono_vo 全流程」对照；「▶ 仅手眼验证（host TUM）」回归；选 20261229_031555 → KLT 全流程 → 134 ms fail-fast。验证：`python xunjing/android/scripts/finalize-v12-release.py`。
- 后续若要本机可信 R/td：需降低 KLT 旋转误差/CI（更多/更稳特征、跨帧长轨迹、BA/滑窗、或更强前端）；v12 未达标，**不降阈值**，保持“实验级、未真机”。

- **vio-calib v12 设备实测归档**：其 `results/ondevice_calib_cpp/on_device_validation.json` 已新增 **`v12_ondevice_klt`**，并更新 `ANDROID_ONDEVICE_CALIB.md §9.1`、`REPORT.md`、`README.md`（已收 `docs_reference/cpp_b10_*`）。与本文一致：KLT 全流程 pairs 304、Euler [1.03513, −1.09141, −89.8085]°、td −5.0002 ms、resid median 0.478858°/p90 3.58838°、split 2.24901°、td CI 45 ms → 页面 `failed_no_calibration`/`handeye=null`、raw 仅诊断；TUM-override 回归 PASS；AVD 静态 134 ms fail-fast；**B10 核心/.so 未改**（arm64 3a5eb9ad…/x86_64 fb829315…）。可靠性口径：`ready=true` 仅输入 QC；可信须 **split≤~2°、CI≤~12ms、p90≤~4°、median 越小越好（≤0.3–0.4° 佳）**；KLT 0.479°/3.59°/2.25°/45 ms 仍被正确拒绝；要可信本机 R/td 需全局 BA/ORB-SLAM3/VIO 级轨迹或真机好激励；TUM-override 只证手眼+JNI 回归。

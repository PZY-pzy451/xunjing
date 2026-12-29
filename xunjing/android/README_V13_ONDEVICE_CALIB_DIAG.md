# 寻径 · 单目 SLAM v13.0.0 — 手机端标定诊断透明化（QC 失败仍显示「诊断值」，非标定；不降阈值）

> **版本 v13.0.0 / versionCode 22（code22）** — 基于 **v12.0.0/code21**（v12 = KLT+essential 相对旋转主前端 → C++ B10 JNI 手眼/QC；mono_vo 对照；ORB+essential 直链负结果不集成）；v12 基于 v11/v10/v8 稳定栈。**v8 仍推荐稳定最新；v9 DeepLab 语义分割不在本分支；v7/v8/v9/v10/v11/v12 artifacts 全冻结未改（v12 93/93 SHA 校验通过）。**
> **v13 核心变更（仅诊断透明化 + 版本；不改算法、不改阈值）**：本机标定在 **QC 未通过但手眼已算出** 时，不再只显示“隐藏/无 R/td”，而是新增**清晰分隔的「诊断值 · QC 未通过 · 仅供实验；不是标定 / 不写 profile / 未用于 SLAM」块**，显示 **C++ B10 raw** 的 `R_cam_imu` 矩阵/Euler、`td_est_ms`、`td_norm`、td CI、gyro bias、残差（median/mean/p90/max/<2°）、split-half、pairs、converged/iters、失败原因/警告。**JSON 新增 `diagnostic_handeye` 与 `diagnostic_policy`（另含 `policy` 别名）；`handeye` 仍为 `null`、`status=failed_no_calibration`、`ready_for_R_td=false`；TXT 新增 `DIAGNOSTIC HAND-EYE (QC FAILED — EXPERIMENTAL DIAGNOSTIC ONLY; NOT A CALIBRATION RESULT)` 段；诊断值明确不是标定、不写 profile、未用于 SLAM/导航、不可作为可信 R/td 或真机精度。** TUM-override PASS 仍正常输出 `handeye`（无诊断段）；AVD 静态 fail-fast 仍无 handeye/无诊断（未估即无诊断）；**QC 阈值未降**（v12 更严版保留：split>2°、td CI>12ms、resid median>2°、resid p90>4° 等计入 fails）。
> **v13 实测结论（API35 AVD，EuRoC 夹具 800 帧，无 GT）**：KLT 全流程仍 **QC FAIL**（与 v12 同数值/同轨迹：800/800 帧→800 poses；pairs 304；Euler [1.03513,−1.09141,−89.8085]°、td −5.0002ms、resid median 0.478858°/p90 3.58838°、split 2.24901°、td CI [−28,17]=45ms）→ **`handeye=null`、`status=failed_no_calibration`；但页面/JSON/TXT 现在透明显示上述 raw 诊断值并明确标注“非标定”**；`diagnostic_handeye.is_calibration=false`、`should_write_profile=false`、`used_for_slam=false`。**未 PASS、未降阈值、未写 profile、未用于 SLAM；物理 Mi 8 SE/真机未测。**
> **iekf task-61（KLT 设备诊断/长 lag 改进）结论：无达标 patch → 保留 v12 配置（lags 1,2,4、无门控、B10 默认参数），未集成任何算法改动。** host B10 CLI 用设备 TUM 完全复现设备结果（pairs 304、R_err 1.168°、td −5.00ms、CI 45ms、resid 0.479°/3.588°、split 2.249°、converged False）→ QC FAIL 是**纯轨迹质量**，非 B10/Java/时间戳。诊断详见 `docs_reference/klt_diag/REPORT_KLT_DEVICE_DIAG.md`。

## 1. 交付物（`artifacts/v13.0.0-ondevice-calib-diag/`）
- **arm64 APK**：`xunjing-mono-slam-13.0.0-release.apk` — **151,403,369 B**，sha256 `855c31161861b603581c23123a0c773d7800f0a483c7ba036ea29df66d56c942`（12.0.0/code21 → **13.0.0/code22**；v12 151,403,383 → **−14 B**，仅 Java UI/JSON/TXT/版本文案变化，算法/JNI 未改；v2+v3 签名；arm64-v8a；minSdk26/targetSdk35）。
- **x86_64 bench**：`benchmark/xunjing-mono-slam-13.0.0-x86_64-bench.apk` — **185,628,101 B**，sha256 `c7358d608d40839dbc8b555cceef6d4a7afa7dfea26eb1221e9abaaaf7890194`（v12 185,628,088 → **+13 B**；`13.0.0-x86_64-bench`/code22）。
- `README_V13_ONDEVICE_CALIB_DIAG.md`、`verification.json`（**PASS 61/61**）、`BUILD_INFO.json`、`EVIDENCE_INDEX.md`、`SHA256SUMS.txt`。
- `device-run/`：**9 截图**（`v130-01-sessions.png`、`02-klt-running.png`、`03-klt-result-top.png`、**`04-klt-diagnostic-header.png`**（诊断值大标题+R 矩阵/Euler/td/CI/bias/残差/split/pairs/失败原因）、**`04b-klt-diagnostic-end.png`**（诊断结束条+失败原因/警告/耗时/导出路径）、`05-override-result.png`（正常 handeye，无诊断块）、`06-static-selected.png`、`07-static-fail.png`（无诊断块））；结果 `ondevice_calibration_klt.json/.txt`（QC FAIL + diagnostic）、`ondevice_calibration_tumoverride.json/.txt`（PASS handeye、无诊断）、`ondevice_calibration_static_klt.json/.txt`（fail-fast、无诊断）；`camera_trajectory_tum_klt.txt`（800 行 KLT TUM）；logcat×5；UI XML×?；`v130-meminfo.txt`；`v130-session-final.log`（session 042541，18 行/ODC 8）；`logs_pulled/`；`ondevice_results/`；`docs_reference/`（v12 版 B10/ORB/KLT host 归档 + **`klt_diag/` iekf task-61 报告/summary/diagnosis**）；`scripts/`。

## 2. v13 诊断透明化（页面 / JSON / TXT 三处一致；阈值与可信口径不变）
### 页面（`OnDeviceCalibActivity`）
- **QC FAIL 且 C++ raw 手眼存在**：`buildUiSummary` 在轨迹/手眼引擎/一致性之后追加**独立分隔块**：
  ```
  ════════════════ 诊断值 · QC 未通过 · 仅供实验 ════════════════
  ⚠ 这不是标定结果：QC 未通过；未写 calibration profile；未用于 SLAM/导航；不可作为可信 R/td 或真机精度。handeye=null、status=failed；阈值未降。以下 C++ B10 raw 数值仅用于排障/调参。
  R_cam_imu（cam←imu, p_cam=R_CI·p_imu）Euler xyz (deg)：[1.035, -1.091, -89.809]
    [ 0.003342  0.999830 -0.018129]
    [-0.999813  0.003686  0.018984]
    [ 0.019048  0.018062  0.999655]
  td = -5.000 ms（t_imu=t_cam+td；角速度模长交叉检查 -22.00 ms；td 网格启发式 CI [-28, 17] → span 45.0 ms）
  gyro bias = [-0.00380, 0.03398, 0.07949] rad/s（静止窗初值 [-0.00331, 0.02054, 0.07943]）
  pairs=304 · 残差中位/均值/p90/max = 0.479 / 1.453 / 3.588 / 34.989° · <2°=87.5%
  分半 R 差 = 2.249°（half medians 0.420 / 0.534°） · converged=false · iters=13 · lag_s=0.2
  失败原因见下；诊断值不是标定结果、不写 profile、未用于 SLAM；仅 TUM-override PASS 才输出正常 handeye。
  ════════════════ 诊断值结束（非标定；不写 profile）════════════════
  ```
  随后仍是「失败原因 / 警告 / 耗时 / 导出 JSON/TXT」。状态栏标题改为「完成：QC 未通过 / 不可标定；下方仅显示诊断值（非标定/未写 profile）」。旧文案“因 QC 失败被隐藏”不再使用（除非无 raw 诊断可显）。
  证据：`v130-04-klt-diagnostic-header.png`、`v130-04b-klt-diagnostic-end.png`、`v130-ui-klt-diagnostic-header-0.xml`。
- **TUM-override PASS**：照常显示正常 `R_cam_imu` 矩阵/Euler/td/CI/bias/残差/split/pairs 与 `ready_for_R_td=true`；**无诊断块**（`v130-05-override-result.png` / UI XML 无 `════════════════ 诊断值` 横幅，含 Euler [1.366, -0.071, -89.109]）。
- **AVD 静态 fail-fast**：`excitation.gyro 0.0000` → 未估 → `handeye=null`、`diagnostic_handeye=null`；**页面无诊断块**（`v130-07-static-fail.png`）。
- **mono_vo 对照**（若运行）同样适用（QC FAIL 有 raw → 诊断块）；v13 未重跑 mono_vo（v12 结果归档于 `v12.../device-run`；v13 保留按钮/路径）。
### JSON（`ondevice_calibration_klt.json` / `..._tumoverride.json` / `..._static_klt.json`）
- `handeye`：**仍为 `null`**（QC FAIL / static）；仅 PASS（override）为非 null 正常运行输出。
- **`diagnostic_handeye`**（仅在 `!ready && he.ok` 时非 null；否则 `null`）：`available=true`、`is_calibration=false`、`should_write_profile=false`、`used_for_slam=false`、`trusted_for_R_td=false`、`label="诊断值 · QC 未通过 · 仅供实验；不是标定结果 / 不写 profile / 未用于 SLAM"`、`status="diagnostic_only_qc_failed"`、`qc_overall="fail"`、`source="C++ B10 raw (cpp_b10_jni.handeye) — diagnostic only; handeye remains null"`、`engine="vio_calib C++ B10 dyn_calib_jni (raw)"`、`note`、`fail_reasons`、`warnings`、以及 C++ raw 字段：`R_cam_imu`、`R_cam_imu_euler_xyz_deg`、`R_cam_imu_quat_xyzw`、`td_est_ms`、`td_norm_est_ms`、`td_grid_heuristic_ci_ms`、`td_ci_span_ms`、`gyro_bias_est_rad_s`、`static_bias_init_rad_s`、`residuals_deg{median,mean,p90,max,frac_lt_2deg}`、`split_half{R_diff_deg,half_medians_deg,td_grid_span_ms}`、`n_pairs`、`lag_s`、`converged`、`iterations`、`final_robust_cost`、`td_convention`、`R_convention`。Java fallback raw 仅在 C++ raw 缺失时回退（本轮为 C++ raw）。
- **`diagnostic_policy`**（与 **`policy`** 同内容，恒在）：`schema="xunjing.ondevice.diagnostic_policy.v1"`、`version="13.0.0"`、`thresholds_unchanged=true`、`handeye_field`（“QC 失败/blocked 时恒 null；仅 accepted 非 null”）、`diagnostic_handeye_field`（“仅透明/排障用；从不是标定结果”）、`is_calibration=false`、`write_profile=false`、`used_for_slam=false`、`trusted_R_td=false`、`display_banner`、`trusted_rule`（可信仅 `handeye != null`：split≤~2°、CI≤~12ms、median≤~2°（pass≤1°；≤0.3–0.4° 佳）、p90≤~4°、pairs≥30、REALTIME、激励；仅 AVD/夹具、真机未测）、`note`。
- `handeye_blocked_by_qc` 更新为说明 `handeye=null per policy; raw values (NOT a calibration) shown in diagnostic_handeye for experimental transparency only`。`limitations` 增加 v13 诊断透明化条款；`status`、`fail_reasons`、`warnings`、`qc` 不变。
### TXT（`ondevice_calibration_klt.txt` 等）
- `handeye: null (not calibrated; QC failed / blocked; see fails)` 后新增：
  ```
  ===== DIAGNOSTIC HAND-EYE (QC FAILED — EXPERIMENTAL DIAGNOSTIC ONLY; NOT A CALIBRATION RESULT) =====
  NOT a calibration result; NOT written to calibration profile; NOT used for SLAM/navigation; NOT trustworthy R/td or real-device accuracy; handeye=null; status=failed_no_calibration; thresholds unchanged. Raw values are shown for transparency/debug only.
  source: C++ B10 raw (cpp_b10_jni.handeye) — diagnostic only; handeye remains null
  engine: vio_calib C++ B10 dyn_calib_jni (raw)
  label: 诊断值 · QC 未通过 · 仅供实验；不是标定结果 / 不写 profile / 未用于 SLAM
  R_cam_imu (cam<-imu; p_cam=R_CI*p_imu) [DIAGNOSTIC ONLY]: ... 3x3 ...
  Euler xyz (deg): 1.0351 -1.0914 -89.8085
  td_est_ms: -5.0002 / td_norm_est_ms: -22.0000 / td_grid_ci_ms: -28.0 .. 17.0 (span 45.0 ms)
  gyro_bias_est_rad_s / static_bias_init_rad_s / n_pairs 304 / residuals_deg ... / split_half_R_diff_deg: 2.2490 / converged: false iterations: 13 lag_s: 0.2 / fail_reasons ...
  ===== END DIAGNOSTIC HAND-EYE (not a calibration result; no profile written; not used for SLAM; handeye=null) =====
  ```
- 正常 `handeye` 块（override）仍按旧格式；static 无诊断段（`handeye: null`）；override TXT 无 `DIAGNOSTIC HAND-EYE`。
- **未写 profile、未用于 SLAM**：本版本只增加显示/导出字段，不新增任何 profile 写入或 SLAM 读取路径；`diagnostic_handeye` 不参与任何标定/导航计算。

## 3. API35 AVD 实测（x86_64 bench；EuRoC 夹具 800 帧/640×480@20fps + 50Hz IMU；**无 GT push/读取**）
### A) 本机 KLT 全流程（主前端，与 v12 同算法/参数：lags 1,2,4、nfeat 800、FB 2.0、RANSAC 1.5/2.7、minInl 25、sweeps 300、huber 1°）→ **QC FAIL + 诊断值透明显示**
- 轨迹：**800/800 帧→800 poses（100%）**、decode_fail 0；KLT 端到端 **91,138 ms**（avg **113.9 ms/帧**；detect 3,334.77 ms、KLT+essential 82,126.04 ms）；总 **93,789 ms**（B10/Java/导出后）；attempts 2393、edges 1195、active 1066、fail_essential 1198、avg inliers 425.1、avg angle 2.1164°、edgeRes 10.479°→0.346°。（与 v12 同轨迹/同统计；耗时 v12 88,529 ms→v13 91,138 ms 为 AVD 运行波动，非代码变化。）
- C++ B10 raw（现作为**诊断值**显示；**非标定结果**）：pairs **304**；Euler **[1.03513, −1.09141, −89.8085]°**；R 矩阵见 §2；td **−5.0002 ms**；td_norm −22 ms；td CI **[−28,17] → span 45 ms**；gyro bias **[−0.00379578, 0.03398433, 0.07949239]** rad/s（静止窗初值 [−0.00330914, 0.02053903, 0.07943342]）；残差 median **0.478858°** / mean 1.45337° / p90 **3.58838°** / max 34.9888° / <2° 87.5%；split-half **2.24901°**（half 0.41953/0.534019°）；converged **false**、iters 13、lag_s 0.2、final_robust_cost 0.00069543179。C++ vs Java：R 差 0.000469°、td 差 −0.0002 ms、pairs 304/304。
- **页面 QC 仍 FAIL（阈值未降；v12 更严版保留）**：fails = `handeye.split_half_R_diff_deg: 2.249° (>2°)`、`handeye.td_ci_ms: 45.0 ms (>12 ms)`、`handeye.cross_impl_qc`（Java split 2.250°）；warns = `handeye.residual_p90_deg: 3.588°`、`handeye.not_converged` → `status=failed_no_calibration`、`overall=fail`、`ready_for_R_td=false`、**`handeye=null`**；`diagnostic_handeye` 非 null（`is_calibration=false` 等）；`handeye_blocked_by_qc` 保留说明。**未 PASS、未输出可信 R/td；诊断值仅透明/排障，不可当真机精度、不写 profile、未用于 SLAM。**
- 截图证据：`v130-04-klt-diagnostic-header.png`（诊断值横幅/警示/矩阵/Euler/td/CI/bias/残差/split/pairs；上方可见 `failed_no_calibration`/`ready_for_R_td=false`）、`v130-04b-klt-diagnostic-end.png`（诊断结束条 + 失败原因/警告/耗时/导出路径）、`v130-03-klt-result-top.png`（页面顶部）、`v130-02-klt-running.png`。UI XML 验证：KLT 结果节点含 `════════════════ 诊断值 · QC 未通过 · 仅供实验` 与 `诊断值结束（非标定；不写 profile）`；override/static 结果节点**无**该横幅。
### B) TUM-override 回归（host ORB TUM 799 poses；仅手眼；v13 重测）
- **PASS（保持）**：`status=ok_with_warnings`、overall=warn、ready=true、**`handeye` 正常非 null**、**`diagnostic_handeye=null`**；pairs 292；Euler [1.36587, −0.0713535, −89.1085]°、td −0.28836 ms、resid median 0.066833°、split 0.12389°、CI [−1,1] ms；总 **1,744 ms**；TXT 无 `DIAGNOSTIC HAND-EYE` 段；页面无诊断块（`v130-05-override-result.png`）。`TUM-override 仅手眼验证/回归，不是本机全流程，不冒充真机精度。
### C) AVD 静态采集（20261229_031555；gyro 全 0）
- **119 ms fail-fast**：`status=failed_no_calibration`、overall=fail、ready=false、`handeye=null`、**`diagnostic_handeye=null`**（无估→无诊断）；fail `excitation.gyro: … std 最大=0.0000 rad/s，p95|g|=0.0000 → 激励不足…无法标定；已跳过 KLT`；页面无诊断块、无 Euler；TXT 无 DIAGNOSTIC 段（`v130-07-static-fail.png`、UI XML）。`diagnostic_policy` 仍存在（说明口径）。
### D) 资源/日志
- 内存（全部运行后，`v130-meminfo.txt`）：**PSS 95,328 kB / RSS 174,828 kB**（swap PSS 11,986）；logcat 无 FATAL/OOM/`ODC_PIPELINE_FAIL`；截图 1080×2340；session `20261229_042541`（18 行/ODC 8：KLT processed、ODC_KLT diag_only、static ODC_KLT、ODC_TUMOVR）。
- 日志：`ODC_KLT status=failed_no_calibration ready=false overall=fail ... pairs=304 total_ms=93789 diag_only=1 diag_euler=1.035,-1.091,-89.809 diag_td_ms=-5.000 diag_ci_ms=45.0 diag_res_med=0.479 diag_split_R=2.249 (DIAGNOSTIC ONLY; not calibration; handeye=null) fails=3`；`ODC_TUMOVR status=ok_with_warnings ready=true ... pairs=292 total_ms=1744 R_euler=1.366,-0.071,-89.109 td_ms=-0.288 res_med=0.067 split_R=0.124 fails=0`；static `ODC_KLT ... poses=0 pairs=-1 total_ms=119 fails=1`。
- v13 未重跑 mono_vo（v12 归档：800 处理/796 TRACKING、VO 23,747 ms、pairs 282、split 6.454°、CI 16 ms → FAIL）；v13 保留 mono_vo 按钮与代码路径；KLT 对比结论同 v12（改善 split 6.454→2.249°/覆盖 796→800，但仍 FAIL）。

## 4. iekf task-61 设备 KLT 诊断（无达标 patch → 保留 v12 配置；不降阈值）
归档：`docs_reference/klt_diag/{REPORT_KLT_DEVICE_DIAG.md,summary_klt_diag.json,diagnosis_klt.json,README.md}`。要点：
- **不是 B10/Java/时间戳问题**：host B10 CLI 用**设备 TUM** 完整复现设备结果：pairs 304、**R_err 1.168°、td −5.00 ms、CI 45 ms、resid med 0.479°/p90 3.588°、split 2.249°、converged False**（与 v13/v12 `ondevice_calibration_klt.json` 逐项一致）→ 纯轨迹质量。
- 设备 KLT vs host out_klt_124：rotOA **27.30° vs 28.50°**；RPE0.2 RMSE **2.48° vs 1.84°**；RPE0.5 4.15° vs 3.00°；累计相对角比 2.04× vs 1.83×；设备-vs-host 朝向差 median **29.8°**/p95 **52.5°**/max **57.1°**；设备末 5 帧四元数重复（held）、host 末 2 帧 held。**设备 KLT 更抖+轨迹分叉 → split 2.249° vs 0.658°、td −5.0 vs −1.47 ms、不收敛。**
- 幅值：GT 累计角 291.5°、ORB-SLAM3 318.2°、设备 594.4°、host 533°；但 gyro 积分总角≈344°（去 bias）、0.2s 相机/gyro 幅度比≈0.99 → **不是统一角度过转**；KLT angle-sum 1.8–2× 来自每步 ~0.2–0.3° 高频抖动；`s` 缩放（0.45–0.75）实测无效/有害（td 崩、R_err 1.4–3.5°）。
- 有限改进（均未达 page 全部阈值）：B10 `f_scale_rad=0.005/0.002`（合法 B10 参数，未改默认）→ 设备 R_err 1.168→0.757 / td −5.0→−3.81 / CI 45→36 ms / split 2.024° / converged True，仍缺 split/CI/resid；gyro 门控 KLT g10+f.002：R_err 0.362°、td −0.34 ms、split 0.725°、resid 0.438°、CI **29 ms**；g25+f.002：split 1.756°、resid 0.419°、p90 1.687°、CI **24 ms** → 均仅 CI 与 resid(略>0.4°) 未达；长 lag 1,2,4,8 更差（CI 37–41、res .54）；lag 0.1–0.5 扫描 CI 42–60；**CI≤12ms 无一配置达到（最低 24 ms）**；同数据 ORB-SLAM3 CI=2 ms（rotOA 0.38°/RPE0.2 0.04°）；td-max=10 截断 CI 到 20 ms 属边界截断，不采用。**→ 保留 v12 配置（lags 1,2,4、无门控、B10 默认参数）；不降阈值、不截断 td 范围、未改 Android 算法。**
- 下一方向：降低旋转抖动/漂移至近 ORB 水平（gyro 轴向+时延约束/VIO/IMU-aided、全局 BA/关键帧优化、设备 ORB-SLAM3 式前端）；或先对齐设备/host KLT 每帧边缘/内点统计；CI 启发式/激励可研究但**不得降阈值**。

## 5. 旧 artifacts / 保留
- **旧 artifacts 全冻结**：v0.2–v4.1 **317/317**、v5 76/76、v5.1 57/57、v6 84/84、v7 75/75、v8 57/57、v9 57/57、v10 65/65、v11 69/69、**v12 93/93**；v8/v9/v10/v11/v12 APK+bench sha 未变；v8 仍推荐稳定最新；v9 DeepLab 不在 v13。
- 保留：v12 KLT 前端（算法/参数未改）、mono_vo 对照、host TUM override、C++ B10 JNI（`libdyn_calib_jni.so` 未改，sha 3a5eb9ad…/fb829315…）、Java HandEye、v11 本机标定页、v10 采集、v8 家庭检测、仓库旧演示、v7 持久化、A 稠密、近场、v4、动态 mask、日志、BA/reloc；ORB+essential 直链负结果未集成（docs_reference 归档）。`diagnostic_handeye` 不参与任何标定/导航/写 profile 路径。

## 6. 未测 / 限制（如实）
- **物理 Mi 8 SE/任何真机未测**；arm64 release 未安装运行（clean 构建+签名/ABI/JNI 符号校验）；API29/1080×2244 未测。
- **KLT 全流程未 PASS**（split 2.249°>2°、td CI 45 ms>12 ms、td −5.0 ms；resid median 0.479° pass、p90 3.588° warn；pairs 304；800 poses）→ **未输出可信 R/td；`diagnostic_handeye` 仅诊断、非标定、不可当真机精度；未写 profile、未用于 SLAM**；host 原型 out_klt_124 的 R_err≈0.986°/td err≈−1.466 ms 仅 host+GT 离线（非设备精度）；设备无 GT。
- iekf task-61 的 f_scale/gate/long-lag 均为 host 评估，**未集成**（无达标 patch；CI 最低 24 ms）；未实施 VIO/BA/ORB-SLAM3 轨迹改进；未做真机/长时热/多场景测试；v13 仅重测 KLT 全流程、AVD 静态、TUM override；**未重跑 mono_vo**（v12 结果归档）；未重走 v8–v11 页面；t_cam_imu 不估；不写 profile；场景仅 EuRoC 模拟夹具。
- 诊断透明化边界：诊断值来自 C++ B10 raw（与设备日志/JSON/TXT/页面一致，C++ vs Java R 差 0.000469°）；页面诊断块仅当 `!ready && he.ok`；无估（static）不显示；诊断块不改变 `handeye=null`/`status=failed`/`overall=fail`/`ready=false`；不改变 QC 阈值/可信口径。

## 7. 复现 / 证据
- 复现：安装 bench → fixture 解压到 `calib_dynamic/xunjing_dynamic_calib_synthetic_euroc_40s/`（只 frames/imu/meta/README，无 GT）→ 更多 → 本机标定 → 选 fixture →「▶ KLT 相对旋转全流程（主）」→ 约 94 s → 页面 `failed_no_calibration` + 下方「诊断值 · QC 未通过 · 仅供实验」块（截图 04/04b）；JSON `diagnostic_handeye`/`diagnostic_policy`、`handeye=null`；TXT DIAGNOSTIC 段；选 20261229_031555 → KLT → 119 ms fail-fast 无诊断；「▶ 仅手眼验证（host TUM）」→ PASS 正常 handeye 无诊断。验证：`python xunjing/android/scripts/finalize-v13-release.py`（PASS 63/63）。
- 证据：`artifacts/v13.0.0-ondevice-calib-diag/device-run/`、`docs_reference/klt_diag/`、`scripts/`、`verification.json`。

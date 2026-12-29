# task-61 报告：v12 设备 KLT 轨迹诊断 + 长 lag / 加权 / 异常帧过滤 / 相对旋转缩放 有限改进

**日期：** 2026-12-29（task-61；时间盒 40–55 min）　**范围：** 只写 `vio_calib/klt_diag/`、`vio_calib/results/klt_diag/`、`vio_calib/docs/`；**未改 Android**、未改其他 vio_calib 结果/脚本；读取设备 TUM 与 android host 原型（只读）。
**结论（先看）：** 
1. **设备 QC 失败 = 纯轨迹质量问题，不是 B10/Java/时间戳问题**：host `dyn_calib_cli` 对**设备 TUM** 复跑 → **pairs 304、R_err 1.168°、td −5.00 ms、CI 45 ms、resid med 0.479°、p90 3.588°、split 2.249°、converged=false**，与设备 `ondevice_calibration_klt.json` **逐项一致**（device split 2.249/CI 45/td −5.0/resid .479/p90 3.588/not_converged）。→ 设备 Java/B10 输入/timestamp 无问题。
2. **设备 KLT 轨迹与 host KLT 原型差异很大**：同为 800 poses/778 GT-matched；设备 rotOA 27.30° vs host 28.50°（都严重漂移），但设备 RPE0.2 RMSE **2.48°** vs host **1.84°**、RPE0.5 4.15° vs 3.00°、角度和比 2.04× vs 1.83×；设备 vs host 逐帧朝向差 median **29.8°**、p95 52.5°、max **57.1°**（t=92170.55）→ 设备 KLT 噪声/漂移更大且轨迹分叉 → split 2.249°（host .658°）、td −5.0 ms（host −1.47）、B10 不收敛。设备 TUM 末 5 帧（92189.75–99）四元数完全相同（held/冻结）；host 末 2 帧同样。
3. **相对旋转“过转”是高频抖动叠加，不是统一角度倍率**：GT 累计相对角 291.5°（778 步）、ORB-SLAM3 318.2°、设备 594.4°（2.04×）、host 533°（1.83×）；但**陀螺积分总角（去 static bias）≈344°**、0.2 s 相机/陀螺幅度比 ≈0.99 → 真实角幅与陀螺一致；KLT 的 angle-sum 被每步 ~0.2–0.3° 抖动放大（RPE0.2 中位仅 .14° 但 RMSE 1.84–2.48°）。**按 lead 建议试 s=0.45–0.75 缩放相对旋转 → 无效/有害**：rotOA 仅降到 18–22°，B10 崩溃（td 漂移 −8…−134 ms、pairs 159–250、R_err 1.4–3.5°）→ 不要缩放。
4. **有限改进最好结果（仍不达标）**：B10 **`f_scale_rad` 0.02→0.002–0.005** + **gyro 幅值门控 KLT**（android host 既有 g 变种）显著改善 R/td/split/p90，但 **CI 最低 24–25 ms（目标 ≤12）与 resid med 最低 0.419°（目标 <0.4）未达**；**无任何配置达 page 阈值 → 保留 v12；不降 QC 阈值；不把 td-max 截断当修复**。详见 §4。
5. **CI≤12 的瓶颈在轨迹质量**：ORB-SLAM3（rotOA 0.38°、RPE0.2 0.04°）在同一数据上 **CI=2 ms**；KLT 轨迹 rotOA 21–30°、RPE0.2 1.4–2.5° → CI 24–60 ms。**下一方向：降低旋转抖动/漂移（gyro 幅值/轴向约束、VIO/BA、关键帧优化或设备 ORB-SLAM3 式前端）**；B10 CI 启发式（td 网格 5% cost 宽度）本身对轨迹噪声敏感，不建议改阈值/截断 td 范围。

---

## 1. 输入与文件
- **设备 TUM**：`xunjing/android/artifacts/v12.0.0-ondevice-orbcalib/device-run/camera_trajectory_tum_klt.txt`（800 poses；标准 TUM 秒/t=0/T_wc；末段 held；设备 B10：`ondevice_calibration_klt.json`）。
- **host KLT 原型**：`xunjing/android/build-logs/slam-12.0.0-ondevice-orbcalib/out_klt_124/traj_klt.txt`（B10 host: R_err .986°、td −1.466ms、split .658°、CI 44ms、resid .477°、p90 3.05°、pairs 308、converged）；其他变体 `out_klt_234`（split 1.21、CI 44、td −.59、resid .439、p90 2.60）、`out_klt_g124_25`（split 2.102、CI 31、td +.59、resid .431、p90 1.69）、`out_klt_g234_25`（split 2.358、CI 32、resid .422、p90 1.75）等；host KLT 源 `klt_relrot_avg.cpp`（只读）。
- **ORB-SLAM3 参考**：`vio_calib/results/dynamic_capture_test/run_50hz_orb/camera_trajectory_tum.txt`（799 poses；rotOA 0.378°、RPE0.2 0.040°、CI 2ms、R_err .202°、split .124°）。
- **GT**：`fixture/body_gt_oracle.tum`（EuRoC body T_wb）× EuRoC cam0 `T_BS` → T_wc；**GT 仅离线评测**。
- **B10 host**：`vio_calib/cpp/build_host/dyn_calib_cli --traj <tum> --imu fixture/imu.csv --meta fixture/meta.json --out <dir>`（默认 lag 0.2s、td ±30ms/1ms、f_scale_rad .02）。本任务**未改 B10 源码/阈值**；只调用其参数做有限实验。

## 2. 设备 B10 复现（host CLI 跑设备 TUM）
| 项 | 设备 `ondevice_calibration_klt.json` | host B10 CLI on 设备 TUM |
|---|---|---|
| status / overall | failed_no_calibration / fail；handeye=null | 输入正常；B10 ok，但 split/CI 不达标 |
| pairs | 304 | **304** |
| split_half R_diff | **2.249°** | **2.249°** |
| td CI | **45 ms** | **45 ms**（[−?] 宽度 45） |
| td_est | **−5.0 ms** | **−5.00 ms** |
| resid median / p90 | .479° / 3.588° | **.479° / 3.588°** |
| converged | false（not_converged） | **false** |
| R_err (GT T_BS) | 未出 R（QC fail） | **1.168°**（仅评测） |
→ **完全复现**；device 失败不是 B10/输入/时钟/Java 差异。

## 3. 轨迹诊断（GT 只评测）
| 轨迹 | poses | rotOA med/p95/max (°) | RPE0.2 RMSE/med (°) | RPE0.5 RMSE (°) | 累计相对角 (est/GT) | 比 |
|---|---:|---|---:|---:|---|---:|
| **设备 v12 KLT** | 800 | 27.30 / 28.12 / 28.97 | **2.48** / 0.19 | **4.15** | 594.4 / 291.5° | **2.04×** |
| host KLT 124 | 800 | 28.50 / 35.25 / 37.08 | 1.84 / 0.14 | 3.00 | 532.9 / 291.5° | 1.83× |
| host KLT g124_25（gyro 门控） | 800 | 21.74 / 22.27 / 23.54 | 1.43 / 0.12 | 2.23 | 465.8 / 291.5° | 1.60× |
| host KLT g10（本次 gate sweep） | 800 | 28.49 / — / 32.06 | 1.67 / — | — | — / 291.5° | 1.69× |
| **ORB-SLAM3** | 799 | **0.38 / 0.58 / 0.63** | **0.04** / 0 | **0.04** | 318.2 / 291.5° | 1.09× |
- 设备 vs host KLT124：朝向差 median **29.8°**、p95 52.5°、max **57.1°**（t=92170.55）、末 52.1°；设备 KLT 的局部噪声明显更大（RPE0.2 2.48 vs 1.84）+ 轨迹分叉 → B10 split 不稳/不收敛/td −5ms。
- **总陀螺角（去 static bias≈(−.003,.021,.080)）≈343.8°**（bias 取尾 10s 均值；B10 ORB bias 同值）→ 真实总旋转 ~330–344°；GT 291.5°、ORB 318°（1.09×）、KLT angle-sum 533/594° 是**每步角度绝对值累加**，含高频抖动（jitter）。0.2 s 相机/陀螺幅度比 ≈0.99 → 无统一过转。故 lead 的 s 缩放假设经实测**不成立**（§4.4）。

## 4. 有限改进实验（host B10；GT 仅算 R_err）
目标：R_err<1.5°、|td_err|<1ms、split<2°、**CI≤12ms**、resid med<0.4°、p90<4°（不降阈值）。
### 4.1 B10 `f_scale_rad`（0.02→0.002–0.005；soft_l1 鲁棒尺度，合法 B10 参数）
| 轨迹 | f | R_err° | td err ms | CI ms | resid med° | p90° | split° | conv | 达标项 |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| host 124 | .005 | .556 | −.82 | 34 | .463 | 3.071 | .804 | T | R/td/split/p90；缺 CI、resid |
| host 124 | .002 | **.319** | −.81 | 32 | .456 | 3.076 | .905 | T | 同上 |
| host g124_25 | .005 | .833 | +.62 | 25 | .423 | 1.691 | 1.761 | T | 缺 CI、resid |
| **host g124_25** | **.002** | **.598** | **+.48** | **24** | **.419** | **1.687** | **1.756** | T | **缺 CI（24）、resid 略>0.4** |
| **host g10**（本次 gate 10°） | **.002** | **.362** | **−.34** | **29** | **.438** | **2.780** | **.725** | T | **缺 CI（29）、resid 略>0.4** |
| device v12 | .005 | .757 | −3.81 | 36 | .468 | 3.609 | 2.024 | T | R/RPE?；缺 td、CI、split、resid |
| device v12 lag .25 | .005 | .884 | −4.26 | 35 | .530 | 3.795 | **1.818** | T | split/p90/R；缺 td、CI、resid |
→ f_scale 越小 → R_err、td_err、CI 改善、device 收敛；但 CI 下限 ~24–25ms、resid 下限 ~.419° → **仍 FAIL**。
### 4.2 B10 `--lag`（0.10–0.50s）
- device：CI 44–60ms、split 2.11–3.51°、td −5.2…−8.7ms；lag 0.25 split 2.109 / td −5.22 / CI 44；无达标。
- host 124：CI 42–60ms、R_err .82–1.12°、split .61–1.88°；lag 0.25 R .876/td −1.47/CI 43/split .610；**CI 无改善**。
### 4.3 td 网格范围/步长（只作诊断）
- device `--td-max-ms 10 --td-step-ms 0.5` → CI 被截到 20ms（仍 >12；属边界截断，**不算合法修复**）；15→30ms；步长 0.5 无实质变化。**不建议改 B10 td 范围来“制造” CI 通过**。
### 4.4 相对旋转角度缩放 s（lead 建议；**负面**）
- 对 s=0.45–0.75 逐帧 `Log(R_k^T R_{k+1})→s·` 再链式重算 TUM + B10：
  - rotOA 仅降到 18–22°（仍差 ORB .38° 很远）；
  - **B10 崩溃**：td 偏移 −8…−134 ms、pairs 159–250、R_err 1.4–3.5°（如 host s=.60 → R 1.495/td −20.7/CI 60/split 3.89；s=.75 → R .982/td −8.46/CI 54/split 2.06；device s=.60 → R 2.45/td −18.75/CI 60/split 3.91）。
  - 原因：0.2s 相机/陀螺幅度比≈0.99、总角一致 → 真实幅值正确；angle-sum 2.04× 是抖动；缩放破坏真实幅值/td 关系。**不要采用 s 缩放**。
### 4.5 gyro 幅值门控 KLT（android host 既有 g 变种 + 本次 gate sweep 5–30°）
- gate 只比较 |camera 相对角| 与 |gyro 积分角|（幅值门控；不用轴向/td）。
- 本次 gate sweep（lags 1,2,4；B10 f_scale .002/.005，lag .2）：
  * g10: R .362/td −.34/CI 29/res .438/p90 2.78/split .725（最佳 R_err+split）；
  * g25: R .598/td +.48/**CI 24**/res **.419**/p90 **1.687**/split 1.756（最佳 CI/resid/p90）；
  * g5: R .806/td −.34/CI 28/res .440/p90 2.63/split 1.495；g15/g20: CI 32；g30: CI 32；
  * lags 1,2,4,8（g25/g30）：R 1.10–1.47、td +2.4ms、CI 37–41、res .54 → 更长 lag **变差**。
- 结论：门控把 CI 从 44→24–29ms、resid .48→.42–.44、R_err 降到 .36–.83，是正确方向；但 **CI≤12 仍差 ~2×、resid 略超 .4**；且需要 Android 前端加 gyro 门控 → **仍不达标，不作为“通过”补丁**。

## 5. 结论 / 建议（给 android-build & lead）
1. **无达标 patch；保留 v12 配置（lags 1,2,4，无门控，B10 默认 f_scale .02）**；task-62 的 QC 失败透明化可继续。**不要降 QC 阈值、不要把 td-max 截断当 CI 通过**。
2. **可选最小 A/B（仅诊断/探索，不宣称 PASS）**：
   - 仅 B10 参数 `f_scale_rad=0.005`（或 .002）→ host R_err .986→.556（.319）、td −1.47→−.81、CI 44→34（32）、device R_err 1.168→.757、td −5.0→−3.81、CI 45→36、converged False→True；**仍 FAIL（CI、split/td）**；但 R/td 更可信，可作 v13 展示的“质量改善选项”。需 Android B10 JNI/调用加 options `f_scale_rad`（若未暴露）；**不改变阈值**。
   - 最接近 host 组合：**gyro-gated KLT（gate 10–25°）+ B10 f_scale_rad .002 + lag 0.2**：R .362–.598、td −.34…+.48、split .725–1.756、resid .419–.438、p90 1.69–2.78、**CI 24–29ms** → 仅 CI 与 resid 略差；但需 Android 加门控逻辑 + f_scale → **不建议为此赶 v13**（CI 仍 >12）。
3. **下一方向**：
   - 降低 KLT 轨迹抖动/漂移到接近 ORB-SLAM3（rotOA .38°、RPE0.2 .04°、CI 2ms）：**(a) gyro 轴向/时延约束（VIO/IMU-aided rotation）**；**(b) 全局 BA/关键帧优化**；**(c) 设备端 ORB-SLAM3 式地图/局部 BA**。同数据 ORB-SLAM3 CI=2ms 说明 **CI≤12 可由轨迹质量达成**，不是数据不可能。
   - 设备 vs host KLT 差异：导出每帧 KLT 内点/边缘统计与匹配数，定位平台差异（OpenCV 版本/NEON/线程/RANSAC 随机性/浮点），先让设备轨迹接近 host 原型。
   - B10 CI 启发式为 td 网格 5% cost 宽度；当前 40s 低激励夹具上 KLT 轨迹 CI 下限 24–29ms；可研究更合理的 CI 估计/更充分激励（更长/更快角运动），但**不得降阈值**。
4. 未做：未改 Android/vio_calib 其他结果；未改 B10 源码；未在设备重跑（仅 host B10 复跑设备 TUM）；GT 仅离线评测；合成夹具、单次；**未宣称设备 R_err/真机精度**。

## 6. 复现 / 产物
- 脚本：`vio_calib/klt_diag/scripts/sweep_b10.py`（B10 lag/f_scale/td 网格扫描）、`diagnose_klt_tums.py`（GT 诊断/B10 复现）、`scale_relrot.py`（s 缩放实验）、`gate_sweep.py`（门控 KLT×f_scale）、`try_gated.py`（g124 细节）、`summarize_klt_diag.py`、`diag_gyro_total.py`。
- 结果：`vio_calib/results/klt_diag/`：`diagnosis_klt.json`、`b10_sweep/sweep_results.json`、`scaled/scale_results.json`、`gate_sweep/results.json`、`gated_best/results.json`、`klt_g*/traj_klt.txt`、`summary_klt_diag.json`、`README.md`；本报告。
- 只读引用（未改）：`xunjing/android/artifacts/v12.0.0-ondevice-orbcalib/device-run/*`、`xunjing/android/build-logs/slam-12.0.0-ondevice-orbcalib/*`、`vio_calib/cpp/*`、`vio_calib/results/dynamic_capture_test/*`、`vio_calib/orb_relrot/*`。

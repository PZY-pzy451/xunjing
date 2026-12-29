# task-66 报告：KLT 相对旋转按 gyro 角度逐边归一化 — **负面结论：不推荐集成/不能用于 B10 标定；仅可离线用于轨迹 rotOA**

**日期：** 2026-12-29（task-66）　**范围：** 仅写 `vio_calib/klt_diag/`、`vio_calib/results/klt_diag/`；未改 Android、未改 B10；**未给 Android patch（负面）**；未降阈值。
**结论：** 按 gyro 幅值角重设 KLT 相对旋转角度（保轴改角）**确实修好了“累计角过转”**（device rotOA 27.30°→**6.7–11.6°**；RPE0.2 RMSE 2.48→**0.73–1.37°**；累计角比 2.04→**1.06–1.48**），**但 B10 手眼标定明显变差**：
- **td_err 从 −5.0ms 变为 +1.18…+2.41ms**（device；host +3.3…+5.7ms；连 ORB-SLAM3 也从 −0.29→**+5.09ms**）；
- **split 从 2.25° 变差到 3.8–4.5°**（device TUM-level）；**CI 从 45ms 降到 19–24ms 但 >12**；R_err .66–.72（device）虽改善，但 **td/split/CI 均失败**；**无达标配置**（rotOA 也未 <5°）。
- 原因（与 lead 判断一致）：**B10 的 td 辨识依赖“相机相对旋转幅值随时间变化”与 gyro 积分幅值的对齐**；逐边把相机角替换成 gyro 角等于**抹掉 td 的幅值/时延信息**（td=0 假设强加），td 搜索退化 → td 偏移、鲁棒权重变化 → split/CI 恶化。ORB-SLAM3 被同样破坏（td −0.29→+5.09ms）是直接证据 → **角度归一化与 B10 td 标定不兼容，不应进入设备标定前端**。
- **若只用于“绝对旋转轨迹/rotOA”（离线、不用 B10）**：TUM-level 逐相邻步归一化可把 device rotOA 27.3→6.7–11.6°、RPE0.2 2.48→0.73–1.37°，可作为**离线轨迹朝向平滑/rotOA 改善**的后处理（需 gyro 幅值；不用于标定/td/CI）；但仍未达 <5°，且会破坏 td 估计，**不能用于 handeye**。
- **Android：不集成；保留 v14（KLT 原样 + g25 gate（设备 0 剔除）+ B10 f_scale=.002）**；v14 之下无需 task-66 patch；不降阈值。

---

## 1. 公式与实现（host）
- 对每对/步相对旋转 `R_rel`（rotvec `θ=Log(R_rel)`，`a=|θ|` deg）：`ga = 去静偏 gyro 积分角`（度；static bias=最低方差 1s 窗；去 bias 矢量梯形积分；`lower_bound(gyroT,frame_ts)`；与 v14 `gyroAngleDeg` 完全相同）；`R_rel' = Exp( θ * clamp(ga/a, rmin, rmax) )`（保轴、改角；a>0 才做；td 忽略）。
- **TUM-level（后处理）**：对最终 TUM 逐相邻步（0.05s）归一化后重链；`gyro_norm_tum.py`；clamp 变体：无 clamp、[0.33,3]、[0.5,2]、[0.25,4]、[0.4,2.5]；输入 device v14 TUM / host g25 / host 124 / ORB-SLAM3。
- **Edge-level（host KLT 原型，符合 task 定义）**：复制只读 `klt_relrot_avg.cpp` → `host_klt_norm/klt_relrot_avg_norm.cpp`，新增 args `normMode rmin rmax minAngleDeg`；在每条 lag 1/2/4 边（`bestR` 通过 minInl/maxAng/gate 后）按 `ga/a` 缩放 `bestR`，再做 BFS + SO(3) averaging；`edge_norm_host.py`。变体：clamp [0.33,3]/[0.5,2]/[0.25,4]、仅 angle≥0.3°/0.5°、lags 1,2 only、lags 1,2,4,8、gate 25。
- **GT 仅离线评测**；B10 host CLI `--lag 0.2 --options-json {"f_scale_rad":0.002}`（并测 .02）。
- **设备上未实现/未测试**（原始 KLT 边未导出，无法直接对 device TUM 做 edge-level；TUM-level 后处理仅 host 验证概念）。

## 2. TUM-level 结果（device v14 TUM；完整表 `results/klt_diag/gyro_norm/tum_level_results.json`）
| 变体 | rotOA med/max° | RPE0.2 RMSE° | 累角比 | B10 f.002: R_err° / td_err ms / split° / resid med° / p90° / CI ms / conv |
|---|---|---|---|---|
| **device 基线（无归一化）** | 27.30 / 28.97 | 2.48 | 2.04 | 1.168 / −5.00 / 2.249 / .479 / 3.588 / 45 / F |
| 无 clamp | 11.59 / 14.58 | 0.73 | 1.06 | .663 / **+2.36** / **4.510** / .402 / 1.010 / 19 / T |
| clamp [0.33,3] | **7.19** / 15.03 | 1.03 | 1.31 | .724 / **+1.80** / **4.157** / .414 / 1.098 / 22 / T |
| clamp [0.5,2] | 11.28 / 17.81 | 1.37 | 1.48 | .626 / +1.18 / **3.800** / .419 / 1.509 / 24 / T |
| clamp [0.25,4] | **6.68** / 14.41 | 0.91 | 1.24 | .704 / **+2.41** / **4.281** / .409 / 1.101 / 21 / T |
| clamp [0.4,2.5] | 8.64 / 16.13 | 1.16 | 1.38 | .689 / +1.47 / **4.171** / .427 / 1.271 / 23 / T |
- **rotOA/RPE/累角比显著改善**（27.3→6.7–11.6°；2.48→0.73–1.37°；2.04→1.06–1.48）；**p90 3.59→1.0–1.5°**、resid ≈.40–.43、CI 45→19–24；**但 split 2.25→3.8–4.5°（更差）、td −5.0→+1.2…+2.4ms、CI 仍 19–24>12** → **FAIL**。
- host g25：rotOA 21.74→9.13–14.24°；B10 f.002 R .508–.622、**td +5.23…+5.69ms**、split 3.9–4.5°、CI 19–20 → 同样失败（td 更差）。
- **ORB-SLAM3 对照（关键证据）**：无归一化 R_err .202°、td −.288ms、split .124°、CI 2ms；归一化后 rotOA .38→.89°、**td −.288→+5.09ms**、R_err .242、split .244、CI 4ms → **即使对高精度轨迹，归一化也直接破坏 td 估计**（因为把相机角幅值替换成 td=0 的 gyro 角，抹掉了 td 信号）。

## 3. Edge-level 结果（host KLT 原型 lags 1,2,4；`results/klt_diag/edge_norm/edge_norm_results.json`）
| 变体 | rotOA med/max° | RPE0.2° | 累角比 | B10 f.002: R_err / td_err ms / split / resid / p90 / CI / conv |
|---|---|---|---|---|
| 基线 host KLT124（无 norm） | 28.50 / 37.08 | 1.84 | 1.83 | .986 / −1.47 / .658 / .477 / 3.052 / 44 / T |
| norm all, clamp [.33,3] | 13.84 / 17.89 | 1.58 | 1.43 | .953 / **+4.69** / **2.200** / .331 / .899 / 21 / T |
| norm all, clamp [.5,2] | 15.54 / 20.50 | 1.59 | 1.49 | .879 / **+4.70** / 2.259 / .338 / .972 / 22 / T |
| norm all, clamp [.25,4] | 13.71 / 17.78 | 1.59 | 1.40 | .972 / **+4.77** / 2.214 / .333 / .873 / 21 / T |
| norm only angle≥0.5°, [.33,3] | 13.78 / 17.96 | 1.57 | 1.44 | .944 / +4.56 / **2.000** / .323 / .897 / 21 / T |
| norm lags 1,2 only | 14.95 / 24.63 | 1.63 | 1.31 | .986 / +3.40 / 2.641 / .454 / 1.997 / 31 / T |
| **norm lags 1,2,4,8, [.33,3]** | 22.05 / 38.10 | 2.64 | 1.51 | **.754 / +5.62 / 1.205 / .365 / .965 / 27 / T** |
| norm all + gate25 | 13.84 / 17.89 | 1.58 | 1.43 | 与无 gate 相同（本批 gate_rejected=0） |
- Edge-level 归一化同样**降 rotOA（28.5→13.7–15.5）/RPE/累角比**，但对 B10：**td +3.4…+5.6ms、split 2.0–2.64°（仍 ≥2；仅 lags1248 split 1.205 但 td +5.62、CI 27、rotOA 22°）** → **不达标**；f.02 更差（R 1.7–1.8、split 2.5–3.0、CI 29–38）。**无配置同时满足 R/td/split/CI**。
- 观察：本批 host 原型 gate25 `gateCnt=1207, fGate=0` → g25 在 host 本批也未剔边（与设备 0 剔除一致）；此前 host g25 与 ungated 的差异来自 **RANSAC/KLT 跨运行随机性/多线程**（同一配置不同 run 轨迹也不同）——另一项应如实记录的平台不确定性（详见 task-61）。

## 4. 结论 / 建议
1. **负结果，不推荐集成**：角度归一化**修 rotOA 但破坏 B10 标定**（td 偏移 1.2–5.7ms、split 恶化、CI 仍 >12）；**不要进入 v15 标定前端**；**保留 v14**（KLT 原样 + g25 gate=0 剔除 + B10 f_scale=.002）；**不降阈值**。
2. **仅可离线用于“绝对旋转轨迹/rotOA”**：若目标只是离线轨迹朝向平滑（不跑 B10），TUM-level 逐相邻步归一化（clamp [0.33,3] 或 [0.25,4]）可把 device rotOA 27.3→~6.7–7.2°、RPE0.2 2.48→~0.9–1.0°、累角比→~1.2–1.3（但未 <5°，且需 gyro 幅值；**不能用于标定/td/CI**）。该用途下需明确标注“gyro 幅值重定角、非标定轨迹”。
3. **原因**：B10 的 td 依赖相机-陀螺**幅值随时延的相对变化**；把 KLT 角幅值替换成 gyro 积分角等价于强加 td=0 并抹去该信息 → td 不可观/偏移；同时改变鲁棒权重与分半一致性 → split/CI 变差。ORB-SLAM3 被同样破坏（td −.29→+5.09ms）是直接证据。
4. **下一步**：td 与旋转角须**联合估计**（在 B10 内增加尺度/角度校正参数 s 联合优化，而不是先验替换角度；或 VIO 用 gyro 轴+td 联合优化）；rotOA 改善可留给离线后处理/可视化；设备端标定仍按 v14（B10 f_scale=.002）公开失败诊断，等 bootstrap CI/more data；不降阈值。
5. 未做：**未改 Android、未设备测试、未给 patch（负面）**；未跑联合 s 优化（本轮未做，建议后续）；GT 仅离线；单次/合成夹具。

## 5. 文件
- 报告：本文件；结果：`results/klt_diag/gyro_norm/tum_level_results.json`、`results/klt_diag/edge_norm/edge_norm_results.json`、`README_KLT_ANGLE_NORM.md`、`summary_klt_angle_norm.json`；TUM：`results/klt_diag/gyro_norm/*.txt`、`results/klt_diag/edge_norm/*/traj_klt.txt`、B10 `results/klt_diag/gyro_norm/b10_*`、`edge_norm/b10_*`。
- 脚本：`klt_diag/scripts/gyro_norm_tum.py`、`edge_norm_host.py`；host 原型副本 `klt_diag/host_klt_norm/klt_relrot_avg_norm.cpp`。
- 只读引用：device v14 TUM `android/artifacts/v14.0.0-ondevice-klt-gate/device-run/camera_trajectory_tum_klt_gate.txt`、host KLT `build-logs/.../out_klt_124` & `out_klt_g124_25`、ORB-SLAM3、fixture/GT、`vio_calib/cpp` B10 CLI。

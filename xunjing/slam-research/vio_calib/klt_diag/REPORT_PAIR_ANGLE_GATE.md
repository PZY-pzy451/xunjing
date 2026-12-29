# task-69 报告：B10 pair 级 gyro 角度一致性门控（保留角度/td 信号；只筛坏 pair）— **负面：无配置达标；不推荐集成**

**日期：** 2026-12-29（task-69；30–40min）　**范围：** 只写 `vio_calib/klt_diag/`、`results/klt_diag/pair_gate/`；**未改 Android、未改 `vio_calib/cpp` 原版**（B10 复制到 `klt_diag/b10_pairgate/` 研究副本）；不降阈值。
**结论：** 无任何 gate/f_scale 配置通过全部阈值；**pair 级角度门控对 v11 mono_vo 完全无效（0 剔除），对 v14 KLT 仅边际改善（split 降到 <2、p90 降、heur CI 降），仍因 td_err −3.3…−3.55ms >1 与 heur CI 27–31>12 失败**。**不推荐集成；保留 v14；不降阈值。**
- **mono_vo（v11 设备 TUM，796）**：所有 gate 5/10/15/25 都 **rejected=0**（pair 的 |angle(cam)−gyro积分角| 平均仅 **0.30°**，全部 <5°）→ 结果与无 gate 完全相同：f.02 split **6.454°**、heap CI **16ms**、td −3.917ms、R_err 3.661°；f.002 改善到 split **5.144°**、heap CI **15ms**、td **−1.510ms**、R 2.092°、resid .351、p90 .975、bootCI 3.5ms、tdhalf 3.31ms → **仍 split>2、td>1、heurCI>12 → 不能靠 pair gate 修**（其坏处不是角度幅值离群，而是轴向/漂移/时间结构）。
- **v14 KLT 设备 TUM（800）**：g25/g15/g10/g5 拒 2/4/4/8 个 pair（304→302/300/296）；f.002 最佳 g25：**split 2.061→1.965（<2）**、p90 **3.615→2.969**、heur CI **34→31**、R .661、resid .460、bootCI 4.7、tdhalf 3.77、conv True；g5：split 1.981、p90 2.234、heur CI 27、resid .449、R .704；**但 td_err −3.33…−3.55ms（>1）、heur CI 27–31（>12）、combined_pass12=false → 仍 FAIL**。f.02 下 g25/15/10 split 2.12–2.20、conv False；g5 f.02 split 2.198、td −4.717、heur CI 33。
- **host KLT124（800）**：g25/g15 0 剔除；g10/g5 拒 4/12；**g5+f.002：R .274、td −.103ms、split .685、resid .436、p90 2.314、heur CI 26、bootCI 4.0、tdhalf 3.60、conv True → 除 legacy heuristic CI 26>12（及严格 resid .436>.4）外均过**；combined false **仅因 heuristic**；g10 f.002 heur CI 29；f.02 g5 td +.711、heur CI 35。→ 仍无达标。
- **ORB（799）**：0 剔除（Δmean .05°）；f.02 全过（R .202、td −.288、split .124、resid .067、p90 .123、heur CI 2、boot .8、tdhalf .07、combined true）。
- **B10 CI v2 规则观察**：combined PASS 需 `heuristic_span≤12 && bootstrap95_span≤12 && split_half_abs_td_diff≤12 && !ci_ood`。gated KLT（device g25 f.002：heur31 / boot4.7 / tdhalf3.77）与 host KLT g5（heur26 / boot4.0 / tdhalf3.60）**bootstrap 与 td-split-half 已过，只剩 legacy heuristic span 卡住**；mono_vo gated（heur15 / boot3.5 / tdhalf3.31）亦仅 heuristic 卡 CI，但 split/td 仍不过。**heuristic CI 是 CI 工作流的问题（不得由我降阈值/截断）；ORB heur CI=2 说明可过但需要轨迹/标定质量。**
- **为什么 mono_vo 无效、KLT 只边际**：mono_vo 配对角度与 gyro 已一致（Δmean .30°），错误在旋转**轴向/漂移/时间**而非幅值；pair gate 只按幅值差筛，无法识别。KLT device 的坏 pair 只有 2–8/304 超 5–25°，去掉后 split/p90/heur CI 略降，但 td 偏置（−3.3ms）与 heur CI 仍大，未跨过阈值。
- **建议 / 下一步**：**不改 Android、不集成 pair gate**（研究 B10 副本+diff 仅供复现）；**保留 v14**（KLT 原样 + f_scale=.002；g25 gate 设备 0 剔除）；**不降阈值**。CI 由 CI 工作流处理（legacy heuristic vs bootstrap/split-half 的保守 AND）；td 偏置需 **td 与角度/尺度联合估计或 VIO/BA**；mono_vo 不可由 pair gate 挽救（需 BA/VIO 或更好的旋转前端）。若 CI 工作流最终只采用 bootstrap+td-half，则 **host KLT g5 f.002** 除严格 resid(.436 vs .4, page 曾接受 .479) 外可过，但 **device g5 仍 td −3.33ms 失败** → 设备仍 FAIL。

## 1. 实现（B10 研究副本 `klt_diag/b10_pairgate/`）
- 来源：当前 `vio_calib/cpp/{src/dyn_calib.cpp,include/dyn_calib/dyn_calib.hpp,cli/dyn_calib_cli.cpp}`（含 B18 bootstrap CI / split-half td / combined CI）**只读复制**；diff `b10_pairgate/pair_gate_b10.diff`；编译 `dyn_calib_cli_pairgate`（g++ O2/Eigen）。
- 新增 `Options::pair_gate_deg`（0=off/∞；JSON key `pair_gate_deg`；输出 options/handeye 诊断字段 `n_pairs_raw/gate_considered/gate_rejected/gate_mean_abs_diff_deg`）。
- 在 `run_handeye` 中 `make_pairs` 后、fit 前筛 pair：`th = GyroInt.integral(t1,t2) − H.bg0*dt`（`H.bg0`=B10 自身 `static_bias` 最静 1s 窗均值；`td=0`）；`ga=deg(|th|)`；`|P.ang_deg−ga|>gateDeg` → 丢弃；**不替换角度、不改时间、不用轴向**；再走原 B10 grid/joint/split/bootstrap（pair 数变少自动反映在各自 fit 中）。
- 网格：gates 5/10/15/25/∞ × f_scale .002/.02；数据：v11 mono_vo 设备 TUM（796 poses → 282 pairs 基线）、v14 KLT 设备 TUM（800→304）、host KLT124（800→308）、ORB（799→292）；B10 host CLI（新编译）逐 run；R_err 用 GT T_BS（仅离线）。
- **基线核对**：无 gate 时复现已知：v11 mono_vo f.02 → R 3.661、td −3.917、split 6.454、resid .385、p90 .892、heur CI 16、conv True（与 android-build v11 数字一致）；v14 KLT f.002 → R .666、td −3.541、split 2.061、resid .466、heur CI 34、boot 4.0、conv True；ORB f.02 → R .202、td −.288、split .124、heur CI 2、combined pass。→ 研究副本/门控 no-op 与现网 B10 一致。

## 2. 结果表（完整 40 run 在 `results/klt_diag/pair_gate/pair_gate_results.json`；表中挑关键行）

### 2.1 v11 mono_vo 设备 TUM（gate 5/10/15/25 全 rejected=0；Δmean=0.30°）
| gate | f | pairs | R° | td ms | split° | resid° | p90° | heurCI ms | bootCI ms | tdhalf ms | comb | conv |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| ∞ | .02 | 282 | 3.661 | −3.917 | 6.454 | .385 | .892 | 16 | 5.6 | 4.32 | F | T |
| ∞ | .002 | 282 | 2.092 | −1.510 | 5.144 | .351 | .975 | 15 | 3.5 | 3.31 | F | T |
| g5…g25 | .002 | 282 | 2.092 | −1.510 | 5.144 | .351 | .975 | 15 | 3.5 | 3.31 | F | T |
- **pair gate 无任何作用**；f.002 最好但 split 5.14、td −1.51、heur CI 15 仍 FAIL。

### 2.2 v14 KLT 设备 TUM（800；304 pairs 基线）
| gate | f | pairs(拒) | R° | td ms | split° | resid° | p90° | heurCI ms | bootCI ms | tdhalf ms | comb | conv |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| ∞ | .002 | 304(0) | .666 | −3.541 | 2.061 | .466 | 3.615 | 34 | 4.0 | 3.82 | F | T |
| g25 | .002 | 302(2) | .661 | −3.549 | **1.965** | .460 | 2.969 | 31 | 4.7 | 3.77 | F | T |
| g15/g10 | .002 | 300(4) | .646 | −3.492 | 1.988 | .457 | 2.732 | 29 | 4.4 | 3.59 | F | T |
| g5 | .002 | 296(8) | .704 | −3.329 | 1.981 | .449 | 2.234 | 27 | 4.7 | 3.49 | F | T |
| ∞ | .02 | 304(0) | 1.168 | −5.000 | 2.249 | .479 | 3.588 | 45 | 7.0 | 3.08 | F | **F** |
| g25 | .02 | 302(2) | 1.153 | −5.000 | 2.166 | .479 | 2.912 | 40 | 6.6 | 3.00 | F | **F** |
| g5 | .02 | 296(8) | 1.222 | −4.717 | 2.198 | .466 | 2.185 | 33 | 6.7 | 2.08 | F | T |
- **gated f.002 把 split 降到 <2、p90 降到 2.2–3.0、heur CI 降到 27–31；但 td −3.3…−3.55（>1）& heur CI>12 & combined F → FAIL**。f.02 更差。

### 2.3 host KLT124（800；308 pairs 基线）
| gate | f | pairs(拒) | R° | td ms | split° | resid° | p90° | heurCI ms | bootCI ms | tdhalf ms | comb | conv |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| ∞ | .002 | 308(0) | .319 | −.811 | .905 | .456 | 3.076 | 32 | 3.6 | 3.59 | F | T |
| g10 | .002 | 304(4) | .310 | −.545 | .985 | .449 | 2.770 | 29 | 4.7 | 3.01 | F | T |
| **g5** | **.002** | **296(12)** | **.274** | **−.103** | **.685** | **.436** | **2.314** | **26** | **4.0** | **3.60** | **F** | T |
| g5 | .02 | 296(12) | .873 | +.711 | .511 | .448 | 2.306 | 35 | 6.4 | 6.79 | F | T |
| ∞ | .02 | 308(0) | .986 | −1.466 | .658 | .477 | 3.052 | 44 | 7.2 | 7.03 | F | T |
- host g5 f.002：**仅 legacy heuristic CI 26>12（及严格 resid .436>.4）未过**；bootCI 4.0、tdhalf 3.60 已过；combined 因 heuristic 而 F。无达标。

### 2.4 ORB-SLAM3（799；292 pairs；所有 gate rejected=0，Δmean=.05°）
| gate | f | pairs | R° | td ms | split° | resid° | p90° | heurCI ms | bootCI ms | tdhalf ms | comb | conv |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| ∞/任意 | .02 | 292 | **.202** | **−.288** | **.124** | .067 | .123 | **2** | **.8** | **.07** | **T** | T |
| ∞/任意 | .002 | 292 | .218 | −.170 | .134 | .067 | .120 | 2 | .6 | .36 | T | T |
- ORB 全过（参考）；pair gate 对干净轨迹无操作。

## 3. 判定要点（如实）
1. **无任一配置过全部阈值**（R<1.5 / |td|<1 / split<2 / resid<.4 / p90<4 / heurCI≤12 / bootCI≤12 / tdhalf≤12 / combined / converged）。ORB 过；其余都不过。
2. **mono_vo 不可用 pair gate 修**：0 剔除（Δmean .30°）→ split 6.45/CI16 不变；即使 f.002 也 5.14/15/−1.51。原因：pair 角度幅值本身与 gyro 一致，问题在轴向/漂移/时间；pair gate 只能按幅值离群筛。
3. **device KLT 只有边际改善**：g25–g5/f.002 让 split 2.061→1.965–1.988、p90 3.62→2.23–2.97、heur CI 34→27–31；**td_err 仍 −3.3…−3.55ms、heur CI 27–31>12 → 仍 FAIL**；gated 后 bootstrap（4.4–4.7）与 td-half（3.5–3.8）已过，**只剩 heuristic CI（与 td 偏置）**。若 CI 工作流重新审视 heuristic CI（不自行降阈值），device KLT gated 仍被 td 偏置挡住 → **不是可发布修复**。
4. **不推荐 Android 集成**：本实验无达标；**保留 v14**（KLT 原样 + f_scale=.002；g25 gate 设备 0 剔除=无操作）。研究 B10 副本/diff（`pair_gate_deg` option）仅留作复现/后续 CI 讨论，不要求 android-build 改 JNI。
5. **CI v2 的启发**：combined AND 规则中 legacy heuristic span 是最严项（ORB 2ms vs KLT 26–44、mono 15–16）；boot/split-half 对 KLT 已 3–7ms；**CI 判定规则/估计方法（如 heuristic 是否过保守）属 vio-calib CI 任务**；本任务不降阈值、不截断 td 范围。**td 偏置（KLT −3.5ms、mono −1.5ms）需联合 td/角度估计（s 联合）或 VIO/BA 才能解决**。

## 4. 文件
- 报告：本文件；结果：`results/klt_diag/pair_gate/pair_gate_results.json`、`pair_gate_log.txt`、`summary_pair_angle_gate.json`、`README_PAIR_ANGLE_GATE.md`。
- B10 研究副本：`klt_diag/b10_pairgate/{src,include,cli,dyn_calib_cli_pairgate,pair_gate_b10.diff}`；脚本 `klt_diag/scripts/{pair_gate_b10.py,summarize_pair_gate.py}`。
- 只读引用：`android/artifacts/v11.0.0-ondevice-calib/device-run/camera_trajectory_tum_ondevice.txt`、`v14.0.0-ondevice-klt-gate/.../camera_trajectory_tum_klt_gate.txt`、host `out_klt_124/traj_klt.txt`、ORB-SLAM3、fixture/imu/GT。**未改 Android/vio_calib 原版；未设备测 pair gate；单次合成夹具；GT 仅离线。**

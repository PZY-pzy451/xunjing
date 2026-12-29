# ORB-SLAM3 纯单目（无 IMU）EuRoC MH_01_easy 基线实测报告

- **报告版本：v1.0（task-16 / euroc-eval）**
- 生成时间：2026-12-28 14:38（Asia/Shanghai）；实验运行时间：2026-12-28 14:30–14:33
- 工作区：`D:\视觉仓储\xunjing\slam-research\euroc_eval`（数据：`..\datasets\Euroc`；WSL：`Codex-Calib-Noetic-20261109`）
- 基线：**上游 ORB-SLAM3 `mono_euroc`（Examples/Monocular，纯单目、仅 cam0、无 IMU）**，commit `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4`
- 序列：EuRoC MAV **MH_01_easy**（3682 帧 cam0 @20 Hz，GT 181.905 s；与主报告同一份已验证数据）
- 主要对照：同库 **ORB-SLAM3 stereo-inertial（主报告 v2.0，SE3 ATE RMSE 0.04076 m）**；附带 VINS-Fusion（0.25239 m）参考

> **范围与诚实声明**
> 1. 本报告是 **上游 ORB-SLAM3 的纯单目基线**（`mono_euroc`，无 IMU、无双目、无自研代码），**不是**自研 `mono_vo` 原型，二者不可混淆；所有数字来自本次真实运行产物，无手填/合成。
> 2. 单目地图**没有绝对尺度**：本次输出轨迹的原始尺度因子约 **5.1365**（Sim3 拟合），因此单目**主指标使用 Sim3 对齐 ATE（估计尺度）**；SE3（无尺度）ATE 仅作诊断（3.47 m，说明原始尺度不可直接与米制比较）。已有 ORB-SLAM3 stereo-inertial / VINS-Fusion 为米制系统，主指标用 SE3；对比时同时给出同口径的 Sim3 值，**不可只拿 mono Sim3 数字直接对 stereo SE3 下结论**（详见 §6）。
> 3. 每方法仅 1 次运行、单序列 MH01_easy、上游默认配置、未调参、无重复/误差棒；mono 与 stereo-inertial 的配置/前端/运行 harness 均不同（§6.1），差距不能归因于"IMU 有无"单一因素。
> 4. 两方法都只产生**稀疏**特征地图；无稠密重建。单目轨迹名为 `f_MH01.txt`，来自 `SaveTrajectoryEuRoC` 的 non-IMU 分支（`Twc`，camera0 系），评测将其按 `T_b_c0` 转到 body 系后与 GT 比较（§4.1）。

---

## 0. 结论摘要（TL;DR）

| 方法（真实运行） | 配置摘要 | headline 对齐 | **ATE RMSE** | mean / max (m) | 旋转 RMSE | RPE 1 s 平移 / 旋转 | GT 覆盖率 | 输出/匹配 | 初始化* | 丢失/重定位 | wall |
|---|---|---|---:|---|---:|---|---:|---|---:|---|---|---|
| **ORB-SLAM3 mono**（无 IMU，`mono_euroc`） | `Monocular/EuRoC.yaml`：cam0 only，600×350，1000 特征，无 IMU | **Sim3**（尺度估） | **0.15451 m** | 0.12140 / 0.39265 | 1.190° | 42.35 mm / 0.1232° | **99.97%** | 3679 / 3638 | **0.15 s（3 帧）** | **0 / 0** | 119.22 s |
| ORB-SLAM3 stereo-inertial（同库对照，task-8） | `Stereo-Inertial/EuRoC.yaml`：stereo 752×480，1200 特征 + IMU 200 Hz | SE3（无尺度） | **0.04076 m** | 0.03805 / 0.08490 | 1.209° | 13.37 mm / 0.0726° | 99.97% | 3678 / 3638 | 0.20 s（4 帧） | 0 / 0 | 244.93 s |
| VINS-Fusion stereo+IMU（参考，task-6） | 默认配置：stereo + IMU，10 Hz 输出，未开回环 | SE3（无尺度） | 0.25239 m | 0.24052 / 0.37530 | 2.096° | 23.94 mm / 0.4639° | 99.94% | 1831 / 1819 | 1.05 s（≈21 帧） | 0 / 0 | 225.38 s |

\* 初始化 = **数据时间**从 cam0 首帧到首条轨迹输出；离线快进下未单独计时 wall-clock 初始化。VINS 输出 10 Hz（首条 580.8136）；stereo/mono 20 Hz。

**主要结论（仅限本次单序列单次实测）**
- 纯单目 ORB-SLAM3 在本序列**全程稳定**：输出 3679/3682 帧（仅前 3 帧为初始化前无输出），**初始化后零丢失、零重定位**；初始化仅约 **0.15 s 数据时间（3 帧）**，甚至在首条输出意义上略快于 stereo-inertial（0.20 s/4 帧，且 stereo-inertial 启动期还有一次初始化 reset）。
- 但单目精度明显低于双目惯性：**Sim3 ATE RMSE 0.1545 m** vs stereo-inertial **SE3 0.0408 m**（headline 口径不同，比值 3.79×）或 **stereo-inertial Sim3 0.0208 m**（同口径，比值 **7.44×**）；RPE 1 s 平移 42.35 mm vs 13.37 mm（3.17×）、旋转 0.123° vs 0.0726°（1.70×）。
- 单目的误差不是"丢跟踪"造成，而是**单目尺度漂移/局部尺度变化**：全局拟合尺度 5.1365、对齐后路径长 84.10 m（比 GT 80.51 m 长 4.46%）；四等分 ATE RMSE 0.032 → **0.226** → 0.177 → 0.110 m（Q2 最大误差 0.393 m），中段升高后回落——单一全局尺度无法消除局部尺度漂移。其旋转 RMSE 1.19° 与 stereo-inertial 1.21° 接近，说明单目姿态方向仍较稳，主要是平移/尺度问题。
- 在本序列上，单目 Sim3 ATE（0.1545 m）与 VINS-Fusion 的 Sim3 ATE（0.1633 m）相近（略低 5%），但 RPE 1 s 平移更差（42.35 vs 23.94 mm）；VINS 的 SE3 主指标 0.25239 m。**结论限定于 MH01_easy 单次运行，不能外推**。
- 运行 119.22 s（stereo-inertial 244.93 s），但 mono 用 600×350 缩放 + 1000 特征 + 单相机，stereo 用 752×480 + 1200 特征/图 + IMU；**wall time 非受控效率对比**。
- 构建：复用既有 ORB-SLAM3 库/缓存，`swapon /swapfile` 后 `make -j1 mono_euroc` **exit 0，约 5 s**；只新增编译 `mono_euroc.cc` 一个 TU（`-O2 -DNDEBUG`），并给示例离线快进补丁（`ORB_REALTIME` 门控 `usleep`；不改算法、viewer 原本 `false`）。

---

## 1. 交付物索引

| 类别 | 文件 |
|---|---|
| 本报告 | `01_ORB-SLAM3_Mono_基线实测报告.md` |
| 单目指标 | `metrics_mono.json`（含完整 eval、run、config、对比）、`metrics_mono.csv`（三基线对照表） |
| 单目轨迹/评测 | `results/orbslam3_mono/{f_MH01.txt, kf_MH01.txt, mono_mh01_body_twc_to_body.tum, mono_mh01_aligned_tum.txt, eval.json, run_meta.json, EuRoC_mono_upstream.yaml}` |
| 单目图 | `results/orbslam3_mono/mono_vs_stereo_mh01.png` / `.svg`（GT、stereo-inertial、mono 轨迹与误差-时间） |
| 单目构建/运行日志 | `logs/build_mono_euroc.log`、`logs/run_mono_euroc.log`、`logs/run_mono_euroc_time.log`、`logs/run_mono_euroc_console.log`、`logs/eval_mono_euroc.log`、`logs/plot_mono_eval.log`、`logs/make_mono_metrics.log` |
| 单目补丁/脚本 | `patches/orbslam3_mono_fastmode.patch`、`scripts/wsl/{07_build_mono_euroc.sh, 08_run_mono_euroc.sh, patch_mono_fastmode.py, inspect_mono_euroc.sh, inspect_mono_details.sh, compare_orbslam_configs.sh}`、`scripts/{evaluate_mono_euroc.py, make_mono_metrics.py, plot_mono_eval.py}` |
| 既有对照（v2.0） | `00_Euroc_实测对比报告.md`、`metrics.json`、`metrics.csv`、`results/orbslam3/*`、`results/vins_fusion/*` |
| 构建汇总 | `results/build_summary.json`（新增 `orbslam3_mono` 条目） |

WSL 原生：`/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc`（99,832 B）；源 `Examples/Monocular/mono_euroc.cc` 已打快进补丁；`lib/libORB_SLAM3.so` 沿用 task-8 产物。

---

## 2. 构建记录（复用既有 ORB-SLAM3 库；只编 `mono_euroc`）

- **环境**：同主报告——WSL Ubuntu 20.04.5，2 vCPU / 1.9 GiB RAM + `/swapfile` 5 GiB；g++ 9.4.0、cmake 3.16.3、OpenCV 4.2.0、Eigen 3.3.7、Pangolin v0.6、DBoW2、g2o 已就绪；ORB-SLAM3 缓存为 `Release + -O2 -DNDEBUG`（task-8 沿用，未改）。
- **先启用 swap**：WSL 新启动时 `free` 显示 Swap 0B；脚本先 `swapon /swapfile`（`swapon --show` 确认 5G）。**未再发生 OOM**。
- **示例补丁** `patches/orbslam3_mono_fastmode.patch`（仅 `Examples/Monocular/mono_euroc.cc` 的实时等待逻辑）：
  ```diff
  -            if(ttrack<T) {
  -                //std::cout << "usleep: " << (dT-ttrack) << std::endl;
  +            // task-16 offline fast mode: skip real-time pacing unless ORB_REALTIME is set.
  +            if(ttrack<T && std::getenv("ORB_REALTIME") != nullptr) {
                   usleep((T-ttrack)*1e6); // 1e6
               }
  ```
  运行未设置 `ORB_REALTIME` → 离线快进；IMU 不参与（mono 配置无 IMU）；viewer 在示例中固定 `false`；**未改任何算法/配置参数**。
- **命令**（`scripts/wsl/07_build_mono_euroc.sh`）：`swapon /swapfile` → 打补丁 → `cd /root/slam_ws/src/ORB_SLAM3/build && timeout 900 make -j1 mono_euroc`。
- **结果**：**exit 0**，14:30:50 → 14:30:55（约 **5 s**）；只编 `Examples/Monocular/mono_euroc.cc.o` 并链接，`libORB_SLAM3.so` 未重建；对象数 29→**30**；产物 `/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc`（**99,832 B**）。日志只有既有 Eigen/Sophus/g2o 警告与 `unused variable` 警告，**无 error**；无 OOM。日志：`logs/build_mono_euroc.log`。

---

## 3. 运行配置与真实运行事实

### 3.1 配置（上游 `Examples/Monocular/EuRoC.yaml` 原样，副本 `results/orbslam3_mono/EuRoC_mono_upstream.yaml`）

| 项 | 单目配置 | 对比：stereo-inertial 配置 |
|---|---|---|
| 传感器 | **仅 cam0，无 IMU、无 cam1** | cam0+cam1，IMU 200 Hz |
| 图像尺度 | **缩放 752×480 → 600×350**（`Camera.newWidth: 600`, `newHeight: 350`） | 原尺寸 752×480（无缩放） |
| 特征 | `ORBextractor.nFeatures: 1000`，8 层，scale 1.2，FAST 20/7 | `nFeatures: 1200`（每图），8 层，scale 1.2 |
| 相机内参 | fx 458.654 fy 457.296 cx 367.215 cy 248.375，k1/k2/p1/p2 同 EuRoC | 同左 + 右目参数 + `Stereo.ThDepth 60` + `IMU.T_b_c1` 外参 + IMU 噪声 |
| 其它 | `Camera.fps: 20`；loop closing 线程为 ORB-SLAM3 默认启用；viewer `false` | 同库 stereo-inertial；默认回环线程；viewer `false` |

### 3.2 命令（`scripts/wsl/08_run_mono_euroc.sh`；14:31:04 启动）

```bash
cd /root/euroc_eval/results/orbslam3_mono
/usr/bin/time -v -o /root/euroc_eval/logs/run_mono_euroc_time.log \
  timeout 1500 /root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc \
  /root/slam_ws/src/ORB_SLAM3/Vocabulary/ORBvoc.txt \
  /root/slam_ws/src/ORB_SLAM3/Examples/Monocular/EuRoC.yaml \
  /root/euroc_data/MH_01_easy \
  /root/slam_ws/src/ORB_SLAM3/Examples/Monocular/EuRoC_TimeStamps/MH01.txt \
  MH01
```
输入 `MH01.txt` 3682 行 → cam0 的 `<ts>.png`；无 IMU 读取。

### 3.3 真实运行事实（`run_meta.json`、`run_mono_euroc.log`、`run_mono_euroc_time.log`）

| 项 | 实测值 |
|---|---|
| 时间 / 退出码 | 14:31:04 → 14:33:03；**exit 0**（正常 `Shutdown`，无 abort/timeout） |
| wall（date 计时 / `time -v`） | **119.22 s** / `1:59.21` = 119.21 s |
| CPU / 内存（`time -v`） | user 129.07 s，sys 4.86 s，CPU **112%**，**max RSS 900,068 KB（≈879 MiB）** |
| 输出位姿 | `f_MH01.txt` **3679 行**（`SaveTrajectoryEuRoC` non-IMU 分支，`Twc` camera0 系，TUM `t_ns tx ty tz qx qy qz qw`） |
| 关键帧 | `kf_MH01.txt` **316 行（316 个唯一时间戳）**；运行日志打印 `Map 0 has 315 KFs`（保存前统计口径差异，原样记录） |
| 地图 | **1 个 map**；初始建图 `New Map created with 271 points`（初始 271 点；未导出最终地图点数，不宣称） |
| 初始化 | 首条位姿 t=1403636579.913555584（cam0 首帧 579.763555584 → **+0.15 s = 3 帧**）；**前 3 帧无输出**，其后连续输出（见下） |
| 跟踪连续性 | 3679 条时间戳 = cam0 索引 **3…3681** 连续无缺口（50.000 ms 等间隔，最大网格残差 0.47 ms）；总 3682 帧中仅缺前 3 帧（初始化前）；**初始化后零丢失、零重定位** |
| 丢失/重定位证据 | 轨迹间隙分析：`lost_gaps_after_init = []`，`n_lost_episodes = 0`，`relocalization_resumes_after_lost = 0`，尾部缺失 0；日志：`Track Lost` 行 **0**、`Relocalized!!` 行 **0**（日志共 60 行）；`first KF:0; Map init KF:0`，无 reset 行（与 stereo-inertial 启动期 1 次 reset 不同） |
| 日志关键行 | `New Map created with 271 points` → `Shutdown` → `There are 1 maps in the atlas / Map 0 has 315 KFs` → 保存两个轨迹文件；无重定位/无丢失/无异常 |

> 丢失/重定位的判定以**轨迹时间戳缺口**为主证据（若发生 Track Lost，`SaveTrajectoryEuRoC` 会跳过该帧；恢复后会出现 >50 ms 的缺口/重定位恢复），并以日志 `Track Lost...`/`Relocalized!!` 行数交叉核对；两项均为 0。日志行数仅 60 行（正常期静默）；`Track Lost...` 通过 `Verbose::PrintMess` 输出，是否显示可能受 verbosity 影响，因此不单靠日志行数下结论。

---

## 4. 单目评测协议（与既有 stereo/VINS 口径的差异说明）

实现：`scripts/evaluate_mono_euroc.py`；汇总：`scripts/make_mono_metrics.py`。数据/GT/匹配与主报告一致（GT ≈200 Hz，最近邻 ±10 ms；时间 ns→s）。

### 4.1 相机系 → body 系（必须的坐标变换）

单目 `f_MH01.txt` 为 **`Twc`（world→camera0）**，GT 为 body/IMU 系。使用 `mav0/cam0/sensor.yaml` 的 `T_BS`（= `T_b_c0`，body←cam0；与 stereo-inertial 的 `IMU.T_b_c1` 数值一致）：

```
T_b_c0 = [[ 0.0148655429818, -0.999880929698,  0.00414029679422, -0.0216401454975],
          [ 0.999557249008,   0.0149672133247, 0.025715529948,   -0.064676986768 ],
          [-0.0257744366974,  0.00375618835797, 0.999660727178,  0.00981073058949 ],
          [ 0, 0, 0, 1 ]]
T_wb = T_wc * inv(T_b_c0)   →   p_wb = p_wc + R_wc t_cb,  R_wb = R_wc R_cb
```
这一步把相机轨迹正确转到 body 系（杠杆臂约 6–7 cm，对 ~0.1 m 级指标不可忽略）；转换后的 body 轨迹存为 `mono_mh01_body_twc_to_body.tum`，供复核。未做任何轨迹后处理/平滑。

### 4.2 对齐与指标

- **主指标（单目）**：**Sim3 Umeyama 对齐（估计全局尺度 s）** → `p_aligned = s·(R p_body + t)`，`ATE RMSE = sqrt(mean(||p_aligned − p_gt||²))`。单目无绝对尺度，必须估计尺度（本次 s = **5.1365**）；与 ORB-SLAM3 原论文/evo 对单目使用 Sim3 的口径一致。
- **SE3（无尺度）参考**：仅作诊断，报告 `ate_rmse_se3_reference_m = 3.470 m`（因原始地图单位为任意尺度，不作结论）。
- **旋转误差**：用 Sim3 对齐的旋转 `R_aligned = R_sim R_est` 与 GT 比较（`angle(R_gtᵀ R_aligned)`）。
- **RPE**：按主报告同法（dt=0.1/0.5/1.0 s，±30 ms 容差，ΔR/Δt 相对位姿误差）；**平移 RPE 在 Sim3 缩放后的轨迹上计算**（`s·p_body`，单位 m）；旋转 RPE 与尺度无关。若直接对原始地图单位算平移 RPE 会差 s 倍，故不采用。
- **分段**：匹配段时间四等分，报告 Sim3 对齐后 ATE RMSE/max。
- **初始化时间**：数据时间 `首条轨迹时刻 − cam0 首帧时刻`；`frames_before = round(Δt/0.05)`。离线快进下 wall 初始化未单独打点，故只报数据时间（并说明）。
- **覆盖率**：`匹配段时长 / GT 时长(181.905 s)`；同时给 `输出帧/序列帧 (3679/3682)`、`匹配/输出 (3638/3679)`、`匹配/GT窗口内输出`。
- **丢失/重定位**：见 §3.3；由轨迹时间缺口 + 日志事件双重核对。
- 既有 stereo/VINS 的 SE3 主指标、RPE（未缩放）口径未变；自检 `logs/evaluator_selftest.log` 对 Umeyama/Sim3/RPE 数学的验证同样适用（本次单目脚本复用其 Umeyama 与 RPE 实现；额外自检：GE 精确变换恢复、5 m 偏移触发 flag 已 PASS）。

---

## 5. 单目实测结果

### 5.1 总体

| 指标 | 值 |
|---|---:|
| 输出位姿 / 与 GT 匹配 | **3679 / 3638**（40 条未匹配：18 条早于 GT 起点、22 条晚于 GT 末样本；GT 窗口内 3638 条全部匹配） |
| 输出帧 / 序列帧 | 3679 / 3682 = **99.92%**（缺前 3 帧，初始化前） |
| 匹配段 / GT 全时段 | 1403636580.8636 → 1403636762.7136（**181.850 s**） / 181.905 s |
| **GT 时长覆盖率** | **99.970%** |
| 首条位姿 / 首条匹配位姿 | cam0 起点 +0.15 s（3 帧）；相对 GT 起点 +0.025 s |
| **ATE RMSE（Sim3，headline）** | **0.15451 m（15.45 cm）** |
| ATE mean / median / std | 0.12140 / 0.09731 / 0.09559 m |
| ATE min / max / p95 | 0.00524 / **0.39265** / 0.32996 m |
| 误差 <0.1 m / <0.2 m / <0.5 m 占比 | 50.66% / 78.72% / 100% |
| 旋转 RMSE / mean / median / max / p95 | **1.1904°** / 0.9618° / 0.8190° / 3.0091° / 2.4921° |
| **Sim3 尺度** | **5.13655**（原始地图单位→m；单目任意尺度） |
| 路径长 GT / 缩放后估计 / 原始地图单位 | 80.514 m / 84.103 m（**+4.46%**） / 16.373 单位 |
| SE3（无尺度）ATE 参考 | 3.470 m（仅诊断，不作结论） |
| 末四分位 ATE RMSE | 0.10952 m |
| `diverged_flag`（按 Sim3 ATE>1 m 或 max>5 m） | **false** |
| wall / exit / 输出 / KFs / maps | **119.22 s / exit 0 / 3679 / 316 KF 行（日志 315 KFs）/ 1** |
| max RSS / CPU（`time -v`） | 900,068 KB（≈879 MiB）/ 112%（多线程） |

### 5.2 时间分段（Sim3 对齐误差，四等分）

| 段 | 相对时段（相对首匹配，s） | 匹配点数 | ATE RMSE (m) | 段内 max (m) |
|---|---|---:|---:|---:|
| 1 | 0 – 45.46 | 910 | **0.03184** | 0.06832 |
| 2 | 45.46 – 90.93 | 909 | **0.22607** | 0.39265 |
| 3 | 90.93 – 136.39 | 909 | 0.17726 | 0.27246 |
| 4 | 136.39 – 181.85 | 910 | 0.10952 | 0.19701 |

误差非单调：首段 3.2 cm，第二段升至 22.6 cm（max 39.3 cm），之后回落至 17.7 cm、11.0 cm；典型的单目尺度漂移/局部尺度变化，而非全程发散或跟踪失败。

### 5.3 RPE（平移用 Sim3 缩放后轨迹；旋转尺度无关）

| Δt | 对数 | 平移 RMSE | 平移 mean / max | 旋转 RMSE | 旋转 mean |
|---|---:|---:|---:|---:|---:|
| 0.1 s | 3636 | 9.293 mm | 7.163 / 59.37 mm | 0.0740° | 0.0610° |
| 0.5 s | 3628 | 26.379 mm | 19.204 / 106.67 mm | 0.1024° | 0.0860° |
| 1.0 s | 3618 | **42.354 mm** | 30.027 / 160.99 mm | **0.1232°** | 0.1050° |

局部平移误差约为 stereo-inertial 的 3.2×（1 s），旋转局部误差约 1.7×；绝对旋转误差却相近（1.19° vs 1.21°），再次说明单目主要问题是尺度/平移。

### 5.4 图

![ORB-SLAM3 mono vs stereo-inertial on EuRoC MH_01_easy](results/orbslam3_mono/mono_vs_stereo_mh01.png)

（`results/orbslam3_mono/mono_vs_stereo_mh01.png` / `.svg`，`scripts/plot_mono_eval.py` 由真实 `f_MH01.txt`（mono，Sim3 对齐 + 相机→body）、`f_MH01.txt`（stereo-inertial，SE3 对齐）与 GT 生成。左：GT、stereo-inertial、mono 的 XY 轨迹；右：位置误差-时间。Mono 在 ~60–90 s 区间误差抬升最明显（最高 0.393 m），之后回落；stereo-inertial 全程 <0.085 m。）

---

## 6. 与已有 ORB-SLAM3 stereo-inertial（及 VINS）对照（区分配置）

### 6.1 配置与运行差异（不是同条件消融）

| 维度 | ORB-SLAM3 mono（本报告） | ORB-SLAM3 stereo-inertial（task-8） | VINS-Fusion（task-6） |
|---|---|---|---|
| 传感器 | cam0 单目，**无 IMU** | cam0+cam1 + IMU 200 Hz | cam0+cam1 + IMU 200 Hz |
| 前端/图像 | **600×350 缩放**，1000 ORB 特征/图，8 层 | 原图 752×480，1200 特征/图，8 层 + 双目深度/回环 | 752×480，LK 光流，`max_cnt:150`，`freq:10` |
| 地图/回环 | 稀疏 ORB 地图；loop 线程默认；初始 271 点 | 稀疏 ORB 地图；初始 532 点；loop 线程默认 | 滑窗 VIO；无回环/位姿图 |
| 输出帧率 | 20 Hz（3679 帧） | 20 Hz（3678 帧） | 10 Hz（1831 帧） |
| 运行模式 | 离线快进（无实时 sleep），viewer off | 离线快进，viewer off | 1× ROS bag 实时播放 |
| 上游参数 | 默认 `Monocular/EuRoC.yaml`，未调 | 默认 `Stereo-Inertial/EuRoC.yaml`，未调 | 默认 `euroc_stereo_imu_config.yaml`，未调 |
| 初始化 | 0.15 s（3 帧），无 reset | 0.20 s（4 帧），启动期 1 次 `Not enough motion...` reset | 1.05 s（≈21 帧；10 Hz 首条 580.8136） |
| 丢失/重定位 | 0 / 0 | 0 / 0 | 0 / 0 |
| 对齐口径 | **Sim3**（尺度不可观） | SE3（主）；Sim3 仅诊断 | SE3（主）；Sim3 仅诊断 |
| wall | 119.22 s | 244.93 s | 225.38 s（含 1× 播放 189.48 s） |

**因此**：mono 的 wall 更短主要因为 600×350 + 1000 特征 + 单相机，而非"算法更快"；mono 与 stereo-inertial 的差距也混合了"无 IMU/无右目"与"更小图像/更少特征"两个因素，本次没有做单独消融，不能断言差距全由 IMU/双目引起。

### 6.2 指标对照

| 指标 | mono（Sim3 headline） | stereo-inertial（SE3 headline） | 说明 |
|---|---:|---:|---|
| ATE RMSE | **0.15451 m** | **0.04076 m** | 不同对齐口径；mono/stereo = 3.79× |
| ATE RMSE（同 Sim3 口径） | **0.15451 m** | **0.02076 m** | 同口径；mono/stereo = **7.44×** |
| ATE RMSE（同 SE3 口径） | 3.470 m（仅诊断，无效） | 0.04076 m | mono 原始地图无米制尺度，SE3 不可用 |
| ATE mean / max | 0.12140 / 0.39265 m | 0.03805 / 0.08490 m | mono 最大误差 4.6× |
| 旋转 RMSE | 1.190° | 1.209° | 接近（mono 略好 1.5%） |
| RPE 1 s 平移 / 旋转 | 42.354 mm / 0.1232° | 13.373 mm / 0.0726° | mono 差 3.17× / 1.70× |
| Sim3 尺度 | 5.1365（任意单位→m） | 1.0082（米制，≈1） | mono 尺度不可观且漂移 |
| 对齐后路径长（GT） | 84.103 m（80.514，+4.46%） | 80.899 m（80.514，+0.48%） | mono 全局尺度偏差 |
| 覆盖率 | 99.970% | 99.970% | 相同匹配段 |
| 输出帧 / 匹配 | 3679 / 3638 | 3678 / 3638 | mono 多 1 条输出（前 4 帧 vs 前 3 帧） |
| 初始化（首条输出，数据时间） | **0.15 s（3 帧）** | 0.20 s（4 帧） | mono 略快（首条输出定义） |
| 丢失 / 重定位 | **0 / 0** | 0 / 0 | 两者均全程无丢失 |
| wall（不同 harness/配置） | 119.22 s | 244.93 s | 不可作效率对比 |

**与 VINS-Fusion 的补充对照**（VINS 主指标 SE3 0.25239 m、Sim3 0.16331 m、RPE 1 s 平移 23.94 mm / 旋转 0.464°、旋转 RMSE 2.096°）：mono 的 Sim3 ATE（0.1545 m）略低于 VINS 的 Sim3 ATE（0.1633 m）及 SE3 主指标（0.2524 m），但 mono 的 RPE 1 s 平移更差（42.35 vs 23.94 mm），旋转 RPE 更好（0.123° vs 0.464°）；**mono 并不是米制系统，不能把 Sim3 对齐后的 0.1545 m 当成"米制精度优于 VINS"**。VINS 为未调参默认+无回环；两类方法（单目稀疏 SLAM vs 双目惯性滑窗 VIO）差异复杂，本报告不做胜负总评。

### 6.3 结论（限定）

1. 本次 MH_01_easy 单次实测：**ORB-SLAM3 纯单目可稳定运行、零丢失零重定位、初始化极快（0.15 s 数据时间）**，但**精度显著低于同库 stereo-inertial**（同 Sim3 口径 7.44×；headline 口径 3.79×；RPE 1 s 平移 3.17×），主要来自单目尺度漂移（中段 0.393 m 峰值）与更小前端（600×350/1000 特征）。
2. 单目旋转 RMSE（1.190°）与 stereo-inertial（1.209°）相当，说明姿态估计不是主要短板；**平移/尺度是**。
3. 单目 Sim3 ATE 与 VINS 的 Sim3 ATE 同量级（0.155 vs 0.163 m），但对齐口径与系统类型不同；不能据此说单目优于 VINS 或优于 stereo-inertial。
4. 本结果只代表上游默认 mono_euroc 配置在 MH01_easy 的 1 次运行；未调参、未重复、未做其它序列/消融。

---

## 7. 局限与诚实说明

- **单目固有**：无绝对尺度；全局 Sim3 只能吸收一个常数尺度，不能吸收段内尺度漂移（Q2 0.226 m vs Q1 0.032 m 即证据）；SE3 主指标对 mono 不适用（3.47 m 仅说明原始尺度非米制）。
- **初始化时间定义**：报告的是"cam0 首帧→首条保存位姿"的**数据时间**（0.15 s / 3 帧），并非内部两视图初始化完成的精确 wall 时间；离线快进下未打点 wall 初始化；ORB-SLAM3 mono 内部初始化事件可能早于首条输出。VINS/stereo 的同类数字也是首条输出口径。
- **丢失/重定位**：由轨迹 50 ms 网格缺口（0 缺口）+ 日志 `Track Lost`/`Relocalized!!`（0 行）双重判断；`Track Lost...` 走 `Verbose::PrintMess`，若 verbosity 被调低可能不打印，故主要依赖轨迹缺口（可靠：丢失帧会被 `SaveTrajectoryEuRoC` 跳过并在恢复后产生缺口）。MH01 本次确实无缺口。
- **KFs 计数**：`kf_MH01.txt` 316 行（316 唯一时间戳），日志 `Map 0 has 315 KFs`；未深究差异，两者原样记录；初始地图 271 点，最终地图点数未统计/导出。
- **配置差异非受控**：mono 600×350 / 1000 特征 vs stereo-inertial 752×480 / 1200 特征/图 + 双目 + IMU；wall/精度差距不能分解到各因素；未做"mono 原尺寸"或"stereo 无 IMU"等消融。
- **单次/单序列/无调参**：1 次运行、仅 MH01_easy、上游默认、无误差棒/重复性；不能外推到其它 EuRoC 序列、真实动态场景或最终选型。
- **地图与稠密**：单目 ORB-SLAM3 仍是稀疏 ORB 特征图（初始 271 点、1 map），**无稠密点云/网格/占据栅格**；本报告只评轨迹，不评地图质量/回环事件（日志仅显示 1 map、无回环/合并记录；不宣称发生过回环）。
- **不与自研 mono_vo 混淆**：本基线完全来自上游 ORB-SLAM3 `mono_euroc`，未使用/未修改自研 mono/IESKF 代码；自研单目 VO 的实测不在本报告。
- **代码状态**：仅对示例做了快进 pacing 补丁（`ORB_REALTIME` 门控，与 task-8 stereo-inertial 示例补丁同思路），算法库 `libORB_SLAM3.so` 与 task-8 相同、未改；viewer=false 原本如此；配置原样。
- **可复算性**：`eval.json`、`metrics_mono.json`、`metrics_mono.csv` 由脚本从原始 `f_MH01.txt` + GT + `sensor.yaml` 自动生成；`f_MH01.txt` 保留未改；对齐仅在评测输出副本中。

---

## 8. 复现命令

```bash
# --- WSL: 构建 mono_euroc（已有 ORB 库；-j1；先 swapon） ---
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/07_build_mono_euroc.sh
#   = swapon /swapfile; python3 scripts/wsl/patch_mono_fastmode.py; cd build; timeout 900 make -j1 mono_euroc

# --- WSL: 运行纯单目 MH01（离线快进；viewer off） ---
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/08_run_mono_euroc.sh
#   产物 results/orbslam3_mono/{f_MH01.txt,kf_MH01.txt,run_meta.json}；日志 logs/run_mono_euroc*.log
```
```powershell
# --- Windows: 单目评测 + 汇总 + 作图 ---
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py scripts\evaluate_mono_euroc.py `
  --raw results\orbslam3_mono\f_MH01.txt `
  --sensor-yaml ..\datasets\Euroc\MH_01_easy\mav0\cam0\sensor.yaml `
  --gt ..\datasets\Euroc\MH_01_easy\mav0\state_groundtruth_estimate0\data.csv `
  --log logs\run_mono_euroc.log `
  --out-json results\orbslam3_mono\eval.json `
  --out-body-tum results\orbslam3_mono\mono_mh01_body_twc_to_body.tum `
  --out-aligned-tum results\orbslam3_mono\mono_mh01_aligned_tum.txt
& $py scripts\make_mono_metrics.py      # → metrics_mono.json / metrics_mono.csv；更新 build_summary.json
& $py scripts\plot_mono_eval.py        # → results/orbslam3_mono/mono_vs_stereo_mh01.svg（PNG 由 Edge 截图）
```
数据/GT/ORB 库的获取与构建历史见主报告 `00_Euroc_实测对比报告.md`、`README.md`、`results/orbslam3/ORB_BUILD_AND_RUN.md`。

---

## 9. 附录：关键日志/文件

- 构建：`logs/build_mono_euroc.log`（exit 0，5 s，30 objects，binary 99,832 B）；`patches/orbslam3_mono_fastmode.patch`
- 运行：`logs/run_mono_euroc.log`（60 行；init 271 点 → 1 map/315 KFs → 保存）、`logs/run_mono_euroc_time.log`（Elapsed 1:59.21，max RSS 900,068 KB，exit 0）、`logs/run_mono_euroc_console.log`、`results/orbslam3_mono/run_meta.json`
- 评测：`logs/eval_mono_euroc.log`、`logs/make_mono_metrics.log`、`logs/plot_mono_eval.log`；`results/orbslam3_mono/{eval.json, mono_mh01_aligned_tum.txt, mono_mh01_body_twc_to_body.tum}`（本次单目基线不做 overlap 重对齐，直接在全匹配段评测；与 stereo/VINS 的公共窗对照保留在主报告）
- 汇总：`metrics_mono.json`、`metrics_mono.csv`、`results/build_summary.json`（`orbslam3_mono`）
- 图：`results/orbslam3_mono/mono_vs_stereo_mh01.png`、`.svg`
- 既有：`00_Euroc_实测对比报告.md`（v2.0，stereo-inertial/VINS）、`metrics.json`、`metrics.csv`、`README.md`

*本报告 v1.0 结束。所有数字可在上述 JSON/CSV、原始轨迹与日志中复核；单目指标口径（Sim3、相机→body、RPE 缩放）与既有 stereo/VINS 的差异已在 §4/§6 明示。*

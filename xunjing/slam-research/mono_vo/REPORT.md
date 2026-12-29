# mono_vo — 自研纯单目无 IMU VO 引擎：实现与 host 实测报告（task-15）

**日期：** 2026-12-28　**位置：** `xunjing/slam-research/mono_vo/`　**引擎版本：** `xunjing_mono_vo 1.1.0`（API 1.1.0）
**性质：** 自研纯单目、无 IMU、OpenCV-only 的特征重投影 VO 最小引擎 + host 实测（Isaac P0 100 帧 / EuRoC MH01 600 帧与全 3682 帧）。
**诚实边界：** 这是 **VO**，不是 VIO；**无 BA、无滑窗、无回环、无重定位**；单目尺度任意；结果只来自 host（WSL OpenCV 4.2），Android 端由 android-build 另行集成实测。所有数字来自真实运行产物（`results/`），未调 GT、未伪造。

---

## 0. 结论摘要

| 数据（host） | 帧数 | 首次 TRACKING | TRACKING 帧 | 自动 reset | 初始化/重启 | 平均处理 ms/帧 | 关键精度（Sim3 对齐 ATE；单目尺度任意） |
|---|---:|---:|---:|---:|---:|---:|---|
| **Isaac P0 cam0**（640×480） | 100 | frame **36**（t=1.80 s） | **64/100**（初始化后 100%） | 0 | 36 帧 / 0 restart | **6.1–9.0 ms**（三次运行；最终 run_host_eval 6.1，中位 5.1） | 整段 36..99：Sim3 **ATE 4.19 mm**、terminal 0.97 mm、姿态(方向锚定) 0.42°、RPE1s 12.0 mm/0.19° |
| **EuRoC MH01 前 600 帧**（752×480，原始图+去畸变） | 600 | frame **4**（≈0.15 s） | **556/600（92.7%）**；初始化后 98.2% | **2** | 34 帧 / 12 restarts | **10.9–15.5 ms**（三次运行；最终 run_host_eval 10.9，中位 12.2） | 整段跨 reset：Sim3 ATE 146.9 mm；最长连续段 4..282（279 帧, 13.0 s, GT 4.82 m）：**Sim3 ATE 45.2 mm**、terminal 179 mm、姿态 1.31°、RPE1s 59.1 mm/1.64° |
| **EuRoC MH01 全序列**（3682 帧，182 s） | 3682 | frame **4** | **3624/3682（98.4%）**；初始化后 99.4%；移动段 98.5%（3008/3053） | **3** | 37 帧 / 12 restarts | **13.5 ms**（中位 13.0） | 整段跨 reset：Sim3 ATE **1.55 m**（RPE1s 0.229 m/1.84°）；最长连续段 1083..2855（1773 帧, 88.6 s, GT 路径 53.4 m）：**Sim3 ATE 0.927 m**、terminal 0.686 m、RPE1s 0.179 m/1.33°；其余移动段 ATE 8–89 mm |

**一句话**：纯单目 VO 在真实数据上**能可靠初始化并连续跟踪**——EuRoC 全 182 s 中 98.4% 帧 TRACKING（移动段 98.5%），Isaac P0 初始化后 100% 跟踪；
但**没有 BA/回环**：EuRoC 88.6 s 连续段累积漂移约 0.93 m（53 m 路径），整段跨 3 次 reset 的 ATE 1.55 m；RPE1s 0.229 m 比 VINS-Fusion（紧耦 VIO，2.4 cm/0.46°）差约 10×/4×。
**这是一个可用、可集成的纯单目 VO 原型，不是 VINS 级 VIO/SLAM。**

---

## 1. 实现（纯单目、无 IMU）

**源码（Android 只需复制 2 个文件）**：`include/mono_vo_engine.h` + `src/mono_vo_engine.cpp`；
依赖 OpenCV `core, imgproc, calib3d, video`；**无 Eigen、无 IMU/Sensor 读取、无文件 I/O、无线程、无 POSIX、无全局可变状态**（`tools/mono_vo_cli.cpp` 为 host 读图/写结果用；不在引擎库）。
API 约定见 `include/mono_vo_engine.h`、`docs/ANDROID_API.md`、`README.md`。

| 模块 | 实现 |
|---|---|
| 特征/跟踪 | 左目灰度图 Shi-Tomasi（quality 0.03, minDist 10, block 7；边界 8 px mask）；KLT（31×31/4 层 Isaac；41×41/4 层 EuRoC）+ **前后向一致性**（Isaac 5 px；EuRoC 25 px）；缺特征时自动补点（目标 320/400；单帧最多 120/150） |
| 去畸变 | `dist_coeffs` 非空时每帧 `initUndistortRectifyMap`/`remap` 到同 K、同朝向针孔帧（EuRoC D 来自 cam0/sensor.yaml）；`features2d` 输出**原始输入像素坐标**，`features2d_undistorted` 输出去畸变坐标；D 为空时两者相同 |
| 初始化（两视图，单目） | 顺序 KLT 跟踪参考帧特征；当**中位位移 ≥ 阈值**（Isaac 10 px / EuRoC 18 px）时：`findEssentialMat(RANSAC, 1.5 px)` → `recoverPose` → `triangulatePoints`；要求 E inlier 比例 ≥0.5、好三角化点 ≥40/60、**中位三角化角 ≥2.0°/2.5°**。成功后世界系 = 参考帧相机系（`T_wc=I`），**尺度约定：两初始化帧相机中心距 = 1.0 world unit（recoverPose 单位平移）→ 任意、非米制** |
| 位姿（每帧） | `solvePnPRansac`（3D 世界路标 ↔ 当前左目去畸变像素；ITERATIVE，useExtrinsicGuess=上一帧，300 iter，reproj 2.5/3.0 px）→ `solvePnPRefineLM` → 重投影 ≤3.5/5.0 px 的 inlier 轨迹；`pnp_min_inliers=12`；输出 **T_wc (camera→world)**、row-major `R_wc[9]`、`t_wc[3]` |
| 地图 | **锚帧三角化**：每条无 3D 的 2D 轨迹保存 anchor 观测 + anchor 位姿；当前帧距 anchor ≥2 帧且**三角化角 ≥2°**、正深度、两视角重投影 ≤2.5/3.0 px 才入库（`new_landmarks`）；有 3D 的轨迹用 PnP inlier 维护（失败则丢轨迹）；地图只增不删（无 BA） |
| 失败/恢复 | KLT 幸存过少（<min_tracked 20）或 PnP 失败/inlier<12 → `LOST`（保持位姿、保留轨迹下一帧重试）；连续 `max_lost_frames=5` 帧 → `RESET`（清图、重开两视图初始化，`resets_total++`）；初始化 80 帧未成功 → 重启参考帧（`init_restarts_total++`）；`reset()` 手动清会话 |
| 统计/输出 | 状态、位姿、2D 点（raw+undistorted+track id+landmark id+age）、3D 点子集（id,x,y,z,obs,created_frame；全量数在 stats）、相机内参/`geometry_K`、逐帧统计（klt_survived/tracked/tracked_with_landmark/pnp_corr/inliers/new_features/new_landmarks/map_points/init_attempt_frames/total_init_frames/first_tracking_frame/resets_total/init_restarts_total/reset_this_frame/lost_this_frame/reproj_rmse/median/init_parallax/init_tri_angle/process_ms/track_ms/pnp_ms/triangulation_ms） |
| Preset | **`monoVoPresetIsaac()` / `monoVoPresetEuroc()`**（API 1.1.0 新增；host CLI `--dataset isaac|euroc` 直接调用，Android 调同一函数 → native 默认 = CLI 默认 = 本报告结果）。详见 §2/`docs/ANDROID_API.md` |

**未实现（不得误称）**：IMU/VIO、局部/全局 BA、滑窗边缘化、回环、重定位、描述子匹配/重投影跟踪、多线程、Android 运行实测（android-build 负责）。
**GT 使用**：引擎/CLI 完全不读 GT；只有 `scripts/evaluate_mono_vo.py` 读 GT。所有阈值/预置来自图像运动/噪声特性与（Task 要求的）host 调参，不用 GT 调参。

---

## 2. 最终 presets（与 Android 共享，唯一来源 = 引擎函数）

```cpp
MonoVoConfig cfg = monoVoPresetIsaac();   // Isaac P0 cam0: 640x480, fx=fy=480, cx=320, cy=240, D={}
// 或
MonoVoConfig cfg = monoVoPresetEuroc();   // EuRoC MH01 cam0: 752x480 + 原始 K/D
```
- **Isaac**：`target=320, quality=.03, minDist=10, klt_win=31, klt_levels=4, fb=5.0, max_new=120, pnp_reproj=2.5, keep_reproj=3.5, init_min_disparity=10, init_min_angle=2.0, init_min_points=40, init_min_tracked=40, init_max_frames=80, tri_gap=2, tri_angle=2.0, tri_reproj=2.5, tri_anchor_age=60, max_lost=5`。
- **EuRoC**：`target=400, quality=.03, minDist=10, klt_win=41, klt_levels=4, fb=25.0, max_new=150, pnp_reproj=3.0, keep_reproj=5.0, init_min_disparity=18, init_min_angle=2.5, init_min_points=60, init_min_tracked=40, init_max_frames=80, tri_gap=2, tri_angle=2.0, tri_reproj=3.0, tri_anchor_age=80, max_lost=5`。
- 结构体 `MonoVoConfig` 字段自身默认值是保守基础默认（fb=5、win=31、init=15/3.0/60、max_lost=3 等），**不是** EuRoC 预设；请使用 preset 函数（CLI 也如此）。

---

## 3. 评测口径（单目特有）

- **GT→相机**：`T_WC_gt = T_WB_gt · T_BS(cam0→body)`；Isaac：R=[[0,0,1],[−1,0,0],[0,−1,0]], t=(0.22,0.06,0.50)；EuRoC：cam0/sensor.yaml 的 T_BS。引擎去畸变保持同 K/同朝向，故估计相机系 = 原始 cam0 光学系。GT 只由评测脚本使用；按最近时间戳匹配（Isaac 4 ms / EuRoC 11 ms）。
- **尺度**：单目任意尺度（初始化两帧相机中心距=1 world unit）。**主 ATE = Sim3 Umeyama（尺度+SE3）对齐**后的相机中心误差 RMSE；**SE3（无尺度）ATE 仅诊断**（Isaac/EuRoC 上无意义地大，因为估计单位不是米）。RPE 使用 **Sim3 对齐后的轨迹**（平移误差单位为 GT 米，来自全局单一尺度）。
- **姿态**：同时给 `rot_rmse_deg_orientation_anchored`（首帧姿态锚定，避免近直线轨迹的位置对齐旋转不可观）与 `rot_rmse_deg_sim3_aligned`（位置 Sim3 对齐后的旋转；近直线/跨 reset 时不可靠，仅参考）。
- **reset**：自动 reset 会重置世界系与任意尺度（轨迹跳变）。因此报告同时给 **whole trajectory**（跨 reset，按原样对齐）与**每个连续 TRACKING 段**（每段各自 Sim3 对齐）；**跨 reset 的 whole ATE 受跳变影响，不能单独当精度指标**。
- **静态区间**：EuRoC GT 有长时间静止（全序列约 frames 395..896 静止 25 s，另有开头 0..20、结尾 3660..3681 等；见 `results/euroc_mh01_motion_profile.json`、`scripts/probe_gt_motion.py`、`scripts/probe_gt_motion_full.py`）；**静止段的 ATE 不能当移动精度成就**，下文明确区分。
- **帧状态**统计来自 `frames.csv`；`tracking_success_rate` 含初始化帧；另给 `tracking_success_rate_after_init`。处理耗时 `process_ms` 为引擎 `process()` 内计时（不含 PNG 解码/写盘），wall 含读图与写盘。

---

## 4. Isaac P0 结果（100 帧，640×480，cam0）

**运行状态**：`frames=100`；INITIALIZING **36**、TRACKING **64**、LOST 0、RESET 0；`first_tracking_frame=36`（t=1.80 s，前 0.5 s 静止 + 慢速前进 1.26 m/4.95 s → 等视差 10 px/2.0°/40 点）；`init_restarts=0`；初始化后跟踪率 64/64=100%；map 峰值 302（均值 142）；wall 2.74–3.97 s；**mean process 6.1–9.0 ms**（三次运行；最终 `run_host_eval`：6.06 ms，median 5.13, p95 9.06；track 3.84, pnp 0.22, triangulation 1.85 ms/帧）。

| 指标（段 36..99，n=64，3.15 s，GT 路径 0.903 m） | 值 |
|---|---:|
| **Sim3 ATE RMSE** | **4.19 mm**（mean 3.42, median 2.68, p95 7.58, max 9.53 mm） |
| terminal 误差 | **0.97 mm** |
| SE3（无尺度）ATE 诊断 | 0.558 m（尺度任意，仅诊断；Sim3 scale 0.3514） |
| 姿态 RMSE（方向锚定） / max | **0.419°** / 0.578° |
| 姿态 RMSE（Sim3 对齐；近直线轨迹不可靠） | 3.17°（仅参考；collinearity 0.018） |
| RPE 0.5 s 平移 / 旋转 | **8.25 mm / 0.122°**（54 pairs） |
| RPE 1.0 s 平移 / 旋转 | **11.98 mm / 0.191°**（44 pairs） |
| 后 1/4 段 ATE | 1.70 mm |
| 路径长度 GT / est | 0.903 / 0.933 m（+3.4%） |
| 匹配 / 覆盖 | 64/64（100%） |

**解读**：
- Isaac P0 单目 VO 初始化后 64/64 帧跟踪、Sim3 ATE 4.2 mm、0.42°（方向锚定）——与 task-11 双目 VO（100/100，5.4 mm）量级相当，但**纯单目只覆盖 64/100 帧**（前 36 帧用于等视差初始化；双目可第 0 帧起定位）。单目无尺度约束，Sim3 scale=0.351（1 unit ≈ 0.35 m，来自初始化两帧位移；非米制）。
- 初始化阈值对比（不调 GT，只按初始化速度/跟踪连续性选）：保守基础 15 px/3.0°/60 → frame **47**、53/100、4.7 mm；改为 preset 的 10 px/2.0°/40 → frame **36**、64/100、4.2 mm（采用）；另 12 px/2.5°/50 → frame 40 且出现 1 次 reset（28+31 帧、整段 3.6 mm，未采用）。见 `results/isaac_p0_mono_early1/`、`_early2/`。
- 注意 P0 的 IMU 近理想、运动慢、纹理好；本结果不应外推到快速运动/弱纹理/真实仓库。
- 对照：同 Isaac 上 task-5 点到面 IESKF 闭环位置 RMSE 134.7 mm / task-9 加固 101.8 mm（但覆盖 100 帧且有 GT 首帧地图+IMU 辅助）；单目纯 VO 4.2 mm（64 帧）显著更好，但不是同一任务/覆盖，仅作量级参考。

---

## 5. EuRoC MH01 结果（cam0，752×480，原始图+D 去畸变）

### 5.1 前 600 帧（30 s；最终 preset：klt_win=41, fb=25, max_lost=5）

**运行状态**：`frames=600`；INITIALIZING 34、TRACKING **556**、LOST 8、RESET **2**；`first_tracking_frame=4`（≈0.15 s）；`init_restarts=12`；初始化后跟踪率 556/(600−34)=**98.2%**；mean map 1659（max 4665，final 1247）；wall **18.08–30.13 s**（同配置多次运行）；**mean process 10.9–15.5 ms**（三次运行：sweep 11.3、重跑 15.49、最终 `run_host_eval` 10.94 ms；最终 run median 12.18, p95 14.67；track 6.02, pnp 0.71, triangulation 3.57 ms/帧）。
matched GT 538/556（96.8% 的 TRACKING 位姿匹配 GT；未匹配主因 GT 起点比 cam0 晚 1.07 s）。

| 指标 | 整段（跨 2 reset） | 段 0：4..282（279 帧） | 段 1：292..304（13 帧） | 段 2：336..599（264 帧） |
|---|---:|---:|---:|---:|
| 时长 / GT 路径（匹配帧） | 28.85 s / 6.995 m | 13.00 s / 4.82 m | 0.60 s / 0.35 m | 13.15 s / 1.11 m |
| **Sim3 ATE RMSE** | **146.9 mm** | **45.2 mm** | 42.6 mm | 2.5 mm ⚠ |
| ATE mean / median / p95 / max | 128.7 / 98.4 / 278.3 / 355.6 mm | — | — | — |
| terminal | 98.4 mm | 179.1 mm | 90.6 mm | 0.4 mm |
| 姿态（方向锚定） | 12.22° | **1.31°** | 1.34° | 1.62° |
| 姿态（Sim3 对齐，仅参考） | 55.12° | — | — | — |
| RPE 0.5 s 平移 / 旋转 | 44.85 mm / 1.365° | — | — | — |
| RPE 1.0 s 平移 / 旋转 | 84.06 mm / 3.784° | **59.1 mm / 1.64°** | n/a（<1 s） | 3.7 mm / 0.50° ⚠ |
| 路径 GT / est | 6.995 / 5.823 m | 4.82 / 5.04 m | 0.35 / 0.43 m | 1.11 / 1.12 m |
| Sim3 scale | 0.1058 | 0.122 | 0.144 | 0.199 |

⚠ **段 2 的 2.5 mm 不能当移动精度**：EuRoC MH01 的 GT 相机约 **frames 395..896 静止**（约 19.75–44.8 s；GT 路径 25 s 内 <1 cm，见 `results/euroc_mh01_motion_profile.json`）。段 2（336..599）前 59 帧（336..394）移动、后 205 帧静止；其 ATE 被静止尾段主导。**移动精度应看段 0（13 s、GT 4.82 m、ATE 45.2 mm、terminal 179 mm、姿态 1.31°）与段 1；以及全序列的移动段（§5.2）**。

**解读**：最终 preset 把 EuRoC 600 帧的 TRACKING 从最初 370/600 提到 556/600、reset 从 8 降到 2；最长连续段 4..282（279 帧、13 s 连续跟踪含快速手持运动）Sim3 ATE 4.5 cm、RPE1s 5.9 cm/1.64°。但整段跨 2 次 reset 的 Sim3 ATE 146.9 mm（世界/尺度重置+漂移）；terminal 179 mm（段 0 末端）；说明无 BA 的漂移仍明显。

### 5.2 全序列 3682 帧（182 s）

**运行状态**：`frames=3682`；INITIALIZING 37、TRACKING **3624（98.42%）**、LOST 18、RESET **3**、ERROR 0；`first_tracking_frame=4`；`init_restarts=12`；初始化后跟踪率 3624/(3682−37)=**99.42%**；matched 3592/3624（99.1%）；mean map **10941**（max 24277；final 330；地图只增不删 → 长序列内存/计算随地图增长，Android 需关注，必要时后续加剪枝）；wall **164.0 s**；**mean process 13.53 ms**（median 12.97, p95 18.92；track 7.49, pnp 1.07, triangulation 4.36 ms/帧）；平均每帧 72 ms?（不，process 13.5 ms；wall 164 s 含 PNG 解码+写盘）。
**移动覆盖（GT 运动剖面，独立诊断）**：全序列 3053 移动帧中 **TRACKING 3008（98.5%）**；629 静止帧中 616（97.9%）；LOST 移动 13 / 静止 5；RESET 移动 2 / 静止 1；INITIALIZING 移动 30 / 静止 7。GT 路径（相机中心，匹配帧）80.11 m；估计路径 71.45 m。

**状态时间线（连续段）**：INIT 0..3 → **TRACK 4..282** → LOST 283..286 → RESET 287 → INIT 288..291 → **TRACK 292..304** → LOST 305..308 → RESET 309 → INIT 310..335 → **TRACK 336..664** → LOST 665 → **TRACK 666..993** → LOST 994 → **TRACK 995..1081** → LOST 1082 → **TRACK 1083..2855** → LOST 2856 → **TRACK 2857..2929** → LOST 2930 → **TRACK 2931..3567** → LOST 3568 → **TRACK 3569..3661** → LOST 3662..3665 → RESET 3666 → INIT 3667..3669 → TRACK 3670..3681（12 帧；GT 已接近结束，<10 匹配，未入分段表）。

**整段（跨 3 reset；仅参考）**：matched 3592；时长 181.85 s；**Sim3 ATE 1.547 m**（mean 1.287 / median 0.874 / p95 2.876 / max 4.400 m）；terminal 4.400 m；SE3 10.17 m（任意尺度，仅诊断）；Sim3 scale 0.2861；姿态（方向锚定）27.57°；RPE0.5s 未列；**RPE1.0s 0.229 m / 1.84°**；后 1/4 段 ATE 2.409 m；GT 路径 80.11 m / est 71.45 m。**含 reset 跳变与尺度重置，不应单独当精度结论。**

**逐连续段（各自 Sim3 对齐；移动/静止按 GT 剖面）**

| 段 | 帧范围 | n | 时长 | GT 路径 | est 路径 | Sim3 ATE | terminal | 姿态(方向锚定) | RPE1s 平移/旋转 | 备注 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| 0 | 4..282 | 279 | 13.0 s | 4.82 m | 5.04 m | **45.2 mm** | 179.1 mm | 1.31° | 59.1 mm / 1.64° | 移动 |
| 1 | 292..304 | 13 | 0.6 s | 0.35 m | 0.43 m | 42.6 mm | 90.6 mm | 1.34° | n/a | 移动（短） |
| 2 | 336..664 | 329 | 16.4 s | 1.12 m | 1.15 m | 2.3 mm ⚠ | 0.8 mm | 1.65° | 3.3 mm / 0.44° | 336..394 移动 + 395..664 静止；**静止主导** |
| 3 | 666..993 | 328 | 16.35 s | 1.19 m | 2.30 m | 67.7 mm | 159.5 mm | 2.70° | 109.3 mm / 1.59° | 666..896 静止 + 897..993 移动；est 路径高估 |
| 4 | 995..1081 | 87 | 4.3 s | 2.35 m | 2.84 m | 88.6 mm | 137.9 mm | 8.34° | 278.5 mm / 3.13° | 快速运动，最差短段 |
| 5 | 1083..2855 | **1773** | **88.6 s** | **53.36 m** | 46.63 m | **926.9 mm** | 686.3 mm | 15.32° | 178.5 mm / 1.33° | **最长连续段；无 BA 累积漂移明显；est 路径少 12.6%** |
| 6 | 2857..2929 | 73 | 3.6 s | 1.34 m | 1.60 m | 11.3 mm | 8.4 mm | 0.28° | 17.9 mm / 0.21° | 移动，好 |
| 7 | 2931..3567 | 637 | 31.8 s | 13.36 m | 16.39 m | 71.7 mm | 280.8 mm | 1.04° | 37.9 mm / 0.23° | 31.8 s 连续；est 路径高估 |
| 8 | 3569..3661 | 93 | 4.5 s | 1.27 m | 1.38 m | 8.3 mm | 13.3 mm | 0.31° | 18.0 mm / 0.22° | 移动，好 |

**解读（诚实）**：
1. **跟踪连续性很好**：全 182 s 仅 3 次自动 reset；移动段 98.5% 帧有 pose；最长连续段 1773 帧（88.6 s）未丢跟。说明单目两视图初始化 + KLT + PnP + 锚帧三角化 + 失败重试在 MH01 上工作可靠。
2. **但精度远非 VINS 级**：长连续段（53.4 m 路径、88.6 s）ATE 0.927 m、terminal 0.686 m、姿态 15.3°；RPE1s 0.179 m/1.33°；整段跨 reset 1.55 m；尺度在段间从 0.12 漂到 0.69（任意尺度 + 无 BA/尺度约束）→ 路径长度偏差 ±13–35%。**没有 BA/回环的纯单目 VO 在 1–2 分钟尺度必然漂移**；这正是 task-15 允许“尽量加轻量局部优化”的部分——时间盒内**未实现 BA/局部优化**（见 §8 限制）。
3. 部分小段的低 ATE（2.3 mm/8.3 mm）出现在**静止或很慢**区间或很短段；不能概括全序列。最差短段 4（4.3 s、快速运动）ATE 88.6 mm、姿态 8.34°，反映快速运动下 KLT/PnP 与初始化后地图质量仍不足。
4. 与 VINS-Fusion（euroc_eval，**紧耦合 stereo+IMU VIO**，全序列 182 s）：VINS ATE 0.252 m、旋转 RMSE 2.096°、RPE1s 0.0239 m/0.464°、1831 位姿覆盖 99.94%、realtime 0.807×。本纯单目 VO：全序列移动段跟踪 98.5%（可比）、但整段 ATE 1.55 m、长段 0.93 m、RPE1s 0.229 m/1.84° → **平移 RPE 差约 10×、姿态差约 4×、全局位置差数倍**。**本原型不能替代 VINS；但作为无 IMU、纯单目、无 BA 的最小 VO，已真实跑通全序列并量化了差距与失败模式。**
5. 与 task-11 双目 VO（EuRoC 600 帧：ATE 56.4 mm，但仅 190/200 成功、3 resets；不同的 preset/数据长度）相比：单目 600 帧的 279 帧连续段 ATE 45.2 mm 在相近量级，但单目全长漂移更大（无尺度约束/无深度初始化）；双目深度初始化显著帮助尺度稳定。不同实现/调参，不可直接排名。

---

## 6. 失败 / 漂移 / 调参记录（如实）

### 6.1 关键 bug（已修，全部记录）
- **EuRoC 600 帧 0 TRACKING（最初）**：去畸变 `remap` 复用了同一个 `gray_buf`，而 `prev_gray = gray` 与之共享 cv::Mat 数据 → 下一帧覆盖 prev_gray → KLT 看到两帧完全相同图像，视差恒 0.00（debug 实测 600 帧 `parallax=0.00`）→ 两视图初始化永不触发（`init_restarts=7` 也无效）。修复：每帧 remap 到新的临时 `cv::Mat`（ref-count 保活上一帧）。修复后 frame 7 即初始化。**该 bug 只在 D 非空（remap 路径）出现；Isaac D 为空不受影响（故 Isaac 先跑通）。** 修复后首版 EuRoC preset（fb=12, win=31, max_lost=3）：TRACKING 370/600、resets 8、init_restarts 108、mean 21.9 ms；段 ATE：27..78（52 帧）35.2 mm、136..190（55 帧）53.0 mm、338..355 5.5 mm、377..389 1.4 mm、397..599 0.3 mm（静止）→ 频繁丢跟/reset 导致碎片化。

### 6.2 EuRoC KLT 参数 sweep（600 帧，最终 preset 选择依据；只按跟踪率/reset/耗时选，不按 GT 选）
| 变体（相对 EuRoC 基础 preset） | TRACKING | resets | first TRACK | init_restarts | mean ms | 最长段 / ATE | whole Sim3 ATE |
|---|---:|---:|---:|---:|---:|---|---:|
| fb=20, max_lost=5 | 557/600 | 3 | 5 | 15 | 12.4 | 213 帧 (5..217) / 26.9 mm | 108.2 mm |
| **fb=25, klt_win=41, max_lost=5（采用）** | **556/600** | **2** | **4** | 12 | **11.3** | **279 帧 (4..282) / 45.2 mm** | 146.9 mm |
| fb=15, win=41, max_lost=5, tri_gap=1, tri_angle=1.5 | 519/600 | 1 | 7 | 49 | 10.9 | 254 帧 (7..260) / 23.0 mm；335..599 265 帧 / 39.3 mm | 112.1 mm |
| fb=20, win=41, max_lost=6, tri_gap=1, tri_angle=1.5, target=450 | 555/600 | 3 | 6 | 12 | 17.0 | 275 帧 (6..280) / 74.9 mm | 103.7 mm |

- **采用 fb25_win41_lost5**（lead 认可）：TRACKING 92.7%、resets 2（最少之一）、first TRACK 4、最长连续段 279 帧、平均 ms 最低；缺点是长段 ATE 45.2 mm 高于 fb20 的 26.9 mm（但 fb20 多 1 次 reset、段更短）。无进一步无限 sweep；保留 `results/sweep_*` 原始产物可复查。
- 结论：EuRoC 手持快动下，**KLT 前后向阈值 12→25 px + 窗口 31→41** 是减少失跟的关键；`max_lost_frames` 3→5 避免把短暂失跟立刻变成 reset。放宽 FB 可能保留错误匹配，但 PnP-RANSAC / 初始化 RANSAC 做了几何剔除。

### 6.3 仍存在的失败模式
- **无重定位/描述子**：KLT 失跟后只能靠同一批幸存轨迹继续，若大面积失跟则 5 帧后 reset；全序列 3 次 reset + 18 LOST 帧。
- **初始化重启多（12 次）**：初始化期间 KLT 幸存 < `max(40, ref_cnt/3)` 或 80 帧未成功即重启参考帧；全序列 37 初始化帧（其中不少是 reset 后的短 init）。不是 reset，但造成 INITIALIZING 帧。
- **地图只增不删**：全序列平均 10.9k/峰值 24.3k 路标 → process 均值 13.5 ms（host）；长时内存/耗时增长，Android 应对 `max_map_points_output` 限制显示输出、引擎内部后续应加地图剪枝/BA（未做）。
- **快速运动**：段 4（4.3 s、2.35 m）ATE 88.6 mm、姿态 8.3°；快速段 KLT 与 PnP 仍退化。
- **尺度漂移**：段 scale 0.12→0.69；路径长度 −12.6% ~ +22.7%；monocular 固有，无 BA/IMU 无法消除。
- **LOST 帧保持旧位姿并写入 TUM？** 不——CLI 只写 `pose_valid` 的帧到 `trajectory_tum.txt`；LOST/RESET 帧不写 TUM（`features2d` 等仍输出）。因此轨迹在 reset 间有断点，评测按有效位姿匹配。

---

## 7. 性能 / 资源（host，仅参考）

| 数据 | 平均 process | 中位 | p95 | track | pnp | triangulation | wall（含读图/写盘） | 帧数 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Isaac P0 100 帧（三次运行范围） | 6.1–9.0 ms | 5.13–7.01 | 9.06–13.07 | 3.84–6.70 | 0.22–0.24 | 1.85–1.99 | 2.74–3.97 s | 100 |
| EuRoC 600 帧（三次运行范围） | 10.9–15.5 ms | 12.18–16.90 | 14.67–20.90 | 6.02–10.35 | 0.69–0.71 | 3.48–3.57 | 18.08–30.13 s | 600 |
| EuRoC 3682 帧（full） | 13.53 ms | 12.97 | 18.92 | 7.49 | 1.07 | 4.36 | 164.02 s | 3682 |

- host：WSL `Codex-Calib-Noetic-20261109`，g++ 9.4.0，OpenCV 4.2.0，2 vCPU，单线程；GPU 无。
- **Android 预估（非实测）**：640×480 若 D 为空 host 6–9 ms/帧；EuRoC 752×480+D 去畸变 host 11–16 ms/帧。参照 task-13 stereo_vo 模拟器 ARM 转译约 host 6×：约 **40–95 ms/帧** 量级；20 Hz（50 ms/帧）**不保证**，需 android-build 在目标设备/模拟器实测。OpenCV 4.10 与 4.2 数值/耗时会有差异。
- **Android 集成**：见 `docs/ANDROID_API.md`（复制 2 文件、preset、字段、JNI 打包建议、线程约定、640×480 注意、EuRoC 离线回放路径）；本次未在 Android 上运行（android-build 负责）。

---

## 8. 限制 / 未完成（诚实）

1. **仅 VO，无 IMU/VIO**：无预积分、无 IMU 预测、无视觉惯性初始化；不读任何 IMU 文件；不能当作 VIO。
2. **无 BA/滑窗优化/回环/重定位**：路标锚帧三角化后固定；长漂移（88.6 s 连续段 ATE 0.93 m、尺度漂移）未解决；task-15 中“尽量加轻量局部优化”**未实现**（时间盒优先可靠可运行 + Android API/实测）。后续可加：关键帧窗口 BA（pose+landmark）、滑窗边缘化、回环/位姿图、地图剪枝。
3. **单目尺度任意**：输出位姿/地图不是米制；报告 ATE 用 Sim3；RPE 用 Sim3 对齐后的全局尺度；若接入真实导航需外部尺度来源（已知基线/IMU/轮速等）。
4. **reset 语义**：自动 reset 重置世界系/尺度；跨 reset whole 指标受跳变影响；已同时给逐段结果。初始化/丢跟行为在 UI/日志里可通过 `state`、`init_attempt_frames`、`init_parallax_px`、`resets_total` 诊断。
5. **静态区间**：EuRoC 有 ~25 s 静止（ frames 395..896）及首尾静止；静止段的低 ATE 不算移动精度；本报告已显式排除/标注。全序列各段 ATE 受静止/慢速段影响不一，需按上表逐段理解。
6. **只测两条序列**：Isaac P0 100 帧（慢、短、理想渲染）、EuRoC MH01（真实手持）；未测 MH03/05/V1/V2、真实仓库、手机实拍；未做多 seed/参数敏感性（仅 sweep 4 变体 + Isaac 2 变体，记录在案）。
7. **host 数值与 Android 不同**：OpenCV 4.2 vs 4.10、ARM/转译差异；Android 端需重测（android-build）。
8. **无单元测试**：靠真实序列 + 自写评测（`evaluate_mono_vo.py`）验证；诊断脚本/probe 保留；无 sanitizer 检查。
9. **地图增长**（全序列峰值 24k 点、均值 10.9k）+ 无剪枝：内存/耗时随时间增长；`max_map_points_output=256` 只限制 API 返回子集，不限制内部地图（后续需加剪枝/上限）。
10. **`initialized` 语义**：会话级（reset 后仍 true）；当前是否跟踪请看 `state==Tracking`/`pose_valid`（见头文件/文档）。

---

## 9. 产物与复现

### 源码/文档
- `include/mono_vo_engine.h`（公开 API 1.1.0，含 presets）/ `src/mono_vo_engine.cpp`（引擎；Android 只需这两份）
- `tools/mono_vo_cli.cpp`（host CLI；读图/写 TUM/frames.csv/run.json；调用与 Android 相同的 preset）
- `README.md`、`docs/ANDROID_API.md`（Android/JNI 集成）、本报告 `REPORT.md`
- `CMakeLists.txt`

### 脚本
- `scripts/evaluate_mono_vo.py`（Sim3/SE3 ATE、方向锚定姿态、RPE、覆盖率、初始化/丢失/reset/耗时、逐段）
- `scripts/run_host_eval.sh`（构建 + Isaac 100f + EuRoC 600f；`EUROC_FULL=1` 加全序列 + 评测 + summary）
- `scripts/summarize_host.py`（汇总 `results/summary.json`）
- `scripts/sweep_euroc.sh` / `scripts/sweep_isaac.sh`（调参记录，4+2 变体）
- `scripts/probe_gt_motion.py` / `probe_gt_motion_full.py`（GT 运动/静止区间诊断；**只读 GT，不在引擎内**）

### 结果（`results/`）
- `summary.json`（全部最终指标汇总，程序生成）；`euroc_mh01_motion_profile.json`（GT 运动/静止区间与移动/静止 TRACKING 统计）；`summarize_log.txt`
- `isaac_p0_mono/`：`trajectory_tum.txt`、`trajectory_aligned_tum.txt`、`frames.csv`、`mono_vo_run.json`、`calib_used.json`、`metrics.json`、`run_log.txt`、`eval_log.txt`
- `euroc_mh01_mono/`（前 600 帧）：同上
- `euroc_mh01_mono_full/`（全 3682 帧）：同上
- 调参记录：`sweep_fb20_lost5/`、`sweep_fb25_win41_lost5/`、`sweep_win41_gap1_tri15_lost5/`、`sweep_fb20_win41_tri15_t450/`、`isaac_p0_mono_early1/`、`isaac_p0_mono_early2/`（含各自 metrics/rundata）
- 旧 task-9 / task-11 文件与其它目录未改。

**重跑验证**：`scripts/run_host_eval.sh` 已端到端执行 exit 0（Isaac 100 帧 + EuRoC 600 帧；轨迹/ATE/RPE 与上文完全一致，仅耗时随 host 运行波动：本轮 Isaac 6.1 ms、EuRoC 600 10.9 ms）。全序列由单独命令运行（日志 `results/euroc_mh01_mono_full/run_log.txt`，exit 0）；`results/summary.json` 每次重跑后由 `summarize_host.py` 重新汇总。`bash -n` 通过。

### 复现
```bash
wsl -d Codex-Calib-Noetic-20261109 -e bash \
  "/mnt/d/视觉仓储/xunjing/slam-research/mono_vo/scripts/run_host_eval.sh"
# 加全序列（约 165 s wall + 评测）：
#   EUROC_FULL=1 bash scripts/run_host_eval.sh
```
（环境：WSL Ubuntu 20.04 / g++ 9.4.0 / CMake 3.16.3 / OpenCV 4.2.0；无网络依赖；无 IMU；无 Eigen。）

---

## 10. 给下一步的建议

1. **Android 集成（android-build，进行中）**：复制 `include/mono_vo_engine.h` + `src/mono_vo_engine.cpp`；直接 `monoVoPresetEuroc()`；用真实 EuRoC 帧离线回放验证 TRACKING（见 `docs/ANDROID_API.md`）；估计模拟器耗时可能 50–95 ms/帧，20 Hz 不保证。
2. **精度提升（按投入排序）**：① 关键帧局部 BA（pose+landmark，滑窗 5–10 帧）——直接针对 0.93 m 长漂与尺度漂移；② 地图剪枝/质量筛选（观测数/重投影/年龄）以控制内存与鲁棒性；③ 轻量回环/位姿图（长序列全局一致性）；④ 关键帧重定位（描述子）减少 reset 后断点；⑤ 如可接 IMU，则视觉惯性初始化 + 预积分紧耦合（VINS 方向）；⑥ Android 端性能优化（ORB/半直接法替代 KLT、并行化）。
3. **不要**把单目任意尺度结果直接用于米制导航；需要尺度来源。不要把本 VO 与 VINS-Fusion 的 VIO 数字直接比较为等价能力（已在 §5.2 说明差异）。

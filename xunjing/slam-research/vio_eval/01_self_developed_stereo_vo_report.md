# 自研最小双目特征重投影 VO / 松耦合 VIO 原型报告（task-11）

**日期：** 2026-12-28　**位置：** `xunjing/slam-research/vio_eval/stereo_vo/`
**性质：** 自研最小原型、真实 Isaac P0 / EuRoC 图像实测；**不是 VINS-Fusion / ORB-SLAM3 代码**
（未复制、未链接其源码；仅用 OpenCV 基础算子与 `stereo-inertial-iekf` 的 IMU 头文件做松耦合预测）。
所有数值来自程序实测产物（`results/summary.json` 及各 `results/*/metrics*.json`、`vo_run.json`），未手工编造。

---

## 0. 结论摘要（先看，含 VO/VIO/VINS 的明确边界）

| 实验（数据 / 时长 / 融合） | 方法 | 结果（对 GT） | 运行状态 |
|---|---|---|---|
| **Isaac P0**，100 帧，4.95 s，**VO（无 IMU）** | 自研双目特征重投影 VO（KLT + SGBM 深度路标 + PnP-RANSAC/LM） | **ATE RMSE 5.41 mm**（mean 4.79、median 4.17、p95 10.15、max 12.00 mm），终点 5.57 mm；方向锚定姿态 RMSE 0.072°；RPE 0.5 s 5.7 mm/0.054°，1.0 s 6.6 mm/0.064° | 100/100 帧 PnP 成功、0 reset、map 797；均值 80.3 ms/帧（含 SGBM），8.04 s |
| **Isaac P0**，同上，**松耦合 VIO** | 15 维 IMU ESKF 预测 + VO 6-DoF 位姿测量（**loose-coupled，非紧耦合**） | **ATE RMSE 5.24 mm**，mean 4.68、p95 9.82、max 9.98 mm，终点 8.83 mm；方向锚定姿态 RMSE 0.042°；RPE 0.5 s **3.3 mm/0.019°**，1.0 s 5.5 mm/0.027° | 990 IMU 步 + 99 次 pose update；平均 innovation 3.65 mm/0.038° |
| Isaac P0，同上，**纯 IMU 开环**（对照） | 同一初值的 15 维中值传播，无视觉 | **ATE RMSE 0.92 mm**，max 1.27 mm，终点 1.23 mm；RPE 0.5 s 0.7 mm/0.013° | P0 PhysX IMU 近理想 → 开环比 VO/VIO 还准 |
| **EuRoC MH_01 前 200 帧（10 s）**，**仅 VO（无 IMU）** | 同上 VO（经 `stereoRectify` 校正；fb=12 px） | **ATE RMSE 56.4 mm**（mean 48.2、median 40.1、p95 108.1、max 122.0 mm），终点 74.1 mm；Sim3 55.7 mm（scale 1.064）；方向锚定姿态 RMSE 3.18°；RPE 0.5 s 55.0 mm/1.53°，1.0 s 78.4 mm/2.19° | 190/200 PnP 成功、3 resets；38.7 s（10 s 数据） |
| **EuRoC MH_01 前 600 帧（30 s）**，**仅 VO（无 IMU）** | 同上 | **ATE RMSE 180.1 mm**（mean 165.7、median 150.2、p95 311.7、max 367.4 mm），终点 108.9 mm；Sim3 128.1 mm（scale 0.573 诊断）；方向锚定姿态 RMSE 6.26°；RPE 0.5 s 81.5 mm/4.50°，1.0 s 123.8 mm/6.52° | 542/600 PnP 成功、**19 resets**；58.9 s（30 s 数据） |

**一句话**：自研最小双目特征重投影 VO 在 **Isaac P0 上非常准（5.4 mm ATE）**，在 **EuRoC MH01 子集上可用但明显更差**
（10 s 5.6 cm → 30 s 18.0 cm；RPE 秒级 8–12 cm，姿态误差也在变大）；松耦合 VIO 在 Isaac 上将 ATE 略降到
5.2 mm、RPE 0.5 s 从 5.7→3.3 mm、姿态 0.072→0.042°，但 **P0 的理想 IMU 使纯 IMU 开环达到 0.9 mm**，所以
**在 P0 上无法声称“视觉改善了 IMU 定位”**。与 VINS-Fusion 全序列（182 s，ATE 0.252 m，RPE 1 s 0.024 m/0.46°）相比，
本原型**不是同一量级**（长度/难度也不同）：我们的 VO 只跑 20 Hz 帧间 PnP、无 BA/滑窗/回环，EuRoC 30 s 的 RPE 已是
VINS 的约 5 倍、姿态误差约 14 倍，且出现 19 次地图 reset。**这是最小可行 VO 原型，不是可替代 VINS 的 VIO。**

**与点到面 IESKF 的对照（同一 Isaac P0 数据 + 同一 GT）**：此前冻结的 task-5 点到面 IESKF 闭环
（GT 首帧地图锚定、理想 IMU）位置 RMSE **0.1347 m**、终点 0.2436 m（task-9 加固后 0.1018/0.1194 m）；
本自研特征 VO **0.0054 m**、5.6 mm 终点——**特征重投影的位姿精度高 ~25×（对比冻结基线）/ ~19×（对比加固）**。
这实证支持 task-9 的路线判断：真实双目下“特征重投影”远优于“SGBM 深度点到面”；但离成熟 VINS 仍有很大工程差距。

---

## 1. 实际实现了什么（与任务要求的对应）

任务要求：在 `vio_eval` 实现并实际验证最小自研双目特征重投影 VO/VIO 原型，先 Isaac 或 EuRoC 跑出 ATE，
有时间再 IMU 融合；如实区分 VO/VIO/成熟 VINS。

| 项 | 状态 | 说明 |
|---|---|---|
| 自研双目特征重投影 **VO** | **已实现并实测** | `stereo_vo/src/stereo_vo.cpp`：Shi-Tomasi + KLT（前后向）跟踪；新特征由 SGBM 视差在 7×7 中值 → 深度 → 3D 路标；PnP-RANSAC + LM **重投影误差**位姿；frame-to-map |
| **松耦合 VIO** | **已实现并实测（仅 Isaac）** | `stereo_vo/src/vio_loose.cpp`：15 维 IMU 误差态 EKF 预测（复用 `stereo-inertial-iekf` 的 `imu_propagation.hpp` 头文件，只读 include，不改动其目录）+ VO 6-DoF 绝对位姿作为测量 |
| **紧耦合特征重投影 VIEKF** | **未实现** | 路标不在状态里、不联合优化、无滑窗/边缘化；不是 VINS 类紧耦合 |
| 局部/全局 BA、回环、重定位 | 未实现 | 仅 PnP 每帧位姿估计 + 固定路标；EuRoC 长一点即漂移/reset |
| EuRoC IMU 融合 | 未实现 | 仅 VO；EuRoC 的 VO 世界系重力方向未知，需要视觉惯性初始化/对齐，时间盒内未做 |
| 成熟 VINS | 未使用/未改 | 对照数字只读引用 `../euroc_eval/results/vins_fusion/eval.json`（task-6 实测） |

**数据使用**：VO/VIO 只读图像、IMU、标定；**不读 gt.csv**；GT 仅在 `scripts/evaluate_vo.py` 中做误差评测。
`Isaac` 的标定取自 `isaac_sim/out/warehouse_smoke_01/calib.json`（K: fx=fy=480, cx=320, cy=240；B=0.12；
cam0 T_BS R=[[0,0,1],[-1,0,0],[0,-1,0]], t=(0.22,0.06,0.50)）；EuRoC 的 K/D/T_BS 取自
`mav0/cam{0,1}/sensor.yaml` 并在运行时用 `cv::stereoRectify` 校正（fx≈436.235, cx≈364.441, B≈0.11008 m）。
这些都在 `calib_used.json` 留痕。

---

## 2. 算法实现（最小但真实）

### 2.1 双目特征 VO（`stereo_vo`）
1. **特征**：左目 `goodFeaturesToTrack`（quality 0.03、minDist 10、block 7；mask 去掉左边 96+6 px 与 8 px 边框）；
2. **跟踪**：KLT 31×31 窗、4 层金字塔；前向 + 后向检验（`fb_thresh`：Isaac 5 px、EuRoC 12 px）；
3. **新路标**：`StereoSGBM`（numDisp=96, block=5, P1=200, P2=800, uniq=10, speckle=100/2, disp12=1）
   → 在特征 7×7 邻域取有效视差中值（≥10 个）→ `z=fx·B/d` → 反投影 → 世界系（= 首帧相机系）；
   深度限制 Isaac [0.45, 9] m、EuRoC [0.45, 12] m；
4. **位姿（特征重投影）**：带 3D 路标的跟踪点做 `solvePnPRansac`（ITERATIVE，useExtrinsicGuess=上一帧，
   300 iter，reproj 2.5 px(Isaac)/3.0 px(EuRoC)）→ `solvePnPRefineLM` → 保留重投影 ≤3.5 px(Isaac)/5.0 px(EuRoC)
   的 inlier 轨迹；inlier ≥12 才接受位姿；
5. **地图增长 / 失败恢复**：成功帧补新特征到目标数（Isaac 280、EuRoC 400；单帧最多 120/150）；
   PnP 失败则保持上一好位姿并保留 KLT 轨迹；连续失败 3 次 → 以最后好位姿重置地图（`resets` 计数）。
6. **输出**：TUM 相机位姿（世界=首帧相机系）、逐帧统计、标定快照、运行 JSON。

**为了跑通做的两个关键实测修正（不是调参造假，过程可复现）**：
- Isaac P0 相邻帧有 RTX 时间噪声，KLT 前后向误差中位 2–4 px（probe：40→41 中位 2.0、41→42 2.6、60→61 3.2 px）。
  最初 fb<0.8/1.5 → KLT 轨迹崩塌（288→<40），导致 21 次 PnP 失败与 7 次 reset；**放宽到 5.0 px** 后
  100/100 帧成功、0 reset。诊断脚本 `scripts/_probe_klt.py`。
- EuRoC MH_01 手持快动：相邻帧位移中位 2.7→15 px、p90 32 px，FB 误差与位移同量级；fb<5 几乎全丢。
  **fb=12 + 400 特征 + 更大 keep 阈值** → 200 帧 190/200 成功；600 帧 542/600、19 次 reset。诊断脚本
  `scripts/_probe_klt_euroc.py`。

### 2.2 松耦合 VIO（`vio_loose`，仅 Isaac）
- 初值完全无 GT：`T_WB0 = T_WC0 · T_BS^{-1}`，v=0，bg=ba=0；VO 世界重力 `g = R_WB0·(0,0,−9.80665)`（P0 body z-up 约定）。
- 预测：`imu::ImuPropagator` 的 15 维误差态中值传播 + F/Q（gyro 5e-4/accel 5e-3，bias rw 1e-5/1e-4；
  初始 σ：pos .01 m、vel .02 m/s、rot .005 rad、bg 5e-4、ba .005）。
- 更新：VO 相机位姿 → body 测量 `T_WB_meas = T_WC_vo · T_BS^{-1}`；
  残差 `y=[p_meas−p; Log(R_est^T R_meas)]`，`H=[−I 0 0 0 0; 0 0 −I 0 0]`（6×15）；
  `dx=−K y`、Joseph 协方差更新、状态注入；测量 σpos=0.01 m、σrot=0.005 rad。
- 逐 IMU 样本（0.005 s）传播、相机时刻（0.05 s）更新：990 步预测 + 99 次更新。
- **这是松耦合（pose-level）VIO，不是紧耦合特征重投影 IEKF**；路标不参与 EKF 状态/联合优化。

---

## 3. 评测口径（务必理解）

- GT 转相机：`T_WC_gt = T_WB_gt · T_BS · T_rect^{-1}`（`p_wc = p_wb + R_wb t_BS`；`R_wc = R_wb R_BS R1^T`），
  `evaluate_vo.py` 按最近时间戳匹配（Isaac 容差 4 ms；EuRoC 11 ms）。
- **ATE**：估计相机轨迹与 GT 相机轨迹的 **SE3 Umeyama（无尺度）对齐**后位置误差 RMSE/mean/median/p95/max；
  另给 Sim3（scale+SE3）诊断（仅在轨迹非近共线时有效）。
- **姿态**：`rot_rmse_deg_orientation_anchored` 用首帧姿态锚定（`R_ao=R_gt[0]R_est[0]^T`）后逐帧旋转误差，
  避免近直线轨迹下“位置 Umeyama 绕运动轴的旋转不可观”导致伪大的数字。**Isaac 轨迹近共线
  （collinearity 0.010）**：位置 Umeyama 后的 `rot_rmse_deg` 会是 8–12° 的伪值（绕运动轴自由），
  不能当作真实姿态误差；真实姿态误差见方向锚定值与 RPE 旋转项。报告与 JSON 同时给出两者并标注。
- **RPE**：按时间差 0.5 s / 1.0 s（容差 ±0.03 s）成对相对位姿误差，平移/旋转 RMSE。
- **覆盖率**：EuRoC 首个相机时间戳 1403636579.764 比 GT 首行 1403636580.838 早 1.074 s → 前 ~22 帧无 GT 可匹配；
  故 200 帧匹配 178（89.0%）、600 帧匹配 578（96.3%）。Isaac 100 帧 100% 匹配（时间戳精确对齐 GT 行）。
- **VO 失败帧**：保持上一好位姿并写入 TUM（故轨迹连续；`ok=0` 帧见 `frames.csv`）；reset 是显式的地图重建事件。

---

## 4. 结果详解

### 4.1 Isaac P0（100 帧，4.95 s；640×480；fx=480, B=0.12；理想 PhysX IMU）

| 指标（相机轨迹 vs GT 相机） | VO（无 IMU） | 松耦合 VIO（IMU+VO 位姿） | 纯 IMU 开环（对照） |
|---|---:|---:|---:|
| **ATE RMSE [m]** | **0.00541** | **0.00524** | **0.00092** |
| ATE mean / median [m] | 0.00479 / 0.00417 | 0.00468 / 0.00410 | 0.00087 / 0.00082 |
| ATE p95 / max [m] | 0.01015 / 0.01200 | 0.00982 / 0.00998 | 0.00127 / 0.00127 |
| 终点误差 [m] | 0.00557 | 0.00883 | 0.00123 |
| 方向锚定姿态 RMSE / max [°] | 0.0717 / 0.1536 | **0.0419** / — | 0.0075 / — |
| 方向锚定 ATE [m] | 0.00554 | 0.00533 | 0.00092 |
| RPE 0.5 s 平移 / 旋转 | 5.7 mm / 0.054° | **3.3 mm / 0.019°** | 0.67 mm / 0.013° |
| RPE 1.0 s 平移 / 旋转 | 6.6 mm / 0.064° | **5.5 mm / 0.027°** | 1.28 mm / 0.013° |
| 路径长度 GT / est [m] | 1.261 / 1.335（+5.9%） | 1.261 / 1.254（−0.6%） | 1.261 / 1.260 |
| 匹配 / 覆盖 | 100 / 100% | 100 / 100% | 100 / 100% |
| 备注 | 位置 Umeyama 后 `rot_rmse_deg`=12.61° 为近共线伪值（见 §3） | VIO 同；方向锚定 0.042° | 轨迹近直线；方向锚定≈0.008° |

**运行统计**
- VO：100 帧、Pose OK **100/100**、失败 0、reset 0；初始 263 特征→223 路标；最终 map 797 路标；
  每帧 inlier 216–257；平均 PnP 6.8 ms，平均每帧总耗时 80.3 ms（含 SGBM 深度），wall 8.04 s。
- 松耦合 VIO：990 IMU 步 + **99 次 pose update**；平均 innovation 位置 3.65 mm、旋转 0.0381°；
  平均修正 0.48 mm、0.0021°（IMU 预测已很准，VO 只做小修正）；wall 0.02 s（不含 VO）。
- 纯 IMU 开环：同一初值；0.9 mm ATE、0.0075° 姿态。

**解读**
1. VO 在 P0 上表现很好（5.4 mm ATE、0.07° 方向锚定姿态、RPE 5–7 mm）：P0 运动慢（4.95 s 前进 1.26 m、yaw ≤3.6°）、
   画面对比强、SGBM 在特征处有足够有效视差；帧间 KLT 跟踪稳定（FB 放宽后）。
2. 松耦合 VIO 与 VO 差异很小：ATE 5.24 vs 5.41 mm、RPE 0.5 s 3.3 vs 5.7 mm、姿态 0.042 vs 0.072° 略好；
   但终点 8.83 vs 5.57 mm、max 9.98 vs 12.00 mm；整体 mV 级。**P0 的 IMU 近理想**（无噪声/零偏，开环 0.9 mm）
   → 无法在 P0 上展示“视觉抑制 IMU 漂移”的 VIO 收益；VIO 只是很轻微地向 VO 平滑。要验证 VIO 价值必须用
   P2 含噪 IMU / 真实数据。
3. 与点到面 IESKF（同数据）：冻结 task-5 闭环位置 RMSE 134.7 mm / 终点 243.6 mm；task-9 加固 101.8/119.4 mm；
   本 VO 5.4/5.6 mm，**好 1–2 个数量级**。注意点到面闭环用了 GT 首帧地图锚定+理想 IMU，本 VO 完全自包含
   （世界=首帧相机），对比仍具说服力。

### 4.2 EuRoC MH_01_easy（仅 VO；子集，不是全序列）

| 指标（相机轨迹 vs GT 相机） | 前 200 帧（10 s） | 前 600 帧（30 s） |
|---|---:|---:|
| 估计帧数 / 匹配 GT / 覆盖率 | 200 / 178（89.0%）/ 89.0% | 600 / 578（96.3%）/ 96.3% |
| **ATE RMSE [m]** | **0.0564** | **0.1801** |
| ATE mean / median / p95 / max [m] | 0.0482 / 0.0401 / 0.1081 / 0.1220 | 0.1657 / 0.1502 / 0.3117 / 0.3674 |
| 终点误差 [m] | 0.0741 | 0.1089 |
| Sim3 ATE / scale 诊断 | 0.0557 m / 1.0638 | 0.1281 m / 0.5730（退化，仅供参考） |
| 方向锚定姿态 RMSE [°] | 3.183 | 6.256 |
| 方向锚定 ATE [m] | 0.0595 | 0.2464 |
| RPE 0.5 s 平移 / 旋转 | 55.0 mm / 1.527° | 81.5 mm / 4.504° |
| RPE 1.0 s 平移 / 旋转 | 78.4 mm / 2.185° | 123.8 mm / 6.521° |
| 路径长度 GT / est [m] | 3.323 / 2.893（−12.9%） | 7.439 / 5.916（−20.5%） |
| 最后 1/4 ATE RMSE [m] | 0.0396 | 0.1092 |
| VO 运行：Pose OK / 失败 / resets | 190 / 10 / 3 | 542 / 58 / 19 |
| 最终 map 路标数 | 4863 | 3588 |
| 每帧 inlier 范围 | 20–383 | 16–389 |
| 平均 PnP / 平均每帧总耗时 | 9.1 ms / 192.8 ms | 8.7 ms / 98.0 ms |
| wall 时间 | 38.7 s | 58.9 s |

**解读 / 失败分析**
1. 前 200 帧 ATE 5.6 cm 尚可；到 600 帧 ATE 18.0 cm、姿态误差 6.3°、19 次 reset、58 次 PnP 失败，
   路径长度少 20%（失败帧位姿保持+reset 引起跳变/停滞）。**无 BA/回环/重定位的 VO 在 MH01 这种手持快速运动
   下会漂移并累积跳变**；RPE 1 s 12.4 cm/6.5° 明显大于 VINS-Fusion 的 2.4 cm/0.46°。
2. 失败主因：MH01 帧间位移大（中位 2.7→15 px、p90 32 px）且运动模糊；KLT 前后向误差与位移同量级，
   即使 fb=12 仍有失跟；3 次连续失败即触发地图重建（reset），重建后新路标与旧世界一致但位姿可能有跳变。
   SGBM 深度在 EuRoC 上可用于初始路标（首帧 363 个），但单帧深度噪声/边缘误差会限制精度。
3. 与 VINS-Fusion（全序列 182 s，1831 位姿，覆盖 99.94%，ATE 0.2524 m，旋转 RMSE 2.096°，
   RPE 1 s 0.0239 m/0.464°，realtime 0.807×，无发散）对比：**不具可比性**（我们只是 10 s/30 s 子集，且仅 VO），
   但可看出 RPE 差约 5–6 倍、姿态差约 3–14 倍；本原型远未达到成熟 VINS 水平。不能宣称“替代 VINS”。
4. **没有在 EuRoC 上做 IMU 融合**：VO 世界系=首帧校正相机系，EuRoC 的初始重力方向/机体姿态未知，
   需要 VINS 式视觉惯性初始化（SfM+IMU 对齐/重力估计）才能把 IMU 接入；时间盒内只做了 Isaac 松耦合 VIO。
   因此 EuRoC 结果是 **VO-only**，不代表 VIO。

---

## 5. 与成熟 VINS / 点到面 / 任务要求的对照

| 维度 | 本自研原型（task-11） | VINS-Fusion（euroc_eval，参考） | 点到面 IESKF（task-5/9） |
|---|---|---|---|
| 视觉量测 | 特征 2D 重投影（PnP-RANSAC/LM） | 特征重投影 + 滑窗紧耦合优化/边缘化 | 稠密 SGBM 深度点云点到面 |
| 路标 | SGBM 单帧深度初始化后固定（无联合优化） | 三角化/逆深度 + 滑窗优化 | 无特征路标；ikd-tree 点云地图 |
| IMU | Isaac 上松耦合（ESKF 预测+VO 位姿测量）；EuRoC 无 | 紧耦合滑窗 VIO（预积分+视觉+在线外参/时延） | 15 维紧耦合；点到面更新 |
| BA/回环 | 无 | 滑窗优化；回环可选 | 无 |
| 实测（同 GT） | Isaac: ATE 5.4 mm（VO）/5.2 mm（VIO）；EuRoC 10 s: 56 mm；30 s: 180 mm | EuRoC 全 182 s: ATE 252 mm，RPE 1 s 24 mm | Isaac 5 s: 闭环 135 mm（冻结）/102 mm（加固） |
| 定位 | 最小可行 VO 原型；Isaac 可用，EuRoC 短段可用 | 成熟基线（GPLv3，ROS1） | 已被证明不如特征重投影 |

**工程建议**
1. 继续以“特征重投影”为主路线；下一步优先补 **滑窗/局部 BA + IMU 预积分紧耦合 + 视觉惯性初始化**
   （或直接以 VINS-Fusion 作研究基线并做 GPL 合规评估），而不是扩展点到面。
2. 本原型的 PnP 位姿与 SGBM 初始路标可复用为前端/初始化模块；EuRoC 上需改进 KLT（更鲁棒跟踪/描述子重匹配）、
   关键帧 BA（至少 5–10 帧窗口）和失败恢复；Isaac 上需 P2 含噪 IMU 才能评估 VIO。
3. 评测侧继续保持 `evaluate_vo.py` 的统一口径（SE3 ATE + 方向锚定姿态 + RPE + 覆盖率）。

---

## 6. 诚实限制（必读）

1. **不是紧耦合特征重投影 VIO**：仅松耦合（VO 位姿作为 6-DoF 测量）且在 Isaac 上；无路标状态、无联合 BA/滑窗/边缘化。
2. **VO 路标深度来自单帧 SGBM 视差**（在特征处取 7×7 中值），不是纯多视角三角化/BA；SGBM 的偏差会进入路标。
3. **EuRoC 仅前 200/600 帧**（10/30 s），不是全序列；全序列 3682 帧约 6 分钟未跑。EuRoC 无 IMU 融合。
4. **无回环/重定位/全局优化**：EuRoC 600 帧出现 19 次 reset + 58 次 PnP 失败；长时不可用。
5. **Isaac P0 太容易**：慢速 5 s、理想 IMU（开环 0.9 mm）、良好纹理；VO 5.4 mm 不能外推到真实仓库/快速运动。
   在 P0 上不能证明 VIO 收益（VO/VIO 都差于纯 IMU 开环）。
6. **近直线轨迹的姿态指标**：位置 Umeyama 后的 `rot_rmse_deg` 在 Isaac 上因绕运动轴不可观而失真（12.6°/8.8°），
   已改用方向锚定姿态（0.072°/0.042°）并在报告中同时披露两者；不要把前者当真实姿态误差。
7. **没有跑新测试套件/单元测试**：本原型用真实运行 + 自写评测保证；没有做 ORB/SIFT 对比、不同 seed/参数敏感性。
8. **未改其他目录**：只写 `vio_eval/`（含 `stereo_vo/build`）；`stereo-inertial-iekf` 仅以只读 include 方式复用 IMU 头文件，
   其代码/产物未改；`euroc_eval` 仅只读引用对照数字；`isaac_sim` 只读。

---

## 7. 产物与复现

### 代码/脚本
- `stereo_vo/src/stereo_vo.cpp`（双目特征 VO）、`stereo_vo/src/vio_loose.cpp`（松耦合 VIO）、`stereo_vo/CMakeLists.txt`
- `stereo_vo/scripts/evaluate_vo.py`、`stereo_vo/scripts/summarize.py`；诊断：`_probe_klt.py`、`_probe_klt_euroc.py`、`_probe_diff.py`
- `stereo_vo/run_all_wsl.sh`（一键构建+运行+评测，约 2 分钟）；`stereo_vo/README.md`（实现细节）

### 结果（`vio_eval/results/`）
- `summary.json` — 所有实验的实际指标汇总（程序生成）
- `isaac_p0_vo/`：`trajectory_tum.txt`（相机 TUM）、`trajectory_aligned_tum.txt`、`metrics.json`、`frames.csv`、`vo_run.json`、`vo_log.txt`、`eval_log.txt`
- `isaac_p0_vio_loose/`：`trajectory_vio_tum.txt`、`trajectory_vo_same_times.txt`、`trajectory_imu_openloop_tum.txt`、`vio_updates.csv`、`vio_loose_run.json`、`metrics_vio.json`、`metrics_vo.json`、`metrics_imu_openloop.json`、`vio_log.txt`
- `euroc_mh01_vo/`（前 200 帧）：`trajectory_tum.txt`、`trajectory_aligned_tum.txt`、`metrics.json`、`frames.csv`、`vo_run.json`、`vo_log.txt`、`eval_log.txt`
- `euroc_mh01_vo_600/`（前 600 帧）：同上
- 旧 task-9 评估文件（`00_feature_reprojection_vio_eval.md`、`metrics_summary.json`、`build_metrics_summary.ps1`）**未改动**。

### 复现
```bash
# 全量（Isaac VO + Isaac 松耦合 VIO + EuRoC 200/600 子集 VO + 评测 + 汇总）
wsl -d Codex-Calib-Noetic-20261109 -e bash \
  /mnt/d/视觉仓储/xunjing/slam-research/vio_eval/stereo_vo/run_all_wsl.sh
```
（环境：WSL Ubuntu 20.04 / g++ 9.4.0 / CMake 3.16.3 / Eigen 3.3.7 / OpenCV 4.2.0；全流程无网络依赖。）

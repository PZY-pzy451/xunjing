# 特征重投影 VIO 路线评估：是否替代点到面 IESKF

**任务：** task-9 B 部分　**日期：** 2026-12-27　**范围：** 仅工程/技术路线评估与实测证据汇总，不含新写的 VIO 代码。
**证据文件：** `../euroc_eval/metrics.csv`、`../euroc_eval/results/vins_fusion/eval.json`、
`../euroc_eval/results/vins_fusion/run_meta.json`、`../euroc_eval/00_Euroc_实测对比报告.md`、
`../stereo-inertial-iekf/build/synthetic_metrics.json`、`../stereo-inertial-iekf/build/isaac_real_metrics.json`、
`../stereo-inertial-iekf/build/robust_summary.json`。所有数字均摘自这些真实产物。

## 0. 结论（建议直接采用）

1. **建议把“特征重投影 VIO”作为真实双目+IMU 的主视觉测量路线；点到面 IESKF 不再作为主定位量测。**
   已有实测：VINS-Fusion（stereo+IMU，GPLv3 开源基线）在 EuRoC MH_01_easy 上 **完整 182 s 全程跑通**
   （1831 位姿、覆盖率 99.94%、不发散），ATE RMSE 0.252 m、RPE(1 s) 0.024 m / 0.46°。
   反观自研点到面：在真实 Isaac P0 图像+IMU 上虽然更新 99/99 成功、内点/关联 99.9%、地图/ikd-tree 全有效，
   但位置误差在 **理想 IMU 开环仅 1.6 mm** 的情况下被闭环拉到 **13.5 cm RMSE / 24.4 cm 终点**；
   task-9 门控加固后仍为 **10.2 cm RMSE / 11.9 cm 终点、姿态 0.72°**，仍远差于开环 0.0016 m。
   点到面的瓶颈不是“更新没做对”，而是 **单视角深度/局部 PCA 法向/空间相关残差** 在真实 SGBM 噪声下质量不足。
2. **点到面不废弃，但降级为“稠密建图与几何补充”**：用（特征重投影）VIO 提供位姿/回环与惯性状态；
   用 SGBM→DepthFrontend→ikd-Tree 提供稠密点云/占用/近场几何；可在多帧融合、法向稳定的地图上做点到面
   局部精配准或退化检测，不再用它单独承担定位。
3. **短期研究基线用 VINS-Fusion stereo+IMU；产品/闭源交付需解决 GPLv3**：优先做**自研最小特征重投影 IEKF**
   （复用现有 15 维 IMU 误差态与核心传播，替换/新增视觉量测），或取得授权/法务评估后再集成成熟基线。

> 说明：VINS-Fusion 的 EuRoC 数字来自 `euroc_eval`（task-6 的真实运行）；自研点到面数字来自
> `stereo-inertial-iekf`（task-4/5/9 的真实运行）。两者数据/时长/难度不同，**不是同一数据的精度排名**；
> 这里比较的是“测量形式的工程可靠性证据”，不是宣称 VINS 在所有指标上更优。VINS-Fusion 尚未在
> Isaac P0 或真实仓库数据上运行（见第 5 节下一步）。

## 1. 已有实测证据

### 1.1 VINS-Fusion stereo+IMU on EuRoC MH_01_easy（真实 EuRoC，完成）

来源：`../euroc_eval/results/vins_fusion/eval.json`、`run_meta.json`、`metrics.csv`。

| 项目 | 实测 |
|---|---|
| 状态 | `completed_ok`（轨迹完整；180 s 左右，1831 个位姿，10 Hz 输出） |
| 序列 | EuRoC MH_01_easy（182 s，GT 路径 80.39 m） |
| 估计位姿 / 匹配 GT | 1831 / 1819（覆盖率 **99.94%**） |
| ATE RMSE（SE3 对齐，无尺度） | **0.2524 m**（mean 0.2405、median 0.2549、p95 0.3245、max 0.3753） |
| ATE RMSE（Sim3 诊断） | 0.1633 m；尺度诊断 1.0468 |
| 旋转 RMSE / 均值 / max | **2.096°** / 1.912° / 5.755° |
| RPE 0.1 s / 0.5 s / 1.0 s 平移 RMSE | 0.00308 / 0.01318 / **0.02394 m** |
| RPE 0.5 s / 1.0 s 旋转 RMSE | 0.3320° / 0.4639° |
| 后 1/4 段 ATE RMSE | 0.2557 m（全段 0.2524；无回环 VIO 的慢漂移特征） |
| 估计路径长度 / GT 路径长度 | 77.64 / 80.39 m |
| 运行耗时 / bag 播放 | wall 225.38 s / bag 189.48 s；realtime factor **0.807×**（接近实时） |
| 节点退出 | exit 134 + `shutdown_abort=true`；`run_meta.json` 记录为 **SIGINT 收尾时的 `std::thread` join 缺失**（upstream `rosNodeTest.cpp`），1831 行轨迹已完整写出（last pose == last cam0 frame）；不是运行中发散 |
| 发散标记 | `diverged_flag=false` |

**解读**：在真实 EuRoC 上，特征重投影 VIO 给出了完整、连续、无发散的 182 s 轨迹，RPE 秒级 ~2.4 cm / 0.46°；
ATE 25 cm 属于 VINS-Fusion 在 MH_01 上可复现的量级（受 IMU/初始化/无回环/参数影响），但它**完成了全程**，
而我们的点到面在 5 s Isaac / 6 s 合成压力场景就因深度/法向偏差出现 12–24 cm 漂移或 25° 姿态发散。

### 1.2 自研点到面 IESKF（冻结结果 + task-9 加固）

来源：`../stereo-inertial-iekf/build/synthetic_metrics.json`、`isaac_real_metrics.json`、`robust_summary.json`。

| 用例（数据/时长） | 冻结基线闭环 | task-9 加固 bundle 闭环 | 说明 |
|---|---|---|---|
| 合成受控高 SNR（σd=0.01 px，6 s 半圈，初值误差 0.16 m/2.46°） | RMSE 0.0341 m / 终点 0.0531 m / 姿态 1.057°（开环 2.78 m） | — | **唯一“看起来可用”的场景**，但视差噪声仅 0.01 px（3 m 处 ~1.4 cm 深度噪声）；GT 首帧地图锚定；6 s 半圈 |
| 合成 σd=0.05 px 压力（6 s） | RMSE 0.6460 m / 终点 1.0396 m / 姿态 25.86° | **RMSE 0.1255 m / 终点 0.1527 m / 姿态 2.30°** | 加固后明显改善，但仍非 cm 级；未完全解决 |
| 合成 12 s 长圈（σd=0.01） | RMSE 0.4661 m / 终点 0.6804 m / 姿态 1.372° | **RMSE 0.1949 m / 终点 0.2190 m / 姿态 0.492°** | 改善 58–68%，但终点仍 21.9 cm：增量地图无回环漂移 |
| Isaac P0 真图 primary（100帧，5 s，理想 PhysX IMU，初值精确） | RMSE 0.1347 m / 终点 0.2436 m / 姿态 0.311°（开环 0.0016 m） | **RMSE 0.1018 m / 终点 0.1194 m / 姿态 0.719°** | 位置略好，姿态更差；仍 65× 差于开环 → **P0 视觉增益 NO-GO 不变** |
| 仅硬门控（基线压力配置 + NIS 2.5 + \|bias_z\| 3.5） | 120/120 接受 | 仅 9/120 接受；RMSE 2.234 m | 坏更新可检出（bias_z 30 次 + NIS 2 次 + 关联不足 79 次），但拒绝不等于修复 |

**根因（已测）**：
- 真实 SGBM（640×480，fx=480，B=0.12）静止帧间视差噪声实测 **σ≈0.49 px**，3.9 m 处对应深度噪声
  **≈0.13 m**；且存在反光地面/重复纹理/边缘的系统偏差。
- 单视角局部 PCA 法向在 σd=0.05 时误差中位 **10.98°**（mean 13.01°、p90 24.90°）；σd=0.01 时中位 2.08°。
  点到面残差 `n^T(p−q)` 因此带空间相关偏差；逐点 σ_r + Huber 无法区分“残差小但整体有偏”；偏置状态/姿态
  会吸收偏差，增量地图再继承它形成正反馈。NIS/bias_z 能检出突发偏差，但对 12 s 慢漂移并不报警
  （加固 bundle 中 240/240 更新全接受、门控 0 次触发）。
- 相比之下，特征重投影残差定义在**像素观测**上：不依赖单帧深度与法向估计；特征跨帧被多视角三角化/优化，
  错误匹配可用 RANSAC/chi2/鲁棒核处理；滑窗/关键帧 BA 天然边缘化旧状态；VINS-Fusion 还有在线外参/时延标定。
  这正是点到面缺的能力。

## 2. 为什么特征重投影在“真实相机”下更可靠

| 维度 | 点到面 IESKF（已实现） | 特征重投影 VIO（VINS-Fusion / ORB-SLAM3 类） |
|---|---|---|
| 视觉量测 | 稠密 SGBM 深度→相机系点云；点到面残差 `n^T(p−q)` | 稀疏特征像素坐标；重投影残差 `π(T_cw X) − z` |
| 对深度噪声 | 需要点云精度与法向精度；真实 SGBM 0.49 px 视差噪声→0.13 m 深度噪声/法向 11° | 特征只在图像上提点/跟踪；深度由多视角三角化与优化得到，单帧深度噪声不直接进入状态 |
| 数据关联 | 近邻 kNN + 局部 PCA 平面（对点云/法向/门限敏感；本实验 72.6% 候选被非平面拒绝） | 特征描述子/光流跟踪；误匹配由 RANSAC/chi2 剔除；关联不受“平面度”限制 |
| 状态/优化 | 15 维 IESKF + 逐帧（或滑窗）点到面；无路标、无边缘化 | 滑动窗口紧耦合 IEKF/BA：位姿、速度、偏置、外参、时延、路标联合优化；边缘化旧帧 |
| 初始化 | 需首帧位姿/地图锚定；外参/内参标定假定已知 | 立体度量尺度直接由基线给出；静止/小运动初始化或 VINS 在线初始化 |
| 回环/长时 | 无（长圈 0.68→加固 0.22 m 漂移） | VINS 可选 loop_fusion；ORB-SLAM3 内置回环/多地图 |
| 已知弱点 | 反光/弱纹理导致 SGBM 空洞；动态物体 | 弱纹理/反光/运动模糊下特征少；快速旋转/光照变化敏感；需要运动激励；GPL/ROS 工程重 |

## 3. 首选架构（建议）

### 3.1 近期研究/对照基线（1–3 天，低风险）

- 使用 **VINS-Fusion stereo+IMU**（已有 WSL 编译产物与配置，见 `../euroc_eval/README.md`），
  加 `loop_fusion` 可选；先在 **Isaac P0**（以及后续 P2 含噪 IMU）上跑：
  把 P0 的 100 帧图像/IMU 转成 EuRoC 格式或 ROS bag，按 `euroc_eval` 的统一 ATE/RPE 脚本评测。
- 把 VINS 输出位姿与自研点到面在**同一 Isaac 数据**上对比；这是当前最缺的证据（VINS 尚未在 P0/仓库数据上运行）。
- 限制：GPLv3 + ROS1 Noetic + 非 Android 原生（当前只在 PC/WSL 跑）→ 只作研究基线与参考实现。

### 3.2 自有 IP 主路线：自研最小“双目特征重投影 IEKF”（推荐）

复用现有资产：`include/xunjing/slam/imu/imu_propagation.hpp`（15 维 IMU 误差态、F/Q）、
`include/xunjing/slam/math/so3.hpp`、`fusion/ieskf.hpp` 的流形迭代与状态注入框架；
替换视觉量测层（新增 `fusion/feature_reprojection.hpp` + 前端 `vision/feature_frontend.*`）。

**MVP 组件清单（按 2–4 人周估算，不含产品化）**
1. **前端**：`cv::goodFeaturesToTrack`（或 ORB）+ KLT 光流（`calcOpticalFlowPyrLK`）双向检查；
   左图提点→右图沿极线匹配（用 SGBM 粗视差或 SAD 细化到 1 px 内）→跨帧跟踪；外层 RANSAC/基础矩阵
   剔除误匹配；关键帧策略（位移/视差/跟踪数下降时插入）。
2. **状态**：复用 15 维 IMU 误差态 (p,v,R,bg,ba)；滑动窗口（如 5–8 关键帧）姿态/速度/偏置 + M 个路标
   （建议先做关键帧位姿+路标 3D 点，后续逆深度参数化）。或者先用“固定滞后 M 个关键帧 + 路标”最小版。
3. **IMU 预积分/传播**：直接复用核心 `ImuPropagator` 的 F/Q（在当前窗口内逐帧传播）；窗口帧间用
   preintegration 的 ΔR,Δv,Δp 与协方差（可由现有 F 连乘得到，或补一个最小预积分器）。
4. **重投影量测（核心）**：对每个路标 X_j（body/world 系）在关键帧 i 的像素观测 z_ij：
   - 残差 `r_ij = π(R_ci^T (X_j − p_ci)) − z_ij`，`π(x,y,z) = (fx·x/z+cx, fy·y/z+cy)`；
   - 位姿扰动（右扰动 R←R Exp(δθ)）：`∂r/∂δp_c = −Jπ R_c^T`，
     `∂r/∂δθ_c = Jπ [R_c^T(X_j − p_c)]_×`（body 与 camera 由外参 T_BC 关联；相机在 R_c,p_c 表达）；
   - 对路标 `∂r/∂X_j = Jπ R_c^T`；雅可比 `Jπ = [[fx/z, 0, −fx·x/z²],[0, fy/z, −fy·y/z²]]`；
   - 量测像素噪声 σ_px（如 0.5–1.5 px）+ 鲁棒核（Huber/Cauchy），chi2(2 dof) 门控；
   - 更新：把当前窗口状态（或只边缘化）/路标增广后做 GN/IEKF；路标可用 Schur complement 消元（MSCKF 风格）
     或作为优化变量直接求解（最小窗口下可直接 Eigen LDLT）。
5. **初始化**：立体双目 → 首帧三角化路标（尺度由基线给出）→ IMU 静止初始化（取前 N 帧平均比力方向定
   roll/pitch、gyro 均值作 bg 初值）或 VINS 式视觉惯性对齐（速度/重力/尺度）→ 进入滑窗。
6. **边缘化**：窗口满时对最老帧做 Schur complement（先验信息保留），或固定滞后平滑器；MVP 可先不做
   边缘化（短序列），但需在报告中标注。
7. **验证**：EuRoC MH01 子集（短段）→ 完整 MH01 → Isaac P0（100 帧；理想 IMU）→ P2 含噪 IMU；
   指标用 `euroc_eval` 统一脚本（ATE/RPE/覆盖率/耗时/发散）；同时与 VINS-Fusion 对照。

**验收门槛（建议）**：MH01 完整序列完成、不发散、ATE RMSE ≤ ~0.3 m、RPE(1 s) ≤ ~0.05 m；
Isaac P0 上闭环不差于纯 IMU 开环（当前理想 IMU 下几乎没有余量，P0 只作功能验证，P2 才是主战场）。

### 3.3 混合架构（推荐终态）

```
IMU 200Hz ──> 15维误差态传播/预积分 ─┐
特征前端（KLT/ORB + 立体匹配）──> 重投影残差+鲁棒核 → 滑窗 IEKF/BA → 位姿/速度/偏置/路标
SGBM 深度(可选) ──> 关键帧三角化初值 / 近场补充      │
                                                   ├─> 关键帧位姿+点云 → ikd-Tree/TSDF 稠密地图（导航/占用）
回环（DBoW/pose graph，可选）──────────────────────┘
```
点到面的位置：仅在**多帧融合后、法向稳定的地图**上做局部精配准/退化检测/表面细化；不再作为主要位姿量测。

## 4. 许可证与工程风险（GPL）

- **VINS-Fusion 与 ORB-SLAM3 官方均为 GPLv3**（`00_ORB-SLAM3_VINS-Fusion_室内建图对比与首轮选型.md` 已列）。
  研究/内部基准/评测可用；若做闭源商用 App/交付，需要：
  1) 取得作者/版权方商用授权（或法务确认可用边界）；或
  2) **干净重写**自研实现（不拷贝 GPL 源码/大段配置），把成熟基线仅作为离线参考与验收对照；
  3) 注意 VINS-Fusion 依赖 ROS1 Noetic/Ceres，ORB-SLAM3 依赖 Pangolin/DBoW2/g2o，Android/手机端非开箱即用。
- 当前 Android 端只验证了核心数学/合成引擎的 NDK 构建（见 `../android` 交付）；把 VIO 放上手机需另行评估
  Eigen/Ceres/OpenCV 裁剪、线程/功耗、相机-IMU 时间同步与硬件时间戳。
- 本次 VINS-Fusion 运行在 SIGINT 收尾时 exit 134（`run_meta.json` 记录为 upstream shutdown 线程 bug，
  轨迹完整）；若作为长时间在线服务需修 shutdown/健壮性。

## 5. 下一步（按优先级，时间盒）

1. **（最高）把 VINS-Fusion stereo+IMU 跑到 Isaac P0 数据上**：当前 VINS 只有 EuRoC 结果；P0 有真值、
   真 RTX 图和理想 IMU，做同数据对比最有说服力。工作量 ~0.5–1 天（数据转 bag/配置）。
2. **（高）自研最小特征重投影 IEKF 原型（3.2 的 1–4 步）**：先做短序列/关键帧固定窗口，复用现有
   15 维核心；用 EuRoC MH01 短段做单元验证，再 Isaac。预计 1–2 周出 MVP；需要新增前端/路标/滑窗模块。
3. **（中）点到面只保留为建图/精配准**：在多帧融合地图上重估法向/平面（降低 11° 法向误差），
   加回环或关键帧优化后再评估；或做“特征 VIO 位姿 + 点到面局部精化”的混合实验。
4. **（中）P2 含噪 IMU 数据**：P0 理想 IMU 无法验证 VIO 的“视觉抑制 IMU 漂移”收益；需要带白噪声/零偏/
   随机游走/扰动初值的 P2 数据（Isaac 侧另做），否则任何 VIO 对比都只测到“视觉不拖累”。
5. **（低，但必须）许可证评审**：确认 VINS-Fusion/ORB-SLAM3 的 GPLv3 使用边界；决定商用路线是授权还是重写。

## 6. 诚实限制

- 本文件是**工程评估**；**没有**在本次时间盒内实现自研特征重投影原型（优先做了 A 部门控加固实验）。
- VINS-Fusion 的 EuRoC 数字来自 `euroc_eval` 团队的实测，我未重跑；与自研点到面并非同一数据/时长/难度，
  不能据此做精度排名。VINS 的 ATE 0.252 m 也不算“高精度”，只是相对完整、不发散。
- ORB-SLAM3 在读取 `euroc_eval/metrics.csv` 时为 `not_run_build_incomplete`（18/28 TU），**没有**可用轨迹，
  本文件不引用其精度数字；若 task-8 续跑有更新，以 `euroc_eval/` 最新结果为准。
- VINS-Fusion 在弱纹理/反光仓库与 P0 小运动（初始 0.5 s 静止、yaw 峰值 3.6°）上的初始化/跟踪表现未验证；
  特征 VIO 绝非“万能替代”，仍需真实仓库数据验证。

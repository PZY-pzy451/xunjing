# C3 近场 ray-carving 稠密重建 + 重力/米制锚定 + 安全 ESDF 导航实测（task-41）

- **版本：v1.0（host 实测）**；生成：2026-12-28 23:50（Asia/Shanghai）；目录：`xunjing/slam-research/dense_nav/`（只写这里；读 `dense_recon/`、`dense_depth`、`datasets/Euroc`、`spatial_map/`、`android/` 只读）
- **输入**：`dense_recon/out/dense.xmesh`（42,025 V / 70,735 T，真实 EuRoC MH01 v4 mono-VO 稠密 mesh）、`dense_recon/work/depth/frame_XXX.bin`（57 关键帧对齐深度，752×480 float32，VO 单位）、`dense_recon/work/scene.txt`（57 相机 `Rwc/twc`）、EuRoC MH01 GT `state_groundtruth_estimate0` + `cam0/sensor.yaml T_BS`（**仅用于重力方向与米制尺度锚定**）。
- **脚本**：`scripts/run_nearfield_nav.py`（新，单文件；复用 `run_dense_nav.py` 的 EDТ/A*/绘图）；~10 s；日志 `logs/run_nearfield_nav.log`。
- **旧 v4 结果**（`REPORT.md`/`metrics.json`/`out/`）保持不动；本报告是新子任务 **C3**，输出在 `out_nearfield/`、`metrics_nearfield.json/csv`。

> **诚实声明（先读）**
> 1. **重力锚定 + 米制尺度已做成（有 GT 锚定）**：EuRoC GT 朝向显示 v4 旧相机先验 `up≈(0,-1,0)` 偏了 **20.63°**；真实重力 up 在 VO world 为 **(-0.0317,-0.9492,-0.3130)**。用重力 up 后地面 RANSAC 内点面积 **5.95 → 40.35 units²（6.8×）**，相机高度 **0.647–1.130 m（mean 0.891m）**，与 EuRoC GT 相机 z **0.649–1.125 m（mean 0.901m）**吻合。尺度 **1 VO unit = 0.15971 m**（GT Sim3，位置 RMS 1.01 cm、max 1.76 cm，路径长度 VO×s=2.348 m vs GT 2.345 m）。GT **仅作锚定**，不参与建图/规划/评测。
> 2. **近场 ray-carving 成功把相机变 free**：553,901 条深度射线（57 关键帧，stride 6 px，每射线 64 采样，法向门控+命中阈值）把 **相机 cells 从 0/57 free → 57/57 free**（相机 cells 100% 来自 ray-carving，非 ground support）；free **1,945（23.25%）** / occupied **3,278（39.18%）** / unknown **3,143（37.57%）**（总 8,366；cell 0.5 VO unit = **7.985 cm**）。无凭空 free。
> 3. **但“从真实相机起点”严格安全 ESDF 仍不可达（如实）**：相机悬在/紧邻木托盘工作台与金属格栅上方（`keyframe_007` 可见），近场深度显示相机地面投影 cell 的 clearance 仅 **0.113 m（1.414 cells）< 机器人半径 0.30 m**；严格 ESDF 从相机起点 → 安全子区入口返回 **`start_not_passable`**。r≤0.11 m 的微型机器人虽然可起步，但被困在 **18 cells（0.115 m²）小口袋**，A* 仍 `unreachable`；r≥0.12 m 起即 `start_not_passable`。离相机最近的严格可通行 cell 也在 **1.42 m 外**（不可直接吸附为“起点”）。
> 4. **可安全规划子区（真实 ray-carved 图）已实测**：最大严格可通行连通块 **414 cells / 2.64 m²**（r=0.30 m）；ESDF 从离相机最近的安全子区 cell [35,22]（距相机 1.615 m）→ [93,64]：**64 cells / 6.2547 m / min clearance 0.3388 m ≥ 0.30 m / 0 unknown / 324 展开**；v3 式同起终点：59 cells / 6.0208 m / min clearance **0.1786 m** / 0 unknown / 164 展开。ESDF 以 +3.9% 长度、+160 展开换 **1.90× 最小间距**。第二个安全块（211 cells）：ESDF 2.0214 m / clearance 0.3194 m / 0 unknown；v3 1.9279 m / 0.1597 m / 1 unknown。**这是“安全子区演示”，不是从相机起点。**
> 5. **v3 allow_unknown 从真实相机起点** → 安全子区入口：**可达** 32 cells / 2.9386 m / min clearance **0.0799 m** / **1 unknown cell（3.12%）** / 237 展开；即从托盘/格栅旁 **0.08 m 贴障**挤出——**不安全对比，不可作为安全路径**。旧 v4 结论（mesh-only 相机 0/57 free、v3 93–97% unknown）仍在 `REPORT.md`，未被本报告推翻，而是被近场重建改进后更精细地重测。
> 6. **未做**：Isaac/DA V2 GT 深度对照（时间盒只做了真实 VO/MiDaS 对齐深度）；on-device 运行；3D ESDF/动力学/控制。所有米制数值依赖 EuRoC GT 锚定（49 帧，23..119），**非纯 SLAM 自标定**；若没有 GT，只能用已知相机高度 H_m 近似（见 §1.3）。

---

## 0. 结论摘要

| 问题 | 结果 |
|---|---|
| 重力方向 / 米制尺度 | GT 朝向锚定：up_vo = (-0.0317, -0.9492, -0.3130)，与旧相机先验差 **20.63°**；GT Sim3 尺度 **0.15971 m/unit**（位置 RMS 1.01 cm）。重力地面 inliers **40.35 units²**（旧 5.95）；相机高度 0.647–1.130 m 匹配 GT 0.649–1.125 m。 |
| 近场是否变“已观测”？ | **是**：mesh+重力（无 ray）时 free 680 / occ 1021 / unknown 6665，相机 free **0/57**；ray-carving 后 free **1,945** / occ **3,278** / unknown **3,143**，相机 free **57/57**（1 个唯一 cell）；free 最大连通块 1,313 cells（旧网格最大自由块仅 33 cells）。 |
| 从真实相机起点能否安全导航？ | **不能**：相机 cell state=free，但 clearance **0.113 m < r=0.30 m**；严格 ESDF → **`start_not_passable`**。相机在木托盘+金属格栅上方；r≥0.12 m 均不可起步；r≤0.11 m 起步也困在 18-cell 口袋（A* `unreachable`）。最近严格可通行 cell 距相机 **1.42 m**。 |
| 有没有可安全规划的子区？ | **有**：最大严格可通行块 **414 cells / 2.64 m²**；ESDF 路径 **6.2547 m**，min clearance **0.3388 m ≥ 0.30 m**，unknown **0**，324 展开；v3 同起终点 6.0208 m / clearance 0.1786 m。第二块 211 cells：ESDF **2.0214 m** / clearance **0.3194 m** / unknown 0。 |
| 与 v3 的对比 | 安全子区：ESDF 稍长（+3.9%）但 min clearance 1.90×（0.3388 vs 0.1786 m）；第二块 +4.85% 长度 / 2.0× clearance，v3 还跨 1 unknown cell。相机起点→入口：ESDF 拒绝；v3 穿 1 unknown、clearance 0.0799 m。 |
| 旧 v4 结论 | 旧 camera-prior up 错 20.63°、无 ray-carving：相机 0/57 free、v3 93.1–97.4% unknown。**新结果 = 重力/米制定标 + 近场 ray-carving 后的重测**；两套不可混比。 |
| 参数扫描 | 半径 0.06–0.50 m：仅 r≤0.11 m 可起步（口袋 18 cells）；r≥0.12 m 均 `start_not_passable`；最大严格可通行块 r=0.30→414 / r=0.40→170 / r=0.50→140 cells。障碍命中阈值 T=1…20：相机 free 57/57 不变；start clearance 0.113→0.179 m（仍 <0.30 m）；最大可通行块 59→752 cells。 |
| Android | `out_nearfield/android/`：3 个 `SpatialGridView` 兼容 scene（安全子区 / 相机起点拒绝 / 相机起点 v3 不安全对比）+ `nearfield_esdf.json` + `.bin` + PNG + `README_ANDROID_V6.md`；**未真机验证**。 |

---

## 1. 重力/米制锚定（EuRoC GT 仅作测量锚定，已标明）

### 1.1 方法

- 匹配 57 个 VO 位姿与 EuRoC GT：`cam0/data.csv` 时间戳 ↔ `state_groundtruth_estimate0`（最近邻 ≤10 ms）→ **49 个姿态有 GT（frames 23..119）**（GT 从 t≈1.075 s 开始，前面 8 个 keyframe 无 GT）。
- **重力 up**：GT 世界 z 向上；`R_wc^gt = R_wb^gt · T_BS_R`；用 Wahba/SVD 求 `R_vo→gt`，`up_vo = R_align^T · (0,0,1)`。旋转残差 mean **0.651°** / max **1.63°**（49 帧）。
- **米制尺度**：用 49 个 VO 相机中心 ↔ GT 相机中心做 Umeyama Sim3 → **s = 0.15971 m / VO unit**；位置残差 RMS **0.0101 m**、max 0.0176 m；VO 路径 14.7 units × s = 2.348 m vs GT 2.345 m（差 0.13%）；Sim3 旋转 vs 朝向对齐差 4.83°（位置拟合受手持小范围摆动影响）。**GT 仅用于上述两个标定量**，不参与建图、A*、评价。
- **地面**：在重力 up-aligned mesh faces（`n·up>0.8`、面积加权、位于所有相机下方）做 4000 次 RANSAC，带 ±0.35 units → **d = -5.9088**；inlier **1,583 faces / 40.35 units² = 1.029 m²**；相机高度 = `twc·up - d`：**0.647 / 0.891 / 1.130 m**（min/mean/max）↔ GT 相机 z **0.649 / 0.901 / 1.125 m**（差 ~3 mm 级，mean 差 1 cm）。

### 1.2 与旧 v4 坐标系/先验对照

| 项 | 旧 v4（`REPORT.md`） | 新 C3（task-41） |
|---|---|---|
| up | 相机朝向先验 `-R[:,1]` 均值 = (-0.0216,-0.9989,0.0415)，**错 20.63°** | EuRoC GT 重力锚定 (-0.0317,-0.9492,-0.3130) |
| ground offset d | -2.6737（相机先验 up） | **-5.9088**（重力 up） |
| ground RANSAC inlier | 245 faces / 5.95 units² | **1,583 faces / 40.35 units²**（6.8×） |
| 相机高度 | 0.87–3.83 units → 若×s 为 0.14–0.61 m（不合理） | **0.647–1.130 m** ↔ GT 0.649–1.125 m（吻合） |
| 网格 | 94×81；z-up 相机先验 | 94×89；gravity plan frame（u≈+x，v=up×u≈+z 倾斜，up 含 z 分量） |
| 相机 cells free | 0/57（mesh-only） | 57/57（ray-carved；ground support 0） |
| 米制 | 无（VO 相对单位） | **s=0.15971 m/unit**（GT 锚定；`metric=true`, `cell_m=0.07985`） |

### 1.3 若没有 GT（仅已知相机高度 H_m）

`mean_camera_height_units = 5.58`（重力 up，units）；`s_H = H_m / 5.58`：H=0.90 m → **0.16129 m/unit**（与 GT s=0.15971 差 1%）；H=1.00 m → 0.17921；GT s 反推 mean camera height = **0.891 m**。即：**只有相机高度 0.9 m 这个粗略信息也能锚到 ~1% 尺度**；但本报告默认用 GT 锚定（已明确标注为 GT anchor，非纯 SLAM 自标定）。

---

## 2. 近场重建：free-space ray-carving（真实关键帧深度 + VO 位姿）

### 2.1 方法

- 数据：57 关键帧对齐深度 `work/depth/frame_XXX.bin`（752×480 float32，VO 单位，由 v4 MiDaS 对齐 VO 点生成；深度中位 3.55–19.9 units/帧 = 0.57–3.18 m，逐帧尺度不稳）+ 位姿 `Rwc/twc`；内参 `fx=458.654, fy=457.296, cx=367.215, cy=248.375`（EuRoC cam0 去畸变）；`p_cam = K^-1 (u,v,1) z`，`p_world = Rwc·p_cam + twc`。
- **采样**：每帧 stride 6 px → 126×80=10,080 射线；57 帧共 **553,901** 有效射线。
- **射线端点分类**（高度 h = p·up - d，重力系；band 由米制换算 units）：
  - `h ≤ 0.15 m`（-0.94 u）→ floor-like → 2D 投影段（相机地面投影 → 端点地面投影）全部 free，无 obstacle；
  - `0.20 m ≤ h ≤ 2.00 m` → obstacle band；**仅当深度法向竖直**（`|n·up| ≤ 0.70`，由深度网格一阶差分叉积估计，不可靠法向按水平处理）才把端点地面投影 cell 计入 obstacle 命中；
  - `h > 2.00 m` → high（机器人可过）→ 沿投影段 free；`h < -0.15 m` → below-ground（深度噪声/太近）→ **忽略**（105,827 条；不用于 free/occ）。
- **free 标记**：每射线 64 个均匀采样沿 2D 线段 → 覆盖 cells；障碍 cell 优先；**unknown 从不猜 free**。
- **obstacle 阈值**：每 cell 端点命中 ≥ **8** 才占 occupied（命中分位 18/44/107/181/292/497；T=1..20 扫描见 §4）。mesh（v4，重力 band）障碍也并入；ground support（mesh 顶点+面质心 |h|≤0.15 m）并入 free（899 cells；相机 cells ground support=0，相机 free 完全来自 ray）。
- 射线统计：floor 179,656；band 352,889（其中竖直障碍 174,307）；high 2,077；low ignored 105,827。

### 2.2 前后对照（真实，同一重力/米制坐标系）

| 状态 | free | occupied | unknown | 相机 cells free | 最大自由连通块 | 备注 |
|---|---:|---:|---:|---:|---:|---|
| **BEFORE**：mesh + 重力（无 ray-carving） | 680 | 1,021 | 6,665 | **0 / 57** | 553 cells | 仅 mesh 地面/障碍；相机周围无观测 |
| **AFTER**：+ ray-carving | **1,945 (23.25%)** | **3,278 (39.18%)** | **3,143 (37.57%)** | **57 / 57** | **1,313 cells** | 1 个唯一相机 cell（相机地面投影几乎不动）；free 来自 ray+ground；occ 来自 ray 阈值 3,180 + mesh 1,021（并集 3,278） |

- 相机地面运动：plan span **0.284×0.363 units = 4.5×5.8 cm**，2D 地面投影路径长 0.401 m；57 个相机位姿投影 → **1 个唯一 cell [32,2]**。相机基本原地手持（上下/俯仰）。
- **相机周围是什么？** `dense_recon/out/preview/keyframe_007.png`：右下方是紧贴镜头的**木托盘/工作台**，左下方是**金属格栅/网**，远处是管道/货架/人物。近场深度法向竖直的端点（3,180 cells）正把托盘边缘/格栅/近处立面标为 obstacle，形成围绕相机 cell 的“口袋”。**这些是真实近场观测，不是噪声误判**（用 T=8..20、法向门控后仍存在；`start clearance` 0.113→0.179 m 也仍 < 0.30 m）。
- 这解决了旧 v4 “相机附近 0–6 units 无几何、相机 0/57 free”的**覆盖**问题（相机 free 57/57、近场 free 1,945 cells），但**没有**让相机脚下变成适合 0.30 m 机器人的安全起点——这是覆盖与安全性的区别，必须如实呈现。

### 2.3 关键限制

- MiDaS 对齐深度仍逐帧尺度不稳、噪声大；法向/阈值是启发式（不是保守 3D 证明）；2D 投影射线可越过矮障碍把其地面投影标 free（本任务用竖直法向门控+端点阈值缓解）。
- 相机 hand-held 在桌面/格栅上方：**camera pose 不是合法地面机器人 pose**；本任务不把相机“挪”到安全处冒充“相机起点”。
- 未做 Isaac/DA V2 GT 深度对照、未做 TSDF/体素 ray-carve（本任务 2D 投影）；未补洞/去浮片（mesh 障碍保留原始 v4）。

---

## 3. 安全 ESDF / A* 实测（真实 ray-carved 栅格）

**参数**：grid 94×89，cell 0.5 VO unit = **0.07985 m**；height band `[0.20, 2.00] m`，ground band ±0.15 m；robot radius **0.30 m** = 1.878 units = **3.757 cells**；`passable = free & edt_cells > robot_radius_cells`（未知/障碍/膨胀均 blocked）；ESDF = 精确 Felzenszwalb EDT（到最近 occupied cell 中心，单位 cells / units / m）；A*：8 邻域、不切角、octile；`cost = step × (1 + 2.0·clip((pref−edt)/pref,0,1)²)`，`pref = r_cells + 3 = 6.757`；平滑仅允许 clearance ≥ 原始路径最小值的 cells；v3 式：`allow_unknown` 1.5×、无 clearance、无 inflation、同 8 邻域/不切角。

### 3.1 场景结果（真实；`m` 为 GT 锚定米；耗时单次参考）

| 场景 | 起点 → 终点（cells） | 规划器 | 状态 | cells | 长度 m | 平滑 m | min clearance m | unknown 路径 | 展开 | ms |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **N1** 相机起点 → 安全子区入口 S0 [35,22]（距相机 1.615 m） | [32,2] → [35,22] | **ESDF** | ❌ **start_not_passable** | 0 | — | — | — | — | 0 | 0.004 |
| N1 | 同上 | v3 | ✅ ok | 32 | 2.9386 | 2.7347 | **0.0799**（1 cell） | **1 (3.12%)** | 237 | 1.66 |
| **N2** 安全子区 comp0：S0 [35,22] → G0 [93,64]（414 cells / 2.64 m²） | [35,22] → [93,64] | **ESDF** | ✅ **ok** | **64** | **6.2547** | 5.9923 | **0.3388** | **0%** | 324 | 2.65 |
| N2 | 同上 | v3 | ✅ ok | 59 | 6.0208 | 5.7876 | 0.1786 | 0% | 164 | 1.56 |
| **N3** 安全子区 comp1：S1 [20,57] → G1 [0,67]（211 cells / 1.35 m²） | [20,57] → [0,67] | **ESDF** | ✅ **ok** | **23** | **2.0214** | 1.9165 | **0.3194** | **0%** | 125 | 1.01 |
| N3 | 同上 | v3 | ✅ ok | 21 | 1.9279 | 1.7856 | 0.1597 | **1 (4.76%)** | 120 | 0.83 |
| **N4** 相机起点 → 点击地面 patch 质心（RANSAC inlier centroid 投影 → cell [41,45]，state=occupied） | [32,2] → [41,45] | ESDF | ❌ start_not_passable | 0 | — | — | — | — | 0 | 0.004 |
| N4 | 同上 | v3 | ❌ goal_not_passable | 0 | — | — | — | — | 0 | 0.002 |
| **N5** 相机起点 → 最近严格可通行 cell [18,13]（1.422 m；comp 83） | [32,2] → [18,13] | ESDF | ❌ start_not_passable | 0 | — | — | — | — | 0 | 0.002 |
| N5 | 同上 | v3 | ✅ ok | 16 | 1.5286 | 1.4597 | 0.0799 | 1 (6.25%) | 22 | 0.27 |
| **N6** 微型机器人 r=0.09 m：相机起点 → 口袋最远 [42,9] | [32,2] → [42,9] | ESDF | ❌ **unreachable**（expanded 2；起点可通行但 18-cell 8-连通口袋在不切角规则下走不通） | 0 | — | — | — | — | 2 | 0.04 |

**读法**
- **N1 = “从真实相机起点”**：严格 ESDF **拒绝**（start cell state=free，但 clearance 0.113 m < r=0.30 m；相机在托盘/格栅上方）。v3 从同一相机 cell 能“到”入口，但 **min clearance 仅 0.0799 m**、穿 **1 个 unknown** cell、贴障挤出 —— **不安全对比**。
- **N2/N3 = 真实安全子区内的安全路径**：ESDF **unknown=0**、min clearance **0.3388 m / 0.3194 m ≥ 0.30 m**；v3 同起终点分别 0.1786 m / 0.1597 m（且 N3 跨 1 unknown）。ESDF 长度略增（N2 +3.9%：6.2547 vs 6.0208；N3 +4.85%：2.0214 vs 1.9279），展开更多（324 vs 164；125 vs 120），换来 **1.90× / 2.00× 最小间距**——这是 clearance-aware 的核心价值（真实图）。
- **N4 = 用户点击地面目标**：重力地面 inlier 质心投影落点 cell [41,45] 为 occupied（质心被近场物体/结构遮挡），v3 也 `goal_not_passable`；ESDF 先因起点拒绝。说明“点击地板质心”不代表可通行目标——需落到 `passable` cell。
- **N5 = 吸附最近安全 cell**：最近严格可通行 cell 在 **1.42 m** 外（comp 2 仅 83 cells；非相邻，不能当“相机起点”）；ESDF 仍从相机起点拒绝；v3 从相机到它 1.5286 m、clearance 0.0799 m、1 unknown。
- **N6 = 微型机器人**：r=0.09 m 时相机 cell 可通行（0.113≥0.09），但 8-连通可通行块只有 **18 cells（0.115 m²）**；在不切角 A* 下 `unreachable`（expanded 2）；即小机器人也被托盘/格栅口袋困住。

### 3.2 安全子区与缺口（“若不可达，给缺失区域/安全子区”）

| 严格可通行块（r=0.30 m） | cells / 面积 | 离相机最近 cell / 距离 | clearance（近/远） | BFS 步 | 说明 |
|---|---:|---|---|---:|---|
| comp0（最大） | **414 / 2.64 m²** | [35,22] / **1.615 m** | 0.339 / 0.357 m | 61 | 主要安全子区；N2 路径 |
| comp1 | 211 / 1.35 m² | [20,57] / 4.495 m | 0.319 / 0.559 m | 21 | 第二安全子区；N3 路径 |
| comp2 | 83 / 0.53 m² | [18,13] / 1.422 m | 0.319 / 0.339 m | 20 | 最近但小；ESDF A*（不切角）在 83-cell 块内不可达（连通仅靠对角 pinch；v3 可达 21 cells） |
| comp3 | 9 / 0.06 m² | [44,82] / 6.46 m | 0.339 / 0.339 m | 6 | 可忽略小岛 |

- **缺口/原因**：unknown **3,143 cells（37.6%）** = 射线扇面外/被遮挡/低于地面被忽略的射线；occupied 3,278（39.2%）含近场托盘/格栅和 mesh 远场表面；相机周围被近场障碍形成**口袋**（camera cell clearance 0.113 m），离它最近严格可通行 cell 1.42 m，且二者之间**没有**满足 0.30 m 的通道。free 最大连通块 1,313 cells（r=0.06 m 时才全连通），但 r=0.30 m 时被障碍切碎成 414/211/83/9 四块。
- **需要更多视角/条件**：(a) 机器人从安全子区 cell 启动（如 [35,22]），不要求相机正下方；(b) 更多视角/更低位相机（能看清托盘与地面之间的通道）或不同相机挂载；(c) 提高近场深度质量（GT/双目/DA V2）与去掉托盘/格栅遮挡的机位；(d) 若必须相机起点：需更小机器人（但 r≤0.11 m 仍口袋，且口袋障碍是真实物体）或清理障碍——**不能靠算法放宽 clearance 来假装可达**。

---

## 4. 参数扫描（真实 ray-carved 图）

### 4.1 机器人半径（默认 T=8）

| r m | r cells | passable cells | 最大连通块 | 相机起点可通行 | 相机起点块 | 最近可通行距离 m |
|---:|---:|---:|---:|:---:|---:|---:|
| 0.06 | 0.75 | 1,945 | 1,313 | ✅ | 1,313 | 0.00 |
| 0.08 | 1.00 | 1,454 | 753 | ✅ | **18** | 0.00 |
| 0.10 | 1.25 | 1,454 | 753 | ✅ | **18** | 0.00 |
| 0.11 | 1.38 | 1,454 | 753 | ✅ | **18** | 0.00 |
| 0.12 | 1.50 | 1,293 | 698 | ❌ start_not_passable | 0 | 0.08 |
| 0.15 | 1.88 | 1,293 | 698 | ❌ | 0 | 0.08 |
| 0.20 | 2.50 | 1,011 | 570 | ❌ | 0 | 0.36 |
| 0.25 | 3.13 | 853 | 483 | ❌ | 0 | 1.09 |
| **0.30** | **3.76** | **717** | **414** | ❌ | 0 | **1.42** |
| 0.40 | 5.01 | 450 | 170 | ❌ | 0 | 1.71 |
| 0.50 | 6.26 | 290 | 140 | ❌ | 0 | 1.79 |

- 结论：**没有“选个半径就自动从相机起点可达”的甜点**——r=0.06 m 时 start 连通 1,313 cells 只因 clearance 仅 >0.06 m（可贴障 6cm，等同无障碍意义）；r=0.08–0.11 m 起步但仅 18-cell 口袋；r≥0.12 m 直接不可起步。0.30 m 是本文默认设计参数（非特定机型）。

### 4.2 障碍端点命中阈值 T（默认 r=0.30 m）

| T | free | occupied | unknown | 相机 free | start clearance m | passable @r0.30 | 最大可通行块 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 982 | 4,241 | 3,143 | 57/57 | 0.113 | 109 | 59 |
| 2 | 1,222 | 4,001 | 3,143 | 57/57 | 0.113 | 263 | 165 |
| 4 | 1,530 | 3,693 | 3,143 | 57/57 | 0.113 | 422 | 184 |
| **8** | **1,945** | **3,278** | **3,143** | **57/57** | **0.113** | **717** | **414** |
| 12 | 2,284 | 2,939 | 3,143 | 57/57 | 0.113 | 927 | 553 |
| 20 | 2,768 | 2,455 | 3,143 | 57/57 | 0.179 | 1,181 | 752 |

- 阈值越低障碍越多（T=1 仅 59-cell 最大块、且 start 仍不通过）；T=8 取平衡（障碍点命中分位 18–497）；T=20 虽块更大但 start clearance 仍 0.179 m < 0.30 m，且高阈值可能漏掉真实近场障碍（如细杆/低矮边缘）→ 不采用。**所有 T 下相机 free 57/57 不变**。

---

## 5. 与旧 v4 / v3 的关系

- **旧 v4**（`REPORT.md`，camera-prior up、无 ray-carving、mesh-only）：网格 94×81、cell 0.5 units；free 47/occ 396/unknown 7,171；相机 0/57 free；严格 ESDF 从相机到点击目标 `goal_not_passable`；v3 R2/R3 unknown 93.1%/97.4%。→ 结论仍成立（那是同一个 mesh 在**错误 up 且无自由空间**下的结果）。
- **新 C3**：up 用 GT 重力锚定（修正 20.63°）、尺度用 GT Sim3 米制锚定、加 ray-carving → 相机 free 57/57、近场 free 1,945；但近场障碍（真实托盘/格栅）导致相机 cell clearance 0.113 m 不可作为 r=0.30 m 起点。严格 ESDF 从真实相机起点仍 `start_not_passable`；**安全子区**内 ESDF 可达（N2/N3，unknown=0，clearance≥0.30 m）。
- **v3 式对比**：旧 v3 没有近场观测 → 穿 unknown 93–97%；新图 v3 从相机到 S0 只有 1 unknown（3.1%）、clearance 0.0799 m，仍不安全；安全子区内 v3 0 unknown 但 clearance 仅 0.1786/0.1597 m（ESDF 1.9–2.0×）。→ clearance-aware 在真实近场图上有实际价值（N2/N3），但**不能**把 v3 的“可达”当安全，也不能把“相机 free”当“相机可安全起步”。
- **历史 v3 sparse-map**（3.078 units/16 展开、不同图）不参与本报告比较。

---

## 6. 图（`out_nearfield/`）

![near-field occupancy + ESDF + paths](out_nearfield/occupancy_esdf.png)

左：近场 ray-carved 占用（unknown 深灰 / free 浅绿 / occupied 红 / inflated 橙；`CAM`=相机起点 cell，`S0/G0`=最大安全子区起终点，`S1/G1`=第二块；橙=v3 从相机到 S0 的不安全路径）。右：ESDF（米制热度 0–2.2 m）+ 严格 ESDF 安全路径（青/绿）。
**可见**：相机在顶部被近场障碍围绕（clearance 0.11 m），S0 在 1.6 m 外的自由带入口；最大安全块是一条沿右上斜向延伸到右下角的自由通道（414 cells）；青线 ESDF 全程在 free 内（unknown=0），与 v3 橙线（贴障 0.08 m）形成对比；大量 unknown 在射线扇面外。

![before/after ray-carving](out_nearfield/nearfield_reconstruction.png)

BEFORE：mesh+重力（无 ray-carving）free 680 / occ 1021 / unknown 6665，相机 cells free 0/57。AFTER：+ ray-carving free 1,945 / occ 3,278 / unknown 3,143，相机 free 57/57。近场“已观测”来自 57 关键帧深度射线的真实 carve，不是猜 free。

Android 预览：`out_nearfield/android/nearfield_{occupancy,esdf,overlay}.png`（overlay = ESDF + comp0 安全路径 + 起终点/CAM）。

---

## 7. Android 可消费产物（v6 集成；`out_nearfield/android/`，未真机验证）

- **`nearfield_scene_safe_subarea.json`**（★ 安全演示）：`SpatialGridView` 兼容 scene（`navigation.grid.{cols,rows,occupancy,origin_world,u,v,cell_units=0.5,cell_m=0.07985,relative_fallback=true,metric=false,metric_anchored=true,scale_m_per_unit=0.15971,up,gravity_aligned}`、`navigation.start_cell`=S0 [35,22]、`navigation.current_path`=comp0 ESDF 路径 6.2547 m、clearance 0.3388 m、unknown=0；`trajectory`=57 相机 twc）。**注意**：为兼容现有 `SpatialGridView`（它会把 `cell_units` 当显示单位、`metric` 只影响标签），scene 保留 `relative_fallback=true`，避免把 0.5 VO unit 误显示为 0.5 m；米制换算用 `cell_m` / `scale_m_per_unit` / `metric_anchored=true`。**这是“安全子区”场景，不是相机起点**（note 字段已写）。
- **`nearfield_scene_camera_start_refused.json`**：start = 相机 cell [32,2]；`current_path.reached=false`（`start_not_passable`，clearance 0.113 m < 0.30 m）；UI 应显示“当前相机位置不可安全规划/请移动至安全子区或更多视角”。
- **`nearfield_scene_camera_v3_unsafe.json`**：start = 相机 cell，v3 allow_unknown 到 S0 的路径（2.9386 m，clearance 0.0799 m，1 unknown）——**仅红色“不安全对比”**，不要当安全路径。
- **`nearfield_esdf.json`**（559 KB，权威）：occupancy（after/before）、esdf_cells/units/m、inflated、passable、camera_cells、safe_subareas、paths_summary、anchor、ground、diagnostics；`*.bin`：occupancy u8、esdf_cells f32、esdf_m f32、passable/inflated u8（各 8–33 KB）。
- **坐标/单位**：`origin_world,u,v,up`、`cell_units=0.5`（VO unit）、`cell_m=0.07985`、`scale_m_per_unit=0.15971`、`gravity_aligned=true`、`metric_anchored=true`（`nearfield_esdf.json` 网格为 `metric_anchored=true`；scene 为兼容旧 `SpatialGridView` 设 `relative_fallback=true`，不把 0.5 VO unit 误标成 0.5 m）；**高度带用米** `[0.20,2.00]m`、ground band ±0.15 m；`up` 是重力锚定 (-0.0317,-0.9492,-0.3130)，**不是** v4 的 (0,-1,0) 也不是 v3 的 (0,0,1)。world→cell / cell→world 见 `README_ANDROID_V6.md`（与旧 `README_ANDROID.md` §2.4 同公式，但 up/scale 不同）。
- **v6 集成建议**（详见 `README_ANDROID_V6.md`）：在 v4.2/v5 已有 dense nav 入口基础上，切到 `nearfield_scene_safe_subarea.json` 展示安全子区路径；状态条明确「相机起点不可安全规划（0.113m<0.30m）；安全子区起点距相机 1.6m」；不显示米制？现在可显示米（GT 锚定，需注“GT scale anchor”）；若产品不能依赖 GT，则用 `manual_anchor` H_m 公式并标“手动锚定”；点击目标须落到 `passable`；不可达时给出缺口（相机口袋/unknown 37.6%）。未做 Android 编译/真机，算法移植同 v1（`edt_2d`+`astar` 已在 host，~150 行）。

---

## 8. 局限与未做

1. **GT 依赖**：重力/米制来自 EuRoC GT（49 帧 + T_BS）；**不是纯 SLAM 自标定**；实际产品若只有 VO：用 ±IMU 重力或已知 H_m（0.90m→s=0.1613，1% 差）替代；无 GT 时米制应标“estimate/anchor”。
2. **相机起点语义**：camera pose 是手持相机（悬在托盘/格栅上方），**不是**合法地面机器人 pose；严格 ESDF 拒绝是正确的。没有把起点改到相机附近 0.5m 或把障碍阈值调低来“制造”可达。
3. **ray-carving 近似**：2D 投影 + 竖直法向门控 + T=8 命中；MiDaS 对齐深度噪声/逐帧尺度不稳（v4 遗留）；105,827 条 below-ground 射线被忽略；可能 carve 到矮障碍后/漏细杆；非 3D TSDF/ESDF、非保守安全证明。
4. **2D 高度带**：`[0.20,2.00]m` 为设计参数（r=0.30 m 也是），非特定机器人；0.15–0.20 m 盲带；不处理悬空/台阶/斜坡/动态。
5. **安全子区**：comp0/comp1 是真实可通行子区，但**起点不是相机**；comp2 在 no-corner-cutting 下不可达（8-连通 BFS 可过但对角 pinch）；N2/N3 平滑路径仍保持 min clearance（已验证：ESDF smoothed min = raw min 0.3388/0.3194；v3 smoothed min 0.0799）。
6. **未做**：Isaac/DA V2 GT 深度对照、TSDF 3D free-space、on-device 实测、Android 真机；N4 地面 patch 质心不可通行只是该候选目标的真实状态（不代表所有地面点击点都不可行——可点 comp0/comp1 内 passable cell）。
7. **时间/单次**：A* ms 级单次；不同运行波动（N2 ESDF 2.6–6.3 ms），仅量级参考。

---

## 9. 复现与交付物

```powershell
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py xunjing\slam-research\dense_nav\scripts\run_nearfield_nav.py   # ~10 s
# -> dense_nav/out_nearfield/*, dense_nav/metrics_nearfield.json/csv
```
（旧 `scripts/run_dense_nav.py` / `out/` / `metrics.json` / `REPORT.md` 仍可独立复现，未改其输出。）

**交付**
- 报告/说明：`REPORT_NEARFIELD.md`（本文）、`out_nearfield/android/README_ANDROID_V6.md`、`README.md`（含 C3 更新段）
- 指标：`metrics_nearfield.json`、`metrics_nearfield.csv`
- 数据：`out_nearfield/nearfield_grid.json`、`out_nearfield/paths_nearfield.json`
- 图：`out_nearfield/occupancy_esdf.png`、`out_nearfield/nearfield_reconstruction.png`
- Android：`out_nearfield/android/{nearfield_scene_safe_subarea.json, nearfield_scene_camera_start_refused.json, nearfield_scene_camera_v3_unsafe.json, nearfield_esdf.json, nearfield_occupancy.png, nearfield_esdf.png, nearfield_overlay.png, *.bin, README_ANDROID_V6.md}`
- 脚本/日志：`scripts/run_nearfield_nav.py`、`logs/run_nearfield_nav.log`（探索：`scripts/explore_anchor.py`、`explore_raycarve.py`、`explore_nearfield.py`、`explore_subarea*.py`）

*报告 v1.0 结束。所有数字见 `metrics_nearfield.json` / `paths_nearfield.json`；诚实记录：重力/米制锚定、近场 ray-carving 覆盖成功；相机起点严格不可达（0.113 m < 0.30 m）；安全子区 ESDF 可达（unknown=0、clearance≥0.30 m）；v3 仅作不安全对比。*

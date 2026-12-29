# 稠密地图驱动的 2D 占用 / ESDF / Clearance-aware A* 导航实测报告（Stage C · task-34）

- **版本：v1.0（host 实测）**；生成时间：2026-12-28 22:10（Asia/Shanghai）
- 目录：`xunjing/slam-research/dense_nav/`（只读输入：`dense_recon/out/*`、`spatial_map/out/*`、`dense_recon/work/scene.txt`；**未修改其他目录**）
- 输入：v4 host dense mesh `dense_recon/out/dense.xmesh`（`XMSH v1`，42,025 顶点 / 70,735 三角；SHA256 `aa3099cb…` 见 metrics）；相机位姿来自 `dense_recon/work/scene.txt`（57 帧，v3.1 mono VO）
- 输出：`out/`（占用/ESDF/路径 JSON+PNG）、`out/android/`（SpatialGridView 兼容 scene、ESDF 数组/二进制、Android 接入说明）、`metrics.json`、`metrics.csv`、`scripts/run_dense_nav.py`

> **诚实声明（先读）**
> 1. 所有真实结果来自 v4 真实 dense mesh；无伪造可达。**真实 v4 稠密图是一层“远处、带孔洞的壳”，相机附近没有网格/地面（最近顶点距相机质心 9.8 VO 单位；相机 z∈[-0.29,0.49]，网格 z∈[6.76,38.15]）。因此 mesh-only 栅格中相机所在格 0/57 为 free；严格 ESDF 规划从相机到远处点击目标全部被如实拒绝（`goal_not_passable`）。**
> 2. v3 式 `allow_unknown` A* 在这些目标上“可达”（路径 93.1%–97.4% 的 cell 是 unknown，即穿过未观测区域），**这不是安全/真实可达**；仅用于对照说明旧启发式的乐观性。
> 3. 唯一由真实 mesh-only 栅格支持的可通行区域是**已观测地面块**（最大严格可通行连通块 27 cells）；R4 在该块内由 ESDF 规划出 10 cells / 5.5355 units 路径（min clearance 1.5 units，0 unknown），与 v3 对照 9 cells / 5.2426 units。R1 额外使用**显式相机轨迹走廊先验**（9 个 robot-traversed cells 标 free，非 mesh 推断）才得到从相机起点出发的 1.2071 units 路径。
> 4. 合成“窄缝 vs 宽缝”对照实验（**SYNTHETIC，不是真实数据**）验证了 clearance-aware A* 的机制与代价：机器人半径 0.5 units（2 cells）时窄缝不可通行，ESDF 绕行宽缝（15.32 vs v3 13.25 units；min clearance 1.0 vs 0.5 units；展开 623 vs 54）；仅半径 1 cell + clearance 代价时 w=2 仍走窄缝（147 vs 54 展开），w=10 才触发绕行（15.32 vs 13.25）。
> 5. 单位是**单目 VO 相对单位，非米、非重力对齐**：up 由 57 个相机朝向的 `-R[:,1]` 均值估计（≈(0,-0.0216,-0.9989,0.0415)）；地面为相机下方 up-aligned mesh faces 的 RANSAC 偏移（d=-2.674；相机高度 0.87–3.83 units）。两者都是启发式，不是测得的重力/地面真值。
> 6. 仅 host（bundled Python 3.12 + numpy/Pillow）验证；**未在 Android 真机/模拟器实跑**；Android 接入为格式 + 基于 `SpatialGridView` 源码契约的建议，见 `out/android/README_ANDROID.md`。

---

## 0. 结论摘要（TL;DR）

| 问题 | 实测答案 |
|---|---|
| 真实 v4 dense mesh 能否驱动从相机当前位置的 2D 安全导航？ | **不能（如实不可达）**。相机附近无网格/地面：最近顶点 9.8 units；mesh-only 栅格 free=47、occupied=396、unknown=7,171（共 7,614，unknown 94.2%）；相机 57 个投影 cell 全部 unknown。严格 ESDF 对 R2（floor patch）/R3（wall）返回 `goal_not_passable`。 |
| v3 点云/栅格启发式在这些目标上？ | R2：v3 allow_unknown 路径 14.6213 units / 29 cells / 443 展开 / min clearance 3.0 / **unknown 93.1%**；R3：46.4056 units / 76 cells / 3,398 展开 / min clearance **0.5** / **unknown 97.4%**。能“到”但主要穿过未观测区域 → 不是安全可达。 |
| 真实 mesh-only 有没有可规划的自由空间？ | 有：最大地面支撑自由连通块 33 cells；严格可通行（r=1.0 unit=2 cells）块 27 cells。R4 在其内：**ESDF 10 cells / 5.5355 units / 20 展开 / min clearance 1.5 units / 0 unknown**，可达；v3 同起终点 9 cells / 5.2426 units / 18 展开 / min clearance 1.5 / 0 unknown；平滑后均 5.0 units。 |
| 相机起点 → 远端相机位姿（显式轨迹走廊先验） | R1：ESDF 与 v3 相同：1.2071 units / 3 cells / 4 展开 / min clearance 15.91 units / 0 unknown。走廊 9 cells 与地面块不连通（最大其他块 33 cells）；相机的 2D 地面投影范围很小（s 0.28、t 0.88 units，端到端仅 ~1 个 cell），所以 R1 不具长走廊区分度。 |
| ESDF + clearance-aware A* 的机制是否有效？ | **合成对照验证有效**：S1（r=0.5u=2 cells）窄缝被阻挡，ESDF 走宽缝：raw 15.3211 / smoothed 14.27 units，min clearance **1.0**，623 展开；v3 走窄缝：13.25 units，min clearance **0.5**，54 展开。ESDF 以 +15.6% 长度 / 11.5× 展开换取 2× 最小间距。S3（r=0.25u、clearance 权重 10）同样绕行宽缝（15.32 vs 13.25）；w=2 时与 v3 同路径但展开 147 vs 54。 |
| 参数鲁棒性 | 6 组网格/密度参数（cell 0.5/0.25 × 最小地面支持 1/2/4）：free 36–191、occupied 396–1,191、unknown 28,725–7,171；严格可通行（r=1.0u）19–70 cells、最大连通块 19–54；**所有组合下相机 cell 均 free=0**。 |
| 与旧 v3 real-map 参考 | v3 稀疏 600 点图（116×161、0.25u、fallback up=(0,0,1)、allow_unknown 1.5×、inflation 0）历史结果：10 cells / 3.078 units / 16 展开；**不同地图/帧/投影**，仅作参考，不能与 dense mesh 结果当同一输入比较。 |
| 交付到 Android？ | ✅ `out/android/`：`dense_nav_spatial_scene.json`（**已按 `SpatialGridView.setData` 源码契约**：`navigation.grid.{cols,rows,occupancy,origin_world,u,v,cell_units,relative_fallback}`、`navigation.start_cell`、`navigation.current_path.{reached,goal_cell,path_cells}`、`trajectory[].twc`）可直接加载；另有 ESDF/占用 JSON + float32/uint8 `.bin` + PNG + `README_ANDROID.md`。未在 Android 实跑。 |

---

## 1. 输入数据事实与诊断

### 1.1 输入资产

| 项 | 值 |
|---|---|
| 网格 | `dense_recon/out/dense.xmesh`（XMSH v1）：**42,025 V / 70,735 T**；边界边 **11,563**、非流形边 **40**（meta） |
| 坐标/单位 | **VO world relative_unit**（单目任意尺度，非米）；`gravity_aligned=false`；`metric=false`；无 GT 深度/无米制 |
| 顶点范围 | x∈[-14.97, 29.20]，y∈[-17.95, 11.76]，z∈[6.76, 38.15] |
| 相机 poses | `dense_recon/work/scene.txt` 57 帧（EuRoC frames 7..119 step 2；v3.1 mono VO）；位置 x∈[-0.13,0.12]、y∈[-1.16,1.82]、z∈[-0.29,0.49]；朝向近似恒定（R≈I） |
| 重建来源 | TSDF + Marching Cubes，MiDaS 单目深度逐帧 RANSAC 对齐 VO 稀疏点（见 `dense_recon/REPORT.md`）；本任务不改输入 |

### 1.2 相机 up 先验 / 地面估计（启发式）

- 单目 VO 无 IMU/重力；对 57 个相机 `Rwc` 取 `up = mean(-R[:,1])` = **(-0.0216, -0.9989, 0.0415)**（std (0.0149, 0.0020, 0.0454)）。即 world≈初始相机系，x 右、y 下、z 前；**up≈-y**（非实测重力）。
- 地面偏移：在 up-aligned 面（`n·up>0.8`、面积加权）且位于所有相机下方（`h<min(cam_h)-0.2`）中做 3000 次 RANSAC，取最大面积带（±0.35 units）→ 面积加权均值 **offset_d = -2.6737**；inlier 245 faces、面积 **5.95 units²**；相机高度（`h_cam - d`）**0.87 / 2.36 / 2.32 / 3.83**（min/mean/median/max）。
- 备选地面偏移（RANSAC 峰，仅敏感性参考）：-2.636（6.17 units²）、-6.611（2.88）、-10.349（1.31）、-4.719（0.89）。本任务选最大面积峰；**非地面真值**，地面选择会影响 free/occupied 计数。

### 1.3 “远场壳层”诊断（为何不可从相机导航）

| 诊断 | 值 |
|---|---:|
| 相机质心 | (0.004, 0.317, 0.095) |
| 最近网格顶点到相机质心距离 | **9.80 units** |
| 距相机质心 <2 / <4 / <6 / <10 / <15 / <20 units 的顶点数 | 0 / 0 / 0 / **3** / 262 / 5,035 |
| 相机 z 范围 / 网格 z 范围 / 间隙 | [-0.29, 0.49] / [6.76, 38.15] / **6.28 units** |
| 相机地面投影范围（plan s / t） | s [15.83, 16.11]（0.28）、t [1.00, 1.88]（0.88）units |
| 相机地面投影轨迹长度（含往返） | 5.038 units |
| mesh 边界边 / 非流形边 | 11,563 / 40 |
| mesh-only 栅格 free / occupied / unknown（总数 7,614） | **47 / 396 / 7,171**（free 0.62%、occ 5.20%、unknown 94.18%） |
| 相机投影 cells 为 free（mesh-only / +轨迹先验） | **0 / 57** ；**57 / 57** |

> 解释：v4 dense_recon 用 120 帧回放的前 57 关键帧 + MiDaS 单目相对深度对齐 VO 点，得到的 mesh 是一层 10–50 units 远、带大量孔洞/浮片的表面壳（可见 `dense_recon/out/preview/contact_sheet.png`）；相机近场 0–6 units 无任何几何、地面也仅有零散 up-facing 片（ground support 171 cells → 47 free cells）。因此“从相机当前位置出发”的 2D 导航在 mesh-only 上**无法安全成立**——不是算法失败，而是地图覆盖不足。该结论与 `dense_recon/REPORT.md` 的限制一致。

---

## 2. 方法（实现：`scripts/run_dense_nav.py`；纯 numpy + Pillow；host 3 s）

1. **平面基与栅格**：由 up 构造 `u = normalize(x - (x·up)up)`（≈+x），`v = up × u`（≈+z）；`origin = smin·u + tmin·v + d·up`（总 bounds 含 mesh+相机，margin 1.0 unit）。`cell=0.5` → **94×81**；world↔cell 见 §1.2/`out/android/README_ANDROID.md` §2.4。
2. **高度带 2D 占据**：`height(p)=p·up - d`；`obstacle band = [0.35, 2.5]` units（机器人高度带启发式）。障碍样本 = 顶点 + 面质心 + 3 边中点（≈325k 采样，投影到 cell；带内→occupied）。地面支持样本 = 顶点 + 面质心，`|height| ≤ 0.35`；ground count ≥ `min_ground_support`（默认 1）→ 候选 free。**occupied 优先于 free；无任何支持 → unknown（不猜测 free；孔洞不会被当自由空间）**。
3. **轨迹先验（仅显式变体）**：`state_aug` 额外把相机地面投影折线周围 `corridor=0.6 units` 内的 cells 标 free（仅 9 cells；**这是 robot 实际走过的先验，不是 mesh 推断**；R1 用）。
4. **ESDF（精确 EDT）**：Felzenszwalb 1D 两遍（行、列）→ 每 cell 到最近 occupied cell 中心的欧氏距离（cells）；`clearance_units = edt_cells × 0.5`。自检：17×23 随机图 vs brute force **max abs error 0.0**（`metrics.self_tests`）。
5. **可通行/膨胀**：`robot_radius_units=1.0`（**任意 VO 相对单位，不是米**；= 2 cells）。`passable = (state_aug==1) & (~occ) & (edt_cells > 2.0)`；`inflated = free & edt_cells ≤ 2`（20 cells）。ESDF 规划器：未知/障碍/膨胀全部 blocked。
6. **Clearance-aware A\***：8 邻域（对角 √2；不切角：对角需两正交邻居 allowed）；封闭集 A* + octile 启发（h 对代价 ≥1 可采纳）；**代价 = step × (1 + 2.0·clip((pref−edt)/pref,0,1)²)**，`pref = robot_radius_cells + 3 = 5 cells`；未知不允许；`max_expansions=300000`。输出 cells/world、原始长度、展开、min clearance（含/不含端点）、unknown 占比、耗时、状态（`ok / start_not_passable / goal_not_passable / unreachable / max_expansions / out_of_bounds / esdf_unavailable_fallback_required`）。
7. **v3 式对照（同一 dense 栅格）**：完全按 v3 `real_map` 实测设置复刻：`allowed=~occupied`、**allow_unknown=true（unknown 1.5×）**、对角允许/不切角、无 clearance 代价、无 inflation、octile、`smooth_path=true`。即“点云/栅格启发式 A*”：只看 occupied，未知可走。
8. **路径平滑**：line-of-sight 捷径（逐段超覆盖 cell 检查）；ESDF 路径平滑时**仅允许 `edt_cells ≥ 原始路径最小 clearance` 的 cell**（否则会切回窄缝/低间距；见 S3），并报告平滑后的 min clearance / unknown；v3 路径按其原规则只在 `~occupied` 中平滑，可切未知。
9. **参数扫描**：cell ∈ {0.5, 0.25} × `min_ground_support` ∈ {1,2,4}；robot radius ∈ {0.25,0.5,1.0,1.5} units。**合成对照**：64×40、0.25 units/cell，竖墙（cols 30–31）留窄缝（rows 18–20，3 cells）与宽缝（rows 5–12，8 cells）；S1 r=0.5u(2 cells)、S2 r=0.25u(1 cell)+w=2、S3 r=0.25u+w=10；edge tests：起点/终点障碍、全封堵、无 ESDF、越界。
10. **v3 历史参考**：读取 `spatial_map/out/real_map_grid.json`/`real_map_path.json`（不重跑）。

---

## 3. 真实 dense mesh 结果

### 3.1 主栅格（cell=0.5，min_ground_support=1，r=1.0 unit=2 cells）

| 统计 | 值 |
|---|---:|
| 栅格 | 94 × 81 = 7,614 cells（0.5 units/cell） |
| mesh-only | free **47** / occupied **396** / unknown **7,171** |
| ground support cells / 采样点数（去重前） | 171 cells；ground samples 2,469、obstacle samples 24,040 |
| + 轨迹先验（9 cells 标 free） | free **56** / occupied 396 / unknown 7,162 |
| 严格可通行（+轨迹先验，r=2 cells） | **36** cells = 地面块 27 + 走廊 9（连通块：27、9…） |
| inflated（≤2 cells） | 20 cells |
| 最大自由连通块 / 最大严格可通行连通块（mesh-only） | 33 / 27 cells |
| 相机起点连通块（+轨迹先验） / 最大其他块 / 是否连通 | **9** / 33 / **否** |
| 相机 cells 为 free（mesh-only / aug） | 0/57 / 57/57 |
| ESDF 最大距离 | 21.93 units |

### 3.2 真实场景对照（同一 GT-free 栅格；单位 VO 相对单位；耗时单次 ms 级仅供参考）

| 场景 | 地图变体 | 规划器 | 可达/状态 | cells | 路径长 units | 平滑后 units | 展开 | min clearance units (cells) | unknown 路径占比 | 耗时 ms |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| **R1** 相机起点→远端相机位姿 | mesh+轨迹先验 | ESDF | ✅ ok | 3 | 1.2071 | 1.1180 | 4 | 15.9138 (31.83) | 0% | 0.10 |
| R1 | 同上 | v3 | ✅ ok | 3 | 1.2071 | 1.1180 | 4 | 15.9138 | 0% | 0.08 |
| **R2** 相机起点→点击 floor patch 质心（cell [34,31]，state=unknown） | mesh+轨迹先验 | ESDF | ❌ **goal_not_passable** | 0 | — | — | 0 | — | — | 0.002 |
| R2 | 同上 | v3 | ✅ ok | 29 | 14.6213 | 14.0801 | 443 | 3.0 (6.0) | **93.1%** (27/29) | 2.85 |
| **R3** 相机起点→点击 wall 质心地面投影（cell [28,38]，state=unknown） | mesh+轨迹先验 | ESDF | ❌ **goal_not_passable** | 0 | — | — | 0 | — | — | 0.003 |
| R3 | 同上 | v3 | ✅ ok | 76 | 46.4056 | 44.8200 | 3,398 | **0.5 (1.0)** | **97.4%** (74/76) | 22.88 |
| **R4** mesh-only 已知可通行地面块内最远两点（[53,23]↔[45,17]，comp 27） | mesh-only | ESDF | ✅ ok | 10 | **5.5355** | 5.0000 | 20 | **1.5 (3.0)** | 0% | 0.18 |
| R4 | mesh-only | v3 | ✅ ok | 9 | **5.2426** | 5.0000 | 18 | 1.5 | 0% | 0.21 |

**读法与诚实结论**
- **R2/R3 = 从相机出发的远端点击目标**：严格 ESDF 在入口检查即拒绝（goal 落在 unknown；且相机走廊 9 cells 与地面块 33 cells 不连通；中间 6.28 units 的 z 间隙无观测）。v3 的 allow_unknown 能绕/穿过去，但 93–97% 路径 cell 是 unknown；R3 的 v3 路径甚至离障碍 **0.5 units（1 cell）**、展开 3,398 次——这是“穿未知 + 贴障碍”的乐观路径，不可用于安全导航。**没有伪造可达**。
- **R4 = 真实 mesh-only 已观测地面块内的可达路径**：在最大严格可通行连通块（27 cells，地面带 free + clearance>2 cells）内选最远两点；ESDF 10 cells / 5.5355 units / min clearance 1.5 units / 0 unknown；v3 9 cells / 5.2426 units / min clearance 1.5 / 0 unknown；ESDF 原始路径长 **+5.6%**、展开 +2（20 vs 18），但两者最小间距相同（1.5 为端点固有）；平滑后均为 5.0 units。这证明在**已观测地面块**上 ESDF 可以工作；但它不是从相机当前位置出发，也不覆盖远场。
- **R1 = 显式轨迹先验下从相机出发**：相机地面投影端到端范围极小（s 0.28、t 0.88 units；相机 2D 往返路径 5.04 units 但端到端最远仅 2 cells），所以 R1 只有 3 cells / 1.2071 units、ESDF 与 v3 结果相同；它只证明“已走过走廊”可被严格 ESDF 规划（0 unknown，clearance 15.91）。走廊 9 cells 与 mesh 地面块不连通 → 不能借它进入 mesh 区域。

### 3.3 参数敏感性（mesh-only 栅格；相机 cells free 均为 0）

| cell units | min_ground_support | 栅格 | free | occupied | unknown | passable r=0.25 / 0.5 / 1.0 / 1.5 units | 最大 passable 连通块 @r=1.0 | camera cells free |
|---:|---:|---|---:|---:|---:|---|---:|---:|
| 0.5 | 1 | 94×81 | 47 | 396 | 7,171 | 47 / 30 / **27** / 24 | 27 | 0 |
| 0.5 | 2 | 94×81 | 46 | 396 | 7,172 | 46 / 30 / 27 / 24 | 27 | 0 |
| 0.5 | 4 | 94×81 | 36 | 396 | 7,182 | 36 / 22 / 19 / 16 | 19 | 0 |
| 0.25 | 1 | 187×161 | 191 | 1,191 | 28,725 | 109 / 85 / **70** / 60 | 54 | 0 |
| 0.25 | 2 | 187×161 | 170 | 1,191 | 28,746 | 93 / 72 / 59 / 50 | 49 | 0 |
| 0.25 | 4 | 187×161 | 108 | 1,191 | 28,808 | 58 / 47 / 36 / 29 | 32 | 0 |

- 更细网格（0.25）free/passable 数增加（1.35%→2.5% ground cells）但 unknown 占比仍 >95%，相机 cells 仍非 free；增大 `min_ground_support`（去噪/最低密度）free 47→36（0.5 cell）或 191→108（0.25 cell），最大可通行块略减。**结论不变**：真实 v4 mesh 不足以从相机导航。
- 地面选择敏感性：不同 ground offset（-2.636/-6.611/-10.349/-4.719）会改变 free/occ；本任务用最大面积峰 `-2.674`；未穷举地面候选（见限制）。

### 3.4 v3 历史 sparse-map 参考（不是同一栅格）

`spatial_map/out/real_map_path.json`：v3 真实 600 点稀疏 map，116×161、0.25 units/cell、fallback up=(0,0,1)（非重力）、`allow_unknown=true@1.5×`、inflation 0、free 94 / occupied 377 / unknown 18,205；twc[8]→twc[99]：**reached，10 cells，12.3137 cells 长 = 3.0784 units（平滑 3.0104），expanded 16**。仅作历史参考；不能与本任务 dense mesh（不同地图/帧/up/密度）当同一输入做数值排名。

---

## 4. 合成控制实验（SYNTHETIC — 仅算法机制验证，不是真实可达声明）

网格 64×40、0.25 units/cell；竖墙 cols 30–31 留**窄缝 rows 18–20（3 cells，中心 clearance 2 cells=0.5u）**与**宽缝 rows 5–12（8 cells，中心 clearance 4–5 cells）**；start=(5,19)，goal=(58,19)。ESDF：精确 EDT；v3：unknown 不允许/无（该图无 unknown），无 clearance，走最短。

| 场景 | 规划器 | 可达 | 原始长度 units | 平滑后 units | 平滑后 min clearance | 展开 | 耗时 ms | 最小间距 units (cells) |
|---|---|---|---:|---:|---:|---:|---:|---:|
| **S1** r=0.5u (2 cells) | ESDF | ✅ | **15.3211** | 14.2700 | 1.0 | **623** | 6.06 | **1.0 (4.0)** |
| S1 | v3 | ✅ | **13.2500** | 13.2500 | 0.5 | **54** | 0.66 | **0.5 (2.0)** |
| **S2** r=0.25u (1 cell), w=2 | ESDF | ✅ | 13.2500 | 13.2500 | 0.5 | 147 | 1.25 | 0.5 (2.0) |
| S2 | v3 | ✅ | 13.2500 | 13.2500 | 0.5 | 54 | 0.72 | 0.5 |
| **S3** r=0.25u, w=10 | ESDF | ✅ | **15.3211** | 14.2514 | **1.0** | **505** | 3.39 | **1.0 (4.0)** |
| S3 | v3 | ✅ | 13.2500 | 13.2500 | 0.5 | 54 | 0.63 | 0.5 |

**解读**
- **S1（半径 2 cells）**：窄缝中心 clearance=2 cells **不满足 `>2`** → ESDF 绕宽缝；v3 不感知 clearance，照走窄缝。ESDF 原始长 +15.6%、平滑 +7.7%、展开 11.5×（623 vs 54），换 min clearance **2×**（1.0 vs 0.5 units）。这是“安全 vs 短路”的核心 trade-off。
- **S2（半径 1 cell、w=2）**：窄缝已可通行；clearance 代价不足以抵消绕行 → 路径与 v3 相同（13.25 units，min clearance 0.5），仅展开更多（147 vs 54）。**诚实记录：w=2 不足以在可行窄缝时强制绕行**。
- **S3（半径 1 cell、w=10）**：clearance 代价足够大 → 即使窄缝物理可行，ESDF 也选择宽缝绕行（15.3211 vs 13.25；min clearance 1.0 vs 0.5；展开 505 vs 54）。平滑在“保持原始最小 clearance”约束下为 14.2514，仍不回到窄缝。
- **路径平滑**：若不做 clearance-preserving 约束，S3 的 LOS 捷径会切回窄缝（长度 13.25、min clearance 0.5）——本实现已约束为 `edt ≥ 原始 min`，并报告平滑后的 min clearance；R4/S1 平滑也保留 min clearance（1.5/1.0）。
- **边界状态测试**（合成图）：起点在障碍 → `start_not_passable`；终点在障碍 → `goal_not_passable`；两缝全封堵 → `unreachable`（ESDF 展开 768 / v3 1,008）；无 ESDF → `esdf_unavailable_fallback_required`（不静默退化）；越界 → `out_of_bounds`。全部返回明确状态、不崩溃、不伪造路径。

---

## 5. 图

![v4 dense mesh: 2D occupancy + ESDF + paths](out/occupancy_esdf.png)

左：mesh-only 占用（unknown 深灰 / free 浅绿 / occupied 红 / inflated 橙；蓝点=轨迹先验 cells；粉点=候选目标；绿色=R4 起终点）；右：ESDF 热图（0→6 units，红→黄→绿→蓝；unknown 深灰、occupied 黑）+ 路径（青=ESDF，橙=v3 allow_unknown）。**可直接看到**：unknown 占绝大部分；相机起点在左上方孤立小区域（蓝绿），与右侧/下方 mesh 地面块/障碍不连通；v3 橙线是穿 unknown 的长折线；青色 ESDF 路径只在 R4 地面块（真实可达）与 R1 相机小走廊出现。

![synthetic gap vs detour](out/synthetic_validation.png)

合成对照（**非真实数据**）：左=占用+膨胀；右=ESDF+路径。青=ESDF r=0.5u（绕宽缝）；橙=v3 r=0.5u（穿窄缝）；绿=ESDF r=0.25u w=2（同 v3 窄缝）；紫=v3 r=0.25u；白=ESDF r=0.25u w=10（绕宽缝）。

Android 预览：`out/android/dense_nav_occupancy.png`、`dense_nav_esdf.png`、`dense_nav_overlay.png`（R4 ESDF 路径叠加）。

---

## 6. 与 v3 点云启发式的对比结论（限定）

1. **在同一真实 dense 栅格上**，v3 式“unknown 可走 + 无 clearance”把“可达”扩大到了未观测区域：R2/R3 的 93.1%/97.4% 路径 cell 是 unknown，min clearance 可低至 0.5 units。**这不是真实可达**；严格 ESDF 拒绝（goal 落在 unknown）才是诚实结果。
2. **ESDF + clearance-aware A\*** 在可通行已知区域内工作正常：R4 真实地面块可达（10 cells/5.5355 units，min 1.5 units，0 unknown，+5.6% 原始长度 vs v3）；合成 S1/S3 证明当窄缝不满足半径或 clearance 代价足够大时会绕行宽缝，以更高展开/略长路径换取 2× 最小间距；S2 说明 clearance 权重需按场景配置（w=2 不足）。
3. **不能声称**：“本系统在真实 EuRoC v4 稠密图上实现了从相机到用户目标的自主导航”。真实结果恰恰相反：mesh-only 相机起点不可用；需要显式轨迹先验（R1）或仅在地面块内（R4）；远端目标仅 v3 allow_unknown 能穿过 unknown。
4. **v3 历史 real-map 路径（3.078 units）** 与 dense mesh 结果不可直接比（不同地图、投影、尺度、密度、unknown 比例）。

---

## 7. Android 集成建议（摘要；完整见 `out/android/README_ANDROID.md`）

- **已核对现有 `SpatialGridView.java` 契约**：`setData(spatial,map)` 读取 `spatial.navigation.grid.{cols,rows,occupancy,origin_world,u,v,cell_units,relative_fallback}`、`navigation.start_cell`、`navigation.current_path.{reached,goal_cell,path_cells}`、`map.trajectory[].twc`；`setPath` 读取 `goal_cell/reached/path_cells`。`out/android/dense_nav_spatial_scene.json` 已按此生成（R4 路径 + mesh-only 占用 + 相机轨迹）。**最小改动**：新 `DenseNavActivity`（或复用 `SpatialMapActivity` 布局）→ `spatialGridView.setData(scene, scene)`；从 `Dense3DViewActivity` 工具栏/`DenseMapActivity` 卡片加「基于稠密地图导航」入口。
- **v4.2**：只读展示 scene + 状态条；点击 → 最近 `passable` cell；不可达/未知起点时显示「当前稠密地图无安全可达路径（起点不可用/目标未知）」，不画 v3 allow_unknown 路径（如展示须红色“不安全对比”）。可选在 `DenseGLView` 用 `path.world_points`（与 dense.xmesh 同坐标系的地面折线）画 GL_LINES 3D overlay。
- **v5**：on-device 移植 `edt_2d` + `astar`（~150 行；输入 `dense_nav_esdf.json`/`.bin` 或本地重算），支持 robot radius/clearance weight/cell 参数；把 ESDF/occupancy 纳入 `DenseMapStore`；回退显式化（无 ESDF → 报错/提示，不静默 allow_unknown）。
- **协议**：JSON `dense_nav_esdf.json`（occupancy 0/1/2、esdf_cells/units、inflated、passable、trajectory_cells、start/goals、grid 元数据、ground、paths_summary）；二进制 `.bin`（occupancy u8、esdf_cells f32、esdf_units f32、passable u8、inflated u8）；PNG 预览；`dense_nav_spatial_grid.json`（v3 grid schema）、`dense_nav_spatial_path.json`、3 个 `dense_nav_spatial_scene*.json`。
- **坐标映射/非米制**：严格按 JSON 的 `origin_world,u,v,up_axis,cell_units,offset_d`；`world→cell` 与 `cell→world` 公式见 README_ANDROID §2.4；`metric=false`、`scale_m_per_unit=0`、`cell_m=0` → 不显示米；`up` 是相机先验≈-y（不是 v3 real-map 的 (0,0,1)），不能混用 v3 anchor。
- **未做**：未改 Android 源码、未在真机/模拟器验证；`SpatialGridView` 渲染效果、点击映射、GL overlay 需 android-build 实测。

---

## 8. 局限与未做（诚实清单）

1. **非米制/非重力**：VO 相对单位；up=相机朝向先验、ground offset=RANSAC 启发式（非测量重力/地面真值）；不能用于测量/安全距离/真实导航保证。地面候选敏感性未穷举；不同 offset 会显著改变 free/occ（本任务用最大面积峰）。
2. **真实 v4 网格是远场碎片壳**：最近顶点 9.8 units、相机附近 0–6 units 无几何；孔洞/浮片大量（11,563 边界边、40 非流形）；mesh-only 相机 57 cells 全 unknown；严格 ESDF 从相机到远端点击目标不可达。**未做射线自由空间雕刻（ray-carving）/TSDF free-space / 局部重建 / 补洞 / 去浮片**——这是建议的下一步，不是本报告已实现。
3. **2D 高度带启发式**：只按 estimated-ground 高度带 [0.35,2.5] 投影；非 3D ESDF；忽略悬空/台阶/斜坡/低矮可跨越物/机器人真实形状（仅圆半径 1.0 unit 以 cell 距离近似）；孔洞→unknown（不猜 free），但浮片可能误当障碍。
4. **轨迹走廊先验**：R1 的 free 来自相机实际经过的 cells（9 cells，corridor 0.6 units），非 mesh 推断；未加入 Android 默认主 scene（主 scene = R4 mesh-only）；若使用 R1 必须标注该先验。
5. **对照公平性**：同 dense 栅格上的 v3 是按 v3 `real_map` 设置复刻（unknown 1.5×、无 clearance、无 inflation）；v3 历史结果是不同 sparse map/fallback up；v3 真实运行时的 `force_trajectory_free` 等未复刻（本任务网格无强制轨迹 free，除显式 R1）。
6. **重复/基准**：每场景单次运行；A* 耗时 ms 级、随机器负载波动（S1 ESDF 2.2–6.1 ms 跨次），只作量级参考，不是严格 benchmark；未做多次统计。
7. **未验证**：Android 端运行/性能；on-device EDT/A*；动态障碍/多楼层/回环/控制；自研 mono_vo/其他系统。
8. **合成实验仅验证机制**：S1/S2/S3 是明显标注的合成图，不构成真实可达性声明；真实结论以 R1–R4 为准。

---

## 9. 复现与交付物

```powershell
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py xunjing\slam-research\dense_nav\scripts\run_dense_nav.py
# -> dense_nav/metrics.json, metrics.csv, out/*, out/android/*
```
（或 `cd xunjing\slam-research\dense_nav; & $py scripts\run_dense_nav.py`；只读输入 `../dense_recon/out/*`、`../spatial_map/out/*`；运行 ~3 s；日志 `logs/run_dense_nav.log`。）

**交付物**
- 报告/说明：`REPORT.md`（本文）、`README.md`、`out/android/README_ANDROID.md`
- 指标：`metrics.json`（含全部路径 cells/world、ground、diagnostics、sweep、synth、v3 hist、self_tests、conclusions）、`metrics.csv`
- 栅格/ESDF/路径：`out/dense_nav_grid.json`、`out/paths_real.json`、`out/paths_synthetic.json`
- 图：`out/occupancy_esdf.png`、`out/navigation_real.png`、`out/synthetic_validation.png`
- Android：`out/android/{dense_nav_spatial_scene.json, dense_nav_spatial_scene_r1_trajprior.json, dense_nav_spatial_scene_r2_v3_unknown_unsafe.json, dense_nav_spatial_grid.json, dense_nav_spatial_path.json, dense_nav_esdf.json, dense_nav_occupancy.png, dense_nav_esdf.png, dense_nav_overlay.png, *.bin, README_ANDROID.md}`
- 脚本/日志：`scripts/run_dense_nav.py`、`logs/run_dense_nav.log`、`logs/dump_final.py`（读数用）

*本报告 v1.0 结束。所有数字可在 `metrics.json`/`metrics.csv` 与 `out/paths_*.json` 逐项复核；真实不可达与 v3 穿 unknown 均如实记录，无伪造可达。*

# Android 接入说明 — 稠密地图 2D ESDF / 可通行占据 / 路径（task-34 Stage C）

> 状态：**host 已完成并实测**；本目录为 Android 可直接消费的产物 + 接入建议（**未在 Android 真机/模拟器实跑**，集成由 android-build 执行）。
> 数据源：EuRoC MH01 v4 host dense mesh（`dense_recon/out/dense.xmesh`，42,025 V / 70,735 T）。**单位 = 单目 VO 相对单位，不是米；无重力/IMU；`metric=false, gravity_aligned=false`。**
> ⚠️ 真实 v4 网格是**远处、碎片化壳层**：相机在 z≈0，网格 z≥6.76；相机附近无网格/地面（最近顶点距相机质心 9.8 VO 单位）；mesh-only 栅格中相机所在格全部 unknown。严格 ESDF 规划从相机到远处点击目标**不可达（如实拒绝）**；v3 式 allow_unknown 路径 93–97% 走 unknown，**不可当作安全可达**。详见 `../../REPORT.md`。

## 1. 文件清单（本目录）

| 文件 | 大小 | 用途 |
|---|---:|---|
| `dense_nav_spatial_scene.json` | 96 KB | **首选**：直接喂给现有 `SpatialGridView.setData(scene, scene)` 的合并场景（`navigation.grid` + `navigation.start_cell` + `navigation.current_path` + `trajectory`）；主演示 = **R4 真实 mesh-only 已知可通行地面块 ESDF 路径**（10 cells，5.5355 units，min clearance 1.5 units，0 unknown）。 |
| `dense_nav_spatial_scene_r1_trajprior.json` | 96 KB | 备选场景：栅格 = mesh + **显式相机轨迹走廊先验**（9 个 traversed cells 标 free）；相机起点 → 远端相机位姿；ESDF 路径 1.2071 units、0 unknown、clearance 15.91 units。 |
| `dense_nav_spatial_scene_r2_v3_unknown_unsafe.json` | 97 KB | **仅对比、不安全**：v3 式 allow_unknown 路径到 floor patch（93.1% 路径 cell 为 unknown）；严格 ESDF 拒绝该目标。不要作为导航推荐路径。 |
| `dense_nav_spatial_grid.json` | 412 KB | v3 `occupancy_grid.v1` 兼容的**原始**网格（`cols/rows/occupancy/origin/u_axis/v_axis/...`）。注意 `SpatialGridView.setData` 需要 `navigation.grid` 包装且字段名为 `origin_world/u/v/cell_units/relative_fallback` → 直接用 scene 或按 §2.1 包装。 |
| `dense_nav_spatial_path.json` | 2.4 KB | v3 `path.v1` 兼容的原始路径（`cells` 字段）；`SpatialGridView.setPath` 读 `path_cells` → 用 scene.current_path 或改名。 |
| `dense_nav_esdf.json` | 427 KB | 完整 2D 导航数据：occupancy（mesh-only + traj prior 两份）、`esdf_cells`、`esdf_units`、`inflated`、`passable`、`trajectory_cells`、start/goals、路径摘要、ground/diagnostics。**权威数据格式**。 |
| `dense_nav_occupancy_u8.bin` / `..._traj_u8.bin` | 7.4 KB each | 纯数组：uint8 row-major 0=unknown,1=free,2=occupied（mesh-only / +traj prior）。 |
| `dense_nav_esdf_cells_f32.bin` / `..._units_f32.bin` | 29.7 KB each | 纯数组：float32 little-endian row-major；`esdf_cells`（格）/`esdf_units`（=cells×0.5 VO 单位）。 |
| `dense_nav_inflated_u8.bin` / `dense_nav_passable_u8.bin` | 7.4 KB each | uint8：默认机器人半径 1.0 VO 单位（=2 cells）的膨胀掩码 / 严格可通行掩码（free & edt_cells>2，基于 +traj-prior 地图）。 |
| `dense_nav_occupancy.png` / `dense_nav_esdf.png` / `dense_nav_overlay.png` | ~3.5 KB each | 预览：占用（unknown 深灰/free 浅绿/occupied 红/inflated 橙）；ESDF 热度；ESDF+R4 路径叠加。分辨率 94×81 ×8 = 752×648。 |
| `../../metrics.json` / `../../metrics.csv` | — | 全部真实/合成场景的路径长度、展开、最小间距、未知占比、耗时、节点状态。 |
| `../../REPORT.md` | — | 完整方法/结果/局限/Android 建议。 |

## 2. 与现有 Android 视图的对接（已核对现有源码契约）

### 2.1 `SpatialGridView`（现有类；`app/src/main/java/com/xunjing/slam/SpatialGridView.java`）

已核对 `setData(JSONObject spatial, JSONObject map)` 读取：

```
spatial.navigation.grid.{cols, rows, occupancy[], origin_world[3], u[3], v[3], cell_units, relative_fallback}
spatial.navigation.start_cell[2]
spatial.navigation.current_path.{reached, goal_cell[2], path_cells[[i,j],...]}
map.trajectory[].twc[3]      // 轨迹点（map 可传同一个 scene JSON）
```
`setPath(JSONObject path)` 读取 `goal_cell`、`reached`、`path_cells`。

`out/android/dense_nav_spatial_scene.json` 已按此契约生成（网格 94×81、0.5 units/cell、`relative_fallback=true` → `metric=false`）。**最小改动**：在 Activity 中
```java
JSONObject scene = new JSONObject(readAsset("dense_nav/dense_nav_spatial_scene.json"));
spatialGridView.setData(scene, scene);          // 网格+轨迹+当前路径一次加载
// 或只更新路径： spatialGridView.setPath(scene.getJSONObject("navigation").getJSONObject("current_path"));
```
无需修改 `SpatialGridView.java` 即可显示本场景（0 unknown/1 free/2 occupied 与 v3 states 一致）。若要用其它场景（R1/R2）切换 scene 文件即可。若想交互点击重新规划：用界面点击 → 世界坐标（`origin_world + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v`，或 `SpatialGridView.OnTarget` 已在 `SpatialGridView` 里提供 `onTarget(world)`）→ §2.4 的坐标映射→在 `passable` 中找最近可通行 cell → 调 on-device A* 或使用预计算路径。

> 注意：`dense_nav_spatial_grid.json` 是 v3 `occupancy_grid.v1` 原始结构，不是 `SpatialGridView.setData` 期望的 `navigation.grid` 包装；`dense_nav_spatial_path.json` 用 `cells` 而 `setPath` 用 `path_cells`。直接用 `dense_nav_spatial_scene*.json` 最省事；或按上面契约包装/改名。

### 2.2 Dense3D / DenseMap 页面（现有 `Dense3DViewActivity`、`DenseGLView`、`DenseMapActivity`）

建议（v4.2 最小集成 / v5 完整集成）：
1. **入口**：在 `Dense3DViewActivity` 工具栏加「2D 稠密导航」按钮（与现有 `● 实体 / 点云 / 线框` 同排），或在 `DenseMapActivity` 的 dense 资产卡片加「基于稠密地图导航」；点击打开新 `DenseNavActivity`（或复用 `SpatialMapActivity` 的布局，仅把数据源换成 `dense_nav_spatial_scene*.json`）。
2. **展示**：`DenseNavActivity` 里放 `SpatialGridView`（或底部抽屉覆盖层）+ 状态条；`setData(scene, scene)` 即可显示占用/轨迹/路径/起终点。可选：在 `DenseGLView` 上叠加 3D 路径：`path.world_points` 是地面平面上的 3D 折线（VO world 坐标，与 `dense.xmesh` 同一坐标系），可按 `GL_LINES`（宽 3–5 px，亮青色）画在网格之后；起终点用小球/标记。3D 叠加为可选，2D 视图已足够完成验收。
3. **点目标**：把屏幕点击映射到 2D 平面（若在 3D 上 ray-pick，需与 `DenseGLView` 的 MVP 求交；最小实现可直接在 `SpatialGridView` 上点击）。点击 → cell（§2.4）。
4. **可达性提示（必须）**：若目标 cell 非 `passable` 或 A* 返回 `goal_not_passable / start_not_passable / unreachable`，显示「当前稠密地图无安全可达路径」并**不要**绘制 v3 式穿 unknown 的路径；如需展示 v3 对比路径，须明确红色标签「跨 unknown，不安全，仅对比」。
5. **状态/降级**：读取 `dense_nav_esdf.json` 的 `paths_summary` 与 `diagnostics`；当 `camera_cells_free_mesh_only == 0` 时，在导航页明确提示「v4 稠密图近场缺失，起点不可用；仅为已观测自由地面演示/需升级自由空间或局部重建」。不要显示米制距离（`metric=false`，`cell_m=0`）。

### 2.3 数据加载/内存

- 总资产 < 1.2 MB：`dense_nav_esdf.json` 427 KB + 5 个 .bin 共 ~82 KB + scene 96 KB；远小于 `dense.xmesh` 1.6 MB。可直接放 `assets/dense_nav/` 或从 host 导入的 dense map 目录。
- 网格 94×81=7,614 cells；ESDF float32 30 KB；A* 在 7.6k 节点上 <1 ms（合成 64×40、展开 623 节点约 6 ms；见 metrics）。可轻松 on-device 实时重规划。
- 数组布局：**row-major**，`idx = j*cols + i`，`i` 沿 `u`（≈world +x），`j` 沿 `v`（≈world +z）。`occupancy` 0/1/2；`esdf_cells` 0=occupied；`passable` 已经含 `state_with_trajectory_prior` 与 `edt_cells > robot_radius_cells`，若只载 mesh-only 请按公式自行计算。

### 2.4 坐标映射（必须按 JSON 元数据，不要写死）

JSON（`grid` 字段）：
```
origin = origin_world[3]   // 位于估计地面平面上的栅格 (0,0) 角点
u = u[3], v = v[3], up = up_axis[3]   // 正交基；u≈+x, v≈+z, up≈-y（相机 up 先验）
cell_units = 0.5  (VO relative units)
```
- **world → cell**：`s=(p-origin)·u; t=(p-origin)·v; i=floor(s/cell); j=floor(t/cell)`；合法 `0≤i<cols, 0≤j<rows`；`height=(p-origin)·up`。
- **cell → world（地面中心）**：`p = origin + (i+0.5)*cell*u + (j+0.5)*cell*v`；`height=0`。
- **相机位姿投影到地面**：`p_g = p_cam - ((p_cam-origin)·up) * up`（即减掉高度；`up` 来自 JSON，不是 (0,0,1) 或 (0,-1,0) 硬编码）。
- **高度带**：`obstacle = 0.35 ≤ height ≤ 2.5`；`ground band = |height| ≤ 0.35`；地面 offset `d = offset_d`（`offset_d = origin·up`；`height(p)=p·up - offset_d`）。`ground_estimate` 在 `dense_nav_esdf.json`/`metrics.json`。
- **非米制**：`metric=false, cell_m=0, scale_m_per_unit=0`；不要在 UI 显示 m；若必须显示，标注 "VO 相对单位" 或由外部 scale anchor 另算（本任务未提供）。
- 旧 v3 `SpatialGridView` 的 `toUV` 使用 `origin,u,v` 与 cell 中心 `(i+0.5)*cu`；与本 JSON 完全一致（`origin_world,u,v,cell_units`）。`up` 不同：v3 real map 用 fallback (0,0,1)，本图用相机 up 先验 ≈(0,-1,0) + RANSAC ground offset；不要混用 v3 real_map 的 anchor/grid。

### 2.5 On-device 规划（可选，v5）

移植 `scripts/run_dense_nav.py` 中两个纯函数（约 150 行；无外部依赖）：
1. `edt_2d(occ)`：Felzenszwalb 1D 两次（行/列）→ 平方欧氏距离；sqrt → cells。若直接使用 `dense_nav_esdf_cells_f32.bin` 可跳过；若 on-device 更新占据需重算（94×81 极快）。
2. `astar(allowed, start, goal, penalty, ...)`：8 邻域、直走 1/对角 √2、octile 启发；**不切角**（对角需两正交邻居都 allowed）；`allowed = (state_with_traj_prior==1) & (~occ) & (edt_cells > robot_radius_cells)`；`penalty[dst] = 1 + 2.0 * clip((pref - edt)/pref, 0, 1)^2`，`pref = robot_radius_cells + 3`；未知/障碍/膨胀全部 blocked；max_expansions 300000；返回状态需区分 `start_not_passable / goal_not_passable / unreachable / out_of_bounds / esdf_unavailable_fallback_required`。
3. 平滑：可选 line-of-sight 捷径，但 **必须只允许 `edt_cells ≥ 原始路径最小 clearance` 的 cell**（本脚本已这样实现；否则会切回窄缝/低间距路径）。若不做平滑，直接用原始路径。
4. 无 ESDF 回退：显示「ESDF 不可用」；不要静默退回 v3 allow_unknown。若产品需要「极限模式」，可提供显式开关 + 红色警告（`v3_style_occupancy_astar`，unknown 1.5× 代价），默认关。
5. 建议在 Kotlin/C++ 写 unit test：EDT 与 brute-force 对照（我们的 selftest max abs err = 0.0）、起/终点障碍、全封堵、越界、无 ESDF、窄缝 robot radius 边界（合成 S1/S2/S3 场景可在 assets 中作为自测）。

### 2.6 版本建议（供 android-build）

- **v4.2（最小可见交付）**：`DenseNavActivity` + `SpatialGridView.setData(scene, scene)` 展示 `dense_nav_spatial_scene.json`（R4 真实地面块 ESDF 路径）+ 状态条提示（v4 mesh 近场缺失/起点不可用）；按钮从 `Dense3DViewActivity` 进入；可选 3D 路径 overlay（`world_points` GL_LINES）。
- **v5（完整）**：`Dense3DViewActivity` 内嵌「基于稠密地图导航」→ 点目标 → on-device EDT+A*（或先在 host 规划写入 path JSON）→ 路径叠加 mesh + 2D 栅格；把 `dense_nav_esdf.json`/`.bin` 纳入 `DenseMapStore`；增加可达性/未知比例/最小间距显示与「不可达」文案；支持参数（robot radius、height band、cell）与 fallback。
- **不建议**：在真实 v4 网格上直接给用户展示「点哪都能到」；v3 `allow_unknown` 必须显式标注或用红色。要真正达到可导航，需 v5 增加**深度/TSDF 自由空间射线雕刻（ray-carving）/局部高分辨率重建/双目或 IMU 尺度与重力**；本任务只做静态 2D 高度带启发式。

## 3. 已做的验证 & 未做项

- ✅ 已核对 `SpatialGridView.setData/setPath` 源码字段名，并用生成的 `dense_nav_spatial_scene.json` 字段逐一对应（`navigation.grid.{cols,rows,occupancy,origin_world,u,v,cell_units,relative_fallback}`、`navigation.start_cell`、`navigation.current_path.{reached,goal_cell,path_cells}`、`trajectory[].twc`）。
- ❌ 未在 Android 编译/安装/真机运行；未改任何 Android 源码（本任务只写 `dense_nav/`）。`SpatialGridView` 实际渲染效果、点击→cell 映射、GL overlay 需 android-build 验证。
- ❌ 未做 on-device ESDF/A*（仅提供可移植算法与协议）；未做 3D ESDF、动力学/控制、动态障碍、多楼层、米制标定。

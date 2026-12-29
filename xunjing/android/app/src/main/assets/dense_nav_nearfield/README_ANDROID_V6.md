# Android 接入说明 — C3 近场 ray-carving + 重力/米制锚定安全 ESDF（v6 集成，task-41）

> **状态**：host 完成并实测；本目录为 Android 可消费产物 + 接入建议。**未在 Android 编译/真机运行**；`SpatialGridView.java` 字段契约已核对（见下）。
> 数据源：EuRoC MH01 v4 dense mesh + 57 关键帧对齐深度 + VO poses；**重力 up 与米制尺度由 EuRoC GT 锚定**（GT 仅作测量锚定，不参与建图/规划/评测）：
> - up_gravity_vo = **(-0.0317, -0.9492, -0.3130)**（旧 v4 相机先验偏 **20.63°**）
> - **1 VO unit = 0.15971 m**（GT Sim3，位置 RMS 1.01 cm）；cell 0.5 VO unit = **0.07985 m**
> - 高度带 `[0.20, 2.00] m`，ground ±0.15 m；robot radius **0.30 m**（3.757 cells）；ESDF 单位 m。
> - **相机原始起点严格 ESDF 拒绝**（clearance 0.113 m < 0.30 m；相机悬在托盘/金属格栅上方）；安全路径从安全子区 cell 起（距相机 1.6 m）。详见 `../../REPORT_NEARFIELD.md`。

## 1. 文件清单（本目录）

| 文件 | 大小 | 用途 |
|---|---:|---|
| `nearfield_scene_safe_subarea.json` | 108 KB | **★ 安全子区演示 scene**（`SpatialGridView.setData(scene,scene)` 直接可用）：occupancy = ray-carved 93×89 栅格；start = S0 [35,22]（最大严格可通行块 comp0 离相机最近 cell，距相机 1.615 m）；`current_path` = ESDF 路径：**64 cells / 6.2547 m / min clearance 0.3388 m / unknown=0**；`trajectory` = 57 相机 twc。**不是相机起点**。 |
| `nearfield_scene_camera_start_refused.json` | 105 KB | **相机起点（如实拒绝）**：start = 相机 cell [32,2]；`current_path.reached=false`；goal_cell = S0 [35,22]；ESDF `start_not_passable`（clearance 0.113 m < 0.30 m）。UI 用此 scene 展示“当前相机位置不可安全规划”。 |
| `nearfield_scene_camera_v3_unsafe.json` | 106 KB | **仅不安全对比**：相机 cell → S0 的 v3 allow_unknown 路径（2.9386 m，min clearance 0.0799 m，1 unknown cell=3.12%，237 展开）。不要当安全路径；如需展示必须红色标“UNSAFE / 穿 unknown / 贴障 8cm”。 |
| `nearfield_esdf.json` | 559 KB | **权威数据**：occupancy（ray-carved / before）、esdf_cells/units/m、inflated、passable、camera_cells、camera_start、safe_subareas、paths_summary、anchor、ground、diagnostics；grid 含 `origin,u,v,up,cell_units,cell_m,metric_anchored,scale_m_per_unit,height_band_m,ground_band_m,robot_radius_m`。 |
| `nearfield_occupancy_u8.bin` / `nearfield_occupancy_before_u8.bin` | 8.2 KB | uint8 row-major：0=unknown,1=free,2=occupied（after / before ray-carving）。 |
| `nearfield_esdf_cells_f32.bin` / `nearfield_esdf_m_f32.bin` | 32.7 KB | float32 LE row-major：ESDF（cells）/ ESDF（米，= cells×0.07985）。 |
| `nearfield_passable_u8.bin` / `nearfield_inflated_u8.bin` | 8.2 KB | 严格可通行掩码（r=0.30 m：free & edt_cells>3.757）/ 膨胀掩码（free & edt≤r）。 |
| `nearfield_occupancy.png` / `nearfield_esdf.png` / `nearfield_overlay.png` | 5–9 KB | 93×89 ×8 = 744×712 预览：占用（unknown 深灰/free 浅绿/occupied 红/inflated 橙）；ESDF（0–2.2 m 红→蓝）；叠加：comp0 ESDF 路径（青）+ CAM/S0/G0。 |
| `../../metrics_nearfield.json` / `.csv` | — | 锚定、ground、ray 统计、N1–N6 场景、半径/阈值扫描、对照。 |
| `../../REPORT_NEARFIELD.md` | — | 完整方法/诚实结论/图/局限。 |

## 2. 与现有 `SpatialGridView` 的契约（已对源码核对）

`SpatialGridView.setData(spatial, map)` 读取：
```
spatial.navigation.grid.{cols, rows, occupancy[], origin_world[3], u[3], v[3], cell_units, relative_fallback}
spatial.navigation.start_cell[2]
spatial.navigation.current_path.{reached, goal_cell[2], path_cells[[i,j],...]}
map.trajectory[].twc[3]
```
`setPath` 读取 `goal_cell / reached / path_cells`。

**v6 scene 的约定（重要）**：
- `SpatialGridView` 只用 `cell_units` 做栅格/轨迹单位换算；`metric` 只影响底部标签文字（`relative` / `metric`），不做米制换算。
- 本 scene 的 `origin_world,u,v,trajectory` 是 **VO world units**，`cell_units=0.5`（VO unit，不是 0.5 m！）。为避免旧视图把 0.5 误当 0.5 m，scene 设 **`relative_fallback=true` → `metric=false`**，并新增：
  `cell_m=0.07985, metric_anchored=true, scale_m_per_unit=0.15971, up=[-0.0317,-0.9492,-0.3130], gravity_aligned=true, height_band_m=[0.2,2.0], ground_band_m=0.15`。
- **`nearfield_esdf.json` 的 grid 是 `metric_anchored=true`** 且 `esdf_m` 已直接给米；v6 UI 可直接显示米（标注 “GT anchored”）。
- 若 v6 新写视图想用 `metric=true`，请把 `cell_units` 换成米（0.07985）并相应缩放 `origin/u/v/trajectory`，或自行用 `scale_m_per_unit` 换算——**不要只把 `relative_fallback` 改 false**（否则 0.5 会被当 0.5 m）。

### 2.1 三种 scene 的 UI 用法
```java
// 1) 安全子区演示（不要标“从相机起点”；提示安全起点距相机 1.6m）
scene = load("dense_nav/nearfield_scene_safe_subarea.json");
gridView.setData(scene, scene);          // start=S0, path=comp0 ESDF, reached=true

// 2) 相机起点如实拒绝（默认入口先展示这个更诚实）
scene = load("dense_nav/nearfield_scene_camera_start_refused.json");
gridView.setData(scene, scene);          // start=CAM cell, current_path.reached=false
// 状态条：相机位置不可安全规划：clearance 0.113 m < 机器人半径 0.30 m；如需继续请移至安全子区（距相机约1.6m）
// 可提供按钮「使用安全子区演示」→ 切到 scene 1。

// 3) 不安全对比（可选，红色警告）
scene = load("dense_nav/nearfield_scene_camera_v3_unsafe.json");
gridView.setData(scene, scene);          // reached=true 但 1 unknown, clearance 0.0799m -> 标 UNSAFE
```
- `current_path.reached=false` 时 `SpatialGridView` 会画 start/goal 标记、不画路径（已核对代码逻辑：只有 `reached` 为 true 才填 `pathCells`）；适合展示“拒绝”。
- 点击重规划：用 `SpatialGridView.OnTarget`（`onTarget(double[] world)`，world=VO units）；换算见 §2.2；在 `passable` 中找最近 cell（建议仅 ±2 cells 内吸附并提示）；若点击处为 occupied/unknown → 提示“目标不可通行/未观测”；不得自动 allow_unknown。
- 点击地面目标注意：重力地面 RANSAC inlier 质心投影 cell [41,45] 是 occupied（真实状态），v3 也 `goal_not_passable`；可点 comp0/comp1 内的 passable cell。

## 2.2 坐标/单位映射（必须读 JSON，不写死）

`nearfield_esdf.json.grid` / scene `navigation.grid`：
```
origin = origin_world (VO world units, 位于估计地面 h=0 的栅格 (0,0) 角点)
u = u[3] ≈ +x；v = up × u ≈ +z 倾斜；up = [-0.0317,-0.9492,-0.3130]（GT 重力锚定，非 (0,-1,0)/(0,0,1)）
cell_units = 0.5 (VO unit) ; cell_m = 0.07985 ; scale_m_per_unit = 0.15971
```
- **world→cell**：`s=(p-origin)·u; t=(p-origin)·v; i=floor(s/cell_units); j=floor(t/cell_units)`；`p` 为 VO world units（dense.xmesh / twc 同坐标系）。
- **cell→world（地面中心）**：`p = origin + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v`；高度 `h=(p-origin)·up`（VO units）；`h_m = h*scale_m_per_unit`；地面 h=0。
- **相机/机器人投影到地面**：`p_g = p - ((p-origin)·up)*up`（用 JSON 的 `up`，不要用 y 或 z）。
- **米制**：长度(m)=VO长度×0.15971；`cell_m`=0.07985；高度带用米定义 `[0.20,2.00]m`、ground ±0.15m（band 换算：0.20/0.15971=1.252 u；2.0/0.15971=12.52 u；0.15 m=0.939 u）。
- **ESDF**：`esdf_cells[j*cols+i]` = 到最近 occupied cell 中心的精确欧氏距离（格）；`esdf_m = esdf_cells*0.07985`；`passable = free & esdf_cells > 3.757`（r=0.30m）；未知/障碍/膨胀均 blocked。
- **GT 标注**：`scale_m_per_unit`/`up` 来自 EuRoC GT（49 poses, frames 23..119; Sim3 RMS 1.0cm; 旋转残差 0.65°）。若产品无 GT，用 `anchor.manual_anchor_alternatives`：`s_H = H_m / 5.58`（mean cam height 5.58 u；H=0.90m→0.16129, H=1.00→0.17921），UI 标“手动 H_m 锚定”；不要默认当 GT。

## 3. 推荐 v6 集成步骤（android-build）

1. **资产**：把本目录 3 个 scene + `nearfield_esdf.json` + `.bin`/PNG 放 `assets/dense_nav_nearfield/`（总 ~0.9 MB）；`nearfield_esdf.json` 也可只解析摘要（paths_summary/camera_start/safe_subareas）。
2. **入口/页面**：复用/扩展 Dense 3D「2D 稠密导航」入口（v4.2/v5 方案）：新 `DenseNavActivity` 或 `SpatialMapActivity` 布局加载 `SpatialGridView`。默认 load **camera_start_refused** scene + 状态条说明；“查看安全子区演示”切换 **safe_subarea** scene（主推）；“对比 v3”红色开关切 **v3_unsafe**。
3. **状态条/引导**（从 `nearfield_esdf.json` 读取）：
   - `camera_start`: `cell=[32,2], state=1, clearance_m=0.113, passable=false, robot_radius_m=0.30`
   - `safe_subareas[0]`: `nearest_to_camera_cell=[35,22], nearest_dist_m=1.615, size_cells=414, area_m2=2.64`
   - 文案：`"相机位于托盘/格栅上方，距最近障碍 0.11 m；0.30 m 机器人无法在此安全起步。已展示距相机 1.6 m 的安全子区路径（unknown=0，最小间距 0.34 m）。"`；禁止自动 allow_unknown。
4. **on-device 规划**（可选，v6 完整）：移植 host `edt_2d`+`astar`（`scripts/run_dense_nav.py`，~150 行）或直接用 `nearfield_esdf.json`/bin。参数：r=0.30m→3.757 cells；cost `1+2*((pref-edt)/pref)^2`，pref=6.757；no corner cutting；`passable` 见上；返回 `start_not_passable/goal_not_passable/unreachable/out_of_bounds/esdf_unavailable_fallback_required`。若目标/起点不可通行：提示，不降级。
5. **3D overlay**：`path.world_points` 是 VO world 地面折线（与 `dense.xmesh` 同坐标系），`DenseGLView` 可 GL_LINES 叠加；起点距相机 1.6m 可在 3D 标出。`trajectory` 为相机 twc（VO world）。
6. **安全/文案**：显示米时标 “GT scale anchor (0.15971 m/unit), not pure SLAM”；不承诺“自主安全导航”；静态 2D、无动力学/控制/3D ESDF；0.30m & 高度带为设计参数。
7. **验收**：加载 3 scene 均不崩；`setData` 正确渲染 occupancy（unknown/free/occupied）与路径；camera_start_refused 不画路径；safe_subarea 画 64-cell 路径；v3 红标；点击 passable 目标能 on-device/预计算重规划；`metric_anchored` 米制值正确（6.2547 m；clearance 0.3388 m）。

## 4. 诚实边界（不要越过）
- **相机原始起点不可安全规划**（0.113 m < 0.30 m；相机悬在木托盘/金属格栅上方，真实近场观测）；安全路径从安全子区起（距相机 1.6m）。不要把 safe_subarea scene 说成“从相机起点”。
- 旧 v4 scene（`../android/dense_nav_spatial_scene.json`）是 camera-prior up + mesh-only 的旧结果；v6 不要把它当最新/安全；保留作历史对照即可。
- r≤0.11m 微型机器人可起步但困在 18-cell 口袋（A* unreachable）；没有“调小半径/阈值就能从相机安全走”的捷径。
- GT 只作重力/尺度锚定；无 GT 时用 H_m 手动锚并标注。
- 未在 Android 实跑；`SpatialGridView` 渲染、点击→cell、on-device 规划、GL overlay 需 android-build 实测。

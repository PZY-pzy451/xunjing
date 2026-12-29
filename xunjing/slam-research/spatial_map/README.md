# 寻径空间地图引擎（spatial_map）— task-22

面向 Android v3.0 的可移植 C++17 空间感知地图与规划模块：**增量 ikd-Tree 地图 + 体素去重 / kNN 基准**、**多平面 & 3D 直线 RANSAC**、**IMU 重力 / 已知相机高度 / 网格尺度锚定**、**2D 占据栅格 + 8 邻域 A\***。纯 Eigen（header-only core + 4 个 .cpp），不依赖 OpenCV / PCL / ROS；host 用 WSL g++9.4 实跑，另已用 NDK r26.2 交叉编译 arm64-v8a / x86_64 JNI `libspatial_map.so`。

> **诚实边界（先读）**
> - 真实输入 `map.json` 是 **EuRoC MH01 离线回放经纯单目 VO 生成的 v2.1 地图**：600 个 `map_points`、113 个位姿、15 个语义点、1 个对象；`source=offline_replay_euroc_mh01`，**relative_unit、is_metric=false、IMU-free、无重力**。它不是仓库实拍，也不是米制真值。
> - 因而本模块对真实地图的**默认锚定结果是 `available=false`**：不猜重力、不伪造米制尺度；相对投影网格 + A* 仅作**规划演示**，结果中显式 `metric=false / path_length_m=0 / gravity_aligned=false`。
> - 真实地图 RANSAC 只得到**部分平面支撑**（6 个平面合计 443/600 点，阈值 0.20 相对单位；RMS≈0.10）；残差 157 点中 **0 条稳健 3D 直线**（会如实报 0，不编造）。算法正确性由合成房间/导航场景验证（6/6 平面、3/3 直线、已知 H=1.5m → scale≈1.0009）。
> - 已知 `up` + 相机高度 `H_m`（或已知网格边长 `L_m`）给出的是**单目尺度锚定**，不是完整 VIO / 在线相机-IMU 标定；`manual_hypothesis/` 中真实地图 `up=(0,-1,0), H=1.0m` 只是**调用方手动假设**（`scale=0.4657 m/unit`），不能当作测得重力/真实米制。
> - 本仓库**不**声称完整 SLAM/VIO 精度、Android 真机性能或自动语义正确率。Android 端由 `android-build` 集成与实测；我们交付 JNI 库/源码/Java 桥与 host 基准。

## 1. 快速开始（WSL）

```bash
cd '/mnt/d/视觉仓储/xunjing/slam-research/spatial_map'

# 单元/集成测试（101 checks）
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -I include -I tools -I /usr/include/eigen3 \
    -DXUNJING_REAL_MAP_JSON='"/mnt/d/视觉仓储/xunjing/android/artifacts/v2.1.0-api29-validation/device-run/mono_maps/map_20261228_081518/map.json"' \
    tests/test_spatial_map.cpp src/geometry.cpp src/anchor.cpp src/occupancy_grid.cpp src/planner.cpp \
    -o /tmp/xunjing_spatial_map/test_spatial_map
/tmp/xunjing_spatial_map/test_spatial_map

# 或 CMake（out-of-tree）
cmake -S . -B /tmp/xunjing_spatial_map/cmake-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/xunjing_spatial_map/cmake-build -j2
(cd /tmp/xunjing_spatial_map/cmake-build && ctest --output-on-failure)

# 一键复现：编译 + 测试 + benchmark + 真实/合成输出 + 可视化 + 校验
bash scripts/run_all.sh
```

已交付的官方日志：`build/spatial_tests.log`（101 PASS / 0 FAIL；CMake；ASan/UBSan；118 项输出校验摘要）、`build/benchmark.log`、`build/validation.log`、`build/demo_{synthetic,real,manual_hypothesis}.log`。

## 2. 目录

```
spatial_map/
  include/xunjing/spatial/
    types.hpp              Vec2/Vec3/Mat3、GridCell
    ikd_tree.hpp           增量 ikd-Tree（Day-1 ikd_tree 演化：insert/erase/rebuild/
                           kNearest/radiusSearch/boxSearch/query stats/validate）
    spatial_map.hpp        IncrementalSpatialMap：addPoints 体素去重 + erase/rebuild + stats
    geometry.hpp           多平面 RANSAC、3D 直线 RANSAC、fitPlanePCA/fitLinePCA
    anchor.hpp             GridAnchorOptions / GridAnchorResult / computeGridAnchor
    occupancy_grid.hpp     OccupancyGrid + buildOccupancyGrid
    planner.hpp            AStarOptions / AStarResult / planAStar
    synthetic_scenes.hpp   合成 room（1992 点：6 平面+3 线+24 外点）/ nav（8x6m+隔墙+箱体）
  src/geometry.cpp anchor.cpp occupancy_grid.cpp planner.cpp
  tools/
    mini_json.hpp          无依赖 JSON 读取器（读真实 map.json）
    json_io.hpp            map.json 加载 + 几何/锚定/栅格/路径 JSON 序列化
    spatial_demo.cpp       真实+合成 demo，产出 out/*.json
    bench_ikd.cpp          ikd tree vs brute-force benchmark，产出 benchmark.json
  tests/test_spatial_map.cpp   101 项 C++ 断言
  android/
    SpatialMapBridge.java        JNI 桥（package com.xunjing.slam）
    spatial_map_jni.cpp          JNI 实现（返回 JSON）
    CMakeLists.spatial.txt       Android CMake 集成片段
    prebuilt/{arm64-v8a,x86_64}/libspatial_map.so   已用 NDK r26.2 编出的 JNI 库
    README_ANDROID_INTEGRATION.md
  schemas/*.schema.json          Draft-07 JSON Schema + index.json
  scripts/
    make_schemas.py validate_outputs.py visualize.py run_all.sh
  out/                           真实/合成 JSON + SVG + PNG 可视化
  benchmark.json                 ikd 基准原始数据
  README.md / REPORT.md / API_ANDROID.md
  build/                         测试/benchmark/demo/CMake/校验日志
```

## 3. 能力速览

### A. 增量地图（`spatial_map.hpp` + `ikd_tree.hpp`）
- `IncrementalSpatialMap opts{voxel_size, IKDTreeOptions}`；`voxel_size<=0` 关闭去重（精确 N benchmark 模式）。
- `addPoints(vector<Vec3>) -> {input,inserted,duplicate_voxels,active_after,elapsed_ms}`：逐帧只插入新体素；`addPoint` 单点版本；非有限输入整批原子拒绝。
- `kNearest(q,k)` → `{id,point,dist2}` 按 `(dist2,id)` 升序；`radiusSearch(q,r[,max_results])`；`boxSearch(low,high)`；查询统计 `lastQueryVisited/Pruned/Returned`。
- `eraseById(id)`、`eraseExact(point)`、`eraseBox(low,high)`、`eraseNear(center,r)` 懒删除/释放体素；`rebuild()` 去 tombstone；`validate()` 校验树+体素 map 不变量。
- 内存：`IKDTree::nodeMemoryBytes()==136 B/node`；`memoryBytes()`；体素 map 另计（基准只统计树节点与 vector）。

### B. 点-线-面（`geometry.hpp`）
- `ransacPlanes(points, RansacPlaneOptions{threshold,max_planes,min_inliers,max_iterations,refine_iterations,seed,has_up,up_world,...})`：顺序多平面 RANSAC + PCA 最小二乘精修；`Plane{id,normal,d,centroid,extent_min,max,inlier_count,inlier_ratio,rms,orientation,inlier_indices}`，平面方程 `n·p+d=0`，`|n|=1`；有 up 时法向朝上并标 `horizontal/vertical/slanted`，无 up 时标 `unknown`（不猜）。
- `ransacLines(points, RansacLineOptions{threshold,max_lines,min_inliers,max_iterations,refine_iterations,min_length,min_sample_distance,seed,...})`：两点假设 + PCA 精修；`Line3D{point,direction,start,end,inlier_count,length,rms,inlier_indices}`。
- 输出 JSON：`planes[] lines[] residual_indices[] residual_points[] residual_count summary`；schema 见 `schemas/geometry.schema.json`。

### C. 重力 / 地面 / 网格 / 尺度（`anchor.hpp`）
- `computeGridAnchor(points_for_extent, planes, GridAnchorOptions)` → `GridAnchorResult`。
- 输入：`has_gravity + gravity_up`（IMU/用户给的世界 up，需归一化可不归一）、`has_camera_position + camera_position_unit`（参考相机中心，通常最后位姿 twc）、`has_camera_forward`、`has_camera_height + camera_height_m`、`has_known_cell + known_cell_m + observed_cell_units`、`desired_cell_m / desired_cell_units_unscaled`、`min_normal_up_dot`、`manual_ground_plane`、`allow_relative_fallback/fallback_up/fallback_forward`。
- 地面选择：`|n·up|>=min_normal_up_dot`、相机在平面正向（`h_units=n_up·cam+d_up>0`）、按 `inlier_count*|n·up|` 选优；比较 ground vs ceiling；无水平面→ground 不可用。
- 尺度：`scale = camera_height_m / h_units`（优先，需要地面+cam+H）或 `scale = known_cell_m / observed_cell_units`；均无 → `scale_available=false, metric=false, cell_m=0`。
- 输出 `available = ground_available && scale_available && frame_usable`；`mode`（`gravity_height` / `gravity_known_cell` / `gravity_ground_no_scale` / `manual_ground_*` / `relative_unscaled_projection` / `known_cell_relative_projection`）、`reason`、`notes`、`ground_plane`、`ground_anchor_point`、`grid_origin`、`u_axis/v_axis/up_axis`（`u×v=up`）、`cell_m/cell_units`、`grid_cols/rows`、`confidence`（**启发式，不是标定概率**；公式写在 `anchor.hpp` 与 JSON `confidence_note`）。
- 重要几何语义：网格轴由 `up` 构造为水平基，`ground_anchor_point` 在所选地面平面上；若地面法向与 up 有夹角（如手动假设），**`grid_origin` 及远离锚点的网格角点不一定严格落在倾斜地面上**（在 up 水平面内）。合成水平地面无此问题。

### D. 占据栅格 + A*（`occupancy_grid.hpp`, `planner.hpp`）
- `buildOccupancyGrid(anchor, points, trajectory, OccupancyGridOptions)`：`Unknown=0 / Free=1 / Occupied=2`；障碍高度带（或 `obstacle_height_filter=false` 全部作障碍）→ occupied；地面带内点 / 轨迹（含 `trajectory_corridor_units`）→ free seed；障碍按 `inflation_radius_units` 做欧氏膨胀；`force_trajectory_free` 在膨胀后恢复轨迹格 free（相机实际经过）；其余 unknown。
- `OccupancyGrid{cols,rows,cells(row-major),origin,u_axis,v_axis,up_axis,cell_units,metric,cell_m,scale_m_per_unit,worldToCell,cellCenter,heightOf,...}`；`cell(i,j)` 中心 `origin+(i+.5)cell_units*u+(j+.5)cell_units*v`。
- `planAStar(grid,start_world,goal_world,AStarOptions)`：8 邻域；直走 1、对角 √2；octile 启发；`allow_diagonal`、`allow_unknown`（默认 false；true 时未知按 `unknown_cost_multiplier>=1` 计费）、`allow_corner_cutting`（默认 false：对角必须两侧正交格均可通行）、`heuristic_weight>=1`、`max_expansions`、`smooth_path`（视线 LOS 捷径）。
- 结果 `AStarResult{reached,status,message,start_cell,goal_cell,cells,world_points,path_length_cells,path_length_units,path_length_m,path_cost,expanded,metric,smoothed_world_points,smoothed_length_units,smoothed_length_m}`；状态含 `ok / start_out_of_bounds / goal_out_of_bounds / start_blocked / goal_blocked / unreachable / expansion_limit / empty_grid`。
- 注意：`world_points` 为格中心（含起终点所在格中心）；`path_length_cells` 为几何步长（对角 √2）；`path_length_m` 仅在 `grid.metric` 时非零；平滑仅用可通行格 LOS，不保证全局最优但长度 ≤ 原路径。

## 4. 实测结果摘要（详见 `REPORT.md`）

- **测试**：`tests/test_spatial_map.cpp` **101 checks PASS / 0 FAIL**；ASan+UBSan+LSan 同样 101 PASS；CMake/CTest 1/1；`scripts/validate_outputs.py` **118/118 PASS**。
- **ikd benchmark**（host WSL2 g++9.4 -O2，单线程，k=20，300 均匀查询，树结果与暴力逐点一致，mismatches=0）：

| N | insert ns/pt | tree kNN20 mean / P95 ms | brute mean / P95 ms | speedup | tree MB / vec MB |
|---:|---:|---:|---:|---:|---:|
| 5,000 | 298 | 0.00461 / 0.00628 | 0.03026 / 0.04450 | 6.57× | 0.65 / 0.11 |
| 20,000 | 322 | 0.00599 / 0.00838 | 0.14118 / 0.18287 | 23.57× | 2.59 / 0.46 |
| 50,000 | 373 | 0.00766 / 0.01051 | 0.34844 / 0.47466 | 45.46× | 6.48 / 1.14 |
| 100,000 | 476 | 0.01163 / 0.01658 | 0.81431 / 1.07036 | 70.04× | 12.97 / 2.29 |

  当前 `benchmark.json` 为本次运行；重复运行 insert/kNN 有约 ±10–20% 波动（3 次运行观测：insert 298–364 ns/pt@5k、476–485@100k；speedup 6.6–6.8×@5k、55–70×@100k）。radius r=2.5（120 查询）同样 0 mismatch，本次 speedup 3.18×–6.77×；体素增量 20 帧×2000 点、voxel=0.25 → 40,000 输入、4,809 插入、35,191 去重、2.95 ms；详见 `benchmark.json` / `build/benchmark.log`。
- **合成房间**：6/6 平面（RMS 0.012–0.0145 m）、3/3 3D 线（RMS 0.0068–0.0082 m，inliers 40/36/32）、residual 130；H=1.5m → ground 平面 #0、`scale=1.0009 m/unit`、cell 0.25m；0.5× 缩放 → scale≈2.0；known cell → 2.0 m/unit。
- **真实 v2.1 map**：6 平面（inliers 151/101/68/43/43/37；RMS 0.091–0.109；共 443/600；residual 157）；**0 条线**；默认 anchor `available=false`、`mode=relative_unscaled_projection`；相对网格 116×161（free 94/occupied 377/unknown 18205），A* 在投影最远两轨迹点 (8,99) 间 reached：10 格、3.078 VO units、expanded 16、smoothed 3.010 units、`metric=false, path_length_m=0`。
- **真实 map 手动假设**（`out/manual_hypothesis/`）：给 `up=(0,-1,0), H=1.0m` → ground plane #1、`|n·up|=0.9654`、`H_units=2.147`、`scale=0.4657 m/unit`、cell 0.25m、grid 96×82；**仅是调用方手动假设**（该平面相对 up 倾斜约 15°，且轨迹并不验证这个假设），不是自动重力/米制结果。
- **合成导航**：8×6m 房间 + x=0 半隔墙（gap y>0.8m）+ 两箱体；0.25m 格 + 0.30m 膨胀 → free 416/occupied 583/unknown 9；A* **reached，28 cells，8.096m，expanded 109，smoothed 7.904m**，路径仅从 gap 穿过；全封堵→unreachable，起/终点障碍、越界、禁角穿、`allow_unknown` 成本（5.0）、start==goal 均有测试。

## 5. 可视化

`out/` 下同时有 SVG（`scripts/visualize.py` 纯标准库生成，可复现）与 PNG（Windows Edge headless 由 SVG 渲染，仅交付物）：

- `synthetic_room_3d.{svg,png}` — 房间点云 + 6 平面凸包/内点 + 3 条 3D 线 + 相机。
- `synthetic_nav_grid_path.{svg,png}` — 0.25m 网格（free/occ/unknown）、0.30m 膨胀、raw/smoothed A* 路径、起终点。
- `real_map_3d.{svg,png}` — 真实 600 点、6 个 RANSAC 平面支撑、轨迹、语义点、0 线说明。
- `real_map_grid_path.{svg,png}` — **相对投影演示**网格（明示非重力/非米制）与 A* 路径。

## 6. JSON Schema 与校验

- `schemas/`：`geometry`, `anchor`, `occupancy_grid`, `path`, `benchmark`, `ikd_map_stats`, `scene` 的 Draft-07 schema + `index.json`（文件名→schema）。
- `python3 scripts/validate_outputs.py`：无第三方依赖的 schema 子集校验 + 跨字段不变量（118 项，见 `build/validation.log`）；会验证真实默认 anchor 失败、`path_length_m=0`、合成 anchor 成功、benchmark mismatches=0 等。

## 7. Android 集成

见 `API_ANDROID.md` 与 `android/README_ANDROID_INTEGRATION.md`。两种方式：
1. **直接使用预编译 JNI 库**：`android/prebuilt/<abi>/libspatial_map.so` + `android/SpatialMapBridge.java`（package `com.xunjing.slam`）。NEEDED：`libc++_shared.so, libm.so, libdl.so, libc.so`。
2. **源码集成**：把 `include/` `src/` `tools/{mini_json,json_io}.hpp` `android/spatial_map_jni.cpp` 加到 app CMake，include `android/CMakeLists.spatial.txt`。

JNI 方法：`nativeVersion()`、`nativeSyntheticRoomJson()`、`nativeSyntheticNavJson()`、`nativeAnalyzeWorld(xyz, trajectory, gravityUp, cameraForward, fallbackUp, fallbackForward, params, flags, startWorld, goalWorld)`；另有 Java 便捷方法 `analyzeRelative()`、`analyzeWithManualUp()`。返回 JSON 是 `xunjing.spatial.jni_result.v1`（`geometry/anchor/grid/path` 子对象）；在后台线程调用（可能几十 KB，不要 UI 线程）。

**未做**：我们未在你的 App/AVD 上实际运行 JNI（由 android-build 做）；未在 Android 上测耗时。host 数据不是 Android 性能承诺。

## 8. 主要限制

- 真实 map 的稀疏/噪声与无重力/无尺度导致：平面仅部分支撑、0 直线、默认 anchor 不可用；相对网格/A* 只是演示，不能当导航真值。
- RANSAC 不是全局最优/语义分割；不含法向连续性/曼哈顿约束；平面顺序按支持点贪心。
- 占据栅格是点云启发式（没有射线自由空间、概率 log-odds、动态障碍、地面坡度/台阶）；A* 为静态 2D 栅格，无动力学/膨胀安全半径模型（除显式 inflation）。
- 尺度锚定依赖外部 up/H_m/L_m 的准确性；单目 VO 漂移、倾斜地面、相机高度误差都会直接影响 `scale`；`confidence` 仅启发式。
- 未做 Android 实测（仅 NDK 编译 + 符号/ELF 检查）；未做真机或大量真实场景泛化评估。
- 场景生成与随机测试固定 seed；benchmark timing 有运行间波动（同机对比可信，绝对值仅 host 参考）。

## 9. 复现 & 证据

```bash
bash scripts/run_all.sh 2>&1 | tee build/run_all.log   # 全流程；重跑日志用 *_rerun.log 避免覆盖官方日志
python3 scripts/validate_outputs.py
```

关键证据：`build/spatial_tests.log`、`build/benchmark.log`、`build/validation.log`、`build/demo_*.log`、`benchmark.json`、`out/*.json`、`out/*.{svg,png}`、`REPORT.md`。

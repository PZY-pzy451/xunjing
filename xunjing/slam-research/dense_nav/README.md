# dense_nav — 稠密地图驱动的 2D 占用 / ESDF / Clearance-aware A*（Stage C · task-34）

真实 v4 dense mesh（`dense_recon/out/dense.xmesh`：42,025 V / 70,735 T，EuRoC MH01，VO relative units，非米/非重力）→ 2D 占用/自由/未知 + 精确 ESDF（EDT）+ 机器人半径膨胀 + clearance-aware A*，并与 v3 式点云/栅格启发式 A*（unknown 允许 1.5×、无 clearance）对照；附 2D 图、指标、Android 可消费格式与接入建议。

- **完整报告**：[REPORT.md](REPORT.md)
- **Android 接入**：[out/android/README_ANDROID.md](out/android/README_ANDROID.md)
- **指标**：[metrics.json](metrics.json) / [metrics.csv](metrics.csv)
- **主图**：[out/occupancy_esdf.png](out/occupancy_esdf.png)（真实 mesh 占用+ESDF+路径）、[out/synthetic_validation.png](out/synthetic_validation.png)（合成对照）
- **脚本**：[scripts/run_dense_nav.py](scripts/run_dense_nav.py)（单文件，numpy+Pillow，~3 s）；日志 `logs/run_dense_nav.log`

## ⚡ C3 更新（task-41，2026-12-28）：近场 ray-carving + 重力/米制锚定 + 安全 ESDF

> **先看**：[REPORT_NEARFIELD.md](REPORT_NEARFIELD.md)（新）、`metrics_nearfield.json/csv`、`out_nearfield/`、`out_nearfield/android/README_ANDROID_V6.md`。旧 v1（`REPORT.md`/`metrics.json`/`out/`）保持不动；两套**不可混比**。
> - **重力/米制锚定（EuRoC GT 仅作锚定）**：up_gravity_vo=(-0.0317,-0.9492,-0.3130)（旧相机先验偏 **20.63°**）；ground RANSAC inlier 5.95→**40.35 units²**；相机高度 **0.647–1.130 m** ↔ GT **0.649–1.125 m**；**1 VO unit = 0.15971 m**（GT Sim3，位置 RMS 1.01 cm）；cell 0.5 unit = **0.07985 m**。
> - **近场 ray-carving（57 关键帧深度+VO 位姿，553,901 条射线，竖直法向门控+命中≥8/cell）**：相机 cells free **0/57 → 57/57**；free **1,945 (23.25%)** / occupied **3,278 (39.18%)** / unknown **3,143 (37.57%)**（8,366 cells，94×89）；最大 free 连通块 1,313 cells（BEFORE mesh+重力：free 680 / occ 1021 / unknown 6665，相机 0/57 free）。
> - **但从真实相机起点严格 ESDF 仍不可达（如实）**：相机悬在木托盘/金属格栅上方（keyframe_007）；相机 cell clearance **0.113 m < r=0.30 m** → ESDF `start_not_passable`；r≥0.12 m 均不可起步，r≤0.11 m 可起步但仅 18-cell 口袋（A* unreachable）；最近严格可通行 cell 距相机 **1.42 m**。v3 allow_unknown 从相机→S0 可“到”（2.9386 m，min clearance 0.0799 m，**1 unknown**，237 展开）→ 仅不安全对比。
> - **真实安全子区演示（ray-carved 图）**：最大严格可通行块 **414 cells / 2.64 m²**；ESDF S0[35,22]→G0[93,64]：**6.2547 m / 64 cells / min clearance 0.3388 m ≥ 0.30 m / unknown=0 / 324 展开**；v3 同起终点 6.0208 m / clearance 0.1786 m / 164 展开。第二块 211 cells：ESDF **2.0214 m / clearance 0.3194 m / 0 unknown**；v3 1.9279 m / 0.1597 m / 1 unknown。安全起点 S0 距相机 **1.615 m**（**不是相机起点**）。
> - **Android v6 产物**：`out_nearfield/android/` 3 个 `SpatialGridView` 兼容 scene（`nearfield_scene_safe_subarea.json` 安全演示 / `nearfield_scene_camera_start_refused.json` 相机起点如实拒绝 / `nearfield_scene_camera_v3_unsafe.json` 不安全对比）+ `nearfield_esdf.json` + `.bin` + PNG + `README_ANDROID_V6.md`；**未真机验证**。
> - 参数：半径 0.06–0.50 m 扫描；T=1…20 扫描；见报告 §4。**未做**：Isaac/DA V2 GT 深度对照、TSDF 3D、on-device 实测。

## 真实结论（v1，camera-prior up、mesh-only；先说重要的，避免误读）

- **真实 v4 dense mesh 不能支持从相机当前位置的 2D 安全导航**：mesh 是 10–50 units 外的碎片壳；最近顶点距相机质心 **9.8 units**；相机 z∈[-0.29,0.49]，mesh z∈[6.76,38.15]；mesh-only 栅格（94×81，cell 0.5）free **47** / occupied **396** / unknown **7,171**；**相机 57 个投影 cell 全部 unknown（0/57 free）**；相机轨迹自由块（9 cells，仅来自显式轨迹先验）与 mesh 地面块（最大 33 cells / 严格可通行 27 cells）不连通。
- **严格 ESDF 规划器如实拒绝**：R2（相机→floor patch 质心，goal cell state=unknown）与 R3（相机→wall 质心投影，state=unknown）均 `goal_not_passable`；没有伪造可达。
- **v3 式 allow_unknown A*** 能“到” R2/R3，但路径 **93.1% / 97.4% 的 cell 是 unknown**（穿未观测区），R3 路径 min clearance 仅 **0.5 units（1 cell）**、展开 3,398；这是旧启发式的乐观路径，**不是安全可达**。
- **真实 mesh-only 已观测地面块内可达**（R4，27-cell 严格可通行块）：ESDF 10 cells / **5.5355 units** / 20 展开 / min clearance **1.5 units** / 0 unknown；v3 同起终点 9 cells / 5.2426 units / 18 展开 / min clearance 1.5 / 0 unknown；平滑后均 5.0 units（ESDF 原始长 +5.6%，用略长路径换取内部更高间距）。
- **R1（显式轨迹走廊先验，9 cells）**：相机起点→远端相机位姿，ESDF 与 v3 均 3 cells / 1.2071 units / 4 展开 / clearance 15.91 / 0 unknown（相机地面投影端到端范围小，仅 2 cells，区分度有限）。
- **合成对照（SYNTHETIC，仅机制验证）**：S1 半径 0.5u（2 cells）窄缝不可通行 → ESDF 绕宽缝：raw **15.3211** / 展开 **623** / min clearance **1.0**；v3 走窄缝：**13.25** / **54** / **0.5**（ESDF 以 +15.6% 长度、11.5× 展开换 2× 间距）。S3（r=0.25u、clearance 权重 10）也绕宽缝（15.32 vs 13.25）；S2（w=2、r=0.25u）与 v3 同路径（展开 147 vs 54），说明权重需配置。
- **参数鲁棒性**：cell 0.5/0.25 × min_ground_support 1/2/4 六组；free 36–191、occ 396–1,191、unknown 7,171–28,808；严格可通行（r=1.0u）19–70 cells、最大连通块 19–54；**所有组合相机 cell free 均为 0**。
- **v3 历史 sparse-map 参考**（不同地图/帧）：3.078 units / 10 cells / 16 展开；不可与 dense 结果当同一输入比较。
- **边界状态**：起点/终点障碍 → `start_not_passable`/`goal_not_passable`；全封堵 → `unreachable`；无 ESDF → `esdf_unavailable_fallback_required`；越界 → `out_of_bounds`。EDT 自检 vs brute force：max abs err **0.0**。
- 单位均为 **VO relative units（非米、非重力；`metric=false`, `gravity_aligned=false`）**；up=57 相机 `-R[:,1]` 均值（≈(0,-0.02,-1,0.04)），ground offset=RANSAC d=-2.674（相机高度 0.87–3.83 units）。均为启发式，不是地面真值。

## 目录

```
dense_nav/
├─ REPORT.md / README.md / metrics.json / metrics.csv
├─ scripts/run_dense_nav.py        # 全流程：读 xmesh → up/ground → 栅格 → EDT → A* → 图/JSON/Android
├─ out/
│  ├─ dense_nav_grid.json          # 完整栅格+ESDF+路径+诊断
│  ├─ paths_real.json / paths_synthetic.json
│  ├─ occupancy_esdf.png / navigation_real.png / synthetic_validation.png
│  └─ android/
│     ├─ dense_nav_spatial_scene.json          # ★ SpatialGridView.setData(scene,scene) 直接可用（R4 ESDF 真实地面块）
│     ├─ dense_nav_spatial_scene_r1_trajprior.json
│     ├─ dense_nav_spatial_scene_r2_v3_unknown_unsafe.json
│     ├─ dense_nav_spatial_grid.json / dense_nav_spatial_path.json   # v3 schema 原始产物
│     ├─ dense_nav_esdf.json                   # 完整 ESDF/occupancy/passable/元数据（权威）
│     ├─ dense_nav_{occupancy,occupancy_traj,passable,inflated}_u8.bin
│     ├─ dense_nav_esdf_{cells,units}_f32.bin
│     ├─ dense_nav_{occupancy,esdf,overlay}.png
│     └─ README_ANDROID.md
└─ logs/run_dense_nav.log
```

## 复现

```powershell
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py xunjing\slam-research\dense_nav\scripts\run_dense_nav.py
```
输入只读：`../dense_recon/out/dense.xmesh`、`../dense_recon/work/scene.txt`、`../spatial_map/out/real_map_{grid,path}.json`。输出覆盖 `out/`、`out/android/`（保留 `README_ANDROID.md` 手工文件）、`metrics.json/csv`。运行约 3 s。

## Android 最小接入（详见 out/android/README_ANDROID.md）

- `SpatialGridView.setData(spatial,map)` 契约（已核对源码）：`spatial.navigation.grid.{cols,rows,occupancy,origin_world,u,v,cell_units,relative_fallback}`、`navigation.start_cell`、`navigation.current_path.{reached,goal_cell,path_cells}`、`map.trajectory[].twc`。
- `out/android/dense_nav_spatial_scene.json` 已按此生成 → 在 `DenseNavActivity`（或复用 `SpatialMapActivity`）里 `spatialGridView.setData(scene, scene)` 即可显示；入口可加在 `Dense3DViewActivity` 工具栏 / `DenseMapActivity` dense 卡片。
- 建议 v4.2：只读 scene + 状态条（真实 mesh 相机起点不可用；R4 地面块演示；不可达不画 v3 穿 unknown 路径；如展示 v3 标红“不安全对比”）；v5：on-device 移植 `edt_2d`+`astar`（~150 行）与参数/回退。
- 未改 Android 源码、未真机验证（android-build 执行）；坐标映射/非米制/字段细节均见 README_ANDROID。

## 已知限制（摘要，详见 REPORT §8）

非米制/无重力；up/ground 为启发式；真实 mesh 远场碎片、孔洞多处 unknown（不猜 free）；2D 高度带投影非 3D ESDF、无动力学/控制；未做 ray-carving/局部重建；R1 含显式轨迹先验；合成实验非真实可达声明；单次运行、ms 级耗时仅量级参考；Android 未实机验证。

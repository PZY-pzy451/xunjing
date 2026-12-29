# 寻径空间地图引擎（spatial_map）实测报告 — task-22

**日期：** 2026-12-28　**范围：** Android v3.0 的离线/按需空间感知地图与规划模块；不包含完整 SLAM/VIO、Android UI 或真机性能结论。
**结论：** host 端 C++17 引擎与测试、真实 v2.1 map 与合成场景实验、JSON schema/校验、可视化、NDK arm64+x86_64 JNI 库均已产出；测试 **101 PASS / 0 FAIL**（ASan/UBSan 同 101/101），输出校验 **118 PASS / 0 FAIL**，CMake/CTest 1/1。真实 map 的几何与尺度结论是**有限的/需要诚实标注的**（见 §3/§4）。

---

## 1. 环境与输入

| 项 | 值 |
|---|---|
| host | WSL2 `Codex-Calib-Noetic-20261109`，Linux 6.18 x86_64，2 vCPU，~1.9 GB RAM |
| 编译器 | g++ (Ubuntu 9.4.0-1ubuntu1~20.04.2) 9.4.0，`-std=c++17 -O2 -Wall -Wextra -Wpedantic` |
| Eigen | 3.3.7（`/usr/include/eigen3`） |
| CMake | 3.16.3 |
| 真实输入 | `D:\视觉仓储\xunjing\android\artifacts\v2.1.0-api29-validation\device-run\mono_maps\map_20261228_081518\map.json` |
| 真实 map 元数据 | `schema=xunjing.mono_map.v1`，`source=offline_replay_euroc_mh01`，`scale.unit=relative_unit`，`is_metric=false`，`imu_used=false`；113 位姿、13 keyframes、600 map_points、15 semantic_points、1 object（person）；app `2.1.1-x86_64-bench`，API29 x86_64 AVD 产出 |
| 合成场景 | `synthetic_scenes.hpp`：room（1992 点：floor/ceiling/4 walls + 3 rails + 24 outliers，σ=0.012m）；nav（5051 点：8×6m 地板点阵 + 周界墙 + x=0 半隔墙 y≤0.78 + 2 箱体） |
| Android 交叉编译 | NDK r26.2.11394342 clang 17.0.2，`--target=aarch64-linux-android29` / `x86_64-linux-android29` |

**输入边界：** 真实 map 是 EuRoC MH01 离线回放经自研单目 VO 生成的**纯单目、相对尺度、无 IMU/重力**地图，不是仓库实拍，也不是米制 GT。下面所有真实 map 的长度数字都是 **VO 相对单位**，除非明确标为手动假设并给出 `scale`。

---

## 2. A：增量 ikd 地图与 benchmark

### 2.1 数据结构与策略

- `include/xunjing/spatial/ikd_tree.hpp` 在 Day-1 自研 ikd-Tree 基础上扩展（`xunjing::spatial` 命名空间，去掉对 stereo-inertial core 的依赖）：
  - `insert`、`eraseById`、`erase(point)`、`eraseBox`、`rebuild`、`kNearest`、新增 `radiusSearch` / `boxSearch`、`lastQueryStats{visited,pruned,returned}`、`nodeMemoryBytes()`/`memoryBytes()`、`validate()`。
  - alpha=0.75 平衡重建；deleted ratio=0.30；`height`/`rebuilds` 等 stats；节点 **136 B**（3×Vec3 + 3 指针 + id + axis + size + invalid + bool + padding）。
- `IncrementalSpatialMap`（`spatial_map.hpp`）：
  - `addPoints(vector<Vec3>)`：按 `floor(p/voxel_size)` 体素去重（`voxel_size<=0` 关闭）；依次返回 `input/inserted/duplicate_voxels/active_after/elapsed_ms`；非有限输入整批原子拒绝；`eraseById` 释放体素，之后同体素可重新插入。
  - `eraseExact / eraseBox / eraseNear` 均通过 tree 查询得到 id 后走 lazy erase；`rebuild()` 丢 tombstone 并保持体素映射一致；`validate()` 同时校验 tree 与两个 voxel map。

### 2.2 Benchmark 方法

`tools/bench_ikd.cpp`：均匀随机点 `[-25,25]^3`，每个 N 独立 seed；插入以 1000 点 batch 调 `addPoints`（`voxel_size=0`，含有限性校验 + tree insert）；查询为 300 个同一组均匀随机查询，k=20；brute = `vector<Vec3>` 精确扫描 + `nth_element` + 排序（与 tree 使用同一组点、查询顺序）。每查询 `steady_clock` 计时，统计 mean/P50/P95；**同时逐查询比较 tree 与 brute 的 `(id,dist2)` 序列**，mismatch 必须为 0。radius 基准 r=2.5、120 查询；另测 20 帧×2000 点、voxel=0.25 的增量去重。

### 2.3 结果（`benchmark.json`，`build/benchmark.log`）

| N | insert ms (ns/pt) | height | rebuilds | tree MB (136B/node) | vector MB | kNN20 tree mean / P50 / P95 ms | brute mean / P50 / P95 ms | speedup mean / P95 | mismatches |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 5,000 | 1.49 ms (297.6) | 17 | 673 | 0.65 | 0.11 | 0.00461 / 0.00436 / 0.00628 | 0.03026 / 0.03050 / 0.04450 | 6.57× / 7.08× | 0 |
| 20,000 | 6.44 ms (322.0) | 20 | 2643 | 2.59 | 0.46 | 0.00599 / 0.00573 / 0.00838 | 0.14118 / 0.14136 / 0.18287 | 23.57× / 21.83× | 0 |
| 50,000 | 18.65 ms (373.0) | 22 | 6579 | 6.48 | 1.14 | 0.00766 / 0.00741 / 0.01051 | 0.34844 / 0.35672 / 0.47466 | 45.46× / 45.15× | 0 |
| 100,000 | 47.61 ms (476.1) | 23 | 13178 | 12.97 | 2.29 | 0.01163 / 0.01110 / 0.01658 | 0.81431 / 0.82573 / 1.07036 | 70.04× / 64.55× | 0 |

- 观测：速度随 N 增长近似次线性（20→100k kNN mean 0.0060→0.0116 ms），brute 线性 0.141→0.814 ms；本次 speedup 从 6.6× 到 70×。每次查询平均访问 82–96 个节点（visited），即剪枝把 5k–100k 全扫降到了约百节点级。当前表来自 `benchmark.json` 的本次运行；3 次重复运行观测 insert/kNN 有约 ±10–20% 波动（insert 297–364 ns/pt@5k、476–485@100k；speedup 6.57–6.76×@5k、55.3–70.0×@100k），算法趋势稳定。
- N=100k 时树内存 12.97 MB vs 点向量 2.29 MB（约 5.7×），插入 476 ns/pt。取舍：kd-tree 用内存换查询速度，并在随机插入时伴随大量 alpha 重建（100k 时 13,178 次；重建成本已计入 insert 时间）。
- **voxel 增量**：20 帧 × 2000 点，voxel 0.25 → 输入 40,000，插入 4,809，重复体素 35,191（去重率 88.0%），总 2.95 ms（0.147 ms/帧、73.7 ns/输入点），`validate=1`，active==inserted==4809。
- radius r=2.5：tree mean 0.00115/0.00263/0.00538/0.01358 ms，brute 0.00364/0.01463/0.03643/0.07537 ms，本次 speedup 3.18×/5.56×/6.77×/5.55×（重复运行 3.2–6.8×），mismatch=0；平均返回 2.46/10.0/23.9/49.7 点。
- 统计口径：tree MB 仅节点（不含 active id hash map、voxel map、查询输出向量）；vector MB=24B×N。benchmark 在 host WSL2 单线程测得，**不是 Android 数字**；同机同进程对比可信，绝对时间随负载有波动（多次运行 insert/kNN 约 ±10–20%）。

**已知限制：** 默认 alpha=0.75 在随机插入下重建次数多（可调大 alpha 减少重建但树更高）；`eraseBox` 经 `boxSearch` 得到 ids 后逐个 lazy erase；无并发锁/无体素降采样均值更新（体素只保留首次代表点）；点类型固定 `Eigen::Vector3d`。

---

## 3. B：多平面 + 3D 直线 RANSAC

### 3.1 算法

- 多平面：顺序 RANSAC，每轮随机采样 3 点（拒绝近共线三角形），按 `|n·p+d|<=threshold` 计内点；对最优假设用 PCA 最小二乘 + 重新收集内点精修 2 轮；接受后从剩余集移除内点；最多 `max_planes` 个。法向确定性定向（有 up→朝 up；无 up→首非零分量为正）。
- 3D 线：两点假设（拒绝采样距离 < min_sample_distance 或投影长度 < min_length），按到无限直线垂直距离计内点；PCA 最大特征向量精修；输出端点=投影 t_min/t_max。
- 固定 seed 可复现。

### 3.2 合成房间（`out/synthetic_room_geometry.json`）

配置：`distance_threshold=0.05 m, max_planes=6, min_inliers=80, max_iterations=1400, seed=0x5A17C0DE, has_up=true, up=(0,0,1)`；随后 line RANSAC on residual：`th=0.05, max_lines=5, min_inliers=14, min_length=0.8, iterations=3000`。

| 平面 | 真值 | 内点 | RMS(m) | 法向 | d | 方向标签 |
|---:|---|---:|---:|---|---:|---|
| 0 | floor z=0 | 537 | 0.0127 | (-0.00007,0.00019,1.00000) | -0.0012 | horizontal |
| 1 | ceiling z=2.8 | 318 | 0.0138 | (-0.00050,0.00065,0.99999) | -2.7987 | horizontal |
| 2 | wall y=-3 | 264 | 0.0145 | (-0.00018,-1.00000,0.00077) | -2.9989 | vertical |
| 3 | wall y=+3 | 260 | 0.0122 | (-0.00030,1.00000,0.00002) | -3.0001 | vertical |
| 4 | wall x=+4 | 243 | 0.0125 | (1.00000,-0.00026,0.00158) | -4.0015 | vertical |
| 5 | wall x=-4 | 240 | 0.0123 | (-1.00000,-0.00032,0.00091) | -4.0023 | vertical |

- **6/6** 真值平面匹配（法向平行、质心到真平面 <0.06 m、内点≥150）；全部 RMS<0.015 m；内点合计 1862 + residual 130 = 1992。
- residual 130 含 24 异常值 + 106 条线点（108 线点中 2 个被平面阈值吸收）+ 少量其他；无大量平面点残留。
- **3/3** 真值线匹配（方向、端点距离<0.08m、长度、内点≥20）：
  - rail_x: inliers=40, length 4.391 m, RMS 0.0082；
  - rail_y: inliers=36, length 3.584 m, RMS 0.0078；
  - post_z: inliers=32, length 2.299 m, RMS 0.0068。
- 结论：合成场景验证了平面/线数学与鲁棒性（σ=0.012m 噪声 + 24 外点）。注意 3 条线是**自由立于室内、不在六平面上**的杆件；真实房间的墙-地交线可能需要另加边缘/平面交线方法（未实现，见限制）。

### 3.3 真实 v2.1 map（`out/real_map_geometry.json`）

配置：`threshold=0.20 VO units, max_planes=6, min_inliers=30, max_iterations=1600, refine=2, has_up=false`；line RANSAC on residual：`th=0.10, max_lines=6, min_inliers=12, min_length=0.5, max_iterations=3000`。

| id | 内点 | 占比 | RMS | 法向 (未朝向) | d |
|---:|---:|---:|---:|---|---:|
| 0 | 151 | 25.17% | 0.1021 | (0.0198,-0.8915,-0.4526) | 3.0658 |
| 1 | 101 | 16.83% | 0.1019 | (0.0386,0.9654,0.2578) | -2.7229 |
| 2 | 68 | 11.33% | 0.1055 | (0.1969,-0.9094,-0.3664) | 2.6536 |
| 3 | 43 | 7.17% | 0.0960 | (0.0417,-0.9509,-0.3067) | 4.9864 |
| 4 | 43 | 7.17% | 0.1088 | (0.1805,-0.8424,-0.5077) | 4.5859 |
| 5 | 37 | 6.17% | 0.0906 | (0.2265,-0.8217,-0.5230) | 7.3374 |

- 6 平面共 443/600 内点（73.8%），residual 157（26.2%）；**0 条稳健 3D 直线**（在 th=0.10/0.15/0.25、min_inliers=10/12 的探测试验中也均为 0）。没有强行制造线。
- 观察：平面 RMS≈0.09–0.11（接近阈值 0.20 的一半），与 600 点稀疏/不均匀、单目 VO 深度噪声大一致；前两个平面合计 252 点（42%），其余是较小的局部支撑。无重力时全部 `orientation="unknown"`。这些平面**不能**直接当作建筑学墙面/地面真值；它们只是 RANSAC 最大支持平面。
- 诚实结论：真实 map 的几何是“**可提取若干弱到中等支持平面、几乎没有 3D 线、残差大**”的稀疏结构。若要更可信的墙/地/线，需要更密的点云（多关键帧累积/三角化深度/LiDAR）或语义/法向先验。

---

## 4. C：重力 / 地面 / 网格尺度锚定

### 4.1 方法（`anchor.hpp/.cpp`）

1. `up`：`has_gravity=true` 时用传入 `gravity_up` 归一化（来源可以是 IMU 重力 + 相机-IMU 旋转，或用户手动）；否则仅相对 fallback（`fallback_up`）且 `gravity_aligned=false`。
2. 地面候选：对每个已检测平面，要求 `|n·up| >= min_normal_up_dot`（默认 0.90），把法向朝向使其 `n_up·up>0`，重新把 d 对准内点质心；用 `h_units=n_up·cam+d_up` 要求相机在平面正向（>0，排除 ceiling）；取 `inlier_count*|n·up|` 最大者为 ground。可 `manual_ground_plane` 强制候选（标记 `manual_ground`，不要求水平）。
3. `ground_anchor_point = cam - h_units*n_up`（相机到地面的垂足）；`grid_origin` = 在 `up` 水平面内、按点集投影范围外扩 margin cell 对齐的网格角点；基 `u` = 相机前向（或 fallback_forward）在水平面内投影归一化，`v = up × u`；`u×v=up`。
4. 尺度：优先 `scale = camera_height_m / h_units`（需 ground+相机位置+H>0）；否则 `scale = known_cell_m / observed_cell_units`；都没有→`scale_available=false, metric=false, cell_m=0`，`cell_units=desired_cell_units_unscaled`。
5. `available = ground_available && scale_available && frame_usable`；`confidence` 为启发式：`0.55*aln + 0.30*min(1,inlier_ratio/0.25) + 0.15*exp(-rms/(0.5*cell_units))`，manual×0.7、非重力×0.6，限制 [0,1]；**不是校准概率**。
6. 几何注意：网格水平基由 `up` 定义；当 ground 法向与 up 不平行（例如手动假设的倾斜平面）时，`grid_origin` 的角点与 `ground_anchor_point` 会在 up 水平面内平移，**不一定落在地面平面上**；anchor 的 `ground_anchor_point` 在 ground 平面上。

### 4.2 合成验证（`out/synthetic_room_anchor.json`、`out/synthetic_nav_anchor.json`；测试 `test_anchor`）

- room（米制，H=1.5m，gravity z-up）：ground=plane#0（floor），`|n·up|=0.99999998`，`H_units=1.49864`，**`scale=1.00091 m/unit`**，`cell_m=0.25` → `cell_units=0.24977`，grid 36×41，confidence 0.986。
- room 缩放 0.5×（同 H_m=1.5m）：ground 仍为 floor，`H_units≈0.75`，**scale≈2.0 m/unit**（测试断言 2.0±0.05，实测约 2.0），cell_units≈0.125。
- 已知网格：`L_m=0.5m / observed=0.25 units` → **scale=2.0 m/unit**，`desired_cell_m=0.25` → `cell_units=0.125`，mode `gravity_known_cell`。
- 无 H/L：ground_available=true，但 `scale_available=false, metric=false, available=false`，mode `gravity_ground_no_scale`，cell_units=unscaled；reason 明确要求 H_m/L_m。
- 无重力：`available=false, ground_available=false, scale_available=false, gravity_aligned=false`，mode `relative_unscaled_projection`，confidence=0，reason 明示 “no gravity”。
- 只有一堵竖墙：无水平地面候选 → ground_available=false，frame 仍相对可用。
- `manual_ground_plane`：强制 floor → `manual_ground=true`，仍可用 H 得到 metric，mode `manual_ground_metric`。
- nav 合成：已知 floor，H=1.5m → `scale=1.0`，`cell_units=0.25`，grid 36×28，confidence 0.995。

### 4.3 真实 map：默认不可用；手动假设仅作示例（`out/real_map_anchor.json`, `out/manual_hypothesis/`）

- **默认（无重力）**：`available=false, ground_available=false, scale_available=false, metric=false, gravity_aligned=false, frame_usable=true`，`mode=relative_unscaled_projection`，`gravity_source=fallback_projection`；reason 明确说明纯单目无重力 + 无 ground + 无 H_m/L_m；`cell_m=0`、`scale=0`、`cell_units=0.25`（仅相对演示）。这是**故意**的结果，不是失败 bug。
- **手动假设**（我们只作为 API 能力/人工候选示例，写入 `out/manual_hypothesis/`，CLI 显式 `--up 0 -1 0 --camera-height-m 1.0`，note 标注 CALLER-SUPPLIED）：筛选出 plane#1 作为 ground：`|n·up|=0.9654`（相对 up 倾斜约 15°），`H_units=2.1473`，`scale=0.46570 m/unit`，`cell_m=0.25` → `cell_units=0.5368`，grid 96×82，confidence 0.836。
  - **不可当作真实重力/米制结论**：选这个 up=(0,-1,0) 只是按相机光学 y-down 的常见约定做的假设；该平面倾斜 15°，相机高度沿轨迹变化（H_units 随轨迹约 1.7–3.2），都不支持“已恢复真实地面/尺度”。它只证明：给入 up+H 时 API 能选出地面、算 scale、产出网格。若需要真实米制，需要用户实测 H_m/网格 L_m 或真正的 IMU 重力+VIO；当前纯单目 map 不具备。
- 真实 map 若要从平面候选中人工指定 ground，可调用 `manual_ground_plane`（见 `GridAnchorOptions`）；本报告未把任何候选冒充自动地面。

---

## 5. D：2D 占据栅格 + A*

### 5.1 合成导航（`out/synthetic_nav_grid.json`, `out/synthetic_nav_path.json`）

- 场景：8×6m 房间（x∈[-4,4], y∈[-3,3]），周界墙，x=0 从 y=-3 到 +0.78 的半隔墙（gap y>0.8），crate A（x 1.2–2.2, y -2.2–-1.2）、crate B（x -2.8–-2.0, y 1.2–2.0）；5051 点。floor 点阵 3417 点；obstacles 1634 点。
- 网格：0.25m 格，0.30m 膨胀（=1.2 格，实际膨胀 298 格），地面带 0.08m；free 416、occupied 583、unknown 9；36×28；anchor floor、scale=1.0、H=1.5m。
- A*：8 邻域、对角√2、octile 启发、禁止角穿、`allow_unknown=false`、LOS 平滑：**reached=true, status=ok, 28 cells, path_length_cells=32.3848, path_length_m=8.0962m, path_cost=32.3848, expanded=109, smoothed_path_m=7.9039m**；start cell (6,6), goal cell (30,22)。
- 路径验证（tests）：所有格在界内、均 Free、相邻（含对角均合法：两侧正交格可通行）；路径在 x=0 处**只从 y>0.8m 的 gap 穿过**；路径长度大于直线（8.096 > 7.21m），确实绕过隔墙（直线会在 x=0,y=0 处撞墙）；平滑端点保持、长度 7.904≤8.096。
- 对照测试：全列封堵 → `unreachable`（expanded>0, cells 空）；起点/终点被占 → `start_blocked`/`goal_blocked`；越界 → `start_out_of_bounds`/`goal_out_of_bounds`；start==goal → 1 格、expanded=0；`allow_unknown=true` 时 5×1 手工栅格走 2 个 unknown + 1 free，`path_cost=5.0`（2+2+1）、length=3 cells；2×2 对角 corner 测试：默认不可达，`allow_corner_cutting=true` 单步对角（√2）可达，`allow_diagonal=false` 不可达。

### 5.2 真实 map：相对投影网格 + A*（`out/real_map_grid.json`, `out/real_map_path.json`）

- 因为无重力/无尺度，这是**相对演示**：fallback frame `up=(0,0,1)`, `forward=(0,1,0)`（任意投影平面；仅为了不让投影把轨迹主运动压扁；**不是重力**），`cell=0.25 VO units`，`all_obstacles=true`（所有 map/semantic/trajectory 点投影为障碍候选），`corridor=0.6 VO units`，`force_trajectory_free=true`，`allow_unknown=true`（1.5× 成本），smoothing；无膨胀。
- 结果：grid 116×161；free 94、occupied 377、unknown 18205（94 个 trajectory corridor cells 为免费种子）；A* 在投影最远的轨迹点对 (twc[8], twc[99]) 之间：**reached=true, 10 cells, 3.0784 VO units, expanded=16, smoothed=3.0104 VO units, metric=false, path_length_m=0**；start cell (61,130), goal cell (52,122)。
- **这是明确的相对演示**：94 free cells 主要来自 0.6 单位宽的轨迹走廊；网格绝大部分是 unknown；路径只是沿相机轨迹被标 free 的走廊内的连接。它不证明真实可通行性、不证明重力对齐，也没有米制含义；**不能**用于导航安全/距离结论。其价值在于验证：真实点云/轨迹可以完整走通 `computeGridAnchor → buildOccupancyGrid → planAStar → JSON` 链路，且所有 non-metric 标志保持诚实。
- 如果为用户提供真实尺度，需要可用的 up + 地面 + H_m/L_m（或 IMU/VIO 尺度）；届时用同样的 API，`metric=true` 且 `path_length_m` 由 `scale` 计算。

### 5.3 可视化

- 合成房间：`out/synthetic_room_3d.png` / `.svg`；合成导航：`out/synthetic_nav_grid_path.png` / `.svg`；真实地图：`out/real_map_3d.png` / `.svg`、`out/real_map_grid_path.png` / `.svg`。
- 这些图由 `scripts/visualize.py` 从实际 JSON 数据生成；PNG 为 Edge headless 对 SVG 的渲染（仅交付物；WSL 复现脚本产出 SVG）。

---

## 6. 测试 / 校验 / 构建证据

| 项 | 结果 | 证据 |
|---|---|---|
| C++ 测试 | **101 checks PASS / 0 FAIL**（0.10–0.16 s，~5.7 MB RSS） | `tests/test_spatial_map.cpp`, `build/spatial_tests.log` |
| ASan+UBSan+LSan | **101 PASS / 0 FAIL**，无 sanitizer 诊断 | `build/spatial_tests.log` §3 |
| CMake 3.16.3 | 配置/构建成功；CTest 1/1（0.12 s） | `build/cmake_*.log`, `build/spatial_tests.log` §2 |
| 输出 JSON schema+不变量 | **118 PASS / 0 FAIL** | `scripts/validate_outputs.py`, `build/validation.log` |
| 真实/合成产物 | `out/*.json`, `out/*.{svg,png}`, `benchmark.json` | 见 `README.md` |
| NDK JNI | arm64-v8a `libspatial_map.so` 214,272 B；x86_64 233,192 B；4 个 JNI 符号已导出；NEEDED=`libc++_shared.so, libm.so, libdl.so, libc.so` | `android/prebuilt/`, `build/ndk_*_build.log` |

测试覆盖概要：
- A：exact-N kNN/radius/box vs brute（80+40 查询）、visited 剪枝、eraseNear/Exact/Box、rebuild、voxel 去重/释放后重插、原子拒绝、query 统计、内存公式。
- B：合成 6/6 平面 + 3/3 线 + RMS/端点/残差划分/确定性；真实 6 平面、443/600、residual 157、0 线、法向单位、参数有效、orientation unknown；真实 line 一致性（允许 0 条）。
- C：见 §4.2；真实默认 unavailable/无重力/无尺度；真实手动 up 假设成功但标注。
- D：见 §5.1–5.2；覆盖 8 邻域、对角、角穿、unknown 成本、不可达、起终点障碍、越界、平凡路径、平滑、metric/非 metric 长度、路径连续性、gap 穿越。

---

## 7. Android 集成状态（截至本报告）

- 已编出 **arm64-v8a + x86_64** `libspatial_map.so`（NDK r26.2 clang，API29，`-O2 -fPIC -shared -fvisibility=hidden`），导出 `Java_com_xunjing_slam_SpatialMapBridge_nativeVersion / nativeSyntheticRoomJson / nativeSyntheticNavJson / nativeAnalyzeWorld`（`llvm-readelf --dyn-syms` 验证）。
- 已提供 `android/SpatialMapBridge.java`（package `com.xunjing.slam`）：`nativeVersion`, `nativeSyntheticRoomJson`, `nativeSyntheticNavJson`, `nativeAnalyzeWorld`, `analyzeRelative`, `analyzeWithManualUp`, `buildDefaultParams`, `buildDefaultFlags` 及 `P_*`/`F_*` 常量。
- 已提供 `android/CMakeLists.spatial.txt` 源码集成片段；预编译库可直接放 `jniLibs/<abi>/`。注意 `libc++_shared.so` 依赖（现有 app native 使用 `c++_shared`，应已有；android-build 需确认）。
- **我们未在 Android App/AVD 上实际运行 JNI**；JNI 能否在 App 内正常加载/解析需 android-build 集成验证。若 JNI 路线时间不够，android-build 可按 `API_ANDROID.md` 的算法字段/参数用 Java 镜像（我们的 host benchmark 数据可作对照，但不能冒充 Android 性能）。
- 已通过消息向 android-build 发送库路径、Java API、参数与实测数字；最终采用哪种集成由 android-build 决定并负责实测。

---

## 8. 限制与未完成项

1. **真实地图的结构结论弱**：6 个 RANSAC 平面只解释 73.8%，RMS≈0.10（相对单位），0 条线；不能宣称完整/准确的墙-地结构；稀疏点云下 RANSAC 的平面可能是混合局部结构。
2. **真实地图无自动重力/尺度**：默认 anchor 不可用；`manual_hypothesis/` 只是手动假设演示，不是自动 VIO/尺度恢复。
3. **grid 是启发式**，不是射线追踪/log-odds/ESDF/可通行性学习；`all_obstacles` 会把所有投影点当障碍；trajectory 覆盖/force-free 是相机经过的先验；inflation 是 2D 欧氏半径。
4. **A* 是静态 2D 栅格**：未建模机器人半径（请用 inflation）、动力学、坡度/台阶（grid 基于 up 水平面）、动态障碍；LOS 平滑为可选启发式，不保证最优；`unknown` 策略需调用方明确选择。
5. **几何算法**：未实现 plane-intersection edges/法向连续性/曼哈顿约束/多尺度 RANSAC；线 RANSAC 对稀疏残差容易无结果；阈值是相对单位、非自适应（合成用 0.05m、真实用 0.20 units；需按数据/尺度调参）。
6. **Android**：未做实际 App 集成/性能/内存/生命周期测试；预编译 `.so` 仅 NDK 编译与 ELF 符号检查，未在设备上运行 JNI；`libc++_shared.so` 依赖需 app 确认。
7. **时间盒**：未做多真实场景（仓库/Isaac）泛化实验；真实场景仅有 v2.1 EuRoC 离线回放 map；无真机实测；benchmark 仅 host WSL2。
8. **`confidence` 是人为启发式**，不能解释为概率/校准置信度。
9. **`benchmark.json` 计时**随 host 负载波动；不同轮次 speedup 约 6.6×–6.8× (5k) 到 45×–55× (100k)；不要将绝对毫秒数直接当 Android/其他 CPU 指标。

---

## 9. 复现

```bash
cd '/mnt/d/视觉仓储/xunjing/slam-research/spatial_map'
bash scripts/run_all.sh        # 编译/测试/benchmark/synthetic+real demo/visualize/validate
python3 scripts/validate_outputs.py
```

官方日志（`build/`）：`spatial_tests.log`、`benchmark.log`、`validation.log`、`demo_synthetic.log`、`demo_real.log`、`demo_manual_hypothesis.log`、`cmake_*.log`、`ndk_*_build.log`。
数据：`benchmark.json`、`out/*.json`；可视化：`out/*.{svg,png}`；Schema：`schemas/`；Android：`android/` + `API_ANDROID.md`。

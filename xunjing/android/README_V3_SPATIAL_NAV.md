# 寻径 · 单目 SLAM v3.0.0（空间感知 / 点线面 / 尺度网格 / A* 导航）

**版本**：`3.0.0` / `versionCode 9`（v2.1.1/code8 → v3.0.0/code9）  
**构建日期**：2026-12-28（Asia/Shanghai）  
**范围**：Android 端**真实可运行**的 v3 空间地图功能 + 如实边界报告。**物理 Mi 8 SE 未测试**；本报告全部实测来自 Android Emulator（API29 + API35 x86_64 bench；arm64 release 仅在 API35 转译环境做启动冒烟）。  
**旧 artifacts（v1 / v2.0.0 / v2.1.1）未修改**（SHA 校验见 `verification.json`）。

---

## 0. 交付物一览

| 文件 | 说明 |
|---|---|
| `artifacts/v3.0.0-spatial-nav/xunjing-mono-slam-3.0.0-release.apk` | **arm64-v8a 发布 APK**，54,413,390 B，sha256 `ef21ede3df57be4d360364478b8f7b8eba2f44105283b5072be44cf8abc79966` |
| `artifacts/v3.0.0-spatial-nav/benchmark/xunjing-mono-slam-3.0.0-x86_64-bench.apk` | x86_64 实测 APK（不进发布包；仅作 AVD 实测证据），88,588,948 B，sha256 `90b2b63b74cf8ca61cbe065d16ed8b1e4adc8e59aa10990c66cf32f0e6ad87e6` |
| `artifacts/v3.0.0-spatial-nav/device-run/` | API29/API35 实测截图、UI dump、logcat、地图 JSON + PLY + CSV、meminfo、small-screen 截图 |
| `artifacts/v3.0.0-spatial-nav/{BUILD_INFO.json, verification.json, SHA256SUMS.txt}` | 构建信息、自动校验结果、哈希 |
| `xunjing/android/README_V3_SPATIAL_NAV.md`（本文件副本） | 功能/实测/限制 |
| `xunjing/android/scripts/finalize-v3-release.py` | 可重复的 v3 校验脚本 |
| `xunjing/slam-research/semantic_mvp_v3/` | task21：OIV7/COCO 检测模型、601 类唯一色、标签/allowlist、host 对照报告 |
| `xunjing/slam-research/spatial_map/` | task22：C++ ikd-tree/spatial（host 101 checks + benchmark + JNI 预编译库；**未集成进本 APK**） |

> **测试构建说明（诚实）**：API29 的完整流程证据来自 bench 构建 #9/#10/#11（sha `4cd5f9f4…`、`0db92a82…`、`732a3c12…`）。最终 bench `90b2b63b…` 与它们**功能等价**，仅新增 UI 提示（OIV7-only 退化/hybrid 未集成）、107 类文案、map.yolo.threshold 元数据 0.25 修正；最终 bench 与最终 arm64 在 **API35** 上重新实测（见 §6）。报告的每个数字都来自对应 log，未手工改写。

---

## 1. 功能总览（实际落地）

### 1.1 室内偏向检测 + 每类固定唯一配色（v3.0 首要项）
- **模型**：YOLOv8n-oiv7-416（Open Images V7，**601 类**，AGPL-3.0）为默认；**旧 COCO-80 `yolov8n-320.onnx` 资产保留**作 fallback/对照（未做 UI 切换）。
- **阈值/allowlist**：conf **0.25**、IoU 0.45、maxDet 50、**core allowlist 107 类**（semantic-dev task21 `android_ready`）。对象入库门槛由 0.45 调为 **0.30**（OIV7 置信度普遍偏低，task21 建议 0.20–0.25）。
- **关键工程处理**：检测器 v3 的 native `indoor_filter` 与 task21 更新后的 107 类 allowlist 可能再次分叉（曾出现 native core mask=103 排除 Man、JSON core=107 包含 Man）。因此 JNI 以 `indoor_filter=0`（全 601 类输出）运行，**allowlist 只在 Java 单点过滤**（`IndoorSemantics.isAllowed`，来自 `assets/mono/indoor_classes.json`）；颜色/中文/英文/分组/图例/入库全部用同一份 JSON，保证 2D 框、3D 语义点、对象中心、图例、map.json 的 `color` **逐类唯一且一致**。
- **配色**：601 类唯一色来自 task21 `class_colors.json`（对比暗底 #0B1118 最小 contrast 4.2:1），10 个中文语义分组；图例可折叠、分组展示（OIV7 core 107 类；JSON 保存全 601 类）。旧 COCO map 的已存颜色优先保留（向后兼容）。
- **实测（见 §5.1）**：OIV7-416/core107/conf0.25 在 `bus.jpg` 得 **2 框**：Man 0.542、Woman 0.341（219 ms）；全 601 类对照 6 框（含 Footwear×3、Van 0.288；331 ms）。EuRoC 120 帧回放 OIV7-416 检出 3 次 Person（0.31/0.26/0.27），入库 **1 个人对象**（14 点，conf 0.48），**1 次 replay 完成 28.31 fps**（VO 未被拖慢）。
- **⚠ 如实声明（与 task21 结论一致）**：**OIV7-only 不能全面替代 COCO**。task21 同数据 host 对照：COCO 室内子集 mAP50 COCO-320 0.2956 vs OIV7-320 0.1185；OIV7 室内 37 类统一评测 OIV7-416 0.4151，但 COCO-320 0.3499；两者共同类 COCO 明显更强；**最佳方案是 hybrid（COCO 主检 + OIV7 仅 new_indoor 29 类，统一 mAP50 0.4642@320 / 0.4722@416）——本 APK 未集成 hybrid**（时间盒）。当前是 task21 **选项 C（OIV7-416, core 107, conf 0.25）** 的取舍；旧 COCO 数值基线保留在 v2.1.1 artifacts（bus 4 框、EuRoC person 0.67）。UI（More 面板 / YOLO 测试对话框 / 关于）与本文均明确标注，不宣称 OIV7 更优。
- 旧 COCO-320 结果（v2.1.1 实测，保留作对照）：`bus.jpg` 4 框、88.4 ms；EuRoC 回放 person 0.67 入库 1 人 + 17 语义点。

### 1.2 点-线-面空间地图（全量点云）
- `SpatialEngine`（纯 Java，确定性 RANSAC）：
  - **平面**：最多 6 个，RANSAC 420 次/平面 + 最小特征向量重拟合，容差 `max(0.02, 0.035*robust_span)`；输出 `normal/d/centroid/inlier_count/inlier_ratio/rms/corners/color`。
  - **3D 线段**：在残差点上 RANSAC（最多 8 条，500 次/条，`tol=max(0.02,0.03*span)`），输出 `start/end/direction/point/inliers/length/rms/color`；不足最小内点则 0 条，不伪造。
  - **残差点**：未归入平面/线段的点，存 `residual_count` + 最多 4000 残差点（用于渲染）；实际点云全量保存在 top-level `map_points`。
- **实测**：
  - 合成房间（1139 点）：**6 平面**（内点 330/213/148/105/95/63；地面 330、RMS 0.027；另 5 面为天花板/墙/箱体等）、**8 条线**（内点 15×6、14、12；长度 4.48×6、4.16、1.42）、残差 **69**。
  - EuRoC 回放真实 map（780 点，v3 全量）：**4 平面**（最大平面 493 内点/63%、RMS 0.57 —— 稀疏单目点云上的 RANSAC 平面拟合质量有限，如实记录）、**2 条线**、残差 **37**。与 task22 在其 600 点输入上的结果（6 平面/0 线/残差 157）不同属正常（输入点数/流水线/容差不同），不作优劣比较。
- **3D 渲染**：半透明平面色片（alpha 0.16）+ 四边轮廓 + 2×2 内部网格线；彩色粗线（GL 线 + 沿线采样点加粗）；残差点/全点云/语义点/对象框/轨迹/轴/视锥保留。**7 个图层开关**：点 / 线 / 面 / 语义 / 网格 / 轨迹 / 路径（`MonoMapViewActivity` 可滚动按钮行，实测切换正常）。合成 3D 截图 15.9 FPS（1139 点 + 6 面 + 网格 + 路径）；真实 map 48.3 FPS。

### 1.3 完整点云地图 + 导出 + 旧 600 点兼容
- `MonoSlamEngine.MAX3D` 600 → **12000**；JNI `kMax3d=12000`；`buildMapJson` 遍历输出**全部** `map_points` 并写 `map_points_saved` / `map_points_cap=12000`。
- **实测**：EuRoC 120 帧 speed 回放最终地图 **780 点全部保存（780/780；旧上限 600 → 现在不再截断）**，`map_points_cap=12000`；`semantic_points=15`；`objects=1`。地图 JSON 183,658 B（保存 spatial 后 215,167 B）。
- **导出**（保存地图时自动 + 空间页按钮）：
  - `map.ply`：ASCII PLY，含全部点 xyz + 语义色 RGB（32,264 B / 780 点）；
  - `map_points.csv`：x,y,z,id,observations,created_frame,semantic_class_id,semantic_class,semantic_class_zh（33,823 B）；
  - 由 `MonoMapStore.writeExports` 写 `exports` 元数据；已验证内容非空、点数一致。
- **10k 上限说明**：cap 已提升为 12000 并实际保存全量；当前 120 帧 EuRoC 地图只有 780 点，**未实际跑到 10k 点**（不夸称 10k 实测；合成自检 1139 点）。
- **旧 600 点地图**：v3 读取任意 `map_points`（不依赖 `spatial`）；v2 地图可直接进 3D/地图库。旧 600 点 map 未在 v3 单独重跑（v2.1.1 已验）；如需可在 API29 上复验。

### 1.4 IMU 重力 / 已知高度 / 网格尺度锚定
- **IMU 只在 `SpatialMapActivity` 读取加速度计**（`SensorManager`），仅用于重力→world up 与尺度/网格锚定；**MonoSlamActivity 主流程 / VO 引擎无任何 Sensor API**，不进入 VO 位姿。相机-IMU 旋转来自 `calibration_profile_mi8se_cam0.json` 的 `extrinsics.R`（**探索性、仅旋转、无平移**）；实际映射 `up_world = R_wc(last pose) · R_imu_from_cam^T · normalize(accel_mean)`。
- **合成房间自检（SYNTHETIC，明确标注非实测）**：假定 up=(0,1,0)（非传感器）、H_m=1.2、cell_m=0.25。
  - 地面平面 330 内点、法向 +Y、`camera_height_units=1.192`（轨迹 20 位姿）、**scale=1.00661 m/相对单位**、置信 1.00；`cell_units=0.248` → 0.25 m；栅格 **47×38**；A* → 见 §1.5。**米制仅在此自检/有效锚定成立时显示**。
- **真实 EuRoC map（无重力）**：`anchor.available=false, scale_valid=false`，明确原因 `未采集重力（无 world up）→ relative_unit`；栅格为相对单位（cell_units≈0.129、37×27），A* 只报格/相对单位，**不显示米**。
- **AVD 加速度计真实采样（API29，最终 bench）**：点击「采集重力」→ `Goldfish 3-axis Accelerometer`，**28 样本**，均值 `a_device=[0.00,9.78,0.81] m/s²`、`|a|=9.81`；算出 `up_world=[-0.999,0.042,-0.019]`；地图是 EuRoC（`euroc_mh01_cam0`，相机-IMU 外参不匹配）→ **`applied=false`**，仅采样展示不用于尺度（如实；不把 MI8SE 外参硬套 EuRoC）。日志/截图已保存。
- **MI8SE 真实地图的自动应用路径**：代码中 `calibration_id` 以 `mi8se_cam0` 开头才 `applied=true`；**没有物理 Mi8SE 地图可测，故未实测该分支**；也不代表真机 Mi8SE 精度。无重力/无地面/相机高度非法/无轨迹 → 全部保持 relative，不伪造米制。
- 相机高度一致性、地面 inlier、法向 alignment 共同给 confidence；AVD 合成场景 confidence 1.00 仅自检意义。
- **保存/恢复**：点「保存空间标注到地图」把 `spatial`（geometry/anchor/scale/grid/navigation/current_path/ikd/timings）写入 `mono_maps/<id>/map.json`，valid 时同步顶层 `scale`（m_per_relative_unit）、`ground`、`grid`；重开空间页读回 saved spatial 并复用（`SPATIAL_RESTORED ... grid=37x27 path=true`，A* 重现 125 展开/28.192 格）；3D 视图直接读 `map.spatial` 重绘面/线/网格/路径。**实测保存后地图 215,167 B，重开恢复成功**。live snapshot 保存到 cache（不写地图库），合成写 cache，不污染地图库。

### 1.5 2D 占用栅格 + A* 导航
- 栅格：ROI=轨迹 bbox + margin（或全点 bbox）；障碍=地面高度带内点（米制 0.06–2.2 m；相对 0.12–2.5 当量）；占用=2，**障碍膨胀（Chebyshev 1 格）**=3，自由=1；图例 自由/占据/膨胀；轨迹、语义对象（类色）、目标、路径、当前位置箭头。
- A*：8 邻域、对角 √2、octile 启发、**禁止切角**、可选视线 LOS 平滑；返回 reached/expanded/path_cells/path_world/path_length_cells/path_length_units/path_length_m(仅米制)/raw_path_cells/message；目标越界、目标在障碍/膨胀区（吸附最近空闲≤3格）、起点全障碍 → 明确失败消息；可点击网格设目标、预设目标、清除目标、重新规划（重开保存路径）。
- **实测（合成，米制）**：start=末位姿 (0,1.2,4.6)，goal=(0,0.15,0)；**reached=true, expanded=95, 路径 24.00 格（23 原始格，LOS 平滑为 5 点）, 5.96 相对单位 = 6.00 m**；路线绕开箱体障碍；goal 与 start 在图上可见。
- **实测（真实 EuRoC，相对）**：start=末位姿、goal=自动选远端空闲格/点击；**reached=true, expanded=125, 28.192 格（26 原始→3 点）, 3.636 相对单位，无米制（m 不存在）**；栅格 37×27；图为相对投影网格，**不代表真实可通行性**（单目稀疏点云 + 无重力，地面候选是最大平面）。task22 在其 600 点输入的相对 A* 为 10 格/3.078 单位/16 展开——不同输入/参数，不作同图对比。
- **不驱动硬件**：仅显示路径/规划，无串口/电机/导航控制代码。

### 1.6 增量索引（voxel-hash 等价结构）+ 暴力实测 + 真 ikd-tree 对照
- **如实**：Android 端是 **Java 体素哈希增量索引**（`voxel_hash_incremental_java`；**`is_true_ikd_tree=false`**，UI/JSON/README 均标示）——支持体素去重增量插入、kNN20（环形扩展精确搜）、radius、按 id-mod 擦除、rebuild、内存估算。**不是原版 ikd-tree**；task22 的 C++ ikd-Tree（136 B/节点、alpha=0.75 等）及其预编译 JNI **未集成进 APK**（时间盒）。因此以下 Android 数字只属于 Java 等价结构，不与 task22 host 数字混称。
- **Android 实测**（API29 x86_64；`SpatialEngine.benchmarkIncremental`，真实纳秒计时，Q≥40，k=20；host=WSL2 仅作对照）：

| 数据 | N | 去重后 | insert 耗时/pt | kNN20 mean | 暴力 kNN20 mean | speedup | 备注 |
|---|---:|---:|---:|---:|---:|---:|---|
| 真实 EuRoC map（API29 build10/11） | 780 | 780?（voxel 去重后） | 0.12–1.92 µs | 0.306–0.384 ms | 0.164–0.405 ms | **0.4–1.3×** | **小 N 时反而比暴力慢**（哈希/环形开销），如实 |
| 合成房间（API29 build9） | 1139 | 1060（voxel 0.14） | 1.34 µs | 0.668 ms | 0.237 ms | **0.4×** | 小 N 慢；memory≈66.3 KB；erase 108 pts 1.36 ms；rebuild 0.11 ms |
| 合成 20k 随机云（扩展基准；非地图） | 20000 | 19374（voxel 0.25） | 0.53–2.91 µs | 0.082–0.167 ms | 7.254–15.049 ms | **88–90×** | 仅规模扩展验证；内存估算未计 20k |
| 合成房间（API35 final） | 1139 | — | 1.13 µs | 0.416 ms | 0.391 ms | 0.9× | 与 API29 趋势一致 |

- 另：`radius`（2×voxel）index 0.0214 ms vs brute 0.0673 ms（合成）；erase/rebuild 时间见 UI 状态。
- **task22 host C++ 真 ikd-Tree 对照（host，非 Android，未集成）**：N=5k insert 297.6 ns/pt, kNN20 mean 0.00461/P95 0.00628 ms vs brute 0.03026 → 6.57×；20k 322 ns/pt, 0.00599/0.00838 vs 0.14118 → 23.6×；50k 373 ns/pt, 0.00766/0.01051 vs 0.34844 → 45.5×；100k 476 ns/pt, 0.01163/0.01658 vs 0.81431 → 70.0×；mismatches=0；100k 内存 12.97 MB（136 B/节点）vs 点向量 2.29 MB；voxel 增量 20 帧×2000 点 → 4809 插入/35191 去重/2.95 ms；tests 101 PASS / 0 FAIL；`benchmark.json`、`out/` 在 `slam-research/spatial_map/`。JNI 预编译 x86_64/arm64 库存在但**未在 App/AVD 运行过**。

---

## 2. UI / 入口（易懂性）

- 主界面 More 面板新增 **「v3.0 · 空间地图 / 尺度网格 / A* 导航」** 卡片：`空间地图 · 导航 / A*`、`合成房间自检（SYNTHETIC）`；底部保留实时/库/3D/标定；实时快照 → 空间页（cache）。
- 地图库每张卡：`打开 3D 地图` + **`空间导航 · A*`**（并保留 重命名/删除）；卡片显示点数/文件大小/对象（v3 全量 map）。
- `SpatialMapActivity`（新页）：2D 顶视图网格 + 图例条 + 规划按钮 + A* 结果 + 尺度/重力面板 + 几何/索引/性能状态 + 可折叠语义图例（按大类分组，类色块）+ 保存/导出/3D 按钮；全 ScrollView，小屏可用。
- 3D 视图（旧页）：新增 **点/线/面/语义/网格/轨迹/路径** 图层按钮与空间信息行（面数/线数/栅格/路径/scale）；旧 v2 地图无 spatial 时按钮行不出现，行为不变。
- 语义：`More → YOLO` 测试框显示 OIV7 core 结果 + 「全601类对照（不入库）」；UI 文案已加入 OIV7-only 退化与 hybrid 未集成提示（最终 bench/arm64）。
- 新页可读性由 1080×2244 小屏截图验证（`v3-16-small1080x2244-spatial.png`、`v3-17-small1080x2244-library.png`）。

---

## 3. 关键文件 / 改动

**新增 Java**：`SpatialEngine.java`（~830 行：RANSAC 点线面、锚定、栅格/A*、VoxelIndex+benchmark、合成房间）、`SpatialMapActivity.java`（~560 行）、`SpatialGridView.java`（Canvas 顶视图）、`IndoorSemantics.java`（labels/colors/groups/allowlist 单一来源）。
**修改**：`MonoSlamActivity.java`（v3 入口/全量保存/颜色与标签/模型元数据/UI 文案/对象入库门槛 0.30）、`MonoYolo.java`（OIV7-416/0.25/Java allowlist；旧 COCO 资产保留）、`Mono3DScene.java`（解析 spatial：planes/lines/grid/path + 7 layer flags）、`MonoGLDraw.java`（平面透明片/线/网格/路径/障碍标记）、`MonoMapViewActivity.java`（图层按钮、信息行）、`MonoMapLibraryActivity.java`（空间导航按钮）、`MonoMapStore.java`（PLY/CSV 导出）、`SlamHudView.java` / `Mono3DScene.classColor`（统一固定色）、`cpp/mono_slam_jni.cpp`（kMax3d=12000、3.0.0）、`cpp/yolo_jni.cpp`（v3 detector、indoor_filter 参数、Java 单点 allowlist 说明）、`cpp/semantic/*`（semantic-dev v3 OIV7/COCO 动态类检测器）、`AndroidManifest.xml`（SpatialMapActivity）、`app/build.gradle`（3.0.0/code9）。
**资产**：新增 `assets/mono/yolov8n-oiv7-416.onnx`（14,082,634 B）、`indoor_classes.json`（601 类，allow 107）；保留 `yolov8n-320.onnx`（旧 COCO）、`calibration_profile_mi8se_cam0.json`、EuRoC 120 帧、旧资产。**AGPL-3.0**：OIV7 权重与旧 YOLOv8n 权重均 AGPL-3.0（权限/归属见 semantic_mvp_v3 README；发布需遵守 AGPL 源码/许可要求）。
**未改**：VO 引擎/单目位姿算法（仅输出上限 12000 + 版本号）、`MonoCalibration`、旧 Studio/Capture/SLAM 入口、回放解码逻辑。

---

## 4. 测试矩阵（如实）

| 项 | API29 x86_64 | API35 x86_64 | API35 arm64 release |
|---|---|---|---|
| 安装/启动/版本/无 FATAL | ✅ v3 bench；ON_CREATE 3.0.0 code9 | ✅ 最终 bench；ON_CREATE 3.0.0-x86_64-bench code9 | ✅ `versionName=3.0.0`, code9, `primaryCpuAbi=arm64-v8a`, ON_CREATE 3.0.0 |
| OIV7-416 加载（601） | ✅ load 574 ms（API35 270 ms） | ✅ 270 ms | ✅ 2054 ms（转译慢） |
| 实时相机/VO | ❌ 未验证 live（AVD API29 YUV 限制，v2.1.1 已记录；v3 未改相机） | ✅ virtualscene 预览 + VO 帧运行（静态场景 INITIALIZING，240 帧/10 s，23.7–25.8 fps；YOLO 异步 230–530 ms） | 仅启动冒烟（未开始 live VO） |
| 离线回放 120 帧 | ✅ 113/113 TRACKING, 28.31 fps, VO mean 29.6 ms, elapsed 4239 ms, 1 object | 未重跑（API29 已验；final bench 仅合成+live） | 未重跑 |
| OIV7 bus 测试 | ✅ core 2 框（Man .542, Woman .341）；全 601 6 框 | 未重跑 | 未重跑 |
| 点线面/合成 | ✅ 6 面/8 线/69 残差；metric 1.00661；A* 6.00 m | ✅ 同（1139/6/8/69；A* 95/24/5.96/6.0） | 未重跑 |
| 真实 map 空间分析/A* | ✅ 780 点/4 面/2 线/37 残差；37×27 relative；125 展开/28.192 格/3.636 单位 | 未重跑 | 未重跑 |
| 保存 spatial → 重开恢复 | ✅ 215,167 B；`SPATIAL_RESTORED grid=37x27 path=true`，A* 重现 | 未重跑 | 未重跑 |
| 3D 图层（点/线/面/语义/网格/轨迹/路径） | ✅ 合成 & 真实 map 截图；合成 15.9 FPS / 真实 48.3 FPS | 未重跑 | 未重跑 |
| 重力采样（加速度计） | ✅ n=28, |a|=9.81；EuRoC `applied=false`（如实） | 未重跑 | 未重跑 |
| 1080×2244 小屏 | ✅ 空间页、地图库截图在屏内；WM 临时 1080×2244 | — | — |
| meminfo | 未取到有效 PSS（shell 管道受 PowerShell 影响）；FATAL=0 | x86_64 bench：PSS 215,783 kB / RSS 314,780 kB / Native Heap 173,424 kB（live+两模型+转译） | PSS **102,245 kB** / RSS 208,384 kB / Native Heap 35,900 kB / VmHWM 224,480 kB / threads 28（启动后） |
| 旧功能回归 | 部分：回放、地图库、3D、BACK、保存正常；**重命名/删除/首启/权限/强杀未在 v3 重跑**（v2.1.1 已验证，相关代码未改或仅加按钮） | live/3D/库进入正常；未逐项回归 | 启动冒烟 |

> 注：API35 arm64 release 的 PSS/RSS 为“启动后 IDLE”状态；x86_64 内存较高含转译与两模型；非 Mi8SE 物理内存结论。

---

## 5. 实测明细（可复核 log）

### 5.1 OIV7-416 / core107 / conf0.25 — 检测实测
- `bus.jpg`（810×1080）：core 2 框 = **Man 0.542** [44,388,234,912]、**Woman 0.341** [221,399,363,851]；`totalMs=218.7`（pre 1.6 / fwd 208.5 / post 8.5）。全 601 对照 6 框：Man .542、Footwear .445、Footwear .388、Woman .341、Footwear .291、Van .288；`totalMs=331.4`。
- EuRoC 120 帧回放（每 10 帧 YOLO；8 次运行）：Person .31/.26/.27 → 入库 1 个对象（`Person/人`, score .3058, 14 点, confidence .48）；低分拒绝 0；`REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4239 replayFps=28.31 objects=1 yoloRuns=8 yoloDets=3`；`EXPORTS points=780 ply=32264 csv=33823`；`MAP_SAVED_OK ... bytes=183658 objects=1 poses=113 points=780`（保存 spatial 后 215,167 B）。
- 旧 OIV7-320/0.35/core103（历史对照，见 `earlier-builds-oiv7-320/`）：bus core **0**；全 601 仅 Man .383；EuRoC 10 次 YOLO 全 0 → objects=0。说明 **416 + 0.25 + core107 明显优于 320/0.35/core103**，但仍不等于 hybrid。
- **证据小注（诚实）**：`map_20261228_095456/map.json` 的 `yolo.threshold` 仍是 **0.35**——该 map 由 build10 写入，早于元数据修正；**实际推理日志**为 `YOLO_LOADED ... conf=0.25 iou=0.45`，最终源码/arm64 已写 0.25；未手工改 map JSON（校验按实际 0.35 记录并标注）。当次导出日志 `EXPORTS points=780 ply=32264 csv=33823` 出现在实时 logcat 流中；落盘 `v3-logcat-replay-416.txt` 在导出前抓取，故导出以 map JSON 的 `exports` + PLY/CSV 文件内容校验为准（780 顶点/780 行）。
- task21 host（非 Android）：见 `semantic_mvp_v3/REPORT.md` / `benchmark.json`；结论：OIV7-only 常见类退化、hybrid 最佳，本 APK 仅选项 C。

### 5.2 空间几何 / 锚定 / A*（合成）
```
SPATIAL_ANALYZED points=1139 planes=6 lines=8 residual=69 scaleValid=true scale=1.00661 cols=47 rows=38 insertUs=1.34 knn20=0.668 brute=0.237 speedup=0.4x synthetic=true
SPATIAL_ASTAR reached=true expanded=95 cells=23.999 units=5.96 m=6.0 rawCells=23 msg=可达：5 个路径格（23 原始格），展开 95 节点 goal=[0.0, 0.15, 0.0] synthetic=true
```
UI 状态（API29）：平面内点 330/213/148/105/95/63；8 线；`scale=1.00661 m/相对单位 · 相机高度 1.192 units = 1.20 m · cell_m=0.25 → 0.248 units/格`；占据 122 / 膨胀 337 / 自由 1327；时间 geometry 566 ms / anchor 5 ms / grid 48 ms / index bench 902 ms / total 1545 ms（build9；模拟器单线程 UI 背景线程）。
API35 final：`SPATIAL_ANALYZED ... insertUs=1.13 knn20=0.416 brute=0.391 speedup=0.9x synthetic=true`；`SPATIAL_ASTAR reached=true expanded=95 cells=23.999 units=5.96 m=6.0`。

### 5.3 真实 EuRoC map（780 点，无重力 → relative）
```
SPATIAL_ANALYZED points=780 planes=4 lines=2 residual=37 scaleValid=false scale=1.00000 cols=37 rows=27 insertUs=1.92 knn20=0.384 brute=0.164 speedup=0.4x synthetic=false
SPATIAL_ASTAR reached=true expanded=125 cells=28.192 units=3.636 m=-1.0 rawCells=26 msg=可达：3 个路径格（26 原始格），展开 125 节点 goal=[...] synthetic=false
SPATIAL_SAVED id=map_20261228_095456 bytes=215167 planes=4 lines=2 scaleValid=false grid=37x27
SPATIAL_RESTORED id=map_20261228_095456 saved_scale_valid=false grid=37x27 path=true
```
3D：`OPEN_MAP id=map_20261228_095456 objects=1 points=780 poses=113 semantic=15`；截图 `v3-15-real-3d-layers.png`（4 面/2 线/37×27 grid/3 点路径；47.9→48.3 FPS）；平面 RMS 偏大（最大平面 RMS 0.571），如实标注为稀疏点云拟合，不应当作建筑平面精度。
重力：`SPATIAL_GRAVITY sampled n=28 mag=9.810 a=[0.0,9.776,0.812] upw=[-0.999,0.042,-0.019] applied=false mapCal=euroc_mh01_cam0`；UI 显示“此地图非 MI8SE 相机...不用于该地图尺度/网格”。

### 5.4 小屏 1080×2244
`adb shell wm size 1080x2244` 后截图：`v3-16-small1080x2244-spatial.png`（返回/3D 图层/规划按钮/网格/A* 结果/输入框全在屏内，ScrollView 可继续滚到状态与图例）、`v3-17-small1080x2244-library.png`（两卡按钮完整）；测试后 `wm size reset`。1080×2340 正常屏截图见 `v3-05`/`v3-14` 等。主界面小屏截图未成功截取（误退到 launcher，已删除该文件）。

---

## 6. API35 最终构建实测（final bench + arm64）
- **最终 bench（90b2b63b）**：安装/启动、OIV7-416 加载 270 ms（601 类）；合成自检：1139 点/6 面/8 线/69 残差、scale 1.00661、47×38、A* 达 24 格/5.96 单位/6.00 m/95 展开；`knn20=0.416 vs brute 0.391 (0.9×)`；截图 `device-run/api35/api35-02-synthetic-spatial.png`、日志 `api35-logcat-synthetic.txt`。
- **API35 live 冒烟**：virtualscene 预览正常，`MONO_FRAME n=240`、`state=INITIALIZING`（静态虚拟场景无平移视差，属预期）、`voFpsWin≈23.7–25.8`、VO 2.8–4.7 ms/帧；OIV7-416 异步 230–530 ms；**无 FATAL/无 UnsatisfiedLink**；截图 `api35-01-live-home.png`（IDLE）与 `api35-03-live-tracking.png`；`api35-logcat-livetrack.txt`。meminfo（x86_64 bench，live 中）PSS 215,783 kB / RSS 314,780 kB。
- **API35 arm64 release（ef21ede3）**：`adb install` 成功；`dumpsys package`: `versionName=3.0.0`, `versionCode=9`, `primaryCpuAbi=arm64-v8a`；`IndoorSemantics LOADED 601/107`；`ON_CREATE v3.0.0 code=9`；`YOLO_LOADED ... 14,082,634 B ... 2054 ms`；无 FATAL/UnsatisfiedLink；截图 `api35-04-arm64-home.png`；PSS 102,245 kB / RSS 208,384 kB / VmHWM 224,480 kB / threads 28。**未在物理 Mi 8 SE 或真实 arm64 手机上测试**（API35 AVD 以 arm64 转译运行）。
- 旧 API29 证据构建与 final 的差异仅 UI 文案/元数据修正（见 §0 说明）；最终 bench 与 arm64 为同一源码。

---

## 7. 限制与未完成（必须如实告知）

1. **无物理 Mi 8 SE 测试**；无真机相机/IMU/性能/温升/内存数据；不能声称真机通过或米制精度。
2. **OIV7-only 不是最佳模型方案**；task21 证明常见室内类退化；最优 hybrid **未集成**；没有 UI 模型切换（旧 COCO 资产保留但当前不可从 UI 加载）；`bus.jpg` 上 COCO 4 框 vs OIV7-416 2 框；OIV7 置信度偏低、暗场景可能 0 框（task21）。OIV7 对 book/cabinet 等多框、重复框未做特殊去重（仅 NMS + 对象关联）。
3. **IMU/尺度**：米制只在合成房间（假定 up、H=1.2）验证；真实 EuRoC 地图无重力 → relative；AVD 重力采样在 EuRoC map `applied=false`；**MI8SE 地图的真实重力→up→scale 分支未在设备上实测**；`extrinsics.R` 为探索性旋转-only。无 VIO，IMU 不进 VO，尺度不是自动米制。
4. **真实地图几何**：EuRoC 稀疏点云上 RANSAC 4 面/2 线质量有限（RMS 0.57）；A* 相对栅格仅演示（37×27、相对单位、障碍来自投影点云），**不保证真实可通行/导航安全**；不驱动硬件。
5. **增量索引**：Android 为 Java voxel-hash（非真 ikd-tree），小 N 慢于暴力（0.4–1.3×），20k 合成云才 88–90×；task22 C++ ikd-tree 与其 JNI 未集成、未在 Android 上运行；仅 host 数字对照。
6. **点云上限**：cap=12000 已实现且全量保存 780/780；未实际跑到 10k；旧 600 点 map 的 v3 重开未单独重测。
7. **回归范围**：v3 重点测了回放/空间/3D/库/保存/小屏/重力采样/BACK；**重命名/删除/首次引导/权限/强杀/长期稳定性/API29 live 相机未在 v3 重跑**（v2.1.1 的 43/43 验证与不变量保留；改动文件见 §3）；API29 live 相机 AVD 限制依旧。
8. API29 证据与 final bench 构建哈希不完全相同（仅 UI 文案/元数据差异），已在 §0 说明；不把旧构建说成 final。
9. 语义颜色唯一性：601 类唯一色来自 task21；旧 COCO 颜色（资产 retained）在 v3 未作为 active 模型运行，故 v3 未重新验证 COCO 旧配色/标签一致性（v2.1.1 已验证其功能）。
10. 时间盒导致 hybrid、JNI true-ikd-tree、模型 UI 切换、旧 map 兼容复测未做；均列为后续工作。

---

## 8. 复现

```powershell
# 环境
$env:ANDROID_HOME='D:\视觉仓储\.toolchains\sdk'; $env:ANDROID_SDK_ROOT=$env:ANDROID_HOME; $env:GRADLE_USER_HOME='D:\视觉仓储\.toolchains\gradle-home'
# arm64 发布（先停模拟器）
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' -p 'D:\视觉仓储\xunjing\android' --no-daemon --console=plain --max-workers=2 clean :app:assembleRelease
# x86_64 bench
& '...\gradle.bat' -p 'D:\视觉仓储\xunjing\android' --no-daemon -PbenchX86 :app:assembleRelease
# 校验（重建 verification.json / SHA256SUMS.txt）
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' 'xunjing\android\scripts\finalize-v3-release.py'
```
实测步骤与命令见 `build-logs/slam-3.0.0-spatial-nav/`（gradle 日志、device-run 原始文件、补丁脚本）；最终摘要见 `BUILD_INFO.json`、`verification.json` 与 `EVIDENCE_INDEX`（`device-run/`）。

---

## 9. 对照 task21 / task22（协作结果引用）
- **task21**（`slam-research/semantic_mvp_v3/`）：OIV7-601 / COCO-80 检测器 v2.0（`120 PASS`），601 类唯一色 `class_colors.json`，labels/allowlist/legend，host mAP 对照与 hybrid 建议，5 张室内样例，NDK 验证。本 APK 使用其 `android_ready` 的 OIV7-416 模型、classes/allow/colors 生成 `indoor_classes.json`、cpp v3 检测器源码。
- **task22**（`slam-research/spatial_map/`）：C++ ikd-tree/spatial（101 checks、host benchmark 70×@100k、合成/真实 map 输出、SVG/PNG、JNI 预编译库）。本 APK 采用了其**算法/字段对照**（Java 镜像），**未链接其 JNI**；host 数字仅作对照，非 Android 性能。

---

*报告如实区分“Android 设备实测”“AVD 合成自检”“host 对照”“未集成/未测试”。如与本文件任何数字冲突，以 `device-run` 原始 logcat/截图和 `verification.json` 为准。*

# 寻径 · 单目 SLAM v4.0.0 — 稠密三维重建（Dense Reconstruction）

> 版本 **4.0.0 / versionCode 11**（基于 v3.1.0 / code 10，纯单目、无 IMU）。
> 本版新增：**App 采集真实关键帧 + VO 位姿 + K/D → 导出稠密重建包 ZIP → host（PC/WSL）TSDF + Marching Cubes 真实稠密重建 → 导入手机 dense_maps/ → GLES 稠密 mesh / 点云 / 线框渲染**。
> 诚实边界（先读）：**手机端 v4 不实时生成稠密 mesh**；稠密 mesh/点云是 task-26 的 host 重建产物（真实 EuRoC MH01 数据）；单目相对尺度、非米制、无 GT；**物理 Mi 8 SE 未测**（AVD 实测）；mesh 有噪声/孔洞/浮片，不是水密/测绘级模型。
> 交付：`artifacts/v4.0.0-dense-recon/`（arm64 APK、x86_64 bench APK、真实稠密资产、host 报告、device-run 证据、verification/BUILD_INFO/SHA256SUMS）。

---

## 1. 一句话结果

- 真实稠密资产（task-26 host，`dense_recon/out`）：**42,025 顶点 / 70,735 三角形 / 42,025 稠密彩色点**（顶点色为 EuRoC cam0 灰度，R=G=B），来自 **EuRoC MH01 120 帧回放**（57 关键帧 frames 7..119 step2）+ v3.1 VO 位姿 + task-25 MiDaS v2.1 small 256 深度（逐帧 RANSAC 对齐到 780 点稀疏 VO 图）。**不是** 780 点稀疏地图，也**不是**合成/占位数据。
- 手机端 GLES 实测：**API29 AVD**（`xj_api29_x`，Android 10，1080×2340，1536 MB 低内存环境，SwiftShader 软件 GL）：成功解析 `dense.xmesh`（XMSH v1）**42,025 V / 70,735 T / 42,025 P**；全屏 GLES2 渲染 **实体 Lambert / 稠密点云 / 线框** 三模式均可见（截图见 `device-run/v4-03/04/05/06-*.png`）；**FPS 约 6–17（典型 ~12–14 FPS）**，加载（解析+VBO）约 0.85–2.37 s，PSS 约 **128.7 MB**（`dumpsys meminfo` TOTAL 128,697 kB）。**API35 AVD**（`xj_api35_x`，Android 15，1080×2340，2048 MB）：同一 v4 bench 加载 316 ms，**实体 53.6–57.6 FPS**（显示 56.2 FPS），PSS 106,587 kB（RSS 190,928 kB）；`wm size 1080x2244` 小屏 override 下实体渲染 **57.4 FPS**、布局与画面正常（`v4-08`/`v4-09`）。两套 AVD 均为 x86_64 转译/模拟环境，**不是真机 GPU 数据**。
- 关键帧采集/导出实测（同 API29 v4，EuRoC 回放）：120 帧处理、**113 个有效位姿**、**37 张真实关键帧 JPEG**（frames 9..117，每 3 帧取 1，pose-valid 才采）写入 `mono_maps/map_20261228_115803/keyframes/` + `dense_keyframes.json`；回放 **23.46 fps**（同时做 JPEG 关键帧写入 + 原 YOLO/VO 管线；低内存 AVD + 软件 GL 下）。**稠密重建包 ZIP 2,464,374 B / 46 条目**（37 JPG + 9 元数据/点云/校准/README/manifest）导出成功（`v4-dense_recon_bundle.zip`）。
- 稠密地图库：内置真实 EuRoC DEMO（assets，只读）→「安装到 dense_maps」→ 外部副本 → 删除 → 内置仍可用；日志 `DENSE_DEMO_INSTALLED` / `DENSE_MAP_DELETED` / `DENSE_UI_DELETE`。
- 版本/签名：arm64 APK `68,760,033 B`（sha256 `c7322804…f102bc`），versionCode 11 / versionName 4.0.0，minSdk 26 / target 35，`arm64-v8a` only，v2+v3 签名验证通过；含 5 个真实 dense 资产文件（`assets/mono/dense/*`，dense.xmesh 1,647,360 B 等）。

## 2. 真实稠密资产（task-26 -> v4，原样集成）

来源 `xunjing/slam-research/dense_recon/out/`（本 artifacts `dense_asset/` 与 `host/REPORT.md` 为副本）：

| 文件 | 大小 (B) | SHA256 | 说明 |
|---|---:|---|---|
| dense.xmesh | 1,647,360 | `aa3099cb56a778f202b43d2495c2832e31383a178e753d71a1e16eb5945363e5` | XMSH v1：64B 头 + float32×3×V pos + int8×3×V normals(/127) + RGBA8×V + uint32×3×T idx；**App 首选解析** |
| dense_mesh.ply | 2,054,614 | `33c6a3b9a2b84be2eb1fddcb9b1d292f7cee5e3672c74827db81cf7502499d36` | binary LE；x y z nx ny nz (float) + r g b (uchar)；face `list uchar int vertex_indices`；**App 备用解析** |
| dense_points.ply | 630,647 | `a4ea1b19beced6a8a505b636c3bff68745ae297264001bba57ffdb8d9a63c157` | binary LE；x y z (float) + r g b (uchar)；42,025 点（与 mesh 顶点同源） |
| dense_meta.json | 11,511 | `756899a4…0ca189`（见 `dense_asset/SHA256SUMS.txt`） | counts/bounds/method/limits/对齐校验等 |
| XMESH_FORMAT.md | 5,759 | — | 格式权威说明 |

- counts：**42,025 vertices / 70,735 triangles / 42,025 point_cloud_points**；稀疏对照 **780 点**（v3 地图，不混用）。
- bounds（VO relative_unit，非米制）：`[-14.966,-17.954,6.764] .. [29.195,11.764,38.148]`；GLES 按 bounds 自动取景（半径 ≈30.9）。
- host 方法（task-26）：TSDF 体素融合（SDF=depth−z，truncation 4 voxels，加权平均，weight cap 64）+ table-free Marching Cubes + 梯度法向；体素 0.2777 VO units，grid 160×110×134，observed 776,109/2,358,400（32.9%）；host WSL2 2vCPU 单次 run **3.87 s**（fusion 3.19 s / 57 帧，MC 27.3 ms，export 458 ms，preview 177 ms），峰值 RSS ≈109.9 MB。
- 深度（task-25）：MiDaS v2.1 small 256 ONNX（MIT），host OpenCV 4.10 DNN 80.1 ms/帧（1T，WSL2 2vCPU）；120 帧 100% 有效；逐帧 RANSAC 线性对齐到 VO：113/113 有效、mean inlier 47.9%、median relative error 8.29%。**单目深度不是 GT**；颜色是 EuRoC cam0 灰度（R=G=B），**不是纹理/伪彩**。
- 质量局限：boundary edges **11,563**、nonmanifold **40**；单目深度 + TSDF/MC → **有噪声、孔洞、浮片、断裂、尺度/场景漂移**；**非水密、非测绘级**，无 gravity/米制/GT；仅用于研究演示，不得用于测量/导航安全。
- 格式支持：App 解析 **XMSH v1（首选）** 与 **PLY（备用）**；`dense_points.ply` 点云解析。当前 assets 同时包含 xmesh/PLY/points/meta；导入 ZIP 或 dense_maps/<id>/ 同结构即可。**当前 VBO 使用 uint16 索引，要求 V ≤ 65,535**（真实资产 42,025 满足）；更大网格需离线减面/改 uint32 扩展（未做，已在 UI/README 标注）。XMESH `pos/normal/color/index` offsets 按头字段读取并校验（当前 pos=64, normal=504364, color=630440, index=798540, flags=0xF, 文件长度=index+T*12=1,647,360）。

## 3. App v4 架构与入口

新增/修改（`app/src/main/java/com/xunjing/slam/`）：
- **`DenseKeyframeCapture.java`**（新）：回放每 3 帧、live 每 6 帧，仅 pose-valid 时采集**真实帧**（回放复制内置真实 JPEG；live 用 I420→NV21→JPEG，缺 I420 时灰度 Y JPEG）+ `Rwc`(9) + `twc`(3) + `K`(3×3) + `D`（EuRoC 回放为 4 系数 radtan；live Mi8SE 标定为 5 系数，按实际长度写入）+ 宽高/calib/timestamp；写 `cache/dense_capture` staging；保存地图时 `finalizeToMap` 原子落盘到 `mono_maps/<id>/keyframes/frame_XXXX.jpg` + `dense_keyframes.json` + `dense_capture_meta.json`；强杀重开仍在；记录 `DENSE_KF_SAVED`/`DENSE_CAPTURE_BEGIN`。
- **`DenseMapStore.java`**（新）：dense_maps 外部目录、内置资产、ZIP 导入（防路径穿越、仅允许白名单）、删除（内置保护/路径守卫）、XMSH v1 / PLY 解析（ASCII+binary LE、法向/颜色自动补全、三角 fan）、bounds、`exportBundle`（关键帧+pose+K/D+map/PLY/CSV+校准+README+manifest 的 ZIP）、`keyframeInfo`、`installDemo`。
- **`DenseGLView.java`**（新）：GLES2 索引 VBO 渲染器；**单份交错 VBO** pos3+normal3+color4（40B/顶点）+ uint16 三角形索引 + uint16 线框索引 + 复用点云；双面 Lambert（ambient 0.36 + 正面/背面光照）、深度测试；实体/点云/线框；轨道拖拽、双指缩放、自动旋转、重置、放大/缩小；FPS。**性能修复记录**：初版 de-indexed 实体/线框 float VBO（8.1 MB / 11.9 MB direct float 数组）在 API29 低内存 AVD 上 `allocateDirect` OOM 且未画出（日志 `DenseGLView.makeVbo`）；改为**索引 VBO**（42025 顶点共享，solidIdx 212,205、wireIdx 424,410，GPU 数据 **2.82 MB**）+ manifest `android:largeHeap="true"` 后稳定渲染（`DENSE_VBO_READY indexed VBO ... gpuBytes=2954230 = 2.82 MB`）。
- **`Dense3DViewActivity.java`**（新）：全屏稠密 3D 视图（避免 GLSurfaceView 嵌 ScrollView 的 surface 问题）；顶/底叠加层（返回、标题、真相提示、FPS、V/T/P 计数、模式/自动旋转/重置/缩放、加载信息）；`DENSE_3D_OPEN/LOADED/MODE/FPS` 日志。
- **`DenseMapActivity.java`**（新）：稠密页 = 链路/限制说明 + 选中资产统计（V/T/P、bounds、method、source、keyframes、与 780 稀疏对照）+「打开稠密 3D 视图」+ 稠密地图库（内置/外部/导入、安装 DEMO、删除、刷新）+ 关键帧/重建包信息 + 导出/分享 ZIP。GL 查看器不嵌在 ScrollView（初版嵌入时 surface 显示/层级异常），由独立全屏 Activity 承担。
- **`MonoSlamActivity.java`**：processFrame 内 pose-valid 采集钩子；`startReplay`/`resetSlamState`/live 开始 时 reset capture session；`saveMapInternal` 调 `finalizeToMap`；`buildMapJson` 写 `dense` 元数据与 `stats.dense_keyframes_captured`；More 新增 **v4.0 · 稠密三维重建（Dense 3D 渲染）** 卡片（`● 稠密地图 · Dense 3D` / `导出稠密重建包 ZIP`，说明链路/限制）；`openDense`/`exportLatestDenseBundle`；诊断加 dense 行。
- **`MonoMapLibraryActivity.java`**：顶部 `● 稠密地图 / 稠密重建（v4）` 入口；每张地图新增「导出稠密重建包 ZIP（关键帧+位姿+K/D+点云→PC/host）」。
- **`MonoMapViewActivity.java`**：标题行新增「稠密3D」按钮（打开 Dense 页，内部再进查看器）。
- **`AndroidManifest.xml`**：注册 `DenseMapActivity`、`Dense3DViewActivity`（exported=false、portrait、Theme.XunjingStudio）；`android:largeHeap="true"`。**无新增权限**（仍仅 CAMERA + HIGH_SAMPLING_RATE_SENSORS；dense 资产/关键帧/ZIP 都在 app 专属外部目录，FileProvider 授权分享）。
- 版本：`app/build.gradle` 4.0.0 / versionCode 11；`cpp/mono_slam_jni.cpp` nativeVersion `libmono_slam 4.0.0`；`app/build.gradle` CMake 增加 `CMAKE_JOB_POOLS=compile=1;link=1`（共享主机内存紧张时避免并行 clang++ 失败；不改变产物逻辑）。
- 旧功能未动语义：v3.1 混合 YOLO（4 模式）、v3.0 空间地图/A*/尺度网格、v2.1 单目 VO、v1 Studio/旧采集仍保留；v3.1 及更早 artifacts 未改动。

## 4. 用户流程（v4）

1. **采集**：`More → 离线回放 EuRoC`（120 帧真实灰度，自动保存）或 live「开始 SLAM」；pose-valid 帧按间隔采集真实关键帧（回放 3、live 6）并记录 VO 位姿 K/D。
2. **保存**：回放结束自动保存 / live 点「保存地图」→ `mono_maps/<id>/` 里除 map.json/map.ply/map_points.csv 外，新增 `keyframes/frame_XXXX.jpg`（真实 JPEG）+ `dense_keyframes.json` + `dense_capture_meta.json`；`map.json` 的 `dense`/`stats.dense_keyframes_captured` 记录。
3. **导出包**：`More → v4 卡片 → 导出稠密重建包 ZIP` 或 `稠密地图 → 导出重建包 ZIP / 导出并分享` 或 `地图库 → 导出稠密重建包 ZIP`。弹出路径/大小/关键帧数 +「分享 ZIP」（FileProvider `application/zip`）；ZIP = `keyframes/*.jpg` + `dense_keyframes.json` + `map.json` + `map.ply` + `map_points.csv` + `calibration.json` + `calibration_profile_mi8se_cam0.json` + `README_DENSE_RECON.md` + `bundle_manifest.json`。
4. **host 重建（PC/WSL，task-25/26）**：解压 ZIP；EuRoC 回放包用内置 120 帧/真实位姿；深度模型（MiDaS small 256）+ 逐帧对齐 + TSDF + Marching Cubes 产出 `dense_mesh.ply` / `dense_points.ply` / `dense.xmesh` / `dense_meta.json`（task-26 已有真实 EuRoC 产物）。
5. **导入**：把产物放 `dense_maps/<id>/`（adb push 到 `/sdcard/Android/data/com.xunjing.slam/files/dense_maps/<id>/`）或 `稠密地图 → 导入稠密地图 ZIP`（SAF 文件选择器；白名单、需 mesh/点云/meta）；或直接用 APK 内置真实 EuRoC DEMO。
6. **渲染**：`More → 稠密地图 / 地图库 → 稠密地图` → 选中 →「打开稠密 3D 视图」→ 实体/点云/线框、拖拽旋转、双指缩放、自动旋转/重置/放大缩小；顶部/底部显示 FPS、V/T/P、加载耗时、bounds；返回稠密页。`安装内置 DEMO` 可把内置资产复制到外部 `dense_maps/euroc_mh01_dense_installed`（可删除，内置只读）；外部地图删除后自动回选内置 DEMO；重启 App/回放后外部 dense_maps 与关键帧仍在。

## 5. 实测证据（API29 / API35，本次 v4；全部在 `device-run/`）

环境：`xj_api29_x`（Android 10 / API 29，x86_64，1080×2340），Windows 主机 commit charge 紧张 → AVD 以 **hw.ramSize=1536M** 低内存配置启动（2048MB 时模拟器被主机 OOM 杀；期间多次重启/清锁/wipe；详见 §7）。测试 APK：`benchmark/xunjing-mono-slam-4.0.0-x86_64-bench.apk`（102,935,590 B，sha256 `fba340…57380`，versionName `4.0.0-x86_64-bench` code 11；与 arm64 release 同一 Java/资产/C++ 源码，仅 ABI/bench 后缀不同）。

- **App 启动/入口**：`ON_CREATE v4.0.0-x86_64-bench code=11`；YOLO hybrid 2 handles load 622 ms；More 内 `v4.0 · 稠密三维重建` 卡片与按钮可见（`v4-ui-01/17/20-more.xml`、`v4-07` 导出弹窗截图；首页/More 见 `device-run`）。
- **dense demo（内置真实资产）加载** `v4-logcat-dense-load.txt` / `v4-logcat-dense-viewer2.txt`：
  - `DENSE_GEOM_LOADED id=builtin:euroc_mh01_dense fmt=xmesh(1)+points.ply V=42025 T=70735 P=42025 bytes=1647360+630647 ms=296`（首次；另一次 2366 ms 含冷启动/点云）
  - `XMSH parsed V=42025 T=70735 flags=0xf headerBytes=64`
  - `DENSE_VBO_READY indexed VBO: V=42025 T=70735 solidIdx=212205 wireIdx(step=1)=424410 points=42025 (reuse mesh VBO) gpuBytes=2954230 = 2.82 MB`
  - `DENSE_3D_OPEN ... metaV=42025 metaT=70735 metaP=42025`；`DENSE_3D_LOADED ... fmt=xmesh(1)+points.ply V=42025 T=70735 P=42025 load_ms=2366 bounds_r=30.90`
- **渲染三模式**（截图）：
  - 实体 Lambert：`v4-03-dense-viewer-solid.png`、旋转视角 `v4-06-dense-viewer-rotated.png`（真实 EuRoC 机房/结构表面，灰度顶点色+光照；明显有孔洞/噪点/漂浮片，未做修补）。
  - 稠密点云：`v4-04-dense-viewer-points.png`（点击「稠密点云」`DENSE_3D_MODE mode=points`）。
  - 线框：`v4-05-dense-viewer-wire.png`（`mode=wire`，212,205 条线/三角边）。
  - 证实：`DENSE_3D_MODE mode=points/wire/solid`，`DENSE_3D_FPS fps=... mode=solid/points/wire V=42025 T=70735 P=42025`。**不是空白画面，不是稀疏点云，不是截图/占位**。
- **FPS（诚实）**：API29 AVD SwiftShader 软件 GL + 1536MB 低内存、1080×2340 全屏、自动旋转开、连续渲染：
  - solid：~6.6–16.2 FPS（`DENSE_3D_FPS` 日志 6.6–14.9；截图 HUD 显示 12.2/16.2；多数 8–15；见 `v4-logcat-dense-modes.txt` / `-viewer2.txt`）；
  - points：~6.0–17.4 FPS；wire：~11.7–14.8 FPS（截图 HUD 11.7；日志 13.3–14.8）。
  - 这是**低内存 AVD 软件渲染**实测，不代表真机 GPU 性能；未达 30 FPS，优化有限：仅做了索引 VBO（2.82MB）与一次性 VBO 上传，未做 LOD/纹理/分块/Instancing；如实上报。加载后首次 FPS 低（预热/编译），随后上升；FPS 采样窗口 0.8 s。
  - 读取 PSS：`v4-meminfo-api29-denseviewer.txt` / `-final.txt`：`TOTAL 128697 kB`，`Native Heap 83672 kB`，`TOTAL SWAP PSS 145 kB`（查看器运行中）。
- **关键帧采集（EuRoC 回放）** `v4-logcat-replay-capture.txt`：
  - `DENSE_CAPTURE_BEGIN source=replay stride=3 staging=/data/user/0/com.xunjing.slam/cache/dense_capture`
  - `REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=5115 replayFps=23.46 objects=1 yoloRuns=5 yoloDets=3 lowConfRejected=1 cal=euroc_mh01_cam0 mode=speed yolo=on`
  - `EXPORTS dir=map_20261228_115803 points=780 ply=32262 csv=33843`（稀疏 780 点仍在，独立导出）
  - `DENSE_KF_SAVED map=map_20261228_115803 keyframes=37 images_moved=37 failed=0 .../keyframes`
  - `MAP_SAVED_OK id=map_20261228_115803 bytes=186538 objects=1 poses=113 points=780 keyframes=37`
- 落盘验证：`device-run/mono_maps/map_20261228_115803/keyframes/*.jpg` **37 个**（2,393,823 B）；`dense_keyframes.json` 37 条，frame 9..117，`Rwc[9]`、`twc[3]`、`K` 3×3（458.654/457.296/367.215/248.375）、`D[4]`（EuRoC radtan：-0.283408, 0.073959, 0.000194, 1.8e-05；live Mi8SE 5 系数按实际长度）、w=752 h=480、calib `euroc_mh01_cam0`、source `euroc_replay`；`image_rel` 指向真实 JPEG；`map.json.dense` = `{schema:"xunjing.dense_capture.v1", keyframes_staged:37, dense_mesh_on_device:false, pipeline, note}`；`stats.dense_keyframes_captured=37`；`dense_capture_meta.json` 存在。真实关键帧来自内置 EuRoC 回放帧（非合成、非空文件）。
- **重建包 ZIP** `v4-logcat-bundle-export.txt`：
  - `DENSE_BUNDLE_REQUEST map=map_20261228_115803 kf=37` → `DENSE_BUNDLE_EXPORTED ... keyframes=37 bytes=2464374 files=45`
  - `v4-dense_recon_bundle.zip` 2,464,374 B；实际 **46 条目** = 37 `keyframes/*.jpg` + `dense_keyframes.json` + `dense_capture_meta.json` + `map.json` + `map.ply` + `map_points.csv` + `calibration.json` + `calibration_profile_mi8se_cam0.json` + `README_DENSE_RECON.md` + `bundle_manifest.json`（`files=45` 是代码计数不含关键帧/目录口径；以实际 unzip 46 条目为准确认）。
  - 导出成功弹窗截图 `v4-07-bundle-exported-dialog.png`；路径显示 `/storage/emulated/0/Android/data/com.xunjing.slam/files/mono_maps/map_20261228_115803/dense_recon_bundle.zip`。
  - 修复记录：首版 `exportBundle` 对 `dense_keyframes.json` 重复 `putNextEntry` 抛 `ZipException: duplicate entry`；已修正（`v4-logcat-bundle-export.txt` 为修复后成功日志；失败日志见 `v4-logcat-all-api29.txt` 历史片段可忽略）。
- **地图库操作**：`DENSE_DEMO_INSTALLED id=euroc_mh01_dense_installed`（复制到外部 `dense_maps/`，选中外部副本 V/T/P 相同）；点击删除并确认 → `DENSE_MAP_DELETED ... ok=true` → `DENSE_UI_SELECT id=builtin:euroc_mh01_dense`（回退内置，内置未删）；`DENSE_UI_DELETE`。UI dump `v4-ui-23-dense.xml`、`v4-ui-24-delete-dialog.xml`；截图见 `device-run`（由于时间盒未逐张截库操作，日志+UI dump 为证）。
- **ZIP 导入/重开**：代码路径完整（SAF + `importZip` 白名单 + `dense_maps/<id>`）；本次实测验证的是**安装内置副本 → 立即列出/选中/删除 → 回退内置**、**重启模拟器后 map 的 37 张 keyframes / dense_keyframes.json / bundle 仍在**（随后导出成功），以及 `dense_maps/` 每次 `list()` 扫描外部目录的代码路径；SAF ZIP 选择器的端到端点击与外部 dense 副本的跨 App 重启持久化**未单独复测**（如实标注，不冒充实测；`importZip` 尚无设备 logs）。
- **API29 兼容**：target 35 / minSdk 26 的 APK 在 API29 上安装、启动、加载并渲染成功；未见 FATAL/OutOfMemory（最终成功日志 `v4-logcat-all-api29.txt` / `v4-logcat-dense-viewer2.txt` 无 FATAL）。早期 `DenseGLView` 直接缓冲 OOM 已修复（见 §3）。
- **API35 实测**（`xj_api35_x`，Android 15，2048MB，1080×2340）：`bench/xunjing-mono-slam-4.0.0-x86_64-bench.apk` 安装成功；`ON_CREATE v4.0.0-x86_64-bench code=11 first_run=false perm=true`；More → v4 卡片显示 `android libmono_slam 4.0.0`；Dense 页正常（`v4-api35-dense-page.png`，内置真实 DEMO V=42025/T=70735/P=42025）；`DENSE_GEOM_LOADED ... ms=316`、`DENSE_VBO_READY indexed VBO ... gpuBytes=2954230 = 2.82 MB`、`DENSE_3D_LOADED ... load_ms=316`、`DENSE_3D_OPEN ... metaV=42025 metaT=70735 metaP=42025`；实体渲染 **DENSE_3D_FPS fps=57.4/56.9/53.8/53.6/55.9/57.6**（`v4-logcat-api35-viewer.txt`，截图 `v4-08-api35-viewer-solid.png`）；`dumpsys meminfo`：`TOTAL PSS 106587 kB / TOTAL RSS 190928 kB / TOTAL SWAP PSS 11229 kB`（`v4-meminfo-api35-denseviewer.txt`）。**未在 API35 重跑回放关键帧/导出**（关键帧采集与 ZIP 仅在 API29 实测；同一 APK 源码），也未在 API35 重跑 v3 回归。
- **1080×2244 小屏实测（API35）**：`adb shell wm size 1080x2244` → 查看器保持前台并自适应（`Override size: 1080x2244`），实体 mesh 可见、布局未溢出，FPS 53.6–57.6（截图 `v4-09-api35-viewer-small-1080x2244.png`，1080×2244 px）；之后 `wm size reset`。小屏仅在查看器实测；Dense 页/库/导出弹窗的小屏布局未逐页复测（v3.1 曾在 1080×2244 覆盖同框架页面）。

## 6. 测试脚本 / 复现

- 真实资产离线校验（Python，已跑）：`dense.xmesh` magic/version/header/V/T/offsets/长度与 XMSH 文档一致；`dense_mesh.ply` 头与解析器一致；`dense_meta.json` counts 42,025/70,735/42,025；sha 与 `dense_asset/SHA256SUMS.txt` 一致。
- 设备复现（本次实际命令）：`adb install -r benchmark/xunjing-mono-slam-4.0.0-x86_64-bench.apk` → 启动 `MonoSlamActivity` → More → v4 卡片 → 稠密地图 → 打开 3D → 模式/拖拽；`More → 离线回放 EuRoC` → 保存（自动）→ 导出 ZIP；`adb pull` map/keyframes/zip；`uiautomator dump` + `screencap` + `logcat`。
- 自动核验：`scripts/finalize-v4-release.py` → `verification.json`（API 元数据、签名、arm64 ABI、assets 计数/sha、旧 artifacts 不可变、keyframes/ZIP/截图/日志/README 检查）；`SHA256SUMS.txt`；`BUILD_INFO.json`。

## 7. 环境问题与未测 / 诚实限制

- **Windows 主机 commit charge 紧张**（其他进程占 ~38–39 GB / 40.7 GB），API29/35 以 2048MB 启动后被系统杀；经历多次锁清理/重启/wipe/低内存配置。最终成功环境：**单实例 API29，hw.ramSize=1536M，-memory 1536，-no-snapshot，swiftshader_indirect，-cores 2**；期间清 `hardware-qemu.ini.lock`/`multiinstance.lock`。API29 首次启动曾出现 Java 堆仅 ~16MB 的极低内存情境 → 通过 **索引 VBO（2.82MB） + largeHeap=true** 解决渲染 OOM；此次实测 FPS/PSS 应视为**该低内存软件渲染 AVD 的下限**，不是真机性能。
- **未测**：物理 Mi 8 SE / 任何真机（无设备）；arm64 release APK 已 clean 构建、签名/ABI/assets 校验，但**未在 arm64 设备安装运行**（模拟器为 x86_64；bench 包用于 AVD）；API35 未重跑回放关键帧采集/导出与 v3 回归（关键帧/ZIP 实测仅在 API29；API35 实测为安装/启动/Dense 页/GLES 实体/1080×2244 小屏）；1080×2244 仅查看器实测（Dense 页/库/导出弹窗未逐页复测）；live Camera2 关键帧实拍（本次关键帧为 EuRoC 回放真实帧；live 采集路径已实现、未在 AVD 虚拟相机上实测）；SAF 文件选择器导入 ZIP 的点击链路（`importZip` 代码路径在，无端到端设备日志）；外部 dense 副本跨 App 重启持久化未单独复测（`dense_maps/<id>` 为外部文件、`list()` 每次扫描；实测为安装→列出/选中→删除；关键帧/map 跨模拟器重启已实测保留）；host 重建的 GT 精度（无 GT，仅与 780 稀疏 VO 点对齐统计）；mesh 水密/测绘级；实时手机端稠密建图（v4 明确不做）；>65,535 顶点的 uint32/分块路径（未实现）；纹理/彩色（EuRoC 为灰度）；光照/材质/PBR/阴影（仅简单双面 Lambert + 顶点色）；多地图同时并发渲染（单页单资产）。
- **host 重建限制**：单目深度（MiDaS）经 RANSAC 对齐到 VO（无 GT；中位相对误差 8.29%）；TSDF + MC 原型（boundary 11,563、nonmanifold 40）；跨帧尺度不完全一致；动态物体/遮挡/弱纹理导致噪声/孔洞/浮片；相对尺度/无重力/非米制。**host 3.87 s 不是手机端耗时**；手机端只做解析/上传/渲染。
- **任务边界**：task-25 主机 mAP/深度基准不是 Android 性能；task-26 host 重建资产不是手机实时重建；稠密 mesh 与 780 点稀疏地图分开统计/渲染；不使用 780 点冒充稠密；不使用合成/占位资产作为最终 demo（最终资产为 task-26 真实 EuRoC 输出；`build-logs` 中 `selftest_dense` 是解析器自测，不进入 APK/artifacts/README 结果）。
- **旧版本**：v3.1/v3.0/v2.x/v1.x artifacts 与 SHA 未改；v3 功能（混合 YOLO、空间地图/A*/尺度网格、库/3D/重命名/删除、回放）代码保留；v4 仅新增 dense 路径与版本号/入口/捕获钩子。

## 8. 文件清单（artifacts/v4.0.0-dense-recon）

- `xunjing-mono-slam-4.0.0-release.apk`（arm64，68,760,033 B）
- `benchmark/xunjing-mono-slam-4.0.0-x86_64-bench.apk`（102,935,590 B）
- `README_V4_DENSE_RECON.md`、`BUILD_INFO.json`、`verification.json`、`SHA256SUMS.txt`、`EVIDENCE_INDEX.md`
- `device-run/`：截图（dense 页 / 查看器 solid、rotated、points、wire / 导出弹窗）、logcat、UI dump、meminfo、`mono_maps/map_20261228_115803/`（37 真实关键帧 + dense_keyframes.json + map.json + map.ply + CSV + dense_recon_bundle.zip）
- `dense_asset/`：host 真实资产原样副本（xmesh/PLY/points/meta/XMESH_FORMAT/SHA256SUMS/depth_alignment）
- `dense_preview/`：task-26 真实预览（contact_sheet、view_0..3、keyframe_007/063/119、depth_007/063/119）
- `host/`：task-26 `README.md`/`REPORT.md`/`benchmark.json`

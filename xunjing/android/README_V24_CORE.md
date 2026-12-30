# v24.1.0 / code34 — 核心聚焦：APP内 ChArUco 标定 · BA/回环PoseGraph · ikd-Tree在线索引 · Dense v2(RGB/MV/后处理) · 精简 Core

> **v24.1.0/code34 追加（2026-12-30 上午）**：**ikd-Tree 已接入在线单目/VIO 主循环** `mono_slam_jni.cpp`：每帧把真实 `map3d` 的新点增量插入 `MonoVoIkdIndex`（按点 id 去重），`pose_valid` 时做 kNN(k=8) 空间探针，并在 `nativeSlamStatsJson` 输出 `ikd_active/ikd_inserted_total/ikd_insert_ms_total/ikd_knn_queries/ikd_knn_ms_total/ikd_height/ikd_rebuilds`。API35 AVD 239帧回放：**active=3215 inserted=3215；insert总22ms；kNN 235次/7ms；height16；rebuilds412**（`IKD_INDEX` 日志）。仍**未用于重定位/规划/ESDF决策**，仅在线增量索引；现有 BA/地图存储未改。详见 `docs/v24/slam/IKD_ONLINE_INTEGRATION_V24_1.md`。v24.0.0/code33 为上一发布。

**日期**：2026-12-30（跨夜完成）｜**基线**：v23.0.0/code32（`2f1a94f`）｜**核心入口**：`CoreActivity`（唯一 Launcher）
**用户要求**：① APP 内单目+IMU 标定（PC 提供 ChArUco）并保存/自动应用；② 前端跟踪+局部 BA；③ 回环检测+全局 Pose Graph/Sim3；考虑 ikd-Tree 增量建图；⑤ 深度模型升级+更高分辨率+RGB；⑥ 多视/MVS 深度一致；⑦ TSDF/网格后处理（可读性）；最后精简为标定/采集/建图核心 + log/结果地图转发。

> **一句话**：v24 把这些"方法"变成了可安装的 Core APK 并实测：**ChArUco 标定生成的 K/D+R_cam_imu+td 档案被 Stream 自动读取应用**（tbc 未标定，不冒充完整米制 VIO）；**局部 BA 在 VIO 路径真实执行**（API35 239帧回放：58次 BA，342.6ms）；**当前保存地图的回环+Sim3+位姿图后处理**可在 WorldDetail 一键运行（API35 map_fb1：95候选→27验证→11回环，cost 0.2907→0.0641，2.93s）；**稠密新路径**（RGB顶点、MV一致性、bilateral、RANSAC平面吸附、浮片裁剪、v23无点fallback保留）在 API35 无 `map_points` 地图上成功：40/40帧、V23,140/T42,804、25.46s；**DA V2 static518 可选外部模型** host 可跑（未入 APK/未设备验证）；**Core** 只剩标定/采集建图/地图/日志/转发，日志 ZIP 与结果包 ZIP 可系统转发。
> **诚实边界**：回环是**离线后处理**（不回灌实时、不自动改当前地图）；ikd-Tree 已接入在线 VIO 主循环作**增量索引+kNN探针**（v24.1；尚未用于重定位/规划决策）；DA V2 未嵌入/未设备跑；arm64/Mi8SE、API29 v24、真实拍屏/真实手眼、tbc/米制、新稠密GT精度 **均未验证**；稠密后处理是正则化/可读性，不是根本精度修复。

## 1. 交付 / 安装

| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v24-arm64-v8a.apk`（用户 arm64，仅arm64-v8a；**未在物理机运行**） | 163,116,607 | `602cdda6efa939a04761a4477908aaa38483fcc9026b514d5d9472a8b7b1076c` |
| `xunjing-v24-bench-x86_64.apk`（API35 AVD 实测用） | 197,505,140 | `d9dc800fd70c2275a32922a872eabb1942a5b36a84548e79305b0b957b35058b` |
| `xunjing-v24.0.0-arm64.zip`（arm64 APK + 本 README + 标定板） | 见 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |
| `optional_da_v2/depth_anything_v2_small_static518.onnx`（可选外部深度模型，99MB；**不嵌入APK**） | 99,004,206 | `96c9bc32a35f0dc2f50d752c81b0adf951af44e782b41919c061a60d859783ff` |

- 版本 `versionName=24.0.0`, `versionCode=33`；dev signed（同 v21-v23 key）。APK 内嵌最新 `libcharuco_calib.so`、`libmono_slam.so`、`libdense_ondevice.so`（x86/arm64 各自）。
- 运行架构：`CoreActivity` 唯一 MAIN/LAUNCHER；旧类保留但除「兼容：单目扫描」小链接外无主入口。
- 源码/说明：[docs/005-v24-core-calibration-slam-dense.md](<D:/视觉仓储/docs/005-v24-core-calibration-slam-dense.md>)、`docs/v24/{calib,dense,slam,core}/`；报告 `38_v24_核心优化...md`。

## 2. 怎么用（Core 页面）

1. **标定 · ChArUco 单目 + IMU** → `CharucoCalibActivity`
   - PC 打开 **`charuco/charuco_screen_14x8_2560x1440.png`** 全屏（14×8，25mm/18.75mm，DICT_4X4_100；或 A3 10×7 40/30mm 板）。手机后摄拍屏 20–30 个不同角度/距离（覆盖四角），保持整块板清晰；采集期间按 6 轴慢/中速转动手机以激励陀螺仪。
   - 页面有「离线/演示模式」（读 `files/charuco_demo`）供 AVD/排查；实测通过。
   - 保存 `files/calibration/charuco_1_<ts>.json`：K/D/RMS、`R_cam_imu`→`extrinsics.R`（`p_imu=R*p_cam+t`）、`timeshift_s`、bias、QC、`translation_estimated=false`、`t=[0,0,0]` 占位。**t_bc 不估**（单目+屏幕板/陀螺只能观旋转+时偏；需 VIO/米制 body 才能估平移）。
   - 之后 Core 会按**当前后摄 id**显示该档案：`R/td已标 · tbc未标`（不会把 demo_avd/其他相机档案当当前档案；不是"完整校准"）。
2. **采集建图 · VIO / IMU** → `StreamActivity`（极简：实时相机 / 双传感回放 / 停止 / 保存+稠密 / 日志）
   - 自动 `CalibrationProfileStore.evaluate(cameraId)`；匹配 K/D（同相机同纵横比缩放）后：**K/D + R + td 应用**，`trusted=false`、`t=0`、`full=false`、`extOk=true`、`tbcEstimated=false`，日志 `LIVE v24 ... profile=... td=...`。完整 R/t 的旧档案才 full/trusted。
   - live 关键帧现在保存 **I420→彩色 JPEG**（不再强制灰度）；保存后走 `OnDeviceDenseJob` 稠密（v24 新路径）。
   - 引擎 flags=19：局部 BA(w16/e4/i3)+reloc(ORB600/try5/db20/every8)+online feedback。
3. **地图 / 结果** → 统一 World：稀疏/稠密层、点选标注、人员/对象；真实保存地图的 `WorldDetail` 新增「**回环后处理（保存地图·离线实验）**」按钮。
4. **日志诊断** → `LogDiagActivity`；**转发日志包** / **转发最新地图包** 用系统 chooser（FileProvider 临时授权）。
   - 日志包：`xunjing-logs-*.zip`（实测 11,131B / 11 entries）。
   - 最新地图包：`dense_recon_bundle.zip` = keyframes + dense_keyframes.json + map/calib/README（**不含**本机 dense mesh；实测 map_20261229_110651：2,719,454B / 48 files）；chooser 正常，AVD 无 QQ/微信，未实际发送。
5. 小链接「**兼容：单目扫描**」→ 旧 `MonoSlamActivity`（旧 More 里的实验/检测/仓库语义/导航等**不再从 Core 主入口可达**；旧类未删，避免破坏引用）。

## 3. 五项优化的实现与证据（详见 docs/v24/*）

### A. APP 内 ChArUco 单目+IMU 标定（task-79）
- 原生 `charuco_calib`（OpenCV 4.10 objdetect/aruco + calib3d）：14×8 screen/A3 板检测；`calibrateCamera(..., CALIB_FIX_K3)` 求 K/D/RMS（4.10无 calibrateCameraCharuco helper，用 detectBoard→chessboardCorners 等价）；逐帧 solvePnP 得 board↔camera 姿态。
- Java `CharucoCalibActivity`：Camera2 预览+4:3 JPEG（live 优先 1856×1392；demo 1280×960）；离线 `charuco_demo`；`OnDeviceHandEye.estimate`（相机位姿+gyro）→ R_cam_imu/td/bias/QC；QC = RMS≤1px & ≥10帧 & 手眼 pairs≥30/median≤2°/p90≤4°/split≤2°/td_ci≤12ms & 真实时基；不达标 `verified=false`。
- **Host 合成**（带畸变85帧+td=+14ms）：used83, RMS0.584px；K=[1197.80,1197.98,639.28,480.84]（真值1200/1200/640/480）；D≈[-.1174,.032,.0009,-.0008,0]（真值-.12,.04,.0008,-.0006,0）；**R_err 0.248°、td 13.55ms（误差−0.45ms）**、pairs77、split0.28°。
- **API35 AVD**：离线demo 85/85帧 RMS0.2179px、td13.880ms、pairs82、store=FULL；profile `charuco_1_20261229_160852`（camera_id=1, image_size=[1280,960], K≈1198.94/1199.03/640.38/480.78, R=R_CI^T, `translation_estimated=false`）。Core→Stream 自动应用日志（最终 bench）：`CALIB evaluate camera=1 state=FULL matched=1 ...`；`LIVE v24 size=640x480 ... full=false extOk=true tbcEstimated=false profile=charuco_1_20261229_160852.json td=0.013880...`。Core 显示 `R/td已标 · tbc未标` + 真实相机1档案。
- 真实 Camera2 live 路径：预览成功；6s→42 JPEG帧+642行IMU CSV，同 ns 时基；AVD虚拟场景无板→`too_few_charuco_images(0)` 正确失败（不伪造）。
- **未测**：真机/真实拍屏/真实手眼运动、tbc/杠杆臂（不估）、米制/VIO精度。纯屏幕板还可能摩尔纹/反光；优先实物A3哑光板以获得更好内参。

### B. 前端跟踪+局部 BA（task-81）
- 审计确认 Stream flags=19 → `enable_local_ba=true (w16/e4/i3)`、reloc（ORB600/try5/DB20/every8）、online feedback；`mono_vo_engine` tracking 内每4帧调 `runLocalBa()`（w16/e4/i3）；不会被 bit8/4 分支关闭；每帧/累计 stats 输出。
- Host（EuRoC 600帧，同 BA 参数）：`local_ba_runs=136`, `local_ba_total_ms=1158.586`, mean8.519ms, poses585/600（另w24/e2/i4 300帧：143 runs/3622ms）。
- **API35 AVD 最终 bench**（Stream 双传感回放239帧）：`SLAMV2_CONFIG ba=1 (w16/e4/i3) reloc=1 (orb600/try5/db20/every8) ...`；`STATS ... local_ba_runs_total=58, local_ba_ms_total=342.562`；`RETURN frames=239 tracked=235 ready=200 fused=199 depth=30 loops=11 imu=2383 drops=0`。证明 BA 在手机运行路径真实执行（不是只编译）。
- 限制：BA 数学/阈值未改；BA+online feedback 同开交互未与 host 等价复现（AVD 跑通无FATAL）；未做 BA 精度GT对比。

### C. 回环检测 + 全局 Pose Graph/Sim3（task-81）
- 新 `mono_vo_map_loop.h`（header-only）+ JNI `nativeRunMapLoopClosure(mapDir,outDir,minFrameGap)` + `MapLoopPost.runOnSavedMap` + WorldDetail 按钮。
- 流程：ORB → 非相邻候选+同段空间回访门控 → 旧KF ±6邻域局部3D种子 → 新KF PnP-RANSAC+LM → NMS → 跨段 Umeyama Sim3 → 6DoF pose graph GN(Huber+line search) → `corrected_keyframes.json`/`corrected_trajectory_tum.txt`/`maploop_result.json`。
- Host 真实40KF EuRoC clip：95 candidates→22 verified→**10 accepted**；GN8；cost 0.149035→0.031855；≈1.46s；外部GT（仅评估，不进算法）：98/120行重叠，posthoc Sim3 ATE **16.130→14.011mm（−13.1%）**；**小前向clip、body/相机杠杆未建模，不构成仓库/在线/米制ATE声明**。相邻KF做种子曾使GT变差（16.13→18.24mm），已改±6邻域。
- **API35 AVD 最终 bench**（WorldDetail map_fb1 → 回环后处理）：`MAPLOOP_JNI ok kfs=40 cand=95 verified=27 loops=11 opt=1 cost=0.29070->0.06408 runtime_ms=2928.1`；dialog：候选95/验证27/接受11/优化是/cost0.290697→0.064080/GN8/修正轨迹行120；输出 `files/loop_out/map_fb1/`；**不回灌实时/不自动改当前地图**；`online_loop_closure=false, auto_applied_to_live=false, gt_used=false`。
- 缺图/无回访地图：正常返回0回环/optimized=false（不伪造）；合成跨段 revisit Sim3 尺度约−1.4%但GT未改善，不宣称跨段提精度。
- **未做/未测**：在线回环/实时位姿图/自动应用；arm64真机/API29；真实仓库回访序列；仅后处理。

### D. ikd-Tree 增量建图（task-81 + v24.1 接入）
- 新 `mono_vo_ikd_index.h` 包装现有 `third_party/slam/.../ikd_tree.hpp`：insert/insertBatch/eraseById/kNearest/radiusSearch(精确kNN+过滤)/stats/validate。
- Host：真实1565 map points insert0.396ms；kNN k8 200查询11.818ms，结果与暴力完全一致；合成8000增量 insert2.494ms、kNN k10 600查询219ms，erase1200+insert600后仍一致，radius exact，validate通过（随机点 alpha0.75 rebuilds偏多）。
- **v24.1 已接入在线 VIO 主循环**（`mono_slam_jni.cpp`）：每帧新增真实 `map3d` 点增量 `insertBatch` 入 ikd-Tree + kNN(8) 探针；重定位/RESET 清空重建；`nativeSlamStatsJson` 输出上述字段。API35 AVD 回放实测：**ikd_active=3215、inserted_total=3215、insert总22ms、knn_q=235/knn总7ms、height16、rebuilds412**。**尚未用于**重定位候选/规划/ESDF 决策（仍是附加在线空间索引），不替代 BA；线程安全同 ikd（单 VO 线程）；arm64/API29未测。

### E. 深度模型/高分辨率/RGB + 多视一致性 + TSDF后处理（task-80）
- **RGB**：dense 原本就 imread COLOR + 顶点RGB来自TSDF颜色加权；v24 修正 meta/证据：live 关键帧现为彩色I420 JPEG；Isaac RGB 20KF host：`input_has_chroma=true`，**99.7%顶点非灰**；EuRoC replay 灰度仍 R=G=B。
- **更强/高分辨率**：**可选 Depth Anything V2 Small static518**（99MB，Apache-2.0）— 放 `files/models/depth_anything_v2_small_static518.onnx` 时 native 按文件名识别走518输入；否则默认 bundled MiDaS v2.1 small 256。DA加载失败自动回退同目录 MiDaS（meta `model_fallback_used=true`）。**DA不嵌入APK**（默认MiDaS；host 40KF 78.66s vs MiDaS新路径15.59s，手机太慢）。MiDaS 输入384/512尝试失败（ONNX固定256 reshape）——所以"更高分辨率"只能走可选DA V2。**DA V2 AVD/手机未测**。
- **MV 多视一致性**：对齐深度反投影到世界→相邻7帧（gap ±1/2/4）重投影；depth相对差≤12% & RGB差≤45 → support；`support≥2 && support≥conflict`；遮挡忽略；**平均覆盖率<50%自动回退不使用**（并写meta）。
- **后处理**：深度域 bilateral；RANSAC 5平面（世界点采样）→ 射线吸附（阈值≈3%中位深度，最大位移14%中位深度）；连通域浮片裁剪（<50三角）。全部写 `dense_meta.json`（`v24/mv_consistency/bilateral/planes/prune/readability`）。**只是正则化/可读性，不解决单目尺度/位姿/标定，不声称新GT精度**。
- Host（maxDim96, OpenCV4.10,1线程）：
  | case | time | V/T | MV | notes |
  |---|---|---:|---|---|
  | fallback `--legacy` (=v23) | 7.68s | 13,129/23,377 | off | 可复现v23 |
  | fallback 新路径 | 15.59s | 12,135/22,290 | used 53.1% | 5 planes, prune169→8 |
  | normal 新路径 | 18.95s | 18,840/34,553 | 31.95%→auto fallback | prune511→9 |
  | Isaac RGB20KF | 10.64s | 3,908/6,066 | used86.4% | RGB99.7%非灰 |
  | DA V2 40KF | 78.66s | 11,947/21,881 | used74.0% | depth61.14s; optional |
  | bad-DA→MiDaS fallback | 12.90s | 3,908/6,066 | used | model_fallback_used=true |
- **API35 AVD 最终 bench**（map_fb1：0 map_points、40真实关键帧）：`ONDEVICE native start model=...midas_v21_small.onnx ... maxDim=128` → **40/40帧, V=23,140/T=42,804/P=23,140, ms=25,464**（depth11,165/align861/tsdf6,515/mc38）；`map_points_source=fallback_orb_known_pose_triangulation`（v23 fallback: 3046点, 11对, from_json0）；MV used coverage53.25%；planes found5, snapped6,277,887 px；**prune components 565→19**, V27,345→23,140, T47,863→42,804；自动打开 3D（DENSE_3D_OPEN）；无FATAL/OOM。**新路径本身未做GT精度**；
- 未测：DA V2设备、API29/arm64、真实彩色live端到端稠密、prune可能删小物体/平面吸附可能拉歪非平面；Android耗时远超host（25.46s vs host15.6s）。

## 4. 精简 Core（task-82）
- `CoreActivity` 唯一 launcher（实测 `resolve-activity`→CoreActivity）；旧 MonoSlam 无 launcher，仅"兼容：单目扫描"；无旧 More/检测/仓库语义/近场导航/回环DEMO等主入口。
- 状态卡：标定档案（未标定/仅内参/已校准/**R/td已标·tbc未标**，按真实后摄id匹配）、最新含关键帧地图、版本/设备。
- 转发：见 §2；FileProvider 临时授权；AVD chooser 实测（无QQ/微信，未实际发送）。
- AVD SystemUI 截图顶部时钟可能被裁（Core/旧页都出现，非布局问题）。

## 5. 未完成 / 风险（必须看）
1. **arm64/Mi8SE、API29 v24 完全未运行**；只在 API35 x86 AVD 实测；APK arm64 为交叉编译+ABI/库检查。
2. **tbc 未标定**：R/td 仅紧耦合基础；`trusted=false`；不是完整米制 VIO；标定精度仅在合成/演示数据验证，真实拍屏/真实手眼未测；DA V2未设备跑。
3. **回环仅离线后处理**、不自动应用/不在线；只 EuRoC 40KF clip（GT改善13.1%，小样本）与 AVD 演示地图验证；无仓库回访/长轨迹验证。
4. **ikd-Tree 已接入在线 VIO 主循环作增量索引+kNN探针（v24.1）**；尚未用于重定位/规划/ESDF决策；arm64/API29未测。
5. **稠密新路径未GT复评**；MV/bilateral/plane/prune 是启发式；默认新路径在 AVD 25.46s/40KF，比旧慢；prune可能删小物体；无RGB live端到端与DA V2设备证据。
6. BA 精度对比、BA+feedback 交互、海量旧地图迁移/性能、PSS均未系统测。
7. 旧实验页（Studio/Capture/Main/WarehouseSemantic/HomeDetect/DynamicCalib/OnDeviceCalib/Help/旧回环DEMO/旧检测等）仍存在但主入口不可达（Core→兼容→MonoSlam 的旧 More 还可进入）；"去掉"本轮体现为入口收拢，不是删除源码/功能文件。

## 6. 证据
- `xunjing/android/artifacts/v24.0.0-core/`：本 README、verification.json、benchmark logs、device-run 截图/logcat、host summaries、docs/v24 副本。
- `docs/v24/calib/`：README、verification、host、avd profile/log、screens、scripts。
- `docs/v24/dense/`：README_V24_DENSE、verification、host_summary、MODEL_AND_JNI_NOTES。
- `docs/v24/slam/`：README、verification、evidence/{ba,real40,revisit,ikd}、scripts。
- `docs/v24/core/`：README、screenshots、logs、compile log。
- 报告：`视觉仓储_双目惯性SLAM预研/38_v24_核心优化_...md`。

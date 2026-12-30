# v24 核心优化 — APP内单目+IMU标定 / BA·回环PoseGraph·ikd索引 / Dense v2(RGB·MV·后处理) / 精简Core

**日期**：2026-12-30（跨夜）｜**版本**：v24.0.0 / code33｜**基线**：v23.0.0/code32（`2f1a94f`）
**用户要求**：①APP内单目+IMU标定（PC提供ChArUco），保存并自动应用；②前端跟踪+局部BA；③回环检测+全局Pose Graph/Sim3，考虑ikd-Tree增量建图；⑤深度模型升级+更高分辨率+RGB；⑥多视/MVS深度一致；⑦TSDF/网格后处理（可读性）；最后精简手机端为标定/采集/建图核心，保留log与结果地图转发。

**结论（一句话）**：v24 把这些优化落成 **可安装 Core APK 并实测**：ChArUco 标定（K/D + R_cam_imu + td）保存后在采集自动读取；VIO 路径局部 BA 实际运行（AVD 239帧回放 58次/342.6ms）；保存地图的回环+Sim3+位姿图后处理在 AVD WorldDetail 一键跑出 11 loops / cost 0.2907→0.0641 / 2.93s；稠密 v24（RGB顶点、MV一致性、bilateral、RANSAC平面吸附、浮片裁剪，保留 v23 无点fallback）在 AVD 0 map_points 地图成功 40/40帧、V23,140/T42,804、25.46s；Core 精简为标定/采集/地图/日志/转发，日志包与结果地图包可系统分享。**但**：回环是离线后处理（不回灌实时、不自动改图）；ikd-Tree 仅独立索引 host 验证（未接主流程）；DA V2（99MB）仅可选外部模型/host验证、未设备；**arm64/Mi8SE、API29 v24、真实拍屏/手眼、tbc、米制、新稠密GT 精度均未验证**；稠密后处理不等于根本精度修复。

## 0. 交付
- `视觉仓储_手机采集APK/v24.0.0-core/`：
  - `xunjing-v24-arm64-v8a.apk` **163,116,607B** SHA-256 `602cdda6efa939a04761a4477908aaa38483fcc9026b514d5d9472a8b7b1076c`（仅arm64-v8a；**未在真机/arm64运行**）
  - `xunjing-v24-bench-x86_64.apk` **197,505,140B** SHA-256 `d9dc800fd70c2275a32922a872eabb1942a5b36a84548e79305b0b957b35058b`（API35 AVD实测用）
  - `xunjing-v24.0.0-arm64.zip`（arm64 APK+README+PC标定板）、README_V24_CORE.md、verification.json、SHA256SUMS.txt、preview、`optional_da_v2/`（DA V2 99,004,206B SHA `96c9bc32…83ff`，不嵌APK）、`charuco/` PC板
- 源码：`xunjing/android/README_V24_CORE.md`、`docs/v24/{calib,dense,slam,core}/`、`docs/005-v24-core-calibration-slam-dense.md`；artifacts `xunjing/android/artifacts/v24.0.0-core/`。
- 版本：versionName 24.0.0 / code33；dev signed；APK 内 `libcharuco_calib.so`、`libmono_slam.so`、`libdense_ondevice.so` 为最新（x86/arm64各自）。
- PC标定板：`xunjing/calibration/screen_patterns/charuco_screen_14x8_2560x1440.png`（14×8, 25/18.75mm, DICT_4X4_100）或 A3 `boards/charuco_10x7_40mm_A3_300dpi.pdf`（10×7,40/30mm）。

## 1. APP内 ChArUco 单目+IMU 标定（task-79）
**实现**：原生 `libcharuco_calib.so`（OpenCV4.10 objdetect/aruco+calib3d）：14×8/A3板检测 → `calibrateCamera(CALIB_FIX_K3)` 得 K/D/RMS（4.10无 helper，用 detectBoard→chessboardCorners 等价）→ 逐帧 solvePnP 相机轨迹；`CharucoCalibActivity` Camera2 预览+自动采集 JPEG+IMU CSV（同ns时基；live JPEG 4:3；也支持离线 `charuco_demo`）；`OnDeviceHandEye.estimate` 得 R_cam_imu/td/bias/QC；profile 兼容 `CalibrationProfileStore`（`p_imu=R*p_cam+t`；R=R_CI^T；timeshift_s=td/1000）；**t=[0,0,0]占位 + translation_estimated=false**（tbc不估）。
**实测**：
- Host合成：85张1280×960带畸变图，83 used，**RMS0.584px**；K=[1197.80,1197.98,639.28,480.84]（真值1200/1200/640/480）；**R_err0.248°、td13.55ms（真值14ms，差−0.45ms）**、pairs77、split0.28°。
- **API35 AVD**：charuco_demo 85/85帧 **RMS0.2179px, td13.880ms, pairs82, store=FULL**；profile `charuco_1_20261229_160852`（camera_id=1, 1280×960 4:3, K≈1198.94/1199.03/640.38/480.78, R=R_CI^T, tbc未估, timeshift .013880）。**Core→Stream 自动应用（最终bench）**：`CALIB evaluate camera=1 state=FULL matched=1`；`LIVE v24 size=640x480 ... full=false extOk=true tbcEstimated=false profile=charuco_1_20261229_160852.json td=0.013880...`。Core 显示 **`R/td已标 · tbc未标`**（按真实后摄id选档案，不拿demo_avd冒充）。真实 Camera2 live 6s→42JPEG+642行IMU；虚拟场景无板→`too_few_charuco_images(0)`正确失败。
- **未测/限制**：真机/真实拍屏/真实手眼、tbc；屏幕板摩尔纹/反光；R/td仅紧耦合基础，`trusted=false`，不得当米制/导航；DA V2 未设备。
**判断**：① 达成（K/D+R+td 在APP内可标、保存、自动应用；tbc/T6未做须如实）。

## 2. 前端跟踪 + 局部 BA（task-81）
**审计**：Stream `MonoSlamEngine(...,19)`（live/replay都19）→ bit0 local BA w16/e4/i3 + bit1 reloc ORB600/try5/DB20/every8 + bit16 feedback；`mono_vo_engine` tracking 每4帧 `runLocalBa()`；仅 bit8/4 会关BA，19不会；每帧/累计 stats 输出。
**实测**：
- Host（同BA参数 w16/e4/i3，600 EuRoC帧）：**local_ba_runs=136，total 1158.586ms，mean8.519ms**，poses585/600。
- **API35 AVD 最终bench**（Stream双传感回放239帧）：`SLAMV2_CONFIG ba=1 (w16/e4/i3) reloc=1 (orb600/try5/db20/every8)`；`STATS ... local_ba_runs_total=58, local_ba_ms_total=342.562`；`RETURN frames=239 tracked=235 ready=200 fused=199 depth=30 loops=11 imu=2383 drops=0`。
**未做**：BA数学/阈值未改；BA+feedback 同开交互未与host等价复现；无BA精度GT对比；不是新算法；已真实启用并执行。

## 3. 回环 + 全局Pose Graph/Sim3（task-81）
**实现**：`mono_vo_map_loop.h`（header-only；ORB→空间回访门控→±6KF局部3D种子→新KF PnP-RANSAC+LM→NMS→跨段Umeyama Sim3→6DoF pose graph GN Huber/line search）；JNI `nativeRunMapLoopClosure` + `MapLoopPost.runOnSavedMap`；**WorldDetail 新增「回环后处理（保存地图·离线实验）」**。输出 `maploop_result.json/corrected_trajectory_tum.txt/corrected_keyframes.json` 到 `files/loop_out/<mapid>/`。
**实测**：
- Host真实40KF EuRoC clip：95 candidates→22 verified→**10 loops**，GN8，cost **0.149035→0.031855**，1.46s；外部EuRoC GT（仅评估）：98/120行，posthoc Sim3 ATE **16.130→14.011mm（−13.1%）**。小前向clip、body/相机杠杆未建模，**不构成仓库/在线/米制ATE声明**；相邻KF种子曾使GT变差(16.13→18.24mm)，改±6邻域后改善。
- **API35 AVD 最终bench**（WorldDetail map_fb1 点按钮）：`MAPLOOP_JNI ok kfs=40 cand=95 verified=27 loops=11 opt=1 cost=0.29070->0.06408 runtime_ms=2928.1`；dialog：候选95/验证27/接受11/优化是/cost 0.290697→0.064080/GN8/修正120行；**不回灌实时/不自动改图**（result: online_loop_closure=false, auto_applied_to_live=false, gt_used=false）。
- 无回访地图→0 loops/optimized=false（不伪造）；合成跨段revisit：Sim3尺度约−1.4%，但GT未改善，不宣称。
**未做**：在线回环/实时位姿图/自动应用；仓库/长轨迹验证；arm64；ikd未参与。

## 4. ikd-Tree 增量索引（task-81，试验性）
- `mono_vo_ikd_index.h` 包装现有 `ikd_tree.hpp`：insert/erase/kNearest/radiusSearch(精确kNN过滤)/stats/validate。
- Host：真实1565 map points insert0.396ms、kNN k8×200q 11.818ms 与暴力完全一致；合成8000增量insert2.494ms、kNN k10×600q 219ms、erase1200+insert600后一致、radius exact、validate通过（随机点alpha0.75 rebuilds多）。
- **未接入** MonoVoEngine/Stream/ESDF/地图主流程（standalone host）；线程不安全；不能宣称"已用ikd-Tree增量建图"。用户写"考虑ikd-tree方式"——本轮交付索引原型+验证，接入留待下轮。

## 5. 深度模型升级/高分辨率/RGB + MV一致性 + TSDF后处理（task-80）
- **RGB**：live keyframe 现 I420→彩色 JPEG；dense仍 imread COLOR/顶点RGB；Isaac RGB20KF host `chroma=true, 99.7%顶点非灰`；EuRoC灰度 R=G=B；meta/README修正旧"灰度"误写。
- **可选 DA V2 Small static518**（99MB Apache-2.0）：外部 `files/models/depth_anything_v2_small_static518.onnx` 存在则按文件名走518输入；否则 bundled MiDaS 256。DA加载失败回退同目录MiDaS并 `model_fallback_used=true`。**不嵌APK**（host 40KF 78.66s vs MiDaS新路径15.59s）；MiDaS 384/512固定256 reshape失败。**DA未在AVD/手机测**。
- **MV**：aligned depth 反投影→相邻±1/2/4 frames 重投影；depth≤12% & RGB≤45=支持；support≥2且≥conflict；平均覆盖率<50%自动回退（meta标记）。
- **后处理**：深度域bilateral + RANSAC 5平面射线吸附 + <50三角连通域裁剪；写 `v24/mv_consistency/bilateral/planes/prune/readability`。**只正则化/可读性，不解决尺度/位姿/标定，不宣称新GT精度。**
- Host(maxDim96)：legacy v23=7.68s V13129/T23377；新路径 fallback=15.59s V12135/T22290（MV53.1% used,5planes,prune169→8）；normal=18.95s V18840/T34553（MV31.95%→auto fallback）；Isaac RGB20=10.64s V3908/T6066；DA V2=78.66s V11947/T21881；bad-DA→MiDaS fallback成功。
- **API35 AVD 最终bench（map_fb1 0 map_points,40真实KF）**：40/40帧，**V23,140 / T42,804 / P23,140，25,464ms**（depth11165/align861/tsdf6515/mc38）；`map_points_source=fallback_orb_known_pose_triangulation`（3046点/11对/from_json0）；**MV used 53.25%**；**planes 5, snapped 6,277,887 px**；**prune 565→19 comps, V27345→23140, T47863→42804**；自动打开3D；无FATAL/OOM。
- 未做：v24新路径GT复评；DA设备；arm64/API29；真实彩色live端到端；prune可能删小物体、平面吸附可能拉歪非平面；AVD 25.46s 明显慢于host。

## 6. 精简 Core + 日志/结果地图转发（task-82）
- `CoreActivity` 唯一 MAIN/LAUNCHER（实测 resolve→CoreActivity，query 1 found）；**主界面只有**：状态卡（标定/最新地图/版本设备）、01 标定 ChArUco 单目+IMU、02 采集建图 VIO/IMU、03 地图/结果、04 日志诊断、转发最新地图包/日志包、小链接「兼容：单目扫描」。
- 旧 `MonoSlamActivity` 无launcher（仍可从兼容链接进旧More）；Studio/Capture/Main/WarehouseSemantic/HomeDetect/DynamicCalib/OnDeviceCalib/Help/旧回环DEMO等无Core主入口；**旧类未删除**（入口收拢，不是删源码）。
- 三态标定显示实测（空/仅K-D/完整R-t档案），v24另加第四态 **R/td已标·tbc未标**；按真实后摄id匹配。
- 转发实测：日志ZIP 11,131B/11 entries；最新地图包 `dense_recon_bundle.zip` 2,719,454B/48 files（keyframes+dense_keyframes+map/calib/README，**不含dense mesh**）；FileProvider content URI + ACTION_SEND chooser 正常；AVD无QQ/微信→未实际发送。
- AVD SystemUI顶部时钟偶发裁切（旧页也如此，非布局问题）。
- 未测：arm64/Mi8SE、API29、无地图/存储满/取消、大包、实际QQ微信。

## 7. 未完成/未验证（下轮候选）
1. **arm64/Mi8SE 真机、API29 v24** 完全未运行；仅 API35 x86 AVD。
2. **tbc 平移标定**未做（单目+板+陀螺不可观）；真实拍屏/真实手眼未测；完整米制VIO/导航不做宣称。
3. **在线回环/自动应用**未做；目前是离线后处理；需真实仓库回访/长轨迹验证。
4. **ikd-Tree 接入主流程**未做；仅 standalone host。
5. Dense v24 未 GT 复评；DA V2未设备；默认仍MiDaS256；新路径在AVD较慢；RGB live端到端未验。
6. 旧实验页源码仍在；如果"去掉"需删除/禁用旧组件与旧More（本轮先入口收拢）。
7. 无 BA 精度对比、PSS/热/长稳测试。

## 8. 验收对照
| 用户项 | 本轮状态 |
|---|---|
| ①APP内 ChArUco 单目+IMU 标定/保存/自动应用 | **达成** K/D+R_cam_imu+td；tbc未估；真实拍屏/真机未测 |
| ②前端跟踪+局部BA | **已启用并AVD实测执行**（58 runs/239帧）；BA精度未对比 |
| ③回环+全局PoseGraph/Sim3 | **保存地图离线后处理达成并AVD实测**（11 loops）；在线/自动应用未做 |
| ikd-Tree 增量建图 | **索引原型host验证**；未接主流程 |
| ⑤深度模型升级/高分辨率/RGB | RGB链路/证据；可选DA V2 host；默认MiDaS256；DA未设备； |
| ⑥多视/MVS一致性 | **已集成+自动回退+AVD使用(53.25%)**；无GT精度结论 |
| ⑦TSDF/网格后处理可读性 | **bilateral+5平面吸附+prune已集成+AVD实测**；可读性非精度 |
| 精简App + log/地图转发 | **Core唯一入口+转发实测**；旧类保留/兼容入口 |

**本轮 v24 状态：核心链路已落地并 API35 实测；诚实边界如上，不称完整 SLAM/米制/产品级。**

## 9. v24.1 追加（2026-12-30 上午）：ikd-Tree 接入在线 VIO 主循环

- `mono_slam_jni.cpp` 的 `EngineHandle` 增加 `MonoVoIkdIndex ikd`：每帧从真实 `MonoVoOutput.map3d` 按点 id 去重，把新点 **insertBatch 增量插入 ikd-Tree**；`pose_valid` 时以当前相机位置做 **kNN(k=8) 空间探针**；RESET/重定位清空重建；`nativeSlamStatsJson` 新增 `ikd_enabled/ikd_active/ikd_inserted_total/ikd_insert_ms_total/ikd_knn_queries/ikd_knn_ms_total/ikd_height/ikd_rebuilds/ikd_last_batch`。CMake 仅给 `mono_slam` 加 `third_party/slam/include`。
- **API35 AVD v24.1 bench（24.1.0-x86_64-bench, code34）** Stream 双传感回放：`IKD_INDEX frame=238 active=3215 inserted=3215 batch=9 insert_ms_total=22 knn_q=235 knn_ms_total=7 height=16 rebuilds=412`；`STATS` 尾部 `"ikd_enabled":true,"ikd_active":3215,"ikd_inserted_total":3215,"ikd_insert_ms_total":22,"ikd_knn_queries":235,"ikd_knn_ms_total":7,"ikd_height":16,"ikd_rebuilds":412`；`RETURN frames=239 tracked=235 fused=199 loops=11`。3215 与 VIO 地图真实 landmark 数一致。
- **定位**：ikd 现在是真实在线增量地图点索引（不是只 host 测试）；但**尚未用于重定位候选/规划/ESDF 决策**，也不替代 BA/原地图存储；rebuilds 多为 alpha 平衡重建（设计内）；arm64/API29未测。现有 BA/回环/稠密逻辑未改。
- 版本文档：`docs/v24/slam/IKD_ONLINE_INTEGRATION_V24_1.md`；日志：`xunjing/android/build-logs/v24/device-run/08-ikd-stream-logcat*.txt`。

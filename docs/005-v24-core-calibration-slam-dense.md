# 005 — v24 核心聚焦：单目+IMU标定 / BA·回环·Sim3·ikd-Tree / 深度·MVS·后处理 / 精简APP

日期：2026-12-29（深夜）｜基线：v23.0.0/code32（commit `2f1a94f`）
用户要求：① APP 内单目+IMU 标定（PC 提供 ChArUco），保存并在后续采集自动读取应用；② 前端跟踪+局部 BA；③ 回环检测+全局 Pose Graph/Sim3；考虑 ikd-Tree 增量建图；④ 更强深度模型/更高分辨率/RGB；⑤ 多视/MVS 深度一致性；⑥ TSDF/网格后处理（可读性，不冒称根本精度）；最后精简手机端：保留标定、采集、建图核心，保留 log 与结果地图转发，其余入口收拢。

> 说明：这是**分阶段交付**。本轮先交核心可运行闭环与实测；每项在 `verification.json` / 报告里标注「已完成并实测 / 已实现未设备验证 / 仅设计或未完成」。不得把 host 结果/演示当设备结果，不得把相对尺度当米制。

## 1. 目标架构（v24 Core）

```
CoreActivity（唯一 Launcher，精简）
 ├─ 标定：CharucoCalibActivity
 │    ├─ 采集：Camera2 帧 + IMU（同一 elapsedRealtime 时基）
 │    ├─ 原生 ChArUco 检测/内参标定（K,D,RMS） + PnP 相机轨迹
 │    ├─ OnDeviceHandEye：R_cam_imu、td、gyro bias、QC
 │    ├─ 保存 calibration/<profile>.json（兼容 CalibrationProfileStore schema）
 │    └─ 离线demo模式（app files/charuco_demo：帧+IMU，用于AVD验证）
 ├─ 采集建图：
 │    ├─ VIO（Camera+IMU）→ StreamActivity：K/D/R/td 自动读取档案；RGB关键帧；保存→稠密
 │    └─ 兼容单目扫描 → MonoSlamActivity（旧稳定路径；不再作为 Launcher）
 ├─ 地图/结果：WorldActivity（v22 统一 World；地图卡/图层/点选标注/人员/回环层）
 ├─ 日志诊断：LogDiagActivity
 └─ 转发：日志 ZIP / 最新地图结果包 ZIP（FileProvider + ACTION_SEND）
```

**自动应用规则（StreamActivity v24）**：`CalibrationProfileStore.evaluate(cameraId)` 选最新/最优档案；K/D 匹配当前分辨率与相机 id 后应用；若档案有合法 `p_imu=R*p_cam+t` R、R_cam_imu、td 且 `translation_estimated=false`（ChArUco 旋转/时差标定，平移未估）→ **K/D/R/td 作为紧耦合基础应用**；`trusted=false`（不能当完整米制 VIO 用于导航），`t=0`；`quality`/日志明确 `ChArUco R/td·tbc未标定·试算`。`translation_estimated=true` 且完整时才是 full/trusted。

## 2. 工作包

### A. APP 内 ChArUco 单目+IMU 标定（calib-v24, task-79）
- PC 板：`xunjing/calibration/screen_patterns/charuco_screen_14x8_2560x1440.png`（14×8，25mm/18.75mm，DICT_4X4_100）或 A3 10×7 40/30mm（既有 boards）。
- 原生：`charuco_jni.cpp`（OpenCV objdetect/aruco charuco_detector + calib3d）— `calibrateCameraCharuco` 得 K/D/RMS；`solvePnP` 得每帧 T_wc（board→camera 的逆）；返回 JSON。
- Java：`CharucoCalibActivity` 采集 Camera2 帧（约640×480）+IMU，>=15–25有效帧；离线 demo 模式；调用 `OnDeviceHandEye.estimate` 得 R_cam_imu/td/bias/QC；保存 profile。
- 诚实边界：**t_bc 不估**（单目+屏幕板加速度二次差分不可靠；需 VIO/米制 body/双面标定）；`translation_estimated=false`；R/td/intrinsics 仅在有足够运动和QC时 verified；AVD/合成验证不等于真机/真实板。

### B. Dense v24（dense-v24, task-80）
- RGB：live keyframe I420→彩色 JPEG（root 已改 Stream 采集）；dense引擎以彩色图生成RGB顶点/PLY；重放EuRoC灰度保持 R=G=B。
- 深度模型/分辨率：优先 Depth Anything V2 Small ONNX（OpenCV DNN）；否则 MiDaS 更高输入分辨率；旧MiDaS 256回退不破坏。
- 多视一致性（MVS）：aligned depth 相邻帧重投影 depth≤12% + photo≤45，support≥2；EuRoC覆盖过低自动回退并标记。
- 后处理：bilateral / 法向-RANSAC 平面吸附 / 连通域浮片裁剪；只声称「可读性/经验后处理」，不冒称根本精度；meta 记录开关/覆盖/平面数/裁剪。
- Host 回归 + 设备（若时间）；两个 ABI 重新编译部署；旧 v23 dense fallback 保留。

### C. 前端 BA / 回环 PoseGraph-Sim3 / ikd-Tree（slam-v24, task-81）
- 局部BA：审计 Stream flags=19 → mono_vo enable_local_ba/reloc/feedback 实际路径与日志；如未生效修复；证据。
- 回环：当前保存地图可用（keyframes+ORB/PnP验证+Sim3+pose graph）；输出 corrected trajectory/keyframes + loop summary；离线后处理，不冒称在线/实时。
- ikd-Tree：利用已有 `third_party/slam/.../ikd_tree.hpp` 的增量索引（map points/occupancy insert/kNN），给出测试；是否接主流程如实。
- 若某项本轮未达：明确写「未完成/仅原型」，不宣传。

### D. Core UI + 转发（core-v24, task-82）
- CoreActivity 唯一 Launcher；只保留标定/采集建图/地图/日志/转发；旧页无入口；`MonoSlamActivity` 保留兼容链接/非Launcher。
- 转发：日志 ZIP（LogExporter）＋最新有 keyframes 地图 bundle ZIP（DenseMapStore.exportBundle）；ACTION_SEND + FileProvider。
- 旧 Activity 类不删除（避免大范围破坏），只收拢入口；文档列明不可达旧页。

## 3. 验收 / 验证
- Host：ChArUco 合成数据恢复 K/RMS/R/td；dense 旧路径无回归；SLAM BA/loop/ikd host 数据；Core 无 host。
- AVD API35 x86_64：CoreActivity 新入口/转发 chooser；CharucoCalibActivity 离线demo→profile；Stream 自动读取新profile日志；dense 新功能（如果可用）；logcat无FATAL。
- 诚实：API29/arm64真机/真实 ChArUco 板/真实运动IMU标定、在线回环、MVS在真机上的收益未测则明确。
- 版本 v24.0.0 / code33；arm64 clean + x86 bench；交付目录/artifacts/docs/report/commit/release。

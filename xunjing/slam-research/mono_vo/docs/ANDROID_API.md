# mono_vo — Android / JNI 集成约定（给 android-build, task-18）

> 版本：API **2.2.0**（2026-12-29；task-49 新增 **跨段 loop DB 记录 + 离线回环验证/PnP·Sim3/Sim3 位姿图**（实验，默认 OFF，离线后处理，未在线/未 Android）；task-43 = 地图持久化 + 跨会话/旧图重定位；旧默认路径不变）。
> **v8（task-49）请阅读 [`ANDROID_V8_LOOP_CLOSURE.md`](ANDROID_V8_LOOP_CLOSURE.md)**：`enable_loop_closure`/`--loop-closure 1`/`saveLoopDB`（只记录 loop DB，不改 VO）；回环验证+Sim3+位姿图在离线 `scripts/loop_closure_euroc.py`；**不要宣称在线闭环/Android v8**；host EuRoC600 闭环后 whole ATE 146.9→40.8 mm（Sim3-only 38.0 mm，位姿图非全面占优）；默认 OFF、风险与未来集成建议见 v8 文档。
> **v9（task-53）请阅读 [`ANDROID_V9_LOOP_CLOSURE_CPP.md`](ANDROID_V9_LOOP_CLOSURE_CPP.md)**：回环后处理已移植为 **C++17 库/CLI**（`include/mono_vo_loop_closure.h`、`src/mono_vo_loop_closure.cpp`、`mono_vo_loopclosure_cli`；API `monoVoRunLoopClosureFiles(...)`），host EuRoC600 完整复现 27 loops/ATE 40.82 mm（C++ vs Python 轨迹差 max 1.27e-5 m）；**仍是离线后处理、引擎未改（无在线闭环）、未 Android v9 构建/实测**；Android 可加载 host 600 loop DB 在后台线程验证（25.4 s/600 帧、RSS 26 MB）；默认 OFF。
> **v11（task-57）请阅读 [`ANDROID_V11_DYNCAP_TRAJ.md`](ANDROID_V11_DYNCAP_TRAJ.md)**：动态采集合成夹具（800 帧 640×480@20fps）host 轨迹：`mono_vo_cli --dataset dyncap`；**必须用 meta K（fx 390.34/fy 457.30/cx 312.52/cy 248.38 + D），不要 assumed 560；不要 stride2**；host metaK 789/800 poses（98.6%、0 reset）但 rotOA median 4.60°/hand-eye R_err 4.34° vs ORB 0.378°/0.204° → **手眼 R/td 主路径仍 ORB；mono_vo 仅 coarse fallback**；TUM=`timestamp_ns tx ty tz qx qy qz qw`、T_wc、仅 TRACKING；Android v11 未实测。
> **v7（task-43）请阅读 [`ANDROID_V7_MAP_PERSISTENCE.md`](ANDROID_V7_MAP_PERSISTENCE.md)**：`saveMap/loadMap/relocalizeFromMap`、prior 自动重定位（INITIALIZING/LOST）、13 个新统计字段（HDR 48 保持 + nativeSlamStatsJson）、地图只当前段/默认阈值警示/回环仅探针未接入；**Android v7.0.0/code16 已由 android-build 在 API35 AVD 实测（force-stop 新进程加载 prior → 帧 0 重定位成功 → 120/120 tracking、0 reset；无 GT、非真机；见 V7 文档 §6）**。
> **v6（task-36）请阅读 [`ANDROID_V6_SLAM_V2.md`](ANDROID_V6_SLAM_V2.md)**：新依赖（Eigen header-only + OpenCV features2d）、`monoVoPresetEurocSlam()/IsaacSlam()`、BA/reloc 配置项、新增 20 个统计字段（建议 HDR 48→68）、耗时与限制（回环/持久化未实现；未达 SLAM 级）。
> **v5（task-30）请同时阅读 [`ANDROID_V5_DYNAMIC_MASK.md`](ANDROID_V5_DYNAMIC_MASK.md)**：新增 `MonoVoDynamicBox`、`process(gray,ts,boxes)`、`process(gray,ts,mask)`、`monoVoIsDynamicCocoClass()`、`segment_id`/`resetAnchors()`，以及 JNI/Java 参考补丁与建议的 HDR=48 布局。
> 源码状态：**可编译；Isaac P0 与 EuRoC MH01（600 帧 + 全序列）已实测**；完整实测见 `../REPORT.md`。
> 公开头文件：`include/mono_vo_engine.h`（唯一需要给 JNI 看的头文件）；实现：`src/mono_vo_engine.cpp`。

## 1. 复制清单（只需 2 个文件）

复制到 `xunjing/android/app/src/main/cpp/mono_vo/`：
```
mono_vo_engine.h      <-- 本仓库 mono_vo/include/mono_vo_engine.h
mono_vo_engine.cpp    <-- 本仓库 mono_vo/src/mono_vo_engine.cpp
```
- 头文件里 `#include "mono_vo_engine.h"`，把该目录加入 include path 即可。
- **不需要** Eigen、不需要 `mono_vo_cli`/`tools/`/`scripts/`（那是 host 评测用）。
- 依赖 OpenCV 模块：**core, imgproc, calib3d, video**（KLT 在 `video/tracking.hpp`；`imgcodecs` 只有 host CLI 用）。
  不用 features2d、不用 ximgproc、不用 calib3d 的 fisheye、不用 file I/O、无 POSIX、无线程、无 IMU/Sensor 读取、无全局可变状态。
- C++17；只用标准库 + OpenCV；没有异常逃出 `process()`（非法输入返回 `ERROR` 状态）。
- **线程/可重入约定**：一个 `MonoVoEngine` 实例在**同一线程**顺序调用 `process()`；实例之间不共享可变状态，可各自在不同线程。
  不是线程安全的并发调用；不要在 `process()` 期间从另一线程调 `reset()`/`config()` 之外的成员。
- 内存：引擎内部只有 2D 轨迹、3D 路标（数千级）与少量临时 vector；FOV 特征默认 320–400；地图默认上限无硬限制但实际百–数千级。

CMake 片段（示例）：
```cmake
add_library(xunjing_mono_vo STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/mono_vo/mono_vo_engine.cpp)
target_include_directories(xunjing_mono_vo PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/mono_vo)
target_link_libraries(xunjing_mono_vo PUBLIC ${OpenCV_LIBS})   # core imgproc calib3d video
```

## 2. API 契约（C++）

```cpp
#include "mono_vo_engine.h"
using namespace xunjing::mono_vo;

// 推荐：直接用与 host CLI 相同的 preset（native 默认 = CLI 默认 = 报告结果）
MonoVoConfig cfg = monoVoPresetEuroc();   // EuRoC MH01 cam0: 752x480 + 原始 K/D
// 或 MonoVoConfig cfg = monoVoPresetIsaac();  // Isaac P0 cam0: 640x480, D 为空
// 也可手工填 cfg.camera = {width,height,fx,fy,cx,cy,dist_coeffs} 并覆盖其它字段

MonoVoEngine engine(cfg);              // 校验配置；非法配置抛 std::invalid_argument
MonoVoOutput out = engine.process(gray, ts_ns);   // gray: CV_8UC1, width x height; ts_ns: int64
if (out.pose_valid) { /* out.R_wc[9] row-major, out.t_wc[3] */ }
// engine.reset();  // 清空会话（地图/轨迹/计数/世界系），下一次 process 重新初始化
```
- `process()` 同步执行，返回结构体（无 JSON）。
- 错误输入（empty / 非 CV_8UC1 / 尺寸不符 / 内部 OpenCV 异常）→ `state = ERROR`、`pose_valid=false`、`message` 说明；不抛异常，下一帧可继续。
- 配置字段很多但都有默认值；**必须**填 `camera`；host 用的两套 preset 见 §5。

### 2.1 状态机（`MonoVoState : int`，`monoVoStateName()` 给字符串）

| 值 | enum | 含义 | `pose_valid` |
|---|---|---|---|
| 0 | `Initializing` | 两视图初始化中（含首次 + reset 之后） | false |
| 1 | `Tracking` | PnP 成功，位姿可信 | **true** |
| 2 | `Lost` | 本帧 PnP/跟踪失败；保留轨迹，下一帧重试 | false（返回上次有效位姿） |
| 3 | `Reset` | **仅触发自动重置的那一帧**：清地图、重开初始化 | false |
| 4 | `Error` | 非法输入/内部错误；`message` 说明 | false |

- 自动重置：连续 `max_lost_frames`（默认 3）帧 LOST → 该帧返回 `Reset` 并 `stats.reset_this_frame=true`、`stats.resets_total++`；下一帧起 `Initializing`。
- `out.initialized`：会话首次两视图初始化成功后为 true（自动 reset 后仍 true，因为会话曾初始化过；判断当前是否跟踪请看 `state==Tracking` / `pose_valid`）。
- `features2d` / `features2d_undistorted` / `feature_*` 在 `Initializing` 时是参考帧/当前跟踪点；`Tracking` 时是当前帧 live tracks；`Lost` 时是幸存轨迹；`Reset` 时是新初始化参考帧特征。

### 2.2 位姿约定（**T_wc**）

```
p_world = R_wc * p_cam + t_wc
```
- `out.R_wc[9]`：**row-major 3×3 相机→世界旋转**；`out.t_wc[3]`：相机中心在世界系的位置。
- 若你需要 `T_cw`：`R_cw = R_wc^T`，`t_cw = -R_wc^T * t_wc`（`p_cam = R_cw p_world + t_cw`）。
- **仅当 `out.pose_valid == true`（state==Tracking）时使用**；其它状态 `R_wc/t_wc` 保留上一次有效位姿（没有则为 identity/0），便于丢跟时保持显示，但不要当新测量。
- 世界系：本次初始化参考帧的相机坐标系（`T_wc = I` 在参考帧）。**单目尺度任意**：两视图 `recoverPose` 的平移为单位向量 → **初始化两帧相机中心距离 = 1.0 world unit**。不是米！需要绝对尺度/公制请另行标定（后续可与 IMU/已知基线/轮速融合）。
- **reset 后**：新世界系与新尺度（新两视图基线=1）；轨迹有跳变，`stats.reset_this_frame` / `resets_total` 可识别。跨 reset 画轨迹前请分段。

### 2.3 输出（每帧，`MonoVoOutput`）

| 字段 | 类型 | 说明 |
|---|---|---|
| `state` / `pose_valid` | enum / bool | 见上 |
| `R_wc[9]` / `t_wc[3]` | `std::array<double>` | T_wc，row-major；仅 Tracking 可信 |
| `frame_index` | int | 0-based（错误输入帧不消耗索引；自动 reset 不重置） |
| `timestamp_ns` | int64 | 原样回传 `process` 的时间戳；引擎不做动态/GT 比较 |
| `features2d` | `vector<cv::Point2f>` | **原始输入图**像素坐标（若你传的是 640×480 帧，就是 640×480 坐标；带畸变时已按原始 D 反投影回原图坐标） |
| `features2d_undistorted` | `vector<cv::Point2f>` | 去畸变针孔坐标（内部几何坐标；D 为空时与 `features2d` 相同） |
| `feature_track_ids` | `vector<int>` | 2D 轨迹持久 id（段内唯一） |
| `feature_landmark_ids` | `vector<int>` | 对应 3D 点 id；未入图（尚无 3D）为 **-1** |
| `feature_has_landmark` | `vector<unsigned char>` | 是否已有 3D（0/1） |
| `feature_age_frames` | `vector<int>` | 该 2D 轨迹已跟踪帧数 |
| `map3d` | `vector<MonoVoPoint3D>` | 3D 地图点子集：`{id, x,y,z (float), observations, created_frame}`；世界系、任意尺度。默认上限 `max_map_points_output=256`（确定性等距抽样）；`stats.map_points` 是完整数量；要全量设 0 |
| `camera` | `MonoVoCamera` | 配置的内参/畸变回显（原始输入模型） |
| `geometry_K[9]` | `std::array<double>` | 内部去畸变后实际用的 K（row-major；与 `camera.fx..cy` 相同，因去畸变保持同一 K/朝向；仅当 D 为空/全零时与输入模型完全一致） |
| `stats` | `MonoVoFrameStats` | 见下 |
| `message` | `std::string` | 仅 Error/自动 reset 时填；正常帧通常空 |

`stats` 关键字段：`klt_survived`、`tracked_features`、`tracked_with_landmark`、`pnp_correspondences`、`pnp_inliers`、`new_features`、`new_landmarks`、`map_points`、`init_attempt_frames`、`total_init_frames`、`first_tracking_frame`、`resets_total`、`init_restarts_total`、`reset_this_frame`、`lost_this_frame`、`reproj_rmse_px`、`reproj_median_px`、`init_parallax_px`、`init_tri_angle_deg`、`process_ms`、`track_ms`、`pnp_ms`、`triangulation_ms`。
- 特征/点输出上限：`max_features_output=600`（≤0 全量）；`max_map_points_output=256`（≤0 全量）。
- 建议 JNI 每帧打包：`int state, int poseValid, float[9] R, float[3] t, int frame, long ts, int tracked, int mapped, int inl, int mapCount, float reprojRmse, float procMs, ...`；2D/3D 用 float[] 扁平数组（每点 2/5 个 float）+ 可选 id/age 数组；如需可读 JSON 只在 Java 层打包。

### 2.4 初始化需要什么（给 Android 的预期管理）

两视图初始化：从 reset/首帧起顺序 KLT 跟踪参考帧特征 → 当 **中位特征位移 ≥ `init_min_median_disparity_px`**（Isaac preset 15 px、EuRoC 18 px）时，
对该参考帧与当前帧做 `findEssentialMat(RANSAC)` + `recoverPose` + `triangulatePoints`；要求
inlier 比例 ≥0.5、好三角化点 ≥60、**中位三角化角 ≥ `init_min_tri_angle_deg`**（Isaac 3.0°、EuRoC 2.5°）。
- 相机静止或纯旋转 → 永远不初始化（保持 `INITIALIZING`，每 `init_max_frames=80` 帧重启参考帧，`init_restarts_total++`）；**这是正确行为**，Android 虚拟相机若没有平移视差，不会进入 TRACKING。可调低阈值（见 §5）但不建议低于 8 px / 1.5°。
- 初始化帧数/耗时（最终 preset）：Isaac P0（前 0.5 s 静止 + 慢速前进 1.26 m/4.95 s）`first_tracking_frame = 36`（t=1.80 s，36 帧 INITIALIZING，之后 64 帧 TRACKING、0 reset；host 平均 ~8 ms/帧）。EuRoC MH01（前 600 帧）：`first_tracking_frame = 4`（t≈0.15 s，4 帧 INITIALIZING）；详见 `../REPORT.md`。
- 若需要更快初始化：降低 `init_min_median_disparity_px`（如 10–12）、`init_min_tri_angle_deg`（如 2.0）、`init_min_points`（如 40）；代价是初始地图精度/稳定性下降。若需要更稳：提高阈值，等更多视差。
- 数据建议：**EuRoC MH01 离线回放用原始 752×480 + EuRoC K/D**（引擎内部去畸变；D 非空时 features2d 为原始 752×480 像素坐标，features2d_undistorted 为去畸变坐标）。若压到 640×480，需提供该分辨率下重新标定的 K/D（不能直接套 752×480 的 K/D；非等比缩放会改变畸变模型）。
- EuRoC 路径：`datasets/Euroc/MH_01_easy/mav0/cam0/data.csv`（每行 `timestamp_ns,filename`，图像在 `cam0/data/`，20 Hz，共 3682 帧，约 182 s）；前 600 帧 = 30 s。解码用任意方式交给 C++ 的 `cv::Mat` 即可；本引擎不读文件。
- 虚拟相机场景无足够视差时：可在 UI 明确显示 `INITIALIZING` + `init_attempt_frames` / `init_parallax_px` 以便判断；或改用 EuRoC 离线回放验证 TRACKING 管线。真实相机采集请做平移/旋转；纯原地旋转不会初始化。

### 2.5 reset() 语义

- `engine.reset()`：清空地图、2D 轨迹、位姿、所有计数（`frame_index` 从 0 重计、`resets_total=0`、`initialized=false`），世界系重新随意；配置不变。线程亲和（同一线程调用）。
- 自动 reset（LOST 连续过多）**不**清会话统计（`resets_total` 递增；`first_tracking_frame` 保留）；世界系/尺度重置（新基线=1）。
- `process()` 的帧索引在自动 reset 后继续递增；错误输入帧不递增。

## 3. 建议的 JNI 适配（android-build 自定，示例）

```cpp
// NativeBridge: long nativeCreate(float fx,float fy,float cx,float cy,int w,int h,float[] dist,int preset)
//   -> new MonoVoEngine(cfg) (pointer cast to jlong)
// float[] / JSON-free: nativeProcess(long h, byte[] gray/*w*h row-major*/, long tsNs, float[] poseOut9, ...)
//   -> cv::Mat gray(h, w, CV_8UC1, buf)  (clone or wrap; engine doesn't keep input pointer)
//   -> MonoVoOutput out = engine->process(gray, tsNs);
//   -> fill caller arrays: state, poseValid, R[9], t[3], tracked, mapped, inlier, mapCount, ...
//      and flat float[] for features2d (u,v,*id,*lmId,*age) / map3d (x,y,z,*id,*obs)
// void nativeReset(long h); void nativeDestroy(long h);
```
- 注意 `cv::Mat` 构造只是包裹 `byte[]` 内存；`process` 内部不会保留 `gray` 引用（只保留内部去畸变/拷贝后的 `prev_gray`，当 D 为空时 `prev_gray = gray` 会持有 cv::Mat 共享引用——请确保传入的 DirectByteBuffer/数组在 `process` 返回前有效；JNI `GetByteArrayRegion` 拷进 `std::vector<uint8_t>` 再 `cv::Mat(w,h,CV_8UC1,data).clone()` 最稳，或 `new cv::Mat(...)` 由 C++ 持有 copy）。
- 若你在 Java 层直接打包 JSON 给 UI：`monoVoStateName` 可用；字段名参考本文件。
- 不要同时在相机线程之外调 `reset()`；如从 UI 点“重置”，请 post 到同一 HandlerThread。

## 4. Host 实测（截至本文件写入；完整见 `../REPORT.md`）

| 数据（host OpenCV 4.2, g++9.4, WSL） | 状态 | TRACKING 帧 | 初始化 | 平均 ms/帧 | 备注 |
|---|---|---|---:|---:|---|
| Isaac P0 cam0，100 帧 640×480 | 已跑通 | **64/100**（首 TRACKING=frame 36） | 36 帧（t=1.80 s） | 6.1–9.0 ms | 0 reset；Sim3 ATE **4.2 mm**、terminal 1.0 mm、姿态 0.42°；RPE1s 12.0 mm/0.19° |
| EuRoC MH01 cam0，600 帧 752×480 | 已跑通 | **556/600（92.7%）**，首 TRACKING=frame 4，resets=2 | 4 帧（t≈0.15 s） | **10.9–15.5 ms**（三次运行） | 整段跨 2 reset Sim3 ATE 146.9 mm；连续段 4..282（279 帧）ATE 45.2 mm；336..599 段 ATE 2.5 mm 但是静止尾段（不可当精度成就）；详见 REPORT |
| EuRoC MH01 全序列，3682 帧 182 s | 已跑通 | **3624/3682（98.4%）**；移动段 3008/3053=98.5%；resets=3；首 TRACKING=frame 4 | 4 帧 | **13.5 ms** | 整段跨 3 reset Sim3 ATE 1.55 m；最长连续段 1083..2855（1773 帧, 88.6 s, GT 53.4 m）ATE **0.927 m**、RPE1s 0.179 m/1.33°；平均地图 10.9k、峰值 24.3k 点 → 长跑内存/耗时注意；详见 REPORT §5.2 |

> 模拟器 640×480 20Hz 可达性预估：Isaac 640×480 host 平均 ~9 ms/帧（无 SGBM，比 stereo_vo 的 ~80 ms/帧轻约 9×）。
> 最终 preset host 实测：Isaac 6.1–9.0 ms/帧、EuRoC 600 10.9–15.5 ms/帧（三次运行）、全序列 13.5 ms/帧（去畸变 + KLT 占主要；均无 SGBM）。
> 模拟器 ARM 转译经验系数 ~6×（来自 task-13 stereo VO 46.8 s vs host ~7 s）→ 预计 ~50–95 ms/帧量级；是否满足 20Hz（50 ms）视具体设备/模拟器而定（**不保证**；以实际仪器为准，勿当承诺）。
> EuRoC 752×480 的实测 ms 见 REPORT。

## 5. Preset（host CLI 内置；Android 可按同一套填 `MonoVoConfig`）

**统一入口（推荐）**：`MonoVoConfig cfg = monoVoPresetIsaac();` 或 `monoVoPresetEuroc();`
host CLI 的 `--dataset isaac|euroc` 直接调用这两个函数；Android 调同一个函数即可保证 native 默认与 host 实测一致（见头文件声明注释）。
可用 CLI flags（仅 host 调参/消融用）覆盖单个字段，如 `--fb-thresh --klt-win --max-lost --init-min-disparity --init-min-angle --init-min-points --tri-angle --tri-reproj --tri-anchor-gap --target-features --max-new --pnp-reproj --keep-reproj`。

- **Isaac preset（`monoVoPresetIsaac`）**：640×480, fx=fy=480, cx=320, cy=240, D 空；`target_features=320, quality=0.03, min_distance=10, klt_win=31, klt_levels=4, fb_thresh_px=5.0, max_new=120, pnp_reproj=2.5, keep_reproj=3.5, init_min_median_disparity_px=10, init_min_tri_angle_deg=2.0, init_min_points=40, init_min_tracked=40, init_max_frames=80, tri_min_angle_deg=2.0, tri_max_reproj_px=2.5, tri_max_anchor_age=60, max_lost_frames=5`。
- **EuRoC preset（`monoVoPresetEuroc`）**：752×480, K/D 来自 cam0/sensor.yaml；`target_features=400, quality=0.03, min_distance=10, klt_win=41, klt_levels=4, fb_thresh_px=25.0, max_new=150, pnp_reproj=3.0, keep_reproj=5.0, init_min_median_disparity_px=18, init_min_tri_angle_deg=2.5, init_min_points=60, init_min_tracked=40, init_max_frames=80, tri_min_angle_deg=2.0, tri_max_reproj_px=3.0, tri_max_anchor_age=80, max_lost_frames=5`。
- 这两组是数据集配置（由图像噪声/运动特性决定，**不用 GT**）；其它默认见头文件 `MonoVoConfig` 注释。注意 `MonoVoConfig` 结构体自身的默认值是保守基础默认，不是 EuRoC 调优 preset——请用 preset 函数。

## 6. 已知限制（给集成决策）

1. 这是**纯单目 VO**：无 IMU、无 VIO、无闭环/重定位、无 BA；长序列会漂移/尺度漂移，丢跟后自动 reset 造成轨迹跳变与尺度重置。
2. 初始化需要足够平移视差；静止/纯旋转/弱纹理不初始化；Isaac 这种慢速前进序列初始化较晚（frame 47）。
3. 路标由锚帧+当前帧三角化后固定（无 BA/局部优化）；长时尺度/位姿漂移只能靠 reset 或后续加 BA/回环。
4. EuRoC 手持快动下 PnP/跟踪稳定性见 REPORT；当前 host 结果为实验性，不代表实时/真机/真实仓库性能。
5. 输出数组有上限（`max_features_output/max_map_points_output`）；地图全量用 `stats.map_points`。
6. OpenCV 版本差异（host 4.2 vs Android 4.10）会导致数值差异，和 stereo VO 一样属正常；同一份源码需在 Android 重新实测。

---
维护者：iekf-visual（task-15）；任何 API 变动会提升 `kMonoVoApiVersion*` 并在本文件记录。

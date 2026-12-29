# 寻径·单目 SLAM v2.0.0｜实时相机 YUV → 自研 C++ 单目 VO → GLES 叠加/PiP/3D + 异步 YOLO 语义地图

> **交付**：`xunjing/android` v2.0.0（versionCode **6**），新默认 Launcher **`MonoSlamActivity`「寻径·单目SLAM」**；纯单目、**主流程不使用 IMU**；保留 v1.0 Studio「标定与采集」、v0.4 经典采集、v0.3 旧 SLAM 入口。
> **范围**：实时 Camera2 YUV→灰度→自研 `mono_vo`（iekf-visual）→ 透明 GLES 叠加（特征/地图点/PiP 轨迹点云对象 XYZ 视锥）+ 可旋转 3D 地图视图 + 异步 YOLO（semantic-dev，OpenCV DNN，YOLOv8n-320）+ 语义对象关联/点云着色 + `mono_maps/<id>/map.json` 保存、地图库、离线加载；**模拟器实测**。
> **诚实边界**：**仅模拟器实测，物理 Mi 8 SE / OPPO Reno10 未测**；模拟器虚拟相机无平移视差 → live 只能 `INITIALIZING`；**≥20 Hz 位姿目标在模拟器未达到**（回放 1.7–1.8 Hz；live 位姿 0 Hz）；host `mono_vo` 10.9–15.5 ms/帧仅作参考，不能当手机性能。语义地图仅接受 1 个 person 对象（4 次命中）+17 个语义点；YOLO 在 EuRoC 灰度有误检/漏检且 COCO-80 无仓库类，**不宣称准确语义结果**。详见 §9/§10。

---

## 0. 最终产物

| 产物 | 大小 | SHA-256 |
|---|---:|---|
| [`artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk`](artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk) | 42,183,707 B (≈42.2 MB) | `7fe09b21ba97ca7b51fc8675e80dabfabbf5da2825c01b40b428807d099b5151` |
| [`artifacts/v2.0.0-mono-slam/libmono_slam.so`](artifacts/v2.0.0-mono-slam/libmono_slam.so)（新库，从 APK 提取） | 167,232 B | `01643ef4e5d12723c94f53a03cd6f91d811998786144e679b942754f14154c78` |
| [`artifacts/v2.0.0-mono-slam/libxunjing_slam.so`](artifacts/v2.0.0-mono-slam/libxunjing_slam.so)（旧 lib，v2.0.0 元数据重编） | 415,312 B | `b7cdb48b104e28b9f63b44b0a3eb09fe9e3e2982c46282c0639a29c0988d8353` |
| [`BUILD_INFO.json`](artifacts/v2.0.0-mono-slam/BUILD_INFO.json) / [`verification.json`](artifacts/v2.0.0-mono-slam/verification.json) | — | **144 项校验全 PASS**；构建/设备/限制/逐条结果 |
| [`device-run/`](artifacts/v2.0.0-mono-slam/device-run/) | 70 文件 | 30 张 PNG 截图、UI dump、logcat、最终/历史地图、回放/实测日志、`EVIDENCE_INDEX.md`、`RUN_NOTES.md`、SHA256SUMS |
| `licenses/` | — | 语义模型 AGPL-3.0/归属、semantic_mvp 报告、mono_vo 报告/Android API 文档 |
| 本报告 + 校验脚本 | — | `README_MONO_SLAM_V2.md`、`scripts/finalize-mono-slam-release.py`、`scripts/build-studio-release.ps1` 沿用 |

- 包名 `com.xunjing.slam`；`versionName 2.0.0` / `versionCode 6`；minSdk 26 / targetSdk 35 / compileSdk 35；仅 `arm64-v8a`。
- 签名：与 v0.1–v1.0 **同一 dev 证书**（`6bbbad21…2d707`），apksigner v2+v3、zipalign `-P 16` 通过；本地 dev-only 自签名。
- 权限：**仍仅** `CAMERA`（运行时）+ `HIGH_SAMPLING_RATE_SENSORS`（保留给旧 v1 Studio 采集页；**MonoSLAM 主流程从不使用 IMU/传感器**）；无 INTERNET/存储/位置/麦克风/QUERY_ALL_PACKAGES。
- APK 组成：v1 资源/旧库 + 新 `libmono_slam.so`（167 KB）+ OpenCV 4.10 `libopencv_java4.so` 20.9 MB + `libc++_shared.so` + **YOLOv8n-320 ONNX 12.69 MB** + **EuRoC 真实回放 120 帧 7.8 MB** + 标定/样例图。
- 旧 v0.1–v1.0 artifacts/报告 **未改**，关键哈希 + SHA256SUMS（含 v1.0 device-run 139 项）逐项复核通过。
- **最终 clean build**：`gradle --no-daemon --max-workers=2 clean :app:assembleRelease`（模拟器已停）**BUILD SUCCESSFUL in 44s** → 上述 `7fe09b21…`。功能实测（live/回放/YOLO/地图库）在 clean 之前的同源码增量构建（build-1..7）上完成；clean APK 随后安装到模拟器并冒烟成功（`Success`、冷启动 1.7 s、live 相机+VO+YOLO 运行、`SLAM_PAUSE frames=161`、无 FATAL；`logcat-clean-live-smoke.txt`、`screenshot-30-clean-apk-live.png`）。

---

## 1. 用户界面与流程（延续 v1 暗色高端风格，更简洁）

**单屏主界面（不滚动，重要操作始终可见）**：应用内暗色渐变 + `Theme.XunjingStudio`；紧凑顶栏（光圈标识、`寻径·单目 SLAM`、`PURE MONOCULAR · NO IMU · v2.0.0`、`更多 · 诊断`）；**状态 Hero**（大号 `IDLE / INITIALIZING / TRACKING / LOST / PAUSED / OFFLINE DONE / ERROR` + 中文 badge + 情境说明 + 6 个统计盒：**位姿输出 Hz、VO 延迟 ms、VO 帧率 fps、特征点、地图点、GLES 渲染 fps**）；**弹性预览槽**（live 3:4 竖屏；回放 752×480 横屏；自动适配 1080×2244/2340 高度）；**YOLO/内参 strip**；**固定底部两行按钮**：`开始 SLAM/暂停 SLAM/继续/返回实时/停止回放`、`重置地图`、`保存地图`、`地图库`、`3D 视图`、`标定与采集`。
- **首次引导**：首次启动在预览槽显示暗色指南卡（纯单目/无 IMU/相对尺度/初始化需缓慢移动、YOLO/地图说明、隐私、旧入口），按钮 `知道了，开始体验` → 清除引导并请求 CAMERA；「更多 → 重新显示首次引导」可重看。
- **权限**：真实系统 CAMERA 对话框 → 允许后自动枚举/打开；拒绝/永久拒绝深色解释对话框（重新请求/系统设置）；权限卡带状态与按钮；恢复后自动继续。
- **预览 Hero**：Camera2 `TextureView`（live，竖屏正向）+ **透明 GLES 叠加**（`SlamGlOverlayView`：绿/琥珀 2D 跟踪特征、白/语义色 3D 地图点投影；右下 **PiP 世界系 3D**：轨迹青线、点云、语义点、对象中心/包围盒、RGB 点状世界轴、琥珀视锥点；自转）；**Canvas HUD**（YOLO 2D 框、中/英类别+置信度；PiP 边框/标签）；顶/底 HUD 胶囊（`CAM 1 · YUV 640×480`、`VO x fps · GL y fps`、`● STATE · 特征 · 点`）。
- **更多 · 诊断 / 测试**（全屏面板，打开时隐藏预览与 GL 以保证稳定/可自动化）：YOLO 卡（模型/阈值/延迟拆解/运行/检出/最近类别/吞吐估计；`YOLO 测试图 · bus.jpg`、`zidane.jpg`；切换框叠加；`阈值 conf 0.35 · 对象入库门槛 ≥0.45（低于仅参考框）`）；语义对象卡（当前对象列表/关联/置信度）；VO 统计/保存卡（帧/TRACKING 率/位姿/平均耗时/延迟/VO FPS/位姿 Hz/GLES/初始化诊断/保存路径/`保存当前地图`/`重新加载最近地图`）；相机·内参卡（相机 Spinner、分析/预览尺寸、可用 YUV/预览尺寸、K/D、来源/告警、切换 Mi8SE/模拟器调试内参、刷新相机）；离线回放卡（说明+按钮+状态）；诊断卡（引擎版本/配置、标定、YUV/线程、非目标、假设/限制）；旧入口卡（`标定与采集 · Studio v1.0`、`经典采集页 (v0.4)`、`旧版 SLAM (v0.3)`、重看引导）。
- **地图库**（`MonoMapLibraryActivity`）：`重新加载最近地图`、`刷新列表`、计数/目录；卡片显示名称、保存时间、对象数、地图点数、轨迹位姿、帧数、时长、文件大小、识别类别、标定；按钮 `打开 3D 地图`、`重命名`、`删除`（真删目录+确认框）；空状态。
- **3D 地图视图**（`MonoMapViewActivity`）：全屏 GLES，拖动旋转/双指缩放/自动旋转/重置视角/放大缩小；轨迹、白地图点、语义色点、对象 3D 线框+中心、Canvas 对象标签（防重叠堆叠）、**点状 RGB 世界轴 X红/Y绿/Z蓝**、琥珀**相机视锥**（顶点+四角点+线）；顶部名称/对象·点·语义点·轨迹·时长/标定/相对尺度/来源/`3D 渲染 FPS`；底部图例与按钮；离线从 `mono_maps/<id>/map.json` 或 live 快照加载。
- 状态/错误恢复：相机打开失败/断开会提示并可回 More 刷新相机；VO `LOST` 自动重试、连续丢失自动重置（`RESET` 后新世界/尺度）、可手动 `重置地图`；YOLO 失败/未就绪只显示状态、SLAM 继续；无网络依赖。
- **小屏**：布局使用 `weight` 弹性预览 + 固定底栏 + WindowInsets；模拟器 **1080×2340** 实测；**1080×2244 未单独 `wm size` 验证、物理 Mi8SE 未测**（v1 已测 2244，可作参考；见 §10）。

---

## 2. 纯单目 / 不使用 IMU 的落实与审计

- `MonoSlamActivity` 主流程 **不 import/不调用 `SensorManager`、`ImuCapture`、`SensorEvent`、`registerListener`、`SENSOR_DELAY`、`TYPE_*`**：校验脚本对 15 个 mono Java 文件**剥离注释/字符串后**做静态扫描（0 命中），`MonoSlamActivity` 有 `PURE_MONOCULAR` 日志与说明；map JSON `camera.imu_used=false`、notes `PURE MONOCULAR, IMU-FREE`。
- `mono_slam_jni.cpp` / `mono_vo` / `yolo_detector` 无传感器/IMU 调用；native 只接收灰度帧、时间戳（仅透传）与 K/D。
- `StudioActivity`（v1 标定与采集）、`CaptureActivity`（v0.4 经典）及其 `ImuCapture` **仍保留**用于旧采集功能；`HIGH_SAMPLING_RATE_SENSORS` 仅为旧采集保留，Mono 主流程不注册传感器、不读 IMU CSV。`ImuCapture` 类存在但仅被 Studio/Capture 引用（源码扫描确认 mono 文件 0 引用）。
- 相机输入：`ImageFormat.YUV_420_888`，`ImageReader` 监听 → `extractGray` 复制 **Y 平面**（raw 传感器方向，**不旋转**，按 rowStride/pixelStride 兼容）→ JNI；时间戳用真实 `Image.getTimestamp()`；**无 JPEG 拍照后处理**（Mono 流程无 `TEMPLATE_STILL_CAPTURE`/`JPEG_ORIENTATION`）；`TEMPLATE_PREVIEW` 重复请求同时输出预览 Surface + YUV ImageReader；`CONTROL_AE_MODE_ON`、AF continuous（若支持）、目标 30fps（可用时）。
- 预览正向由 `TextureView` 显示；叠加坐标用显式 raw→view 映射（sensorOrientation=90：`dx=(H-1-y)/H*Vw, dy=x/W*Vh`）；实测绿点落在场景角点，证明映射正确（`screenshot-05`）。回放模式 raw 横屏直接显示（orient=-1）。

---

## 3. 相机、内参与分析分辨率

- **严格按 YUV_420_888 可用列表选分析尺寸**（不用 JPEG size 列表）：优先 `640×480`，否则 `960×720`，再否则最近 4:3（打 warn），再回退最近 aspect；`preview` 从 `SurfaceTexture` 输出列表选 `1280×960`/`1920×1440` 4:3，否则最大 ≤1920×1440 4:3，否则回退。
- 模拟器 `CameraCatalog` 枚举 1 个可用 ID `1`（后置 LEVEL_3，35.7mm eq，2.6MP，评分 1365）；YUV 可用：`160x120 320x240 640x480 1280x720 1856x1392 176x144 1024x768` → 选 **分析 640×480**；预览无 1280×960/1920×1440 → 选最大 4:3 **1856×1392**。`sensorOrientation=90`。
- **MI8SE cam0 内参（raw 4032×3024 K/D）**按 `u'=(u+0.5)*sx-0.5, sx=w/4032; v'…sy=h/3024; fx'=fx*sx; fy'=fy*sy; cx'=(cx+0.5)*sx-0.5; cy'=(cy+0.5)*sy-0.5` 缩放；实测 640×480：`fx=456.64561636694015, fy=456.8227100216819, cx=317.87359565721346, cy=240.06072102205587`（与 lead 提供值一致；`logcat-clean-live-smoke.txt` 记录）；`D=[0.1783306956,-0.8158527948,-0.0002680012,0.0010934807,1.0515157610]` 原样传给 mono_vo（内部去畸变）。`calibration_profile_mi8se_cam0.json` 打入 assets，profile id `mi8se_cam0_20261228_134634_raw_v1`。
- 非 640×480 时按实际 w/h 重算（公式一致）并打印 `ANALYSIS_SIZE_NON_PREFERRED` 警告；若选择的相机/尺寸无法匹配，仍能运行（用缩放后 K），Hero strip/More 显示来源与告警。
- **调试内参**：More → `切换内参：Mi 8 SE / 模拟器调试`（默认 Mi 8 SE；模拟器调试用 Camera2 出厂焦距/传感器物理尺寸估算、D 空，`is_mi8se_cam0=false`，UI 明确 amber 告警；**非标定**；持久化 prefs）。离线回放固定使用 EuRoC 自身 K/D（不改用 MI8SE K；UI/notes 明示）。
- 相机错误/超时/断开/无 YUV 均有提示并可恢复；相机切换/刷新走同一枚举/重开路径（模拟器仅 1 相机，多摄切换未触发）。

---

## 4. 自研 C++ 单目 VO 集成（`xunjing/slam-research/mono_vo`，task-15）

- vendored 源：`mono_vo_engine.h` + `mono_vo_engine.cpp`（sha 与上游一致，API **1.1.0**；无 IMU/无文件 IO/无线程/Eigen-free；OpenCV core/imgproc/calib3d/video），编译进新库 **`libmono_slam.so`**（未改旧 lib 源逻辑，旧 JNI 保留；旧 lib 仅版本元数据变 2.0.0）。
- JNI：`MonoSlamEngine.nativeCreate(w,h,fx,fy,cx,cy,dist,preset)` / `nativeProcess(handle, gray[], tsNs, out[])` / `nativeReset` / `nativeDestroy` / `nativeEngineInfo`；`out` 为 **float[] 二进制包**（40-float header + 最多 600×5 2D 点 + 600×6 3D 点；无每帧 JSON/字符串；`processFrame` 同步调用，独立相机 HandlerThread；UI 只读快照）。
  - header：state(0 INIT/1 TRACKING/2 LOST/3 RESET/4 ERROR)、poseValid、initialized、frameIndex、resets、initRestarts、firstTrackingFrame、kltSurvived、tracked、trackedWithLandmark、pnpCorr、pnpInliers、newFeatures、newLandmarks、mapPoints、initAttempt、totalInit、reprojRmse/median、initParallax、initTriAngle、processMs/trackMs/pnpMs/triMs、n2d、n3d、errorCode、**R_wc[9]（camera→world row-major）**、**t_wc[3]**；2D：u,v,trackId,landmarkId(-1 无),age；3D：x,y,z,id,observations,createdFrame。
- **位姿约定**：`T_wc`（相机→世界）：`p_world = R_wc · p_cam + t_wc`；世界=首个初始化参考相机系（该处 T_wc=I）；**单目相对尺度**（初始化两帧相机中心距离=1 世界单位；非米制）。非 TRACKING 帧的 pose 是历史值，不作为新测量（`poseValid` 仅 TRACKING=true 才消费）。**auto-reset 改变世界系/尺度**（轨迹分段；由 `resets`/timeline/notes 说明）。
- 配置：live 用 Android 调参（同算法：target 300、klt_win 21、levels 3、fb 5px、max_new 120、PnP RANSAC 150、init_min_points 30、init_min_tracked 20、init_disparity 9px、tri 2°/2.5px、max_lost 5；为 640×480 手机低纹理/短基线更宽容，源码注释明示）；回放用上游最终 **`monoVoPresetEuroc()`**（klt_win 41、fb 25、target 400、max_lost 5、init 18px/2.5°、60 点等）。Isaac preset 未用。
- **初始化行为**：需视差（平移/旋转产生足够位移/三角化角）；静止或纯旋转停在 INITIALIZING（正确）。状态显示 `initAttempt/initRestarts/parallax` 诊断（More 卡）；`LOST` 连续 3/5 帧自动 reset 重新初始化；可手动 `重置地图`；TRACKING 下每帧 PnP 输出位姿；无 BA/回环（长漂移，§9）。
- HOST 参考（iekf-visual 官方实测，**非 Android/非手机**）：EuRoC MH01 全 3682 帧 TRACKING **3624/3682=98.4%**，first frame 4，resets 3，平均 **13.5 ms/帧**（中位 13.0）；前 600 帧 92.7%，10.9–15.5 ms/帧；Isaac P0 100 帧 64%，6.1–9.0 ms/帧。**Android 模拟器实测见 §7/§8——慢约 40×，不能套用 host 数字。**

---

## 5. GLES 渲染与 3D 视图

- **live 叠加**：`SlamGlOverlayView`（`GLSurfaceView`，`RGBA8888` translucent、`setZOrderOnTop(true)`、`RENDERMODE_WHEN_DIRTY` + Activity 32 ms `requestRender` 脉冲；无持续渲染时便于无障碍/uiautomator）。透明 GL 表面叠在 `TextureView` 上；Canvas `SlamHudView` + HUD `TextView` 为窗口层（GL 透明区域透出；实测 HUD/标签/框可见）。**2D 特征**：绿（未映射）/琥珀（已映射 landmark）；**3D 地图点**：白/语义色（`classColor` 稳定调色板）投影到 raw 像素→view；**PiP**：深色底 scope 清屏，`OrbitCamera` 适配场景（中心=轨迹中位与对象中心中位混合；半径=地图点距离中位/轨迹对象范围；剔除远点），绘制轨迹青线、点云、语义点、对象中心/线框、点状 RGB 世界轴、琥珀视锥；自动缓慢旋转。
- **3D 视图**：`MonoMapViewActivity` + `MonoMapGLView`（opaque GL）：全屏 3D 轨道（拖动）、双指缩放、自动旋转开关、重置、+/−；世界轴/视锥/对象标签与框；`OrbitCamera` 同时按横纵视场适配（竖屏窄，避免对象/标签出屏）；`MonoMapViewActivity` 每 250 ms 重绘 Canvas 标签并防重叠堆叠。**世界轴/视锥**因 GLES `glLineWidth` 常被限制为 1px，另用**点状采样**（每轴 9 点带颜色、尺寸渐增；视锥顶点+四角点）确保可见（`screenshot-19`：绿Y/红X/蓝Z 点线 + 视锥；`screenshot-26` 最终地图）。
- **渲染 FPS 实测**：live 叠加 GLES **25–39 fps**；3D 全屏 **52–57 fps**（模拟器）。VO 帧率与 GL 渲染解耦（叠加在独立 GL 线程；主 UI ticker 350 ms 刷新统计；回放时 GL 仍独立）。
- 3D 地图框架：初版按全体点 88 百分位导致点云过小且竖屏横向裁剪；已改为稳健边界 + 双轴 fit + 远点裁剪 + 标签堆叠 + 点状轴/视锥（详见 `RUN_NOTES.md`）。

---

## 6. YOLO 语义检测、异步与语义对象

- **模型/代码**：`yolov8n-320.onnx`（Ultralytics YOLOv8n，12,693,522 B，sha256 `dba1a590…`，AGPL-3.0）打进 `assets/mono/`；运行时复制到 `files/mono/` 由 OpenCV DNN 加载；`xunjing::semantic::YoloDetector`（semantic-dev task-17）源码 vendored 到 `cpp/semantic/`（sha 与上游一致；支持 YOLOv8/11 输出 [1,84,N]，letterbox 320、NMS、COCO-80 中英文标签）。`MonoYolo` JNI（`libmono_slam.so`）：`nativeCreate(model,inputSize,conf=0.35,iou=0.45,threads=1,max_det=50)`、`nativeDetectI420`（live 彩色 YUV→I420→BGR）、`nativeDetectFile`（回放/测试图 imread）、`nativeDetectGray`、`nativeLabelEn/Zh`。
- **异步不阻塞 VO**：独立单线程 `yoloExec`；live 每 8 个相机帧（且 GPU/executor 空闲）提交一帧彩色 I420；回放每 10 帧提交该真实帧文件；提交时**冻结**当前位姿/地图点快照（`YoloJob`），结果返回后用该帧快照做关联（不是结果到达时的新位姿）→ 不阻塞 VO；检测失败/模型缺失只更新状态与日志，SLAM 继续。
- **阈值**：**conf 0.35**（按 semantic-dev clean val P/R 建议 0.30–0.35，工程选择）；IoU 0.45；max 50；**对象入库门槛 score ≥ 0.45**（新建对象），低于 0.45 的框仅作参考叠加/可更新已入库同 IoU 对象，否则计入 `low_confidence_rejected` 并被拒绝进入对象/语义点（见 §8 本次重跑）。UI 明示该规则。
- **2D 框**：`SlamHudView` 在预览上画 YOLO 框（四角按 raw→view 映射，随传感器朝向旋转）、`中文 · English 置信度` 标签；`YOLO 测试图` 对话框用 `YoloTestView` 在原图画框+标签（实测截图 `screenshot-29`：person 0.846 / bus 0.836 / person 0.753 / person 0.687；`totalMs 244.3`，pre 9.4 / DNN 234.2 / post 0.7 ms，810×1080）。
- **语义对象关联（Java，在 YOLO 线程用快照）**：用该帧 pose + 标定（含畸变 5 系数 `MonoCalibration.projectWorld`）把快照地图点投影到 raw 像素；落在框内（2px 容差）且 z>0 的 3D 点为关联点；≥3 点 → `association=box_3d_points`，center=逐轴中位，bbox=min/max，`confidence=min(0.93, 0.35+0.35·score+0.10·min(1,npts/40))`；无点 → 框中心射线（`pixelRay` 迭代去畸变）× 可见地图点中位深度（`ray_median_depth`，conf 0.42）或 1.0 相对单位（`ray_default_depth`，conf 0.28），明确标记。对象按类别+IoU（≥0.3 最佳）匹配，累计 hits/point_ids/首末帧；新点标语义类别色 → `semantic_points`。
- **语义地图内容**：`map_points[]`（可带 semantic_class*）、`semantic_points[]`（xyz/class/color）、`objects[]`（id/classes/score/confidence/association/center/bbox_min/max/num_points/hits/point_ids/first·last frame/ts/color/label/last_screen_bbox）— 详见 §8 最终地图与 `BUILD_INFO`。

---

## 7. 模拟器实测（Android Emulator 36.5.10 / AVD xj_api35_x / Android 15 API 35 / x86_64 + libndk_translation）

环境：headless WHPX；back camera ID 1（emulated，1856×1392，LEVEL_3，35.7mm eq，sensorOrient 90）；Goldfish；arm64-v8a APK 经 libndk_translation 运行。**全部为模拟器；物理 Mi8SE 未测。**

### 7.1 Live 相机（真实 YUV → 灰度 → mono_vo，真实逐帧）
1. 首次启动：引导 → 系统 CAMERA 框 → “While using the app” → 授权 → 枚举 ID1 → `CAMERA_CONFIG analysis=640x480 preview=1856x1392` → `CAMERA_READY` → 预览 + HUD（`screenshot-03`）。
2. `开始 SLAM` → `ENGINE_READY ... mono_vo 1.1.0` → **真实逐帧处理**：clean APK 冒烟 `MONO_FRAME frame 0..149`、`INITIALIZING`、`tracked=34`、`parallaxPx=0.0`、`initFrames` 到 80 重启（`initRestarts=4`）；**tracked 34、mapped 0、map 0、poseValid=false、pose 0.0 Hz**。原因：模拟器虚拟相机场景静态（无平移视差）→ 引擎按设计停在 INITIALIZING（不是崩溃/不是假数据）；重启/切换后最多 80 帧重启参考。
3. 性能：VO 平均 ~31–85 ms/帧 → 窗口 VO FPS **14.1–19.2**（典型 17–19）；GLES 叠加 **25–39 fps**；YOLO live 真实异步运行（每 8 帧，0 检出——虚拟场景无 COCO 对象；单次 **0.46–0.97 s**）；`SLAM_PAUSE`（clean 冒烟 frames=161, poses=0）；`暂停`后保留预览（`screenshot-06`）。
4. 结果：**live 未产生位姿/地图**（无视差）；**≥20Hz 未达**；live 仅验证真实帧处理、状态机、UI/GLES/HUD/暂停/重置/权限/稳定性/内存。`INITIALIZING` 是正确状态。**不宣称 live 已 TRACKING。**

### 7.2 离线回放（真实 EuRoC MH01 cam0 前 120 帧，同一 JNI VO/YOLO/GLES/语义/地图管线）
- 数据：`xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0` 前 120 帧（真实灰度，752×480，原始 20Hz 时间戳，JPEG q84 压缩）；EuRoC K/D；内置 assets 并复制到 files；UI/notes 明示“离线回放/EuRoC 标定，非 Mi8 SE 实拍”。
- **最终回放**（`logcat-replay-final2.txt`，`screenshot-22/23`）：
  - 首个 TRACKING **frame 4**（parallax 26.08px）；`processed=120`，**TRACKING 116/120（96.7%）**，`poses=116`，0 LOST，0 resets；随后每帧 TRACKING（采样日志 `tracked=400`、`mapped 200-290`、`inliers 180-260`、`reproj≈1.1-2.0px`、`map 157→1657`）。
  - 耗时：`elapsedMs=71623`（71.6 s）→ **1.68 fps ≈ 位姿 1.7–1.8 Hz**；`avg_vo_ms=564.68`；**未达 20 Hz**（模拟器 libndk 转译下，EuRoC preset 去畸变+KLT 41 窗口/400 特征极慢；host 同引擎 10.9–15.5 ms/帧仅参考；手机未测）。
  - GLES：24.7–29.7 fps；YOLO：`runs=12`、`dets=6`、`lowConfRejected=2`；**objects=1**（人/person，0.6724，4 hits，frames 9–59，24 点，conf 0.6078）。
  - 自动保存 `map_20261228_071151`（156,329 B；116 轨迹位姿、13 关键帧、600 保存点/1657 总、17 语义点、1 对象）。
- 回放 UI 截图：真实 EuRoC 图上密集绿/琥珀特征（400）、白/彩色地图点投影、YOLO `人 · person 0.33` 框在人物位置（框对齐）、右下 PiP 轨迹/点云、HUD `TRACKING · 400 特征 · 1657 点`、`REPLAY · EuRoC MH01 · 752×480`、`VO 1.6 fps · GL 24.7 fps`、统计 `1.6 Hz / 617 ms / 400 / 1657 / 24.7`、`OFFLINE DONE`。
- **回放 ≠ 假数据**：逐帧真实图像经真实 `mono_vo` 跟踪/PnP、真实 YOLO DNN；仅帧源为离线 EuRoC，且明确标注；用于在模拟器无 live 视差条件下验证 TRACKING/地图/语义工作流及吞吐。**不能替代 Mi8 SE 实拍验证。**

### 7.3 其他实测
- **YOLO 测试图**：bus.jpg 4 框（person 0.846 / bus 0.836 / person 0.753 / person 0.687）244.3 ms（320 输入，810×1080 原图）；标注对话框；最终 `screenshot-29`/`ui-21`/`logcat-yolo-test-bus-final.txt`。zidane 未单跑。
- **3D 地图**：从库 `打开 3D 地图` → `MonoMapViewActivity`；`3D 渲染 52–57 FPS`；拖动旋转、自动旋转、放大缩小；对象标签/轴/视锥可见；最终 person 地图 `screenshot-26`。
- **地图库/删除/重新加载**：3 张（含两次旧运行）→ 逐张删除旧地图（确认框，`map_20261228_070906`、`map_20261228_065856`）→ 剩 1 张最终地图（`screenshot-24/25`、`ui-13..17`）；`重新加载最近地图`打开 MapView 并返回（RUN_NOTES）。
- **旧入口**：`标定与采集`→`StudioActivity`（`screenshot-27`，`XunjingStudio ON_CREATE version=2.0.0`）；`经典采集页 (v0.4)`→`CaptureActivity`（`XunjingCapture ON_CREATE v2.0.0`）；`旧版 SLAM (v0.3)`→`MainActivity`（`screenshot-28`）；均返回 MonoSlam（焦点切换；原始 logcat 清空故见 RUN_NOTES，截图/UI dump 佐证）。
- **内存**（回放/地图/3D 后单次）：TOTAL PSS **202,445 kB**、TOTAL RSS **316,584 kB**、VmHWM **334,024 kB**、VmRSS **324,056 kB**、Native Heap 101,388 kB、Java Heap 3,716 kB、Threads 29（含 DNN 模型、GLES、600 点地图、回放缓冲；非泄漏/长时测试；显著高于 v1 Studio 58 MB PSS）。
- **日志**：所有持久 `logcat-*.txt` 无 `FATAL EXCEPTION`/ANR/`UnsatisfiedLinkError`；`SLAM_PAUSE`/`REPLAY_DONE`/`MAP_SAVED_OK` 等见证据索引。

---

## 8. 最终语义地图（真实检测 + 关联；诚实结论）

`mono_maps/map_20261228_071151/map.json`（156,329 B，`xunjing.mono_map.v1`）：
- 标定 `euroc_mh01_cam0`（752×480 回放）· `scale.unit=relative_unit`，`is_metric=false` · `camera.imu_used=false` · 来源 `offline_replay_euroc_mh01`。
- `stats`：frames 120、tracking 116、poses 116、firstTrackingFrame 4、lost 0、resets 0、duration 71.1 s、avg_vo_ms 564.68、vo_fps 1.8、pose_hz 1.8、gl_fps 27.3、yolo_runs 12、yolo_detections 6、low_confidence_rejected 2、map_points 1657、saved 600、semantic_points 17、objects 1。
- `trajectory` 116 个 `T_wc`（`Rwc[9],twc[3],frame,ts_ns,utc_ms`）；`keyframes` 13（每 10 位姿采样）；`map_points` 600（`id,xyz,observations,created_frame`，被关联点带 `semantic_class*`/color）；`semantic_points` 17（全 `人`）。
- `objects`：**仅 1 个** — `id 1, class_id 0, class_en person, class_zh 人, score 0.6724, confidence 0.6078, association box_3d_points, num_points 24（最新帧框内点数）, hits 4, frames 9–59, point_ids 累计 38, center [-17.10,-1.91,45.96], bbox_min [-28.04,-11.10,8.77], bbox_max [-4.71,1.26,61.32], color, label "人 · person 0.67"`。
- `yolo`：model yolov8n-320.onnx、input 320、threshold 0.35、iou 0.45、max_detections 50、object_create_min_score 0.45、object_gate 说明、low_confidence_rejected 2、runs 12、detections 6。

**真实性/误检/漏检如实报告**：
- 本次最终运行在 EuRoC 灰度帧上真实检出：person 0.67、0.50、0.42、0.44（4 帧，匹配同一 person 对象，hits=4）；单帧 `长椅 bench 0.39` 与 `羊 sheep 0.36` 为**低置信度单帧误检**，经对象入库门槛（<0.45 且无已入库对象匹配）被拒绝，不计入对象/语义点（`low_confidence_rejected=2`，仅作参考框）；此前 0.25 阈值试跑还出现过 `火车 train 0.26`（现已低于 0.35 检测阈值）以及把 bench/sheep 入图的 4 对象/3 对象旧地图（保留 `historical-maps/map_20261228_065856_map.json` 作透明记录，已被删除，**不是最终结果**）。
- 即使在最终地图，**唯一被接受的对象 person 也只有 4 次命中/12 次 YOLO 采样；semantic_points 仅 17/600**；YOLO 实时每 8 帧 / 回放每 10 帧且空闲才提交 → **召回很低**；未做逐对象 GT 评测，**不能宣称语义准确率**。
- **COCO-80 没有仓库/货架/托盘/叉车/标签/地堆等类别**；EuRoC 是灰度图（非彩色训练分布）→ 误检/漏检不可避免。**语义 MVP 的主验证 = `bus.jpg` 真实检测（4 框、中英文、置信度、244 ms）+ 回放 person 真实检测与 24 地图点→3D 对象/17 语义点/JSON 保存加载的关联流程**；最终地图仅 1 个 person 对象，属“可工作但语义内容很有限”的 MVP，不夸称准确语义地图。
- 语义对象 `center` 来自框内可见地图点（该对象中心 z≈46 相对单位，位于视野较远区域）；bbox 为这些点 min/max；置信度公式含点数/score；关联假设为“框内 3D 点属于该对象”，未做遮挡/深度一致性校验；无 GT 对齐。

---

## 9. 性能与限制（重要，须与结论一起阅读）

| 指标 | 模拟器实测（本次） | Host 参考（mono_vo / semantic-dev，非手机） | 物理 Mi8SE |
|---|---|---|---|
| live VO 处理 | 640×480：平均 ~31–85 ms/帧；VO FPS 14.1–19.2；161 帧后暂停；**INITIALIZING，pose 0 Hz**（无运动视差） | mono_vo 640×480 Isaac preset 6.1–9.0 ms/帧 | **未测** |
| 回放 VO（EuRoC 120 帧） | **564.68 ms/帧；1.68 fps；位姿 1.7–1.8 Hz；TRACKING 116/120；0 resets；71.6 s** | EuRoC 600：10.9–15.5 ms/帧；全 3682：13.5 ms/帧 | **未测** |
| ≥20 Hz 位姿目标 | **未达到**（模拟器回放 1.7–1.8 Hz；live 无位姿） | host 引擎约 65–90 Hz 能力（仅参考） | **未测，不宣称** |
| GLES | 叠加 25–39 fps；3D 视图 52–57 fps | — | 未测 |
| YOLO | bus.jpg 244.3 ms/4 框（320）；live 0.46–0.97 s/次（0 检出）；回放 12 次/6 原始检出 | 320 24.5 ms/40.8 FPS；clean val mAP50 0.449；416 0.499；640 0.566（WSL2 2vCPU） | 未测 |
| 内存快照 | PSS 202 MB / RSS 317 MB / VmHWM 334 MB（含 DNN/GLES/回放） | — | 未测 |

**其他限制**：
1. 物理 Mi 8 SE/Reno10 未测；1080×2244 未单独 `wm size` 截图（v2 非滚动权重布局设计、1080×2340 实测；v1 的 2244 结果仅供参考）；Mi8SE 上 Camera2 YUV 支持尺寸/曝光/对焦/温升/性能需真机复测；targetSdk 35/Android 10 兼容按平台 API 26+ 设计但未真机验证。
2. live 模拟器无平移视差 → 无法展示 live TRACKING；真实 TRACKING 证据来自离线 EuRoC 回放（真实帧、同一引擎、EuRoC 标定），**不等于 Mi8SE 实拍能达到**；`mono_vo` 无 BA/回环，长序列漂移明显（上游 EuRoC 全序列 3 resets、最长段 ATE ~0.93 m、整段 1.55 m 仅参考）；auto-reset 后世界/尺度重置，轨迹分段；单目无绝对尺度（relative_unit，基线=1）。
3. 相机 YUV 为 raw sensor 方向（不旋转）；预览 upright；叠加映射按 sensorOrient=90 实现（其他朝向代码支持 0/90/180/270 但未逐机型验证）。live 分析分辨率 640×480 优先（960×720 回退逻辑未在真机触发）；模拟器预览 1856×1392（无 1280×960/1920×1440 选项）。
4. YOLO 精度/召回限制见 §8；仅 320 模型；输入 live 为 I420→BGR，回放/测试图为 imread BGR；未做模型量化/NPU；DNN 与 VO 共享 CPU（live 时 YOLO 会使 VO 帧时间波动）；YOLO 阈值/门槛为工程选择。
5. 地图：仅保存引擎输出子集 600 点（总量最多 1657）；关键帧仅位姿采样，不保存图像/描述子/地图观测；语义对象仅 1 person + 17 点；未做跨 reset 段合并（本回放 0 reset）；地图名/重命名/删除/空状态：删除已实测；重命名/空状态未单独点击；未做导出/分享/同步（无网络）。
6. 权限：主流程不使用 IMU，但 manifest 保留 HIGH_SAMPLING_RATE_SENSORS 给旧 v1 采集页；旧 Studio/经典采集仍可用（已打开返回）；旧 Studio 的 IMU 采集与 v2 单目互不干扰。旧 v1.0 会话/标定数据未改；v2 打开 Studio 可能在 v1 数据目录新建会话（v1 功能本身）。
7. YOLOv8n 权重 AGPL-3.0（Ultralytics）；APK 分发/再分发须遵守 AGPL；`licenses/` 附 AGPL 文本、THIRD_PARTY_LICENSES、semantic_mvp 报告；`mono_vo` 自研（可参考其 README/报告）；本项目为研究/原型，不是商业级 SLAM/VIO，也不替代标定良好的 VIO/SLAM。
8. 未做长时间/热/内存泄漏测试（单次快照）；未做低光/快速运动/遮挡等鲁棒性；无自动重定位（LOST 后自动 reset 从新世界开始，非回环重定位）。
9. 回放为内置 120 帧子集（非全 3682 帧）；回放吞吐慢（1.68 fps）是模拟器 ARM 转译+去畸变/KLT 实测，不是手机数字；离线回放仅验证/演示（UI/notes 明示）。
10. 旧 v0.1–v1.0 artifacts/reports 未改；v1.0 报告/证据仍有效；v2 默认入口改变（Studio 仍为“标定与采集”卡片/按钮）。

---

## 10. 校验与复现

```powershell
# 构建（模拟器停止；--max-workers=2；本次 clean 44.7s 成功）
$env:ANDROID_HOME='D:\视觉仓储\.toolchains\sdk'; $env:GRADLE_USER_HOME='D:\视觉仓储\.toolchains\gradle-home'
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' -p 'D:\视觉仓储\xunjing\android' --no-daemon --console=plain --max-workers=2 clean :app:assembleRelease

# 打包 + 144 项校验（会重建 artifacts/v2.0.0-mono-slam，并复核旧 v0.1–v1.0 artifacts/报告）
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' 'D:\视觉仓储\xunjing\android\scripts\finalize-mono-slam-release.py'
# 结果：144 checks, 144 passed, 0 failed（build-logs/slam-2.0.0-mono-slam/verify-mono-slam-release.log）
```

- `verification.json`：144 条逐项结果；`BUILD_INFO.json`：APK/库哈希、相机/内参、mono_vo/JNI、GLES、YOLO 阈值与门槛、地图、实测性能、限制、修复、旧 artifacts 状态。
- 覆盖：APK CRC/140 条目/大小/签名/同证书/zipalign 16KB/aapt2 badging+manifest+权限；4 个 native 库/ELF/JNI 导出/16KB/NEEDED；DEX 字面量（MonoSlamActivity…、schema、回放/相机源、旧类）；纯单目源码审计；assets 模型 sha/回放 120 帧/replay.json/标定；旧 artifacts 关键哈希+SHA256SUMS+device-run 校验和；build log；最终地图 schema/标定/scale/统计/对象/语义点/轨迹/notes/历史旧图；回放/YOLO/live 干净 APK 日志；UI dump 文本；14 张规范截图；内存/包/权限/无 FATAL；RUN_NOTES。
- `device-run/EVIDENCE_INDEX.md`：规范证据索引；`RUN_NOTES.md`：操作观察（含旧入口焦点、库删除/重载、被清空 logcat 的阶段）。
- 手工复核：`Get-FileHash artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk -Algorithm SHA256` = `7fe09b21…`；`device-run/SHA256SUMS.txt` 69 文件校验；旧 v0.1–v1.0 sums 通过。
- 清理：模拟器已停；`subst X:`、`%TEMP%\avd` junction、lock 已清理；`.toolchains/logs/toolchain-manifest.txt` 已追加。
- 测试环境注意：`uiautomator dump` 在 live 相机+持续 GL/UI 刷新时会 `could not get idle state`；已改为 GL `RENDERMODE_WHEN_DIRTY` + 静态引导/More 时暂停 ticker；live 操作使用截图坐标，静态界面用 uiautomator。`screenshot-*` 编号中部分为被取代的早期运行（见 `RUN_NOTES.md` 与索引）。

---

## 11. 版本与入口

| 入口 | Activity | 说明 |
|---|---|---|
| 默认 Launcher | `MonoSlamActivity`「寻径·单目SLAM」 | 本报告；纯单目 SLAM + 语义地图 |
| 标定与采集 | `StudioActivity`（v1.0，深色采集/相册/诊断） | 首页底部 `标定与采集` / 更多入口；v1.0 功能/报告有效；会使用 IMU（仅此旧采集流程） |
| 经典采集 | `CaptureActivity`（v0.4，浅色） | 更多 → 经典采集页；已打开返回 |
| 旧 SLAM | `MainActivity`（v0.3 原生壳/特征 VO/合成 IESKF） | 更多 → 旧版 SLAM；已打开返回 |
| 地图库 / 3D | `MonoMapLibraryActivity` / `MonoMapViewActivity` | 非导出；首页按钮/更多 → 地图库、3D 视图（live 快照或最近地图） |

旧 artifacts：`artifacts/xunjing-slam-0.1.0-release.apk`、`artifacts/slam-0.2.0/`、`artifacts/slam-0.3.0-vo/`、`artifacts/v0.4.0-camera-imu/`、`artifacts/v1.0.0-studio/`；旧报告 `README_CAMERA_IMU_CAPTURE.md`、`README_FEATURE_VO_ANDROID.md`、`README_DEVICE_RUN.md`、`README_STUDIO_UI_WORKFLOW.md`、`README_SLAM_INTEGRATION.md` 保留（后者顶部追加 v2.0 索引行）。

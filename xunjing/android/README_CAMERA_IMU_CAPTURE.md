# 寻径 Android v0.4.0｜Camera2 相机采集 + IMU 记录（运行时 CAMERA 权限 · 预览 · JPEG · CSV）

> **状态（2026-12-28 11:15–11:45，Asia/Shanghai）：成功（模拟器实测 + 静态设备适配评估）。**
> 在 v0.3.0（特征 VO + OpenCV + 合成 IESKF）基础上新增 **CaptureActivity 采集 Launcher**：真实 **CAMERA 运行时权限**流程（首次请求 / 拒绝 / 永久拒绝解释 / 重新请求 / 打开系统设置 / 恢复后自动继续）、**Camera2 全量枚举 + 推荐主摄 + Spinner 切换**、**TextureView 实时预览 + ImageReader JPEG 拍照**、**陀螺仪/加速度计实时显示 + CSV 记录**。
> 在 Android Emulator 36.5.10（Android 15 x86_64 + `libndk_translation`，AVD `xj_api35_x`）上实际验证：
> - 权限：真实系统授权框 → 拒绝 → 应用解释 + 重新请求 → 二次拒绝/永久拒绝解释 → 打开系统设置 → 授权恢复自动继续；另做 `pm clear` 后 **真实系统框点“While using the app”** → 自动枚举、打开相机、拍照成功；
> - 相机：枚举 `getCameraIdList=[1]`（模拟器后置 **ID 1**，LEVEL_3，1856×1392，7 种 JPEG 尺寸）；自动推荐 ID 1（评分 1365，35mm 等效 35.7 mm）；TextureView 预览实际出图（虚拟相机彩色场景）；
> - 拍照：**5 张真实 JPEG**（首次会话 3 张、新建会话 1 张、保护清理后重新授权 1 张），1856×1392、EXIF Orientation=6（90° CW）、60 KB 左右、Pillow 成功解码；重复拍照/新建会话/计数/路径均工作；
> - IMU：Goldfish 加速度计/陀螺仪，SENSOR_DELAY_GAME ≈50 Hz；实时值/时间戳/样本数显示；**CSV 498 行（249 accel + 249 gyro，4.97 s）** + `imu_meta.json`；实际写入并拉取校验；
> - 旧版 SLAM 入口：Capture 页按钮成功启动旧 `MainActivity`（v0.4.0 nativeInfo、特征 VO/IESKF 卡片仍在），返回 Capture 后相机自动重开；
> - **94/94 自动校验通过**（`verification.json`）；旧 v0.1/v0.2/v0.3 artifacts 哈希/SHA256SUMS 全部未变。
>
> **边界（必须与数字一起引用）：** 仅 **模拟器** 实测（虚拟 emulated 相机、Goldfish 虚拟 IMU），**未在 Mi 8 SE / OPPO Reno10 物理真机上运行**；这两款只做了静态代码/评分核查。模拟器摄像头最大 1856×1392（2.6 MP），IMU 为静止虚拟值（accel 约 `y=+9.7763,z=+0.8123`，gyro 全 0），不代表真实画质/对焦/多摄/噪声。采集页**不**做在线标定/VIO/SLAM。

---

## 1. 交付物

| 产物 | 大小 | SHA-256 |
|---|---:|---|
| [`artifacts/v0.4.0-camera-imu/xunjing-capture-0.4.0-release.apk`](artifacts/v0.4.0-camera-imu/xunjing-capture-0.4.0-release.apk) | 22,746,483 B | `4920a262609a9f3275cfd2f0ae57dd625f958b5bfca66ae94981afd967f44168` |
| [`libxunjing_slam.so`](artifacts/v0.4.0-camera-imu/libxunjing_slam.so)（APK 内提取） | 415,312 B | `4e4710fa319fbe8a4759745d5a033ae4a102790a2aeed5d2f29d70fbabb111ec` |
| OpenCV 4.10.0 `libopencv_java4.so`（APK 内，未改） | 20,897,272 B | `048003cd5b07f9ebbd28856889afb3d29989ebb612e3f1d4a291fe2b68680421` |
| `libc++_shared.so`（APK 内，未改） | 1,330,832 B | `83269b3124a287fac36b17c9fb64beb398c83dad6677b19ce63cf80d09966fd7` |

- APK：`com.xunjing.slam` **0.4.0 / versionCode 4**，minSdk 26 / targetSdk 35，仅 `arm64-v8a`；**与 v0.1/v0.2/v0.3 同一 dev 签名证书**（`CN=Xunjing Dev`，证书 SHA-256 `6bbbad21…`；apksigner v2+v3 通过；仅内测）。
- 证据：`artifacts/v0.4.0-camera-imu/`：`BUILD_INFO.json`、`verification.json`（**94/94**）、`SHA256SUMS.txt`、`device-run/`（62 文件，11.3 MB，含截图/UI XML/logcat/JPEG/CSV/meta/内存）、`host-camera-ranking/`（评分 host 测试 12/12）。
- 构建日志：`build-logs/slam-0.4.0-camera-imu/`（`gradle-clean-assemble-release.log`：**BUILD SUCCESSFUL**，clean build ≈38 s；`verify-capture-release.log`）。
- 旧 artifacts：v0.1、v0.2、v0.3 全部保留；v0.2/v0.3 `SHA256SUMS.txt` 逐项仍通过；v0.3 的 APK/SO/OpenCV/报告未改。
- 注意：v0.4 **没有新增 native 代码/JNI**；但 `build.gradle` 把 app 版本传给 CMake，因此 `libxunjing_slam.so` 重新编译了一次，`nativeInfo()` 变为 `0.4.0`，其哈希与 v0.3 artifact 不同（415,312 B / `4e4710fa…`）；C++ 源未改，6 个旧 JNI 导出符号与 OpenCV 依赖全部保留。旧 v0.3 artifact 原样保留。

## 2. 安装、权限与入口

```powershell
# 安装（保留数据用 -r；干净权限测试先 pm clear）
adb install -r 'D:\视觉仓储\xunjing\android\artifacts\v0.4.0-camera-imu\xunjing-capture-0.4.0-release.apk'
# 默认 Launcher：CaptureActivity
adb shell am start -W -n com.xunjing.slam/.CaptureActivity
# 旧 SLAM 入口（次要，仍导出）
adb shell am start -W -n com.xunjing.slam/.MainActivity
```

- 首次进入 `CaptureActivity` 即 `requestPermissions([CAMERA])`，系统弹出真实运行时授权框（截图 `screenshot-01` / `ui-01`）。
- **拒绝一次**：应用显示解释对话框（标题“需要 CAMERA 相机权限”；按钮“重新请求 / 打开系统设置 / 暂不”），权限卡片同步显示说明与两个按钮（`screenshot-02`、`ui-02`）。
- **再次拒绝 / 永久拒绝**：系统框按钮变为“Don’t allow”（`deny_and_dont_ask_again`）；拒绝后应用解释“相机权限已被拒绝，系统可能不再弹出授权框”，仍提供“重新请求 / 打开系统设置”（`screenshot-04`、`ui-06`）。
- **打开系统设置**：跳到系统 App info（显示当时 `No permissions granted`，`screenshot-05`、`ui-07`）；用户开启相机权限后返回，`onResume` 检测到已授权 → **自动枚举→打开相机→预览**，无需重启（日志 `PERM result granted=true` → `ENUM` → `CAMERA_READY`）。
- **真实系统框允许路径**（干净状态）：`pm clear` → 启动 → 系统框点 **While using the app** → `PERM result granted=true [0]` → 自动枚举/打开/预览 → 拍照保存成功（`screenshot-20/21/23`、`logcat-final.txt`）。
- 说明：第一次“设置内允许”的恢复测试中，为节省时间用 `adb shell pm grant com.xunjing.slam android.permission.CAMERA` + `appops set ... android:camera allow` 模拟用户在系统设置里打开权限，然后按 BACK 返回；**系统设置页面确实是真实打开的**，但开关由 adb 代为授权。另一次干净路径是点击真实系统对话框的“While using the app”授权。两种路径都如实记录。
- Manifest 只声明 **两个权限**（aapt2 校验）：
  - `android.permission.CAMERA`（dangerous，运行时）；
  - `android.permission.HIGH_SAMPLING_RATE_SENSORS`（normal，安装时自动授予，**不弹运行时框**；Android 12+ 只有采样率 >200 Hz 才需要，当前注册 `SENSOR_DELAY_GAME`≈50 Hz 不依赖它，声明用于兼容更高采样档位/未来 FASTEST）。
  - **无**存储、媒体、位置、麦克风、网络、身体传感器、活动识别等权限。
  - `uses-feature`：`camera.any`/`camera.autofocus`/`camera.flash`/`sensor.accelerometer`/`sensor.gyroscope` 均 `required="false"`。`CAMERA` 权限隐含的 `android.hardware.camera` 仍为 required（采集 App 预期；无相机设备可用 `-d` 或改 manifest 安装）。
- 入口：`CaptureActivity`（MAIN/LAUNCHER，portrait）；`MainActivity` 仍 `exported=true` 但无 LAUNCHER filter；Capture 页底部“打开旧版 SLAM 功能（v0.3 特征 VO / 合成 IESKF）”按钮可打开它（已实测）。

## 3. v0.4 实现（新增 Java，仅此）

| 文件 | 作用 |
|---|---|
| `CaptureActivity.java` | 权限流程、Camera2 枚举/选择/打开/预览/拍照/超时/错误/生命周期、会话目录、IMU UI、旧 SLAM 入口；程序化 UI（无 XML 布局） |
| `CameraCatalog.java` | 枚举 `getCameraIdList()` → `CameraCharacteristics`；读取 LensFacing、硬件级别、物理传感器尺寸、像素阵列、焦距、光圈、AF、闪光、能力、JPEG/预览尺寸；过滤无 JPEG/仅 depth-only/无预览/异常相机并记录原因；选择预览/拍照尺寸；格式化详情 |
| `CameraRanking.java` | 纯 Java 候选模型与推荐评分（无 Android import，可 host 测试） |
| `ImuCapture.java` | SensorManager 加速度计/陀螺仪、实时值/时间戳/速率、CSV + `imu_meta.json`、开始/停止/暂停清理 |

### 3.1 Camera2 枚举与过滤

- 对所有 `getCameraIdList()`（模拟器为 `["1"]`，**不假设 ID 0**）逐个读取 Characteristics；每 ID 独立 try/catch（`CameraAccessException` / 其他异常），失败写入“被过滤 / 不可用原因”。
- **过滤规则**：`SCALER_STREAM_CONFIGURATION_MAP == null` → 过滤；`DEPTH_OUTPUT` 且无 `BACKWARD_COMPATIBLE`（深度专用）→ 过滤；`getOutputSizes(ImageFormat.JPEG)` 为空 → 过滤（“无 JPEG 输出尺寸（depth-only / 仅辅助数据相机）”）；`getOutputSizes(SurfaceTexture.class)` 为空 → 过滤；尺寸选择失败 → 过滤。每条原因带 ID 显示在 UI“被过滤的相机 / 不可用原因 / 异常”区域。
- **运行期不可打开**：`openCamera` 的 `SecurityException`/`CameraAccessException`/`IllegalArgumentException`/超时（9 s）/`onDisconnected`/`onError` 均捕获并写入该相机 `unavailableReason`（UI 列表显示“最近打开失败：…”）+ logcat，不崩溃；用户可点“刷新相机列表”/“重开所选相机”或换 Spinner 相机。
- 每个可用相机显示：**ID、前后、最大 JPEG 分辨率（及 MP、尺寸种数）、35mm 等效焦距、硬件级别、物理传感器 mm、像素阵列、焦距/光圈、AF/闪光、能力列表、物理 ID（API 28+）、预览/拍照选用尺寸、评分分解、sensorOrientation**。完整示例见 `screenshot-09-capture-controls.png` / `screenshot-10-after-capture-1.png` 与 `logcat-*.txt` 的 `ENUM usable` 行。

### 3.2 推荐评分（`CameraRanking`，Spinner 默认首选，可切换全部可用相机）

```
后置 / 朝向：  后置 +1000，前置 +100，外接 +50，未知 0
焦段偏好：     35mm等效 e∈[18,35] → 500 − |e−26|×6   （18→452, 26→500, 35→446）
               35<e≤80（长焦）→ max(0, 250 − (e−35)×5)
               e<18（超广角）→ max(0, 150 − (18−e)×8)；未知焦段 0
分辨率：       min(320, 最大JPEG像素(MP)×5)             （12MP→60, 32MP→160, 64MP→320 上限）
硬件级别：     LEVEL_3 +80 / FULL +60 / LIMITED +40 / LEGACY +20 / 其他 0
附加：         AF +20、闪光 +5、逻辑多摄 +15、最大JPEG≥12MP +10
```

- 多焦距相机（逻辑多摄，如 Reno10 类）：对全部 `LENS_INFO_AVAILABLE_FOCAL_LENGTHS` 计算等效焦距，选取最接近 26 mm 的作为“主摄”参与评分；UI 显示范围与主摄（如 `7.9~20.2 mm（主摄 20.2 mm）`）。
- 评分只决定 **Spinner 默认推荐项**；所有可用相机都出现在 Spinner；用户可切换。每次切换会关闭旧会话并重开所选相机。
- **Host 静态测试**：`tests/host-camera-ranking/CameraRankingHostTest.java`（纯 Java，`javac` + `java` 实跑）→ **12/12 PASS**，日志 `host-camera-ranking/host-camera-ranking.log`：
  - **Mi 8 SE 类**（合成规格）：后置主摄 ID0 4000×3000 / 24.18 mm 等效 / LIMITED → score **1624**（推荐）；前置 ID1 20.2MP / 25.9 mm → 770；LEGACY 变体（主摄 1584）仍推荐 ID0。
  - **Reno10 类**（合成规格）：后置逻辑多摄 ID0 9248×6936 / 7.9~20.2 mm（主摄 20.2 mm）/ LIMITED → **1875**（推荐）；长焦 ID2 32MP / 34.6 mm → 1683；超广角 ID1 8MP / 15.6 mm → 1236；前置 ID3 32MP / 20.8 mm → 799。
  - **这些数字来自合成参考规格的 host 测试，不是两台真机的实际枚举结果**；真机实际 ID/焦距/传感器尺寸/暴露能力需安装后看 UI 与 logcat。

### 3.3 预览、JPEG 拍照、方向、生命周期

- `TextureView`（固定 4:3 竖屏容器；黑底容器而不是给 TextureView 设背景，规避 API 35 `UnsupportedOperationException`）；`SurfaceTexture` 默认缓冲尺寸设为动态选出的预览尺寸；Camera2Basic 风格 `setTransform()` 处理显示旋转（App 固定 portrait）。
- 预览：`CameraDevice.TEMPLATE_PREVIEW` + `setRepeatingRequest`，`CONTROL_MODE_AUTO`、`CONTROL_AE_MODE_ON`，支持时设 `CONTROL_AF_MODE_CONTINUOUS_PICTURE`。
- 拍照：`TEMPLATE_STILL_CAPTURE` → `ImageReader(JPEG, maxImages=2)`；`JPEG_QUALITY=95`；`JPEG_ORIENTATION` = 后置 `(sensorOrientation − displayRotation + 360) % 360`、前置 `(sensorOrientation + displayRotation) % 360`；模拟器 sensorOrientation=90、displayRotation=0 → 提交 90°。
- 动态尺寸：预览选最大 4:3 且 ≤1920×1440，否则 ≤1920 最大，否则最小；拍照选最大 4:3 且 ≤16MP，否则最小 JPEG（避免 64MP 传感器 OOM）。模拟器两者均 1856×1392。
- 保存：`getExternalFilesDir(Environment.DIRECTORY_PICTURES)/xunjing_capture/session_<yyyyMMdd_HHmmss>/IMG_<yyyyMMdd_HHmmss_SSS>_cam<id>.jpg`；先写 `.part` 后 rename；重复文件名自动加后缀。无需存储权限。
- 超时/失败：打开超时 9 s、拍照超时 15 s；`CaptureFailed`/`CaptureSequenceAborted`/`ImageReader` 空/保存异常 → UI 红字 + logcat，按钮恢复。旧回调用 `mCameraGeneration` 丢弃；所有相机对象仅在 `xunjing-camera` HandlerThread 上创建/关闭，UI 回调 post 到主线程。
- 生命周期：`onPause` 停止 IMU、关闭相机与 ImageReader；`onResume` 重新注册传感器并自动重开预览；`onDestroy` 收尾。已实测：切到旧 MainActivity → 返回后自动 `CAMERA_READY`；Activity 被 BACK 结束 → 再启动重新枚举/预览；多次拍照/切换会话稳定，无 crash。
- 会话：启动时创建新会话目录；底部“新建拍摄会话”新建目录并将计数归零；可连续重复拍照（本次实测单会话 3 张 + 新会话 1 张 + clean 状态 1 张 = 5 张，未跑满 20–30 张，但代码无数量上限；“同一会话可连续拍 20–30 张标定板”由重复按钮/每次一张实现）。

### 3.4 IMU（SensorManager；无运行时权限）

- `SensorManager.getDefaultSensor(TYPE_ACCELEROMETER / TYPE_GYROSCOPE)` 自动检测；不可用则显示“不可用”并禁用 CSV 按钮；**不申请任何假权限**。
- 在 `xunjing-imu` HandlerThread 上注册，档位 **`SENSOR_DELAY_GAME`（20 ms，约 50 Hz，两传感器都注册）**；`HIGH_SAMPLING_RATE_SENSORS` 为 normal 权限（安装时已授予），当前 GAME 档不依赖它；**未实现 FASTEST 切换**（后续可加）。
- 实时 UI 每 250 ms 刷新：加速度计 x/y/z (m/s²)、陀螺仪 x/y/z (rad/s)、`SensorEvent.timestamp`（ns 与秒）、样本数、accuracy、实测 Hz（50.0 Hz）。
- **CSV**：开始/停止按钮；`imu_<yyyyMMdd_HHmmss>.csv` + `imu_<…>.meta.json` 写入当前会话目录。表头：
  `timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy`（`accel` / `gyro`；`elapsed_ns` 相对该 CSV 第一条事件；原始值未标定；原始值含义：accel m/s², gyro rad/s）。**行按到达顺序写入**，accel/gyro 交错时相邻时间戳可差 ≤10 ms；每个传感器自身时间戳严格 20 ms 递增——后处理请按 `sensor` 分组或按 `timestamp_ns` 排序。
- 实测：Goldfish 3-axis Accelerometer / Gyroscope @ AOSP；`minDelay=10000 µs`；量程 39.30 m/s² / 16.46 rad/s；CSV **498 行（249+249）**，时长 **4.970 s**，每传感器 **50.1 Hz**；accel `x=0, y=9.7763214, z=0.8123450` 恒定，gyro 全 0（模拟器静止虚拟值）；`imu_meta.json` 记录传感器名/厂商/量程/分辨率/minDelay、请求档位、起止 UTC、行数、错误空。UI 截图 `screenshot-14..16`。

## 4. 模拟器实测详情

### 4.1 环境

- Emulator **36.5.10** headless WHPX，AVD `xj_api35_x`（Android 15/API 35，x86_64 + `libndk_translation`，1080×2340，2 GB RAM，`hw.camera.back=emulated`，`hw.camera.front=none`，accelerometer/gyroscope=yes）；`boot_completed=1` 用时 **61 s**（`device-run/emulator-start-state.txt`）。
- 安装 `adb install -r` → Success（1.1 s）；`versionName=0.4.0`、`versionCode=4`、`primaryCpuAbi=arm64-v8a`（仍是 ARM 转译运行 arm64 APK）。
- 模拟器 Camera2 只有 **1 个后置 ID “1”**（注意不是 0），LEVEL_3，最大 JPEG 1856×1392（7 种尺寸），预览/拍照动态选出均 1856×1392，物理传感器 3.20×2.40 mm，焦距 3.30 mm，光圈 f/2.8，35mm 等效 **35.7 mm**，AF/闪光 true，`sensorOrientation=90`；能力字符串（logcat 完整）：`BACKWARD_COMPATIBLE,MANUAL_SENSOR,MANUAL_POST_PROCESSING,CAP_5,CAP_6,PRIVATE_REPROCESSING,YUV_REPROCESSING,RAW,CAP_18,CAP_19,CAP_20`（CAP_n 为未命名新能力）。评分 1365 = 后置 1000 + 焦段 247 + 分辨率 13 + 级别 80 + 其他 25。
- 无摄像头被过滤（filtered=0、errors=0）；多摄/深度过滤/打开失败分支未能在单摄模拟器上自然触发（代码有实现与记录；需真机验证）。

### 4.2 权限时间线（实测）

| 时间（UTC+8） | 事件 | 证据 |
|---|---|---|
| 11:26:18 | 首启 pid 3243，请求 CAMERA，系统框出现 | `screenshot-01`, `ui-01`, logcat `PERM request CAMERA` |
| 11:26:37 | 点 Don’t allow → 应用解释框（重新请求/打开系统设置/暂不） | `screenshot-02`, `ui-02`, `PERM result granted=false` |
| 11:27:14→20 | 点“重新请求”→ 系统框 → 再次 Don’t allow（deny-and-dont-ask-again）→ 永久拒绝解释框 | `screenshot-04`, `ui-06`, logcat |
| 11:27:33 | 点“打开系统设置”→ 系统 App info → Permissions 显示 No permissions granted | `screenshot-05`, `ui-07` |
| 11:27:39 | （设置中经 `pm grant`+`appops` 模拟允许，按 BACK）→ `PERM result granted=true` → 自动 `ENUM [1]` → `OPEN` → `CAMERA_READY`，无需重启 | `logcat-before-clean-allow.txt` |
| 11:29:12–11:30:01 | ID1 预览/拍照 4 张、新建会话、IMU CSV 498 行；11:31:32 旧 MainActivity 启动/返回重开 | 见下 |
| 11:32:03→12 | `pm clear` 后真实系统框 → 点 **While using the app** → `granted=true` → 自动枚举/打开 | `screenshot-20/21`, `ui-11`, `logcat-final.txt` |
| 11:32:43 | clean 状态下拍 1 张 JPEG（60085 B）；`session_20261228_033203` | `screenshot-23`, logcat |
| 11:31–11:33 | 压测/取证：内存、包权限（CAMERA granted=true、HIGH_SAMPLING_RATE_SENSORS granted=true） | `meminfo-*`, `proc-status-*`, `package-after-clean-allow.txt` |

> 期间有一次因点击落在按钮外（滚动位置变化）导致 BACK 回到桌面；随后 `am start` 热启动重新枚举/预览成功。不是崩溃。

### 4.3 JPEG 拍照结果（5 张，全部成功解码）

| 会话 | 文件 | 字节 | 像素 | EXIF Orientation | 说明 |
|---|---|---:|---|---:|---|
| `session_20261228_032618` | `IMG_20261228_032912_426_cam1.jpg` | 60,049 | 1856×1392 | 6 | 第一次拍照；UI 计数 1 |
| 同上 | `IMG_20261228_032932_979_cam1.jpg` | 58,966 | 1856×1392 | 6 | 连拍第 2 张；计数 2 |
| 同上 | `IMG_20261228_032934_880_cam1.jpg` | 59,784 | 1856×1392 | 6 | 连拍第 3 张；计数 3 |
| `session_20261228_032936` | `IMG_20261228_032938_726_cam1.jpg` | 61,066 | 1856×1392 | 6 | 点“新建拍摄会话”后第 1 张（计数归零→1） |
| `session_20261228_033203` | `IMG_20261228_033243_568_cam1.jpg` | 60,085 | 1856×1392 | 6 | `pm clear` + 真实系统框允许后的 clean 状态第 1 张 |

- 5 个文件 SHA-256 互不相同（`jpeg-analysis.json`）；Pillow 解码成功、色彩统计非黑非白（std 55–78）；均为模拟器虚拟相机彩色场景（`screenshot-08/09` 预览所见）。
- **方向**：提交 `JPEG_ORIENTATION=90`，模拟器保存为**横向像素 1856×1392 + EXIF Orientation=6（顺时针 90°）**；标准查看器/`ImageOps.exif_transpose` 后为正向 1392×1856；`jpeg-analysis.json` 记录 `exif_orientation=6` 与 `upright_size=[1392,1856]`，并生成正向缩略图 `*_thumb.jpg`。不同厂商可能把旋转写入像素；方向请求本身是标准 Camera2 字段。
- 计数/路径显示：`已保存 JPEG：N 张`、会话目录、最近照片路径/大小/像素/方向/计数；每张 `CAPTURE_SAVED`/`CAPTURE_UI_SAVED` 日志（见 `logcat-before-clean-allow.txt`）。无 `CAPTURE_FAIL`。
- 保存位置（设备）：`/storage/emulated/0/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/session_…/`；未写入公共相册/MediaStore（避免额外权限），卸载前请先导出。

### 4.4 IMU CSV（实测，已拉取）

- 文件：`artifacts/v0.4.0-camera-imu/device-run/captures/session_20261228_032936/imu_20261228_032956.csv`（30,555 B）与 `…meta.json`（1,103 B）。
- 498 行 = 249 accel + 249 gyro；时间跨度 **4.970 s**；每传感器 20,000,000 ns 间隔（**50.1 Hz**）；`elapsed_ns` 从 0 开始；accuracy=2；accel 恒 `(0, 9.7763214, 0.8123450)`；gyro 恒 `(0,0,0)`（Goldfish 静止虚拟值）。
- meta：rows_total=498、rows_accel=249、rows_gyro=249、requested_delay=`SENSOR_DELAY_GAME (20 ms / ~50 Hz)`、error=""、传感器名称/量程/分辨率/minDelay、起止 UTC。
- UI：`screenshot-14`（实时值/时间戳/50.0 Hz）、`screenshot-15`（“正在记录 IMU CSV · 行数 414”+“停止”按钮）、`screenshot-16`（“IMU CSV 已停止 · 行数 498”+Toast）。

### 4.5 旧 SLAM 入口

- 点 Capture 页底部“打开旧版 SLAM 功能（v0.3 特征 VO / 合成 IESKF）”→ `MainActivity` 前台：显示 v0.4.0 应用版本、`nativeInfo` 实为 `xunjing_slam 0.4.0 | … | jni=3 | vo=stereo_vo | opencv=4.10.0`，原“SLAM 引擎·合成闭环自测”和“真实图像特征 VO”卡片仍在（`screenshot-17-legacy-slam.png`、`ui-10-legacy-slam.xml`）。
- 按 BACK 返回 CaptureActivity → `CAMERA_READY` 自动恢复（logcat）；旧入口也可 `adb shell am start -n com.xunjing.slam/.MainActivity` 启动。

### 4.6 内存（单次快照，非泄漏测试）

- clean 状态预览 + 拍完 1 张后（pid 4407）：`/proc`: **VmHWM 160,972 kB（≈157.2 MiB）、VmRSS 156,976 kB、Threads 26**；`dumpsys meminfo`: **TOTAL PSS 56,896 kB、TOTAL RSS 159,808 kB、Native Heap PSS 17,152 kB、Java Heap 5,320 kB**。
- 另一快照（clean 允许后、预览已就绪、尚未拍照；同一 pid 4407）：`VmHWM 156,980 / VmRSS 155,852 / PSS 48,106 / RSS 150,100 / Native 16,096 / Java 2,904 / Threads 25`（`meminfo-after-capture.txt` / `proc-status-after-capture.txt`）。
- 说明：包含 OpenCV 20.9 MB `.so` 映射、libndk_translation 与预览 Surface 缓冲；不同时刻快照；不构成泄漏结论。

### 4.7 UI 自动化限制（如实记录）

- **相机预览活动时 `uiautomator dump` 报 `ERROR: could not get idle state.`**（TextureView 持续出帧导致 UI 不进入 idle），因此相机预览/拍照/IMU 页的证据以**真实截图 + logcat + 拉取文件**为主；权限对话框、系统设置页、旧 MainActivity（相机已暂停）仍有 UI XML dump。
- 截图坐标点击工作（如拍照/IMU/新建会话/旧 SLAM 按钮）；有一次因滚动位置与预估不同点到了按钮下方（没触发），后按截图实际像素定位修正；无功能缺陷。
- 预览活动期间 uiautomator 陈旧缓存曾显示旧 Settings 页面；相关 `ui-08`、`ui-09` 陈旧 dump 已从 artifacts 排除，避免误导；`logcat`/截图/真实文件为准。
- 首版构建曾因 `TextureView.setBackgroundColor` 触发 `UnsupportedOperationException: TextureView doesn't support displaying a background drawable` 启动崩溃 → 改为黑色容器包裹 TextureView 后重建；**最终 APK 4920a262… 已复测不崩溃**；首版崩溃日志保留在 `device-run/troubleshooting/logcat-first-build-crash.txt`（非交付 APK）。
- 结束时（Activity finish）`TextureView.onSurfaceTextureDestroyed` 在相机 HandlerThread 已 quit 后调用 `closeCamera` 产生**无害 `MessageQueue: Handler … on a dead thread` 警告**（无崩溃、无 ANR）；为保持已测 APK 字节不变未再改。后续可加 `mDestroyed` 标志消除。

## 5. 静态设备适配核查（Mi 8 SE / OPPO Reno10）

> 本轮无物理真机，以下为**基于公开规格与 Camera2 行为的静态核查 + host 评分测试**，不是真机实测结论。

| 项目 | Mi 8 SE（2018，Android 8.1/API27 起） | OPPO Reno10（2023，Android 13/14 起） |
|---|---|---|
| 代码兼容 | minSdk 26；Camera2 API 均为 API 21 基线；API 28+ 的 `getPhysicalCameraIds()` 有 `Build.VERSION.SDK_INT >= 28` 保护；无 CameraX/无高版本强制 API | 同左；逻辑多摄/物理 ID 通过 `getPhysicalCameraIds()`（API28+）记录；Compatibility 标准 Camera2 |
| 预期 Camera2 级别 | 常见 **LEGACY**（部分厂商 LIMITED）；评分级别分 20/40，后置主摄仍应领先 | 常见 **LIMITED/FULL**；逻辑多摄能力（`LOGICAL_MULTI_CAMERA`）可被识别并 +15 |
| 相机暴露/推荐 | 典型后置主摄 12MP 4000×3000、f/1.9、约 26 mm 等效 + 5MP 景深（可能无 JPEG/仅 depth → 被过滤或不在列表）；前置 20MP。host 合成 Mi8SE 类：主摄 **1624 推荐**、前置 770；LEGACY 变体主摄 1584 仍推荐 | 多后摄：主摄 64MP（约 24 mm 级）、超广角 8MP（约 16 mm 级）、长焦 32MP（约 47–69 mm 级）；Camera2 可能给一个逻辑多摄 ID（多焦距）及/或分物理 ID。host 合成 Reno10 类：主摄逻辑 ID0 **1875 推荐**，长焦 1683、超广角 1236、前置 799；主摄因 18–35 mm 主焦段 + 高分辨率 + 逻辑多摄胜出 |
| 预览/拍照尺寸 | 动态预览：最大 4:3 ≤1920×1440；拍照：最大 4:3 ≤16MP → 12MP 原尺寸 4000×3000；≤16MP 策略避免 OOM | 64MP 传感器若存在中间 4:3 ≤16MP 则选中间档；若只有 64MP/极小，选最小 JPEG（不会硬拉 64MP 缓冲）。**真机实际支持尺寸需安装后看 UI** |
| 权限/传感器 | CAMERA 运行时（API 23+ 标准）；`HIGH_SAMPLING_RATE_SENSORS` 在 API<31 未知权限会被忽略（已实测模拟器 normal 自动授予）；加速度计/陀螺仪无需运行时权限 | 同左；Android 12+ HIGH_SAMPLING_RATE_SENSORS normal；实际传感器型号/速率/噪声需真机 |
| 主要风险 | 老厂商 Camera2 LEGACY 的 `TEMPLATE_STILL_CAPTURE`/JPEG 组合可能受限、AF/AE 行为差异；多摄可能暴露 depths/辅助 ID；需真机看 ENUM 日志与 Spinner | ColorOS 可能只暴露部分逻辑/物理相机或限制第三方 stream 组合；逻辑多摄的 `LENS_INFO_AVAILABLE_FOCAL_LENGTHS` 可能只给主焦段；具体 ID/推荐以真机 UI/logcat 为准；需真机验证 |

- **安装后先看 Capture 页“全部相机详情”与 logcat `XunjingCamera: ENUM …`**：会用真实 ID/焦距/传感器尺寸/JPEG 尺寸重新评分；若推荐不是想要的主摄，用 Spinner 手动切换（评分只是默认推荐，不会隐藏其他可用相机）。
- Mi8SE/Reno10 等真机的实际 `cameraId` 可能不是 0；本 App 从 `getCameraIdList()` 动态枚举，不假设 ID。
- 失败保护：若某摄像头打不开/组合不支持，`onCameraOpenFailed`/`onConfigureFailed` 会显示原因并允许换相机；不会崩溃退出。

## 6. 目录结构、导出与后续标定

### 6.1 设备上（应用专属外部目录，无需权限；卸载即清）

```
/storage/emulated/0/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/
  session_YYYYMMDD_HHmmss/
    IMG_YYYYMMDD_HHmmss_SSS_cam<id>.jpg    # 每按一次“拍照（JPEG）”一张；8-16MP 级 4:3；EXIF 方向
    imu_YYYYMMDD_HHmmss.csv                # timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy
    imu_YYYYMMDD_HHmmss.meta.json          # 传感器元数据/档位/起止 UTC/行数
```

- 所有照片、CSV、meta 永久保留在该会话目录（除非用户卸载/清除数据/新建会话不会删除旧会话）；`新建拍摄会话` 只是切换目录，不删除旧数据。
- 照片写入用 `.part` 临时文件后 rename；中途异常不会留下半张正式文件。

### 6.2 导出到电脑

```powershell
# 查看会话
adb shell ls /sdcard/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/
# 逐文件拉取（本次 adb pull 整个目录在模拟器上只返回 "building file list..."，故逐文件拉取较稳）
$dev='/sdcard/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/session_20261228_032936'
adb shell ls $dev | ForEach-Object { adb pull "$dev/$($_.Trim())" "D:\capture_out\" }
# 或（支持目录的 adb 版本）
adb pull $dev 'D:\capture_out\session_20261228_032936'
```

- 本次已导出的样例：`artifacts/v0.4.0-camera-imu/device-run/captures/`（5 张 JPEG + CSV + meta + `jpeg-analysis.json` + 正向缩略图）。
- 后续标定：建议同一会话连续拍 20–30 张棋盘格（覆盖画面中心/边缘/不同距离/角度），把该 session 目录整体导出；IMU CSV 可与照片按采集时间附近配对（`imu_meta.json` 有 UTC 起止毫秒，CSV 有开机后 ns 时间戳；可用手机同一时钟/录屏做粗对齐）。本 App 不做标定计算。

### 6.3 证据目录（`artifacts/v0.4.0-camera-imu/`）

```
xunjing-capture-0.4.0-release.apk
libxunjing_slam.so
BUILD_INFO.json / verification.json / SHA256SUMS.txt
device-run/
  screenshot-01..23*.png            # 权限框、拒绝解释、设置、预览/拍照/批次/新会话、IMU 记录、旧 SLAM
  ui-01..07,ui-10,ui-11*.xml        # 权限/设置/旧 MainActivity 的 uiautomator dump
  logcat-before-clean-allow.txt     # 拒绝/永久拒绝/设置恢复/拍照/CSV/旧入口（pid 3243）
  logcat-final.txt                  # 干净状态真实系统框允许 → 枚举/预览/拍照（pid 4407）
  captures/session_*/…              # 5 JPEG、imu CSV、meta、缩略图、jpeg-analysis.json
  meminfo-*.txt / proc-status-*.txt # 内存快照
  package-after-clean-allow.txt     # 版本/ABI/权限 granted 状态
  verify-*.txt                      # apksigner/zipalign/aapt2/manifest 校验输出
  troubleshooting/logcat-first-build-crash.txt  # 首版崩溃（已修复，非交付 APK）
  emulator-start-state.txt / emulator-start-stdout.log  # 模拟器启动（本次 61 s）
  SHA256SUMS.txt
host-camera-ranking/                # CameraRanking.java + HostTest + 12/12 PASS 日志
```

## 7. 限制与未完成（如实）

1. **只在模拟器实测**：x86_64 Android 15 + libndk_translation + emulated 虚拟相机 + Goldfish 虚拟 IMU；Mi 8 SE / OPPO Reno10 未实机测试，相关兼容性为静态代码/合成规格评分。
2. **模拟器只有 1 个相机（ID 1，2.6MP）**：真实多摄（Reno10 逻辑/物理多 ID、Mi8SE 前后/景深）、Spinner 多相机切换、深度相机过滤、打开失败/超时/会话配置失败等分支**未在真机/多摄场景触发**（代码已实现，日志有失败原因通道）；真机首次安装请先看 ENUM 日志与 UI 详情。
3. **虚拟图像/IMU 不具代表性**：虚拟相机画质/焦距 35.7mm 等效/闪光/AF 行为不是实物；Goldfish IMU 静止（accel 恒定 gravity、gyro=0），无法验证真实噪声、时间同步、速率与标定。真机需重新采集。
4. **采集 only**：不做在线标定、VIO、SLAM；v0.3 SLAM 功能保留但不消费 v0.4 照片/CSV（需后续标定与接入）。照片/CSV 未进 MediaStore/公共目录；卸载前导出。
5. **未跑满 20–30 张批量**：实测共 5 张（单会话 3 + 新会话 1 + clean 1），验证了重复拍照/计数/会话切换/文件命名；代码无数量上限；标定批量需实际拍摄。
6. **FASTEST / >200Hz 未启用**：当前 `SENSOR_DELAY_GAME` 约 50 Hz；`HIGH_SAMPLING_RATE_SENSORS` 已声明且 normal 授予（模拟器证实），但未做 FASTEST 开关或高频验证。
7. **已知问题**：① 首版 TextureView 背景崩溃已修复；② Activity 结束时有一次无害 dead-thread 警告（`MessageQueue`，无 ANR/崩溃）；③ 预览活动期间 uiautomator 无法 dump（取证用截图）；④ 个别 javac deprecation 警告（`getDefaultDisplay()`、`createCaptureSession(List,…)`，为兼容 API 26 保留）；⑤ 无 R8/lint、dev 签名。
8. **v0.4 native 库**：为把 `nativeInfo()` 版本更新为 0.4.0 而重编了未改动的 v0.3 C++ 源；6 个旧 JNI 符号/OpenCV 依赖保留；旧 v0.3 artifact 不变。这不是新增 native 采集代码。

## 8. 复现命令

```powershell
# 构建（JDK/Gradle/SDK/NDK/OpenCV 见前序报告）
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\build-capture-release.ps1'
# 启动模拟器（36.5.10；subst X: + Temp\avd junction + ANDROID_EMULATOR_HOME）
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\emulator-start-36.5.10.ps1'
# 安装 + 干净权限测试
adb install -r 'D:\视觉仓储\xunjing\android\artifacts\v0.4.0-camera-imu\xunjing-capture-0.4.0-release.apk'
adb shell pm clear com.xunjing.slam
adb shell am start -W -n com.xunjing.slam/.CaptureActivity
# 权限测试辅助（可选）：撤销/授予 CAMERA；查看权限状态
adb shell pm revoke com.xunjing.slam android.permission.CAMERA
adb shell pm grant com.xunjing.slam android.permission.CAMERA
adb shell dumpsys package com.xunjing.slam | findstr /C:"android.permission.CAMERA:" /C:"HIGH_SAMPLING_RATE_SENSORS:"
# 主机评分回归（需 JDK）
javac -encoding UTF-8 -d build-logs\slam-0.4.0-camera-imu\host-camera-ranking-classes app\src\main\java\com\xunjing\slam\CameraRanking.java tests\host-camera-ranking\CameraRankingHostTest.java
java -Dfile.encoding=UTF-8 -cp build-logs\slam-0.4.0-camera-imu\host-camera-ranking-classes CameraRankingHostTest
# 打包校验
python xunjing\android\scripts\finalize-capture-release.py
```

> 相关报告：v0.3 特征 VO → [README_FEATURE_VO_ANDROID.md](README_FEATURE_VO_ANDROID.md)；v0.2 合成 IESKF 与模拟器启动方法 → [README_DEVICE_RUN.md](README_DEVICE_RUN.md)、[README_SLAM_INTEGRATION.md](README_SLAM_INTEGRATION.md)。v0.4 以本报告为准。

# v24-A：APP 内 ChArUco 单目 + IMU 标定（实现与实测）

> **状态**：代码已完成并编译进 x86_64 bench；API35 AVD 上完成 **离线 demo → K/D/RMS + R_cam_imu/td → profile → Core FULL → Stream 自动应用** 全链路实测；真实 Camera2 预览+采集+IMU CSV 也在 AVD 走过（虚拟场景无 ChArUco → 预期 `too_few_charuco_images(0)`）。
> **未测/不声称**：物理 Mi8SE/其他真机、真实拍屏标定、真实运动的 td/QC、tbc（平移）标定、米制尺度、VIO/SLAM 精度。**t_cam_imu 未估计**：`t=[0,0,0]` 只是占位，`translation_estimated=false`。

## 1. 文件 / JNI 签名 / 启动

### 新增文件
- 原生：`xunjing/android/app/src/main/cpp/charuco_core.hpp`、`charuco_core.cpp`（OpenCV 4.2 host / 4.10 Android 双兼容）、`charuco_jni.cpp`
- CMake：`xunjing/android/app/src/main/cpp/CMakeLists.txt` 新增独立 target **`charuco_calib`** → `libcharuco_calib.so`（未改其他 target；依赖 `libopencv_java4.so`、log）
- Java：`com.xunjing.slam.CharucoNative`、`CharucoCalibEngine`、`CharucoCalibActivity`（类名正是 `com.xunjing.slam.CharucoCalibActivity`）
- 宿主/合成：`xunjing/calibration/inapp_v24/{gen_synthetic.py, charuco_host_cli.cpp, build_host.sh, HandEyeHostTest.java}` + `out/`（85 张 1280×960 4:3 合成图 + imu.csv；`out/truth.json` 仅供 host 对比）
- Core/Manifest 由 core-v24 提供（`.CharucoCalibActivity` exported=false, portrait, Theme.XunjingStudio）；CoreActivity 卡片「标定 · ChArUco 单目 + IMU」启动。

### JNI（Java `CharucoNative`，System.loadLibrary("charuco_calib")）
```java
static native String nativeVersion();
static native String nativeCalibrateCharuco(String[] imagePaths, int squaresX, int squaresY,
        float squareLengthMeters, float markerLengthMeters, String dictionary, boolean legacyPattern);
static native String nativeDetectBoard(String imagePath, int squaresX, int squaresY,
        float squareLengthMeters, float markerLengthMeters, String dictionary, boolean legacyPattern,
        double[] K /*9 or null*/, double[] D /*>=4 or null*/);
```
- `nativeCalibrateCharuco` 返回 JSON：`ok,error,rms_px,n_images,n_used,image_size,K[9],D[5],board{...},frames[{index,name,n_markers,n_corners,rms_px,corners[],ids[],rvec,tvec,R_cb,t_cb,R_wc,t_wc}],rejected[]`。
- 校准实现：OpenCV 4.10 无 `calibrateCameraCharuco` helper，等价实现为 `CharucoDetector.detectBoard → getChessboardCorners()[charucoIds] → calibrateCamera(CALIB_FIX_K3)`；每帧再 `solvePnP` 得 board→camera，`R_wc=R_cb^T, t_wc=-R_cb^T t_cb`。
- 板：默认**屏幕 14×8，25/18.75mm，DICT_4X4_100，`legacy_pattern=true`**（现有 2560×1440 屏幕 PNG 由 OpenCV 4.2 生成，4.10 对偶数行必须设 legacy 才匹配）；可选 A3 10×7 40/30mm。单位米；K 像素。`RMS_PASS_PX=1.0`、`MIN_VERIFIED_FRAMES=10`；离群帧按 `max(1.5px, 3×median)` 剔除。
- 手眼：`OnDeviceHandEye.estimate(camT/camR/camP, gyro, accel)`（**rotation-only**，不改该类）。QC 门槛：pairs≥30；resMedian≤2°、resP90≤4°、split≤2°、tdGridSpanMs≤12ms；gyro rate≥20Hz、≥2轴 std≥0.05、p95≥0.05；timebase REALTIME(1)。`verified=true` 仅当 RMS≤1.0px 且 nUsed≥10 且手眼 QC 过且 timebase=1。
- Profile（`<external-files>/calibration/charuco_<cameraId>_<UTCstamp>[_unverified].json`），兼容 `xunjing.calibration_profile.v1`：
  - `intrinsics.K/D/image_size/rms_px/n_images`
  - `extrinsics.convention="p_imu = R * p_cam + t"`；**`R = R_CI^T`**；`t=[0,0,0]`、`translation_estimated=false`、`translation_status="not_estimated"`、`rotation_status`；`timeshift_s = td_ms/1000`（`t_imu = t_cam_stamp + timeshift_s`，与 OnDeviceHandEye 同号）；`R` 只在 verified 时写入（失败档案只保留 K/D 诊断，避免被 `CalibrationProfileStore` 误判 FULL）；`handeye_diagnostic` 总含 R_CI/R_IMU_CAM/euler/td/CI/residual/pairs。
  - `source="in_app_charuco_v24_live|in_app_charuco_v24_demo"`、`demo:true/false`、`verification{...}`、`board{...}`。
- 启动：CoreActivity →「标定 · ChArUco 单目 + IMU」；或 `Intent(this, CharucoCalibActivity.class)`（无 extras）。界面：实时相机（Camera2 TextureView 预览+JPEG ImageReader 自动约7fps采集+ImuCapture CSV 同 SensorEvent/SENSOR_TIMESTAMP ns 时基）与离线 `charuco_demo` 两模式。
- 离线 demo 目录：`<external-files>/charuco_demo/{meta.json, frames/*.jpg, imu.csv}`；`meta.json` 的 `camera.id=1`（AVD 后摄 id；`demo=true`、`source=demo` 明示 fixture），`image_size=1280×960 (4:3)` **必须与 Stream 640×480 同为4:3**，否则 `CALIB matched=0`。
- 真机：用实时采集生成自己的 profile（camera_id=真实后摄 id、真实采集尺寸；源码中 `chooseJpegSize` 已改为**优先 4:3 JPEG**；**该 4:3 live 选择改动尚未进入/未实测于本次安装的 bench**，见 §5）。

## 2. Host 合成验证（OpenCV 4.2 + 真实 OnDeviceHandEye.java）

数据：`gen_synthetic.py` 生成 85 张 1280×960 4:3 透视+径向畸变 ChArUco 图（14×8 legacy，视角含轨道/距离变化+roll）、200Hz 合成 IMU（R_CI=Rz≈87°+小倾角，td=+14ms，gyro bias，accel）。真值仅用于 host 对比。

| 项 | 结果 |
|---|---|
| ChArUco 内参 | **n=85, used=83, RMS=0.584px**；K_est=[1197.80,1197.98,639.28,480.84] vs K_truth=[1200,1200,640,480]（fx/fy/cx/cy 误差 −2.2/−2.0/−0.72/+0.84 px）；D_est=[−0.1174,0.0320,0.0009,−0.0008,0] vs truth[−0.12,0.04,0.0008,−0.0006,0] |
| OnDeviceHandEye | **R_err=0.248°**；**td=13.55ms vs 14ms（−0.45ms）**；td_CI=1ms；split=0.28°；res median/p90=0.161°/0.305°；pairs=77 |
| Host 结论 | 合成数据下 K/RMS/R/td 均恢复；R 误差、td 误差与 QC 全部过门槛。 |

证据：`host/host_verification.json`、`host/host_calib.json`、`host/host_handeye.json`、`host/truth.json`、`scripts/*`。

## 3. API35 AVD 实测（xj_api35_x / Android15 / x86_64）

### 3.1 离线 demo 全链路（通过）
1. push `out/charuco_demo` → `.../files/charuco_demo`（85 帧 1280×960 + imu.csv，camera_id=1，demo=true）。
2. CoreActivity（v24 bench）→ 标定卡 → CharucoCalibActivity → 滚动 →「读取 charuco_demo 并标定」。
3. 运行 ~35s（4.2 host 快，Android CPU 慢；含 85 帧检测/校准/手眼）→ 结果：
   - Native：`n_images=85,n_used=85,RMS=0.218 px`；K=[[**1198.940,0,640.382**],[0,**1199.026,480.779**],[0,0,1]]；D=[−0.120852,0.048186,0.000850,−0.000668,0]（Android OpenCV4.10 比 host 4.2 更好）
   - `OnDeviceHandEye`：`verified=true, heOk=true, td=13.880ms, pairs=82, tdCI=0ms, res median/p90=0.125/0.188°, split=0.422°, euler(C_CI)=[0.69,−3.61,87.06]°`。
   - Profile：`charuco_1_20261229_160852.json`：`camera_id=1, image_size=[1280,960], verified=true, demo=true, source=in_app_charuco_v24_demo`；`extrinsics.R=R_CI^T`（与 truth 转置一致），`t=[0,0,0]`、`translation_estimated=false`、`timeshift_s=0.013880`、`rotation_status=estimated_handeye_qc_pass`；`handeye_diagnostic` 含 R_CI 等。
   - `CalibrationProfileStore.evaluate("1")` → **state=FULL**。
   - AVD 保留：`charuco_demo` + `calibration/charuco_1_20261229_160852.json`；旧 `charuco_demo_avd_*` 历史档案仍留（不匹配 camera 1，仅留档）。

### 3.2 Core → Stream 自动读取（通过，来自 logcat）
```
I/XunjingCalib: CALIB evaluate camera=1 state=FULL matched=1 scanned=2 reason=已匹配档案 charuco_1_20261229_160852：K/D 与相机-IMU 外参均有效；timeshift=0.013880 s
I/XJ21: LIVE v24 size=640x480 realtimeClock=true pair=true full=false extOk=true tbcEstimated=false profile=charuco_1_20261229_160852.json td=0.013880454892196931 semantic=off
I/AppLog: STREAM camera open size=640x480 pair=true full=false extOk=true tbcEstimated=false profile=charuco_1_... td=0.013880...
```
→ patch 真正被 Stream 使用：`extOk=true`（K/D 4:3 缩放成功、R、td 有效）、`tbcEstimated=false`、`full=false`；即 **R/td 用于试算，不 trusted**。StreamActivity 当前不把 `quality` 字符串写进 logcat；UI 仅在 tracked>0 的状态分支显示「ChArUco R/td·tbc未标定·试算」，AVD 虚拟场景 `tracked=0`（`STREAM CAMERA frames=120 tracked=0`），所以截图是「等待图像/路径判定无可用地图」，quality 文案未在屏幕出现。该 quality 只在代码 line349 赋值；**未修改 StreamActivity**。
> AVD 后摄 id=1；`demo` profile 的 `camera_id=1` 是为验证自动读取。真机应实时采集；`demo=true/source=..._demo` 可辨。CoreActivity 显示 `stateLabel()` 为「已有内部参数 / 已校准」是 store 的旧 FULL 文案；profile 内已有 `translation_estimated=false`，core-v24 后续代码已开始按 `tbcMissing` 显示「K/D + 旋转/时偏（平移 tbc 未标定）」（本次安装的 APK 早于该文案改动）。

### 3.3 实时 Camera2 路径（AVD 虚拟场景走过）
- CharucoCalibActivity →「开启相机预览」→ Camera2 后摄 id=1 预览成功（1856×1392 preview）；「开始采集」6s → **42 帧 JPEG**（ImageReader，`image.getTimestamp()`）+ ImuCapture **642 行** CSV（accel+gyro）；`session_20261229_161238/meta.json`：`timestamp_source=1`、frame timestamp 与 IMU timestamp 同 ns 单调时基（相机帧约 1412.87–1418.89s，IMU 约 1412.56–1418.95s）。
- 停止并标定 → 虚拟场景无 ChArUco 板 → `CHARUCO intrinsics_failed … too_few_charuco_images(0) (0/42)`：**正确失败路径**（不伪造结果，不影响已有 profile）。
- 注意：本次安装的 bench 的 `chooseJpegSize` 仍选中了 1280×720（16:9）；源码已改为**优先 4:3**（`CharucoCalibActivity.chooseJpegSize`，prefer 4:3，AVD `1856×1392` 会被选），但 **最后这次 rebuild 失败于 CoreActivity.java:409（core-v24 当时正在编辑的 transient 语法错），未安装/未实测该 4:3 live 改动**。最终 build 前需确认 CoreActivity 可编译；该改动仅影响 live JPEG 尺寸选择，不影响已实测的 demo→profile→Stream 链路（demo 已验证 1280×960 4:3 匹配）。

## 4. 关键结论 / 边界

- **已实证**：ChArUco 内参 K/D/RMS；逐帧 PnP 相机轨迹；OnDeviceHandEye R_cam_imu + td（rotation-only）；QC；profile schema 兼容（R=R_CI^T, timeshift_s=td_ms/1000, t=0 + translation_estimated=false）；Core/Stream 自动匹配（camera_id=1, 4:3）→ `extOk=true, tbcEstimated=false, full=false`。
- **不是**：平移外参 tbc、米制尺度、运动/时间同步精度（AVD 合成 IMU 非真实传感器）、真机标定质量、VIO/SLAM 精度。真实拍屏需用户实际采集；屏幕反射/亮度/显示器实际尺寸、手眼激励充分性都会影响；未在物理手机测试。
- `td_ci_ms=0` 来自 OnDeviceHandEye 在 AVD 合成数据上的 grid 输出；不代表真机不确定度为 0。
- 真实手眼仅 rotation+td；平移需另行（多位置转轴/标定板+IMU加速度或外部标定），本任务不估、不冒充。

## 5. 复核命令

```bash
# host (WSL OpenCV4.2)
cd xunjing/calibration/inapp_v24 && TD=0.014 python3 gen_synthetic.py out
bash build_host.sh && ./charuco_host_cli --images out/charuco_demo/frames --legacy 1 > host_calib.json
javac -encoding UTF-8 -d host_classes -cp <org.json.jar> ../../android/app/src/main/java/com/xunjing/slam/OnDeviceHandEye.java HandEyeHostTest.java
java -cp "host_classes;<org.json.jar>" com.xunjing.slam.HandEyeHostTest .
# AVD
adb push out/charuco_demo /storage/emulated/0/Android/data/com.xunjing.slam/files/charuco_demo
# CoreActivity → 标定 → 读取 charuco_demo 并标定；结果看 logcat XunjingCharuco CHARUCO_DONE
```

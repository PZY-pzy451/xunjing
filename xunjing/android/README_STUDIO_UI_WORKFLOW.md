# 寻径·影像实验室 v1.0.0｜暗色采集 Studio、三态标定、sidecar/manifest/ZIP 与相册整理

> **交付对象**：`xunjing/android` v1.0.0（versionCode **5**），全新默认 Launcher **`StudioActivity`**（“寻径·影像实验室”）。
> **状态**：模拟器完整实测通过（118/118 自动校验）；**未在物理 Mi 8 SE / OPPO Reno10 上运行**。
> **边界**：Studio 只做采集、元数据落盘、标定档案管理与整理/分享；不做在线标定/VIO/SLAM。旧 v0.3 SLAM 与 v0.4 经典采集仍可从「诊断」进入。
> **v0.1–v0.4 artifacts 未改动**（SHA-256/SHA256SUMS 已复核）。

---

## 0. 最终产物

| 产物 | 大小 | SHA-256 |
|---|---:|---|
| [`artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk`](artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk) | 22,813,992 B | `f62d23a2094e7e1ed342339bad3d2569abcd0cc465b5082279c848ba52f4d0de` |
| [`artifacts/v1.0.0-studio/libxunjing_slam.so`](artifacts/v1.0.0-studio/libxunjing_slam.so)（从 APK 原样提取，arm64-v8a） | 415,312 B | `9bc2812d1fcf3267a3972ddf9fdc4577bd447cabcb519c2190be495adc7de2a2` |
| [`artifacts/v1.0.0-studio/BUILD_INFO.json`](artifacts/v1.0.0-studio/BUILD_INFO.json) | — | 构建/功能/设备实测/限制全量结构化信息 |
| [`artifacts/v1.0.0-studio/verification.json`](artifacts/v1.0.0-studio/verification.json) | — | **118 项逐条校验**（全部 PASS） |
| [`artifacts/v1.0.0-studio/SHA256SUMS.txt`](artifacts/v1.0.0-studio/SHA256SUMS.txt) | — | APK + `.so` 校验和 |
| [`artifacts/v1.0.0-studio/device-run/`](artifacts/v1.0.0-studio/device-run/) | — | 36 张 PNG 截图（含 1 次失败尝试/重复命名；规范 25 张由校验断言）、UI dump、logcat、会话原始文件、分享 ZIP、测试档案、索引与逐文件校验和 |
| [`artifacts/v1.0.0-studio/device-run/EVIDENCE_INDEX.md`](artifacts/v1.0.0-studio/device-run/EVIDENCE_INDEX.md) | — | **规范证据索引**（原始目录含失败/中间 dump，以此索引为准） |
| 本报告 | — | 设计、数据契约、实测结果、限制与复现步骤 |

- 包名 `com.xunjing.slam`；`versionName 1.0.0` / `versionCode 5`；minSdk 26 / targetSdk 35 / compileSdk 35；仅 `arm64-v8a`。
- 签名：与 v0.1–v0.4 **同一 dev 证书**（`6bbbad21…2d707`），apksigner v2+v3 通过；本地 dev-only 自签名。
- 权限：**仅** `CAMERA`（运行时）+ `HIGH_SAMPLING_RATE_SENSORS`；无存储/媒体/位置/麦克风/网络/`QUERY_ALL_PACKAGES`；5 个 `uses-feature` 全部 `required=false`。
- 构建脚本：`scripts/build-studio-release.ps1`；校验脚本：`scripts/finalize-studio-release.py`（可重复运行）。
- 旧产物保留：`artifacts/xunjing-slam-0.1.0-release.apk`、`artifacts/slam-0.2.0/`、`artifacts/slam-0.3.0-vo/`、`artifacts/v0.4.0-camera-imu/`；旧报告 `README_CAMERA_IMU_CAPTURE.md`、`README_FEATURE_VO_ANDROID.md`、`README_DEVICE_RUN.md` 均未改。

### 关于最终 clean 构建与“设备实测 APK”

- 最终 **clean `:app:assembleRelease`** 成功：`gradle --no-daemon --max-workers=2 clean :app:assembleRelease`，**BUILD SUCCESSFUL in 37s**，日志 `build-logs/slam-1.0.0-studio/gradle-clean-assemble-release.log`；产物即上表 `f62d23a2…`。
- 本轮最后阶段在模拟器运行、主机另有重负载时，clean 构建曾两次在 clang 代码生成阶段报 **`LLVM ERROR: out of memory`**。暂停模拟器（释放 ~3.7 GB）并限制 `--max-workers=2` 后 clean 成功。增量 `:app:assembleRelease` 日志亦保留（`gradle-assemble-release-retry.log`）。
- 功能实测在 **同一份源码的增量构建** `d795d350884a182a74f4872e113827201573c89b525b2b3eb0f96de7234b3905` 上完成（该构建已安装并跑完所有模拟器场景）。clean 重建后，用 zip 逐条目 SHA-256 比较：**14 个 APK 条目全部字节一致**（classes.dex、3 个 `.so`、资源、清单完全相同；仅归档/签名外层封装不同）。因此交付的 clean APK 与实测构建在代码与资源上等价。
- 早期 clean 构建（12:51、12:52、13:00）亦均成功；最终轮还修复了相册删除按钮、经典采集目录隔离与空目录过滤。**未修改旧 artifacts。**

---

## 1. 视觉与交互设计（暗色高端 Studio）

单 Activity（`StudioActivity`，portrait，`Theme.XunjingStudio`，edge-to-edge + WindowInsets 安全区），根布局 = 内容区 + 固定底部导航 **采集 / 相册 / 诊断**（选中 teal 胶囊高亮，图标 `◎ ▦ ⚙`）。离开采集页立即关闭 Camera2（释放预览）；回到采集页重新打开。所有内容卡片圆角 18–26dp、细描边 `#223A4C`，背景墨蓝渐变（`#07101A → #0A1724 → #060C13`），teal `#2DD4BF` 主强调，amber/green/red 表状态。

- **品牌头**：自绘 `ApertureMarkView`（光圈/指南针）、标题「寻径·影像实验室」、副标 `XUNJING IMAGE LAB · v1.0.0`、`STUDIO 1.0` 胶囊。
- **采集页**（ScrollView，可一路滚到快门/IMU）：
  1. **权限卡**（仅未授权时显示；granted 后 GONE）：状态、说明、`重新请求相机权限`、`打开系统设置`；拒绝/永久拒绝弹**深色**解释对话框（重新请求 / 打开设置 / 暂不）。保留 v0.4 的权限恢复逻辑；首次授权为真实系统框。
  2. **标定 Hero**：三态（见 §2）大标题 + 状态 chip + 副标题 + 档案/扫描/选中行 + `重新扫描档案` / `选择 JSON 导入` + `展开标定详情`（K/D/R/t/四元数/timeshift/扫描列表/出厂估算/device_reference 声明，等宽可选中文本）。
  3. **相机卡**：`刷新`、状态行、Spinner（全部可用相机，`CameraRanking` 推荐/35.7mm/2.6MP/LEVEL_3/评分）、规格、`全部相机详情` 折叠（含不可用/过滤列表、物理 ID、能力、sensorOrient）。
  4. **预览 Hero**：4:3 竖屏圆角容器（`AspectTextureView`）+ LIVE HUD：左上 `● LIVE · CAM 1 · 后置 · 35.7 mm eq`，右上实时 FPS（`onSurfaceTextureUpdated` 计数，约 0.75s 窗口；模拟器 17–30 FPS），左下 `S-… · N 张 · REC/已整理`。
  5. **主控行**：左 `完成整理`（完成后变 `继续拍摄`）、中央 **自绘大圆形快门** `ShutterButton`（teal 外环 + 米白内盘 + amber 中心点；按下缩放高亮，disabled 灰）、右 `新建会话`。下方快门提示与 `●` 状态行。
  6. **会话卡**：session id、状态 chip、照片数/字节、IMU 行数/段数、目录与开始/整理时间、ZIP 文件名/大小/sha256 前缀、`重建 ZIP`、`转发标定包 (ZIP)`。
  7. **IMU 双卡**：ACC（m/s²）/ GYRO（rad/s）分轴实时值，轴色 X=teal、Y=amber、Z=violet；每秒刷新 Hz/样本数/时间戳；`● AUTO REC · IMU CSV` / `■ COMPLETED` chip。
- **相册页**：会话 Spinner（新→旧，含张数/状态/大小）+ 摘要（张数/大小/IMU 行/状态/创建时间）+ 操作按钮两行：`多选`、`全选`、`删除所选 (N)`、`分享所选照片`、`转发标定包 (ZIP)`、`重建 ZIP`、`刷新/恢复`；状态行；**3 列圆角缩略图网格**（`BitmapFactory` 采样目标 ~360px，EXIF Orientation 8 种矩阵旋转，`LruCache` 上限 `min(24MB, maxMemory/8)`，双线程后台 + tag 防错位；空状态大字提示）；详情弹窗（大图 + 可滚动元数据摘要 + `分享此照片`/`删除这张`/`关闭`）；底部操作提示。
- **诊断页**：3 行 10 个操作按钮（重新扫描标定、导入 JSON、完成整理、新建会话、重建 ZIP、转发标定包、刷新诊断、经典采集页 v0.4、旧版 SLAM v0.3、打开相册）+ 等宽可选中诊断文本：app/device/nativeInfo、标定 Hero 全量、标定目录、当前相机/`factory_estimate`/`device_reference`、当前会话（目录、ZIP、package、IMU 段数、最近 timeline）、IMU 传感器信息、FileProvider authority/分享目录/session 数、旧入口说明。
- 适配：1080×2340 原生截图；另以 `wm size 1080x2244` 实测相册与采集页（见 `screenshot-34/35`），固定底部导航 + insets 遮蔽正常、采集页滚动可达；**未上 Mi 8 SE / Reno10 真机**。返回键在相册/诊断未做“回采集”拦截（会退出 Activity）；属已知未处理小项。

---

## 2. 标定三态（唯一来源 = 导入档案；出厂估算/device_reference 永不改变状态）

`CalibrationProfileStore` 扫描 `<external-files>/calibration/*.json`；`evaluate(cameraId)` 只取 `camera_id == 当前 Camera2 ID` 的档案；同相机多档案时优先级 **FULL > PARTIAL**。相机选定后必须用真实 ID 重评（`onCatalogReady` / Spinner / 重扫都走 `reevaluateCalibration(cameraId)`）。

| 状态 | 条件 | Hero 文案/色 | 含义 |
|---|---|---|---|
| `FULL` | K（3×3，fx/fy>1、无倾斜、末行 `[0,0,1]`）有效 + D（4–14 有限值）有效 **且** R（正交、det>0.8）或 `quaternion_xyzw` 有效 + t（3 有限值）**或**含 `timeshift_s` 的完整外参 | 绿色「已有内部参数」/ `CALIBRATED · 完整标定档案` | 可供后续标定/VIO 使用的内部参数档案 |
| `PARTIAL` | K/D 有效，但 R/t（或四元数+t）缺失/无效 | 琥珀「已导入相机内参，尚缺相机-IMU 外参」/ `INTRINSICS ONLY · 仅相机内参` | 只有内参；**不可**当 VIO 内部参数 |
| `NONE` | 无匹配档案，或档案无效、缺 `camera_id` | 中性「未标定」/ `UNCALIBRATED · 仅出厂估算` | 仅显示 Camera2 出厂焦距估算（非标定） |

- 约定写入详情与 `BUILD_INFO`：**`p_imu = R · p_cam + t`**；`timeshift_s = t_imu − t_cam`（仅记录，不做运行时时间对齐/插值）。
- `verified` / `verification.status` **仅展示**，不影响三态；三态只由 K/D + R/t 完整性 + `camera_id` 匹配决定。
- **明确不参与状态**：`StudioMetadata.factoryEstimate`（fx≈f·activeW/sensorW、fy≈f·activeH/sensorW、cx/cy=active/2；`is_calibration:false`）与 `StudioMetadata.deviceReference`（Camera2 `LENS_POSE_ROTATION/TRANSLATION/REFERENCE`、`LENS_DISTORTION`、`SENSOR_INFO_TIMESTAMP_SOURCE`；`is_camera_imu_joint_calibration:false`）。它们只作参考并随 sidecar/manifest/快照输出。
- **档案 schema**：`xunjing.calibration_profile.v1`；测试档案使用 `profile_id`、`camera_id:"1"`、`source`、`calibrated_at`、`verified`、`verification{status,note}`、`intrinsics{model,image_size:[w,h],K,D}`、`extrinsics{convention,frame,R,t,quaternion_xyzw,timeshift_s,note}`。兼容 PC 工具字段 `camera_matrix_K` / `distortion_coefficients` / `image_size` / `created_utc`，**但缺 `camera_id` 不匹配任何相机**（PC 工具样例仅作解析兼容参考，不能自动匹配）。
- 测试档案（`tests/studio-profiles/`，同时复制到 `artifacts/v1.0.0-studio/device-run/profiles/`，**合成数据，NOT a real calibration，不可用于 VIO**）：
  - `profile_partial_cam1.json` → `sim_partial_cam1_v1`，K=[[1914,0,928],[0,1914,696],[0,0,1]]、D=[0,0,0,0,0]、image_size [1856,1392]，无 extrinsics；
  - `profile_full_cam1.json` → `sim_full_cam1_v1`，同上 K/D + `R=I`、`t=[0.012,-0.025,0.004]`、`quaternion_xyzw=[0,0,0,1]`、`timeshift_s=0.0`、verified=true（仅测试语义）。
- **实测状态迁移**：全新 0 档案 → `NONE`；`adb push` partial 到 `files/calibration/` + `重新扫描标定` → `PARTIAL`（`screenshot-08`/`ui-03`）；再 push full + 重扫 → `FULL`，选 `sim_full_cam1_v1`（`screenshot-10`/`ui-05`）。第一张照片在 PARTIAL 状态拍下（sidecar `calibration.state=PARTIAL`，后经相册删除，样张保留在 `device-run/deleted-photo-example/`）；其余 4 张、继续拍摄 1 张及快照均为 FULL。
- 每次重评更新 Hero、当前会话 `calibration_profile_snapshot.json`、manifest `calibration_profile`；**已拍 sidecar 保留拍摄时状态**，新拍用当前状态。
- 导入按钮：`ACTION_OPEN_DOCUMENT`（application/json / text/plain / octet-stream）→ `importBytes` 写入 `calibration/` → 重扫；**模拟器未实际走系统 picker**，自动扫描 + 按钮重扫已实测。

### 会话快照 `calibration_profile_snapshot.json`

每会话一份（`xunjing.calibration_snapshot.v1`）：`state`、`state_label`、`short_chip`、`camera_id`、`matched_profiles`、`scanned_profiles`、`reason`、`profile_id/file`、`profile`（含原始 K/D/R/t/四元数/timeshift）、`factory_estimate_not_calibration`、`device_reference_not_camera_imu_calibration`、notes。新会话创建/标定重评时原子写入。

---

## 3. 采集管线与 metadata 契约

### 3.1 相机（复用并扩展 v0.4 的 Camera2 逻辑）

- 权限 → `CameraCatalog.enumerate()`（`CameraCharacteristics` 新增读取 `SENSOR_INFO_PIXEL_ARRAY_SIZE`、`SENSOR_INFO_ACTIVE_ARRAY_SIZE`、`LENS_POSE_ROTATION/TRANSLATION/REFERENCE`、`LENS_DISTORTION`、`SENSOR_INFO_TIMESTAMP_SOURCE`、`OIS_MODES`、`AF_AVAILABLE_MODES` 等）→ `CameraRanking` 推荐 ID 1（后置、LEVEL_3、1856×1392、7 种 JPEG、35.7mm eq、f/2.8、score 1365）。
- `TextureView` 预览（4:3 竖屏、圆角、SurfaceTexture 变换按显示旋转）+ `ImageReader` JPEG；`TEMPLATE_STILL_CAPTURE`，`JPEG_ORIENTATION` = 90（配置对应；实际 EXIF Orientation=6 经 `ExifInterface` 回读），`JPEG_QUALITY=95`；`onCaptureCompleted(TotalCaptureResult)` 与 `Image.getTimestamp()` 联动；`mCapturing` 互斥；结果/图像谁先到都会汇总，结果最多等 900ms，整体超时 15s；`onCaptureFailed/onCaptureSequenceAborted` 清理并提示。
- 生命周期：`onPause` 停 IMU segment + 关闭相机；`onResume` 重新注册传感器；切到设置/旧页/后台后再回会拆成新 IMU segment（manifest `imu.segments[]` 记录，实测 session2 出现多段 pause）。`onDestroy` 停线程与 executor。
- 所有会改变相机/会话的回调带 `mCameraGeneration`，旧 generation 不更新 UI/不保存。

### 3.2 单张照片与 sidecar（`xunjing.photo_sidecar.v1`）

文件命名：`IMG_<yyyyMMdd_HHmmss_SSS>_cam<cameraId>.jpg` + **同名 `.json`**；同一 `session_<yyyyMMdd_HHmmss>` 目录。

**JPEG 写入后**：读真实 EXIF Orientation/尺寸 → sha256/字节 → 写 sidecar（原子写）→ 追加 manifest `photos[]` → timeline `photo_saved` → logcat `PHOTO_SAVED …` → UI 刷新（张数/快门恢复/会话卡/相册/诊断）。

sidecar 字段（实拍样本见 `device-run/session_evidence/session_20261228_045414/IMG_20261228_045640_609_cam1.json`）：

- `schema/sidecar_version/session_id/photo_file/sidecar_file/saved_utc_*`
- `photo{file,bytes,sha256,width,height,exif_orientation,exif_orientation_degrees,jpeg_orientation_requested,captured_at_utc_ms/iso}`
- `device`（app 1.0.0/code5、设备/ABI/API/构建指纹等）
- `camera` + `camera_characteristics`（`StudioMetadata.cameraSpecs`：Camera2 ID、facing、hardware level、焦距/35mm eq、光圈、传感器物理尺寸、pixel array、active array、JPEG 尺寸列表/所选出图尺寸、预览尺寸、sensorOrient、AF/flash/能力、镜头畸变/位姿、timestamp source 等）
- `factory_estimate`（`is_calibration:false` + caveat）、`device_reference`（`is_camera_imu_joint_calibration:false` + note）
- `capture_result`（**真实 `TotalCaptureResult`**，非合成）：`available`、`reason`、`sensor_timestamp_ns`、`exposure_time_ns`、`sensitivity_iso`、`focus_distance_diopters`、`focal_length_raw`、`ae_mode/name`、`af_mode/name`、`awb_mode/name`、`control_mode`、`flash_mode/name`、`lens_state`、`ae_exposure_compensation`、`crop_region`、`jpeg_orientation_requested`、`missing_fields[]`（缺失时为 null 并列入）；`result` 超时缺失则 `available:false` + `reason`。
- `image{timestamp_ns,width,height,exif_orientation,…}`
- `timebase{sensor_timestamp_source[+name],realtime_timebase,sensor_timestamp_ns,image_timestamp_ns,sensor_minus_image_timestamp_ns,capture_utc_ms/iso,capture_elapsed_realtime_ns,capture_nano_time,note}`：Camera `SENSOR_TIMESTAMP` 与 `Image.getTimestamp()` 为设备 ns；`SENSOR_INFO_TIMESTAMP_SOURCE=REALTIME(1)` 时与 IMU `SensorEvent` 时间基一致，可直接比较；本机实测 **image timestamp == SENSOR_TIMESTAMP**（如 `282799843476`）。
- `calibration`（当前 `CalibrationProfileStore` 信息：state、label、profile_id/file、verified、source、K/D、R/t 有效性、timeshift、reason、caveat、`snapshot_at_capture_state`）+ `calibration_profile_snapshot`（拍摄瞬间完整快照）
- `imu_nearest`（`StudioMetadata.imuNearest`）：`available`、`camera_sensor_timestamp_ns`、`accel{timestamp_ns,x,y,z,capture_elapsed_ns,delta_vs_camera_sensor_ts_ms,delta_vs_capture_elapsed_ms}`、`gyro{…}`、`comparable_to_camera_sensor_ts`、`timebase_note`；**不插值**，只是最近样本与 Δ（本机约 −50 ms / −30 ms 量级，GAME 20ms + 调度）；读取线程安全快照。
- `notes[]`（删除联动、参考字段声明）。

**实测单张**（`IMG_20261228_045640_609_cam1.jpg`）：JPEG 59,972 B、1856×1392、EXIF Orientation=6；`capture_result`: `sensor_timestamp_ns=282799843476`、`exposure_time_ns=4291371`、`sensitivity_iso=100`、`focus_distance_diopters=20.0`、`focal_length_raw=3.3`、`ae_mode_name=ON`、`af_mode_name=CONTINUOUS_PICTURE`、`awb_mode_name=AUTO`、`crop_region=[0,0,1856,1392]`、`missing_fields=[]`；`timebase.realtime_timebase=true`、source=REALTIME；`imu_nearest.comparable_to_camera_sensor_ts=true`。

### 3.3 会话、自动 IMU、完成整理 / 继续拍摄 / 新建会话

- 启动：`loadAllSessions()`（新→旧）；无会话 → 新建；有会话 → **恢复最新会话**（无论 recording/completed）。重建/冷启动不会丢会话；completed 仍可继续。
- 新会话：立即创建目录、写初始 `session_manifest.json`（state=recording、camera、factory/device_reference、calibration snapshot 引用、空 photos/timeline）、写 `calibration_profile_snapshot.json`、**自动启动 IMU 传感 + `ImuCapture.startCsv(session.dir)`**（SENSOR_DELAY_GAME，约 50Hz；权限无需运行时）。创建后即使用户不拍照也开始 IMU 自动记录。
- `imu.segments[]`：`{file,meta_file,state,started_utc_ms/iso,started_elapsed_realtime_ns,stopped_* ,rows,rows_accel,rows_gyro,span_s,rate_hz_accel,rate_hz_gyro,error,stop_reason}`；`imu{auto_recording:true,requested_delay,segments,total_rows,total_span_s,sensors{accelerometer,gyroscope}}`。CSV 表头 `timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy`；**按到达顺序写入**，accel/gyro 交错可差 ≤10ms，每传感器时间戳严格递增（20ms 步进，实测 delta 恒 20,000,000 ns）；原始值未标定。
- **完成整理**：停 IMU segment（flush/close CSV）→ state=completed + finalized UTC/elapsed → timeline → 写 manifest → 生成 ZIP（`Documents/xunjing_share/<session>_calibration_package.zip`）→ 更新 package 字段/UI/日志 `ZIP built`。**快门仍可用**：对 completed 会话按快门或 `继续拍摄` → `SESSION_CONTINUED` + 新 IMU segment + state=recording；新照片沿用当前标定状态。
- **新建会话**：若当前 recording，先停 IMU、置 completed、保存并异步为旧会话生成 ZIP；随后创建新会话（新 id/目录/manifest/快照/IMU）；`session2` 实测由此创建。
- **重建 ZIP**：可随时从当前磁盘内容重建；每次成功后将 `package{file,bytes,sha256,entries,built_utc_ms}` 写回**磁盘 manifest**（ZIP 内 manifest 的 `package.sha256` 为 null——包内无法包含自身哈希；磁盘 manifest 为权威）。清理/删除后 ZIP 重建。
- 异常：`onPause` 分段的 stop_reason=`pause`；`完成整理`=`finalize`；`新建会话`=`new_session`。

### 3.4 实测会话（`device-run/session_evidence/`）

**session_20261228_045414（completed，最终 5 张）**：`timeline` 类型依次：
`imu_segment_started, imu_segment_stopped, imu_segment_started, photo_saved×5, imu_segment_stopped, session_finalized, photo_deleted, session_continued, imu_segment_started, photo_saved, imu_segment_stopped, session_finalized`

- 照片（最终）：`IMG_20261228_045640_609`, `…045643_932`, `…045647_015`, `…045650_096`, `…050814_388`（前 4 张 FULL，第 5 张为继续拍摄 FULL）。
- 已删除：`IMG_20261228_045544_474_cam1.jpg`（PARTIAL 时拍下）+ 同名 sidecar；从相册多选确认删除，真实删除 JPG+JSON，manifest/ZIP 均移除；删除后 ZIP 从 18 条变 14 条（144,141 B），继续拍摄并整理后回 18 条 164,212 B。样张与 PARTIAL sidecar 保留于 `device-run/deleted-photo-example/`，用于证明 PARTIAL 拍摄状态与删除前 ZIP。
- IMU 3 段：`imu_20261228_045414.csv`（8 行：4 accel + 4 gyro，span 0.069s，pause）；`imu_20261228_045429.csv`（**15,550 行：7,774 accel + 7,776 gyro，span 155.501s，50.1 Hz**，finalize）；`imu_20261228_050814.csv`（**917 行：458 accel + 459 gyro，span 9.16s**，finalize，继续拍摄后）；合计 **16,475 行**。
- 快照：最终 `state=FULL`、`profile_id=sim_full_cam1_v1`、`matched_profiles=2`、`scanned_profiles=2`。会话 manifest 的 `calibration_profile` 同步 FULL。
- ZIP `session_20261228_045414_calibration_package.zip`：**164,212 B / 18 条 / sha256 `effa67a0544e718f2964e19419b721dce88e68d5aaacdec1dc88e6d3a603ca1a`**；条目 = 5 JPG + 5 sidecar + snapshot + 3 CSV + 3 meta + manifest（`<session_id>/…`）；ZIP CRC 全通过；除 ZIP 内 manifest 的 package 字段外，所有条目与磁盘文件逐字节一致；不含已删除 `045544`，含继续拍摄 `050814`。
- 会话 manifest（21,724 B）字段：`schema, app_version/code, session_id, state, created/started/finalized UTC + elapsed ns, updated, photo_count, photos[], timeline[], device, camera, factory_estimate, device_reference, calibration_profile, calibration_profile_snapshot_file, imu{…}, package{file,built_utc_ms,sha256,bytes,entries}, notes`。`photos[]` 每项含 `photo_file/sidecar_file/bytes/sha256/width/height/exif_orientation/captured_at_utc_*/image_timestamp_ns/sensor_timestamp_ns/camera_id/calibration_state/profile_id/imu_nearest_available/imu_nearest/sidecar_schema`。

**session_20261228_050836（recording，新建会话）**：0 张、FULL 快照、自动 IMU `auto_recording=true`、`total_rows` 随运行增长（拉回时 17 文件，含多段 pause 的 CSV+meta）；在 gallery 显示空状态；用于验证新建会话、多会话 Spinner 与空状态。

---

## 4. 相册：缩略图 / 详情 / 多选删除 / 重建 / 恢复

- 会话 Spinner 默认当前会话；切换会话清空选择；摘要实时从 manifest/磁盘计算。
- 缩略图：后台两线程 `BitmapFactory` 采样（按目标宽度计算 `inSampleSize`），**按 EXIF Orientation 旋转/翻转**（本机 6 → 90°），圆角由 `clipToOutline`；`LruCache`（KB 计，上限 min(24MB, maxMemory/8)）；`tag` 校验防复用错位；未解码前深色占位。
- 详情：`AlertDialog`（深色主题）显示 EXIF 方向校正后大图（采样 ~900px）+ 可滚动等宽摘要（文件/大小/像素/EXIF/路径、CaptureResult、标定、最近 IMU、时基、CameraCharacteristics）+ 分享此照片 / 删除这张 / 关闭。实测通过（`screenshot-16`、`ui-26`）。
- 多选：`多选` 切换或长按进入；点选切换；`全选`（再点取消全选）；选中项右上 ✓ teal 徽标；`删除所选 (N)` 红色可用；`分享所选照片` 可用。
- 删除（真实删除，不可撤销确认框）：确认“删除并重建 ZIP” → 后台串行 IO：逐张删 JPG + 同名 sidecar → 更新 manifest `photos[]` → timeline `photo_deleted` → 重新扫描同步 → `buildZip` → 更新 package → 回 UI 刷新会话/相册/诊断。实测删除 1 张：磁盘 5→4 对 JPEG/JSON、manifest photos=5→4、timeline 加 `photo_deleted`、ZIP 18→14 条/164,212→144,141 B、sha 变化、删除照片不在 ZIP；后续继续拍摄 + 整理恢复到 18 条/164,212 B。
- 空状态：新会话 0 张时显示“本会话还没有照片 / 回到采集按下快门；或点刷新恢复重新扫描磁盘 + 目录路径”。实测 `screenshot-27`。
- `刷新/恢复`：重新 `loadAllSessions()`（`syncManifest` 以磁盘 JPG+sidecar 补齐/去除条目），重置选择/多选并刷新；**自动路径**（切页、重装/重启、删除后）已多次实测；**专属按钮未单独点击**。
- `重建 ZIP`：独立按钮已实现，逻辑与删除/整理/分享路径共用并实测；**按钮本身未单独点击**。
- 说明：测试中发现并修复“多选模式下删除按钮被错误禁用”的 bug；修正 `updateGalleryChrome` 的启用条件后实测通过。截图 `screenshot-17/18/19` 为修复后构建。
- 已知小项：`screen-rotation` 锁定竖屏；无回收站/撤销；删除前请先分享/导出 ZIP。

---

## 5. 分享（自写只读 FileProvider + 系统 chooser）

- **不引入 AndroidX**：自写 `XunjingFileProvider`（`ContentProvider`，authority `com.xunjing.slam.fileprovider`；`exported=false`、`grantUriPermissions=true`；只读；支持 `external_files`/`internal_files`/`cache` 根；URI 形如 `content://com.xunjing.slam.fileprovider/external_files/Pictures/xunjing_capture/<session>/<file>`；规范化路径防穿越；`getType` 映射 zip/jpg/json/csv；`query` 返回 `DISPLAY_NAME/SIZE`，供接收方/chooser 预览）。
- 资源 `res/xml/file_paths.xml` 与 manifest `android.support.FILE_PROVIDER_PATHS` meta-data 保留作兼容描述；实际路径解析由自写 provider 完成（release 资源路径被 AGP 缩短为 `res/8K.xml` 等，资源表仍为 `xml/file_paths`，已校验）。
- 分享时**每个 Intent 自带** `FLAG_GRANT_READ_URI_PERMISSION` + `ClipData`（URI + 文本）；不 `grantUriPermission` 给任意包、不导出 provider、不申请 `QUERY_ALL_PACKAGES`。
- **照片（多选）**：`ACTION_SEND_MULTIPLE`、`type=image/jpeg`、`EXTRA_STREAM=ArrayList<Uri>`（JPEG），`ClipData` 额外附每张同名 sidecar JSON URI；`EXTRA_SUBJECT/EXTRA_TEXT` 说明 sidecar 与完整 ZIP 获取方式；`Intent.createChooser(…, "分享所选照片 · N 张")`。实测选 2 张 → chooser `Sharing 2 images`（`screenshot-21/31`、`ui-19`）；logcat：`SHARE_PHOTOS action=SEND_MULTIPLE type=image/jpeg count=2 sidecars=2 uris=[content://…] flags=GRANT_READ_URI_PERMISSION`（`logcat-share-photos.txt`）。
- **单张**：详情 → `分享此照片` → `ACTION_SEND` + `EXTRA_STREAM` JPEG URI + sidecar 于 `ClipData`；chooser `Sharing image`（`screenshot-28`、`ui-27`）；logcat `SHARE_SINGLE_PHOTO … sidecarIncluded=true`。
- **标定包 ZIP**：`转发标定包 (ZIP)` 先确认会话 ZIP 最新（必要时重建）→ `ACTION_SEND`、`type=application/zip`、`EXTRA_STREAM=zip URI` + `ClipData` + `EXTRA_SUBJECT/TEXT`；chooser `Sharing 1 file` + zip 文件名（`screenshot-22/33`、`ui-44`）；logcat `SHARE_ZIP uri=content://… type=application/zip flags=GRANT_READ_URI_PERMISSION bytes=164212`（`logcat-share-zip.txt`）。
- **QQ/微信**：模拟器未安装 QQ/微信，chooser 仅出现 Quick Share / Drive / Maps / Messages / Photos / Bluetooth / Gmail 等。**未伪造发送成功**；真实 QQ/微信投递需在装有目标 App 的真机复测（本实现不查询包名，系统 chooser 会列出接受该 MIME 的已安装应用；如目标 App 不接受 `application/zip` 或 `image/jpeg`，由其自身过滤决定）。
- 关闭 chooser（BACK）后回到相册；测试中一次连续 BACK 从相册退回桌面，故后续改为先确认焦点再 BACK；非崩溃。

---

## 6. 诊断页与旧入口

- 实时文本：`nativeInfo: xunjing_slam 1.0.0 | abi=arm64-v8a | api=26 | … | jni=3 | slamCore=integrated(synthetic) | engine=stereo-inertial-iekf/0.1.0 | vo=stereo_vo | opencv=4.10.0`；标定全量、当前相机/device_reference、会话目录/ZIP/package/IMU 段/timeline 末 8 条、传感器、FileProvider 与分享目录、session 数。
- 操作按钮：重新扫描标定 / 导入 JSON / 完成整理 / 新建会话 / 重建 ZIP / 转发标定包 (ZIP) / 刷新诊断 / 经典采集页 (v0.4) / 旧版 SLAM (v0.3) / 打开相册。
- **经典采集页**：`CaptureActivity`（v0.4 浅色 UI，保留原 Camera2+手动 IMU CSV 逻辑）。为避免旧页会话目录污染 Studio 相册/恢复逻辑，v1.0 中把其会话根目录改为 `Pictures/xunjing_capture_classic/`（旧数据目录不改动；v0.4 历史 APK 行为不变）；同时 `StudioSessionStore.loadAllSessions` 忽略既无 `session_manifest.json` 又无 JPEG 的空/遗留目录。实测：诊断点按钮 → `CaptureActivity` 获得焦点并 `CAMERA_READY id=1`（`screenshot-29`）→ BACK → Studio；不再产生 Studio 垃圾会话（测试中旧构建留下的一处空目录已清理，并验证仅 2 个真实会话）。**注意**：v0.4 报告的 `xunjing_capture` 路径用于 v0.4 APK；v1.0 经典入口的新路径为 `xunjing_capture_classic`。
- **旧版 SLAM**：`MainActivity`（v0.3 原生壳/JNI/合成 IESKF/特征 VO 入口）仍可打开，UI 显示 “寻径 · XUNJING / SLAM 原生壳 / v1.0.0 · arm64-v8a · release / JNI 库已加载，nativeInfo() 调用成功”（`screenshot-30`）；返回 Studio。旧 SLAM 的 nativeInfo 随版本元数据为 1.0.0；C++ 源码未改。
- 保留的旧入口均已 `exported=true`（供显式 `am start` 调试）；无 launcher filter（唯一 launcher 为 StudioActivity）。

---

## 7. 模拟器实测记录（Android Emulator 36.5.10 / AVD xj_api35_x / Android 15 API 35 x86_64 + libndk_translation）

**环境**：headless WHPX；back camera emulated ID `1`（1856×1392、LEVEL_3、7 种 JPEG、35.7mm eq、f/2.8、sensor orientation 90°）；Goldfish accel/gyro（GAME 20ms ≈50Hz）。`arm64-v8a` APK 经 libndk_translation 运行，`primaryCpuAbi=arm64-v8a`、`nativeInfo abi=arm64-v8a`。

**主流程（均实际执行）**：
1. `adb install -r` → `pm clear` → 冷启动 → **系统 CAMERA 权限框**（`screenshot-01`/`ui-01`）→ “While using the app” → 授权成功 → 枚举 `getCameraIdList=[1]`、`ENUM usable id=1 … maxJpeg=1856x1392 jpegSizes=7` → `CAMERA_READY` / LIVE HUD（FPS 28.5）→ 初始 `NONE` hero（`screenshot-02`）。
2. 切「诊断」：uiautomator 恢复可用（相机已关）；`state=NONE`（`screenshot-04`/`ui-02`）。
3. `adb push profile_partial_cam1.json` 到 `files/calibration/` → 点 `重新扫描标定` → `state=PARTIAL`；回采集 → 琥珀 hero（`screenshot-08`）；滚到快门，拍 **第 1 张**（`PHOTO_SAVED … calib=PARTIAL`；sidecar 14,515 B）。
4. push `profile_full_cam1.json` → 重扫 → `state=FULL`、匹配 2 选 full；回采集 → 绿色 hero（`screenshot-10`）、FPS ~25；滚到快门，连拍 **4 张**（共 5 张；`PHOTO_SAVED` ×5，均 1856×1392 EXIF=6，约 60KB）。
5. 诊断 `完成整理` → `IMU_SEGMENT_STOP … rows=15550` → `SESSION_FINALIZED photos=5` → `ZIP built … 157899 bytes … entries=16`（首次整理；2 段 IMU，8 + 15550 行）→ 文件拉回校验。
6. 相册：网格 5 张（EXIF 校正后）；详情弹窗；多选 1 张 → `删除并重建 ZIP` → 确认 → `DELETE photo… jpgDeleted=true sidecarDeleted=true` → `ZIP built 144141 bytes entries=14`；磁盘/清单/ZIP 验证删除真实生效（4 张）。
7. 分享：多选 2 张 → chooser `Sharing 2 images`；单张 → `Sharing image`；转发 ZIP → chooser `Sharing 1 file`；保存截图/UI dump/logcat URI 授权。
8. 回采集：HUD 显示 `4 张 · 已整理`，左键 `继续拍摄`；**按快门**（completed 会话）→ `SESSION_CONTINUED` + 第 3 段 IMU（`imu_20261228_050814.csv`）→ 新照片 `…050814_388`（count=5）→ 诊断 `完成整理` → `rows=917` → `ZIP built 164212 bytes entries=18`（`sha effa67a0…`）。
9. 诊断 `新建会话` → `session_20261228_050836`（recording、0 张、FULL 快照、自动 IMU 段）；相册列 2 个会话，切新会话显示空状态（`screenshot-26/27`）。
10. 旧入口：`经典采集页 (v0.4)` → CaptureActivity 焦点/相机就绪/截图 → 返回；`旧版 SLAM (v0.3)` → MainActivity 焦点/截图（v1.0.0）→ 返回。**再启动恢复最新会话**（`SESSION resume latest id=session_20261228_050836 state=recording`）。
11. `wm size 1080x2244` → 相册/采集截图 → `wm size reset`。
12. 拉取会话/共享 ZIP、logcat、meminfo、proc status、dumpsys package；停模拟器并清理 `subst X:`、`%TEMP%\avd` junction、lock 文件。

**量化结果**：
- 最终照片：**5 张**（4 张 FULL + 继续拍摄 1 张 FULL；曾拍 5 张含 1 张 PARTIAL，后被删除；整个运行共成功生成 6 次 JPEG+sidecar，其中 1 次随相册删除）。
- sidecar 校验（5/5）：sha256/bytes 匹配；1856×1392；EXIF 6；FULL；`capture_result.available=true`；`missing_fields=[]`；`timebase` REALTIME；`imu_nearest` 双侧可用；`factory_estimate.is_calibration=false`；`device_reference.is_camera_imu_joint_calibration=false`。
- IMU：会话 1 共 16,475 行（3 段：8 / 15,550 / 917）；主段 50.1Hz，accel/gyro 严格 20ms 间隔；会话 2 自动记录多段。
- 分享：3 类 Intent（多选 JPEG / 单张 JPEG / ZIP）均实际打开系统 chooser；URI 均指向自写 FileProvider，带读授权日志。
- 内存最终快照：TOTAL PSS **58,109 kB**、TOTAL RSS **164,864 kB**、VmHWM/VmRSS **170,916 kB**、Native Heap 23,740 kB、Java Heap 4,200 kB、Threads 28（单次，非泄漏/长时间测试）。
- 持久化 logcat 文件均无 `FATAL EXCEPTION` / ANR / UnsatisfiedLinkError。全部 UI/设备证据见 `device-run/EVIDENCE_INDEX.md` 与 118 项 `verification.json`。

**未测试/未单独点击**（如实列出）：物理 Mi 8 SE / Reno10 真机；多摄像头切换（模拟器仅 1 摄）；相机打开失败/超时分支（仅代码路径）；`选择 JSON 导入` 系统 picker；`刷新/恢复` 专属按钮；`重建 ZIP` 专属按钮（重建逻辑已通过删除/整理/分享实测）；相机刷新/重开；全部相机详情展开；IMU 高频（FASTEST）模式；长时内存/泄漏；QQ/微信真实投递；返回键在相册/诊断的“回采集”行为（当前会退出 Activity）；旋转（已锁竖屏）。

---

## 8. 校验与复现

```powershell
# 构建（模拟器停止、限 2 workers 的最终 clean 构建；或直接 scripts/build-studio-release.ps1）
$env:ANDROID_HOME='D:\视觉仓储\.toolchains\sdk'; $env:GRADLE_USER_HOME='D:\视觉仓储\.toolchains\gradle-home'
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' -p 'D:\视觉仓储\xunjing\android' --no-daemon --console=plain --max-workers=2 clean :app:assembleRelease

# 打包 + 118 项校验（会重建 artifacts/v1.0.0-studio，验证旧 artifacts、APK/ELF/权限/provider/会话/zip/IMU/UI 证据）
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' `
  'D:\视觉仓储\xunjing\android\scripts\finalize-studio-release.py'
# 结果：118 checks, 118 passed, 0 failed（build-logs/slam-1.0.0-studio/verify-studio-release.log）
```

- `verification.json`：每条检查的 `name/ok/detail`；`BUILD_INFO.json`：完整契约/会话数值/分享/内存/限制。
- 手工复核：`Get-FileHash artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk -Algorithm SHA256` = `f62d23a2…`；`artifacts/v1.0.0-studio/device-run/SHA256SUMS.txt` 覆盖 139 个证据文件（含本索引）；旧 artifacts 校验和逐项通过。
- 构建日志：`build-logs/slam-1.0.0-studio/gradle-clean-assemble-release.log`（最终 37s success）、`gradle-assemble-release-retry.log`、`finalize-console.txt`、`verify-studio-release.log`。
- 校验覆盖：APK CRC/大小/签名/同证书/zipalign 16KB/aapt2 badging+manifest+resource；DEX 字面量（StudioActivity、CalibrationProfileStore、StudioSessionStore、StudioMetadata、XunjingFileProvider、schema 等）；ELF AArch64/6 JNI/NEEDED/16KB 对齐；旧 artifacts 关键哈希 + SHA256SUMS；三态测试档案语义；session1 manifest/timeline/photos/sidecar 逐字段/IMU 统计/ZIP 逐条/快照；session2 自动 IMU；UI dump 文本 & 25 张规范截图；1080×2244；分享日志；权限/包/内存；无 FATAL/ANR。

---

## 9. 使用与导出

- **安装/启动**：`adb install -r artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk`；桌面图标「寻径·影像实验室」→ `StudioActivity`（或 `adb shell am start -n com.xunjing.slam/.StudioActivity`）。
- **标定档案**：把 JSON 放入 `/sdcard/Android/data/com.xunjing.slam/files/calibration/`（`adb push …`，建议 `chmod a+r`；或应用内 `选择 JSON 导入` + 系统文件选择器）→ Hero `重新扫描档案`/诊断 `重新扫描标定`。档案必须有 `camera_id`（当前模拟器/设备相机 ID，如 `"1"`）。无档案时仅显示出厂估算（未标定）。
- **采集**：授予相机 → 确认 Hero 状态 → 滚到预览/快门 → 按快门；完成后 `完成整理` 生成 ZIP；可继续拍或 `新建会话`。数据根：`/sdcard/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/session_<时间>/`；共享 ZIP：`…/files/Documents/xunjing_share/<session>_calibration_package.zip`。
- **导出**：`adb pull <session目录>`（逐文件；或先完成整理再从分享/文件管理器取 ZIP）；清空应用/卸载会删除应用专属外部目录内数据（无相册/MediaStore 副本；删除前请先分享/导出 ZIP）。
- **相册整理**：点图看详情；`多选`/长按 → 选择 → `删除所选 (N)` → 确认“删除并重建 ZIP”；`分享所选照片`；`转发标定包 (ZIP)`；`重建 ZIP`；`刷新/恢复`。
- **经典/旧功能**：诊断 → `经典采集页 (v0.4)`（相机 + 手动 IMU CSV；新会话根 `Pictures/xunjing_capture_classic/`）；`旧版 SLAM (v0.3)`。
- **隐私/权限**：不联网；无网络/存储/媒体/位置/麦克风权限；照片/CSV/JSON 仅写应用专属外部目录；分享才通过临时 URI 读授权暴露所选文件；无 `QUERY_ALL_PACKAGES`。

---

## 10. 限制与诚实声明

1. **仅模拟器实测**：x86_64 Android 15 + libndk_translation；**未在 Mi 8 SE / OPPO Reno10 物理机运行**。1080×2244 仅 `wm size` 软件适配截图（不是真机验证）；Mi8SE/Reno10 上 Camera2 尺寸/曝光/对焦/传感器速率/内存/权限体验需真机复测。
2. **测试标定为合成档案**（`sim_partial_cam1_v1`/`sim_full_cam1_v1`，camera_id 1，K≈1914，R=I/t 小量）；**不是真实标定，不可用于 VIO**。真实设备需以实测标定结果替换；`factory_estimate`/`device_reference` 永不作为标定。PC 工具 schema 仅兼容解析；缺 `camera_id` 不自动匹配。
3. **采集-only**：没有在线标定、VIO、SLAM 融合；旧 SLAM 是保留入口（合成 IESKF/离线 VO 原能力不变）。Studio 的 IMU 仅原始 CSV（未标定、未同步插值、未做尺度/零偏）；`imu_nearest` 只是最近样本与 Δ；Cameara `SENSOR_TIMESTAMP` 与 IMU 时间基在模拟器为 REALTIME 可直接比较，其他机型若 `timestamp_source` 非 REALTIME 不能跨基直接相减（sidecar 已标 `realtime_timebase` 与 note）。
4. **Android 平台限制**：应用专属外部目录随卸载/清数据删除；无公共相册入库；分享目标依赖已安装 App；QQ/微信在本模拟器未安装，未验证实际投递；部分系统 chooser 可能对 `application/zip` 仅显示部分应用；不申请 `QUERY_ALL_PACKAGES`，不做“是否安装 QQ/微信”的探测。
5. **未单独验证的交互**见 §7 末尾（JSON 系统 picker、刷新/恢复、重建 ZIP 专属按钮、相机刷新/重开、全部相机详情、多摄切换、返回键回采集等）；这些代码存在，但不在本次实测断言范围。
6. **原始证据目录含调试中间文件**：失败尝试的 `ui-*.xml` 可能被覆盖为其他界面；以 `EVIDENCE_INDEX.md` 与 `verification.json` 引用的规范文件为准。若干运行时 logcat 行在清除缓冲前未被持久化（删除/首次分享/继续拍摄等），对应结论由磁盘文件、manifest timeline、ZIP、截图/UI dump 与保存的日志共同证明。
7. **构建**：最终 clean 成功需停模拟器并 `--max-workers=2`（主机 clang 曾在模拟器+重负载下 OOM）；功能实测用的是与 clean 重建**逐条目字节相同**的增量构建 `d795d3…`，交付 clean 产物 `f62d23…`。旧 artifacts 未改；v0.4 经典入口会话根路径在 v1.0 改为 `xunjing_capture_classic`（v1.0 行为，不影响旧 APK/旧证据）。
8. **未处理小项**：相册/诊断按 BACK 会退出 Studio（不回采集 tab）；未做撤销删除/回收站；未做多选跨会话；无缩略图磁盘缓存（仅内存）；大图同步解码（~900px）；缩略图目标 ~360px；长时间/大量照片未压测（本次 5 张，内存快照单次）。

---

## 11. 版本与保留

- v1.0.0（本报告）：新增 Studio Launcher、三态标定 Hero、sidecar/会话 manifest/自动 IMU/ZIP、相册多选删除/重建/分享、自写 FileProvider、诊断/旧入口。
- v0.4.0（`README_CAMERA_IMU_CAPTURE.md`，94/94）保留；v0.3.0（`README_FEATURE_VO_ANDROID.md`，离线 VO 100 帧 ATE 4.10mm）保留；v0.2.0（`README_DEVICE_RUN.md` / `README_SLAM_INTEGRATION.md`）保留；v0.1 空壳保留。
- 旧 artifacts 关键哈希与 SHA256SUMS 已在 `finalize-studio-release.py` 中逐项复核；`README_SLAM_INTEGRATION.md` 顶部只追加 v1.0 索引行，旧正文未改。
- 模拟器已停止；`subst X:`、`%TEMP%\avd` junction、lock 文件已清理；工具链清单已追加本轮记录（`.toolchains/logs/toolchain-manifest.txt`）。

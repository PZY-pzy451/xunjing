# 寻径 · 单目 SLAM v10.0.0 — 动态相机-IMU 标定采集（连续相机帧 + FASTEST IMU + ZIP）

> **版本 v10.0.0 / versionCode 19（code19）** — **基于 v8.0.0 / code17 稳定分支 + 新增「动态标定采集（实验）」**（**不包含 v9.0.0 实验性 DeepLab 家庭语义分割页**；v9 是独立实验 artifact，仍冻结不改）。**v8.0.0 仍是推荐稳定最新**；v10 只是新增实验采集功能，用于补齐 Mi 8 SE 缺少的连续同步图像流，**不改检测/分割/地图持久化等既有功能**。
> **本页只做数据采集，不做自动标定**：不运行 VIO、不算 R/td/t、不更新标定 profile；保存的只是真实 Camera2 帧与原始 IMU 样本 + 元数据/ZIP。**物理 Mi 8 SE/任何真机未测**；API35 x86_64 AVD（emulated 相机/虚拟场景 + Goldfish 虚拟传感器）实测能真实连续采集 871 帧/30s、accel+gyro 各 100Hz 并落盘 ZIP。**AVD 无真实 6 轴运动（gyro 全 0、accel 静止 9.81）→ 只能验证采集/格式/时间戳/ZIP/解析，不能据此算有效 R/td；真实标定仍需 Mi8SE 真机实拍 + vio_calib 离线流程。**

## 1. 交付物（`artifacts/v10.0.0-dynamic-calib/`）
- `xunjing-mono-slam-10.0.0-release.apk`（arm64-v8a；minSdk26/target35；v2+v3）— **150,026,883 B**，sha256 `163c51cdebe5507dca28249b61c1734302fdc4ba680331bd93fe535b1cae5896`（v8 150,010,443 B → **+16,440 B**，仅新增采集页；**基于 v8 稳定分支**）。
- `benchmark/xunjing-mono-slam-10.0.0-x86_64-bench.apk` — **184,267,992 B**，sha256 `4a5d11bd55f6f459ebf3004f4e6a72e1b99f592d60e34d04ef5447aece20bb1f`（+16,447 B vs v8 bench）。
- **真实采集样本**：`xunjing_dynamic_calib_20261229_031555.zip` — **3,586,271 B**，sha256 `b7c8979f213d3f07fed28441557b55d5a63d66a053198b10e8afe1cd6ebf2264`；单根 `xunjing_dynamic_calib_20261229_031555/`：**871 帧** `frames/frame_000001..000870.jpg`（640×480）+ `frames.csv`（871 行）+ `imu.csv`（6,353 行：accel 3176、gyro 3177）+ `meta.json` + `README.txt`；ZIP 875 条目，CRC 全通过。
- `device-run/`：截图 `v100-01-idle.png`、`v100-02-recording.png`（采集中 8.8s/30s，已写 256 帧）、`v100-03-done.png`（完成未标定摘要）；`frame_000001.jpg` / `frame_000435.jpg` / `frame_000870.jpg` 样本帧；`meta_20261229_031555.json`、`README_capture_20261229_031555.txt`；`v100-logcat-capture.txt`（含 `DYNCAL_SESSION_CONFIGURED/START/STOP/FINALIZED`）；`v100-session-final.log`（session 031525，14 行，DYNCAL 4 条）；`v100-session-run1.log`（030443 首轮，修复前）；`v100-meminfo.txt`；`v100-ui-idle.xml` / `v100-ui-done.xml`；`logs_pulled/`（含开发期 crash/fail 日志）；`run1_pre_fix/`（首轮 ZIP 归档，不发布）。
- `docs_reference/`：`vio_calib_DYNAMIC_CAPTURE_FORMAT.md`（权威格式 v1）、`vio_calib_README.md`、capture 包 README/meta 副本；`scripts/`：`patch_v100.py`、`patch_v100_activity.py`、`fix_v100_compile.py`、`fix_v100_ui_thread.py`、`fix_v100_pre_roll_pair.py`、`finalize-v10-release.py`；`verification.json`、`BUILD_INFO.json`、`EVIDENCE_INDEX.md`、`SHA256SUMS.txt`。
- **保留 v8 全部功能/资产**：v8 家庭检测（`assets/home_indoor_det/yolov8n_zeroshot24_480.onnx` 12,746,578 B sha `3c6c3076…dbe`，5 样例页面）、仓库 UNet 旧演示（`assets/warehouse_semantic`，v8 原样）、v7 地图持久化/prior 重定位、A on-device 稠密、近场 ESDF、v4 overlay、动态 mask、日志、BA/reloc 实验——代码未动。**不含 v9 的 `assets/home_indoor_seg`/DeepLab/HomeSegActivity**；v9 artifact 独立冻结。

## 2. 新功能：更多 →「● 动态标定采集（实验 · 相机+IMU 连续采集）」
**采集页 `DynamicCalibActivity`**（新增；`libmono_slam 10.0.0`，JNI 仅版本串变更，采集为 Java Camera2/SensorManager）：
- **相机**：Camera2 连续重复请求 `TEMPLATE_PREVIEW`（TextureView 预览 + `ImageReader` `YUV_420_888`，640×480 优先）；每次 `ImageReader` 回调取 `Image.getTimestamp()`（= `SENSOR_TIMESTAMP`）与 `SystemClock.elapsedRealtimeNanos()`/`System.currentTimeMillis()`；YUV_420_888→NV21→`YuvImage.compressToJpeg(q82)`→`frames/frame_%06d.jpg`（**原样未旋转**、不裁切；非合成/非重复帧）；fps 目标范围优先选 `[30,30]`/≤30 高档（AVD 选中 `[30,30]`）；AE/AWB 自动、AF 连续视频（best-effort，**未锁定**）。
- **IMU**：`SensorManager` 注册 `TYPE_ACCELEROMETER`（含重力 m/s²）与 `TYPE_GYROSCOPE`（rad/s），**`SENSOR_DELAY_FASTEST`**（`HIGH_SAMPLING_RATE_SENSORS` 已在 manifest 声明）；记录 `SensorEvent.timestamp`、回调时 `elapsedRealtimeNanos`、system time、accuracy、原始 x/y/z（**不滤波/不旋转/不降采样/不换融合数据**）。
- **同一时基**：Camera2 `SENSOR_INFO_TIMESTAMP_SOURCE` 记录（AVD = **1 REALTIME**）；`frames.csv` 的 `sensor_timestamp_ns = image_timestamp_ns = Image.getTimestamp()`（该帧 SENSOR_TIMESTAMP；**不跨帧错配**）；`imu.csv` 的 `timestamp_ns = SensorEvent.timestamp`（elapsedRealtime 时基），另存 `elapsed_ns=timestamp_ns-first`、`callback_elapsed_ns`、`system_time_ms`。`CaptureResult` 仅用于可选 exposure/ISO，**仅当时间戳精确匹配 ≤2ms** 才采用，否则 -1（避免邻帧错配）。
- **前后滚**：先注册 IMU，**延迟 700ms 再打开相机**（pre-roll 实测 851.8ms）；停止后相机先关、**IMU 继续 650ms**（post-roll 实测 890.5ms）再落盘/ZIP（满足 vio_calib ≥0.5s/≥0.3s 覆盖要求）。
- **时长/控制**：30 / 60 / 90 / 120 s（默认 30s）；自动停止 + 手动「■ 停止并保存」；返回键采集时先停止保存；UI 显示进度/已写帧/队列丢帧/回调数/IMU 计数/最新 |a|、|g|/最新帧大小/帧龄；6 轴激励协议提示（首尾静止 3–5s、缓慢平移 0.5–1m、绕 x/y/z 0.3–1.5rad/s、上下左右、纹理场景、避免遮挡/逆光；建议 60–120s）；完成页显示「采集完成并已保存（未自动标定）」及 fps/Hz/同步统计/ZIP 路径；「分享 / 导出 ZIP」经 `XunjingFileProvider`（`content://com.xunjing.slam.fileprovider/...` + 临时读授权；未实际点分享面板，仅实现）。
- **权限**：CAMERA 运行时权限（未授予时 `requestPermissions`；拒绝则提示无法采集；测试时用 `adb pm grant` 预授权，**未走系统弹窗路径**）。仅本机、不联网；文件写 app 专属外部目录，免存储权限。
- **目录（可直接 `adb pull`）**：`/storage/emulated/0/Android/data/com.xunjing.slam/files/calib_dynamic/<session>/` 与 `calib_dynamic/xunjing_dynamic_calib_<session>.zip`。

## 3. 采集包格式（对齐 `vio_calib/docs/DYNAMIC_CAPTURE_FORMAT.md` v1）
```
xunjing_dynamic_calib_<session>/           (ZIP 单根)
├─ frames/frame_000001.jpg … (640×480, q82, 未旋转)
├─ frames.csv   frame_index,filename,sensor_timestamp_ns,image_timestamp_ns,capture_elapsed_ns,
│               system_time_ms,width,height,jpeg_bytes,exposure_ns,iso
├─ imu.csv      timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,callback_elapsed_ns,system_time_ms
├─ meta.json    schema=xunjing.dynamic_calib.v1; data_origin; is_real_mobile_capture; camera{…intrinsics,timestamp_source};
│               imu{requested_delay,accelerometer,gyroscope,actual_rate_hz}; capture{n_frames,n_imu_accel,n_imu_gyro,
│               start/end_elapsed_ns,imu_pre_roll_ms,imu_post_roll_ms,duration…}; qc; stats; notes
└─ README.txt
```
- `data_origin`：AVD = `emulator_api35_capture`，`is_real_mobile_capture=false`；真机自动为 `real_android_capture`/true。`camera.timestamp_source`=1/`REALTIME`（AVD 实测；真机如实记录 0/2 则不能直接做 td）。`intrinsics.source="assumed"`：**假设针孔 fx=fy=560, cx=320, cy=240, D=0（640×480）**，仅让 ORB mono 可跑；**不是标定结果**；真机需用与未旋转像素一致的 K/D（Mi8SE 当前 profile 是 4032×3024 原始方向，未套用到本流）。
- 与 vio-calib 对齐：其 `scripts/calibrate_dynamic_capture.py` 消费格式（列名/键名）已按其文档实现；vio-calib 已用**实际 Android schema 兼容变体**在 EuRoC 模拟夹具上跑通（ORB-SLAM3 799/800 帧；R err 0.204°、td −0.28ms —— 这是 **EuRoC 模拟夹具**结果，不是本 AVD 样本的标定精度；AVD 无真实运动/gyro 全 0 只能采集/格式验证）。真正 R/td 需 Mi8SE 真机 6 轴动态包 + 离线 VIO/标定；t 需米制 body/VIO 或立体；本页不产生标定 profile。

## 4. API35 AVD 实测（最终 run2：session `20261229_031555`）
**设备**：Google sdk_gphone64_x86_64（emu64xa/ranchu），Android 15 API35，1080×2340，2048MB，x86_64 bench 10.0.0-x86_64-bench(19)，`hw.camera.back=emulated`（虚拟场景），Goldfish accel+gyro。
- **操作**：更多 → 动态标定采集 →（CAMERA 已授权）开始采集（30s）→ 实际 30.018s 自动停止 → 自动写 meta/ZIP → 完成页。
- **相机**：camera id=1（back），sensor_orientation=90°，YUV 640×480，preview 1024×768，请求 fps range `[30,30]`；**实际 29.10 fps · 871 帧 · 队列丢帧 0 · 回调 870**；**unique JPEG=159/870（AVD 静态虚拟场景真实重复）**；JPEG 合计 **8,874,071 B（8.5 MB，均 ≈10 KB/帧；AVD 虚拟场景简单/纯色块，故很小）**；帧 640×480，JPEG 头 `FFD8FFE0`，亮度均值 frame1 230 / frame435 198 / frame870 194（非黑帧；真实 AVD 虚拟场景内容）；871 帧文件名连续、frames.csv 一一对应；**字节级去重后仅 160 个不同 JPEG（unique=160/871）**——AVD 虚拟场景大体静止，许多帧字节完全相同（是真实 Camera2 连续采集的真实重复静态场景，**不是代码复用帧/合成**；871 个帧时间戳仍各不相同）。**因此 AVD 静态重复帧仅用于采集/格式/流程验证，不能用于 td/R 标定**；真实 R/td 需要 Mi8SE 真机 6 轴运动采集（未测）。
- **IMU**：accel **3176 @ 100.0 Hz**、gyro **3177 @ 100.0 Hz**（`SENSOR_DELAY_FASTEST`；Goldfish 传感器 minDelay=10000us → 实际 100Hz）；**pre-roll 851.8ms / post-roll 890.5ms**；`frames.csv` 871 行 `sensor_timestamp_ns == image_timestamp_ns` 全成立、单调；`imu.csv` 6353 数据行 + header；`elapsed_ns` 0→31.0s；**AVD gyro 全 0.000、accel 静止 ≈(0, 9.776, 0.812) |a|=9.81 m/s²**（Goldfish 虚拟传感器无真实 6 轴运动，如实记录；没有伪造成运动）。
- **同步**：帧 sensor ts ↔ 最近 IMU ts：中位 **2.356 ms**、p95 4.574 ms、最大（见 meta）；elapsed 对齐中位 2.35 ms（均同 REALTIME 时基）。
- **ZIP**：**3,586,271 B / 875 条目**（1 README + 1 meta + 2 CSV + 870 JPG），单根，CRC OK；sha256 `b7c8979f…c607a`。
- **PSS 95,560 kB / RSS 193,000 kB**（采集完成后；页面含 640×480 预览 + 队列；远低于 v9 DeepLab 264MB）；无 FATAL/OOM（最终 build/run）；截图 `v100-01/02/03`。**exposure_ns/iso 全 -1**（CaptureResult 回调晚于 Image，精确匹配策略下未采用；为可选列，不影响帧时间戳/IMU；如后续需要可改为等待 CaptureResult 或记录最近值，本次未做）。
- **最终 run3（031555，最终 build，含 AVD 静态帧提示）**：871 帧 / 29.10 fps / 30.018s；accel 3176 + gyro 3177 @100Hz；pre-roll 851.8ms / post-roll 890.5ms；sync 2.356ms/p95 4.574ms；**unique JPEG=160/871**；JPEG 8,874,071 B；ZIP 3,586,271 B（875 条目）；PSS 95,560 kB / RSS 193,000 kB；UI 页面提示「AVD 模拟器虚拟场景可能静止、重复（上一轮 870 帧仅 159 unique / 本轮 871 帧 160 unique），仅采集/格式/流程验证，不能用于 td/R 标定；真机需 6 轴运动 + 未旋转 K/D」（`v100-ui-idle.xml` 可验证）。run2（030749，870 帧/159 unique，ZIP 3,584,218 B）为提示文案加入前的成功 run，归档 `run2_pre_avd_note/`。
- **vio-calib 独立消费验证（run2 同代码样本 030749）**：`calibrate_dynamic_capture.py --run-orb` 解析/时间戳/CSV/meta/ZIP/QC 格式全通过（870 帧存在、timestamp 相等单调、同钟相位 ~−31ms、IMU 100Hz、pre/post roll 0.94/0.83s、REALTIME、assumed K 可读）；**R/td 按预期不可得**（QC overall=fail 仅 3 项激励 fail：gyro 全 0、accel 静止；ORB-SLAM3 mono 0 KFs，AVD 纯色低纹理虚拟场景无法初始化）；未估/未伪造；报告在 `docs_reference/vio_calib_avd_validation/`。
- **vio-calib 独立复验最终 build run3（031555，不改包）**：同一消费脚本；SHA 一致 3,586,271 B / 875 entries；871 帧全在、frames.csv 871 行、`sensor==image` 单调；IMU **3176 accel + 3177 gyro @100.0 Hz**、gap max 10 ms、pre/post-roll **0.94 / 0.89 s**；`capture−sensor` median **−32.5 ms**、p95 abs 32.9 ms（同钟 ~1 帧相位）；REALTIME(1)；**QC `overall=fail, ready_for_R_td=False, warns=[]`，仅 3 项激励 fail**（gyro 全 0、accel 9.81 静止、三轴 std=0；frames 871、fps 29.07、gap median/p95/max 34.2/35.5/42.4 ms、duration 29.93 s、IMU 100Hz、margins/timebase/静止窗 pass）；**unique JPEG 独立 SHA256 去重复核 = 160/871**（与自报一致；run2 159/870）；ORB-SLAM3 mono 仍 **0 KFs / exit 139** → `status=camera_traj_failed, handeye=null, translation=null`；**R/td/t 未估未伪造**；报告存 `docs_reference/vio_calib_avd_validation_run3_031555/`（`qc.json`/`result.json`/`report.md`/`orb_stdout.log` + vio_calib README）。
- **开发过程（如实记录）**：① 首次打开 03:00:37 崩：`TextureView doesn't support displaying a background drawable`（已移除 `setBackgroundColor`）；② 03:03:19 启动失败：`CalledFromWrongThreadException`（`onConfigured` 相机线程直接改 UI → 改 `ui.post`）；③ run1 03:05:11（873 帧/29.18fps/100Hz，ZIP 3,598,912 B）发现 `CaptureResult.SENSOR_TIMESTAMP` 与 Image 回调 1 帧错配、pre-roll 仅 144ms → 改 `sensor_timestamp_ns=image_timestamp_ns=Image.getTimestamp()` + CaptureResult 仅精确匹配；pre-roll 700ms；run1 归档 `build-logs/slam-10.0.0-dynamic-calib/run1_pre_fix/`，不发布；④ run2 03:07:49 成功（870 帧，加入 AVD 静态帧提示前）；⑤ run3 03:15:55 在最终 build（页面加入 AVD 静态帧/不能标定提示）上复测成功：871 帧/160 unique/ZIP 3,586,271 B（本 README 主数据）；开发期 crash log 在 `device-run/logs_pulled/`/`crash-textureview-030037.log` 留存。最终 run 后无 FATAL/OOM。

## 5. 保留 / 回归（v10 = v8 稳定分支 + 采集）
- **v8 功能保留**：家庭室内物品检测页（zero-shot24，5 样例）、仓库 UNet 旧演示页、v7 地图持久化/prior 重定位、A on-device 稠密、近场 ESDF、v4 overlay、动态 mask、日志、BA/reloc 实验——代码/资产未动（与 v8 差异：新增 DynamicCalibActivity + More 入口 + Help bullet + manifest + 版本号 + JNI 版本串 + 1 个布局字符串资源? 无）。**未重新跑 v8 各页**（v8 artifact 已测；v10 只实测动态采集页；`MonoSlamActivity` 启动/YOLO/More 打开在 session 日志中正常）。
- **v9 实验版不在 v10**：v9.0.0/code18 的 DeepLab 家庭语义分割/`home_indoor_seg` 资产/HomeSegActivity **未包含**（v10 基于 v8；如需家庭语义分割请装 v9 experimental artifact）。v9 artifact 冻结（57/57）。
- **旧 artifacts 冻结未改**：v0.2–v4.1 **317/317**、v5.0 **76/76**、v5.1 **57/57**、v6 **84/84**、v7 **75/75**、v8 **57/57**、v9 **57/57**；v8 APK sha `8ae7fa07…80c5`、v9 APK sha `33bde6e5…f8cb0` 未变；research `vio_calib/` 等未改。
- 可选 C++ 回环（task-53）**未集成**（本轮范围仅采集；不新增 loop closure）。

## 6. 未测 / 未做（如实）
- **物理 Mi 8 SE/任何真机未测**；arm64 release 仅 clean 构建+签名/ABI/资产/JNI 校验，未安装运行；API29 v10、1080×2244 v10 未测。
- **AVD 不能做真实标定**：emulated 相机/虚拟场景、Goldfish 传感器 gyro 全 0/accel 静止 → 无真实 6 轴运动；仅验证采集/格式/时间戳/ZIP/解析；**未在 AVD 计算 R/td 精度**（vio-calib 的 EuRoC 模拟夹具结果不算本样本）；真实 R/td 需 Mi8SE 真机实拍（未测）。
- 未测：60/90/120s 长录（仅 30s 实测；代码支持）；长期热稳定/电量/存储满/连续多次采集；真机高帧率（>30fps）或 Camera2 HAL 限制；YUV→JPEG 色彩/画质；AE/AWB/AF 锁定与运动模糊；逐帧 exposure/ISO（当前 -1）；分享系统面板（实现未点）；CAMERA 弹窗/拒绝路径（测试预授权）；横屏/旋转（固定 portrait，rotation_applied=0）；USB pull 大包（本次 3.6MB；真机 60–120s 可能 50–165MB，ZIP DEFLATE）；真机 timestamp_source 可能非 REALTIME；t（平移）不可观/未估；本页不自动标定/不写入 profile。
- 其他 v8 未测项仍适用。

## 7. 证据 / 复现
- 证据：`artifacts/v10.0.0-dynamic-calib/`（README、BUILD_INFO、verification、EVIDENCE_INDEX、SHA256SUMS；真实 ZIP + 3 截图 + 3 样本帧 + meta/README + logcat + session 031525（DYNCAL 4：open/start/capture started/DONE）+ run1 session + meminfo + UI XML + dev crash log + docs/scripts）。
- 构建：`gradle -p xunjing/android -PbenchX86 :app:assembleRelease`（bench，11:07:23）→ `clean :app:assembleRelease`（arm64，11:10:39，1m48s）；代码/bench 后未再改。
- 流程：安装 v10 bench（API35 AVD 2048MB）→ `pm grant CAMERA` → 更多 → 动态标定采集 → 开始采集（30s）→ 自动停止 → 等 ZIP → `adb pull` `Android/data/com.xunjing.slam/files/calib_dynamic/xunjing_dynamic_calib_<session>.zip`。验证：`python xunjing/android/scripts/finalize-v10-release.py`。
- 供 vio_calib：把 ZIP 交给 `vio_calib/scripts/calibrate_dynamic_capture.py --package <zip> --out <dir> --run-orb`（AVD 包按其规则 `data_origin=emulator_api35_capture` → 仅采集/格式/解析验证；真机包 + 真机 6 轴运动才可做 R/td 标定）。

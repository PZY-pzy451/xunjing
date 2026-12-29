# 动态相机-IMU 标定采集包格式（Android v10 → vio_calib 离线消费）

**版本：** v1（2026-12-29）　**消费脚本：** `scripts/calibrate_dynamic_capture.py`　**验证夹具：** `results/dynamic_capture_test/`
**给 android-build（task-54 / v10.0.0）的答复：** 本文 §1–§7 是对其 6 个问题的确认；按本格式导出的 ZIP **可直接**被消费脚本解析、QC、跑 ORB-SLAM3 单目轨迹、做 R/td 手眼标定与 t 探索。**目前没有真实 Mi8SE 动态采集数据；本文所有验证来自 EuRoC 导出的模拟布局（明确标注 synthetic），不是手机实测。**

---

## 0. 最小可解析包（TL;DR）

ZIP 内单一根目录（或解压后的目录）：

```
xunjing_dynamic_calib_<session_id>/
├─ frames/
│  ├─ frame_000001.jpg        # 1-based 连续编号，建议 6 位；原样保存，不要旋转/裁切
│  ├─ frame_000002.jpg
│  └─ ...
├─ frames.csv                 # ★必需；帧序号→文件→时间戳（见 §2）
├─ imu.csv                    # ★必需；原始 accel+gyro（见 §3）
├─ meta.json                  # ★必需；设备/相机/IMU/时基/K-D/计数/QC（见 §4）
└─ README.txt                 # 建议；人读说明：何时/何设备/怎么动/是否模拟
```

- **必需 = 3 个文件 + frames/**：`frames.csv`、`imu.csv`、`meta.json`、`frames/*.jpg`。缺任一 → 解析失败并给出原因。
- ZIP 根可以是 `xunjing_dynamic_calib_<session>/` 单层，也容忍直接平铺（`frames.csv` 在 ZIP 顶层）；**不要**把 `frames/` 再套多层。
- 文件大小写敏感；路径用 `/`；文件名只用 ASCII。**时间戳一律以 `frames.csv` / `imu.csv` 为准，不要从文件名推时间。**
- 旧静态包（`session_.../IMG_*.jpg` + `imu_*.csv` + `session_manifest.json`）**不是**本格式；`scripts/inspect_mi8se_package.py` 仍用于旧包；动态采集请用本格式。

---

## 1. ① 目录/文件名（确认）

- `frames/frame_%06d.jpg`：`frame_index` 从 **1** 开始连续（`frame_000001.jpg`）；若你的实现用 0 或时间戳命名也可——**只要 `frames.csv` 的 `filename` 列给出相对根目录的路径**（如 `frames/frame_000001.jpg` 或 `frames/1403636580_763.jpg`），消费脚本按 `frames.csv` 找文件，不依赖命名规则。建议统一 `frame_%06d.jpg`。
- `frames.csv` 里 `filename` 可以是 `frames/frame_000001.jpg` 或 `frame_000001.jpg`（脚本两种都解析：先按相对根，再按相对 `frames/`）。**推荐写相对根带 `frames/` 前缀**（与 ZIP 解压后一致）。
- 不要把一个 session 拆成多个 ZIP；30–120 s 一个包。每个 ZIP ≤ ~250 MB（见 §7）。
- `README.txt` 建议写：采集时间（UTC & 本地）、设备/模拟器、App 版本/build、时长、是否真实手机、运动说明、已知问题。

## 2. ② `frames.csv`（逐帧时间戳；必需）

UTF-8，逗号分隔，首行 header。**每个实际保存的帧一行，行数 = `frames/` 中 jpg 数**（只列已保存的帧；丢帧就少行并在 `meta.qc.dropped_frames_est` 说明，不能重复/补造帧）。

最小列（名称按此，别名也兼容）：

| 列 | 必需 | 说明 |
|---|---|---|
| `frame_index` | ✅ | 1-based 序号（或 0-based；脚本按行序 + 该列仅作索引/QC；必须与文件一一对应） |
| `filename` | ✅ | 推荐相对根：`frames/frame_000001.jpg` |
| `sensor_timestamp_ns` | ✅（主） | Camera2 `CaptureResult.SENSOR_TIMESTAMP`（ns）；**标定首选** |
| `image_timestamp_ns` | 推荐 | `Image.getTimestamp()`（ns）；与 `sensor_timestamp_ns` 通常相同；两者都存最好 |
| `capture_elapsed_ns` | 推荐 | 收到图像时 `SystemClock.elapsedRealtimeNanos()`（ns，用于时基/延迟 QC；**不用于标定**） |
| `exposure_ns` | 可选 | `SENSOR_EXPOSURE_TIME`（ns） |
| `iso` | 可选 | `SENSOR_SENSITIVITY` |
| `ae_awb_af_state` | 可选 | 简写状态，如 `AE_ON/AWB_ON/AF_LOCKED` |

- **列名兼容**：`sensor_timestamp_ns` → `image_timestamp_ns` → `timestamp_ns`/`timestamp` 依次回退；别名 `ts_ns`、`frame_timestamp_ns`。**请优先用 `sensor_timestamp_ns` + `image_timestamp_ns` 两列。**
- **时间戳单位：整数 ns**（不要秒/毫秒/字符串日期）。必须单调递增；若乱序请写前排序（脚本也会按时间排序）。
- **自由格式**：允许额外列（`width,height,rotation` 等）；脚本忽略未知列。

## 3. ③ `imu.csv`（原始 accel + gyro；必需）

**推荐直接复用 App 既有 IMU 写入格式（旧 `imu_*.csv` 的行格式，长表）：**

```csv
timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy
100012345678,0,accel,0.123,9.70,0.45,3
100012345679,1,gyro,0.0012,-0.0034,0.0056,3
...
```

| 列 | 必需 | 说明 |
|---|---|---|
| `timestamp_ns` | ✅ | `SensorEvent.timestamp`（ns since boot；**elapsedRealtime 时基**，与 Camera2 REALTIME 可比） |
| `elapsed_ns` | 推荐 | `timestamp_ns − first_timestamp_ns`（ns）；脚本会自己算，缺省可无 |
| `sensor` | ✅（长表） | `accel` / `gyro`（也接受 `accelerometer`、`gyroscope`、`acc`、`gyr`、`a`、`g`；不区分大小写） |
| `x,y,z` | ✅ | **原始 `SensorEvent.values`**：accel = m/s²（**含重力**，Android 传感器坐标）；gyro = rad/s（**右手系**；Android 传感器坐标）；**不要**去偏/旋转/滤波/换成欧拉角/四元数 |
| `accuracy` | 可选 | `SensorEvent.accuracy`（0–3） |
| `temperature_c` | 可选 | 若设备/API 提供则填；脚本忽略 |

- **宽表也接受**（若单文件同时有 accel & gyro）：`timestamp_ns,ax,ay,az,gx,gy,gz[,accuracy]`（或 `aqx` 等）；但**推荐长表**，与现有 writer 一致、两传感器采样时刻可不同、不会出现空值。
- **一个文件 `imu.csv`** 即可；不要拆成 `imu_*.csv` 多个文件（若以后拆 `imu_accel.csv`/`imu_gyro.csv` 需另行适配）。**原始采样，不降采样、不插值、不丢样**；按时间排序；允许 accel/gyro 数量不同。
- **坐标/单位：** Android 设备坐标系（`SensorEvent.values` 原样；x 右、y 上、z 朝屏幕外，具体以传感器为准）；**不要**把 accel/gyro 转到相机坐标；外参 `R_cam_imu` 会由标定吸收安装朝向。accel 静止时模长应 ≈9.81（含重力）；若你的 accel 是线性加速度（去重力），请勿用 `TYPE_LINEAR_ACCELERATION`——必须用 `TYPE_ACCELEROMETER`（含重力）。
- **覆盖：** IMU 录制范围应比相机首尾各多 **≥0.5 s**（开始录制后才开始录像/或先开 IMU；结束同理），td 估计需要边界覆盖。开始前静止 3–5 s、结束静止 3–5 s 也包含在 `imu.csv` 内。
- **采样率：** 目标 `SENSOR_DELAY_FASTEST`（实测能到多少记多少；Mi8SE 旧包 GAME 档只有 **49.4 Hz**，偏低；**期望 ≥100 Hz，最好 200 Hz**；若只能 50 Hz 如实记录，R 仍可能估，td 精度降为几 ms 级）。
- **请勿**同时写入 `TYPE_GAME_ROTATION_VECTOR` 等融合数据；本管线只消费原始 accel/gyro。

## 4. ④ `meta.json`（必需；最小 + 推荐字段）

**最小必需**（缺则会 QC 警告/报错）：

```json
{
  "schema": "xunjing.dynamic_calib.v1",
  "data_origin": "real_android_capture",          // 或 "emulator_api35_capture" / "synthetic_from_EuRoC"
  "is_real_mobile_capture": true,                  // 模拟/模拟器请 false（诚实标注）
  "camera": {
    "camera_id": "0", "lens_facing": "back",
    "width": 640, "height": 480,
    "sensor_orientation_deg": 90, "display_rotation_deg": 0, "rotation_applied_deg": 0,
    "timestamp_source": 1, "timestamp_source_name": "REALTIME",
    "intrinsics": {"fx": 390.34, "fy": 457.30, "cx": 312.52, "cy": 248.38,
                   "distortion_model": "pinhole_radtan", "distortion_coeffs": [k1,k2,p1,p2,k3],
                   "source": "calibration_profile|factory_estimate|assumed"}
  },
  "imu": {
    "requested_delay": "SENSOR_DELAY_FASTEST", "requested_delay_us": 0,
    "accel": {"name": "...", "vendor": "..."},
    "gyro": {"name": "...", "vendor": "..."}
  },
  "capture": {
    "duration_requested_s": 60, "duration_actual_s": 59.8,
    "n_frames": 1196, "n_imu_accel": 5980, "n_imu_gyro": 5979,
    "start_elapsed_ns": 100000000000, "end_elapsed_ns": 159800000000
  }
}
```

**推荐/可选字段（用于可读报告与 QC；有就填，缺不致命）：**

| 组 | 字段 |
|---|---|
| `app` | `version` (`10.0.0`), `version_code` (19), `build_id`, `package` (`com.xunjing.slam`) |
| `device` | `manufacturer`, `model`, `device`, `android_release`, `sdk_int`, `fingerprint`, `is_emulator` |
| `camera` | `jpeg_quality`, `target_fps`, `actual_fps`, `frames_saved_raw` (true), `exif_orientation` (1 表示无旋转), `rolling_shutter` (`rolling_shutter`/`global_shutter`/`unknown`; Camera2 `LENS_INFO_ROLLING_SHUTTER` 可得), `ae_mode`/`awb_mode`/`af_mode` (`ON`/`OFF`/`LOCKED`…), `ae_locked`/`awb_locked`/`af_locked`, `exposure_ns_median`, `iso_median`, `focal_length_mm`, `sensor_physical_size_mm` [w,h], `active_array_size` [w,h], `pixel_array_size` [w,h] |
| `imu` | `accel`/`gyro`: `name`, `vendor`, `max_range`, `resolution`, `min_delay_us`, `actual_rate_hz`; `actual_rate_hz` 总览 |
| `capture` | `motion_guide_version`, `started_utc`, `ended_utc`, `start_elapsed_ns`, `end_elapsed_ns`, `duration_actual_s` |
| `calibration_profile` | `profile_id`, `state`（`PARTIAL`/`CALIBRATED`）, `K` 3×3, `D` 5, `source`（Mi8SE 当前 profile 可放；仅参考，**不影响** R/td 手眼） |
| `qc` | 你自己算的：`fps_median`, `frame_gap_p95_ms`, `imu_rate_accel_hz`, `imu_rate_gyro_hz`, `dropped_frames_est`, `camera_imu_clock_delta_median_ms`, `gyro_norm_p95_rad_s` 等（离线脚本会重算并对照） |
| `notes` | 自由文本：模拟器虚拟场景/是否只有虚拟运动、已知异常等 |

**重要：**
- `camera.intrinsics` 必须与**保存下来的 JPEG 像素坐标**一致：若保存的是 Camera2 原始传感器方向（**推荐，不旋转**），K/D 用该原始传感器分辨率对应的值（Mi8SE 旧 profile 是 4032×3024 原始方向；640×480 模拟器则填对应近似值）。若你在保存前旋转/缩放了图像，必须同步换算 `fx,fy,cx,cy` 并记录 `rotation_applied_deg`。**最简：原样保存、不要旋转**，记录 `sensor_orientation_deg`/`display_rotation_deg`。
- **`timestamp_source`**：取 `CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE`：`1=REALTIME`（与 `SystemClock.elapsedRealtimeNanos()`、`SensorEvent.timestamp` 可直接比）；`0=UNKNOWN`、`2=MONOTONIC` 则**不能直接做 td**，请如实写入 meta 并在报告中标注；离线脚本会把 `capture_elapsed_ns − sensor_timestamp_ns` 的分布作为 QC 判据。
- 若 `intrinsics` 暂无：可先填近似值（`source: "assumed"`，如 fx=fy=max(w,h)/(2*tan(hfov/2))）以便跑通；精度不足会在 ORB 轨迹/标定报告中体现。也可以直接命令行 `--fx/--fy/--cx/--cy/--dist` 覆盖。

## 5. ⑤ 已有 README/schema/parse 代码

- **Android 侧**：v1.0.0 静态标定包有 `session_manifest.json`、每图 sidecar、`imu_*.csv`（表头 `timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy`）和 `imu_*.meta.json`；**没有**动态采集包格式（v10 新功能）→ 本文为第一版约定。
- **vio_calib 侧**：
  - 旧静态包：`scripts/inspect_mi8se_package.py`、`results/mi8se_inspect/`；
  - 动态包：`scripts/calibrate_dynamic_capture.py`（解析 + QC + ORB mono 轨迹 + R/td 手眼 + t 探索 + 报告），`docs/DYNAMIC_CAPTURE_FORMAT.md`（本文），`results/dynamic_capture_test/`（EuRoC 模拟布局验证）；
  - 既有标定核心：`scripts/calibrate_cam_imu.py`、`scripts/calib_translation_align.py`（被动态脚本复用）。
- **解析容错：** 脚本接受上述别名；如果 v10 已落盘的实际字段名不同，把 `results/dynamic_capture_test/` 的 schema 或实际包 sample 给我，我按实际字段对齐（优先保 `frames.csv` 时间戳、`imu.csv`、`meta.json` 这三个）。

## 6. ⑥ ZIP 导出限制 / 大小 / 分辨率建议

- **建议：640×480 JPEG quality 80–85，目标 20–25 fps，时长 60 s（首次验证可 30 s；最长 120 s）。**
  - 640×480 对旋转/时延手眼标定足够（ORB/KLT 用）；**不需要 1080p**（体积/CPU/掉帧都更差，标定增益极小）。
  - 1280×720 可用，但体积约 2×、帧率风险高；若模拟器只有 640×480 就用 640×480。
  - JPEG q80–85 是质量/体积平衡；q95 收益小、体积大。
- **粗略大小**（JPEG 已压缩，ZIP 再压收益很小，用 `ZIP_STORED` 或默认 deflate 均可）：
  - 640×480 q82：约 35–90 KB/帧 → **30 s @20fps ≈ 25–55 MB；60 s ≈ 50–110 MB；90 s ≈ 75–165 MB；120 s ≈ 100–220 MB**。
  - 720p ≈ 2×；设 **软上限 250 MB**；超过就降分辨率/质量/时长，或分两个包（每包 ≥30 s）。
- **ZIP 导出：** 单根目录；`ZIP_STORED` 或 deflate；**不要**密码、不要 base64、不要二次压缩图片；保留原始 JPEG 字节；包含 `frames.csv`/`imu.csv`/`meta.json`/`README.txt`；可选 `contact_sheet.jpg`（拼图预览，≤2 MB）与 `calibration_profile_snapshot.json`。
- **存储位置：** App 专属外部目录 `.../calib_dynamic/<session>/`，导出 `xunjing_dynamic_calib_<session>.zip`；pull 后可直接 `adb pull` 或分享；一个 session 一个 ZIP。
- **模拟器（API35 AVD）现实：** 虚拟场景相机可能只有 10–15 fps / 固定视角；**模拟器采集只能验证管线/格式/时间戳，不能作为真实 R/td 标定**（除非相机与 IMU 有真实一致的 6 轴运动；一般 emulator 做不到，IMU 可能是虚拟固定值）。请如实 `data_origin:"emulator_api35_capture"`, `is_real_mobile_capture:false`，并在 README 写“仅采集/格式验证，非标定”。**Mi8SE 真机未测**；真实 R/td 需 Mi8SE 实拍（或至少真实手持 6 轴运动）。
- **不要省掉的东西：** `frames.csv` 的 `sensor_timestamp_ns`（千万别只存文件名时间/系统墙钟）、`imu.csv` 的原始 accel/gyro 与 `SensorEvent.timestamp`、`camera.timestamp_source`、`camera.intrinsics`、实际帧数/IMU 数。这些是 QC 与标定正确性的命门。

## 7. 运动协议（采什么数据；与 REPORT §4.3 一致）

1. 开始前静止 3–5 s（零偏/重力）；然后 **60–90 s**：
   - 绕相机/设备 x、y、z 轴各来回旋转 2–3 次（±30–60°，0.3–1.5 rad/s，不要极限甩动/运动模糊）；
   - 平移 0.5–1 m（前后/左右/上下）并同时缓慢改朝向；画 8 字；覆盖各轴与轴间耦合；
   - 保持镜头看到纹理丰富场景（避免纯白墙/强反光/大面积动态物体）；最好锁 AE/AWB/AF；保持稳定帧率。
2. 结束静止 3–5 s；停止后先停相机再停 IMU（或 IMU 多录 ≥0.5 s，使首尾覆盖相机）。
3. 至少 1 次；最好 2–3 次（不同朝向/方向），留一段做交叉验证。
4. **QC 门槛（脚本自动算 + 报告）：** 帧率 ≥15 fps（<10 基本不可用）；帧间隔 p95 ≤0.15 s；IMU 实测 ≥50 Hz（<40 警告，td 精度差；≥100 Hz 良好）；IMU 覆盖相机首尾 ≥0.3 s；相机/IMU 同 REALTIME 时基且 `capture_elapsed−sensor_ts` p95 <0.15 s；gyro p95 ≥0.5 rad/s 且 ≥2 轴 std >0.05；至少 1 个 ≥1 s 静止窗（零偏初始化）；ORB 轨迹覆盖 ≥70% 帧、最大间隙 ≤0.5 s。任一不满足 → 报告给具体失败提示，不硬给结论。

## 8. 消费脚本会输出什么（`scripts/calibrate_dynamic_capture.py`）

```
results/dynamic_capture_test/<run>/
├─ result.json            # 机器可读（QC、R_cam_imu、td、bias、残差、稳定性、t 探索、参考对照若给）
├─ qc.json                # 帧/IMU/时基/激励/静止/覆盖 QC 明细与判定
├─ report.md              # 人读报告（含模拟/真实标注、误差、限制、下一步）
├─ td_curve.csv           # td 网格 cost 曲线
├─ camera_trajectory_tum.txt  # ORB-SLAM3 mono 轨迹（T_wc）副本
└─ _work/                 # 暂存 EuRoC 布局/ORB 配置/日志（可删）
```

**结论等级（脚本固定写出，防止误读）：**
- **R_cam_imu + td：** 有足够旋转激励 + 时基一致时可作为标定结果（模拟数据可对照 GT 给误差；真实手机无 GT，只给估计 + 残差/分半稳定性）。
- **t_cam_imu：** 仅**探索性**。纯采集包（单目任意尺度）**不可观**；需要额外的**米制 body 轨迹**（VIO/stereo/GT）作为 `--body-tum` 输入（脚本可跑杠杆臂对齐）；x/y 尚可、z 弱可观（见 REPORT §3.3）。
- **Android 采集只是数据准备，不会自动完成标定；** 无 GT 时不能声称"误差 X°"。

---

## 9. 一句话给 android-build（对齐清单）

1. `frames/frame_000001.jpg…` + `frames.csv`（`frame_index,filename,sensor_timestamp_ns,image_timestamp_ns,capture_elapsed_ns`）；
2. `imu.csv` 复用旧长表（`timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy`，sensor=`accel`/`gyro`，原始值，含重力 accel；FASTEST 采样；相机首尾各多 0.5 s）；
3. `meta.json`（§4：camera id/facing/width/height/intrinsics/timestamp_source/rolling shutter + imu sensor name/rate + capture counts/duration + device/app + data_origin/is_real_mobile_capture）；
4. 640×480 JPEG q80–85 @20–25 fps，30–90 s（首验 30 s）；ZIP 单根、≤250 MB；不旋转帧；不伪造帧/IMU；
5. 模拟器包注明 `emulator_api35_capture / is_real_mobile_capture:false`；**只有 Mi8SE 真机真实 6 轴运动采到的数据才可做真实标定**；
6. 先按此落盘导出一包 sample（哪怕 10–20 s 模拟器采集），我可立刻跑 `calibrate_dynamic_capture.py` 验证解析/QC 并回传报告。

---

## 10. android-build v10 实际实现对齐（代码核对 2026-12-29；消费脚本已按此验证）

已核对 `xunjing/android/app/src/main/java/com/xunjing/slam/DynamicCalibActivity.java`（v10.0.0 / code 19）。实际落盘与本文 v1 一致，并多出若干列（消费脚本按列名读取、忽略未知列）：

- `frames.csv`：`frame_index,filename,sensor_timestamp_ns,image_timestamp_ns,capture_elapsed_ns,system_time_ms,width,height,jpeg_bytes,exposure_ns,iso`；`sensor_timestamp_ns` = 匹配到该帧的 `CaptureResult.SENSOR_TIMESTAMP`，`image_timestamp_ns` = `Image.getTimestamp()`，`capture_elapsed_ns` = 回调 `elapsedRealtimeNanos()`。
- `imu.csv`（长表）：`timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,callback_elapsed_ns,system_time_ms`；`sensor=accel|gyro`；`timestamp_ns=SensorEvent.timestamp`；`callback_elapsed_ns` 为回调 elapsedRealtimeNanos；原始值、accel 含重力、gyro rad/s、FASTEST、有 pre-roll（≥0.5 s）与 post-roll（0.65 s）。
- `meta.json`：`schema="xunjing.dynamic_calib.v1"`、`data_origin="emulator_api35_capture"|"real_android_capture"`、`is_real_mobile_capture`、`is_emulator`、`app{version:"10.0.0",version_code:19}`、`device{...}`、`camera{width,height,intrinsics{fx,fy,cx,cy,distortion_model:"pinhole_radtan",distortion_coeffs:[0,0,0,0,0],source:"assumed"},timestamp_source(int),timestamp_source_name,rolling_shutter,exposure_ns_median,iso_median,...}`、`imu{accelerometer,gyroscope,...}`、`capture{n_frames,n_imu_accel,n_imu_gyro,start_elapsed_ns,end_elapsed_ns,...}`、`qc{...}`、`notes`、`calibration_profile{provided:false,...}`。
- **兼容性验证：** `scripts/make_android_schema_compat_pkg.py` 按上述实际列/键生成 EuRoC 模拟数据的兼容变体（`results/dynamic_capture_test/_compat/`）；`run_android_schema_compat/` 跑通且与主运行逐位一致：**R 0.204°、td −0.28 ms、t(oracle) 1.06 cm**。→ 实际 v10 ZIP 到手可直接 `--package <zip>` 跑（真实/模拟器包**不要**加 `--reference-tbs` / `--body-tum`；无 GT 只输出估计+残差/分半稳定性，t 不估）。
- **注意：**
  * AVD 的 `camera.intrinsics.source="assumed"`（fx=fy=0.875·W、cx=W/2、cy=H/2、D=0）只够跑 ORB/格式验证；真实手机需 profile/标定的 K-D（且须与未旋转保存的像素一致）。
  * 若 AVD `SENSOR_INFO_TIMESTAMP_SOURCE` 返回 `UNKNOWN(0)` 或 `MONOTONIC(2)`，脚本的 `timebase.camera_timestamp_source` 检查会 fail/warn → td 不可信（R 也受影响）；请如实标注，仅作采集/格式验证；真机需 `REALTIME(1)`。
  * `ae_locked/awb_locked/af_locked=false`：自动曝光/白平衡/对焦变化会降低特征稳定性；AVD 可接受，真机建议锁 AE/AWB/AF（`CONTROL_AE_MODE_OFF` + `SENSOR_EXPOSURE_TIME` 或 ON_LOCKED 等）。
  * 模拟器虚拟场景/虚拟 IMU 一般没有真实一致 6 轴运动 → 按 §6 仅验证采集/格式/时间戳/解析；`data_origin` 与 `is_real_mobile_capture` 会被报告用来自动区分。真实标定仍需 Mi8SE 真机实拍。

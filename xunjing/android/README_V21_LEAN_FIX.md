# v21.0.0 / code30 — 精简流畅修复版（基于 v20；旧 artifacts 冻结；不推 Git）

> **一句话**：v20 新功能保留，但重负载默认关/删、UI 精简、日志落盘、保存→本机稠密可靠打通；**主扫描回放→自动保存→自动稠密** 与 **Stream 双传感回放→「保存+稠密」→自动稠密** 均在 API35 实测端到端成功（V>0/T>0）；Stream 语义默认移除、UI≤4Hz、F 日志降频；**Stream live 图像流+IMU+UI 已验证**（API35 XJ21 收帧 332、gyro 2712/accel 2713、drops 268/27.4s，预览有图、UI「实时相机 · 跳过 246」）；**VIO 跟踪未验证（静态虚拟场景 tracked0）**；日志中 `E/MonoSlam: CAMERA_FAIL 相机断开` 是**旧 MonoSlamActivity 旧相机在切页时被系统断开的残留日志，不是 StreamActivity 失败**（XJ21 无 FAIL）；Mi8SE/arm64 运行未测。
> **版本 21.0.0 / code30**；基于 v20.0.0/code29（v20 源码备份 `build-logs/slam-21.0.0-lean-fix/source-v20-backup/`，v20 交付/README 保持冻结）；**旧 artifacts（v8 57/57、v14 130/130、v16 83、v17 187、v18 120、v18-api29 73 等）未改；v15 17 files 未动；v8 仍推荐稳定；v14 标定冻结；v16/v17/v18 保留。** 未推送 Git。
> **证据**：`artifacts/v21.0.0-lean-fix/`（本 README、verification.json、SHA256SUMS.txt、device-run/ 最终 bench 截图+UI XML+logcat+session+device-results.json+meminfo、scripts/ 补丁/驱动/日志、source/ v21 关键源码）；交付 `视觉仓储_手机采集APK/v21.0.0-lean-fix/`（arm64 APK+zip、x86 bench、README、预览）。
> **实测设备**：`xj_api35_x` AVD（Android 15 / API35 / x86_64 / 2048MB / 1080×2340）；仅 x86 AVD；**物理 Mi8SE/真机、arm64 运行未测**；无 GT/不算 ATE；仅离线 DEMO/研究模式，不驱动设备。

## 1. 改了什么（P0）

### 1.1 主扫描默认 YOLO OFF + 主/More 精简
- 新 pref key **`yolo_enabled_v21`，默认 false**；旧 `yolo_enabled` **不继承**；More「YOLO 检测：开/关」可手动开（opt-in）；检测页面（HomeDetect/WarehouseSemantic）代码未改。
- `hideLongNotes()`：主界面 `mMainRoot` + More `mMoreScroll` 递归隐藏长度>70 的非 Button/EditText/Spinner TextView（`View.GONE`）；`openMore()` 与 More tick 后再次隐藏，避免 refreshMore 重新显示长 Note。保留关键按钮（开始/保存/实时 VIO/稠密重建/空间导航/日志/帮助/离线回放/回环/家庭检测等）；主状态只保留短状态（准备开始/正在跟踪/已暂停）。
- **实测**：More 可见节点 70 个，**长文本(>70)可见 0 个**（v20 的 YOLO/回环/标定/建库等长段说明不再显示）；主界面截图 `v21-50-main-final.png`、`v21-51-more-final.png`；**`REPLAY_DONE ... yoloRuns=0 yoloDets=0 ... yolo=off`**；More `过滤走动的人（YOLO person/animal）：关`；`yolo_off_evidence` 三项 true。

### 1.2 StreamActivity 精简降载（重写为 v21 lean；相机/IMU/融合逻辑保持）
- **语义默认关/移除**：本页不再加载/运行仓库 YOLO / WarehouseSegmenter DeepLab；不分配 YUV u/v、rgb、整帧 ARGB、每帧 `int[w*h]` 采样、不再每 3.5s 推理；日志 `semantic=0`、0 条 SEM、0 条 YOLO 行。
- **UI 精简**：标题「实时 VIO」+ 输入源一行 + 按钮（实时相机 / 双传感回放 / 停止 / **保存 + 稠密** / 日志 / 返回）+ 预览 + **单行状态**（`跟踪 N · 融合 N · 深度 N · 回环 N · 丢帧 N`）+ **单行路径判定**（`路径判定：…`）；移除大段技术说明、sem 文本、debug map、时差/杆臂数值行；日志按钮→`LogDiagActivity`。
- **UI ≤4Hz**：`due=(frames<=2)||(frames%6==0)||(frames==120)||(frames==239)||feedback>0` 才做 grid/ESDF/plan/预览/UI post；`post` 只在这些帧调用；回放 `wantPreview` 同节奏（其余帧回收 Bitmap）。v20 是每处理帧 post（回放/实时高频）且每帧 new `double[4128]`/grid/color/bitmap。
- **避免每帧大分配**：回放复用 `pixBuf/grayBuf`；live `yBuf` 复用，灰度直接送 engine；预览 Bitmap 仅在 due 帧构建（live 仅 due 旋转）；grid/color 数组复用字段；不参与语义时无 rgb/u/v。live 每帧仍读 Y 平面（原相机路径），更新 native 融合逻辑不变。
- **F 日志降频**：`if(frames%5==0 || feedback>0)` 写 F（原每帧）；格式与 v20 相同 27 字段，验收可解析；SUMMARY `FORWARD/RETURN/CAMERA/STOP` 仍写并加 `kfReq/kfSkip`；STOP 写 `AppLog.event("STREAM",...)`。
- **日志持久化**：`onCreate` 调 `AppLog.init(this); AppLog.installCrashHandler(this);`；open/start/stop/SUMMARY/保存+稠密/失败/打开日志页均 `AppLog.event("STREAM",...)`；session 落盘（最新 `session_20261229_110716.log` 含 12 条 STREAM 事件；`logs_pulled/` 已归档）。
- **实测（最终 bench `819845a0…`，Stream 双传感回放 239 帧）**：
  - **FORWARD**：`frames=120 tracked=116 ready=81 fused=80 depth=11 loops=4 imu=1193 drops=0 grid=24 freeMax=181 occMax=553 semantic=0 elapsedMs=5819 kfReq=38 kfSkip=0`（v20 API35：6.79s/17.67Hz → v21 5.819s/≈20.6Hz；跟踪/融合/深度/回环数值与 v20 相同）。
  - **RETURN（全程 239 帧）**：`frames=239 tracked=235 ready=200 fused=199 depth=30 loops=11 imu=2383 drops=0 grid=51 freeMax=181 occMax=553 semantic=0 elapsedMs=12019 kfReq=38 kfSkip=0`（v20：13.32s → v21 12.019s；**F 日志 56 行**；SEM/YOLO 0 行；tracked/ready/fused/depth/loops 与 v20 一致）。
  - 状态/路径判定：`回放完成 · 末段为人工折返`；`跟踪 235 · 融合 199 · 深度 30 · 回环 11 · 丢帧 0`；`路径判定：联合标定 / 运动质量不足`（与 v20 相同，全部拒绝不画路线）。
  - 截图：`v21-40-stream-final-idle.png`、`v21-41/42-stream-final-running/done.png`、`v21-54-stream-final-idle.png`。
- **Stream live（已修正解释）**：API35 最终 bench `LIVE v21 size=640x480 realtimeClock=true pair=true full=false td=0.0 semantic=off`；**XJ21 图像流持续工作**：`CAMERA frames=30..330` 周期汇总，`STOP frames=332 tracked=0 ready=0 fused=0 depth=0 loops=0 imu=0 drops=268 semantic=0 gyro=2712 accel=2713 elapsedMs=27377 kfReq=0 kfSkip=0`；截图 `v21-57-stream-live-24s.png` 显示**灰度相机预览有图**、标题 `实时相机 · 跳过 246`、单行状态 `跟踪 0 · 融合 0 · 深度 0 · 回环 0 · 丢帧 246`、`路径判定：无可用地图`、精简按钮/无长调试文字。**`CAMERA_FAIL 相机断开 onDisconnected` 是 `E/MonoSlam` 旧 MonoSlamActivity（MonoSlamActivity.java:1433）在切入 StreamActivity 时被系统断开旧相机的残留日志，不是 StreamActivity 失败**；`XJ21` 无 FAIL，随后 27s 持续收帧/IMU/UI 正常。**因此：live 图像流 + IMU + UI 已验证；VIO 跟踪未验证（静态虚拟场景 tracked0）；live F 日志（仅 tracked 帧写 F，tracked0 → 0 行）与 live 关键帧 JPEG fallback（仅 tracked 帧触发）未验证。** 对比 v20 API35 同场景（README_V20）：v20 341 帧/24.6s、drops=345（≈14.0/s）、gyro2437/accel2438；v21 332 帧/27.4s、drops=268（≈9.8/s）→ **drops/s 约 −30%**（单次 AVD，非定论）；语义已移除（semantic=0）。live 截图 `v21-55..58-stream-live-*.png`。

### 1.3 采集后能生成稠密（主扫描 + Stream 两条链路）
- **`DenseKeyframeCapture` IO 背压**：`MAX_PENDING=6`；capture 在克隆/编码前若 `pending>=6` 直接跳过并计数（`skipped`，`DENSE_KF_BACKPRESSURE` 限频日志）；`skippedCount()`；`begin` 重置。**`finalizeToMap` 等待上限 8s→22s**；记录 `pending_left_at_finalize`、`capture_skipped_backpressure`；empty/`images_moved==0` 明确 `DENSE_KF_FINALIZE_EMPTY`/`DENSE_KF_EMPTY_IMAGES` + AppLog。等待后记录 `waited_ms`。
- **`MonoSlamActivity.saveMapInternal`**：不再静默——`kfSaved>=2` 分支分别处理 native 不可用 / auto-after-save 关闭 / 自动启动失败（toast + AppLog + `ONDEVICE auto skipped/FAILED`）；`kfSaved<2` 明确 toast「已保存地图，但无法生成稠密：关键帧不足（已捕获 N < 2；跳过 M）」+ `MAP saved_but_no_dense` / `ONDEVICE auto skipped: keyframes<2`。
- **`DenseMapActivity`** 缺关键帧提示更明确（含 `ONDEVICE manual start: no map with keyframes` 日志）。
- **主扫描回放→自动保存→自动稠密 实测（最终 bench）**：`REPLAY_DONE processed=120 poses=120 trackingFrames=120 elapsedMs=5339 replayFps=22.47 ... yoloRuns=0 yoloDets=0 ... yolo=off`（v20 6.79s/17.67Hz → v21 5.339s/22.47fps）；`DENSE_KF_SAVED ... keyframes=40 images_moved=40 failed=0 skipped=0 pending_left=0 waited_ms=12`；`MAP_SAVED_OK ... poses=120 points=1565 keyframes=40`；`ONDEVICE auto trigger ... keyframes=40` → **`ONDEVICE done ... keyframes=40/40 V=29076 T=50778 P=29076 ms=14914 depth_ms=11317 align_ms=486 tsdf_ms=1897 mc_ms=45`** → **`DENSE_3D_OPEN id=ondevice_map_20261229_110651 ... metaV=29076 metaT=50778 metaP=29076`**（与 v20 的 40kf→V29076/T50778 一致；端到端 PASS）。截图 `v21-50-main-final.png`、`v21-51-more-final.png`、`v21-52-main-replay-running.png`、`v21-53-main-dense-final.png`。
- **Stream「保存 + 稠密」新功能落地**：
  - 关键帧捕获：只在 `poseValid && STATE_TRACKING` 帧；回放仅**前向真实源帧**（frame 0,3,…117 → 38 个 tracked 帧真实 EuRoC JPEG；人工折返段不重复采，避免同图不同位姿）；live 每 6 个 tracked 帧灰度 JPEG fallback（`i420=null`）；`DenseKeyframeCapture.begin(ctx,"replay"/"live")`；只捕获 tracked+poseValid（本轮回放 kfReq=38、38 条 DENSE_KF、0 跳过）。
  - 保存 JSON：`name="实时VIO 回放 ..."`；`trajectory` 235 真实位姿（Rwc/twc/ts）；`keyframes` 抽样；`calibration/calibration_id`；`stats`（tracked/loops/depth/kf 等）；**`map_points` = 真实 VO 稀疏 landmark（`MonoSlamEngine.Frame.map3d` x,y,z,id,obs,created_frame 累积）**；`objects=[]`；`source="stream_vio_replay_euroc_mh01"`。**调试如实**：最初 map_points 空 → native `too few map_points (<3)`；改用轨迹锚点（twc）→ `too few keyframes with valid depth alignment (0/38)`（native 逐帧 MiDaS→VO 点 RANSAC 对齐需要真实地图点）；改为累积真实 `map3d` 点后成功（map.json 613,262 B，含真实 VO 点；见 `v21-logcat-stream-save-dense-final.txt`/`final2`）。
  - 流程：`saveDense()`（io 线程）→ `MonoMapStore.saveNewMap` → `DenseKeyframeCapture.finalizeToMap` → 若 `kfSaved>=2` 且 native 可用 → `OnDeviceDenseActivity(EXTRA_AUTO=true)`；无跟踪帧 → toast「无跟踪帧，未保存」+ AppLog；kf<2 → 明确 toast/日志；失败 → toast + AppLog。
  - **实测（最终 bench）**：`STREAM_SAVE_DENSE map=map_20261229_110517 poses=235 kfSaved=38 skipped=0 bytes=613262`；`KEYFRAME saved ... keyframes=38 images_moved=38 failed=0 skipped=0 pending_left=0`；`ONDEVICE auto trigger after Stream save ... keyframes=38` → **`ONDEVICE done ... entry=ondevice_map_20261229_110517 keyframes=38/38 V=21543 T=35503 P=21543 ms=14332 depth_ms=11090 align_ms=730 tsdf_ms=1220 mc_ms=35 files=6`** → **`DENSE_3D_OPEN id=ondevice_map_20261229_110517 name=本机稠密 · 实时VIO 回放 … metaV=21543 metaT=35503 metaP=21543`**（端到端 PASS，V>0/T>0，自动打开 3D 视图；`dense_maps/ondevice_map_20261229_110517` 已注册）。截图 `v21-40..44-stream-final-*.png`（idle/running/saving/dense）。**PSS/无 FATAL/OOM 见 §3。**
  - 无跟踪帧/关键帧不足/失败分支：代码路径与 toast 已实现；本轮成功路径未触发它们（无跟踪帧 live 未点保存；如实测需要需真实 tracked0 save 测试，未做，如实）。

### 1.4 版本/标签
- `appVersionName=21.0.0`、`versionCode 30`；`libmono_slam 21.0.0` + v21 note；`ON_CREATE v21.0.0-x86_64-bench code=30`；Stream 按钮「实时 VIO · 近场地图 / v21 精简」；v20→v21 主标题自动显示。

## 2. 构建 / 交付 / 证据
- **x86_64 bench（最终，实测用）**：`bench-x86_64.apk` **197,029,611 B / sha256 `819845a0952cc9639127dd87c0ce0a24ce9e6609f0ed029d7caf9da4f5139416`**（ON_CREATE `v21.0.0-x86_64-bench code=30`）。
- **arm64-v8a clean**：`release-arm64.apk` **162,706,610 B / sha256 `4f5801a7145cb7a21a867528c1958424db685c7784b39db758e1ce2390c0d716`**（clean :app:assembleRelease；**未在 arm64/真机运行**）。
- **交付** `视觉仓储_手机采集APK/v21.0.0-lean-fix/`：`xunjing-v21-arm64-v8a.apk`（162,706,610 B，sha 同上）、`xunjing-v21-x86_64.apk`（197,029,611 B，`819845a0…`）、`xunjing-v21.0.0-arm64.zip`（≈147.6 MB；含 arm64 APK + README；精确大小/SHA 见交付 `SHA256SUMS.txt`）、README、8 张预览、`SHA256SUMS.txt`；**未推 Git**。
- 中间 bench（仅开发调试，不作最终证据；对应日志/截图在 `device-run/earlier-builds/`）：`d883efd8…`（首次编译）、`fedbfcee…`（More 隐藏修复后主回放首次测试）、`05d19976…`（Stream 轨迹锚点失败/首次 live）、`819845a0…`（最终：真实 map3d 点，Stream 成功）。
- API35 主证据（最终 bench）：`device-run/v21-logcat-main-replay-dense-final.txt`、`v21-logcat-stream-replay-final2.txt`、`v21-logcat-stream-save-dense-final2.txt`、`v21-logcat-stream-live-final.txt`、`v21-logcat-final-all.txt`、`logs_pulled/session_20261229_110716.log`、`v21-meminfo-stream-live-final.txt`、`device-results.json`、最终截图（`v21-40..44`、`v21-50..58`、`v21-51b...`）与 UI XML（`ui-51-more-final.xml` 等）；`earlier-builds/` 为中间构建证据（不作为最终 bench 结果）。
- **内存/稳定**：末次 `dumpsys meminfo`（Stream live 结束）**PSS 112,798 kB / TOTAL RSS 210,516 kB / swap PSS 680 kB**；上一轮 live `104,800/203,032/675`；**全部 logcat/tmp 无 FATAL/OOM/Fatal signal**；session 12 条 STREAM 事件已落盘。
- **回归 quick**：主界面/更多/Stream/Dense 相关页面正常打开；主扫描回放、自动保存、自动稠密、Stream 回放、保存+稠密、自动 3D 视图全链路通过；检测入口（HomeDetect）**未在 v21 重新打开**（代码未改）；YOLO opt-in 开关未重复点开验证（仅默认 OFF 验证：`yoloRuns=0`、`yolo=off`、More 动态 mask 关）；LogDiag 按钮已接线但未点击；v17 回环运行/页未重跑；v14 标定设备回归未跑；**API29 v21 quick 已做（`xj_api29_x` Android10/API29/x86_64）**：`ON_CREATE v21.0.0-x86_64-bench code=30`；launch/main 截图、More（71 节点、长文本>70 = 0）、Stream idle（20 节点精简 UI：实时 VIO/实时相机/双传感回放/停止/保存+稠密/日志/返回/单行状态/路径判定，无长调试）PASS；**API29 主扫描回放→自动稠密尝试 104s 未取得 MAP_SAVED_OK（timeout，未验证完成），API29 回放/稠密/Stream 回放/相机未测（timebox）**。API29 上 More 的 `过滤走动的人…：开` 系旧偏好残留标签（新 `yolo_enabled_v21` 默认 false 由代码/API35 `yoloRuns=0` 证实；API29 未跑回放日志验证）；v18/v20 API29 证据仍冻结保留。
- **未测/限制（如实）**：物理 Mi8SE/真机、arm64 运行；API29 回放/稠密/Stream 回放/相机（quick 仅 launch/main/More/Stream idle；主回放尝试 104s 未完成保存）；live VIO 跟踪（静态 tracked0；live 图像流+IMU+UI 已验证）；live F 日志/live JPEG fallback（tracked0 不触发）；无跟踪帧 toast / kf<2 toast / auto-off / native 不可用 / 自动启动失败分支未实测（逻辑与日志已实现）；YOLO 手动开；HomeDetect；v17 loop；v14 设备回归；实时相机/在线导航；其他地图/分辨率；无 GT/不算 ATE；仅离线 DEMO。

## 2b. 修正说明（CAMERA_FAIL）+ API29 v21 quick
- **CAMERA_FAIL 误读修正**：`v21-logcat-stream-live-final.txt` 中 `12-29 11:07:36.011 6496 6496 E MonoSlam: CAMERA_FAIL 相机断开 onDisconnected` 来自**旧 MonoSlamActivity**（MonoSlamActivity.java:1433，旧页面相机在切到 StreamActivity 时被系统断开），**不是 StreamActivity 相机失败**；同一进程 `XJ21` 的 `LIVE v21`/`CAMERA frames=30..330`/`STOP frames=332` 与 gyro2712/accel2713 持续正常，预览有图、UI 显示 `实时相机 · 跳过 246`。原 README/verification 把该日志当作 Stream 相机断连是误读，已更正；**Stream 图像流+IMU+UI 已验证；仅 VIO 跟踪未验证（静态场景 tracked0）**。未改 APK（避免破坏已建 bench SHA/已测结果；可留待下版给 StreamActivity fail 加独立 tag 或切页前释放旧相机）。
- **API29 v21 quick（已做，timebox）**：`xj_api29_x`（Android10/API29/x86_64/2048MB）安装 bench `819845a0…`；`ON_CREATE v21.0.0-x86_64-bench code=30`；main 截图 `v21api29-01-main.png`；More `v21api29-02-more.png` + UI XML（**71 节点、长文本>70 = 0**）；Stream idle `v21api29-03-stream-idle.png` + UI XML（**20 节点**：实时 VIO/实时相机/双传感回放/停止/保存+稠密/日志/返回/单行状态/路径判定，精简无长调试）→ **通过**。返回 More 后启动主扫描回放：**104s 内未取得 `MAP_SAVED_OK`（timeout），API29 回放/自动稠密/Stream 回放/相机未验证**（`v21api29-logcat-*`/`v21api29-quick-results.json`、`v21api29-05-replay-running.png`/`v21api29-06-replay-done.png` 归档；未把 timeout 当通过）。旧偏好 `动态mask` 标签在 API29 显示“开”，系历史 prefs 残留；新 YOLO pref 默认 false 由代码与 API35 `yoloRuns=0` 验证。**未做 API29 live/稠密/Stream 回放**；Mi8SE/arm64 运行未测。

## 3. 与 v20 对照（API35，最终 bench；均为单次 AVD，非性能定论）
| 项 | v20 (code29) | v21 (code30) |
|---|---:|---:|
| 主扫描回放 120 帧 | 6.79 s / 17.67 Hz | **5.339 s / 22.47 fps** |
| 主回放 YOLO | 默认开，逐帧后台 | **默认 OFF：yoloRuns=0 yoloDets=0 yolo=off** |
| 主回放→保存→自动稠密 | 40kf → V29076/T50778 | **40/40 kf → V29076/T50778, ms=14914, waited=12ms, skipped=0；auto 3D 打开** |
| Stream 回放 FORWARD | 6.79 s / 17.67 Hz | **5.819 s / ≈20.6 Hz；semantic=0** |
| Stream 回放 239 帧 | 13.32 s；tracked235/ready200/fused199/depth30/loops11 | **12.019 s；同数值；drops=0；semantic=0；F 日志 56 行** |
| Stream 保存+稠密 | 无该按钮/无链路 | **38 kf → V21543/T35503, ms=14332；auto 3D 打开（entry ondevice_map_20261229_110517）** |
| Stream UI | 多行报告+map+debug+每帧 post | **4 按钮+预览+单行状态+单行判定；≤4Hz；无每帧大分配** |
| Stream live | 341 帧/24.6s；drops345（14.0/s）；gyro2437；语义开；tracked0 | **332 帧/27.4s；drops268（9.8/s，≈−30%/s）；gyro2712/accel2713；semantic=0；预览有图、UI「跳过246」；tracked0 静态；VIO 跟踪未验证；CAMERA_FAIL 为旧 Activity 残留** |
| 内存 | — | **PSS 112,798 kB / RSS 210,516 kB / swap 680 kB（live 末态）；无 FATAL/OOM** |

**结论**：P0 降载/UI/日志/稠密可靠/Stream 保存+稠密均实现；主回放+V>0/T>0+Stream 回放保存+稠密 V>0/T>0 实测通过；**Stream live 图像流+IMU+UI 已验证（drops/s ≈−30%，VIO 跟踪未验证/静态 tracked0；CAMERA_FAIL 为旧 MonoSlamActivity 残留日志）**；API29 v21 quick（launch/main/More/Stream idle）通过、回放/稠密未完成（如实）；其余未测项见上。v8 仍推荐稳定；v14 标定冻结；v20 保留；旧 artifacts 未改；未推 Git。

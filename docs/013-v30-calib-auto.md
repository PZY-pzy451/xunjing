# v30 标定修复：自动采集关键帧 → 自动筛帧 → 自动标定完成 + 全程手机日志

**日期**：2026-12-30｜**版本**：v30.0.0/code42｜**基线**：v29.0.0/code41（`72c7560`）
**用户反馈**：手机端标定采集后**直接卡住、一直没标出来**；需要程序**自动采集关键帧**，让标定**成功运行并结束**；需要**完整看到标定过程**，打印在手机端 log 上。

**结论**：新增一键 **`自动采集关键帧并标定（推荐）`**：自动开相机/预览 → 自动采集 ~10s/≤72 帧 → 自动逐帧缩略图筛查（角点/整板入画/清晰度/几何多样性，**最多72张好帧**，保留手眼所需密集时间对）→ 只把好帧送入原 ChArUco 内参+手眼标定 → 自动写档案、结果、自动滚到结果卡；不再要求用户按停止。全过程逐帧/分阶段/每5s心跳/120s看门狗/异常写入 **logcat `XunjingCharuco`**、**App 日志诊断 CHARUCO**、页面日志。**AVD Demo 自动筛帧 85→72 好帧：RMS 0.216px、72/72、手眼 pairs 46、verified=true、总 29.1s**；AVD 虚拟相机（无板）自动流程 10.1s 采 68 帧→筛 1.1s→`no_board_frames` 明确快速失败（不卡，全程 12.4s）。**真机带板流程未在本仓库运行，需用户装 v30 实测。**

## 1. 交付
- `xunjing-v30-arm64-v8a.apk` **222,581,721B** sha `151594bfab0b24f11616561973d692f51032db971a7f5da689c8e48c89f720a9`（仅arm64；未真机）
- `xunjing-v30-bench-x86_64.apk` **259,739,174B** sha `a5316ad2c5d85402469bf0fdedcfa88a7e7072851cd0d1bda17b2c24cb2dc607`（API35 AVD）
- `xunjing-v30.0.0-arm64.zip`、README_V30_CALIB_AUTO.md、REPORT_V30.md、verification.json、SHA256SUMS、preview、charuco、optional_da_v2、ORT license
- 版本 30.0.0/code42；APK 与 v29 基本同大小。设计 `docs/013-v30-calib-auto.md`；证据 `build-logs/v30/device-run/`。

## 2. 卡住原因 & 修复
- **旧**：手动采集 ≤120 帧（AVD JPEG 可到 1856×1392，2.58MP），停止后后台 `nativeCalibrateCharuco(全部120帧)` 全分辨率检测+`calibrateCamera`，无日志/无进度/无心跳/无超时；`busy=true` 禁返回/按钮；手机 CPU 可能几十秒–几分钟→看起来卡死；模糊/半板帧更糟。
- **v30**：一键自动：auto capture 10s/72帧 → 逐帧 800px 缩略图 `CharucoNative.detect` 筛帧 → 只送好帧（≤72）→ native+手眼 → 完成/失败都收口；每5s `CALIB_WAIT` 心跳；120s `CALIB_WATCHDOG` 解除 UI 并 token 忽略晚到结果；0 可用帧几秒内 `no_board_frames` 明确失败；**不再出现“采集后无日志死等”**。
- 联调修正：①`nativeDetectBoard` 2D-only 时 `n_markers=-1`，初版误当 markers<6 拒掉全部（demo 85 帧 usable=0）→ 视为未知、按角点/几何门控；②36/48 张子集手眼 pairs=24/15 不足 → 最终保留最多 **72 张好帧**（pairs=46）;③结果卡自动滚动（长日志下自动看到 VERIFIED）。

## 3. 自动关键帧筛选 `CharucoKeyframeSelector.java`
- 缩略图 ≤800px（存 `screening/thumb_%03d.jpg`）；2D 检测 + Laplacian 方差清晰度 + bbox 中心/大小/角度/归一化角点。
- 好帧：`ok`；角点 ≥27% 理论最大（14×8→≥25，10×7→≥15）；markers≥6（未知=-1 跳过）；整板入画 margin≥0.4%；覆盖率 3%–88%；sharp≥60（AVD demo 2100–2900）。
- 选择：先按时间顺序选几何差异帧（角点均位移≥3.5% / 中心≥4.5% / 尺寸变化≥10% / 角度≥5°）；再按分数补足到 ≤72 张（保留手眼 0.2s±0.07s 的密集时间对）。近好帧（板在画面但模糊）仅在入选<3 时最多补 8；仍<3→early fail 不调 native。
- 写 `session/auto_selection.json`（每帧指标/选中/原因/参数/selected_files）；日志每帧 `CALIB_SCREEN ...`。
- 只选帧，不改标定数学/QC/档案。

## 4. 手机端完整日志
- `adb logcat -s XunjingCharuco`；App **日志诊断 → CHARUCO**；页面日志区（最近 ~14k 字符，完整看 logcat/AppLog）；结束自动滚到结果卡。
- 行：`CALIB_ACTIVITY_OPEN`、`CALIB_AUTO button pressed/preview_ready/capture_start/time_limit/capture_done`、`CALIB_PREVIEW_READY`、`CALIB_CAPTURE frame=N`、`CALIB_CAPTURE_STOP`、`CALIB_PIPELINE start/done/early_fail/stale_result`、`CALIB_STAGE load/screen/calibrate_start/return`、`CALIB_SCREEN i=N/T corners= markers= sharp= center= size= usable= near= reject=`（每帧）、`CALIB_SELECT selected= files=[...]`、`CHARUCO_NATIVE start/done ms=`、`CHARUCO_INTRINSICS ok rms= used=/  image= K= rejected=`、`CHARUCO_HANDEYE start/done ms= pairs= ... fail=`、`CHARUCO_RESULT status= verified= ... profile= store=`、`CALIB_WAIT stage= stageMs= totalMs=`（5s）、`CALIB_WATCHDOG timeout`、`CALIB_RESULT`、`CALIB_PIPELINE exception`、`CALIB_PAUSE/DESTROY`。
- 120s 看门狗：`runToken++`、`busy=false`、按钮/返回恢复、显示超时；晚到结果被忽略。

## 5. AVD 实测（API35 x86_64，非真机）
### 5.1 Demo 自动筛帧→标定成功（85 帧合成板）
- `screen_done scanned=85 usable=85 near=85 selected=72 (diverse=21 fill/fallback=51) minCorners=25 minMarkers=6 sharpMin=60 ms≈3.3–3.4s`
- `CHARUCO_NATIVE done ms=24,768` → `CHARUCO_INTRINSICS ok rms=0.2156px used=72/72 image=[1280,960] K=[1198.75,0,640.27;0,1198.85,480.71;0,0,1] rejected=0`
- `CHARUCO_HANDEYE done ms=936 ok=true pairs=46 resMed=0.093 resP90=0.161 split=0.346 td=14.01ms tdCI=0.00ms`
- `CHARUCO_RESULT status=verified verified=true rms=0.2156 used=72 heOk=true totalMs=25,720 profile=charuco_1_20261230_125340.json store=FULL`；`CALIB_PIPELINE done ... totalMs=29,134`
- UI 自动滚到结果：`状态: VERIFIED ✓ (verified) · 内参 RMS 0.216 px · used 72/72 帧 · 手眼 QC=通过 · pairs=46 · td=14.0ms`（`07-demo-final-result.png`）；profile/auto_selection/last_result 实际存在；`CALIB_WAIT` 心跳 5008/10029/15048/20063ms。
- 调参：36 张→pairs24 unverified；48 张→pairs15 unverified；72 张→pairs46 verified（所以最终 72）。
- Demo 是合成/预录；仅验证自动筛帧→标定→verified→结束→日志链路，不代表实拍精度。

### 5.2 自动实时采集（AVD 虚拟相机无板）
- 点自动：`CALIB_PREVIEW_READY camera=1 jpeg=1856x1392 preview=1856x1392 timestamp_source=1 autoPending=true` → `CALIB_AUTO preview_ready -> begin capture`
- `CALIB_AUTO time_limit elapsedMs=10137 frames=68 -> auto stop + screen + calibrate`；`CALIB_CAPTURE_STOP frames=68 imuRows=1018 auto=true elapsedMs=10168`；每帧 `CALIB_CAPTURE`
- `screen_done scanned=68 usable=0 near=0 selected=0 ms=1119`（全 `charuco_corners_too_few(0)`）；`CALIB_PIPELINE early_fail status=no_board_frames`；`CALIB_PIPELINE done totalMs=1159`；UI 明确失败+建议；**全程12.4s，不卡**。
- `06-live-auto-logcat.txt`（156 条 XunjingCharuco 日志）、`06-live-auto-result.png`。

## 6. 未测/风险
1. **真机带板自动流程未运行**：v30 arm64 未真机；AVD 虚拟相机无板；Demo 合成。真机实拍筛选成功率/清晰度/反光/手眼/耗时未知；请用户实测并把 `XunjingCharuco` 日志发回。
2. **速度**：AVD 72 帧 native 24.7s（旧 85 帧 demo 全量；新筛 85→72）；真机可能更慢；120s watchdog 解除 UI 但后台 native 线程可能仍跑（晚到结果被忽略）；若常超时，可下调 AUTO_SELECT_MAX/采集帧数/降低检测分辨率（下一轮）。
3. **筛选阈值是启发式**（角点≥25/≥15、margin≥0.4%、cov 3–88%、sharp≥60、几何差异）；真机屏幕摩尔纹/反光/抖动可能需调；每帧 `CALIB_SCREEN` 给 reject 原因；0 可用时不硬标，直接失败建议。
4. **verified 条件未改**：pairs≥30、median≤2°、p90≤4°、split≤2°、td CI≤12ms、gyro≥20Hz/≥2轴/p95≥0.05；选帧太稀或转动不足→UNVERIFIED（K/D 存 `_unverified`，R 不写）；Demo verified 仅表示链路；真机需真正≥2轴旋转。
5. 标定板物理尺寸假设 25mm 方格（屏幕 2560×1440 1:1）；A3 备选；t_cam_imu 平移仍不估；非 VIO 精度标定。
6. v29 遗留未变：3DGSx 派生式非训练型；高分辨率/150KF/TSDF160 真机未测；卧室语义真实召回未测；warehouse7 v29/v30 未重跑；旧限制仍在。

## 7. 真机步骤
装 v30 arm64 → 电脑板全屏 → Core→1 标定→打开标定 → 点 `自动采集关键帧并标定（推荐）` → 距屏40–80cm整板入画，缓慢偏航/俯仰/滚转约10s（别按停止）→ 自动筛帧+标定 → 看页面/日志/结果。若失败把 `adb logcat -d -s XunjingCharuco` 或 日志诊断 CHARUCO 发回；`CALIB_SCREEN ... reject=` 会说明每帧为何被拒。

## 8. 证据
`build-logs/v30/device-run/{01-calib-page-v30.png, 02/03/04/05/06/07-* , 07-demo-final-result.png, 07-demo-final-logcat.txt, 06-live-auto-logcat.txt, 05-demo-72kf-logcat.txt, 04-demo-48kf-logcat.txt}`；`docs/013-v30-calib-auto.md`；代码 `CharucoKeyframeSelector.java`（新）、`CharucoCalibActivity.java`、`CharucoCalibEngine.java`。

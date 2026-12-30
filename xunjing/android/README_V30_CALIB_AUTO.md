# v30.0.0 / code42 — 标定修复：自动采集关键帧 → 自动筛帧 → 自动标定完成（全程手机日志）

**日期**：2026-12-30｜**基线**：v29.0.0/code41（`72c7560`）
**用户反馈**：手机端标定采集后**直接卡住、一直没标出来**；需要**程序自动采集关键帧**，让标定**成功运行并结束**；需要**完整看到标定过程**，能打印在手机端 log 上。

**结论**：新增**一键自动标定**（`自动采集关键帧并标定（推荐）`）——自动开相机/预览 → 自动采集约 10s（最多 72 帧）→ 自动逐帧缩略图筛出好关键帧（角点/整板入画/清晰度/几何多样性；最多 72 张好帧，保留手眼所需密集时间对）→ 仅把好帧送原 ChArUco 内参+手眼标定 → 自动写档案/结果/自动滚到结果；**不再要求用户按停止**。全过程逐帧/分阶段/心跳/超时/异常写手机 logcat `XunjingCharuco`、App 日志诊断 `CHARUCO`、页面日志。**AVD Demo 自动筛帧 85→72 好帧：RMS 0.216px、72/72、手眼 pairs 46、verified=true、总 29.1s**；AVD 虚拟相机（看不到板）自动流程 10.1s 采 68 帧→筛 1.1s→明确快速失败 `no_board_frames`（不卡）；**真机带板流程未在本仓库运行，需你装 v30 实测**。

## 1. 交付
| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v30-arm64-v8a.apk`（仅 arm64；**未真机运行**） | 222,581,721 | `151594bfab0b24f11616561973d692f51032db971a7f5da689c8e48c89f720a9` |
| `xunjing-v30-bench-x86_64.apk`（API35 AVD 实测） | 259,739,174 | `a5316ad2c5d85402469bf0fdedcfa88a7e7072851cd0d1bda17b2c24cb2dc607` |
| `xunjing-v30.0.0-arm64.zip` | 见 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |

版本 30.0.0/code42；dev-signed；APK 与 v29 基本同大小。设计/证据：`docs/013-v30-calib-auto.md`、`build-logs/v30/device-run/`、`docs/v30/`。

## 2. 为什么之前会“采集后卡住”
- 旧流程：手动采集 **最多 120 帧**（`MAX_FRAMES=120`，140ms 间隔）；AVD 实测 JPEG 可到 **1856×1392（2.58MP）**。停止后 `runSession` 在后台线程调用 `nativeCalibrateCharuco(paths)`，**对全部 120 帧做全分辨率 ChArUco 检测 + calibrateCamera**，中间**没有任何日志/进度/心跳/超时**；手眼 `OnDeviceHandEye` 再做 120 帧配对/网格搜索。手机 CPU 上很容易几十秒到几分钟，UI 只显示「运行标定中…」且 `busy=true`（返回键禁用、按钮禁用）→ 看起来直接卡死。若再混入模糊/半板/反光帧，检测/标定时间更不可控。
- v30 从根上收口：**自动采集 10s/最多72帧 + 逐帧筛掉坏帧 + 最多72张好帧 + 分阶段日志 + 每5s心跳 + 120s看门狗解除UI锁定 + 明确失败结果**。

## 3. v30 自动标定流程（推荐）

### 3.1 一键入口
- 标定页相机卡：**`自动采集关键帧并标定（推荐）`**（desc `charuco_auto_run`；primary teal）。
- 点一下即自动：请求/确认 CAMERA 权限 → 若未预览则自动开相机并等预览就绪 → **自动开始采集**（无需再点“开始采集”）→ 10s 或 72 帧自动停 → 自动筛关键帧 → 自动标定 → 自动结果 + 自动滚到「标定结果 / 证据」。
- 手动按钮保留：`开启相机预览`、`手动采集（IMU+帧）`（采集中变 `停止并标定`）；**手动停止也会自动筛帧+标定**；`读取 charuco_demo 并标定` 也走自动筛帧（用于 AVD 验证）。
- 采集期间提示：`自动采集中：已 N 帧 / x.xs（约10s）· 请缓慢旋转手机（偏航/俯仰/滚转）· 之后自动筛关键帧 · IMU gyro=... accel=...`；状态行 `自动筛关键帧 S/T（可用 U）` → `内参+手眼标定中…（关键帧 N）` → 结果。
- 自动流程参数：`AUTO_CAPTURE_MAX=72`、`AUTO_CAPTURE_MS=10000`、`AUTO_SELECT_MAX=72`、`CALIB_HEARTBEAT_MS=5000`、`CALIB_WATCHDOG_MS=120000`。

### 3.2 自动关键帧筛选（新 `CharucoKeyframeSelector.java`）
- 每帧解码为 ≤800px 缩略图（写入 `session/screening/thumb_%03d.jpg`），用 `CharucoNative.detect(path, board, K=null, D=null)` 只做 2D 检测；同时算 **Laplacian 方差清晰度**、角点 bbox 中心/大小/角度/归一化角点。
- **可用好帧条件**：检测成功；角点 ≥ 27% 理论最大（屏幕14×8→≥25；A3 10×7→≥15）；marker≥6（**2D-only 检测 native 返回 n_markers=-1 → 视为未知，只按角点/几何**；这是联调发现的坑，避免把所有帧误拒）；整板在画面内（四边 margin≥0.4%，不裁切）；覆盖率 3%–88%（不太远/不太近）；清晰度 Laplacian 方差≥60（AVD demo 实测 2100–2900；真机模糊帧会明显更低）。
- **选择**：先按时间顺序选几何差异帧（角点平均位移≥3.5% 或中心≥4.5% 或尺寸变化≥10% 或角度≥5°）；再从可用好帧按分数补足到最多 72 张——**保留手眼所需的密集时间对**（手眼 LAG_S=0.2s±0.07s；太稀疏会 pairs 不足）。
  - 调参实测：选 36 张→pairs 24（unverified）；选 48 张→pairs 15（unverified）；**选 72 张→pairs 46 → verified**。所以最终 AUTO_SELECT_MAX=72。
- 好帧 <3：若存在“近好帧”（板检测到且在画面但模糊/弱），最多补 8 张兜底；仍 <3 → **不调用 native**，直接 `no_board_frames` 明确失败（附可用/近好/入选数与拍摄建议），几秒内结束。
- 结果写 `session/auto_selection.json`（schema `xunjing.charuco_keyframe_selection.v1`）：每帧 corners/markers/sharp/center/size/angle/usable/near/reject/score/selected/select_reason、参数、selected_files、screen_ms；页面/日志中同步。
- 只把入选帧写入 `SessionData.frames` 传给原 `CharucoCalibEngine.run`（内参/手眼/QC/档案逻辑未改，不伪造/不插帧）。

### 3.3 全流程日志（手机端完整可见）
- **Logcat**：`adb logcat -s XunjingCharuco`（或 `adb logcat | grep -E 'CALIB_|CHARUCO_'`）。
- **App 内**：日志诊断（AppLog）→ 分类 **CHARUCO**；标定页底部日志区（保留最近 ~14k 字符；完整以 logcat/AppLog 为准）；标定结束自动滚到结果卡。
- **行类型**：
  - `CALIB_ACTIVITY_OPEN version=30.0.0(42) autoMax=72 autoMs=10000 selectMax=72 watchdogMs=120000`
  - `CALIB_AUTO button pressed` / `CALIB_PERMISSION granted autoPending=true` / `CALIB_AUTO preview_ready -> begin capture` / `CALIB_PREVIEW_READY camera=1 jpeg=1856x1392 ... timestamp_source=1`
  - `CALIB_CAPTURE frame=1 bytes=57256 auto=true t_ms=233` …（每帧）
  - `CALIB_AUTO capture_start ... intervalMs=140 maxFrames=72 timeMs=10000`；`CALIB_AUTO time_limit elapsedMs=10137 frames=68 -> auto stop + screen + calibrate`（或 `CALIB_CAPTURE limit reached`）
  - `CALIB_CAPTURE_STOP frames=68 imuRows=1018 auto=true elapsedMs=10168 calibrate=true`；`CALIB_AUTO capture_done frames=68 -> screening`
  - `CALIB_PIPELINE start session=... autoSelect=true watchdogMs=120000 autoSelectMax=72`
  - `CALIB_STAGE load_start/done`；`CALIB_STAGE screen_start frames=... maxSelect=72 thumbMax=800 sharpMin=60.0`
  - **每帧** `CALIB_SCREEN i=45/85 corners=90 markers=-1 sharp=2264 center=(0.53,0.51) size=0.41 usable=true near=true reject=-`
  - `CALIB_STAGE screen_done scanned=85 usable=85 near=85 selected=72 (diverse=21 fill/fallback=51) minCorners=25 ... ms=3391`；`CALIB_SELECT selected=72 files=[...]`
  - `CALIB_STAGE calibrate_start frames=72`；`CHARUCO_RUN start ...`；`CHARUCO_NATIVE start frames=72`；`CHARUCO_NATIVE done ms=24768`；`CHARUCO_INTRINSICS ok rms=0.2156px used=72/72 image=[1280,960] K=[...] rejected=0`
  - `CHARUCO_HANDEYE start poses=72 gyro=...`；`CHARUCO_HANDEYE done ms=936 ok=true pairs=46 resMed=0.093 resP90=0.161 split=0.346 td=14.01ms tdCI=0.00ms fail=-`
  - `CHARUCO_RESULT status=verified verified=true rms=0.2156 used=72 heOk=true totalMs=25720 profile=charuco_1_20261230_125340.json store=FULL`
  - `CALIB_WAIT stage=calibrate stageMs=... totalMs=5008/10029/...`（每5s心跳）；`CALIB_WATCHDOG timeout stage=... -> unblock UI; late background result ignored`（120s 未完成时）
  - `CALIB_PIPELINE done status=verified verified=true totalMs=29134`；`CALIB_RESULT ok status=verified verified=true rms=0.216 n_used=72/72 handeye_qc=true pairs=46 td=14.0ms store=FULL profile=...`
  - 异常：`CALIB_PIPELINE exception ...`、`CHARUCO_FAIL ...`、last_result.json 同样写 selection/status/QC。
- **看门狗**：`busy` 期间每 5s 打心跳；若 120s 仍未完成，打 `CALIB_WATCHDOG`，`runToken++`、`busy=false`、按钮/返回恢复、UI 显示超时（后台线程即使晚到结果也因 token 过期被忽略，不会覆盖界面/卡死）。`CALIB_WAIT` 心跳在 Demo 自动标定实测出现 5008/10029/15048/20063ms。

## 4. AVD 实测（API35 x86_64；非真机）
### 4.1 Demo 自动筛帧 → 标定成功（85 帧合成板）
- 入口：Core→打开标定→`读取 charuco_demo 并标定`（v30 也自动筛帧）。
- 日志：`screen_done scanned=85 usable=85 near=85 selected=72 (diverse=21 fill/fallback=51) ... ms≈3.3–3.4s`；`CHARUCO_NATIVE done ms=24,768`；`CHARUCO_INTRINSICS ok rms=0.2156px used=72/72 image=[1280,960]`；`CHARUCO_HANDEYE done ms=936 ok=true pairs=46 resMed=0.093 resP90=0.161 split=0.346 td=14.01ms tdCI=0.00ms`；`CHARUCO_RESULT status=verified verified=true ... store=FULL profile=charuco_1_20261230_125340.json`；`CALIB_PIPELINE done ... totalMs=29,134`。
- UI 自动滚到结果卡：`状态: VERIFIED ✓ (verified) · 内参 RMS 0.216 px · used 72/72 帧 · 手眼 QC=通过 · pairs=46 · td=14.0ms · K=[1198.753,0,640.265;0,1198.847,480.705] · D ... · verified=true`（截图 `07-demo-final-result.png`）。profile 文件 `charuco_1_20261230_125340.json`、`charuco_demo/auto_selection.json`、`last_result.json` 实际存在。
- 早期选 36/48 张时手眼 pairs=24/15 不足（unverified）→ 最终 72 张 pairs=46 verified。
- 说明：Demo 是合成/预录数据，只验证**自动筛帧→标定→verified→结束→日志**链路，不代表手机实拍精度。

### 4.2 自动实时采集（AVD 虚拟相机看不到 ChArUco）
- 点 `自动采集关键帧并标定（推荐）` → 自动权限/预览：`CALIB_PREVIEW_READY camera=1 jpeg=1856x1392 preview=1856x1392 timestamp_source=1 autoPending=true` → `CALIB_AUTO preview_ready -> begin capture`。
- 自动采集：`CALIB_AUTO time_limit elapsedMs=10137 frames=68 -> auto stop + screen + calibrate`；`CALIB_CAPTURE_STOP frames=68 imuRows=1018 auto=true elapsedMs=10168`；每帧 `CALIB_CAPTURE` 日志；`CALIB_AUTO capture_done frames=68 -> screening`。
- 自动筛帧：`screen_done scanned=68 usable=0 near=0 selected=0 ... ms=1119`（AVD 玩具相机无板，全部 `charuco_corners_too_few(0)`）；`CALIB_PIPELINE early_fail status=no_board_frames`；`CALIB_PIPELINE done ... totalMs=1159`；UI 显示明确失败+拍摄建议，`busy` 解除、可重试；**全程 12.4s，不再卡**。
- 日志：`06-live-auto-logcat.txt`（156 条 XunjingCharuco 行）；截图 `06-live-auto-result.png`。

### 4.3 其他
- v29 的 GPU/高分辨率/稠密/3DGSx/卧室语义路径未改；AVD 当前 logcat 无 FATAL/OOM（v30 测试后查看）。
- 标定板全屏窗口仍在 PC（Esc 关闭）；真机测试用同一板。

## 5. 真机怎么用 & 预期
1. 装 **v30 arm64（30.0.0 / code42）**；电脑保持 2560×1440 全屏标定板（按 Esc 关闭）。
2. Core → **1 标定 → 打开标定** → 点 **自动采集关键帧并标定（推荐）**（首次会请求相机权限，允许后自动继续）。
3. 手机距屏 40–80cm，让**整块 14×8 板**入画；**缓慢做偏航、俯仰、滚转**（≥2 轴，别只平移/别只停着）约 10 秒。不要按停止——程序会自动停、自动筛帧、自动标定。
4. 看页面状态/日志（或 `adb logcat -s XunjingCharuco`、App 日志诊断 CHARUCO）：`CALIB_CAPTURE` → `CALIB_SCREEN` → `CALIB_SELECT` → `CHARUCO_NATIVE/HANDEYE` → `CALIB_RESULT`；结束自动跳到结果卡。
5. 预期：屏幕板清晰、整板入画时，`usable` 高、入选 30–72 帧；AVD Demo 72 帧 RMS 0.216/手眼 pairs 46 verified；真机耗时可能更长（72 帧全分辨率检测+标定，AVD 24.7s；手机若 30–60s，页面每 5s 有 `CALIB_WAIT` 心跳，120s 兜底解除）。若结果 `UNVERIFIED`：K/D 仍保存（`_unverified` 档案，不写 R），看 `CHARUCO_HANDEYE done fail=...` / `reasons`；若 `no_board_frames`：看每帧 `CALIB_SCREEN ... reject=`（`corners<25`=板太小/太远/模糊；`board_edge(clipped)`=出框；`sharp<60`=太糊；`board_too_far/close`；`charuco_corners_too_few`=没检测到板）逐项调整（拉远/调亮/避免反光/缓慢转/开灯/擦镜头）。
6. 手动采集仍可用（会自动筛帧+标定）；AVD Demo 按钮仍可验链路。

## 6. 未测/风险（诚实）
1. **真机带板自动标定未在本仓库运行**：v30 arm64 未真机跑；AVD 虚拟相机看不到板，所以“真机 10s 自动采集→筛帧→verified”的实拍链路仍需你实测；Demo 是合成/预录 85 帧；真机实拍的清晰度/反光/手眼激励/耗时/成功率未知。
2. **速度**：AVD 72 帧 native 24.7s + 筛帧 3.4s + 其它 ≈29s；真机可能更慢；120s watchdog 会解除 UI 并忽略晚到结果（不等于后台真的停掉 native；不要再运行新标定或强杀即可）；若真机 native >120s，建议把 `AUTO_SELECT_MAX` 降到 60 或减少采集（下一轮可做自适应/更低分辨率检测）。
3. **筛选是启发式**：阈值针对演示/可见板（角点≥25、整板入画 margin≥0.4%、覆盖率3–88%、sharp≥60、几何差异）；真实手机抖动/反光/屏幕摩尔纹可能需要调阈值；每帧日志给出 reject 原因；0 可用时不会标定（比硬标失败好）。
4. **手眼 verified 条件未改**：pairs≥30、median≤2°、p90≤4°、split≤2°、td CI≤12ms、gyro≥20Hz/≥2轴/p95≥0.05；若选帧太稀或转动不足会 UNVERIFIED（K/D 保留，R 不写）；36/48 张的 pairs 不足说明必须保留密集时间对；若真机仍 pairs<30，可增采集时长/转速或放宽选择（未做）。
5. **标定板物理尺寸**：屏幕 14×8 假设 25mm 方格（2560×1440 屏 1:1）；改分辨率/缩放会导致尺寸变化；A3 10×7 40mm 备选；t_cam_imu 平移仍未估（单目不可观），非 VIO 精度标定。
6. v29 遗留：3DGSx 是派生式非训练型；高分辨率/150KF/TSDF160 真机未测；卧室语义真实召回未测；warehouse7 v29/v30 未重跑；旧限制仍在。

## 7. 证据（`build-logs/v30/device-run/`）
- `01-calib-page-v30.png`（新自动按钮/文案）；`07-demo-final-result.png`（VERIFIED + 自动滚到结果 + 日志）；`06-live-auto-result.png`（AVD toy 快速失败+建议）。
- `07-demo-final-logcat.txt`（完整 Demo 自动筛帧→72帧→verified 日志）；`06-live-auto-logcat.txt`（完整 live 自动采集 68帧→筛帧→no_board 日志）；`05-demo-72kf-logcat.txt`、`05-demo-72kf-result.png`、`04-demo-48kf-logcat.txt`、`03-demo-auto-select-logcat.txt`、`02-demo-auto-select-logcat.txt`（调参过程）。
- `docs/013-v30-calib-auto.md`；代码：`CharucoKeyframeSelector.java`（新）、`CharucoCalibActivity.java`、`CharucoCalibEngine.java`。

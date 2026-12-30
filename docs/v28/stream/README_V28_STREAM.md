# v28-A — Live 预览提帧率 + 自适应关键帧 + 弱纹理/天花板覆盖（StreamActivity / mono_slam_jni）

日期：2026-12-30｜任务：task-92｜写 scope：`StreamActivity.java`、`mono_slam_jni.cpp`（仅 live weak bit32 + makeInfo）、`docs/v28/stream/**`
未跑 gradle / 未跑 AVD（lead 统一构建与实测）；本子任务只做 javac / NDK 语法检查。

## 1. 改了什么（按用户反馈）

| 反馈 | v28 改动 |
|---|---|
| 显示图太卡 | **独立 15fps live 预览 pump**：Camera2 listener 收到 Y 后**先**复制到受锁 `previewY`（即使 SLAM worker busy / 本帧会被丢，也先更新预览），UI Handler 每 66ms 用**复用 Bitmap + 复用 int[]** 画灰度到 `preview`；worker `process()` 不再为 live 生成 Bitmap；replay 预览逻辑不变 |
| 关键帧难取、建图空缺 | **live 自适应关键帧**：首帧立即采；`tracked-lastKfTracked>=2 && (dt>=0.22 || frames%stride==0)`；`dt>=0.65 && tracked>lastKfTracked` 强制；上限 **72**；仅 tracked+poseValid 帧可采；replay 保持前向每 3 帧（38–40） |
| 白墙/天花板/封闭空间弱纹理 | **live 弱纹理预设**（`xunjing_v28/weak_texture_boost` 默认 ON，高级选项可关）：`flags = 19 | (live && on ? 32 : 0)`；`makeConfig` 在 `presetMode==0 && (slamFlags&32)` 时覆盖特征/阈值/KLT/初始化参数；makeInfo 增 `live_weak_texture`；开始前显示小空间/天花板拍摄引导；说明与限制完整解释能力边界 |
| 保留 v27 | LoopOnline / AutoLoop / save / auto dense / ST_* 状态机 / 保存 guard / GPU 选择（InferenceBackend）等全部未改 |

## 2. 精确文案（供 AVD/人工核对）

### 2.1 开始前新增可见提示（amber，desc `stream_low_texture_tip`）
`小空间/弱纹理：慢速平移+旋转，四周拍完再缓慢仰拍天花板；让门/家具/灯具/墙角入镜，避免贴白墙。`

### 2.2 高级选项新增（默认折叠）
- 按钮：`弱纹理增强（更多特征/低阈值，推荐）：已开启` / `…：已关闭`（desc `stream_weak_texture_toggle`）
- 说明：`仅实时相机、下次采集生效（回放固定 EuRoC 预设）；默认开启。弱纹理增强=特征 420 / 更低检测阈值 / 更大 KLT 窗口 / 更宽 FB 门限 / 更易初始化；更多关键帧（≤72）与更多特征可缓解白墙/天花板空洞，但不保证无空洞。`
- 点击 toast：`已开启弱纹理增强：实时采集使用更多特征/低阈值（更吃 CPU，但更利于白墙/天花板）` / `已关闭弱纹理增强；实时采集回到默认特征配置`
- AppLog：`STREAM weak_texture_toggle on=true|false`

### 2.3 状态行（user-level）
- live：`正在实时采集… 已采集 N 帧 · 关键帧 K/72`
- replay：`正在回放… 已采集 N 帧[（重访校验）] · 关键帧 K/40`（v28 起 replay 也显示 KF 计数；实际通常 38）
- 停止可保存/save 状态沿用 v26/v27 文案（未改）

### 2.4 技术详情（`stream_tech_stats`）新增
`IMU … · 关键帧 K/上限 · 用时 … · 质量：…`
`弱纹理增强：开|关|不适用(回放) · flags=19|51 · 预览：独立 pump 目标15fps（灰度）|回放 due 帧`

### 2.5 说明与限制新增（折叠内）
`封闭小空间/天花板：纯白墙、天花板缺少可跟踪纹理，单目 KLT 容易跟丢或三角化不足，会出现轨迹断开或稠密空洞。IMU 只用于融合预览/栅格（不写入保存的轨迹/关键帧），当前没有 IMU-only 关键帧 fallback。本版用更多关键帧（实时最多 72 张）+ 弱纹理增强（更多特征/低阈值，可选）+ 更易初始化来缓解；不保证封顶、不保证无空洞。请慢速、有重叠地拍，让门/家具/灯具/墙角等有纹理物体入镜，四周拍完再缓慢仰拍天花板。`
`实时取景预览为灰度、独立 pump 目标 15fps（不阻塞 SLAM worker）；关键帧仍保存彩色 JPEG（live I420→JPEG）。关键帧为自适应采集，上限 72（达到上限后停止新增，仍可保存）；回放固定前向 stride=3（约 38–40 张）。`

## 3. 实现细节

### 3.1 预览 pump（`StreamActivity.Run`）
- 新字段：`previewLock / previewY / previewSeq / previewSeenSeq / previewBmp / previewPx / previewDispW/H / previewAttached / previewShown / previewSkipped / previewT0 / previewLastLog / previewPumpRunning`；`PreviewPump` 为 Run 内 `Runnable`（post 到 Activity 的 `ui` Handler）。
- `open()`：确定 w/h/orientation 后调用 `startPreviewPump()`（仅 live；分配 byte[w*h] + 按 orientation 旋转后的 Bitmap/int[]；`ui.post(previewPump)`）。
- Camera2 listener：
  1. 先读 Y 平面到 `previewY`（受 `previewLock`，`previewSeq++`）——**在 `busy.compareAndSet` 之前**，所以 SLAM 慢/丢帧时预览仍更新；
  2. 再 `busy.compareAndSet(false,true)`；失败 → `drops++` 并 return（预览已更新）；
  3. 读取 Y 到 SLAM 的 `yBuf`（同一 Image，保证同一帧；仅接受帧才读第二次），继续 U/V（v24 RGB 关键帧逻辑不变）、worker.execute(process)。
- pump（UI 线程）：若 `live && previewPumpRunning && !cancel && active==this && uiState==ST_RUNNING`，取最新 seq（`previewSeenSeq` 去重）→ `fillPreviewPixels`（支持 sensor orientation 0/90/180/270 的旋转映射）→ `previewBmp.setPixels(previewPx,...)`；首次 `preview.setImageBitmap(previewBmp)`，之后复用同一 Bitmap + `preview.invalidate()`（不分配新 Bitmap/int[]）；`previewShown++`。每 66ms 自调度；`ST_RUNNING` 之外保持 dormant（不画）。
- 日志（tag `XJ21`）：`PREVIEW_PUMP start live=1 target_fps=15 size=WxH display=WxH rotation=...`；运行中每 60 帧或 2s：`PREVIEW_PUMP shown=… skipped=… fps=… drops=… seq=…`。
- 清理：`stopPreviewPump()` 置 `previewPumpRunning=false` + `ui.removeCallbacks(previewPump)`；在 `StreamActivity.stop()`（对 active + lastRun）、`Run.close()`、`onDestroy()` 调用；`onDestroy` 再 `ui.removeCallbacksAndMessages(null)`、shutdown worker/io。
- `process()`：移除 `if(live && pv==null)pv=grayBitmap(gray,w,h)`；`pv=previewBitmap`（live 为 null，replay 为 due 帧 Bitmap）→ `post()` 只在 `fpv!=null` 时 `preview.setImageBitmap(fpv)`。因此 live worker 不再做任何 Bitmap 生成。
- 预览是**灰度取景**（来自 Camera2 Y plane）；彩色仅用于关键帧 JPEG（I420→JPEG）。未做彩色预览（需 YUV→RGB 每帧，开销大，不在本次）。

### 3.2 自适应关键帧（live）
- 字段：`lastKfTime=-1e9; lastKfTracked=-1; kfLimitLogged=false;`；常量 `LIVE_KF_MAX=72, REPLAY_KF_LIMIT=40`；`kfLimit()` = live?72:40。
- 在 `tracked++` 后（仅 `f.poseValid && f.state==STATE_TRACKING`）、`f.Rwc/f.twc` 可用时判定：
  ```
  capOk = kfRequested < 72
  first = lastKfTracked < 0
  due   = first
        || (capOk && tracked - lastKfTracked >= 2 && (time - lastKfTime >= 0.22 || frames % stride == 0))
        || (capOk && time - lastKfTime >= 0.65 && tracked > lastKfTracked)
  kfDue = capOk && due
  if (kfDue) { kfRequested++; lastKfTime=time; lastKfTracked=tracked; DenseKeyframeCapture.capture(...) }
  ```
  - `stride = DenseKeyframeCapture.STRIDE_LIVE = 6`；`time` 为相机时间戳（秒，+td）。
  - **只采 tracked+poseValid 帧**；LOST/INITIALIZING 不采。
  - 首次跟踪立即采（不等 frames%6、不等 0.22s）。
  - 达到 72 后不再采；首次到达 cap 时打 `KF_LIMIT live kfLimit=72 kfRequested=72 tracked=…`。
  - replay 仍 `frames<=120 && (frames-1)%stride==0`（stride=3），逻辑完全未改（数量 38–40）。
  - 更新 `lastKfTime/lastKfTracked` 在 `capture` 调用前（即使 capture 因 backpressure 跳过也推进节奏，避免每帧重试）。
- `summary()` 追加 `kfLimit=… weakTexture=on/off liveFlags=… previewPump=<shown>`；`buildStreamMap.stats` 追加 `kf_limit`、`kf_policy=live_adaptive_v28|replay_forward_stride3`、`weak_texture_boost`、`live_preview_pump=v28_15fps_decoupled`；`map.json` 其余字段/`auto_loop` 逻辑不变。

### 3.3 弱纹理 live 预设（bit32）
- Java：`weakTextureOn()` 读 `SharedPreferences("xunjing_v28").getBoolean("weak_texture_boost", true)`；`setWeakTexture` 写；`configure()`：
  `boolean boost = live && weakTextureOn(); flagsUsed = 19 | (boost?32:0); new MonoSlamEngine(w,h,c, live?0:1, flagsUsed);`
  日志：`LIVE_FLAGS v28 live=1 weak_texture=1 flags=51 kfLimit=72`（关闭：`flags=19`）。
- C++ `makeConfig`：仅 `presetMode==0 && (slamFlags&32)` 覆盖（按任务建议精确值）：
  ```
  target_features=420; quality_level=0.006; min_distance=6; klt_win=31; klt_max_levels=4;
  fb_thresh_px=8.0; max_new_features_per_frame=160; pnp_min_inliers=8; pnp_ransac_iterations=200;
  min_tracked_features=10; init_min_points=24; init_min_tracked=16;
  init_min_median_disparity_px=6.0; init_min_tri_angle_deg=1.5; tri_min_angle_deg=1.8; max_lost_frames=8;
  ```
  其余保持 default live preset（block_size 7, init_min_frames 2, init_ransac 1.5, init_inlier_ratio 0.4, init_max_frames 80, tri_anchor_gap 2, tri_max_reproj 2.5, tri_max_anchor_age 60, depth 0.05–200 等）。
  - **flags 19 的 BA/reloc/feedback 解析在原位置之后原样执行**：bit0=BA(w16/e4/i3)、bit1=reloc(orb600/try5/db20/every8)、bit4=feedback；bit32 不影响它们。
  - 仅 presetMode==0（live）生效；replay presetMode=1 即使 flags 有 32 也不覆盖（实际 replay 传 19）。
  - `makeInfo` 新增 `"live_weak_texture":0|1`（由 `(h->slamFlags & 32)!=0`），其余字段不变。

## 4. 校验（本子任务已做）
- `docs/v28/stream/javac_check.log`：JDK21 `javac -source 8 -target 8` 对 `StreamActivity.java`（classpath=release classes + R.jar + android-35）**EXIT 0**（仅既有 deprecation 提示）。
- `docs/v28/stream/ndk_syntax_check.log`：NDK r26.2 clang++ `-fsyntax-only`（arm64、与 v27 构建同 flags，含 ORT include；`-DXUNJING_HAVE_ORT=1`）对 `mono_slam_jni.cpp` **exit 0**（仅命令 args 引号造成的 2 个 pp-token warning，不影响编译）。
- 未构建 APK、未运行 AVD/真机（按分工 lead 统一）。

## 5. Lead AVD / 真机测试要点
1. **回放回归**：安装后 Core→采集建图→开始双传感回放（演示）→等待结束：状态行应为 `… · 关键帧 38/40`；`PREVIEW_PUMP` 不应出现（仅 live）；LoopOnline/AutoLoop/保存+dense/GPU 选择照旧。
2. **live 开始前**：截图应见 amber 提示（`stream_low_texture_tip`）；`高级选项` 里见 `弱纹理增强…：已开启`（`stream_weak_texture_toggle`），点一下变已关闭、toast；杀进程重开保持（`xunjing_v28/weak_texture_boost`）。
3. **live 预览**：点「开始实时相机采集」授权→logcat `XJ21 PREVIEW_PUMP start live=1 target_fps=15 ... rotation=…`；之后每 60 帧/2s 出现 `PREVIEW_PUMP shown=… fps=… drops=…`；预期 `fps` 接近 ~10–15（AVD 软件相机可能更低），**即使 `drops` 增长/ SLAM 慢，`PREVIEW_PUMP shown` 仍持续增长**（证明预览与 worker 解耦）。画面方向/内容应与旧预览一致（rotation 0/90/180/270；AVD 后摄通常 90）。
4. **live 关键帧**：logcat `LIVE_FLAGS v28 live=1 weak_texture=1 flags=51 kfLimit=72`；`DENSE_KF source=live frame=…` 应首帧即采、此后稀疏跟踪仍按 0.22s/0.65s 规则采；状态行 `关键帧 K/72` 增长；到 72 后 `KF_LIMIT live kfLimit=72 ...`；`summary`/`STREAM` 末尾 `kfReq=… kfLimit=72 weakTexture=on liveFlags=51 previewPump=…`；保存后 `map.json.stats` 应有 `kf_limit=72, kf_policy=live_adaptive_v28, weak_texture_boost=true, live_preview_pump=v28_15fps_decoupled`。
5. **弱纹理开关**：高级选项关闭后重新开始 live：`LIVE_FLAGS ... weak_texture=0 flags=19`；`makeConfig` 用 default live 参数；再开启 `flags=51`。回放始终 flags=19。
6. **关键帧上限/保存**：72 张时停止新增但可保存；稠密耗时可能随 KF 增加（72 vs 38）明显上升；`ONDEVICE` 是否 OOM/过慢需真机/AVD 观察。
7. **保存/回环/GPU 回归**：live 停止→保存并生成 3D；在线回环不跑（live）；保存时 AutoLoop 兜底、GPU 后端、稠密、World 仍应正常。
8. **天花板提示**：`说明与限制` 展开应见新增两段（完整原文）；无 IMU-only fallback 的声明明确。

## 6. 风险 / 未测
- **未 build/未 AVD/未真机**：预览实际 fps、旋转方向、UI 布局、Copy 对相机线程影响均无实机数据；若 preview 方向不对，调 `fillPreviewPixels` 的 ori 映射（已实现 90/270/180/0；sensor orientation 通常 90/270，待 AVD 截图确认）。
- 预览 pump 每帧读 Y 两次（先预览、再接受时 SLAM）并持锁转换；主线程 `fillPreviewPixels+setPixels` 约数百 k 像素，可能占用主线程数 ms；在低端机若 UI 卡顿需降低 pump 频率到 12fps 或移到后台生成 Bitmap；本次未实测。
- **关键帧自适应**：首帧立即采 + 0.22/0.65 规则 + 72 上限；这是启发式，未在真实弱纹理房间验证“封顶/无空洞”；可能增加低质量 KF（模糊/无纹理仍被采），稠密质量/耗时可能变化；上限后不再新增；LOST 不采；无 IMU-only fallback。
- **弱纹理预设**：参数未在设备验证；更多特征/更大 KLT 窗口/更宽 FB 门限会增加 CPU（可能降低 live 帧率/预览 pump 实际 fps）；低阈值可能引入坏特征/误匹配；对动态场景/强光/反光影响未知；未做 GT 对比；BA/reloc/feedback 未改但仍共用 flags。
- 状态行 `关键帧 K/72` 只在 due 帧（≈4Hz）更新，可能比实际 KF 略滞后；`PREVIEW_PUMP` 仅在 logcat（未进 AppLog），lead 需 `adb logcat -s XJ21` 或转发日志；summary 里 `previewPump=shown` 不是 fps。
- live 停止时沿用 v26 清预览（`stop()` 清 drawable），所以停止后的保存页不显示最后一帧；不影响保存。
- 未测 live 保存/自动回环/GPU 新组合；未测多任务/切后台/来电话；未测 AVD 虚拟相机无纹理导致无法初始化（若 AVD 虚拟场景给不了可跟踪特征，live 可能一直 INITIALIZING；需真机或 AVD 相机测试；回放路径仍可验证所有非 live 行为）。
- **回放仍标准 38–40 KF**；没有把 replay 改成 72；回放 KF 上限显示 40 是理论前向帧数（1,4,…118→40），实际 38 因 backpressure/skip；`kf_limit` 字段是上限不是实际数（实际看 `dense_keyframes_captured`）。
- 没有修改 `Core/Semantic/Dense/CMake/build.gradle/InferenceBackend`；`mono_slam_jni.cpp` 只改 makeConfig 弱纹理块与 makeInfo 字段。

# v29-A — 高分辨率采集 + 关键帧 150/更密 + 稠密 TSDF 160/72 帧子采样

**任务**：task-94（用户真机反馈：GPU 已正常；关键帧数量太少、分辨率太低、稠密点云不完整）。
**写范围**：`StreamActivity.java`、`DenseKeyframeCapture.java`、`OnDeviceDenseJob.java`、`OnDeviceDenseActivity.java`、`docs/v29/stream/**`。未改 Core/WorldDetail/Semantic/3DGS/CMake/其他 agent 文件；未 build/AVD（lead 统一构建/实测）。

## 1. ① live 高分辨率采集（默认 ON）

- **pref**：`xunjing_v29` / `capture_hi_res`（boolean，默认 **true**）。
- **Stream 高级选项**（新增）：
  - 按钮 desc `stream_hires_toggle`；文案：`高分辨率采集（1280×960，推荐）：已开启` / `…：已关闭`。
  - toast：`已开启高分辨率采集：下次实时采集按 4:3 选最高 ≤1280×960（实际以相机支持为准；更吃 CPU/内存）` / `已关闭高分辨率采集：实时采集回到 640×480`。
  - 说明：仅实时相机、下次采集生效；回放固定 752×480；关闭=原 640×480。
- **Camera2 选尺寸**（`open()`）：
  - ON：优先精确支持 `1280×960` → `960×720` → `640×480`；若都无则取最大 4:3 且 ≤1280×960；再无则走旧“接近 640×480 的 4:3”路径；最后任意 YUV 尺寸中取接近 640×480 者。**所有情况不崩，实际 chosen 写日志**。
  - OFF：保持旧逻辑（4:3、≤1280、最接近 640×480；无则 fallback 任意 YUV）。
  - 日志（logcat tag `XJ21` + AppLog）：`LIVE_RES chosen=WxH requested=1280x960 hi_res=1 supported=WxH,WxH,...`（OFF 时 requested=640x480 hi_res=0）。`supported` 是相机全部 YUV sizes（截断 ~220 字符）。
  - 回放仍 `w=752,h=480`；`captureReqW/H=752/480; captureHiRes=false`；日志 `LIVE_RES` 不用于回放。
- **标定缩放**：既有 `profile.imageSize[0]*h==...w`（4:3）匹配 + `MonoCalibration.streamProfile(p,w,h)` 按宽度比例缩放 K；Mi 8 SE fallback 按 raw 4032×3024 → w/h 缩放；高分辨率 1280×960 与 640×480 同为 4:3，旧 profile 仍可匹配（K 缩放 2×）。
- **预览 pump 高分辨率降采样**：
  - `previewStep = max(1, ceil(max(w,h)/640.0))` → 1280×960→**step 2**，960×720→2，1024×768→2，**640×480→1（原路径完全不变）**。
  - 采样后 `previewSW=w/step, previewSH=h/step`；按原 orientation 旋转映射（90/270 旋转，180 翻转，0 原样）；`previewBmp/previewPx` 仅分配**显示尺寸**（1280×960 → 480×640 显示，307,200 px，与 640 路径相同；**不是** 1280×960 ARGB）；`previewY` 是完整 Y 源 buffer（1.2MB），listener 在 busy 判定前复制（保证 SLAM 丢帧时预览仍更新）。
  - 日志：`PREVIEW_PUMP start ... source=1280x960 step=2 sample=640x480 display=480x640 rotation=90`；周期 `PREVIEW_PUMP shown=… fps=… drops=… seq=… source=… step=2 display=…`。
  - 640 路径：step=1，采样与映射公式和 v28 等价（已用逻辑模拟验证 0/90/180/270 覆盖全部目标像素）。
- `buildStreamMap.stats` 新增：`capture_requested_size`（如 `1280x960`/`640x480`/`752x480`）、`capture_size`、`capture_hi_res`、`capture_supported`、`capture_hi_res_pref`。
- 已知/边界：高分辨率让每帧 KLT/特征/融合/写入更耗 CPU、内存；**SLAM worker 可能更慢/丢帧更多**（预览 pump 解耦，仍 15fps 目标）；AVD 虚拟相机可能不支持 1280×960 → 会 fallback 640×480 并写 `LIVE_RES chosen=640x480 requested=1280x960`；真机高分辨率效果/帧率未测。

## 2. ② live 关键帧更多：上限 150 + 更密策略

- `LIVE_KF_MAX` **72→150**；replay 仍 `REPLAY_KF_LIMIT=40`，固定前向 stride=3（38 张）。
- live 规则（仅 `poseValid && TRACKING` 帧，仍不伪造位姿）：
  - **首帧 tracked 立即抓**（`lastKfTracked<0`）；
  - `tracked-lastKfTracked >= 1 && (time-lastKfTime >= 0.10 || frames%stride==0)` → 抓；
  - `time-lastKfTime >= 0.35 && tracked>lastKfTracked` → **强制抓**；
  - `kfRequested < 150`；到上限打 `KF_LIMIT live kfLimit=150 kfRequested=150 tracked=…`，之后不再新增（仍可保存）。
- 状态行：live `正在实时采集… 已采集 N 帧 · 关键帧 K/150`；replay `… · 关键帧 K/40`；技术详情保持 K/上限。
- `summary()` 末尾：`kfLimit=150 weakTexture=… liveFlags=… previewPump=… capture=WxH captureReq=… hiRes=… previewStep=…`。
- `buildStreamMap.stats`：`kf_limit=150` live，`kf_policy=live_adaptive_v29`；replay `kf_limit=40`、`kf_policy=replay_forward_stride3`。
- `DenseKeyframeCapture.MAX_PENDING` **6→10**（高分辨率/更多 KF 写入背压缓冲；超限仍 skip 并计数）。
- live JPEG 质量：`i420` 压缩与灰度 fallback 均 **86→90**（回放 asset 直接拷原图，不重压）。
- 100/150 张 KF 的 JPEG 写入量明显增大（每张 1280×960 JPEG ≈ 数百 KB，150 张≈几十 MB）；`dense_keyframes` 原图全量保留（语义/3DGS/导出用全部；稠密只在 staging 抽样 72，见 §3）。
- **AVD 注意**：虚拟相机 toy scene `tracked=0` → live 自适应 KF/150 上限/高分辨率 live 都不能在 AVD 验证；需真机；replay 回归仍应 `kfReq=38 kfLimit=40 flags=19 previewPump=0`。

## 3. ③ 稠密增强：TSDF 默认 160（128/160/192）+ 稠密输入均匀抽样 ≤72

### 3.1 TSDF maxDim
- `OnDeviceDenseJob.MAX_DIM` **128→160**（默认）。
- pref `xunjing_v29` / `dense_maxdim`（int，默认 160；仅接受 128/160/192；非法回退 160；clamp 64..192）。
- API：`OnDeviceDenseJob.getMaxDim(Context)`、`setMaxDim(Context,int)`；`Snapshot` 新增 `maxDim`。
- `runJob` 取 `final int maxDim=getMaxDim(app)`；native 调用（5 参 `nativeReconstructBackend` / 旧 4 参 fallback）全部用 `maxDim`；`MAX_DIM` 静态常量仅作默认/兼容；日志 `ONDEVICE start ... maxDim=160`、`native start ... maxDim=160`、`done ... maxDim=160`；meta `tsdf_max_dim`/`dense_max_dim`；run `max_dim`。
- **UI**：
  - Stream 高级选项新增按钮 desc `stream_dense_maxdim_toggle`：`稠密 TSDF 分辨率（128/160/192，默认160）：160`，点击循环 160→128→192→160，写 pref；toast/`AppLog`。说明：越高越细、越慢越耗内存；仅后续稠密；原地图语义/3DGS 全 KF 不变。
  - `OnDeviceDenseActivity`：PREPARING/RUNNING/SUCCESS 显示 `TSDF 分辨率 maxDim`、`稠密输入 used/requested 帧（source）`；SUCCESS 若 requested>used 显示“输入 N 帧，稠密均匀抽样 used 帧；原地图保留全部，语义/3DGS 仍用全部”。
  - 说明与限制已更新（150 KF / 高分辨率 step / TSDF160 / 72 抽样）。
- 边界：`DenseMapActivity` 仍有 `OnDeviceDenseJob.MAX_DIM` 静态展示（不在 task-94 写 scope）；pref 设 128/192 时该页可能仍显示 160——建议 lead 顺手改 `getMaxDim(ctx)`（或知悉）。

### 3.2 稠密输入帧子采样（只影响 staging 副本）
- 当 `dense_keyframes.json` 的 `frames.length() > 72`：
  - `OnDeviceDenseJob` 在 **dataset staging**（`cache/ondevice_dataset/<map>`）均匀取 **72** 帧（含首尾）：`idx = round(j*(nf-1)/71)`，去重保序；
  - 只拷贝选中帧图片到 `dataset/keyframes/`；
  - 写过滤后的 `dataset/dense_keyframes.json`（frames=选中 72，`keyframe_count=72`，附 `dense_subsample{requested,used,policy,note}`）；
  - **不修改原 map 的 `dense_keyframes.json`/`keyframes/`**（语义/3DGS/导出/用户地图仍用全部 150）。
- `nf <= 72`：选全部（`source=all_input`），0 改动语义。
- 字段：`meta` 与 `run`/`ondevice_run.json` 新增：
  - `dense_input_frames_requested`（原 KF 数，如 150）
  - `dense_input_frames_used`（实际送原生，如 72）
  - `dense_input_frames_source`：`"72_subsample"` 或 `"all_input"`
  - `dense_input_frames_max=72`、`dense_input_frames_policy`、`tsdf_max_dim`/`dense_max_dim`
  - 日志 `DENSE_INPUT_FRAMES requested=150 used=72 source=72_subsample maxFrames=72 map=…`；`native start ... keyframes=72/150 framesSource=72_subsample maxDim=160`；`done ... keyframes=72/150 framesSource=72_subsample maxDim=160`
- `nf>72` 时 `Snapshot.framesRequested/Used/Source`；`keyframes` 统计为 used；`meta.source` 带 `（输入 N 帧，稠密均匀抽样）`。
- 逻辑模拟（`logic_check.txt`）：38→38、72→72、73→72、100→72、150→72、200→72；首=0、尾=nf−1、唯一；首尾保留。
- 边界：72 帧上限可能放弃部分覆盖（尤其 >150 长扫描）；比 v28 的 38KF 多约 89% 输入但耗时/内存按比例增加；TSDF160 比 128 更慢/更耗内存（AVD 2GB 或低端机有 OOM 风险，可选 128）；AVD 上没有 >72KF 的现成 map → **72 子采样需 lead 用合成 map（复制 frames 到 >72）或真机 150KF map 实测**；本 agent 只做静态/javac/逻辑模拟，未 AVD。

## 4. ④ 诚实边界（会写入报告）
- 高分辨率/150 KF/TSDF160 显著增加 CPU/内存/耗时；高分辨率可能降低 live 追踪帧率（虽然预览仍 pump）；未真机测。
- 3DGS/语义/导出仍用原 map 全部 KF；只有**稠密输入**均匀抽样到 72。
- 纯白天花板仍可能空洞；无 IMU-only fallback；150 KF/72 抽样都是启发式；不保证封顶/水密/无空洞。
- AVD 虚拟相机 tracked=0，不能验 live 关键帧/150 策略/高分辨率实时追踪；AVD 可能只支持 640×480 → fallback 日志是预期；真机（MI 8 SE）才是目标。
- 原地图关键帧/位姿/语义/3DGS 不受 staging 过滤影响；未改 native dense 算法/CMake。
- 旧兼容：`OnDeviceDenseJob.MAX_DIM` 仍保留（默认 160）；旧 4 参 native fallback 用 maxDim；旧 map≤72 全用；回放仍 38。

## 5. 验证记录（本 agent）
- `javac_check.log`：JDK21，-source 8 -target 8，android-35 + R.jar + release classes，编译 4 文件 **EXIT=0**（仅既有 deprecation 提示）。
- `logic_check.txt`：预览步长/旋转目标覆盖、72 帧抽样模拟（首尾/唯一/数量）。
- 未 build/AVD（按任务约束）。
- 建议 lead AVD 验证：
  1. 安装后 Stream 高级选项：应看到 `高分辨率采集…已开启`、`稠密 TSDF 分辨率…160`；切 hi-res 关→重开保持；切 dense maxdim 128/192；`adb logcat -s XJ21` 看 `LIVE_RES chosen=… requested=… supported=…`（AVD 若仅 640×480，应 chosen=640x480 hi_res=1；说明 fallback）。
  2. live：`LIVE_FLAGS v29 live=1 weak_texture=1 flags=51 kfLimit=150 capture=…`；`PREVIEW_PUMP start source=… step=… display=…`；周期 `PREVIEW_PUMP … fps=`；若 AVD 仅 640×480 则 step=1（无高分辨率可验）；`capture=640x480`；真机应 1280×960 step2 display480×640。AVD toy scene tracked=0 → 关键帧 0/150 属预期，不能验 150。
  3. replay：`LIVE_FLAGS v29 live=0 weak_texture=0 flags=19 kfLimit=40 capture=752x480`；结束 `kfReq=38 kfLimit=40`；previewPump=0。
  4. dense 旧 map 38KF：`ONDEVICE start ... maxDim=160 dense_input_max_frames=72`；`DENSE_INPUT_FRAMES requested=38 used=38 source=all_input`；`native start ... maxDim=160`；`done ... maxDim=160 frames=38/38`；meta `tsdf_max_dim=160`、`dense_input_frames_requested=38 used=38 source=all_input`。
  5. >72KF 测试：把现有 map 的 `dense_keyframes.json` frames 复制到 100–150 项（可复用图片路径），在 App 选择该 map 生成稠密；应 `requested=150 used=72 source=72_subsample`、只拷 72 图、meta/run 带字段、原 map frames 仍 150；再回语义地图确认 semantic 候选/帧数仍基于全量（视图上限 64 于语义选择，但原 KF 未删）。
  6. dense maxdim 切换：128 重跑（对比耗时/顶点）、192 仅在足够内存机试；日志/meta 应跟 pref 一致。
  7. 观察 `PREVIEW_PUMP` 与 SLAM `frames/drops`：高分辨率帧率未测，可能 drops 更多。

## 6. 风险/未测
- 高分辨率 Camera2 支持不确定；`LIVE_RES` fallback 必须看日志。高分辨率 KLT/标定缩放/运行时内存未真机验证。
- 150 KF 下 `DenseKeyframeCapture` pending 10 是否足够、高分辨率 JPEG 90 尺寸/存储/IO 延迟未测；150 张可能存储 ~30–80MB，保留在 map/keyframes。
- 72 抽样可能把关键覆盖帧丢掉；未做运动/覆盖自适应抽样（仅均匀+首尾）。
- TSDF160 vs 128 顶点/耗时/内存未知；AVD 2GB 可能 OOM 或很慢；192 未测。
- AVD 虚拟相机 tracked=0；真实房间/天花板/GPU 等沿袭 v28 未测边界。
- `DenseMapActivity` 仍静态显示 MAX_DIM（160）而非 pref；task scope 外，建议 lead 同步。
- `buildStreamMap` 未把 `capture_size` 等写入 `dense_capture_meta`；只在 map stats。关键帧 JPEG `quality=90` 无字段记录（若需可在 `DenseKeyframeCapture` meta 加；未改 meta schema）。

## 7. 证据
- `docs/v29/stream/javac_check.log`、`logic_check.txt`、`verification.json`（本文件）。
- 修改文件：`xunjing/android/app/src/main/java/com/xunjing/slam/{StreamActivity,DenseKeyframeCapture,OnDeviceDenseJob,OnDeviceDenseActivity}.java`。

# v28.0.0 / code40 — 反馈修复：GPU 选项前置 / 实时预览 15fps / 关键帧覆盖 / 语义检测门控

**日期**：2026-12-30｜**基线**：v27.0.0/code39（`d122264`）｜**用户反馈**：仍希望用 GPU、**当前没选项**；显示图太卡、**关键帧难取**、建图空缺；**语义大量误检**；**封闭空间、天花板弱特征**观测不好。

**本轮做了什么**：①GPU 选项从 Core 工具里挪到**首屏步骤条下方独立卡**，改名 **GPU（NNAPI）**；语义页也直接加 `CPU / GPU（NNAPI）/ ORT CPU` chips（两处同步持久化）；②实时预览改成**与 SLAM 解耦的 15fps pump**（AVD 实测 ~13.1fps，SLAM worker 忙/丢帧时预览仍更新）；③live **自适应关键帧**（首帧立即采、0.22s/强制0.65s、上限72、状态显示 N/72）+ **弱纹理增强预设**（默认 ON，可关）+ 小空间/天花板拍摄引导；④home24 语义加 **YOLOv8n 24类检测框/类门控 + 更严格多视/对象阈值**；AVD EuRoC 同一地图旧 12 个假对象→**0 对象**（检测 0 命中，全部拒掉，宁缺勿滥）；真实家居召回未测；⑤修复了联调发现的 live 预览首帧 busy 死锁 bug。

## 1. 交付

| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v28-arm64-v8a.apk`（仅 arm64-v8a；**未真机运行**） | 222,532,511 | `cb37fa572089aa60a6ec424627a890dd89c3dec9ce1c91c957be0276612ef492` |
| `xunjing-v28-bench-x86_64.apk`（API35 AVD 实测） | 259,689,969 | `dda98fd1932c01cc0b6c8ed290f47e4444d61a15d2590cf6a0f2da21d6b8f340` |
| `xunjing-v28.0.0-arm64.zip`（arm64 APK + README + 报告 + 标定板 + ORT license） | 见 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |

版本 28.0.0/code40；dev-signed。**装 APK 后确认版本是 28.0.0(40)**：v26 没有 GPU 选项；v27 选项在 Core「工具」里叫 NNAPI（较靠下）；v28 在 Core 首屏 + 语义页都有 `GPU（NNAPI）`。

## 2. ① GPU 选项：现在在哪 & 为什么仍不能承诺手机 GPU

- **Core 首屏**（步骤条下方，独立卡「推理加速 · GPU / CPU（稠密深度 / 语义 2D）」）：
  - `● CPU` / `○ GPU（NNAPI）` / `○ ORT CPU`；当前选择加粗+说明；切换即持久化 `xunjing_v27/infer_backend`；`技术详情` 完整边界。
- **语义地图页**：`2 选择模型` 下方 `推理加速（GPU 可选）` 三 chip `CPU / GPU（NNAPI）/ ORT CPU`（与 Core 同一 pref；`onResume` 同步；下次生成生效；状态/技术详情显示请求 vs 实际）。
- 实际路径（v27 已接、v28 保留）：ORT Android 1.19.2 + `OrtSessionOptionsAppendExecutionProvider_Nnapi(so, 0)`；失败 `ORT CPU → OpenCV CPU` 自动回退；`actual` 写入日志/`dense_meta.json`/`semantic_map.json`/技术详情。
- **必须知道的边界**：`GPU（NNAPI）` 是“让 Android NNAPI 调度加速器”的尝试；**是否真用手机 GPU 由驱动/算子分区决定，真机未验证**；AVD 上 NNAPI 曾真实执行成功但**更慢**（v27：语义 15.3s vs CPU 6.3s；稠密 44.1s vs CPU 27.1s）——AVD 是软件 GPU，不代表手机；**不承诺 GPU 加速**。真机请用 `SEMANTIC_BACKEND`/`DENSE_BACKEND actual` 判断是否真的 `nnapi`；如果回退 `ort_cpu_fallback` 说明该机 NNAPI 不可用。
- 如果装 v28 仍看不到 GPU 选项：请确认包名/版本（BuildConfig 28.0.0/40）、是否滚到 Core 首屏步骤条下方；实在没有请发截图/日志（`CORE_OPEN version=...`）。

## 3. ② 实时预览提帧率（live）

- 旧：live 预览只在 `process()` due 帧（每 6 帧）生成 `grayBitmap`；SLAM 慢时预览卡顿。
- v28：Camera2 `onImageAvailable` 在 busy 判定前**先复制 Y 到独立预览 buffer**；UI Handler **每 66ms** 用复用 `Bitmap + int[]`（按 sensor orientation 旋转）画 `preview`；与 SLAM worker 完全解耦，worker 丢帧/慢时预览仍更新；`process()` 不再为 live 生成预览（replay 保留 due 帧预览）。
- **联调发现并修复的 bug**：首版 listener 在复制预览前残留一次 `busy.compareAndSet`，导致首帧后 worker 永不执行（`frames=0, seq=1, shown=1`）；删除该重复判定后正常。
- **AVD 实测**（AVD 虚拟相机，live）：`PREVIEW_PUMP start target_fps=15`；`shown=25 fps=12.5 → 60 fps=12.9 → … → 2416, fps=13.1`；同期 `frames=2483, drops=2064`（SLAM 每帧慢/丢帧，但预览仍 13.1fps 持续更新）；`PREVIEW_PUMP` 每 ~2s 日志；`summary previewPump=2416`。预览为**灰度**（与旧 live 一致）；彩色仍用于关键帧 JPEG。
- 边界：15fps 是目标；AVD 13.1fps 是 x86 模拟器数字，真机未测；`uiautomator` 在 13fps 持续刷新时可能报 `could not get idle state`（自动化问题，不是 App 崩溃）；真机如 UI 仍卡可降 pump 频率/转为后台生成（未做）。

## 4. ③ 关键帧采集 + 弱纹理 + 封闭空间/天花板

### live 自适应关键帧（replay 不变）
- replay：仍只前向 `frames<=120 && (frames-1)%3==0` → **38 张**，`KF上限40`；AVD 回归 `kfReq=38 kfLimit=40 flags=19`、`ONLINE_LOOP applied 4 loops`、`previewPump=0`（pump 不参与 replay）。
- live：仅 `poseValid && TRACKING` 帧：
  - **首帧 tracked 立即抓**（不再等 `frames%6` 对齐）；
  - `tracked-lastKfTracked >= 2 && (time-lastKfTime >= 0.22s || frames%stride==0)` → 抓；
  - `time-lastKfTime >= 0.65s && tracked>lastKfTracked` → **强制抓**（跟踪断续/丢帧后补采）；
  - 上限 **72**（`LIVE_KF_MAX=72`）；到上限停采并打 `KF_LIMIT`；状态行 live `正在实时采集… 已采集 N 帧 · 关键帧 K/72`；replay `… · 关键帧 K/40`。
  - 不抓未跟踪帧（不伪造位姿）；因此长时间 LOST 仍没有 KF（物理边界）。
- **AVD live 实测限制**：AVD 虚拟相机是玩具房子、无可用纹理，`frames=2483, tracked=0, kfReq=0` → **自适应关键帧在 AVD 未实际触发**（无 tracked 帧）；代码/语法检查通过，replay 规则回归通过；**真机弱纹理房间的 KF 数量/覆盖需真机验证**。
- **弱纹理增强（live 默认 ON，可关）**：Stream `高级选项` → `弱纹理增强（更多特征/低阈值，推荐）：已开启/已关闭`（pref `xunjing_v28/weak_texture_boost`）；live `flags = 19 | 32 = 51`，replay 仍 19。强化参数：target 420、quality 0.006、minDistance 6、KLT 31/L4、FB 8、new 160、PnP inliers 8/iters 200、minTracked 10、init 24/16、init disparity 6/angle1.5、tri angle1.8、maxLost 8。更多特征/更宽容跟踪，代价是每帧 CPU 更高；太卡可在高级选项关（回旧 preset）。
- **小空间/天花板引导**（Stream 开始前可见 amber 行）：`小空间/弱纹理：慢速平移+旋转，四周拍完再缓慢仰拍天花板；让门/家具/灯具/墙角入镜，避免贴白墙。`
- **诚实边界**：纯白墙/天花板缺少可跟踪纹理，单目 KLT 仍可能跟丢/三角化不足→空洞；IMU 只用于 stream_vio 融合预览/栅格，**未写保存轨迹/关键帧、没有 IMU-only 关键帧 fallback**；当前用更多 KF（≤72）+弱纹理增强缓解，**不保证封顶/水密/无空洞**；Dense 还受 MiDaS 深度域、TSDF maxDim128、截断/MV/平面/浮片裁剪影响；真实封闭房间/天花板未测。

## 5. ④ 语义误检优化（home24；warehouse7 不动）

- 原因：home24 2D mIoU 仅 0.1623（实验/中低）；旧 minVotes2/minConf0.35/minShare0.55、对象最小 8 点，域外/弱光下出现大量假对象（v27 AVD EuRoC：12 对象，bed 14,094 点）。
- v28：
  1. **YOLOv8n 24 类检测门控**（复用 `home_indoor_det/yolov8n_zeroshot24_480.onnx` 12.7MB，COCO 24 类，id 与 home24 seg 完全同序）：每 KF 分割后检测（CPU）；仅保留 **该帧有同类检测（score≥0.30）且像素在同类检测框（源图→320×240，外扩 4px + 4% 框）内** 的 seg 像素；其余不计票（新 unknown `rejected_by_detection`）。检测不到就不标（宁缺勿滥，可能漏检）。预检/逐帧失败→回退 ungated 并记录（不阻断）。
  2. **更严格多视/对象**：home24 `minVotes=3, minConf=0.40, minShare=0.60, minObjectPoints=60, object mean support≥2`；warehouse7 保持原（2/0.35/0.55/8，无门控）。
  3. 记录 `detection_gate{applicable,enabled,model,min_score:0.30,expand_px:4,expand_frac:0.04,frames,raw_detections_total,detections_total,frames_with_zero_det,frame_failures,pixels_rejected,classes_seen,det_ms,fallback,reason,note}`、`params` 实际值、`object_filtering`、`unknown_reasons.rejected_by_detection`、`not_claimed` 增加检测门控局限；日志 `SEMANTIC_GATE`；技术详情显示门控统计与严格阈值。
- **AVD 实测**（同一地图 `map_20261230_042854`，home24，38 views，16,980 候选，ORT CPU）：
  - v27 旧：**12 对象**、known 15,628 / unknown 1,352（bed 14,094、书 1,196、椅子 246、烤箱 92…）——EuRoC 域外大量误检。
  - v28：**0 对象**、known **0** / unknown **16,980**、8,425ms；`SEMANTIC_GATE applicable=true enabled=true frames=38 detections=0 raw_detections=0 zero_det_frames=38 pixels_rejected=301699 det_ms=4757.4 fallback=false unknown_rejected_by_detection=16262 strict=minVotes3/minConf0.40/minShare0.60/minObj60/support2`。
  - 解释：EuRoC 走廊里 **YOLOv8n 没检出任何 24 类家居物体** → 门控把 seg 像素全拒（301,699 个 2D 像素票），所以 0 对象；这是“宁缺勿滥”的预期：**12 个假对象→0**；**不是**真实家居精度/召回证明；真实房间里有椅子/桌子/床/书等被 YOLO 检出时才会保留相应 3D 点；小/遮挡/低分物体可能漏检。
  - 检测 CPU 额外 `det_ms=4.76s`（38 帧≈125ms/帧），总时长 3.1→8.4s（ORT CPU；CPU 后端会更久）；`detections=0` 时门控把全部票拒掉。
  - 语义页 GPU chips 实测：`推理加速（GPU 可选）` CPU/GPU（NNAPI）/ORT CPU；选 ORT CPU 后状态「推理 ORT CPU」；与 Core 同步（pref）。
- **取舍/调参**：当前默认严格（宁缺勿滥）。若真机常见物体被漏检，可后续调低 `GATE_MIN_SCORE`（0.30→0.20）/取消框内限制（只类门控）/加“宽松模式”开关；本轮未做开关。warehouse7 在 v28 **未重跑**（v25 证据：43 对象/96.92%）；其门控 `applicable=false`，阈值/逻辑保持。
- **诚实边界**：YOLOv8n 也是 COCO 24 类、非家庭专属、可能误检/漏检；AGPL-3.0 资产；门控不是实例分割；3D 无 GT；home24 mIoU .1623；**真实家居精度/召回未测**；0 对象 ≠ 精度提升证明，只是 EuRoC 上误检被消除 + 机制生效。

## 6. AVD 实测摘要（API35 x86，v28 code40）
- Core：首屏 GPU 卡可见 `● CPU / ○ GPU（NNAPI）/ ○ ORT CPU`（`01-core-gpu-card.png`）。
- 语义页：GPU chips 可见，选 ORT CPU；门控 run → 0 对象/0 known/16980 unknown/8.425s；`03-semantic-gated-result.png` + `03-semantic-gated-logcat.txt`。
- live 预览（修复 busy 后）：`PREVIEW_PUMP shown=2416 fps=13.1`，`frames=2483, drops=2064, tracked=0, kfReq=0`（AVD 虚拟场景不跟踪）；`LIVE_FLAGS live=1 weak_texture=1 flags=51 kfLimit=72`；`07-live-running-v28-fixed.png`。
- replay 回归：`kfReq=38 kfLimit=40 flags=19 previewPump=0`；`ONLINE_LOOP_APPLIED 4 loops`；状态/高级选项弱纹理 toggle 正常；`09-replay-done-v28.png`/`10-replay-advanced-v28.png`。
- AVD 当前 buffer 无 FATAL/OOM（check）。
- 测试后 AVD 测试数据（语义层 0 对象写回 map_042854）仅设备数据，不影响 APK。

## 7. 未测/风险（重点）
1. **真机 GPU**：v28 只是把选项做醒目/更明确叫 GPU；**真机是否真的走 GPU/NNAPI、加速比、温升**未测；AVD NNAPI 慢（v27 证据）。不要因选项叫 GPU 就认为已用 GPU；看 actual。
2. **live 关键帧/弱纹理 enh 未真机验证**：AVD 虚拟相机 tracked=0 → adaptive KF 未触发；弱纹理预设/72上限/覆盖改善是代码+静态/回放回归，不是真实房间实测。请真机在封闭空间测试并反馈 `kfReq/关键帧 K/72`、`tracked`、`DENSE_KF source=live`、最终稠密空洞情况。
3. **天花板/封闭**：纯白无纹理仍是单目难区；无 IMU-only fallback；更多 KF/特征只是缓解；不保证封顶/无空洞。
4. **语义真实家居召回/精度**：门控在 EuRoC 上 0 对象（误检消除）不等于真实家居好用；可能漏检严重；YOLO 24 类 COCO 域；真实家庭未测；如真机 0 对象/漏检需再调门控/模型。
5. **回退分支**（检测预检/逐帧失败；NNAPI/ORT 失败）未在 AVD 触发；DA ORT 未测；v28 未重跑 warehouse7（v25/v27 evidence）、route.blocked、近点拒绝 dialog。
6. arm64/MI8SE/API29 未运行；APK 222.5MB(arm64)/259.7MB(x86) 含 ORT；AVD 数字非真机。
7. 旧有限边界沿袭：home24 mIoU .1623、warehouse7 合成域、3D 无 GT、回环非实时引擎内、ikd 非完整规划、tbc 未估/非米制等。

## 8. 证据文件
- `build-logs/v28/device-run/`：`01-core-gpu-card.png`、`02-semantic-open-v28.png`、`03-semantic-gated-result.png`、`03-semantic-gated-logcat.txt`、`04-stream-start-v28.png`、`07-live-running-v28-fixed.png`、`07-live-running-fixed-logcat.txt`、`09-replay-done-v28.png`、`10-replay-advanced-v28.png`、`09-replay-done-logcat.txt`。
- `docs/v28/{stream,semantic}`；`docs/011-v28-feedback-fixes.md`；`docs/010-v27-GPU-NNAPI.md`。
- 关键日志：`SEMANTIC_GATE ... detections=0 ...`、`SEMANTIC_MAP_OK ... known=0 unknown=16980 objects=0 ms=8425 backend=ort_cpu/ort_cpu`；`PREVIEW_PUMP shown=2416 fps=13.1`；`STREAM STOP frames=2483 tracked=0 ... kfLimit=72 weakTexture=on liveFlags=51 previewPump=2416`；`STREAM RETURN ... kfReq=38 kfLimit=40 ...`；`ONLINE_LOOP_APPLIED loops=4`。

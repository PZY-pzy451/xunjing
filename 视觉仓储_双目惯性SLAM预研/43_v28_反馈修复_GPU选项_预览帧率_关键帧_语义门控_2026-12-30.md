# v28 真机反馈修复：GPU 选项 / 预览提帧 / 关键帧与弱纹理 / 语义误检门控

**日期**：2026-12-30｜**版本**：v28.0.0 / code40｜**基线**：v27.0.0/code39（`d122264`）
**用户反馈**：还是想用 GPU、**当前没选项**；显示图太卡、关键帧难取；**语义大量误检**；**封闭空间、天花板弱特征观测不好**。

**结论**：①Core **首屏**新增「推理加速 · GPU / CPU」卡（`CPU / GPU（NNAPI）/ ORT CPU`），**语义页**也直接加 GPU 选项；②live 预览改为与 SLAM 解耦的 pump：AVD 实测 **13.1fps**（shown=2416；同期 SLAM frames=2483/drops=2064），修复了联调发现的 busy 死锁 bug；③live 自适应关键帧（首帧立即采、0.22s/强制0.65s、上限72、状态 N/72）+ 弱纹理增强预设（默认 ON，flags=51）+ 小空间/天花板拍摄提示；AVD 虚拟相机 tracked=0，**live KF/弱纹理效果未在 AVD 触发，需真机验证**；replay 回归 38KF/40、4 loops、flags19、previewPump=0 正常；④home24 语义加 **YOLOv8n 24类检测框/类门控 + 严格多视/对象阈值**：同一 AVD EuRoC 地图 v27 旧 **12 个假对象/known15628** → v28 **0 对象/known0/unknown16980**（38帧检测 0 命中→301,699 像素票被拒，det_ms 4.76s），误检消除但**可能漏检；真实家居召回/精度未测**。真机 GPU 是否用 GPU/加速比仍未验证。

## 1. 交付
- `xunjing-v28-arm64-v8a.apk` **222,532,511B** sha `cb37fa572089aa60a6ec424627a890dd89c3dec9ce1c91c957be0276612ef492`（仅 arm64；未真机）
- `xunjing-v28-bench-x86_64.apk` **259,689,969B** sha `dda98fd1932c01cc0b6c8ed290f47e4444d61a15d2590cf6a0f2da21d6b8f340`（API35 AVD）
- `xunjing-v28.0.0-arm64.zip`、README_V28_FEEDBACK.md、REPORT_V28.md、verification.json、SHA256SUMS、preview、charuco、optional_da_v2、ORT license
- 版本 28.0.0/code40；APK 时长与 v27 基本相同（+~10–20B 代码；仍含 ORT 17.6/20.3MB）。
- 设计：`docs/011-v28-feedback-fixes.md`；证据 `build-logs/v28/device-run/`、`docs/v28/{stream,semantic}`。

## 2. GPU 选项（用户“没选项”）
- **重要**：选项 v27 已有但在 Core「工具」卡较下面、叫 NNAPI；用户很可能装的是 v26 或没往下看到。
- v28：Core **首屏步骤条下方独立卡**「推理加速 · GPU / CPU（稠密深度 / 语义 2D）」→ `● CPU` / `○ GPU（NNAPI）` / `○ ORT CPU`；语义地图页控件区 `推理加速（GPU 可选）` 三 chip（同 pref `xunjing_v27/infer_backend`，onResume 同步，下次生成生效）；状态行/技术详情仍显示请求 vs 实际。
- 文案：`NNAPI` → **`GPU（NNAPI）`**；note 明确“经 Android NNAPI 尝试手机 GPU/NPU；失败自动回退 ORT CPU→OpenCV CPU；真机是否走 GPU 未验证；AVD 不能代表手机”。
- **真机 GPU 仍未被证明**：v27 AVD 上 NNAPI EP 真的执行了但更慢（语义 15.3s vs CPU 6.3s；稠密 44.1s vs CPU 27.1s）；AVD 无手机 GPU。`actual=nnapi` 只说明 NNAPI EP 会话/推理成功；真机看 actual 是否 nnapi 以及耗时，不能只看按钮。**不承诺 GPU 加速**。
- AVD v28 截图 `01-core-gpu-card.png`（首屏三 chip）、`02-semantic-open-v28.png`（语义页 GPU chips）。若装 v28 仍看不到，请确认 `28.0.0(40)` 并发 Core 首屏截图/`CORE_OPEN version`。

## 3. 实时预览帧率（live）
- 旧：live 预览只在 `process()` due 帧（6帧）生成，SLAM 慢时卡。
- v28：Camera2 listener **先**复制 Y 到独立 buffer（busy 之前）；UI Handler 每 66ms 用复用 Bitmap/int[] 按 orientation 画 `preview`；与 SLAM 解耦；`process()` 不再生成 live preview（replay 原逻辑不变）。
- **联调 bug**：首版 listener 在预览前重复 `busy.compareAndSet` → 第一帧后 `frames=0/seq=1/shown=1/drops` 只涨；删除重复判定后正常（已修在最终 v28）。
- **AVD 实测**：`PREVIEW_PUMP shown=25 fps=12.5 → 60 12.9 → … → 2416 fps=13.1`；`frames=2483, tracked=0, drops=2064, kfReq=0`（AVD 虚拟场景无纹理不跟踪）；`PREVIEW_PUMP` 2s 日志；`summary previewPump=2416`。说明预览与 SLAM 解耦有效（SLAM 丢 2064 帧，预览仍 13fps 更新）。
- 边界：目标是 15fps；AVD 13.1fps ≠ 真机；预览是灰度；live 旋转方向 AVD 显示正确（toy house 竖屏）；**真机帧率未测**；如仍卡可降 pump 频率/更多优化（未做）。`uiautomator` 在持续 invalidate 时可能 `could not get idle state`（自动化，不是崩溃）。

## 4. 关键帧采集 + 弱纹理 + 封闭/天花板
- live 自适应（replay 固定 38KF/上限40）：
  - first tracked 立刻采；`tracked-lastKfTracked>=2 && (time-lastKfTime>=0.22 || frames%stride==0)`；`time-lastKfTime>=0.65 && tracked>lastKfTracked` 强制；上限 `LIVE_KF_MAX=72`；只抓 tracked+poseValid；状态 `关键帧 K/72`；到 72 打 `KF_LIMIT`；stats/summary 带 `kfLimit/kf_policy/weak_texture_boost/live_preview_pump`。
  - **AVD live 实测 tracked=0/kfReq=0**（虚拟场景无纹理）→ live 自适应关键帧/弱纹理预设**没有被实际触发**；代码+javac/NDK 语法检查通过；replay 回归通过。**真机房间覆盖效果未验证**。
- 弱纹理增强：Stream 高级选项 `弱纹理增强（更多特征/低阈值，推荐）` 默认 ON；pref `xunjing_v28/weak_texture_boost`；live `flags=51`（19|32）；参数 target420/quality.006/minDist6/klt31/L4/fb8/new160/pnp inliers8/iters200/minTracked10/init24/16/disparity6/angle1.5/tri1.8/maxLost8；replay flags19。更吃 CPU，可关。
- 引导：开始前 amber 一行 `小空间/弱纹理：慢速平移+旋转，四周拍完再缓慢仰拍天花板；让门/家具/灯具/墙角入镜，避免贴白墙。`
- **边界**：纯白墙/天花板仍难；IMU 仅融合预览/栅格，不写保存轨迹、无 IMU-only 关键帧 fallback；更多 KF（≤72）+更多特征只是缓解；**不保证封顶/水密/无空洞**；Dense 还受 MiDaS 域/TSDF maxDim128/截断/MV/平面/裁剪影响；真实封闭房间未测。

## 5. 语义误检门控（home24；warehouse7 不动）
- 机制：YOLOv8n 24类（COCO allowlist，12.7MB，AGPL-3.0，已有；id 与 home24 同类序）；每 KF 检测（CPU）；仅保留「该帧有同类检测 score≥0.30 且像素在同类检测框（源图→320x240，外扩 4px+4%）内」的 seg 像素；其余不计票（unknown `rejected_by_detection`）；检测失败/缺模型→回退 ungated 并记；预检失败整轮禁用 gate。
- 严格阈值：home24 minVotes3/minConf0.40/minShare0.60（旧 2/0.35/0.55）；minObjectPoints 60（旧8）；对象 mean support≥2；warehouse 保持旧（2/0.35/0.55/8，gate applicable=false）。
- 记录：`detection_gate{applicable,enabled,model,min_score,expand_px,expand_frac,frames,raw_detections_total,detections_total,frames_with_zero_det,frame_failures,pixels_rejected,classes_seen,det_ms,fallback,reason,note}`、`params` 实际、`object_filtering`、`unknown_reasons.rejected_by_detection`、`not_claimed`/说明与限制（可能漏检、COCO 域、AGPL、非实例分割/安全）；日志 `SEMANTIC_GATE`；技术详情显示门控统计/严格参数。
- **AVD A/B（map_20261230_042854，home24，38 views，16980 候选，ORT CPU）**：
  - v27 旧：**12 对象**、known15628/unknown1352（bed 14094、book1196、chair246、oven92…）。
  - v28：`SEMANTIC_GATE ... frames=38 detections=0 raw_detections=0 zero_det_frames=38 pixels_rejected=301699 det_ms=4757.4 fallback=false unknown_rejected_by_detection=16262 strict=minVotes3/minConf0.40/minShare0.60/minObj60/support2`；`SEMANTIC_MAP_OK ... known=0 unknown=16980 objects=0 ms=8425 backend=ort_cpu/ort_cpu`；UI `0 个物体 / 0 / 16,980 个 3D 点已标注（0.0%）· 8.41 秒`（`03-semantic-gated-result.png`）。
  - 解释：EuRoC 走廊无 24 类家居对象，YOLO 0 命中→门控拒掉全部 seg 票→0 对象；这是**宁缺勿滥**：旧 12 假对象→0；不是真实家居精度/召回证明；真实房间里有 chair/table/bed/book 等被 YOLO 检出时才保留；小/遮挡/低分可能漏检。
  - 代价：det_ms≈4.76s（38帧≈125ms/帧），总时长 ORT CPU 3.1→8.4s（CPU 后端更久）。
  - 语义页 GPU chips 实测选中 ORT CPU 并写出 actual；与 Core 同 pref；`02-semantic-open-v28.png`/`03-semantic-gated-result.png`。
- **取舍**：默认严格；若真机常见物体漏检，可后续调低 GATE_MIN_SCORE（0.30→0.20）/仅类门控/加“宽松模式”开关；本轮未加开关。warehouse7 在 v28 **未重跑**（v25：43对象/96.92%；gate applicable=false；旧逻辑保留）。检测 **0 命中不触发回退**（按设计）。
- **边界**：YOLOv8n 也是 COCO 24 类非家庭专属、可能误/漏检；AGPL-3.0；非实例分割；3D 无 GT；home24 mIoU .1623；真实家居未测；0 对象只是 EuRoC 误检被消除+机制生效，不是精度提升证明。

## 6. 未测/风险
1. **真机 GPU**：v28 只让选项更醒目/更明确 GPU 叫法；真机是否 NNAPI 走 GPU、加速比/温升未测；AVD NNAPI 慢（v27）。
2. **live 关键帧/弱纹理**：AVD virtual scene tracked=0→未触发；真机需测 `关键帧 K/72`、`DENSE_KF source=live`、`kfReq`、覆盖/空洞；72 上限/弱纹理参数是启发式；未做 IMU-only fallback；纯白天花板仍可能空洞。
3. **语义真实家居召回/精度**：0 对象=EuRoC 误检清除；真实家居可能漏检严重/可能 0；YOLO COCO 域；真实家庭未测；门控未做宽松开关。
4. **回退分支**：NAPI/ORT 回退、检测预检/逐帧失败回退未在 AVD 触发；DA ORT 未测；v28 未重跑 warehouse7、route.blocked、近点拒绝 dialog。
5. arm64/MI8SE/API29 未运行；AVD 数字非真机；**v28 修复的 busy bug 说明 live 必须真机认真回归**。
6. 旧限制：home24 mIoU .1623 实验/中低、warehouse7 合成域、3D 无 GT、回环非实时引擎内、ikd 非完整规划、tbc 未估/非米制。

## 7. 证据
`build-logs/v28/device-run/{01-core-gpu-card.png,02-semantic-open-v28.png,03-semantic-gated-result.png,03-semantic-gated-logcat.txt,04-stream-start-v28.png,07-live-running-v28-fixed.png,07-live-running-fixed-logcat.txt,09-replay-done-v28.png,10-replay-advanced-v28.png,09-replay-done-logcat.txt}`；`docs/v28/{stream,semantic}`；`docs/011-v28-feedback-fixes.md`。

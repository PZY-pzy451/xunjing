# 011 — v28 针对真机反馈的修复：GPU 选项可见 / 预览提帧 / 关键帧覆盖 / 语义误检

日期：2026-12-30｜基线：v27.0.0/code39（`d122264`）｜目标：v28.0.0/code40
用户反馈（原话要点）：
1. 还是希望使用 GPU，**当前还没选项**。
2. 显示图帧率太低、太卡；**关键帧不容易采集**，建图有很多空缺。
3. **语义分割存在大量误检**，需要优化。
4. 当前在**相对封闭空间**，建图还没封闭，**尤其是天花板弱特征无法很好观测**。

## 1. 逐条对应

### 1.1 GPU 选项可见 + 明确叫法
- v27 其实已有 `CPU / NNAPI / ORT CPU`，但放在 Core「工具」卡较下面、且只叫 NNAPI；用户没看到/没认出是 GPU。
- v28：
  - Core **首屏步骤条下方新增独立「推理加速 · GPU / CPU」卡**（不再埋在工具里）；三个 chip：**CPU（默认） / GPU（NNAPI） / ORT CPU**；当前值 `●` + 说明；切换即持久化 `xunjing_v27/infer_backend`。
  - `InferenceBackend` 文案：NNAPI → **GPU（NNAPI，实验）**；说明“经 Android NNAPI 尝试手机 GPU/NPU，需驱动支持；失败自动回退 ORT CPU→OpenCV CPU；实际后端看日志/技术详情；真机是否走 GPU 未验证；AVD 不能代表手机”。
  - `SemanticMapActivity` 控件区也直接放 `推理加速：CPU / GPU（NNAPI）/ ORT CPU` chips（与 Core 同步）；生成状态/技术详情仍显示请求 vs 实际。
  - 实际后端继续写入日志、`dense_meta.json`、`semantic_map.json`；`actual=nnapi` 不等同 GPU。
  - **重要**：v27/v28 的「GPU」路径是 **NNAPI EP**；是否真在手机 GPU 上执行由手机驱动/算子分区决定，真机未测；AVD 上 NNAPI 真的执行了但更慢（v27 证据）。
- 用户若仍看不到选项：确认安装的是 **v28 arm64 APK（code40）** 而不是旧 v26；v26 没有选择器；v27 起在 Core 工具内，v28 移到首屏。

### 1.2 实时预览帧率
- 现状：live 预览在 `process()` 内、仅 due 帧（每 6 帧）生成 `grayBitmap`，SLAM 每帧变慢时预览更慢、甚至卡住。
- v28：**预览与 SLAM 解耦**：
  - Camera2 `onImageAvailable` 拿到 Y 平面后，立即把当前 Y 复制到独立预览 buffer（不影响 SLAM worker 的 gray 拷贝）；UI Handler **每 ~66ms（15fps）** 用**复用 Bitmap/int[]** 把最新 Y 画到 `preview`。
  - 不再依赖 `process()` 的 due 帧；SLAM worker 在 live 下不再构建 previewBitmap；replay 保留原（回放非实时预览，可接受低帧率）。
  - 停止/暂停/销毁时停止 pump；预览仅灰度（与旧 live 预览一致；彩色是 dense 关键帧，不是预览）。
  - 日志 `PREVIEW_PUMP`（节流）可用于 AVD 验证实际刷新 fps。
- 边界：预览流畅 ≠ SLAM 跟踪更快；SLAM 本身仍逐帧 CPU 处理；开启「弱纹理增强」会增加每帧特征/跟踪计算，如手机过慢可在 Stream 高级选项关闭。

### 1.3 关键帧采集可靠性 + 建图空缺 + 封闭/天花板弱纹理
- 现状：live 只在 `frames % 6 == 0` 且恰好 tracked 的那一帧抓 KF；跟踪断续/弱纹理时大量漏采；无首帧立即抓；无上限/计数反馈。
- v28 **live 自适应关键帧**（replay 38KF 不变）：
  - **首帧 tracked 立刻抓**（初始化后马上有第一张 KF，不再等 6 帧对齐）。
  - 至少间隔 2 个 tracked 帧，且 `time-lastKfTime ≥ 0.22s`（或 frames%stride==0）→ 抓；
  - 若 `time-lastKfTime ≥ 0.65s` 且有新 tracked 帧 → **强制抓**（不再因为帧号不对齐而漏）；
  - 上限 `LIVE_KF_MAX=72`（Run 状态行/技术详情显示 `关键帧 N/72`；达到上限后不再抓，可重扫）。
  - 只抓 `poseValid && TRACKING` 的帧（不伪造位姿）；因此如果长时间 LOST 仍然没有 KF——这是单目弱纹理的物理边界。
- v28 **弱纹理 live 预设（默认 ON，可在 Stream 高级选项关）**：
  - flags 加 bit32（live）；`makeConfig` presetMode==0 时使用：更多特征/更低阈值/更大 KLT 窗口/更多金字塔层/更宽容 FB/更多新特征/更低 PnP 内点门槛/更易初始化（target 420, quality .006, minDist6, klt31/L4, fb8, new160, pnp inliers8, iters200, minTracked10, init 24/16, disparity6/angle1.5, tri angle1.8, maxLost8）。
  - 目的：封闭小空间/低纹理墙顶：KLT 能抓到更多微弱角点/纹理，初始化更容易、LOST 后容忍更久。
  - 代价：每帧特征/跟踪 CPU 增加；真机性能未测；如太慢可关（回到旧 live 预设）。
- **封闭空间/天花板拍摄引导**（App 内）：
  - Stream 开始前显示一行：`小空间/弱纹理：慢速平移+旋转，四周拍完再缓慢仰拍天花板；让门/家具/灯具/墙角入镜，避免贴白墙。`
  - `说明与限制` 诚实说明：纯白墙/天花板缺少可跟踪纹理，单目 KLT 难；IMU 只用于 stream_vio 融合预览/栅格，未写保存轨迹、未做 IMU-only 关键帧 fallback；当前用更多 KF + 弱纹理特征缓解，**不保证封顶/无空洞**；需要灯/吊顶结构/门框/家具等纹理入镜，慢速多角度补拍。
- **建图空缺**仍受：MiDaS 深度域/天花板远且无纹理、TSDF maxDim128/截断、MV/平面吸附/浮片裁剪；更多 KF/更好跟踪能缓解覆盖，但**不承诺封闭/水密/无空洞**；真实封闭空间未测（当前无真机/真实房间数据）。

### 1.4 语义误检优化（home24）
- 原因：home24 DeepLab 2D mIoU 仅 0.1623（实验/中低），域外/封闭房间会大量错分（v26/v27 AVD EuRoC 上 bed 占 74%、12 个假对象）；多视投票 minVotes2/minConf0.35/minShare0.55 宽松；对象最小 8 点，易出小假对象。
- v28 **保守语义模式（home24）**：
  1. **YOLOv8n 24 类检测框/类门控**（复用现有 `home_indoor_det/yolov8n_zeroshot24_480.onnx`，12.7MB，COCO 24 类，id 与 home24 同类序）：每 KF 分割后做检测；仅保留「该帧存在同类检测（score≥0.30）且像素位于同类检测框（按 grid 缩放、外扩少量像素）」的 seg 像素；其余不计票（unknown `rejected_by_detection`）。检测不到就不标（宁缺勿滥，可能漏检）。检测模型缺失/失败→回退 ungated 并记录，不阻断。
  2. **更严格多视/对象**：home24 minVotes 3 → minConf 0.40 → minShare 0.60；对象最小点数 60；对象 mean support≥2；过滤小假对象。
  3. 记录 `detection_gate{...}`（min_score/expand/frames/detections/zero_det_frames/pixels_rejected/classes_seen/det_ms/fallback）、更新 unknown_reasons/params/not_claimed；技术详情显示门控统计；说明与限制说明「检测门控是减少误检的启发式，可能漏检；YOLO 24类 COCO 域；不是实例分割/安全」。
- **期望/验证**：同一 AVD map_20261230_042854 home24，v27 旧：12 对象 / known15628 / unknown1352（含 bed 14,094 假点）；v28 期望 bed/大量假对象显著减少（可能 0–2 个）；观测 gate 统计与语义耗时（多了 YOLO 检测，时间会增）。真实家居召回/精度未测；domain 外 EuRoC 上“变干净”不等于家庭精度；但说明误检抑制生效。
- warehouse7（Isaac 合成域）不套 YOLO（标签不同）；保持原逻辑/阈值（或仅沿用原参数）。

## 2. 验证计划（API35 AVD；真机仍未测）
- 构建 v28.0.0/code40 x86 bench + arm64；装 AVD。
- Core：首屏 GPU 卡、`GPU（NNAPI）` 文案、切换持久化；截图。
- 语义：map_20261230_042854 home24（选 ORT CPU 或 GPU）→ 记录 before/after 对象数、known、det_ms、总 ms、gate 统计；页面 GPU chips；技术详情。
- Stream live camera：验证 `PREVIEW_PUMP` fps（独立预览）、关键帧 N/上限、弱纹理 flags=51 日志；AVD 虚拟场景可能不跟踪，仍需如实记录；replay 回归 38KF→在线回环→保存→稠密。
- 真机/真实封闭空间/天花板未测；GPU 真机是否用 GPU 未测；语义真实家居召回未测。

## 3. 边界（不夸大）
- GPU：v28 只是让选项更醒目/更明确叫 GPU；**真机是否真正使用 GPU 仍由 NNAPI 驱动决定，未实测**；AVD NNAPI 慢（v27 证据）；不能承诺加速。
- 预览：15fps 是 UI 刷新目标（AVD/真机实际取決于相机帧率、主线程、设备）；SLAM 仍 CPU；弱纹理增强可能增加 CPU；没有 GPU 加速 SLAM。
- 关键帧：上限 72，只抓 tracked 帧；长时间 LOST 仍无 KF；没有 IMU-only fallback；天花板纯白/无纹理仍可能空洞。
- 语义：检测门控用 COCO 24 类 YOLO（非家庭专属）；会漏检；3D 无 GT；home24 mIoU .1623；不宣称产品级/导航安全。
- arm64/MI8SE、API29、真实房间、真实 GPU 绑定均未测；所有改进以 AVD+代码/日志为证据。

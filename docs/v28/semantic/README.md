# v28-B：语义误检优化（YOLOv8n 检测门控 + 严格多视/对象过滤）+ 语义页 GPU 选项

**日期**：2026-12-30｜**范围**：`SemanticMapEngine.java`、`SemanticMapActivity.java`、`docs/v28/semantic/**`（未改 Core/InferenceBackend/HomeDetector/Stream/Dense/CMake/其他 agent 文件；未 build/AVD，由 lead 统一）。**javac 检查：EXIT=0**（`javac_check.log`）。

## 1. 解决什么（针对用户反馈）

1. 语义误检大量（v27 AVD `map_20261230_042854` home24：12 物体，bed 14,094 点等；大量背景/墙地被分到 bed/chair/book 等）。
2. 语义页当前看不到 GPU 选项（v27 只在 Core 工具里；用户在语义页仍找不到）。

## 2. 改动

### 2.1 home24 **YOLOv8n 24类检测框门控**（核心）
- 复用现有 `HomeDetector`（`assets/home_indoor_det/yolov8n_zeroshot24_480.onnx`，12.7MB，COCO 预训练 24 类 allowlist，AGPL-3.0；**24 类 id 0..23 与 home24 seg 0..23 完全同序**，已核对 labels）。检测跑在语义生成后台线程（CPU OpenCV DNN；`HomeDetector.nativeDetect(modelPath,rgb,iw,ih)`，返回源图像素框 + score + cls，native conf≥0.25 / NMS0.45）。
- **整轮预检**：生成前先对第一张关键帧跑一次检测（`HomeDetector.modelFile(ctx)` + `nativeDetect`）；若模型缺失/加载失败/返回非 ok → **整轮检测门控禁用并回退原 ungated 多视投票**（`enabled=false, fallback=true, reason=detector_unavailable: ...`），**不阻断语义生成**；预检成功的结果复用于第一帧，不重复检测。
- **逐帧门控**：每关键帧 2D 分割后调用检测（第一帧复用预检结果，其余帧新调用）。
  - 取 `score ≥ 0.30` 且 `cls∈0..23` 的检测；
  - 检测框从源图缩放到 320×240 seg 网格，外扩 **`4px + 4% × 框尺寸`**（每边；`GATE_EXPAND_PX=4`, `GATE_EXPAND_FRAC=0.04`）；
  - 分割像素 class c（0..23，conf≥minConf，通过可见性后）**只有落在同类 c 的检测框内才计票**；否则丢弃并记 `gateRejected[i]++`、`gatePixelsRejected++`；
  - 若某帧无任何合格检测 → 该帧所有非背景/低conf seg 票被拒（所有点只能 unknown）；"宁缺勿滥"，**可能漏检真实物体**；
  - 若某帧检测调用抛异常（预检后罕见）：该帧及后续帧改 ungated，`frame_failures++`, `fallback=true`, `reason=frame_detection_failed`（已门控过的帧仍按实测记录）。
- **unknown 新原因**：`rejected_by_detection`（code 6）。规则：`support==0 && gateRejected>0` → 6；`visCnt==0`→2；`projCnt==0`→1；`support==0 && gateRejected==0`→3；`support<minVotes`→4；否则 5。`unknown_reasons` 现含 7 项（含 `rejected_by_detection`）。
- **`semantic_map.json.detection_gate`**：
  `{applicable, enabled, model:"YOLOv8n 24类 · home_indoor_det/yolov8n_zeroshot24_480.onnx", min_score:0.30, expand_px:4, expand_frac:0.04, frames, raw_detections_total, detections_total, frames_with_zero_det, frame_failures, pixels_rejected, classes_seen[], classes_seen_names[], det_ms, fallback, reason, note}`
  - `frames`=成功门控的帧数；`detections_total`=score≥0.30 且 cls∈0..23 的检测数；`raw_detections_total`=原始返回数；`pixels_rejected`=被门控拒绝的可见 2D 像素票总数（跨帧）；`det_ms`=检测耗时合计（含预检，含 native 首次模型加载）；`classes_seen`=被接受过的类别 id/英文名；`fallback/reason` 如实；warehouse7：`applicable=false, enabled=false, fallback=false, reason="only_home24_gated"`, 0。
  - `params` 增：`strict_home24`, `strict_home24_profile`, `gate_min_score`, `gate_expand_px`, `gate_expand_frac`, `detection_gate_enabled`, `detection_gate_fallback`；`min_votes/min_conf_per_view/min_vote_share/min_object_points/min_object_mean_support` 写实际生效值。
  - `not_claimed` 增：检测门控可能漏检/YOLO COCO 家庭 24 类 AGPL-3.0/可能误检/非实例分割/非安全；严格阈值减少误检但增加漏检；检测不可用自动回退。
  - 日志：`SEMANTIC_GATE preflight ok ...` / `SEMANTIC_GATE map=... enabled=... frames=... detections=... zero_det_frames=... pixels_rejected=... det_ms=... fallback=... reason=... unknown_rejected_by_detection=... strict=...`；AppLog `SEMANTIC_GATE`。

### 2.2 更严格多视/对象过滤（仅 home24）
| 参数 | v27 home24 | v28 home24 | warehouse7 |
|---|---:|---:|---:|
| minVotes (支持帧) | 2 | **3** | 2（不变） |
| minConf / view | 0.35 | **0.40** | 0.35 |
| minShare (票一致度) | 0.55 | **0.60** | 0.55 |
| 对象最少点数 | 8 | **60** | 8 |
| 对象平均支持帧 | 无 | **≥2.0** | 无/不变 |
- 常量：`HOME_MIN_VOTES=3`, `HOME_MIN_CONF=0.40`, `HOME_MIN_SHARE=0.60`, `HOME_MIN_OBJECT_POINTS=60`, `HOME_MIN_OBJECT_MEAN_SUPPORT=2.0`；原 `DEFAULT_*` 仍作 warehouse 值；全部写入 `params` 实际值。
- 对象循环：`l.size()<minObjPoints` 拒；home24 且 `supportMean<2.0` 拒；计数写 `object_filtering{min_points,min_mean_support,rejected_small_components,rejected_low_support_components,note}`。
- 检测门控 fallback（不可用）时**严格阈值仍生效**（`gate minVotes3/minConf.40/minShare.60`）；仅关闭检测框门控。
- `VERSION="28.0.0"`；schema 仍 `xunjing.world.semantic_map.v1`，旧结果仍能加载（新字段缺失时技术详情显示旧值/0）。

### 2.3 语义页直接显示 GPU 选项
- `SemanticMapActivity` 控件区（2 选择模型 与 3 生成 之间）新增 `推理加速（GPU 可选）` 三 chip：
  - **`CPU`**（desc `semantic_infer_cpu`）
  - **`GPU（NNAPI）`**（desc `semantic_infer_nnapi`）
  - **`ORT CPU`**（desc `semantic_infer_ortcpu`）
  - 当前选中高亮（teal 背景/边/字）；点击 `InferenceBackend.set` 即持久化（与 Core「工具 → 推理加速」同一 `xunjing_v27/infer_backend` pref；`onResume`/`refreshUi` 同步；Core 改动后回本页也会同步）；`busy` 时禁用；toast `推理加速：… · 下次生成生效`；下一行 `当前：…。noteFor(…) 与 Core「工具 → 推理加速」同步；切换后下一次生成生效。`
  - `GPU（NNAPI）` 明确写“尝试手机 GPU/NPU；不可用/异常自动回退 CPU；不一定更快，实际看技术详情”；**实际后端仍由 `inference_backend`/技术详情/状态行显示**（v27 逻辑不变）。
- 说明与限制新增 v28 段：检测框门控（减少误检、可能漏检、YOLO COCO 域、非实例分割/安全）+ 严格阈值 + 回退；`技术详情` 新增：
  - unknown 原因行加 `检测门控拒绝`；
  - 参数行加 `minObjPoints`、`minObjMeanSupport`；
  - `检测门控：适用/启用/门控帧/检测（raw）/零检测帧/拒绝像素票/det ms/回退/reason/模型/score/外扩/检出类/note`；
  - `对象过滤：minPoints/minMeanSupport/小分量拒绝/低支持拒绝`。
- 保留 v26/v27 全部功能：地图/模型切换、生成/重新生成/删除、说明折叠、对象列表/点选、技术详情、World 层刷新、实际后端、旧结果兼容。

## 3. AVD 验收建议（lead）
1. 构建 v28 x86 bench；Core→地图结果→最新 map（或 map_20261230_042854）→WorldDetail→语义地图；确认控件区出现 `推理加速（GPU 可选）` 三 chip，默认 `CPU` 高亮；点 `GPU（NNAPI）` → 高亮/说明切换；返回 Core 看工具卡同步为 NNAPI；再回语义页仍 NNAPI（持久化）。`安装新 APK` 后若旧 APK 无此项，才会“没选项”。
2. 同一地图 `map_20261230_042854`、模型 `家居（实验）`、后端 CPU：点 `重新生成` → 期望（待实测）：`SEMANTIC_GATE map=... model=home24 applicable=true enabled=true frames≈38 detections=... zero_det_frames=... pixels_rejected=大量 det_ms=... fallback=false`；`SEMANTIC_MAP_OK ... known≈? unknown≈? objects≈? ...`；`semantic_map.json.detection_gate` & `unknown_reasons.rejected_by_detection`；对象数应从 v27 的 12 个大幅下降（bed/chair 等假物体显著减少；**可能降到 0–2 个**；以实际日志为准，不预造数字）。
3. 比较 v27 旧结果（已存 12/15628/1352）与 v28 新结果；同地图 CPU vs ORT CPU（预期 ORT CPU 仍更快；结果一致/近似）；NNAPI 可再测（可能慢/回退，actual 以日志/meta 为准）。
4. 展开 `说明与限制` 核对 v28 门控/漏检/COCO/非安全文案；展开 `技术详情` 核对 unknown `rejected_by_detection`、检测门控统计、对象过滤、params、actual backend。
5. 切换模型 `仓库（合成）` → 门控 `applicable=false`、阈值保持 2/0.35/0.55/8；点 `生成语义地图`（如 map_semfb1）→ 确认 warehouse7 不被门控误伤（期望仍约 43 objects/96.92% 与 v25 一致，实际以 AVD 为准）。
6. 回退测试（可选）：临时重命名 `files/home_indoor_det/yolov8n_zeroshot24_480.onnx` 或删 assets 无法在装后做；可在代码里不触发；若检测不可用，日志 `SEMANTIC_GATE fallback`、semantic_map `detection_gate.fallback=true, enabled=false`，语义仍生成（ungated + strict）。
7. 回归：空态/旧结果（无 detection_gate）/删除/对象点选/地图切换/说明折叠/World 层。

## 4. 未测/风险（务必如实转述）
- **本 agent 未 build/AVD**（javac EXIT=0 仅语法）；检测门控在 EuRoC 画面上的实际检测数/拒绝量/对象数由 lead AVD 实测；**可能 0 个物体**（EuRoC 不是 COCO 家庭域，YOLO 检出少/误检；无检测的类全部被拒→known/objects 大降甚至 0）。这是“宁缺勿滥”的预期代价，不是精度提升证明。
- **检测门控可能漏检**：真实家居里被 DeepLab 分对但 YOLO 没检出的物体（小/遮挡/低分）会全部 unknown；YOLO 是 COCO val2017 24 类 allowlist AGPL-3.0、非新采集家庭、可能误检；不是实例分割/安全。检测门控与严格阈值都未做真实家居精度/召回评估；**3D 语义仍无 GT**。
- **检测器加载/det_ms**：首次 `HomeDetector` 模型加载耗时（约 12.7MB；native `ms_total` 含 load）会增加首帧检测/生成总时长；`det_ms` 是 CPU 检测耗时，非 GPU；总耗时可能比 v27 慢（多检测）。
- **Fallback 路径**：预检失败→整轮 ungated；逐帧失败→部分帧/后续 ungated（记录 frame_failures/fallback/reason）；未在 AVD 实测回退分支（需故障注入）；检测器 `HomeDetector` 的 native 模型文件拷贝失败、decode 失败等异常均 catch，不阻断，但可能让 `enabled=false`。
- **严格阈值**：minVotes3/minConf.40/minShare.60/对象≥60点+支持≥2 会减少误检也**增加漏检**（小物体尤其 <60 点会被过滤）；warehouse7 不变；旧 v25/v27 语义结果未迁移（旧结果仍可看；重新生成才用新算法）。
- **GPU 选项**：语义页新 chip 读写同一 pref `xunjing_v27/infer_backend`；`GPU（NNAPI）` 只是选择 ORT NNAPI EP 尝试，是否用手机 GPU/NPU 由驱动决定；AVD 上 NNAPI 曾更慢；真机 GPU 加速比/温升未测（沿袭 v27 边界）。切换只影响下次生成；旧结果的技术详情仍显示旧 actual。
- 未改 warehouse7 阈值/门控（保持 v25/v27 行为）；未改 v27 ORT/NNAPI 后端代码；未改 HomeDetector/算法/文件格式之外的其他文件。

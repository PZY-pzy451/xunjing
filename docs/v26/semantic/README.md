# v26-C — SemanticMapActivity UI/UX 极简化（task-88）

日期：2026-12-30｜基线 v25.2.0/code37｜**只改 UI 层**：`SemanticMapActivity.java`（重写布局/文案/状态可见性）；`SemanticMapView.java` **未改**（渲染/点选保持原样）。算法、存储、Intent extras、WorldStore、事件日志格式与数据字段**未改**。

设计依据：[docs/007-v26-uiux.md](../../007-v26-uiux.md) §3.3。

## 1. 改前 → 改后

**改前（v25）**：顶部 `语义地图 · 3D 多视提升`；先是一大段 home24/warehouse 的 mIoU/指标/域告警全文（7–9 行）；地图/模型是两条很长的切换按钮；`生成语义地图` 和 `删除语义层` 并排；首屏随后是 8 行 coverage/unknown原因/params/time 文本；类别图例每类一行带英文；地图 370dp；对象列表；最后还有 4 条读法/边界。生成按钮被技术文字淹没。

**改后（v26）**：一屏一条主线 —— **1 选择地图 → 2 选择模型 → 3 生成**；生成后首屏是**大数字**（`43 个物体` + `43,258 / 44,631 个 3D 点已标注（96.9%） · 4.99 秒`）→ 紧凑类别 chips → 地图 + 三模式 → 物体列表；技术细节与全部诚实边界原样保留在两个折叠区。

## 2. 最终 UI 结构与精确文案

### 2.1 顶部
1. 第一行：`‹ 返回`（左） + `刷新`（右）
2. `第 3 步 · 查看结果`（`UiFlow.stepLabel(this, 2)`，teal 10.5sp）
3. 标题：`语义地图`（22sp）
4. 一句说明：`给 3D 地图上的点标上物体类别，可按物体查看`
5. 步骤条：`UiFlow.steps(this, 2)` → 自动显示 `✓ 1 标定` / `✓ 2 采集建图` / `3 查看结果`（当前高亮第 3 步）

### 2.2 短警告 + 折叠「说明与限制」
- amber 一行（9.6sp bold，amber soft 背景；**精确文本**）：
  `⚠ 实验模型 · 家居 mIoU 0.16（中低）｜仓库仅合成域｜3D 无 GT`
- 紧随 `UiFlow.collapsible(this, "说明与限制", limitsText, false)`，折叠标签 **`说明与限制`**（默认折叠；toggle 文本 `▸ 说明与限制` / `▾ 说明与限制`）。
- 展开内容（`limitsText`；每模型完整原文都在，不删/不弱化）：
  - `当前选择：家居（实验）` 或 `当前选择：仓库（合成）`
  - `⚠ 实验 · 中低 mIoU 0.1623 · 仅 2D COCO 家庭图`
  - `home24：host 2D test mIoU_target24 0.1623 / all25 0.1835 / pixel acc 0.6871（真实 COCO val2017 家庭 24 类子集，实验/中低精度）。不是高精度，3D 语义层无 GT 评估；仓库/户外/其他域不适用。`
  - `模型：<home 模型全名> · 24 类 + background(24)`
  - `⚠ 仅 Isaac 合成域 · 真实仓库/家庭未验证`
  - `warehouse7：host held-out Isaac 合成仓库 mIoU 0.9372 / pixel acc 97.86% —— 仅合成域；不是真实域精度，3D 语义层无 GT 评估。`
  - `模型：<warehouse 模型全名> · 7 类（floor/wall/ceiling/shelf/pallet/carton/other）`
  - `读法 / 边界：` 4 条原文（3D语义层/非2D截图/旧 semantics 保留；2D 关键帧/投影+z-buffer/多视票/unknown/background 不是空不可通行；home24 实验 mIoU0.1623；warehouse7 仅合成域；无3D GT；不是导航/安全/障碍判定依据；不是实时语义 SLAM；不是完整实例标注）。

### 2.3 流程卡片（`1 选择地图` / `2 选择模型` / `3 生成`）
- `1 选择地图`（10.5sp teal bold）：
  - 左按钮：`地图：12-30 03:59 回放 · 235帧`（可读摘要：本地 `MM-dd HH:mm` + 类型 + 轨迹帧数；`回放`/`相机`/`仓库（合成）`/短名；长文本单行省略）
  - 右按钮：`切换 1/21 ›`（`切换 i/N ›`）
  - 左按钮或右按钮都执行原循环逻辑：`selectMap((mapIdx + 1) % maps.size(), true)`；busy/空地图时 disabled。
- `2 选择模型`：两个并排 chip（等宽）：
  - **`家居（实验）`**（`semantic_model_home`）
  - **`仓库（合成）`**（`semantic_model_warehouse`）
  - 点击设置 `modelKey`（`SemanticMapEngine.MODEL_HOME` / `MODEL_WAREHOUSE`）；选中项 teal soft 背景 + teal 边框/字，未选中 chip 灰；busy 时 disabled。
  - **自动推荐逻辑保留**：`selectMap` 内对 `id+name` 的 `isaac|warehouse|semfb|仓库` → warehouse，否则 home（与 v25 完全一致）。
- `3 生成`（label 与主按钮；结果加载后此 label 与主按钮隐藏，动作降级到结果卡的「重新生成」）：
  - 主按钮：**`生成语义地图`**（`MonoUi.pill primary`，全宽）
  - 生成中：`生成中… 0%` … `生成中… 100%`（`onProgress` 用 done/total 计算百分比，同时 `statusText` 保留 stage + `(done/total)`）
  - 按钮下方状态行：`就绪` / `已加载语义层 · 可查看物体` / `准备…` / 进度 stage / `完成 · 已写入 semantic_map.json + semantic_vertices.bin` / `失败：<err>`。
  - 失败时另有一行红色：`上次生成失败：<err>`（错误详情仍在 AlertDialog 与日志中）。
- **空态**（无 semantic_map 且非 busy）：小卡：
  - `还没有语义地图`
  - **`选地图 → 选模型 → 生成`**
  - `生成后先看物体数量和类别，再点地图/列表看物体。`
- 有结果时：主按钮 `生成语义地图` 隐藏；结果卡顶部次级动作：**`重新生成`**、**`删除语义层`**（danger small，红色）；删除仍弹原确认对话框、调 `WorldStore.deleteSemanticMap`，成功后清空并回空态。
- 若已有结果时切换模型 chip：结果仍在，`重新生成` 会按当前所选模型生成（保留原行为）。

### 2.4 结果卡（生成后首屏）
自上而下：
1. **大数字**：`43 个物体`（27sp title；`semantic_summary_objects`）——对象数取 `objectsArr.length()`。
2. **覆盖摘要**：`43,258 / 44,631 个 3D 点已标注（96.9%） · 4.99 秒`
   - known/candidates 千分位；`known_pct`（无则 known/candidates 计算）`%.1f%%`；耗时 `duration_ms` 四舍五入到 0.01s（4985ms → 4.99 秒）；0 耗时不显示秒。
3. 次级动作行：`重新生成` | `删除语义层`（各约 0.85/1.15 权重）。
4. `类别`（图例标题）+ **紧凑 chips**：每行 2 个，`● 货架 14,209 · 5物`（点色=类别色；无对象数则 `● 地面 9,465`；零计数类不显示）；每个 chip 的 contentDescription 含 en/点/pct/obj_count。完整每类点/占比/对象数在「技术详情」。
5. 模式行：**`● 语义点`** / **`对象框`** / **`原图`**（选中项前有 `● `；`原图` = 原几何模式 `MODE_GEOMETRY`；点击仅切模式，不动数据/点选）。
6. `SemanticMapView`（360dp 高；未改渲染/点击）。
7. 点选提示行：`点物体或语义点查看类别/置信度/支持帧。`；点选后 `infoText` 仍显示 v25 的完整点/对象证据（class/置信/支持/坐标/bbox/source frames/非人工标注/无3D GT）。
8. 小字：`技术参数、unknown 原因与模型全名见「技术详情」；对象是聚类，无 3D GT，非导航依据。`
9. `物体列表 · 43 个（按点数排序）`（截断时 `（已截断）`）+ 原可点行（`#1 货架 / shelf · 6,xxx 点 · conf 0.92 · 支持 5.2`）；最多 40 行 + 截断说明；点行仍 `selectObject` → 切对象框模式 + 高亮 + `showObjectInfo`。
10. `UiFlow.collapsible(this, "技术详情", coverageText, false)` —— 折叠标签 **`技术详情`**（默认折叠；`▸ 技术详情` / `▾ 技术详情`）。
    展开内容（全部原字段保留）：
    - 3D 语义地图 · keyframes / views · 几何源 `points_source`
    - 候选 3D 点 / known（%） / unknown（%）/ 对象 / 对象点
    - `unknown 原因：无投影 … · 遮挡/z-buffer … · 背景/低conf … · 票不足 … · 票一致低 …`
    - `参数：minVotes … · minConf … · minShare … · voxel …（模型单位）· z-buffer … · zrel …`
    - 生成耗时 ms、`generated_iso`
    - `模型全名：… · id=… · key=… · 域=…` + mIoU/pixel acc（若有）
    - 2D 分割（AVD）frames/mean ms/mean_conf（若有）
    - 3D 点数量（`semantic_vertices.bin`）
    - `类别明细（点数 · 占比 · 对象数）` 每类一行 + 零类计数 note
    - 对象=同类3D体素连通聚类/非人工标注/无3D GT/非导航依据
    - `not_claimed` 全文
11. 刷新/返回/生成成功/失败/删除的 `AppLog.event("SEMANTIC", …)` 与 `Log.i(TAG, "SEMANTIC_ACTIVITY …")` 均保留原样；新增无 DB/文件写入。

## 3. 保留功能清单（未改）

- Intent extras `EXTRA_MAP_ID="map_id"`、`EXTRA_WORLD_ID="world_id"`、静态 `launch(Context,mapId,worldId)`；Manifest 声明不变。
- 地图列表构建：`MonoMapStore.listMaps` + `dense_keyframes.json` 过滤 + fallback 全列表；`CoreExporter.findLatestMapWithKeyframes` 默认选择；`rebuildMapList`/`selectMap` 循环逻辑、自动推荐模型、`findWorldForMap` 回退。
- `WorldStore.sync` on open / `loadSemanticMap` / `deleteSemanticMap`；`SemanticMapEngine.findWorldForMap` / `loadVertices` / `generate`（后台线程、Progress、结果写入、WorldStore 层刷新由引擎内部完成）。
- 生成参数：`mapId = currentMapId()`, `model = modelKey`, `worldId` 原样传 `SemanticMapEngine.generate`；生成后 `worldId = r.worldId` 等与原代码一致。
- `onResume` 重载、刷新按钮、删除确认/成功/失败提示、Toast、错误 AlertDialog、`onDestroy` 防回调、`startGenerate` busy 防重入。
- 全部数据字段：`coverage.candidates/known/known_pct/unknown/unknown_pct/object_points`、`unknown_reasons` 5 项、`params`（min_votes、min_conf_per_view、min_vote_share、cluster_voxel、z_visibility_rel_tol）、`evidence.keyframes_used/views/points_source/two_d`、`model.name/id/key/domain/miou_target/pixel_accuracy`、`classes[].zh/en/color/kind/count/pct/obj_count`、`objects[]` 全字段、`duration_ms`、`generated_iso`、`objects_truncated`、`not_claimed`、`vertices.n`。
- `SemanticMapView`：`MODE_POINTS/MODE_OBJECTS/MODE_GEOMETRY`、`setData/setMode/setSelectedObject/setOnPick/resetFit` 渲染与点选完全未改。
- 对象/点选：`selectObject` → 对象框模式 + 选中 + `showObjectInfo`；`onPick` 对象/语义点/unknown 的 v25 长信息文案与坐标/置信/支持/bbox/source frames 原样保留。
- 旧 `semantics`/几何层/关键帧/地图/其他页面未触碰。

## 4. AVD 测试步骤（lead 构建 v26 后）

1. 安装 v26 x86 bench → Core（第 3 步流程条）→「语义地图」（或 WorldDetail 的「语义地图（实验）」）。
2. **空态**：确认顶部 `第 3 步 · 查看结果` + `语义地图` + 一句说明 + 步骤条；amber 短警告一行；`▸ 说明与限制`；`1 选择地图`（`地图：…` + `切换 i/N ›`）；`2 选择模型`（`家居（实验）`/`仓库（合成）`）；`3 生成` + 主按钮 `生成语义地图`；空态 `选地图 → 选模型 → 生成`。首屏不应再出现大段 mIoU/unknown/params 文字。
3. **选择 map_semfb1**：连续点 `切换 ›`（或地图行）直到摘要出现 `仓库（合成）`（自动推荐 `仓库（合成）` chip 选中）；点击 `家居（实验）` 可看到选中态切换、再切回 `仓库（合成）`。
4. 点 `生成语义地图`：按钮文本应变为 `生成中… N%`，状态行有 stage/进度；完成后按钮隐藏，结果卡出现：
   - 大数字 `43 个物体`；`43,258 / 44,631 个 3D 点已标注（96.9%） · 4.99 秒`；
   - 紧凑类别 chips（地板/墙/天花板/货架/托盘/纸箱/其他）；`● 语义点 / 对象框 / 原图`；地图与点选正常；
   - `物体列表 · 43 个（按点数排序）`，点列表项→高亮+信息；
   - 点 `▸ 说明与限制` 展开看到 mIoU0.1623/0.1835/acc0.6871、warehouse mIoU0.9372、合成域、3D无GT、非导航等原文；点 `▸ 技术详情` 看到 candidates/known/unknown原因/params/模型全名/生成时间/类别明细。
5. 点 `重新生成`（应为次级 small；生成后主按钮仍隐藏，忙碌期恢复 `生成中…%` 主按钮）；点 `删除语义层` 弹原对话框→删除→空态（并回 `生成语义地图` 主按钮）。
6. 切到旧 `map_fb1`（home24 自动推荐）：确认提示为家居实验、生成后摘要 `10 个物体` / `20,348 / 23,140 个 3D 点已标注（87.9%） · 6.65 秒`（以实际 semantic_map 字段为准；这是 EuRoC 域外，仅链路）；`原图`/`对象框`/`语义点` 与对象点选可用。
7. 日志：`SEMANTIC start/done`、`SEMANTIC_MAP_OK`、`SEMANTIC_ACTIVITY open` 与 v25 一致；无 FATAL/OOM。
8. 回归：切地图/切模型/刷新/返回/onResume 重载；若已生成结果时切模型，`重新生成` 使用当前 chip；无结果时切换地图自动清空旧 summary。

## 5. 未执行 / 风险（诚实）

- **未跑 gradle assemble / install / AVD**（按任务要求，lead 统一构建与实测）。仅用 `javac` 对 `SemanticMapActivity.java` + `UiFlow.java` 做编译检查：**EXIT=0**（仅 deprecation note）；静态文案检查通过。
- 未用真实设备渲染截图：布局/换行/高度为按 v25.2 1080×2340 与 MonoUi 既有风格设计，需 lead AVD 截图确认首屏摘要是否无需滚动过多、类别 chips 是否溢出、amber 行是否在 360dp 宽下折成两行（可接受但最好一行）。
- `btnMap` 单行 + `setEllipsize(END)`；极长/特殊地图名（name fallback）可能被截断，`切换` 按钮与 contentDescription 仍可操作。
- 结果卡与流程卡同屏：生成后 `1/2/3` 流程卡仍在上方（每屏一个主操作 → 生成后主按钮隐藏），若 AVD 觉得摘要进入首屏太靠下，可仅把流程卡压缩为一行或让结果卡更早上移；本轮未改。
- `技术详情`/`说明与限制` 内容较长（尤其模型全名/not_claimed/domain）；默认折叠，展开后需滚动；属设计预期。
- 旧数据字段全部保留，但主屏不再直接显示 `unknown` 总数/原因与参数（已按设计移入技术详情；`unknown` 总量仍可从 summary 的 known/candidates 推算，技术详情明确列数）。若验收要求主屏必须显式显示 unknown 数，可在 summary 下加一小行 `unknown 1,373（3.1%）`（暂未加，避免首屏多一行）。
- `delete` 使用 `MonoUi.danger` small 而非旧 `MonoUi.danger` 全宽；确认对话框文案未改。
- 未改 `SemanticMapView`，其空数据文案仍是旧 `还没有语义数据 · 选择模型后点「生成语义地图」`（v26 空态时地图卡隐藏，不会出现；若 future 复用需改）。
- 其他 agent 同时修改的 Core/Stream/WorldMap/WorldDetail 等未触碰；本文件只依赖它们已提供的 `UiFlow`。

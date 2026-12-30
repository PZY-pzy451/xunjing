# v26-A UI/UX — Core 首页 / 地图结果 / 稠密生成 / 3D 结果页（task-86）

日期：2026-12-30｜基线：v25.2.0/code37（`54e9eb9`）｜只改 UI/文案/布局/流程；不改数据/算法/偏好 key/Intent key/文件格式。
**未运行** gradle assemble / install / AVD（按 lead 要求由 lead 统一构建与截图）；已用 `javac` 对 4 个改动文件做编译检查（EXIT=0，仅 deprecation 提示）。**未 commit**（工作区改动留给 lead 审核后提交）。

## 1. 改动文件

| 文件 | 改动 |
|---|---|
| `xunjing/android/app/src/main/java/com/xunjing/slam/CoreActivity.java` | 重写 `buildUi()`：顶部「寻径 · 3 步完成一次采集」+ `UiFlow.steps(this,-1)` + `刷新`；3 张步骤卡（标定/采集建图/查看结果）；工具紧凑卡（日志/转发/兼容）；`▸ 技术详情` 折叠（calibDetail/version/device/转发说明/旧页/诚实边界）；一行边界短句。新增私有 `LatestInfo` / `loadLatestInfo` 修最新地图；转发最新地图包也改用同一 latest（`CoreExporter.LatestMap` 兼容对象）。 |
| `xunjing/android/app/src/main/java/com/xunjing/slam/WorldMapActivity.java` | 重写为「地图结果」：`UiFlow.steps(this,2)`；「最新结果」大卡（名称/时间/3状态/一行摘要/`打开地图`+`语义地图`）；「历史记录」紧凑卡（可点开）；`▸ 兼容与旧库` 折叠（旧地图库/旧稠密库/总数）；`▸ 说明与限制` 折叠。移除 7 个技术 chip/顶点三角行；保留 `openDetail`/`SemanticMapActivity.launch`/旧库 Intent/空态/刷新/生成稠密入口/`ensureBuiltinDemoPeople`。 |
| `xunjing/android/app/src/main/java/com/xunjing/slam/OnDeviceDenseActivity.java` | 顶部加 `UiFlow.stepLabel(this,1)`（第 2 步 · 采集建图）+ `UiFlow.steps(this,1)`；SUCCESS 时显示 `查看地图结果` 与 `语义地图` 小按钮（其余状态隐藏）。不改自动跳转 3D 逻辑。 |
| `xunjing/android/app/src/main/java/com/xunjing/slam/Dense3DViewActivity.java` | 顶部加 `UiFlow.stepLabel(this,2)` + `UiFlow.steps(this,2)` + `查看地图结果` / `语义地图` 按钮（ondevice entry id `ondevice_<mapId>` → WorldDetail/语义；其它 entry 的查看地图结果跳 WorldMap；无可关联地图时语义按钮 toast）。保留原 3D 按钮/语义着色/旋转/缩放。 |

## 2. 最终按钮/控件精确文案（AVD uiautomator 用）

### CoreActivity
| 用途 | 精确 text | contentDescription | 备注 |
|---|---|---|---|
| 刷新 | `刷新` | `core_refresh` | 顶部右侧 |
| 标定卡按钮 | `打开标定` | `core_btn_calib` | pill secondary |
| 采集卡主按钮 | `开始采集` | `core_btn_start` | 有最新地图时降为 secondary；无结果时为 teal primary |
| 结果卡主按钮 | `打开最新地图` | `core_btn_open_latest` | 无结果时 disabled+alpha .45；有结果时为 teal primary。**→ WorldMapActivity（地图结果页，显示最新大卡+历史）**；再点大卡 `打开地图` → WorldDetail |
| 结果卡次按钮 | `语义地图` | `core_btn_semantic` | `SemanticMapActivity.launch(this, latestId, latestId)`；无结果时 disabled |
| 工具 | `日志诊断` | `core_btn_logs` | 打开 LogDiagActivity |
| 工具 | `转发日志包` | `core_btn_share_log` | 原 exportLogPackage |
| 工具 | `转发最新地图包` | `core_btn_share_map` | 原 exportLatestMap（改用修正 latest） |
| 工具 | `兼容单目扫描` | `core_compat_mono_scan` | 注意：旧文案是「兼容：单目扫描」，v26 改为无冒号 |
| 折叠 | `▸ 技术详情` | `ui_flow_toggle` | 点开后 `▾ 技术详情`；内含 `calibDetail`(desc `core_calib_detail`), `versionText`(desc `core_version_device`), 转发说明, 旧页/边界 |
| 状态 | `已就绪：K/D+R/td（tbc 未标定）` | `core_calib_state` | 其他状态：`已就绪：完整标定` / `未标定 · 使用默认参数` / `标定状态读取失败，可重试或先用默认参数`。`core_calib_chip` 仍为 `R/td已标 · tbc未标`/`已校准`/`未标定` 等 |
| 最新地图名/摘要 | `实时VIO 回放 12-30 03:59` 等 | `core_latest_name` / `core_latest_detail` | 摘要例：`保存 12-30 03:59 · 235 轨迹 · 25 关键帧 · 16,980 稠密点 · 回环已应用`（语义生成后追加 ` · 语义已生成`）；无结果时为提示文案 |
| 最新 badge | `最新` / `暂无` / `读取中…` | `core_latest_badge` | |
| 导出状态 | 动态 | `core_export_status` | 工具卡内一行；导出后仍显示 zip 文件名/字节/结果 |
| 步骤条 | 每步 `1 标定` / `2 采集建图` / `3 查看结果` | `core_steps` | current=-1（首页无当前步，全部 muted） |

### WorldMapActivity
| 用途 | 精确 text | contentDescription | 备注 |
|---|---|---|---|
| 返回 / 刷新 | `‹ 返回` / `刷新` | `world_back` / `world_refresh` | |
| 最新结果大卡 | 名称 + `保存 MM-dd HH:mm` + statuses | card desc `world_latest_card`；name `world_latest_name`；summary `world_latest_summary` | 状态 chip 精确为 `稠密 ✓`/`稠密 —`/`稠密 过期`、`回环 ✓`/`回环 —`、`语义 ✓`/`语义 —` |
| 最新主按钮 | `打开地图` | `world_latest_open` | 打开 WorldDetail（EXTRA_WORLD_ID） |
| 最新次按钮 | `语义地图` | `world_latest_semantic` | `SemanticMapActivity.launch(id,id)` |
| 历史卡 | 名称 + 时间 + statuses + 摘要 | card desc `world_history_card_<id>` | 整卡点击打开 WorldDetail；无 id 文本在卡上（名称/时间/摘要可见）；历史区标题 `历史记录` |
| 历史缺稠密时 | `生成稠密` / `重新生成稠密` | `world_history_generate_dense` | 保留原 WorldMap 直接生成入口 |
| 折叠 | `▸ 兼容与旧库` | `ui_flow_toggle` | 点开后含 `旧地图库（兼容）`(desc `world_old_map_library`)、`旧稠密库（兼容）`(desc `world_old_dense_library`)、总数 `共 N 个世界 · 真实 R · DEMO D（真实在前）`(desc `world_count`) |
| 折叠 | `▸ 说明与限制` | `ui_flow_toggle` | 旧 footer 边界原文保留 |
| 区块标题 | `最新结果` / `历史记录` | — | 11sp teal |
| 空态 | 新提示文案 | `world_empty` | 仍保留旧库说明 |

### OnDeviceDenseActivity
- 顶部：`第 2 步 · 采集建图`（`UiFlow.stepLabel(1)`）+ 步骤条（desc `ondevice_steps`）；标题仍为 `本机生成稠密地图`。
- SUCCESS 额外显示：`查看地图结果`（desc `ondevice_open_world`，→ WorldMapActivity 地图结果页）、`语义地图`（desc `ondevice_open_semantic`，→ SemanticMapActivity.launch(mapId,mapId)）。其余状态 GONE。
- 原有 `停止本机生成`/`重试`/`重新生成`/`打开三维地图` 与 autoOpen 3D 逻辑不变（autoOpen 时仍自动进 Dense3DView；3D 页有同样的结果按钮）。

### Dense3DViewActivity
- 顶部：`第 3 步 · 查看结果` + 步骤条（desc `dense3d_steps`）；`查看地图结果`（desc `dense3d_open_world`）、`语义地图`（desc `dense3d_open_semantic`）。
- `查看地图结果`：→ WorldMapActivity（地图结果页，最新结果大卡+历史）；ondevice entry id `ondevice_<mapId>` 仅用于语义地图按钮关联 world。在 WorldMap 点 `打开地图` 才进具体 WorldDetail（保持“地图结果→详情”流程、WorldMap 可达）。
- `语义地图`：ondevice entry → `SemanticMapActivity.launch(worldId, worldId)`；无可关联 world 时 toast 提示（内置 DEMO 无 world id）。
- 原有 `● 实体`/`点云`/`线框`/`自动旋转：开`/`重置视角`/`放大 +`/`缩小 −`/语义着色按钮不动。

## 3. 最新地图 / 最新结果的选择逻辑（修复 map_fb1 bug）

**Bug 根因**：`CoreExporter.findLatestMapWithKeyframes()` 按 `map.json created_utc_ms` 选最新。测试/导入地图 `map_fb1` 的 `created_utc_ms = 1798668000000`（12-31 06:00 本地/未来 22:00），远大于真实采集（12-30 11:59），因此 Core 显示旧 map_fb1；而其真实 `saved_utc_ms = 1798542411973`（12-29 19:06）。AVD 上也因此 Core 旧卡片和「转发最新地图包」都会指向 map_fb1。

**v26 修复（CoreActivity 内私有，不改 CoreExporter/WorldStore/数据）**：
- `loadLatestInfo(app)` 扫 `mono_maps/*`：要求 `map.json` + `keyframes/*.jpg > 0`。
- 排序时间戳优先级：**`saved_utc_ms`（真实保存）→ `updated_utc_ms` → `map.json` 文件 mtime → `created_utc_ms`**；未来 > now+24h 的 saved 时间回退 mtime；**不再用 created_utc_ms 与真实 saved 比较**。
- 选中后再用 `worlds/<id>/world.json` 的 `layers.sparse.saved_ms` 作为显示/排序的“真实保存时间”（world.updated_ms 会被 annotation/sync 改动，不用于排序）；`saved_ms` 缺失才回退 world updated/created。
- 附带读取 layer 摘要给 Core：`sparse.trajectory/keyframes/points`、`dense.status/vertices`、`loop.available&applied`、`semantic_map.available&ready`；`auto_loop.applied` / `loop.json` 作为 loop 回退；`semantic_map.json` 存在作为语义回退。
- **导出也走同一 latest**：`exportLatestMap` 使用 `LatestInfo.exportMap`（`CoreExporter.LatestMap` 兼容壳，`dirId` 对应真实最新 map，`createdAtMs`=savedMs），`DenseMapStore.exportBundle(app, lm.dirId)` 不变。
- 预期效果（AVD 现有数据）：最新 = `map_20261230_035926`（实时VIO 回放 12-30 03:59，235轨迹/25KF/16,980稠密点/回环已应用）；`map_fb1` 退到历史并按真实保存时间（12-29 19:06）显示，不再抢最新。
- **未在 AVD 验证**（lead 构建/截图时确认 Core latest 名、WorldMap 最新卡、转发 bundle map id）。

**WorldMapActivity 排序**：`WorldStore.listWorlds` 仍提供数据（真实在 DEMO 前）；v26 在页面内对 realList 按 `layers.sparse.saved_ms` 降序（缺失回退 sparse.updated_ms → w.updated_ms/created_ms）。最新大卡 = 排序后第一个真实 world；若没有真实 world 则取第一个 DEMO；其余全部进历史（真实按 saved 降序，随后 DEMO）。**不改 WorldStore.listWorlds**。

## 4. 编译验证
- `javac -encoding UTF-8 -nowarn -cp <release classes>:R.jar:android-35 android.jar -sourcepath app/src/main/java -d docs/v26/core/_compile CoreActivity.java WorldMapActivity.java OnDeviceDenseActivity.java Dense3DViewActivity.java` → **EXIT=0**（仅 “某些文件使用已过时 API” 注记）。
- 编译产物仅作验证，临时目录 `docs/v26/core/_compile/` 可删；未提交到 git。
- 未跑 gradle / 未安装 / 未操作 AVD（遵守分工）。

## 5. 风险 / 待 lead 确认
1. **最新地图逻辑只能在 AVD 验证**：请检查 Core 结果卡显示 `map_20261230_035926` / `实时VIO 回放 12-30 03:59`、`map_fb1` 不在最新；`转发最新地图包` 新 zip 对应新 map（`DenseMapStore.exportBundle` 返回的 bundle manifest map_id 应为最新 id）。若 AVD 上 latest 仍异常，把 `files/mono_maps/*/map.json` 的 `saved_utc_ms` 与 `files/worlds/*/world.json` 的 `sparse.saved_ms` 发我。
2. **按钮文案变化**：旧脚本的 `采集建图 · VIO / IMU` / `地图 / 结果` / `语义地图 · 分割 / 对象` / `打开世界` 在 Core/WorldMap 上已不存在；用上表新文案或 contentDescription。历史卡无「打开世界」按钮，整卡可点，或点名称；建议 AVD 用 `world_history_card_<id>` 或最新卡 `world_latest_open`。
3. **旧库/说明默认折叠**：`旧地图库（兼容）`/`旧稠密库（兼容）`/`world_count` 在 `▸ 兼容与旧库` 里；需先点 `兼容与旧库`（toggle text 带 ▸/▾）。`技术详情` 同理。若 lead 的 AVD 回归脚本此前直接找旧库按钮，需先展开。
4. **WorldMap DEMO 卡片**：旧「导航 DEMO 页」「回环 DEMO 页」直按钮不再直接出现在卡片上；打开 DEMO 详情页后原有导航/回环 DEMO 按钮仍在（`WorldDetailActivity` 未改，lead 的另一个 agent 负责）。若需一键达 DEMO 页可再加，但按 §3.4 紧凑化未放。
5. **Core 的「地图/结果」入口合并进「查看结果」卡**：`打开最新地图` → **WorldMapActivity（地图结果页，最新结果大卡 + 历史记录）**；在最新大卡点 `打开地图` → WorldDetail；`语义地图` → SemanticMap 直接。Dense SUCCESS / 3D 页的 `查看地图结果` 也进入 WorldMapActivity。因此 WorldMap 是 Core→结果→详情主链路的必经页（满足 v26 流程与历史记录入口），不是不可达。
6. Dense/3D 的 step label 用 `UiFlow.stepLabel(1/2)`（第 2 步 · 采集建图 / 第 3 步 · 查看结果）；Dense 页标题仍是「本机生成稠密地图」；3D 页顶部新增步骤条+按钮后顶部遮挡略高，截图时注意 3D 中心仍可旋转/缩放（按钮在 top overlay 内，不遮底部控制）。
7. 未做 CharucoCalibActivity 步骤条（§3.6 可选项，lead/另一 agent 如需可加）；未改 Semantic/Stream/WorldDetail/WorldStore/build.gradle/Manifest/CMake；未跑真机/API29。

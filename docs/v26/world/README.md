# v26-D — WorldDetailActivity UI/UX 降噪（task-89）

范围：按 `docs/007-v26-uiux.md` §3.5，只改 `WorldDetailActivity.java` 的 UI/布局/文案，并仅精简 `IkdPlanGate.describe()`；新增 `describeDetail()` 供折叠详情/日志使用。**未改**门控逻辑、数值、字段、annotation 写入；**未改** WorldStore/Stream/Semantic*/Core/WorldMap/build.gradle/Manifest/CMake。**未跑 gradle assemble / install / AVD**（由 lead 构建与实测）。

## 1. 改了什么

| 文件 | 内容 |
|---|---|
| `xunjing/android/app/src/main/java/com/xunjing/slam/WorldDetailActivity.java` | 重写 `buildUi()` 布局；重写 `renderHeader()`（一行摘要 + 折叠说明/技术详情 + stale 一行可见）；`updateActionButtons()` 仅更新按钮文案/可见性；新增 `infoCoreFor()`/`infoDetailFor()` 替代长 `infoBodyFor()`；`showInfo()`/`clearSelection()` 更新短核心 + 折叠详情；所有回调、字段、逻辑保留 |
| `xunjing/android/app/src/main/java/com/xunjing/slam/IkdPlanGate.java` | `describe()` 改为 1-2 行短摘要（目标间隙 + 直线通道）；新增 `describeDetail()` 长技术/边界说明。不改 `evaluateForWorld/isBlocked/isRouteBlocked/attachPlanGate`、JSON 字段、数值、日志 |
| `docs/v26/world/` | 本说明 + 编译检查记录 |

## 2. 最终精确文案（AVD 可用来定位）

### 顶部 / 步骤
- 返回：`‹ 返回`（content-desc `worlddetail_back`）
- 步骤标签：**`第 3 步 · 查看结果`**（`UiFlow.stepLabel(this, 2)`，content-desc `worlddetail_step_label`）
- 步骤条（`UiFlow.steps(this, 2)`）：`✓ 1 标定` › `✓ 2 采集建图` › `3 查看结果`（当前高亮；content-desc `ui_flow_steps`）
- 标题：**地图名**（如 `实时VIO 回放 12-30 03:54` / `Isaac仓库 · 语义地图测试 (GT…)`）；单行省略（content-desc `worlddetail_title`）
- 刷新：`刷新`（content-desc `worlddetail_refresh`）

### 一行摘要（`statusText`，content-desc `worlddetail_summary`）
- 有稠密+轨迹+回环已应用：`稠密 ✓ · 轨迹 235 · 回环已应用`
- 有语义层：追加 ` · 语义 43 对象`（无对象时 ` · 语义已生成`）
- 仅稀疏：`稀疏 ✓ · 稠密未生成 · 轨迹 40`
- stale：摘要显示 `稠密 ⚠`（不是 ✓），并额外显示一行**始终在折叠外**的橙色警告：
  `⚠ 稠密层已过期：<WorldStore.denseStaleReason>。请重新生成稠密；不会静默复用。`（content-desc `worlddetail_stale`）
- DEMO 世界前缀 `DEMO · `

### 折叠（默认全部收起；点标签展开）
| 折叠标签（收起时显示 `▸ ` / 展开 `▾ `） | 内容 |
|---|---|
| **`说明与技术详情`** | 原「统一 World · 稀疏/稠密/语义/人员/标注/导航/回环 · 旧数据零拷贝」+ `WorldStore.layerStatusText`；DEMO 说明；stale 完整原因；导航层；回环层 summary（含在线回环/保存时回环时效）；语义层对象/点/model；稠密 entryId/顶点/三角/点数（原 `denseInfoText`）；相对单位/非米制/GT/人员仅观察/annotation 边界 |
| **`详情与边界`**（信息卡内） | 选中项的首次/最近时间、score、完整来源、id/对象类型、plan_gate 技术详情 `IkdPlanGate.describeDetail()`、非 A*/ESDF/安全边界；无选择时为默认边界 |
| **`实验与兼容（回环后处理 / DEMO）`** | 手动回环后处理按钮、导航 DEMO、回环 DEMO、演示人员 fixture、离线实验提示 |

### 图层（紧凑两行 4+3，全部可见；保留 7 层与原默认全开）
- `● 轨迹`　`● 稀疏`　`● 稠密`　`● 语义`　`● 人员`　`● 标注`　`● 导航`
- 关闭后变 `○ <标签>`（原行为一致；content-desc `worlddetail_layer_<i>_<label>`；容器 `worlddetail_layers`）
- 日志 `WORLD_LAYER` 的标签名也变为短标签（`轨迹/稀疏/稠密/语义/人员/标注/导航`）；**这是日志文本变化，不是行为变化**（如有旧日志 grep 需同步）。

### 主动作（地图下方）
- 主按钮（primary pill）：**`3D 查看`**（content-desc `worlddetail_btn_3d`；原「3D 视图」）
- 次按钮（outline pill，显眼）：**`语义地图`**（content-desc `worlddetail_btn_semantic`；原「语义地图（实验）」；页面内仍有实验/域/mIoU 警示）
- 工具行：`重置视图`（`worlddetail_reset_view`） + 上下文 `生成稠密`（`worlddetail_btn_dense`；仅 sparse 就绪且无稠密且未 loading 时显示，逻辑同 v25）
- 信息卡操作（选中后）：`设为目标` / `更新目标`、`加备注`、`编辑备注`（仅备注）；content-desc `worlddetail_btn_goal` / `worlddetail_btn_note`

### 信息卡
- 默认：标题 **`点地图上的点查看详情`**；正文 **`点空白处可设为目标；仅保存标注，不驱动设备。`**；下方折叠 `▸ 详情与边界`。
- 选中 object（3-4 行）：`语义物体 #<id> · 置信度 0.xx` / `类别：<zh> / <en>` / `坐标：X … / Y … / Z …` / `命中 n · 点 p · 帧 a–b`
- 选中 person：`人员 <id> · 动态观察|DEMO 合成` / `坐标：…` / `命中 n 次 · 帧 a–b` / `仅观察：不参与导航/障碍/安全决策`
- 选中 goal：`目标 #<id> · 用户标注` / `对象：位置|<kind> #id[ · 备注：…]` / `坐标：…` / `时间：…`，然后 **plan_gate 短摘要 1-2 行**；长文与边界在 `详情与边界`。
- 选中 note：`备注 #<id> · 用户标注` / `内容：…` / `坐标：…` / `时间：…`
- sparse / trajectory / 空地：2-3 行核心；详情折叠里有完整技术说明与边界。

### `IkdPlanGate.describe()` 短摘要示例（逻辑/字段未动）
- 通过（无通道）：`目标间隙 ✓ nearest 51.32 / r 4.85 · inside 0`
- 通过 + 通道通过：`目标间隙 ✓ nearest 51.32 / r 4.85 · inside 0` ⏎ `直线通道 ✓ 未见阻挡 · min 6.68`
- 通过 + 通道被挡：`…` ⏎ `直线通道 ✗ 阻挡 N/14 点，需绕行 · min 0.50`
- 被拒：`目标间隙 ✗ nearest 0.00 / r 4.85 · inside 120 · 未通过（太近稀疏点）`
- 跳过：`ikd 间隙门控未执行：<reason>（仍保存目标；无门控证据）`
- 被拒 dialog 仍：`目标间隙不足（ikd 门控）` + 短摘要 + “请重新点选更开阔的位置…” + “不是路径规划、A*/ESDF 或安全导航”；toast 不变。
- `describeDetail()`：nearest/radius/inside/points/query_ms/半径规则/route blocked/minNearest/起点→目标距离/边界；仅在折叠 `详情与边界` 展示（及可用日志）。

### 实验与兼容折叠内精确按钮
- `回环后处理（保存地图 · 离线实验）`（原「回环后处理（保存地图·离线实验）」；content-desc `worlddetail_btn_loop_post`；`runMapLoopPost()` 未改）
- `● 打开导航 DEMO（离线近场 ESDF）`（`btnNav` 原回调未改）
- `● 打开回环 DEMO（离线 host600）`（`btnLoop` 原回调未改）
- `演示人员（fixture）`（`btnDemoPeople` 原 `addDemoPeople()`；从「最近看到」标题移到折叠内）
- 提示行：`离线实验/DEMO 工具：回环后处理只写 loop_out，不改当前地图；DEMO 页不参与主流程。自动回环结果见上方摘要/说明与技术详情。`
- `demoRow` 仍按 `navOk||loopOk` 控制 nav/loop 按钮可见性；`btnLoopPost`/`btnDemoPeople` 始终在折叠内。

## 3. 保留行为清单（逐项核对源码仍在）
- 图层 7 开关 `toggleLayer(idx)` + `mapView.setLayers(...)` + 日志；默认全 `true`。
- tap → `showInfo(hit)`（object/person/annotation/sparse/trajectory/position）；`isGoalExisting` → `设为目标`/`更新目标`；`mapView.setSelection/setTapMarker`。
- `setTargetFromSelection` → `IkdPlanGate.evaluateForWorld` → `onGoalGateResult`：blocked dialog/toast/log 且不保存；通过时 `WorldStore.addGoal` → `IkdPlanGate.attachPlanGate` → annotation `plan_gate`/`route` 持久化 → reload → `showInfo`；route blocked 提示；skip 保存。
- 备注 `addNoteForSelection`/`editSelectedNote`/`showNoteDialog`；`reloadWorldState`/`onResume`/`刷新`/`stale` 警告与 `open3D` stale 确认。
- 3D `open3D`/`startDense3D`；`generateDense`；`SemanticMapActivity` launch (`world_id` extra)；手动 `runMapLoopPost`；`SpatialMapActivity` nav DEMO；`LoopClosureActivity` loop DEMO；`addDemoPeople`；`recentList` 点击 object/person；`reselect`/`clearSelection`。
- `updateActionButtons` 仍计算 dense/sparse/nav/loop；`btnDense` 可见性逻辑同前；`denseInfoText` 仍由 `loadDenseAsync` 更新（现在位于折叠内）。
- `IkdPlanGate`：gate 数值、JSON 字段、`isBlocked`、`isRouteBlocked`、`attachPlanGate`、annotation 结构完全未改。

## 4. AVD 操作要点（供 lead 构建后验收）
1. Core → 地图/结果 → 打开一个含稠密+回环世界（如 `map_20261230_035926` / `map_20261230_032013`）：顶部应见 `‹ 返回`、`第 3 步 · 查看结果`、步骤条、地图名、摘要 `稠密 ✓ · 轨迹 235 · 回环已应用`（具体数字随世界）；`▸ 说明与技术详情` 收起；7 个短图层 chip 分两行全部可见；`3D 查看` + `语义地图` 紧接地图；`▸ 实验与兼容（回环后处理 / DEMO）` 在底部收起。
2. 点 `▸ 说明与技术详情`：应看到原「统一 World …」、稠密 entryId/顶点/三角、回环层 summary（如 `回放结束在线回环已应用：…`）、语义层、边界。
3. 点 `▸ 实验与兼容（回环后处理 / DEMO）`：应见手动回环后处理、导航/回环 DEMO、演示人员；手动回环按钮原行为（写 loop_out，不改地图）。
4. 点地图上的点（如稀疏点）→ 信息卡核心 3-4 行；点 `▸ 详情与边界` 看完整技术/边界；点 `设为目标`（近稀疏点应弹 `目标间隙不足（ikd 门控）` + 短摘要；开阔点应通过并写 `plan_gate`）。
5. 点 `3D 查看` → `Dense3DViewActivity`；点 `语义地图` → `SemanticMapActivity`；无稠密时 `生成稠密` 可见；点 `刷新`；旋转/切图层；`最近看到` 仍可点对象/人员。
6. 验证 stale：打开一个更新过轨迹/关键帧但尚未重生成稠密的 world，应见摘要 `稠密 ⚠` + 折叠外橙色 stale 行；点 `3D 查看` 仍弹旧稠密确认。

## 5. 风险 / 未做 / 需 lead 注意
- **未跑 gradle/install/AVD**：以下为源码静态检查；实际像素布局、中文换行、不同 1080×2240/小屏、横向滚动是否顺手需 AVD 截图确认。
- 仅用 `javac` 对 `UiFlow.java` + `WorldDetailActivity.java` + `IkdPlanGate.java` 编译通过（EXIT=0；只有既有 deprecation 警告）；**依赖 lead 的完整 build**。若 lead 尚未把 `UiFlow.java` 纳入 build，请确认。
- 顶部增加了 `stepLabel` + `UiFlow.steps`（约 +60~70dp），首屏地图起始位置下移；信息卡/最近看到仍在下方；如首屏过长可考虑压缩 steps 或 map 高度到 320dp（当前保持 345dp 未变）。
- 图层 chip 采用紧凑两行（4+3，短标签），全部 7 层首屏可见、无横向滚动；如 lead 更想一行可滑动可再调整。
- 日志 `WORLD_LAYER` 的层名由旧长名改为短名（`稀疏点→稀疏` 等）；未见其他代码依赖旧日志字符串，但旧 grep/验证脚本若匹配旧名需更新。
- `IkdPlanGate.describe()` 全局仅 WorldDetail 使用（已 grep）；短化后拒绝 dialog 的信息量减少，但边界句保留、完整技术详情在 `详情与边界`；如担心 dialog 不够清楚可把 `describeDetail` 也附在 dialog（当前未附，保持简洁）。
- `route.blocked=true` 等旧未测边界仍同 v25；本任务未改逻辑。
- 没有改 `WorldDetailActivity` 任何数据字段/文件名/Intent extra/偏好 key/日志事件名（仅按钮/短标签/层名日志文本变化）。

## 6. 编译检查
`javac -encoding UTF-8 -source 17 -target 17 -cp <v25.2 compiled classes>;<R.jar>;<android-35 android.jar> -d docs/v26/world/build_classes UiFlow.java WorldDetailActivity.java IkdPlanGate.java` → **EXIT 0**（仅 deprecation 提示）。`compile_check.log` 为原始记录（控制台中文编码有乱码，结论 EXIT=0）。`build_classes/` 为检查中间产物，可按需删除。

# v26-B — StreamActivity 采集建图三态 UI/UX 重构（仅 UI 层）

日期：2026-12-30｜基线：v25.2.0/code37（`54e9eb9`）｜任务：task-87（v26-B）
改动范围：**仅** `xunjing/android/app/src/main/java/com/xunjing/slam/StreamActivity.java` + `docs/v26/stream/`。未改 Core/WorldMap/WorldDetail/Semantic*/DenseKeyframeCapture/LoopOnline/WorldStore/build.gradle/Manifest/CMake。
未运行 gradle assemble / install / AVD（lead 统一构建测试）；已用 `javac` 编译检查（见 §6）。

## 1. 最终 UI（三态 + 折叠）

```
[‹ 返回]  第 2 步 · 采集建图
✓ 1 标定  ›  [2 采集建图]  ›  3 查看结果
采集建图
选择输入源开始采集                                  ← 用户级状态行（label）
┌──────────────────────────────────────────────┐
│ 状态 1: 开始前（preview 隐藏，无空黑框）      │
│  [开始双传感回放（演示）]  ← 主按钮 pill      │
│  [开始实时相机采集]        ← 次按钮 pill      │
│  双传感 = 相机 + IMU；演示回放不需要相机权限… │
└──────────────────────────────────────────────┘
┌──────────────────────────────────────────────┐
│ 状态 2: 采集中/回放中                         │
│  [预览 210dp]                                 │
│  [停止]  ← 主按钮 pill                        │
│  停止后可保存已采集的帧；回放结束会自动…      │
└──────────────────────────────────────────────┘
┌──────────────────────────────────────────────┐
│ 状态 3: 结束可保存（回放完成/停止且有帧）     │
│  ╔═ 采集完成！点下面保存并生成 3D ═╗ ← 横幅  │
│  [保存并生成 3D]   ← 主按钮 pill              │
│  [重新采集]        ← 次按钮 small             │
└──────────────────────────────────────────────┘
▸ 高级选项       → 自动回环优化（推荐）：已开启/已关闭（同一 AutoLoop pref，默认开）
▸ 技术详情       → 阶段/跟踪/fused/深度/回环/丢帧/IMU/关键帧/耗时/质量 + 路径判定
▸ 说明与限制     → 原免责声明 + 非米制/非实时高精度/非引擎内闭环等（只折叠不删）
[日志]  small
```

> 视图层级细节（v26 实现）：`doneBox`（横幅 + 「保存并生成 3D」 + 「重新采集」）在 `onCreate` 末尾被移动到 `preview` **之前**，因此回放结束/停止后首屏顺序为 `状态行 → 横幅/主按钮/次按钮 → 上次预览 → 折叠区`；采集中仍为 `状态行 → 预览 → 停止`；开始前 `preview/doneBox` 均 GONE，只有两个输入按钮。

**标题不再叫“实时 VIO”**：顶部 `UiFlow.stepLabel(this,1)` = `第 2 步 · 采集建图`，`UiFlow.steps(this,1)`，页面标题 `采集建图`。

### 1.1 精确按钮/横幅/状态行文案（给 AVD 验收）

| 位置 | 精确文案 | 说明 |
|---|---|---|
| 顶部返回 | `‹ 返回` | small；`contentDescription=stream_back` |
| 顶部步骤 | `第 2 步 · 采集建图` | `UiFlow.stepLabel`；`stream_step_label` |
| 步骤条 | `✓ 1 标定` › `2 采集建图`（高亮）› `3 查看结果` | `UiFlow.steps(this,1)`；`ui_flow_steps` |
| 页面标题 | `采集建图` | 20sp bold；`stream_title` |
| 开始前状态行 | `选择输入源开始采集` | `stream_state_line`；label |
| 开始前主按钮 | `开始双传感回放（演示）` | primary pill，全宽 52dp；`stream_start_replay` |
| 开始前次按钮 | `开始实时相机采集` | secondary pill，全宽 48dp；`stream_start_live` |
| 采集中状态行 | `正在回放… 已采集 N 帧` 或 `正在回放… 已采集 N 帧（重访校验）`（>120帧）/`正在实时采集… 已采集 N 帧` | label；`stream_state_line` |
| 采集主按钮 | `停止` | primary pill；`stream_stop` |
| 回放结束优化中 | `正在自动优化轨迹…（保存前）` | label（短暂 1–2s；save 禁用） |
| 结束横幅 | `采集完成！点下面保存并生成 3D` | 高亮 teal banner；`stream_done_banner` |
| 在线回环完成状态行 | `已自动优化轨迹（4 回环）` | label；数字来自 LoopOnline.Outcome.loops；若无回环则 `回放完成，可保存并生成 3D` |
| 结束主按钮 | `保存并生成 3D` | primary pill 54dp；`stream_save_generate_3d` |
| 结束次按钮 | `重新采集` | small 全宽 44dp；`stream_retry` → 回到开始前 |
| 用户主动停止（有帧） | 横幅 `采集已停止，可保存已采集的帧`；状态行 `已停止采集，可保存已采集的 N 帧`；主按钮仍 `保存并生成 3D` | `stop()` 在 RUNNING 且有 tracked/traj 时进入 DONE |
| 高级选项折叠 | `▸ 高级选项`（展开后 `▾ 高级选项`） | `UiFlow.collapsible` |
| 自动回环开关 | `自动回环优化（推荐）：已开启` / `自动回环优化（推荐）：已关闭` | small；`stream_auto_loop_toggle`；默认开；同一 `AutoLoop.PREF_KEY=auto_loop_v25` |
| 技术详情折叠 | `▸ 技术详情` | 内含 `stream_tech_stats`、`stream_plan_verdict`（`路径判定：…`） |
| 说明折叠 | `▸ 说明与限制` | 原免责声明+边界 |
| 日志按钮 | `日志` | small；`stream_log`；仍打开 LogDiagActivity |
| 保存中状态行 | `正在保存地图并收尾关键帧…` → `已保存，正在打开 3D 结果…` | 之后自动跳 `OnDeviceDenseActivity`（Intent 参数不变） |
| 从 3D 返回后 | 横幅 `已保存 · 3D 生成已启动`；状态行 `已保存地图并启动 3D 生成；可返回地图结果查看`；save 禁用、重新采集可见 | `onResume` 中 ST_SAVING→DONE（不再误显示“已停止”） |
| 关键帧不足 | 横幅 `保存完成，但关键帧不足`；状态行 `已保存地图 · 关键帧不足（N），请重新采集`；save 禁用、重新采集可点 | kfSaved<2 分支 |
| 保存失败 | 横幅 `保存失败，请重试`；状态行 `保存失败：…`；save 重新可用 | catch 分支 |
| 本机稠密库不可用 | 横幅 `已保存，但本机稠密库不可用`；状态行 `已保存地图 · 本机稠密库不可用，无法生成 3D`；save 可用 | 旧分支保留 |

## 2. 三态状态机（`uiState`）

`ST_START=0`（开始前）→ `ST_RUNNING=1`（采集中/回放中）→ `ST_DONE=2`（结束可保存）→ `ST_SAVING=3`（保存中/启动稠密）→ `onResume` 返回后 `ST_DONE`（已保存已启动）。子状态：回放结束后 `showDonePreparing("正在自动优化轨迹…（保存前）")` 仍为 `ST_DONE`，save 禁用；LoopOnline 完成 `showDone(...)` 恢复 save 可用。

- **开始前**：`showIdle` → `startBox VISIBLE`，`runBox/doneBox GONE`，`preview GONE` 且 cleared，`saveBtn disabled`；`label=选择输入源开始采集`。
- **开始/采集中**：`start()` 先 `stop()` 旧 run → 新 Run → `showRunning(...)`：`startBox GONE`，`runBox VISIBLE`（仅「停止」），`preview VISIBLE`，`saveBtn disabled`；`process()` 的 UI post 在 `ST_RUNNING` 时只更新 label 为“正在… 已采集 N 帧”，同时把 `stats/plan`（折叠内）和 preview 更新。
- **回放结束**：`replay()` 最后调用 `onlineLoopBeforeSave()`：
  - 开关开：`runOnUiThread(showDonePreparing)` → 快照/LoopOnline → `runOnUiThread(showDone(true/false))` → label = `已自动优化轨迹（4 回环）`（或 `回放完成，可保存并生成 3D`）；banner + 「保存并生成 3D」启用。
  - 开关关 / 帧数不足：`onlineLoopBeforeSave` 早退；replay 的 `post` 在仍为 `ST_RUNNING` 时 `showDone(false,0,null)`。
  - **使用 `runOnUiThread` 而非 `Run.post` 更新 online loop 的 done 状态**：若回放结束后 App 被短暂切后台（1–2s 优化期），仍能落到可保存状态；`Run.post` 仍用于 process/回放兜底（保持原 cancel 保护）。
- **用户停止**：`stop()` 只在 `uiState==ST_RUNNING` 时改 UI；若 `lastRun.tracked>0 && !traj.isEmpty()` → `showDoneResult("采集已停止，可保存已采集的帧", ..., save=true)`；否则 `showIdle("已停止 · 选择输入源开始采集")`；清 preview。若 `ST_DONE` 或 `ST_SAVING`，`stop()` 只取消/关闭 active，不改 UI（避免 `onPause` 启动 3D 时把已完成回放改成“已停止”或把保存中状态打回）。
- **保存**：`saveDense()` 顶部新增 **`uiState==ST_START||ST_RUNNING` 时拒绝**（toast `请先完成一次采集，再保存并生成 3D` + AppLog `save_dense blocked state=…`），原有 `r==null/tracked==0/traj.isEmpty()` guard 与 `r.onlineLoopBusy` guard 保留；只有 DONE/SAVING 可进入。进入后 `showSaving("正在保存地图并收尾关键帧…")`。
- **重新采集**：`retryBtn` → `resetToIdle()`：`stop()` 取消旧 run、`active/lastRun=null`、清 preview/统计、`showIdle("选择输入源开始采集")`；之后可再选回放/实时。
- **权限拒绝**：`onRequestPermissionsResult` else → `showIdle("未获相机权限，可使用双传感回放")`（原仅为 label 文案）。
- **异常 fail**：`Run.fail` → UI `stop()` 后，若 IDLE 则 `showIdle("采集失败 · …")`，否则 label 改 `采集中断 · …（可保存已采集部分）`（保留已采集帧可保存）。

## 3. 保留的全部 v25.2 逻辑（未改）

- `LoopOnline` 回放结束、保存前在线回环：`onlineLoopBeforeSave()` 完整保留（snapshot → `MapLoopPost` → `applyResult` → 回写 `Run.traj` 235 + `DenseKeyframeCapture` 38 → `onlineLoopApplied=true` → `summary("ONLINE_LOOP")` / AppLog）；所有 `ONLINE_LOOP_*` 日志不变。
- 保存时 `AutoLoop` 兜底逻辑：`r.onlineLoopApplied` 时 `LoopOnline.publishWorldLoop` + `WorldStore.sync` + `AUTOLOOP skip reason=already_applied_online_before_save`；否则 `AutoLoop.runForSavedMap`；`loopOut`/`loopTag` 语义保留（仅用户可见 tag 改为 `已自动优化轨迹（N 回环）` 用于 online 情况）。
- `buildStreamMap` 全部字段/`auto_loop` 标记/`map_points`/`trajectory`/`keyframes` 不变。
- 自动稠密：`OnDeviceDenseActivity` Intent extras `EXTRA_MAP_ID`/`EXTRA_AUTO=true`、`OnDeviceDense.isAvailable()` 检查、`kfSaved<2` 分支、`OnDeviceDenseActivity` 自动跳转不变。
- 回放/实时采集：`replay()` 239帧逻辑、`open()` Camera2/IMU、`process()`、`updateStream`、map3d 累积、关键帧 stride、`summary("FORWARD"/"RETURN"/"STOP")`、`Log F/PLAN/STATS`、`AppLog` 事件全部不变；`summary` 仍输出原字段。
- 线程/生命周期：`worker`/`io`/`ui`、`Run.post` 保护、`onPause→stop`、`onDestroy` 不变；仅 `stop()`/`onResume()` 的 UI 状态迁移新增（见 §2）。
- `AutoLoop.isEnabled/setEnabled` 同一 pref，默认 ON；高级选项开关仍改同一 key（`xunjing_v25/auto_loop_v25`）；新增 `AppLog auto_loop_toggle on=…`。
- 原字段 `label,stats,plan,preview,saveBtn,active,lastRun,uiState` 均保留（label 现在仅用户级状态，stats/plan 进折叠）。
- 「日志」仍 small；「返回」在顶部；不再有底部“返回”大按钮。
- 说明/边界只折叠：原“仅离线 DEMO/研究模式…” + 非米制/非实时高精度/非引擎内闭环/本机私有目录；技术详情含 `路径判定`、fused、gyro、elapsed、kf 等。
- 不存在“路径判定：无有效路径”在主界面：仅 `▸ 技术详情` 展开后可见（`plan` 仍在视图树，默认 GONE）。

## 4. 与旧 v25.2 的 UI 行为差异（验收注意）

1. 初始不再显示空预览黑框（`preview GONE`）；开始后 `VISIBLE`。
2. 初始/结束不再有“实时相机 / 双传感回放 / 停止”三个平级按钮：输入按钮仅开始前；「停止」仅采集中；「保存并生成 3D」仅结束态。
3. 旧 `label` 的“实时相机 · 跳过 drops / EuRoC 回放 / 人工折返 · 仅检验重访”技术行已迁移：`stats` 第一行 `阶段：…`；`label` 只显示用户级状态（正在…已采集 N 帧 / 已自动优化轨迹 / 采集完成等）。
4. `stop()` 不再无条件把 label 设为“已停止”；仅在 RUNNING 时有条件进入 DONE-idle。 `ST_DONE/ST_SAVING` 下 `onPause` 不再破坏已完成/保存中 UI。
5. `onResume` 若发现 `ST_SAVING`（从 3D 页返回）→ 标记“已保存 · 3D 生成已启动”，save 禁用。
6. 保存按钮平时只在 `doneBox` 可见；`saveBtn` 初始 disabled，`saveDense` 顶部增加 state guard；原 guard 保留。
7. `stats` 由单行变多行（阶段/跟踪/fused/深度/回环/丢帧/IMU/关键帧/耗时/质量），位于折叠内，不再截断路径判定。

## 5. 未改 / 边界

- 未改任何算法、JNI、偏好 key、Intent extras、DB/文件格式、日志事件名（只新增 `STREAM auto_loop_toggle`、`save_dense blocked`、`reset_to_idle`，不改旧事件）；未改 Core/WorldMap/WorldDetail/Semantic*/DenseKeyframeCapture/LoopOnline/WorldStore/build.gradle/Manifest/CMake/strings。
- 未跑 gradle assemble/install/AVD（lead 统一构建测试）；**未做 AVD 截图/真实点击验收**。纯 `javac` 仅证明编译通过，不证明布局/滚动/点击在真机上的视觉效果。
- UI 状态机为进程内字段；配置变更/进程重建会回到开始前（与旧 Activity 重建行为一致；未加 savedInstanceState）。
- 回放结束后若 App 在 online loop 期间被系统杀进程，同旧行为数据丢失（缓存/内存未保存）；不影响正常流程。
- 屏幕较窄/大字体下按钮文字可能换行（未在真机验证）；状态 3 含预览可能需向下滚动才能看到“重新采集”；横幅和主保存按钮位于预览下方/同一 doneBox 顶部。
- 所有旧诚实边界（非实时引擎内闭环、非米制、相对尺度、离线研究、不驱动设备、静态场景不保证跟踪）仍在“说明与限制”折叠中，未删除/弱化。

## 6. 编译检查

命令（对现有 release classes + android-35 android.jar + R.jar）：
```
javac -proc:none -source 8 -target 8 -encoding UTF-8 -cp "<classes>;<android.jar>;<R.jar>" \
  -d docs/v26/stream/compile_check UiFlow.java StreamActivity.java
```
结果：**EXIT 0**（仅 JDK `-source 8` 过时提示与既有 deprecation note）；`UiFlow` 由 lead 提供，已一起编入检查。日志见 `docs/v26/stream/compile_check.log`。
**未执行** gradle/AVD；lead 构建后请优先 AVD 验证：开始前截图 → 点「开始双传感回放（演示）」→ 采集中截图 → 等约 9s 回放结束+约 1–2s 优化 → 结束态截图（应为「已自动优化轨迹（4 回环）」+「保存并生成 3D」）→ 点保存 → `ONLINE_LOOP save_publish`、`AUTOLOOP skip`、`ONDEVICE done 38/38` → 返回 Stream 或直接 3D。另展开「高级选项」「技术详情」检查偏好/统计/路径判定。

## 7. AVD 验收要点（给 lead）

1. 初始：界面含 `第 2 步 · 采集建图`、`采集建图`、`选择输入源开始采集`、`开始双传感回放（演示）`、`开始实时相机采集`；**不含** `实时 VIO`、`路径判定：`、`保存 + 稠密`、`实时相机 双传感回放 停止` 平级三按钮；`技术详情`默认收起。
2. 点开始回放：`开始双传感回放（演示）`/`开始实时相机采集` 消失；`停止` 出现；状态行随帧变为 `正在回放… 已采集 N 帧`；预览可见；`保存并生成 3D` 不可见/不可点。
3. 回放完成（约 9s）+ 在线回环（约 1–2s）：出现 `采集完成！点下面保存并生成 3D`、`保存并生成 3D`、`重新采集`；状态行 `已自动优化轨迹（4 回环）`；`logcat` 仍 `ONLINE_LOOP_APPLIED … loops=4 traj_updated=235 kf_records_updated=38`。
4. 点 `保存并生成 3D`：状态行变 `正在保存地图并收尾关键帧…`→`已保存，正在打开 3D 结果…`；自动跳 `OnDeviceDenseActivity`；日志仍 `ONLINE_LOOP save_publish`、`AUTOLOOP skip reason=already_applied_online_before_save`、`ONDEVICE done … 38/38 V=16980 T=29115`。从 3D 返回 Stream：横幅 `已保存 · 3D 生成已启动`、`重新采集` 可点。
5. 点 `重新采集` → 回到初始；点 `▸ 高级选项` → 按钮文本 `自动回环优化（推荐）：已开启`，点一次变 `已关闭`（pref 变 false；`AppLog auto_loop_toggle on=false`），再点回 `已开启`；展开 `▸ 技术详情` 能看到多行技术统计和 `路径判定：…`；收起后主界面不显示。
6. 可另测：开始回放后立刻点 `停止` → 状态 `已停止采集，可保存已采集的 N 帧` + 横幅 `采集已停止，可保存已采集的帧`（不丢已采集帧）；或 `▸ 说明与限制` 能读到原边界。

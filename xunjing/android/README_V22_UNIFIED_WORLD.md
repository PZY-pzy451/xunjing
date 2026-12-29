# v22.0.0 / code31 — 统一 World 地图（基于 v21，旧 artifacts 冻结、未推 Git）

> **一句话**：把 v21 的 `mono_maps`（稀疏轨迹/点/关键帧/语义对象）+ `dense_maps`（本机稠密）+ 标注 + 人员观察 + 导航/回环 DEMO 收进统一 `World`：一张地图卡、一张地图页、2D 图层开关、点选信息卡、设为目标/加备注并持久化；旧文件零拷贝、不移动不改写。
>
> **实测设备**：`xj_api35_x` AVD（Android 15 / API35 / x86_64 / 2048MB / 1080×2340）。**仅 x86 AVD；arm64 / 物理 Mi8SE 未运行**；**API29 本轮未测**；真实人员检测未实测（YOLO 默认 OFF 保留，people 层为 `demo_fixture` 或 host 逻辑验证）；真实 world 的 nav/loop 未生成（仅 DEMO world/明确不可用）；标定未解决；非 SLAM/产品级。

## 1. 交付物 / 构建产物（源码已冻结）

| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v22.0.0-arm64.apk`（仅 `arm64-v8a`） | 162,755,837 | `00eae5c4123e67f6122e9efff22a6077f4d3402f8ccc758f3baafabe283887e6` |
| `xunjing-v22-x86_64.apk`（bench，versionName `22.0.0-x86_64-bench`） | 197,078,862 | `2c31b267eabf942cf33b957a19c22bc801614c255cbda1ab62275e7fe3976f77` |
| `xunjing-v22.0.0-arm64.zip`（arm64 APK + 本 README） | 见交付目录 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |

- 版本：`versionName=22.0.0`、`versionCode=31`（`output-metadata.json` 确认）；arm64 APK 仅含 `lib/arm64-v8a/`，bench APK 仅含 `lib/x86_64/`。
- 签名：release dev key，cert SHA-256 `6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707`（与 v21 同 key）。
- 构建：`--offline --no-daemon --max-workers=1 -Dorg.gradle.jvmargs=-Xmx1g -XX:MaxMetaspaceSize=384m`；先 `:app:assembleRelease -PbenchX86`（x86 bench），后 `:app:assembleRelease`（arm64，**无 clean task**，靠 AGP ABI 配置隔离；产物内仅 arm64 so）。
- 日志：`benchmark/v22-bench-build-final5.log`、`benchmark/v22-arm64-build-final.log`。旧 artifacts 未改。

### 1.1 关于最终 bench 与 API35 实测的诚实说明

API35 交互是在**连续多个 bench 构建**上完成的（每个修复后增量重装，同一份 AVD 数据）：

- `0c2d2aaf…`（197,078,863 B）：**最后一次安装到 AVD 的 bench**；API35 实测了内置 DEMO 详情（7 个图层按钮全可见、2D 稠密点 4,670 点加载完成、3D 入口打开 `Dense3DViewActivity`）。
- 更早的 `492c72a6…`、`b4fc83cf…`、`faab2057…`：实测统一卡（21=18+3）、真实 world 详情/点选/目标/备注/持久化/演示人员/最近看到/语义对象信息卡、导航与回环 DEMO 跳旧页、旧地图库/旧稠密库兼容、More 世界地图入口。
- 最终 bench `2c31b267…` 在 `0c2d2aaf…` 之后**只增加**了 host JVM 测出的 “dense-only orphan world 不被步骤 3 覆盖为 dense unavailable” 修复（`WorldStore.syncCore`）。**最终 bench 与最终 arm64 未再安装到 AVD**；该修复由最终 classes 的 JVM 测试验证。未在最终二进制上重跑完整 API35 流程。

## 2. 改了什么

### 2.1 核心 `WorldStore.java`（新增）
- 目录：`<external-files>/worlds/<world_id>/{world.json,annotations.json,people_tracks.json,loop.json,nav.json}`。
- `sync(ctx)` / `listWorlds(ctx)`：扫 `mono_maps` + `dense_maps` 按 ID 配对（`ondevice_<mapid>` / `meta.source_map_id|map_id` / `dense_maps/<mapid>` 目录 / `<mapid>`）；无 dense 的 sparse world 明确 `dense.status=unavailable`；dense-only map 也生成 world；旧目录不移动不改写（JVM 测试验证 map.json 字节不变）。
- 层字段：`sparse{status,mapid,keyframes,points,trajectory,objects,calibration_id,saved_ms,…}`；`dense{status ready/stale/unavailable,entryId,vertices,triangles,points,keyframes,generated_utc,ref_keyframes,ref_saved_ms,stale_reason}`；`semantics{objects}`；`people{count,observations,demo,demo_tracks}`；`annotations{goals,notes,total}`；`nav{available,source,asset,label}`；`loop{available,source,summary,loops,cost_before,cost_after,corrected_rows,…}`。
- **stale**：dense 关联后保存 sparse 快照（关键帧/轨迹/保存时间）；之后 sparse 关键帧/轨迹/保存时间变化即标 `stale`（并保持 stale，不静默回退 ready）；首次配对时若稠密生成时间早于 sparse 保存时间也标 stale；重新生成/注册后由 `onDenseRegistered` 刷新为 ready。
- **annotations API**：`addGoal/addNote/listAnnotations/updateNote/refreshCounts`；类型 `goal|note`，目标 kind `object|person|position|annotation`，字段 `id,type,target_kind,target_id,label,text,xyz,ts,target{}`；同目标 goal 去重更新，note 追加/可编辑；`annotations.json` 原子写、与 world 绑定。
- **people**：`stagePersonObservation(ctx,obs)`（内存暂存，`onMapSaved` 落盘）与 `stagePersonObservation(ctx,worldId,obs)`（直接落盘）；`mergeObservation` 最近邻关联（0.8 相对单位阈值，最多 160 点/轨迹，不混合 `demo_fixture`）；`addDemoPeopleFixture` 明确写 `source:"demo_fixture"`、`demo:true`、score 0、fixture 点标记（非真实检测）；`onMapSaved` / `onDenseRegistered` 回调；`onLoopCompleted` 回调。
- **DEMO worlds**：`demo_builtin_dense`（内置稠密，entryId `builtin:euroc_mh01_dense` 与旧 DenseMapStore 一致）、`demo_nearfield`（nav DEMO，asset `dense_nav_nearfield/nearfield_scene_safe_subarea.json`）、`demo_loop_host600`（离线回环结果摘要）。真实 world 的 nav/loop 没有就明确 unavailable，**不伪造**。
- **loop.json**：兼容 LoopClosureActivity 外层结果（`graph_cost_before/after,corrected_rows,…`）和已有导出 `loopclosure_cpp.json`（嵌套 `pose_graph.cost_before/after,gn_iterations,optimized`；`segment_alignment_to_ref0_scale`；corrected rows 由 `trajectory_tum.txt` 行数补齐）；`built_from:"export_result"` 与 `"activity_result"` 区分来源。

### 2.2 `WorldMapActivity.java`（统一地图库，主界面「地图库」入口）
- 每 World 一张卡：名称/时间、层 chips（`稀疏✓/—`、`稠密✓/过期/—`、`语义N`、`人员N`、`标注N`、`导航DEMO/—`、`回环DEMO/—`）、简短事实行。
- 点卡或「打开世界」→ `WorldDetailActivity`；稀疏有但无 dense/stale 时显示「生成稠密/重新生成稠密」→ `OnDeviceDenseActivity(EXTRA_MAP_ID, EXTRA_AUTO)`。
- 顶部保留「旧地图库（兼容）」「旧稠密库（兼容）」；`onResume` 刷新；真实 world 在前、DEMO 在后。
- 内置 DEMO world 每次刷新重建确定性的 `demo_fixture` 人员轨迹（明确标注，非真实检测）。

### 2.3 `WorldDetailActivity.java` + `World2DView.java`（新增）
- 顶部：世界名 + 层状态 + 简短说明（DEMO/过期原因/导航回环摘要）。
- 7 个图层开关 **两行全部可见**：轨迹 / 稀疏点 / 稠密点 / 语义对象 / 人员轨迹 / 标注目标 / 导航DEMO。
- Canvas 2D 俯视（X→/Z↓）：自动 fit 世界 bounds；双指缩放/拖动；轨迹折线；稀疏点≤4000 采样；稠密点≤5000 采样（后台加载，失败不影响其它层）；语义圆+类标签；人员 track 折线/时间点/`DEMO`标签；目标旗标；备注星标；导航 DEMO 角标；`重置视图`。
- 点选：触摸→世界 XY；在语义对象/人员轨迹点/标注/稀疏点/轨迹点中按屏幕像素距离取最近 hit；无命中→位置标注。信息卡展示类别/置信度(score,conf)/命中/点数/坐标/首次-最近时间/关联帧/来源（fixture 明确写非真实检测）；`设为目标`、`加备注`、备注命中时可`编辑备注`。
- 「最近看到」列表：人员 track（ID、hits、first→last、约距末位姿、最后位置、DEMO合成/真实观察）、语义对象简洁列表；点条目等同点选；首行 `演示人员（fixture）` 按钮可给当前 world 加入明确标注的 2 条合成轨迹。
- 桥接：`3D 视图`→Dense3DViewActivity（stale 时先确认旧稠密）；`生成稠密`→OnDeviceDenseActivity；DEMO 导航→`SpatialMapActivity(EXTRA_DENSE_NAV, EXTRA_DENSE_NAV_ASSET)`；DEMO 回环→`LoopClosureActivity`。
- 退出重进/返回再从地图库重开：标注与 people 从 `worlds/<id>/*.json` 重新加载，持久化保持。

### 2.4 入口与集成 hook
- `MonoSlamActivity`：底部「地图库」→ `WorldMapActivity`；More 顶部新增「● 世界地图 · 图层/标注/人员」卡片；旧入口卡片新增「旧地图库（兼容）」；`openLibrary()` 改跳统一页（回放中保护不变）。
- `MonoSlamActivity.associateObjects`：`en` 不区分大小写 == `person` 且 `poseValid` 时构造 `{ts_ns,frame,bbox,score,xyz,source:"yolo_person_observation"}` 调 `WorldStore.stagePersonObservation`（用当前 center/fallback）；`saveMapInternal` 保存后调 `WorldStore.onMapSaved`；`startReplay` 清 pending。**YOLO 默认 OFF 行为未改**（`yolo_enabled_v21` 默认 false 沿用 v21）。
- `OnDeviceDenseJob` 成功后 `WorldStore.onDenseRegistered(app,mapId,finalId)`；`StreamActivity.saveDense` 保存后 `onMapSaved`；`LoopClosureActivity.finishRun` 成功后 `WorldStore.onLoopCompleted`。**这三个 hook 在 v22 未在设备上重新触发**（编译通过；dense 配对由 sync 发现路径覆盖，loop 由已有导出覆盖）。
- `AndroidManifest.xml` 注册两个新 Activity（未导出）；`app/build.gradle` 升 22.0.0 / 31。

## 3. 实测（API35 AVD，x86_64；逐条有截图/XML/logcat）

**最终统一库**：`共 21 个世界 · 真实 18 · DEMO 3（真实在前）`。真实首位 `map_20261228_115803` 卡：`稀疏✓ 稠密✓ 语义1 人员0 标注0 导航— 回环—`，`关键帧 13 · 点 780 · 轨迹 113 · 对象 1`，`稠密 24681 顶点 / 41935 三角`；至少一张 sparse-only world 显示「生成稠密」。旧库入口打开后显示「已保存 18 张地图」。DEMO 3 张：内置稠密（42025V/70735T/42025P + 人员2 DEMO fixture）、近场导航 DEMO（导航DEMO chip）、回环 DEMO（回环DEMO chip）。

**真实 world `map_20261228_115803` 详情**（v22-03/14/17/19 等截图，较早 bench）：
- 详情加载：`WORLD_DETAIL_OPEN id=map_20261228_115803 demo=false`；`WORLD_SPARSE_LOADED poses=113 points=780 objects=1`；`WORLD_DENSE_2D sampled=4937 total=24681 ms=125`。
- 点选地图：命中稀疏点 #s475 → 信息卡 `稀疏地图点 / X -7.16 Y -7.60 Z 21.48`；`设为目标` 成功（标注 1）。后续语义对象通过「最近看到」条目点选：标题 `人 · Person`；信息卡 `语义物体 #1 · 来源：YOLO 3D 关联 / 置信度 0.60（score 0.67）· 命中 2 · 点 11 / X -7.49 Y -2.08 Z 18.52 / 首次 06-24 19:03:00 → 最近 06-24 19:03:02（帧 9–59）`；再 `设为目标`（目标 object #1，标注 2），`加备注` 输入 `shelfA-check` 保存（标注 3）。
- 持久化：返回统一库后首卡 chips 变 `人员2 标注3`，事实行注明 `人员为 demo_fixture（合成 UI 验收，非真实检测）`；重开详情状态 `稀疏 就绪 · 稠密 就绪 · 人员 2（演示） · 标注 3`。拉取 `annotations.json` 3 条（goal position / goal object 1 / note target annotation `ann_…_2` 文本 `shelfA-check`），`people_tracks.json` 2 条 `source=demo_fixture, hits=6, points=6`，`world.json.layers` 计数一致。logcat 有 `WORLD_GOAL_SET`、`WORLD_NOTE_SAVED`。
- 人员层：`演示人员（fixture）` 添加后日志 `WORLD_DEMO_PEOPLE … added=2 source=demo_fixture`；「最近看到」显示 2 条人员轨迹（6 hits、first→last、距末位姿约 23.75/29.66 相对单位、最后位置）与语义对象 1 个；点第一条 → 信息卡 `人员 demo-person-1 · DEMO 合成`，`来源：demo_fixture（合成 UI 验收轨迹，不是真实检测）`、`仅观察：不参与导航…`。

**DEMO / 桥接 / 兼容**（截图 + logcat）：
- 内置 DEMO：早期 bench 验证 `DENSE_3D_OPEN id=builtin:euroc_mh01_dense … V=42025 T=70735`（3D 视图确实打开）；最终 bench（0c2d2aaf…，API35 最后安装）验证 7 个图层按钮全部可见、`WORLD_DENSE_2D world=demo_builtin_dense entry=builtin:euroc_mh01_dense sampled=4670 total=42025 ms=219`，稠密点 + DEMO 人员轨迹同屏（截图 `v22-36-builtin-detail-final4.png`）。
- 近场导航 DEMO：详情 `稀疏 不可用 · 稠密 不可用 · DEMO`，`导航层：近场安全 ESDF（离线 DEMO）`；点「打开导航 DEMO（离线近场 ESDF）」→ `SpatialMapActivity`（顶部为近场 ESDF 页面，页面文案保留仅离线静态 DEMO/不驱动设备），返回正常。
- 回环 DEMO：标题 `回环优化 DEMO · host600（不是当前地图）`，摘要 `70 loops · cost 8.9947→4.2199 · 556 行 · GN 18 · 候选 2603 / 验证 267 · seg1 0.9358 / seg2 1.8776（离线 DEMO，非当前地图）`；数据来自设备已有 `loop_closure_export/loopclosure_result.json`（v17 老结果，`pose_graph.cost_before/after` 嵌套 + `trajectory_tum.txt` 556 行补齐；`built_from:"export_result"`）；`打开回环 DEMO（离线 host600）`→ `LoopClosureActivity` 打开并返回。**v22 没有在设备上重新点运行 LoopClosureActivity**（onLoopCompleted hook 仅编译）。
- 旧库：WorldMapActivity「旧地图库（兼容）」→ `MonoMapLibraryActivity`（`已保存 18 张地图`）；「旧稠密库（兼容）」→ `DenseMapActivity`（本机稠密 map 显示 24681V/41935T）。
- More：`More` 顶部出现「世界地图 · v22 统一 World / ● 世界地图 · 图层/标注/人员」；滚动后可见「旧地图库（兼容）」。主界面截图版本串 `v22.0.0-x86_64-bench`。
- 稳定：所收集 logcat 中未出现 `FATAL EXCEPTION` / `OutOfMemoryError`（stage3/4/5/8/9/10 日志）；**v22 PSS/meminfo 未采集**（时间盒，未在冻结后重开 AVD）。

## 4. Host JVM 测试（最终 classes，22/22 PASS）

- 位置：`scripts/hosttest/WorldStoreHostTest.java` + `hosttest-result.txt`；用下载的 `org.json:json:20231013` + `android.jar` 运行（`scripts/hosttest/json-20231013.jar`）。
- 覆盖：sync 建 world；sparse+dense 按 `ondevice_<mapid>`/`source_map_id`/目录名配对；dense-only world；sparse-only 无 dense；DEMO builtin（`builtin:euroc_mh01_dense`）与 nearfield nav 资产；原 `map.json` 字节 SHA 不变；annotations/people sidecar 计数；dense 关键帧 2→3 且保存时间更新后 `ready→stale` 并保持 stale；`mergeObservation` 最近邻 2 近 1 远 → `person-1 hits=2` + `person-2 hits=1`；不与 demo_fixture 混合；保留 ts_ns/frame/xyz/score。
- 结果：`HOST_RESULT pass=22 fail=0`（最终冻结源码编译后的 classes 上运行）。
- 这不是 Android instrumentation 测试；UI 坐标/hit-test/文件持久化以上述 AVD 截图、UI XML、拉取文件为准。`WorldStore.syncCore`、`mergeObservation` 直接跑在 host JVM；`writeJsonAtomic` 复用旧 `MonoMapStore` 的纯文件逻辑。

## 5. 未测 / 边界（必须随交付保留）

- **未测**：arm64/物理 Mi8SE 运行（只 clean 编译/打包）；API29（本轮未启动，AVD 因 Windows commit 不足未跑）；真实世界扫描/回放→自动保存→自动稠密→World `ready` 的 v22 回归（只在旧数据上 sync 自动配对）；`onDenseRegistered`/`onMapSaved`/`onLoopCompleted` 三个新 hook 的设备触发（编译通过；dense/loop 的 sync 发现路径已测）；真实 YOLO person 观察采集与 `people_tracks.json` 落盘（YOLO 默认 OFF，模拟器无真人；仅逻辑/合并单测 + 明确 `demo_fixture` UI）；真实流式/近场导航层写入真实 world、真实在线回环（真实 world 都显示导航—/回环—）；标定/尺度；PSS；Android 其他版本/分辨率/厂商 ROM；GT/ATE；上机性能结论。
- **仅 AVD 合成/旧数据**：真实 world 的 `map_20261228_115803` 语义对象/轨迹来自 v21 旧 EuRoC 回放遗留；人员为 demo_fixture；回环为 v17 旧 host600 导出结果。DEMO 层都带 `source=demo`，不冒充真实当前地图导航/回环。
- **零拷贝**：WorldStore 只新建 `worlds/` 索引，不物理迁移/不改大文件；旧文件若损坏（设备上 1 个空 map.json）该条被跳过；旧页面仍可用。
- **坐标**：2D 平面用世界 X（横）/Z（纵），Y 轴为相机向下；信息卡的 XYZ 为原值；坐标/距离都是单目相对单位（非米制）。“设为目标”仅保存标注，不绕过安全门控、不驱动设备、不自动进障碍/导航。
- 未推 Git；旧 artifacts/v21 未改；v8 仍推荐稳定，v14 标定冻结。

## 6. 证据索引（本目录）

- `preview/`：13 张精选预览（命名见下），`device-run/`：全部 v22 截图、UI XML、logcat、拉取的 `world_pull/`（`annotations.json`/`people_tracks.json`/`world.json`）、`loop.json.final`、`hosttest-result.txt`。
- 关键预览：`01_main_v22.png`、`02_world_library_21_18_3.png`、`03_real_world_object_info.png`、`04_real_world_note_saved.png`、`05_real_world_persisted_reopen.png`、`06_people_demo_recent.png`、`07_person_info_demo_fixture.png`、`08_demo_builtin_dense_7layers_final_bench.png`、`09_builtin_demo_3d_view.png`、`10_nearfield_nav_demo_bridge.png`、`11_loop_demo_summary_fixed.png`、`12_more_world_entry.png`、`13_legacy_mono_library.png`。
- `scripts/`：`v22_ui_lib.py`、`stage*.py`（可复现的 API35 操作/断言脚本）、`hosttest/`（Java 源码+结果）、`finalize_v22.py`（本交付打包脚本）。
- `source/`：新增 4 个 Java 文件全文 + 修改文件的当前版本/`v22_changed.patch`（`git diff --stat` 供复核）。
- `verification.json`：PASS 20 / FAIL 0 / NOT_TESTED 列表；`BUILD_INFO.json`、`EVIDENCE_INDEX.md`、`SHA256SUMS.txt`。

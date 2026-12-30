# v25-B 保存时自动回环检测 + 自动应用（AutoLoop）

**范围**：用户要求“在线回环自动应用”。本轮实现的是 **保存地图时自动回环检测并把修正写回当前地图**（“保存时自动回环应用”），**不是**实时/引擎内闭环；不把修正回灌实时跟踪，不冒充在线 SLAM。手动 `WorldDetail` 的「回环后处理（保存地图·离线实验）」按钮保持原样。

## 1. 改了什么（仅本任务写作用域）

| 文件 | 变更 |
|---|---|
| `xunjing/android/app/src/main/java/com/xunjing/slam/AutoLoop.java`（新） | Android façade：偏好 `auto_loop_v25`（`xunjing_v25` prefs，**默认 ON**，可在 Stream 页开关）；`runForSavedMap(ctx,mapId)`：在后台线程运行 `MapLoopPost.runOnSavedMap` → 调 `AutoLoopCore.applyResult` → 成功后 `WorldStore.sync(ctx)`（不改 WorldStore）；写 `worlds/<mapid>/loop.json`；日志 `AUTOLOOP start/done`。 |
| `AutoLoopCore.java`（新） | 纯 Java/org.json（无 Android import，可 host 实测）：解析 `maploop_result.json / corrected_keyframes.json / corrected_trajectory_tum.txt` → 校验全部位姿可匹配才动文件 → 备份 → 写回 → 套 `auto_loop` 标记 → 写 `loop_out/<mapid>/applied_map.json` 与 `worlds/<mapid>/loop.json`；异常**回滚**；无回环/未优化原图**字节不变**。 |
| `StreamActivity.java` | ①保存流程：`saveNewMap → finalizeToMap → WorldStore.onMapSaved` 之后、自动稠密之前调用 `AutoLoop.runForSavedMap`（无论 native dense 是否可用都会先做自动回环；关键帧<2 不跑）；②新增小按钮「**保存时自动回环：开/关**」（默认开）；③保存状态/Toast 显示 `自动回环已应用(N回环)` / `无可用回环(原图不变)` / `回环失败已回滚`；④日志 `AUTOLOOP` + `STREAM autoloop ...`。 |
| `MapLoopPost.java` | 仅 Javadoc 补充 v25 AutoLoop 调用关系；native 接口/行为未改。 |

**不改**：CMake、WorldStore、WorldDetailActivity、CoreActivity、AndroidManifest、build.gradle、其他 agent 文件。未运行 `gradle assemble`（lead 统一构建）；已用 `javac` 对 `AutoLoop.java/AutoLoopCore.java/StreamActivity.java/MapLoopPost.java` 针对现有 app classes + android-35 + org.json 编译通过（仅 deprecation 注记）。

## 2. 保存时自动回环流程（精确语义）

```
Stream 保存+稠密(io 线程)
  buildStreamMap → MonoMapStore.saveNewMap → DenseKeyframeCapture.finalizeToMap
  → WorldStore.onMapSaved
  → [kfSaved>=2] AutoLoop.runForSavedMap(ctx, id)       ← 新增，默认 ON
       pref off? → skip（不改图）
       MapLoopPost.runOnSavedMap(mapDir, loop_out/id, 70)   ← 现有 native 后处理
       AutoLoopCore.applyResult(mapDir, loop_out/id, worlds/id/loop.json):
         ok=false / accepted_loops<=0 / !optimized → 不改 map/dense；写 applied_map.json(unchanged=true) 与 loop.json(available=false,status=no_loops/failed)
         accepted_loops>0 && optimized:
            校验 TUM 每一行/每个 map keyframe/每个 dense keyframe 都有匹配，否则不写
            backup map.json → map.json.pre_loop；dense_keyframes.json → dense_keyframes.json.pre_loop（已有备份不覆盖）
            仅改 map.json trajectory[].Rwc/twc、keyframes[].Rwc/twc；dense_keyframes.json frames[].Rwc/twc
            其他字段（id/name/ts/frame/map_points/K/D/image_rel/calibration/stats...）保留；加 auto_loop 标记
            写 loop_out/id/applied_map.json (applied=true, unchanged=false, counts)
            写 worlds/id/loop.json (applied=true, available=true, source=maplocal_auto_v25, loops/cost/runtime/corrected_rows, applied_utc, note)
            写失败 → 从调用前内容回滚两个 JSON；loop.json/applied_map 记 rollback=true；原图可用
  → WorldStore.sync(ctx) 刷新 loop layer / dense stale（WorldStore 由别的 agent 改，不在此动）
  → OnDeviceDenseActivity 自动稠密（读已修正 map.json / dense_keyframes.json）
```

- **幂等**：若 map.json 已有 `auto_loop.applied=true`，再次 AutoLoop 直接 `skipped=true reason=already_applied`，不改任何文件/loop layer（手工按钮仍可对当前地图另行后处理输出）。
- **不改实时**：AutoLoop 只读文件、只写保存后的地图/侧车；`MonoVoEngine::process()`、实时轨迹、VIO 状态完全未改。`loop.json` 明确 `online_loop_closure=false, auto_applied_to_live=false, gt_used=false`。
- **备份恢复**：`map.json.pre_loop` / `dense_keyframes.json.pre_loop` 保留调用前原图；手工可复制恢复。
- **dense stale**：自动回环在稠密之前；若地图已有稠密，`WorldStore.sync` 按现有 stale 规则处理（本任务未改 WorldStore）。保存后启动的新稠密基于修正位姿。
- **无关键帧/无回环/失败**：原 map.json 与 dense_keyframes.json 字节不变；无回环时不生成 `.pre_loop`；写 `applied_map.json unchanged=true` 和 `loop.json applied=false/available=false`（no_loops/failed）。
- **命名**：中文“保存时自动回环（应用）”；代码/文档不写“实时在线闭环”。极限：只对**保存时已有足够关键帧/可检测回环**的新地图生效；无回访的纯前向地图 accepted_loops=0 → 不应用（设计内，不伪造）。

## 3. 写回细节（只改位姿，保留其他字段）

- **轨迹**：`corrected_trajectory_tum.txt`（TUM: `ts tx ty tz qx qy qz qw`，`R_wc` 由四元数转矩阵；已用 real40 的 corrected_keyframes 验证：TUM 行按帧顺序；四元数 9 位小数导致 R 分量差 ~5e-7、twc差≤1e-9）。`map.json.trajectory` 逐行按 `ts_ns→ts` 最近匹配（≤5ms），fallback 行号；120/120 real40 全匹配。**第0帧是 pose-graph gauge，修正后不变**，其余119帧变化。
- **map keyframes**（Stream 的 13 个抽样行）：按 `ts_ns` 匹配 TUM 轨迹行，更新 `Rwc/twc`；real40 13/13 匹配（12 个变化，第0帧不变）。
- **dense_keyframes**（40 帧）：按 `frame` 精确匹配 `corrected_keyframes.json.keyframes[].corrected_Rwc/corrected_twc`；40/40 匹配（39 个变化，第0帧不变）；`ts_ns/frame/image_rel/K/D/...` 保留。TUM 与 corrected_keyframes 一致性由 harness A10/A8 检查。
- 不一致（任一实体找不到匹配）→ `pose_match_incomplete/pose_match_failed`，**不备份不写图**（安全失败）。malformed JSON → 失败；apply 中异常（含注入的“map 写后失败”）→ 回滚。
- 写回后 map.json `auto_loop={schema,source,applied,loops,cost_before,cost_after,runtime_ms,corrected_rows,corrected_keyframes,backup_map,backup_dense_keyframes,applied_utc,note}`；`stats.auto_loop_applied=true`；dense_keyframes 同步 `auto_loop` 对象。

## 4. Host 实测（真实 AutoLoopCore.java，不是 Python 模拟）

- 输入：`xunjing/android/build-logs/v24-slam/fixtures/real40`（map.json 120 traj/13 kf + dense_keyframes 40 + keyframes/40图）与 `docs/v24/slam/evidence/real40`（真实 MapLoopPost 输出：10 loops, optimized, cost 0.149034624→0.03185522169, runtime1457.96ms）。
- 运行：`powershell -ExecutionPolicy Bypass -File docs\v25\loop\run_host_test.ps1` → **27 PASS / 0 FAIL**。证据 `docs/v25/loop/evidence/host/{host_test_result.json,host_test.log,script_run.log}`。
- 覆盖：
  - **apply**：`ok=true applied=true loops=10 optimized=true`；traj 120更新(119变化)、map kf 13更新(12变化)、dense KF 40(39变化)；第0帧保持；`map.json` SHA `b9c6094a…`→`0900481e…`；dense SHA `e127a300…`→`e9f61048…`；备份 `.pre_loop` SHA 与原文件一致；`name/id/map_points/calibration/ts/frame/image_rel/K/D/note` 等保留；row117 twc `0.191559,0.38874,0.034831`→`0.119894417,0.308028,0.067151069`；row30 与 corrected KF frame30一致（TUM舍入容差）；dense 40/40 与 corrected_keyframes 一致（1e-9）；map kf 13/13 对 TUM一致；`worlds/.../loop.json`：available/applied=true, source=maplocal_auto_v25, loops=10, online_loop_closure=false；`applied_map.json` applied=true unchanged=false。
  - **幂等**：第二次 `applyResult` → `skipped=true reason=already_applied`；map/dense/world loop/applied_map **字节不变**（仍有 applied loop layer）。
  - **rollback**：注入 `map.json` 写后异常 → `ok=false rollback=true unchanged=true reason=apply_exception_rolled_back`；map/dense **字节完全恢复为调用前**；备份保持原图；loop.json `applied=false available=false status=rollback`；applied_map rollback=true；随后正常重试成功应用（backup 仍是最初原图）。
  - **无回环**：用真实结果派生 `accepted_loops=0 optimized=false corrected_rows=0` → `unchanged=true reason=no_accepted_loops`；map/dense 字节不变；**不生成 `.pre_loop`**；loop.json applied=false available=false status=no_loops；applied_map unchanged=true。
- 手工按钮路径保持 v24；host 验证没读 GT；cost 是图优化代价，不是 ATE/米制。

## 5. AVD 测试步骤（lead 构建/install 后）

1. 构建含当前工作树的 v25 x86 bench → `adb install -r -g`；启动（Core）→ **采集建图 · VIO/IMU**。
2. Stream 页应看到按钮 **`保存时自动回环：开`**（点击可关/开；AppLog `AUTOLOOP pref auto_loop_v25=...`）。
3. 点 **双传感回放**，等回放结束（或到 RETURN）→ 点 **保存 + 稠密**。
4. 预期 logcat/AppLog：
   - `AUTOLOOP start map=map_YYYY... mode=save_time_auto ...`
   - `AUTOLOOP done map=map_YYYY... applied=true loops=10或11 optimized=true cost=... runtime_ms=... total_ms=... corrected_rows=120...`（Stream replay 120帧 forward 的 40 KF 应类似 real40：10/11 loops；若本次回放关键帧/轨迹不同，真实数字为准）
   - 随后 `ONDEVICE start ... map=map_YYYY...` / `ONDEVICE done ...`（稠密读取修正后 map）。
   - 若回放没有回访：`AUTOLOOP done ... applied=false loops=0 optimized=false unchanged=true reason=no_accepted_loops`；地图不写回。
5. `adb shell` 检查（新 map id 以日志为准）：
   ```
   files/mono_maps/<id>/map.json.pre_loop
   files/mono_maps/<id>/dense_keyframes.json.pre_loop
   files/mono_maps/<id>/map.json              # auto_loop.applied=true；trajectory 位姿已改
   files/mono_maps/<id>/dense_keyframes.json  # frames[].Rwc/twc 已改
   files/loop_out/<id>/{maploop_result.json,corrected_*,applied_map.json}
   files/worlds/<id>/loop.json                # applied=true, available=true, source=maplocal_auto_v25
   ```
   对比 `.pre_loop` 与当前 `trajectory[30].twc`（应变化；frame0 不变）。
6. 返回/刷新 WorldDetail：v25 由别的 agent 改 WorldDetail/WorldStore 显示 `applied`；旧版 WorldDetail 会显示 loop layer available（文案可能仍写 DEMO，由 lead/其他 agent 修）。手动「回环后处理」按钮仍可运行（不写回）。
7. 开关测试：点 `保存时自动回环：开` → `关`，再保存 → 日志 `AUTOLOOP skip map=... reason=pref_disabled`，map 保持原始未回环；不会写 loop.json。
8. 失败路径（可选）：不安装 native/push bad map 等；`AUTOLOOP done ... applied=false rollback=true`，原 map 字节不变。若无回环，`applied=false unchanged=true reason=no_accepted_loops` 且无 `.pre_loop`。

## 6. 未做 / 未验证 / 边界

- **未在 AVD/真机运行本任务代码**（按分工 AVD 由 lead 构建测试）；host 仅实测 AutoLoopCore 的 apply/rollback/no-loop/idempotent 与 AutoLoop 对 Stream 的接入编译；`AutoLoop.runForSavedMap` 的 Android 运行时（Context/prefs/WorldStore.sync/MapLoopPost JNI）由 lead AVD 验证。
- **不是实时在线闭环**：只在 Stream「保存+稠密」时运行；不改 `MonoVoEngine`、不回灌实时姿态与实时地图；没有周期后台快照/实时回环。
- 仅对含 `map.json + dense_keyframes.json + keyframes/*` 的保存地图；<=2 关键帧/无回访/全 forward 无环不应用（不伪造）。
- 只修 poses（trajectory/keyframes/dense_keyframes）；**map_points 不重算/不三角化重投影**；dense 若已存在由 WorldStore 重新 sync 判 stale（本任务不手改 dense 目录）；新稠密用修正位姿。
- TUM 双精度时间戳/四元数 9 位舍入：frame0 gauge 不变；R 与 corrected_keyframes 最大差 ~5e-7；误差与 GT 无关。
- `WorldDetail/WorldStore` 的 `applied` 展示与旧文案由别的 agent/lead 处理；本任务只写兼容 sidecar `worlds/<id>/loop.json`。
- 无 GT/米制/精度宣称；cost 下降不等于 ATE 提升；real40 host 的 GT 参考是 v24 外部评估，不是本 apply 的精度验证。
- 未测：真实长轨迹/仓库回访、多段 Sim3 应用、无回访真实 AVD 地图、存储满/并发保存、arm64/Mi8SE、API29。

## 7. 证据文件

- `docs/v25/loop/AutoLoopHostTest.java`、`run_host_test.ps1`
- `docs/v25/loop/evidence/host/{host_test_result.json,host_test.log,script_run.log}`；`work/apply|rollback|noloop/...`（原始/回环后 map、backup、world loop、applied_map；apply 后 work 目录保留供检查）
- 源码：`AutoLoop.java`、`AutoLoopCore.java`；修改 `StreamActivity.java`、`MapLoopPost.java`。
- 与 v24 手动路径对照：`docs/v24/slam/evidence/real40`、`docs/v24/slam/IKD_ONLINE_INTEGRATION_V24_1.md`（无关）。

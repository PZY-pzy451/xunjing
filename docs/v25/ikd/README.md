# v25-C — ikd-Tree 接入重定位候选决策 + 目标规划间隙门控

**任务**：task-85｜**日期**：2026-12-30（上午）｜基线 v24.1.0/code34（`d412e76`）
**范围**：把 ikd-Tree 从 v24.1 的“在线插入+kNN探针+统计”进一步用于**决策**：
1. **重定位候选决策**：用 `last_valid_pose.t` 在 `map_landmarks` 的 ikd-Tree 上 kNN，按 keyframe 关联 landmark 命中数排序，优先尝试空间邻近 KF；不足 `reloc_max_keyframes_try` 用旧“最近N”补；无 last pose/无命中/异常→旧顺序。
2. **目标规划间隙门控**：WorldDetail「设为目标」保存前，用当前 world 稀疏 `map_points` 的 ikd-Tree 查询目标附近半径 r；最近点 < r → 拒绝保存并提示；通过 → 保存 goal + annotation 写入 `plan_gate{...}`。**仅目标间隙门控，不是 A*/ESDF/安全导航。**

## 1. 重定位候选决策（A）

### 代码
- `xunjing/android/app/src/main/cpp/mono_vo/include/mono_vo_engine.h` + `xunjing/slam-research/mono_vo/include/mono_vo_engine.h`：
  - 新 config `bool enable_ikd_reloc_candidates = true;`
  - 新 per-frame stats `reloc_ikd_used / reloc_ikd_prior_kfs / reloc_ikd_landmarks / reloc_ikd_ms`
- `mono_vo_engine.cpp`（Android 副本 + research 副本同步）`attemptRelocalizationAgainst`：
  - 若 `enable_ikd_reloc_candidates && have_pose && finite(last_valid_pose.t)`：构建 `MonoVoIkdIndex`（map_landmarks 的有限 pw），`insertBatch`；以 `last_valid_pose.t` 为 query 做 kNN（k=min(N, max(64, try_n*12))）；邻域 landmark 集合 → 对每个 `map_keyframes[i].lm_idx` 统计命中 → 按 (hits desc, index desc) 排序，取前 try_n 个（hits>0）作为候选，`reloc_ikd_prior_kfs` 计数；不足用旧 `nkf-1-t` 最近序补齐。
  - `enable_ikd_reloc_candidates=false`：完全不构建 ikd，`cand_order` 就是旧 `nkf-1-t` 顺序（旧路径）；无 last pose/无 hits/异常也回退旧顺序。
  - stats 写入 `MonoVoFrameStats`。
- research include 增加 `mono_vo_ikd_index.h` 副本及 `xunjing/slam/{types.hpp,map/ikd_tree.hpp}`（header-only 依赖，未改研究 CMake）；CLI 新增 `--ikd-reloc 1|0`、CSV 新列 `reloc_ikd_used,reloc_ikd_prior_kfs,reloc_ikd_landmarks,reloc_ikd_ms`、run JSON `ikd_reloc_decisions{enabled,used_attempts,prior_kfs_sum,near_landmarks_sum,ikd_ms_total}`。

### Host A/B（EuRoC MH01，`--max-frames 600 --reloc 1 --skip-after 150 --skip-count 10`，WSL OpenCV4.2/Eigen，研究引擎重建）
| | `--ikd-reloc 0`（旧顺序） | `--ikd-reloc 1`（ikd候选） |
|---|---|---|
| reloc attempts / successes | **30 / 17** | **30 / 17** |
| pose_frames / resets | 570 / 2 | 570 / 2 |
| used_attempts / prior_kfs_sum | 0 / 0 | **30 / 250**（每 attempt 7–10 个空间优先 KF） |
| near landmarks (sum) | 0 | **3600**（每次120个） |
| ikd build+query total | 0 | **36.40 ms**（≈1.21ms/attempt） |
| trajectory | 570行 | 570行；与off **6行不同**（A*候选顺序确实影响选择，非仅统计） |

- **结论**：ikd 候选排序在本次 30 次重定位尝试中全部生效（prior KFs 7–10/10），**成功数 17/30 与旧路径相同，无降级/崩溃**；ikd 额外开销约 1.2ms/attempt。
- **诚实说明**：v19 历史报告的同配置为 27 次/15 成功、resets=1、pose_frames=572；本轮当前 research 引擎的 **off 基线本身就是 30/17、resets=2、570**（引擎版本/其它改动差异），因此不能把 17 vs 15 归因为 ikd；A/B 以同一重建二进制的 on/off 对比为准。
- 证据：`evidence/reloc_ikd_on/`、`evidence/reloc_ikd_off/`（`mono_vo_run.json`、`frames.csv`、`trajectory_tum.txt`、`run_log.txt`）。
- **Android 副本**：`g++ -fsyntax-only`（Android mono_vo include + third_party slam include + OpenCV4.2/Eigen）通过；**未单独跑 Android JNI/AVD**（lead 构建 v25 后可从 Stream `STATS` 的 `reloc_ikd_*` 观察）。研究副本 `mono_vo_cli` 完整构建/运行通过。

## 2. 目标规划间隙门控（B）

### JNI（`mono_slam_jni.cpp`）
```java
public final class IkdQueryNative {
  static { System.loadLibrary("mono_slam"); }
  public static native String nativeGoalGate(float[] xyz, float qx, float qy, float qz, float radius);
}
```
- `xyz` = 扁平稀疏 map_points `[x0,y0,z0,...]`（相对单位）；`(qx,qy,qz)`=目标；`radius`>0（相对单位）；<=0 skip。
- 原生：构建 `MonoVoIkdIndex`（insertBatch 全部有限点）→ `kNearest(goal, n)` 全量精确查询 → `nearest_dist=sqrt(dist2)`、`inside_count`（dist²≤r²）、`n_points`、`query_ms`、`pass = (nearest_dist >= radius)`（r<=0 时 skipped/pass）。
- 返回 JSON：`{ok,evaluated,skipped,pass,reason,nearest_dist,radius,inside_count,n_points,query_ms,method:"ikd_knn_goal_gap_gate",unit:"relative_unit"}`；拒绝 reason=`goal_too_close_to_ikd_obstacle`；无点→`no_sparse_map_points`（skipped）；异常→`ikd_gate_exception`（skipped，不阻塞用户保存）。
- 日志：`IKD_PLAN_GATE ok=true evaluated=true skipped=... pass=... nearest=... radius=... inside=... n=... query_ms=... (relative_unit; goal-gap gate only)`。

### Java（新 `IkdQueryNative.java` / `IkdPlanGate.java`）
- `IkdPlanGate.evaluateForWorld(ctx, worldId, gx,gy,gz)`（后台线程）：读 `WorldStore.loadWorld` → `layers.sparse.mapid` → `MonoMapStore.loadMap(mapid)` → `map_points` 扁平化（≤12000）→ extent 3D 对角线 → **radius = 2% × extent_diag**（`DEFAULT_RADIUS_FRACTION=0.02f`；相对单位，**非米制**）→ 调 `IkdQueryNative.nativeGoalGate`；无 sparse/无点/<3点 → skipped（pass=true，仍可保存，无门控证据）。
- `IkdPlanGate.isBlocked(gate)`：`ok && evaluated && !skipped && !pass`；`describe(gate)` 生成 `nearest/radius/inside/points/query_ms` 摘要。
- `IkdPlanGate.attachPlanGate(ctx, worldId, annotationId, gate)`：**不修改 WorldStore.java**；成功后读取 `worlds/<id>/annotations.json`，给对应 goal item 写 `plan_gate` 并原子写回（sidecar 附加）。
- annotation `plan_gate` 字段：`{ok, evaluated, skipped, pass, reason, nearest_dist, radius, inside_count, n_points, query_ms, unit:"relative_unit", radius_fraction:0.02, extent_diag, scheme:"xunjing.ikd_plan_gate.v1"}`。

### WorldDetail（`WorldDetailActivity.java`）
- `setTargetFromSelection()` 改为后台线程先做 ikd 门控；按钮临时禁用：
  - **拒绝**（`IkdPlanGate.isBlocked`）：不调用 `addGoal`、不保存目标；弹 `目标间隙不足（ikd 门控）` AlertDialog + toast「目标太近 ikd 障碍点：未保存；请换更开阔的位置重试」；logcat/AppLog `IKD_PLAN_GATE ok=false reason=goal_too_close_to_ikd_obstacle ...`；可立即重选位置。
  - **通过**：调用 `WorldStore.addGoal` 保存（行为同 v24），`attachPlanGate` 写 `plan_gate`，重载 annotations 并在信息卡显示 `nearest/radius/... → 通过`；toast「已设为目标（ikd间隙通过；仅保存标注，不驱动设备）」；日志 `IKD_PLAN_GATE ok=true pass=true nearest_dist=... radius=... n_points=... query_ms=...` 与 `WORLD_GOAL_SET ... plan_gate_ok=true ...`。
  - **skip**（无稀疏点/无 map_points/异常）：照常保存 goal，annotation 写 `plan_gate{ok:false,skipped:true,pass:true,reason:...}`；提示「已设为目标（ikd门控未执行：...）」。
- 另在回环后处理按钮附近新增 **「语义地图（实验）」** 小按钮 → `SemanticMapActivity` + `extra "world_id"`（lead 要求）。
- 信息卡对 goal 显示 `plan_gate` 摘要并注明“仅目标间隙门控，不是 A*/ESDF/安全导航”。

### Host 证据（`evidence/goal_gate_host_*.json`）
用**真实 map.json map_points** 复现同一逻辑（`MonoVoIkdIndex` kNN；相对单位；host 非 Android JNI）：
| map | points | extent_diag | radius(2%) | near (现有地图点) | far (开阔采样) |
|---|---:|---:|---:|---|---|
| map_20261229_110651 | 1565 | 68.47 | 1.369 | nearest **0.000**, inside **163**, **pass=false** (reason goal_too_close_to_ikd_obstacle) | nearest **33.416**, inside **0**, **pass=true** |
| map_20261229_110517 | 3215 | 228.80 | 4.576 | nearest **0.000**, inside **988**, **pass=false** | nearest **141.138**, inside **0**, **pass=true** |
- 单次 query 0.12–0.29ms（host）；radius 使用 2% extent，展示相对阈值可随地图尺度变化，非米制。

### AVD / 人工验证步骤（lead 构建 v25 后）
1. 使用**有稀疏 map_points 的真实 world**（如 `map_20261229_110651` 1565 点或 `map_20261229_110517` 3215 点）。**注意 `map_fb1` 的 `map_points=[]`（v23 fallback 测试地图）→ gate 会 skipped，不适用验证拒绝。**
2. Core→地图/结果→打开该 world→**点选一个稀疏点**（near 目标，nearest≈0）→「设为目标」：应弹「目标间隙不足（ikd 门控）」且**不新增 goal**；logcat 应见 `IKD_PLAN_GATE ok=false reason=goal_too_close_to_ikd_obstacle nearest_dist≈0 radius≈1.37(或4.58) ...`；AppLog `IKD_PLAN_GATE ok=false ...`；annotations.json 无新 goal。
3. **点选远离稀疏点的空地**（nearest ≥ r；可在 2D 地图边缘/稀疏点稀疏区点击；WorldDetail 对空白点击也会落位置）→「设为目标」：toast「已设为目标（ikd间隙通过…）」；`worlds/<id>/annotations.json` 新 goal 带 `plan_gate{ok:true,pass:true,nearest_dist,radius,n_points,inside_count,query_ms,unit:"relative_unit",radius_fraction:0.02,...}`；信息卡显示门控摘要；logcat `IKD_PLAN_GATE ok=true pass=true nearest_dist=...`；退出重进仍在。
4. 若用 0 map_points 地图：设目标应成功但 toast「ikd门控未执行：no_sparse_map_points」；annotation `plan_gate{ok:false,skipped:true,...}`。
5. 点「语义地图（实验）」→ SemanticMapActivity（extra world_id）。

### 未测/边界
- 本子任务**未自己 build/安装 APK**（lead 构建）；**Android JNI/WorldDetail UI 尚未 AVD 实跑**（仅 javac 检查：IkdQueryNative/IkdPlanGate/WorldDetailActivity 对旧 classes+R.jar+android.jar 编译通过，exit 0，仅 deprecation note）。JNI 符号/编译由 lead build 验证。
- **arm64/Mi8SE、API29 未测**。
- `goal_gate` 只是**稀疏点几何间隙门控**：稀疏地图点不是认证障碍物，未知/稠密障碍可不在稀疏点中；pass 不代表可通行/安全；无路径规划/A*/ESDF。**radius 是地图 3D 对角线 2% 的相对值，不是米制**；不用于导航/安全决策，仅作设目标时的提示/门控。
- 重定位候选仅影响 LOST/prior 时的 KF 排序；未改变 ORB/PnP/BA；历史 v19 15/27 未在本引擎 off 基线复现（30/17），不能跨二进制比较。
- Android 端 `reloc_ikd_*` 的 AVD 日志需 lead 在 v25 上观察（研究/Android 两份 engine 已同步）。

## 3. 证据文件
- `docs/v25/ikd/evidence/reloc_ikd_{on,off}/{mono_vo_run.json,frames.csv,trajectory_tum.txt,run_log.txt}`
- `docs/v25/ikd/evidence/goal_gate_host_110651.json`, `goal_gate_host_110517.json`
- `docs/v25/ikd/scripts/goal_gate_host_test.cpp`, `bin/goal_gate_host_test`
- `xunjing/slam-research/mono_vo/tools/mono_vo_cli.cpp`（--ikd-reloc / 新CSV/JSON字段）
- Java: `xunjing/android/app/src/main/java/com/xunjing/slam/IkdQueryNative.java`, `IkdPlanGate.java`, 修改 `WorldDetailActivity.java`
- C++: `mono_slam_jni.cpp`（nativeGoalGate）, 两个 engine 副本 + header。

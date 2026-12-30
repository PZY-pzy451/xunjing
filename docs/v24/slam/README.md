# v24-C：局部BA审计 + 当前保存地图回环/Sim3/PoseGraph + ikd-Tree 增量索引

> **v24.1 更新（2026-12-30 上午）**：本文件写的「ikd 未接主流程」是 v24.0.0 状态。v24.1.0/code34 已把 `MonoVoIkdIndex` 真正接入 `mono_slam_jni.cpp` 每帧 `nativeProcess`：真实 map3d 新点增量插入 + kNN(k=8) 探针 + `nativeSlamStatsJson` 输出（API35 AVD 239帧回放：active=3215/inserted=3215/knn_q=235）。仍不用于重定位/规划决策。详见 [IKD_ONLINE_INTEGRATION_V24_1.md](IKD_ONLINE_INTEGRATION_V24_1.md)。

**子任务：** task-81（slam-v24）。**状态：** 局部BA代码审计+host实测；保存地图后处理回环（host验证+JNI/Java facade，真实40KF EuRoC GT 改善）；ikd-Tree 增量索引独立host测试（**未接主流程**）。
**边界：** 本子任务**没有**修改 `CMakeLists.txt` / `StreamActivity.java` / `AndroidManifest.xml` / `build.gradle` / `dense_ondevice`；没有推 Git、没有重建 APK（v24 集成/打包由 lead 做）。**没有**在线回环、没有把修正回灌实时轨迹；没有在 AVD/物理手机运行本子任务新增 JNI；arm64 未测试。

> 证据目录：`docs/v24/slam/evidence/`（与 `xunjing/android/build-logs/v24-slam/` 同步）。脚本：`docs/v24/slam/scripts/`。

---

## 1. 局部 BA：审计结论 + 证据

### 1.1 代码审计（Stream flags=19 是否真的启用？）

**结论：是，flags=19 确实启用了 local BA、ORB relocalization、online feedback；且 BA 在 `MonoVoEngine` 跟踪主循环内真实触发并输出统计。** 但注意 v24 最终是否有别的 Activity 覆盖 flags，需要 lead 在最终 APK 里检查；本审计针对 `StreamActivity` 的现有调用。

| 位置 | 事实 |
|---|---|
| `StreamActivity.java:250` | `engine=new MonoSlamEngine(w,h,c,live?0:1,19);`（live 与 replay 都是 19） |
| `StreamActivity.java:235` | `if(engine!=null){Log.i(TAG,"STATS "+engine.slamStatsJson());engine.close();engine=null;}` — Stream 结束/释放时输出完整 stats JSON |
| `flag` 含义 | 19 = 16 + 2 + 1：bit0=local BA、bit1=reloc、bit4=online feedback |
| `mono_slam_jni.cpp:146` | `c.enable_online_feedback = (slamFlags & 16) != 0;` |
| `mono_slam_jni.cpp:147-152` | `if (slamFlags & 1) { c.enable_local_ba = true; c.ba_window_frames=16; c.ba_every_n_frames=4; c.ba_max_iterations=3; }` |
| `mono_slam_jni.cpp:153-159` | `if (slamFlags & 2) { c.enable_relocalization = true; reloc_orb_features=600; reloc_max_keyframes_try=5; reloc_keyframe_max=20; reloc_keyframe_every_frames=8; }` |
| `mono_slam_jni.cpp:166-172` | 只有 `slamFlags & 8`（BUILD/SAVE）或 `& 4`（LOAD PRIOR）才会 `enable_local_ba=false`；19 两者都不含 → **不会再被关掉** |
| `mono_slam_jni.cpp:240,247-250` | `makeConfig` → `SLAMV2_CONFIG ba=%d (w%d/e%d/i%d) reloc=%d ...` 日志（engine create 时） |
| `mono_vo_engine.cpp:2608-2645` | tracking 分支内 `if (I.cfg.enable_local_ba)`：收集 BA observations → `pushBaFrame` → 每 `ba_every_n_frames` 帧且窗口≥3 调 `runLocalBa()`（941 行实现）→ 用 `ba_win.back().pose` 作为当前帧优化后位姿 |
| `mono_vo_engine.cpp:1709-1719,1778` | 每帧输出 `local_ba_ran/ba_iterations/ba_poses/ba_landmarks/ba_observations/ba_cost_before/after/ba_ms` 与累计 `local_ba_runs_total/local_ba_ms_total` |
| `mono_slam_jni.cpp:422-446` | `nativeSlamStatsJson` 输出上述字段；`MonoSlamEngine.slamStatsJson()` 暴露 |

**因此 Stream 路径不是“只编译未生效”**：flags=19 → JNI 配置 BA 为 **w16 / every4 / iters3**（轻量），引擎每 4 帧跑一次。`relocalization` 也启用（ORB600/try5/DB20/every8）。**online feedback bit4** 也与 v21 一致（用于旧关键帧反馈）。

### 1.2 Host 实测证据（BA 真的执行并计费）

WSL，EuRoC MH01 `mav0`，`mono_vo_cli`（与 Android `MonoVoEngine` 同一 C++ 引擎）：

| 运行 | 参数 | 结果 |
|---|---|---|
| **`ba_audit_w16`**（对齐 Stream flags=19 的 BA 配置） | 600 frames，`--slam-v2 --local-ba 1 --reloc 1 --ba-window 16 --ba-every 4 --ba-iters 3` | `local_ba_enabled=true`；**local_ba_runs=136**；`local_ba_total_ms=1158.586`；`mean=8.519ms`；pose_frames=585/600；`wall=29.29s`；reloc attempts33/success22；keyframes 40 |
| `ba_audit`（`--slam-v2` 默认较重配置） | 300 frames，w24/e2/i4 | `local_ba_runs=143`，`local_ba_total_ms=3622.07`，mean25.33ms；wall17.15s；证明 BA 在非轻量配置下也可运行 |
| v19 已有 `results_slam/euroc_600_ba_w16_e4` | 600 frames | 126 runs / 1145.33ms / mean9.09ms（与上面一致量级） |

- 证据：`docs/v24/slam/evidence/ba/ba_audit_w16__mono_vo_run.json`、`ba_audit_w24__mono_vo_run.json`；原始 `xunjing/android/build-logs/v24-slam/ba_audit_w16/`。
- **重要区别：** host CLI 的 reloc 参数（默认 ORB1000/try10/DB40/every6）与 JNI flags=19 的 reloc 配置（ORB600/try5/DB20/every8）不同；**BA 的 w16/e4/i3 与 flags=19 完全一致**。本证据证明 BA 代码真实运行；**不是 Android/Stream 实际日志**。
- **AVD 端尚未由本子任务采集**（lead 的 AVD 正在使用；不抢）。lead 在最终 v24 bench 跑 Stream 回放时，请抓：
  - 启动 Stream 后 `SLAMV2_CONFIG ba=1 (w16/e4/i3) reloc=1 (orb600/try5/db20/every8)`；
  - 结束时 `STATS {...}`（logcat/TAG 或 AppLog）：看 `local_ba_runs_total>0`、`local_ba_ran`、`ba_iterations`、`ba_cost_before/after`、`local_ba_ms_total`；期望约每4帧一次（replay 120帧 ≈30次；按 tracking 帧数而定）。
  - 若 `SLAMV2_CONFIG ba=0`，则说明 lead 最终代码把 flags 覆盖/改了（本子任务未改 StreamActivity）。

### 1.3 BA 的已知风险/未做
- flags=19 的 online feedback 与 BA 同时启用；host CLI 没有 online feedback 位，因此 BA 与 feedback 同开的交互未在 host 等价复现；AVD 实测需确认无异常。
- 未做 BA 精度 GT 对比（v20 已有前向融合 SE3 29.92mm/Sim3 19.14mm 等，可作历史参考；本子任务只证明 BA 开着且执行）。
- 未改 BA 数学/阈值；未做 BA 显式开关 UI。

---

## 2. 当前保存地图的后处理回环 + Sim3 + 6-DoF PoseGraph

### 2.1 目标与诚实定位
- 输入是**一张已保存地图**：`map.json`（trajectory/keyframes/map_points…）+ `dense_keyframes.json`（每KF的 `Rwc/twc/K/D/image_rel`，可选 `segment_id`）+ `keyframes/` 图片（或 map 目录内对应 `image_rel`）。
- **不是** v17 的 host600 `loop_db.bin` 离线 DEMO 路径；**不依赖** `loop_db.bin`/`frames.csv`/`calib_used.json`。
- **POST-PROCESSING ONLY**：不进入 `MonoVoEngine::process()`，不回灌当前实时跟踪，不改活地图；输出 corrected 文件供 World 层/离线评估，不自动应用。
- **GT 不进算法**；无米制；跨段 Sim3 是估计的相对尺度，不是标定。
- **真实 40KF 记录是 EuRoC MH01 120帧前向 clip**（没有 warehouse 回访）；在空间回访门控后找到 10 个**非相邻空间回访**，是真实的“回到旧位置”约束（见2.3）。并非所有 forward-only 地图都有回环：若无满足门控的配对 → **0 loop，corrected==original，optimized=false**（不伪造）。

### 2.2 算法（`mono_vo_map_loop.h`，header-only；未改 CMake）
1. 读取 `map.json` + `dense_keyframes.json`，取 KFs（按 frame 排序；支持 `segment_id`/`seg`；无则 0）。图片缺失即报明确错误。
2. ORB（1200，HARRIS，31×18）提特征；候选对：`frame gap ≥ min_frame_gap(default70)`、同段 `kf index gap ≥ 8`。
3. **同段空间回访门控**（v24 关键修正）：同段 pair 必须
   - `path_len ≥ 3.5 × median_kf_step`
   - `direct_dist ≤ 3.0 × median_kf_step`
   - `path_len ≥ 1.8 × direct_dist`
   否则不计候选（`revisit_gate_rejected` 记录数量）。目的：排除“前向走远了但视野仍重叠”的非回访 pair——本子任务实测这种 pair 加入 loop 会**恶化**GT（见2.4）。
4. 对旧 KF（old）用**时间邻居 KF（默认 index ±6，~18帧）**的已知位姿三角化局部 3D 种子：ORB ratio-test → `undistortPoints` → 两射线闭式三角化（与 v23 dense fallback 相同公式，但这里是旧KF+6KF邻域，基线更大、深度更可观测）→ 视差≥0.8°、深度0.05–200、上限360点。
5. 旧 KF 与新 KF ORB ratio-test 匹配 → 旧KF局部3D ↔ 新KF像素 → `solvePnPRansac`（K,D；500 iters/4px/0.999）+ `solvePnPRefineLM` → 重投影 RMS ≤2.5px、inliers ≥18、inlier_ratio ≥0.30。`T_pnp` = 新 KF 在旧段世界的 `T_wc`。
6. 每个 `(new KF, old segment)` 取最优（inliers优先，rms次之）。
7. **跨段 Sim3**：对每个跨段 loop 组，用 camera centres 做 Umeyama（`src=新段T_new的中心`, `dst=T_pnp中心`）→ `S: new_seg → old_seg`；一次残差剔除；BFS 组合到参考段，得到每段 `scale_to_ref0`。同段 loops 不参与 Sim3。
8. **6-DoF pose graph GN**：节点=KFs（节点0固定 gauge）；odom边=同段相邻KF（gap≤36帧，measurement=`inv(T0[a])*T0[b]`）；loop边=`T_pnp` 映射到参考系后的 unary measurement（权重 `min(2, inliers/30)`）；Huber δ=0.25；numeric Jacobians；damping=1e-2；backtracking line search；最多18 iter。输出 `cost_before/after`、`gn_iterations`。
9. 修正传播：轨迹每行取同段最近 KF：`Tc = Topt[k] * inv(Tk_orig) * Torig_row`；输出 `corrected_trajectory_tum.txt`；同时输出全部 KF 的 `corrected_keyframes.json`（orig/corrected Rwc/twc/delta）。`sim3Apply` 后的 `T0` 起点。
10. 输出 `maploop_result.json`（`schema:xunjing.maploop.v1`，`online_loop_closure:false`, `auto_applied_to_live:false`, `gt_used:false`）。

**重要数值发现（诚实记录）：** 最初用**相邻 KF（index±1）**做局部3D种子时，40KF 找到16个loop，GT Sim3 RMSE **16.13→18.24mm（变差）**；原因是相邻基线约0.45 VO units 对深度约束弱、PnP平移偏差大。改成 **index±6 KF（~18帧，基线~2.7 units）** 后，accepted=10，GT **16.13→14.01mm（改善）**。脚本保留两种运行日志；最终默认 `local_neighbor_kf_gap=6`。这说明“有 loop 约束≠一定变准”，评价必须看外部 GT。

### 2.3 真实 40KF 结果（real40：`map_20261229_110651` + assets 帧；host）

- 数据：`dense_keyframes.json` 40 KF（frame 0,3,…117）；`map.json` 120 trajectory；用 `mono/replay_euroc_mh01/frame_%03d.jpg` 补图（`make_map_loop_fixture.py`）。
- 运行：`min_frame_gap=70`，默认同段回访门控+跨段；**1,458ms**（OpenCV4.2 host）。
- 结果（`evidence/real40/maploop_result.json`）：
  - keyframes 40 / segments 1；candidate_pairs **95**；revisit_gate_rejected **41**；verified_pairs **22**；accepted_loops **10**；optimized **true**；nodes40/odom39/loop10；GN **8** iter；
  - cost **0.149034624 → 0.031855222**；
  - corrected_rows **120**，corrected_keyframes **40**；
  - 10 loops 全部 old frame 0..30 → new 72..117（空间回访），inliers约 128–263，rms约1.0–1.6px（详见 JSON）。
- **外部 GT（仅评估，不参与算法）**：EuRoC MH01 `state_groundtruth_estimate0`（body position），98/120 行落在 GT 时间范围内；原/修正各自拟合 posthoc Sim3：

| | ATE RMSE | median | max | Sim3 scale (m/unit) |
|---|---:|---:|---:|---:|
| original | **16.130 mm** | 12.828 mm | 29.017 mm | 0.157536 |
| corrected | **14.011 mm** | 11.746 mm | 26.397 mm | 0.157321 |

  - **RMSE −2.119 mm（−13.1%）**；mean correction 0.079 VO units。
  - 限制：只有120帧前向 clip；GT body 与相机中心杠杆臂未建模；Sim3 是 posthoc；**不构成仓库场景/在线/米制 ATE声明**。**GT 仅用于 eval**（`evaluate_map_loop.py`）。
- 证据：`evidence/real40/{maploop_result.json,corrected_keyframes.json,corrected_trajectory_tum.txt,run.log}`、`evidence/maploop_eval.json`。

### 2.4 合成 revisit 测试（Sim3 + 跨段，**非真实回环声明**）

`make_map_loop_fixture.py` 生成：seg0=原40KF；seg1=反向重放40KF（复用真实图像/位姿，frame 120..237），`twc *= scale`（1.0 / 1.10）模拟跨段尺度漂移。**标注 synthetic；不是真实采集回环/ATE**。

`allow_same_segment=0`（纯跨段）：
| 场景 | 预期 seg1→ref scale | 估计 | loops(cross) | cost before→after | GN | 输出 |
|---|---:|---:|---:|---|---:|---|
| same scale | 1.000000 | **0.985597**（−1.44%） | 40 | 7.624285→0.249206 | 4 | 80KF；forward 不变；return center err mean 0→0.11086 |
| scale 1.10 | 0.909091 | **0.895997**（−1.44%） | 40 | 7.624285→0.249206 | 4 | forward 不变；return err mean 0.09039→0.11086 |

- **结论**：跨段 Sim3 能估出方向正确、约1.4%偏低的尺度，pose-graph cost 大降；但**对合成 GT 的位姿误差没有改善（反而略差）**，说明当前 loop PnP/scale 仍有偏差；**不能宣称跨段修正已提升精度**。真实40KF的 GT 改善是当前唯一正结果；合成测试只证明 Sim3/posegraph 数值路径可运行、尺度近似可恢复。若把同段 loop 也放开（allow_same_segment=1），合成场景出现 10 个同段 loop，会进一步引入前向修正（见上一版日志）——所以默认真实场景允许同段，但由回访门控拒绝前向非回访 pair；跨段测试用 `allow_same_segment=0`。
- 证据：`evidence/revisit/*maploop_result.json`、`evidence/revisit/*run.log`、`evidence/maploop_eval.json`。

### 2.5 API / 如何触发

**C++（header-only）：** `mono_vo_map_loop.h`
```cpp
#include "mono_vo_map_loop.h"
xunjing::mono_vo::MonoVoMapLoopOptions opt;   // defaults: optimize, min_frame_gap=70, ...
opt.min_frame_gap = 70;
xunjing::mono_vo::MonoVoMapLoopResult res; std::string err;
bool ok = xunjing::mono_vo::monoVoRunMapLoopPostprocess(mapDir, outDir, opt, &res, &err);
```
**JNI（已加到 `loop_closure_jni.cpp`；`nativeVersion` 已更新）：**
```java
// LoopClosureNative.java
public static native String nativeRunMapLoopClosure(String mapDir, String outDir, int minFrameGap);
```
```java
String js = com.xunjing.slam.MapLoopPost.runOnSavedMap(mapDir, outDir);       // default gap70
String js = com.xunjing.slam.MapLoopPost.runOnSavedMap(mapDir, outDir, 70);   // custom gap
```
- `MapLoopPost` 是新增纯 Java facade（无 UI；需在后台线程调用）；没有改 `StreamActivity` / Manifest / gradle。
- **触发前提**：`mapDir` 需有 `map.json`、`dense_keyframes.json`、对应 `image_rel` 图片（通常再准备 `keyframes/` 文件夹；当前 app 的 `mono_maps/<id>/` 只有 map/dense 的 JSON+keyframes 目录；实际记录需确认图片已在 `keyframes/`；record artifact 需要从 app assets 补图）。`outDir` 不要指向 live map 目录。
- 输出：`maploop_result.json`、`corrected_trajectory_tum.txt`、`corrected_keyframes.json`。JNI 返回 `maploop_result.json` 文本；失败返回 `{"ok":false,"error":...}`。
- JNI 失败/边界：缺图/缺K/缺Rwc → 明确 error；无回访 → ok=true, accepted_loops=0, optimized=false, cost_before=after, corrected=original。
- **未接任何 UI**；lead 若要加按钮，建议在离线诊断页/WorldDetail 的“诊断/回环后处理”区域，调用放后台线程；不要把 corrected 自动写回 live map。**没有修改实时轨迹**。

### 2.6 风险 / 未做
- **无在线闭环**：不改 live tracking/Stream；不是“当前地图实时回环”。
- **跨段 Sim3 精度未达可用**：合成 revisit 显示尺度偏1.4%、位姿误差未改善；只有真实40KF同段10个回访约束得到 GT 改善。需要更好的局部3D/PnP（全局点、多视BA）或与 v17 的 loop_db 管线结合后再宣称跨段精度。
- **回访门控依赖轨迹**：纯旋转/极小移动/尺度异常场景需调参；`min_frame_gap=70` 默认；无回访即0 loop。
- 真机/AVD 未跑本 API；JNI 仅 NDK `-fsyntax-only` 通过；APK 未重编；arm64 未运行；耗时 host only（OpenCV4.2 host ~1.5s real40；Android 慢可能数秒）。
- 对 `map.json` 里没有 `dense_keyframes.json` 的旧地图不可用（当前需要KF图片/位姿）。
- 轨迹只用 map.json trajectory 行；合成 revisit 的 return 没有 trajectory行，因此 corrected trajectory 只含前120行（corrected_keyframes 含80个）；这是 fixture 设计，真实 revisit 地图需有对应 trajectory 行。

---

## 3. ikd-Tree 增量索引（可选新路径，未接主流程）

- 新 header：`mono_vo/include/mono_vo_ikd_index.h`（`MonoVoIkdIndex`，基于现有 `third_party/slam/include/xunjing/slam/map/ikd_tree.hpp`）。提供 `insert`、`insertBatch`、`eraseById`、`kNearest`、`radiusSearch`（kNN全量+过滤的精确参考实现）、`stats/validate`；**不线程安全**（同 ikd-Tree）；**未接入** `MonoVoEngine` / Stream / map loop / ESDF，旧地图不动。
- Host test：`ikd_incremental_test.cpp`（`run_ikd_test.sh`；`evidence/ikd/result.json`）：
  - **真实 map points 1565**：insert **0.396 ms**；200 次 kNN(k=8) **11.818 ms**；结果与 brute force 完全一致；`validate=true`；active1565；height15。
  - **合成 8000**：按250增量插入6批总 **2.494 ms**；600次 kNN(k=10) **219.0 ms**（~0.365ms/query）；与 brute force 完全一致；`validate=true`；初始 rebuilds=1066（随机点+alpha0.75，重建偏多，值得后续调 alpha/批量建树）。
  - 擦除1200（lazy）1.027ms；再增量插入600 **0.171ms**；擦除+插入后 600次kNN **198.5ms**，仍完全一致；stored_nodes7782、deleted_points382、active7400、height19、rebuilds1896（balance1182/deleted714）。
  - 30次 radius 查询（r=2.0..4.9）共3733结果，与 brute force 完全一致。
- 结论：ikd-tree 增量 insert/erase/kNN/radius 数值正确、开销可接受；**仅 host 验证，未接 Android/主流程**；接入前需处理 thread-safety、id 映射（ikd id≠map point id）、以及 radius 专用剪枝。

---

## 4. 文件/集成清单（给 lead）

**本子任务新增/修改（仅这些属于 v24-C；其他 working tree 变更来自别人）：**
- 新增 `xunjing/android/app/src/main/cpp/mono_vo/include/mono_vo_map_loop.h`（header-only 回环/Sim3/posegraph；含 `mini_json` 依赖）
- 新增 `.../mono_vo/include/mini_json.hpp`（从 dense_ondevice 复制，仅解析；无新依赖）
- 新增 `.../mono_vo/include/mono_vo_ikd_index.h`（可选 ikd 包装）
- 修改 `.../cpp/loop_closure_jni.cpp`（include + `nativeRunMapLoopClosure` + version）
- 修改 `.../java/com/xunjing/slam/LoopClosureNative.java`（native 声明/注释）
- 新增 `.../java/com/xunjing/slam/MapLoopPost.java`（Java facade）
- `docs/v24/slam/{README.md,verification.json,scripts/*,evidence/*}`（本目录）
- **未改** CMakeLists / StreamActivity / AndroidManifest / build.gradle / dense_ondevice。

**Lead 需做：**
1. 重新构建 native（`libmono_slam` + APK）：CMake 已包含 `loop_closure_jni.cpp` 和 `mono_vo/include`、OpenCV features2d/calib3d/Eigen、现有 `mono_vo_loop_closure.cpp`；header-only 无需 CMake 加源。**若最终 APK 未重建，`MapLoopPost` 会 `UnsatisfiedLinkError`**（native 方法不存在）。
2. 如需 UI：在离线/诊断页加“回环后处理（仅保存地图）”按钮，后台线程 `MapLoopPost.runOnSavedMap(mapDir,outDir)`；显示 accepted/cost/loops/GT 不自动应用；建议 outDir 放 cache 或 export 子目录。
3. AVD 抓 Stream 的 `SLAMV2_CONFIG ba=1 (w16/e4/i3)` 和 `STATS local_ba_runs_total>0`（本子任务未抢 AVD）。
4. 若要用 ikd：把 `mono_vo_ikd_index.h` include 到目标模块；当前未接任何生产路径。
5. 若要把 corrected 轨迹用于 World/评测：由 lead 决定，不要写回实时/旧 map（需要显式新文件/新版本号）。

**复现命令：**
```powershell
# fixture
python docs/v24/slam/scripts/make_map_loop_fixture.py --record <record> --assets <app assets mono/replay_euroc_mh01> --out-root xunjing/android/build-logs/v24-slam/fixtures
wsl -d Codex-Calib-Noetic-20261109 -- bash /mnt/d/视觉仓储/docs/v24/slam/scripts/build_host_test.sh
wsl -d Codex-Calib-Noetic-20261109 -- bash /mnt/d/视觉仓储/docs/v24/slam/scripts/run_all_fixtures.sh
python docs/v24/slam/scripts/evaluate_map_loop.py --record ... --gt ... --out-root xunjing/android/build-logs/v24-slam/out --out-json xunjing/android/build-logs/v24-slam/out/maploop_eval.json
# BA audit
wsl ... run_ba_audit_w16.sh
# ikd
wsl ... run_ikd_test.sh
```

**诚实结论：** ①局部BA在 Stream flags=19 路径**确实配置启用且引擎执行**（代码审计 + host w16/e4/i3 136次/600帧）；AVD 的 `STATS` 待 lead 最终包抓取。②保存地图后处理回环：**host 真实40KF 10个空间回访约束使 EuRoC posthoc Sim3 ATE 16.13→14.01mm**；JNI/Java API 已提供、JNI 语法通过、APK/AVD 未由本任务运行；**无在线闭环**；合成跨段 Sim3 只约1.4%尺度精度且未改善位姿，**不宣称跨段已提升**。③ikd-Tree 增量索引 host 正确且开销小；**未接主流程**。

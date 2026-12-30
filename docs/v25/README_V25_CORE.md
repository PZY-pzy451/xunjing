# v25.2.0 / code37 — 3D语义地图 · 回放结束在线回环应用 · 保存时回环兜底 · ikd 重定位候选/目标+直线走廊门控

**日期**：2026-12-30｜**基线**：v24.1.0/code34（`d412e76`）｜**唯一入口**：`CoreActivity`
**用户要求**：语义分割也加入，深度理解语义地图；在线回环自动应用；ikd 接入重定位/规划决策。

> **v25.2 增补（相对 v25.1，回环从“保存时”推进到“采集会话内、保存前”）**：新增 `LoopOnline` + `DenseKeyframeCapture` 快照/回写 API。Stream 双传感回放**最后一帧结束后、用户保存前**自动取当前轨迹 + 38 张已落盘关键帧记录快照 → 后台跑 `MapLoopPost`（ORB→PnP→Sim3→6DoF pose graph）→ 若 4 loops 被接受：**立即把修正位姿写回当前内存轨迹 `Run.traj`（235/235）与暂存关键帧记录（38/38）**；界面显示「回放完成 · 在线回环已应用(4 loops)；可保存+稠密」；随后「保存+稠密」直接使用修正后位姿，**不再二次跑保存时 AutoLoop**（`AUTOLOOP skip reason=already_applied_online_before_save`），`loop.json` source=`maplocal_online_v25_1`、timing=`capture_replay_end_before_save`、summary=`回放结束在线回环已应用：4 loops · cost 0.3744→0.0396 · 235 行（非实时引擎内闭环）`；WorldDetail 回环层与该摘要一致。**AVD 实测（v25.2 code37，map_20261230_035926）**：`ONLINE_LOOP done applied=true loops=4 cost 0.374429→0.039579 rows=235 ms=1190`；`ONLINE_LOOP_APPLIED stage=replay_end_before_save loops=4 traj_updated=235 kf_records_updated=38`；保存→`ONLINE_LOOP_PUBLISH loops=4`→`AUTOLOOP skip already_applied_online_before_save`→`ONDEVICE done 38/38 V=16980 T=29115 27.3s`；WorldDetail 显示「回放结束在线回环已应用：4 loops · cost 0.3744→0.0396 · 235 行（非实时引擎内闭环）」。**诚实边界**：这是**回放会话内（采集结束、保存前）自动在线回环应用**，仍**不是**实时/引擎内闭环：不修改 `MonoVoEngine::process()`/实时 BA/稀疏 map_points，不回灌跟踪；只对当前记录轨迹与暂存关键帧生效；实时相机(live) 仍走保存时 AutoLoop（未在 live 测）；`save-time AutoLoop` 作为回放无回环或 live 的兜底保留。v25.2 因此把 `auto_loop_v25` 开关同时控制回放结束在线回环 + 保存时兜底。其余 v25.1 route/语义/ikd 同下。
>
> **v25.1 增补（相对 v25.0.0，目标/规划决策更实）**：WorldDetail 的 ikd 门控从「目标点间隙」扩展为 **目标间隙 + 起点→目标直线通道走廊**：从 `map.json` 最后轨迹位姿到目标采样 14 个 3D 点（i=3..16，避开近起点 15%），逐点用**同一 ikd 索引/同一 radius** 查询；结果写 `plan_gate.route{checked,samples,blocked,pass,min_nearest_dist,start,goal,start_goal_dist,method:"ikd_straight_line_corridor_gate_v25_1",note}`。目标本身通过但直线通道被挡时：**仍保存目标**，但提示“直线通道被 ikd 障碍阻挡，建议绕行”，信息卡显示 `直线通道（ikd 14点采样，非A*）：未见阻挡/被阻挡 N 点，需绕行 · minNearest=…`；这不是拒绝/不是完整路径规划。**AVD 实测**（新自动回环世界 `map_20261230_032013`，3206 点，radius4.8457）：目标 (134.36,133.38) → `nearest=51.3235 inside=0 2.60ms 通过`；`route samples=14 blocked=0 pass=true minNearest=6.6807` → “未见阻挡”；annotation `plan_gate.route` 持久化；截图 `12-route-gate.png`。旧世界 110517 的 goal 点/通道门控在 v25.0 已测（近点拒绝、远点通过）；**route.blocked=true 的 AVD 用例未触发**（只有该分支代码；属未测边界）。另：WorldDetail 回环提示不再重复“非实时在线”；v25.1 版本/code36、APK 重新构建（hash 见下表）。

> **一句话**：v25 把语义从「2D 分割图/类别计数」升级为 **3D 语义地图**（2D 分割 → 多视投影 + z-buffer 可见性 + 概率投票 → 逐顶点类别/置信/支持帧 → 同类空间连通对象实例 → World 的 `semantic_map` 层，有模型域/mIoU/unknown/证据/查询）：API35 AVD 用 warehouse7 + Isaac 合成 40 关键帧/GT-depth 点云生成 **44,631 候选点 → known 43,258 (96.92%)、unknown 1,373、43 个对象，4.99s**；home24 DeepLab 25 类 JNI/资产也打通（2D 实验 mIoU_target24 **0.1623**，3D 无 GT；AVD 在 EuRoC 域外仅验证链路）。**回环**：新增「**保存时自动回环应用**」——保存地图后、稠密前自动回环检测并写回修正位姿（AVD：4 loops，cost 0.3744→0.0396，1.26s；随后稠密 38/38 帧 V16,980/T29,115）；**不是实时引擎内闭环**，不冒充在线。**ikd**：重定位候选由 ikd kNN 空间邻近 keyframe 优先（host A/B 30/17 vs 30/17，相等，无降级，额外≈1.2ms/次）；WorldDetail「设为目标」新增 **ikd 目标间隙门控**（AVD：近稀疏点 nearest0 → 拒绝；开阔点 nearest46.87/r4.58 → 通过并持久化 `plan_gate`）。**未测**：arm64/Mi8SE、API29、真实家庭多视 3D 语义、3D 语义 GT、实时在线闭环、ikd 对重定位成功率提升（未证明）。详见 [docs/006](<D:/视觉仓储/docs/006-v25-semantic-map.md>)、`docs/v25/{semantic,loop,ikd}`。

## 1. 交付 / 安装

| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v25.2-arm64-v8a.apk`（仅 arm64-v8a；**未在真机运行**） | 204,886,774 | `6a2e3b947053eec12d656e9f02fa9b55b7b3e8ea1800dbdddda76e0eefbe7539` |
| `xunjing-v25.2-bench-x86_64.apk`（API35 AVD 实测；v25.2 回放结束在线回环） | 239,275,331 | `2b9e325658e4c9858c58c5db6c57186460048e7071bac0dbdb5d0c1e981992d2` |
| `xunjing-v25.2.0-arm64.zip`（arm64 APK + README + 报告 + 标定板） | 见 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |

- 版本 `25.2.0/code37`；dev signed；arm64 APK 仅 arm64-v8a（+~42MB：home DeepLab 44MB 模型入 assets）。x86 bench 仅 x86_64。
- Core 入口（唯一 Launcher）：①标定 ChArUco ②采集建图 VIO/IMU ③地图/结果 ④**语义地图 · 分割/对象** ⑤日志诊断 + 转发最新地图包/日志包 + 兼容单目扫描。
- 语义模型：`assets/home_indoor_seg/home_deeplab_mobilenet.onnx` 44,133,115B sha `88decb7f…a39792`（DeepLabV3-MobileNetV3-Large，25类=24家居物体+bg；**实验/中低 mIoU_target24 0.1623**）；`assets/warehouse_semantic/warehouse_unet_small.onnx` 4.83MB（7类，**仅 Isaac 合成域**，host mIoU 0.9372 / acc 97.86%）。
- 可选旧 DA V2 模型仍在 v24.1 交付目录/Release；v25 未改。

## 2. 语义地图（SemanticMap）— 不是 2D demo，不是给网格乱上色

**本体**：几何 World + 每个 3D 点的语义状态/证据/对象。`worlds/<world_id>/semantic_map.json`（schema `xunjing.world.semantic_map.v1`）+ `semantic_vertices.bin`（magic XSEM，每点 26B：xyz/class/conf/support/votes/…）：
- `model{id,name,sha256,bytes,classes,domain,miou_target24,miou_all25,pixel_acc}`、`geometry_source`（dense_points.ply / dense_mesh.ply / sparse map_points 回落）、`keyframes_used/views`、`params{min_votes,min_conf,min_share,voxel,z_buffer}`、`coverage{candidates,known,unknown,known_pct,unknown_pct,unknown_reasons}`、`classes[{id,name_zh/color,kind:thing/stuff,count,pct}]`、`objects[]`（class、centroid、bbox、n_points、support、confidence、source_views、instance_id）。
- **流程**：40 关键帧（均匀抽 ≤40）→ 2D 分割（DeepLab 25 类 或 UNet 7 类）→ 候选 3D 点（44,631 个 Isaac GT-depth TSDF 点 / 23,140 个 EuRoC dense v24 点）逐帧 K/D 投影 → **z-buffer 可见性**（3×3、12%+2% diag）→ **多视概率加权投票**（minVotes2, minConf0.35, minShare0.55）→ known/unknown 及原因（无投影/遮挡/背景低conf/票不足/一致度低）→ 同类 26 邻域体素连通 `thing objects`（voxel≈0.1 相对单位）→ 写 sidecar → `WorldStore` 读为 `layers.semantic_map`（available/model/classes/objects/known/unknown/…；旧 `semantics` 2D计数保留）。
- **为什么这样是“语义地图”**：有 3D 位置/实例/置信/支持帧/来源/unknown；可按类筛选、看对象、点选查证据；模型域/mIoU 与 `unknown`/`not_claimed` 明示；background=未标注，**不等于空/可通行**；人不在 home24/warehouse7 训练类内，静态语义与 v22 `people` 动态层分离；**不拿语义当导航/安全依据**。

### AVD 实测（API35 x86_64，v25 bench，40 关键帧）
**warehouse7 + `map_semfb1`（Isaac 合成仓库 40 RGB + GT 位姿/GT-depth TSDF 点云；测试 bundle 见 `docs/v25/semantic/test_bundle/`）**：
- `SEMANTIC_MAP_OK world=map_semfb1 map=map_semfb1 model=warehouse7 candidates=44631 known=43258 unknown=1373 objects=43 views=40 ms=4985`
- **known 43,258 (96.92%)，unknown 1,373 (3.08%)**；unknown 原因：无投影 0 / 遮挡 z-buffer 546 / 背景低conf 0 / 票不足 190 / 一致度低 637。
- 类别：shelf 14209（5对象）、floor 9465、carton 9419（34）、ceiling 7642、other 1345（2）、wall 647、pallet 531（2）；对象点 25,454；`semantic_vertices.bin` 1,160,422B = 16+44,631×26；json 43,226B。
- 40/40 KF `SEG_OK classes=7 mean_conf≈0.906`，AVD 2D 均值 ≈99.9ms（首帧 168ms，cached ~95ms）；host 参考 known/7类计数与 Android 完全一致（host 46 对象 vs Android 43 仅 voxel 0.10000 vs 0.10098 边界差，Android 为规范结果）。截图 `docs/v25/semantic/avd/03-semantic-result.png`。
- **限制**：Isaac 合成域 + GT-depth TSDF 点上的合理性，**不是 3D GT mIoU/mAP**；warehouse7 mIoU0.9372 只在合成域。
**home24 + `map_fb1`（EuRoC 域不匹配，仅证明 home25 类 JNI/assets/3D/告警链路）**：
- 40/40 `SEG_OK classes=25 mean_conf≈0.572`（AVD cached ~120–155ms，首帧 301.8ms）；`candidates=23140 known=20348 (87.93%) unknown=2792 objects=10 ms=6648`。
- **严重域外误分类示例**：bed 17233 (74.47%)、book 2397、oven 642、chair 76 → 不能用于 EuRoC 质量判断，**不是 home 精度**；home 真实 3D 多视数据未采集/未测。
- Host home24 5 张 held-out 真实 COCO 家庭图 5/5（加载后 78–96ms，mean_conf .649），但**2D mIoU_target24 仅 0.1623（中低/实验）**；3D 语义层**无 GT**。**home24 不能宣称高精度；建议未来用真家庭多视 + 3D 标注再评估。**

UI：`SemanticMapActivity`（Core「04 语义地图」或 WorldDetail 小按钮）：地图/模型循环切换、醒目域/mIoU 告警、生成进度、覆盖/unknown 原因、图例/占比、**2D top-down 语义点 / 对象框 / 原几何三模式**、对象列表与点选信息、重新生成/删除。截图 `02-semantic-open.png`、`03-semantic-result.png`、`10-home24-semantic.png`。

## 3. 保存时自动回环应用（AutoLoop）

**诚实命名**：这是**保存地图时自动检测并应用**，**不是实时/引擎内在线闭环**；不改 `MonoVoEngine::process()`/实时轨迹/VIO 状态；`loop.json` 写 `online_loop_closure=false, auto_applied_to_live=false, gt_used=false`。
- 新 `AutoLoop.java` + `AutoLoopCore.java`（纯Java可host）：Stream 保存地图→`saveNewMap/finalizeToMap/onMapSaved`→**自动回环**→自动稠密；偏好 `auto_loop_v25` 默认 ON；Stream 页按钮「保存时自动回环：开/关」。
- `MapLoopPost.runOnSavedMap`（ORB→PnP→Sim3→6DoF pose graph）→ `AutoLoopCore.applyResult`：校验全部 TUM/map KF/dense KF 可匹配才写；备份 `map.json.pre_loop`/`dense_keyframes.json.pre_loop`；只写 `map.json trajectory[]/keyframes[]` 与 `dense_keyframes.json frames[].Rwc/twc`（保留 id/name/ts/frame/map_points/K/D/image_rel/calibration 等全部其他字段），加 `auto_loop` 标记；写 `files/loop_out/<mapid>/applied_map.json`（applied/unchanged）与 `worlds/<mapid>/loop.json`（applied=true, available, source=`maplocal_auto_v25`, loops/cost/rows/runtime/summary/note）；异常回滚；幂等（已应用则 skip）；无回环不改图、无备份。
- **API35 AVD 实测**（Stream 双传感回放→保存+稠密；新地图 `map_20261230_032013`）：
  - `AUTOLOOP ... applied=true loops=4 optimized=true cost=0.374429->0.039579 runtime_ms=971.0 total_ms=1256 corrected_rows=235 trajectory_updated=235 map_kf_updated=25 dense_kf_updated=38 skipped=false unchanged=false rollback=false`
  - 随后稠密：`ONDEVICE done keyframes=38/38 V=16980 T=29115 P=16980 ms=27731`（读修正后位姿）；WorldDetail 实际显示：`回环层：保存时自动回环已应用：4 loops · cost 0.3744→0.0396 · 235 行（非实时在线）`（截图 `11-worlddetail-autoloop-applied.png`）。
  - 备份/世界 loop.json/loop_out 文件在设备；`WorldStore` 真实 world loop layer 现复制 `applied/cost_before/cost_after/corrected_rows/online_loop_closure`。
- Host：**27 PASS/0 FAIL**（真实 real40 fixtures + MapLoopPost 输出）：apply、字段保留、备份字节一致、幂等、回滚、无回环字节不变；成本 0.149→0.0319、10 loops。手动 WorldDetail「回环后处理（保存地图·离线实验）」保留（只写输出，不改图）。
- **未做**：实时在线闭环/回灌引擎/实时位姿图；真实仓库回访/长轨迹；AVD 只验证一次 4-loop 保存链；arm64/API29未测。**用户要求的“在线回环自动应用”本轮诚实交付为“保存时自动回环应用”；实时在线闭环仍待做。**

## 4. ikd-Tree 接入重定位/规划决策

### 4.1 重定位候选决策（host A/B）
- `mono_vo_engine.{h,cpp}` Android+research 双副本：LOST relocalization 时用 `last_valid_pose.t` 在 map_landmarks 的 ikd 索引做 kNN（min(N,max(64,try_n*12))）→邻近 landmark 命中数排序 `map_keyframes` →优先空间邻近 KF，不足 `reloc_max_keyframes_try` 用最近 N 补；无 last pose/无命中/异常回退旧顺序；config `enable_ikd_reloc_candidates=true`（false=旧顺序）；stats `reloc_ikd_used/prior_kfs/landmarks/ms`。
- Host（EuRoC MH01 600帧，`--reloc 1 --skip-after 150 --skip-count 10`，同二进制 A/B）：off **30 attempts / 17 successes**；on **30 / 17**；pose_frames570/resets2 相同；on：used_attempts=30，prior_kfs_sum=250（7–10/10），near_landmarks_sum=3600，ikd总36.40ms（≈1.21ms/attempt）；trajectory 6行与 off 不同（候选顺序实际参与决策），无崩溃/降级。**未证明成功率提升**（相等）；历史 v19 15/27 在现基线 off 也未复现（30/17），不能跨二进制比较。
- 证据：`docs/v25/ikd/evidence/reloc_ikd_{on,off}/`。

### 4.2 规划决策：ikd 目标间隙门控（AVD 实测）
- `IkdQueryNative.nativeGoalGate(float[] xyz, qx,qy,qz,radius)`：构建 `MonoVoIkdIndex` → 精确 kNN/radius → JSON `{ok,evaluated,skipped,pass,reason,nearest_dist,inside_count,n_points,query_ms,radius,unit:"relative_unit"}`；`IkdPlanGate.java`；WorldDetail「设为目标」**先门控再保存**：从 world 稀疏 map_points 构建查询；radius=2%×3D包围盒对角线（相对单位，非米制）；nearest<radius → **拒绝（不保存）**+dialog/log `IKD_PLAN_GATE ok=false reason=goal_too_close_to_ikd_obstacle`；pass → 保存并写 annotation `plan_gate{ok,pass,nearest_dist,radius,inside_count,n_points,query_ms,unit,radius_fraction,extent_diag}` + 信息卡显示；无 map_points/异常 → skipped 照常保存。
- **API35 AVD 实测**（world `map_20261229_110517`，3215 稀疏点，extent_diag 228.80，radius 4.5761）：
  - 点选**稀疏点** → 设为目标：`IKD_PLAN_GATE ok=false reason=goal_too_close_to_ikd_obstacle nearest=0.0000 radius=4.5761 inside=120 n=3215 query_ms=3.50` → dialog「目标间隙不足（ikd 门控）… 未保存」；`annotations.json` 无新 goal。截图 `06-goal-gate-blocked.png`。
  - 点选**开阔位置** (125.55,127.62) → 设为目标：`nearest=46.8696 radius=4.5761 inside=0 n=3215 query_ms=5.19 → 通过`；goal 保存；`annotations.json` 含 `plan_gate`（pass true/nearest 46.869627/radius 4.576089/inside0/n_points3215/query_ms5.189/relative_unit）；信息卡显示；日志 `WORLD goal_set ... plan_gate_attached=true`。截图 `08-goal-gate-pass.png`。
  - Host 门控：`map_20261229_110651` 1565点 r1.369：near0/inside163 false，far33.416/inside0 true；`110517` 3215点 r4.576：near0/inside988 false，far141.138/inside0 true；单 query 0.12–0.29ms host。
- **边界**：这是 **ikd 目标可行性/间隙门控**，不是完整路径规划/A*/ESDF/安全导航；稀疏点不是认证障碍物；pass 不代表可通行/安全；radius 非米制；未验证对规划成功率/安全提升。旧 `OnDeviceEsdfPlanner` / ESDF 未改。

## 5. 精简 Core 更新
- Core 仍唯一 Launcher；从 4 个变 **5 个核心入口**：①标定 ②采集建图 ③地图/结果 ④**语义地图 · 分割/对象** ⑤日志诊断 + 转发 + 兼容单目链接。旧检测/旧语义DEMO/仓库语义/导航/回环DEMO仍无主入口（旧类保留）；WorldDetail 新增「语义地图（实验）」小按钮；Stream 新增「保存时自动回环：开/关」。
- 转发同 v24（日志 ZIP、dense_recon_bundle.zip，FileProvider/chooser），未重复改动。

## 6. 未测 / 已知限制（必读）
1. **arm64/Mi8SE、API29 v25 未运行**；仅 API35 x86 AVD。APK arm64 交叉编译+ABI/库检查。
2. **3D 语义无 GT mIoU/mAP**；warehouse7 仅 Isaac 合成域；home24 2D mIoU0.1623 实验/中低且仅 COCO 家庭图；AVD home24 在 EuRoC 上严重域外误分类（仅链路验证）；真实家庭多视 3D 未测；unknown/background 非空；对象为同类连通聚类非人工标注；**不得作导航/安全依据**。
3. **自动回环是保存时自动应用，不是实时在线闭环**；不回灌实时/不重跑当前 VIO；无真实仓库长轨迹；AVD 一次 4 loops；arm64/API29未测。
4. **ikd 重定位仅候选排序**：A/B 成功率相等（30/17），未证明提升；额外≈1.2ms/attempt；无真实仓库数据；**目标门控只是稀疏点间隙门控**，非完整规划/A*/ESDF/安全；pass 不等于可走。
5. 模型 44MB 使 APK 增大（arm64 204.9MB / x86 239.3MB）；AVD 耗时不是手机耗时；PSS/热/长稳未测。
6. 旧实验页源码仍在（入口收拢）；DA V2/在线实时闭环/真实 ChArUco/arm64 等 v24 旧限制未变。

## 7. 证据
- `docs/v25/semantic/{README.md,verification.json,avd/,host/,test_bundle/,scripts/}`；`docs/v25/loop/{README.md,verification.json,evidence/host/}`；`docs/v25/ikd/{README.md,verification.json,evidence/}`。
- `xunjing/android/artifacts/v25.0.0-core/`（logs/device-run/docs 副本）；`xunjing/android/build-logs/v25/`。
- 报告：`视觉仓储_双目惯性SLAM预研/39_v25_语义地图_自动回环应用_ikd决策_2026-12-30.md`。
- 关键截图：`01-core-v25.png`、`02-semantic-open.png`、`03-semantic-result.png`、`06-goal-gate-blocked.png`、`08-goal-gate-pass.png`、`10-home24-semantic.png`、`11-worlddetail-autoloop-applied.png`。

# v25 语义地图（2D→3D语义层/对象/查询）· 保存时自动回环应用 · ikd 重定位/目标门控

**日期**：2026-12-30｜**版本**：v25.2.0 / code37（v25.0→v25.2 增补见下）｜**基线**：v24.1.0/code34（`d412e76`）

> **v25.2 增补（2026-12-30）— 回环从“保存时”推进到“回放结束、保存前（采集会话内）在线自动应用”**：新增 `LoopOnline`；Stream 双传感回放在最后一帧结束后、保存前自动对当前轨迹+38 张暂存关键帧做快照→`MapLoopPost`→接受 4 loops 后**立即把修正位姿写回当前内存 `Run.traj`（235/235）与 `DenseKeyframeCapture` 记录（38/38）**，界面显示「回放完成 · 在线回环已应用(4 loops)；可保存+稠密」；保存时不再二次 AutoLoop（`AUTOLOOP skip already_applied_online_before_save`），发布 `loop.json` source=`maplocal_online_v25_1`, timing=`capture_replay_end_before_save`；WorldDetail 显示「回放结束在线回环已应用：4 loops · cost 0.3744→0.0396 · 235 行（非实时引擎内闭环）」。**AVD 实测（v25.2 code37，map_20261230_035926）**：`ONLINE_LOOP done applied=true loops=4 optimized=true cost=0.374429→0.039579 rows=235 ms=1190`；`ONLINE_LOOP_APPLIED traj_updated=235 kf_records_updated=38`；保存→`ONLINE_LOOP_PUBLISH`→`AUTOLOOP skip already_applied_online_before_save`→`ONDEVICE done 38/38 V=16980 T=29115 27.3s`；WorldDetail 显示一致。**诚实边界**：这是**回放会话内（采集结束、保存前）自动在线回环应用**，**不是**实时/引擎内闭环：不改 `MonoVoEngine::process()`/实时 BA/稀疏 map_points，不回灌实时跟踪；仅对当前记录轨迹与暂存关键帧生效；实时相机(live)仍走保存时 AutoLoop（未测）；保存时 AutoLoop 保留为无回环回放/live 兜底。v25.2 APK：arm64 204,886,774B sha `6a2e3b94…7539`；x86 bench 239,275,331B sha `2b9e3256…92d2`；截图 `17-online-before-save-v252.png`、`19-online-loop-worlddetail-v252.png`，日志 `18-online-loop-v252-logcat.txt`。

> **v25.1 增补（2026-12-30）**：ikd 规划决策从「目标点间隙」扩展为 **目标间隙 + 起点→目标直线通道走廊**（读 map.json 最后轨迹位姿；3D 直线 14 点采样，i=3..16；逐点 ikd 同半径查询；写 `plan_gate.route{checked,samples,blocked,pass,min_nearest_dist,method:"ikd_straight_line_corridor_gate_v25_1"}`）。目标通过但通道被挡 → 目标仍保存 + 提示绕行（不拒绝）；信息卡显示通道结果。**AVD（新自动回环世界 map_20261230_032013，3206点，radius4.8457）**：目标 (134.36,133.38) `nearest=51.3235/inside=0/2.60ms → 通过`；`route samples=14 blocked=0 minNearest=6.6807 → 未见阻挡`；annotation 持久化；截图 `12-route-gate.png`。旧世界110517近点拒绝/远点通过已测；**route.blocked=true 分支未在 AVD 触发（未测）**。v25.1 重新构建：arm64 204,870,387B sha `d4f0efbd…d0b5`；x86 bench 239,258,942B sha `91bda6b3…4606`。其余内容（语义地图/自动回环/ikd重定位/未测）同 v25.0。
**用户要求**：①语义分割加入，深度理解语义地图；②在线回环自动应用；③ikd 接入重定位/规划决策。

**结论**：v25 交付 **3D 语义地图**（不是 2D 分割 demo）：DeepLab home24（实验，mIoU_target24 0.1623）+ warehouse UNet7（Isaac 合成域 mIoU0.9372）→ 40 关键帧 2D 分割 → 对 dense TSDF 点云/网格顶点或稀疏点做逐帧投影 + z-buffer 可见性 + 多视概率投票 → 逐点 class/conf/support/votes → 同类 26 邻域体素连通对象实例 → `semantic_map.json` + `semantic_vertices.bin` + World `semantic_map` 层 + `SemanticMapActivity`（语义点/对象框/原几何、图例、对象列表、点选证据、unknown原因、域/mIoU告警）。**AVD（API35 x86）warehouse7 + Isaac 40KF/GT-depth 点云：44,631 候选 → known 43,258 (96.92%)、unknown 1,373、43 对象、4.99s**；home24 的 25 类 JNI/资产/3D 在 AVD 打通（域外 EuRoC 仅链路：known 20,348/2,792/10对象/6.65s；严重域外误分类，不能当精度）。**回环**：新增「**保存时自动回环应用**」：Stream 保存地图后、自动稠密前自动跑 MapLoopPost→校验→备份→写回修正位姿→写 loop layer→稠密读修正位姿。**AVD 实测：新地图 4 loops，cost 0.374429→0.039579，1.26s，235行/25KF/38denseKF 更新；随后稠密 38/38，V16,980/T29,115，27.73s；WorldDetail 显示「保存时自动回环已应用」**。**诚实：不是实时在线闭环**，不回灌实时/引擎；用户“在线回环自动应用”本轮交付为**保存时自动回环应用**。**ikd**：①重定位候选由 ikd kNN 邻近 landmark→邻近 keyframe 优先（host A/B off30/17 vs on30/17，**相等**、无降级、额外≈1.2ms/attempt，6行轨迹不同）→**未证明提升**；②WorldDetail「设为目标」新增 **ikd 目标间隙门控**（AVD：近稀疏点 nearest0/inside120 → **拒绝未保存**；开阔点 nearest46.87/radius4.58/inside0 → **通过并持久化 plan_gate**）。不是完整 A*/ESDF/安全导航。

## 1. 交付
- `视觉仓储_手机采集APK/v25.0.0-core/`：
  - `xunjing-v25-arm64-v8a.apk` **204,870,397B** SHA-256 `9c14cbdf8fd78d441542d1983f275e8b464274be1d190882428fffc1f9310478`（仅arm64-v8a；**未真机运行**）
  - `xunjing-v25-bench-x86_64.apk` **239,258,943B** SHA-256 `7b281e9d7196ac0d7bdfcf21d9df1f33e8055fcc9ca64295d8b02e0fab30fc01`（API35 AVD实测）
  - `xunjing-v25.0.0-arm64.zip`、README_V25_CORE.md、verification.json、SHA256SUMS.txt、preview、charuco、optional_da_v2
- 版本 25.0.0/code35；core5入口（新增语义地图）；home DeepLab 44.13MB 入 assets，APK 增大（arm64 204.9MB / x86 239.3MB）。
- 源码/文档：`docs/006-v25-semantic-map.md`、`docs/v25/{semantic,loop,ikd}/`、`xunjing/android/README_V25_CORE.md`；artifacts `xunjing/android/artifacts/v25.0.0-core/`。

## 2. 语义地图本体与实现
**本体**：几何 World + 每 3D 点的语义状态/证据/对象。语义信息必须带：类别、置信、支持帧/票数/一致度、来源模型/域/指标、unknown 原因、对象实例（连通聚类/质心/bbox/点数）、时间、不宣称项。`semantic_map.json`（schema `xunjing.world.semantic_map.v1`）+ `semantic_vertices.bin`（XSEM 26B/点）+ World `layers.semantic_map`（status/model/domain/classes/objects/known/unknown/coverage…）；旧 `semantics` 2D 对象计数层保留不混。background=未标注/墙地等；**不是空/可通行**；person 不在模型类（动态 people 层独立）；对象是同类连通聚类，非人工标注；**不用于导航/安全**。
**流程**：读 `mono_maps/<mapid>/{map.json,dense_keyframes.json,keyframes/}` + `dense_maps/ondevice_<mapid>/dense_points.ply`（无则 dense_mesh.ply→稀疏 map_points 回落）；均匀抽 ≤40 KF → 2D 分割（home24 DeepLab 25类 / warehouse7 UNet 7类）→ 每个候选 3D 点按每帧 Rwc/twc/K/D 投影 → z-buffer 可见性（3×3、12%+2% diag）→ 概率加权票（minVotes2/minConf0.35/minShare0.55）→ known/unknown+原因 → 同类26邻域体素连通 thing 对象（voxel≈0.1 相对单位）→ 写 sidecar → WorldStore 层。
**UI**：`SemanticMapActivity`（Core「04 语义地图」/WorldDetail「语义地图（实验）」）：地图/模型切换、醒目模型域/mIoU 告警、进度、覆盖/unknown原因、类图例/占比、2D top-down 语义点/对象框/原几何三模式、对象列表/点选证据、重新生成/删除。

### AVD 实测（API35 x86_64 code35）
- **warehouse7 + map_semfb1**（Isaac 合成 40 RGB + GT poses + GT-depth TSDF 44,631 点；test bundle `docs/v25/semantic/test_bundle`）：`SEMANTIC_MAP_OK candidates=44631 known=43258 (96.92%) unknown=1373 (3.08%) objects=43 views=40 ms=4985`；unknown：无投影0/遮挡546/背景低conf0/票不足190/一致度低637；类：shelf14209(5obj), floor9465, carton9419(34), ceiling7642, other1345(2), wall647, pallet531(2)；对象点25,454；bin 1,160,422B=16+44631×26；json 43,226B；40/40 SEG_OK classes7 conf≈.906 AVD 2D mean99.9ms（首168ms/cached~95ms）；host reference known与7类计数一致、46对象 vs Android43（voxel 0.10000 vs0.10098边界差，Android规范）。截图 `docs/v25/semantic/avd/03-semantic-result.png`。
- **home24 + map_fb1**（EuRoC 域不匹配，仅链路）：40/40 SEG_OK classes25 mean_conf≈.572（AVD cached~120–155ms，首301.8ms）；`candidates23140 known20348 (87.93%) unknown2792 objects10 ms6648`；严重域外：bed17233(74.47%)/book2397/oven642/chair76 → **不是 home 精度**。Host home samples 5/5 ~78–96ms conf.649；**2D mIoU_target24 0.1623（实验/中低）**；3D 无 GT。真实家庭多视 3D 未采集/未测。
- **不能宣称**：3D 语义 mIoU/mAP（无 GT）、home 高精度、warehouse 泛化到真实域；unknown/background 非空；不导航安全。

## 3. 保存时自动回环应用（AutoLoop）
**实现**：`AutoLoop.java`+`AutoLoopCore.java`（纯Java可host）；`StreamActivity.saveDense` 在 saveNewMap→finalizeToMap→onMapSaved 后、自动稠密前调用；pref `auto_loop_v25` 默认 ON + Stream 页按钮；`MapLoopPost.runOnSavedMap` → 校验全部 TUM/map KF/dense KF → 备份 `.pre_loop` → 仅写 Rwc/twc 到 map.json trajectory/keyframes 和 dense_keyframes.json frames（其余字段保留）→ 加 auto_loop；写 `loop_out/<id>/applied_map.json` 与 `worlds/<id>/loop.json`（applied=true, available, source=maplocal_auto_v25, loops/cost/rows/runtime, online_loop_closure=false, auto_applied_to_live=false）；异常回滚；幂等；无回环不改图；WorldStore 真实 loop layer 复制 applied/cost/rows/online flag；WorldDetail 显示“保存时自动回环已应用（非实时在线）”。
**AVD 实测**（Stream 双传感回放→保存+稠密，新 map `map_20261230_032013`）：
- `AUTOLOOP ... applied=true loops=4 optimized=true cost=0.374429->0.039579 runtime_ms=971.0 total_ms=1256 corrected_rows=235 trajectory_updated=235 map_kf_updated=25 dense_kf_updated=38 skipped=false unchanged=false rollback=false`
- 稠密：`ONDEVICE done keyframes=38/38 V=16980 T=29115 P=16980 ms=27731`；WorldDetail 显示 `回环层：保存时自动回环已应用：4 loops · cost 0.3744→0.0396 · 235 行（非实时在线）`；dense ondevice_map_20261230_032013 16980/29115 ready；备份/loop_out/world loop.json 在设备。
- Host **27 PASS/0 FAIL**（real40 fixtures + 真实 MapLoopPost 输出 10 loops/cost0.149→0.0319）：apply/字段保留/备份字节一致/幂等/回滚/无回环字节不变；手动 WorldDetail 按钮保留（只输出不改图）。
- **未做**：实时引擎内在线闭环、回灌实时/VIO、真实仓库长轨迹；**命名诚实：保存时自动回环应用，不是实时在线**；AVD仅一次；arm64/API29未测。

## 4. ikd 决策
### 4.1 重定位候选
`mono_vo_engine.{h,cpp}` Android+research 同步：config `enable_ikd_reloc_candidates=true`；LOST reloc 时 `last_valid_pose.t` 查 map_landmarks 的 ikd kNN→按 map_keyframes 关联 landmark 命中排序→优先空间邻近 KF，不足 `reloc_max_keyframes_try` 补最近N；无 last pose/无命中/异常→旧顺序；stats `reloc_ikd_used/prior_kfs/landmarks/ms`；`mono_vo_cli --ikd-reloc 1|0`。
Host A/B（EuRoC MH01 600帧，`--reloc 1 --skip-after 150 --skip-count 10`，同二进制）：off **30 attempts/17 successes**；on **30/17**；pose_frames570/resets2同；on: used30, prior_kfs_sum250(7–10/10), near_landmarks_sum3600, ikd36.40ms(~1.21ms/attempt)；轨迹6行不同（顺序确实参与决策）；无崩溃/降级。**未证明成功率提升（相等）**；历史v19 15/27现基线off未复现（30/17），不跨二进制比较。
### 4.2 目标规划间隙门控
`mono_slam_jni.cpp` JNI `IkdQueryNative.nativeGoalGate(xyz,qx,qy,qz,radius)`（构建MonoVoIkdIndex→精确kNN/radius→JSON）；新 `IkdQueryNative.java`/`IkdPlanGate.java`；WorldDetail 设为目标先门控（world稀疏 map_points；radius=2%×3D包围盒对角，相对单位；nearest<radius→拒绝不保存+dialog/log；pass→保存 goal + annotation `plan_gate{ok,pass,nearest_dist,radius,inside_count,n_points,query_ms,unit,radius_fraction,extent_diag}` + 信息卡；无点/异常 skipped 照常保存）。
AVD（world `map_20261229_110517`，3215点，extent_diag228.80，r4.5761）：
- 点稀疏点→设目标：`IKD_PLAN_GATE ok=false reason=goal_too_close_to_ikd_obstacle nearest=0 radius=4.5761 inside=120 n=3215 query_ms=3.50` → dialog「目标间隙不足（ikd 门控）…未保存」；annotations无新goal（截图06）。
- 点开阔 (125.55,127.62)→设目标：`nearest=46.8696 radius=4.5761 inside=0 n=3215 query_ms=5.19 → 通过`；goal保存；annotations含plan_gate；信息卡显示；日志 `plan_gate_attached=true`（截图08）。
- Host：`110651` 1565点 r1.369 near0/inside163 false, far33.416/inside0 true；`110517` 3215点 r4.576 near0/inside988 false, far141.138/inside0 true；单query0.12–0.29ms host。
- **边界**：仅 **ikd 目标可行性/间隙门控**，不是完整 A*/ESDF/路径规划/安全导航；稀疏点不是认证障碍物；pass不代表可通行/安全；radius非米制；未验证规划成功率/安全性。旧 ESDF planner 未改。

## 5. Core与未测
- Core 5入口（标定/采集/地图/语义地图/日志+转发，兼容单目）；旧页无主入口；WorldDetail 加语义按钮；Stream 加自动回环开关；转发同 v24。
- **未测**：arm64/Mi8SE、API29 v25；真实家庭多视 3D 语义/3D GT；DA V2 设备；实时在线闭环；ikd 重定位成功率提升/仓库数据/规划安全；PSS/热/长稳；旧 VIO 标定 tbc 等限制未变。
- **诚实边界**：home24 mIoU0.1623 实验/中低；warehouse7 仅 Isaac 合成域；3D语义无 GT；自动回环=保存时自动，不是实时；ikd 重定位提升未证明；目标门控非完整规划；APK 204.9MB/239.3MB 因 44MB 模型。

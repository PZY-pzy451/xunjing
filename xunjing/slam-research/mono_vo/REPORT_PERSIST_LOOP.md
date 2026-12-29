# mono_vo 2.1 / task-43 报告：地图持久化 + 跨会话/跨 reset 重定位（+ 回环检测探针）

**日期：** 2026-12-29（task-43，时间盒约 50–70 min）　**范围：** 只写 `xunjing/slam-research/mono_vo/`；旧 `results/`、`results_robust/`、`results_slam/` 未改；新结果 `results_loop/`。
**代码：** `include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`、`tools/mono_vo_cli.cpp`（**API 2.1.0**）；`scripts/session_reloc_analysis.py`、`scripts/loop_probe.py`、`scripts/summarize_persist_loop.py`。
**文档：** 本报告；Android v7：`docs/ANDROID_V7_MAP_PERSISTENCE.md`；旧 task-36/task-30 文档仍有效。
**诚实声明：** GT 只评测；不伪造。**核心目标（持久化 + 跨会话/跨 reset 重定位）已真实落盘并 EuRoC 600 实测成功**；**回环检测仅做了离线 ORB 候选探针，位姿图/闭环优化未实现、未接入、无 ATE/RPE 收益**；地图只覆盖保存时的当前段；Android 未测；未达 SLAM 级（见 §0/§7）。

---

## 0. 结论摘要

1. **地图持久化 + 新进程加载 + 重定位成功（真实 EuRoC 600，核心交付）**
   - API 新增 `saveMap(path)/loadMap(path)/relocalizeFromMap(gray,out)`；二进制格式 `MOEV2MAP` v1 保存 **landmarks(3D/obs/帧) + ORB 关键帧库(kps/desc/lm 关联) + segment_id/segment_start_frame/next_landmark_id**；CLI `--save-map/--load-map/--start-frame`。
   - Session A（600 帧，构建并保存地图）：`--reloc 1 --reloc-kf-max 150 --reloc-min-matches 1000 --reloc-min-inliers 1000 --save-map results_loop/map_euroc600_clean.bin`。**用高阈值仅建库、不做在线重定位**；轨迹与无 reloc 基线一致：TRACKING 556/600、resets 2、ATE 146.9 mm、RPE1s 84.1 mm、mean_proc 11.95 ms；最终段 map = **1247 landmarks / 45 keyframes / 2.93 MB**（sha `c5338b23…`）。注：reset 会清空当前关键帧库，故保存的 map 是**最终段（frames 336..599，静止尾段为主）**。
   - **Session B（全新进程加载地图，回放 336..599，264 帧）**：`--load-map map_euroc600_clean.bin --start-frame 336 --reloc 1 --reloc-kf-max 150 --reloc-try 50`。
     * **第 0 帧直接重定位成功**：检查 43 个关键帧、matches **50**、inliers **44**、耗时 **545.2 ms** → 状态直接 `TRACKING`（无 INITIALIZING、无 reset）；之后 **264/264 TRACKING（100%）**、0 resets、0 init_frames、first_tracking=0；map 1247→2476；mean_proc 12.35 ms；**保持 prior map 的 world/scale/segment_id=2**（非重开新段）。
     * **独立 Sim3 ATE（B 自己对齐）**：**2.71 mm**、terminal 0.58 mm、rotOA 1.00°、RPE1s **4.05 mm/0.388°**；对照新鲜初始化 slice（无 prior map）：261/264（98.9%）、first_tracking=3、init 3 帧、map 1286、Sim3 ATE 2.86 mm、RPE1s 4.38 mm/0.442° → 略优 + 省去 3 帧初始化。
     * **跨会话绝对误差（把 B 用 A 最终段的 map→GT Sim3 变换，不做 B 的再对齐；`session_reloc_analysis.json`）**：A 最终段自身 ATE 2.49 mm；B **重定位首帧误差 12.64 mm / 1.91°**（A map 在同时刻自身误差 11.54 mm / 1.91° → 重定位基本恢复到 prior map 自身精度，误差主要来自 A 地图漂移）；B 全段 **ATE 18.74 mm（mean 18.29, max 21.63, terminal 19.20）**、rot 2.38°、RPE1s 4.62 mm/0.388°。
     * 说明：545 ms 含 ORB 提取 + 最多 50 关键帧 BF 匹配（实际 check 43 个）；手机端需降 `reloc_orb_features/reloc_max_keyframes_try` 或加候选检索（未做）；本测试是**同段回放**（重定位到已见位置，符合任务 (a)），不是任意新场景/不同视角鲁棒性证明。
2. **强制 LOST + 保留旧图 → 避免 reset（任务 (b) 真实结果）**
   - slice 336..599（254 帧可输入，跳过原帧 377..386 约 0.5 s 空档）：
     | | 无 prior map（新鲜 init + reloc） | **加载 prior map（旧图）** |
     |---|---:|---:|
     | TRACKING | 243/254（95.7%） | **254/254（100%）** |
     | resets / init_frames / first tracking | **1 / 6 / 3** | **0 / 0 / 0** |
     | whole Sim3 ATE / terminal | 88.7 mm / 20.6 mm | **3.6 mm / 1.4 mm** |
     | RPE1s | 42.4 mm/2.54° | **5.2 mm/0.370°** |
     | mean_process | 12.28 ms | 14.51 ms |
     | reloc / prior 统计 | current 5 次尝试 0 成功；prior 3 次 0 成功 | 帧 0 prior 1/1（50 match/44 inl, 545 ms）；帧 41 current reloc **1/1**（47 match/28 inl, 608.5 ms）→ 无 LOST/reset |
   - 机制：加载旧图后第 0 帧重定位并 adopt（关键帧库 45+新，landmark 1247+），强制丢帧后当前地图自身重定位在首帧成功，**resets 1→0、TRACKING 95.7→100%、ATE 88.7→3.6 mm**。无 prior 时虽然也会在 reset 时把旧图保留为 prior、并在 INITIALIZING 尝试 3 次，但均失败 → 仍 reset。
   - **同会话自动保留旧图**：默认阈值 reloc 的 Session A 在 reset 时保留 outgoing map 作 prior；reset 343→帧 344 prior 重定位成功（27 match/12 inl）、reset 363→帧 364 成功（16/11），`segment_id` 被恢复回 0（旧世界/尺度）；共 prior 45 次尝试/2 成功；**但 resets_total 仍为 2（reset 已先计数）**，采样/世界恢复不等于减少 reset。且默认阈值导致重定位 chaining、跟踪变差（见下）。
3. **在线 reloc 的重要警告（必须一起报）**
   - 同一 600 帧、**默认 reloc 阈值**（min inliers 10 / matches 12）下跑 Session A：**179 次 reloc 尝试、121 次成功**；后期大量帧仅 13–14 个特征、连续靠 reloc “续命”；TRACKING **538/600（89.7%）**（基线 556）、resets 2、mean_proc **40.63 ms**；ATE **174.4 mm**（基线 146.9）、RPE1s **188.4 mm/22.1°**（基线 84.1/3.78°）→ **默认阈值不适合在线长期启用**（task-36 强制短测已见脆弱；600 帧更长更明显）。构建地图/跨会话建议：建库时用严格阈值（或后续加"只建库不重定位"开关），重定位仅按需触发且用更高 inlier/匹配门槛；Android 默认仍 OFF。
4. **回环检测 + 位姿图：未实现/未接入；仅离线候选探针（如实）**
   - `scripts/loop_probe.py`：EuRoC 600 每 10 帧取 60 个 ORB 关键帧，1275 个非相邻对（≥100 帧间隔），BF kNN ratio 0.75 + F-RANSAC(≥20 inl)：**377 候选**；按 GT 宽松标准（<0.8 m & <20°）**376 “真” / 1 “假”**（唯一假：80↔370，位移 7.4 cm 但旋转 20.4°，实为临界/同一区域）；**55 个候选两帧都在静止尾段 395..599**，top20 全是静止尾段近似重复；321 个非“都在静止尾段”。→ 描述子匹配对“静止/缓慢重复视角”极易给候选，并非长漂回环；且**未做 PnP/Sim3 校验、未做位姿图优化、无 ATE/RPE 改善**；**回环/位姿图未接入引擎，默认关闭且未实现**。不声称回环能力。
5. **旧默认路径逐位不变**：2.1 二进制无新功能（无 `--reloc/--load-map/--save-map`）跑 600 帧轨迹 SHA=`b44ccde…` 与 task-15 相同；`results_loop/euroc_600_noba_final`。所有新增行为仅在 `enable_relocalization`/`loadMap`/`saveMap` 等显式使用时发生。
6. **未达 SLAM 级**：持久化+跨会话重定位是真实可用组件（同段回放 100% tracking、0 reset、prior 绝对 ATE 18.7 mm）；但仍无回环/位姿图、无多段地图合并、无跨段/任意视角鲁棒重定位、无 IMU；全序列长漂未解决（2.0 BA/2.1 未在 full 上重测）。

---

## 1. 实现（API 2.1.0，向后兼容 2.0/1.2）

### 1.1 新公开 API（头文件）
```cpp
// 保存当前地图（landmarks + ORB 关键帧库 + segment/next-id）到二进制文件；空地图/I/O 失败返回 false。
bool saveMap(const std::string& path, std::string* error = nullptr) const;
// 加载为 prior map（不改变当前地图；需 enable_relocalization=true 才会使用）；返回 false/错误信息。
bool loadMap(const std::string& path, std::string* error = nullptr);
// 显式用 prior map 对 gray 重定位；成功即 adopt prior map/world + 种子跟踪（一般用 process 的自动路径即可）。
bool relocalizeFromMap(const cv::Mat& gray, MonoVoOutput* out = nullptr);
```
- `monoVoVersion()` = `xunjing_mono_vo 2.1.0 (... BA + ORB reloc + map persistence)`；`kMonoVoApiVersionMinor=1`。
- 无新增 config 字段（复用 `enable_relocalization` 与 reloc 参数；`--load-map` 且未显式 `--reloc` 时 CLI 自动把 `enable_relocalization=true`）。默认全 OFF → 旧路径。
- **格式 `MOEV2MAP` v1（小端 binary）**：magic 8B → `int32 version=1` → `segment_id, segment_start_frame, next_landmark_id, n_landmarks, n_keyframes` → 每 landmark：`id, pw[3] double, observations, created_frame, last_used_frame` → 每 keyframe：`frame_idx, nkp`；每 kp：`x,y,size,angle,response float, octave, class_id int32`；`lm_idx[nkp] int32`；`desc nkp*32 bytes (CV_8U)`。未存关键帧 pose（重定位 PnP 使用 landmark 3D，不需要旧 pose）；未存旧轨迹/窗口/BA 历史；**只保存当前段地图**（reset 会清当前关键帧库；最终保存的是最后一段）。
- 打开/保存失败、magic/version/截断/计数异常 → 返回 false + `error` 文案，不崩溃。

### 1.2 自动 prior-map 使用逻辑
- `loadMap` → `prior_landmarks/prior_keyframes/prior_next_landmark_id/prior_segment_id/prior_segment_start_frame`；`prior_valid=true`，`map_loaded` 统计。`clearMap()/reset()` **不清 prior**；`beginInit` 只重置 `prior_init_attempts=0`。
- **INITIALIZING 前 3 次尝试**：会话/每段 init 的首帧及随后 INITIALIZING 帧（`prior_init_attempts<3`）先用 prior map 做 ORB 重定位（与当前地图 reloc 同一 `attemptRelocalizationAgainst` 实现）；成功 → **adopt prior map**：landmarks/keyframes/next_landmark_id/segment_id/segment_start_frame 全部恢复为旧图；以 PnP 内点为种子重建 `prev_tracks`（anchor=当前位姿）、top-up、BA push；`prev_pose/last_valid_pose=位姿`、phase_init=false、lost_streak=0、session_initialized=true；`map_recoveries_total++`、`prior_reloc_successes_total++`；返回 Tracking（**不计 init、不计 reset、不新开段**）。
- **LOST 路径**：每帧先试当前地图 reloc（2.0 逻辑）；失败后若 prior 存在 → 再试 prior map；成功则 adopt 旧图 + 恢复旧世界/尺度，**不 reset**；失败才 `lost_streak++`→reset。
- **auto-reset 旧图保留**：触发 reset 时，若 `enable_relocalization && !prior_valid && 当前 keyframes/landmarks 非空` → 把 outgoing 当前地图复制进 prior（旧安全网，之后 INITIALIZING 前 3 帧/LOST 可尝试恢复旧世界）；已加载 prior 时保留已加载 prior（不覆盖）。reset 仍先计数；若随后恢复成功，`segment_id` 回到旧值（与 `resetAnchors` 记录不一致，见 §6 限制）；`map_recoveries_total` 记录次数。
- **统计**：`MonoVoFrameStats` 新增 12 字段：`map_loaded, map_loaded_landmarks, map_loaded_keyframes, prior_reloc_attempted, prior_relocalized, prior_reloc_matches, prior_reloc_inliers, prior_reloc_kfs, prior_reloc_ms, prior_reloc_attempts_total, prior_reloc_successes_total, prior_reloc_ms_total, map_recoveries_total`（13 个；`prior_reloc_kfs` 已含）；`frames.csv` 追加 11 列；`mono_vo_run.json` 新增 `map_persistence{load_path,save_path,map_loaded,map_loaded_landmarks,map_loaded_keyframes,prior_reloc_attempts,prior_reloc_successes,prior_reloc_total_ms,map_recoveries,saved,save_error}`。
- CLI 新参数：`--load-map FILE`、`--save-map FILE`、`--start-frame N`（slice 测试，不改时间戳；引擎 frame index 从 0 起）、`--reloc-min-inliers N --reloc-min-matches N --reloc-try N --reloc-orb N --reloc-ratio X`。
- 未改 `process` 签名；旧 presets/默认行为不变；`relocalizeFromMap` 显式入口已实现（内部与自动路径共用 `tryPriorMapRelocalization`；本次实测走自动路径）。

---

## 2. EuRoC 600：地图保存 → 新进程加载 → 跨会话重定位

### 2.1 Session A：构建并保存地图（`euroc_600_sessionA2_savemap`）
命令：`--max-frames 600 --reloc 1 --reloc-kf-every 6 --reloc-kf-max 150 --reloc-min-matches 1000 --reloc-min-inliers 1000 --save-map results_loop/map_euroc600_clean.bin`
（高阈值=只建 ORB 关键帧库、**不做在线重定位**；否则默认阈值会 chaining，见 §4。）
- TRACKING 556/600、resets 2、first 4、ATE 146.9 mm、RPE1s 84.1 mm/3.78°、mean_proc **11.95 ms**、map final 1247；`prior_reloc_attempts=26/successes=0`（reset 时保留的 old map 尝试全失败；不影响轨迹）。
- keyframes 45（最终段 336..599 内每 6 帧 + init）；地图文件 **2,930,272 B**，sha256 `c5338b23f178e83b9db5f4f15f6fdd65eb3ebfa0df8bc9885f390d9bf6c51b42`（`results_loop/map_euroc600_clean.bin`）。
- 为什么只有最终段：`auto reset` 清空当前 landmarks/keyframes；`saveMap` 保存当前段。要保存全轨迹需多次保存/分段地图（未做）。

### 2.2 Session B：全新进程加载地图并重定位（`euroc_600_sessionB_loadmap`）
命令：`--max-frames 600 --start-frame 336 --load-map results_loop/map_euroc600_clean.bin --reloc 1 --reloc-kf-max 150 --reloc-try 50`（新进程；264 帧 = 原帧 336..599）。
- 帧 0：`prior_reloc_attempted=1 / prior_relocalized=1`，**matches 50 / inliers 44 / 检查 43 KFs / 545.23 ms** → 状态 `TRACKING`，`segment_id=2`（prior 段），`map_points=1247`；之后 264/264 TRACKING（100%）、resets 0、init_frames 0、first_tracking=0、map 1247→2476、mean_proc 12.35 ms；无 `INITIALIZING` 帧。
- 与新鲜 slice（无 map；`euroc_600_slice336_fresh`）：261/264（98.9%）、first 3、init 3、map 1286、mean 10.86 ms；独立 Sim3 ATE 2.86 mm、RPE1s 4.38 mm/0.442°；B：**Sim3 ATE 2.71 mm**、terminal 0.58 mm、rotOA 1.00°、RPE1s **4.05 mm/0.388°** → 略优 + 无初始化损失 + 保持 prior 世界/尺度（segment_id 2；scale B .205 vs fresh .054）。
- **跨会话绝对误差**（`scripts/session_reloc_analysis.py` → `session_reloc_analysis.json`）：
  * A 最终段（336..599）→GT Sim3（scale 0.1993）：A 自身 ATE 2.49 mm、rotOA 2.52°。
  * 用同一变换作用于 B（**不对 B 重新对齐**）：B **ATE 18.74 mm**（mean 18.29、max 21.63、terminal 19.20）、rot 2.38°、RPE1s 4.62 mm/0.388°；**重定位首帧误差 12.64 mm / 1.91°**；A map 同时刻自身误差 **11.54 mm / 1.91°** → 重定位误差 ≈ map 自身误差（+~1.1 mm），主要来自 A 地图在 336..599 的漂移；B 之后跟踪未显著再增大误差（terminal 19.2 mm）。
  * 对照：A 最终段本身 ATE 2.49 mm 是“段内自对齐”；跨会话绝对误差用 A 的对齐所以 ~18.7 mm —— 报告两者，不混淆。
- `prior_reloc_attempts_total=1, successes=1, map_recoveries=1`；`prior_reloc_ms=545.2`。

### 2.3 强制 LOST（slice 336..599，跳过原帧 377..386）——旧图避免 reset
| 运行 | 关键设置 | TRACKING | resets | init_frames | whole ATE | RPE1s | mean_proc | reloc/prior |
|---|---|---:|---:|---:|---:|---|---:|---|
| `euroc_600_slice336_skip_noprior` | 无 load-map；reloc on；`--skip-after 376 --skip-count 10` | 243/254（95.7%） | **1** | 6 | 88.7 mm | 42.4 mm/2.54° | 12.28 ms | current 5/0；prior(自动保留) 3/0 |
| `euroc_600_slice336_skip_prior` | load-map clean；`--reloc 1 --reloc-kf-max 150 --reloc-try 50 --skip-after 376 --skip-count 10` | **254/254（100%）** | **0** | **0** | **3.6 mm** | **5.2 mm/0.370°** | 14.51 ms | prior 1/1（帧0，50/44，545 ms）；current 1/1（帧41，47/28，608.5 ms） |
- 结论：加载旧图并在首帧 adopt 后，当前地图有足够多关键帧/landmark；10 帧空档后**首个回放帧（frame 41）当前地图 reloc 直接成功 → 不 LOST、不 reset**；TRACKING 100%、ATE 3.6 mm（同世界，无 reset）。无旧图时 reset 1 次、TRACKING 95.7%、ATE 88.7 mm（跨 reset 对齐仅参考）。
- 同会话自动保留旧图（Session A 默认阈值）：reset 343→344 prior 成功（27 match/12 inl）、reset 363→364 成功（16/11），**旧世界 segment 0 被恢复**；但 `resets_total` 仍 2（reset 已先计数），且整体被 reloc chaining 拖累（见 §4）。**"旧图恢复减少 resets"在 loaded-prior 场景成立（1→0）；同会话 auto-retain 只恢复世界、不减 reset 计数。**

---

## 3. 跨 reset / 会话地图合并语义（更新）
- **同世界恢复**：prior adopt 直接把 `landmarks/keyframes/next_landmark_id/segment_id/segment_start_frame` 换成 prior 的；之后 tracking/新 landmark/keyframe 都在**同一旧世界、同一尺度、同一 segment_id** 下继续（Session B 全程 `segment_id=2`；map 1247→2476）。不产生新 segment / 不产生 resetAnchors。
- **否则分 segment**：没有 prior 可用/重定位失败 → 保持原 auto-reset 行为（新 segment_id、新任意尺度、近似锚点仅诊断）；不做强行 Sim3 叠加/合并。
- **resetAnchors**：若 auto-reset 后旧图恢复成功，`segment_id` 会回到旧值，而 `resetAnchors` 仍留有 from→to（to=旧+1）条目 → **两者可能不自洽**；`resetAnchors` 仍只当诊断，跨段一致性以 `segment_id` + 是否 `map_recoveries` 为准。该场景未用于精度评估/未自动合并。
- **地图合并**：仅“prior adopt 同世界继续建图”的等价合并；**未实现**不同 map 文件间 landmark/关键帧对齐合并、未做多段地图合并/持久化（Map A + Map B）。
- `saveMap` 只写当前段（且 adopt 后会把 prior 历史也带入当前 map；Session B 若保存会含 1247+新增）。未做版本迁移/压缩/索引；移动端需自行管理路径与版本。

---

## 4. 在线重定位警告：默认阈值 600 帧 chaining（`euroc_600_sessionA_savemap`）
- 用 **默认 reloc 阈值**（min matches 12 / min inliers 10, ORB 1000, try 10）且 `--reloc-kf-max 150` 跑 600 帧（并保存 map）：**179 次尝试 / 121 次成功**；后期大量帧 tracked≈13–14、inliers 10–12 仍被 reloc 续成 TRACKING；TRACKING **538/600（89.7%）**、resets 2、mean_proc **40.63 ms**、ATE **174.4 mm**（基线 146.9）、RPE1s **188.4 mm/22.1°**（基线 84.1/3.78°）、map 6101、saved map 4.85 MB。→ **默认阈值只适合偶发 LOST/短测；长期在线启用会 chaining、拖累精度与耗时**。
- 建议：建图/跨会话使用严格阈值（本次建图用 min matches/inliers 1000 仅建库；或可设 e.g. ≥25–30 inliers），并对重定位做连续性/跳变检查（未实现）；Android 默认仍 OFF；不要用默认阈值做长时在线。
- 同会话 auto-retain 旧图在此 run 生效（2 次恢复），但并未改善整体；作为机制验证记录，不推荐默认开。

---

## 5. 回环检测探针（离线；非引擎功能；无位姿图）
- `scripts/loop_probe.py`（仅 ORB 相似度 + F-RANSAC；**未用 3D/PnP/Sim3/位姿图；未接入引擎；无 ATE/RPE 收益**）：EuRoC 600、每 10 帧 60 个 ORB KF（600 feat）、非相邻对（≥100 帧）1275 对、kNN ratio 0.75、F-RANSAC 2px、≥20 inliers：**377 候选**；GT 宽松“真回环”标准（<0.8 m & <20°）**376 真 / 1 假**（唯一假：80↔370，位移 7.4 cm、旋转 20.4°，临界）；**55 候选两帧均在静止尾段 395..599**（top20 全是静止近似重复）；321 个非“都在静止尾段”。→ 候选多是静止/缓慢重复视角（GT 距离≈0），不是长漂后的真实回环；**回环检测未接入、位姿图/闭环优化未实现**；不宣称 loop closure 能力，默认关闭。
- 若未来做：需要候选检索（DBoW/关键帧索引而非全对）、PnP/Sim3 几何验证、跨段 Sim3 对齐、位姿图（自写 GN/g2o）与回环后重优化；当前时间盒未做。

---

## 6. 限制（如实）
1. **地图只含保存时的当前段**（reset 清空当前 landmarks/keyframes；Session A 最终 map=最后段 336..599，45 KFs/1247 pts）。Session B 在同段回放（336..599）；**未测**跨不同视角/重访更早段/全 600 地图的重定位（因为当前实现不保留历史段关键帧）。要覆盖全序列需按段持久化/多 map 合并（未实现）。
2. Session B 重定位 545 ms（43 KF×1000 ORB BF）；降低 try/orb 后能否成功/多快未测；候选检索/索引未做；Android 未测、无 AVD 结果。
3. 跨会话绝对误差 18.7 mm 主要来自 A 地图自身漂移（A 段内 2.49 mm、map 同时刻 11.5 mm、重定位首帧 12.6 mm）；prior map 质量决定绝对精度。
4. 未测：不同起点/任意帧重定位（当前在 INITIALIZING 前 3 次尝试；若首帧不匹配，训练中不会主动重试 prior，直到 LOST/下一段）；跨会话在 non-static 区域；多次重复实验（每项 1 次）；全序列 3682 帧（时间盒只 600）；BA 与持久化/prior reloc 联合（未测）；动态 mask 联合；Android。
5. 在线 reloc 默认阈值 chaining（§4）；auto-retain 旧图 vs resetAnchors 不自洽；reset 计数未因事后恢复减少。
6. 地图二进制：无 CRC/压缩；keyframe pose 未存（仅 landmarks + ORB/kp/lm 关联）；未实现旧版本迁移；只保存当前段。
7. 回环/位姿图未实现；无跨 reset/多段地图合并（只 prior adopt 同世界继续）；未达 SLAM 级。
8. 未在 2.1 重新跑 EuRoC full/BA；2.0 host 结论仍适用（BA 混合；未达 SLAM 级）。

---

## 7. Android v7 接口（详见 `docs/ANDROID_V7_MAP_PERSISTENCE.md`）
- 复制仍 2 文件（`include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`；依赖不变 Eigen3 + features2d）。
- 新 API `saveMap(path,err)` / `loadMap(path,err)` / `relocalizeFromMap(gray,out)`；JNI 建议新增 `nativeSaveMap(handle,path)`、`nativeLoadMap(handle,path)`（返回 bool/错误串）、并在 `nativeCreate` 或 `nativeLoadMap` 后由 `process` 自动 prior relocalize（默认 OFF/需 `enable_relocalization=1`）；也可暴露 `nativeRelocalizeFromMap(handle,gray)`。`nativeSlamStatsJson`（v6 已有）增加 13 个 prior/map 字段即可，HDR 保持 48。
- CLI 参数→Android 设置项：`load_map_path`（App 私有目录文件）、`save_map`（结束/手动保存）；`--reloc-min-inliers` 等阈值；默认 OFF/需显式开启 reloc；**不要用默认阈值长期在线开 reloc**；建图可用严格阈值或后续"只建库"开关。Android 端未实测；旧路径逐位不变；`saveMap` 仅当前段、需相同 cfg.camera。

---

## 8. 产物 / 复现（`results_loop/`）
- `map_euroc600_clean.bin`（2.93 MB，sha `c5338b23…`；Session A2 保存）；`map_euroc600.bin`（4.85 MB；Session A 默认阈值保存，含 chaining/旧图恢复后 6101 pts，仅作对照/警示）。
- `euroc_600_sessionA2_savemap/`（干净建库基线，556/600、ATE 146.9 mm）；`euroc_600_sessionA_savemap/`（默认阈值 chaining 对照，538/600、ATE 174.4 mm）；`euroc_600_sessionB_loadmap/`（**新进程加载→帧0重定位成功→264/264、0 reset、Sim3 ATE 2.71 mm**）；`euroc_600_slice336_fresh/`（新鲜 init 对照 261/264）；`euroc_600_slice336_skip_noprior/`（skip 后 reset 1、243/254）；`euroc_600_slice336_skip_prior/`（skip 后 0 reset、254/254、ATE 3.6 mm）；`euroc_600_noba_final/`（2.1 无新功能基线，SHA=旧）。
- `session_reloc_analysis.json`（跨会话 A-map 对齐误差）；`loop_probe_euroc600.json` + `loop_probe_log.txt`；`summary_persist_loop.json` + log；各 run `metrics.json`、`eval_log.txt`、`run_log.txt`、`frames.csv`、`mono_vo_run.json`、`reset_anchors.json`。
- 脚本：`scripts/session_reloc_analysis.py`、`scripts/loop_probe.py`、`scripts/summarize_persist_loop.py`。
- 复现：
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
cmake --build build -j1
D=../datasets/Euroc/MH_01_easy/mav0
# A2: clean map build/save (build DB only via high thresholds)
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loop/euroc_600_sessionA2_savemap --max-frames 600 \
  --reloc 1 --reloc-kf-every 6 --reloc-kf-max 150 --reloc-min-matches 1000 --reloc-min-inliers 1000 \
  --save-map results_loop/map_euroc600_clean.bin
# B: new process load + relocalize at frame 0, replay 336..599
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loop/euroc_600_sessionB_loadmap --max-frames 600 \
  --start-frame 336 --load-map results_loop/map_euroc600_clean.bin --reloc 1 --reloc-kf-max 150 --reloc-try 50
# fresh slice + forced-loss slice (no prior / prior)
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loop/euroc_600_slice336_fresh --max-frames 600 --start-frame 336
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loop/euroc_600_slice336_skip_noprior --max-frames 600 --start-frame 336 --reloc 1 --skip-after 376 --skip-count 10
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loop/euroc_600_slice336_skip_prior --max-frames 600 --start-frame 336 --load-map results_loop/map_euroc600_clean.bin --reloc 1 --reloc-kf-max 150 --reloc-try 50 --skip-after 376 --skip-count 10
# A(aggressive default reloc, caution) + loop probe + analysis + summary
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loop/euroc_600_sessionA_savemap --max-frames 600 --reloc 1 --reloc-kf-every 6 --reloc-kf-max 150 --save-map results_loop/map_euroc600.bin
python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root $D --traj .../trajectory_tum.txt --run .../mono_vo_run.json --frames .../frames.csv --out .../metrics.json
python3 scripts/session_reloc_analysis.py
python3 scripts/loop_probe.py
python3 scripts/summarize_persist_loop.py
```

---

## 11. Android v7.0.0/code16 集成 + API35 AVD 实测 — android-build 报告（2026-12-29；已核对 artifacts）

**来源**：android-build 消息 + `xunjing/android/artifacts/v7.0.0-persist-detect/`（已核对：`README_V7_PERSIST_DETECT.md` §2、`device-run/v70-session-baseline-build.log`、`v70-session-reload-det.log`、`verification.json` = **PASS 59/59**、`slam_map_saved.bin` 1,311,392 B sha256 `22d1f6dc…6cea`、magic `MOEV2MAP` v1）。**仅 API35 x86_64 AVD（2048MB，1080×2340）**、**120 帧 EuRoC 回放**、**同相机/同段/已见位置**；**无 Android GT/ATE/RPE**；物理真机/arm64/长序列/自然 LOST/跨更早段均未测。以下为 android-build 的 AVD 实测（本报告转述并解读，不冒充 host）。

| 阶段（120 帧） | 配置 | 结果 |
|---|---|---|
| 基线（全默认 OFF） | `slamFlags=0`；2.1.0 旧路径 | poses/tracking **113/113**、firstTrack 7、resets 0、init 0；map **780** pts、dense KFs **37**；elapsed 4534 ms/26.46 fps；on-device 24,681V/41,935T（14,891 ms） |
| 建库并保存 | `slamFlags=8`（minMatch/Inlier=1000 只建库；orb1000/try10/db150/every6；BA off） | poses/tracking 113/113、firstTrack 7；**kfStored=20**、relocAtt=0/ok=0；map 780 pts；elapsed 4100 ms/29.26 fps；**保存 `MOEV2MAP` v1 = 1,311,392 B（20 ORB KFs / 780 pts），5 ms**；on-device 24,681V/41,935T（13,959 ms） |
| **force-stop 冷启动新进程 → 加载 prior → 回放** | **force-stop App → 新进程 PID 3646**；`slamFlags=4`（reloc=1；prior 阈值 matches 30/inliers 25/try 20/db 150/every6/orb1000；BA off） | `MAP_LOAD_AT_ENGINE ok bytes=1,311,392 relocEnabled=true`；**帧 0：priorAtt=true / priorOk=true，priorMatch=76 / priorInl=69 / priorKfs=20 / priorMs=672.2 ms，priorAttTot=1 / priorOkTot=1 / recoveries=1，mapLoaded=true loadedLm=780 loadedKf=20**；kf 20→39；**poses 120/120、tracking 120/120、firstTrack=0、resets=0、initAttempt=0、initRestarts=0**；elapsed 5152 ms/23.29 fps；**map 780→1565**、dense KFs 37→40；on-device **40/40 KFs，29,076V/50,778T（15,549 ms）**；**当前图 relocAtt=0/ok=0（无 chaining）**；帧 15/30/… priorAtt=false（仅尝试 1 次即成功） |

**解读（重要，与 host 结论一致）**：
1. **Android 端真正跨会话重定位成功**：force-stop 后**新进程**加载 1.31 MB 地图，**帧 0 一次 prior 重定位成功**（20 KFs checked、76 matches、69 inliers、672.2 ms），随即进入 Tracking：**tracking 113→120/120（+7 帧）、firstTrack 7→0**，无 init/reset；说明 2.1 的 `saveMap/loadMap` + prior 自动重定位在 Android v7 真实可用（不只是编译）。对照 host 600 帧 B：43 KFs/50 match/44 inl/545 ms → 264/264、0 reset（AVD 场景规模更小 20 KFs/780 pts）。
2. **不是精度声明**：无 Android GT/ATE/RPE；on-device 网格 24,681V→29,076V/50,778T（dense KFs 37→40）是**多跟踪 7 帧/KF 多 3 张后的重建更大几何**，不是精度提升；不宣称精度/SLAM 级。AVD 单次 120 帧、已见位置同段回放；跨更早段/任意视角/长序列/自然 LOST/强制丢帧 prior 恢复尚未在 Android 测（host 强制丢帧 slice 结果见 §2.3）。
3. **默认阈值 chaining 未出现**：本次加载模式用 **prior 阈值 matches 30/inliers 25、try 20、DB 150**，且帧 0 一次即成功 → 当前图 reloc 0 次；与 host 默认阈值（10/12、try10）600 帧 chaining 的警告一致：正确用法=严格 prior 阈值、仅按需。
4. **开销**：加载 prior 回放 elapsed 4534→5152 ms（+13.6%；fps 26.46→23.29），on-device 14,891→15,549 ms（+4.4%）；其中帧 0 prior reloc 672 ms 单次；建库回放 4100 ms 反而更快（单次 A/B 有噪声），保存 map 5 ms。相比 v6 的 2.0 reloc-enabled 即使 0 尝试也 +29% elapsed，这次 2.1 加载模式只多一次 672 ms 重定位（+13.6%）且换来 +7 帧跟踪/无 init；但仍是 AVD 单次，真机需再测。
5. **默认 OFF / 旧路径**：新装/默认 `slamFlags=0` 走 2.1 旧路径（基线 113/113、map 780）；建库/加载均为实验开关；`verification 59/59` 覆盖构建/回归/AVD 运行；`not_tested` 明确包含真机/arm64/跨视角/长序列/自然 LOST/Android 精度等。
6. **回环/位姿图仍未实现**（离线探针仅检测；Android README 同样如实）；地图只当前段；本 AVD 证据验证“同段已见位置跨进程重定位”而非完整 SLAM。

**后续更新（android-build，2026-12-29 00:42）**：android-build 已把上述开销（elapsed +13.6%、on-device +4.4%、帧0 prior reloc 一次性 672.2 ms，1.31 MB/20 KFs；AVD 单次/受 CPU 负载影响，需真机复测，不作性能结论）写入 `README_V7_PERSIST_DETECT.md` §2，并**重跑 verification 仍 PASS 59/59**（generated 2026-12-29T00:42:54+08:00；README 18,890 B、SHA256SUMS/BUILD_INFO 更新）；**APK/代码未改**（release 149,214,056 B sha `7165e63c…61fcb`、bench 183,455,159 B sha `08657a55…39811`，mtime 仍 00:38:20），v7.0 交付保持冻结。本报告 §11 的数字与该更新一致。

**结论**：task-43 的两项核心（持久化/跨会话重定位、旧图保留减少 resets）在 **host EuRoC600 与 Android v7 AVD 两处都得到真实运行验证**（Android 120 帧、无 GT；host 有 GT 定量）；但地图单段、回环/位姿图未实现、长序列/跨视角/真机未测，**仍未达 SLAM 级**。

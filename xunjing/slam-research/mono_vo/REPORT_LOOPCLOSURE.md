# mono_vo 2.2 / task-49 报告：回环候选过滤 + PnP/Sim3 验证 + Sim3 位姿图闭环（EuRoC 600 真实闭环）

**日期：** 2026-12-29（task-49，时间盒 ~55–75 min）　**范围：** 只写 `xunjing/slam-research/mono_vo/`；旧 `results/`、`results_robust/`、`results_slam/`、`results_loop/` 未改；新结果 `results_loopclosure/`。
**代码：** `include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`、`tools/mono_vo_cli.cpp`（**API 2.2.0**）；新脚本 `scripts/loop_closure_euroc.py`、`scripts/summarize_loopclosure.py`、`scripts/run_loopclosure_euroc600.sh`。
**文档：** 本报告；Android v8：`docs/ANDROID_V8_LOOP_CLOSURE.md`；旧 task-43/36/30 文档仍有效。
**诚实声明：** GT 仅用于最终评测与回环真伪标注；候选过滤/几何验证/Sim3/位姿图规则不使用 GT。**真实闭环已跑出并有闭环前后 ATE/RPE；但回环检测/验证/位姿图目前是离线后处理（引擎只负责记录跨段 loop DB，不改轨迹；未在线集成、未 Android 集成）；默认 OFF；未达 SLAM 级**。

---

## 0. 结论摘要（先看）

1. **真实闭环成功（EuRoC MH01 600 帧；3 个 world segment：0=4..282 / 1=292..304 / 2=336..599）**
   - `--loop-closure 1` 记录的跨段 ORB loop DB：98 KFs（95 tracked）、**5.185 MB**、3 段（279/13/264 帧）；**该 flag 不改变 VO 轨迹**（SHA=`b44ccde…`=task-15 基线；默认 2.2 无 flag 同样 SHA）。
   - 离线 `scripts/loop_closure_euroc.py`：**2603 候选对 → PnP 验证通过 47 → NMS 接受 27 条闭环**（0→0: 13；0→1: 3；0→2: 7；2→2: 4）；**GT 真伪（仅评测）：宽松 true(<0.8 m & <20°) 27/27、false 0；严格 true(<0.3 m & <10°) 18/27**（9 条为边界/近重复：如 60→480 GT 0.411 m、78→492 0.308 m；6 条涉及静止尾段 ≥395：60→480、78→492、396↔492、456↔546、444↔552、426↔564）。**本 run 接受闭环 0 假阳性；但样本仅 27 条、多为短程回访/静止近重复；不能据此宣称长时/大漂移/其他场景低假阳性。**
   - 跨段 Sim3（由验证闭环的 PnP 相机中心 Umeyama；旋转一致性<8° + 35% spread 残差门限）：
     * seg1→seg0：scale **0.9256**（3 pairs；residual RMS 0.010，thr 0.234；spread 0.670）
     * seg2→seg0：scale **1.7370**（7 pairs 中残差保留 6；residual RMS 0.262，thr 0.388；spread 1.108；1 条被残差门限剔除）
   - **闭环前后（官方 `evaluate_mono_vo.py` 在修正后 TUM 上复算；Sim3 whole + 原 segment；GT 仅评测）**：

| 指标（EuRoC600，GT 路径 7.00 m / 13 s） | 闭环前（v2.1 基线） | **闭环后（Sim3 + 位姿图）** | 变化 | 对照：仅 Sim3 对齐（无位姿图） | 变化 |
|---|---:|---:|---:|---:|---:|
| **whole Sim3 ATE RMSE** | 146.88 mm | **40.82 mm** | **−72.2%** | **37.95 mm** | −74.2% |
| **RPE1s 平移** | 84.06 mm | **46.59 mm** | **−44.6%** | 51.31 mm | −39.0% |
| RPE1s 旋转 | 3.784° | **2.656°** | −29.8% | 1.376° | −63.6% |
| rotOA（orientation-anchored） | 12.222° | **5.348°** | −56.3% | 7.139° | −41.6% |
| terminal 误差 | 98.39 mm | **19.42 mm** | −80.3% | 10.56 mm | −89.3% |
| 最大误差 | 355.6 mm | **152.2 mm** | −57.2% | 179.7 mm | −49.5% |
| 原 segment Sim3 ATE：seg0 / seg1 / seg2 | 45.25 / 42.59 / 2.49 mm | 44.92 / 43.55 / **21.51** mm | seg2 被拉入 seg0 世界（见下） | 45.25 / 44.85 / **6.88** mm | — |

   - **解读（核心，别只看整段）**：闭环把 3 个独立 world/尺度合并到同一世界（seg1 scale .926、seg2 scale 1.737），因此 **whole 跨 reset 指标大幅改善**（ATE −72%、RPE1s 平移 −45%、terminal −80%）；残余 whole ATE ~41 mm 主要来自 seg0 自身 45 mm 漂移（seg2 被对齐到 seg0 的漂移世界，故 seg2 局部 Sim3 ATE 2.5→21.5 mm 是“全局一致性的代价”，不是变差事故）。
   - **位姿图 vs 仅 Sim3 对齐（诚实）**：位姿图把 RPE1s 平移 51.3→**46.6 mm**、rotOA 7.14→**5.35°**，但 whole ATE 38.0→**40.8 mm**、terminal 10.6→19.4 mm、RPE1s 旋转 1.38→2.66° 略差。→ **主要收益来自回环验证后的 Sim3 跨段对齐；位姿图只带来部分 RPE/rotOA 改善，不是全面支配**（未做参数/权重/鲁棒核调优）。两者都明显优于闭环前；报告不藏 Sim3-only 对照。
2. **回环管线（离线后处理；不使用 GT）**
   - 候选过滤：同段 gap≥70 帧 + VO 路径长度≥3.5×median step + 非静止；跨段 gap≥8 + 两端本地运动>2×median step（剔除静止尾段重复）；旧 KF≥25 映射 3D；→ 2603 候选对。
   - 几何验证：ORB kNN ratio .75（<20 对回退 crossCheck≤64）→ 旧 3D↔新 2D **PnP-RANSAC(4px)+LM**；接受 inliers≥18、inlier ratio≥0.35、inlier RMS≤2.5 px；**NMS 每 (query KF, old segment) 取最佳** → 27 accepted。接受的 27 条：matches 25–194、inliers 18–141、ratio .42–.82、RMS 1.71–2.50 px；跨段 0→2 的 inliers 18–37（较弱但全部 GT 真）。
   - 跨段 Sim3：旋转一致性聚类（<8°）→ Umeyama(camera centres)→ 残差门限（35% spread，min .15；由 PnP 残差分布设计，未用 GT 标签）→ 迭代对齐 seg1/seg2 到 seg0。
   - 位姿图：节点=95 tracked keyframes；odometry 边=92（同段相邻 KF 相对 SE3，gap≤36）；回环 unary=27（PnP 位姿转 ref 世界，权重 min(2,inliers/30)，Huber δ=.25 world unit；odom weight 1）；6-DoF 右扰动 + 数值 Jacobian GN + 回溯线搜索（18 iter，damping 1e-2，固定 node 0）；cost **2.0304→0.6239**（单调下降；无 line search 的原始 GN 首步 2.03→4.47 过冲，已修正；最终指标几乎相同）。修正按最近关键帧左修正传播到全部帧。
   - 官方评测复核：`evaluate_mono_vo.py` 对闭环后 TUM：whole **ATE 0.0408 m / RPE1s 0.0466 m / 2.656° / rotOA 5.348° / terminal 0.0194 m**；segment 0/1/2 44.9/43.5/21.5 mm（与自写评测一致）。
3. **接口/兼容**
   - API 2.2.0：`MonoVoConfig.enable_loop_closure`；`saveLoopDB(path,error)`；`MonoVoFrameStats.loop_db_keyframes`；CLI `--loop-closure 1`、`--loop-db FILE`（默认 `OUT/loop_db.bin`）；`frames.csv` 追加 `loop_db_keyframes`；`mono_vo_run.json` 增 `loop_closure{...}`。`--loop-closure 1` **只记录 loop DB，不做在线修正**；默认无 flag 逐位不变（SHA 验证）。
   - **未做/未测**：在线引擎回环检测/闭环（未集成）；地图点/landmark 不随闭环更新，修正轨迹不回灌 VO；Android v8 未构建/未测（仅给接口/风险文档）；全序列 3682 / 高漂长回环未跑；无 DBoW/关键帧检索（候选为全对过滤 + BF）；未做多轮重复/参数 sweep；静止尾段与短程回访占比高（6/27 涉及静止尾段），长时漂移回环未验证；**未达 SLAM 级**。
4. **预置风险 / 默认**：**默认 OFF**（`enable_loop_closure=false`；loop 修正仅显式离线脚本）；若在其他场景，错误闭环可能拉坏整条轨迹；当前无在线 GT/一致性守护（仅离线残差/旋转/PnP 检查）；不能宣称泛化低假阳性。建议保持实验性；后续需全序列/不同序列/多次重复 + 更强几何验证（多帧 Sim3 共识、chi2、互信息/重访检测）再考虑在线。

---

## 1. 实现（API 2.2.0）

### 1.1 引擎：跨段持久化 loop DB（只记录，不改轨迹）
- `MonoVoConfig.enable_loop_closure = false`；`--loop-closure 1` 时（无需 `--reloc 1`）：ORB 创建条件扩展为 `enable_relocalization || enable_loop_closure`；关键帧创建（init 成功：init ref + 当前；每 `reloc_keyframe_every_frames` 个 tracking 帧；`reloc_orb_features` 控制 ORB 特征数，本次 600）逻辑与 reloc 共用；**新增 `loop_db`（survives auto-reset；手动 `reset()` 清空）**：每条 `LoopKF{frame_idx, segment_id, T_wc, kps, desc, pts3d(每 kp 世界 3D), lm_idx}`；`nassoc≥8` 才记录；**不受 `reloc_keyframe_max` 限制**。init-ref KF（pose=identity、无 tracking pose）也记录（离线脚本匹配时只用 tracked KFs，避免无 TUM 帧；但保留在 DB）。
- `saveLoopDB(path)` → `MOEV2LOP` v1 binary：magic 8B → `int32 ver=1,n`；每条：`int32 frame_idx, int32 segment_id, 9×double R_wc, 3×double t_wc, int32 nkp`；每 kp：5×float(x,y,size,angle,response)+int32 octave+int32 class_id；每 kp：3×double world pt + int32 lm_idx；NKP×32 bytes desc。本次 98 KFs → **5,185,000 B**（sha `9e9faa47…`）。
- 新增统计 `loop_db_keyframes`；`frames.csv` 追加列；`mono_vo_run.json` 增 `loop_closure{enabled,loop_db_keyframes,loop_db_file,saved,save_error,online_correction:false}`。
- **不改变 VO**：`--loop-closure 1` run 的 `trajectory_tum.txt` SHA=`b44ccde…` = 无 flag / task-15；无在线回环/无 reloc 尝试（本 run 未开 `--reloc`）。
- 未实现：在线回环检测（引擎内）、在线 Sim3/图优化、回环后地图更新、回环后继续跟踪的校正、Android/JNI 集成。

### 1.2 离线后处理（`scripts/loop_closure_euroc.py`，~29 s Python/单核；NumPy+OpenCV）
- 输入：`loop_db.bin`、`baseline-dir`（`trajectory_tum.txt`/`frames.csv`/`calib_used.json`）、EuRoC GT（仅评测）；K=`geometry_K`（去畸变 pinhole）。
- 步骤 §0.2 已列；**GT 仅用于**：最终 ATE/RPE 评测、accepted loop 的 GT 真伪标注（`true_loop`/`strict_loop`）；**候选过滤/几何验证/Sim3/位姿图不使用 GT**。阈值设计依据：VO 中位步长/本地运动、PnP inlier/ratio/RMS、旋转一致性、PnP 残差 spread；Sim3 残差门限从 8% spread（严格，拒绝 seg2 全部 7 对）放宽到 35% spread（由 PnP 残差 0.23–0.40 vs spread 1.11 的观测决定；**未用 GT 真假标签调阈值**）。
- 输出：`results_loopclosure/euroc_600_loopclosed/{trajectory_tum.txt, frames.csv, calib_used.json}`；`loopclosure_euroc600.json`（前/后指标、loops 全表、Sim3、pose graph、GT truth）；`loopclosure_euroc600_sim3only.json`（Sim3-only 消融）；`summary_loopclosure.json`。
- 运行命令：`bash scripts/run_loopclosure_euroc600.sh`（记录 loop DB + 调离线脚本）；或见 §5。

---

## 2. 实验（EuRoC MH01 600；WSL host；2.2.0；GT 只评测）
- 数据：EuRoC `MH_01_easy/mav0` 前 600 帧（752×480，cam0；13.0 s，GT path 6.995 m）。基线（v2.1/2.2 默认）= `results_loop/euroc_600_noba_final`：TRACKING 556/600（92.7%），resets 2，ATE 146.88 mm，RPE1s 84.06 mm/3.784°，rotOA 12.222°，terminal 98.39 mm，seg0/1/2 = 45.25/42.59/2.49 mm。
- loop DB run：`--max-frames 600 --loop-closure 1 --reloc-orb 600 --reloc-kf-every 6` → 98 KFs（95 tracked；seg 分布含 init-ref 各 1）/3 段；5.185 MB；mean_proc 12.4 ms（vs 无 loop 11.1–11.9 ms；ORB 关键帧开销 ~0.5–1.3 ms/帧平均）；wall 22.99 s；轨迹 SHA 同基线。
- Pipeline（29 s）：2603 候选 → 47 PnP 验证 → 27 NMS accepted；27/27 GT 宽松真，18 strict，0 false；Sim3 seg1→0 (.9256; 3 pairs), seg2→0 (1.737; 6/7 pairs)；pose graph 95 nodes/92 odom/27 loops。
- 指标见 §0 表。补充：闭环前 segment 2（336..599）自身 ATE 2.49 mm；闭环后 PG 21.51 mm（Sim3-only 6.88 mm）——因合并到 seg0 的漂移世界；whole 跨段指标（146.88→40.82 mm）才是闭环主要收益。whole 残差 40.8 mm ≈ seg0 自身 44.9 mm；闭环未纠正 seg0 内部漂移（seg0 内 13 条 loops 对 seg0 ATE 45.25→44.92 mm 几乎无改善；seg0 漂移主要是缓慢尺度/漂移，回环约束不足以完全纠正）。
- 回环列表（27 条，详见 `loopclosure_euroc600.json`；`old_frame→new_frame old_seg→new_seg inliers/rms/GT dist/rot/true`）：
  * seg0 内 13 条：6→78（141 inl, GT .065 m）、18→90（43, .069）、6→114（59, .186）、42→120（129, .024）、4→126（27, .073）、6→132（25, .090）、126→198（28, .120）、132→222（25, .106）、132→228（47, .055）、162→240（48, .057）、162→246（57, .039）、180→252（51, .093）、204→276（19, .100）。
  * seg0→seg1 3 条：240→292（23, .099）、240→294（29, .068）、252→300（39, .047）→ 连接 seg1（scale .9256）。
  * seg0→seg2 7 条：228→348（20, .124）、150→354（37, .106）、120→360（28, .130）、150→366（28, .139）、90→372（18, .087）、60→480（18, .411）、78→492（22, .308）→ Sim3 拟合 7 对残差 [0.379,0.242,0.397,0.232,0.264,0.278,0.237]、thr 0.388 → **120→360（0.397）被残差门限剔除，其余 6 条保留**；连接 seg2（scale 1.737）。
  * seg2 内 4 条（静止尾段近重复）：396→492、456→546、444→552、426→564（inliers 31/62/69/70）→ 静止/近静止 pair；GT 宽松 true，但为 near-static 回访；对全局主要起稳定 seg2 尾段作用。
  * 6 条涉及 frame≥395 静止尾段（60→480、78→492、396→492、456→546、444→552、426→564）。
- **假阳性/边界**：本 run accepted 无 loose-false；但 9/27 非 strict（0.3–0.8 m 或 10–20°）→ 属边界；仅 27 条、单序列 600 帧、多为短程/静止回访；未做跨序列/长时验证。**不能说“检测可靠/低假阳性”泛化**。候选 2603 中只 47 通过 PnP，说明存在大量非回环候选；但 47 中的其余 20 未参与 NMS 接受，未统计真伪。
- **闭环后 residual/图优化**：GN 成本 2.0304→0.6239（line search；17 iter；每步下降单调）；最终指标稳定（第 5 iter 后变化 <0.001）；pose graph 只稳定 95 个关键帧，非关键帧左修正；未更新 landmark/地图点；修正 TUM 与官方 eval 一致（whole ATE 0.0408 m、RPE1s 0.0466 m/2.656°、rotOA 5.348°）。

---

## 3. 在线/离线边界（必须如实）
- **引擎（2.2.0）只在 `--loop-closure 1` 时记录 loop DB**；`process()` 内部**没有**回环候选搜索、PnP/Sim3 验证、位姿图优化或轨迹修正。`--loop-closure 1` 的轨迹与基线相同（SHA 验证）。
- **回环检测/验证/Sim3/位姿图/轨迹修正均离线**（`scripts/loop_closure_euroc.py`，在主机跑，~29 s/600 帧，单核 NumPy+OpenCV）。可视为“在线可用的候选/验证规则先在离线验证可行性”；但工程上不是在线系统。
- **未集成 Android**：无 v8 APK/AVD 实测；`docs/ANDROID_V8_LOOP_CLOSURE.md` 只给接口/风险/未来集成建议。
- 地图点/landmark 未随闭环更新；闭环后的轨迹不回灌 VO；若继续跟踪，需重新构建地图/位姿图（未做）。
- 因此：**闭环结果仅证明“离线回环+Sim3+位姿图”在 EuRoC600 上可行且收益显著；不能对外宣称在线 SLAM/回环系统或 Android 能力**。

---

## 4. 限制 / 未做（如实）
1. 仅 EuRoC 600 帧（13 s，3 段）；**未跑全序列 3682 / 高漂长回环**（时间盒）；全序列更可能暴露长回环/假阳性/尺度问题。
2. 离线后处理；未在线化/未 Android；不改地图；未做回环后重定位/继续建图。
3. 回环多为短程回访/静止尾段（6/27 涉及静止尾段；9/27 非 strict）；candidate 2603 很宽；无 DBoW/LSH 检索；未做时序一致性/多帧投票；未做跨序列验证；不能声称泛化低假阳性。
4. 位姿图：仅 SE3 位姿（尺度由 Sim3 预先对齐固定）；无 Sim3 图变量；回环 unary 绝对约束（非相对边）；权重/鲁棒核未调优；仅 1 组参数；未做多次运行/重复性；Sim3 residual gate 0.35×spread 是看到 PnP 残差后的人工选择（未用 GT 标签，但属于事后设计）。
5. 精度：闭环后 whole ATE 40.8 mm（Sim3-only 38.0 mm）；seg0 仍 44.9 mm；未达 SLAM 级（对比 VINS 全序列 0.252 m 是不同长度，不可直接比；本任务仅证明 600 帧闭环可行）。前/后段对齐/评估用 GT；部署规则仅用 VO/几何统计。
6. 未测：不同回环阈值/更严格 NMS/仅跨段回环/无同段回环/不同 ORB 特征数/全序列；未做闭环后 RPE0.5/ATE 分窗；未做多次重复。
7. 版本/兼容：默认 OFF；`--loop-closure` 不改变 VO；旧 `results_*` 未改；旧 presets/功能不变（2.2 仅新增 loop DB + 若干统计字段/脚本）。

---

## 5. 产物 / 复现
- 结果（`results_loopclosure/`）：`euroc_600_loopdb/`（loop DB run；`loop_db.bin` 5,185,000 B；trajectory SHA=b44ccde…）；`euroc_600_loopclosed/`（修正后 TUM/frames/calib + `metrics_official.json` + `eval_log.txt`）；`euroc_600_sim3_only/`（仅 Sim3 对照）；`euroc_600_noba_2_2/`（2.2 无 flag 默认基线 SHA 验证）；`loopclosure_euroc600.json`、`loopclosure_euroc600_sim3only.json`、`loopclosure_log.txt`、`loopclosure_sim3only_log.txt`、`summary_loopclosure.json`、`summarize_loopclosure_log.txt`。
- 脚本：`scripts/loop_closure_euroc.py`、`scripts/summarize_loopclosure.py`、`scripts/run_loopclosure_euroc600.sh`（含 loop DB + 离线 pipeline）。
- 复现：
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
cmake --build build -j1
D=../datasets/Euroc/MH_01_easy/mav0
# 1) record persistent cross-segment ORB loop DB (does NOT change VO trajectory)
./build/mono_vo_cli --dataset euroc --data-root $D --out results_loopclosure/euroc_600_loopdb --max-frames 600 \
  --loop-closure 1 --reloc-orb 600 --reloc-kf-every 6
# 2) offline: candidate filter + ORB/PnP verification + Sim3 + pose graph + before/after eval
python3 scripts/loop_closure_euroc.py
# 3) Sim3-only ablation (no pose graph)
python3 scripts/loop_closure_euroc.py --no-optimize --out-dir results_loopclosure/euroc_600_sim3_only --json-out results_loopclosure/loopclosure_euroc600_sim3only.json
# 4) official evaluator cross-check on corrected trajectory
python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root $D --traj results_loopclosure/euroc_600_loopclosed/trajectory_tum.txt \
  --run results_loop/euroc_600_noba_final/mono_vo_run.json --frames results_loopclosure/euroc_600_loopclosed/frames.csv \
  --out results_loopclosure/euroc_600_loopclosed/metrics_official.json
python3 scripts/summarize_loopclosure.py
```
- 脚本/代码均为 host-only；GT 仅在评测/真伪统计中使用；阈值/过滤规则不使用 GT。

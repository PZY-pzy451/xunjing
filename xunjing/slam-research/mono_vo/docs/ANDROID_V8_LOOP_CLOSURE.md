# mono_vo 2.2.0 — 回环检测 / PnP·Sim3 几何验证 / Sim3 位姿图（实验；离线后处理）— Android v8 说明（task-49）

> API **2.2.0**（在 2.1.0 上新增**跨段持久化回环关键帧库记录** + 离线回环验证/Sim3/位姿图脚本）；**旧默认路径逐位不变**（无 `--loop-closure` 时 SHA 与 task-15/2.1 相同）。
> **极其重要（如实）**：**引擎只负责记录回环关键帧数据库（loop DB）；回环候选过滤、PnP 几何验证、跨段 Sim3 对齐、Sim3 位姿图优化与轨迹修正均由离线后处理脚本 `scripts/loop_closure_euroc.py` 完成，尚未进入引擎在线流程，也未集成 Android**。`--loop-closure 1` **不会**自动修正输出轨迹（它只 dump `loop_db.bin`）。Android v8 本轮**未构建/未实测**；下列为接口建议、风险与 host 证据。**未达 SLAM 级**；若未来集成，默认必须 OFF，先真机/回放验证。
> 详细数字/真伪/限制见 `../REPORT_LOOPCLOSURE.md`、`../results_loopclosure/README.md`、`../results_loopclosure/summary_loopclosure.json`。

## 1. 新增 API / 配置 / 输出（2.2.0）

```cpp
// MonoVoConfig
bool enable_loop_closure = false;   // v2.2: 记录跨段回环关键帧库（不改变 VO 轨迹；不做在线闭环）
// MonoVoEngine
bool saveLoopDB(const std::string& path, std::string* error = nullptr) const;  // "MOEV2LOP" v1 二进制
```
- `enable_loop_closure=true` 时：创建 ORB（与 reloc 共用 `reloc_orb_features` 等参数）/关键帧记录逻辑同 reloc keyframe DB；**额外**把每个关键帧持久化写入 `loop_db`（**survives auto-reset**；手动 `reset()` 清空；init reference 关键帧也记录，pose=identity）；每个 ORB 关键帧存：`frame_idx, segment_id, T_wc (pose), keypoints, ORB desc, 3D world point (lm>=0), landmark idx`；`nassoc≥8` 才入库；keyframe 频率=`reloc_keyframe_every_frames`(默认 6)；**不受 `reloc_keyframe_max` 限制（全量）**。
- 新增 `MonoVoFrameStats.loop_db_keyframes`（DB 大小）；`frames.csv` 追加 `loop_db_keyframes` 列；`mono_vo_run.json` 增 `loop_closure{enabled,loop_db_keyframes,loop_db_file,saved,save_error,online_correction:false}`。
- CLI：`--loop-closure 1`（记录 loop DB；**不需要 `--reloc 1`**，无在线重定位）；`--loop-db FILE`（默认 `OUT/loop_db.bin`）；`--reloc-orb N`、`--reloc-kf-every N` 复用控制 ORB 特征数/关键帧间隔。**`--loop-closure` 不改变轨迹**（应等于同配置无 loop 的 baseline）。
- **无在线闭环**：`--loop-closure 1` 的 `process` 输出轨迹与无该 flag 相同（host 600 SHA 已验证相同）；修正后的轨迹只由离线脚本写 `results_loopclosure/euroc_600_loopclosed/trajectory_tum.txt`。不提供 `--loop-closure` 自动修正、不更新地图点、不反馈到 VO。

### 离线后处理（`scripts/loop_closure_euroc.py`）
输入：`--loop-db`、`--baseline-dir`（含 `trajectory_tum.txt`/`frames.csv`/`calib_used.json`）、EuRoC GT（仅评测）。流程：
1. **候选过滤（不使用 GT）**：仅 tracked keyframes；同段：frame gap ≥70、VO path length ≥3.5×median step、至少一端本地运动；跨段：frame gap ≥8、**两端关键帧本地运动 >2×median step**（剔除静止尾段重复）；旧 kf 需 ≥25 个映射 3D 点。
2. **几何验证**：ORB BF kNN ratio 0.75（<20 对时回退 crossCheck ≤64）→ 旧 3D ↔ 新 2D `solvePnPRansac`(4 px, 400 iter, 0.999) + `solvePnPRefineLM`；接受：**inliers ≥18、inlier ratio ≥0.35、inlier RMS ≤2.5 px**；每个 (query kf, old segment) 只保留最佳 1 个（NMS）。
3. **跨段 Sim3**：对每个 (old seg,new seg) 已验证对，旋转一致性聚类（<8°）→ Umeyama Sim3（camera centres: query own world → PnP old world）→ 残差门限（≥8% spread）→ 迭代对齐各段到 ref seg0（支持正/反向组合）。≥3 对才估计；不足则该段不合并。
4. **位姿图**：节点=tracked loop keyframes；odometry 边=同段相邻关键帧相对 SE3（初始公共世界/经 Sim3 缩放）；回环 unary=已验证 PnP 位姿（转 ref 世界，按 inliers/30 加权，Huber δ=0.25 world unit）；6-DoF right-perturbation Gauss-Newton + 数值 Jacobian；固定首节点；18 iter。关键帧修正按“最近关键帧左修正”传播到所有帧。
5. **评测（仅此用 GT）**：闭环前/后 whole Sim3 ATE/RPE1s/rotOA、各原 segment Sim3 ATE；accepted loop 的 GT 真/假（true=<0.8m&<20°；strict=<0.3m&<10°）。

## 2. Host 结果摘要（EuRoC MH01 600；GT 只评测；详见 REPORT_LOOPCLOSURE.md）

- `--loop-closure 1`（无 reloc，ORB 600、每 6 帧）：98 loop KFs（95 tracked）、**5,185,000 B** `loop_db.bin`（sha `9e9faa47…`）；VO 轨迹 SHA=`b44ccde…`=基线（**不改变 VO**）；mean_proc 12.4 ms。
- 离线 `scripts/loop_closure_euroc.py`（~29 s）：**2603 候选 → PnP 验证 47 → NMS 接受 27**（0→0:13、0→1:3、0→2:7、2→2:4）；GT 宽松真 **27/27**、**false 0**；严格真 18/27（9 条边界）；6 条涉及静止尾段 ≥395。**样本小/多为短程/静止近重复 → 不能宣称泛化低假阳性。**
- Sim3：seg1→0 scale **0.9256**（3 pairs）；seg2→0 scale **1.7370**（6/7 pairs；120→360 被残差门限剔除）。
- **闭环前 → 闭环后（Sim3 + 位姿图）**：whole Sim3 ATE **146.88→40.82 mm（−72.2%）**；RPE1s **84.06→46.59 mm（−44.6%）**、旋转 3.784→2.656°（−29.8%）；rotOA 12.222→**5.348°**；terminal 98.39→**19.42 mm**；max 355.6→152.2 mm。
- **Sim3-only 消融（无位姿图）**：whole ATE **37.95 mm（−74.2%）**、RPE1s 51.31 mm/1.376°、rotOA 7.139°、terminal 10.56 mm。→ **主要收益来自回环验证后的 Sim3 跨段对齐；位姿图只改善 RPE 平移(51.3→46.6 mm)/rotOA(7.14→5.35°)，但 whole ATE 38.0→40.8 mm、terminal 10.6→19.4 mm、RPE 旋转 1.38→2.66° 略差（不全面支配）**。seg2 局部 ATE 2.49→21.51 mm 是并入 seg0 漂移世界的代价；whole 残余 40.8 mm ≈ seg0 自身 44.9 mm。
- 位姿图：95 nodes/92 odom/27 loop unary；GN+线搜索 cost 2.0304→0.6239；**离线 Python，未进引擎/未 Android**。
- **结论**：真实闭环在 EuRoC600 上有效（whole ATE −72%、RPE1s −45%、terminal −80%）；但仅是离线后处理、单序列 600 帧、小样本/边界回环多、位姿图非全面占优 → **保持实验性、默认 OFF；不宣称在线回环/SLAM 级**。

## 3. Android v8 集成建议（本轮未实现/未测）
1. **先不要集成/默认启用**：当前 loop pipeline 仅离线 Python；Android 没有任何 v8 资产/APK/实测。若产品需要，先做 host 后续验证（全序列/高漂/不同阈值/重复性），再决定是否移植。
2. 最小增量（未来）：复制最新 2 文件（`include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`）；`nativeCreate(..., slamFlags)` 增 `bit4=loopDB record`（`cfg.enable_loop_closure=true`）；新增 `nativeSaveLoopDB(handle,path)`（或 CLI-like 自动写 App 私有目录）；`nativeSlamStatsJson` 增 `loop_db_keyframes`。**不要在 Android 端做在线闭环**除非把验证/Sim3/位姿图移植进 C++ 并通过实测；否则 loop DB 只可用于导出后 host 后处理。
3. 风险：错误回环 → 整条轨迹被拉坏（无 GT 无法在线发现）；静止/重复场景易出候选（本实现已用本地运动门限 + PnP + 旋转/Sim3 一致性过滤，但仍可能误闭合）；回环库内存/磁盘（100 KFs×600 ORB ≈ 数 MB 量级；全序列更大）；闭环只改轨迹、不改地图，继续跟踪仍用原 VO 地图；离线脚本无 Android 端，GN 数值 Jacobian 在 Python 跑；导出/分析需把 loop_db + frames/traj/calib 带给 host。
4. 若未来开在线开关：默认 OFF；UI 明示“实验/可能损坏轨迹”；记录 accepted/rejected loops & inlier/Sim3 残差；提供回滚；仅在高置信（inliers/ratio/RMS + 段间一致性）时应用；先在真机做 A/B（无 GT 时至少看 loop 一致性/residual、重访场景）。
5. 兼容：`--loop-closure 1` 不改变 VO 轨迹（host SHA 验证同旧）；旧 presets/默认完全不变；2.1 的 saveMap/loadMap/prior 重定位仍可用（loop DB 与 map 无关）。

## 4. 主机复现
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
bash scripts/run_loopclosure_euroc600.sh    # 记录 loop_db + 离线回环/Sim3/位姿图 + 前后评测
python3 scripts/summarize_loopclosure.py     # summary_loopclosure.json
```
（详见 `REPORT_LOOPCLOSURE.md`、`results_loopclosure/README.md`；本文件已按 2026-12-29 真实实验结果修订。）

# mono_vo 2.0 / task-36 报告：局部滑窗 BA + ORB 关键帧重定位（EuRoC 实测）

**日期：** 2026-12-28（task-36，时间盒约 85 min）　**范围：** 只写 `xunjing/slam-research/mono_vo/`；旧 `results/`、`results_robust/` 未改；新结果 `results_slam/`。
**代码：** `include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`、`tools/mono_vo_cli.cpp`、`CMakeLists.txt`（版本 **2.0.0**）。
**文档：** 本报告；Android v6 集成 [`docs/ANDROID_V6_SLAM_V2.md`](docs/ANDROID_V6_SLAM_V2.md)；旧 task-30 文档仍有效。
**诚实声明：** 未伪造任何数字；GT 只用于评测；**回环/位姿图未实现、未测试；地图持久化/多段合并未实现；Android 端未实测**。BA/重定位已真实落盘并跑出 EuRoC 真数据，但**整体未达到 SLAM 级**（见 §0/§7）。

---

## 0. 结论摘要（先看这里）

1. **局部滑窗 BA（已实现，真实运行，有收益但有代价/不稳定）**
   - 机制：自写 Gauss-Newton + Schur complement（Eigen），滑窗 24 帧、每 2 帧一次、4 次迭代、Huber 2 px、离群门限 20 px、damping 1e-3；**固定窗口最老两帧**（单目 7-DoF gauge 需要固定尺度；只固定最老一帧的初版反而把 600 帧 seg0 ATE 从 45 → 136 mm，已弃用）。优化窗口内其余 22 个位姿 + 窗口中 ≥2 次观测的地图点；obs 来自当前跟踪内点（含新三角化点在其锚帧的观测）；BA 后更新窗口位姿、`frame_pose_hist`、prev-tracks 的 anchor pose、当前输出位姿。
   - **EuRoC 600 帧**：TRACKING 556→**554**（−2）；resets 2→2；ATE **146.9→131.9 mm（−10.2%）**；RPE1s **84.1→61.3 mm（−27.1%）**；terminal 98.4→95.2 mm；rotOA 12.22→12.28°（≈）。**同窗公平对比 7/8 窗 ATE 改善**：W1 31..212 32.8→**26.1 mm（−20%）**，W2 39.2→29.1（−26%），W3 4..282 45.2→**30.2 mm（−33%）**，W4 41.8→29.4（−30%），W5 36.0→25.7（−29%），W6 38.4→28.2（−27%），W7 4.8→5.1（≈）；**W8 56..192 20.4→27.2 mm（+33%，唯一变差）**。RPE1s 各窗多数 −20~−42%（如 W1 43.8→33.2 mm、W3 59.1→34.0 mm、W6 53.2→40.7 mm）；W7/W8 RPE 略差。
   - **EuRoC 全序列 3682 帧**：**不是干净胜利**。ATE **1.5466→1.2800 m（−17.2%）**、rotOA 27.6→13.2°、terminal 4.40→3.35 m；但 **TRACKING 3624→3501（98.4%→95.1%，−123 帧）**、resets **3→4**、lost 18→26、init_frames **37→151**（init_restarts 12→13）、RPE1s 0.229→0.235 m（+2%）；mean_process **13.53→20.27 ms（+50%）**（BA 1727 次、均值 18.5 ms/次，总 31.97 s）。同窗：F1 45.2→30.2 mm（−33%）、F4 88.6→44.2（−50%）、**F5 1083..2775 938.8→522.6 mm（−44%）**、F6 926.9→512.8（−45%）；但 **F3 666..993 覆盖率仅 0.62**（BA 段在 777–899 丢跟/重初始化，不可直接比 ATE）、**F7 2931..3567 71.7→246.9 mm（明显变差）**、F8 8.3→42.2 mm（变差）。
   - **结论**：BA 对**长时漂移（长移动窗）有实质改善**，对 600 帧局部精度改善 20–33%；但当前无边缘化先验/无鲁棒核自适应/无关键帧选择，全序列出现覆盖下降与后段退化 → **只能作为可选实验特性，不是稳定 SLAM 级提升**。参数见 §1、§3。
   - **轻量配置对照（`--ba-window 16 --ba-every 4 --ba-iters 3`；`euroc_600_ba_w16_e4` / `euroc_full_ba_w16_e4`）——BA 很吃配置，必须一起报**：
     * 600 帧：TRACKING 553、resets 2、ATE **126.4 mm（−13.9%）**、RPE1s **59.3 mm（−29.5%）**、terminal 78.6 mm、rotOA 12.28°；mean_proc **12.29 ms（仅 +1.16 ms；126 次、9.1 ms/次、总 1.15 s）**——整段指标比 heavy 更好且几乎不增开销。但**同窗**只有 W3/W4/W5 略好（−7/−3/−3%），W1 35.2（+7%）、W2 38.6（≈）、W6 40.6（+6%）、W8 35.3（+73%）变差 → 整段改善主要来自后续段/重置结构，不能只看整段。
     * 全序列：TRACKING **3625/3682（98.48%，≈基线 98.42%）**、resets 3、init_frames 37、mean_proc **13.40 ms（≈基线 13.53）**——覆盖/开销保住了；**但 whole ATE 2.356 m（比基线 1.547 差 +52%）**、最长段 356..2423（2068 帧）ATE 1.35 m/terminal 2.82 m；同窗 F3 67.7→**11.6 mm**、F4 88.6→**27.8 mm** 大幅改善；**F5 938.8→998.3 mm、F6 926.9→989.1 mm 略差**；F7 71.7→187.6、F8 8.3→20.6 变差。
     * → **BA 两种配置各有胜负**：heavy 改善长漂移但掉跟踪覆盖；light 保覆盖/开销但全序列 ATE 反变差、长窗无收益；**没有任何配置在所有窗口都赢，不能声称稳定 SLAM 级提升**。需要自适应调参/边缘化/回环等，时间盒内未完成。
2. **ORB 关键帧重定位（已实现，强制丢帧测试有效但脆弱、昂贵）**
   - 机制：ORB 1000 特征（scale 1.2/8 levels/FAST 20），关键帧每 6 个跟踪帧、环形最多 40 帧；关键帧 ORB 点与已映射特征按 6 px 关联 1-to-1；关键帧姿态由 `frame_pose_hist` 提供。**只在 PnP 失败（LOST 路径）时尝试**；对最近 10 个关键帧做 BFMatcher Hamming kNN（ratio 0.8，失败回退 crossCheck ≤64），PnP RANSAC（300 iter、4 px、≥12 matches、≥10 inliers）+ LM 精化；成功则用内点作为种子重建 tracking（anchor=当前位姿）+ top-up 新特征，不 reset。**初始失败/ reset 后没有旧地图可用（关键帧库随段清空）→ 不覆盖**；未做跨 reset 重定位/多段合并。
   - **强制丢帧测试**（EuRoC 600，`--skip-after 150 --skip-count 10`，engine 不接收 151–160 帧，约 0.5 s 空档；590 输入帧）：
     | | 无重定位 | 有重定位 |
     |---|---:|---:|
     | TRACKING | 540/590（91.5%） | **572/590（96.9%）** |
     | resets / init_restarts / init_frames | 3 / 12 / 35 | **1 / 0 / 6** |
     | whole ATE / terminal | 0.1900 m / 0.1671 m | **0.1247 m / 0.0335 m** |
     | RPE1s | 0.1400 m/2.82° | 0.1370 m/2.34° |
     | rotOA | 16.12° | 18.67°（略差） |
     | mean_process | 12.63 ms | 16.59 ms |
   - **重定位确实成功**：27 次尝试、**15 次成功**（`reloc_successes=15`），成功点 151、273–280、295–297、302、304、307；单次尝试 **82–126 ms（均值 101 ms）**，总计 2.74 s / 590 帧；匹配 17–43、内点 10–23。**但很脆弱**：151 首次成功（31 matches/12 inliers）后 152–155 PnP 再次失败 → 仍 reset（156），只把 3 次 reset 降到 1；273–280 连续每帧靠重定位续命；inliers 仅 10–23（门槛 10），无地图扩展/多关键帧联合；~100 ms/次只适合偶发 LOST，不适合频繁触发（Android 需优化或降级）。**自然 LOST 未单独测**；仅强制丢帧 1 组；Android 未测。
3. **回环检测 / 位姿图：未实现、未测试（如实）**。时间盒全部用于 BA + 重定位落地/评测/文档；未写半成品冒充。**地图持久化/多段合并接口：未实现**；仍只有 task-30 的 `segment_id` + `resetAnchors()` 近似锚点（明确不可用于精度/跨段融合）。
4. **Isaac P0（100 帧）**：无 BA 基线 64/100、ATE **4.2 mm**、RPE1s 12.0 mm/0.19°、mean_proc 6.33 ms；BA：64/100、ATE **5.6 mm（+33% 变差）**、terminal 1.0→4.8 mm、rotOA 0.42→0.14°、RPE1s 12.9 mm/0.16°、mean_proc 9.75 ms（BA 31 次、11.4 ms/次）。`--slam-v2` 与 BA 相同（全程无 LOST → 重定位 0 次，关键帧 12 个）；即 Isaac 短序列/静态场景 BA 未带来精度收益，略伤 ATE；重定位未触发（无 LOST 可测）。
5. **与 SLAM 级/参考的差距**：VINS-Fusion（本机 euroc_eval 基线，全序列）ATE **0.252 m**、RPE1s **0.0239 m/0.464°**；本 VO 2.0 BA 全序列 ATE 1.28 m、RPE1s 0.235 m/2.20°、TRACKING 95.1%、resets 4、无回环/无重定位（全序列自然 LOST 未用 reloc 测）。ORB-SLAM3 公开 EuRoC mono-inertial 常报 ~0.04–0.06 m 量级（非本机复跑，仅量级参考）。**即：ATE 仍差 ~5×，RPE 平移差 ~10×；未达到 SLAM 级**。已交付“局部 BA + 重定位组件 + 真实 EuRoC 定量 + Android 接口”，而不是完整 SLAM 系统。
6. **无 BA/无重定位路径逐位不变**：最终 2.0 二进制 `euroc_600_noba_final` SHA=`b44ccde…` 与 task-15 相同；Isaac `isaac_100_noba` SHA=`a9ca6043…` 与 task-15 相同；旧 `results/` 未改。旧 presets 保持 1.2 行为，新 `monoVoPresetEurocSlam()`/`IsaacSlam()` 打开 BA+reloc（可单独开关）。

---

## 1. 实现（mono_vo 2.0.0，向后兼容）

### 1.1 API/配置新增（header 公开；旧字段不变）
```cpp
// preset
MonoVoConfig monoVoPresetEurocSlam();  // = monoVoPresetEuroc() + enable_local_ba + enable_relocalization
MonoVoConfig monoVoPresetIsaacSlam();
// local BA (default OFF -> v1.2 behaviour)
bool enable_local_ba = false;
int ba_window_frames = 24;
int ba_every_n_frames = 2;
int ba_max_iterations = 4;
double ba_huber_px = 2.0;
double ba_damping = 1e-3;
double ba_outlier_px = 20.0;
// ORB keyframe relocalization (default OFF)
bool enable_relocalization = false;
int reloc_keyframe_every_frames = 6;
int reloc_keyframe_max = 40;
int reloc_orb_features = 1000;
float reloc_orb_scale_factor = 1.2f; int reloc_orb_levels = 8; int reloc_orb_fast_threshold = 20;
double reloc_ratio = 0.80; int reloc_min_matches = 12; int reloc_min_inliers = 10;
double reloc_reproj_px = 4.0; int reloc_max_keyframes_try = 10;
```
- `monoVoVersion()` = `xunjing_mono_vo 2.0.0 (... local BA + ORB relocalization)`；`kMonoVoApiVersionMajor=2, Minor=0`。
- 新 `MonoVoFrameStats` 字段（每帧）：`local_ba_ran, ba_iterations, ba_poses, ba_landmarks, ba_observations, ba_cost_before, ba_cost_after, ba_ms, local_ba_runs_total, local_ba_ms_total, reloc_attempted, relocalized, reloc_matches, reloc_inliers, reloc_keyframes_checked, reloc_ms, reloc_attempts_total, reloc_successes_total, reloc_ms_total, keyframes_stored`。
- `reset()` 重置 BA/reloc 会话计数与关键帧；`beginInit`/`clearMap` 清空 BA 窗口、关键帧库、`frame_pose_hist`、`init_ref_gray`；自动 reset 后新段关键帧库为空（所以重定位只在**同段丢失**时可用）。
- 新依赖：**Eigen3（header-only）**用于 BA（Schur/线性求解）；**OpenCV features2d** 用于 ORB。CMake 已加 `features2d` 与 Eigen3 探测；Android 端已有 vendored Eigen（stereo_vo 用）与 OpenCV features2d，仅需给 `xunjing_mono_vo` target 加 include/link（见 Android 文档）。
- **无 BA/无 reloc 路径**（旧 presets / 默认配置）：不创建 ORB、不维护窗口/关键帧、不写新统计；仅多几个 bool 判断 → 轨迹与 1.2 逐位相同（SHA 实测，见 §0.6）。CLI 仍写新列（默认 0）。

### 1.2 局部 BA 细节
- 观测窗口：最近 `ba_window_frames` 个**被跟踪的帧**（init 成功时含 init ref + 当前帧；之后每个跟踪帧加入；LOST/INIT 帧不加；reset/init restart 清空）。
- 约束点：窗口内观测 ≥2 次且至少一次在非固定帧的 landmark；固定窗口最老 **2** 帧（位姿及相对尺度）；优化其余帧位姿（局部相机系 δt/δθ：`t += R*dt; R = R*exp(dθ)`；`∂pc/∂dt=-I, ∂pc/∂dθ=[pc]×`）与点 3D。
- 残差：去畸变归一化相机的重投影误差（`K_geom`）；Huber δ=2 px（IRLS 权重），e>20 px 的观测不进本次 BA；LM damping 1e-3（Hpp 对角 + 每点 Hll 3×3 对角）；Gauss-Newton 最多 4 次迭代，步长限制（平移 ≤1、旋转 ≤0.4 rad/iter），仅接受 cost 下降的迭代，否则回滚。
- 求解：对每点 Hll 3×3 求逆，Schur 到 6(K−2) 位姿系统（600 帧 K=24 → 132×132）；Eigen LDLT；然后回代求每点 δ。无先验/无边化；窗口滑动时老帧固定仅作当前 gauge。
- 输出：BA 后当前位姿取窗口末帧优化位姿（`prev_pose`, `last_valid_pose`, `out` 同步）；窗口历史位姿写入 `frame_pose_hist`（供 anchor/关键帧查询）；`prev_tracks` 中 anchor_frame 在历史里的 `anchor_pose` 同步更新；新 landmark 的 anchor obs 也加入其锚帧（若仍在窗口）。
- **初版教训**：只固定最老 1 帧时，单目尺度在窗口内不可观 → 600 帧 seg0 ATE 45.2→135.6 mm、RPE 59.1→193 mm（更差）；固定最老 2 帧后 45.2→30.2 mm（同窗）/25.5 mm（BA 自己的 4..224 段）。这解释了为什么必须固定 2 帧。
- 未做：边缘化/滑窗先验、关键帧局部 BA、鲁棒核自适应、异常观测删除、BA 对 tracked/feature 选择的反馈。

### 1.3 ORB 重定位细节
- `addKeyframe`：init 成功（init ref + 当前帧）与每 `reloc_keyframe_every_frames` 个跟踪帧；ORB `detectAndCompute`（对去畸变 gray，动态 mask 有效时屏蔽动态区），每个 ORB 点找最近已映射跟踪点（≤6 px）→ `lm_idx`（多个 ORB 点可共享同一 landmark，重定位时按 landmark 去重）；`nassoc≥8` 才入库；环形 `reloc_keyframe_max=40`；位姿通过 `frame_pose_hist[frame_idx]` 读取（BA 后可更新）。**关键帧库只存 ORB 描述子 + 关键点 + landmark 索引**（landmark 3D 用当前 `landmarks[lm].pw`）。
- `attemptRelocalization`：ORB 当前帧 → 最近 ≤10 个关键帧：BFMatcher kNN k=2 + ratio 0.8（默认）；若对应 <12，回退 crossCheck（distance≤64）；每 landmark 取一个；≥12 对应 → `solvePnPRansac`（iter 300、reproj 4 px、0.999、EPnP/ITERATIVE，本实现用 ITERATIVE 默认；≥10 inliers）；内点 `solvePnPRefineLM`；投影复核（≤4.5 px）得最终内点；选内点最多候选（≥20+2×min 可提前停）；返回位姿 + `BaObs{lm, uv}` seeds。
- 成功路径：`prev_tracks` 从 seeds 重建（anchor=当前位姿；age=0）→ `appendNewFeatures` 补新特征 → `prev_pose/last_valid_pose = 位姿`、`lost_streak=0`、`have_pose=true`、仍为同 `segment_id`（不 reset）；若 BA 开启把 seeds 作为当前帧 obs 加入窗口（本次强制测试关闭 BA）。失败则按原逻辑 `lost_streak++`/reset。
- 统计：每次 PnP 失败且关键帧非空即尝试（每帧一次）；`reloc_attempted`, `reloc_matches`, `reloc_inliers`, `reloc_keyframes_checked`, `reloc_ms`、总数。CLI `--skip-after FRAME --skip-count N` 用于强制丢帧测试（测试专用；不改变默认流程）。
- 未做：DBoW/词袋检索（仅 brute-force 最近关键帧）、跨段/跨 reset 重定位、重定位后地图扩展/多层共视、位姿先验/连续性检查（PnP 位姿跳变未校验）、失败回退策略优化、自然 LOST 统计。

### 1.4 CLI
- `--slam-v2`（用 *Slam presets：BA+reloc 全开）；`--local-ba 0|1`、`--reloc 0|1`；`--ba-window N`、`--ba-every N`、`--ba-iters N`、`--ba-huber X`、`--ba-damping X`、`--reloc-kf-every N`、`--reloc-kf-max N`；`--skip-after F --skip-count N`（强制丢帧，仅测试）。
- `frames.csv` 追加 18 列（BA: `local_ba_ran,ba_iterations,ba_poses,ba_landmarks,ba_observations,ba_cost_before,ba_cost_after,ba_ms,local_ba_runs_total`；reloc: `reloc_attempted,relocalized,reloc_matches,reloc_inliers,reloc_keyframes_checked,reloc_ms,reloc_attempts_total,reloc_successes_total,keyframes_stored`）。
- `mono_vo_run.json` 增 `slam_v2{local_ba_enabled,relocalization_enabled,local_ba_runs,local_ba_total_ms,local_ba_mean_ms,reloc_attempts,reloc_successes,reloc_total_ms,keyframes_stored}`、`forced_skip`、config 新字段。旧脚本只读旧列 → 兼容。
- 旧 `mono_vo_cli` 默认（无 `--local-ba/--reloc/--slam-v2`）仍 1.2 行为；`euroc_600_noba_final`/`isaac_100_noba` 与旧 SHA 相同。

---

## 2. 实测环境与配置
- host WSL `Codex-Calib-Noetic-20261109`；g++ 9.4 Release；OpenCV 4.2 + features2d；Eigen 3.3（`/usr/include/eigen3`）；2 vCPU（共享，wall 受其他任务负载影响，主看 `mean_process_ms`）。
- EuRoC MH01 `../datasets/Euroc/MH_01_easy/mav0`；Isaac `../isaac_sim/out/warehouse_smoke_01`；GT 只评测（`evaluate_mono_vo.py`，Sim3/RPE1s，去畸变 K 同前）。
- 预设不变（`monoVoPresetEuroc/Isaac`）；BA 配置 600 与 full 相同：`ba_window=24, ba_every=2, ba_iters=4, ba_huber=2.0, ba_damping=1e-3, ba_outlier_px=20`。重定位：默认参数（1000 ORB、kf every 6、max 40、ratio .8、try 10、min matches 12、min inliers 10、reproj 4）。
- 所有原始产物：`results_slam/<run>/ {trajectory_tum.txt, frames.csv, mono_vo_run.json, metrics.json, reset_anchors.json, run_log.txt, eval_log.txt}`；汇总 `results_slam/summary_slam.json`、`common_windows_euroc600_ba.json`、`common_windows_euroc_full_ba.json`。

---

## 3. EuRoC MH01 前 600 帧：BA vs 无 BA（公平）

### 3.1 总表（`euroc_600_noba_final` vs `euroc_600_ba`；同一最终二进制，仅 `--local-ba`）
| 指标 | no-BA（=v1.2 基线） | BA（window24/every2/iters4） | 变化 |
|---|---:|---:|---|
| TRACKING | 556/600（92.7%） | 554/600（92.3%） | −2 帧 |
| resets / lost / init_restarts / init_frames | 2 / 8 / 12 / 34 | 2 / 10 / 12 / 34 | —（lost +2） |
| **whole Sim3 ATE** | 0.1469 m | **0.1319 m** | **−10.2%** |
| **whole RPE1s** | 0.0841 m / 3.78° | **0.0613 m / 3.90°** | **−27.1%** 平移 / 旋转≈ |
| terminal / rotOA | 0.0984 m / 12.22° | 0.0952 m / 12.28° | 位置≈ / 姿态≈ |
| mean_process | **11.13 ms** | **24.92 ms** | **+13.8 ms（2.24×）** |
| BA 开销 | — | 272 次、25.90 ms/次、总 7.05 s → 均摊 **11.7 ms/帧** | — |
- 600 帧 BA 的 tracking segments：4..224（221，ATE 25.5 mm）、226..267（42，8.8 mm）、269..282（14，24.4 mm）、292..304（13，20.7 mm）、336..599（264，3.1 mm）；基线 4..282 一整段 45.2 mm。BA 在 225/268 各多一次单帧 LOST（TRACKING −2）。

### 3.2 同窗公平对比（`common_windows_euroc600_ba.json`；每窗各自 Sim3 对齐；GT 3.20 m 等同 task-30）
| 窗口 | no-BA ATE / RPE1s | BA ATE / RPE1s | ATE 变化 |
|---|---|---|---:|
| W1 31..212（182；3.20 m） | 32.8 mm / 43.8 mm | **26.1 mm / 33.2 mm** | **−20%** |
| W2 214..280（67；1.27 m） | 39.2 mm / 49.2 mm | **29.1 mm / 35.6 mm** | **−26%** |
| W3 4..282（279；4.82 m） | 45.2 mm / 59.1 mm | **30.2 mm / 34.0 mm** | **−33%** |
| W4 31..280（250；4.49 m） | 41.8 mm / 55.5 mm | **29.4 mm / 33.6 mm** | **−30%** |
| W5 4..221（218；3.64 m） | 36.0 mm / 45.5 mm | **25.7 mm / 31.6 mm** | **−29%** |
| W6 223..282（60；1.14 m） | 38.4 mm / 53.2 mm | **28.2 mm / 40.7 mm** | **−27%** |
| W7 336..394（59；1.06 m） | 4.8 mm / 8.3 mm | 5.1 mm / 8.9 mm | +6%（≈） |
| W8 56..192（137；2.30 m） | **20.4 mm / 31.9 mm** | 27.2 mm / 36.8 mm | **+33%（变差）** |
- coverage：no-BA W3 0.94 / W5 0.92；BA W3 0.93 / W5 0.92；其余 ≈1（W2 0.97、W6 0.97）。
- 解读：600 帧上 BA **显著改善多数移动窗（20–33%）与 RPE**；W8 变差、W7 无收益；TRACKING −2、lost +2、mean_proc 2.24×。**局部结果支持 BA 有效，但不是所有窗都赢**。

### 3.3 轻量 BA 配置（window16 / every4 / iters3；`euroc_600_ba_w16_e4`）
- 总表：TRACKING **553/600**、resets 2、**whole ATE 126.4 mm（−13.9%）**、**RPE1s 59.3 mm（−29.5%）**、terminal 78.6 mm、rotOA 12.28°、**mean_proc 12.29 ms**（基线 11.13；BA 126 次、9.1 ms/次、总 1.15 s → 均摊 1.9 ms/帧）。
- 同窗（`common_windows_euroc600_ba_w16_e4.json`）：W1 32.8→35.2（+7%）、W2 39.2→38.6（≈）、W3 45.2→42.0（−7%）、W4 41.8→40.5（−3%）、W5 36.0→35.0（−3%）、W6 38.4→40.6（+6%）、W7 4.8→4.9（≈）、**W8 20.4→35.3（+73% 变差）**；RPE1s 多数改善（W1 43.8→33.7、W3 59.1→40.5、W4 55.5→38.9、W5 45.5→32.4、W7 8.3→8.5≈、W8 31.9→37.5 差）。
- 解读：轻配置整段 ATE/RPE 与开销友好，但逐窗多数仅小幅/混合，W8 明显差；BA 效果对参数敏感。

---

## 4. EuRoC MH01 全序列（3682 帧，182 s）：BA vs v1.2 基线

### 4.1 总体（`results/euroc_mh01_mono_full` vs `results_slam/euroc_full_ba`）
| 指标 | v1.2 基线（无 mask/无 BA） | v2.0 BA | 变化 |
|---|---:|---:|---|
| TRACKING | 3624/3682（98.42%） | **3501/3682（95.08%）** | **−123 帧（−3.34 pp）** |
| resets / lost / init_restarts / init_frames | 3 / 18 / 12 / 37 | **4 / 26 / 13 / 151** | 覆盖明显变差 |
| **whole Sim3 ATE**（跨 reset，仅参考） | 1.5466 m | **1.2800 m** | **−17.2%** |
| **whole RPE1s** | 0.2294 m / 1.84° | 0.2349 m / 2.20° | 平移 +2.4%；旋转变差 |
| terminal / rotOA | 4.400 m / 27.57° | 3.351 m / **13.21°** | 位置/姿态改善 |
| mean_process | **13.53 ms** | **20.27 ms** | **+6.74 ms（1.50×）** |
| BA 开销 | — | 1727 次、18.51 ms/次、总 31.97 s → 均摊 **8.7 ms/帧** | — |
- 长段对比（各段自己的 Sim3）：基线最长 1083..2855（1773 帧/88.6 s/53.4 m）ATE **0.927 m**、terminal 0.686、rotOA 15.3°、RPE1s 0.179/1.33；BA 段 911..2515（1605 帧/80.2 s）ATE **0.731 m**、terminal 0.654、rotOA 5.30°、RPE1s 0.199/1.52；BA 段 2517..3661（1145 帧/57.1 s）ATE **0.403 m**、terminal 0.829、rotOA 6.21°、RPE1s 0.259/2.19。BA 把一次长段拆成两段（2516 处 LOST/Lost→无 reset? 有 1 次 reset 在 ~?), 长段精度前半较好、后半 RPE 变差。

### 4.2 同窗公平对比（`common_windows_euroc_full_ba.json`）
| 窗口（帧；GT） | v1.2 基线 ATE / terminal / rotOA / RPE1s | BA ATE / terminal / rotOA / RPE1s | 覆盖率（BA/基线） |
|---|---|---|---:|
| F1 4..282（4.82 m） | 45.2 mm / 179 mm / 1.31° / 59.1 mm | **30.2 mm** / 91 mm / 1.68° / **34.0 mm** | 0.93 / 0.94 |
| F2 336..394（1.06 m） | 4.8 mm / 3.1 mm / 0.54° / 8.3 mm | 5.1 mm / 6.5 mm / 0.48° / 8.9 mm | 1.00 / 1.00 |
| F3 666..993（1.19 m，含静止） | 67.7 mm / 160 mm / 2.70° / 109.3 mm | 18.2 mm / 43 mm / 15.85° / 13.4 mm | **0.62 / 1.00（不可直接比）** |
| F4 995..1081（2.35 m） | 88.6 mm / 138 mm / 8.34° / 278.5 mm | **44.2 mm** / 61 mm / **1.31°** / **71.9 mm** | 1.00 / 1.00 |
| **F5 1083..2775（51.48 m）** | **938.8 mm** / 610 mm / 15.11° / 175.3 mm | **522.6 mm** / 294 mm / **4.78°** / 151.1 mm | 1.00 / 1.00 |
| **F6 1083..2855（53.36 m）** | 926.9 mm / 686 mm / 15.32° / 178.5 mm | **512.8 mm** / **162 mm** / **4.85°** / 147.9 mm | 1.00 / 1.00 |
| F7 2931..3567（13.36 m） | **71.7 mm** / 281 mm / 1.04° / 37.9 mm | 246.9 mm / 130 mm / 6.15° / 296.1 mm | 1.00 / 1.00（**明显变差**） |
| F8 3569..3661（1.27 m） | **8.3 mm** / 13 mm / 0.31° / 18.0 mm | 42.2 mm / 41 mm / 2.32° / 78.3 mm | 0.98 / 0.98（**变差**） |
- **解读（关键）**：BA 在全序列**中部长移动窗 F5/F6 上 ATE −44/−45%、terminal −52/−76%、rotOA −68%、RPE −14/−17%**；F1/F4 也改善 33%/50%。**但**：① 777–899 段丢失导致 F3 覆盖仅 0.62、init_frames 37→151、TRACKING −3.3 pp、resets +1；② 后段 F7/F8 明显变差（RPE 37.9→296 mm；F8 8.3→42.2 mm）；③ 整段 RPE1s 略差。**因此全序列 BA 是“混合结果”：长漂移段显著改善，但稳定性/覆盖/后段退化，不能声称达到 SLAM 级。** 可能原因：无边缘化先验、无鲁棒自适应、窗口尺度/尺度漂移、BA 后状态与 PnP 交互导致丢跟；时间盒内未做调参（如 `ba_every=4`、`ba_window=16`、仅在跟踪健康时 BA）。

### 4.3 轻量 BA 全序列（window16 / every4 / iters3；`euroc_full_ba_w16_e4`）
| 指标 | v1.2 基线 | 轻 BA（w16/e4/i3） | 重 BA（w24/e2/i4） |
|---|---:|---:|---:|
| TRACKING | 3624/3682（98.42%） | **3625/3682（98.48%）** | 3501/3682（95.08%） |
| resets / lost / init_restarts / init_frames | 3 / 18 / 12 / 37 | 3 / 17 / 12 / 37 | 4 / 26 / 13 / 151 |
| whole ATE | 1.5466 m | **2.3562 m（+52% 更差）** | **1.2800 m（−17%）** |
| whole RPE1s | 0.2294 m/1.84° | **0.1967 m/1.57°**（−14%/−14%） | 0.2349 m/2.20°（差） |
| terminal / rotOA | 4.400 m / 27.57° | 4.311 m / 18.56° | 3.351 m / 13.21° |
| mean_process | 13.53 ms | **13.40 ms（≈基线）** | 20.27 ms（+50%） |
| BA 运行 | — | 881 次、8.98 ms/次、总 7.91 s（均摊 2.15 ms/帧） | 1727 次、18.51 ms/次、总 31.97 s（8.7 ms/帧） |
| 最长连续段 | 1083..2855（1773 帧，0.927 m） | **356..2423（2068 帧，1.350 m；terminal 2.816 m）** | 911..2515（1605 帧，0.731 m） |

- 轻 BA 同窗（`common_windows_euroc_full_ba_w16_e4.json`）：F1 45.2→42.0 mm、F2 4.8→4.9、**F3 67.7→11.6 mm（−83%，覆盖率保持 1.00）**、**F4 88.6→27.8 mm（−69%）**、**F5 938.8→998.3 mm（+6% 略差）**、**F6 926.9→989.1 mm（+7% 略差）**、F7 71.7→187.6 mm（变差）、F8 8.3→20.6 mm（变差）。
- 解读：轻配置**保住了覆盖与开销**，F3/F4 明显改善，但长漂移段 F5/F6 无收益、后段 F7/F8 变差、整段 ATE 受损（2068 帧长段漂到 1.35 m）。**结论：BA 敏感且不稳定；重/轻两配置各有胜负，无法用单一配置同时保覆盖、长漂移与后段；不能声称达到 SLAM 级。**

---

## 5. ORB 重定位：强制丢帧（EuRoC 600）真实结果

**测试**：`euroc_600_norel_skip150_10`（无 reloc） vs `euroc_600_reloc_skip150_10`（`--reloc 1`），`--skip-after 150 --skip-count 10`（engine 处理 0..150 后跳过 151..160，下一帧为 161；共 590 输入帧，帧号仍是原始 index）。

| | 无重定位 | 有重定位 |
|---|---:|---:|
| TRACKING | 540/590（91.5%） | **572/590（96.9%）** |
| resets / init_restarts / init_frames | 3 / 12 / 35 | **1 / 0 / 6** |
| whole ATE / terminal | 0.1900 m / 0.1671 m | **0.1247 m / 0.0335 m** |
| RPE1s | 0.1400 m/2.82° | 0.1370 m/2.34° |
| rotOA | 16.12° | 18.67°（略差） |
| mean_process / wall | 12.63 ms / 111 s* | 16.59 ms / 24.9 s* |
| reloc 统计 | — | 27 次尝试、**15 次成功**、总 2.74 s、**101.4 ms/次**；40 关键帧 |
*wall 受共享负载影响大，看 mean_proc；reloc 尝试帧的 `reloc_ms` 82–126 ms。

**逐帧诊断（实质成功，但脆弱）**：
- 151：`relocalized=1`，matches 31 / inliers 12 / 10 kfs / 98 ms → 成功恢复位姿；但 152–155 再次 PnP 失败（重定位未成功：matches 0 或 <门槛），156 reset；第一次成功未跨过缺口，但使后续 LOST 仅 5 帧就 reset（无 reloc 时也 reset；有 reloc 后整体 reset 从 3→1）。
- 273–280 连续 8 帧：每帧 PnP 失败→reloc 成功（matches 21–43、inliers 10–23、86–118 ms），以重定位续命；281 起 PnP 恢复（282 后 top-up 累积，tracking 恢复）。
- 295–297、302、304、307 又成功；298–301、303、305–306 失败（inliers 3–7 或 0）→ 但 307 成功后恢复到 589。
- 局限：inliers 仅 10–23（门槛 10）→ 位姿弱、下一帧易再丢；无多关键帧联合/地图扩展；每帧尝试 ~100 ms → 不能频繁；**仅强制丢帧 1 组，自然 LOST 未测**；只对同段关键帧（reset 清库）；未在 Android 实测。

---

## 6. Isaac P0（100 帧，真实轻量场景）
| 运行 | TRACKING | ATE | terminal | rotOA | RPE1s | mean_proc | BA/reloc |
|---|---:|---:|---:|---:|---|---:|---|
| no-BA（=旧基线，SHA 同） | 64/100 | **4.2 mm** | 1.0 mm | 0.42° | 12.0 mm/0.19° | 6.33 ms | — |
| BA | 64/100 | **5.6 mm（变差 +33%）** | 4.8 mm | **0.14°** | 12.9 mm/0.16° | 9.75 ms | 31 次、11.4 ms/次、总 0.35 s |
| `--slam-v2`（BA+reloc） | 64/100 | 5.6 mm | 4.8 mm | 0.14° | 12.9 mm/0.16° | 10.09 ms | BA 31 次；reloc 0 次（无 LOST）；关键帧 12 |
- Isaac 100 帧短/低动态：BA 未改善 ATE（略差 4.2→5.6 mm），rotOA 略好；重定位因无 LOST 未触发；无真实动态可测（沿用 task-30 结论）。**没有 Isaacs 上的 BA/reloc 收益证据**；如实。

---

## 7. 与 SLAM 级 / 参考的差距（已有本机 vs 公开量级）
| 系统 | EuRoC MH01 全序列 ATE | RPE1s | 备注 |
|---|---:|---|---|
| **mono_vo v1.2**（无 mask/无 BA） | 1.5466 m | 0.2294 m/1.84° | task-15；TRACKING 98.4%，resets 3 |
| **mono_vo v2.0 BA** | **1.2800 m** | 0.2349 m/2.20° | TRACKING 95.1%，resets 4，无回环/无重定位 |
| mono_vo v2.0 BA 轻配置 w16/e4/i3 | **2.3562 m** | 0.1967 m/1.57° | TRACKING 98.5%，resets 3，mean_proc≈基线；F3/F4 改善但长窗/后段变差 |
| mono_vo 1.2 + person mask（task-30） | 1.4558 m | 0.1688 m/1.50° | TRACKING 97.8%，resets 4；未与 BA 组合测试（时间不够） |
| **VINS-Fusion**（本机 euroc_eval 参考） | **0.252 m** | **0.0239 m/0.464°** | 紧耦合 stereo+IMU VIO；无发散，覆盖 99.94% |
| ORB-SLAM3（公开文献量级，**非本机复跑**） | ~0.04–0.06 m（mono-inertial） | ~cm/s 级 | 仅量级参考，不作本任务实测 |
- 本 VO 2.0 BA：ATE 仍为 VINS 的 **~5.1×**，RPE1s 平移 **~9.8×**、旋转 **~4.7×**；无回环、无重定位（全序列）、无 IMU、无 BA 后回环/位姿图；TRACKING 95.1%、resets 4，长段漂移 0.4–0.7 m。**未达到“SLAM 级”**；已交付的是 BA+reloc 原型与量化。

---

## 8. 明确未完成 / 限制
1. **回环检测 + 位姿图：未实现、未测试**（无 DBoW/ORB 相似度检索、无 Sim3/SE3 几何验证、无位姿图优化）；**map persistence / multi-segment merge：未实现**（只有 task-30 的 segment_id + 近似锚点，不可用于精度/跨段融合）。
2. BA：无边缘化先验/滑窗优化器（g2o/Ceres 未用；自写 GN+Schur）；仅试了 2 组配置：heavy（**600 与 full 主结果，window24/every2/iters4**）与 light（**window16/every4/iters3**）；heavy 全序列覆盖/后段退化，light 全序列 ATE 反变差、长窗无收益；**没有一组在所有窗口稳定赢**；未与 task-30 动态 mask 组合；未在 Android 测。600 帧 W8 变差、full F7/F8 变差，不能掩盖。
3. 重定位：仅同段 LOST；强制丢帧 1 组；~100 ms/次；inliers 10–23，脆弱；自然 LOST 失败/代价未完整统计；无跨 reset/多段；无重定位后地图扩展；无位姿跳变校验；无 Android 实测。`--skip-after/--skip-count` 仅 host 测试。
4. 未跑：全序列 `--slam-v2`（BA+reloc 联合）、全序列 `--reloc`、自然 LOST 重定位、动态 mask×BA 组合、Android 端任何结果、ORB-SLAM3 本机复跑。**不会伪造这些结果**。
5. 计时：wall 受共享 WSL/其他任务负载影响（如 norel skip wall 111 s vs reloc 25 s 同工作量近似）；以 `mean_process_ms` 与 BA 运行统计为主。BA 全序列 `mean_process` 13.53→20.27 ms 与 600 帧 11.13→24.92 ms 不同（600 帧 BA 触发更密；全序列 BA 1727 次但基线本身更慢/耗时随负载）。
6. 版本兼容：旧 presets 保持 1.2 行为（无 BA/reloc，SHA 不变）；新 presets 打开 BA+reloc；Android 需复制最新 2 文件 + CMake（Eigen/features2d）；接口/字段见 Android 文档。
7. 未做调参/多次重复实验（时间盒 ~85 min）；单次运行结果，存在随机/环境波动（尤其 LOST 位置）。

---

## 9. 产物与复现
**代码**：`include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`、`tools/mono_vo_cli.cpp`、`CMakeLists.txt`；`scripts/compare_slam_windows.py`、`scripts/summarize_slam.py`。
**结果 `results_slam/`**：
- `euroc_600_noba_final/`（最终二进制无 BA/reloc；SHA=旧基线）、`euroc_600_noba/`（早期，同上）、`euroc_600_ba/`（heavy BA，272 runs/7.05 s）、**`euroc_600_ba_w16_e4/`（light BA，126 runs/1.15 s）**、`euroc_600_norel_skip150_10/`、`euroc_600_reloc_skip150_10/`（重定位强制丢帧）。
- `euroc_full_ba/`（heavy 全序列 BA；1727 runs/31.97 s）、**`euroc_full_ba_w16_e4/`（light 全序列 BA；881 runs/7.91 s）**、`common_windows_euroc600_ba.json`、`common_windows_euroc600_ba_w16_e4.json`、`common_windows_euroc_full_ba.json`、`common_windows_euroc_full_ba_w16_e4.json`、`summary_slam.json`、`summarize_slam_log.txt`、`*_log.txt`、`*_eval_log.txt`。
- `isaac_100_noba/`、`isaac_100_ba/`、`isaac_100_slamv2/`。
- 部分被中断的旧产物（`euroc_full_ba` 曾被中断后重跑成功；如 `euroc_600_ba` 旧 stats 列重复问题已通过最终二进制重跑修正）。**所有引用数字均来自最终完成 run**。
**复现**：
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1
# 600 帧：无 BA vs BA
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out results_slam/euroc_600_noba_final --max-frames 600
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out results_slam/euroc_600_ba --max-frames 600 --local-ba 1 --ba-window 24 --ba-every 2 --ba-iters 4
python3 scripts/compare_slam_windows.py --mode 600 --variants "noba=results_slam/euroc_600_noba_final,ba=results_slam/euroc_600_ba" --out results_slam/common_windows_euroc600_ba.json
# 全序列 BA
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out results_slam/euroc_full_ba --max-frames 0 --local-ba 1 --ba-window 24 --ba-every 2 --ba-iters 4
python3 scripts/compare_slam_windows.py --mode full --variants "baseline_v12=results/euroc_mh01_mono_full,ba=results_slam/euroc_full_ba" --out results_slam/common_windows_euroc_full_ba.json
# 重定位强制丢帧
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out results_slam/euroc_600_norel_skip150_10 --max-frames 600 --skip-after 150 --skip-count 10
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out results_slam/euroc_600_reloc_skip150_10 --max-frames 600 --reloc 1 --skip-after 150 --skip-count 10
# Isaac
./build/mono_vo_cli --dataset isaac --data-root ../isaac_sim/out/warehouse_smoke_01 --out results_slam/isaac_100_ba --max-frames 100 --local-ba 1
# 评测：evaluate_mono_vo.py --dataset euroc|isaac --data-root ... --traj ... --run ... --frames ... --out .../metrics.json
python3 scripts/summarize_slam.py
```
*所有 EuRoC/Isaac 运行使用真实数据；GT 只在 `evaluate_mono_vo.py` 中使用；`--skip-after/--skip-count` 是仅为重定位测试的 host CLI 选项。*

---

## 10. Android v6.0.0（code15）集成与 API35 AVD 实测 — android-build 报告（2026-12-29，非本任务 host 数字）

**来源**：android-build 消息 + `xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/`（已核对：`README_V6_SEMANTIC_NEARFIELD.md` §4、`device-run/v60-session-slamv2.log`、`verification.json` = PASS **69/69**、`not_tested` 列表）。**仅在 API35 x86_64 AVD（2048 MB，1080×2340）**、**120 帧 EuRoC 回放**；**无 Android GT/ATE/RPE**；物理真机/arm64 运行/长序列/自然 LOST 均未测。以下为 android-build 实测（本报告仅转述并解读，不冒充 host 结果）：

- **集成事实**：mono_vo **2.0.0** 已复制进 Android v6.0.0/code15；CMake 加 **Eigen3 header-only**（`third_party/eigen`）；**features2d** 由既有 `libopencv_java4.so`/SDK 提供，链接成功、`cv::ORB` 可用；**JNI 保持 HDR=48**，采用 `nativeCreate(..., preset, slamFlags)`（bit0=BA, bit1=reloc；0=旧默认路径）+ **`nativeSlamStatsJson(handle)`** 返回 20 个新统计（HDR 48→68 的替代方案）；旧 `nativeProcess`/`nativeProcessWithBoxes` 签名不变。`slamFlags=1` 用 **light BA（w16/e4/i3）**；`slamFlags=2` 用**降载 reloc**（ORB 600 / try 5 / db 20 / every 8）。UI 两个开关默认 OFF；切换会关闭并重建引擎。
- **A/B 结果（120 帧 EuRoC 回放；3 次均 auto on-device + auto-open；无 GT）**：
  | 运行 | BA / reloc 统计 | poses/tracking | map points | 回放 elapsed | on-device 重建 |
  |---|---|---:|---:|---:|---|
  | 基线 flags=0 | — | **113 / 113** | 780（37 KF） | 2333 ms / 51.42 fps | 24,681V / 41,935T / 6,136 ms ≈ v5.0/v5.1 基线几何 |
  | **BA light ON**（reloc 关） | **BA 实跑 25 次、158.7 ms（≈6.35 ms/次）**，ba_poses 14、最大 ba_obs 3,463 | **113 / 113** | **752** | **2701 ms / 44.42 fps（+15.8%）** | **23,941V / 41,448T / 7,444 ms**；voxel/inlier 变化 → 几何与基线不同 |
  | **reloc ON**（BA 关） | kfStored **16**；**relocAtt=0 / ok=0**（120 帧无 LOST；未暴露强制丢帧）→ 只验证关键帧库+统计 | 113 / 113 | 780 | **3011 ms / 39.85 fps（+29.0%）** | 24,681V / 41,935T / 7,725 ms（几何=基线） |
  - 日志证据：`SLAMV2 REPLAY_DONE baExp=true ... baRuns=25 baMs=158.7 relocAtt=0 relocOk=0 kfStored=0`；reloc 运行 `... relocAtt=0 relocOk=0 ... kfStored=16`；基线 flags=0 时 `ENGINE_CREATED ... slamFlags=0`，无 SLAMV2 帧统计（默认 OFF 生效）。
- **解读（重要）**：
  1. **BA light 在 Android 上真实运行且改变了几何**（map 780→752、mesh 24,681→23,941；BA 25 次/158.7ms）；poses/tracking 113/113 保持；但**无 GT → 不能判断精度变好还是变坏**；回放 elapsed +15.8%、on-device 重建 +21%（6136→7444 ms）——单次 A/B 有噪声，但说明非免费。host 的 light BA 结论（600 ATE −14% 但全序列 ATE +52% 更差）仍适用，默认 OFF 合理。
  2. **reloc ON 即使 0 次尝试也使回放 elapsed +29%（2333→3011 ms）、on-device +26%（6136→7725 ms）**——关键帧 ORB（每 8 帧、ORB 600）+ 每帧统计/切换的成本在 AVD 上明显；**且重定位尝试/成功路径在 Android 上完全未触发（120 帧无 LOST，无强制丢帧接口）→ Android 端 reloc 效果/恢复/耗时仍未被验证**。建议后续若开 reloc：进一步降关键帧频率（如 every 12–16）、ORB features（400–500）、仅跟踪稳定时建库/延迟计算描述子，或仅在检测到 LOST 时才建库；并做真机/有 LOST 场景实测。
  3. **Android 验收 69/69 PASS**，但 `not_tested` 明确包括：重定位尝试/成功与耗时、BA heavy/default/全序列、BA×reloc、BA×动态 mask、GT ATE/RPE、回环/位姿图/持久化/跨 reset、物理真机/arm64 运行、长时热稳定等。**不宣称 Android 端精度收益或 SLAM 级**；与 host 结论一致（默认 OFF、实验开关、混合证据、无回环/持久化）。
- **对 host 报告的影响**：host 结论不变；新增了“Android 集成可运行 + 默认 OFF 基线逐位一致 + light BA 实际运行/改变几何 + reloc 降载仍+29% 开销且成功路径未触发”的集成侧证据。`summary_slam.json` 的 `android_ondevice_reported` 记有来源与数字。

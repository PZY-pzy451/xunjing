# dense_refine 实测报告 — task-40 B3（多视图深度一致性 + 法向/平面先验 + 边缘滤波）

**日期：** 2026-12-28　**范围：** 在 task-32 Isaac P0 的 **MiDaS v2.1 small 256 + ORACLE per-frame inverse-depth affine + GT poses** TSDF 基线上，实现并定量评估多视图一致性过滤、边缘保持滤波、法向/RANSAC 平面先验吸附、浮片裁剪，以及 oracle 像素选择上界；EuRoC 无 GT 定性。只写 `dense_refine/`，未改其他目录。**Android 未集成**（收益有限，见 §6）。

## 0. 结论摘要

| 变体（完整采样；与 task-32 同定义） | GT→mesh mean | median | @2cm | @5cm | mesh→GT | Chamfer | comps |
|---|---:|---:|---:|---:|---:|---:|---:|
| **GT depth 上界**（task-32） | **5.19 mm** | 3.01 mm | **97.8%** | 99.1% | 10.85 mm | 16.04 mm | 66 |
| **MiDaS+oracle 基线** | **348.7 mm** | 244.9 mm | **7.9%** | 15.3% | 114.8 mm | 463.6 mm | 235 |
| + RGB/深度 bilateral | 348.9 mm (+0.1%) | 244.7 mm | 7.9% | 15.2% | 114.4 mm | 463.4 mm | 226 |
| + 多视图一致性过滤（MV） | **339.7 mm (−2.6%)** | 238.2 mm | 8.7% (+0.8pp) | 16.5% | 113.9 mm | 453.7 mm (−2.1%) | 229 |
| + MV + bilateral | 340.1 mm (−2.5%) | 238.4 mm | 8.7% | 16.4% | 113.5 mm | 453.6 mm | 214 |
| **+ MV + bilateral + 法向/平面 RANSAC 吸附** | **265.0 mm (−24.0%)** | **133.4 mm** | **19.8% (+11.9pp, 2.51×)** | **33.6% (+18.3pp)** | **106.0 mm (−7.7%)** | **371.0 mm (−20.0%)** | 228 |
| 上者 + 连通分量浮片裁剪（≥50 面） | 266.1 mm (−23.7%) | 136.4 mm | 19.8% | 33.4% | 105.5 mm | 371.6 mm | **22** |

- **最大增益来自平面先验吸附**：GT→mesh mean **−24.0%**、@2cm **7.9%→19.8%**（2.51×）、@5cm 15.3→33.6%、Chamfer **−20.0%**、mesh→GT −7.7%；但距 GT 深度上界（5.19 mm/97.8%/16.04 mm）仍差 **51× / 23×**，也达不到 oracle 像素过滤的 @2cm 42.1%。
- **MV 一致性单独收益有限**（−2.6% mean / +0.8pp @2cm）：保留 94.8% 像素，平滑系统偏差跨帧仍一致；oracle 诊断 kept |err| 0.885 m vs rejected 1.350 m。bilateral 无效（348.9 mm）。
- **浮片裁剪**只改善拓扑（分量 235→229→228→22），精度基本不变（Chamfer 371.0→371.6 mm）。
- **根本瓶颈 = MiDaS 深度本身**：对齐后深度 vs GT：mean |err| **0.926 m**、median 0.569 m、@2cm **2.7%**、@5cm 6.6%、@10cm 12.6%。**DA V2 20 帧 oracle**（task-32）：MAE 0.444 m / AbsRel 0.072 / δ1 0.947（MiDaS 0.927/0.193/0.631）→ 更强深度是更有效路线，但仍远离厘米级；GT 上界证明 TSDF/MC 引擎不是瓶颈。**结论：MiDaS + 后处理无法达到米制稠密重建质量；本改进不足以支撑 v6 生产集成。**
- **EuRoC 定性（无 GT）**：同 MV 规则覆盖率仅 **18.6%**（6.2–48.5%），masked TSDF 24,310 V/36,958 T vs 基线 42,025 V/70,735 T；阈值不可跨域照搬，无 GT 不能判精度。

## 1. 输入与基线（只读）

- `dense_eval_isaac/out/recon_inputs/midas_invd_oracle_all/`：100 cam0 帧 640×480 RGB + 对齐深度（float32 米，0=invalid）+ GT poses；深度=task-25 MiDaS v2.1 small 256，每帧 **ORACLE inverse-depth affine** `1/z=a·disp+b`（GT 深度拟合；任务-32 基线，非部署）。本任务所有变体都从这组对齐深度出发（同一 baseline，公平后处理对比）。
- GT 深度 `isaac_sim/out/warehouse_smoke_01_depth/depth_gt/cam0/*.npy`（z-depth 米）；poses `camera_poses.csv`；K=480/480/320/240；ROI x[0,5.2] y[-2.45,2.45] z[0,2.88] m；dense_recon `--max-dim 180 --trunc-voxels 4 --min-weight 2 --depth-max 20` → voxel 29.05 mm，trunc 11.6 cm。
- **GT 仅用于评估**（以及单独标注的 oracle 诊断/像素选择上界）；MV、bilateral、法向/平面检测/吸附、浮片裁剪均不使用 GT 深度。poses 用 GT（与基线相同）。输入深度已米制/已按 GT oracle 对齐，故本实验不回答“无 GT 尺度”问题；那是 task-26/29 的问题。
- 复现脚本：`scripts/refine_isaac.py`（WSL python3+cv2+numpy）；`scripts/euroc_qualitative.py`；评估 `scripts/evaluate_refine.py`（trimesh 全采样）与 `scripts/evaluate_refine_light.py`（numpy 轻量全表）。

## 2. 方法（真实实现，代码见 `scripts/refine_isaac.py`）

### 2.1 多视图深度一致性（MV）
- 每帧 i 取邻帧 j∈{i±4,i±8,i±16}（最多 6 个；i∈0..99 裁剪）；MiDaS 对齐深度反投影到世界（米，GT poses）。
- 世界点投影到 j：`z_pred`；采样 j 对齐深度 `d_j` 与 RGB。遮挡判定：`z_pred > d_j + (0.08+0.03·d_j)` → 视为被 j 中前景遮挡（不算支持也不算冲突）。可见像素计算 `rel=|z_pred−d_j|/z_pred`、`photo=mean|RGB_i−RGB_j|`。
- 支持：`rel≤0.12 且 photo≤45`；冲突：`rel>0.25 且非遮挡`；保留：`support≥2 且 support≥conflict`。输出 mask、覆盖率、support/conflict，并写 `work/mv_stats.json`、`work/mv_masks.npz`、示例 `work/mv_masks/mask_*.png`、`figures/mv_masks_sheet.png`。
- **实现结果**：100 帧覆盖率 mean **94.8%**（min 73.2% max 100%）；mean support **4.24**/6，conflict **0.04**。oracle 诊断（GT 只用于诊断，不参与 mask）：kept mean|err| **0.885 m**，rejected **1.350 m** → 过滤有选择性但仅筛掉 5.2% 像素，且被保留下来的多数仍 >0.5 m 误差（平滑偏差跨帧一致）。

### 2.2 边缘保持滤波
- 归一化 bilateral：`num=bilateral(depth·valid, d=7, σcolor=0.22 m, σspace=5)`，`den=bilateral(valid, d=7, σcolor=10, σspace=5)`，`out=num/den`（valid 且 den>0.25），invalid 保持 0。仅作用于已对齐深度，不改变尺度。
- 结果：几乎无影响（mean 348.7→348.9 mm，Chamfer 463.6→463.4 mm）→ 误差是系统性的而非高频噪声；bilateral 与 MV 组合也无额外收益。

### 2.3 法向 / RANSAC 平面先验 + 吸附
- 法向：深度→相机系点云，中心差分切向量叉积，朝相机定向，转世界（`normals_world`；用于平面检测/诊断）。
- RANSAC 平面：在 MV+bilateral 深度、隔帧 stride 4 的世界点上采样 40,000 点；顺序 RANSAC 5 个平面（8 cm 阈值，每次 600 次三点假设，内点 SVD 重拟合、移除内点）→ 实际找到 **5 个平面**：内点 6,170 / 6,133 / 5,850 / 3,059 / 2,532；其中 1 个水平（n≈(−0.027,0.058,0.998), d≈0.085），4 个垂直/倾斜（墙/货架类；|nz|<0.85）。见 `work/planes.json`。
- 平面吸附：对每帧每平面，若像素世界点距平面 ≤8 cm，且沿该相机射线与平面交点深度与原深度差 ≤35 cm、交点在前方，则把深度替换为平面交点深度（可多平面竞争取最近）。共 **16,746,390 像素-平面指派**（平均 ≈55% 像素有吸附；多帧/多平面累计）。写入 `mv_bilat_plane` 深度。
- 说明：平面来自 MiDaS 自身（无 GT），阈值 8cm/35cm/5 平面为本题场景设定；吸附显著改善地面/墙面的大面积结构，但不保证泛化（EuRoC 未用）。

### 2.4 浮片裁剪（mesh 后处理）
- 对 `recon_mv_bilat_plane/dense_mesh.ply` 按顶点连通分量保留面数 ≥50 的分量（`prune_ply_components`），写 `out/recon_mv_bilat_plane_pruned/dense_mesh.ply`（V 59,406→57,938，T 110,713→109,436，分量 **228→22**）；xmesh/points 未重生成（仅 mesh 评测；meta 已更新计数）。

### 2.5 Oracle 像素选择上界（不可部署，诊断）
- 用 GT 深度保留 |d_midas−d_gt|≤0.08 m / ≤0.15 m 的像素：保留占有效像素 **10.04% / 18.20%**；TSDF 变体 `recon_oracle_err08/15`。该变体使用 GT 深度，仅用于回答“像素过滤理论上限到哪”。

## 3. 指标定义与评测

与 task-32 `evaluate_recon.py` 相同：GT cam0 stride 4、ROI 内 1,131,102 点；1.2M 面积加权 mesh 采样+全部顶点；400k mesh→GT；cKDTree 最近距离；seed 1234。GT→mesh=完整度/覆盖率（低好）；mesh→GT=准确度/浮片（低好）；Chamfer=两者均值；F=调和平均。
- **完整采样评估**：`build/eval_refine.log`（原 `evaluate_refine.py`，trimesh 采样；gt_all/baseline/bilateral/mv/mv_bilat/mv_bilat_plane/pruned 7 例完成；oracle 两例在 Windows Python 中因内存不足未完成）。基线复算 348.7 mm/7.9%/463.4 mm、235 comps，GT 5.2 mm/97.8%/16.0 mm/66 comps，与 task-32 参考 348.7 mm/7.9%/463.6 mm 与 5.19 mm/97.8%/16.04 mm 一致 → 评测口径对齐。
- **轻量评估**：`scripts/evaluate_refine_light.py`（GT stride 8→282,556 点；250k 面采样+顶点；100k mesh→GT；seed 1234；numpy fast sampling）9 例全完成（200 s），`results/refine_summary_light.md`、`results/refine_recon_metrics_light.json`、`results/refine_metrics.json.light_sampling`。轻量基线 352.0 mm/7.7%/469.1 mm、GT 7.5 mm/97.3%/22.5 mm（采样 floor 偏高），用于同表相对比较。

## 4. 完整结果

### 4.1 完整采样（主表；见 §0）

基线 348.7/244.9/7.9%/15.3%/114.8/463.6/235 → 平面吸附 265.0/133.4/19.8%/33.6%/106.0/371.0/228：**mean −83.7 mm（−24.0%）、median −111.5 mm、@2cm +11.9pp（2.51×）、@5cm +18.3pp、mesh→GT −8.8 mm（−7.7%）、Chamfer −92.6 mm（−20.0%）**。MV 单独 339.7 mm（−9.0 mm，−2.6%）/@2cm +0.8pp/Chamfer −9.7 mm（−2.1%）；bilateral +0.2 mm；MV+bilateral 340.1 mm；pruned 266.1 mm/19.8%/371.6 mm，comps 228→22。

### 4.2 轻量评估全表（9 例；同采样口径比较）

| case | V | T | GT→mesh mm | med mm | @1cm | @2cm | @5cm | mesh→GT mm | Chamfer mm | F@2cm | comps | boundary | nonmfd |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| gt_all | 44,631 | 82,277 | 7.47 | 5.68 | 85.3% | 97.3% | 99.2% | 15.04 | 22.51 | 0.889 | 66 | 6,879 | 0 |
| baseline midas_invd_oracle_all | 35,132 | 64,009 | 351.98 | 246.90 | 4.3% | 7.7% | 15.1% | 117.10 | 469.08 | 0.084 | 235 | 6,035 | 10 |
| bilateral | 35,164 | 64,278 | 352.21 | 246.75 | 4.3% | 7.7% | 15.0% | 116.96 | 469.17 | 0.084 | 226 | 5,854 | 8 |
| mv | 33,759 | 61,209 | 343.35 | 240.59 | 4.9% | 8.5% | 16.3% | 115.54 | 458.89 | 0.092 | 229 | 6,043 | 4 |
| mv_bilat | 33,609 | 61,150 | 343.66 | 240.72 | 4.9% | 8.5% | 16.2% | 115.27 | 458.93 | 0.093 | 214 | 5,834 | 6 |
| **mv_bilat_plane** | **59,406** | **110,713** | **268.64** | **135.50** | **7.0%** | **19.1%** | **33.2%** | **108.27** | **376.92** | **0.147** | 228 | 8,005 | 2 |
| mv_bilat_plane_pruned | 57,938 | 109,436 | 269.71 | 138.23 | 7.1% | 19.1% | 33.1% | 108.20 | 377.91 | 0.147 | **22** | 6,806 | 2 |
| oracle_err08 (GT 选择) | 16,103 | 26,938 | 272.67 | 50.88 | 27.7% | **42.1%** | 49.9% | 11.80 | 284.47 | 0.576 | 106 | 5,236 | 0 |
| oracle_err15 (GT 选择) | 17,293 | 28,607 | 228.01 | 86.15 | 16.3% | 28.0% | 43.0% | 23.15 | 251.15 | 0.383 | 154 | 5,819 | 2 |

- 轻量 vs 完整采样：基线 352.0 vs 348.7 mm（+0.9%）、GT 7.47 vs 5.2 mm（采样 floor）、plane 268.6 vs 265.0 mm（+1.4%）；排序/百分比增益一致（plane 相对基线 mean −23.7%，完整 −24.0%）。**主结论用完整采样，轻量表只用于 oracle 及拓扑/F 分数（完整评估未输出 F@2cm/边界）。**
- Oracle 像素选择：保留 10%/18% 像素时，GT→mesh mean 272.7/228.0 mm、@2cm 42.1%/28.0%、Chamfer 284.5/251.2 mm、mesh→GT 11.8/23.1 mm、F@2cm 0.576/0.383；GT 上界 5.19 mm/97.8%/16.04 mm。**即便 GT-oracle 像素筛选也远达不到 GT 上界（@2cm 42.1% << 97.8%；mean 272.7 >> 5.19 mm）→ 只过滤像素不足以修复单目深度。**

### 4.3 为什么提升有限（归因）

1. 对齐后 MiDaS 深度本身：mean |err| **0.926 m**、median 0.569 m、@2cm 2.7%、@5cm 6.6%、@10cm 12.6%、@20cm 23.3%（更全面的 dense_eval_isaac 统计）。TSDF 将这种深度误差映射成 348.7 mm GT→mesh 与 7.9% @2cm；后处理只能改善结构一致的部分。
2. MV 一致性保留 94.8% 像素；平滑偏差满足多视几何（oracle kept 0.885 m 仍大）；若收紧阈值→覆盖暴跌（EuRoC 18.6%）。所以 MV 单独仅 −2.6%。
3. RANSAC 平面吸附把 ~55% 像素拉回主平面：地面/墙面覆盖率与大尺度结构改善，@2cm 翻 2.5 倍；但平面由深度估计、误差 ~米级，平面位置偏差 + 非平面物体/货架仍错 → 只能到 19.8% @2cm、265 mm mean。
4. 浮片裁剪只改小分量（228→22），精度几乎不变；边界仍 8,005（plane 变体更多三角、边界更多，轻量拓扑 pruned boundary 6,806 vs 基线 6,035）。
5. **route**：GT 上界 5.19 mm/97.8%/16.04 mm 表明 TSDF+MC 引擎在正确深度下很好 → 核心是深度。DA V2 20 帧 oracle：MAE 0.444 m/AbsRel .072/δ1 .947（MiDaS 同 20 帧 .927/.193/.631；task-32）→ 更强深度模型是有效路线，但 0.444 m 仍远超 cm 级；需 GT/深度传感器或更强多视几何+模型。**本任务不声称 MiDaS 后处理可做米制稠密重建。**

## 5. EuRoC 定性（无 GT）
- 57 关键帧 task-26/29 对齐深度（undistorted pinhole, VO units, `dense_recon/work`）；同 MV 阈值/邻帧 ±2/4/8：**覆盖率 mean 18.6%（min 6.2%，max 48.5%）**，mean support **0.78**/6、conflict **1.02** → 大多数像素不一致（VO 漂移、尺度不稳定、噪声）；与 Isaac oracle 对齐 94.8% 形成对照，阈值不可跨域照搬。
- MV-masked TSDF：**24,310 V / 36,958 T**（基线 42,025/70,735，−42% V/−48% T）；boundary 10,982（基线 11,563）、nonmanifold 26（40）。**无 GT，无法判断精度是否改善**；仅说明在真实 EuRoC 上该 MV 过滤过严、大幅减面；不作为精度改进结论。掩码图 `figures/euroc_mv_mask_*.png`；统计 `work/euroc_mv_stats.json`；mesh `out/recon_euroc_mv/`。

## 6. 资产、可集成 API、android
- 改进资产：`out/recon_mv_bilat_plane/`（**59,406 V / 110,713 T**；`dense_mesh.ply` 3.04 MB、`dense.xmesh` 2.46 MB、`dense_points.ply`、`dense_meta.json`、preview）；`out/recon_mv_bilat_plane_pruned/`（仅裁剪后的 `dense_mesh.ply`，V 57,938/T 109,436，comps 22；xmesh/points 未重生成）；`out/recon_mv/`、`out/recon_bilateral/`、`out/recon_oracle_err08/15/`、`out/recon_euroc_mv/`。这些是 **Isaac P0 MiDaS+oracle 对齐** 实验网格（非 EuRoC/非 v6 生产资产）。
- 可复用 API（Python，无第三方重依赖，`scripts/refine_isaac.py`）：`multi_view_masks(depths,imgs,poses,out_work)`、`bilateral_filter(d)`、`normals_world(d,R)`、`ransac_planes(depths,masks,poses,...)`、`plane_snap(depths,masks,poses,planes,...)`、`prune_ply_components(...)`；可作为 host 后处理/未来 depth 模型路线参考；未封装为 C++/JNI。
- **android/v6：不建议集成**。相对改善明显（@2cm 2.51×、Chamfer −20%），但绝对质量仍 265 mm mean / 19.8% @2cm / 8,005 boundary / 2 nonmanifold，且平面阈值/场景调参、依赖 oracle GT 对齐输入；与 v5 的 24,681 V/41,935 T、灰度、on-device 场景不同。可作研究对照/后续“DA V2+平面先验”路线依据（未集成、未声称）。
- 未做：DA V2 TSDF mesh 实测（仅引用 task-32 深度指标）、全采样 oracle 例、跨场景参数 sweep、平面区域网格重网格、时序尺度联合优化、Android。

## 7. 交付/复现
```
dense_refine/
  scripts/refine_isaac.py, euroc_qualitative.py, evaluate_refine.py, evaluate_refine_light.py,
          evaluate_refine_fast.py, eval_lib.py
  results/refine_metrics.json, refine_summary.md/.json, refine_summary_light.md/.json,
          refine_recon_metrics_light.json
  figures/{mv_masks_sheet.png,baseline_vs_plane_views.png,euroc_mv_mask_*.png}
  work/{mv_masks.npz,mv_stats.json,mv_masks/,planes.json,normal_plane_stats.json,euroc_mv_stats.json,...}
  out/recon_{gt_all,midas_invd_oracle_all,bilateral,mv,mv_bilat,mv_bilat_plane,
             mv_bilat_plane_pruned,oracle_err08,oracle_err15,euroc_mv}
  build/{refine_variants.log,refine_recon.log,finish_recon.log,eval_refine.log,
         eval_refine_light.log,euroc_qualitative.log,recon_*.log}
  README.md / REPORT.md / benchmark.json
```
复现：见 README §快速开始；`refine_isaac.py --stage variants`（23 s）→ `--stage recon`（每 TSDF 6–8 s）→ `evaluate_refine_light.py`（~200 s，Windows Isaac Python）→ `euroc_qualitative.py`（~30 s）。

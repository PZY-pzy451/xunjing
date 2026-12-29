# dense_refine — task-40 B3：多视图深度一致性 + 法向/平面先验 + 边缘滤波（Isaac GT 定量）

在 task-32 的 **MiDaS+oracle 反深度仿射对齐 TSDF 基线**上（Isaac P0 真实 GT 深度/位姿、100 cam0 帧、米制 Z-up、640×480、voxel 29.05 mm、maxDim 180、trunc 4、minWeight 2），真实实现并定量评估：
1. **多视图深度一致性过滤**（重投影到 6 个相邻帧 ±4/8/16；深度相对误差 ≤12%、RGB 光度差 ≤45 为支持；遮挡区不计冲突；≥2 支持且支持≥冲突保留；输出 mask/覆盖率）；
2. **边缘保持滤波**（深度/RGB 引导的归一化 bilateral，d=7, σcolor=0.22 m, σspace=5）；
3. **法向/平面先验**：深度法向 + 在 MV+bilateral 世界点上做 RANSAC 平面检测（5 平面，8 cm 阈值，40k 采样），对靠近平面的像素沿相机射线**吸附到平面**（|dist|≤8cm，位移≤35cm）+ 连通分量**浮片裁剪**（≥50 面）；
4. **Oracle 像素选择上界**（仅诊断：用 GT 深度保留 |err|≤0.08/0.15 m 的 MiDaS 像素，不可部署）；
5. EuRoC（无 GT）定性：同一 MV 规则应用于 57 KF 对齐深度 → 覆盖率/网格变化（不宣称精度）。

> **一句话结论（真实实测）：** 纯 MV 一致性只小幅改善（mean 348.7→339.7 mm，−2.6%；@2cm 7.9→8.7%）；bilateral 无效（348.9 mm）；**主要增益来自 RANSAC 平面吸附：mean 348.7→265.0 mm（−24.0%）、@2cm 7.9→19.8%（+11.9pp，2.51×）、Chamfer 463.6→371.0 mm（−20.0%）、mesh→GT 114.8→106.0 mm（−7.7%）**；但距 GT 深度上界（5.19 mm / 97.8% / 16.04 mm）仍差 51×/23×，且不如 oracle 像素过滤的 @2cm 42.1%；**MiDaS 单目深度系统偏差（mean |err| 0.926 m，仅 2.7% 像素 ≤2cm）是根本瓶颈，后处理无法达到厘米级**。浮片裁剪把分量 228→22，但精度基本不变（Chamfer 371.0→371.6 mm）。**不集成 v6**；成果为方法/评测/改进资产原型。

## 快速开始（host WSL + Windows Isaac Python）
```bash
cd '/mnt/d/视觉仓储/xunjing/slam-research/dense_refine'
# 1) MV 一致性 + bilateral + RANSAC 平面 + 变体深度（约 23 s，WSL python3+cv2+numpy）
python3 scripts/refine_isaac.py --stage variants
# 2) 变体 TSDF+MC（复用 dense_recon C++ 引擎 /tmp/xunjing_dense_recon/dense_recon；6 个重建约 6-8 s/个）
python3 scripts/refine_isaac.py --stage recon        # 或分步（见 build/finish_recon.log）
# 3) 全采样评估（较慢；可能内存紧张）：D:\isaacsim\6.2.0\python.bat scripts\evaluate_refine.py
#    推荐轻量评估（低内存，均采样；~200 s）：D:\isaacsim\6.2.0\python.bat scripts\evaluate_refine_light.py
# 4) EuRoC 定性（57 KF MV 覆盖 + masked TSDF）
python3 scripts/euroc_qualitative.py
```
输入只读：`../dense_eval_isaac/out/recon_inputs/midas_invd_oracle_all/`（task-32 MiDaS+oracle 对齐深度/图像/GT 位姿）、`../isaac_sim/out/warehouse_smoke_01_depth/`（GT 深度，仅评测/oracle 诊断）、`../isaac_sim/out/warehouse_smoke_01/camera_poses.csv`、`../dense_recon/work`（EuRoC 57KF）。**所有非 oracle 变体不使用 GT 深度**；GT 只用于评估/oracle 上界诊断。

## 主要结果（完整采样，与 task-32 同定义：GT cam0 stride 4；1.2M 面采样+顶点；400k mesh→GT；seed 1234）

| 变体 | V | T | GT→mesh mean | median | @2cm | @5cm | mesh→GT | Chamfer | comps |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| GT depth 上界（task-32） | 44,631 | 82,277 | **5.19 mm** | 3.01 | 97.8% | 99.1% | 10.85 mm | 16.04 mm | 66 |
| **MiDaS+oracle 基线** | 35,132 | 64,009 | **348.7 mm** | 244.9 | 7.9% | 15.3% | 114.8 mm | 463.6 mm | 235 |
| + 边缘 bilateral | 35,164 | 64,278 | 348.9 mm (+0.1%) | 244.7 | 7.9% | 15.2% | 114.4 mm | 463.4 mm | 226 |
| + MV 一致性 | 33,759 | 61,209 | **339.7 mm (−2.6%)** | 238.2 | 8.7% | 16.5% | 113.9 mm | 453.7 mm (−2.1%) | 229 |
| + MV + bilateral | 33,609 | 61,150 | 340.1 mm (−2.5%) | 238.4 | 8.7% | 16.4% | 113.5 mm | 453.6 mm | 214 |
| **+ MV + bilateral + 法向/平面 RANSAC 吸附** | **59,406** | **110,713** | **265.0 mm (−24.0%)** | **133.4** | **19.8%** | **33.6%** | **106.0 mm** | **371.0 mm (−20.0%)** | 228 |
| 上者 + 浮片裁剪（≥50 面） | 57,938 | 109,436 | 266.1 mm (−23.7%) | 136.4 | 19.8% | 33.4% | 105.5 mm | 371.6 mm | **22** |

- 完整采样评估来自 `build/eval_refine.log`（trimesh 采样版；oracle 两例因 Windows Python 内存限制未跑完）；**轻量降采样评估**（GT stride 8、250k 面采样、100k mesh→GT）9 例全跑完：`results/refine_summary_light.md` / `results/refine_metrics.json`。轻量基线 352.0 mm/7.7%/469.1 mm 与全采样 348.7/7.9%/463.6 一致（采样噪声），用于相对比较；关键结论一致（plane 268.6 mm/19.1%/376.9 mm）。**oracle 像素选择**仅轻量评估：`oracle_err08`（保留 10.0% 有效像素）→ GT→mesh 272.7 mm、median 50.9 mm、@2cm **42.1%**、@5cm 49.9%、mesh→GT 11.8 mm、Chamfer 284.5 mm、F@2cm 0.576；`oracle_err15`（18.2% 像素）→ 228.0 mm/@2cm 28.0%/Chamfer 251.2 mm。**即使完美像素过滤也达不到 GT 上界（@2cm 42.1% vs 97.8%）**，且覆盖极低。

## 为什么只提升到 19.8% @2cm（诚实分析）

- **深度本身**：MiDaS+oracle 对齐深度 vs GT 深度（像素级诊断）：mean |err| **0.926 m**、median 0.569 m、@2cm **2.7%**、@5cm 6.6%、@10cm 12.6%、@20cm 23.3% → 大多数像素本身远离 GT；TSDF 只是把它变成表面。
- **MV 一致性**：保留 **94.8%** 有效像素（min 73.2%、max 100%）；平均支持 4.24/6、冲突仅 0.04；oracle 诊断 kept mean|err| 0.885 m vs rejected 1.350 m → 只能筛出少量最差像素，**平滑的系统性深度偏差跨帧重投影仍“一致”**，因此仅 −2.6%。阈值加严会降覆盖且不解决偏差。
- **平面先验为何有效但有限**：RANSAC 找到 5 个主平面（1 水平、4 垂直/倾斜；40k 采样；内点 6,170/6,133/5,850/3,059/2,532；8 cm 阈值）：把约 **16.75M 像素-平面指派**（平均约 55% 像素）沿射线吸附到平面（位移≤35cm）。这把大量噪声/弯曲表面拉回地面/墙面结构，所以 GT→mesh/@2cm/Chamfer 明显改善；但 MiDaS 深度误差远超平面阈值（~1 m 级），平面来自 MiDaS 本身（无 GT），吸附后仍偏离真实平面很多；且阈值/平面数在本场景调过，**泛化到其他场景（EuRoC）不成立**。
- **浮片裁剪**（连通分量 ≥50 面）：228→22 分量，boundary 8,005→6,806（轻量拓扑）/nonmanifold 2；但最大分量占绝大部分，裁掉的少量浮片对 GT→mesh/Chamfer 影响 ~1 mm 量级，**主要价值是拓扑清洁/渲染，不是精度**。
- **路线**：GT 深度上界（5.19 mm/97.8%）说明 TSDF/MC 引擎本身很好；**瓶颈是单目深度**。DA V2 20 帧 oracle（task-32）：MAE **0.444 m**、AbsRel 0.072、δ1 0.947（MiDaS 0.927/0.193/0.631）→ 更强深度模型可大幅改善，但仍远离厘米级；要米制级稠密重建需真实深度传感器/GT 深度或强多视图几何优化 + 更好深度模型，而非仅后处理。

## EuRoC 定性（无 GT；57 KF，task-26/29 对齐深度；VO relative_unit）

- 同 MV 规则（±2/4/8 关键帧、depth≤12%、photo≤45、support≥2）：**覆盖率仅 18.6%（min 6.2%、max 48.5%）**，平均支持 0.78/6、冲突 1.02 → 真实 EuRoC（VO 漂移 + 跨帧尺度不稳 + 单目相对深度误差）上**多数像素被判不一致**；与 Isaac（oracle 对齐、覆盖率 94.8%）形成鲜明对比，阈值不可跨域照搬。
- 掩码后 TSDF（maxDim 160、minWeight 3、trunc 4）：**24,310 V / 36,958 T**（基线 42,025 V / 70,735 T；−42%），boundary 10,982 / nonmanifold 26（基线 11,563 / 40）；**无 GT，不能判断精度是否改善**，仅说明一致性过滤在真实 EuRoC 上过于严格/大幅减面，不作为改进结论；若需 EuRoC 上使用，应改用自适应阈值 + 多帧尺度联合优化（未做）。
- 掩码图：`figures/euroc_mv_mask_*.png`；统计 `work/euroc_mv_stats.json`；masked mesh `out/recon_euroc_mv/`；日志 `build/euroc_qualitative.log`。

## 局限 / 未做

1. **Isaac 评测使用 oracle per-frame 反深度仿射对齐深度**（与基线相同输入；GT 只用于对齐/评估/oracle 诊断，非部署）；所以本结果衡量的是“后处理能改善多少”，不是无 GT 部署精度。真实 EuRoC 部署版（task-26/29）的 MV 过滤仅 18.6% 覆盖且无 GT 验证。
2. 平面吸附阈值（8 cm/35 cm/5 平面）在 Isaac 场景调过；未做跨场景/跨参数敏感性系统 sweep（时间盒）；未把平面先验改成全自动鲁棒参数；EuRoC 上未使用平面吸附。
3. 未完成：全采样 oracle 两例（仅轻量评估）、DA V2 20 帧 TSDF mesh 实测（仅引用 task-32 深度指标）、平面区域重网格/法向平滑网格后处理（只做平面吸附+连通分量裁剪）、时序尺度联合优化（MV 只做一致性过滤，未重估 a/b）、Isaac 新轨迹泛化、Android 集成。
4. 指标为 **in-sample**（TSDF 用同 100 帧，GT 参考同 100 帧）；GT 上界 vs 方法仍为其一；采样: 全采样基线与 task-32 一致（±0.2 mm/0.1pp），轻量评估用于 9 例完整表（数字略高，需按同表比较）。
5. 改进资产 `out/recon_mv_bilat_plane/`（59,406 V/110,713 T，xmesh 2.46 MB，PLY 3.04 MB）是 **MiDaS oracle 对齐 + MV + bilateral + 平面吸附**的实验网格；仍 265 mm mean、19.8% @2cm、boundary 8,005，**不适合作为 v6 生产资产**；`out/recon_mv_bilat_plane_pruned/` 仅有裁剪后的 `dense_mesh.ply`（xmesh/points 未重新生成，meta 已更新 V/T；渲染用 PLY）。
6. 完整采样与轻量采样数值差异（如基线 348.7 vs 352.0 mm，GT 5.19 vs 7.47 mm）来自面采样/GT 抽样密度不同；趋势一致。全采样 log 的 oracle 例缺失；请以 `results/refine_metrics.json` 的 `full_sampling` 与 `light_sampling` 区分引用。

## 目录
```
dense_refine/
  scripts/{refine_isaac.py,euroc_qualitative.py,evaluate_refine.py,evaluate_refine_light.py,evaluate_refine_fast.py,eval_lib.py}
  work/{mv_masks.npz,mv_stats.json,mv_masks/,planes.json,normal_plane_stats.json,
        bilateral,mv,mv_bilat,mv_bilat_plane,oracle_err08,oracle_err15,euroc_mv...}
  out/{recon_gt_all,recon_midas_invd_oracle_all,recon_bilateral,recon_mv,recon_mv_bilat,
       recon_mv_bilat_plane,recon_mv_bilat_plane_pruned,recon_oracle_err08,recon_oracle_err15,recon_euroc_mv}
  results/{refine_metrics.json,refine_summary.md,refine_summary.json,refine_summary_light.md,
           refine_summary_light.json,refine_recon_metrics_light.json}
  figures/{mv_masks_sheet.png,baseline_vs_plane_views.png,euroc_mv_mask_*.png}
  build/{refine_variants.log,refine_recon.log,finish_recon.log,recon_*.log,eval_refine.log,
         eval_refine_light.log,euroc_qualitative.log}
  README.md / REPORT.md / benchmark.json
```

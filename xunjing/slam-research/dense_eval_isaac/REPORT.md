# B阶段量化报告：Isaac P0 真实 GT 深度 + 单目深度/稠密重建定量评测（task-32）

**一句话结论**：在已有 Isaac P0 仓库数据（`warehouse_smoke_01`，100 帧双目 RGB + 物理 IMU + GT 位姿）上，
用 Isaac Sim 6.2.0 RTX **重渲染出与 P0 位姿 1:1 对应的真实 z-depth GT**（即不是合成假深度；7/7 校验 PASS），
再用现有 MiDaS v2.1 small 256 与可选 Depth Anything V2 Small 对 RGB 估深，给出相对排序/尺度对齐/训练-测试划分的完整误差表，
并用 **GT depth + GT poses → 现有 dense_recon C++ TSDF+Marching Cubes** 重建出真实网格，与 GT 深度点云比较完整度/Chamfer/孔洞。
**GT 只用于评测/校准分析，不作为在线算法输入；MiDaS 对齐使用 GT 的项全部标注 ORACLE。**

---

## 0. 总览表（数字均为本机实测，详见 `results/metrics.json`、`results/recon_metrics.json`）

| 项目 | 结果 |
|---|---|
| GT depth 数据 | `isaac_sim/out/warehouse_smoke_01_depth/`：100 帧×2 相机，640×480，z-depth 精度 float32 米（0.931–11.420 m）；有效像素 **99.847–99.871%**（无效 = +inf 细亮横带 396–470 px/帧）；uint16 mm PNG 误差 0 bits；独立校验 **7/7 PASS** |
| 与 P0 对应 | 直接复用 `scene.usda` + P0 `gt.csv` 第 10k 行位姿；相机位姿 vs P0 `camera_poses.csv` 最大 **0.16 mm**；重渲染 RGB vs P0 RGB 平均绝对差 **1.04/255**、PSNR 均值 **42.7 dB**（同场景同位姿，非逐像素同；严格配对 RGB 在 `rgb/` 同一次渲染） |
| GT depth 语义验证 | `distance_to_camera/distance_to_image_plane` 与 `sqrt(1+x²+y²)` 相对误差 **3.1e-4**；地面射线 **0/6,118,400** 穿透 z=0 平面；地面/地砖顶残差中位 ≤7.3 mm；SIFT 视差 vs `fx·B/z_gt`：中位绝对残差 **0.312 px**（平滑深度块 4,334 匹配）→ 确认 z-depth、基线/内参/位姿一致 |
| MiDaS raw 相对排序 | Spearman(disp, 1/z_gt) 每帧：均值 **0.8984**，中位 0.8977，范围 0.8776–0.9232（尺度无关排序；raw δ1 无意义，见 §2.3） |
| MiDaS ORACLE 对齐（主） | 逐帧 **inverse-depth affine** `1/z=a·disp+b`（用该帧 GT 拟合）：MAE **0.930 m**、RMSE **1.399 m**、AbsRel **0.193**、δ1 **0.632**、δ2 0.941、δ3 0.998 |
| MiDaS ORACLE 对齐（次） | 逐帧 **affine-in-z** `z=a·z_rel+b`：MAE 1.591 m、RMSE 2.096 m、AbsRel 0.428、δ1 0.382；逐帧 **pure scale** `z=s·z_rel`：MAE 4.064 m、AbsRel 0.916 —— **z 域直接 affine/scale 对 MiDaS 退化**（§2.4） |
| 训练/测试（无测试 GT） | **interleaved**（偶帧训/奇帧测，inverse-depth affine）：test MAE **0.861 m**、RMSE 1.222 m、AbsRel **0.186**、δ1 **0.649**（同子集 oracle test MAE 0.930 / AbsRel 0.193 / δ1 0.632）；**chronological**（0–49 训/50–99 测）：test MAE **1.100 m**、AbsRel **0.210**、δ1 **0.566**（同子集 oracle test 0.780 / 0.166 / 0.721）→ 跨时间尺度漂移使 MAE 退化约 +0.32 m |
| 可选 Depth Anything V2 Small 518 | 20 帧子集：raw Spearman **0.9885**（MiDaS 同 20 帧 0.9005）；oracle inverse-depth affine MAE **0.444 m**、RMSE 0.907 m、AbsRel **0.072**、δ1 **0.947**（MiDaS 0.927 m / 0.193 / 0.631）；host 推理约 **1039 ms/帧** vs MiDaS **56 ms/帧**（CPU 2 线程） |
| GT depth TSDF+MC 重建 | `recon_gt_all`（cam0，100 帧，ROI x[0,5.2] m，voxel **29.05 mm**，trunc 116.2 mm）：**44,631 V / 82,277 T**，面积 31.88 m²，boundary edges 6,879，non-manifold 0，66 连通分量（最大 55.8%） |
| 重建 vs GT 点云（in-sample） | GT→mesh：均值 **5.19 mm**、中位 3.01 mm、p90 8.46 mm；覆盖率 @1cm **92.0%**、@2cm **97.8%**、@5cm **99.1%**；mesh→GT：均值 10.85 mm、@2cm 87.0%；**Chamfer 16.04 mm**、F@2cm **0.921**、F@5cm 0.967 |
| 跨相机 / 留出集 | cam1 GT mesh 对 cam0 GT：均值 7.27 mm、@2cm 95.6%、F@2cm 0.905；**留出**（仅 0–49 帧建 mesh，测 50–99 帧）：GT→mesh 均值 8.50 mm、@2cm **93.3%**、@5cm 96.4%（mesh→GT 101 mm 受参考集限制，不作主指标） |
| MiDaS+ORACLE 重建 | MiDaS+oracle inverse-depth affine + GT poses → TSDF：35,132 V / 64,009 T，235 分量，non-manifold 10；对 GT：均值 **348.7 mm**、中位 244.9 mm、p90 806.6 mm、**@2cm 仅 7.9%**、Chamfer **463.6 mm**、F@2cm 0.089 → 即使 oracle 尺度+GT 位姿，MiDaS 256 深度也不足以做米制级稠密重建 |
| 与 EuRoC 区别 | EuRoC 无 GT 深度：只能做 VO 稀疏点一致性/相对尺度（`dense_depth` task-25、`dense_recon` task-26）；本 Isaac P0 有**米制 GT 深度+GT 位姿**，因此给出绝对 MAE/RMSE/AbsRel/δ1/Chamfer/覆盖率。**未**对真实手机/Android 作任何结论；推理耗时均为 host CPU（WSL2 2 线程），不是手机 FPS |

> 术语：`GT→mesh` = GT 深度像素反投影点到重建表面的最近距离（完整度/覆盖率/表面误差）；`mesh→GT` = 重建表面采样点到 GT 点云的最近距离（准确度/浮片）；`Chamfer` = 两方向均值之和；`F@τ` = 2·precision·recall/(precision+recall)，precision=mesh→GT≤τ，recall=GT→mesh≤τ。
> **ORACLE** = 用该帧 GT 深度拟合对齐参数（等价于用了测试 GT），是**上界/诊断**，不是可部署方法；训练/测试划分的数字不拟合测试帧 GT。

---

## 1. GT depth 的生成与验证（真实 Isaac Sim 渲染）

### 1.1 复用 P0 的方式（未重新模拟物理、未改 P0 文件）
- 脚本：`../isaac_sim/scripts/render_depth_gt.py`（日志 `../isaac_sim/logs/warehouse_smoke_01_depth.log`，脚本内总耗时 40.0 s，runner 45 s）。
- 打开 P0 导出的 `../isaac_sim/out/warehouse_smoke_01/scene.usda`（灯光/材质/相机/rig 全在）；不播放 timeline、不步进物理；
  逐帧（k=0..99）把 `/World/Rig` 设为 P0 `gt.csv` 第 10k 行的 body 位姿（实测 GT 物理位姿），相机本地外参与 P0 相同 → 渲染相机位姿与 P0 `camera_poses.csv` 最大偏差 **0.16 mm**（来自 rig 朝向 float32 量化）。
- Replicator 渲染 `rgb` + **`distance_to_image_plane`**（z-depth，米）+ `distance_to_camera`（径向，审计）+ `ReferenceTime`；
  `RayTracedLighting, 640×480, ACES filmIso=500, aa=0, rt_subframes=8`；6 帧预热（对齐 P0 自动曝光历史）。
- 输出：`depth_gt/cam{0,1}/*.npy`（float32 米，无效=+inf）、`depth_png/cam{0,1}/*.png`（uint16 mm，无效=0）、
  `rgb/cam{0,1}/*.png`（同一次渲染 RGB）、`depth_radial_npy/`、`depth_meta.csv`、`depth_gt_manifest.json`、`validation_report.json`、`sha256sums_depth.txt`（802 文件/555 MB）、`evidence/`。
- 细节与格式见 `../isaac_sim/out/warehouse_smoke_01_depth/README.md`。

### 1.2 与 P0 的对应与诚实边界
- **位姿/时间**：帧 k 对应 P0 `timestamp_ns = 50 ms·k`、`gt.csv`/`imu.csv` 第 10k 行；`gt.csv`+`calib.T_BS` 与 `camera_poses.csv` 一致到 1.1e-9 m。
- **RGB**：同场景同位姿重渲染的 RGB 与 P0 原 RGB **不逐像素相同**（cam0 平均绝对差 0.77–1.76，均值 1.04/255；PSNR 36.35–42.7 dB；自动曝光/时序累积历史差）。
  - 与 GT depth 严格同一帧配对的 RGB 是 `warehouse_smoke_01_depth/rgb/`（同一 `orchestrator.step`）；
  - P0 原 RGB 未改；MiDaS 对两套 RGB 的评测差异可忽略（§2.6）。
- **ReferenceTime**：重开场景后 timeline 未播放 → 新渲染 `ReferenceTime` 恒 0；**深度目录时间戳采用 P0 `sim_meta.csv`**（按帧索引对应），未用新 ReferenceTime。
- **无效像素**：+inf 396–470 px/帧（0.129–0.153%），集中为 y≈155–165 的细亮横带（该处 RGB≈218；RTX 深度 AOV 返回 +inf）；未 inpaint。评测时 `valid = isfinite & >0`（覆盖 99.858%）。
- **校验**（`../isaac_sim/out/warehouse_smoke_01_depth/validation_report.json`，7/7 PASS）：
  1. 清单 100×2×4 套文件 + meta 100 行；
  2. float32 形状/有限性/范围；uint16 PNG↔npy 最大 0 mm；无效位=0；
  3. RGB/P0 差异（上述）；
  4. 位姿/时间戳（上述）；
  5. **z-depth 语义**：radial/z 理论比误差 3.11e-4；6,118,400 条地面射线 0 穿透；地砖顶残差中位 ≤7.31 mm、p90 ≤14.6 mm；
  6. **立体一致性**：SIFT+RANSAC 16,504 匹配，平滑块 4,334：`d_meas−fx·B/z_gt` 中位 +0.056 px、中位绝对 0.312 px、p90 1.73 px；
  7. SHA-256 802/802。
- 证据图：`../isaac_sim/out/warehouse_smoke_01_depth/evidence/depth_contact_sheet.jpg`（RGB｜GT z-depth）、`sift_vs_gt_depth_disparity.png`。

### 1.3 GT 深度统计
- cam0 有效比例 min/mean/max：99.847% / 99.858% / 99.871%（cam1 相同量级）；有效深度 **0.931–11.420 m**；每帧均值 4.493–4.550 m、中位 3.807–3.986 m。
- 场景是封闭仓库直道（地板/货架/纸箱/标牌/卷帘门），深度范围 ~1–11.4 m；ROI 重建取 x∈[0,5.2] m（近 3 跨货架），约覆盖 **59.0%** 的有效采样像素点（其余在 x>5.2 m 的远端/墙外 ROI）。

---

## 2. 单目深度评测：MiDaS v2.1 small 256（主）与 Depth Anything V2（可选）

### 2.1 模型/输入/运行
- **MiDaS v2.1 small 256**：`../dense_depth/models/midas_v21_small.onnx`（MIT），OpenCV DNN 4.10 CPU（现有 `dense_depth/build/depth_cli`，WSL2，2 线程）。
  输入 256×256（BGR→RGB、INTER_CUBIC、ImageNet 归一化）；输出 256×256 relative inverse depth（越大越近）；`depth_rel = 1/max(upsample(raw,INTER_LINEAR),1e-3)` 640×480（越大越远，任意 per-frame scale）。
- 主评测（`out/midas_depthpass_cam0_256/`）：对 `warehouse_smoke_01_depth/rgb/cam0` 100 帧推理 **56.15 ms/帧**（100 帧 18.4 s）。
- 敏感性（`out/midas_cam0_256/`）：对 **P0 原 cam0 RGB** 100 帧推理 56.34 ms/帧、17.6 s。
- 补充（`out/midas_depthpass_cam1_256/`）：对 depth-pass cam1 RGB 100 帧（46.78 ms/帧）。
- 可选 DA V2（`out/dav2_depthpass_cam0_20/`）：`depth_anything_v2_small_static518.onnx`（Apache-2.0），20 帧（每 5 帧取 1：0,5,…,95），**1039 ms/帧**（23.8 s）。
- 评测脚本：`scripts/evaluate_depth.py`、`scripts/supplement_invd_bins.py`；逐帧指标 `results/per_frame_metrics.csv`、`per_frame_metrics_cam1.csv`、`per_frame_metrics_dav2_subset20.csv`、`sensitivity_p0_vs_depthpass.csv`；汇总 `results/metrics.json` + `results/supplement_oracle_invd.json`。

### 2.2 原始相对排序（scale-free）
每帧在 stride-4 网格（25,600 像素）上算 Spearman(`disp=1/z_rel`, `1/z_gt`)：

| 运行 | 帧数 | mean | median | min | max | p10–p90 |
|---|---:|---:|---:|---:|---:|---|
| MiDaS depth-pass cam0（主） | 100 | **0.8984** | 0.8977 | 0.8776 | 0.9232 | — |
| MiDaS P0 RGB cam0（敏感性） | 100 | 0.8985 | 0.8993 | 0.8713 | 0.9225 | — |
| MiDaS depth-pass cam1（补充） | 100 | 0.8912 | 0.8920 | 0.8652 | 0.9063 | — |
| Depth Anything V2 cam0 子集 | 20 | **0.9885** | 0.9888 | 0.9854 | 0.9906 | 0.9864–0.9905 |

- 排序相关高（MiDaS ~0.90，DA ~0.99）→ 相对远近趋势能学到；但 **raw δ1 无法定义**（输出是每帧任意仿射尺度的相对深度，不是米制），所以 δ1/δ2/δ3 只在 §2.3 对齐后报告；raw 的 pure-scale 证明尺度不可直接用（§2.3）。
- 逐帧趋势见 `figures/per_frame_metrics.png`（左上：Spearman 从 frame0 ≈0.912 缓慢降到 frame89–99 ≈0.883–0.892 → 相机前移/新视角下相对排序略变差）。

### 2.3 ORACLE 对齐后绝对误差（主表；逐帧用该帧 GT 拟合；**使用了测试 GT，上界/诊断**）
对齐参数形式：
- `affine_z`：`z_pred = a·z_rel + b`（题面要求的 per-frame affine）；
- `scale_z`：`z_pred = s·z_rel`；
- `affine_inv_depth`：`1/z_pred = a·disp + b`（`disp=1/z_rel`），即**视差/逆深度空间仿射**（MiDaS 等相对逆深度模型的标准对齐方式）。

全 100 帧宏平均（每帧先算指标再平均；像素级 micro 数字略有差异，见 `metrics.json`）：

| 对齐（ORACLE） | MAE [m] | RMSE [m] | AbsRel | SqRel | δ1 | δ2 | δ3 | log10 RMSE | bias [m] | p90\|err\| [m] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **affine_inv_depth**（推荐/主结论） | **0.930** | **1.399** | **0.193** | 0.323 | **0.632** | **0.941** | **0.998** | 0.103 | +0.102 | 2.129 |
| affine_z（退化；仅作题面对照） | 1.591 | 2.096 | 0.428 | 0.985 | 0.382 | 0.674 | 0.876 | 0.195 | +0.002 | 3.209 |
| scale_z（退化） | 4.064 | 4.560 | 0.916 | 3.779 | 0.007 | 0.014 | 0.022 | 1.398 | −3.910 | 6.952 |

- **为什么 affine_z / scale_z 对 MiDaS 退化**：`z_rel` 每帧范围仅约 0.001–0.17（模型输出是 inverse-depth，且 256 输出非常平滑），
  `z=a·z_rel+b` 的斜率/截距高度病态：逐帧 `a` ∈ [0.0059, 161.3]、`b` ≈ 3.51–4.56 m；pure-scale `s` ∈ [0.0104, 321.4]、CV **1.144**；
  z 域 affine 预测大量塌缩到 ≈4.2 m（例如 frame0 预测 min/median/max = 4.28 / 4.32 / 20.0 m），因此 MAE 1.59 m、AbsRel 0.428，且用于 TSDF 会**产生空网格**（§3.4 实测）。
  这不是伪造或漏算，而是该参数化的真实病态；**逆深度空间 affine 参数稳定**：`a` ∈ [4.17e-4, 6.35e-4]（CV 0.151），`b` ∈ [0.0435, 0.0979]（CV 0.269），预测范围恢复合理（frame0 1.79–18.1 m，中位 3.41 m）。
  因此本报告以 **inverse-depth affine（视差域仿射）** 作为 MiDaS 主对齐；同时保留 z 域 affine 结果以满足题面要求并警示不能用 z 域线性去对齐 inverse-depth 模型。
- 逐帧曲线见 `figures/per_frame_metrics.png`；GT vs 预测散点见 `figures/scatter_gt_vs_midas_oracle.png`；对比图见 `figures/comparison_frames_rgb_gt_midas_err.png`（每行：RGB｜GT z-depth｜MiDaS oracle 对齐｜误差；图中标注的是 affine_z 的 MAE/RMSE，约 1.3–1.6 m；inverse-depth affine 明显更好，见上表）。

### 2.4 误差随 GT 深度区间（ORACLE inverse-depth affine；`results/supplement_oracle_invd.json`）
| GT 深度 bin | 像素占比 | MAE [m] | RMSE [m] | AbsRel | δ1 |
|---|---:|---:|---:|---:|---:|
| 0–2 m | 4.1% | 0.620 | 0.641 | 0.467 | 0.102 |
| 2–4 m | 49.5% | 0.439 | 0.643 | 0.137 | 0.782 |
| 4–6 m | 26.2% | 1.076 | 1.316 | 0.225 | 0.501 |
| 6–8 m | 9.7% | 1.608 | 2.027 | 0.235 | 0.531 |
| 8–12 m | 10.5% | 2.379 | 3.106 | 0.235 | 0.553 |

- 最佳在 2–4 m（MAE 0.44 m、δ1 0.78）；**近景 0–2 m 的 δ1 只有 0.10**（近处纸箱/托盘在 MiDaS 256 中严重欠分辨/被平滑）；
  6 m 以外 MAE 1.6–2.4 m（远端卷帘门/货架被严重平滑、预测趋平 ~4 m）。这正是 256×256 粗尺度模型 + 宽动态范围大场景的预期局限。
- 注：`metrics.json.primary...error_by_gt_range_oracle_affine_z` 是 affine_z 的退化分桶（近景 MAE 2.98 m 等），**不要引用为 MiDaS 的合理误差**；引用本表/`supplement_oracle_invd.json`。

### 2.5 训练/测试划分的 scale/affine 泛化（**不使用测试帧 GT 拟合**）
做法：在**训练帧**像素上（stride-4，含 GT）拟合**单一全局**参数（pure-scale `s`、z-affine `a,b`、inverse-depth affine `a,b`），
在**不相交测试帧**上固定参数评估；同场景同轨迹、仅测试时间上的尺度迁移，不是新环境泛化；无测试 GT 泄漏。

| 划分 | 对齐（全局，train 拟合） | fit 参数 | TEST MAE [m] | TEST RMSE [m] | TEST AbsRel | TEST δ1 | TRAIN MAE [m] | TRAIN AbsRel | TRAIN δ1 | 同子集 ORACLE TEST（invd） |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| **interleaved**（偶帧训练/奇帧测试） | global inverse-depth affine | a=5.39e-4, b=0.0691 | **0.861** | 1.222 | **0.186** | **0.649** | 0.864 | 0.187 | 0.644 | MAE 0.930 / AbsRel 0.193 / δ1 0.632 |
| | global affine z | a=0.007, b=4.521 | 1.786 | 2.340 | 0.477 | 0.345 | 1.786 | 0.478 | 0.346 | — |
| | global pure scale | s=0.011 | 4.467 | 5.045 | 0.985 | 0.001 | 4.466 | 0.985 | 0.001 | — |
| **chronological**（0–49 训练/50–99 测试） | global inverse-depth affine | a=6.07e-4, b=0.0548 | **1.100** | 1.719 | **0.210** | **0.566** | 1.071 | 0.220 | 0.545 | MAE 0.780 / AbsRel 0.166 / δ1 0.721 |
| | global affine z | a=0.007, b=4.532 | 1.757 | 2.255 | 0.447 | 0.317 | 1.820 | 0.512 | 0.373 | — |
| | global pure scale | s=0.011 | 4.458 | 4.996 | 0.986 | 0.000 | 4.475 | 0.984 | 0.001 | — |

- **结论**：inverse-depth affine 的全局参数在 interleaved 划分下几乎与 oracle 持平（0.861 vs 0.930 m，且 test 与 train 一致 → 无过拟合）；
  但 **chronological 划分下 test 退化到 1.100 m（比同子集 oracle 0.780 m 差 0.32 m）**，说明相机前移/后半段构图变化带来**跨时间尺度漂移**，全局静态标定会失效 → 实际系统必须在线估计尺度（VO 稀疏点/IMU/时序一致性）。
- 逐帧 oracle 参数变化见 `figures/scale_instability.png`：pure scale `s_k` p10–p90 = 0.0112–245.0，CV 1.144；affine z `a_k` 0.0059–161.3；inverse-depth `a_k` CV 0.151（稳定）→ 进一步说明 z 域参数不可当作可迁移尺度。

### 2.6 敏感性 / 补充 / 可选模型
| 运行 | 说明 | raw Spearman | ORACLE invd affine MAE / AbsRel / δ1 | 备注 |
|---|---|---:|---|---|
| MiDaS P0 RGB（100 帧） | 用 P0 原 RGB（与 GT 不同次渲染） | 0.8985 | 0.942 m / 0.194 / 0.629 | 与主评测（0.930/0.193/0.632）几乎相同 → RGB ~1/255 差异不影响结论 |
| MiDaS cam1 depth-pass（100 帧） | 补充（右相机） | 0.8912 | 0.772 m / 0.170 / 0.705 | 右相机略好；同量级；不改变结论 |
| DA V2 Small 518（20 帧子集） | 可选/小样本；host 1.04 s/帧 | **0.9885** | **0.444 m / 0.072 / 0.947** | 同 20 帧 MiDaS 0.927/0.193/0.631；DA 的 affine_z 0.812/0.231/0.660、pure scale 2.31/0.563/0.038 |
| DA 20 帧 vs MiDaS 20 帧 | 见 `figures/da_vs_midas_subset20.png` | — | — | DA 明显更锐利/更准，但慢 ~18.5×；未在全 100 帧上评测、未上手机 |

> 说明：`optional_dav2` 只在 20 帧上（每 5 帧）评测，不能外推为全量统计；DA 输出同样为 relative inverse depth（非米制），未做训练/测试划分（样本少），仅 ORACLE 对齐比较。

### 2.7 覆盖（coverage）
- GT 有效像素：**99.847–99.871%**（均值 99.858%）；无效 396–470 px/帧（+inf 亮带）。
- MiDaS 有效像素：**100%**（稠密输出，无洞、无 NaN）；评测掩码 = GT valid ∩ MiDaS valid = **99.858%** 像素（mean）。
- 训练/测试划分与 oracle 的评测均在同一 valid 掩码上；每帧 n≈306,7xx 像素；ROI 重建覆盖统计见 §3。

---

## 3. GT depth + GT poses 稠密重建（TSDF + Marching Cubes）与 GT 点云对比

### 3.1 方法/输入
- 复用现有 **`dense_recon` C++17 引擎**（task-26，`../dense_recon/src/dense_recon.cpp`；WSL 二进制 `/tmp/xunjing_dense_recon/dense_recon`）；
  输入由 `scripts/prepare_recon.py` 从 GT depth + P0 `camera_poses.csv` 生成：cam0，640×480，z-depth 米、pinhole K；dense_recon 忽略无效（0/inf）像素。
- **ROI**（米，world Z-up）：x∈[0.0, **5.2**]、y∈[−2.45, 2.45]、z∈[0.0, 2.88]（近 3 跨货架；相机实际可见 min x≈1.56 m）；
  网格 **180×169×100 = 3,042,000 voxels**，voxel **29.05 mm**，截断 4 voxels = **116.2 mm**，min_weight 2，depth_max 20 m；TSDF `SDF=depth−z`，加权平均；table-free MC。
- 集合：`gt_all`（100 帧）、`gt_train0_49`（仅 0–49 帧 → 留出测 50–99）、`gt_cam1_all`（cam1 GT → 跨相机验证）、`midas_invd_oracle_all`（MiDaS + **ORACLE per-frame inverse-depth affine** + GT poses → 上界 demo）。
- 运行脚本：`scripts/run_recon.sh`（WSL），日志 `logs/recon_recon_*.log`；输出 `out/recon_*/`（`dense_mesh.ply`、`dense_points.ply`、`dense_mesh.obj`、`dense.xmesh`、`dense_meta.json`、`preview/view_0..3.png`）。
- 评测脚本：`scripts/evaluate_recon.py` → `results/recon_metrics.json`、`results/recon_coverage_per_frame.csv`；点云参考 = GT depth 反投影（cam0 stride-4，ROI 内 1,131,102 点；cam1 1,129,867 点）；mesh 表面 1,200,000 面积加权采样 + 顶点；KD-tree 最近距离；**采样离散误差 ~2–3 mm**（5.19 mm 均值中含此底噪）。
- ⚠️ `dense_recon` 的 `dense_meta.json` 里 `units: VO world relative_unit / metric:false / grayscale note` 是 task-26 EuRoC 模板的**过时通用字段**；本次输入/输出实际为**米制、Z-up、RGB**。每个 `out/recon_*/metric_semantics.json` 已覆盖说明；引用时必须看 `results/recon_metrics.json`。

### 3.2 网格拓扑 / 孔洞指标（GT-depth 重建）
| 集合 | 顶点 | 三角 | 面积 m² | 观测体素/总 | sign-change cells | boundary edges | boundary 长度 m | non-manifold | 连通分量 | 最大分量 | watertight |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **gt_all**（主） | 44,631 | 82,277 | 31.88 | 1,297,849 / 3,042,000 (42.7%) | 41,066 | **6,879** | 189.56 | **0** | 66 | 55.8% | 否 |
| gt_train0_49 | 42,210 | 77,354 | 30.06 | 1,281,504 (42.1%) | 38,552 | 6,984 | 191.63 | 0 | 79 | 53.7% | 否 |
| midas_invd_oracle_all | 35,132 | 64,009 | 19.69 | 1,219,551 (40.1%) | 31,810 | 6,035 | 147.5 | **10** | **235** | 46.7% | 否 |
| gt_cam1_all | 44,553 | 82,358 | 31.96 | 1,300,819 (42.8%) | 41,144 | 6,640 | 184.46 | 0 | 65 | 56.1% | 否 |

- **孔洞/边界**：GT 网格非水密，boundary edges 6,879（边界长度 189.6 m）；主要来自单/稀疏视角遮挡（货架背面、纸箱后侧、顶棚死角）、ROI 截断边、以及 voxel 下的小结构。non-manifold=0（GT 网格）；66 个连通分量（最大分量 55.8% 顶点，其余为小碎块/货架零件）。
- 可视化：`figures/recon_preview_gt_all.jpg`（dense_recon 4 视角软预览；引擎 preview 相机 up 为 −Y，已旋转 −90° 仅作展示，方向略非标准，以 topdown/projection 图为准）、`figures/recon_topology_holes.png`、`figures/recon_topdown_xy.png`、`figures/recon_projection_overlay.png`（将 mesh 顶点投影回 cam0 frame 0/50，与 GT depth 一致者叠在 RGB 上；GT mesh 覆盖整个画面，MiDaS mesh 仅剩零散边缘）。

### 3.3 与 GT 深度点云比较（`results/recon_metrics.json`）
| 集合 → 参考 | GT→mesh 均值/中位/p90 [mm] | GT 覆盖 @1cm / @2cm / @5cm | mesh→GT 均值 [mm] / @2cm | Chamfer [mm] | F@2cm / F@5cm |
|---|---|---:|---:|---:|---:|
| **gt_all → cam0 GT（in-sample）** | **5.19 / 3.01 / 8.46** | **92.0% / 97.8% / 99.1%** | 10.85 / 87.0% | **16.04** | **0.921 / 0.967** |
| gt_all → cam1 GT（跨相机） | 6.71 / 3.04 / — | 91.1% / 96.7% / 98.2% | 11.75 / 86.3% | 18.46 | 0.912 / 0.959 |
| gt_cam1_all → cam0 GT（跨相机） | 7.27 / 3.05 / — | 90.2% / 95.6% / 97.5% | 12.28 / 85.9% | 19.61 | 0.905 / — |
| gt_train0_49 → **held-out 50–99 GT** | 8.50 / 3.17 / 13.11 | 87.1% / **93.3%** / **96.4%** | 101.18* / 60.2%* | 109.7* | 0.731 / 0.795 |
| gt_train0_49 → train 0–49 GT（in-sample） | 5.29 / 2.90 / 8.57 | 91.7% / 97.3% / 99.0% | 11.06 / 87.8% | 16.34 | 0.924 / 0.969 |
| **midas_invd_oracle_all → cam0 GT** | **348.67 / 244.92 / 806.59** | **4.8% / 7.9% / 15.3%** | 114.93 / 10.3% | **463.64** | **0.089 / 0.185** |

\* held-out 的 mesh→GT 均值 101 mm 主要因为参考 GT 只含 50–99 帧（1.26 m 行程后半），而 mesh 还包含 0–49 帧独有的近端表面；该方向对 held-out 不公平 → **留出集主看 GT→mesh 覆盖率**（93.3% @2cm / 96.4% @5cm，优于随机但低于 in-sample 97.8%）。
- 逐帧 GT 覆盖率（`results/recon_coverage_per_frame.csv`）：gt_all cam0 @2cm 均值 97.8%（min 95.9%、max 98.7%）；train mesh 对 held-out @2cm 均值 93.1%（min 91.5%、max 98.1%）；MiDaS+oracle mesh @2cm 均值 7.8%（5.6–10.4%）；cam1 跨相机 @2cm 均值 96.9%（min 92.1%）。
- 覆盖曲线：`figures/recon_coverage_curves.png`；Chamfer/F 条形图：`figures/recon_chamfer_fscore.png`；覆盖率随时间：`figures/recon_coverage_over_time.png`。
- **解读**：
  - GT-depth TSDF+MC 在 ROI 内能把 **97.8% 的 GT 表面点覆盖到 ≤2 cm**（≤5 cm 99.1%），中位误差 3.0 mm、均值 5.2 mm（含 ~2–3 mm 采样底噪 & 29 mm voxel 离散）；Chamfer 16 mm（其中 mesh→GT 10.9 mm 含 voxel 台阶/单侧边界）；跨相机/留出仍有 93–97% @2cm → 几何融合流程本身有效，GT depth+pose 足够支撑米制稠密重建。
  - **但** MiDaS+oracle（用 GT 拟合 per-frame inverse-depth affine + GT poses，已经是最有利条件）TSDF 网格对 GT 只有 **7.9% @2cm、中位误差 245 mm**、Chamfer 464 mm、235 个碎分量 → 单目 256 深度**不足以**做该仓库场景的米制稠密重建；主要是近景细节/远景尺度被平滑（与 §2.4 分桶一致）。即使 DA V2（20 帧 oracle AbsRel 0.072）也没有在本任务做 TSDF（时间盒）；要上稠密重建需要更好深度 + 在线尺度 + 多视图一致性/滤波。
  - 注意 `recon_gt_all` 是 **in-sample**：它衡量的是 TSDF/MC/voxel 的几何保真，不是单目深度泛化。真正“未见视角”评估只有 train0_49→heldout50-99。

### 3.4 失败记录（如实）
- 首版把 MiDaS 用 **z 域 affine** `z=a·z_rel+b` 对齐后送 TSDF：**`Marching Cubes produced an empty mesh`**（因 §2.3 的退化塌缩到常数 ~4.2 m，所有帧重建表面几乎重合/位于截断外）。**已记录并改用 inverse-depth affine oracle**；这说明错误的对齐参数化会直接毁掉重建，不能仅凭“深度看起来平滑”判断可用。
- 首次 `evaluate_recon.py` 用 `trimesh.split()`（需 networkx，环境没有）→ 改为 scipy csgraph 连通分量；投影叠加处索引 bug → 已修；最终 exit 0。
- `dense_recon` 的 `dense_meta.json` 模板字段（non-metric/grayscale）与本次米制 RGB 输入不符 → 不改引擎，新增 `metric_semantics.json` 并在报告/README 明确。
- (B阶段前半) 2 次 Isaac 启动层瞬时崩溃（`bad allocation` / `LLVM ERROR: out of memory`，发生扩展/视口初始化，与本脚本逻辑无关），重试后成功；所有日志保留在 `isaac_sim/logs/`。

---

## 4. 与 EuRoC（task-25/26）的结论区分
- **EuRoC**：无 GT 深度、无 GT 位姿（只有自研 VO 相对尺度）→ 之前结论是“MiDaS 与 VO 稀疏点对齐后 inlier median rel err ~10–11%，mesh 有孔洞/浮片；无 GT，不能宣称绝对精度”（`dense_depth/REPORT.md`、`dense_recon/REPORT.md`）。
- **本 Isaac P0**：有米制 GT depth（独立校验 7/7）与 GT 位姿 → 得到**绝对**误差：MiDaS oracle inverse-depth affine MAE 0.930 m / AbsRel 0.193 / δ1 0.632；z 域 affine 退化；train/test 跨时间漂移；GT-depth 重建 97.8% @2cm vs MiDaS-oracle 重建 7.9% @2cm。
- 本报告**不**把 Isaac 结果外推到真实手机 RGB/传感器；Android 端性能/实跑与真实 EuRoC 指标仍以各自任务为准。

## 5. 复现与文件索引
```
dense_eval_isaac/
├─ REPORT.md / README.md
├─ scripts/
│  ├─ evaluate_depth.py          # MiDaS/DA 指标 + 图（含 train/test、oracle、coverage）
│  ├─ supplement_invd_bins.py    # inverse-depth oracle 分桶 + 同子集 oracle
│  ├─ prepare_recon.py           # 生成 dense_recon 输入（4 个集合；ROI；MiDaS oracle invd）
│  ├─ run_recon.sh               # WSL: dense_recon 4 个 TSDF+MC 运行
│  ├─ run_midas_wsl.sh           # WSL: MiDaS（depthpass cam0/cam1、P0 cam0）+ DA V2 子集
│  └─ evaluate_recon.py          # mesh vs GT：覆盖率/Chamfer/F/topology/图
├─ results/
│  ├─ metrics.json               # MiDaS/DA 全部汇总（primary + sensitivity + cam1 + DA + splits + bins）
│  ├─ supplement_oracle_invd.json# inverse-depth oracle 分桶 & 子集 oracle（推荐引用）
│  ├─ per_frame_metrics.csv      # 主 MiDaS 100 帧逐帧（oracle 三形式、Spearman、参数）
│  ├─ per_frame_metrics_cam1.csv / per_frame_metrics_dav2_subset20.csv
│  ├─ sensitivity_p0_vs_depthpass.csv
│  ├─ recon_metrics.json         # 4 个 mesh 的拓扑/距离/覆盖/Chamfer/F
│  ├─ recon_coverage_per_frame.csv
│  └─ SHA256SUMS_dense_eval.txt   # 32 个 results/figures/scripts/REPORT/README 的 SHA-256
├─ figures/                      # 16 张图（对比/散点/逐帧/尺度/分桶/DA/recon…）
├─ logs/                         # MiDaS、DA、dense_recon、eval 的完整运行日志
└─ out/
   ├─ midas_depthpass_cam0_256/  # 主 MiDaS 输出（raw 256 / depth_rel 640×480 / depth_png / meta）
   ├─ midas_cam0_256/            # P0 RGB 敏感性
   ├─ midas_depthpass_cam1_256/  # cam1
   ├─ dav2_depthpass_cam0_20/    # DA V2 20 帧子集
   ├─ recon_inputs/              # dense_recon inputs (gt_all, gt_train0_49, midas_invd_oracle_all, gt_cam1_all)
   ├─ recon_gt_all/              # 主 GT-depth mesh + preview + dense_meta.json + metric_semantics.json
   ├─ recon_gt_train0_49/        # 留出用
   ├─ recon_midas_invd_oracle_all/# 上界 demo
   └─ recon_gt_cam1_all/         # 跨相机
```
复现命令（在 `xunjing/slam-research/dense_eval_isaac/`）：
```powershell
# 0) GT depth（先，见 isaac_sim README；已存在 out 可直接跳过）
# 1) MiDaS / DA（WSL）
wsl -d Codex-Calib-Noetic-20261109 bash -lc 'bash "/mnt/d/视觉仓储/xunjing/slam-research/dense_eval_isaac/scripts/run_midas_wsl.sh"'
# 2) MiDaS/DA 定量评测 + 图
D:\isaacsim\6.2.0\python.bat scripts\evaluate_depth.py
D:\isaacsim\6.2.0\python.bat scripts\supplement_invd_bins.py
# 3) GT-depth / MiDaS TSDF+MC 重建（WSL；依赖 out/recon_inputs 与 results/per_frame_metrics.csv）
python scripts\prepare_recon.py
wsl -d Codex-Calib-Noetic-20261109 bash -lc 'bash "/mnt/d/视觉仓储/xunjing/slam-research/dense_eval_isaac/scripts/run_recon.sh"'
# 4) 重建 vs GT 指标 + 图
D:\isaacsim\6.2.0\python.bat scripts\evaluate_recon.py
```
> WSL 会打印 `localhost` 代理警告并使 PowerShell 看到 exit code 1；以各脚本 `*_DONE`/输出文件与日志为准。`run_midas_wsl.sh`/`run_recon.sh` 的日志在 `logs/`。

## 6. 共享给 cpp-core / android-build
- **GT depth（评测/校准用，不作在线输入）**：`../isaac_sim/out/warehouse_smoke_01_depth/depth_gt/cam{0,1}/000000..000099.npy`（float32 米，z-depth，无效 +inf；`depth_png/` 为 uint16 mm，无效 0）；位姿/时间戳沿用 P0 `camera_poses.csv`/`gt.csv`/`sim_meta.csv`；格式与校验见 `../isaac_sim/out/warehouse_smoke_01_depth/README.md`。
- **真实稠密 mesh（GT-depth baseline）**：`out/recon_gt_all/dense_mesh.ply`（44,631 V / 82,277 T，米制，Z-up，带顶点 RGB；另有 `dense.xmesh`、PLY/OBJ 点云）与 `dense_meta.json`（**注意其 units 模板过时，读 `metric_semantics.json`/`recon_metrics.json`**）；供 cpp-core 对齐稠密重建/C++ 评估、android-build 评估是否作为 demo 资产（**未在 Android/真机实测**）。
- **数字**：§0/§2/§3 表格；机器可读 `results/metrics.json`、`results/recon_metrics.json`、`results/supplement_oracle_invd.json`。

## 7. 限制与诚实声明
1. **GT 来源**：GT depth 是对 P0 导出场景/P0 位姿的重新 Isaac RTX 渲染（同场景/同位姿 0.16 mm；RGB 与 P0 原图平均差 1/255，非逐字节相同）；不是 P0 原始帧的深度缓冲。场景是程序化 USD 仓库（非 Isaac 商业仓库资产）。
2. **GT 深度本身**：无传感器噪声/量化/运动模糊/畸变；无效 +inf 0.13% 未补；名义内参（无实测标定）；ROI 截断（x≤5.2 m）使覆盖率是 ROI 条件值（ROI 占有效采样点 59%）；GT 只适合作几何评测，不等价真实 RGB-D。
3. **ORACLE vs 可部署**：per-frame GT 拟合与 GT pose 均标注 ORACLE；train/test 数字不使用测试 GT 拟合，但仍是**同场景同轨迹**（仅跨时间），不是跨场景泛化；未做 VO 位姿误差对重建影响（可选，未做）；未做在线尺度估计。
4. **模型**：MiDaS v2.1 small 256 很粗（256×256，输出近似分段平滑，深度分桶误差大）；DA V2 仅 20 帧、仅 host CPU、未做全量与训练/测试/TSDF；未做其他模型/量化/TTA/多尺度。
5. **重建**：dense_recon 是单分辨率 TSDF（voxel 29.05 mm、截断 116 mm），未做 TSDF 多分辨率/去浮片/补洞/网格简化/纹理映射；GT mesh 的 6,879 boundary edges 含 ROI 裁切边与遮挡边，不等于都可修的算法孔洞；Chamfer 用离散采样近似（~2–3 mm 底噪）；in-sample 数字不衡量泛化；held-out mesh→GT 受参考集范围限制。
6. **EuRoC/Android**：未在真实手机/Android 运行；host 延迟（MiDaS 56 ms/帧、DA 1039 ms/帧，WSL2 2 vCPU）不得当作手机 FPS；与 EuRoC 无 GT 的结论严格区分。未利用 GT 作为在线算法输入。
7. 数据体量：GT depth 目录 555 MB，dense_eval_isaac 含 recon_inputs 缓存 ~500 MB+；均可重生成（`--clean`/`prepare_recon`）。`out/recon_*/dense_meta.json` 的通用模板 units/limitations 文本不适用于本次米制 Isaac 运行（已在各目录 `metric_semantics.json` 覆盖）。

# dense_eval_isaac — B阶段：Isaac GT depth + MiDaS / TSDF 稠密重建定量评测（task-32）

> **详细报告见 [REPORT.md](REPORT.md)**（含全部表格、方法、失败记录、限制）。本 README 是入口/索引。

## 结论速览（真实实测）
- **真实 GT 深度已生成并验证**（不是伪造/不是合成近似）：`../isaac_sim/out/warehouse_smoke_01_depth/`
  — 复用 P0 `scene.usda` + 100 个 P0 GT 位姿，headless Isaac Sim 6.2 RTX 渲染 `distance_to_image_plane`（z-depth，米），
  100 帧×2 相机，640×480，有效像素 **99.858%**（0.931–11.42 m）；独立校验 **7/7 PASS**（位姿 0.16 mm 对应、radial/z 误差 3.1e-4、6.1M 地面射线 0 穿透、SIFT 视差中位绝对残差 0.312 px、PNG mm roundtrip 0 LSB、802 文件 SHA256）。
- **MiDaS v2.1 small 256**（depth-pass cam0，100 帧）：raw Spearman(disp, 1/z_gt)=**0.898**；
  **ORACLE per-frame affine-in-inverse-depth**（`1/z=a·disp+b`）：MAE **0.930 m**、RMSE **1.399 m**、AbsRel **0.193**、δ1 **0.632**、δ2 0.941、δ3 0.998。
  z 域 per-frame affine 退化（MAE 1.591 m / AbsRel 0.428 / δ1 0.382）；pure scale 更差（MAE 4.064 m / AbsRel 0.916）→ 见 REPORT §2.3 的病态解释。
- **训练/测试（不拟合测试 GT）**：inverse-depth affine — interleaved（偶训/奇测）test MAE **0.861 m** / AbsRel **0.186** / δ1 **0.649**；chronological（0–49训/50–99测）test MAE **1.100 m** / AbsRel **0.210** / δ1 **0.566**（同子集 oracle 0.780 m / 0.166 / 0.721）→ **跨时间尺度漂移**，全局静态标定不够。
- **可选 Depth Anything V2 Small 518**（20 帧子集）：raw Spearman **0.9885**、ORACLE inverse-depth affine MAE **0.444 m** / AbsRel **0.072** / δ1 **0.947**（MiDaS 同 20 帧 0.927 / 0.193 / 0.631），但 host 约 1039 ms/帧 vs MiDaS 56 ms/帧。
- **GT-depth TSDF+MC 重建**（`../dense_recon` C++ 引擎，ROI x[0,5.2] m，voxel 29.05 mm，100 帧）：**44,631 V / 82,277 T**，面积 31.88 m²，boundary edges 6,879，non-manifold 0，66 分量；对 GT 点云：GT→mesh 均值 **5.19 mm**（中位 3.01 mm），覆盖 @1cm/2cm/5cm = **92.0/97.8/99.1%**；mesh→GT 10.85 mm；**Chamfer 16.04 mm**、F@2cm 0.921。跨相机/留出（train 0–49 → held-out 50–99）：@2cm **95.6% / 93.3%**。
- **MiDaS+ORACLE TSDF**（oracle invd affine + GT poses，最有利条件）：对 GT 仅 **@2cm 7.9%**、均值 348.7 mm / 中位 244.9 mm、Chamfer 463.6 mm、235 分量 → MiDaS 256 深度不足以做该场景米制级稠密重建。
- 与 EuRoC 无 GT 的结论严格区分：本 Isaac P0 有米制 GT 深度/位姿，给出绝对误差；**未**对 Android/真机性能作结论。GT 只用于评测/校准分析。

## 目录
```
dense_eval_isaac/
├─ REPORT.md                    ★ 完整量化报告（结论/方法/表/图/失败/限制）
├─ README.md                    本文件
├─ scripts/
│  ├─ evaluate_depth.py         MiDaS/DA：raw Spearman、oracle 三对齐、train/test、分桶、coverage、图
│  ├─ supplement_invd_bins.py   inverse-depth oracle 分桶 + 同子集 oracle（推荐引用）
│  ├─ run_midas_wsl.sh          WSL：MiDaS（depthpass cam0/cam1 + P0 cam0）+ DA V2 20 帧
│  ├─ prepare_recon.py          dense_recon 输入（GT all / GT train0_49 / MiDaS invd oracle / cam1）
│  ├─ run_recon.sh              WSL：dense_recon 4 个 TSDF+MC 运行
│  └─ evaluate_recon.py         mesh vs GT 点云：覆盖率/Chamfer/F/topology/图
├─ results/
│  ├─ metrics.json              MiDaS/DA 全部汇总（真值入口）
│  ├─ supplement_oracle_invd.json  inverse-depth 分桶/子集 oracle
│  ├─ per_frame_metrics.csv     主 MiDaS 100 帧逐帧指标
│  ├─ per_frame_metrics_cam1.csv / per_frame_metrics_dav2_subset20.csv
│  ├─ sensitivity_p0_vs_depthpass.csv
│  ├─ recon_metrics.json        ★ 4 个 mesh 的拓扑/Chamfer/覆盖/F
│  └─ recon_coverage_per_frame.csv
├─ figures/                     16 张（对比图/散点/逐帧/尺度/分桶/DA/重建覆盖/拓扑/投影叠加…）
├─ logs/                        全部运行日志
└─ out/
   ├─ midas_depthpass_cam0_256/ （主）  midas_cam0_256/（P0 原 RGB 敏感性）
   ├─ midas_depthpass_cam1_256/（补充）  dav2_depthpass_cam0_20/（可选 20 帧）
   ├─ recon_inputs/{gt_all,gt_train0_49,midas_invd_oracle_all,gt_cam1_all}/
   ├─ recon_gt_all/             ★ GT-depth TSDF mesh（dense_mesh.ply 等；metric_semantics.json）
   ├─ recon_gt_train0_49/       留出实验 mesh
   ├─ recon_midas_invd_oracle_all/  MiDaS+oracle 上界 mesh
   └─ recon_gt_cam1_all/        跨相机 mesh
```

## 快速看结果
- 主对比图：[figures/comparison_frames_rgb_gt_midas_err.png](figures/comparison_frames_rgb_gt_midas_err.png)
- 逐帧指标：[figures/per_frame_metrics.png](figures/per_frame_metrics.png)；尺度不稳定性：[figures/scale_instability.png](figures/scale_instability.png)
- DA vs MiDaS（20 帧）：[figures/da_vs_midas_subset20.png](figures/da_vs_midas_subset20.png)
- 重建覆盖曲线：[figures/recon_coverage_curves.png](figures/recon_coverage_curves.png)；Chamfer/F：[figures/recon_chamfer_fscore.png](figures/recon_chamfer_fscore.png)
- 重建与图像对齐：[figures/recon_projection_overlay.png](figures/recon_projection_overlay.png)；俯视：[figures/recon_topdown_xy.png](figures/recon_topdown_xy.png)
- GT depth 证据：[../isaac_sim/out/warehouse_smoke_01_depth/evidence/depth_contact_sheet.jpg](../isaac_sim/out/warehouse_smoke_01_depth/evidence/depth_contact_sheet.jpg)
- GT depth 数据集说明：[../isaac_sim/out/warehouse_smoke_01_depth/README.md](../isaac_sim/out/warehouse_smoke_01_depth/README.md)

## 复现（在 `dense_eval_isaac/`）
```powershell
wsl -d Codex-Calib-Noetic-20261109 bash -lc 'bash "/mnt/d/视觉仓储/xunjing/slam-research/dense_eval_isaac/scripts/run_midas_wsl.sh"'
D:\isaacsim\6.2.0\python.bat scripts\evaluate_depth.py
D:\isaacsim\6.2.0\python.bat scripts\supplement_invd_bins.py
python scripts\prepare_recon.py
wsl -d Codex-Calib-Noetic-20261109 bash -lc 'bash "/mnt/d/视觉仓储/xunjing/slam-research/dense_eval_isaac/scripts/run_recon.sh"'
D:\isaacsim\6.2.0\python.bat scripts\evaluate_recon.py
```
GT depth 本身的生成/校验（`isaac_sim/scripts/render_depth_gt.py`、`validate_depth_gt.py`）见 `../isaac_sim/README.md` §10。

## 共享给 cpp-core / android-build
- GT depth（评测/校准，不作在线输入）：`xunjing/slam-research/isaac_sim/out/warehouse_smoke_01_depth/depth_gt/cam0/*.npy`（float32 米，z-depth；无效 +inf），时间戳/位姿沿用 P0；uint16 mm PNG 在 `depth_png/`。
- 稠密 mesh：`dense_eval_isaac/out/recon_gt_all/dense_mesh.ply`（44,631 V / 82,277 T，米制 Z-up，真实 GT-depth TSDF+MC），`dense.xmesh`；`dense_meta.json` 的 units 为引擎 EuRoC 模板（过时）→ 以 `metric_semantics.json`/`recon_metrics.json` 为准。
- 机器可读指标：`results/metrics.json`、`results/recon_metrics.json`、`results/supplement_oracle_invd.json`。
- **未在 Android 真机/APK 上实测这些网格/深度/模型延迟**；host 延迟不得当手机 FPS。

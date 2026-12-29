# isaac_semantic — C1/task-38：P0 仓库语义/实例标注数据集（cam0，100 帧，640×480）

**给 semantic-dev（task-39）微调训练/评测用。** 两个版本，同格式、同 split、同实例注册表：

| 目录 | 来源（`mask_source`） | 用途 | 校验 |
|---|---|---|---|
| **`data_rl/`（★ 主版本，推荐）** | **`rtx_semantic_instance_annotators`**：Isaac Sim 6.2 RTX Replicator `semantic_segmentation` + `instance_segmentation` 真实 annotator（463 Cube prim 授权 OpenUSD SemanticsLabelsAPI `class`）；semantic mask=纯 RL；instance mask=RL + 0.473% 几何 gap-fill | 训练/评测主数据 | `data_rl/validation_report.json` **9/9 PASS** |
| `data/`（几何 fallback / 交叉验证） | `prim_path_bbox_geometry_z_buffer_fallback`：P0 GT depth + P0 GT pose + `scene.usda` Cube AABB 的 z-buffer/SDF 几何推导（**非 RL annotator**） | 独立交叉验证（与 RL 一致 99.92%）、RL 实例 gap 填充源、降级备份 | `data/validation_report.json` **9/9 PASS** |

> 两个版本均 **GT 推导、仅离线训练/评测**（非在线算法输入）。`data_rl/` 是主交付；`data/` 保留用于复核/消融，并在 `data_rl` 的 instance gap（见下）处提供几何填充。
> `data_rl` 与 `data` 的 `images/cam0/` 均为 **P0 原 `cam0` RGB 的逐字节拷贝**（640×480；与 P0 depth/pose 同帧对齐；RL 重渲染 RGB 仅用于审计，差异 1.1–1.5/255，记录在 `data_rl/raw/frames/*.json.rgb_audit`）。
> 详细方法与统计：[REPORT.md](REPORT.md)；交叉验证：[results/cross_validation_rl_vs_fallback.json](results/cross_validation_rl_vs_fallback.json)；RL 合并报告：`data_rl/raw/rl_merge_report.json`。

## 0. 关键来源事实（RL 运行，100 帧，与 task-32 相同 pose 恢复）
- 复用 P0 `scene.usda` + 按 `gt.csv` 第 10k 行设置 `/World/Rig` 位姿（无物理步进，引擎 headless RTX）；cam0 640×480，100 帧。
- 463 个 `UsdGeom.Cube` prim 全部授权 `class`（7 类，0 unmatched）；实例 annotator 原始 `idToLabels` 348 个 id = BACKGROUND/UNLABELLED + 346 个 prim id，映射/合并为 **131 logical instances**。
- `semantic_segmentation` 返回 9 个 raw id：BACKGROUND(0)、UNLABELLED(1)、wall、other、floor、pallet、carton、shelf、ceiling；`colorize=False` uint32 → 按 `idToLabels['class']` 重映射为 `0..6`，未标注=255。
- `unlabeled` 43,519 px = P0 GT depth 无效亮带（396–470 px/帧）；annotator 自身无未标注区域。
- **深度审计**：RL 同 pass 的 `distance_to_image_plane` 与 task-32 P0 GT depth 差 **0.000–0.00001 m**；USD 相机位置 vs P0 `camera_poses.csv` ≤0.001 mm；RGB vs P0 平均绝对差 1.1–1.5/255。
- **RL instance pass 缺口**：在 **76/100 帧（frame 24–99）**，部分 prim（shelf bay、部分 light panel/其他、少量 carton/pallet/floor）在 instance 通道返回 BACKGROUND/UNLABELLED，但 semantic 通道仍正确标注；共 **145,278 px = 0.473%**（shelf 116,277 / other 27,002 / carton 1,511 / floor 488；逐帧 0–2,859 px）。**填充规则**：`RL inst==0 & RL sem!=255` 的像素复制 `data/` 几何 fallback 的 instance id；实测这些像素上 fallback 类别 == RL semantic 类别的比例 **100%**；填充后 semantic↔instance 类别不一致 **0 px**。最终 instance mask = RL（99.527% 像素）+ 几何填充（0.473%）。
- **RL vs fallback 独立交叉验证（100 帧全量）**：semantic 一致率 **99.92098%**（30,676,481 有效像素中 24,241 不一致）；instance 一致率（双方 >0 像素）**99.91546%**（25,812 不一致）；差异集中在 1–2px 边界/遮挡边与 label plate 小结构。→ 两种独立机制互证。
- 失败的 RL 尝试：23:04 OptiX/CUDA 201+bad allocation；23:06 `open_stage` access violation；23:23 全量 run 在 warmup 前被中断；23:21 2 帧 probe 成功、23:33:43–23:34:17 全 100 帧成功（日志 `logs/probe_semantics.log`、`logs/render_semantics_rl.log`、`logs/rl_probe_semantics.log`）。

## 1. 结论速览（`data_rl/`，主版本）

| 项目 | 实测 |
|---|---|
| 帧/相机/尺寸 | **100 帧 cam0**，640×480，RGB 与 P0 `cam0` 逐字节相同（P0 原图）；frame k ↔ P0 timestamp 50ms·k、`camera_poses.csv`/`gt.csv` row 10k |
| 类别（7） | `0 floor 地面`、`1 wall 墙`、`2 ceiling 天花板`、`3 shelf 货架`、`4 pallet 托盘`、`5 carton 纸箱/箱子`、`6 other 其他`（门/吊牌/灯板/rig；subclass 见 instance_map/boxes） |
| 语义 mask | `masks/semantic/cam0/*.png` uint8 0..6；**255=ignore**（GT depth 无效带 396–470 px/帧）；`.npy` 同值 |
| 实例 mask | `masks/instance/cam0/*.png` uint16 **1..131** 全局 logical id（0=ignore）；`.npy` 同值（RL + 0.473% 几何填充后） |
| 实例 | 总 **131** = floor 1 / wall 4 / ceiling 1 / shelf **12**（左右各 6 跨）/ pallet 5 / carton **96** / other 12（door 1, sign 3, start_banner 1, light_panel 6, robot_rig 1）；**可见 107**、从未可见 24；每帧可见 87–106（中位 96.5） |
| 覆盖 | 标注 **30,676,481 / 30,720,000 = 99.858%**；unlabeled 43,519（0.142%，= P0 depth 无效带） |
| 类别像素（labeled 占比） | floor **22.61%**、wall **4.12%**、ceiling **19.37%**、shelf **20.59%**、pallet **1.38%**、carton **24.68%**、other **7.26%** |
| 2D 框 | **9,567** 个可见 mask 紧致框（`pixel_count>=16`；<16px 的 18 个丢弃；均值 95.7 框/帧）：floor 100 / wall 300 / ceiling 100 / shelf 1021 / pallet 431 / carton 6965 / other 650 |
| 3D 框 | **131** 世界系 AABB（米，Z-up，yaw=0；130 个有 AABB，robot_rig 不可见无 AABB）；与 GT depth 回投影点包含性 **1,916,077/1,916,077 = 100%**（+2cm 容差） |
| 划分 | **train 70（0–69）/ val 15（70–84）/ test 15（85–99）**，按帧时序、互斥；同场景连续轨迹小数据（非跨场景泛化） |
| 校验 | `data_rl/validation_report.json` **9/9 PASS**（清单、mask 值/覆盖、semantic↔instance 0 不一致、boxes2d 9567/9567 精确、boxes3d 100% 包含、split、边界↔深度/RGB（Sobel 140.0 vs 36.41 = **3.85×**）、images==P0、stats 一致） |
| 与几何 fallback 互证 | semantic 99.921%、instance 99.915% 一致；gap 100% 类一致填充；详见 `results/cross_validation_rl_vs_fallback.json` |
| `data/`（fallback） | 同 100 帧、同 131 实例子集/类别/split；标记 `prim_path_bbox_geometry_z_buffer_fallback`；9/9 PASS；GT-depth |surface| 中位 3.1mm/p90 6.3mm；保留作独立复核/降级 |

![contact sheet](data_rl/contact_sheet.jpg)
> `data_rl/contact_sheet.jpg`：5 帧（0/25/50/75/99）× [P0 RGB | semantic 7 类 | instance 逻辑 id]；全 100 帧缩略：`data_rl/contact_sheet_all100_{rgb,semantic,instance}.jpg`；单帧彩图：`data_rl/masks/{semantic_vis,instance_vis}/cam0/`。几何 fallback 版对应 `data/contact_sheet.jpg`（视觉几乎一致）。

## 2. 目录与格式（`data_rl/` 与 `data/` 结构相同）
```
data_rl/  (主版本；data/ 为几何 fallback 版本，结构相同)
├─ images/cam0/000000..000099.png        # 640×480 RGB8，P0 原 cam0 RGB 拷贝（与 masks 同帧；同 P0 depth/pose）
├─ masks/semantic/cam0/000000..000099.png (uint8, 0..6, 255=ignore) + .npy
├─ masks/instance/cam0/000000..000099.png (uint16, 1..131, 0=ignore) + .npy
├─ masks/semantic_vis/cam0/*.png          # 类别配色可视化（非训练标签）
├─ masks/instance_vis/cam0/*.png          # 实例配色可视化
├─ labels.json                            # 类别表 id/name/zh/color/rgb、ignore id、实例分组、可选 coarse4 merge、来源说明
├─ split.json                             # train/val/test 帧号 + frame_to_split + 策略
├─ instance_map.json                      # 131 实例：global_id/uid/class/subclass/prim_paths/AABB/visible/可见帧/像素统计
├─ boxes2d.json                           # 100 帧 × 可见实例紧致框（xyxy/xywh/cxcywh_norm/pixel_count/truncated/split）
├─ boxes3d.json                           # 131 实例 world AABB（min/max/center/size/yaw=0/visible；130 有 AABB）
├─ coco_detection.json                    # COCO 检测（bbox-only；category id=0..6；image_id=frame+1）
├─ labels_yolo_det/cam0/*.txt             # YOLO detection: `cls cx cy w h`
├─ labels_yolo_seg/cam0/*.txt             # YOLO-seg: `cls x1 y1 ...` 外轮廓归一化多边形
├─ data_yolo.yaml                         # 7 类名/路径约定（帧划分用 split.json）
├─ semantic_meta.csv                      # 逐帧：类像素、unlabeled、可见实例、boxes、对齐/审计
├─ stats.json, manifest.json, SHA256SUMS.txt, validation_report.json
├─ camera_poses.csv / calib.json          # 从 P0 拷贝（cam0 optical→world；K fx=fy=480, cx=320, cy=240；无畸变）
├─ raw/                                   # prim_semantics.json、frames/*.json、render_manifest.json（RL 另含 rl_merge_report.json）
└─ (data/ 另有 raw 的 sdf_stats；data_rl 的 raw 含 depth_audit=0.000m、rgb_audit、instance_gap_filled_px)
```
脚本：`scripts/render_semantics.py`（RL annotator 渲染；已成功跑全 100 帧）、`build_masks_geometry.py`（几何 fallback）、`finalize_rl.py`（RL 实例 gap 填充 + 交叉验证）、`build_dataset.py`（文档/框/YOLO/COCO/统计/可视化）、`validate_semantics.py`（独立校验 9/9）。
日志：`logs/render_semantics_rl.log`、`logs/build_dataset_rl.log`、`logs/validate_semantics_rl.log`、`logs/finalize_rl.log`、`logs/build_masks_geometry.log`、`logs/build_dataset.log`、`logs/validate_semantics.log`、`logs/probe_semantics.log`、`logs/rl_probe_semantics.log`。**详细报告：[REPORT.md](REPORT.md)**。

## 3. 训练消费建议（给 semantic-dev）
- **语义分割**：读 `data_rl/masks/semantic/cam0`（uint8）；`ignore_index=255`；按 `split.json` 取 train/val/test；类别不均衡（pallet 1.38%、wall 4.12%、other 7.26%）→ 可加权 CE/Dice 或合并；floor/ceiling 是大面积易类；`other` 含门/吊牌/灯板/rig。**`data_rl` 与 `data` 的 semantic 一致率 99.92%，用任一均可；建议主结果报 `data_rl`，并注明 fallback 交叉验证。**
- **实例/检测**：`boxes2d.json` 或 YOLO det/seg（9,567 框，与 mask 精确一致；建议 `pixel_count>=64` 或仅保留 carton/pallet/shelf 等 object 类过滤，floor/wall/ceiling 是大块 stuff）；`masks/instance` 可直接做 mask 监督；2D 框是**可见像素紧致框**（不含被遮挡部分），非 3D 投影全框。
- **3D 框**：`boxes3d.json` 世界 AABB + `camera_poses.csv`/`calib.json` 投影；`instance_map.json.frames_visible`；`instance_id` 与 boxes2d/masks/instance 一致；robot_rig 无 AABB。
- **不要**把 val/test 帧混入 train；不要跨 split 复制同一帧增强；本数据仅 1 场景 100 帧，held-out 只是同轨迹后段；报告需注明 “Isaac P0 warehouse, 100 frames, small-data, RL RTX annotator masks (instance 0.47% geometric gap-fill)”。
- 推荐最小 baseline：UNet/轻量 DeepLab（640×480→7 类），报 mIoU/per-class IoU/混淆矩阵；检测可先只做 carton/pallet/shelf/other。**若用我们的 split/masks，必须如实写来源**（`label_source = Isaac P0 RTX semantic/instance annotator` 或 `geometry fallback`）与 split 策略。

## 4. 复现（在 `isaac_semantic/`）
```powershell
# RL 主版本（全 100 帧；首次成功于 23:33–23:34；启动约 40s）
pwsh -NoProfile -File ..\isaac_sim\scripts\run_isaac.ps1 -Script scripts\render_semantics.py -Log logs\render_semantics_rl.log -TimeoutSec 420 -ScriptArg '--out','data_rl','--clean','--subframes','8','--aa','0','--film-iso','500'
python scripts\finalize_rl.py                                   # RL instance gap→几何 fallback 填充 + 交叉验证
D:\isaacsim\6.2.0\python.bat scripts\build_dataset.py --data data_rl
D:\isaacsim\6.2.0\python.bat scripts\validate_semantics.py --data data_rl
# 几何 fallback（约 160s，无 Isaac 依赖）
python scripts\build_masks_geometry.py --out data --frames 0
D:\isaacsim\6.2.0\python.bat scripts\build_dataset.py --data data
D:\isaacsim\6.2.0\python.bat scripts\validate_semantics.py --data data
```
> 本机 Isaac 启动层不稳定（今日多次 OptiX/OOM/access violation）；RL 成功那次启动 42.8s、100 帧渲染约 34s。若复现失败，`data/` 几何 fallback 可独立重建；任何情况下都不得把 fallback 标为 RL 标注。

## 4.1 下游使用验证（由 semantic-dev / task-39 完成，非本任务产出；详见 `../warehouse_semantic/REPORT.md`）
- semantic-dev 已用 **`data_rl/` 作为主训练数据**（未混目录）：UNetSmall 1.2M from scratch，320×240，train70/val15/test15，28 epochs（host CPU 283 s）；held-out test（15 帧，完整 640×480）**mIoU 0.9385 / acc 0.9788**（per-class IoU：floor .986 / wall .847 / ceiling .983 / shelf .946 / pallet .897 / carton .950 / other .961）；零样本 COCO mIoU 0.0121 / OIV7 0.0869；ONNX 4.83MB；OpenCV 4.10 C++ 0.9358（1T 36 ms / 2T 20 ms，RSS ~108MB）。
- 对照：先前的几何 fallback `data/` 训练版在 fallback GT 上 0.9414、在 RL GT 上 0.9382（归档为 geomfallback）；semantic-dev 另写的独立几何 z-buffer fallback 与 `data_rl` 一致 **99.9861%**、与 `data/` 一致 99.9085%（`warehouse_semantic/results/independent_fallback_crosscheck.json`）。
- 结论：`data_rl` 可直接训练且标签版本鲁棒（RL vs fallback 训练差 <0.1 mIoU）；下游报告已注明 “RL annotator 标注、单场景 100 帧、时序 split、偏乐观、无真实仓库泛化”。`data_rl` 未被修改（本目录仅追加文档说明）。

## 5. 限制（如实）
1. **不是人工标注，也不是实拍传感器**：RL 版是 Isaac RTX annotator 对程序化 USD 仓库的语义/实例 ID pass；fallback 版是 P0 GT depth+AABB 几何推导。两者均为离线真值标签（GT 派生），用于训练/评测；不是在线算法输入。
2. **RL 实例通道缺口**：76/100 帧部分 prim 返回 background；0.473% 像素由几何 fallback 填补（类一致 100%，填后 mismatch 0）。若需“纯 RL 实例”，可用 `raw/rl_merge_report.json` 的 gap 掩码还原 0；不建议（实例监督会缺块）。
3. 场景是程序化 USD 仓库（非真实/商业资产）；仅 cam0、100 帧、5 s、1.26 m 直线+微摆；光照固定；无运动模糊/噪声/畸变；无增强/多场景（时间盒）。
4. 类别/实例粒度：carton 标签贴片并入 carton；shelf 按“侧×跨”合并（12 个）；floor 合并地砖/标线；门/吊牌/灯板/rig 归 `other`；pallet/carton/shelf 的 3D AABB 为世界轴对齐（场景盒均轴对齐）；3D 框包含被遮挡部分，2D 框只含可见像素。
5. 未标注 cam1 / 新视角 / 增强；未做 instance 3D 姿态；标签边界为像素级 ID 边界（无抗锯齿软边）；跨帧 ID 稳定但 semantic/instance annotator 的 raw id 每次 session 会变（我们重映射为 canonical 0..6 / 1..131）。
6. `data_rl/raw` 的 `rgb_audit` 是重新渲染 RGB vs P0 的差（1.1–1.5/255）；`images/cam0` 已换成 P0 原图（逐字节），mask 是 ID pass，不受 shading 影响；`raw/frames/*.json.rgb_sha256` 对应重渲染 RGB（不是最终 P0 拷贝），`SHA256SUMS.txt` 才是最终文件哈希。

---

## 6. Round2 / task-45：跨视角 & 跨布局泛化数据集（`data_multi` + `data_multi_ood`，2026-12-29 00:21）

**详细报告：[REPORT_MULTI.md](REPORT_MULTI.md)**；`data_rl`/`data` 未改动（data_rl 1,014/1,014 SHA 复核一致）。

| 数据集 | 内容 | 划分（按序列） | 校验 | 规模 |
|---|---|---|---|---|
| **`data_multi/`**（★ 同仓库·新轨迹） | 全新相机轨迹（x 0.6–7.6 m、\|y\|≤0.48、z 0.90–1.36、\|yaw\|≤25.2°、\|pitch\|≤7.4°、\|roll\|≤3°；含近景左右看货架 + **反向回望**），290 帧 cam0 RGB+semantic/instance+depth+pose | **train 160** = seqA_deep_forward(80)+seqB_lateral_forward(80)；**val 60** = seqC_closeup_shelf；**test 70** = seqD_reverse_view；无帧/序列跨 split | **11/11 PASS**（15.49 s）；SHA 3,785 全通过 | 0.75 GB / 3,793 files |
| **`data_multi_ood/`**（★ 新布局·新外观，**仅 test**） | 同 scene.usda + 确定性改动：5 托盘(+箱)移位/换侧、3 吊牌移位、6 货架纸箱搬到地面、6 材质换色、20 灯暖化/调暗、曝光 500；**不同布局/外观**，40 帧，**绝不训练** | `ood_test` 40 | **11/11 PASS**（2.34 s）；SHA 536 全通过 | 0.11 GB / 544 files |

- **mask 来源（重要，如实）**：新视角下 RL `semantic_segmentation` 正常，但 **RL `instance_segmentation` 在新视角坍缩**（`data_multi` 16.57% 像素返回 BACKGROUND；0/290 帧完整；反向帧最高 86.8%；OOD 1.28%）→ 最终 **semantic = RL annotator**（几何 fallback 与之一致 99.928%/99.939%；冲突像素 0.072%/0.061% 置 ignore）；**instance = 完整几何 fallback**（prim-path/AABB z-buffer + 渲染 GT depth + GT pose；|sdf| 中位 2.28/2.02 mm、p90 4.91/4.93 mm、≤1 cm 99.91%/99.87%）；冲突像素 ignore 后 **semantic↔instance 0 不一致**。`mask_source = rtx_semantic_annotator + prim_path_bbox_geometry_z_buffer_fallback_instance`；RL instance 仅作互证（在其有输出像素上一致 99.906%/99.925%）。**instance mask 不是 RL annotator 输出**。
- **统计**：`data_multi` 标注 88,878,432/89,088,000 = **99.7648%**（unlabeled 209,568 = depth 无效 145,103 + 冲突 ignore 64,465）；类占比 floor 18.85 / wall 17.74 / ceiling 13.69 / shelf 16.86 / pallet 1.10 / carton 19.97 / other 11.79%（labeled）；131 实例（可见 130）；**boxes2d 13,269**（train 8,788 / val 2,542 / test 1,939；<16px 丢 142）；3D AABB 131（130 有效）；3D 点包含 **5,554,953/5,554,953=100%**；边界 depth>2cm 40.93%（膨胀 61.12%）、RGB Sobel 4.81×；pose err ≤8.6e-7 m。
  `data_multi_ood` 标注 12,263,164/12,288,000 = **99.7979%**（unlabeled 24,836 = 17,336 + 7,500）；类占比 floor 14.41 / wall 11.17 / ceiling 12.68 / shelf 18.42 / pallet 0.36 / carton 27.04 / other 15.91%；可见 102；boxes2d 2,158；3D 包含 766,463/766,463=100%；RGB 均值 145.0（更亮暖/粉彩 OOD；multi 68.7）。
- **`data_multi` test 分布提示**：seqD 反向末段看向无特征前墙 → 全 70 帧 wall 40.5%、other 2.1%、shelf 9.7%；frame 260–289 wall 67.8%、shelf 1.3%、仅 2–10 实例/帧；建议检测/平衡对比另报 **`seqD[220:260]`（40 帧 reverse-core：floor 20.9/wall 20.0/ceiling 17.8/shelf 16.0/pallet 1.2/carton 21.5/other 2.7；1,774 框；每帧 17–63 可见）**；`seqD` 全 70 帧仍为官方 test、`260–289` 可作墙/地面压力子集。
- **用法**：跨视角泛化 → 用 `data_rl`（或 +`data_multi` train）训练，评 `data_multi` val(seqC)/test(seqD)/reverse-core；跨布局泛化 → 评 `data_multi_ood`（40 帧，**仅 test**）；**禁止**用 seqC/seqD/ood 训练。文件结构与 `data_rl` 相同，另含 `depth/cam0/*.npy`（float32 米，+inf 无效）、`depth_png/`（uint16 mm）、`depth_vis/`、`camera_poses.csv`（列 `frame_index,timestamp_ns,seq,split,cam0_*`）、`trajectory.csv`、`contact_sheet_all_{rgb,semantic,instance,depth}.jpg`；`split.json` 含序列级划分、`frame_to_split/frame_to_seq`；`raw/multi_merge_report.json` 记录 hybrid 构成/RL 审计/逐帧；`raw/ood_layout_changes.json` 记录 OOD 改动。
- **OOD 限制**：同 463 prim/131 实例/7 类（仅移动/换色，无新物体类别/新拓扑）；40 帧单轨迹；RGB 明显更亮更暖（145 vs 69）；首版过曝（160–177）已重渲修正（`logs/render_multi_ood.log`）；`pallet` 仅 0.36%；仅作跨布局/外观测试，不代表真实仓库泛化。其余限制（手设计轨迹、无 IMU、几何 fallback 依赖渲染 depth、单 cam0、无增强）见 [REPORT_MULTI.md §8](REPORT_MULTI.md)。
- 复现：`scripts/render_multi.py`（`--skip-multi` 可只重渲 OOD）→ `finalize_multi.py [--only data_multi_ood]` → `build_multi.py --data data_multi[_ood]` → `validate_multi.py --data ...`；日志 `logs/{render_multi,render_multi_ood,finalize_multi,finalize_multi_ood,build_multi,build_multi_ood,validate_multi,validate_multi_ood}.log`。交叉验证：`results/cross_validation_multi_vs_geometry.json`。

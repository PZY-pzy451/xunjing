# C5 / task-45 报告：Isaac 仓库跨视角 / 跨布局泛化数据（`data_multi` + `data_multi_ood`）

**目标**：解决 task-38/39 只有 P0 100 帧单场景、时序 split 偏乐观的问题：在**同一 P0 仓库布局**上用**全新相机轨迹**渲染 **290 帧** RGB+semantic/instance mask+depth+pose（`data_multi/`，按**序列**隔离 train/val/test），并额外做**不同布局+外观**的 **40 帧** test 集（`data_multi_ood/`，**仅测试、绝不训练**）。
**交付**：`xunjing/slam-research/isaac_semantic/{data_multi,data_multi_ood}/`（新目录；`data_rl`、`data`、原 P0 **未改**：`data_rl` 1,014/1,014 SHA 校验仍一致）；`scripts/{render_multi,finalize_multi,build_multi,validate_multi}.py`；`logs/`；`results/cross_validation_multi_vs_geometry.json`；本报告 + `README.md §6`。`data_multi` **3,793 files / 0.75 GB**；`data_multi_ood` **544 files / 0.11 GB**。
**校验**：两个数据集 `validation_report.json` 各 **11/11 PASS**（`data_multi` 15.49 s；`data_multi_ood` 2.34 s）；`SHA256SUMS` 全量校验 3,785 / 536 文件通过。

---

## 0. 总览

| 项目 | `data_multi`（同布局·新轨迹） | `data_multi_ood`（新布局·新外观） |
|---|---|---|
| 帧数 | **290**（4 序列，4 段连续轨迹） | **40**（1 序列 `ood_test`） |
| 划分 | **train 160 = seqA_deep_forward(80)+seqB_lateral_forward(80)；val 60 = seqC_closeup_shelf；test 70 = seqD_reverse_view**（按序列隔离，无帧/序列跨 split） | **ood_test 40（仅 test，不进训练）** |
| 场景 | 同 P0 `scene.usda`（P0 布局；未改） | 同 `scene.usda` + 确定性布局/外观改动（§2） |
| 相机轨迹 | **全新**、非 P0 路径（P0 仅 x 0.22–1.5 m、y±0.06、z=1.05、|yaw|≤3.6°）：x 0.6–7.6 m、|y|≤0.48、z 0.90–1.36、|yaw|≤25.2°、|pitch|≤7.4°、|roll|≤3°；train/val 前视+近景，test 反向看 −X | x 0.9–7.4 m；同风格（|y|≤0.26、z 0.92–1.20、|yaw|≤13.8°、|pitch|≤4.6°、|roll|≤1.7°）；**新布局**下前视 |
| 分辨率/相机 | 640×480 cam0，K fx=fy=480, cx=320, cy=240（无畸变），与 P0 相同 | 同 |
| RGB | **重新渲染**（新 pose；非 P0 RGB）；平均亮度 51.9–80.5（均值 68.7） | 重新渲染；**更亮/暖/粉彩**：137.9–154.5（均值 145.0），约 2.1× multi；仍可读、未大面积过曝 |
| depth | 同 pass `distance_to_image_plane`：`depth/cam0/*.npy` float32 米（无效 +inf）+ `depth_png/` uint16 mm（无效 0）；有效 **99.837%** | 同；有效 **99.859%** |
| 语义 mask | **RL `semantic_segmentation` annotator**（纯 RL；7 类），冲突像素置 255（见 §3）→ 覆盖 **99.765%** | 纯 RL semantic；覆盖 **99.798%** |
| 实例 mask | **完整几何 fallback**（prim-path/AABB z-buffer + GT depth + GT pose；RL instance pass 在新视角坍缩，见 §3）；1..131；与 semantic 0 不一致 | 同 |
| 实例 | 131 逻辑实例（同 `data_rl` 注册表/ID）；可见 **130**；每帧可见 2–101（中位 44） | 131；可见 **102**；每帧 14–99（中位 57.5） |
| 类别像素占比（labeled） | floor 18.85%、wall 17.74%、ceiling 13.69%、shelf 16.86%、pallet 1.10%、carton 19.97%、other 11.79% | floor 14.41%、wall 11.17%、ceiling 12.68%、shelf 18.42%、pallet 0.36%、carton 27.04%、other 15.91% |
| 2D 框 | **13,269**（≥16px；<16px 丢 142）；train 8,788 / val 2,542 / test 1,939；by class floor 290/wall 749/ceiling 275/shelf 1,445/pallet 640/carton 8,764/other 1,106 | **2,158**（丢 15）；floor 40/wall 107/ceiling 38/shelf 222/pallet 84/carton 1,478/other 189 |
| 3D 框 | 131 AABB（130 有效，robot_rig null）；**新布局 OOD 的 AABB 已按移动后几何重算** | 131 AABB（130 有效）；新布局坐标 |
| 校验 | **11/11 PASS**：semantic↔instance 0 不一致；boxes2d 13,269/13,269；3D 包含 **5,554,953/5,554,953=100%**；split 序列隔离；边界 depth>2cm 40.93%/膨胀 61.12%，RGB Sobel 边界 139.9 vs 全图 29.1=**4.81×**；pose err ≤8.6e-7 m；SHA 3,785；统计一致 | **11/11 PASS**：0 不一致；boxes2d 2,158/2,158；3D 包含 **766,463/766,463=100%**；split=ood_test；边界 depth 45.28%/66.31%，RGB Sobel **4.34×**；pose err ≤2.1e-6 m；SHA 536；统计一致 |
| 互证（RL vs 几何） | RL semantic vs 几何 semantic 一致 **99.928%**（30.68M 级像素中 64,465 冲突）；RL instance 仅在 83.43% 像素有输出，**16.57% 为 background**；RL instance 在其有输出像素上 vs 几何一致 **99.906%** | sem 一致 **99.939%**；RL instance bg 1.28%；RL instance where present 一致 99.925% |
| 几何 fallback | |surface| 中位 **2.28 mm**、p90 4.91 mm、≤1cm **99.91%** | 中位 **2.02 mm**、p90 4.93 mm、≤1cm **99.87%** |
| 大小 | 0.75 GB / 3,793 files | 0.11 GB / 544 files |

![data_multi contact sheet](data_multi/contact_sheet.jpg)
> `data_multi/contact_sheet.jpg`：8 帧（seqA/B/C/D × 2）× [新视角 RGB | semantic | instance | depth(turbo 0.8–9m)]；全 290 帧缩略：`data_multi/contact_sheet_all_{rgb,semantic,instance,depth}.jpg`；`data_multi_ood/contact_sheet.jpg`（5 帧）+ 全 40 帧缩略。

## 1. 新相机轨迹（`scripts/render_multi.py`；解析式，无物理碰撞；`trajectory.csv`/`camera_poses.csv`）
- 复用 task-38/32 的 pose 恢复：`open_stage(scene.usda)` → 463 Cube prim 授权 7 类 `class` → `/World/Rig` 按目标相机位姿设置（不 step 物理）→ 同一组 RL annotators（`rgb`, `semantic_segmentation`, `instance_segmentation`, `distance_to_image_plane`, `ReferenceTime`）→ 6 帧预热 → 逐帧输出。
- 相机目标 `(x,y,z,yaw,pitch,roll)`：`x` 沿轨迹 smoothstep（缓入缓出），`y/z/yaw/pitch/roll` 为不同频率/相位的正弦（幅度见总览）。相机 pose = `R_wc=R_body·R_BS(cam0)`、`t_wc`；body pose 由 `t_body=t_wc−R_body·t_BS` 反算；USD 相机实际位置 vs 目标误差 **≤2.1e-6 m**。`camera_poses.csv` 列：`frame_index,timestamp_ns,seq,split,cam0_tx..tz,cam0_qx..qw`（OpenCV optical RDF→world，wxyz）；`trajectory.csv` 另含 local index、yaw/pitch/roll、body xyz。每序列 `timestamp_ns=50 ms×local_index`（20 Hz）。**无 IMU/物理 GT**（非物理步进轨迹）。
- 序列（全局 frame 0–289）：`seqA_deep_forward` 0–79（train，x 0.60→7.00 前视，y±0.38，z 1.05±0.16，yaw±14.9°）；`seqB_lateral_forward` 80–159（train，x 1.00→7.20，y±0.42，z 1.18±0.14，yaw±17.2° 随横向摆动）；`seqC_closeup_shelf` 160–219（val，x 2.00→6.80，y±0.34，z 1.12±0.20，yaw±25.2° 左右近看货架，pitch±7.4°）；`seqD_reverse_view` 220–289（test，x 7.60→1.25 倒退，yaw=π±13.8° 看向 −X/起始方向）；`ood_test` 0–39（x 0.90→7.40 前视）。
- **与 P0 不重复**：P0 仅覆盖 x 0.22–~1.5 m 近起点、|yaw|≤3.6°、z=1.05 恒定；本数据覆盖 x 至 7.6 m、任意 y/z/yaw/pitch/roll、近景与反向视角（P0 中从未出现的更深 aisle、近货架、回望方向）。
- **测试集分布提示（重要）**：seqD 反向行驶 x 7.6→1.25 m，末段看向起始端**无特征前墙**：frame 258–289 有 32 帧可见实例 <20；frame 260–289（30 帧）wall 占 **67.8%**、shelf 仅 1.3%、实例 2–10、仅 165 框；全 seqD 70 帧 wall 40.5%、other 2.1%、shelf 9.7%、carton 13.4%。→ **官方 test=seqD 全部 70 帧**；若做检测/平衡对比，建议同时报 **`seqD[220:260]`（40 帧，x 7.6→约 3.5；1,774 框；类占比 floor 20.9/wall 20.0/ceiling 17.8/shelf 16.0/pallet 1.2/carton 21.5/other 2.7；每帧 17–63 可见）** 作为 “reverse-core” 子集；`260–289` 可作“墙/地面压力子集”。不要为拿分把 seqD/ood 混入训练。

## 2. OOD 布局/外观改动（`data_multi_ood/raw/ood_layout_changes.json`，确定性；仅 test）
- **托盘+堆叠纸箱整体移动 5 组**（同组 prim 同步平移；原位置 → 新位置）：P0 (1.95,1.0)→(2.80,1.0)；P1 (4.60,−1.0)→(4.90,+1.0)（换侧）；P2 (6.20,1.0)→(6.60,−1.0)（换侧）；P3 (8.00,−1.0)→(7.90,+1.0)（换侧）；P4 (9.30,1.0)→(9.10,−1.0)（换侧）。
- **吊牌 3 组**（牌+方块+吊杆同步）：Sign0 +0.70,+0.50；Sign1 +0.20,−0.45；Sign2 −0.50,+0.35。
- **6 个货架纸箱搬到过道地面**（连同标签贴片）：L/bay1/layer0→(1.55,−0.66)、L/bay2→(3.70,−0.66)、L/bay3→(5.70,+0.66)、L/bay4→(7.35,−0.68)、R/bay2→(3.70,+0.66)、R/bay5→(8.35,−0.64)（原货架位置留空；z 落到地面 h/2）。
- **材质换色 6 个**：Floor (0.31,0.32,0.34)→(0.40,0.35,0.30)；Wall (0.55,0.58,0.61)→(0.58,0.50,0.43)；Ceiling (0.60,0.62,0.64)→(0.72,0.72,0.68)；Shelf (0.58,0.59,0.60)→(0.16,0.34,0.30)（青绿钢架）；Beam (0.88,0.42,0.08)→(0.80,0.25,0.12)；Wood (0.56,0.40,0.24)→(0.42,0.30,0.20)。**未改类别/prim 路径**；AABB 重新计算。
- **灯光 20 个**：6 个 Lamp 强度 ×1.00、颜色暖化 (1.0,0.92,0.80)；12 个 Fill ×0.85；Dome ×0.75；Sun ×0.90；filmIso 保持 500。**首版 OOD**（filmIso 650+Lamp×1.15，过度曝光 RGB 160–177）已重渲染修正为现版（RGB 137.9–154.5，均值 145.0；明显更亮更暖/粉彩，但仍清晰可读）→ 作为外观 OOD；`logs/render_multi.log`（首版）与 `logs/render_multi_ood.log`（现版，--skip-multi --clean）均保留。
- **OOD 只是有限布局/外观变化**：同一 463 prim / 131 逻辑实例 / 7 类，无新增物体类别；移动/换色而非新仓库；故为 “cross-layout/appearance” 测试而非真正新场景。40 帧、单序列，仅 test。

## 3. RL instance pass 在新视角的坍缩与混合 mask（必须如实引用）
- 新轨迹 RL 渲染（`logs/render_multi.log`，00:14:24–00:15:46，330 帧 96.6 s）：**semantic annotator 正常**（`unlabeled` = depth 无效带，0–952 px/帧）；**`instance_segmentation` 在新视角严重失效**：`data_multi` 中 **14,760,883 / 89,088,000 px = 16.57%** 返回 BACKGROUND（**0/290 帧**有完整 RL 实例；如 frame 79 bg 17,040、frame 99 44,543、frame 239 136,602、frame 279 266,556=86.8% 且仅 1 个 raw 实例；深 aisle/反向视角最严重）；`data_multi_ood` bg 156,925 px=1.28%（其轨迹更靠近 P0 前段）。RL instance **在其有输出的像素上仍准确**：与几何 fallback 一致 **99.906%**（multi）/ **99.925%**（OOD）。这是 task-38 已观察到的 RTX instance-id 覆盖问题（P0 时 0.473%）在新视角被放大；未定位 RTX 内部根因。
- **最终 mask 采用混合方案（如实标注）**：
  - **semantic = RL `semantic_segmentation` annotator**（真实 RTX；7 类）。几何 fallback 独立计算的 semantic 与 RL 一致 **99.928%**（multi；冲突 64,465 px=0.072% of all）/ **99.939%**（OOD；7,500 px=0.061%）。
  - **instance = 完整几何 fallback**（task-38 的 prim-path/AABB z-buffer：P0 `scene.usda` Cube AABB（OOD 用移动后 AABB）+ 渲染 GT depth + GT camera pose + K；|sdf| 最小 prim → 逻辑实例）。在 P0 上该 fallback 与 RL instance 一致 99.915%、与 RL semantic 99.921%；本数据 |sdf| 中位 2.28/2.02 mm、p90 4.91/4.93 mm、≤1 cm 99.91%/99.87% → 几何归属可靠。**instance mask 不是 RL annotator 输出**。
  - **一致性约束**：`semantic!=255 ⇔ instance>0` 且 `class(instance)==semantic`；把 RL semantic 与几何实例类别冲突的像素置 ignore（multi 64,465 px=0.072%；OOD 7,500=0.061%；按类：multi floor 24,285/wall 4,576/shelf 18,922/pallet 9,749/carton 6,856/other 77）→ **semantic↔instance 0 不一致**；最终标注率 multi **99.7648%**、OOD **99.7979%**（unlabeled = depth 无效 + 冲突 ignore，不 inpaint）。
  - `mask_source = "rtx_semantic_annotator + prim_path_bbox_geometry_z_buffer_fallback_instance"`（写入 `manifest.json`/`labels.json`/`stats.json`/`raw/frames/*.json`/`raw/multi_merge_report.json`；`raw/render_manifest.json` 是 finalize 前的渲染记录，最终以 merge report/build manifest 为准）。
- 交叉验证文件：`results/cross_validation_multi_vs_geometry.json`（含逐帧 RL 实例 background 数、semantic/instance 一致率、drop 统计、SDF）。

## 4. 划分与使用建议（给 task-39/44）
- **官方 split**（`split.json`）：train `seqA+seqB`=160 帧/8,788 框；val `seqC`=60 帧/2,542 框；test `seqD`=70 帧/1,939 框；**按序列隔离、无泄漏**。OOD `ood_test`=40 帧/2,158 框，**仅评估**。
- **推荐实验**（不改数据，报告时写清）：
  1. **跨视角泛化**：用 `data_rl`（或 `data_rl`+`data_multi` train）训练，在 `data_multi` val(seqC 近景)/test(seqD 反向) 评估，另报 `seqD[220:260]` reverse-core 子集（更平衡、避免 260–289 前墙主导）；与 data_rl 的 P0 时序 test 对比。
  2. **跨布局/外观泛化**：在 `data_multi_ood`（40 帧）评估（用 `data_multi` val 选模、不碰 ood）；报告 per-class IoU/mAP 与 RGB 亮度差（OOD 均值 145 vs 训练 ~69）影响。
  3. **再训练**：可把 `data_multi` train（160）加入训练；**禁止**用 seqC/seqD/ood 训练；若同时用 data_rl train，需在报告中说明 train 组成（P0 70 + seqA/B 160）且 val/test 各自独立（data_rl val/test 的帧与 seqC/D 不同源；不要合并后随机切）。
- **注意**：`data_multi` train 分布（floor 17.4–19.4%、wall 8.6–12.2%、carton 20.4–25.2%、shelf 16.7–19.1%、other 14.3–15.1%）与 P0 相近但视角更广；val seqC 更偏 shelf（22.4%）；test seqD 更偏 wall（40.5%）。`other` 在 test 仅 2.1%（反向看不到门/吊牌）；`pallet` 全线偏少（0.4–1.5%）。检测训练请按 pixel_count/object 类过滤；用 per-class 指标，勿只看 mIoU/accuracy。OOD `pallet` 仅 0.36%，`carton` 27.0%。
- 2D 框 = 可见像素紧致 bbox（非 3D 投影全框）；3D 框 = 世界轴对齐 AABB（OOD 为新布局；含被遮挡部分）；`instance_id` 与 masks/boxes/instance_map 一致；`boxes2d` 含 `seq`/`split`；YOLO det/seg、COCO detection 已生成（共 13,269 + 2,158 框）。

## 5. 校验结果（`data_multi/validation_report.json` / `data_multi_ood/validation_report.json`）
| 检查 | data_multi（290 帧） | data_multi_ood（40 帧） |
|---|---|---|
| inventory | 290×7 文件类型全；boxes2d 290；boxes3d/instance_map 131 | 40×7；40；131 |
| mask_values_and_coverage | labeled 88,878,432/89,088,000=**99.7648%**；unlabeled 209,568；7 类均存在 | 12,263,164/12,288,000=**99.7979%**；unlabeled 24,836 |
| semantic_instance_consistent | **0** / 0 | **0** / 0 |
| depth_npy_png_semantic | PNG vs NPY ≤0.5 mm；PNG 无效位 0 错；raw valid 一致；npy invalid 145,103 ⊆ sem unlabeled 209,568（+64,465 冲突 ignore） | ≤0.5 mm；0 错；一致；17,336 ⊆ 24,836（+7,500） |
| boxes2d_match_masks | **13,269/13,269**；0 error | **2,158/2,158**；0 error |
| boxes3d_contain_masked_depth | **5,554,953/5,554,953=100%**（+2cm；outside 0） | **766,463/766,463=100%** |
| split_sequence_isolated | train 160/val 60/test 70；overlaps 0；seqA,B→train；seqC→val；seqD→test；union=全部 | 仅 ood_test 40；union=全部 |
| boundary_alignment | 实例边界 depth>2cm 精确 40.93%、膨胀 61.12%；RGB Sobel 边界 139.9 vs 全图 29.1=**4.81×** | 45.28%/66.31%；179.4 vs 41.3=**4.34×** |
| images_and_pose_audit | pose err max **8.58e-7 m**；287/290? `split/seq record mismatches=0` | pose err max **2.07e-6 m**；0 |
| labels_instance_stats_consistent | 131/visible 130；stats unlabeled=actual 209,568 | 131/visible 102；24,836 |
| sha256sums | **3,785/3,785** 全通过 | **536/536** 全通过 |
| overall | **11/11 PASS**，15.49 s | **11/11 PASS**，2.34 s |

## 6. 过程/失败记录（如实）
1. **首次 2 帧 probe**（`--limit-multi 2`）发现轨迹在 `n=2` 时 frame1 直接落在终点 x=8.4（靠近卷帘门，画面 mostly other）；修正：轨迹 x 上界收到 7.0–7.6（门距离 ≥4 m），并确认完整轨迹每帧正常。probe 数据已清/覆盖。
2. **RL instance pass 在新视角坍缩**（§3）：最初期望像 data_rl 那样只补 0.47% gap；实际 full render 中 bg 16.57%（multi），反向帧最高 86.8%。→ 决定：semantic 保留 RL；instance 改用**完整几何 fallback**（非仅 gap fill）+ 冲突像素 ignore；重写 `finalize_multi.py`（8 进程并行，290 帧 55.8 s + OOD 40 帧 9–10 s）并重跑；build/validate 全部重算。`finalize_multi.py` 初版有 `gid_class` 作用域 NameError → 修复后成功。
3. **OOD 首版过曝**（filmIso 650 + Lamp×1.15 → RGB 160–177，偏粉白）：调回 filmIso 500、Lamp×1.00、Fill×0.85、Dome×0.75、Sun×0.90、材质略降；用 `--skip-multi --clean` **仅重渲 OOD**（启动 14.2 s、40 帧 25.94 s）→ RGB 137.9–154.5（均值 145.0），仍为明显更亮/暖/粉彩的 OOD 外观；`finalize_multi.py --only data_multi_ood`、`build_multi --data data_multi_ood`、`validate_multi` 重跑通过。日志 `logs/render_multi.log`（首版）、`logs/render_multi_ood.log`（现版）。
4. 其它修复：`validate_multi.py` 对 hybrid 的 semantic unlabeled ⊇ depth invalid 关系放宽（原来要求相等）；`build_multi.py` 的 `mask_source`/`mask_composition` 改从 merge report 读取；`data_rl`/`data` 未触碰（data_rl 1,014/1,014 SHA 复核一致）。
5. 未做（时间盒）：真正新布局/新货架/新物体类别（OOD 仅为现有 prim 移动+换色）；更多视角/高度/俯仰幅度/环形轨迹（仅 4 条+OOD 1 条手设计轨迹）；cam1；IMU/物理 GT；训练/评估实验（属 task-39/44，semantic-dev 正在跑检测）；RL instance 坍缩根因；seqD 轨迹重设计（末段前墙主导，已给 reverse-core 子集与说明）。

## 7. 文件/复现（`isaac_semantic/`）
```
data_multi/        ★ 同布局新轨迹，290 帧（0.75 GB；validation 11/11 PASS）
  images/cam0/*.png | masks/{semantic,instance}/cam0/*.{png,npy} | depth/cam0/*.npy | depth_png/cam0/*.png
  masks/{semantic_vis,instance_vis}/cam0 | depth_vis/cam0
  labels.json split.json instance_map.json boxes2d.json boxes3d.json coco_detection.json
  labels_yolo_{det,seg}/cam0/*.txt data_yolo.yaml stats.json semantic_meta.csv manifest.json SHA256SUMS.txt validation_report.json
  camera_poses.csv trajectory.csv contact_sheet.jpg contact_sheet_all_{rgb,semantic,instance,depth}.jpg
  raw/{prim_semantics.json, frames/*.json, multi_plan.json, render_manifest.json, multi_merge_report.json}
data_multi_ood/    新布局/外观，40 帧（0.11 GB；validation 11/11 PASS；仅 test）
  ...同结构... + raw/ood_layout_changes.json
results/cross_validation_multi_vs_geometry.json
scripts/{render_multi,finalize_multi,build_multi,validate_multi}.py
logs/{render_multi.log, render_multi_ood.log, finalize_multi.log, finalize_multi_ood.log, build_multi.log, build_multi_ood.log, validate_multi.log, validate_multi_ood.log}
```
复现命令（`isaac_semantic/`）：
```powershell
# 全量（同布局新轨迹 290 + OOD 40，一次 Isaac 会话；~97 s + 启动）
pwsh -NoProfile -File ..\isaac_sim\scripts\run_isaac.ps1 -Script scripts\render_multi.py -Log logs\render_multi.log -TimeoutSec 600 -ScriptArg '--out-root','.','--clean','--subframes','8','--aa','0','--film-iso','500'
python scripts\finalize_multi.py                                   # hybrid masks + RL vs geometry 交叉验证（并行 ~66 s）
D:\isaacsim\6.2.0\python.bat scripts\build_multi.py --data data_multi
D:\isaacsim\6.2.0\python.bat scripts\build_multi.py --data data_multi_ood
D:\isaacsim\6.2.0\python.bat scripts\validate_multi.py --data data_multi
D:\isaacsim\6.2.0\python.bat scripts\validate_multi.py --data data_multi_ood
# OOD 单独重渲（过曝修正版）：追加 '--skip-multi','--clean' → 然后 finalize_multi --only data_multi_ood → build/validate data_multi_ood
```

## 8. 限制（如实）
1. **同场景家族**：`data_multi` 与 `data_rl` 共用同一 P0 程序化仓库/资产/灯光风格（仅相机轨迹新）；`data_multi_ood` 也仅**移动 5 托盘/3 吊牌/6 纸箱 + 换 6 材质 + 调灯/曝光**，同 463 prim/131 实例/7 类，无新物体/新布局拓扑；不等于真实仓库泛化。
2. **mask 来源是混合**：semantic=RL RTX annotator（冲突 0.07% 置 ignore）；**instance=几何 fallback，不是 RL annotator**（RL instance 新视角坍缩）。几何 fallback 依赖渲染 GT depth（无传感器噪声）、精确相机位姿与轴对齐盒几何；对真实 RGB-D/复杂非盒物体不适用。请引用 `mask_source` 与 `results/cross_validation_multi_vs_geometry.json`。
3. **轨迹手设计**（正弦平滑、少量 pitch/roll、|y|≤0.48 m 不进近货架；无物理/IMU、无碰撞仿真）；不覆盖贴脸货架、急转/回环、遮挡严重视角；`seqD` 末段前墙主导（见 §1 建议子集）；test 类分布与 train 不同（wall 40.5%）。
4. **OOD 外观偏亮/暖/粉彩**（RGB 均值 145 vs 训练 69）；这是有意外观 OOD，但也使难度叠加（亮度+布局）；首版过曝已修；未做曝光/光照多档消融。
5. **规模**：290 + 40 帧、单 cam0、640×480、无畸形变/噪声/运动模糊；OOD 仅 40 帧单轨迹；`pallet` 极稀少（OOD 0.36%）；未做实例 3D 姿态/旋转框；无增强；单场景家族 → 结论限定为 “Isaac P0 warehouse family; synthetic; not real-world”。
6. **下游**：本任务只交数据（+校验/统计/文档），未训练模型；`data_rl` 的 100 帧 P0 时序 split 结果仍是 “同场景时序、偏乐观”；用 data_multi/ood 评估时请分别报告 val(seqC)/test(seqD)/reverse-core/OOD，并如实写 hybrid mask 与分布差异。

# C1 / task-38 报告：Isaac P0 仓库语义/实例标注数据集（cam0，100 帧）

**目标**：为 C 产品级“仓库数据微调分割/检测”（semantic-dev, task-39）生成**真实**语义分割、实例分割与 2D/3D 框标签。
**交付**：`xunjing/slam-research/isaac_semantic/`；**主版本 `data_rl/`**（Isaac Sim 6.2 RTX `semantic_segmentation` + `instance_segmentation` 真实 annotator 输出，100 帧 cam0，640×480，131 逻辑实例，9,567 个 2D 框，131 个 3D AABB，7 类语义，9/9 校验 PASS）；
**交叉验证/降级版本 `data/`**（prim-path/AABB + P0 GT depth 几何 z-buffer fallback，同格式同 split，9/9 PASS；与 RL semantic 一致 **99.921%**、instance 一致 **99.915%**）。
全部产物只写在 `isaac_semantic/`；**未改** P0 原数据、`isaac_sim/` 已有输出、`dense_eval_isaac/`。数据 1,021 files / 131.8 MB（`data_rl`；`data` 同量级）。

> 来源如实声明：`data_rl/mask_source = rtx_semantic_instance_annotators`（semantic mask=纯 RL；instance mask=RL + 0.473% 几何 gap-fill，见 §3）；
> `data/mask_source = prim_path_bbox_geometry_z_buffer_fallback`（**非 RL annotator**，P0 GT depth+pose+scene.usda Cube AABB 的 SDF 归属）。
> 两者都是 P0 场景/位姿的**离线 GT 派生标签**，不是人工标注、不是实拍传感器标注，不得作为在线算法输入。任何下游报告需注明所用版本与来源。

---

## 0. 总览（`data_rl/` 主版本数字）

| 项目 | 结果 |
|---|---|
| 相机/帧 | cam0（左，+Y），**100 帧**（0..99），640×480；与 P0 `cam0/000000..000099.png` **逐字节相同**（P0 原图；RL 重渲染 RGB 仅审计，差 1.1–1.5/255）；frame k ↔ P0 `timestamp_ns=50ms·k`、`camera_poses.csv`/`gt.csv` row 10k |
| 标注机制 | P0 `scene.usda` + 按 `gt.csv` 第 10k 行恢复 `/World/Rig` 位姿（无物理步进）；**463 个 UsdGeom.Cube prim** 全部通过 OpenUSD `SemanticsLabelsAPI`（`rep.functional.modify.semantics`）授权 `class`；Replicator annotators `semantic_segmentation(colorize=False)` + `instance_segmentation(colorize=False)` + `distance_to_image_plane` + `ReferenceTime` + `rgb`；6 帧预热；rt_subframes 8、aa 0、filmIso 500（同 task-32） |
| 语义类别（7） | 0 floor 地面 / 1 wall 墙 / 2 ceiling 天花板 / 3 shelf 货架 / 4 pallet 托盘 / 5 carton 纸箱 / 6 other 其他（门、吊牌、灯板、robot rig）；color/rgb 见 `labels.json` |
| 语义 raw→canonical | RL semantic 9 raw ids：0 BACKGROUND、1 UNLABELLED、2 wall、3 other、4 floor、5 pallet、6 carton、7 shelf、8 ceiling → 按 `idToLabels['class']` 重映射为 canonical 0..6；未标注=255；**canonical id 稳定**（raw id 每次 session 不同，未持久化依赖） |
| 实例 | 逻辑实例 **131** = floor 1 / wall 4 / ceiling 1 / shelf 12（左/右各 6 跨）/ pallet 5 / carton 96 / other 12（end_door 1, sign 0–2 各 1, start_banner 1, light_panel 0–5 各 1, robot_rig 1）；**可见 107**、从未可见 24；每帧可见 87–106（中位 96.5）；instance mask 1..131 稳定全局 id；**可见帧列表/像素统计/AABB/prim_paths** 见 `instance_map.json` |
| 语义覆盖 | 标注 **30,676,481 / 30,720,000 = 99.858%**；unlabeled **43,519 px = 0.142%** = P0 GT depth 无效亮带（396–470 px/帧，+inf）；**未 inpaint**；semantic=255 ⇔ instance=0 |
| 类别像素（labeled 占比） | floor **22.61%** (6,934,837) / wall **4.12%** (1,263,431) / ceiling **19.37%** (5,941,969) / shelf **20.59%** (6,315,232) / pallet **1.38%** (422,535) / carton **24.68%** (7,571,957) / other **7.26%** (2,226,520) |
| 2D 框 | **9,567** 个（`pixel_count≥16`；18 个 <16px 丢弃；95.67 框/帧）：floor 100 / wall 300 / ceiling 100 / shelf 1,021 / pallet 431 / carton 6,965 / other 650；由最终 instance mask 可见像素紧致 bbox 计算；score=1.0（GT） |
| 3D 框 | **131** 世界系 AABB（Z-up 米；yaw=0；130 个有 AABB，robot_rig 不可见→null）；由 `scene.usda` Cube 几何（AABB 解析）按逻辑实例并集；AABB 含被遮挡部分；**与 GT depth 回投影点校验：1,916,077 / 1,916,077 全部在 AABB+2cm 内 = 100%** |
| 划分 | **train 70 = 0–69，val 15 = 70–84，test 15 = 85–99**（时序、互斥、覆盖全部 100 帧；无泄漏）；**小数据/同场景连续轨迹**，非跨场景泛化；未做增强 |
| 校验 | `data_rl/validation_report.json` **9/9 PASS**（10.88 s；见 §4） |
| RL vs 几何 fallback | semantic 一致 **99.92098%**（30,676,481 有效像素中 24,241 不一致）；instance 一致 **99.91546%**（双方>0 的 30,531,203 px 中 25,812 不一致）；见 §3.3 / `results/cross_validation_rl_vs_fallback.json` |
| 失败/重试 | 23:04 OptiX/CUDA 201 + bad allocation；23:06 `open_stage` access violation；23:21 2 帧 probe 成功；23:23 全量 run warmup 前中断；**23:33:43–23:34:17 全 100 帧成功**（6 warmups + 100 帧，~0.21–0.25 s/帧；启动 42.8s）。详见 §5 |

![RL contact sheet](data_rl/contact_sheet.jpg)
> `data_rl/contact_sheet.jpg`：frame 0/25/50/75/99 × [P0 RGB | semantic 7 类 | instance 逻辑 id]。全 100 帧缩略：`data_rl/contact_sheet_all100_{rgb,semantic,instance}.jpg`。几何 fallback 版：`data/contact_sheet.jpg`。

---

## 1. 类别/实例设计与场景映射（真实 P0 场景，无外部资产）

P0 场景 = 程序化 USD 仓库直道：地面（底板+地砖+标线）、4 面墙、天花板、左右各 6 跨 4 层货架、5 个托盘（含堆叠纸箱）、96 个纸箱（含 58 个标签贴片）、卷帘门（门板/门条/警示柱/门牌）、3 个吊牌+横幅、6 块灯板、robot rig（5 个 Cube，相机挂载，不可见）。`scene.usda` 共 **463 个 Cube prim**。

| class id | 名称 | 颜色 | 包含的 prim（`classify_cube` 规则） | 逻辑实例（数量） |
|---:|---|---|---|---|
| 0 | floor 地面 | `#8C7B6B` | `/World/Structure/Floor`, `/World/FloorTiles/*` (90), `/World/FloorMarks/*` (18) | `floor` (1)（合并底板/砖/标线） |
| 1 | wall 墙 | `#5B7DB1` | `/World/Structure/Wall{Left,Right,Front,Back}` | `wall_left/right/front/back` (4) |
| 2 | ceiling 天花板 | `#B8C4D0` | `/World/Structure/Ceiling` | `ceiling` (1) |
| 3 | shelf 货架 | `#E08A2E` | `/World/Racks/{L,R}/PostFront|PostRear{0..6}`, `Beam{ib}_{iz}`, `Board{ib}_{iz}`（28+48+48=124 prims） | `shelf_{l,r}_bay{0..5}` (12)：Post 归 `min(ip,5)` 跨；Beam/Board 归各自 ib 跨 |
| 4 | pallet 托盘 | `#9C6B3C` | `/World/Pallets/P{0..4}` | `pallet_{0..4}` (5) |
| 5 | carton 纸箱 | `#F2D16B` | `/World/Racks/*/Carton{ib}_{iz}_{j}`（+ `_L` 标签贴片并入同实例）；`/World/Pallets/P{pi}_Carton{layer}_{j}` | `carton_rack_{side}_{ib}_{iz}_{j}` + `carton_pallet_{pi}_{layer}_{j}` (**96**) |
| 6 | other 其他 | `#A78BFA` | `/World/EndDoor/*`(31), `/World/Signs/Sign{0..2}(+Block/Rod)`(18), `StartBanner*`(6), `/World/Lights/Panel{0..5}`(6), `/World/Rig/*`(5) | `end_door`(1, subclass door), `sign_{0,1,2}`(3, sign), `start_banner`(1, sign_banner), `light_panel_{0..5}`(6, light_fixture), `robot_rig`(1, robot) = 12 |

- 子类（`instance_map.json` / boxes 的 `subclass`）：`floor, wall, ceiling, rack_bay, pallet, carton, door, sign, sign_banner, light_fixture, robot`；`labels.json` 另给可选 `coarse_merge_options.coarse4`（0=structure[floor+wall+ceiling+shelf], 1=pallet, 2=carton, 3=other），**默认不合并**。
- 注意：`floor/wall/ceiling/shelf` 是大面积 “stuff” 类，**检测/实例训练建议只保留 object 类（shelf/pallet/carton/other 中 door/sign 可并/可去）或按 `pixel_count≥64` 过滤**；`boxes2d` 全量 9,567 框供你自行过滤。
- 类别不均衡：pallet 1.38%、wall 4.12%、other 7.26% 小；carton/floor/shelf/ceiling 四大类占 ~87%。训练建议 weighted CE/Dice、或先合并 floor/ceiling/wall；**不要直接用 accuracy**，报 mIoU/per-class IoU。
- 12 个 shelf 实例：bay0 跨 x≈0.8–2.4 m … bay5≈8.8–10.4 m；相机从 x≈0.22 前移到 ~1.5 m，故近端 bay 大、远端小（instance pixel 长尾）；可见实例 87–106/帧（远端/背后 24 个从未可见）。
- carton 标签贴片（58 个）类=carton 且实例并入母 carton（instance mask 里不会出现独立 label 实例）；shelf 的 post/beam/board 合并到 bay，因此 instance mask 的 shelf 区域是整跨结构（含空隙处被其它类占据的像素，不会误填）；验证：semantic↔instance 0 不一致。

## 2. RL annotator 主版本（`data_rl/`）方法

1. **场景/位姿**：`open_stage(scene.usda)`；`/World/Rig` 用 P0 `gt.csv` row 10k（field `tx,ty,tz,qw,qx,qy,qz`）逐帧设置 translate/orient；不播放 timeline、不 step 物理；cam0 `RtxCamera`（焦距 18mm/24×18 → fx=fy=480, cx=320, cy=240，640×480）。6 帧预热对齐自动曝光历史。
2. **语义授权**：遍历 `stage.Traverse()` 中所有 `UsdGeom.Cube`（463），`classify_cube(path)` → (class_id, class_name, logical_uid, subclass, role)；`rep.functional.modify.semantics(prim, {"class": class_name}, mode="replace")`（= `UsdSemantics.LabelsAPI`）。未匹配 prim=0；`prim_semantics.json` 记录每个 prim 的 class/uid/subclass/prim AABB/role。
3. **渲染/采集**：`rep.create.render_product("/World/Rig/cam0", (640,480))`；attach `rgb`, `semantic_segmentation(colorize=False)`, `instance_segmentation(colorize=False)`, `distance_to_image_plane`, `ReferenceTime`；`rep.orchestrator.step(rt_subframes=8, delta_time=0.0, pause_timeline=True, wait_for_render=True)`。
4. **重映射**：`semantic data` uint32 → 按 `info.idToLabels` 的 `class` 名 → canonical 0..6；BACKGROUND/UNLABELLED → 255。`instance data` uint32 → `idToLabels`（raw id→prim path）→ `prim_to_gid` → 逻辑 global id 1..131；background/unmapped → 0。**每次 session raw id 会变；本数据集使用由 prim path 决定的稳定逻辑 id**，`raw/prim_semantics.json` 可完整重建映射。
5. **输出/审计**：`raw/frames/{k}.json` 保存 raw→canonical 统计、`depth_audit`、`rgb_audit`、`usd_cam_pos` vs P0 pose error、semantic/instance 计数与 bbox、SHA；`raw/render_manifest.json` 保存版本/参数/summary。随后 `finalize_rl.py` 填 instance gap（§3）、`build_dataset.py` 生成 labels/split/boxes/YOLO/COCO/vis/stats、`validate_semantics.py` 校验。

**实测审计（100 帧）**：`distance_to_image_plane` 与 task-32 P0 GT depth 差 mean/median/max ≤ 0.00001 m；USD cam0 位置 vs P0 `camera_poses.csv` ≤0.001 mm；重渲染 RGB vs P0 RGB 平均绝对差 1.1–1.5/255（自动曝光历史微差）；`unlabeled`=P0 depth 无效带 396–470 px/帧；annotator 本身不产生额外未标注。

## 3. RL instance gap 与几何 fallback 交叉验证

### 3.1 RL instance pass 的缺口（必须如实记录）
- `instance_segmentation` 的 `idToLabels` 共 **348** 个 raw id = BACKGROUND(0)、UNLABELLED(1) + **346 个 prim id**（463 Cube 中 117 个 prim 未出现在 instance 映射中；raw id 本身无 unknown，除 0/1）。
- 在 **76/100 帧（frame 24–99）**，一些 prim 的像素在 instance pass 返回 BACKGROUND/UNLABELLED，但 semantic pass 仍给出正确类别；总计 **145,278 px = 0.473%**：shelf **116,277**（80.0%）、other **27,002**（18.6%，主要 light panel 等）、carton **1,511**、floor **488**；逐帧 0→2,859 增长（frame 0–23 为 0；frame 24 首次 52）。
- 对每个缺口像素，几何 fallback 的类别与 RL semantic 类别 **100% 一致**（145,278/145,278）→ gap 可无损用几何 fallback 的 instance id 填充。
- **填充**：`inst_final = RL_inst; where RL_inst==0 & RL_sem!=255: inst_final = fallback_inst`；填充后 semantic↔instance 类别不一致 **0 px**（全 30,676,481 有效像素），且 `instance=0 ⇔ semantic=255`。
- 最终 `data_rl` instance mask = RL（99.527% 像素）+ 几何填充（0.473%）。`data_rl/raw/rl_merge_report.json` 逐帧 gap 数；`data_rl/raw/frames/*.json.instance_gap_filled_px`；若需“纯 RL 实例”，把 gap 像素设 0 即可（不建议）。
- 该缺口是 **RTX instance-id pass 覆盖**问题，不是我们的映射 bug（`idToLabels` 全映射；除 0/1 无 unknown；同帧 semantic 正确）。未定位到更深层 RTX 内部根因（时间盒）。

### 3.2 几何 fallback（`data/`；独立第二机制）
- 解析 `scene.usda` 463 Cube 的 `xformOp:translate/scale`（全部轴对齐单位 Cube；仅 `/World/Rig` 为动态父级 → 相机挂载、全在相机后方，排除；其余祖先无变换）；AABB=translate±scale/2。
- 每帧用 P0 `camera_poses.csv`（cam0 Rwc/twc）+ P0 `depth_gt/cam0`（z-depth）+ `K` 把有效像素反投影到 world：`P = t + z·R·[(u−cx)/fx,(v−cy)/fy,1]`。
- 对每个 prim：投影 AABB 得图像矩形（跨相机平面的大盒→全图），矩形内计算 `sdf = max(mn−P, P−mx)`（正=外，负=内；|sdf|=到盒表面距离）；取 `|sdf|` 最小 prim（并列时体积小者优先）→ prim→逻辑实例；**有效深度像素 100% 有归属**；无效深度像素→255/0。
- 实测：|surface| 中位 **3.11 mm**、p90 **6.27 mm**、p99 **9.83 mm**、≤1cm **99.11%**、≤2cm **100%**、>3cm **0.00%**（全 30.68M 有效像素；`raw/render_manifest.json.summary.sdf_stats`）。这既是 fallback 质量，也证明 P0 GT depth/pose/geometry 一致。
- `data/` 9/9 PASS（18.97 s）；与 RL 的差异见 §3.3（~0.08–0.09% 像素，主要在 1–2px 边界/小 label 贴片/抗锯齿边）。

### 3.3 RL vs fallback 交叉验证（`results/cross_validation_rl_vs_fallback.json`）
| 指标 | 数值 |
|---|---:|
| semantic 有效像素（双方） | 30,676,481 |
| semantic 一致像素 / 一致率 | 30,652,240 / **99.92098%** |
| semantic 不一致（24,241 px；0.079%） | 主要在 class 边界（shelf↔carton、floor↔pallet、wall↔other 等 1–2px 带）与 label 贴片；`data` vs `data_rl` 各类总像素差：floor +9,042、wall −517、ceiling −310、shelf +3,086、pallet −2,971、carton −8,386、other +56（RL−fallback） |
| instance 双方>0 像素 | 30,531,203 |
| instance 一致像素 / 一致率 | 30,505,391 / **99.91546%** |
| instance 不一致 | 25,812 px（0.085%） |
| RL instance gap（0.473%） | 145,278 px，填后类一致 100%、mismatch 0 |
> 两种机制完全独立：RL 是 RTX ID 光栅化；fallback 是 P0 depth 反投影 + AABB SDF。99.92% 互证 + fallback 对 RL semantic 的 100% gap 类一致，支持标签正确性；剩余差异为边界/亚像素级，非语义混淆。

## 4. 校验（`data_rl/validation_report.json`，9/9 PASS；`data/` 同）
| 检查 | 结果 |
|---|---|
| inventory | 100 images + 100 semantic png/npy + 100 instance png/npy；boxes2d 100 帧；boxes3d/instance_map 131 |
| mask_values_and_coverage | semantic uint8∈0..6∪{255}; instance uint16∈0..131；标注 30,676,481/30,720,000=99.858%；7 类均存在；类像素见 §0 |
| semantic_instance_consistent | 类别不一致 **0 px**；valid/invalid 对应错 **0 px** |
| boxes2d_match_masks | **9,567/9,567**：box 集合、xyxy、class、pixel_count、split 全一致；0 error |
| boxes3d_contain_masked_gt_depth_points | 1,916,077 点（stride-4 mask 像素 + P0 depth + pose + K 反投影）全部在实例 AABB+2cm 内 = **100%**；outside 0；最大超界 0 |
| split_disjoint_and_complete | train 70 / val 15 / test 15；重叠 0；覆盖 0–99 |
| boundary_alignment_with_depth_and_rgb | 实例边界处 GT depth 跳变>2cm：精确 51.97%、膨胀 1px 70.54%；semantic 边界处 RGB Sobel 梯度 140.01 vs 全图 36.41 = **3.85×**（RGB 未用于 mask 构建，独立佐证对齐）；20 帧抽样 |
| images_match_p0_or_near | images/cam0 与 P0 cam0 **逐字节相同**（mean/max diff 0） |
| labels_instance_stats_consistent | labels 7 类/ignore id/instance 131/visible 107；stats unlabeled 43,519 = 实际 43,519 |
> 说明：`boundary_alignment` 的 depth 一部分是几何必然（fallback/RL 都基于同一几何/depth），RGB 梯度比是独立图像证据；3D 包含性使用同一 GT depth 反投影，验证的是 saved masks↔3D AABB↔P0 depth/poses/K 的一致性（非独立标注精度）。

## 5. 过程/失败记录（如实）
1. **23:04** 第 1 次 RL probe：Isaac 启动层 `OptiX [DEVICECTX] Error creating RTX context` / CUDA 201 / `bad allocation`，未到脚本逻辑（日志被 23:06 重试覆盖；见 lead/消息记录）。
2. **23:06** 第 2 次 probe：`SimulationApp up 14.4s` 后 `open_stage` 内 `Windows fatal exception: access violation`（`logs/probe_semantics.log` 91 KB，Python faulthandler 栈指向 `stage.py open_stage`）。
3. **23:15–23:18** 按 semantic-dev 同意的 fallback 先落盘：`build_masks_geometry.py` → `data/` 100 帧（159.45 s）→ `build_dataset.py`（55.6 s）→ 9/9 PASS（18.97 s）；**23:19/23:20 已通知 semantic-dev 可开训**（已如实告知 fallback 来源；semantic-dev 据此已启动训练管线）。
4. **23:20–23:21** 第 3 次 probe（`logs/rl_probe_semantics.log`）：**成功**（启动 30.0s；463 prim 语义授权 0 unmatched；131 逻辑实例与 fallback 完全一致；semantic 9 raw ids；instance 348 raw ids；2 帧输出 `data_rl_probe/`；semantic/instance 与 fallback 一致 99.91%/99.90%；depth 0.000m；RGB 1.4/255）。
5. **23:23** 第 1 次全量 RL（`--out data_rl`）：warmup 前无输出（作业被中断/无帧落盘）；23:33 重试 → **23:33:43 起 100 帧全部成功（~34 s 渲染，启动 42.8 s）**，`logs/render_semantics_rl.log`；`data_rl/` 产生 100 帧。23:33 全量 run 期间曾出现 `pwsh` Job runner 短暂错误与 lead 消息打断；不影响完成的 `data_rl`。
6. 修复：`sem_counts` 的 255 计数索引 bug（原按 index 7 统计 unlabeled，改为 256-bin 直方图 index 255）；`render_semantics.py` 补 `mask_source/annotation_note`；`finalize_rl.py` counts 掩码索引 bug；`build_dataset.py` 改为**从最终 mask 重算** counts/bboxes（authoritative），并补 manifest gap 字段、robot_rig AABB=null；`validate_semantics.py` 通过。
7. 未做（时间盒）：训练增强/新轨迹/光照随机（300–600 帧）；cam1 标注；instance 3D 姿态；RL instance pass 缺口根因定位；`data_rl_probe` 等临时目录（交付前清理）；增强 split 按序列（当前仅 70/15/15 帧切分，已明确小数据）。

## 6. 交付文件与复现
```
isaac_semantic/
├─ REPORT.md / README.md
├─ data_rl/   ★ 主版本（RL annotator；1,021 files / 131.8 MB；validation_report.json 9/9 PASS）
├─ data/      fallback 版本（geometry z-buffer；9/9 PASS；同结构）
├─ results/cross_validation_rl_vs_fallback.json
├─ scripts/
│  ├─ render_semantics.py       RL: 场景/语义授权/annotators/100帧采集（含 gap 审计、depth/RGB/pose 审计）
│  ├─ finalize_rl.py            RL instance gap→几何 fallback 填充 + 交叉验证
│  ├─ build_masks_geometry.py   fallback: scene.usda Cube AABB 解析 + P0 depth/pose 反投影 SDF z-buffer
│  ├─ build_dataset.py          labels/split/instance_map/boxes2d/boxes3d/COCO/YOLO/stats/vis/contact sheets/SHA
│  └─ validate_semantics.py     9 项独立校验（inventory/coverage/consistency/boxes/3D/split/align/images）
├─ logs/                        probe_semantics.log（23:06 crash）、rl_probe_semantics.log（23:20 2帧成功）、
│                               render_semantics_rl.log（23:33 全量成功）、finalize_rl.log、build_dataset_rl.log、
│                               validate_semantics_rl.log、build_masks_geometry.log、build_dataset.log、validate_semantics.log
└─ (临时：data_geom_probe/、data_rl_probe/、data_probe/ 为调试输出，已删除)
```
复现命令（`isaac_semantic/`）：见 `README.md §4`（RL 全量 → finalize_rl → build_dataset --data data_rl → validate_semantics --data data_rl；fallback 独立生成）。

## 7. 给 semantic-dev 的消费要点（已消息同步）
- 主用 **`data_rl/`**；`images/cam0` = P0 原 RGB；`masks/semantic/cam0` + `masks/instance/cam0`；`ignore_index=255`；`split.json` = train/val/test 帧；`boxes2d.json`（9,567 框）/`boxes3d.json`（131 AABB）/`labels_yolo_det`/`labels_yolo_seg`/`coco_detection.json` 可选用。
- 建议训练：语义 UNet/轻量 DeepLab 7 类（weighted CE/Dice；report mIoU/per-class IoU）；检测/实例先过滤 `pixel_count≥64` 或仅 object 类；小数据 + 同一轨迹 → val/test 不能当跨场景泛化，结论须限定 “Isaac P0 warehouse, 100 frames, small-data”。
- 必须如实标注：`label_source`（RTX RL annotator，instance 0.473% 几何 gap-fill；`data/` 为几何 fallback 交叉验证 99.92%）；不可写成人工/实拍标注；不要把 GT 用作在线算法输入。
- 若把 `data/`（fallback）用于训练，说明与 `data_rl` 一致 99.92%，并注明 fallback 来源；建议主结果用 `data_rl`，附 `data/` 交叉验证/消融。

## 7.1 下游验证（task-39 / semantic-dev；仅记录，非本任务产出）
- 主模型用 **`data_rl/`**（未混目录）：UNetSmall 1.2M from scratch，320×240，train70/val15/test15，28 epochs（CPU 283s）；held-out test 15 帧完整 640×480：**mIoU 0.9385 / acc 0.9788**（floor .9861 / wall .8468 / ceiling .9834 / shelf .9458 / pallet .8966 / carton .9498 / other .9608）；零样本 COCO 0.0121、OIV7 0.0869；ONNX 4.83MB；OpenCV 4.10 C++ **0.9358**（1T 36.1ms / 2T 20.2ms，RSS ~108MB）。
- 对照：`data/`（几何 fallback）训练版在 fallback GT 0.9414、在 RL GT 0.9382；语义-dev 独立实现的几何 z-buffer fallback 与 `data_rl` 一致 **99.9861%**、与 `data/` 一致 99.9085%（`warehouse_semantic/results/independent_fallback_crosscheck.json`）→ 与我们的 99.921% RL/fb 一致量级，且其独立实现支持 `data_rl` 标签；训练差 <0.1 mIoU 说明标签版本鲁棒。结论仍限定：单场景 100 帧、同轨迹时序 split、偏乐观、无真实仓库泛化；非人工/实拍标注。
- 详见 `../warehouse_semantic/README.md`、`REPORT.md`、`benchmark.json`。`data_rl/` 未被修改。

## 8. 限制（诚实声明）
1. **非人工/非实拍**：RTX annotator on procedural USD warehouse；GT 派生离线标签；不是传感器真值；场景外观/几何/光照与真实仓库有域差；不得外推为真实场景精度。
2. **RL instance gap**：76/100 帧共 0.473% 像素由几何 fallback 填充（类一致 100%，填后 mismatch 0）；`raw/rl_merge_report.json` 可还原 gap；根因在 RTX instance pass 覆盖，未深挖。
3. **小数据/单场景**：100 帧 cam0、5 s、1.26 m 直道+微摆；train/val/test 按时间切分同轨迹；**无增强/多场景/cam1**；不能证明跨仓库/跨相机泛化；test 只测“同场景后段”。
4. **标签粒度**：floor 合并底板/砖/标线；shelf 按侧×跨合并；carton 含标签贴片；other 含门/吊牌/灯板/rig；3D AABB 为世界轴对齐（场景盒均轴对齐），含遮挡部分；2D 框为可见 mask 紧致 bbox（非 3D 投影全框）；无旋转框/实例 3D 姿态；语义边界为 ID pass 硬边（无 soft/抗锯齿）。
5. **标注器行为**：raw semantic/instance id 每次 session 变；本数据已重映射为 canonical 0..6 / 1..131；重跑脚本可能得到不同 raw id 但 canonical 一致（若场景/代码相同）；`data_rl/raw/frames/*.json.rgb_sha256` 对应重渲染 RGB（非最终 P0 拷贝）；`SHA256SUMS.txt` 才是最终文件哈希；`data_rl` 无 `sdf_stats`（semantic_meta 的 sdf 列空）；`data/` 有。
6. **未做**：增强、cam1、多场景、检测训练/评估（属 task-39）、RL 缺口根因、时间/内存优化；`pixel_count` 阈值 16 为约定，可按需重算。

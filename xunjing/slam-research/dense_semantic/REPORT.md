# Stage C 稠密语义标注 — 实测报告（task-33）

- 任务：为 v4/v5 稠密 mesh 生成**真正逐顶点**语义标签/颜色，剔除动态人物区域；用真实 hybrid 检测 + 真实顶点投影 + 深度一致投票；结构启发式增加覆盖；输出 `.xlabels`/语义色 mesh/静态去人 mesh/多视角图/统计；诚实报覆盖与限制；给 android-build 集成格式（可选语义着色）。
- 目录：`xunjing/slam-research/dense_semantic/`（只写此目录；读 `dense_recon`、`semantic_mvp_v3/android_ready`、Android assets；**未改其他目录/未改 Android**）。日期：2026-12-28。机器可读：`benchmark.json`。Android 格式：`INTEGRATION.md`。
- 一句话结论：**真实检测+多视图投票在 EuRoC 灰度场景只得到 Person 类（2,531 顶点 = 6.02%，53 帧）；OIV7 新室内类 0 检出；几何结构启发式补 floor 5.63% / wall 28.55% / ceiling 23.19%（合计 57.37%），未标注 36.61%。** Person 顶点=动态：剔除 2,531 V / 5,070 T → 静态 mesh 39,476 V / 65,665 T（无修补，边界净不变、分量 1,012→991）。**没有语义 GT，不宣称精度/召回/分割质量；物体级仍只有 Person。**

---

## 1. 输入（真实 v4 资产，只读）

| 输入 | 值/路径 |
|---|---|
| 稠密 mesh | `dense_recon/out/dense.xmesh` — **42,025 V / 70,735 T**，XMSH v1（VO relative_unit）；SHA `aa3099cb…63e5`（= dense_meta，未改） |
| metadata | `dense_recon/out/dense_meta.json` — frame_ids 57 个（**7..119 step 2**；57 关键帧），K pinhole `fx=458.654, fy=457.296, cx=367.215, cy=248.375`，752×480；bounds min [-14.97,-17.95,6.76] max [29.20,11.76,38.15]；voxel 0.2777、trunc 4 vox；"images+depth already undistorted to pinhole" |
| 关键帧图像 | `dense_recon/work/images/frame_007..119(step2).png`（**undistorted 752×480**，dense_recon `prepare_inputs.py` 用原 D 去畸变；检测也在这批图上做 → 投影不需再加 D） |
| 深度（一致性校验） | `dense_recon/work/depth/frame_XXX.bin` — float32 [480,752]，VO units，0=invalid；**与 TSDF 使用的是同一份** |
| 位姿 | v3.1 `android/artifacts/v3.1.0-hybrid-detector/device-run/mono_maps/map_20261228_102517/map.json` trajectory 57 个 pose（Rwc/twc camera→world；VO relative_unit） |
| 检测器 | `semantic_mvp_v3/build/yolo_cli`（v2.0.0，OpenCV 4.10） + `../semantic_mvp/models/yolov8n-320.onnx`、`semantic_mvp_v3/models/yolov8n-oiv7-320.onnx` |
| 颜色/标签表 | `semantic_mvp_v3/class_colors.json`（OIV7 canonical + 固定色 + `coco80_fallback.classes[].oiv7_class_id`）；OIV7 601 实际只用到 Person(381) |

> 所有输入**没有语义 GT**；`dense_recon` 的 mesh 本身是单目深度+稀疏 VO 尺度对齐的 TSDF/MC 重建（无米制/无 GT 深度）；语义标注继承其几何误差。

## 2. 真实 hybrid 检测（57 帧，全部真实推理；未编造）

命令：`yolo_cli predict --model ... --size 320 --images <57 work/images> --conf ... --iou 0.45 --max-det ... --filter ... --out ...`
- **COCO-320**：conf 0.35、iou .45、max_det 50、filter all → `work/detections/coco320.json`：**59 框**（57 帧）：**person 53**（53 帧，score 0.379–0.746，median 0.591）、**bench 5**（0.413–0.648）、**boat 1**（0.383）。推理 57 帧共 **1,485 ms**（26.1 ms/帧，1T；`results/detect_coco320.log`）。
- **OIV7-320**：conf 0.25、iou .45、max_det 30、**filter new（new_indoor 29 类）** → `oiv7320_new.json`：**0 框**；57 帧共 **1,759 ms**（30.9 ms/帧，1T）。→ hybrid 中 OIV7 本域无贡献（如实）。
- 敏感性（未用于主标签，只报告）：
  - `coco320_c025.json`（conf .25）：person 59（54 帧）、bench 7、sheep 1、boat 1；
  - `oiv7320_new_c020.json`、`oiv7320_new_c015.json`：均 **0 框**（降到 .20/.15 仍无 OIV7 新类）。
  - 结论：EuRoC 灰度仓库域，zero-shot COCO 只稳定识别人；OIV7 601 新类（Cabinet/Shelf/Box/Desk/Window…）在该域失效。**不为了“多类”而编造/硬套标签。**
- **mesh 标签清洗策略（对所有类统一，不按类挑）**：拒绝 `area_frac>0.30`（>30% 画面）或 `touches_borders≥3` 的框（整图/低质量框）。
  - 被拒：bench×5（框如 [1.3,84.5,680.9,468.9] → 72% 画面，触 3 边；[0.7,89.9,646.2,467.8] 64%…）、boat×1（[0,291.1,742.7,474.8] → 38%，触 3 边）→ 全部为整图误检；raw 保留在 `hybrid_detections.json` 并标 `reject_reason`。
  - 保留：**Person 53 框**（每帧 0–1 个；面积 ~2–8%）；没有按类别白名单删除任何小框。
- 合并结果：`work/detections/hybrid_detections.json`（每帧 raw+accepted；raw/accepted/rejected counts；policy；providers）。

## 3. 顶点投影 + 多视图投票（方法）

- 每帧 fr∈57：`p_cam = Rwcᵀ(v − twc)`（v=42,025 顶点，float64）；`z>0.05`；`u=fx·x/z+cx, v=fy·y/z+cy`（**pinhole，无 D**，因为图像已去畸变；`dense_recon` 的 K 与 mesh 同一坐标系）；图像内 `0≤u<751, 0≤v<479`。
- 深度一致性：双线性采样 `work/depth/frame_XXX.bin`（0=invalid）；`rel=|z−d|/d`，要求 `d>0 & rel≤0.25`；用于剔除被 Person 框覆盖但位于背景/遮挡后的顶点（也减少 TSDF 鬼影影响）。
- 框内测试：每边内缩 **2%**（减少人物轮廓边界噪声）；`u,v` 在框内。
- 对每个 canonical 类（COCO person→`oiv7_class_id 381`→canonical 381；OIV7→canonical）：票数 +1、权重 +score（`class_votes[cid]`, `class_wsum[cid]`）；同时记录无深度过滤的票（敏感性）。
- 决策：取 `votes≥2` 的类中权重最大者；要求 `top_weight/total_weight ≥ 0.5`；`confidence = vote_share·(1−e^(−votes/2))`；`vote_share` 单独保存。本次实际只有 Person 类（其他类无检测）→ vote_share=1.0。
- 结果：
  - 无深度过滤：≥1 票 **2,737**、≥2 票 **2,642** 顶点；加深度一致性：≥1 票 **2,682**、≥2 票 **2,531**、≥3 票 2,420；**单票未采用 151**；深度过滤使 ≥2 票减少 111 顶点（4.2%）。
  - **Person 标签：2,531 顶点 = 6.02%**；平均 **18.85** 帧票（median 19，max 45）；mean confidence 0.963；mean vote_share 1.0。
  - 每帧 box_hits 合计（any → depth-ok）：见 metrics `voting.per_frame_*`；逐帧 `per_frame_stats` 在 metrics（bbox/depth 命中数）。
- 结果直观检查：`out/preview/keyframes_projection.jpg` 4 个真实帧（7/47/83/119）：accepted Person 框（实线橙）+ 所有 Person 顶点投影（绿点）均落在人物框/人物轮廓内，验证投影/位姿/K 正确；被拒整图框（虚线红）也展示。`out/preview/semantic_views.png` 显示 Person 橙色簇集中在人所在竖直区。
- **不做/没有**：无逐像素/逐三角分割网络；无 tracking；同一人物假设；无多类（除 Person）；无 GT 语义 → 无 precision/recall/IoU。

## 4. 结构标签（只对无检测标签顶点；粗几何启发式）

- 相机 up：`up_i = −Rwc_i[:,1]`（相机 y 向下）；57 帧均值 up≈(−0.02,−1.00,0.04)。无重力对齐/米制，仅用相机朝向估计。
- 相对量：`near = argmin_i ||v − twc_i||`；`hrel = (v − twc_near)·up_near`；`ndrel = n·up_near`。
- 规则（v1，固定阈值；非学习）：
  - **floor**: `hrel ≤ −4.5 且 ndrel > −0.15` → **2,365**（5.63%）
  - **ceiling_overhead**: `hrel ≥ 9.5 且 ndrel < 0.35` → **9,746**（23.19%）
  - **wall_vertical**: `|ndrel| < 0.35 且 −4.5 < hrel < 9.5` → **11,997**（28.55%）
  - **unlabeled**: 其余 → **15,386**（36.61%）
  - 合计结构标签 **24,108 = 57.37%**；有标签总计 **26,639 = 63.39%**。
- 阈值敏感性（不含 Person 覆盖，纯规则统计）：`floor_h −4.5/ceil_h 9.5/wall 0.35` → floor 2365 / ceil 9564→（含规则重叠前）/wall 13620 / rest 16476；`−4.0/10.0/0.35`：2735 / 8542 / 14106 / 16642；`−5.0/10.0`：2034/8542/14684/16765。覆盖~60–65% 对阈值不敏感；标签含义仍为粗分区。
- 语义解释限制：**floor** 是最近相机下方最低带（因 VO 相机高度/漂移，仅近景底部带，非整场景地面）；**wall_vertical** 包括货架、立柱、管道等竖直结构；**ceiling_overhead** 包括顶部管道/梁/顶棚；**unlabeled** 多为朝上表面（托盘/平台/货物）与边界碎片。**不是“地面/墙/顶棚”的真值分割**。
- 可视化：`out/preview/original_vs_semantic.png`（原灰度 / overlay / 全语义三栏：可看到蓝墙柱、紫上部、沙色底部、橙人）；`semantic_views.png` 四视角；`semantic_histogram.png`。

## 5. 动态 Person 剔除

- 定义：`dynamic = label==381 (Person)`（检测器≥2 深度一致票）。
- 删除：所有含至少一个 dynamic 顶点的三角形（5070 个）；静态顶点集合=非 dynamic 且被保留三角形引用（kept **39,476**；unused static vertices dropped 18）；compact 重编号；无 inpaint/无补洞。
- 结果：Person **2,531 V (6.02%)**；动态三角 **5,070 (7.17%)**（其中 **4,352 全动态**，718 混合边界三角）；静态 **39,476 V (93.98%) / 65,665 T (92.83%)**。
- 拓扑对比：
  | | before | after |
  |---|---:|---:|
  | vertices | 42,025 | 39,476 |
  | triangles | 70,735 | 65,665 |
  | boundary edges | 11,563 | **11,563** |
  | nonmanifold edges | 40 | 32 |
  | manifold interior edges | 100,241 | 92,652 |
  | triangle components | 1,012 | 991 |
  | largest component | 23,519 V (55.96%) | 21,194 V (53.69%) |
- **如何读“边界净不变”**：原始 mesh 高度碎片化（1012 分量、11563 边界边）。Person 区域一部分是独立小碎片/鬼影，整块删除后其边界边一起消失；同时从主体上切掉人所在的连通片会新增边界；两者在此数据上近似抵消。**这不等于“无孔洞”**：人区在主体上留下切口、且原 mesh 本就有大量洞/碎片；我们不做修补。`out/preview/dynamic_removed_views.png` 可直接看到人区缺块。
- 敏感性：≥1 次 Person 票（无深度过滤）的顶点 2,737；深度一致 ≥1 票 2,682（弱票 151 未计入 primary removal）；若采用更低阈值可多删 ~150–200 V，但可能多切背景；primary 保守用 ≥2 票。
- 产物：`dense_dynamic_removed.xmesh/.ply/_points.ply`（静态）、`dense_dynamic_only.ply`（仅 Person 顶点，检查用）、`dense_dynamic_removed_labels.json`（kept 原序映射/标签）。

## 6. 与现有稀疏语义对比 / 覆盖的真实程度

| | v3.1 稀疏语义 | task-33 稠密语义（本资产） |
|---|---|---|
| 对象 | 1 个 Person 对象 | 1 类 Person（检测器），**2,531 个顶点** |
| 语义点 | 6 个（3D 关联点） | 2,531 稠密顶点 + 24,108 结构启发式顶点 |
| 动态剔除 | 无（对象级） | 删除 2,531 V / 5,070 T；静态 39,476 V / 65,665 T |
| 物体类覆盖 | Person 1 类 | **仍只有 Person 1 类（6.02% 顶点）**；结构 floor/wall/ceiling（57.37%）；unlabeled 36.61% |
| 精度 | 无 GT | **无 GT**；仅投影/投票启发式 + 粗结构规则 |

**必须如实向用户说**：稠密语义的“增益”是**逐顶点标签、真实覆盖范围量化、动态区域剔除、结构粗分区**，**不是**多类物体识别；EuRoC 灰度域 zero-shot 只能稳检 Person。不能把 60%+“有标签”说成 “60% 物体语义准确”；其中 57.37 个百分点是几何启发式粗标签。要真实多类需：换彩色/域内数据、使用分割模型（SAM/Mask2Former/室内分割）、或微调检测/分割；当前仅 Person 类可信。

## 7. 验证 / 可复现性

`out/metrics.json` → `verification`（由 `scripts/assemble_outputs.py` 计算）：
- `dense_semantic.xmesh` / `overlay.xmesh`：V=42,025、T=70,735；positions/normals/indices/bounds 与原 `dense.xmesh` **逐字节一致**；仅 colors 改变（semantic 5 唯一色 / overlay 259 唯一色）；文件各 1,647,360 B。
- `dense_semantic.xlabels`：magic XLB1、V=42,025、168,132 B；二进制 labels/dynamic 与 JSON **完全一致**；dynamic sum 2,531；`conf>0` 26,639；唯一标签 counts {381:2531, 65001:2365, 65002:11997, 65003:9746, 65535:15386}（与直方图一致）。
- `dense_dynamic_removed.xmesh`：39,476 V / 65,665 T、1,538,088 B；matches metrics。
- 原 `dense_recon/out/dense.xmesh` SHA 仍 `aa3099cb…`（未被修改）。
- 原始检测 JSON（coco320/oiv7320_new/c025/c020/c015）与日志在 `work/detections/`、`results/`。
- 复现：`python scripts/run_dense_semantic.py`（~1.8s，输入全部已落盘）→ `render_previews.py`（~3.5s）→ `assemble_outputs.py`。检测命令见 README §7；`yolo_cli` 在 `semantic_mvp_v3/build`（未改）。
- **未做**：Android 端加载/GLES 实测（android-build）；独立语义人工标注/GT；3D 语义 IoU；跨序列验证；任何语义精度数字。

## 8. 性能（host WSL2 2vCPU，非手机）

- 检测：COCO 57 帧 1,485ms（26.1ms/帧）+ OIV7 57 帧 1,759ms（30.9ms/帧）；模型加载 ~?（yolo_cli 日志 load 未在每帧和里；不单列）。检测全流程含 load 约 4–5s（未精确计时，推断）。
- 标注主流程实测（`metrics.timing_ms`，总 1.48–1.77s 两次运行）：detection clean 6.6ms；projection+voting **312ms**（57×42k 顶点）；structure 60ms；dynamic removal **731ms**（Python union-find + edge stats）；outputs write 335ms；其余 Python 开销。→ host 端完全可重复；**不是手机性能**（手机端只看预计算资产/可选 xlabels 解析）。
- `.xlabels` 168KB（解析 trivial）；overlay/semantic xmesh 1.65MB（与原始相同）；`dense_semantic_labels.json` 2.05MB（可选）；`dense_dynamic_removed.xmesh` 1.54MB。
- 注：`render_previews.py` 的 PIL 软光栅 4 视角+对照+去人图共 3.3–3.8s（仅离线预览，不影响 App）。

## 9. Android 集成（摘要；详见 INTEGRATION.md）

1. **零改渲染快速预览**：`android_ready/dense_semantic_overlay.xmesh` 与原 `dense.xmesh` 同 V/T/顶点序/positions/normals/indices/bounds，仅颜色：有标签=语义色、未标注=原灰度 → 替换 demo 的 `dense.xmesh`（或加 `xmesh_file` 指向）即可由现有 `DenseGLView` 逐顶点色 Lambert 直接显示。原 `dense.xmesh` 保留。
2. **可选“语义着色”开关**：保留两套颜色（原灰度 / semantic 或 overlay），`DenseMapStore.Geometry` 增加第二颜色数组、`DenseGLView.rebuild()` 按模式选色、`Dense3DViewActivity` 加按钮；`.xlabels`（XLB1）供按类高亮/动态过滤；图例 5 项（见 INTEGRATION §3）。
3. **去人静态**：`dense_dynamic_removed.xmesh` 作为独立 demo/“静态去人”模式；或用 `.xlabels` dynamic 字节跳过含人物顶点的三角形（结果等价 39,476V/65,665T）。
4. **文案**（必须）：仅 Person 为检测器语义（6.0%）；floor/wall/ceiling 为几何启发式（57.4%）；36.6% 未标注；无 GT、非分割；去人未修补孔洞。
5. **未改 android**：当前 v4.1 `DenseGLView`/`DenseMapStore`/`Dense3DViewActivity` 只读参考；集成与真机截图/帧率由 android-build 完成。

## 10. 限制与诚实声明（汇总）

1. **无语义 GT**；不报告也不声称 precision/recall/IoU/mIoU；结果仅“检测器 2D 框 + 投影 + 深度一致性 + 数量投票”的启发式标注；边界噪声/漏标/误标未知。
2. **EuRoC 灰度仓库域**：COCO 只稳检 Person；bench/boat 为整图误检（已透明剔除，raw 保留）；OIV7 new_indoor 在 .25/.20/.15 均 0 → **多类覆盖为 0**，不拿 `semantic_mvp_v3` 室内样例图冒充 mesh 标签。
3. **结构标签非学习分割**：阈值/相机 up 启发式；无重力对齐、VO 漂移使“高度”并非严格世界高度；wall 含机架/管道，ceiling 含顶部管道；floor 只底部带；unlabeled 36.6% 是多类上表面/托盘/边界；**不可视作真实语义真值**。
4. **动态**：只按 Person 类别；同一人假设、无跟踪/无速度/无其它动态物；TSDF 单目鬼影可能使人与背景混杂；剔除后无 inpaint，有人区缺块；边界净不变 ≠ 完整/封闭；原 mesh 1012 分量、11563 边界边、40 非流形（重建质量限制，非标注造成）。
5. **模型/域**：COCO-320 在灰度 EuRoC 上置信度 0.38–0.75、partial body 漏检可能；OIV7 新类未检出；未用 SAM/分割、未微调、未做多帧跟踪平滑。
6. **未在 Android 设备验证语义渲染**；未做真机性能/截图（android-build）；`dense.xmesh` 几何单位是 VO relative_unit 非米制。
7. 与 task-26/27：只读他们的输入；未修改 dense_recon（含 `dense.xmesh` SHA 未变）、未修改 android 资产。android-build 若采纳，需自行复制 `android_ready/` 并实测。
8. **顶点序/几何不通用（cpp-core 提醒）**：本任务所有标签/颜色只对应 v4 内置 EuRoC 57 关键帧网格 `dense_recon/out/dense.xmesh`（42,025V/70,735T，SHA `aa3099cb…`）。`dense_ondevice` 的 37KF on-device 结果（cpp-core 报 26,422V/45,503T）是**新几何/新顶点序**，**不能**直接套用 `overlay.xmesh`/`.xlabels`；如需 on-device 语义须另做投影/重映射（本次未提供）。Android 仅在内置 v4 demo 启用语义着色，其它 dense entry 应显示“无预计算语义标签”。

## 11. 产物清单（`dense_semantic/`）

```
dense_semantic/
├── README.md / REPORT.md / INTEGRATION.md / benchmark.json（= results/benchmark.json）
├── android_ready/       推荐给 Android 的文件 + preview/ + INTEGRATION.md + SHA256SUMS（~14MB）
├── out/                 dense_semantic_labels.json/.xlabels/.xmesh/.xmesh overlay/.ply/.points.ply；
│                        dense_dynamic_removed.{xmesh,ply,_points.ply}、dynamic_only.ply、dynamic_removed_labels.json；
│                        dense_semantic_labels_compact.json、metrics.json、preview/{semantic_views,original_vs_semantic,dynamic_removed_views,semantic_histogram}.png、keyframes_projection.jpg、SHA256SUMS
├── work/detections/     coco320.json、oiv7320_new.json、coco320_c025.json、oiv7320_new_c020.json、c015.json、hybrid_detections.json
├── scripts/             run_dense_semantic.py、render_previews.py、assemble_outputs.py
├── results/             detect_*.log、benchmark.json、quick_summary.json
└── benchmark.json
```

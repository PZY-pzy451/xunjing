# 寻径 Semantic MVP v3 — 室内偏向检测模型对比与固定语义配色（task-21）

针对用户反馈“COCO YOLO 误检漏检多、语义类别没有固定颜色”，本目录在 **不改旧 `semantic_mvp/`** 的前提下：
1. 调研并真实评测了 **Ultralytics YOLOv8n-oiv7（Open Images V7，601 类）** 作为更偏室内的候选模型；
2. 在**真实干净室内验证集**上，与旧 COCO-80 `yolov8n-320` **同数据对照** mAP@0.5 / mAP@0.5:0.95 / P / R / FP / FN / 逐类 AP；
3. 给出**每语义类别固定且唯一颜色**的 `class_colors.json`、中文语义分组与图例、OIV7/COCO 双语标签；
4. 实现支持 OIV7-601 与 COCO-80 的 **C++ OpenCV DNN 检测器 v2.0.0**（动态类别数、allowlist、颜色/分组、双模型实例级标签），
   并输出 **Android-ready 资产包** `android_ready/`；
5. 产出真实室内对比标注图、图例、延迟/FPS、`benchmark.json`、README/REPORT 与许可说明。

> 机器可读：**[benchmark.json](benchmark.json)**（= `results/benchmark.json`） · 详细报告：**[REPORT.md](REPORT.md)** ·
> Android 清单：**[android_ready/README_ANDROID_V3.md](android_ready/README_ANDROID_V3.md)** ·
> 旧基线：`../semantic_mvp/`（保留不动） · 模型许可：`models/THIRD_PARTY_LICENSES.md`

## 1. 最重要的结论（真实实测，非预计）

**OIV7 是“室内新增类”的好补充，但不是 COCO 的全面替代；不能单模型直接替换。最佳可用方案是混合：COCO 主检 + OIV7 只补 OIV7 独有室内类。**

| 实验（同数据对照） | 指标 | COCO-320 | OIV7-320 | OIV7-416 | COCO-416 | COCO-640 |
|---|---|---:|---:|---:|---:|---:|
| **COCO val2017 室内子集**（200 图 / 4074 框 / COCO-80 GT） | mAP@0.5 | **0.2956** | 0.1185 | 0.1791 | **0.3458** | **0.4147** |
| 同上 | mAP@0.5:0.95 | 0.1901 | 0.0732 | 0.1213 | 0.2311 | 0.2832 |
| **OIV7 val 室内子集**（240 图 / 统一室内 37 类） | mAP@0.5 | 0.3499 | 0.3936 | **0.4151** | 0.3456 | 0.3223 |
| 同上 / 两模型共同可检类（COCO 可检） | mAP@0.5 | **0.5629** | 0.4492 | 0.4640 | 0.5559 | 0.5184 |
| **混合**：COCO 主检 + OIV7 仅新类（`new_indoor` 29 类） | mAP@0.5 | — | **0.4642** | **0.4722** | — | — |
| OIV7 原生标签（OIV7 室内子集，124 类） | mAP@0.5 | — | 0.2769 | **0.3113** | — | — |

- **常见类（person/chair/couch/tv/laptop/bottle/cup/book/potted plant/bed/sink/冰箱/微波炉/烤箱…）**：COCO 明显更强。
  OIV7 常给 Man/Woman（而非 Person）、Furniture/House、Land vehicle 等重叠/上位标签，置信度也偏低（bus.jpg 上 Man 0.383@320、
  Person 很低；COCO 的 tv 0.827/couch 0.773@320）。COCO 室内子集上 OIV7 mAP50 只有 0.12–0.19 vs COCO 0.30–0.41。
- **OIV7 独特价值 = 新室内类**：柜子/书架/架子（Cabinet/Cupboard/Wardrobe/Shelf/Bookcase/Chest of drawers/Drawer/Filing cabinet）、
  Desk、Box、Door、Window、Curtain、Lamp、Pillow、Towel、Picture frame、Mirror、Stairs、Fireplace、Whiteboard、Candle、
  Bathtub/Shower 等 COCO-80 **完全没有**的类；OIV7 在 OIV7 室内子集上：cabinet_shelf AP50 0.384@416 / 0.366@320，
  desk 0.19–0.21，door 0.20–0.29，window 0.28–0.37，curtain 0.46–0.54，lamp 0.37–0.39，box 0.21，stairs 0.99（仅 2 GT）。
- **混合最优**：统一室内 37 类 mAP50：COCO-320 0.350 → 混合 0.464（+0.114）；COCO-416 0.346 → 混合 0.472。
  共同类保持 COCO 水平（0.563），同时新类 AP50 均值 0.302（320）/ 0.335（416）。代价：host 1T 再加 ~30ms（320）/ ~48ms（416），
  可让 OIV7 每 2–3 次检测跑一次。
- **单模型输入建议**：若只能用 OIV7，选 **416**（不要 320），阈值 **0.20–0.25**（0.35 对 OIV7 太严），allowlist `core`(107 类)；
  并接受常见类退化。更稳的做法是保留 COCO 为主 + 固定配色/allowlist；OIV7 作为可选“室内扩展”模式。
- **固定配色已交付**：601 个 OIV7 类颜色全部唯一、对暗底 `#0B1118` 对比度 ≥4.2:1；10 个中文语义色系；COCO-80 fallback
  与 OIV7 同义类对齐同色；Man/Woman/Boy/Girl→Person 可选 canonical 合并；图例 PNG/JSON 齐备。

## 2. 数据（真实、干净、标注来源明确；选择不依赖模型输出）

| 数据集 | 图片 | GT 框 | 类别 | 性质 / 局限 |
|---|---:|---:|---:|---|
| **OIV7 val 室内子集** `results/oiv7_subset/` | 240 | 1,317 | 统一 37 类（原生 124 类） | Open Images V7 **validation**（未参与 OIV7 训练）；按标注选：core 室内框≥2、占比≥50%、≥1 非人目标；贪心覆盖重点类（chair/couch/tv/book/bottle…）+ 高分填充；~640px 缩略图；`IsGroupOf/IsDepiction` 排除，`Confidence=1`。**非随机**、小类 GT 少（如 stairs 2、bathtub 2、toilet 5）；license/作者逐图记录在 `selection.json`。 |
| **COCO val2017 室内子集** `results/coco_indoor_subset/` | 200 | 4,074 | COCO-80 出现 46 类 | **COCO val2017**（COCO 模型未训）；按标注选：≥2 室内框、≥60% 室内、≥1 关键物体；贪心覆盖 key 类（chair 133 图、dining table 135、tv 48、laptop 28、bottle 104、cup 122、book 45、potted plant 51、bed 6、sink 45、refrigerator 41、microwave 30、oven 39…）+ 高分填充；`iscrowd` 跳过。**非随机**、室内场景偏难/更拥挤（COCO-320 只 0.296，低于 v1 的 val-mini256 0.449，别跨子集比较绝对值）。 |

- 都属“clean validation”，但两模型各自的预训练可能覆盖对方验证集的少量 Flickr 图（OIV7 val 对 COCO 训练、COCO val 对 OIV7 训练），
  **重叠未测量**；未做微调，均为官方预训练权重。OIV7 原生 AP 作为补充（原生标签有 Person/Man/Woman 等重叠）。
- 统一 taxonomy（37 类）与 OIV7→COCO-80 映射是我们**评测用构造**（`scripts/taxonomy.py`）；合并规则、映射表、选择脚本全部公开可复核。
- 评测器：`scripts/eval_v3.py`（自研 COCO 风格：101 点插值、按 score 贪心匹配、IoU 0.50:0.05:0.95、类感知；非 pycocotools）；
  P/R/TP/FP/FN 在 IoU 0.5 下、conf 0.15/0.20/0.25/0.30/0.35/0.45 报告。

## 3. 模型与许可

- **YOLOv8n-oiv7**（Ultralytics assets v8.3.0）：`yolov8n-oiv7.pt` SHA `3851dfbf…6a41` → 导出
  `yolov8n-oiv7-{320,416,640}.onnx`（14.07–14.14 MB，opset 12，`[1,605,N]`，`N=2100/3549/8400`）。
  **601 类**（官方 CSV/Ultralytics YAML 都是 601，从 Accordion 到 Zucchini；Google 文档四舍五入 600）。
  许可 **AGPL-3.0**（同 YOLOv8n）→ APK 分发需开源整包或 Ultralytics 商业授权；详见 `models/THIRD_PARTY_LICENSES.md`、`models/AGPL-3.0.txt`。
- **COCO-80 基线**：`../semantic_mvp/models/yolov8n-{320,416,640}.onnx`（不变，作主模型/对照）。
- **候选调研说明**：实际评测的公开预训练室内候选为 **YOLOv8n-oiv7**（官方 601 类，含大量室内/家具/物品）；也检索了 Sun RGB-D/NYUv2
  微调 YOLO 与 HuggingFace 室内模型（仅极少数社区分类/分割/自定义小数据集模型，无可靠通用检测 ONNX），时间盒内**未**
  获取/评测这些或 YOLOv8s-oiv7；无“SOTA/最准”宣称。后续可做：OIV7 更大模型、SUN RGB-D/NYUv2 微调、仓库数据微调。

## 4. 固定语义配色（本次另一核心交付）

单一真源：**[class_colors.json](class_colors.json)**（`scripts/build_labels_colors.py` 生成；C++ 内嵌同表 `oiv7_labels.hpp`/`coco80_colors.hpp`）。

- **601 个 OIV7 类 → 601 个唯一颜色**（脚本断言）；对暗色地图背景 `#0B1118` WCAG 对比度 **min 4.2:1 / max 16.9:1**；alpha=0xFF。
  查表规则：`color = classes[class_id].color`（hex）或 `.argb`（`0xAARRGGBB`，Android `Color` 直接用）；**2D 框、3D 语义点、
  对象中心、图例、map.json 必须全部按同一 class_id 查同一表**，不要各视图另调色。
- **10 个中文语义色系**（`groups[]` / `legend_groups`）：
  `person 人物 / 服饰`（红/橙红，58 类）、`furniture 家具 / 家居`（青/蓝，41）、`electronics 电子 / 电器`（紫/粉，48）、
  `tableware 餐具 / 容器`（绿，43）、`plant 植物 / 装饰 / 文具`（黄绿 lime，38）、`food 食品 / 饮品`（黄/琥珀，79）、
  `vehicle 交通 / 载具`（橙，37）、`animal 动物 / 自然`（青绿，109）、`structure 建筑 / 门窗 / 卫浴`（灰蓝，31）、
  `other 其他`（中性灰，117）。重点类：Person `#EF7150`、Chair `#7397F9`、Couch `#4188F7`、Table `#5EC6E7`、
  Kitchen & dining room table `#6FB8E3`、Television `#8D55ED`、Laptop `#EE89EA`、Bottle `#49F73E`、Mug `#42D676`、
  Coffee cup `#7BF483`、Book `#BEF93B`、Houseplant `#A4E718`、Bed `#41D3F7`、Sink `#B4C6D8`、Cabinetry `#4DBBF8`、
  Shelf `#5E78E7`、Box `#98EA85`、Door `#A8C5D8`、Window `#7DA1CA`。
- **allowlist（抑制 601 类乱检）**：`core` 107 类（App 默认，人物+家具+电子+餐具+植物+门窗+卫浴/厨房重点）、`extended` 192 类、
  `new_indoor` 29 类（OIV7 独有、COCO 没有的室内类；混合方案的辅助 allowlist）。`indoor_filter`：0=全部 / 1=core（默认）/ 2=extended / 3=new_indoor。
- **层级重叠与 canonical 合并**：`canonicalization.map`：Man(322)/Woman(594)/Boy(63)/Girl(216) → Person(381)；可选：3D 对象/对象中心/
  图例用 canonical 类标签+颜色（人红橙），原始 2D 框可保留原 OIV7 标签或也合并；所有类仍各自有唯一色。
- **COCO-80 fallback 固定色**：`coco80_fallback.classes`（80 项，按 COCO id），同义类与 OIV7 对齐（person↔Person、tv↔Television、
  chair↔Chair、dining table↔Kitchen & dining room table、cup↔Mug、potted plant↔Houseplant、hair drier↔Hair dryer…），
  同一物体在 COCO/OIV7 模式下颜色一致；`coco80_fallback.indoor_allowlist` 47 个 COCO 室内类（过滤车/公交/飞机/动物等）。
- **图例**：`results/legend/legend_indoor_core.png`（107 类）、`legend_indoor_extended.png`（192 类）、`legend_indoor_new_only.png`（29 类，
  暗底实拍效果见下方/文件）；JSON：`labels/legend_groups.json`、`class_colors.json → legend_groups`。

![legend_new](results/legend/legend_indoor_new_only.png)

## 5. 真实室内样例对比（非 bus/zidane）

4 张真实 OIV7 val 室内图 × 4 面板（A COCO-320 基线 conf .35 | B OIV7-320 core conf .20 | C OIV7-416 core conf .20 |
D 混合 COCO-320 + OIV7-320 仅新类 conf .20）；全部使用 `class_colors.json` 固定颜色 + 中文标签：

| 图 | A COCO-320 | B OIV7-320 core | C OIV7-416 core | D 混合 |
|---|---|---|---|---|
| `living_room_tv_couch` | tv .827, couch .773, dining table .396, cup .237 | Table .332, Chair .250 | Coffee table .397, Table .391, Curtain .315 | COCO 4 类 + 无新类（该图新类<0.2） |
| `kitchen_cabinets_sink_fridge` | refrigerator .95, microwave .93, oven .90, sink .47, chair .36 | Cabinetry .35, Cabinetry .25 | Cabinetry ×4（.53/.33/.36/.24）, Chest of drawers .28 | COCO 5 类 + **Cabinetry .35** |
| `bookcase_person_books` | person .657, tie .398, book .216/.206 | Bookcase .44, Book ×多, Person .188, Clothing, Table… | 15 框（Bookcase/Book/Person/…） | person, tie, **Bookcase .44** |
| `living_room_dog_tv` | 3 框（COCO） | 0（暗/小目标，OIV7 置信低） | 0 | COCO 3 框 |

- 结论直观：**COCO 对常见物体（tv/couch/fridge/oven/microwave/person）更稳**；OIV7 能给出 **Cabinetry、Bookcase、多本书、
  Chest of drawers、Curtain、Coffee table 等**新室内标签；OIV7 对暗/小场景可能完全无输出（此时混合仍由 COCO 保底）。
- 图：`results/compare/*_compare.jpg`（4 张，1520×~1300）；原始检测 JSON：`results/samples_v3/`；样例源图：`samples/indoor/`。

![kitchen_compare](results/compare/kitchen_cabinets_sink_fridge_compare.jpg)

## 6. 延迟 / FPS（host WSL2 2 logical CPU，OpenCV 4.10 CPU）

协议：warmup 8 + **60 iters × 2 张真实室内 640×480 图**；计完整 `detect()`（letterbox+blob+forward+decode+NMS）；
`-O2`，单线程/2 线程；**不是手机 FPS**（手机由 android-build 实测）。

| 模型 / 配置 | 1T mean ms | 1T FPS | 2T mean ms | 2T FPS | pre / fwd / post (1T, ms) |
|---|---:|---:|---:|---:|---|
| OIV7-320（all 601） | 29.9 | 33.4 | 17.9 | 55.8 | 0.41 / 28.75 / 0.74 |
| OIV7-320（core 107） | 29.8 | 33.6 | — | — | 0.41 / 28.58 / 0.76 |
| OIV7-416（all） | 48.1 | 20.8 | 30.7 | 32.6 | 0.73 / 45.68 / 1.73 |
| OIV7-640（all） | 107.9 | 9.3 | 62.5 | 16.0 | 1.44 / 102.83 / 3.66 |
| COCO-320（基线） | 23.7 | 42.1 | 14.2 | 70.5 | 0.36 / 23.24 / 0.13 |
| COCO-416（基线） | 40.1 | 24.9 | 23.0 | 43.4 | 0.69 / 39.24 / 0.21 |

- OIV7 比 COCO 同尺寸多 ~6 ms（320）/ ~8 ms（416）/ ~16 ms（640）；主要来自 601 类 decode/NMS（postprocess 0.74/1.73/3.66 ms）
  与尺寸；forward 仍占 95–97%。OIV7-320 core 与 all 延迟几乎相同（29.8 vs 29.9 ms）。
- 混合 1T：COCO-320 + OIV7-320 ≈ **53.6 ms**（2T ≈ 32.1 ms）；COCO-320 + OIV7-416 ≈ 71.9 ms；建议 OIV7 每 2–3 次检测跑一次。
- host load_ms：60–172 ms/次（OIV7）；模型 14 MB。

## 7. 推荐（Android v3.0 落地）

1. **先上（最小、零回退风险）**：保留 COCO `yolov8n-320.onnx` 为主模型；Kotlin 读 `class_colors.json` 用
   `coco80_fallback.classes[id].argb` 给 2D/3D/对象/图例/地图统一上色；可选 `coco80_fallback.indoor_allowlist`（47 类）
   过滤室外 COCO 类（本子集实测 P 仅 +0.3%，但真实室内场景能减车/公交/动物类误检）；conf 0.35 维持。**无需改 JNI**。
2. **最佳可用（推荐完整版，需两个 handle）**：COCO-320 主检 + OIV7-320 辅助（`indoor_filter=3`，conf 0.20–0.25，间隔跑），
   合并输出；统一室内 37 类 mAP50 0.350 → 0.464；新类 AP50 均值 0.302–0.335。标签/颜色按 handle family 查
   `labels_oiv7_601_zh.json`/`class_colors.json → classes` 与 `coco80_fallback.classes`，或新增 handle-aware JNI
   （v3 已有实例方法 `labelEnFor/labelZhFor/colorArgbFor/groupZhFor/family`）。详见 `android_ready/README_ANDROID_V3.md`。
3. **必须单模型换 OIV7**：选 `yolov8n-oiv7-416.onnx`；`input_size=416`；conf **0.20–0.25**；`indoor_filter=1`(core) 或 2；
   替换 `cpp/semantic` 为 v3 后旧 JNI 静态标签自动切到 601 类 OIV7；加 `nativeColorArgb(id)`；**明确告知用户常见类精度下降**
   （COCO 室内子集 mAP50 0.179 vs COCO-416 0.346）。仅当“新室内类”比“常见类准”更重要时选。
4. **不做**：不要宣称 OIV7 更准/无退化；不要把 OIV7 与 COCO 的标签简单硬映射成仓库语义；商用需处理 AGPL。

## 8. 交付物索引

```
semantic_mvp_v3/
├── README.md / REPORT.md / benchmark.json     总览 / 详细实验报告 / 机器可读基准
├── class_colors.json                          601 类唯一固定色 + 分组 + allowlists + COCO80 对齐色 + canonicalization
├── android_ready/                             ★ 可直接复制进 Android 的资产（含 README_ANDROID_V3.md、模型、标签、v3 C++、样例）
├── labels/                                    labels_oiv7_601_zh.json、labels_coco80_zh.json、class_colors.json、
│                                              oiv7_allowlists.json、legend_groups.json、coco80_colors.json、oiv7_en_zh.json
├── include/xunjing/semantic/                  yolo_detector.hpp（v2.0.0 API）、oiv7_labels.hpp、coco80_colors.hpp（生成）
├── src/yolo_detector.cpp                      v3 检测器：OIV7-601/COCO-80 动态类别数、allowlist、固定色/分组、实例级标签
├── tools/yolo_cli.cpp                         host CLI：bench / predict / eval / labels（--filter all|core|extended|new）
├── tests/test_yolo.cpp                        120 项自测（真实室内图/601 标签色/allowlist/416/COCO fallback/内存/并发）
├── samples/                                   bus.jpg、zidane.jpg（旧样例）+ indoor/ 5 张真实室内图
├── scripts/                                   translate、build_labels_colors、prepare_oiv7/coco subsets、eval_v3、fuse_eval、
│                                              visualize_indoor、assemble_benchmark_v3、run_bench_v3、run_samples_v3 等
├── models/                                    OIV7 320/416/640、.pt、许可/README；COCO 基线在 ../semantic_mvp/models/
├── results/
│   ├── eval/                                  oiv7subset__taxonomy.json、cocosubset__coco80.json、oiv7subset__native_oiv7.json、
│   │                                          fusion.json、cocoindoor__indoor_classes.json、summary.json
│   ├── raw/                                   两种模型 × 3 尺寸 × 两个子集的原始检测 JSON + 日志
│   ├── bench/                                 oiv7_{320,416,640}_t{1,2}、oiv7_320_core_t1、coco_{320,416}_t{1,2}
│   ├── oiv7_subset/                           gt.json、selection.json（240 图 provenance/覆盖）
│   ├── coco_indoor_subset/                    gt.json、selection.json（200 图覆盖）
│   ├── compare/                               *_compare.jpg（4 张 4 面板对比，固定色+中文）
│   ├── legend/                                legend_indoor_{core,extended,new_only}.png
│   ├── samples_v3/                            4 张室内图 × {COCO320, OIV7-320, OIV7-416, OIV7-320-new} 原始预测
│   ├── test_yolo.log（120 PASS）、ndk_crosscompile.log、env_*.txt、benchmark.json
└── build/                                     yolo_cli、test_yolo、yolo_detector_v3_arm64.o（NDK 交叉编译）
```

## 9. 复现

```bash
# WSL Ubuntu 20.04 (OpenCV 4.10 已在 /opt/opencv-4.10.0，沿用 v1 环境)
cd /mnt/d/视觉仓储/xunjing/slam-research/semantic_mvp_v3
bash scripts/build_host.sh && ./build/test_yolo . | tee results/test_yolo.log     # 120 PASS
bash scripts/run_bench_v3.sh                                                      # 延迟/FPS
bash scripts/run_samples_v3.sh && python scripts/visualize_indoor.py              # 样例 + 图例
bash scripts/eval_v3.sh                                                           # 可选：重跑 12 组 raw eval（见下）
python scripts/eval_v3.py && python scripts/fuse_eval.py && python scripts/assemble_benchmark_v3.py
```
（数据准备：`download_assets` 步骤沿用 v1；本目录 `.cache/` 临时缓存已清理，重跑请用
`semantic_mvp/scripts/download_assets.ps1` 获取 COCO val、`prepare_coco_indoor_subset.py`；OIV7 的三份 CSV 见
`models/THIRD_PARTY_LICENSES.md` 的 URL；`prepare_oiv7_indoor_subset.py` 重新选题下载。已提交的 `results/raw/*.json`
是本次实际评测原始输出，可直接用 `eval_v3.py`/`fuse_eval.py` 复算，无需重新下载。）

## 10. 诚实性声明

- 所有数值来自本目录真实推理输出与公开验证集标注；聚类/映射/选择脚本公开可审；**没有伪造指标**，也不是 SOTA 宣称。
- 未做：Android/真机/模拟器 YOLO 实测（android-build 负责）；完整 val2017/OIV7 全量评测；模型微调/量化；其他室内模型
  （SUN RGB-D/NYUv2 微调、YOLOv8s-oiv7、YOLO-World）；OIV7-640 手机可用性。
- 子集选择非随机、部分类 GT 很少（2–10 个）；统一 taxonomy 与 OIV7→COCO 映射为评测构造；OIV7 原生标签有重叠。
- COCO/OIV7 均为公开预训练权重，可能存在验证集交叉；未测重叠率。模型许可 AGPL-3.0，APK 分发需合规处理。
- 本次最终建议是**“COCO 主检 + 固定配色 + 可选 OIV7 新类辅助”**；若业务必须“单模型偏室内”，OIV7-416 是一种取舍而非升级替代。

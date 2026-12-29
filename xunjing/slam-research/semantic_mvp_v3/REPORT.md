# 室内偏向 YOLO 检测模型与固定语义配色 — 实测报告（task-21）

- 任务：针对用户反馈“当前 COCO YOLO 误检漏检多、没有每类固定颜色”，调研/替换更室内模型，在真实干净室内
  验证集上与旧 COCO-320 同数据对照，输出 Android-ready ONNX + 中文标签 + `class_colors.json`/图例，更新 C++/JNI 说明。
- 工作目录：`xunjing/slam-research/semantic_mvp_v3/`（新目录；未改旧 `semantic_mvp/`、未改 `xunjing/android`）。
- 日期：2026-12-28 · 执行：semantic-dev · 机器可读：[benchmark.json](benchmark.json) · 旧基线：`../semantic_mvp/REPORT.md`。
- 一句话结论：**OIV7（Open Images V7，601 类）对“新室内类”（柜/书架/书桌/门/窗/窗帘/灯/枕头/盒子…）有独特价值，
  但对 COCO 常见物体（person/chair/couch/tv/laptop/fridge/sink…）明显弱于旧 COCO 模型，不能单模型直接替换。
  最佳可用方案 = COCO-320/416 主检 + OIV7-320/416 仅补 OIV7 独有室内类（混合），统一室内 37 类 mAP50 由 0.350 →
  0.464（320 组合）/ 0.472（416 组合）；同时已交付 601 类唯一固定配色 + 中文分组 + allowlist。**

---

## 1. 背景与目标

用户反馈（转述）：COCO-80 YOLOv8n 在室内场景“误检漏检多”，且语义类别没有固定颜色。task-21 要求：

1. 调研/获取更适合室内的公开预训练模型（候选 YOLOv8n-oiv7 / SUN RGB-D/NYUv2 微调 YOLO / 其他室内 ONNX）；
2. 在**真实室内干净验证集**与旧 COCO-320 **同数据对照**：mAP@0.5、mAP@0.5:0.95、P/R、FP/FN、逐类 AP（含新室内类
   cabinet/shelf/box/door/window…）；记录数据是否被预训练见过，不伪称 SOTA；
3. 输出 Android-ready ONNX（首选 320/416，≤20MB）、中英文标签、**每语义类固定且不同颜色**的 `class_colors.json` +
   中文图例分组 + 建议 allowlist；C++ OpenCV DNN 适配新模型（decode/NMS/颜色 id），更新 Android/JNI 说明并与
   android-build 直接对接；保留旧 COCO 结果作基线；真实室内图对比标注；
4. 若 OIV7 并非更优，如实说明取舍并推荐最佳可用方案。

**做了什么**：评测了官方 **YOLOv8n-oiv7**（601 类，320/416/640 三档）与旧 **YOLOv8n COCO-80**（320/416/640）；
构建两个干净室内验证子集（OIV7 val 240 图、COCO val 200 图）；实现通用 v3 检测器 + 601 类中文标签 + 固定配色 +
allowlist + 混合评测 + 图例/样例图；交付 `android_ready/` 并消息 android-build。

**没做什么**：没有训练/微调任何模型；没有成功获取/评测 SUN RGB-D/NYUv2 微调 YOLO（检索到的多为分类/分割或
极小社区数据集权重，时间盒内未采用）；未评测 YOLOv8s-oiv7 / YOLO-World；未做完整 val2017（5000 图）或 OIV7 全量
（41,620 图）；未测真机；未做量化。

## 2. 候选模型调研与模型来源

| 候选 | 调研结论 | 是否评测 |
|---|---|---|
| **YOLOv8n-oiv7**（Ultralytics 官方，Open Images V7 601 类） | 公开、ONNX 可导出（OpenCV 4.10 可读，`[1,605,N]`），含大量室内/家具/电器/餐具类；14.1MB；最符合“偏室内+轻量” | **是（主候选）** |
| YOLOv8n COCO-80（旧） | 常见类强；无柜/架/门窗等室内新类 | 是（基线） |
| SUN RGB-D / NYUv2 微调 YOLO | 公开可用的通用检测 ONNX 很少；多为分割/分类/小数据集；需自行训练或格式转换，时间盒内不可靠 | 否 |
| HuggingFace 社区室内 YOLO | 搜索 “yolov8 indoor / indoor object detection / nyuv2 yolo / sunrgbd yolo / indoor detection onnx” 仅少量社区模型（分类/分割/自定义小数据集），无质量证据；不采用 | 否 |
| YOLOv8s-oiv7 / YOLO11n-oiv7 | 体积更大/未获取成功（yolo11n-oiv7 下载失败），未在时间盒内 | 否 |

**OIV7 权重/导出/许可**（详见 `models/THIRD_PARTY_LICENSES.md`）：

- 来源：`https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n-oiv7.pt`；
  SHA-256 `3851dfbf39ed2a076b1f39215cc22dba64eb5646f282bf964703785b0bed6a41`（7,226,939 B）。
- 导出：`ultralytics 8.4.264` / `torch 2.16.0` / `onnx 1.24.0` / `onnxslim 0.1.101`；
  `scripts/export_models.py --weights models/yolov8n-oiv7.pt --sizes 320 416 640 --opset 12`
  （`simplify=True, dynamic=False, batch=1, half=False, nms=False`）。
- 产物：`yolov8n-oiv7-320.onnx` 14,065,244 B SHA `757901f8…6c36f`；`-416.onnx` 14,082,634 B SHA `56d9af0e…e87b`；
  `-640.onnx` 14,140,886 B SHA `c6622309…6dd5`；输入 `[1,3,S,S]`；输出 `[1,605,N]`（N=2100/3549/8400）。
- **601 类**：Ultralytics `open-images-v7.yaml` 与官方 `oidv7-class-descriptions-boxable.csv` 均为 601 个可框选类
  （0 Accordion … 600 Zucchini；含 Zucchini）。Ultralytics 文档/Google 文档四舍五入写 600；模型实际属性 = 4+601=605。
- **许可 AGPL-3.0**（Ultralytics，同 YOLOv8n）→ APK 内置分发触发 AGPL 义务或需商业授权；完整文本 `models/AGPL-3.0.txt`。

## 3. 真实室内验证集（干净；选择不使用模型输出）

| | OIV7 val 室内子集 | COCO val2017 室内子集 |
|---|---|---|
| 来源 | Open Images V7 **validation**（OIV7 模型未训） | **COCO val2017**（COCO 模型未训） |
| 图片 | 240（~640px 缩略图，`Thumbnail300KURL`；归一化 GT 仍有效） | 200（原图） |
| GT | 1,317 框；原生 124 类；统一 taxonomy 37 类 | 4,074 框；COCO-80 出现 46 类 |
| 标注过滤 | `Confidence=1`；排除 `IsGroupOf=1`、`IsDepiction=1` | `iscrowd=1` 跳过 |
| 选择规则（仅标注） | 室内 core 框≥2、占该图全部框≥50%、≥1 非人目标；先贪心保证重点类 ≥5 图（可用时），再按 `2×distinct+log1p(n)+0.5×key` 取到 240 | 室内框≥2、占比≥60%、≥1 key 物体；先贪心保证重点类 ≥6 图，再按 `2×distinct+0.5×key+log1p(n)` 取到 200 |
| 重点类覆盖（图数） | Chair 31、Couch 9、Table 70、Coffee table 12、Kitchen & dining table 3、Desk 44、Bed 28、Cabinetry 53、Cupboard 41、Shelf 29、Drawer 40、Bookcase 10、Television 7、Laptop 10、Bottle 5、Mug 11、Coffee cup 12、Book 4、Houseplant 37、Flowerpot 40、Sink 9、Bathtub 2、Toilet 5、Door 20、Window 33、Box 4、Lamp 6 | chair 133、couch 35、dining table 135、tv 48、laptop 28、bottle 104、cup 122、book 45、potted plant 51、bed 6、sink 45、refrigerator 41、microwave 30、oven 39、keyboard 21、mouse 19、clock 33、vase 45 |
| 文件 | `results/oiv7_subset/{gt.json,selection.json}`；逐图 license/author/title | `results/coco_indoor_subset/{gt.json,selection.json}` |

**重要偏差/限制（已尽量如实）**：
- 两个子集都是**按标注确定性筛选的室内子集，不是随机抽样**；场景偏室内、物体较丰富；绝对 mAP 不能直接与 v1 的
  val2017-mini256（COCO-320 0.449）比较（本 COCO 子集更难/更拥挤：COCO-320 0.296）。
- 小类 GT 很少：stairs 2、bathtub_shower 2、toy 2、fireplace 2、book 5、bottle 5、toilet 5、box 5、mirror 5；
  单类 AP 方差大，只看趋势，不把 0.99/0.0 当稳定性能。
- **预训练交叉**：OIV7 val 对 OIV7 模型是 clean；COCO 模型可能在 COCO train 见过部分 OIV7 val 图片（Flickr 重合，未测）。
  COCO val 对 COCO 模型 clean；OIV7 模型可能在 OIV7 train 见过部分 COCO val 图片（未测）。两者均官方预训练、无微调。
- OIV7 缩略图（约 640px 长边）替代原图；对 320/416/640 模型均一致；小目标细节少于原图。
- 数据/标注只用于评测，不随 APK 分发；许可与来源见 `models/THIRD_PARTY_LICENSES.md`。

## 4. 评测方法（可复核）

- **统一室内 taxonomy**（`scripts/taxonomy.py`，42 个候选类，OIV7 子集出现 37 类）：把两模型原生标签与 OIV7 GT 映射到相同
  语义类；例如 `couch_sofa ← Couch/Loveseat/Sofa bed/Studio couch`；`table ← Table/Coffee table/Kitchen & dining table`；
  `cabinet_shelf ← Cabinetry/Cupboard/Wardrobe/Shelf/Bookcase/Bathroom cabinet/Chest of drawers/Filing cabinet/Closet/Drawer`；
  `cup_mug ← Mug/Coffee cup`；`person ← Person/Man/Woman/Boy/Girl`（OIV7 层级重叠）；`tv_monitor ← Television/Computer monitor`；
  `microwave_oven ← Microwave oven/Oven/Gas stove/Toaster`；`utensils ← Fork/Knife/Spoon/Kitchen knife/Chopsticks/Ladle/Spatula/Whisk`。
  `common=True` 的类（23 个在 OIV7 子集出现）= COCO-80 理论上能检的类；`common=False`（14 个出现）= OIV7 独有室内新类。
- **去重**：映射到同一 taxonomy 类的多标签框/检测用贪心 NMS（IoU 0.6；COCO-80 映射为 0.7）合并，避免 OIV7 多标签重叠
  （Person+Man+Woman、Table+Coffee table、Couch+Studio couch 等）造成重复 FP。GT 映射也做同类合并（NMS 0.6 大框优先）。
- **评测器**：`scripts/eval_v3.py` 自研 COCO 风格（非 pycocotools）：101 点插值 AP；逐类按 score 降序贪心匹配
  （同类同图 IoU 最大未匹配 GT；IoU≥阈值）；IoU 0.50:0.05:0.95；AP 在 GT 中出现的类别上平均。
  P/R/TP/FP/FN 在 IoU 0.5 下、conf 0.15/0.20/0.25/0.30/0.35/0.45 报告；FN=未匹配 GT，FP 含无 GT 类别的检测/低分框。
- **实验**：
  - **A**：OIV7 室内子集 + 统一 taxonomy（COCO 320/416/640 映射；OIV7 320/416/640 全 601 类、core 107、extended 192）。
  - **B**：COCO 室内子集 + COCO-80 GT（COCO 原样；OIV7 按 `OIV7_TO_COCO80` 映射，仅 44 个可辩护 COCO 类，合并 NMS 0.7）。
  - **C**：OIV7 室内子集 + 原生 OIV7 标签（124 类；互补参考；原生标签间有重叠）。
  - **D**：混合（COCO 主检全部 taxonomy 类 + OIV7 仅 `new_indoor` 29 类，合并 NMS 0.6）。
  - COCO 室内 allowlist：COCO 子集仅室内类（GT 与检测），比较过滤前后 P/R。
- 注：A 的“全 taxonomy mAP”中 COCO 在 14 个新类上按构造成绩为 0（它没有这些类）；B 中 OIV7 在 COCO 类上只有
  44 个可映射类、其他按 0；这些是**覆盖差异**，已在解释中区分“共同类/新类”。

## 5. 结果

### 5.1 实验 B — COCO val2017 室内子集（200 图 / 4074 框 / COCO-80 GT）：常见类谁更强？

| 模型 | mAP@0.5 | mAP@0.5:0.95 | P@.25 | R@.25 | TP/FP/FN @.25 | P@.35 | R@.35 | TP/FP/FN @.35 |
|---|---:|---:|---:|---:|---|---:|---:|---|
| **COCO-320** | **0.2956** | 0.1901 | 0.664 | 0.243 | 988 / 501 / 3086 | 0.776 | 0.208 | 847 / 245 / 3227 |
| **COCO-416** | **0.3458** | 0.2311 | 0.660 | 0.298 | 1213 / 624 / 2861 | 0.763 | 0.252 | 1027 / 319 / 3047 |
| **COCO-640** | **0.4147** | 0.2832 | 0.654 | 0.382 | 1556 / 823 / 2518 | 0.747 | 0.326 | 1330 / 450 / 2744 |
| OIV7-320（映射→COCO80） | 0.1185 | 0.0732 | 0.820 | 0.074 | 301 / 66 / 3773 | 0.883 | 0.045 | 182 / 24 / 3892 |
| OIV7-416（映射→COCO80） | 0.1791 | 0.1213 | 0.842 | 0.091 | 372 / 70 / 3702 | 0.890 | 0.059 | 242 / 30 / 3832 |
| OIV7-640（映射→COCO80） | 0.1915 | 0.1277 | 0.804 | 0.117 | 475 / 116 / 3599 | 0.894 | 0.085 | 345 / 41 / 3729 |

- **OIV7 映射到 COCO-80 后 mAP50 只有 COCO 的 40%–46%**；OIV7 的 precision 看起来更高（0.82–0.84@.25）是因为它
  只输出很少的常见类框（recall 0.07–0.12），大量 GT 漏检（FN 3500–3900 / 4074）。**OIV7 不可作为常见类的单模型替代。**
- 逐类（AP50，节选；完整见 `results/per_class_coco.md`；GT 数括号）：person 556：COCO-320 0.750 / COCO-416 0.795 /
  COCO-640 0.842 vs OIV7-320 0.691 / 416 0.738 / 640 0.786；chair 430：0.335/0.392/0.484 vs 0.175/0.213/0.260；
  couch 57：0.556/0.602/0.653 vs 0.329/0.287/0.441；dining table 213：0.441/0.502/0.507 vs 0.231/0.269/0.251；
  tv 69：0.579/0.640/0.748 vs 0.219/0.251/0.368；laptop 37：0.602/0.640/0.726 vs 0.261/0.274/0.427；
  bottle 336：0.242/0.312/0.470 vs 0.141/0.156/0.190；cup 398：0.228/0.299/0.447 vs 0.338/0.212/0.222；
  book 248：0.027/0.097/0.145 vs 0.010/0.021/0.017；potted plant 90：0.316/0.352/0.454 vs 0.094/0.119/0.125；
  sink 51：0.192/0.217/0.329 vs 0.032/0.047/0.070；refrigerator 42：0.631/0.647/0.712 vs 0.150/0.355/0.339；
  microwave 31：0.487/0.504/0.608 vs 0.368/0.323/0.201；oven 50：0.402/0.518/0.534 vs 0.232/0.090/0.053；
  keyboard 34：0.457/0.505/0.607 vs 0.331/0.361/0.404；mouse 25：0.348/0.439/0.514 vs 0.0/0.0/0.0；
  bowl 234：0.239/0.347/0.483 vs 0.152/0.193/0.227。
- **COCO-320 → COCO-416/640 提升显著**（mAP50 0.296→0.346→0.415），尤其 chair/couch/tv/laptop/bottle/cup/oven 等；如果手机
  算力允许，COCO-416 是比 OIV7 更直接的“常见类更准”手段；640 用于关键帧。
- COCO 室内 allowlist（47 类，仅室外类过滤）在此子集上 mAP50 不变（室内类评测），P@.25 仅 0.664→0.667（+0.3%），R 不变；
  **allowlist 的收益在真实场景（车/公交/动物等误检）更明显，本子集无法充分体现，不能夸大。**

### 5.2 实验 A — OIV7 val 室内子集（240 图 / 统一室内 37 类）：总览

| 模型 | mAP@0.5（37 类） | mAP@0.5:0.95 | 共同类 mAP50 | 共同类 mAP50:95 | P@.25 / R@.25 | P@.35 / R@.35 |
|---|---:|---:|---:|---:|---:|---:|
| COCO-320 | 0.3499 | 0.2645 | **0.5629** | **0.4255** | 0.488 / 0.266 | 0.585 / 0.243 |
| COCO-416 | 0.3456 | 0.2627 | 0.5559 | 0.4226 | 0.442 / 0.272 | 0.519 / 0.248 |
| COCO-640 | 0.3223 | 0.2399 | 0.5184 | 0.3859 | 0.349 / 0.263 | 0.417 / 0.232 |
| OIV7-320（all 601） | 0.3936 | 0.2825 | 0.4492 | 0.3203 | 0.580 / 0.225 | 0.670 / 0.163 |
| OIV7-320 core（107 类） | 0.3878 | 0.2782 | 0.4432 | 0.3167 | 0.558 / 0.204 | 0.643 / 0.144 |
| **OIV7-416（all 601）** | **0.4151** | **0.3062** | 0.4640 | 0.3359 | 0.577 / 0.269 | 0.677 / 0.206 |
| OIV7-416 core | 0.4048 | 0.2978 | 0.4520 | 0.3263 | 0.554 / 0.242 | 0.657 / 0.183 |
| OIV7-640（all 601） | 0.3990 | 0.2726 | 0.4662 | 0.3190 | 0.558 / 0.313 | 0.611 / 0.211 |
| OIV7-640 core | 0.3831 | 0.2596 | 0.4446 | 0.3022 | 0.533 / 0.277 | 0.583 / 0.187 |
| **混合 320**（COCO-320 + OIV7-320 new） | **0.4642** | **0.3479** | **0.5629** | 0.4255 | 0.522 / 0.333 | 0.614 / 0.284 |
| **混合 416**（COCO-416 + OIV7-416 new） | **0.4722** | **0.3601** | 0.5559 | 0.4226 | 0.471 / 0.352 | 0.550 / 0.300 |
| 混合 640 | 0.4315 | 0.3142 | 0.5184 | 0.3859 | 0.389 / 0.356 | 0.446 / 0.285 |

- **总 mAP：OIV7-416 0.415 > OIV7-320 0.394 > 混合 0.472**；OIV7 单独高于 COCO（0.350）**仅因为新类**：共同类
  mAP50 COCO-320 0.563 明显高于 OIV7-320 0.449 / OIV7-416 0.464。混合同时拿到 COCO 共同类 + OIV7 新类 → 0.464/0.472。
- **阈值**：OIV7 在 0.20–0.25 时 P ≈0.53–0.58、R ≈0.27–0.32；0.35 时 P 0.64–0.68 但 R 仅 0.16–0.21（过严）。
  COCO-320 在 0.20/0.25/0.35 的 P/R = 0.439/0.280、0.488/0.266、0.585/0.243；混合 320 @.25 P 0.522/R 0.333、@.35 P 0.614/R 0.284。
- **混合并非无损**：混合的共同类 AP 用 COCO 检测；但 `cabinet_shelf` 等新类若 OIV7 辅助 allowlist 不含某些子类会掉 AP
  （本次用 `new_indoor` 29 类后 cabinet_shelf 等已接近 OIV7 单独；见 5.3 表）。混合的 FP 主要来自 OIV7 新类误检（如把
  其他家具标成 Cabinetry/Shelf）与 COCO 常见类 FP；FP 总量（IoU0.5, conf .25）混合 320 为 251，COCO-320 单独 230，
  OIV7-320 单独 134。若更重视 precision，可提高 OIV7 新类阈值到 0.35（混合 P 0.614/R 0.284）或收窄 new_indoor。

### 5.3 逐类 AP50（统一室内 37 类；`results/per_class_key.md`；GT=该子集框数，共用=COCO 可检）

| 统一类 | 中文 | GT | 共用? | COCO320 | COCO416 | OIV7-320 | OIV7-416 | OIV7-640 | 混合320 | 混合416 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| person | 人 | 23 | Y | 0.501 | 0.489 | 0.407 | 0.411 | 0.426 | 0.501 | 0.489 |
| chair | 椅子 | 40 | Y | 0.397 | 0.438 | 0.244 | 0.309 | 0.323 | 0.397 | 0.438 |
| couch_sofa | 沙发 | 18 | Y | 0.685 | 0.700 | 0.419 | 0.403 | 0.552 | 0.685 | 0.700 |
| table | 桌子/餐桌/茶几 | 94 | Y | 0.279 | 0.280 | 0.426 | 0.510 | 0.520 | 0.279 | 0.280 |
| desk | 书桌 | 51 | N | 0.000 | 0.000 | 0.202 | 0.189 | 0.211 | 0.202 | 0.189 |
| bed | 床 | 35 | Y | 0.814 | 0.835 | 0.677 | 0.732 | 0.717 | 0.814 | 0.835 |
| cabinet_shelf | 柜子/书架/架子 | 178 | N | 0.000 | 0.000 | 0.366 | 0.384 | 0.331 | 0.366 | 0.384 |
| tv_monitor | 电视/显示器 | 24 | Y | 0.683 | 0.748 | 0.597 | 0.639 | 0.640 | 0.683 | 0.748 |
| laptop | 笔记本电脑 | 10 | Y | 0.824 | 0.941 | 0.563 | 0.681 | 0.509 | 0.824 | 0.941 |
| keyboard | 键盘 | 17 | Y | 0.576 | 0.598 | 0.516 | 0.621 | 0.610 | 0.576 | 0.598 |
| mouse | 鼠标 | 3 | Y | 0.433 | 0.495 | 0.223 | 0.373 | 0.428 | 0.433 | 0.495 |
| bottle | 瓶子 | 5 | Y | 0.246 | 0.041 | 0.566 | 0.281 | 0.413 | 0.246 | 0.041 |
| cup_mug | 杯子/马克杯 | 13 | Y | 0.751 | 0.718 | 0.710 | 0.689 | 0.532 | 0.751 | 0.718 |
| wine_glass | 红酒杯 | 3 | Y | 0.990 | 0.745 | 0.694 | 0.678 | 0.689 | 0.990 | 0.745 |
| plate_bowl | 盘子/碗 | 13 | Y | 0.147 | 0.132 | 0.491 | 0.506 | 0.561 | 0.147 | 0.132 |
| utensils | 刀叉勺/餐具 | 7 | Y | 0.552 | 0.551 | 0.775 | 0.519 | 0.649 | 0.552 | 0.551 |
| book | 书 | 5 | Y | 0.278 | 0.220 | 0.015 | 0.011 | 0.017 | 0.278 | 0.220 |
| potted_plant | 盆栽/植物 | 108 | Y | 0.421 | 0.388 | 0.479 | 0.490 | 0.475 | 0.421 | 0.388 |
| vase | 花瓶 | 19 | Y | 0.733 | 0.737 | 0.599 | 0.508 | 0.445 | 0.733 | 0.737 |
| sink | 水槽 | 9 | Y | 0.638 | 0.716 | 0.259 | 0.351 | 0.342 | 0.638 | 0.716 |
| bathtub_shower | 浴缸/淋浴 | 2 | N | 0.000 | 0.000 | 0.000 | 0.166 | 0.276 | 0.000 | 0.166 |
| toilet | 马桶 | 5 | Y | 0.990 | 0.924 | 0.665 | 0.804 | 0.653 | 0.990 | 0.924 |
| refrigerator | 冰箱 | 3 | Y | 0.677 | 0.990 | 0.052 | 0.097 | 0.070 | 0.677 | 0.990 |
| microwave_oven | 微波炉/烤箱/灶 | 10 | Y | 0.665 | 0.658 | 0.181 | 0.332 | 0.435 | 0.665 | 0.658 |
| box | 盒子 | 5 | N | 0.000 | 0.000 | 0.208 | 0.207 | 0.203 | 0.208 | 0.207 |
| door | 门 | 24 | N | 0.000 | 0.000 | 0.201 | 0.230 | 0.291 | 0.201 | 0.230 |
| window | 窗户 | 39 | N | 0.000 | 0.000 | 0.279 | 0.330 | 0.374 | 0.279 | 0.330 |
| lamp | 台灯 | 7 | N | 0.000 | 0.000 | 0.371 | 0.393 | 0.317 | 0.371 | 0.393 |
| clock | 时钟 | 3 | Y | 0.665 | 0.444 | 0.774 | 0.730 | 0.718 | 0.665 | 0.444 |
| pillow | 枕头 | 16 | N | 0.000 | 0.000 | 0.098 | 0.151 | 0.246 | 0.098 | 0.151 |
| curtain | 窗帘 | 18 | N | 0.000 | 0.000 | 0.463 | 0.493 | 0.536 | 0.463 | 0.488 |
| picture_frame | 相框/海报 | 3 | N | 0.000 | 0.000 | 0.290 | 0.477 | 0.101 | 0.290 | 0.477 |
| mirror | 镜子 | 5 | N | 0.000 | 0.000 | 0.000 | 0.000 | 0.166 | 0.000 | 0.000 |
| stairs | 楼梯 | 2 | N | 0.000 | 0.000 | 0.990 | 0.990 | 0.990 | 0.990 | 0.990 |
| candle | 蜡烛 | 3 | N | 0.000 | 0.000 | 0.761 | 0.676 | 0.000 | 0.761 | 0.676 |
| toy | 玩具/玩偶 | 2 | Y | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| fireplace | 壁炉 | 2 | N | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |

（`results/per_class_key.md` 含全部 37 行与 latest values；`bag_luggage`/`umbrella` 在该子集 GT=0 未列出。）

**解读**：
- 新类里 **cabinet_shelf（178 GT）0.38@416、desk 0.19、door 0.23、window 0.33、curtain 0.49、lamp 0.39、box 0.21、
  picture_frame 0.48、candle 0.68、stairs 0.99（仅 2 GT）** 是实打实的增量；但 **pillow 0.15、mirror 0.0、bathtub 0.17、
  fireplace 0.0、toy 0.0** 尚不可靠。
- 共同类中 OIV7 也有少数反超：`table` 0.51 vs COCO 0.28（OIV7 对 Tables/Coffee table 的标注更细）、`plate_bowl` 0.49 vs 0.15、
  `utensils` 0.78@320 vs 0.55、`book`（本子集 OIV7 0.015 很低、COCO 0.28；与 smoke 图中 Bookcase 多书形成对比：OIV7 的 Book 框
  很多但 GT 只标少量，AP 低——说明 OIV7 的 Book 精确标注与模型输出并不稳定）、`sink`/`refrigerator`/`microwave_oven`/`chair`/
  `couch`/`laptop`/`person` COCO 明显更强。
- 不要仅凭总 mAP 说“OIV7 更准”：总 mAP 被 14 个 COCO 恒 0 的新类拉高；**共同类 OIV7 更弱**。

### 5.4 实验 C — OIV7 原生标签（补充）

OIV7 室内子集原生 GT（124 类出现；多标签重叠，如 Person/Man/Woman 各算一类）：OIV7-320 mAP50 **0.2769**（mAP50:95 0.2126）；
OIV7-416 **0.3113**（0.2440）；OIV7-640 0.3077（0.2297）。416 最好；640 没更好（且慢）。原生 AP 受多标签重叠影响，
只作补充，不与 COCO 数值直接横比。原始：`results/eval/oiv7subset__native_oiv7.json`。

### 5.5 实验 B 的逐类现象（COCO 室内子集）

- OIV7→COCO-80 后，除 `person`（0.69–0.79 vs COCO 0.75–0.84）略接近外，其余常见类大幅落后（chair .18–.26 vs .34–.48；
  tv .22–.37 vs .58–.75；refrigerator .15–.36 vs .63–.71；sink .03–.07 vs .19–.33；potted plant .09–.13 vs .32–.45）。
- OIV7 的 `cup`（映射自 Mug/Coffee cup）在 320 时 0.338 接近 COCO 0.228，但 416/640 又降（0.212/0.222），不稳定。
- 部分 COCO 类 OIV7 无直接映射（如 toothbrush/hair drier 虽有类但 GT 少；sports ball→Ball 等），映射表是保守的
  可辩护映射（44 类），不强行把 OIV7 的 Furniture/House/Land vehicle 等上位类映射到 COCO 类，以免虚增。

### 5.6 实验 D — 混合（COCO 主检 + OIV7 `new_indoor` 辅助）

- 定义：COCO 检测映射到 taxonomy 全部类；OIV7 **只保留 `new_indoor` 29 个 OIV7 类**（映射到 14 个 OIV7 独有 taxonomy 类）；
  合并（无跨模型同类冲突；同类 NMS 已做）。评估同 OIV7 子集 37 类。
- 结果：混合 320 mAP50 **0.4642**（mAP50:95 0.3479；共同类 0.5629 保持；新类 AP50 均值 **0.3021**）；
  混合 416 **0.4722**（0.3601；共同类 0.5559；新类 0.3347）；混合 640 0.4315（新类 0.2886）。
  相对 COCO-320：总 mAP50 +0.114；相对 OIV7-320：+0.071；共同类不降（同 COCO）。
- 操作点（IoU0.5）：混合 320 @conf.20 P .465/R .357（TP294/FP338/FN530）；@.25 P .522/R .333（274/251/550）；
  @.35 P .614/R .284（234/147/590）。混合 416 @.25 P .471/R .352（290/326/534）；@.35 P .550/R .300（247/202/577）。
  默认建议 OIV7 辅助 conf **0.20–0.25**；若重 precision 可 0.30–0.35。辅助提高阈值/收窄 `new_indoor` 可降 FP。
- 代价：host 1T 检测串行 ≈ COCO-320 23.7 + OIV7-320 29.9 = **53.6 ms**（2T ≈ 32.1 ms）；OIV7-416 与 COCO-416 串行 ≈ 88.2 ms（1T）；
  可让 OIV7 每 2–3 次触发跑一次或仅新类低频率刷新。APP 侧需双 handle 与 family-aware 标签/颜色（见 `android_ready/README_ANDROID_V3.md`）。

### 5.7 阈值与 allowlist 建议（汇总）

| 用途 | 配置 | conf | iou | 结果要点 |
|---|---|---:|---:|---|
| COCO 主检（最小方案） | COCO-320（或 416） | 0.35 | 0.45 | 本子集 P .776/R .208（320）、.763/.252（416）；COCO-640 P .747/R .326；P 优先 0.35；召回优先 0.25 |
| COCO 主检 + 更高精度 | COCO-416 / 640 | 0.35 | 0.45 | mAP50 .346 / .415；延迟 40.1 / 107.9 ms（1T） |
| OIV7 辅助新类（混合） | OIV7-320 `new_indoor`；或 OIV7-416 | 0.20–0.25 | 0.45 | 新类 AP50 均值 .302（320）/.335（416）；OIV7-320 新类单跑 @.20 可多召回 |
| OIV7 单模型 | OIV7-416 core/extended | 0.20–0.25 | 0.45 | 总 mAP50 .415（all）/.405（core）；共同类仅 .464；常见类明显退化 |
| OIV7 全 601 类（不推荐 App） | OIV7-320 | 0.20 | 0.45 | 会有大量非室内类（Food/Animal/Vehicle 等）误检；需 core/extended/new allowlist |

- **OIV7 单模型别用 0.35**：@0.35 其 recall 仅 0.16–0.21；bus.jpg @0.35@320 只剩 1 个 Man 框；@0.10 有 Man .383/.338、Land vehicle .335 等。
- **COCO 室内 allowlist** 实测仅 P +0.3%（本室内子集），但保留在 `class_colors.json → coco80_fallback.indoor_allowlist`，真实场景可减室外类。
- **类别级阈值**（供 App 微调）：COCO person/chair/couch/tv/laptop/refrigerator 可 0.35–0.45；book/bottle/cup 等小物体可 0.25–0.30 增召回；
  OIV7 新类 cabinet_shelf/door/window/curtain 可 0.20–0.25；pillow/mirror/bathtub/fireplace/toy 不建议作为可靠对象或需更高阈值/更多点支撑。

## 6. 延迟 / FPS 实测（host WSL2 2 vCPU，OpenCV 4.10 CPU）

- 环境：WSL2 Ubuntu 20.04.5，2 logical CPUs（1 核×2 线程，i9-14900KF 的 VM 配额），1904 MB RAM + 5 GB swap；g++ 9.4 `-O2`；
  OpenCV 4.10.0（源码编译，与 Android SDK 同版本）。**不是手机性能。**
- 协议：`samples/indoor/living_room_tv_couch.jpg` + `kitchen_cabinets_sink_fridge.jpg`（均 640×480，真实 OIV7 val 图）；
  warmup 8 + 60 iters × 2 图；`detect()` 完整耗时（letterbox+blob+forward+decode+NMS）；conf 0.25、iou 0.45、max_det 100、filter all
  （`oiv7_320_core` 为 filter core、max_det 50）。

| 模型 | 线程 | mean ms | median | p95 | min–max | std | FPS | pre/fwd/post ms | load ms |
|---|---:|---:|---:|---:|---|---:|---:|---|---:|
| OIV7-320 | 1 | **29.9** | 29.9 | 30.9 | 28.6–33.2 | 0.64 | **33.4** | 0.41 / 28.75 / 0.74 | 73.9 |
| OIV7-320 | 2 | 17.9 | 17.9 | 18.7 | 16.9–19.0 | 0.43 | 55.8 | 0.39 / 16.67 / 0.88 | 71.0 |
| OIV7-320 core | 1 | 29.8 | 29.7 | 31.1 | 27.9–31.8 | 0.67 | 33.6 | 0.41 / 28.58 / 0.76 | 105.8 |
| OIV7-416 | 1 | **48.1** | 47.7 | 50.6 | 45.1–54.2 | 1.41 | **20.8** | 0.73 / 45.68 / 1.73 | 96.6 |
| OIV7-416 | 2 | 30.7 | 30.0 | 37.0 | 27.9–41.8 | 2.43 | 32.6 | 0.73 / 27.47 / 2.47 | 95.8 |
| OIV7-640 | 1 | 107.9 | 107.9 | 111.9 | 103.0–117.2 | 2.55 | 9.3 | 1.44 / 102.83 / 3.66 | 70.1 |
| OIV7-640 | 2 | 62.5 | 62.1 | 65.1 | 59.7–78.7 | 2.21 | 16.0 | 1.42 / 57.39 / 3.66 | 172.0 |
| COCO-320 | 1 | **23.7** | 23.7 | 24.3 | 22.9–27.9 | 0.49 | **42.1** | 0.36 / 23.24 / 0.13 | 59.3 |
| COCO-320 | 2 | 14.2 | 14.1 | 14.9 | 13.2–17.1 | 0.47 | 70.5 | 0.33 / 13.71 / 0.13 | 61.5 |
| COCO-416 | 1 | **40.1** | 39.6 | 41.3 | 38.3–54.3 | 2.68 | **24.9** | 0.69 / 39.24 / 0.21 | 109.9 |
| COCO-416 | 2 | 23.0 | 22.6 | 26.3 | 21.7–30.8 | 1.57 | 43.4 | 0.59 / 22.23 / 0.21 | 99.9 |

- OIV7 同尺寸比 COCO 慢约 +6 ms（320）/ +8 ms（416）/ +16 ms（640）；postprocess 0.74/1.73/3.66 ms（601 类更多候选）；
  forward 占 95–97%。OIV7-320 core vs all 几乎无差（29.8 vs 29.9 ms）。
- 混合（1T 串行）：COCO-320 23.7 + OIV7-320 29.9 ≈ **53.6 ms**；COCO-416 40.1 + OIV7-416 48.1 ≈ 88.2 ms；2T ≈ 32.1 / 53.7 ms。
- 与 v1 对照（bus/zidane）：COCO-320 24.5ms/40.8FPS、COCO-416 39.4/25.4 —— 本次室内图结果一致（23.7/40.1）。
- 原始：`results/bench/*.json`（含逐 iter 样本、per-image、top detections、load_ms）。

## 7. 固定语义配色设计（`class_colors.json`）

- 生成：`scripts/build_labels_colors.py`（确定性种子、可复现）；C++ 内嵌生成头 `oiv7_labels.hpp`、`coco80_colors.hpp`
  与 JSON 完全同源（`oiv7_labels_zh` 与 C++ 表有测试校验；`class_colors.json` 由同一 classes 表输出）。
- **唯一性**：601 个 OIV7 类 → 601 个不同 hex（脚本断言 `len(set)==601`）；`argb` = `0xFFRRGGBB`；α=255。
- **暗底可读**：对 `#0B1118` 的 WCAG 对比度 min **4.2:1**、max 16.9:1；颜色整体偏亮（L 52–86%）；在暗色地图像素/框/图例上均可读；
  标签片（chip）底色用类别色，文字按相对亮度 >150（0.299R+0.587G+0.114B）选黑/白（`visualize_indoor.py` 已实现）。
- **语义色系**（`groups`）：人物/服饰 红橙红（0–14° & 352–360°）；家具/家居 青蓝（186–232°）；电子/电器 紫粉（262–318°）；
  餐具/容器 绿（108–145°）；植物/装饰/文具 黄绿 lime（68–100°）；食品/饮品 黄琥珀（42–60°）；交通/载具 橙（18–34°）；
  动物/自然 青绿（152–172°）；建筑/门窗/卫浴 灰蓝（低饱和 204–214°）；其他 中性灰（低饱和）。各组内用 golden-ratio 散布
  hue + 变饱和/亮度达到唯一且可读。`groups[].color_samples` 给色系示例；`legend_groups` 给 allowlist 中文类清单。
- **allowlist**：`core` 107（App 默认室内）；`extended` 192；`new_indoor` 29（OIV7 独有、COCO 不能检；混合辅助）；
  `coco80_fallback.indoor_allowlist` 47（COCO 室内类）。C++ `indoor_filter`：0/1/2/3 对应 全部/core/extended/new；`allowed_class_ids` 可自定义。
- **canonical 合并**（可选）：Man 322 / Woman 594 / Boy 63 / Girl 216 → Person 381。`canonicalization.map`（601 项，非别名=自身）；
  若 App 要“每个人一个语义对象”，3D 对象/中心/图例/地图用 canonical 类标签色（Person `#EF7150`），2D 框可保留原 OIV7 标签或同 canonical；
  无论哪种，同一 class_id 的原始颜色唯一（Man `#E35160`、Woman `#E8664B`、Boy `#F08994`、Girl `#F5565B`）。
- **COCO-80 对齐**：`coco80_fallback.classes` 80 项，与 OIV7 同义类完全同色：person↔Person、bicycle↔Bicycle、car↔Car、…、
  chair↔Chair、couch↔Couch、dining table↔Kitchen & dining room table、tv↔Television、laptop↔Laptop、cup↔Mug、potted plant↔Houseplant、
  book↔Book、bed↔Bed、sink↔Sink、refrigerator↔Refrigerator、microwave↔Microwave oven、oven↔Oven、toilet↔Toilet、vase↔Vase、
  clock↔Clock、scissors↔Scissors、teddy bear↔Teddy bear、hair drier↔Hair dryer…（`oiv7_equivalent` 字段）；COCO 独有的 COCO 类别
  （如 traffic light 等）回退到唯一派生灰色。**同一物体换模型颜色不变**。
- **图例**：`results/legend/legend_indoor_{core,extended,new_only}.png`（暗底 #0B1118 上实际渲染；`new_only` 29 类见 README 图）；
  JSON `labels/legend_groups.json`（按组、含 id/en/zh/color）、`class_colors.json → legend_groups`（含 allowlist 类）。
- **D2/3D/图例一致性规则**：唯一允许的查色方式 = `class_colors.json` 的 class_id 表（或 C++ `oiv7::kColors[id]` / 
  `YoloDetector::colorArgb(id)`）；`Detection.color_argb` 已直接携带；保存地图/对象时写 `semantic_class_id` + `color`；
  渲染时按 id 重新查表，勿按序号/hash 生成。地图对象若 canonical 化，使用 canonical id 的颜色并写相同 `semantic_class_id`。

## 8. 真实室内样例对比（4 张）

面板：A COCO-320 基线（conf 0.35，无 allowlist）｜B OIV7-320 core（conf 0.20）｜C OIV7-416 core（conf 0.20）｜
D 混合（COCO-320 + OIV7-320 仅 `new_indoor`，OIV7 conf 0.20）。所有框/标签色均来自 `class_colors.json`；中文标签用微软雅黑。

1. **`living_room_tv_couch`**（客厅：TV、黑色转角沙发、茶几、窗帘、门、杯子）— `results/compare/living_room_tv_couch_compare.jpg`
   - COCO-320：tv 0.827、couch 0.773、dining table 0.396、cup 0.237（4 类均对；couch 框紧贴沙发）。
   - OIV7-320 core：Table 0.332、Chair 0.250（把沙发识别为 Chair/Table，未见 TV；另有 House/Office building 被 allowlist 过滤）。
   - OIV7-416 core：Coffee table .397、Table .391、Curtain .315（对茶几/窗帘更细；沙发只到 Studio couch .201 <0.20 未出）。
   - 混合：COCO 4 框 + 无新类（该图 new 类 <0.20）；仍保留 COCO 的准确 tv/couch。
2. **`kitchen_cabinets_sink_fridge`**（厨房：橱柜、水槽、冰箱、微波炉、烤箱、洗碗机）— `kitchen_cabinets_sink_fridge_compare.jpg`（README 图）
   - COCO-320：refrigerator .95、microwave .93、oven .90、sink .47、chair .36 —— 常见电器准确。
   - OIV7-320 core：Cabinetry .35/.25（新类）；OIV7-416 core：Cabinetry ×4（.53/.33/.36/.24）、Chest of drawers .28 —— **柜体细节是新信息**。
   - 混合：COCO 5 类 + Cabinetry .35 —— 两边优势合并；仍缺“水槽/冰箱”新类之外的台下柜细分（OIV7-416 更细）。
3. **`bookcase_person_books`**（书架墙 + 演讲人）— `bookcase_person_books_compare.jpg`
   - COCO-320：person .657、tie .398、book .216/.206（书架整体无类）；OIV7-320：Bookcase .44、Book 多框（.43/.365/.359/…）、
     Person .188、Clothing .283、Table .171；OIV7-416：15 框（含 Bookcase/Book/Person 等）。
   - 混合：person、tie（COCO）+ Bookcase .44（OIV7 新类）→ 3 框。**新类 Bookcase 是 OIV7 的价值；但 OIV7 把很多书框出来而 GT
     只标了少量 Book，导致官方 Book AP 低（0.015），说明“框多 ≠ 标注指标好”，UI 需按场景调阈值/限制数量。**
4. **`living_room_dog_tv`**（狗 + 沙发 + 电视 + 窗户）— `living_room_dog_tv_compare.jpg`
   - COCO-320：3 框（person? / dog / tv 等，见 json）；OIV7-320/416 @ core .20：0 框（该图暗、狗/沙发非 OIV7 强项；OIV7 置信 <0.2）。
   - 混合：保留 COCO 3 框。**OIV7 低置信/漏检的场景混合不会回退**；但若单用 OIV7 会“全空”，这是不能单换的现实证据。

**观察总结**：COCO 的 “常见物体 + box 稳定” 与 OIV7 的 “细粒度室内名词（Cabinetry/Bookcase/Coffee table/Curtain/Chest of drawers）”
互补；OIV7 在低光/小目标/COCO 常见类上容易漏或低置信（Person/Man 混淆、House 全图框、Office building 全图框等），
allowlist 只能过滤一些上位/室外类（House/Office building 不在 core，已过滤），不能解决 Person 低置信/漏检。故二者融合是当前最优。

## 9. 选型建议与 Android 落地

**已交付** `android_ready/`（66MB；`README_ANDROID_V3.md` 为清单）：OIV7 320/416/640 ONNX、COCO-320/416 基线、
`class_colors.json`、`labels_oiv7_601_zh.json`、`labels_coco80_zh.json`、v3 C++ 头/源（含生成表）、5 张真实室内样例；
已消息 android-build 给出 A/B/C 三档集成路径。NDK 26.2 arm64 交叉编译 v3 `yolo_detector.cpp` **0 warning**（`build/yolo_detector_v3_arm64.o`，
`build/ndk_crosscompile.log`）；`build/test_yolo` **120 PASS / 0 FAIL**（`results/test_yolo.log`）。

推荐：
- **A（最小、最稳，先上）**：保留旧 COCO-320（或 416/640 视性能）为主模型 + `class_colors.json` 固定配色（`coco80_fallback`）
  + 可选 COCO 室内 allowlist（47 类）+ conf 0.35。零原生/JNI 改动；常见类精度不回退；解决固定配色与室外类噪声。
- **B（最佳可用，需双 handle）**：COCO 主检（320 或 416）+ OIV7-320 辅助仅 `new_indoor` 29 类（conf 0.20–0.25、每 2–3 次检测一次）；
  统一室内 37 类 mAP50 0.350→0.464（320）/ 0.346→0.472（416）；新类 AP50 均值 0.302/0.335；共同类保持 COCO 水平。
  标签/色：按 handle family 查 JSON 或新 JNI 用 `det.labelEnFor/labelZhFor/colorArgbFor/groupZhFor`（静态 `labelEn/Zh` 跟随
  最后 load 的 family，双 handle 不要用它们判两家）。Host 串行延迟约 53.6ms（320）/ 88.2ms（416），1T；真机需实测。
- **C（必须单模型 OIV7）**：选 **OIV7-416**、input 416、conf **0.20–0.25**、`indoor_filter=1` core 或 2 extended；替换
  `cpp/semantic` 为 v3 后旧 JNI 静态标签自动切 601 类；加 `nativeColorArgb(id)` 或 Kotlin 查表。**代价：COCO 室内子集
  mAP50 0.179 vs COCO-416 0.346；person/chair/couch/tv/fridge/sink 等常见类显著退化**；只适合“新室内类价值 > 常见类精度”时。
- 不建议：把 OIV7 当 COCO 的无条件升级；用 0.35 阈值跑 OIV7；在 App 里开放全 601 类不做 allowlist（Food/Animal/Vehicle 等噪声）。

## 10. 局限与未验证（诚实声明）

1. **两个子集非随机、规模有限**（240/200 图；37/46 类；小类 GT 2–10）。mAP 绝对值受子集构成影响；只适合同数据相对比较，
   不能与 v1 val-mini256 或官方 COCO val 全量直接比较。
2. **预训练交叉未测**：COCO 模型可能见过部分 OIV7 val、OIV7 模型可能见过部分 COCO val。两者都官方预训练无微调；
   未做数据去重/重叠检查。
3. **统一 taxonomy 与 OIV7→COCO-80 映射是评测构造**：合并/映射选择影响数值；映射仅保守 44 类；OIV7 原生 AP 补充但多标签重叠。
4. **未找到/评测 SUN RGB-D、NYUv2 微调 YOLO 或其他室内 ONNX**；未评测 YOLOv8s-oiv7、YOLO11n-oiv7、YOLO-World；也未做
   仓库专属类（货架/纸箱/托盘/叉车）微调。当前 OIV7 仍**没有**仓库专属类；Cabinetry/Box/Bookcase 等是通用室内类，不等同仓库语义。
5. **OIV7-320 不是最佳单模型**：416 原生/taxonomy 更好；640 未更好且慢。OIV7 置信度偏低，阈值敏感（0.20–0.25）；
   阈值/allowlist 在真实场景需再调；本报告阈值基于两个子集，非手机相机域。
6. **混合仅离线评测**：未在 Android 实现双 handle/合并；host 延迟相加是估算（串行单 detect 和），未计调度/拷贝/多线程竞争。
   host 是 WSL2 2 vCPU，不是手机 FPS；未做 Android/模拟器实测（android-build 负责）。
7. **未做量化/加速**：OIV7 14.1MB fp32；INT8/FP16/NCNN 未测；14MB 模型是否满足 APK 体积目标由 Android 侧决定（可只带 320）。
8. **标签中文**：601 类中文翻译来自 Google gtx + 人工覆盖关键室内类；少量长尾动物/食物/乐器名可能不够专业/出现重复用词，
   UI 可按需修订（英文为模型原生 name，可靠）；OIV7 是 601 类而不是 600。
9. **许可**：OIV7 与 COCO 权重均 AGPL-3.0；APK 分发需开源整包对应源码或 Ultralytics 商业授权；数据集仅评测用。
10. **评测器**自研而非 pycocotools；未与官方 OIV7/COCO 评测协议逐位对齐；AP 绝对数值可能有实现差异（只用于同口径相对比较）。

## 11. 复现与产物

- 见 README 第 9 节命令。关键原始文件：
  - 数据/GT：`results/oiv7_subset/`、`results/coco_indoor_subset/`（+ `selection.json` 逐图许可/作者/选择）
  - 原始检测：`results/raw/{coco,oiv7}_{320,416,640}__{oiv7indoor,cocoindoor}.json` + 日志
  - 指标：`results/eval/*.json`（A/B/C/D + indoor allowlist + summary）
  - 延迟：`results/bench/*.json`；自测 `results/test_yolo.log`；NDK `build/ndk_crosscompile.log`
  - 对比图：`results/compare/*_compare.jpg`；图例：`results/legend/*.png`；样例预测 `results/samples_v3/`
  - 逐类表：`results/per_class_key.md`、`results/per_class_coco.md`
- 脚本：`scripts/prepare_oiv7_indoor_subset.py`、`prepare_coco_indoor_subset.py`、`eval_v3.py`、`fuse_eval.py`、
  `build_labels_colors.py`、`translate_oiv7_labels.py`、`export_models.py`、`run_bench_v3.sh`、`run_samples_v3.sh`、
  `visualize_indoor.py`、`assemble_benchmark_v3.py`、`taxonomy.py`。
- 环境：沿用 v1 的 WSL2 Ubuntu 20.04 + OpenCV 4.10.0（`/opt/opencv-4.10.0`）、g++ 9.4；导出/翻译/标注在
  Windows venv（ultralytics 8.4.264 / torch 2.16.0 / onnx 1.24.0 / onnxruntime 1.32.0）与 Python 3.13（numpy/Pillow/matplotlib/onnx）。
- 临时 `.cache/`（OIV7 缩略图、COCO val zip、annotations zip）在交付时清理；`results/raw`、对比图与 GT 保留。

## 12. 结论

- 任务要求全部覆盖：室内偏向候选（OIV7）来源/许可/SHA/输入尺寸；两个真实干净室内集的**同数据对照**（mAP50/95、P/R、
  FP/FN、逐类 AP，含 cabinet/shelf/box/door/window 等新类）；OIV7 320/416/640 与旧 COCO 基线；host 延迟/FPS；
  Android-ready ONNX + 601 类中英标签 + 601 唯一固定色 `class_colors.json` + 中文图例/分组/allowlist + 真实室内图对比；
  C++ v3 检测器 + 120 测试 + NDK 编译；Android 清单 + 与 android-build 直接沟通；旧 COCO 保留基线与对照。
- 结果不是“OIV7 更准所以替换”：**OIV7 换来了新室内类（柜/书架/书桌/门/窗/窗帘/灯/盒…），但牺牲常见类；单换会让
  person/chair/couch/tv/laptop/fridge/sink 等变差。** 当前最佳可用：**COCO 主检 + 固定配色/COCO 室内 allowlist + 可选
  OIV7 新类辅助（混合，mAP50 0.464@320 / 0.472@416 vs COCO 0.350/0.346）**；若只能单模型且必须室内扩展，选 OIV7-416 + conf 0.20–0.25 + core。
- 下一步建议：在目标室内/仓库数据上微调（COCO 或 OIV7）、试 OIV8s-oiv7/YOLO11n-oiv7 或 SUN RGB-D/NYUv2 微调权重、扩大
  验证集、真机测延迟/阈值、App 侧实现混合与双族标签；商用前处理 AGPL。

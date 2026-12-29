# home_indoor_det — 真实家庭室内物品检测（COCO val2017 24 类；task-47 / Round3 C6）

用 **真实 COCO val2017 图片**构建 24 类家庭室内物品检测集，**真实微调 YOLOv8n**，held-out 出 mAP；与 COCO 预训练 zero-shot 对比；ONNX → OpenCV 4.10 C++ 验证；供 Android v8 替换仓库 4c 检测页。只写 `home_indoor_det/`；未改其他目录。

> **结论（如实）**：**推荐 = COCO 预训练零样本 + 24 类 allowlist（非微调）**：held-out test 106 图/920 实例，**mAP50 0.5630 / mAP50:95 0.3947**（custom all-point）；24 类 allowlist ONNX（从 COCO 80 类头选 24 类通道）**mAP50 0.5631 / 0.3939**（OpenCV 4.10 C++ 复算）；host 1T 52.5ms / 2T 31.9ms，RSS ~114MB。
> **已入 Android v8.0.0/code17**（`更多 → 家庭室内物品检测（真实 COCO 24 类）`；android-build），**API35 x86_64 AVD on-device 实测**：540502 首帧 **606.2ms**（load 290.2 / pre 8.5 / **fwd 307.4** / post 0.1；3 框），缓存 037740 **118.1ms**（8 框）、445658 **115.6ms**（6 框）、000632 **104.3ms**（8 框）、571804 **135.5ms**（4 框）；**29 框/5 图 ≈5.8 框/图**；**PSS 213,530 kB / RSS 304,720 kB**；无 FATAL/OOM；**AVD 未对 GT 打分**；**物理真机/arm64 未测**；旧 warehouse_det 已移出 APK（research 保留）；微调未入 APK（页面如实写负面）；v8 verification 55/55。证据：`xunjing/android/artifacts/v8.0.0-home-indoor-det/`。
> **真实微调尝试是负面结果**：YOLOv8n 在 489 张 train 上微调（480px, 14 epochs 计划）——**epoch 1 val 最好，之后 val mAP50 0.359–0.387 持续低于 zero-shot 0.563**；按 lead 要求 epoch 7 早停，不硬训；best.pt（epoch 1）held-out：custom **mAP50 0.4730 / 0.3252**，官方 Ultralytics **0.4932 / 0.3388**（P .558 / R .462）→ **明显不如 COCO 零样本**；**不作为推荐模型**，作为负面结果与参考 ONNX 留存（小数据 489 图、短训练、80→24 头重初始化/默认 LR、类别不平衡/遗忘；COCO 预训练本身已是同域同类强基线）。
> **数据限制**：COCO 没有 home/indoor 标签 → 用强室内种子等启发式筛出 699/5000 候选图（train 489 / val 104 / test 106，按图像互斥、类别覆盖优先）；contact sheet 抽检以住宅厨房/客厅/卧室/卫生间为主，**但可能仍含零售/展示/储物等室内场景**（如 `000000571804` 为餐具展示柜、`000000466986` 偏商店厨房）；**不是经过人工确认的私人家居集**；无 person/pets/车辆类；无深度/3D；零样本比较是**同 COCO 域、同类子集**（COCO val2017 与 COCO train2017 无图重叠），不是跨域泛化证明；真实家居部署需另采数据。详见 [REPORT.md](REPORT.md)、[benchmark.json](benchmark.json)、[INTEGRATION.md](INTEGRATION.md)。

## 1. 数据（真实 COCO val2017；24 类）

- **来源**：COCO val2017（官方 val 5000 图 + `instances_val2017.json`；与 COCO train2017 不重叠）；`annotations_trainval2017.zip` 252,907,541 B（S3 镜像）；筛选后按官方 URL 单独下载 699 张图（未下 778MB 整包；`.cache/`）。
- **24 类**（新 id 0..23；中文/颜色见 `labels.json`）：chair 椅子、couch 沙发、potted plant 盆栽、bed 床、dining table 餐桌、toilet 马桶、tv 电视、laptop 笔记本、mouse 鼠标、remote 遥控器、keyboard 键盘、cell phone 手机、microwave 微波炉、oven 烤箱、toaster 烤面包机、sink 水槽、refrigerator 冰箱、book 书、clock 时钟、vase 花瓶、teddy bear 泰迪熊、bottle 瓶子、cup 杯子、bowl 碗。颜色如 chair `#E08A2E`、couch `#5B7DB1`、potted plant `#4B9B58`、bed `#9C6B3C`、dining table `#B86B9B`、tv `#3C6E9E`、laptop `#C75B5B`、book `#C9A227`、bottle `#3B8EA5`、cup `#D98B5F`、bowl `#9B7EBD`（全部 24 色见 `labels.json`）。
- **筛选**（`scripts/prepare_coco_indoor.py`）：候选图需含**强室内种子**（couch/bed/dining table/tv/refrigerator/oven/microwave/sink/toaster/toilet；至少 1 个 bbox≥0.8% 图面积或 ≥2 个种子框）+ **≥3 个 target 实例** + **≥2 个 target 类** + **不含任何户外指示类**（car/bus/truck/motorcycle/bicycle/boat/airplane/train/traffic light/stop sign/bench/fire hydrant/parking meter）→ 699/5000 候选。
- **split**（按图像互斥；先保每类在 val/test 覆盖，再随机填满；seed 20261229）：**train 489 / val 104 / test 106**；实例 **3844 / 954 / 920**；test 每类都有（toaster 2、teddy bear 3、toilet 5、cell phone 6、bed 7、mouse 7、microwave 7、clock 9 等稀有类 AP 噪声大）。**注意 COCO val 子集不是 COCO 官方 train split**。
- 导出：`dataset/{images,labels}/{train,val,test}`（YOLO 框）、`data_home24.yaml`、`labels.json`、`split.json`、`gt.json`（xyxy GT）、`stats.json`、`contact_sheet.jpg`（8 test 图 GT 可视化）、`samples/`（5 张 held-out 样例 + `sample_list.json`）。
- **许可证**：COCO annotations **CC BY 4.0**；图片来自 Flickr，各图保留原许可（COCO 页面说明）；仅本地缓存/训练用，不整体再分发；5 张 test 样例图用于 demo/report；Ultralytics YOLOv8n 预训练/衍生权重 **AGPL-3.0**（`models/pretrained/THIRD_PARTY_LICENSES.md`、`AGPL-3.0.txt`）。

![gt contact](contact_sheet.jpg)

## 2. 结果（held-out test 106 图 / 920 实例；真实 COCO val2017）

| 方法 | 评估器 | mAP50 | mAP50:95 | P/R@.25 | P/R@.5 |
|---|---|---:|---:|---:|---:|
| **推荐：COCO 预训练 zero-shot（80→24 allowlist）** | custom all-point (Ultralytics predict, conf .001/iou .6) | **0.5630** | **0.3947** | 0.670 / 0.360 | 0.890 / 0.254 |
| **24 类 zero-shot ONNX（同模型选 24 类通道），OpenCV 4.10 C++** | custom all-point | **0.5631** | **0.3939** | 0.669 / 0.363 | 0.893 / 0.254 |
| 80 类 zero-shot ONNX，OpenCV 4.10 C++（映射 24 类） | custom all-point | 0.5634 | 0.3941 | 0.669 / 0.363 | 0.893 / 0.254 |
| 微调 YOLOv8n（489 train；epoch 7 早停，best=epoch 1） | custom all-point | 0.4730 | 0.3252 | 0.388 / 0.434 | 0.622 / 0.316 |
| 微调 YOLOv8n（同上） | 官方 Ultralytics val | **0.4932** | **0.3388** | P .558 / R .462 | — |

- **对比**：微调比 zero-shot **低 9.0 个 mAP50 点**（custom 0.473 vs 0.563；AP50:95 低 6.9 点）；官方 Ultralytics 0.4932 仍明显低于 zero-shot custom 0.563（不同评估器，仅量级参考）。→ **选 zero-shot allowlist 为推荐**，微调作为负面结果如实记录。
- **zero-shot 逐类 AP50**（custom；括号 n_gt）：couch .767、tv .765、refrigerator .865、mouse .849、cell phone .740、oven .734、microwave .714、bed .714、keyboard .713、teddy bear .667（3）、dining table .598、toilet .504、toaster .500（2）、sink .490、bottle .466、bowl .465、remote .453、chair .448、potted plant .439、clock .359、cup .358、laptop .533、vase .241、**book .133（最难）**。逐类零样本 AP50:95、微调逐类见 `results/eval/*.json` / `benchmark.json`。
- 微调逐类（官方 AP50）：tv .747、microwave .754、mouse .807、refrigerator .724、couch .681、toilet .670、keyboard .620、bed .612、dining table .571、oven .566、laptop .459、cell phone .467、bowl .459、chair .418、potted plant .393、toaster .376、bottle .375、clock .353、remote .344、sink .328、cup .318、vase .250、book .107、teddy bear .442。
- **难类**：book（.133）、vase（.241）、clock/cup（.36）、chair/potted plant/remote/bottle/bowl（.45–.47）— 小目标、遮挡、外形多样；couch/tv/fridge/mouse 等较易。
- 图：`figures/ft_vs_zeroshot.png`（mAP & 24 类 AP50 对比），`figures/finetune_samples_contact_sheet.jpg`（推荐模型 5 样例 C++ 渲染）；`results/runs/yolov8n_home24_480/figures/{training_curve.png,per_class_ap.png}`（微调曲线/逐类 AP）；`contact_sheet.jpg`（GT）。

![compare](figures/ft_vs_zeroshot.png)
![samples](figures/finetune_samples_contact_sheet.jpg)

## 3. 模型 / ONNX / Android-ready

| 文件 | 大小 / SHA | 输入/输出 | 说明 |
|---|---|---|---|
| **`models/yolov8n_zeroshot24_480.onnx`（推荐）** | **12,746,578 B**；SHA `3c6c3076366f9441…` | `[1,3,480,480]` → **`[1,28,4725]`**（4 xywh + 24 类 sigmoid）；opset12 | COCO 预训练 YOLOv8n 80 类头**选 24 目标类通道**（数学等价 allowlist；无微调）；**OpenCV 4.10 C++ 验证**；v8 现有 24 类 [1,28,4725] 解码可直接用 |
| `models/yolov8n_zeroshot24_480_labels.json` / `_meta.json` | — | — | 24 类顺序=labels.json，另含 `coco80_model_index` |
| `models/yolov8n_coco80_480.onnx`（参考） | 12,725,026 B；SHA `cbc4ca0c…` | [1,3,480,480]→[1,84,4725] | 原始 80 类 zero-shot COCO 模型（映射 24 类）；mask 版 / 对照；C++ 复算 0.5634/.3941 |
| `models/yolov8n_home24_480.onnx`（参考，负面） | 见 meta | [1,3,480,480]→[1,28,4725] | 微调 24 类（earliest best）; **不推荐**；ORT/Ultralytics 验证；未做 C++ 全量（不需） |
| `models/yolov8n_home24_480.pt` | 30.3MB | — | 微调权重（epoch 1 best；`best.pt`） |

**预处理/后处理（推荐模型；与 C++ `src/yolo_det_onnx_cli.cpp` 一致）**：
1. BGR→RGB；**square letterbox 480×480**：`scale=min(480/w,480/h)`（640×480→480×360；其他尺寸按实际 wh）；居中 pad 填充 114；`pad_left=(480-new_w)//2`, `pad_top=(480-new_h)//2`。
2. `float32/255`（**无 ImageNet mean/std**）；NCHW `[1,3,480,480]`；OpenCV DNN `readNetFromONNX` → forward → **`[1,28,4725]`**。
3. 每 anchor：`cx,cy,w,h=out[0..3,i]`（**input 480 像素坐标**）；24 类 score 已 sigmoid；`class=argmax(24)`，`conf`；阈值 **conf≥0.25**；xyxy；**class-aware greedy NMS iou=0.45**（评测用 conf .001/iou .6）；映射回原图：`x=(x_pad−pad_left)/scale`、`y=(y_pad−pad_top)/scale`（640×480 即 `x/0.75,(y−60)/0.75`）；clamp。
4. 24 类颜色见 `labels.json`；**label 顺序即输出通道顺序**（0 chair … 23 bowl）。推荐模型输出与微调版同构，v8 页面/JNI 直接用 `yolov8n_zeroshot24_480.onnx` + `labels.json` 即可。
5. **不需 80→24 映射**（已选通道）；若用参考 80 类 ONNX：取 84 通道、按 `coco80_model_index` 选 24 类再 argmax。

**C++ OpenCV 4.10 实测（推荐 24 类 zero-shot ONNX；106 test 图；host WSL2 2 vCPU，非手机）**：1T **52.48 ms/帧（19.05 FPS；forward 49.54ms）**；2T **31.94 ms/帧（31.31 FPS；forward 28.82ms）**；RSS **116,692–116,996 kB ≈114.4 MiB**；conf .25 下 481 框/106 图≈4.5 框/帧；**mAP50 .5631 / .3939**（与 Ultralytics custom .5630/.3947 一致）。80 类参考：1T 53.33ms / 2T 31.46ms，RSS ~119.5MiB。模型 12.75MB。
**On-device 实测（android-build v8.0.0 / code17，API35 x86_64 AVD；非 host）**：推荐 `yolov8n_zeroshot24_480.onnx`（同 12,746,578 B / SHA `3c6c3076…dbe`）已入 `assets/home_indoor_det/`；新页「更多 → 家庭室内物品检测（真实 COCO 24 类）」用 5 张 samples（540502/037740/445658/000632/571804），按实际图尺寸 letterbox 480、/255 无 mean、raw [1,28,4725]、conf .25、class-aware NMS .45、中文 24 类/颜色。**540502 首次 606.2ms**（load 290.2 / pre 8.5 / **fwd 307.4** / post 0.1；cached=false；meanConf .510；**3 框** 餐桌1/微波炉1/冰箱1）；缓存后 **037740 118.1ms**（pre 4.1/fwd 113.9/post 0.1；meanConf .601；**8 框**：chair1/couch1/potted plant1/dining table1/tv2/mouse1/book1）、**445658 115.6ms**（4.5/111.0/0.1；.646；**6 框**：microwave1/oven2/refrigerator1/bottle1/bowl1）、**000632 104.3ms**（5.5/98.8/0.1；.528；**8 框**：chair1/potted plant2/bed1/tv2/book2）、**571804 135.5ms**（9.6/125.8/0.1；.442；**4 框**：bottle1/cup1/bowl2）；**合计 29 框/5 图（≈5.8 框/图；host 全 106 图均值 ≈4.5/图，5 张样例偏多属正常）**；**PSS 213,530 kB / RSS 304,720 kB**（较 v7 4c PSS 349,212 kB 低；不同时段/负载，不作严格回归）；无 FATAL/OOM/crash；**AVD 未对 GT 打分**（AP 仍仅 host）；**仅 API35 x86_64 AVD，物理机/arm64 未测**；早期 COCO-320+allowlist 原型仅留证（2/5/4/4/2 框），最终 APK 用 zero-shot24 480 ONNX。证据：`xunjing/android/artifacts/v8.0.0-home-indoor-det/`（`README_V8_HOME_INDOOR_DET.md §5`、`v80-01..05-home-det-sample*.png`、`v80-session-zeroshot-regression.log`、`v80-meminfo-det.txt`、verification 55/55、APK 150,010,443 B sha `8ae7fa07…80c5`）；截图副本 `android_ready/preview/on_device_v8/`。
- **Android v8**：`android_ready/`（推荐 ONNX/labels/meta + labels.json + samples 5 + renders + previews + C++ 参考 + INTEGRATION + SHA256SUMS）；**已由 android-build 集成进 v8.0.0/code17**：新页「更多 → 家庭室内物品检测（真实 COCO 24 类）」，旧 `assets/warehouse_det` 已从 APK 移除（research `warehouse_det/` 保留）；微调未入 APK（页面/README 如实写负面）；v6 仓库 UNet 语义页保留标旧演示；verification 55/55；bench APK 184,251,545 B sha `c7c0b687…98e8`。**semantic-dev 未改 Android**。
- **许可**：推荐 ONNX 为 Ultralytics COCO 预训练权重派生 → **AGPL-3.0**；COCO annotations CC BY 4.0，images Flickr per-image；无真实私有数据。

## 4. 限制（详见 REPORT §5）

1. **不是新采集的家居数据集**：COCO val2017 子集；COCO 无 scene 标签，启发式筛（699/5000）；contact sheet 抽检多为住宅厨房/客厅/卧室/卫生间，但可能含零售/展示/储物室内（如 571804 展示柜、466986 商店厨房）；**未经人工逐图确认为私人家庭**；无 person/pets/车辆类；无深度/3D；无跨域/跨相机/真实家居新场景测试。
2. **零样本是同一 COCO 域/同类 allowlist 基线**（COCO val2017 与 COCO train2017 无图重叠；模型在 COCO train2017 上预训练过这 24 类）；不是跨域泛化证明；换真实家庭照片/新设备仍需再评估。
3. **微调负面**：489 张、14 epochs 计划、epoch 7 早停；best epoch 1；custom .473/.325 < zero .563/.395；官方 .4932/.3388；不推荐；原因可能小数据/短训练/头重初始化+默认 LR/类别不平衡/遗忘；未再调 LR/冻结 backbone（时间盒）；记录如实。
4. **稀有类 AP 噪声**：test n_gt toaster 2、teddy bear 3、toilet 5、cell phone 6、bed/mouse/microwave 7、clock 9；不能按这些单类 AP 做强结论。
5. 评估器：custom all-point vs 官方 Ultralytics 不同已并报；zero-shot 无官方 val（80 类头不匹配）用 custom；C++ 一致（±0.001）；未量化/NCNN/TFLite；host 数字非手机；单 seed、无 TTA/超参搜索；仅 480 输入；图片 Flickr 许可需逐图留意；AGPL-3.0。

## 5. 复现（关键步骤）

```powershell
$venv='C:\Users\Admin\AppData\Local\Temp\semantic_venv'; cd D:\视觉仓储\xunjing\slam-research\home_indoor_det
# 数据（已缓存 annotations zip/699 图）：筛 COCO val2017 → 24 类；split 489/104/106；写 YOLO/labels/gt/contact_sheet
& "$venv\Scripts\python.exe" scripts\prepare_coco_indoor.py
# zero-shot 基线 & 24 类 allowlist ONNX（推荐）
& "$venv\Scripts\python.exe" scripts\eval_home_det.py --zero-shot --imgsz 480 --conf 0.001 --iou 0.6 --out results\eval\zero_shot_coco_obj24.json --save-preds results\eval\zero_shot_coco_preds.json
& "$venv\Scripts\python.exe" scripts\export_zeroshot24.py
# 微调尝试（负面；本次 epoch 7 早停，best=epoch1）
& "$venv\Scripts\python.exe" scripts\train_yolo.py --model models\pretrained\yolov8n.pt --data data_home24.yaml --imgsz 480 --epochs 14 --batch 8 --name yolov8n_home24_480 --seed 0
# 评估/导出/图表/组装（见 scripts/*；C++ verify: scripts/run_cpp_verify_zeroshot24.sh）
```

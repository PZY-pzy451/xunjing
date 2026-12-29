# Android v8 集成 — 真实家庭室内 24 类检测（task-47；替换仓库 4c 检测页）

> **状态（已集成）**：数据/微调/评估/ONNX/OpenCV 4.10 C++ 验证完成；**android-build 已在 v8.0.0/code17 集成推荐 zero-shot24 ONNX 并完成 API35 x86_64 AVD on-device 实测**（verification 55/55；见 §5；模型 SHA 一致）。**semantic-dev 未改 Android**；`warehouse_det/` research 保留；旧 `assets/warehouse_det` 已从 APK 移除；v6 仓库 UNet 语义页保留标旧演示；微调未入 APK（页面如实写负面）。
> **推荐模型 = COCO 预训练零样本 + 24 类 allowlist（不是微调！）**：`models/yolov8n_zeroshot24_480.onnx`。**微调权重更差**（custom mAP50 .473 vs zero-shot .563；官方 .4932）→ 不推荐，仅作 `reference_finetuned/` 参考。详见 README/REPORT/benchmark。

## 1. 文件（`android_ready/`；`SHA256SUMS.txt`）
| 文件 | 大小/SHA | 说明 |
|---|---|---|
| **`yolov8n_zeroshot24_480.onnx`**（推荐） | **12,746,578 B**；SHA `3c6c3076366f9441…`（全值 meta/SHA256SUMS） | COCO 预训练 YOLOv8n 80 类头**选 24 个目标类通道**；opset12；输入 `[1,3,480,480]`；输出 **`[1,28,4725]`**（4 xywh + 24 sigmoid；无 NMS）；**与 v7 4c 同构 → v8 现有 nc=24/[1,28,4725] 解码可直接用** |
| `yolov8n_zeroshot24_480_labels.json` / `_meta.json` | — | 24 类顺序=labels.json（id 0..23），含 zh/color/coco80_model_index / 输入输出/预处理/许可/样例核对 |
| `labels.json` | — | 24 类 en/zh/color(hex)/coco_id（COCO annotation id）**顺序=输出通道顺序** |
| `samples/` | — | **5 张真实 COCO val2017 held-out test 图**：`000000540502.jpg` 厨房（microwave/oven/refrigerator/sink/toaster/dining table/chair/potted plant/bowl/vase）、`000000037740.jpg` 起居/书桌（couch/tv/laptop/keyboard/mouse/book/chair/potted plant）、`000000445658.jpg` 厨房（bottle/bowl/microwave/oven/refrigerator/sink/teddy bear）、`000000000632.jpg` 卧室（bed/book/chair/potted plant）、`000000571804.jpg` 卫生间/展示（bowl/sink/toilet/vase）；`sample_list.json`；**`render_<id>.png` 5 张推荐模型 C++ 渲染**（conf .25/iou .45） |
| `preview/` | — | ft_vs_zeroshot 对比图、5 样例渲染 contact sheet、GT contact sheet、训练曲线/逐类 AP、eval JSON、stats/split |
| `reference_coco80/` | — | `yolov8n_coco80_480.onnx`（12,725,026 B；SHA `cbc4ca0c…`；[1,84,4725]；80 类 zero-shot；如需 80 类输出）；labels/meta/评估 |
| `reference_finetuned/` | — | 微调 best（epoch1）ONNX/[1,28,4725]/pt/官方与 custom 指标；**不推荐**，仅透明留证 |
| `yolo_det_onnx_cli.cpp` | — | OpenCV 4.10 C++ 参考解码/NMS/映射/渲染（24 类 `--names` 顺序同 labels；`--imgsz 480`） |
| `README.md` / `REPORT.md` / `benchmark.json` / `metrics.json` / `AGPL-3.0.txt` / `THIRD_PARTY_LICENSES.md` | — | 数据/训练/指标/限制/许可 |

## 2. 预处理 / 推理 / 后处理（与 C++ 验证一致；v8 JNI 按此）
1. 帧=RGB（BGR 先转 RGB）；**square letterbox 480×480**：`scale=min(480/w, 480/h)`；`new_w=round(w*scale)`, `new_h=round(h*scale)`；居中贴到 480×480、填充值 **114**；`pad_left=(480-new_w)//2`, `pad_top=(480-new_h)//2`。**640×480 → 480×360 + 上下 pad 60**；其他原图尺寸按实际 wh（`000632` 640×483、`445658` 640×427 等）。
2. `float32/255`（**不减去 ImageNet mean/std**）；NCHW `[1,3,480,480]`。
3. `readNetFromONNX("yolov8n_zeroshot24_480.onnx")` → `setInput(blob)` → `forward()` → **`[1,28,4725]`**。
4. 每 anchor i=0..4724：`cx,cy,w,h = out[0..3,i]`（**input 480 像素坐标**）；24 个类分数 `out[4+c,i]` 已 sigmoid；`class=argmax_c`，`conf=该分数`；**conf≥0.25**；`xyxy=(cx−w/2,cy−h/2,cx+w/2,cy+h/2)`；**class-aware greedy NMS iou=0.45**（不跨类抑制；评测 conf .001/iou .6）；映射回原图：`x=(x−pad_left)/scale`、`y=(y−pad_top)/scale`（640×480: `x/0.75,(y−60)/0.75`）；clamp `[0,w−1]/[0,h−1]`；建议 `max_det` 150（conf .25 下仅 ~4.5 框/帧，远少于仓库场景；无需担心标签拥挤）。
5. 颜色/中文名：`labels.json`（chair #E08A2E、couch #5B7DB1、potted plant #4B9B58、bed #9C6B3C、dining table #B86B9B、toilet #7E8CA0、tv #3C6E9E、laptop #C75B5B、mouse #8A6FB0、remote #D4A017、keyboard #5E8C61、cell phone #D06A8E、microwave #A07850、oven #B24C3D、toaster #E0A96D、sink #58A6A6、refrigerator #6C8EBF、book #C9A227、clock #8C6D62、vase #7FA37A、teddy bear #C98B5A、bottle #3B8EA5、cup #D98B5F、bowl #9B7EBD）。
6. 输出/显示：每类计数、conf、mean_conf、耗时（load/pre/fwd/post）；可只显示 conf≥.35 或按类筛选；**非实例分割/无跟踪/非 live/不用于导航安全**。

## 3. 指标（held-out test 106 图 / 920 实例；真实 COCO val2017；**host 指标，AVD 未打分**）
| 方法 | 评估器 | mAP50 | mAP50:95 | P/R@.25 |
|---|---|---:|---:|---:|
| **COCO 预训练 zero-shot（推荐）** | custom all-point | **0.5630** | **0.3947** | .670/.360 |
| **推荐 zero-shot24 ONNX，OpenCV 4.10 C++ 复算** | custom all-point | **0.5631** | **0.3939** | .669/.363 |
| zero-shot 80 类 ONNX（C++，映射后） | custom all-point | 0.5634 | 0.3941 | .669/.363 |
| 微调 YOLOv8n（epoch 7 早停，best=epoch1） | custom all-point / 官方 Ultralytics | 0.4730 / 0.4932 | 0.3252 / 0.3388 | .388/.434；官方 P .558/R .462 |

- **zero-shot 逐类 AP50**：couch .767、tv .765、refrigerator .865、mouse .849、cell phone .740、oven .734、microwave .714、bed .714、keyboard .713、teddy bear .667、dining table .598、laptop .533、toilet .504、toaster .500、sink .490、bottle .466、bowl .465、remote .453、chair .448、potted plant .439、clock .359、cup .358、vase .241、**book .133**（AP50:95 见 `preview/zero_shot_coco_obj24.json`）。
- **微调更差**：custom 0.4730 vs zero 0.5630（−9.0 mAP50）；官方 0.4932；**不推荐**；epoch 1 后 val 下降（.4336→.359–.387）；原因：489 张小数据、短 schedule、80→24 头重初始化+默认 LR、类别不平衡/遗忘、COCO 预训练同域已强；未做低 LR/冻结 backbone 补救（时间盒）。
- **C++ host 延迟/RSS（推荐 zero-shot24 ONNX，106 test 图，WSL2 2 vCPU；非手机）**：**1T 52.48 ms/帧（19.05 FPS；fwd 49.54ms）**；**2T 31.94 ms/帧（31.31 FPS；fwd 28.82ms）**；RSS **~114.4 MiB**（116,692–116,996 kB）；conf .25 下 481 框/106 图 ≈4.5 框/帧；eval conf .001 52.8ms、RSS 121,848kB。**AVD/真机未测**；预计比 v7 4c（28ms/2T、PSS 349MB）稍慢/略高或接近，需 android-build 实测。
- **数据/拆分**：COCO val2017（真实；与 train2017 不重叠）→ 启发式筛 699/5000 图（强室内种子+≥3 target 实例+≥2 target 类+无户外指示类）→ 图像互斥 **train 489 / val 104 / test 106**（3844/954/920 实例）；24 类（见 labels）。**COCO 无 home 标签** → 可能含零售/展示/储物室内（contact sheet 2/8 非典型家居）；非人工确认为私人家宅；无 person/pets/车辆；无深度/3D；zero-shot 是同域同类 allowlist 基线，不是跨域泛化证明。
- **v8 页面必须标明**（建议原文）：
  > **家庭室内物品检测（24 类 · 实验）**：COCO 预训练 YOLOv8n + 24 类 allowlist（**非微调**；微调尝试反而更低，已弃用）。held-out COCO val2017 106 图/920 实例：**mAP50 0.563 / mAP50:95 0.395**（custom all-point；P/R@.25 .67/.36）；host OpenCV 4.10 C++ 复算 0.5631；host 1T 52ms / 2T 32ms、RSS ~114MB；**Android/AVD 未打分，本机帧率待实测**。**数据为 COCO val2017 子集，不是新采集家庭数据集**；COCO 无 home 标签 → 启发式筛选，可能有零售/展示/储物室内；无真实家庭/跨域/新场景验证；无 person/pets；非实例分割/无跟踪；不用于导航安全。微调负面（custom .473 / 官方 .493）已如实记录。**权重 AGPL-3.0**（Ultralytics COCO 预训练）；COCO annotations CC BY 4.0、images Flickr per-image；样例 5 张仅 demo。不是真实仓库模型（仓库 4c/7c 已移出 APK，research 保留）。
- 建议入口：把 v7 仓库目标检测页替换为「**家庭室内物品检测（COCO 24 类 · 实验）**」；5 样例用 `samples/`（540502/037740/445658/000632/571804）；模型 `yolov8n_zeroshot24_480.onnx` + `labels.json`/`yolov8n_zeroshot24_480_labels.json`；`nc=24`、`[1,28,4725]`、conf .25、NMS .45、letterbox 480 与 v7 4c 完全同构 → JNI 不变。**不要用微调 ONNX 作主模型**（除非想对比；明确标负面）。
- 样例建议：5 张已覆盖厨房/客厅书桌/厨房/卧室/卫生间；`000000571804` 实为餐具展示柜（非典型家居，已注明）；如需更“家庭”可换 test 中 `000000543047`（客厅+餐区，15 框/8 类）或 `000000458663`（客厅/餐厨 15 框/6 类）；均可从 `work/test_imgs/` 取。
- 证据：C++ 日志/渲染在 `results/cpp_yolov8n_zeroshot24_480_{eval,t1,t2}/`；`preview/` 汇总；**android-build v8.0.0/code17 AVD 结果已写入 `benchmark.json → on_device` 与 `android_ready/preview/on_device_v8/`**。

## 5. 已完成的 Android v8.0.0/code17 集成 + on-device 实测（android-build；API35 x86_64 AVD，非 host）
- **入口**：更多 → 「家庭室内物品检测（真实 COCO 24 类）」（新页；`v80-01..05`）；用 5 张 samples（540502/037740/445658/000632/571804），按**实际图尺寸** letterbox 480、/255 无 mean、raw `[1,28,4725]`、conf .25、class-aware NMS .45、中文 24 类/颜色、真实耗时；模型 asset `assets/home_indoor_det/yolov8n_zeroshot24_480.onnx` **12,746,578 B / SHA `3c6c3076366f9441495f6f4f6043ea2176cf1e81506e97fb8948486c70cedbbe`**（与推荐文件一致）。
- **AVD 实测（5 张 held-out COCO samples；非 host；AVD 未对 GT 打分）**：
  - **540502（640×427，首次）**：**606.2 ms**（load **290.2** / pre 8.5 / **fwd 307.4** / post 0.1；cached=false；meanConf .510；**3 框**：餐桌1、微波炉1、冰箱1）
  - **037740（640×480，缓存）**：**118.1 ms**（pre 4.1 / fwd 113.9 / post 0.1；.601；**8 框**：椅子1、沙发1、盆栽1、餐桌1、电视2、鼠标1、书1）
  - **445658（640×427，缓存）**：**115.6 ms**（4.5 / 111.0 / 0.1；.646；**6 框**：微波炉1、烤箱2、冰箱1、瓶子1、碗1）
  - **000632（640×483，缓存）**：**104.3 ms**（5.5 / 98.8 / 0.1；.528；**8 框**：椅子1、盆栽2、床1、电视2、书2）
  - **571804（640×426，缓存）**：**135.5 ms**（9.6 / 125.8 / 0.1；.442；**4 框**：瓶子1、杯子1、碗2）
  - 合计 **29 框/5 图（≈5.8 框/图）**；缓存 4 次 104.3–135.5 ms（fwd 98.8–125.8 ms）；**PSS 213,530 kB / RSS 304,720 kB**（v7 4c：349,212 / 436,960 kB；不同时段/负载仅记录）；无 FATAL/OOM/crash。早期 COCO-320+allowlist 原型仅 2/5/4/4/2 框，仅留证；**最终 APK 走 zero-shot24 480 ONNX**。
- **构建/回归**：v8.0.0/code17；APK **150,010,443 B** SHA `8ae7fa077fcd8a97acae62f54d29bc7129d1d8691756f6ce61beda81367680c5`（arm64-v8a；仅 clean 构建/签名/ABI 校验，**未在 arm64 设备运行**）；bench APK 184,251,545 B SHA `c7c0b687…98e8`；**verification 55/55 PASS**；v7 持久化 prior 回归 120/120 tracking、prior 76 matches/69 inliers/613.2ms；**物理真机/任何 Mi 8 SE 未测**（仅 API35 AVD）。
- **旧资产**：`assets/warehouse_det` 已从 APK 移除；**research `warehouse_det/` 保留未动**；v6 仓库 UNet 语义页标题改「仓库语义识别（实验 · 旧演示）」，模型/SHA 未改（`cad73939…fa89`）；微调 reference 未入 APK（页面/README 如实写负面）；COCO-320 原型仅留证。
- **证据**：`xunjing/android/artifacts/v8.0.0-home-indoor-det/` — `README_V8_HOME_INDOOR_DET.md §5`、`v80-01..05-home-det-sample*.png`、`v80-06-log-page.png`、`v80-session-zeroshot-regression.log`、`v80-meminfo-det.txt`、`verification.json`（55/55）、`xunjing-mono-slam-8.0.0-release.apk`；截图副本 `home_indoor_det/android_ready/preview/on_device_v8/`。
- **口径**：AVD 实测的是**推理成功/框数/耗时/内存/无崩溃**，**不是精度**（AP 仍仅 host 对 GT：zero-shot mAP50 .563/.395）；真实照片子集但非新采集家庭集；可能含零售/展示/室内；物理真机/跨域待验证；**未改 Android**。

## 4. 许可/来源
- 推荐模型：`yolov8n.pt`（Ultralytics COCO pretrained, v8.3.0 assets）→ 选 24 类通道 → ONNX；**AGPL-3.0**（APK 分发需履行 AGPL 或商业许可；同 v3/v7）。`AGPL-3.0.txt`、`THIRD_PARTY_LICENSES.md`。
- 数据：COCO val2017；annotations **CC BY 4.0**；图片 Flickr per-image license（未整体再分发；仅 5 张样例图 + 渲染）；引用：Lin et al., Microsoft COCO, ECCV 2014；cocodataset.org。
- 训练/评测工具链：Ultralytics 8.4.264（AGPL-3.0）、PyTorch 2.16.0+cpu/torchvision（BSD-3）、ONNX Runtime、OpenCV 4.10（Apache-2.0）。
- 未使用任何私有/真实家庭采集数据；未改 `xunjing/android`。

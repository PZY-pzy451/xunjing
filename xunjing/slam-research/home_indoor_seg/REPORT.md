# 真实 COCO 家庭室内 24 类 + background 语义分割 — REPORT（task-50 / Round3 C7）

## 0. 结论（如实）
- **推荐/最终状态**：**B1 实验版候选**（test mIoU_target24 ≥ 0.15）：可作「实验·中等 mIoU」替换页，但 ONNX ~44MB（APK +~40MB）是否接受由 lead 决定；若不可接受则 A（保留 v8）。
- **from-scratch UNetSmall 失败（负面）**：两次配置均塌缩到背景（val target24 首版 .0044→.0006→.0061；重加权 .0064→.0047→.0064）；epoch 3–4 早停；best=epoch1；test **mIoU_target24 0.0048 / all25 0.0308 / acc 0.6357 / bg IoU 0.6549**（仅 tv .079 / dining table .035 有 IoU；其余 0）→ **不发布**。
- **预训练迁移 DeepLabV3-MobileNetV3-Large（torchvision COCO/VOC；backbone frozen；25 类头；9 epochs；320×240；CPU）**：test **mIoU_target24 0.1623 / mIoU_all25 0.1835 / pixel acc 0.6871 / bg IoU 0.6917**（val best ep5 0.1886；val full target24 0.1886 / all25 0.2088）；**中等 mIoU，不是产品级；小/稀有类低**。
- **warehouse UNet 跨域零样本**：target mIoU **0**（标签空间与 24 类不交）；全→bg mIoU25 0.0266（bg IoU 0.6662，acc 0.6662）；二值非 stuff 前景 IoU 0.3094（P 0.346/R 0.743）vs DeepLab 前景 IoU 0.2962（warehouse 通用“非 stuff 前景”IoU 略高但因高召回低精确，且其 24 类 target mIoU=0，不能做类别分割；DeepLab 类别正确 mIoU 0.1623）。**未做 warehouse→home 微调迁移**。

## 关键数字（test 106 图，full-res，ignore 255；真实 COCO val2017）

| 模型 | 训练 | mIoU_target24 | mIoU_all25 | pixel acc | bg IoU | 前景 IoU |
|---|---|---:|---:|---:|---:|---:|
| **DeepLabV3-MobileNet（预训练迁移；推荐候选）** | torchvision COCO/VOC 预训练；backbone frozen；25 类头；9 epochs/320×240；best epoch 5（val 0.1886） | **0.1623** | **0.1835** | **0.6871** | 0.6917 | 0.2962 |
| from-scratch UNetSmall（负面） | 16 epochs 计划；2 次配置均塌缩到背景；epoch 3–4 早停；best=epoch1 | 0.0048 | 0.0308 | 0.6357 | 0.6549 | 0.0255 |
| warehouse UNet 跨域零样本 | Isaac 7 类，label 空间与 home 24 类不交 | 0.0000 | 0.0266（全→bg） | 0.6662 | 0.6662 | 0.3094 |

- **DeepLab val 曲线（val mIoU_target24）**：1:0.1444 → 2:0.1634 → 3:0.1810 → 4:0.1521 → 5:0.1886 → 6:0.1754 → 7:0.1813 → 8:0.1801 → 9:0.1751；best epoch 5 val 0.1886；val full target24 0.1886 / all25 0.2088；test per-frame target24 min/mean/max = 0.0000 / 0.1604 / 0.6337。
- **UNet from-scratch 负面**：两次配置（初始；重加权 bg CE 0.15/target .5–5/Dice 1.0/lr 2.5e-3）val target24 曲线 1:0.0064 → 2:0.0047 → 3:0.0064（首版 1–3 轮 .0044/.0006/.0061）→ 塌缩到背景；epoch 3–4 早停；best.pt=epoch1；test target24 0.0048 / all25 0.0308 / acc 0.6357。**不发布**。
- **warehouse UNet 零样本**：预测分布 {"floor": 0.0723, "wall": 0.1154, "ceiling": 0.0968, "shelf": 0.1177, "pallet": 0.0143, "carton": 0.4641, "other": 0.1194}；target mIoU 0；全→bg mIoU25 0.0266（bg IoU 0.6662）；二值非 stuff 前景 IoU 0.3094（P 0.346/R 0.743）vs DeepLab 前景 IoU 0.2962。
- **逐类 IoU（DeepLab test full）**：
| 类 | IoU | GT 像素 | pred 像素 | test 图数 |
|---|---:|---:|---:|---:|
| chair | **0.1828** | 576,391 | 926,268 | 48 |
| couch | **0.2176** | 741,489 | 836,455 | 21 |
| potted plant | **0.2402** | 196,068 | 267,721 | 19 |
| bed | **0.4067** | 554,225 | 982,926 | 7 |
| dining table | **0.4423** | 2,758,025 | 3,051,184 | 52 |
| toilet | **0.0000** | 78,511 | 45,936 | 3 |
| tv | **0.3729** | 429,228 | 776,963 | 21 |
| laptop | **0.1078** | 110,169 | 261,438 | 13 |
| mouse | **0.0007** | 5,479 | 19,240 | 6 |
| remote | **0.0000** | 69,144 | 0 | 12 |
| keyboard | **0.3009** | 111,159 | 198,233 | 8 |
| cell phone | **0.0149** | 96,102 | 9,658 | 2 |
| microwave | **0.0390** | 47,750 | 113,101 | 7 |
| oven | **0.2132** | 228,150 | 299,367 | 15 |
| toaster | **0.0000** | 2,280 | 0 | 2 |
| sink | **0.2042** | 283,320 | 261,706 | 22 |
| refrigerator | **0.2630** | 816,161 | 388,117 | 13 |
| book | **0.0185** | 110,178 | 92,659 | 22 |
| clock | **0.0000** | 5,317 | 0 | 9 |
| vase | **0.0712** | 18,430 | 24,145 | 13 |
| teddy bear | **0.2726** | 70,955 | 257,503 | 2 |
| bottle | **0.1009** | 208,141 | 83,336 | 32 |
| cup | **0.1671** | 304,531 | 185,150 | 32 |
| bowl | **0.2584** | 363,767 | 501,604 | 24 |
| background | **0.6917** | 16,333,397 | 14,935,657 | — |
- **ONNX（DeepLab）**：`models/home_deeplab_mobilenet.onnx` **44,133,115 B（44.13 MB）**；SHA256 `88decb7f314be93b9a8319f4c123d3dc752de9055420fc59a45688cd00a39792`；opset13；输入 `[1,3,240,320]` float32 RGB（resize 320×240；/255；ImageNet mean [.485,.456,.406]/std [.229,.224,.225]）；输出 `[1,25,240,320]` **softmax**（0..23 目标 + 24 background；无 ignore 255）；`_meta/_labels`、`.pt`。ORT test：target24 **0.1623** / all25 0.1835 / acc 0.6871。
- **OpenCV 4.10 C++ 复算（106 test；host WSL2 2 vCPU）**：target24 **0.1619** / all25 **0.1832** / acc 0.6889 / bg 0.6945；与 PyTorch argmax 一致 **93.29%**（min 68.53%）；**1T 78.0 ms（12.8 FPS；fwd 68.5ms） / 2T 45.2 ms（22.1 FPS；fwd 36.8ms）**；RSS 188600/188544 kB。**未 Android/AVD 实测**（android-build 负责）。
- **数据**：真实 COCO val2017 `instances_val2017.json` segmentation polygons/RLE；与 home_indoor_det 同 699 图/同 split（train 489 / val 104 / test 106）；**0..23 = 24 家居类（同 det 顺序/颜色）**；**24 = background**（未被任何 COCO 标注覆盖：墙/地板/杂物）；**255 = ignore**（crowd + 非目标 COCO 物体；test 15.43%）；background 占 labeled test 66.62%；target 实例 5718、ignore 实例 2668；24 类在所有 split 均有像素；`ann_area_ratio` 中位 1.0581、bbox 内比例 1.0。
- **许可**：DeepLab 预训练 = torchvision `deeplabv3_mobilenet_v3_large` `COCO_WITH_VOC_LABELS_V1` 权重（torchvision BSD-3-Clause；COCO/VOC 数据）；home 微调数据 = COCO val2017 annotations（CC BY 4.0；images Flickr per-image；5 张样例仅 demo）；UNet from-scratch 项目自有；OpenCV Apache-2.0；**无 AGPL**。

## 5. 训练与限制（详见 benchmark.json → summary.limitations）
- **DeepLab 迁移**：torchvision `deeplabv3_mobilenet_v3_large(weights=None, aux_loss=True)`；加载官方 `COCO_WITH_VOC_LABELS_V1` state_dict（21 类 head 形状不匹配的 4 个参数跳过；其余 encoder/ASPP/decoder 加载；backbone 冻结）；替换 classifier/aux 为 25 类；params total 11,030,400 / trainable 8,058,448；`--epochs 9 --batch 8 --lr 1e-3 --size 320 240 --threads 8 --freeze-backbone 1`；loss = CE(weight, ignore255, ls .03) + 0.5 Dice + 0.4 aux CE；AdamW+cosine；增强：crop-scale .82–1/hflip .5/color jitter/noise σ2；train 518.2s；drop_last（避免 batch=1 BN 报错）；best epoch 5。
- **UNet from-scratch**：`UNetSmall base16`（1,205,705 参数）320×240，16 epochs 计划；首版 3 ep 后 val .0061→重启（bg CE .15、target weights .5–5、dice 1.0、lr 2.5e-3）；3 ep 后 .0064 → 按 lead 早停；两次均塌到背景。原因：489 图/24 细类/背景 66.6%/小目标多/320×240/from scratch/仅 3 ep；不是“from-scratch 永远不行”的证明。
- **数据/GT 限制**：COCO val2017 24 类子集（699/5000；同 home_indoor_det 启发式室内筛；可能含零售/展示/储物如 571804 展示柜；未人工确认私宅）；无 person/pets/车辆（ignore 255）；无墙/地板 stuff（background）；多边形 GT 非人工精修；遮挡/边界/小目标噪声；无深度/3D/视频。
- **部署/许可**：DeepLab ONNX 44MB fp32（APK +~40MB；未做 int8/剪枝/量化）；host C++ 已验证（1T/2T 见上）；**未 Android/AVD 实测**（android-build 负责；A/B 决定）；torchvision 预训练 BSD-3；COCO annotations CC BY 4.0；images Flickr per-image；无 AGPL。
- **时间线**：10:10 claim → 10:13 数据 GT 8.1s；10:17–10:27 UNet 两次尝试（塌缩）→ 10:27 早停；10:28 起 DeepLab 9 ep → 10:38 完成 → 评估/ONNX/C++/文档 ~10:45。

## On-device 实测（android-build v9.0.0 / code18，B1 实验版；API35 x86_64 AVD；非 host）

- **构建**：v9.0.0/code18 **B1 实验版（可选、非默认推荐；v8 仍推荐稳定最新）**；入 APK home_deeplab_mobilenet.onnx **44,133,115 B / SHA 88decb7f…39792**（与推荐文件一致）；labels 25 类 / samples 5 张；**from-scratch UNet 4.83MB 未入 APK**（仅 research 
eference_unet_negative/；页面/README 如实写 negative .0048/.0308/.6357/.6549）；旧仓库语义页/资产已从 v9 APK 移除（research warehouse_semantic/ 保留）；v8 家庭检测页保留并回归通过（n=3 同 v8）。
- **AVD 实测（DeepLab；5 张真实 held-out）**：**540502 首 412.6ms**（load 97.5/pre 11.8/**fwd 285.9**/post 17.3；meanConf .708；chair .01%/bed 1.25%/sink 2.45%/refrigerator 1.38%/bg 94.91%）；缓存 **037740 142.0ms**（fwd 112.0；chair 26.68%/potted 9.42%/tv 4.40%/bg 59.50%）、**445658 83.3ms**（fwd 64.9；microwave 4.72%/oven 7.97%/refrigerator 4.44%/bg 82.88%）、**000632 95.3ms**（fwd 77.0；chair 11.18%/couch 18.99%/potted 3.16%/bed 4.16%/tv 1.31%/book 3.24%/bg 57.97%）、**571804 84.8ms**（fwd 71.6；chair 5.87%/bed 8.97%/dining table 19.56%/teddy 4.74%/bowl 7.23%/bg 53.63%）；**PSS 264,833 kB / RSS 353,088 kB**（v8 det 213,530/304,720；UNet 占位 184,898/260,040）；无 FATAL/OOM；**AVD 未对 GT 打分**（mIoU 仍仅 host）；**仅 API35 x86_64 AVD，物理机/arm64 未测**。
- **包/回归**：APK **186,290,022 B**（v8 150,010,443 B → **+36.28MB**，主要 44MB DeepLab ONNX）；bench APK 220,547,505 B；**verification 57/57 PASS**；v7 prior 回归 76 matches/69 inliers/20 KFs/345.2ms、120/120 tracking、on-device 40/40 KFs 29,076V/50,778T/7,936ms auto-open；v8 artifact 冻结 57/57 未改；v9 未改 v6/v7/v8 artifacts。
- **证据**：xunjing/android/artifacts/v9.0.0-home-indoor-seg-experimental/（README_V9_HOME_INDOOR_SEG.md §4、device-run/v90-01..06-seg-*.png、90-session-seg-regression.log、90-meminfo-seg.txt、erification.json 57/57）；截图副本 ndroid_ready/preview/on_device_v9/。
- **口径**：v9 B1 = 可选实验版（页面醒目标「实验版 · 可选 · 非默认推荐；v8 仍推荐稳定最新」；DeepLab 中等 mIoU .1623；44MB/+36MB APK 代价；AVD 实测仅证明推理成功/耗时/内存/无崩溃，不是精度）；**mIoU 仍仅 host 对 GT**。

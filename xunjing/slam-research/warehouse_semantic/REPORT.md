# 仓库数据微调轻量语义分割 — REPORT（task-39 / Stage C）

- 任务：用 task-38 仓库语义/实例 mask 数据集，真实训练轻量分割/检测模型；held-out 评估 pixel mIoU/class IoU（及补充 instance mAP）；导出 Android-ready ONNX（OpenCV 4.10 实测）；与未微调 COCO/OIV7 对比；如实报小数据/合成域差距。
- 目录：`xunjing/slam-research/warehouse_semantic/`（只写此目录；未改 `isaac_semantic`、`semantic_mvp_v3`、`xunjing/android`）。日期 2026-12-28。机器可读：`benchmark.json`。
- 一句话结论：**在 Isaac P0 合成仓库 100 帧（task-38 `data_rl`，RL semantic masks，train70/val15/test15 时序切分）上从零训练 UNetSmall（1.2M 参数，4.8MB），P0 held-out 完整 640×480 test pixel mIoU 0.9385 / acc 0.9788（per-class: floor .986, wall .847, ceiling .983, shelf .946, pallet .897, carton .950, other .961）；ONNX 4.83MB 在 OpenCV 4.10 C++ 可加载/可跑（host 1T 36ms/帧、2T 20ms/帧，RSS ~108MB），C++ 复算 mIoU 0.9358。零样本 COCO/OIV7 在同 test 帧 pixel mIoU 仅 0.012/0.087（COCO 0 检测；OIV7 仅 Shelf/Bookcase→shelf 粗框）。⚠️ 该 0.9385 仅同场景时序 test：同一 checkpoint 在 task-45 新视角 seqC mIoU 0.7277、seqD 反向 0.5352、新布局/外观 OOD 0.4836（§4.1；lead 评测）；不能宣称真实仓库/新视角/新布局泛化；未在物理真机验证（仅 android-build API35 AVD），未训练实例头/YOLO-seg（task-44 已补 YOLOv8n 检测，对象 AP50 0.962→seqC .830/seqD .758/OOD .605）。**

---

## 1. 数据（task-38，真实交付，未手画）

| 项 | 值 |
|---|---|
| 主数据 | `isaac_semantic/data_rl/`（**RL 主版本**）：Isaac Sim 6.2 RTX Replicator `semantic_segmentation` + `instance_segmentation` annotator；semantic mask **纯 RL**；instance mask = RL + **0.473% 几何 gap-fill**（RL instance 通道在 76/100 帧有背景缺口；仅影响 instance，不影响 semantic 训练/评估） |
| 帧/相机 | 100 帧 cam0，640×480，P0 原 RGB（`images/cam0` 与 P0 原图逐字节一致）；无 cam1、无增强序列 |
| 类别（7） | 0 floor 地面、1 wall 墙、2 ceiling 天花板、3 shelf 货架、4 pallet 托盘、5 carton 纸箱、6 other 其他（门/吊牌/灯板/robot rig 等）；颜色见 labels.json（floor #8C7B6B, wall #5B7DB1, ceiling #B8C4D0, shelf #E08A2E, pallet #9C6B3C, carton #F2D16B, other #A78BFA） |
| 覆盖 | labeled 30,676,481 / 30,720,000 = **99.858%**；ignore 255 = 43,519 px（0.142%，P0 GT depth 无效带） |
| 类占比（labeled） | floor 22.6%、wall 4.1%、ceiling 19.4%、shelf 20.6%、pallet 1.38%、carton 24.7%、other 7.3% |
| split | **train 70 = 0–69 / val 15 = 70–84 / test 15 = 85–99**（时序、互斥；同场景同轨迹 → 偏易） |
| 校验 | task-38 `data_rl/validation_report.json` 9/9 PASS；semantic↔instance 0 mismatch；boxes2d 9567/9567 精确；mask 边界 RGB Sobel 3.85× 全图（独立对齐佐证） |
| 交叉验证 | RL vs 几何 fallback（`data/`）semantic 一致 **99.92098%**；我们另写独立几何 z-buffer fallback（`scripts/make_fallback_masks.py`，基于 `scene.usda` 463 Cube + P0 poses + K + depth 校验 99.97%<2cm）与 data_rl 全 100 帧一致 **99.9861%**（min 99.138%）、与 data/ 一致 99.9085% → 标注几何可靠 |
| 来源限制 | 合成（Isaac Sim）单场景；非人工/实拍标注；RL 渲染与 P0 RGB 有 1.1–1.5/255 重渲染差异（训练用 P0 原图；RL RGB 仅审计）；无真实仓库照片 |

> 我们的 `data_fallback/` 仅用于独立交叉验证，**不用于主模型训练**；主模型用 `data_rl`。所有 `results/unet_small_rl/*` 均 `--data-root isaac_semantic/data_rl`；未混用目录。

## 2. 模型与训练（真实 CPU 训练，非冻结/非线性探针）

- **架构**：`UNetSmall`（`src/models.py`）：4 级 conv-bn-relu encoder（base 16 → 32/64/128→ bottleneck 128）+ bilinear upsample + concat decoder + 1×1 head → **1,205,399 参数 / 4.82 MB fp32**；所有 op 为 Conv/BN/ReLU/MaxPool2d/Upsample/Concat/Softmax（OpenCV DNN 兼容）。**from scratch，无外部预训练权重**。
- **输入/输出**：RGB → resize 320×240 bilinear → /255 → ImageNet mean [0.485,0.456,0.406] / std [0.229,0.224,0.225] → NCHW；输出 [1,7,240,320] logits（导出版含 softmax）。
- **损失**：CE（class weight = `1/sqrt(freq)` 归一化、clip .25–4；实际 floor .56, wall 1.30, ceiling .60, shelf .60, pallet 2.40, carton .52, other 1.02；label_smoothing .03；ignore_index 255）+ 0.5 × soft multiclass Dice（按 batch 内出现类平均）。
- **优化**：AdamW lr 2e-3 / wd 1e-4；cosine to 1e-4；batch 8；**28 epochs**；grad clip 2.0；`torch.manual_seed(20261228)`；torch 2.16.0+cpu（Windows，CPU 8 threads；无 CUDA）。
- **增强（仅训练，在线）**：随机 scale-crop 0.82–1.0、hflip p=0.5、Brightness/Contrast/Color ±~18%、Gaussian noise σ=2（0–255 尺度）、resize 到 320×240；验证/测试仅 resize。
- **训练耗时**：**283.0 s**（28 epochs，约 10.1 s/epoch，含每 epoch val 评估与 best.pt 保存）。候选 base24/384×288 的早期运行因本机内存压力在 ~epoch 8 后 OOM 中止（未使用；未保存最终权重）；最终 base16/320×240 完整跑完（OOM 问题用缩小模型/输入 + 每 epoch 存 best.pt 规避）。**不隐瞒该失败尝试**。
- **模型选择**：只用 val (70–84) 选 best（best epoch 28，val mIoU 0.9318 resized / full 0.9432）；test 仅最终报告，不参与调参。
- 为什么不是 YOLOv8n-seg/实例头：时间盒内优先保证一个**真实训练、真实 held-out 像素指标、OpenCV 可跑**的轻量分割模型；YOLO-seg/实例 mAP 未做（task-38 已提供 YOLO det/seg 标签，可后续训练）；derived instance mAP 仅作补充（§5）。

## 3. Held-out 结果（test 85–99，15 帧）

**主指标（完整 640×480，概率双线性上采样后 argmax）**：pixel **mIoU 0.9385**、pixel **acc 0.9788**；resized 320×240：mIoU 0.9310。val full 0.9432。逐帧 test mIoU 0.9379–0.9394（相邻帧高度相似）。

| 类 | IoU (full test) | test GT 像素 | 主要混淆（混淆矩阵行=GT） |
|---|---:|---:|---|
| floor | **0.9861** | 1,044,171 | 少量 → pallet 5304 / shelf 4590 / carton 966 |
| wall | **0.8468** | 182,372 | → shelf 10759、carton 4852、other 3971、shelf 边界/低纹理 |
| ceiling | **0.9834** | 833,327 | → other 4652、carton 1576 |
| shelf | **0.9458** | 1,065,739 | → carton 19429、wall 10759、floor 2645 |
| pallet | **0.8966** | 81,763 | → carton 291、floor 242 |
| carton | **0.9498** | 1,022,567 | → shelf 15552、wall 4255、pallet 3530、ceiling 1186 |
| other | **0.9608** | 391,011 | → ceiling 4042、wall 2746 |

- 最低 IoU：**wall 0.847**（低纹理灰墙与货架/纸箱边界、other 栏杆/门）；`pallet` 1.38% 像素仍 0.897；其余 ≥0.946。错误集中在 1–2px 边界、细货架梁、小纸箱、遮挡边（见 `figures/contact_sheet.jpg` 误差图）。
- 图：`results/unet_small_rl/figures/{contact_sheet.jpg, confusion_matrix.png, per_class_iou.png, training_curve.png}`。训练曲线：val mIoU 快速升至 epoch 8 ~0.866、epoch 18 ~0.924、最终 0.9318（见 history）。

**OR 与 OpenCV 三路径一致性**（同一 ckpt / ONNX）：
| 路径 | test full mIoU | acc | 与 PyTorch argmax 一致 | host 延迟/RSS |
|---|---:|---:|---:|---|
| PyTorch CPU（320×240，8 线程） | 0.9385 | 0.9788 | — | 28.0 ms/帧（模型 forward） |
| ONNX Runtime（CPU） | 0.9372 | 0.9786 | — | 1.27 s/15 帧（含读图/上采样；非基准） |
| **OpenCV 4.10 DNN C++（1T）** | **0.9358** | 0.9778 | **99.08%** | **36.1 ms/帧**（含预处理+forward+上采样+argmax+着色；forward-only **30.6 ms**）；RSS **110,980 KB ≈108.4 MiB**；2T：**20.2 ms/帧**（forward 21.8ms；RSS 111,028 KB） |
| OpenCV 4.10 DNN C++（2T） | —（同 1T C++ 输出） | — | — | 20.2 ms/帧、49.5 FPS（2T） |
小差异来源：PyTorch/PIL 与 OpenCV 的 resize/双线性实现差异（argmax 99.08% 相同 → 0.9% 像素、多集中在边界）；指标均以同一 GT 重算。ONNX 静态 [1,3,240,320]、opset 13；`onnxslim` 后 4,832,612 B。**host WSL2 2vCPU 数字不是手机 FPS**。

**训练数据标签版本鲁棒性**（`results/cross_label_eval.json`）：RL-mask 训练的模型在 fallback GT 上 mIoU **0.9411**；fallback-mask 训练的模型在 RL GT 上 **0.9382**、在其自身 fallback GT 上 0.9414（`results/unet_small`）。两者差距 <0.3 个点，符合标签 99.92% 一致。主结果用 RL 数据训练模型。

## 4. 与未微调模型对比（同 test 15 帧，data_rl GT）

| 方法 | 原始检测/输出 | 映射到仓库 7 类 | pixel mIoU | pixel acc | 备注 |
|---|---|---|---:|---:|---|
| **UNet 微调（本任务）** | 7 类逐像素 | 直接 | **0.9385** | **0.9788** | 合成同场景；主结果 |
| OIV7-416 零样本（conf .25, all 601） | 60 框：Shelf 30、Bookcase 15、Building 15 | Shelf/Bookcase→shelf（45 框）；其余无等价类 | **0.0869** | 0.3095 | 仅 shelf IoU **0.3143**；other .2944（uncovered 默认）；floor/wall/ceiling/pallet/carton 0 |
| COCO-320 零样本（conf .35） | **0 检测** | 无 COCO 类可映射 → 无预测 | **0.0121** | 0.0850 | 0.012 仅来自“未覆盖→other”默认；**有效物体预测 0** |

- 零样本失败原因：COCO-80 没有 floor/wall/ceiling/shelf/pallet/carton 类；OIV7 只有 Shelf/Bookcase 泛化到货架的粗框（每帧 3–4 个大框，覆盖不到 floor/wall/ceiling/pallet/carton/other；`Building` 未映射）。未微调模型**不能**做仓库 7 类像素分割；微调带来 +0.85 mIoU（合成域）。
- 零样本 contact sheet：`results/zeroshot/contact_sheet.jpg`；检测 JSON/日志在 `results/zeroshot/`。

**补充：derived instance / 检测 AP50**（`results/instance_metrics.json`；非检测器；仅对象类 shelf/pallet/carton/other；≥64px；IoU .5；greedy all-point AP）：
- 分割→连通域→框：**mAP50 0.422**：shelf **0.200**（TP30/FP0/FN120；shelf 区域常合并）、pallet **1.000**（TP60/60；小 n）、carton **0.083**（TP165/FP345/FN735；相邻纸箱粘连/合并）、other **0.405**（TP45/FP60/FN45）。
- 零样本 OIV7-416 映射框：**mAP50 0.0417**（shelf 0.1667；其余 0）。COCO 无框。
- 结论：主指标是 pixel mIoU；**不是实例/检测模型**；derived mAP 只作为“mask 是否能定位对象”的补充，不应当作为检测性能对外宣称。若需实例 mAP，应训练 YOLOv8n-seg（task-38 已有 labels_yolo_seg）→ 未做。

## 4.1 泛化：同 checkpoint 在**新视角/新布局/OOD 大幅下降**（task-45 数据；训练时未见过）

**这是本报告最重要的限制**：§3/§4 的 **0.9385 只是同场景时序 test（P0，85–99）**；UNet 只用 `data_rl`（P0 时空邻近轨迹）训练，**未见过** task-45 的 `data_multi`（新轨迹）与 `data_multi_ood`（新布局+换色+更亮）。同一 `results/unet_small_rl/best.pt` 的评估由 lead 执行并写入 `results/generalization/eval_unet_rl_on_multi_ood.json`（本项目目录内；semantic-dev 核读；protocol：full 640×480、ignore 255、无 TTA；`data_multi` 的 semantic GT=RL annotator；`data_multi_ood` semantic=RL，40 帧，仅 test；`data_multi`/OOD 的 instance=几何 fallback（hybrid），不用于 semantic 评估；`data_multi` 4 序列：train 160 seqA/B、val 60 seqC 近景、test 70 seqD 反向；均**未训练**）。

| 数据集（帧数） | **UNet（本任务）pixel mIoU / acc** | 4c YOLO（task-44，同 data_rl 训练）对象 AP50 / AP50:95 | 7c YOLO 对象 AP50 / 7 类 AP50 |
|---|---:|---:|---:|
| **P0 test（15，时序 held-out；原主结果）** | **0.9385 / 0.9788** | **0.9622 / 0.7425** | **0.9557 / 0.9709** |
| data_multi val = seqC closeup（60） | **0.7277 / 0.8650** | 0.8302 / 0.5701 | 0.8130 / 0.7870 |
| data_multi test = seqD reverse（70） | **0.5352 / 0.5773** | 0.7584 / 0.4688 | 0.7600 / 0.7915 |
| seqD reverse-core（40） | —（未单独评） | 0.7673 / 0.4781 | 0.7773 / 0.8367 |
| **data_multi_ood 新布局/换色/更亮（40）** | **0.4836 / 0.7065** | **0.6046 / 0.4186** | **0.5943 / 0.6256** |

**UNet 逐类 IoU（lead eval）**：seqC — floor .821、wall **.525**、ceiling .892、shelf .754、pallet .543、carton .730、other .828；seqD — floor .392、**wall .0688**、ceiling .594、shelf .779、pallet .506、carton .808、other .600；OOD — floor .805、**wall .122**、ceiling .598、shelf .576、**pallet .090**、carton .530、other .665。→ 反向视角 wall/floor 近乎失效（wall .069）；新布局 OOD 墙/托盘/货架/纸箱大幅下降。
**降幅**：UNet mIoU .9385 → .7277（seqC，**−21.1pt / −22.5% rel**）→ **.5352（seqD，−40.3pt / −43.0% rel）** → **.4836（OOD，−45.5pt / −48.5% rel）**；4c YOLO 对象 AP50 .9622 → .8302 / .7584 / .6046（−13.2 / −20.4 / −35.8pt）；7c all7 .9709 → .7870 / .7915 / .6256（−18.4 / −17.9 / −34.5pt）。
**结论/口径**：① 原 **0.9385 仅同场景时序 P0 test**；新视角/新布局**大幅下降**（UNet mIoU 0.73/0.54/0.48；YOLO 对象 AP50 0.83/0.76/0.60）；**绝不能**用 0.9385 或 0.96 代表真实仓库/新视角/新布局精度。② 两模型、两任务同向下降，互相佐证合成域过拟合/域间隙。③ **v6 页面当前文案只写“同场景后续帧偏乐观”**；建议补“新视角/OOD 已测大幅下降（mIoU 0.73/0.54/0.48）”。④ 需要在真实仓库/新视角数据上重新训练与验证（未做）。

## 5. 耗时/内存/Android

- 训练：283 s（CPU 8 线程；1.2M 参数、320×240、batch8、28 epochs；~10.1 s/epoch）。评估（test full + val full + preds）：约十几秒。
- 推理 host（**OpenCV 4.10.0 C++**，完整 320×240→640×480 后处理）：1T 36.1 ms/帧（27.7 FPS）；2T 20.2 ms/帧（49.5 FPS）；forward-only 30.6/21.8 ms；RSS ~108 MB；模型 4.83 MB。
- **On-device（android-build v6.0.0/code15，API35 x86_64 AVD；非 host）**：已集成到“更多 → 仓库语义识别（Isaac 微调）”；JNI + OpenCV 4.10 DNN CPU 按本模型预处理/概率上采样/argmax；模型 asset 同 SHA `cad73939…`。3 张 held-out test：**085 首次 294.2ms**（model load 148.4 / pre 4.8 / **fwd 127.9** / post 13.1）；缓存后 **092 58.0ms**（pre 1.2/fwd 53.8/post 2.9）、**099 49.6ms**（0.7/45.1/3.8）；页面 **PSS 187,781 kB / RSS 284,804 kB**；mean_conf 0.897。**AVD 上仅显示预测/占比/耗时，未对 GT 打分**；**仅 API35 x86_64 AVD bench，物理机/arm64 未测**；**on-device mesh 语义/投影投票未做**（仅 2D 像素分割；未套 v4 overlay）。证据：`xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/device-run/{v60-02,03,04*-warehouse*.png,v60-session-slamv2.log,v60-logcat-slamv2.txt,v60-meminfo-warehouse.txt}`、`README_V6_SEMANTIC_NEARFIELD.md §2`；截图副本 `android_ready/preview/on_device/`。**AVD 缓存后 50–58ms 高于 host 1T 36ms（预期：模拟器/Java/JNI/图片拷贝开销）；不代表物理手机。**
- 模型 4.8MB 适合放 assets；android-build 已按“可选独立 2D 实验模式”集成（默认不替代 OIV7/COCO 主链路）。
- ANDROID-ready：`models/warehouse_unet_small.onnx` + `_meta/_labels` + `warehouse_unet_small.pt` + `src/seg_onnx_cli.cpp` + `INTEGRATION.md` + 预览；均已复制到 `android_ready/`。**未改 Android 代码**。

## 6. 限制与诚实声明（重点）

1. **合成单场景小数据**：仅 Isaac P0 100 帧、同一 6-bay 直 aisle、同一相机轨迹；train/val/test 为**时序相邻帧**（test 85–99 与 train 0–69 同一场景，仅视角略进退）→ held-out mIoU 0.938 **偏乐观**；**不能**宣称真实仓库/新视角/新布局泛化。无真实照片、无 cam1、无增强序列、无跨场景测试。
2. **标签来源**：data_rl semantic = Isaac Sim RTX RL annotator（非人工/实拍；instance 0.473% gap-fill 不影响 semantic）；几何 fallback 与 RL 99.92% 一致、独立实现 99.986% 一致；无人工复核。P0 原 RGB 与 RL 重渲染 RGB 差 ~1.1–1.5/255（训练用 P0 原图）。
3. **类别/任务范围**：7 类（floor/wall/ceiling 是 stuff 大区域；other 混门/吊牌/灯板/rig；object 类 shelf/pallet/carton）。不是通用目标检测/实例分割；**未训练实例头/YOLO-seg**；derived instance mAP 仅补充（carton 0.083、shelf 0.20 表明 mask 连通域不能替代实例检测）；零样本 COCO/OIV7 对比仅是“未微调没有仓库类能力”的证明，不是同架构检测对比。
4. **误差**：wall IoU .847 最低（低纹理墙 ↔ 货架/纸箱边界/遮挡）；细梁、小 carton、1–2px 边界错误；pallet 样本少 (1.38%)；不均衡权重缓解但未完全解决。无 TTA/多 seed/超参搜索/模型集成/置信度校准（max prob 不能当可靠概率）。
5. **优化/部署未做**：无量化/剪枝/NCNN/TFLite；ONNX fp32 4.83MB；**host OpenCV 4.10 C++ 与 android-build API35 x86_64 AVD on-device 均已实测（AVD 首帧 294ms 含 load、缓存后 50–58ms、PSS ~188MB；物理机/arm64 未测）**；on-device mesh 语义/投影投票未做；未与 TSDF/稠密语义融合（task-33 语义是独立资产；本模型若用于 mesh 需重新投影投票，未做）。**跨视角/OOD 未重训/微调**（§4.1 为该 checkpoint 的零样本泛化评估；data_multi train 160 帧可用于后续训练，未做）。
6. **训练环境**：torch 2.16+cpu、Windows、无 CUDA；更早 base24/384×288 尝试因内存压力 OOM（epoch 8 后，未采用）；最终 base16/320×240 28 epochs 完成；无预训练权重（from scratch）。训练数据仅 70 帧 → 方差大；单 seed。
7. **泛化路线**：要用到真实仓库/手机，需：采真实仓库多场景多光照数据 → 人工/半自动标注（可用本模型 + task-38 流程预标）→ 跨场景 split 重新训练/评估 → 真机测延迟/内存 → 可选 YOLO-seg/实例头、量化。**已实测同 checkpoint 在新视角/OOD 大幅下降（§4.1；data_multi train 160 帧可先用于联合训练，未做）**。当前模型只能作为合成域基线/预训练起点/数据管线验证，不能当“产品级真实精度”。

## 7. 产物（`warehouse_semantic/`）与复现

- 模型：`models/warehouse_unet_small.onnx`（4,832,612 B；SHA `cad73939…`；meta 有全 SHA/opset/shapes/ORT 验证）、`warehouse_unet_small.pt`、`warehouse_unet_small_meta.json`、`warehouse_unet_small_labels.json`；geomfallback 版 `models/warehouse_unet_small_geomfallback.{onnx,pt,meta,labels}`。
- 训练/评估：`results/unet_small_rl/{best.pt,history.json,metrics.json,test_predictions.npz,figures/}`；`results/unet_small/*`（geom fallback 版）；`results/zeroshot/*`；`results/instance_metrics.json`、`instance_metrics_fallback.json`；`results/cpp_eval.json`、`cpp_eval_fallback.json`、`cpp_rl_t1/t2`、`cpp_fallback_t1/t2`；`results/cross_label_eval.json`、`independent_fallback_crosscheck.json`；`results/train_unet_small_rl.log`、`train_unet_small.log`。
- 代码：`scripts/{train_seg,eval_ckpt,export_onnx,visualize_results,evaluate_zeroshot,derived_instance_eval,cpp_eval_compare,make_fallback_masks,assemble_benchmark}.py`、`run_cpp_verify*.sh`、`run_zeroshot_dets.sh`、`build_host.sh`；`src/{models,dataset}.py`、`src/seg_onnx_cli.cpp`；`build/seg_onnx_cli`。
- 数据：`isaac_semantic/data_rl/`（task-38 主版本，只读）；`data_fallback/`（自建独立几何 fallback，交叉验证用，不用于训练）；`work/test_imgs/`（15 张 test 图，C++ 验证）。
- 复现命令见 README §6；评估/训练日志与数值均可复核。

## 8. 结论

- 真实完成：task-38 RL 标注数据 → 真实 CPU 训练（28 epochs，1.2M UNet）→ P0 时序 held-out 15 帧 pixel mIoU **0.9385** / acc **0.9788** / 7 类 per-class IoU（0.847–0.986）→ ONNX 4.83MB → ONNX Runtime 0.9372 / OpenCV 4.10 C++ 0.9358（1T 36.1ms、2T 20.2ms、RSS 108MB）→ 与零样本 COCO 0.0121 / OIV7 0.0869 对比 → derived instance mAP 0.422（补充）→ Android-ready 文件/集成文档/文案；task-44 补 YOLOv8n 检测（对象 AP50 0.962）并在新视角/OOD 同步验证下降（§4.1）。
- 必须同时说：**合成单场景、100 帧、时序 split、from scratch；0.9385 只是同场景时序 test，新视角 seqC mIoU .728 / seqD .535 / 新布局 OOD .484（YOLO 对象 AP50 .830/.758/.605）大幅下降，不是真实仓库/新视角/新布局精度；无物理真机/arm64 实测（仅 android-build API35 x86_64 AVD on-device 验证）；无实例头（task-44 已补 YOLOv8n 检测）、无量化、无跨视角重训。** 对用户/产品：Stage C 的“仓库数据微调”已从零跑通并产出可见、可测、可部署（ONNX/OpenCV 兼容）的候选模型（已集成到 v6.0.0 AVD 实验页，缓存后 50–58ms）；真正上真实仓库前需要真实数据微调与跨场景验证、物理真机测试。

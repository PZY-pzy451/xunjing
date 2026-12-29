# warehouse_semantic — 仓库数据微调轻量语义分割（task-39 / Stage C 产品级）

在 **Isaac Sim P0 合成仓库数据**（task-38 `isaac_semantic/data_rl`，100 帧 640×480 cam0，7 类真实 RL semantic mask）上**真实训练轻量 UNet 分割**（从零，1.2M 参数），held-out 评估 pixel mIoU/class IoU，导出 **Android-ready ONNX** 并用 OpenCV 4.10 C++ 实测；与未微调 COCO/OIV7 零样本对比；如实报告小数据/合成域限制。

> 机器可读：**[benchmark.json](benchmark.json)** · 详细：[REPORT.md](REPORT.md) · Android：[INTEGRATION.md](INTEGRATION.md) · 模型/权重：`models/` · Android 复制版：`android_ready/`
> 只写 `warehouse_semantic/`；读 `isaac_semantic/`、`semantic_mvp_v3/`、`xunjing/android`（未改）。

## 1. 主结果（真实训练 + held-out test；合成单场景，别外推）

**数据（task-38）**：`isaac_semantic/data_rl/`（主版本）— Isaac 6.2 RTX `semantic_segmentation` + `instance_segmentation` annotator（**RL 标注**；instance 有 0.473% 几何 gap-fill，语义 mask 为纯 RL）；100 帧 cam0（P0 原 RGB，640×480）；7 类：`floor/wall/ceiling/shelf/pallet/carton/other`；**时序划分 train 70 (0–69) / val 15 (70–84) / test 15 (85–99)**，无增强、无 cam1、单场景。未用几何 fallback 版本训练主模型（`data/` 用于交叉验证：RL vs fallback semantic 一致 **99.921%**；我们另写独立几何 z-buffer fallback 与 `data_rl` 一致 **99.986%**）。

**模型**：`UNetSmall`（from scratch；base 16；**1,205,399 参数 / 4.82 MB fp32**）；输入 RGB 320×240；CE（类别加权）+ 0.5·Dice；AdamW lr 2e-3 + cosine；batch 8；28 epochs；augment：随机 crop-scale(0.82–1)、hflip 0.5、颜色抖动、Gaussian noise；host CPU 训练 **283 s**（Windows，8 线程；更早的 base24/384×288 尝试因机器内存压力 OOM 中止、不采用；最终配置稳定完成，best epoch 28）。

| 指标（held-out test 15 帧，完整 640×480 评估） | 值 |
|---|---:|
| **pixel mIoU（7 类）** | **0.9385**（resized 320×240 评估：0.9310） |
| pixel accuracy | **0.9788** |
| val（70–84）full mIoU | 0.9432（resized 0.9318） |
| per-class IoU（full test） | floor **0.9861**、wall **0.8468**、ceiling **0.9834**、shelf **0.9458**、pallet **0.8966**、carton **0.9498**、other **0.9608** |
| per-frame test mIoU 范围 | 0.9379–0.9394（15 帧非常一致 — 同场景相邻帧，**偏乐观**） |
| torch CPU 延迟（320×240，8 线程） | 28.0 ms/帧 |
| **ONNX** `models/warehouse_unet_small.onnx` | **4,832,612 B**；opset 13；输入 `images` [1,3,240,320]；输出 `probs` [1,7,240,320] softmax；SHA256 见 meta/SHA256SUMS |
| ONNX Runtime 验证（test） | mIoU **0.9372**，acc 0.9786 |
| **OpenCV 4.10 DNN C++ 验证**（15 测试帧，含预处理+forward+概率上采样+argmax+着色） | **mIoU 0.9358**，acc 0.9778；与 PyTorch argmax 一致 **99.08%** |
| OpenCV 4.10 host 延迟/RSS | **1T 36.1 ms/帧（27.7 FPS；forward-only 30.6 ms）**；**2T 20.2 ms/帧（49.5 FPS；forward 21.8 ms）**；RSS **~108 MB** |

**On-device 实测（android-build，v6.0.0 / code15，API35 x86_64 AVD；非 host 回放）**：已集成到 `更多 → 仓库语义识别（Isaac 微调）`（JNI + OpenCV 4.10 DNN CPU，按本模型预处理/概率上采样/argmax；模型 asset 4,832,612 B 同 SHA）。3 张 held-out test 实测：**085 首次 294.2 ms**（模型加载 148.4 / 前处理 4.8 / **fwd 127.9** / 后处理 13.1）；模型缓存后 **092 58.0 ms**（前处理 1.2 / fwd 53.8 / 后处理 2.9）、**099 49.6 ms**（0.7 / 45.1 / 3.8）；页面 PSS **187,781 kB**、RSS **284,804 kB**；mean_conf 0.897。**真机/AVD 上没有 GT 打分**（仅预测/占比/耗时）；**仅 API35 x86_64 AVD bench，物理机/arm64 未测**；**未做 on-device mesh 语义/投影投票**；**未改 v4 overlay/xlabels**。证据：`xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/device-run/`（`v60-02/03/04*.png`、`v60-session-slamv2.log`、`v60-logcat-slamv2.txt`、`v60-meminfo-warehouse.txt`、`README_V6_SEMANTIC_NEARFIELD.md §2`）；截图副本在 `android_ready/preview/on_device/`。

### 1.1 泛化：同 checkpoint 在**新视角/新布局（task-45 data_multi / data_multi_ood）大幅下降**（务必与 0.9385 一起读）

**0.9385 只是同场景时序 test（P0，85–99）**；模型训练时**从未见过** task-45 新视角/OOD 数据。lead 用我们的 `best.pt` 在 task-45 上评估（文件 `results/generalization/eval_unet_rl_on_multi_ood.json`；protocol：full 640×480、ignore 255、无 TTA；`data_multi` semantic GT=RL annotator；`data_multi_ood` 40 帧新布局+换色+更亮，semantic=RL；instance 均为几何 fallback 的 hybrid，不影响 semantic 评估）：

| 数据集（帧数） | **UNet 本模型：pixel mIoU / acc** | 4c YOLO 检测（task-44，同 data_rl 训练）：对象 AP50 / AP50:95 | 7c YOLO（对象 AP50 / 7 类 AP50） |
|---|---:|---:|---:|
| **P0 test（15，时序 held-out，原主结果）** | **0.9385 / 0.9788** | **0.9622 / 0.7425** | **0.9557 / 0.9709** |
| data_multi val = seqC 近景（60） | **0.7277 / 0.8650** | 0.8302 / 0.5701 | 0.8130 / 0.7870 |
| data_multi test = seqD 反向看 −X（70） | **0.5352 / 0.5773** | 0.7584 / 0.4688 | 0.7600 / 0.7915 |
| seqD reverse-core（40） | —（lead 未单独评） | 0.7673 / 0.4781 | 0.7773 / 0.8367 |
| **data_multi_ood 新布局+换色+更亮（40）** | **0.4836 / 0.7065** | **0.6046 / 0.4186** | **0.5943 / 0.6256** |

- UNet 逐类 IoU：seqC wall **.525**、pallet .543、shelf .754、carton .730、other .828、floor .821、ceiling .892；seqD **wall .0688**、floor .392、ceiling .594、shelf .779、pallet .506、carton .808、other .600；OOD **wall .122**、**pallet .090**、shelf .576、carton .530、other .665、floor .805、ceiling .598。→ **反向视角 wall/floor 近乎失效；新布局 OOD 墙/托盘/货架/纸箱大幅下降**。
- 对比：UNet mIoU 从 .9385 → .7277（seqC，−21.1pt）→ **.5352（seqD，−40.3pt）** → **.4836（OOD，−45.5pt）**；4c YOLO 对象 AP50 从 .9622 → .8302 / .7584 / .6046（−13.2 / −20.4 / −35.8pt）。**两模型、两任务都证明 P0 时序 test 严重偏乐观**；原 0.9385、0.96 检测均**不能**代表真实仓库/新视角/新布局精度。详见 REPORT §4.1；YOLO 细节在 `../warehouse_det/REPORT.md`。

**对比（同 test 15 帧，像素级）**：
| 方法 | 说明 | pixel mIoU | pixel acc | 备注 |
|---|---|---:|---:|---|
| **UNet 微调（本任务，RL masks）** | 7 类像素分割 | **0.9385** | **0.9788** | 合成同场景；主结果 |
| UNet 微调（几何 fallback masks） | 同结构/同配置；`data/` 训练 | 0.9414 on fallback GT；**0.9382 on RL GT** | 0.9794 | 标签版本鲁棒性；归档 `*_geomfallback.*` |
| OIV7-416 零样本 | COCO→warehouse 保守映射（Shelf/Bookcase→shelf 45 框；其余 0） | **0.0869** | 0.3095 | 60 框：Shelf30/Bookcase15/Building15；shelf IoU .314；未微调 |
| COCO-320 零样本 | 无仓库类可映射；15 帧 **0 检测** | **0.0121** | 0.0850 | 只有 uncovered→other 的 trivial IoU .085；未微调 |

（零样本“未覆盖像素→other”的默认让 other IoU≈.294 有虚高；floor/wall/ceiling/shelf/pallet/carton 除 shelf .314 外全为 0。COCO 零样本 mIoU 0.012 完全由该默认产生，**有效检测为 0**。）

**补充：实例/检测级指标（非本分割模型专长；仅补充，不作主结论）**
- 从预测 semantic mask 的连通域导出对象类框（shelf/pallet/carton/other，≥64px，mean prob 作 score）vs GT boxes2d（pixel_count≥64，IoU≥0.5，AP50）：**mAP50 0.422**（shelf 0.20 [TP30/FP0/FN120]、pallet 1.00 [60/60]、carton 0.083 [TP165/FP345/FN735]、other 0.405）；**这不是实例分割检测器**，cartons 相邻粘连/合并、shelf 区域合并导致 AP 低；仅证明 mask 含可用的对象定位信息。
- 零样本 OIV7-416 映射框 vs GT boxes：mAP50 **0.0417**（仅 shelf 0.167）；COCO 无框。
- 本模型未训练实例头/检测头；若需真实实例 mAP，应训练 YOLOv8n-seg/YOLO11-seg（task-38 已提供 YOLO det/seg 标签）；本次时间盒未做（如实）。

![contact](results/unet_small_rl/figures/contact_sheet.jpg)
![confusion](results/unet_small_rl/figures/confusion_matrix.png)

## 2. 训练/评估方法（简要；详见 REPORT）

- **数据**：`isaac_semantic/data_rl`（100 帧；7 类；`ignore_index=255` ≈0.14% 无效深度带）；train/val/test 由 `split.json` 时序切分；**没有跨场景/跨相机/真实照片**。
- **模型**：`UNetSmall`（4 级 encoder-decoder，base 16，1.2M 参数；仅 Conv/BN/ReLU/MaxPool/Upsample/Concat/Softmax → OpenCV DNN 兼容）；导出包 softmax。
- **损失/训练**：类别权重（`1/sqrt(freq)` 归一化、clip .25–4）：floor .56, wall 1.30, ceiling .60, shelf .60, pallet 2.40, carton .52, other 1.02；CE(weight, label_smoothing .03, ignore 255) + 0.5·soft multiclass Dice；AdamW 2e-3/wd1e-4；cosine；batch 8；28 epochs；augment（训练集在线）：随机 scale-crop 0.82–1.0、hflip .5、亮度/对比度/饱和 ±~18%、Gaussian noise σ=2；验证/测试只 resize。
- **评估**：Argmax 在 320×240；full-res 评估为**概率双线性上采样到 640×480 后 argmax**；pixel mIoU 只对 GT 出现类求平均（7 类全出现）；忽略 255；混淆矩阵/类 IoU/逐帧；PyTorch/ORT/OpenCV C++ 三路径交叉验证。
- **开放项**：仅 28 epochs、单 seed、无超参搜索、无 test-time augmentation、无 cross-validation folds；未训练 YOLOv8n-seg/实例头。

## 3. 交付文件

```
warehouse_semantic/
├── README.md / REPORT.md / INTEGRATION.md / benchmark.json / metrics.json（主结果摘要）
├── models/  warehouse_unet_small.onnx (PRIMARY, 4.83MB) + _meta/_labels + .pt;
│            warehouse_unet_small_geomfallback.onnx/.pt/_meta/_labels（几何 fallback masks 训练，对照）
├── android_ready/  ONNX + labels + meta + .pt + seg_onnx_cli.cpp + INTEGRATION.md + preview/ + SHA256SUMS.txt
├── results/unet_small_rl/  best.pt, history.json, metrics.json, test_predictions.npz, figures/{contact_sheet.jpg,confusion_matrix.png,per_class_iou.png,training_curve.png}
├── results/unet_small/     几何 fallback 训练版（metrics/preds/figures；对照）
├── results/zeroshot/       metrics.json（COCO/OIV7 零样本）、det_*.json、contact_sheet.jpg
├── results/instance_metrics.json（derived 实例 + zero-shot mAP）、instance_metrics_fallback.json
├── results/cpp_eval.json、cpp_eval_fallback.json、cpp_rl_t1/t2、cpp_fallback_t1/t2（OpenCV 4.10 C++ 实测/输出）
├── results/cross_label_eval.json（RL↔fallback 标签版本交叉评估）、independent_fallback_crosscheck.json
├── results/train_unet_small_rl.log、train_unet_small.log、benchmark.json
├── scripts/ train_seg.py、eval_ckpt.py、export_onnx.py、visualize_results.py、evaluate_zeroshot.py、
│           derived_instance_eval.py、cpp_eval_compare.py、run_cpp_verify*.sh、run_zeroshot_dets.sh、build_host.sh、make_fallback_masks.py、assemble_benchmark.py
├── src/ models.py、dataset.py、seg_onnx_cli.cpp；build/seg_onnx_cli
├── work/test_imgs/（15 张 test 图，C++ 验证用）
└── data_fallback/（我们自建独立几何 fallback；仅交叉验证，不用于训练）
```

## 4. Android（详见 [INTEGRATION.md](INTEGRATION.md)）

- **模型**：`android_ready/warehouse_unet_small.onnx`（4.83MB，1.2M 参数）；**OpenCV 4.10 DNN 实测可加载/可跑**；host 1T 36.1ms、2T 20.2ms、RSS ~108MB（**非手机 FPS**）。
- **流程**：RGB → resize 320×240 bilinear → /255 + ImageNet mean/std → NCHW → `readNetFromONNX` forward → probs [1,7,240,320] → 概率双线性上采样到 640×480 → argmax → 7 类色（`labels.json`：floor #8C7B6B, wall #5B7DB1, ceiling #B8C4D0, shelf #E08A2E, pallet #9C6B3C, carton #F2D16B, other #A78BFA）。
- **建议**：先做**独立可选“仓库语义（实验）”2D 叠加**（不接 SLAM 主流程、默认关闭）；模型放 `assets/mono/warehouse/`；不改现有 OIV7/COCO 主链路。若要“稠密 mesh 仓库类标签”，需按 task-33 流程重新投影/投票（**本次未做**；勿把 task-33 的 overlay/xlabels 与本模型混用）。
- **必须如实标注**：合成单场景 100 帧、时序 split、held-out 0.938 偏乐观；**同模型新视角 mIoU 0.728（seqC）/0.535（seqD 反向）、新布局 OOD 0.484（大幅下降，见 §1.1）**；无真实仓库照片/跨场景/cam1/增强；host OpenCV 4.10 实测 + **android-build API35 x86_64 AVD on-device 实测（首帧 294ms 含 load；缓存后 50–58ms；PSS ~188MB）**；**物理机/arm64 未测**；模型 7 类不是通用检测；零样本 COCO/OIV7 无仓库类能力。已发消息 android-build（含文件/输入输出/文案/验证清单）；**v6 页面现有文案仅写“同场景后续帧偏乐观”，建议补一句“新视角/OOD 已测大幅下降（mIoU 0.73/0.54/0.48）”。**

## 5. 限制（务必读 REPORT §7）

- **小数据/合成单场景 + 跨视角/OOD 实测下降**：100 帧全部同一 P0 直 aisle、同一相机轨迹；train/val/test 是**时序连续帧**（测试帧与训练帧视觉高度相似）→ 原 held-out **0.9385 偏乐观**；**新视角 seqC mIoU .7277、seqD 反向 .5352、新布局/外观 OOD .4836（wall .069/.122、pallet OOD .090）** → 明确**不能**声称真实仓库/新视角/新布局泛化（§1.1；`results/generalization/eval_unet_rl_on_multi_ood.json`，lead 评）。无真实仓库数据、无增强序列、无 cam1、无跨场景 split。
- **标签来源**：`data_rl` 的 semantic = Isaac RTX RL annotator；instance 0.473% gap-fill 是 instance 通道，不影响 semantic；P0 原 RGB；非人工标注、非实拍标注。RL 与几何 fallback 一致 99.92%（独立实现 99.986%）。
- **误差**：wall 最难（IoU .847，与 shelf/carton 边界/低纹理墙）→ 见混淆矩阵（wall↔shelf/carton/other）；细货架梁、小纸箱、边缘 1–2px 误差；`pallet` 训练像素仅 1.38% → IoU .897；`other` 杂类（门/吊牌/灯板/rig）。
- **不是实例/检测模型**：主指标 pixel mIoU；derived instance mAP 仅补充且 carton/shelf 合并严重；零样本 COCO 无仓库类（0 检测），OIV7 仅粗 Shelf/Bookcase 框；不能宣称检测 SOTA。
- **未做**：YOLOv8n-seg/YOLO11-seg、实例头、跨场景/真实数据微调、量化/NCNN/TFLite、**物理真机/arm64 运行**、on-device mesh 语义/投影投票、增强数据、多 seed、模型集成、语义↔深度/TSDF 融合。（JNI/Android 集成由 android-build 在 v6.0.0 完成，API35 x86_64 AVD 已测；本任务未写 Android 代码。）
- **训练环境**：CPU only（torch 2.16+cpu，无 CUDA），Windows；更早 base24/384×288 尝试因内存压力 OOM 中止（未采用）；最终 base16/320×240 完整 28 epochs；无外部预训练权重（from scratch）。
- **许可**：模型 from-scratch（项目自有）；训练数据合成 Isaac Sim（task-38）；工具链 PyTorch/torchvision BSD，OpenCV Apache-2.0；无 AGPL 权重。合成数据不保证可迁移到真实仓库；上真实场景前必须采集/标注真实仓库数据并重新评估。

## 6. 复现

```powershell
$venv='C:\Users\Admin\AppData\Local\Temp\semantic_venv'
$data='D:\视觉仓储\xunjing\slam-research\isaac_semantic\data_rl'
cd D:\视觉仓储\xunjing\slam-research\warehouse_semantic
# 训练（CPU，~5min；--epochs 28 --base 16 --size 320 240；每 epoch 存 best.pt）
& "$venv\Scripts\python.exe" scripts\train_seg.py --data-root $data --out-dir results\unet_small_rl --arch unet --base 16 --epochs 28 --batch 8 --lr 2e-3 --size 320 240 --threads 8
# 导出 ONNX + ORT 验证；可视化；derived instance；零样本评测
& "$venv\Scripts\python.exe" scripts\export_onnx.py --ckpt results\unet_small_rl\best.pt --data-root $data --out models\warehouse_unet_small.onnx
& "D:\DevEnv\TFT_Lens\runtimes\python313\python.exe" scripts\visualize_results.py --run-dir results\unet_small_rl --data-root $data
& "$venv\Scripts\python.exe" scripts\derived_instance_eval.py --run-dir results\unet_small_rl --data-root $data --out results\instance_metrics.json
& "$venv\Scripts\python.exe" scripts\evaluate_zeroshot.py --data-root $data   # 复用/产生 results/zeroshot/det_*.json
# OpenCV 4.10 C++ 验证（WSL，已编译 build/seg_onnx_cli；见 scripts/build_host.sh / run_cpp_verify_rl.sh）
```
`data_fallback/` 为独立几何 fallback（`scripts/make_fallback_masks.py`，不用于训练；只是交叉验证 99.986%）。`results/` 已含本次全部原始输出；无需 GPU。

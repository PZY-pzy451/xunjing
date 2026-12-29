# warehouse_det — 仓库数据微调 YOLOv8n 检测（task-44 / Round2 C4）

在 task-38 `isaac_semantic/data_rl`（100 帧 cam0 640×480，7 类，YOLO det labels）上**真实微调 YOLOv8n 检测器**（COCO 预训练，CPU），held-out test 出 **mAP50 / mAP50:95 / P / R / per-class AP**；对比零样本 OIV7/COCO 与 task-39 UNet-derived instance mAP50 0.422；ONNX → OpenCV 4.10 C++ 验证；**同 checkpoint 在 task-45 `data_multi`（新视角）与 `data_multi_ood`（新布局/外观）测泛化下降**；Android-ready 文件 + AGPL 说明。只写 `warehouse_det/`；未改 `isaac_semantic`/`warehouse_semantic`/`xunjing/android`。

> **诚实定位**：单合成场景（Isaac P0 直 aisle）、100 帧、时序 70/15/15 → P0 test 与训练帧近同视角，**mAP 0.95–0.97 偏乐观**；跨视角 seqC/seqD 降到 0.76–0.83 AP50，新布局/外观 OOD 降到 0.59–0.60（object）/0.63（7类）→ **不是真实仓库泛化**。**android-build 已在 v7.0.0/code16 集成 4c 并完成 API35 x86_64 AVD on-device OpenCV DNN 实测**（首帧 300.3ms 含 load；缓存后 104.7/126.4ms；PSS 349,212kB；见 §1.1）；**物理真机/arm64 未测**；**AVD 未对 GT 打分**；7c 未入 APK；未训练 YOLO11n/实例头。详见 [REPORT.md](REPORT.md)、[benchmark.json](benchmark.json)、[INTEGRATION.md](INTEGRATION.md)。

## 1. 主结果（held-out test 85–99，15 帧，`data_rl`；单场景时序 split）

训练：**YOLOv8n（COCO 预训练 v8.3.0，Ultralytics 8.4.264）**，imgsz **480**、batch 8、**45 epochs**、AdamW auto、cos_lr、seed 0、CPU（i9-14900KF，无 CUDA；7c 371.7s / 4c 305.5s）；Ultralytics 默认增强（mosaic/hsv/scale/translate/fliplr 等）。数据：`data_rl` YOLO 标签（9567 框：floor100/wall300/ceiling100/shelf1021/pallet431/carton6965/other650）；train 0–69 / val 70–84 / test 85–99。**YOLO11n 未训练**（时间盒；仅下载预训练权重）。

| 模型（ONNX） | 官方 Ultralytics test（mAP50 / mAP50:95 / P / R） | 自定义 all-point eval | 对象类对齐 eval（shelf/pallet/carton/other；GT≥64px） |
|---|---|---|---|
| **`yolov8n_7c_480`**（7 类 floor/wall/ceiling/shelf/pallet/carton/other；12,652,972 B） | **0.9674 / 0.8266 / 0.9628 / 0.9608** | all7: 0.9709 / 0.7848；object4: 0.9557 / 0.7282（P/R@.25 .751/.878；@.5 .873/.793） | **mAP50 0.9557，mAP50:95 0.7282**；per-class AP50: shelf .997、pallet 1.0、carton .826、other 1.0 |
| **`yolov8n_4c_480`**（仅对象 4 类 shelf/pallet/carton/other；12,650,019 B） | **0.9485 / 0.7512 / 0.9806 / 0.8984** | object4: **0.9622 / 0.7425**（P/R@.25 .820/.875；@.5 .885/.812） | **mAP50 0.9622，mAP50:95 0.7425**；per-class AP50: shelf 1.0、pallet 1.0、carton .849、other 1.0 |
| 零样本 OIV7-416（task-39，同 GT 过滤/评估器） | — | — | **0.0417**（AP50:95 0.0083；仅 shelf 0.167；P/R@.25 .667/.025） |
| 零样本 COCO-320（task-39） | — | — | **0.000**（0 检测） |
| UNet-derived（task-39 分割连通域，仅补充） | — | — | **0.4220**（shelf .20、pallet 1.0、carton .083、other .405） |

**对比结论**：同 GT/同评估器（对象 4 类、≥64px、AP50 all-point）下，YOLO 4c **0.962** / 7c **0.956** vs UNet-derived **0.422** vs OIV7 zero-shot **0.042** / COCO **0**；YOLO 明显优于 derived/zero-shot。但 see §2 跨视角/OOD 下降，**不要拿 P0 test 0.96 当真实仓库精度**。

- 逐类（7c 官方 val）：floor AP50 1.0/AP50:95 1.0、wall 1.0/.648（**AP50:95 最低**，大 stuff 框边界难）、ceiling 1.0/1.0、shelf 1.0/.825、pallet 1.0/.828、**carton .772/.579（最难，P .803/R .726）**、other 1.0/.907。4c 官方：shelf .982/.749、pallet 1.0/.830、carton .812/.602、other 1.0/.824。
- 自定义 all-point eval 与 Ultralytics val 略有差异（7c 0.9709 vs 0.9674 mAP50；0.7848 vs 0.8266 mAP50:95）因评估器/匹配/conf 处理不同；**官方 Ultralytics 为 7 类主报**；对象对齐与 task-39 用同一 AP50 all-point 评估器。
- **C++ OpenCV 4.10 ONNX 复算**（15 test 帧，conf .001/iou .6）：7c all7 0.9704/.7832、object4 0.9548/.7338；4c object4 **0.9646 / 0.7440**（P/R@.25 .840/.886）；与 Ultralytics 自定义 eval 一致（±0.002）。ORT: raw `[1,11,4725]`/`[1,8,4725]`，top-300 与 Ultralytics 匹配 268–272/300（box scale 验证通过）。
- **ONNX**：opset 12、simplify、dynamic=False、nms=False；输入 `[1,3,480,480]` float32 RGB `/255`、square letterbox（640×480→480×360，上下 pad 60，值 114）；输出 raw `[1,4+nc,4725]`（xywh input-pixel 坐标 + sigmoid class scores，无 objectness/NMS）；后处理见 [INTEGRATION.md](INTEGRATION.md)/`src/yolo_det_onnx_cli.cpp`。
- **host 延迟/RSS**（OpenCV 4.10 C++，15 帧，conf .25/iou .45；非手机）：**4c 1T 48.1ms（20.8 FPS，fwd 45.0ms）/ 2T 28.0ms（35.8 FPS，fwd 25.7ms）**；**7c 1T 61.1ms（16.4 FPS）/ 2T 49.3ms（20.3 FPS）**；RSS **~120 MB**（含解码+NMS+渲染；仅 host）。**未在 Android/AVD 实测检测**。
- **On-device 实测（android-build，v7.0.0 / code16，API35 x86_64 AVD；非 host）**：**4c** 已入 assets（同 12,650,019 B / SHA `c60dfc73…`）；新页 `更多 → 仓库目标检测（Isaac 微调 · 本机推理）`，按我们的 letterbox 480（scale .75 / pad60 / 114）、/255 无 mean、raw [1,8,4725]、conf .25、class-aware NMS .45、回映射 640×480；用 held-out 085/092/099。实测：**085 首次 300.3 ms**（模型加载 64.8 / pre 26.8 / **fwd 208.6** / post 0.1；cached=false；mean_conf .815；**77 框** shelf10/pallet4/carton57/other6）；缓存后 **092 104.7 ms**（pre 14.0/fwd 90.6/post 0.1；78 框 10/4/58/6）、**099 126.4 ms**（pre 4.0/fwd 122.3/post 0.1；80 框 10/4/60/6）；**PSS 349,212 kB / RSS 436,960 kB**；无 FATAL/OOM。**AVD 未对 GT 打分**（mAP 仅 host）；**仅 API35 x86_64 AVD，物理机/arm64 未测**；7c 未入 APK；框密/标签重叠已注明。证据：`xunjing/android/artifacts/v7.0.0-persist-detect/`（`README_V7_PERSIST_DETECT.md §3`、`device-run/v70-06/07/08-warehouse-det-sample*.png`、`v70-session-reload-det.log`、`v70-meminfo-det.txt`、verification 59/59）；截图副本 `android_ready/preview/on_device_v7/`。
- **许可**：Ultralytics YOLOv8n 预训练（COCO, v8.3.0）+ 微调衍生权重 → **AGPL-3.0**（同 v3 OIV7/COCO；详见 `models/pretrained/THIRD_PARTY_LICENSES.md`、`AGPL-3.0.txt`）。

![comparison](figures/object_mAP50_comparison.png)
![4c contact](figures/yolov8n_4c_480_contact_sheet.jpg)

## 2. 泛化下降（同一 checkpoint；task-45 新数据，未用于训练）

`data_multi`（290 帧，4 序列：train 160 = seqA/B 新轨迹；val 60 = seqC 近看货架；test 70 = seqD 反向看 −X；**hybrid 标注**：semantic=RL，instance=几何 fallback；boxes2d 由几何实例 mask 生成）与 `data_multi_ood`（40 帧，**新布局+换色+更亮**，仅 test）。反向核心子集 = seqD[220:260]（40 帧，1,774 框）。**均未训练**（时间盒；未做 data_rl+data_multi 联合补训）。对象对齐 eval（4 类，GT≥64px，AP50 / AP50:95）：

| 数据 | 7c 模型 object4 | 4c 模型 object4 | 7c 模型 all7（0–6 类） |
|---|---:|---:|---:|
| **P0 test（时序 held-out，官方/主）** | **0.9557 / 0.7282** | **0.9622 / 0.7425** | **0.9709 / 0.7848** |
| data_multi val = seqC 近景（60） | 0.8130 / 0.5561 | 0.8302 / 0.5701 | 0.7870 / 0.5141 |
| data_multi test = seqD 反向（70） | 0.7600 / 0.4627 | 0.7584 / 0.4688 | 0.7915 / 0.4967 |
| seqD reverse-core（40） | 0.7773 / 0.4753 | 0.7673 / 0.4781 | 0.8367 / 0.5338 |
| **data_multi_ood（新布局/外观 40）** | **0.5943 / 0.4053** | **0.6046 / 0.4186** | **0.6256 / 0.4200** |

- **下降**：对象 AP50 从 P0 0.956→seqC 0.813（−14.3）、seqD 0.760（−19.6）、reverse-core 0.777、OOD 0.594（−36.1）；7c all7 从 0.971→0.787/0.792/0.837/0.626（OOD −34.5）。**P0 test 严重偏乐观**；跨视角/新布局明显退化，OOD 最差。
- OOD 逐类 AP50：4c shelf .913、pallet .359、carton .662、other .484；7c all7 floor .484、wall .722、ceiling .887、shelf .902、pallet .194、carton .666、other .525（新布局移位/换色/亮度使 pallet/floor/other 受影响最大）。
- 结论：**这是 P0 合成域基线，不是真实仓库/新视角/新布局可用精度**；后续需 data_multi train + 真数据联合训练/域适应（未做）。

## 3. 交付

- `models/`：`yolov8n_7c_480.onnx`（12,652,972 B；SHA见meta）、`yolov8n_4c_480.onnx`（12,650,019 B）、各自 `_labels.json` / `_meta.json`、`.pt` 权重；`pretrained/`（yolov8n.pt/yolo11n.pt + THIRD_PARTY_LICENSES + AGPL）。
- `results/runs/<name>/`：`results.csv`、`weights/best.pt`、`figures/{training_curve.png,per_class_ap.png}`；`results/test_<name>.json`（官方 test val）；`results/train_<name>.json`；`results/eval/`：自定义 all7/object4、C++ 复算、seqC/seqD/reverse-core/OOD evals、zero-shot 对齐；`results/cpp_<name>_{eval,t1,t2}/`（detections.json/render/bench.json）+ logs。
- `figures/`：comparison bar、contact sheets；`src/yolo_det_onnx_cli.cpp`（OpenCV 4.10 参考解码/NMS/渲染）、`scripts/`（train_yolo.py、export_yolo_onnx.py、eval_det_custom.py、make_figures.py、assemble_benchmark.py、run_cpp_verify.sh、build_host.sh）、`build/yolo_det_onnx_cli`、`work/test_imgs/`；`data_7c.yaml`/`data_4c.yaml`、`dataset*/`（本地 split 副本）、`benchmark.json`、`metrics.json`、`README/REPORT/INTEGRATION`、`android_ready/`。
- **Android-ready**：`android_ready/` 含 4c 主推 + 7c、labels/meta、参考 C++、INTEGRATION、preview、SHA256SUMS；**4c 已由 android-build 集成到 v7.0.0/code16 并在 API35 x86_64 AVD 实测**（on-device 见 §1.1；7c 未入 APK；物理机/arm64 未测）。**推荐**：对象检测页用 **4c**（更轻更快、4 类 object-only、AP50 0.962 对齐/0.949 官方）；需要 floor/wall/ceiling stuff 框则 7c。二者均须标“合成单场景时序 held-out 偏乐观；跨视角/新布局已测下降；非真实仓库泛化；AGPL-3.0；AVD 无 GT 打分”。

## 4. 限制（详见 REPORT §6）

单场景 100 帧、时序 split、近重复视角 → P0 指标偏乐观；RL 标注 boxes2d 为可见紧致框（非人工）；7c 含 floor/wall/ceiling 大 stuff 框（AP50 1.0 易，AP50:95 wall .648）；carton 最难（小/遮挡/相邻）；单 seed、无 TTA/超参搜索；同 checkpoint 跨视角/OOD 明显下降（见 §2）；未联合 data_multi 训练；未训练 YOLO11n/实例头/seg；未做量化/NCNN/TFLite、未做 7c Android 集成；**仅 API35 x86_64 AVD 实测（物理机/arm64 未测），AVD 无 GT 打分**；自定义 all-point eval 与 Ultralytics 不同已双报；AGPL-3.0。

## 5. 复现

```powershell
$venv='C:\Users\Admin\AppData\Local\Temp\semantic_venv'; cd D:\视觉仓储\xunjing\slam-research\warehouse_det
& "$venv\Scripts\python.exe" scripts\train_yolo.py --model models\pretrained\yolov8n.pt --data data_7c.yaml --imgsz 480 --epochs 45 --batch 8 --name yolov8n_7c_480
& "$venv\Scripts\python.exe" scripts\train_yolo.py --model models\pretrained\yolov8n.pt --data data_4c.yaml --imgsz 480 --epochs 45 --batch 8 --name yolov8n_4c_480
& "$venv\Scripts\python.exe" scripts\export_yolo_onnx.py --weights results\runs\yolov8n_4c_480\weights\best.pt --imgsz 480 --name yolov8n_4c_480 --out models\yolov8n_4c_480.onnx --nc 4 --class-map 3,4,5,6
# eval: results/eval/*; C++: scripts/run_cpp_verify.sh (WSL OpenCV 4.10); figures: scripts/make_figures.py
```

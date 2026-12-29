# 仓库数据微调 YOLOv8n 检测 — REPORT（task-44 / Round2 C4）

- 目标：补齐真实**检测/实例**微调模型（task-39 只做 UNet 语义分割 + derived instance mAP 0.422）；在 `isaac_semantic/data_rl` 的 YOLO 格式（7 类，train70/val15/test15）上训练 YOLOv8n，出 held-out mAP50 / mAP50:95 / P / R / per-class AP；与零样本 OIV7/COCO、UNet-derived 0.422 对比；ONNX + OpenCV 4.10 C++ 验证 + Android-ready；用 task-45 新视角/新布局数据测泛化下降，如实报告。
- 目录：`xunjing/slam-research/warehouse_det/`（只写此；未改 `isaac_semantic`、`warehouse_semantic`、`xunjing/android`）。环境：Windows，Intel i9-14900KF CPU-only，torch 2.16.0+cpu，ultralytics 8.4.264（CPU 24 线程）。
- **结论**：真实微调 YOLOv8n（COCO 预训练）在 P0 held-out test（15 帧）：
  - **7 类模型 `yolov8n_7c_480`**：官方 Ultralytics mAP50 **0.9674**、mAP50:95 **0.8266**、P **0.9628**、R **0.9608**；自定义 all-point eval 0.9709/0.7848；对象 4 类对齐 eval **0.9557 / 0.7282**。
  - **4 类对象模型 `yolov8n_4c_480`**：官方 mAP50 **0.9485**、mAP50:95 **0.7512**、P **0.9806**、R **0.8984**；对象对齐 **0.9622 / 0.7425**；C++ OpenCV 4.10 ONNX 复算 **0.9646 / 0.7440**。
  - **对比**：同 GT/评估器对象对齐 AP50：YOLO 4c **0.962** / 7c **0.956** ≫ UNet-derived **0.422** ≫ OIV7 zero-shot **0.0417** > COCO **0**。
  - **泛化下降**（同 checkpoint；未用 data_multi/OOD 训练）：对象 AP50 7c 0.956→seqC 0.813/seqD 0.760/reverse-core 0.777/**OOD 0.594**；4c 0.962→0.830/0.758/0.767/**0.605**；7c all7 0.971→0.787/0.792/0.837/**0.626**。**P0 test 偏乐观；OOD 最差；不是真实仓库泛化。**
- ONNX 12.65MB，OpenCV 4.10 C++ 可解码/NMS/渲染（host 4c 1T 48ms / 2T 28ms；7c 1T 61ms / 2T 49ms；RSS ~120MB）；**android-build 已在 v7.0.0/code16 集成 4c 并完成 API35 x86_64 AVD on-device OpenCV DNN 实测**（首帧 300.3ms 含 load；缓存后 104.7/126.4ms；PSS 349,212kB；§5；AVD 无 GT 打分，物理机/arm64 未测，7c 未入 APK）。YOLO11n、联合 data_multi 补训未做（时间盒）。

## 1. 数据与评估口径

- **训练数据**：`isaac_semantic/data_rl`（task-38；Isaac Sim 6.2 RTX P0 合成仓库，100 帧 cam0 640×480）；YOLO 检测标签 `labels_yolo_det/cam0` 100 文件，来自 `boxes2d.json`（9567 个可见实例紧致框；**RL semantic/instance annotator**；instance 0.473% 几何 gap-fill；非人工标注）；类计数：floor 100、wall 300、ceiling 100、shelf 1021、pallet 431、carton 6965、other 650；每帧 87–106 框。**未新增增强数据集**（Ultralytics 在线增强）。
- **split**：train 0–69 (70) / val 70–84 (15) / test 85–99 (15)，时序连续帧、同场景 → **偏乐观**。
- **评估 GT**：`boxes2d.json`（可见紧致框）。**7 类/全框**：所有框 `pixel_count>=16`（test 1305 框）——与 Ultralytics val 一致；**对象类对齐**：classes shelf/pallet/carton/other，`pixel_count>=64`（test 1200 框：shelf 150、pallet 60、carton 900、other 90）——与 task-39 derived/zero-shot 完全同 GT 过滤；**7c 模型也可在同一对象对齐集上评估**（公平跨模型比较）。
- **评估器**：① 官方 Ultralytics `model.val(split=test, imgsz=480, conf=.001, iou=.7)` → mAP50/mAP50:95/P/R/per-class AP（7c 主报；4c 为 4 类官方）；② 自写 `eval_det_custom.py`：Ultralytics predict（conf .001、iou .6、max_det 300）→ greedy IoU 匹配、all-point AP（与 task-39 一致）、AP50:95 10 阈值、P/R@conf .25/.5；③ C++ OpenCV 4.10 ONNX 检测 → 同 ② 评估器。三种都报，避免单一口径误导。
- **零样本/derived 参照**（task-39，同评估器重算）：OIV7-416 映射框（Shelf/Bookcase→shelf 等）对象 AP50 **0.0417**（AP50:95 0.0083；P/R@.25 .667/.025）；COCO-320 0 检测 → 0；UNet-derived 连通域框 mAP50 **0.4220**（AP50:95 未算；非检测器，仅补充）。

## 2. 模型/训练（真实 CPU 训练）

- **预训练**：YOLOv8n COCO `yolov8n.pt`（Ultralytics assets v8.3.0；SHA/bytes 见 `models/pretrained/THIRD_PARTY_LICENSES.md`；6.25MB；3.134M 参数检测头后）。YOLO11n 权重也下载（5.35MB）但**未训练**（时间盒）。
- **配置**（两次 run 相同）：`imgsz=480, epochs=45, batch=8, device=cpu, workers=0, optimizer=auto, cos_lr=True, seed=0, deterministic=True, plots=False, cache=False, patience=60`；Ultralytics 默认检测增强（mosaic、HSV、scale、translate、fliplr；close_mosaic 末尾）。训练耗时：7c **371.7 s**、4c **305.5 s**（≈7–8 s/epoch，含每 epoch val；CPU 24 线程）。**epoch 45 best**（P0 val mAP 仍升/平稳；无早停触发）。
- **7c run**：`data_7c.yaml`（nc=7，names floor/wall/ceiling/shelf/pallet/carton/other）；`results/runs/yolov8n_7c_480/weights/best.pt`（~30MB，含优化器状态；ONNX 才是部署件）。
- **4c run**：`data_4c.yaml`（仅对象：原 id 3,4,5,6 → 0..3；shelf/pallet/carton/other；图片同，标签过滤重映射；统计 70 train 中保留对象框）；`results/runs/yolov8n_4c_480/weights/best.pt`。
- **导出**：`YOLO.export(format=onnx, imgsz=480, opset=12, simplify=True, dynamic=False, nms=False, half=False)` → `models/yolov8n_7c_480.onnx`（12,652,972 B；SHA `7a77c887…`）、`models/yolov8n_4c_480.onnx`（12,650,019 B；SHA `c60dfc73…`）；labels/meta JSON。
- **ONNX 结构**：输入 `[1,3,480,480]` float32 RGB（square letterbox：640×480→480×360，上下 pad 60×114；/255；**无 ImageNet norm**）；输出 raw `[1,4+nc,4725]`：前 4 行 `cx,cy,w,h`（input 480 像素坐标）、后 nc 行 sigmoid 类分数（无 objectness、无 NMS）。`export` 的 ORT 验证：7c top-300 ONNX 框与 Ultralytics predict 300 框匹配 272/300（IoU≥.5）；4c 268/300；说明坐标 scale/layout 正确。ORT warm forward ~9ms（Windows 24 线程，非部署数）。
- **ONNX Runtime 解析**：原始输出 ONNX dets 1581–1615 个（conf .001），Ultralytics 限制 300；均按同阈值解码。

## 3. Held-out test 结果（P0 test 85–99，15 帧，`data_rl`）

### 3.1 7 类 `yolov8n_7c_480`
| 指标 | 官方 Ultralytics val | 自定义 all-point eval | C++ ONNX 复算 |
|---|---:|---:|---:|
| mAP50 | **0.9674** | 0.9709 | 0.9704 |
| mAP50:95 | **0.8266** | 0.7848 | 0.7832 |
| P / R | 0.9628 / 0.9608 | P@.25 .7639 / R .8651；P@.5 .8814 / R .7862 | P@.25 .7655 / R .8628；P@.5 .8969 / R .7732 |
| 逐类 AP50 / AP50:95（官方） | floor 1.0/1.0；wall 1.0/**0.648**；ceiling 1.0/1.0；shelf 1.0/0.825；pallet 1.0/0.828；**carton 0.772/0.579（P .803/R .726）**；other 1.0/0.907 | 逐类 AP50: floor 1、wall 1、ceiling 1、shelf .997、pallet 1、carton .799、other 1 | 逐类 AP50: floor 1、wall 1、ceiling 1、shelf .991、pallet 1、carton .802、other 1 |
| 对象对齐（4 类，≥64px） | —（官方 7 类不适用） | **mAP50 .9557 / mAP50:95 .7282**；P/R@.25 .751/.878；@.5 .873/.793；shelf .997、pallet 1、carton .826、other 1 | **.9548 / .7338**；P/R@.25 .753/.876；shelf .991、pallet 1、carton .828、other 1 |

### 3.2 4 类对象 `yolov8n_4c_480`（官方 4 类 val；对象对齐）
| 指标 | 官方 Ultralytics val | 自定义对象对齐 eval | C++ ONNX 复算 |
|---|---:|---:|---:|
| mAP50 | **0.9485** | **0.9622** | **0.9646** |
| mAP50:95 | **0.7512** | **0.7425** | **0.7440** |
| P / R | 0.9806 / 0.8984 | P@.25 .8197 / R .875；P@.5 .8847 / R .8117 | P@.25 .8403 / R .8858；P@.5 .9031 / R .8075 |
| 逐类 AP50/AP50:95（官方） | shelf .9817/.7487；pallet 1.0/.8304；**carton .8123/.6019（P .930/R .694）**；other 1.0/.8239 | AP50: shelf 1.0、pallet 1.0、carton .8486、other 1.0 | AP50: shelf 1.0、pallet 1.0、carton .8584、other 1.0 |

- **对比表（对象 4 类对齐、同 GT 过滤、AP50 all-point）**：YOLOv8n-4c **0.9622**；YOLOv8n-7c **0.9557**；UNet-derived 0.422；OIV7 zero-shot 0.0417；COCO 0.0。→ 检测器大幅优于 derived/zero-shot；**但两者任务不同**（YOLO 输出实例框；UNet 输出像素 mask + stuff；mAP 与 mIoU 不可直接换算）。
- **误差**：carton 最难（7c AP50 .772/AP50:95 .579，4c .812/.602；P .93/R .69 在 4c）——小纸箱、遮挡、相邻/堆叠框密集；shelf 的 AP50:95 也不高（.75–.83；大框边界敏感）；wall AP50:95 .648（大 stuff 框、纹理少、与 shelf/carton 边界）。7c 的 floor/wall/ceiling 都是大框（每帧 1/3/1），AP50 易到 1.0，勿误读为细粒度能力。
- **评测器差异**：官方 Ultralytics vs 自定义 all-point：7c mAP50 0.9674 vs 0.9709，mAP50:95 0.8266 vs 0.7848；4c 0.9485 vs 0.9622，0.7512 vs 0.7425。原因：匹配/插值/conf 处理/框方向；**官方为 7 类主报，自定义用于对齐 task-39 与 C++ 校验**。C++ 与自定义一致（差值 ≤0.002）；C++ 与官方差异来自 ONNX letterbox/decode。

## 4. 泛化：新视角/新布局/OOD（task-45 数据，仅评估，不训练）

数据来源（isaac-data task-45）：`data_multi` 290 帧（train 160 = seqA deep-forward + seqB lateral-forward；val 60 = seqC closeup shelf；test 70 = seqD reverse view）；**mask = hybrid**：semantic=RL annotator，**instance=几何 fallback**（RL instance 在新视角崩了；boxes2d 由该几何实例 mask 生成）；`data_multi_ood` 40 帧：新布局（移托盘/纸箱/吊牌、6 纸箱到地面）+ 换色 + 暖灯/更亮（filmIso 650），**仅 test**；未训练。reverse-core = seqD[220:260]（40 帧；更平衡）。

同一 checkpoint，自定义对象对齐（4 类，≥64px，AP50 / AP50:95）与 7c all7（0–6 类，≥16px）：
| 数据集（帧数） | 7c object4 | 4c object4 | 7c all7 |
|---|---:|---:|---:|
| **P0 test（15，时序 held-out，主）** | 0.9557 / 0.7282 | 0.9622 / 0.7425 | 0.9709 / 0.7848 |
| data_multi val seqC 近景（60） | 0.8130 / 0.5561 | 0.8302 / 0.5701 | 0.7870 / 0.5141 |
| data_multi test seqD 反向（70） | 0.7600 / 0.4627 | 0.7584 / 0.4688 | 0.7915 / 0.4967 |
| seqD reverse-core（40） | 0.7773 / 0.4753 | 0.7673 / 0.4781 | 0.8367 / 0.5338 |
| **data_multi_ood 新布局/外观（40）** | **0.5943 / 0.4053** | **0.6046 / 0.4186** | **0.6256 / 0.4200** |

- 对象 AP50 降幅：7c −14.3 (seqC) / −19.6 (seqD) / −17.8 (reverse-core) / **−36.1 (OOD)**；4c −13.2 / −20.4 / −19.5 / **−35.8**。7c all7 从 0.971 降 −18.4 (seqC) / −17.9 (seqD) / −13.4 (reverse-core) / **−34.5 (OOD)**。
- OOD 逐类 AP50：4c shelf .913、pallet .359、carton .662、other .484；7c all7 floor .484、wall .722、ceiling .887、shelf .902、pallet .194、carton .666、other .525。→ 新布局移位/换色/亮度使 pallet/floor/other 最受伤；shelf/carton 相对稳。
- 结论：**P0 test 的 0.96/0.97 是时序近重复视角下的乐观值；跨视角 0.76–0.83，OOD 0.59–0.63（对象 AP50），不能宣称真实仓库/新视角/新布局可用**。时间盒内未用 data_multi train 补训（建议下一步：train = data_rl train 70 + data_multi train 160；val seqC；分别报 P0 test / seqD / reverse-core / OOD；不碰 seqC/seqD/OOD）。

## 5. Host 性能 / OpenCV 4.10 C++ / Android-ready

- **C++ 工具**：`src/yolo_det_onnx_cli.cpp`（OpenCV 4.10 DNN，square letterbox→forward→decode→class-aware NMS→映射原图→JSON+渲染；`--conf/--iou/--threads/--bench-iters`；`--class-map 3,4,5,6` 用于 4c 输出原始类 id）。WSL2 2 vCPU 编译运行；**OpenCV 4.10.0 可加载 ONNX 且输出与 Ultralytics/自定义 AP 一致**。
- **host 延迟/RSS**（15 test 帧，conf .25/iou .45，含 preprocess+forward+decode+NMS+render）：
  - **4c**：1T **48.08 ms/帧（20.8 FPS；forward 44.97ms）**；2T **27.97 ms/帧（35.75 FPS；forward 25.70ms）**；RSS **120,120–120,168 kB ≈117.3 MiB**；eval conf .001 1T 约?（结果 `cpp_*_eval/bench.json`；RSS 120MB）。
  - **7c**：1T **61.13 ms/帧（16.36 FPS；forward 60.96ms）**；2T **49.33 ms/帧（20.27 FPS；forward 46.81ms）**；RSS **120,156–120,328 kB**；eval conf .001 62.4ms。
  - 注意：forward-only bench 接近 full（后处理少）；P0 场景框多（conf .25 下 7c 1323 框/15帧≈88/帧；4c 1174≈78/帧），decoder/NMS 开销大；**host WSL 2 vCPU 数字不是手机 FPS**。
- **On-device 实测（android-build v7.0.0/code16，API35 x86_64 AVD；非 host）**：**4c** 已入 assets（同 SHA `c60dfc73…`）；新页 `更多 → 仓库目标检测（Isaac 微调 · 本机推理）`；JNI 严格按 §2 预处理/解码/NMS/映射（letterbox 480、/255 无 mean、raw [1,8,4725]、conf .25、class-aware NMS .45、映射回 640×480）；用 held-out 085/092/099。**085 首次 300.3 ms**（load 64.8 / pre 26.8 / **fwd 208.6** / post 0.1；cached=false；mean_conf .815；**77 框** shelf10/pallet4/carton57/other6）；缓存后 **092 104.7 ms**（pre 14.0/fwd 90.6/post 0.1；mean_conf .808；78 框 10/4/58/6）、**099 126.4 ms**（pre 4.0/fwd 122.3/post 0.1；mean_conf .795；80 框 10/4/60/6）；页面 **PSS 349,212 kB / RSS 436,960 kB**（12.65MB 模型 + 480² blob + 4725×8 输出 + 640×480 位图；较 v6 UNet 页 187,781 kB 更高，需真机关注）；无 FATAL/OOM/crash。**AVD 上未对 GT 打分**（mAP 仅 host）；**仅 API35 x86_64 AVD，物理机/arm64 未测**；**7c 未入 APK**；框密（77–80 框 @conf .25）标签重叠已注明。证据：`xunjing/android/artifacts/v7.0.0-persist-detect/`（`README_V7_PERSIST_DETECT.md §3`、`device-run/v70-06/07/08-warehouse-det-sample*.png`、`v70-session-reload-det.log`、`v70-meminfo-det.txt`、`verification.json` 59/59）；截图副本 `android_ready/preview/on_device_v7/`。**semantic-dev 未改 Android**；输入/输出/预处理/NMS/阈值/颜色/许可/文案详见 INTEGRATION.md。
- **推荐**：对象检测/库存场景优先 **4c**（4 类，AP50 0.962 对齐 / 0.949 官方，host 2T 28ms，输出 [1,8,4725]）；要 floor/wall/ceiling stuff 框用 7c（输出 [1,11,4725]，更慢 2T 49ms）。**两者在 seqC/seqD/OOD 明显下降**，UI 必须标注。

## 6. 限制与诚实声明

1. **单场景、小数据、时序 split**：100 帧同一 P0 直 aisle、同轨迹；train 0–69 / val 70–84 / test 85–99 相邻视频帧 → P0 test mAP50 0.95–0.97 **高度乐观**；跨视角/新布局实测明显下降（§4）；无真实仓库照片、无跨场景/跨相机/cam1、无新物体/拓扑测试。
2. **GT 来源**：task-38 RL semantic/instance → boxes2d 可见紧致框（每帧 87–106 框；非人工框；instance 0.473% 几何 gap-fill；冗余/重叠框自然存在）；`data_multi` 的 instance/boxes 是几何 fallback（hybrid；RL instance 新视角失效）；`data_multi_ood` 仅 40 帧新布局/换色/更亮，不能代表真实域。
3. **任务边界**：YOLOv8n 检测（非实例分割；无 mask head/无 YOLO-seg）；未训练 YOLO11n（时间盒）、未做 data_multi 联合补训、未做多 seed/TTA/超参搜索/模型集成；未量化/NCNN/TFLite；**Android JNI/AVD 集成由 android-build 在 v7.0.0 完成（4c；AVD 实测；7c 未入 APK，物理机/arm64 未测）**；未做时序跟踪/计数。
4. **类不平衡/难度**：carton 6965 框（72.8%）→ 仍最难（小/遮挡/相邻/堆叠；AP50 .77–.86）；pallet 431 框且 OOD 仅 .36 AP50；wall AP50:95 .648；7c 的 floor/wall/ceiling 为大 stuff 框（每帧 1/3/1），AP50 易 1.0，不能等同细粒度检测能力。
5. **评估器差异**：官方 Ultralytics val vs 自定义 all-point AP 不同（已并报）；C++ ONNX 与自定义一致（±0.002）；C++ 与官方差来自 letterbox/解码；对比 task-39 derived/zero-shot 用同自定义评估器与同 GT 过滤（对象 4 类，≥64px，AP50）；UNet-derived 0.422 与 YOLO mAP 非同任务，仅量级参照。
6. **许可**：YOLOv8n COCO 预训练 + 微调衍生权重/ONNX 为 **AGPL-3.0**（Ultralytics）；APK 分发需遵守 AGPL 或购买 Ultralytics 商业许可（同 v3 OIV7/COCO）；训练数据合成 Isaac Sim（task-38，未分发）；工具链 PyTorch/torchvision BSD-3、OpenCV Apache-2.0。
7. **性能**：host WSL2 2 vCPU OpenCV 4.10 C++（4c 1T 48ms/2T 28ms；7c 1T 61ms/2T 49ms；RSS ~120MB）；**API35 x86_64 AVD on-device 4c：首帧 300.3ms（load 64.8/fwd 208.6）、缓存 104.7/126.4ms、PSS 349,212kB**（AVD 单次/受负载影响；非物理手机；7c 未测）；ORT 9ms Windows 仅参考；GPU/其他运行时/物理真机/arm64 未测；无量化。

## 7. 产物/复现

- 模型：`models/yolov8n_7c_480.onnx`（12,652,972 B，SHA `7a77c887…`）、`models/yolov8n_4c_480.onnx`（12,650,019 B，SHA `c60dfc73…`），`_labels.json`/`_meta.json`/`.pt`；`models/pretrained/`（yolov8n.pt、yolo11n.pt、AGPL、THIRD_PARTY_LICENSES.md）。
- 训练/评估：`results/runs/{yolov8n_7c_480,yolov8n_4c_480}/{results.csv,weights/best.pt,figures/}`；`results/test_*.json`、`results/train_*.json`；`results/eval/*`（all7/object4/C++/seqC/seqD/reverse-core/OOD/zero-shot）；`results/cpp_*`；`figures/`。
- 代码：`scripts/{train_yolo,export_yolo_onnx,eval_det_custom,make_figures,assemble_benchmark}.py`、`run_cpp_verify.sh`、`build_host.sh`；`src/yolo_det_onnx_cli.cpp`；`dataset/`、`dataset_4c/`（本地 split 副本）、`data_7c.yaml`、`data_4c.yaml`；`work/test_imgs/`。
- 复现：README §5；全部原始结果/日志保留。**未用 data_multi/OOD 训练**（仅评估）；**未用 seqC/seqD/OOD 调参**（只报泛化）。
- 建议下一步：① data_rl+data_multi train 联合训练（230 帧）→ 跨视角/OOD 重评；② 真实仓库数据采集/标注 + 跨场景 split；③ Android v7 检测样例页实测；④ 小框 carton 用更高 imgsz/更多训练或 YOLO11n/seg；⑤ 去重/NMS 阈值与类别先验调优。

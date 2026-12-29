# Android 集成 — 仓库微调 YOLOv8n 检测（task-44；v7 检测样例页候选）

> **状态**：ONNX + labels/meta + OpenCV 4.10 C++ 参考后处理已验证（host）；**android-build 已在 v7.0.0/code16 集成 4c 并在 API35 x86_64 AVD 完成 on-device OpenCV DNN 实测**（首帧 300.3ms 含 load；缓存 104.7/126.4ms；PSS 349,212kB；见 §7）；**7c 未入 APK；物理机/arm64 未测；AVD 未对 GT 打分**。**semantic-dev 未改 `xunjing/android`**。复制版在 `warehouse_det/android_ready/`（`SHA256SUMS.txt`）。
> **诚实定位**：仅 Isaac P0 合成仓库 100 帧（时序 70/15/15）微调；P0 held-out mAP50 0.95–0.97 **偏乐观**；同 checkpoint 在新视角 seqC/seqD 降到 0.76–0.83 AP50（对象），新布局/外观 OOD 降到 **0.59–0.60**（对象）/0.63（7类）。**不是真实仓库/新视角泛化**；AGPL-3.0；非实例分割/无跟踪；未做 on-device 测试。

## 1. 可用文件（`android_ready/`）
| 文件 | 大小/说明 |
|---|---|
| **`yolov8n_4c_480.onnx`**（推荐对象检测页） | **12,650,019 B**；SHA `c60dfc73…`；nc=4：0 shelf、1 pallet、2 carton、3 other（原 id 3,4,5,6）；输入 [1,3,480,480]；输出 **[1,8,4725]**；opset 12 |
| **`yolov8n_7c_480.onnx`**（7 类全场景） | **12,652,972 B**；SHA `7a77c887…`；nc=7：0 floor、1 wall、2 ceiling、3 shelf、4 pallet、5 carton、6 other；输入同上；输出 **[1,11,4725]** |
| `*_labels.json` / `*_meta.json` | 类 id/en/zh/color/rgb、输入/输出/后处理/SHA/ORT 验证；`*_labels.json` 中 4c 的 `original_class_id` 为 3..6 |
| `yolov8n_*.pt` | 训练权重（best epoch 45；~30MB 含优化器；部署用 ONNX）；训练后权重为 AGPL-3.0 衍生（见 `models/pretrained/THIRD_PARTY_LICENSES.md`） |
| `yolo_det_onnx_cli.cpp` | **OpenCV 4.10 C++ 参考实现**（letterbox→forward→decode→class-aware NMS→映射→JSON+渲染）；Android JNI 可照此裁 |
| `INTEGRATION.md` / `README.md` / `REPORT.md` / `benchmark.json` / `metrics.json` | 集成/评估文档 |
| `preview/` | contact sheet（085/092/099）、per-class AP、training curve、comparison bar、C++ 渲染样例 |
| `SHA256SUMS.txt` | 全部文件哈希 |

## 2. 预处理 / 推理 / 后处理（与 C++/Ultralytics 严格一致；参考 `yolo_det_onnx_cli.cpp`）
1. 帧为 **BGR**（Camera2 YUV→RGB 后若用 OpenCV 注意 BGR；C++ 参考：读 BGR→**RGB**）。
2. **square letterbox to 480×480**：`scale = min(480/w, 480/h)`；`new_w=round(w*scale), new_h=round(h*scale)`（640×480→480×360）；居中贴到 480×480，填充值 **114**；`pad_left=0, pad_top=60`（通用 `(480-new_w)/2`）。
3. `float32 / 255.0`**（不减去 ImageNet mean/std！）**；NCHW `[1,3,480,480]`。
4. OpenCV DNN：`readNetFromONNX("yolov8n_4c_480.onnx")` → `setInput(blob)` → `forward()`；输出 Mat 形状 **`[1,4+nc,4725]`**（1×8×4725 或 1×11×4725；**raw，无 NMS**）。
5. **解码**（4c：nc=4；7c：nc=7）：对每个 anchor `i=0..4724`：
   - `cx=out[0,i], cy=out[1,i], w=out[2,i], h=out[3,i]`（**input 480 像素坐标**）；
   - 类分数 `s_c=out[4+c,i]` 已 sigmoid；`class=argmax_c s_c`，`conf=s_class`；
   - 阈值建议 **conf ≥ 0.25**（显示；评测用 0.001）；`xyxy = (cx−w/2, cy−h/2, cx+w/2, cy+h/2)`；
   - 把框从 model 输入映射回原图：`x=(x_pad−pad_left)/scale`、`y=(y_pad−pad_top)/scale`（640×480：`x=x_pad/0.75`，`y=(y_pad−60)/0.75`），clamp `[0,639]/[0,479]`。
6. **class-aware greedy NMS**：按 conf 降序；同类别 IoU > **0.45** 抑制（评测用 0.6）；不同类别互不抑制（shelf/carton 重叠保留）。建议 `max_det` 300（P0 场景 conf .25 下 4c 约 78 框/帧、7c 约 88 框/帧，很密）。
7. 绘制：4c 颜色 = shelf `#E08A2E`、pallet `#9C6B3C`、carton `#F2D16B`、other `#A78BFA`；7c 另 floor `#8C7B6B`、wall `#5B7DB1`、ceiling `#B8C4D0`。标签 `class_en + conf`；**框很密（每帧 ~80–100 框）可见标签重叠，可只显示 conf≥.35 或按类别过滤/切换**。
8. 输出：可选 JSON（`{"images":[{"frame":85,"detections":[{"class_id":3,"label_en":"shelf","score":...,"x1":..}]}]}`，字段见 `results/cpp_*/detections.json`）；页面可显示每类框数/置信度阈值滑条/仅显示 carton+shelf 等。**本模型无 mask/实例 id/跟踪**。

## 3. 实测性能（host，**非手机**；OpenCV 4.10.0 C++，15 test 帧；含预处理+forward+decode+NMS+渲染）
| 模型 | 1T | 2T | forward-only 1T/2T | RSS |
|---|---|---|---|---|
| **4c**（推荐） | **48.1 ms（20.8 FPS）** | **28.0 ms（35.8 FPS）** | 45.0 / 25.7 ms | 120,120–120,168 kB（≈117 MiB） |
| 7c | 61.1 ms（16.4 FPS） | 49.3 ms（20.3 FPS） | 61.0 / 46.8 ms | 120,156–120,328 kB |
- conf .25/iou .45，`--threads 1|2`；WSL2 2 vCPU；**手机/AVD 未测**。模型 12.65MB 放 assets；加载/首次推理时间、PSS、x86_64 AVD 帧率需 android-build 实测（预计比 4.8MB UNet 慢/占更多内存；v6 UNet AVD cached 50–58ms/PSS 188MB 可作下限参考，**不要当承诺**）。
- ORT 验证：7c top-300 匹配 272/300（IoU≥.5）、4c 268/300；ORT warm forward ~9ms（Windows 24 线程，仅参考）。C++ ONNX AP 与 Ultralytics 自定义 eval 差 ≤0.002（4c 0.9646 vs 0.9622；7c 0.9548 vs 0.9557）。

## 4. 指标（P0 test 15 帧、data_rl、时序 split；+ 泛化）
- **4c 官方 Ultralytics**：mAP50 **0.9485**、mAP50:95 **0.7512**、P **0.9806**、R **0.8984**；per-class AP50/95：shelf .982/.749、pallet 1.0/.830、carton .812/.602、other 1.0/.824。对象对齐自定义 eval：**0.9622 / 0.7425**；C++ ONNX：**0.9646 / 0.7440**。
- **7c 官方**：mAP50 **0.9674**、mAP50:95 **0.8266**、P .9628、R .9608；per-class AP50：floor/wall/ceiling/shelf/pallet/other 1.0、carton .772（AP50:95 wall .648、carton .579）；对象对齐 0.9557/.7282；C++ 0.9548/.7338。
- **对比**：同 GT 对象对齐 AP50：YOLO-4c **0.962** / 7c 0.956 vs UNet-derived **0.422**（task-39）vs OIV7 zero-shot **0.0417** / COCO 0。**对象检测强于 derived/零样本；但见下行。**
- **泛化下降（同 checkpoint，未训练 data_multi/OOD）**：对象 AP50 — 7c：P0 .956 → seqC .813 / seqD .760 / reverse-core .777 / **OOD .594**；4c：.962 → .830/.758/.767/**.605**；7c all7：.971 → .787/.792/.837/**.626**。OOD 逐类 4c AP50：shelf .913、pallet .359、carton .662、other .484。**P0 test 是偏乐观上限；新视角/OOD 显著下降——真机/新场景不可按 0.95 宣传。**
- 数据来源（评估）：`isaac_semantic/data_rl`（RL 标注；train70/val15/test15 时序）；`data_multi`（hybrid：semantic=RL，**instance/boxes=几何 fallback**；seqC val 60 / seqD test 70 / reverse-core seqD[220:260] 40）与 `data_multi_ood`（新布局+换色+更亮，40，仅 test）；**均未训练**（时间盒）。`data_multi` 文档见 `isaac_semantic/REPORT_MULTI.md`。

## 5. v7 检测样例页建议（时间盒最小可行）
- 入口：`更多 → 仓库目标检测（Isaac 微调 · 本机推理）`（与 v6「仓库语义识别」并列；**独立页，不接 SLAM/不用于导航安全/live 未做**）。
- 用 **4c ONNX**（更快更准；仅 4 类对象）为主；可选下拉切 7c（含 floor/wall/ceiling stuff 框，更密更慢）。样例图用 held-out 085/092/099（`work/test_imgs/` 或 resources 内置；与 v6 同图）；按 §2 预处理/解码/NMS；显示框+类别+conf 与每类计数、耗时（load/pre/fwd/post）、阈值滑条（默认 .25/iou .45，可调 .5）；截图可参考我们的 `results/cpp_yolov8n_4c_480_t1/render/`。
- JNI 参考：`src/yolo_det_onnx_cli.cpp` 核心 ~130 行（letterbox→blobFromImage /255→forward→decode→NMS→map back）；可照 v6 `WarehouseSegmenter` 模式加 `warehouse_det` native 方法（返回框数组/JSON）。`setPreferableBackend(OPENCV)`/Target CPU。
- 真机/AVD 验证清单：`readNetFromONNX` 是否加载成功（opset12 静态 480×480；OpenCV 4.10.0 同 host）、加载/首次/缓存耗时、PSS（模型 12.65MB + 480² blob + 4725 候选；估计 ≥ v6 UNet 的 188MB，需实测）、每帧 decode/NMS 耗时（4725×nc、NMS 在 conf .25 下 ~80–90 框，注意 class-aware 不要 O(n²) 卡顿）、与 host 的框差异、图像方向/比例（letterbox 映射）。
- **UI 必须显示**（建议原文）：
  > **仓库目标检测（实验）**：YOLOv8n（COCO 预训练→Isaac P0 合成仓库 100 帧微调；4 类：货架/托盘/纸箱/其他；或 7 类含地面/墙/天花板）。P0 held-out test **mAP50 0.949（4c）/0.967（7c）**（同场景后续帧，**偏乐观**）；同模型在新视角降至 **0.76–0.83**（对象 AP50），新布局/外观 OOD 降至 **0.59–0.60**（对象）/0.63（7类）→ **非真实仓库/新视角泛化**；单场景小数据、无真实照片、无 cam1、无增强数据集；标签为 RL/几何混合标注（task-38/45）。Host OpenCV 4.10：4c 1T 48ms / 2T 28ms，7c 1T 61ms / 2T 49ms，RSS ~120MB；**Android 检测页未实测**；非实例分割/无跟踪，不用于导航安全；**权重 AGPL-3.0**（Ultralytics）。
- **AGPL**：微调权重是 Ultralytics AGPL-3.0 衍生；APK 分发需遵守 AGPL（源码可提供）或商业许可；与 v3 OIV7/COCO 同策略。`models/pretrained/THIRD_PARTY_LICENSES.md` + `AGPL-3.0.txt`。
- **不混用**：不要和 v4 42,025V dense overlay/xlabels 混；本模型输出 2D 框，不做 on-device mesh 投影/语义着色。与 v6 UNet 分割是并列可选模式（分割给像素/占比/stuff；检测给实例框）；**两者不相互替代**。

## 6. 文件位置（可复制）
- `warehouse_det/models/{yolov8n_4c_480.onnx,yolov8n_4c_480_labels.json,yolov8n_4c_480_meta.json,yolov8n_7c_480.onnx,...}`、`warehouse_det/android_ready/`（含以上 + C++ + preview + SHA256SUMS）。
- 示例渲染：`results/cpp_yolov8n_4c_480_t1/render/{000085,000092,000099}.png`（conf .25/iou .45）；7c 同目录 `cpp_yolov8n_7c_480_t1/render/`；contact sheet 见 `figures/`。
- 权重训练 run：`results/runs/{yolov8n_4c_480,yolov8n_7c_480}/weights/best.pt`；逐 epoch 曲线 `results/runs/*/figures/training_curve.png`、per-class AP `per_class_ap.png`。
- 若需其它输入尺寸/类别/阈值/ONNX 变体（如 640、opset13、nms 内置或去掉渲染），可让 semantic-dev 再导出；**未做 NCNN/TFLite/INT8**。

## 7. 已完成的 Android 集成 + on-device 实测（android-build v7.0.0 / code16）
- **入口**：更多 → 「● 仓库目标检测（Isaac 微调 · 本机推理）」（新页；`v70-05`）；`WarehouseDetector.nativeDetect(modelPath, rgb, w, h)`（JNI + OpenCV 4.10 DNN CPU，`cv::setNumThreads(2)` 后恢复）；模型 asset `assets/warehouse_det/yolov8n_4c_480.onnx` **12,650,019 B / SHA `c60dfc73c0738d49690bcae4787dcb996402e5f1d9bd332edc7be65f03c7fec9`**（与我们的 4c 完全一致）；labels/meta/AGPL-3.0/metrics 入 assets；**7c 未入 APK**（仅 4c）。
- **实现严格按 §2**：square letterbox 480（scale .75 → 480×360，上下 pad 60，值 114）→ /255 无 mean → NCHW → raw `[1,8,4725]` → 每 anchor argmax 4 类、conf≥0.25 → xyxy → class-aware greedy NMS .45（不跨类抑制）→ 映射回 640×480 → 最多 150 框 + 平均置信；模型首次复制到 `files/warehouse_det/` 校验后缓存 Net。
- **API35 AVD 实测（真正 on-device；held-out 085/092/099；非 host）**：
  - **085 首次 300.3 ms**（模型加载 **64.8** / 前处理 26.8 / **DNN 前向 208.6** / 后处理 0.1；cached=false；mean_conf .815）；**77 框**：货架 10 / 托盘 4 / 纸箱 57 / 其他 6 → `v70-06-warehouse-det-sample085.png`；
  - **092 缓存 104.7 ms**（pre 14.0 / fwd 90.6 / post 0.1；mean_conf .808）；**78 框**（10/4/58/6）→ `v70-07`；
  - **099 缓存 126.4 ms**（pre 4.0 / fwd 122.3 / post 0.1；mean_conf .795）；**80 框**（10/4/60/6）→ `v70-08`；
  - **PSS 349,212 kB / RSS 436,960 kB**（`v70-meminfo-det.txt`；12.65MB 模型 + 480² blob + 4725×8 输出 + 640×480 位图；较 v6 UNet 页 187,781 kB 更高，需真机关注）；无 FATAL/OOM/crash。
  - **AVD 未对 GT 打分**：mAP 仅 host（4c 官方 .9485/.7512；host C++ 对象对齐 .9646/.7440；自定义 .9622/.7425）；AVD 上只显示框/计数/耗时/置信。
- **界面/文档已在 v7 写明**：P0 偏乐观；同 checkpoint 对象 AP50 P0 .9622 → seqC .8302 → seqD .7584 → reverse .7673 → **OOD .6046**；仅 Isaac P0 合成、无真实仓库/新视角泛化、非实例分割/无跟踪、AGPL-3.0、AVD 无 GT；框密/标签重叠如实注明；UNet 语义页已补跨视角/OOD 数字（P0 .9385 → .7277/.5352/.4836）。
- **证据**：`xunjing/android/artifacts/v7.0.0-persist-detect/` — `README_V7_PERSIST_DETECT.md §3`、`device-run/v70-05-more-detection-entry.png`、`v70-06/07/08-warehouse-det-sample{085,092,099}.png`、`v70-session-reload-det.log`、`v70-logcat-persist.txt`、`v70-meminfo-det.txt`、`verification.json`（59/59）、`xunjing-mono-slam-7.0.0-release.apk`（149,214,056 B）；截图副本 `warehouse_det/android_ready/preview/on_device_v7/`。
- **未做/限制**：物理真机/arm64 未运行（仅 API35 x86_64 AVD）；7c 未入 APK；AVD 未对 GT 打分；无量化/NCNN/TFLite；无跟踪/实例分割；非 live、不用于导航安全；未对 data_multi 联合补训。**本任务（semantic-dev）未改 `xunjing/android`。**

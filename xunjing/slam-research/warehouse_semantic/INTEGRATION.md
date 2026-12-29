# Android 集成 — 仓库语义分割（UNet, task-39；可选，v6 候选）

> 只读参考 `xunjing/android`（v4.1/v5 结构）；**semantic-dev 未修改 `xunjing/android`**。所有文件在 `warehouse_semantic/android_ready/`（含 `SHA256SUMS.txt`）；模型/评估见 `warehouse_semantic/{README.md,REPORT.md,benchmark.json}`。
> **诚实定位：** 这是 **Isaac Sim P0 合成仓库单场景 100 帧** 上微调的 7 类分割模型；P0 时序 held-out 测试 mIoU **0.938**（同一场景后续帧，偏乐观），**不是真实仓库泛化精度**。⚠️ **同 checkpoint 在 task-45 新视角/OOD 大幅下降（mIoU：seqC 近景 0.728、seqD 反向 0.535、新布局 OOD 0.484；lead 评，`results/generalization/eval_unet_rl_on_multi_ood.json`）**。**android-build 已在 v6.0.0/code15 完成 on-device 集成并在 API35 x86_64 AVD 实测**（首帧 294.2ms 含 load；缓存后 49.6–58.0ms；PSS 187,781kB；见 §3E）；**物理机/arm64 未测**。适合做“仓库语义模式”实验/演示与后续真数据微调起点，不应直接替代现有检测/语义主链路。

## 0. 一句话

`warehouse_unet_small.onnx`（4.83 MB，1.2M 参数，320×240 输入，7 类 softmax）已用 **OpenCV 4.10 DNN C++** 实测可加载/可跑：host WSL2 1T **36.1 ms/帧**（含预处理+后处理；forward 30.6ms；27.7 FPS）、2T **20.2 ms/帧**（49.5 FPS），RSS ~108 MB；OpenCV 输出与 PyTorch argmax 一致 **99.08%**，对 GT mIoU **0.9358**（PyTorch 0.9385 / ORT 0.9372）。模型小、OpenCV 兼容，适合放 `assets/mono/warehouse/` 做可选 “仓库语义” 2D 叠加。

## 1. 文件（`android_ready/`）

| 文件 | 大小 | 说明 |
|---|---:|---|
| **`warehouse_unet_small.onnx`** | 4,832,612 B | **主模型**（RL annotator masks `data_rl` 训练）；SHA256 `cad73939…`（全值见 SHA256SUMS / meta）；opset 13；静态输入 `images` [1,3,240,320]；输出 `probs` [1,7,240,320] softmax |
| `warehouse_unet_small_meta.json` | — | input/output/preprocess/labels/ORT 验证/训练来源/许可 |
| `warehouse_unet_small_labels.json` | — | 7 类 id/en/zh/color/rgb（task-38 标签色） |
| `warehouse_unet_small.pt` | 4.75 MB | PyTorch 权重（`state_dict`，best epoch 28）；供复训/导出 |
| `seg_onnx_cli.cpp` | — | host OpenCV 4.10 参考实现（预处理→forward→argmax/上采样→着色；含 bench）；Android 可裁成 JNI 函数 |
| `preview/` | — | 联系人图/混淆矩阵/每类 IoU/训练曲线；zero-shot 对比；derived instance |
| `SHA256SUMS.txt` | — | 全部文件哈希 |

> 另：`models/warehouse_unet_small_geomfallback.onnx/.pt` 是“几何 fallback masks 训练的版本”（同结构，test 0.9414 on fallback GT；0.9382 on RL GT）；不推荐作为 Android 主模型，仅作数据版本对照/复现。

## 2. 预处理 / 推理 / 后处理（与训练严格一致）

1. 取帧为 **RGB**（Camera2 YUV→RGB 或 Bitmap；OpenCV `imread` 是 BGR → 先 `cvtColor BGR2RGB`）。
2. **resize 到 320×240（W×H）**，bilinear（OpenCV `INTER_LINEAR`；PIL `BILINEAR` 等价近似）。
3. `float32 / 255.0`；每通道减 ImageNet mean `[0.485,0.456,0.406]`、除 std `[0.229,0.224,0.225]`；NCHW `[1,3,240,320]`。
4. OpenCV DNN：`readNetFromONNX("warehouse_unet_small.onnx")`，`setPreferableBackend(OPENCV)` / `setPreferableTarget(CPU)`；`setInput(blob)`；`forward()` → **`probs` [1,7,240,320]**（每像素 7 类已 softmax，和=1）。
5. 后处理：把 7 个概率通道分别 bilinear 上采样到源分辨率（640×480，或相机预览尺寸）；逐像素取 `argmax` → `class_id` 0..6（**概率上采样再 argmax** 比先 argmax 再最近邻上采样边缘更平滑；这是我们 C++/PyTorch 评测用的方式）。
6. 着色：`color = labels[class_id].color`（下表）；建议在 RGB 帧上 50–65% 透明度叠加，或对整帧着色；可按 `class_id` 统计面积占比/告警（如 carton 遮挡通道等，仅启发式）。
7. 置信度：`max(probs)`；建议低于 e.g. 0.5 时显示“低置信/未知”（模型在合成同域外无校准——不要当可靠概率）。

### 类表（固定色 = task-38 `labels.json`）
| id | en | zh | hex | rgb | 备注 |
|---:|---|---|---|---|---|
| 0 | floor | 地面 | `#8C7B6B` | 140,123,107 | stuff 区域 |
| 1 | wall | 墙 | `#5B7DB1` | 91,125,177 | stuff（test IoU 最低 0.85） |
| 2 | ceiling | 天花板 | `#B8C4D0` | 184,196,208 | stuff |
| 3 | shelf | 货架 | `#E08A2E` | 224,138,46 | object（含立柱/横梁/层板） |
| 4 | pallet | 托盘 | `#9C6B3C` | 156,107,60 | object（小样本 1.38% px） |
| 5 | carton | 纸箱 | `#F2D16B` | 242,209,107 | object（最大类 24.7% px） |
| 6 | other | 其他 | `#A78BFA` | 167,139,250 | 门/吊牌/灯板/robot rig 等 |

`ignore`: 训练用 255（≈0.14% 无效深度带）；推理输出无 255（每像素必为 0..6）。

## 3. Android 集成建议（按时间盒/风险排序）

**A. 最小可行（不接现有 SLAM 主流程）— 独立“仓库语义”演示**
- 复制 `warehouse_unet_small.onnx` → `app/src/main/assets/mono/warehouse/`；`labels.json`/meta 同目录。
- 新建/复用一个简单页面（可参考 `Dense3DViewActivity` 的 View 构建方式）：选择一张内置 P0 图或相机/相册帧 → 用 `Utils.bitmapToMat`/ARGB→RGB byte 数组 → `org.opencv.android.Utils` + `org.opencv.dnn.Net` 或 JNI 调用 OpenCV DNN → 得到 7 类图 → 按上表颜色叠加，显示类别面积占比与图例；若做实时，先在独立线程、降采样帧率测帧率（**真机未测**）。
- 可放 `More` 菜单/“仓库语义（实验）”入口；标注来源/限制文案（见 §5）。

**B. 与 v4/v5 dense 语义结合（后续，不在本次交付）**
- 本模型是 2D 帧分割；要得到“稠密 mesh 逐顶点仓库类标签”，需按 task-33 同样流程：对关键帧跑本分割 → 顶点投影 + 多视图投票 + 动态剔除（floor/wall/ceiling/shelf/pallet/carton/other 作为 7 类）。**本次未做**（task-33 的 overlay/xlabels 不是该模型输出；切勿混用）。
- 若用 2D 仅作 ROI/门控：`shelf/carton/pallet` 概率可给 OIV7 检测/TSDF 提供先验；需要真机/域适配后再评估。

**C. 与现有 OIV7/COCO 检测的关系**
- 本模型不替代通用检测：它只做 7 个仓库语义类像素分割，且只在 P0 合成仓库域训练；真实场景/新视角未验证。建议作为**可选模式**，不改变 v4/v5 已有 YOLO 主链路；默认关闭。
- 零样本基线（同 P0 test 15 帧）：COCO-320 **0 检测**（无仓库类映射）→ pixel mIoU 0.012；OIV7-416 60 框（Shelf 30/Bookcase 15/Building 15）→ 映射后 pixel mIoU 0.087（shelf IoU .314）；微调后 UNet 0.938。差距说明微调有效，但**不等于真实域**。

**D. 真机验证清单（原始建议；android-build 已在 AVD 完成主要项 — 见 §3E）**
- 加载 ONNX 时间/内存（host RSS 111MB；Android OpenCV DNN 可能更高，需实测）、单帧耗时（host 1T 36ms → 手机估计更慢）、连续模式发热/GC、Bitmap→RGB 预处理一致性（我们的 C++ 与 PyTorch argmax 99.08%，可接受；若需 bit 对齐按 `seg_onnx_cli.cpp` 实现）。
- 模型资产 SHA 校验；`OpenCV 4.10` `readNetFromONNX` 是否与 host 一致（本机 host OpenCV 4.10.0 已验证；Android SDK 4.10.0 同版本但需实机确认）。
- 只有内置 P0 合成图/同域画面有意义；对真实相机画面不要展示“高置信语义”误导。

### 3E. 已完成的 Android 集成 + on-device 实测（android-build v6.0.0 / code15）
- 入口：**更多 → 「仓库语义识别（Isaac 微调）」**（新页 `WarehouseSemanticActivity`；`WarehouseSegmenter.java` JNI + `libmono_slam` 内 OpenCV 4.10 DNN CPU；模型 asset `warehouse_unet_small.onnx` **4,832,612 B / SHA `cad73939…fa89`**；按 INTEGRATION §2 的 RGB→320×240→ImageNet norm→forward→probs upsample→argmax；7 类图例/占比/耗时/限制页）。
- **API35 AVD 实测（Android 15 x86_64 bench，非 host 回放/非预制结果）**：
  - 085 首次（进程新建/模型首次加载）：**294.2 ms**（model load 148.4 / pre 4.8 / **fwd 127.9** / post 13.1），cached=false，mean_conf 0.897；
  - 092（模型已缓存）：**58.0 ms**（pre 1.2 / fwd 53.8 / post 2.9）；
  - 099：**49.6 ms**（pre 0.7 / fwd 45.1 / post 3.8）；
  - 页面 **PSS 187,781 kB / RSS 284,804 kB**（模型缓存+640×480 bitmaps+DNN 工作内存；高于 v5.0 ~109MB 页，预期）。
  - 3 张 held-out test（085/092/099）仅显示预测/占比/耗时；**AVD 上未对 GT 打分**（我们的 mIoU 来自 host PyTorch/ORT/C++ 对 GT；AVD 复算 C++ 指标 0.9358 是 host，不是 AVD）。
- **未做**：物理真机/arm64 运行、on-device mesh 语义/投影投票（仅 2D 像素分割；**未套 task-33 v4 overlay/xlabels**）、实时相机逐帧 live、量化/NCNN/TFLite。
- 证据：`xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/device-run/` — `v60-02-warehouse-seg-sample085.png`、`v60-03-...092.png`、`v60-04-...099.png`、`v60-04b-warehouse-limits.png`、`v60-session-slamv2.log`（SEG 1 ok）、`v60-logcat-slamv2.txt`（`WAREHOUSE_SEG`/`SEG_INFER_OK`）、`v60-meminfo-warehouse.txt`、`README_V6_SEMANTIC_NEARFIELD.md §2`；截图副本在 `android_ready/preview/on_device/`。**本任务（semantic-dev）未修改 `xunjing/android`。**

## 4. 参考实现（host 已验证，可直接裁）

`src/seg_onnx_cli.cpp`（已编译 `build/seg_onnx_cli`）：
- 读图 BGR→RGB→resize(320,240) INTER_LINEAR→float/255→mean/std→NCHW blob→`readNetFromONNX`+forward；
- 输出 `[1,7,240,320]`；每通道 `cv::resize` INTER_LINEAR 到源尺寸；逐像素 argmax；写 `*_ids.png`（uint8 ids）与 `*_color.png`；`--threads 1|2`；`--bench-iters`；`/usr/bin/time -v` RSS。
- 运行（host WSL）：`./build/seg_onnx_cli --model models/warehouse_unet_small.onnx --images-dir work/test_imgs --out-dir results/cpp_rl_t1 --input-size 320 240 --threads 1 --bench-iters 15 --palette "#8C7B6B,#5B7DB1,#B8C4D0,#E08A2E,#9C6B3C,#F2D16B,#A78BFA"`。
- Android：把 `net.forward()` 的 Mat 取 `(float*)data`（NCHW 7×240×320）；若 OpenCV Java `Dnn` 可用，可直接复用；否则 JNI 中同样实现（~60 行）。

## 5. 必须显示的诚实文案（建议 UI 原样/精简）

> **仓库语义（实验）**：轻量 UNet（1.2M 参数，4.8MB ONNX），在 **Isaac Sim P0 合成仓库单场景 100 帧**（train 70 / val 15 / test 15，同轨迹时序切分）上微调；**P0 held-out test mIoU 0.938 / pixel acc 0.979**（同场景后续帧，**偏乐观**）；**同模型新视角 seqC mIoU 0.728 / seqD 反向 0.535 / 新布局+换色 OOD 0.484（大幅下降；lead 评）——不代表真实仓库/新视角/新布局泛化**。7 类：地面/墙/天花板/货架/托盘/纸箱/其他；无真实照片、无跨场景、无 cam1、无增强训练。标签来自 **Isaac RTX semantic/instance annotator（task-38 `data_rl`）**，语义 mask 为纯 RL；instance 0.473% 由几何 gap-fill（不影响语义训练）；与独立几何 fallback 一致 99.92%。Host OpenCV 4.10：1T 36ms/帧、2T 20ms/帧、RSS ~108MB；**android-build 已在 API35 x86_64 AVD 实测**（首帧 294ms 含 load；缓存后 50–58ms；PSS ~188MB）；**物理机/arm64 未测**；**AVD 无 GT 打分**。不是检测器/实例分割模型（task-44 已另训 YOLOv8n 检测；derived instance mAP 仅补充指标），不替代现有 OIV7/COCO 主链路。

## 6. 许可/来源

- 模型权重：本任务从零训练（UNetSmall，无外部预训练权重）→ 项目自有；训练代码 PyTorch/torchvision（BSD-3-Clause 工具链，未加载 torchvision 预训练权重）。
- 数据：Isaac Sim 6.2 `warehouse_smoke_01` P0 合成场景 + task-38 `isaac_semantic/data_rl`（RL semantic/instance annotator；P0 原 RGB）；无真实仓库照片；数据许可随 Isaac Sim/项目；**仅离线训练/评测，不随模型分发原始数据**。
- 第三方：OpenCV 4.10（Apache-2.0）仅运行时/评测；无 AGPL 权重。

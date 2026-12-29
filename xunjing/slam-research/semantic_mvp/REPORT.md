# YOLO 轻量目标检测 MVP — Host 实测报告（task-17）

- 任务：为单目 SLAM 语义地图 MVP 提供可落地手机端的真实预训练轻量 YOLO ONNX、纯 C++17/OpenCV DNN
  检测器、COCO-80 英中标签，以及 **host 真实推理延迟/FPS** 与 **真实有标注集 mAP@0.5/P/R/漏检误检**。
- 负责人：semantic-dev（子代理） · 日期：2026-12-28（Asia/Shanghai）
- 工作目录：`xunjing/slam-research/semantic_mvp/`（只写此目录）
- 机器可读汇总：[benchmark.json](benchmark.json)（同时存于 `results/benchmark.json`）；原始输出见 `results/`。
- 结论一句话：**真实 YOLOv8n 已通过纯 C++/OpenCV 4.10 DNN 跑通并完成实测**——host 2 vCPU 下单线程
  320/416/640 平均 **24.5 / 39.4 / 91.9 ms**（40.8 / 25.4 / 10.9 FPS），干净留出集
  COCO val2017-mini256 上 **mAP@0.5 = 0.449 / 0.499 / 0.566**；与 Ultralytics 官方 ONNX Runtime
  检测结果等价（mAP 差 ≤0.0013），并已由 android-build 接入 v2.0（NDK arm64 编译验证通过）。
  所有数字均来自本目录实际运行，无伪造；限制见第 9 节。

---

## 1. 目标与范围

必须交付：

1. 真实预训练轻量 YOLO ONNX（YOLOv8n/YOLO11n 等），记录来源、SHA-256、许可证（AGPL-3.0）；
2. 纯 C++17 + OpenCV DNN 检测器（可复制进 Android NDK）：加载、letterbox 640/320/416、YOLOv8
   输出解码（兼容 YOLOv5 格式）、class-aware NMS、bbox/score/class_id、COCO80 英中标签；
3. host 真实推理延迟/FPS（CPU，标注线程数）与真实有标注集准确率（mAP@0.5、P/R、漏检误检）；
4. Android 可直接使用的 assets：ONNX + `labels_coco80_zh.json` + 样例测试图 + `benchmark.json` +
   README/源码 + JNI 对接说明。

非目标 / 未做：Android APK 构建与真机性能（android-build 负责）；仓库专属类别微调；INT8 量化；
完整 COCO val2017（5000 图）全量评测；手机端实测。

## 2. 模型获取、导出与许可

### 2.1 来源与哈希

官方 Ultralytics 权重来自 GitHub `ultralytics/assets` release `v8.3.0`（2026-12-28 下载）：

| 文件 | 来源 | SHA-256 | 大小 |
|---|---|---|---:|
| `models/yolov8n.pt` | `https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt` | `f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36` | 6,549,796 B |
| `models/yolov8n-640.onnx` | 由 `yolov8n.pt` 导出 | `a98024999d33e133969a0081e17c1e810778b6f59974f95543e408a992ccc235` | 12,769,164 B |
| `models/yolov8n-416.onnx` | 由 `yolov8n.pt` 导出 | `9c9eb91c9871a5fa2925b9fbd6c8ae90f599867fb48f83d3170e600d9e3a3d1f` | 12,710,912 B |
| `models/yolov8n-320.onnx` | 由 `yolov8n.pt` 导出 | `dba1a59075c213b1839e718626cc9776b28aac4679b6d3a553507662f0ad90cc` | 12,693,522 B |
| `models/yolo11n.pt` | `.../v8.3.0/yolo11n.pt`（备选） | `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1` | 5,613,764 B |
| `models/yolo11n-320.onnx` | 由 `yolo11n.pt` 导出（备选，未选定） | `c044e26e893f32474b30a23fe90183a51e166a2eac5748fe8bca5be3ab904f51` | 10,577,272 B |

完整机器可读记录：`results/model_provenance.json`（来源 URL、SHA、ONNX 输入/输出、opset、算子统计、许可）。

### 2.2 导出设置

- 工具：`ultralytics 8.4.264`、`torch 2.16.0`、`onnx 1.24.0`、`onnxslim 0.1.101`（Windows venv）。
- 命令：`python scripts/export_models.py --weights models/yolov8n.pt --sizes 640 416 320 --opset 12`
  （`--sizes 320 --weights models/yolo11n.pt` 导出备选）。
- 设置：`format=onnx, opset=12, simplify=True, dynamic=False, batch=1, half=False, device=cpu, nms=False`。
- 输出：YOLOv8 检测头单输出 `[1, 84, N]`：640 → N=8400；416 → N=3549；320 → N=2100。
  通道 0..3 = `cx,cy,w,h`（letterbox 输入像素坐标），4..83 = 80 类 sigmoid 分数（无 objectness），
  未内置 NMS。YOLOv8n 参数 3,151,904（Ultralytics summary；320 输入 2.2 GFLOPs）。
- ONNX 算子（640）：Conv×64、Sigmoid×58、Mul×58、Split×8、Add×8、Concat×17、MaxPool×3、Resize×2、
  Reshape×8、Transpose×2、Softmax×1、Slice×2、Sub×2、Div×1；IR v7 / opset 12。
- 导出后未做权重修改；仅重新命名 `yolov8n.onnx → yolov8n-<size>.onnx`（在 export_models.py 中完成），
  三份模型权重内容一致、输入尺寸不同。

### 2.3 为什么 host 用 OpenCV 4.10 而不是系统 4.2

- WSL Ubuntu 20.04 自带 OpenCV **4.2.0** 加载任一 YOLOv8n ONNX 失败：
  `getMatFromTensor: Assertion failed !tensor_proto.raw_data().empty() ...`。根因是该导出含一个
  空 Resize ROI 常量 `/model.10/Constant_1_output_0 [0]`，4.2 的 ONNX 导入器不接受空 tensor；
  且 4.2 对 opset 12 Resize/Split 的支持亦不可靠。**OpenCV 4.2 未通过验证，不推荐。**
- 因此实际从源码编译最小 **OpenCV 4.10.0**（`scripts/build_opencv410_wsl.sh`）：
  `BUILD_LIST=core,imgproc,imgcodecs,dnn`、`BUILD_SHARED_LIBS=ON`、Release、关闭 OpenCL/IPP/
  OpenBLAS/LAPACK/Eigen/GTK/Qt/FFmpeg/GStreamer/V4L/OpenEXR/TIFF/WebP/Jasper/OpenJPEG/ADE/OpenMP、
  关闭 tests/apps/python/java；装到 `/opt/opencv-4.10.0`。WSL 2 vCPU 下编译约 8 分钟（`-j2`，
  5 GB swap 可用）。与 `xunjing/android` 的 `OpenCV Android SDK 4.10.0` 同版本。
- 验证：`cv::dnn::readNetFromONNX` 成功加载 3 个模型；C++ 推理输出与 Ultralytics ONNX Runtime
  参考一致（第 5.5 节）。

### 2.4 许可证

- YOLOv8n / YOLO11n 权重与导出 ONNX：**AGPL-3.0**（Ultralytics）。在 APK 内分发会构成 AGPL 分发，
  通常需提供整包对应源码并保留许可/归属；闭源商用需 Ultralytics Enterprise License 或换模型。
  全文 `models/AGPL-3.0.txt`，说明 `models/THIRD_PARTY_LICENSES.md`。
- 检测器/脚本为本项目原创（未复制 Ultralytics 运行时源码）；导出/验证工具仅 host 使用，不进 APK。
- COCO128 bundle 自述 GPL-3.0；COCO val 标注 CC BY 4.0、图片各自 Flickr CC；均仅评测用，不进 APK。
- 样例图来自 Ultralytics assets（bus.jpg 源自 COCO；zidane.jpg 为 Ultralytics 示例图），仅测试展示。
- 以上为工程记录，不构成法律意见；正式发布前需法务确认。

## 3. 检测器实现

源码：`include/xunjing/semantic/yolo_detector.hpp`（约 180 行）+ `src/yolo_detector.cpp`（约 600 行），
仅依赖 OpenCV core/imgproc/dnn + C++17 标准库；公开头只 include `<opencv2/core.hpp>`，Pimpl 隐藏 dnn。

### 3.1 API 摘要（最终稳定）

```cpp
namespace xunjing::semantic {
struct BBox { float x1, y1, x2, y2; };
struct Detection {
  BBox box; float nx1,ny1,nx2,ny2; float score; int class_id;
  const char* label_en; const char* label_zh; float width() const; ...
};
struct DetectTimings { double preprocess_ms, forward_ms, postprocess_ms, total_ms; };
enum class ModelFlavor { Auto=0, YOLOv8=1, YOLOv5=2 };
struct DetectorConfig {
  std::string model_path; int input_size=0; ModelFlavor flavor=ModelFlavor::Auto;
  float conf_threshold=0.25f; float iou_threshold=0.45f;
  int max_detections=100; int num_threads=1; bool verbose=false;
};
class YoloDetector {
 public:
  bool load(const DetectorConfig&, std::string* error=nullptr);
  bool loadFromMemory(const void* onnx, size_t bytes, const DetectorConfig&, std::string* error=nullptr);
  void unload(); bool isLoaded() const; int inputSize() const; int numClasses() const;
  ModelFlavor flavor() const; DetectorConfig config() const;
  bool detect(const cv::Mat& img, std::vector<Detection>& out,
              std::string* error=nullptr, DetectTimings* timings=nullptr);
  std::vector<Detection> detect(const cv::Mat& img);
  static void applyClassAwareNMS(std::vector<Detection>&, float iou, int max_det);
  static float boxIoU(const BBox&, const BBox&);
  static const std::vector<std::string>& coco80LabelsEn(); // + Zh, labelEn(id), labelZh(id)
  static const char* version(); // "xunjing-yolo/1.0.0"
};
}
```

### 3.2 预处理 / 解码 / NMS

- **输入支持**：CV_8UC1 灰度（自动 GRAY2BGR）、CV_8UC3 BGR、CV_8UC4 BGRA；空图/非 8U/其他通道数
  返回 false+error。`input_size=0` 时按文件名 `-320/-416/-640.onnx` 推断，否则 640。
- **Letterbox**（与 Ultralytics 推理一致）：`gain=min(S/W,S/H)`；`new=round(W/H*gain)`；居中填充 RGB(114)；
  `pad=round((S-new)/2-0.1)`；`cv::INTER_LINEAR`；`blobFromImage(..., 1/255, swapRB=true, crop=false, CV_32F)`。
- **输出布局自动识别**：`[1,84,N]`/`[1,N,84]`/2D 挤压 / 1D 扁平；attrs=84 → YOLOv8，85 → YOLOv5；
  YOLOv5 解码 `score = obj * max_class_score`；YOLOv8 直接取 80 类最大值；非 COCO-80 模型报错。
- **框还原**：`x=(cx-w/2-pad_left)/gain`，裁剪 `[0,W]×[0,H]`，过滤退化框；同时给出像素与归一化坐标。
- **NMS**：class-aware、按 score 稳定降序贪心、`IoU > iou_threshold` 抑制、`max_detections` 截断；
  结果按 score 降序；`IoU` 与阈值边界有单测。
- **线程安全**：所有公共方法锁同一个内部 `std::mutex`（并发 `detect` 串行、结果一致）；高并发可每线程
  一个实例。`num_threads>0` 时 `load` 调 `cv::setNumThreads`（OpenCV 全局，文档已注明）。
- **健壮性**：`detect` 捕获 `cv::Exception/std::exception/...`，返回 false + 紧凑错误信息，不崩溃；
  `load` 校验文件存在/参数范围/输入尺寸 32 倍数等；`loadFromMemory(nullptr,0)` 拒绝。支持 `unload` 后重载。
- **标签**：C++ 内嵌 80 类 en/zh（UTF-8）；`labels_coco80_zh.json` 由同一表生成，`check_labels.py`
  校验 80/80 完全一致；`indoor_common_ids` 36 类（人/椅子/沙发/盆栽/餐桌/电视/笔记本/瓶子/杯子/书/
  背包/行李箱/键盘/鼠标/手机/微波炉/冰箱/床/马桶…），便于 UI 优先展示。
- **可移植性**：不依赖 `<filesystem>`（仅 CLI 用）、不依赖线程库（除 std::mutex/thread 单测）、
  不依赖 JNI；OpenCV 仅 core/imgproc/dnn。已用 NDK 26.2 arm64 clang 交叉编译为 `build/yolo_detector_arm64.o`。

### 3.3 自测（真实推理，非 mock）

`tests/test_yolo.cpp` + `./build/test_yolo .` → **PASS=93, FAIL=0**（`results/test_yolo.log`）。覆盖：

- COCO80 标签表：80 en/zh、关键类别（人/椅子/沙发/盆栽/餐桌/电视/笔记本/书/瓶子/杯子）、越界返回空；
- 合成 IoU（相同=1、偏移 10×10=25/175、分离/贴边=0）与 class-aware NMS（同类抑制、异类保留、
  max_det、空输入、按 score 排序）；
- 错误路径：未 load 检测失败、缺模型 load 失败、空图/2 通道/FP32 图拒绝、unload 重置与重载；
- **真实 bus.jpg 推理@640**：5 框（4 person + bus 0.843），bus 框与 Ultralytics ONNX-Runtime 参考
  `[31.5,230.7,801.4,775.8]` 的 IoU ≥0.95（实测≈1.0）；归一化/像素一致；所有框在界内；
- 确定性（重复 detect 框/分数一致）、灰度输入（bus 可检、与 BGR 框 IoU≥0.90）、
  conf=0.5 减少框且全部 ≥0.5、max_det=2 截断、conf=0.9999 返回成功且 0 框；
- 416/320 模型加载（auto 尺寸）、真实检测 bus/person、flavor=YOLOv8、框/标签合法；
- `loadFromMemory`（读 320 ONNX 字节）加载并真实检测成功；
- 并发：2 线程 ×3 次共享实例 `detect()` 无错误且与单线程结果一致。

## 4. Host 延迟 / FPS 实测

### 4.1 环境（原始记录 `results/env_wsl.txt`）

| 项 | 值 |
|---|---|
| 宿主 | Windows 11 (10.0.26300)，Intel i9-14900KF，32 逻辑 CPU，31.8 GB RAM |
| 实测环境 | **WSL2 Ubuntu 20.04.5**（`Codex-Calib-Noetic-20261109`），**仅 2 逻辑 CPU**（1 核×2 线程），1904 MB RAM + 5119 MB swap |
| 编译器 | g++ 9.4.0（`-std=c++17 -O2`） |
| 推理库 | OpenCV **4.10.0** DNN CPU（源码编译，见 2.3；`cv::setNumThreads(1或2)`） |
| 模型 | YOLOv8n ONNX fp32，固定输入 320/416/640，输出 `[1,84,N]` |
| 输入图 | `samples/bus.jpg` 810×1080、`samples/zidane.jpg` 1280×720（真实 COCO/Ultralytics 样例） |
| 测试协议 | 每 (模型,线程数) 先 warmup 8 次，再计时 **60 次 × 2 张图 = 120 个完整 `detect()` 样本**；计时为 `steady_clock` 的 detect 完整耗时（灰度/颜色转换、letterbox、blob、forward、decode、NMS） |
| 模型加载 | 单独记录（不在 detect 计时内）；`bench` 中约 48–60 ms host |

> **重要**：这是 WSL2 VM 的 2 vCPU 配额结果，不是 32 核桌面性能，也不是手机 FPS。手机端由
> android-build 实测；本报告只给出 host 基线。均值为 120 个完整 detect 样本的均值；FPS=1000/mean。

### 4.2 结果（`results/bench_{size}_t{threads}.json`）

| 输入 | 线程 | mean ms | median ms | p95 ms | min | max | std | mean FPS | pre ms | fwd ms | post ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 320 | 1 | 24.5 | 24.6 | 26.0 | 23.1 | 27.1 | 1.0 | 40.8 | 0.44 | 23.97 | 0.10 |
| 320 | 2 | 14.3 | 14.1 | 17.1 | 13.2 | 19.8 | 1.1 | 70.1 | 0.40 | 13.78 | 0.10 |
| 416 | 1 | 39.4 | 39.6 | 41.7 | 37.3 | 47.5 | 1.7 | 25.4 | 0.72 | 38.53 | 0.17 |
| 416 | 2 | 23.1 | 22.9 | 26.1 | 21.6 | 28.5 | 1.2 | 43.3 | 0.64 | 22.28 | 0.17 |
| 640 | 1 | 91.9 | 91.6 | 99.9 | 84.8 | 105.0 | 4.5 | 10.9 | 1.77 | 89.76 | 0.41 |
| 640 | 2 | 62.7 | 61.6 | 80.2 | 47.5 | 85.6 | 10.5 | 15.9 | 1.56 | 60.76 | 0.42 |

Per-image mean（1 线程 / 2 线程）：320 bus 25.4/14.7、zidane 23.7/13.9；416 bus 40.7/23.7、
zidane 38.1/22.5；640 bus 95.0/66.6、zidane 88.9/58.9 ms。两张图形状不同（810×1080 vs 1280×720），
letterbox 后同为方图，差异主要来自 CPU 调度噪声与输入 resize 量。

**观察**：
- **forward 占 96.5%–97.8%**（按各配置 stage mean 计算）；letterbox+blob 仅 0.40–1.77 ms；decode+NMS 仅 0.10–0.42 ms（8400 anchors
  下 0.4 ms，说明后处理不是瓶颈）。加速应聚焦 DNN forward（降分辨率/量化/换后端）。
- 640 的 2 线程收益有限且方差大（62.7 ms，p95 80.2，std 10.5）——2 vCPU 上 OpenCV 线程池与调度开销；
  其余尺寸 2 线程加速约 1.5–1.7×。手机与 VO 抢核时建议 1 线程。
- 320 vs 640：mean 延迟 24.5 vs 91.9 ms（约 3.75×），FPS 40.8 vs 10.9。
- 首次冷启动单次 detect（未 warmup）在样例中约 130 ms@640、68 ms@416、44 ms@320；上表为 warmup
  后的稳态数字（更接近持续异步检测）。
- 结果**可重复**：重复运行 `bench` 的均值波动在 ±2 ms 内（见 `results/bench_*.log` 与 raw samples）。

![latency](results/figures/latency_fps.png)
![tradeoff](results/figures/tradeoff.png)

## 5. 准确率实测

### 5.1 数据集与评测方法

| 数据集 | 图片 | 有效 GT 框 | 出现类别 | 性质 |
|---|---:|---:|---:|---|
| COCO128（`datasets/coco128`） | 128 | **929** | 71 | COCO **train2017** 子集（YOLOv8n 预训练见过）→ 偏乐观 |
| COCO val2017-mini256（`.cache/coco_val`，清单 `results/cocoval_mini_images.txt`） | 256 | **1,814** | 76 | 按文件名排序 val2017 前 256 张，**干净留出**；全量 val 为 5000 张 |

**COCO128 上游数据瑕疵（已核实，未修改）**：`labels/train2017/000000000656.txt`、`000000000659.txt`
没有对应图片；`images/train2017/000000000250.jpg`、`000000000508.jpg` 没有标签。因此 128 图中有
126 图带标注（929 框），2 图按背景；之前按标签行数粗数 941 是把两个孤立标签文件算入。Ultralytics
val() 在同一数据同样得到 71 类、929 框的评测集合。**代码/报告以 929 为准。**

**评测流程**（`scripts/run_eval.sh` → `build/yolo_cli eval` → `scripts/evaluate_coco.py`）：
- C++ 检测器以 **conf=0.001、NMS IoU=0.7、max_det=300、单线程** 输出全部原始检测 JSON
  （`results/coco128_dets_{size}.json`、`results/cocoval256_dets_{size}.json`，每框含 class_id/score/像素框）。
- 评测器：COCO 风格 **101 点插值**（recall 0:0.01:1 的 precision 包络均值）；逐类、按 score 降序贪心匹配
  （每个 det 匹配同类同图未匹配 GT 中 IoU 最大者，IoU≥阈值即 TP）；IoU 阈值 **0.50:0.05:0.95**（10 个）；
  `iscrowd=1` 跳过；AP 在 GT 中出现的类别上平均（COCO128 71 类；val-mini 76 类），另报 over-80（缺失类
  AP=0）值。**未使用 pycocotools**，实现见 `scripts/evaluate_coco.py`，并用 Ultralytics 检测结果做归因验证（5.5）。
- 主操作点 P/R/TP/FP/FN 在 **IoU=0.5** 下统计，阈值报告 conf=0.25 / 0.35 / 0.50；匹配规则同上贪心；
  漏检 FN = GT 总数 − TP（不再匹配低分框）；FP 包括“同类低分框”与“无 GT 类别的检测”。计数是完整
  （非截断；示例列表截断）。

### 5.2 总体精度（C++ 检测 → 自研 COCO 风格评测）

**COCO128**（128 图，929 框，71 类；注意预训练见过）

| 输入 | mAP@0.5 | mAP@0.5:0.95 | P@.25 | R@.25 | P@.35 | R@.35 | P@.50 | R@.50 | TP/FP/FN @.25 | TP/FP/FN @.35 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| 640 | **0.5933** | 0.4441 | 0.713 | 0.498 | 0.813 | 0.445 | 0.877 | 0.361 | 463/186/466 | 413/95/516 |
| 416 | 0.5648 | 0.4166 | 0.739 | 0.420 | 0.848 | 0.379 | 0.912 | 0.301 | 390/138/539 | 352/63/577 |
| 320 | 0.5201 | 0.3766 | 0.759 | 0.369 | 0.864 | 0.321 | 0.932 | 0.251 | 343/109/586 | 298/47/631 |

**COCO val2017-mini256（干净留出）**（256 图，1,814 框，76 类）

| 输入 | mAP@0.5 | mAP@0.5:0.95 | P@.25 | R@.25 | P@.35 | R@.35 | P@.50 | R@.50 | TP/FP/FN @.25 | TP/FP/FN @.35 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| 640 | **0.5663** | **0.4104** | 0.676 | 0.528 | 0.771 | 0.469 | 0.851 | 0.386 | 957/459/857 | 851/253/963 |
| 416 | 0.4992 | 0.3583 | 0.684 | 0.438 | 0.783 | 0.397 | 0.882 | 0.321 | 794/367/1020 | 720/199/1094 |
| 320 | 0.4490 | 0.3161 | 0.674 | 0.380 | 0.768 | 0.334 | 0.860 | 0.268 | 689/333/1125 | 605/183/1209 |

Over-80（缺失类 AP=0）：COCO128 640/416/320 = 0.5266/0.5012/0.4616；val-mini = 0.5379/0.4742/0.4265。

**要点 / 阈值建议**：
- 640 比 320：COCO128 mAP50 +0.073，干净 val mAP50 +0.117；代价是 host 1T 延迟 ×3.75。
  416 是中间档（干净 mAP50 0.499，延迟 39.4 ms）。
- 默认 conf 0.25 的 precision 只有 ~0.67–0.68（很多低分框）；**conf 0.35 将 precision 提到
  0.77–0.78**（640 R 0.469，416 R 0.397，320 R 0.334）；conf 0.50 时 precision 0.85–0.88 但 recall
  仅 0.27–0.39。**语义地图建议 0.35 起调**，减少假对象；若更重视召回可 0.25–0.30。
- 320 在 COCO128 上 mAP50 只掉 0.073，但在干净 val 掉 0.117：320 对未见数据的小目标更吃亏
  （见 5.4），不能只看 COCO128。

### 5.3 为什么用 val2017-mini256 而不是只报 COCO128

COCO128 是 `train2017` 子集，YOLOv8n 训练时见过这些图/标注；COCO128 mAP50 0.593@640 高于干净
val 子集 0.566，且各尺寸差距被压缩（320 0.520 vs val 0.449）。用 256 张未见 val 图得到更可信的
泛化估计（仍是子集，非全量 val）。两者都保留在 `benchmark.json`。

### 5.4 室内/仓库相关类别（干净 val2017-mini256，AP@0.5）

36 个 `indoor_common` 类中在 256 图子集出现的 33 类（未出现：toaster、hair drier、toothbrush；`labels_coco80_zh.json` 标记；按 640 AP 降序）：

| class | 中文 | GT | AP50@640 | AP50@416 | AP50@320 |
|---|---|---:|---:|---:|---:|
| toilet | 马桶 | 5 | 0.957 | 0.823 | 0.850 |
| mouse | 鼠标 | 8 | 0.809 | 0.678 | 0.571 |
| tv | 电视 | 18 | 0.756 | 0.682 | 0.673 |
| person | 人 | 595 | 0.755 | 0.690 | 0.621 |
| bed | 床 | 10 | 0.745 | 0.682 | 0.713 |
| laptop | 笔记本电脑 | 18 | 0.733 | 0.729 | 0.657 |
| sink | 水槽 | 9 | 0.729 | 0.632 | 0.559 |
| suitcase | 行李箱 | 5 | 0.703 | 0.626 | 0.519 |
| vase | 花瓶 | 16 | 0.678 | 0.556 | 0.569 |
| refrigerator | 冰箱 | 7 | 0.663 | 0.636 | 0.647 |
| clock | 时钟 | 8 | 0.650 | 0.483 | 0.245 |
| cup | 杯子 | 59 | 0.605 | 0.518 | 0.433 |
| couch | 沙发 | 14 | 0.601 | 0.584 | 0.518 |
| dining table | 餐桌 | 36 | 0.575 | 0.589 | 0.539 |
| microwave | 微波炉 | 3 | 0.554 | 0.272 | 0.394 |
| potted plant | 盆栽 | 9 | 0.546 | 0.422 | 0.431 |
| bowl | 碗 | 35 | 0.544 | 0.521 | 0.484 |
| teddy bear | 泰迪熊 | 7 | 0.540 | 0.553 | 0.441 |
| oven | 烤箱 | 2 | 0.536 | 0.508 | 0.262 |
| umbrella | 雨伞 | 8 | 0.496 | 0.398 | 0.421 |
| keyboard | 键盘 | 12 | 0.485 | 0.432 | 0.341 |
| knife | 刀 | 22 | 0.475 | 0.361 | 0.252 |
| wine glass | 红酒杯 | 41 | 0.436 | 0.363 | 0.271 |
| chair | 椅子 | 94 | 0.416 | 0.362 | 0.304 |
| spoon | 勺子 | 14 | 0.375 | 0.239 | 0.070 |
| bottle | 瓶子 | 51 | 0.364 | 0.281 | 0.221 |
| fork | 叉子 | 12 | 0.307 | 0.288 | 0.136 |
| cell phone | 手机 | 11 | 0.302 | 0.324 | 0.318 |
| book | 书 | 59 | 0.264 | 0.133 | 0.117 |
| backpack | 背包 | 30 | 0.182 | 0.115 | 0.075 |
| handbag | 手提包 | 29 | 0.157 | 0.214 | 0.180 |
| remote | 遥控器 | 17 | 0.075 | 0.038 | 0.035 |
| scissors | 剪刀 | 2 | 0.000 | 0.000 | 0.000 |

- **可靠**（AP≥0.65@640）：person、tv、laptop、sink、bed、toilet、mouse、suitcase、vase、refrigerator、
  clock 等大/特征明显物体；**中等**（0.4–0.65）：cup、couch、dining table、potted plant、bowl、chair、
  wine glass、keyboard 等；**弱**（<0.4）：bottle、book、backpack、handbag、remote、fork/spoon、
  scissors。小物体、遮挡、同类密集（chair、cup、book）是主要难点。
- **320 明显劣化的小物体**：cup 0.605→0.433、bottle 0.364→0.221、laptop 0.733→0.657、
  wine glass 0.436→0.271、keyboard 0.485→0.341、clock 0.650→0.245（小样本）；person 0.755→0.621。
  因此 320 适合“粗语义提示/快速叠加”，若要较可靠地给物体打标签，选 416 或 640。
- **不在 COCO-80**：货架、纸箱/纸盒、托盘、叉车、地堆、货架标签、安全帽等仓库语义**没有对应类**；
  本模型不会（也不能）检测它们。用于真实仓库语义地图前，建议采集目标场景数据对 YOLOv8n 微调/
  换用仓库类模型；本任务未做微调，不宣称仓库语义可用。COCO 里 "book/backpack/handbag/remote" 等
  与仓库“货物”语义并不等价，应避免硬映射。

![indoor](results/figures/indoor_ap50.png)

### 5.5 与 Ultralytics 官方校验器交叉核对（归因）

同一 ONNX、同数据、同设置（conf=0.001、IoU=0.7、max_det=300、batch=1、CPU）用
`YOLO(onnx).val()`（ONNX Runtime，其自身预处理/NMS/评分）作为参考（`results/ultralytics_ref/ultralytics_val_ref.json`）：

| 数据集 | 输入 | 本 C+++本评测 mAP50 | Ultralytics val mAP50 | Δ (ours−ref) | 本 C+++本评测 mAP50:95 | Ultralytics mAP50:95 | Δ |
|---|---:|---:|---:|---:|---:|---:|---:|
| COCO128 | 640 | 0.5933 | 0.6094 | −0.0160 | 0.4441 | 0.4548 | −0.0107 |
| COCO128 | 416 | 0.5648 | 0.5711 | −0.0063 | 0.4166 | 0.4193 | −0.0027 |
| COCO128 | 320 | 0.5201 | 0.5244 | −0.0043 | 0.3766 | 0.3807 | −0.0041 |
| val-mini256 | 640 | 0.5663 | 0.5769 | −0.0107 | 0.4104 | 0.4150 | −0.0046 |
| val-mini256 | 416 | 0.4992 | 0.5059 | −0.0067 | 0.3583 | 0.3604 | −0.0021 |
| val-mini256 | 320 | 0.4490 | 0.4603 | −0.0114 | 0.3161 | 0.3224 | −0.0063 |

**归因实验**（`scripts/crosscheck_evaluator.py`，`results/ultralytics_ref/crosscheck_evaluator.json`）：
用 Ultralytics `predict()` 在 val-mini256 上导出 raw detections（相同 ONNX/设置），再用**本评测器**打分：

| 输入 | A. 本 C++ 检测 + 本评测 | B. Ultralytics 检测 + 本评测 | C. Ultralytics 检测 + Ultralytics val | A−B | B−C（评分约定差） |
|---|---:|---:|---:|---:|---:|
| 640 | 0.566256 | 0.566291 | 0.576915 | **−0.000035** | −0.010624 |
| 416 | 0.499185 | 0.499077 | 0.505880 | **+0.000108** | −0.006803 |
| 320 | 0.448955 | 0.450226 | 0.460313 | **−0.001271** | −0.010087 |

→ **C++ 检测结果与 Ultralytics 的检测结果等价（mAP50 差 ≤0.0013）**。A 与 C 的差来自评分约定：
Ultralytics `validator.py` 的 `match_predictions` 用 `scipy.optimize.linear_sum_assignment` 做
**最优一对一匹配**（不受 score 顺序限制，能找回更多可匹配对），本评测按 pycocotools 习惯按 score
贪心匹配；其余（101 点插值、IoU 0.5:0.95、类别感知）相近。主表采用更保守的 COCO 贪心口径；
`benchmark.json → ultralytics_reference_crosscheck` 同时保留官方口径，供与 Ultralytics 报告对齐。
另外 `bus.jpg@640` 的 5 个检测框/分数与 Ultralytics 参考**逐项一致**（bus 0.843、person 0.890/0.883/
0.878/0.436，框坐标到 0.1 px 一致）。

### 5.6 备选模型 YOLO11n-320（评估但未选定）

| 模型 | 大小 | 1T mean ms | 1T FPS | COCO128 mAP50 | val-mini mAP50 | val-mini mAP50:95 | P/R@.25 val-mini |
|---|---:|---:|---:|---:|---:|---:|---:|
| YOLOv8n-320（选定） | 12.11 MB | 24.5 | 40.8 | 0.5201 | 0.4490 | 0.3161 | 0.674 / 0.380 |
| YOLO11n-320（备选） | 10.09 MB | 24.3 | 41.2 | 0.5149 | 0.4466 | 0.3222 | 0.686 / 0.374 |

YOLO11n-320 体积更小（10.09 MB），但 mAP50 在两个数据集上略低（−0.005/−0.002；其 mAP50:95 反而
略高 0.3222 vs 0.3161），host 延迟基本相同（24.3 vs 24.5 ms）；两者在子集上差异很小。综合考虑
mAP50 与已集成的资产，交付/Android 集成选择 **YOLOv8n-320**；YOLO11n-320 作为可选替代保留
（输出格式/API 完全相同，可直接替换，只需 `input_size=320`）。原始数据见 `results/bench_yolo11n_320_t1.json`、
`results/coco*_metrics_yolo11n_320.json` 与 `benchmark.json → alternatives`。

## 6. 漏检 / 误检与失败案例分析

以下为干净 val-mini256、**640、conf 0.25、IoU 0.5** 的完整计数（贪心匹配；TP=957、FP=459、FN=857，
P=0.676、R=0.528）。conf 提到 0.35 时：TP=851、FP=253（−45%）、FN=963，P=0.771、R=0.469。

- **漏检（FN）最多的类**（完整计数）：person 172、chair 36、book 29、wine glass 19、car 18、cup 18、
  bottle 12、tie 11（其余类分散）。
  - person 量最大（GT 595 个，person AP50 仍达 0.755）；漏检主要是小/远/遮挡/截断的人与低分框
    （conf<0.25 算漏检）。
  - chair 94 个 GT、AP50 0.416；椅子常被餐桌/沙发遮挡或只露椅背，容易与 dining table、couch 混淆。
  - book（59 GT，AP50 0.264）、backpack（30 GT，0.182）、handbag（29 GT，0.157）、remote（17 GT，0.075）
    是 COCO 中出名的困难小类；book 还常成排出现、彼此遮挡，导致 NMS/匹配困难。
  - wine glass 透明细长、cup 与 bowl/bottle 边界模糊、bottle 小且常被手遮挡。
- **误检（FP）最多的类**：person 129、chair 28、car 24、cup 21、dining table 21、bottle 16、
  laptop 12、sheep 11。
  - person FP 多来自背景纹理/海报/小人形/低分重叠框；chair↔couch/dining table、cup↔bowl/bottle、
    bottle↔wine glass 是典型近类混淆。
  - laptop 被误检为 tv/monitor、book 叠放等。
  - FP 在 conf 0.25→0.35 时大幅下降（总 FP 459→253），提高阈值是最直接的精度/召回权衡。
- **分辨率案例（bus.jpg，`results/samples_det_*.json`）**：640 → 4 person + bus（最低 person 0.436）；
  416 → 3 person + bus + 低分 person（0.292）；320 → 只保留 3 个高分 person（0.846/0.753/0.687）+ bus
  0.836，漏掉最左缘 0.436 的截断 person 和第 4 个 0.7 档 person。320 对遮挡/边缘目标更保守。
  zidane.jpg：640 检出 2 person + tie(0.278)；416 → +低分 person(0.312)+tie(0.288)；320 → 仅 2 person。
  代表小目标/低分目标随分辨率下降而丢失。
- **COCO128（640，conf 0.25）**：TP 463 FP 186 FN 466，P 0.713 R 0.498。漏检 top：person 80、car 16、
  cup 14、carrot 14、bottle 9、teddy bear 8；误检 top：person 40、chair 19、dining table 9、donut 7、
  bowl 6、potted plant 6。与 val-mini 结论一致（person/chair/餐具/小型食品为主）。
- **小样本类别波动大**：val-mini 中 toilet 5 个 GT → AP50 0.957；scissors 2 个 GT → 0；donut 8 个 → 0.043；
  apple 4 个 → 0.063。这些不能单独外推为类别总体性能；类均值受小样本影响，报告同时给了 GT 数。
- **“漏检”定义**：本报告 FN 是 conf=0.25 下的未匹配 GT（低置信度检测不计 TP）；AP 曲线用 conf=0.001
  全量框，故 AP50 与 P/R@0.25 的数值不可直接互推；两者都已给出。

## 7. 语义地图 MVP 适用性评估

**可用部分**
- 320 模型 12.1 MB、host 1T 40.8 FPS（VM 2 vCPU），足以做**异步、非每帧**的检测：每 0.5–1 s 或每 N 帧
  检测，不阻塞 20 Hz 级 VO 目标（真机实测为准）。
- 人、电视、笔记本、床、水槽、马桶、行李箱、鼠标、沙发、餐桌、盆栽、杯子、椅子等 COCO 常见物体
  在 640 下可用（AP50 ~0.42–0.96；320 降级见 5.4）；可用于在语义地图上标注“人/家具/电子设备”等。
- 检测输出像素+归一化框、score、class_id、UTF-8 中文标签、耗时分解，直接适配 2D 叠加与 3D 点关联。
- NDK 26.2 arm64 交叉编译通过、Android 现有 OpenCV 4.10.0 无需额外依赖、已由 android-build 接入
  v2.0 JNI（`MonoYolo` / `yolo_jni.cpp`，assets `mono/yolov8n-320.onnx`）。

**不建议/需要升级**
- 不要宣称“仓库物体识别”：COCO-80 缺货架/纸箱/托盘/叉车/标签等；当前只是通用 COCO 检测基线。
- 书/背包/手提包/遥控器/瓶子/餐具等 AP 低，且受分辨率影响大；在语义地图中应降低这些类的权重或
  要求更高阈值/更多 3D 点支撑；可对类别设置不同 conf（如 person 0.25、chair 0.4、book 0.45）。
- 320 对室内小物体的 AP 明显低于 416/640；若语义对象列表是核心卖点，建议真机允许时用 **416** 或
  **640 关键帧**；320 仅作快速粗检。host 1T 39.4/91.9 ms 对应手机可能 ~0.15–0.6 s 级（需实测）。
- 3D 关联：只能把框内可见 3D 地图点/近邻深度作为相对尺度中心估计，并标 `linked_points`/置信度；
  点数不足时用框中心射线+邻域中位深度并明确低置信；不要把 COCO 类别当成精确仓库语义真值。
- 许可：APK 内置 YOLOv8n ONNX 即 AGPL-3.0 分发，需开源整包或商业授权。若项目不能 AGPL，需换
  许可更宽松的检测模型/自训练权重（本任务未做）。
- 后续可做（本任务未做）：目标场景数据微调 YOLOv8n（加入货架/纸箱/托盘/叉车等类）；INT8/FP16 或
  NCNN/TFLite 后端对比；416/640 真机评测；类别级阈值；多帧跟踪稳定对象 id。

## 8. 复现与验证记录

```bash
# Host（WSL Noetic distro；项目路径 /mnt/d/视觉仓储/xunjing/slam-research/semantic_mvp）
bash scripts/build_opencv410_wsl.sh        # 源码编译 OpenCV 4.10.0 → /opt/opencv-4.10.0（~8 min, 2 vCPU）
bash scripts/build_host.sh                 # g++ 9.4 → build/yolo_cli, build/test_yolo
./build/test_yolo . | tee results/test_yolo.log   # RESULT: PASS=93 FAIL=0
bash scripts/run_samples.sh                # bus/zidane × 640/416/320 → results/samples_det_*.json + marked jpg
bash scripts/run_bench.sh                  # 640/416/320 × 1/2 线程，60 iters × 2 图 → results/bench_*.json
# 评测：需先准备 COCO128 与 val2017-mini256。.cache 为临时缓存（交付时已清空，约 1.2GB）：
#   Windows: powershell -ExecutionPolicy Bypass -File scripts/download_assets.ps1
#   Windows: python scripts/prepare_coco_val_mini.py --n 256   # 仅解出前 256 张 + instances_val2017.json
bash scripts/run_eval.sh                   # C++ raw detections + evaluate_coco.py → results/coco*_metrics_*.json
# Windows Python 3.13（numpy/matplotlib/Pillow；export 环境另需 ultralytics/onnx/onnxruntime）
python scripts/crosscheck_ultralytics.py   # Ultralytics val() 参考（需先有 .cache/coco_val_mini）
python scripts/crosscheck_evaluator.py --sizes 640 416 320
python scripts/model_provenance.py
python scripts/assemble_benchmark.py       # → results/benchmark.json + benchmark.json
python scripts/make_charts.py              # → results/figures/*.png
```

- **CMake host 构建已验证**：`cmake -S . -B build-cmake -DOpenCV_DIR=/opt/opencv-4.10.0/lib/cmake/opencv4 -DCMAKE_BUILD_TYPE=Release && cmake --build build-cmake -j2` 成功；
  `build-cmake/yolo_cli predict ...` 输出与 `build/yolo_cli` 一致（320：4 框，person/bus 分数一致）。
  日志：`results/cmake_configure.log`、`results/cmake_build.log`。
- **Android NDK 交叉编译验证**（本任务内实际执行）：
  ```
  .toolchains/sdk/ndk/26.2.11394342/toolchains/llvm/prebuilt/windows-x86_64/bin/aarch64-linux-android29-clang++.cmd
    -std=c++17 -O2 -fPIC -Wall -Wextra
    -Iinclude -I..\..\..\.toolchains\opencv-android-sdk\OpenCV-android-sdk\sdk\native\jni\include
    -c src\yolo_detector.cpp -o build\yolo_detector_arm64.o
  ```
  结果：exit 0、无 warning；`build/yolo_detector_arm64.o` 113,328 B；`llvm-nm -C` 含
  `YoloDetector::load / loadFromMemory / detect / applyClassAwareNMS` 等导出符号。
- **Android 集成现状（只读核对）**：`xunjing/android/app/src/main/cpp/semantic/...` 与当前源文件 SHA-256
  一致；`cpp/yolo_jni.cpp`、`MonoYolo.java`、`assets/mono/yolov8n-320.onnx` 已存在。APK 构建/真机结果
  由 android-build 报告（不在本报告声明范围内）。
- **完整命令/日志**：`results/` 下 `*.log`；原始 JSON；`benchmark.json`。

## 9. 局限与未验证项（诚实声明）

1. **未做手机/模拟器实测**：host WSL2 2 vCPU 的延迟/FPS 不能当作 Mi 8 SE/OPPO/模拟器性能；`320` 在
   真机是否满足目标帧率由 android-build 实测。本报告不含任何“手机达到 XX FPS”的断言。
2. **未做全量 COCO val2017**：干净精度基于前 256 张（约 5% val）；mAP 有子集方差（尤其小样本类）。
   COCO128 偏乐观（train2017 子集）已明确标注并给出两套数字。
3. **评测器非 pycocotools**：自研实现遵循 COCO 风格贪心匹配与 101 点插值；与官方 Ultralytics val()
   存在 0.004–0.016 mAP50 的口径差（已用对照实验归因：匹配方式不同）。主表采用较保守口径；官方
   口径数字也在 benchmark 中。未与 pycocotools 逐位对齐（环境未装 pycocotools）。
4. **YOLOv5 输出解码路径未用真实 YOLOv5 ONNX 验证**：代码支持 `[1,N,85]` 与 objectness 乘算，但本
   任务真实模型只有 YOLOv8n/YOLO11n（均为 84 attrs YOLOv8 头）。该分支仅经逻辑实现/编译，未做端到端
   真实 v5 模型测试；如要使用 YOLOv5n 请先用 `yolo_cli predict` 验一遍。当前选定模型不受影响。
5. **仅 CPU FP32**：未测 GPU/DSP/NNAPI、INT8 量化、NCNN/MNN/TFLite；OpenCV DNN 4.10 CPU 可能不是手机
   最快后端；潜在 2–4× 优化未验证。2 线程 host 在 640 上方差大（std 10.5 ms），不代表手机。
6. **未做仓库领域微调**：COCO-80 不含仓库专属类；当前模型只是通用 COCO 检测器。不要把“椅子/书/背包”
   等 COCO 类强行映射为仓库语义真值。
7. **未由我构建 APK**：Android v2.0 App 的最终构建/安装/YOLO 真跑证据以 android-build 的产物与日志为准；
   我已提供源文件、API、资产、NDK 编译验证和集成指南。
8. **OpenCV 4.2 不兼容**：仅验证 OpenCV 4.10.0；低版本需自行验证/升级。
9. **许可**：AGPL-3.0 的合规处理（开源整包或商业授权）尚未由法务确认；本报告不构成法律意见。
10. **数据细节**：COCO128 上游 2 对文件错位已按实际 929 框处理；val2017-mini256 用文件名前 256 张，
    非随机分层抽样；可能带轻微选择偏差。

## 10. 结论

- 任务要求的“真实预训练轻量 YOLO ONNX + 纯 C++17/OpenCV DNN 检测器 + letterbox 640/416/320 +
  YOLOv8 解码 + NMS + bbox/score/class_id + COCO80 英中标签 + Android 可用 assets + host 延迟/FPS +
  真实标注集 mAP@0.5/P/R/漏检误检 + benchmark.json + README”均已实际完成并留证。
- **推荐交付**：Android 默认 `models/yolov8n-320.onnx`（12.1 MB，host 1T 24.5 ms/40.8 FPS，干净
  val mAP50 0.449）；平衡可选 416（39.4 ms，0.499）；高精度关键帧 640（91.9 ms，0.566）。阈值建议
  conf 0.35、IoU 0.45、max_det 30–50；真机测量后再最终定档，勿宣称未经实测的手机 FPS。
- **诚实边界**：COCO128 偏乐观、干净 val 是 256 图子集、coco 评测为自研 COCO 风格（已与 Ultralytics
  交叉核对/归因）、YOLOv5 分支未真机模型验证、仅 CPU FP32、无仓库专属类、模型 AGPL-3.0。
- **下一步最有价值**：android-build 真机/模拟器 YOLO 推理 FPS/延迟与 APK 证据；收集目标仓库数据微调
  YOLOv8n（或换许可宽松模型）；真机 320 vs 416 的延迟-精度决策；按类别阈值与 3D 点关联置信度。

# 寻径 Semantic MVP — 轻量 YOLO 检测模块（task-17）

纯 C++17 + OpenCV DNN 的 COCO-80 目标检测模块，服务于单目 SLAM 语义地图 MVP：真实预训练
**YOLOv8n** ONNX、letterbox 640/416/320、YOLOv8/YOLOv5 输出解码、class-aware NMS、bbox/score/
class_id、COCO-80 英中标签、host CPU 延迟/FPS 实测，以及在真实有标注 COCO 数据上的 mAP@0.5 /
mAP@0.5:0.95 / Precision / Recall / 漏检误检统计。**所有数字均来自本目录实际推理输出，无伪造。**

> 详细实验报告：[REPORT.md](REPORT.md) · Android 集成：[INTEGRATION_ANDROID.md](INTEGRATION_ANDROID.md) ·
> 机器可读结果：[benchmark.json](benchmark.json) · 模型许可：[models/THIRD_PARTY_LICENSES.md](models/THIRD_PARTY_LICENSES.md)

## 1. 结论速览

**模型**：官方 Ultralytics `yolov8n.pt`（v8.3.0 assets，AGPL-3.0）→ 导出 3 个固定输入 ONNX
（opset 12，`[1,84,N]`，无 NMS），每个约 12.1 MB。另评估了 YOLO11n-320（10.1 MB）作为备选，
YOLOv8n-320 在两个数据集上 mAP50 略高、host 延迟基本一致，因此**选定 YOLOv8n**。

**Host 实测环境**：WSL2 Ubuntu 20.04（`Codex-Calib-Noetic-20261109`），**仅 2 个逻辑 CPU**
（1 核 × 2 线程，Intel i9-14900KF 的 VM 配额），1.9 GB RAM；OpenCV **4.10.0**（源码编译，
core/imgproc/imgcodecs/dnn），g++ 9.4，`-O2`，单次完整 `detect()`（letterbox + blob + DNN forward
+ decode + NMS），warmup 8 次后计时 60 次 × 2 张真实图（bus.jpg 810×1080、zidane.jpg 1280×720）。

| 模型 / 输入 | 1 线程 mean (ms) | 1T FPS | 2 线程 mean (ms) | 2T FPS | COCO128 mAP@0.5 | val2017-mini256 mAP@0.5 | val2017-mini256 mAP@0.5:0.95 | P / R @conf0.35, IoU0.5 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `yolov8n-320.onnx` | 24.5 | 40.8 | 14.3 | 70.1 | 0.5201 | 0.4490 | 0.3161 | 0.768 / 0.334 |
| `yolov8n-416.onnx` | 39.4 | 25.4 | 23.1 | 43.3 | 0.5648 | 0.4992 | 0.3583 | 0.783 / 0.397 |
| `yolov8n-640.onnx` | 91.9 | 10.9 | 62.7 | 15.9 | 0.5933 | 0.5663 | 0.4104 | 0.771 / 0.469 |

- **精度口径**：主要数字 = C++ 检测器原始输出（conf=0.001、NMS IoU=0.7、max_det=300）由
  `scripts/evaluate_coco.py` 按 COCO 风格 101 点插值、逐类按 score 贪心匹配、IoU 0.50:0.05:0.95
  计算；AP 在 GT 中出现的类别上平均（COCO128：71 类；val-mini：76 类）。
- **COCO128 是 COCO train2017 子集（预训练见过）**，mAP 偏乐观；**干净留出集**为 COCO val2017
  前 256 张（按文件名排序，0.56 mAP50@640）。两者都报告，避免把 COCO128 当泛化精度。
- **Ultralytics 官方 val() 交叉核对**（同一 ONNX、同数据集、ONNX Runtime）：mAP50 比本 C++ +
  自研评测高 0.004–0.016。原因已定位：Ultralytics 校验器用最优一对一匹配
  （`linear_sum_assignment`），本评测用 COCO 风格贪心匹配；用本评测给 Ultralytics 自己的
  raw detections 打分，得到 640: 0.56629（本 C++ 0.56626）、416: 0.49908（0.49919）、
  320: 0.45023（0.44896）→ **C++ 检测结果与 Ultralytics 输出基本一致（Δ≤0.0013 mAP50）**，
  差异是评分约定而非检测错误。详见 `benchmark.json → evaluator_crosscheck`。
- **真机未测**：上述是 host WSL2 2 vCPU 数字，**不是手机 FPS 承诺**；手机端实测
  （Mi 8 SE / 模拟器）由 android-build 完成。建议手机默认用 **320** 做异步粗检测，若性能允许用
  **416**；**640** 用于关键帧/按需高精度。注意 320 对室内小物体（杯子、瓶子、笔记本、餐桌等）
  AP 下降明显（见 `results/figures/indoor_ap50.png` 与 REPORT 第 5 节）。

![latency](results/figures/latency_fps.png)
![accuracy](results/figures/accuracy_map.png)

真实样例（中文标注，含 640/416/320 对比）：`results/annotated/samples_compare_zh.jpg`

![samples](results/annotated/samples_compare_zh.jpg)

## 2. 交付物结构

```
semantic_mvp/
├── README.md                     本文件
├── REPORT.md                     完整实验报告（方法/环境/全部指标/漏检误检/局限）
├── INTEGRATION_ANDROID.md        Android NDK/JNI 集成指南（可复制代码、CMake、API）
├── benchmark.json                聚合基准（机器可读；与 results/benchmark.json 相同）
├── labels_coco80_zh.json         COCO-80 en/zh 标签 + indoor_common_ids（Android UI 用）
├── include/xunjing/semantic/yolo_detector.hpp   C++17 公开头（仅依赖 opencv2/core.hpp）
├── src/yolo_detector.cpp         检测器实现（OpenCV DNN；文件/内存加载；线程安全；含中英文标签）
├── tools/yolo_cli.cpp            host CLI：bench / predict / eval / labels
├── tests/test_yolo.cpp           93 项自测（真实推理/灰度/确定性/阈值/并发/内存加载/416/320）
├── CMakeLists.txt                host CMake 构建（find_package(OpenCV 4.8+)）
├── scripts/
│   ├── download_assets.ps1       下载权重/样例/COCO128/COCO val（来源可复现）
│   ├── export_models.py          从官方 .pt 导出 ONNX（opset12, simplify, fixed size）
│   ├── build_opencv410_wsl.sh    在 WSL 源码编译最小 OpenCV 4.10.0（host 必需）
│   ├── build_host.sh             g++ 编译 build/yolo_cli、build/test_yolo
│   ├── run_samples.sh            bus/zidane 三尺寸真实推理 + 中文标注
│   ├── run_bench.sh              延迟/FPS 实测（640/416/320 × 1/2 线程）
│   ├── run_eval.sh               COCO128 + val2017-mini256 原始检测导出与评测
│   ├── evaluate_coco.py          COCO 风格 AP50/AP50:95/P/R/漏检误检评测器
│   ├── crosscheck_ultralytics.py Ultralytics val() 参考交叉核对
│   ├── crosscheck_evaluator.py   分离“检测器差异”和“评分约定差异”
│   ├── model_provenance.py       SHA-256 / ONNX 图信息 / 许可 → results/model_provenance.json
│   ├── gen_labels_json.py / check_labels.py   中英文标签生成 & C++↔JSON 一致性校验
│   ├── visualize_zh.py           中文标注可视化（Pillow + 微软雅黑）
│   ├── make_charts.py            由 benchmark.json 生成报告图
│   ├── assemble_benchmark.py     聚合真实原始结果 → benchmark.json
│   └── prepare_coco_val_mini.py  解出 val2017 前 256 张 + 标注（需先 download_assets -SkipVal:$false）
├── models/                       yolov8n-{640,416,320}.onnx、yolo11n-320.onnx(备选)、yolov8n.pt、
│                                 AGPL-3.0.txt、THIRD_PARTY_LICENSES.md、README.md
├── samples/                      bus.jpg、zidane.jpg（真实 COCO/Ultralytics 样例图）
├── datasets/coco128/             COCO128（128 图/929 有效 GT 框/71 类，GPL-3.0 bundle；评测用）
├── results/                      全部真实原始输出、日志、图表、中文标注图（见第 5 节）
└── build/                        yolo_cli、test_yolo、yolo_detector_arm64.o（NDK 交叉编译验证）
```

## 3. 快速开始（Host，WSL Ubuntu 20.04）

```bash
# 进入 WSL（项目在 /mnt/d/视觉仓储/xunjing/slam-research/semantic_mvp）
wsl -d Codex-Calib-Noetic-20261109
cd /mnt/d/视觉仓储/xunjing/slam-research/semantic_mvp

# 1) 下载资源（已完成；如需重来）
#    Windows PowerShell: powershell -ExecutionPolicy Bypass -File scripts/download_assets.ps1
# 2) 编译 OpenCV 4.10.0（约 8-10 分钟，装到 /opt/opencv-4.10.0；已编译过可跳过）
bash scripts/build_opencv410_wsl.sh
# 3) 编译检测器 / CLI / 自测
bash scripts/build_host.sh
# 4) 自测（93 PASS / 0 FAIL）
./build/test_yolo . > results/test_yolo.log 2>&1; tail -n 2 results/test_yolo.log
# 5) 单图真实推理 + 中文标注（Windows Python 侧）
./build/yolo_cli predict --model models/yolov8n-320.onnx --size 320 \
    --images samples/bus.jpg,samples/zidane.jpg --conf 0.35 --iou 0.45 \
    --out results/demo_320.json --annotated-dir results/annotated
python scripts/visualize_zh.py --detections results/demo_320.json --out-dir results/annotated
# 6) 延迟/FPS
bash scripts/run_bench.sh
# 7) 精度（需要 datasets/coco128 与 .cache/coco_val；.cache 为临时缓存，交付时已清理）
#    Windows 侧先执行：powershell -ExecutionPolicy Bypass -File scripts/download_assets.ps1
#    再执行：python scripts/prepare_coco_val_mini.py --n 256   # 解出 val2017 前 256 张 + 标注
bash scripts/run_eval.sh
# 8) 聚合 benchmark.json 与图表（Windows Python 3.13）
python scripts/assemble_benchmark.py
python scripts/make_charts.py
```

> **为什么 host 不用系统自带 OpenCV 4.2？** Ubuntu 20.04 仓库的 OpenCV 4.2.0 解析当前
> Ultralytics YOLOv8 ONNX 时在 `getMatFromTensor` 因空 Resize ROI tensor 断言失败（已实测）。
> 因此 host 源码编译了 **OpenCV 4.10.0**（只 core/imgproc/imgcodecs/dnn，不编测试/python/GUI），
> 安装于 `/opt/opencv-4.10.0`；与 `xunjing/android` 使用的 OpenCV Android SDK **4.10.0 同版本**。
> `scripts/build_host.sh` 可用 `OPENCV_PREFIX` 指向其他 OpenCV ≥ 4.8。
> 另：`CMakeLists.txt` 也验证可用：`cmake -S . -B build-cmake -DOpenCV_DIR=/opt/opencv-4.10.0/lib/cmake/opencv4 && cmake --build build-cmake -j2`。

## 4. C++ API（稳定，Android 直接复用）

```cpp
#include "xunjing/semantic/yolo_detector.hpp"   // namespace xunjing::semantic

xunjing::semantic::YoloDetector det;
xunjing::semantic::DetectorConfig cfg;
cfg.model_path   = "/path/to/yolov8n-320.onnx"; // 或 loadFromMemory(bytes, len, cfg)
cfg.input_size   = 320;       // 320/416/640，必须与模型匹配；0=按文件名 -320/-416/-640 自动推断，否则 640
cfg.conf_threshold = 0.35f;   // 建议手机 0.30~0.45（host 实测 0.35 时 P≈0.77，R≈0.33~0.47）
cfg.iou_threshold  = 0.45f;
cfg.max_detections = 50;      // 手机可 30~50
cfg.num_threads    = 1;       // >0 会调用 cv::setNumThreads（OpenCV 全局设置）
std::string err;
if (!det.load(cfg, &err)) { /* 失败只记日志，SLAM 继续；不抛异常 */ }

std::vector<xunjing::semantic::Detection> dets;
xunjing::semantic::DetectTimings tm;
cv::Mat gray(h, w, CV_8UC1, yPlanePtr, yRowStride);   // 相机 Y 平面灰度直接传入
if (det.detect(gray, dets, &err, &tm)) {
    for (const auto& d : dets) {
        // d.box.x1/y1/x2/y2     原图像素坐标（已裁剪到 [0,W]×[0,H]）
        // d.nx1/ny1/nx2/ny2     归一化 [0,1]，便于和 3D 点/屏幕映射
        // d.score, d.class_id(0..79), d.label_en(ASCII), d.label_zh(UTF-8)
        // tm.preprocess_ms / forward_ms / postprocess_ms / total_ms
    }
}
```

完整 API 说明、JNI 示例、CMake 片段与性能建议见 **[INTEGRATION_ANDROID.md](INTEGRATION_ANDROID.md)**。
要点：`Detection` 字段名固定（`box/nx*/score/class_id/label_en/label_zh`）；支持 8UC1 灰度、8UC3 BGR、
8UC4 BGRA；`load()` / `loadFromMemory()` 两种加载；内部 `std::mutex` 串行化并发 `detect()`；
错误以 `false + err` 返回；`YoloDetector::coco80LabelsEn/Zh()` 与 `labels_coco80_zh.json` 完全一致
（`check_labels.py` 校验 80/80 无差异）；**已用 NDK 26.2 `aarch64-linux-android29-clang++`
对 OpenCV 4.10 Android 头文件交叉编译 `yolo_detector.cpp` 为 arm64 目标文件（0 warning）**：
`build/yolo_detector_arm64.o`。

## 5. 结果文件索引

| 路径 | 内容 |
|---|---|
| `benchmark.json` / `results/benchmark.json` | 聚合：环境、模型 SHA、延迟表、精度表、交叉核对、样例检测、Android 建议、caveats |
| `results/bench_{320,416,640}_t{1,2}.json` | 每次 bench 原始 per-image / 逐 iter 延迟样本、阶段耗时、top detections |
| `results/coco128_dets_{size}.json` | C++ 在 COCO128 上的全部原始检测（128 图，conf=0.001） |
| `results/coco128_metrics_{size}.json` | mAP50 / mAP50:95 / P/R@0.25,0.35,0.5 / 每类 AP / 漏检误检完整统计 |
| `results/cocoval256_dets_{size}.json` | C++ 在干净 val2017-mini256 上的全部原始检测（256 图） |
| `results/cocoval256_metrics_{size}.json` | 同上（clean held-out 指标） |
| `results/ultralytics_ref/ultralytics_val_ref.json` | Ultralytics 官方 val() 参考结果（同 ONNX/数据） |
| `results/ultralytics_ref/crosscheck_evaluator.json` | 评分约定/检测器差异归因 |
| `results/samples_det_{size}.json` | bus.jpg / zidane.jpg 真实检测输出（带像素/归一化框、中文标签） |
| `results/annotated/*` | 英文标注（C++ OpenCV 画）与中文标注（Pillow + 微软雅黑）样例图、对比网格 |
| `results/figures/*.png` | 延迟/FPS、精度、trade-off、室内类别 AP 柱状图 |
| `results/test_yolo.log` | 93 PASS / 0 FAIL 自测日志 |
| `results/model_provenance.json` | 权重/ONNX SHA-256、来源 URL、opset、节点、许可说明 |
| `results/env_wsl.txt`, `results/env_windows.txt` | 环境原始记录 |
| `results/cocoval_mini_images.txt` | clean val2017-mini256 的 256 个文件名清单 |
| `results/predict_{size}.log`, `results/coco*_eval_*.log`, `results/bench_*.log` | 原始运行日志 |

## 6. 数据与诚实性声明（务必阅读）

1. **host 性能 ≠ 手机性能**：WSL2 VM 只分配 2 逻辑 CPU；32 逻辑 CPU 的物理 host 未被完整使用。
   手机 OpenCV DNN（arm64 NEON）延迟需真机实测；本目录不宣称任何手机 FPS。
2. **COCO128 预训练见过** → 指标偏乐观；干净数字请看 **COCO val2017-mini256**（前 256 张按文件名
   排序，不在 train2017）。它是子集（全量 val2017 为 5000 张），不是完整 COCO val。
3. **COCO128 上游打包瑕疵**：`000000000656.txt` / `000000000659.txt` 无对应图片；
   `000000000250.jpg` / `000000000508.jpg` 无标签。本评测保留 128 图（2 图按背景），有效 GT 为
   **929 框 / 126 标注图 / 71 类**；未修改数据集。Ultralytics val() 在同数据上结果一致（71 类）。
4. **AP 口径**：本评测是自研紧凑 COCO 风格实现（非 pycocotools）：101 点插值、class-aware、
   score 排序贪心匹配、skip crowd。与 Ultralytics val() 的差异（0.004–0.016 mAP50）源自其最优
   一对一匹配；已用对照实验证明 C++ 检测结果与 Ultralytics raw detections 等价（Δ≤0.0013）。
   主表采用自研评测；`ultralytics_reference_crosscheck` 同时给出官方口径参考。
5. **类别覆盖限制**：COCO-80 是通用类别，**没有** 货架、纸箱、托盘、叉车、货架标签、地堆等仓库
   专属类；"chair/couch/tv/laptop/bottle/cup/book/potted plant/dining table/person/backpack/
   suitcase/keyboard/mouse/cell phone/microwave/oven/refrigerator/sink/bed/toilet" 等可检出，但
   AP 差异很大（如 clean val：person 0.755@640，chair 0.416，book 0.264，backpack 0.182，
   bottle 0.364，remote 0.075；详见 REPORT 表）。用于真实仓库语义地图前，建议在目标场景数据上
   微调或换用仓库类模型；当前结果仅证明 COCO 检测模块可用、可集成、可量化。
6. **许可**：YOLOv8n 权重/ONNX 为 **AGPL-3.0**。APK 内分发会触发 AGPL 义务（通常需要开源
   整包对应源码）或需 Ultralytics 商业授权。原型/研究阶段保留 `models/AGPL-3.0.txt` 与
   `models/THIRD_PARTY_LICENSES.md`；商业发布前请法务确认。
7. **OpenCV 4.2 不适用**：YOLOv8 ONNX 需要 OpenCV ≥ 4.8（本目录用 4.10.0）。Android 现有
   SDK 即 4.10.0；若其他 host 只有 4.2，请按 `scripts/build_opencv410_wsl.sh` 编译。

## 7. 复现环境（记录）

- WSL: Ubuntu 20.04.5 LTS（WSL2），kernel `6.18.33.2-microsoft-standard-WSL2`，2 logical CPUs，
  1904 MB RAM + 5119 MB swap；g++ `9.4.0`；CMake 3.x；OpenCV **4.10.0**（源码编译：Release,
  `BUILD_LIST=core,imgproc,imgcodecs,dnn`, shared, `WITH_OPENCL=OFF`, `WITH_IPP=OFF` 等）。
- Export/eval env（Windows venv）：ultralytics `8.4.264`、torch `2.16.0`、onnx `1.24.0`、
  onnxslim `0.1.101`、onnxruntime `1.32.0`、opencv-python `5.1.0.95`（仅交叉核对用，不参与 C++）。
- 权重下载：GitHub `ultralytics/assets` v8.3.0；COCO128：assets v0.0.0；COCO val：cocodataset.org。
- 下载/测试日期：2026-12-28（Asia/Shanghai）。
- 自测：`build/test_yolo .` → **PASS=93 FAIL=0**（`results/test_yolo.log`，3.5 s 左右）。
- 原始环境记录：`results/env_wsl.txt`、`results/env_windows.txt`。

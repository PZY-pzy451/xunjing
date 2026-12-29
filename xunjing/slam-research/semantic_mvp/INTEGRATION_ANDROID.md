# Android 集成指南 — xunjing YOLO 语义检测模块

适用对象：`xunjing/android` v2.0（纯单目 SLAM + YOLO 语义地图 App，OpenCV Android SDK 4.10.0，
NDK 26.2.11394342，arm64-v8a）。本模块只依赖 **OpenCV core / imgproc / dnn**（已包含在
`libopencv_java4.so` 中）与 C++17 标准库；**不需要** ONNX Runtime、PyTorch 或新权限。

> 状态（2026-12-28 更新）：android-build 已把本目录的
> `include/xunjing/semantic/yolo_detector.hpp`、`src/yolo_detector.cpp` 与
> `models/yolov8n-320.onnx` 复制进 `xunjing/android`（位于 `cpp/semantic/`、`assets/mono/`），
> 并写了 `cpp/yolo_jni.cpp` + `MonoYolo.java`；复制文件 SHA-256 与本目录当前版本一致。
> 本指南同时作为通用集成说明，方便核对/重建。

## 1. 要复制的文件（本目录 → Android）

| 本目录 | 建议 Android 目标 | 说明 |
|---|---|---|
| `include/xunjing/semantic/yolo_detector.hpp` | `app/src/main/cpp/semantic/include/xunjing/semantic/yolo_detector.hpp`（或 `cpp/include/...`） | 公开头，只 `#include <opencv2/core.hpp>` |
| `src/yolo_detector.cpp` | `app/src/main/cpp/semantic/src/yolo_detector.cpp` | 实现；依赖 opencv2/dnn.hpp、imgproc.hpp |
| `models/yolov8n-320.onnx` | `app/src/main/assets/mono/yolov8n-320.onnx` | 12.11 MB；实时默认 |
| `models/yolov8n-416.onnx`（可选） | `.../assets/mono/yolov8n-416.onnx` | 12.12 MB；平衡模式 |
| `models/yolov8n-640.onnx`（可选） | `.../assets/mono/yolov8n-640.onnx` | 12.18 MB；高精度/关键帧 |
| `labels_coco80_zh.json` | `assets/mono/labels_coco80_zh.json`（可选） | 80 类 en/zh + indoor_common_ids；JNI 已内嵌标签，Kotlin UI 也可直接用 JSON |
| `samples/bus.jpg`, `samples/zidane.jpg`（可选） | `assets/mono/yolo_bus.jpg` 等 | 离线测试图，不是 app 运行必需 |

**不要**复制 `datasets/`、`.cache/` 或测试代码进 APK；数据集仅评测用。

## 2. CMake 接入

`libxunjing_slam.so`（或 v2.0 的 `libmono_slam.so`）已链接
`${XUNJING_OPENCV_SDK}/libs/arm64-v8a/libopencv_java4.so`，因此**不需要新增链接库**，只需把
`yolo_detector.cpp` 编进去并让 include 路径包含 OpenCV 4.10.0 Android 头：

```cmake
set(XUNJING_SEMANTIC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/semantic")  # 放复制文件的位置

# 方式 A：直接加入现有 SHARED 目标（android v2.0 当前做法）
add_library(mono_slam SHARED
    ... 现有源文件 ...
    yolo_jni.cpp
    ${XUNJING_SEMANTIC_ROOT}/src/yolo_detector.cpp)
target_include_directories(mono_slam PRIVATE
    ${XUNJING_SEMANTIC_ROOT}/include
    ${XUNJING_OPENCV_SDK}/jni/include)
# mono_slam 已链接 "${XUNJING_OPENCV_SDK}/libs/arm64-v8a/libopencv_java4.so"
```

或方式 B（把 YOLO 单独成静态库，便于隔离 `-Werror`）：

```cmake
add_library(xunjing_yolo STATIC ${XUNJING_SEMANTIC_ROOT}/src/yolo_detector.cpp)
target_include_directories(xunjing_yolo PUBLIC
    ${XUNJING_SEMANTIC_ROOT}/include
    ${XUNJING_OPENCV_SDK}/jni/include)
target_compile_features(xunjing_yolo PUBLIC cxx_std_17)
target_compile_options(xunjing_yolo PRIVATE -ffunction-sections -fdata-sections -Wall -Wextra)
set_target_properties(xunjing_yolo PROPERTIES POSITION_INDEPENDENT_CODE ON)
# 然后 target_link_libraries(<你的 JNI 库> PRIVATE xunjing_yolo)
```

- C++ 标准：**C++17**（`std::mutex`、`std::lround`、`std::make_unique` 等）。
- 异常/RTTI：保持默认启用（**不要**加 `-fno-exceptions` / `-fno-rtti`）。
- 编译定义：无额外宏；头文件路径是 `xunjing/semantic/yolo_detector.hpp`。
- 本模块代码已用 NDK r26.2 交叉编译验证（0 warning，见第 7 节）。

## 3. 加载模型

**方式 A：文件路径（android-build 当前采用）**

```java
// 首次启动：把 assets/mono/yolov8n-320.onnx 复制到 filesDir/mono/（避免 assets 无法直接 mmap）
File model = new File(new File(ctx.getFilesDir(), "mono"), "yolov8n-320.onnx");
// JNI: nativeCreate(model.getAbsolutePath(), 320, 0.25f, 0.45f, 1)
```

```cpp
DetectorConfig cfg;
cfg.model_path = model_path;
cfg.input_size = 320;      // 必须与模型匹配；320/416/640
cfg.conf_threshold = 0.25f; // 建议 0.30~0.45，见第 6 节
cfg.iou_threshold = 0.45f;
cfg.max_detections = 100;  // 手机可 30~50
cfg.num_threads = 1;       // 建议 1，避免抢 VO 线程；>0 会设置 cv::setNumThreads（全局）
std::string err;
if (!det.load(cfg, &err)) { /* 记日志，SLAM 继续；不抛异常 */ }
```

**方式 B：直接传 asset 字节（无需落盘；本模块已提供并 host 实测）**

```java
byte[] bytes = readAllBytes(ctx.getAssets().open("mono/yolov8n-320.onnx")); // 12 MB，只做一次
// JNI: GetByteArrayRegion → det.loadFromMemory(bytes, len, cfg, &err)
```

```cpp
DetectorConfig cfg;
cfg.input_size = 320;            // 明确传，避免 model_path 留空时回退 640
cfg.conf_threshold = 0.35f;
cfg.iou_threshold = 0.45f;
cfg.max_detections = 50;
cfg.num_threads = 1;
std::string err;
bool ok = det.loadFromMemory(bytes.data(), bytes.size(), cfg, &err);
```

实现内部用 `cv::dnn::readNetFromONNX(std::vector<uchar>)`（OpenCV ≥ 4.5 的 buffer 重载）；
`load()` 也是先读文件字节再走同一 buffer 路径。**`input_size=0` 的自动推断**：仅对文件名以
`-320.onnx` / `-416.onnx` / `-640.onnx` 结尾生效，否则回退 640；`loadFromMemory` 且 `model_path`
为空时回退 640 —— 所以内存加载时**请显式设置 `input_size`**。

## 4. 运行检测

```cpp
std::vector<Detection> dets;      // xunjing::semantic::Detection
DetectTimings tm;
cv::Mat gray(h, w, CV_8UC1, yPlanePtr, yRowStride);  // Camera2 YUV_420_888 的 Y 平面
// 也可以传 CV_8UC3 BGR、CV_8UC4 BGRA（不是 RGBA！RGBA 请先 cvtColor(RGBA2BGR)）
bool ok = det.detect(gray, dets, &err, &tm);          // 成功时 err 为空；失败返回 false 不抛异常
```

- **灰度直通是推荐路径**：Y 平面 8UC1 直接传入，内部转 BGR 再做 letterbox；比先把 I420 转 BGR
  更省时。若已有 I420 整帧/ NV21，也可以像现有 `yolo_jni.cpp` 那样 `cv::cvtColor(..., COLOR_YUV2BGR_I420)`
  后传 BGR（结果等价，稍慢）。
- `cv::Mat` 构造时注意 Y 平面可能有 row stride（`Image.Plane.getRowStride()`），用
  `cv::Mat(h, w, CV_8UC1, ptr, rowStride)`；不要假设连续。
- **线程**：`detect()` 内部加锁，可多线程共享同一实例（串行执行）。手机建议：**专用单线程
  Executor + 主线程/VO 线程不等待**，VO 只在检测 idle 时提交一帧（即 android-build 当前设计）；
  不要从相机回调线程同步调用。
- **超时/丢帧**：若上一帧还没检测完，直接丢弃/跳过本次触发，避免队列堆积；用 `tm.total_ms`
  做 UI 延迟与自适应节流（如 target ≤ 1/3 帧率、每 N 帧一次或 800~1200 ms 一次）。
- **首次加载**：`load()` 约几十~几百 ms（安卓真机需测），应在后台初始化，不要阻塞首帧预览。

### `Detection` 字段（确定，不改名）

| 字段 | 类型 | 含义 |
|---|---|---|
| `box.x1, box.y1, box.x2, box.y2` | float | 原始输入图像像素坐标，已裁剪到 `[0,W]×[0,H]`，`x2>x1, y2>y1` |
| `nx1, ny1, nx2, ny2` | float | 同一框归一化到 `[0,1]`（`x/W, y/H`），便于映射到 TextureView/GL 坐标 |
| `score` | float | 0..1 置信度（YOLOv5 为 objectness×class score；YOLOv8 为 class score） |
| `class_id` | int | 0..79，与 `labels_coco80_zh.json` 的 `id` 对齐 |
| `label_en` | `const char*` | ASCII 英文类名（静态存储，如 `"chair"`） |
| `label_zh` | `const char*` | UTF-8 中文类名（如 `"椅子"`），可直接 `NewStringUTF` |
| `width()/height()/cx()/cy()` | float | 便捷函数 |

`YoloDetector::coco80LabelsEn()/coco80LabelsZh()` 返回 `std::vector<std::string>`；
`labelEn(id)/labelZh(id)` 返回 `const char*`（越界返回空串）。`labels_coco80_zh.json` 的
`labels[i].{en,zh}` 与 C++ 内嵌表 80/80 完全一致（`scripts/check_labels.py` 校验）。

### 解码 / 预处理要点（排查问题时看）

- 输入：BGR→RGB（`swapRB=true`）、`/255`、无 mean；letterbox 保持比例、居中填充 RGB(114,114,114)，
  `pad_left/top = round((S - round(W*r))/2 - 0.1)`（Ultralytics 约定）；框映射回原图后裁剪。
- YOLOv8 输出 `[1,84,N]`：通道 0..3 = `cx,cy,w,h`（已相对 letterbox 输入像素），4..83 = 80 类
  sigmoid 分数，无 objectness；YOLOv5 `[1,N,85]` 亦支持（含 objectness，`score=obj*cls`）。
- NMS：**class-aware**（同类别才抑制），按 score 降序贪心，`IoU > iou_threshold` 抑制，
  最多 `max_detections` 个；输出按 score 降序。`conf_threshold` 为 `>=` 保留。
- 已与 Ultralytics ONNX Runtime 参考对齐（见 `REPORT.md`）：bus.jpg@640 的 5 个框逐项一致；
  clean val mini 上 C++ 检测结果与 Ultralytics 检测结果 mAP50 差 ≤0.0013。

## 5. 参考 JNI / Kotlin 形态（android-build 已实现，结构如下）

`yolo_jni.cpp`（现有 v2.0 实际实现，见 `xunjing/android/app/src/main/cpp/yolo_jni.cpp`）：
- `nativeCreate(String modelPath, int inputSize, float conf, float iou, int threads) -> long`
  → `new YoloHandle` + `det->load(cfg,&err)`，失败返回 0 并 `__android_log_print`；
- `nativeDetectGray(long, byte[] gray, int w, int h)` / `nativeDetectI420(...)` /
  `nativeDetectFile(...)` → 返回 `float[]`：`[ok,totalMs,preMs,fwdMs,postMs,count,imgW,imgH, (x1,y1,x2,y2,score,classId,reserved)*count]`；
- `nativeInfo(long)` → JSON 字符串（version/input_size/conf/iou/classes/flavor/model）；
- `nativeLastError(long)`、`nativeLabelEn(int)`、`nativeLabelZh(int)`；
- `nativeDestroy(long)` 释放句柄。`MonoYolo.java` 把 float[] 解析成 `Detection[]` 并补 label。

若要自行新增，最小 JNI 示例：

```cpp
#include <jni.h>
#include <opencv2/core.hpp>
#include "xunjing/semantic/yolo_detector.hpp"
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {
std::mutex g_mu;
std::unique_ptr<xunjing::semantic::YoloDetector> g_det;
std::string g_notice;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_xunjing_slam_YoloBridge_nativeLoad(JNIEnv* env, jclass, jbyteArray model_bytes,
                                            jint input_size, jfloat conf, jfloat iou) {
    std::lock_guard<std::mutex> lock(g_mu);
    g_det.reset(new xunjing::semantic::YoloDetector());
    xunjing::semantic::DetectorConfig cfg;
    cfg.input_size = input_size;   // 320 / 416 / 640（内存加载务必显式设置）
    cfg.conf_threshold = conf;
    cfg.iou_threshold = iou;
    cfg.max_detections = 50;
    cfg.num_threads = 1;
    std::string err;
    jbyte* p = env->GetByteArrayElements(model_bytes, nullptr);
    const jsize n = env->GetArrayLength(model_bytes);
    const bool ok = p && n > 0 && g_det->loadFromMemory(p, static_cast<size_t>(n), cfg, &err);
    if (p) env->ReleaseByteArrayElements(model_bytes, p, JNI_ABORT);
    g_notice = err;
    return ok ? JNI_TRUE : JNI_FALSE;
}

// gray: w*h 的 Y 平面；返回 float[]：每检测 6 个 float (x1,y1,x2,y2,score,classId)，失败返回空数组
extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_xunjing_slam_YoloBridge_nativeDetectGray(JNIEnv* env, jclass, jbyteArray gray,
                                                  jint w, jint h, jfloatArray out_timing) {
    if (!g_det || !gray || w <= 0 || h <= 0) return env->NewFloatArray(0);
    std::vector<unsigned char> buf(static_cast<size_t>(w) * h);
    env->GetByteArrayRegion(gray, 0, w * h, reinterpret_cast<jbyte*>(buf.data()));
    cv::Mat y(h, w, CV_8UC1, buf.data());
    std::vector<xunjing::semantic::Detection> dets;
    xunjing::semantic::DetectTimings tm;
    std::string err;
    if (!g_det->detect(y, dets, &err, &tm)) return env->NewFloatArray(0);
    std::vector<float> flat;
    flat.reserve(dets.size() * 6);
    for (const auto& d : dets) {
        flat.push_back(d.box.x1); flat.push_back(d.box.y1);
        flat.push_back(d.box.x2); flat.push_back(d.box.y2);
        flat.push_back(d.score); flat.push_back(static_cast<float>(d.class_id));
    }
    jfloatArray ret = env->NewFloatArray(static_cast<jsize>(flat.size()));
    if (ret && !flat.empty()) env->SetFloatArrayRegion(ret, 0, static_cast<jsize>(flat.size()), flat.data());
    if (out_timing) {
        float t[4] = {static_cast<float>(tm.total_ms), static_cast<float>(tm.preprocess_ms),
                      static_cast<float>(tm.forward_ms), static_cast<float>(tm.postprocess_ms)};
        env->SetFloatArrayRegion(out_timing, 0, 4, t);
    }
    return ret;
}
```

> 上面的 `YoloBridge` 只是示例命名；v2.0 实际使用 `MonoYolo`（第 5 节前半）。不要把两种入口重复
> 注册进同一 `.so`；按现有实现即可。注意 JNI 函数名必须与 Java 包名+类名严格一致。

Kotlin/Java 侧读取中文标签（二选一，推荐 JNI 直取）：
```java
String zh = MonoYolo.nativeLabelZh(classId);  // 已有
// 或启动时解析 assets/mono/labels_coco80_zh.json：labels[i].{id,en,zh,indoor_common}
```
标签 JSON 的 `indoor_common_ids`（36 类）可用于在语义地图里优先显示室内相关对象；完整 80 类
仍都可用。

## 6. 性能与阈值建议（依据 host 实测；手机需实测）

Host（WSL2 2 vCPU，OpenCV 4.10 CPU，60 次×2 图，warmup 8）：
| 模型 | 1T mean | 1T FPS | 2T mean | 2T FPS | clean val mAP50 | P/R @0.35 |
|---|---:|---:|---:|---:|---:|---:|
| 320 | 24.5 ms | 40.8 | 14.3 ms | 70.1 | 0.449 | 0.768 / 0.334 |
| 416 | 39.4 ms | 25.4 | 23.1 ms | 43.3 | 0.499 | 0.783 / 0.397 |
| 640 | 91.9 ms | 10.9 | 62.7 ms | 15.9 | 0.566 | 0.771 / 0.469 |

- **推荐默认 320**（android-build 现在也是 320）：手机 1 线程检测大概率落在百毫秒级（真机实测为准），
  适合异步每 N 帧/定时一次；VO 不等检测。
- **若手机实测 320 很快（如 <60ms）且想做更准的语义标签**，换 416：clean mAP50 +0.05，室内小物
  提升明显（cup 0.433→0.518，bottle 0.221→0.281，laptop 0.657→0.729，chair 0.304→0.362）；
  host 1T 延迟约 1.6×。
- **640 仅用于关键帧/按需高精度**（clean mAP50 0.566；COCO128 0.593）。host 1T 91.9 ms，手机
  可能 0.5 s 级，非实时。
- **置信度**：默认 0.25 时 clean val 上 P≈0.67–0.68；**0.35 时 P≈0.77–0.78**（R 320:0.334、
  416:0.397、640:0.469）；0.50 时 P≈0.85–0.88，R 仅 0.27–0.39。语义地图对象建议 **0.35 左右**
  起调，减少假对象；需要召回更多可 0.25–0.30。可把阈值做成可调/按类别调整（如 person 0.25，
  chair/book 0.40）。
- **类别可靠性**（clean val2017-mini256，640，AP50）：person 0.755、tv 0.756、laptop 0.733、
  sink 0.729、bed 0.745、toilet 0.957、mouse 0.809、suitcase 0.703、couch 0.601、cup 0.605、
  dining table 0.575、potted plant 0.546、chair 0.416、bottle 0.364、book 0.264、backpack 0.182、
  handbag 0.157、remote 0.075； scissors 0.0。**书架/纸箱/托盘/叉车/货架不是 COCO 类**，
  不会被检出。语义地图 MVP 应把这些当“COCO 常见物体提示”，不要当仓库全量语义。
- **语义地图关联提示**：用 `nx1..ny2` 映射到当前帧图像坐标，或直接用像素框；只在框内**可见
  3D 点足够**（例如 ≥8 个）时把对象中心取为这些点中位数，并记录 `linked_points`、`confidence`
  （score、点数、点分布）；点数不足用框中心射线×近邻深度（标低置信度），不要伪装成精确 3D 框。
  对象 id 可用 (class_id + 空间近邻/时间 IoU 匹配) 关联跨帧；检测对象只覆盖 COCO 80 类。
- **线程**：`cfg.num_threads=1`（当前 v2.0 用法）；2 线程 host 约 1.4–1.7× 但会与 VO 抢 2 个
  vCPU，手机更明显，除非实测有富余，否则保持 1。

## 7. 已验证（host / 交叉编译）

- `g++ 9.4 -std=c++17 -O2 -Wall -Wextra -Wpedantic` 编译通过（host CLI + tests + CMake 构建）。
- **NDK 26.2.11394342 `aarch64-linux-android29-clang++`**（`-std=c++17 -O2 -fPIC -Wall -Wextra`）
  针对 OpenCV Android SDK 4.10.0 头文件编译 `src/yolo_detector.cpp` → **0 warning、0 error**；
  产物 `build/yolo_detector_arm64.o`（113,328 bytes），`llvm-nm -C` 可见 `load/loadFromMemory/
  detect/applyClassAwareNMS` 等符号。命令记录在 `REPORT.md` 第 8 节。
- Android 现有复制文件（`cpp/semantic/...`）与当前本目录版本 SHA-256 一致：
  hpp `a988c21fb32b7f84...`、cpp `3c131404b509aca7...`（2026-12-28 核对）。
- 自测 93/93 PASS；bus.jpg@640 与 Ultralytics 参考框逐项一致；clean val 交叉核对见 REPORT。
- **未由 semantic-dev 验证**：APK 实际构建/安装/真机/模拟器 YOLO 运行（由 android-build 完成并
  报告）；手机 FPS 未测，勿把 host 数字写成手机性能。

## 8. 常见坑

1. **`input_size` 必须与模型匹配**：320 模型传 416/640 会 shape mismatch（DNN 报错，`detect`
   返回 false + err，不会崩）；`loadFromMemory` 时务必显式设置。
2. **RGBA vs BGRA**：Android Bitmap 的 ARGB_8888 在 C++ 里若按 `cv::Mat` 读是 RGBA 顺序，
   请先 `cvtColor(RGBA2BGR)`；或直接传 Y 平面灰度（最推荐）。本模块的 CV_8UC4 按 **BGRA** 处理。
3. **OpenCV 版本**：必须 4.10.0（Android SDK 现有版本）。OpenCV 4.2 无法加载 YOLOv8 ONNX（已在
   Ubuntu 20.04 实测：`getMatFromTensor` 空 tensor 断言）；不要降级。
4. **不要每帧一大 JSON**：JNI 走 `float[]` 紧凑协议；标签由 `labelEn/labelZh` 或 JSON 查表；日志
   只在状态变化时打，避免 logcat 刷屏拖慢。
5. **生命周期**：`nativeDestroy` 在 Activity/Engine 销毁时调用；`YoloHandle` 内含 mutex，删除前
   确保检测 executor 已停止（现有 v2.0 有 `shutdownNow` 逻辑，遵循它）。
6. **许可**：YOLOv8n ONNX 为 AGPL-3.0；APK 中放入 assets 即分发 AGPL 作品。务必在 App 关于/开源
   许可页与源码包中保留 `AGPL-3.0` 文本与 Ultralytics 归属，或使用商业授权。详见
   `models/THIRD_PARTY_LICENSES.md`、`models/AGPL-3.0.txt`、`results/model_provenance.json`。
7. **模型文件改名**：别把 `yolov8n-320.onnx` 改名成 `yolov8n.onnx` 后依赖自动推断（会按 640 处理）；
   改名的同时显式传 `input_size=320`。
8. **失败降级**：`load()` 失败、`detect()` 失败、解码/设备不支持都不要让 SLAM 崩；显示
   “YOLO 不可用/检测失败”、继续 VO/GLES。`Detection` 不保证每帧有目标；空结果 `ok=true` 属正常。
9. **COCO 局限**：货架/纸箱/托盘/叉车/标签/地堆等仓库类不在 COCO-80；不要将它们误标或伪造。
   若需仓库专属语义，需要对 YOLOv8n 在仓库数据上微调（本任务未做）或增加专门模型。

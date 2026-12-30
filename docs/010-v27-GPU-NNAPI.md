# 010 — v27：可配置手机 GPU/NNAPI 推理（ONNX Runtime + NNAPI EP）设计

日期：2026-12-30｜基线：v26.0.0/code38（`c5f216a`）｜目标：v27.0.0/code39
用户要求：**调用手机 GPU 版本也做，手机端可配置选择。**

## 1. 目标与范围

- 将 **手机端可配置的推理加速** 接入两个 CPU-DNN 大头，不改算法/模型/文件主格式：
  1. **本机稠密深度**（MiDaS v2.1 small 256；可选 DA V2 518）——`dense_ondevice`。
  2. **语义 2D 分割**（home24 DeepLab 25 类 / warehouse7 UNet 7 类）——`semantic_seg_core`。
- 后端选项（Core「工具 → 推理加速」持久化到 `SharedPreferences("xunjing_v27").infer_backend`）：
  - **CPU（默认）**：原 OpenCV DNN CPU，路径与 v26 完全一致（回归基线）。
  - **NNAPI（手机加速·实验）**：ONNX Runtime Android 1.19.2 + Android NNAPI EP（尝试 GPU/NPU/DSP，由手机驱动决定）；任一步失败自动降级（见 §3）。**不保证 NNAPI 真用 GPU**；AVD/无加速器设备可能走 CPU/reference 或失败回退。
  - **ORT CPU（对比）**：ONNX Runtime CPU 执行；用于对比/验证与回退目标，不调用 GPU。
- 不在本次范围：OpenCV 重编 OpenCL、TFLite 转换、Qualcomm QNN、Vulkan TSDF/Marching Cubes、GPU 上的 SLAM/BA/回环/ikd（这些不是先要做的；见 `docs/009-GPU加速可行性评估.md`）。
- **诚实边界**：当前没有物理手机（arm64 未运行）；AVD 的 NNAPI 不是手机 GPU。**真机 GPU 加速比未验证，不承诺 GPU 一定被选中/一定更快**；本次必须可测的是：配置持久化、ORT 路径正确、NNAPI 失败自动回退、实际后端如实记录、CPU 默认不回归。

## 2. 技术接入

### 2.1 依赖（vendored，offline build）
- ONNX Runtime Android **1.19.2** AAR（Maven Central `com.microsoft.onnxruntime:onnxruntime-android:1.19.2`，27,755,682 B，MIT）：
  - C++ headers → `app/src/main/cpp/third_party/onnxruntime/include`（`onnxruntime_cxx_api.h`/`c_api.h`/`nnapi_provider_factory.h` 等，附 LICENSE）。
  - `libonnxruntime.so`：arm64-v8a 17,575,696 B，x86_64 20,338,608 B → `app/src/main/jniLibs/<abi>/libonnxruntime.so`。
  - 没有引入 `onnxruntime4j_jni.so`（不用 Java ORT API；只走 C++ API）。
- APK 预计增大 ~18–20MB/ABI（arm64 204.9→约 222MB，x86 239.3→约 259MB）；AAR 不进 APK 本体。
- CMake `mono_slam`：include third_party ORT、`XUNJING_HAVE_ORT=1`、link `jniLibs/${ANDROID_ABI}/libonnxruntime.so`。
- dense 构建脚本：加 ORT include/lib、`-DXUNJING_HAVE_ORT=1`、`-lonnxruntime`，NDK 重建 2 ABI `libdense_ondevice.so`；`NEEDED` 包含 `libonnxruntime.so`。

### 2.2 后端选择与自动回退

`InferenceBackend.java`：常量 `CPU=0, NNAPI=1, ORT_CPU=2`；`get(ctx)` 默认 CPU；`set`；`label/shortLabel/describeActual/noteFor`；prefs `xunjing_v27/infer_backend`。
Core `工具 → 推理加速（稠密深度 / 语义 2D）` 三个 chip：`● CPU（默认）` / `○ NNAPI（加速·实验）` / `○ ORT CPU（对比）`；点击即保存；note 显示当前选择与说明；`技术详情` 保留完整边界（NNAPI 实验、自动回退、GPU 未真机验证、AVD 不代表手机 GPU）。
- **实际回退链**（dense 与 semantic 各自独立实现、相同语义）：
  - 请求 CPU → OpenCV CPU（原路径）。
  - 请求 ORT_CPU → ORT CPU session；若加载/推理失败 → OpenCV CPU (`opencv_cpu_fallback`)。
  - 请求 NNAPI → 先以 NNAPI EP 创建 ORT session；若创建失败 → ORT CPU session (`ort_cpu_fallback`)；若 NNAPI session 推理时异常 → 尝试 ORT CPU；再失败 → OpenCV CPU (`opencv_cpu_fallback`)。
  - 实际后端写入：日志、native 结果 JSON、`dense_meta.json` 的 `inference_backend`、`semantic_map.json` 的 `inference_backend`/技术详情。
  - 注意：NNAPI EP 本身可能把不支持算子分区到 CPU；`actual=nnapi` 只表示 **ORT 成功以 NNAPI EP 运行**，不等于“全程 GPU”。**不设置 `NNAPI_FLAG_CPU_DISABLED`**（避免一票不支持就让整模型失败）；这是一个明确的权衡。

### 2.3 dense（MiDaS / DA V2）
- `Options` 增 `infer_backend`；`Result`/meta 增 `inference_backend{requested,actual,note}`；`depth_source` 仍写模型/预处理；`depth_backend` 记录实际。
- `MidasRunner`：
  - 保留 OpenCV `readNetFromONNX` + `DNN_BACKEND_OPENCV`/`DNN_TARGET_CPU` 作 CPU 路径。
  - ORT：`Ort::Env` + `Ort::SessionOptions`（intra threads 2, `ORT_ENABLE_ALL`）；NNAPI 用 `OrtSessionOptionsAppendExecutionProvider_Nnapi(options, 0)`；再 `Ort::Session`.
  - 输入/输出名：MiDaS `0`→`797`；DA `pixel_values`→`predicted_depth`；输入 NCHW float（同 CPU 预处理：BGR→RGB、INTER_CUBIC 到 256/518、/255、ImageNet mean/std）；输出 raw disp `[1,H,W]` → `z_rel=1/max(disp,1e-3)` + bilinear 到源图，与 CPU 完全同公式。
  - 若 ORT 推理抛异常：按回退链换后端重试；成功后继续原对齐/MV/平面/TSDF/MC；失败不写半成品/不崩溃，`ok=false` 明确错误。
  - JNI：保留旧 4 参 `nativeReconstruct`（CPU）；新增 `nativeReconstructBackend(..., jint backend)`；`OnDeviceDenseJob` 读预 pref 传入，解析 requested/actual 写 meta/日志/状态。
- 注意：当前 JNI 返回 JSON 的 `depth_model` 字段仍应是实际加载模型；新增 backend 字段避免旧解析破坏。

### 2.4 semantic（home24 / warehouse7）
- `semantic_seg_core`: `runSegment(..., backend=0)`；cache key 含 backend；CPU 原路径不变；ORT 路径 NCHW 输入 [1,3,240,320]（RGB、/255、ImageNet mean/std），输出 `probs` [1,25/7,240,320]；argmax+conf、mean_probs/mean_conf、pre/fwd/post/load/total/cached 统计与原一致。
- ORT 输出 flatten 到 `C×H×W`，postprocess 逐像素同 CPU；`mean_conf`、`mean_probs` 一致；不同后端浮点差异允许极小（报告对比）。
- `seg` JNI：保留旧 `nativeSegmentHome/Warehouse`（CPU），新增 `...Ex(..., jint backend)`；JSON/日志 `backend_requested/backend_actual`。
- `SemanticMapEngine.generate` 加重载带 backend；旧 5 参委托 CPU；每帧调 Ex；`Result`/`semantic_map.json` 记录 `inference_backend{requested,actual,note}`；日志 `SEMANTIC_BACKEND`；`SemanticMapActivity` 读 `InferenceBackend.get(this)`，`技术详情` 显示「推理后端：请求 … · 实际 …」；如回退则明确。
- 语义 3D 提升/投票/对象逻辑不改；后端只影响 2D mask。

## 3. 验证计划（AVD + 真实限制）
1. **构建**：v27.0.0/code39 x86 bench + arm64；检查 APK 携带 `libonnxruntime.so`（两 ABI）与 dense NEEDED；`libmono_slam.so` NEEDED 含 libonnxruntime。
2. **CPU 默认回归**：默认 pref=CPU；语义/稠密仍走原 OpenCV 路径，结果与 v26 一致（v26 数值：semantic home24 on 032013 12 objects 15628/16980；dense 38/38 V16980 T29115）。
3. **ORT CPU 对比**：Core 选 `ORT CPU` → 语义生成与稠密各跑一次；对比结果/耗时；验证 ORT 路径正确。
4. **NNAPI 请求**：Core 选 `NNAPI` → 语义/稠密；记录 actual：`nnapi`（若 AVD NNAPI 可用）/`ort_cpu_fallback`/`opencv_cpu_fallback`；验证不崩溃、自动回退、日志/meta/技术详情如实。**AVD 上即使 actual=nnapi 也不能代表手机 GPU**。
5. **持久化/选择**：Core 切后端、杀进程重开仍保持；语义/稠密读取生效；实际后端字段可查。
6. **未测**：物理 MI 8 SE/arm64 运行、真实 GPU/NPU 被 NNAPI 选中、加速比、温升/功耗、APK 内存峰值；NNAPI 只做“尝试与如实记录”，不承诺加速。

## 4. 文件/交付
- 代码：`InferenceBackend.java`、Core 选择器；ORT headers/libs；`semantic_seg_core.*`/`semantic_seg_jni.cpp`/`SemanticSeg.java`/`SemanticMapEngine.java`/`SemanticMapActivity.java`；`dense_ondevice.cpp`/`dense_ondevice_core.hpp`/`ondevice_jni.cpp`/`OnDeviceDense.java`/`OnDeviceDenseJob.java`；CMake/dense build script。
- 交付：`v27.0.0-core`（arm64/x86 bench、README_V27、REPORT_V27、verification、SHA256SUMS、zip）；`docs/v27/{dense,semantic}`；artifacts v27 + AVD 日志/截图。
- 验收真相：**CPU 默认稳定；NNAPI 是真实接入的实验路径（ORT NNAPI EP），失败自动回退；实际后端如实记录；真机 GPU 未验证。**

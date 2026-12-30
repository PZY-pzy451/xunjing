# v27 GPU 加速：ONNX Runtime + NNAPI 可配置推理（CPU / NNAPI / ORT CPU）

**日期**：2026-12-30｜**版本**：v27.0.0 / code39｜**基线**：v26.0.0/code38（`c5f216a`）
**用户要求**：调用手机 GPU 版本也做，手机端可配置选择。

**结论**：已把 **ONNX Runtime Android 1.19.2 + NNAPI EP / ORT CPU** 真正接入两个 CPU-DNN 大头——**本机稠密深度（MiDaS 256 / 可选 DA 518）** 与 **语义 2D 分割（home24 / warehouse7）**；Core「工具 → 推理加速」可持久化选择 **CPU（默认）/ NNAPI（手机加速·实验）/ ORT CPU（对比）**；NNAPI 失败自动回退 ORT CPU→OpenCV CPU；实际 backend 写入日志/`dense_meta.json`/`semantic_map.json`/语义技术详情/状态行。**API35 AVD 实测**：CPU 默认不回归（稠密 V16,980/T29,115 与 v26 完全同；语义 12 物体同）；**ORT CPU 更快**（语义 6.31s→3.25s，~1.9×；稠密总 27.11→19.81s、depth 10.80→4.25s）；**NNAPI 真实执行成功但 AVD 上更慢**（语义 15.29s；稠密 44.11s；actual=nnapi）。**真机（MI 8 SE/arm64）未运行；NNAPI 是否选中手机 GPU、真机加速比/温升/内存均未验证；不宣称用了 GPU 或加速成功。** `actual=nnapi` 只表示 ORT+NNAPI EP 会话创建并推理成功，NNAPI 可由驱动调度 GPU/NPU/CPU，且可能把算子分区到 CPU。

## 1. 交付
- `视觉仓储_手机采集APK/v27.0.0-core/`：
  - `xunjing-v27-arm64-v8a.apk` **222,532,520B** sha256 `11ea16bc8bd4a37436dc89c86b3fb7b1aa5ecd2e9c3e8b963b289758d98b570d`（仅 arm64；未真机；+~17.6MB ORT）
  - `xunjing-v27-bench-x86_64.apk` **259,689,959B** sha256 `17a505894158115f1e3e32ab404c566f325b4bf57083c2c995aa85bc6efb9ff4`（API35 AVD）
  - `xunjing-v27.0.0-arm64.zip`、README_V27_GPU.md、REPORT_V27.md、verification.json、SHA256SUMS、preview、charuco、optional_da_v2、ONNXRuntime-LICENSE.txt
- 版本 27.0.0/code39；APK 增约 18–20MB/ABI：`libonnxruntime.so` arm64 17,575,688B / x86_64 20,338,600B（packaged；MIT，ORT 1.19.2 AAR 27,755,682B）；dense lib 0.4.0-v27（x86 393,408B sha `6b0275fd…1ed8`；arm64 350,424B sha `51a7a1b3…f5b5`，prebuilt）；mono_slam 语义 1.1.0-v27。
- 设计：`docs/010-v27-GPU-NNAPI.md`；证据：`build-logs/v27/device-run/` + `docs/v27/{dense,semantic}`。

## 2. 实现要点
- **依赖**：ORT Android 1.19.2（C++ headers + `libonnxruntime.so` 两 ABI；**不用** Java ORT）。CMake mono_slam 加 ORT include/link/`XUNJING_HAVE_ORT=1`；dense `build_ndk.ps1` 加 ORT include/lib/-lonnxruntime 并重建 2 ABI。
- **InferenceBackend.java**：CPU=0/NNAPI=1/ORT_CPU=2；prefs `xunjing_v27/infer_backend` 默认 CPU；Core 三 chip `● CPU` / `○ NNAPI` / `○ ORT CPU` + 当前说明；`技术详情` 原文保留并增 GPU 说明。
- **回退链**（dense/semantic 各自实现、语义一致）：CPU→OpenCV CPU；ORT_CPU→ORT CPU 失败→OpenCV CPU；NNAPI→NNAPI EP 失败→ORT CPU→OpenCV CPU；实际值 `nnapi`/`ort_cpu`/`ort_cpu_fallback`/`opencv_cpu`/`opencv_cpu_fallback`；NNAPI flags=0（不强制 FP16/NCHW/CPU_DISABLED）；回退原因写入 note/fallback_reason、日志、meta、技术详情；不静默。
- **dense**：`MidasRunner` 三后端；ORT I/O 名动态读取（MiDaS `0`→`797`；DA `pixel_values`→`predicted_depth`）；预处理/反演公式同 CPU；`Options.infer_backend`；`Result`/meta/result JSON 写 `inference_backend`；JNI 旧 4 参保留 CPU，新 `nativeReconstructBackend(...,jint)`；OnDeviceDenseJob 读 pref/写 meta/日志/状态；`DENSE_BACKEND`；`depth_model` 修正确实际模型；`versionString 0.4.0-v27`。
- **semantic**：`runSegment(...,backend=0)`，cache key 含 backend；ORT [1,3,240,320]→[1,C,240,320]；CPU 原路径保留；JNI 新 `nativeSegmentHomeEx/WarehouseEx`；`SemanticMapEngine.generate(...,backend)` 逐帧调 Ex；`semantic_map.json` 顶层 `inference_backend{requested,actual,counts,fallback,fallback_reason,note,schema}`；日志 `SEMANTIC_BACKEND`/`SEG_OK ... backend=req/actual`/`SEG_FALLBACK`；SemanticMapActivity 状态行「推理 …」+ 技术详情首行；旧 5 参生成委托 CPU；`semantic_seg_core 1.1.0-v27`。
- **未改**算法：模型权重、MiDaS 对齐/MV/平面/TSDF/MC、语义 3D 提升/投票/对象、回环、ikd 全未改；只换 DNN 执行后端。

## 3. AVD 实测（API35 x86_64，v27 code39；模拟器软件 GPU，非手机 GPU）
### 语义（同一地图 map_20261230_042854，home24，38 views，16,980 候选）
| 请求 | 实际 | known/unknown/objects | ms |
|---|---|---|---:|
| CPU | cpu→opencv_cpu (38) | 15,628 / 1,352 / 12 | **6,314**（v26 6,189） |
| ORT CPU | ort_cpu→ort_cpu (38) | 15,628 / 1,352 / 12 | **3,247 / 3,113**（~2× faster；fwd 43–67ms vs CPU 120–155ms） |
| NNAPI | nnapi→nnapi (38) | 15,628 / 1,352 / 12 | **15,291**（首帧 fwd 331.8ms；AVD 更慢） |
- `SEMANTIC_MAP_OK ms=6314 backend=cpu/opencv_cpu`；`ms=3247 backend=ort_cpu/ort_cpu`；`ms=15291 backend=nnapi/nnapi`；`semantic_map_042854_ortcpu.json` 顶层 `inference_backend.actual=ort_cpu`, counts{ort_cpu:38}, fallback=false；技术详情/状态行显示。
- 另 CPU 在新 map 054057（ORT CPU 稠密输出 16,894 点）生成：candidates16,894→known15,703/unknown1,191/objects5/6,322ms actual opencv_cpu（CPU 路径仍工作；不同几何→对象数不同）。

### 稠密（MiDaS 256，38KF，maxDim128）
| 请求 | 实际 | V/T | total | depth_inference | tsdf |
|---|---|---|---:|---:|---:|
| CPU（默认）| opencv_cpu | **16,980 / 29,115** | **27,107 ms** | 10,795 | 8,884 |
| ORT CPU | ort_cpu | 16,894 / 29,558 | **19,811 ms** | **4,252** | 8,297 |
| NNAPI | nnapi | 16,897 / 29,566 | 44,106 ms | 28,251 | 8,302 |
- v26 CPU baseline：27,623ms / V16,980 T29,115；v27 CPU 与 v26 V/T **完全同**（不回归）。
- ORT CPU depth ~**2.54×** faster（4.25s vs 10.80s）；total ~**1.37×**（27.11→19.81s）。NNAPI AVD 可执行但显著更慢（44.11s）。
- **V/T 有微差**（CPU 16,980/29,115；ORT 16,894/29,558；NNAPI 16,897/29,566）——浮点后端差影响 TSDF/MC，**非位级相同，无 GT 精度评估**。
- `dense_meta_*.json` 实测 `inference_backend{requested,actual,fallback:false,note,...}`；`depth_source` 写入实际后端；`DENSE_BACKEND stage=depth_done requested=... actual=... depth_ms=...`；`ONDEVICE done ... backend=...->... fallback=false`；AVD 无 FATAL/OOM。

### Core/持久化
- `01-core-infer-selector.png`（CPU 选中）、`02-core-ortcpu-selected.png`（ORT CPU）；切换后 force-stop 重开保持（ORT CPU/NNAPI 均验证）；`技术详情` 有 GPU/NNAPI 说明与真实后端未真机验证声明。

## 4. 未测/风险（关键）
1. **真机 GPU 未验证**：arm64/MI 8 SE 未跑；NNAPI 真机是否用 GPU/NPU、加速比、温升、功耗、内存均未知；`actual=nnapi` 不代表 GPU；AVD 上 NNAPI 更慢（很可能 CPU/reference）。
2. **回退分支未在 AVD 触发**（NNAPI 成功）；已实现+编译/语法检查；没有做强制失败/异常回退的 AVD 测试；ORT CPU 直接选中已验证；CPU→OpenCV 验证。
3. **数值差异**：语义统计一致；稠密 V/T 微差；未做 mask/顶点逐元素 diff、未做精度 GT。
4. **DA V2 518 的 ORT/NNAPI 未测**（99MB 外部模型；同路径 I/O 动态读）；设备未验证。NNAPI 对 DeepLab/UNet/MiDaS 的算子分区未分析；flags=0 允许 NNAPI 回 CPU 分区。
5. **APK 增大**（+18–20MB/ABI）；ORT AAR MIT license 附；NNAPI/ORT CPU 可能占用更多内存；AVD 无 OOM 不等于真机。
6. 沿袭 v26：3D 语义无 GT、home24 mIoU .1623 实验/中低、warehouse7 合成域、回环非实时引擎内、ikd 非完整规划、tbc 未估/非米制等。
7. 未在 v27 重跑 route.blocked/近点拒绝 dialog/live 相机；v26 证据仍有效但非 v27 重测。

## 5. 手机端选择与真机建议
- Core → 工具 → **推理加速**：`CPU`（默认稳定，原路径）/ `ORT CPU`（AVD 更快；不调用 GPU；真机未必）/ `NNAPI`（尝试手机 GPU/NPU，实验；失败自动回退；以日志/meta 的 actual 为准）。
- 真机（MI 8 SE）对比方法：同一 map 分别跑 CPU / ORT CPU / NNAPI 的语义+稠密；记录 `SEMANTIC_MAP_OK ms/backend`、`ONDEVICE done ms/depth_ms/backend`、`semantic_map.inference_backend.actual`、`dense_meta.inference_backend.actual`；若 NNAPI 未变快/回退，选 ORT CPU 或 CPU。**AVD 数据不能外推到手机。**

## 6. 证据
`build-logs/v27/device-run/{01-core-infer-selector.png,02-core-ortcpu-selected.png,03-semantic-ortcpu.png,04-semantic-nnapi.png,06-dense-nnapi-result.png,07-dense-ortcpu-result.png,08-semantic-cpu-result.png,09-semantic-cpu-042854.png,10-semantic-ortcpu-042854.png,11-dense-cpu-result.png,*-logcat.txt,dense_meta_*.json,semantic_map_042854_ortcpu.json}`；`docs/v27/dense/*`、`docs/v27/semantic/*`；`docs/010-v27-GPU-NNAPI.md`。

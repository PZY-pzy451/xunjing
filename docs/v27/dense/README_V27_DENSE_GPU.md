# v27-A — 本机稠密深度接入 ONNX Runtime 1.19.2（NNAPI EP / ORT CPU）+ 自动回退

日期：2026-12-30｜分支任务：`task-90`（v27-A）｜执行者：gpu-dense-v27
范围：**dense_ondevice 的深度推理（MiDaS v2.1 small 256 / 可选 DA V2 518）**。语义 2D、Core/Stream/World/CMake/mono_slam 不在本任务。
**本任务未运行 AVD/gradle；AVD 实测由 lead 做。** 下面是构建/静态检查事实、代码改动与 AVD 验收步骤。

## 1. 交付/改动文件

| 文件 | 改动 |
|---|---|
| `xunjing/slam-research/dense_ondevice/src/dense_ondevice_core.hpp` | `Options.infer_backend`（0=CPU 默认/1=NNAPI/2=ORT CPU）；`Result` 增 `requested_backend/requested_backend_name/actual_backend/backend_fallback/backend_note/depth_model_name/depth_input` |
| `.../src/dense_ondevice.cpp` | 重写 `MidasRunner`：OpenCV CPU（原路径）+ ORT NNAPI + ORT CPU；`#ifdef XUNJING_HAVE_ORT` 守卫；失败自动回退；`DENSE_BACKEND` 日志；元数据 `inference_backend` + `depth_source` 实际后端；结果 JSON 新字段；`versionString` → `xunjing-dense-ondevice 0.4.0-v27`；host CLI `--infer-backend` |
| `.../src/ondevice_jni.cpp` | 保留 4 参 `nativeReconstruct`（backend=0，CPU 旧语义）；新增 `nativeReconstructBackend(..., jint backend)`；result/error JSON 带 requested/actual/fallback/note；`depth_model` 改为实际模型名（修旧硬编码 MiDaS） |
| `.../scripts/build_ndk.ps1` | 加 ORT include/lib、`-DXUNJING_HAVE_ORT`、`-lonnxruntime -llog`；构建后同步复制到 `app/src/main/jniLibs/<abi>/libdense_ondevice.so`（**不碰 libonnxruntime.so**） |
| `xunjing/android/app/src/main/java/com/xunjing/slam/OnDeviceDense.java` | 新增 `nativeReconstructBackend(String modelPath, String datasetDir, String outDir, int maxDim, int backend)`（旧方法保留） |
| `.../OnDeviceDenseJob.java` | 读 `InferenceBackend.get(ctx)` → 传 `nativeReconstructBackend`（缺符号时退旧 4 参 CPU）；解析 requested/actual/fallback/note；写 meta/run `inference_backend`、AppLog `DENSE_BACKEND`、stage/message/lastSummary 含 actual；旧 CPU 路径默认不变 |
| `app/src/main/jniLibs/{x86_64,arm64-v8a}/libdense_ondevice.so` | 新 ORT 版（大小/hash 见 §3） |
| `prebuilt/{x86_64,arm64-v8a}/libdense_ondevice.so` | 同 hash 同步 |
| `docs/v27/dense/{README_V27_DENSE_GPU.md,verification.json,evidence/*}` | 本文件、验证与构建日志 |

未改：Core/Stream/World*/Semantic*/CMake/mono_slam_jni/InferenceBackend/任何 `libonnxruntime.so`（哈希未变）。

## 2. 后端语义（requested → actual）

`Options.infer_backend` / Java `InferenceBackend`：`0=CPU`（默认，原 OpenCV DNN CPU）、`1=NNAPI`、`2=ORT_CPU`。

| requested | 尝试顺序 | 成功时 actual | 备注 |
|---|---|---|---|
| `cpu` (0) | OpenCV DNN CPU（**原 load/infer 代码路径**） | `opencv_cpu` | 与 v26 CPU 行为一致；不加载 ORT |
| `ort_cpu` (2) | ORT CPU（`SessionOptions` intra-op threads=2/inter-op=1）→ OpenCV CPU | `ort_cpu` 或 `opencv_cpu_fallback` | ORT load/infer 失败自动回 OpenCV |
| `nnapi` (1) | ORT NNAPI EP（`OrtSessionOptionsAppendExecutionProvider_Nnapi(so, 0)`，flags=0）→ ORT CPU → OpenCV CPU | `nnapi` / `ort_cpu_fallback` / `opencv_cpu_fallback` | NNAPI session 创建失败或 Run 失败都会回退；不崩溃/不清零 |
| 任意 ORT 请求，host 构建未编 ORT | OpenCV CPU | `opencv_cpu_fallback` | note 写明 `built without ORT (host)` |

- 每次回退都追加 `backend_note`（含原始错误）；`backend_fallback=true`。
- `actual=nnapi` 只代表 **ORT NNAPI EP session 接受并成功跑完**，**不代表 GPU 被选中**（Android NNAPI 驱动可能选 CPU/DSP/GPU）；不宣称 GPU 加速。
- **NNAPI 失败可能发生在 Run 阶段**：`infer()` 捕获后转 ORT CPU（`ort_cpu_fallback`）再 OpenCV（`opencv_cpu_fallback`）；若中途回退，后续帧用回退后端，`actual` 反映最终实际后端，`note` 保留原因。
- 所有失败返回明确 error（JNI `ok=false` 带 requested/actual/note），不崩溃；不把失败伪装为成功后端。

### 2.1 预处理/后处理一致性
- CPU 路径：原 `BGR→RGB`、`INTER_CUBIC` 到 `256/518`、`/255`、ImageNet mean `[.485,.456,.406]` / std `[.229,.224,.225]`、`blobFromImage` NCHW；输出按原逻辑 reshape → `INTER_LINEAR` 到原图 → `z_rel=1/max(disp,1e-3)`。
- ORT 路径：使用 **同一套** OpenCV 预处理（同 resize/mean/std/blobFromImage）后 `CreateTensor<float>` [1,3,N,N] 喂给 ORT；ORT 输出按 `GetTensorTypeAndShapeInfo().GetElementCount()` 校验为 `N*N` 后拷贝 → 同一 `dispToZrel`（同 `INTER_LINEAR` + `1/max(disp,1e-3)`）。
- ORT 输入/输出名**从 session 实际读取**（`GetInputNameAllocated(0)`/`GetOutputNameAllocated(0)`）而不是硬编码；MiDaS 期望 input `0` / output `797`，DA V2 期望 `pixel_values`/`predicted_depth`（lead 提供）；实际名不符也能兼容。
- **CPU requested 路径保持原实现**（`loadOpenCv`/`inferOpenCv` 原逻辑与 `cv::setNumThreads(1)`）。ORT/NNAPI 结果可能与 OpenCV 有 FP 级差异；**不承诺逐位一致**，需 AVD 对比 V/T、depth_alignment。

### 2.2 日志 / 元数据 / 结果字段
- 日志（Android tag `XjDense`；host stderr）：`DENSE_BACKEND stage=load|model_ready|depth_done|infer requested=... actual=... fallback=0|1 note=...`；回退另外带 `stage=fallback from=nnapi to=ort_cpu|opencv_cpu`。
- `dense_meta.json`：新增
  - `inference_backend{requested,actual,fallback,requested_code,ort_version:"1.19.2",note}`
  - `depth_source` 使用实际后端（如 `ONNX Runtime 1.19.2 NNAPI EP` / `ONNX Runtime 1.19.2 CPU (fallback from NNAPI)` / `OpenCV DNN CPU (fallback from ORT/NNAPI)` / `OpenCV DNN CPU`）
  - `depth_model`/`depth_input` 保持实际模型（MiDaS/DA）
- JNI/`ondevice_result.json`：新增 `requested_backend, actual_backend, backend_fallback, backend_note, inference_backend{requested,actual,fallback,ort_version}`；`depth_model` 改为实际模型（修旧硬编码 MiDaS）；`depth_input`。
- `ondevice_run.json`：新增 `inference_backend`。
- `OnDeviceDenseJob` 的 `stage`/`message`/`lastSummary`/AppLog/`ONDEVICE done` 含 `backend=requested->actual`；UI 状态行/摘要显示 `推理 <label>（actual）`。
- `nativeReconstruct` 4 参仍接受并强制 backend=0；新 5 参 `nativeReconstructBackend` 才读 backend。若旧 `.so` 没有新符号，Java 捕获 `UnsatisfiedLinkError` 回退旧 4 参 CPU 并记日志。
- 版本：`versionString()` → `xunjing-dense-ondevice 0.4.0-v27 (...)`。

## 3. NDK 构建结果（已实际执行）

命令（PowerShell；脚本在中文路径下需设置 ASCII `X:` 环境变量，见 §5）：
```
$env:XUNJING_NDK='X:\.toolchains\sdk\ndk\26.2.11394342'
$env:XUNJING_OPENCV_SDK='X:\.toolchains\opencv-android-sdk\OpenCV-android-sdk\sdk\native'
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_ndk.ps1
```
NDK r26.2 clang 17.0.2，`--target x86_64-linux-android29 / aarch64-linux-android29`，`-DXUNJING_HAVE_ORT`，`-I app/src/main/cpp/third_party/onnxruntime/include`，`-L .toolchains/ort/extracted/jni/<abi> -lonnxruntime -llog`。

| ABI | libdense_ondevice.so size | SHA-256 | NEEDED（关键） | JNI 符号 |
|---|---:|---|---|---|
| x86_64 | 393,408 B | `6b0275fd3438a2340915a1e4c74fa2de5c3d275301150583ab723366cfbd1ed8` | `libopencv_java4.so`, **`libonnxruntime.so`**, `liblog.so`, `libc++_shared.so` … | `nativeReconstruct`, `nativeVersion`, **`nativeReconstructBackend`** |
| arm64-v8a | 350,424 B | `51a7a1b3b686bc122dda2860e5696989d43c66afac8d1ad6652f06b8ee6ef5b5` | 同上 | 同上 |

- 两 ABI 的 `prebuilt/<abi>/libdense_ondevice.so` 与 `app/src/main/jniLibs/<abi>/libdense_ondevice.so` **同 hash**（构建脚本自动复制）。
- ORT 符号：`OrtSessionOptionsAppendExecutionProvider_Nnapi@VERS_1.19.2`、`OrtGetApiBase@VERS_1.19.2` 为 UND（由 `libonnxruntime.so` 提供）；`DENSE_BACKEND`/`ort_cpu_fallback`/`opencv_cpu_fallback`/`ONNX Runtime 1.19.2 NNAPI EP`/`0.4.0-v27` 字符串在库内。
- `libonnxruntime.so`（未改，lead 提供）：x86_64 20,338,608 B sha `b52d76067e7709f6f98757d71afc318abf04e814baf5bf0324980cc189614702`；arm64-v8a 17,575,696 B sha `b414d0bab0f1b1fcaf78423c9a8d9b74e15fb44297605861e8eeada325af7bc5`。
- 证据：`evidence/{ndk_build.log,ndk_build_console.log,symbols_and_needed.txt,libs_sha256.txt}`。

**无 ORT 守卫检查**：同一 NDK clang 对 `dense_ondevice.cpp` + `ondevice_jni.cpp` 做 `-fsyntax-only`（不定义 `XUNJING_HAVE_ORT`，无 ORT include/link）→ **exit 0**（`evidence/no_ort_syntax_result.txt`）。host 构建脚本未定义该宏，仍走原 CPU 路径；若 host 传 `--infer-backend 1/2` 会报 `opencv_cpu_fallback`（编译期无 ORT）。
**Java 编译检查**：`javac`（android-35 android.jar + release classes + R.jar，`-source 8 -target 8`）编译 `InferenceBackend/OnDeviceDense/OnDeviceDenseJob` → **exit 0**（`evidence/javac_result.txt`）。
**未做**：本环境 WSL 不可用（`wsl: 无法配置 localhost/NAT`），未运行 host CLI；未跑 gradle/install/AVD（按任务分工，lead 做）。

## 4. AVD 验收步骤（给 lead）

先决：APK 构建包含 `app/src/main/jniLibs/*/libdense_ondevice.so` + `libonnxruntime.so`；`InferenceBackend` 的选择入口（Core UI 或 lead 测试入口）能写 `xunjing_v27/infer_backend`；选后端后再点保存+稠密/重新生成。

1. **CPU 回归（默认 `CPU`）**：对同一已知地图（如 `map_20261230_035926`，38 KF）运行稠密；预期：
   - logcat `DENSE_BACKEND stage=model_ready requested=cpu actual=opencv_cpu fallback=0`；`ONDEVICE done ... backend=cpu->opencv_cpu`；
   - `dense_meta.json.inference_backend.actual="opencv_cpu"`，`depth_source` 含 `OpenCV DNN CPU`；
   - V/T 与 v26 CPU 一致（该地图历史 `16980/29115`，但以实际为准；`depth_ms` 同量级）。**CPU 路径代码未改，若 V/T 变则先查是否误选 backend 或 ORT fallback。**
2. **ORT CPU**：选 `ORT CPU` → 同地图重跑；预期 `DENSE_BACKEND ... requested=ort_cpu actual=ort_cpu fallback=0`（或 `opencv_cpu_fallback` + note）；meta `actual` 对应；看 `depth_ms` 与 V/T 变化；记录 `depth_alignment`（对齐 inlier/误差）是否变化。若 ORT 无法加载/输出不符，应自动回退而非崩溃。
3. **NNAPI**：选 `NNAPI` → 同地图重跑；预期 `requested=nnapi`，actual ∈ {`nnapi`,`ort_cpu_fallback`,`opencv_cpu_fallback`}；logcat 有 `DENSE_BACKEND fallback ... from=nnapi to=...`（如有回退）；`inference_backend.note` 含失败原因；**无崩溃/无 OOM/结果正常注册**。`actual=nnapi` 只说明 NNAPI EP 接受，**并不证明 GPU 被选中**；API35 AVD 很可能是 fallback/CPU。
4. **元数据核对**：`files/dense_maps/ondevice_<map>/dense_meta.json` 的 `inference_backend`、`depth_source`、`timings_ms.depth_inference`；`ondevice_result.json` 的 `requested_backend/actual_backend/backend_fallback/backend_note`；`ondevice_run.json.inference_backend`；`AppLog`/`logcat` 的 `DENSE_BACKEND`、`ONDEVICE done ... backend=...`。
5. **结果回归**：对比 CPU/ORT/NNAPI 的 V/T、`dense_points.ply`/`dense.xmesh` 是否大致一致（ORT/NNAPI 允许 FP 级差异；若差异大记录 diff 并考虑回退/保留 CPU）；检查 3D 视图正常、无 FATAL/OOM。
6. **可选 DA V2**：push `depth_anything_v2_small_static518.onnx` 到 `files/models/`（同时保留 MiDaS sibling）；重复 2/3；DA 输入 `pixel_values`/输出 `predicted_depth` 由 session 实际名读取；若 NNAPI 不支持会 fallback；**该路径本任务未实测**。
7. **旧库兼容**：用旧版 `libdense_ondevice.so`（无 5 参符号）时 `nativeReconstructBackend` 触发 `UnsatisfiedLinkError` → Java 回退旧 4 参 CPU 并记 `nativeReconstructBackend missing -> legacy CPU path`（本任务未实测该异常分支；新 APK 应有新符号）。

## 5. 未测 / 风险 / 备注

- **未在 AVD/真机运行**：没有 `actual=nnapi`/`ort_cpu` 的真实运行证据；性能/加速比**未知**；不能宣称 NNAPI 比 CPU 快或 GPU 被使用。
- **NNAPI 语义**：ORT 1.19.2 NNAPI EP `flags=0` 允许驱动选择 CPU/GPU/DSP；AVD 软件加速器不可代表真机；`actual=nnapi` ≠ GPU；真机需查 NNAPI 日志/分区。
- **数值差异**：ORT/NNAPI 与 OpenCV DNN 结果可能有 FP 差异；可能改变 V/T、网格、`depth_alignment`；本任务未做 CPU/ORT 输出逐元素对比（无设备）；需 AVD 实测；CPU 路径保持原样。
- **中途回退**：NNAPI Run 失败后切 ORT CPU；`actual` 为最终后端、`note` 记原因；前几帧 NNAPI 与后续 ORT CPU 结果混合，可能有 FP 级不一致；如担心可后续加“失败即整次重跑”策略。
- **DA V2 未设备验证**；输入/输出名与 shape 由 lead 提供；本实现动态读 name、按 `count==N*N` 校验，不符会报错并回退；DA 的 ORT/NNAPI 性能/内存未知（host 78.7s/40KF、~755MB RSS 历史；手机更危险）。
- **APK/内存**：新增 `libonnxruntime.so` 17.6/20.3MB（lead 已放入 jniLibs）；ORT/NNAPI session 额外内存；Mi 8 SE 未测；**没有提速数字**。
- **`versionString` 改为 0.4.0-v27**；JNI 结果 `depth_model` 现在正确反映 DA/MiDaS（旧实现硬编码 MiDaS）；旧测试若 grep 旧版本需更新。
- **构建环境**：`build_ndk.ps1` 默认字面量 `D:\视觉仓储` 在 Windows PowerShell 5.1 读无 BOM UTF-8 脚本会乱码 → 本任务用 `X:` 映射 + `XUNJING_NDK/XUNJING_OPENCV_SDK` 环境变量成功；脚本仍保留原默认值（lead 在正常环境/UTF-8 可用）。本任务未改 `XUNJING_*` 环境要求。
- host CLI 未运行（WSL localhost/NAT 错误）；无 ORT `-fsyntax-only` exit0 只证明守卫路径可编译；host `--infer-backend 1/2` 的回退未运行验证。
- `InferenceBackend` / UI 选择器由 lead 提供；本任务未改；若 AVD 无 UI 入口，可由 lead 设置 prefs 后重跑。

## 6. 证据文件
- `docs/v27/dense/verification.json`
- `docs/v27/dense/evidence/ndk_build.log`、`ndk_build_console.log`、`ndk_x86_64_compile.log`、`ndk_arm64_compile.log`
- `docs/v27/dense/evidence/symbols_and_needed.txt`、`libs_sha256.txt`、`no_ort_syntax_result.txt`、`no_ort_syntax.log`、`javac_result.txt`、`javac.log`

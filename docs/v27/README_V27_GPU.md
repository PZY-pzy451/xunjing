# v27.0.0 / code39 — 可配置手机 GPU/NNAPI 推理（ONNX Runtime 1.19.2 + NNAPI EP / ORT CPU / 原 CPU）

**日期**：2026-12-30｜**基线**：v26.0.0/code38（`c5f216a`）｜**用户要求**：调用手机 GPU 版本也做，手机端可配置选择。
**结论**：已将 **ONNX Runtime Android 1.19.2 + Android NNAPI EP** 真正接入两个 CPU-DNN 大头（**本机稠密深度 MiDaS/DA**、**语义 2D：home24/warehouse7**）；Core「工具 → 推理加速」可持久化选择 **CPU（默认）/ NNAPI（手机加速·实验）/ ORT CPU（对比）**；NNAPI 失败自动回退 ORT CPU→OpenCV CPU；实际 backend 如实写入日志、`dense_meta.json`、`semantic_map.json`、语义技术详情与结果状态。**CPU 默认路径实测不回归；ORT CPU 在 AVD 上显著更快；NNAPI 在 AVD 上真实执行成功但更慢——真机 GPU 选中/加速比未验证，不宣称用了 GPU 或加速成功。**

## 1. 交付

| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v27-arm64-v8a.apk`（仅 arm64-v8a；**未在真机运行**） | 222,532,520 | `11ea16bc8bd4a37436dc89c86b3fb7b1aa5ecd2e9c3e8b963b289758d98b570d` |
| `xunjing-v27-bench-x86_64.apk`（API35 AVD 实测） | 259,689,959 | `17a505894158115f1e3e32ab404c566f325b4bf57083c2c995aa85bc6efb9ff4` |
| `xunjing-v27.0.0-arm64.zip`（arm64 APK + README + 报告 + 标定板 + ORT license） | 见 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |

- 版本 `27.0.0/code39`；dev-signed；APK 比 v26 增约 **18–20MB/ABI**：`libonnxruntime.so` arm64 17,575,688 B / x86_64 20,338,600 B（Gradle 打包后；另有 `libdense_ondevice.so` 0.4.0-v27、`libmono_slam.so` 1.1.0-v27 语义）。
- 设计：`docs/010-v27-GPU-NNAPI.md`；证据：`docs/v27/{dense,semantic}` + `build-logs/v27/device-run/`；ORT MIT license 在 `docs/v27/ONNXRuntime-LICENSE.txt`（AAR 1.19.2，Maven Central）。
- 设备：Core「工具 → 推理加速（稠密深度 / 语义 2D）」三个 chip：`● CPU` / `○ NNAPI` / `○ ORT CPU`；`SharedPreferences("xunjing_v27").infer_backend` 持久化；杀掉重开保持；当前选择与说明显示在按钮下方；技术详情保留完整边界。

## 2. 实现（改了什么）

### 2.1 依赖与链接
- 引入 ONNX Runtime Android **1.19.2**（MIT，AAR 27,755,682 B）：C++ headers → `app/src/main/cpp/third_party/onnxruntime/include`；`libonnxruntime.so` → `jniLibs/{arm64-v8a,x86_64}`；**没有**引入 Java ORT/`onnxruntime4j_jni`；全部走 C++ API。
- `CMakeLists.txt`：`mono_slam` 增 ORT include、`XUNJING_HAVE_ORT=1`、链接 `jniLibs/${ANDROID_ABI}/libonnxruntime.so`。
- `dense_ondevice` NDK 构建：`build_ndk.ps1` 加 ORT include/lib、`-DXUNJING_HAVE_ORT -lonnxruntime`；重建 2 ABI `libdense_ondevice.so`（x86_64 393,408 B sha `6b0275fd…1ed8`；arm64 350,424 B sha `51a7a1b3…f5b5`，prebuilt 原样；Gradle strip 后 APK 内略小），NEEDED 含 `libonnxruntime.so`。
- `#ifdef XUNJING_HAVE_ORT` 守卫：无 ORT 的 host 构建仍可 `-fsyntax-only` 过（未跑 host 实机）。

### 2.2 可选后端 + 自动回退（值定义在 `InferenceBackend.java`）
| 请求 | 路径 | 成功 actual | 失败回退 |
|---|---|---|---|
| CPU(0) | 原 OpenCV DNN CPU | `opencv_cpu` | —（原逻辑） |
| ORT_CPU(2) | ORT CPU（intra threads 2, ORT_ENABLE_ALL） | `ort_cpu` | OpenCV CPU → `opencv_cpu_fallback` |
| NNAPI(1) | `OrtSessionOptionsAppendExecutionProvider_Nnapi(so, 0)` + ORT session | `nnapi` | NNAPI 创建/推理失败 → ORT CPU (`ort_cpu_fallback`) → OpenCV CPU (`opencv_cpu_fallback`) |
- NNAPI flags=0（不强制 FP16/NCHW/`CPU_DISABLED`）；**NNAPI EP 可能把部分算子分区到 CPU**；`actual=nnapi` 仅表示 ORT+NNAPI EP 会话创建并推理成功，**不等于全程 GPU/已用 GPU**；AVD 上它实际执行成功但更慢（见 §3）。
- `fallback_reason`/`note` 写入结果；回退不静默；NNAPI 失败会重试（无 negative cache）。
- **dense**：`Options.infer_backend`；`MidasRunner` 支持 3 后端；输入/输出名从 ORT session 动态读（MiDaS `0`→`797`；DA `pixel_values`→`predicted_depth`）；预处理/反演公式与 CPU 相同；`Result`/meta/result JSON 写 `inference_backend{requested,actual,fallback,note,ort_version,...}`、`depth_source` 用实际后端；JNI 旧 4 参保留（CPU），新 `nativeReconstructBackend(..., jint backend)`；`OnDeviceDenseJob` 读 pref 传入并把 observed backend 写 meta/run/日志/状态；`depth_model` 现正确反映实际 DA/MiDaS；`DENSE_BACKEND` 日志。
- **semantic**：`runSegment(..., backend=0)`；cache key 含 backend；CPU 原路径保留；ORT 输出 `[1,C,240,320]` argmax+conf 同公式；`SegStats` 增 requested/actual/fallback；JNI 新 `nativeSegmentHomeEx/nativeSegmentWarehouseEx`（旧 6 参 CPU 保留）；`SemanticMapEngine.generate(...,backend)`；每帧调 Ex；`semantic_map.json` 顶层 `inference_backend{requested,actual,counts,fallback,fallback_reason,note,schema}`；日志 `SEMANTIC_BACKEND`/`SEG_OK ... backend=req/actual`/`SEG_FALLBACK`；`SemanticMapActivity` 状态行「推理 ORT CPU/NNAPI/OpenCV CPU」+ 技术详情首行显示请求/实际/计数/回退。
- **未改**任何模型权重、对齐/MV/TSDF/语义投票/回环/ikd 算法；只换推理执行后端。

## 3. API35 AVD 实测（v27.0.0 x86 bench / code39）

环境：Google sdk_gphone64_x86_64 Android 15 API35 模拟器（**软件 GPU/无手机厂商 NNAPI 加速**；**不能代表真机性能**）。测试地图：`map_20261230_042854`（38KF/16,980 稠密点，home24 语义）；新回放 map（每轮新 id，38KF 同输入）。

### 3.1 Core 选择器 / 持久化
- `01-core-infer-selector.png`：工具卡「推理加速（稠密深度 / 语义 2D）」`● CPU` / `○ NNAPI` / `○ ORT CPU` + 当前说明；`02-core-ortcpu-selected.png`：`● ORT CPU`。
- 切换→force-stop→重开保持（AVD 实测：ORT CPU 重开仍 `● ORT CPU`，NNAPI 重开仍 `● NNAPI`）。
- 点击 toast：`推理后端：…（下次稠密/语义生成生效；不支持时自动回退 CPU）`；AppLog `INFER_BACKEND set ...`。

### 3.2 语义 2D（home24，同一地图 `map_20261230_042854`，38 views，16,980 候选）
| 请求后端 | 实际（日志/semantic_map） | known / unknown / objects | 耗时 | 备注 |
|---|---|---|---:|---|
| CPU（默认） | `cpu`→`opencv_cpu` counts 38 | **15,628 / 1,352 / 12** | **6,314 ms**（v27 run；v26 6,189） | 与 v26 结果一致 |
| ORT CPU | `ort_cpu`→`ort_cpu` counts 38 | **15,628 / 1,352 / 12** | **3,247 / 3,113 ms** | 2D fwd≈43–67ms/帧（CPU≈120–155ms）；~2× vs CPU |
| NNAPI | `nnapi`→`nnapi` counts 38 | **15,628 / 1,352 / 12** | **15,291 ms** | 首帧 fwd 331.8ms；**AVD NNAPI 可执行但更慢**；实际是否 GPU 未知 |
- `SEMANTIC_MAP_OK ... ms=6314 backend=cpu/opencv_cpu` / `ms=3247 backend=ort_cpu/ort_cpu` / `ms=15291 backend=nnapi/nnapi`；`semantic_map_042854_ortcpu.json` 顶层 `inference_backend.actual=ort_cpu`、`counts={ort_cpu:38}`、`fallback=false`；技术详情/状态行显示实际后端；三后端 known/unknown/objects 完全一致（`semantic_vertices` 类别字节未做 diff，但统计一致）。
- 另：v27 CPU 在新地图 `map_20261230_054057`（ORT CPU 稠密输出，16,894 点）生成：`candidates=16894 known=15703 unknown=1191 objects=5 ms=6322 backend=cpu/opencv_cpu`——说明 CPU 路径仍工作；对象数差异来自不同几何（ORT 稠密 mesh 微差），不是后端语义算法差异。

### 3.3 本机稠密（MiDaS 256，38KF，maxDim 128）
| 请求后端 | 实际 | 顶点 / 三角 | total | depth_inference | tsdf | 备注 |
|---|---|---|---:|---:|---:|---|
| CPU（默认）| `opencv_cpu` | **16,980 / 29,115** | **27,107 ms** | 10,795 ms | 8,884 ms | 与 v26 CPU 完全相同（V/T） |
| ORT CPU | `ort_cpu` | **16,894 / 29,558** | **19,811 ms** | **4,252 ms** | 8,297 ms | depth ≈2.54× faster；total ≈1.37×；V/T 略变（FP 差） |
| NNAPI | `nnapi` | **16,897 / 29,566** | **44,106 ms** | 28,251 ms | 8,302 ms | AVD NNAPI 可执行但显著更慢；V/T 略变 |
- 日志：`DENSE_BACKEND stage=load... requested=cpu actual=opencv_cpu`；`requested=ort_cpu actual=ort_cpu`；`requested=nnapi actual=nnapi`；`ONDEVICE done ... backend=cpu->opencv_cpu / ort_cpu->ort_cpu / nnapi->nnapi fallback=false`。
- `dense_meta_map_20261230_054057.json`：`inference_backend{requested:"ort_cpu",actual:"ort_cpu",fallback:false,...}`、`depth_source="... ONNX Runtime 1.19.2 CPU, input 256 ..."`；`...053923.json` 同 NNAPI；`...054707` CPU。
- 各后端 V/T 有微差（CPU 16,980/29,115 vs ORT CPU 16,894/29,558 vs NNAPI 16,897/29,566）——浮点后端差异会影响 TSDF/MC；**不是位级相同，未做网格精度 GT 评估**。
- 未测 DA V2 518 的 ORT/NNAPI（模型 99MB 外部；同路径，I/O 名动态读取；设备未验证）；未测 NNAPI 失败回退（AVD NNAPI 成功，回退分支未触发）；未测 DA/ORT 内存峰值（AVD 无 OOM/FATAL）。

### 3.4 AVD 结论（禁止外推）
- **ORTS CPU 在 AVD 上真实更快**：语义 ~2×（6.3→3.1s）；稠密 depth ~2.5×、总时长 27.1→19.8s；结果一致/近似。
- **NNAPI 在本 AVD 真实执行成功但更慢**：语义 15.3s、稠密 44.1s；说明 NNAPI EP 可用 ≠ 一定加速；模拟器很可能走 CPU/reference。**不能据此判断真机 GPU 表现，也不能说用了手机 GPU。**
- **CPU 默认不回归**：语义/稠密均与 v26 同结果（V/T 完全同）；默认 pref 仍 CPU。
- 当前 AVD logcat buffer 未见 FATAL/OOM/SIGSEGV。

## 4. 未测/风险（必读）
1. **物理 MI 8 SE / 任何真机未运行**；arm64 APK 仅交叉编译 + ABI/库检查（`libonnxruntime.so` arm64 已打包）。**真机 GPU/NPU 是否被 NNAPI 选中、加速比、温升、功耗、内存峰值均未测**；`actual=nnapi` 不代表 GPU。
2. **NNAPI 可能比 CPU/ORT CPU 慢**（本 AVD 就是）；设备/驱动/模型算子支持决定；`NNAPI_FLAG_CPU_DISABLED` 未启用，NNAPI 可能分区到 CPU；**不承诺加速**。
3. **回退路径**（NNAPI→ORT CPU→OpenCV CPU）已实现并通过编译/语法检查，但 **AVD 上 NNAPI 成功、未触发回退**；未做强制失败/异常 AVD 测试；未验证 ORT CPU 失败→OpenCV 回退实际分支（代码有）。
4. **数值差异**：语义统计一致；稠密 V/T 微差（见上）；未做 mask/顶点逐元素 diff、未做精度 GT；不能声称“GPU/ORT 结果与 CPU 完全相同”。
5. **APK 体积** +~18–20MB/ABI（arm64 204.9→222.5MB；x86 239.3→259.7MB）；ORT AAR MIT license 已附；`libonnxruntime.so` 未 strip 前 17.6/20.3MB。
6. 其他限制沿袭 v26：3D 语义无 GT、home24 中低 mIoU、warehouse7 合成域、回环非实时引擎内、ikd 门控非完整规划、tbc 未估/非米制、DA 未设备等。
7. 未在 v27 重跑 route.blocked/近点拒绝 dialog/live 相机；v26 证据仍适用但非 v27 重测。

## 5. 手机端怎么选 / 建议
- Core → 工具 → **推理加速**：
  - **CPU（默认）**：稳定，原路径；发热/兼容优先。
  - **ORT CPU（对比）**：AVD 上更快，但真机未必；不调用 GPU。
  - **NNAPI（手机加速·实验）**：尝试手机 GPU/NPU；真机可测是否更快；失败自动回退；以日志/meta 的 actual 为准（不是只看你点的 NNAPI）。
- 真机建议：先在 MI 8 SE 上分别跑 CPU / ORT CPU / NNAPI 同一 map 的语义 + 稠密，记录 `SEMANTIC_MAP_OK ms/backend`、`ONDEVICE done ms/depth_ms/backend` 与 `semantic_map.inference_backend.actual`/`dense_meta.inference_backend.actual`；若 NNAPI 没变快或回退，选 ORT CPU 或 CPU。**AVD 数字不能外推到手机。**

## 6. 证据文件
- `build-logs/v27/device-run/`：`01-core-infer-selector.png`、`02-core-ortcpu-selected.png`、`03-semantic-ortcpu.png`、`04-semantic-nnapi.png`、`06-dense-nnapi-result.png`、`07-dense-ortcpu-result.png`、`08-semantic-cpu-result.png`、`09-semantic-cpu-042854.png`、`10-semantic-ortcpu-042854.png`、`11-dense-cpu-result.png`、`*-logcat.txt`、`dense_meta_*.json`、`semantic_map_042854_ortcpu.json`。
- `docs/v27/dense/{README_V27_DENSE_GPU.md,verification.json,evidence/}`；`docs/v27/semantic/{README.md,verification.json,ndk_syntax_check.log,javac_check.log}`；`docs/010-v27-GPU-NNAPI.md`；`docs/009-GPU加速可行性评估.md`。
- 复现：Core 选后端 → 语义地图（选 `map_20261230_042854` + 家居）或「采集建图 → 双传感回放 → 保存并生成 3D」；核对 logcat `SEMANTIC_BACKEND`/`DENSE_BACKEND`/`ONDEVICE done ... backend=...`。

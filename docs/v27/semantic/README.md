# v27-B：ONNX Runtime 1.19.2 + NNAPI EP / ORT CPU 接入语义 2D（home24 / warehouse7）+ 实际后端显示

日期：2026-12-30｜任务：task-91｜角色：gpu-sem-v27｜基线：v26.0.0/code38 + lead 已准备的 ORT 基础设施
范围：只改语义 2D 推理链（`semantic_seg_core.*` / `semantic_seg_jni.cpp` / `SemanticSeg.java` / `SemanticMapEngine.java` / `SemanticMapActivity.java`）与本文档；**未改** Core/Stream/Dense/World*/Ikd*/CMake/InferenceBackend。**未构建 APK、未跑 AVD**（lead 统一）；下面列出 NDK 语法检查与 javac 检查结果，AVD 由 lead 执行。

## 1. 改了什么

| 文件 | 改动 |
|---|---|
| `app/src/main/cpp/semantic_seg_core.hpp` | `SegStats` 增 `backend_requested`(int 0/1/2)、`backend_actual`(string)、`fallback_reason`；`runSegment(..., int backend = 0)` 末尾默认参数（旧 7 参调用保持 CPU 行为）；版本注释 v27。 |
| `app/src/main/cpp/semantic_seg_core.cpp` | 新增可选 ORT 路径（`#ifdef XUNJING_HAVE_ORT`）：ONNX Runtime 1.19.2 C++ API；`Ort::SessionOptions` intra threads=2、`ORT_ENABLE_ALL`；backend=1 时 `Ort::ThrowOnError(OrtSessionOptionsAppendExecutionProvider_Nnapi(so, 0u))`；backend=2 不 append NNAPI（规则: ONNX Runtime CPU）。预处理/后处理抽成与原 CPU 相同的 `preprocess`/`postprocess`（RGB 320×240 /255 + ImageNet mean/std、NCHW [1,3,240,320]；argmax+max prob+mean_probs，输出同原 320×240 ids/conf）。ORT `inbuf/outbuf` 复用（缓存内 vector）；输入/输出名动态从 session 取；输出 shape 严格校验 [1,C,240,320]。缓存 key = `model#classes#backend_tag`（opencv_cpu / ort_cpu / nnapi）。失败自动回退链见 §2。版本 `semantic_seg_core 1.1.0-v27`（含 ORT 说明；无 ORT 编译时说明 not compiled）。 |
| `app/src/main/cpp/semantic_seg_jni.cpp` | `runSegJni` 增 `backend` 参数；JSON 增加 `backend_requested`、`backend_actual`、`fallback_reason`（成功/失败都有）；成功日志 `SEG_OK ... backend=<请求>/<实际>`，回退另打 `SEG_FALLBACK ... reason=...`；`SEG_FAIL` 也带 backend。旧 `nativeSegmentHome/Warehouse`（6 参）保留并调用 backend=0；新 `nativeSegmentHomeEx/nativeSegmentWarehouseEx(..., jint backend)`。 |
| `app/src/main/java/com/xunjing/slam/SemanticSeg.java` | 新增 `nativeSegmentHomeEx` / `nativeSegmentWarehouseEx` 声明与 v27 注释；旧 6 参保留。 |
| `app/src/main/java/com/xunjing/slam/SemanticMapEngine.java` | 新增 `generate(ctx,mapId,worldId,modelKey,Progress,int backend)`；旧 5 参委托 `InferenceBackend.CPU`。每帧调 `nativeSegment*Ex(..., requested)`；统计每帧 `backend_actual` 计数（LinkedHashMap）与首个 `fallback_reason`；`Result` 增 `backendRequested/backendActual/backendNote/inferenceBackend`；`semantic_map.json` 顶层写 `inference_backend{requested,requested_value,requested_label,actual,actual_label,counts,fallback,fallback_reason,note,schema}`（`model` 仍保留原模型/域/mIoU 字段）；`not_claimed` 增 GPU/NNAPI 声明；日志 `SEMANTIC_BACKEND`（含 requested/actual/counts/fallback/note）与 `SEMANTIC_MAP_OK ... backend=请求/实际`。 |
| `app/src/main/java/com/xunjing/slam/SemanticMapActivity.java` | `startGenerate()` 读取 `InferenceBackend.get(this)`（Core 的选择器设置），传给 `generate(..., inferBackend)`，日志 start 带 backend；完成状态行加 `· 推理 <actual_label>`，回退时显示 `（请求 <...>，已自动回退）`；`技术详情` 顶部显示：`推理后端：请求 CPU/NNAPI/ORT CPU · 实际 … · 计数 … · ⚠ 已回退（原因）` + note；旧结果（无 `inference_backend`）明确显示“旧结果未记录（旧版本仅 OpenCV CPU）；重新生成后显示”。本页**未加选择器**（在 Core）。 |

**未改**：`InferenceBackend.java`（lead）、Core 选择器（lead）、CMake/ORT 头/lib/CMake flags（lead）、`semantic_seg_core` 的模型权重/预处理数学/3D 提升/聚类；`yolo_jni.cpp` 里旧 YOLO 仍 CPU（非本任务）。

## 2. 后端取值与回退矩阵（必须按这个报告）

请求值（`InferenceBackend`）：`0=CPU`、`1=NNAPI`、`2=ORT_CPU`。

| 请求 | 尝试顺序 | 成功后的 `backend_actual` | 说明 |
|---|---|---|---|
| CPU (0) | OpenCV DNN CPU | `opencv_cpu` | 默认稳定路径；与 v25 行为一致（只是 cache key 带 tag） |
| ORT_CPU (2) | ① ORT CPU → ② OpenCV CPU | `ort_cpu` / `opencv_cpu_fallback` | ORT CPU 失败自动回退 OpenCV CPU，`fallback_reason` 记录原因 |
| NNAPI (1) | ① ORT + NNAPI EP → ② ORT CPU → ③ OpenCV CPU | `nnapi` / `ort_cpu_fallback` / `opencv_cpu_fallback` | NNAPI 会话创建或推理失败 → ORT CPU；ORT CPU 也失败 → OpenCV CPU；`fallback_reason` 累积原因 |
| 无 ORT 编译（`XUNJING_HAVE_ORT` 未定义） | NNAPI/ORT_CPU 请求 → OpenCV CPU | `opencv_cpu_fallback` | `reason=onnxruntime_not_compiled`；CPU 请求仍 `opencv_cpu` |

- `nnapi` 的诚实含义：**ONNX Runtime 的 NNAPI EP 会话创建成功且推理未抛错**；NNAPI 由厂商驱动决定使用 GPU/NPU/CPU（flags=0 允许 NNAPI 自己的 CPU fallback 与分区），**不能仅凭 `actual=nnapi` 断言“用了 GPU”或“加速了”**；真机加速比未测（AVD 软件 x86 无厂商加速）。
- 回退**不静默**：`semantic_map.json.inference_backend.fallback=true`、`fallback_reason`；`SEMANTIC_BACKEND`/`SEG_FALLBACK` 日志；Activity 状态行“已自动回退”+ 技术详情完整原因。
- 缓存 key 含 backend，因此 CPU/ORT CPU/NNAPI 各自缓存，不会把 OpenCV session 误当 ORT session。失败时对应 cache entry 会被 erase，下次仍会重新尝试（NNAPI 驱动若持续失败会每次先失败再回退，日志有记录；本轮不引入持久 negative cache）。
- ORT input/output 名默认动态从模型取（仍应是 `images`/`probs`；与模型 meta 一致）；输出 shape 严格校验否则回退。
- NNAPI flags=0（未启用 FP16/NCHW/CPU_DISABLED）；数值可能与 CPU 有微小浮点差，argmax mask 可能个别像素不同；**本轮未做 mask diff/A-B 精度回归**，lead AVD 应比较。

## 3. AVD / 联调步骤（给 lead）

前置：Core「工具 → 推理加速（稠密深度 / 语义 2D）」已有后端选择器并写入 `InferenceBackend`（`xunjing_v27/infer_backend`），默认 CPU；按钮精确文本为 `○ CPU` / `○ NNAPI` / `○ ORT CPU`（选中变 `● …`；contentDescription `core_infer_backend_cpu|nnapi|ort_cpu`）。选 NNAPI 后必须先点 Core 选择器，再进入语义页生成——本页 `startGenerate()` 每次读取当前偏好并传入。

1. 装 v27 bench→Core→确认推理加速=`● CPU`→语义地图→选地图（`map_semfb1` + `仓库（合成）` 推荐；或 `map_20261230_032013` + home24）→生成：
   - 期望日志 `SEG_OK ... backend=CPU/opencv_cpu`；`SEMANTIC_BACKEND ... requested=cpu actual=opencv_cpu`；`SEMANTIC_MAP_OK ... backend=cpu/opencv_cpu`；`inference_backend.actual="opencv_cpu"`；技术详情显示 `推理后端：请求 CPU · 实际 OpenCV CPU`。
2. 回 Core 点 `○ ORT CPU`（选中 `● ORT CPU`）→回语义页→重新生成：
   - 期望 `SEG_OK ... backend=ORT_CPU/ort_cpu`（若失败则 `ORT_CPU/opencv_cpu_fallback` + `SEG_FALLBACK`）；`SEMANTIC_BACKEND requested=ort_cpu actual=ort_cpu/opencv_cpu_fallback`；`inference_backend.actual` 对应；状态行 `· 推理 ORT CPU` 或“已自动回退”。
3. 回 Core 点 `○ NNAPI`（选中 `● NNAPI`）→回语义页→重新生成：
   - 期望三选一：`backend=NNAPI/nnapi`（NNAPI 会话成功；状态行 `· 推理 NNAPI`，技术详情 note 明确“不能仅据此断言用了 GPU”）；或 `backend=NNAPI/ort_cpu_fallback`（`SEG_FALLBACK ... reason=nnapi: ...`；状态行 `· 推理 ORT CPU（请求 NNAPI，已自动回退）`）；或 `NNAPI/opencv_cpu_fallback`（更差回退）。
   - **不要**仅看 `requested=nnapi` 就写“GPU 生效”；要看 `backend_actual` + `SEG_FALLBACK` + `inference_backend`。
4. 比较 CPU vs ORT/ NNAPI 同一地图同一模型：记录耗时 `total_ms/fwd_ms`、`mean_conf`、`SEMANTIC_MAP_OK known/unknown/objects`、对象计数；可选对比 `semantic_vertices.bin` 的类别字节差异（需同一图/同一参数；`semantic_map.json` 的 generated/duration 等会不同）。CPU 与 ORT 的 `mean_probs` 应很接近（同预处理/后处理）；若 NNAPI 发生回退，比较的是 ORT CPU。
5. 技术详情：展开 `▸ 技术详情` 核对首行 `推理后端：请求 … · 实际 … · 计数 …`、回退/note；旧 map_fb1 旧语义层（v25 生成，无 `inference_backend`）应显示“旧结果未记录…重新生成后显示”；重新生成后字段出现。
6. 回归：home24/warehouse7 CPU 生成应仍 `SEMANTIC_MAP_OK` 且 known/unknown/objects 与 v26 的 CPU 结果同量级（CPU 路径数学未变；本轮仅重构 + 加 backend 分支）；模型/域/mIoU 告警、`说明与限制`、3D 提升/对象/点选/删除/World 层**应不变**。

### 预期日志关键字
```
SEG_OK classes=7 src=... mean_conf=... total=... fwd=... cached=1 backend=NNAPI/nnapi
SEG_FALLBACK classes=7 backend=NNAPI/ort_cpu_fallback reason=nnapi: ...
SEMANTIC_BACKEND map=map_semfb1 model=warehouse7 requested=nnapi actual=ort_cpu_fallback counts={ort_cpu_fallback=40} fallback=true note=...
SEMANTIC_MAP_OK world=... model=warehouse7 candidates=44631 known=43258 unknown=1373 objects=43 views=40 ms=... backend=nnapi/ort_cpu_fallback
```
`semantic_map.json` 顶层：`inference_backend.requested`（cpu/nnapi/ort_cpu）、`.actual`、`.counts`、`.fallback`、`.fallback_reason`、`.note`、`.schema="xunjing.inference_backend.v27"`。

## 4. 编译检查（本任务已做，非 APK 构建）

- NDK clang++ **`-fsyntax-only`**（arm64 android26，使用最新 `.cxx` compile_commands flags + 追加 `-ID:/.../third_party/onnxruntime/include`）：
  - `semantic_seg_core.cpp`：`-DXUNJING_HAVE_ORT=1` → **exit 0**；不定义 ORT → **exit 0**。
  - `semantic_seg_jni.cpp`：ORT / 无 ORT → **exit 0**。
  - 未做完整 link（lead 的 gradle/CMake 负责；`libonnxruntime.so` 两 ABI 均在 jniLibs；`OrtSessionOptionsAppendExecutionProvider_Nnapi`/`_CPU` 符号存在）。
- `javac`（JDK21，`--release` 未指定；对 android-35 android.jar + release R.jar + 现有 release classes + sourcepath）编译 `InferenceBackend.java`、`SemanticSeg.java`、`SemanticMapEngine.java`、`SemanticMapActivity.java` → **exit 0**（仅既有 deprecation 注记）；日志 `docs/v27/semantic/javac_check.log`。
- **未构建 APK、未安装、未跑 AVD、未做真机** —— lead 统一构建/AVD。**未做 CPU vs ORT/NNAPI mask/conf 对比**；未测 NNAPI 失败/回退实际分支；未测 `XUNJING_HAVE_ORT` 未定义时的链接（语法通过）。

## 5. 风险 / 未测

1. **NNAPI 不保证 GPU**：`actual=nnapi` 只代表 NNAPI EP 会话运行；具体走 GPU/NPU/CPU 由厂商驱动；AVD 无厂商加速，不具参考价值；真机（Mi 8 SE）未测。
2. **性能未测**：CPU vs ORT CPU vs NNAPI 的首次加载/每帧耗时/内存/温升都未测；NNAPI 首次编译可能慢；ORT 可能比 OpenCV CPU 慢；不能预先承诺加速。
3. **精度未回归**：ORT/OpenCV 实现可能有微小浮点差异；NNAPI FP16 未启用（flags=0）但厂商可能量化/分区；需 lead 对比 mask/mean_conf/objects；不能写“数值完全一致”。
4. **NNAPI EP 可能创建成功但内部大部分 op 回退 CPU**（ORT NNAPI 分区）——这时 `actual=nnapi` 但不代表快；日志只能看 total/fwd ms；无 NNAPI 分区明细。
5. **回退链只覆盖 session 创建/推理异常**：不检测“NNAPI 很慢”或“结果异常”；不会自动因性能回退。回退缓存：NNAPI 失败会 erase 以便重试；若每次失败会有重复创建/失败开销（可后续加 negative cache）。
6. **模型兼容性**：未在 ORT 实际运行三个 ONNX 模型（仅语法）；NNAPI 对 DeepLab/UNet 的算子（如某些 Resize/Interpolate/Conv 变体）可能不支持而分区/失败；fallback 会保证仍出结果但实际可能是 ORT CPU/OpenCV CPU。
7. **旧 6 参 native 保留**：若其他未迁移调用者仍用旧 JNI，它们仍 CPU（本任务只把 SemanticMapEngine 切到 Ex）；旧 `WarehouseSegmenter`（原生旧仓库语义页）未改。
8. **内存**：同时缓存 OpenCV + ORT CPU + NNAPI 会话时，模型(bundled 44MB/4.8MB)可能双份内存；未测 PSS/OOM（Mi 8 SE 风险）；如需要可在切换时清缓存（未做）。
9. **`semantic_map.json` 兼容**：新增顶层字段，旧读取者应忽略未知字段；`WorldStore` 层不显示后端（只在 tech details）；`semantic_vertices.bin` 不变。
10. **未改 Core 选择器**：选择器/偏好由 lead；本页只读 `InferenceBackend.get(this)`；若 Core 未正确 set，则默认 CPU（安全）。

## 6. 证据文件
- 本文件 `docs/v27/semantic/README.md`、`docs/v27/semantic/javac_check.log`（javac exit 0）。
- C++ 语法检查命令/结果见本文件 §4（未落单独 log；可复现：最新 `.cxx/.../compile_commands.json` 的 semantic 命令 + `-fsyntax-only -DXUNJING_HAVE_ORT=1 -I.../third_party/onnxruntime/include`）。
- 未完成：AVD 证据（lead 填 `docs/v27/` 或 artifacts）。

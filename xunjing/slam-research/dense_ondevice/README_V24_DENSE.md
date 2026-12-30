# v24-B 稠密引擎升级（dense_ondevice 0.3.0-v24）

> **范围**：v23 的 `map.json has too few map_points(<3)` ORB fallback 保留；新增 **RGB 顶点色 / 可选 Depth Anything V2 Small static518 / 多视一致性（自动回退）/ 深度域 bilateral / RANSAC 平面射线吸附 / 连通域浮片裁剪**。**默认仍 MiDaS 256**（RGB+MV+plane/bilateral/prune），不把 99MB DA V2 放入 APK。
> **Host 实测（WSL，OpenCV 4.10，x86_64）**：EuRoC 40KF fallback：新路径 15.6s / V12,135 / T22,290（MV used，coverage 53.1%，5 planes，prune 169→8）；`--legacy` 完全复现 v23：7.7s / V13,129 / T23,377；normal_orb：18.9s / V18,840 / T34,553，MV coverage 32%→**自动回退**；Isaac P0 RGB 20KF：10.6s / V3,908 / T6,066，RGB 99.7% 顶点非灰；DA V2 40KF：78.7s / V11,947 / T21,881，MV 74%。**未在 Android AVD/真机跑 v24 新路径**（需 lead 构建 APK 后实测）；新路径无 GT 精度评估；后处理/平面吸附不是根本精度提升。
>
> 交付：`docs/v24/dense/`（README/verification/host_summary/evidence）；`prebuilt/{x86_64,arm64-v8a}/libdense_ondevice.so` 与 `app/src/main/jniLibs` 同步。JNI 签名不变；**未改 StreamActivity/AndroidManifest/build.gradle/任何 Java**。

## 1. 版本与产物

- `versionString()` = `xunjing-dense-ondevice 0.3.0-v24 (RGB + optional Depth Anything V2 Small static518 / legacy MiDaS 256 + ORB fallback for <3 sparse points + MV consistency + bilateral + RANSAC plane snap + floater prune; TSDF/MC)`
- x86_64 `libdense_ondevice.so` **348,864 B** SHA-256 `e73fe77023a7a37dcc49f52cd3bb2d8a97edbe87f5e1df48d3140751eb9206dd`
- arm64-v8a `libdense_ondevice.so` **313,392 B** SHA-256 `01f97d9840247d3fce6844064e51a666913a70c61ba4aca369cb456a76f27a57`
- 已复制 `xunjing/android/app/src/main/jniLibs/{x86_64,arm64-v8a}/libdense_ondevice.so`；JNI 方法 `nativeVersion()` / `nativeReconstruct(model,dataset,out,maxDim)` 不变。
- 构建脚本：`scripts/build_ndk.ps1`（NDK r26.2 clang17，x86_64/arm64-v8a）；host：`build/build_v24_host.sh`（OpenCV 4.10 DNN + features2d/calib3d/flann）；日志 `build/ndk_build.log`、`build/host_v24_build.log`。

## 2. 改了什么（实现/原理）

### 2.1 RGB
- 之前/现在都用 `cv::imread(..., IMREAD_COLOR)`；v23 的 meta 误写“EuRoC 灰度→RGB 灰度”。v24：
  - 顶点 RGB 来自原图 TSDF 加权平均（已有颜色数组）；live/真彩关键帧会保留真实颜色，EuRoC 灰度帧仍 R=G=B；
  - 新增 `colour.input_has_chroma`（采样像素检查）与 `v24.rgb_input=true`；host 实测 Isaac P0 RGB：99.7% 顶点 R/G/B 不全等；EuRoC：0% 非灰且 R=G=B。
  - **注意**：StreamActivity live 的 I420→彩色 JPEG 由 lead 已改；本任务未改 Java。

### 2.2 更强/更高分辨率深度模型：Depth Anything V2 Small static518（可选）
- 模型：`slam-research/dense_depth/models/depth_anything_v2_small_static518.onnx`，**99,004,206 B**，SHA-256 `96c9bc32a35f0dc2f50d752c81b0adf951af44e782b41919c061a60d859783ff`，Apache-2.0（原始 `onnx-community/depth-anything-v2-small` onnx/model.onnx，99,060,839B，静态化到 [1,3,518,518]；license `dense_depth/models/LICENSE-DepthAnythingV2-Apache2.txt`）。
- 预处理同 MiDaS：BGR→RGB、INTER_CUBIC resize 518、/255、ImageNet mean/std、NCHW；输出 relative inverse depth → `z_rel=1/max(disp,1e-3)`；尺度仍由每帧 RANSAC 对齐提供（非米制）。
- **模型识别：按 model 路径文件名**（小写含 `depth_anything`/`dav2`/`dpt_` → DA V2 input518；否则 MiDaS input256）。**不按 shape 自动识别**；传 DA 文件必须保留含 `depth_anything`/`dav2` 的文件名（Android 约定名 `depth_anything_v2_small_static518.onnx`）。
- **DA 失败回退**：仅 DA 路径 `load()` 失败时，尝试同目录 sibling `midas_v21_small.onnx`；成功则 `depth_model.model_fallback_used=true`、loaded path 写入 meta；推理阶段失败不自动回退。**实测**：坏 DA 文件（同目录有 MiDaS）→ 成功回退 MiDaS，`fallback_used=true`，V3908/T6066。
- **MiDaS 输入 384/512 实测不可用**：MiDaS v2.1 small ONNX 固定 256，`depth_cli --input 384/512` 均在 OpenCV reshape 层报 `computeShapeByReshapeMask` 失败；因此高分辨率/更强路线用 DA V2 static518，而不是改 MiDaS 输入。旧 MiDaS 256 完整保留；**旧模型不回归**（legacy V/T 与 v23 完全一致）。
- DA V2 代价：host 40KF 1 thread **78.7s**（depth 61.1s）vs MiDaS 新路径15.6s（~5×）；模型 99MB，host RSS 历史~755MB；**不建议手机实时；本轮不嵌入 APK**，由 lead 的可选外部模型路径启用（`files/models/depth_anything_v2_small_static518.onnx` 存在时；未推则 MiDaS）。

### 2.3 多视一致性（MV）——带自动回退
- 在 pass1 对齐后、ROI/TSDF 前：对每帧用对齐深度反投影到世界，投到相邻关键帧 `gaps=[-4,-2,-1,1,2,4]`（按帧序号，不是固定米）；半分辨率（step=2）mask。
- 规则（VO 任意尺度下用相对阈值，避免米制常量）：
  - 支持：`|zj-dj|/max(zj,0.05) ≤ 0.12` 且 `mean|RGB diff| ≤ 45`（可见且非遮挡）；
  - 冲突：`rel > 0.25`；
  - 遮挡（信息不足，忽略）：`zj > dj*1.15 + 0.05`；
  - 保留：`support ≥ 2 && support ≥ conflict`。
- **自动回退**：若有效帧<3 或 `mean coverage < options.mv_coverage_min (默认0.50)` → entire MV disabled（不清零深度，TSDF 使用原对齐深度），写 `mv_consistency.used=false, fallback=true, auto_fallback=true, reason`；否则 `used=true, fallback=false`。
- 实测：EuRoC 40KF fallback **coverage 53.1% → used**；normal_orb **31.95% → auto fallback**；`--mv-coverage-min 0.90` 强制 EuRoC 回退（used=false，V12975/T24247）；Isaac RGB 86.4% used；DA V2 EuRoC 74.0% used。**没有把 EuRoC 默认砍到18%**；阈值/统计均写 meta。
- 不算：MV 只是 depth/photo 一致性过滤；系统性深度偏差跨帧仍可一致，历史 dense_refine 证明 MV 单独收益小（−2.6% mean）；不能指望它修复精度。

### 2.4 Bilateral + RANSAC 平面吸附 + 浮片裁剪
- **bilateral**：深度域 edge-aware，窗口5（radius2），sigmaSpace2.0，sigmaColor=`0.08*median depth`（VO 单位相对化）；只在有效/通过 MV 的像素加权；用于 ROI 采样与 TSDF 输入。默认开。
- **RANSAC 平面**：从 mask 后的对齐深度世界点（每2帧、stride4）采样（≤30,000），顺序 RANSAC 最多 `max_planes=5`：`thr=0.03*median depth`、`max_disp=0.14*median depth`、500 iters、内点≥max(200,1%点数)，用 `cv::eigen` 最小特征向量精化法向；meta 记录 `n/d/inliers`、thr、med_depth。
- **射线吸附**：对 TSDF 每帧深度（已 mask+bilateral）逐像素，沿相机射线若到平面距离≤thr 且沿射线位移≤max_disp，则令 `depth=λ`；meta 记 `snapped_pixels`。**无重力/无米制假设**，平面来自当前深度自身（不是 GT）；它可以把噪点/弯曲表面拉向主平面（历史 dense_refine oracle/Isaac 参考：mean 348.7→265.0mm、@2cm 7.9→19.8%、Chamfer463.6→371.0mm；这是 Python 参考实现的结果，**不是** v24 C++ 的新 GT 结果）。
- **浮片裁剪**：Marching Cubes 后按三角连通分量，删 `<prune_min_tris=50` 面片的小分量；若全被删则保留最大分量（`kept_largest_fallback`）；重算 vertices/triangles/bounds/boundary_edges/nonmanifold_edges，meta 写 `prune{components_before/after, removed_components, v_before/after, t_before/after}`。实测：EuRoC 169→8、normal 511→9、Isaac 149→11、DA 174→2。主要价值是拓扑/渲染清洁，历史证明对 GT 精度影响~mm 级。
- 默认全部开启；`--legacy` 关闭四项（MV/bilateral/planes/prune）并完全复现 v23 的 V/T（实测 13,129/23,377）。CLI 另提供 `--no-mv/--no-bilateral/--no-planes/--no-prune/--mv-coverage-min/--max-planes/--prune-min-tris/--plane-thr-rel/--plane-disp-rel`；JNI 使用默认 Options。

### 2.5 meta/结果字段
`dense_meta.json` 新增（v23 字段全部保留）：`depth_model{name,kind,onnx_file,input_size,model_fallback_used,requested/loaded_model_path}`、`v24{rgb_input,input_has_chroma,...}`、`mv_consistency{requested,used,fallback,auto_fallback,coverage_min_threshold,coverage_mean/min/max,support_mean,conflict_mean,masks,frames_valid,mask_subsample,gaps,rules,reason}`、`bilateral{...}`、`planes{enabled,found,point_samples,median_depth,thr,max_disp,thr_rel,disp_rel,snapped_pixels,planes[],note}`、`prune{...}`、`vertices_raw_before_prune/triangles_raw_before_prune`、`readability{note}`、`v23_map_points_fallback{preserved,used,map_points_source}`；`timings_ms` 增 `mv_consistency/plane_ransac/prune`；`ondevice_result.json` 增 `depth_model/depth_input/rgb_input/input_has_chroma/mv_used/mv_fallback/mv_coverage_mean/planes_found/snapped_pixels/pruned_components/vertices_raw_before_prune/model_fallback_used`。`map_points_source=fallback_orb_known_pose_triangulation` 在 map_points<3 时与 v23 相同。

## 3. Host 实测（全部真实运行，1 thread，maxDim=96，WSL OpenCV 4.10）

| 用例 | 模型/输入 | 总耗时 | V / T | MV | 平面/吸附 | 裁剪 | RGB |
|---|---|---:|---|---|---|---|---|
| fallback_orb + `--legacy` | MiDaS 256 | 7.68s | 13,129 / 23,377 | off | — | off | 灰(R=G=B) |
| fallback_orb 新路径 | MiDaS 256 | 15.59s | **12,135 / 22,290** (raw 13,184/23,344) | **used 53.1%** | 5 / 6,090,756 px | 169→8 | 灰 |
| normal_orb 新路径 | MiDaS 256 | 18.95s | **18,840 / 34,553** (raw 22,299/38,875) | **coverage 32.0% → auto fallback** | 5 / 8,580,367 px | 511→9 | 灰 |
| fallback_orb `--mv-coverage-min 0.90` | MiDaS 256 | 23.30s | 12,975 / 24,247 | **auto fallback** (0.531<0.9) | 5 | 219→6 | 灰 |
| Isaac P0 RGB20KF | MiDaS 256 | 10.64s | **3,908 / 6,066** (raw 4,756/6,693) | **used 86.4%** | 5 / 3,564,710 px | 149→11 | **非灰 99.7% 顶点** |
| EuRoC fallback + DA V2 | DA static518 | **78.66s** (depth61.14s) | **11,947 / 21,881** | used 74.0% | 5 / 7,957,745 px | 174→2 | 灰 |
| 坏 DA → MiDaS 回退 (Isaac) | fallback MiDaS | 12.90s | 3,908 / 6,066 | used 86.4% | 5 | 149→11 | 非灰 |

- 说明：host 与 Android/真机耗时不可比；maxDim=128（Android 默认）比 96 更慢；MV/bilateral/plane 的 C++ 实现在 host 上把 40KF 新路径从 legacy 7.7s 拉到 15.6s（≈2×），normal 18.9s；没有做新 GT 评估。
- **v23 `<3 map_points` fallback**：fallback_orb 完整通过；`--legacy` 与 v23 同 V/T；新路径同样先 fallback（日志 `fallback ORB triangulation ... pts=3046`）。模型 fallback 实测成功。
- 全量证据：`docs/v24/dense/host_summary.json`、`evidence/{meta,logs}`、原输出 `dense_ondevice/build/test_tmp/out_v24_*`。

## 4. Android 接入 / 未测与风险

- `jniLibs` 两 ABI 已覆盖为 v24；lead 构建 APK 后即可用。**默认新路径**（无外部模型）无 Java 改动。
- lead 已在 `OnDeviceDenseJob` 加可选外部 DA：`files/models/depth_anything_v2_small_static518.onnx` 存在（>16MB）则传其绝对路径，否则 MiDaS；会先补 MiDaS sibling 作为回退。**该 Java 改动与本 native 匹配**：文件名含 `depth_anything`→DA 518；DA 加载失败→同目录 MiDaS（`model_fallback_used=true`）；`usedDaModel` / meta 标注以 lead 实现为准；**无需额外 patch**（不建议为了 DA 改 APK 资产）。
- **未测**：Android AVD/真机 v24（尤其 MV/plane/bilateral 设备耗时、内存/PSS、UI 进度、结果注册）；API29；arm64 真机；DA V2 在设备上的加载/OOM/耗时（host 78.7s/40KF）；新路径 GT 精度。**不要声称 v24 已在设备跑通**；需 lead 在 AVD 实测后补 artifacts。
- 风险：40KF 新路径 host 15.6s vs legacy7.7s，设备可能 1.5–3×；DA V2 更慢且内存高。如设备过慢，可临时仅用旧 MiDaS 路径（但 Options 无 JNI 开关；`--legacy` 仅 host CLI）或缩短关键帧/降 maxDim；lead 可决定是否增加开关。平面吸附是启发式，可能拉歪非平面物体；prune 可能删真实小物体；MV 覆盖率低时自动禁用。
- 历史 dense_refine 的 Isaac GT 结论仅支持“MV 小收益、平面吸附/后处理可改善可读性和局部误差、prune 主清洁”；**v24 的 C++ 实现未做 GT 精度再评估**，不能把历史数字当成 v24 实测。

## 5. 文件索引
- 源码：`xunjing/slam-research/dense_ondevice/src/dense_ondevice.cpp`、`dense_ondevice_core.hpp`、`CMakeLists.txt`；CLI flags 同文件 main。
- 构建：`prebuilt/x86_64|arm64-v8a/libdense_ondevice.so`、`build/ndk_build.log`、`build/host_v24_build.log`。
- 证据：`docs/v24/dense/{README_V24_DENSE.md,verification.json,host_summary.json,evidence/}`、`dense_ondevice/README_V24_DENSE.md`。
- test bundle：`dense_ondevice/build/test_tmp/{fallback_orb,normal_orb,isaac_rgb20}`；Isaac RGB20 由 `scripts/make_isaac_rgb_bundle.py` 生成（GT poses 只作输入位姿，不用于对齐；20 帧帧号 20..77 step3）。

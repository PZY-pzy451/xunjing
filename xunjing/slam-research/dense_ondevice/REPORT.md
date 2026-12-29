# dense_ondevice 实测报告 — task-29（v5 全自动 on-device 稠密重建库）

**日期：** 2026-12-28　**范围：** Android 原生 JNI 库 `libdense_ondevice.so`（MiDaS 深度 + VO RANSAC 对齐 + TSDF + table-free Marching Cubes 一站式）；host 真实 v4.0 37 关键帧 bundle 端到端验证；NDK x86_64/arm64 构建与符号校验；Android 集成交接（task-31, android-build）。
**未做（cpp-core 侧）：** 亲自在 Android 设备/AVD 运行本库、arm64 物理机运行、GT/米制精度评估、预览渲染的 GLES 实现（host 预览由 Python painter's algorithm 生成，仅证据）。**Android AVD 实测已由 android-build（task-31）完成**：x86_64 API35/API29 真实跑通，数字见 §5.1。

## 0. 结论

- **库已交付**：`prebuilt/x86_64/libdense_ondevice.so`（241,808 B，sha256 `1584097e…273aa5`）与 `prebuilt/arm64-v8a/libdense_ondevice.so`（228,504 B，sha256 `3ced0aa7…ad290`）；导出 `Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct` / `nativeVersion`（4 参 Java 签名），NEEDED=`libopencv_java4.so, libc++_shared.so, libm.so, libdl.so, libc.so`；可直接复制到 App `jniLibs/<abi>/`，复用现有 OpenCV/STL（`build/ndk_build.log`）。
- **host 真实 37KF 端到端成功**：真实 v4.0 bundle `map_20261228_115803`（37 关键帧、780 map_points、37 真实 EuRoC 图像）+ `midas_v21_small.onnx`（66,764,249 B）→ **maxDim=128：26,422 顶点 / 45,503 三角 / 26,422 点，6.97 s，峰值 RSS 288 MiB**；maxDim=160：**37,596 V / 63,628 T，7.37 s，298.6 MiB**；全部 37/37 帧 RANSAC 对齐成功；结果真实、非 task-26 host 资产复用。
- **验证**：55/55 host checks PASS（XMSH/PLY/meta 解析与一致性、错误路径、重复性）；同配置重复运行几何文件 sha256 完全一致；`out*/SHA256SUMS.txt` 已生成并在 `benchmark.json`。
- **已消息 android-build**：库路径/sha/JNI 签名/NEEDED/返回 JSON/进度方案/37KF 实测/maxDim 推荐 128/160 对照/预览/限制；不等待本报告即可集成。
- **Android AVD 实测已回填（android-build task-31，x86_64 模拟器；非 cpp-core 实测）**：API35 手动 **18,697 ms → 24,681 V / 41,935 T / 24,681 pts**；API29 **61,496 ms → 同 24,681/41,935**（API35/API29 xmesh sha 相同 `ef1cd672…5a872`，972,224 B）；自动链路 18,039 ms；无 native 报错/OOM/crash；host 128 的 26,422/45,503 与 Android 24,681/41,935 有 ~6.6%/7.8% 差异（OpenCV DNN/CPU 数值差异→RANSAC/ROI/mesh 差异，**Android 结果是本机新几何，非 host 资产**）；物理 arm64/MI8SE 未测。详见 §5.1 与 `benchmark.json → android_task31_measured_by_android_build`。
- **诚实限制**：所有长度为 VO relative_unit（非米制、无 GT）；MiDaS 逐帧对齐参数跨帧不稳（a 33–9561）；真实 mesh 有大量碎片/孔洞（128 档 boundary 6,567 / nonmanifold 30）；host RSS ≈288–299 MiB 含 DNN；Android AVD 已实测（页面 PSS ~104–109 MB，不同指标）；物理 arm64 仅交叉编译+符号检查。

## 1. 输入与 provenance（只读）

| 项 | 值 |
|---|---|
| v4.0 bundle | `xunjing/android/artifacts/v4.0.0-dense-recon/device-run/mono_maps/map_20261228_115803/`（`dense_keyframes.json` 37 帧、`map.json` 113 poses/780 map_points、`keyframes/frame_*.jpg` 37 张真实 EuRoC 752×480 灰度图） |
| 关键帧 | 37 帧；每帧 `Rwc[9]/twc[3]/K_row_major/K/D[4]/width=752,height=480/frame`；frames 约 9..119（详见 `depth_alignment.json` / bundle） |
| 相机 | K `fx=458.654, fy=457.296, cx=367.215, cy=248.375`；D `[-0.283408, 0.073959, 0.000194, 1.8e-5]`（k1,k2,p1,p2；k3=0） |
| 模型 | `xunjing/slam-research/dense_depth/models/midas_v21_small.onnx`，66,764,249 B（sha256 见 `benchmark.json`）；MiDaS v2.1 small 256，MIT（task-25）；**原样**使用 |
| 输入图像/深度 | 推理直接用原始 distorted 图像（752×480），**不 undistort**；深度 z_rel 与原始像素网格对齐；VO 对齐/融合均用 radtan 投影（K,D）；ROI 反投影用 30 次迭代逆畸变（与 OpenCV undistort 最大差 ~0.001 归一化，可忽略） |
| 构建 | host：WSL2 2 vCPU，g++ 9.4 `-std=c++17 -O2`，OpenCV 4.10 host `/opt/opencv-4.10.0`（core/imgcodecs/imgproc/dnn）；NDK：r26.2 clang 17.0.2，OpenCV Android SDK 4.10 `libs/<abi>/libopencv_java4.so` |

**数据边界**：v4 bundle 的位姿/地图来自 v3.1 单目 VO（EuRoC MH01 回放，relative_unit，无 IMU/重力），37 张图是 App v4 采集的真实关键帧副本；不是仓库实拍；无 GT 深度。深度是 MiDaS 单目相对深度，不是真实深度传感器。**对齐只用 VO map points + 位姿，无 GT。**

## 2. 引擎实现（`src/dense_ondevice.cpp`，~1,350 行）

### 2.1 读取与投影
- 自带 `mini_json.hpp` 只读 parser（复制自 task-22）；读 `dense_keyframes.json`（每帧 K_row_major 或 K、D 4/5、Rwc/twc、image_rel、width/height）和 `map.json` 的 `map_points[].xyz`；校验缺文件/缺图/无 map_points/JSON 错。
- **radtan 正/逆投影**本地实现（无 calib3d）：forward 与 OpenCV `projectPoints` 最大差 1.5e-11；inverse 迭代 30 次 vs `undistortPoints` 最大差 ~1e-3（边缘），用于 ROI 反投影。投影保留原始畸变像素，不重采样图像/深度。

### 2.2 MiDaS 推理（OpenCV DNN）
- `readNetFromONNX(model)`；`setPreferableBackend(DNN_BACKEND_OPENCV)`、`DNN_TARGET_CPU`；`cv::setNumThreads(1)`。
- 预处与 task-25 `depth_cli` 一致：BGR→RGB → `INTER_CUBIC` 256×256 → `/255` → ImageNet mean/std → NCHW。每帧 `net.setInput(blob); out=net.forward()`；输出 `[1,1,256,256]` → `INTER_LINEAR` 到 752×480 → `z_rel=1/max(disp,1e-3)`（higher=farther）；逐帧释放 blob/out。
- 37 帧推理：**2,847 ms（77.0 ms/帧）**，与 task-25 host 80.1 ms 一致；host CPU 1 线程。

### 2.3 逐帧对齐（RANSAC）
- 每帧：780 map points 用该帧 Rwc/twc/K/D 投影；可见点（z>0.05、像素内）→ 最近邻采样 `z_rel` 与 VO 相机 z；得到 n_points（37 帧均 ~700–780）。RANSAC 600 次线性拟合 `z_vo=a·z_rel+b`（a>0；18% 相对误差阈值；inlier LS 重拟合）；若 linear 不成立回退 scale-only RANSAC；无效帧跳过（本次 0 帧）。
- 结果（`out/depth_alignment.json`）：37/37 有效，全部 linear；mean inlier **48.49%**、median 42.95%；median of median rel err **7.84%**、max **10.46%**；a 33.2–9,561.4、b −8.07–18.74 → **跨帧极不稳定**（a=33 的帧把 z 压近常数；高 a 帧拉伸 ROI）。**未使用 GT，未平滑/伪造参数**；与 task-26 的 113 帧 57KF 结论（linear 95/113、mean inlier 47.9%、median err 8.29%、a 5.4–9577）一致：MiDaS 相对深度与 VO 稀疏几何跨帧尺度不一致。scale-only 对照（task-26）inlier 43.5%/err 8.43%，亦碎片化。
- 对齐后深度 `z_vo` 截断 (0.05, 40]；有效像素 **96.07%**；对齐结果临时写 `outDir/.od_depth_tmp/d_<frame>.f32`（float32 752×480，VO units），融合后删除（host 磁盘临时 ~53 MB）；**不把原始深度/图像复制进输出**。

### 2.4 ROI 与 TSDF
- ROI：37 帧对齐深度每 4px 反投影世界（radtan 逆畸变 + Rwc/twc），共 ~0.8M 采样；每轴 1–99 百分位 + 4% max-span margin → `x[-19.745,33.961], y[-19.977,13.924], z[1.209,38.258]`（比 task-26 的 ROI 大：37 帧中极端 a、b 帧导致远处/近处扩展；如实）。
- `maxDim=128`（推荐）：voxel=0.422885 units（ROI 最大边/127），grid 127×81×88=905,256 voxels；体素数组 17.27 MB（tsdf/weight/color sums 20 B/voxel）；trunc=4 voxel=1.6915 units；maxDim=160：voxel=0.337776，grid 160×101×110=1,777,600，数组 30.5 MB，trunc=1.3511。
- 逐融合帧：对全部体素投影（radtan）→ 采样临时对齐深度 → `sdf=d-z`；`sdf<−trunc` 跳过；`tsdf=clamp(sdf/trunc,−1,1)`；权重运行平均（w≤64），RGB 运行平均；`min_weight=3` 才参与 MC；深度无效(≤0/>40)跳过。每帧读原始 JPG 着色；合并统计：128 档 observed **326,174/905,256（36.0%）**、SDF 更新测试 3.58M、sign-change cells 22,204；160 档 observed 629,020/1,777,600（35.4%）、SDF 更新 6.76M、sign-change cells 31,305。

### 2.5 Marching Cubes 与导出
- 复用 task-26 **自写 table-free MC**：12 边交点（线性插值，edge-key 全局共享顶点）；6 面等高线段（2 交点直接连；4 交点用面中心值 decider 配对）；cube 内闭环→三角化（quad 短对角线）；TSDF 三线性梯度定向法向；面积加权平滑顶点法向；颜色三线性插值（顶点色）。
- 128 档：**26,422 V / 45,503 T / 26,422 点**；bounds `[-19.745,-19.977,5.861]..[33.538,13.854,37.999]`；boundary edges 6,567、nonmanifold 30；160 档：**37,596 V / 63,628 T**；boundary 10,376 / nonmanifold 56。
- 导出：`dense.xmesh`（XMSH v1，v4 DenseMapStore 已支持；64B header + float32 pos + int8 normals + RGBA8 + uint32 idx；128 档 1,048,120 B）、`dense_mesh.ply`（binary LE；xyz+normals+rgb+faces；1,305,308 B）、`dense_points.ply`（xyz+rgb；396,577 B）；`dense_meta.json`、`depth_alignment.json`、`ondevice_result.json`、`progress.txt`。V=26,422 与 37,596 均 <65,535（可转 uint16 索引；文件内 uint32）。颜色 R=G=B（EuRoC 灰度）；无纹理/UV。
- host 预览（仅证据，`scripts/render_preview.py` painter's algorithm）：`out/preview/contact_sheet.png` 4 视角可见 EuRoC 管道/地面/货架，碎片/孔洞明显；非 native 引擎输出、非 GLES。

## 3. host 实测（真实 37KF，`benchmark.json`、`build/host_real_*.log`）

| 指标 | maxDim=128（推荐） | maxDim=160 |
|---|---:|---:|
| keyframes / used | 37 / 37 | 37 / 37 |
| vertices / triangles / points | **26,422 / 45,503 / 26,422** | **37,596 / 63,628 / 37,596** |
| voxel / truncation (VO units) | 0.422885 / 1.691538 | 0.337776 / 1.351103 |
| grid | 127×81×88 | 160×101×110 |
| TSDF total / observed | 905,256 / 326,174 (36.0%) | 1,777,600 / 629,020 (35.4%) |
| sign-change cells | 22,204 | 31,305 |
| boundary / nonmanifold | 6,567 / 30 | 10,376 / 56 |
| total ms | **6,968** | **7,367** |
| depth_ms (DNN forward) | 2,847 | 2,818 |
| align_ms (RANSAC) | 127 | 127 |
| tsdf_ms | 1,116 | 1,455 |
| mc_ms | 14 | 24 |
| export_ms | 145 | 181 |
| elapsed_s / peak RSS | **7.05 s / 294,892 KB（288.0 MiB）** | **7.47 s / 305,736 KB（298.6 MiB）** |
| depth valid pixel fraction | 96.07% | 96.07% |
| xmesh / mesh.ply / points.ply / meta | 1,048,120 / 1,305,308 / 396,577 / 4,910 B | 1,477,924 / 1,842,631 / 564,187 / 4,914 B |

**关于总时间**：`total=6,968 ms` 比 `depth+align+tsdf+mc+export=4,249 ms` 多 ~2.7 s，差在图像读取/预处理、37 帧 ROI 反投影采样（30 次逆畸变迭代）、约 53 MB 临时深度写读、meta/结果写出等；未单独计时，未隐藏。**host 数字不是 Android 性能**；export/总时间受 host 负载影响（复跑 8.9s）。

**与 task-26 对比**：task-26：57 KF、Python 去畸变+全局 linear+160 网格 → 42,025 V / 70,735 T / 42,025 pts，host 3.0–3.9s，RSS ~107 MiB（无 DNN 推理，深度用 task-25 已算好的）；task-29：37 KF、不 undistort、每帧 linear RANSAC、on-device 路径（含 MiDaS 推理）→ 26,422 V / 45,503 T（128）/ 37,596 V / 63,628 T（160），~7s，RSS ~288–299 MiB。**关键帧少 20 帧 + 对齐/ROI 不同 → 面数更少是预期**；不同资产，不互相替换；v4.0 host 资产保留。

**深度对齐不稳定**：a 33.2–9561（跨 288×）、b −8.07–18.74；37 帧全 linear 但参数不稳；与 task-26 结论一致。ROI 相比 task-26 更大（x 53.7 vs 34.2 units）；因此 128 档 voxel 0.423（task-26 0.278）；160 档 0.338。未用 GT；不夸大为“恢复真实尺度”。实测点数量级（45k–64k 三角、26k–38k 点）满足 v5 on-device 目标（≥数千/上万），但**质量碎片化**（boundary 6,567/10,376；nonmanifold 30/56）。

### 3.1 外部 GT 对照（task-32，Isaac P0 仓库场景 — 非 EuRoC GT，不改变本任务结果）

task-32（isaac-data）对 **Isaac P0 仓库** 重新渲染真实 GT z-depth 并做了定量评测（`dense_eval_isaac/REPORT.md`、`results/{metrics,recon_metrics}.json`），虽不是 EuRoC 的 GT，但提供了 MiDaS 深度质量的独立量化证据，支持本报告“无 GT、非米制、mesh 碎片化、不宣称精度”的保守结论：

- **GT-depth TSDF/MC 真值网格**（dense_recon 引擎，米制 Z-up）：44,631 V / 82,277 T；对 GT 深度点云 GT→mesh 均值 **5.19 mm**（中位 3.01 mm，p90 8.46 mm）；**in-sample：@1cm 92.0% / @2cm 97.8% / @5cm 99.1%**；mesh→GT 10.85 mm（@2cm 87.0%）；Chamfer 16.04 mm、F@2cm 0.921 / F@5cm 0.967。**留出**（train 0–49 mesh → held-out 50–99 GT）：**@2cm 93.3% / @5cm 96.4%**，均值 8.50 mm（mesh→GT 101 mm 受参考集限制，不作主指标）。跨相机：cam1 mesh→cam0 GT **@2cm 95.6%**（7.27 mm）；cam0 mesh→cam1 GT @2cm 96.7%（6.71 mm）。（in-sample 非泛化；`dense_eval_isaac` 的 dense_meta 单位/灰度字段为 EuRoC 模板过时，应以它的 metric_semantics.json / recon_metrics.json 为准。）
- **MiDaS v2.1 small 256（本库使用的同款模型）在 Isaac GT 上**：raw Spearman 0.898；**ORACLE per-frame inverse-depth affine** MAE 0.930 m / RMSE 1.399 m / AbsRel 0.193 / δ1 0.632；即使使用 GT oracle 尺度对齐，MiDaS+oracle 重建对 GT 仅 **@2cm 7.9%、Chamfer 463.6 mm、235 分量** → 米制稠密重建不可用。DA V2 20 帧子集 oracle invd 0.444 m / AbsRel 0.072 / δ1 0.947（host 1.04 s/帧）。
- 结论：单目 MiDaS 的**相对深度/尺度不确定**不是仅 EuRoC 场景问题；本库用 VO 稀疏点逐帧 RANSAC 对齐（无 GT、a/b 跨帧不稳）产出的 mesh 只能作为 on-device 可视化/研究原型，**不能声称米制精度或泛化重建质量**。该对照来自 task-32 的 Isaac GT（不是 EuRoC），**未用于本任务的在线算法或参数调整**；EuRoC 无 GT，故本任务仍不做米制误差/覆盖率断言。

## 4. 验证（`scripts/test_host.py` → `build/host_tests.log` / `host_test_results.json`，55/55 PASS）

- **输出/格式**（out 与 out_max160）：XMSH magic/version/header/offset/总大小、V/T 与 meta 一致、索引范围、bounds 与 positions 一致、V<65535；mesh PLY header（binary LE, vertex/face 计数）；points PLY header；meta 顶层 `id/name/vertices/triangles/points/keyframes/source/method/bounds_min/bounds_max/generated_utc/counts/xmesh`；`ondevice=true`、`id=ondevice_*`；37/37 关键帧；result/alignment JSON；`progress.txt=done`。
- **错误路径**（均 `ok=false` + 明确 error、进程退出非 0、不崩溃）：缺模型 → `model file not found`；缺 dataset 目录 → `dataset directory not found`；缺关键帧图 → `keyframe image missing: ...`；`map_points=[]` → `map.json has too few map_points (<3)`；缺 `dense_keyframes.json` → `cannot read dense_keyframes.json`；失败时 `progress.txt` 写 `stage=error`。
- **重复性**：同配置复跑（`out_repeat/`）→ `dense.xmesh` / `dense_mesh.ply` / `dense_points.ply` sha256 与首次运行 **完全相同**；计数 26,422/45,503 一致；耗时 8.9s（host 负载）与 6.97s 差异正常。
- **NDK**：`build/ndk_build.log`：x86_64/arm64 编译 exit=0；ELF class/machine；NEEDED/SONAME；两个 JNI 符号（nativeReconstruct：x86 13,253B / arm64 8,976B；nativeVersion 28B/48B）；sha256 与 `prebuilt` 一致。arm64 未上物理机；x86_64 已由 android-build 在 API35/API29 AVD 实测跑通（§5.1）。

## 5. 与 android-build（task-31）交接

- 已消息（2 次）：库路径 x86_64/arm64、sha256、大小、JNI 签名（**4 参 Java 声明已与其实现完全一致**）、NEEDED/复用 OpenCV、返回 JSON 字段、`progress.txt` 阶段、dataset 输入格式（v4.0 map bundle 直接可用）、输出 `dense.xmesh/dense_points.ply/dense_mesh.ply/dense_meta.json` 与 `DenseMapStore` 兼容性（顶层 id/name/counts/bounds、`mesh_file`/`points_file`/`xmesh_file`）、`maxDim=128` 推荐与 160 对照、host 实测/内存、错误/重复性、预览、限制。
- 集成步骤：复制 `prebuilt/<abi>/libdense_ondevice.so` → `app/src/main/jniLibs/<abi>/`；保留现有 `libopencv_java4.so`/`libc++_shared.so`；`OnDeviceDense.nativeReconstruct(modelPath,datasetDir,outDir,maxDim)`（已有 Java 骨架可原样调用）；model = `files/models/midas_v21_small.onnx`（原样 66,764,249 B）；`progress.txt` 轮询；成功后按 id/name/source 注册 `dense_maps`。或者使用 `CMakeLists.txt` 源码集成。
- **Android 端实测已由 android-build 完成**（见 §5.1；加载/耗时/PSS/查看器 fps/自动链路实测；cancel/error UI 未在 Android 实测）；若需要更低内存，优先 `maxDim=128`，必要时 96 或更少关键帧（JNI 暂不支持子采样，可在 Java 侧准备子集 bundle）；`out/preview` 非 GLES。**若 Android 上 DNN 加载/性能异常，请发 logcat/返回 JSON，我可配合调整。**

### 5.1 Android AVD 实测回填（android-build task-31；x86_64 模拟器，非 cpp-core 亲自运行）

来源：android-build 消息 + `android/artifacts/v5.0.0-ondevice-dense/` 的 `ondevice_out_api35/`、`ondevice_out_api29/`、`README_V5_ONDEVICE_DENSE.md`、`verification.json`；摘入 `benchmark.json → android_task31_measured_by_android_build` 与 `build/android_feedback_task31.json`。

| 项 | API35（Android 15 x86_64 AVD，2048MB，1080×2340） | API29（Android 10 x86_64 AVD，1536MB，1080×2340） |
|---|---:|---:|
| 手动一键 native 总耗时 | **18,697 ms**（depth 14,711 / align 317 / TSDF 1,938 / MC 62 / export 20） | **61,496 ms**（depth 42,483 / align 587 / TSDF 6,695 / MC 31 / export 11） |
| 关键帧 | 37/37 | 37/37 |
| 顶点 / 三角 / 点 | **24,681 / 41,935 / 24,681** | **24,681 / 41,935 / 24,681** |
| voxel / trunc / grid | 0.425835 / 1.703339 units；128×81×88 | 同 |
| avg inlier ratio / median rel err | 0.4859 / 0.0825 | 同 |
| dense.xmesh | 972,224 B；sha256 `ef1cd6728c8a44fb2d8695ea69a06a3f2dc696fc10535f3d80215d61d505a872` | 同 sha（与 API35 byte-identical） |
| 内存 / 查看器 | 成功页 PSS 108,984 kB；查看器实体 **54.8–56.8 fps**、load 113 ms | 成功页 PSS 103,004 kB；查看器 PSS 116,138 kB、**12.2–15.6 fps** |
| 自动链路/进度 | 保存→自动重建→自动打开 3D：native **18,039 ms**（depth 14,359/align 229/TSDF 1,759/MC 63），同 24,681/41,935 | 进度截图「深度推理 28/37」@38.9 s |

- **host vs Android（如实）**：host 128 档 26,422 V / 45,503 T；Android 24,681 V / 41,935 T（V −6.59%、T −7.84%），xmesh host 1,048,120 B vs Android 972,224 B。Android OpenCV DNN/CPU 数值与 host OpenCV 4.10 x86_64 有微小差异 → 逐帧 RANSAC a/b、ROI、TSDF 体素化随输入变化 → mesh 不同；**Android 输出是本机新生成几何，不是 host 资产，也不是内置 DEMO**；不在 Android 上冒充 host 结果。API35 与 API29 的 Android 结果彼此完全一致（同 xmesh sha）→ Android 平台内可重复。
- Android 上无 native 报错/OOM/crash（API35/API29）；**cancel/error UI 未在 Android 实测**（引擎错误路径由 host 55/55 覆盖）；首次模型复制 0.98s（API35）/1.7s（API29）；查看器实体 fps 与 PSS 为 android-build 测量，非本报告 host 数字。**arm64 物理机/MI8SE 未测**；release APK 仅构建/签名/ABI 校验。APK 大小（android-build）：arm64 release 130,891,798 B、x86_64 bench 165,100,116 B（含 MiDaS 66,764,249 B + 本库 228,504 B）。

## 6. 限制与未完成

1. **Android 实测边界**：android-build 已在 **x86_64 AVD（API35/API29）** 实测跑通（§5.1：18,697ms/61,496ms、24,681V/41,935T、无 native 错误/OOM/crash）；**物理 arm64/MI8SE 未测**（arm64 仅交叉编译+符号检查）；cpp-core 未亲自在设备运行（Android 数字来自 android-build artifacts）。**host 与 Android mesh 不完全一致**（26,422V/45,503T vs 24,681V/41,935T；OpenCV DNN/CPU 数值差异 → RANSAC/ROI/mesh 差异）；不要把 host `out/` 当 on-device 资产。host RSS 288–299 MiB 含 DNN；Android 页面 PSS ~104–109 MB 是不同指标，不可直接比较；cancel/error UI 未在 Android 实测。
2. **无 GT、非米制、对齐不稳定**：VO relative_unit；a,b 跨帧不稳（33–9561）；mesh 碎片/孔洞；不用于测量/导航安全。
3. **真实 37KF 输出与 v4 task-26 不同**：不同关键帧数/对齐/ROI；不是 task-26 资产复用；v4.0 host 资产保持不动。
4. **颜色**：EuRoC 灰度 → R=G=B；无纹理/UV；未做 Isaac RGB 序列。
5. **未优化项**：DNN net 内存未进一步压缩/量化、多分辨率 TSDF、ROI 自适应裁剪、网格去浮片/简化/补洞、动态物体剔除、取消/进度中断、Java 侧子采样、iOS/其他 ABI；耗时总计含未拆分的 ~2.7s 预处理/ROI/temp I/O；host 计时受负载波动。
6. **许可**：EuRoC 研究许可；MiDaS MIT（task-25）；OpenCV Apache-2.0；本代码内部研究原型（无独立 LICENSE）。模型/原图不复制进 `out*`；仅派生网格。

## 7. 文件与复现

```
dense_ondevice/
  prebuilt/x86_64/libdense_ondevice.so     241,808 B  sha256 1584097e…273aa5
  prebuilt/arm64-v8a/libdense_ondevice.so  228,504 B  sha256 3ced0aa7…ad290
  android/OnDeviceDense.java               JNI 参考类 (package com.xunjing.slam)
  src/{dense_ondevice.cpp,ondevice_jni.cpp,dense_ondevice_core.hpp,mini_json.hpp}
  CMakeLists.txt
  scripts/{build_host.sh,build_ndk.ps1,test_host.py,render_preview.py,make_benchmark.py}
  out/                  host 37KF maxDim=128 输出 (26,422V/45,503T) + preview + SHA256SUMS.txt
  out_max160/           host 37KF maxDim=160 输出 (37,596V/63,628T) + preview + SHA256SUMS.txt
  out_repeat/           重复性复跑（几何文件 sha 与 out 相同）
  benchmark.json / README.md / REPORT.md   (benchmark 含 android_task31_measured_by_android_build)
  build/{host_real_128.log,host_real_160.log,host_tests.log,host_test_results.json,
         ndk_build.log,ndk_x86_64_compile.log,ndk_arm64-v8a_compile.log,host_compile.log,
         android_feedback_task31.json, test_tmp/...}
```

```bash
cd '/mnt/d/视觉仓储/xunjing/slam-research/dense_ondevice'
bash scripts/build_host.sh                 # /tmp/dense_ondevice_cli
BUNDLE='/mnt/d/视觉仓储/xunjing/android/artifacts/v4.0.0-dense-recon/device-run/mono_maps/map_20261228_115803'
MODEL='/mnt/d/视觉仓储/xunjing/slam-research/dense_depth/models/midas_v21_small.onnx'
/usr/bin/time -f 'ELAPSED=%e s MAXRSS=%M KB' /tmp/dense_ondevice_cli --model "$MODEL" --dataset "$BUNDLE" --out out --max-dim 128
/usr/bin/time -f 'ELAPSED=%e s MAXRSS=%M KB' /tmp/dense_ondevice_cli --model "$MODEL" --dataset "$BUNDLE" --out out_max160 --max-dim 160
python3 scripts/test_host.py && python3 scripts/render_preview.py out && python3 scripts/make_benchmark.py
# NDK (Windows PowerShell):  powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_ndk.ps1
```

（`scripts/build_ndk.ps1` 含中文路径，需 UTF-8 BOM；仓库内文件已保存为 BOM。）

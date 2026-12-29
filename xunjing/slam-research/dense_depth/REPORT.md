# 单目深度基础模型实测与 EuRoC 稠密深度 — REPORT（task-25）

- 任务：为 v4 稠密重建（TSDF/Marching Cubes，task-26）与 Android v4（task-27）选型/实测“真正稠密”的单目深度模型：
  下载真实权重、记录来源/SHA/许可/输入/输出语义；用 OpenCV 4.10 DNN（或说明替代 runtime）实际推理；测 host CPU ms/FPS/内存；
  在真实 EuRoC MH01 frame_000..119（752×480 灰度）生成逐帧稠密深度并验证 100% 像素有效、动态范围；
  用 v3.1 VO 位姿+780 稀疏点做尺度一致性分析（无 GT）；给 Android-ready 建议/模型/C++ 参考；与 cpp-core/android-build 协作。
- 目录：`xunjing/slam-research/dense_depth/`（只写此目录）。日期：2026-12-28。机器可读：`benchmark.json`。
- 一句话结论：**MiDaS v2.1 small 256 是当前最实用的默认（OpenCV 4.10 DNN 可读、80ms/帧 1T、64MB、MIT、100% 稠密），已生成 EuRoC120 全量逐帧深度并给出 per-frame VO 对齐版；Depth Anything V2 Small 视觉更锐、VO 一致性略好（误差 0.096 vs 0.105–0.108），但 OpenCV 4.10 需静态化且 1.07–1.59s/帧（19–33×慢、RSS 755MB、99MB），只适合 host/离线关键帧或可选质量模式。raw 相对尺度跨帧差 ~3×，必须 per-frame 对齐后才能喂 TSDF。**

---

## 1. 候选调研与模型来源/许可

| 候选 | 实测？ | 来源 / SHA-256 / 大小 / 许可 | 输入/输出 | OpenCV 4.10 DNN | 结论 |
|---|---|---|---|---|---|
| **MiDaS v2.1 small 256** (`model-small.onnx`) | **是（主）** | `https://github.com/isl-org/MiDaS/releases/download/v2_1/model-small.onnx`；SHA `2d8c6cb8f415229daf1eb041024208e2608c9f98e17c81cc7c6ecb449c56fd58`；63,764,249 B；**MIT**（`models/LICENSE-MiDaS-MIT.txt`；repo isl-org/MiDaS） | 输入 `[1,3,256,256]` RGB，ImageNet mean/std，bicubic；输出 `[1,256,256]` **relative inverse depth**（disparity-like，越大越近；每帧任意尺度；**非米制**）；opset 10 | **可加载/可跑**（97 Conv 等）；80ms 1T | 推荐默认（host+Android OpenCV DNN） |
| **Depth Anything V2 Small 518** | **是（可选，30 关键帧）** | 原始：`https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/main/onnx/model.onnx`（SHA `afb6a5c2…f10c`，99,060,839 B，**Apache-2.0**，`LICENSE-DepthAnythingV2-Apache2.txt`）；**静态化派生**：`models/depth_anything_v2_small_static518.onnx`（SHA `96c9bc32…83ff`，99,004,206 B） | 输入 `[1,3,518,518]` RGB，ImageNet mean/std（preprocessor size 518、ensure_multiple_of 14）；输出 `[1,518,518]` relative inverse depth（实测与 MiDaS raw Pearson 0.958 → 越大越近）；opset 14 | 原始 dynamic：**失败**（`Shape: dynamic 'zero' shapes are not supported`）；static518：**可跑**（1T 1.59s / 2T 1.07s） | 质量可选（host/离线关键帧）；不推荐实时手机 |
| DA V2 Small quantized | 仅检查 | `onnx/model_quantized.onnx`；SHA `fcf51f1b…20d`；27,258,801 B；Apache-2.0 | 动态 shape；包含 `DynamicQuantizeLinear/ConvInteger/MatMulInteger/Erf/Cast` | **不支持**（未加载） | 只有 ORT 可能；未测，不算已验证 |
| FastDepth | 否 | 时间盒内未找到可靠官方 ONNX；NYUv2 224×224 米制深度倾向 | — | — | 未评测，不参与比较 |
| （非深度）YOLOv8n-oiv7 / COCO | 不适用 | task-21 语义检测；不能产生深度 | — | — | 不用于深度 |

**Depth Anything 静态化细节**：原始导出的 `pixel_values` 是 `[batch,3,H,W]` 动态 shape，图中含 Shape/Gather/Slice 等动态节点；
OpenCV 4.10 ONNX importer 在 `Shape` 节点报 `dynamic 'zero' shapes are not supported`。处理：固定输入 `[1,3,518,518]` → `onnx.shape_inference.infer_shapes` →
`onnxslim 0.1.101` simplify（1.1s，节点 661）→ 输出变 `[1,518,518]`；**验证**：Windows ORT 对 frame_000 的 dynamic vs static 输出 max abs diff **4.41e-5**；
OpenCV 4.10 C++ `readNetFromONNX` + forward 实测 518×518 输出（1T 1.54–1.62s，2T 1.04–1.12s）。**OpenCV 5.1 Python 可直接读原 dynamic 版（未作为目标 runtime）**。

**预处理/后处理（两模型一致）**：
- BGR→RGB；`resize` 到模型输入（MiDaS 256×256 `INTER_CUBIC`；DA 518×518 `INTER_CUBIC`）；`/255`；按通道 `(x-mean)/std`（mean [0.485,0.456,0.406], std [0.229,0.224,0.225]）；NCHW float32 blob。
- 输出 raw disp（越大越近）。上采样到原图 480×752（`INTER_LINEAR`）→ `z_rel = 1 / max(disp, 1e-3)`（越大越远）。`raw` 与 `depth_rel` 都存 `.npy`。
- `raw` 中偶有 0/近 0（MiDaS 部分帧 raw min=0；DA 约 0.0007% 像素 <1e-3）→ `z_rel` clamp 最大 1000；对齐时 `z_rel` 的极端远点会被 clip。

## 2. 实测环境与协议

- Host：WSL2 Ubuntu 20.04.5，2 logical CPUs（1 核×2 线程，i9-14900KF VM 配额），1904 MB RAM + 5 GB swap；g++ 9.4 `-O2`；OpenCV 4.10.0 源码（`/opt/opencv-4.10.0`）。
- Windows 辅助：Python 3.11 + onnxruntime 1.32（导出/静态对比/校验）；Python 3.13 + numpy/PIL/matplotlib（绘图/装配）；OpenCV Python 5.1 仅临时 smoke（非报告延迟）。
- 计时：`src/depth_cli.cpp` 的完整路径（读图→预处理→forward→上采样→z_rel→npy/PNG 写盘）中的 `infer_ms`（preprocess+forward；写入/读图另计 total_ms）；
  `bench_ms` 为预处理好的 blob 的 forward-only 多次（MiDaS 1T/2T 30 次；DA 2 次）；`/usr/bin/time -v` 取进程 RSS。
  **host 数字不是手机 FPS；未做 Android 真机/模拟器深度推理**。
- 数据集：EuRoC MH01 cam0 `frame_000..119.jpg`（真实 752×480 灰度，来自 `xunjing/android/app/src/main/assets/mono/replay_euroc_mh01/`，replay.json K/D）；
  Isaac `warehouse_smoke_01` RGB 9 张（每 12 帧；仅色彩路径）；VO 用 `xunjing/android/artifacts/v3.1.0-hybrid-detector/device-run/mono_maps/map_20261228_102517/map.json`（trajectory 7..119 `Rwc/twc` camera→world，780 map_points，VO relative_unit，非米制）。
- **没有任何深度 GT**（EuRoC MH01/Isaac 均未使用 GT 深度/外部标定）；所有“误差”均为与 VO 稀疏点的一致性（alignment residual），不是深度精度。

## 3. 推理结果与延迟

### 3.1 MiDaS v2.1 small — EuRoC120（全部 120 帧，1 线程）

- 120/120 帧成功；每帧 480×752 = **361,062 像素，全部有效**（无洞/无 NaN；模型 dense 输出）；`depth_rel` 全 >0、finite。
- 耗时：`infer_ms` mean **80.096** / median **79.359** / p95 **86.78** / min 74.88 / max 90.91 / std 3.25；总 **23.096 s**；infer FPS 12.5。
  单图前向 bench（20 iters）：mean **75.882** ms（median 75.964，p95 77.734）→ **13.18 FPS**。
- 2 线程整段 120 帧：infer mean **48.022** / median 47.821 / p95 50.75；总 **8.77 s**；infer FPS **20.8**；bench 47.83ms。加速 1.67×。
- RSS：**281,976 KB ≈ 275.3 MiB**（1T；2T 281,860 KB）。
- 动态范围：raw disp 全局 min 0.0 / max 1668.27（每帧中位 194–609）；`z_rel` 每帧中位 **0.00164–0.00514**（跨帧 3.1×，与尺度不一致一致）；z_rel 0.000599–999.999（极远/零 disp clamp）。
- 典型帧：frame 0 raw 54.7/394.9/1088.0 → z_rel .00092/.00253/.0183；frame 60 raw 118.2/355.0/1252.6 → .00080/.00282/.00846；
  frame 119 raw 86.7/419.0/1103.1 → .00091/.00239/.01153（min/median/max）。
- 视觉：整体深度顺序正确（近木板/网/地面亮，远墙/顶棚暗）；256 输入较平滑，托盘/网/细栏杆模糊；frame 0 左侧人偶/人物被并入近景（动态/反光/单目歧义）。
  见 `results/samples/euroc_midas_contact.jpg`。

### 3.2 Depth Anything V2 Small static518 — 30 keyframes（every 4th，2 线程）

- 30/30 帧成功（frame_000,004,…,116），100% 有效像素；`raw` 518×518；`depth_rel` 480×752。
- 2T `infer_ms` mean **1065.129** / median **1104.253** / p95 **1158.53** / min 945.50 / max 1218.50；总 **36.086 s**；infer FPS 0.94；bench 2T 1123.3ms。
  1T bench **1589.62 ms**（0.63 FPS）；单帧 1T 早期实测 1537.8ms。RSS **754,848 KB ≈ 737 MiB**（1T/2T 接近）。
- 与 MiDaS 同帧对比（28 有 pose 帧；同一 VO 拟合流程，best-any）：
  - **MiDaS**：median |rel err| **0.1143**，p90 .1424，median Pearson **0.9397**，median inlier ratio **0.512**；
  - **DA V2**：median |rel err| **0.1065**，p90 .1288，median Pearson **0.9545**，median inlier ratio **0.575**。
  DA 在误差/Pearson/inlier 三项都略优（约 5–12% 相对改善），但耗时为 MiDaS 的 **~20–33×**。
- 视觉：**明显比 MiDaS 锐利**——托盘边界、货架/横梁、管道、栏杆/网格结构更清楚（`results/samples/euroc_midas_vs_dav2.jpg`）；仍有单目错误（反射、细网、远处结构）。
- raw 全局 0.0–11.334；深度中位 0.28–0.69（每帧）；0 值比例极低（frame0 0.00075%）。
- 结论：**DA V2 质量更好但太慢/太大** → 可作 host/离线关键帧高质模式，或未来 ORT Mobile/量化尝试；不适合当前手机实时/OpenCV DNN 默认。

### 3.3 Isaac RGB（9 帧，MiDaS 1T）

- 9/9 帧成功；infer mean 83.4ms / median 84.0ms（1T）；100% 有效；`out/isaac_key/midas_v21_small_256/`；
  `results/samples/isaac_midas_contact.jpg`：RGB 输入路径正常，托盘/地面/货架深度顺序合理；**无 GT、无对齐，仅色彩/质量冒烟**。

### 3.4 延迟汇总（host WSL2 2vCPU；非手机）

| 模型 | 线程 | mean ms | median | p95 | FPS（mean） | bench FPS | RSS MiB | 模型大小 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| MiDaS v2.1 small 256 | 1 | **80.10** | 79.36 | 86.78 | 12.5 | 13.2 | 275 | 63.7 MB |
| MiDaS v2.1 small 256 | 2 | **48.02** | 47.82 | 50.75 | 20.8 | 20.9 | 275 | 63.7 MB |
| DA V2 Small static518 | 1 | — (bench 1589.6) | — | — | 0.63（bench） | 0.63 | 737 | 99.0 MB |
| DA V2 Small static518 | 2 | **1065.13** | 1104.25 | 1158.53 | 0.94 | 0.89（bench 1123.3） | 737 | 99.0 MB |

（RSS 是整进程含 OpenCV+模型；DA 的 OpenCV DNN transformer 缓冲导致 ~755MB，手机内存风险高。`results/bench_*.log` 原始。）

## 4. VO 尺度一致性分析（无 GT；仅 VO 位姿/点）

### 4.1 方法

- 对每帧 fr∈7..119：取 v3.1 map 的 pose `Rwc`(row-major),`twc`；`p_cam = Rwcᵀ (p_world − twc)`；对全部 780 个 map_points 用 `K`、`D`（radtan，k1,k2,p1,p2）投影到像素；
  过滤 Z>0、(u,v)在 752×480 内、Z<200；双线性采样模型 `z_rel`（与 raw disp）；得样本 `(z_rel, z_vo=Zc)`。
  （包含未被该帧观测/遮挡的点 → 有离群；鲁棒拟合处理。）
- 三种对齐形式（RANSAC 600 次 + inlier LS 2 轮；inlier 阈值 25% 相对误差；要求 a/s>0）：
  - `pure_scale`: `z_vo = s · z_rel`
  - `affine_depth`: `z_vo = s · z_rel + t`
  - `inverse_depth`: `disp = a·(1/z_vo) + b` → `z_vo = a / (disp − b)`（MiDaS/DA 相对逆深度的物理形式）
- best 选择：inliers≥6、median|rel err|≤0.25、Pearson≥0.5（或 None）、正尺度；按 (inliers, −err) 选；`good` = inliers≥8、err≤0.30、Pearson≥0.5。
  **不强制使用 GT；s/t/a/b 均从 VO 点拟合；仅用于几何尺度对齐/评测，不宣称真实米制。**

### 4.2 MiDaS — 113 帧（7..119）

- **113/113 good**（全部有 ≥8 inliers、median err≤0.30、Pearson≥0.5）；可见 map 点 ~720–780/帧；inliers 中位 ~386–549。
- 选中形式：`pure_scale` **64**、`affine_depth` **36**、`inverse_depth` **13**。
- 三形式总体（各自全部拟合帧，非仅被选中）：
  | 形式 | 有拟合帧 | inlier ratio 中位 | median\|rel err\| 中位 | p90 err | median Pearson |
  |---|---:|---:|---:|---:|---:|
  | pure_scale | 113 | 0.52 | 0.108 | — | 0.946 |
  | affine_depth | 105（8 帧因负斜率/约束被拒） | 0.51 | 0.108 | — | 0.926 |
  | inverse_depth | 106 | 0.50 | **0.105** | — | **0.966** |
- **全局 vs 每帧**：
  - 全局 pure-scale：inlier 37,999，inlier ratio **0.44**，median err **0.122**，Pearson **0.934**；
  - 全局 affine：inlier 41,599，ratio 0.48，median err 0.101（但 Pearson **0.284** → 斜率/偏移退化，不可用）；
  - 全局 inverse：inlier 19,431，ratio 0.23，median err 0.133，Pearson 0.959；
  - 每帧（best 形式）：ratio ~0.50–0.52、median err 0.105–0.108、Pearson 0.93–0.97。
  → 逐帧拟合明显优于单一全局尺度；`affine_depth` 在窄深度范围/远点多的帧会退化（RANSAC 曾给出负斜率；已约束 s>0 并按 Pearson/误差选优），**inverse-depth / pure-scale 更稳**。
- **跨帧尺度**：`s_eff = median(z_vo_pred)/median(z_rel)`（best 形式）：p10 **2196.1** / median **4836.9** / p90 **6300.1**；**p90/p10=2.87×，CV=0.325**。
  原始相对深度不可直接融合：必须 per-frame 对齐（`aligned_vo` 使用 best 形式，已 clip [~0.9,100] VO units）。
- aligned 质量（sanity）：aligned 回采全部可见 map 点（含 out-of-inlier）8 帧抽查 median|rel err| = 0.285/0.255/0.211/0.183/0.260/0.145/0.201/0.352（25% 内比例 .45/.49/.69/.71/.49/.83/.62/.41）；
  inlier-only 指标更乐观（0.105–0.108）。对齐文件 113 个，min 0.903，frame-max 中位 64.9，max 100（clip）。
- cpp-core 独立 TSDF 对照（其消息/`dense_recon` REPORT §2.3）：用我的 aligned_vo 做 18% 阈值回采 mean inlier **44.9%**、median err **8.82%**；
  41,533V/70,188T/41,533 pts（3.16s，boundary 10,900，nonmanifold 114）；最终资产改用 `depth_rel`+其逐帧 linear RANSAC（42,025V/70,735T/42,025 pts，57 关键帧，3.0–3.9s，RSS~107MiB；其对齐 mean inlier 47.9%、median err 8.29%）。
  两版数量级/视觉接近；无 GT 不宣称哪版更准确；我的 aligned_vo/scale_params 作为可选输入保留。**最终资产深度来源：`dense_depth/out/euroc120/midas_v21_small_256/depth_rel/frame_XXX.npy`（MiDaS v2.1 small）**。

### 4.3 Depth Anything V2 Small — 28 有 pose 关键帧

- **28/28 good**；选中 `pure_scale` 13、`inverse_depth` 9、`affine_depth` 6。
- inverse-depth 拟合（全部 28）：inlier ratio 中位 **0.56**，median|rel err| **0.096**，Pearson **0.970**；pure-scale 0.54/0.114/0.957；affine 0.50/0.126/0.873。
- 同 28 帧 best-any：DA median err **0.1065**、Pearson **0.9545**、inlier **0.575**；MiDaS **0.1143**、**0.9397**、**0.512** → DA 略优。
- 全局 vs per-frame：全局 pure-scale DA：ratio 0.34、err 0.120、Pearson 0.949；全局 inverse：ratio 0.16、err .128、Pearson .952；per-frame 明显更高 inlier。
- 跨帧尺度：DA `s_eff` p10/median/p90 = **11.03 / 19.94 / 33.74**（**3.06×**, CV 0.398）→ 同样 per-frame 对齐必需。
- `aligned_vo`：28 文件（frame_008..116 step4），min 1.15、median-of-median 16.15、max 100（clip）。

### 4.4 结论：对齐可行、尺度不一致

1. **per-frame 尺度/偏移对齐可行**：MiDaS 113/113、DA 28/28 good；中位 inlier ratio 0.50–0.58（25% 阈值），inlier median 误差 0.096–0.108，Pearson 0.93–0.97。
2. **raw 尺度跨帧不一致**（~2.9–3.1× p90/p10；CV 0.33–0.40）→ 不能单一全局 scale；全局对齐 inlier/误差明显退化。**TSDF 必须用 per-frame 对齐（推荐直接用我的 aligned_vo 或 depth_rel+每帧参数）**。
3. 误差来源：VO 稀疏点本身有噪声/尺度漂移/遮挡/动态点；模型域偏移（仓库/实验室、灰度、反光、单目歧义）；对齐为 in-sample，数字偏乐观；**无 GT，不能宣称“深度准确度”**。

## 5. 样本观察与可视化

- `results/samples/euroc_midas_contact.jpg`：frame 0/30/60/90/119 源图+MiDaS；近景木板/网亮，远墙/顶棚暗；整体结构/相对顺序正确；边缘平滑，256 分辨率丢失细结构。
- `results/samples/euroc_midas_vs_dav2.jpg`：同 4 帧 MiDaS vs DA V2。**DA 明显更锐**（托盘/货架/横梁/栏杆/网）；MiDaS 仅大块趋势。DA 也有单目错误（反光/细网/远处混淆）。
- `results/samples/depth_vs_vo_scatter.png`：4 帧 z_rel–z_vo 散点，蓝 inlier/灰 outlier，红线为 best fit（inverse 曲线/线性）。
- `results/samples/scale_per_frame.png`：MiDaS/DA 每帧 s_eff（对数）——波动明显（跨帧 ~3×）；按形式着色。
- `results/samples/midas_vs_dav2_keyframes.png`：同 28 帧误差/Pearson 对比（DA 略优、但慢 19–33×）。
- `results/samples/aligned_vs_raw_frame060.png`：raw disp vs VO-aligned 深度（frame 60）；aligned 中位 ~13.7 VO units。
- `results/samples/isaac_midas_contact.jpg`：Isaac RGB+MiDaS（仓库托盘/地面/货架合理；无 GT）。

## 6. Android / 集成建议

### 6.1 推荐（默认）
- **模型**：`models/midas_v21_small.onnx`（63.7MB，MIT，opset 10）；OpenCV 4.10 DNN **已实际加载/推理**；host WSL2 1T 80ms/帧、2T 48ms/帧。
- 预处理/后处理（C++ 参考 `src/depth_cli.cpp`，`--kind midas`）：BGR→RGB → resize 256×256 INTER_CUBIC → /255 → ImageNet mean/std → blobFromImage → forward → 输出 [1,256,256]（越大越近）→ resize 回 480×752（INTER_LINEAR）→ `z_rel=1/max(disp,1e-3)`。
- **对齐**：TSDF 前必须 per-frame 尺度对齐（`scale_params.json` 的 pure/affine/inverse 形式；或 `aligned_vo` 用于 EuRoC120 这批帧）。对齐只用 VO 点；**非米制**。
- 手机侧：深度每 N 关键帧跑一次（建议 4–6 帧间隔起测）；**真机实测**延迟/内存后再定；64MB 模型不要默认塞进 <100MB APK（可选下载或转换 NCNN/TFLite；未做，不宣称）。
- 参考 C++ 编译：`bash scripts/build_host.sh`（g++ + `/opt/opencv-4.10.0`；`depth_cli` 可 `--threads 1|2 --bench-iters N --no-write`）；Android 移植把文件/npy IO 换成 JNI 输入 Mat/输出 float[]（核心 ~60 行）。

### 6.2 可选质量模式 / 不推荐
- `models/depth_anything_v2_small_static518.onnx`（99MB，Apache-2.0）：OpenCV 4.10 可跑但 1.07–1.59s/帧 host、RSS 755MB；仅 host/离线关键帧或将来 ORT Mobile/量化/NCNN（未做）；不适合当前手机实时。
- 原始动态 `depth_anything_v2_small.onnx`：OpenCV 4.10 **不能**加载；只给 ORT/再导出。
- 量化 27MB：仅 ORT 可能；**未验证**。FastDepth：未评测。

### 6.3 与 task-26 / task-27
- cpp-core（task-26）：真实 EuRoC120 稠密深度已在 `out/euroc120/midas_v21_small_256/`（`depth_rel` 120 帧 + `aligned_vo` 113 帧 + `scale_params.json` + `meta.json`）；cpp-core 已用 `depth_rel` 做最终 TSDF（57 关键帧，42,025V/70,735T/42,025 pts，3.0–3.9s，RSS~107MiB），并完成我的 aligned_vo 对照（其 REPORT §2.3）；最终 dense 资产由 cpp-core 交付 android-build。
- android-build（task-27）：v4 渲染/关键帧采集/导入由 task-26/27 负责；若手机端接深度，建议先 MiDaS 256（OpenCV 4.10），DA 只考虑离线/后续 ORT；未做真机深度推理，不替 android-build 宣称手机 FPS。模型/格式/阈值/许可我已同步。

## 7. 复现与文件

见 README §6/§7。关键产物：
- 模型：`models/midas_v21_small.onnx`、`depth_anything_v2_small_static518.onnx`、原始/量化 DA；`MODEL_MANIFEST.json`、license 文本；
- 代码：`src/depth_cli.cpp`、`scripts/build_host.sh`、`scripts/vo_consistency.py`、`scripts/make_plots.py`、`scripts/assemble_benchmark.py`；
- 深度：`out/euroc120/midas_v21_small_256/`（120 raw+120 depth_rel+120 PNG+120 gray src+meta+scale_params+113 aligned）、`out/euroc_key4/dav2_small_static518/`（30/30/30/28）、`out/isaac_key/midas_v21_small_256/`（9）；
- 一致性：`results/vo_consistency/midas_v21_small_256/vo_consistency.json`（113 帧逐帧）、`results/vo_consistency/dav2_small_static518_key4/vo_consistency.json`（28 帧）；
- 图：`results/samples/*`；日志：`results/bench_*.log`、`*_run.log`；机器可读：`benchmark.json`。

## 8. 局限与诚实声明

1. **无深度 GT**：EuRoC MH01 没有可用深度真值（无 GT 深度/激光/官方深度）；所有“误差/inlier/Pearson”为与 VO 稀疏 map 点的自洽性，**不是绝对深度精度，不能换算成米制误差**；不能宣称“更准”。
2. **对齐 in-sample / 无 hold-out**：per-frame 拟合与评估用同一批可见 map 点；inlier-only 指标偏乐观；all-visible 回采误差更大（0.15–0.35）。
3. **VO 本身相对尺度/有噪声**：780 点稀疏、含外点/遮挡/未观测点；VO 尺度漂移与模型尺度混在一起；对齐的 s/t 是拟合量不是标定参数。
4. **单目模型局限**：相对逆深度/相对深度（**非米制**）；尺度跨帧不一致（~3×）；反光、细网/栏杆、动态人、运动模糊、低光/灰度域偏移会错；MiDaS 256 较粗；DA 更锐但 19–33×慢、99MB、RSS 755MB。
5. **未验证**：Android 真机/模拟器深度推理与内存；quantized DA（仅 ORT 可能）；FastDepth；NCNN/TFLite/ORN Mobile；手机端实时 TSDF；完整 120 帧 DA V2（只跑 30 关键帧）；Isaac VS 深度 GT/对齐。
6. **时间盒**：DA V2 只做 30 关键帧（every 4）；yolo/语义与深度融合未做（动态人未 mask，TSDF 可能被污染）；所有 host 数字为 WSL2 2vCPU，不是手机 FPS；未做模型微调。
7. 许可：MiDaS 权重/代码 MIT（保留 `LICENSE-MiDaS-MIT.txt`）；DA V2 / onnx-community 导出 Apache-2.0（保留 `LICENSE-DepthAnythingV2-Apache2.txt`）；数据集 EuRoC/Isaac 只评测、不随模型分发；商用/再分发请自行复核上游条款（尤其 onnx-community 导出与原始 DA V2 的关系）。

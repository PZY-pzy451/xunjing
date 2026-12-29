# dense_depth — 单目深度基础模型实测与 EuRoC 稠密深度（task-25）

为 v4 稠密三维重建（TSDF + Marching Cubes）提供**真实可用的逐帧稠密深度**，并评估 Android-ready 单目深度方案。
本目录只写 `xunjing/slam-research/dense_depth/`；未改其他目录。

> 机器可读：**[benchmark.json](benchmark.json)** · 详细报告：**[REPORT.md](REPORT.md)** ·
> 模型清单/许可：`models/MODEL_MANIFEST.json`、`models/LICENSE-*` ·
> 真实 EuRoC120 稠密深度：**`out/euroc120/midas_v21_small_256/`**（见 `README_FORMAT.txt`） ·
> 对齐版（VO relative_unit，供 TSDF）：`out/euroc120/midas_v21_small_256/aligned_vo/frame_007..119.npy`

## 1. 结论（实测）

| 候选 | 许可 / 大小 | OpenCV 4.10 DNN | Host 延迟（WSL2 2vCPU） | 有效像素 | 输出语义 | 结论 |
|---|---|---|---|---|---|---|
| **MiDaS v2.1 small 256**（`model-small.onnx`） | **MIT** / 63.7 MB | **可加载/可跑**（opset 10） | **80.1 ms/帧（1T）→ 12.5 FPS**；48.0 ms（2T）→ 20.8 FPS；RSS ~275 MB | **100%**（无洞/NaN） | relative inverse depth（越大越近；256×256）；`z_rel=1/disp` 越大越远；**非米制** | **推荐默认**：host + Android OpenCV DNN 可行；EuRoC120 全量已跑 |
| **Depth Anything V2 Small 518**（static ONNX） | Apache-2.0 / 99.0 MB | 原始动态 ONNX **不行**（Shape zero shapes）；**我们静态化后可在 OpenCV 4.10 跑**（518×518） | **1.59 s/帧（1T）/ 1.07 s（2T）**；RSS ~755 MB | **100%** | relative inverse depth（越大越近）；**非米制** | 质量明显更锐利、VO 一致性略好；**只建议 host/离线关键帧/可选高质量模式**，不适合手机实时（除非 ORT/NCNN/量化，未验证） |
| Depth Anything V2 Small quantized（27.3 MB） | Apache-2.0 / 27.3 MB | **不支持**（MatMulInteger/ConvInteger/DynamicQuantizeLinear/Erf）→ 需 ORT | 未测 | — | — | 仅 ORT 候选，**未验证**，不要当已测 |
| FastDepth | — | — | — | — | — | 时间盒内未获取可靠官方 ONNX，**未评测** |

- **推荐 Android/host 默认：MiDaS v2.1 small 256 ONNX**（`models/midas_v21_small.onnx`，64 MB，MIT，OpenCV DNN 4.10 可读）。
  host 2-vCPU 1 线程 80ms/帧；**手机需实测**（host 不是手机 FPS）。若 APK 体积受限：64MB 模型不要默默塞进 <100MB APK → 做可选下载/或后续 NCNN/TFLite 转换。
- **质量优先可选用 DA V2 Small static518**（`models/depth_anything_v2_small_static518.onnx`，99MB，Apache-2.0）：图明显更锐利（货架/托盘/栏杆结构清楚），
  VO 一致性略好（28 关键帧：median err 0.106 vs MiDaS 0.114；Pearson 0.955 vs 0.940）；但 host CPU 1.07–1.59s/帧（19–33×慢）、RSS 755MB。
  仅适合 host 离线关键帧或将来 ORT Mobile/量化后尝试（**未在设备验证**）。
- **必须 per-frame 做 VO 尺度对齐**：MiDaS raw 相对尺度跨帧不一致（等效尺度 s_eff p10/median/p90 = **2196 / 4837 / 6300**，p90/p10 = **2.87×**，CV 0.325；
  DA 关键帧 3.06×、CV 0.398）。全局单一 scale 不够（global pure-scale：inlier 44%、err 0.122、Pearson .934；per-frame：52%、0.108、.946）。
  已对齐的 `aligned_vo/frame_007..119.npy` 可直接供 TSDF；**非真实米制**（VO relative_unit）。

## 2. 已生成的真实深度数据

### 2.1 MiDaS v2.1 small — EuRoC MH01 frame_000..119（全部 120 帧，推荐主数据）
`out/euroc120/midas_v21_small_256/`（详见 `README_FORMAT.txt`）

| 文件 | 形状/类型 | 含义 |
|---|---|---|
| `raw/frame_XXX.npy` | float32 (256,256) | 模型原始输出 = **relative inverse depth**（disparity-like；越大越近；每帧任意尺度） |
| `depth_rel/frame_XXX.npy` | float32 (480,752) | `z_rel = 1/max(upsample(raw),1e-3)`；**越大越远**；每帧任意尺度；全部 >0 & finite |
| `depth_png/frame_XXX.png` + `_gray_src.png` | 752×480 PNG | INFERNO 伪彩（亮=近）+ 原灰度图（120 张全） |
| `meta.json` | — | 预处理/输出语义/每帧耗时与 raw/z_rel min-med-max |
| `scale_params.json` | — | 每帧 VO 对齐：`form, s/t 或 a/b, inliers, inlier_ratio, median_abs_rel_err, pearson, s_eff` |
| **`aligned_vo/frame_007..119.npy`** | float32 (480,752) | **TSDF 直接用**：每帧最优形式对齐到 **VO relative_unit**（越大越远；clip [~0.9,100]；113 文件；frames 0–6 无 VO 位姿无对齐文件） |

- 120/120 帧 **100% 有效像素**（无洞、无 NaN；模型稠密输出）；raw disp 全局范围 0–1668（每帧中位 194–609），z_rel 每帧中位 0.00164–0.00514；raw 偶有 0/近 0 → z_rel clamp（最大 1000）→ 对齐时 clip。
- 推理：infer mean **80.096 ms**（median 79.36，p95 86.78，120 帧总 23.1s，1T）；2T 整段 120 帧 mean **48.02 ms**（总 8.77s）。bench（单图前向）1T 79.24ms / 2T 47.83ms。
- 尺寸/内存：进程 RSS **275.3 MiB**（1T/2T）；模型 63.7MB。

### 2.2 Depth Anything V2 Small static518 — EuRoC keyframes every 4（30 帧）
`out/euroc_key4/dav2_small_static518/`（`README_FORMAT.txt` 同 layout）：frame_000,004,…,116；`raw` 为 (518,518)；`depth_rel` (480,752)；30 张 PNG；
2T infer mean **1065.1 ms**（median 1104.3，p95 1158.5，30 帧 36.1s）；1T bench 1589.6ms；RSS **755 MiB**；
`aligned_vo/frame_008,012,…,116.npy`（28 个有 pose；clip ≤100）。
**静态化**：原 dynamic ONNX 在 OpenCV 4.10 报 `Shape: dynamic 'zero' shapes are not supported`；固定 input [1,3,518,518] + onnx.shape_inference + onnxslim 0.1.101
→ `depth_anything_v2_small_static518.onnx`（99,004,206 B）；与 dynamic ORT 输出 max abs diff **4.41e-5**；OpenCV 4.10 C++ 实际可跑。

### 2.3 Isaac Sim RGB 色彩路径验证（9 帧）
`out/isaac_key/midas_v21_small_256/`（warehouse_smoke_01 cam0 每 12 帧 9 张 PNG；infer mean 83.4ms，100% 有效；图见 `results/samples/isaac_midas_contact.jpg`）。
仅验证 RGB 输入与深度图合理（托盘/货架/地面），**无 GT、未做 VO 对齐**，不作精度宣称。

## 3. 与 VO 稀疏点深度的一致性（无 GT；仅 VO 位姿/点）

方法（`scripts/vo_consistency.py`）：用 v3.1 map `map.json` 的 trajectory frames 7..119（`Rwc/twc`: camera→world）与 780 `map_points`；
按 `replay.json` 的 K/D（radtan）投影到像素 → 对模型深度双线性采样 → 与 `z_vo=Zc` 做鲁棒 RANSAC（25% 相对误差 inlier）+ LS refit：
`affine_depth: z_vo=s·z_rel+t`、`pure_scale: z_vo=s·z_rel`、`inverse_depth: disp=a/z_vo+b → z_vo=a/(disp−b)`；要求正尺度、Pearson≥0.5、误差≤0.25 才选 best；
good = inliers≥8 & median|rel err|≤0.30 & Pearson≥0.5。**未用任何 GT/米制真值/外部标定**。

| 模型 / 帧 | 对齐 good 帧 | 选中形式 | 25%阈值 inlier ratio (中位) | inlier 上 median\|rel err\| | median Pearson |
|---|---|---:|---:|---:|---:|
| **MiDaS，113 帧（7..119）** | **113/113** | pure 64 / affine 36 / inverse 13 | **0.52**（pure）；0.51（affine）；0.50（inverse） | **0.108**（pure）；0.108（affine）；**0.105**（inverse） | 0.946 / 0.926 / **0.966** |
| **DA V2，28 关键帧** | **28/28** | pure 13 / affine 6 / inverse 9 | **0.56**（inverse）；0.54（pure）；0.50（affine） | **0.096**（inverse）；0.114（pure）；0.126（affine） | **0.970** / 0.957 / 0.873 |
| 同一 28 关键帧 best-any | MiDaS vs DA | — | 0.512 vs **0.575** | 0.114 vs **0.106** | 0.940 vs **0.955** |

- **每帧对齐可行且稳定**：113/113（MiDaS）、28/28（DA）都满足 good；median Pearson 0.93–0.97；每帧 ~380–550 inliers（可见 map 点 ~720–780）。
- **跨帧 raw 尺度不一致**：MiDaS 等效尺度 s_eff p10/median/p90 = **2196 / 4837 / 6300**（2.87×, CV 0.325）；DA = **11.03 / 19.94 / 33.74**（3.06×, CV 0.398）。
  → 不能直接用一个全局尺度喂 TSDF；必须 per-frame 对齐。相对深度**排序**仍一致（per-frame Pearson 高；global pure-scale Pearson 0.934/0.949）。
- **过拟合/采样偏差**：对齐与评估用同一批 map 点（in-sample，无 hold-out）；inlier 是“与 VO 一致”的子集。把 aligned 深度回采**全部**可见 map 点
  （含遮挡/未被该帧观测的 out-of-inlier 点），8 帧抽查 median|rel err| = 0.145–0.352、25% 内比例 0.41–0.83（详见 benchmark `aligned_vs_vo_all_visible_sample`）→ 比 inlier 指标差，符合预期。
- **cpp-core（task-26）独立复核**（其消息 / `dense_recon` REPORT §2.3）：用我的 `aligned_vo` 做 18% 阈值回采：mean inlier **44.9%**、median err **8.82%**；
  TSDF 41,533V/70,188T/41,533 pts；最终资产改用他们的 `depth_rel`+逐帧 linear RANSAC：42,025V/70,735T/42,025 pts、nonmanifold 40、boundary 11,563、57 关键帧、3.0–3.9s、RSS~107MiB；
  其 depth_rel 对齐 mean inlier **47.9%**、median err **8.29%**。两版数量级/视觉接近；无 GT 不宣称哪版更准；我的 aligned 作为可选输入保留。
- **非米制**：VO 是纯单目相对尺度（`scale.unit=relative_unit`, `is_metric=false`）；模型深度是相对逆深度；对齐后仍是 **VO relative_unit**，不能当米/真实尺度。

![depth_vs_vo](results/samples/depth_vs_vo_scatter.png)
![scale](results/samples/scale_per_frame.png)

## 4. 样本图与可视化

- `results/samples/euroc_midas_contact.jpg` — EuRoC frame 0/30/60/90/119：灰度原图 + MiDaS 深度（清晰可见近处木板/网/远墙分层；MiDaS 256 较平滑/粗）。
- `results/samples/euroc_midas_vs_dav2.jpg` — 同 4 个关键帧：源图 / MiDaS / DA V2；**DA V2 明显更锐利**（托盘边界、货架/栏杆、管道），MiDaS 平滑但趋势对。
- `results/samples/depth_vs_vo_scatter.png` — 4 帧 VO 点 z_vo vs z_rel + fit（inlier 蓝/outlier 灰）。
- `results/samples/scale_per_frame.png` — MiDaS/DA 每帧等效尺度 s_eff（对数轴）。
- `results/samples/midas_vs_dav2_keyframes.png` — 同 28 关键帧误差/Pearson 对比。
- `results/samples/aligned_vs_raw_frame060.png` — raw vs VO-aligned 深度图对比。
- `results/samples/isaac_midas_contact.jpg` — Isaac RGB + MiDaS 深度。

![contact](results/samples/euroc_midas_vs_dav2.jpg)
![aligned](results/samples/aligned_vs_raw_frame060.png)

## 5. Android-ready 建议与集成

**推荐（当前可落地）**：`models/midas_v21_small.onnx`（64MB，MIT）走 **OpenCV 4.10 DNN**：
1. 输入：`imread`/相机 YUV→BGR；`cvtColor BGR2RGB` → `resize` 256×256 `INTER_CUBIC` → `/255` → 每通道减 [0.485,0.456,0.406] 除 [0.229,0.224,0.225] → NCHW float32 blob（`cv::dnn::blobFromImage` 手动 mean/std）。
2. `net.forward()` → `[1,256,256]` float（越大越近的相对逆深度）；如需要 `z_rel=1/max(disp,1e-3)`。
3. 上采样 disp 到输入分辨率（480×752）`INTER_LINEAR`；**必须 per-frame 尺度对齐**后送入 TSDF（见 `scale_params.json` 形式/公式；或使用我们的 `aligned_vo` 仅适用于 EuRoC120 这批帧）。
4. 参考 C++：`src/depth_cli.cpp`（预处理/后处理/耗时/输出都在；可裁剪成 JNI 函数）；构建 `bash scripts/build_host.sh`（g++ + `/opt/opencv-4.10.0`）。
5. 手机端：让深度**每 N 帧/关键帧**跑一次（例如每 4–6 帧），TSDF 只更新关键帧；**在真机实测**再定帧率/阈值；63.7MB 模型与 275MB host RSS 需评估手机内存/APK 体积（可做可选下载或后续 NCNN/TFLite 量化——未做，不宣称）。
6. 备选质量模式：`depth_anything_v2_small_static518.onnx`（99MB）**必须静态版**才被 OpenCV 4.10 接受；host 1.07–1.59s/帧；不建议手机实时；
   `depth_anything_v2_small.onnx`（动态）只给 ORT/导出参考；`quantized` 需 ORT、未测。
7. 不要：把 raw `depth_rel` 不做对齐直接 TSDF；把相对深度当米制；把 YOLO 当深度；把 quantized/FastDepth 当已测。

## 6. 文件索引

```
dense_depth/
├── README.md / REPORT.md / benchmark.json（= results/benchmark.json）
├── models/  midas_v21_small.onnx (PRIMARY, MIT, 63.7MB); depth_anything_v2_small_static518.onnx (OPTIONAL, 99MB);
│             depth_anything_v2_small.onnx (original dynamic); depth_anything_v2_small_quantized.onnx (ORT only, unverified);
│             MODEL_MANIFEST.json、LICENSE-MiDaS-MIT.txt、LICENSE-DepthAnythingV2-Apache2.txt、preprocessor_config.json、config.json
├── src/depth_cli.cpp         OpenCV 4.10 DNN 推理（MiDaS / DA V2 static；输出 npy/PNG/meta；--threads/--bench-iters/--no-write）
├── scripts/                  build_host.sh、vo_consistency.py、make_plots.py、assemble_benchmark.py
├── out/
│   ├── euroc120/midas_v21_small_256/   raw/ depth_rel/ (120) depth_png/ (120+120) meta.json scale_params.json aligned_vo/ (113) README_FORMAT.txt
│   ├── euroc_key4/dav2_small_static518/ raw/ depth_rel/ (30) depth_png/ (30+30) meta.json scale_params.json aligned_vo/ (28) README_FORMAT.txt
│   └── isaac_key/midas_v21_small_256/  raw/ depth_rel/ depth_png/ (9) meta.json
├── results/
│   ├── vo_consistency/midas_v21_small_256/vo_consistency.json（113 帧逐帧+汇总）
│   ├── vo_consistency/dav2_small_static518_key4/vo_consistency.json（28 帧）
│   ├── samples/（7 张图/散点/接触表）
│   ├── bench_midas_t{1,2}.log、bench_midas_full_t2.log、bench_dav2_t{1,2}.log、midas_euroc120_run.log、dav2_euroc_key4_run.log、isaac_midas_run.log、benchmark.json
└── build/ depth_cli、depth_cli.cpp 等
```

## 7. 复现

```bash
# WSL Ubuntu 20.04, OpenCV 4.10 at /opt/opencv-4.10.0, g++ 9.4
cd /mnt/d/视觉仓储/xunjing/slam-research/dense_depth
bash scripts/build_host.sh
python scripts/prepare_keyframes.py   # 重建 .cache/euroc_key4（30 帧）与 .cache/isaac_key（9 帧）；交付时 .cache 已清
./build/depth_cli --model models/midas_v21_small.onnx --kind midas \
  --images-dir /mnt/d/视觉仓储/xunjing/android/app/src/main/assets/mono/replay_euroc_mh01 \
  --out-dir out/euroc120/midas_v21_small_256 --threads 1 --bench-iters 20
python3 scripts/vo_consistency.py --depth-dir out/euroc120/midas_v21_small_256 --tag midas_v21_small_256 --write-aligned
# DA V2 (static518) 30 keyframes:
./build/depth_cli --model models/depth_anything_v2_small_static518.onnx --kind dav2 \
  --images-dir .cache/euroc_key4 --out-dir out/euroc_key4/dav2_small_static518 --threads 2 --bench-iters 2
python scripts/assemble_benchmark.py
```
（`vo_consistency.py` 需 numpy/cv2/matplotlib；本机用 semantic venv `C:\Users\Admin\AppData\Local\Temp\semantic_venv\Scripts\python.exe`；`make_plots.py` 用带 matplotlib 的 base Python 3.13；
数据集来源：`xunjing/android/app/src/main/assets/mono/replay_euroc_mh01/` 120 张已有灰度帧、`isaac_sim/out/warehouse_smoke_01/cam0`；`.cache/` 临时缓存已清理，重跑 DA/Isaac 时按脚本重建 keyframe 目录即可。）

## 8. 诚实边界（详见 REPORT §8）

无 EuRoC/Isaac 深度 GT → 所有“一致性/误差”都是与 VO 稀疏点的自洽性，不是深度精度；对齐 in-sample 无 hold-out；VO 本身有噪声/相对尺度；
单目相对深度尺度跨帧不稳定（~3×）且动态物体/反光/细栏杆/网会错；MiDaS 256 粗、DA 锐但慢 19–33×；host 延迟不是手机 FPS；**未做 Android 真机/模拟器深度推理**；
quantized DA/FastDepth 未测；YOLO 语义未与深度融合（动态人可能污染 TSDF，需 mask/过滤）。

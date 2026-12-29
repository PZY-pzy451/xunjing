# 稠密重建引擎 dense_recon（task-26 / Android v4.0）

真实 **TSDF 体积融合 + 自写 Marching Cubes** host 重建引擎，输入 **EuRoC MH01 120 帧回放 + v3.1 单目 VO 位姿（frames 7..119）+ task-25 稠密深度**，输出真实稠密网格/彩色点云/多视角渲染，以及 Android GLES 可加载的紧凑 `.xmesh` / PLY + meta。纯 C++17（TSDF + MC + 软件 z-buffer 预览）约 1,250 行 + Python 预处理（对齐/去畸变/校验），无 PCL/Open3D/skimage 依赖；OpenCV 仅用于图像 I/O 与预览 PNG 编码。

> **一句话结果：** 57 关键帧 → **42,025 顶点 / 70,735 三角 / 42,025 稠密彩色点**（真实 EuRoC 机房场景，灰度 RGB），相对 VO 稀疏 780 点：点数 **53.9×**、三角 **90.7×**；TSDF 2,358,400 体素（obs 776,109，32.9%）；host 端到端 **3.0–3.9 s**（多次 runs）、峰值 RSS **~110 MB**；合成球自测 10/10（平均径向误差 0.0011 units）。

> **诚实边界（先读）：**
> - 单目相对尺度（VO relative_unit），**不是米制、无重力、无 GT 深度**；EuRoC cam0 为灰度，顶点 RGB 是灰度（R=G=B）；不是彩色照片纹理。
> - 深度来自 task-25 `dense_depth/out/euroc120/midas_v21_small_256/depth_rel`（MiDaS v2.1 small，相对深度，每帧任意尺度）。我们用每帧可见 VO map points 做 RANSAC **线性 scale+shift** 对齐到 VO 深度；113/113 帧可拟合，平均 inlier **47.9%**，中位相对误差 **8.3%**。但逐帧参数跨帧不稳定（a 5.4–9577，b −13.0–18.1，31/113 帧 a<1000），说明 MiDaS 相对深度与 VO 稀疏几何**跨帧尺度不一致、部分帧病态**；我们没有伪造稳定的尺度。
> - 因此真实 mesh **有明显断裂/孔洞/浮片**（boundary edges 11,563；nonmanifold 40），不是水密/测绘级模型；这是单目相对深度 + 稀疏 VO 尺度对齐的原型结果。合成球自测证明 TSDF+MC 数值正确，不代表真实深度质量。
> - Android 端 glES 加载/渲染由 `android-build`（task-27）负责；我们**未在 App/AVD 实跑**本资产，也未测 Android 性能。host 时间不能当 Android 数字。

## 1. 交付资产（`out/`，已通知 android-build）

| 文件 | 大小 / 说明 |
|---|---|
| `out/dense.xmesh` | **1,647,360 B** — XMSH v1 紧凑二进制（首选 GLES）：V=42,025, T=70,735；float32 positions、int8 法向、RGBA8 颜色、uint32 索引；布局见 `out/XMESH_FORMAT.md`；sha256 `aa3099cb…5363e5` |
| `out/dense_mesh.ply` | 2,054,614 B — binary_little_endian；`float x y z nx ny nz + uchar r g b`；face `list uchar int`；sha256 `33c6a3b9…499d36` |
| `out/dense_points.ply` | 630,647 B — binary LE；`float x y z + uchar r g b`，42,025 点；sha256 `a4ea1b19…3c157` |
| `out/dense_mesh.obj` | 5,712,068 B — `v/vn/f`（无顶点色；备用） |
| `out/dense_meta.json` | 11,511 B — counts/bounds/方法/校验/对齐/限制/文件哈希（机器可读权威） |
| `out/depth_alignment.json` | 每帧 a,b、RANSAC inliers、相对误差、ROI 采样；无 GT |
| `out/XMESH_FORMAT.md` / `out/SHA256SUMS.txt` | 格式规范 / 全部文件 SHA256 |
| `out/preview/` | `contact_sheet.png`（4 视角 1920×1440）、`view_0..3.png`、`keyframe_007/063/119.png`、`depth_007/063/119.png` |

**Bounds（VO units）**：min `[-14.966, -17.954, 6.764]`，max `[29.195, 11.764, 38.148]`；`metric=false, gravity_aligned=false`；`asset_id=euroc_mh01_dense_vo01`。GLES 请按 bounds 自动取景；主体集中在中部，预览使用 85% 核心半径。

**V=42,025 < 65,535**：若 GLES 只用 `GL_UNSIGNED_SHORT`，可在解析时安全把索引转 uint16（xmesh 文件本身是 uint32）。

## 2. 快速开始（WSL）

```bash
cd '/mnt/d/视觉仓储/xunjing/slam-research/dense_recon'
bash scripts/run_all.sh 2>&1 | tee build/run_all.log
# 依赖：g++ 9.4 + OpenCV 4.2 dev (pkg-config opencv4) + python3 numpy/cv2；
# 真实深度：../dense_depth/out/euroc120/midas_v21_small_256/depth_rel（task-25，已落盘）
```

`run_all.sh` 流程（全部实测）：
1. 编译 `src/dense_recon.cpp` → `/tmp/xunjing_dense_recon/dense_recon`（`build/compile.log`）
2. 合成球自测 → `out_selftest/`（10/10 PASS，`build/dense_selftest.log`）
3. `scripts/prepare_inputs.py`：读 v3.1 map + replay K/D + task-25 深度；每帧 RANSAC 对齐；去畸变保存 `work/images/frame_XXX.png`、`work/depth/frame_XXX.bin`；写 `work/scene.txt`、`out/depth_alignment.json`、预览（`build/prepare.log`）
4. `dense_recon --scene work/scene.txt --out out --max-dim 160 --min-weight 3 --trunc-voxels 4 --depth-max 40`：TSDF + MC + PLY/OBJ/xmesh + 4 视角渲染（`build/recon.log`）
5. `scripts/finalize_outputs.py`：核验 PLY/XMSH、写哈希、contact sheet、补全 meta（`build/finalize.log`）
6. `scripts/make_benchmark.py` → `benchmark.json`（`build/benchmark.log`）

## 3. 方法

- **输入**：v3.1 map `map_20261228_102517/map.json`（113 位姿 frames 7..119；780 map_points；相对尺度）；EuRoC 回放 frames `frame_000..119.jpg`（752×480）；K `fx=458.654 fy=457.296 cx=367.215 cy=248.375`，D `[-0.2834, 0.07396, 0.00019, 1.7619e-5]`（去畸变用）；深度 `dense_depth/.../depth_rel/frame_XXX.npy`（float32[480,752]，higher=farther，每帧任意尺度）。
- **深度对齐**（`prepare_inputs.py`）：每帧把 780 VO map points 用原 K,D 投影；在可见像素采样 raw depth；拟合 `z_vo = a·z_rel + b`（linear；另比较 inverse/scale，自动投票 linear 95 vs scale 18 帧；inverse 不适合此 relative-depth 方向）。RANSAC 600 次 + inlier 最小二乘（18% 相对阈值，a>0 约束）→ 113/113 帧有效。**没有用 GT**；只用 VO 位姿/地图点。
- **去畸变**：`cv2.initUndistortRectifyMap(K,D,None,K,752×480)` 对图像 linear 重采样、对深度 nearest（0 无效）；C++ 用去畸变后的 pinhole K 做投影。ROI 由 57 关键帧对齐深度反投影世界点取 1–99 百分位 + 4% margin（x[-14.97,29.20], y[-17.95,12.33], z[1.21,38.36]）。
- **TSDF 融合**（`src/dense_recon.cpp`）：世界系规则网格，`max-dim=160` → voxel=0.27774 units（ROI 最大边/159），grid **160×110×134 = 2,358,400 voxels**；截断 `4 voxels = 1.11096 units`；SDF=`depth−z_voxel`（正=表面之前自由空间，负=表面之后）；每帧对相机视锥内体素投影、最近邻采样深度、`sdf<−trunc` 跳过、`tsdf=clamp(sdf/trunc,−1,1)`、权重运行平均（w≤64）、RGB 颜色运行平均（首帧直接赋值）；深度 ≤0/NaN/>depth_max(40) 无效；`min_weight=3` 才参与 MC。实测 observed 776,109 / 2,358,400（32.9%），sign-change cells 34,608。
- **Marching Cubes**（自写，非查表）：每 cube 边交点（12 边线性插值）+ 6 个面的等高线段（2/4 交点按中心值 decider 配对）→ cube 内连成闭环 → 三角化（quad 取较短对角线）；用 TSDF 三线性梯度定向三角形（法向朝 +grad=朝外）；法向=面积加权顶点平均（平滑）；顶点颜色=TSDF 颜色三线性插值。**table-free MC** 无外部库；无/少观测角点不提取。属性：顶点 42,025，三角 70,735，sign-change cells 34,608，boundary edges 11,563（单侧/稀疏观测 + ROI 裁切造成的孔洞/开边），nonmanifold edges 40。
- **导出/渲染**：PLY（binary LE；mesh 含 normals/rgb/faces；points xyz/rgb）、OBJ（v/vn/f）、XMSH v1、meta；C++ 软件 z-buffer 三角形光栅化（960×720，双面 Headlight Lambert）渲染 4 视角；`finalize_outputs.py` 生成 contact sheet 并核验 PLY/XMSH header/尺寸/索引/法向/哈希。
- **合成自测**：解析球（中心 (0.10,−0.05,4.00)，R=1.0），3 个针孔相机（320×240，f=280），解析 z-depth → TSDF + MC；10/10 PASS：3,252 顶点/5,934 三角；平均径向误差 **0.00110**（半径的 0.11%），RMS 0.00148，max 0.00737；法向径向平均 dot **0.9988**；non-manifold 0；boundary 622 为单侧相机只观测球前表面的预期开边；PLY/XMSH roundtrip 通过。

## 4. 实测（详见 `REPORT.md`、`benchmark.json`、`build/*.log`）

| 指标 | 值 |
|---|---|
| 真实场景 / 数据 | EuRoC MH01 replay，frames 7..119，57 关键帧（step 2），752×480 灰度，VO relative_unit |
| 深度 | task-25 MiDaS v2.1 small 256（OpenCV 4.10 DNN，host 80.1 ms/帧，120 帧 100% 像素有效）；本模块使用 `depth_rel` |
| 对齐 | per-frame linear scale+shift RANSAC：113/113 帧有效；mean inlier 47.9%（中位 42.9%）；median of median rel err 8.29%；max 10.60%；a 5.4–9577，b −13.0–18.1（**跨帧不稳定，如实报告**） |
| TSDF | voxel 0.27774 units，trunc 1.11096 units，grid 160×110×134=2,358,400，observed 776,109（32.9%），sign-change cells 34,608，total SDF update tests 12.1M |
| 表面 | **42,025 顶点 / 70,735 三角 / 42,025 点**；bounds [-14.966,-17.954,6.764]..[29.195,11.764,38.148]；boundary edges 11,563；nonmanifold 40 |
| vs 稀疏 | 780 VO 点 → 42,025 点（53.9×），70,735 三角（90.7×） |
| 耗时（host WSL2 2 vCPU） | 总 3.0–3.9 s（多次 runs；当前 `benchmark.json` 3.87 s）：TSDF fusion 2.80–3.19 s（~48–55 ms/帧 ×57），MC 25.6–27.3 ms，export 72–470 ms（host 负载波动），preview 177–182 ms；`/usr/bin/time`（no-preview run）峰值 RSS 109,932 KB ≈107.4 MiB；体素数组估算 45.0 MB |
| task-25 `aligned_vo` 对照 | task-25 后补的逐帧混合形式对齐深度（pure_scale 64 帧 / affine_depth 36 / inverse 13）也可直接用：本测试对齐校验 mean inlier 44.9%、median err 8.82%；同配置 TSDF → 41,533 V/70,188 T，boundary 10,900，nonmanifold 114，3.16 s；视觉同样碎片化。最终资产采用本模块对 `depth_rel` 的线性 RANSAC 对齐（40 nonmanifold；可复现默认）；`--depth-dir .../aligned_vo --depth-kind aligned` 可切换（见 REPORT §2.3） |
| 深度有效像素 | C++ 统计 97.15% ≤40 units（prepare 在 57 关键帧去畸变前统计 95.82%；task-25 raw 深度 100% 像素有效） |
| 校验 | PLY mesh/points + XMSH header/offset/bounds/索引/法向全 PASS；SHA256SUMS；`benchmark.json` |
| Android | xmesh/PLY/meta + 格式文档已交付并消息 android-build；**未在 App/AVD 实测**，无 Android 性能数字 |

## 5. 目录

```
dense_recon/
  src/dense_recon.cpp          C++17：TSDF + table-free MC + PLY/OBJ/XMSH + 软件渲染 + selftest
  scripts/prepare_inputs.py    对齐/去畸变/关键帧/ROI/manifest/预览
  scripts/finalize_outputs.py  格式核验/哈希/contact sheet/meta 增补
  scripts/make_benchmark.py    benchmark.json
  scripts/run_all.sh           一键复现
  out/                         真实资产（见 §1）
  out_selftest/                合成球 selftest 产物（非交付资产）
  work/                        undistorted keyframes、aligned depth raw、scene.txt、alignment_report
  build/                       compile/selftest/prepare/recon/finalize/benchmark 日志
  benchmark.json               host 实测汇总
  README.md / REPORT.md       文档
```

## 6. 复现与已知限制

- 复现：`bash scripts/run_all.sh`；需要 task-25 的 `depth_rel` 已存在（或 `DEPTH_DIR=...` 指定 aligned/raw 目录；`--align-model auto|linear|scale|inverse` 可选择映射形式，默认 auto）。默认优先 `depth_rel`+RANSAC 以复现最终资产；若只有 `aligned_vo` 会自动使用它，也可 `--depth-dir .../aligned_vo --depth-kind aligned` 显式切换（对照结果见 REPORT §2.3）。`work/` 可整个重建。
- 数据许可：EuRoC MH01 按其原许可（研究用途）；MiDaS v2.1 small 模型为 MIT（见 task-25 `dense_depth`）；本模块代码为内部研究原型（未单独附 LICENSE）。未重新分发图像/模型权重，仅使用本地已有数据。
- 主要限制：单目深度没有真实尺度/跨帧一致性 → 逐帧 a,b 不稳定；真实 mesh 断裂/孔洞/浮片，非水密；灰度颜色；ROI 大、voxel 粗（0.278 units ≈ 相对尺度，非米）；无 GT 精度评估（没有真实深度/3D 真值）；没有回环/位姿优化；没有去动态物体（EuRoC 场景有人/移动物体）；软件预览不是 GLES；Android 性能/加载未测；xmesh 为 research format v1（无版本兼容承诺之外的字段）。
- 后续改进：更好单目深度（Depth Anything V2）或多视图一致性/时序尺度平滑、TSDF 权重/截断自适应、按主区域裁剪 ROI、网格去浮片/简化/补洞、彩色 RGB 场景（Isaac P0）与 Android GLES 实测。

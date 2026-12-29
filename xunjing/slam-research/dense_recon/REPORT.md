# 稠密重建引擎（dense_recon）实测报告 — task-26（Android v4.0）

**日期：** 2026-12-28　**范围：** host C++17 TSDF + Marching Cubes 稠密重建引擎、真实 EuRoC MH01 120 帧回放稠密重建资产、Android 可加载格式与交接。**不包含** Android GLES 实现/真机性能（task-27, android-build）、完整 SLAM/VIO 或米制精度。

**结论摘要**

- **真实稠密资产已交付**：真实 EuRoC MH01 回放（57 关键帧，frames 7..119 step 2）→ **42,025 顶点 / 70,735 三角 / 42,025 稠密彩色点**；相对 780 个 VO 稀疏点，点数 53.9×、三角 90.7×。资产在 `out/`，已通知 android-build（含 `.xmesh`、PLY、OBJ、meta、格式文档、SHA256）。
- **引擎**：TSDF 体积融合（2,358,400 voxels；observed 776,109；截断 4 voxels=1.11096 VO units；权重上限 64）+ 自写 table-free Marching Cubes（边交点 + 面等高线闭环 + 梯度定向平滑法向）+ PLY/OBJ/XMSH 导出 + C++ 软件 z-buffer 多视角渲染；无 PCL/Open3D/skimage。
- **实测**：host WSL2 端到端 **3.0–3.9 s**（多次 runs），峰值 RSS **107.4 MiB**；TSDF fusion 2.80–3.19 s（~48–55 ms/帧 ×57），MC 25.6–27.3 ms；合成球自测 **10/10 PASS**（平均径向误差 0.00110，RMS 0.00148，法向 dot 0.9988）。
- **深度的诚实结论**：使用 task-25 MiDaS v2.1 small 相对深度，逐帧 RANSAC 线性 scale+shift 对齐到 VO map points：**113/113 帧有效**，平均 inlier **47.9%**、中位相对误差 **8.29%**；但逐帧 a（5.4–9577）与 b（−13.0–18.1）**跨帧极不稳定**（31/113 帧 a<1000）→ MiDaS 相对深度与 VO 稀疏几何跨帧尺度不一致、部分帧病态。真实 mesh 因此**有断裂/孔洞/浮片**（boundary edges 11,563；nonmanifold 40），不是水密/测绘级模型；**无 GT 深度/米制/重力**；未伪造稳定尺度。
- **Android**：xmesh/PLY/meta/预览/格式规范已落盘并消息 android-build；**我们未在 App/AVD 实跑**；host 时间不是 Android 性能。

---

## 1. 输入与数据 provenance

| 项 | 值 |
|---|---|
| VO 地图 | `android/artifacts/v3.1.0-hybrid-detector/device-run/mono_maps/map_20261228_102517/map.json`（`xunjing.mono_map.v1`，source `offline_replay_euroc_mh01`，relative_unit/非米制，无 IMU） |
| 位姿 | 113 个 `trajectory`（frames 7..119），`Rwc` 3×3 + `twc`；`p_world=Rwc·p_cam+twc`，VO relative_unit |
| 稀疏点 | 780 `map_points.xyz`（6 semantic_points、1 object 未并入；与 task-22 一致） |
| 图像 | `android/app/src/main/assets/mono/replay_euroc_mh01/frame_000..119.jpg`，752×480 **灰度**；`replay.json` K/D |
| 内参 | `fx=458.654, fy=457.296, cx=367.215, cy=248.375`；D `[-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05]` |
| 稠密深度 | `slam-research/dense_depth/out/euroc120/midas_v21_small_256/depth_rel/frame_000..119.npy` — task-25 产物；MiDaS v2.1 small 256（OpenCV 4.10 DNN C++，1 thread host），float32 [480,752]，`z_rel=1/max(up(raw_disp),1e-3)`，**higher = farther，per-frame 任意尺度**；raw 深度 100% 像素有效（模型输出，无洞/NaN）；host infer 均值约 80.1 ms/帧（task-25 数据，非本模块复测） |
| 构建/运行 | WSL2 Linux 6.18 x86_64，2 vCPU；g++ 9.4.0 `-std=c++17 -O2`；OpenCV 4.2 C++（pkg-config；只用于 imread/imwrite/remap/cvtColor 与 PNG 编码）；Python 3.8 + numpy 1.17.4 + cv2 4.2.0（对齐/预处理/校验） |

本模块**只读** task-25 `dense_depth/` 和 android assets/artifacts；只写 `dense_recon/`。未修改 EuRoC 原始数据，未使用 GT/外部真实深度。

---

## 2. 深度尺度对齐（A）

### 2.1 方法（`scripts/prepare_inputs.py`）

1. 对每个有 pose 的帧 f∈7..119：用原 K,D 把 780 个 VO map points 投影（OpenCV `projectPoints`，含径向/切向畸变）；保留 z∈(0.05,∞) 且落在图像内的点（实际约 705–780 个/帧；**所有 113 帧可见点数均 >700**，因为 map points 分布广/投影密集）。
2. 在投影像素（最近邻）采样 `depth_rel` 值；过滤 NaN/≤0。
3. 稳健拟合 raw→VO 深度：`z_vo = a·z_rel + b`（linear，2 参数；a>0），对比 `z_vo=a·z_rel`（scale，1 参数）与 inverse（`1/z_vo=a·z_rel+b`，不适配 higher=farther 的 depth_rel，自动投票为 0 帧胜出）。RANSAC 600 次迭代（18% 相对误差阈值；2 点假设；a>0 约束），inlier 最小二乘重拟合；若重拟合 a≤0 则拒绝该假设/模型。每帧记录 a,b,n_inliers,inlier_ratio,median/mean rel error。
4. 全局模型投票：linear 95 帧、scale 18 帧（inverse 0）；全局选 **linear**，再对全部 113 帧用 linear 重拟合，保证同一映射形式。未拟合成功的帧本可借邻近帧参数（本数据 0 帧需要）。
5. 对齐后深度 `z_vo` 截断到 (0.05, 40]（≤0/NaN/>40 → 无效/0）；去畸变（图像 linear、深度 nearest）保存为 `work/images/frame_XXX.png`（752×480）和 `work/depth/frame_XXX.bin`（float32 小端、[H,W]、VO units）。ROI：57 关键帧去畸变深度每 4 像素反投影世界，1–99 百分位 + 4% margin；实际 ROI min `[-14.966,-17.954,1.209]`、max `[29.195,12.329,38.355]`（world sample 1,249,246 点；p01/p50/p99 见 `depth_alignment.json`）。

### 2.2 结果（`out/depth_alignment.json`、`benchmark.json`）

| 指标 | 实测 |
|---|---:|
| pose 帧有深度 | 113 / 113（frames 7..119） |
| 拟合有效 | 113 / 113 |
| 每帧可见 map points | ~705–780（中位 ≈770） |
| mean inlier ratio | **0.4793** |
| median inlier ratio | 0.4293 |
| mean n_inliers | 中位 325（范围 258–553） |
| 中位相对误差（逐帧 median 的中位） | **0.0829**（8.29%） |
| 逐帧 median rel err 范围 | 0.059–0.106（107/113 帧 <10%） |
| 逐帧 mean rel err 平均 | 0.0816 |
| a = slope 范围 | **5.36 – 9577**（中位 5342；31/113 帧 a<1000；10 帧 a>8000） |
| b = shift 范围 | **−13.04 – +18.14**（中位 −0.75；33 帧 b>5、11 帧 b<−5） |
| 去畸变前对齐深度有效率（57 关键帧） | 95.82% |
| C++ 融合时深度像素有效率（≤40 units） | **97.15%**（57 帧合计） |

**解读（必须诚实）：** 逐帧 inlier ≈ 48% 说明 MiDaS `depth_rel` 与 VO 稀疏几何只有中等一致性；a,b 在相邻帧间剧烈跳变（如 f7 a≈333,b≈18 vs f22 a≈8247,b≈−4.4）不是“稳定的尺度恢复”，而是**窄 z_vo 分布 + 弱相关下的病态/多解 RANSAC**。scale-only 拟合得到更平滑的 s（约 2200–5200），但 inlier 43.5%、中位误差 8.43%，且试跑 mesh 仍碎片化（未作为最终版本）；说明问题在单目深度本身与 VO 几何不一致，而非仅拟合参数化。我们保留 linear（更高 inlier、含 task 要求的 scale+shift），并在 meta/报告明确标注跨帧不一致与伪影。**没有使用 GT 调参/对齐**；也未强行平滑 a,b 以“好看”。

**直接后果：** TSDF 在跨帧融合时会因深度尺度不一致而出现重影/断裂/浮片；此外单目深度本身在管道高光、栏杆细结构、人物/动态物、远处背景处不可靠；ROI 大、voxel 粗（0.278 units）也限制细节。因此质量指标应看：数量级、结构大致可辨（机房管道/货架/墙面/地面/人物轮廓）与可加载性，而不是米制精度（无 GT）。

### 2.3 task-25 `aligned_vo` 对照（后补，已实测）

task-25 在我们完成首版资产后补落了 `aligned_vo/`（113 帧，float32 [480,752]，VO units，clip [~0.9,100]，每帧按最佳形式：pure_scale 64 帧 / affine_depth 36 帧 / inverse_depth 13 帧；`scale_params.json` 记每帧 s/t/inliers/Pearson/`s_eff`；其报告 25% 阈值下 inlier 中位 ~0.50–0.52、median |rel err| ~0.105–0.108、Pearson 中位 0.93–0.97）。我们用 `prepare_inputs.py --depth-dir .../aligned_vo --depth-kind aligned` 跑了对照（同一 ROI 算法、max-dim=160、min-weight=3、trunc=4）：对齐校验（18% 阈值）mean inlier **0.4492**、median err **0.0882**；TSDF → **41,533 V / 70,188 T / 41,533 点**，boundary 10,900、nonmanifold 114、总 3.16 s、ROI zmin 0.179/p50 14.31；4 视角同样可辨管道/货架/墙面但碎片化。两版数量级/视觉接近（本模块线性 RANSAC 版 42,025 V/70,735 T、nonmanifold 40、boundary 11,563）。**最终交付仍采用 `depth_rel`+本模块逐帧线性 RANSAC 版本**（保持与 §2.1–2.2 报告的 a,b/inlier 一致；默认 `prepare_inputs.py` 优先 `depth_rel` 可复现；`--depth-dir .../aligned_vo --depth-kind aligned` 可切换，aligned_vo 也是合法可选输入）。两版均无 GT，不能据此宣称哪个更准确；aligned_vo 的 s_eff p10/median/p90=2196/4837/6300（p90/p10≈2.9×）同样证明跨帧尺度不一致。

---

## 3. TSDF 体积融合（B）

- 世界系规则网格；ROI 来自 §2；`max-dim=160` → voxel = max_extent/(159) = **0.27773948 units**（trunc = 4×voxel = **1.1109579 units**）；grid **160×110×134 = 2,358,400 voxels**。
- 内存数组：tsdf float32 + weight float32 + cr/cg/cb float32 = 20 B/voxel → **45.0 MB**。
- 对 57 关键帧：每帧遍历全部体素（2.36M）→ 相机系 `p_cam=Rwcᵀ(p_w−twc)`；`z_cam∈[0.05,40]`；`u=round(fx·x/z+cx)` 等；最近邻取对齐深度 d；无效（≤0/NaN/>40）跳过；`sdf=d−z`；`sdf<−trunc` 跳过（表面之后）；`v=clamp(sdf/trunc,−1,1)`；`w=weight`：0→直接赋值；`0<w<64`→运行平均（w+1）、颜色运行平均，w+1；w≥64 不再更新。颜色来自去畸变后图像像素（RGB；EuRoC 灰度）。
- TSDF 约定：**正=表面前（自由）/负=表面后**；零=表面；梯度朝外；`min_weight=3` 才参与 MC（抑制只被 1–2 帧看到的孤立噪声）。
- 实测：observed **776,109 / 2,358,400（32.908%）**；sign-change cells **34,608**；tsdf min/max ≈ −1/+1；总 SDF 更新测试 12,112,877 次；峰值 RSS 109,932 KB（≈107.4 MiB，含图像/深度缓冲/mesh/预览；未单独拆）。
- 融合耗时：2.80–2.85 s（57 帧，~48–52 ms/帧，单线程）；host 负载波动已见（同配置不同 runs 2.80→2.85 s；export 72→470 ms）。构建体素 11.6–16.6 ms。
- 说明：无 RGB 纹理/UV；颜色是顶点色（灰度）；无体素哈希稀疏化（稠密数组，dense 160×110×134 在 107 MB RSS 内可行）；权重/截断超参数未做系统 sweep；尝试过 min_weight=2/3/4、trunc=4/6（同一线性对齐，无重对齐）：mw=2,trunc=4→55,776 V/96,873 T（nonmanifold 86, boundary 12,869）；mw=3,trunc=4→**42,025 V/70,735 T**（40, 11,563）最终选（较少噪声、70k 面在 Android-build 要求 50–100k 内）；mw=2,trunc=6→72,876 V/133,815 T（nonmanifold 186）。这些对照未作为最终资产。

---

## 4. Marching Cubes 与表面（C）

**实现（自写，table-free）：** 对每个 8 角点均 `weight≥min_weight` 的 cube：12 条边按 TSDF 符号变化线性插值生成共享顶点（edge key 全局去重）；6 个面上由四角符号统计 2 或 4 个交点：2 交点直接连；4 交点（棋盘）用四角均值 sign 作为 asymptotic decider 配对（只依赖该面 4 值 → 相邻 cube 共享面一致）；cube 内把线段按共享边顶点串成闭环，三角化（quad 选较短对角线；>4 边 fan）；三角形用 TSDF 三线性梯度定向（法向与 +grad 同向=朝外）；顶点法向=面积加权平均（平滑）；顶点位置/颜色由边线性插值（颜色使用 TSDF 颜色运行平均的三线性插值）。**未使用 skimage/open3d/PCL 的 marching cubes**；只有 OpenCV 图像 I/O/渲染编码。

**实测（真实 EuRoC，最终配置）：**

| 指标 | 值 |
|---|---:|
| 顶点 / 三角 / 稠密点 | **42,025 / 70,735 / 42,025** |
| sign-change cells | 34,608 |
| bounds (VO units) | `[-14.966,-17.954,6.764] .. [29.195,11.764,38.148]` |
| boundary edges（开边） | 11,563 |
| non-manifold edges | 40 |
| 颜色 | RGB uint8，R=G=B 灰度（EuRoC cam0）；RGB 管道可处理彩色图 |
| 法向 | 平滑单位法向；XMSH int8 量化（误差 ≤0.008/轴） |
| 相对稀疏 780 点 | 点数 **53.9×**；三角 **90.7×** |
| 导出大小 | xmesh 1,647,360 B；mesh PLY 2,054,614 B；points PLY 630,647 B；OBJ 5,712,068 B；meta 11,511 B |

**质量观察（多视角 `out/preview/contact_sheet.png`）：** 可辨认机房上方多根管道、金属反光、货架/平台、地面/墙面、左侧人物等真实结构；主体集中在 ROI 中部（预览 85% 核心取景）。**显著伪影**：大量碎片/孔洞/开边（11,563 边界边）、少量非流形（40）、部分管道/边缘被拉花或重影、远处噪声片；场景边界被 ROI 截断；人物/动态物体可能形成鬼影。**没有 GT 深度/网格**，因此未报告米制误差或完整度百分比（避免编造）；质量评估为定性视觉 + 拓扑计数。

**合成自测（仅算法验证，不是 Android 资产）：** 解析球 R=1.0，3 个相机（±x/y 小位移，320×240，f=280），解析 z-depth（仅前表面可见）→ TSDF（ROI 自动，voxel **0.04084507**，grid 72×62×64，trunc 0.16338）→MC。结果：3,252 顶点 / 5,934 三角；**平均径向误差 0.00109656（半径的 0.11%）**，RMS 0.001485，max 0.007374；法向径向平均 dot **0.998825**；non-manifold 0；boundary 622（单侧观测球前盖的**预期**开边，不是 MC 漏洞）；PLY header 与 XMSH header/offset/size/roundtrip 均 PASS；10/10 checks。

**导出/格式校验：** `finalize_outputs.py` 用 numpy 重读验证：mesh PLY header/字节数/属性、points PLY、XMSH magic/version/header_bytes/counts/offsets/flags/总大小/bounds 与 positions 一致/索引范围/颜色 alpha=255/法向量级；全部 `ok=true`。`SHA256SUMS.txt` 覆盖全部资产（含 meta）。

**XMSH v1 布局**（见 `out/XMESH_FORMAT.md`）：64B header（magic "XMSH"、version=1、header_bytes=64、V、T、bounds float3×2、pos/normal/color/index offsets、flags=0xF）+ positions float32×3V + normals int8×3V(+pad) + RGBA8×4V + indices uint32×3T；小端；总大小=index_offset+12T=1,647,360 B。Android-build 首选格式；PLY 为通用备选。V=42,025<65,535，可按需转 uint16 索引（文件内为 uint32）。

---

## 5. Android 交接（task-27）

- **已落盘并消息 android-build（2026-12-28 ~19:37）**：`D:\视觉仓储\xunjing\slam-research\dense_recon\out\`；文件 sha256、格式（xmesh/PLY/OBJ/meta）、数量（42,025 V/70,735 T/42,025 points）、bounds、灰度色、对齐/限制、host 耗时/内存、V<65535 可转 uint16、未在 App 实测的声明。
- 推荐：GLES 直接读 `dense.xmesh`（按 offset；positions float32 VBO、normals int8/ GL_BYTE normalized 或 CPU 解 float、colors RGBA8 normalized、indices uint32；`glDrawElements(GL_TRIANGLES, 212205, GL_UNSIGNED_INT, 0)`；V<65535 可转 uint16 避免扩展）。PLY 备用（binary LE，mesh xyz+normals+rgb + face uchar count int32；points xyz+rgb）。OBJ 无顶点色。
- GLES 取景：bounds 大，主体集中在中部；建议按 bounds 中心/半径自动取景，或按预览使用 85% 核心半径；可选双面光 `0.3+0.7·abs(N·L)`（法向已朝外，但噪声片段可能有背面）。含 `preview/contact_sheet.png`、`view_0..3.png`、`keyframe_007/063/119.png`、`depth_*.png` 可作页内示例/说明（灰度深度伪彩/真实灰度关键帧）。
- **未做**：App/AVD 实测加载/帧率/内存；GLES 着色器实现；Android 端资源拷贝/格式转换脚本；xmesh 解析器未在 Java 实现（由 android-build 负责）。若其需要 uint16 索引版/面数缩减/ROI 裁剪/更小文件，可快速重导出（格式与导出脚本已备）。
- 资产**未**包含任何 JNI/native 库；纯数据文件（PLY/XMSH/PNG/JSON），Android 端无需额外 native 依赖。

---

## 6. 耗时/内存与复现

- **host 实测（单线程，WSL2 2 vCPU）**：多次 runs 总 3.0–3.9 s（含导出+预览）。当前 `benchmark.json`（run_all 最终 run）3.87 s：build 12.8 ms + TSDF 3,189.6 ms（55.05 ms/帧×57）+ MC 27.28 ms + export 457.7 ms + preview 177.1 ms；较早 run 3.49 s（TSDF 2,800 ms/48.16 ms·帧，export 469.5 ms，preview 181.7 ms）；no-preview 复测总 2.97–3.13 s、export 71.6 ms；`/usr/bin/time` 3.0 s，峰值 RSS **109,932 KB ≈107.4 MiB**。export/preview/TSDF 受 host 并发负载影响（export 72–470 ms）；数量级稳定。体素数组 45.0 MB；mesh 42k 顶点/70k 三角、PLY/OBJ/XMSH 与预览缓冲另计。**不是 Android 性能**。
- 复现：`bash scripts/run_all.sh`；日志 `build/compile.log`、`build/dense_selftest.log`、`build/prepare.log`、`build/recon.log`、`build/finalize.log`、`build/benchmark.log`；原始证据 `benchmark.json`、`out/depth_alignment.json`、`out/dense_meta.json`、`out/SHA256SUMS.txt`、`out_selftest/selftest_report.txt`。
- 依赖/环境：g++ 9.4 + OpenCV 4.2 C++ dev；Python 3.8 + numpy 1.17.4 + cv2 4.2.0（无 scipy/skimage/trimesh/onnxruntime，均不需要）；task-25 depth 必须已存在（`--depth-dir`/`DENSE_DEPTH_OUT` 可指路径；也支持 aligned 目录：`aligned*` 被视为已是 VO 单位并做一致性检查）。
- 许可：EuRoC 数据研究许可；MiDaS v2.1 small 模型 MIT（task-25 下载/记录，本模块未复制权重/图像到 out；`work/` 是本地中间产物）；本代码为内部研究原型，未附独立 LICENSE 文件（如需对外发布请补）。

---

## 7. 诚实限制与未完成项

1. **无 GT、非米制**：VO 是单目相对尺度；depth 是 MiDaS 相对深度；对齐只用 VO 稀疏点；所有长度/体素/误差均为 VO relative_unit。不能用于测量/导航安全/测绘；无法给出真实绝对精度。
2. **对齐不稳定**：a,b 跨帧范围巨大（§2.2）；虽然 inlier/误差指标可接受，但参数不可信；这是 mesh 重影/碎片的主要来源之一。未做时序平滑/多帧一致性/全局尺度优化（时间盒内保留如实结果；scale-only 对照亦碎片化）。
3. **MiDaS 质量**：256×256 输入、相对深度；细栏杆/高光/远背景/人物动态不可靠；80 ms/帧是 depth 模型 host 推理（task-25），不包含在我们的 3.5s（我们复用其深度）。
4. **mesh 不水密/有孔洞**：boundary 11,563 / nonmanifold 40；单侧/稀疏观测 + ROI 裁切；未做补洞/去浮片/简化/重网格化；40 非流形边存在（导出的索引仍有效，但严格拓扑算法/物理仿真前应清理）。
5. **ROI/分辨率**：voxel 0.278 units（相对尺度），ROI ~44×30×37 units；更小 ROI 或更大 max_dim 可更细但耗时/内存增加；未做局部高分辨率。
6. **颜色**：EuRoC cam0 灰度 → R=G=B；不是 RGB 照片纹理；无 UV/材质/法线贴图；未做 Isaac P0 彩色序列（时间盒优先真实 EuRoC；RGB 管线代码支持彩色图像但未跑）。
7. **Android**：未实测；xmesh 解析/GLES/内存/帧率/文件大小限制由 android-build 验证；可能需 uint16 索引或面数裁剪；`dense.xmesh` 是自定 research format v1，不是通用工业标准（PLY 作为后备）。
8. **性能**：host 单线程 3.5 s、107 MB；Android 未测；benchmark 绝对 ms 受 host 负载波动（export 72–470 ms）。合成 selftest 仅验证数值，不代表真实质量；未报告 PSNR/Chamfer（无 GT）。
9. **未做高级项**：多分辨率 TSDF、RGB-D 传感器融合、真实 IMU 尺度、MVS 备选（未需要，task-25 已及时落盘）、回环/位姿优化、语义/动态剔除、网格压缩/量化/纹理、Java 端解析器。

---

## 8. 交接证据清单

```
dense_recon/
  out/
    dense.xmesh               1,647,360 B  (首选 GLES 资产; XMSH v1)
    dense_mesh.ply            2,054,614 B  (binary LE; xyz+normals+rgb+faces)
    dense_points.ply            630,647 B  (xyz+rgb; 42,025 pts)
    dense_mesh.obj            5,712,068 B  (v/vn/f; no vertex color)
    dense_meta.json              11,511 B  (机器可读权威)
    depth_alignment.json         40,711 B  (per-frame a,b,inliers,errors; no GT)
    XMESH_FORMAT.md / SHA256SUMS.txt
    preview/contact_sheet.png, view_0..3.png, keyframe_007/063/119.png, depth_007/063/119.png
  out_selftest/                synthetic sphere selftest (10/10), NOT asset
  work/                        images/57 keyframes, depth/57 aligned float32 .bin, scene.txt, alignment_report.json
  build/                       compile/dense_selftest/prepare/recon/finalize/benchmark logs
  benchmark.json
  README.md / REPORT.md
```

关键数字二次核对：`benchmark.json.real_run`、`out/dense_meta.json.counts`、`out/depth_alignment.json.alignment_summary`、`out/SHA256SUMS.txt` 一致；`out/preview/contact_sheet.png` 为最终 mesh 的 4 视角渲染。

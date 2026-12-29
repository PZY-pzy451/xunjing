# dense_semantic — 稠密 mesh 逐顶点语义标注 + 结构启发式 + 动态人物剔除（task-33 / Stage C）

对 v4 真实稠密 mesh（EuRoC MH01，**42,025 顶点 / 70,735 三角**，`dense_recon/out/dense.xmesh`）做**真实 hybrid 检测 → 多视图投影 + 深度一致性投票 → 逐顶点标签**，并用几何启发式补充 floor/wall/ceiling 粗标签；同时把检测到的 **Person** 顶点作为动态区域剔除，输出静态 mesh。**只在 `dense_semantic/` 写入**；未改 `dense_recon` / `semantic_mvp_v3` / `xunjing/android`。

> 机器可读：**[benchmark.json](benchmark.json)** · 详细报告：**[REPORT.md](REPORT.md)** · Android 集成：**[INTEGRATION.md](INTEGRATION.md)** ·
> 可直接复制给 Android：**`android_ready/`**（含 `SHA256SUMS.txt`） · 全部输出：`out/`

> **⚠ 几何/顶点序兼容范围**：本目录所有逐顶点标签（`.xlabels`）、语义/overlay `.xmesh` 只针对 **v4 内置 EuRoC 57KF 网格**（`dense_recon/out/dense.xmesh`，42,025V / 70,735T，SHA `aa3099cb…`）。**不适用于** `dense_ondevice` 的 37KF on-device 结果（26,422V / 45,503T，新几何/新顶点序）或任何用户自采/重建 mesh；那需要重新投影/重映射（未提供）。Android 仅应在内置 v4 demo 上启用这些语义资产。

## 1. 关键结果（真实实测；无 GT，不宣称语义精度）

| 项 | 实测 |
|---|---|
| 检测帧 | **57 关键帧**（EuRoC 7..119 step 2，dense_recon 实际融合的 undistorted 752×480 图像） |
| Hybrid 检测 | **COCO-320 conf .35**：person 53、bench 5、boat 1；**OIV7-320 new_indoor conf .25：0**（灰度仓库域；conf .20/.15 也为 0） |
| 用于 mesh 的检测 | **Person 53 框**（COCO person→OIV7 **Person 381**，固定色 `#EF7150`）；bench×5、boat×1 是覆盖整幅画面 38–72%、触边 3–4 边的整图误检，按**统一几何策略**（面积>30% 或触边≥3）剔除，非按类挑；raw 全部保留在 `hybrid_detections.json` |
| 顶点投影/投票 | 57 帧全投影；每帧 720+ 可见；**深度一致性**（与建 TSDF 同一 aligned depth，`|z−d|/d ≤ 0.25`）+ 2% 框内缩 + **≥2 帧票** + 加权票占比≥0.5 |
| **检测器语义覆盖** | **Person 2,531 顶点 = 6.02%**；平均 18.85 票（最多 45）；≥1 票 2,682、≥2 票 2,531、≥3 票 2,420；无深度过滤 ≥2 票 2,642 → 深度过滤去掉 111 |
| **结构启发式覆盖** | floor 2,365 (**5.63%**)、wall_vertical 11,997 (**28.55%**)、ceiling_overhead 9,746 (**23.19%**) → 合计 **57.37%**；**未标注 15,386 (36.61%)** |
| 总覆盖 | 有标签 26,639 (**63.39%**) = 检测器 6.02% + 结构粗标签 57.37%；**物体级语义仍只有 Person** |
| **动态剔除** | Person **2,531 V (6.02%) / 5,070 T (7.17%)** 移除（4,352 三角全动态 + 718 混合边界）；静态 mesh **39,476 V / 65,665 T**（V 93.98% / T 92.83%）；无 inpaint |
| 拓扑 | 边界边 **11,563 → 11,563**（净不变：纯人物碎片消失与人物区新边界抵消）；nonmanifold 40→32；连通分量 **1,012 → 991**；最大分量 23,519→21,194 V |
| 耗时（host WSL2 2vCPU，单进程） | 检测推理：COCO 57 帧共 1.49s（26.1ms/帧）+ OIV7 57 帧共 1.76s（30.9ms/帧）；清洗 7ms；投影投票 **312ms**；结构 60ms；动态剔除 731ms；写盘 335ms；总计 **1.77s** |
| 与稀疏语义对比 | v3.1：1 个 Person 对象 / **6 个语义点**；本资产：**2,531 个稠密 Person 顶点**（~422×）+ 24,108 结构启发式顶点 + 动态剔除静态 mesh；**但物体类仍只有 Person**（EuRoC 灰度域限制，如实） |

![semantic_views](out/preview/semantic_views.png)
![keyframes](out/preview/keyframes_projection.jpg)

## 2. 数据流（全部真实、可复核）

1. **真实检测**：`semantic_mvp_v3/build/yolo_cli`（OpenCV 4.10 C++，OIV7/COCO 检测器 v2.0.0）在 `dense_recon/work/images/frame_*.png`（57 张 undistorted 752×480）上推理：
   - `COCO-320`：conf .35、iou .45、max_det 50、filter all → `work/detections/coco320.json`
   - `OIV7-320`：conf .25、iou .45、max_det 30、**filter new (new_indoor 29)** → `oiv7320_new.json`
   - 敏感性：`coco320_c025.json`（person 59/54 帧、bench 7、sheep 1、boat 1）、`oiv7320_new_c020.json`、`oiv7320_new_c015.json`（均 0）。
   - 清洗后合并：`work/detections/hybrid_detections.json`（raw + accepted + reject_reason + 几何策略 + provider）。
2. **顶点投影**：mesh 顶点（VO world）→ `p_cam = Rwcᵀ(p_world − twc)`（v3.1 map `map_20261228_102517` 的 57 个 pose）；**图像已去畸变到针孔**（`dense_recon/prepare_inputs.py` 用原 D 去畸变），故投影用 pinhole K（fx 458.654, fy 457.296, cx 367.215, cy 248.375, 752×480）**不再加 D**；`z>0.05`、图像内（u/v margin）。
3. **深度一致性**：采样 `dense_recon/work/depth/frame_XXX.bin`（与 TSDF 完全同一份 aligned depth，VO units；0=invalid）；要求 `|z_vertex − d|/d ≤ 0.25`，剔除遮挡/背景误投。
4. **投票**：框内缩 2%；对同 canonical 类累加票数 & score 权重；每顶点取票数≥2 的类中权重最高者，要求 `top_weight/total_weight ≥ 0.5`；`confidence = vote_share·(1−e^(−votes/2))`；本次只有 Person 一类 → vote_share=1。
5. **结构标签**（只给无检测标签顶点）：用**最近相机**的相对高度 `hrel=(v−t_near)·up_near`（`up=−Rwc[:,1]`，相机 up 均值≈(0,−1,0)）与相对法向 `ndrel=n·up_near`：
   - floor: `hrel ≤ −4.5 且 ndrel > −0.15` → 2,365 (5.63%)
   - ceiling_overhead: `hrel ≥ 9.5 且 ndrel < 0.35` → 9,746 (23.19%)
   - wall_vertical: `|ndrel| < 0.35 且 −4.5 < hrel < 9.5` → 11,997 (28.55%)
   - 其余 **unlabeled**：15,386 (36.61%)（多为中高度朝上表面/托盘、边界模糊区）。
   **这是粗几何分区，不是学习分割**；EuRoC 无重力对齐/有漂移，floor 仅底部带、wall 含机架/管道、ceiling 含顶部管道；无 GT。
6. **动态剔除**：`dynamic = label==381 (Person)`；删除任何含 dynamic 顶点的三角形；静态 mesh compact 重编号；不使用 inpaint。
7. **输出**：`.xlabels`、语义色/overlay `.xmesh`、语义 PLY、静态 `.xmesh/.ply/点云`、dynamic-only PLY、labels JSON、metrics、预览、`android_ready/`。

## 3. 产物（`out/`）

| 文件 | 内容 |
|---|---|
| `dense_semantic_labels.json` | 标签表（id/en/zh/hex/rgb/来源）、直方图、逐顶点 arrays：`class_id`(42025)、`source`(0/1/2)、`votes`、`vote_share`、`confidence`、`dynamic` |
| `dense_semantic_labels_compact.json` | 仅标签表+直方图+统计（App 图例/常量用，7KB） |
| **`dense_semantic.xlabels`** | **XLB1** 168,132 B：32B 头 + uint16 class_id[V] + uint8 dynamic[V] + uint8 confidence[V]（规格见 `INTEGRATION.md` §2） |
| `dense_semantic.xmesh` | **XMSH v1**，同 42,025V/70,735T，positions/normals/indices 与原 mesh **逐字节一致**，仅颜色=语义色（5 色；未标注 `#4B5560`） |
| **`dense_semantic_overlay.xmesh`** | XMSH v1，同几何；有标签=语义色，未标注=原灰度（259 色）→ **推荐 drop-in** 预览 |
| `dense_semantic_mesh.ply` | binary PLY，xyz+normals+语义 RGB+faces（42,025V/70,735T） |
| `dense_semantic_points.ply` | 42,025 顶点+语义 RGB 点云 |
| **`dense_dynamic_removed.xmesh`** | 静态 mesh XMSH v1：**39,476V / 65,665T**，compact 重编号，语义色 |
| `dense_dynamic_removed.ply`、`dense_dynamic_removed_points.ply`、`dense_dynamic_only.ply`、`dense_dynamic_removed_labels.json` | 静态 PLY / 点云 / Person-only 点云 / 静态标签+原序映射 |
| `metrics.json`、`preview/*` | 全部统计/耗时/拓扑/验证；5 张预览图 |
| `out/SHA256SUMS.txt` | out 全文件哈希 |

`android_ready/` = xmesh（semantic/overlay/dynamic_removed）、xlabels、labels JSON/compact、metrics、PLY、previews、INTEGRATION、SHA256SUMS（~14MB）。

## 4. 固定色 / 标签表（App 图例可直接用）

| id | en | zh | hex | 顶点 | % | 来源 |
|---:|---|---|---|---:|---:|---|
| 381 | Person | 人 | `#EF7150` | 2,531 | 6.02% | 检测器（COCO person→OIV7 Person） |
| 65001 | floor | 地面/地板 | `#C9B18A` | 2,365 | 5.63% | 结构启发式 |
| 65002 | wall_vertical | 墙面/竖直结构 | `#7FA3C4` | 11,997 | 28.55% | 结构启发式 |
| 65003 | ceiling_overhead | 顶棚/上部结构 | `#B2A1D6` | 9,746 | 23.19% | 结构启发式 |
| 65535 | unlabeled | 未标注 | `#4B5560` | 15,386 | 36.61% | — |

- 检测器对象色复用 `semantic_mvp_v3/class_colors.json`：COCO→`oiv7_class_id`→OIV7 canonical→固定色；结构 id 65001–65003 为自定义，需 App 单独表（见 `labels` JSON）。
- 预览：`out/preview/{semantic_views,original_vs_semantic,dynamic_removed_views,semantic_histogram}.png`、`keyframes_projection.jpg`。

## 5. Android 集成（详见 [INTEGRATION.md](INTEGRATION.md)）

- **最快（不改 Java 逻辑）**：把 `dense_semantic_overlay.xmesh` 当 `dense.xmesh`（或加为 demo 资产）→ `DenseGLView` 现有逐顶点色 Lambert 直接显示语义 overlay（同几何，1.65MB，V/T 不变）。
- **可选开关**：保留原始 & overlay/semantic 两套颜色，`DenseGLView.rebuild()` 按模式选色，`Dense3DViewActivity` 加“语义着色 开/关”按钮；`.xlabels` 供按类高亮/动态过滤；图例用上表。
- **动态剔除**：`dense_dynamic_removed.xmesh` 作为独立 demo/“静态去人”模式加载；或按 `.xlabels` dynamic 字节过滤三角。
- 文案必须写清：**仅 Person 是检测器语义（6.0%）；floor/wall/ceiling 是几何启发式（57.4%）；36.6% 未标注；无 GT；非分割；去人不修补孔洞**。
- **semantic-dev 未修改 Android**；真机/GLES 性能与截图由 android-build 实测。

## 6. 限制（诚实声明，详见 REPORT §7）

- **无语义 GT / 无精度指标**；2D 框反投影 + 深度一致性只是启发式，边界噪声/漏标/误标存在；同一人假设为动态、无跟踪/无其它动态类。
- **EuRoC 灰度仓库域**：OIV7 new 类 0 检出；COCO 仅 Person 有效（bench/boat 为整图误检已透明剔除）；**物体级覆盖只有 Person 6.0%**。
- **结构标签是启发式粗分区**（57.4%），不是"地面/墙"真值；VO 相对尺度+漂移、无重力对齐，阈值人为设定；未标注 36.6%（多为托盘/平台等上表面/边界）。
- 动态剔除会丢几何（5,070 三角）；Person 区域内可能混入少量背景/漏掉鬼影；边界净不变是"纯人物碎片消失 vs 新边界"抵消，**不代表无孔洞**（原始 mesh 已有 11,563 边界边，1012 连通分量，碎片化严重）；不做 inpaint。
- 可能受 TSDF 鬼影/重影影响；`dense.xmesh` 本身是单目深度近似重建（详见 dense_recon REPORT）。

## 7. 复现

```bash
# WSL 检测（已产出，无需重跑；重新生成见 command 历史或下方）：
# 1) 在 semantic_mvp_v3 下：
#    ./build/yolo_cli predict --model ../semantic_mvp/models/yolov8n-320.onnx --size 320 \
#      --images "$(ls ../dense_recon/work/images/frame_*.png | paste -sd, -)" \
#      --conf 0.35 --iou 0.45 --max-det 50 --filter all --out ../dense_semantic/work/detections/coco320.json
#    ./build/yolo_cli predict --model models/yolov8n-oiv7-320.onnx --size 320 ... --conf 0.25 --filter new --out .../oiv7320_new.json
# 2) 标注/剔除（Python 3.13 + numpy；~1.8s）：
cd dense_semantic
python scripts/run_dense_semantic.py      # 读 detections + mesh + poses + depth -> out/
python scripts/render_previews.py         # 预览 PNG
python scripts/assemble_outputs.py        # compact/benchmark/verification/android_ready/SHA256SUMS
```
脚本：`scripts/run_dense_semantic.py`（主流程）、`render_previews.py`（PIL 软光栅预览+matplotlib 图+关键帧标注）、`assemble_outputs.py`（校验/打包）。原始日志在 `results/detect_*.log`；`work/detections/` 含原始检测 JSON。

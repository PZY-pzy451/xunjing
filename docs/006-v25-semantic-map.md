# 006 — v25：语义地图本体 / 在线自动回环 / ikd 决策接入（设计）

日期：2026-12-30｜基线：v24.1.0/code34（`d412e76`）
用户要求：**语义分割加入 + 深度理解语义地图；在线回环自动应用；ikd 接入重定位/规划决策。**

## 1. 什么是“语义地图”（不是 2D 分割 demo / 不是类别图标）

**语义地图 = 几何世界（World） + 每个 3D 元素的语义状态 + 证据/来源 + 时间/实例 + 可查询接口。**
本项目的 World 已有几何层：sparse（关键帧/轨迹/稀疏点/语义 objects 2D 提升）、dense（ondevice mesh/点云）、annotations、people、nav、loop。v25 新增 `semantic_map` 层，必须回答：

| 维度 | v25 设计 |
|---|---|
| **载体** | 在**稠密网格顶点**上做语义（有 dense 时）；无 dense 时回落**稀疏 map_points**；always 保存 **每关键帧 2D mask 的降采样版本 / 统计**便于审计与重放 |
| **类别** | 2 套标签不混：`home24`（COCO val2017 家庭室内 24 类 + background，DeepLabV3-MobileNet，host mIoU_target24 **0.1623**，实验/中低精度）；`warehouse7`（Isaac 合成 7 类 UNet，host mIoU 0.938 但仅合成域）。模型/标签/域随 map 写入，不能把仓库类别套到家庭图 |
| **stuff vs thing** | 家庭模型仅 24 个 thing/物体类；background=未标注/墙地等 **不是“空”**。规划视 background 为未知，不自动当可通行。仓库模型有 floor/wall/ceiling（stuff）+ shelf/pallet/carton（thing） |
| **实例** | 同类别顶点/点按空间连通（体素邻接）+最小点数聚类 → `semantic_objects[]`（class、centroid、bbox、support、n_points、confidence、source_views、instance_id）；不是只报类别像素占比 |
| **证据** | 每个语义顶点/对象：`support_views`（多少关键帧看到）、`votes`（类票数）、`confidence`（平均 prob/票一致度）、`source_frames[]`、`unknown_reason`；低支持→unknown，不硬猜 |
| **多视提升** | 每关键帧 RGB→2D 分割（home24/warehouse7）；对候选 3D 点（mesh顶点或稀疏点）用每帧 Rwc/twc/K/D 投影，深度 z>0、像素内；**可见性**：与同帧其他候选点 z-buffer 比较（近邻遮挡）或稀疏点最小深度；2D mask 类别 + 概率加权投票（含视角距离/置信度）；达到 min_votes 才接受，否则 unknown |
| **动态** | person 类不在家庭24模型内（COCO person ignore）；人/人员轨迹仍走 v22 `people` 层，**不进静态语义**；仓库模型无 person；不要拿语义当动态安全 |
| **时间/版本** | `semantic_map.json`: schema/version、world_id、model{id,name,sha256,bytes,classes,mIoU,domain}、evidence（关键帧数）、generated_at、params（voxel/votes/visible/min_prob）、classes[{id,name,color,kind,count,pct}]、objects[]、vertices/points（可选 compact：position+class+confidence+support，按索引存；或存 per-vertex labels 到单独文件）、`unknown` 统计、`not_claimed` |
| **查询** | 语义类统计、按类过滤/高亮、点选语义对象→类别/置信度/支持帧数/位置；对象列表（点击定位）；“找椅子/沙发/箱子”；WorldDetail 语义层；Core 语义地图入口 |
| **导航/规划** | 仅对 `known + confidence≥阈值 + support≥N` 的语义障碍做**提示**；规划仍需几何层（ESDF/清障）并保守把 unknown 当不可通行。**v25 不宣称安全导航**；后续用语义约束（如 chair/table 障碍膨胀）需单独安全验证 |

**为什么不是“给网格随机上色”**：必须多视一致、有支持/置信、unknown 明确、模型域/指标/来源可审计、能和对象实例/查询/规划接口挂钩。

## 2. v25 语义地图实现（SemanticMap）

- 模型：`home_deeplab_mobilenet.onnx` 44.13MB + `home_deeplab_mobilenet_labels.json`（25 类，24 object + background）。输入 RGB 320×240，/255 ImageNet mean/std NCHW；输出 probs [1,25,240,320]；argmax + max prob。**实验/中低 mIoU 0.1623**；host C++ 78ms/帧，AVD 历史 142ms cached / 412ms first。
- 复用 `warehouse_unet_small.onnx` 7 类（已有 assets），用于 Isaac 合成仓库/3D 语义验证；两个模型由 `semantic_map.model` 区分。
- Native：新增 `libmono_slam` 内 `nativeSegmentHome`（或新 `semantic_jni.cpp`）+ 既有 `WarehouseSegmenter.nativeSegment`；输出 classes/probs/conf。
- 3D 提升（新 `SemanticMapEngine.java`，纯 Java）：读 `mono_maps/<mapid>/{map.json,dense_keyframes.json,keyframes/}` 与 `dense_maps/ondevice_<mapid>/{dense_points.ply|dense_meta.json}`；逐关键帧推理（最多 N=40，可按 keyframe 子采样）；对mesh顶点/稀疏点投影+z-buffer 可见性+多视投票；类别/置信/支持；连通聚类对象。
- 存储：`worlds/<world_id>/semantic_map.json` + compact `semantic_vertices.bin`(可选: float xyz + uint8 class + uint8 conf/support) 或 JSON base64（解析简单）；`WorldStore` 增加 `semantic_map` 层状态（ready/unavailable、model、objects、classes、coverage）；`refreshSemantic` 后用 `sync` 保留/刷新。
- UI：新 `SemanticMapActivity`（Core→「语义地图」/WorldDetail 链接）：
  - 选择地图（latest with keyframes 或 World id）；选模型（home24 实验 / warehouse7）；「生成语义地图」；
  - 顶部模型/域/mIoU 声明与数据来源（必须醒目标「实验 · 中低 mIoU / 合成域」，不可拿 mIoU 当精度）；
  - 2D top-down 语义视图（按类着色点/对象框/质心；可切「语义点/对象/原几何」）；图例+每类数量/占比+unknown%；点选对象→信息（类/置信/支持帧/坐标/点数/来源）；
  - 对象列表（按类过滤）；状态/进度/耗时/错误；「重新生成」「删除语义层」。
- 验收：held-out home 样例 2D 推理（质量/耗时）；Isaac 仓库 20–40KF 生成真实 3D 语义地图（用 warehouse7）→ 对象/类统计/截图；home 模型在真 3D map 上的结果未测则明确（无真实家庭多视数据）；AVD API35 实测。

## 3. 在线回环自动应用（AutoLoop）

v24：手动后处理 `MapLoopPost`；v25 目标：**采集结束时自动检测并应用**（诚实命名：若未实现实时引擎内闭环，则明确“保存/结束自动回环”，不称实时在线）。
- 新 `AutoLoop`：
  - 采集保存地图后（StreamActivity save_dense / 手动「保存」路径、可选 main），若偏好 `auto_loop_v25`（默认 ON）且地图有 keyframes：后台运行 `MapLoopPost.runOnSavedMap(mapDir, loop_out/<mid>)`；
  - 若 `accepted_loops>0 && optimized`：**应用修正**到当前地图（备份 `map.json.pre_loop`；用 corrected_keyframes/trajectory 更新 `map.json` trajectory/keyframes、`dense_keyframes.json` 的 Rwc/twc、若 dense 存在标 stale；写 `worlds/<id>/loop.json` status applied/summary、`loop_applied=true`；然后可自动重新触发 dense（若 auto dense 开））；
  - UI/日志：`AUTOLOOP start/done applied=... loops=... cost ...`；失败不破坏原图（原文件备份）；无回环→不应用（corrected == original）；
  - WorldDetail 手动按钮保留；显示 applied 状态。
- **在线**：尽力做实时/可中断在线闭环（如每次保存前/周期后台快照）；若无法稳定进入引擎闭环，README 明确「**v25 为保存时自动回环 + 应用，不是实时闭环**」。
- 验收：AVD 用 map_fb1（40KF 真实 clip 有10/11 loops）-> 保存/自动回环运行并实际写回 map.json/dense_keyframes；备份/对比；重载后 World loop layer applied；无回环地图不改；Host 40KF 已有 cost/GT 改善参考；不伪称在线实时。

## 4. ikd-Tree 接入重定位/规划决策

v24.1：ikd 在线索引 + kNN探针 + stats；未决策输入。v25：
- **重定位决策**：在 `mono_vo_engine`（及 research 副本同步）relocalization 候选选择中用 ikd：
  - 用当前/上一个有效位姿 `last_valid_pose.t` 附近查询 ikd（或由 map_keyframes 关联 landmarks 的 ikd 索引）得到空间邻近 landmark/keyframe；**优先尝试空间邻近的 keyframe**，再补最近 keyframe 至 `reloc_max_keyframes_try`；
  - 无 last pose / 无邻近→回退原“最近N”顺序；统计 `reloc_ikd_used/reloc_ikd_prior_kfs`；必须验证不降低既有 reloc 行为（可选择开关 `enable_ikd_reloc_candidates=true`，默认 true；false 重现旧路径）。
  - host 复现 v19 skip150 重定位用例（原15/27成功）或 mono_vo 现有 reloc 测试；报告成功数/耗时/候选；AVD/SLAM 路径可观察日志。
- **规划决策**：在 `WorldDetailActivity「设为目标」` 用 ikd 做**目标可行性/间隙门控**：
  - 构建稀疏 map_points mmap 的 ikd（native `IkdQueryNative`/新 `nativeIkd...`）；给定目标 world (x,y,z) 与半径 r（或默认相对单位阈值，需ui显示），查询半径内障碍点；若最近距离<阈值→`plan_ok=false, reason=goal_too_close_to_obstacle`，仍保存目标? 或提示并让用户选择；写入 annotation `plan_gate{ok,nearest_dist,radius,query_ms,ikd_points}`；GUI 展示“目标通过 ikd 间隙检查 / 未通过”。
  - 或者对候选路线（WorldDetail 只有目标设定，没有路径）；明确：这是 **ikd 目标间隙门控**，不是完整路径规划/A*；真正的 ESDF/A* 仍在旧 `OnDeviceEsdfPlanner`（其输入是 occupancy grid）。为满足“规划决策”，加入 ikd 到 **goal acceptance gate** 并注明；若可行，再加一个开放/占用/畅通的简单直线栅格检查（多采样点 ikd radius 查询）→ `plan_decision=pass/blocked`。
  - 验收：WorldDetail 点选位置→设目标→日志/对话框显示 ikd nearest distance/ok；近障碍目标被拒或标记；有 host 测试（真实 map points 构建 ikd，gap pass/fail）；不宣称安全导航/米制。
- 附带：ikd online `active=3215` 仍需保留；reloc/planning 均真实调用 ikd API（非仅统计）。

## 5. 交付
v25.0.0 / code35：arm64 + x86 bench；Core 增加「语义地图」入口（和 WorldDetail 可选链接）；docs/v25/{semantic,loop,ikd,core}；README/report39/verification；commit/push/release。未验证项如实标注。

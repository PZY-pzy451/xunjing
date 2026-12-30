# v29-B 语义卧室场景先验（home24 默认）

**日期**：2026-12-30｜**基线**：v28.0.0/code40（`d3bab0b`）｜**目标**：v29.0.0/code40（lead 统一 bump/build）
**用户反馈**：家居场景“**需要注意是卧室**”。
**范围**：仅在 v28 检测门控 + 严格阈值之上增加 **卧室场景先验 / 场景切换**；不改模型权重/ORT 后端/Code；warehouse7 不回归。
**改的文件**：`SemanticMapEngine.java`、`SemanticMapActivity.java`、`docs/v29/semantic/**`（无其他文件；未 build/AVD）。

## 1. 场景模式与偏好
- `scene_mode = bedroom（默认） / all（全部家居）`；pref：**`xunjing_v29` / `semantic_scene`**（`SemanticMapEngine.getScene/setScene`，默认 bedroom）；仅 home24 显示/生效；warehouse7 hide 场景块、忽略 scene。
- 语义页 `2 选择模型` 下新增 **`场景（仅家居模型）`** 行：两 chip **`卧室（推荐）`**（`semantic_scene_bedroom`） / **`全部家居`**（`semantic_scene_all`）；当前高亮；下方 `sceneNote` 常显诚实的 24 类局限；与 pref 同步，`onResume` 重读；切换**下次重新生成生效**（已有结果不自动重算，toast 提示“当前显示仍为旧结果，请重新生成”）；busy 时禁止切换。
- 旧 `generate(...)` 调用兼容：5 参 / 6 参（无 scene）→ **默认 bedroom**；新增 7 参 `generate(ctx,map,world,model,cb,backend,scene)`。`SemanticMapActivity.startGenerate` 传当前 `sceneMode`（warehouse 传 all，引擎忽略）。
- 日志：`SEMANTIC_SCENE map=... scene=bedroom applied=true allowed=17 suppressed=7 suppressed_detections=... suppressed_votes=... gate_bed=0.20/8% gate_chair=0.25/6% gate_default=0.30/4px+4%`（`AppLog` 同名）；`SEMANTIC_MAP_OK` / done 增加 `scene=`；`SEMANTIC_GATE` 增加 `scene=... bedroom_prior=true unknown_suppressed_by_scene=... suppressed_detections=...`。

## 2. 类表（home24 COCO 24 类）
**卧室允许（17 类，优先显示顺序）**：
`bed(3), chair(0), book(17), laptop(7), tv(6), potted plant(2), clock(18), vase(19), teddy bear(20), cup(22), bottle(21), bowl(23), cell phone(11), remote(9), keyboard(10), mouse(8), dining table(4)`
（`BEDROOM_ALLOWED_CLASSES = [3,0,17,7,6,2,18,19,20,22,21,23,11,9,10,8,4]`；`dining table` 仅近似书桌。）

**卧室抑制（7 类）**：
`couch(1), toilet(5), microwave(12), oven(13), toaster(14), sink(15), refrigerator(16)`（`BEDROOM_SUPPRESSED_CLASSES=[1,5,12,13,14,15,16]`）。
- 抑制实现：2D seg 像素属于抑制类 → **不投票**（即使 YOLO 检测到该抑制类也不保留）；累计 `suppressedHits`（2D `suppressed_pixels_2d` / `suppressed_detections_ignored`）；某点 `support==0 && suppressedHits>0` → unknown 原因 **`suppressed_by_scene`**（`unknown_reasons` 新字段；别名 **`not_in_bedroom_prior`** 写在 `bedroom_prior.unknown_reason_alias`）。若点同时有允许类票但票不足（support>0）仍按 `insufficient_votes`；无抑制票且门控拒→`rejected_by_detection`。
- 全部家居 `all`：允许 0..23 全部 24 类、无抑制；行为 = v28 的 24 类门控/阈值（只多 scene 元数据）。
- warehouse7：7 类 UNet，不套卧室先验/不套 YOLO 门控；阈值保持 v25（minVotes2/minConf.35/minShare.55/minObj8）；`bedroom_prior.applied=false`、`scene_mode="all"` + `scene_applicable=false`、`bedroom_prior.scene_mode="warehouse7_ungated"`。

**没有的类（必须诚实）**：`BEDROOM_MISSING_CLASSES` 8 条：
`wardrobe(衣柜), nightstand(床头柜), lamp(台灯), pillow(枕头), blanket(被子), curtain(窗帘), mirror(镜子), desk(书桌; 仅 dining table 近似)`。
→ 先验**不新增类别**；只抑制/调阈值/调排序。真实卧室衣柜/床头柜等不会被标注（模型无此类）；`home24` 仍是 24 类 COCO allowlist 实验模型（mIoU .1623）；YOLO 没检出→不标；小/遮挡可能漏；真实卧室精度/召回未测；3D 无 GT；非导航/安全。

## 3. per-class 检测门控（home24）
| 场景 | 类 | det score | 框外扩（320×240 grid） |
|---|---|---|---|
| bedroom | bed(3) | **≥0.20** | **4px + 8% 框尺寸** |
| bedroom | chair(0) | **≥0.25** | **4px + 6%** |
| bedroom | 其余允许类 | ≥0.30 | 4px + 4% |
| all | 全部 24 类 | ≥0.30 | 4px + 4% |
| warehouse7 | — | 不门控 | — |

- 仍要求**同一关键帧存在同类 YOLOv8n 检测**且像素位于同类检测框内才计票（v28 门控机制不变），只是 bedroom 按类阈值/外扩；抑制类不参与。
- `gateScoreByClass[] / gatePxByClass[] / gateFracByClass[]` 由 `gateRuleFor(isHome, sceneMode, cls)` 生成；门控循环使用 `gateScoreByClass[cls]`、`gatePxByClass[cls]`、`gateFracByClass[cls]`；preflight 仍只检查检测器可用（模型缺失/异常→ungated fallback；fallback 时允许类走原 ungated，**卧室抑制仍生效**）。
- 检测失败/缺模型：`detection_gate.fallback=true`、`enabled=false`，不阻断；逐帧失败同 v28。
- 元数据 `detection_gate` 保留 v28 字段并增：`scene_mode`, `bedroom_prior_applied`, `min_score_by_class`, `expand_by_class`, `suppressed_detections_ignored`, `suppressed_pixels_2d`, `suppressed_by_scene_votes`；`min_score`/`expand_px`/`expand_frac` 仍为默认 0.30/4/.04（供旧 UI/消费方）；note 按 bedroom/all/fallback 重写。

## 4. 类统计 / 图例 / 对象
- `classes` **仍按 class-id 顺序 0..C-1 输出**（重要：`SemanticMapView.classColors[]` 及部分消费方按 class id 索引 colors；为避免破坏着色/点选，未重排 `classes`）。每个 class 增加（bedroom）：`scene_order`（0..24）、抑制类 `suppressed_by_scene=true, hidden=true, note=...`；count 为 0。
- 新增顶层 **`class_order`**（id 序列：卧室 17 允许 → 7 抑制 → 24 background）与 **`classes_display`**（按此顺序的完整 class 对象数组）；**图例/类别明细 UI 使用 `classes_display`（旧结果 fallback `classes`）**，实现卧室优先顺序并隐藏抑制类（`hidden`/`suppressed_by_scene` 或 count0）。
- 对象列表：home24 卧室 sort = **bed 优先(rank0) → chair(rank1) → 其余按 n_points desc**（同点数稳定保持）；all/warehouse 仍 n_points desc。`objTitle` 卧室显示「床/椅优先，其后按点数」。
- 对象阈值不变：`min_object_points=60`、`mean support≥2`（home24）；warehouse 原 8/0；`object_filtering` note 更新 v29。
- `bedroom_prior` 元数据（`semantic_map.json` 顶层 + `Result.bedroomPrior`）：
  ```
  applied, scene_mode, scene_label, home24_only,
  allowed_classes[], allowed_names[],
  suppressed_classes[], suppressed_names[],
  gate_min_score_by_class{name:score}, gate_expand_by_class{name:"4px+8%"},
  gate_default_min_score, gate_bed_min_score/expand, gate_chair_min_score/expand, gate_other_allowed_*,
  suppressed_detections_ignored,
  unknown_reason:"suppressed_by_scene", unknown_reason_alias:"not_in_bedroom_prior",
  missing_from_home24[8], recognizable_only[17 names], note
  ```
- 顶层另写：`scene_mode`、`scene_applicable`、`scene_label`, `bedroom_prior`；`params` 增 `scene_mode, scene_applicable, bedroom_prior_applied, bedroom_prior_unknown_reason, bedroom_allowed_classes, bedroom_suppressed_classes, gate_min_score_by_class, gate_expand_by_class, gate_bed_*, gate_chair_*, gate_suppressed_detections_ignored, object_order`，`strict_home24_profile="v29: ..."`.
- `unknown_reasons` 增 `suppressed_by_scene`（第 8 项，0 默认）；`rc` 长度 8。
- `not_claimed` 增加 v29 卧室/全屋两条（24 类缺失、允许/抑制、阈值、YOLO 没检出→不标、真实卧室未测、3D 无 GT、非导航/安全）；`note` 更新 v29。
- `parameters` 旧字段/`coverage`/`objects`/`semantic_vertices.bin` 格式不变（class byte 仍是 model class id 0..23；unknown=255）。

## 5. 语义页 UI（`SemanticMapActivity`）
- 新字段：`btnSceneBed, btnSceneAll, sceneNote, sceneWrap, sceneMode`。`buildUi` 在模型行后插入 `场景（仅家居模型）` 行（`stepTitle` + 两 chip + `sceneNote`），`refreshUi→refreshSceneChips` 更新显隐/高亮/note；warehouse 时整块 `GONE`。
- `sceneNote`（常显，bedroom）精确文案：
  `卧室模式：只保留卧室常见类，抑制沙发/马桶/微波炉/烤箱/烤面包机/水槽/冰箱；床检测阈值更低（score≥0.20/外扩8%）、椅子≥0.25/6%。⚠ 模型仅 COCO 24 类：没有衣柜、床头柜、台灯、枕头、被子、窗帘、镜子；书桌无专类（仅 dining table 近似）；YOLO 没检出→不标，小物体/遮挡可能漏；真实卧室精度/召回未测，3D 无 GT，非导航/安全。`
  `all`：`全部家居：24 类全部允许、无场景抑制；门控 score≥0.30/4px+4%（v28 行为）。仍可能误检/漏检；真实家居未测，3D 无 GT，非导航/安全。`
- `pickScene`：busy 禁；`SemanticMapEngine.setScene` 持久化；`refreshSceneChips`；toast `场景：卧室（推荐） · 下次生成生效`（有旧结果时追加 `；当前显示仍为旧结果，请重新生成`）；AppLog `SEMANTIC_SCENE ui scene=...`。
- `buildLimitsText` 追加 **「v29 卧室场景先验（家居模型默认；warehouse7 不套）」** 段：17 允许/7 抑制、per-class 阈值、**⚠ 不新增类别**（8 个缺失类全列）、可识别名单、YOLO 没检出→不标、小/遮挡漏、真实卧室未测、3D 无 GT、非导航/安全；并保留 v28 段。
- 技术详情新增：`场景：卧室（推荐）（scene_mode=bedroom · applied=true）`、允许类(17)/抑制类(7)→unknown suppressed_by_scene、门控阈值、模型限制、可识别仅、`unknown 原因：… · 场景抑制 N（suppressed_by_scene/not_in_bedroom_prior）`、检测门控 `场景/抑制类检测忽略/抑制2D像素/场景抑制票/按类阈值/按类外扩`；旧 v28 结果无 `bedroom_prior` → 提示 `旧结果未记录 scene_mode/bedroom_prior；重新生成后写入`。
- 保留 v28：GPU chips（CPU/GPU（NNAPI）/ORT CPU）及同步、actual 后端显示、检测门控统计/回退、对象点选/删除/World 层/旧结果加载/说明折叠；仅把 inferNote 的「Core 工具」改「Core 首屏」（v28 已前置）。
- 图例/类别明细改用 `orderedClasses()`（优先 `classes_display`）；map view 仍传 `classes`（id 序）→ 颜色/点选正常；`onPick` 仍 `classesArr.optJSONObject(c)`（id 序）正确。

## 6. 静态验证（本 agent 已做；AVD 由 lead）
- `javac_check.log`：JDK21 `javac -source 8 -target 8 -encoding UTF-8` + `android-35/android.jar` + `R.jar` + release classes，对 `SemanticMapEngine.java` + `SemanticMapActivity.java`：**EXIT=0**（仅既有 deprecation note）。
- `BedroomPriorCheck.java`（host，反射私有 `gateRuleFor`/`buildBedroomPrior`/`bedroomObjectRank`，加载 home24 labels；需 org.json 20240303 jar 置 android.jar 之前）→ `bedroom_prior_check.log`：**66 PASS / ALL_PASS**：
  - 场景 normalize/label；允许 17/抑制 7、无重叠并集=24、ID/顺序精确；缺失 8 类含 wardrobe/nightstand/lamp/pillow/blanket/curtain/mirror/desk；
  - bed .20/8%、chair .25/6%、book .30/4%、all bed .30/4%、warehouse .30；
  - rank bed0/chair1/book2；
  - `buildBedroomPrior`：bedroom applied、allowed 17 顺序全对、suppressed 名单、gate 按类映射（17 项、无 couch）、bed 4px+8%、chair 4px+6%、book 4px+4%、unknown reason/alias、missing 8、note 含 wardrobe/“不新增类别”、suppressed_detections=2；all applied=false/24 允许/0 抑制/gate bed .30；warehouse applied=false/0 允许/0 抑制/scene=warehouse7_ungated。
- **未做 AVD**（按任务分工由 lead 运行；本 agent 未 gradle/AVD）。

## 7. Lead AVD 验收步骤（建议）
1. 装 v29 x86 bench（code40；版本号 lead bump），Core→最新/`map_20261230_042854`→语义地图（家居）。
2. 语义页应见 `场景（仅家居模型）` + `卧室（推荐）`（默认高亮）/`全部家居` + 常显诚实 note；GPU chips 仍在。切 warehouse 后场景块消失；切回家居恢复；杀进程重开保持 pref。
3. 选 **卧室**、ORT CPU、同 map_042854 生成：EuRoC 检测 0 → 仍 **0 对象**（v28：12 个假对象）；日志 `SEMANTIC_SCENE ... scene=bedroom applied=true allowed=17 suppressed=7 suppressed_detections=0 suppressed_votes=...`，`SEMANTIC_GATE ... scene=bedroom bedroom_prior=true unknown_rejected_by_detection=... unknown_suppressed_by_scene=... suppressed_detections=0`。**注意**：v28 旧 seg 在 EuRoC 会错分 bed/book/chair/oven 等；v29 中 oven 属抑制类，即使 YOLO 检测 0 个，`unknown_suppressed_by_scene` 与 `suppressed_pixels_2d` 仍**可能 >0**（来自 2D seg 的抑制类像素被跳过；不是 YOLO 检出）；`unknown_rejected_by_detection` 会比 v28 的 16,262 小；`suppressed_detections_ignored=0`（因为 0 检出）。以实际日志/JSON 为准。`semantic_map.json` 有 `scene_mode="bedroom"`, `bedroom_prior` (17/7/阈值/缺失类), `class_order`(25), `classes_display`（bed 在前、抑制类在后、background 最后）, `classes` 仍 id 序, `unknown_reasons.suppressed_by_scene`；技术详情见场景/允许/抑制/阈值/缺失类；状态「推理 ORT CPU」。
4. 切 **全部家居** 重新生成：`scene_mode="all"`、`bedroom_prior.applied=false`、allowed 24/suppressed 0、gate 0.30/4px+4%；EuRoC 检测 0 仍 0 对象（v28 旧 12 对象是否复原取决于 bed/chair/book 阈值：all 仍 0.30，**检测 0 → 仍 0**；v27 的 12 对象是 v28 门控前旧结果）；`unknown_suppressed_by_scene=0`；tech 显示 all；对象顺序回 n_points；图例/类别顺序回 0..24（`class_order` 0..24、`classes_display` 顺序同 id）。切回卧室再生成恢复。
5. 技术详情看 `按类阈值` JSON：bed .20、chair .25、book .30；`抑制类检测忽略`；图例 bedroom 顺序 bed→chair→book… 且抑制类不显示；类别明细先 bed/chair…；如真实卧室有 bed 检出（≥.20）应保留；如只有 couch/toilet 等抑制类→unknown `suppressed_by_scene` 非 known。
6. 回归：warehouse7（v25 行为；scene block 隐藏；`bedroom_prior.applied=false`,`scene_mode=all`,`scene_applicable=false`, `scene_mode` inside prior `warehouse7_ungated`; gate applicable/enabled false）；ORT/GPU 选择仍工作；旧 v28 结果加载：无 scene 字段→技术详情提示旧结果、图例用 classes id 序 fallback、不崩溃；对象点选颜色正确（验证 mapView classColors 仍按 id）。
7. 注意：**真实卧室**需真机；没有 wardrobe/nightstand/lamp/pillow/blanket/curtain/mirror/desk，衣柜等不会被标；YOLO 没检出→不标；小物体可能漏；EuRoC 0 对象仍不是卧室精度证明。

## 8. 风险 / 未测
- 未 build/AVD/真机；运行时门控 per-class 分支、suppression unknown 原因、classes_display UI 顺序/隐藏、旧结果、warehouse 回归均待 lead AVD 验证（host 单测只覆盖纯阈值/类表/metadata 构造）。
- 卧室先验**不新增** 8 类；真实卧室常见衣柜/床头柜/台灯/枕头/被子/窗帘/镜子不会被标注；dining table 仅近似书桌；只能说“减少非卧室类误检”，不能代表卧室全部物体都被识别。
- 抑制类若在真实卧室确实存在（如小冰箱/微波炉/书桌旁椅子？）会被强制不标；`all` 可恢复 24 类但误检风险回来。门控阈值 bed .20/chair .25 更低 → 可能引入更多床/椅误检（以换召回）；全屋仍 .30。
- YOLO 24 类 COCO 域、AGPL；没检出→不标；小/遮挡/低分可能漏；检测失败 fallback ungated（抑制仍生效、阈值仍严格）；真实卧室精度/召回未测；3D 无 GT；非导航/安全。
- `SemanticMapView` 仍按 id 索引颜色（因此 classes 未重排）；若未来消费方直接读 `classes` 顺序需改用 `classes_display`/`class_order`。
- 未重跑 warehouse/其他 UI 回归；未跑 javac 全项目/NDK（只改 Java，无原生变更）。

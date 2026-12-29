# 寻径 · 单目 SLAM v3.1.0（室内混合检测 Hybrid · 模型模式切换）

**版本**：`3.1.0` / `versionCode 10`（v3.0.0/code9 → v3.1.0/code10）  
**目标**：解决 v3.0 最大缺口——OIV7-only 对常见室内类退化；落地 task21 的最佳方案 **hybrid = COCO-320 主检（80 类）+ OIV7-320 仅补 new_indoor 29 类**，并提供 UI 模型模式切换与真机图像对比实测。  
**边界**：物理 Mi 8 SE 仍未测；所有 Android 数据来自 AVD（API29 + API35 x86_64 bench；arm64 release 仅 API35 转译启动冒烟）。**host mAP 是 task21 的值，不是 Android mAP**；Android 只记录真实检出/延迟/PSS。旧 artifacts（v1/v2/v3.0）未改（SHA 校验见 `verification.json`）。

---

## 0. 交付物
| 文件 | 说明 |
|---|---|
| `artifacts/v3.1.0-hybrid-detector/xunjing-mono-slam-3.1.0-release.apk` | **arm64-v8a release**，66,636,123 B，sha256 `669f5cd89f14ff0d1c349dc1276702dd77b708c78e4272bdda1075cea89d60ae`；3.1.0/code10，minSdk26/target35，4 个 arm64 `.so` |
| `artifacts/v3.1.0-hybrid-detector/benchmark/xunjing-mono-slam-3.1.0-x86_64-bench.apk` | x86_64 实测 APK（不进发布包），100,811,706 B，sha256 `e997247394f3fa2d2edb963db840ed92b6332c2b60d68775290e1cbcad13487b` |
| `artifacts/v3.1.0-hybrid-detector/device-run/` | 截图 16、logcat、UI dump、map JSON/PLY/CSV、meminfo、API35 证据 |
| `artifacts/v3.1.0-hybrid-detector/{README_V3_1_HYBRID.md, BUILD_INFO.json, verification.json, SHA256SUMS.txt}` | 本报告、构建信息、自动校验、哈希 |
| `xunjing/android/README_V3_1_HYBRID.md`（副本） | 本报告 |
| `xunjing/android/scripts/finalize-v3_1-release.py` | 可重复校验脚本（验证 v3.1 产物 + 全部旧 artifacts SHA 未改） |

---

## 1. Hybrid 真正落地（核心）

### 1.1 架构
- **默认模式 0 = 室内混合（hybrid）**：`MonoYolo.loadForMode(ctx, 0)` 在**同一 YOLO 后台线程**创建两个 JNI handle：
  1. **COCO-320 主检**：`assets/mono/yolov8n-320.onnx`（12,693,522 B，80 类），**conf 0.35 / IoU 0.45 / maxDet 50**，`indoor_filter=0`（不滤 outdoor，**恢复 bus**）。
  2. **OIV7-320 辅助**：`assets/mono/yolov8n-oiv7-320.onnx`（14,065,244 B，601 类），**conf 0.25 / IoU 0.45 / maxDet 50**，`native indoor_filter=3`（**仅 new_indoor 29 类**：30,31,55,62,77,85,107,114,147,148,153,164,168,189,191,281,301,335,386,388,403,453,458,489,545,574,585,587,588）。
- 两个 handle **顺序执行**（`yoloExec` 单线程；绝不在 VO 相机线程）→ VO 不被阻塞；`YOLO_HANDLE provider=coco80/oiv7_new29` 分别记录 pre/fwd/post/total ms，`YOLO_RESULT` 给出 `cocoMs` + `oiv7Ms` 与总耗时。异步每 `YOLO_STRIDE_LIVE=8` / `YOLO_STRIDE_REPLAY=10` 帧提交；忙则丢该次提交（不排队堆积），确保 VO 优先。
- **合并/去重**：两家族结果按 **canonical class** 合并；同 canonical 且 IoU≥0.55 保留高分（COCO 主检优先，新类集合与 COCO 无交集，实测无重复）；按 score 降序输出。单个 YOLO `Result` 返回合并后的列表，既有 2D 框/对象关联/保存管线全部复用。
- **canonical 映射（避免 person/bus 重复，统一色/标签）**：COCO 80 全部经 task21 `coco80_fallback` 映射到 **OIV7 同义 id**（`oiv7_class_id`）：如 COCO person(0)→OIV7 **Person 381**（`#EF7150`）、bus(5)→**Bus 73**（`#F67535`）、tv(72)→Television 527、couch→Couch、potted plant→Plant 等；**80/80 全部有映射，且 80 个 COCO fallback 颜色与 canonical OIV7 颜色 0 不一致**（脚本校验）。OIV7 new 类保留 raw OIV7 id（如 Bookcase 55 `#90D3EA`）。`Detection.classId` = canonical；`provider`/`providerClassId` 保留用于日志/证据。
- **固定色/标签单一来源**：`IndoorSemantics.colorForClass(canonical)` / `nameEn/Zh`；2D 框用 `Detection.colorRgb`（= canonical 色），3D 语义点/对象/图例/map.json 用同一 `colorForClass`；**不再使用 native 静态 label family**（双 handle 下跟随最后 load 家族会错），全部走 catalog。`indoor_classes.json` v3.1：601 OIV7 类（601 唯一色、core107、new_indoor 29 标记）+ `coco80` 80 条映射 + `allowlists`。

### 1.2 四种 UI 模式（More → YOLO 卡片，点击切换；显示当前模式）
| id | 按钮 | 模型/handle | 阈值/allowlist | 用途 |
|---|---|---|---|---|
| 0 | **● 室内混合**（默认） | COCO-320 + OIV7-320 | COCO .35 (80 全类) + OIV7 .25 (native filter=3 new29) | 室内最佳：常见类由 COCO 保精度，OIV7 补书架/柜/门/窗/灯等 29 新类 |
| 1 | 仅COCO | COCO-320 | .35 / .45；80 类 | 通用/恢复 bus、person；v2.x 基线 |
| 2 | 仅OIV7新类 | OIV7-320 | .25 / .45；filter=3 new29 | 只输出 COCO 无的新类（消融对照） |
| 3 | 仅OIV7-416 | OIV7-416 | .25 / .45；Java core107 allowlist | v3.0 单模型对照（常见类可能退化） |
- 切换：`setYoloMode()` 保存 `P_YOLO_MODE`，清框，关旧 handle，加载新 handle（都在 `yoloExec` 队列里，VO 不受影响）；实测 hybrid→coco 52 ms、coco→hybrid 91 ms（warm）；冷启动首次 hybrid 2941 ms（API29 含 OIV7-320 资产复制，COCO 1032 + OIV7 1907 ms）；API35 cold 884 ms（337+124）；arm64 703 ms（518+184）。
- 对象入库门槛按 provider：**COCO ≥0.45**（保持 v2 误检控制）、**OIV7 new ≥0.30**（低置信模型）；低于仅作参考框并计入 `low_confidence_rejected`。**依据**：未加此门槛的中间版 EuRoC 回放把 COCO 的 `Sheep 0.36` 误建为对象（已记入 `v31-logcat-replay-hybrid.txt`）；最终版该帧被拒（`lowConfRejected=1`），只入库真实 Person。

### 1.3 资产/内存/APK 取舍（如实）
- 为保留三种对照模式，APK 同时携带 **COCO-320 (12.7 MB) + OIV7-320 (14.07 MB) + OIV7-416 (14.08 MB)** 三个模型；APK 由 v3.0 的 54.4 MB 增至 **arm64 66.6 MB / bench 100.8 MB**。未删除 OIV7-416（保留 v3.0 对照）；如只保留 hybrid，可去 OIV7-416 省 14 MB（未做）。
- 运行时**只加载当前模式所需 handle**：hybrid 2 个、其余 1 个；对比测试逐模式 load→detect→close，再恢复当前模式，不并发堆 4 个模型。实测 PSS 见 §4。

---

## 2. 实测：三/四模式同图对比（Android 真机图像、真实推理）

测试图（`assets/mono/`）：`bus.jpg`（COCO 样例）、`living_room.jpg`（task21 室内样例 `living_room_tv_couch.jpg`）、`bookcase.jpg`（`bookcase_person_books.jpg`）。4 模式 = hybrid / COCO / OIV7-416 / OIV7-new29。**同一张图、同一 Android 设备、同一阈值；结果为实际输出。**

| 图 | 模式 | 框数 | 耗时 (API29 / API35) | 检出（zh En score） |
|---|---|---:|---|---|
| **bus.jpg** | **hybrid** | **4** | 202 / 275 ms（COCO 108 + OIV7 183 首次单测；对比时 COCO 84 + OIV7 111） | **人 Person .85、巴士 Bus .84、人 Person .75、人 Person .69** |
| | 仅COCO | 4 | 94 / 104 ms | 同上（人×3 + 巴士） |
| | 仅OIV7-416 | 2 | 198 / 236 ms | 男人 Man .54、女人 Woman .34（**无 bus，常见类退化**） |
| | 仅OIV7新类 | 0 | 113 / 142 ms | — |
| **客厅 living_room** | **hybrid** | **3** | 168 / 179 ms（COCO 73 + OIV7 91） | **电视 Television .83、沙发 Couch .77、餐桌 Kitchen & dining room table .40** |
| | 仅COCO | 3 | 76 / 75 ms | 同上（电视/沙发/餐桌） |
| | 仅OIV7-416 | 3 | 160 / 152 ms | 茶几 Coffee table .40、桌子 Table .39、窗帘 Curtain .31（**无 tv/couch**；新类有 table/curtain） |
| | 仅OIV7新类 | 0 | 95 / 96 ms | —（该图 OIV7 new29 无检出） |
| **书架 bookcase** | **hybrid** | **3** | 181 / 167 ms（COCO 76 + OIV7 101） | **人 Person .66、书架 Bookcase .44（OIV7 new）、领带 Tie .40** |
| | 仅COCO | 2 | 79 / 67 ms | 人 Person .66、领带 Tie .40（**无 Bookcase**） |
| | 仅OIV7-416 | **12** | 159 / 183 ms | 书架 Bookcase .43、书 Book×9 (.28–.40)、人 Person .29 → 多框/重复、无 tie |
| | 仅OIV7新类 | 1 | 96 / 90 ms | 书架 Bookcase .44 |

**Android 证据支持的结论**：
- bus 上 **hybrid 恢复 `巴士 Bus`（COCO 主检）+ 人 Person**，不再是 v3.0 只有 2 个 Man/Woman；**bus+person 恢复成功**。
- 书架图上 **hybrid = COCO 的 Person/Tie + OIV7 的 Bookcase（COCO 无该新类）**；COCO-only 丢 Bookcase，OIV7-416-only 丢 Tie 且出现 12 框；**在本书架样本上 hybrid 的类别覆盖优于任一单模型**。
- 客厅图上 hybrid 与 COCO 一致（TV/Couch/Table）；OIV7-416 换成 Coffee table/Table/Curtain，丢了 TV/Couch；OIV7-new29 单独 0 框。这是如实的“非全胜”：hybrid 在常见类上保持 COCO 精度，新类靠 OIV7 补，但该图 OIV7-new29 没补到新类。
- **Android 未计算 mAP**（无 Android 标注评测集），以上是逐图检出；task21 **host** 的统一 37 类 mAP50：COCO-320 .3499、OIV7-320 .3936、OIV7-416 .4151、**hybrid-320 .4642 / hybrid-416 .4722**；COCO 室内子集常见类 OIV7-only 明显退化（COCO-320 .2956 vs OIV7-416 .1791）。host 1T 串行 ~53.6 ms(320) / 88.2 ms(416)；**host ≠ Android**。
- 逐框日志：`YOLO_COMPARE_DET`（canonical id、provider、raw class、色 hex、bbox）；汇总：`v31-logcat-compare.txt`（API29）、`api35/api35-logcat-compare.txt`。对比弹窗截图：`v31-04-compare-dialog.png`、`api35/api35-02-compare-dialog.png`。

### 2.1 bus 单图测试（hybrid，API29，最终构建）
```
YOLO_TEST_IMAGE image=bus.jpg mode=hybrid ok=true count=4 totalMs=316.9 cocoMs=108.2 oiv7Ms=183.1 handles=2
YOLO_TEST_DET canonical=381 provider=coco80 provider_class=0 provider_en=person class=Person zh=人 score=0.846 color=#EF7150
YOLO_TEST_DET canonical=73  provider=coco80 provider_class=5 provider_en=bus    class=Bus   zh=巴士 score=0.836 color=#F67535
YOLO_TEST_DET canonical=381 ... Person 0.753 ... ; canonical=381 ... Person 0.687 ...
```
截图 `v31-03-bus-hybrid.png`；mode UI `v31-02-more-yolo-modes.png`；书架 dialog `v31-05-bookcase-hybrid.png`（视觉：Bookcase 青色框、Person 珊瑚框、Tie 粉框，标签/类色一致）。

---

## 3. 轨迹/对象/颜色一致性 + v3.0 回归

### 3.1 EuRoC 回放（hybrid，最终版；API29）
- `REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4028 replayFps=29.79 objects=1 yoloRuns=5 yoloDets=2 lowConfRejected=1`；`PERF_SUMMARY replay vo(mean 30.1 p50 28.8 p95 47.6 ms)`。**≥20 Hz 保持**。
- YOLO 提交 5 次（混合双 handle 较慢）；2 次检出：Person .67 → 入库 1 对象；长凳 .39（COCO）→ 因 COCO<0.45 被拒（`lowConfRejected=1`）。单次耗时（首次 cold/JIT 后）约 350–580 ms（COCO 150–300 ms + OIV7 110–300 ms）；异步不阻塞 VO、忙则丢帧提交（5/8 次）。
- 地图：`map_20261228_102517`，**780/780 点全部保存**，**6 语义点**（全部 Person 色 `[239,113,80]`），**1 对象 Person 0.6724 / conf 0.6003 / 6 点**，`exports` PLY 780 顶点/32,273 B、CSV 780 行/33,733 B；map 181,240 B → 保存 spatial 后 212,745 B。
- map 元数据：`yolo.mode=hybrid`、`providers=[coco320(all80,conf0.35), oiv7_320(new_indoor29,conf0.25,indoor_filter=3)]`、`object_create_min_score={coco80:0.45, oiv7_new29:0.30}`、`canonicalization`、`color_source`。
- 颜色一致性自动检查（脚本）：**对象+语义点的保存 `color` 与 canonical 类表 0 不一致**（Person=[239,113,80]=#EF7150；与 2D 框颜色一致）。旧 COCO-only 的 `Sheep .36` 中间版已在 §1.2 说明。
- 中间版（门槛未分 provider）证据 `v31-logcat-replay-hybrid.txt`：27.51 fps、objects=2（Person + Sheep .36）；最终版为准，未隐藏。
- 回放截图 `v31-07-replay-done-hybrid.png`。

### 3.2 空间地图/A*/几何/尺度/ikd/保存恢复回归（未破坏）
- 同一新地图打开「空间导航·A*」：`SPATIAL_ANALYZED points=780 planes=4 lines=2 residual=37 scaleValid=false cols=37 rows=27`；`SPATIAL_ASTAR reached=true expanded=125 cells=28.192 units=3.636 m=-1.0`（relative，无米数）；`SPATIAL_SAVED id=map_20261228_102517 bytes=212745 planes=4 lines=2 scaleValid=false grid=37x27`；`SPATIAL_OPEN3D` → `OPEN_MAP ... objects=1 points=780 poses=113 semantic=6`。**与 v3.0 相同结果（A*/几何/尺度/ikd 未改）**。截图 `v31-08-spatial.png`、`v31-09-3d.png`。
- 图例：改为列出全部 **601 OIV7 类**（按 10 组，标注每组 core 数），新类/COCO 映射类都能在 legend 找到对应唯一色；不再只显示 core107。页面加载无崩溃（`v31-08-spatial.png`）。
- 同步合成自检、A* 米制、3D 图层等代码未改（v3.0 证据仍在 `artifacts/v3.0.0-spatial-nav/`）；v3.1 仅空间页图例/文案与已有 map 元数据改动。
- 旧地图/旧 artifacts 未改：`verification.json` 校验所有旧 artifacts 的 `SHA256SUMS.txt` 条目（见 §5）。

---

## 4. 性能 / 内存 / 1080×2244

### 4.1 模型加载 / 推理延迟 / PSS
| 项 | API29 x86_64 | API35 x86_64 | API35 arm64 release |
|---|---|---|---|
| hybrid 首次加载 | **2941 ms**（COCO 1032 + OIV7 1907，含 OIV7-320 资产首复制） | **884 ms**（337+124） | **703 ms**（518+184） |
| hybrid 预热加载（对比内 load） | 51/41 ms（两 handle） | 33–51 ms | — |
| 单次 hybrid 推理（bus/living/bookcase） | 202/168/181 ms（对比）；单测 bus 316.9、bookcase 313.9 | 275/179/167 ms | — |
| COCO-only 单次 | 74–104 ms | 67–104 ms | — |
| OIV7-416-only 单次 | 159–198 ms | 152–236 ms | — |
| OIV7-new29-only 单次 | 95–113 ms | 90–142 ms | — |
| 回放 120 帧（hybrid） | 29.79 fps, VO mean 30.1 ms | 未跑 | 未跑 |
| PSS（hybrid 加载后） | 122,123 kB（含此前对比/切换；Native 80,160） | **79,497 kB**（RSS 175,292 / Native 48,516） | **115,196 kB**（RSS 220,492 / Native 48,588） |
| PSS（对比后） | — | **117,898 kB**（RSS 215,752 / Native 72,120） | — |
| PSS（API29 空间页+3D 开启后） | **240,617 kB**（Native 187,152；含 601 类图例/20k bench/3D，无 OOM） | — | — |
- arm64 `dumpsys package`: `versionName=3.1.0`, `versionCode=10`, `primaryCpuAbi=arm64-v8a`；`ON_CREATE v3.1.0 code=10`；`YOLO_LOADED mode=hybrid handles=2`；**FATAL=0、UnsatisfiedLink=0**（API29/35 全部 logcat 校验）。
- 延迟/VO 关系：hybrid 双 handle 使单次 YOLO 成本约 = COCO + OIV7（实测 166–317 ms；对比时 167–275 ms）；回放帧率仍 29.79 fps；异步线程低优先级，VO 未见阻塞（VO mean 30.1 ms，与 v3.0 29.6 ms 同量级）。**未在物理手机/更强 SoC 上测**；host 53.6 ms 不能当 Android 延迟。

### 4.2 1080×2244 小屏
`wm size 1080x2244` 下截取 v3.1 回归页面：`v31-10-small1080x2244-3d.png`（3D 图层/底部按钮）、`v31-11-small1080x2244-spatial.png`（空间页、A* 结果、输入框）、`v31-12-small1080x2244-library.png`（地图库含新混合 map、空间导航按钮）。**YOLO 模式卡片**未在 1080×2244 单独截图；在 1080×2340（同宽 1080）下模式按钮两行、测试按钮/对比按钮均在屏内且可滚动（`v31-ui-01-more-yolo.xml`），布局为等宽两列，小屏高度仅减少可滚动区域。如实说明。

---

## 5. 校验（`verification.json`）与旧 artifacts
- `scripts/finalize-v3_1-release.py` 自动校验并写 `verification.json` / `BUILD_INFO.json` / `SHA256SUMS.txt` / `EVIDENCE_INDEX.md`；校验项包括：
  - APK 版本/签名/ABI/权限/标签；**arm64 APK 仅 4 个 arm64 `.so`**、无 x86_64；三模型资产 bytes + `indoor_classes.json` + 室内测试图；`libmono_slam.so` 内嵌 `3.1.0`；bench x86_64。
  - `indoor_classes.json`: 601 类/601 唯一色/core107/new_indoor 29/coco80 80/**80 个 COCO 色与 canonical OIV7 色全一致**。
  - Android 证据：hybrid bus 4 框含 Bus 0.836 + Person×3；bookcase hybrid 含 Bookcase .440 + Person/Tie；compare 日志（hybrid/COCO/OIV7-416/OIV7-new 计数）；`YOLO_MODE_SWITCH` + 重新加载；回放 29.79fps/objects=1/780 点/PLY/CSV；空间回归 A*/保存/3D；颜色一致性 0 mismatch；PSS/包名/版本；无 FATAL；1080×2244 截图尺寸。
  - **全部旧 artifacts（v0.2…v3.0.0）`SHA256SUMS.txt` 逐条 SHA 校验未改**（v3.0 的 83 条 + 更早 23 条）。
- 构建日志：`build-logs/slam-3.1.0-hybrid-detector/`（bench build1–3、arm64 clean 54.8 s、device-run 原始、补丁脚本、finalize 输出）。

---

## 6. 限制与如实声明
1. **物理 Mi 8 SE 未测**；所有 Android 数字来自 AVD（x86_64 原生 + API35 arm64 转译冒烟）；无真机相机/IMU/性能/温升结论。
2. **Android mAP 未测**：逐图对比只证明“这些真实图上的检出差异”；mAP50 .4642/.4722 等为 **task21 host** 指标；不能声称 Android 上 hybrid 达到某 mAP。
3. **样本有限**：bus/living_room/bookcase 3 张；OIV7-new29 在 living_room 补到 0 新类，只在 bookcase 补到 Bookcase；hybrid 不是每图必胜（客厅与 COCO 相同）。OIV7-only 在 bookcase 产生 12 框（Book×9、Person .29）→ 已如实记录；未做按类阈值/多框去重。
4. **COCO 主检用全部 80 类**（为 bus/通用恢复），未启用 task21 的 COCO 室内 47 类过滤；室内场景可能带入 outdoor COCO 误检（当前 3 图未见除 bus 外明显误检；EuRoC 中间版的 Sheep .36 已用 COCO≥0.45 入库门槛拒绝）。
5. **APK 体积上升**：三模型 → arm64 66.6 MB / bench 100.8 MB；只加载当前模式 handle；OIV7-416 仅作 v3.0 对照，可后续裁掉省 ~14 MB。
6. **仍未集成**：hybrid-416（COCO-416+OIV7-416，host .4722）、task22 C++ ikd-tree JNI（仍为 Java voxel-hash 等价，`is_true_ikd_tree=false`）、真机测试；v3.0 未做的旧 600 点 map 重测、v2.1 重命名/删除/首启/权限/强杀回归仍未逐项重跑（相关代码未动；本轮跑了回放/保存/库/空间/3D/A*/小屏/BACK/模式切换）。
7. API29 live 相机 AVD 限制仍在（v2.1.1 已记录；本轮未跑 live）；API35 live 未在 v3.1 重跑（v3.0 已验 23.7–25.8 fps；YOLO 改动仅在异步检测器）。
8. 自适应采样/丢帧：hybrid 较慢时 YOLO 提交减少（回放 5/8 次），不阻塞 VO；不保证固定检测 Hz。

---

## 7. 复现
```powershell
$env:ANDROID_HOME='D:\视觉仓储\.toolchains\sdk'; $env:ANDROID_SDK_ROOT=$env:ANDROID_HOME; $env:GRADLE_USER_HOME='D:\视觉仓储\.toolchains\gradle-home'
# x86_64 bench
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' -p 'D:\视觉仓储\xunjing\android' --no-daemon --console=plain --max-workers=2 -PbenchX86 :app:assembleRelease
# arm64 clean release（先停模拟器）
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' -p 'D:\视觉仓储\xunjing\android' --no-daemon --console=plain --max-workers=2 clean :app:assembleRelease
# 校验（重建 verification/SHA/EVIDENCE_INDEX）
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' 'xunjing\android\scripts\finalize-v3_1-release.py'
```
设备步骤：安装 bench → 启动（默认 hybrid，读 `YOLO_LOADED mode=hybrid`）→ More → YOLO 卡片（模式按钮/测试图/对比模式）→ 回放/空间页/3D；原始 logcat/截图/UI dump 在 `device-run/`。

---

## 8. 证据索引（精选）
- `device-run/v31-02-more-yolo-modes.png`、`v31-ui-01-more-yolo.xml` — 模式 UI/当前模式/室内图测试按钮。
- `device-run/v31-03-bus-hybrid.png`、`v31-logcat-bus-hybrid.txt` — hybrid bus：4 框 = Bus .836 + Person×3（COCO 恢复）。
- `device-run/v31-04-compare-dialog.png`、`v31-logcat-compare.txt`、`api35/api35-logcat-compare.txt` — 4 模式 × bus/客厅/书架 对比。
- `device-run/v31-05-bookcase-hybrid.png`、`v31-logcat-bookcase-hybrid.txt` — hybrid Bookcase + Person + Tie（色/标签一致）。
- `device-run/v31-06-mode-coco.png`、`v31-logcat-modesswitch.txt` — UI 切仅 COCO 再回混合（真实 reload 日志）。
- `device-run/v31-07-replay-done-hybrid.png`、`v31-logcat-replay-hybrid-final.txt` — 回放 29.79 fps / 113 TRACKING / 1 Person / 780 点全量。
- `device-run/v31-logcat-replay-hybrid.txt` — 中间版（Sheep .36 被入库）如实保留。
- `device-run/mono_maps/map_20261228_102517/{map.json,map.ply,map_points.csv}` — 最终 hybrid map（含 spatial、780 点、1 Person、颜色一致）。
- `device-run/v31-08-spatial.png`、`v31-09-3d.png`、`v31-logcat-spatial3d.txt` — 空间/A*/3D 回归。
- `device-run/v31-10..12-small1080x2244-*.png` — 小屏。
- `device-run/api35/*`、`device-run/api35-logcat-arm64-hybrid.txt`、`api35/meminfo*` — API35 final bench + arm64 release 冒烟/PSS。
- `device-run/v31-meminfo-*.txt` — PSS 记录（UTF-16 原始）。

*如与原始 logcat/截图冲突，以 `device-run/` 与 `verification.json` 为准。*

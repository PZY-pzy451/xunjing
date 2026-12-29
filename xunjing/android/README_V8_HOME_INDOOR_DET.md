# 寻径 · 单目 SLAM v8.0.0 — 检测页改为「家庭室内物品」（真实 COCO val2017 室内 24 类，zero-shot allowlist）

> **版本 8.0.0 / versionCode 17**（基于 v7.0.0 / code16；仅替换检测模型/页面/资产 + 把仓库 UNet 语义页标为旧演示；v7 地图持久化/跨会话 prior 重定位、A on-device 稠密、近场 ESDF、v4 overlay、动态 mask、日志等全部保留）。
> **用户新需求落实**：检测数据由 v7 的 **Isaac 合成仓库 4 类（shelf/pallet/carton/other）** 改为 **真实 COCO val2017 家庭室内 24 类物品**（椅子/沙发/盆栽/床/餐桌/马桶/电视/笔记本/鼠标/遥控器/键盘/手机/微波炉/烤箱/烤面包机/水槽/冰箱/书/时钟/花瓶/泰迪熊/瓶子/杯子/碗）。**微调 24 类更差（mAP50 .4730 vs zero-shot .5630）→ 按最终推荐用 COCO 预训练 zero-shot + 24 类 allowlist（专用 24 通道 ONNX `yolov8n_zeroshot24_480.onnx`），不启用微调权重、不夸大。**
> 诚实边界先读：**物理 Mi 8 SE / 任何真机未测**；v8 仅 **API35 AVD（Android 15 x86_64 bench，2048MB，1080×2340）**；API29、1080×2244 未复测；arm64 release 仅 clean 构建 + 签名/ABI/资产/JNI 校验，未在 arm64 设备运行。检测：**真实照片子集但非新采集家庭数据集、COCO 无 home 标签、含少量展示/零售/储物场景**（571804 为餐具展示柜）；699 图小样本重 split（489/104/106），非全屋/遮挡/低光/任意家居泛化；24 类限定；**Android 未对 GT 打分，mAP 全部是 host 指标**；非实例分割/无跟踪/非 live/不用于导航安全；权重 **AGPL-3.0**（Ultralytics COCO 预训练衍生）；COCO annotations CC BY 4.0、图片 Flickr per-image。旧仓库检测页/`assets/warehouse_det` 已从 APK 移除（研究 `warehouse_det/` 保留）；v6 仓库 UNet 语义页保留并标「实验 · 旧演示」。

## 1. 交付物 / 版本
- `xunjing-mono-slam-8.0.0-release.apk`（arm64-v8a，minSdk26/target35，v2+v3）— **150,010,443 B**，sha256 `8ae7fa077fcd8a97acae62f54d29bc7129d1d8691756f6ce61beda81367680c5`；较 v7（149,214,056 B）**+796,387 B（+0.8 MB，接近 v7）**。
- `benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk` — **184,251,545 B**，sha256 `c7c0b68798ccf1c4ac87ad6f862434abfc89238d6e3db14f1f49b2c1a1e698e8`（API35 实测；较 v7 bench 183,455,159 B **+796,386 B**）。
- 模型资产：`assets/home_indoor_det/yolov8n_zeroshot24_480.onnx` — **12,746,578 B**，sha256 `3c6c3076366f9441495f6f4f6043ea2176cf1e81506e97fb8948486c70cedbbe`；opset12；**COCO 预训练 YOLOv8n 80 类检测头选 24 目标类通道 = 数学等价 24 类 allowlist，无微调**；输入 `[1,3,480,480]` float32 RGB（square letterbox，pad 114，/255 无 mean/std）；输出 raw `[1,28,4725]`（4 xywh input-pixel + 24 sigmoid）；本机后处理 conf≥0.25 + class-aware NMS IoU 0.45 + 映射回原图实际尺寸；建议 max_det 150。配套 `labels.json`（24 类中文/英文/24 hex/coco_id）、`yolov8n_zeroshot24_480_labels.json`、`_meta.json`、`AGPL-3.0.txt`、`THIRD_PARTY_LICENSES.md`、`samples/` 5 张真实 held-out COCO test 图 + `sample_list.json`。
- **替换情况**：APK 内 **`assets/warehouse_det/`（旧 4c ONNX 12.65 MB + labels/meta/metrics/license）已删除**；`WarehouseDetector.java` / `WarehouseDetectActivity.java`、manifest 旧检测 Activity、更多页旧「仓库目标检测」入口、Help 旧检测条目已移除；新增 `HomeDetector.java` + `HomeDetectActivity.java` + manifest 注册 + 更多页「● 家庭室内物品检测（真实 COCO 24 类）」入口。JNI：`nativeDetect` 由 4c 专用通用化为 **nc 动态（读取 output C=4+nc / N；本模型 nc=24）**，符号改为 `HomeDetector_nativeDetect`；其余 native 不变。`assets/warehouse_semantic/`（UNet 4.83 MB/标签/样例）、`assets/mono/*`（yolov8n-320 等旧功能模型）、近场三 scene、v4 dense overlay/removed、MiDaS、`libdense_ondevice.so` **均未改**。
- **研究目录保留未动**：`xunjing/slam-research/warehouse_det/`（4c/7c/报告/证据；4c ONNX 仍 sha `c60dfc73…`）、`home_indoor_det/`（task-47；微调 reference/zero-shot24/labels/metrics/preview）；v7 artifact 冻结未改（`artifacts/v7.0.0-persist-detect/` 75/75 校验）。
- 代码：`app/build.gradle` 8.0.0 / code17；JNI `libmono_slam 8.0.0`（mono_vo 2.1.0 不变）；`MonoSlamActivity` 更多页按钮/说明；`HelpActivity` 家庭检测/仓库旧演示文案；`WarehouseSemanticActivity` 标题「仓库语义识别（实验 · 旧演示）」+ 旧演示说明；`HomeDetector` MODEL_BYTES/SHA 校验；`HomeDetectActivity` 双路径（**最终 APK 含 zero-shot24 ONNX → 走 HomeDetector JNI 路径**；若资产缺失则回退现有 `MonoYolo` COCO-320+24 类 allowlist，仅供兼容，非最终页面路径）。

## 2. 为什么是 zero-shot allowlist（微调负面，如实）
| 方案 | 数据/训练 | host held-out COCO 室内 test 106 图/920 实例 | 结论 |
|---|---|---|---|
| **COCO 预训练 zero-shot + 24 类 allowlist（推荐/入 APK）** | COCO 预训练 YOLOv8n（Ultralytics v8.3.0，AGPL-3.0），不微调；80 类头选 24 目标类通道 | **mAP50 0.5630 / mAP50:95 0.3947**（custom all-point）；P/R@.25 **.670/.360**；@.5 .890/.254；**推荐 zero-shot24 ONNX OpenCV C++ 复算：mAP50 0.5631 / 0.3939，P/R@.25 .669/.363**（与 custom 一致 ±0.001） | **采用**；同域同类 allowlist 基线，不是跨域泛化证明 |
| 24 类微调（489 train 图；14 epoch 计划，best val 在 epoch 1=.4336，epoch 7 早停） | YOLOv8n COCO 预训练 → 80→24 新头；类不平衡/小数据/短训练/遗忘 | custom **mAP50 0.4730 / 0.3252**；官方 Ultralytics **0.4932 / 0.3388**（P .558 / R .462）→ **低于 zero-shot 约 9 个点** | **负面，不推荐；未入 APK**（reference ONNX 12,669,763 B sha `22bb963c…` 仅留证于 research `reference_finetuned/`） |
- 推荐 zero-shot24 ONNX 的 host C++ 计时：1T **52.48 ms**（19.05 FPS；fwd 49.54 ms）/ 2T **31.94 ms**（31.31 FPS；fwd 28.82 ms）；RSS 116,692–116,996 kB ≈114.4 MiB；conf .25 下 **481 框/106 图（≈4.5 框/帧）**。AVD 实测见 §3。
- zero-shot 逐类 AP50：couch .767、tv .765、refrigerator .865、mouse .849、cell phone .740、oven .734、microwave .714、bed .714、keyboard .713、teddy bear .667、dining table .598、laptop .533、toilet .504、toaster .500、sink .490、bottle .466、bowl .465、remote .453、chair .448、potted plant .439、clock .359、cup .358、vase .241、**book .133**（稀有类 n_gt 很小：toaster 2、teddy bear 3、toilet 5、cell phone 6、bed/mouse/microwave 7、clock 9；逐类 AP50:95 见 `docs_reference/home_indoor_det_cpp_zeroshot24_obj24.json`）。
- **微调负面原因（记录）**：489 图小数据/14 epoch 短训练、80→24 头重初始化、默认 LR、类不平衡、COCO 预训练同域同类已强；不把微调失败包装成成功。

## 3. 数据（COCO val2017 真实室内子集）
- 来源：**真实 COCO val2017**（与 COCO train2017 不重叠；非新采集家庭数据集；COCO 无 home 标签）。5000 val 图 → 24 类室内筛选 **699 图**：强室内种子（couch/bed/dining table/tv/refrigerator/oven/microwave/sink/toaster/toilet，bbox≥0.8% 或 ≥2 实例）+ ≥3 target 实例 + ≥2 target 类 + 无户外指示类（car/bus/truck/motorcycle/bicycle/boat/airplane/train/traffic light/stop sign/bench/fire hydrant/parking meter）。按图像互斥 **train 489 / val 104 / test 106**（3844 / 954 / 920 实例）；**非 COCO 官方 split**。
- **24 类**（新 id 0..23，顺序=labels.json=ONNX 通道）：椅子 chair、沙发 couch、盆栽 potted plant、床 bed、餐桌 dining table、马桶 toilet、电视 tv、笔记本 laptop、鼠标 mouse、遥控器 remote、键盘 keyboard、手机 cell phone、微波炉 microwave、烤箱 oven、烤面包机 toaster、水槽 sink、冰箱 refrigerator、书 book、时钟 clock、花瓶 vase、泰迪熊 teddy bear、瓶子 bottle、杯子 cup、碗 bowl。**不含 person/宠物/车辆/户外**；无深度/3D。
- **重要限制**：contact sheet 抽检多为住宅厨房/客厅/卧室/卫生间，但也**可能包含零售/展示/储物室内**（如 **000000571804 是餐具展示柜**、000000466986 商店厨房）；**未逐图人工确认私人住宅**；699 图小样本、无真实手机拍摄/低光/遮挡/全屋覆盖；zero-shot 是同域同类 allowlist 基线，非跨域泛化证明；**不代表全屋/任意家庭/新场景**。

## 4. 页面「家庭室内物品检测（真实 COCO 24 类）」
- 入口：**更多 →「● 家庭室内物品检测（真实 COCO 24 类）」**（`v80-06-log-page.png` 之外，更多页未单独截图；`v80-ui-more*.xml` 有层级）；页面标题「家庭室内物品检测（真实 COCO 24 类）」；旧「仓库目标检测」入口/页面移除；「● 仓库语义识别（实验 · 旧演示）」保留并标旧演示。
- 内置 **5 张 held-out 真实 COCO test 图**（`home_indoor_det/samples/`，非 train）：`000000540502`（厨房 640×427）、`000000037740`（起居/书桌 640×480）、`000000445658`（厨房 640×427）、`000000000632`（卧室 640×483）、`000000571804`（卫生间/餐具展示柜 640×426）。按钮：厨房 540502 / 书桌 037740 / 厨房 445658 / 卧室 000632 / 卫生间 571804。
- 本机推理 → 检测框 + 中文类别 + 置信度叠加（24 类各自 hex 色；框密时标签会重叠）、检测到类别图例与每类计数（仅显示检出类别；24 类全表在下方说明）、真实耗时（前处理/前向/后处理/模型加载/墙钟）、原图切换、严格限制文案（数据/微调负面/非新采集/展示场景/AGPL/Android 未 GT 打分）。图例阈值与模型一致：**conf≥0.25, NMS IoU 0.45**；AppLog `HOME_DET`/metric `home_det`；logcat `HOME_DET`/`HOME_DET_INFER_OK`。
- 图像按**实际尺寸** letterbox（640×427/480/483/426），不强行拉伸到 640×480；坐标映射回原图尺寸。

## 5. API35 AVD 实测（zero-shot24 ONNX，on-device）
| 样例 | 图尺寸 | 首次/缓存 | 总耗时 | 前处理 / 前向 / 后处理 / 加载 | 框数 | 类别计数 | meanConf |
|---|---|---|---|---|---|---|---|
| 540502 厨房 | 640×427 | **首次** | **606.2 ms** | 8.5 / **307.4** / 0.1 / **290.2** ms（cached=false） | **3** | 餐桌1、微波炉1、冰箱1 | .510 |
| 037740 书桌/起居 | 640×480 | 缓存 | **118.1 ms** | 4.1 / 113.9 / 0.1 / 290.2 ms | **8** | 椅子1、沙发1、盆栽1、餐桌1、电视2、鼠标1、书1 | .601 |
| 445658 厨房 | 640×427 | 缓存 | **115.6 ms** | 4.5 / 111.0 / 0.1 / 290.2 ms | **6** | 微波炉1、烤箱2、冰箱1、瓶子1、碗1 | .646 |
| 000632 卧室 | 640×483 | 缓存 | **104.3 ms** | 5.5 / 98.8 / 0.1 / 290.2 ms | **8** | 椅子1、盆栽2、床1、电视2、书2 | .528 |
| 571804 卫生间/展示 | 640×426 | 缓存 | **135.5 ms** | 9.6 / 125.8 / 0.1 / 290.2 ms | **4** | 瓶子1、杯子1、碗2 | .442 |
- 合计 **29 框/5 图（≈5.8 框/图）**；缓存 4 次总耗时 104.3–135.5 ms（前向 98.8–125.8 ms）；首次含 290.2 ms 模型加载/复制 12,746,578 B（cached=false）；post(NMS/解码) 0.1 ms。5 张均实际跑通、无 FATAL/OOM/crash；**Android 未对 GT 打分**（上表只显示框/计数/耗时/平均置信，不是 AP）。
- **PSS 213,530 kB / RSS 304,720 kB**（`v80-meminfo-det.txt`，首个样例后采集；对比 v7 4c 检测页 PSS 349,212 kB / RSS 436,960 kB；不同时段/负载，仅记录，不作严格回归结论）。模型 12.75 MB，APK 仍 ≤ v7+0.8 MB。
- **早期 COCO-320+allowlist 原型（未采用为最终模型）**：用现有 `MonoYolo` COCO-320（conf .35）试跑同 5 样例，仅 2/5/4/4/2 框（540502 仅 2 框），耗时 466.3/86.4/105.0/98.8/97.1 ms，缓存 fwd 80.3–96.5 ms；随后改用专用 zero-shot24 480 ONNX（conf .25）→ 3/8/6/8/4 框（画面更完整，缓存 fwd 98.8–125.8 ms）。原型日志留在 ZIP 的 `session_20261228_165918.log`（`engine=coco320_allowlist24`）；**最终 APK 页面走 zero-shot24 ONNX**。现有 `assets/mono/yolov8n-320.onnx` 仍服务其他旧功能，未动。
- 截图（1080×2340）：`v80-01`~`v80-05`（5 样例，框/中文/计数/耗时）；`v80-06-log-page.png`（日志页，8.0.0-x86_64-bench(17)）；`v80-07-v7-prior-reload-regression-viewer.png`（v7 持久化回归 3D 查看器）。

## 6. 保留 / 回归（v7 功能不变）
- **v7 地图持久化/跨会话 prior 重定位回归（v8 上复跑）**：v7 留存 `slam_map.bin` 1,311,392 B；v8 回放（`mapLoad=true`，slamFlags=4）→ `MAP_LOAD_AT_ENGINE ok bytes=1311392 relocEnabled=true`；**帧 0 priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=613.2 ms recoveries=1 loadedLm=780 loadedKf=20**；`REPLAY_DONE poses=120 tracking=120 firstTrack=0 resets=0 initAttempt=0 initRestarts=0 elapsed=5239ms`（**poses/tracking 120/120**）；自动 on-device **40/40 KFs，V=29,076 / T=50,778 / P=29,076，ms=15,188**，自动打开 3D（`v80-07`）。与 v7 同几何（v7 prior: 29,076V/50,778T，672.2 ms/5,152 ms）；priorMs 613.2 vs 672.2、elapsed 5239 vs 5152 为 AVD 单次波动，不作性能结论。`session_20261228_170309.log` 60 行：HOME_DET 6 / MAP 2 / SLAMV2 10 / ONDEVICE 10 / SEG 1。
- **v6 仓库 UNet 语义页保留**：标题/更多按钮改「仓库语义识别（实验 · 旧演示）」+ intro「旧演示（仓库合成场景，保留供对照；默认检测入口为家庭室内物品检测）」；模型/资产/分割功能未改（sha `cad73939…fa89`）；v7 的 OOD 文案仍在。
- 其他 v7 功能代码未动：A on-device 稠密（v8 回归自动跑通 40/40 KFs）、近场 ESDF 三状态、v4 overlay、动态 mask、BA/reloc 开关、日志导出、导入导出。v8 未重新走查近场/语义/动态/v4 页面（v7 已测）；无应用 FATAL/OOM。
- v7 持久化限制仍适用（未改逻辑）：**仅当前段**（仅保存当前段）/同相机、本测试为已见位置同段回放；回环/位姿图未实现；默认阈值在线 reloc 会 chaining（本版仍高门槛、按需）；无 Android GT，不宣称精度；默认 OFF 实验开关未变。

## 7. 证据 / 日志
- `v80-logs-export.zip` **18,126 B / 11 条目**（17:05:47 导出，在 v7 回归回放之前）：`events.log` 23 行（HOME_DET 6；zero-shot24 页打开+5 次推理）；sessions 含 `165918`（16 行：COCO-320 原型 HOME_DET 6）、`163359/163147/…`（v7 历史）；不含仍活跃的 `session_20261228_170309.log`。
- 活跃 session 已单独 pull：**`session_20261228_170309.log` 60 行 / 10,053 B**：HOME_DET 6（打开 + 5 样例 zero-shot24 推理）、MAP 2（LOAD_AT_ENGINE + auto map saved）、SLAMV2 10（prior 回放 + REPLAY_DONE）、ONDEVICE 10、SEG 1（旧语义页 1 次，v7 留存）→ `device-run/v80-session-zeroshot-regression.log`；COCO-320 原型 → `v80-session-coco320-fallback.log`；`logs_pulled/` 含全部 10 个 session 文件。
- `v80-meminfo-det.txt`（PSS/RSS）；`v80-logcat.txt`（导出后片段）、`v80-logcat-regression.txt`（v7 回归：SLAM_MAP_LOAD ok=1、SLAMV2_CONFIG reloc=1 orb1000/try20/db150/every6、YOLO 相关日志等；无 FATAL/OOM）；`v80-ui-*.xml`。
- **logcat 说明**：zero-shot24 运行的 native `HOME_DET ok`/`HOME_DET_INFER_OK` 行在随后 `logcat -c` 前未落盘（数值已由 session AppLog `HOME_DET` 5 条与上表记录）；`v80-logcat-regression.txt` 保留了 v7 回归的原生日志。crash.log「无崩溃记录」。
- 截图 7 张（1080×2340）见 §5；`docs_reference/`：home_indoor_det 的 README/REPORT/INTEGRATION/metrics/benchmark、zero-shot vs 微调对比图、per-class AP、training curve、evaluation JSON、5 张样本 C++ 渲染与 contact sheet。

## 8. 未测 / 未做（如实）
- **未测**：物理 Mi 8 SE / 任意真机；arm64 release 安装运行（仅 clean 构建+签名/ABI/资产/JNI 校验）；API29 v8、1080×2244 v8；live 相机/连续视频/热稳定/连续推理；真实手机拍摄家庭/遮挡/低光/新布局/新房间；OOD 家庭场景（zero-shot 是同域 COCO 室内子集基线，非跨域泛化证明）；Android GT 打分（mAP 是 host）；微调模型 Android 推理（未入 APK，仅 host 负面评估）；6c/7c 等；每类稀有类（toaster/clock/cup/book 等）可视化抽查；与 v7 检测页同机严格性能对比（v7 PSS 349MB vs v8 213MB 为不同时段）。
- **未做**：未重新训练/未改模型（zero-shot24 ONNX 来自 task-47）；未做量化/NCNN/TFLite；未做实例分割/跟踪；未改 v7 地图持久化/重定位逻辑；未重新验证近场三状态/语义页/动态/v4（v7 已测，v8 仅改文案与删除旧检测）。
- 旧 artifacts 冻结：v0.2–v4.1 317/317、v5.0 76/76、v5.1 57/57、v6 84/84、**v7 75/75** 全部未改；v7 APK sha `7165e63c…61fcb`/`08657a55…39811` 未变；研究 `warehouse_det/`、`home_indoor_det/` 未改。

## 9. 复现 / 校验
- 构建：`gradle -p xunjing/android -PbenchX86 :app:assembleRelease` → bench 184,251,545 B（01:02）；`clean :app:assembleRelease` → arm64 150,010,443 B（59 s，10:07）。v8 代码与 bench 在 01:02 后未改。
- 流程：安装 v8 bench（API35 AVD 2048MB）→ 更多 → 家庭室内物品检测（真实 COCO 24 类）→ 5 样例（默认 540502；其余按钮）→ 截图/logcat/PSS；随后回放（v7 留存 map，mapLoad 开）→ 自动 on-device → 日志导出。
- 验证：`python xunjing/android/scripts/finalize-v8.0-release.py` → `verification.json` / `BUILD_INFO.json` / `SHA256SUMS.txt`。

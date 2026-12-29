# 寻径 · 单目 SLAM v9.0.0 — 家庭室内语义分割（真实 COCO 24 类 + 背景）【实验版 · 可选 · 非默认推荐】

> ## ⚠️ 实验版 / 可选 / 非产品级 — **v8.0.0 仍是推荐稳定最新版**
> **v9.0.0 / code18 是基于 v8.0.0 / code17 的可选实验构建**（`artifacts/v9.0.0-home-indoor-seg-experimental/`）：把语义分割页从「仓库 UNet 旧演示（Isaac 合成 7 类）」换成 **真实 COCO val2017 家庭室内 24 类 + background** 的 **预训练迁移 DeepLabV3-MobileNetV3-Large（backbone frozen + 25 类头微调）**。
> **必须知道的代价/限制**：
> - **mIoU 仅中等**（held-out test 106 图 **mIoU_target24 0.1623 / mIoU_all25 0.1835 / pixel acc 0.6871**），**不是高精度/产品级**；**仅真实 COCO val2017 24 类子集（699 图、启发式室内筛选；可能含零售/展示/储物室内，571804 是餐具展示柜）**，非新采集家庭数据集、未人工逐户确认私宅；无 person/pets/车辆类（ignore 255）；无墙/地板 stuff（background）；无深度/3D/视频；非 live/非实例分割/无跟踪/**不用于导航安全**；**Android 未对 GT 打分**（mIoU 全是 host）。
> - **模型 ~44 MB fp32**（11.03M 参数）→ **arm64 APK 186.3 MB（v8 150.0MB → +36.3MB / +24.2%，约 +40MB 量级）**，不满足“≈v8 或更小”；时间盒未做 int8/剪枝（不做未验证量化）。
> - **from-scratch UNetSmall 尝试失败已弃用**：两次配置均塌到背景（val target24 .0044/.0006/.0061 与 .0064/.0047/.0064；best=epoch1；test **mIoU_target24 0.0048 / all25 0.0308 / acc 0.6357 / bg IoU 0.6549**）；其 4.83MB ONNX **仅负结果留证、未入 v9**。本页/验证采用预训练迁移 DeepLab。
> - **v8 未被覆盖**：`artifacts/v8.0.0-home-indoor-det/`（APK 150,010,443 B sha `8ae7fa07…80c5`）与 v7/更早 artifacts 全部冻结未改；v9 是并列实验构建，**默认推荐仍是 v8**。旧仓库 UNet 语义页/`assets/warehouse_semantic` 已从 v9 APK 移除（research `warehouse_semantic/` 保留）；v8 家庭检测页（zero-shot24 24 类）保留。
> **未测**：物理 Mi 8 SE/任何真机、arm64 安装运行、API29、1080×2244、live/热稳定/连续推理、真实手机家庭/遮挡/低光/新房间/OOD、Android GT 打分、Android 上 DeepLab 精度（mIoU 仅 host）、量化/剪枝/训练更多模型等（详见 §8）。

## 1. 交付物（`artifacts/v9.0.0-home-indoor-seg-experimental/`）
- `xunjing-mono-slam-9.0.0-release.apk`（arm64-v8a；minSdk26/target35；v2+v3；**实验版**）— **186,290,022 B**，sha256 `33bde6e5097cea5190daef18fd04140a6c56f2d2fe06a8cfd83d230e599f8cb0`（v8 150,010,443 B → **+36,279,579 B**；主要来自 44MB DeepLab ONNX）。
- `benchmark/xunjing-mono-slam-9.0.0-x86_64-bench.apk` — **220,547,505 B**，sha256 `41e6b19593685f31c84b89a7c4249730fe984aa71d2689d8616cdd3c829aef81`（API35 实测）。
- 模型资产：`assets/home_indoor_seg/home_deeplab_mobilenet.onnx` — **44,133,115 B（44.13 MB）**，sha256 `88decb7f314be93b9a8319f4c123d3dc752de9055420fc59a45688cd00a39792`；opset13；**DeepLabV3-MobileNetV3-Large（torchvision `deeplabv3_mobilenet_v3_large`，COCO/VOC 预训练迁移，backbone frozen，25 类头微调；11.03M 参数 / 8.06M trainable）**；输入 `[1,3,240,320]` float32 RGB（resize 320×240 无 letterbox；/255 + ImageNet mean [.485,.456,.406]/std [.229,.224,.225]）；输出 **`[1,25,240,320]` softmax**（0..23 = 24 家居类，24 = background；不含 ignore 255）；JNI 25 通道概率各自双线性上采样到原图 → argmax。
- 配套：`labels.json`（25 类中文/英文/24 hex/背景），`home_deeplab_mobilenet_meta.json (+_labels.json)`，`samples/` 5 张真实 held-out COCO test 图 + `sample_list.json`，`LICENSES.md`；5 样例同 v8 家庭检测页：**540502 厨房、037740 起居/书桌、445658 厨房、000632 卧室、571804 卫生间/餐具展示**。
- 新页：`HomeSegActivity.java` + `HomeSegmenter.java`（JNI 25 通道；OpenCV DNN CPU）；旧 `WarehouseSemanticActivity.java`/`WarehouseSegmenter.java`、manifest 旧 Activity、More 旧「仓库语义识别（实验 · 旧演示）」入口、Help 旧条目、`assets/warehouse_semantic/`（4.83MB UNet + 旧样例/指标）**均从 v9 源码/APK 移除**；JNI `WarehouseSegmenter_nativeSegment` → `HomeSegmenter_nativeSegment`（25 通道 softmax + 概率上采样 argmax；`libmono_slam 9.0.0`）。研究 `warehouse_semantic/`、`warehouse_det/`、`home_indoor_seg/` 未动。
- 保留：v8 家庭检测页（`HomeDetectActivity`/`assets/home_indoor_seg` 检测模型 `yolov8n_zeroshot24_480.onnx` 12,746,578 B sha `3c6c3076…dbe`）、v7 地图持久化/prior 重定位、A on-device 稠密、近场 ESDF、v4 overlay、动态 mask、日志等（代码未动）。

## 2. 模型选择（如实：UNet 失败 → 预训练迁移 DeepLab）
| 方案 | 训练 | host held-out test 106 图（full-res，ignore 255 排除） | 结论 |
|---|---|---|---|
| **DeepLabV3-MobileNetV3-Large 预训练迁移（入 v9 实验版）** | torchvision `deeplabv3_mobilenet_v3_large` COCO/VOC 预训练权重；**backbone frozen**；25 类头微调；**9 epochs**、320×240、batch 8、lr 1e-3、seed 20261229；best epoch **5**（val target24 **0.1886**） | **mIoU_target24 0.1623 / mIoU_all25 0.1835 / pixel acc 0.6871**；bg IoU **0.6917**；二值前景 IoU **0.2962**；val 曲线：ep1 .1444 → ep2 .1634 → ep3 .1810 → ep4 .1521 → ep5 .1886 → ep6 .1754 → ep7 .1813 → ep8 .1801 → ep9 .1751；test target24 ≥0.15（B1 阈值） | **采用（实验版，可选非默认）**；中等 mIoU；44.13 MB fp32 |
| from-scratch UNetSmall base16（**negative，已弃用**） | 1.2057M 参数、无预训练、16 epochs 计划/早停；两次配置均塌到背景 | **target24 0.0048 / all25 0.0308 / pixel acc 0.6357 / bg IoU 0.6549**（best epoch1）；val 曲线首版 .0044→.0006→.0061、重加权 .0064→.0047→.0064 | **失败；不发布；4.83MB ONNX 仅留证** |
| 旧仓库 UNet（Isaac 合成 7 类，原 v8 旧演示） | 合成 100 帧 | 与 home 24 类 label 空间不交 → target mIoU **0**；朴素全→bg all25 **0.0266**（bg IoU .666；二值前景 IoU .3094） | 旧仓库语义页已从 v9 移除（v8 仍保留为旧演示） |
- **为什么预训练迁移有效**：COCO/VOC 预训练已含 chair/couch/tv/bottle/cup/bowl/dining table 等同类语义；只 fine-tune 25 类头 + 少量 backbone 冻结特征，9 epochs 即达 target24 ≈0.1623（对比 from-scratch UNet ≈0.005）。仍是 **中等 mIoU**，非产品级；未做 multi-seed/更多 epochs/更大输入/TTA/剪枝/量化。
- **host C++ / ORT 复算**：OpenCV 4.10 C++（106 test，full-res，ignore 255）：target24 **.1619 / all25 .1832 / acc .6889 / bg IoU .6945**；与 PyTorch argmax 一致 **93.29%**；与 ORT 一致。ORT：target24 **.1623 / all25 .1835 / acc .6871**。host C++ 延迟（WSL2 2 vCPU，**非手机**）：1T **77.96 ms/帧**（12.83 FPS；fwd 68.47 ms）/ 2T **45.21 ms/帧**（fwd 36.81 ms）；RSS **188,600 / 188,544 kB**（≈184 MB）。AVD 实测见 §4。
- **逐类 IoU（test full）**：bed .407、dining table .442、tv .373、keyboard .301、teddy bear .273、refrigerator .263、bowl .258、potted plant .240、couch .218、oven .213、sink .204、chair .183、cup .167、laptop .108、bottle .101、vase .071、microwave .039、book .018、cell phone .015、mouse .001、toilet/remote/toaster/clock 0.0、background .692。难类：toilet/remote/toaster/clock = 0.0、mouse .001、cell phone .015、book .018、microwave .039、vase .071、bottle .101、laptop .108；大/常见类：dining table .442、bed .407、tv .373、keyboard .301、teddy bear .273、refrigerator .263、bowl .258、potted plant .240、couch .218、oven .213、sink .204、chair .183。完整表见 `docs_reference/` 的 metrics/README。
- **许可**：DeepLab 预训练权重 = torchvision `deeplabv3_mobilenet_v3_large` `COCO_WITH_VOC_LABELS_V1`（torchvision BSD-3-Clause；COCO/VOC 数据）；home 微调数据 = COCO val2017 annotations（CC BY 4.0；图片 Flickr per-image；5 样例仅 demo）；本项目不用 Ultralytics/AGPL 权重；from-scratch UNet 项目自有。

## 3. 数据（真实 COCO val2017 室内 24 类 + background）
- **真实 COCO val2017**（与 COCO train2017 不重叠）同一 699 图家居子集（**不是新采集家庭数据集**）（与 v8 家庭检测相同 split）：**train 489 / val 104 / test 106**；COCO segmentation polygons/RLE GT；target 实例 5718、ignore 实例 2668；test ignore **15.4%**；background 占 labeled test **66.6%**；无 person/pets/车辆类（ignore 255，不是 background）；无墙/地板 stuff 类（并入 background）；多边形 GT 非人工精修；320×240 输入丢细节。
- **24 类 + bg**（0..23 同 v8 家庭检测顺序/颜色/中文）：椅子/沙发/盆栽/床/餐桌/马桶/电视/笔记本电脑/鼠标/遥控器/键盘/手机/微波炉/烤箱/烤面包机/水槽/冰箱/书/时钟/花瓶/泰迪熊/瓶子/杯子/碗；24=背景/其他（#202020）；ignore=255 仅 GT。
- **诚实边界**：COCO 无 home 标签、启发式筛选（强室内种子 + ≥3 target 实例 + ≥2 target 类 + 无户外指示类）；**非新采集家庭数据集、未人工逐图确认私人住宅、可能含零售/展示/储物室内（571804 餐具展示柜）**；不能代表全屋/任意家庭/遮挡/低光/跨域泛化。

## 4. API35 AVD 实测（DeepLab 实验版，on-device；5 张真实 held-out 样例）
| 样例 | 原图 | 首次/缓存 | 总耗时 | 前处理 / 前向 / 后处理 / 加载 | 检出目标类（背景不叠色；像素占比见页面） |
|---|---|---|---|---|---|
| 540502 厨房 | 640×427 | 首次 | **412.6 ms** | 11.8 / **285.9** / 17.3 / 97.5 ms | chair 0.01%、bed 1.25%、sink 2.45%、refrigerator 1.38%；bg 94.91% |
| 037740 书桌/起居 | 640×480 | 缓存 | **142.0 ms** | 2.2 / 112.0 / 27.8 / 97.5 ms | chair 26.68%、potted plant 9.42%、tv 4.40%；bg 59.50% |
| 445658 厨房 | 640×427 | 缓存 | **83.3 ms** | 1.3 / 64.9 / 17.2 / 97.5 ms | microwave 4.72%、oven 7.97%、refrigerator 4.44%；bg 82.88% |
| 000632 卧室 | 640×483 | 缓存 | **95.3 ms** | 0.6 / 77.0 / 17.7 / 97.5 ms | chair 11.18%、couch 18.99%、potted plant 3.16%、bed 4.16%、tv 1.31%、book 3.24%；bg 57.97% |
| 571804 卫生间/展示 | 640×426 | 缓存 | **84.8 ms** | 0.4 / 71.6 / 12.7 / 97.5 ms | chair 5.87%、bed 8.97%、dining table 19.56%、teddy bear 4.74%、bowl 7.23%；bg 53.63% |
- 页面：**「家庭室内语义分割（COCO 24 类+背景 · 实验）」**（入口：更多 →「● 家庭室内语义分割（真实 COCO 24 类+背景 · 实验）」）；intro 首句「【实验版 · 中等 mIoU · 非产品级】」；彩色叠加（仅 24 类目标着色，**background 保持原图透明不叠色**）、原图切换、25 类图例（每类占比 % + 像素数，含 bg；ignore 255 不参与预测）、耗时（前处理/前向/后处理 25ch 上采样+argmax/加载/墙钟）、平均置信（max prob，未校准）。AppLog `HOME_SEG` / metric `home_seg`；logcat `HOME_SEG`/`HOME_SEG_INFER_OK`。
- **PSS 264,833 kB / RSS 353,088 kB**（`v90-meminfo-seg.txt`；对比 v8 家庭检测 213,530/304,720 kB；骨架占位 UNet 时 184,898/260,040 kB；44MB DeepLab 模型使内存/安装包增加）。无 FATAL/OOM/crash；**Android 未对 GT 打分**（上表只显示分割像素/耗时，不是 mIoU）。
- 截图（1080×2340）：`v90-01`~`v90-05` 5 样例叠加（含中文/图例/耗时）；`v90-06` 图例/占比（滚动）；`v90-07` 日志页；`v90-08` v7 持久化回归查看器（若复跑）；以及 `v90-00*` 为 UNet 骨架占位/负结果 QA（仅 build-logs，不随 release）。
- **早期 UNet 骨架 AVD（仅负结果/接口验证，不作最终性能）**：占位塌缩 ONNX（4,833,836 B）首样例 502.8 ms（load 11.9/pre 10.1/fwd 452.6/post 28.1），缓存第二样例 177.5 ms（fwd 137.4/post 34.0）；PSS 184,898 kB / RSS 260,040 kB；输出 100% background（符合 mIoU≈0）；无 FATAL。**最终 DeepLab 已换模型重测（上表）**。

## 5. 保留 / 回归
- **保留 v8 家庭检测页（实际快测通过）**：v9 上打开家庭检测页跑样例 540502 → `HOME_DET ok` **n=3**（dining table/microwave/refrigerator，与 v8 一致；首次 total 1007.7ms / load 262.0 / fwd 738.2；当时受前面语义页/AVD 负载影响，仅作“仍可用”确认，不作性能）；截图 `v90-07-home-det-regression.png`。
- **v7 持久化/prior 重定位回归（v9 上快测通过）**：v7 留存 `slam_map.bin` 1,311,392 B → `MAP_LOAD_AT_ENGINE ok bytes=1311392 relocEnabled=true`；**帧 0 prior 76 match / 69 inl / 20 KFs / 345.2 ms，priorAttTot=1 priorOkTot=1 recoveries=1**；`REPLAY_DONE poses=120 tracking=120 firstTrack=0 resets=0 initAttempt=0 initRestarts=0 elapsed=3424ms`；自动 on-device **40/40 KFs，V=29,076/T=50,778/P=29,076，ms=7,936**，自动打开 3D（`v90-08`）；`session_20261229_024310.log` 65 行：HOME_SEG 6 / HOME_DET 2 / MAP 2 / SLAMV2 10 / ONDEVICE 11 / SEG 1（SEG=设备上 v8 留存的旧仓库会话？实际为系统/历史事件计数；不影响）。AVD 单次：priorMs 345.2 vs v8 613.2 vs v7 672.2、on-device 7936 vs 15188 ms，波动不作性能结论。
- v8/v7 其余功能（A 稠密、近场、v4、动态 mask、日志）代码未动；v9 未重走这些页面（v8 已测）；v9 的自动 on-device 在上面 prior 回归中已实际跑通。
- **旧仓库语义页从 v9 移除**（研究 `warehouse_semantic/` 保留；v8 artifact 仍含旧演示）；旧仓库检测页（v8 已移除）仍不在。
- **v8 artifact 冻结**：`artifacts/v8.0.0-home-indoor-det/` **57/57** 条 SHA 全未改；v8 APK sha `8ae7fa07…80c5`（150,010,443 B）/ bench `c7c0b687…98e8`（184,251,545 B）未改；v7 **75/75**、v6 **84/84**、v5.1 **57/57**、v5.0 **76/76**、v0.2–v4.1 **317/317** 均未改；v8 仍是**推荐稳定最新**。
- 未重新走查：A 稠密/近场/v4/动态页面（v8 已测，代码未动）；v9 只跑语义页 + 家庭检测/prior 快测（按时间盒）。

## 6. 未测 / 未做（如实）
- **未测**：物理 Mi 8 SE/任何真机；arm64 release 安装运行（仅 clean 构建+签名/ABI/资产/JNI 校验）；API29 v9、1080×2244 v9；live 相机/连续帧/热稳定/长时间；真实手机实拍家庭/遮挡/低光/新房间/新布局/OOD；Android GT 打分（mIoU 全 host）；Android 上 DeepLab 精度（AVD 只输出预测/耗时，不评分）；量化/int8/剪枝/NCNN/TFLite；更多 epochs/多 seed/TTA/更大输入；**未做 warehouse→home 迁移对比**；from-scratch UNet 未再调参（已弃用）；不接 SLAM 主流程/不套 v4 overlay/on-device mesh 语义。
- **未发布**：from-scratch UNet 的 4.83MB ONNX 未入 APK（仅 `home_indoor_seg/reference_unet_negative/` 留证）；旧仓库 UNet ONNX 未入 v9（research 保留）；v8 检测 4c 仓库模型仍不在 APK（v8 已删）。
- 其它 v8 未测项仍适用（API29/2244/真机等，见 v8 README）。

## 7. 证据 / 日志（`artifacts/v9.0.0-home-indoor-seg-experimental/`）
- `device-run/`：v90-*.png 截图；`v90-logcat*.txt`；`v90-meminfo-seg.txt`；`v90-ui-*.xml`；`v90-logs-export.zip`（导出时点/条目数/事件数见 `verification.json`）；`v90-session-*.log`（HOME_SEG 5 样例 + HOME_DET 回归 + 可选 v7 prior 回归）；`logs_pulled/`。
- `docs_reference/`：home_indoor_seg 的 README/REPORT/INTEGRATION/metrics/benchmark（DeepLab + UNet negative）、per-class/training/crossdomain 图、DeepLab 渲染/contact sheet、UNet negative 指标；`scripts/`：patch_v90.py / deeplab_swap.py / finalize-v9.0-release.py。
- `verification.json`（**PASS 57/57**）、`BUILD_INFO.json`、`EVIDENCE_INDEX.md`、`SHA256SUMS.txt`。

## 8. 复现 / 校验
- 构建：`gradle -p xunjing/android -PbenchX86 :app:assembleRelease`（bench）→ `clean :app:assembleRelease`（arm64，含 44MB 资产）；`python xunjing/android/scripts/finalize-v9.0-release.py`。
- 流程：安装 v9 bench（API35 AVD 2048MB）→ 更多 → 家庭室内语义分割（实验）→ 5 样例 → 截图/logcat/PSS → 家庭检测回归 →（可选）v7 prior 回放 → 导出日志。
- 运行前请读：**v9 是可选实验版，默认推荐 v8.0.0**；若只需稳定家庭物品检测/地图持久化，请安装 `artifacts/v8.0.0-home-indoor-det/xunjing-mono-slam-8.0.0-release.apk`。

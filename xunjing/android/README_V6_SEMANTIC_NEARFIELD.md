# 寻径 · 单目 SLAM v6.0.0 — 仓库语义（本机 UNet）+ 近场安全 ESDF + 可选 SLAM v2（BA/重定位，实验）

> **版本 6.0.0 / versionCode 15**（基于 v5.1.0 / code14；A on-device 稠密、v5.1 动态过滤/语义 overlay/旧稠密路线、v4.1 UI/日志全部保留）。
> 时间盒内按 **1 仓库语义 > 2 近场安全 ESDF > 3 mono_vo 2.0 BA/重定位** 全部落地并在 **API35 AVD** 实测；旧 artifacts（v0.2–v4.1 / v5.0 / v5.1）全部未改。
> 诚实边界先读：**物理 Mi 8 SE / 任何真机未测**；v6 实测仅在 **API35 AVD（Android 15，x86_64 bench，2048MB，1080×2340）**；**API29、1080×2244 未复测**；arm64 release 仅 clean 构建 + 签名/ABI/资产/JNI 校验，**未在 arm64 设备运行**。仓库语义模型只训练于 **Isaac Sim 单场景合成 100 帧**，held-out 是**同场景后续帧、偏乐观**；**无真实仓库/跨场景/cam1/增强验证、无 Android mAP/精度评测**；不是 live 检测/实例模型/建图语义，不用于导航安全。**on-device mesh 语义着色未做**（仅 2D 页面；未将任何语义标签套到 on-device 24,681V/23,941V 网格，也未把 v4 42,025V overlay 套上去）。近场路线是**内置静态 DEMO**：相机悬在托盘上方，**相机起点不能安全规划（如实拒绝）**；安全路线只从已观测安全子区 S0 起步；重力/米制来自 EuRoC GT、仅离线 DEMO、**非自动米制**；不读实时相机、不驱动设备。BA/重定位为**默认 OFF 的实验开关**：host 结果混合、重定位仅 LOST 同段触发且 ~100ms/次；**无回环/位姿图/持久化/跨 reset 重定位，未达 SLAM 级**；Android 仅 120 帧回放 A/B，无 GT 精度、重定位尝试/成功路径**未被触发**。

## 1. 交付物 / 版本
- `xunjing-mono-slam-6.0.0-release.apk`（arm64-v8a，minSdk26/target35，v2+v3 签名）— **138,139,166 B**，sha256 `557662a34fef56a440ade81598d1d7d43e6a34f4e253c2578fa16dee7e39b434`；较 v5.1（132,665,236 B）**+5,473,930 B**（仓库模型/样例/近场 scene 资产 + mono_vo 2.0 BA/重定位代码）。
- `benchmark/xunjing-mono-slam-6.0.0-x86_64-bench.apk` — **172,380,250 B**，sha256 `0f258f86a21ff3de4ab62e7871181ecd666c7b30a838b1ed0bc1ff3fb467114b`（最终源码重建；API35 实测用 bench 仅 Help 文案差一条，功能代码相同；证据来自前一次 bench 编译，功能一致）。
- 新资产：
  - `assets/warehouse_semantic/warehouse_unet_small.onnx` **4,832,612 B** sha256 `cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89`（opset13，1,205,399 参数，7 类，输入 `images` [1,3,240,320] RGB，输出 `probs` [1,7,240,320] softmax）；`warehouse_unet_small_labels.json`、`_meta.json`、`heldout_metrics_unet_small_rl.json`、3 张 held-out test 样例 `sample_000085/092/099.png`（各 ~290–298 KB；Isaac `data_rl` test 帧 85–99，与 `split_used.json` 一致）。
  - `assets/dense_nav_nearfield/`：`nearfield_scene_safe_subarea.json`、`nearfield_scene_camera_start_refused.json`、`nearfield_scene_camera_v3_unsafe.json`、`README_ANDROID_V6.md`（共 338,949 B）。
- 代码：`WarehouseSegmenter.java`（模型 asset→files 首用复制、JNI 封装）；`WarehouseSemanticActivity.java`（新页：样例 085/092/099 → 本机推理 → 彩色叠加/原图切换/7 类图例+占比/耗时/限制）；`mono_slam_jni.cpp` 新增 **`nativeWarehouseSegmenter`（`nativeSegment`）OpenCV DNN 仓库 UNet**（与 host `seg_onnx_cli.cpp` 相同预处理/后处理；模型缓存；`cv::setNumThreads(2)` 后恢复；错误 JSON 不崩）；`DenseMapActivity` 近场安全 ESDF 三入口卡+说明；`SpatialMapActivity` 支持 `EXTRA_DENSE_NAV_ASSET` 三个 nearfield scene 及各自如实限制文案；`MonoSlamActivity` 更多页新增仓库语义入口、`局部BA（实验）`/`重定位（实验）` 开关（默认 OFF）、`SLAMV2` 日志/统计；`HelpActivity` 增 v6 限制；`AndroidManifest` 注册 `WarehouseSemanticActivity`；`app/build.gradle` 6.0.0/code15。
- **mono_vo 2.0.0**（task-36）已复制：`mono_vo/include/mono_vo_engine.h` sha `78ef2eee…f02d`、`src/mono_vo_engine.cpp` sha `b38771a7…0032`；CMake 为 `mono_slam` 增 **Eigen3 header-only** include（`third_party/eigen`）；**OpenCV features2d** 由既有 `libopencv_java4.so`/SDK 提供（host `libopencv_features2d` 对应；链接成功，`cv::ORB` 可用）；JNI 保留 HDR=48，新增 `nativeCreate(...,preset,slamFlags)` 与 **`nativeSlamStatsJson(handle)`**（二选一方案中的 JSON；20 个新字段完整返回）；旧 `nativeProcess`/`nativeProcessWithBoxes` 签名不变。
- 旧资产未改：MiDaS 66,764,249 B、`libdense_ondevice.so`（x86 241,808/arm64 228,504 pre-strip）、v4 dense 42,025V、v4 DEMO 语义 overlay/去人、v5.1 nearfield 旧稠密路线 scene 均保留。

## 2. ① 仓库语义识别（真正 on-device 推理）
### 实现
- 入口：**更多 →「● 仓库语义识别（Isaac 微调 · 本机推理）」**（`v60-01`）；页面标题「仓库语义识别（Isaac 微调）」。本机 OpenCV DNN 运行 **4.83 MB** 仓库 UNet（7 类），CPU 推理、无需网络/电脑。
- JNI `WarehouseSegmenter.nativeSegment(modelPath, rgb, w, h, outIds, outProb)`：RGB 640×480 → bilinear 320×240 → /255 + ImageNet mean [.485,.456,.406]/std [.229,.224,.225] → NCHW → `cv::dnn::readNetFromONNX` + OpenCV CPU forward → 7 通道各 bilinear 上采样回 640×480 → 逐像素 argmax → ids(0..6)+每类平均 softmax 概率+mean confidence，返回 JSON（pre/forward/post/load/total ms、cached、out dims）。模型首次从 asset 复制到 `files/warehouse_semantic/warehouse_unet_small.onnx`（4,832,612 B 校验）后缓存 Net；`cv::setNumThreads(2)` 后恢复，不改变其它模块。
- 页面：3 张 held-out test 样例（085/092/099）；本机推理后 55% alpha 语义色叠加（7 色来自 labels）、可切「原图」；7 类图例带色块、中文/英文、**每类像素占比与像素数**；实际耗时（前处理/DNN/后处理/模型加载/平均置信）；限制文案。
- AppLog：`SEG`（open/infer ok：sample、total_ms、fwd_ms、load_ms、cached、mean_conf、每类像素占比；失败原因）；logcat `WAREHOUSE_SEG` + `WarehouseSemantic: SEG_INFER_OK`；metric `warehouse_seg`。
- **API35 实测（真实 on-device，非 host 回放/非预制结果）**：
  - 首次（sample 085，进程新建、模型首次加载）：**总 294.2 ms**（模型加载 148.4 · 前处理 4.8 · **DNN 前向 127.9** · 后处理 13.1），640×480，out 320×240，`cached=false`，mean_conf **0.897**；**7 类占比**：floor **69,201 px / 22.53%**、wall **13,034 / 4.24%**、ceiling **55,582 / 18.09%**、shelf **69,032 / 22.47%**、pallet **5,874 / 1.91%**、carton **68,347 / 22.25%**、other **26,130 / 8.51%**（总和 307,200 px）。截图 **`v60-02-warehouse-seg-sample085.png`**。
  - 模型已缓存：sample 092 **58.0 ms**（前处理 1.2 / DNN 53.8 / 后处理 2.9；`cached=true`）→ `v60-03`；sample 099 **49.6 ms**（0.7 / 45.1 / 3.8）→ `v60-04`；092：floor 69,151 22.51%、wall 12,984 4.23%、ceiling 55,631 18.11%、shelf 69,251 22.54%、pallet 5,916 1.93%、carton 68,169 22.19%、other 26,098 8.50%；099：floor 69,133 22.50%、wall 12,967 4.22%、ceiling 55,638 18.11%、shelf 69,296 22.56%、pallet 5,935 1.93%、carton 68,144 22.18%、other 26,087 8.49%。三次 mean_conf 均 0.897（未校准，仅参考）。
  - 另一次重新进入（新进程/首次 load 76.5 ms）：总 281.9 ms（pre 6.8 / DNN 180.1 / post 18.4）→ `v60-04b-warehouse-limits.png`（显示完整模型/数据/限制文案与耗时）。
  - **页面 PSS**：`TOTAL PSS 187,781 kB`（RSS 284,804 kB；`v60-meminfo-warehouse.txt`，模型缓存 + 640×480 bitmaps + DNN 工作内存；高于 v5.0 的 ~109 MB 页面，属预期）。
  - 截图：`v60-02/03/04`（三种样例叠加+图例+占比+耗时）、`v60-04b`（滚动后完整限制/说明）、`v60-01`（入口）。无 FATAL/OOM/crash。
### 诚实指标/限制（模型卡）
- 模型：from-scratch UNetSmall（1.21M 参数），Isaac Sim P0 合成仓库**单场景 100 帧**（train 70 / val 15 / test 15 时序切分；RL annotator 语义；instance 0.473% 几何 gap-fill 不影响语义；与几何 fallback 一致 99.986%）。
- **held-out test 640×480**：PyTorch **mIoU 0.9385 / pixel acc 97.88%**；host OpenCV 4.10 C++ DNN 复算 **mIoU 0.9358**（argmax 与 PyTorch 一致 99.08%）；模型 meta ORT 复算 0.9372 / 97.86%。**同场景后续帧、偏乐观；不代表真实仓库/新视角**；无真实照片、无跨场景、无 cam1、无增强；**无 Android 真机 mAP/精度评测**（本页仅显示本机预测，未在机内对 GT 打分；上述分数是 host held-out 指标）。
- 非检测/实例模型（derived instance mAP 0.422 仅补充）；非 live 检测；非建图语义；**不用于导航安全**；**不把 v4 42,025V overlay 套到本页/on-device/导入网格**。on-device mesh 语义着色（第 2 项 optional）**未做**：仅 2D 像素分割；如需 mesh 类标签须另做关键帧投影+多视图投票（未做）。
- host 对比：COCO-320 零样本 0 检测（mIoU 0.012）；OIV7-416 60 框 → mIoU 0.0869；微调 UNet 0.9385 → 证明微调有效，但仅合成域。

## 3. ② 近场安全 ESDF（内置 DEMO，真实相机起点）
- 入口：Dense 页「**近场安全 ESDF（内置 DEMO）· 相机起点 / 安全子区 / v3 不安全对比**」+ 三按钮（`v60-05-dense-nearfield-entries.png`）：
  1. **安全子区（S0）** → `dense_nav_nearfield/nearfield_scene_safe_subarea.json`（`v60-07`）
  2. **相机起点（拒绝）** → `nearfield_scene_camera_start_refused.json`（`v60-06`）
  3. **v3 不安全对比** → `nearfield_scene_camera_v3_unsafe.json`（`v60-08`）
- 复用 `SpatialMapActivity`（`EXTRA_DENSE_NAV=true` + `EXTRA_DENSE_NAV_ASSET`）直接 `SpatialGridView.setData(scene,scene)`；实测三场景均 `SPATIAL_DENSE_NAV_DEMO loaded asset=… cols=94 rows=89`；不读实时相机/不重算 ESDF/不驱动设备。
- **实际场景数据（来自 JSON 的 current_path 字段；API35 实测显示）**：
  - 网格 **94×89**（共 8,366 cells；occupancy：**3,143 unknown / 1,945 free / 3,278 occupied**）；`cell_units=0.5`（VO unit），`cell_m=0.07985`，`relative_fallback=true → metric=false`，`metric_anchored=true`（GT 锚定仅元数据/离线说明）。
  - **安全子区**：start **S0 [35,22]**（距相机 1.615 m 的最近已观测安全块）→ goal [93,64]；`reached=true`，**64 cells / 6.2547 m / min clearance 0.3388 m / unknown 0.0**，planner `esdf`。页面原文：`仅已观测安全子区演示：路线从 S0 [35,22]（距相机 1.615 m 的最近安全块）→ [93,64]；64 cells / 6.2547 m / 最小间隙 0.3388 m / unknown 0。` + `相机悬在托盘/金属格栅上方；原始相机起点 clearance 0.113 m < 0.30 m，不能从相机起点安全规划；S0 不是相机起点。重力/米制来自 EuRoC GT 锚定，仅离线演示、非自动米制；静态 2D；不读实时相机/不驱动设备。`（**没有**把 S0 称作相机起点；截图 `v60-07` 可见 64-cell 黄色路径与起点/终点）。
  - **相机起点拒绝**：start **CAM [32,2]**，goal [35,22]，**`reached=false`、无 path_cells**；`start_not_passable`（clearance **0.113 m < 机器人半径 0.30 m**；相机悬在托盘/金属格栅上方，近场被障碍包围）。页面不画路线，橙红文案：`相机起点不能安全规划：相机 cell [32,2] clearance 0.113 m < 机器人半径 0.30 m → start_not_passable；无安全路径（reached=false），不画路线。`（`v60-06`：可见 CAM/S0 标记与无障碍包围的 occupancy，**无路径**）。
  - **v3 不安全对比**：`v3_unknown_allowed`，start [32,2] → [35,22]；`reached=true`，**32 cells / 2.9386 m / min clearance 0.0799 m / unknown 3.12%（1 个 unknown cell）**；页面标红 **⚠ UNSAFE 对比（不要当推荐路径）**，写明不满足 0.30 m 安全半径、仅说明严格 ESDF 为何拒绝相机起点、不能用于导航（`v60-08`）。
- **数据一致性注记（如实）**：scene JSON 内 `note` 字段有旧注记（safe 写 6.555 m/0.319 m；v3 写 2.639 m/0.08 m/3.7%），`README_ANDROID_V6.md` 表格写 93×89；但 **scene 实际 `navigation.grid` 为 94×89，`current_path` 与 `nearfield_esdf.json` 的 N1/N2 `paths_summary` 一致：safe 64 cells/6.2547 m/0.3388 m/unknown 0，v3 32 cells/2.9386 m/0.0799 m/3.12%**。本页文案使用 `current_path` 实际字段；未采用旧 note 数字。camera_start 的 clearance 0.113 m/robot r=0.30 m、S0 距离 1.615 m 与 `nearfield_esdf.json` 一致。
- 限制：**内置静态 DEMO**；仅已观测安全子区/真实相机起点的离线结果；重力/米制由 EuRoC GT（up=(-0.0317,-0.9492,-0.3130)，1 VO unit=0.15971 m，Sim3 RMS 1.0 cm）锚定，**仅离线演示、非自动米制**；静态 2D 高度带 [0.20,2.00] m、r=0.30 m；**不读实时相机、不驱动设备、不做 on-device 重算/避障/安全导航**；页面沿用原「开始规划/预设目标/清除目标」按钮（本次未点击、未改；演示仅显示 scene 自带路径，请勿当作真实导航）；R1/R2 场景、点击重规划未展示/未测；不声称安全/实时/米制自主导航。

## 4. ③ mono_vo 2.0.0 可选实验开关（BA / 重定位，默认 OFF）
### 实现
- 复制 mono_vo **2.0.0**；CMake 加 Eigen3 include；features2d 通过既有 libopencv_java4。JNI `nativeCreate(..., preset, slamFlags)`（bit0=BA, bit1=reloc；**0=旧默认路径**）；`slamFlags=1` 用 **light BA w16/e4/i3**；`slamFlags=2` 用**降载 reloc：ORB 600 / 最多试 5 关键帧 / 关键帧库 20 / 每 8 跟踪帧**；`nativeSlamStatsJson` 返回 20 个新统计。
- 更多页两个按钮 **「局部BA（实验）：关」「重定位（实验）：关」**（默认 OFF；prefs `slamv2_local_ba_exp`/`slamv2_reloc_exp`；`v60-09`）；切换即关闭当前引擎、下一帧按新 flags 重建；AppLog `SLAMV2_SWITCH`/`SLAMV2`（engine create、每 15 帧统计、REPLAY_DONE 汇总）；`REPLAY_DONE` 附 BA/reloc 总计；`PERF` 增 `slamBa*`（如启用）；不改 HDR=48/旧字段。
- **默认 OFF 证据**：安装后首次回放 `ENGINE_CREATED … preset=3 slamFlags=0 (ba=0 reloc=0)`，`mono_vo 2.0.0`，无 SLAMV2 帧统计（仅 engine create 事件）。
### API35 A/B（120 帧 EuRoC 回放；动态过滤为关（沿用 v5.1 测试后 prefs），YOLO on；均自动保存→自动 on-device→自动打开 3D；**无 Android GT，不计算/不声称 ATE/RPE**）
| 运行 | flags / 配置 | VO 回放 | 自动 on-device 结果 |
|---|---|---|---|
| 基线（BA 关、reloc 关） | slamFlags=0；mono_vo 2.0.0 旧默认路径 | **120 帧，poses 113，tracking 113，37 KF，map points 780**；elapsed 2333 ms / 51.42 fps；map_20261228_160005 | **V=24,681 / T=41,935 / P=24,681**；ms=6,136（depth 4,302/align 117/TSDF 985/MC 21）；auto-open；= v5.0/v5.1 基线几何（voxel .42583462, inlier .48585845） |
| **BA light ON**（reloc 关） | slamFlags=1；ba=1 w16/e4/i3 | **BA 运行 25 次，总 158.7 ms（≈6.35 ms/次），ba_poses 14，最大 ba_obs 3,463**；poses 113/tracking 113（同基线）；**map points 752**；elapsed 2701 ms / 44.42 fps；map_20261228_160058 | **V=23,941 / T=41,448 / P=23,941**；ms=7,444（depth 5,553/align 105/TSDF 1,031/MC 21）；voxel .41562656；inlier .43492185；auto-open；**几何与基线不同**（BA 改变轨迹→重建） |
| **reloc ON**（BA 关） | slamFlags=2；reloc=1 orb600/try5/db20/every8 | **关键帧库 kf 3→16**；**reloc attempts=0 / success=0**（120 帧回放未出现 LOST；未暴露强制丢帧接口）→ 仅验证关键帧库构建与统计，**重定位尝试/成功路径未触发/未验证**；poses 113/tracking 113；map points 780；elapsed 3011 ms / 39.85 fps；**相对基线 elapsed +29%、on-device +26%（即使 0 次尝试；疑似 16 个关键帧 ORB 提取/统计/切换开销，单次 A/B 有噪声）**；map_20261228_160131 | **V=24,681 / T=41,935 / P=24,681**（与基线完全一致）；ms=7,725；auto-open |
- 日志：`v60-session-slamv2.log` 104 行含 **SLAMV2 24、ONDEVICE 29、SEG 1**；可见 `SLAMV2_SWITCH local_ba ba=true`、`ENGINE_CREATED … slamFlags=1 (ba=1 reloc=0)`、`SLAMV2 frame=44 … runs=8 baMs=41.0 baPoses=14 baObs=3463`、`SLAMV2 REPLAY_DONE baExp=true … baRuns=25 baMs=158.7`；reloc 运行 `ENGINE_CREATED … slamFlags=2 (ba=0 reloc=1)`、`kf=16`、`SLAMV2 REPLAY_DONE … relocAtt=0 relocOk=0 … kfStored=16`。完整 logcat `device-run/v60-logcat-slamv2.txt`。
- **实测结论（不夸大）**：Android 上 BA light 在 120 帧回放中**实际运行**（25 次、158.7 ms）并使 map points/几何发生变化（780→752；24,681→23,941）；tracking/poses 数保持 113/113；回放耗时 2333→2701 ms（+15.8%，单次 A/B、有噪声）。reloc 只验证了关键帧库（16 个）与 0 尝试；**未验证重定位效果/耗时/恢复**。**重要观察**：reloc 仅 enabled（0 次尝试）本次回放 elapsed 2333→3011 ms（**+29%**）、on-device 6,136→7,725 ms（**+26%**）——AVD 上关键帧 ORB/统计/引擎切换成本明显；后续若继续应优先延迟/按需建库（仅跟踪稳定或 LOST 时提取特征）、降低 every/ORB 数，并在有 LOST 场景与真机复测；**本轮不改，默认 OFF 合理**。**无 Android 精度真值，不声称 BA/reloc 改善精度**。
- **host 证据（task-36，非 Android）**：600 帧 heavy BA ATE **146.9→131.9 mm（−10.2%）**、RPE1s 84.1→61.3 mm、TRACKING 556→554、mean_process 11.13→**24.92 ms**；600 帧 light BA ATE 126.4 mm（−13.9%）、RPE 59.3 mm、mean_process 12.29 ms（+1.2 ms）；**全序列 heavy** ATE 1.5466→1.2800 m（−17%）、rotOA 27.6→13.2°、但 TRACKING **3624→3501（−3.3pp）**、resets 3→4、init 37→151、RPE1s 0.229→0.235；**全序列 light** TRACKING 3625（98.5%）、mean_process 13.40 ms，但 **ATE 2.356 m（+52% 更差）**；→ 配置敏感、各有胜负，**默认 OFF**。**强制丢帧 reloc**（EuRoC600 skip 151–160）：TRACKING 540→572/590、resets 3→1、ATE 0.190→0.1247 m、terminal 0.167→0.0335 m；**27 次尝试 15/27 成功**、均值 **101 ms/次**（82–126 ms）、40 关键帧；脆弱（首次成功后仍会 reset、多连续 reloc）；手机已降载但未实测其耗时/成功率。**未实现/未测**：回环/位姿图、地图持久化/多段合并、跨 reset/跨段重定位、自然 LOST 的 reloc、动态 mask×BA、全序列 Android、ORB-SLAM3 复跑；**未达 SLAM 级**（VINS 全序列 ATE 0.252 m/RPE1s 0.0239 m；2.0 BA 1.28 m/0.235 m）→ 不对外宣称 SLAM 级/稳定收益。

## 5. 回归 / 证据
- **A on-device 自动链路**：v6 三次回放（基线/BA/reloc）均自动保存→自动本机重建→**自动打开 3D**；分别 `ondevice_map_20261228_160005`、`…160058`、`…160131`；输出已 pull 到 `ondevice_baseline/`、`ondevice_ba_light/`、`ondevice_reloc/`（xmesh/PLY/meta/result/run）。基线 on-device 几何 24,681/41,935 = v5.0/v5.1 基线；A 主流程/资产未改。
- **旧功能**：v5.1 动态过滤（代码未改；本次回放 prefs 为关）、v4 DEMO 语义 overlay/静态去人（资产/代码未改）、旧稠密路线 scene（未改）、v4.1 极简 UI/日志 ZIP/帮助/导入导出均保留；v6 新页/入口无崩溃、无应用 FATAL/OOM。
- **日志**：API35 导出 ZIP **17,344 B / 10 条目**（`v60-logs-export.zip`：events.log 114 行，SLAMV2 24、SEG 1；sessions ×5；diagnostics/device/crash/README）——导出时**当前活跃 session `session_20261228_155911.log` 未收入 ZIP**（仍缓冲/未 flush），已单独 pull 并附 `device-run/v60-session-slamv2.log`（104 行：SLAMV2 24、ONDEVICE 29、SEG 1；含全部 A/B 记录）；`session_20261228_155337.log`（29 行：SEG 4、NAV 6，v6 首次安装的仓库/近场测试）与 `session_20261228_140117.log`（NAV 2，v5.1 旧路线）在 ZIP/`logs_pulled/` 中；`crash.log`「（无崩溃记录）」；diagnostics 含 on-device 段（重装后进程内 Job 初始 IDLE，与 v5.1 说明一致；完整成功记录以 session/ondevice 输出为准）。
- **截图（15 张，均 1080×2340）**：`v60-01` 更多入口；`v60-02/03/04` 仓库语义三样例（叠加+图例+占比+耗时）；`v60-04b` 仓库语义完整限制/说明；`v60-05` Dense 近场三入口；`v60-06` 相机起点拒绝（无路径）；`v60-07` 安全子区（64-cell 路径）；`v60-08` v3 不安全（红字）；`v60-09` 更多 BA/reloc 默认关；`v60-10` BA 开；`v60-11` reloc 开；`v60-12` reloc 运行后的 auto-viewer；`v60-13` 日志页；`v60-14` 日志导出。
- **旧 artifacts 未改**：v0.2–v4.1 **317/317**、v5.0.0 **76/76**、v5.1.0 **57/57** 均通过；v5.1 arm64/bench APK、v5.0/v4.1/v4.0 APK SHA 未变（见 verification）。

## 6. 未测 / 未做（如实）
- **未测**：API29 v6（仅 v5.0/v5.1 在 API29 测过）；1080×2244 v6；live 相机；物理 Mi 8 SE/任何真机；arm64 release 安装运行（仅 clean 构建+签名/ABI/资产/JNI 校验）。
- **仓库语义**：on-device 预测**未与 GT 逐像素打分**（分数来自 host PyTorch/OpenCV/ORT；Android 仅实测推理/显示/耗时/占比）；仅 3 张同场景 held-out 样例行；未测其他帧/真实仓库/仓库外/跨场景/cam1/不同分辨率；未做 YOLO 检测/实例 mAP、未做 on-device mesh 语义着色/投影投票/去人（**未做**）；长时连续推理/热稳定/内存峰值未测（单次页面 PSS 187,781 kB 为实测）；非 live。
- **近场**：仅 3 个内置 scene 的静态显示；未点击「开始规划/预设目标/清除目标」；未做点击重规划/on-device ESDF；未做 R1/R2/旧 route 切换对比；未做 3D overlay/真实机器人执行；metric/gravity 仅 GT 离线锚定、显示仍 `relative`；scene note/README 的旧数字与 94×89 不一致已如实注记；不保证安全/可达/实时。
- **BA/reloc**：Android 仅 120 帧回放；BA 只测 light（w16/e4/i3），未测 heavy/默认/全序列/自然 LOST；**reloc 尝试/成功路径未触发（120 帧无 LOST；强制丢帧接口不暴露）**，只验证关键帧库构建（16）与 0 尝试；未测 BA×reloc 同开、BA×动态 mask、热稳定、长序列覆盖/漂移；**无 Android ATE/RPE/GT**；未做回环/位姿图/持久化/跨 reset/多段合并/跨段重定位；未达 SLAM 级；切换开关会重建引擎（当前回放/扫描中途切换未做专项测试）。
- 沿用：on-device 结果非米制/灰度/噪声孔洞/非水密；v5.1 的 on-device 删除/停止/重试点击未复测；v4 DEMO 语义仅内置 42,025V（v6 未改）；日志 ZIP 不含当前活跃 session（已单独 pull，如实）；scene.note 与 current_path 的旧/新数值不一致见 §3。
- **API35 测试设备 prefs 状态（本机持久化，非新装默认）**：测试结束时 动态过滤=关（沿用 v5.1 测试后的 prefs）、局部BA=关、重定位=开（A/B 后未切回）；**新装/清数据默认**：动态过滤=开（v5.1 默认）、局部BA=关、重定位=关。基线 slamFlags=0 的验证是在切换开关之前完成的。

## 7. 复现 / 校验
- 构建：`gradle -p xunjing/android -PbenchX86 :app:assembleRelease` → bench 172,380,250 B（最终源码）；`clean :app:assembleRelease` → arm64 1m43s，138,139,166 B。
- 测试：API35 AVD 2048MB；安装 bench（mono_vo 2.0 前 3 次回放均 auto on-device）；仓库语义 3 样例 + 限制滚动；近场三场景；BA/reloc 开关与 3 次回放 A/B；日志导出；on-device 输出/logs pull。
- 验证：`python xunjing/android/scripts/finalize-v6.0-release.py` → `verification.json`/`BUILD_INFO.json`/`SHA256SUMS.txt`。

# mono_vo task-30 报告：动态物体框/mask + reset segment 诊断（API 1.2.0）

**日期：** 2026-12-28　**范围：** `xunjing/slam-research/mono_vo/`（仅写此目录）；**不改** `results/` 旧结果；新产物在 `results_robust/`。
**API：** `xunjing_mono_vo 1.2.0`（在 1.1.0 presets 上新增动态框/mask 重载 + segment 诊断；旧调用 `process(gray,ts)` 逐位不变）。
**Android：** `docs/ANDROID_V5_DYNAMIC_MASK.md`（复制清单、JNI/Java 参考补丁、建议 HDR=48 布局、动态类过滤、dense 分段建议）。
**诚实边界：** 不是 VIO/SLAM（无 IMU/BA/回环/重定位未变）；动态 mask 是可选增强，不是稳定万能解；reset 锚点只是近似诊断，**不可用于精度/跨段融合**。所有数字来自真实运行（`results_robust/`），GT 只用于评测；未伪造。

---

## 0. 结论摘要（先看）

1. **动态框/mask 接口已实现并可集成**：`MonoVoDynamicBox`、`process(gray,ts,boxes)`、`process(gray,ts,mask)`、`monoVoIsDynamicCocoClass()`；特征检测 / KLT / PnP / 三角化 / 两视图初始化全部剔除动态区。**无 mask / 空框 / 空 mask / 旧 `process(gray,ts)` 路径逐位不变**：同二进制重跑 EuRoC 600 帧 no-mask，轨迹 SHA-256 与旧 task-15 完全相同（`b44ccde…`）；Isaac no-mask / 空框 / 旧 task-15 三者轨迹 SHA 相同（`a9ca6043…`）。旧 `results/` 未动。
2. **EuRoC 全序列（3682 帧，182 s）—— person/animal YOLO mask 有实质收益，但代价小**：
   - 基线：TRACKING **3624/3682 (98.4%)**、resets 3、moving 跟踪 98.5%、RPE1s 0.229 m/1.84°、最长段 1083..2855（1773 帧/88.6 s/53.4 m）Sim3 ATE **0.927 m**。
   - mask（person+animal，conf≥0.25，pad 8，571 帧有框）：TRACKING **3600/3682 (97.8%)**、resets 4、moving 跟踪 **97.9%**、**RPE1s 0.169 m/1.50°（−26%/−19%）**、整段跨 reset ATE 1.456 vs 1.547 m；最长段 918..2775（1858 帧/92.8 s/54.9 m）ATE **0.670 m**、terminal 0.121 m、rotOA 5.21°、RPE1s 0.150/0.84°。
   - **同窗口公平对比**（各自 Sim3 对齐）：最长移动窗 F5 1083..2775（1693 帧，51.48 m）：基线 ATE **0.939 m** → mask **0.611 m（−35%）**，terminal 0.610→**0.110 m**，rotOA 15.11→**4.73°**，RPE1s 0.175→**0.122 m**；F4 995..1081（快速段）：88.6→**14.7 mm**；F3 666..993：67.7→**9.8 mm**；F1 4..282：45.2→**35.2 mm**；F7/F8 基本持平；F2 336..394 略差（4.8→5.7 mm）。
   - 代价：TRACKING −24 帧（−0.65 pp）、resets 3→4、lost 18→34、init_restarts 12→8；**长时无 BA 漂移仍很大（最长连续段 0.67 m / ~93 s）**，离 SLAM 级仍远。
3. **EuRoC 前 600 帧——混合、受“早期 reset/重初始化”混淆，不能当稳定净收益**：
   - person25（与全序列同配置）：TRACKING 556→**542（90.3%）**、moving 跟踪 88.3→**84.2%**、resets **2→3**、lost 8→14；整段跨 reset ATE 146.9→**100.8 mm**、RPE1s 84.1→**54.1 mm**；同窗口 W1 31..212 ATE 32.8→**8.8 mm**、W5 4..221 36.0→**8.8 mm**、W8 56..192 20.4→**6.9 mm**、W3 4..282 45.2→**35.2 mm**（coverage 0.94→0.89）；但 W2 214..280 39.2→**49.5 mm** 变差，且首次 reset 从 frame 287 提前到 **frame 25**（新地图从 31 开始）→ 精度改善与“更早重初始化/新地图”混在一起，不能全部归因于 mask。
   - **person35**（更保守，129 帧 mask）：TRACKING 555（≈基线 556）、moving 88.0%、resets 2 —— 覆盖/重置几乎不变；但 W3 ATE 45.2→**65.6 mm**、W1 32.8→**62.5 mm**、W4 41.8→62.8 mm → **无精度收益、略变差**。
   - **all_dynamic25（含车辆类）**：YOLO 把静态蓝色门误检为 `train`（class 6；全序列 661 个 train 框），加车辆 mask 后 600 帧 TRACKING **505/600（84.2%）**、moving 74.3%、resets **6**、lost 25、init_restarts 21 → **明显伤跟踪，不应默认**。
   - **结论**：short 600 帧上不是稳定净收益；**full 3682 帧上 person/animal mask 在长移动段明显改善精度/RPE、覆盖略降**；推荐作为可选开关（仅 person/animal、conf≥0.25、pad 8、无 vehicle 低置信误检、YOLO 异步不阻塞；默认由产品按场景定，host 证据不支持“无脑默认 ON 一定更好”）。
4. **Isaac P0**：真实 YOLO 没有任何 person/animal/vehicle 动态类框（100 帧 0 框；只有 bench/suitcase 等静态类 → 过滤后为空）→ 有/无 mask 轨迹**逐字节相同**（SHA 与旧 task-15 一致），无真实动态可测。
   为验证机制做了**受控合成动态遮挡压力**（把 EuRoC 人物裁剪放大 2.2×≈22.6% 画面、横向移动 5 px/帧贴在 Isaac cam0 上；oracle 框；**合成、非真实 Isaac 动态、非 YOLO 检测**）：无 mask ATE 4.2 mm→**49.9 mm（约 12× 退化）**、rotOA 4.43°、RPE1s 107 mm、TRACKING 72/100；加 mask → ATE **31.5 mm（−37%）**、terminal 43.8→**17.4 mm**、rotOA **2.32°**、RPE1s **64.1 mm**；但 TRACKING 72→**64/100**（init 28→36），仍差于干净 Isaac 4.2 mm（遮挡占 22.6%，mask 只能缓解、不能恢复）。KLT 被 mask 剔除 122 点；mask 平均 73,814 px/帧。
5. **reset / segment 诊断**：已实现 `segment_id`、`segment_start_frame`、`MonoVoPoint3D.segment_id`、近似 `R_old_new/t_old_new`、`resetAnchors()`。锚点=旧段最后一次好位姿；**仅诊断**：实测 gap 5–25 帧，期间 GT 相机实际移动 **0.14–0.43 m / 旋转 3.4–24.8°**；新/旧段尺度比 **0.37–1.38**（单目任意尺度不统一）→ 锚点误差分米/十几度级，**不能用于精度或跨 reset 融合**。Dense 管线请按 `segment_id` 分段重建（详见 §5 / Android 文档）。

---

## 1. 实现（API 1.2.0，向后兼容）

### 1.1 动态框/mask
- 头文件新增：`MonoVoDynamicBox {x1,y1,x2,y2,class_id,score,normalized}`；`monoVoIsDynamicCocoClass(int)`（建议集合：person 0 + animals 14..23；**不含 vehicles 1..8**，原因见 §3 误检）；`MonoVoConfig::dynamic_box_pad_px`（默认 0；host 实验用 8）。
- `process` 新重载：`process(gray, ts, const std::vector<MonoVoDynamicBox>&)`、`process(gray, ts, const cv::Mat& dynamic_mask)`（CV_8UC1 同尺寸，非 0=动态）；空 vector/空 Mat 等价旧路径。错误输入 → `state=ERROR` + `message`（不抛）。
- 生效位置：① `goodFeaturesToTrack` mask 置 0（初始化参考/补点/init 重启）；② KLT 幸存点若当前帧在动态区 → 丢弃（`klt_rejected_dynamic`）；③ 因此不参与 PnP、锚帧三角化、两视图初始化；④ 不主动删除已入库 3D 点（其轨迹被丢后不再使用）。坐标：boxes/mask 在**原始输入图像**系；D 非空时把 raw mask 按 `mapx/mapy` nearest 重采样到去畸变几何帧再屏蔽。
- 统计新增：`dynamic_mask_applied / dynamic_boxes_used / dynamic_mask_px / klt_rejected_dynamic / dynamic_mask_ms`。
- 引擎不按 class 过滤：调用方只传动态类。Android 侧注意 `MonoYolo.Detection.classId` 是 OIV7 canonical id，**不要**直接传给 COCO helper；按 `labelEn`（person/animal）或 `provider==0 && providerClassId` 过滤（见 Android 文档）。
- 新增 API 1.2.0，旧 1.1.0 调用源码兼容；`monoVoVersion()` 1.2.0。

### 1.2 reset/segment
- `MonoVoOutput`：`segment_id`（0 起，每次自动 reset +1；手动 `reset()` 归 0）、`segment_start_frame`（当前段初始化参考帧，init restart 会更新）、`approx_anchor_valid`、`R_old_new[9]`/`t_old_new[3]`。
- `MonoVoPoint3D.segment_id`；`MonoVoResetAnchor` + `resetAnchors()` 历史（from/to segment、reset_frame、origin_frame、last_good_frame、gap_frames、R_old_new、t_old_new、approximate=true）。
- 自动 reset：创建 anchor（`T_old_new = 旧段 last good T_wc`，`origin_frame` 初=reset 帧；init 重启后更新为实际参考帧、gap=origin−last_good）、`segment_id++`、清图重初始化。`R_old_new/t_old_new` = 新段相机坐标 → 旧段世界的**近似**变换。
- CLI 写出 `reset_anchors.json`；`frames.csv` 追加 `segment_id,segment_start_frame,approx_anchor_valid,dynamic_mask_applied,dynamic_boxes_used,dynamic_mask_px,klt_rejected_dynamic,dynamic_mask_ms`；`mono_vo_run.json` 增 `segments_total/reset_anchors_file/dynamic_mask{…}`；`calib_used.json` 不变。
- host 评估脚本 `evaluate_mono_vo.py` 未改；新增 `analyze_dynamic_and_anchors.py`、`compare_common_windows.py`、`compare_full_common_windows.py`、`summarize_robustness.py`、`gen_dynamic_boxes.py`、`run_dynamic_euroc600.sh`、`make_isaac_dynamic_stress.py`、`run_isaac_dynamic_stress.sh`。
- **未做**：重定位/回环/BA（仍无）；跨 reset 精度级拼接（明确不可靠）；Android 端实测（android-build 集成后测）。

---

## 2. YOLO 检测统计（host，真实模型；非 GT）

`semantic_mvp/build/yolo_cli predict`，**YOLOv8n-320 ONNX**（COCO-80，host 4.10），raw_conf=0.20、IoU=0.45，后处理按分数/类别过滤；图像为原始 EuRoC 752×480 / Isaac 640×480；无 GT 参与。

| 数据 | 帧数 | raw dets | person+animal ≥0.25 | person+animal ≥0.35 | all_dynamic(含车辆) ≥0.25 |
|---|---:|---:|---|---|---|
| EuRoC MH01 前 600 帧 | 600 | — | **220 框 / 210 帧**（35.0% 帧） | 130 框 / 129 帧（21.5%） | 436 框 / 359 帧（59.8%） |
| EuRoC MH01 全序列 | 3682 | 3107 | **655 框 / 571 帧**（15.5%）；person 639 + 动物 16 | 350 框 / 331 帧 | 1545 框 / 1267 帧（34.4%）；含 **train 602、motorcycle 200** 等 |
| Isaac P0 100 帧 | 100 | — | **0 框 / 0 帧** | 0 / 0 | 0 / 0（YOLO 只检到 bench/suitcase 等静态类；过滤后空） |

- 全序列 raw class 高频：person 907、**train 661**、motorcycle 320、bench 244、chair 206、suitcase 103… → `train`/`motorcycle` 主要是工业场景误检（例如静态蓝色门被当 train，score≈0.34、框 302..728×8..172）；**默认只取 person+animals** 是实测得到的。
- host YOLO 单帧 ~24–42 ms（CPU，320）；mask 构建均值 **0.27–0.30 ms/帧**（被 mask 帧），非瓶颈。

---

## 3. EuRoC MH01 前 600 帧：有/无 mask

所有变体用同一 `monoVoPresetEuroc`；仅 `--dynamic-boxes-file`/`--dynamic-pad` 不同。`results_robust/euroc_600_*`。旧基线在 `results/euroc_mh01_mono` 未改；这里 `euroc_600_nomask` 是同二进制重跑，轨迹 SHA 与旧基线相同。

### 3.1 总表

| 变体 | TRACKING | moving 跟踪率¹ | resets | lost | init restarts | masked 帧 / 框 | KLT 剔除 | 平均 mask px / ms | 整段 ATE² | 整段 RPE1s | terminal | rotOA |
|---|---:|---:|---:|---:|---:|---|---:|---|---:|---|---:|---:|
| **baseline（无 mask）** | 556/600（92.7%） | 302/342 = **88.3%** | 2 | 8 | 12 | 0 / 0 | 0 | — | 146.9 mm | 84.1 mm / 3.78° | 98.4 mm | 12.22° |
| **person25_pad8** | **542/600（90.3%）** | 288/342 = **84.2%** | **3** | 14 | 8 | 210 / 220 | 1765（8.4/帧） | 24,406 px / 0.283 ms | **100.8 mm** | **54.1 mm / 3.67°** | **49.4 mm** | 12.42° |
| **person35_pad8** | 555/600（92.5%） | 301/342 = **88.0%** | 2 | 9 | 12 | 129 / 130 | 582（4.5/帧） | 21,394 px / 0.285 ms | 133.2 mm | 86.3 mm / 4.17° | 116.6 mm | 13.83° |
| **all_dynamic25_pad8**（含车辆） | **505/600（84.2%）** | 254/342 = **74.3%** | **6** | 25 | 21 | 359 / 436 | 4118（11.5/帧） | 74,439 px / 0.295 ms | 71.4 mm³ | 81.9 mm / 3.53° | 19.0 mm | 10.90° |

¹ moving/static 按 GT 运动剖面（`results/euroc_mh01_motion_profile.json` static_intervals；600 帧内 moving 342、static 258；static 区间为 GT 相机基本静止，含约 frames 395..599）。
² 整段跨 reset（世界/尺度重置）仅参考；alldyn 3 resets=6，整段 ATE 被多次 reset 影响，**不能当精度排名**。³ 同左。
- mask 平均面积：person25 24,406/360,960=**6.8%**；person35 5.9%；alldyn 20.6%。KLT 剔除总量：person25 1765、person35 582、alldyn 4118。
- 整段 mean process：15.94 / 10.60 / 10.77 / 9.81 ms（运行波动大，仅参考；mask 自身 0.28 ms）。

### 3.2 相同窗口（公平对比；每窗各自 Sim3 对齐；`results_robust/common_windows_euroc600.json`）

| 窗口（帧） | 内容 | baseline | person25 | person35 | all_dynamic25 |
|---|---|---:|---:|---:|---:|
| W1 31..212（182 帧, 9.05 s, GT 3.20 m） | 移动 | 32.8 mm (cov 1.00) | **8.8 mm** (1.00) | 62.5 mm (1.00) | 39.1 mm (0.92) |
| W2 214..280（67 帧, 3.3 s, GT 1.27 m） | 移动 | 39.2 mm (1.00) | 49.5 mm (1.00) | 50.1 mm (0.98) | 48.6 mm (0.84) |
| W3 4..282（279 帧, 13.0 s, GT 4.82 m） | 移动（含 reset 前） | 45.2 mm (0.94) | **35.2 mm** (0.89) | 65.6 mm (0.93) | 48.1 mm (0.83) |
| W4 31..280（250 帧, 12.0 s, GT 4.49 m） | 移动 | 41.8 mm (1.00) | **35.2 mm** (1.00) | 62.8 mm (1.00) | 45.7 mm (0.90) |
| W5 4..221（218 帧, 10.9 s, GT 3.64 m） | 移动 | 36.0 mm (0.92) | **8.8 mm** (0.87) | 64.6 mm (0.92) | 42.5 mm (0.84) |
| W6 223..282（60 帧, 3.0 s, GT 1.14 m） | 移动 | 38.4 mm (1.00) | 51.4 mm (0.97) | 42.4 mm (1.00) | 34.8 mm (0.78) |
| W7 336..394（59 帧, 3.0 s, GT 1.06 m） | 移动（静止尾段前） | 4.8 mm (1.00) | 5.7 mm (0.98) | 4.8 mm (1.00) | 54.9 mm (0.90) |
| W8 56..192（137 帧, 6.8 s, GT 2.30 m） | 移动 | 20.4 mm (1.00) | **6.9 mm** (1.00) | 53.8 mm (1.00) | 21.3 mm (1.00) |

- W3（4..282）的 RPE1s：baseline 59.1 mm/1.64°；person25 **34.8 mm/1.32°**；person35 72.6 mm/1.04°；alldyn 49.4 mm/4.78°。W4：41.8 mm→35.2 mm（person25）。
- **解读**：person25 在 W1/W5/W8 明显更低 ATE，与“首次 reset 提前到 frame 25、地图从 31 重建”同时发生 → **不能把改善全部归因于动态剔除**。person35 无覆盖/reset 差异（最干净的对照）**没有收益、多数窗口更差**；因此 600 帧上不能声称 mask 有稳定精度收益。alldyn 的 W7（54.9 mm）与其他窗口不稳，且覆盖/跟踪明显变差（含车辆误检），符合“误 mask 静态结构 → 伤跟踪”的预期。
- moving 跟踪率：baseline 88.3% → person25 84.2%（−4.1 pp）→ person35 88.0%（≈）→ alldyn 74.3%（−14.0 pp）。static 段所有变体 ~98.5%。

---

## 4. EuRoC MH01 全序列（3682 帧，182 s）：baseline vs person/animal mask

mask 配置：`person_animal_conf0.25`（655 框/571 帧）、`--dynamic-pad 8`；其余 preset 相同。基线=`results/euroc_mh01_mono_full`（task-15，未改）；mask=`results_robust/euroc_full_mask_person25_pad8`。

### 4.1 总体

| 指标 | baseline（无 mask） | mask person25_pad8 | 变化 |
|---|---:|---:|---|
| TRACKING | 3624/3682（98.42%） | **3600/3682（97.77%）** | −24 帧（−0.65 pp） |
| 首次 TRACKING | frame 4 | frame 4 | 同 |
| resets | 3 | **4** | +1 |
| LOST | 18 | 34 | +16 |
| init_restarts / total init | 12 / 37 | 8 / 44 | −4 / +7 |
| moving 跟踪率（3074 移动帧） | 3029 = **98.54%** | 3009 = **97.89%** | −0.65 pp |
| static 跟踪率（608 静止帧） | 595 = 97.9% | 591 = 97.2% | −0.7 pp |
| matched / coverage | 3592 / 99.1% | 3569 / 99.1% | — |
| **整段 Sim3 ATE**（跨 3/4 reset，仅参考） | 1.5466 m | **1.4558 m** | −5.9% |
| **整段 RPE1s** | 0.2294 m / 1.841° | **0.1688 m / 1.498°** | **−26% / −19%** |
| 整段 rotOA | 27.57° | **16.41°** | −40% |
| terminal | 4.400 m | 4.297 m | ~ |
| mean process / wall | 13.5 ms / 164.0 s | 11.7 ms / 243.6 s | 计时波动大，仅参考 |
| 地图 | 峰值 24.3k / 均值 10.9k | 峰值 25.6k / 均值 11.5k | 相近 |
| mask 统计 | — | 571 帧、655 框、KLT 剔除 **7090** 点；mask 27,377 px（**7.6%** 画面）/0.272 ms | — |

### 4.2 同窗口公平对比（`results_robust/common_windows_euroc_full.json`）

每窗各自 Sim3 对齐；`n/window` 为匹配帧数/窗口帧数。

| 窗口（帧） | baseline ATE / terminal / rotOA / RPE1s | mask ATE / terminal / rotOA / RPE1s | 评价 |
|---|---|---|---:|
| F1 4..282（279；GT 4.82 m） | 45.2 mm / 179 mm / 1.31° / 59.1 mm/1.64° (cov 0.94) | **35.2 mm** / 142 mm / 1.60° / **34.8 mm/1.32°** (cov 0.89) | 位置/RPE 改善，覆盖略低，姿态略差 |
| F2 336..394（59；1.06 m） | **4.8 mm** / 3.1 mm / 0.54° / 8.3 mm/0.75° | 5.7 mm / 4.1 mm / 0.85° / 11.1 mm/0.99° | 略差（短期） |
| F3 666..993（328；1.19 m，含静止 666..896） | 67.7 mm / 160 mm / 2.70° / 109.3 mm/1.59° | **9.8 mm** / 25 mm / **1.22°** / **15.0 mm/0.44°** | 大幅改善（但该窗静止主导） |
| F4 995..1081（87；2.35 m，快速） | 88.6 mm / 138 mm / 8.34° / 278.5 mm/3.13° | **14.7 mm** / **6.6 mm** / **0.41°** / **25.5 mm/0.24°** | **大幅改善**（−83%/−95%/−95%/−91%） |
| **F5 1083..2775（1693；GT 51.48 m，长移动）** | **938.8 mm** / 610 mm / 15.11° / 175.3 mm/1.36° | **611.0 mm** / **110 mm** / **4.73°** / **122.1 mm/0.87°** | **−35% ATE / −82% terminal / −69% rotOA / −30% RPE** |
| F6 1083..2855（1773；53.36 m，长移动） | 926.9 mm / 686 mm / 15.32° / 178.5 mm/1.33° | **603.6 mm** / 616 mm / **4.77°** / **126.2 mm/0.86°** | 末端与基线同量级；整体改善 |
| F7 2931..3567（637；13.36 m） | 71.7 mm / 281 mm / 1.04° / 37.9 mm/0.23° | 69.7 mm / 335 mm / 1.20° / 40.2 mm/0.27° | 基本持平，terminal 略差 |
| F8 3569..3661（93；1.27 m） | **8.3 mm** / 13 mm / 0.31° / 18.0 mm/0.22° | 8.5 mm / 12 mm / 0.95° / 21.5 mm/0.39° | ATE/terminal 持平，姿态略差 |

**解读（诚实）**：
- **全序列上 person/animal mask 有实质收益**：长移动窗 F5 ATE −35%、terminal −82%、姿态 −69%、RPE −30%；快速段 F4 ATE −83%；整段 RPE1s −26%。这是本次最正面的证据。机理：剔除人物/动物上的动态特征，减少对 PnP/路标/尺度的系统偏差（尤其长时漂移段）。
- **代价/不足**：TRACKING −0.65 pp、resets +1、lost +16；F2 与 F7 末端略差；最长连续段仍漂移到 **0.61 m / 51.5 m 路径**（全段 0.67 m / 54.9 m）——无 BA/回环的纯单目漂移远未解决；仍远差于 VINS-Fusion（全序列 ATE 0.252 m、RPE1s 2.4 cm/0.46°）。
- **与 600 帧结果的关系**：600 帧内首次 reset 提前 + 只覆盖到 frame 599（含 19.8–30 s 静止尾段），使 person25 的收益混合/被重置削弱；全序列有更长的移动段，mask 的收益更稳定体现。两者都报，不挑好的。
- 静态尾段（GT 约 frames 395..896 静止 25 s；600 帧内 395..599）跟踪率 ~98%，低 ATE 不算移动精度；已按 GT 运动剖面标注。

---

## 5. Isaac P0：真实 YOLO 动态类 0 框 + 受控合成动态遮挡压力

- **真实 Isaac P0（100 帧）**：YOLO 只检出 bench/suitcase 等静态类，person/animal/vehicle **0 框**（`results_robust/yolo_isaac100`）。无框 / 空 CSV / 旧 task-15 三次轨迹 **SHA 全同**（`a9ca6043…`）→ Isaac P0 无真实动态可量化，有/无 mask 行为相同（符合预期）。
- **受控合成压力**（`scripts/make_isaac_dynamic_stress.py`；**合成、oracle 框、非真实 Isaac 动态、非 YOLO 输出**）：把 EuRoC 帧 0 左侧人物裁剪放大 **2.2×（191×363 px，22.6% 画面）**，逐帧横向移动 5 px/帧覆盖在 Isaac cam0 上；框=粘贴矩形（pad 4 传入）；同一批叠加帧分别 no-mask / mask 运行；与干净 Isaac（task-15：64/100、first 36、ATE 4.2 mm）对照。

| 变体（Isaac 100 帧，合成压力） | TRACKING | first TRACK | ATE | terminal | rotOA | RPE1s | 备注 |
|---|---:|---:|---:|---:|---:|---|---|
| 干净 Isaac（task-15，无叠加） | 64/100 | 36 | **4.2 mm** | 1.0 mm | 0.42° | 12.0 mm/0.19° | 参照 |
| 叠加动态人物，**无 mask** | 72/100 | 28 | **49.9 mm** | 43.8 mm | 4.43° | 107.1 mm/1.99° | 相比干净 **ATE ×12**（动态物伤害明显） |
| 叠加动态人物，**oracle box mask**（pad 4） | 64/100 | 36 | **31.5 mm**（−37%） | **17.4 mm**（−60%） | **2.32°**（−48%） | **64.1 mm/1.24°**（−40%） | 覆盖少 8 帧；仍差于干净 4.2 mm |

- mask 运行：100/100 帧有 mask；KLT 剔除 122 点；平均 mask 73,814 px（=22.6% 画面）；mask 耗时未单列（<1ms 量级）。
- 解读：**动态物足以让纯单目 VO 的 ATE 从 4 mm 量级恶化到 50 mm 量级；动态 mask 明显缓解（ATE −37%、terminal −60%、姿态 −48%），但遮挡过大时不能恢复到干净水平，且会减少有效特征/覆盖**。该压力是合成+oracle，不代表真实 YOLO 精度或真实 Isaac 动态；真实场景的 mask 效果取决于检测召回/误检/遮挡面积。

---

## 6. reset / segment 诊断（实测误差与建议）

### 6.1 已实现字段
`segment_id`（0 起，每次自动 reset +1；手动 reset 归0）、`segment_start_frame`（当前段初始化参考帧，init 重启会变）、`MonoVoPoint3D.segment_id`、`resetAnchors()`（每次自动 reset：from/to、reset_frame、**origin_frame**、last_good_frame、**gap_frames = origin − last_good**、`R_old_new/t_old_new`、`approximate=true`）；`frames.csv`/`reset_anchors.json`/`mono_vo_run.json` 均记录。

### 6.2 近似锚点假设误差（GT 只做评测；`analysis_euroc600.json` / `analysis_euroc_full_mask.json`）
锚点定义 `T_old_new = 旧段 last_good T_wc`，即假设新段世界原点帧（`origin_frame`）的相机 = 旧段 `last_good_frame` 相机。实际 EuRoC：

| 运行 / anchor | reset@frame | origin_frame | last_good | gap | GT 期间位移 / 旋转 | 旧段尺度 (m/unit) | 位移（旧世界 unit） | new/old 尺度比 |
|---|---:|---:|---:|---:|---|---:|---:|---:|
| baseline 600: 0→1 | 287 | 289 | 282 | 7 | **0.190 m / 15.77°** | 0.1217 | 1.56 | 1.186 |
| baseline 600: 1→2 | 309 | 326 | 304 | 22 | **0.255 m / 7.33°** | 0.1443 | 1.77 | 1.381 |
| person25 600: 0→1 | 25 | 25 | 20 | 5 | 0.136 m / 3.39° | （旧段仅 4 帧→无可靠尺度） | — | — |
| person25 600: 1→2 | 285 | 289 | 280 | 9 | 0.234 m / 20.02° | 0.1630 | 1.44 | 0.886 |
| person25 600: 2→3 | 309 | 326 | 304 | 22 | 0.255 m / 7.33° | 0.1443 | 1.77 | 1.372 |
| person35 600: 0→1 | 287 | 289 | 282 | 7 | 0.190 m / 15.77° | 0.1098 | 1.73 | 1.315 |
| person35 600: 1→2 | 309 | 326 | 304 | 22 | 0.255 m / 7.33° | 0.1443 | 1.77 | 1.379 |
| alldyn25 600（6 次） | 22,47,267,285,306,351 | 22,47,269,297,326,351 | 17,42,262,280,301,346 | 5,5,7,17,25,5 | 0.02–0.43 m / 0.6–24.8° | 0.07–0.19（部分缺） | 0.85–1.57（有尺度者） | 0.37–1.06 |
| full mask person25（4 次） | 25,285,309,3666 | 25,289,326,3666 | 20,280,304,3661 | 5,9,22,5 | 0.136/3.39°, 0.234/20.02°, 0.255/7.33°, ~0/0° | 0.163/0.144/… | — | 0.886, 1.372 |

- **gap 5–25 帧（0.25–1.25 s）内 GT 相机实际移动 0.14–0.43 m、旋转 3.4–24.8°**（视 reset 前失跟/重初始化时长；reset309→origin326 达 22 帧）→ “相机静止”近似误差是分米/十几度级。
- 新段尺度任意且与旧段不同（new/old **0.37–1.38**）→ 纯刚性锚点不做尺度对齐，跨段融合会系统性缩放；部分 anchor 旧段太短连尺度都没有。
- 因此：**`R_old_new/t_old_new` 仅诊断/粗示意，不能用于精度、不能用于回填/合并轨迹、不是回环**。要跨段一致，需要重定位或回环/位姿图（未实现）。
- **Dense 建议**：按 `segment_id` 分 submap（段内一致），`segment_id` 变化 → flush 旧 submap + 从新段首个 TRACKING 关键帧重开；keyframes/map 存 `segment_id`；不要跨段共享体素；UI 如要连线，只用近似锚点作“示意”并显著标注近似/非闭环。`resetAnchors()` 写入会话诊断 JSON。
- **segment 数示例**：全序列 baseline 3 resets → 4 world segments；full mask 4 resets → 5 segments（reset 25/285/309/3666）；600 baseline 2→3；person25 3→4。

---

## 7. 建议（给 Android v5 / 产品）

1. **接口**：按 `docs/ANDROID_V5_DYNAMIC_MASK.md` 集成；`nativeProcessWithBoxes` + HDR=48 扩展 + `nativeResetAnchorsJson`；动态框仅传 **person/animal**（`labelEn` 过滤或 `provider==0 && monoVoIsDynamicCocoClass(providerClassId)`）；**不要传 vehicle 低置信/误检**；`dynamic_box_pad_px=8`；YOLO 异步过期（>~300 ms）或未就绪时传空 → 旧路径；不让 VO 等 YOLO。
2. **默认值建议**：v5 提供用户开关（可在设置里默认 OFF，或仅对“高置信 person/animal”默认 ON 并在 UI/日志标注）——host 证据：全序列 182 s 长时 mask 有收益（RPE1s −26%、长移动窗 ATE −35%），但 600 帧短序列/早期 reset 情形不保证，且覆盖/resets 有代价。**建议先以开关+日志方式上线，按用户场景/实测再定默认。**
3. **dense/地图**：必须按 `segment_id` 分段（否则跨 reset 融合必错）；近似锚点仅显示用；保存每段/每关键帧 `segment_id`、`segment_start_frame`。
4. **后续（若要继续提升）**：关键帧局部 BA/滑窗（针对 0.61 m long-segment 漂移）、地图剪枝、回环/位姿图、轻量重定位（描述子或旧地图匹配，替代近似锚点）、动态 mask 与 BA 联合（剔除动态观测后再优化）、YOLO 时序确认（多帧/跟踪）降低误检、Android 实测动态框延迟/耗时。

---

## 8. 限制（诚实）

### 7.1 （c）轻量局部 BA / 重定位：未做，以及离 SLAM 级的差距

- 时间盒内**未实现/未尝试**局部 BA、关键帧优化、滑窗边缘化、回环或重定位（未做半成品伪装成结果）。原因：优先 (a) 动态 mask 接口+实测+Android 集成说明 与 (b) segment 诊断；且已有 88.6 s 长连续段漂移 0.93 m 的教训说明，简单修补对长漂收益有限。
- 量化当前与 SLAM/VINS 级的差距（全序列 182 s）：本 VO（无 mask / person mask）整段 RPE1s **0.229 / 0.169 m**、1.84°/1.50°；长移动同窗 F5 ATE **0.939 / 0.611 m**（51.5 m 路径）；resets 3/4、LOST 18/34；无回环/重定位。对照 VINS-Fusion（紧耦合 stereo+IMU VIO，全序列）：ATE **0.252 m**、RPE1s **0.0239 m/0.464°**、无发散、覆盖 99.94%。→ 本 VO 即使加 mask 仍差：长段 ATE 约 **2.4×**、RPE1s 平移约 **7×**、RPE1s 旋转约 **3.2×**；且 VINS 有 IMU/滑窗优化而本引擎两者皆无。
- 结论：动态 mask 只减少“输入里的动态偏差”，并不解决“没有联合优化/回环/重定位”的根本差距；要接近 SLAM 级，需要关键帧局部 BA、回环/位姿图、重定位（替代近似锚点），或引入 IMU 做 VIO（参考 task-11 特征重投影路线与 euroc_eval VINS 基线）。**当前定位：可用、可集成的纯单目 VO 原型 + 可选动态 mask + 分段诊断，非 SLAM 级系统。**

## 8. 限制（诚实）

1. 动态 mask 仅几何剔除：不做动态物体建模/跟踪；YOLO 漏检/误检直接决定效果；boxes 过期/坐标错位会误 mask；不自动判断动态类（调用方过滤）。
2. 600 帧结果混合；person25 的改善与早期 reset/重初始化混淆；person35 无收益；alldyn 误检伤跟踪；不能用单段/整段跨 reset ATE 做简单排名。全序列结果更支持 mask 有收益，但覆盖略降、resets +1，长漂仍大。
3. Isaac 真实数据无动态类（YOLO 0 框）→ 无真实动态收益可测；合成压力为 oracle 框/合成叠加/非 YOLO，仅机制验证，不能当真实效果。
4. reset 锚点近似不可靠（gap 期间分米/十几度运动 + 尺度比 0.37–1.38）；**未实现重定位/回环/BA**；不能做精度级跨段对齐。
5. 仅 host OpenCV 4.2；YOLO 为 host semantic_mvp YOLOv8n-320（host OpenCV 4.10 DNN）；Android 端 MonoYolo 模型/阈值/类别体系不同（OIV7 混合），**Android 实测由 android-build 完成**；结果可能不同。
6. mask 额外耗时：host 0.27–0.30 ms/帧（不含 YOLO）；YOLO 仍应异步；全序列 mask 运行 wall 243.6 s vs baseline 164.0 s（process mean 反而 11.7 vs 13.5 ms；wall 受系统负载/IO 波动影响，不能据此判断变慢）。
7. 旧 task-15 结果未改；新结果在 `results_robust/`。`results_robust/` 中很多为 sweep/诊断产物，报告只引用关键项。

---

## 9. 产物与复现

**代码/文档**：`include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`、`tools/mono_vo_cli.cpp`（API 1.2.0）；`docs/ANDROID_V5_DYNAMIC_MASK.md`；`README.md`（增补）；本报告。
**脚本**：`scripts/gen_dynamic_boxes.py`、`run_dynamic_euroc600.sh`、`analyze_dynamic_and_anchors.py`、`compare_common_windows.py`、`compare_full_common_windows.py`、`make_isaac_dynamic_stress.py`、`run_isaac_dynamic_stress.sh`、`summarize_robustness.py`；原 task-15 脚本保留。
**结果（`results_robust/`）**：
- YOLO：`yolo_euroc600/`、`yolo_isaac100/`、`yolo_euroc_full/`（`yolo_raw_detections.json`、`yolo_boxes_person_animal_conf{0.25,0.35}.csv`、`yolo_boxes_all_dynamic_conf*.csv`、`yolo_summary.json`、`_yolo_batches/`）。
- EuRoC 600：`euroc_600_nomask/`、`euroc_600_mask_person25_pad8/`、`euroc_600_mask_person35_pad8/`、`euroc_600_mask_alldyn25_pad8/`（trajectory/frames/metrics/mono_vo_run/calib/reset_anchors/logs）。
- EuRoC 全序列：`euroc_full_mask_person25_pad8/`（+ `analysis_euroc_full_mask.json`；baseline 在 `results/euroc_mh01_mono_full` 未改）。
- Isaac：`isaac_100_nomask/`、`isaac_100_maskempty/`、`isaac_dynstress/`（叠加帧）、`isaac_dynstress_nomask/`、`isaac_dynstress_mask/`、`isaac_dynstress_boxes.csv`、`isaac_dynstress_meta.json`。
- 汇总：`summary_robustness.json`、`analysis_euroc600.json`、`common_windows_euroc600.json`、`common_windows_euroc_full.json`、`analysis_euroc_full_mask.json`、`dynamic_euroc600.log`、`isaac_dynamic_stress.log`、`common_windows_*_log.txt`、`summarize_robustness_log.txt`。
- **旧 `results/`（task-15）未改**；`results_robust/euroc_600_nomask` 与旧轨迹 SHA 相同（`b44ccde…`）。

**复现**（WSL `Codex-Calib-Noetic-20261109`）：
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1
# YOLO 框
python3 scripts/gen_dynamic_boxes.py --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out-dir results_robust/yolo_euroc600 --max-frames 600
python3 scripts/gen_dynamic_boxes.py --dataset isaac --data-root ../isaac_sim/out/warehouse_smoke_01 --out-dir results_robust/yolo_isaac100 --max-frames 100
# EuRoC 600 四变体 + 分析
bash scripts/run_dynamic_euroc600.sh
python3 scripts/analyze_dynamic_and_anchors.py
python3 scripts/compare_common_windows.py
# 全序列 mask（YOLO full + 运行 + 评测；~5–6 分钟）
python3 scripts/gen_dynamic_boxes.py --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out-dir results_robust/yolo_euroc_full --max-frames 0 --batch 100
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --out results_robust/euroc_full_mask_person25_pad8 --max-frames 0 --dynamic-boxes-file results_robust/yolo_euroc_full/yolo_boxes_person_animal_conf0.25.csv --dynamic-pad 8
python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --traj results_robust/euroc_full_mask_person25_pad8/trajectory_tum.txt --run results_robust/euroc_full_mask_person25_pad8/mono_vo_run.json --frames results_robust/euroc_full_mask_person25_pad8/frames.csv --out results_robust/euroc_full_mask_person25_pad8/metrics.json
python3 scripts/compare_full_common_windows.py
# Isaac 合成压力
bash scripts/run_isaac_dynamic_stress.sh
python3 scripts/summarize_robustness.py
```
（YOLO 模型/许可：`semantic_mvp/models/yolov8n-320.onnx`，AGPL-3.0；host-only 动态框生成；Android 端用其自带 `MonoYolo`。无网络依赖；引擎本身无 IMU、无文件 IO、无 GT。）

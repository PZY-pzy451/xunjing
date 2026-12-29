# 寻径 · 单目 SLAM v5.1.0 — B/C 集成（动态过滤 + 稠密语义 overlay + 稠密 ESDF 路线演示）

> **版本 5.1.0 / versionCode 14**（基于 v5.0.0 / code13；**A 阶段 on-device 全自动稠密流程/资产保留不动**，v4.1 易用 UI/日志/空间/hybrid/导入导出保留）。
> 时间盒内按优先级完成 **1) B 动态人/动物过滤 → 2) C 语义 overlay/静态去人 → 3) C 内置稠密 ESDF 路线演示**；均为 **Android 真实集成 + API35 x86_64 AVD 实测截图/日志**。旧 artifacts（v0.2–v4.1，317 条）与 **v5.0.0 artifacts（76 条）** 均未改（见 verification）。
> 诚实边界先读：**物理 Mi 8 SE / 任何真机未测**；v5.1 实测仅在 **API35 AVD（Android 15，x86_64 bench，2048MB，1080×2340；另做 1080×2244 主界面快速检查 v51-16）**；**API29 未复测**，B/C 专页未在 1080×2244 小屏复测；arm64 release 仅 clean 构建 + 签名/ABI/资产/JNI 校验，未在 arm64 设备运行。动态过滤只在回放真实 EuRoC 帧上**实际触发**（1 个 person 检测；2 帧应用、KLT 剔除 20），**无 Android 精度真值评测**；语义/去人**仅内置 v4 42,025V DEMO**，on-device/导入网格无标签（已在 on-device 查看器实测无该控件）；稠密路线是**内置 DEMO 已观测地面块**的静态场景，**不能从当前相机位置安全规划**，不读实时相机、不驱动设备。

## 1. 交付物 / 版本
- `xunjing-mono-slam-5.1.0-release.apk`（arm64-v8a，minSdk26/target35，v2+v3）— **132,665,236 B**，sha256 `73d5358bbfe1d4311b5918c621e167ae7f2f78c0675c61d1d4e8e3da6b2a8105`；较 v5.0（130,891,798 B）**+1,773,438 B**（语义/去人/图例资产 5,072,090 B 未压缩 + 稠密 nav scene 98,588 B，APK 压缩后净增 ~1.77 MB；另含 mono_vo 1.2.0 / 新 UI 代码）。
- `benchmark/xunjing-mono-slam-5.1.0-x86_64-bench.apk` — **166,873,567 B**，sha256 `87b57783efd0d7ce95ce747d59cffb8ef176eb0812e00309834934a1847f2bf5`（较 v5.0 bench +1,773,451 B）。
- 关键资产（APK 内已核）：MiDaS `midas_v21_small.onnx` 66,764,249 B sha `2d8c6cb8…` 与 `libdense_ondevice.so`（x86_64 241,808 B / arm64 228,504 B pre-strip）、v4 内置 dense 几何、v4.1 replay/YOLO 资产均**未改**。
- 新增/复制资产：
  - `assets/mono/dense/dense_semantic_overlay.xmesh` 1,647,360 B sha256 `18cfda1603ed459700012ba421497785b12a597d839a8cdfbede2850e2020154`（同 42,025V/70,735T 几何、仅颜色变语义色）
  - `assets/mono/dense/dense_dynamic_removed.xmesh` 1,538,088 B sha256 `5cda99f40d9dc335612a9e290d7e4c3ed656affc1ed3c59bcb3ed195a1721d65`（39,476V/65,665T）
  - `assets/mono/dense/dense_dynamic_removed_points.ply` 1,066,085 B；`dense_semantic_labels_compact.json` 6,694 B；`dense_dynamic_removed_labels.json` 780,966 B；`metrics.json`、`INTEGRATION.md`（保留供审计）
  - `assets/dense_nav/dense_nav_spatial_scene.json` 98,588 B（task-34 R4 主场景；`README_ANDROID.md`）
- 代码：替换 `app/src/main/cpp/mono_vo/{include/mono_vo_engine.h,src/mono_vo_engine.cpp}` 为 **API 1.2.0**（sha256 `dae501ed…` / `5a5443ab…`）；`mono_slam_jni.cpp` HDR 40→**48**、新增 `nativeProcessWithBoxes(handle,gray,ts,boxes,out)`、旧 `nativeProcess` 保留并共用实现、`libmono_slam 5.1.0`；`MonoSlamEngine.java` HDR 48 + 新字段/重载；`MonoSlamActivity.java` 动态框打包/开关/统计/segment 日志；`DenseMapStore.java` `loadBuiltinSemantic`（仅 assets 内置 DEMO）；`Dense3DViewActivity.java` 语义着色/静态去人/图例限制（仅 `entry.builtin && V=42025 && T=70735` 显示）；`SpatialMapActivity.java` `EXTRA_DENSE_NAV` 内置 scene 演示模式；`DenseMapActivity.java` 稠密路线入口 + 说明；`HelpActivity.java` 增 B/C 限制；`build.gradle` 5.1.0/code14。

## 2. B — 动态物体过滤（mono_vo 1.2.0 + YOLO person/animal 框）
### 实现
- JNI 新 `nativeProcessWithBoxes`：`boxes=[count,(x1,y1,x2,y2,score,classId)*count]`（输入 gray 像素 xyxy）；空/null → **完全旧 `process(gray,ts)` 无 mask 路径**；新 header `[40..47]`：`segment_id, segment_start_frame, approx_anchor_valid, dynamic_mask_applied, dynamic_boxes_used, dynamic_mask_px, klt_rejected_dynamic, dynamic_mask_ms`；旧字段 0..39 与 2D/3D 区不变（HDR 48 后 2D 起点 48）。
- 框过滤（`MonoSlamActivity.packDynamicBoxes`）：`labelEn` 仅 **person / bird / cat / dog / horse / sheep / cow / elephant / bear / zebra / giraffe**；`score ≥ 0.25`；按引擎帧缩放后**外扩 pad 8 px**；最多 24 框；**不传 vehicle/train/boat 等**（避免静态门误检伤跟踪）；仅当 `动态过滤开 && YOLO开 && YOLO就绪 && mLastBoxes 非空 && 检测龄 ≤300 ms` 才传；YOLO 异步不阻塞 VO；过期/空框/关闭 → 走旧路径。
- UI：**更多 → 快速入口「过滤走动的人（YOLO person/animal）：开/关」**（默认 **开**；prefs `mono_slam_prefs/dynamic_mask_enabled`），下方写明仅 person/动物、score≥0.25、pad8、不传 vehicle、空/关闭=旧行为、host 长时有收益短序列不保证。`HelpActivity` 同步说明。
- 日志：`AppLog` `DYN`（applied/boxes/maskPx/kltRejected/maskMs/frame/replay/segment；节流≤每 5 帧）、`SEGMENT`（segment/startFrame/approxAnchorValid/frame；首次出现与变化）、`PERF` 增 `dynBoxes/dynApplied/kltRejected/dynPx/segment`、metric `dynamic`/`segment`；诊断/日志 ZIP 自动包含。`resetAnchors`/R_old_new 仅诊断不采用；**未按 segment 拆 dense 子图**（本次回放 segment 恒 0）。
### API35 AVD 实测（真实 EuRoC 回放；YOLO hybrid = COCO-320 + OIV7-320）
| 回放 | 动态过滤 | 结果 |
|---|---|---|
| map_20261228_135706 | **开（默认）** | `yoloRuns=4, yoloDets=1`（1 个 person 框）；`DYN applied=true boxes=1 maskPx=9288 kltRejected=20 maskMs=0.83 frame=65`、`frame=70 kltRejected=0 maskMs=0.87`；`SEGMENT segment=0 startFrame=0`；120 帧，poses=113，tracking=113，37 KF，794 sparse map points；on-device **V=24,164 / T=41,150 / P=24,164**，ms=17,413（depth 13,136/align 328/TSDF 1,937/MC 34），voxel 0.412305，grid 128×83×90，inlier .4955，median rel err .08162。 |
| map_20261228_135800 | **关（More 点切换）** | `DYN toggle mDynamicMaskEnabled=false`；**无 DYN 应用**；`PERF dynBoxes=0 dynApplied=false kltRejected=0`；120 帧，poses=113，tracking=113，37 KF，780 map points；on-device **V=24,681 / T=41,935 / P=24,681**，ms=14,220（depth 10,931/align 241/TSDF 1,710/MC 36），voxel 0.42583462，inlier .48585845，median rel err .082480741 —— **与 v5.0 无 mask 基线几何/体素/对齐指标逐项一致**（旧路径行为恢复）。 |
- 结论（如实）：**动态框真实生效**（person 检测→mask→KLT 剔除 20→轨迹/地图点 794 vs 780→on-device 几何也随之变化），**不是只调接口**；但 **Android 未做精度/ATE/RPE 评测**，不能声称 Android 端精度收益。关闭后的 on-device 结果与 v5.0 一致，验证「空/关闭=旧行为」。ON/OFF 两次回放均触发 v5.0 A 自动链路：保存→自动 on-device→**自动打开 3D 查看器**（`auto open 3D viewer entry=ondevice_map_20261228_135706/135800`，日志见 ZIP session）。
- **host 实测收益（task-30，非 Android）**：EuRoC 全序列 3682 帧 person25_pad8：TRACKING 3600/3682=97.8%（基线 98.4%）、resets 4（基线 3）；**RPE1s 0.229→0.169 m、1.84→1.50°**；长窗 F5(1083..2775) ATE **0.939→0.611 m（−35%）**、F4 88.6→14.7 mm、F3 67.7→9.8 mm；**短序列/混合 600 帧有代价**：person25 TRACKING 542/600=90.3%（−2.4pp）、resets 3，W2 39.2→49.5 mm 变差，synthetic all_dynamic 伤跟踪（505/600、6 resets）；vehicle 类不传原因：静态门被误检 train 661 框，若传车辆 TRACKING 84.2%、resets 6。**仍无 BA/回环/重定位/米制**，单目相对尺度，长段漂移 0.61–0.67 m 远非 VINS 级；动态过滤只剔除 YOLO 框内特征，无 mask 时不改变旧行为。
- 截图：`v51-01-more-dynamic-toggle.png`（开）、`v51-02-replay-dynamic-on.png`、`v51-03-auto-ondevice-viewer.png`（ON 自动链路查看器 V=24,164）、`v51-04-more-dynamic-off.png`、`v51-05-replay-dynamic-off.png`；日志见 §5。

## 3. C1 — 稠密语义 overlay / 静态去人（仅内置 v4 DEMO）
- **仅内置 v4 DEMO（42,025V / 70,735T）**：`Dense3DViewActivity` 判定 `entry.builtin && entry.vertices==42025 && entry.triangles==70735` 才显示 `语义着色 / 静态去人 / 语义图例/限制` 三按钮。**on-device（24,681 或 24,164V）、导入/安装副本（builtin=false）都不显示、不加载、不套用**（已实测打开 on-device 24,681V 查看器：`has_semantic_btn=false`，`sem_btn_count=0`，截图 `v51-13-ondevice-no-semantic-controls.png`；代码 gating）。
- 实测（API35，内置 DEMO `builtin:euroc_mh01_dense`）：
  - 默认：原灰度 `V=42025 T=70735 P=42025`，加载 209 ms；按钮 `语义着色：关 | 静态去人 | 语义图例/限制`（`v51-06`）。
  - **语义着色**：`DENSE_SEMANTIC_LOADED mode=1 V=42025 T=70735 P=42025 ms=195`；VBO 2.82 MB；截图 **`v51-07-builtin-semantic-overlay.png`**（真实 GLES：Person 红橙、floor 米色、wall 蓝、ceiling 紫、未标注原灰；可辨 EuRoC 墙面+地面+人形块）。
  - **静态去人**：`DENSE_SEMANTIC_LOADED mode=2 V=39476 T=65665 P=39476 ms=175`；VBO 2.63 MB；截图 **`v51-08-builtin-dynamic-removed.png`**；计数/说明更新为 39,476V/65,665T，明确「移除 Person 2,531V/5,070T，无补洞，人区留缺口」。
  - **图例/限制弹窗**：`v51-09-semantic-legend-dialog.png`，含 5 类色块/数量/百分比、来源与限制、静态去人统计、绝不套 on-device/导入说明。
- 语义数字（task-33 host 真实结果，本次仅 Android 显示）：物体类**只有 Person 2,531V / 6.02%**（YOLO hybrid 53 框/53 帧，57 关键帧多视图投票 + 深度一致性；非逐像素分割）；结构启发式 **floor 2,365V 5.63% + wall_vertical 11,997V 28.55% + ceiling_overhead 9,746V 23.19% = 57.37%**（高度+法向几何启发式，**不是学习分割/不是物体类**）；**unlabeled 15,386V / 36.61%**（保留原灰）；合计 42,025。**无 GT、无精度/召回/IoU**；OIV7-320 新类 0 框；不能称多类语义分割。静态去人 = Person 2,531V/5,070T 移除 → **39,476V / 65,665T**（无 inpaint；边界边 11,563 不变；缺口可见）；非水密。
- 文案：顶部 truth + 语义条 + 弹窗均写明「仅内置 v4 42,025V DEMO；on-device/导入不使用；结构启发式；无 GT」。

## 4. C2 — 稠密 ESDF 路线（内置 DEMO，仅已观测地面块）
- 入口：Dense 页新增 **「● 稠密地图路线（内置 DEMO · ESDF 路径演示）」**（`v51-10-dense-page-nav-entry.png`，下方小字警示）→ `SpatialMapActivity`（`EXTRA_DENSE_NAV=true`）直接加载 **asset `dense_nav/dense_nav_spatial_scene.json`**，`SpatialGridView.setData(scene, scene)` 注入（未改 `SpatialGridView`）；**不读实时相机、不重算 ESDF、不驱动设备**；`SPATIAL_DENSE_NAV_DEMO loaded cols=94 rows=81`。
- 场景（task-34 R4）：网格 **94×81**、0.5 units/cell、`relative_fallback → metric=false`；occupancy：**7,171 unknown / 47 free / 396 occupied**（共 7,614 cell）；`start_cell [53,23]`、`goal_cell [45,17]`、`reached=true`、**path 10 cells / 5.5355 units / min clearance 1.5 units / unknown_fraction 0.0**、planner `esdf`、scenario `R4_mesh_only_known_free_passable_floor_pair`。R1 轨迹先验、R2 allow_unknown（93% unknown，不安全）**均未展示/未作为推荐**。
- 页面明确文案（截图 `v51-11-dense-esdf-route-demo.png`）：
  - `内置稠密地图路线（仅演示）· 已观测地面块 ESDF 路径 · 非米制 / 无重力 / 静态 2D 高度带（scene: dense_nav_spatial_scene.json）`
  - `已显示内置稠密 DEMO 的 ESDF 可达示例：路线起点是片段起点，不是当前相机位置。`
  - `真实相机起点附近无网格（unknown），不能从当前相机位置安全规划；本页不读取实时相机、不驱动设备、不保证安全。`
  - 网格图可见 cyan 起点/黄色路径/橙色占据/图例（自由/占据/膨胀）与 `relative · 94×81`（`v51-11`）。
- 限制（如实）：这是**内置 DEMO 的已观测自由地面块**（真实相机轨迹附近 mesh 缺失 → unknown），**不是当前相机可导航路线**；非米制、无重力、静态 2D 高度带、非实时；**没有**在 Android 做 ESDF 重算/点击重规划（页面原有「开始规划/预设目标/清除目标」按钮未改、本次未点击测试，不应作为安全导航使用）；未展示 R1/R2；不声称避障/安全/米制。

## 5. 实测证据（`artifacts/v5.1.0-bc-integration/`）
- 设备：API35 AVD `xj_api35_x`，Android 15，x86_64，2048MB，**1080×2340**；`5.1.0-x86_64-bench code14`。无应用 FATAL/OOM/crash（`crash.log`「无崩溃记录」；logcat 中仅系统蓝牙进程无关异常）。
- 截图（15 张 1080×2340 + 1 张 1080×2244）：`v51-01` 更多动态开关开 → `v51-02` ON 回放 → `v51-03` ON 自动打开 on-device 查看器（V=24,164/T=41,150）→ `v51-04` 开关关 → `v51-05` OFF 回放 → `v51-06` 内置 DEMO 原色+语义按钮 → `v51-07` 语义着色 → `v51-08` 静态去人 → `v51-09` 语义图例/限制弹窗 → `v51-10` Dense 稠密路线入口 → `v51-11` 稠密 ESDF 路线演示 → `v51-12` 5 地图列表（内置 + 4 本机重建）→ `v51-13` on-device 查看器无任何语义控件 → `v51-14-log-page.png` → `v51-15-log-export-dialog.png`；另 `v51-16-1080x2244-main.png` 为 1080×2244 主界面快速检查（B/C 专页未在小屏复测）。
- 日志 ZIP：`device-run/v51-logs-export.zip` **11,272 B / 8 条目**（events.log、sessions/×3、diagnostics.txt、device.json、crash.log、README.txt）；`LOG_PAGE_EXPORTED ... entries=8`。
  - `events.log`（近期环形，42 行）：`EVT SEMANTIC` 5 条（overlay/dynamic_removed 加载、图例弹窗）、`EVT NAV` 2 条（入口+scene 警示）。
  - `sessions/session_20261228_135641.log`（77 行）：**DYN 3**（frame65/70 applied + toggle=false）、**SEGMENT 1**（segment=0）、**ONDEVICE 21**（两次 auto trigger + 两次 auto open + done 17,413 / 14,220）、SEMANTIC 2（为 13:59 资产路径修正前的两次 `load failed`；修正后 14:02 起的成功加载/图例在 events.log）、toggle off 1。
  - `diagnostics.txt`：含 `== 本机重建（on-device）==` 段与 native 版本（**重装后进程内 Job 为 IDLE**，故该段本次未带 SUCCESS；两次 on-device 成功/自动打开以 `sessions/`、`ondevice_replay_on/`、`ondevice_replay_off/` 为准；v5.0 日志 ZIP 已实测含 SUCCESS）；`crash.log`「（无崩溃记录）」。
- 回归（A/v5.0）：两次回放自动保存后均自动触发本机重建并自动打开 3D；`ondevice_map_20261228_135706`（ON，V=24,164/T=41,150，17,413 ms，auto-open）与 `ondevice_map_20261228_135800`（OFF，V=24,681/T=41,935，14,220 ms，auto-open；与 v5.0 基线一致）均保留在 Dense 列表；`ondevice_replay_on/`、`ondevice_replay_off/` 含完整 xmesh/PLY/meta/result/run JSON。PSS（on-device 查看器）：`TOTAL PSS 113,681 kB`（`v51-meminfo-ondevice-viewer.txt`）。
- 旧 artifacts：v0.2–v4.1 **317/317** 未变，v5.0.0 **76/76** 未变（`verification.json`）。

## 6. 未测 / 未做（如实）
- **未测**：API29 v5.1（仅 v5.0 在 API29 测过）；1080×2244 仅主界面快速检查（v51-16），语义/路线/动态页未在小屏复测；live 相机动态过滤（虚拟相机无真人；未验证）、动态过滤的真实精度/ATE/RPE（仅 host 离线指标，Android 无 GT）、segment 自动 reset 案例（回放 segment 恒 0；仅验证 segment 日志与首帧）、`resetAnchors`/跨段 dense 分图（未做）、导入副本 on-device 语义按钮（按 `builtin=false` 代码排除，未逐个点击）、导航页的「开始规划/预设目标/清除目标」点击（未改、未测；演示仅显示 scene 自带路径）、R1/R2 场景切换、物理 Mi 8 SE/arm64 真机（arm64 仅 clean 构建+签名/ABI/资产校验）。
- 语义仅内置 DEMO；on-device（24,681/24,164V）与导入网格**无预计算语义标签，未做重映射**；去人只对内置 DEMO；`Person` 标签来自 host 多视图投票，不是逐像素/实时检测；结构标签不是学习分割。
- 导航为**内置静态 DEMO**：真实相机起点附近 unknown，**不可从当前相机位置安全规划**；非米制/无重力/静态 2D；无实时避障/控制；R4 仅 47 free cells，不能泛化到其他场景。
- B 仍无 BA/回环/重定位/米制；动态 mask 只作用于 KLT/特征（不删除已有 3D 点、不重算地图）；短序列/误检有代价；默认 ON 可在更多关闭。
- 其它沿用 v5.0 限制：物理真机未测、arm64 未运行、maxDim160 Android 未测、on-device 删除/停止/重试点击未测；A 的 on-device 结果非米制/灰度/噪声孔洞/非水密；本版未改 A 代码路径与资产（仅因动态 mask 改变回放轨迹，ON 的 on-device 几何随之变化，属真实联动而非 A 回归；OFF 与 v5.0 完全一致）。

## 7. 校验/复现
- 构建：`gradle -p xunjing/android -PbenchX86 :app:assembleRelease`（bench）→ 166,873,567 B；`clean :app:assembleRelease`（arm64）→ 1m16s，132,665,236 B。
- 测试环境：API35 AVD 2048MB；安装 bench；API35 数据含 37KF 回放与旧 on-device 结果；回放两次（动态开/关）→ 语义/去人/图例 → 稠密路线 → on-device 无控件核对 → 日志导出。
- 验证：`python xunjing/android/scripts/finalize-v5.1-release.py` → `verification.json` / `BUILD_INFO.json` / `SHA256SUMS.txt`。

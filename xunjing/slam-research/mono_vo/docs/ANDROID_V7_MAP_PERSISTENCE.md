# mono_vo 2.1.0 — 地图持久化 + 跨会话/旧图重定位：Android v7 集成说明（task-43）

> API **2.1.0**（在 2.0.0 上新增 `saveMap/loadMap/relocalizeFromMap`）；向后兼容 2.0/1.2；**所有新功能默认 OFF**（无 `enable_relocalization`/`loadMap` 时旧路径逐位不变，600 帧 SHA=`b44ccde…` 与 task-15 相同）。
> 事实/限制：**地图只保存当前段（reset 会清当前关键帧库；600 帧最终 map=最后段 336..599，45 KFs/1247 pts/2.93 MB）**；**回环检测/位姿图未实现、未接入**（仅离线 ORB 候选探针，无 ATE/RPE 收益）；**Android v7.0.0/code16 已由 android-build 集成并在 API35 AVD 实测（force-stop 新进程加载 prior → 帧 0 重定位成功 → 120/120 tracking；无 GT；见 §6 与 `../REPORT_PERSIST_LOOP.md` §11）**；**未达 SLAM 级**。完整数据：`../REPORT_PERSIST_LOOP.md`、`../results_loop/README.md`、`../results_loop/summary_persist_loop.json`。依赖不变：Eigen3 header-only + OpenCV features2d；仍复制 2 文件。

## 1. 新 API（header）

```cpp
bool saveMap(const std::string& path, std::string* error = nullptr) const;
bool loadMap(const std::string& path, std::string* error = nullptr);
bool relocalizeFromMap(const cv::Mat& gray, MonoVoOutput* out = nullptr);
```
- `saveMap`：保存**当前地图**（landmarks 3D/obs/frames + ORB关键帧库 kps/desc/lm_idx + `segment_id/segment_start_frame/next_landmark_id`）到小端二进制 `MOEV2MAP` v1；空地图或 I/O 失败返回 false + error。只保存当前段；不含旧轨迹/BA窗口/keyframe pose。
- `loadMap`：读入为 **prior map**（不改变当前地图；`prior_valid=true`，`map_loaded` 统计）。**只有 `cfg.enable_relocalization=true` 时才会自动使用**（CLI `--load-map` 在未显式给 `--reloc` 时自动开 reloc；Android 请在 engine 创建前显式设 `enable_relocalization=true`）。
- 自动行为（用 `process` 即可，无需手动调 `relocalizeFromMap`）：
  1. **INITIALIZING 前 3 次**（会话/每段 init 首帧起）：先对 prior map 做 ORB 重定位；成功 → **adopt prior map**（landmarks/keyframes/segment_id/next_landmark_id 恢复旧世界）→ 以 PnP 内点为种子继续跟踪/建图；**不计 init/reset，不新开段**，`segment_id` 回到 prior 的段号。
  2. **LOST 路径**：每帧先试当前地图 reloc（2.0），失败再试 prior map；成功则恢复旧世界且 **不 reset**。
  3. **auto-reset 时**：若没有已加载 prior 且当前有地图/关键帧 → outgoing map 存为 prior（供 reset 后 INITIALIZING 尝试恢复旧世界；**reset 已先计数，resets_total 不会减少**；恢复后 `segment_id` 回旧值，与 `resetAnchors` 可能不自洽）。
  4. `relocalizeFromMap(gray,out)`：显式尝试 prior map；成功即 adopt + Tracking（内部与自动路径共用同一实现；本次 host 实测走自动路径）。
- 新 `MonoVoFrameStats` 13 字段（`nativeSlamStatsJson` / HDR=48 保持，无需扩 HDR）：
  `map_loaded, map_loaded_landmarks, map_loaded_keyframes, prior_reloc_attempted, prior_relocalized, prior_reloc_matches, prior_reloc_inliers, prior_reloc_kfs, prior_reloc_ms, prior_reloc_attempts_total, prior_reloc_successes_total, prior_reloc_ms_total, map_recoveries_total`。
  `frames.csv` 追加 11 列；`mono_vo_run.json` 增 `map_persistence{load_path,save_path,map_loaded,map_loaded_landmarks,map_loaded_keyframes,prior_reloc_attempts,prior_reloc_successes,prior_reloc_total_ms,map_recoveries,saved,save_error}`。
- 新 CLI 仅 host：`--load-map FILE --save-map FILE --start-frame N --reloc-min-inliers N --reloc-min-matches N --reloc-try N --reloc-orb N --reloc-ratio X`；`--start-frame` 是 slice 测试，不是产品接口。

## 2. JNI / Java 建议（v6 基础上增量）

- **保存**：`nativeSaveMap(handle, path)` → `bool`（错误可 `nativeSlamStatsJson` 或额外返回串）；在扫描结束/"保存地图"按钮调用；路径用 App 私有目录（如 `filesDir/maps/map_<timestamp>.bin`），校验磁盘空间；host 600 帧示例 map 2.93 MB。
- **加载**：`nativeLoadMap(handle, path)` → bool/error；在 engine 创建后、第一帧前调用；必须 `enable_relocalization=true`（engine 创建前设好）。加载失败保持旧行为（不崩）。
- **自动重定位**：无需新 process 签名；`process(...)` 在 INITIALIZING/LOST 自动使用 prior（见 §1）。若想显式触发可加 `nativeRelocalizeFromMap(handle, gray)`（可选；本次未在 Android 测）。
- **统计/UI**：`nativeSlamStatsJson` 增加上述 13 字段（逐帧 + 累计）；UI 显示 `mapLoaded / priorRelocAttempts / priorRelocSuccesses / priorRelocMs / mapRecoveries / segmentId`。**不要**把 `map_recoveries` 当 reset 减少：`resets_total` 在 auto-reset 场景仍会增加；loaded-prior 的 LOST 恢复才在 reset 前发生、可真正避免 reset。
- **默认**：BA/reloc 仍 OFF（v6 结论）；地图持久化也作为**显式实验开关/按钮**；不要未经实测默认开启。加载 map 但 reloc=OFF → prior 不生效。

## 3. 使用流程 / 配置建议

1. **建图（Host 已实测的 clean 方式）**：`enable_local_ba=false`；`enable_relocalization=true`（必须，用于建 ORB 关键帧库）；**把在线重定位阈值设很高**（host：`reloc_min_matches=1000, reloc_min_inliers=1000`，等价"只建库不触发"；Android 可临时用高阈值或后续加 build-only flag），否则默认阈值在 600 帧出现 179 次尝试/121 次成功、追踪 chaining、TRACKING 538/600、ATE 174.4 mm、RPE 188.4 mm/22.1°、mean_proc 40.6 ms（**不要这样在线长期用**）；`reloc_keyframe_every_frames=6, reloc_keyframe_max=150`（更多关键帧=更好重定位、更大内存/磁盘）；`--save-map`/`nativeSaveMap`（当前段）。
2. **新会话/重定位**：新进程/新 engine（相同 `MonoVoConfig.camera`，**不能换相机/分辨率**）→ `enable_relocalization=true`，`reloc_keyframe_max` 建议 ≥150（保留 prior KFs + 新 KFs），`reloc_max_keyframes_try` 视手机性能（host 用 50 才检查 43 个 prior KFs；默认 10 可能只试最近 10 个；手机建议先 10–20 + 候选检索改进未做）→ `nativeLoadMap(path)` → `process` 第一帧自动 prior 重定位 → 若成功直接 TRACKING、`segment_id` 恢复旧值、无 INITIALIZING；失败则正常 init 新段（prior 仍保留，LOST 时再试）。
3. **安全阈值**：host 默认阈值 chaining 严重；建议 `reloc_min_inliers ≥ 25–30`、`reloc_min_matches ≥ 30–40` 或对重定位位姿做跳变/连续性检查（**未实现**）；只在 LOST 时用 prior/current reloc；地图构建阶段避免在线 reloc。
4. **何时保存**：`saveMap` 可随时调用（在 `process` 之后）；只保存当前段；若中途 reset，旧段 keyframes 被清空（除非作为 prior 保留在内存，但 `saveMap` 不写 prior）→ 如需全序列多段地图需多次保存/分段合并（**未实现**）。
5. **旧图恢复 vs reset**：loaded prior 的强制丢帧 slice 测试：resets **1→0**、TRACKING 95.7→100%、ATE 88.7→3.6 mm（host）；同会话 auto-retain 只恢复旧世界、resets 计数不降；`resetAnchors` 可能不自洽（别当闭环）。

## 4. Host 实测摘要（EuRoC 600；GT 只评测；完整见 REPORT_PERSIST_LOOP.md）
- **A2 建库保存**（600 帧，高阈值只建库）：TRACKING 556/600、resets 2、ATE 146.9 mm、RPE 84.1 mm/3.78°、mean 11.95 ms、map 1247 pts/45 KFs、文件 2.93 MB（sha `c5338b23…`）。
- **B 新进程加载→帧0重定位**（336..599，264 帧）：prior relocation **1/1**，**43 KFs checked、50 matches、44 inliers、545.2 ms** → 直接 TRACKING；**264/264 TRACKING（100%）**、resets **0**、init 0、first 0、map 1247→2476、mean 12.35 ms；独立 Sim3 ATE **2.71 mm**、RPE1s 4.05 mm/0.388°（新鲜 init slice：261/264、first 3、init 3、ATE 2.86 mm、RPE 4.38 mm/0.442°）；**A-map 对齐跨会话绝对误差**：B ATE 18.74 mm、terminal 19.20 mm、rot 2.38°；**重定位首帧 12.64 mm / 1.91°**（A map 同时刻自身 11.54 mm / 1.91°；A 最终段自身 ATE 2.49 mm）→ 误差主要为 prior 地图漂移。
- **强制丢帧 slice**（skip 原帧 377–386，254 输入）：无 prior：243/254（95.7%）、resets 1、init 6、ATE 88.7 mm；**loaded prior：254/254（100%）、resets 0、init 0、ATE 3.6 mm、RPE 5.2 mm/0.370°**；帧 0 prior 1/1（50/44，545 ms）；帧 41（缺口后首帧）current reloc **1/1**（47/28，608.5 ms）→ 无 LOST。
- **在线默认阈值 chaining 警示**（Session A）：179 尝试/121 成功、TRACKING 538/600、ATE 174.4 mm、RPE 188.4 mm/22.1°、mean 40.63 ms、map 6101；**不要默认阈值长期在线开**。
- **回环**：离线探针（60 KFs、1275 对、377 候选、376 宽松"真"/1 临界假；55 对在静止尾段、top20 全是静止近重复）；**无 PnP/Sim3/位姿图，无 ATE/RPE 收益，未接入**；回环/位姿图 **未实现**。
- **旧默认路径**：无新功能 SHA=`b44ccde…` = task-15；`results_slam/`（2.0）、`results_robust/`、`results/` 未改；Android v6 AVD 证据仍属 2.0（本 2.1 未 Android 实测）。

## 5. Android v7 检查清单
1. 复制 `include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`（2 文件；依赖不变）；`monoVoVersion()` 含 `2.1.0`；旧默认/无 flag 回归应仍 = v6 基线几何（host SHA 同旧）。
2. JNI：`nativeSaveMap/nativeLoadMap`（+可选 `nativeRelocalizeFromMap`）；`nativeSlamStatsJson` 增 13 字段；HDR 保持 48；旧 `nativeProcess/nativeProcessWithBoxes` 签名不变。
3. UI：地图保存/加载/清除（App 私有目录）；实验开关默认 OFF；显示 prior/reloc 统计；加载地图后需 `enable_relocalization=true` 才会自动重定位（config 在创建 engine 前设置）。
4. 真机/AVD 实测建议：建库（严格阈值）→ 保存 → **新进程/重启 App** → 加载 → 在已见位置重定位：记录成功帧、matches/inliers、`prior_reloc_ms`、`map_recoveries`、后续 TRACKING/resets；再测强制 LOST（若暴露测试钩子）或真实遮挡→看 reset 是否减少；**无 GT 则不能声称精度**；对比旧路径几何/回归。
5. 不要宣称：回环/位姿图、跨 reset/多段地图合并、任意视角/跨场景鲁棒、全序列、Android 精度、SLAM 级——均未验证/未实现。地图文件仅当前段、同相机、v1 格式。

---

## 6. Android v7.0.0/code16 集成实测（android-build，API35 AVD，120 帧 EuRoC 回放；2026-12-29，已核对 artifacts）

> 来源：`xunjing/android/artifacts/v7.0.0-persist-detect/README_V7_PERSIST_DETECT.md` §2、`device-run/v70-session-{baseline-build,reload-det}.log`、`verification.json` **PASS 59/59**、`slam_map_saved.bin` 1,311,392 B sha256 `22d1f6dc…6cea`（`MOEV2MAP` v1）。**仅 API35 x86_64 AVD、120 帧、同相机/同段/已见位置、无 Android GT/ATE/RPE**；物理真机/arm64/长序列/跨更早段未测。

| 阶段（120 帧） | 开关/阈值 | 结果 |
|---|---|---|
| 基线（全默认 OFF） | `slamFlags=0` | poses/tracking **113/113**、firstTrack 7、resets 0、init 0；map **780** pts；elapsed 4534 ms/26.46 fps；on-device 24,681V/41,935T（14,891 ms） |
| 建库并保存 | `slamFlags=8`；minMatch/Inlier=1000 只建库；orb1000/try10/db150/every6；BA off | poses/tracking 113/113、firstTrack 7；**kfStored=20、relocAtt=0/ok=0**；map 780 pts；elapsed 4100 ms；**保存 1,311,392 B（20 ORB KFs/780 pts，5 ms）** |
| **force-stop 冷启动新进程 → 加载 prior → 回放** | **force-stop App → 新进程**；`slamFlags=4`；reloc=1；**prior 阈值 matches 30/inliers 25/try 20/db 150/every6/orb1000**；BA off | `MAP_LOAD_AT_ENGINE ok bytes=1,311,392 relocEnabled=true`；**帧 0 priorAtt=true/priorOk=true：priorMatch=76、priorInl=69、priorKfs=20、priorMs=672.2 ms、priorAttTot=1/priorOkTot=1/recoveries=1、mapLoaded=true loadedLm=780 loadedKf=20**；kf 20→39；**poses 120/120、tracking 120/120、firstTrack 0、resets 0、initAttempt 0、initRestarts 0**；elapsed 5152 ms/23.29 fps；**map 780→1565**、dense KFs 37→40；on-device **29,076V/50,778T（15,549 ms）**；**当前图 relocAtt=0/ok=0（无 chaining）** |

- **意义**：Android **跨会话（force-stop 新进程）prior 重定位真实成功**（帧 0 一次成功；tracking 113→120/120，firstTrack 7→0，无 init/reset），与 host 600 帧 B（frame 0 prior 1/1 → 264/264、0 reset）一致；证明 2.1 API 在 Android v7 真实可用（不只是编译）。
- **不宣称精度**：无 Android GT/ATE/RPE；on-device 24,681V→29,076V/50,778T 是**多跟踪 7 帧/KF 多 3 张后的重建几何**，不是精度提升；AVD 单次、同段已见位置回放。
- **阈值正确用法**：加载模式用 **prior 阈值 matches 30/inliers 25、try 20、DB 150**，帧 0 一次成功 → 当前图 reloc 0 次；符合"严格 prior 阈值、仅按需"；没有重演 host 默认阈值 600 帧 chaining。
- **开销**：加载 prior 回放 elapsed 4534→5152 ms（+13.6%）、on-device 14,891→15,549 ms（+4.4%）；单次 672 ms 重定位；建库回放 4100 ms（单次 A/B 噪声）；保存 5 ms。仍为 AVD 单次，真机需测。
- **未测**：跨更早段/任意视角/跨场景/全序列/自然 LOST 触发 prior/强制丢帧 prior 恢复/多段合并/BA×持久化/加载失败/损坏文件/真机/arm64；**回环/位姿图未实现**；`verification 59/59` 证明构建/回归/AVD 运行，不证明精度/SLAM 级。
- 复现/证据：`xunjing/android/artifacts/v7.0.0-persist-detect/`（README §2、`slam_map_saved.bin`、`device-run/v70-*`、`ondevice_*`、`verification.json`）。
相关：`../REPORT_PERSIST_LOOP.md`、`../results_loop/README.md`、`../docs/ANDROID_V6_SLAM_V2.md`（2.0 BA/reloc）、`../docs/ANDROID_V5_DYNAMIC_MASK.md`（v5 mask）。

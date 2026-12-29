# mono_vo — 自研纯单目、无 IMU 特征重投影 VO 引擎（task-15）

> **状态：** API **2.2.0**（task-57：`--dataset dyncap` 动态采集夹具（800 帧 640×480@20fps 合成 EuRoC）host 轨迹 + GT/ORB & 手眼对照；task-53：回环后处理 C++17 库/CLI；task-49：跨段 loop DB + 离线回环验证/Sim3 位姿图；task-43：地图持久化 saveMap/loadMap + 跨会话/旧图重定位；task-36：局部滑窗 BA + ORB 重定位；旧 presets/默认保持 1.2 行为）；1.2.0 = 动态物体框/mask + reset segment 诊断；
> `include/mono_vo_engine.h` + `src/mono_vo_engine.cpp` 可编译；Isaac P0 100 帧与 EuRoC MH01 600 帧 / 全序列 host 实测完成（[`REPORT.md`](REPORT.md)）；
> task-30 动态 mask / reset 诊断结果见 [`REPORT_ROBUSTNESS.md`](REPORT_ROBUSTNESS.md)，Android v5 集成见 [`docs/ANDROID_V5_DYNAMIC_MASK.md`](docs/ANDROID_V5_DYNAMIC_MASK.md)。
> **【task-36 增补 — API 2.0.0，2026-12-28】** 局部滑窗 BA（自写 GN+Schur、Eigen；窗 24/每2帧/4迭代、固定最老2帧；可选 `--local-ba`）+ ORB 关键帧重定位（1000 ORB、每6帧关键帧、PnP-RANSAC；`--reloc`）+ presets `monoVoPresetEurocSlam()/IsaacSlam()`；旧默认/旧 presets **逐位不变**（600/Isaac SHA 同旧）。**实测：600 帧 BA ATE 146.9→131.9 mm（−10%）、RPE1s 84.1→61.3 mm（−27%）、mean_proc 11.1→24.9 ms（重配置；轻配置 w16/e4/i3：ATE 126.4 mm、mean_proc 12.3 ms）；全序列 BA ATE 1.55→1.28 m（−17%）但 TRACKING 98.4→95.1%、resets 3→4、init 37→151、后段 F7/F8 变差（轻配置保覆盖但 ATE 2.36 m 更差）；重定位强制丢帧 EuRoC 600：TRACKING 540→572/590、resets 3→1、ATE 0.190→0.125 m，27 次尝试 15 次成功、~101 ms/次、脆弱；Isaac BA 无收益（ATE 4.2→5.6 mm）、无 LOST 未触发 reloc。回环/位姿图、地图持久化未实现；未达 SLAM 级。** 详见 [`REPORT_SLAM_LEVEL.md`](REPORT_SLAM_LEVEL.md)、[`docs/ANDROID_V6_SLAM_V2.md`](docs/ANDROID_V6_SLAM_V2.md)、[`results_slam/README.md`](results_slam/README.md)。**Android v6.0.0/code15 已由 android-build 在 API35 AVD 做 120 帧 A/B（2026-12-29；默认 OFF；无 GT）**：基线 poses/tracking 113/113、map 780、elapsed 2333 ms；**BA light 实跑 25 次/158.7 ms**、map 752、elapsed 2701 ms(+15.8%)、几何改变但精度未知；**reloc kf=16、att=0/ok=0（无 LOST）**、elapsed 3011 ms(+29%，即使 0 尝试)、成功路径未验证；verification 69/69 PASS。见报告 §10 / Android 文档 §7。
>
> **【task-43 增补 — API 2.1.0，2026-12-29】** 新增 `saveMap/loadMap/relocalizeFromMap`（`MOEV2MAP` v1 二进制：landmarks + ORB 关键帧库 + segment/next-id）；`loadMap` 作为 prior map，在 INITIALIZING 前 3 次与 LOST（当前地图 reloc 失败后、reset 前）自动 ORB 重定位，成功则 adopt 旧 map/旧世界/旧尺度/旧 `segment_id` 并继续建图（不 reset）；auto-reset 时保留 outgoing map 作 prior（旧世界恢复；resets 计数不降）。CLI `--load-map/--save-map/--start-frame/--reloc-min-inliers/...`。**EuRoC 600 真数据：Session A 建库保存 1247 landmarks/45 KFs/2.93 MB（SHA 同基线 556/600、ATE 146.9 mm）；全新进程 Session B 加载→帧 0 重定位成功（43 KFs checked、50 match、44 inlier、545 ms）→ 264/264 TRACKING（100%）、0 reset、0 init、prior 世界/尺度一致、map 1247→2476；Sim3 ATE 2.71 mm（新鲜 init slice 2.86 mm）；A-map 对齐跨会话绝对 ATE 18.74 mm、重定位首帧 12.64 mm/1.91°（A map 同时刻 11.54 mm/1.91°）。强制丢帧 slice：无 prior resets 1/TRACKING 243/254/ATE 88.7 mm → 加载 prior resets 0/254/254/ATE 3.6 mm（帧 41 current reloc 47 match/28 inl 成功）。警告：默认 reloc 阈值 600 帧在线 chaining（179 尝试/121 成功、TRACKING 538/600、ATE 174.4 mm、mean 40.6 ms）→ 建库用严格阈值/只建库，默认 OFF。回环仅离线 ORB 候选探针（377 候选/376 宽松真/1 临界假；55 对在静止尾段；无 PnP/Sim3/位姿图、无 ATE 收益）；回环/位姿图、多段地图合并、Android 2.1 实测未做；未达 SLAM 级。** 详见 [`REPORT_PERSIST_LOOP.md`](REPORT_PERSIST_LOOP.md)、[`docs/ANDROID_V7_MAP_PERSISTENCE.md`](docs/ANDROID_V7_MAP_PERSISTENCE.md)、[`results_loop/README.md`](results_loop/README.md)。
>
> **【task-43 Android v7.0.0/code16 AVD 实测（android-build，2026-12-29；无 GT）】** force-stop 冷启动新进程加载 prior：建库 `slamFlags=8`（只建库，kf=20/780 pts）→ 保存 1,311,392 B（5 ms）→ **新进程 `slamFlags=4`（prior 阈值 30/25/try20/db150）帧 0 一次重定位成功：76 match/69 inl/20 KFs/672.2 ms → 120/120 TRACKING（基线 113/120）、firstTrack 0（基线 7）、resets 0、init 0**；map 780→1565、dense KFs 37→40、on-device 24,681V→29,076V（多 7 帧跟踪重建，**不是精度**）；当前图 reloc 0（无 chaining）；verification 59/59 PASS。AVD 单次/同段已见位置/无 GT → 不宣称精度；回环/位姿图仍未实现，未达 SLAM 级。详见 `REPORT_PERSIST_LOOP.md` §11、`docs/ANDROID_V7_MAP_PERSISTENCE.md` §6。
>
> **【task-49 增补 — API 2.2.0，2026-12-29】** 新增 `enable_loop_closure` / `--loop-closure 1` / `saveLoopDB()`（`MOEV2LOP` v1；跨 auto-reset 持久化 ORB 关键帧库：frame/segment/T_wc/kps/desc/3D/lm_idx；600 帧 98 KFs/5.185 MB；**只记录、不改 VO 轨迹**，SHA 同基线）；新增 `loop_db_keyframes` 统计/CSV/run-json。**离线 `scripts/loop_closure_euroc.py`**（不使用 GT；GT 仅评测）：2603 候选 → PnP 验证 47 → NMS 接受 27 loops；GT 宽松真 27/27、0 false；严格 18/27（9 边界）；6 条涉及静止尾段。Sim3 seg1→0 scale .926、seg2→0 1.737；**闭环前→后（Sim3+位姿图）：whole ATE 146.88→40.82 mm（−72.2%）、RPE1s 84.06→46.59 mm（−44.6%）、旋转 3.784→2.656°、rotOA 12.22→5.35°、terminal 98.39→19.42 mm**；**仅 Sim3 对齐对照：ATE 37.95 mm、RPE 51.31 mm/1.376°、terminal 10.56 mm** → 主收益来自 Sim3 跨段对齐，位姿图仅部分 RPE/rotOA 改善（whole ATE 38.0→40.8、terminal 10.6→19.4、RPE rot 1.38→2.66 略差）；seg2 局部 2.49→21.51 mm 为并入 seg0 漂移世界代价；whole 残余≈seg0 自身 44.9 mm。**离线后处理；未在线集成/未 Android；默认 OFF；仅 EuRoC600 单次、边界/短程回环多；未达 SLAM 级。** 详见 [`REPORT_LOOPCLOSURE.md`](REPORT_LOOPCLOSURE.md)、[`docs/ANDROID_V8_LOOP_CLOSURE.md`](docs/ANDROID_V8_LOOP_CLOSURE.md)、[`results_loopclosure/README.md`](results_loopclosure/README.md)。
>
> **【task-53 增补 — C++17 回环后处理库/CLI，2026-12-29】** 新文件 `include/mono_vo_loop_closure.h`、`src/mono_vo_loop_closure.cpp`（编入 `xunjing_mono_vo`）、`tools/mono_vo_loopclosure_cli.cpp` → `build/mono_vo_loopclosure_cli`；API `monoVoRunLoopClosureFiles(...)`（读 `MOEV2LOP` v1 + same-run frames/traj/calib → 候选过滤→ORB BF+PnP-RANSAC/LM→NMS→跨段 Sim3→6-DoF GN+线搜索→corrected TUM/JSON；**不读 GT、离线、引擎未改**）。**EuRoC600 同一 loop DB 完整复现 Python**：候选 2603=2603、验证 47=47、接受 **27=27 同集合**、inliers 差 0、RMS 差 0.0005 px、GT 27/27 宽松真/18 strict/0 false；Sim3 .9256/1.7370；cost 2.0304→0.6239；**C++ 闭环后 whole ATE 0.04082 m、RPE1s 0.04659 m/2.656°、rotOA 5.348°、terminal 0.0194 m**；Sim3-only 0.03795 m；C++ vs Python 轨迹差 max 1.27e-5 m；**C++ 25.36 s/600帧、峰值 RSS 26.2 MB**（位姿图+写回 ~0.15 s；其余 BF+PnP），Python ~29.35 s。**未做引擎内在线闭环；未 Android v9 构建/实测**（文档 `docs/ANDROID_V9_LOOP_CLOSURE_CPP.md` 给复制/API/加载 host600 loop DB 验证路径/性能与风险）；默认路径 SHA=`b44ccde…` 不变；未达 SLAM 级。详见 [`REPORT_LOOPCLOSURE_CPP.md`](REPORT_LOOPCLOSURE_CPP.md)、[`results_loopclosure_cpp/README.md`](results_loopclosure_cpp/README.md)。
>
> **【task-57 增补 — 动态采集夹具 host 轨迹（合成，非真机），2026-12-29】** `mono_vo_cli --dataset dyncap --data-root <夹具目录>` 读 `frames.csv` 顺序 + `sensor_timestamp_ns` + **meta K/D**（夹具 meta 是正确缩放 EuRoC K：fx 390.34383/fy 457.296/cx 312.5234/cy 248.375；**不是 560**）；支持 `--assumed-k`/`--fx..`/`--stride`；TUM=`timestamp_ns tx ty tz qx qy qz qw`（**T_wc**，仅 TRACKING）。800 帧 640×480@20fps：**metaK 默认 789/800（98.6%）、resets 0、mean 9.8ms/wall 14.46s，但 rotOA median 4.60°/max 5.38°、hand-eye R_err 4.34°**；BA light 794/800、R_err 2.66°；**assumed K 17.5° 不可用；stride2 失败（106/400, 7 resets）；tf600 全局漂移 25.6°**。**ORB：rotOA 0.378°/max 0.633°、R_err 0.204°、td_err −0.28ms、t_err 1.1cm** → mono_vo 覆盖高但旋转精度仅 ORB ~1/10，**不能作手眼 R/td 主轨迹，仅 coarse fallback；ORB 保持主路径**；**Android 必须用 meta K、勿用 assumed 560/勿跳帧；2.1.0 与 host 2.2 默认 VO 相同，无需新 engine**；未 Android 实测；合成夹具非真机；未达 SLAM 级。详见 [`REPORT_DYNCAP_TRAJ.md`](REPORT_DYNCAP_TRAJ.md)、[`docs/ANDROID_V11_DYNCAP_TRAJ.md`](docs/ANDROID_V11_DYNCAP_TRAJ.md)、[`results_dyncap/README.md`](results_dyncap/README.md)。
>
> **【task-30 增补 — API 1.2.0，2026-12-28】** 新增 `MonoVoDynamicBox` / `process(gray, ts, boxes)` / `process(gray, ts, mask)` / `monoVoIsDynamicCocoClass()`；
> 动态区内的特征检测、KLT、PnP、三角化、两视图初始化全部剔除；**空框/空 mask/旧 `process(gray,ts)` 路径逐位不变**（EuRoC 600 / Isaac 100 重跑轨迹 SHA-256 与旧 task-15 结果一致）。
> 新增 `segment_id`、`segment_start_frame`、近似跨 reset 锚点 `R_old_new/t_old_new`、`resetAnchors()`、`MonoVoPoint3D.segment_id` 与动态统计字段。
> Host 证据（EuRoC 600 与全序列有/无 YOLO person/animal 框 + Isaac 合成动态遮挡压力 + reset 锚点误差）见 `REPORT_ROBUSTNESS.md`。**结论：接口可用；EuRoC 600 帧上 mask 不是稳定净收益（激进 mask 部分移动段改善但覆盖/resets 变差且与早期重初始化混淆；保守 mask 无收益；含车辆误检伤跟踪）；但 EuRoC 全序列 3682 帧 person/animal mask 有实质收益（RPE1s 0.229→0.169 m、长移动同窗 ATE 0.939→0.611 m、快速段 88.6→14.7 mm），代价 TRACKING −0.65 pp、resets +1；Isaac 无真实动态类，合成压力下 mask 明显缓解退化但仍牺牲覆盖；reset 锚点仅诊断、不可用于精度/跨段融合。** 建议 Android v5 作为可选开关：仅 person/animal、conf≥0.25、pad 8、不要传 vehicle 低置信误检；dense 必须按 `segment_id` 分段。
> Android 集成请看 **[`docs/ANDROID_API.md`](docs/ANDROID_API.md)**（复制清单、状态/pose 约定、JNI 打包建议、预置参数、EuRoC 路径）。

## 1. 这是什么 / 不是什么

**是**：C++17 + OpenCV（v2.0 的 BA 额外用 header-only Eigen；ORB 用 OpenCV features2d）的自研**单目特征重投影 VO**（无 IMU、无文件 I/O、无线程、无全局可变状态；旧 1.2 路径不用 Eigen/features2d）：
- **前端**：Shi-Tomasi 角点 + KLT 光流（31×31 窗、4 层金字塔、前后向一致性检查）；缺特征时自动补点；
- **初始化（单目两视图）**：参考帧顺序跟踪 → 中位位移达到阈值后 `findEssentialMat(RANSAC)` + `recoverPose` +
  `triangulatePoints`；任意尺度约定：**初始化两帧相机中心距离 = 1.0 world unit**，世界 = 初始化参考帧相机系；
- **跟踪**：每帧用 3D 路标 ↔ 2D 特征做 `solvePnPRansac`（ITERATIVE，上一帧位姿作初值）+ `solvePnPRefineLM` 重投影精化；
- **地图**：锚帧观测 + 锚帧位姿 + 当前帧观测/位姿三角化（充分视差 `tri_min_angle_deg`、正深度、重投影门限）才入库；
- **失败恢复**：KLT 幸存过少 / PnP 失败 → `LOST`（保留轨迹下一帧重试）；连续 `max_lost_frames` 次 → 自动 `RESET`
  （清图、重新两视图初始化）；初始化长时间不成功 → 重启参考帧（`init_restarts_total`）；`reset()` 可手动清会话；
- **输出**：状态、T_wc 位姿（相机→世界）、2D 追踪点（原始像素 + 去畸变坐标 + track id/landmark id/age）、
  3D 地图点子集（id/x/y/z/obs/created_frame）、相机内参与 `geometry_K`、逐帧统计（tracked/mapped/inlier/reproj/map/init/reset/ms）。

**不是**：不是 VIO（完全不读 IMU）；不是 VINS-Fusion / ORB-SLAM3；无局部/全局 BA、无滑窗边缘化、无回环/重定位；
不是成熟 SLAM；无实时相机驱动；EuRoC 仅短段/子集（按时间盒），不代表全序列/真机性能。

## 2. 目录

```
mono_vo/
  include/mono_vo_engine.h        # 公开 API（唯一头文件；API 1.1.0；含 dataset presets）
  src/mono_vo_engine.cpp          # 引擎实现（Android 只需这两份）
  tools/mono_vo_cli.cpp           # host CLI（读图、写 TUM/frames.csv/run.json；非引擎）
  CMakeLists.txt                  # host 构建（lib xunjing_mono_vo + mono_vo_cli）
  docs/ANDROID_API.md             # Android/JNI 集成约定（复制清单、字段、预置、EuRoC 路径）
  docs/ANDROID_V5_DYNAMIC_MASK.md # task-30 v5：动态框/mask JNI/Java 参考补丁、HDR=48、segment/dense 建议
  docs/ANDROID_V6_SLAM_V2.md      # task-36 v6：局部 BA/ORB 重定位配置、HDR=68 统计扩展、耗时与限制
  docs/ANDROID_V7_MAP_PERSISTENCE.md # task-43 v7：saveMap/loadMap/prior 自动重定位、13 统计字段、建库/阈值/注意
  docs/ANDROID_V8_LOOP_CLOSURE.md # task-49 v8：loop DB/离线回环验证+Sim3+位姿图；未来 Android 启用/风险（未集成）
  docs/ANDROID_V9_LOOP_CLOSURE_CPP.md # task-53 v9：C++17 回环后处理库/CLI API、复制/构建、host600 DB 设备验证路径、25s/26MB、限制
  docs/ANDROID_V11_DYNCAP_TRAJ.md # task-57 v11：动态采集夹具 host TUM 约定/推荐 K/配置/ORB 对照/手眼结论/Android 最小建议
  scripts/evaluate_mono_vo.py     # 评测：Sim3/SE3 ATE、姿态、RPE、初始化/丢失/重置/耗时汇总
  scripts/run_host_eval.sh        # 复现：构建 → Isaac → EuRoC → 评测 → summary
  results/                        # 实测轨迹/帧统计/评测 JSON/日志
  REPORT.md                       # 实测报告（Isaac P0 + EuRoC MH01；含失败/漂移如实说明）
  results_robust/                 # task-30 新结果：YOLO 框、有/无 mask EuRoC 600/full、Isaac 合成压力、reset 锚点诊断
  REPORT_ROBUSTNESS.md            # task-30 报告：动态 mask 定量、reset 锚点不可靠性、限制
  results_slam/                   # task-36 新结果：EuRoC 600/full BA(重/轻)、强制丢帧重定位、Isaac、同窗对比、summary_slam.json
  REPORT_SLAM_LEVEL.md            # task-36 报告：BA/重定位真实数字、混合结论、未做回环/持久化、与 SLAM 级差距
  results_loop/                   # task-43 新结果：map 文件、Session A/B 跨会话重定位、强制 LOST slice、回环探针、summary
  REPORT_PERSIST_LOOP.md          # task-43 报告：持久化/跨会话/旧图恢复真实数字、默认阈值警示、回环仅探针
  results_loopclosure/            # task-49 新结果：loop_db、闭环前后轨迹/官方 metrics、Sim3-only 消融、loops/Sim3/图 JSON、summary
  REPORT_LOOPCLOSURE.md           # task-49 报告：候选/PnP+Sim3/位姿图/闭环前后 ATE/RPE、真实/边界、离线边界与限制
  results_loopclosure_cpp/        # task-53 新结果：C++ corrected TUM/official metrics、Sim3-only、C++ vs Python 对账、时间/内存、summary
  REPORT_LOOPCLOSURE_CPP.md       # task-53 报告：C++ 库/CLI、复现验证表、耗时/内存、未做在线/Android、限制
  results_dyncap/                 # task-57 新结果：合成动态采集夹具 host 轨迹（metaK/assumedK/BA/stride2）、GT/ORB 评测、手眼 R/td、handoff
  REPORT_DYNCAP_TRAJ.md           # task-57 报告：800帧@20fps 夹具覆盖/旋转/位置/手眼 vs ORB、K/跳帧/配置结论、限制
```

## 3. 最快跑通（host）

```bash
# 环境：WSL Codex-Calib-Noetic-20261109（g++ 9.4 / CMake 3.16 / OpenCV 4.2）
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1
# Isaac P0 单目（cam0，100 帧 640×480）
./build/mono_vo_cli --dataset isaac --data-root ../isaac_sim/out/warehouse_smoke_01 \
    --out results/isaac_p0_mono --max-frames 100
# EuRoC MH01 单目（cam0，前 600 帧 752×480，原始图像+畸变由引擎内部去畸变）
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 \
    --out results/euroc_mh01_mono --max-frames 600
# 评测（GT 只在这里读）
python3 scripts/evaluate_mono_vo.py --dataset isaac --data-root ../isaac_sim/out/warehouse_smoke_01 \
    --traj results/isaac_p0_mono/trajectory_tum.txt --run results/isaac_p0_mono/mono_vo_run.json \
    --frames results/isaac_p0_mono/frames.csv --out results/isaac_p0_mono/metrics.json
# 或一键：
bash scripts/run_host_eval.sh
```
**引擎二进制不读 GT**；GT 只由 `scripts/evaluate_mono_vo.py` 读取。

## 4. API 速览（细节务必看头文件 & docs/ANDROID_API.md）

```cpp
MonoVoConfig cfg = monoVoPresetEuroc();   // EuRoC MH01 (752×480, 原始 K/D)
// 或 monoVoPresetIsaac() (640×480, D 空)；也支持手工 cfg.camera = {...} / 覆盖字段
MonoVoEngine engine(cfg);
MonoVoOutput out = engine.process(gray_cv8uc1, timestamp_ns);
// out.state: Initializing / Tracking / Lost / Reset / Error
// out.pose_valid == true 仅 Tracking
// out.R_wc[9] row-major, out.t_wc[3]:  p_world = R_wc * p_cam + t_wc   (T_wc, camera->world)
// out.features2d (raw input px) / out.features2d_undistorted / ids / ages
// out.map3d: {id,x,y,z,observations,created_frame}（默认上限256，stats.map_points 是全量）
// out.stats: tracked/mapped/inlier/reproj/map/init/first_tracking_frame/resets/process_ms...
engine.reset();  // 手动清会话
```
- **尺度**：单目任意尺度；初始化两帧相机中心距 = 1.0 unit；reset 后新世界/新尺度；位姿不是米。
- **初始化条件**：足够平移视差（中位位移 ≥ 阈值 + 中位三角化角 ≥ 阈值 + ≥60 好点 + E inlier ≥0.5）；
  纯旋转/静止不会初始化（保持 Initializing）。详见 docs/ANDROID_API.md §2.4。
- **依赖**：OpenCV `core, imgproc, calib3d, video`（引擎）；`imgcodecs` 仅 CLI；无 Eigen/POSIX/线程/IMU/文件 I/O。
- **线程**：同一实例单线程顺序调用；实例间不共享可变状态。

## 5. Host 实测（摘要；以 REPORT.md 为准）

| 数据 | 帧数 | 首次 TRACKING | TRACKING 帧 | 初始化 | 平均 ms/帧 | 备注 |
|---|---:|---:|---:|---:|---:|---|
| Isaac P0 cam0（640×480） | 100 | frame **36**（t=1.80 s） | **64/100** | 36 帧 | **6.1–9.0 ms**（三次 host 运行） | 0 reset；Sim3 ATE **4.2 mm**、terminal 1.0 mm、姿态 0.42°；RPE1s 12.0 mm/0.19° |
| EuRoC MH01 cam0（752×480，去畸变） | 600 | frame **4**（t≈0.15 s） | **556/600（92.7%）** | 4 帧 | **10.9–15.5 ms**（三次 host 运行） | resets=2；连续段 4..282（279 帧）Sim3 ATE **45.2 mm**；336..599 段 2.5 mm 是静止尾段（不可当精度成就）；全序列见 REPORT |
| EuRoC MH01 全序列（3682 帧，182 s） | 3682 | frame **4** | **3624/3682（98.4%）**；移动段 98.5% | 4 帧 | **13.5 ms**（host） | resets=3；整段跨 reset Sim3 ATE 1.55 m；最长连续段 1083..2855（1773 帧, 88.6 s, 53.4 m 路径）ATE **0.927 m**；其余移动段 8–89 mm；未做 BA/回环 → 长漂明显，详见 REPORT §5.2 |

> 注意：Isaac 前 0.5 s 静止 + 慢速前进 1.26 m，纯单目需等视差累积到阈值才初始化（故 47 帧后才 TRACKING）；
> 这是单目 VO 的固有初始化延迟，不是失败。Android 模拟器虚拟相机若缺乏平移视差将停在 INITIALIZING——请用 EuRoC 离线回放
> 验证 TRACKING 管线（见 docs/ANDROID_API.md §2.4/§5）。

## 6. 关键限制（诚实）

1. 只有 VO，无 IMU/VIO、无 BA/滑窗/回环/重定位；长序列会漂移、丢跟会 reset（轨迹跳变、尺度重置）。
2. 初始化需视差；Isaac 慢速序列初始化在 frame 36（前 1.8 s）；EuRoC 快动下仍有丢跟/reset 与分段漂移，详见 REPORT。
3. 路标由锚帧+当前帧三角化后固定（无联合优化）；尺度任意、非米制。
4. 输出数组有上限（`max_features_output=600`、`max_map_points_output=256`；0=全量；内部地图不设上限——全序列均值 10.9k、峰值 24.3k 路标，Android 长跑需关注内存/耗时，后续应加剪枝）。
5. 无新单元测试；用真实序列运行+自写评测验证；OpenCV 4.2 host 与 4.10 Android 数值可能不同（需 Android 重测）。
6. 只写 `mono_vo/`；不改其他目录；无 IMU 输入、无 GT 调参。**preset 函数是 host CLI 与 Android 的唯一默认来源**（`--dataset isaac|euroc` 直接调用它们）。

## 7. 复现脚本与产物

- `scripts/run_host_eval.sh`：构建 + Isaac（100 帧）+ EuRoC 600 帧（`EUROC_FULL=1` 切 3682 全序列）+ 评测 + `results/summary.json`。
- `results/isaac_p0_mono/`、`results/euroc_mh01_mono/`：`trajectory_tum.txt`、`frames.csv`、`mono_vo_run.json`、`calib_used.json`、`metrics.json`、`run_log.txt`。
- 诊断：用 `-DMONO_VO_DEBUG` 编译可打印初始化尝试/三角化调试（仅排查用；默认构建无诊断输出）。
- 详见 [`REPORT.md`](REPORT.md)（含 EuRoC 追踪率/ATE/RPE/初始化/耗时、失败与漂移分析）。

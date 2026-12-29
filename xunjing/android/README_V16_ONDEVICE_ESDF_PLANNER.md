# v16.0.0 / code25 — 手机端真正 on-device ESDF + A* 安全规划（近场 DEMO，替换纯显示 DEMO）

> **版本 16.0.0 / code25**：在 **v14.0.0/code23 基线**上先**回滚未发布的 v15（KLT angleNorm）源码**，再新增纯 Java **on-device EDT/ESDF + clearance-aware A*** 近场规划器。**v8 仍为推荐稳定版；v14 标定实验 artifact 保持冻结（未改）；v15 未发布负面研究归档保持不动（17 files）；旧 artifacts 全部冻结未改**。**新增 v16 证据/构建在 `artifacts/v16.0.0-ondevice-esdf-planner/`**，v14 标定/检测/旧页功能保留（本轮仅 quick 回归 launch/main/DenseMap/nearfield；未重跑 v14 标定全流程）。
> **诚实边界**：仅 **API35 AVD（Android 15 x86_64 bench，2048MB，1080×2340）** 实测；**物理 Mi8SE/真机、arm64 运行未测**。只对**内置离线 EuRoC 近场 DEMO 网格**（94×89，occupancy/states，cell 0.079855 m）计算；**不是实时相机、不是真机导航、不驱动设备、不保证导航安全**；重力/米制来自离线 GT 锚定（1 unit=0.15971 m）；路径为原始 A* 格点路径（未做平滑；可选平滑非验收项）。**输入仅 occupancy+states；资产 `current_path` 在规划前被移除，只留作显示对照（`host_reference`），不参与规划或绘制。**

## 1. v15 回滚 → v14 基线（含证据）
- 删除/还原 v15 未发布改动：`klt_relrot_jni.cpp`（`nativeSetAngleNorm`、`angleNorm`/`angNorm` 字段与 `angle_norm_*` stats、逐边 Rodrigues 角度缩放、`gyroReady`）、`KltRelRotNative.java`、`OnDeviceCalibActivity.java`（`KLT_ANORM_*`、`btnV14`/v15 按钮、`klt_angnorm_full` 模式、`runKltAttempt/writeTumKlt` angNorm 参数、TUM `_klt_anglenorm`、diag policy `angle_norm_rule_v15`、v15 文案）、`MonoSlamActivity.java`/`HelpActivity.java` v15 文案、`app/build.gradle`（15.0.0/24 → 回 14.0.0/23 → 本版 16.0.0/25）、`mono_slam_jni.cpp` 版本串。
- 回滚方式：以 v15 补丁脚本中的 (old,new) 对做**逆序 AST 提取反替换** + 手工修正直接替换块（按钮块/runDesc/frontend/版本/More/Help；`SpatialMapActivity` 的 `R` 局部变量已改名 `rows` 避免遮蔽 `R.color`）。回滚脚本：`scripts/rollback_v15.py`、`scripts/fix_rollback_remnants.py`；回滚后 `:app:compileReleaseJavaWithJavac` **BUILD SUCCESSFUL**；随后才加 v16 规划器。
- **校验**：`OnDeviceCalibActivity.java`、`klt_relrot_jni.cpp`、`KltRelRotNative.java` 中 `angleNorm|angNorm|klt_angnorm|KLT_ANORM|btnV14|nativeSetAngleNorm|isKltGateMode|isKltAnyMode` 均 **0 命中**；`klt_gate_full`/`KLT_GATE_DEG=25.0`/`version 14.0.0` 等 v14 标记恢复。
- **v15 未发布源码快照**保存在 `docs_reference/v15_unpublished_source/`（7 文件，仅归档，不构建/不发布）；v15 研究归档 `artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH/` **仍为原 17 files（未动）**。
- 已知小项：v16 包 `versionName=16.0.0 / versionCode=25`（ON_CREATE/PackageInfo 已验证）；`OnDeviceCalibActivity` 标定输出 JSON 的 `version` 仍为 v14 基线 `14.0.0/23`（KLT 标定逻辑本轮未改、未重跑标定），如需统一可在下轮改。

## 2. 新增 on-device 规划器（`OnDeviceEsdfPlanner.java`，纯 Java，无 Android/JSON 依赖 → host JVM 可直接单测）
- 输入：`navigation.grid.occupancy`（94×89=8366；0 unknown/1 free/2 occupied）+ `states` 语义 + `cell_units*scale_m_per_unit`（=0.5×0.15971=**0.079855 m/cell**；不用舍入的 cell_m=0.07985）+ 显式 start/goal。
- **ESDF**：精确欧氏 EDT（Felzenszwalb 1D 两遍：行→列；double；距离到最近 occupied cell 中心；单位 cells：正交 1、对角 √2）；`clearance_m = edt_cells * 0.079855`。
- **strict 安全判定**：`r_cells = 0.30 / 0.079855 = 3.75681`；`passable = (state==1) && edt_cells > r_cells`（**严格 >**，不四舍五入）；unknown/occupied/膨胀 blocked；**不切角**（对角需两正交邻居均 allowed）；**start/goal 检查在 A* 前**（start_not_passable/goal_not_passable → expanded=0、无路径、不自动吸附）。
- **A***：8 邻接 step=1/√2；`pref=r_cells+3=6.75681`；`penalty(to)=1+2*clip((pref-edt[to])/pref,0,1)^2`；`cost=step*penalty(to)`；octile 启发式；closed-on-pop；仅 `ng < g-1e-12` relax；goal pop 即停；tie-break `(f,g,seq,x,y)`（seq 每次 push 自增）；邻居序 `(-1,0),(+1,0),(0,-1),(0,+1),(-1,-1),(-1,+1),(+1,-1),(+1,+1)`。
- **v3 unsafe 对比模式**：allowed=`state!=2`（unknown 可走）、unknown 成本 ×1.5、无 clearance/半径/膨胀；同 8 邻接/不切角/octile/tie-break；start 相机 cell 为 free 允许。
- 输出：`reached/status`、`pathX/Y`、`cells`、`path_length_m`、`min_clearance_m`、`unknown_cells/unknown_fraction`、`expanded`、`elapsed_ms`、`start/goal clearance`、`passable/inflated/free/occupied/unknown cells`、`max_clearance_m`、`component_sizes`、最近 strict-passable cell（距离/clearance/连通块）、`nearestPassable` 诊断等。
- **与 host 参考（task-70/euroc-eval `dense_nav/ondevice_planner/`）逐项一致（host JVM 单测 + 路径 sha 对拍）**：
  - S0 [35,22]→G0 [93,64]：**64 cells / 6.25471 m / min clearance 0.33880 m（4.2426 cells）/ unknown 0 / expanded 324**；路径 sha256-16 **`8e25429adb8e834a`**（= expected）。
  - 相机起点 [32,2]→S0：state=free 但 EDT **1.4142 cells = 0.11293 m < 0.30 m → `start_not_passable`, expanded 0, 无路径**；最近 strict-passable **[18,13]**：距离 **1.42178 m** / clearance 0.31942 m / 连通块 **83**。
  - v3 CAM→S0：**32 cells / 2.93858 m / min clearance 0.07986 m（1.0 cell）/ unknown 1（3.125%）/ expanded 237**；路径 sha256-16 **`9f4378d64836a1d5`**（= expected）。
  - 全图：passable **717**、inflated **1228**、free 1945 / occupied 3278 / unknown 3143；连通块 **414/211/83/9**；max clearance **3.53713 m**（全图含 unknown 诊断；= host 3.5371）。
  - JVM 实测（单次，含诊断）：safe ~8–14 ms、camera-refused ~39–40 ms（最近 passable/连通块诊断）、v3 ~10–12 ms；见 `scripts/jvm-planner-test.txt`。
- **防“只显示 current_path”**：`SpatialMapActivity.runNearfieldPlanner()` 读取 occupancy/states → `nav.remove("current_path")` → 调 `OnDeviceEsdfPlanner.plan(...)`（固定场景 goal：safe=[93,64]，camera/v3=[35,22]；不读资产路径）→ 把**计算结果**写成 `navigation.current_path`（`ondevice_computed=true`, `planner=ondevice_esdf_astar_v16`）→ `gridView.setData()` 绘制计算路径；资产原路径仅存为 `host_reference` 摘要用于对照文本（`host_match=true/false`）。JVM 对拍只用 occupancy 文本，**不含 current_path**，路径仍与 host sha 完全相同 → 真实重算。
- **UI**：原「空间导航」近场页现在显示：sourceText 标注 on-device EDT/ESDF+A*；2D 网格上绘制**计算路径**；`重新 on-device 规划`/`预设目标` 按钮重算（`replan=true`）；`清除目标` 清路径；点地图选目标**未启用**（hint/文案明确）；指标：cells / 长度 / min clearance / unknown（精确 3.125%）/ 展开节点 / 本机计算 ms / 对照 host 结果（一致/有差异）；相机拒绝页**不画路径**并给出原因 + 最近 strict-passable 诊断；v3 页红字 **⚠ UNSAFE** 对比并说明严格 ESDF 会拒绝。DenseMap 近场标题/说明与 Help 同步更新为 v16 on-device。
  - 注：v3 路径在 2D 视图以现有黄色路线绘制（未单独改红），页面标题/sourceText/routeText 均为红色 UNSAFE 警示；仅对比，不是安全路线。

## 3. API35 实测（`xj_api35_x`，Android 15 / API35 / x86_64 / 2048MB / 1080×2340）
- 被测 bench：`benchmark/xunjing-mono-slam-16.0.0-x86_64-bench.apk`，**185,693,630 B**，sha256 **`56deb4c4a091e01e8f172e574d3d53324c475b33b266ddd3cf688aaea687067b`**；启动 `ON_CREATE v16.0.0-x86_64-bench code=25`。arm64 release：**151,436,136 B**，sha256 `5cc3b7841834d6895064f87f1891dbd5a837c2fc50e601a74b87ffbf5849f3e8`（clean 构建；未在 arm64 运行）。
- 流程：安装 → 主界面 → 更多 →「● 稠密重建 · 查看 3D 网格」→ 近场区「安全子区（S0）」「相机起点（拒绝）」「v3 不安全对比」；每场景截图（top + 滚动指标）+ UI XML + logcat；再回 S0 点「重新 on-device 规划」验证重算；回到主界面。
- **实测结果（`device-results.json` / session `session_20261229_060746.log` 30 行 / `SPATIAL_ONDEVICE_ESDF` 事件 5 条）**：

| 场景 | 状态 | 路径 | 长度 | min clear | unknown | expanded | 本机耗时 | 对照 host |
|---|---|---|---|---|---|---:|---:|---|---|
| 安全子区 S0→[93,64]（首次打开） | ok/reached | **64 cells** | **6.2547 m** | **0.3388 m** | **0** (0.000%) | **324** | **9.54 ms** | **一致** |
| 相机起点 [32,2]→S0 | **start_not_passable** | 0（不画） | — | start **0.1129 m** (1.4142 cells) < r=0.30 m (3.7568) | — | **0** | **1.69 ms** | 一致 |
| v3 unsafe 相机→S0 | ok（⚠ UNSAFE 仅对比） | **32 cells** | **2.9386 m** | **0.0799 m** | **1** (3.125%) | **237** | **1.75 ms** | 一致 |
| S0 重开（进入重算前） | ok/reached | 64 | 6.2547 m | 0.3388 m | 0 | 324 | 1.54 ms | 一致 |
| S0 **重新 on-device 规划**（replan=true） | ok/reached | 64 | 6.2547 m | 0.3388 m | 0 | 324 | **3.19 ms** | 一致 |

- 相机起点诊断（本机）：state=free、EDT **1.4142 cells = 0.1129 m**、`r_cells=3.7568`、**expanded 0**、无路径、不自动吸附；最近 strict-passable **[18,13]**：距离 **1.4218 m**、clearance **0.3194 m**、连通块 **83 cells**（仅诊断，不是相机可达路径）；S0 距相机 1.615 m（host 数据）。`host_match=true` 全部；每场景日志 `input=occupancy+states_only asset_current_path_removed=true`。
- 计算耗时为本机 `OnDeviceEsdfPlanner.plan()` 内部 wall（含 EDT、全图连通块/最近 passable 诊断、A*、路径指标）；API35 AVD 单次：safe 9.54 ms（同一构建早前首次运行曾见 10.1 ms；重开 1.54 ms / replan 3.19 ms，受 JIT/负载影响）、refused 1.69 ms、v3 1.75 ms；**不是真机性能结论**。
- 内存（最终回到主界面后 `dumpsys meminfo` / `/proc`）：**PSS 127,615 kB / TOTAL RSS 227,236 kB / swap PSS 365 kB**；`VmRSS 221,652 kB` / `VmHWM 257,968 kB`（仅时点记录；与 v8 home detect 不同页面/负载，不作严格对比）。
- **无 FATAL / OOM / Fatal signal**（全部 logcat 检查 0）。
- 截图（10 张，1080×2340）：`v160-01-main.png`、`v160-02-densemap.png`、`v160-03-safe-subarea-top.png`（**计算路径黄色叠加 + 64 cells/6.2547m/0.3388m/unknown0/324/9.5ms/一致**）、`v160-03-safe-subarea-metrics.png`、`v160-04-camera-refused-top.png`（**无路径** + start_not_passable/0.1129m/最近[18,13]/83 cells）、`v160-04-camera-refused-metrics.png`、`v160-05-v3-unsafe-top.png`（⚠ UNSAFE 32 cells/2.9386m/0.0799m/unknown1/3.125%/237/1.7ms）、`v160-05-v3-unsafe-metrics.png`、`v160-06-safe-replan.png`、`v160-07-main-again.png`。UI XML `ui-*-texts.xml`；logcat `tmp-03-safe-subarea.log`/`tmp-04-camera-refused.log`/`tmp-05-v3-unsafe.log`/`tmp-replan.log`/`v160-logcat-final-all.txt`。
- **回归 quick**：安装启动正常、主界面、更多、稠密重建页、三个近场页、重规划、返回主界面均正常；无崩溃/OOM；v14 的 KLT 标定页/检测/其他旧页未在本轮逐页重跑（v14 artifact 冻结、v15 回滚后仅编译通过；未跑 v14 标定设备回归）。

## 4. 证据 / artifacts
`artifacts/v16.0.0-ondevice-esdf-planner/`：
- `xunjing-mono-slam-16.0.0-release.apk`（arm64 clean，151,436,136 B，`5cc3b784…`）；`benchmark/xunjing-mono-slam-16.0.0-x86_64-bench.apk`（185,693,630 B，`56deb4c4…`）。
- `README_V16_ONDEVICE_ESDF_PLANNER.md`、`verification.json`、`BUILD_INFO.json`、`EVIDENCE_INDEX.md`、`SHA256SUMS.txt`。
- `device-run/`：10 截图、UI XML、logcat、`v160-session-api35-060746.log`（最新一次 30 行）、`v160-session-first-run-060329.log`、`logs_pulled/`（all sessions）、`v160-meminfo.txt`、`v160-proc-status.txt`、`device-results.json`、`device-run-summary.json`。
- `docs_reference/ondevice_planner/`：euroc-eval task-70 `reference_planner.py`、`reconstruction.json`、`ONDEVICE_PLANNER_SPEC.md`、`expected_vectors.json`、`README.md`；`docs_reference/v15_unpublished_source/`（v15 回滚前快照 7 文件）。
- `scripts/`：`rollback_v15.py`、`fix_rollback_remnants.py`、`patch_v16_spatial.py`、`OnDeviceEsdfPlanner.java`（源副本）、`PlannerTest.java`、`drive_v16.py`、`collect_v16_results.py`、`verify_planner_vectors.py`、`compare_paths.py`、`dump_grids.py`、`jvm-planner-test.txt`、构建日志、`finalize-v16-release.py`。
- 旧 artifacts：v8 57/57、v7 75/75、v0.2–v4.1 317/317、v5 76/76、v5.1 57/57、v6 84/84、v9 57/57、v10 65/65、v11 69/69、v12 93/93、v13 99/99、v14 130/130 全部冻结未改；v15 研究归档 17 files 未动；旧 APK/bench hash 未改。
- 集成文档：`README_SLAM_INTEGRATION.md`、`.toolchains/logs/toolchain-manifest.txt` 已追加 v16 说明（v8 推荐稳定、v14 标定冻结、v15 负面未发布、v16 导航实验）。

## 5. 未测 / 限制（如实）
- **Mi8SE/任何真机、arm64 运行未测**（arm64 仅 clean 构建+校验）；**仅 API35 AVD**；其他 API/分辨率未测；真机性能未测（AVD 单次耗时）。
- 仅内置离线 EuRoC 近场 DEMO 网格（3 场景）；**非实时相机/非实时建图/非真机导航**；不驱动设备；不保证安全；不是 VIO/标定；重力/米制来自离线 GT 锚定。
- 固定起点/固定 goal 场景（S0→[93,64]、相机→S0）；**交互点选目标未启用**（重规划按钮/预设目标可用）；未实现 clearance-preserving 平滑（原始 A* 路径；host 可选平滑 5.9923 m 非验收项）；未实现动态重规划/多场景合并。
- v3 路径以现有黄色路线+红字 UNSAFE 警示显示（未单独改红路线）；相机拒绝页无路径。
- 回滚为源码与编译验证；**未重跑 v14 标定设备回归**（v14 artifact 冻结、未改）；`OnDeviceCalibActivity` 输出 JSON version 仍 14.0.0/23（见 §1）。
- 日志 ZIP 导出等 v8 旧功能未在 v16 重测；本轮仅 quick 回归 launch/main/DenseMap/nearfield。

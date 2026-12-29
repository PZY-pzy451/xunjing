# v18.0.0 / code27 — 近场 ESDF 交互式选目标（tap→cell / 预设 goal / 可达·不安全·异comp 拒绝）+ 可选 clearance-preserving 平滑

> **版本 18.0.0 / code27**（基于 v17.0.0/code26）：v16 on-device EDT/ESDF+A* 规划器新增**交互式 goal 选择**：点 2D 地图→cell；预设 goal（默认 G0 / 可达 G1 [60,30] / 不安全 [34,22] / 异comp [20,57]）；S0→任意 goal A*；`goal_not_passable`/`unreachable`/`start_not_passable`/`out_of_bounds` 正确拒绝不画路径；相机起点 `start_not_passable` 优先；v3 unsafe 对比保留；**可选 clearance-preserving LOS 平滑开关（默认关）**，与 host/task-74 向量/路径 sha 完全一致。
> **v8 仍推荐稳定版；v14 标定实验冻结；v16 ESDF 保留；v17 回环离线页保留；v15 未发布研究未动（17 files）；旧 artifacts 全冻结。** 仅 **API35 AVD xj_api35_x（Android 15 x86_64 2048MB 1080×2340）** 实测；**Mi8SE/真机、arm64 运行未测**；仅内置离线 DEMO 网格；非实时相机/不驱动设备/非导航安全；无 GT/不算 ATE。

## 1. 实现
- `OnDeviceEsdfPlanner.java`（纯 Java，v18）：
  - **判定顺序（task-74）**：`out_of_bounds`（start 或 goal 越界；无路径/expanded 0，不 clamp）→ `start_not_passable` → `goal_not_passable` → **start==goal → ok（1 cell/0m/expanded 0）** → A*（无路径→`unreachable`）。
  - `goal_not_passable` 原因细分：`goal_inflated`（free但 EDclearance<r）/`goal_unknown`/`goal_occupied`；`start_not_passable` 原因：`start_insufficient_clearance`（相机 0.1129m<0.30m）/`start_unknown`/`start_occupied`；`unreachable` 带 start/goal 连通块大小（S0 comp414；[20,57] comp211；[18,13] comp83）与 expanded。
  - **平滑**（port 自 host `smooth_cells`/`smooth_esdf`/`smoothed_audit`；`pyRound` half-even 复现 Python round）：`line_cells` n=int(max(|dx|,|dy|)*2)+1、round(x0+(x1-x0)*k/n) 去重；贪心 line-of-sight 短接；strict 模式 allowed = free && edt>r && **edt ≥ 原始最小 edt−1e-9**；v3 模式 allowed=state!=2；**min clearance/unknown 按平滑线所有 line cells 审计**（非仅 waypoint）；`raw/min/expanded` 保留；原始 A* 仍默认。
  - 全部既有能力保留：精确 Felzenszwalb EDT、严格 `edt_cells>3.75681`、A* 8邻接不切角/clearance 惩罚/octile/tie(f,g,seq,x,y)/neighbor order；host `current_path` 规划前移除、仅 host_reference 对照。
- `SpatialMapActivity.java`（近场页）：
  - **点 2D 地图选 goal**：`SpatialGridView.onTarget(world)` 给 cell 中心 world；`nearfieldCellFromWorld()` 用 `s=(p-origin)·u; t=(p-origin)·v; s<0||s>=cols*cu||t<0||t>=rows*cu → null/out_of_bounds；i=floor(s/cu); j=floor(t/cu)`（不 clamp；不合法不改变当前 goal/路径）。
  - **预设按钮（Button）**：`默认 G0 [93,64]`（相机/v3 场景为 `默认 S0 [35,22]`）、`可达 G1 [60,30]`、`不安全 [34,22]`、`异comp [20,57]`；`清除目标`/`预设目标`/`重新 on-device 规划（当前 goal）` 保留；`平滑：关（原始 A*）` ↔ `平滑：开（clearance-preserving LOS）`。
  - 结果文本按状态：可达（cells/长度/min clearance/unknown/expanded/耗时 + host/task-74 对照 `一致/有差异` 或 `自选 goal：无 host 参考`；平滑时显示航点/线审计/原始值）；`goal_not_passable`（reason/clearance/state，无路径/expanded 0）；`unreachable`（goal_comp/start_comp/expanded，无路径）；`start_not_passable`（start clearance/reason，任意 goal 优先拒绝，无路径）；`out_of_bounds`；v3 `⚠ UNSAFE` 对比。**目标拒绝时 `current_path.reached=false` → gridView 只画 goal 标记、不画任何路径。**
  - 版本 18.0.0/27；`libmono_slam 18.0.0`；Help/DenseMap 文案更新；v17 回环页保留；v14/检测代码未改。
- 构建：**bench `185,873,918 B / bc05b14bd2c2974429a142f4f05fb54b98dd94932a838ffb0779f34d04b0b6e6`**（API35 实测）；**arm64 clean `151,583,662 B / 6b01f7f9e46067d23d6c979bdc807e9b1fdc3e8a05e244cdb26201e2a7c64332`**（未跑 arm64/真机）；ON_CREATE `v18.0.0-x86_64-bench code=27`。

## 2. 与 host/task-74 向量对拍（JVM 纯规划器 + 设备）
- task-74 `goal_vectors.json`（32 vectors / 189 checks）+ `ONDEVICE_GOAL_SPEC.md` 已归档 `docs_reference/ondevice_planner/`；Java 移植 JVM 对拍：**G0 raw 64 cells/6.25471m/.33880/0/324 sha16 `8e25429adb8e834a`**；**G0 smooth 5 waypoints/5.99232m/.33880/0/82 line cells.. sha16 `78912936ef7aa2ac`**；**G1 [60,30] raw 26/2.26099/.33880/0/82 sha16 `7058d70628fbd2fa`**；**G1 smooth 3wp/2.13918/.33880/0/32 sha16 `de7085ee6694a6ed`**；[80,50] raw 50/4.70674/.32925/0/260；smooth 4wp/4.43871/.32925/0/60 sha `cac06871f13f5280`；**v3 raw 32/2.93858/.07986/1unk/237 sha `9f4378d64836a1d5`**；**v3 smooth 6wp/2.73472/.07986/unk2(5.71%)/35 line/237 sha `9bfb640f0d9e0bc9`**；**S0→S0 ok 1 cell/0m/.3388/0/exp0 sha `2f5e5ceb3200d519`**；**[34,22] goal_not_passable exp0（goalClear .28792m<.30，goal_inflated）**；**[20,57] unreachable exp414 goalComp211**；[18,13] unreachable exp414 comp83；[64,29] goal_unknown→goal_not_passable exp0；[50,40] goal_occupied→goal_not_passable exp0；[94,30] out_of_bounds exp0；camera [32,2]→任意（G0/G1/[34,22]/[20,57]/[64,29]/[50,40]/[93,65]）→start_not_passable exp0；camera→[94,30]→out_of_bounds。JVM 输出 `scripts/task74-jvm.txt`/`goal-vectors-jvm.txt`。
- 实际设备（最终 API35 运行，14 状态；`device-run/device-results.json`）：

| 状态（API35） | goal | source | 结果 | 耗时 |
|---|---|---|---|---:|
| S0→G0 raw | [93,64] | preset_default | **ok 64 cells/6.2547m/.3388/unk0/exp324**；host 一致 | 2.05 ms |
| S0→G1 [60,30] raw（可达自定义） | [60,30] | preset_reachable | **ok 26 cells/2.2610m/.3388/unk0/exp82**；task-74 一致 | 2.67 ms |
| G1 smooth（平滑开） | [60,30] | smooth_toggle | **ok 3 wp / 线审计32格 / 2.1392m/.3388/unk0/exp82**；task-74 一致 | 2.34 ms |
| S0→G0 smooth | [93,64] | preset_default | **ok 5 wp / 线审计82格 / 5.9923m/.3388/unk0/exp324**；host 一致 | 6.29 ms |
| **点选 [62,20]（unknown）** | [62,20] | tap | **goal_not_passable（goal_unknown）exp0；无路径** | 0.69 ms |
| **点选 [32,8]（occupied）** | [32,8] | tap | **goal_not_passable（goal_occupied）exp0；无路径** | 0.74 ms |
| **点选 [16,60]（comp211，异comp）** | [16,60] | tap | **unreachable；expanded414；goalComp211；无路径** | 2.58 ms |
| 相机 [32,2] → S0 / G1 / [34,22] / [20,57] | 各自 | preset | **全部 start_not_passable exp0（start 优先于任意 goal）；无路径** | 5.47/2.12/1.66/1.73 ms |
| v3 默认 CAM→S0 raw | [35,22] | preset_default | **32 cells/2.9386m/.0799/unk1/exp237**；host 一致 | 1.07 ms |
| v3 默认 smooth | [35,22] | smooth_toggle | **6 wp / 2.7347m/.0799/unk2(5.71%)/35线/exp237**；host 一致 | 4.26 ms |
| v3 G1 raw（自选，对比） | [60,30] | preset_reachable | 35 cells/3.4428m/.0799/unk4/exp129；无 host 参考（UNSAFE 对比） | 1.41 ms |

- 所有事件 `input=occupancy+states_only asset_current_path_removed=true`；`host_match=true` 对全部有 host/task-74 参考的预设/默认/相机/v3 默认；自选 tap/v3 G1 无 host 参考（如实）。
- **交互/预设说明（如实）**：① 自动化首次用子串匹配误点了 hint 文本（不是 App 按钮缺陷）；改为 **`text==按钮文字` 的 Button 节点**后：`可达 G1 [60,30]`、`默认 G0 [93,64]`、`不安全 [34,22]`（相机场景）、`异comp [20,57]`（相机场景）、`平滑` 开关、v3 默认均触发并更新 goal。② **安全场景 `不安全 [34,22]` 按钮未在最终自动化里单独点中**（inflated goal_not_passable 由 task-74/JVM 向量 + 相机场景该按钮已更新 goal→start_not_passable + 点选 [32,8]/[62,20] 覆盖 goal_not_passable 证明）；③ **点选**：[62,20] unknown、[32,8] occupied、[16,60] 异comp 均经真实屏幕点选（由截图网格 bbox 反算 cell→像素）；**可达点选**：首轮 v18 运行点黄线曾成功 goal [69,35] → ok 35 cells/3.1451m/.3388/unk0/exp122（当时 stdout 记录；该槽位截图/log 随后被误触 v3 场景的 v18b 运行覆盖，未保留独立文件）；最终轮点选目标因 bbox 映射偏差落到 [62,20]（goal_not_passable）。可达自定义 goal 由预设 G1 raw/smooth 实测覆盖。④ **out_of_bounds 与 S0→S0** 由 JVM/task-74 向量验证；UI 侧 GridView 只会发出格内点，Activity 对越界 world 返回 out_of_bounds 且不改 goal（未在 UI 触发越界，因 GridView 不产生）。
- 内存：末次 `dumpsys meminfo` **PSS 123,662 kB / TOTAL RSS 222,444 kB / swap PSS 661 kB**；proctstatus 未取到（收尾时 `$pid` 变量名冲突；仅 PSS/RSS）；**无 FATAL/OOM/Fatal signal**（全部 logcat/tmp 检查）。
- 截图/证据：`device-run/` 34 png（每状态 top+metrics；含 [62,20]/[32,8]/[16,60] 无路径拒绝、G1 raw/smooth、G0 smooth、相机4状态、v3 raw/smooth/G1）、`v180-ui-*.xml`、`v180-logcat-*.txt`、`v180-logcat-final-all.txt`、`device-results.json`、`v180-meminfo-after.txt`；`stale-v18b-invalid-v3-scene/` 保存 12 个被排除的旧 v18b 误触 v3 场景文件（**不作 v18 安全场景证据**）。未拉到 session 日志（收尾前 emulator 已停；逐状态 logcat 已存）。`docs_reference/ondevice_planner/` 更新为 task-74 全套（goal_vectors.json 141KB、ONDEVICE_GOAL_SPEC.md、reference_planner.py 新、goal_vectors_run.log；v16 旧文件保留）。
- 回归 quick：v17「回环优化（离线·实验）」页可打开（未重跑 73s loop；截图 `v180-91-v17-loop-page.png`）；主界面/更多/回环页正常；**v16 ESDF 页被 v18 增强（非回归）**；v14/检测代码未改；旧 artifacts 全冻结（v8 57/57、v14 130/130、v16 84 files、v17 192 files、v15 17 files 未动）。

## 3. 未测 / 限制
- 物理 Mi8SE/任何真机、arm64 运行（仅 clean 构建）；其他 API/分辨率；实时相机/在线导航；其他地图/数据集；交互点选**inflated [34,22]** 的 UI 直接实测（JVM/task-74 + 相机 preset 证明）；out_of_bounds/S0→S0 的 UI 实测；v17 回环 73s 重跑（未重跑）；v14 标定设备回归未重跑；session 日志未归档；平滑仅 LOS 短接（未做其他平滑/时间参数化）；仅内置离线 DEMO 网格；AVD 单次耗时（安全/拒绝 0.69–6.29 ms，含 EDT/诊断/A*；非真机性能结论）；无 GT/不算 ATE/非导航安全。
- 已知：v18b 有一轮因起始页残留 v3 场景而无效（已隔离 `stale-v18b-invalid-v3-scene/`，未作为证据）；首轮可达点选 [69,35] 原始文件被覆盖（仅运行输出记录）；最终轮 tap 目标 [62,20]/[32,8]/[16,60] 与预期 cell 偏差由网格 bbox 反算带来的 ±1–10 格误差（状态仍真实：unknown→goal_not_passable、occupied→goal_not_passable、comp211→unreachable）。

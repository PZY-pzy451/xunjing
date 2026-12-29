# v18.0.0/code27 — API 29 验证（现有 v18 bench，不改 APK / 旧 artifacts）

> **目标**：用既有 `xj_api29_x` AVD（Android 10 / API 29 / x86_64 / 2048MB / 1080×2340）验证**现有 v18 bench**（`artifacts/v18.0.0-ondevice-esdf-goalselect/benchmark/xunjing-mono-slam-18.0.0-x86_64-bench.apk`，185,873,918 B，sha256 `bc05b14bd2c2974429a142f4f05fb54b98dd94932a838ffb0779f34d04b0b6e6`；**未改 APK**；旧 artifacts 未动）→ 新证据 `artifacts/v18.0.0-api29-validation/`。**v8 推荐稳定；v14 标定冻结；v16/v17/v18 artifacts 未改；v15 研究未动。**
> **结论**：API29 上 v18 启动正常（`ON_CREATE v18.0.0-x86_64-bench code=27`）；**近场 ESDF 可达/平滑/tap 拒绝核心状态全部跑通，指标与 API35 逐项一致（host=true）**；耗时 API29 与 API35 同量级（单次 AVD，波动，仅记录）；**无 FATAL/OOM**。**v17 回环运行未在 API29 测试**（按 lead 限时收尾跳过；v17 仅 API35 证据）。**camera G1/unsafe 与 v3 smooth 在 API29 本轮未取得 ESDF 事件**（session 仅含 camera 默认→start_not_passable 与 v3 默认 raw），如实标未验证；API35 已覆盖。Mi8SE/arm64 运行未测。

## 1. 设备/构建/启动
- `xj_api29_x`：Android 10 / API 29 / x86_64 / 2048MB；物理 1080×2340 @440dpi。
- 安装 v18 bench（sha 如上，未改）→ 启动 `MonoSlamActivity`：`ON_CREATE v18.0.0-x86_64-bench code=27`；安装/启动无 FATAL/OOM。
- API29 UI 布局与 API35 不同（hint 换行更多 → 预设按钮在顶部滚动时 y≈1897–2189）；本轮以 API29 UI dump 坐标（`ui-safe-top2.xml`）驱动，全部状态用真实按钮/屏幕点选。

## 2. API29 实测（session `session_20261229_075221.log`，10 条 `SPATIAL_ONDEVICE_ESDF`；logcat 逐状态）
| 状态 | API29 结果（metrics） | API29 耗时 | API35 对照（同 bench） |
|---|---|---:|---|
| S0→G0 raw（默认） | **64 cells / 6.2547 m / .3388 m / unk0 / exp324 / comp414**；host=true | **9.95 ms**（首次） | 64/6.2547/.3388/0/324；2.05 ms（API35） |
| S0→G1 [60,30] raw | **26 cells / 2.2610 m / .3388 / 0 / exp82**；host=true | **0.92 ms** | 26/2.2610/.3388/0/82；2.67 ms |
| G1 smooth（平滑开） | **3 wp / 线32 / 2.1392 m / .3388 / 0 / exp82**；host=true | **2.12 ms** | 3/32/2.1392/.3388/0/82；2.34 ms |
| S0→G0 smooth | **5 wp / 线82 / 5.9923 m / .3388 / 0 / exp324**；host=true | **1.25 ms** | 5/82/5.9923/.3388/0/324；6.29 ms |
| tap [62,15]（unknown） | **goal_not_passable / goal_unknown / exp0 / cells0 / 无路径** | 0.76 ms | API35 tap [62,20] unknown → goal_not_passable exp0 |
| tap [16,61]（comp211 异comp） | **unreachable / expanded414 / goalComp211 / cells0 / 无路径** | 0.83 ms | API35 tap [16,60] comp211 → unreachable exp414 |
| tap [32,8]（occupied） | **goal_not_passable / goal_occupied / exp0 / cells0 / 无路径** | 0.61 ms | API35 tap [32,8] occupied → goal_not_passable exp0 |
| 相机起点场景默认 S0 | **start_not_passable / exp0 / cells0 / 无路径**（start_clear 0.1129m；host=true） | 0.65 ms | 同 |
| v3 默认 CAM→S0 raw | **32 cells / 2.9386 m / .0799 m / unk1 / exp237**；host=true（⚠ UNSAFE 对比） | 2.94 ms | 同 |

- **API29 vs API35**：所有已取得 ESDF 事件的**路径指标（cells/len/min/unknown/expanded/goalComp/host_match）与 API35 完全一致**（纯 Java 规划器确定性）；**耗时**：API29 首次 9.95ms（含冷启动/JIT），后续 0.92–2.94ms；API35 为 2.05/2.67/2.34/6.29/1.07ms 等 — 同量级、单次 AVD 波动，**非性能结论**。tap 目标 cell 因 API29 网格像素映射不同为 [62,15]/[16,61]（API35 为 [62,20]/[16,60]），但状态/expanded/goalComp 一致（unknown→goal_not_passable exp0；comp211→unreachable exp414）。
- **未取得 ESDF 事件/未验证（如实）**：camera 场景 G1 [60,30] 与 unsafe [34,22] 按钮在 API29 本轮无 ESDF 日志（session 仅有 camera 默认→start_not_passable；可能为返回后滚动/坐标偏差导致点击未命中）；v3 smooth 亦无 ESDF 事件（session 仅 v3 默认 raw）；**camera 默认 start_not_passable 与 v3 raw 已验证**。以上 API35 均已覆盖（v18 API35 artifact）。**v17 回环页/73s 运行未在 API29 测试**（按 lead 限时要求跳过；仅 API35 证据）。**v17 回环页未开**。
- 内存/稳定：末次 `dumpsys meminfo` PSS/RSS 见 `v18api29-meminfo*.txt`；`/proc` **VmRSS 216,720 kB / VmHWM 225,084 kB**（末次进程，含近场页）；**无 FATAL/OOM/Fatal signal**（全部 logcat/tmp 检查 0）。
- 证据：`device-run/` 32 张 png（API29 1080×2340：各状态 top+metrics、camera/v3 截图、当前 v3 结果截图等）、`v18api29-ui-*.xml`（含 `ui-safe-top2.xml` 按钮坐标）、`v18api29-logcat-*.txt` + `v18api29-logcat-final*.txt`、`logs_pulled/session_20261229_075221.log`（11 条 ESDF 事件；含 elapsed 8.60/9.95/0.92/2.12/1.25/1.34/0.76/0.83/0.61/0.65/2.94ms）、`device-results.json`、`v18api29-meminfo*.txt`、`v18api29-proc-status.txt`。
- 说明：本轮前半段有一次导航到 DenseMap 位置不对（未到近场页）后修正为 scroll-top→S0；`v18api29-current.png`/`ui-current*.xml` 为调试快照。API29 上 `uiautomator dump` 较慢；按钮坐标来自真实 UI dump（`ui-safe-top2.xml`），非猜测。
- **未测/限制**：物理 Mi8SE/真机、arm64 运行；API29 上 camera G1/unsafe、v3 smooth、out_of_bounds/S0→S0、v17 回环页/运行；v14 标定回归；其他分辨率/地图；实时相机；无 GT/不算 ATE。仅 API29 AVD x86_64；v8 推荐稳定；旧 artifacts/APK 未改。

# v8.0.0（稳定版）— API 29 + 1080×2244 验证（家庭检测 / v7 map prior / 旧 UNet·近场 DEMO / 日志 ZIP）

> **只做验证，不改 APK / 不改旧 artifacts。** 被测对象：**v8.0.0 / code17 稳定版** bench `artifacts/v8.0.0-home-indoor-det/benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk`（184,251,545 B，sha256 `c7c0b68798ccf1c4ac87ad6f862434abfc89238d6e3db14f1f49b2c1a1e698e8`；**APK 未改**）。新证据在 `artifacts/v8.0.0-api29-1080x2244-validation/`；v7/v8/v9/v10/v11/v12/v13/v14 artifacts 及 v15 未发布研究归档均未改（v8 57/57、v14 130/130 等校验见 `verification.json`）。**v8 仍为推荐稳定版；v14 仍为最新实验版（KLT 仍 FAIL+诊断）；v15 角度归一化为未发布负面研究（不涉及本验证）。**
> **环境**：既有 AVD `xj_api29_x`（Android 10 / **API 29** / x86_64 / 2048MB；物理 1080×2340 @440dpi）。`adb` 显示 `ro.build.version.sdk=29`、`Android 10`、`Android SDK built for x86_64`；应用 `ON_CREATE v8.0.0-x86_64-bench code=17`。**无 FATAL / OOM / Fatal signal**（全部 logcat 检查为 0）。
> **结论**：v8 稳定版在 API29 可正常安装/启动；**家庭检测 5 样例全部跑通，框数/类别与 API35 v8 完全一致（29 框/5 图，3/8/6/8/4）**；v7 地图 prior（1,311,392 B）冷加载成功，**帧 0 priorAtt=true/priorOk=true/priorMatch=76/priorInl=69/priorKfs=20/priorMs=707.9 ms；120/120 tracking、firstTrack=0、resets=0；自动 on-device 40/40 KFs V=26162/T=44934/P=26162、13,437 ms**；旧仓库 UNet 语义页（旧演示，748.8 ms 7 类）与近场安全 ESDF DEMO（S0 64 cells/6.2547m/min clearance 0.3388m）均可打开；日志导出 ZIP（12,527 B/10 条目）成功；**`wm size 1080x2244`（override，density 440）下家庭检测 5 样例全部可点/可切换、结果与布局无裁剪（截图 1080×2244）**；测试后已 `wm size reset` 回 1080×2340。**未测：物理 Mi8SE/arm64 运行、API35 的 1080×2244、真机 CPU 性能结论**。

## 1. 设备/安装/启动
- AVD `xj_api29_x`：Android 10 (API 29)，x86_64，2048MB；物理 `1080x2340` / density `440`。
- 安装 `adb install -r` v8 bench（sha 如上）→ 启动 `MonoSlamActivity`（`ON_CREATE v8.0.0-x86_64-bench code=17`）；启动后主界面/更多页/检测页正常；`v8api29-00-launch.png`、`v8api29-01-main.png`、`v8api29-16-main-1080x2244.png`。
- 注：首次启动进入了稠密重建页（AVD 既有状态），返回主界面后一切正常；非崩溃。`am force-stop` 后新进程（如 wm2244 输出 pid 8308）启动正常。

## 2. API29 家庭检测（1080×2340）— 与 API35 v8 对照（仅记录，不严格性能比较）
入口：更多 →「● 家庭室内物品检测（真实 COCO 24 类）」；打开后自动推理样例 540502，再点 4 个样例按钮。数值来自 AppLog `HOME_DET`（session `20261229_002905`）与页面/截图（UI 文本与 Log 一致；单位 ms）。

| 样例 | 图 | API29 1080×2340 总耗时（前向/加载）| 框数 | 类别计数 | API35 v8 参考总耗时 | 框数 |
|---|---|---|---|---|---|---|
| 540502 厨房 | 640×427 | **654.6**（fwd 616.8；load 35.8；cached=false）| 3 | 餐桌1、微波炉1、冰箱1 | 606.2（首次）| 3 |
| 037740 书桌/起居 | 640×480 | **443.1**（402.2）| 8 | 椅子1、沙发1、盆栽1、餐桌1、电视2、鼠标1、书1 | 118.1（缓存）| 8 |
| 445658 厨房 | 640×427 | **267.7**（214.9）| 6 | 微波炉1、烤箱2、冰箱1、瓶子1、碗1 | 115.6 | 6 |
| 000632 卧室 | 640×483 | **95.3**（92.5）| 8 | 椅子1、盆栽2、床1、电视2、书2 | 104.3 | 8 |
| 571804 卫生间/展示 | 640×426 | **352.6**（348.0）| 4 | 瓶子1、杯子1、碗2 | 135.5 | 4 |
- **合计 29 框/5 图（3/8/6/8/4）；框数、类别与 API35 v8 完全一致**（模型/阈值/输入相同；输出确定性一致）；meanConf .510/.601/.646/.528/.442（同 API35）。所有样例 `cached=true`（除首个）；post=0.1–0.2 ms。
- **耗时**：API29 AVD 较慢且波动大（缓存 95.3–443.1 ms vs API35 104.3–135.5 ms；首次 654.6 vs 606.2 ms；API29 load 35.8 ms vs API35 290.2 ms，加载口径/系统差异，仅记录）；**不作严格性能结论**（AVD/冷热/负载差异；真机未测）。页面 UI 文本与 AppLog `total_ms`/`fwd_ms` 一致。
- **内存**：API29（`dumpsys meminfo` 的 `TOTAL:` 行；API29 输出与 API35 的 `TOTAL PSS` 文本不同）：首个样例后 **PSS 190,329 kB**（swap 509）；5 样例后 **184,031 kB**（swap 464）；测试末（wm 恢复后检测页）**PSS 202,516 kB**（swap 519）、`/proc/<pid>/status` **VmRSS 301,456 kB / VmHWM 324,632 kB**。API35 v8 参考：PSS 213,530 kB / RSS 304,720 kB（首个样例后；仅记录）。内存量级相当；AVD 时点不同不作严格回归。
- 截图：`v8api29-02-home-det-initial.png`、`v8api29-03-home-det-{540502,037740,445658,000632,571804}.png`；UI XML `ui-04-home-det.xml`、`ui-07-home-det.xml`、`ui-home-*.xml`；logcat `v8api29-logcat-home-det.txt`；**无 FATAL/OOM**。
- 注：`v8api29-03-home-det-540502.png` 与 initial 同尺寸（首次页面截图）；无重跑/伪造。

## 3. v7 地图持久化/跨会话 prior（API29 v8）
- map：v7 artifact `slam_map_saved.bin`（**1,311,392 B**，sha256 `22d1f6dc56258c6569d7dd9df91ea331fb67c538878aa04ea9fcf25870a76cea`）push 到 `/storage/emulated/0/Android/data/com.xunjing.slam/files/mono_maps/slam_map.bin`（设备端 sha 一致；目录已有旧 map 子目录）。
- 更多页开「加载旧图重定位（实验）：开」（建库=关）→ `离线回放演示（EuRoC 真实帧 · 自动保存）`（120 帧；session `20261229_002905` + logcat `v8api29-logcat-map-replay.txt`）：
  - `MAP_LOAD_AT_ENGINE {"ok":true,"bytes":1311392,"relocEnabled":true,...}`（mapLoad=true, slamFlags=4, reloc=1 orb1000/try20/db150/every6, prior minMatch30/minInlier25）
  - **帧 0：mapLoaded=true loadedLm=780 loadedKf=20 priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=707.9 ms recoveries=1**
  - **REPLAY done processed=120 poses=120 trackingFrames=120 elapsedMs=5352 replayFps=22.42 firstTrack=0 resets=0 initAttempt=0 initRestarts=0**；REPLAY_DONE kfStored=39 mapLoaded=true priorAttTotal=1 priorOkTotal=1 priorMsTotal=707.9
  - 自动保存 map：335,434 B / 1577 points / 120 poses / 40 keyframes；**自动 on-device：40/40 KFs，V=26162 T=44934 P=26162，13,437 ms（depth 10,308 / align 472 / TSDF 1,408 / MC 43），自动打开 3D 查看器**（DENSE_GEOM_LOADED V=26162/T=44934/P=26162, load 219ms）。
  - 对照 API35 v8：prior 帧0 76 match/69 inl/20 KFs/613.2ms；120/120 tracking；on-device 29,076V/50,778T/15,549ms（v7）或 v8 回归 40/40 KFs；AVD 间差异仅记录（API29 单次 707.9ms/13,437ms）。**同相机/同段/已见位置 120 帧回放**，不是跨场景/任意视角泛化；无 GT/ATE。
  - 截图：`v8api29-05-more-scrolled.png`、`v8api29-06-map-load-on.png`（加载旧图=开）、`v8api29-07-replay-mid.png`、`v8api29-08-replay-after.png`、`v8api29-08b-after-replay.png`；events/logcat 见证据。
  - 之前 AVD 的 mono_maps 目录有旧 `map_20261228_115803` 与旧 session；本次 push 覆盖 `slam_map.bin`（sha 与 v7 一致）后加载该 prior。

## 4. 旧仓库 UNet 语义页 / 近场 ESDF DEMO（确认旧页保留可用）
- **仓库语义识别（实验 · 旧演示）**：更多 → 该入口 → 页面标题「仓库语义识别（实验 · 旧演示）」+旧演示说明；自动跑样例 085：**748.8 ms**（pre 44.5 / DNN 693.5 / post 4.8；load 6.1；首次）7 类逐像素分割；页面列出样例 085/092/099（未逐个点跑，默认 085 已跑）；截图 `v8api29-09-unet-old-demo.png`；logcat/session 显示打开；无崩溃。旧模型/资产未改（v8 artifact 同）。
- **近场安全 ESDF（内置 DEMO）**：更多 → 稠密重建 → 近场安全 ESDF 区（`安全子区（S0）`、`相机起点（拒绝）`、`v3 不安全对比`）+ `● 稠密地图路线（内置 DEMO · ESDF 路径演示）`：
  - 打开稠密地图路线 demo →「空间导航」页 `内置稠密地图路线（仅演示）· 已观测地面块 ESDF 路径…`（截图 `v8api29-10-nearfield-demo.png`）。
  - 打开 `安全子区（S0）` →「空间导航」页 `近场安全 ESDF（内置 DEMO）· 仅已观测安全子区 · 重力/米制 GT 仅离线锚定 …`；文本：S0 [35,22]（距相机 1.615 m 最近安全块）→ [93,64]；**64 cells / 6.2547 m / 最小间隙 0.3388 m / unknown 0**；相机起点 clearance 0.113 m < 0.30 m 拒绝说明保留；截图 `v8api29-10b-nearfield-s0.png`。
  - 未另行点 `相机起点（拒绝）`/`v3 不安全对比` 按钮（旧页文本仍显示拒绝说明）；非导航安全用途；不驱动设备。
- **日志与诊断/导出 ZIP**：主界面「日志与诊断」→ 页面含 session/设备/最近事件 →「导出 / 分享日志包 ZIP」；生成 `xunjing-logs-20261229_054442.zip`（**12,527 B，10 条目**）：`events.log`（86 行：HOME_DET 6、MAP 2、REPLAY 3、ONDEVICE 11、SEG 3 等）、5 个旧 session 日志、`diagnostics.txt`、`device.json`、`crash.log`、`README.txt`；已 pull 为 `device-run/v8api29-logs-export.zip`、`api29-events.log`；截图 `v8api29-11-logdiag.png`、`v8api29-12-log-export.png`。**该 ZIP 导出于 1080×2244 重跑之前**（wm2244 的 HOME_DET 事件在 `session_20261229_054632.log`，未包含在此 ZIP）。

## 5. `wm size 1080x2244`（API29；density 440）
- `adb shell wm size 1080x2244` → `wm size`: `Physical size: 1080x2340` / **`Override size: 1080x2244`**；`wm density`: `Physical density: 440`（未改 density；记录 `v8api29-wm-size.txt`）。测试完成后 `wm size reset` → 回 `Physical size: 1080x2340`、density 440。
- 重跑家庭检测 5 样例（session `20261229_054632`；截图均为 1080×2244）：样例 540502 **856.0 ms**（fwd 568.6；load 283.7；cached=false）3 框；037740 **310.0 ms** 8 框；445658 **440.5 ms** 6 框；000632 **214.5 ms** 8 框；571804 **266.5 ms** 4 框 → **29 框/5 图，类别/框数同 2340 与 API35**；5/5 按钮点击生效（每次切换样例并重算，截图+AppLog 一一对应）。
- **布局**：标题/说明完整；5 个样例按钮可见且全部可点（bounds [33,364]–[1047,554]，1080×2244 内）；图片与检测框完整显示；结果行 [33,1776]–[1047,2112] 在屏内（底 2112 < 2244）；类别列表在结果下方可滚动（截图首屏可见“共 8 框 · 5 类 + 椅子…”，其余项需下滑）；**无裁剪/重叠/不可点**；截图 `v8api29-15-after-wm-size.png`、`v8api29-16-main-1080x2244.png`、`v8api29-17-home-1080x2244-{540502,037740,445658,000632,571804}.png`；UI XML `ui-46-home-2244.xml`、`ui-48-home-2244-after-*.xml`。
- 内存（wm 2244 时点快照未完整取得；恢复 1080×2340 后检测页）：PSS 202,516 kB（swap 519）／VmRSS 301,456 kB／VmHWM 324,632 kB；仅记录。
- **API35 1080×2244 未测**（可选；时间盒内未做）；真机 1080×2244 未测。

## 6. 日志 / 无崩溃 / 证据
- logcats：`v8api29-logcat-home-det.txt`（2.6 MB）、`v8api29-logcat-map-replay.txt`（2.7 MB）、`v8api29-logcat-oldpages-logs.txt`、`v8api29-logcat-nearfield.txt`、`v8api29-logcat-wm2244.txt`、`v8api29-logcat-export-nearfield.txt`、`v8api29-logcat-final-all.txt`（5.6 MB）：**FATAL EXCEPTION=0、OutOfMemoryError=0、Fatal signal=0**。
- sessions：`v8api29-session-1080x2340-home-map-oldpages.log`（`session_20261229_002905.log`，59 行→含 HOME_DET 6/MAP/REPLAY/ONDEVICE/NAV/SEG 等）、`v8api29-session-1080x2244-home.log`（`session_20261229_054632.log`，16 行：HOME_DET 6 + open）、`api29-events.log`、`v8api29-logs-export.zip`；`logs_pulled/` 含全部设备 session 日志。
- 截图 29 张（`v8api29-*.png`；1080×2340 或 1080×2244）；UI XML（`ui-*.xml`）；meminfo（`v8api29-meminfo-*.txt`、`v8api29-proc-status.txt`）；`v8api29-wm-size.txt`；脚本 `scripts/`（驱动/阶段脚本，含 1080×2244 与 nearfield/UNet/log 导出）。
- 旧 artifacts：**v8 57/57**、v7 75/75、v0.2–v4.1 317/317、v5 76/76、v5.1 57/57、v6 84/84、v9 57/57、v10 65/65、v11 69/69、v12 93/93、v13 99/99、v14 130/130 全冻结未改（SHA 校验）；v8/v7/v10–v14 APK/bench sha 未变；v15 未发布研究归档未动。**v8 APK/bench 未改**（bench sha `c7c0b687…`）。
- **未测/限制**：物理 Mi8 SE/任何真机、arm64 v8 安装运行、API35 1080×2244、其他 API/分辨率、真机性能/热稳定性；AVD 单次、耗时波动大（API29 缓存 95–443 ms）不作性能结论；PSS/RSS 为 AVD 时点值（API29 meminfo 文本与 API35 不同；wm2244 时点未完整取到）；检测结果仅与 API35 v8 同输出（无 GT 评分）；地图 prior 为同段 120 帧已见位置回放（非跨场景泛化）；近场只打开了路线 demo 与 S0；旧 UNet 只跑了默认样例 085；日志 ZIP 导出于 wm2244 重跑之前；v8 既有边界（合成/held-out 图片、无回环等）仍适用；v15 源码未发布保留、v14 仍为最新实验（KLT 仍 FAIL+诊断）。
- 验证脚本：`xunjing/android/scripts/finalize-v8-api29-validation.py`。

## 7. 给 lead 的摘要
- **API29 vs API35（v8）**：家庭检测输出一致（29 框/5 图，3/8/6/8/4，类别/置信度同）；API29 耗时更慢且波动（首 654.6 vs 606.2 ms；缓存 443.1/267.7/95.3/352.6 vs 104–142 ms）；内存同量级（API29 PSS 190,329→184,031 kB；API35 213,530 kB；API29 RSS 301,456 kB vs API35 304,720 kB，仅记录）。
- **v7 prior**：API29 120/120 tracking、firstTrack 0、帧 0 prior 76 match/69 inl/20 KFs/707.9 ms、on-device 40/40 KFs/26,162V/13,437 ms；与 API35 v8 同量级（613.2 ms prior；on-device 40 KFs）。
- **旧页**：UNet 旧演示（748.8 ms/7 类）与近场 S0 ESDF DEMO（64 cells/6.2547m/min clearance 0.3388m）正常；日志 ZIP 12,527 B/10 条目。
- **1080×2244**：5/5 样例可跑、布局无裁剪、按钮可点（截图 1080×2244）；输出与 2340 一致；已恢复 1080×2340。
- **未测**：Mi8SE/真机、arm64 运行、API35 1080×2244、真机性能；v8/v14 状态不变。

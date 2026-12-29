# 寻径 Android v0.2.0｜设备运行报告（Android Emulator 实跑成功）

> **状态（2026-12-28 10:20–10:40，Asia/Shanghai）：成功在 Android 模拟器上真实安装并运行 v0.2.0 arm64-v8a APK。**
> 没有重新编译算法或 APK——直接使用 task-7 的
> [`artifacts/slam-0.2.0/xunjing-slam-0.2.0-slam-selftest-release.apk`](artifacts/slam-0.2.0/xunjing-slam-0.2.0-slam-selftest-release.apk)
> （SHA-256 `df30399c557aad3f0041ec0b65a90e3fe3d1f1783b01a031e6a289db242fde96`，未改动）。
>
> **结论：** Emulator 36.5.10（headless，WHPX）启动 Android 15 / API 35 / x86_64 镜像，该镜像通过
> `libndk_translation.so` 暴露 `arm64-v8a`；`adb install -r` **Success**；`dumpsys package` 确认
> `primaryCpuAbi=arm64-v8a`；应用启动后 **JNI 库已加载，nativeInfo 显示 `abi=arm64-v8a`**；
> 点击“运行 SLAM 合成自测”后**两次**完成 `status=OK`：**120/120 次 IESKF 更新成功、ikd-Tree valid=true**，
> 闭环位置 RMSE **0.0823 m**（开环 2.1958 m）。有真实截图、UI dump、设备端 JSON、logcat、RSS/PSS。
>
> **仍不是物理 arm64 真机验收**：这是 x86_64 模拟器 + ARM 转译（libndk_translation）；设备端精度/耗时与
> 主机/上游数值**不同**（见 §4），且模拟器实测耗时 26.49 s（首次）/15.40 s（第二次），远慢于主机 4.55 s。
> 物理真机（M2 硬件）仍未测。

---

## 1. 一页结论

| 项目 | 实测结果 |
|---|---|
| 设备 | Android Emulator **36.5.10**（headless，WHPX）；AVD `xj_api35_x`；`system-images;android-35;google_apis;x86_64` rev 9 |
| Android | 15 / API 35；`ro.product.cpu.abilist = x86_64,arm64-v8a`；`ro.dalvik.vm.native.bridge = libndk_translation.so` |
| 安装 APK | 原 v0.2.0 arm64-v8a release APK（436,923 B）→ `Performing Streamed Install` / **`Success`**；`primaryCpuAbi=arm64-v8a`、`secondaryCpuAbi=null`、versionName `0.2.0`、versionCode 2 |
| 启动 | `am start -W -n com.xunjing.slam/.MainActivity`：`Status: ok`，`LaunchState: COLD`，`TotalTime: 2993 ms`，`WaitTime: 3032 ms`；PID **3525**；`mCurrentFocus`/`topResumedActivity` = `com.xunjing.slam/.MainActivity` |
| JNI/原生库 | 界面显示 `● JNI 库已加载，nativeInfo() 调用成功`；`nativeInfo()` 实测 `xunjing_slam 0.2.0 \| abi=arm64-v8a \| api=26 \| cxx=201703 \| build=release \| jni=2 \| slamCore=integrated(synthetic) \| engine=stereo-inertial-iekf/0.1.0 \| hardware=not-integrated` |
| 自测（第 1 次，冷） | `status=OK`；**开环 RMSE 2.195783 m → 闭环 RMSE 0.082285 m**（降 96.3%）；闭环终点 0.133996 m；姿态 RMSE 1.312089°；**更新 120/120/0**；内点/候选 76.091%；地图 **1460 → 20556**；`treeValid=true`；**引擎耗时 26.487 s**（平均 update 207.347 ms）；点按→结果可见耗时观测 29.1 s |
| 自测（第 2 次，热） | 非计时 metrics **与第 1 次逐项完全相同**（同 seed 确定性）；**引擎耗时 15.396 s**（平均 update 122.506 ms）；点按→结果可见耗时观测 17.5 s |
| 进程内存 | `/proc/3525/status`：**VmHWM 135,804 kB（≈132.6 MiB）**；自测 1 后 VmRSS 104,536 kB；自测 2 前 108,456 kB → 后 110,296 kB；Threads 18→19 |
| `dumpsys meminfo` | 自测 1 后 TOTAL PSS **48,052 kB** / TOTAL RSS **98,268 kB**；自测 2 前 PSS 55,009 kB → 后 **60,335 kB**（TOTAL RSS 109,176 → 115,464 kB）；Native Heap PSS 7,192 → 12,348 kB |
| logcat | `ActivityTaskManager START`、`Start proc 3525`、WindowManager 过渡、`EGL_emulation app_time_stats` 等；**无 `FATAL EXCEPTION` / ANR / `UnsatisfiedLinkError`** |
| 未做 | 物理 arm64 真机；UI 响应性基准；真实相机/IMU；原生 ARM 硬件耗时/精度；APK 未重编（UI 仍写着旧的“尚未在真机/模拟器完成验收”/按钮“约数秒”） |

全部原始证据在 [`artifacts/slam-0.2.0/device-run/`](artifacts/slam-0.2.0/device-run/)；
启动排障日志在 [`build-logs/slam-0.2.0/device-run/`](build-logs/slam-0.2.0/device-run/)。

## 2. 设备与安装（实际命令/输出）

```powershell
# 启动成功后的 adb 状态（详见 device-info-before.txt）
adb devices
# List of devices attached
# emulator-5554   device

adb -s emulator-5554 shell "getprop ro.build.version.release; getprop ro.build.version.sdk; \
  getprop ro.product.cpu.abilist; getprop ro.dalvik.vm.native.bridge; getprop sys.boot_completed"
# 15
# 35
# x86_64,arm64-v8a
# libndk_translation.so
# 1

adb -s emulator-5554 install -r "D:\视觉仓储\xunjing\android\artifacts\slam-0.2.0\xunjing-slam-0.2.0-slam-selftest-release.apk"
# Performing Streamed Install
# Success

adb -s emulator-5554 shell dumpsys package com.xunjing.slam
# versionCode=2 minSdk=26 targetSdk=35
# versionName=0.2.0
# primaryCpuAbi=arm64-v8a
# secondaryCpuAbi=null
```

- APK 是 **arm64-v8a only**；Android 15 x86_64 Google APIs 镜像通过 `libndk_translation` 提供 `arm64-v8a` 兼容层。
  `primaryCpuAbi=arm64-v8a` + `nativeInfo` 的 `abi=arm64-v8a` 说明运行的是 APK 内的 arm64 NDK `.so`（通过转译执行），
  不是另编的 x86_64 库。
- 安装日志：[`install.txt`](artifacts/slam-0.2.0/device-run/install.txt)；包信息：[`dumpsys-package.txt`](artifacts/slam-0.2.0/device-run/dumpsys-package.txt)。

### 2.1 启动、前台与焦点

- `am start -W`（[`am-start.txt`](artifacts/slam-0.2.0/device-run/am-start.txt)）：`Status: ok`、`LaunchState: COLD`、`Activity: com.xunjing.slam/.MainActivity`、`TotalTime: 2993`、`WaitTime: 3032`。
- 启动后：`pidof com.xunjing.slam` → `3525`；`mCurrentFocus=Window{... com.xunjing.slam/com.xunjing.slam.MainActivity}`；
  `topResumedActivity=ActivityRecord{... com.xunjing.slam/.MainActivity t8}`（[`activity-focus.txt`](artifacts/slam-0.2.0/device-run/activity-focus.txt)、[`dumpsys-window-after-run.txt`](artifacts/slam-0.2.0/device-run/dumpsys-window-after-run.txt)、[`activities-after-run.txt`](artifacts/slam-0.2.0/device-run/activities-after-run.txt)）。
- 启动后首屏截图：[`screenshot-01-initial.png`](artifacts/slam-0.2.0/device-run/screenshot-01-initial.png)（1080×2340）；
  状态卡、原始 `nativeInfo()`、SLAM 自测卡均正常渲染；`xunjing_slam 0.2.0 | abi=arm64-v8a | ... | hardware=not-integrated`
  在界面原样显示。

### 2.2 时间线（本地时间 +08）

| 时间 | 事件 |
|---|---|
| 10:32:12–10:32:13 | 启动 emulator 36.5.10（见 §6）；WHPX operational；console 5554 / ADB 5555；QEMU 主循环 |
| 10:32:43 | `adb devices` 首次看到 `emulator-5554 offline`；随后 `device` |
| 10:33:19 | `sys.boot_completed=1`（内核 uptime ~33 s）；`ro.build.version.release=15` |
| 10:33:41–10:33:45 | 记录设备信息、`adb install -r` → **Success** |
| 10:33:51 | `am start -W`（COLD，TotalTime 2993 ms）；日志 `ActivityTaskManager: START ... com.xunjing.slam/.MainActivity`、`Start proc 3525` |
| 10:33:54 | 应用窗口显示；首屏 UI dump + 截图（`screenshot-01-initial.png`） |
| 10:34:32.448 | 上滑至自测卡，点击按钮（bounds `[105,1297][975,1435]`，tap 540,1366）；`screenshot-03-running.png` |
| ~10:34:59–10:35:01 | 结果出现（轮询在 29.1 s 看到 `● SLAM 合成自测完成（真实 C++ 引擎，status=OK）`）；`screenshot-04-result.png`、`ui-04-result.xml` |
| 10:35:03–10:35:36 | 连续上滑截取完整 JSON/范围卡（`screenshot-05-result-view1..3.png`、`ui-05-result-view*.xml`）；抓 logcat、meminfo、/proc、dumpsys |
| 10:36:55–10:37:05 | 回到自测卡；记录自测 2 前内存（`meminfo-before-run2.txt` / `proc-status-before-run2.txt`） |
| 10:37:08.482 | 第二次点击（bounds `[105,821][975,959]`，tap 540,890）；轮询在 17.5 s 看到完成；`screenshot-06-run2-result.png` |
| 10:37:23–10:37:30 | 采集第二次后的 meminfo/proc/logcat；确认两次非计时 metrics 相同 |
| 10:38:30–10:38:40 | `adb emu kill` + 清理残留 emulator 进程、junction、`subst X:`；`adb devices` 为空 |

## 3. 自测触发方式（无脚本注入、纯 UI 操作）

1. `adb shell input swipe 540 1900 540 500 600`：从首屏滚到“SLAM 引擎 · 合成闭环自测”卡片（[`screenshot-02-slam-card.png`](artifacts/slam-0.2.0/device-run/screenshot-02-slam-card.png)）。
2. `adb shell uiautomator dump` 解析按钮文本 **“运行 SLAM 合成自测（约数秒）”** 的 bounds，`adb shell input tap 540 1366` 点击。
3. 1.5 s 后 `uiautomator dump` 显示 `● 正在运行合成闭环自测（1201 IMU 样本 / 121 深度帧）…`（[`screenshot-03-running.png`](artifacts/slam-0.2.0/device-run/screenshot-03-running.png)、[`ui-03-running.xml`](artifacts/slam-0.2.0/device-run/ui-03-running.xml)）。
4. 每 ~2–4 s dump 直到出现完成状态；再截图、dump、抓 logcat/meminfo。
5. 第二次：上滑/下滑回自测卡 → dump 定位按钮 → tap → 轮询至完成。

两次均为真实点击 `com.xunjing.slam/.MainActivity` 中的按钮；`adbd` 只用于输入/抓证，无 instrumentation 或伪造注入。

## 4. 设备端真实结果（与主机对照）

原始 JSON（从设备 UI dump 的 JSON TextView 提取并验证为合法 JSON）：
[`device-selftest-result.json`](artifacts/slam-0.2.0/device-run/device-selftest-result.json)（run 1）、
[`device-selftest-result-run2.json`](artifacts/slam-0.2.0/device-run/device-selftest-result-run2.json)（run 2）；
UI 摘要：[`device-summary-text.txt`](artifacts/slam-0.2.0/device-run/device-summary-text.txt)；逐项对照：[`device-vs-host-metrics.txt`](artifacts/slam-0.2.0/device-run/device-vs-host-metrics.txt)；
机读汇总：[`device-run-summary.json`](artifacts/slam-0.2.0/device-run/device-run-summary.json)。

| 指标 | 主机 JNI（x86_64 Linux, g++9.4/libstdc++） | **Android 模拟器实跑（arm64 .so + libndk_translation）** |
|---|---:|---:|
| 运行耗时 `runtimeSec` | 4.549 s | **26.487 s（冷）/ 15.396 s（热）** |
| 平均 update `meanUpdateMs` | 36.905 ms | **207.347 ms / 122.506 ms** |
| 开环纯 IMU 位置 RMSE | 2.775595 m | **2.195783 m** |
| 闭环 IESKF 位置 RMSE | 0.034069 m | **0.082285 m** |
| 闭环终点位置误差 | 0.053104 m | **0.133996 m** |
| 闭环最大位置误差 | 0.167385 m | **0.167520 m** |
| 闭环姿态 RMSE | 1.057320° | **1.312089°** |
| 闭环终点姿态误差 | 1.079076° | 0.799759° |
| 闭环终点速度误差 | 0.038224 m/s | 0.022892 m/s |
| 更新 尝试/成功/失败 | 120 / 120 / 0 | **120 / 120 / 0** |
| 候选 / 关联 / 内点 | 231,911 / 182,467 / 180,120 | **231,804 / 178,761 / 176,382** |
| 内点/候选；内点/关联 | 77.6677%；98.7137% | **76.0910%；98.6692%** |
| 平均迭代次数 / 每次尝试 | 4.0750 | **4.1083** |
| 地图点数（首帧→最终） | 1458 → 19644 | **1460 → 20556** |
| 建图插入帧数 / ikd-Tree 高度 / 重建 | 61 / 20 / 2594 | **61 / 20 / 2741** |
| ikd-Tree `validate()` | true | **true** |
| 首帧局部法向误差中位（仅评价） | 2.084677° | 2.056766° |
| 初始位置误差 | 0.161555 m | 0.161555 m |

**如实解读（重要，勿只引用主机数字当设备结果）：**

- 设备端两次自测除计时字段外 **38 项 metrics 完全相同**（两轮非计时字段 diff=[]）；`status=OK`、120/120 更新、树有效，
  说明相同 seed 下设备端结果确定、JNI 往返与引擎执行是真实的。
- **设备端数值与主机/上游报告不同**（闭环 RMSE 0.0823 vs 0.0341 m，终点 0.1340 vs 0.0531 m，开环 2.1958 vs 2.7756 m，
  地图 1460→20556 vs 1458→19644）。原因：同一份 C++ 源码与同 seed 在不同运行时上，`std::normal_distribution`/RNG 的
  标准库实现不同（Bionic libc++ vs glibc libstdc++）、浮点/特征值数值路径不同（arm64 NEON 经 libndk_translation 转译）、
  以及时长/线程调度差异，导致生成噪声序列不同 → 轨迹/内点/地图不同。**这不是换算法或改源码**；不声称设备与主机数值一致。
- 设备端闭环仍显著优于开环（RMSE 降 **96.3%**）、更新全成功、树有效；但**闭环终点 0.1340 m 超过主机报告的 0.10 m 门限**，
  闭环 RMSE 0.0823 m 仍在 0.10 m 内；**不能宣称设备端达到与上游严格相同的验证阈值**。
- 设备端耗时：**冷 26.49 s、热 15.40 s**，约为主机 JNI 的 5.8× / 3.4×。这是 x86_64 模拟器 + ARM 转译下结果，
  **不代表原生 ARM 真机耗时**；同时说明 APK 按钮文案“约数秒”在该模拟器上不准确（APK 未按 task-10 要求重编）。
- 范围仍是**合成闭环研究引擎**：6.0 s、200 Hz 合成 IMU、20 Hz 射线投射视差（σ_d=0.01 px）、GT 首帧地图锚定、无回环；
  上游的 σ_d=0.05 px 噪声压力与 12 s 全圈仍为 NO-GO（未在本次设备运行中重跑）。
- 初始位置误差与主机完全相同（0.161555 m）；可确认配置/seed 一致。
- `device-run-summary.json` 中记录了上述 host-vs-device 差异；`BUILD_INFO.json` 也新增 `deviceRunEmulator` 字段指向本报告/证据。

## 5. 内存 / RSS / PSS（真实 dumpsys 与 /proc）

- 设备端进程：PID 3525，`com.xunjing.slam`；运行中持续存活、`topResumedActivity` 仍为本应用（无崩溃/重启）。
- `/proc/3525/status`（[`proc-status-after-run.txt`](artifacts/slam-0.2.0/device-run/proc-status-after-run.txt)、
  [`proc-status-before-run2.txt`](artifacts/slam-0.2.0/device-run/proc-status-before-run2.txt)、
  [`proc-status-after-run2.txt`](artifacts/slam-0.2.0/device-run/proc-status-after-run2.txt)）：

| 时点 | VmHWM（峰值 RSS） | VmRSS | RssAnon | RssFile | RssShmem | Threads |
|---|---:|---:|---:|---:|---:|---:|
| 自测 1 后 | **135,804 kB**（≈132.6 MiB） | 104,536 kB | 41,368 kB | 57,344 kB | 5,824 kB | 18 |
| 自测 2 前 | 135,804 kB | 108,456 kB | 42,472 kB | 60,160 kB | 5,824 kB | 19 |
| 自测 2 后 | 135,804 kB | 110,296 kB | 43,800 kB | 60,544 kB | 5,952 kB | 19 |

峰值 VmHWM 在自测 2 后保持不变（135,804 kB）→ 第二次运行未抬高进程峰值；VmRSS 稳定在 ~104–110 MB。
（RSS 含 libndk_translation、ART 与共享映射；不等同于引擎独占内存。）

- `dumpsys meminfo com.xunjing.slam`（[`meminfo-before-run2.txt`](artifacts/slam-0.2.0/device-run/meminfo-before-run2.txt)、[`meminfo-after-run.txt`](artifacts/slam-0.2.0/device-run/meminfo-after-run.txt)、[`meminfo-after-run2.txt`](artifacts/slam-0.2.0/device-run/meminfo-after-run2.txt)）：

| 项目（kB） | 自测 1 后 | 自测 2 前 | 自测 2 后 |
|---|---:|---:|---:|
| TOTAL PSS | **48,052** | 55,009 | **60,335** |
| TOTAL RSS（dumpsys） | 98,268 | 109,176 | 115,464 |
| Java Heap（PSS） | 1,176 | 4,740 | 4,856 |
| Native Heap（PSS） | 10,740 | 7,192 | 12,348 |
| Code | 4,656 | 5,348 | 5,424 |
| Graphics | 0 | 0 | 0 |
| Private Other | 10,392 | 17,348 | 17,796 |
| System | 20,920 | 20,141 | 19,655 |
| TOTAL SWAP PSS | 14,318 | 12,613 | 11,977 |

- 注：只有运行后/第二次运行前后的快照与历史峰值 VmHWM；不是内存泄漏测试，也无 pre-run1 基线。

## 6. logcat / UI / 截图证据

- 原始 logcat：`logcat-after-run.txt`（启动→自测 1→采集，2.4 MB UTF-8）、`logcat-after-run2.txt`（第二次，2.3 MB）、
  `logcat-before-tap.txt`（1.7 MB）、`logcat-app-pid.txt`、`logcat-xunjing-events.txt`。
- 关键事件：`ActivityTaskManager: START u0 {... com.xunjing.slam/.MainActivity}`、`ActivityManager: Start proc 3525:com.xunjing.slam/...`、
  WindowManager 过渡、应用窗口；`mCurrentFocus` = MainActivity；`adb` 进程状态正常。
- **无** `FATAL EXCEPTION`、**无** `ANR in com.xunjing`、**无** `UnsatisfiedLinkError`、无应用进程死亡/重启。
- 应用 PID 自身仅输出 `EGL_emulation: app_time_stats` 行（无自研日志/TAG；APK 未重编故未加 Log）。其中：
  - run1：`02:34:59.233 ... avg=26471.96ms min=26471.96ms max=26471.96ms count=1`
  - run2：`02:37:23.727 ... avg=15418.83ms ... count=1`
  与引擎耗时几乎一致（26.487 s / 15.396 s）。这可能反映自测期间界面无新帧（静态等待）或渲染被拖慢；**未做专门 UI 响应性/卡顿测试**，不能据此断言 UI 卡死或流畅；期间 `uiautomator dump` 多次成功并显示“正在运行”与最终结果，且无 ANR。
- UI dump（可访问性树）保存了每一步文本与 bounds：`ui-01-initial.xml`、`ui-02-slam-card.xml`、`ui-03-running.xml`、
  `ui-04-result.xml`、`ui-05-result-view1..5.xml`（含完整 1922 字符 JSON）、`ui-06-run2-*.xml`。
- 截图（1080×2340，`adb exec-out` 等价方式 `screencap`+`pull`，原样 PNG）：
  - 首屏：[`screenshot-01-initial.png`](artifacts/slam-0.2.0/device-run/screenshot-01-initial.png)（已肉眼查看：状态成功/`nativeInfo` 含 `abi=arm64-v8a`/SLAM core 已接入/硬件未接入）
  - 自测卡：[`screenshot-02-slam-card.png`](artifacts/slam-0.2.0/device-run/screenshot-02-slam-card.png)
  - 运行中：[`screenshot-03-running.png`](artifacts/slam-0.2.0/device-run/screenshot-03-running.png)
  - 结果摘要：[`screenshot-04-result.png`](artifacts/slam-0.2.0/device-run/screenshot-04-result.png)（绿色完成、RMSE/更新/地图/耗时均在屏）
  - JSON/范围卡：[`screenshot-05-result-view1.png`](artifacts/slam-0.2.0/device-run/screenshot-05-result-view1.png)、[`view2`](artifacts/slam-0.2.0/device-run/screenshot-05-result-view2.png)、[`view3`](artifacts/slam-0.2.0/device-run/screenshot-05-result-view3.png)
  - 第二次结果：[`screenshot-06-run2-result.png`](artifacts/slam-0.2.0/device-run/screenshot-06-run2-result.png)
- **旧文案说明：** APK 的范围卡仍写“本 APK 尚未在真机/模拟器完成验收”，按钮写“约数秒”——这是 task-7 构建时的文案；
  task-10 明确不重编 APK，因此保留原样。真实情况以本报告为准：**模拟器已运行成功；物理真机仍未验收**。

## 7. 模拟器启动：从失败到成功的根因与修复（task-10 核心排障）

完整机器可读记录：[`artifacts/slam-0.2.0/device-run/emulator-troubleshooting.json`](artifacts/slam-0.2.0/device-run/emulator-troubleshooting.json)；
全部尝试日志：[`build-logs/slam-0.2.0/device-run/`](build-logs/slam-0.2.0/device-run/)；成功启动日志副本：
[`emulator-boot-stdout.log`](artifacts/slam-0.2.0/device-run/emulator-boot-stdout.log)（376 KB）、
[`emulator-boot-evidence.txt`](artifacts/slam-0.2.0/device-run/device-boot-evidence.txt)。

| # | 现象（日志原文要点） | 根因判断 | 处理 |
|---|---|---|---|
| 1 | **37.3.10**：`qemu-system-x86_64-headless` 子进程从 0.4 s 起全部线程 `Wait, Suspended`，CPU≈0.03 s、RSS≈24 MB，停在 `Found systemPath` 后无任何 QEMU 日志；等 >90 s 仍无 ADB | 37.3.10 启动阶段将 qemu 挂起后未恢复（具体原因未定位；与路径无关，ASCII 重试同样卡） | 下载官方归档 **emulator 36.5.10**（`emulator-windows_x64-15081367.zip`，418,622,111 B，SHA-256 `e7de9a49…c50ca`）替换；37.3.10 移到 `sdk/emulator-37.3.10-orig` 保留 |
| 2 | 36.5.10 直接 `D:\视觉仓储` 路径：QEMU 起来、WHPX OK、5554/5555 打开，但 `qemu: could not load PC BIOS 'bios-256k.bin'`；同时 `filelock.cpp:165 ... C:\Users\Admin\.android\emu-last-feature-flags.protobuf.lock (error: 5)` 刷屏数千行 | (a) BIOS 查找在非 ASCII 路径下失败（`-L D:\视觉仓储\...\lib/pc-bios`）；(b) feature-flag 锁写入 `C:\Users\Admin\.android` 失败 | `subst X: D:\视觉仓储` 全程改用 ASCII `X:\...`；`ANDROID_EMULATOR_HOME`/`ANDROID_USER_HOME` 指到 `X:\.toolchains\android-home`，并预先创建 `emu-last-feature-flags.protobuf.lock`；之后 BIOS 通过、无锁错误刷屏 |
| 3 | `FATAL qemu-setup.cpp:491 | Failed to create jwk directory C:\Users\Admin\AppData\Local\Temp\avd\running\<qemuPid>\jwks\<uuid>`（此前还有 `ConfigDirs ... Unable to create ...\avd\running due to 13: Permission denied`） | qemu 进程无法在 `%LOCALAPPDATA%\Temp\avd\running` 下创建目录（手工 mkdir 可成功；预建 `<pid>/jwks` 仍失败；重定向 TEMP、DISCOVERY_DIR 均无效——该路径由其硬编码） | 将 `C:\Users\Admin\AppData\Local\Temp\avd` 换为指向 `D:\视觉仓储\.toolchains\tmp\avd` 的 **目录 junction**；此后 qemu 成功创建 `running/8724/jwks/<uuid>/active.jwk`、gRPC 127.0.0.1:8554、`pid_8724.ini`、console 5554 / ADB 5555 |
| 4 | 成功后：`adb devices` 显示 `emulator-5554 offline` → 数秒后 `device`；`sys.boot_completed=1`（内核 uptime≈33 s）；`ro.build.version.release=15` | — | 无需长时等待技巧：**一旦修掉上述阻塞，冷启动 ~40–55 s 即完成**；单纯延长等待不能解决阻塞（此前 4 次超时/卡死均为具体错误） |

- 关键成功启动命令（清理后可复现；每次 launcher 环境需一致）：

```powershell
subst X: D:\视觉仓储
cmd /c mklink /J "C:\Users\Admin\AppData\Local\Temp\avd" "D:\视觉仓储\.toolchains\tmp\avd"
$env:ANDROID_HOME='X:\.toolchains\sdk'; $env:ANDROID_SDK_ROOT=$env:ANDROID_HOME
$env:ANDROID_EMULATOR_HOME='X:\.toolchains\android-home'
$env:ANDROID_USER_HOME='X:\.toolchains\android-home'
$env:ANDROID_AVD_HOME='X:\.toolchains\android-home\avd'
[IO.File]::WriteAllText('D:\视觉仓储\.toolchains\android-home\emu-last-feature-flags.protobuf.lock','')
& 'X:\.toolchains\sdk\emulator\emulator.exe' -avd xj_api35_x -no-window -no-audio -no-boot-anim `
  -no-snapshot -gpu swiftshader_indirect -memory 2048 -cores 2 -show-kernel -verbose -log-detailed -no-metrics
# 另开终端：
adb wait-for-device
adb -s emulator-5554 shell getprop sys.boot_completed   # 1
```

- 额外观察：`-show-kernel -verbose -log-detailed` 记录到 WHPX operational、`Linux version 6.6.50-android15-...`、
  `init: processing action (sys.boot_completed=1)`；成功日志完整副本见上。
- 尝试次数：task-10 共 11 次前后衔接的启动/定位尝试（attempt2–attempt12 + 前一天 37.3.10 尝试），最终 attempt12 成功。
  所有失败均为日志中可定位的具体错误（非“盲等超时”）。
- **已清理**：`adb emu kill` + 残留 `emulator.exe` 已停止；junction 与 `subst X:` 已移除；`C:\Users\Admin\.android\*.lock` 临时文件已删；
  `adb devices` 当前为空。`sdk/emulator` 保持 36.5.10（`emulator-37.3.10-orig` 保留），AVD `xj_api35`/`xj_api35_x` 保留在 `.toolchains/android-home/avd`。
  下次重跑只需按上面 4 行重建 junction/subst 与环境即可（或写启动脚本）。

## 8. 证据文件索引（全部在 `artifacts/slam-0.2.0/device-run/`）

- **设备/安装**：`device-info-before.txt`、`install.txt`、`dumpsys-package.txt`、`device-boot-evidence.txt`、`emulator-boot-stdout.log`、`emulator-boot-stderr.log`、`emulator-troubleshooting.json`
- **运行**：`am-start.txt`、`activity-focus.txt`、`dumpsys-window-after-run.txt`、`activities-after-run.txt`、`run-timing.txt`、`run2-timing.txt`、`device-run-summary.json`
- **结果**：`device-selftest-result.json`、`device-selftest-result-run2.json`、`device-summary-text.txt`、`device-vs-host-metrics.txt`
- **截图/UI**：`screenshot-01-initial.png`、`screenshot-02-slam-card.png`、`screenshot-03-running.png`、`screenshot-04-result.png`、`screenshot-05-result-view1..3.png`、`screenshot-06-run2-result.png`；`ui-01-initial.xml`、`ui-02-slam-card.xml`、`ui-03-running.xml`、`ui-04-result.xml`、`ui-05-result-view*.xml`、`ui-06-run2-*.xml`
- **logcat**：`logcat-after-run.txt`、`logcat-after-run2.txt`、`logcat-before-tap.txt`、`logcat-app-pid.txt`、`logcat-xunjing-events.txt`
- **内存/CPU**：`meminfo-before-run2.txt`、`meminfo-after-run.txt`、`meminfo-after-run2.txt`、`proc-status-before-run2.txt`、`proc-status-after-run.txt`、`proc-status-after-run2.txt`、`ps-after-run.txt`、`cpuinfo-after-run.txt`
- **校验**：`SHA256SUMS.txt`（本目录）；原 v0.2.0 交付文件（APK/SO/host JSON/SHA256SUMS）未改动。
- 启动排障原始日志：`build-logs/slam-0.2.0/device-run/attempt2..attempt12-*`（attempt12 即成功启动）；旧 37.3.10 失败记录仍在 `build-logs/slam-0.2.0/emulator-attempt.json`、`emulator-*-stdout/stderr.log`（上一阶段产物，保留）。

## 9. 限制 / 仍未完成

1. **物理 arm64 真机仍未测（M2 硬件前提）**：当前是 Android 15 **x86_64 模拟器 + libndk_translation** 跑 arm64-v8a APK；
   原生 ARM 芯片的真实性能/精度、厂商 ROM/内核差异、相机/IMU（尚未实现）均未验证。**不能称“真机通过”**。
2. **设备端数值 ≠ 主机/上游数值**：closed RMSE 0.0823 m（主机 0.0341）、终点 0.1340 m（主机 0.0531）、开环 2.1958（主机 2.7756）；
   设备端终点超过主机 0.10 m 参考门限；原因见 §4（RNG/标准库/浮点/转译差异，不是源码改动）。不要把主机数字当设备结果，也不要声称设备端完全复现上游数值。
3. **耗时**：模拟器上冷 26.49 s / 热 15.40 s（主机 4.55 s）；按钮“约数秒”文案不准确；无原生 ARM 性能数据；UI 响应性未专项测。
4. **仍是合成闭环研究引擎**：非真实相机/IMU、无 OpenCV 移动端前端、无实时流/增量 API、无回环、GT 首帧地图锚定；
   σ_d=0.05 px 噪声压力与 12 s 全圈均为上游 NO-GO（未在设备侧重跑）；不是完整 SLAM。
5. **APK 未重编**（按 task-10 要求）：因此 UI 里“尚未在真机/模拟器完成验收”与“约数秒”为旧文案；原 v0.1/v0.2 artifacts 均保留未改。
6. 模拟器排障涉及临时修改系统临时目录（junction）与 `C:\Users\Admin\.android` 锁文件；已清理；
   `C:\Users\Admin\AppData\Local\Temp\avd` 恢复为不存在（原状态）；未持久改变系统功能（HypervisorPlatform 仍 Disabled）。
7. 模拟器 37.3.10 挂起的**最底层原因未定位**（只确定了“qemu 被创建为 suspended 后未恢复”的现象与规避方案：换 36.5.10）。
8. 内存仅单进程 after-run/前后快照与峰值，不是泄漏测试；无 profiler/Perfetto 轨迹。

## 10. 附：task-10 的执行环境与改动

- 仅写入 `xunjing/android/` 与 `.toolchains/`（另在运行期间临时创建了系统临时目录 junction/`.android` 锁并已清理；未改 slam 源码，未重编 APK/算法）。
- 新增：`artifacts/slam-0.2.0/device-run/`（全部新证据）、`README_DEVICE_RUN.md`（本报告）；
  `build-logs/slam-0.2.0/device-run/`（启动排障+部分设备证据副本）；
  `.toolchains/downloads/emulator-windows_x64-15081367.zip`（已下载）、`.toolchains/sdk/emulator`（36.5.10）、
  `.toolchains/sdk/emulator-37.3.10-orig`（旧版保留）、`.toolchains/android-home`（AVD + 配置）、`.toolchains/tmp`（emulator 临时目录/journal 目标）。
- 更新：`README_SLAM_INTEGRATION.md`（状态更新为“模拟器已成功”并链接本报告）、`artifacts/slam-0.2.0/BUILD_INFO.json`
  （新增 `deviceRunEmulator` 实证；原 BUILD_INFO 备份为 `device-run/BUILD_INFO.pre-device-run.json`；
  **APK、.so、host-selftest-result.json、SHA256SUMS.txt、verification.json 原样未动**）。
- 旧 task-7 报告中的“模拟器失败/未运行”结论为 2026-12-27 当时事实，已由本报告在 2026-12-28 更新，历史日志保留。

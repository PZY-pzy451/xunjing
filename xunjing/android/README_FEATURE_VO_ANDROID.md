# 寻径 Android v0.3.0｜自研特征 VO + OpenCV Android SDK + Isaac 真图离线回放

> **状态（2026-12-28 10:41–11:15，Asia/Shanghai）：成功。**
> 在现有 v0.2.0 合成 IESKF 工程上，接入自研特征双目 VO `stereo_vo`（上游 `xunjing/slam-research/vio_eval/stereo_vo/src/stereo_vo.cpp`，**逐字节复制未改算法**）与 **OpenCV 4.10.0 Android SDK**，重新构建并签名 **v0.3.0 arm64-v8a release APK**；在 **Android Emulator 36.5.10 / Android 15 x86_64 + libndk_translation** 上安装成功，并把 **Isaac P0 的 100 帧 640×480 双目真实图像文件**交给设备端 C++ VO 实际回放：
> **100/100 帧位姿成功、reset 0、地图 796 点、ATE RMSE = 0.004104751 m（4.10 mm）、终点误差 0.002382 m、未发散**；
> 设备端原生评测与主机独立 Python 评测**逐项一致（1e-9 内）**；UI 成功显示结果、截图/UI dump/logcat/RSS 全部取得。
>
> **性质与边界（必须连同数字引用）：** 图像是 **Isaac Sim RTX 渲染的 PNG（仿真，不是物理相机）**；VO only（**无 IMU/VIO、无 BA/回环、无实时相机**）；运行环境是 **x86_64 模拟器 + ARM 转译**，不是物理 ARM 真机。首轮点击未触发、数据权限/目录修正后第二次点击才真正运行；VO 引擎实际耗时 **46.83 s**（不是 7 分钟），但模拟器 UI/可访问性反馈在运行期间出现明显延迟（详见 §5.4），不要将其当作正常交互体验。
> 原 v0.1 / v0.2 artifacts 与日志全部保留、哈希校验未变。

---

## 1. 新产物（v0.3.0；原 artifacts 保留）

| 产物 | 大小 | SHA-256 |
|---|---:|---|
| [`artifacts/slam-0.3.0-vo/xunjing-slam-0.3.0-vo-release.apk`](artifacts/slam-0.3.0-vo/xunjing-slam-0.3.0-vo-release.apk) | 22,696,936 B | `6cc1290e432c960cc372b42f5bc9e58e3bb6ae6bc17f427d5bcdd0db64f4070f` |
| [`libxunjing_slam.so`](artifacts/slam-0.3.0-vo/libxunjing_slam.so)（APK 内提取） | 415,312 B | `d09b45bb032290d0825975b24c37464b637e5f8c914d76e8b04c4693e009e061` |
| [`libopencv_java4.so`](artifacts/slam-0.3.0-vo/libopencv_java4.so)（OpenCV 4.10.0 Android SDK，APK 内提取） | 20,897,272 B | `048003cd5b07f9ebbd28856889afb3d29989ebb612e3f1d4a291fe2b68680421` |
| [`libc++_shared.so`](artifacts/slam-0.3.0-vo/libc++_shared.so)（NDK 26.2 c++_shared，APK 内提取） | 1,330,832 B | `83269b3124a287fac36b17c9fb64beb398c83dad6677b19ce63cf80d09966fd7` |

- 报告/事实：[`BUILD_INFO.json`](artifacts/slam-0.3.0-vo/BUILD_INFO.json)、[`verification.json`](artifacts/slam-0.3.0-vo/verification.json)（**59/59 检查通过**）、[`SHA256SUMS.txt`](artifacts/slam-0.3.0-vo/SHA256SUMS.txt)。
- 设备实跑证据：[`artifacts/slam-0.3.0-vo/device-run/`](artifacts/slam-0.3.0-vo/device-run/)（46 个文件，14.4 MB，含 SHA256SUMS）；主机一致性证据：[`artifacts/slam-0.3.0-vo/host-vo-check/`](artifacts/slam-0.3.0-vo/host-vo-check/)。
- APK：`com.xunjing.slam` **0.3.0 / versionCode 3**，minSdk 26 / targetSdk 35；仅 `arm64-v8a`；仍用 **同一 dev 签名证书**（`CN=Xunjing Dev`，证书 SHA-256 `6bbbad21…`，apksigner v2+v3 通过；仅供内测）。
- APK 内含 3 个 native 库：`libxunjing_slam.so`、`libopencv_java4.so`、`libc++_shared.so`；`libxunjing_slam.so` NEEDED 三者关系为 `libopencv_java4.so` + `libc++_shared.so`（`ANDROID_STL=c++_shared`）；16 KB 页对齐通过。
- **v0.1/v0.2 保留**：v0.1 `artifacts/` 5 文件、v0.2 `artifacts/slam-0.2.0/` 的 APK/`.so`/host JSON 等哈希逐项验证未变；旧 `build-logs` 未改。v0.3 只新增 `artifacts/slam-0.3.0-vo/`、`build-logs/slam-0.3.0-vo/` 与源码/脚本更新。

## 2. 集成内容与构建（OpenCV 链接成功）

### 2.1 OpenCV Android SDK 4.10.0

- 下载：`https://github.com/opencv/opencv/releases/download/4.10.0/opencv-4.10.0-android-sdk.zip`
  → `.toolchains/downloads/opencv-4.10.0-android-sdk.zip`，**306,470,557 B**，SHA-256 `464d55abe64b53af3aeb73197cf4620535abd909916d06e6a8b7c32712013966`（脚本记录）。
- 解压：`.toolchains/opencv-android-sdk/OpenCV-android-sdk/sdk/native/`（`jni/include` 头文件 + `libs/arm64-v8a/libopencv_java4.so`）。
- **链接方式**：`libxunjing_slam.so` 直接动态链接 `libopencv_java4.so`（20.9 MB）；`ANDROID_STL=c++_shared`，`libc++_shared.so` 由 NDK 自动打包；`libopencv_java4.so` 复制到 `app/src/main/jniLibs/arm64-v8a/` 由 AGP 打包。未链接静态 OpenCV 3rdparty 库（避免 pin 版本/链接顺序问题）。
- 许可：OpenCV 4.x Apache-2.0；SDK `LICENSE`/`NOTICE` 随 SDK 保留于 `.toolchains`。

### 2.2 `stereo_vo` 源码接入（未改算法）

- 上游：`xunjing/slam-research/vio_eval/stereo_vo/src/stereo_vo.cpp`，SHA-256 `2fce5a5556a92dcb95c33fc154f34232ee36f76845fba18795b11a915eec77f5`。
- 复制到 `app/src/main/cpp/third_party/stereo_vo/stereo_vo.cpp`，**逐字节一致**（`COPIED_FILE.sha256`）。
- Android 构建用 `-Dmain=xunjing_stereo_vo_main` 仅重命名入口，让 JNI 在进程内调用上游 CLI 主函数（`--dataset isaac --data-root <root> --out <outDir> --max-frames 100`）；**算法代码零修改**。
- 新增 `src/vo_bridge.cpp`：JNI `NativeBridge.runFeatureVoIsaacReplay(dataRoot, outDir, maxFrames)`：检查数据 → 调上游 VO → 解析 `frames.csv`/`vo_out` → 调原生评测 → 返回 JSON（schema `xunjing.android.feature_vo_replay.v1`）。异常/缺数据返回结构化 `ERROR` JSON，不崩溃。
- 新增 `src/vo_eval.h/.cpp`：原生 SE3 Umeyama（无尺度）+ ATE/终点/姿态/定向锚定/RPE/路径/共线性/发散判定，忠实复刻 `stereo_vo/scripts/evaluate_vo.py` 的定义（GT 只用于评测，VO 本身不读 GT）。
- `CMakeLists.txt`：新增静态库 `xunjing_stereo_vo`（上游 `stereo_vo.cpp`，不加 `-Werror`，上游原有 3 条 warning 保留记录）与 OpenCV 链接；`xunjing_slam` 新增 `vo_eval.cpp`/`vo_bridge.cpp`；`nativeInfo` 升为 `0.3.0 / jni=3 / vo=stereo_vo / opencv=4.10.0`。
- UI（`MainActivity`）新增 “真实图像特征 VO · Isaac P0 离线回放” 卡片：显示数据目录/帧数、按钮 **“运行特征 VO 回放（Isaac P0 100 帧）”**、完成状态、ATE 摘要、可选中原始 JSON；后台线程调用 JNI。原合成 IESKF 自测卡保留。

### 2.3 构建结果

```powershell
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\build-vo-release.ps1'
# 等价：gradle.bat -p ... --no-daemon --console=plain clean :app:assembleRelease
```

- 日志：[`build-logs/slam-0.3.0-vo/gradle-clean-assemble-release.log`](build-logs/slam-0.3.0-vo/gradle-clean-assemble-release.log) → **BUILD SUCCESSFUL in 33 s**，`45 actionable tasks: 43 executed, 2 up-to-date`，退出码 0。
- 第一次构建失败（记录在案）：`stereo_vo.cpp:42 fatal error: 'Eigen/Core' file not found` → 给 `xunjing_stereo_vo` 增加 vendored Eigen include 后成功；OpenCV 头文件/链接本身一次通过。
- 上游 `stereo_vo.cpp` 在 clang 17 产生 3 条无害警告（`readText` unused、`havePrev` set-but-unused、self-assign `prevPose = prevPose` 类）；**未修改上游代码**。其余我们的 bridge 用 `-Wall -Wextra -Wpedantic -Werror` 编译通过。
- 产物：`app/build/outputs/apk/release/app-release.apk` → 22,696,936 B（随后由校验脚本复制为 v0.3 artifact）。
- 验证：`finalize-vo-release.py` → **59/59 PASS**（[日志](build-logs/slam-0.3.0-vo/verify-vo-release.log)）：APK 条目/3 个 native 库、apksigner v2+v3 + 同证书、zipalign 16KB、aapt2（0.3.0/code3/min26/target35/arm64-v8a/MainActivity）、6 个 JNI 导出符号（含 `runFeatureVoIsaacReplay`）、NEEDED 含 `libopencv_java4.so`+`libc++_shared.so`、OpenCV .so AArch64、旧 artifacts 哈希、host 一致性、device 证据/评测一致性、logcat 无崩溃等。

## 3. Host 一致性验证（先 host，再设备）

- `scripts/host-vo-check.sh`：在 WSL（g++ 9.4 + 主机 OpenCV **4.2.0**）编译 **Android 工程中复制的那份 `stereo_vo.cpp`**（同样 `-Dmain=xunjing_stereo_vo_main`）与 `vo_eval.cpp`，用 Isaac P0 100 帧运行。
- **结果**：运行轨迹与上游 task-11 host 结果 **SHA-256 字节完全一致**：
  `7a809095252f0bdd85a49fd9ed42f582657f7d440c512a2a7f3bb154395734e5`
  （证明复制/重命名入口未改变算法行为）。
- 上游 Python 评测：ATE RMSE 0.005409 m、terminal 0.005567 m（与上游 `results/isaac_p0_vo/metrics.json` 一致）；我们的原生评测与 Python 评测在 ATE/terminal/RPE/路径等全部关键项 **1e-9 内一致**（host-vo-run.log）。
- Host 结果与本轮构建/设备证据分别在 `build-logs/slam-0.3.0-vo/host-vo-check/` 与 `artifacts/slam-0.3.0-vo/host-vo-check/`。

## 4. 设备实跑：环境、安装与数据

- **模拟器**：Emulator 36.5.10（headless WHPX），AVD `xj_api35_x`，`system-images;android-35;google_apis;x86_64`；Android 15 / API 35；`ro.product.cpu.abilist=x86_64,arm64-v8a`、`ro.dalvik.vm.native_bridge=libndk_translation.so`。沿用 task-10 的 ASCII `subst X:` + `ANDROID_EMULATOR_HOME` + `Temp\avd` junction 启动法（`scripts/emulator-start-36.5.10.ps1`，57 s boot_completed=1）。
- **安装**：`adb -s emulator-5554 install -r app-release.apk` → `Performing Streamed Install / Success`（1.1 s）；`dumpsys package`：`versionName=0.3.0`、`versionCode=3 minSdk=26 targetSdk=35`、`primaryCpuAbi=arm64-v8a`、`secondaryCpuAbi=null`。
- **数据**：Isaac P0 100 帧双目 PNG（cam0 28.7 MB、cam1 29.0 MB）+ `sim_meta.csv`/`gt.csv`/`calib.json`/`camera_poses.csv`，通过 `adb push` 到应用外部目录：
  `/storage/emulated/0/Android/data/com.xunjing.slam/files/isaac/`（**未打进 APK**，APK 仅 22.7 MB）。
  - 排障：① adb push 目录产生嵌套 `cam0/cam0` → 移到正确层级；② 应用（u0_a209）无法遍历 shell 创建的 `isaac`/`cam0` 目录（原模式 `drwxrws--- shell ext_data_rw`）→ `chmod -R a+rwX .../isaac` 后 app 可读；③ 修正后 app 的初始 “检测到 N 帧” 文案在旧 Activity 中仍显示“未发现 cam0 图像”（创建时计算），但实际运行成功。
- **启动**：`am start -W -n com.xunjing.slam/.MainActivity` → `Status: ok`、`LaunchState: COLD`、`TotalTime: 1068 ms`；pid `3429`。
- **触发**：uiautomator 定位 **“运行特征 VO 回放（Isaac P0 100 帧）”** 按钮 → `input tap 540 1517`（第二次点击，时间 **10:59:57.095**；第一次点击因在滚动惯性与按钮贴底时未生效——当时 UI 仍“尚未运行”，后出现 `DATASET_MISSING` 错误是权限未修时的真实返回，不是 VO 运行）。

## 5. 设备端真实 VO 结果

### 5.1 VO 输出（设备端 C++，OpenCV 4.10.0 arm64 `.so` 经 libndk_translation 执行）

文件从设备拉回：`artifacts/slam-0.3.0-vo/device-run/vo_out/{trajectory_tum.txt, frames.csv, calib_used.json, vo_run.json}`。

- `vo_run.json`：`frames=100`、`max_frames=100`、`resets=0`、**`wall_seconds=46.8304`**；参数与上游一致（target_features=280、min_corr=15、min_inliers=12、pnp_reproj=2.5、keep_reproj=3.5、fb_thresh=5、max_new=120、sgbm_num_disparities=96）。
- `frames.csv`：100 行，**pose_ok=100、pose_fail=0、resets=0**；最后一帧 `map_size=796`；ok 帧 inliers 216–258（min 216/max 258）；UI/native JSON：mean PnP **114.702 ms**、mean per-frame **468.059 ms**（含 SGBM 等）。
- 轨迹：`trajectory_tum.txt` 100 个相机位姿（世界=首帧相机系），时间 0–4.95 s；首帧 identity，末帧约 `(-0.019716, -0.001450, 1.256025)`。
- **评测（设备端 JNI 原生 `vo_eval.cpp`）—实际 UI 显示结果：**

| 指标 | 设备端实测值 |
|---|---:|
| 帧数（成功/失败/reset） | **100 / 100 / 0 / 0** |
| 匹配 / 覆盖 | 100/100，100% |
| **ATE RMSE（SE3 Umeyama, no scale）** | **0.004104751 m（4.105 mm）** |
| ATE mean / median / p95 / max | 0.003402108 / 0.002456716 / 0.007879725 / 0.015078437 m |
| **终点误差 terminal** | **0.002381912 m（2.382 mm）** |
| 方向锚定 ATE / 姿态 RMSE | 0.004309049 m / 0.063564° |
| RPE 0.5 s（trans / rot） | 0.005910480 m / 0.058356° |
| RPE 1.0 s（trans / rot） | 0.006159354 m / 0.062975° |
| 后 1/4 段 ATE RMSE | 0.005350531 m |
| 路径长度 GT / 估计 | 1.260777148 m / 1.306523109 m |
| 共线性诊断 / diverged | 0.009568189 / **false** |
| 地图点 / 内点范围 | 796 / 216–258 |
| 引擎耗时 wall / 平均每帧 / 平均 PnP | **46.83 s** / 468.1 ms / 114.7 ms |

- **独立 Python 评测确认**：用上游 `evaluate_vo.py`（GT 数据、SE3 对齐、RPE 全量）在主机上评设备轨迹 → `device-vo-python-metrics.json`：
  **ATE RMSE 0.004104751 m、terminal 0.002381912 m、mean 0.003402108、median 0.002456716、p95 0.007879725、max 0.015078437、AO rot 0.063564°、RPE 0.5s 0.005910480 m/0.058356°、1.0s 0.006159354 m/0.062975°、gt path 1.260777 m、est path 1.306523 m、diverged=false**。
  **与设备原生评测逐项一致（1e-9 内，`finalize-vo-release.py` 断言）** → 设备端确实真实读图、跑 VO、写出轨迹并得到可信 ATE，非预置/伪造。
- **与主机/上游对照（同源码同 seed 数据）**：

| 指标 | Host（OpenCV 4.2, g++9.4） | **Device（OpenCV 4.10, arm64 via translation）** |
|---|---:|---:|
| pose 成功 / 帧 | 100/100，resets 0 | **100/100，resets 0** |
| ATE RMSE | 0.005409191 m | **0.004104751 m** |
| terminal | 0.005566796 m | **0.002381912 m** |
| ate max | 0.011998328 m | 0.015078437 m |
| 地图点 / 内点 | 797 / 216–257 | 796 / 216–258 |
| 估计路径 | 1.335431264 m | 1.306523109 m |
| wall / 每帧 / PnP | 7.14–7.86 s / ~71–79 ms / 6.7 ms | **46.83 s / 468.1 ms / 114.7 ms** |

  设备轨迹与 host 轨迹**不是字节相同**（OpenCV 4.10 与 4.2 的 SGBM/KLT/PnP 数值差异 + NEON/转译浮点差异）；设备在此单一 100 帧序列上 ATE/terminal 略优，但**不能推广**；两者均 100/100、无 reset、未发散。设备端耗时约 **6× 主机**（ARM 转译 + 模拟器），PnP 平均 114.7 ms vs 6.7 ms。

### 5.2 UI 与 JSON 证据

- 完成状态截图：[`screenshot-07-vo-result-top.png`](artifacts/slam-0.3.0-vo/device-run/screenshot-07-vo-result-top.png)（含完成绿字 + 摘要）；完整 JSON 截图：[`screenshot-08-vo-result-json.png`](artifacts/slam-0.3.0-vo/device-run/screenshot-08-vo-result-json.png)。
- UI dump：`ui-09-vo-result-top.xml`（摘要文本：`● 特征 VO 回放完成（真图 + OpenCV + PnP，status=OK）`；VO 100/100，ATE 0.0041 m，终点 0.0024 m，最大 0.0151 m，姿态 0.0636°…）、`ui-10-vo-result-json.xml`（完整 2742 字符 JSON，已提取为 [`device-vo-result.json`](artifacts/slam-0.3.0-vo/device-run/device-vo-result.json)）。
- 其它截图：`screenshot-01-initial.png`（v0.3 首屏 nativeInfo 显示 `0.3.0 / jni=3 / vo=stereo_vo / opencv=4.10.0`）、`screenshot-02-vo-card.png`（VO 卡片/按钮/数据目录）、`screenshot-06-vo-retry-now.png`（重试时的运行/过渡界面）。
- device JSON 含：`engineVersion`、`opencvVersion: "4.10.0"`、`realImages: true`、`imuFused: false`、`cameraLive: false`、`note`（Isaac RTX 仿真、离线 VO）、`vo`、`evaluation`、文件路径。

### 5.3 内存（RSS/PSS，自测完成后，PID 3429）

- `/proc/3429/status`：**VmHWM 215,348 kB（≈210.3 MiB）**、**VmRSS 215,348 kB**、RssAnon 79,400 kB、Threads 21（[`proc-status-after-vo.txt`](artifacts/slam-0.3.0-vo/device-run/proc-status-after-vo.txt)）。
- `dumpsys meminfo com.xunjing.slam`：**TOTAL PSS 108,348 kB / TOTAL RSS 207,308 kB**；Native Heap PSS **26,916 kB**；Java Heap 1,448 kB（[`meminfo-after-vo.txt`](artifacts/slam-0.3.0-vo/device-run/meminfo-after-vo.txt)）。
- 说明：单次运行后快照；包含 OpenCV 20.9 MB `.so`（代码/映射）、libc++_shared、libndk_translation 与 ART 共享内存；不是泄漏测试；峰值 VmHWM 与运行后 VmRSS 相同。

### 5.4 时间线与 UI 延迟（如实记录）

- 10:59:57.095 第二次点击（`vo-retry-timing.txt`）→ 设备端运行 → `vo_run.json wall_seconds=46.8304` → 预计 ~11:00:44 完成；输出目录文件时间戳 11:00；logcat `EGL_emulation: app_time_stats avg=46917.28ms count=1` 出现在 11:00:43，和 46.8 s 计算期吻合。
- 但我们的 uiautomator 轮询从 11:00:00 至 ~11:03:48 一直读到 **“尚未运行”**（旧画面/可访问性树未刷新）；11:03:48 的诊断 dump 才显示完成状态；11:04:12 滑动后 EGL 记录 `avg=209449.28ms count=1` 并恢复正常帧率，完成摘要与 JSON 可稳定抓取。**不是 VO 运行了 7 分钟**——VO 墙钟 46.83 s；是模拟器在 ARM 转译 + 重 OpenCV 负载下 UI/渲染线程反馈严重滞后（且 uiautomator dump 取证本身可能加重卡顿）。
- logcat **无 `FATAL EXCEPTION`、无 `ANR in com.xunjing`、无 `UnsatisfiedLinkError`、无 `Fatal signal`**；进程 3429 在运行后仍存活（`pidof` 成功，`/proc` 可取），top 中运行期曾见 ~122% CPU、~133 MB RES；无崩溃重启。`logcat-after-vo.txt`（3.9 MB）、`logcat-vo-app-pid.txt`、`logcat-vo-events.txt` 保存。
- 教训：ARM 转译下 UI 线程/输入反馈慢，不能以 uiautomator 轮询超时判断 C++ 未运行；应同时观察输出文件/`vo_run.json`/CPU。第一次点击在贴底滚动惯性中未生效；按钮应更靠上或先等待滚动停止。

## 6. 证据索引（新增，全部在 `artifacts/slam-0.3.0-vo/`）

- 顶层：`xunjing-slam-0.3.0-vo-release.apk`、3 个 `.so`、`BUILD_INFO.json`、`verification.json`、`SHA256SUMS.txt`
- `device-run/`：`screenshot-01..08*.png`、`ui-*.xml`、`device-vo-result.json`、`device-vo-python-metrics.json`、`device-vo-aligned-tum.txt`、`device-vo-summary-text.txt`、`vo_out/{trajectory_tum.txt,frames.csv,calib_used.json,vo_run.json}`、`logcat-after-vo.txt`/`logcat-vo-app-pid.txt`/`logcat-vo-events.txt`、`meminfo-after-vo.txt`、`proc-status-after-vo.txt`、`package-after-install.txt`、`dataset-pushed.txt`、`dataset-layout-fixed.txt`、`vo-retry-timing.txt`、`verify-*.txt`、`SHA256SUMS.txt`
- `host-vo-check/`：`host-vo-run.log`（含 `HOST_VO_NATIVE_EVAL`）、`python-metrics.json`、`python-eval.log`、`out/trajectory_tum.txt`（hash 与上游相同）、`out/frames.csv`、`out/vo_run.json`、`out/calib_used.json`
- 构建/主机/设备全程日志：`build-logs/slam-0.3.0-vo/`（`gradle-clean-assemble-release.log`、`host-vo-check/`、`device-run/`、`verify-vo-release.log`）
- 工具链：`.toolchains/opencv-android-sdk/`、`.toolchains/downloads/opencv-4.10.0-android-sdk.zip`；启动方法 `scripts/emulator-start-36.5.10.ps1`（task-10 的 36.5.10 + AVD）；模拟器/AVD 仍在 `.toolchains`；原 v0.1/v0.2 artifacts 未改。

## 7. 限制 / 未完成

1. **模拟器 + ARM 转译，不是物理 ARM 真机**（task 明确无需再测真机）：x86_64 Android 15 + `libndk_translation` 执行 arm64 APK/OpenCV；耗时/RSS 含转译开销；原生 ARM 硬件性能未测。
2. **Isaac P0 是 RTX 渲染仿真图像**（100 帧/5 s/640×480），不是物理相机；**VO only**：无 IMU/VIO、无 BA/滑窗/回环，不是完整 SLAM；仅单条 100 帧慢速轨迹，不能外推长时/快速运动/真实仓库。
3. **设备与 host 数值不完全相同**（ATE 4.10 mm vs 5.41 mm，terminal 2.38 vs 5.57 mm，地图 796 vs 797；设备略优但仅单序列）；OpenCV 4.10 vs 4.2 数值差异所致；设备原生评测与 Python 对同一设备轨迹一致。**不可将 host 数值当设备结果，也不可宣称设备端复现上游全部数字。**
4. **性能/交互**：设备端 VO 46.83 s（主机 ~7–8 s，约 6×）；UI 反馈在运行期间严重滞后（uiautomator 数分钟读到旧画面；EGL 单帧 46.9 s/209 s）；无 ANR/崩溃。不适合实时交互；不能由本次运行推断真实 ARM 手机表现。
5. **数据部署**：Isaac 数据未打进 APK；需 adb push 到 app external files dir 并 `chmod -R a+rwX`（shell 创建的目录默认 app 不可遍历）；app 初始帧数标签在授权前计算，显示“未发现”但运行仍可成功；后续可改为 assets/内部存储或首次启动自动解压。
6. **集成边界**：`stereo_vo.cpp` 以 `-Dmain` 方式复用上游 CLI（未重构为库 API）；上游 3 条 clang 警告未修；只支持 isaac 数据集路径；OpenCV 共享库使 APK 从 0.44 MB 增至 22.7 MB；无 R8/lint；dev-only 签名；无真实相机/IMU 驱动。
7. 第一次点击未触发、权限错误/嵌套目录排障均在日志中保留（真实过程），最终成功以第二次点击结果与设备输出为准。

## 8. 复现要点

```powershell
# 1) 构建（OpenCV SDK 已在 .toolchains/opencv-android-sdk；stereo_vo 已复制）
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\build-vo-release.ps1'
# 2) 启动模拟器（task-10 方法：subst X: + Temp\avd junction + ANDROID_EMULATOR_HOME）
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\emulator-start-36.5.10.ps1'
# 3) 安装 + 推数据 + 权限
adb -s emulator-5554 install -r 'D:\视觉仓储\xunjing\android\artifacts\slam-0.3.0-vo\xunjing-slam-0.3.0-vo-release.apk'
adb -s emulator-5554 shell mkdir -p /sdcard/Android/data/com.xunjing.slam/files/isaac/{cam0,cam1}
# 注意：adb push 已存在的目标目录会嵌套，推荐先 push 到父目录或随后修正层级（见 dataset-layout-fixed.txt）
adb -s emulator-5554 push <isaac>\cam0\* /sdcard/Android/data/com.xunjing.slam/files/isaac/cam0/
adb -s emulator-5554 push <isaac>\cam1\* /sdcard/Android/data/com.xunjing.slam/files/isaac/cam1/
adb -s emulator-5554 push <isaac>\sim_meta.csv <isaac>\gt.csv <isaac>\calib.json <isaac>\camera_poses.csv /sdcard/Android/data/com.xunjing.slam/files/isaac/
adb -s emulator-5554 shell chmod -R a+rwX /sdcard/Android/data/com.xunjing.slam/files/isaac
# 4) 启动 app → 上滑到“真实图像特征 VO”卡 → 点“运行特征 VO 回放（Isaac P0 100 帧）”
adb -s emulator-5554 shell am start -W -n com.xunjing.slam/.MainActivity
# 5) 取证（等 VO 完成；以 vo_out 文件/vo_run.json 与 UI 完成状态为准，勿只凭轮询超时）
adb -s emulator-5554 shell ls -la /sdcard/Android/data/com.xunjing.slam/files/vo_isaac_out
# 6) 主机独立评测（上游 evaluate_vo.py 对设备轨迹）
wsl -d Codex-Calib-Noetic-20261109 -e bash /mnt/d/视觉仓储/.toolchains/scripts/eval_device_vo.sh
# 7) 打包校验
python xunjing\android\scripts\finalize-vo-release.py
```

> 相关旧报告：设备模拟器启动方法见 [README_DEVICE_RUN.md](README_DEVICE_RUN.md)（v0.2）；合成 IESKF 接入见 [README_SLAM_INTEGRATION.md](README_SLAM_INTEGRATION.md)。v0.3.0 以本报告为准。

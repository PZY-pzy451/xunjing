# 寻径·单目 SLAM｜Android 10 / API 29（小米 8 SE 目标系统）兼容验证 + v2.1.1 收尾

任务：task-20。目标机 **MI 8 SE = Android 10 / API 29 / arm64**，而 v2.0/v2.1 之前全部验证都在 API 35。本轮**新建 Android 10（API 29）google_apis x86_64 AVD**，用**同源码 v2.1 x86_64 原生 benchmark APK** 在 API 29 实测启动/权限/相机/回放/YOLO/保存→强杀→重开→3D/重命名/删除/1080×2244 小屏/BACK；发现并修复两个真实 API 29 可用性问题，重出 **v2.1.1 / code 8（arm64 + x86_64）同签名**。**旧 v2.0/v2.1 artifacts 未改。**

> **诚实边界（先读）**
> - **仅模拟器**：API 29 AVD `xj_api29_x`（Android 10，google_apis x86_64）+ 既有 API 35 AVD。**物理 MI 8 SE / Reno10 仍未实测**；API 29 AVD 是 x86_64（无 ARM），不是 MI8SE 硬件。
> - **API 29 回放 ≥20Hz 已实测**（x86_64 原生，真实 EuRoC 120 帧）：**31.33 fps / 整段位姿 29.5Hz / TRACKING 窗 31.3→29.1Hz / TRACKING 113/120**；YOLO bus.jpg 4 框 **88.4 ms**；保存→强杀→重开→3D→重命名→删除全链路实测。
> - **API 29 AVD 的 live 相机被模拟器相机 HAL 阻塞**（不是 App 崩溃/不是权限问题）：`hw.camera.back=emulated` 暴露 0 个相机；`virtualscene` 暴露 1 个相机且 **预览真实渲染**（GLES 19.7–21.7fps），但 `EmulatedCamera3_QemuSensor` 对 preview+YUV 双流重启/不投递，**YUV ImageReader 收到 0 帧**（尝试 preview=analysis=640×480、YUV-only 仍 0 帧；详见 §4）。因此 **API 29 live VO 在本 AVD 未跑通，live 处理性能无法在 API 29 AVD 验证**；API 35 live 已实测（v2.1.0：VO mean 20.9ms、28–29fps、但静态相机 pose 0；v2.1.1 相机代码与 v2.1.0 相同）。**真实 MI8SE 的 Camera2 双流通常正常，但未实机验证，不宣称。**
> - API 29 x86_64 仅验证 **benchmark 构建**；**arm64 release 未在 API29 实机/ARM 镜像运行**（v2.1.0 arm64 在 API35 ARM 转译已测；v2.1.1 arm64 clean 构建成功、签名/结构校验通过，未再跑 arm64 API29）。

---

## 0. 交付物

`artifacts/v2.1.0-api29-validation/`（旧 `artifacts/v2.0.0-mono-slam/`、`artifacts/v2.1.0-mono-perf/` 原样不动，SHA 复核）：

| 文件 | 大小 | SHA-256 |
|---|---:|---|
| `xunjing-mono-slam-2.1.1-release.apk`（**用户 arm64 最终**，v2.1.1/code8，同签名） | 42,200,095 B | `c6782321eea962de7c8da9b36458d262f70a81b62ebd626eed65fd93d0e21bb5` |
| `benchmark/xunjing-mono-slam-2.1.1-x86_64-bench-api29.apk`（**API29 实测的 x86_64 原生 bench**，仅证据，不进发布包） | 76,375,660 B | `2db0882ffedffac818f7aed3be2da16e82bbee8b4ab4cd48ef04e870398a0fa0` |
| `benchmark/xunjing-mono-slam-2.1.0-x86_64-bench-api29.apk`（早期 API29 bench：首次安装/权限/相机调查；**已被 2.1.1 取代**） | 76,375,657 B | `058ff736c0e09bb63f69dd915beb385196a9042742859a42fd515c917a580c58` |
| `device-run/` | 61 文件（60 项校验 + SHA256SUMS） | 26 张 API29 截图、UI dump、原始 logcat、map.json、meminfo；索引见本报告 §1/§4/§5 |
| `BUILD_INFO.json`, `verification.json`, `SHA256SUMS.txt`, `scripts/finalize-api29-validation.py`, 本报告 | — | 逐项校验 |

- arm64 2.1.1：`versionCode 8 / versionName 2.1.1`；仅 arm64-v8a 4 so；launcher `MonoSlamActivity`；`application-label` = **寻径·单目SLAM**（v2.1.1 改）；权限仍仅 CAMERA + HIGH_SAMPLING_RATE_SENSORS；同 dev 证书 `6bbbad21…2d707`；clean `assembleRelease` BUILD SUCCESSFUL in 35s。
- x86_64 bench 2.1.1：`2.1.1-x86_64-bench` / code 8，仅 x86_64 4 so（OpenCV x86_64 55MB）；同包同签名；**不进入 arm64 发布包**。
- 旧 artifacts：v2.0.0 根 3 + device-run 69 项、v2.1.0-mono-perf 根 5 + device-run 50 项、v1.0 根/device-run SHA256 全部通过；mtime 未变。

### 0.1 为什么重出 v2.1.1（两处真实 API 29 可用性修复）
1. **权限对话框/应用名显示 v1 名称**：API 29 系统权限框显示的是 `application android:label`（原 `@string/studio_name` = “寻径·影像实验室”），用户会看到 “Allow **寻径·影像实验室** to take pictures…”；改为 `@string/mono_name`（寻径·单目SLAM）。API 29 实测 v2.1.1 权限框变为 “Allow **寻径·单目SLAM** to take pictures and record video?”（`api29-12-v211-permission.png` / `api29-ui-11-v211-permission.xml`）。旧 Studio/Capture/Main 的 Activity 自身 label 未改（仍 studio_name/app_name），只影响 application 默认 label/权限框/系统设置应用名。
2. **BACK 在「更多/诊断」面板直接退出 App**：API 29 上按 BACK 时 More 面板没有拦截，直接回到桌面（实测 `api29-ui-17-after-back-more.xml` 后焦点为 NexusLauncher；截图/日志在 `build-logs/slam-2.1.0-api29-validation/device-run/`，该旧 dump 仍保留）。v2.1.1 `MonoSlamActivity.onBackPressed()`：**More 打开→closeMore()；首次引导打开→dismissGuide()；否则默认**。API 29 实测修复：按 BACK 后焦点仍为 `MonoSlamActivity`、回到主界面实时预览（`api29-17-after-back-more-fixed.png`、`api29-ui-20-after-back-more-fixed.xml`）。
3. 版本号升至 **2.1.1 / code 8** 以区分已交付的 API35 验证版 v2.1.0/code7；**相机/性能/语义代码与 v2.1.0 相同**（API29 相机 HAL 的 preview=analysis / YUV-only 两个实验均已回退，不留在发布代码；详见 §4）。nativeVersion 文案 2.1.0→2.1.1。

### 0.2 API 29 AVD 建立（真实）
- 原工具链仅 API35 镜像。通过 `.toolchains/sdk/cmdline-tools/latest/bin/sdkmanager.bat` 下载安装：
  - `system-images;android-29;google_apis;x86_64`（rev 13）
  - `platforms;android-29`
  - 日志 `build-logs/slam-2.1.0-api29-validation/sdkmanager-api29-install.log`（149.5s，成功）。
- `avdmanager create avd -n xj_api29_x -k "system-images;android-29;google_apis;x86_64" -d pixel_5`；config：`hw.cpu.ncore=2`、`hw.ramSize=2048M`、`disk.dataPartition.size=6442450944`、1080×2340@440、`hw.camera.back=virtualscene`（**必须**，见 §4）、`qemu.sf.fake_camera` 等；ini 修复为 `path=X:\.toolchains\android-home\avd\xj_api29_x.avd`（avdmanager 对中文路径写入乱码，已修）。
- 启动：同一 `scripts/emulator-start-36.5.10.ps1 -Avd xj_api29_x`（headless, swiftshader_indirect, -memory 2048 -cores 2）。boot 16–38s（首次 20s；偶发需清理 AVD `*.lock` 后重启）。
- OS 实测：`ro.build.version.release=10`；`ro.build.version.sdk=29`；fingerprint `google/sdk_gphone_x86_64/generic_x86_64:10/QSR1.211112.011/13135432:userdebug/dev-keys`；`ro.product.cpu.abilist=x86_64,x86`；`Android SDK built for x86_64`；1080×2340@440；2 vCPU。
- 与 API35 的 OS 行为差异实测：API29 权限框只有 **Allow / Deny**（没有 “While using the app”）；`setDecorFitsSystemWindows` 仅 API30+，API29 走 `SYSTEM_UI_FLAG_LAYOUT_*` + `WindowInsets.getSystemWindowInsetTop/Bottom` 分支，主界面/引导/地图库状态栏与导航栏不遮挡（截图）；无其他 API29 崩溃/权限异常。

---

## 1. API 29 实测结果（v2.1.1 x86_64 bench，如实）

| 项目 | 结果 | 证据 |
|---|---|---|
| 安装 | `adb install -r` Success；冷启动 959–2313ms（含首次 YOLO 加载） | `api29-logcat-v211-firstrun-live.txt`, `api29-11-v211-guide.png` |
| 首次引导 | 正常显示；按钮 `知道了，开始体验` 可点；布局 1080×2340 完整 | `api29-ui-10-v211-guide.xml`, `api29-11-v211-guide.png` |
| 权限（API29 差异） | 系统框 `Allow 寻径·单目SLAM to take pictures and record video?` / Allow / Deny；点 Allow → `PERM result granted=true` | `api29-ui-11-v211-permission.xml`, `api29-12-v211-permission.png` |
| 相机/预览 | `CAMERA_CONFIG id=0 analysis=640x480 preview=1280x960 sensorOrient=90`；`CAMERA_READY`；**虚拟场景预览真实渲染**、GLES 叠加 19.7–21.7fps、HUD/PiP 可见；**YUV ImageReader 0 帧 → live VO 不启动（frames=0）** | `api29-13-v211-live-preview-virtualscene.png`, `api29-08-virtualscene-live-running.png`；§4 |
| live 性能 | **未测到**（YUV 不投递，`SLAM_PAUSE frames=0 poses=0`；无 PERF VO 数据）；API35 v2.1.0 已测 live 28–29fps（相同时相机代码） | `api29-logcat-live-v211.txt` |
| **EuRoC 回放（x86_64 原生）** | **31.33 fps**；120 帧处理，**poses 113 / TRACKING 113（94.2%）**；elapsed 3830ms → **整段位姿 29.5Hz**；TRACKING 窗 **31.3 → 29.1Hz**；VO mean **27.3** / P50 26.3 / P95 46.5ms；track 17.65 / tri 5.88；decode P50 5.35（预取隐藏，queue_wait P50 0.06）；frame_total P50 27.66 / P95 46.89；YOLO 10 次/5 框；objects=1；map `map_20261228_081518`（154,075 B；113 位姿/13 关键帧/600 点/15 语义点/1 对象 人 person 0.6724 conf 0.6003 hits 3 npts 11；lowConfRejected 2） | `api29-logcat-replay-speed-v211.txt`, `api29-14-v211-replay-done.png`, `device-run/mono_maps/map_20261228_081518/map.json` |
| **≥20Hz** | **API 29 x86_64 原生达成**：31.33fps、整段 29.5Hz、TRACKING 窗 31.3→29.1Hz（真实逐帧 EuRoC VO；非插值/假轨迹）。对比 API35 v2.1.0：29.49fps / 27.8Hz / 113 poses。 | 同上 |
| YOLO 测试图 | `bus.jpg` **4 框，88.4 ms**（pre 8.0 / fwd 80.1 / post 0.2；810×1080）：person 0.846 / bus 0.836 / person 0.753 / person 0.687；对话框 2D 框+中英文+置信度正常 | `api29-logcat-yolo-bus.txt`, `api29-15-v211-yolo-bus.png`, `api29-ui-16-yolo-bus-dialog.xml` |
| 保存→强杀→重开 | 回放自动保存 `map_20261228_081518`；地图库 1 张、对象 1/识别到：人；`am force-stop` → 冷启动 → 地图库仍见该地图；打开 3D 正常（113 位姿轨迹/点云/对象标签/轴） | `api29-16/18/21`, `api29-ui-26`, `api29-logcat-final-all.txt` |
| 重命名（首次真实点击） | 地图库 `重命名` → 对话框 EditText（原 `EuRoC MH01 离线回放 · 12-28 08:15`）→ 清空输入 `MI8SE_API29_Map` → `保存` → 列表显示 `MI8SE_API29_Map`；强杀重开后仍为 `MI8SE_API29_Map`；3D 标题/加载用新名 | `api29-ui-23/24/25/26`, `api29-20-v211-library-renamed.png` |
| 删除 | 地图库 `删除` → 确认框（正确显示 `mono_maps/map_20261228_081518/map.json (MI8SE_API29_Map)`）→ 删除 → `已保存 0 张地图` + 空状态“还没有保存过地图…” | `api29-ui-29/30`, `api29-25/26` |
| BACK 行为 | **More：修复后关闭面板回主界面**（修复前退到桌面）；**3D→地图库→主页**；地图库→主页；均合理 | `api29-17-after-back-more-fixed.png`, `api29-ui-22-library-after-3d-back.xml` |
| 1080×2244 小屏 | `wm size 1080x2244` 后主界面/地图库/3D 均正常显示、按钮完整可点（地图库 `打开 3D` [83,887–510,997]、`重命名`、`删除` [795,900–997,988] 均在屏幕内；状态栏/导航栏不遮挡；文字可读）；截图后 `wm size reset` | `api29-22/23/24-v211-small-1080x2244-*.png`, `api29-ui-27-small-library.xml` |
| 内存/稳定性 | 删除地图后（library）：PSS **88,134 kB**、RSS 189,360 kB、VmHWM 195,940 kB、Threads 22（含 DNN/GLES；此快照在地图删除后，与 API35 回放后快照不同阶段，不可直接比）。所有持久 API29 logcat 无 `FATAL EXCEPTION`/ANR/`UnsatisfiedLinkError`（`api29-logcat-final-all.txt` 等）。 | `meminfo-api29.txt`, `proc-status-api29.txt` |

---

## 2. v2.1.1 修复点 / 为何重出 APK

| 修复 | 根因（API29 实测） | 改动 | 验证 |
|---|---|---|---|
| 权限/应用名 | API29 权限框显示 application label；原 manifest application `@string/studio_name`（v1 影像实验室） | `AndroidManifest.xml` application `android:label="@string/mono_name"`；Activity 自身 label 不变（Studio/Capture/Main 保留旧 label） | API29 权限框 “Allow 寻径·单目SLAM…”（v2.1.1）；应用列表/权限框正确；无功能变化 |
| More/BACK | More 面板无 Back 拦截，BACK 直接 finish 回桌面 | `MonoSlamActivity.onBackPressed()`：`if (mMoreOpen) closeMore(); if (mShowGuide) dismissGuide(); else super` | API29：BACK 后仍 `MonoSlamActivity`、主预览恢复（`api29-17-after-back-more-fixed.png`）；修复前证据 `build-logs/.../api29-ui-17-after-back-more.xml`（旧 bench，2026-12-28 16:15 现场；焦点 NexusLauncher） |
| 版本标识 | v2.1.0 已作为 API35 验证版交付 | versionName 2.1.1 / code 8；benchmark versionName `2.1.1-x86_64-bench`；nativeVersion `libmono_slam 2.1.1` | aapt badging、ON_CREATE、诊断 |
| 未保留的 API29 相机实验 | 尝试 API29 模拟器 virtualscene 双流/单流 workaround | 已回退：preview 保持正常 1280×960（API29）、YUV 640×480；`isApi29Emulator` 等不存在于最终代码 | 源码/反编译检查；API29 yuv-only 日志仅考察记录 |

**为什么不是把 API29 相机问题“修”进 App**：API29 的问题出在模拟器 `EmulatedCamera3_QemuSensor`（预览正常、YUV ImageReader 不投递），不是 App 的 Camera2 用法错误；在 API35 上同一 Camera2 双流代码（TextureView 预览 + YUV_420_888 ImageReader）实测正常（live VO 28–29fps）。在 App 里为 API29 模拟器改预览尺寸/YUV-only 均未改善（见 §4），因此不引入无依据的改动；**真机 MI8SE 的 live 仍待用户实机确认**。

---

## 3. API 29 vs API 35 实测差异

| 项 | API 29（Android 10，xj_api29_x） | API 35（Android 15，xj_api35_x） |
|---|---|---|
| 系统镜像 | `system-images;android-29;google_apis;x86_64`（新下载） | `android-35;google_apis;x86_64`（既有） |
| 权限框 | 仅 `Allow` / `Deny`；文案显示 application label（v2.1.1 已改为 寻径·单目SLAM）；无 While using the app | 旧版显示 “While using the app”（v2.0/v2.1 验证时） |
| 相机 | `hw.camera.back=emulated` → **0 个相机**；改 `virtualscene` → ID0（LIMITED，1280×960，sensorOrient 90），预览正常但 **YUV ImageReader 0 帧**（EmulatedCamera3_QemuSensor 重启/不投递）；live VO 0 帧 | `emulated` → ID1（LEVEL_3，1856×1392，YUV 640×480），预览+YUV 均正常；live VO 28–29fps（v2.1.0） |
| 回放 ≥20Hz | **31.33 fps / 整段 29.5Hz / 窗 31.3→29.1Hz / 113 poses / 113 TRACKING** | 29.49 fps / 整段 27.8Hz / 窗 28.7–31.5Hz / 113 poses / 113 TRACKING（v2.1.0 bench） |
| 回放 init | first TRACKING frame 7（API29） | frame 4（API35） |
| YOLO bus | **88.4ms**，4 框（同一分数/框） | 244.3ms，4 框（v2.1.0） |
| 地图/3D/BACK/small | 保存→强杀→重开→3D→重命名→删除→空状态全通过；BACK 修复通过；1080×2244 通过 | v2.0 已测保存/加载/3D/删除/小屏未测；v2.1 未重复 rename/force-stop（本轮在 API29 补齐） |
| 内存快照 | PSS 88,134kB / RSS 189,360kB / VmHWM 195,940kB / threads 22（删除地图后 library） | x86 PSS 132,878kB（回放+地图后）；ARM v2.1 PSS 183,198kB —— 阶段不同，不可直接对比 |
| API 29 分支 | `setDecorFitsSystemWindows` 仅 API30+；API29 走 `SYSTEM_UI_FLAG_LAYOUT_*` + `getSystemWindowInsetTop/Bottom`，无崩溃 | 走 `setDecorFitsSystemWindows(false)` + `WindowInsets`；正常 |
| 其他 API29 差异 | 首次权限框/提示文案为 v1 app label（已修）；无 `While using the app`；`uiautomator` 在 API29 对某些页面更易 idle 失败/需要重试；模拟器 camera provider 偶发自动重启 | 无 |

**相同点**：包名/版本/ABI（bench x86_64 原生）、回放预设/速度、语义 conf 0.35/对象门槛 0.45、地图 schema、3D/地图库/重命名/删除逻辑在 API29 与 API35 行为一致（v2.1.1 仅两个小修）。

---

## 4. API 29 AVD live 相机问题：详细证据与结论（未解决，非 App 崩溃）

1. 初始 AVD（`hw.camera.back=emulated`，与 API35 相同）：App 冷启动、权限 Allow 成功，但 `XunjingCamera: ENUM getCameraIdList=[]` / `ENUM done ids=0 usable=0` → `MonoSlam: NO_CAMERA 无可用相机`；`dumpsys media.camera`: `Number of camera devices: 0`；`getprop qemu.sf.fake_camera=back`。截图 `api29-05-current-debug.png`。→ API29 镜像/emulator 36.5.10 下 `emulated` 不暴露相机。
2. 改 AVD `hw.camera.back=virtualscene` 重启：`dumpsys media.camera` 1 个设备；App 枚举 ID0（`ENUM usable id=0 facing=后置 level=LIMITED maxJpeg=1280x960 preview=1280x960`），`CAMERA_CONFIG analysis=640x480 preview=1280x960 sensorOrient=90`，`CAMERA_READY`，**预览真实显示虚拟房间**（`api29-08-virtualscene-live-running.png`：GLES 21.7fps、HUD/PiP/框可见）。
   - 但 logcat: `EmulatedCamera3_QemuSensor: captureYU12: Dimensions for the current request (640x480) differ from the previous request (1280x960). Restarting camera` ↔ `captureRGBA: 1280x960 differ from previous (640x480). Restarting camera` 每帧交替 → 相机反复重启；`SLAM_PAUSE frames=0 poses=0`；`PERF_SUMMARY live` 无 VO 样本。`dumpsys media.camera` 显示 `Camera provider 'legacy/0' has died` 重启过（约 4 分钟一次）。
   - 尝试 1：**API29 模拟器上令 preview=analysis=640×480**（`API29_EMU_PREVIEW_MATCH_ANALYSIS`，仅 `Build.VERSION.SDK_INT==29` 且 emulator fingerprint）：`CAMERA_CONFIG ... preview=640x480`，QemuSensor 不再交替尺寸，但首帧 `captureRGBA ... (-1x-1) Restarting camera` 后 **ImageReader 仍 0 帧**（`api29-logcat-live-v211.txt`；`SLAM_PAUSE frames=0`）。
   - 尝试 2：**YUV-only（不建 preview Surface / 不加预览 target）**：`CAMERA_READY`，仍 **0 帧**（`api29-logcat-yuvonly-test.txt`）。
   - 结论：该 API29 google_apis x86_64 AVD + emulator 36.5.10 的 virtualscene 相机 HAL 无法向 App 投递 **YUV_420_888 ImageReader** 帧（预览 RGBA 可显示）；**这是模拟器相机 HAL/AVD 限制**，我们无法在不改 App 核心相机设计（如改为 YUV 预览/自绘）的前提下使其工作；且 MI8SE 真机 Camera2 双流通常不存在此问题——但**未实机验证**。两个实验已回退，不进入 v2.1.1。
3. 因此 API29 的 **live**（Camera2 TextureView+YUV live VO / GLES 实时叠加 / 性能卡 VO 数据）**未能验证**；API29 的 **GLES 叠加/HUD/PiP 在预览上工作**（GLES 19.7–21.7fps），只是 VO 没有 YUV 输入。API35 的 live（v2.1.0，同一相机代码）正常（28–29fps 处理；静态虚拟相机无位姿）。
4. 若需 API29 真机效果，请在 MI 8 SE 安装 `xunjing-mono-slam-2.1.1-release.apk`：首次引导→Allow→实时预览→开始 SLAM；如真机正常则 live 即工作；如 MI8SE 上也有相机问题，请抓 `adb logcat -s MonoSlam XunjingCamera` 反馈（本轮无法进一步判断）。

---

## 5. 复现 / 产物核对

```powershell
# API29 AVD（已建好；sdkmanager 安装日志/命令见 §0.2）
& D:\视觉仓储\xunjing\android\scripts\emulator-start-36.5.10.ps1 -WaitSec 150 -Avd xj_api29_x
adb -s emulator-5554 install -r artifacts/v2.1.0-api29-validation/benchmark/xunjing-mono-slam-2.1.1-x86_64-bench-api29.apk
# 若上次异常退出：清 AVD 下 hardware-qemu.ini.lock 目录 / multiinstance.lock 再启动
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' scripts/finalize-api29-validation.py
```

- `device-run/`：`api29-01..26` 截图（含旧/新；v2.1.0 调查截图 01–10、v2.1.1 11–26）、`api29-ui-*.xml`、`api29-logcat-*.txt`、`mono_maps/map_20261228_081518/map.json`（154,075 B）、`meminfo-api29.txt`、`proc-status-api29.txt`，以及 `SHA256SUMS.txt`。
- 校验：`verification.json`（逐条 → 本报告 §6 摘要）；`BUILD_INFO.json`（镜像/AVD/APK 哈希/API29 vs 35 差异/限制）；`SHA256SUMS.txt`（根 APK + bench + device-run 全部文件）。
- **旧 artifacts 未改**：v2.0.0（根 3 + device-run 69）、v2.1.0-mono-perf（根 5 + device-run 50）、v1.0（根 + device-run）SHA 全部验证通过。

---

## 6. 限制 / 未完成（诚实）

1. **物理 Mi 8 SE / Reno10 未测**；API29 为 x86_64 AVD（非 ARM）；**API29 arm64 未运行**。v2.1.1 arm64 仅 clean 构建 + 签名/结构/版本/label 校验；v2.1.0 arm64 的 API35 ARM 转译结果见 `README_MONO_PERF_V2_1.md`（live 28–29fps；回放 5.0fps <20Hz；Mi8SE 不宣称）。
2. **API29 live 相机未验证**（AVD virtualscene HAL 不投递 YUV；emulated 无相机；详见 §4）；API29 仅验证了预览渲染、GLES 叠加/性能卡（无 VO 数据）、回放 ≥20Hz、YOLO、地图全链路、BACK、小屏。
3. API29 YOLO bus 88.4ms（vs API35 244ms）与回放 31.33fps（vs 29.49）是不同次运行/不同镜像；AVD/主机负载波动；不推断手机性能。
4. 回放 31.33fps 与 YOLO 88.4ms 是在 **v2.1.1 首个构建 `783fcdb7…`（标签/版本修复，BACK 修复前）** 上测得；最终 bench `2db0882f…` 仅多 `onBackPressed()` 修复（不触及回放/YOLO 路径）；最终 bench 上实测了 BACK、库/3D/重命名/强杀/小屏/删除。两构建性能代码相同。**API29 仅测试 speed 预设；accuracy 切换未在 API29 重测**（API35 已测 22.84fps）。
5. 未重测：API29 旧入口 Studio/Capture/Main（v2.0/v2.1 在 API35 已验；v2.1.1 未改）；guide 的 BACK（已实现 dismissGuide 分支，未单独点击）；Zidane；长时/热/泄漏；1080×2244 下 More 性能卡逐项检查（主/库/3D 已截图）；`wm size` 后旋转/分屏。
6. API29 AVD 有时需清锁后重启、boot 16–38s；`uiautomator` 对 live 画面易 idle 失败（沿用 API35 经验，静态页可 dump；live 用截图坐标）。API29 首启白屏一度因相机 HAL 重启导致 `CAMERA_DEVICE_OPENED` 两次，但最终 `CAMERA_READY`；不影响日志结论。
7. API29 地图语义仍只 1 个 person（0.6724，conf 0.6003，hits 3，npts 11）+15 语义点；lowConfRejected 2；COCO80 无仓库类、EuRoC 灰度误检/漏检；**不宣称准确语义**。
8. YOLOv8n AGPL-3.0；`licenses/` 沿用 v2.0/v2.1。
9. 旧 artifacts 保留：`artifacts/v2.0.0-mono-slam/`、`artifacts/v2.1.0-mono-perf/` 未改；新的 v2.1.1 在 `artifacts/v2.1.0-api29-validation/`（目录名按任务约定，内含 v2.1.1；README 已注明）。如需统一命名可另行整理，不覆盖旧目录。

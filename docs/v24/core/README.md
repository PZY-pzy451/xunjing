# v24-D · 精简核心主页 CoreActivity + 转发 + Manifest 入口

**任务：** shared task-82（owner `core-v24`）｜**基线：** v23.0.0/code32 后的 v24 工作树（lead 已把 `appVersionName=24.0.0`、`versionCode 33` 写入 `build.gradle`；本工作包未改 `build.gradle`/`StreamActivity`/`Charuco*`/CMake）。
**结论：** 新增 `CoreActivity` 作为**唯一 MAIN/LAUNCHER**，主界面只保留 4 个核心入口 + 2 个转发动作 + 1 个不显眼的「兼容：单目扫描」；`MonoSlamActivity` 已移除 launcher intent-filter；`CharucoCalibActivity` 已声明（由 calib-v24 提供）。API35 x86 AVD 实测：启动器解析仅 CoreActivity；标定/采集/地图/日志路由、日志包与最新地图包导出、系统 chooser + FileProvider URI 均通过；无 FATAL。

## 1. 文件 / 改动

| 文件 | 说明 |
|---|---|
| `xunjing/android/app/src/main/java/com/xunjing/slam/CoreActivity.java`（新） | 精简主页；状态卡（标定/最新地图/版本/设备）；4 个核心动作；转发日志/地图；兼容链接；后台导出。 |
| `xunjing/android/app/src/main/java/com/xunjing/slam/CoreExporter.java`（新） | 找「最新有 keyframes 的 map」；通过 `XunjingFileProvider` + `ACTION_SEND` chooser 分享 ZIP；供其他页面复用。 |
| `xunjing/android/app/src/main/AndroidManifest.xml` | CoreActivity 唯一 MAIN/LAUNCHER；MonoSlamActivity 删除 intent-filter（保留组件、`exported=true`）；新增 `CharucoCalibActivity`；app/Core 标签改为「寻径」（`@string/core_name`）；更新注释。 |
| `xunjing/android/app/src/main/res/values/strings.xml` | 新增 `core_name=寻径`。 |
| 本目录 (`docs/v24/core/`) | README、截图、logcat 摘要、编译日志、launcher 解析证据。 |

**未改**：`StreamActivity`、`Charuco*`、`build.gradle`、`CMakeLists.txt`、`MonoUi`（只复用）、`XunjingFileProvider`、`file_paths.xml`、`DenseMapStore`/`LogExporter`（只复用 public 方法）。未删除/重命名任何旧 Activity 类。

### Manifest 关键点
```xml
<application android:label="@string/core_name" ...>
  <activity android:name=".CoreActivity" android:exported="true"
            android:label="@string/core_name" android:screenOrientation="portrait"
            android:theme="@style/Theme.XunjingStudio">
     <intent-filter><action MAIN/><category LAUNCHER/></intent-filter>
  </activity>
  <activity android:name=".CharucoCalibActivity" android:exported="false"
            android:label="ChArUco 标定（单目 + IMU）" android:screenOrientation="portrait"
            android:theme="@style/Theme.XunjingStudio" />
  <!-- MonoSlamActivity: 保留组件，无 MAIN/LAUNCHER -->
```
- 设备实测：`cmd package resolve-activity --brief -c android.intent.category.LAUNCHER com.xunjing.slam` → `com.xunjing.slam/.CoreActivity`；`query-activities ... MAIN/LAUNCHER` → **1 activities found**。
- `MonoSlamActivity` **没有**改 `exported=false`：保留 true 是为了旧的显式 Intent/测试仍能启动；它无 launcher，用户只能从 Core 底部「兼容：单目扫描」进入。若验收要求“旧入口不可外部启动”，可改 false（同 App 内显式 Intent 仍工作，不改 Core 代码）。
- `CharucoCalibActivity`：calib-v24 确认类名 `com.xunjing.slam.CharucoCalibActivity`，无 extras/intent-filter。Core 用 `Intent.setClassName(this, "com.xunjing.slam.CharucoCalibActivity")` 启动（不直接引用类，避免类未落盘时编译失败）；若运行时类缺失则 catch → 明确 toast + `CORE charuco missing` 日志。**测试时该类已由 calib-v24 落盘并成功打开**（见 `screenshots/04_route_charuco.png`、logcat `START .../.CharucoCalibActivity`）。
- FileProvider 未改：`com.xunjing.slam.fileprovider`，paths 仍覆盖 external-files/files/cache（`file_paths.xml` 未动）。

## 2. 主界面布局（CoreActivity）

- 暗色 `MonoUi.gradientBg()` / `MonoUi.card()` / `MonoUi.pill()` 体系，竖屏 ScrollView，edge-to-edge insets；小屏 1080×2340 可滚动。
- 顶部：`◎ 寻径 CORE` /「精简核心 · 只留主线」/「刷新」；流程提示「标定 → 采集建图 → 地图/结果 → 日志/转发」。
- **当前状态卡**
  - **标定档案**：`CalibrationProfileStore.evaluate("")`；三态：
    - `FULL` → 绿色 chip「已校准」+「已有内部参数」+ `reason` + 相机 id；
    - `PARTIAL` → 琥珀 chip「仅内参」+「已导入相机内参，尚缺相机-IMU 外参」；
    - `NONE` → 琥珀 chip「未标定」+「尚无可用标定档案」+ 仅出厂估算说明。
    - 仅显示档案库状态；**真正应用 K/D/R/td 由 StreamActivity v24 按 camera_id 自动读取**（本包不改 Stream）。刷新按钮/返回页面时重读。
  - **最新地图（含关键帧）**：`CoreExporter.findLatestMapWithKeyframes()`；显示 map 名称、`map_id · 本地时间 · 关键帧数（dense_keyframes 记录数）· 稀疏点数 · 地图总数`；badge「可转发」/「暂无」。取 `mono_maps/` 下 `map.json` + `keyframes/*.jpg` 的目录，按 `created_utc_ms`（无则 mtime）倒序；无关键帧的地图不会选中。
  - **版本/设备**：`寻径 Core v24.0.0-x86_64-bench (33)` + `Build.MANUFACTURER MODEL · Android release (API) · ABI`（来自 `BuildConfig` 与 `Build`）。
- **核心入口**（整卡可点、大触控）：
  1. `01 标定 · ChArUco 单目 + IMU` → `CharucoCalibActivity`（显式类名字符串）。
  2. `02 采集建图 · VIO / IMU` → `StreamActivity`。
  3. `03 地图 / 结果` → `WorldMapActivity`（v22 统一 World；其内部仍可到详情/旧库/3D/回环/导航 DEMO）。
  4. `04 日志诊断` → `LogDiagActivity`。
- **转发与备份**：
  - `转发最新地图包`（primary）→ `CoreExporter` + `DenseMapStore.exportBundle`；成功后 `CoreExporter.shareZip`。
  - `转发日志包`（secondary）→ `LogExporter.exportZip` + `LogExporter.shareZip`。
  - 状态行显示生成中/成功（文件名、大小、关键帧数/条目数）/失败原因；失败同时 toast。后台单线程 `CoreActivity-io`，打包时两按钮禁用，完成后恢复；`onDestroy` 关闭 executor。
- **底部**：小按钮 `兼容：单目扫描` → `MonoSlamActivity`（旧入口）；旁边「旧入口；其余旧实验页已收起」；数据仅存本机 App 私有目录说明。

## 3. 转发实现与实测

### 3.1 最新地图包（`CoreExporter` + `DenseMapStore.exportBundle`）
1. 后台线程 `CoreExporter.findLatestMapWithKeyframes(app)`：扫描 `mono_maps/*/`，要求 `map.json` 存在且 `keyframes/` 有 ≥1 个 `.jpg/.jpeg`；以 `created_utc_ms`（fallback map.json mtime）排序；用**目录名 `dirId`** 调 `exportBundle`（避免 map.json id 与目录名不一致时取错目录）；返回名称/时间/keyframes/denseKeyframeRecords/sparse点/总地图数。
2. `DenseMapStore.exportBundle(app, dirId)`（原方法、未改）：在 `mono_maps/<dirId>/dense_recon_bundle.zip` 打包 **关键帧 JPG + dense_keyframes.json + map.json/map.ply/map_points.csv（若存在）+ dense_capture_meta.json（若存在）+ calibration.json + calibration_profile_mi8se_cam0.json + README_DENSE_RECON.md + bundle_manifest.json**。**这是供 PC/主机复核/重建的采集包，不是本机 dense mesh 资产**（沿用原 DenseMapStore 行为；UI 状态行明确写 `dense_recon_bundle.zip` 内容）。
3. `CoreExporter.shareZip(Activity, zip, subject, chooserTitle, extraText)`：`XunjingFileProvider.uriForFile` → `content://com.xunjing.slam.fileprovider/external_files/...`；`Intent ACTION_SEND`、type `application/zip`、`EXTRA_STREAM`、`EXTRA_SUBJECT`、`EXTRA_TEXT`、`ClipData`、`FLAG_GRANT_READ_URI_PERMISSION`、`Intent.createChooser`；失败返回 false → UI toast「地图包已生成，但无法打开系统分享面板；文件在 …」。
4. **AVD 实测**（真实地图 `map_20261229_110651`，40 关键帧；清理了临时注入的 fallback 测试 map 后）：
   - `DENSE_BUNDLE_EXPORTED map=map_20261229_110651 keyframes=40 bytes=2719454 files=48`；
   - `CORE_MAP_BUNDLE_READY ... path=.../mono_maps/map_20261229_110651/dense_recon_bundle.zip`；
   - `SHARE_CHOOSER ... subject=寻径地图结果包 · EuRoC MH01 离线回放 · 12-29 11:06`；`uri=content://com.xunjing.slam.fileprovider/external_files/mono_maps/map_20261229_110651/dense_recon_bundle.zip`；
   - 系统 Chooser 截图显示文件 `dense_recon_bundle.zip`；无 QQ/微信安装，只列 Quick Share / Drive / Bluetooth / Gmail（未点选实际发送，不能声称对方收到）。
   - 另一次 `map_fb0`（40KF，空 map_points 的测试 map）：2,628,817B/45 files，同样成功（验证大/小 map 均可；随后已删除测试数据）。

### 3.2 日志包（`LogExporter`）
- 后台 `LogExporter.exportZip(app)` → `logs/exports/xunjing-logs-YYYYMMDD-HHmmss.zip`；`LogExporter.zipEntryCount`；`LogExporter.shareZip(CoreActivity, zip)`（原 public 方法，内部同样 FileProvider + ACTION_SEND + ClipData + chooser）。
- **AVD 实测**（最终）：`LOG_ZIP_EXPORTED ...xunjing-logs-20261229_155843.zip bytes=11131`，`entries=11`；`LOG share chooser opened uri=content://com.xunjing.slam.fileprovider/external_files/logs/exports/xunjing-logs-20261229_155843.zip`；chooser 显示日志 ZIP。此前一轮 10,377B/11 项也成功。
- 日志 ZIP 内容（LogExporter 原实现）：`events.log`、最近最多 6 个 `sessions/*.log`、`diagnostics.txt`、`device.json`、`crash.log`（无则注明）、`README.txt`。

### 3.3 失败/边界
- 无带关键帧地图：地图按钮 → 后台发现无候选 → `exportStatus`/toast「还没有带关键帧的地图；请先采集建图并保存，再转发」；不弹空 chooser。
- `exportBundle` 返回 null/0B：toast「生成地图包失败：…」；异常被捕获并写 `CORE` 日志；按钮恢复可点。
- 无分享目标/Activity 异常：`CoreExporter.shareZip` 捕获返回 false；`LogExporter.shareZip` 内部 catch；后台路径均有明确失败提示。
- 未在设备上实际触发：无 keyframes 的失败 toast、存储满/取消/进程被杀中导出、>100 张关键帧大包耗时、真实 QQ/微信发送（模拟器未装）、arm64/真机、API29 v24、其他 ABI 安装。

## 4. AVD 实测（API35 x86_64，2026-12-29 23:49–23:59）

- 测试 APK：本工作树 `:app:assembleRelease -PbenchX86` 的 `app-release.apk`（2026-12-29 23:54:25，**197,324,919 B**；SHA-256 `793b87ac4bf56c400118bbed568894b0e0c7c5be344c1515cc4f4fd61af5a367`；`24.0.0-x86_64-bench / 33`）。**该 APK 也包含同时期其他 v24 agent 的改动（Charuco 等）**，不是仅 Core 的 diff；最终 arm64 以 lead 重建为准。
- 编译：`:app:compileReleaseJavaWithJavac` **EXIT=0**（`compile-java.log`）；`:app:assembleRelease -PbenchX86` **EXIT=0**（`bench-build2.log`）。
- **唯一 launcher**：`resolve-activity` → `.CoreActivity`；`query-activities` → 1 found（`logs/launcher-resolve.txt`）。
- **路由**（logcat + `mCurrentFocus` + 截图）：
  - Core → `CharucoCalibActivity`：`CORE open charuco calibration`；`START .../.CharucoCalibActivity`；焦点 `CharucoCalibActivity`（页面标题「ChArUco 单目+IMU 标定」；`04_route_charuco.png`）。
  - Core → `StreamActivity`：焦点 `StreamActivity`（「实时 VIO」页；`05_route_stream.png`）。
  - Core → `WorldMapActivity`：焦点/界面「世界地图」；`06_route_worldmap.png`。
  - Core → `LogDiagActivity`：页面「日志与诊断」；`07_route_logdiag.png`。
  - Core 底部「兼容：单目扫描」→ `MonoSlamActivity`：焦点 `MonoSlamActivity`；`08_compat_mono.png`。
  - 没有 FATAL/ANR（logcat 摘要 `logs/routes.logcat.excerpt.txt`）。
- **状态显示**：
  - 无档案：`未标定` /「尚无可用标定档案」/ 仅出厂估算说明（`01_core_main_none.png`）。
  - 临时 push `calibration/core_test_partial.json`（仅 K/D）→ `仅内参` /「已导入相机内参，尚缺相机-IMU 外参」（`03_core_calib_partial.png`）。
  - 临时 push `calibration/core_test_full.json`（K/D + R + t=[0,0,0] + timeshift=0）→ `已校准` /「已有内部参数」/ `timeshift=0.000000 s`（`02_core_calib_full.png`）。
  - 测完已删除两个临时档案并刷新回 `未标定`；**未改任何真实校准档案**。
  - 最新地图：清理测试 map 后真实最新 `map_20261229_110651`（40 KF/记录40/1565 sparse/共19张）；显示正常；点击「转发最新地图包」成功。
- ⚠ **AVD 状态栏时钟截图伪影**：该 AVD 的 SystemUI 在截图里间歇把顶部状态栏时钟/图标裁到屏幕上沿；在 Launcher（home）、旧的 `WorldMapActivity`、`LogDiagActivity` 同样出现，**不是 CoreActivity 布局导致**（Core 内容顶部有正常 inset 处理）。重启 SystemUI 曾短暂恢复，之后又出现；最终截图（含 `01_core_main_none.png`）可能可见该伪影；不影响功能/内容。最终交付截图建议干净重启 AVD 后重拍。
- 未测：arm64/Mi8SE 真机、API29 v24、实际 QQ/微信接收、多用户/存储满/取消、后台杀进程、极多/超大关键帧导出性能。

## 5. 旧入口可达性（v24 仅 Core 为主入口）

**Core 直接可达（主线）：** CoreActivity → `CharucoCalibActivity`（标定）、`StreamActivity`（采集建图）、`WorldMapActivity`（地图/结果）、`LogDiagActivity`（日志诊断）；`WorldMapActivity` 内部仍到 `WorldDetailActivity`、`MonoMapLibraryActivity`（旧地图库）、`DenseMapActivity`（旧稠密库）、`SpatialMapActivity`（导航 DEMO）、`LoopClosureActivity`（回环 DEMO）、`Dense3DViewActivity`；`StreamActivity` 保存后到 `OnDeviceDenseActivity`。**这些不是从 Core 首页直接堆按钮，但保留在结果链路里。**

**不再从 Core 主入口直达（只在兼容旧路径里）：**
- `MonoSlamActivity`（单目 SLAM 旧主页）— 仅通过 Core 底部小链接「兼容：单目扫描」打开；它的旧 **More** 菜单仍包含：`StudioActivity`（影像实验室）、`CaptureActivity`（v0.4 经典采集）、`MainActivity`（v0.3 SLAM）、`DynamicCalibActivity`、`OnDeviceCalibActivity`、`WarehouseSemanticActivity`（仓库语义）、`HomeDetectActivity`（家庭检测）、`HelpActivity`、旧地图库/旧稠密库/回环/空间导航/日志等。
- `StudioActivity`、`CaptureActivity`、`MainActivity`、`WarehouseSemanticActivity`、`HomeDetectActivity`、`DynamicCalibActivity`、`OnDeviceCalibActivity`、`HelpActivity`、`DenseMapActivity`、`LoopClosureActivity`、`SpatialMapActivity`、`MonoMapLibraryActivity`、`MonoMapViewActivity` 等**没有 Core 首页入口**；除上述旧 More/Compatibility 可达外，不再暴露在精简主流程。
- 旧类全部保留，未删除/重命名；旧 artifacts 不改。
- 兼容性设计说明：`MonoSlamActivity` 的旧 More 仍能进入旧实验页（通过兼容链接）；这是为了不破坏旧功能/老测试，但用户按精简主线无需经过它。若后续要彻底隐藏，可在不改 Core 的情况下移除旧 More 或把 `StudioActivity`/`CaptureActivity`/`MainActivity` 等设 `exported=false`（需另行回归旧入口）。

## 6. 截图 / 证据索引

- `screenshots/01_core_main_none.png` — Core 主界面（未标定、最新真实地图、4 入口、转发按钮；顶部状态栏伪影见上）。
- `screenshots/02_core_calib_full.png` — 临时 full 档案下的绿色「已校准 / 已有内部参数」。
- `screenshots/03_core_calib_partial.png` — 仅 K/D 的琥珀「仅内参」。
- `screenshots/04_route_charuco.png` — Core → ChArUco 标定页（calib-v24 提供；实测打开）。
- `screenshots/05_route_stream.png` — Core → StreamActivity（VIO/IMU 采集页）。
- `screenshots/06_route_worldmap.png` — Core → 世界地图；`07_route_logdiag.png` — Core → 日志与诊断。
- `screenshots/08_compat_mono.png` — 兼容：单目扫描 → MonoSlamActivity。
- `screenshots/09_scrolled_export_footer.png` — 滚动到底：转发区、兼容链接、footer。
- `screenshots/10_share_map_chooser.png` — 地图结果包系统 chooser（`dense_recon_bundle.zip`）。
- `screenshots/11_share_log_chooser.png` — 日志包系统 chooser（`xunjing-logs-*.zip`）。
- `logs/routes.logcat.excerpt.txt`、`logs/share-map.logcat.excerpt.txt`、`logs/share-log.logcat.excerpt.txt`、`logs/launcher-resolve.txt`、`logs/build-info.txt`；`compile-java.log`、`bench-build2.log`。
- 以上截图来自 2026-12-29 23:58–23:59 的重拍/实测；其中旧路由截图（Stream/WorldMap/LogDiag/Mono）来自 23:51–23:55 的同一 APK/同一 Core 逻辑（Core 文本在 23:54 做过小改，不影响路由）。

## 7. 后续集成注意

1. **lead 最终构建**会包含其他 agent 的 Charuco/Stream/Dense/Loop 代码：Core 不依赖它们的具体实现，仅路由；Charuco 必须存在（当前已存在）；若最终构建早于 Charuco 落盘，Core 编译仍可通过（string component），但点击标定会 toast 缺失。
2. `CharucoCalibActivity` 的 manifest 声明由本任务负责（已加）；若 calib-v24 再需额外属性/extras/权限，需在合并前同步（已告知不要直接改 manifest）。
3. `CoreExporter.findLatestMapWithKeyframes` 只认有真实 `keyframes/*.jpg` 的 map；**旧 v20/无关键帧的 map 不可转发地图包**（会提示先采集）；若需 Dense-only 导出另行定义。
4. 如需恢复系统状态栏正常截图：干净冷启 AVD 后重拍（该 AVD SystemUI 伪影与 Core 无关）。
5. 版本/签名：lead 已设 24.0.0/code33；本包不自行发布 Git/Release。

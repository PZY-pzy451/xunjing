# 寻径 · 单目 SLAM v4.1.0 — 易用界面 + 自动日志与转发（UI/UX）

> 版本 **4.1.0 / versionCode 12**（基于 v4.0.0 / code 11；核心算法与数据格式不变）。
> 本版主题：**默认界面极简、面向普通用户；工程参数折叠进「高级」与「日志与诊断」；3 步上手；空间/稠密页去长技术文案；新增自动 AppLog 与可分享日志 ZIP。**
> 诚实边界：**物理 Mi 8 SE 未测**；本版新 UI/日志实测见 §5，**未采集到的页面/环境在 §7 明确列出**（API35 v4.1、1080×2244 v4.1、空间精简页截图、稠密限制弹窗/新版查看器截图等）；不把 v4.0 截图冒充 v4.1。稠密重建仍是 **电脑离线重建**，不是手机实时；相对尺度、非米制、mesh 非水密。

交付：`artifacts/v4.1.0-ux-logs/`（arm64 APK、x86_64 bench、v4.1 实测截图/日志包/UI dump、README、BUILD_INFO、verification、SHA256SUMS、脚本）。旧 artifacts（v0.2–v4.0）全部保持原样。

---

## 1. 改了什么（对照 v4.0）

### A. 主扫描页：默认只留「一句状态 + 大预览 + 少量按钮」
- **默认首屏**（`v41-04-main-simple.png`）：
  - 品牌 + 小字 `单目扫描 · v4.1.0 · 自动日志`；右上角只有「更多」；
  - 「扫描状态」+ **大号中文状态**（准备开始 / 正在初始化 / 正在扫描 / 暂时跟丢 / 已暂停 / 扫描完成 / 遇到问题）+ 一句可懂说明 + 状态徽章；
  - **大相机预览**（原占比保留）；相机 HUD 默认只保留底部友好状态「● 等待开始 / ● 正在初始化 / ● 已暂停…」与右下 3D 入口，**不再显示 CAM/YUV、VO fps、GL fps、特征数/点数**；
  - 主按钮：**开始扫描 / 暂停扫描 / 继续扫描**（大号绿色） + **保存地图**（绿色）；次按钮：**地图库 / 3D 视图 / 帮助**；
  - 「高级：性能数据 ▾」与「日志与诊断」两个小按钮留在状态卡内；点开后（`v41-07-main-advanced.png`）才显示六项指标（位姿输出/VO 延迟/VO 帧率/特征点/地图点/GLES 渲染）、重置地图、相机/YUV 角标、VO/GL fps、YOLO 状态、内参/地图点/对象/轨迹条；再点收起；
  - 六项指标、引擎配置、YOLO 参数、内参、长技术说明**默认全部不出现**；移到「高级」、更多面板进阶区、帮助页与日志。
- **状态文案映射**（`updateAllUi`/`hudStateText`）：`IDLE→准备开始`、`INITIALIZING→正在初始化/请缓慢移动手机`、`TRACKING→正在扫描`、`LOST→暂时跟丢/请回到刚才位置`、`RESET→正在重新扫描`、`ERROR→遇到问题`、`PAUSED→已暂停`、回放完成→`扫描完成`；旧英文枚举只在日志/高级细节保留。
- 布局与行为保留：大预览 Aspect 3:4、PiP 3D、YOLO 框叠加、开始/暂停/保存/重置、地图库/3D/帮助/更多；`mStudioBtn` 从首屏移除，旧 Studio/经典采集/旧 SLAM 仍在「更多 → 旧入口」1–2 层可达（`More → Studio v1.0` 或 `More → 经典采集/旧版 SLAM`；重命名/删除在「地图库」内）。

### B. 首次引导：3 步短句（替换原长技术指南）
- `buildGuideOverlay()` 重写为 3 步卡片：`v41-01-guide-step1.png`（① 允许相机，对准场景）、`v41-02-guide-step2.png`（② 开始扫描，缓慢移动）、`v41-03-guide-step3.png`（③ 保存并查看结果）；每步 1 段短句 + 圆点进度 + 跳过/上一步/下一步（第 3 步为「开始使用」）。
- 新安装 **以及 v4.0 升级用户**首次启动都会看到一次（`guide_v41_done`）；「更多 → 重新显示 3 步使用引导」可重看。点「开始使用」后若未授权相机会自动走原权限流程。
- 首屏长技术/任务/论文说明全部移入「使用帮助与限制」页与「了解重建与限制」弹窗。

### C. 空间导航页（`SpatialMapActivity`）精简
- 标题改「空间导航」；主界面只保留：来源一句（地图名 + 点数）、**2D 地图**（原 360dp 网格）、**开始规划 / 预设目标 / 清除目标**、以及**一句易懂结果**：
  - 已校尺：`已规划路线：约 28.4 米（114 步，已校尺）`；未校尺：`已规划路线：约 114 步（未校准尺度）`；不可达：`暂时到不了那里：请换一个目标点再试。`
  - 原始 `A*/expanded/cells/units/rawCells/message` 不再显示在主界面，但仍写 Logcat + **AppLog `EVT NAV`**（并记入 `metrics["nav_last"]`）。
- 网格尺寸/occupancy/expanded/残差/几何面线/ikd 索引/耗时/图例/比例校准（相机高度 H_m、格子边长、重力采样、重新计算、保存空间标注、导出 PLY/CSV、合成房间自检）全部保留，折叠到 **「校准地图尺寸 / 技术详情 ▾」** 展开区；默认隐藏。
- **实测状态**：该文件编译通过、已进 APK；**v4.1 空间页截图未采集**（见 §7；模拟器在打开前被主机 OOM 杀；不是页面崩溃）。A* / 尺度 / 重力 / 保存逻辑未改动。

### D. 稠密重建页（`DenseMapActivity` / `Dense3DViewActivity`）去长文/参数
- 稠密页（`v41-13-dense-page.png`）：
  - 标题「稠密重建」，顶部「导出重建包」；一句说明：`选一个稠密地图，点「打开三维地图」查看真实重建网格。手机只负责采集关键帧、导出数据包和渲染；稠密网格由电脑离线重建（不是手机实时生成）。`
  -「**了解重建与限制**」「使用帮助」两个按钮 → 弹窗收纳：方法/论文（TSDF/KinectFusion、Marching Cubes、Depth Anything V2/MiDaS）、非实时/非米制、孔洞/噪声/非水密、灰度、物理机未测、文件格式与 65,535 顶点上限、当前示例 42,025 顶点/70,735 三角/42,025 点来源等；
  - 选中地图只显示：名称、**`42025 顶点 · 70735 三角 · 42025 点`**、`重建关键帧 57 张 · 来源 …`、一句与 780 点稀疏地图的区分；**bounds、文件 MB、创建时间、方法长段、limits 原文不再在主区域显示**；
  - 主按钮「**打开三维地图（大预览 · 实体 / 点云 / 线框）**」；提示一行「实体 / 点云 / 线框 · 单指拖拽旋转 · 双指缩放 · 自动旋转」；
  - 地图库简化：「可用地图 N 个 · 内置示例 可用 · 已导入 N 个」、`安装内置 DEMO 副本`、`导入地图 ZIP`、`刷新`、列表（可选/删除）；外部目录与格式长文收进帮助弹窗；
  - 关键帧/重建包卡：一句说明 + `导出 / 分享重建包 ZIP（关键帧 + 位姿 + 点云）`，不再在主区贴采集规则长段。
- `Dense3DViewActivity`：顶部真相提示缩成两行（`电脑离线重建的真实场景 · 灰度 · 相对尺度（非米制）· 有噪声/孔洞。不是手机实时生成，也不是 780 点稀疏地图。`）；模式按钮改「**实体 / 点云 / 线框**」；FPS/格式/解析耗时/bounds/半径不再显示在界面上（仍写 `DENSE_3D_FPS` 与 **AppLog `EVT DENSE`**）；计数行只留 `N 顶点 · N 三角 · N 点 · 单指拖拽旋转 / 双指缩放`。**v4.1 新版查看器 & 限制弹窗截图未采集**（见 §7）；v4.0 已有真实渲染截图（`artifacts/v4.0.0-dense-recon/device-run/v4-03…09`）可参照，代码仅文案/可见性调整，渲染器未改。
- 其他：`DenseMapStore` 的加载/导入/安装/删除/导出与 `DenseKeyframeCapture` 的关键帧落盘仍保留，并新增 AppLog 事件。

### E. 更多面板：先用户动作，再进阶工具/诊断
- 标题改「更多 · 工具与诊断」；最上方新增「**常用**」卡（`v41-12-more-quick.png`）：`● 稠密重建 · 查看 3D 网格`、`● 空间导航 · 规划路线`、`● 日志与诊断 · 导出日志包`、`使用帮助与限制`、`离线回放演示（EuRoC 真实帧 · 自动保存）`；
- 原 YOLO 4 模式/测试图/对比、语义对象、运行统计、性能/模式、相机/内参、离线回放、v3/v4 入口、诊断、旧入口/关于全部保留在下方（进阶区）；v3/v4 长说明缩短，指向各自页面/帮助；
- 入口层级：主界面 `更多`（1 层）→ 空间导航/稠密重建/日志/帮助/回放；`地图库`（1 层）→ 地图操作；`地图库 → 稠密入口` 1 层；`旧 Studio`：`更多 → 旧入口 → Studio`（2 层）；`经典采集 / 旧版 SLAM` 2 层。

### F. 新增「使用帮助与限制」页（`HelpActivity`）
- 3 步开始（允许相机 → 开始扫描缓慢移动 → 保存并查看结果）；边界说明：只有相机、位姿相对尺度非米制、无 IMU（IMU 仅空间导航重力/尺度锚定）、3D 会漂移/跟丢、稠密为电脑离线重建、mesh 有孔洞/断裂/非水密/灰度、模型 AGPL-3.0、隐私、**物理 Mi 8 SE 未实测**；按钮「打开日志与诊断」「更多工具」提示。
- 主界面「帮助」直接进入（1 层）；稠密页/日志页也有入口；截图 `v41-11-help.png`。

### G. 自动日志系统（AppLog / LogExporter / 日志与诊断页）
- **`AppLog.java`**（新）：线程安全、自动写 App 专属外部存储 `Android/data/com.xunjing.slam/files/logs/session_<yyyyMMdd_HHmmss>.log`（无需存储权限、不联网）；每次 `init` 写会话头（App 版本/包/设备/Android/ABI/locale）；`EVT <分类>` 事件 + `PERF` 摘要；**2 MB/会话上限**，超出自动换新会话（`_pN`）；保留最新 **10 个会话**、最新 **8 个导出 ZIP**；`installCrashHandler` 抓未捕获异常写 `crash_<ts>.log` 并继续交回系统默认处理。
- 已接入事件：`APP`（onCreate/onResume/onPause/onDestroy）、`GUIDE`、`STATE`（状态变化）、`SCAN`（开始/暂停）、`REPLAY`（开始/完成/失败/停止）、`MAP`（保存成功/失败）、`KEYFRAME`（落盘）、`BUNDLE`（导出重建包）、`YOLO`（加载完成）、`DENSE`（页面/选择/查看器/加载/模式/安装/导入/删除）、`NAV`（A* 结果/清除/重力采样/保存）、`UI`（高级开关/入口）、`LOG`（打开日志页/导出/分享/复制）。关键事件仍写 Logcat（`AppLog` tag + 原 TAG）。
- **`PERF`**：扫描/回放时每 ~5 s 一行：state/running/replay 进度、voHz、avgMs、voFps、tracked、mapPts、glFps、YOLO mode/ready/runs/dets/lastMs、keyframesStaged；回放结束另写汇总（processed/poses/trackingFrames/fps/objects/yolo…）；A* 原始 expanded/cells/units/m 仍写 Logcat+NAV 事件；关键帧/包/dense 事件含数量/字节。
- **`LogExporter.java`**（新）：设备/环境 JSON、诊断文本、日志 ZIP 导出、FileProvider 分享、复制技术信息。
  - ZIP 内容：`events.log`（当前会话完整日志）、`sessions/*.log`（最近历史会话，最多 6 个；仅存在时）、`diagnostics.txt`（版本/设备/当前指标/最近地图/稠密地图/日志文件/最近 60 行事件）、`device.json`、`crash.log`（最新崩溃或「无崩溃记录」）、`README.txt`。
  - 导出位置：`logs/exports/xunjing-logs-<yyyyMMdd_HHmmss>.zip`；`ACTION_SEND application/zip` + FileProvider 临时读权限 → 系统分享面板（QQ/微信/文件等）。
- **`LogDiagActivity.java`**（新页「日志与诊断」）：自动日志状态（当前会话、条数、KB、最近写入、目录/路径）；友好摘要（版本、设备、最近状态、相机/标定、VO、识别、已保存地图数/最近地图、稠密地图数）；**导出 / 分享日志包 ZIP** 大按钮 → 成功弹窗（路径、KB、条目数、「分享 ZIP」）；**复制技术信息（诊断文本）**；最近 24 条自动事件（仅本页显示，主界面不铺日志）；帮助入口。
- 入口：主界面「日志与诊断」小按钮（1 层）、更多「常用」卡（1 层）、帮助页（2 层）、日志页内帮助。

## 2. 实测证据（API29，本次 v4.1；全部 `device-run/`）

环境：`xj_api29_x`（Android 10 / API 29，x86_64，1080×2340），Windows 主机 commit 极度紧张 → API29 以 **1536 MB / 1 core**（`emulator-start-v41.ps1`，-no-window -no-snapshot -gpu swiftshader_indirect）启动并保持 wrapper；此前 1024/1280/2048 多次尝试失败（OOM 杀模拟器，非 App 崩溃）。测试包：`benchmark/xunjing-mono-slam-4.1.0-x86_64-bench.apk`（102,952,104 B，versionName `4.1.0-x86_64-bench`，code 12）。**安装 `-r` 保留 v4.0 数据**（旧 map/关键帧/已安装 dense 副本/权限）。

- 首启/3 步引导：`v41-01/02/03-guide-step1/2/3.png`（真实 1080×2340）；UI dump `v41-ui-guide1.xml`/`v41-ui-guide3.xml` 含 ①/②/③ 文案、跳过/上一步/下一步/开始使用。AppLog：`GUIDE dismissed`（12:47:16）；首启 `first_run=true`（因 v4.0→v4.1 新引导未看过）。
- 默认主界面：`v41-04-main-simple.png`；UI dump `v41-ui-main-simple.xml` **不含** 位姿输出/VO 延迟/特征点/地图点/GLES 渲染；含「准备开始」「开始扫描」「保存地图」「高级：性能数据 ▾」「日志与诊断」「地图库/3D 视图/帮助」。截图确认大预览、无 CAM/fps/特征数 HUD，仅「● 等待开始」与 3D 入口。**六项工程数值默认隐藏**。
- 开始扫描 → 友好状态：`v41-05-main-scanning.png`（大号「正在初始化」+「请缓慢移动手机」+「正在扫描」按钮变「暂停扫描」；预览有真实特征点，HUD「● 正在初始化」）；AppLog `EVT STATE`、`EVT SCAN start …`、`PERF state=0 running=true … tracked=233 mapPts=0 glFps=20.6 yolo=hybrid/ready=true …`（AVD 虚拟场景只有原地转动，停在 INITIALIZING 是真实状态；mapPts=0）。
- 暂停：`v41-06-main-paused.png`（大号「已暂停」+「已暂停，点『继续扫描』接着来；地图已保留。」；主按钮「继续扫描」）；AppLog `EVT SCAN pause frames=… poses=0 tracked=231 mapPts=0`。
- 高级数据：`v41-07-main-advanced.png`（点「高级：性能数据」后：六项指标 0.0 Hz / 19 ms / 4.2 fps / 231 / 0 / 21.6 fps、重置地图、相机 0·640×480、VO/GL fps、YOLO 状态、内参条；按钮变「收起高级数据 ▴」）；AppLog `EVT UI advanced metrics shown=true`；`v41-08-current.png` 再次确认。
- 日志与诊断页：`v41-08-log-page.png`；显示「● 已开启 · 当前会话 session_20261228_124627.log」「本会话约 35 条事件 · 5.8 KB · 最近写入 12:49:52」、友好摘要（应用 4.1.0-x86_64-bench (12)、设备 Android10 API29、最近状态 已暂停(-2)、相机/标定、VO、识别 hybrid dets=2、已保存地图 1 个（v4.0 遗留 map_20261228_115803 · 780 点）、稠密地图 2 个（内置 DEMO 有））、日志目录路径、导出/复制按钮、最近 24 条事件（PERF/EVT）。
- 自动日志落盘（adb 实测）：`/sdcard/Android/data/com.xunjing.slam/files/logs/session_20261228_124627.log` 初始 653 B（含 onCreate/onResume/YOLO/Guide）；随后 5.8 KB / ~35 条；`logs/exports/xunjing-logs-20261228_125003.zip` **4,321 B**。
- 日志导出 & 分享：点导出按钮 → `LOG_ZIP_EXPORTED path=…/exports/xunjing-logs-20261228_125003.zip bytes=4321`、`LOG_PAGE_EXPORTED … entries=5`；弹窗 `v41-09-log-export-dialog.png`（路径/大小/条目/分享 ZIP）；点「分享 ZIP」→ **系统 ChooserActivity** `v41-10-log-share-chooser.png`（`am` 焦点 `android/com.android.internal.app.ChooserActivity`）；`AppLog LOG share chooser opened …`。**已 pull ZIP 到 `v41-logs-export.zip` 并校验**：
  - 条目 5：`events.log`, `diagnostics.txt`, `device.json`, `crash.log`, `README.txt`；
  - `events.log` 6,074 chars / 42 行，含 `onCreate v4.1.0-x86_64-bench code=12`、`EVT STATE`、`EVT SCAN start/pause`、`EVT UI advanced metrics shown=true`、`EVT APP onPause`、`EVT LOG export button pressed`、`export log package requested`；事件类型 EVT+PERF；
  - `diagnostics.txt` 6,837 chars，含 `== 运行指标`、`== 已保存地图`、`== 稠密地图`、`== 日志文件`、`== 最近事件`；
  - `device.json`：model `Android SDK built for x86_64`、Android 10 / SDK 29、abis `["x86_64","x86"]`、app 4.1.0-x86_64-bench、log session 名称；`crash.log` = 「（无崩溃记录）」；`README.txt` 632 B。
- 帮助页：`v41-11-help.png`（3 步 + 边界/隐私/AGPL/物理 Mi 8 SE 未测 + 日志入口）。
- 更多面板：`v41-12-more-quick.png`；UI dump `v41-ui-more-quick.xml` 含「常用」与 5 个快捷入口；旧 YOLO/相机/回放/v3/v4/诊断/旧入口仍在下方。
- 稠密页：`v41-13-dense-page.png`（标题「稠密重建」；了解重建与限制/使用帮助；`42025 顶点 · 70735 三角 · 42025 点`；`重建关键帧 57 张`；打开三维地图按钮；可用地图 2 个、已导入 1 个、内置示例可用；`安装内置 DEMO 副本`/`导入地图 ZIP`/`删除`；关键帧包 37 张/已导出 ZIP）；UI dump `v41-ui-dense-page.xml`；AppLog `EVT DENSE select … V=42025 T=70735 P=42025 keyframes=57`；Logcat `DENSE_UI_OPEN/SELECT`。**列表里显示的已安装副本/37 关键帧/旧 ZIP 来自 v4.0 持久化数据**（v4.1 安装保留），不是新生成；v4.1 未重新跑回放/导出重建包。
- 无 FATAL/AndroidRuntime crash（本次抓取期间 AppLog `crash.log` 无记录；运行中模拟器多次被主机 OOM 杀，属于 `device not found`，不是 App 异常；最后一次启动后安装成功但 10 秒内模拟器被杀，未再取到后续画面）。**v4.1 未测 PSS/FPS**（v4.0 参考：API29 低内存 AVD 实体 6.6–14.9、点云 6.0–17.4、线框 13.3–14.8 FPS，PSS 128,697 kB；API35 53.6–57.6 FPS，PSS 106,587 kB——见 v4.0 artifacts；v4.1 界面改动轻量、日志每 5 s 一行，未做新基准，不引用为 v4.1 实测）。

### 版本/构建（本次）
- arm64 clean `:app:assembleRelease` **BUILD SUCCESSFUL 1m30s**（20:43:52–20:45:12，low-memory Gradle args + CMake 串行 pools）；产物 `xunjing-mono-slam-4.1.0-release.apk` **68,776,512 B**（v4.0 68,760,033 → +16,479 B）。
- x86_64 bench `102,952,104 B`（v4.0 102,935,590 → +16,514 B）；版本 4.1.0 / code 12；native `libmono_slam 4.1.0`；`largeHeap=true` 保留。
- 签名/ABI/assets/旧 artifacts 不变等由 `verification.json` 自动核验（见 `scripts/finalize-v4_1-release.py`）。

## 3. 日志与隐私设计（摘要）
- 自动日志只在 App 专属外部目录（`files/logs/`），随写随 flush；写日志不申请网络/存储/位置/麦克风权限；日志只含事件、数值指标、设备型号/Android/ABI/屏幕/存储、地图/稠密摘要、关键日志与崩溃堆栈（如有），**不含照片内容、位置、麦克风**。
- 上限：单会话 2 MB → 自动换新；保留 10 会话 + 8 ZIP；`LogExporter.exportZip` 每次新建 ZIP，旧 ZIP 自动清理；`LogDiagActivity` 只展示最近 24 条 + 摘要；主界面默认 0 条原始日志。
- 转发：`ACTION_SEND application/zip` + `ClipData` + `FLAG_GRANT_READ_URI_PERMISSION`，由已有 `XunjingFileProvider`（external-files-path `.`）授权；用户主动点「分享 ZIP」才会调起系统分享面板。

## 4. 文件/代码清单
- 新增：`AppLog.java`、`LogExporter.java`、`LogDiagActivity.java`、`HelpActivity.java`。
- 修改：`MonoSlamActivity.java`（默认极简首屏/高级折叠/HUD/3 步引导/更多常用卡/AppLog+PERF 钩子/状态中文映射/帮助·日志入口）、`SpatialMapActivity.java`（主界面精简/高级折叠/A* 一句结果/NAV 日志）、`DenseMapActivity.java`（去长文/限制弹窗/一句统计/AppLog）、`Dense3DViewActivity.java`（简化文案/隐藏工程数值/AppLog）、`DenseMapStore.java`、`DenseKeyframeCapture.java`（AppLog 事件）、`AndroidManifest.xml`（注册 LogDiagActivity、HelpActivity；保留 Dense* 与 largeHeap）、`app/build.gradle`（4.1.0 / code 12）、`cpp/mono_slam_jni.cpp`（4.1.0）。
- 脚本：`scripts/finalize-v4_1-release.py`（自动核验）；`scripts/emulator-start-v41.ps1`（API29 1536/1core 启动）；`scripts/emulator-keepalive.ps1`。
- 未改算法/后端：mono_vo JNI、YOLO 4 模式/映射、几何/尺度/A*、稠密解析/渲染器、关键帧数据格式、导出包格式均与 v4.0 相同。

## 5. 已采集的 v4.1 截图（`device-run/`，均 1080×2340）
`v41-01-guide-step1.png`、`v41-02-guide-step2.png`、`v41-03-guide-step3.png`、`v41-04-main-simple.png`、`v41-05-main-scanning.png`、`v41-06-main-paused.png`、`v41-07-main-advanced.png`、`v41-08-log-page.png`、`v41-09-log-export-dialog.png`、`v41-10-log-share-chooser.png`、`v41-11-help.png`、`v41-12-more-quick.png`、`v41-13-dense-page.png`（另 `v41-08-current.png` 为高级态复核）。UI dump：guide1/3、main-simple、more-quick、log-page、log-export-dialog、help、dense-page。日志包：`v41-logs-export.zip`（4,321 B）。

## 6. 复现（本次实际命令要点）
- 启动：`emulator-start-v41.ps1 -WaitSec 150 -Avd xj_api29_x`（config hw.ramSize=1536M、-memory 1536、-cores 1、-no-window -no-audio -no-boot-anim -no-snapshot -gpu swiftshader_indirect）；wrapper 保持后台任务存活以保住 qemu。
- 安装/启动：`adb install -r bench-x86_64.apk` → `am start -n com.xunjing.slam/.MonoSlamActivity` → 首启 3 步 → 开始/暂停 → 高级 → 日志与诊断 → 导出 → 分享 → 帮助 → 更多 → 稠密重建。
- 拉取：`adb pull /sdcard/Android/data/com.xunjing.slam/files/logs/exports/xunjing-logs-*.zip`；`adb logcat -d`；`uiautomator dump`；`screencap`。
- 自动核验：`python xunjing/android/scripts/finalize-v4_1-release.py` → `verification.json`、`SHA256SUMS.txt`。

## 7. 未测 / 未采集 / 限制（必须如实告知）
- **物理 Mi 8 SE / 任何真机未测**；arm64 release APK 已 clean 构建并经签名/ABI/assets 校验，**未在 arm64 设备安装运行**（API29 用 x86_64 bench；arm64 仅构建校验）。
- **API35 的 v4.1 未复测**（主机 commit 不足，API35 2048 boot 被 OOM 杀；v4.0 的 API35 证据见 `artifacts/v4.0.0-dense-recon/device-run/v4-08/v4-09` 与 README_V4_DENSE_RECON.md）。
- **1080×2244 的 v4.1 小屏截图未采集**（v4.0 在 API35 查看器 1080×2244 有 57.4 FPS 截图；v4.1 布局改动后的主界面/日志页小屏未复测）。
- **v4.1 空间导航精简页截图未采集**（代码编译进 APK；主界面更多→常用→空间导航路径存在；模拟器在该步前被 OOM 杀，非 App 崩溃）；A* 一句结果与折叠逻辑为本版修改，**未在设备上重跑 A***；v3.1/v3.0 artifacts 有空间页/A* 历史实测。
- **v4.1 稠密「了解重建与限制」弹窗与新版 3D 查看器截图未采集**（页面打开/选择/dense 列表已在 `v41-13` 实测；查看器与弹窗代码编译进 APK；渲染器未改，v4.0 真实渲染截图仅作参照，不是 v4.1 新截图）。
- **v4.1 未重新跑 EuRoC 回放/关键帧采集/重建包导出**：v4.0 已实测 120 帧/113 位姿/37 关键帧/ZIP 2,464,374 B；v4.1 日志页与稠密页显示的 map_20261228_115803（37 关键帧、已导出 ZIP、780 点）是 v4.0 留存数据。v4.1 的 KEYFRAME/BUNDLE AppLog 事件路径已接入但未在本次回放中触发。
- **v4.1 未测 FPS/PSS/内存基准**（仅 v4.0 参考数据；v4.1 未声称性能不变或提升）。
- 未做：SAF ZIP 导入点击链路、外部 dense 副本跨 App 重启持久化单独复测、live Camera2 关键帧实拍、键盘/权限拒绝分支全组合、横屏/平板、深色浅色切换、TTS/无障碍完整审查、长时日志轮转（2 MB/10 会话逻辑未压满实测；仅验证正常导出与清理代码路径）、日志 ZIP 在 QQ/微信实际发送（仅验证系统 chooser 打开 + FileProvider URI）、点击「复制技术信息」后的剪贴板内容（按钮已显示，未实际粘贴校验）。
- 已知小瑕疵：稠密列表外部副本名称显示「（已安装副本）（已导入）」重复后缀；日志页最近事件为原始行（仅在日志页，主界面不显示）；「更多」下方旧技术卡文案仍较长（已明显缩短 v3/v4 主卡，高级区保留工程信息）。
- 主机环境：Windows commit 多次仅 0.7–3.7 GB → 模拟器反复被 OOM 杀（`device 'emulator-5554' not found`，App 无 crash 记录）；成功采集窗口 20:46–20:50（1536MB/1core）。此为工具环境问题，非 App 崩溃；所有未采集项均不伪造。
- 算法/精度边界沿用 v4.0：单目相对尺度、非米制、无 GT、无回环/全局 BA、无 IMU/VIO（IMU 仅空间导航重力/尺度锚定）；稠密为 host 离线 TSDF+Marching Cubes 原型、灰度、有噪声/孔洞/浮片、非水密、非测绘级；模型权重 AGPL-3.0；不联网、不上传。

## 8. artifacts 清单
- `xunjing-mono-slam-4.1.0-release.apk`（arm64，68,776,512 B）
- `benchmark/xunjing-mono-slam-4.1.0-x86_64-bench.apk`（102,952,104 B）
- `device-run/`（v4.1 截图 13 张 + UI dump + `v41-logs-export.zip`）
- `README_V4_1_UX.md`、`BUILD_INFO.json`、`verification.json`、`SHA256SUMS.txt`、`EVIDENCE_INDEX.md`、`scripts/`
- 参照（不改动旧产物）：`artifacts/v4.0.0-dense-recon/`（稠密真实渲染、API35、1080×2244、37 关键帧与重建包 v4.0 实测）；`artifacts/v3.1.0-hybrid-detector/`（v3 功能实测）。

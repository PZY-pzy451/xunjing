# Android 10 / API29 兼容验收与 v2.1.1 最终交付

**日期：** 2026-12-28　**目标设备OS：** 小米 MI 8 SE = Android 10 / API29  
**结论：** 已新建真实 Android10/API29 x86_64 AVD完成系统级兼容验证；x86_64原生回放**31.33fps、整段29.5Hz、TRACKING窗31.3→29.1Hz**（≥20Hz达成）；最终arm64 **v2.1.1/code8** 修复API29权限框应用名、More面板BACK退出问题，并通过1080×2244小屏、强杀重开、重命名、删除、地图库和3D加载验证。**API29 AVD虚拟相机不向YUV ImageReader投帧，live相机VO无法在AVD验证；物理Mi8SE live仍须用户实测。**

## 1. 最终用户APK（v2.1.1/code8）

- 目录：`D:\视觉仓储\视觉仓储_手机采集APK\v2.1.1-api29\`
- **推荐手机传输ZIP：** `xunjing-mono-slam-v2.1.1.zip` — 28,379,182 B；SHA256 `7c19e6df3f69364dba3b34870b76a791f4fbdb24e6fc2df6e42ae6455ece15e3`
- **APK：** `xunjing-mono-slam-v2.1.1.apk` — 42,200,095 B；SHA256 `c6782321eea962de7c8da9b36458d262f70a81b62ebd626eed65fd93d0e21bb5`
- 仅arm64-v8a；同dev签名可覆盖v1/v2.0/v2.1.0；仅CAMERA+HIGH_SAMPLING_RATE_SENSORS；主SLAM流程无IMU；application label/权限框统一显示“寻径·单目SLAM”。
- 原artifacts：`xunjing/android/artifacts/v2.1.0-api29-validation/`（43/43 PASS；BUILD_INFO/verification/SHA256SUMS/benchmark/device-run 61文件：26张API29截图、UI dump、logcat、map.json、meminfo）；报告[README_API29_MI8SE_COMPAT.md](<D:/视觉仓储/xunjing/android/README_API29_MI8SE_COMPAT.md>)；旧v2.0/v2.1.0 artifacts未改。

## 2. API29 AVD与实测数字

- 新下载 `system-images;android-29;google_apis;x86_64` rev13 + platform29（sdkmanager成功）；AVD `xj_api29_x`：Android10/API29、2vCPU、1080×2340@440；hw.camera.back=virtualscene。
- **性能/回放（x86_64原生，v2.1.1同性能代码）**：
  - **31.33 fps**，120帧；poses113/TRACKING113（94.2%）；elapsed3830ms
  - **整段29.5Hz；TRACKING窗31.3→29.1Hz（≥20Hz）**
  - VO mean27.3/P50 26.3/P95 46.5ms；queue_wait P50 0.06ms
  - 1个person对象；map `map_20261228_081518`（154,075B，113位姿/13KF/600点/15语义点）
- **YOLO bus.jpg**：4框 **88.4ms**（person.846/bus.836/person.753/person.687），与其它环境分数一致。
- **保存→强杀→冷启动→地图库→3D**：通过。
- **重命名（首次真实点击）**：改名`MI8SE_API29_Map`→保存→强杀重开仍保留→3D可再次打开。
- **删除**：确认框→删→`已保存0张地图`空状态。
- **1080×2244小屏**：主界面/地图库/3D按钮均在屏内、不遮挡；截图在`preview/`。
- **BACK**：3D→地图库、库→主页正常；More面板BACK关闭回主页（修复后）。
- **内存**：PSS88,134kB/RSS189,360/VmHWM195,940/threads22（库删后快照）；API29持久logcat无FATAL/ANR/UnsatisfiedLinkError。

## 3. v2.1.1修复

1. **API29权限框显示旧应用名“影像实验室”** → application label改为`@string/mono_name`；实测权限框“Allow 寻径·单目SLAM to take pictures and record video?”。
2. **More面板按BACK退出桌面** → 新增`onBackPressed()`：More→closeMore，guide→dismissGuide，其余默认；实测留MonoSlamActivity且主预览恢复。
3. versionCode8/2.1.1区分；相机/性能/语义代码与v2.1.0相同；API29 camera实验未留发布代码。

## 4. API29验证边界（重要）

- **API29 AVD live相机未完成VO验证**：`emulated`相机暴露0相机；`virtualscene`下相机ID0**预览/GLES/HUD/PiP正常（19.7–21.7fps）**，但EmulatedCamera3_QemuSensor不向YUV_420_888 ImageReader投递帧（640×480、YUV-only、preview=analysis均0帧）→live VO frames0、pose0。判断为API29 emulator HAL限制，不是App崩溃/权限失败；同一Camera2双流代码在API35 live实测28–29fps。**物理MI8SE live行为仍待真机。**
- API29仅x86_64 AVD实测；arm64 v2.1.1 clean构建+静态校验但未在API29物理机运行；物理Mi8SE/Reno10未测。
- API29回放/YOLO数字来自v2.1.1修复BACK前构建（性能代码相同）；最终build验证了BACK/库/3D/重命名/强杀/小屏/删除。
- 旧入口/长时/热未在API29重跑；语义仍1person/15点、不称准确/EuRoC误检风险仍在；YOLOv8n AGPL-3.0。

## 5. 最终验收矩阵（全部交付）

| 项目 | 结果 |
|---|---|
| Host EuRoC mono实测 | ORB mono Sim3 ATE0.1545m/init0.15s/0lost；自研mono_vo98.4%tracking/3resets/长段0.927m |
| Android ≥20Hz真实回放位姿 | API35 x86_64 speed29.49fps/27.8Hz；**API29 x86_64 speed31.33fps/29.5Hz**；accuracy22.1Hz |
| arm64转译回放 | 5.00fps（v2.0 1.68fps，3×）；<20Hz，非手机实测 |
| arm64 live处理 | 28.4–29.3fps/20.9ms（虚拟相机静止无位姿） |
| GLES叠加/3D/地图库 | API35+API29实测，3D52–57fps，保存/强杀/重开/重命名/删除/小屏 |
| YOLO host/Android | 320 host24.5ms/40.8FPS，mAP50 0.449；Android API29 bus 88.4ms/4框；模型93自测PASS |
| 语义地图MVP | 1person/15–17语义点，JSON/3D加载/对象点云真实；低召回、非准确仓库语义地图 |
| 用户可理解完整App | 首次引导/权限/状态/性能诊断/速度精度模式/YOLO开关/地图库/3D/旧入口；API10/15实测 |
| 物理Mi8SE上机 | ❌环境无真机；v2.1.1最终APK与回传清单就绪，待用户安装实测 |

**下一步（用户）：** 安装v2.1.1（建议zip传输）→按指南缓慢平移+旋转→截图HUD/性能卡/3D，反馈真机live TRACKING与Hz。若MI8SE live异常，重点提供logcat相机CAMERA_READY/YUV_AVAILABLE/MONO_FRAME与性能卡；必要时再增加fallback分辨率/关闭YOLO/进一步性能优化。

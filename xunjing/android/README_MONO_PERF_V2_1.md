# 寻径·单目 SLAM v2.1.0｜性能剖析、优化与 x86_64 原生 ≥20Hz 实测（task-19）

> v2.0.0 的唯一未达硬指标是 **Android ≥20Hz 位姿输出**。v2.1.0 做**真实性能剖析 + 优化 + 可验证实测**：
> 1) 给 v2.0 的 564 ms/帧（回放）与 31–85 ms（live）**加上分阶段 mean/P50/P95 计时**，定位瓶颈；
> 2) 优化 live YUV / 复用缓冲 / 线程优先级 / 去每帧 UI 刷新 / YOLO 低优先可关 / 回放解码预取 / VO 速度-精度模式；
> 3) **构建 x86_64 原生 benchmark APK，在同一 AVD（无 ARM 转译）实测真实 ≥20Hz**：speed+预取 29.49 fps、整段位姿 **27.8 Hz**（TRACKING 窗 28.7–31.5 Hz）；accuracy+预取 22.84 fps、整段 **22.1 Hz**（窗 22.7–25.0 Hz）；speed+预取+YOLO 关 35.44 fps（33.4 Hz）。
> 4) 最终 **arm64 v2.1.0 / code 7** 同签名可覆盖 v2.0（clean assembleRelease）；ARM 转译下 live 处理 **28–29 fps / VO mean 20.9 ms**（v2.0 31–85 ms、14–19 fps），回放 **5.00 fps / VO mean 194.5 ms**（v2.0 1.68 fps / 564.7 ms）——**ARM 转译回放仍 <20Hz，如实报告；Mi 8 SE 物理机未测，不把 x86_64 数字冒充手机**。
> 5) **v2.0.0 artifacts/报告未改**（SHA256 复核），v1/v0.x 未触碰；语义行为保持（conf 0.35、对象入库门槛 0.45、无仓库类宣称）。

---

## 0. 产物（`artifacts/v2.1.0-mono-perf/`）

| 文件 | 大小 | SHA-256 |
|---|---:|---|
| [`xunjing-mono-slam-2.1.0-release.apk`](artifacts/v2.1.0-mono-perf/xunjing-mono-slam-2.1.0-release.apk)——**用户 arm64** | 42,200,108 B | `b1ef3e8cdf944fd81f2e32c76ee9abe8301d8dc4a9550d5a69a6049afcdee774` |
| [`benchmark/xunjing-mono-slam-2.1.0-x86_64-bench.apk`](artifacts/v2.1.0-mono-perf/benchmark/xunjing-mono-slam-2.1.0-x86_64-bench.apk)——**x86_64 benchmark，仅证据，不随发布** | 76,375,656 B | `13d06ad7bb272d43f8ee8b4c1ebc4089ef28252a6f5aacab156ecaab9faccd92` |
| `libmono_slam.so`（arm64，167,808 B）/ `benchmark/libmono_slam-x86_64.so`（186,400 B） | — | 从 APK 提取，BUILD_INFO 记录 |
| `BUILD_INFO.json` / `verification.json` / `SHA256SUMS.txt` | — | 逐项校验；构建/实测数据/限制 |
| `device-run/` | 42 文件 | 11 张 1080×2340 截图、UI dump、原始 logcat、内存/权限/运行记录；`EVIDENCE_INDEX.md`、`RUN_NOTES.md` |
| `licenses/`（语义 AGPL/报告，继承 v2.0）/ 本报告 / `scripts/finalize-mono-perf-release.py` | — | 归属、校验脚本 |
| v2.0 旧产物 | 未改 | `artifacts/v2.0.0-mono-slam/` 根 3 项 + device-run 69 项 SHA256 复核通过；mtime 未变 |

- **arm64 release**：`com.xunjing.slam` 2.1.0 / **code 7**；minSdk 26 / targetSdk 35 / arm64-v8a；**仅 arm64-v8a 4 个 so**（无 x86_64）；同 dev 签名 `6bbbad21…2d707`；权限仍仅 CAMERA + HIGH_SAMPLING_RATE_SENSORS；APK 42.20 MB（+16 KB）。
- **benchmark APK**：同源码/同包/同签名；`-PbenchX86` 仅换 ABI（x86_64）+ versionName 后缀 `-x86_64-bench`；仅 x86_64 4 个 so（OpenCV x86_64 55.0 MB → APK 76.38 MB）；**不混入发布 APK**（发布包只有 arm64，校验确认）。
- 构建：`gradle -PbenchX86 :app:assembleRelease`（bench）；`gradle --no-daemon --max-workers=2 clean :app:assembleRelease`（arm64，模拟器停，**BUILD SUCCESSFUL in 24s**）；日志 `build-logs/slam-2.1.0-mono-perf/`。
- benchmark APK 是**实际被测二进制**（先仪器化基线 → 后加解码预取；最终 bench-04/05/06 均为该预取版）；之后仅 nativeVersion 文案 2.0.0→2.1.0 并重编 arm64，bench 未再重编/重跑（其诊断显示 libmono 版本串 2.0.0 属文案，x86_64 ABI/性能代码与日志一致）。

---

## 1. 结论速览（全部为模拟器同一 AVD；2 vCPU）

### 1.1 x86_64 原生 benchmark（无 ARM 转译，真实 EuRoC 120 帧逐帧 VO）
| 配置（x86_64 bench） | 端到端处理 | 位姿（整段 / TRACKING 窗） | TRACKING | VO mean / P50 / P95 ms | 备注 |
|---|---|---|---|---|---|
| live，preset 0 speed，YOLO on | VO FPS **25.4–26.9** | pose **0 Hz**（模拟器静态相机无视差，INITIALIZING） | 0 | **5.5 / 3.7 / 14.2** | frame_total p50 6.3；YOLO p50 141 ms；**live 处理 ≥20Hz** |
| 回放 accuracy（preset 1）无预取 | 20.05 fps | 19.4 Hz 整段 / 20.6–21.5 Hz | 116/120 (96.7%) | 40.2 / 39.0 / 57.1 | 基准=v2.0 同 preset；decode p50 5.2 |
| 回放 speed（preset 3）无预取 | 27.63 fps | 26.0 Hz / 20.9–30.3 Hz | 113/120 (94.2%) | 28.9 / 27.3 / 44.6 | 240 特征 |
| **回放 speed + 解码预取（默认）** | **29.49 fps** | **27.8 Hz / 28.7–31.5 Hz** | 113/120 (94.2%) | 29.6 / 28.1 / 44.5 | queue_wait p50 0.02 ms；YOLO on；objects=1 |
| **回放 accuracy + 预取** | **22.84 fps** | **22.1 Hz / 22.7–25.0 Hz** | 116/120 (96.7%) | 41.6 / 39.8 / 58.3 | 0 lost/resets；objects=1 |
| 回放 speed + 预取 + **YOLO off** | **35.44 fps** | **33.4 Hz / 35.7–36.0 Hz** | 113/120 (94.2%) | 27.4 / 27.1 / 39.7 | 证明 YOLO 在 2vCPU 的争用代价（~17% elapsed） |
| 回放 speed + 预取 + YOLO on（对照） | 29.49 fps | 27.8 Hz | 113/120 | 29.6 / 28.1 / 44.5 | 默认保留语义 |

> “整段”= poses / total elapsed（含 4–7 个初始化帧）；“TRACKING 窗”= app 的 1 秒滑动窗口 `poseHzWin`（仅 TRACKING 帧）；两者都如实列出。**≥20Hz 目标在 x86_64 原生上达成**：speed 整段 27.8Hz、accuracy 整段 22.1Hz，均有 ≥20Hz 的 TRACKING 窗口；不是插值/假轨迹——EuRoC 帧逐帧真实送入 mono_vo，pose 来自真实 PnP。

### 1.2 最终 arm64 v2.1.0（同 AVD，ARM 转译 libndk_translation；如实）
| 配置 | 实测 | 对比 v2.0 ARM 转译 |
|---|---|---|
| live（preset 0 speed，YOLO on） | **VO FPS 28.4–29.3**；VO mean **20.9** / P50 18.1 / P95 43.6 ms；frame_total P50 18.8；338 帧/~12s；**pose 0Hz**（静态相机无平移视差） | v2.0：VO 31–85 ms，14–19 fps → **≈2×** |
| 回放（preset 3 speed + 预取，YOLO on） | **5.00 fps**（120 帧 / 23.995 s）；poses 113，TRACKING 113/120；VO mean **194.5** / P50 197.6 / P95 241.1 ms；track 151.9；tri 27.7；decode p50 3.74（预取隐藏）；poseHzWin 4.3–5.4 | v2.0 accuracy：1.68 fps / 564.7 ms → **≈3×**，但**仍 <20Hz** |

**结论**：性能瓶颈主要是 **ARM 转译下 native VO 的 CPU 成本**（EuRoC preset 去畸变/KLT/PnP/三角化）+ 调度/UI/GC 开销；x86_64 原生证明同一代码、同一真实帧、同一逐帧 VO 在 Android 上可达 ≥20Hz；ARM 转译回放仍 <20Hz，Mi 8 SE 原生 ARM 未测——不能把 x86_64 29.5fps 说成手机性能，也不宣称 Mi8SE 已达标。

---

## 2. 剖析（v2.0 的 564ms / 31–85ms 到底是什么）

### 2.1 仪器化（`PerfStats`，task-19 新增）
- 最近 **180 样本**滑动窗口 → **mean / P50 / P95 / max**（ms）；`PERF_STAGE` 每行 logcat；More → 新增「性能 · 分阶段计时 / 模式（v2.1）」卡（`bench-07` / `ui-x86-more-perf-final.xml`）。
- live stages：`yuv_extract`（ImageReader Y 平面→复用 byte[]，含 I420 采样）、`jni_total`（含数组拷贝/回填）、`jni_copy`（JNI 总−引擎 processMs）、`vo_process`、`vo_track`、`vo_pnp`、`vo_tri`、`overlay_update`（2D/3D 投影→GL 点）、`frame_total`（arrival→overlay 后）、`ui_update`（主线程 `updateAllUi`）、`yolo_total/fwd/pre/post`、`vo_ms_yolo_busy/idle`（处理时 YOLO 是否 in-flight）、`gl_draw`（GL 线程 onDrawFrame 全部绘制）、`replay_decode`、`replay_queue_wait`、`replay_preview_ui`、`replay_loop_frame`。
- 采样点：`processFrame`（VO 返回后）、listener（提取）、replay producer/consumer、`tick`（UI 更新）、`onDrawFrame`（GL）、`submitYolo`/`associateJob`（YOLO）。
- 结果同时写 `logcat`（`SLAM_PAUSE` 时 `PERF_SUMMARY live`、`REPLAY_DONE` 时 `PERF_SUMMARY replay` + 全 stage）——见 `device-run/logcat-*`。

### 2.2 阶段实测（x86_64 原生）
- **live 基线（preset 0，YOLO on）**：VO **mean 5.5 / P50 3.7 / P95 14.2 ms**；track P50 1.69；`yuv_extract` P50 0.13 / mean 0.99；`jni_copy` P50 0.10；`overlay_update` P50 0.03 / mean 1.06；`frame_total` P50 6.3 / P95 21.8；`ui_update` mean 2.35 / P50 0.92；`gl_draw` mean 0.17 / P50 0.07；YOLO mean 155.9 / P50 141.2。**VO 处理本身远快于相机 ~30fps 帧间隔**；live 的 VO FPS 25–27 受相机输入节拍限制，不是 VO 算不动。YOLO busy vs idle VO 5.45 vs 6.46 ms（2vCPU 上影响小）。
- **回放 accuracy 基线（preset 1，无预取）**：VO **40.2 / 39.0 / 57.1 ms**（track 27.1、tri 8.6、pnp 1.0）；decode mean 7.43 / P50 5.19 / P95 19.54；overlay P50 0.24；ui_update P50 1.02；GL draw P50 0.36 / mean 1.48；frame_total P50 46.4 / P95 66.6；YOLO P50 152.9；YOLO busy vs idle VO 40.01 vs 40.30 ms（无显著争用）。端到端 **20.05 fps**、整段位姿 19.4Hz、TRACKING 窗 20.6–21.5Hz。
- **回放 speed（preset 3）**：VO **28.9 / 27.3 / 44.6 ms**（track 17.0、tri 8.15、pnp 0.95）；decode P50 4.14；frame_total P50 33.2；**27.63 fps**、整段 26.0Hz；TRACKING 113/120。
- **v2.0 的 564ms 解释**：v2.0 日志没有 stage 分解，但把同一份 EuRoC preset 代码换到 **x86_64 无转译** 后 VO 仅 ~39–40ms；ARM 转译下 564ms ≈ 14× 转译开销。**主瓶颈是 native VO 在 libndk_translation 下的 CPU 成本（去畸变 + KLT 41 窗/400 特征 + PnP + 三角化），不是 JPEG decode、不是 GLES、不是 Java Y 提取**。v2.0 live 31–85ms 亦主要是转译下的 VO（live 无畸变小 preset；x86_64 同 preset 仅 5.5ms）；其上叠加每帧 UI 重建、缓冲分配、YOLO 转译 ~0.5–1s 的 CPU 干扰。
- **x86_64 上各副开销排序**：VO 28–42ms > decode 4–8ms（预取后隐藏）> YOLO（异步；2vCPU 争用代价约 17% elapsed）> frame/overlay/UI/GL (<2ms 级)。因此优化重点 = **减 VO 工作量（speed preset）+ 隐藏 decode（预取）+ 调度/分配/每帧 UI 开销**；live 则已受相机帧率限制。

---

## 3. v2.1 优化（全部真实、可开关/可核验）

1. **live 路径**
   - **复用缓冲区**：`extractGray` 填入复用 `mGrayBuf`（不再每帧 new 0.3 MB）；YOLO I420 采样复用 `mI420Buf`（仅 `!mYoloInFlight` 时覆盖，安全）；回放 producer 复用 `px` 数组。
   - **线程优先级**：相机 HandlerThread / 回放消费线程 `THREAD_PRIORITY_URGENT_DISPLAY(-8)`；YOLO 单线程 `THREAD_PRIORITY_BACKGROUND(10)`；回放解码 producer `DEFAULT(0)`。日志 `THREAD_PRIORITY camera=-8 yolo=10`。
   - **去掉每帧 UI 重建**：v2.0 每处理一帧 `runOnUiThread(updateAllUi)`；v2.1 由 350ms ticker + 状态变化刷新（`ui_update` P50 0.66ms on ARM / 0.92 on x86_64；主线程不再被每帧字符串/控件重建打断）。
   - **overlay/GL 分配**：v2.0 已有 GL `RENDERMODE_WHEN_DIRTY`+pulse；v2.1 沿用，仅计测 `gl_draw`（P50 0.05–0.36ms，非瓶颈，未改绘制逻辑）。
   - **YOLO 低优先 + 可关**：`mYoloEnabled`（prefs `yolo_enabled`，默认开）；More 性能卡开/关；关闭后 live 不再提取 I420、回放不再提交检测。conf 0.35/IoU 0.45/Object gate 0.45 **不变**，语义行为与 v2.0 一致。
   - **VO 模式**：默认**速度优先**（live preset 0：target 300/klt21/fb5；replay **preset 3**：EuRoC-based target 240/klt31/fb20/max_new100/pnp120/init 50pt·14px·2.5°/tri 2.5°）；**精度优先**（live preset 4：target 400/klt31/levels4/fb10；replay preset 1：上游 EuRoC 原始）；More 性能卡一键切换（持久化 `vo_perf_speed`；切换重置当前地图、下一帧重建引擎）；日志 `VO_MODE_SWITCH`。
2. **回放路径**
   - **解码预取线程**：producer 线程提前把真实 JPEG 解码为 RGB_565 Bitmap + 灰度 byte[]，放入容量 3 的 `ArrayBlockingQueue`；VO consumer 线程逐帧 `processFrame`（**每帧真实 VO，不跳帧/不重复/不插值**）；`replay_queue_wait` P50 0.01–0.02ms → decode 隐藏在 VO 后；`replay_decode` 自身在 2vCPU 下 P50 3.4–8.1ms（被抢占时 P95 高，但不阻塞）。
   - **预览节流**：`setImageBitmap` 仅每 2 帧（`replay_preview_ui` P50 0.15ms）；VO 仍处理全部 120 帧；HUD 统计与 pose 输出按实际处理。
   - **复用**：解码 `px` 数组复用；灰度每帧分配（producer），避免复用与队列并发冲突。
3. **预设与默认**（`mono_slam_jni.cpp`）
   - 0 live-speed（v2.0 Android 调参，未变）；1 EuRoC accuracy（上游）；2 Isaac（未用）；**3 EuRoC speed（新）**：240 特征、KLT 31、levels3、fb20、max_new100、RANSAC120、init_min_points 50、init_disparity 14px、init_tri 2.5°、tri 2.5°/3px、max_lost4；**4 live accuracy（新）**：400 特征、KLT31、levels4、fb10、init 45pt/12px/2.5°、RANSAC200。`makeInfo` 加 `preset_mode`。
   - 默认：**速度优先**（`P_VO_PERF_SPEED=true`）。理由：给 Mi8SE 的 ≥20Hz 留余量（x86_64 speed 29.5fps vs accuracy 22.8fps），EuRoC 上 TRACKING 94.2% vs 96.7%（少 3/120 帧）。用户可切精度优先。
4. **诊断/UX**：More 新卡显示模式、YOLO 开关、线程优先级、全部 stage mean/P50/P95/max、GL draw；顶部/日志/地图 stats 记录 mode/yolo；未改变主体 UI/功能/旧入口。
5. **x86_64 benchmark 支持**：Gradle `-PbenchX86` → `abiFilters x86_64`、versionName 后缀；CMake `XUNJING_TARGET_ABI`/`XUNJING_OPENCV_LIB`；`jniLibs/x86_64/libopencv_java4.so`；同包同签名；**发布 arm64 构建不传该属性 → 仅 arm64**。

**优化前后对比（x86_64 原生，同 AVD 同真实帧）**
- accuracy：20.05 → **22.84 fps**（+14%）；整段位姿 19.4 → **22.1Hz**；VO P50 39.0 → 39.8ms（几乎不变；收益来自预取/调度/UI）；decode 从串行 5.2ms 变为隐藏。
- speed：27.63 → **29.49 fps**（+6.7%）；整段位姿 26.0 → **27.8Hz**；VO mean 28.89 → 29.56（2vCPU 与解码并行略争用），但端到端更快。
- ARM 转译 live：14–19 → **28–29 fps**（VO 31–85 → 20.9ms）；ARM 转译回放：1.68 → **5.00 fps**（VO 564.7 → 194.5ms；accuracy→speed 差异 + 预取/调度/UI/缓冲共同）。
  - 注意：ARM 转译 live 提升也可能部分来自 v2.1 调度优先/减少 UI/GC；未做逐项消融（诚实说明）；回放 v2.0→v2.1 同时换了 speed preset + 预取 + 调度，非单一变量。
- **x86_64 原生 ≥20Hz 归因**：去掉 ARM 转译后，即使 v2.0 同款 accuracy preset 已 20.05fps（TRACKING 窗 20.6–21.5Hz）；v2.1 的 speed preset + 预取 + 调度把足量余量做实（整段 27.8Hz / 22.1Hz）。

---

## 4. 实测环境与可复现

- AVD：`xj_api35_x`，Android 15/API35，x86_64 + libndk_translation，**2 vCPU**（`adb shell nproc=2`），显示 1080×2340，模拟器 36.5.10 headless WHPX；模拟后摄 ID1。
- x86_64 bench：`adb install -r benchmark/xunjing-mono-slam-2.1.0-x86_64-bench.apk` → live 基线 → More → 性能卡切 accuracy/speed → 离线回放；日志 `logcat-bench-x86-*.txt`；UI/截图 `bench-*`、`ui-x86-*`。
- arm64：`adb install -r artifacts/...releases.apk`，`pm clear` → 首次引导/权限 → live → More → 回放 speed；日志 `logcat-arm64-v21-*.txt`；`arm-*`。
- 复现：`gradle -PbenchX86 :app:assembleRelease`；`gradle --no-daemon --max-workers=2 clean :app:assembleRelease`；`python scripts/finalize-mono-perf-release.py`。
- 原始数据/日志：`device-run/EVIDENCE_INDEX.md` 索引；`RUN_NOTES.md` 详细观察；`BUILD_INFO.json` 机读。

---

## 5. 诚实边界 / 未完成

1. **物理 Mi 8 SE / OPPO Reno10 未测**；x86_64 原生 29.5fps 与 ARM 转译 5.0fps **都不是手机实测**。Mi8SE 是 ARM 原生（无转译）+ 8 核，理论上应介于两者之间，但 CPU 频率/热/OpenCV 指令路径未知 → **不宣称 Mi8SE 已达 ≥20Hz**。x86_64 benchmark 证明“代码+真实逐帧 VO 在 Android 原生 ABI 上可达 ≥20Hz”；ARM 转译回放 <20Hz 如实报告。
2. **live 位姿 0Hz**：AVD 虚拟相机静态场景无平移视差（`parallaxPx=0.0`，INITIALIZING 正确）；无法在模拟器验证 live 真实 TRACKING/poseHz；真实 TRACKING 证据来自内置 EuRoC 120 帧离线回放（EuRoC 标定，UI 明示，非 Mi8SE 实拍）。live “≥20Hz” 仅指处理帧率/VO FPS（x86_64 25–27；ARM 28–29），**不是位姿 Hz**。
3. **回放 TRACKING**：speed 113/120=94.2%（x86_64 与 ARM 转译均 113），accuracy 116/120=96.7%；speed 少 3 帧（first frame 4 on x86 / 7 on ARM；0 auto-resets）。未做 GT 误差评测（无 GT 输入/不拿 GT 调参）；无回环/BA、单目相对尺度、auto-reset 改世界系、漂移均继承 mono_vo/v2.0 限制。
4. **2 vCPU**：AVD 仅 2 核，YOLO/解码预取/VO/GL 争用明显（YOLO off 时 speed 35.4fps）；Mi8SE 8 核上争用结构不同。x86_64 结果不能线性外推。
5. **预取内存/调度**：队列 3 帧（每帧 ~0.36MB gray + RGB_565 Bitmap 0.72MB + 临时 px 1.44MB）；x86_64 PSS 132.9MB；ARM v2.1 PSS 183.2MB（v2.0 ARM 202.4MB，略有下降，非泄漏测试）。`replay_decode` 在 2vCPU 上 P95 达 27–40ms（被 VO 抢占），靠预取隐藏；不是 decode 变快。
6. **YOLO**：conf 0.35/对象门槛 0.45 保持不变；x86_64 回放 YOLO P50 152–254ms、偶发 1.18s 离群（2vCPU 争用），live P50 141ms/0 检出；ARM 转译 live P50 211ms、回放 P50 276ms；语义结果仍为 1 个 person 对象（x86 speed/accuracy/ARM 回放日志 `objects=1`）；EuRoC 灰度误检/漏检、COCO80 无仓库类、仅 17 语义点、低置信 bench/sheep 被拒——不宣称准确语义。ARM 地图文件在关机前 pull 为 0 字节，未纳入 artifacts（`MAP_SAVED_OK ... objects=1` 日志为证；v2.0 完整 map 仍在旧 artifacts）。
7. **未单独测试**：1080×2244 / 物理小屏；live accuracy preset 4（模拟器无 live 视差/未切到它跑回放）；长时/热/泄漏；旧入口在 v2.1 未逐一重开（代码/Manifest 未改，v2.0 已验；v2.1 首次引导后 CAMERA 流程已验）；重命名/空状态（继承 v2.0）、YOLO zidane、3D/地图库完整回归（v2.1 未改这些类；v2.0 已验证）。
8. **设置与重置**：切换 VO 模式会 `resetSlamState`（清空当前地图/统计，下一帧重建引擎）；回放运行中禁止切换；YOLO 开关立即生效（在途任务完成）。More 性能卡很长（全 stage 表），可滚动；`More` 打开时 ticker 停止，刷新用按钮。
9. **许可**：YOLOv8n-320 权重 AGPL-3.0（Ultralytics）；`licenses/` 附归属/报告；`mono_vo` 自研。
10. **旧 artifacts**：v2.0.0 根/device-run 校验全过、mtime 未变；v1.0/v0.4/v0.3/v0.2/v0.1 未触碰（关键哈希/SHA256SUMS 复核）。

---

## 6. 校验（`scripts/finalize-mono-perf-release.py`）

自动检查含：arm64 APK 哈希/大小/140 条目/仅 arm64 4 so/ELF arm64/JNI 导出/16KB/同证书/zipalign/badging 2.1.0 code7/权限/launcher；benchmark APK x86_64-only 哈希/版本/4 so/ELF x86-64；assets 模型 sha/回放 120 帧；DEX/源码含 PerfStats、presets 3/4、线程优先级、缓冲复用、预取、VO/YOLO 开关、mode 日志；纯单目源码审计；x86_64 六组实测日志数值、ARM v2.1 live/replay 数值、内存/无 FATAL；11 张截图/UI dump；v2.0 根 3 + device-run 69 校验、v1.0/v0.4 关键哈希与 SHA256SUMS；构建日志；RUN_NOTES/EVIDENCE_INDEX；README；旧报告存在。`verification.json` 记录逐项结果。

# 寻径 · 单目 SLAM v5.0.0 — 本机全自动稠密重建（On-Device Dense）

> **版本 5.0.0 / versionCode 13**（基于 v4.1.0 / code 12；核心 VO/YOLO/空间/稠密导入导出算法不变）。
> A 阶段目标：**无需电脑** —— 手机用已采集的真实关键帧 + VO 位姿/K/D，在本机完成 **MiDaS small 深度 → 逐帧对齐 → TSDF 融合 → Marching Cubes**，注册到 `dense_maps/ondevice_<mapid>`，并自动在 GLES 查看器打开（实体/点云/线框）。
> 依赖：cpp-core **task-29** `libdense_ondevice.so`（x86_64 + arm64-v8a；JNI 4 参签名 `nativeReconstruct(modelPath,datasetDir,outDir,maxDim)`，`nativeVersion()`；NEEDED：libopencv_java4/libc++_shared/libm/libdl/libc）。**库已集成并真实在 API35/API29 模拟器跑通 37 关键帧**。
> 诚实边界（先读）：**物理 Mi 8 SE / 任何真机未测**；本版实测为 **x86_64 模拟器（API35 Android15 / API29 Android10）**；arm64 release 仅 clean 构建+签名/ABI/资产校验，**未在 arm64 设备安装运行**。结果是 **本机生成的真实新几何，不是内置 DEMO、不是 host task-26 资产**；与 host 37KF 的 26,422V/45,503T 略有差异（见 §4）。相对尺度、非米制、灰度、有噪声/孔洞/浮片、非水密、无 GT 精度。**语义着色（Stage C）未集成到本版**（task-33 的语义文件只适用于 42,025V 内置 demo，不适用于 on-device 新几何；未套用、未冒称）。

交付：`artifacts/v5.0.0-ondevice-dense/`（arm64 APK、x86_64 bench、v5 实测截图/日志、on-device 输出 xmesh/PLY/meta/result、host 参考、README、BUILD_INFO、verification、SHA256SUMS、脚本）。旧 artifacts（v0.2–v4.1）全部保持原样（**317/317 SHA 条目未变**）。

---

## 1. 交付物 / 版本
- `xunjing-mono-slam-5.0.0-release.apk`（arm64-v8a only，minSdk26 / target35，v2+v3 签名）— **130,891,798 B**，sha256 `f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33`。比 v4.1（68,776,512 B）**+62.1 MB**：主要来自内嵌 **MiDaS v2.1 small ONNX 66,764,249 B** + `libdense_ondevice.so`（arm64 228,504 B）+ 代码。
- `benchmark/xunjing-mono-slam-5.0.0-x86_64-bench.apk` — **165,100,116 B**，sha256 `9406a45bf1874d596e844055c62ee9c7c46519a0e09d6bb8de058941eaab23ac`（同一源码/资产/签名，仅 ABI/bench 后缀；用于 x86_64 AVD 实测）。
- 关键资产（APK 内已核）：
  - `assets/mono/depth/midas_v21_small.onnx` 66,764,249 B sha256 `2d8c6cb8f415229daf1eb041024208e2608c9f98e17c81cc7c6ecb449c56fd58`（MIT，见同目录 LICENSE）；首次使用时复制到 `external-files/models/midas_v21_small.onnx`（API35 实测 0.98 s，API29 1.7 s；之后复用）。
  - `lib/x86_64/libdense_ondevice.so` 241,808 B sha256 `1584097e6c515b9a0e8e7cb641209f039830c3ec61c1fed1f5eed5c736273aa5`；`lib/arm64-v8a/libdense_ondevice.so` 228,504 B sha256 `3ced0aa704cae6be52698245bec2ceeeb303a24536b1d7fdc57ac920e52ad290`；复用已有 `libopencv_java4.so` 与 `libc++_shared.so`。
- 代码：新增 `OnDeviceDense.java`（JNI 封装 + `isAvailable/version/friendlyVersion`）、`OnDeviceDenseJob.java`（单例后台 Job：模型准备 → dataset staging → native → 进度轮询 → meta 归一化/注册 `ondevice_<mapid>` → 清理/错误/取消）、`OnDeviceDenseActivity.java`（进度/取消/重试/成功页/自动打开 3D）；修改 `MonoSlamActivity`（保存成功后自动触发 + More quick 入口不变）、`DenseMapStore`（`Entry.onDevice`、`本机重建 ·` 名称）、`DenseMapActivity`（本机生成卡/一键按钮/auto 开关/来源/计数/帮助文案）、`Dense3DViewActivity`（on-device 真实来源文案）、`HelpActivity`、`LogExporter`（诊断含本机重建段）、`AndroidManifest`（注册 OnDeviceDenseActivity）、`app/build.gradle`（5.0.0/code13）、`mono_slam_jni.cpp`（native `libmono_slam 5.0.0`）。**v4.1 极简主屏/3 步引导/日志 ZIP/空间精简页/导入导出全部保留。**

## 2. 用户流程（v5 A 阶段）
1. 正常扫描（live）或 **离线回放 EuRoC**；关键帧/位姿/K/D 采集同 v4（回放每 3 帧，37 KF）。
2. **保存地图成功** → 若关键帧 ≥2、原生库可用、且「保存地图后自动本机生成」为开（**默认开**，Dense 页可切）→ 自动进入「本机生成稠密地图」页：准备模型/关键帧 → 本机重建 → 保存注册 → **自动打开三维地图**（`autoOpen=true`）。
3. 或从 **更多 → 稠密重建 → 本机自动生成卡 →「● 在本机自动生成稠密地图（用最新的关键帧地图）」** 手动一键启动（无需选文件/无需电脑；`autoOpen=false`，成功后点「打开三维地图」）。
4. 进度页显示真实阶段（读取 `outDir/progress.txt`）：`深度推理 i/n`、`深度对齐`、`TSDF 体素融合 i/n`、`Marching Cubes`、`导出`、`完成`；并显示已用时间、模型首次复制进度；**停止**（准备阶段立即停；native 运行中则请求停止，当前阶段结束后不再自动打开，已算完结果仍会保留到稠密地图库——UI/README 如实说明）、**返回**（后台继续，完成后在稠密重建列表出现）、失败时 **重试** 并保留原 map/keyframes。
5. 成功后 `dense_maps/ondevice_<mapid>/`：`dense.xmesh`、`dense_mesh.ply`、`dense_points.ply`、`dense_meta.json`、`depth_alignment.json`、`ondevice_result.json`、`ondevice_run.json`；Dense 页/列表/查看器自动识别为 **「本机重建 · …」**，来源 `本机自动重建（on-device）· 原始地图 … · 关键帧 N 张`，可删除（与外部导入同一 `DenseMapStore.delete`，内置 DEMO 受保护）、可重启后再次打开（重装/重启保留）。**不覆盖内置 DEMO/host 资产**。
6. 日志：`AppLog` 新增 `ONDEVICE` 事件（start/model copy/model ready/native start/progress state/done 含 V/T/P、总耗时、depth/align/tsdf/mc 分阶段、entry、dir/auto trigger/auto open/cancel/fail）；`PERF`/`STATE`/`DENSE` 等保留；日志 ZIP `diagnostics.txt` 新增 `== 本机重建（on-device）==`（native 版本、state、last、model 路径、result JSON）。

## 3. 实测结果（真实 AVD；全部截图/输出已 pull 到 artifacts）

### API35 AVD（Android 15，x86_64，`xj_api35_x`，2048MB，1080×2340）
- 安装/启动 `5.0.0-x86_64-bench code=13`；`libdense_ondevice.so` 成功加载（nativeloader 日志），Dense 页显示「本机重建库：xunjing-dense-ondevice 0.1.0 (MiDaS v2.1 small 256 / RANSAC align / TSDF / table-free MC)」。
- **手动一键**（37 KF `map_20261228_115803`；为 API35 测试把 v4.0 真实 map 目录 push 到 external mono_maps；**非内置/非 host mesh**）：
  - 首次模型复制 0.98 s（66,764,249 B）；本机 native：**ms=18,697**（depth 14,711 · align 317 · TSDF 1,938 · MC 62 · export 20）；**37/37 关键帧**；**V=24,681 / T=41,935 / P=24,681**；voxel 0.425835 units；grid 128×81×88；avg inlier 0.4859；median rel err 0.0825；`dense.xmesh` 972,224 B、`dense_points.ply` 370,462 B、`dense_mesh.ply` 1,211,917 B（out dir 2,571,653 B / 7 files）。成功页 `v50-05-ondevice-success.png`（实测 19.8 s 总耗时显示，native 18.7 s）。
  - GLES 查看器 `v50-06-viewer-ondevice-solid.png`：DENSE_3D_LOADED V=24681 T=41935 P=24681, load_ms=146；VBO 1.66 MB（indexed）；实体 **56.8/55.3/55.5/54.8 FPS**；点云 57.0 FPS（`v50-07`）；线框 52.7/48.3 FPS（`v50-08`）；旋转实体 55.6/54.9 FPS（`v50-09`）；场景可见真实 EuRoC 结构碎片。
  - 页面 PSS：`TOTAL PSS 108,984 kB`（`v50-meminfo-api35-ondevice.txt`，成功页；Native Heap 65,608 kB；RSS 207,564 kB）。查看器 PSS 未单独抓。
- **全自动链路（保存→本机重建→自动打开 3D）**：在 API35 上从 More 打开「离线回放演示（EuRoC 真实帧 · 自动保存）」跑 120 帧：
  - 自动生成新地图 `map_20261228_133831`（37 KF，`DENSE_KF_SAVED`）→ 自动打开本机生成页（`ONDEVICE open generation page ... autoOpen=true`）→ 模型已缓存直接 native（`auto trigger after save` 事件）→ **done ms=18,039**（depth 14,359 · align 229 · TSDF 1,759 · MC 63）→ 同 V=24,681/T=41,935/P=24,681 → **`auto open 3D viewer entry=ondevice_map_20261228_133831`** → viewer loaded 113 ms（`v50-13` 回放、`v50-14` 进度、`v50-15` 自动打开的 3D、`v50-16` 成功页）。
  - 回到 Dense 页：`可用地图 3 个 · 内置示例 可用 · 本机重建 2 个 · 其他导入 0 个`；列表出现两条 `本机重建 · 本机稠密 · EuRoC MH01 离线回放 · 12-28 11` 与 `… 12-28 13`（`v50-18`）；选中条目 `v50-12`：`24681 顶点 · 41935 三角 · 24681 点`、`重建关键帧 37 张 · 来源：本机自动重建（on-device）· 原始地图 map_20261228_115803`、`（本机自动生成）`。
  - 重开：重装 v5 APK 后，先前 ondevice `115803` 仍列出/选中并成功打开查看器（`v50-06`）；自动生成的 `133831` 也在列表并可打开。
- 日志：导出 ZIP **7,817 B / 6 条目**（`events.log`、`sessions/session_20261228_133243.log`、`diagnostics.txt`、`device.json`、`crash.log`、`README.txt`；`v50-logs-export.zip`，日志页 `v50-19`，导出弹窗 `v50-20`）——`events.log` 54 行含 **11 条 `EVT ONDEVICE`**，包含 `auto trigger after save`、`native start`、`done … V=24681 T=41935 … ms=18039`、`auto open 3D viewer`；`diagnostics.txt` 含 `== 本机重建（on-device）==`、`SUCCESS`、native 版本/result；`crash.log` 无崩溃；无 FATAL/OutOfMemory。

### API29 AVD（Android 10，x86_64，`xj_api29_x`，1536MB，1080×2340）
- 安装 v5 bench；`map_20261228_115803`（37 真实 KF，v4.0 留存）直接可用；Dense 页 →「● 在本机自动生成稠密地图」→ 本机生成页：
  - 首次模型复制 1.7 s；真实进度截图 `v50-22-api29-ondevice-progress2.png`：**「正在本机生成… 深度推理 28/37」**、进度条、已用 38.9 s（来自 `progress.txt`）。
  - **成功**：`v50-23-api29-ondevice-success.png`；**总 ms=61,496**（depth 42,483 · align 587 · TSDF 6,695 · MC 31）；**37/37 KF；V=24,681 / T=41,935 / P=24,681**（与 API35 相同）；voxel 0.42583462；`ondevice_map_20261228_115803` 注册成功。
  - 查看器 `v50-24-api29-viewer-ondevice-solid.png`：load 594 ms；VBO 1.66 MB；实体 12.2–15.6 FPS（API29 低内存 SwiftShader；符合 v4.0 的 6–15 FPS 量级）。
  - PSS：成功页 `TOTAL PSS 103,004 kB`（`v50-meminfo-api29-ondevice.txt`）；查看器 `TOTAL PSS 116,138 kB`（`v50-meminfo-api29-viewer.txt`）。
- 日志 `session_20261228_134203.log` 3,532 B（含 model copy/native start/done/SUCCESS），已 pull 到 `device-run/logs_api29_pulled/`。

### 与 host 参考的差异（如实）
- cpp-core host（同一 37KF v4.0 bundle、同一 MiDaS、maxDim=128）：**26,422 V / 45,503 T / 26,422 点，6.97 s，峰值 RSS 288 MiB**（`host_reference/`）；160 档：37,596 V / 63,628 T，7.37 s。
- 手机 AVD 两套系统（API35 & API29）本机均得到 **24,681 V / 41,935 T / 24,681 点**（互相一致，但不是 host 的 26,422/45,503）。差异约 6.6% 顶点，可能来自 Android OpenCV DNN/CPU 浮点差异 → 深度/RANSAC/TSDF 细节不同；**未冒充 host 数字**；Android 结果以 `ondevice_result.json`/`dense_meta.json` 为准。也**不是** task-26 的 57KF 42,025V/70,735T 资产。
- 耗时：API35 18.0–18.7 s（x86_64 AVD 2 核）；API29 61.5 s（1536MB 低内存 AVD）。host 6.97 s 为 PC/WSL 数字。**真机性能未测**。
- 质量/限制：单目 MiDaS 相对深度 + RANSAC 对齐到 VO 780 点（avg inlier 48.6%、median rel err 8.25%）；TSDF+MC 原型：有噪声/孔洞/浮片；灰度顶点色；相对尺度、非米制、非水密；无 GT 精度；不是实时（单次 18–62 s，SLAM 已停后执行）。

## 4. 本次未测 / 未做（必须如实告知）
- **物理 Mi 8 SE / 任何真机未测**；arm64 release clean 构建（1m31s）并签名/ABI/assets 校验，**未在 arm64 设备安装运行**；API35/API29 实测均为 x86_64 bench。
- **API35 的 1080×2244 小屏 v5 未复测**（本次 API35 在 reset 后 1080×2340；API29 为 1080×2340）；v4.1/v4.0 有 1080×2244 历史证据，未把旧截图当 v5。
- **on-device 结果「删除」按钮本次未实际点击**（`DenseMapStore.delete` 复用 v4.0 已实测的外部副本删除路径；本次实测了列表、来源、重开/重装保留；`本机重建` 不入内置保护、路径守卫同一代码）；**停止按钮 / 失败重试 / 生成中强杀 App** 未做端到端点击测试（代码已实现：准备阶段取消立即停、运行中停止会等当前 native 返回并保留已完成结果、返回后台继续、失败保留原图重试；构建/代码路径为静态核验）。
- **API29 未重跑「保存后自动触发」回放**（自动链路在 API35 实测；API29 实测一键手动路径）；**maxDim=160 on-device** 未测（Android 用 128；host 有 160 参考）；**42 关键帧以外/其他场景** 未测；**live 相机采集** 未测。
- **Stage C 语义着色/去人未集成到 v5**：task-33 的 `dense_semantic/android_ready` overlay 只适用于 v4 内置 42,025V 网格（同顶点序），**不能**套到 on-device 24,681V 新几何；本版未替换内置 DEMO 颜色、未给 on-device 结果加语义标签/去人模式，也不声称有语义。可在后续用内置 demo drop-in（需重建 APK 并实测）或对 on-device 重做投影标注重映射。
- **Stage B 动态框 mask / reset 分段未集成**：Android 仍为 **mono_vo 1.1.0**（v4.1 的单目 VO）；iekf-visual task-30 已交付 mono_vo 1.2.0 动态框 mask 接口与 host 验证（person25 RPE1s 0.229→0.169 m 等，但 600 帧短序列有代价、reset 仅诊断），本版**未复制/未传 YOLO 动态框**；reset 跨段融合问题未变，稠密仍只对单次保存地图的 37KF 生成。task-33 的 Stage C 语义着色仅适用于 v4 内置 42,025V 资产，本次未集成、更未套到 on-device 新几何。**这两项属 B/C 阶段，待后续版本。**
- 日志：模型复制进度/阶段 UI 来自真实 progress.txt；**模型复制中途取消/磁盘满/缺资产** 等错误分支未逐个实测（native 错误路径由 cpp-core host 55/55 验证；App 侧有 try/catch + 用户文案）；日志轮转压满未测；`ondevice_result` 中 `export_ms` 有值（20 ms API35）；AppLog 的 ONDEVICE 进度阶段（depth i/n）未逐条写日志（只记 start/done/auto；UI 实时读 progress；如需逐帧日志可后续加）。
- 其它沿用：单目相对尺度/非米制/无 GT/无回环/无 IMU-VIO；MiDaS 许可 MIT；YOLO 模型 AGPL-3.0；无网络；未做模型下载（随 APK，66.8MB）；APK 尺寸 ~131MB（arm64）/ ~165MB（bench）如实说明。

## 5. 文件清单（artifacts/v5.0.0-ondevice-dense）
- `xunjing-mono-slam-5.0.0-release.apk`、`benchmark/xunjing-mono-slam-5.0.0-x86_64-bench.apk`
- `device-run/`：23 张 v5 截图（API35：`v50-01`…`v50-20`；API29：`v50-21`…`v50-24`）、`v50-logs-export.zip`（7,817 B）、`logs_api35_pulled/`、`logs_api29_pulled/`、`v50-ui-*.xml`、meminfo、logcat
- `ondevice_out_api35/`、`ondevice_out_api29/`：真实 on-device 输出（dense.xmesh / dense_mesh.ply / dense_points.ply / dense_meta.json / depth_alignment.json / ondevice_result.json / ondevice_run.json）
- `host_reference/`：cpp-core task-29 README/REPORT/benchmark.json + host 128 结果/meta（**host 数字，仅对照**）
- `README_V5_ONDEVICE_DENSE.md`、`BUILD_INFO.json`、`verification.json`、`SHA256SUMS.txt`、`EVIDENCE_INDEX.md`、`scripts/`
- 旧 artifacts 原样保留：`artifacts/v4.1.0-ux-logs/`、`v4.0.0-dense-recon/`、`v3.1.0-hybrid-detector/` 等（317 条 SHA 校验通过）。

## 6. 复现（本次实际命令要点）
- 构建：`gradle ... -PbenchX86 :app:assembleRelease`（bench，含 66.8MB 模型 + lib）→ 165,100,116 B；`clean :app:assembleRelease`（arm64）→ 1m31s，130,891,798 B。
- 启动：API35 `emulator-keepalive.ps1 -Avd xj_api35_x -MemoryMb 2048`；API29 `emulator-start-v50.ps1 -WaitSec 150 -Avd xj_api29_x`（config 1536M，2 核）。
- 数据：API35 通过 `adb push` 把 v4.0 真实 `map_20261228_115803`（37 KF）目录放到 external `mono_maps/`（注意 adb push 后目录名曾截断为 `map_20261228_`，用 `mv` 修正）；API29 自带该 map。另 API35 跑了一次 `More→离线回放演示`（自动采 37 KF 并自动保存）验证全自动链路。
- 验证：`python xunjing/android/scripts/finalize-v5.0-release.py` → `verification.json` / `BUILD_INFO.json` / `SHA256SUMS.txt`。

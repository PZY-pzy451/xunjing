# Round11 推进报告：v16 手机端真正 on-device ESDF + A* 安全规划（替换纯显示DEMO；复现host、相机起点拒绝）

**日期：** 2026-12-29  
**目标：** 把C的“近场安全ESDF导航”从**预计算资产显示**升级为**手机上实时重算EDT/ESDF+A***；同时回滚未发布v15角度归一化源码。  
**结论：** v16.0.0/code25基于v14基线（v15源码已回滚；v15未发布研究归档不动）新增纯Java `OnDeviceEsdfPlanner`：只读内置DEMO occupancy+states（规划前移除asset current_path），精确Felzenszwalb EDT→clearance、strict r=0.30m、A*8邻接不切角；**API35 AVD实测S0→goal：64 cells/6.2547m/min clearance0.3388m/unknown0/expanded324/本机9.54ms（重规划3.19ms），与host参考逐格一致（路径sha16 8e25429adb8e834a）**；**相机起点[32,2]→S0：clearance0.1129m<0.30→start_not_passable、无路径、expanded0（1.69ms）**，最近strict-passable[18,13]1.4218m；**v3 unsafe对比32cells/2.9386m/min0.0799m/unknown1/237/1.75ms**，红字UNSAFE仅对比。verification **37/37 PASS**；无FATAL/OOM。**仍仅内置离线EuRoC近场DEMO网格（非实时相机/非真机导航/不驱动设备）；Mi8SE/arm64运行未测；v8仍推荐稳定；v14标定实验冻结；t不估。** 注意与目标差距：相机起点仍严格不安全→不能从相机位置规划；仅安全子区S0起步；不是实时建图/导航。

## 1. v16.0.0/code25 交付

- `xunjing/android/artifacts/v16.0.0-ondevice-esdf-planner/`（84 files；[README_V16_ONDEVICE_ESDF_PLANNER.md](<D:/视觉仓储/xunjing/android/README_V16_ONDEVICE_ESDF_PLANNER.md>)；verification **37/37 PASS**；旧v7–v14 artifacts全冻结；v15未发布研究17 files不动）。
- 本目录 `视觉仓储_手机采集APK\v16.0.0-ondevice-esdf-planner\`：  
  **APK** `xunjing-mono-slam-v16.0.0.apk` **151,436,136B**；SHA256 `5cc3b7841834d6895064f87f1891dbd5a837c2fc50e601a74b87ffbf5849f3e8`（v14 151,419,760→+16,376B；16.0.0/code25）  
  **ZIP** 136,420,233B；SHA256 `0da574139dee5b431f33de6c08111dd99f6c00c4646c814ed6aef2b329360e80`
  bench 185,693,630B sha `56deb4c4…067b`。
- 指南：`先读_安装与上机验证_v16.0_实验版.txt`；preview 10截图/结果。
- **v15回滚**：`klt_relrot_jni.cpp` angleNorm/nativeSetAngleNorm/angle_norm_*/gyroReady、`KltRelRotNative.java`、`OnDeviceCalibActivity.java` v15按钮/模式/ANORM/angNorm/TUM `_klt_anglenorm`/diag rule/文案全部还原v14 baseline；More/Help/版本回14后升16；v15标记0命中；v15源码快照存 `docs_reference/v15_unpublished_source/`（7 files，仅归档）；v15负面研究归档17 files未动。已知：OnDeviceCalibActivity输出JSON version仍v14基线（标定未改，本轮未重跑v14标定全流程，仅quick launch/main/DenseMap/nearfield）。
- 功能保留：v14标定/诊断、v10采集、v8家庭检测、仓库UNet旧演示、v7持久化、A稠密、近场、v4、动态mask、日志、BA/reloc。

## 2. 真正的on-device ESDF/A*（非显示资产路径）

- 纯Java `OnDeviceEsdfPlanner`：只读 `navigation.grid.occupancy+states`（94×89，8,366格；cell 0.15971×0.5=**0.079855m**）；**规划前 `nav.remove("current_path")`**；资产路径仅存`host_reference`显示对照、不参与规划/绘制。
- **EDT/ESDF**：精确Felzenszwalb EDT→clearance；`passable=(state==1)&&edt_cells>r_cells=3.75681`（严格>；r=.30m）；unknown/occupied/膨胀blocked；不切角（对角需两正交邻居均allowed）；start/goal先检查；A* 8邻接+octile启发+clearance惩罚(1+2q²)+tie-break `(f,g,seq,x,y)`+邻居序；`重新 on-device 规划`可重算；点选目标未启用（文案明确）。
- 全图：free1945/occ3278/unknown3143/passable717/inflated1228/连通块414,211,83,9/max clearance3.5371m；与host `nearfield_esdf.json`/参考重建一致（host独立EDT brute-force误差0；passable掩码完全一致）。

## 3. API35 AVD实测（Android15 x86_64 2048MB 1080×2340；无FATAL/OOM）

| 场景 | on-device实测 | host参考 | 结论 |
|---|---|---|---|
| **S0[35,22]→G0[93,64]**（安全子区） | **64 cells / 6.2547m / min clearance0.3388m / unknown0 / expanded324 / 本机9.54ms**；重开1.54ms、replan**3.19ms**；路径sha16 `8e25429adb8e834a` | 64cells/6.2547m/.3388/unknown0/expanded324；sha同 | **逐格一致**；计算路径黄色叠加已截图 |
| **相机起点[32,2]→S0** | **start_not_passable**：start state=free，但EDT clearance**0.1129m（1.4142 cells）< r=.30m（3.7568）**；**expanded0、无路径、不画路线、不自动吸附**；1.69ms；最近strict-passable[18,13]**1.4218m**/clearance0.3194m/连通块83 | 同上；S0距相机1.615m | **严格拒绝**；截图确认无路径 |
| **v3 unsafe[32,2]→S0** | **32cells / 2.9386m / min0.0799m / unknown1（3.125%）/ expanded237 / 1.75ms**；红字⚠UNSAFE仅对比 | 32/2.9386/.0799/1/237；sha16 `9f4378d64836a1d5` | **逐格一致**；不作推荐 |

- 内存（末次回主界面）PSS127,615kB / TOTAL RSS227,236kB / swap365kB；VmRSS221,652/VmHWM257,968（时点记录）；FATAL/OOM/Fatal signal=0；10张1080×2340截图（safe top+metrics、refused top+metrics、v3 top+metrics、replan、main×2、DenseMap）+UI XML+logcat+session（30行/5条ESDF事件）。
- 截图：[S0安全路径](<D:/视觉仓储/视觉仓储_手机采集APK/v16.0.0-ondevice-esdf-planner/preview/v160-03-safe-subarea-top.png>)、[S0指标](<D:/视觉仓储/视觉仓储_手机采集APK/v16.0.0-ondevice-esdf-planner/preview/v160-03-safe-subarea-metrics.png>)、[相机起点拒绝](<D:/视觉仓储/视觉仓储_手机采集APK/v16.0.0-ondevice-esdf-planner/preview/v160-04-camera-refused-top.png>)、[v3不安全对比](<D:/视觉仓储/视觉仓储_手机采集APK/v16.0.0-ondevice-esdf-planner/preview/v160-05-v3-unsafe-metrics.png>)。
- host参考：[dense_nav/ondevice_planner/](<D:/视觉仓储/xunjing/slam-research/dense_nav/ondevice_planner/README.md>)（reference_planner.py、reconstruction.json、ONDEVICE_PLANNER_SPEC.md、expected_vectors.json；独立从occupancy重建、43项对拍全true；非复制路径）。host Python计时EDT~6–12ms/规划~9–21ms仅供参照；设备实测9.54ms首/3.19ms重规划。

## 4. 意义与诚实边界

- **进展**：C的近场安全ESDF从“只显示预计算current_path”变成**手机端真正实时重算EDT/ESDF + clearance-aware A***；安全S0→goal路径与host逐格一致；相机起点严格拒绝；v3 unsafe对比保留；为后续on-device ray-carving/实时导航提供可运行核心。
- **未达/限制**：仅**内置离线EuRoC近场DEMO网格**（94×89，cell .079855m）；**非实时相机、非实时建图、不驱动设备、不保证导航安全**；重力/米制来自离线GT锚定（1unit=0.15971m）；相机悬在托盘/格栅上方、起点clearance0.113<0.30→**仍不能从当前相机位置规划，只能从安全子区S0起步**；无路径平滑（原始A*格点；host平滑5.9923m仅参考）；固定起点/goal（点选目标未启用）；v3路径仍为旧黄色叠加+红字UNSAFE；仅API35 AVD；**物理Mi8SE/真机/arm64运行/其他API/真机性能未测**；v14标定全流程未在本版重跑（代码回滚到v14+quick回归）。
- **对目标**：C从纯DEMO向产品级核心前进了一步（真on-device规划+拒绝语义+host一致），但**仍非产品级近场安全导航**（真实相机输入/实时传感器/相机起点安全均未达）。v8稳定推荐；v14标定实验最新；v16为可选实验版；不称SLAM级/产品级。

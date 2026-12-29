# Isaac Sim 方案预研 → 可直接落地 Android 板端的工程蓝图 V1.0

**日期：** 2026-12-27　**目标：** 用 Isaac Sim 完成双目＋IMU紧耦合SLAM的仿真预研，产出可移植到Android板端/手机的工程化SDK与本地验证APK。  
**现实口径：** 当前只有路线/方案、标定工具和安装环境；“可直接落地”是下面各阶段工程门的**目标交付状态**，不是现在已经具备的成果。三天攻关只做到M0算法原型；要成为Android板端可集成工程，必须走完M1→M2，不能把原型重命名成产品SDK。

## 0. 已确认的本机条件与待补条件

- Windows：RTX 5070 Ti 16GB、Isaac Sim 6.2.0 已安装，`python.bat`导入`isaacsim`成功；尚未渲染/采集场景。
- WSL Ubuntu20.04：g++9.4、cmake3.16、Eigen3.3.7、OpenCV4.2、Ceres1.14、ROS Noetic可用。
- Android：暂未见完整NDK/Android Studio/Gradle与真机测试环境；需补。
- 标定：单相机内参/畸变工具v0.1已实现并通过合成棋盘格自测；标定板已生成（首选实体A3哑光ChArUco）。双目外参、相机-IMU外参与时延标定尚未完成。

---

## 1. 最终工程形态（“可直接落地Android板端”的定义）

交付不是只有论文/脚本，而是可被Android工程直接依赖的软件包：

```text
Android App / Board Service（Kotlin/Java/C++薄壳）
  权限/启动/停止/故障状态/数据回放/实时统计/轨迹地图显示
                 │ JNI（批量数组/直接ByteBuffer；稳定C ABI）
libxunjing_slam.so（C++17, arm64-v8a release，stripped）
  ├─ xunjing::slam::Engine 公共API（configure/start/feed/stop/getStats）
  ├─ IMU预积分与IESKF状态估计
  ├─ 双目深度/特征前端（平台无关，Android硬件适配在IO层）
  ├─ ikd-Tree增量地图/查询
  └─ 位姿/轨迹导出、健康状态、错误码
xunjing-slam.aar 或 Android prebuilt库包 + 头文件 + CMake import脚本
  附带：标定文件schema、XJ-Sim/EuRoC回放数据格式、离线回归测试命令
```

**关键约束：** 不依赖PC、云端、Isaac、ROS、GPU CUDA或GPL代码；核心跑在手机/板端CPU（arm64-v8a）。开发期Windows/WSL仅用于仿真、交叉编译和离线对照。

---

## 2. Isaac Sim预研数据工厂（M0+M1数据源）

### 2.1 工程结构
```text
xunjing/slam-research/
  isaac_sim/
    generate_dataset.py       # headless入口；场景/rig/传感器/轨迹/录制
    warehouse_scene.py         # 程序化货架/纸箱/材质/灯光/曲线轨迹
    sensors.py                 # RTX双目相机 + physics IMU配置
    export_xjsim.py            # 数据写盘/manifest/calib/gt
    configs/warehouse_loop_01.json ...
  stereo-inertial-iekf/       # C++核心（同一源码Linux/Android）
  replay_tools/               # 数据集检查、绘制、指标
```
### 2.2 首版数据集内容（先少而精）
- 场景：仓库直道/90°弯/环路简单货架纸箱；材质与灯光先程序化，后续域随机化。
- Rig：刚体挂双目相机左右各一、IMU在中间；先确定性运动轨迹，后接物理底盘。
- 相机：Isaac Sim 6 `isaacsim.sensors.experimental.rtx` RTX相机；640×480 RGB×2、10–20Hz，左右同一sim时间步，基线及内参已知，全局快门优先。
- IMU：`isaacsim.sensors.experimental.physics`，200Hz目标；记录角速度/比力及重力约定；噪声密度/偏置随机游走可配置。
- GT：rig世界位姿、线/角速度；后续加深度/分割/3D框，但Day1–3只做位姿/IMU/图像。
- 输出：`manifest.json/calib.json/imu.csv/gt.csv/cam0/*.png/cam1/*.png/sim_meta.csv`；固定seed；GT只在评测端读取。
- 域随机化：P2后加灯光/纹理/过曝/运动模糊/丢帧；仿真深度/分割只作离线诊断或后续语义真值，不泄漏给估计器。

### 2.3 预研矩阵
P0 smoke（静止/1m慢动，确认视差/IMU/GT对齐）→P1主序列（直道+转弯，20–30s起）→P2扰动（光照纹理/噪声偏置/丢帧）→P3多场景多seed泛化→后续检测/导航标签。每天保存数据哈希/配置/失败运行，禁止调seed挑结果。

---

## 3. C++核心接口与数据层（后续可直接被Android依赖）

### 3.1 模块目录（与平台解耦）
```text
stereo-inertial-iekf/
  include/xunjing/slam/
    types.hpp       # Pose, ImuSample, StereoFrameView, Calibration, Stats, Error
    engine.hpp      # 稳定SDK入口
  src/
    math/so3.*  imu/propagator.*  vision/stereo_depth.*
    fusion/iekf.* registration/point_to_plane.* map/ikd_tree.*
    common/logging.* common/clock.*
  tests/            # 单元/性质/故障注入；host gtest或自带断言
  tools/replay_xjsim.cpp replay_euroc.cpp evaluate_traj.cpp
  CMakeLists.txt    # host & NDK共用，无Windows/ROS/Isaac运行依赖
```
### 3.2 稳定接口（草案，集成前冻结ABI/版本）
```cpp
struct StereoFrameView { uint64_t timestamp_ns; const uint8_t* left; const uint8_t* right; uint32_t width,height,stride; };
struct ImuSample { uint64_t timestamp_ns; float gx,gy,gz,ax,ay,az; };
struct Pose { uint64_t timestamp_ns; double p[3]; double q[4]; /* xyzw */ bool valid; };
class Engine {
 public:
  explicit Engine(const Calibration& calib, const Config& cfg);
  bool start(); bool isInitialized() const;
  // IMU/相机可乱序抵达；内部按时间戳/条件变量排队，不要求JNI逐样本同步。
  void pushImu(const ImuSample& s);
  void pushStereo(const StereoFrameView& f); // 同步拷贝后立即返回；工作线程处理
  bool latestPose(Pose* out) const;
  Stats stats() const; std::vector<TrajPoint> trajectorySnapshot() const;
  void stop();
};
```
- **JNI边界**：每帧只调用一次，批量IMU可一次数组；避免逐像素/逐点JNI、避免JVM GC压力；日志/异常不跨ABI。
- **线程**：Android采集/解码线程→有界环形缓冲→唯一SLAM worker。溢出策略：丢最旧帧/计数告警；绝不阻塞UI或无限吃内存。
- **确定性**：离线模式固定单线程、固定seed；可输出逐帧残差/更新数/耗时CSV；JNI与host使用同一版本内核（比对结果容差需实测定义）。
- **配置/标定**：统一JSON schema：intrinsicsK/D、distortion_model、stereo外参/基线、T_BS、IMU noise density/random walk、初始化参数；仿真/EuRoC/手机各用自己的标定，禁止混用。
- **失败安全**：初始化失败返回明确状态；NIS/残差门控；无观测时仅短时预测并告警；协方差非正定/NaN终止当前任务不崩App；日志可导出脱敏。

---

## 4. Android板端集成工程

### 4.1 模块与构建
```text
xunjing/android/
  slam-sdk/                # Java/Kotlin薄封装+JNI；暴露init/start/pause/resume/stop/stats/trajectory
  native/                  # CMake打包libxunjing_slam.so，arm64-v8a release；可选x86_64仅模拟器
  app/                     # 最小验证App：设备/数据选择、授权、回放/实时、统计、轨迹简图
  datasets/                # 不打包大EuRoC；测试用短XJ-Sim片段可放assets或外部导入
```
- **工具链**：Android SDK+NDK（r25/26 LTS与CMake/Gradle；以实际可用为准）；C++17；arm64-v8a为主，targetSdk/最低API按板卡/测试机；Eigen header-only优先，OpenCV/SGBM尽量裁剪或避免整体打包膨胀。
- **Kotlin接口（示意）**：`SlamEngine.create(config): SlamEngine`，`startReplay(datasetUri)`/`pushSensor`，`Stats`（FPS、p95、地图点数、RSS、状态）；协程/Executor调度，异常转错误码。
- **输入源分级**：
  - M1离线回放：手机本地读取XJ-Sim/EuRoC片段（可资产或导入），无需相机/IMU权限即可验证算力/正确性；
  - M2真实传感器：Camera2同帧双摄/外接UVC双目 + SensorManager IMU；时间戳统一单调时钟；权限拒/拔线/中断有恢复；
  - Isaac/ROS仅开发数据源，不进APK运行时。
- **可观测性**：屏幕或日志显示模式/初始化状态/失跟/最后位姿/帧率/p95/RSS/地图点数/温度；App可导出TUM轨迹+stats.json。离线回放可在飞行模式运行。
- **隐私/授权**：相机/传感器使用前明示；离线回放无网络；数据只本机；无原始照片上传；卸载清理。
- **构建产物**：`xunjing-slam-android-v0.1.0.aar`（含.so/ABI/proguard/consumer rules）、sample APK、SHA-256、SBOM/许可证、接口文档、集成示例。

---

## 5. 工程验收门与量化预算（先作为目标，实测后定基线）

| 门/阶段 | 必须通过的工程验收（不通过不宣称下一级） |
|---|---|
| G0算法原型（3天） | 原生C++ host构建；数学/ikd-tree/合成闭环/故障测试全绿；EuRoC实测如实；无GT泄漏。产物≠可交付SDK |
| G1仿真预研 | Isaac P1+多扰动序列可重复生成；XJ-Sim数据检查/哈希/manifest通过；baseline VINS/ORB与自研在同一序列指标表；仿真图/GT/IMU可视核验。 |
| G2可移植SDK | host与Android NDK arm64-release同源编译通过；公共C ABI/JNI稳定；核心无平台依赖；每项测试有host结果；APK本地离线回放成功且桌面/手机结果在实测容差内（建议ATE差≤0.01m、末位姿差≤0.02m或按数值误差校准，最终以实测定义）。 |
| G3手机/板端离线性能 | 真实arm64设备飞行模式无PC/云回放完整序列；记录平均/p95帧耗时、峰值RSS、温度/降频、耗电；目标基线：640×480@10Hz输入处理p95≤100ms/RSS≤600MB（工程目标，先测后调；达不到降分辨率/帧率或优化，不伪造实时）；无崩溃/ANR/泄漏。 |
| G4真实传感器实时（最终） | 同步双目+IMU上板/机；连续≥5–10min本地实时，初始化/失跟/耗时/精度/功耗温升可复核；重启/权限拒/断连/恢复；有真实场景精度与失败边界。M1不能替代G4。 |
| G5工程化交付 | 可重复release构建、版本/SHA/变更日志、API文档、样例/集成指南、SBOM/许可证、配置/标定管理、黑匣子日志、失败码、回归集与基准报告、无未关闭P0；目标板实机验收签字。 |

**建议资源预算（不是保证值）：** M1离线目标内存峰值≤600MB、地图活跃点≤30–50万可配置、无界增长禁止；G4实时目标输入≥10Hz、处理p95≤100ms、温升/降频记录，若达不到则降输入分辨率/点云密度/帧率并报告，不称“实时”。手机拍照模式/算力差异大，必须真机测量。

---

## 6. 从当前到可落地工程的工作包顺序（在三天M0之后）

1. **WP1 Isaac数据工厂（预研起点）**：P0 smoke→P1仓库短序列→检查左右视差/IMU单位/GT同步。产出XJ-Sim第一版+图/报告；若卡住，记录问题不阻塞host几何测试。
2. **WP2 baseline与统一评测**：EuRoC上ORB-SLAM3/VINS-Fusion按同一协议跑出首轮实测；Isaac序列做对照；明确室内建图的稀疏地图边界，不在此时堆检测/导航。
3. **WP3 C++ SDK化**：把三天原型重构为include/src/engine，完整错误码/配置/生命周期/线程；host+NDK CI；覆盖率/回归基准。
4. **WP4 Android M1**：先离线回放XJ-Sim/EuRoC；验证沙盒/文件导入/权限/性能统计；数据不经过PC。M1通过后才拿“手机本地可运行”证据。
5. **WP5真实传感器M2**：选可用测试机/板卡和外接同步双目；标定内外参/时延；实时在环；迭代鲁棒性。无硬件不虚报。
6. **WP6工程化与生产化**：功耗热管理、长期稳定性、异常恢复、日志隐私、安全/许可、发布与交接；此阶段才评估“可直接落地商用”的剩余差距。

**关键风险：** Isaac到真实存在sim-to-real gap；SGBM dense在弱纹理/反光仓库可能稀疏；手机SoC算力/热限制；cam-IMU同步；NDK/OpenCV移植成本；许可证/商业授权；无硬件前无法完成M2。每一项都设Triggers并降级/报告，不能用演示视频代替工程指标。

---

## 7. 当前状态与下一步

**已完成：** 路线论证/三天方案/手机端目标/Isaac环境预检/Android板端本蓝图/标定工具与合成自测。  
**未完成：** SLAM C++核心尚未写、Isaac场景尚未生成、ORB/VINS尚未实际跑、Android SDK/NDK/原生SDK尚未构建、真机/板端尚未验证。  
**下一步执行顺序：** ①先写C++核心G0（按三天方案）；②并行编写Isaac P0/P1生成器产出XJ-Sim短序列；③搭建Android NDK工具链并做M1离线回放壳；④硬件与标定到位后进入M2实时。**只有G0→G5全部用实测证据通过，才叫“可直接落地Android板端的工程”。**

# Isaac Sim 仿真 → 紧耦合算法 → Android 手机端｜修订方案 V1.2

**日期：** 2026-12-27　**发起人路线：** “Isaac平台跑仿真，然后落地到手机平台下”  
**正确产品名：** NVIDIA **Isaac Sim**（不是Issac）；Isaac Lab用于RL训练，本项目SLAM仿真主要用Isaac Sim，不必引入RL训练框架。

## 1. 本机环境实测（2026-12-27）

- GPU：**NVIDIA GeForce RTX 5070 Ti 16GB**，驱动610.88；满足RTX相机/光线追踪渲染的前提（仍需实际跑通验证）。
- 安装：**`D:\isaacsim\6.2.0\VERSION = 6.2.0-rc.14+release.52805...`**，存在 `isaac-sim.bat`、`python.bat`、`isaac-sim.compatibility_check.bat`、`warmup.bat`、`setup_ros_env.bat`等。
- `D:\isaacsim\6.2.0\python.bat -c "import isaacsim"` 成功；这是Python包导入验证，**尚未创建仿真场景、尚未渲染/采集任何一帧，不能宣称仿真已跑通**。
- 本机已有ROS Noetic WSL(Ubuntu20.04)＋g++/cmake/Eigen/OpenCV/Ceres，可做算法原型；Isaac Sim在Windows主机用自身Kit Python。二者通过**离线数据集文件**解耦；非必要不硬绑ROS桥。
- Android侧目前仅见SDK build-tools/platform-tools；NDK/Android Studio/Gradle完整构建链待配置，真机测试机型待定；最终手机端仍需实机验收。

## 2. 路线总图：仿真不是终点，是可重复的数据与真值工厂

```text
Isaac Sim 6.2（RTX5070Ti，离线headless）
 仓库走廊/货架/纸箱/纹理/灯光 + 运动平台（相机rig+IMU）
   ├─ Stereo RGB 左/右（同sim时间步、固定基线、已知内外参）
   ├─ IMU 角速度/比力（200Hz目标，可注入bias/noise/dropout/time offset）
   ├─ 精确GT：6DoF位姿、速度、重力方向、物体语义/检测框/深度/分割（后续）
   └─ 录制为统一 XJ-Sim 数据集：frames/ + imu.csv + gt.csv + calib.json + manifest
            │
            ▼
C++17 移植内核（同一源码两目标：WSL x86调试 / Android NDK arm64发布）
 SO3/IMU传播 → SGBM深度点云（或sim depth对照）→ 点到面IESKF → ikd-Tree → 轨迹/地图/ATE
            │
            ▼
Android 手机本地 APK（最终验证）
 M1：离线回放XJ-Sim/EuRoC→手机屏幕轨迹/地图/指标，飞行模式无PC/云
 M2：真实双目+IMU实时上手机；Isaac仿真的真实感/噪声校准后用于回归测试，不能替代实机
```

**分工：** Isaac负责可重复、带稠密真值和可控扰动的大规模验证；EuRoC用于公开真实图像基线；最终手机端用M1证明本地算力/结果一致，用M2证明真实传感器在环。三者各司其职，不能互相冒充。

## 3. Isaac仿真场景与数据合同

### 3.1 场景与传感器
- **场景：** 仓库主通道（直道/十字/拐弯/环路）、货架与纸箱、不同材质/标签纹理；第一版程序化材质即可，先保几何/运动/时间正确，再提升真实感。可选后期用Isaac Sim资产或程序化货架；不要一开始追求照片级仓库导致拖期。
- **运动平台：** 固定相机rig+IMU的刚体；首版用确定性轨迹（静止初始化→慢速直行→转弯→加减速→上下俯仰/侧倾小激励→回到起点），记录rig真值位姿。后续可接差速/全向底盘物理控制与动态人/叉车。
- **双目相机：** 2个USD/RTX相机刚性固定，同一时间步渲染，已知相同内参、固定基线（如0.12–0.20m）；目标分辨率初值640×480、RGB8、10–20Hz，先全局快门。按Isaac Sim6/Kit110本地指南新接口：RTX相机用 `isaacsim.sensors.experimental.rtx`（legacy `Camera`为stub）；相机内外参、曝光/运动模糊/噪声设置全部版本化到 `calib.json`/manifest。
- **IMU：** 物理传感器用 `isaacsim.sensors.experimental.physics`（legacy `isaacsim.sensors.physics.*`迁移）；挂rig本体，200Hz目标；记录时间戳、角速度、线加速度（明确是否含重力）；噪声/零偏/带宽按出厂规格或真实手机规格注入。不要直接把无噪声真值当真实传感器。
- **量化真值：** rig位姿6DoF、线/角速度、重力；可选深度/实例分割/3D框用于后续目标检测与语义地图（Day1–3只录GT位姿/IMU/图像，分割/框列为后续扩展，不虚报已做）。

### 3.2 统一数据目录（与求解器解耦）

```text
XJ-Sim/warehouse_loop_01/
  manifest.json    # 版本、seed、场景/轨迹、相机/IMU规格、帧数/时长、噪声/丢帧/偏置设置
  calib.json       # K_left/K_right, D, T_BS, baseline, timeshift, imu noise density/random walk
  imu.csv          # timestamp_ns,gx,gy,gz,ax,ay,az  (rad/s, m/s^2, 已注明重力约定)
  gt.csv           # timestamp_ns,tx,ty,tz,qx,qy,qz,qw,vx,vy,vz  (世界系约定明确)
  cam0/<timestamp>.png  cam1/<timestamp>.png (或无损PNG序列+index.csv)
  sim_meta.csv     # 每帧sim时间、真实渲染耗时、曝光/灯光/扰动标记
```
- 坐标约定：world ENU或NED在manifest固定；相机/IMU body→world、T_BS、旋转顺序、单位、时钟原点全部写清并单测。
- 时间：sim内部统一；导出时间戳保持单调；训练/评测若注入时间偏移，原GT时间与偏移一起记录，绝不偷改真值。
- 每数据集固定seed/哈希；训练用/评测用场景分开；防泄漏：GT仅评测模块读取，求解器入口只读图像/IMU/标定。

### 3.3 Isaac仿真实验矩阵（逐步扩展）
1. **P0 smoke：** 小房间/短通道，静止或缓慢1m运动，确认RGB左右图有内容且视差方向正确、IMU有合理读数、GT同步、导出可读。
2. **P1主序列：** 仓库走廊/拐弯平滑6DoF，60–120s，20Hz双目/200Hz IMU；含基线与算法调参。
3. **P2扰动：** 低纹理/低光照/过曝/运动模糊/不同速度；IMU bias/noise/时间偏移；相机丢帧/IMU掉包；遮挡与动态物体后做。
4. **P3泛化：** 多场景/多轨迹多seed，固定测试集；用Isaac ground truth分析漂移与失跟边界。
5. **后续（非三天）：** 物体检测标签/分割、动态人叉车、规划导航闭环；均以P1几何/时间正确为前提。

## 4. 三天计划相应调整（仍以算法核心为先）

**原《01_三天攻关实施方案》整体保留；用Isaac数据替换/补充自制合成数据，但不能让Isaac环境搭建吞掉全部算法时间。**

| 天 | 原任务不变 | Isaac新增/替换 | 出口门 |
|---|---|---|---|
| Day1 12/28 | SO3/IMU传播/ikd-Tree单元测试 | 并行P0 smoke：headless启动脚本、最小场景+双相机+IMU短录；成功则产出≤10s可用短序列；若API/启动问题在4h内不能定位→记录阻塞，自研合成数据保底，不阻塞G1 | G1数学/地图测试；Isaac smoke状态=通过/阻塞（不假报） |
| Day2 12/29 | SGBM深度/点面残差/IESKF/合成闭环 | 优先用Isaac P1短序列（直道+转弯30–60s）真实双目帧+IMU做首次仿真验证；用sim depth/GT仅作离线对照诊断，不把GT/深度泄漏进估计 | G2：数学+合成闭环必须；Isaac序列跑通列为条件通过项（失败记录根因） |
| Day3 12/30 | EuRoC真实序列/指标/报告 | 保留EuRoC（真实公开数据）验证；Isaac多序列回归作为补充；如时间冲突优先保证诚实可复现原型与报告，不临时加长仿真矩阵 | G3：工程可复现+至少一条真实EuRoC实测；Isaac结果另表报告 |

**三天不做：** 目标检测/语义/导航/手机实时/完整Isaac数字孪生仓库。若Isaac启动/渲染慢，立即用程序化合成数据保证数学与滤波验证；仿真环境问题不是降低算法验收的借口。

## 5. 仿真到手机端映射：不是“仿真好了自动变APP”

1. **算法内核可移植：** C++17/Eigen核心不依赖Windows/ROS/Isaac；平台层（图像解码、IMU读取、文件/资产、日志、JNI）隔离。Isaac只生成数据，不能成为手机运行时依赖；手机不装Isaac/不带GPU RTX。
2. **模型/参数不跨平台复制错误：** 相机内参、基线、分辨率、相机-IMU外参、时延、坐标约定以配置交付；仿真与手机真实传感器不同，外参/噪声需重新标定，不用仿真参数硬套真机。
3. **Isaac数据用于：** 算法单元/回归、参数鲁棒性、消融、真值误差分析、可重复CI夹具；**不能替代**EuRoC真实基线和手机真实传感器验证。
4. **手机端最终门（再次明确）：**
   - M1：APK安装arm64真机，飞行模式，手机本地CPU运行算法内核回放XJ-Sim或EuRoC片段，输出轨迹/指标与桌面一致；记录耗时/RAM/温度/无崩溃ANR。
   - M2：真实同步双目+IMU实时接手机（原生同帧双摄或外接硬件同步模组），连续≥5–10min；
     以仿真GT调优只是开发手段，最终要有真实采集精度/实时/资源数据。
   - 旧Mi8 SE不具备可信硬件双目+高算力，不用于M2；先用现代arm64测试机做M1。

## 6. Isaac→Android 工程构建链与风险

- **Linux侧：** C++核心用WSL g++调试；Android NDK cross-compile arm64-v8a（Eigen header-only友好；OpenCV/图像处理需Android库或裁剪）。本机当前未见完整Android Studio/NDK/Gradle，Day4前准备；可以把CMake core构建为静态库，JNI只做批量数组边界。
- **Isaac侧：** Windows `D:\isaacsim\6.2.0\python.bat` + headless脚本；脚本/场景/输出全部放 `xunjing/slam-research/isaac_sim/`；版本6.2.0-rc.14需锁定，避免升级破坏API。先检查许可证/资产授权，不联网上传客户数据。
- **风险：** Isaac冷启动/着色器编译慢→预留warmup、降低分辨率/帧数；RTX渲染器/传感器实验API变化→按6.2本地skills；sim-to-real gap（无纹理/光照/噪声/运动模糊）→域随机化+真机再校准；手机算力不足→M1离线先测，M2降帧/减点云/裁剪SGBM，仍不达标则边缘协同，但不冒称手机本地。三天仅算法原型，不把手机/仿真未验证项写成已通过。
- **下一步立即做：** ①按Day1写数学/ikd-Tree测试与P0 Isaac smoke脚本；②确认Android NDK/测试机准备；③Day2用Isaac短序列+合成做闭环；④Day3 EuRoC+报告；⑤之后走M1→M2，最终手机本地实机验收。

**验收口径：** Isaac仿真通过=M0仿真数据验证；EuRoC通过=真实图像泛化证据；手机M1通过=本地离线可运行；手机M2通过=最终端到端实时在环。四者分别记录，不互相替代。

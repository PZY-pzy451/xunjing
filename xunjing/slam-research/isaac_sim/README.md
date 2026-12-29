# Isaac Sim 6.2 P0 场景与数据采集（XJ-Sim `warehouse_smoke_01`）

本目录是共享任务 `task-2`（Isaac Sim P0 场景与数据采集）的实际运行产物。
**结论：已在本机 `D:\isaacsim\6.2.0` + RTX 5070 Ti 上真实跑通 headless Isaac Sim 6.2.0（RayTracedLighting），
并采集到左右视差为正、物理 IMU 与 GT 时间对齐的 XJ-Sim P0 smoke 数据集。**
所有 PNG、CSV、JSON 均由 Isaac Sim 进程真实生成；没有伪造图像或数据。验证报告 17/17 项 PASS。

## 1. 交付物

```
xunjing/slam-research/isaac_sim/
├─ README.md                         # 本文件（运行命令、结果、格式、限制、踩坑记录）
├─ scripts/
│  ├─ probe_render_imu.py           # 最小探针：headless RTX + RtxCamera + 物理 IMU + 手动步进同步（已跑通）
│  ├─ generate_warehouse_smoke.py   # 正式 P0 生成器（场景/rig/双相机/IMU/GT/CSV/JSON/哈希）
│  ├─ validate_dataset.py           # 独立验证器（图像/视差/IMU/GT/同步/标定/哈希 + evidence 图）
│  └─ run_isaac.ps1                 # 启动 wrapper：cmd 重定向 + sentinel 轮询，避免 telemetry 子进程卡住管道
├─ logs/
│  ├─ probe_01_rt2.log              # 失败：RtxCamera 已生成 quatd，AddOrientOp float 精度冲突
│  ├─ probe_02_rt2.log              # 失败：扩展启动阶段瞬时 LLVM ERROR: out of memory（重试成功）
│  ├─ probe_03_rt2.log              # 失败：漏 import Usd（NameError）
│  ├─ probe_04_rt2.log              # 成功：最小探针完整日志
│  ├─ warehouse_smoke_01_run1.log   # 失败：sign rod 路径用了 float sy（USD 非法路径）
│  ├─ warehouse_smoke_01_run2.log   # 失败：rig AddOrientOp() 默认 quatf 与 Gf.Quatd 冲突
│  ├─ warehouse_smoke_01_run3.log   # 跑通但过暗（mean≈13.5）→ 调整灯光后重跑
│  ├─ light_preview.log             # 8 帧灯光预览（mean≈69）
│  ├─ warehouse_smoke_01_final.log  # 最终成功运行完整日志（含 AUDIT）
│  ├─ validate_run1.log / validate_final.log   # 校验器首次（光学系/Unicode 路径 bug）与最终 PASS 日志
├─ out/
│  ├─ probe_04/                     # 最小探针输出：probe_report.json、probe_scene.usda、8 张 640×480 PNG
│  └─ warehouse_smoke_01/           # ★ 正式 XJ-Sim P0 数据集（56.8 MB，219 files）
│     ├─ manifest.json              # 数据集清单、环境、审计指标、限制、复现命令
│     ├─ calib.json                 # K/D、T_BS、基线、IMU 噪声/重力/时间约定
│     ├─ imu.csv                    # 1001 行：timestamp_ns,gx,gy,gz,ax,ay,az（200 Hz，含重力比力）
│     ├─ gt.csv                     # 1001 行：timestamp_ns,tx,ty,tz,qx,qy,qz,qw,vx,vy,vz（200 Hz）
│     ├─ sim_meta.csv               # 100 行：每帧时间戳/ReferenceTime/行索引/渲染耗时/图像统计/哈希/USD相机位置
│     ├─ camera_poses.csv           # 100 行：由 GT+T_BS 推导的左右相机光学系 world pose（评测辅助）
│     ├─ imu_extended.csv           # 1001 行：IMU 四元数 + 绝对 sim time/reading.time（审计用）
│     ├─ cam0/000000.png…000099.png # 左相机（+Y），100 张，640×480 RGB8
│     ├─ cam1/000000.png…000099.png # 右相机（-Y），100 张，640×480 RGB8
│     ├─ scene.usda                 # 生成结束时的 USD 场景（程序化仓库，可回看）
│     ├─ sha256sums.txt             # 208 个核心文件（200 PNG + 8 数据文件）SHA-256 清单
│     ├─ validation_report.json     # 独立验证报告（17/17 PASS，含全部指标；不纳入 sha256sums）
│     └─ evidence/                  # 证据图（不纳入 sha256sums）：contact_sheet.jpg、parallax_matches_frame0050.png、
│                                   #   trajectory_xy.png、speed_yaw.png、imu_signals.png、imu_vs_gt_accel.png、
│                                   #   disparity_per_frame.png、parallax_per_frame.csv
```

> 数据/脚本之外的目录未改动；唯一的写范围是 `xunjing/slam-research/isaac_sim/`。

## 2. 实际运行命令

```powershell
cd D:\视觉仓储\xunjing\slam-research\isaac_sim

# (a) 最小探针（runner 16.1 s；脚本内 13.5 s，其中启动 11.8 s；输出 out/probe_04/）
pwsh -NoProfile -File scripts\run_isaac.ps1 -Script scripts\probe_render_imu.py `
     -Log logs\probe_04_rt2.log -TimeoutSec 300 `
     -ScriptArg '--out','out\probe_04','--renderer','RayTracedLighting'

# (b) 正式 P0 生成（runner 总耗时 60.5 s；SimulationApp 启动 ~11 s；100 对立体帧）
pwsh -NoProfile -File scripts\run_isaac.ps1 -Script scripts\generate_warehouse_smoke.py `
     -Log logs\warehouse_smoke_01_final.log -TimeoutSec 300 `
     -ScriptArg '--out','out\warehouse_smoke_01','--clean','--renderer','RayTracedLighting',`
                '--subframes','8','--aa','0','--film-iso','500','--seed','20261227'

# (c) 独立验证 + 证据图（约 44 s；依赖 Isaac 自带 python 的 cv2 / matplotlib）
D:\isaacsim\6.2.0\python.bat scripts\validate_dataset.py --dataset out\warehouse_smoke_01
```

等价的直接调用（不使用 wrapper 时请自行把 stdout/stderr 写到文件，并注意后面「踩坑」里的 telemetry 管道问题）：

```powershell
D:\isaacsim\6.2.0\python.bat scripts\generate_warehouse_smoke.py --out out\warehouse_smoke_01 --clean `
  --renderer RayTracedLighting --subframes 8 --aa 0 --film-iso 500 --seed 20261227
```

> `python.bat` 会调用 `setup_ros_env.bat`；本任务**没有**给 `python.bat` 传 `--no-ros-env`（launcher 不接受）。
> 环境事实：`D:\isaacsim\6.2.0\VERSION = 6.2.0-rc.14+release.52805.02189a84.gl`，Kit `110.4.0+feature.386251.187cf21b.gl`，
> GPU `NVIDIA GeForce RTX 5070 Ti`（PyTorch 报 CUDA 12.8）。

## 3. 实际结果（来自 `validation_report.json` 与 `manifest.json.audit`）

### 3.1 图像 / 视差（真实 RTX 渲染）

| 项目 | 实测 |
|---|---|
| 相机 | cam0 = 左（body +Y），cam1 = 右（body −Y）；`RtxCamera` + `OmniSensorAPI`（`tickRate=0`）；Replicator `rgb` + `ReferenceTime` annotator |
| 分辨率/编码 | **640×480, RGB8 PNG**，左右各 100 张，无缺帧（`000000.png`…`000099.png`） |
| 文件大小 | 279,887 – 301,869 B（均值 288,273 B），非空非黑 |
| 亮度（0–255） | 全 200 张 mean **68.56–71.55**，std 46.7–49.4，非黑像素（max(RGB)>8）比例 **≥93.0%**，唯一颜色 42,713–47,183 |
| 左右差异 | cam0 vs cam1 平均绝对差 **19.55–21.41**（每对都不同）；第 0 帧 vs 第 99 帧差 **26.07**（运动可见；相邻帧差均值 2.65） |
| 视差（SIFT+RANSAC） | 100/100 帧均 ≥8 内点（实际 **405–558 内点/帧**，合计 48,477）；每帧中位视差 **+8.59…+11.17 px**（总体中位 **+9.88 px**）；正号比例 **100%**；每帧中位 dy 的总体中位 −0.0047 px（范围 −0.061…+0.041）；由 fx·B/d 推得中位深度 5.83 m（与货架中远距离特征一致） |
| 视差方向 | `u_cam0 − u_cam1 > 0`（左相机在 +Y、右相机在 −Y；前方点在左图偏右、右图偏左）— 方向正确 |
| 方法 | `SIFT(nfeatures=2500, contrastThreshold=0.02)` + BFMatcher ratio 0.78 + `findFundamentalMat RANSAC(1.5 px)` + `|dy|≤4 px, 1≤d≤100` |

证据图：`out/warehouse_smoke_01/evidence/contact_sheet.jpg`、`parallax_matches_frame0050.png`、`disparity_per_frame.png`。

### 3.2 轨迹 / GT

| 项目 | 实测 |
|---|---|
| GT 行数 | **1001 行**（`gt.csv`，200 Hz，0…5.000 s，5 ms 严格等间隔） |
| 位姿 | body（=IMU）→world；位置 m；四元数 qx,qy,qz,qw；单位四元数误差 <1e-5；速度 m/s（`RigidPrim.get_velocities()`） |
| 轨迹 | 静止 0–0.5 s → 缓慢加速 → 0.42 m/s 巡航 → 减速 → 静止；**XY 行程 1.260 m**；最大速度 0.420 m/s；终点速度 0 |
| 偏航 | 巡航中正弦偏航率 ±0.14 rad/s（S 形微摆），**yaw 峰值 +3.57°**，结束时 yaw ≈ −3e-6°；roll/pitch = 0；最大 \|y\| = 0.0183 m |
| 约束 | 动态刚体（20 kg），锁 world Z / roll / pitch，X/Y/yaw 自由，重力开启；每个 5 ms 物理步前 `set_velocities` 后 `SimulationManager.step(1)`，GT 为实测物理状态 |
| 相机位姿一致性 | GT+T_BS 推导的相机位置 vs 渲染时 USD 相机世界位置：**最大误差 2.66e-5 m**；基线误差 7e-10 m；前向/上方向误差 ~1e-8 / 5e-8 |

### 3.3 物理 IMU（`isaacsim.sensors.experimental.physics.IMUSensor`）

| 项目 | 实测 |
|---|---|
| 行数/频率 | **1001 行**（`imu.csv`，200 Hz，与 gt.csv 的 timestamp_ns 逐行完全相同） |
| 静止（0–0.5 s） | 比力均值 **`[0, 0, +9.80665]` m/s²**，std≈0；gyro = 0（含重力反力；`read_gravity=True`） |
| 运动响应 | accel：ax ∈ [−0.7000, +0.7000]，ay ∈ [−0.0588, +0.0588]，az ≡ 9.80665；gyro：gz ∈ [−0.1400, +0.1400]，gx=gy=0 |
| 陀螺 vs GT yaw-rate | 相关系数 **0.999937**，RMSE **5.90e-4 rad/s**，峰值 0.1400 vs GT 0.13998 rad/s |
| 加计 vs GT（去重力） | `R_WB·a_meas + g_W` vs GT 速度后向差分：RMS **4.43e-5 m/s²**（x 6.25e-5 / y 4.43e-5 / z 1.62e-7），最大 2.1e-4 m/s²；ax 相关 0.99999998，ay 相关 0.999998 |
| 姿态 | IMU 四元数 vs GT body 四元数（`imu_extended.csv`）：最大夹角 **0.051°**（来自传感器采样/量化） |
| 噪声/偏置 | **未注入**（native PhysX 输出；无白噪/零偏/随机游走；P0 范围） |

证据图：`evidence/imu_signals.png`、`imu_vs_gt_accel.png`、`speed_yaw.png`。

### 3.4 时间同步

| 项目 | 实测 |
|---|---|
| 统一时钟 | 全部 `timestamp_ns` 相对 `t0_sim_s = 0.09 s`；GT/IMU 每 5 ms（0…5.0 s），相机每 50 ms（0…4.95 s） |
| 帧↔行 | 相机 frame k 的 `timestamp_ns` == `gt.csv` / `imu.csv` 第 **10·k** 行（k=0…99，严格相等）；`sim_meta.csv` 记录 `gt_row`/`imu_row` |
| 双目同帧 | Replicator `ReferenceTime` 的 cam0/cam1 值 100/100 帧完全相同 |
| 相机 vs sim clock | `ReferenceTime`（如 285000000/1000000000 s）与 `SimulationManager.get_simulation_time()` 最大差 **1 ns** |
| IMU vs sim clock | 传感器 `reading.time` − sim time 最大 **2.29e-7 s**；网格误差 8.9e-16 s |
| 渲染不推进物理 | 每次 `rep.orchestrator.step(rt_subframes=8, delta_time=0.0, pause_timeline=True, wait_for_render=True)` 前后 sim time 变化 0（探针与生成器都检查） |
| 相机–IMU 时间偏移 | 0（同物理时刻；不注入 timeshift） |

## 4. 标定与坐标约定（**下游务必按此读取**）

- **world**：右手 Z-up；+X = 初始前进方向（沿货架直道），+Y = 左，+Z = 上；原点在 t=0 时 body 的地面投影。
- **body = IMU frame**：FLU（+X 前、+Y 左、+Z 上）；`T_BI = I`。
- **相机光学系 = OpenCV RDF**：+X 右、+Y 下、+Z 前。`calib.json` 中 `T_BS`、`camera_poses.csv`、`K` 全部使用此 OpenCV 光学系。
  - USD camera prim 本地系是 RUB（+X 右、+Y 上、−Z 视向），因此 `q_BS_usd = (0.5, 0.5, −0.5, −0.5)`（wxyz，USD→body），
    而 `q_BS_optical = (0.5, −0.5, 0.5, −0.5)`（OpenCV 光学→body）。`R_BS_optical = R_BS_usd @ diag(1,−1,−1)`。
    `calib.json` 同时给了 `q_wxyz`、`R`、`T_4x4_row_major` 和 `usd_camera_local_q_wxyz`，避免混淆。
  - **重要**：如果按 USD 相机系直接使用旧版 `q=(0.5,0.5,−0.5,−0.5)` 当 OpenCV 光学系，会把前向/上方向算反（本任务验证器第一版即被此拦住并修正）。
- **K**（左右相同）：`fx=fy=480, cx=320, cy=240`，640×480，无畸变（`D=[0,0,0,0,0]`），由 USD `focalLength=18 / hAperture=24 / vAperture=18` 名义计算；
  主点取 (W/2,H/2)，**未做实测内参标定**，RTX 半像素约定未拟合（预期亚像素偏差）。
- **T_BS**：`p_B = R_BS·p_S + t_BS`；cam0（左）`t=(0.22,+0.06,0.50)`，cam1（右）`t=(0.22,−0.06,0.50)`（相对 body 原点）；
  **基线 0.12 m**，方向 body 内 `(0,−0.12,0)`。相机世界 pose：`T_WC = T_WB @ T_BS`。
  `camera_poses.csv` 给出每帧 cam0/cam1 光学系 world pose（`camera_poses.csv` 四元数顺序 qx,qy,qz,qw；`calib.json` 内 wxyz）。
- **gt.csv**：`tx,ty,tz` = body/IMU 原点 world 位置；`qx..qw` 顺序 **x,y,z,w**，body→world；`vx,vy,vz` = world 线速度。
- **imu.csv**：`gx,gy,gz` = body/IMU 系角速度 rad/s；`ax,ay,az` = **含重力比力**（specific force，`read_gravity=True`），world 系下满足
  `a_world = R_WB·a_meas + g_W`，`g_W=(0,0,−9.80665)`；静态水平向上时 `a_meas≈(0,0,+9.80665)`。
- **CSV**：均带表头（header row）；`timestamp_ns` 为整数 ns；`gt.csv`/`imu.csv` 各 1001 数据行；`sim_meta.csv` 100 行。
- **相机帧文件名**：`cam0/000000.png` 序号即 frame_index（非时间戳文件名）；时间戳在 `sim_meta.csv` 及 `timestamp_ns` 列。

## 5. 场景与渲染实现

- 程序化 USD 场景（无外部资产/网络）：6 跨 × 2 侧 × 4 层货架、96 个彩色纸箱 + 58 个高对比标签板、棋盘格地砖、黄色引导线/起停线、
  5 个托盘、3 个吊牌、尽头卷帘门+警示柱、6 个吸顶 SphereLight（42000）+ 12 个低层补光（5200）+ Dome 900 + Sun 1400；ACES filmIso=500。
  `scene.usda` 为生成结束时的场景导出（可直接在 Isaac 中打开）。
- 渲染器 `RayTracedLighting`（RT2），`width=640,height=480,multi_gpu=False,limit_cpu_threads=4,anti_aliasing=0`，`rt_subframes=8`；
  单对立体帧渲染耗时均值 ~0.114 s（最大 0.17 s）；物理 1000 步 + 渲染总耗时约 48 s（总 wall 58 s，含启动/收尾）。
- 相机用 `isaacsim.sensors.experimental.rtx.RtxCamera` 创建并 `set_local_poses` 挂到 `/World/Rig` 下；RGB/ReferenceTime 通过
  `rep.create.render_product(cam_path, (640,480))` + `rep.annotators.get("rgb"/"ReferenceTime")` 采集。
- rig 根 `/World/Rig` 为动态刚体（`UsdPhysics.RigidBodyAPI` + `PhysxSchema.PhysxRigidBodyAPI`：`lockedPosAxis=4`, `lockedRotAxis=3`）。
- 物理步进完全确定性：`app_utils.play(commit=True)` + 预热更新后取 `t0`，主循环每帧先渲染（`delta_time=0, pause_timeline=True`），
  再做 10 次 `SimulationManager.step(steps=1)`（200 Hz × 10 = 50 ms）；每步读物理 IMU 与 `RigidPrim` 位姿/速度。

## 6. 失败 / 踩坑记录（完整日志在 `logs/`）

| 尝试 | 现象 / 根因 | 处理 |
|---|---|---|
| probe_01 | `RtxCamera` 创建后 prim 已有 `xformOp:orient`（quatd）；手工 `ClearXformOpOrder()` 后 `AddOrientOp()`（默认 float）报 **typeName quatd 不匹配** | 改用 wrapper 自带 `cam.set_local_poses(...)`；不再手写 orient op |
| probe_02 | 扩展启动到 `isaacsim.sensors.rtx` 时 **`LLVM ERROR: out of memory`** 瞬时崩溃（当时系统内存/提交压力较大，另有 LoL 等常驻应用） | 重试成功；未改任何 Isaac 安装文件。说明：该错误在脚本运行前出现，与本脚本逻辑无关，但属于本机稳定性风险 |
| probe_03 | 漏 `from pxr import Usd` → `NameError` | 补 import；probe_04 成功（脚本内 13.5 s，runner 16.1 s，180 步，IMU 全 valid） |
| gen run1 | 吊牌立杆路径用了 float `{sy}` → 生成 `...Rod1.0`，USD 报 `Path must be an absolute path` | 改为 `L/R` 字符串 |
| gen run2 | `/World/Rig` 的 `AddOrientOp()` 默认 `quatf`，`.Set(Gf.Quatd(...))` 类型不匹配 | 改 `Gf.Quatf`（或加 PrecisionDouble） |
| gen run3 | 端到端跑通，但**图像过暗**：mean 13.5、非黑 62% —— 封闭吊顶挡住了 Dome/Sun，仅 6×9000 灯不足 | 加 12 个低层补光、顶灯 9000→42000、Dome 320→900、Sun 600→1400、filmIso 350→500；8 帧预览 mean 69 → 最终 mean ~70、非黑 ≥93% |
| validate_run1 | (a) 把 USD 相机系四元数直接当 OpenCV 光学系 → 前向/上方向错 2.0；(b) `cv2.imread` 在中文路径返回 None → SIFT 崩溃 | calib/`camera_poses.csv` 改用**光学系** `q_BS_optical`（含 diag(1,−1,−1) 翻转），并在 `calib.json` 明确 USD/OpenCV 两套；OpenCV 改 `imdecode(np.fromfile(...))` / `imencode(...).tofile(...)`；另屏蔽了绘图变量 `sel` 被 SIFT 循环覆盖的 bug |
| 启动方式 | PowerShell 直接 `& python.bat ... *> log` 时，Kit 退出后 NVIDIA telemetry 子进程仍占用重定向管道，工具调用挂住（第一次探针等了 7 min 被转后台） | 写 `scripts/run_isaac.ps1`：`Start-Process cmd /c "... > log 2>&1"` + 轮询日志 sentinel `XJ_ISAAC_SCRIPT_END exit=`，进程退出即返回；不必等 telemetry。运行时也可能看到残留 `omni.telemetry.transmitter.exe`，可在下次运行前清理 |

## 7. 限制（如实声明，不要当成已完成）

1. **仅 P0 smoke**：单条 5 s 直道缓慢运动（1.26 m）；没有 P1 主序列（转弯/环路/更长）、没有 P2 扰动（低纹理/低照度/过曝/运动模糊/IMU bias-noise-dropout/时间偏移）、没有多 seed 泛化。
2. **相机内参是名义值**，非实测标定；主点/像素中心未拟合；无畸变、无镜头畸变模型；`K` 的 fx=fy=480 由 USD 参数计算。下游做严格重投影/ATE 前建议先做一次内参自标定或用 reprojection 残差检查亚像素偏差。
3. **IMU 无噪声/零偏**：native PhysX 输出（静止 std≈0，比力精确 9.80665；运动响应与 GT 几乎完全一致），不能当“真实手机 IMU”；P2 需按手机规格注入噪声/bias/随机游走/量化/掉包/时延。
4. **运动是平面约束的**：锁 Z、roll、pitch；yaw 仅 ±3.57° 微摆；没有上下/俯仰/侧倾激励；IMU 的 roll/pitch 通道未验证。
5. **视觉真实感有限**：程序化 USD 基本体 + displayColor/UsdPreviewSurface，无 PBR 纹理、无 Isaac 仓库资产、无动态物体/人；`aa=0` 存在轻微 dither 噪声；未启用 motion blur（global snapshot，无卷帘/运动模糊）。
6. **GT 来自物理刚体测量**（非设计曲线）；相机渲染位姿与 GT+T_BS 一致到 2.66e-5 m（已核验）；但相机外参 `T_BS` 是**建模设定值**，未通过独立标定实验估计（如棋盘格/手眼）。
7. **时间戳**：`timestamp_ns` 使用 SimulationManager 网格，IMU `reading.time` 与之差 ≤2.3e-7 s（已给 `imu_extended.csv` 原始 absolute 值供审计）；相机 `ReferenceTime` 与 sim clock 差 ≤1 ns；`t0` 前有约 0.09 s 物理预热（由 `app_utils.play` + 更新自动步进 18 步造成，非数据）。
8. **没有 depth / segmentation / bbox / 语义 GT**（计划中为后续扩展）；`gt.csv` 仅位姿/速度（无角速度列；角速度可由 `imu.csv` gyro 或 `imu_extended.csv` 对照）。
9. **资源/稳定性**：本机 16 GB 显存 + 32 GB 内存，首次探针曾发生扩展启动 LLVM OOM；长时间/多序列批量生成建议串行、监控内存，或使用更小场景/更多显存。未对每条系统/资产做许可审计（仅使用 Isaac 自带 runtime + 自建程序化场景/无外部资产）。

## 8. 建议的下一步（若继续 P1）

- 扩展生成器：`--frames` 可调；做 20–30 s 仓库主序列（直道+转弯/回环），相机 20 Hz、IMU 200 Hz、GT 200 Hz；可在 `--seed` 下随机化货架/纸箱颜色/摆放、灯光强度/曝光；导出 depth/segmentation；加入 IMU 噪声、bias、时间偏移、丢包；运动加入 yaw 大转角与轻微 roll/pitch。
- 用本数据先做：双目极线/视差一致性、IMU 预积分 vs GT 轨迹、VINS/ORB 基线；把 `camera_poses.csv`/`gt.csv` 当评测 GT（求解器输入仅 `cam0,cam1,imu.csv,calib.json`，不要泄露 GT）。
- 与 C++ 核心/Android 回放对接时：读取 `README §4` 的约定（尤其 OpenCV 光学系、q 顺序、gravity-included 比力、frame k ↔ row 10k）；验证器 `scripts/validate_dataset.py` 可作为数据回归入口（退出码 0 = 全 PASS）。

## 9. 关键 API 结论（可复用）

- `SimulationApp({"headless": True, "width": 640, "height": 480, "renderer": "RayTracedLighting", "multi_gpu": False, "limit_cpu_threads": 4})` 在本机可用；启动 ~10–14 s。
- `RtxCamera(path, tick_rate=0.0)` + `set_local_poses(translations=..., orientations=...)` 可用；`cam.camera` 光学参数也可直接写 USD `Camera` 属性后回读（本任务用 USD 回读算 K）。
- 渲染与确定性物理步进可共存：`app_utils.play(commit=True)` → `app.update()` 预热 → 主循环 `rep.orchestrator.step(rt_subframes=8, delta_time=0.0, pause_timeline=True, wait_for_render=True)` → `SimulationManager.step(steps=1)`；`rep` step 不推进 sim clock（实测 drift 0），IMU 保持 valid。
- 物理 IMU 必须挂在 `RigidBodyAPI` 的祖先下（本任务 `/World/Rig/imu`）；`IMUSensor.get_sensor_reading(read_gravity=True)` 读数；手动 `SimulationManager.step` 时 reading.time 与 `get_simulation_time()` 一致到 ~2e-7 s。
- 动态刚体 `set_velocities` 在每个 `step(1)` 前设置即可精确控速；`lockedPosAxis=4`、`lockedRotAxis=3` 得到平面运动；GT 用 `RigidPrim.get_world_poses()`/`get_velocities()` 回读。
- `ReferenceTime` annotator 返回 `{referenceTimeNumerator, referenceTimeDenominator}`，在本机等于 sim time（ns 精度），双目同帧相等。
- Windows 中文路径：`cv2.imread` / `cv2.imwrite` 不可用，用 `np.fromfile`+`imdecode` / `imencode().tofile`。
- 运行 Isaac 的 shell 重定向务必用 `scripts/run_isaac.ps1` 的 sentinel 轮询方式；不要直接等重定向管道 EOF（telemetry 进程可能持有句柄）。

## 10. task-32 B阶段追加：GT depth 渲染 + 单目深度/稠密重建定量评测（2026-12-28）

在*不改动原 P0 数据*的前提下，新增：

- `scripts/render_depth_gt.py`：重新打开 `out/warehouse_smoke_01/scene.usda`，按 P0 `gt.csv` 第 10k 行恢复 `/World/Rig` 位姿（不步进物理），用原相机/内参渲染
  `rgb` + `distance_to_image_plane`（z-depth，米）+ `distance_to_camera`（径向审计）+ `ReferenceTime`；100 帧×2 相机，6 帧预热；输出见下。
- `out/warehouse_smoke_01_depth/`（555 MB）：`depth_gt/cam{0,1}/*.npy`（float32 米，z-depth，无效 +inf）、`depth_png/`（uint16 mm，无效 0）、
  `rgb/`（同一次渲染 RGB，用于严格 RGB↔depth 配对）、`depth_radial_npy/`、`depth_meta.csv`、`depth_gt_manifest.json`、`validation_report.json`、
  `sha256sums_depth.txt`（802 文件）、`evidence/`、`README.md`（格式/校验/限制）。
- `scripts/validate_depth_gt.py`：独立校验 **7/7 PASS**。实测：位姿对应 0.16 mm；重渲染 RGB vs P0 RGB 平均绝对差 1.04/255（PSNR 36.3–42.7 dB，同场景同位姿非逐像素同）；
  有效深度 99.847–99.871%（0.931–11.420 m）；`distance_to_camera/distance_to_image_plane` 理论比误差 3.1e-4；6,118,400 条地面射线 0 穿透、地砖顶残差中位 ≤7.3 mm；
  SIFT 视差 vs `fx·B/z_gt` 中位 +0.056 px、中位绝对 0.312 px；uint16 PNG↔npy 0 LSB。
- 下游 B量化评测（MiDaS/DA、训练-测试划分、TSDF+MC 重建 vs GT 点云、图、metrics）：见 **`../dense_eval_isaac/REPORT.md`** 与 `README.md`。
  核心数字：MiDaS raw Spearman 0.898；ORACLE per-frame inverse-depth affine MAE 0.930 m / RMSE 1.399 m / AbsRel 0.193 / δ1 0.632（z 域 affine 退化：1.591 m / 0.428）；
  interleaved 全局 invd affine test MAE 0.861 m / AbsRel 0.186 / δ1 0.649，chronological test 1.100 m / 0.210 / 0.566；DA V2 20 帧子集 oracle invd 0.444 m / 0.072 / 0.947；
  GT-depth TSDF+MC（ROI x[0,5.2] m，voxel 29.05 mm）：44,631 V / 82,277 T，GT→mesh 5.19 mm，覆盖 @2cm 97.8%、@5cm 99.1%、Chamfer 16.04 mm、F@2cm 0.921；留出 50–99 @2cm 93.3%；
  MiDaS+oracle TSDF 对 GT 仅 @2cm 7.9%、Chamfer 463.6 mm → 不满足米制稠密重建。
- 运行注意：再次遇到 2 次 Isaac 启动层瞬时 `bad allocation` / `LLVM ERROR: out of memory`（非脚本逻辑；重试成功）；重开 scene.usda 后 timeline 未播放，新渲染的 `ReferenceTime` 恒 0，**深度目录时间戳沿用 P0 `sim_meta.csv`**（按帧索引）；`dense_recon` 的 `dense_meta.json` units 字段为 EuRoC 模板，已用各 `recon_*/metric_semantics.json` 覆盖。

## 11. task-38 C1 追加：P0 仓库语义/实例标注数据集（semantic-dev 微调用，2026-12-28 23:33）

新增目录 **`../isaac_semantic/`**（不改 P0 原数据；脚本/日志/数据/报告全部在此；详见其 `README.md`、`REPORT.md`）：

- **`../isaac_semantic/data_rl/`（★ 主版本，100 帧 cam0，640×480，131.8 MB）**：Isaac Sim 6.2 RTX Replicator **`semantic_segmentation` + `instance_segmentation` 真实 annotator** 输出（复用 task-32 pose 恢复：scene.usda + `gt.csv` row 10k；463 Cube prim 通过 OpenUSD `SemanticsLabelsAPI` 授权 7 类 `class`；semantic 9 raw ids、instance 348 raw ids→131 逻辑实例）。`images/cam0` = P0 原 RGB 逐字节拷贝；`masks/semantic/cam0` uint8（0..6, 255=ignore）；`masks/instance/cam0` uint16（1..131）；`labels.json`/`split.json`（train70/val15/test15）/`instance_map.json`/`boxes2d.json`（9,567 框）/`boxes3d.json`（131 AABB）/YOLO det+seg/COCO/`stats.json`/`contact_sheet.jpg`/`raw/`。**校验 9/9 PASS**：标注 99.858%（unlabeled 43,519=GT depth 无效亮带）、semantic↔instance 0 不一致、boxes2d 9567/9567 精确、3D AABB 包含 1,916,077/1,916,077=100%、RGB Sobel 边界 3.85×、images==P0。**RL instance pass 在 76/100 帧（frame 24–99）有 145,278 px=0.473% 缺口**（shelf/other/carton/floor）→ 用几何 fallback 实例填充（这些像素上类一致 100%；填后 mismatch 0），已如实记入 `data_rl/raw/rl_merge_report.json`。
- **`../isaac_semantic/data/`（几何 fallback / 交叉验证版本，100 帧，同格式同 split，9/9 PASS）**：`mask_source=prim_path_bbox_geometry_z_buffer_fallback`（**非 RL annotator**）——P0 `scene.usda` 463 Cube AABB + P0 GT pose + P0 GT depth 反投影 SDF 归属；|surface| 中位 3.1 mm/p90 6.3 mm/>3cm 0.00%。与 RL 独立互证：**semantic 一致 99.92098%、instance 一致 99.91546%**（`isaac_semantic/results/cross_validation_rl_vs_fallback.json`）；23:19 先交付给 semantic-dev 开训（已如实标注 fallback），23:33 RL 全量成功后 `data_rl/` 升为主版本。
- 失败记录：23:04 OptiX/CUDA 201+bad allocation；23:06 `open_stage` access violation；23:21 2 帧 probe 成功；23:23 全量 run 中断；**23:33:43–23:34:17 全 100 帧成功**（`isaac_semantic/logs/render_semantics_rl.log`、`probe_semantics.log`、`rl_probe_semantics.log`）。脚本：`isaac_semantic/scripts/{render_semantics,finalize_rl,build_masks_geometry,build_dataset,validate_semantics}.py`。
- 未做（时间盒）：增强/新轨迹/多场景、cam1 标注、instance 3D 姿态；`data_rl`/`data` 为 100 帧单场景小数据，train/val/test 为同轨迹时序切分，**不得宣称跨场景泛化**；标签为 GT 派生离线训练数据，不是人工/实拍标注。

## 12. task-45 C5 追加：跨视角/跨布局泛化数据集（`../isaac_semantic/data_multi`、`data_multi_ood`，2026-12-29 00:21）

复用 P0 `scene.usda` 与 task-38 RL annotator 流程（`isaac_semantic/scripts/render_multi.py`），新增：

- **`../isaac_semantic/data_multi/`**（同 P0 布局、**全新相机轨迹**，290 帧 cam0 640×480，0.75 GB，**11/11 PASS**）：4 序列 **train 160 = seqA_deep_forward(x0.60→7.0,前视)+seqB_lateral_forward(x1.0→7.2,横向摆动)；val 60 = seqC_closeup_shelf(x2.0→6.8,±25°左右近看货架)；test 70 = seqD_reverse_view(x7.6→1.25,反向看 −X)**；轨迹 x 0.6–7.6 m、|y|≤0.48、z 0.90–1.36、|yaw|≤25.2°、|pitch|≤7.4°、|roll|≤3°（P0 仅 x 0.22–1.5、z 1.05、|yaw|≤3.6°）。每帧 RGB（重渲染）+ semantic/instance mask + **float32 depth npy（+inf 无效）/uint16 mm PNG** + **camera_poses.csv / trajectory.csv**（pose 误差 ≤8.6e-7 m）；boxes2d 13,269、boxes3d 131 AABB（130 有效）、YOLO/COCO、stats/contact sheet/SHA。标注 99.7648%；3D AABB 包含 5,554,953/5,554,953=100%；边界 RGB Sobel 4.81×。
- **`../isaac_semantic/data_multi_ood/`**（**不同布局/外观，仅 test**，40 帧，0.11 GB，**11/11 PASS**）：5 托盘(+箱)移位/换侧、3 吊牌移位、6 货架纸箱搬到地面、6 材质换色、20 灯暖化/调暗、曝光 500；同 463 prim/131 实例/7 类；RGB 更亮暖/粉彩（均值 145 vs multi 69；首版过曝已重渲修正）；boxes2d 2,158；3D AABB 按新布局重算（包含 766,463/766,463=100%）；RGB Sobel 4.34×。
- **mask 来源（必须如实引用）**：新视角下 **RL instance_segmentation 坍缩**（data_multi 16.57% 像素 BACKGROUND、0/290 帧完整；反向帧最高 86.8%；OOD 1.28%）→ 最终 **semantic = RL semantic annotator**（与几何 fallback 一致 99.928%/99.939%；冲突 0.072%/0.061% 置 ignore），**instance = 完整几何 fallback**（prim-path/AABB z-buffer + 渲染 GT depth + pose；|sdf| 中位 2.28/2.02 mm、p90 4.91/4.93 mm、≤1 cm 99.91%/99.87%）；填后 semantic↔instance 0 不一致。`mask_source = rtx_semantic_annotator + prim_path_bbox_geometry_z_buffer_fallback_instance`；RL instance 仅作互证（where present 一致 99.906%/99.925%）。**instance 不是 RL 输出**。`data_rl`/`data` 未改（data_rl SHA 1,014/1,014 一致）。
- test 分布提示：seqD 反向末段看向无特征前墙（frame 260–289 wall 67.8%、shelf 1.3%、仅 2–10 实例）；建议另报 `seqD[220:260]` reverse-core（40 帧，1,774 框，类分布更均衡）；禁止用 seqC/seqD/ood 训练。
- 详报：`../isaac_semantic/REPORT_MULTI.md`、`README.md §6`、`results/cross_validation_multi_vs_geometry.json`；日志 `isaac_semantic/logs/{render_multi,render_multi_ood,finalize_multi,finalize_multi_ood,build_multi,build_multi_ood,validate_multi,validate_multi_ood}.log`。
- 局限：同场景家族（OOD 仅现有 prim 移动/换色，无新物体/新拓扑）；手设计轨迹无物理/IMU；单 cam0；未做训练评估（属 task-39/44）；不得外推真实仓库。

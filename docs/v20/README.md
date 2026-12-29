# v20「实时融合 / VIO 20」实验记录与复现索引

**版本：** 20.0.0 / code 29（arm64-v8a 用户包 + x86_64 bench；独立实验入口「更多 → 实时 VIO」；v8 仍是默认推荐稳定版）
**一句话：** Camera2/IMU 与 EuRoC 回放共用同一套原生融合代码；**回放在 API29/35 都真正完成跟踪、IMU 融合、自然+人工重访反馈与双视图深度滚动网格；所有路线都被安全门控拒绝；实时 Camera2 在 API35 推流并做语义，但静态模拟器场景未产生视觉跟踪；API29 实时相机被模拟器 Camera2 HAL 断连阻断；相机-IMU 联合标定未达可信门控。未完成项见末尾。**

## 1. 交付与安装

- **手机安装包（arm64-v8a，release signed）：** `xunjing-v20-arm64-v8a.apk`，162,706,605 B，SHA-256 `f6bcaf359e7756422ccd03a7623c2a33c225ff3373c510ecba1806cc970562e6`；压缩包 `xunjing-v20.0.0-arm64.zip`（147,625,068 B，SHA-256 `cb1cdac4a23afe1bd4d07ac34da2fe0b935731bff74d3368de55047000576432`，含 APK + 安装说明 + README）。
- **测试包（x86_64-AVD bench）：** `xunjing-v20-x86_64.apk`，197,029,619 B，SHA-256 `2ebb6525c5dd2511c5bea3d3121985fbbf073b59c142fec7f03f3b851aa00a52`。
- 签名：v2/v3 通过；证书 SHA-256 `6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707`（**dev-only**，不是商店/生产密钥）。
- 安装：`adb install -r xunjing-v20-arm64-v8a.apk` 或手机上直接安装。应用入口：主界面 →「更多」→「实时 VIO」。
- **arm64 APK 未在 arm64 设备/真机运行**；Mi8SE 未测。API29/35 x86_64 AVD 结果只能证明 x86 测试包与共享代码路径。
- 包/源码：`xunjing/android`（v20 源码，版本 20.0.0/code29）；`docs/v20`（本文件、测试日志、GT 评分、联合标定、脚本）；`xunjing/android/app/src/main/assets/v20/imu.csv`（回放 IMU 输入）；`xunjing/android/app/src/main/assets/mono/replay_euroc_mh01/`（EuRoC 120 帧回放资产，沿用已有输入）。

## 2. 输入与安全语义

- **「双传感回放」**：EuRoC MH01 前 120 帧图像 + 真实 IMU（`v20/imu.csv`）；`FORWARD` 是原始前向片段。随后把 `input` 倒序并反转角速度/时间，构造 `RETURN` 人工折返段（共 239 帧）。**人工折返只用于检验重访反馈是否被触发，不计作自然回环。**
- **「实时相机」**：Camera2 后置相机（YUV_420_888）+ `SensorManager` 加速度计/陀螺仪（SENSOR_DELAY_GAME，约 50–67 Hz）；`realtimeClock` 需为 REALTIME；没有完整档案时只做估计、`trusted=false`、不写 profile、不输出路线。相机/IMU 对齐前等待最近陀螺时间；RGB 语义只在内存中计算、仅观察、不参与避障。
- **安全门控（`StreamActivity`）**：需要 `trusted`（完整档案匹配、R/t/时差已验证、IMU 成对、时基实时）→ 估计质量 `excitation>.005`、`0≤td<.025`、旋转差<2°、`|lagGap|≤4ms`、杆臂差<8cm、`lagGap>1e-5`、fit<.12 → 地面支持≥3 → 路径可达；否则显示原因并**不画路线**（`近场 / …`）。相机起点/目标不可通行沿用 v18 的 `start_not_passable`/`goal_not_passable`/`unreachable` 语义（网格坐标与 v18 不同：nearfield 为 64×64，cell 0.1m）。
- **回放中的信任语义**：回放把 EuRoC 的外参与时差作为 `trusted=true` 的数据集外参（仅用于离线回放）；这**不是**手机标定，也不写 profile。
- **禁读 GT**：App 不读取 GT、不读预计算深度/旧 v19 栅格；GT 只在采集完成后由主机 `score.py` 评分。回放深度来自当前帧与参考帧的双视图视差，栅格由云点重力投影生成。

## 3. API35 / API29 实测（x86_64 AVD，1080×2340，Android 15 / Android 10）

证据：`api35.txt`、`api29.txt`、`replay35.png`、`replay29.png`、`live35.png`、`live29.png`；采集于构建后首次完整测试（x86 APK SHA 如上）。`device.py` 经真实 launcher/UI 操作，不注入 Activity；进程存活/无 FATAL 已断言。

### 3.1 双传感回放（真正完成融合与反馈）

| 指标 | API35 | API29 |
|---|---:|---:|
| 前向 120 帧耗时 / 等效处理率 | 6.79 s / **17.67 Hz** | 27.65 s / **4.34 Hz** |
| 前向 tracked / ready / fused | 116 / 81 / 80 | 116 / 81 / 80 |
| 前向自然重访反馈 events（帧） | 4（57,73,81,97） | 4（57,73,81,97） |
| 前向深度次 / 最大滚动云点 | 11 / 28,752 | 11 / 28,851 |
| 前向栅格调用 / 地面格最大 / 障碍格最大 | 29 / 181 / 553 | 29 / 158 / 555 |
| 全程 239 帧 tracked / ready / fused | 235 / 200 / 199 | 235 / 200 / 199 |
| 全程 feedback events（含人工折返） | **11**（前向4 + 折返7） | **10**（前向4 + 折返6） |
| 全程深度次 / 栅格调用 / drops | 30 / 74 / 0 | 31 / 74 / 0 |
| 全程 IMU 样本 | 2,383 | 2,383 |
| 全程耗时 / STOP elapsed | 13.32 s / 17.22 s | 61.54 s / 71.39 s |
| 路线 PLAN events（全部拒绝） | 16 次，全部 `start_not_passable qc=false result=联合标定 / 运动质量不足` | 同左 |
| FATAL / OOM / Fatal signal | 0 | 0 |

- 239 帧里 tracked 235（首 4 帧未初始化），融合只在 tracked 帧运行；**ready/fused 200/199 帧**；前 120 帧中 81 帧 ready（融合初始化约在第40帧）。**fused 计数是融合更新次数，不是精度结论。**
- **自然 vs 人工**：前向只有 4 次旧关键帧反馈；后 7/6 次随人工倒序折返出现，单独标为“人工折返”。合计 11/10 不等于 11 个自然回环。
- **在线反馈是什么**：`mono_vo_engine.cpp` 在每8帧、旧关键帧帧差≥40、离开旧位置峰值>.6、当前回到旧位置<.65×峰值时，对旧地图点做重定位；inliers≥15 且 ≥40% matches、候选位姿与当前位姿差<.35/旋转<.12 时，当前位姿向候选混合25%，并把验证过的旧观测加入当前局部 BA 窗口（`feedback_inliers`=inlier 数）。`stream_vio` 收到 feedback 后清空云/参考帧并重置深度；**这是当前位姿+局部BA的旧观测反馈，不是全局位姿图/回环数据库，也没有回灌地图点**。触发数不是真值标注，未评估回环正确率。
- 屏显“试算 · 不可导航”/“正在收集联合标定观测”/“近场 / 无可用地图”与日志一致；`PLAN ... qc=false`。**所有路线均拒绝**：首先卡在 `trusted/联合标定/运动质量` 门控（不是只卡地面）；没有输出任何安全路线，符合诚实边界。

### 3.2 轨迹 GT 评分（只在采集后由 `score.py`；前向 120 帧中进入融合的 81 个可匹配帧，span 4.0 s）

| 指标 | API35 | API29 |
|---|---:|---:|
| matched（初始化后，与 GT 匹配） | 81 | 81 |
| SE3 RMSE / p95（无尺度拟合） | **29.92 mm / 58.11 mm** | **30.72 mm / 57.34 mm** |
| 事后 Sim3 拟合尺度 / Sim3 RMSE | 1.1768 / 19.14 mm | 1.1882 / 18.85 mm |
| 同段单目（EuRoC VIO 引擎，仅参考）Sim3 RMSE | 16.00 mm | 16.14 mm |
| 前向等效处理率 | 17.67 Hz | 4.34 Hz |

- **融合轨迹没有优于单目**（Sim3 19.1 vs 16.0 mm；API29 18.9 vs 16.1 mm）；**事后尺度约高估18%**（posthoc scale 1.18；即融合输出尺度偏小）；只有 4 s 前向段、初始化后81帧；**不足以称实时 VIO 精度/收敛/产品级**。SE3 RMSE 是无尺度拟合的直接比较；Sim3 是事后用 GT 拟合的评估，不是设备端估计。
- 前向首帧融合 ready 约40；更早的116 tracked帧不含融合位姿。`scale` 输出（f[:,5]，约0.0803）是内部视觉→米制比例，与实际 posthoc 1.18 的尺度偏差一并记录，不作“标定成功”。

### 3.3 实时 Camera2 + IMU（模拟器虚拟相机，仅 API35 有图像流）

- **API35**：`LIVE size=640x480 realtimeClock=true pair=true full=false td=0.0`；24.6 s 内处理 **341 帧**（CAMERA 汇总 30..330 + STOP）、**drops=345**（图像回调在融合/语义忙时丢帧）；传感器 **gyro2437 / accel2438**（约100Hz），语义 7 次（4类仓库检测+分割，25 个框，地面约11%）；**tracked=0、ready=0、fused=0、depth=0、grid=0、loops=0**。进程存活、无崩溃；Camera2 图像、IMU 回调、语义管线真实工作；**静态模拟器虚拟场景未初始化视觉跟踪（无足够运动/视差）→ 实时 VIO 跟踪未验证**。
- **API29**：`LIVE size=640x480 realtimeClock=false pair=true full=false`（时基也非 REALTIME）。Camera2 在约1帧后断开：模拟器 `EmulatedCamera3_QemuSensor` 在 YU12 640×480 与原生 RGBA 1280×960 两个流之间反复重启（timestamp 不递增），`CAMERA_ERROR cancelRequest:456: Function not implemented (-38)` → `CAMERA_FAIL 相机断开 onDisconnected`；**frames=1、tracked0、fused0、drops0、gyro1597/accel1608（IMU 工作）、semantic1，进程存活**。这是模拟器 Camera2 HAL 阻断，不是应用崩溃。曾试把 API29 请求尺寸改到1280×960，仍出现同一 YU12/RGBA 交替与断连（且首帧变成1280×960），已**回退源码并恢复原 x86/arm64 APK**；重试证据 `live29_retry.txt`、`live29_retry_camera_errors.txt`、`live29_retry.png`，**API29 实时相机未打通**。
- **未测真机**：Mi8SE/其他物理手机 Camera2+IMU、真实运动/视差、时基相关性、热/长时、arm64 APK 安装运行。模拟器虚拟相机不能代表手机实时 VIO 质量。

### 3.4 相机-IMU 联合标定

- **设备端（v20）**：只用 Wahba 角速度对齐做 `Rbc` 与时钟滞后的诊断（`DIAG_ONLY`），并条件解 `tbc`；**不写 profile；`trusted=false`；QC 从不通过**。`DIAG_ONLY`：`Rbc` 相对 GT 误差 **3.2–7.9°**（epoch 64..224），`tbc_conditional` 误差 **13–41 cm**，`lag_residual −2…+6 ms`，`excitation 0.0045–0.0071`（低于0.005多次），`fit 0.11–0.17`；`LIVE ... full=false`。**未达到可信标定。**
- **主机联合估计（`joint.py`，条件联合而非全自标定）**：以既有 ORB-SLAM3 手眼 `Rbc` 与 `td` 为条件，用视觉加速度与 IMU 做联合最小二乘（`scale`, `g`, `tbc`, `ba`）。全体：scale 4.792（内部尺度）、g [0.330,9.315,3.057]≈9.82 m/s²、`tbc` 误差 **35.5 mm**（早/晚段30.6/42.5 mm；分半差 **29.4 mm**），RMS0.096、cond20.6。旋转/时差**没有**在此联合优化中重估（`conditioned_on_full_handeye=true`）。**不能称“解决相机-IMU联合标定”**；只是条件改进与误差量化，且依赖旧手眼值；不写设备 profile、不入 SLAM。
- **VINS 参考（主机）**：估计外参/时差配置跑的 VIO 全序列（183 s，1830 poses，`estimated_vio.csv`）matched1820、SE3 RMSE **0.2077 m**、p95 0.3005m、Sim3 RMSE0.1858m；**未优于此前基线**；`estimate_td=1` 在线时差但未证明收敛/可信。仅主机参考，不是 Android 运行结果。

## 4. 四项核心缺口的状态（本轮结束）

| 缺口 | 现状 | 诚实结论 |
|---|---|---|
| 手机端完整实时 VIO | 回放：两 API 完成跟踪/融合/反馈/深度，API35 17.7Hz、API29 4.3Hz；融合ATE RMSE~30mm/4s但不如单目Sim3(~19 vs16mm)，尺度高估~18%。实时 Camera2：API35 推流/IMU/语义真实工作但静态场景 tracked0；API29 HAL 断连未推流。 | **回放链路打通；实时 VIO 未验证通过；精度/收敛未达。** |
| 在线回环反馈 | 旧关键帧重定位→位姿25%混合→旧观测入局部BA；前向自然事件4次，折返人工+7/+6；无全局图、无真值正确率。 | **已有在线旧关键帧反馈原型；不是完整SLAM回环；未证明收益。** |
| 实时稠密建图导航 | 双视图视差→滚动云点→重力投影64×64栅格；深度30/31次、云点峰值28.8k、地面≤181/158、障碍≤553/617；v18 planner每事件计算；**16/16路线因QC/运动质量被拒**。 | **建图计算真实运行；导航全部安全拒绝（无路线）；未形成安全导航。** |
| 相机-IMU 联合标定 | 设备端仅诊断 Rbc误差3–7.9°、tbc13–41cm、lag −2..6ms；主机条件联合 tbc35.5mm/split29.4mm 但Rbc/td固定于旧手眼；VINS主机ATE0.208m。 | **未解决可信联合标定；未写profile；全流程仍须外部可信档案。** |

## 5. 未验证/限制（必须保留的诚实边界）

- 仅 **x86_64 AVD**（API29/35）、1080×2340、单次主测试；非物理手机、非 Mi8SE、非 arm64 运行；真机 Camera2/IMU 时间戳、曝光、热、长时、不同机型未测。
- 回放只有 **EuRoC MH01 前120帧 + 人工倒序239帧**；人工折返非自然回环；4s前向段、81匹配帧；无多序列/多数据集/多手机。前向自然反馈4次仅“触发”，未证明是正确回环。
- 实时 API35 是**静态模拟器虚拟场景**，视觉未初始化（tracked0）；不能代表真实相机。API29 实时相机被模拟器 HAL 断连阻断。
- 设备端标定仅诊断、trusted=false，无 profile 写入；主机 joint 条件于旧手眼 Rbc/td；VINS 结果未优于旧基线。
- 安全路线**全部被拒**（正确但意味着未验证导航可达性）；历史 v18 的 off-line ESDF DEMO 与 v20 实时栅格不是同一输入；不得把 v18 路径说成 v20 实时路线。
- 语义只观察、不参与避障；仓库4类/分割在合成域模型上；非家庭全类。
- APK 签名 dev-only；arm64 包未运行。

## 6. 复现（Windows 根目录）

- 测试脚本：`python docs/v20/device.py 29` / `35`（需对应 `emulator-5560`/`5562` 已启动并授权；脚本会覆盖安装同包名应用，勿指向日用手机）。会跑“双传感回放→实时相机→返回”，生成 `api{29,35}.txt` 与 `replay*/live*.png`。
- GT 评分：`python docs/v20/score.py` → `scores.json`（只在采集后；`vins_self_calibrated` 来自 `estimated_vio.csv`）。
- 联合标定：`python docs/v20/joint.py` → `joint.json`；`python docs/v20/config.py` → `estimated.yaml`；WSL 中 `bash docs/v20/replay.sh`（VINS，端口11427）→ `estimated_vio.csv`。
- API29 实时重试/失败证据：`python docs/v20/live29_retry.py` → `live29_retry*.txt/png`（源/APK 已回退，见 §3.3）。
- 构建：`xunjing/android` 下 `gradle :app:assembleRelease`（arm64）与 `-PbenchX86`（x86_64 bench），离线 Gradle，签名凭据在本机。APK 不入 Git；本目录日志/评分/脚本入 Git。

## 7. 文件索引

- 设备证据：`api35.txt`、`api29.txt`、`replay35.png`、`replay29.png`、`live35.png`、`live29.png`、`live29_retry*`。
- GT/指标：`scores.json`、`score.py`。
- 联合标定/VINS：`joint.json`、`joint.py`、`config.py`、`estimated.yaml`、`estimated_vio.csv`、`replay.sh`。
- 代码：`xunjing/android/app/src/main/java/com/xunjing/slam/StreamActivity.java`、`.../cpp/stream_vio.cpp`、`.../cpp/mono_vo/src/mono_vo_engine.cpp`（online feedback 补丁）、`.../MonoSlamActivity.java`（v20 入口）、`.../MonoSlamEngine.java`、`.../MonoCalibration.java`。
- 报告：`视觉仓储_双目惯性SLAM预研/34_v20_手机端实时融合_回环反馈_稠密栅格与安全拒绝_2026-12-29.md`。
- 一致性检查：`python docs/v20/verify.py` → `verification.json`（28/28，检查的是证据一致性与诚实限制，**不是**产品/SLAM验收）。

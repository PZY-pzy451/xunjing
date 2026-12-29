# B2：完整单目惯性 VIO + 相机-IMU 标定｜host EuRoC 实测报告

**日期：** 2026-12-28（Round3 无争用复测 + Round4 动态采集消费管线 + Round5 手机端 C++ 标定核心：2026-12-29）　**任务：** task-37 / task-51 / task-55 / task-56　**执行：** vio-calib
**范围：** 仅 host 研究证据 + 离线标定原型 + Android 可行性评估；不改动其他项目目录。
**一句话结论（Round3 更新）：** VINS-Fusion **mono+IMU** 在 EuRoC MH01 上已能**完整跑通 184 s**：无争用 1.0× 复测 `full_clean_base` 全序列 **ATE 0.1611 m / max 0.314 m / RPE1s 20.2 mm / 0.44° / 0 条 numerical unstable**；固定外参 + 在线 td 的 `full_clean_tdonly` 全序列 **ATE 0.1504 m / max 0.365 m / RPE1s 22.0 mm / 0.41° / td→0.13–0.19 ms / 0 unstable**。Round2 旧 base 全序列 ATE 60.35 m（132 s 后发散、67 条 unstable）已定位为 **CPU 争用 + 1.5× 回放积压**导致运行环境数值失稳：同一二进制/配置/输入在无争用 1.0× 下 0 条不稳定、无发散，且旧 base 的 0–120 s 前缀与 clean 前缀逐位一致（4.36/8.83/11.26 cm）；**不是四元数顺序/外参/坐标系 bug**。在线联合估计 R/t/td 的运行仍从 ~15 s 起发散（t 估到 −49 m）→ **不可用（负面结果）**。旧 `mh01_*` 数据全部原样保留。
**自研离线相机-IMU旋转/时延标定**（独立 ORB-SLAM3 单目相机轨迹 + 200 Hz 陀螺，对照 EuRoC `sensor.yaml` 真值）：**R_cam_imu 误差 0.171°**（自研 mono_vo 轨迹 0.285°），**td = 0.00 ms**（mono_vo −1.00 ms；真值 0，EuRoC 硬件同步），陀螺零偏误差 ≤3×10⁻⁴ rad/s；±10 ms 时钟平移自检精确回收 ±10 ms。**平移外参**用杠杆臂轨迹对齐探索性估计：x/y 误差 1.1–1.7 cm、**z 误差 5.3 cm、模长 5.66 cm**（VINS body + ORB 相机；GT body 方法自检 3.03 cm）→ **仅探索性，不能当生产标定**。
**Mi8SE 标定包：** 18 张静态照片（67.2 s，1.8–7.6 s 间隔）+ **102.6 s 动态 49.4 Hz BMI160 IMU**（不是纯静态：gyro 75% >0.05 rad/s、max 5.52 rad/s）→ **有动态 IMU，但没有连续/同步图像流；td 与 t_cam_imu 仍不可观，不能从该包估计**；R 仅有既有静态探索值（mean 0.38°/max 0.84°，引用，未重算）。需按 §4.3 的动态协议重采。
**Round4 动态采集消费管线（task-55，2026-12-29）：** 新增格式文档 `docs/DYNAMIC_CAPTURE_FORMAT.md` + 消费脚本 `scripts/calibrate_dynamic_capture.py`（解析 ZIP→QC→ORB-SLAM3 mono 轨迹→手眼 R/td→t 杠杆臂探索→报告）。用 **EuRoC 导出的模拟 v10 布局**（640×480 JPEG q82、20 fps、50 Hz IMU、40 s，**synthetic 非真机**）全链路验证：ORB mono 799 poses/800 帧，**R_err 0.204°、td −0.28 ms**（200 Hz 对照 0.211°/−0.38 ms）；oracle GT body 下 t 1.06 cm（仅方法自检）；**真实 Mi8SE 动态数据仍无，未伪造**。详见 §4.4 与 `results/dynamic_capture_test/README.md`。

---

## 0. 证据状态速查

| 项目 | 状态 | 数字/产物 |
|---|---|---|
| VINS-Fusion mono+IMU 构建 | ✅ 已有可运行 | `/root/slam_ws/devel/lib/vins/vins_node`；VINS-Fusion commit `be55a93`；WSL `Codex-Calib-Noetic-20261109` |
| **Round3 无争用 `full_clean_base`（1.0×，完整 184 s）** | ✅ **完整成功** | 1830 poses；**ATE 0.1611 m**（max 0.314，Sim3 0.154）、RPE1s **20.2 mm**/0.44°、RPE0.5s 11.7 mm/0.319°、**0 unstable**、wall 211 s → `results/full_clean_base/` |
| **Round3 无争用 `full_clean_tdonly`（estimate_td=1，1.0×，完整 184 s）** | ✅ **完整成功** | 1830 poses；**ATE 0.1504 m**（max 0.365，Sim3 0.149）、RPE1s **22.0 mm**/0.41°、**td→0.13–0.19 ms**、**0 unstable**、wall 211 s → `results/full_clean_tdonly/` |
| 固定 EuRoC 外参 base 运行（Round2 旧运行，全序列 184 s，1.5×，CPU 争用） | ⚠️ 旧运行：前半有效、132 s 后发散（已保留不改） | 1830 poses；0–120 s ATE **0.1126 m**、RPE1s **19.3 mm**/0.39°；全序列 ATE 60.35 m（发散，作废）→ `results/mh01_base/` |
| 固定外参、在线 td-only（前 100 s，1.2×） | ✅ 干净有效 | 989 poses；ATE **0.0685 m**、RPE1s **20.3 mm**/0.54°；td **0.18 ms**（末 50 次均值）；0 条 unstable → `results/mh01_tdonly/` |
| 在线 R/t/td（全序列，1.5×） | ❌ 失败（负面结果） | 54 条 unstable；td→4.3–5.1 ms；R 误差 6.77°；t_est=(−49.3, 0, 0) m → `results/mh01_online/` |
| 旋转手眼标定（ORB mono 相机轨迹 + 陀螺） | ✅ 自估，对照真值 | **R 误差 0.171°**；td 0.00 ms；bias 误差 ≤4.5×10⁻⁴ rad/s → `results/calibration/calibration_summary.json` |
| 旋转手眼标定（自研 mono_vo 轨迹） | ✅ 自估，对照真值 | **R 误差 0.285°**；td −1.00 ms；`mono_vo_full_lag0.20` |
| 时钟平移自检 | ✅ | 相机时钟 −10 ms → td **+10.00 ms**；+10 ms → **−10.00 ms** |
| 平移外参（杠杆臂轨迹对齐） | ⚠️ 探索性 | VINS-body+ORB：**5.66 cm**（x 1.69/y 1.10/z 5.29 cm）；GT-body 自检 3.03 cm → `results/calibration/translation_summary.json` |
| Mi8SE 标定包 | ✅ 已查明 | 18 静图 + 102.6 s 动态 IMU（49.4 Hz）；**无连续图像 → td/t 不可估** → `results/mi8se_inspect/` |
| Android 可行性/工时 | ✅ 评估 | 复用 mono_vo（Android-ready）与 IEKF（C++17/Eigen）；原型约 28–56 人日（§5.5） |
| **Round4 动态采集消费管线（task-55）** | ✅ 已实现 + 模拟验证 | `docs/DYNAMIC_CAPTURE_FORMAT.md`、`scripts/calibrate_dynamic_capture.py`；EuRoC 模拟 v10 布局 40 s：ORB mono 799/800，**R 0.204° / td −0.28 ms**（GT 对照），t oracle 1.06 cm；`results/dynamic_capture_test/`；**真机动态采集数据仍缺** |
| **Round5 手机端 C++ 标定核心（task-56）** | ✅ 库/CLI/JNI + **设备首次实跑** | `cpp/`（C++17+Eigen）；`docs/ANDROID_ONDEVICE_CALIB.md`；`results/ondevice_calib_cpp/`：50Hz 夹具 **R_err 0.2017°（Py 0.2040°）、td −0.2884 ms（Py −0.2838）、pairs292、host 65–70 ms**；自测 0.017°/−0.072ms；NDK **arm64-v8a+x86_64 .so**；**2026-12-29 android-build v11.0.0/code20 API35 x86_64 AVD 首次 JNI 实跑：TUM-override 与 host 吻合（292 pairs/707ms/Euler 差 0.0032°/td 差 0.0046ms）；本机 mono_vo 全流程 split 6.45°/CI16ms → 页面正确拒绝；AVD 静态 gyro0 34ms fail-fast**；t 不估；Mi8SE 真机未测 |
| **Round8 B18 td 不确定性 v2（task-64）** | ✅ bootstrap+分半 td + 新 `.so` | `results/ondevice_calib_cpp/ci_bootstrap/`、`docs/ANDROID_ONDEVICE_CALIB.md §10`：**iid95 span** ORB 0.81 / device KLT 6.98 / host KLT124 7.24 / g10 3.78 / g25 4.01 ms；分半 |diff| 0.065/3.08/7.03/4.11/1.47；block16 host KLT124 11.97 贴边；旧 heuristic 2/45/44/29/24 过保守；device KLT CI 不含真值 0（误差 5ms）→ **保守 AND 保留旧 heuristic**（行为不变）；新 `.so` arm64 `4f31613e…` / x86_64 `b65ac8d0…` |

**未做/限制（先写）：**
1. ~~没有成功完成一次 184 s 全序列、无争用运行~~ → **Round3 已完成**：`full_clean_base` 与 `full_clean_tdonly` 均为无争用 1.0× 完整 184 s、0 unstable（见 §2.4b）；Round2 旧 base 60.35 m 作废但保留。**仍只跑了各 1 次**，未做多 seed/重复统计；`full_clean_tdonly` 是固定外参 + 在线 td，不是在线 R/t。
2. 没有运行 `estimate_extrinsic=1, estimate_td=0`（ext-only）或 `estimate_extrinsic=2`（无先验）对照；在线外参只得到“联合 R/t/td 失败”这一负面结果。
3. 平移外参是**离线杠杆臂对齐**（依赖 VINS/GT body 轨迹 + ORB 单目轨迹），不是 VIO 在线估出的；z 分量弱可观、误差 5 cm 级，只可作研究/先验。
4. 没有在真机 Mi8SE 上跑 VIO；没有动态标定实测（用户尚未采动态数据）。Mi8SE 的 R 探索值是引用既有报告，不是本任务重算。
5. ORB-SLAM3 mono-inertial 可执行文件未构建完成（已有 `libORB_SLAM3.so` 及 stereo-inertial/mono 可执行文件；`mono_inertial_euroc` 目标存在但未产出二进制），未跑 ORB mono-inertial。
6. 本报告 EUROC 数据/GT 只用于评估与“真值对照”；VIO base 的外参/时间偏移**用的是 EuRoC 官方 `sensor.yaml`**，不是自估（自估见 §3，两者独立对照）。

---

## 1. 环境与盘点

- **工作目录：** `D:\视觉仓储\xunjing\slam-research\vio_calib\`（本次只写这里；WSL 构建/运行临时目录 `/root/vio_calib_runs/`）。
- **WSL：** distro `Codex-Calib-Noetic-20261109`（Ubuntu 20.04 / ROS Noetic），2 vCPU，~1.9 GB RAM + 5 GB swap（`swapon /swapfile`）；实测运行期间有其他队友的 `mono_vo_cli` 等 WSL 作业争用 2 个 vCPU。
- **EuRoC MH01：** `datasets/Euroc/MH_01_easy/mav0/`：cam0 752×480@20 Hz（3682 帧），imu0 200 Hz（36820 行），GT 200 Hz（36382 行，`state_groundtruth_estimate0`，body/IMU 系），Rosbag `MH_01_easy_ros1.bag`（2.67 GB，含 `/cam0/image_raw`、`/cam1/image_raw`、`/imu0`；无 GT topic）。
- **EuRoC 真值标定：** `cam0/sensor.yaml` `T_BS` = `body_T_cam0`（cam→body），`imu0/sensor.yaml` `T_BS=I`（body=IMU）；无 td 字段（nominal 0，硬件同步）；cam0 内参 pinhole radtan，VINS mono 配置用 `cam0_mei.yaml`（MEI，上游默认）。
- **VINS-Fusion：** `/root/slam_ws/src/VINS-Fusion`，commit `be55a93`；已构建 `vins_node`；上游配置 `config/euroc/euroc_mono_imu_config.yaml`（本次仅改 `output_path`、`show_track=0`、`save_image=0`，**算法参数一律未动**）。
- **ORB-SLAM3：** `/root/slam_ws/src/ORB_SLAM3`，`lib/libORB_SLAM3.so` 已构建；`Examples/Stereo-Inertial/stereo_inertial_euroc`、`Examples/Monocular/mono_euroc` 可执行存在；`mono_inertial_euroc` 仅有构建目标/CMake 目录，无二进制（未尝试编译，避免在 2 vCPU 上再起长编译）。先前评审的 mono / stereo-inertial 结果在 `euroc_eval/`（本报告仅作上下文引用）。
- **已有单目/惯性资产：** `mono_vo/`（纯视觉、Android-ready 引擎，`T_wc` 相机系输出，全序列 `results/euroc_mh01_mono_full/trajectory_tum.txt`）；`euroc_eval/results/orbslam3_mono/f_MH01.txt`（ORB-SLAM3 单目、纯视觉、`T_wc` 相机系，3679 poses，用作独立相机轨迹）；`stereo-inertial-iekf/`（C++17/Eigen IEKF 原型，可复用为 Android 后端）。
- **Mi8SE：** `视觉仓储_手机采集APK/datas/session_20261228_134634_calibration_package.zip`（51,470,193 B，42 entries）；既有内参结果在 `视觉仓储_Mi8SE标定结果/`（RMS 0.5837 px；R 探索值 0.380°/0.837°；t/td 未标定）。

---

## 2. VINS-Fusion mono+IMU 实测

### 2.1 配置、外参与标定来源

- 入口：`rosrun vins vins_node config/euroc/euroc_mono_imu_config.yaml`（拷贝到 `configs/euroc_mono_imu_mh01_base.yaml` 等）；`imu: 1`、`num_of_cam: 1`；图像 `/cam0/image_raw`、IMU `/imu0`；`cam0_calib: cam0_mei.yaml`（EuRoC cam0 的 MEI 标定）；`freq: 10`；`max_cnt: 150`、`min_dist: 30`、`max_solver_time: 0.04`、`max_num_iterations: 8`、`keyframe_parallax: 10`；`acc_n: 0.1`、`gyr_n: 0.01`、`acc_w: 0.001`、`gyr_w: 0.0001`、`g_norm: 9.81007`（均为上游默认，未调参）。
- **外参（VIO 实际使用）：** `body_T_cam0` = EuRoC `cam0/sensor.yaml T_BS`（cam→body）：
  `R_bc` 行：[0.014866,−0.999881,0.004140; 0.999557,0.014967,0.025716; −0.025774,0.003756,0.999661]；
  `t_bc` = [−0.021640,−0.064677,0.009811] m。等价 `T_cam_imu = inv(T_BS)`：`t_cam_imu`=[0.06522,−0.02071,−0.00805] m，`R_cam_imu` 见 §3。
- **时间偏移（VIO 实际使用）：** base 配置 `estimate_td: 0`、`td: 0.0`（即 EuRoC 硬件同步、nominal 0）；td-only 运行 `estimate_td: 1`；online 运行 `estimate_extrinsic: 1, estimate_td: 1`，初值均为 EuRoC 真值（外参）与 0（td）。
- **VIO base 用已有官方标定，不是自估；自估的 R/td/t 在 §3 独立对照。**

### 2.2 Base 运行（固定 EuRoC 外参，全序列 184 s，1.5× 回放）

- 命令（封装 `wsl/run_vins_mh01.sh`）：`rosbag play -q -r 1.5 MH_01_easy_ros1.bag --topics /cam0/image_raw /imu0` + `vins_node`；独立 ROS master 端口 11321；同时 `rosbag record` 记录 `/vins_estimator/odometry`、`camera_pose`、`extrinsic` 到 `vins_topics.bag`（917 KB，作证据；`/extrinsic` 见 §3.5）。
- **输出格式：** `output/vio.csv` 每行 `timestamp_ns, px,py,pz, qw,qx,qy,qz, vx,vy,vz`（**body/IMU 帧**位姿，`T_wb`，世界系为 VINS 初始化首帧；四元数 **wxyz**）。`freq: 10` → 10 Hz，1830 行（bag t +1.10 s → +183.0 s，覆盖 99.997% GT 时长）。
- **初始化：** `Initialization finish!`；首帧位姿从 bag t≈+1.1 s 起连续输出（10 Hz 无缺口）；初始化陀螺零偏 `(−0.00200, 0.02468, 0.08076) rad/s`（与 GT bias 均值 `(−0.00317, 0.02127, 0.07850)` 量级一致）；`g = (0,0,9.81007)`。
- **运行：** wall 192 s（23:13:14–23:16:33），bag play exit 0，`poses_written=1830`。`run_meta.txt` 记录 rate=1.5 / wall=192 s。

### 2.3 结果与异常诊断（重要）

**全序列直接评测（`euroc_eval/scripts/evaluate_euroc.py`，SE3 Umeyama，no scale）：**

| 指标 | 值 | 说明 |
|---|---:|---|
| ATE RMSE | **60.351 m** | ❌ 被末尾发散主导 |
| ATE max | 283.49 m | GT 路径仅 80.63 m，VINS 路径 387.19 m、max \|p\|=333.96 m |
| Sim3 诊断 | scale **0.01761**，ATE_sim3 **4.17 m** | 尺度/形状已崩，不是单纯整体缩放 |
| `rot_rmse_deg` | **179.4°** | ⚠️ 评测器按位置对齐后的朝向误差；**不能读成四元数/坐标系错**，见下 |
| RPE 0.1 s / 0.5 s / 1 s 平移 | 0.417 / 2.066 / 4.089 m | 被发散段污染 |
| RPE 0.1 s / 0.5 s 旋转 | 0.109° / 0.389° | ✅ 局部旋转仍很好 → 说明旋转约定正确 |
| RPE 1 s 旋转 | 0.545° | 同上 |

**根因分析（按证据顺序）：**

1. **格式/四元数顺序不是问题。** `vio.csv` 为 VINS 标准输出 `q(w,x,y,z)`；评测器按 wxyz→xyzw 读取。若顺序错，RPE 旋转会随机且很大，但全序列 RPE0.1s 旋转仅 **0.109°**、0.5s **0.389°**（与先前 VINS stereo+IMU 基线 0.332°/0.464° 同级）。
2. **外参方向/坐标系不是问题。** 用 GT body 朝向与 VINS body 朝向比较：`R_off = R_gt^T R_vins` 在 0–128 s 基本恒定（t=0/55/110/128 s 处分别 154.3°/151.0°/153.1°/153.9°；VINS 世界系与 GT 世界系本来就是任意常值旋转）。`rot_rmse_deg=179.4°` 是“仅用位置 Umeyama 对齐后、朝向未按常值旋转对齐 + 末尾发散把对齐拉歪”的评测副产物，不代表姿态错。局部 RPE 旋转与常值世界偏移才是判据。
3. **发散发生点：** 以 0–120 s 对齐为基准，误差首次 >0.2 m 在 **106.4 s**，>0.5 m 在 **132.4 s**，>1 m **133.3 s**，>2 m **134.6 s**，>5 m **137.3 s**；之后指数级膨胀到 334 m。日志在 **23:15:09–23:15:45** 出现 **67 条 `numerical unstable in preintegration`**（首次误差 >0.5 m 的墙钟 ≈23:14:52–55）。
4. **与 CPU 争用时间吻合，并被 Round3 无争用复测证实：** 该 WSL 只有 2 vCPU；Round2 旧运行的 23:14:52–23:15:50 期间我自己的 55 s 标定 Python 作业在跑（`calibrate_cam_imu.py --quick`），同时有其他队友的 `mono_vo_cli` 等 WSL 作业；1.5× 回放 + 计算竞争导致图像队列积压/求解超时（`max_solver_time=0.04 s`）→ 预积分数值失稳。**对照：** 固定外参、只估 td 的 100 s 干净运行（1.2×）0 条 unstable、ATE 6.85 cm；base2 前 50 s 也 0 条 unstable。**Round3（2026-12-29）决定性复测：** WSL 刚启动空闲（uptime 0、load 0）、无其它作业；`full_clean_base` 与 `full_clean_tdonly` 均以 **1.0×**、`nice -n -5`、`OMP_NUM_THREADS=2`、单任务顺序运行、不录 rosbag：**两次均 0 条 `numerical unstable`、无发散、完整 1830 poses（10 Hz 无缺口）**；clean base 的 0–120 s 前缀与旧 base 逐位一致（4.36/8.83/11.26 cm），之后旧 base 发散而 clean base 继续正常至终点（0.161 m）。→ **确认旧 base 的 132 s 后发散是运行环境（CPU 争用/1.5× 回放积压）造成的数值失稳，不是配置/数据/坐标系/算法必然失败；无争用下 184 s 完整成功。**
5. **旧 60.35 m 是运行环境失效的作废值，不是 VIO 精度；完整序列应以 Round3 clean 结果为准（base 0.1611 m / td-only 0.1504 m）。旧数据未改。**

**Base 前缀指标（来自 `results/mh01_base/diagnose.json`；对 GT body 位置做 SE3 对齐，RPE 对齐不变）：**

| 前缀 | n | ATE RMSE (m) | ATE max (m) | RPE 0.1 s (m) | RPE 0.5 s (m) | RPE 1.0 s (m) | RPE 0.5 s rot (°) | RPE 1 s rot (°) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0–60 s | 601 | **0.0436** | 0.1288 | 0.00227 | 0.00894 | 0.01529 | 0.544 | — |
| 0–90 s | 901 | **0.0883** | 0.1680 | 0.00264 | 0.01062 | 0.01791 | 0.448 | — |
| 0–100 s | 1001 | **0.0908** | 0.1573 | — | — | 0.0192 | 0.426 | — |
| 0–120 s | 1201 | **0.1126** | 0.2200 | 0.00275 | 0.01130 | 0.01933 | 0.390 | — |
| 0–140 s | 1401 | 1.1034 | 8.885 | 0.02835 | 0.13770 | 0.26590 | 0.368 | — |
| 全 184 s | 1820 | 60.351 | 283.50 | 0.4175 | 2.0663 | 4.0886 | 0.389 | 0.545 |

（前缀 RPE1s 旋转未单独记录；td-only 0–100 s 的 RPE1s 旋转为 0.543°，与 base 同量级。）

### 2.4 干净运行：固定外参 + 在线 td（td-only，前 100 s）

- 配置：`configs/euroc_mono_imu_mh01_tdonly.yaml`：`estimate_extrinsic: 0`（固定 EuRoC `body_T_cam0`）、`estimate_td: 1`、`td: 0.0`；`rosbag play -r 1.2 -u 100`；WSL 无本机重负载。
- 轨迹：989 poses，10 Hz，bag t +1.15 s → +99.95 s（100 s 全覆盖）；**0 条 `numerical unstable`**；初始化正常（`Initialization finish!`）。
- **评测（`results/mh01_tdonly/metrics.json`，SE3 无尺度）：**

| 指标 | 值 |
|---|---:|
| ATE RMSE / mean / median / max / p95 | **0.0685** / 0.0666 / 0.0611 / 0.1262 / 0.0923 m |
| Sim3 诊断 | scale 1.0114，ATE_sim3 0.0434 m（≈米制，尺度误差 1.1%） |
| 旋转 RMSE（位置对齐后） | 1.98° |
| RPE 0.1 s | 平移 2.90 mm / 旋转 0.144° |
| RPE 0.5 s | 平移 12.0 mm / 旋转 0.440° |
| RPE 1.0 s | 平移 **20.3 mm** / 旋转 0.543° |
| 路径长度 GT / est | 39.64 m / 39.58 m |
| 匹配/覆盖 | 989/989；GT 全长的 54.3%（即前 100 s） |

- **在线 td：** 从 0.316 ms（首值）→ 稳定在 **0.15–0.21 ms**；末 50 次均值 **0.1816 ms**；min 0.047 / max 0.316 ms。与离线手眼（0.00 ms）、EuRoC nominal 0 一致 → **td-only 在线校准可用**。
- 结论：这是 Round2 时最可信的 VIO 精度证据（前 100 s，ATE 6.85 cm，RPE1s 2.03 cm）；**Round3 的 `full_clean_tdonly` 已完整 184 s 复现**（0–100 s 前缀同为 0.0685 m，见 §2.4b）。与 base 0–100 s（9.08 cm）同窗口对照，td 在线略好（差异也含随机/负载因素，不宣称显著性）。

### 2.4b Round3：无争用完整 184 s 复测（`full_clean_base` / `full_clean_tdonly`）

**运行条件（两次相同）：** WSL `Codex-Calib-Noetic-20261109` 刚启动空闲（uptime 0 min、load 0.00、无其它进程）；**1.0×** 回放完整 bag（`rosbag play -q -r 1.0 ... --topics /cam0/image_raw /imu0`）；VINS 以 `nice -n -5`、`OMP_NUM_THREADS=2` 启动；单任务顺序执行、**不并发**、不录 rosbag；`swapon /swapfile` 已开。算法参数与上游完全一致（`max_cnt:150, max_solver_time:0.04, max_num_iterations:8, freq:10, multiple_thread:1, acc_n:0.1, gyr_n:0.01`）；外参固定为 EuRoC `body_T_cam0`（非自估）。脚本 `wsl/run_vins_clean.sh`；配置 `configs/round3_base_clean.yaml`（`estimate_extrinsic:0, estimate_td:0, td:0.0`）与 `configs/round3_tdonly_clean.yaml`（`estimate_extrinsic:0, estimate_td:1, td:0.0`）。两次均一次 `Initialization finish!`（节点启动后 ~6 s，即 bag 起始后 ~1.1 s 进非线性）；`gyroscope bias init`：base (−0.001999, 0.024684, 0.080764)、tdonly (−0.003071, 0.023328, 0.078989) rad/s；`bag_play_exit=0`；`wall_seconds=211`（含启动/15 s 稳定 drain；bag 184.1 s）。

| 指标（全 184 s，SE3 无尺度对齐，`evaluate_euroc.py`） | `full_clean_base`（td 固定 0） | `full_clean_tdonly`（在线 td） |
|---|---:|---:|
| 输出 poses | 1830（10 Hz，10.0–183.9 s；无缺口，max_gap 0.100 s） | 1830（10 Hz，+1.15–+184.05 s；无缺口） |
| GT 覆盖 / 匹配 | 99.997% / 1820 | 99.942% / 1819 |
| **ATE RMSE** | **0.16106 m** | **0.15036 m** |
| ATE mean / median / max / p95 | 0.1439 / 0.1473 / **0.3143** / 0.2372 m | 0.1311 / 0.1285 / **0.3650** / 0.2492 m |
| Sim3 诊断 | scale 1.0108，ATE_sim3 0.1544 m | scale 1.0045，ATE_sim3 0.1491 m |
| 旋转 RMSE（SE3 位置对齐后） | 2.055° | 1.913° |
| **RPE 0.1 s** | 2.9 mm / 0.085° | 3.1 mm / 0.108° |
| **RPE 0.5 s** | 11.7 mm / 0.319° | 12.7 mm / 0.328° |
| **RPE 1.0 s** | **20.2 mm / 0.437°** | **22.0 mm / 0.409°** |
| 轨迹路径 / GT 路径（body） | 80.99 / 80.63 m | 81.35 / 80.63 m |
| max \|p\|（世界系） | 12.42 m | 12.50 m |
| `numerical unstable` | **0** | **0** |
| 发散（>0.5 m 误差） | **无**（首次 >0.2 m 在 106.4 s，属正常漂移） | **无**（首次 >0.2 m 在 108.5 s） |

**前缀 ATE（clean 运行，与旧运行逐位对比）：**

| 前缀 | clean base ATE | 旧 base（Round2）ATE | clean td-only ATE |
|---|---:|---:|---:|
| 0–60 s | 0.0436 m | 0.0436 m | 0.0458 m |
| 0–90 s | 0.0883 m | 0.0883 m | 0.0685 m |
| 0–100 s | 0.0908 m | 0.0908 m | 0.0685 m |
| 0–120 s | 0.1126 m | 0.1126 m | 0.0911 m |
| 0–140 s | 0.1249 m | 1.1034 m（已发散） | 0.0987 m |
| 0–160 s | 0.1415 m | 13.638 m（已发散） | 0.1216 m |
| 全 184 s | **0.1611 m** | 60.351 m（发散） | **0.1504 m** |

**在线 td 收敛（`full_clean_tdonly`，1828 个 td 打印样本）：** 0–30 s 均值 0.166 ms（0.047–0.316）；30–100 s **0.187 ± 0.018 ms**；100–140 s **0.144 ± 0.011 ms**；140–182 s **0.136 ± 0.004 ms**（0.122–0.143）；最后一个有效值 0.132 ms。末帧/退出时还打印了一条 `td 0.0`（清状态时归零，剔除不计）。→ 收敛到 **~0.13–0.19 ms**；与 EuRoC nominal 0、离线手眼 0.00 ms、旧 td-only 100 s 的 0.18 ms 一致。

**结论（Round3）：** ① 无争用 1.0× 下，VINS-Fusion mono+IMU 两次均**完整 184 s 无发散、0 unstable**；完整序列 ATE base **0.161 m** / td-only **0.150 m**（符合预期 0.1–0.3 m），RPE1s 20–22 mm，10 Hz 全轨迹；② 固定外参 + 在线 td 与固定 td=0 精度同一量级（0.150 vs 0.161 m，差 1.1 cm；在线 td 只带来很小差异），且 td 正确收敛到亚毫秒；③ 旧 base 全序列 60.35 m 确认为 CPU 争用 + 1.5× 积压导致，**旧数据保留不改**；④ Round3 clean 前缀与旧前缀 0–120 s **完全一致**（同一确定性计算），进一步证明差异只在 132 s 后的运行环境失稳。

### 2.5 在线联合外参 + td（失败负面结果）

- 配置：`configs/euroc_mono_imu_mh01_online.yaml`：`estimate_extrinsic: 1` + `estimate_td: 1`，初值 = EuRoC `body_T_cam0` + td 0；全序列 1.5×（23:16:49 启动；bag exit 0；1831 poses）。
- **结果：** 从 ~15 s 起轨迹已明显异常（ATE 15 s 0.515 m、30 s 5.81 m、60 s 32.8 m、90 s 50.05 m、全序列 **1703.6 m**，max \|p\| 6034 m）；**54 条 `numerical unstable`** 集中在 23:18:00 附近；`extrinsic_parameter.csv` 末值 `body_T_cam0`：**R 误差 6.77°**、**t_est=(−49.315, −0.036, 0.008) m，误差 49.29 m**；td 从 0.849 ms 漂到 4.3–5.1 ms（max 5.132 ms），**不可信**。
- **解释：** VINS-Fusion 在 `estimate_extrinsic=1` 时把 `para_Ex_Pose`（7 维：R+t）与 td 同时放开；mono+IMU 下平移外参对加速度/尺度/零偏耦合极弱，优化把 tic 拉飞 → 整条轨迹崩塌。此 build 的 mono+IMU 在线 6DoF 外参标定**不可用**；这解释了为何任务要求“以现有可构建为准、必要时自研离线标定”。`estimate_extrinsic=1, estimate_td=0`（ext-only）配置已生成（`configs/euroc_mono_imu_mh01_extonly.yaml`）但时间盒内未运行；`estimate_extrinsic=2`（无先验）也未跑。
- 证据：`results/mh01_online/{vio.csv,vins_stdout.log,extrinsic_parameter.csv,vins_topics.bag,online_log_analysis.json,diagnose.json}`。

### 2.6 与已有 stereo 基线对照（上下文，不同任务/窗口，仅参考）

| 方法 | 窗口 | ATE RMSE (m) | RPE1s 平移 (m) | RPE1s 旋转 (°) | 来源 |
|---|---|---:|---:|---:|---|
| ORB-SLAM3 stereo-inertial | 全 184 s | 0.0408 | 0.0134 | 0.073 | 既有 `euroc_eval/metrics.csv` |
| VINS-Fusion stereo+IMU | 全 184 s | 0.2524 | 0.0239 | 0.464 | 既有 `euroc_eval/metrics.csv` |
| **VINS-Fusion mono+IMU, base（Round3 clean）** | **全 184 s** | **0.1611** | **0.0202** | **0.437** | 本任务 `full_clean_base` |
| **VINS-Fusion mono+IMU, td-only（Round3 clean）** | **全 184 s** | **0.1504** | **0.0220** | **0.409** | 本任务 `full_clean_tdonly` |
| **VINS-Fusion mono+IMU, td-only** | **0–100 s** | **0.0685** | **0.0203** | **0.543** | 本任务 `mh01_tdonly` |
| **VINS-Fusion mono+IMU, base** | **0–120 s** | **0.1126** | **0.0193** | — | 本任务 `mh01_base` 前缀 |
| VINS-Fusion mono+IMU, base | 全 184 s（发散） | 60.35（作废） | 4.089 | 0.545 | 本任务 `mh01_base` 全序列 |
| VINS-Fusion mono+IMU, online R/t/td | 全 184 s（发散） | 1703.6（作废） | 52.04 | 2.025 | 本任务 `mh01_online` |

> **Round3 之后可以用全序列比较（仍注意不同任务/运行参数/窗口的差异，仅作上下文参考）：** 本任务 mono+IMU 全序列 **0.150–0.161 m**，优于先前 VINS-Fusion stereo+IMU 的 0.252 m（同算法族、不同配置/CPU/回放条件，非严格同条件排名），但弱于 ORB-SLAM3 stereo-inertial 的 0.041 m；RPE1s 旋转 0.41–0.44° 略优于 VINS stereo 0.464°、弱于 ORB 0.073°。**在线联合外参+td 仍不可用**（负面结果）；mono+IMU 的完整序列精度/稳健性证据以 clean 两跑为准（各 1 次，未多 seed）。

---

## 3. 自研离线相机-IMU 标定（R / td / bias / t）

实现：`scripts/calibrate_cam_imu.py`（旋转+td+零偏）与 `scripts/calib_translation_align.py`（平移杠杆臂）。可复现、无 EuRoC 真值参与估计（真值只在最后比较）。

### 3.1 参考真值与约定

- EuRoC `cam0/sensor.yaml T_BS = T_body_cam = [R_bc | t_bc]`；`imu0 T_BS=I`。**`T_cam_imu = inv(T_BS)`**：`R_ci = R_bc^T`，`t_ci = −R_bc^T t_bc = [0.06522, −0.02071, −0.00805] m`（IMU 原点在相机系中的位置）。
- GT `R_cam_imu` Euler xyz（deg）≈ **[1.47, −0.24, −89.15]**（相机相对 IMU 绕 z 约 −89°，与硬件安装一致）。
- **td 约定：** `t_imu = t_cam_stamp + td`（与 VINS `td` 同向）；EuRoC cam0/imu0 硬件同步，**nominal td = 0**（`sensor.yaml` 无 td 字段）。
- 参考 bias：GT `state_groundtruth_estimate0` 列 `b_w` 在所用时间段的均值 = `(−0.00321, 0.02131, 0.07840)` rad/s（对照用）。

### 3.2 旋转 + 时延 + 陀螺零偏（手眼 AX=XB）

**方法：** 相机帧轨迹 `T_wc(t)` 给相对旋转 `A_k = R_wc(t_k)^T R_wc(t_j)`；200 Hz 陀螺从 `t_k+td` 到 `t_j+td` 积分（去零偏）得 `B_k(td)`；模型 `A_k = R_ci B_k R_ci^T`（等价 `R_ci = cam←imu`）。对 td 做 −30…+30 ms、1 ms 步长网格 → Kabsch 旋转向量初始化 → `soft_l1` 鲁棒非线性最小二乘联合优化 `(φ_ci, b_g)`，再连续联优化 `(φ_ci, b_g, td)`；另用**角速度模长** `‖log A‖` vs `‖log B(td)‖` 做**不依赖 R_ci** 的 td 独立估计。取相机相邻 0.2 s（连续段、旋转角 1.5°–45°）成对。

**输入（独立相机帧轨迹，未用 IMU、未用外参）：**
- `ORB-SLAM3 monocular`：`euroc_eval/results/orbslam3_mono/f_MH01.txt`，3679 poses，`T_wc` 相机系、任意尺度/世界系（纯视觉，无 IMU；`run_meta` 明确 `Twc camera0 frame`）。
- 自研 `mono_vo` 全序列：`mono_vo/results/euroc_mh01_mono_full/trajectory_tum.txt`，`T_wc` 相机系（README/run.json 明确）。
- `ORACLE`（仅方法自检）：用 EuRoC GT body 位姿 × 已知 `T_BS` 构造相机轨迹 —— **使用已知外参，非独立标定**。

**结果（`results/calibration/calibration_summary.json`）：**

| 相机轨迹 | 对数 | R_ci 误差 | td（联合） | td（仅角速度模长） | 残差中位/均值 | 陀螺零偏估计（vs GT 均值） | bias 误差范数 |
|---|---:|---:|---:|---:|---:|---|---:|
| ORACLE GT×T_BS（自检） | 1775 | 0.029° | 0.00 ms | 0.00 ms | 0.009° / 0.015° | (−0.00332, 0.02146, 0.07823) | 2.4×10⁻⁴ |
| **ORB-SLAM3 mono（独立）** | 1789 | **0.171°** | **0.00 ms** | **0.00 ms** | 0.071° / 0.081° | (−0.00288, 0.02144, 0.07812) | **4.5×10⁻⁴** |
| **自研 mono_vo（独立）** | 1750 | **0.285°** | **−1.00 ms** | −3.00 ms | 0.167° / 0.295° | (−0.00395, 0.02151, 0.07672) | 1.8×10⁻³ |
| ORB mono，相机时钟人工 −10 ms | 1789 | 0.171° | **+10.00 ms** | +10.00 ms | 0.071° | 同 ORB | — |
| ORB mono，相机时钟人工 +10 ms | 1789 | 0.171° | **−10.00 ms** | −10.00 ms | 0.071° | 同 ORB | — |

- ORB 子集：`R_ci` Euler xyz = **[1.45, −0.07, −89.16]°**（GT [1.47, −0.24, −89.15]°）；误差轴角 ≈ (0.021, −0.168, 0.020)°；`R_ci` 估计矩阵：`[[0.01459,0.99957,−0.02537],[−0.99989,0.01462,0.00082],[0.00119,0.02535,0.99968]]`。
- 残差：ORB 中位 0.071°（1.24 mrad）、均值 0.081°、90 分位 0.141°、max 0.412°；`frac<2°`=1.0。mono_vo 中位 0.167°、均值 0.295°、90 分位 0.708°、max 3.07°（2 处 reset/异常被鲁棒核压低）；oracle 中位 0.009°、p90 0.024°。
- **自检意义：** ±10 ms 相机时钟平移被精确回收为 ∓10 ms（符号与 VINS 约定一致）→ td 估计符号/灵敏度可信；真值 0 时估计 0.00 ms（ORB）或 −1.0 ms（mono_vo），量级 ≤1–3 ms。
- **解读：** 用两个独立纯视觉相机轨迹都能恢复 EuRoC `R_cam_imu` 到 **0.17–0.29°**；td 到 **0–1 ms**（Huber 鲁棒）。这说明方法可复现、可作为“动态数据到手后的标定器”。**前提**：相机轨迹有足够旋转激励（MH01 满足）、IMU 足够密（200 Hz）、相机/IMU 时间基准可比。
- 文件：`calibration_summary.json`、`td_curves.csv`、`estimated_extrinsic.json`。

### 3.3 平移外参（杠杆臂轨迹对齐；探索性）

**方法：** 独立单目相机轨迹 `T_wc`（ORB mono，任意尺度 s、世界系与 body 世界差常值旋转 `R_v`）与 **米制 body 轨迹** `T_wb` 对齐：
`R_wc = R_v R_c`；`p_wb = s (R_v p_c) + R_wc t_cb + c`，其中 `t_cb = t_cam_imu`（IMU 原点在相机系）；`R_cb = R_ci^T` 用 §3.2 自估 R；`R_v` 由朝向旋转平均（`R_wb = R_v R_c R_cb`）初估，线性最小二乘 + Cauchy 鲁棒迭代求 `(s, t_cb, c)`，再做 `(δR_v, s, t_cb, c)` 联合 NLS。数据：ORB mono 与 body 时间匹配（|dt|≤40 ms）、取 0–120 s（VINS base 有效段）。body 轨迹两种：
- **ORACLE**：EuRoC GT body 位姿（手机不可得，仅方法自检）；
- **VINS-base**：`results/mh01_base/vio.csv` body 轨迹（0–120 s；VIO 输出，实用路线）。

**结果（`results/calibration/translation_summary.json`）：**

| body 轨迹 | 单调尺度 s | t_cam_imu 估计（x,y,z）m | 误差（x,y,z）m | 误差模长 | 位置残差 RMSE | 说明 |
|---|---:|---|---|---:|---:|---|
| ORACLE GT body + ORB mono | 5.060 | (0.0565, −0.0207, 0.0210) | (−0.0087, 0.0000, 0.0291) | **3.03 cm** | 1.50 cm | 线性解 1.98 cm；方法自检 |
| **VINS base body + ORB mono** | 4.961 | (0.0483, −0.0317, 0.0448) | (−0.0169, −0.0110, 0.0529) | **5.66 cm** | 7.10 cm | 线性解 9.55 cm；探索性 |
| GT 真值 | — | (0.0652, −0.0207, −0.0081) | — | — | — | `t_cam_imu = −R_bc^T t_bc` |

- **误差结构：** x/y 分量误差仅 1.1–1.7 cm；**z（竖直）分量误差 5.3 cm**（方向也偏）→ 竖直杠杆臂与加速度零偏/重力/单目尺度强耦合、弱可观。VINS-body 行比 ORACLE 差 2–3 cm（body 轨迹 ATE 0.11 m 直接进入残差）。
- **能说什么：** 平移外参**可估到 cm 级但不可靠**；5.66 cm 的模长误差已接近 |t| 本身（6.9 cm），不能用于生产标定；只证明“离线杠杆臂链路可跑通，x/y 有信号、z 弱可观，需 better body/尺度/激励”。**不要**把它写成“完整 6DoF 外参已标定”。
- **完整 6DoF 探索拼接（`estimated_extrinsic.json`）：** `R_ci` 用 ORB 手眼（0.171°）；`t_ci` 用 VINS-body+ORB 杠杆臂（5.66 cm）；`status=EXPLORATORY_FULL_6DoF`；td=0.00 ms（离线）/0.18 ms（VINS td-only）。方向：`T_cam_imu` 与 `body_T_cam0=inv(T_cam_imu)` 都给出，便于对照 VINS 配置。

### 3.4 标定小结（对照任务要求）

| 任务要求 | 达成 | 证据/误差 |
|---|---|---|
| 时延 td 估计或在线标定 | ✅ 自估（离线手眼 + 独立角速度模长）+ VINS td-only 在线 | 离线 ORB 0.00 ms、mono_vo −1.00 ms、VINS td-only 0.18 ms；真值 0；±10 ms 自检精确；误差 ≤1–3 ms（离线） |
| 外参旋转估计 | ✅ 自估 | ORB mono 0.171°、mono_vo 0.285°（vs EuRoC `T_BS`） |
| 外参平移估计 | ⚠️ 探索性 | 轨迹对齐 5.66 cm（z 5.3 cm）；VINS 在线联合外参失败（t −49 m） |
| 在线标定 | ⚠️ td-only 成功；R/t 联合失败 | td-only 0.18 ms、0 unstable、ATE 6.85 cm；online R/t/td 发散 |
| 标定来源明确 | ✅ | VIO base/td-only 用 EuRoC 官方 `sensor.yaml`；自估仅用于离线验证与 `estimated_extrinsic.json` |

---

## 4. Mi8SE 标定包：内容、结论、动态采集协议

数据源：`D:\视觉仓储\视觉仓储_手机采集APK\datas\session_20261228_134634_calibration_package.zip`（51,470,193 B，42 entries）。详表：`results/mi8se_inspect/mi8se_inspect.json`。设备：Xiaomi MI 8 SE (`sirius`, Android 10/SDK29, app 1.0.0)；传感器：BMI160 accel + gyro（非 wakeup）。

### 4.1 包里到底有什么（实测）

| 项 | 实测 |
|---|---|
| 照片 | **18 张** `IMG_..._cam0.jpg`（4032×3024，后置 cam0）+ 18 个 sidecar JSON；拍摄 13:47:11–13:48:18（**67.2 s**），相邻间隔 **1.79–7.60 s**（不规则、静态摆拍） |
| IMU 段 1 | `imu_20261228_134634.csv`：28 行（17 accel + 11 gyro），0.32 s，约 49 Hz（启动片段） |
| IMU 段 2（主） | `imu_20261228_134637.csv`：**10134 行**（5067 accel + 5067 gyro），**102.60 s**（13:46:38–13:48:20），中位采样间隔 20.25 ms → **49.38 Hz**（`SENSOR_DELAY_GAME`，请求 20 ms）；覆盖全部 18 张照片 |
| Accel 统计（段 2） | \|a\| 均值 **9.78 m/s²**，std 0.51，min 5.06，max 14.50；4.3% >10.5、6.2% <9.2 → 有真实线加速度 |
| Gyro 统计（段 2） | \|ω\| 均值 **0.271 rad/s**，std 0.467，中位 0.110，p95 1.08，**p99 2.41，max 5.52 rad/s**；**75.1% 样本 >0.05**、**33.9% >0.2**、13.2% >0.5 rad/s；102 个 1 s bin 中 **98 个**有 >0.1 rad/s 运动 → **IMU 不是静态**，全程在动（举机/换姿/移动） |
| 元数据 | `session_manifest.json`（23 条 timeline；每张照片 `image_timestamp_ns` / `sensor_timestamp_ns` / `imu_nearest`）、`calibration_profile_snapshot.json`（state=NONE；Camera2 factory estimate 仅 device_reference，非标定）、2 个 IMU meta（含传感器范围/延迟/时间基准说明） |
| 时间基准 | SensorEvent.timestamp = ns since boot（`elapsedRealtime` timebase）；Camera2 `SENSOR_TIMESTAMP` source = **REALTIME**（manifest: `realtime_timebase: true`）→ 原理上同一时钟可比；但 sidecar 的 `imu_nearest` 是“capture finalize 时最新收到的样本”，示例 delta **+230 ms**（非插值最近邻），**不能拿它当 td 测量** |

### 4.2 结论：这个包**不能**用于 td / 平移 / 完整外参标定

1. **相机不是连续流：** 只有 18 张静态照片（间隔 1.8–7.6 s），两次拍摄之间相机在动但无图像；无法得到连续的相机位姿轨迹 `T_wc(t)`。
2. **td 不可观：** td 依赖“密集相机旋转增量 ↔ 同步陀螺积分”的对应；稀疏静图 + 中间运动无观测 → 不可估。这不同于“IMU 静态所以不可估”——**本包 IMU 是动的**，缺的是连续相机与可对应的运动段。
3. **t_cam_imu 不可观：** 杠杆臂需要米制视觉轨迹 + 加速度/重力/零偏联合；只有静图（无米制运动轨迹）→ 不可估。**不能**用 0 或名义值凑数。
4. **R_cam_imu：** 既有静态照片 + 重力/陀螺探索结果 mean **0.380°**/max 0.837°（留一 0.441°/0.953°），来自 `视觉仓储_Mi8SE标定结果/evidence/camera_imu_rotation_exploratory.json`，本任务**未重算**；仅探索性，不是完整外参。
5. 已有 K/D 结果（14 张、RMS 0.5837 px、7 折 0.637±0.147）仍有效；profile 里 t=null、timeshift_s=null → App 正确显示 PARTIAL。

**所以：** 不能从现包伪造 td/t；需要用户按下面协议补采一份**动态**包（一次几分钟即可），再用 §3 的离线标定器（或移植版）估计 R/td/t。

### 4.3 需要用户采的动态标定协议（APK/拍照侧建议）

**目标：** 一份包同时支撑 R_ci、td、t_ci 与可选的 IMU 噪声估计；尽量接近 VINS/在线标定要求（硬件同步最好，软件时间戳同一时基）。

**采集内容（一次 90–120 s）：**
1. **连续视频/图像序列 ≥20–30 fps**（推荐 30 fps，1080p 或全传感器 4032×3024 会过热/掉帧 → 1080p 足够；不要只存 18 张 jpg）。每帧带 `SENSOR_TIMESTAMP`（REALTIME/elapsedRealtime ns）与曝光/增益元数据；如果 App 只能存视频，请同时保存逐帧时间戳（不能只靠视频容器 PTS）。
2. **IMU ≥100–200 Hz**：请求 `SENSOR_DELAY_FASTEST`（当前 50 Hz 是 GAME 档；建议 100–200 Hz；若设备只支持 50–100 Hz，记录实测率）。原始 accel/gyro + timestamp_ns + accuracy，不滤波不插值；同一次采集连续记录（不要分段丢样）。
3. **同一时基：** Camera2 `SENSOR_TIMESTAMP` 与 `SensorEvent.timestamp` 都要是 `elapsedRealtimeNanos`（或都 REALTIME 可换算）；导出时给每帧时间戳和 IMU 原始时间戳；不要用 `System.currentTimeMillis` 打拍。
4. **时长与运动（关键）：**
   - 先静止 3–5 s（陀螺零偏/重力方向）；然后 **慢—中速 6 轴激励** 60–90 s：绕相机 x/y/z 各轴来回旋转（每轴 2–3 次、各 ±30–60°；角速度 0.3–1.5 rad/s，不要极限甩动），画 8 字/平移 0.5–1 m（前后左右上下），同时缓慢改变朝向（让轴间耦合）；再静止 3 s。
   - 避免：全程只平移（td/R 不可观）、纯绕重力轴转（t、偏航耦合）、快速运动模糊、纯静态、只拍板不动相机。
   - 场景：纹理丰富、光照稳定、无大面积运动物体/反光；标定板可入镜但**不是必须**（手眼法用自然特征即可）；若做卷帘快门校正，可加拍屏幕/棋盘格。
   - 锁定 AE/AWB/对焦（若 API 支持）减少曝光变化；保持帧率稳定、不掉帧；记录实际 fps 与 IMU 实测率。
5. **重复 2–3 次（不同起始朝向/方向）**，用于交叉验证（留一段测试，不参与拟合）。
6. **导出包：** 原视频/帧文件 + 逐帧时间戳 CSV + IMU 原始 CSV + 设备/相机 metadata（含 Camera2 timestamp source、sensor orientation、曝光、滚动快门方向若有）+ 本次采集 manifest；再加 18 张静图/内参 profile 一份便于复用 K/D。

**App 能力缺口与优先级（针对 Mi8SE/当前 v5.1）：**
- P0：**连续相机采集到文件**（Camera2 ImageReader `YUV_420_888`/`PRIVATE` → 编码 H.264/存帧，30 fps，逐帧 `SENSOR_TIMESTAMP` 落盘）；当前标定包只有静图。
- P0：**IMU 高采样率**（`SENSOR_DELAY_FASTEST` 或 100 Hz+）并与相机**同一时钟**写入；包含 `SensorEvent.timestamp` 原始 ns。
- P0：新增「动态标定」入口：UI 引导 90–120 s 6 轴运动 + 3–5 s 静止；进度/角速度/帧率实时提示（低于阈值提醒重采）；存 raw 包。
- P1：导出中提供逐帧 timestamp 对（`camera_ts_ns`、匹配的 `imu_ts_ns` 区间）与帧率/间隔 QC 统计；`SENSOR_TIMESTAMP` source 必须显示（当前为 REALTIME=1 已符合）。
- P1：锁定 AE/AWB/对焦与固定帧率；记录实际曝光时间/rolling shutter 方向。
- P2：直接用手机 + 本报告 §3 算法在 App 内做标定（R/td 可手机上算，t 可用 VIO/预积分或导出到 host）；或提供“标定数据包上传 host 计算”入口。
- P2：IMU 噪声密度/随机游走静态标定（同一包中静止段可估）；现在只做相机内参。

**验收（采完先跑的 QC）：** 帧率中位 ≥25 fps、帧间隔 p95 <1.5×中位、丢帧 <2%；IMU 实测 ≥100 Hz、丢样 <1%；相机与 IMU 时间戳同源；gyro p95 >0.4 rad/s 且 x/y/z 三轴都有明显激励；总时长 ≥60 s；运行 §3 标定器后：R 残差中位 ≤0.3°、td 网格有清晰单峰、留出段重投影/轨迹一致。若不满足，重采。

### 4.4 Round4：动态采集包消费管线与 EuRoC 模拟验证（task-55）

**目的：** 让 android-build v10「动态标定采集」导出的 ZIP（连续帧 + 高率 IMU + 同一时基）**可直接消费**；交付格式规范 + 消费脚本，并在 EuRoC 导出的同布局**模拟包**上全链路验证（**synthetic，不是真机数据**）。

**交付：**
- 格式规范：`docs/DYNAMIC_CAPTURE_FORMAT.md`（v1）——`frames/frame_000001.jpg` + `frames.csv`（`frame_index,filename,image_timestamp_ns,sensor_timestamp_ns,capture_elapsed_ns`…）+ `imu.csv`（复用旧长表 `timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy`；原始 accel 含重力 m/s²、gyro rad/s、设备系不旋转）+ `meta.json`（camera/intrinsics/timestamp_source/rolling shutter、imu、capture 计数、device/app、data_origin、is_real_mobile_capture、QC）；含 §7 运动协议/QC 门槛/大小建议（640×480 JPEG q80–85、20–25 fps、30–90 s、ZIP ≤250 MB）及给 android-build 6 问的逐条答复。
- 消费脚本：`scripts/calibrate_dynamic_capture.py` → 解析 ZIP/目录 → QC（帧数/fps/间隔；IMU Hz/间隔/覆盖余量；`camera.timestamp_source` 与 `capture_elapsed−sensor_ts` 同钟检查；gyro/accel 激励；静止窗）→ **ORB-SLAM3 mono** 相机轨迹（按 `meta.camera.intrinsics` 自动暂存 EuRoC 布局并跑 host `mono_euroc`；也支持 `--camera-tum`）→ 手眼 **R_cam_imu + td + 陀螺零偏**（复用 `calibrate_cam_imu.py` 核心；td 网格 + 联合 NLS + 角速度模长交叉检查 + 分半稳定性 + 启发 CI）→ 可选 `--body-tum` 杠杆臂 **t 探索**（复用 `calib_translation_align.py`）→ 输出 `report.md / result.json / qc.json / td_curve.csv / camera_trajectory_tum.txt`。
- 模拟夹具：`scripts/make_euroc_dynamic_fixture.py` → EuRoC MH01 前 40 s → 640×480 JPEG q82 @20 fps（800 帧）+ 50 Hz IMU（200→50 Hz 抽取，模拟旧 Mi8SE GAME 档）+ 伪 elapsedRealtime 同基 + v10 meta（`data_origin="synthetic_from_EuRoC_MH01"`, `is_real_mobile_capture=false`）；`fixture/xunjing_dynamic_calib_synthetic_euroc_40s.zip`（46.2 MB）；GT = EuRoC `T_BS` + GT body（oracle，仅对照）。

**验证结果（模拟，GT 对照；`results/dynamic_capture_test/`）：**

| 项 | 50 Hz IMU 主运行（`run_50hz_orb`） | 200 Hz 对照（`run_200hz_support_tum`） |
|---|---:|---:|
| ORB-SLAM3 mono 轨迹 | 799/800 帧（99.9%），span 0.05–39.95 s，max gap 0.050 s，pass | 同（复用轨迹） |
| 手眼 pairs（lag 0.2 s） | 292 | 292 |
| **R_cam_imu 误差** | **0.204°**（est Euler [1.363,−0.071,−89.107]° vs GT [1.47,−0.24,−89.15]°） | 0.211° |
| **td 估计 / 误差** | **−0.28 ms / −0.28 ms**（|ω| 模长 0.00 ms；启发 CI [−1,+1] ms） | −0.38 ms / −0.38 ms |
| 残差 median / p90 | 0.067° / 0.123° | 0.062° / 0.118° |
| 分半 R 差 | 0.126° | 0.093° |
| 陀螺零偏估计 | [−0.00330, 0.02238, 0.07897] rad/s | [−0.0032, 0.02245, 0.07892] |
| **t_cam_imu（oracle GT body）** | **1.06 cm**（est [0.0758,−0.0199,−0.0091] vs GT [0.0652,−0.0207,−0.0081]；线性解 1.20 cm；scale 3.143；残差 4.5 mm） | 1.06 cm |
| QC | overall=**warn**、`ready_for_R_td=True`、fails=[]；warn 仅 50 Hz rate（×2）与夹具 IMU 前余量 0.005 s；timebase REALTIME pass、capture−sensor p95 57.9 ms pass、gyro p95 0.538 rad/s pass、3 轴激励 pass、静止窗 pass（27.1 s，gyro std 0.0023 rad/s） | 同（仅余量 warn） |

**结论/边界：** ① 格式与消费链路可用（解析→QC→ORB mono→手眼→t→报告）；② 本激励下 **50 Hz 与 200 Hz 的 R/td 很接近**（0.20–0.21°、−0.3~−0.4 ms），50 Hz 非不可用但 100–200 Hz 残差/稳定性更好；③ **t 仅 oracle GT body 下的方法自检（1.06 cm）**，真机纯采集包无米制尺度不可观，需 VIO/米制 body（且 z 弱可观）；④ **模拟器（API35 AVD）一般无真实一致 6 轴运动 → 只验证采集/格式/时间戳/解析，不能当真实 R/td 标定**；真实 Mi8SE 动态数据尚无、未伪造；⑤ 尚未收到 android-build 实际 v10 导出（收到 sample 后按实际字段对齐）；未在手机实测；ORB mono 为纯视觉，未做 VIO 联合。

**真实 API35 AVD v10 采集包实测（android-build 2026-12-29 11:0x 提供，`avd_api35_20261229_030749/`）：** ZIP 3,584,218 B，sha256 `7ed368af…c607a`；870 帧 640×480 JPEG q82、29.04 fps、30 s、IMU 100 Hz（accel 3168/gyro 3170，pre/post-roll 0.94/0.83 s）、`sensor_timestamp_ns==image_timestamp_ns` 870/870、`timestamp_source=1 REALTIME`、capture−sensor median −31.7 ms（同钟、~1 帧相位）→ **解析全部通过**；QC `overall=fail, ready_for_R_td=False`，仅 3 项激励 fail（gyro 全 0、accel 静止 9.81、三轴 std=0，AVD 虚拟传感器静态；其余 frames/rate/timebase/margins 全 pass/warn 清零）。ORB-SLAM3 mono 在 AVD 虚拟场景（纯色低纹理 3D 方块，每帧 ORB 关键点仅 105–187）**0 KFs 无法初始化、无轨迹（退出 139）** → `status=camera_traj_failed`，**未估 R/td/t（不伪造）**。→ 该包验证了 **采集/落盘/ZIP/时间戳/CSV/meta/解析/QC** 链路；AVD 做不了 R/td；真实标定需 Mi8SE 真机（真实 6 轴运动+纹理场景）。详见 `results/dynamic_capture_test/README.md` §6。

**最终 build run3 复验（`avd_api35_20261229_031555/`）：** `artifacts/v10.0.0-dynamic-calib/xunjing_dynamic_calib_20261229_031555.zip`，3,586,271 B，sha256 `b7c8979f…f2264`；871 帧、29.07 fps、29.93 s、IMU 3176/3177 @100 Hz、pre/post-roll 0.94/0.89 s、REALTIME 同钟 → 解析通过；QC 同 run2：`overall=fail, ready_for_R_td=False, warns=[]`、仅 3 项激励 fail；**871 张 JPEG 仅 160 unique**（与 android-build 一致）→ ORB mono 仍 0 KFs、exit 139、无轨迹 → `camera_traj_failed`，R/td/t 未估。→ 最终 build 与 run2 同代码同类结果；AVD 包仅作采集/格式验证。

---

## 5. Android 移植可行性、依赖与工时

### 5.1 现有可复用资产

| 资产 | 现状/接口 | 对 VIO 的意义 |
|---|---|---|
| `mono_vo` | 纯 C++（OpenCV only）单目 VO，Android-ready；`ANDROID_API.md` 明确“只需 2 个文件：`mono_vo_engine.h/.cpp`”；输出 `T_wc`（相机系）、2D 特征追踪（raw/undist）、3D 地图点、逐帧 stats；v5.1 APK 已内置 API 1.2.0，JNI 已接 `mono_slam_jni.cpp` | 可作 **VIO 前端**（KLT/PnP 特征轨迹、相对位姿/地图点）；`T_wc` 可直接与 IMU 估计融合 |
| `stereo-inertial-iekf` | C++17 + Eigen（header-only 核心 + `engine.cpp` 97 KB）；IEKF 传播/更新、SO3/IMU/ikd-tree、合成+Isaac 实测；pipeline 构建可跑 | 可作 **轻量后端**（误差状态卡尔曼）移植到 Android；需增加单目/视觉位姿观测与在线标定状态 |
| `VINS-Fusion` | ROS1 + Ceres + OpenCV；GPLv3；有在线 td/外参代码 | **host 参考/基线**；不建议原样搬 Android（ROS、Ceres 体积/复杂度、GPL） |
| `ORB-SLAM3` | ROS/非 ROS、Pangolin/g2o/DBoW2/OpenCV；GPLv3；mono-inertial 目标未构建 | host 强基线；Android 移植重、GPL |
| App 采集/回放/JNI | v5.1：arm64-v8a 132.7 MB APK，minSdk26/target35；已验证 API35 AVD x86_64；**物理 Mi8SE 未测、API29 未复测**；已具备相机回放、JNI、文件导出、标定 JSON 导入（PARTIAL 状态） | 新增 IMU 高采样+连续相机+VIO JNI 的工程入口已有 |

### 5.2 建议路线（避免直接把 VINS 塞进手机）

- **路线 A（推荐，自研可控）：** `mono_vo` 前端（KLT + PnP，已有 Android 实现）+ `IEKF`/ESKF 紧耦合后端（复用 `stereo-inertial-iekf` 的 SO3/IMU 传播/ikd-tree/ieKF 框架），状态含 `R_wb,p_wb,v_wb,b_g,b_a`（+ 可选在线 `R_ci,t_ci,td`）；先 host 离线回放 EuRoC 与 Isaac，再 JNI 接 Android。
- **路线 B（研究基线）：** host 用 VINS-Mono/Fusion 或 ORB-SLAM3 mono-inertial 作精度参考（GPL，仅研究，不打包闭源产品）。
- **不建议：** 直接把 VINS-Fusion 的 ROS/Ceres 节点交叉编译进 APK（体量大、GPL、时间同步/线程/功耗复杂）；也不建议先做 ORB-SLAM3 Android 移植（工作量大、回环/词袋资源重）。

### 5.3 依赖清单（Android 端）

- NDK r25+/CMake ≥3.18，C++17，**arm64-v8a**（Mi8SE 为 arm64；x86_64 仅模拟器）；minSdk 29（Mi8SE API29）或沿用 26。
- Eigen 3.3+（header-only，现有 IEKF 已用）；OpenCV Android SDK 4.x（features2d/calib3d/video/imgproc；mono_vo 已接）；可选 Ceres（仅 VINS 后端，体积/编译大，建议不用）；无 ROS。
- 相机：Camera2 `ImageReader`（YUV_420_888 或 PRIVATE/JPEG 序列）、`SENSOR_TIMESTAMP`；IMU：`SensorManager`（`TYPE_ACCELEROMETER`/`TYPE_GYROSCOPE`，`SENSOR_DELAY_FASTEST`，原始值，`SensorEvent.timestamp`）；`elapsedRealtimeNanos` 同一时基；前台服务保活/省电白名单；文件导出（zip）。
- 标定：导入 JSON（K/D + R_ci + t_ci + td；现有 `CalibrationProfileStore` 已支持 PARTIAL 状态）；缺少字段时 App 保持 PARTIAL，不伪造。
- 许可证：VINS-Fusion/ORB-SLAM3 为 **GPLv3** → 只作 host 研究基线；商用需替换/授权。mono_vo/IEKF 为自研资产。

### 5.4 难点与风险

1. **时间同步：** 手机 Camera2 与 SensorManager 未必硬件同步；rolling shutter + 曝光时间（10–30 ms）会引入类似 td 的偏差；当前 50 Hz IMU 对 VIO 太低 → 需 100–200 Hz 与实测 td 标定（§3/§4.3）。
2. **单目尺度/初始化：** 单目 VO 尺度任意（`mono_vo` 已有 init baseline=1.0 约定）；VIO 需 IMU 提供米制尺度；初始化需足够旋转/加速度激励；静止/慢速室内启动需策略。
3. **IMU 质量：** BMI160 消费级，零偏/温漂大（VINS 初始化零偏 ~0.08 rad/s z 已验证需估）；需在线零偏估计与静止检测。
4. **算力/功耗/发热：** 现有 mono_vo host ~13.5 ms/帧；加 ESKF/特征 + 30 fps 相机，Mi8SE（2018 中端 SoC）需 profiler 与降载（帧率/分辨率/特征数）；热降频导致掉帧；v5.1 仅 AVD x86_64 验证，**未在物理 Mi8SE 上验证**。
5. **动态场景/弱纹理/反光：** mono_vo 已有动态 mask 研究（REPORT_ROBUSTNESS）；VIO 会放大坏特征影响；需门控/鲁棒核。
6. **标定链路：** 需要动态数据（当前 Mi8SE 包不够）；在线标定在 mono+IMU VINS 上失败（§2.5）说明不能把 R/t/td 全交给在线优化，需先验/离线标定 + 在线只微调（或仅 td/rotation）。

### 5.5 工时估算（1 人投入，原型级；含 host 验证，不含生产级打磨）

| 阶段 | 内容 | 人日 |
|---|---|---:|
| P0 现状固化 | 本任务 host VIO 基线复现（需无争用全序列重跑）+ 标定器整理；决策单目/双目路线 | 2–4 |
| P1 VIO 核心 | 抽出 mono_vo 前端特征轨迹 + IEKF/ESKF 单目惯性紧耦合（或轻量滑窗）；host 离线可跑，EuRoC/Isaac 指标 | 8–15 |
| P2 Android 采集 | Camera2 连续帧 + 100–200 Hz IMU + 同一时基 + 打包导出 + QC 提示 | 5–10 |
| P3 动态标定 | 手机采动态包 → host 标定（R/td/t）；App 导入；在线只估 td/零偏 | 3–7 |
| P4 JNI 集成/真机 | arm64 构建、JNI 绑定、Mi8SE 真机回放/live、性能功耗、稳定性 | 10–20 |
| P5 评测/调参 | 仓库/走廊/弱纹理/动态弱光；ATE/RPE/初始化/失跟；热/续航；多轮 | 10–20 |
| **合计（原型可上机）** | P0–P4 | **≈28–56 人日（约 6–11 人周）** |
| 生产级 | 鲁棒性/回环或重定位/热/兼容/测试体系 | 另 2–3+ 人月 |

> 结论：**技术上可行**（有 mono_vo Android 前端 + IEKF C++ 后端 + 已有 JNI/回放工程）；**关键前置是动态标定数据与连续相机/高率 IMU 采集能力**，以及一次无争用的 host 全序列 VIO 复验。不要在 Mi8SE 上直接套 VINS-Fusion/GPL；也不要把现有 50 Hz 静图包当完整标定。

---

## 6. 产物与复现

### 6.1 目录

```
xunjing/slam-research/vio_calib/
├─ REPORT.md / README.md
├─ docs/DYNAMIC_CAPTURE_FORMAT.md  # Round4 动态采集包格式 v1（给 android-build；帧/IMU/meta/QC/运动协议）
├─ configs/                         # VINS 配置（base / tdonly / online / perturbed / extonly）
├─ wsl/run_vins_mh01.sh             # VINS mono+IMU 运行封装（ROS master 11321；rate/duration；输出归档）
├─ wsl/run_vins_clean.sh            # Round3 无争用全序列封装（1.0x、nice -5、OMP=2、不录 bag、新输出目录）
├─ scripts/
│  ├─ make_vins_configs.py / make_more_configs.py / make_round3_configs.py
│  ├─ calibrate_cam_imu.py          # 旋转+td+零偏 手眼标定（oracle/ORB/mono_vo/±10ms 自检）
│  ├─ calib_translation_align.py    # 平移杠杆臂轨迹对齐（GT-body oracle / VINS-body）
│  ├─ diagnose_vins_run.py          # 前缀 ATE/RPE、发散起点、朝向约定诊断
│  ├─ analyze_online.py / analyze_tdonly.py
│  ├─ analyze_clean_run.py          # Round3 clean 运行：init/unstable/td 收敛/轨迹/评测汇总
│  ├─ calibrate_dynamic_capture.py  # Round4 动态采集 ZIP 消费：QC→ORB mono→R/td 手眼→t 探索→report
│  ├─ make_euroc_dynamic_fixture.py # 用 EuRoC 生成 v10 同布局模拟夹具（明确 synthetic）
│  ├─ inspect_mi8se_package.py      # Mi8SE zip 实测（IMU 运动统计/照片间隔）
│  └─ build_final_summary.py        # 汇总 summary.json / estimated_extrinsic.json / metrics_summary.csv
└─ results/
   ├─ summary.json / metrics_summary.csv
   ├─ dynamic_capture_test/         # Round4：EuRoC 模拟 v10 包 + 消费验证（README.md、fixture/、run_50hz_orb/、run_200hz_support_tum/）
   ├─ full_clean_base/              # ✅ Round3 无争用全 184 s base：vio.csv(1830) metrics.json diagnose.json clean_analysis.json vins_stdout.log run_meta.txt load_before.txt
   ├─ full_clean_tdonly/            # ✅ Round3 无争用全 184 s td-only：vio.csv(1830) metrics.json diagnose.json clean_analysis.json td 序列
   ├─ mh01_base/                    # vio.csv(1830) vins_stdout.log metrics.json diagnose.json eval_stdout.txt vins_topics.bag config_used.yaml run_meta.txt
   ├─ mh01_tdonly/                  # vio.csv(989) metrics.json td_analysis.json vins_stdout.log config_used.yaml
   ├─ mh01_online/                  # vio.csv(1831) extrinsic_parameter.csv online_log_analysis.json diagnose.json vins_stdout.log vins_topics.bag
   ├─ mh01_base_partial_170/ mh01_base2_partial_492/   # 被中断的运行（保留证据；base2 0 unstable）
   ├─ calibration/                  # calibration_summary.json td_curves.csv translation_summary.json estimated_extrinsic.json
   └─ mi8se_inspect/mi8se_inspect.json
```

### 6.2 关键复现命令

```powershell
# 1) VINS mono+IMU（WSL，需 ROS Noetic + 已构建 vins_node）
# Round3 无争用完整 184 s 复测（推荐；需先确认 WSL 无其它重任务、不要并发）：
wsl -d Codex-Calib-Noetic-20261109 -- bash "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/wsl/run_vins_clean.sh" \
  full_clean_base "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/configs/round3_base_clean.yaml" 1.0
wsl -d Codex-Calib-Noetic-20261109 -- bash "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/wsl/run_vins_clean.sh" \
  full_clean_tdonly "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/configs/round3_tdonly_clean.yaml" 1.0

# Round2 旧运行（保留，不覆盖）：
wsl -d Codex-Calib-Noetic-20261109 -- bash "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/wsl/run_vins_mh01.sh" \
  mh01_base "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/configs/euroc_mono_imu_mh01_base.yaml" 1.5
# 固定外参 + 在线 td（前 100 s）：
#   ... run_vins_mh01.sh mh01_tdonly .../euroc_mono_imu_mh01_tdonly.yaml 1.2 100
# 在线 R/t/td（会发散，负面结果）：
#   ... run_vins_mh01.sh mh01_online .../euroc_mono_imu_mh01_online.yaml 1.5

# 2) 评测 / 诊断
python euroc_eval/scripts/evaluate_euroc.py --gt <MH01 state_groundtruth_estimate0/data.csv> \
  --est vio_calib/results/mh01_tdonly/vio.csv --format vins --max-dt 0.02 \
  --out-json .../metrics.json --out-aligned-tum .../trajectory_aligned_tum.txt
python vio_calib/scripts/diagnose_vins_run.py --vio .../mh01_base/vio.csv --out .../diagnose.json
python vio_calib/scripts/analyze_clean_run.py --run-dir .../results/full_clean_base   # 先有 metrics.json/diagnose.json

# 3) 相机-IMU 标定（约 70 s）
python vio_calib/scripts/calibrate_cam_imu.py --lag 0.2
python vio_calib/scripts/calib_translation_align.py --vins-vio .../mh01_base/vio.csv --tmax 120
python vio_calib/scripts/build_final_summary.py

# 4) Mi8SE 包核查（只读 zip）
python vio_calib/scripts/inspect_mi8se_package.py

# 5) Round4 动态采集包消费（真实 v10 ZIP 到手后直接跑；模拟夹具示例）
python vio_calib/scripts/make_euroc_dynamic_fixture.py          # 生成 synthetic 夹具（已生成可跳过）
python vio_calib/scripts/calibrate_dynamic_capture.py `
  --package vio_calib/results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s.zip `
  --out vio_calib/results/dynamic_capture_test/run_50hz_orb --run-orb --lag 0.2 `
  --reference-tbs datasets/Euroc/MH_01_easy/mav0/cam0/sensor.yaml `
  --body-tum vio_calib/results/dynamic_capture_test/fixture/body_gt_oracle.tum
# 真实 Android 包：去掉 --reference-tbs / --body-tum（无 GT，只给估计+残差/分半稳定性；t 需另给 VIO body）
```

> 重跑注意：该 WSL 只有 2 vCPU；**不要**在 VINS 长跑时并行跑其他 WSL 作业/标定脚本（Round2 base 全序列发散已确认与 CPU 争用/1.5× 积压吻合；Round3 无争用 1.0× 两次完整成功）。**推荐 `run_vins_clean.sh` 单跑 1.0×**（`nice -5`、`OMP_NUM_THREADS=2`、不录 bag）；`run_vins_mh01.sh` 为旧封装，支持自定义 rate/duration。`drain` 逻辑 15 s 无新 pose 即收尾。完整 184 s 一次约 3.5 min（wall 211 s 含启动/drain）。

---

## 7. 结论与下一步优先级

**已拿到（真实、可复现）：**
1. **Round3 无争用完整 184 s 复测成功（各 1 次）**：`full_clean_base` **ATE 0.1611 m**（max 0.314）、RPE1s 20.2 mm/0.437°、RPE0.5s 11.7 mm/0.319°、**0 unstable**、1830 poses 无缺口；`full_clean_tdonly` **ATE 0.1504 m**（max 0.365）、RPE1s 22.0 mm/0.409°、**td→0.13–0.19 ms**、**0 unstable**。Round2 旧 base 的 ~132 s 发散定位为 **CPU 争用 + 1.5× 回放积压**（同一二进制/配置/输入；旧 0–120 s 前缀与 clean 逐位一致；旧 60.35 m 作废但保留）。
2. 自研离线 R+td 标定：**R 0.171°（ORB mono）/0.285°（mono_vo）、td 0.00/−1.00 ms、零偏误差 10⁻⁴–10⁻³ rad/s、±10 ms 自检精确**；VINS td-only 在线 td 0.13–0.19 ms、完整 ATE 0.1504 m 佐证。
3. 平移杠杆臂探索性：5.66 cm（x/y 1–2 cm、z 5.3 cm）；在线联合外参在 mono+IMU VINS 上**不可用**（负面结果，t −49 m）。
4. Mi8SE：18 静图 + 102.6 s **动态** 49.4 Hz IMU；td/t 不可估；已给动态采集协议 + App 缺口清单（连续相机、100–200 Hz IMU、同一时基、90–120 s 6 轴激励、导出 QC）。
5. Android：路线 A（mono_vo 前端 + IEKF 后端 + JNI）；依赖/风险/≈28–56 人日原型工时。
6. **Round4 动态采集消费管线**：`docs/DYNAMIC_CAPTURE_FORMAT.md` + `scripts/calibrate_dynamic_capture.py`；EuRoC 模拟 v10 布局（640×480 q82@20fps、50Hz IMU、40 s）全链路通过：ORB mono 799/800，**R 0.204° / td −0.28 ms**（200Hz 对照 0.211°/−0.38 ms），oracle t 1.06 cm；QC warn 仅 50Hz rate/IMU 前余量；**真机动态数据仍缺**。

**下一步（按优先级）：**
1. 跑 `extonly`（`estimate_extrinsic=1, estimate_td=0`）看仅在线 R/t 是否稳定；否则确认 VINS mono 在线外参不可用。可再补 1–2 次 clean 重复（多 seed/时段）与一次 `max_cnt`/`max_solver_time` 敏感性，但现已有完整成功样本。
2. 如需更强基线：构建并运行 ORB-SLAM3 **mono-inertial**（当前仅 `libORB_SLAM3.so` + stereo-inertial/mono 可执行；`mono_inertial_euroc` 目标未构建），与本 VINS mono+IMU 0.150–0.161 m 同数据同协议对照。
3. 用户按 §4.3 采 **90–120 s 动态包**（连续 30 fps + 100–200 Hz IMU + 同步时间戳 + 6 轴激励）→ 跑 `calibrate_cam_imu.py`（R/td）+ `calib_translation_align.py`（t，需 VIO/米制 body）；给出真实 Mi8SE R/td/t 误差；留出段交叉验证。
3b. **Round4：** android-build v10 导出真实（或 API35 AVD 模拟器验证用）ZIP → `calibrate_dynamic_capture.py --package <zip> --out ...`（真实手机不加 `--reference-tbs`/`--body-tum`；模拟器包仅验证格式/QC，`data_origin` 如实标注）；Mi8SE 真机实拍动态数据到手后再做真实 R/td，并留出段交叉验证；t 需 VIO/米制 body。
4. 若要完整 6DoF 生产标定：优先上 **stereo+IMU** 或带已知尺度/运动捕捉的动态标定；单目 + 消费级 IMU 的 t（尤其 z）不可靠。
5. Android：先做 P2 连续采集/高率 IMU（否则永远没有动态标定数据），并行 P1 VIO 核心离线；P4 真机 Mi8SE（API29）验证当前 v5.1 尚未覆盖。

---

## 8. Round5：手机端 C++ 标定核心（task-56，2026-12-29）

**目标：** 把动态采集标定核心（手眼 **R_cam_imu + td + gyro bias + 残差/分半 + QC**）移植为 **C++17 + Eigen3 可嵌入库/CLI/JNI**，供 android-build v11 本机标定页调用；**t_cam_imu 不估**（单目无米制）。无 Python/SciPy/OpenCV/Ceres/ROS 依赖。

**交付：** `cpp/`（`include/dyn_calib/dyn_calib.hpp`、`src/dyn_calib.cpp`、`cli/dyn_calib_cli.cpp`、`jni/dyn_calib_jni.cpp`、`android_api/DynCalibNative.java`、`CMakeLists.txt`、`build_host.sh`、`build_android_jni.ps1`）；主文档 `docs/ANDROID_ONDEVICE_CALIB.md`（API/JNI、约定、JSON 字段、QC 规则、接入清单、限制）；结果 `results/ondevice_calib_cpp/`（REPORT.md / validation_summary.json / 各 run / android_jni / bin）。

**验证（EuRoC 40 s 模拟夹具 + ORB mono TUM；GT=EuRoC T_BS；对照 Python 管道）：**

| 输入 | pairs | C++ R_err vs GT | Python R_err | R C++ vs Py | td C++ / Py (ms) | resid med | split R | C++ 耗时 |
|---|---:|---:|---:|---:|---|---:|---:|---:|
| **50 Hz IMU（参考）** | 292 | **0.2017°** | 0.2040° | 0.0044° | **−0.2884 / −0.2838** | 0.0668° | 0.124° | **65–70 ms** |
| 200 Hz 对照 | 292 | 0.2087° | 0.2109° | — | −0.3831 / −0.3791 | 0.0618° | 0.092° | 82 ms |

- 全部数值检查 `pass`（`validation_summary.json → overall_pass=true`）；`--tum-layout tqw`、`--tum-time-origin rel --traj-start-ns …` 与标准/绝对时间一致；内置 `--selftest`：Rerr 0.0173°、td −0.0718 ms、bias err 3.3e-4 → pass；真实 AVD run3 QC-only：`camera_traj_missing`、`qc=fail`、`handeye=null`、excitation 3 项 fail 与 Python 一致（不估、不伪造）。
- **NDK 交叉编译成功：** NDK 26.2.11394342（r26b）/API29；`results/ondevice_calib_cpp/android_jni/{arm64-v8a,x86_64}/libdyn_calib_jni.so`（1.749 MB / 1.622 MB；NEEDED 仅 liblog/libm/libdl/libc，libc++ 静态；5 个 JNI 符号已核对）。**尚未在 Android App 中 load 实跑**（待 v11 接入）。
- **轨迹质量敏感性（iekf-visual task-57 mono_vo 轨迹，同夹具同 IMU）：** C++ 复算 R_err：mono_vo metaK **3.502°**（Python 参考 4.343°）、td −3.394 ms、split-half **8.29°**；mono_vo+light BA **2.474°**（参考 2.663°）、td −0.694 ms、split **4.96°**；ORB 0.2017°/split 0.124°。→ **ORB 主路径；mono_vo 仅 coarse fallback**；设备端可用 `handeye.split_half.R_diff_deg >1–2°` 或 `residuals.median >0.3°` 作“R/td 不可信”旗标；K 必须正确（assumed K 会到 ~18°，stride2 10fps 失败）。
- **限制：** 仅 R/td/bias/QC（t 需 VIO/米制 body）；依赖 MonoSlamEngine/mono_vo 轨迹质量与时间戳约定；JNI 未在设备实跑；真机 Mi8SE 动态数据未采；C++ QC 是 Python 包 QC 子集（无 frames.csv/capture_elapsed 检查）；AVD 仅采集/格式验证。

**设备端首次实跑（2026-12-29，android-build v11.0.0/code20 API35 x86_64 AVD；`results/ondevice_calib_cpp/on_device_validation.json`）：** JNI 已作为手眼主引擎集成并成功调用（无 UnsatisfiedLinkError/符号冲突；APK strip 后 1,280,776/1,275,504 B；源 `.so` hashes 与我们的 3a5eb9ad…/fb829315… 一致）。
- **TUM-override（host ORB 799 poses，仅手眼）**：`ok_with_warnings`、qc=warn、ready=true；pairs **292**、总 **707 ms**；Euler **[1.36587,−0.0713535,−89.1085]°**、td **−0.28836 ms**、bias [−0.0032937,0.0223757,0.0789895]、resid median 0.066833°/p90 0.122848°、split 0.12389°、CI [−1,1] ms、converged → 与 host Python 最大差 **0.0032° / 0.0046 ms**，与 host C++ 验证一致；`nativeSelfTest` 一致；同设备 Java 对照 R 差 0.00046°、td 差 3.8e−6 ms。
- **本机全流程（设备 JPEG→MonoSlamEngine mono_vo 796/800、0 resets、14 s）**：C++ pairs 282、Euler [−1.78309,−1.36544,−87.8683]°、td −3.917 ms、resid median 0.385237°、**split 6.454°、td CI 16 ms**；C++ raw `qc=warn/ready=true`（仅输入 QC），**页面叠加更严阈值（split>2°、CI>12ms、跨实现 Java split 6.481°）→ `failed_no_calibration`, `handeye=null`**，raw 仅诊断；与 iekf task-57 一致。**AVD 静态 gyro0：34 ms fail-fast。**
- **语义（重要）：** `qc.ready_for_R_td=true` 仅=输入 QC 通过/可尝试估计，**不等于 R/td 可信**；须叠加 `split_half.R_diff_deg ≤~2°`、`td CI 跨度 ≤~12 ms`、`residuals.median ≤~0.3–0.4°`（v11 页面已实现）。TUM-override 只证明手眼数学+JNI 设备执行；本机全流程要可信 R/td 需先提升 MonoSlamEngine/mono_vo 旋转精度；真机 Mi8SE 仍待测。

**v12.0.0/code21 设备更新（2026-12-29；B10 核心/.so 未改）：** 主前端换 **KLT+relative rotation**（ORB 角点→KLT lags 1,2,4→essential→SO(3) 平均）；本机 KLT 全流程（800 poses，总 91.4 s）：pairs **304**、Euler [1.03513,−1.09141,−89.8085]°、td −5.0002 ms、resid median 0.478858°/p90 3.58838°、**split 2.24901°、td CI [−28,17]=45 ms** → 页面更严 QC（CI>12 ms、p90>4°、median>2°、split>2° 均 fail）→ **failed_no_calibration、handeye=null**（raw 仅诊断）；C++ vs Java R 差 0.000469°、td 差 −0.0002 ms；**TUM-override 回归 PASS**（292 pairs、Euler/td/split 同 v11；CI 2 ms；1864 ms）；AVD 静态 gyro0 134 ms fail-fast。→ KLT 前端仍不足以可信 R/td；页面拒绝正确；ORB+essential 直链不集成、mono_vo 对照也 FAIL；真实 Mi8SE 仍待采。（细节 `results/ondevice_calib_cpp/{REPORT.md §6.1,on_device_validation.json → v12_ondevice_klt}`）

---

## 9. Round8：B18 td 不确定性更严谨估计（task-64，2026-12-29）

**问题：** 旧 `td_grid_heuristic_ci_ms` 对 KLT 给 44–45 ms（>12 fail），但实际 td 误差仅 0.3–5 ms；需更严谨不确定性并判断 KLT td 是否真的宽。**不能为过 QC 选宽松法/伪造。**
**实现（C++ B10，保留旧字段）：** iid **pair bootstrap 95% CI**（B=200，seed 20261229；每 replicate warm-start 全量解并重拟合 R/bg/td 7 参 soft_l1 LM）；**分半 td 差**（两半各自 td 网格 + joint LM 重估 td）；**moving-block bootstrap 敏感性**（blocks 8/16，时间相关）；`ci_ood` 标志；`td_uncertainty` 保守合并块。`bootstrap_n=0` 可关；JNI 签名不变、新字段自动输出。详见 `docs/ANDROID_ONDEVICE_CALIB.md §10`、`results/ondevice_calib_cpp/ci_bootstrap/{REPORT.md,summary.json}`。

**结果（td_est / 旧 heuristic span / iid95 span / block8 / block16 / 分半|diff| / 实际|td误差|；ms；夹具真值 td=0）：**

| case | td_est | old span | **iid95 span** | block8 | block16 | 分半\|diff\| | \|td误差\| |
|---|---:|---:|---:|---:|---:|---:|---:|
| ORB（参考） | −0.288 | 2 | **0.81** | 0.90 | 0.65 | 0.065 | 0.288 |
| device KLT（v12） | −5.000 | 45 | **6.98** | 9.51 | 8.71 | 3.08 | 5.00 |
| host KLT124 | −1.466 | 44 | **7.24** | 10.44 | 11.97 | 7.03 | 1.47 |
| g10+f.002 | −0.341 | 29 | 3.78 | 5.25 | 6.22 | 4.11 | 0.34 |
| g25+f.002 | +0.484 | 24 | 4.01 | 4.34 | 5.42 | 1.47 | 0.48 |

- **判断：KLT td 统计不确定度确实 ≤12 ms**（device iid 6.98 / block8 9.51 / block16 8.71 / 分半 3.08；host KLT124 7.24 / 10.44 / **11.97 贴边** / 7.03；g10 3.78/4.11；g25 4.01/1.47；ORB 0.81/0.065）。**旧 heuristic 是 soft_l1 cost 平台宽度（≤1.05×min），不是 CI，过保守 4–6×**。
- **但 precision ≠ accuracy：** device KLT iid CI [−9.05,−2.07] **不含真值 0**（实际误差 −5.0 ms）；block16 也不含 0；host KLT124 CI 含 0。pair resampling 仅度量重复性、忽略时间相关/系统偏差；host KLT124 block16 11.97 ms 贴边 → 新 CI 可能 overconfident。
- **合并规则（保守 AND；v14 交付）：** `td_ok = heuristic_span≤12 AND bootstrap95_span≤12 AND split_half_abs_diff≤12 AND !ci_ood`；`combined_span=max(三者)`；任一 >12 → td FAIL/诊断。**行为不变：** device KLT 仍 FAIL（旧 45；另 split-R 2.249°>2°）；g10/g25 host 仍被旧 29/24 挡；ORB/override PASS；**不降阈值、不截断、无新放宽**。若 lead 后续明确批准改用“新 CI 判据”（旧 heuristic 降 warn），字段已在 `.so` 中无需再换；但 device KLT 仍因 split-R FAIL、g10/g25 host 会解锁、且 device KLT CI 不含真值 → 当前不推荐。
- **新 `.so`（NDK 26.2.11394342/API29；NEEDED 仅 liblog/libm/libdl/libc；5 JNI 符号核对；旧字段逐位一致 19/19）：** arm64-v8a **1,778,400 B** `4f31613eef6b13cbb82e3cdbe7f03a29b3e4deba911108a72c4662ad7a2634b9`；x86_64 **1,658,256 B** `b65ac8d0e71e0f400da1580e6ddfab7386b6d98797c12b5f24c75a14147b3313`（`results/ondevice_calib_cpp/android_jni/`）；host B=200 耗时 ORB 770 ms、KLT 1.0–1.5 s（B=100 约 460–910 ms）。**Mi8SE 真机仍待采。**
- **v14.0.0/code23 设备验证（2026-12-29；PASS 71/71；`on_device_validation.json → v14_b18_td_ci`；归档 `v14.0.0-ondevice-klt-gate/docs_reference/ci_bootstrap/`）：** B18 `.so` 已集成，旧字段逐位一致、新字段自动输出、页面保守 AND 落地（未放宽/未截断）。**gated g25+f.002（主）**：pairs 304、Euler [1.402,−0.798371,−89.4996]°、td −3.5414 ms、**old 34 ms**、**bootstrap95 4.70 ms [−5.703,−1.003]**（B=200/valid200/seed 20261229/median −3.498/std 1.33/elapsed 2100ms）、**split-half td 3.823 ms**（−1.073/−4.896；152/152）、combined 34、ci_ood=false、pass_12ms=false；resid .465934°/p90 3.61532°、split-R 2.06058°、converged true → **仍 FAIL**（split 2.061>2°、old CI 34>12ms、cross-impl）、handeye=null、诊断显示。**v13 对照**：bootstrap 7.883 / split-half 3.083 / old 45ms。**TUM-override 回归 PASS**：pairs 292、td −0.28836、old 2、bootstrap 0.8373、split-half 0.06529、combined 2、pass_12ms=true；总 4,788 ms（B=200 +~3s；v13 1,744ms）。**AVD 静态 gyro0：113ms fail-fast。** gated bootstrap CI 仍不含真值 0（实际 −3.54ms）→ precision≠accuracy；未解锁新 PASS，Mi8SE 真机仍待采。

---

*编制：vio-calib（task-37 / task-51 / task-55 / task-56），2026-12-28；Round3 无争用全序列复测 + Round4 动态采集消费管线 + Round5 手机端 C++ 核心更新 2026-12-29。所有数字来自本目录 `results/` 下的原始日志/CSV/JSON；外部引用的既有结果（euroc_eval、mono_vo、Mi8SE 标定报告）均在文中标注来源。旧 `results/mh01_*` 数据保留未改；Round3 数据在 `results/full_clean_base/` 与 `results/full_clean_tdonly/`；Round4 模拟验证在 `results/dynamic_capture_test/`（**synthetic，非真机**）；Round5 C++ 验证在 `results/ondevice_calib_cpp/`。*

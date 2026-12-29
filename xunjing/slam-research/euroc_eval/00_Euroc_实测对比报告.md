# EuRoC MH_01_easy 实测对比报告
### ORB-SLAM3 stereo-inertial vs VINS-Fusion stereo+IMU —— 真实数据、真实编译、真实运行、统一评测

- **报告版本：v2.0（final，task-6 + task-8 / euroc-eval）**
- 生成时间：2026-12-28 10:20（Asia/Shanghai）；实验运行时间：2026-12-27 23:08 – 2026-12-28 00:00
- 工作区：`D:\视觉仓储\xunjing\slam-research\euroc_eval`（数据：`..\datasets\Euroc`）
- 数据集：**EuRoC MAV `MH_01_easy`**（ASL 格式，公开真实数据）；序列 184.05 s（相机/IMU），GT 覆盖 181.905 s
- 运行环境：Windows 11 主机（i9-14900KF / 32 GB）+ WSL2 `Codex-Calib-Noetic-20261109`（Ubuntu 20.04.5，2 vCPU / 1.9 GiB RAM / 本任务加 5 GiB swap）

> **修订说明（v1.0 → v2.0）**
> v1.0（23:44）只完成了 VINS-Fusion 实跑；当时 **ORB-SLAM3 仅编到 18/28 TU、未运行、无轨迹/无 ATE**，报告据此声明"ORB 不参与对比"。
> task-8 已从 18/28 续编成功（`make -j1`，exit 0），并真实运行 MH_01_easy stereo-inertial（exit 0，3678 帧位姿）；本 v2.0 用真实 ORB 数值替换 v1 的"未运行"状态，新增两基线对比、公共时间窗对照与结论。**数据与 VINS-Fusion 的数字与 v1 完全一致（未重跑、未改动）**；v1 中所有"ORB 未运行/不参与对比"的表述对 v2 已失效，以本报告为准。原 `results/orbslam3/BUILD_INCOMPLETE.md` 已由 `ORB_BUILD_AND_RUN.md` 取代。
>
> **关联交付（task-16，2026-12-28，不改本报告数值）**：同库 ORB-SLAM3 **纯单目无 IMU**（`mono_euroc`）基线另见 [01_ORB-SLAM3_Mono_基线实测报告.md](01_ORB-SLAM3_Mono_基线实测报告.md)、`metrics_mono.json`/`metrics_mono.csv`、`results/orbslam3_mono/`。该单目基线采用 **Sim3 对齐**、配置为 cam0 仅 600×350/1000 特征、无 IMU、无 reset；其 headline ATE 0.15451 m（Sim3）与 stereo-inertial 的 0.04076 m（SE3）对齐口径不同，不能直接混比（同 Sim3 口径：0.15451 vs 0.02076 m）。本报告 §0/§7 的 stereo-inertial 与 VINS 数值不变。

> **诚实性声明**
> 1. 本报告 ORB-SLAM3 与 VINS-Fusion 的每个数字，均来自本机实际编译出的二进制对真实 EuRoC MH_01_easy 的运行输出与官方真值；原始轨迹（`f_MH01.txt`、`vio.csv`）保留，评测只做时间匹配与全局对齐，无手填、无合成、无挑选。
> 2. 每方法仅 **1 次运行**、单序列（MH01_easy）、上游默认参数、未调参；没有误差棒/重复性统计，不能把结论外推为"ORB 全面优于 VINS"。不同 harness（见 §8）使 wall time 不能直接当效率对比。
> 3. 两方法都只产生**稀疏**特征地图/滑窗 VIO；**没有稠密重建/网格/占据栅格**；自研 SGBM→IESKF 的 EuRoC 实测不在本报告范围。详见 §9。

---

## 0. 结论摘要（TL;DR）

| 方法（真实运行） | 状态 | **ATE RMSE (SE3, m)** | mean / max (m) | 旋转 RMSE | RPE 1 s 平移 / 旋转 | GT 时长覆盖率 | 位姿 输出/匹配 | wall | 发散 |
|---|---|---:|---|---:|---|---:|---|---:|---|
| **ORB-SLAM3** stereo-inertial（`4452a3c`，`EuRoC.yaml`，离线快进，viewer off） | ✅ completed_ok，exit 0 | **0.04076** | 0.03805 / 0.08490 | **1.209°** | **13.37 mm / 0.0726°** | **99.97%** | 3678 / 3638 | 244.93 s | 否 |
| **VINS-Fusion** stereo+IMU（`be55a93`，默认 EuRoC 配置，未开回环） | ✅ completed_ok，轨迹完整；shutdown-only abort | **0.25239** | 0.24052 / 0.37530 | 2.096° | 23.94 mm / 0.4639° | 99.94% | 1831 / 1819 | 225.38 s | 否 |

**公平对照（公共时间窗 181.80 s，各自重新 SE3 对齐）**：ORB-SLAM3 **0.04076 m**（3637 匹配）；VINS-Fusion **0.25239 m**（1819 匹配，其匹配段即公共窗）。

**主要结论（限定于本次单序列单次实测）**
- ORB-SLAM3 在 MH_01_easy 上 ATE RMSE 为 **4.08 cm**，VINS-Fusion 为 **25.24 cm**；VINS/ORB 的 RMSE 比值 **6.19×**、差值 **0.2116 m**。两者均全程有效、无发散（`diverged_flag=false`）。
- ORB 的旋转与局部一致性也更好：旋转 RMSE 1.209° vs 2.096°；RPE 1 s 旋转 0.073° vs 0.464°、平移 13.4 mm vs 23.9 mm。
- VINS 的误差主要来自**尺度偏小约 4.7% + 小系统姿态偏差**：Sim3 对齐（含尺度）后 ATE 从 0.252 m 降到 **0.163 m**（尺度 1.0468），对齐后路径长比 GT 短 3.42%；ORB 的 Sim3 尺度仅 1.0082、Sim3 ATE 0.02076 m，路径长仅 +0.48%。这与 VINS 采用上游默认、较宽松的 IMU 噪声参数（`acc_n:0.1, gyr_n:0.01`）、未调参、未开回环/位姿图相符（**相关性解释，非消融实验结论**）。
- **构建/运行真实结果**：ORB-SLAM3 在 task-6 停在 18/28 TU（时间盒，无 error），task-8 启用 `/swapfile` 后用 `make -j1` 续编成功（exit 0，389 s，28 库 TU + 1 示例 TU，产出 `libORB_SLAM3.so` 与 `stereo_inertial_euroc`），随后运行 MH01（exit 0，244.93 s，3678 帧位姿 / 127 KFs / 1 map）；VINS-Fusion 编译 exit 0，运行 1831 位姿，bag 播放 exit 0，收尾 SIGINT 后 `vins_node` exit 134（上游 `sync_thread` 未 join 的 shutdown-only 问题，轨迹已全部写出）。
- 两条基线均为稀疏方法；无稠密重建。本次没有运行自研 SGBM→IESKF 的 EuRoC 数据（task-5 另做 Isaac 数据）。

---

## 1. 交付物索引

| 类别 | 文件 |
|---|---|
| 主报告 | `00_Euroc_实测对比报告.md`（本 v2.0） |
| 单目基线报告（task-16） | `01_ORB-SLAM3_Mono_基线实测报告.md`；`metrics_mono.json`、`metrics_mono.csv`；`results/orbslam3_mono/*`（`mono_euroc`，cam0 only/无 IMU、600×350、Sim3 对齐；**非自研 mono_vo**） |
| 统一指标 | `metrics.json`（含 `comparison`、`overlap_eval`）、`metrics.csv` |
| 对比图 | `results/eval_compare_mh01.png`、`results/eval_compare_mh01.svg`（GT vs ORB vs VINS XY + 位置误差-时间） |
| ORB-SLAM3 结果 | `results/orbslam3/{f_MH01.txt, kf_MH01.txt, eval.json, run_meta.json, orbslam3_mh01_aligned_tum.txt, overlap_aligned_tum.txt, EuRoC_upstream.yaml, ORB_BUILD_AND_RUN.md}` |
| VINS-Fusion 结果 | `results/vins_fusion/{vio.csv, eval.json, run_meta.json, vins_mh01_aligned_tum.txt, overlap_aligned_tum.txt, vins_mh01_eval.svg, vins_euroc_stereo_imu_mh01.yaml, cam0_mei.yaml, cam1_mei.yaml}` |
| 数据证据 | `../datasets/Euroc/MH_01_easy.verify.json`、`MH_01_easy.fetch_manifest.json`、`logs/verify_dataset.log`、`logs/fetch_mh01.log`、`logs/network_probe.txt`、`logs/bag_sha256.txt`、`logs/make_bag.log` |
| 构建状态/补丁 | `results/build_summary.json`、`patches/vins_fusion_opencv4.patch`、`patches/orbslam3_opencv42_fastmode.patch` |
| ORB 构建/运行日志 | `logs/build_orbslam3.log`（task-6 至 18/28）、`logs/build_orbslam3_resume.log`（task-8 续编）、`logs/build_orbslam3_thirdparty.log`、`logs/run_orbslam3.log`、`logs/run_orbslam3_time.log`、`logs/run_orbslam3_console.log`、`logs/eval_orbslam3.log` |
| VINS 构建/运行日志 | `logs/build_vins.log`、`logs/run_vins_node.log`、`logs/run_vins_bagplay.log`、`logs/run_vins_console.log`、`logs/run_vins_config.diff`、`logs/eval_vins.log` |
| 评测/自检 | `logs/evaluator_selftest.log`、`logs/finalize_metrics.log`、`logs/plot_compare_eval.log`、`logs/environment_wsl.txt` |
| 复现脚本 | `scripts/{evaluate_euroc.py, finalize_metrics.py, selftest_evaluator.py, plot_compare_eval.py, fetch_mh01.py, remote_zip.py, verify_dataset.py}`、`scripts/wsl/{01_build_vins.sh, 04_run_vins.sh, 05_run_orbslam3.sh, 06_resume_orbslam3_build.sh, make_euroc_bag.py, …}` |

WSL 原生路径（非 workspace 交付物）：源码 `/root/slam_ws/src/{VINS-Fusion,ORB_SLAM3,Pangolin}`；VINS 可执行 `/root/slam_ws/devel/lib/vins/vins_node`；ORB 可执行 `/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/stereo_inertial_euroc`；`/root/euroc_eval`、`/root/euroc_data` 分别链接到本目录与 `datasets/Euroc`。

---

## 2. 数据获取与验证（真实 EuRoC MH_01_easy）

- **来源与网络**：官方 ETH ASL 直链（`robotics.ethz.ch/.../MH_01_easy.zip/.bag`）在本网络 25 s 超时、research-collection 15 s 超时；ASL 页面可访问但无直链。实际改用 HuggingFace 第三方镜像 `GlowBond/EuRoC_MAV_Dataset` 的 `machine_hall.zip`（12.68 GB），自写 `remote_zip.py` 用 HTTP Range 读取 zip64 中央目录，仅拉取条目 `machine_hall/MH_01_easy/MH_01_easy.zip`（32 线程×2 MiB，约 9.5 MB/s，165.5 s；inflate 10.65 s；解压 17.44 s）。证据：`logs/network_probe.txt`、`logs/fetch_mh01.log`。
- **完整校验链**：外层条目 CRC32 `a1c54dd7`、解压长度 1,571,292,346 B 与 inflate 输出一致 → 内层 `MH_01_easy.zip` SHA256 **`5f4ecbc563e7bf04950efab76fc3b14e126d4c91a1dd1134c33124fe18a4bfc6`**、`zipfile.testzip()` 返回 None（7384 条目）→ 解压 `datasets/Euroc/MH_01_easy/mav0` → `verify_dataset.py` 全量检查 `all_critical_checks_passed=true`（`../datasets/Euroc/MH_01_easy.verify.json`）。
- **数据事实**：

| 流 | 数量 | 时间/采样 |
|---|---:|---|
| cam0 / cam1 | 各 3,682 PNG + CSV 3,682 行 | 1403636579.7636 → 1403636763.8136（184.050 s），中位 Δt 50.000 ms（20 Hz）；**左右时间戳 3682/3682 完全相等**；全部 752×480、8-bit 灰度，CSV↔PNG 一一对应、严格递增 |
| imu0 | 36,820 行（7 列） | 1403636579.7586 → 1403636763.8536（184.095 s），mean Δt 5.000000 ms → **200.00 Hz**，严格递增 |
| GT（state_groundtruth_estimate0） | 36,382 行（17 列） | 1403636580.8386 → 1403636762.7436（**181.905 s**），严格递增；四元数模长 0.99999922–1.00006754；body 系 `p_RS_R,q_RS(wxyz)` |
| PNG 全量头扫描 | 7,364 个 | 全部 `752x480,bit8,ct0`，坏签名 0；抽样 8 帧全解码为 (480,752) uint8，非零比例 1.0 |

- **时间对齐要点**：GT 首样本比 cam0 首帧晚 **+1.075 s**、末样本比 cam0 末帧早 **−1.070 s**（GT 仅覆盖 181.905 s）。所以两基线的首/尾位姿会有若干条落在 GT 窗口之外而不参与 ATE：ORB 40 条（18 早 + 22 晚），VINS 12 条（1 早 + 11 晚）；"覆盖率"以 GT 时长为分母。
- **工程插曲（如实）**：首次下载因 Windows `os.open/os.write` 默认文本模式把 `0x0A` 扩成 `0x0D 0x0A`（多 1173 B、deflate 损坏）；该次产物已删除，未用于任何结果；下载器加 `os.O_BINARY` 后重下并通过上述全部校验。
- **ROS1 bag**（VINS 输入）：由 `make_euroc_bag.py` 从 mav0 生成，`/cam0/image_raw` 3682 + `/cam1/image_raw` 3682 + `/imu0` 36820 = **44,184 msgs**，duration **184.05 s**，2,673,513,711 B（2.5 GB）；`rosbag info` 正常；SHA256 **`54a6561b8e9f06c3f6469f7560d54e7961ff0f8d31afb6be1484036f8ccd083c`**；存放于 `datasets/Euroc/MH_01_easy_ros1.bag`。证据：`logs/make_bag.log`、`logs/bag_sha256.txt`。

---

## 3. 环境与版本

| 项 | 值 |
|---|---|
| 宿主 / WSL | Windows 11 10.0.26300，i9-14900KF（24C/32T，32 GB）；WSL2 `Codex-Calib-Noetic-20261109`，Ubuntu 20.04.5，内核 6.18.33.2-microsoft-standard-WSL2，**2 vCPU / 1.9 GiB RAM** + 本任务 `/swapfile` 5 GiB |
| 工具链 | g++ 9.4.0；cmake 3.16.3；OpenCV **4.2.0**；Eigen 3.3.7-2；Ceres 1.14.0-4ubuntu1.1；Boost 1.71；ROS Noetic |
| Python | Windows bundled Python 3.12.14 + numpy 2.3.5（评测）；WSL Python 3.8.10（ROS bag） |
| ORB-SLAM3 | `UZ-SLAMLab/ORB_SLAM3` @ **`4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4`**（2022-02-10） |
| VINS-Fusion | `HKUST-Aerial-Robotics/VINS-Fusion` @ **`be55a937a57436548ddfb1bd324bc1e9a9e828e0`**（2021-07-26） |
| Pangolin | v0.6 @ **`dd801d244db3a8e27b7fe8020cd751404aa818fd`**，源码构建并安装 `/usr/local` |

证据：`logs/environment_wsl.txt`、`logs/prep_orbslam3.log`。

---

## 4. 构建与适配记录

### 4.1 VINS-Fusion（成功，exit 0）

- **上游 OpenCV4 适配**（`patches/vins_fusion_opencv4.patch`，仅构建/可视化，不改算法）：`camera_models` 删除仅校准用的 `Calibrations` 目标及 `Chessboard.cc`/`CameraCalibration.cc`（使用移除的 OpenCV3 C 常量）；`vins_estimator` 去掉 KITTI 专用 `kitti_odom_test`/`kitti_gps_test`；`feature_tracker.cpp` 的 `CV_GRAY2RGB`→`cv::COLOR_GRAY2RGB`。
- **踩坑与修复**：① 首次编译在 `Chessboard.cc` 因 `CV_GRAY2BGR/CV_CALIB_CB_*` 等失败 → 打补丁；② catkin 包名是 `vins`（不是目录名 `vins_estimator`），首轮只编出 `camera_models` → 改 whitelist；③ WSL 1.9 GiB 下与 ORB 并发 4 个 cc1plus 把 5 GiB swap 占满（wa 54–73%，单 cc1plus 仅 10–15% CPU）→ 串行化；剩余 4 个 TU 以 `JOBS=1` 收尾，**exit 0**。失败尝试的日志被后续 tee 覆盖，现象/根因记录于 `results/build_summary.json` 与本节。
- **最终构建命令**：`JOBS=1 bash scripts/wsl/01_build_vins.sh`，即 `catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES="camera_models;vins" -j1`。产物：`/root/slam_ws/devel/lib/vins/vins_node`（13,099,712 B）、`libcamera_models.so`（2,751,880 B）。日志：`logs/build_vins.log`。

### 4.2 ORB-SLAM3（task-6 停在 18/28 → task-8 续编成功，exit 0）

- **依赖**：Pangolin v0.6（构建 + 安装 `/usr/local`，exit 0）；DBoW2 `libDBoW2.so`（76,560 B）；g2o `libg2o.so`（734,064 B，修正 task-6 的 Thirdparty 路径 bug 后真正构建）；Sophus header-only（CMake 链接列表不含 Sophus 库，跳过其单测）；词表 `ORBvoc.txt` 139 MB。
- **补丁**（`patches/orbslam3_opencv42_fastmode.patch`）：① `find_package(OpenCV 4.4)`→`4.2`（WSL 仅 4.2.0，上游硬编码 4.4）；② 示例 `usleep` 实时限速改为仅 `ORB_REALTIME` 环境变量启用（离线快进；本次运行未设置；IMU 仍逐帧注入；**算法未改**）。
- **编译选项**：Release + `-O2 -DNDEBUG`（替代上游 `-O3` 以适应 2 vCPU；语义未改）。
- **task-6 状态**：18/28 主库 TU 已生成 `.o`，未链接、无二进制；按 lead 时间盒于 23:39–23:40 停止，最后日志只有 `-Wreorder` 等 warning，**无未解决编译 error**。
- **task-8 续编（真实过程）**：
  1. 23:46:03 首次 `make -j1 stereo_inertial_euroc`（`06_resume_orbslam3_build.sh`）：`Optimizer.cc` 编译被 OOM 杀死 —— `c++: fatal error: Killed signal terminated program cc1plus`，exit 2，wall 54 s。根因：WSL distro 重启后 **`/swapfile` 未自动启用**（`free` 显示 Swap 0B）；单 `Optimizer.cc` 峰值超过 1.9 GiB RAM。（该次日志随后被成功续跑覆盖；现象与退出码记录在 `results/build_summary.json`、`results/orbslam3/ORB_BUILD_AND_RUN.md`。）
  2. 脚本加入 `swapon /swapfile`（5 GiB）后 23:47:18 重跑 `make -j1 stereo_inertial_euroc`（不删 cache/已有 18 个 `.o`）：**exit 0，wall 389 s**，`objects_after=29`（28 库 TU + 1 示例 TU）。最后日志无 error。
- **续编命令**：`bash scripts/wsl/06_resume_orbslam3_build.sh`（= `swapon /swapfile; cd /root/slam_ws/src/ORB_SLAM3/build; timeout 1500 make -j1 stereo_inertial_euroc`）。
- **最终产物**（注意 CMake 把示例放在源码目录旁，不在 `build/`）：
  - 可执行：`/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/stereo_inertial_euroc`（118,408 B；`ldd` 解析 libORB_SLAM3.so / libg2o.so / libDBoW2.so / libpangolin.so / OpenCV 4.2 等全部成功）
  - 动态库：`/root/slam_ws/src/ORB_SLAM3/lib/libORB_SLAM3.so`（4,704,824 B）
- 日志：`logs/build_orbslam3.log`（task-6 至 18/28）、`logs/build_orbslam3_resume.log`（task-8 成功续编，372 KB）、`logs/build_orbslam3_thirdparty.log`。`results/build_summary.json` 中 ORB `status = built_and_ran`, `build_exit_code = 0`, `resume_build_wall_seconds = 389`, `objects_compiled = 29`。

---

## 5. 运行配置、命令与运行事实

### 5.1 ORB-SLAM3 stereo-inertial（task-8）

- **配置**：上游 `Examples/Stereo-Inertial/EuRoC.yaml` 原样（复制为 `results/orbslam3/EuRoC_upstream.yaml`）；`Camera.fps:20`、`IMU.T_b_c1`、相机内参/畸变、`IMU.NoiseGyro 1.7e-4`、`IMU.NoiseAcc 2e-3`、`IMU.GyroWalk 1.9393e-5`、`IMU.AccWalk 3e-3`；示例中 viewer 硬编码 `false`（无需 X）；未设置 `ORB_REALTIME`（离线快进）；未改任何算法参数/代码。
- **命令**（`scripts/wsl/05_run_orbslam3.sh`；23:54:02 启动）：
```bash
cd /root/euroc_eval/results/orbslam3
/usr/bin/time -v -o /root/euroc_eval/logs/run_orbslam3_time.log \
  timeout 1500 /root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/stereo_inertial_euroc \
  /root/slam_ws/src/ORB_SLAM3/Vocabulary/ORBvoc.txt \
  /root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC.yaml \
  /root/euroc_data/MH_01_easy \
  /root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt MH01
```
- **运行事实**（`run_meta.json`、`run_orbslam3.log`、`run_orbslam3_time.log`）：
  - 开始 23:54:02，结束 23:58:06；**exit 0**；`time -v`：wall **4:04.92（244.93 s）**，user 146.53 s，sys 11.56 s，CPU 64%，**max RSS 898,344 KB（≈877 MiB）**；正常 `Shutdown`，无 abort/无 timeout。
  - 输出：`f_MH01.txt` **3678 行**（`System::SaveTrajectoryEuRoC` 的 IMU_STEREO 分支，body/IMU 系 `Twb`，TUM：`t_ns tx ty tz qx qy qz qw`）；`kf_MH01.txt` **127 行**（关键帧位姿）。
  - Atlas：**1 个 map，127 KFs**；初始建图 532 点（`New Map created with 532 points`）；未导出/未统计最终地图点总数，故不宣称。
  - 初始化：早期 2×`not IMU meas`、2×`not enough acceleration`；首次建图后 `Not enough motion for initializing. Reseting...`（LM 重置），随后成功初始化并全程跟踪；`start VIBA 1/2`、`end VIBA 1/2` 正常；**无 `Tracking lost`/`Track lost`**；日志共 79 行（正常期静默）。
  - 时间覆盖：首条输出 t=1403636579.963555584（cam0 首帧 579.763555584 → **+0.2 s**；**前 4 帧在首次输出前**，3682−4=3678）；末条 t=1403636763.813555456 = cam0 末帧；输出为连续 20 Hz（Δ=50.000 ms、3678 个唯一时间戳）。**无丢帧/无重定位日志**。
  - 原始轨迹未做任何修改；对齐只发生于评测脚本（原始 `f_MH01.txt` 保留）。

### 5.2 VINS-Fusion stereo+IMU（task-6；v2 未重跑）

- **配置**：上游 `config/euroc/euroc_stereo_imu_config.yaml` 原样（`results/vins_fusion/vins_euroc_stereo_imu_mh01.yaml`），仅改 3 处非算法项：`output_path`→绝对结果目录；`show_track:1→0`（不发布可视化跟踪图）；`save_image:1→0`（回环用图，loop 未启用）。算法参数保持上游默认：`imu:1, num_of_cam:2, estimate_extrinsic:0, multiple_thread:1, max_cnt:150, min_dist:30, freq:10, F_threshold:1.0, flow_back:1, max_solver_time:0.04, max_num_iterations:8, keyframe_parallax:10.0, acc_n:0.1, gyr_n:0.01, acc_w:0.001, gyr_w:0.0001, g_norm:9.81007, estimate_td:0, td:0.0`。相机标定 `cam0_mei.yaml`/`cam1_mei.yaml` 原样。**未运行 loop_fusion/pose_graph；无回环/位姿图；未调参。**
- **命令**：`bash /root/euroc_eval/scripts/wsl/04_run_vins.sh`；`roscore` + `rosrun vins vins_node <cfg>` 订阅 `/imu0`、`/cam0/image_raw`、`/cam1/image_raw`；`rosbag play --quiet -d 2 -r 1.0 /root/slam_ws/bags/MH_01_easy_ros1.bag`（1× 实时）。配置 diff：`logs/run_vins_config.diff`。
- **运行事实**：开始 23:36:00，bag 结束 23:39:15（`bag_play_exit_code=0`），`wall_seconds=225.38`，`bag_play_seconds=189.48`；**1831 个 10 Hz 位姿**（`freq:10` 上游默认——特征跟踪/位姿输出 10 Hz，不是丢帧）；drain 检查 1–4 均为 1831（无积压）。初始化日志：`gyroscope bias initial calibration -0.00257273 0.020599 0.0823816` → `Initialization finish!`；无 `throw img0/throw img1`；无重初始化/丢失告警。首条 `vio.csv` 位姿 t=1403636580.8136（cam0 起点 +1.05 s，比 GT 首样本早 25 ms）；末行时间戳 1403636763.8136 = cam0 末帧。
- **收尾 abort（shutdown-only，未隐藏）**：bag 结束 + 20 s drain 之后 SIGINT，`vins_node` exit 134，日志末尾 `terminate called without an active exception`。根因：上游 `vins_estimator/src/rosNodeTest.cpp:268` 的 `std::thread sync_thread{sync_process};` 从未 `join()`，main 返回时 joinable thread 析构 → `std::terminate`。所有 1831 行轨迹已写完并 flush（末行时间戳=末帧），不影响结果；`run_meta.json` 标 `shutdown_abort=true, node_exit_code=134`。

---

## 6. 统一评测协议（两基线完全一致）

实现：`scripts/evaluate_euroc.py`（仅 numpy，无 evo 依赖）、`scripts/finalize_metrics.py`；自检 `scripts/selftest_evaluator.py`（`logs/evaluator_selftest.log`，PASS）。

1. **坐标系/格式**：GT `state_groundtruth_estimate0/data.csv` 为 body/IMU 系 `p_RS_R`、`q_RS(wxyz)`。ORB `f_MH01.txt` 为 `SaveTrajectoryEuRoC` 的 IMU_STEREO 分支 `Twb`（body 系，TUM `t_ns tx ty tz qx qy qz qw`）；VINS `vio.csv` 为 body/IMU 系 `Ps/Rs`（`t_ns,px,py,pz,qw,qx,qy,qz,vx,vy,vz`）。**两者与 GT 同为 body 系，不需要 `Tbc` 外参变换**，只做全局对齐。
2. **时间关联**：对每个估计位姿取最近 GT 样本，容差 **±10 ms**（GT 200 Hz=5 ms；20 Hz 图像理论最近≤2.5 ms；VINS 10 Hz 输出同样匹配）。时间戳自动 ns→s；排序后按时间戳去重（本次两文件均无重复）。
3. **对齐与主指标**：匹配点上做 **Umeyama SE3 对齐（不估尺度）** `p_aligned = R p_est + t`，**ATE RMSE = sqrt(mean(||p_aligned−p_gt||²))**（与 `evo_ape --align` 的 SE3 口径一致）。
4. **诊断**：含尺度 Umeyama（Sim3）的 `sim3_scale_diagnostic` / `ate_rmse_sim3_m`（不作为 headline）；对齐后旋转误差 `angle(R_gtᵀ R_align R_est)`；4 等分时间段 ATE；路径长；覆盖率；首条匹配位姿相对 GT 起点延迟；发启发式（ATE RMSE>1 m 或 max>5 m → `diverged_flag`）。
5. **RPE**（对全局 SE3 对齐不变，用未对齐原始位姿）：对每个位姿 i 找 `t_i+Δ` 最近位姿 j（Δt 容差 30 ms，Δ=0.1/0.5/1.0 s），`E=(T_gt,i⁻¹T_gt,j)⁻¹(T_est,i⁻¹T_est,j)`；平移取 `||E_t||`，旋转取 `angle(E_R)`；报 RMSE/mean/max。
6. **公共时间窗（overlap_eval）**：取两基线匹配时段交集 `[1403636580.9135554, 1403636762.7135556]`（181.80 s），各自在交集内**重新**做 SE3 对齐与 ATE，作为最公平的并列对照。
7. **自检**（`logs/evaluator_selftest.log`，PASS）：已知 SE3 精确恢复 ATE 4.92e-10 m、旋转 5.5e-7°、Sim3 尺度 1.0000000、RPE 1 s 1.56e-9 m；0.02 m/轴高斯噪声下 ATE 0.03296 m vs 理论 0.03464 m（比值 0.952）；末段 5 m 偏移触发 `diverged_flag=True`（ATE 1.127 m/max 2.976 m）；四元数往返误差 1.7e-6°（阈值 1e-4°）。

---

## 7. 实测结果

### 7.1 ORB-SLAM3 stereo-inertial（真实运行；v2 新增）

| 指标 | 值 |
|---|---:|
| 输出位姿 / 匹配位姿 | **3678 / 3638**（匹配窗内 3638 条全部匹配；18 条早于 GT 起点、22 条晚于 GT 末样本，共 40 条不参与） |
| 匹配时段 | 1403636580.8636 → 1403636762.7136（**181.850 s**） |
| 覆盖率（匹配段 / GT 时长 181.905 s） | **99.970%** |
| 首条匹配位姿相对 GT 起点 | **+0.025 s**（首条输出 1403636579.9636 = cam0 首帧 +0.2 s；前 4 帧无输出） |
| **ATE RMSE（SE3）** | **0.040761 m（4.08 cm）** |
| ATE mean / median / std | 0.038046 / 0.041447 / 0.014628 m |
| ATE min / max / p95 | 0.005064 / 0.084897 / 0.063548 m |
| 误差 <0.1 m / <0.2 m / <0.5 m 占比 | **100% / 100% / 100%** |
| 旋转误差 RMSE / mean / median / max / p95 | **1.2088°** / 1.1014° / 1.1391° / 2.7395° / 2.1213° |
| Sim3 尺度（诊断） / Sim3 ATE RMSE | **1.00821** / **0.020756 m** |
| 路径长 GT / 对齐后估计 | 80.514 m / 80.899 m（**+0.48%**） |
| 末四分位 ATE RMSE | 0.030359 m |
| `diverged_flag` | **false** |
| 运行 wall / exit / 输出 / KFs / maps | **244.93 s / exit 0 / 3678 / 127 / 1** |
| max RSS / CPU（`time -v`） | 898,344 KB（≈877 MiB）/ 64% |

时间分段（四等分）：

| 段 | 相对时段（相对首匹配，s） | 匹配点数 | ATE RMSE (m) | 段内 max (m) |
|---|---|---:|---:|---:|
| 1 | 0 – 45.46 | 910 | 0.04343 | 0.05632 |
| 2 | 45.46 – 90.93 | 909 | 0.04650 | 0.08490 |
| 3 | 90.93 – 136.39 | 909 | 0.04094 | 0.07116 |
| 4 | 136.39 – 181.85 | 910 | 0.03036 | 0.04804 |

RPE（未对齐原始位姿）：

| Δt | 对数 | 平移 RMSE | 平移 mean / max | 旋转 RMSE | 旋转 mean |
|---|---:|---:|---:|---:|---:|
| 0.1 s | 3636 | 4.895 mm | 3.230 / 30.87 mm | 0.0277° | 0.0180° |
| 0.5 s | 3628 | 8.772 mm | 6.911 / 44.36 mm | 0.0502° | 0.0405° |
| 1.0 s | 3618 | **13.373 mm** | 10.799 / 53.83 mm | **0.0726°** | 0.0630° |

初始化/异常如实记录：早期 2×`not IMU meas`、2×`not enough acceleration`；一次 `Not enough motion for initializing. Reseting...`（LM 重置，discard 初始 532 点地图）；随后成功初始化并全程跟踪；无 `Tracking lost`；最终 1 map / 127 KFs；exit 0、正常 Shutdown。前 4 帧（0.2 s）无位姿输出（初始化前），之后 3678 帧连续输出。

### 7.2 VINS-Fusion stereo+IMU（与 v1 相同，未重跑）

| 指标 | 值 |
|---|---:|
| 输出位姿 / 匹配位姿 | **1831 / 1819**（12 条不参与：1 早于 GT 起点 + 11 晚于 GT 末样本；匹配窗内 1819 条全部匹配） |
| 匹配时段 | 1403636580.9136 → 1403636762.7136（**181.800 s**） |
| 覆盖率 | **99.942%** |
| 首条匹配位姿相对 GT 起点 | +0.075 s（首条输出 1403636580.8136，比 GT 首样本早 25 ms；初始化完成 ≈ cam0 起点 +1.05 s） |
| **ATE RMSE（SE3）** | **0.252389 m（25.24 cm）** |
| ATE mean / median / std | 0.240518 / 0.254935 / 0.076496 m |
| ATE min / max / p95 | 0.076279 / 0.375300 / 0.324491 m |
| 误差 <0.1 m / <0.2 m / <0.5 m 占比 | 3.52% / 34.03% / 100% |
| 旋转误差 RMSE / mean / median / max / p95 | 2.0965° / 1.9119° / 1.7655° / 5.7554° / 3.5165° |
| Sim3 尺度（诊断） / Sim3 ATE RMSE | **1.04680** / **0.163306 m** |
| 路径长 GT / 对齐后估计 | 80.390 m / 77.644 m（**−3.42%**） |
| 末四分位 ATE RMSE | 0.255730 m |
| `diverged_flag` | false |
| 运行 wall / bag 播放 / 输出位姿 | 225.38 s / 189.48 s / 1831（10 Hz，`freq:10`） |
| 收尾 | bag exit 0；drain 1–4 恒 1831；SIGINT 后 node exit 134（shutdown-only `sync_thread` 未 join；轨迹完整） |

时间分段（四等分）：

| 段 | 相对时段（相对首匹配，s） | 匹配点数 | ATE RMSE (m) | 段内 max (m) |
|---|---|---:|---:|---:|
| 1 | 0 – 45.45 | 455 | 0.31702 | 0.34041 |
| 2 | 45.45 – 90.90 | 454 | 0.20829 | 0.32282 |
| 3 | 90.90 – 136.35 | 455 | 0.21324 | 0.37530 |
| 4 | 136.35 – 181.80 | 455 | 0.25573 | 0.31794 |

RPE（未对齐原始位姿）：

| Δt | 对数 | 平移 RMSE | 平移 mean / max | 旋转 RMSE | 旋转 mean |
|---|---:|---:|---:|---:|---:|
| 0.1 s | 1818 | 3.080 mm | 2.449 / 11.33 mm | 0.1227° | 0.0406° |
| 0.5 s | 1814 | 13.184 mm | 10.465 / 52.69 mm | 0.3320° | 0.1486° |
| 1.0 s | 1809 | **23.944 mm** | 18.716 / 94.46 mm | **0.4639°** | 0.2332° |

### 7.3 并列对照（同一 GT / 同 10 ms 匹配 / 同 SE3 对齐）

| 指标 | ORB-SLAM3 | VINS-Fusion | 差值（VINS−ORB）/ 比值 |
|---|---:|---:|---:|
| ATE RMSE (SE3) | **0.04076 m** | 0.25239 m | +0.21163 m；**6.19×** |
| ATE mean | 0.03805 m | 0.24052 m | 6.32× |
| ATE max | 0.08490 m | 0.37530 m | +0.29040 m |
| 旋转 RMSE | 1.2088° | 2.0965° | 1.73× |
| RPE 1 s 平移 RMSE | 13.373 mm | 23.944 mm | 1.79× |
| RPE 1 s 旋转 RMSE | 0.0726° | 0.4639° | 6.39× |
| 覆盖率 | 99.970% | 99.942% | — |
| 输出/匹配 | 3678 / 3638 | 1831 / 1819 | — |
| 公共窗 ATE RMSE（181.80 s，各自重对齐；匹配数） | **0.040763 m**（3637） | **0.252389 m**（1819） | +0.21163 m；6.19× |
| Sim3 尺度 / Sim3 ATE | 1.00821 / 0.02076 m | 1.04680 / 0.16331 m | — |
| 路径长（匹配段 GT / 对齐估计） | 80.514 / 80.899 m（+0.48%） | 80.390 / 77.644 m（−3.42%） | — |
| wall（不同 harness，不作效率对比） | 244.93 s | 225.38 s | — |

公共时间窗为 `[1403636580.9135554, 1403636762.7135556]`（181.80 s）。ORB 在此窗内 3637 个匹配（比全量 3638 少掉首条 580.8636 的位姿）、ATE 0.040763 m、旋转 1.20894°；VINS 匹配段本身就是该窗（1819 匹配、0.252389 m、2.09646°）。**结论与全量口径一致。**

### 7.4 对比图

![EuRoC MH_01_easy: ORB-SLAM3 vs VINS-Fusion evaluation](results/eval_compare_mh01.png)

（`results/eval_compare_mh01.png` / `.svg`，由 `scripts/plot_compare_eval.py` 从真实 `f_MH01.txt`、`vio.csv` 与 GT 生成。左：GT、SE3 对齐 ORB、SE3 对齐 VINS 的 XY 轨迹；右：两基线匹配样本位置误差随时间与 RMSE 虚线。VINS 的误差曲线呈现明显的"整体抬升 + 早期段更高"，与其约 4.7% 尺度偏差及早期偏差一致；ORB 全程误差均在 0.085 m 内。）

---

## 8. 结果解读与局限（客观、不过度外推）

1. **本次 MH_01_easy 单序列上，ORB-SLAM3（stereo-inertial）明显优于 VINS-Fusion（stereo+IMU）**：ATE RMSE 4.08 cm vs 25.24 cm（6.19×），旋转与 RPE 也一致占优；两者均完成全程、无发散、覆盖率 ≈99.9%。这是真实单一运行结果，不是调参挑出的最佳值。
2. **VINS 误差来源（诊断，非消融）**：
   - Sim3 对齐后 ATE 从 0.252→**0.163 m**、尺度 **1.0468**、对齐后路径短 3.42%：说明其 ATE 的相当部分由**估计尺度偏小约 4–5%** 以及小的系统姿态偏差造成（旋转 RMSE 2.10°、均值 1.91°，而 ORB 约 1.1°）。
   - 本次 VINS 使用上游默认配置：`acc_n:0.1, gyr_n:0.01`（明显宽松的 IMU 噪声假设）、`estimate_td:0`、无回环/位姿图、未做任何调参；而 ORB-SLAM3 的 `EuRoC.yaml` 使用更贴近 EuRoC 的 IMU 噪声（`NoiseAcc 2e-3, NoiseGyro 1.7e-4`）并启用其自带回环线程（日志无回环事件，最终仅 1 map）。这些是**合理的相关性解释**，本次没有做参数消融，不能断言某一项单独导致差距。
   - VINS 的局部一致性其实不错：RPE 1 s 平移 23.9 mm、旋转 0.46°；分段 ATE 无单调增长（0.317→0.208→0.213→0.256 m），无"越跑越发散"；但绝对轨迹整体受尺度偏差抬高。不能据此说 VINS 在所有场景都明显差，也不建议只凭 MH01 一次结果做最终选型。
3. **ORB 的细节**：
   - 前 4 帧（0.2 s）无位姿输出（初始化前）；初始化阶段发生一次 "Not enough motion for initializing. Reseting..." 与 LM 重置；之后成功并全程跟踪（3678/3682 帧；无 tracking-lost 日志）。
   - 末四分位 ATE 0.030 m 比首段 0.043 m 更低；全程 max 0.085 m（无离群跳变）；旋转误差均值 1.10°、max 2.74°。
   - 输出的 3678 条 20 Hz 位姿是 `SaveTrajectoryEuRoC` 的躯干系 `Twb`；未改 `Save*` 代码。
4. **评测可比性/Harness 差异**：
   - 同一 GT、同一时间匹配（±10 ms）、同一 SE3 Umeyama（无尺度）与同一 RPE/分段/覆盖率定义；两个轨迹同为 body 系、无需外参。
   - ORB 运行是**离线快进**（示例中的实时 `usleep` 被 `ORB_REALTIME` 门控，本次未设置；IMU 仍逐帧从 CSV 注入；算法与上游一致；viewer 原本硬编码 false）；输出 20 Hz，wall 244.93 s，exit 0。
   - VINS 通过 ROS1 bag 以 **1× 实时**播放，输出 10 Hz（`freq:10` 上游默认，不是丢帧），wall 225.38 s（含 5 s roscore + 6 s node + 2 s bag 延迟 + 189.48 s bag 播放 + 20 s drain + 收尾），bag 结束无积压；收尾 SIGINT 的 exit 134 是上游未 join `sync_thread` 的 shutdown-only 问题（轨迹 1831 行完整，末行=末帧）。
   - 因此 **wall time 不能直接当算法效率比较**；本次没有做实时性/CPU 占用的受控基准（ORB 的 user 146.53 s+sys 11.56 s、max RSS 877 MiB；VINS 有 1× 播放的实时等待，未单独测净计算时间）。
5. **统计与外推限制**：每方法仅 1 次、仅 MH_01_easy（约 182 s、80 m 路径）；未做重复试验、误差棒、其它 EuRoC 序列（MH_02…V1_01…）、长时间/大回环、动态场景；未做参数敏感性/消融；不能推断统计显著性，也不能把本次 6.19× 直接外推到所有场景或作为最终选型唯一依据。
6. **数据与时间边界**：GT 只覆盖 181.905 s（首尾各约 1 s 无 GT）；两基线的首/尾未匹配位姿不参与 ATE；覆盖率已报告。GT 是 Leica/Vicon 融合真值（非绝对完美），本次未做 GT 与其它参考的交叉检查。
7. **原始输出完整性**：ORB `f_MH01.txt` (3678 行) / `kf_MH01.txt` (127 行)、VINS `vio.csv` (1831 行) 均保留；`evaluate_euroc.py` 只读原始文件并另存对齐副本；没有手工编辑轨迹或指标。`metrics.json`/`metrics.csv` 由 `finalize_metrics.py` 从 `eval.json` + `run_meta.json` + `build_summary.json` 自动汇总，可重算。

---

## 9. 建图能力客观说明（防止夸大）

- **ORB-SLAM3（本次实际运行）**：stereo-inertial 稀疏 ORB 特征地图 + 多线程跟踪/局部绑集/回环线程；运行结束 1 个 map、127 KFs；初始建图 532 点（未统计最终地图点总数）；**不是稠密点云/网格/TSDF/占据栅格**。本次未导出/评估地图质量（如地图点精度、重投影误差、回环检测次数），只评估轨迹。
- **VINS-Fusion（本次实际运行）**：滑窗优化 VIO（`max_cnt:150` 特征 + IMU），输出 10 Hz 轨迹/速度；**无持久全局地图、无稠密重建**；未运行 `loop_fusion`/`pose_graph`，无回环消融。
- **自研 SGBM→IESKF**：设计为双目 SGBM 稠密视差→深度点云→点到面 ikd-Tree IESKF；其合成/Isaac 数据验证由 task-4/task-5 负责，**不在本 EuRoC 报告范围内**；本次没有把自研管线跑在 EuRoC 上，不得将本报告数据称为自研算法实测。
- 因此："ORB-SLAM3 相比 VINS 的 EuRoC MH01 轨迹更准"有真实数据支撑；"稠密建图/重建精度/地图完整性"本次**没有**任何实测支持，不能宣称。两条基线均为稀疏方案。

---

## 10. 复现命令

```bash
# --- ORB-SLAM3 续编与运行（WSL） ---
# 注意：WSL 重启后 /swapfile 不会自动挂载；不 swapon 时 Optimizer.cc 会被 OOM Kill（已亲历）
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/06_resume_orbslam3_build.sh   # make -j1，从 18/28 续编（现应已是 no-op）
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/05_run_orbslam3.sh            # ~4 min，exit 0，离线快进
# 产物：results/orbslam3/f_MH01.txt（3678）、kf_MH01.txt（127）、run_meta.json

# --- VINS-Fusion（WSL） ---
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/01_build_vins.sh   # 已构建可跳过
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/04_run_vins.sh      # 1x bag ~3.8 min，1831 位姿
# 产物：results/vins_fusion/vio.csv、run_meta.json

# --- 统一评测/汇总/自检/作图（Windows bundled Python） ---
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
$gt='..\datasets\Euroc\MH_01_easy\mav0\state_groundtruth_estimate0\data.csv'
& $py scripts\evaluate_euroc.py --gt $gt --est results\orbslam3\f_MH01.txt --format tum --method "ORB-SLAM3 stereo-inertial" --out-json results\orbslam3\eval.json --out-aligned-tum results\orbslam3\orbslam3_mh01_aligned_tum.txt
& $py scripts\evaluate_euroc.py --gt $gt --est results\vins_fusion\vio.csv --format vins --method "VINS-Fusion stereo+IMU" --out-json results\vins_fusion\eval.json --out-aligned-tum results\vins_fusion\vins_mh01_aligned_tum.txt
& $py scripts\finalize_metrics.py --root . --gt $gt --build-summary results\build_summary.json
& $py scripts\selftest_evaluator.py
& $py scripts\plot_compare_eval.py
```

数据来源/校验复现：`scripts/fetch_mh01.py` → `verify_dataset.py` → `make_euroc_bag.py`（命令见 `README.md`）。

---

## 11. 附录：关键日志/补丁/脚本

- 数据：`logs/network_probe.txt`、`logs/fetch_mh01.log`、`logs/verify_dataset.log`、`logs/make_bag.log`、`logs/bag_sha256.txt`；`../datasets/Euroc/MH_01_easy.verify.json`、`MH_01_easy.fetch_manifest.json`
- ORB-SLAM3：`logs/prep_orbslam3.log`、`logs/build_orbslam3.log`、`logs/build_orbslam3_resume.log`、`logs/build_orbslam3_resume_console.log`、`logs/build_orbslam3_thirdparty.log`、`logs/run_orbslam3.log`、`logs/run_orbslam3_time.log`、`logs/run_orbslam3_console.log`、`logs/eval_orbslam3.log`、`patches/orbslam3_opencv42_fastmode.patch`、`results/orbslam3/ORB_BUILD_AND_RUN.md`
- VINS-Fusion：`logs/build_vins.log`、`logs/run_vins_node.log`、`logs/run_vins_bagplay.log`、`logs/run_vins_console.log`、`logs/run_vins_config.diff`、`logs/eval_vins.log`、`patches/vins_fusion_opencv4.patch`
- 评测：`logs/evaluator_selftest.log`、`logs/finalize_metrics.log`、`logs/plot_compare_eval.log`、`logs/environment_wsl.txt`
- 结果：`metrics.json`、`metrics.csv`、`results/build_summary.json`、`results/eval_compare_mh01.{png,svg}`、`results/orbslam3/*`、`results/vins_fusion/*`

*本报告 v2.0 结束。所有数字均可在上述 JSON/CSV 与原始轨迹/日志中逐项复核。若后续新增序列或调参，请以新版本号更新，并保留本版本未调参的实测记录以便对照。*

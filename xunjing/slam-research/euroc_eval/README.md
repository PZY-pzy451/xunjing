# EuRoC MH_01_easy 实测目录说明（euroc_eval）

本目录是 task-6 + task-8 + task-16 的交付物：真实 EuRoC MH_01_easy 数据获取/校验、**ORB-SLAM3 stereo-inertial、VINS-Fusion stereo+IMU 与 ORB-SLAM3 纯单目（无 IMU，`mono_euroc`）三条基线的真实编译/运行/统一评测**、对比报告。
**所有结果均来自本机实际运行产物；无手填、无合成轨迹。**

- 主报告（v2.0，ORB-SLAM3 stereo-inertial + VINS-Fusion 对比）：[00_Euroc_实测对比报告.md](00_Euroc_实测对比报告.md)
- **单目基线报告（task-16 新增）**：[01_ORB-SLAM3_Mono_基线实测报告.md](01_ORB-SLAM3_Mono_基线实测报告.md)
- 统一指标（stereo-inertial + VINS）：[metrics.json](metrics.json) / [metrics.csv](metrics.csv)；单目基线 + 三基线对照：[metrics_mono.json](metrics_mono.json) / [metrics_mono.csv](metrics_mono.csv)
- 对比图：[eval_compare_mh01.png](results/eval_compare_mh01.png)（stereo-inertial vs VINS）；单目对比图：[mono_vs_stereo_mh01.png](results/orbslam3_mono/mono_vs_stereo_mh01.png)（mono vs stereo-inertial）
- 数据（`../datasets/Euroc/`）：
  - `MH_01_easy/mav0/`（ASL 格式：cam0/cam1 3682 帧、imu0 36820 行、state_groundtruth_estimate0 36382 行）
  - `MH_01_easy.zip`（内层 ASL zip，SHA256 `5f4ecbc563e7bf04950efab76fc3b14e126d4c91a1dd1134c33124fe18a4bfc6`）
  - `MH_01_easy_ros1.bag`（由 mav0 转换的 ROS1 bag，2.67 GB，SHA256 `54a6561b8e9f06c3f6469f7560d54e7961ff0f8d31afb6be1484036f8ccd083c`）
  - `MH_01_easy.fetch_manifest.json`、`MH_01_easy.verify.json`
- 基线结果：
  - **ORB-SLAM3 stereo-inertial**：[results/orbslam3/](results/orbslam3/) —— `f_MH01.txt`（3678 帧位姿）、`kf_MH01.txt`（127 KFs）、`eval.json`、`run_meta.json`、`orbslam3_mh01_aligned_tum.txt`、`EuRoC_upstream.yaml`、`ORB_BUILD_AND_RUN.md`
  - **VINS-Fusion stereo+IMU**：[results/vins_fusion/](results/vins_fusion/) —— `vio.csv`（1831 行 @10 Hz）、`eval.json`、`run_meta.json`、`vins_mh01_aligned_tum.txt`、`vins_mh01_eval.svg`、`vins_euroc_stereo_imu_mh01.yaml`、`cam0_mei.yaml`、`cam1_mei.yaml`
  - **ORB-SLAM3 纯单目（无 IMU，`mono_euroc`）**：[results/orbslam3_mono/](results/orbslam3_mono/) —— `f_MH01.txt`（3679 帧位姿，`Twc` 相机系）、`kf_MH01.txt`（316 KF 行）、`eval.json`、`run_meta.json`、`mono_mh01_body_twc_to_body.tum`（相机→body 原始转换）、`mono_mh01_aligned_tum.txt`（Sim3 对齐）、`EuRoC_mono_upstream.yaml`、`mono_vs_stereo_mh01.png/.svg`
- 构建/运行日志：[logs/](logs/)；补丁：[patches/](patches/)；构建/运行状态：[results/build_summary.json](results/build_summary.json)
- 复现脚本：[scripts/](scripts/)（Windows 侧 Python）与 [scripts/wsl/](scripts/wsl/)（WSL 内）

## 结果摘要（含 task-16 单目；同 GT / 同 ±10 ms 匹配；注意对齐口径）

| 方法 | 对齐（headline） | 状态 | ATE RMSE | mean / max | rot RMSE | RPE 1 s trans / rot | 覆盖率 | 位姿 输出/匹配 | 初始化* | 丢失/重定位 | wall |
|---|---|---|---:|---|---:|---|---:|---|---:|---|---:|
| ORB-SLAM3 stereo-inertial | SE3（米制） | completed_ok | **0.04076 m** | 0.03805 / 0.08490 m | 1.209° | 13.37 mm / 0.0726° | 99.97% | 3678 / 3638 | 0.20 s（4 帧） | 0 / 0 | 244.93 s |
| VINS-Fusion stereo+IMU | SE3（米制） | completed_ok | **0.25239 m** | 0.24052 / 0.37530 m | 2.096° | 23.94 mm / 0.4639° | 99.94% | 1831 / 1819 | 1.05 s（≈21 帧） | 0 / 0 | 225.38 s |
| **ORB-SLAM3 mono（无 IMU）** | **Sim3（估尺度 5.1365）** | completed_ok | **0.15451 m** | 0.12140 / 0.39265 m | 1.190° | 42.35 mm / 0.1232° | 99.97% | 3679 / 3638 | **0.15 s（3 帧）** | **0 / 0** | 119.22 s |

\* 初始化 = cam0 首帧→首条轨迹输出的数据时间；离线快进下未单独计时 wall 初始化。单目输出 `Twc` 已按 `T_b_c0` 转到 body；单目主指标为 Sim3；SE3 参考值 3.47 m 无效（原始尺度非米制）。同口径 Sim3 ATE：mono 0.15451 m vs stereo-inertial 0.02076 m（7.44×）vs VINS 0.16331 m。

- 公共时间窗（181.80 s，各自重新 SE3 对齐）ATE RMSE：ORB-SLAM3 **0.04076 m**，VINS-Fusion **0.25239 m**（VINS 匹配段即公共窗）。
- 诊断：ORB Sim3 尺度 1.0082 / Sim3 ATE 0.02076 m；VINS Sim3 尺度 1.0468 / Sim3 ATE 0.16331 m（VINS 尺度偏小约 4.7% 是其 ATE 的主要来源）。
- 配置：VINS 为上游默认 EuRoC 配置（`freq:10` → 10 Hz 输出；未开回环、未调参）+ 1× bag 播放；ORB-SLAM3 为上游 `EuRoC.yaml` + 离线快进（无 sleep；viewer off，20 Hz 帧位姿；初始化期 1 次 reset；1 map/127 KFs）。详见报告 §7–§8。
- 单目（task-16）：上游 `Examples/Monocular/EuRoC.yaml`（cam0 only、**600×350 缩放**、1000 特征、无 IMU）+ 离线快进、viewer off；3679/3682 帧输出（仅前 3 帧初始化前缺失），**零丢失/零重定位**；中段尺度漂移（Q2 RMSE 0.226 m、max 0.393 m）是精度主因；详见 [单目报告](01_ORB-SLAM3_Mono_基线实测报告.md)。**不是自研 mono_vo。**
- VINS 收尾说明：SIGINT 后 exit 134（上游 `sync_thread` 未 join 的 shutdown-only 问题，1831 行已全部写出）；ORB-SLAM3 exit 0。详见报告 §6.4。
- 两个方法都是**稀疏**特性地图/滑窗 VIO，均非稠密重建；自研 SGBM→IESKF 不在本报告范围。

## 快速复现（WSL distro `Codex-Calib-Noetic-20261109` 已保留源码/编译产物）

WSL 源码 & 构建目录（WSL 原生 ext4，非 workspace 交付物）：
`/root/slam_ws/src/{VINS-Fusion,ORB_SLAM3,Pangolin}`、`/root/slam_ws/devel/lib/vins/vins_node`、`/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/stereo_inertial_euroc`、`/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc`。
`/root/euroc_eval -> /mnt/d/视觉仓储/xunjing/slam-research/euroc_eval`，`/root/euroc_data -> ../datasets/Euroc`。

```bash
# --- VINS-Fusion ---
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/01_build_vins.sh   # 已构建可跳过
source /opt/ros/noetic/setup.bash
python3 /root/euroc_eval/scripts/wsl/make_euroc_bag.py /root/euroc_data/MH_01_easy/mav0 /root/slam_ws/bags/MH_01_easy_ros1.bag  # 已有 bag 可跳过
bash /root/euroc_eval/scripts/wsl/04_run_vins.sh     # 1x bag 约 3.2 min + 启动/收尾，共约 3.8 min

# --- ORB-SLAM3 ---
# 若 WSL 重启过，先确保 swap: swapon /swapfile （否则 Optimizer.cc 会被 OOM Kill）
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/06_resume_orbslam3_build.sh   # 从已有对象续编，-j1，约 6.5 min；已构建可跳过
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/05_run_orbslam3.sh          # offline fast mode，约 4 min

# --- ORB-SLAM3 纯单目 mono_euroc（task-16；复用已有库，仅编示例；先 swapon、-j1） ---
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/07_build_mono_euroc.sh  # 约 5 s（swapon /swapfile + make -j1 mono_euroc）
wsl -d Codex-Calib-Noetic-20261109 -e bash /root/euroc_eval/scripts/wsl/08_run_mono_euroc.sh    # offline fast mode，约 2 min；3679 位姿
```

```powershell
# --- 统一评测 ---
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
$gt='..\datasets\Euroc\MH_01_easy\mav0\state_groundtruth_estimate0\data.csv'
& $py scripts\evaluate_euroc.py --gt $gt --est results\orbslam3\f_MH01.txt --format tum `
  --method "ORB-SLAM3 stereo-inertial" --out-json results\orbslam3\eval.json `
  --out-aligned-tum results\orbslam3\orbslam3_mh01_aligned_tum.txt
& $py scripts\evaluate_euroc.py --gt $gt --est results\vins_fusion\vio.csv --format vins `
  --method "VINS-Fusion stereo+IMU" --out-json results\vins_fusion\eval.json `
  --out-aligned-tum results\vins_fusion\vins_mh01_aligned_tum.txt
& $py scripts\finalize_metrics.py --root . --gt $gt --build-summary results\build_summary.json
& $py scripts\selftest_evaluator.py
& $py scripts\plot_compare_eval.py

# --- 单目评测 / 汇总（task-16） ---
& $py scripts\evaluate_mono_euroc.py --raw results\orbslam3_mono\f_MH01.txt `
  --sensor-yaml ..\datasets\Euroc\MH_01_easy\mav0\cam0\sensor.yaml --gt $gt `
  --log logs\run_mono_euroc.log --out-json results\orbslam3_mono\eval.json `
  --out-body-tum results\orbslam3_mono\mono_mh01_body_twc_to_body.tum `
  --out-aligned-tum results\orbslam3_mono\mono_mh01_aligned_tum.txt
& $py scripts\make_mono_metrics.py
& $py scripts\plot_mono_eval.py
```

## 统一评测口径（摘要）

- 真值：`state_groundtruth_estimate0/data.csv`（EuRoC body/IMU 系 `p_RS_R`, `q_RS` wxyz），时间戳 ns→s。
- ORB-SLAM3 `f_MH01.txt`：`SaveTrajectoryEuRoC` 的 IMU_STEREO 分支，body 系 `Twb`，格式 `t_ns tx ty tz qx qy qz qw`（TUM）。VINS-Fusion `vio.csv`：body/IMU 系 `Ps/Rs`（qw,qx,qy,qz）。两者均与 GT 同为 body 系，无需外参变换，只做全局对齐。
- 关联：对每个估计位姿找最近 GT 样本，容差 ±10 ms（GT 200 Hz；图像 20 Hz，理论最近距离 2.5 ms；VINS 输出 10 Hz）。
- 主指标：**SE3 Umeyama（无尺度）对齐后位置误差 RMSE**（ATE RMSE，m）；Sim3 尺度仅作诊断。
- 补充：旋转误差（对齐后）、RPE（dt=0.1/0.5/1.0 s）、时间四分位 ATE、公共时间窗重对齐 ATE（`overlap_eval`）、覆盖率、路径长度、耗时、发散启发式标记（ATE RMSE>1 m 或 max>5 m）。
- 自检：`logs/evaluator_selftest.log`（精确 SE3 误差 4.9e-10 m；0.02 m/轴噪声下 ATE 0.03296 m vs 理论 0.03464 m；5 m 偏移触发 diverged_flag；PASS）。
- **单目（mono_euroc）专用口径**：`f_MH01.txt` 为 `Twc`（camera0 系）且无米制尺度 → 用 `T_b_c0`（`mav0/cam0/sensor.yaml` 的 `T_BS`；= stereo 的 `IMU.T_b_c1`）转 body `T_wb = T_wc·inv(T_b_c0)`；主指标用 **Sim3 Umeyama（估尺度）**；SE3（无尺度）ATE 仅作诊断（3.47 m，无效）；RPE 平移按 Sim3 尺度缩放后计算，旋转 RPE 尺度无关；初始化/丢失用轨迹 50 ms 网格缺口 + 日志事件（`Track Lost`/`Relocalized!!`）分析。详见 `scripts/evaluate_mono_euroc.py` 与单目报告 §4。

## 构建历史与诚实声明（摘要）

- task-6：VINS-Fusion 编译成功并实跑；ORB-SLAM3 完成依赖与 18/28 TU，按 lead 时间盒停止（v1 报告据此写"ORB 未运行"）。
- task-8：首次续编 `make -j1` 时 `Optimizer.cc` 被 OOM Kill（WSL 重启后 `/swapfile` 未启用 → Swap 0B）；`swapon /swapfile` 后重跑成功（exit 0，389 s，28 库 TU + 1 示例 TU）。随后 23:54–23:58 运行 MH_01_easy，exit 0，3678 帧位姿。详见 [ORB_BUILD_AND_RUN.md](results/orbslam3/ORB_BUILD_AND_RUN.md)。
- task-16：复用已有 ORB-SLAM3 库/缓存，先 `swapon /swapfile`，`make -j1 mono_euroc` **exit 0（约 5 s，30 objects）**，示例补丁 `patches/orbslam3_mono_fastmode.patch`（仅 `usleep` 门控，算法未改）；运行 `mono_euroc` exit 0、119.22 s、3679 帧位姿、316 KF 行、1 map；零丢失/零重定位。日志 `logs/build_mono_euroc.log`、`logs/run_mono_euroc*.log`。
- 三条基线均为**单次运行**、单序列 MH_01_easy 的真实数字；无重复试验/误差棒；不同的运行 harness/配置（VINS 1× bag + 10 Hz 输出；ORB stereo-inertial 离线快进 752×480+IMU+1200 特征；ORB mono 离线快进 600×350+1000 特征+无 IMU）导致 wall time 不能直接当作效率对比，mono 与 stereo 的精度差亦混合了配置差异（未做消融）。
- 未做：ORB-SLAM3 重复试验/参数调优/回环消融；VINS 调参/回环；自研 SGBM→IESKF 的 EuRoC 实跑（task-5 另做）。

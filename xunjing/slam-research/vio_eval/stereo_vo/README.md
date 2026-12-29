# stereo_vo — 自研最小双目特征重投影 VO / 松耦合 VIO 原型（task-11）

本目录是 task-11 的自研最小原型，**不复制/不链接 VINS-Fusion、ORB-SLAM3 的代码**，只用
OpenCV 4.2 基础算子（Shi-Tomasi、KLT 光流、StereoSGBM、solvePnPRansac / solvePnPRefineLM）。
它与成熟 VINS 的区别、VO 与 VIO 的边界见 `../01_self_developed_stereo_vo_report.md` 与下文。

## 1. 实现内容（如实区分）

| 模块 | 文件 | 说明 |
|---|---|---|
| 双目特征 VO | `src/stereo_vo.cpp` | 左目 Shi-Tomasi 特征 + KLT 跟踪（前后向检验）；新特征用 **SGBM 视差**在 7×7 窗口取中值反投影得到带尺度 3D 路标；每帧用 3D-2D 对应做 **PnP-RANSAC + LM 重投影位姿**（frame-to-map，无 BA/回环） |
| 松耦合 VIO | `src/vio_loose.cpp` | 仅 Isaac P0：15 维 IMU 误差态 EKF（复用 `stereo-inertial-iekf/include/xunjing/slam/imu` 头文件，只读 include，不改其目录）做预测；把 VO 相机位姿转成 body 位姿作为 6-DoF 绝对位姿测量更新。**不是紧耦合特征重投影 VIEKF**：路标不在状态里、不与 IMU 联合优化、无滑窗/边缘化 |
| 评测 | `scripts/evaluate_vo.py` | 自写 numpy 评测：SE3 Umeyama 对齐（无尺度）、ATE、姿态误差、方向锚定副对齐、RPE(0.5/1.0 s)、终点误差、路径长度、覆盖率；GT 只在这里出现 |
| 汇总 | `scripts/summarize.py` | 从实际产物汇总 `../results/summary.json`（并只读引用 VINS/点到面基线作对照） |
| 复现 | `run_all_wsl.sh` | 构建 + 跑 Isaac VO / Isaac 松耦合 VIO / EuRoC 200f 与 600f VO + 评测 + 汇总 |

**未实现（不要误称）**：紧耦合特征重投影 VIO（landmark-in-state / 联合 BA）、局部/全局 BA、滑窗边缘化、
回环/重定位、EuRoC 上的 IMU 融合、SGBM 深度与 VO 的联合优化。VO 的路标深度由 SGBM 视差初始化后固定，
因此它更准确说是“**SGBM 深度初始化路标 + KLT + PnP-RANSAC 重投影的双目 VO**”，不是纯三角化/BA 的 SLAM。

## 2. 算法细节

### 2.1 `stereo_vo`

1. 读帧（Isaac：`sim_meta.csv` + `cam0/cam1` 640×480；EuRoC：`cam0/cam1/data.csv` + 原始 752×480 图；
   EuRoC 用 `cv::stereoRectify` + `initUndistortRectifyMap` 在线校正到 752×480 针孔，fx≈436.24、B≈0.11008 m）。
2. 每帧 `StereoSGBM`（numDisparities=96, blockSize=5, P1=200, P2=800, uniqueness=10, speckle=100/2,
   disp12MaxDiff=1, preFilterCap=63, MODE_SGBM）→ 视差图（只用于路标深度初始化）。
3. 第 0 帧：`goodFeaturesToTrack`（quality=0.03, minDist=10, block=7，mask 去掉左边 numDisp+6 与 8px 边框）；
   对每个角点在 7×7 视差窗内取有效视差中值（≥10 个有效）→ `z=fx*B/d`、`x=(u-cx)/fx*z, y=(v-cy)/fy*z`
   → 世界系（= 第 0 帧相机系，identity）。深度范围：Isaac [0.45, 9] m，EuRoC [0.45, 12] m。
4. 后续帧：
   - KLT（win 31×31，4 层金字塔，eps/30 iter）前向 `prev→cur` + 后向 `cur→prev`；
     保留 `|p_cur - p_back| < fb_thresh`（Isaac 默认 5.0 px；EuRoC 传 12.0 px）且不出界的点；
   - 用仍有 3D 路标的点做 `solvePnPRansac`（ITERATIVE，useExtrinsicGuess=上一帧位姿，300 iter，
     reproj 2.5 px(Isaac)/3.0 px(EuRoC)，confidence 0.999），再用 `solvePnPRefineLM` 精化；
   - 保留重投影误差 ≤ `keep_reproj_px`（Isaac 3.5 / EuRoC 5.0）的 inlier 轨迹；若 inlier ≥ 12 则接受位姿；
   - 成功时：新角点优先补到 `target_features`（Isaac 280 / EuRoC 400，单帧最多 120/150 个），
     用 SGBM 深度初始化新路标（用当前位姿变到世界系）；
   - 失败时：停在上一好位姿并保留 KLT 轨迹；连续失败 3 次 → 以最后好位姿重建地图（记录 reset）。
5. 输出 `trajectory_tum.txt`（相机位姿 T_wc；世界系=第 0 帧相机系）、`frames.csv`、`calib_used.json`、`vo_run.json`。
   **VO 二进制根本不读 gt.csv**；GT 只在 `evaluate_vo.py` 使用。

**KLT FB 阈值是实测调出来的（重要，不是拍脑袋）**：
- Isaac P0 的 RTX 帧间有可见时间噪声：即使相机几乎不动，KLT 前后向误差中位 ~2–4 px
  （probe：40→41 中位 2.0 px、41→42 2.6 px、60→61 3.2 px）；FB<1.5 会把 288 个特征砍到 <40。
  放宽到 5 px 后 100/100 帧 PnP 成功。异常轨迹（KLT 追踪崩塌）根因就是 FB 阈值过紧。
- EuRoC MH_01 是手持快速运动：相邻帧特征位移中位 2.7→15 px、p90 可达 32 px，FB 误差与位移同量级。
  FB<5 几乎全丢；用 fb=12 + 400 特征后 542/600 帧成功（见报告）。
- 见 `scripts/_probe_klt.py`、`scripts/_probe_klt_euroc.py`、`scripts/_probe_diff.py`（诊断脚本）。

### 2.2 `vio_loose`（仅 Isaac）

- 输入：`stereo_vo` 的 `trajectory_tum.txt`（相机 T_wc，世界系=第 0 帧相机系）、`imu.csv`（200 Hz）。
- 初值（无 GT）：`T_WB0 = T_WC0 * T_BS^{-1}`，`v=0`，`bg=ba=0`；
  `T_BS = cam0→body`（Isaac：R=[[0,0,1],[−1,0,0],[0,−1,0]]，t=(0.22,0.06,0.50)，均来自 calib.json）；
  VO 世界系中重力 `g_vo = R_WB0 * (0,0,−9.80665) = (0,+9.80665,0)`（body z-up 约定；不读 GT）。
- 预测：`imu::ImuPropagator` 的 15 维误差态中值传播 + F/Q（噪声密度 gyro 5e-4 / accel 5e-3，
  bias rw 1e-5 / 1e-4；先验 σpos=0.01 m、σvel=0.02、σrot=0.005 rad、σbg=5e-4、σba=5e-3）。
- 更新（每次相机帧）：把 VO 相机位姿转 body：`T_WB_meas = T_WC_vo * T_BS^{-1}`；
  残差 `y = [p_meas − p; Log(R_est^T R_meas)]`，`H = [−I 0 0 0 0; 0 0 −I 0 0]`（6×15），
  `dx = −K y`，`P ← (I−KH)P(I−KH)^T + K R K^T`，`x ← x ⊕ dx`；测量 σpos=0.01 m、σrot=0.005 rad。
- 同步：相机帧时间（0.05 s 步）处恰好是 IMU 样本（0.005 s 步）整数倍；逐 IMU 样本传播 990 步，99 次 update。
- 输出 `trajectory_vio_tum.txt`、`trajectory_vo_same_times.txt`、`trajectory_imu_openloop_tum.txt`、
  `vio_updates.csv`、`vio_loose_run.json`；评测同样用 `evaluate_vo.py`。
- **局限**：这是松耦合（pose-level）VIO，没有路标状态/联合优化/滑窗；只用于展示“IMU 预测 + VO 位姿测量”
  能跑通并量化；不要与 VINS-Fusion 的紧耦合滑窗 VIO 混同。EuRoC 没有做 IMU 融合（其 VO 世界系中
  重力方向未知，需要 VINS 式视觉惯性初始化/对齐，时间盒内未做）。

## 3. 构建与运行

```bash
# 一键（WSL distro: Codex-Calib-Noetic-20261109；约 2 分钟，含 EuRoC 600 帧约 1 分钟）
wsl -d Codex-Calib-Noetic-20261109 -e bash \
  /mnt/d/视觉仓储/xunjing/slam-research/vio_eval/stereo_vo/run_all_wsl.sh

# 手动
cd /mnt/d/视觉仓储/xunjing/slam-research/vio_eval/stereo_vo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1
B=build
# Isaac VO
$B/stereo_vo --dataset isaac --data-root ../../isaac_sim/out/warehouse_smoke_01 --out ../results/isaac_p0_vo
# Isaac 松耦合 VIO（依赖上面的 VO 轨迹）
$B/vio_loose --data-root ../../isaac_sim/out/warehouse_smoke_01 \
  --vo-traj ../results/isaac_p0_vo/trajectory_tum.txt --out ../results/isaac_p0_vio_loose
# EuRoC 前 600 帧（30 s；全序列 3682 帧约 6 分钟，未跑）
$B/stereo_vo --dataset euroc --data-root ../../datasets/Euroc/MH_01_easy/mav0 \
  --out ../results/euroc_mh01_vo_600 --max-frames 600 --fb-thresh 12 --pnp-reproj 3.0 \
  --keep-reproj 5.0 --target-features 400 --max-new 150
# 评测
python3 scripts/evaluate_vo.py --dataset isaac --data-root ../../isaac_sim/out/warehouse_smoke_01 \
  --traj ../results/isaac_p0_vo/trajectory_tum.txt --calib ../results/isaac_p0_vo/calib_used.json \
  --out ../results/isaac_p0_vo/metrics.json
```

`CMakeLists.txt`：C++17、OpenCV 4.2（core/imgproc/imgcodecs/calib3d/video）、Eigen3；
`vio_loose` 只读 include `../../stereo-inertial-iekf/include`（不修改/不重建那个项目）。

## 4. 输出与字段

- `trajectory_tum.txt`：`t tx ty tz qx qy qz qw`，**相机**位姿 T_wc（世界=首帧相机系）。
- `frames.csv`：frame,t,ok,klt_survived,pnp_corr,inliers,new_landmarks,map_size,fail_streak,reset,pnp_ms,total_ms。
- `calib_used.json`：实际使用的 fx,fy,cx,cy,baseline、R_BS,t_BS（raw cam0→body）、R1（raw→rectified 左相机）。
- `metrics.json`（evaluate_vo.py）：`ate_rmse_m`（主指标，SE3 对齐后位置误差 RMSE）、`ate_mean/median/p95/max_m`、
  `terminal_error_m`、`ate_rmse_orientation_anchored_m`、`rot_rmse_deg_orientation_anchored`（方向锚定副对齐）、
  `rot_rmse_deg`（位置 Umeyama 后的旋转误差；近直线轨迹下不可观，见报告）、`rpe_0.5s`/`rpe_1.0s`（trans/rot RMSE）、
  `ate_rmse_sim3_m`/`sim3_scale_diagnostic`（轨迹非近共线时有效，Isaac 标 null）、`gt_path_length_m`、`est_path_length_m`、
  `coverage_fraction`、`diverged_flag`。
- 结果汇总：`../results/summary.json`；主报告：`../01_self_developed_stereo_vo_report.md`。

## 5. 主要局限

1. 无 BA/滑窗/回环 → 长序列漂移，EuRoC 600 帧已见 19 次 reset 与 18 cm ATE；不是完整 SLAM。
2. 路标深度只由单帧 SGBM 视差初始化后固定（近 1–2 m 的 SGBM 误差/反光区域会带偏），无深度优化。
3. KLT 对快速运动/模糊敏感（EuRoC MH01 手持）；PnP 只有 RANSAC 门限，无特征描述子重匹配/重定位。
4. 松耦合 VIO 只在 Isaac（理想 IMU、5 s、慢速）验证；没有紧耦合 VIEKF，也没有 EuRoC VIO。
5. Isaac P0 的 IMU 近理想，纯 IMU 开环 ATE 0.9 mm 比 VO 5.4 mm 还小 → 在 P0 上不能证明“视觉提升 IMU”；
   需 P2 含噪 IMU / 真实仓库数据 + VINS 级初始化与 BA 才能评估 VIO 真正收益。
6. EuRoC 只跑了前 200 帧(10 s) 与 600 帧(30 s) 子集，**不是全序列**；与 VINS-Fusion 全序列 182 s 的 ATE 不可直接比。

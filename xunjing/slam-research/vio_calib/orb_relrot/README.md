# orb_relrot — ORB + essential 相对旋转前端（task-59；C++17/OpenCV）

**状态：** host 验证完成；**对 v12 主前端为负结果，不建议作 v12 primary**（覆盖 799/799 但链式 rotOA ~23°，B10 R_err ~180°/split 8–14°/CI 44–60ms/resid 1.2–1.6° → 全不达）。**v12 主前端用 android-build 的 KLT+相对旋转平均（out_klt_124：R_err 0.986°、split 0.658°、resid 0.477°、td −1.466ms、pairs 308；仍 > ORB-SLAM3 0.204°）**；ORB-SLAM3 仅 host 参考。详见 `../docs/ORB_RELROT_FRONTEND.md` 与 `../results/orb_relrot/README.md`。**未 Android 集成/未构建/未 prebuilt .so/未真机；夹具 synthetic；GT 只评测；未达 SLAM 级。**

## 文件
- `orb_relrot.hpp` / `orb_relrot.cpp`：核心（ORB → ratio matches → undistort → findEssentialMat(RANSAC) → recoverPose；低视差 cheirality 不足时 decomposeEssentialMat 取小角度候选；E-inlier 门限；链式 R_wc；可选多 lag SO(3) rotation averaging；SLERP 填充；rotation-only TUM）。
- `orb_relrot_cli.cpp` → `build_host/orb_relrot_cli`；`CMakeLists.txt`、`build_host.sh`（OpenCV core/imgproc/features2d/calib3d/imgcodecs + Eigen3）。
- `orb_relrot_jni.cpp` + `OrbRelrotNative.java`：**Android 集成源**（package `com.xunjing.slam.calib`，lib `orb_relrot_jni`；`nativeOrbRelativeTrajectory(fixtureDir, outDir, optionsJson)`，写 `outDir/trajectory_tum.txt` + `orb_relrot_result.json`，返回 result JSON；后台线程；无预编译 .so，可编入现有 JNI 或独立 lib）。
- `scripts/evaluate_orb_relrot.py`（GT 评测 + B10 CLI 手眼 + 目标判定）、`diag_essential.py`、`diag_chain.py`、`diag_ratio.py`、`summarize_orb_relrot.py`。
- 结果：`../results/orb_relrot/`；best ORB TUM（仍不可用，仅参考）：`../results/orb_relrot/handoff/orb_essential_adj_v2_trajectory_tum_NOT_RECOMMENDED.txt`；step4 同目录。

## 用法
```bash
bash build_host.sh
FIX=../results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s
./build_host/orb_relrot_cli --fixture $FIX --out ../results/orb_relrot/adj_s1_v2 --step 1      # 799/799; 仍需注意漂移
./build_host/orb_relrot_cli --fixture $FIX --out ../results/orb_relrot/step4_egate --step 4     # 0.2s 直连
./build_host/orb_relrot_cli --fixture $FIX --out ../results/orb_relrot/rotavg_long_s1 --step 1 --rotavg 1 --lags 1,2,4,8 --long-lags 20,40,80,160
python3 scripts/evaluate_orb_relrot.py ../results/orb_relrot/adj_s1_v2/trajectory_tum.txt ...
```
**输出约定：** 标准 TUM 8 列 `timestamp_ns 0 0 0 qx qy qz qw`（**T_wc**、q=qx qy qz qw、t=0、`sensor_timestamp_ns`、仅有效帧）；`R_rel=R_{j←i}=R_wc_i^T R_wc_j`（OpenCV recoverPose: X_j=R X_i+t）；链式 `R_wc(j)=R_wc(i)*R_rel`，`R_wc(t0)=I`。B10 CLI 可直接消费（已验证；结果见 `../results/orb_relrot/eval_orb_relrot.json`）。

## Host 结果摘要（800 帧 640×480@20fps；GT=body_gt_oracle×T_BS；B10 CLI）
| 变体 | poses | rotOA med/max(°) | B10 R_err(°) | td_err(ms) | CI(ms) | resid(°) | split(°) | 目标 |
|---|---:|---|---:|---:|---:|---:|---:|---|
| ORB-SLAM3 既有 | 799 | 0.378/0.633 | 0.202 | −0.288 | 2 | 0.067 | 0.124 | 达标（参考） |
| ORB essential adj v2 | 800 | 22.78/49.45 | 179.85 | +0.679 | 60 | 1.598 | 11.08 | 失败 |
| ORB essential step4 | 800 | 23.66/50.20 | 179.85 | −0.060 | 58 | 1.305 | 8.07 | 失败 |
| ORB essential + rotavg(long) | 800 | 23.62/44.33 | 179.83 | −2.09 | 44 | 1.177 | 11.43 | 失败 |
| ORB essential no-dist | 800 | 53.72/54.86 | 176.87 | −19.47 | 60 | 2.425 | 64.71 | 失败 |
| KLT+relrot avg（android-build，外部） | — | — | 0.986 | −1.466 | — | 0.477 | 0.658 | 当前最佳（page QC 可能 PASS；仍 > ORB-SLAM3） |
- 耗时（host）：chain 13.8–16.0 s（ORB 9–12 s + match/chain 3.7–5.0 s）；rotavg 37–46 s；未 Android 测。
- 根因：相邻帧低视差/近纯旋转 essential 退化 → 相对旋转系统高估 1.3–1.4×（累计角 385–411° vs GT 291.5°、ORB-SLAM3 318.2°）→ 链式 22–50° 漂移；homography/无畸变/step2/step4/rotavg 均不能修复。详见 `../docs/ORB_RELROT_FRONTEND.md`。

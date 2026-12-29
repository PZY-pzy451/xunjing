# ORB + essential 相对旋转前端（task-59）— host 实测结论：**不达 v12 主前端要求，不建议作 v12 primary；KLT+相对旋转平均为准**

**日期：** 2026-12-29（task-59；时间盒 45–65 min）　**范围：** 仅写 `vio_calib/orb_relrot/`、`vio_calib/results/orb_relrot/`、`vio_calib/docs/`；未改 Android、未改其他 vio_calib 结果。
**结论（先看）：** ORB+essential 在 800 帧 EuRoC 合成夹具上 **覆盖可以做到 799/799（100%）**，但 **旋转链漂移 ~23°（rotOA median 22.8°，max 49.5°）→ B10 手眼 R_err ~180°、split 8–14°、CI 44–60 ms、resid 1.2–1.6° → 全部不达目标、QC 失败**。根因是**相邻帧低视差/近纯旋转 essential 退化**导致相对旋转**系统性高估**（GT 累计相对转角 291.5°；本管线 385–411°，1.32–1.41×；ORB-SLAM3 318.2° 1.09×），链式后线性累积；homography、无畸变、rotavg（短+长 lag）均无法挽救。**推荐 v12 主前端用 android-build 的 KLT+相对旋转平均（out_klt_124：R_err 0.986°、split 0.658°、resid 0.477°、td −1.466 ms、pairs 308，page QC 可能 PASS，仍 > ORB-SLAM3 0.204°）；ORB essential 仅保留为参考/可选实验，不进 v12 主路径。** 本文件仅为 host 验证；**未 Android 集成/未 prebuilt .so/未真机**。

---

## 1. 交付物（C++17/OpenCV 源 + JNI 源 + Java 接口）
- `vio_calib/orb_relrot/orb_relrot.hpp` / `orb_relrot.cpp`：ORB（可配 nfeatures=800/fast=20/levels=8）→ BF kNN ratio .75 → `findHomography`? 不：**essential**：`undistortPoints(K,D)` → `findEssentialMat(RANSAC, .999, 1px)` → `recoverPose`；低视差 cheirality 不可靠时 `decomposeEssentialMat` 取**小角度候选**；E-inlier 门限（inliers≥25, ratio≥.30, cheirality≥3）；链式 `R_wc(j)=R_wc(i)*R_rel`；可选 `--rotavg`（SO(3) 多 lag GN：lags 1,2,4,8 + long_lags 20,40,80,160，Huber .5°，node0 固定，数值 Jacobian，回溯线搜索）；SLERP 填充（step>1）；输出 rotation-only TUM。
- `orb_relrot_cli.cpp` → `build_host/orb_relrot_cli`；`build_host.sh` / `CMakeLists.txt`（OpenCV core/imgproc/features2d/calib3d/imgcodecs + Eigen3）。
- **Android 集成源**：`orb_relrot_jni.cpp` + `OrbRelrotNative.java`（package `com.xunjing.slam.calib`，lib `orb_relrot_jni`；`nativeVersion()`、`nativeOrbRelativeTrajectory(fixtureDir, outDir, optionsJson)` → 写 outDir/TUM+JSON，返回 result JSON 字符串；后台线程调用）。**未提供预编译 `.so`**：需要 OpenCV Android 库链接；android-build 可把 `orb_relrot.cpp`+`orb_relrot_jni.cpp` 编入现有 `libmono_slam` JNI（已有 OpenCV/Eigen）或独立 lib；本轮 host-only、未 Android 测试。**因结论不推荐 v12 主路径，不建议现在花时间集成。**
- 脚本：`scripts/evaluate_orb_relrot.py`（GT 只评测 + 调 B10 `dyn_calib_cli` 并算 R_err/td/CI/split/resid）、`scripts/diag_essential.py`、`scripts/diag_chain.py`、`scripts/diag_ratio.py`（诊断/消融）。
- 结果：`results/orb_relrot/`（`adj_s1_v2`、`step2_egate`、`step4_egate`、`rotavg_s1`、`rotavg_long_s1`、`nodist_v2`、`b10_*`、`eval_orb_relrot.json`、`README.md`、`summary_orb_relrot.json`）。

## 2. Host 实测（EuRoC 800 帧 640×480@20fps 夹具；GT=body_gt_oracle×T_BS；B10=`cpp/build_host/dyn_calib_cli --traj ... --imu ... --meta ...`；GT 只评测）

| 变体 | 链/图 | poses | rotOA median/max (°) | RPE0.2 RMSE (°) | B10 R_err (°) | td_err (ms) | td CI (ms) | resid med (°) | split (°) | pairs | 结论 |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| **ORB-SLAM3 既有** | 全局 BA | 799 | **0.378 / 0.633** | 0.040 | **0.202** | −0.288 | 2.0 | 0.067 | 0.124 | 292 | 参考（达标） |
| **mono_vo 2.2（task-57）** | VO | 789 | 4.60 / 5.38 | 1.18 | 3.50–4.34 | −3.3 | 22 | 0.41–0.45 | 8.3–9.0 | 253 | 不合格（QC 拒） |
| **ORB essential adj（v2）** | 链式 | 800 | **22.78 / 49.45** | 5.37 | **179.85** | +0.679 | 60 | 1.598 | 11.08 | 333 | **失败** |
| ORB essential step2（0.1s 直连） | 链式+SLERP | 800 | 28.85 / 44.34 | 5.38 | 179.67 | −7.00 | 52 | 1.470 | 14.28 | 307 | 失败 |
| ORB essential step4（0.2s 直连） | 链式+SLERP | 800 | 23.66 / 50.20 | 5.19 | 179.85 | −0.060 | 58 | 1.305 | 8.07 | 289 | 失败 |
| ORB essential adj + rotavg（1,2,4,8） | SO(3) avg | 800 | 23.29 / 44.80 | 5.31 | 179.62 | −2.00 | 44 | 1.195 | 11.73 | 310 | 失败 |
| ORB + rotavg + long（20,40,80,160） | SO(3) avg | 800 | 23.62 / 44.33 | 5.30 | 179.83 | −2.09 | 44 | 1.177 | 11.43 | 311 | 失败 |
| ORB essential 无畸变（use-dist 0） | 链式 | 800 | 53.72 / 54.86 | 4.48 | 176.87 | −19.47 | 60 | 2.425 | 64.71 | 315 | 失败 |
| **KLT+相对旋转平均（android-build out_klt_124）** | avg | — | — | — | **0.986** | **−1.466** | — | **0.477** | **0.658** | 308 | **当前最佳本机前端（page QC 可能 PASS；td/resid 略超目标 <1ms/<0.4°；仍 > ORB-SLAM3）** |

- 目标：R_err<1.5°、|td_err|<1ms、split<2°、CI≤12ms、resid median<0.4°。**ORB essential 全部不达**；KLT 0.986° / −1.466ms / 0.658° / 0.477°（td 1.47ms、resid 0.48° 仍略高；以 android-build/page QC 为准）。ORB-SLAM3 是 host 精度参考，但设备上无 ORB-SLAM3。
- 覆盖：ORB essential adj **ok=799/799 直接对**（800 poses；GT 匹配 778/800，匹配率 97.7%；与 ORB-SLAM3 778/799 相当）→ **失败不是覆盖率问题，而是旋转质量**。耗时（host WSL，单次）：ORB 9.1–12.0 s + match/chain 3.7–5.0 s = **13.8–16.0 s（chain）**；rotavg 总 **37–46 s**（含短+长约束 GN 21–31 s）；均比 mono_vo（14.5s）慢或相近。内存未测（dense GN ~2400×2400 ≈ 46 MB）。Android 未测。
- 覆盖失败排查：初版 `recoverPose` cheirality 门限（inliers≥25, ratio≥.30）只接受 151/799（后 390/799）；诊断显示 findEssentialMat E-inlier 很高（137–736，ratio 0.6–0.9）但 recoverPose cheirality 常 0–30 → 改用 **E-inlier 门限 + cheirality≥3 + 低视差 fallback（decompose 取小角度候选）** 后 **799/799 全通过**；链漂移仍在。故覆盖率问题已解决，**旋转系统偏差不可通过门限/参数消除**。

## 3. 根因（如实，数据支撑）
1. **低视差/近纯旋转 essential 退化**：相邻帧 0.05 s、手持 EuRoC 平移小；findEssentialMat 找到高 E-inlier（~70–90% 匹配）但 recoverPose 的 cheirality 仅 0–30（t 方向不可观）；E 分解 R 对噪声敏感，**相对旋转幅度系统性高估**。
2. **累计角度对账**：GT（778 个 GT-matched 相邻步）累计相对转角 **291.5°**；ORB-SLAM3 318.2°（1.09×）；**本 ORB essential 链 385.4–411.3°（1.32–1.41×）**。分档：GT 0.2–0.5° 档 mean .349° → ORB essential .629°（1.8×）；0.5–1.0° 档 .726→1.025°（1.41×）；1–2° 档 1.321→1.547°（1.17×）；GT<0.1° 静态步两者都 ~0.03–0.06°。**中速旋转段明显过转 → 链式线性累积 22–50°**；rotavg 用多 lag（含 1–8 s 长约束）只把 cost 0.23→0.12，rotOA 仍 23.6°（一致偏差无法被平均消除）。
3. **homography 更差**（Python 诊断，800 对）：`findHomography` + polar(K⁻¹HK) 链 rotOA median **55.7°**；`decomposeHomographyMat` 取最小角候选 17.46°（max 44.4°）→ 仍远不达标；H 受平移视差污染、纯旋转假设不成立。**无畸变 essential** 更差（53.7°）→ 需保留 undistort。**step2/step4 直连** 23.7–28.9° → 拉长 lag 不解决；**rotavg/长约束** 不解决。
4. **ORB-SLAM3 0.378°** 靠全局地图点+局部 BA+回环，不是单靠 essential 相对旋转；其累计角度也有 1.09×噪声级偏差但无系统漂移。
5. **B10 R_err~180° 的含义**：输入轨迹朝向漂移 22–50°，手眼 R 估计已完全错误（~180° 翻转/无意义），split 8–14°、CI 44–60ms、resid 1.2–1.6° → **不可用于 R/td**；不是“接近目标”。
6. **KLT 为什么好**：追踪相邻帧的连续特征（对极几何更稳、视差信息更连续）+ 相对旋转平均（android-build 实现），R_err 0.986°、split 0.658°、resid 0.477°、td −1.466ms；虽仍 > ORB-SLAM3 0.204°、td/resid 略超目标，但已是当前手机可用的最佳前端 → **v12 主路径用 KLT**；ORB essential 停调参、仅保留参考实现。

## 4. 建议 / 不做什么
- **不要把 ORB essential 作为 v12 主前端**；不建议为它继续调 ORB/RANSAC/homography/rotavg（负结果已复现多组）。
- **v12 主路径：android-build 的 KLT+相对旋转平均**（out_klt_124：R_err 0.986°、split 0.658°、resid 0.477°、td −1.466ms、pairs 308；page QC 可能 PASS，仍 > ORB-SLAM3 0.20°，需在报告中如实）；**ORB-SLAM3 只是 host 参考**（设备不可得）。
- 若未来重新探索 ORB 旋转：需要**全局/滑窗 BA 或关键帧地图点 PnP（ORB-SLAM3 式）**，而不是链式 essential；或做**离线偏置校准/更可靠的旋转估计（例如结合 IMU 陀螺角速度积分做旋转先验，注意时延）**；本轮未做。
- 代码/接口保留：`orb_relrot.hpp/.cpp/CLI/JNI/Java` 可编译/复用；默认参数不保证可用（见结果）；**无 prebuilt .so**。**未 Android 集成/未 AVD 实测**；未真机；夹具 synthetic；单次 800 帧；GT 只评测；未达 SLAM 级。

## 5. 复现
```bash
cd vio_calib/orb_relrot && bash build_host.sh
FIX=../results/dynamic_capture_test/fixture/xunjing_dynamic_calib_synthetic_euroc_40s
# 最佳 ORB 覆盖链（仍漂移；负结果）
./build_host/orb_relrot_cli --fixture $FIX --out ../results/orb_relrot/adj_s1_v2 --step 1
./build_host/orb_relrot_cli --fixture $FIX --out ../results/orb_relrot/step4_egate --step 4
./build_host/orb_relrot_cli --fixture $FIX --out ../results/orb_relrot/rotavg_long_s1 --step 1 --rotavg 1 --lags 1,2,4,8 --long-lags 20,40,80,160
python3 scripts/evaluate_orb_relrot.py ../results/orb_relrot/adj_s1_v2/trajectory_tum.txt ../results/orb_relrot/step2_egate/trajectory_tum.txt ../results/orb_relrot/step4_egate/trajectory_tum.txt ../results/orb_relrot/rotavg_s1/trajectory_tum.txt ../results/orb_relrot/rotavg_long_s1/trajectory_tum.txt ../results/orb_relrot/nodist_v2/trajectory_tum.txt
# 诊断
python3 scripts/diag_essential.py; python3 scripts/diag_chain.py; python3 scripts/diag_ratio.py
```
相关：`../REPORT_DYNCAP_TRAJ.md`、`../docs/ANDROID_V11_DYNCAP_TRAJ.md`（mono_vo 4.34° 对照）、`../results/dynamic_capture_test/run_50hz_orb/`（ORB-SLAM3 参考）、`../results/orb_relrot/README.md`。

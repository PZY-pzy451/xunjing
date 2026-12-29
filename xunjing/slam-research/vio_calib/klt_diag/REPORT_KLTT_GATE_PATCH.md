# task-63 报告：gyro 幅值门控 KLT + B10 f_scale=0.002 — Android 可集成补丁（host 验证，供 v14 A/B）

**日期：** 2026-12-29（task-63；时间盒 30–45 min）　**写入范围：** 仅 `vio_calib/klt_diag/`、`vio_calib/results/klt_diag/`；**未改 Android**（Android 源码只读复制到 `klt_diag/patch/orig` 作 diff 基准）。
**交付：** `klt_diag/patch/v14_klt_gate.diff`（4 文件 unified diff；已 dry-run/apply 验证可干净应用）+ `patch/patched/` 全文 + `patch/orig/` 基准 + `patch/PATCH_README.md`（如何应用/接口/定义/参数/回滚）；host 验证 `results/klt_diag/gate_patch_host_results.json`、`handoff/`（g10/g25 TUM+config）、`README_KLTT_GATE_PATCH.md`、`summary_klt_gate_patch.json`。
**结论（先看）：** 补丁按 task-61 最近达标配置实现：**gyro 幅值门控（g10 = 10°、g25 = 25°；不是 0.10/0.25 rad）+ B10 `f_scale_rad=0.002`**；host 复测与 task-61 一致：
- **g25 + f.002（推荐 primary）**：pairs 299、**R_err 0.598°、td_err +0.48 ms、split 1.756°、resid med 0.419°、p90 1.687°、CI 24 ms、converged true**；R/td/split/p90 过，**CI 24>12、resid .419 略>0.4**（page v12 曾让 resid med .479 pass → resid 预计可过；**CI 仍需 vio-calib bootstrap CI 任务**）。
- **g10 + f.002（备选）**：pairs 307、**R_err 0.362°、td_err −0.34 ms、split 0.725°、resid med 0.438°、p90 2.780°、CI 29 ms、converged true**；仅 CI（29）与 resid（.438）未达严格目标。
- **无 f_scale/无门控的 v13 基线仍 FAIL**；**只有 CI≤12 ms 无一配置达到（24–29 ms）** → **v14 保守判定：若 bootstrap CI 仍宽，则仍 FAIL+raw 诊断，不降阈值**；本补丁不保证 PASS，只是把 R/td/split/resid/p90 拉到目标附近，供 v14 设备 A/B（保留 v13 无门控对照）。
- **未在设备运行**；host 验证用现有 host `klt_relrot_avg` 原型（同一 gate 定义；只读调用）生成 g10/g25 轨迹 + B10；device KLT 原始边未导出，**设备上 gate 收益只能通过 v14 A/B 实测**（device 比 host 更抖，预期受益更大；但可能 gate 比例不同）。补丁 JNI 已用 stub JNI/Android 头做 `g++ -fsyntax-only` 通过；**未真正 NDK/Android 构建/未 APK/AVD 测试**。

---

## 1. 门控定义（精确，已对照 host `klt_relrot_avg.cpp` 源码）
- **量纲：`gateDeg` 是“度”（deg）**。`g10 = 10.0°`、`g25 = 25.0°`（**不是 0.10/0.25 rad**；host 参数是 `... huber gateDeg rotMode`，gateDeg 以度传入，比较 `std::abs(a - ga) > gateDeg`）。`gateDeg<=0` 关闭。
- **edge 级**（不是 keyframe）：每条候选相对旋转边 (i, j) 在 `nativeStep`/host edge 创建时判定；若被拒则该边不进边表（后续 SO(3) averaging/BFS 不受影响）。**在 averaging 之前过滤等价**（host 即 edge 创建时过滤，为对齐 host 结果，补丁同样在创建时）。
- **camera 角 `a`** = essential 得到的 `R_rel`（cam_j←cam_i）的旋转角 `angDeg(R)`（度）。
- **gyro 角 `ga`** = 偏置校正后陀螺矢量积分在 [frame_i, frame_j] 上的**矢量模长角**（度）：
  1. `gyroT`（秒）与 `gyroVals`（rad/s，Android `d.gyroT`/`d.gyro`：`ts/1e9` 秒与 x,y,z）；
  2. 采样间隔 `dt≈mean(diff(gyroT))`（50Hz→~0.02s）；`nw=max(5, round(1.0/dt))`（约 1 s 窗）；
  3. 以步长 `max(1,nw/4)` 滑窗，取**窗口内方差和最小**的 1 s 窗均值为静态零偏 `bias`（与 host `gbias` 一致；未用 B10 bias）；
  4. 累积 `gcum[k]=Σ_{m≤k} ((g[m]-bias)+(g[m-1]-bias))*0.5*dt_m`（矢量梯形积分，rad）；
  5. `ga = |gcum[ib]-gcum[ia]| * 180/π`，其中 `ia=lower_bound(gyroT, ts_i*1e-9)`、`ib=lower_bound(gyroT, ts_j*1e-9)`（端点=帧 `sensor_timestamp_ns`；clamp 到有效范围；`tb<ta` 交换）。
- **判定**：`if (ga > 0 && |a - ga| > gateDeg) reject edge`。
- **仅用 gyro 幅值角**（不拆轴、不用 td/方向）；不改变 ORB/KLT/RANSAC/averaging 其它任何逻辑；不降阈值、不改 B10 QC。

## 2. 补丁内容（`patch/v14_klt_gate.diff`；从 `xunjing/android` 目录 `patch -p1 < .../v14_klt_gate.diff`；已 dry-run+apply 验证与 patched 副本 md5 一致）
1. **`app/src/main/cpp/klt_relrot_jni.cpp`**
   - `KltHandle` 新增 gate 状态：`frameTsNs`、`gyroT/gyroVals/gyroCum`、`gateDeg`、`gyroBias`、`gyroReady`、`gateCount/failGate/gateDiffSum`；
   - 新增 `buildGyroGate()`（bias+积分，纯 C++/OpenCV）与 `gyroAngleDeg()`（lower_bound 端点）；
   - `nativeStep`：在 `if (a>maxAng)` 后、`Edge e; ... push_back` 前按上述定义 gate；`continue` 拒边；
   - `nativeStats` JSON 增 `gate_deg/gate_enabled/gyro_ready/gate_candidates/gate_rejected/gate_mean_abs_diff_deg`（便于 v14 设备核对 gate 生效）；
   - 新 JNI：`nativeSetFrameTs(long h, long[] tsNs)`（全部帧 sensor ts，步进前一次）；`nativeSetGyro(long h, double[] tsSec, double[] gx, double[] gy, double[] gz, double gateDeg)`（秒/rad/s/度；内部算 bias+积分；返回 1=ready）；**未调用时 gate 关闭，原 v12/v13 行为完全不变**。
2. **`KltRelRotNative.java`**：新增 `nativeSetFrameTs` / `nativeSetGyro` 两个声明（原方法签名不变）。
3. **`OnDeviceCalibActivity.java`**
   - 常量区新增 `KLT_GATE_DEG = 25.0`（g25 推荐；改 10.0 即 g10；0 关闭）、`B10_OPTIONS_JSON = "{\"f_scale_rad\":0.002}"`；
   - `runKltAttempt`：nativeCreate 后、解码循环前，`allTs[i]=d.frames.get(i).tsNs` → `nativeSetFrameTs`；从 `d.gyroT`/`d.gyro` 拆 `gx/gy/gz` → `nativeSetGyro(h,d.gyroT,gx,gy,gz,KLT_GATE_DEG)`；日志 `ODC_KLT_GATE requested/ready/gyroN`；
   - B10 调用 `nativeCalibrateFromStrings(..., B10_OPTIONS_JSON)`（原 `"{}"`）；
   - KLT config JSON 增 `gyro_gate_deg`、`b10_f_scale_rad`；TUM 注释标注 v14 gate；其余不变。
4. **`OnDeviceHandEye.java`**：`F_SCALE` **0.02 → 0.002**（Java fallback / C++ vs Java cross-impl 对照与 C++ B10 f_scale 对齐；**建议随补丁一起改**，否则 cross_impl_qc 可能因两边尺度不同仍判不稳）。
5. **B10 `f_scale_rad=0.002` 无需改 `.so` 源码**：`vio_calib/cpp` B10 已支持 options JSON `{"f_scale_rad":0.002}`（`dyn_calib.hpp Options::f_scale_rad`；`dyn_calib.cpp` `options_from_json` 读取 `f_scale_rad`；host `dyn_calib_cli --options-json '{"f_scale_rad":0.002}'` 已实跑）；Android `DynCalibNative.nativeCalibrateFromStrings(..., optionsJson)` 直接透传 → **只需把 `"{}"` 换成该字符串**。若设备 `.so` 是旧版导致 result `options.f_scale_rad` 仍为 0.02：用 `vio_calib/cpp/build_android_jni.ps1` 重建 `libdyn_calib_jni.so`（源码已在，无改动）；**先看 v14 result.json `options.f_scale_rad` 确认 0.002 生效**。
- 回滚：v13 无门控/无 f_scale 对照 = `KLT_GATE_DEG=0`（或不调用 nativeSetGyro）+ `B10_OPTIONS_JSON="{}"`+ `F_SCALE=0.02`；补丁默认只有在 Java 调用 `nativeSetGyro(...,>0)` 才启用 gate；**建议 v14 同时保留一个“v13 配置对照按钮/入口”**（task 要求）。**未改 Android 目录**。

## 3. Host 复测（g10/g25 + B10 f_scale；GT T_BS 仅算 R_err；`results/klt_diag/gate_patch_host_results.json`）
轨迹来源：host `klt_relrot_avg`（lags 1,2,4；nfeat 800；fbMax 2.0；minInl 25；ransac 1.5；maxAng 45；sweeps 300；huber 1.0；gate 10°/25°；rotMode 0）→ TUM 在 `results/klt_diag/handoff/klt_g10_trajectory_tum.txt` / `klt_g25_trajectory_tum.txt`；B10 host CLI `--lag 0.2 --options-json '{"f_scale_rad":X}'`。

| gate | f_scale | pairs | R_err° | td_err ms | split° | resid med° | p90° | CI ms | conv | 目标（R/td/split/res/p90/CI） |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| **g25** | .020（旧默认） | 299 | 1.451 | +0.59 | **2.102** | .431 | 1.690 | 31 | T | 缺 split、CI |
| **g25** | .005 | 299 | .833 | +.62 | 1.761 | .423 | 1.691 | 25 | T | 缺 CI、resid 略>0.4 |
| **g25** | **.002（推荐）** | 299 | **.598** | **+.48** | **1.756** | **.419** | **1.687** | **24** | T | **缺 CI（24）、resid 略>0.4** |
| g25 | .002 lag .25 | 337 | .620 | −.12 | 1.879 | .479 | 1.803 | 24 | T | 缺 CI、resid |
| **g10** | .020 | 307 | 1.043 | −.31 | .764 | .463 | 2.743 | 39 | T | 缺 CI、resid |
| **g10** | .005 | 307 | .602 | −.26 | .632 | .442 | 2.778 | 31 | T | 缺 CI、resid |
| **g10** | **.002（备选）** | 307 | **.362** | **−.34** | **.725** | **.438** | **2.780** | **29** | T | **缺 CI（29）、resid 略>0.4** |
| g10 | .002 lag .25 | 339 | .638 | −.55 | 1.232 | .534 | 2.942 | 30 | T | 缺 CI、resid |
- **g25 vs g10**：g25 的 CI 更低（24 vs 29）、resid 更低（.419 vs .438）、p90 更低（1.687 vs 2.78）、split 1.756（<2）；g10 的 R_err/split 更小（.362/.725）但 CI 29、resid .438、p90 2.78。**推荐 g25 primary**（更均衡、CI 最低）；g10 作 alt 对比。F_scale=.002 明显优于 .02/.005（R_err/td/CI 改善）。
- **CI≤12 ms 仍无一配置达到**（最低 24 ms）；resid med 最低 .419°（严格目标<0.4 差 0.019°；page v12 设备 resid .479 判 pass → 预计 .419/.438 可过，但以 page 为准）。**不降阈值、不截断 td 范围**。
- **设备预期（若 gate 在设备上如 host 生效）**：R_err ≈0.4–0.9°、td_err ≈0.3–1 ms、split ≈1.0–1.9°、resid med ≈.42–.45°、p90 ≈1.7–2.8°、CI ≈24–30 ms（**CI 仍 >12 → 仍 FAIL，除非 bootstrap CI 任务改动 CI 判定/估计**）；**这是推断，不是设备结果**。设备 v12 无门控基线：R_err 1.168、td −5.0、split 2.249、resid .479、p90 3.588、CI 45、conv False。
- **设备上 gate 是否有效不可直接 host 验证**：设备原始边/内点未导出；device KLT 比 host 更抖（RPE0.2 2.48 vs 1.84°；device-vs-host 朝向差 median 29.8°/max 57.1°）→ gate（按 gyro 幅值剔 outlier 边）**预期受益可能更大**，但拒绝比例、bias 窗口、端点对齐可能与 host 不同；**必须 v14 A/B（v13 无门控对照）**。若 v14 反而 split/R 变差 → 回滚 `KLT_GATE_DEG=0` / `f_scale=0.02`，如实记录。

## 4. 验证 & 限制
- 已验证：`patch -p1` dry-run/apply 在 temp Android 树通过，apply 后 md5 与 `patch/patched/*` 一致；patched `klt_relrot_jni.cpp` 用 host g++ + stub `jni.h`/`android/log.h` + OpenCV `-fsyntax-only` 通过（**非真实 NDK/Android 编译**）；host gate 算法结果来自只读调用既有 host 原型 binary（与补丁同定义）并经 B10 f_scale 参数实测。
- 未做/限制：**未改 Android、未编译 APK/NDK、未 AVD/真机运行 v14**；**不能 host 侧直接对设备 TUM 应用 gate**（无原始边）；未做多次重复；合成夹具；CI 由 vio-calib bootstrap 任务处理；**本补丁不保证 PASS**；不降阈值、不伪造成绩；若 CI 仍宽 → 仍 FAIL+raw 诊断（v13 透明化保留）。
- 下一步：v14 设备 A/B（g25 primary、g10 alt、v13 对照）→ 看 `ODC_KLT_GATE ready=1`、stats `gate_rejected/gate_mean_abs_diff_deg`、设备 split/resid/p90/td/CI；若 gate 后 R/td/split/resid/p90 达 host 预期但 CI 仍 24–30 → 等/配合 bootstrap CI 任务；若设备 gate 后仍差 → 回滚并转 gyro 轴/VIO/BA 方向。

## 5. 文件
- 补丁/说明：`klt_diag/patch/v14_klt_gate.diff`、`klt_diag/patch/PATCH_README.md`、`klt_diag/patch/{orig,patched}/`、`klt_diag/patch/stub/`；分文件 diff：`klt_diag/patch/*.diff`。
- Host 验证：`results/klt_diag/gate_patch_host_results.json`、`handoff/klt_g10_trajectory_tum.txt`、`handoff/klt_g25_trajectory_tum.txt`、`handoff/klt_gate_config.json`、`handoff/b10_g*/`；脚本 `klt_diag/scripts/verify_gate_handoff.py`；总结 `results/klt_diag/summary_klt_gate_patch.json`、`README_KLTT_GATE_PATCH.md`；本报告。
- 既有 task-61：`REPORT_KLT_DEVICE_DIAG.md`、`summary_klt_diag.json`、`diagnosis_klt.json`（仍有效）。
- 只读引用（未改）：`android/app/src/main/{cpp/klt_relrot_jni.cpp,java/com/xunjing/slam/{KltRelRotNative,OnDeviceCalibActivity,OnDeviceHandEye,DynCalibNative}.java}`、`android/build-logs/.../klt_relrot_avg.cpp`、`vio_calib/cpp/*`、`vio_calib/results/dynamic_capture_test/*`、设备 v12 TUM。

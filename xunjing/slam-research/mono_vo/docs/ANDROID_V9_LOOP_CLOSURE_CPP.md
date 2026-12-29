# mono_vo 2.2 — C++17 回环后处理库/CLI（候选/PnP/Sim3/位姿图）— Android v9 集成说明（task-53）

> **状态：** C++17 离线回环后处理库 **已实现并在 host 复现 task-49 Python 结果**（EuRoC600：27 loops 完全一致、whole ATE 146.88→**40.82 mm**；Sim3-only 37.95 mm）；CLI `mono_vo_loopclosure_cli` 可 host 运行。**未集成 Android v9 / 未构建 / 未真机或 AVD 实测**；本轮只给接口/文件/使用方式/耗时与风险。
> **极其重要：** 这是**离线后处理**（读取已记录的 loop DB + baseline 轨迹，输出修正轨迹）；**不是在线闭环**。`MonoVoEngine` **未改**（仍 2.2.0；`--loop-closure 1`/`enable_loop_closure` 只记录 loop DB、不改 VO 轨迹；**无**在线候选/Sim3/图优化/地图更新/回灌）；默认 OFF。C++ 库**不读 GT**；ATE/RPE 仅 host 评测用 GT。
> 报告：`../REPORT_LOOPCLOSURE_CPP.md`；结果：`../results_loopclosure_cpp/README.md`；Python 参考：`../REPORT_LOOPCLOSURE.md`。**未达 SLAM 级**；不要宣称在线回环或 Android 精度。

## 1. 需复制的文件 / 构建（Android）

- 新增 2 文件：`include/mono_vo_loop_closure.h`、`src/mono_vo_loop_closure.cpp`（C++17；依赖 **OpenCV core/calib3d/features2d + Eigen3 header-only**——与 v7 已链接的相同；无新依赖）。
- 现有 `include/mono_vo_engine.h` + `src/mono_vo_engine.cpp`：若要在设备上**记录 2.2 loop DB**，需更新到 2.2.0（v7 是 2.1；`--loop-closure`/`enable_loop_closure`/`saveLoopDB` 在 2.2）；若只做“加载 host 600 loop DB 离线跑闭环”，**不需要**改 engine（只需把新 2 文件编进 native 库，或单独编译模块）。
- CMake（Android 的 `mono_slam` 目标）：把 `src/mono_vo_loop_closure.cpp` 加入源文件（或单独 static lib 链接 `xunjing_mono_vo`）；确保 include dir 含 `mono_vo/include`、OpenCV features2d、Eigen include。host CMake 已把该 cpp 加入 `xunjing_mono_vo` 并新增 executable `mono_vo_loopclosure_cli`。
- CLI 仅 host/调试：`tools/mono_vo_loopclosure_cli.cpp` → `mono_vo_loopclosure_cli`。Android 可直接调库（推荐），不必编 CLI。
- host 验证：`cmake --build build -j1` 通过；默认 `mono_vo_cli` 600 帧 SHA 仍=`b44ccde…`=task-15（回归）。

## 2. 库 API（C++ / 可包 JNI）

```cpp
#include "mono_vo_loop_closure.h"
using namespace xunjing::mono_vo;   // namespace xunjing::mono_vo

MonoVoLoopClosureOptions opt;        // 默认=task-49 Python 参数；optimize=false 仅 Sim3
MonoVoLoopClosureResult res; std::string err;
bool ok = monoVoRunLoopClosureFiles(
    loop_db_path, frames_csv_path, traj_tum_path, calib_json_path,
    out_dir, opt, &res, &err);
// res: loop_db_kfs, tracked_kfs, candidate_pairs, verified_pairs, accepted_loops,
//      loops[] {old_frame,new_frame,old_seg,new_seg,cross_seg,matches,inliers,inlier_ratio,rms_px},
//      segment_scale_to_ref0{seg:scale}, graph_nodes, odom_edges, loop_edges,
//      graph_cost_before/after, optimized, runtime_ms, output_tum, output_json, error
```
- **输入（必须来自同一次 baseline run）**：`loop_db.bin`（`MOEV2LOP` v1，`mono_vo_cli --loop-closure 1` 产出；600 帧 5.185 MB）；`frames.csv`（frame/t/state/pose_valid/segment_id）；`trajectory_tum.txt`（baseline 556 pose-valid 行，时间顺序/TUM）；`calib_used.json`（读取 `geometry_K`）。
- **输出（写入 `out_dir`）**：`trajectory_tum.txt`（修正轨迹，时间戳/行数同 baseline）、`frames.csv`、`calib_used.json`（拷贝，方便 evaluator）、`loopclosure_cpp.json`（loops/Sim3/对齐 scale/pose graph/cost/runtime）。GT 不在输入/输出中。
- 错误：坏 magic/版本/截断/输入缺失/行数或时间戳不匹配 → 返回 `false`、`res.error` / `*err`（不抛；OpenCV 异常被捕获）；不写爆炸输出。`out_dir` 通过 `mkdir -p` 创建（Android 请传已存在且可写的 App 私有目录更稳妥；未用 `std::filesystem`）。
- 纯文件 API、无全局状态；**可在后台线程调用**（OpenCV 内部会多线程：host 123% CPU）；不修改输入；不触碰引擎/地图/VO 状态。重复调用安全（独立）。
- 可选 JNI 封装（建议）：`nativeRunLoopClosure(dbPath, framesPath, trajPath, calibPath, outDir, optimize)` → 返回 summary JSON 字符串或 bool + 读取 `loopclosure_cpp.json`；**无需改 `nativeProcess/nativeProcessWithBoxes`**；不改变默认 VO 流程。

## 3. 建议的 Android v9 验证路径（本轮未做）
**路线 A（推荐先做；不需 Android 记录 loop DB）**：把 host 跑的 600 帧产物 push 到设备 App 私有目录（总计 ~5.4 MB）：`loop_db.bin` 5,185,000 B + baseline `frames.csv` 154,331 B + `trajectory_tum.txt` 59,974 B + `calib_used.json` 523 B。后台线程调 `monoVoRunLoopClosureFiles(..., outDir, opt, ...)`。预期（与 host 同一输入一致）：**accepted_loops=27**、candidate=2603、verified=47、segment scales {0:1.0, 1:0.9256, 2:1.7370}、pose graph nodes 95/odom 92/loops 27、cost 2.0304→0.6239、输出 556 行 TUM；host 正确输出见 `results_loopclosure_cpp/euroc_600_loopclosed_cpp/`（可对比位置，容差 ~1e-4 m；device 浮点/OpenCV 版本可能带来细微差异，如实记录）。**Android 无 GT → 不计算/不宣称 ATE/RPE**；可核对 loops/scale/cost/轨迹连续性。
**路线 B（设备自己建 loop DB）**：需先把 2.2 engine + `enable_loop_closure=true`/`saveLoopDB` 接入 Android（v7 是 2.1）；**120 帧回放很可能 0 loops**（同段需 gap≥70 帧 + 路径≥3.5×median + 非静止；跨段需 reset 且两端运动；120 帧仅 2 个 60 帧窗口，通常无候选）→ 只能验证“DB 写入/读取、0 loops 时原轨迹不变、耗时”；要真实闭环需要 **600 帧级回放 + 多次 reset/回访** 或加载 host 600 loop DB。**不建议在 UI 线程跑**；可接受 120 帧下 0 loops 的结果，但不要声称闭环成功。
**路线 C（以后）**：in-memory API、候选索引/并行、在 Android 端直接跑在线闭环——未做。

## 4. Host 实测（task-53；EuRoC600；供 v9 预期与性能评估）
- 复现：**同一 loop DB（5.185 MB）**；候选 **2603=2603**、验证 **47=47**、接受 **27=27**、闭环集合完全相同；inliers 最大差 **0**、RMS 最大差 **0.00049 px**；GT 真伪 **27/27 宽松真、18/27 严格真、0 false**（与 Python 相同）；Sim3 seg1→0 **0.9256**、seg2→0 **1.7370**（同）；GN cost **2.0304→0.6239**（同）。
- 闭环前后（官方 evaluator，GT 只评测）：before whole ATE 146.88 mm → **C++ after (Sim3+PG) 40.82 mm（−72.2%）**、RPE1s 84.06→**46.59 mm（−44.6%）**/旋转 3.784→**2.656°**、rotOA 12.222→**5.348°**、terminal 98.39→**19.42 mm**；seg 44.92/43.55/21.51 mm。**C++ Sim3-only**：ATE **37.95 mm**、RPE1s 51.31 mm/1.376°、rotOA 7.139°、terminal 10.56 mm；seg 45.25/44.85/6.88 mm。→ 与 Python 参考**逐项相同**（到打印精度）；C++ vs Python corrected TUM 位置差 median 8.8e-8 m、max 1.27e-5 m、rot max 0.0029°。
- **耗时/内存（host WSL 单次）**：C++ CLI wall **25.33 s**（user 31.21 s；123% CPU）；**Sim3-only 25.21 s → 位姿图/写回增量 ≈ 0.15 s**；其余 ~25 s 为 loop DB 读入 + 2603 对 BF 匹配 + 47 次 PnP-RANSAC/LM；**峰值 RSS 26,200 KB（~25.6 MiB）**；loop DB 5.185 MB；Python 参考 ~29.35 s（C++ 约快 14%）。**25 s/600 帧不适合实时/手机 UI**；Android 真机耗时未测；120 帧若 0 loops 会快很多（候选少）。
- 已知限制（同报告）：仅 EuRoC600 单次/短程回访多（6 条静止尾段、9 条非严格真）；位姿图并非全面优于 Sim3-only；不更新地图/不回灌 VO；无在线闭环；C++ 与 Python 有极小数值路径差；传播沿用 Python 未缩放相对平移近似；**未达 SLAM 级**。

## 5. Android v9 检查清单（若 lead 派任务）
1. 复制 2 新文件 +（如要设备记录 loop DB）2.2 engine 2 文件；CMake 把 `mono_vo_loop_closure.cpp` 加入 native target；确认 features2d/Eigen include（v7 已具）；编译通过。
2. 路线 A：push host 600 四件套到 App 目录 → `monoVoRunLoopClosureFiles`（后台线程；outDir 可写）→ 校验 `loopclosure_cpp.json`：accepted_loops=27、candidate=2603、verified=47、scales .9256/1.7370、cost 2.0304→0.6239、输出轨迹 ~556 行；与 host TUM 比对（容差按设备/OpenCV 版本记录）；记录耗时/内存（host: 25 s/26 MB）。
3. 路线 B：120 帧 loop DB 预期 0 loops（如实报告）；若要让设备产生可闭环 DB，用 600 帧回放或预置 host 600 DB；默认 OFF；UI 必须说明是离线后处理、不实时、无 GT 精度、为实验特性。
4. 回归：`mono_vo_cli`/旧 v7 默认路径不变（host SHA 已验证）；新库不改变任何 process 行为；无 crash（坏文件/缺失文件 error）；线程/内存（26 MB）在 AVD/真机测。
5. 不对外宣称：在线回环、Android ATE 改善、SLAM 级、全序列/真机性能——均未验证。

---
相关：`../REPORT_LOOPCLOSURE_CPP.md`、`../results_loopclosure_cpp/README.md`、`../docs/ANDROID_V8_LOOP_CLOSURE.md`（离线 Python 管线/算法说明）、`../REPORT_LOOPCLOSURE.md`。

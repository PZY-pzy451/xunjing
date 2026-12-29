# mono_vo 2.2 · task-53 报告：回环后处理 C++17 库/CLI（候选/PnP/Sim3/位姿图）— EuRoC600 复现

**日期：** 2026-12-29（task-53，时间盒 ~55–75 min）　**范围：** 只写 `xunjing/slam-research/mono_vo/`；旧 `results/`、`results_robust/`、`results_slam/`、`results_loop/`、`results_loopclosure/` 未改；新结果 `results_loopclosure_cpp/`。
**交付：** C++17 库模块 `include/mono_vo_loop_closure.h` + `src/mono_vo_loop_closure.cpp`（编入 `xunjing_mono_vo` static lib）；离线 CLI `tools/mono_vo_loopclosure_cli.cpp` → `build/mono_vo_loopclosure_cli`；脚本 `scripts/evaluate_loopclosure_cpp.py`、`scripts/summarize_loopclosure_cpp.py`；文档 `docs/ANDROID_V9_LOOP_CLOSURE_CPP.md`。
**诚实边界：** 这是**离线后处理 C++ 移植**（库/CLI，可由 Android 调用）；**未做引擎内在线闭环**（`MonoVoEngine` 2.2.0 仍只在 `--loop-closure 1` 时记录 loop DB，不改轨迹；无在线检测/图优化/地图更新/回灌）；**未构建/未实测 Android v9**；仅 EuRoC600 单次、复用 task-49 同一 `loop_db.bin`；GT 仅用于评测（C++ 库/CLI 不读 GT）；未达 SLAM 级。

---

## 0. 结论摘要

1. **C++17 完整移植 task-49 离线回环管线**（loop DB 读取 → 部署候选过滤 → ORB BF 匹配+PnP-RANSAC/LM → NMS → 跨段 Sim3（旋转聚类+Umeyama+残差门限）→ 6-DoF GN 位姿图（数值 Jacobian+回溯线搜索）→ 轨迹修正 → corrected TUM + JSON）。
2. **EuRoC600 同一 loop DB 完全复现 Python 结果（对账一致）**：
   - 候选 **2603 = 2603** → PnP 验证 **47 = 47** → NMS 接受 **27 = 27**；**27 条闭环集合完全相同**（old/new frame、old/new seg 全等）；inliers 最大差 **0**；RMS 最大差 **0.00049 px**；GT 真伪：**27/27 宽松真、18/27 严格真、0 false**（与 Python 相同）。
   - 跨段 Sim3：seg1→seg0 **0.9256**（3 pairs）、seg2→seg0 **1.7370**（6/7 pairs）；spread/thr/残差与 Python 相同（拟合诊断）。
   - 位姿图：95 nodes / 92 odom / 27 loop unary；cost **2.0304 → 0.6239**（与 Python 相同）；线搜索 17 iters。
   - **闭环前后（官方 `evaluate_mono_vo.py` 在 C++ corrected TUM 上复核；GT 仅评测）**：

     | 指标（EuRoC600） | 闭环前 | **C++ 闭环后（Sim3+PG）** | Python 参考 | **C++ Sim3-only** | Python Sim3-only |
     |---|---:|---:|---:|---:|---:|
     | whole Sim3 ATE RMSE | 146.88 mm | **40.82 mm（−72.2%）** | 40.82 mm | **37.95 mm** | 37.95 mm |
     | RPE1s 平移 | 84.06 mm | **46.59 mm（−44.6%）** | 46.59 mm | 51.31 mm | 51.31 mm |
     | RPE1s 旋转 | 3.784° | **2.656°** | 2.656° | 1.376° | 1.376° |
     | rotOA | 12.222° | **5.348°** | 5.348° | 7.139° | 7.139° |
     | terminal | 98.39 mm | **19.42 mm** | 19.42 mm | 10.56 mm | 10.56 mm |
     | seg0/1/2 ATE | 45.25/42.59/2.49 mm | **44.92/43.55/21.51 mm** | 44.92/43.55/21.51 | 45.25/44.85/6.88 | 45.25/44.85/6.88 |

   - **C++ vs Python corrected TUM**：556 帧位置差 median **8.8e-8 m**、max **1.27e-5 m**、RMSE 3.3e-6 m；旋转 max 0.0029° → **数值等价**（GN 首步/迭代路径略不同——C++ iter0 cost 2.0304→0.7240 vs Python 1.7877，最终均 0.6239；轨迹差在 0.01 mm 量级）。**ATE 目标 ≤50 mm 达成（40.82 mm，与 40.8 mm 目标一致）。**
3. **主要结论沿用 task-49（不重复夸）**：主要收益来自回环验证后的 **Sim3 跨段对齐**；位姿图只改善 RPE 平移(51.3→46.6 mm)/rotOA(7.14→5.35°)，但 whole ATE 38.0→40.8 mm、terminal 10.6→19.4 mm、RPE 旋转 1.38→2.66° 略差（非全面支配）；seg2 局部 ATE 2.49→21.51 mm 是并入 seg0 漂移世界代价；whole 残余≈seg0 自身 44.9 mm。本任务重点是**C++ 可调用复现**，不是新算法收益。
4. **耗时/内存（host WSL，单次）**：C++ CLI 主流程 **25.36 s**（wall 25.33 s / user 31.21 s / 123% CPU；Sim3-only 25.21 s → 位姿图+写回 ≈ **0.15 s** 增量；其余 ~25 s 为 DB 读入、2603 对 BF 匹配、47 次 PnP-RANSAC/LM）；**峰值 RSS 26,200 KB（≈25.6 MiB）**；loop DB 5.185 MB；Python 参考 ~29.35 s → C++ 约快 14%。**25 s/600 帧不适合实时/UI 线程**；Android 真机耗时未测。
5. **引擎内在线闭环：未做（如实）**。`MonoVoEngine` 未改；`enable_loop_closure` 仍只记录 loop DB；`--loop-closure 1` 轨迹不变（task-49 SHA=`b44ccde…`）；本次 CMake 重新构建后默认 600 帧仍 SHA=`b44ccde…`=task-15（`results_loopclosure_cpp/euroc_600_noba_check/`）。可选引擎内闭环未在时盒内尝试（在线植入需要改跟踪/地图/多线程/地图点更新，风险高；C++ 离线库已达到“Android 可调用”目标）。**校正后轨迹不回灌 VO、地图点不更新。**

---

## 1. C++ 库 / CLI 接口

### 1.1 文件与构建
- `include/mono_vo_loop_closure.h`（public）：选项/结果结构 + `monoVoRunLoopClosureFiles(...)` + `monoVoLoopClosureVersion()`。
- `src/mono_vo_loop_closure.cpp`：完整管线（~1100 行；C++17；OpenCV core/calib3d/features2d + Eigen3；**不读 GT/不读 EuRoC 专有路径**）。
- `tools/mono_vo_loopclosure_cli.cpp` → `build/mono_vo_loopclosure_cli`。
- `CMakeLists.txt`：`xunjing_mono_vo` 增 `src/mono_vo_loop_closure.cpp`；新 executable `mono_vo_loopclosure_cli`（链接 `xunjing_mono_vo` + OpenCV）。依赖与 2.0+ 相同（Eigen header-only + OpenCV features2d；Android v7 已链接）。
- 旧 `include/mono_vo_engine.h`/`src/mono_vo_engine.cpp` **未改**（仍 2.2.0）；默认路径/旧 presets 不变（SHA 验证）。
- 未新增外部库（无 Ceres/g2o/DBoW）；BF 匹配用 OpenCV `BFMatcher(NORM_HAMMING)`；Sim3 Umeyama 与 6-DoF GN 为自写（Eigen 稠密 LDLT）。

### 1.2 API（Android/原生可直接调用）
```cpp
#include "mono_vo_loop_closure.h"
using namespace xunjing::mono_vo;
MonoVoLoopClosureOptions opt;   // 默认值 = task-49 Python 参数；optimize=false 即 Sim3-only 消融
MonoVoLoopClosureResult res; std::string err;
bool ok = monoVoRunLoopClosureFiles(loop_db_path, frames_csv_path, traj_tum_path,
                                    calib_json_path, out_dir, opt, &res, &err);
// res: loop_db_kfs, tracked_kfs, candidate_pairs, verified_pairs, accepted_loops,
//      loops[] (old/new frame/seg, cross_seg, matches, inliers, ratio, rms),
//      segment_scale_to_ref0, graph_nodes/odom_edges/loop_edges, graph_cost_before/after,
//      optimized, runtime_ms, output_tum, output_json, error
```
- 输入：`loop_db.bin`（`MOEV2LOP` v1，`mono_vo_cli --loop-closure 1` 产出）；**同一次 baseline run 的** `frames.csv`（frame/t/pose_valid/segment_id/state）、`trajectory_tum.txt`、`calib_used.json`（读 `geometry_K`）。缺失/不匹配/坏 magic/截断 → 返回 false + error（不抛异常；OpenCV 异常捕获）。
- 输出到 `out_dir`：`trajectory_tum.txt`（修正轨迹，保持 baseline 的 556 个 pose-valid 时间戳/顺序）、`frames.csv`/`calib_used.json`（拷贝，便于官方 evaluator）、`loopclosure_cpp.json`（loops、Sim3、alignment scales、pose graph、runtime）。**不写 GT 评测**（评测用外部 `evaluate_mono_vo.py` / `evaluate_loopclosure_cpp.py`）。
- 线程/状态：纯函数式文件 API（无全局可变状态；OpenCV 内部线程由调用方控制）；未做内存内数据接口（若 Android 不想落盘，可后续加 `runLoopClosureInMemory`；当前“App 私有目录文件”即可，文件 ~5.3 MB）。
- 线程安全：每次调用独立；不修改输入文件；`std::system("mkdir -p ...")` 建 out_dir（Android 请确保 out_dir 已存在或允许 mkdir；也可改为 `std::filesystem::create_directories`——当前实现为简单 host 兼容）。

### 1.3 CLI
```
mono_vo_loopclosure_cli --db loop_db.bin --out DIR [--frames FILE --traj FILE --calib FILE] [--no-optimize] [--verbose]
```
- `--frames/--traj/--calib` 默认取 `<db 所在目录>/frames.csv|trajectory_tum.txt|calib_used.json`。
- `--no-optimize` = Sim3-only 消融（跳过位姿图）；`--verbose` 打印候选/loop 列表/Sim3 拟合/GN 迭代；退出码 0 成功、1 失败、2 参数错误。
- 例：`./build/mono_vo_loopclosure_cli --db results_loopclosure/euroc_600_loopdb/loop_db.bin --out results_loopclosure_cpp/euroc_600_loopclosed_cpp --verbose`

---

## 2. 实现要点（与 Python 版逐项对齐）
- **输入/候选**：读 `MOEV2LOP` v1（98 KFs；仅 tracked 95 参与；init-ref 无 TUM pose 过滤）；segments 0/1/2=279/13/264；median_step 0.139/0.217/0.001（注意 C++ 打印 0.139 vs Python 0.138——rms/打印精度差异，不影响候选：2603=2603）；同段 gap≥70 + 路径≥3.5×median + dist≥1.5×median + 非静止；跨段 gap≥8 + 两端 local motion>2×median；旧 KF≥25 mapped。
- **验证**：BF kNN ratio .75；<20 对回退 crossCheck≤64；PnP-RANSAC 400 iter/4 px/.999 + `solvePnPRefineLM`；接受 inliers≥18、ratio≥.35、RMS≤2.5 px；NMS `(new_frame, old_seg)` 取最佳（inliers↑, rms↓）；loop 排序 (new_frame, old_seg)。C++ RNG seed 12345 与 Python 相同 → 27 条完全一致（inliers/matches 差 0；RMS 差 <0.001 px；小的 2.28 vs 2.27 为浮点/打印舍入）。
- **Sim3**：旋转一致性聚类（C++ 取最大簇；Python 版因 `best_keep` 初始化为全集实际上未删任何 pair——本数据 0→1 rotkeep=3/3、0→2 rotkeep=7/7，结果相同；已在代码注释/报告说明）；Umeyama（Eigen JacobiSVD，与 Python `evaluate_mono_vo.umeyama` 同 convention `dst≈sR·src+t`）；spread = median(|dst−mean|)；thr=max(0.35·spread,0.15)；残差门限后 refit；对齐 BFS（正向+反向组合）。C++ 诊断：0→1 n=3 spread .670 thr .234 errs [.010,.014,.005]；0→2 n=7 spread 1.108 thr .388 errs [.379,.242,.397,.232,.264,.278,.237] keep2=6 → 与 Python 完全一致。
- **位姿图**：节点=95；odom=92（同段相邻、gap≤36；meas=inv(T0_i)·T0_j，T0=Sim3 对齐后初值）；loop unary=27（PnP 位姿经 `align[old_seg]` 转 ref；weight=min(2,inliers/30)）；Huber δ=.25；residual=[so3_log(E.R), E.t]（与 Python 相同，非 SE3 log 的平移分量）；6-DoF 右扰动、数值 Jacobian（eps=1e-6）、Eigen LDLT、damping 1e-2、回溯线搜索 10 次、最多 18 iter；gauge node 0。C++ 首步 cost 2.0304→0.7240（Python 1.7877），收敛至同一 **0.6239**（轨迹差 <0.013 mm）；数值路径差异源于 so3 log/exp 实现（Eigen 解析 vs cv2.Rodrigues）与 LDLT/求解舍入，不改变结果。
- **传播/输出**：同 Python——“最近关键帧左修正” `T_frame_corr = Topt_kf · inv(T_kf_orig) · T_frame_orig`（**保留 Python 版的段内相对平移未按 Sim3 scale 放大的近似**；已在对账中确认与 Python 轨迹一致；非 unit scale 段（seg1 .926, seg2 1.737）可能有 mm 级近似误差，后续可改为 `Topt_kf·inv(T0_kf)·(S_seg·T_frame)` 并重跑对照——本次未改以保持复现）。TUM 9 位小数；quaternion (x,y,z,w)。
- 未做：DBoW/LSH/候选索引；多线程；candidate 阈值 sweep；GT 评测内置；地图点更新；在线闭环；in-memory API；Android 编译/运行。

---

## 3. 复现验证（同一 loop DB；GT 只评测）
- 输入：`results_loopclosure/euroc_600_loopdb/loop_db.bin`（5,185,000 B；sha `9e9faa47…`；task-49）、`frames.csv`、`trajectory_tum.txt`、`calib_used.json`（task-49 baseline；SHA=`b44ccde…`）。
- `mono_vo_loopclosure_cli --db ... --out results_loopclosure_cpp/euroc_600_loopclosed_cpp --verbose` → `runtime 25,358.9 ms`；日志见 `results_loopclosure_cpp/cpp_run_log.txt`。
- `--no-optimize` → `results_loopclosure_cpp/euroc_600_sim3_only_cpp`（runtime 25,208.7 ms）。
- 官方 evaluator：`results_loopclosure_cpp/euroc_600_loopclosed_cpp/metrics_official.json`、`.../euroc_600_sim3_only_cpp/metrics_official.json`。
- GT 对账/真伪/轨迹差：`scripts/evaluate_loopclosure_cpp.py` → `results_loopclosure_cpp/comparison_cpp_vs_python.json`：
  * loops: py=27 cpp=27 same set=True；py/cpp true(loose)=27/27；strict=18/18；cpp false=0；inlier diff 0；rms diff <0.0005 px。
  * before / cpp_after_PG / cpp_after_Sim3only / python_after_PG / python_after_Sim3only：数值如上表完全一致（ATE 0.0408 / 0.0380 m）。
  * trajectory diff（C++ vs Python PG）：median 8.8e-8 m、max 1.27e-5 m、rot max 0.0029°。
  * 运行时/内存：`results_loopclosure_cpp/cpp_time_mem.txt`（Elapsed 25.33s；User 31.21s；System 0.09s；CPU 123%；Max RSS 26,200 KB）。
- 默认路径回归：`results_loopclosure_cpp/euroc_600_noba_check/trajectory_tum.txt` SHA=`b44ccde…`=task-15；`--loop-closure` 仍不改 VO；旧结果 SHA 未变（6d9a/a9ca 等）。
- 确定性：C++ RNG seed 12345；同一输入重复运行结果一致（本次仅 1 次完整运行 + 1 次 Sim3-only；未做多次重复统计；对账与 Python 完全一致）。

---

## 4. 限制 / 未做（如实）
1. **离线后处理**：不是在线 SLAM；`MonoVoEngine` 未集成闭环（未尝试引擎内闭环；未更新地图点；不回灌 VO；无关键帧局部图/增量维护）；默认 OFF；`--loop-closure` 仅记录 DB。
2. 仅 EuRoC600 同一 loop DB（13 s/3 段）；**未测全序列 3682/长漂回环/其他序列/不同阈值/多次重复**；接受 27 条中 6 条涉及静止尾段、9 条非严格真（0.3–0.8 m 或 10–20°）；样本小，不能宣称泛化低假阳性。
3. C++ 与 Python **并非 100% 学术等价**：旋转聚类 C++ 取最大簇/Python 版实际未滤（本数据相同）；so3 log/exp、LDLT 造成 GN 路径差异（最终 cost/轨迹一致到 1e-5 m）；传播沿用 Python 未缩放相对平移的近似；Sim3 残差门限 0.35×spread 属事后设计（未用 GT 标签）。
4. **性能**：25.4 s/600 帧、26 MB RSS（host 单次）→ 比 Python（29.35 s）快 ~14%，但仍不适合实时；主要成本 2603 对 BF 匹配 + 47 次 PnP；C++ 端可进一步优化（LSH/候选短名单、ROI/时序先验、并行、只验 top-K）；未做。
5. **Android v9 未构建/未实测**；`mono_vo_loopclosure_cli` 是 host executable，Android 可链接 `xunjing_mono_vo` 调库或编译 CLI（需把新 2 文件加入 target）；in-memory API 未做；mkdir 用 std::system；文件路径/权限需 App 私有目录；120 帧回放本身很难有回环（candidate 规则/运动门槛）；可加载 **host 600 loop DB + host baseline files** 在设备上跑离线管线验证（27 loops/40.8 mm 应复现，耗时/内存待真机测；无 GT 的 Android 只能看 loops/cost/轨迹连续性，不能算 ATE）。
6. 回环后地图/继续跟踪：未做；修正轨迹仅 TUM 文件；没有把修正写回引擎状态或重定位；**未达 SLAM 级**。

---

## 5. 产物 / 复现
- 新文件：`include/mono_vo_loop_closure.h`、`src/mono_vo_loop_closure.cpp`、`tools/mono_vo_loopclosure_cli.cpp`；`CMakeLists.txt` 更新；`scripts/evaluate_loopclosure_cpp.py`、`scripts/summarize_loopclosure_cpp.py`；`docs/ANDROID_V9_LOOP_CLOSURE_CPP.md`、本报告；`results_loopclosure_cpp/README.md`。
- 结果（`results_loopclosure_cpp/`）：`euroc_600_loopclosed_cpp/`（C++ PG corrected TUM + frames/calib + `loopclosure_cpp.json` + `metrics_official.json` + `eval_log.txt`）；`euroc_600_sim3_only_cpp/`；`euroc_600_noba_check/`（默认路径 SHA 回归）；`cpp_run_log.txt`、`cpp_sim3only_log.txt`、`cpp_time_mem.txt`、`comparison_cpp_vs_python.json`、`summary_loopclosure_cpp.json`、`summarize_cpp_log.txt`、`eval_cpp_log.txt`。
- 复现：
```bash
cd /mnt/d/视觉仓储/xunjing/slam-research/mono_vo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1
./build/mono_vo_loopclosure_cli --db results_loopclosure/euroc_600_loopdb/loop_db.bin \
    --out results_loopclosure_cpp/euroc_600_loopclosed_cpp --verbose
./build/mono_vo_loopclosure_cli --db results_loopclosure/euroc_600_loopdb/loop_db.bin \
    --out results_loopclosure_cpp/euroc_600_sim3_only_cpp --no-optimize --verbose
D=../datasets/Euroc/MH_01_easy/mav0
python3 scripts/evaluate_mono_vo.py --dataset euroc --data-root $D \
    --traj results_loopclosure_cpp/euroc_600_loopclosed_cpp/trajectory_tum.txt \
    --run results_loop/euroc_600_noba_final/mono_vo_run.json \
    --frames results_loopclosure_cpp/euroc_600_loopclosed_cpp/frames.csv \
    --out results_loopclosure_cpp/euroc_600_loopclosed_cpp/metrics_official.json
python3 scripts/evaluate_loopclosure_cpp.py    # GT-only accounting vs Python
python3 scripts/summarize_loopclosure_cpp.py
```

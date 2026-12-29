# Android v17.0.0 — 离线 C++ 回环后处理库 JNI 封装 / 编译交接（task-72）

**日期：** 2026-12-29（task-72；30–45 min）　**写入范围：** 仅 `mono_vo/android_port/`、`mono_vo/docs/`；**未改 Android 源码、未改旧结果、未 Android 构建/AVD/真机运行**（android-build task-73 集成）。**离线·实验·默认 OFF；不进 SLAM 实时路径、不改标定 profile、不用 GT。**
**一句话：** 把 task-53 的 C++17 回环后处理（`mono_vo_loop_closure.cpp/.h`）用 **最小 2 源 + 1 个新 JNI wrapper** 接进现有 `mono_slam` target；host 用**同源最小集** + host600 四件套复测复现 **27 loops / scales 1.0,0.925577554,1.73700953 / cost 2.030398884→0.6239106935 / corrected 556 行 / 25.30 s**；输出 TUM SHA 与 expected 完全一致；**设备/AVD 未测**（预期同数值、runtime 更大；估 40–100 s，建议后台线程+timeout 180 s）。
>
> **⚠️ 重要修正（v17 设备实测，task-73 回传，2026-12-29）：host 27 loops 不是设备预期值！** 设备真跑（OpenCV 4.10 SDK）两次独立运行均为 **70 loops / verified 267 / cost 8.9947→4.2199 / scales .9358,1.8776 / GN18 / 556 行 / 73.5–74.4 s / TUM SHA `0d70305b…`**；host 27/47/2.0304→.6239/.9256,1.7370/25.3 s/`4c522f4b…` 是 **host OpenCV 4.2 参考**。同 demo/源码/seed、candidate 2603 & 98/95 KFs 相同；差异始于 ORB+PnP-RANSAC 验证（47→267 verified；27→70 accepted；重叠16/设备额外54/host独有11）→ **OpenCV 4.2 vs 4.10 平台差异**（同 seed 不保证跨版本一致；未隔离到具体函数）。**不是假闭环**：GT 离线研究评测 70/70 true loose、36 strict、0 false、Sim3 ATE 53.7 mm（仅离线；设备无 GT/未用 GT；**不称设备 ATE/精度**）。设备页面显示 70 loops，host 27 仅对照、host_match=false；**不得再写“设备预期同 27/scales/cost”**。见 `android_port/V17_DEVICE_RESULT_ADDENDUM.md`。另：JNI 外层不含 `loops[]`（逐条 loops 在 `result_json`/`loopclosure_cpp.json` 内层；android-build v17 已加内层回退修复，run1 曾显示 0 条、run2 修）。

---

## 1. 最小可编译集 / 依赖（已用 host 最小集验证）
**源清单（Android 需 4 个文件；前 2 个是库，后 2 个新建）：**
| 文件 | 说明 | 位置（repo） |
|---|---|---|
| `mono_vo_loop_closure.h` | public API（`monoVoRunLoopClosureFiles` / Options / Result / version） | `include/mono_vo_loop_closure.h`；副本 `android_port/cpp/include/`（SHA `b0b404ca…`，与原件一致） |
| `mono_vo_loop_closure.cpp` | 完整管线（loop DB→候选→ORB/PnP→Sim3→GN 图→修正 TUM/JSON） | `src/mono_vo_loop_closure.cpp`；副本 `android_port/cpp/src/`（SHA `3eec1f16…`，与原件一致） |
| `loop_closure_jni.cpp` | **新** JNI wrapper（放 `app/src/main/cpp/`） | `android_port/jni/loop_closure_jni.cpp` |
| `LoopClosureNative.java` | **新** Java 类（`com.xunjing.slam`） | `android_port/java/com/xunjing/slam/LoopClosureNative.java` |
- **不依赖** `mono_vo_engine.cpp` / CLI / 其他源 / loop DB 记录代码；**不需要** `imgcodecs/video`；无新增 `.so`、无新增第三方库。
- 依赖：**C++17 + OpenCV core/calib3d/features2d + Eigen3**（`mono_slam` 已链 `XUNJING_OPENCV_LIB`=`libopencv_java4.so`、Eigen include、`log`、C++17）→ **CMake 只加 2 个源**（见 §2）。
- 库内 `std::system("mkdir -p outDir")` 仅 best-effort（失败被忽略）；**JNI wrapper 会递归 `mkdir(outDir)`**，Java 也应先 `outDir.mkdirs()`；输出写 `outDir/{trajectory_tum.txt, loopclosure_cpp.json, frames.csv, calib_used.json}`。
- `loop_closure_jni.cpp` 纯 JNI + C++ stdlib（无 `<android/log.h>`）；不存在额外 CMake 链接/宏需求。

## 2. CMake / link（完整替换块，Android-build 应用）
见 `android_port/CMakeLists.android_snippet.txt`。要点（在 `app/src/main/cpp/CMakeLists.txt` 的现有 `mono_slam` target 上）：
```cmake
add_library(mono_slam SHARED
    mono_slam_jni.cpp
    yolo_jni.cpp
    klt_relrot_jni.cpp
    loop_closure_jni.cpp                               # NEW (copy from android_port/jni/)
    ${XUNJING_MONO_ROOT}/src/mono_vo_engine.cpp
    ${XUNJING_MONO_ROOT}/src/mono_vo_loop_closure.cpp  # NEW (standalone)
    ${XUNJING_SEMANTIC_ROOT}/src/yolo_detector.cpp)
```
- 其余不动：include dirs 已有 `${XUNJING_MONO_ROOT}/include` / `${XUNJING_OPENCV_SDK}/jni/include` / `${XUNJING_EIGEN_ROOT}`；链接已有 `${XUNJING_OPENCV_LIB}`、`log`；C++17；`OUTPUT_NAME mono_slam`。
- 不要加到 `xunjing_slam`（v1）target。若把 JNI 文件放别处，确保其被加入 `mono_slam` 源或 include dir。
- JNI 符号名假设 `com.xunjing.slam.LoopClosureNative` + `libmono_slam.so`（`System.loadLibrary("mono_slam")`）：`Java_com_xunjing_slam_LoopClosureNative_nativeVersion`、`Java_com_xunjing_slam_LoopClosureNative_nativeRunLoopClosure`；若改包/类名需同步 C++ 函数名。
- 构建验证（android-build）：`:app:assembleRelease`/AVD build；`libmono_slam.so` 大小增量预期很小（loop closure ~<1 MB 代码；未测）；无新依赖。**本任务未改 Android、未构建。**

## 3. JNI / Java 契约
```java
package com.xunjing.slam;
public final class LoopClosureNative {
    static { System.loadLibrary("mono_slam"); }
    public static native String nativeVersion();
    public static native String nativeRunLoopClosure(String demoDir, String outDir);
}
```
- `nativeRunLoopClosure`：**阻塞**（host ~25.3 s；AVD 估 40–100 s）→ **后台线程**调用（`ExecutorService`/`Thread`）；timeout 建议 **≥180 s**；无取消 API（离开页面忽略迟到结果）；**不要 UI 线程**；不要并发同一 `outDir`。
- 输入：`demoDir` 下必须存在四件套 `loop_db.bin, frames.csv, trajectory_tum.txt, calib_used.json`；`outDir` 可写（Java `outDir.mkdirs()`；JNI 也 mkdirs）。缺文件 → `{"ok":false,"schema":"xunjing.loopclosure.jni.v1","error":"missing input: ..."}`；坏 DB/截断/写入失败 → 可读 error JSON；**不抛异常/不崩**。
- 成功返回外层 JSON（示例 `android_port/demo_euroc600/expected/expected_jni_response_example.json`）：
  `ok=true, schema="xunjing.loopclosure.jni.v1", module, out_dir, trajectory_tum, loopclosure_json, corrected_rows=556, accepted_loops=27, candidate_pairs=2603, verified_pairs=47, loop_db_kfs=98, tracked_kfs=95, graph_nodes=95, odom_edges=92, loop_edges=27, graph_cost_before=2.030398884, graph_cost_after=0.6239106935, optimized=true, runtime_ms, segment_scale_to_ref0{0:1.0,1:0.925577554,2:1.73700953}, result_json（完整 loopclosure_cpp.json 文本，转义）`。
  UI 显示直接用外层：**27 loops / .925577554 / 1.73700953 / 2.030398884→0.6239106935 / 556 行 / runtime_ms**。
- 内层 `loopclosure_cpp.json` 字段：`module, mode, loop_db_kfs, tracked_kfs, candidate_pairs, verified_pairs, accepted_loops, loops[], segment_sim3, segment_alignment_to_ref0_scale, pose_graph{nodes,odom_edges,loop_edges,optimized,gn_iterations,cost_before,cost_after}, runtime_ms, output_trajectory`（设备上 `output_trajectory` 是设备路径；不要按 host 路径断言）。
- 输出：`outDir/trajectory_tum.txt`（556 行，corrected T_wc；与 expected TUM 同 SHA 预期）、`outDir/loopclosure_cpp.json`、`frames.csv`、`calib_used.json`。

## 4. Host600 demo 四件套 & 预期（`android_port/demo_euroc600/`）
| 文件 | 大小 | SHA256 |
|---|---:|---|
| `loop_db.bin` | 5,185,000 B | `9e9faa478d484bf6df95738997559968cb8a65e9e3bddfff1ed90768610cc162` |
| `frames.csv` | 154,331 B | `e8f7bebb4a0f9e1fc089b87245aa6a6cfb02c02ba0c6a72f64cf80d25a5dcd95` |
| `trajectory_tum.txt`（baseline，556 行） | 59,974 B | `b44ccdecea4351c5b465314b9a3c310251b3be380af82dd6e887fe6772f7c364` |
| `calib_used.json` | 523 B | `ccc6fd460eb7a9e083cd3ec29f3cffc38c79e7e95b23883777f68b687d659a06` |
- ≈5.40 MB（`du` 5.5M）；**synthetic/research demo，非真机采集，无 GT**；见 `demo_euroc600/README.md`、`SHA256SUMS.txt`、`expected/summary_expected.json`。
- Expected（`expected/loopclosure_expected.json`、`expected/trajectory_expected_tum.txt` SHA `4c522f4ba5a89654c8a6f61d08ce1dddd1d354ca2117df6489377bc920ac3aaa`）：**27 loops、2603 candidates→47 verified、98/95 KFs、95 nodes/92 odom/27 loop edges、cost 2.030398884→0.6239106935、556 rows、optimized true、scales 1.0/.925577554/1.73700953**；host runtime **25.36 s**（task-53）/ **25.30 s**（task-72 重测；wall 25.317 s、user 31.16 s/123% CPU、peak RSS **26,200 KB**、loop DB 5.185MB）。host GT-only 参考 whole ATE 146.88→40.82 mm（**不得当设备精度**）。
- **push demo**：`adb push android_port/demo_euroc600/{loop_db.bin,frames.csv,trajectory_tum.txt,calib_used.json} /sdcard/Android/data/com.xunjing.slam/files/loop_closure_demo/`（或 app 私有目录）；`outDir` 用 `new File(getFilesDir(),"loop_closure_out")`；`demoDir` 用 `new File(getExternalFilesDir(null),"loop_closure_demo")`。

## 5. Host 验证（task-72 实测；`android_port/host_demo/`）
- `g++ -O2 -std=c++17 -I cpp/include -I /usr/include/eigen3 host_demo/run_loop_closure_demo.cpp cpp/src/mono_vo_loop_closure.cpp -o host_demo/run_loop_closure_demo $(pkg-config --cflags --libs opencv4)` → BUILD 0（**只 2 个库源**，证明独立性）。
- 运行 `./host_demo/run_loop_closure_demo demo_euroc600 demo_euroc600/expected/host_run_output`：
  `{"ok":true,"accepted_loops":27,"candidate_pairs":2603,"verified_pairs":47,"loop_db_kfs":98,"tracked_kfs":95,"graph_nodes":95,"odom_edges":92,"loop_edges":27,"cost_before":2.030398884,"cost_after":0.623910693,"corrected_rows":556,"runtime_ms":25299.726,"segment_scale_to_ref0":{"0":1.0,"1":0.925577554,"2":1.73700953}}`；wall **25.317 s**；`trajectory_tum.txt` SHA **= expected `4c522f4b…`（完全一致）**；`loopclosure_cpp.json` 与 expected 仅 `runtime_ms`（25299.7 vs 25358.9）和 `output_trajectory` 路径不同（已逐字段核对，其余相同）。
- JNI wrapper 语法检查：`g++ -std=c++17 -fsyntax-only -I stub -I cpp/include -I /usr/include/eigen3 $(pkg-config --cflags opencv4) jni/loop_closure_jni.cpp` → 0（`stub/jni.h` 仅 host 语法检查；**非真实 NDK/Android 编译**）。
- 文件：`host_demo/{run_loop_closure_demo.cpp, build_host_demo.sh, run_loop_closure_demo, host_demo_run.log, build_host.log, jni_syntax.log}`；`demo_euroc600/expected/host_run_output/`。

## 6. Android/AVD 测试建议（android-build）
1. 复制 `loop_closure_jni.cpp` → `app/src/main/cpp/`；`LoopClosureNative.java` → `app/src/main/java/com/xunjing/slam/`；按 §2 把 2 源加入 `mono_slam`；构建 APK（release/AVD x86_64 或 arm64）。
2. push 四件套到 demoDir；`outDir.mkdirs()`；后台线程调 `nativeRunLoopClosure`（timeout ≥180 s；页面显示“离线回环优化（实验）”；禁用时保持 v14/v16 行为）。
3. 校验外层：`ok=true`；**以设备实际返回为准**——OpenCV 4.10 设备实测（task-73）**accepted_loops=70、verified_pairs=267、cost 8.9947→4.2199、scales .9358/1.8776、GN18、556 行、73.5–74.4 s、TUM SHA `0d70305b…`**；`candidate=2603`、`loop_db_kfs=98`、`tracked_kfs=95`、`corrected_rows=556` 与 host 相同。**不要断言 accepted_loops=27 / .9256/1.7370 / 2.0304→.6239 / TUM 4c522f4b（那些是 host OpenCV 4.2 参考）**；`host_match=false`+差异说明；逐条 loops 从内层 `result_json`/`loopclosure_cpp.json` 取（外层无 loops[] 数组）；`runtime_ms` 40–120 s 区间记录（实测 73.5–74.4 s）。
4. **无 GT → 不显示/不宣称 ATE/精度**；host GT 参考只作说明；**不代表在线闭环/实时/SLAM 改进**（不改 SLAM 状态/map/profile）。
5. 错误/边界：缺文件 → `ok=false` + `missing input`；坏 loop DB/截断 → error JSON；outDir 不可写 → error；旋转屏幕/离开页面时可忽略结果；勿并发同 outDir；勿 UI 线程。
6. 资源：loop_db 5.2MB；输出 ~80KB；host peak RSS 26.2MB（AVD/真机未测，OpenCV 线程 + 内存可能更高）；BF 匹配+PnP 主导，AVD 估 40–100 s（**未实测，仅估**）；若 AVD x86_64 太慢可只验一次；不要在主线程同步等待。

## 7. 未做 / 限制
- **未改 Android、未 Android 构建、未 AVD/arm64 实测、未真机**；未提供预编译 `.so`（由 android-build 编入现有 `libmono_slam.so`）；AVD 实际耗时/内存未知（host 25.3 s/26.2MB 仅参考）。
- **离线后处理、实验、默认 OFF**：不进行在线回环/不回灌 VO/不更新地图/不改标定 profile；demo 是 host EuRoC600 research baseline+loop DB（**非真机/非真实动态采集**）；无 GT on device，不称 ATE；host GT-only 参考（ATE 40.82mm）不是手机精度。**v17 设备实测 70 loops / SIM3 ATE 53.7mm 仅离线 GT 研究评测（task-73 回传），非设备精度；平台差异详见 `android_port/V17_DEVICE_RESULT_ADDENDUM.md`。**
- 设备上产生新 loop DB 仍需 mono_vo 2.2 engine 的 `--loop-closure` 记录功能（本 port 只消费 host/已记录 DB；**未接设备 loop DB 记录**）；`std::system("mkdir -p")` 在 Android 上若失败无妨（wrapper 已 mkdir）；无取消/progress API；未做多 demo/异常注入在 Android 的自动化测试。
- 旧 task-53 文档 `docs/ANDROID_V9_LOOP_CLOSURE_CPP.md` 仍有效（算法/限制）；本文件是 v17 Android JNI 交接。

## 8. 文件索引
- `android_port/README.md`、`android_port/summary_loop_closure_android_port.json`、`android_port/CMakeLists.android_snippet.txt`
- `android_port/jni/loop_closure_jni.cpp`、`android_port/java/com/xunjing/slam/LoopClosureNative.java`
- `android_port/cpp/include/mono_vo_loop_closure.h`、`android_port/cpp/src/mono_vo_loop_closure.cpp`（与原件 SHA 相同）
- `android_port/host_demo/…`、`android_port/demo_euroc600/…`（四件套 + expected + SHA）、`android_port/stub/jni.h`
- 旧参考：`REPORT_LOOPCLOSURE_CPP.md`、`results_loopclosure_cpp/`、`docs/ANDROID_V9_LOOP_CLOSURE_CPP.md`。

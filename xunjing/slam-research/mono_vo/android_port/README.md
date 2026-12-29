# mono_vo/android_port — task-72 / v17：C++ 回环后处理库 → Android JNI（离线·实验）

**报告/交接（先读）：** [`../docs/ANDROID_V17_LOOP_CLOSURE_JNI.md`](../docs/ANDROID_V17_LOOP_CLOSURE_JNI.md)　**汇总：** `summary_loop_closure_android_port.json`
**状态：** host 已用“最小 2 源 + 四件套”复测通过（27 loops / scales .9256/1.7370 / cost 2.0304→0.6239 / 556 行 / 25.30 s）；JNI wrapper 已用 host g++ + stub `jni.h` 语法检查通过；**未改 Android、未 Android 构建、未 AVD/真机运行**（android-build task-73 集成）。**离线后处理、默认 OFF、不进 SLAM 实时路径、不改标定 profile、不用 GT、不称设备 ATE**。
>
> **⚠️ v17 设备实测修正（task-73 回传，2026-12-29）：host 27 loops/`.9256,1.7370`/`2.0304→.6239`/TUM `4c522f4b…`/25.3 s 只是 host OpenCV 4.2 参考。设备 OpenCV 4.10 SDK 两次真跑为 70 loops / verified 267 / cost 8.9947→4.2199 / scales .9358,1.8776 / GN18 / 556 行 / 73.5–74.4 s / TUM `0d70305b…`；同 demo/源码/seed/candidate 2603/KFs 98/95；差异起于 ORB+PnP-RANSAC 验证（host 47→device 267 verified；27→70 accepted）→ OpenCV 版本差异。GT 离线研究：70/70 true loose、36 strict、0 false、Sim3 ATE 53.7mm（仅离线、设备无 GT）；不是假闭环、不是 host 复现；页面显示设备实际 70 loops，host 27 仅对照、host_match=false。** 详见 [`V17_DEVICE_RESULT_ADDENDUM.md`](V17_DEVICE_RESULT_ADDENDUM.md)。**设备校验用设备实际 loops/scales/cost；不要断言 27；逐条 loops 在内层 `result_json`（外层无 `loops[]`，android-build 已做内层回退修复）。**

## 最小可编译集（不依赖 mono_vo_engine / 其他源）
| 文件 | 作用 |
|---|---|
| `cpp/include/mono_vo_loop_closure.h` | public API（= repo `include/mono_vo_loop_closure.h`，SHA `b0b404ca…`） |
| `cpp/src/mono_vo_loop_closure.cpp` | 全部回环管线（= repo `src/mono_vo_loop_closure.cpp`，SHA `3eec1f16…`；OpenCV core/calib3d/features2d + Eigen3 + C++17） |
| `jni/loop_closure_jni.cpp` | **新** JNI wrapper（复制到 `app/src/main/cpp/`；仅 JNI + C++ stdlib；无 `<android/log.h>` 依赖） |
| `java/com/xunjing/slam/LoopClosureNative.java` | **新** Java 类（包 `com.xunjing.slam`；`nativeRunLoopClosure(demoDir,outDir)` / `nativeVersion()`） |
- **不需要** `mono_vo_engine.cpp`、`mono_vo_cli.cpp`、`imgcodecs/video`、loop DB 记录（`--loop-closure`）或任何其他源；现有 `mono_slam` target 已链 OpenCV(`XUNJING_OPENCV_LIB`)/Eigen/log/C++17 → **无新增依赖/.so**。
- CMake：见 `CMakeLists.android_snippet.txt`（把 `loop_closure_jni.cpp` 与 `${XUNJING_MONO_ROOT}/src/mono_vo_loop_closure.cpp` 加进现有 `mono_slam` 的源列表即可；其余不动）。
- 库内 `std::system("mkdir -p outDir")` 为 best-effort；**JNI wrapper 会递归 mkdir(outDir)**，Java 也请先 `outDir.mkdirs()`；输出写 `outDir/{trajectory_tum.txt,loopclosure_cpp.json,frames.csv,calib_used.json}`。
- 注意：`mono_vo_loop_closure.cpp` 使用 `std::filesystem`? 否；仅 `std::system` + stdlib/OpenCV/Eigen（无额外链接）。Android JNI 符号名固定 `Java_com_xunjing_slam_LoopClosureNative_native*`（改包名/类名需同步 C++ 符号）。

## JNI / 返回 JSON
```java
package com.xunjing.slam;
public final class LoopClosureNative {
    static { System.loadLibrary("mono_slam"); }
    public static native String nativeVersion();
    public static native String nativeRunLoopClosure(String demoDir, String outDir); // blocking; call on background thread
}
```
成功返回外层 JSON（示例 `demo_euroc600/expected/expected_jni_response_example.json`）：`ok=true, schema="xunjing.loopclosure.jni.v1", accepted_loops=27, candidate_pairs=2603, verified_pairs=47, loop_db_kfs=98, tracked_kfs=95, corrected_rows=556, graph_nodes=95, odom_edges=92, loop_edges=27, graph_cost_before=2.030398884, graph_cost_after=0.6239106935, optimized=true, runtime_ms, segment_scale_to_ref0{0:1.0,1:0.925577554,2:1.73700953}, out_dir, trajectory_tum, loopclosure_json, result_json（完整 loopclosure_cpp.json 文本）`；失败 `{"ok":false,...,"error":"missing input: ..."}`（可读、不抛异常）。
内层 `loopclosure_cpp.json` 字段：`module, mode, loop_db_kfs, tracked_kfs, candidate_pairs, verified_pairs, accepted_loops, loops[], segment_sim3, segment_alignment_to_ref0_scale, pose_graph{nodes,odom_edges,loop_edges,optimized,gn_iterations,cost_before,cost_after}, runtime_ms, output_trajectory`。

## Host600 demo 四件套 + 预期
- `demo_euroc600/{loop_db.bin 5,185,000 B, frames.csv 154,331 B, trajectory_tum.txt 59,974 B(556行), calib_used.json 523 B}`（≈5.40MB；SHA 见 `demo_euroc600/SHA256SUMS.txt`；**synthetic/research demo，非真机采集，无 GT**）。
- `demo_euroc600/expected/{loopclosure_expected.json, trajectory_expected_tum.txt, summary_expected.json, expected_jni_response_example.json}`。
- **预期（host 实测）**：**27 loops**、**scales 1.0 / 0.925577554 / 1.73700953**、**cost 2.030398884 → 0.6239106935**、**corrected 556 行**、graph 95/92/27、optimized true、**host runtime 25.30–25.36 s**（wall 25.32 s；user 31.16 s/123% CPU；peak RSS 26,200 KB）；输出 TUM SHA=`4c522f4b…` 与 expected 一致；`loopclosure_cpp.json` 与 expected 仅 `runtime_ms`/`output_trajectory` 不同（已核对）。
- **设备实测（v17, OpenCV 4.10, task-73）**：**70 loops / verified 267 / cost 8.9947→4.2199 / scales .9358,1.8776 / 556 行 / 73.5–74.4 s / TUM `0d70305b…`**（两次同 SHA）；**不是 27/.9256/1.7370/2.0304→.6239**（那些是 host OpenCV 4.2 参考）；candidate 2603、KFs 98/95、556 行相同。详见 `V17_DEVICE_RESULT_ADDENDUM.md`。
- `runtime_ms`：host 25.3 s；设备实测 **73.5–74.4 s**（AVD 估计 40–100 s 区间内）；建议后台线程 + timeout **180 s**；无取消 API，离开可忽略结果；勿 UI 线程；勿并发同 outDir。**设备无 GT → 不称 ATE**（host GT-only 参考 146.88→40.82 mm 不得当设备精度；设备 70 loops 的 Sim3 ATE 53.7 mm 仅离线研究）。
- push：`adb push demo_euroc600/{loop_db.bin,frames.csv,trajectory_tum.txt,calib_used.json} /sdcard/Android/data/com.xunjing.slam/files/loop_closure_demo/`；outDir 用 app `getFilesDir()/loop_closure_out`。

## Host 复测（task-72）
```
bash android_port/host_demo/build_host_demo.sh
# 或 g++ -O2 -std=c++17 -I cpp/include -I /usr/include/eigen3 host_demo/run_loop_closure_demo.cpp cpp/src/mono_vo_loop_closure.cpp -o host_demo/run_loop_closure_demo $(pkg-config --cflags --libs opencv4)
./android_port/host_demo/run_loop_closure_demo android_port/demo_euroc600 android_port/demo_euroc600/expected/host_run_output
```
- 结果：`host_demo/host_demo_run.log`；`expected/host_run_output/`（TUM SHA 4c522f4b…=expected；JSON 仅 runtime/path 差异）；JNI 语法检查 `g++ -std=c++17 -fsyntax-only -I stub -I cpp/include -I /usr/include/eigen3 $(pkg-config --cflags opencv4) jni/loop_closure_jni.cpp` → 0（stub 仅 host 语法；**非 Android/NDK 构建**）。

## 文件索引
- `jni/loop_closure_jni.cpp`、`java/com/xunjing/slam/LoopClosureNative.java`、`cpp/include/…`、`cpp/src/…`、`CMakeLists.android_snippet.txt`
- `host_demo/{run_loop_closure_demo.cpp,build_host_demo.sh,host_demo_run.log,build_host.log,jni_syntax.log,run_loop_closure_demo}`
- `demo_euroc600/…`、`stub/jni.h`、`summary_loop_closure_android_port.json`
- 报告：`../docs/ANDROID_V17_LOOP_CLOSURE_JNI.md`；旧 task-53 文档 `../docs/ANDROID_V9_LOOP_CLOSURE_CPP.md`。

# task-76 — Host OpenCV 4.10 对齐复现 v17 设备 70 loops / 267 verified（**结论：版本差异假设坐实；TUM 非逐字节同 SHA，仅浮点末位差 1e-9–4e-9**）

**日期：** 2026-12-29（task-76，时间盒 30–40min，实际约 35min）　**写入范围：** 仅 `mono_vo/android_port/opencv410_alignment/`；**不改源、旧结果、Android、系统 4.2、/opt 现有 build**。
**结论（先看）：** **是**——用同源最小集（`mono_vo_loop_closure.h/.cpp`，不改源码、同 `cv::setRNGSeed(12345)`、同 demo 四件套 SHA）**只把 host 链接的 OpenCV 从 4.2 换成 4.10**，host 结果从 27/47/2.0304→.6239/.9256,1.7370 变为 **70 loops / verified 267 / cost 8.994663014→4.219887854 / scales 0.935842550,1.877569615 / GN18 / 556 行 / runtime 27.60 s**；**loop 集合与 v17 设备 70 个完全一致（70/70 重叠，0 差异）**，cost/scales 与设备差 ≤3e-9。→ **v17 设备 70 vs host 27 的差异由 OpenCV 4.2 vs 4.10 的 ORB+PnP-RANSAC 实现差异解释；host 4.2 是异常项，设备 70 是 4.10 的正确输出；不是假闭环/不是随机噪声/不是 Android 移植 bug。**
**唯一保留：** **corrected TUM 的 SHA 不是设备 `0d70305b…`**，host4.10 为 `2259bbcf…`；但 556 行、时间戳完全一致，**293/556 行仅末位浮点舍入差，最大 4.0e-9（位置）/ 1.0e-9（四元数）**（x86_64 host vs arm64 Android / 编译器差异）→ **数值上同一条轨迹（≤4e-9），非逐字节同 SHA**。不要宣称“TUM 0d70305b 已复现”；应说 **70/267/8.99→4.22/.9358,1.8776/GN18/556 行复现，TUM 数值等价但 SHA 差浮点末位**。

## 1. 前置发现 & 构建（如实）
- `/opt/opencv-4.10.0-build` 原本只配置 `BUILD_LIST=core,imgproc,imgcodecs,dnn`（`opencv_modules.hpp` 仅 CORE/DNN/IMGCODECS/IMGPROC；lib 仅 4 个 .so）→ **无 calib3d/features2d/flann，不能直接链接回环库**；`/opt/opencv-4.10.0` 安装同样只有 4 模块；系统 `pkg-config opencv4` = 4.2.0。
- 因此用 `/opt/opencv-4.10.0-src/opencv-4.10.0` **新建私有最小 4.10 构建**（不动 `/opt` 现有 build/系统 4.2）：
  ```
  cmake -S /opt/opencv-4.10.0-src/opencv-4.10.0 -B /tmp/ocv410_align_build -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_LIST=core,imgproc,flann,features2d,calib3d -DCMAKE_INSTALL_PREFIX=/tmp/ocv410_align_install \
    -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
    -DBUILD_opencv_python3=OFF -DBUILD_opencv_java=OFF -DBUILD_opencv_js=OFF \
    -DWITH_OPENCL=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_CUDA=OFF -DWITH_OPENMP=OFF -DBUILD_SHARED_LIBS=ON
  cmake --build /tmp/ocv410_align_build --target opencv_calib3d -j2   # 2 核；~3.3min；BUILD_EXIT=0
  cmake --install /tmp/ocv410_align_build
  ```
  编译：GNU 9.4.0；`OpenCV` 4.10.0（lib `.so.410`/`.4.10.0`，source version.hpp 4.10.0）；无改动任何源文件。
- 运行时库拷贝至 `lib410/`；`ldd loop_closure_demo_ocv410`（`LD_LIBRARY_PATH=$PWD/lib410`）全部解析到 `lib410/` 的 **libopencv_{calib3d,features2d,core,flann,imgproc}.so.410**（见 `ldd_ocv410.txt`；无系统 4.2、无 /tmp install 混入；测试命令 `LD_LIBRARY_PATH="$PWD/lib410" ldd ...`）。`version_probe.txt`。
- 编译命令（同源最小集，不改源；脚本 `build_run_ocv410.sh`）：
  ```
  g++ -O2 -std=c++17 -I ../cpp/include -I /usr/include/eigen3 -I /tmp/ocv410_align_install/include/opencv4 \
    ../host_demo/run_loop_closure_demo.cpp ../cpp/src/mono_vo_loop_closure.cpp \
    -L"$PWD/lib410" -Wl,-rpath,'$ORIGIN/lib410' -lopencv_calib3d -lopencv_features2d -lopencv_flann -lopencv_imgproc -lopencv_core \
    -o loop_closure_demo_ocv410
  ```
- 运行：`./loop_closure_demo_ocv410 ../demo_euroc600 ocv410_run_output`；demo 四件套 SHA 与 task-72/v17 相同（loop_db `9e9faa47…` 等）。输出：`ocv410_run_output/{loopclosure_cpp.json,trajectory_tum.txt,...}`。

## 2. 结果对照（同 demo、同源、同 seed）
| 指标 | host OpenCV 4.2（原参考） | **host OpenCV 4.10（本实验）** | **v17 设备 OpenCV 4.10（task-73）** | 4.10 host vs 设备 |
|---|---:|---:|---:|---|
| accepted_loops | 27 | **70** | **70** | **同（70/70 loop 集完全一致）** |
| verified_pairs | 47 | **267** | **267** | 同 |
| candidate_pairs | 2603 | 2603 | 2603 | 同 |
| loop_db_kfs / tracked | 98 / 95 | 98 / 95 | 98 / 95 | 同 |
| cross_seg / same_seg loops | 10 / 17 | **32 / 38** | **32 / 38** | 同 |
| graph nodes / odom / loop edges | 95 / 92 / 27 | 95 / 92 / 70 | 95 / 92 / 70 | 同 |
| cost before → after | 2.030398884 → 0.6239106935 | **8.994663014 → 4.219887854** | **8.994663011 → 4.219887851** | Δ≤3e-9 |
| scales (seg1, seg2) | 0.9255775543, 1.73700953 | **0.935842550, 1.877569615** | **0.9358425498, 1.877569614** | Δ≈1e-9 |
| GN iterations | 17 | **18** | **18** | 同 |
| corrected rows | 556 | **556** | **556** | 同 |
| runtime | 25.36 s（host4.2；重测 25.30s） | **27.60 s**（runtime_ms 27596.46；host） | 73.48 s（runtime_ms 73483.44；设备） | host 更快（x86_64 vs arm64） |
| corrected TUM SHA256 | `4c522f4b…` | **`2259bbcfbbf64f4e6ad7508387782dc5c9c92640c1ac29d39b0044c61c6679bd`** | **`0d70305b7515962f597d3af166947a67be407ce279d903ce297a24aea6c7b422`** | **SHA 不同；见 §3** |
- loop 集对比（`loop_set_comparison.json`）：**host4.10 vs 设备 overlap=70、device_only=0、host410_only=0、identical_loop_set=true**；host4.10 vs host4.2：overlap=16、host42_only=11、host410_only=54（与 task-73 回传一致：设备/host4.10 相同）。
- 完整 host4.10 JSON：`ocv410_run_output/loopclosure_cpp.json`（sha `eff92b67…`）；`run_ocv410.log` 一行摘要。

## 3. TUM 差异（诚实：SHA 不同，但数值同轨迹）
- 行数 556/556；时间戳 **max diff = 0.0**；`tum_diff_host410_vs_device.json`：
  * host4.10 SHA **`2259bbcf…`**；设备 SHA **`0d70305b…`** → **不是逐字节相同**；
  * 293/556 行有数值差；**最大绝对差：tx/ty/tz ≤4.0e-9，qx/qy/qz/qw ≤1.0e-9**（四元数/位置小数点第 9 位舍入；如 row 9 z 0.876812260 vs 0.876812259）。
  * 结论：同一数值轨迹（≤4e-9），**SHA 差异来自 x86_64 host vs arm64 Android 的浮点/编译器舍入**（非 loop 集、非算法、非参数）；若要求设备级同 SHA，需要同架构/同编译器/同 OpenCV build 或按数值容差对比，不能要求 host4.10 SHA == 设备 SHA。
- 与 host4.2 TUM `4c522f4b…` 的差异是真实轨迹差异（不同 loop 集），不能混同。

## 4. 判定 & 建议
1. **版本差异假设坐实（强证据）**：同 demo/同源/同 seed，仅 OpenCV 4.2→4.10，host 从 27/47/2.03→.62 变 **70/267/8.99→4.22/.9358,1.8776/GN18/556 行**，且 **loop 集与设备 70/70 完全相同**；cost/scales Δ≤3e-9。→ v17 设备 70 是 OpenCV 4.10 正常输出；host 4.2 的 27 是旧 OpenCV 参考，**不应作为设备预期/验收目标**（v17 文档/页面已按此修正，addendum 已归档）。
2. **验收/对照建议**：host 参考改用 **OpenCV 4.10**（本 runner 输出即 70/267/…）；设备 TUM 与 host4.10 TUM 用**数值容差**（≤1e-8）或同平台比较，不要用 SHA 等值；host4.2 表标 `OpenCV 4.2-specific`。loop 集/计数/cost/scales/GN/556 行可作为跨平台对齐判据（完全一致）。
3. **不建议**为对齐 27 调参/降阈值；也不要因 TUM SHA 不同称“未复现 70 loops”——计数量/loop 集/cost 已与设备完全一致，SHA 仅 FP 末位。
4. 未做/限制：host4.10 为本机最小源码构建（x86_64 GCC9.4），**非 Android OpenCV SDK 构建**；未匹配 Android 的 NEON/编译 flags/线程；未做更细的 ORB/RANSAC 函数级隔离（版本级已由 loop 集完全一致证明）；单次运行（host4.10 可重复性未测多次；设备两次同 SHA 已由 task-73 给出）；不涉及 Android 改动/发布。

## 5. 产物/复现
- 报告：本文件；summary：`alignment_summary.json`；loop 对比：`loop_set_comparison.json`（脚本 `compare_loops.py`）；TUM 差异：`tum_diff_host410_vs_device.json`（脚本 `compare_tums.py`）。
- 构建/运行：`build_run_ocv410.sh`、`build_ocv410.log`、`run_ocv410.log`、`ocv410_sha256.txt`、`ldd_ocv410.txt`、`version_probe.txt`、`loop_closure_demo_ocv410`、`lib410/`（4.10 运行时库，~18MB 总）。
- 输出：`ocv410_run_output/{loopclosure_cpp.json,trajectory_tum.txt,frames.csv,calib_used.json}`；设备参考：`device_reference/{device_loopclosure_cpp.json,device_trajectory_tum.txt}`（来自 v17 artifact，只读拷贝）。
- 临时构建目录 `/tmp/ocv410_align_build`、`/tmp/ocv410_align_install`（未交付；`build_run_ocv410.sh` 可重建；`/opt` 原 build 未改）。
- 未改：源、旧结果、Android、系统 4.2、`/opt/opencv-4.10.0-build`；只写 `mono_vo/android_port/opencv410_alignment/`。

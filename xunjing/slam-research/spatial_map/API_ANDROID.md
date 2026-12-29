# API_ANDROID — 空间地图引擎 JNI / Java 集成（Android v3.0）

本文给 `android-build`（task-23）与后续 Android 维护者。目标：**最少改动接入已经 host 验证过的 C++ 引擎**；如无法接 JNI，则按 §7 的 Java 镜像算法与验收数字实现并如实标注。

## 1. 交付物

| 文件 | 说明 |
|---|---|
| `android/prebuilt/arm64-v8a/libspatial_map.so` | 预编译 arm64-v8a JNI 库（NDK r26.2, API29, 214,272 B） |
| `android/prebuilt/x86_64/libspatial_map.so` | 预编译 x86_64 JNI 库（AVD x86_64，233,192 B） |
| `android/SpatialMapBridge.java` | Java 桥（**package `com.xunjing.slam`**，与本项目 v2.x Java 包一致） |
| `android/spatial_map_jni.cpp` | JNI 实现（返回 JSON；逻辑与 host demo 相同） |
| `android/CMakeLists.spatial.txt` | 若选择源码编进 app：可 `include()` 的 CMake 片段 |
| `schemas/*.schema.json` | 输出 JSON Schema（geometry/anchor/occupancy_grid/path/benchmark/ikd_map_stats/scene） |
| `out/`, `benchmark.json`, `REPORT.md` | host 实测结果与限制（Android 侧应引用真实数字，不要把 host 时间当 Android 性能） |

两个 `.so` 的 `NEEDED`：`libc++_shared.so`、`libm.so`、`libdl.so`、`libc.so`；`SONAME=libspatial_map.so`；4 个导出符号：`Java_com_xunjing_slam_SpatialMapBridge_nativeVersion`、`..._nativeSyntheticRoomJson`、`..._nativeSyntheticNavJson`、`..._nativeAnalyzeWorld`（`llvm-readelf --dyn-syms` 已核）。

## 2. 接入方式 A：预编译 `.so`（最快）

1. 拷贝 `android/prebuilt/<abi>/libspatial_map.so` 到 `app/src/main/jniLibs/<abi>/`（arm64-v8a 发布包；x86_64 仅 bench/AVD）。
2. 拷贝 `android/SpatialMapBridge.java` 到 `app/src/main/java/com/xunjing/slam/SpatialMapBridge.java`。
3. 确认 APK 已携带 `libc++_shared.so`（现有 native 使用 `ANDROID_STL=c++_shared`，v2.0/v2.1 已打包；如不确认，可看 `unzip -l app-release.apk | grep c++_shared`）。`System.loadLibrary("spatial_map")` 会加载 `libspatial_map.so`。
4. 第一次验证（可在调试按钮/自测里调用，后台线程）：
   ```java
   String json = SpatialMapBridge.nativeSyntheticNavJson();
   // 期望："reached":true, "path_length_m": 8.096..., "cells": 28, "expanded": 109
   ```
   以及 `nativeVersion()` 返回 `xunjing-spatial-map 0.1.0 ...`。

> 若你们 app 的 native 库已用 `libc++_static` 而不是 `c++_shared`，请勿混用：此时优先走方式 B（源码编进同一 CMake target），或把 `libc++_shared.so` 一并打包并确认 ABI 一致。

## 3. 接入方式 B：源码编进 app 的 externalNativeBuild（推荐长期）

在 `app/src/main/cpp/CMakeLists.txt`（已有 `xunjing_slam` target）中：

```cmake
set(XUNJING_SPATIAL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../slam-research/spatial_map"
    CACHE PATH "spatial_map root")
set(XUNJING_SPATIAL_EIGEN_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen"
    CACHE PATH "existing Eigen headers in app")
include(${XUNJING_SPATIAL_ROOT}/android/CMakeLists.spatial.txt)
target_link_libraries(xunjing_slam PRIVATE xunjing_spatial_map)
```
路径请按实际 checkout 相对位置调整（以 app/src/main/cpp 为基准）。`CMakeLists.spatial.txt` 会创建 SHARED 库 `xunjing_spatial_map`，编译：
`src/{geometry,anchor,occupancy_grid,planner}.cpp` + `android/spatial_map_jni.cpp`；include `spatial_map/include`、`spatial_map/tools`（`mini_json.hpp`/`json_io.hpp` 仅 host/JNI 序列化用）、Eigen；无 OpenCV 依赖。把 `SpatialMapBridge.java` 放到 `com/xunjing/slam/` 即可。

若改包名，需要同步把 `spatial_map_jni.cpp` 里的 `Java_com_xunjing_slam_SpatialMapBridge_*` 改为 `Java_<mangled_package>_SpatialMapBridge_*`（`_`→`_1` 等 JNI 规则）并重编 `.so`；**最省事是保留 `com.xunjing.slam` 包**。

## 4. Java 方法

```java
public final class SpatialMapBridge {
    static { System.loadLibrary("spatial_map"); }
    public static native String nativeVersion();
    public static native String nativeSyntheticRoomJson();
    public static native String nativeSyntheticNavJson();
    public static native String nativeAnalyzeWorld(
        double[] xyz, double[] trajectory,
        double[] gravityUp, double[] cameraForward,
        double[] fallbackUp, double[] fallbackForward,
        double[] params, boolean[] flags,
        double[] startWorld, double[] goalWorld);
    public static double[] buildDefaultParams();
    public static boolean[] buildDefaultFlags();
    public static String analyzeRelative(double[] xyz, double[] trajectory);
    public static String analyzeWithManualUp(double[] xyz, double[] trajectory,
                                             double[] gravityUp, double cameraHeightM);
}
```

所有方法返回 JSON 字符串；失败返回 `{"schema":"xunjing.spatial.jni_result.v1","error":"...","native_version":"..."}`。**请放后台线程调用**（含 RANSAC + JSON 序列化，输出可达几十 KB；非每帧实时接口）。JNI 方法没有抛 Java 异常，错误在 JSON `error` 中。

### 输入约定

- `xyz`：flat `(x,y,z)*N`，世界系 VO 点（真实 map：`map_points[].xyz`，可追加 `semantic_points[].xyz` 或 `objects[].center`；建议至少 map_points，`N>=3`）。
- `trajectory`：flat `twc`（相机中心）序列，长度 3M；真实 map：`trajectory[].twc`；可空（无轨迹时参考相机=起点或原点）。
- `gravityUp`：世界系“上”方向（3 个数，不需单位长度），来自 IMU 重力+相机-IMU 旋转或用户显式输入；**空数组/null = 无重力**（不会猜）。注意不是重力加速度向量（若从加速度计来，一般取其反方向/已旋转到世界系的 up）。
- `cameraForward`：世界系相机光轴（真实 map 可由 `Rwc*(0,0,1)` 得到）；空数组则用 `fallbackForward`。
- `fallbackUp/fallbackForward`：无重力相对演示的投影法向/航向；真实 map 默认 `{0,0,1}` / `{0,1,0}`（**任意投影，不是重力**）。无重力时必须给合法 3 向量，否则用内部默认。
- `startWorld/goalWorld`：可选 A* 起终点 `{x,y,z}`；空数组时若轨迹≥2 点，则自动选**投影最远的两轨迹点**（host demo 对真实 map 得 twc[8]→twc[99]）；若只有 1 点/无轨迹则用参考相机位置。
- 参考相机位置（用于地面高度/判别）：`trajectory` 最后一点；若轨迹为空则用 `startWorld`（或原点）。**不是 startWorld 覆盖相机位置**（当有轨迹时）。
- 平面 RANSAC 阈值、A* 等均在 `params[]`；默认参数见 §5。

### `params[]` 顺序（长度 15；短数组按默认补）

| idx | 常量 | 含义 | 默认 |
|---:|---|---|---:|
| 0 | `P_CAMERA_HEIGHT_M` | 参考相机高于地面 H_m（米）；≤0 无 | 0 |
| 1 | `P_KNOWN_CELL_M` | 已知网格单元真长 L_m（米）；≤0 无 | 0 |
| 2 | `P_OBSERVED_CELL_UNITS` | 同一单元在 VO 中的长度；≤0 无 | 0 |
| 3 | `P_DESIRED_CELL_M` | metric 时网格格长（米） | 0.25 |
| 4 | `P_DESIRED_CELL_UNITS_UNSCALED` | 无尺度时格长（VO units） | 0.25 |
| 5 | `P_PLANE_THRESHOLD` | 平面 RANSAC 距离阈值（VO units） | 0.20 |
| 6 | `P_PLANE_MIN_INLIERS` | 最少内点 | 30 |
| 7 | `P_PLANE_MAX_PLANES` | 最多平面 | 6 |
| 8 | `P_OBSTACLE_MIN_HEIGHT_UNITS` | 障碍高度带下界（沿 up，相对网格平面） | 0.10 |
| 9 | `P_OBSTACLE_MAX_HEIGHT_UNITS` | 障碍高度带上界；≤0 无上界 | 0 |
| 10 | `P_INFLATION_UNITS` | 障碍膨胀半径（VO units） | 0 |
| 11 | `P_GROUND_FREE_BAND_UNITS` | 地面带 free 的高度半宽 | 0.05 |
| 12 | `P_TRAJECTORY_CORRIDOR_UNITS` | 轨迹横向 free 廊道半径 | 0.6 |
| 13 | `P_MIN_NORMAL_UP_DOT` | 地面候选水平阈值 | 0.90 |
| 14 | `P_MARGIN_CELLS` | 网格边界外扩格数 | 2 |

注意高度/膨胀/走廊/边界均以 **anchor 世界单位（VO units）** 计，**不是米**；metric 场景（如合成 H=1.5m 的房间）scale=1 时两者一致；真实手动假设 scale=0.4657 时 `0.25m = 0.5368 units`。`analyzeWithManualUp` 已把其“米”参数换成对应 units（0.30/0.20/4.50）。

### `flags[]` 顺序（长度 7；短数组按默认补）

| idx | 常量 | 默认 | 含义 |
|---:|---|---|---|
| 0 | `F_ALL_OBSTACLES` | `true`* | true：忽略高度带，所有输入点都可作障碍（相对演示）；false：按 `[obstacle_min, obstacle_max]` 高度带筛选 |
| 1 | `F_ALLOW_UNKNOWN` | `true`* | A* 是否允许经过 Unknown（按 `unknown_cost_multiplier=1.5` 计费）；host 合成 nav 用 false |
| 2 | `F_SMOOTH_PATH` | `true` | 计算 LOS 平滑路径 |
| 3 | `F_ALLOW_RELATIVE_FALLBACK` | `true` | 无重力时是否仍构建相对投影 frame |
| 4 | `F_MARK_GROUND_FREE` | `true` | ground 带内点标 free |
| 5 | `F_MARK_TRAJECTORY_FREE` | `true` | 轨迹标 free（+corridor） |
| 6 | `F_FORCE_TRAJECTORY_FREE` | `true` | 膨胀后强制轨迹格 free |

`buildDefaultFlags()` 为 `true,true,true,true,true,true,true`（即 * 为 true）；host 的 `analyzeRelative` 用它。`analyzeWithManualUp` 将 `F_ALL_OBSTACLES=false` 并设高度带。若你的 Java 镜像默认值不同，请保持字段语义与 `params` 一致。

### 返回值 JSON（`schemas/`）

`nativeAnalyzeWorld` 返回：
```json
{
  "schema": "xunjing.spatial.jni_result.v1",
  "native_version": "xunjing-spatial-map 0.1.0 ...",
  "generated_utc_ms": 1798...,
  "geometry": { ...geometry.schema.json... },
  "anchor":   { ...anchor.schema.json... },
  "grid":     { ...occupancy_grid.schema.json... },
  "path":     { ...path.schema.json... }
}
```
- `geometry`: `planes[]`（`id,normal,d,centroid,extent_min,max,inlier_count,inlier_ratio,rms,orientation,inlier_indices`）、`lines[]`（`id,point,direction,start,end,inlier_count,length,rms,inlier_indices`）、`residual_count/residual_points`、参数与 summary。
- `anchor`: `available,ground_available,scale_available,metric,gravity_aligned,frame_usable,mode,gravity_source,reason,notes,ground_plane,ground_anchor_point,grid_origin,u_axis,v_axis,up_axis,cell_m,cell_units,scale_m_per_unit,grid_cols,grid_rows,confidence,confidence_note`。
- `grid`: `cols,rows,cells(0/1/2 行主序),ascii(rows 行从 +v 顶行到 -v 底行，'?'未知/'.'free/'#'occupied),origin,u_axis,v_axis,up_axis,cell_units,cell_m,scale_m_per_unit,metric,gravity_aligned,anchor_mode,stats,options`。
  - Java 可直接用 `ascii` 画 2D 网格，`cells` 做精确坐标/点击；cell 世界中心 = `origin + (i+0.5)*cell_units*u_axis + (j+0.5)*cell_units*v_axis`。
- `path`: `reached,status,message,start_cell,goal_cell,cells,world_points,path_length_cells,path_length_units,path_length_m,path_cost,expanded,metric,smoothed_world_points,smoothed_length_units,smoothed_length_m`。`world_points` 为格中心；画线可用 `smoothed_world_points`（若有）或 `world_points`。
- `nativeSyntheticRoomJson()`：`geometry` + `anchor`（以及 null grid/path）。
- `nativeSyntheticNavJson()`：`anchor` + `grid` + `path`（geometry null）。

### 真实 v2.1 map 调用建议（Java）

```java
// 假设已从 map.json 解析出：
//   xyz: map_points[].xyz (+ 可选 semantic_points)
//   traj: trajectory[].twc
//   fwd:  trajectory 最后一帧 Rwc * (0,0,1)（可选；为空即用 fallbackForward）
String relative = SpatialMapBridge.analyzeRelative(xyz, traj);
// 解析 JSON：expected anchor.available=false, mode=relative_unscaled_projection,
// metric=false, path_length_m=0；这是【非重力、非米制】相对演示。
// 若 UI 要“手动假设尺度”，必须让用户明确设置 up/H 并显示 manual/hypothesis 标签：
String manual = SpatialMapBridge.analyzeWithManualUp(xyz, traj,
        new double[]{0,-1,0}, 1.0); // 示例假设；不是实测重力
```
**不要**把 `analyzeRelative` 的路径长度/网格当米制或导航安全结果；`anchor.available=false` 应在 UI 有明确提示。若要自动重力/尺度，需上游 v3 有真实 IMU + 相机-IMU 外参或用户输入 H_m/L_m。

### 已知默认/实测值（供集成对账）

- 真实 map：`anchor.available=false`；6 平面（inliers 151/101/68/43/43/37，RMS 0.091–0.109；443/600），0 线，157 residual；相对 grid 116×161（free 94/occ 377/unknown 18205）；相对 A* 10 cells / 3.078 VO units / expanded 16 / smoothed 3.010 units（`metric=false, path_length_m=0`）。
- 真实 map + 手动 up=(0,-1,0), H=1.0m：`available=true`, ground plane#1, `|n·up|=0.9654`, H_units=2.1473, `scale=0.46570 m/unit`, cell 0.25m (0.5368 units), grid 96×82。**仅手动假设**，不是自动结果；网格 free 仅 2 格（地面带被其他点占据/投影覆盖），A* 仅 2 cells（0.537 units=0.25m 名义步长），不要拿它证明导航。
- 合成 nav（`nativeSyntheticNavJson()`）：grid 36×28, free 416/occ 583/unknown 9；A* reached, 28 cells, 8.096m, expanded 109, smoothed 7.904m；可作 JNI 通路的运行时 smoke 断言。
- 合成 room：6/6 平面、3/3 线、scale≈1.0009；可作 geometry/anchor 通路的 smoke。

## 5. 版本与 ABI

- 库版本字符串：`xunjing-spatial-map 0.1.0 (C++17, Eigen-only, task-22)`；无独立 SO version；API 以本文件 + `SpatialMapBridge.java` 为准。
- arm64-v8a：`android/prebuilt/arm64-v8a/libspatial_map.so`；x86_64：`.../x86_64/libspatial_map.so`；均为 API29 目标、C++17、`-O2`、`-fPIC -shared`、`-fvisibility=hidden`（JNIEXPORT 显式导出）。
- 重新编译（Windows PowerShell，NDK 位于 `.toolchains\sdk\ndk\26.2.11394342`）：
  ```powershell
  # 将 TMP/TEMP 指到可写目录（Windows clang 在默认 temp 可能报 Permission denied）
  $env:TMP="$pwd\build\ndk_tmp"; $env:TEMP=$env:TMP
  $clang="D:\视觉仓储\.toolchains\sdk\ndk\26.2.11394342\toolchains\llvm\prebuilt\windows-x86_64\bin\clang++.exe"
  & $clang --target=aarch64-linux-android29 -std=c++17 -O2 -fPIC -shared -fvisibility=hidden `
    -Wno-deprecated-declarations -Wl,-soname,libspatial_map.so `
    -I include -I tools -I ..\..\android\app\src\main\cpp\third_party\eigen `
    src\geometry.cpp src\anchor.cpp src\occupancy_grid.cpp src\planner.cpp android\spatial_map_jni.cpp `
    -o android\prebuilt\arm64-v8a\libspatial_map.so
  ```
  x86_64 同样改 `--target=x86_64-linux-android29` / 输出路径。

## 6. 验证清单（android-build）

1. `nativeVersion()` 返回预期字符串（说明 .so 已加载）。
2. `nativeSyntheticNavJson()`：`reached=true, status=ok, path_length_m≈8.096, expanded=109`；`grid.cols=36,rows=28`；`anchor.mode=gravity_height`。
3. `nativeSyntheticRoomJson()`：`geometry.planes.length=6, lines.length=3`，`anchor.available=true, scale≈1.0009`。
4. 真实 map `analyzeRelative(xyz,traj)`：`anchor.available=false, mode=relative_unscaled_projection, gravity_aligned=false, metric=false`；`geometry.planes.length=6, lines.length=0`；`path.reached=true, path_length_m=0, path_length_units≈3.078`；grid `116x161`。若真实 map 的 xyz 只传了 600 map_points（与 host 相同），结果应一致（注意 host `extent` 还包含 semantic_points+trajectory；JNI 内部 extent=xyz+trajectory+start/goal，若你只传 map_points，anchor bbox 会变小，grid 尺寸/路径可能不同——**建议 xyz 传 map_points + semantic_points，trajectory 全传**，与 host 对齐；但不要伪造）。
5. 失败路径：空/非法 `xyz` 返回 `error`，App 不崩（线程捕获）。
6. 记录实际 Android 耗时/内存（我们未测）；JNI 分析与 RANSAC 是离线程工作，不要阻塞 UI。

## 7. 若改为 Java 镜像（无 JNI 时间时）

按以下算法/参数做等价实现，并明确标注“Java 镜像，非 JNI libspatial_map.so”；host benchmark 只作对照，不要声称 Android 达到同样速度。验收数字同上（合成 nav 8.096m；真实相对 3.078 units；真实 6 平面/0 线；真实默认 anchor unavailable）。

- **ikd 增量地图**：体素 key=(floor(x/v),floor(y/v),floor(z/v))，先占先得；kNN 用全量精确暴力即可（真实 600 点足够）；host benchmark 用 N=5k/20k/50k/100k 说明 C++ 树加速；Java 若只做真实 600 点，暴力 kNN <1ms 量级（需你实测）。若要镜像树：alpha=0.75, deleted ratio=0.30, 136B/node 仅 C++ 结构；查询排序 (dist2,id)。
- **平面 RANSAC**：阈值 real=0.20（VO 单位）、max_planes=6、min_inliers=30、iterations=1600、PCA 精修 2 轮、seed 0x5A17C0DE；无 up → orientation unknown；合成 threshold=0.05m, min_inliers=80, iterations=1400。
- **线 RANSAC**：在平面残差上做，阈值 real=0.10、min_inliers=12、min_length=0.5、iterations=3000；真实应得 0 条（不要硬造）。
- **anchor**：公式见 `REPORT.md §4.1`/`anchor.hpp`；真实默认无重力→unavailable；合成 room H=1.5m→scale≈1.0009；手动假设 up=(0,-1,0), H=1→scale≈0.4657、ground index=1、|n·up|=.9654。
- **栅格**：真实相对：fallback up=(0,0,1), fwd=(0,1,0), cell=0.25 units, all points obstacles, corridor 0.6, force trajectory free, allow unknown 1.5×, no inflation, smooth；合成 nav：cell 0.25m, inflation 0.30m, obstacle height band [0.10,2.0]m, ground band 0.08m。
- **A***：8 邻域，直 1/对角√2，octile 启发，默认禁角穿，未知成本 ×1.5；`path_length_cells` 按步长；`path_length_units=*cell_units`；仅 metric 才 `*scale`。合成 nav 期望 8.096m/28 cells/109 expanded；真实相对期望 3.078 units/10 cells/16 expanded。
- 若 Java 结果与上述有差异（尤其真实 map 的 bbox/网格尺寸），先检查输入点集是否与 host 一致（是否含 semantic_points、start/goal 是否加入 extent、fallback 参数、cells 行列方向），不要用改数字来对齐。

## 8. 与 android-build 的交接状态

- 已通过 `send_message` 给 `android-build` 发送：文件路径、预编译 `.so`、Java API 签名、params/flags、真实/合成实测值、JNI 依赖与源码集成说明（2026-12-28）。
- 截至本文件写就：**JNI 库已编出并核符号，但尚未在 app/AVD 中运行**；由 android-build 决定走预编译 `.so` / 源码 CMake / Java 镜像，并负责其 Android 实测与 README。若他们选择 JNI 并反馈包名/签名问题，我们保持 `SpatialMapBridge` 名称不变，仅需按 JNI 命名规则同步。
- 我们的 host 测试/基准/输出不依赖 Android，可独立复现（`scripts/run_all.sh`）。

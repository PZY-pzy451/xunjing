# Android v3.0 集成包 — spatial_map（task-22 ↔ task-23）

本目录给 `android-build` 的**即用集成包**：预编译 JNI 库 + Java 桥 + CMake 片段 + 源码。完整接口/参数/验收数字见 [`../API_ANDROID.md`](../API_ANDROID.md)；host 实测与限制见 [`../REPORT.md`](../REPORT.md)。

## 文件

| 文件 | 说明 |
|---|---|
| `prebuilt/arm64-v8a/libspatial_map.so` | arm64 发布用 JNI 库（NDK r26.2, Android API29, Eigen-only） |
| `prebuilt/x86_64/libspatial_map.so` | x86_64 模拟器/bench 用 |
| `SpatialMapBridge.java` | Java JNI 桥，**package `com.xunjing.slam`**，与现有 App 同包 |
| `spatial_map_jni.cpp` | JNI 实现（返回 JSON；同 host demo 逻辑） |
| `CMakeLists.spatial.txt` | 源码集成 CMake 片段（若不想用预编译 .so） |

## 最快路径（预编译 `.so`）

1. 复制 `prebuilt/arm64-v8a/libspatial_map.so` 到 `app/src/main/jniLibs/arm64-v8a/`（x86_64 同理，若做 AVD）。
2. 复制 `SpatialMapBridge.java` 到 `app/src/main/java/com/xunjing/slam/`（**保持 package/类名**，否则 JNI 符号不匹配）。
3. 确认 APK 已有 `libc++_shared.so`（现有 v2.x native 已以 `c++_shared` 打包；可用 `unzip -l *.apk | findstr c++_shared` 查）。`libspatial_map.so` 的 NEEDED 为 `libc++_shared.so, libm.so, libdl.so, libc.so`。
4. 在后台线程自测：
   ```java
   String nav = SpatialMapBridge.nativeSyntheticNavJson();
   // 检查 "reached": true, "path_length_m": 8.096..., "expanded": 109, "cols": 36, "rows": 28
   String room = SpatialMapBridge.nativeSyntheticRoomJson();
   // 检查 planes 长度 6, lines 长度 3, anchor.available true, scale ~1.0009
   String rel = SpatialMapBridge.analyzeRelative(xyz, traj);
   // 真实 v2.1 map：anchor.available=false, mode relative_unscaled_projection,
   // metric=false, path_length_m=0, grid 116x161（若 xyz=map_points+semantic_points, traj 全量）
   ```
   `nativeVersion()` 应返回 `xunjing-spatial-map 0.1.0 (C++17, Eigen-only, task-22)`。

### 从 `map.json` 取输入（Java 侧）

现有 `MonoMapStore` / `org.json` 已能解析地图；构造：
- `xyz`：`map_points[].xyz` 三元组依次展开；建议**同时追加** `semantic_points[].xyz`（host 实际输入含 15 个语义点；不追加也可以，但网格/起终点范围会略有差异，**不要硬对齐 host 数字**）。
- `trajectory`：`trajectory[].twc` 三元组依次展开（113 poses）。
- `cameraForward`：可用最后一帧 `Rwc` 乘 `(0,0,1)` 后展开；或传空数组（会使用 fallbackForward）。
- `gravityUp`：真实 v2.1 map **没有** IMU/重力 → 传 `new double[0]` 或 `null`；不要用 IMU 旧数据假装。
- `startWorld/goalWorld`：传空数组即可（native 会自动选投影最远轨迹点对）。

## 源码集成（推荐长期，避免 STL 版本/包名问题）

```cmake
set(XUNJING_SPATIAL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../slam-research/spatial_map"
    CACHE PATH "spatial_map root")
set(XUNJING_SPATIAL_EIGEN_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen"
    CACHE PATH "existing Eigen headers")
include(${XUNJING_SPATIAL_ROOT}/android/CMakeLists.spatial.txt)
target_link_libraries(xunjing_slam PRIVATE xunjing_spatial_map)
```
（相对路径按你 app CMake 所在深度调整。）片段只新增共享库 `xunjing_spatial_map`（`libspatial_map.so`），源文件 `src/{geometry,anchor,occupancy_grid,planner}.cpp` + `android/spatial_map_jni.cpp`，无 OpenCV 依赖。

## 行为/边界提醒（务必在 UI/文案中保留）

- **真实 v2.1 地图**是 EuRoC MH01 离线回放的单目相对尺度地图（无 IMU/重力、非米制）；`analyzeRelative` 的 `anchor.available=false`、`metric=false`、`path_length_m=0` 是**故意设计**，不要显示成“已定位到真实地面/已恢复米制”。
- 相对网格只是**演示**：94 free cells 主要来自 0.6 units 宽轨迹走廊；free/unknown 不代表真实可通行性；A* 不能在仓库里当真导航。
- `analyzeWithManualUp(xyz, traj, up, H_m)` 是**调用方手动假设**（示例上 `up=(0,-1,0), H=1.0m` → ground#1、|n.up|=.9654、H_units=2.147、scale=0.4657 m/unit）。只可标注为“手动假设/演示”，不能当测得重力/真实米制。真实 map 地面是倾斜候选，网格 free 极少；不要据此宣称导航可用。
- 合成自测结果（nav 8.096m/28 cells/109 expanded；room 6 平面/3 线/scale 1.0009）可用于验证 JNI/Java 镜像链路，但它们是合成场景，不是真机/真实仓库精度。
- 我们**未在 Android App/AVD 运行 JNI**（`.so` 仅 NDK 编译 + ELF 符号检查）；Android 侧性能/内存需你实测。若改走 Java 镜像，请参考 `API_ANDROID.md §7` 的参数与验收值，并注明“Java 镜像，非 JNI 库”。

## 问题反馈

如需要改包名/签名或发现 JNI 加载/JSON 解析问题，给 `cpp-core` 发消息；我会保持 `SpatialMapBridge` 的 native 方法名与字段结构稳定。host 证据：`../build/spatial_tests.log`、`../benchmark.json`、`../out/`。

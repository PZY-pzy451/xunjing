# v23.0.0 / code32 — 修复 `map.json has too few map_points (<3)`：无稀疏点也能生成稠密地图

> **用户反馈**：`map.json has too few map_points(<3)`，当前经常遇到，要求解开生成稠密地图。
> **结论**：修复在原生稠密引擎 + Android 保存链路。**旧/小地图 `map_points` 只有 0–2 个时，不再直接报错**：用捕获的关键帧做 **ORB 匹配 + 已知 VO 位姿两射线三角化**，得到同 VO 相对单位下的对齐点，再走原来的 MiDaS → RANSAC 深度对齐 → TSDF → Marching Cubes。
> **API35 x86 AVD 实测**：人为把真实 40 关键帧地图的 `map_points` 清空为 0，点「生成稠密」→ **成功**：40/40 关键帧，**25,038 顶点 / 44,591 三角 / 25,038 点**，15,059ms，fallback 使用 3,046 个 ORB/位姿三角化点、11 对关键帧；自动打开 3D 查看器可见网格。普通地图（1,565 个 `map_points`）路径 host 回归成功且 `map_points_source=map.json`。
> **未验证**：arm64/Mi8SE 实机运行、API29 v23、真实手机性能；fallback 的几何精度没有 GT 验证，可能弱于真实稀疏点对齐。仍是研究/离线稠密，不是实时建图，也不代表标定/导航问题已解决。

## 1. 根因

报错来自 `slam-research/dense_ondevice/src/dense_ondevice.cpp` 的 `loadBundle()`：

```cpp
const auto& pts = mp["map_points"];
if (!pts.isArray() || pts.size() < 3) { *err = "map.json has too few map_points (<3)"; return false; }
```

稠密引擎逐帧用 `map.json` 的稀疏 VO 地图点做 `z_vo ≈ a*z_rel + b` 的 RANSAC 线性深度对齐，**至少 3 个**点才启动。触发来源：
- v20 及更早的 Stream VIO 保存的 map：`map_points` 为空（v21 才补真实 map3d）；
- 追踪/建图时间很短或点被过滤后只剩 <3 个点的扫描；
- v21 Stream 曾用“轨迹锚点 filler”凑 3 个点；那是相机中心，不是真实深度对应，对齐质量不可靠（v23 删除）。

## 2. 修复内容

### 2.1 原生 `dense_ondevice 0.2.0-v23`（`slam-research/dense_ondevice/src/dense_ondevice.cpp`）
- 仅当 `map.json` 有效 `map_points < 3` 时启用 **fallback**；`>=3` 时完全走原路径（不改变正常结果）。
- fallback 流程（C++17 / OpenCV features2d+calib3d，Android OpenCV 4.10 SDK）：
  1. ORB 1500 特征（HARRIS，31×18），对相邻与间隔 2 的关键帧做 `knnMatch(k=2)`，ratio test 0.75；
  2. 过滤像素位移 `<1.5px`（近无穷远/重复纹理）与 `>120px` 的匹配；
  3. 用每帧 K/D `undistortPoints` 到归一化坐标；
  4. 已知 VO 位姿 `p_world = Rwc*p_cam+twc`：`R12 = R2^T R1`，`t12 = R2^T(t1-t2)`（相机1→相机2）；
  5. **两射线闭式三角化**：`R12*r1*λ1 - ray2*λ2 = -t12`，最小二乘求深度；
  6. 门控：两帧深度为正、`0.05<z<200`、视差 1°–60°、两帧 K/D 重投影误差 <3px；
  7. 每对最多 350 点、总最多 3000 点，不足则继续下一对；失败才返回明确错误；
  8. 结果写入 `dense_meta.json`：`map_points_source="fallback_orb_known_pose_triangulation"`，`map_points_fallback{used, points, from_map_json, orb_pairs, orb_raw_matches, note}`；`ondevice_result.json` 同样带 `map_points_source/map_points_fallback/map_points_used`。错误信息会带 fallback 的 raw/pairs 原因。
- 版本字符串：`xunjing-dense-ondevice 0.2.0-v23 (… ORB/known-pose fallback for <3 sparse map points …)`。

### 2.2 Android 保存链路（`StreamActivity.java`）
- **删除** v21 的“轨迹锚点 filler”：不再把相机中心伪造成 `map_points` 去骗过 `<3` 检查。
- 保留真实 `MonoSlamEngine.Frame.map3d` 稀疏点；如果本次真实点 <3，原样保存，由 v23 原生 fallback 处理。
- `map_points_kind` 注明 `no real VO landmarks (<3) -> dense_ondevice ORB/known-pose fallback`。
- 其他保存/生成路径（主扫描、WorldDetail「生成稠密」、DenseMap 旧入口）都走同一 native 库，自动获益；版本 **23.0.0 / code32**。

### 2.3 重编译 / 部署
- 原生库重新编译（NDK r26.2 clang17，x86_64 + arm64-v8a）并复制到 `app/src/main/jniLibs/<abi>/libdense_ondevice.so`：
  - x86_64 prebuilt 279,512 B SHA-256 `821329771c03b3b469d849fcf9f88cc121ed994a92ba27b613776a7141c7193f`
  - arm64-v8a prebuilt 260,504 B SHA-256 `bb50af2782a00e1763006432c09944b4394a2a262133064cf0bb6b0b00a1b808`
- 构建日志：`build-logs/v23-dense-fallback/bench-build-final.log`、`arm64-build-final.log`。无 clean；x86 bench 最后构建后、arm64 最后构建，互不覆盖源码（先存 bench APK 再构建 arm64）。
- `slam-research/dense_ondevice/build/`：host fallback 验证脚本/输出、NDK 构建日志（`ndk_build.log`）、`test_tmp/fallback_orb`、`test_tmp/normal_orb`、`test_tmp/out_fallback`、`test_tmp/out_normal`。

## 3. 实测证据

### 3.1 API35 AVD（Android15 / x86_64 / 1080×2340 / 2048MB）
测试对象：用 v21 真实 40 关键帧 EuRoC 回放数据制备 `map_fb0`，**`map.json` 中 `map_points=[]`**，其余真实 Rwc/twc/K/D/图像保留；推到 app files 的 `mono_maps/map_fb0`。统一地图库显示 `Fallback ORB test (map_points=0)`，`稀疏✓ 稠密—`。
1. 点统一卡「生成稠密」→ 进入本机生成页（v23 native 加载成功）；
2. `ONDEVICE native start … keyframes=40 maxDim=128`；
3. 约 15s 后：
```
ONDEVICE done map=map_fb0 keyframes=40/40 V=25038 T=44591 P=25038 ms=15059 depth_ms=10660 align_ms=820 tsdf_ms=1678 mc_ms=41 files=6 cancelled=false dir=…/dense_maps/ondevice_map_fb0
ONDEVICE auto open 3D viewer entry=ondevice_map_fb0
ONDEVICE ui state=SUCCESS map=map_fb0 stage=完成：本机生成 25038 顶点 / 44591 三角 / 25038 点
```
4. 设备 `dense_meta.json`：`map_points_source="fallback_orb_known_pose_triangulation"`；`counts.sparse_vo_map_points=3046`；fallback `used=true, points=3046, from_map_json=0, orb_pairs=11, orb_raw_matches=4681`；`vertices=25038, triangles=44591`；3D 截图可见实体网格。
5. logcat 无 FATAL/OOM；此前无 fallback 时同一路径报 `map.json has too few map_points (<3)`。
- 证据：`build-logs/v23-dense-fallback/device-run/{v23-dense-final2.png, v23-dense-logcat2.txt, dense_meta_map_fb0.json, v23-logcat-API35.txt}`。

### 3.2 Host 回归/验证（WSL，OpenCV 4.10 DNN + features2d/calib3d）
| 数据集 | map_points | 结果 | 耗时 | 输出 |
|---|---:|---|---:|---|
| `fallback_orb`（同一 40KF，空 `map_points`） | 0 | **ok**，40/40 帧，used 11 对，3046 fallback 点，`map_points_source=fallback_orb_known_pose_triangulation` | 7.3s（maxDim96） | V13,129 / T23,377 |
| `normal_orb`（同一 40KF，原 1,565 点） | 1565 | **ok**，40/40 帧，`source=map.json`，fallback 未启用 | 7.1s（maxDim96） | V18,341 / T32,486 |

（Host 与 Android 的 ORB/对齐细节/CPU 数值不同，V/T 不完全一致是预期；设备数字以 3.1 为准。）

### 3.3 回归边界
- 普通 map 的 `map_points>=3` 路径未改：host 1,565 点路径成功；原 WorldDetail 在稠密已就绪时不显示「生成稠密」。
- 0 关键帧/缺图/无法三角化（<3 有效点）仍会失败，并给出带 `from_map_json/points/pairs` 的错误——不会伪造成功。
- **未测**：API29 v23；arm64 物理机/Mi8SE；其他真实旧 map 的批量重建；fallback 的 GT/精度；PSS。**标定未解决；不是实时 SLAM/产品级。**

## 4. 交付与复现

- 交付目录 `视觉仓储_手机采集APK/v23.0.0-dense-fallback/`：`xunjing-v23-arm64-v8a.apk`、`xunjing-v23.0.0-arm64.zip`、`xunjing-v23-x86_64.apk`、本 README、`verification.json`、`SHA256SUMS.txt`、`preview/`。
- 版本：`versionName=23.0.0`, `versionCode=32`；arm64 APK 仅 `lib/arm64-v8a/`，x86 bench 仅 `lib/x86_64/`；dev key 同前。
- 证据目录 `xunjing/android/artifacts/v23.0.0-dense-fallback/`（含 device-run、host test、native 源码 diff/构建日志、脚本）。
- 复现：`slam-research/dense_ondevice/scripts/build_ndk.ps1`（两 ABI）→复制 prebuilt 到 jniLibs→gradle `:app:assembleRelease -PbenchX86` / `:app:assembleRelease`。
- 不会自动重试无限 fallback；仅对“有效 map_points<3”的 map 生效；参数/门控在 `triangulateFallbackPoints()` 中可审计。

**一句话：`too few map_points (<3)` 的旧/小地图现在能靠关键帧 ORB+已知位姿三角化补出对齐点并真实生成稠密网格；API35 上已用 0 map_points 的 40 关键帧地图验证成功；正常有 map_points 的路径保持原样。**

# v23 修复 `map.json has too few map_points (<3)` — 无稀疏点/旧地图也能生成稠密地图

**日期：** 2026-12-29 深夜（user 反馈后热修）  
**用户问题：** 当前经常遇到 `map.json has too few map_points(<3)`，要求解开生成稠密地图。  
**结论：** 根因是 `libdense_ondevice` 做 MiDaS 深度对齐时硬性要求 `map.json` ≥3 个稀疏 map_points；v20/更早 Stream 地图没有点、小扫描点太少、或 v21 用相机中心“锚点”凑数。**v23 已在原生引擎加入 fallback：`map_points<3` 时用关键帧 ORB 匹配 + 已知 VO 位姿两射线三角化得到对齐点，再走原 MiDaS→RANSAC→TSDF→MC。** API35 x86 AVD 用真实 40 关键帧、`map_points=[]` 的地图实测生成成功：**25,038 顶点 / 44,591 三角 / 25,038 点，15.06s**。普通地图（1565 点）路径 host 回归成功、原逻辑不变。**未测：arm64/Mi8SE 实机、API29 v23；fallback 无 GT 精度验证；标定/实时/产品级限制未变。**

## 1. 问题定位

- 报错字符串来自 `slam-research/dense_ondevice/src/dense_ondevice.cpp` `loadBundle()`：`if (!pts.isArray() || pts.size() < 3) → "map.json has too few map_points (<3)"`。
- 稠密对齐每帧需要 VO 地图点：`z_vo ≈ a*z_rel + b`（MiDaS 相对深度→VO 单位）RANSAC；没有≥3点直接拒绝。
- 触发面：
  - v20 及以前 Stream VIO 保存的 map：`map_points` 为空（v21 才改为真实 `map3d`）；这些旧 map 在 v22 统一 World 库中可见，点「生成稠密」即报错；
  - 短扫描/追踪稀疏只剩 0–2 点的地图；
  - v21 Stream 曾把轨迹点/相机中心当锚点凑3个（`trajectory anchors fallback`），不是真实 3D 对应，对齐不可靠。
- Hi-level：这不是用户扫描操作问题，而是稠密引擎前置条件过强（要求稀疏点必须≥3），缺少无点时的对齐回退。

## 2. 修复（v23.0.0 / code32）

### 2.1 原生 `dense_ondevice 0.2.0-v23`
文件：`slam-research/dense_ondevice/src/dense_ondevice.cpp`
- **仅当有效 `map_points<3`** 时调用新 `triangulateFallbackPoints()`；≥3 走原逻辑（不改变正常结果）。
- 流程：
  1. ORB(1500, HARRIS, 31×18) 对相邻 keyframe 及 gap=2 keyframe 做 knnMatch(k=2)，ratio 0.75；
  2. 过滤像素位移 <1.5px（近无穷远/重复纹理）和 >120px；
  3. `undistortPoints`（各帧K/D）→ 归一化坐标；
  4. 已知 `p_world=Rwc*p_cam+twc` 推导 `R12=R2^T R1, t12=R2^T(t1-t2)`；
  5. 两射线闭式三角化 `[R12*r1, -ray2][λ1,λ2]^T=-t12`（最小二乘）；
  6. 门控：两帧正深度且 `0.05<z<200`、视差1°–60°、K/D 重投影两帧<3px；
  7. 每对≤350点、总≤3000点；pairs 不足继续；**失败才报错**（错误带 fallback 原因）；
  8. 元数据：`dense_meta.json`/`ondevice_result.json` 写入 `map_points_source="fallback_orb_known_pose_triangulation"`、`map_points_fallback{used,points,from_map_json,orb_pairs,orb_raw_matches,note}`。
- 重新交叉编译并部署：`dense_ondevice/scripts/build_ndk.ps1`（NDK r26.2 clang17）→ `prebuilt/{x86_64,arm64-v8a}/libdense_ondevice.so` → `android/app/src/main/jniLibs/<abi>/`。
  - x86_64 279,512B SHA `821329771c03b3b469d849fcf9f88cc121ed994a92ba27b613776a7141c7193f`
  - arm64-v8a 260,504B SHA `bb50af2782a00e1763006432c09944b4394a2a262133064cf0bb6b0b00a1b808`

### 2.2 Android 保存链路
`StreamActivity.java`：**删除轨迹锚点 filler**；真实 `Frame.map3d` 点<3 时原样保存，由 native fallback 处理；`map_points_kind` 标明 fallback。主扫描/WorldDetail「生成稠密」/旧 Dense 入口共用同一 native，自动生效。版本升 23.0.0 / code32。

### 2.3 不掩盖边界
fallback 是 **ORB+已知位姿三角化**，不是假点、不伪造成功；但它没有 GT 精度验证，可能比真实 map_points 对齐更弱/更噪。若关键帧<2、图像缺失或没有≥3个有效三角化点，仍然失败并明确原因。

## 3. 实测

### 3.1 API35 AVD（Android15/x86_64/1080×2340/2048MB）— 直接复现用户场景
- 用 v21 真实 40 关键帧 EuRoC 回放数据制备 `map_fb0`：**`map.json map_points=[]`**，保留真实 Rwc/twc/K/D/40张图/轨迹；推入 `mono_maps/map_fb0`；统一地图库显示 `Fallback ORB test (map_points=0)`、`稀疏✓ 稠密—`。
- 点「生成稠密」：
```
ONDEVICE native start … keyframes=40 maxDim=128
ONDEVICE done map=map_fb0 keyframes=40/40 V=25038 T=44591 P=25038 ms=15059 depth_ms=10660 align_ms=820 tsdf_ms=1678 mc_ms=41 files=6
ONDEVICE auto open 3D viewer entry=ondevice_map_fb0
ONDEVICE ui state=SUCCESS … 25038 顶点 / 44591 三角 / 25038 点
```
- 设备 `dense_meta.json`：`map_points_source=fallback_orb_known_pose_triangulation`；`fallback{used:true, points:3046, from_map_json:0, orb_pairs:11, orb_raw_matches:4681}`；`vertices:25038, triangles:44591`。3D 截图见 `docs/v23/preview/01_dense3d_fallback_25038v.png`（设备实拍）。
- logcat 无 FATAL/OOM。同一路径在旧库下就是 `map.json has too few map_points (<3)`。

### 3.2 Host 回归（WSL OpenCV4.10 DNN + features2d/calib3d）
| 数据集 | map_points | 结果 | 输出 | 元数据 |
|---|---:|---|---|---|
| `fallback_orb` | 0 | ok, 40/40帧, 3046 fallback点, 11对, 7.3s@96 | V13,129 / T23,377 | source=fallback_orb_known_pose_triangulation |
| `normal_orb`（原1565点） | 1565 | ok, 40/40帧, 7.1s@96 | V18,341 / T32,486 | source=map.json, fallback used=false |

Host 与设备 V/T 不完全一致（maxDim96 vs128、CPU/ORB数值不同）属预期；设备数字以3.1为准。

### 3.3 未做/未验证（诚实边界）
- **arm64 / Mi8SE 未运行**（仅交叉编译+APK 含新 lib）；**API29 v23 未测**（本轮仅 API35 x86 AVD）；未做真实手机上旧 map 批量重建；PSS 未测。
- fallback 几何精度/ATE 无 GT 验证；只求“解开生成稠密”，不能声称与真实 map_points 精度等同；也不解决相机-IMU标定、实时建图/导航安全。
- 仍需 ≥2 关键帧有图、可用位姿、可匹配到≥3个合格三角点；极端无纹理/全缺失仍会失败（明确报错，不伪造）。

## 4. 交付物

- `视觉仓储_手机采集APK/v23.0.0-dense-fallback/`：
  - `xunjing-v23-arm64-v8a.apk` **162,788,604B** SHA-256 `41130a08cafc559f76fb3c21d2a97c35ccbc3335f53f7b7fa13875163b0ce3fc`
  - `xunjing-v23-x86_64.apk` **197,111,611B** SHA-256 `d4e8e4897c2473c8c8e5205834bbde1377d69778f4884cc004ce421ff07f55ad`
  - `xunjing-v23.0.0-arm64.zip`（arm64 APK + README）、`README_V23_DENSE_FALLBACK.md`、verification、SHA256SUMS、preview
- 证据：`xunjing/android/artifacts/v23.0.0-dense-fallback/`（build logs、device-run、host 输出、native diff、test bundle）。
- 说明：[README_V23_DENSE_FALLBACK.md](<D:/视觉仓储/xunjing/android/README_V23_DENSE_FALLBACK.md>)，[docs/v23](<D:/视觉仓储/docs/v23>)。

**给用户的直接答案：这个报错是稠密对齐要求 map.json 至少3个稀疏点，而你点到的旧/小地图只有0–2个；v23 已取消“无点即拒绝”，改用关键帧 ORB+已知位姿补对齐点，0 个 map_points 的40关键帧地图已在 API35 上真实生成 25,038 顶点 / 44,591 三角的稠密网格。**

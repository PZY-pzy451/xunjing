# dense_ondevice — v5 全自动 on-device 稠密重建库（task-29 / Android v5.0）

> **2026-12-29 v24-B / dense_ondevice 0.3.0-v24**：RGB 顶点色（input_has_chroma 检查）+ 可选 Depth Anything V2 Small static518（文件名识别；失败回退 MiDaS sibling；99MB/78.7s host 40KF，不默认入 APK）+ 多视一致性（coverage<0.50 自动回退）+ bilateral + RANSAC 平面射线吸附 + 连通域浮片裁剪；`--legacy` 完整复现 v23。host 40KF：新路径15.6s V12135/T22290；v23 legacy 13,129/23,377；Isaac RGB20 10.6s V3908/T6066；MV 53%/32%→回退/86%；详见 [README_V24_DENSE.md](README_V24_DENSE.md) 与 docs/v24/dense。Android AVD/真机 v24 未测。

> **2026-12-29 v23.0.0 / dense_ondevice 0.2.0-v23（热修）**：修复 `map.json has too few map_points (<3)`。当有效 `map_points<3`（v20 Stream旧地图/小扫描）时，新增 **ORB 关键帧匹配 + 已知 VO 位姿两射线三角化** fallback 产生对齐点，再走原 MiDaS→RANSAC→TSDF→MC；`map_points>=3` 路径不变。设备元数据 `map_points_source=fallback_orb_known_pose_triangulation`、`map_points_fallback{used,points,from_map_json,orb_pairs,orb_raw_matches}`。API35 实测 0 map_points 的40关键帧地图成功 V25038/T44591/15059ms；host fallback ok V13129/T23377、normal ok V18341/T32486。需重新打包 `libdense_ondevice.so`（已编 x86_64/arm64-v8a 并部署 jniLibs）。详见 `android/README_V23_DENSE_FALLBACK.md` / 报告37。fallback 无 GT 精度验证、非实时/不是标定修复；arm64 实机/API29 v23 未测。

Android 原生 JNI 库 **`libdense_ondevice.so`**：输入 **v4.0 真实关键帧 bundle**（`dense_keyframes.json` + `map.json` + `keyframes/*.jpg`）和 **MiDaS v2.1 small ONNX**，在**一次同步调用**内完成：
**逐帧 MiDaS 深度推理 → 逐帧 RANSAC 对齐到 VO 稀疏点 → 动态 ROI/体素网格 → TSDF 体积融合 → 自写 table-free Marching Cubes → `dense.xmesh` / `dense_mesh.ply` / `dense_points.ply` / `dense_meta.json` / `depth_alignment.json` + JSON 统计**。
纯 C++17 + OpenCV 4.10（core/imgcodecs/imgproc/dnn；**不需要 calib3d/filesystem**），NDK r26.2 已编出 **x86_64 + arm64-v8a**；复用 App 现有 `libopencv_java4.so` + `libc++_shared.so`，不额外捆绑 OpenCV。

> **状态：** 库已落盘并消息 android-build（task-31）；**host 真实 37KF 端到端已实测**；**android-build 已在 API35 / API29 x86_64 AVD 实测跑通本库**（见 §5.1；物理 arm64/MI8SE 未测；cpp-core 未亲自在 Android 运行，Android 数字来自 android-build artifacts）。所有长度是 **VO relative_unit，非米制、无 GT**；mesh 有碎片/孔洞，如实报告。

## 1. 交付物

| 文件 | 说明 |
|---|---|
| `prebuilt/x86_64/libdense_ondevice.so` | **241,808 B**；sha256 `1584097e6c515b9a0e8e7cb641209f039830c3ec61c1fed1f5eed5c736273aa5` |
| `prebuilt/arm64-v8a/libdense_ondevice.so` | **228,504 B**；sha256 `3ced0aa704cae6be52698245bec2ceeeb303a24536b1d7fdc57ac920e52ad290` |
| `android/OnDeviceDense.java` | JNI 签名参考类（`package com.xunjing.slam`）；android-build 已有自己的 `OnDeviceDense` 时以相同 native 声明为准 |
| `src/dense_ondevice.cpp` | 一站式引擎（JSON 解析、radtan 投影、MiDaS DNN、RANSAC、TSDF、MC、XMSH/PLY/meta、host CLI） |
| `src/ondevice_jni.cpp` | JNI 入口（`Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct` / `nativeVersion`） |
| `src/dense_ondevice_core.hpp` / `src/mini_json.hpp` | C++ API 声明 / 只读 JSON parser |
| `CMakeLists.txt` | Android NDK / host CLI CMake（`XUNJING_OPENCV_SDK`、`ANDROID_ABI`） |
| `scripts/build_host.sh`, `scripts/build_ndk.ps1` | 复现 host 编译 / NDK 编译 |
| `scripts/test_host.py` | host 输出解析 + 错误路径 + 重复性：**55/55 PASS**（`build/host_tests.log`） |
| `scripts/render_preview.py` | 仅 host 证据用 4 视角软件渲染（非 GLES） |
| `scripts/make_benchmark.py` | `benchmark.json` + `out*/SHA256SUMS.txt` |
| `out/` | **host 真实 37KF 端到端输出（maxDim=128，推荐）**：26,422 V / 45,503 T / 26,422 pts + preview |
| `out_max160/` | 同输入 maxDim=160 对照：37,596 V / 63,628 T / 37,596 pts + preview |
| `benchmark.json`, `build/*.log` | 实测汇总与原始日志 |

## 2. JNI API（与 android-build 对齐）

```java
package com.xunjing.slam;
public final class OnDeviceDense {
    static { System.loadLibrary("dense_ondevice"); }
    public static native String nativeReconstruct(String modelPath, String datasetDir, String outDir, int maxDim);
    public static native String nativeVersion();
}
```

导出符号（`llvm-readelf --dyn-syms` 已核，`build/ndk_build.log`）：
`Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct(JNIEnv*,jclass,jstring,jstring,jstring,jint)`、`Java_com_xunjing_slam_OnDeviceDense_nativeVersion(JNIEnv*,jclass)`。
**同步阻塞**；请放后台线程。`maxDim<=0` → 默认 **128**（推荐）；支持到 192（内部 clamp 64..192）。`outDir` 不存在会自动创建；重复调用覆盖输出；不同 outDir 可并发（所有状态局部；OpenCV 线程固定 1）。

**返回 JSON 字段**（UTF-8；缺字段容忍）：
`ok, ms, depth_ms, align_ms, tsdf_ms, mc_ms, export_ms, keyframes, used_frames, vertices, triangles, points, output_dir, id, voxel_size_units, truncation_units, grid{nx,ny,nz}, bounds_min, bounds_max, avg_inlier_ratio, median_rel_error, model_path, dataset_dir, depth_model, ondevice, stage, version, error`。
失败：`{"ok":false,"error":"...", "ms":..., "keyframes":..., "used_frames":..., "stage":"error"}`，不抛 Java 异常（JNI 捕获全部 C++ 异常）。

**进度**：`outDir/progress.txt` 每次覆盖：`stage=start` → `stage=depth i=k n=37` → `stage=align i=k n=37` → `stage=tsdf i=k n=37` → `stage=mc` → `stage=export` → `stage=done`；失败写 `stage=error error=...`。

## 3. 输入 datasetDir 与模型

- 直接使用 v4.0 真实 bundle 目录：`android/artifacts/v4.0.0-dense-recon/device-run/mono_maps/map_20261228_115803/`（`dense_keyframes.json` 37 帧、`map.json` 780 map_points、`keyframes/frame_*.jpg` 37 张真实 EuRoC 752×480 灰度图；也可是 android-build 的 staging 副本）。
- `dense_keyframes.json`：`frames[].image_rel`（或 `image`）、`Rwc[9]`、`twc[3]`、`K_row_major[9]`（或 `K` 3×3）、`D`（4 或 5 项：k1,k2,p1,p2[,k3]）、`width`、`height`、`frame`；`map_id`。`map.json`：`map_points[].xyz`（必需，≥3；实测 780）；`trajectory` 不使用（每关键帧自带位姿）。
- 模型：`midas_v21_small.onnx`（`dense_depth/models/`，**66,764,249 B**）**原样使用**，复制到 App `files/models/`；OpenCV 4.10 DNN CPU。预处理：BGR→RGB → `INTER_CUBIC` 256×256 → /255 → ImageNet mean `[0.485,0.456,0.406]` / std `[0.229,0.224,0.225]` → NCHW float32。输出 256×256 raw relative inverse depth → `INTER_LINEAR` 上采样到 752×480 → `z_rel=1/max(disp,1e-3)`（higher=farther，逐帧任意尺度）。
- 相机模型：**保留原始 distorted 像素网格**（不 undistort 图像/深度）；投影用每帧 K,D radtan（`k1,k2,p1,p2,k3`）；ROI 反投影用迭代逆畸变。与 task-26（Python 先去畸变再 pinhole）不同，但都自洽；task-29 结果不是 task-26 资产的复用。
- 内存：逐帧推理后释放 net 输出；深度对齐结果临时写 `outDir/.od_depth_tmp/*.f32`，融合后删除；TSDF 体素数组 128 档 17.3 MB / 160 档 30.5 MB。**host 峰值 RSS 294,892 KB（128，≈288 MiB）/ 305,736 KB（160，≈299 MiB）**，主要含 OpenCV DNN 网络/权重；**Android AVD 成功页 PSS 108,984 kB(API35) / 103,004 kB(API29)**（android-build 实测，与 host RSS 不同指标）；建议 AVD ≥2 GB、停止 SLAM 后运行，优先 `maxDim=128`。可在需要更低内存时用小 `maxDim`（如 96）。

## 4. 输出（outDir）

| 文件 | 说明 |
|---|---|
| `dense.xmesh` | **XMSH v1**（v4 `DenseMapStore` 已支持）：V=26,422，T=45,503；64B header + float32 pos + int8 normals + RGBA8 + uint32 indices；128 档 1,048,120 B；sha256 见 `out/SHA256SUMS.txt` |
| `dense_mesh.ply` | binary LE：`float x y z nx ny nz + uchar r g b`；face `list uchar int`；1,305,308 B（128） |
| `dense_points.ply` | binary LE：`float x y z + uchar r g b`；26,422 点；396,577 B（128） |
| `dense_meta.json` | **v4 `DenseMapStore` 兼容**：顶层 `id`=`ondevice_map_20261228_115803`、`asset_id`、`name`、`vertices`、`triangles`、`points`、`keyframes`、`keyframes_used`、`keyframe_count`、`source`、`method`、`bounds_min`、`bounds_max`、`generated_utc`；另含 `counts`、`xmesh`（offsets）、`grid`、`tsdf_stats`、`manifold`、`timings_ms`、`depth_alignment`、`depth_model`、`colour`、`limitations`、`mesh_file`/`points_file`/`xmesh_file`；`ondevice:true`。android-build 可按需改 `id`（`ondevice_<mapId>`）、`name`、`source` 后注册。 |
| `depth_alignment.json` | 每帧 model/a/b/n_points/n_inliers/inlier_ratio/median/mean error + summary + ROI + depth valid fraction；无 GT |
| `ondevice_result.json` | 与 JNI 返回一致的统计 JSON |
| `progress.txt` | 阶段状态（最终 `stage=done`） |
| `preview/view_0..3.png`, `contact_sheet.png` | **仅 host 证据**（`scripts/render_preview.py` 软件渲染，非 native 引擎输出、非 GLES） |

颜色：EuRoC cam0 灰度 → RGB 三通道相等（R=G=B）；不是照片纹理。单位：VO world relative_unit，**metric=false、gravity_aligned=false**。`V<65535`（26,422 / 37,596）均可按需转 uint16 索引（文件内为 uint32）。

## 5. host 真实 37KF 实测（`benchmark.json` / `build/host_real_*.log`）

输入：v4.0 真实 bundle 37 张关键帧 + 780 map points + MiDaS v2.1 small ONNX；OpenCV 4.10 host，WSL2 2 vCPU，单线程：

| 指标 | maxDim=128（推荐） | maxDim=160 |
|---|---:|---:|
| 关键帧 used/total | 37/37 | 37/37 |
| 顶点 / 三角 / 点 | **26,422 / 45,503 / 26,422** | **37,596 / 63,628 / 37,596** |
| voxel / trunc (VO units) | 0.422885 / 1.691538 | 0.337776 / 1.351103 |
| grid | 127×81×88 | 160×101×110 |
| TSDF observed | 326,174 / 905,256 (36.0%) | 629,020 / 1,777,600 (35.4%) |
| sign-change cells | 22,204 | 31,305 |
| boundary / nonmanifold edges | 6,567 / 30 | 10,376 / 56 |
| total ms | **6,968** | **7,367** |
| depth_ms / align_ms / tsdf_ms / mc_ms / export_ms | 2,847 / 127 / 1,116 / 14 / 145 | 2,818 / 127 / 1,455 / 24 / 181 |
| `/usr/bin/time` elapsed / peak RSS | 7.05 s / 294,892 KB (288.0 MiB) | 7.47 s / 305,736 KB (298.6 MiB) |
| depth valid pixel fraction | 96.07% | 96.07% |
| dense vs sparse | 33.9× points / 58.3× triangles | 48.2× / 81.6× |

说明：`total ms` 还包括图像读取/预处理、ROI 反投影采样、临时深度 I/O、meta/哈希等（≈2.5–2.8 s）；`depth_ms` 只计 DNN forward；各阶段总和 < total 属正常。TSDF/export 受 host 负载影响。**host 数字不是 Android 性能**；AVD 实测由 android-build 记录。

**与 task-26 对比**（[dense_recon/REPORT.md](../dense_recon/REPORT.md)）：task-26 = 57 KF、Python 去畸变+全局 linear 对齐、160 网格 → **42,025 V / 70,735 T / 42,025 pts**，3.0–3.9s，RSS ~107 MiB；task-29 = 37 KF、无去畸变、每帧 linear RANSAC、on-device 路径 → **26,422 V / 45,503 T**（128）或 **37,596 V / 63,628 T**（160），~7s，RSS ~288–299 MiB（含 DNN）。关键帧更少、对齐/ROI 不同导致点数不同；二者都是真实 EuRoC 场景，**不是同一资产**，也未宣称哪个更准（无 GT）。v4.0 host 资产保留不动。

**深度对齐（37 帧）**：37/37 帧 linear RANSAC 成功（scale 回退 0 帧）；mean inlier **48.49%**、median inlier 42.95%；median of median rel err **7.84%**、max 10.46%；a 33.2–9561、b −8.07–18.74 → **跨帧不稳定**（与 task-26 结论一致；a 最小 33 的帧把深度压到近似常数，ROI 被拉大）。无 GT、仅 VO map points + 位姿；如实标注。

### 5.1 Android AVD 实测回填（android-build task-31，x86_64 模拟器；非 cpp-core 实测）

android-build 已把本库放进 `jniLibs` 并在两个 x86_64 AVD 上真实跑通 37KF v4 bundle（同一模型/输入；信号来自 `android/artifacts/v5.0.0-ondevice-dense/`，完整记录见其 `README_V5_ONDEVICE_DENSE.md` / `verification.json`）：

| 项 | API35（Android 15 x86_64 AVD，2048MB） | API29（Android 10 x86_64 AVD，1536MB） |
|---|---:|---:|
| 手动一键 native 总耗时 | **18,697 ms**（depth 14,711 / align 317 / TSDF 1,938 / MC 62 / export 20） | **61,496 ms**（depth 42,483 / align 587 / TSDF 6,695 / MC 31 / export 11） |
| 关键帧 | 37/37 | 37/37 |
| 顶点 / 三角 / 点 | **24,681 / 41,935 / 24,681** | **24,681 / 41,935 / 24,681**（与 API35 **xmesh sha 相同**） |
| voxel / grid | 0.425835 units / 128×81×88 | 同 |
| avg inlier / median rel err | 0.4859 / 0.0825 | 同 |
| dense.xmesh | 972,224 B；sha256 `ef1cd6728c8a44fb2d8695ea69a06a3f2dc696fc10535f3d80215d61d505a872` | 同 sha |
| PSS / viewer | 成功页 PSS 108,984 kB；查看器实体 54.8–56.8 fps、load 113 ms | 成功页 PSS 103,004 kB；查看器 PSS 116,138 kB、12.2–15.6 fps |
| 自动链路 | 保存→自动重建→自动打开 3D：native 18,039 ms（depth 14,359 / align 229 / TSDF 1,759 / MC 63），同 24,681/41,935 | —（进度截图：深度推理 28/37 @38.9 s） |

- **Host 128 档 vs Android**：host 26,422 V / 45,503 T vs Android **24,681 V / 41,935 T**（V −6.59%、T −7.84%）；`dense.xmesh` 也不同（host 1,048,120 B vs Android 972,224 B）。原因：Android OpenCV DNN/CPU 数值与 host OpenCV 4.10 x86_64 存在微小差异 → 逐帧 RANSAC 的 a/b/ROI/体素化随输入数值变化，进而影响 mesh；**Android 结果是本机新生成几何，不是 host 资产，也非内置 DEMO**；API35 与 API29 的 Android 结果彼此 byte-identical（同 xmesh sha）说明 Android 平台内可重复。android-build 已如实写入其 README/verification；**不宣称 host/Android 一致**。
- Android 上 **无 native 报错/OOM/crash**（API35/API29）；cancel/error UI 路径未在 Android 实测（引擎错误路径由 host 55/55 覆盖）。arm64 物理机/MI8SE 未测；仅 x86_64 AVD。首次模型复制 0.98s（API35）/1.7s（API29）。数据/证据由 android-build 产出，汇总也写入 `benchmark.json → android_task31_measured_by_android_build` 与 `build/android_feedback_task31.json`。

**验证（`build/host_tests.log`，55/55 PASS）**：
- `out` / `out_max160` XMSH header、offset、大小、索引范围、bounds 与 positions 一致；PLY header 计数/格式；meta 顶层字段/计数/`ondevice`/id/37 帧；`progress.txt=done`、result/alignment 存在。
- 错误路径：缺模型、缺 dataset 目录、缺关键帧图像、`map_points` 为空、缺 `dense_keyframes.json` → 均返回 `ok=false` + 明确 `error`，退出非 0，不崩；失败时写 `progress.txt stage=error`。
- **重复性**：同配置再跑一次 → `dense.xmesh` / `dense_mesh.ply` / `dense_points.ply` sha256 **完全一致**；计数 26,422/45,503 相同（耗时 8.9s 受 host 负载影响）；`out_repeat/` 为复跑产物（与 `out/` 几何相同）。
- 预览：`out/preview/contact_sheet.png` 4 视角可辨 EuRoC 管道、地面/货架结构，碎片/孔洞明显（如实）。

## 6. NDK 构建（`scripts/build_ndk.ps1`，`build/ndk_build.log`）

- NDK r26.2 (clang 17.0.2)，`--target=x86_64-linux-android29` / `aarch64-linux-android29`；`-std=c++17 -O2 -fPIC -shared -fvisibility=hidden -DXUNJING_ONDEVICE_NO_MAIN -Wl,-soname,libdense_ondevice.so`；include `src` + OpenCV SDK `jni/include`；链接 `-L<sdk>/libs/<abi> -lopencv_java4`。
- **NEEDED**：`libopencv_java4.so`、`libc++_shared.so`、`libm.so`、`libdl.so`、`libc.so`；无其他依赖；App 已带 `libopencv_java4.so`（x86_64/arm64）与 `libc++_shared.so`，**直接复制 `libdense_ondevice.so` 到 `app/src/main/jniLibs/<abi>/`**。也可用 `CMakeLists.txt`（`XUNJING_OPENCV_SDK` + `ANDROID_ABI`）从源码编。
- 导出符号已核（`build/ndk_build.log`）；**arm64-v8a 只做交叉编译+ELF/jni 符号检查，未上物理机运行**；x86_64 已由 android-build 在 API35/API29 AVD 实测跑通（§5.1）。

## 7. 复现

```bash
cd '/mnt/d/视觉仓储/xunjing/slam-research/dense_ondevice'
bash scripts/build_host.sh                                   # → /tmp/dense_ondevice_cli
BUNDLE='/mnt/d/视觉仓储/xunjing/android/artifacts/v4.0.0-dense-recon/device-run/mono_maps/map_20261228_115803'
MODEL='/mnt/d/视觉仓储/xunjing/slam-research/dense_depth/models/midas_v21_small.onnx'
/usr/bin/time -f 'ELAPSED=%e s MAXRSS=%M KB' /tmp/dense_ondevice_cli --model "$MODEL" --dataset "$BUNDLE" --out out --max-dim 128
/usr/bin/time -f 'ELAPSED=%e s MAXRSS=%M KB' /tmp/dense_ondevice_cli --model "$MODEL" --dataset "$BUNDLE" --out out_max160 --max-dim 160
python3 scripts/test_host.py
python3 scripts/render_preview.py out && python3 scripts/render_preview.py out_max160
python3 scripts/make_benchmark.py
# Windows PowerShell:
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_ndk.ps1
```

## 8. 诚实限制

1. **Android**：引擎由 android-build 在 **API35/API29 x86_64 AVD 实测跑通**（§5.1：18.7s / 61.5s；24,681V/41,935T；无 native 错误/OOM/crash），但 **arm64 物理机/MI8SE 未测**，cpp-core 未亲自在设备上运行（Android 数字来自 android-build artifacts）。**host 与 Android 的 mesh 不完全一致**（host 128 → 26,422V/45,503T；Android → 24,681V/41,935T；OpenCV DNN/CPU 数值差异导致）；不要把 host 输出当 on-device 资产。host RSS ~288 MiB 含 DNN；Android 页面 PSS ~104–109 MB（不同指标，不可直接比较）；如遇 OOM 可降 `maxDim=96/128` 或减少关键帧（JNI 用全部 37）。取消/错误 UI 未在 Android 实测。
2. **无 GT/非米制**：VO relative_unit；MiDaS 相对深度 + 稀疏 VO 对齐，逐帧 a,b 跨帧不稳定（33–9561），mesh 有断裂/孔洞/浮片（128 档 boundary 6,567、nonmanifold 30），不是水密/测绘级；不宣称精度。
3. **与 v4 task-26 资产不同**：本库输出是 37KF on-device 路径重新推理/重建，不复用 host task-26 mesh；顶点/三角数不同是预期；未替换内置 DEMO。
4. **颜色**：EuRoC 灰度 → R=G=B；无纹理/UV/材质；未做 Isaac RGB 序列。
5. **性能/内存**：host 6.97–7.47s、~288–299 MiB（含 DNN）；**Android x86_64 AVD：API35 18,697 ms / API29 61,496 ms**（android-build 实测；物理 arm64 未测）；Total 与阶段之和的差为预处理/ROI/temp I/O；export 受 host 负载波动。
6. **其他未做**：动态物体/语义剔除、回环/位姿优化、TSDF 权重自适应、网格去浮片/简化、低内存量化/多分辨率、ARM 真机、Java 端其他格式；`progress.txt` 无精确百分比（按阶段+帧序号轮询）；模型加载失败/缺图/无点等错误已测；取消/强杀/恢复由 android-build 的 Job/生命周期负责。
7. 许可：EuRoC 原研究许可；MiDaS v2.1 small 模型 MIT（task-25）；OpenCV Apache-2.0；本代码内部研究原型（未附独立 LICENSE）。模型/数据未复制进本目录输出（只读使用既有模型；out 仅派生网格）。
8. **外部 GT 对照（task-32，Isaac P0，非 EuRoC）**：同款 MiDaS v2.1 small 在 Isaac GT 上即使 ORACLE per-frame inverse-depth affine 对齐后仍 MAE 0.930 m / AbsRel 0.193 / δ1 0.632，MiDaS+oracle 重建仅 @2cm 7.9%、Chamfer 463.6 mm；而 GT-depth TSDF 为 44,631V/82,277T、GT→mesh 均值 5.19 mm，**in-sample @1cm 92.0% / @2cm 97.8% / @5cm 99.1%**，**held-out @2cm 93.3%**（@5cm 96.4%）。这独立支持“单目 MiDaS 不可做米制稠密重建”的保守结论；详见 [REPORT.md §3.1](REPORT.md) 与 `../dense_eval_isaac/REPORT.md`。该 GT 仅用于离线评测，未进入本库/在线流程，也未改变本任务输出。

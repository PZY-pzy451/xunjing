# v29-C · 3DGSx v1（派生式高斯泼溅）— 构建 / 标准 3DGS PLY 导出 / GLES 查看器 / 入口

**日期**：2026-12-30｜**基线**：v28.0.0/code40｜**用户要求**：“3DGSx 需要搞好”。
**先说清楚**：本仓库此前没有 3DGS 实现；v29 做的是 **3DGSx v1 = 由本机稠密网格/点云派生的高斯泼溅（derived Gaussian splats）**：
- ✅ 可以看（GLES2 point-sprite 高斯泼溅查看器， orbit/pinch/autoRotate/reset/FPS）；
- ✅ 可以导出/转发 **标准 3DGS 字段布局的 PLY**（`gaussians_3dgs.ply`）并保留紧凑 `.gsx` + 元数据；
- ✅ 可追溯来源、数量、公式、限制；
- ❌ **不是训练型 3DGS**：没有多视角照片优化、致密化/剪枝、各向异性协方差、球谐、新视角合成；**没有 PSNR/LPIPS 指标**；PLY **未在 gsplat / SuperSplat 实测导入**；arm64/真机性能未测。派生高斯由稠密几何的现有空洞/噪声/分辨率决定，不补洞。

## 1. 新增/修改文件（写 scopes）

| 文件 | 作用 |
|---|---|
| `xunjing/android/app/src/main/java/com/xunjing/slam/GaussianSplatStore.java` | 路径/输入解析、`SplatSet`、GSX/PLY 常量与转换（f_dc/logit/log）、SHA-256、meta 原子写 |
| `GaussianSplatBuilder.java` | 解析 `dense_mesh.ply`/`dense_points.ply`（binary LE）；面积加权采样；写 `gaussians.gsx`/`gaussians_3dgs.ply`/`gaussians_meta.json`；日志 `GS3D_BUILD` |
| `GaussianGLView.java` | GLES2 `GLSurfaceView` 高斯点精灵查看器（`gl_PointSize` 透视、径向高斯 alpha、加性混合、FPS、orbit/pinch/autoRotate/reset） |
| `Gaussian3DViewActivity.java` | `3DGSx · 高斯泼溅` 全屏页面：后台构建/进度/耗时、查看器、信息行、按钮、折叠说明、导出/转发 |
| `WorldDetailActivity.java`（改） | 主动作行加 `3DGSx`（desc `worlddetail_btn_3dgs`；与 3D 查看 / 语义地图并列；保留原回调） |
| `Dense3DViewActivity.java`（改） | 顶部结果动作行加 `3DGSx`（desc `dense3d_3dgs`；`ondevice_<mapId>` → mapId/worldId 同语义入口逻辑；保留原按钮） |
| `docs/v29/3dgs/**` | 本文档、verification、javac/host/validator 证据、验证脚本、host 测试 harness |

**未改** Core / Semantic / Stream / OnDeviceDenseJob / Manifest / CMake / build.gradle（Manifest `.Gaussian3DViewActivity` 由 lead 加）。类名固定 `com.xunjing.slam.Gaussian3DViewActivity`；extras `EXTRA_MAP_ID="map_id"`、`EXTRA_WORLD_ID="world_id"`；静态 `launch(Context, String mapId, String worldId)`。

## 2. 构建公式（v1，全部启发式）

**输入定位**（`GaussianSplatStore.resolveInputs`）：
- `mapId` 可传 `ondevice_<mapId>` 或 `<mapId>`；`worldId` 缺省 = mapId；两者归一化。
- 稠密目录：`<external-files>/dense_maps/ondevice_<mapId>/`；优先 `dense_mesh.ply`（存在且带三角面）；否则 fallback `dense_points.ply`；都没有 → 页面提示先生成稠密，不崩。
- 输出：`<external-files>/worlds/<worldId>/` 下 `gaussians.gsx`、`gaussians_3dgs.ply`、`gaussians_meta.json`。

**目标数量**：
- mesh：`N = min(80,000, max(30,000, T×2))`，T=三角面数。**AVD map_20261230_042854 29,115 三角 → 58,230 高斯**。
- points fallback：`N = min(80,000, max(30,000, P×2))`。

**mesh → splat（面积加权）**：
1. 每个三角面积 `A_t = 0.5·|(B−A)×(C−A)|`；累计面积 `C_t`；`r=rand()·ΣA` 二分选三角形（均匀面积）。
2. 重心采样：`r1,r2∈[0,1)`；`r1+r2>1` 时反射；`(w0,w1,w2)=(1−r1−r2, r1, r2)`；
   `pos = w0·A + w1·B + w2·C`；`rgb = w0·rgbA + w1·rgbB + w2·rgbC`（存 0..1）；`n = normalize(w0·nA + w1·nB + w2·nC)`；n 为零则用面法线；再零 → (0,0,1)。
3. `scale = clamp(0.4·sqrt(A_t), 0.0008·diag, 0.022·diag)`（`diag` 为源包围盒对角；单尺度各向同性，单 splat 用一个 `scale`）。
4. `opacity = 0.85 + 0.10·rand()`（0.85–0.95）。
5. 旋转四元数：把本地 +Z 对齐法线的最短弧：`(x,y,z,w)=normalize(−ny, nx, 0, 1+nz)`；若 `nz≈−1` 用 `(1,0,0,0)`；GSX 存 `(x,y,z,w)`；**PLY 按标准 3DGS 存 scalar-first `(w,x,y,z)`**。
6. 确定性伪随机（xorshift64；seed 由 mapId/worldId + 常量派生，写入 meta）。

**points fallback**（`dense_points.ply`，无 face）：
- 逐点随机抽 P 次（有重复）；`scale = 0.0022·diag`（常数）；`opacity = 0.82 + 0.08·rand()`；法线=径向（点−质心，归一化）；旋转 identity；`source_geometry="dense_points.ply"`，`sampling.fallback_points=true`。

**输出**（host 实测，见 §5）：
| 输入 | V/T | target/count | PLY 字节 | GSX 字节 | scale min..max / mean |
|---|---|---|---:|---:|---|
| `out_v24_isaac_midas` mesh | 3,908 / 6,066 | 30,000 / 30,000 | 2,040,817 | 1,800,012 | 0.01659..0.07360 / 0.05620 |
| `out_v24_dav2_fallback` mesh | 11,947 / 21,881 | 43,762 / 43,762 | 2,976,633 | 2,625,732 | 0.04580..0.16873 / 0.12408 |
| `out_v24_isaac_midas` points | 3,908 / 0 | 30,000 / 30,000 | 2,040,817 | 1,800,012 | 0.04562（常数） |
（AVD map 29,115 tri 预计 target 58,230；PLY≈3.96MB、GSX≈3.49MB；实际以 lead AVD 结果为准。）

## 3. 文件格式

### 3.1 `gaussians.gsx`（紧凑归档 + 查看器可复用）
```
offset 0   : 4 bytes  ASCII "XGSX"
offset 4   : int32 LE version = 1
offset 8   : int32 LE count = N
offset 12  : N × 15 float32 LE records (60 bytes each):
             x,y,z, nx,ny,nz, r,g,b, opacity, scale, qx,qy,qz,qw
```
- rgb ∈ [0,1]；opacity 0.85–0.95（fallback 0.82–0.90）；scale 为 VO 相对单位（非米制）；quat `(x,y,z,w)` 单位四元数；总大小 `12+60·N`。
- 写入用 `ByteBuffer.order(LITTLE_ENDIAN)`；`gaussians_meta.json.gsx` 记录 bytes/sha256/layout。

### 3.2 `gaussians_3dgs.ply`（标准 3DGS 字段布局，binary_little_endian 1.0）
- 仅 `element vertex N`，**17 个 float 属性，顺序**：
  `x y z nx ny nz f_dc_0 f_dc_1 f_dc_2 opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3`
- 每顶点 **68 bytes**（17×float32 LE）；无 face；无 `f_rest`/SH。
- 约定：`f_dc_c = (rgb_c/255 − 0.5)/0.28209479177387814`；`opacity = logit(p) = ln(p/(1−p))`；`scale_0..2 = ln(scale)`（三轴相同，各向同性派生）；`rot = (rot_0..3) = (w,x,y,z)` 单位四元数（标准 3DGS 的 scalar-first 顺序），把本地 +Z 对齐法线。
- 头部 comments 明示：derived、非训练型、无 PSNR、未在 gsplat/SuperSplat 验证。
- **未在 gsplat / SuperSplat / 其他外部 3DGS 工具实际导入测试**；字段布局按常见 3DGS PLY 约定写（部分工具可能要求 `f_rest` 或不同旋转/激活约定；`f_dc` 仅 sRGB 仿射近似，没有 SH 训练）。
- 导出/转发：页面 `导出/转发 3DGS PLY` 走 `XunjingFileProvider`（authority `com.xunjing.slam.fileprovider`，`external_files` root 覆盖 external-files 下 worlds 路径）→ `ACTION_SEND` chooser（`application/octet-stream`，FLAG_GRANT_READ_URI_PERMISSION + ClipData）；没有分享应用/异常 → 弹窗显示绝对路径与大小、可复制路径。PLY 同时可直接从 `worlds/<worldId>/gaussians_3dgs.ply` 取出。

### 3.3 `gaussians_meta.json`
`schema=xunjing.gaussian_splat.gsx.v1`、`version=1.0`、`app_version`、`created_utc_ms`、`world_id/map_id`、`count/target_count`、`source_geometry` / `source` / `derived_from`（`dense_mesh.ply` / `dense_points.ply`）、`source_file`、`source_vertices/source_triangles/source_points/source_diag`、`method`、**`derived=true, trained=false, not_trained_3dgs=true, no_psnr=true, novel_view_synthesis=false`**、`sampling`（seed/公式/area_weighted/fallback_points/quat）、`scale_stats`、`opacity_stats`、`bounds_min/max`、`center/radius`、`unit`、`gsx`（file/bytes/sha256/layout/...）、`ply`（file/bytes/sha256/fields/f_dc/opacity/scale/rot/f_rest/tests_in/license_note）、`build_ms`、`limits[]`、`not_claimed[]`。

## 4. 查看器 & 页面（`GaussianGLView` / `Gaussian3DViewActivity`）

**渲染**：GLES2 `GL_PointFormat` 点精灵：
- 顶点：`gl_PointSize = clamp(2·focalPx·scale / viewZ, 1, maxPoint)`；`focalPx = (viewportH/2)/tan(fov/2)`；`viewZ = −(row2(view)·pos)`；`maxPoint = min(96, GL_ALIASED_POINT_SIZE_RANGE[1])`（至少16）；默认 fov 48°。
- 片段：`r²=(2·gl_PointCoord−1)²`；`r²>1 discard`；`g=exp(−2.8·r²)`；`a=clamp(opacity·g,0,1)`；`gl_FragColor=vec4(rgb·0.62, a)`；**加性混合 `SRC_ALPHA, ONE`**（顺序无关），暗背景 `#071219`，不做深度写/排序、不做协方差投影（说明里写明是近似）。
- VBO：每 splat 8 floats（`pos3,rgb3,opacity,scale`，32B）；58k→1.86MB；`glDrawArrays(GL_POINTS,0,N)`；`GS3D_GL_INIT`/`GS3D_GL_UPLOAD` 日志；`GS3D_FPS`（每2s，Activity tick）。
- 交互：单指 orbit（`OrbitCamera`）、双指 pinch zoom、双击重置、`自动旋转：开/关`、`重置视角`；页面右上 `GLES x.x FPS`；`autoRotate` 默认开。
- 调参入口（若 AVD 画面过曝/过暗/点太大）：`GaussianGLView.INTENSITY`（默认 0.62）、`SHARP`（2.8）、`maxPoint`（≤96）；无 UI 滑杆。若点精灵上限导致大点截断，可后续改 instanced quads（本轮未做）。

**Activity**：标题 `3DGSx · 高斯泼溅`；打开时先解析输入，无稠密 → 提示 `暂无稠密结果：请先生成稠密…`（禁导出、不崩）；有稠密 → 后台线程构建（进度 `正在构建 3DGSx… 采样/写入…`）→ 写 3 文件 → `gl.setSplats`；每次打开自动重建（确保对应当前稠密）；`重建 3DGSx` 强制再建；`导出/转发 3DGS PLY`；`重置视角`；`自动旋转：开/关`；折叠 `▸ 说明与限制`（展开 210dp 滚动区，含全部诚实边界）。
- 信息行（成功）：`派生式 3DGSx · 58,230 个高斯 · 来源 dense_mesh.ply · 非训练型3DGS / 无PSNR`；下方 `派生式 · … · 目标 … · V/T … · 构建 … ms`；状态行 `就绪 · 构建 N ms · gsx x.xx MB · PLY x.xx MB · 单指旋转 / 双指缩放 / 双击重置`。
- 精确按钮文案 / desc：`重建 3DGSx` (`gs3d_rebuild`)、`导出/转发 3DGS PLY` (`gs3d_export_ply`)、`重置视角` (`gs3d_reset_view`)、`自动旋转：开/关` (`gs3d_auto_rotate`)、`▸ 说明与限制` (`gs3d_help_toggle`)、`‹ 返回` (`gs3d_back`)；信息 desc `gs3d_info`、状态 desc `gs3d_state`。
- 入口：
  - **WorldDetail** 主动作行：`3D 查看` (`worlddetail_btn_3d`) / `语义地图` (`worlddetail_btn_semantic`) / **`3DGSx` (`worlddetail_btn_3dgs`)**；无稠密层→toast `暂无稠密可建 3DGSx；请先「生成稠密」`；mapId 优先取 dense 层的 `ondevice_<mapId>` 归一化，worldId=worldId。
  - **Dense3DViewActivity** 顶部动作行：`查看地图结果` / `语义地图` / **`3DGSx` (`dense3d_3dgs`)**；仅 `onDevice` entry 可关联（`ondevice_<mapId>` → mapId/worldId 同语义；非 ondevice → toast `仅本机重建的 3D 结果可关联到 3DGSx 入口`）。
  - 直启：`Gaussian3DViewActivity.launch(ctx, mapId, worldId)` 或 `am start -n com.xunjing.slam/.Gaussian3DViewActivity --es map_id map_... --es world_id map_...`（需 Manifest 已加）。
- 日志：`GS3D_BUILD start/geometry/target?/sampled/done/fail`、`GS3D_VIEW open/rebuild/no_dense`、`GS3D_GL_INIT/UPLOAD/ERROR`、`GS3D_FPS`、`GS3D_EXPORT`；AppLog 事件 `GS3D ...`。**页面构建日志 tag 是 `GS3D_BUILD`（GaussianSplatBuilder）/`GS3D_VIEW`（Activity）**；`GS3D_BUILD done` 含 count/source/gsx/ply/meta bytes/ms。

## 5. 已做验证（静态/主机级；AVD 待 lead 实测）

- **javac**（JDK21，`--release` 模拟 `-source 8 -target 8`，android-35 + R.jar + release classes），6 个文件（4 新 + 2 改）**EXIT 0**，仅既有 deprecation note：`javac_check.log`。
- **主机级采样/格式验证**（`host_test/HostGs3dTest.java`，反射调用真实 `GaussianSplatBuilder` 的 `parsePly/sampleMesh/samplePoints/writePly/writeGsx`，用仓库真实 dense 样例）：
  - `out_v24_isaac_midas/dense_mesh.ply` V3,908 T6,066 → 30,000 splats；PLY 2,040,817B；GSX 1,800,012B；scale 0.01659..0.07360。
  - `out_v24_dav2_fallback/dense_mesh.ply` V11,947 T21,881 → 43,762 splats；PLY 2,976,633B；GSX 2,625,732B；scale 0.04580..0.16873。
  - `out_v24_isaac_midas/dense_points.ply` fallback → 30,000 splats；scale 常数 0.04562；source dense_points。
  - 说明：host 用反射，仅覆盖解析/采样/二进制写；`buildMeta`/Android UI/GL 未在 host 跑（AVD 测）。
- **独立 validator**（`tools/validate_3dgs_outputs.py`）：校验 GSX header/length/record、PLY header/17 属性/68B body、有限值、PLY↔GSX 字段互推一致（f_dc、logit、log scale、rot wxyz↔xyzw、pos/normal/quat 单位）、scale/opacity 范围、meta 诚实标志与 target 公式。
  - 三组 host 输出结果 **PASS**：`validate_mesh_30k.log`、`validate_mesh_large.log`、`validate_points_fallback.log`；最大互推误差 ≈1.2e−7（f_dc/logit/logscale/rot），quat |q|−1≈1.9e−7；见日志。
- **AVD 实测：待 lead 构建安装后补**。预期：map_20261230_042854（16,980 点 / 29,115 三角，`dense_mesh.ply`）→ `count=58,230`、gsx≈3,493,812B、PLY≈3,959,640B（+header）、meta 含 `not_trained_3dgs=true/no_psnr=true`；页面截图、`GS3D_FPS`、`GS3D_GL_INIT`（maxPoint/range）、无 FATAL/OOM/GL error；`validate_3dgs_outputs.py` 对 pull 的 `worlds/map_20261230_042854` 运行 PASS。
- **未测**：AVD 渲染画面/FPS（待 lead）；arm64/真机；外部 gsplat/SuperSplat 导入；真实新视角质量/PSNR（无训练，不适用）；多设备 GL 点大小上限；长时间/大场景内存（58k splats VBO 1.86MB+JS 数组约 3.5MB+PLY/GSX buffer 合计 ~11MB，AVD 预期可承受，待测）；`buildMeta` 真机 JSON 写入（AVD 待测）。

## 6. AVD 验收步骤（lead）
1. lead 在 Manifest 加 `.Gaussian3DViewActivity`（`exported=false`；可 `screenOrientation="portrait"`），构建 v29 x86 bench 并安装；授权/清旧版本不必；用已有 `map_20261230_042854`（例：Core→地图结果→该地图→WorldDetail，或 Dense3DView 打开它的 ondevice entry）。
2. 入口：WorldDetail → 点 `3DGSx`（desc `worlddetail_btn_3dgs`）或 Dense3D → 点 `3DGSx`（`dense3d_3dgs`）。页面标题 `3DGSx · 高斯泼溅`；等待 `stateText` 从 `正在构建…` → `就绪 · 构建 N ms · gsx … MB · PLY … MB`。
3. logcat：`adb logcat -d -s GaussianSplatBuilder Gaussian3DView GaussianGL`（或 tag 过滤 `GS3D`）；期望：
   - `GS3D_BUILD start map=map_20261230_042854 world=map_20261230_042854 … mesh=true`
   - `GS3D_BUILD geometry … V=16980 T=29115 normals=true colors=true fallback=false`
   - `GS3D_BUILD sampled … count=58230 source=dense_mesh.ply target=58230`
   - `GS3D_BUILD done … count=58230 source=dense_mesh.ply gsx=3493812B ply=3959640B … ms=…`
   - `GS3D_GL_INIT point sprites; maxPoint=… range=…`、`GS3D_GL_UPLOAD count=58230 vbo_bytes=1863360`
   - 周期性 `GS3D_FPS fps=… count=58230 glBytes=…`（autoRotate 默认开，FPS 每次 800ms 窗口；截图/记录 FPS 范围；注意 AVD 软件 GL 的 FPS 不代表手机）。
   - `GS3D_VIEW open map=… world=…`、`GS3D_BUILD ui done…`。
4. 拉文件（AVD app external files）：
   `adb exec-out run-as com.xunjing.slam cat files/../...`? 实际路径：`/sdcard/Android/data/com.xunjing.slam/files/worlds/map_20261230_042854/{gaussians.gsx,gaussians_3dgs.ply,gaussians_meta.json}`（bench debug 可 `adb pull`；release `run-as` 若 debuggable=false 可先 `adb shell run-as` 不可用；AVD bench 通常 debuggable；或页面 `导出/转发` 导出 PLY）。`adb pull` 后用 `python docs/v29/3dgs/tools/validate_3dgs_outputs.py <dir>`；或直接 `adb exec-out cat`。注意 root/权限。
5. 截图：`Gaussian3DViewActivity`（build 后 & 自动旋转一帧）、折叠说明展开；检查画面不是全黑/全白/溢出（INTENSITY 0.62 可调）；`点云数量` 显示 58,230；`重置视角`/`自动旋转`/`导出`（chooser 打开；无 chooser 时弹路径）。
6. 点 `导出/转发 3DGS PLY`：看到系统 chooser（AVD 有 Files/Drive?），无则弹路径+复制；`GS3D_EXPORT share ply=… bytes=3959640`。
7. 回归：Dense3D 原 实体/点云/线框/语义/查看地图结果；WorldDetail 原 3D/语义/重置/生成稠密；无崩溃/OOM/FATAL。

## 7. 诚实边界（必须写入交付/回复）
- **派生式 ≠ 训练型 3DGS**：没有相机位姿+照片联合优化、densification/pruning、各向异性、SH、不透明/尺度学习；没有新视角合成/PSNR/LPIPS；单尺度/法线/opacity 启发式。
- **PLY 未外部工具实测**：字段按常见 3DGS 约定（rot scalar-first w,x,y,z、opacity logit、scale log、f_dc），但 gsplat/SuperSplat/其他工具兼容性未验证；无 `f_rest`。
- **查看器近似**：point sprites + 径向高斯 alpha + 加性混合；无深度排序/各向异性投影；不是 gsplat 渲染质量；点大小/亮度是经验参数；AVD FPS 不代表手机。
- **输入限制传递**：稠密 mesh 空洞/噪声/分辨率、MiDaS/TSDF 问题原样进入 3DGSx，不补洞；VO 相对单位非米制；不用于测绘/导航/安全。
- **未测**：AVD 画面/FPS/构建（lead 待测）、arm64/MI8SE、API29、内存峰值、用户真实封闭房间、外部 3DGS 工具导入、任何 PSNR/质量指标。
- **许可/来源**：派生自用户本机 dense 输出（上游 MiDaS 等既有许可/数据）；无训练权重；PLY 注释与 meta 标注 derived；研究/演示用途。

## 8. 证据文件
`docs/v29/3dgs/{README.md,verification.json,javac_check.log,host_test_log.txt,host_test/HostGs3dTest.java,tools/validate_3dgs_outputs.py,host_test/validate_*.log}`；构建/AVD 证据由 lead 放 `build-logs/v29/` 与报告。

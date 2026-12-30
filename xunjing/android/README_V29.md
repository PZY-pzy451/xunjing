# v29.0.0 / code41 — 真机反馈：高分辨率 / 关键帧 150 / 稠密 160 + 72帧子采样 / 3DGSx / 卧室语义先验

**日期**：2026-12-30｜**基线**：v28.0.0/code40（`d3bab0b`）
**真机反馈**：**GPU 正常**（用户实测确认，赞）；**关键帧数量太少**；**分辨率太低**；**稠密点云不完整**；**3DGSx 需要搞好**；家居场景**注意卧室**（卧室物品较多）。

**本轮交付**：①live 相机默认 **高分辨率**（请求 1280×960；实测 AVD 选到 **1024×768**，因该虚拟相机无 1280×960/960×720；1280×720 非4:3不用）；预览自动降采样保持 ~14fps；②live 关键帧上限 **72→150**、更密策略（首帧立即、0.10s/强制0.35s、每 tracked 帧）、状态 `关键帧 K/150`；③稠密默认 TSDF **128→160**（可 128/160/192），>72 关键帧时稠密**均匀子采样≤72**（原图/语义/3DGS 仍用全部 KF）；④**3DGSx v1**：由稠密网格派生高斯泼溅、GLES 查看器（AVD **58,230–73,750 splats @60fps**）、`gaussians.gsx` + **标准字段 3DGS PLY** 导出（格式校验 PASS）；⑤语义**卧室场景先验**（默认）：卧室17类/抑制7类、床阈值0.20/椅0.25、图例卧室优先、可切“全部家居”；AVD EuRoC home24 仍 0 假对象（检测0）。**真机 GPU 已由用户确认；高分辨率 live KF 数量/覆盖、真实卧室语义、训练型3DGS 仍未验证——详见边界。**

## 1. 交付

| 产物 | 字节 | SHA-256 |
|---|---:|---|
| `xunjing-v29-arm64-v8a.apk`（仅 arm64-v8a；**未真机运行**） | 222,581,736 | `2d645427dce0ce0be0ca8f65de962307b67e4fc5c4c55692754707a412027894` |
| `xunjing-v29-bench-x86_64.apk`（API35 AVD 实测） | 259,739,169 | `a10a6ee6c0efe2274c9bc9b0700a6f7e77549cd7ee48245ce08d17d68a7e371d` |
| `xunjing-v29.0.0-arm64.zip` | 见 `SHA256SUMS.txt` | 见 `SHA256SUMS.txt` |

版本 29.0.0/code41；dev-signed；APK 与 v28 基本同大小（+~49KB x86 / +49KB arm64；无新 native 库，ORT 保持）。设计：`docs/012-v29-highres-kf-3dgs-bedroom.md`；agent 文档 `docs/v29/{stream,semantic,3dgs}`；证据 `build-logs/v29/device-run/`。

## 2. GPU（用户确认正常）
- v29 未改 GPU 路径；保留 Core 首屏 `CPU / GPU（NNAPI）/ ORT CPU` + 语义页 chips + 自动回退 + actual 记录。
- **用户反馈真机 GPU 正常**——记录为用户确认；本仓库 AVD 上 NNAPI 曾更慢（v27 证据），所以别再拿 AVD 否定手机 GPU；`actual=nnapi` 仍不是“全程GPU”证明，真机以实际速度为准。

## 3. 高分辨率 + 更多关键帧 + 稠密增强

### 3.1 高分辨率 live 采集
- pref `xunjing_v29/capture_hi_res` 默认 **ON**；Stream 高级选项开关 `高分辨率采集（1280×960，推荐）：已开启/已关闭`。
- Camera2 选择：请求 1280×960 → 960×720 → **任何更大 4:3 ≤1280×960（取最大）** → 640×480 fallback；AVD 支持列表 `160x120,320x240,640x480,1280x720,1856x1392,176x144,1024x768` → **chosen=1024x768**（v29.1 修复：首版把 640×480 放进优先列表导致只选 640，已改）。
- 日志：`LIVE_RES chosen=1024x768 requested=1280x960 hi_res=1 supported=...`；真机预期 1280×960（若相机支持），否则 1024×768 / 640×480；**请真机看这行反馈**。
- 预览 pump 降采样：1024×768→step2 `sample=512x384 display=384x512`；AVD **14.4fps**（previous 15 target）；`PREVIEW_PUMP ... source=1024x768 step=2`。640×480 路径不变；1280×960→step2→640×480→显示480×640。
- 回放固定 752×480（`capture=752x480 hiRes=0`），不变。
- 高分辨率 → keyframe JPEG 质量 86→90（live 灰度/I420 两条），`DenseKeyframeCapture` 保留原尺寸；真实手机可提高稠密/3DGS 细节；**代价**：KLT/PnP/IO/稠密更慢更耗内存；AVD 虚拟相机 tracked=0，高分辨率下真实跟踪帧率/稳定性未测。
- **注意**：EuRoC 回放是灰度 752×480；live 才是彩色高分辨率。

### 3.2 live 关键帧 150
- `LIVE_KF_MAX=150`（replay 仍 38/40）；`kf_policy=live_adaptive_v29`。
- live：首帧 tracked 立即；`tracked-lastKfTracked>=1 && (time-lastKfTime>=0.10 || frames%stride==0)`；`time-lastKfTime>=0.35 && tracked>lastKfTracked` **强制**；cap<150；仅 tracked+poseValid；状态行 `关键帧 K/150`；到上限 `KF_LIMIT live kfLimit=150`。
- `DenseKeyframeCapture.MAX_PENDING 6→10`；JPEG live 90。
- **AVD 限制**：虚拟相机 toy 场景 `tracked=0, kfReq=0` → **150 KF/更密策略在 AVD 未触发**；仅静态+逻辑；**真机请报 `关键帧 K/150`、`STREAM STOP ... kfReq=... tracked=...`**。若真机仍太少：可能跟踪 LOST 多（可关/开弱纹理、慢转、开灯、让纹理入镜）；**无 IMU-only 关键帧 fallback**。
- replay 回归：`kfReq=38 kfLimit=40 flags=19 previewPump=0 capture=752x480`；`ONLINE_LOOP loops=4` 仍应用。

### 3.3 稠密 TSDF 160 + 72 帧子采样
- `OnDeviceDenseJob` maxDim 默认 **160**；pref `xunjing_v29/dense_maxdim` ∈ {128,160,192}；Stream 高级选项 `稠密 TSDF 分辨率（128/160/192，默认160）：160` 点击循环；Core 顶部 GPU 卡不动；`DenseMapActivity` 显示当前值；`ONDEVICE start ... maxDim=160`、meta `tsdf_max_dim=160`。
- **>72 关键帧时稠密子采样**：dense staging 均匀选 72（含首尾），只拷 72 张图、写过滤副本；**原 map 不动**（语义/3DGS 仍用全部 150）；日志 `DENSE_INPUT_FRAMES requested=150 used=72 source=72_subsample maxFrames=72`；meta `dense_input_frames_requested/used/source`；≤72 全用 `all_input`。
- **AVD 实测（38KF replay，ORT CPU）**：`ONDEVICE start maxDim=160` → `DENSE_INPUT_FRAMES requested=38 used=38 source=all_input`；`V=21,468 T=36,875`（v28 maxDim128 同输入：V=16,894/T=29,558；**+27% 顶点 / +25% 三角**）；`total=18,235ms`（depth 3,593、tsdf 8,208、mc 37）——同 38KF 下比 maxDim128 的 19,811ms 略快（方差；TSDF 体素 1.95×，理论上更重；AVD 实测未变慢）；`dense_meta` 记录 160/38/38/all_input/ort_cpu。
- **未在 AVD 触发 >72 子采样**（live tracked=0 无法产 150KF；未造合成 map）；逻辑由 agent host 模拟 38→38、72→72、73→72、100→72、150→72、200→72 通过；真机超过 72 时请看 `DENSE_INPUT_FRAMES ... source=72_subsample` 与 `OnDeviceDenseActivity` 文案。
- 代价/边界：160（甚至192）更耗 TSDF 内存/CPU；150 高分辨率 JPEG 占存储；72 帧抽样可能损失覆盖（如果 150 帧中许多冗余/模糊，均匀抽样可接受；如果运动快，可能丢细节）；**稠密不完整还受 MiDaS 域/天花板弱纹理/TSDF截断/VO尺度影响，不保证完整/封闭**。

## 4. 3DGSx v1（派生式高斯泼溅；**不是训练型 3DGS**）

**做了什么**
- 仓库此前无 3DGS；本轮新增 `GaussianSplatStore/Builder/GLView/3DGSx Activity`。
- 从稠密 **dense_mesh.ply**（优先；法线+RGB+face）或 dense_points.ply 面积加权采样三角面 → **派生高斯**：位置/RGB barycentric、法线、`scale=clamp(0.4*sqrt(triArea), 0.0008*diag, 0.022*diag)`、opacity 0.85–0.95、四元数 z→法线。
- 输出到 `worlds/<worldId>/`：
  - `gaussians.gsx`：`XGSX` + ver + count + 15 float/条（xyz,nx,ny,nz,r,g,b,opacity,scale,qx,qy,qz,qw）60B/条；
  - **`gaussians_3dgs.ply`**：binary LE 17 floats：`x,y,z,nx,ny,nz,f_dc_0..2,opacity(logit),scale_0..2(log),rot_0..3(w,x,y,z)`；标准字段布局；已写派生/非训练/外部未测注释；
  - `gaussians_meta.json`：count/source/scale stats/`not_trained_3dgs=true,no_psnr=true,novel_view_synthesis=false`/limits/not_claimed。
- 查看器 `GaussianGLView`：GLES2 point sprites、径向高斯 alpha、加性混合、orbit/pinch/双击重置/auto rotate/FPS；`Gaussian3DViewActivity`：构建进度、统计、重建、导出/转发 PLY（FileProvider 分享/路径弹窗）、重置、自动旋转、折叠说明与限制。
- 入口：**WorldDetail 主动作 `3DGSx`**（与 3D 查看/语义并列）；**Dense3D 页 `3DGSx`**；标题 `3DGSx · 高斯泼溅`；信息行 `派生式 3DGSx · N 个高斯 · 来源 dense_mesh.ply · 非训练型3DGS / 无PSNR`。
- **AVD 实测**：
  - map_20261230_042854（29,115 tri）→ **58,230 splats**；构建 282ms；gsx 3,493,812B；PLY 3,960,457B；WebGL→GLES **60fps**；
  - map_20261230_105021（v29 dense160：36,875 tri）→ **73,750 splats**；构建 260ms；gsx 4,425,012B；PLY 5,015,817B；**59.3–60.1fps**；VBO 2,360,000B；无 OOM/FATAL；
  - `validate_3dgs_outputs.py` 对 73,750 输出 **PASS**：GSX/PLY header/count/长度/17属性/有限值/PLY↔GSX互推（f_dc/logit/logscale/quat）最大误差 ~1.2e-7；opacity p0.85–0.95；scale 0.0648–0.1474；PLY header 24 行（见 evidence）；
  - 截图 `12-3dgs-dense160-view.png`：AVD 回放原图是**灰度**，所以泼溅白灰；真机 live RGB 关键帧会给彩色（未真机验证）。已把 additive intensity 0.62→**0.30**（首版 58k 重叠全白），保留细节。
- **必须诚实**：
  1. **这是派生式高斯泼溅层，不是训练型 3DGS**：没有可微 rasterizer/photometric 训练、没有 SH 高阶、没有 densify/prune、没有新视角合成/PSNR；单尺度、opacity/法线为启发式；点精灵近似（无各向异性协方差/深度排序）。
  2. `gaussians_3dgs.ply` 是**按常见 3DGS 字段布局导出**，**未在 gsplat / SuperSplat / nerfstudio 实测导入**；仅供外部工具尝试；验证仅格式/互推。
  3. AVD 只测了 WorldDetail→3DGSx 入口（Dense3D→3DGSx 代码已加未点测）；导出/转发 chooser 未在 AVD 实测（PLY 文件已从 device pull 校验）。
  4. 稠密空洞/低分辨率/噪声会原样传给 3DGSx；不是“完整地图”的万能药。
  5. “3DGSx 需要搞好”若指**真正训练型 3DGS**，本轮尚未达到；v1 已把**可看/可导出/可测量**的派生 splat 层打通，下一步需要训练管线（GPU 训练或接入 gsplat）、多视角 RGB 关键帧、相机位姿/曝光/掩码与评测；需单独立项/算力。**请告知是否接受先把派生 3DGSx 作为可视化/导出层，还是必须做训练型。**

## 5. 卧室语义先验（home24）

- 语义页新增 `场景（仅家居模型）`：**`卧室（推荐）`**（默认）/ `全部家居`；pref `xunjing_v29/semantic_scene`；warehouse7 不套（隐藏场景块）。
- 卧室 **允许 17 类**：bed(3)、chair(0)、book(17)、laptop(7)、tv(6)、cell phone(11)、remote(9)、keyboard(10)、mouse(8)、potted plant(2)、clock(18)、vase(19)、teddy bear(20)、bottle(21)、cup(22)、bowl(23)、dining table(4 近似书桌)。
- **抑制 7 类**：couch(1)、toilet(5)、microwave(12)、oven(13)、toaster(14)、sink(15)、refrigerator(16)；卧室模式下这些 seg 像素不投票 → unknown `suppressed_by_scene`。
- per-class 门控：**bed ≥0.20 / 外扩8%**、**chair ≥0.25 / 6%**、其余允许类 ≥0.30 / 4px+4%；仍要求同帧同类 YOLO 检测+框内；`all` 模式恢复原 0.30/4px+4%。
- 对象/图例：bed→chair→其余按点数；图例按卧室优先（`classes_display`/`class_order`；底层 `classes` 保 id 序以不破坏着色/点选）；抑制类隐藏；阈值 minVotes3/minConf.40/minShare.60/minObj60/meanSupport2 保持。
- 记录 `scene_mode`、`bedroom_prior{allowed,suppressed,thresholds,missing_from_home24,recognizable_only,note}`、`detection_gate` 按类阈值/抑制统计、`unknown_reasons.suppressed_by_scene`、`SEMANTIC_SCENE` 日志、技术详情/说明；旧结果 fallback 安全。
- **AVD 实测（map_20261230_042854，home24，ORT CPU）**：
  - 卧室：**0 对象 / known 0 / unknown 16,980**，7.02s；`SEMANTIC_SCENE applied=true allowed=17 suppressed=7 suppressed_detections=0 suppressed_votes=953 gate_bed=0.20/8% gate_chair=0.25/6%`；`detections=0/38`，`pixels_rejected=300,084`，`unknown_rejected_by_detection=15,309`，`suppressed_by_scene=953`，`suppressed_pixels_2d=4,687`，`det_ms=3,692.9`；metadata `bedroom_prior.applied=true, allowed17, suppressed7`。
  - 全部家居：**0 对象**，7.28s；`applied=false allowed=24 suppressed=0`；`pixels_rejected=301,699`，`suppressed=0`；metadata 确认切换生效。
  - EuRoC 中 YOLO 0 命中 → 门控拒全部；卧室先验额外抑制 953 张票（旧 seg 的 oven 等）；**真实卧室召回/精度未测**。
- **必须诚实（已写进 UI）**：home24 只有 COCO 24 类，**没有 wardrobe(衣柜)、nightstand(床头柜)、lamp(台灯)、pillow(枕头)、blanket(被子)、curtain(窗帘)、mirror(镜子)；书桌无专类（dining table 近似）**；卧室能识别的主要是床、椅子、书、笔记本、电视、盆栽、时钟、花瓶、泰迪熊、瓶/杯/碗、手机、遥控、键鼠、桌；**YOLO 没检出→不标；小/遮挡/低分可能漏**；床阈值降低可能增加床误检；抑制类若卧室里确有（小冰箱/微波炉）会被强制不标，可切“全部家居”。
- 如果真机卧室仍 0 对象/漏床：把 `SEMANTIC_SCENE`+`SEMANTIC_GATE` 日志发我（看 detections 与 scores），我们可再降床阈值或加检测主导对象；**衣柜/床头柜/台灯/枕头/被子/窗帘**需要新模型/新类别（不是阈值能解决），是下一步大项。

## 6. 未测/风险汇总
1. **真机**：v29 arm64 未运行；高分辨率 live 帧率/KLT/内存、150 KF 实际数量/覆盖/天花板、>72 子采样、真实卧室语义、3DGSx 真机 FPS/颜色均未测；GPU 用户已确认正常（用户证据）。
2. **3DGSx v1 不是训练型 3DGS**；无 PSNR；PLY 外部导入未测；点精灵/加性非真实高斯光栅化；AVD 灰度回放显示为白灰；Dense3D 入口/导出分享未点测。
3. 高分辨率（1024×768 AVD，真机 1280×960 待确认）+ 150KF + TSDF160 可能更慢/更耗内存；AVD 2GB 实测 38KF/160 通过（18.2s），150KF 未测；如 OOM 可降 TSDF 128/关闭高分辨率。
4. 卧室先验仅 home24；warehouse7 在 v29 **未重跑**；真实卧室评测空缺；24 类不含衣柜/台灯/床头柜/枕头/被子/窗帘/镜子/书桌专类。
5. 回退分支（NNAPI/ORT、检测失败）未在 AVD 触发；DA ORT 未测；旧边界（3D 语义无GT、回环非实时引擎内、ikd 非完整规划、tbc 非米制、warehouse7 合成域）仍在。

## 7. 真机建议测试（最想看你的反馈）
1. **Stream 实时采集**：高级选项应看到 `高分辨率采集（1280×960，推荐）：已开启`、`弱纹理增强…已开启`、`稠密 TSDF 分辨率…160`；开扫后看状态 `关键帧 K/150`；日志 `LIVE_RES chosen=...`、`LIVE_FLAGS ... capture=... hiRes=1`、`STREAM STOP ... kfReq=... tracked=...`。**告诉我 LIVE_RES 实际选中尺寸 & 采集多少 KF/多少 tracked**。
2. 保存→自动稠密：看 `DENSE_INPUT_FRAMES requested=... used=... source=...`、`ONDEVICE done ... maxDim=160 V= T= ms= keyframes=used/requested`；开 3DGSx 看 N splats/FPS/颜色（真机应彩色）。
3. 语义卧室：语义页选 `卧室（推荐）` + ORT CPU/GPU；同一张图；看对象/床/椅/书；技术详情 `scene/prior/allowed/suppressed`；若 0 对象/漏检发 `SEMANTIC_SCENE`/`SEMANTIC_GATE`。
4. 3DGSx 导出 PLY 可用外部工具打开吗？（未测）把结果反馈，决定下一步是否投入**真正训练型 3DGS**。

## 8. 证据
`build-logs/v29/device-run/`：
- `01-core-v29.png`、`02-worlddetail-3dgs-v29.png`、`03-3dgs-view.png`、`12-3dgs-dense160-view.png`、`12-3dgs-dense160-logcat.txt`、`03-3dgs-logcat.txt`；
- `04-semantic-bedroom-open.png`、`05-semantic-bedroom-result.png`、`05-semantic-bedroom-logcat.txt`、`semantic_map_042854_bedroom.json`、`06-semantic-allhome-result.png`、`06-semantic-allhome-logcat.txt`、`semantic_map_042854_all.json`；
- `07-stream-advanced-v29.png`、`08-live-hires-v29.png`（640 fallback旧）、`11-live-hires-1024x768-v29.png`、`11-live-hires-1024-logcat.txt`、`08-live-hires-logcat.txt`；
- `09-replay-done-v29.png`、`09-replay-dense-logcat.txt`、`10-replay-dense-result.png`、`dense_meta_map_20261230_105021_v29.json`；
- `map_20261230_105021_gaussians.gsx`/`_gaussians_3dgs.ply`/`_gaussians_meta.json`、`gs3d_105021/`（validator PASS 输入）、`dense_mesh_054707.ply`。
- `docs/v29/{stream,semantic,3dgs}`（agent 文档+验证）、`docs/012-v29-highres-kf-3dgs-bedroom.md`。

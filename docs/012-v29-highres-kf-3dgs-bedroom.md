# 012 — v29：高分辨率/更多关键帧/稠密增强 + 3DGSx + 卧室语义先验

日期：2026-12-30｜基线：v28.0.0/code40（`d3bab0b`）｜目标：v29.0.0/code41
用户反馈（真机）：**GPU 正常**；**关键帧数量太少**；**分辨率太低**；**稠密点云不完整**；**3DGSx 需要搞好**；家居场景**注意卧室**（卧室物品较多）。

## 1. 关键帧 / 分辨率 / 稠密（A）
- **live 高分辨率相机**：pref `xunjing_v29/capture_hi_res` 默认 ON；Camera2 选 4:3 YUV_420_888 最高 ≤1280×960（1280×960→960×720→640×480 fallback；实际支持集由 Camera2 决定，日志 `LIVE_RES chosen= requested= supported=`）；OFF 回 640×480；回放固定 752×480。Stream 高级选项开关 `高分辨率采集（1280×960，推荐）：已开启/已关闭`。
- **预览 pump 适配**：高分辨率源按步长降采样至显示宽≤640 再转 ARGB（避免 1280×960@15fps UI 过载）；旋转/方向保持；640 路径不变；仍 ~15fps 目标、独立于 SLAM。
- **更多 live 关键帧**：`LIVE_KF_MAX 72→150`；策略：首帧 tracked 立即采；`tracked-lastKfTracked>=1 && (time-lastKfTime>=0.10 || frames%stride==0)`；`time-lastKfTime>=0.35 && tracked>lastKfTracked` 强制；cap<150；仅 tracked+poseValid；状态 `关键帧 K/150`；replay 仍 38/40、flags19；`DenseKeyframeCapture.MAX_PENDING 6→10`；live JPEG 86→90。
- **稠密增强**：`OnDeviceDenseJob` maxDim 128→**160 默认**；pref `xunjing_v29/dense_maxdim` ∈ {128,160,192}（clamp 64..192）；日志/meta 记 maxDim；**稠密关键帧子采样 ≤72**：dense_keyframes >72 时均匀取 72（含首尾）构建 dataset，原 map 不动（语义/3DGS 仍可用全部 150）；meta `dense_input_frames_requested/used/source=72_subsample`；≤72 全用。
- **为什么**：旧 live 640×480 + 每 6 帧/漏 tracked 就漏采 + 72 上限 → KFs 少、TSDF 网格空；高清 + 更密 KF + 160 体素 + 72 帧稠密输入提升覆盖/细节；**代价**：CPU/内存/耗时显著增加（高分辨率特征更多、TSDF 1.95× 体素、KF IO 增大）；3DGS 用全部 KF；**不保证封顶/无空洞**；无 IMU-only fallback；真实闭室仍需真机验证。
- **AVD 验证**：AVD 虚拟相机可能无 4:3 高分辨率→fallback 日志；live tracked=0→KF 自适应仍无法触发（需真机）；replay 回归 38KF/40；稠密 maxDim160 用 38KF 实测（V/T/时间）；>72 子采样由代码/host 或构造数据验证。

## 2. 3DGSx（C）— 派生式高斯泼溅 v1（诚实边界）
- 仓库此前无 3DGS 实现；本轮做 **3DGSx v1**：不是训练型 3DGS（无 photometric 训练/可微 rasterizer），而是**由稠密网格（优先）/点云 + RGB + 法线派生高斯泼溅**：
  - 面积加权采样三角面（目标 min(80k,max(30k,tris×2))）；每 splat 位置/RGB barycentric、法线 normalized、scale≈0.4×√局部面积、opacity 0.85–0.95、四元数 z→法线。
  - 写 `worlds/<id>/gaussians.gsx`（XGSX app 紧凑二进制）+ `gaussians_meta.json` + **标准 3DGS PLY** `gaussians_3dgs.ply`（binary LE：x,y,z,nx,ny,nz,f_dc_0..2,opacity=logit,scale=log,rot 四元数）；供外部 gsplat/SuperSplat 等尝试加载（**未在本仓库实测外部导入**）。
  - 新 `Gaussian3DViewActivity` + `GaussianGLView`（GLES2 point sprite、径向高斯 alpha、additive/alpha、orbit/pinch/auto rotate/FPS、~60k splats）；入口：WorldDetail 主动作 `3DGSx`、Dense3D 页 `3DGSx`。
  - 元数据明确 `not_trained_3dgs=true, no_psnr=true, derived_from=dense_mesh/points`；边界：单尺度/opacity 启发式、无新视角合成/PSNR、稠密空洞/低分辨率会传递、PLY 外部工具未测、arm64 未测。
- **AVD**：map_20261230_042854（16,980点/29,115三角）→ ~58k splats；测量构建 ms、gsx/PLY 大小、PLY header/count、查看器 FPS、截图；检查无 OOM/FATAL。

## 3. 卧室语义先验（B）
- 用户强调**卧室**。home24 场景默认 `bedroom`（pref `xunjing_v29/semantic_scene`；语义页 chips `卧室（推荐）/ 全部家居`）。
  - 允许类：bed(3)、chair(0)、book(17)、laptop(7)、tv(6)、cell phone(11)、remote(9)、keyboard(10)、mouse(8)、potted plant(2)、clock(18)、vase(19)、teddy bear(20)、bottle(21)、cup(22)、bowl(23)、dining table(4 近似书桌)。
  - 抑制类：couch(1)、toilet(5)、microwave(12)、oven(13)、toaster(14)、sink(15)、refrigerator(16)（卧室通常没有；EuRoC 假 oven 等减少）。
  - per-class gate 阈值：bed det score≥0.20/外扩8%；chair≥0.25/6%；其余允许 0.30/4px+4%；门控仍要求同类检测；抑制类像素→unknown `suppressed_by_scene`。
  - 类顺序/图例卧室优先（bed, chair, book, laptop, tv, potted plant, clock, vase, teddy bear, cup, bottle, bowl, cell phone, remote, keyboard, mouse, dining table）；对象排序/阈值保持（60点/support≥2）；metadata `scene_mode`,`bedroom_prior{allowed,suppressed,thresholds,note}`；日志 `SEMANTIC_SCENE`。
- **必须诚实**：home24 只有 COCO 24 类；**没有 wardrobe(衣柜)/nightstand(床头柜)/lamp(台灯)/pillow(枕头)/blanket(被子)/curtain(窗帘)/mirror(镜子)/desk(仅 dining table 近似)**；卧室显式可识别只有床/椅/书/笔记本/电视/盆栽/时钟/花瓶/泰迪熊/瓶/杯/碗/手机/遥控/键鼠/桌等；YOLO 未检出→不标；小物体可能漏；真实卧室精度/召回未测；3D 无 GT；非导航/安全；warehouse7 不回归。
- **AVD**：EuRoC 上检测 0→仍 0 对象；验证场景 chips、metadata 允许17/抑制7、切“全部家居”后 metadata；真实卧室需真机。

## 4. 交付/验收
- v29.0.0/code41 x86 bench + arm64；APK 体积与 v28 相近；
- AVD：Core/高级选项文案；live 高分辨率/fallback 与预览 pump（若 AVD 不支持高清则记录 fallback）；replay 38KF/40 + 4 loops；稠密 maxDim160 结果/耗时/meta；语义卧室场景 metadata；3DGSx 构建/查看/PLY；无 FATAL/OOM。
- 证据：`docs/v29/{stream,semantic,3dgs}`、`build-logs/v29/device-run/`、README_V29、REPORT_V29、verification、release。
- **依赖真机**：高分辨率 live KF 数量/覆盖/天花板、弱纹理增强、真实卧室语义、真机 GPU 已由用户口头确认“正常”（仍以 actual/日志为准），但本仓库无真机日志；arm64 未运行。

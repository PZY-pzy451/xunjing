# v29 高分辨率/关键帧150/稠密160 + 3DGSx + 卧室语义先验

**日期**：2026-12-30｜**版本**：v29.0.0/code41｜**基线**：v28.0.0/code40（`d3bab0b`）
**用户反馈**：GPU 正常；**关键帧数量太少**；**分辨率太低**；**稠密点云不完整**；**3DGSx 需要搞好**；家居**注意卧室**（卧室物品较多）。

**结论**：①live 默认高分辨率：请求 1280×960；AVD 无该尺寸，自动选到 **1024×768**（v29.1 修复 640 fallback），预览降采样仍有 **14.4fps**；②live KF 上限 **150**，首帧/每 tracked 帧/0.10s/强制0.35s，状态 `K/150`（AVD toy 相机 tracked=0，未触发，需真机）；③稠密默认 **TSDF 160**（可128/192）+ >72KF 均匀子采样≤72（原图/3DGS全KF）；38KF replay：V **16,894→21,468（+27%）**、T **29,558→36,875（+25%）**、18.2s，ORT CPU；④**3DGSx v1 派生式高斯泼溅**：AVD 58,230–**73,750 splats @60fps**，构建260–282ms，gsx 4.23MB/PLY 4.78MB，**格式互推校验 PASS**；**不是训练型3DGS/无PSNR**；⑤语义**卧室先验**：允许17类/抑制7类、bed≥0.20/椅≥0.25、场景可切卧室/全部；AVD EuRoC home24 卧室/全部均 **0 对象**（检测0；卧室额外抑制953票/4,687 2D像素）；**真实卧室/高分辨率KF/训练型3DGS未验证**。

## 1. 交付
- `xunjing-v29-arm64-v8a.apk` **222,581,736B** sha `2d645427dce0ce0be0ca8f65de962307b67e4fc5c4c55692754707a412027894`（仅arm64；未真机）
- `xunjing-v29-bench-x86_64.apk` **259,739,169B** sha `a10a6ee6c0efe2274c9bc9b0700a6f7e77549cd7ee48245ce08d17d68a7e371d`（API35 AVD）
- `xunjing-v29.0.0-arm64.zip`、README_V29、REPORT_V29、verification、SHA256SUMS、preview、charuco、optional_da_v2、ORT license
- 版本 29.0.0/code41；APK 比 v28 +~49KB/ABI；无新 native 库。
- 设计 `docs/012-v29-highres-kf-3dgs-bedroom.md`；agent 文档 `docs/v29/{stream,semantic,3dgs}`；证据 `build-logs/v29/device-run/`。

## 2. 高分辨率 / 关键帧 / 稠密（A）
- **高分辨率 live**：pref `xunjing_v29/capture_hi_res` 默认 ON；Stream 高级选项 `高分辨率采集（1280×960，推荐）：已开启`；Camera2 选 1280×960→960×720→最大4:3≤1280×960→640 fallback；AVD supported 列表含 1024×768（无1280×960/960×720，1280×720非4:3）→ **chosen=1024×768**；日志 `LIVE_RES chosen=1024x768 requested=1280x960 hi_res=1 supported=...`；关闭=640×480；回放=752×480 不变。
- preview pump：1024×768→step2 sample512×384 display384×512；AVD **14.4fps**（frames98, drops114, 7.5s）；640 路径不变；1280×960→step2→display480×640。
- live JPEG 质量 86→90；`MAX_PENDING 6→10`；真实手机高分辨率追踪/KLT 未测（AVD tracked=0）。
- **关键帧 150**：`LIVE_KF_MAX=150`；首帧 tracked 立即；`tracked-lastKfTracked>=1 && (time-lastKfTime>=0.10 || frames%stride==0)`；`time-lastKfTime>=0.35 && tracked>lastKfTracked` 强制；cap<150；仅 tracked+poseValid；状态 `K/150`；replay 38/40 flags19 previewPump=0；ONLINE_LOOP loops=4。AVD live tracked=0→kfReq=0（未触发，需真机）；真机若仍少→跟踪LOST/弱纹理，无IMU-only fallback。
- **稠密 160 + 72 子采样**：默认 maxDim **160**；pref `xunjing_v29/dense_maxdim` 128/160/192；Stream 高级选项三档循环；`DenseMapActivity` 显示当前值；>72 KF 时 staging 均匀取72（含首尾、仅拷选中图、过滤副本），原map不动；≤72全用；日志 `DENSE_INPUT_FRAMES requested/used/source=all_input|72_subsample`；meta `tsdf_max_dim`, `dense_input_frames_requested/used/source`。
- **AVD 实测（38KF replay, ORT CPU, maxDim160）**：map_20261230_105021；`DENSE_INPUT_FRAMES requested=38 used=38 source=all_input`；`ONDEVICE done ... keyframes=38/38 maxDim=160 V=21468 T=36875 P=21468 ms=18235 depth_ms=3593 tsdf_ms=8208 mc_ms=37 backend=ort_cpu->ort_cpu`；对比 v28 maxDim128 同输入：V16,894/T29,558/19,811ms/depth4,252 → **V+27%/T+25%**；`dense_meta` 实际字段160/38/38/all_input；无OOM/FATAL。>72 子采样在 AVD 未触发（无150KF map），host逻辑模拟 38/72/73/100/150/200 通过。
- 代价：高分辨率/150KF/TSDF160更耗CPU/内存/存储；真机表现未测；稠密空洞还受天花板弱纹理/MiDaS域/TSDF截断等影响；不保证完整/封闭。

## 3. 3DGSx v1（C）— 派生式高斯泼溅
- 新增 `GaussianSplatStore/Builder/GLView/3DGSx Activity`；入口 WorldDetail 主动作 `3DGSx`、Dense3D 页 `3DGSx`；按钮 `重建 3DGSx`/`导出/转发 3DGS PLY`/`重置视角`/`自动旋转`/`说明与限制`。
- 方法：dense_mesh.ply（优先；法线/RGB/face）面积加权采样 → `N=min(80000,max(30000,tris*2))`；位置/RGB barycentric/法线；scale=clamp(0.4√triArea, .0008diag, .022diag)；opacity .85–.95；四元数 z→法线；fallback dense_points。
- 输出 `worlds/<id>/gaussians.gsx`（XGSX+ver+count+15 f32/条：xyz/norm/rgb/opacity/scale/quat 60B）、`gaussians_3dgs.ply`（binary LE 17 float：xyz,nrm,f_dc_0..2,opacity=logit,scale=log,rot wxyz；标准字段布局）、`gaussians_meta.json`（not_trained_3dgs/no_psnr/derived/limits）。
- GLES2 point sprites 查看器：径向高斯 alpha、加性混合、orbit/pinch/double-tap reset/auto rotate/FPS；intensity 0.62→**0.30**（首版重叠全白）；73,750 splats 实测 59.3–60.1fps。
- **AVD 实测**：042854（29,115 tri）→58,230 splats/build282ms/gsx3.49MB/PLY3.96MB/60fps；105021（v29 dense160，36,875 tri）→**73,750 splats**/build260ms/gsx4,425,012B/PLY5,015,817B/GL 59.3–60.1fps/VBO2,360,000B；`validate_3dgs_outputs.py` **PASS**（header/count/17属性/有限值/PLY↔GSX 互推，最大误差~1.2e-7；opacity .85–.95；scale .0648–.1474）；AVD回放输入为灰度→截图白灰；真机live RGB应彩色（未测）。
- **诚实边界**：派生式≠训练型3DGS；无可微光栅化/训练/SH高阶/densify/prune；无新视角合成/PSNR；单尺度/启发式opacity/法线；点精灵近似（无各向异性协方差/深度排序）；PLY 只按常见字段布局导出，**未在 gsplat/SuperSplat/nerfstudio 实测导入**；稠密空洞/噪声传递；Dense3D入口/导出chooser未点测；AVD灰度回放不代表真机颜色；arm64未测。**若“3DGSx”要求真正训练型 3DGS，本轮未达到**——v1 是可视/导出层，训练型需另立项/GPU算力；请用户确认是否接受。

## 4. 卧室语义先验（B）
- 语义页 `场景（仅家居模型）`：`卧室（推荐）` 默认 / `全部家居`；pref `xunjing_v29/semantic_scene`；warehouse7 隐藏且不套。
- 允许17类：bed,chair,book,laptop,tv,cell phone,remote,keyboard,mouse,potted plant,clock,vase,teddy bear,bottle,cup,bowl,dining table；抑制7类：couch,toilet,microwave,oven,toaster,sink,refrigerator（→unknown `suppressed_by_scene`）。
- 门控：bed≥0.20/外扩8%、chair≥0.25/6%、其余允许≥0.30/4px+4%；all/warehouse 0.30/4px+4%；仍同类检测+框内；多视/对象阈值同 v28（minVotes3/.40/.60/minObj60/support2）；图例/类顺序卧室优先（classes_display/class_order，底层 classes id 序保兼容）；对象 bed→chair→点数。
- 元数据：`scene_mode`, `bedroom_prior{applied,allowed,suppressed,thresholds,missing_from_home24,recognizable_only,note}`, `detection_gate` per-class/suppressed, `params`, `unknown_reasons.suppressed_by_scene`, `not_claimed`；日志 `SEMANTIC_SCENE`；技术详情/说明。
- **AVD（map_042854 home24 ORT CPU）**：卧室→**0对象/known0/unknown16980/7.02s**；`SEMANTIC_SCENE applied=true allowed=17 suppressed=7 suppressed_detections=0 suppressed_votes=953 gate_bed=.20/8% gate_chair=.25/6%`；`detections=0/38; pixels_rejected=300,084; unknown_rejected_by_detection=15,309; suppressed_by_scene=953; suppressed_pixels_2d=4,687; det_ms=3,692.9`；metadata applied=true/allowed17/suppressed7。切全部家居→0对象/7.25s；applied=false allowed24 suppressed0；pixels_rejected301,699 suppressed0。EuRoC 无家居对象→YOLO0→拒全部；真实卧室未测。
- **24类局限（UI已写）**：无 wardrobe(衣柜)/nightstand(床头柜)/lamp(台灯)/pillow(枕头)/blanket(被子)/curtain(窗帘)/mirror(镜子)/desk专类（dining table 近似）；卧室可识别仅 bed/chair/book/laptop/tv/potted plant/clock/vase/teddy bear/bottle/cup/bowl/cell phone/remote/keyboard/mouse/dining table；YOLO没检出→不标；小/遮挡/低分可能漏；床阈值降低可能增床误检；抑制类若卧室确有（小冰箱/微波炉）会被强制不标，可切全部家居；真实卧室精度/召回未测；3D无GT；非导航/安全。
- warehouse7 在 v29 未重跑；代码不套先验/门控（v25 证据43对象/96.92%）。

## 5. 未测/风险
1. 真机 arm64/MI8SE v29 未运行；GPU 用户已确认正常（用户证据；v29未改GPU）；真机高分辨率 LIVA_RES/跟踪帧率、150KF实际数量/覆盖/天花板、>72子采样、真实卧室、3DGSx 真机FPS/颜色未测。
2. 3DGSx v1 非训练型；无PSNR；PLY外部导入未测；点精灵近似；AVD灰度回放白灰；Dense3D/导出未点测。
3. 高分辨率+150KF+TSDF160/192 更耗CPU/内存；AVD 2GB 38KF/160通过（18.2s），150KF未测；可降128/关高清。
4. 卧室先验不新增类；真实卧室召回未知；warehouse7 未重跑；回退分支未触发；DA ORT未测；旧边界（3D语义无GT、回环非实时引擎内、ikd非完整规划、tbc非米制、warehouse7合成域）仍在。

## 6. 证据
`build-logs/v29/device-run/`：`01-core-v29.png`,`02-worlddetail-3dgs-v29.png`,`03-3dgs-view.png`,`03-3dgs-logcat.txt`,`12-3dgs-dense160-view.png`,`12-3dgs-dense160-logcat.txt`,`04-semantic-bedroom-open.png`,`05-semantic-bedroom-result.png`,`05-semantic-bedroom-logcat.txt`,`semantic_map_042854_bedroom.json`,`06-semantic-allhome-result.png`,`06-semantic-allhome-logcat.txt`,`semantic_map_042854_all.json`,`07-stream-advanced-v29.png`,`11-live-hires-1024x768-v29.png`,`11-live-hires-1024-logcat.txt`,`08-live-hires-v29.png`,`08-live-hires-logcat.txt`,`09-replay-done-v29.png`,`09-replay-dense-logcat.txt`,`10-replay-dense-result.png`,`dense_meta_map_20261230_105021_v29.json`,`map_20261230_105021_gaussians*`,`gs3d_105021/`（validator PASS 输入）。

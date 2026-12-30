# v25-A：真正的 3D 语义地图（多视投影 + z-buffer 可见性 + 投票 + 3D 对象）

**任务**：task-83｜**日期**：2026-12-30｜**基线**：v24.1.0/code34（`d412e76`）
**目标**：不是 2D 分割 demo，也不是给网格随机上色；在 **World 的 3D 几何**上建立有**证据/置信/支持帧/unknown/实例对象/来源与域**的语义层，独立文件 + World 层 + 独立 UI，保留旧 `semantics`。

## 1. 它到底做了什么（可审计的 3D 语义提升）

```
保存地图 mono_maps/<mapid>/{map.json, dense_keyframes.json, keyframes/}
 dense 候选: dense_maps/ondevice_<mapid>/dense_points.ply
              → dense_mesh.ply (若 points 缺) → sparse map_points 回落
 每关键帧(≤40, 均匀抽样; RGB) → 2D 模型推理 (home24=25类 / warehouse7=7类) → 320x240 ids+conf
 每个3D候选点: 用该帧 Rwc/twc/K/D 投影(含径向/切向畸变) → z>0 且在图内
              → 320x240 z-buffer + 3x3邻域: z ≤ zmin*1.12 + 0.02*bbox_diag 才可见
              → 读投影像素 class/conf; conf≥0.35 且非 background 才计票; votes[class]+=conf; support++; 记录视角mask
 汇总: top=argmax(votes); 票一致度 share=topW/totalW;
       known = support≥2 && share≥0.55; 其他→unknown(原因: 无投影/遮挡/背景低conf/票不足/一致度低)
 3D对象: 同类 known 点，voxel=max(0.06, 0.015*bbox_diag)=0.10m(Isaac) 的 26邻域连通 → 连通体；
        n_points≥8 且非 stuff(floor/wall/ceiling) → semantic_objects[] (centroid/bbox/n/conf/support/source frames)
 输出: worlds/<world_id>/semantic_map.json + semantic_vertices.bin; WorldStore.layers.semantic_map
```

- **不是 2D 掩码**：每个 3D 点都有 independently 的多视票/支持数/unknown 原因；2D 只作为每视角证据。
- **stuff vs thing**：home24 的 24 类都是 thing，background(24)=未标注/墙地/未知（**不是空/可通行**）；warehouse7 的 floor/wall/ceiling 是 stuff（计入 class 统计，不生成 thing 对象），shelf/pallet/carton/other 是 thing 对象。
- **人员**：home24 不含 person；people 仍走 v22 `people` 层，不进静态语义；warehouse7 无 person。
- **旧 semantics 保留**：旧层是 2D 检测提升的 objects 计数；新层是 `semantic_map`，二者不混用/不覆盖。
- **不宣称**：3D 语义层**没有 3D GT mIoU/精度评估**；home24 的 2D mIoU 0.1623 只是实验/中低且仅 COCO 家庭 2D 图；warehouse7 的 0.9372 仅 Isaac 合成域。不是导航/安全/障碍判定依据；unknown 不当可通行；不是实时语义 SLAM。

## 2. 新增/修改文件

| 文件 | 说明 |
|---|---|
| `app/src/main/cpp/semantic_seg_core.{hpp,cpp}` | 共享 OpenCV DNN 分割核心；home24 25c / warehouse7 7c；输入 RGB 320x240 + ImageNet norm；输出 320x240 ids+conf+mean_probs；缓存网络；**host CLI 同源** |
| `app/src/main/cpp/semantic_seg_jni.cpp` | JNI 类 `com.xunjing.slam.SemanticSeg`: `nativeVersion()`, `nativeSegmentHome(...)`, `nativeSegmentWarehouse(...)` |
| `app/src/main/java/com/xunjing/slam/SemanticSeg.java` | JNI 封装/资产常量/模型 SHA/大小 |
| `app/src/main/java/com/xunjing/slam/SemanticMapEngine.java` | 3D 提升/投票/聚类/写 JSON+bin/读 bin；`generate(ctx,mapId,worldId,modelKey,Progress)` |
| `app/src/main/java/com/xunjing/slam/SemanticMapView.java` | 2D top-down 语义点/对象框/原几何；点选对象/点 |
| `app/src/main/java/com/xunjing/slam/SemanticMapActivity.java` | 独立页（类名/extras 见下）；地图/模型循环、banner、进度、图例、对象列表、信息卡、生成/删除/刷新 |
| `app/src/main/java/com/xunjing/slam/WorldStore.java` | + `SEMANTIC_MAP_JSON`/`SEMANTIC_VERTICES_BIN`、`loadSemanticMap`/`semanticMapFile`/`semanticVerticesFile`/`refreshSemanticLayer`/`deleteSemanticMap`；sync 读 sidecar → `layers.semantic_map`；旧 semantics 不变 |
| `app/src/main/assets/home_indoor_seg/` | `home_deeplab_mobilenet.onnx` **44,133,115B sha256 88decb7f314be93b9a8319f4c123d3dc752de9055420fc59a45688cd00a39792** + labels/meta + 5 samples（+44MB APK） |
| `app/src/main/cpp/CMakeLists.txt` | mono_slam 加 `semantic_seg_core.cpp`, `semantic_seg_jni.cpp`（+前面 v24.1 的 third_party/slam include） |
| `docs/v25/semantic/` | 本 README、host 结果、reference lift、test bundle、脚本、verification |

**未改**：`CoreActivity/WorldDetailActivity/StreamActivity/AndroidManifest/build.gradle/mono_slam_jni.cpp` 既有实现（Manifest 新 Activity 与 Core 入口由 lead 加）。

## 3. 启动 / 测试数据 / AVD 操作

- **Activity**：`com.xunjing.slam.SemanticMapActivity`
  - `public static final String EXTRA_MAP_ID = "map_id"`（map id / 目录名，如 `map_semfb1`、`map_20261229_110651`；空=最新有 keyframes 地图）
  - `public static final String EXTRA_WORLD_ID = "world_id"`（可空；自动按 map 找 world，找不到用 mapId）
  - 与 lead 约定：Manifest 加 `.SemanticMapActivity`（`exported=false`，portrait，Theme.XunjingStudio），Core 加「语义地图」入口。`launch(Context,mapId,worldId)` 也可用。
- **测试 bundle（Isaac 仓库，40 帧 RGB+GT 位姿+GT-depth TSDF 44,631 点；5.4MB）**：
  - `docs/v25/semantic/test_bundle/map_semfb1/` → push 到 `files/mono_maps/map_semfb1`（**明确目标路径，不要用尾斜杠**）
  - `docs/v25/semantic/test_bundle/ondevice_map_semfb1/` → push 到 `files/dense_maps/ondevice_map_semfb1`
  - 例（serial emulator-5554）：
    ```powershell
    adb -s emulator-5554 push docs\v25\semantic\test_bundle\map_semfb1 /sdcard/Android/data/com.xunjing.slam/files/mono_maps/map_semfb1
    adb -s emulator-5554 push docs\v25\semantic\test_bundle\ondevice_map_semfb1 /sdcard/Android/data/com.xunjing.slam/files/dense_maps/ondevice_map_semfb1
    ```
  - `map.json id=map_semfb1, name="Isaac仓库 · 语义地图测试 (GT-depth 40KF)"` → 页面按名字含 isaac/仓库 **自动推荐 warehouse7**；可点模型按钮切 home24（会显示域/警告，用于演示/对比，不是 home 精度）。world id 预计 `map_semfb1`（WorldStore.sync 由 mono+dense 配对）。
  - 该 bundle 是 **synthetic Isaac P0 GT 位姿 + GT-depth TSDF**，不是手机采集、不是 MiDaS；dense meta 标 `metric=true/units=metres/synthetic`；**仅用于验证 3D 语义提升/对象/UI**。
- **home24 2D 验证**：`home_indoor_seg/android_ready/samples/`（5 张 held-out COCO test 图）；host 结果 `host/home24_samples.json`；没有真实家庭多视 3D 数据 → **home 模型的 3D 语义层未测**（UI 可运行但无真实数据/精度声明）。
- **生成结果**：`worlds/<world_id>/semantic_map.json` + `semantic_vertices.bin`；World `layers.semantic_map={status:ready, model_id, domain, quality, classes, objects, points, known, unknown, known_pct, unknown_pct, generated_ms, ...}`。删除只删这两个 sidecar + 层状态；旧 semantics/几何/annotations 不动。
- **不改原图/原地图**；重新生成会覆盖当前 world 的语义 sidecar。

## 4. 存储格式

`semantic_map.json`（schema `xunjing.world.semantic_map.v1`）主要字段：
`version, world_id, map_id, generated_ms/iso, duration_ms, kind=3d_semantic_map_multiview_lift, model{id,key,name,domain,quality,source,bytes,sha256,classes,target_classes,background_class,miou_target24/miou_target/pixel_accuracy,miou_note,input_grid}, evidence{keyframes_total,keyframes_used,views,frame_ids,points_source,candidates,two_d{mean_total_ms,mean_conf}}, params{max_keyframes,min_votes,min_conf_per_view,min_vote_share,z_buffer_grid,z_buffer_3x3,z_visibility_rel_tol=0.12,z_visibility_abs_tol=0.02*diag,cluster_voxel=0.06或0.015*diag,cluster_26_neighbour,min_object_points=8,thing_only_objects,stuff_class_ids,vote_weight,unknown_is_free_space=false,nav_safety_input=false}, coverage{candidates,known,known_pct,unknown,unknown_pct,unknown_reasons{no_projection,occluded_or_zbuffer,background_or_low_conf,insufficient_votes,low_consistency},object_points}, classes[25或7 {id,en,zh,color,kind,count,pct,support_mean,obj_count}], objects[{instance_id,object_index,class_id,class_en,class_zh,color,kind,n_points,centroid,bbox_min,bbox_max,confidence,support_views,votes,source_views,source_frame_ids}], objects_truncated, vertices{file,count,record_bytes:26,...}, not_claimed[]`。
- `semantic_vertices.bin`（big-endian）：header 16B `XSEM` + u16 ver=1 + u16 reserved + u32 N + u16 rec=26 + u16 reserved；每点 26B：`f32 x,y,z; u8 class(255=unknown); u8 conf=round(share*255); u8 support; u8 flags(0 unknown,1 known non-object,2 object); u16 object_index_plus1; u64 support_view_mask(bit vi)`。
- 每点 `confidence=票一致度 topW/totalW`；对象 `confidence=均值`；`support_views=均值`；对象 `source_frame_ids` 是支持该对象点的关键帧原始 frame id（最多12）。
- `WorldStore.sync` 每次从 `semantic_map.json` 读 summary 到 layer；`refreshSemanticLayer` 在生成/删除后立即更新；`loadSemanticMap` 返回全 JSON；`deleteSemanticMap` 删 sidecar 并把层设为 unavailable。

## 5. Host 验证（已做；**不是 AVD/Android 结果**）

脚本在 `docs/v25/semantic/scripts/`，产物 `host/`。Host = WSL g++ OpenCV4.10 DNN（与 Android 共用 `semantic_seg_core.cpp`）。

### 5.1 2D 推理（host）
- **home24**（5 held-out COCO 家庭图）：5/5 OK；**首帧 950.8ms（含模型加载），后续 78–96ms/帧**（median 86.1ms；mean fwd 90.1ms）；mean_conf 0.649；例：037740 → background 59.5% / chair 26.7% / potted plant 9.4% / tv 4.4%；540502 → background 94.9%（低识别，吻合实验/中低 mIoU 预期）；571804 → dining table 19.5% / bed 9.0% / bowl 7.2%（餐具展示柜，类别有混淆）。
- **warehouse7**（Isaac P0）：5/5 OK，median 37.3ms（首帧179ms）；40 帧测试 bundle 40/40 OK，**mean 23.8ms / median 20.7ms / fwd mean 20.3ms**，mean_conf 0.906；例 000000.png：carton27.4% / floor21.6% / ceiling20.3% / shelf18.9% / other6.1%。
- 与既有 host C++ DeepLab 评测（`home_indoor_seg/android_ready/preview/cpp_deeplab_eval.json`: mIoU_all25 .1832 / target24 .1619）口径一致；本实现仅做 320x240 argmax+conf，不是重新训练/不是新精度。

### 5.2 3D 语义提升 host 参考（Python 镜像算法，**不是 Android engine 输出**）
`reference_lift.py` 对 `test_bundle` 的 40 个 host mask（warehouse7）+ 44,631 GT-depth 点运行同样的投影/z-buffer/投票/聚类：
- **known 43,258 / 44,631 = 96.92%**；unknown 1,373 = 3.08%（无投影546 / 票不足190 / 票一致低637；无遮挡/背景低conf在 Isaac 上=0）。
- 类别：shelf 14,209 (31.84%)、floor 9,465 (21.21%)、carton 9,419 (21.10%)、ceiling 7,642 (17.12%)、other 1,345 (3.01%)、wall 647 (1.45%)、pallet 531 (1.19%)。
- **46 个 thing 语义对象**：最大 shelf 6,452 pts (centroid≈[3.94,1.60,1.28])、shelf 5,823 pts、carton 1,220 pts、carton 1,085 pts、shelf 987/914、other 910、carton 846/611/607/505/463、pallet 431…；对象置信 0.66–0.91，平均支持 13–40 视角。
- 参数：z-buffer 320x240 3x3，rel0.12 + abs0.1346m；voxel 0.10m；minVotes2；minConf0.35；minShare0.55；minObjPts8；bbox_diag 6.732m。
- **性质**：Isaac 合成域、GT 位姿/GT-depth、in-domain warehouse UNet（mIoU0.938 合成）→ 96.9% known/46 objects 是“算法/数据合理性”而非真实家庭/仓库/3D GT 精度；没有 3D GT mIoU；**不是 Android engine 输出**，Android 结果以 lead AVD 实测为准（数值可能因 OpenCV Android DNN 数值/运行时差异略变）。
- 证据：`host/home24_samples.json`、`host/warehouse7_semfb1_40kf.json`、`host/masks/*.seg`、`host/reference_map.json`、`host/host_summary.json`。

### 5.3 AVD 实测（v25.0.0-x86_64-bench / code35，API35 x86_64 AVD；**warehouse7 + Isaac test bundle**）

lead 构建并安装 v25.0.0-x86_64-bench 后，在 `emulator-5554`（API35，xj_api35_x）从 Core→「语义地图」进入 `SemanticMapActivity`，对 push 的 `map_semfb1` 选择 **warehouse7** 生成（日志 `SEMANTIC start map=map_semfb1 world=map_semfb1 model=warehouse7`）。结果已 pull 到 `avd/`（`semantic_map_avd.json` 43,226B、`semantic_vertices_avd.bin` **1,160,422B = 16+44,631×26**、`world_semfb1_avd.json`、logcat、UI dump）。

- **40/40 关键帧 2D 分割成功**（`SEG_OK classes=7` ×40；AVD mean 99.9ms/帧，mean_conf 0.9064；`MODEL_READY warehouse7 … 4,832,612B`）。
- **3D 提升：4,979 ms（约5.0s）**，`SEMANTIC_MAP_OK world=map_semfb1 map=map_semfb1 model=warehouse7 candidates=44631 known=43258 unknown=1373 objects=43 views=40 ms=4985`。
- **coverage：known 43,258 / 44,631 = 96.92%；unknown 1,373 = 3.08%**；unknown 原因（Android 精确计数）：`no_projection=0, occluded_or_zbuffer=546, background_or_low_conf=0, insufficient_votes=190, low_consistency=637`。
- **类别（3D 点数）**：shelf 14,209 (31.84%, 5 objects)、carton 9,419 (21.10%, 34 objects)、floor 9,465 (21.21%, stuff)、ceiling 7,642 (17.12%, stuff)、other 1,345 (3.01%, 2)、wall 647 (1.45%)、pallet 531 (1.19%, 2)。**43 个 thing 对象**，object_points 25,454。
- 对象例：`sem_shelf_001` 6,448 pts conf 0.967 support30.4 centroid[3.942,1.604,1.284]；`sem_shelf_002` 5,823 pts conf0.968；`sem_carton_003` 1,220 pts conf0.987；`sem_carton_004` 1,083 pts；`sem_shelf_005` 987；`sem_other_006` 916；`sem_carton_008` 875…
- `worlds/map_semfb1/world.json` 的 `layers.semantic_map` = **ready/available**，含 model_id/domain/quality/classes7/objects43/points44631/known43258/unknown1373/known_pct96.92/unknown_pct3.08/generated_iso/map_id/semantic_map_file/vertices_file；`dense`/`sparse` 仍 ready；旧 `semantics` 保留。
- 与 Python reference 对比：**known 与 7 类计数完全一致**；对象 46→43、对象点 25,467→25,454 只因 reference 用 voxel=0.10000，Android 用 `max(0.06,0.015×diag)=0.10098`（边界合并差异）；**Android 输出为规范结果**。reference 的 no_view=546 对应 Android 的 projected-but-occluded=546。
- 参数（Android 实测写入）：minVotes2 / minConfPerView0.35 / minShare0.55 / z-buffer320×240+3×3 / rel0.12 + abs0.13464m / voxel0.10098m / minObjPts8 / bbox_diag6.7322m。
- **注意**：该 AVD 结果只在 **Isaac 合成域 + GT 位姿 + GT-depth TSDF 点**（warehouse7 in-domain）上验证了管线/对象/UI；**不是 3D GT 精度**，不是真实仓库/家庭结果；home24 3D 在真实家庭多视数据上未测（本轮只在 host 跑 5 张 2D samples）。
- 证据：`avd/avd_summary.json`、`avd/semantic_map_avd.json`、`avd/semantic_vertices_avd.bin`、`avd/world_semfb1_avd.json`、`avd/avd-semantic-only.log`、**截图 `avd/03-semantic-result.png`**（生成后顶部+俯视语义点/对象框；`02-semantic-open.png`/xml 为进入页）、lead 原始 `build-logs/v25/device-run/03-semantic-*`。

### 5.4 AVD home24 25 类路径（**EuRoC 数据 = 域不匹配演示，不是 home 精度**）

lead 随后在同一 AVD 对 `map_fb1`（v24 EuRoC dense test，VO 相对单位，dense 23,140 点，752×480 关键帧）切 **home24** 生成，验证 25 类 JNI/资产/3D 管线/UI 告警在 Android 上可跑：
- 40/40 `SEG_OK classes=25`（AVD mean 139ms/帧，mean_conf 0.5721；首帧含加载 301.8ms）；`MODEL_READY home24 … 44,133,115B`。
- **`SEMANTIC_MAP_OK world=map_fb1 map=map_fb1 model=home24 candidates=23140 known=20348 unknown=2792 objects=10 views=40 ms=6648`**；known 87.93% / unknown 12.07%（`occluded 55 / background_or_low_conf 1243 / insufficient 361 / low_consistency 1133`）。
- 类别被 **bed 17,233 (74.47%)** 主导，另有 book 2,397 (10.36%)、oven 642 (2.77%)、chair 76 (0.33%)；10 个对象（bed17,206、book1,891、oven642、book136/131/83/76/76/73、chair76、bed23）。"v24 dense test" 是 EuRoC 室内实验室/仓储场景，**不是家庭多视数据**；home24 仅 COCO 家庭 2D 训练/评测，域不匹配 → bed 大面积误判正与“实验/中低 mIoU 0.1623”告警一致。**不能用此结果声称 home 3D 精度；只证明 home 25 类 Android 推理/资产/3D 提升/告警 UI 能运行**；仍无真实家庭 3D 数据/无 3D GT。
- 证据：`avd/home24_map_fb1_avd_summary.json`、`avd/semantic_map_map_fb1_home24_avd.json`、`avd/semantic_vertices_map_fb1_home24_avd.bin`、`avd/10-home24-semantic.png`、`avd/10-home24-semantic-logcat.txt`。**注意该次生成覆盖了 AVD 上 map_fb1 的 semantic sidecar；warehouse7 证据在 map_semfb1（独立 world）。**

## 6. 诚实边界 / 未测（必须随结果一起看）

1. **没有 3D 语义 GT/精度评估**：无 3D mIoU、无对象 mAP；home24 的 2D mIoU_target24 **0.1623（实验/中低）**，仅 2D COCO val2017 家庭 24 类子集；3D 语义层是在此之上的多视提升，**不是精度提升声明**。warehouse7 的 0.9372 仅 **Isaac 合成域**；真实仓库/家庭未验证。
2. **无真实家庭多视数据**：home24 3D 语义层未在真实家庭数据验证；只能 2D samples host 验证 + warehouse test bundle 演示 UI/管线 + home24 在 EuRoC map_fb1 的域不匹配链路验证（§5.4；bed 74.47% 是误分类示例，**不可当 home 结果**）。
3. **AVD 已实测**：warehouse7+Isaac bundle（§5.3，验证管线/对象/UI）；home24 25类在 map_fb1 EuRoC 上跑通但**域不匹配、结果不可作精度**（§5.4）。剩余未测：**arm64/Mi8SE、API29、真实家庭多视 3D、真实仓库泛化**；PSS/热/长稳未测。最终 APK 由 lead 构建。
4. **算法是启发式**：z-buffer 3x3+tolerance 可能漏/误判可见性；back-projection 用 2D argmax，未做 CRF/时序平滑/法向；对象=同类体素连通（无实例 GT）可能合并/分裂；home 模型 background 很大（见 samples），`other/background/unknown` 不当空/可通行；不用于导航安全/障碍判定。
5. **语义层之外**：仍是保存地图离线提升（不是实时语义 SLAM）；旧 `semantics` 保留未改；people 不进静态语义；arm64/Mi8SE 真机、API29 未测。
6. **模型体积/速度**：home onnx 44MB → APK +44MB；host 后续 78–96ms/帧；Android OpenCV CPU 预计 100–300ms/帧（v9 历史 AVD 报告），40 帧可能数秒到十几秒；未实测。
7. **不重训模型**：沿用已有 home24 experimental 与 warehouse7；没有新 mIoU 结果。

## 7. 交付状态
- 代码/资产/文档/测试 bundle/host 证据/**AVD warehouse7 实测**已落盘；lead 已加 Manifest `.SemanticMapActivity` 与 Core「语义地图」入口并构建 v25.0.0-x86_64-bench 完成 AVD 实测；verification.json 记录 host/AVD 通过项与未测边界。
- 仍待 lead/后续：arm64 APK 真机、home24 3D 真实家庭数据、整包发布/README/report39/verification 合并。

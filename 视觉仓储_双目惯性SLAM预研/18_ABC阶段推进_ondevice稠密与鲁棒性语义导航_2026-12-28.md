# ABC阶段推进报告：全自动on-device稠密重建（A完成）+ 鲁棒性/量化（B部分）+ 稠密语义/导航（C部分）

**日期：** 2026-12-28　**最终APK：** v5.1.0/code14（arm64）；v5.0.0/code13（仅on-device A）
**结论先行：**
- **A阶段：完成。** 手机App本机已真实跑通“关键帧→MiDaS深度→VO对齐→TSDF→Marching Cubes→稠密mesh→GLES”，**无需电脑**；API35真实37关键帧 **18.7s，24,681顶点/41,935三角/24,681点**；保存地图后**自动触发→自动打开3D**；API29同几何61.5s；arm64 APK已构建（物理Mi8SE仍未测）。
- **B阶段：部分完成。** ① Isaac真实GT深度定量评测完成：GT-depth TSDF可达5.19mm均值/@2cm 97.8%覆盖；但**MiDaS单目深度oracle对齐后@2cm仅7.9%，不能做米制稠密重建**（DA V2明显更好但慢19×）。② 动态人物mask在mono_vo1.2 host全序列有效（RPE1s 0.229→0.169m，长段ATE 0.939→0.611m），并已集成Android v5.1真实触发；**局部BA/回环/重定位、多视图深度一致性/法向平面先验、完整相机-IMU米制标定未完成**。
- **C阶段：部分完成。** ① 稠密语义：hybrid真实检测逐顶点多视图投票 **Person 2,531V(6.02%)** + floor/wall/ceiling几何启发式57.37% + unlabeled36.61%，去人静态mesh39,476V/65,665T；Android v5.1仅对内置v4 DEMO提供语义着色/静态去人/图例，on-device网格不加标签。② 稠密ESDF：真实v4 mesh近场缺失，**相机起点全部unknown，不能安全规划**；仅已观测地面块R4可达10cells/5.5355units；Android v5.1内置DEMO可看ESDF路线并显著提示限制。**多类语义分割/仓库微调、on-device ESDF/实时相机导航未完成**。
- **物理Mi8SE/arm64真机始终未测**；所有Android实测为x86_64 AVD（API35为主，A阶段含API29）。

## 1. 交付APK

推荐最新 **[v5.1.0 ABC集成版]**：
- **[xunjing-mono-slam-v5.1.0.zip](<D:/视觉仓储/视觉仓储_手机采集APK/v5.1.0-abc/xunjing-mono-slam-v5.1.0.zip>)** — 118,603,773 B；SHA256 `4ed309243e6c5d8d7448e96abd3c649bd48a30c56a01baf47dee6ad6699fff34`
- 解压后 **[xunjing-mono-slam-v5.1.0.apk](<D:/视觉仓储/视觉仓储_手机采集APK/v5.1.0-abc/xunjing-mono-slam-v5.1.0.apk>)** — 132,665,236 B；SHA256 `73d5358bbfe1d4311b5918c621e167ae7f2f78c0675c61d1d4e8e3da6b2a8105`
- v5.1.0/code14，arm64，同签名覆盖v5.0/v4.1；含MiDaS 66.8MB + native dense库 + 语义/路线资产；verification **78/78**；旧artifacts 317/317及v5.0 76/76 SHA未改。
- 报告：[README_V5_1_BC_INTEGRATION.md](<D:/视觉仓储/xunjing/android/README_V5_1_BC_INTEGRATION.md>)

A阶段原版 **[v5.0.0 on-device版]**：
- **[xunjing-mono-slam-v5.0.0.zip](<D:/视觉仓储/视觉仓储_手机采集APK/v5.0.0-ondevice-dense/xunjing-mono-slam-v5.0.0.zip>)** — 116,907,362 B；SHA256 `385c3d18438b0d22287a6408967dfd3812fc7fdffcc99af2e3d8022e1a07838e`
- **[xunjing-mono-slam-v5.0.0.apk](<D:/视觉仓储/视觉仓储_手机采集APK/v5.0.0-ondevice-dense/xunjing-mono-slam-v5.0.0.apk>)** — 130,891,798 B；SHA256 `f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33`
- 报告：[README_V5_ONDEVICE_DENSE.md](<D:/视觉仓储/xunjing/android/README_V5_ONDEVICE_DENSE.md>)；verification 81/81。
- 上机指南：见本目录`先读_安装与上机验证_v5.1.txt`。

## 2. A阶段：全自动on-device稠密重建（完成）

### 2.1 引擎与集成
- `xunjing/slam-research/dense_ondevice/`：C++/JNI `libdense_ondevice.so`（x86_64 241,808B sha `1584097e…273aa5`；arm64 228,504B sha `3ced0aa7…ad290`），MiDaS small 256（66,764,249B）+ per-frame VO RANSAC对齐 + TSDF + table-free Marching Cubes + XMSH/PLY/meta。
- App v5.0/v5.1：首次使用复制模型约1s；**保存地图后自动开始**本机重建（默认开，可关）；Dense页可手动“在本机自动生成稠密地图”；显示阶段进度（深度推理→对齐→TSDF→网格→保存），完成后注册`dense_maps/ondevice_*`并**自动打开GLES 3D查看器**；AppLog记录全阶段。
- Host参考（cpp-core，37KF，maxDim=128）：**26,422V/45,503T/26,422点**，6.97s，RSS 288MiB；maxDim160：37,596V/63,628T，7.37s/RSS299MiB；host 55/55测试。支持缺模型/缺图/无点等错误不崩、重复运行几何一致。

### 2.2 Android真机模拟器实测（真实本机生成，非host/非DEMO）
| 项 | API35（Android15 x86_64，2048MB） | API29（Android10 x86_64，1536MB） |
|---|---:|---:|
| 手动一键总耗时 | **18,697 ms**（depth14,711/align317/TSDF1,938/MC62） | **61,496 ms**（depth42,483/align587/TSDF6,695/MC31） |
| 关键帧 | 37/37 | 37/37 |
| 顶点/三角/点 | **24,681 / 41,935 / 24,681** | 24,681/41,935/24,681（与API35 xmesh同SHA） |
| xmesh | 972,224 B；sha `ef1cd672…5a872` | 同 |
| 自动链路 | 保存→自动重建→自动打开3D：**18,039 ms**，viewer load113ms | 未重跑自动链路 |
| 查看器 | 实体**54.8–56.8fps**，点云57.0，线框48.3–52.7 | 12.2–15.6fps（SwiftShader低内存） |
| PSS | 成功页108,984kB | 页面103,004kB/查看器116,138kB |
- 与host差异：Android 24,681V vs host 26,422V（−6.59%顶点），Android与host OpenCV DNN/CPU数值差异→RANSAC/ROI/TSDF变化；**没有用host或内置42,025V冒充on-device**。API35与API29本机结果相互byte一致。
- 截图：[成功页](<D:/视觉仓储/视觉仓储_手机采集APK/v5.1.0-abc/preview/v51-03-auto-ondevice-viewer.png>)；v5.0 `preview/v50-05..08`成功/实体/点云/线框、`v50-14/15/16`自动流程。本机mesh可视化可辨机房但**碎片/孔洞更明显、较暗、灰度、相对尺度**。
- 未测：**物理Mi8SE/arm64真机**、live Camera2自动流程、1080×2244 v5专用、on-device删除/停止/重试点击、maxDim160 Android、其它场景。arm64仅构建/签名/ABI/JNI校验。
- 限制：本机当前仅**后处理**（停止/保存后批处理），非扫描中实时增量稠密；约0.5min API29；MiDaS相对深度非米制、mesh非水密、灰度；APK 132.7MB；需保持前台/内存。

## 3. B阶段：鲁棒性、动态mask与Isaac GT量化（部分完成）

### 3.1 Isaac P0真实GT深度（task-32，完成）
- 重开P0 `scene.usda`，按P0位姿渲染100帧×双相机640×480 **GT z-depth**（float32米+mm PNG）：位姿对应≤0.16mm；RGB重渲染vsP0平均差1.04/255；有效像素**99.858%**；有效深度0.931–11.420m；radial/z理论误差3.1e-4；地砖/视差检查通过；验证7/7 PASS。
- 文件：`isaac_sim/out/warehouse_smoke_01_depth/`（~555MB）；报告[dense_eval_isaac/REPORT.md](<D:/视觉仓储/xunjing/slam-research/dense_eval_isaac/REPORT.md>)。

### 3.2 单目深度定量：MiDaS/DA vs GT
| 方法（cam0 100帧；ORACLE per-frame inverse-depth affine，使用当帧GT仅评测） | MAE | RMSE | AbsRel | δ1 | 备注 |
|---|---:|---:|---:|---:|---|
| MiDaS v2.1 small 256（56ms/帧） | **0.930m** | 1.399m | 0.193 | 0.632 | raw Spearman **0.8984**；2–4m最好δ1.782；8–12mδ1.553 |
| Depth Anything V2 Small 518（20帧子集，1039ms/帧） | **0.444m** | 0.907m | 0.072 | 0.947 | raw Spearman0.9885；明显更准但慢~19× |
| MiDaS z域affine/pure scale | 1.591m / 4.064m | — | 0.428/0.916 | 0.382/— | z域退化，不能用 |
- 无测试GT拟合：interleaved全局invd affine test MAE0.861/AbsRel0.186/δ1.0.649；chronological（0–49训/50–99测）test1.100/0.210/0.566（同子集oracle0.780/0.166/0.721）→**跨时间尺度漂移**，静态标定不够。
- **结论：MiDaS相对深度排序尚可，但绝对精度不足以做米制稠密重建**；DA V2是更准但当前手机不实用（可后续量化/小模型/TFLite）。无GT时不得宣称精度。

### 3.3 稠密重建 vs GT（同一Isaac场景）
- **GT-depth TSDF+MC baseline**：44,631V/82,277T，面积31.88m²，boundary6,879、nonmanifold0、66分量；对GT点云 mean **5.19mm**（中位3.01/p90 8.46）、**覆盖@1cm 92.0% / @2cm 97.8% / @5cm 99.1%**；mesh→GT10.85mm；**Chamfer16.04mm**、F@2cm0.921/F@5cm0.967；留出（0–49建，50–99测）**@2cm93.3% / @5cm96.4%**，均值8.50mm。证明TSDF+MC引擎在好深度下有效。
- **MiDaS+ORACLE invd+GT poses TSDF**：35,132V/64,009T、235分量；对GT mean **348.7mm**、中位244.9、@2cm仅**7.9%**、Chamfer463.6mm、F2 0.089 → **单目MiDaS+TSDF当前只能做可视化/研究原型，不能称精度重建**。这是B阶段最重要的量化结论。
- 未做：VO位姿误差vs GT pose对重建影响、DA全量/训练测试/TSDF、在线尺度估计、真机。

### 3.4 动态物体mask（mono_vo 1.2.0，host定量+Android v5.1触发）
- 可选`process(gray,ts,boxes/mask)`：Shi-Tomasi/KLT/PnP/三角化/两视图初始化全部剔除动态区；**空框/旧调用逐位不变**（EuRoC600轨迹SHA与旧相同）。
- EuRoC全序列3682帧，YOLO person/animal conf≥0.25（571帧、655框；不传vehicle）：
  - TRACKING **3600/3682=97.8%**（基线98.4%）；resets **4**（基线3）；lost34（18）；KLT剔除7090点；mask mean 7.6%像素/0.27ms；
  - **RPE1s 0.229→0.169m、1.84→1.50°**；同窗F5 1083..2775：**ATE 0.939→0.611m、terminal0.610→0.110m、rotOA15.1→4.7°**；F4/F3/F1也改善；F7/F8持平、F2略差；
  - 600帧短序列：TRACKING90.3% vs92.7%、resets3 vs2，W1/W5/W8等改善但W2变差、首次reset提前→**短序列/早期初始化不保证**；all_dynamic（含vehicle误检）伤跟踪；**只传person/animal**；
  - Isaac真实YOLO 0动态框→与无mask相同；受控合成人物压力：ATE4.2→49.9mm（无mask）/31.5mm（mask，−37%），仍差于干净4.2mm。
- **仍非SLAM级**：全序列mask RPE1s0.169m/1.50° vs VINS 0.0239m/0.464°（平移~7×）；长段ATE0.61–0.67m vs VINS0.252m；resets4；**无局部BA/回环/重定位/完整VIO**。
- **reset/segment**：已记录segment_id/start_frame/resetAnchors；但重置gap内相机实际移动0.14–0.43m/3.4–24.8°、新/旧尺度比0.37–1.38→**仅诊断，不能用于跨段融合/精度**；稠密应按段重建（未实现自动分图）。
- **Android v5.1已集成mono_vo1.2**：更多→「过滤走动的人」默认ON；YOLO仅person/animal≥0.25、pad8、≤300ms、≤24框、不传vehicle。API35真实EuRoC回放：yoloDets1、**DYN frame65/70 boxes=1 maskPx9288 kltRejected20/0 maskMs0.83/0.87**；ON map points794→on-device **24,164V/41,150T/17,413ms**并自动打开查看器；OFF map points780→**24,681V/41,935T/14,220ms**，与v5.0基线逐项一致。**Android无GT，未评精度收益**；live动态/API29 v5.1未测。
- 未做：**多视图深度一致性、法向/平面先验、局部BA/回环/重定位、完整相机-IMU动态标定/米制、跨段自动分图**。

## 4. C阶段：稠密语义与ESDF导航（部分完成）

### 4.1 稠密语义标注（task-33，host完成；Android仅内置DEMO集成）
- 57关键帧，hybrid真实检测：COCO-320 conf.35 person53框（53帧，.379–.746）、bench5/boat1（大框整图误检，统一几何过滤，raw保留）；OIV7 new_indoor conf.25 **0框**（灰度仓库域）→有效物体类仅**Person**。
- 顶点投影57帧+深度一致性+2%内缩+≥2票+加权占比≥0.5 → **Person 2,531顶点(6.02%)**；平均18.85票/max45。
- 结构启发式（无检测标签顶点，按相对相机高度+法向）：**floor2,365(5.63%) / wall_vertical11,997(28.55%) / ceiling_overhead9,746(23.19%)=57.37%**；unlabeled15,386(**36.61%**)；有标签63.39%。**不是学习分割/非物体类/无重力对齐**。
- **动态剔除**：Person2,531V/5,070T(7.17%) → 静态**39,476V/65,665T**；无inpaint；boundary11,563→11,563（非无孔）、nonmanifold40→32、分量1012→991、最大分量23,519→21,194V。去人不补洞、可能误删/漏鬼影。
- **Android v5.1**：仅内置v4 DEMO（严格gating builtin && V42025 && T70735）有「语义着色/静态去人/语义图例限制」；**on-device 24,681V查看器实测0语义控件**（不误套）；导入副本builtin=false也排除。截图[语义着色](<D:/视觉仓储/视觉仓储_手机采集APK/v5.1.0-abc/preview/v51-07-builtin-semantic-overlay.png>)、[静态去人](<D:/视觉仓储/视觉仓储_手机采集APK/v5.1.0-abc/preview/v51-08-builtin-dynamic-removed.png>)、图例[v51-09]。**无多类分割精度/无GT语义；仓库货架/纸箱/叉车无精准类；未做SAM/微调/实例跟踪/on-device顶点语义。**
- 报告：[dense_semantic/REPORT.md](<D:/视觉仓储/xunjing/slam-research/dense_semantic/REPORT.md>)、`INTEGRATION.md`；资产`android_ready/`。

### 4.2 稠密ESDF/占用导航（task-34，host完成；Android路线DEMO）
- 从v4真实dense mesh提取2D高度带占用+EDT ESDF（vs brute精度0.0），clearance-aware A*。
- **真实v4 mesh：相机附近0–6units无几何；最近顶点距相机质心9.8units；相机57格全部unknown（0 free）** → 严格ESDF拒绝相机起点规划；v3 allow_unknown可“到达”但unknown占93–97%、贴障碍（R2 min clearance0.5units，穿未知），**不是安全导航**。
- **R4：仅已观测地面块（27 cells strict passable）** start[53,23]→[45,17]：ESDF可达**10cells/5.5355units/展开20/min clearance1.5/unknown0**；v3同起终点9cells/5.2426units/18expand/min1.5；平滑后均5.0units。
- 合成对照：radius0.5u窄缝不可通行→ESDF绕宽缝15.3211/展开623/min clearance1.0 vs v3走窄缝13.25/54/0.5（+15.6%长度、11.5×展开换2×间距）。
- **Android v5.1**：Dense页新入口「稠密地图路线（内置DEMO·ESDF路径演示）」→SpatialMapActivity加载`dense_nav_spatial_scene.json`；R4 94×81（7,171 unknown/47 free/396 occ）、10cells/5.5355units/clearance1.5；页面明确“仅已观测地面块演示；真实相机起点附近unknown，不能从当前相机位置安全规划；非米制/无重力/静态2D；不读实时相机/不驱动设备”。截图[v51-11](<D:/视觉仓储/视觉仓储_手机采集APK/v5.1.0-abc/preview/v51-11-dense-esdf-route-demo.png>)。**未点击页内规划按钮；不做on-device ESDF/实时导航；无相机起点安全路径。**
- 报告：[dense_nav/REPORT.md](<D:/视觉仓储/xunjing/slam-research/dense_nav/REPORT.md>)、`out/android/README_ANDROID.md`。

## 5. 验证/限制/下一步

**已实测**：A API35/API29 on-device真实重建+自动流程+GLES；B Isaac GT 100帧×双相机+MiDaS/DA+GT/GT重建+MiDaS重建；动态mask EuRoC全序列+Android v5.1真实触发；C语义顶点标注+Android内置DEMO语义/去人；ESDF真实/合成+Android内置DEMO路线；v5.1 verification78/78、旧artifacts未改、无FATAL/OOM；API35 1080×2244主界面快检。
**未测/未完成**：
1. 物理Mi8SE/arm64真机（全部Android结果仅x86_64 AVD；arm64仅构建/签名/ABI/JNI校验）；API29 v5.1、B/C 1080×2244、live Camera2动态/自动重建、on-device删除/停止/重试点击。
2. B：局部BA/滑窗/回环/重定位；完整相机-IMU动态标定/时间对齐/自动米制；多视图深度一致性/法向/平面先验；reset跨段稠密自动分图；DA量化/TFLite上手机。
3. C：多类稠密语义分割/实例跟踪/仓库专属模型微调/SAM；on-device网格语义；实时相机起点稠密ESDF/安全导航（真实v4 mesh近场缺失、93%+unknown）；on-device ESDF/规划按钮/R1/R2未测；动态障碍/3D/机器人控制。
4. A：本机仅保存后批处理（非扫描中增量融合）；mesh碎片/非水密；MiDaS精度不足；APK 132.7MB内存/热真机未知。
5. 结论：**A完整达标；B/C是“可运行组件+host实测+Android内置DEMO集成”，尚未达到产品级全自动稠密SLAM/安全导航。** 下一步优先级：① Mi8SE真机验证/性能热；② 更强SLAM前端（ORB-SLAM3单目/VINS）或BA+回环+重置合图；③ DepthAnything量化/多视图MVS或学习深度微调，提升from~0.93m→可接受(<0.1m AbsRel)才能米制；④ 近场稠密/ray-carving/重力锚定让相机起点可规划；⑤ 仓库数据微调检测/分割。

## 6. API安全/交付校验
- v5.1：`xunjing/android/artifacts/v5.1.0-bc-integration/`（verification78/78、BUILD_INFO、SHA256SUMS、EVIDENCE_INDEX、device-run16图/日志ZIP11,272B/8条、ondevice_replay_on/off、benchmark、scripts）；旧v0.2–v4.1 317/317、v5.0 76/76 SHA未改。
- v5.0：`artifacts/v5.0.0-ondevice-dense/`（verification81/81、23截图、日志ZIP7817B/6条、ondevice_out_api35/api29、host_reference）。
- 相关目录：`dense_ondevice/`、`dense_eval_isaac/`、`dense_semantic/`、`dense_nav/`、`mono_vo/`、`isaac_sim/out/warehouse_smoke_01_depth/`；报告17/16/14/15保留。
- 用户安装：优先v5.1（含A on-device、B动态过滤、C内置DEMO语义/路线）；模型66.8MB首次准备；物理Mi8SE实测仍待用户反馈。

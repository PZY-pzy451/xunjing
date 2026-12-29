# v6.0 推进报告：B（局部BA/重定位/VIO标定/多视图平面先验）与 C（仓库微调语义/on-device语义/近场安全ESDF）

**日期：** 2026-12-29　**最新APK：** v6.0.0/code15（arm64）  
**结论先说（不虚报）：**
- **B仍未达到SLAM级**：局部BA与重定位已真实实现并量化，但BA效果混合（600帧ATE−10~−14%，全序列heavy掉覆盖、light反而ATE+52%）；重定位仅强制丢帧15/27成功、约101ms/次、不支持跨reset；**回环/位姿图/地图持久化未实现**。VINS-Fusion单目惯性在无争用0–120s ATE0.1126m、td-only0–100s ATE0.0685m；在线6DoF外参失败；自研旋转标定误差0.171°/td0.00ms，平移探索性误差5.66cm；Mi8SE无连续同步图像流→td/t不可观。多视图+平面先验把MiDaS TSDF从348.7mm降到265.0mm（@2cm7.9→19.8%），仍远差GT上界5.19mm/97.8%，**不集成Android**。
- **C仍未达到产品级**：已从Isaac合成数据生成真实标注（RL segment/instance）并从零微调UNetSmall：held-out **mIoU0.9385/acc97.88%**、ONNX4.83MB、OpenCV C++0.9358/2T20ms；**v6 APK可真机模拟器on-device 2D分割（首次294ms、缓存50–58ms）**。但训练仅单场景Isaac100帧、无真实仓库/跨场景；**on-device mesh语义着色未做**。近场ray-carving把相机格从0→57/57 free，但**相机起点仍clearance0.113m<0.30m，严格拒绝规划**（悬在托盘/格栅上方）；仅距相机1.615m的已观测安全子区可达（64格/6.2547m/clearance0.3388m/unknown0）；Android v6已装三状态DEMO，**非实时、非on-device ESDF、非安全自动导航**。
- **A阶段on-device稠密重建仍保持**；**物理Mi8SE/arm64真机始终未测**；API35为主要实测环境，v6 API29/1080×2244未复测。

## 1. v6.0.0最终APK（最新推荐）

- **[xunjing-mono-slam-v6.0.0.zip](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/xunjing-mono-slam-v6.0.0.zip>)** — 124,040,504 B；SHA256 `b6c7bc432c0366846eb7a0739b22de6a56394cf6b90704a541e7b9c51516507c`
- 解压后 **[xunjing-mono-slam-v6.0.0.apk](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/xunjing-mono-slam-v6.0.0.apk>)** — 138,139,166 B；SHA256 `557662a34fef56a440ade81598d1d7d43e6a34f4e253c2578fa16dee7e39b434`
- 6.0.0/code15，arm64，同签名覆盖v5.x；较v5.1 +5.47MB；verification **69/69 PASS**；旧artifacts 317/317、v5.0 76/76、v5.1 57/57 SHA未改；原artifacts：`xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/`。
- 报告：[README_V6_SEMANTIC_NEARFIELD.md](<D:/视觉仓储/xunjing/android/README_V6_SEMANTIC_NEARFIELD.md>)
- 指南：[先读_安装与上机验证_v6.0.txt](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/先读_安装与上机验证_v6.0.txt>)

## 2. v6 Android实测（API35 AVD，Android15 x86_64）

### 2.1 C：仓库微调语义 on-device（真正本机推理）
- 新入口「更多→仓库语义识别（Isaac微调）」：`warehouse_unet_small.onnx` 4,832,612B（sha `cad73939…`）→ OpenCV 4.10 DNN CPU JNI → 3张held-out样例085/092/099 → 7类彩色叠加/原图切换/图例/占比/像素数/耗时。
- **首次294.2ms**（加载148.4 + 前处理4.8 + DNN前向127.9 + 后处理13.1）；缓存后 **092 58.0ms / 099 49.6ms**；PSS187,781kB；mean_conf0.897；样例085占比floor22.53%/wall4.24/ceiling18.09/shelf22.47/pallet1.91/carton22.25/other8.51。
- 文案严格：仅Isaac单场景合成100帧、同场景后续帧偏乐观、无真实仓库/跨场景/cam1、非live/非检测实例/不用于导航安全。
- **未做**：on-device mesh语义着色（仅2D页）；不把v4 42,025V overlay套到on-device；真机GT机内打分。
- ![仓库语义on-device](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/preview/v60-02-warehouse-seg-sample085.png>)

### 2.2 C：近场安全ESDF三状态（内置DEMO，SpatialGridView）
- Dense页三入口→`SpatialGridView.setData(scene,scene)`；场景94×89（3,143 unknown / 1,945 free / 3,278 occupied）。
- **安全子区**：S0[35,22]→[93,64]，**64 cells / 6.2547m / min clearance0.3388m / unknown0**；S0距相机1.615m（明确不是相机起点）。
- **相机起点如实拒绝**：clearance **0.113m < 0.30m** → `start_not_passable`, `reached=false`，不画路径；相机悬在托盘/金属格栅上方。
- **v3不安全对比**：32 cells/2.9386m/min clearance0.0799m/**3.12%unknown(1)**，红字UNSAFE仅警示。
- 页面明确：仅已观测安全子区；相机起点不能安全规划；重力/米制GT仅离线锚定非自动米制；静态2D；不读实时相机/不驱动设备。
- 数据冲突已如实注记：scene.note旧数字（6.555/.319等）与实际JSON不一致，页面用JSON current_path（6.2547/.3388、2.9386/.0799/3.12%）。
- ![相机起点拒绝](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/preview/v60-06-nearfield-camera-start-refused.png>)
- ![安全子区路线](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/preview/v60-07-nearfield-safe-subarea.png>)

### 2.3 B：mono_vo 2.0.0 BA/重定位（实验，默认OFF）
- Android已复制2文件+Eigen3/features2d；更多页「局部BA（实验）」「重定位（实验）」默认关。API35 120帧回放A/B，无GT不称精度：
  - 基线flags0：poses113/tracking113/37KF/780pts/2333ms/51.42fps → on-device **24,681V/41,935T/6,136ms** auto-open（=v5.0/5.1基线）。
  - BA light(w16/e4/i3)：**25次/158.7ms**，poses14/obs3463→752pts/2701ms/44.42fps→on-device **23,941V/41,448T/7,444ms**。
  - reloc(orb600/try5/db20/every8)：只建16KFs，**att=0/ok=0**（120帧无LOST，未触发；尝试/成功路径未验证）→780pts/3011ms/39.85fps→24,681V/7,725ms。
  - 3次回放均自动on-device+自动打开3D。
- **限制**：Android无GT/ATE/RPE；reloc触发路径未测；BA×reloc/动态mask未测；无回环/跨reset。

## 3. B1：mono_vo 2.0 SLAM级组件（host实测，task-36）

报告：[REPORT_SLAM_LEVEL.md](<D:/视觉仓储/xunjing/slam-research/mono_vo/REPORT_SLAM_LEVEL.md>)、`results_slam/summary_slam.json`、`docs/ANDROID_V6_SLAM_V2.md`。
- **局部BA（自写GN+Schur，Eigen；窗口固定最老2帧保7DoF gauge；Huber2px；最多4次迭代）**
  - EuRoC600 heavy：TRACKING556→554、resets2→2、**ATE146.9→131.9mm（−10.2%）**、**RPE1s84.1→61.3mm（−27.1%）**、mean_process11.13→24.92ms（+13.8ms/2.24×）；同窗7/8改善，W8 20.4→27.2mm(+33%)变差。
  - EuRoC600 light：ATE126.4mm（−13.9%）、RPE59.3mm（−29.5%）、**mean_process12.29ms（仅+1.16ms）**；但W8 20.4→35.3mm(+73%)变差；整段改善与重置结构有关。
  - 全序列heavy：TRACKING3624→3501（98.4→95.1%，−123帧）、resets3→4、init37→151；ATE1.5466→1.2800m（−17.2%）、rotOA27.6→13.2°、F5长段938.8→522.6mm（−44%）；但RPE1s+2%、F7 71.7→246.9mm/F8 8.3→42.2mm明显变差。
  - 全序列light：保覆盖（3625，98.5%）、开销≈基线；F3/F4改善；**但ATE1.5466→2.3562m（+52%更差）**。
  - **无任何配置在所有窗口稳定赢→BA是实验特性；未达SLAM级。**
- **重定位（ORB1000、关键帧库每6帧/40环、PnP-RANSAC+LM；仅PnP失败LOST路径、同段）**
  - 强制跳帧（skip150 count10，590输入）：无reloc TRACKING540/590=91.5%、resets3、ATE0.1900m、terminal0.1671；有reloc **TRACKING572/590=96.9%、resets1、ATE0.1247m、terminal0.0335m**；**27次尝试/15次成功、均值101ms/次（82–126ms）**，关键帧40；多数inliers10–23。
  - 首次成功点151后152–155又失败→156 reset（未跨缺口）；273–280连续每帧reloc续命；**脆弱**；自然LOST/全序列未测；**跨reset无旧图，不支持**。
- **回环检测/位姿图、地图持久化/多段合并：未实现**。
- Isaac P0 100帧：无BA 64/100、ATE4.2mm、6.33ms；BA64/100、ATE5.6mm（+33%变差）、rotOA0.42→0.14°、RPE12.9mm、9.75ms→**无BA收益**。
- 与参考差距：VINS-Fusion全序列ATE0.252m/RPE1s0.0239m/0.464°；本2.0 best BA全序列1.28m/0.235m/2.20°（ATE~5×、RPE平移~10×）；**未达SLAM级**。旧路径无BA/reloc SHA与1.2一致。

## 4. B2：完整单目惯性VIO + 相机-IMU标定（host，task-37）

报告：[vio_calib/REPORT.md](<D:/视觉仓储/xunjing/slam-research/vio_calib/REPORT.md>)、`results/summary.json`。
- **VINS-Fusion mono+IMU MH01**
  - base固定EuRoC外参/td0：0–60s ATE4.36cm；0–90s 8.83cm；0–120s **ATE0.1126m**、RPE0.1s2.75mm/0.5s11.3mm/1s19.3mm、rotRMSE0.39°；全184s运行在~132s后数值发散（67次numerical unstable，与WSL2vCPU争用/1.5×回放积压吻合；**60.35m/rot179°为发散后无效，不宣称完整VIO成功**）。
  - **td-only（固定外参+estimate_td，前100s，0 unstable）：ATE0.0685m（max0.126）、RPE1s20.3mm/0.54°、td→0.18ms**（末50均值）→最可信clean VIO。
  - 在线R/t/td：失败（~15s发散、t_est−49.3m、R6.77°）→mono+IMU VINS在线6DoF外参不可用（负面结果）。
- **自研相机-IMU标定（ORB-SLAM3 mono轨迹+200Hz陀螺手眼）**：**R_cam_imu误差0.171°、td=0.00ms**、bias(−0.00288,0.02144,0.07812) vs GT(−0.00321,0.02131,0.07840)；自研mono_vo全序列R0.285°/td−1.00ms；oracle0.029°；±10ms自检精确回收±10.00ms。平移杠杆臂 t_cam_imu=(0.0483,−0.0317,0.0448) vs GT(0.0652,−0.0207,−0.0081)，模长误差**5.66cm**（x1.7/y1.1/z5.3cm），GT-body自检3.03cm → **探索性**，z弱可观，生产不可用。
- **Mi8SE**：18张静态照片+主IMU10134行/102.6s/49.4Hz（动态，75%>0.05rad/s，max5.52）；**无连续同步图像流→td与t不可观**；R仅引用既有静态探索0.38°/0.84°。报告给动态采集协议（30fps连续+逐帧SENSOR_TIMESTAMP、IMU100–200Hz、同elapsed时基、90–120s六轴激励、3–5s静止、QC、保存结构）与APK缺口（当前仅50Hz+静图）。
- **Android**：VIO/标定未集成；路线=mono_vo前端+stereo-inertial-iekf ESKF后端；依赖Eigen/OpenCV；VINS/ORB为GPL仅host；原型约28–56人日；**未达到手机端完整VIO/自动米制**。

## 5. B3：多视图深度一致性 + 法向/平面先验（host，task-40）

报告：[dense_refine/REPORT.md](<D:/视觉仓储/xunjing/slam-research/dense_refine/REPORT.md>)、`results/`；**不集成Android**（收益不足以改变v6资产）。
- Isaac GT同定义（100 cam0帧，米制）：
  | 配置 | GT→mesh mean | @2cm覆盖 | Chamfer | 分量 |
  |---|---:|---:|---:|---:|
  | 基线MiDaS+oracle TSDF（task32） | 348.7mm | 7.9% | 463.6mm | 235 |
  | +边缘bilateral | 348.9mm | 7.9% | 463.4mm | — |
  | +多视图一致性(MV)单独 | 339.7mm（−2.6%） | 8.7% | 453.7mm | — |
  | **+MV+bilateral+法向/RANSAC平面吸附** | **265.0mm（−24.0%）** | **19.8%（2.51×）** | **371.0mm（−20.0%）** | 228 |
  | +浮片裁剪 | 266.1mm | 19.8% | 371.6mm | **22**（仅拓扑） |
  | GT-depth上界 | 5.19mm | 97.8% | 16.04mm | — |
- MV覆盖94.8%（min73.2%）；oracle诊断kept |err|0.885m vs rejected1.35m→平滑系统偏差跨帧仍一致、收益小。
- oracle像素过滤（用GT只留|err|≤8cm，10.0%像素）：272.7mm/median50.9/@2cm**42.1%**/Chamfer284.5 → 即使完美过滤也到不了GT上界；**MiDaS深度系统偏差是瓶颈**（对齐后mean|err|0.926m、@2cm仅2.7%）；bilateral无效、MV−2.6%、平面吸附有效但不足。
- EuRoC无GT：MV规则覆盖仅18.6%（6.2–48.5%）、masked mesh24,310V/36,958T（基线42,025/70,735）、boundary10,982/nonmanifold26→**规则不可跨域照搬**；无GT不宣称精度。
- **结论：后处理不足以达到米制精度；需更强深度/真实深度传感器/多视图MVS、域内训练。未集成Android。**

## 6. C1/C2：Isaac仓库标注 + 仓库数据微调分割（task-38/39）

报告：[isaac_semantic/REPORT.md](<D:/视觉仓储/xunjing/slam-research/isaac_semantic/REPORT.md>)、[warehouse_semantic/REPORT.md](<D:/视觉仓储/xunjing/slam-research/warehouse_semantic/REPORT.md>)、`android_ready/`。
- **Isaac P0真实标注（100帧cam0，640×480）**：RL semantic/instance annotator；7类（floor/wall/ceiling/shelf/pallet/carton/other）、131实例（可见107）、9,567个2D框、131个3D AABB；标注99.858%；validation **9/9 PASS**；RL instance 0.473%像素缺口用几何fallback填（类别100%一致）；RL vs几何fallback semantic一致99.92%、instance99.92%；独立几何fallback与RL一致99.986%。数据`data_rl/`为主；`data/`fallback交叉验证。**100帧单场景，无增强/cam1/真实仓库照片**。
- **UNetSmall from scratch**：1,205,399参数/4.82MB；输入RGB320×240；28 epochs CPU283s；train70/val15/test15时序；**test full640×480 mIoU0.9385、acc0.9788**；floor.9861/wall.8468/ceiling.9834/shelf.9458/pallet.8966/carton.9498/other.9608；逐帧0.9379–0.9394（相邻帧高度相似）。
- **ONNX**：4,832,612B，opset13，输入[1,3,240,320]，输出[1,7,240,320]softmax；ORT mIoU0.9372；**OpenCV4.10 C++ mIoU0.9358/acc0.9778**（argmax一致99.08%）；**1T36.1ms/帧(27.7FPS)，2T20.2ms/帧(49.5FPS)，RSS~108MB**。
- **零样本对照**：COCO-320 0检测→mIoU0.0121；OIV7-416 60框→映射shelf45框→mIoU0.0869；微调增益+0.85 mIoU（合成域）。**补充 derived instance**（预测mask连通域框，非检测器）：AP50 0.422（shelf.20/pallet1.00/carton.083/other.405）；不是实例检测mAP，不能宣称检测模型。
- **Android v6**：真机模拟器on-device2D分割见§2.1；**on-device mesh语义着色/投影投票未做**；不能宣称真实仓库泛化。
- 局限：单场景合成100帧+时序split偏乐观；无真实照片/新视角/跨场景；wall最低0.847；单seed；无量化/NCNN；未真机训练/推理（除v6 API35推理）。
- ![微调分割contact sheet](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/preview/warehouse_seg_contact_sheet.jpg>)

## 7. C3：近场ray-carving + 重力锚定安全ESDF（host，task-41）

报告：[dense_nav/REPORT_NEARFIELD.md](<D:/视觉仓储/xunjing/slam-research/dense_nav/REPORT_NEARFIELD.md>)、`out_nearfield/`、`android/README_ANDROID_V6.md`。
- **重力/米制锚定（EuRoC GT仅作离线测量锚定，已标明）**：旧v4相机up先验偏20.63°；真实重力up_vo=(-0.0317,-0.9492,-0.3130)；重力地面RANSAC d=-5.9088、inlier1583faces/40.35 units²（旧245faces/5.95）；相机高度0.647–1.130m（均值0.891）vs GT0.649–1.125（均值0.901）；GT Sim3 **1 VO unit=0.15971m**；仅H_m时s_H=H_m/5.58（0.90m→0.1613，差1%）。
- **ray-carving**：57帧、stride6px、**553,901射线**；floor179,656/band352,889/high2,077/below-ground忽略105,827；障碍端点命中≥8/cell、竖直法向门控；unknown不猜free。93×89（8,366 cells，cell=0.07985m，r=0.30m=3.757cells，band[0.20,2.00]m，ground±0.15m，T=8）。
  - BEFORE：free680/occ1,021/unknown6,665；相机cells free0/57；最大自由块553。
  - AFTER：**free1,945(23.25%)/occ3,278(39.18%)/unknown3,143(37.57%)；相机cells free57/57**；最大自由块1,313。
- **从真实相机起点仍严格不可达（如实拒绝）**：相机cell[32,2] free，但clearance0.113m<0.30m→start_not_passable；原因keyframe_007相机悬在木托盘/工作台+金属格栅上方。r≥0.12m不可起步；r≤0.11m仅18-cell口袋、A* unreachable；最近严格可通行cell距相机1.422m。v3 allow_unknown相机→安全入口S0：32cells/2.9386m/min clearance0.0799m/1unknown(3.12%)/237展开→贴障8cm，**仅不安全对比**。
- **真实安全子区**：comp0 414cells/2.64m²、comp1 211/1.35、comp2 83、comp3 9。**comp0 S0[35,22]（距相机1.615m）→G0[93,64]：ESDF 64cells/6.2547m/smoothed5.9923m/min clearance0.3388m/unknown0/324展开**；v3同起终点59cells/6.0208m/min0.1786m→ESDF+3.9%长度、1.90×间距。**comp1 S1[20,57]→G1[0,67]**：23cells/2.0214m/0.3194m/unknown0；v3 1 unknown。
- 合成窄缝：r0.5u窄缝不可通行→ESDF绕行15.3211/展开623/min clearance1.0 vs v3穿窄缝13.25/54/0.5（+15.6%长度、11.5×展开换2×间距）。
- 参数扫描：r0.30→最大可通行块414；r0.40→170；r0.50→140；T=8；相机free恒57/57但clearance0.113–0.179m仍<0.30。
- **Android v6**：三状态DEMO见§2.2。**未做**：on-device ESDF/规划按钮 clicks/R1/R2/实时相机安全导航；需要更多视角/更低机位/更干净近场才能让相机起点安全；当前仅从已观测安全子区起步。
- ![ray-carving ESDF](<D:/视觉仓储/视觉仓储_手机采集APK/v6.0.0-semantic-nearfield/preview/nearfield_occupancy_esdf.png>)

## 8. 当前状态矩阵（用户要求 vs 实际）

| 要求 | 已有真实结果 | 还差/未达 |
|---|---|---|
| B 局部BA | EuRoC600 ATE−10~−14%、RPE−27~−30%；Android可选OFF实测 | 全序列heavy掉覆盖/light ATE+52%；非稳定SLAM级；仅实验开关 |
| B 回环/位姿图 | **未实现** | 全程缺；无地图持久化/跨reset重定位 |
| B 重定位 | 强制丢帧TRACKING91.5→96.9%、ATE0.190→0.125m、15/27成功~101ms | 脆弱、仅同段/偶发LOST；Android att0/ok0未触发；跨reset不支持 |
| B 完整VIO+标定 | VINS mono+imu 0–120s ATE0.1126m、td-only0–100s 0.0685m；R标定0.171°/td0.00ms；t探索5.66cm | 全184s VIO仅CPU争用下失败未复现；在线外参失败；Mi8SE无动态同步序列→td/t不可观；未上Android；非自动米制 |
| B 多视图/法向平面 | MiDaS TSDF mean348.7→265mm(−24%)、@2cm7.9→19.8%、Chamfer−20% | 仍远差GT上界；EuRoC覆盖率18.6%不可跨域；未集成Android |
| C 仓库微调检测/分割 | Isaac RL标注100帧/7类/131实例/9567框/131AABB；UNet mIoU0.9385/acc97.88%，ONNX4.83MB，C++0.9358；on-device2D分割294ms首次/50–58ms缓存 | 仅单场景合成100帧、偏乐观、无真实仓库/跨场景；无实例头/YOLO-seg；mAP0.422仅补充derived；无真机 |
| C on-device语义 | on-device 2D分割页已实测 | **on-device mesh语义着色/顶点投票未做**；仅2D demo |
| C 近场稠密+重力安全ESDF | ray-carving camera free0→57/57；重力up/地面/scale；安全子区64格6.2547m/clearance0.3388/unknown0；Android三状态DEMO | 相机起点clearance0.113<0.30→严格拒绝；无on-device ESDF/实时相机导航/规划按钮实测；GT仅离线锚定，非自动米制 |
| A on-device稠密 | v5/v6仍工作；24,681V/41,935T；自动流程 | 物理真机未测；本机mesh仍碎片/非水密 |
| Android验证 | API35 v6：on-device语义、三近场场景、BA/reloc开关、日志；verification69/69 | API29 v6、1080×2244 v6、物理Mi8SE/arm64未测；部分按钮未点击 |

## 9. 下一步建议（要达到真正SLAM级/产品级仍需）
1. **前端换成熟SLAM**（ORB-SLAM3 mono-inertial / VINS-Mono/Android移植）：本自研VO+局部BA不足；优先评估GPL/commercial许可与依赖；或直接做VIO(VINS)与闭环。
2. **回环/位姿图/地图持久化/跨reset重定位**：尚未开始，工作量最大；需ORB词袋/关键帧DB、Sim3/位姿图、地图合并；不能宣称SLAM级。
3. **相机-IMU动态标定**：设计并实拍同步视频+高率IMU协议（30fps+150Hz same timebase, 90–120s六轴激励+静止），实现td/t在线/离线估计；当前Mi8SE静态照片+动态IMU不足；完成前只能relative_unit。
4. **深度精度**：MiDaS偏差是米制重建瓶颈；要么多视图MVS/DA V2量化上手机、要么真实深度传感器；后处理最多265mm/@2cm19.8%不够。
5. **仓库分割**：采集真实仓库照片/多样性、实例分割/检测模型微调、跨场景测试、量化上手机；on-device mesh投票语义；不可用单场景Isaac0.938外推真实仓库。
6. **安全导航**：近场ray-carving已可让相机free但被障碍包围；需更多视角/降低机位、完整近场TSDF、重力/米制自动锚定、on-device ESDF；当前只能安全子区演示，不能从实时相机安全导航。
7. **物理Mi8SE全流程实测**、热/内存/长时；所有Android结果仅x86_64 AVD。

**总评：本轮把B/C从“host概念”推进到“有代码、有真实定量、有Android集成实验入口”；A保持完成。但严格按用户“SLAM级/产品级”标准：B的回环/图优化/跨reset/稳定VIO/自动米制未达，C的仓库真实泛化/on-device网格语义/相机起点安全导航未达。不能标称已经SLAM级/产品级。**

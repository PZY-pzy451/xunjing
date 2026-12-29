# 004 v22 统一世界地图（World）设计与交互参考

## 0. 目标
把 v21 的 **mono_maps（稀疏轨迹/点/关键帧/语义对象）+ dense_maps（本机稠密）+ 导航/ESDF + 人员观察 + 用户标注 + 回环结果** 收敛到一个 **World（场景世界）**：一个世界一个 ID、一张地图卡、一张地图页、可切图层、可点选对象/人/位置、可设目标/写备注；旧数据零拷贝兼容并自动迁移索引。

**原则**：用户交互统一在 World 层；物理文件不强行拼成一个 JSON；坐标/尺度/标定版本不符时明确标“层过期/不可用”；人员是动态观察层，不参与导航安全决策。

## 1. 参考项目与交互

- **RTAB-Map**（[rtabmap/rtabmap](https://github.com/introlab/rtabmap)，[API mainpage](https://github.com/introlab/rtabmap/blob/1bebc5396dbd8d9ac2cf3b90d53c22638a2c3ea5/doxygen/mainpage.md)）：一个 database/Graph 管所有传感器与地图数据；节点带局部 occupancy grid，全局 grid 跟优化位姿重算；3D cloud/landmarks/objects 是同一 graph 的多层视图。→ 我们采用：**World 为唯一索引，稀疏/稠密/占据/语义/人员是同一 World 的层**；层变更要标记过期，不把某一层静态拷贝当全部。
- **ORB-SLAM3 Atlas**（[UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)）：多地图容器，一张活动地图 + 非活动地图，关键帧数据库共享，跨地图重定位/合并。→ 我们采用：**一次扫描一个 World，多 World 共存；不把不同扫描硬合成一个全局图**；旧地图自动迁入 World 库、可稍后合并/重定位。
- **Cartographer**（[Submap2D 文档](https://google-cartographer.github.io/cartographer/mapping/submaps.html)，[cartographer-project](https://github.com/cartographer-project/cartographer)）：submap + 概率 occupancy grid；位姿图 + 网格更新。→ 我们的 nav/ESDF 层以 World 的网格/子图形式挂载，不能独立于 World 存在；位姿/尺度变则标过期。
- **Nav2 / RViz**（[navigation2](https://github.com/ros-navigation/navigation2)）：costmap 作为多层（static/obstacle/inflation），RViz 图层可开关；用户用 2D Goal Pose 点选目标，与地图/代价地图同图。→ 我们采用：**图层开关** + **点选即目标/信息卡**；目标与备注进 World 标注层，不直接驱动设备。
- **ARCore hit-test / Anchor**（[ARCore Interaction API](https://developer.android.com/reference/androidx/xr/arcore/Interaction)，[Unity hit-test](https://developers.google.cn/ar/develop/unity-arf/hit-test/developer-guide?hl=en)）：射线命中真实表面后放置可持久化 Anchor。→ 我们采用：地图页点击命中最近的**语义对象/人员轨迹/标注/稀疏点/轨迹位置**→信息卡；没有命中时落为“位置标注/目标”；世界内坐标保存。
- **消费级扫描 UX**（Polycam/Scaniverse/Matterport、Google Maps 地点卡）：一张扫描 = 一个项目，3D/2D/语义/标注是同一项目的视图；点物体先给信息卡，再提供“设为目标/加备注/看最近出现”等动作。→ 我们的统一地图卡+详情页沿用此交互。

## 2. 数据模型（零拷贝适配）
`<external-files>/worlds/<world_id>/`
```
world.json          # schema, id, name, created/updated, layers{sparse,dense,semantics,nav,loop,people,annotations}, source_ids
annotations.json    # 用户目标/备注/位置标注（与 world 绑定，唯一新写数据）
people_tracks.json  # 动态观察层：轨迹点带时间/帧/bbox/score/source；不参与导航
loop.json           # 可选：回环结果摘要（离线DEMO/未来在线）
nav.json            # 可选：安全栅格/ESDF/门控状态（来自世界网格/离线DEMO）
```
- **sparse 层**引用既有 `mono_maps/<mapid>/`（轨迹、map.json 对象/语义、关键帧）；不复制。
- **dense 层**引用 `dense_maps/<entry>`（按 `ondevice_map_<mapid>` / `<mapid>` 匹配，或 `meta.map_id`）；`WorldStore.onDenseRegistered` 在稠密完成后回写 layer 状态。
- **semantics** 来自 map.json `objects`（真实 YOLO 3D 关联对象）；`people` 来自观察记录（person 类）。
- **nav**：v21 流式栅格/离线近场 DEMO 是独立来源；World 层只允许挂 `nav.json`（`available/status/grid_asset/scale/gravity/qc`），**没有就明确显示“不可用”，不伪造路线**。离线 DEMO 作为 `demo_nearfield` World 的 nav 层展示（来源标注 DEMO）。
- **loop**：`LoopClosureActivity` 完成后可保存为 `demo_loop_host600` World（layers.loop，显示 70 loops/cost 等）；真实当前地图回环仍为空，不挂假结果。
- **迁移**：WorldStore 首次 list 时扫描旧 `mono_maps` + `dense_maps`，按 ID 合成 World，写 `world.json`；**旧目录不移动/不改**，旧页面继续可用。`world_id = mapid`（若 mapid 已存在则复用）；builtin dense 合成 `demo_builtin_dense`；近场 DEMO `demo_nearfield`；离线回环 `demo_loop_host600`。
- **过期**：`world.json.layers.<x>.status` = ready/stale/unavailable；dense 与 sparse 用 map_id/关键帧数/保存时间关联；若之后轨迹/尺度改变或关键帧增加，dense 标 `stale` 并提示“重新生成稠密”；不静默复用。

## 3. 页面与交互（Android）
1. **WorldMapActivity（统一地图库，主界面「地图库」入口）**
   - 每卡：名称/时间、层状态 chips：`稀疏 ✓` `稠密 ✓` `语义 N` `人员 N` `标注 N` `导航`/`回环`（不可用/ DEMO/就绪）；不再分别列 mono 与 dense 两张卡。
   - 操作：打开统一地图；新窗口可保留旧 DenseMapActivity/MonoMapLibraryActivity（兼容）。
2. **WorldDetailActivity（一张地图页，2D俯视 + 图层）**
   - 顶部：世界名 + 层状态；按钮：图层（复选/切换）：`轨迹` `稀疏点` `稠密点` `语义物体` `人员轨迹` `标注/目标` `导航层(DEMO/可用)`；`3D视图`（有稠密则开 Dense3DViewActivity）；`最近看到`（人员/物体列表）。
   - **2D 绘制**：自动适配轨迹范围；轨迹线、稀疏点（采样≤4000）、稠密点（PLY采样≤5000，轻量；加载失败不影响其它层）、语义物体（圆/框+类标签）、人员轨迹（按 track 用折线+时间顺序点）、标注（图标/星）、目标（旗标）。
   - **点选**：触摸坐标→世界 XY 反算→按屏幕像素距离找最近 hit：语义对象/人员轨迹点/标注/稀疏点/轨迹点/位置；弹**信息卡**：类型、名称/类别、置信度/命中数、坐标、时间（人员：first/last seen）、关联帧；按钮：**设为导航目标**（保存 `annotations` type=goal，画旗标；只存目标，不绕过安全门控/不驱动设备）、**添加备注**（输入文本保存）；已有目标/备注可看；目标/备注持久化到 world `annotations.json`。
   - **最近看到**：列表显示最近人员 track（ID、首次/最近时间、命中数、最后位置、约距离）与最近语义对象；点条目等同点选信息卡；人员仅观察、**不进导航障碍**。
   - 无稠密/无语义/无人员/无导航时对应层显示“无”；不崩溃。
   - 3D 视图：沿用 Dense3DViewActivity；无稠密则提示“先生成稠密”。
3. **入口**：主界面底部「地图库」→WorldMapActivity；More 顶部加「● 世界地图（图层/标注/人员）」；保留旧地图库/稠密重建入口兼容（旧页面标注“兼容”）。
4. **人员采集（真实路径）**：主扫描 YOLO 检测到 `Person/person` 时记录观察（时间/帧/bbox/score/世界位置 approx；最近邻简单关联 track）；保存地图时写入 World `people_tracks.json`；YOLO 默认 OFF 的 v21 行为保留——需要人员观察时手动开 YOLO；**演示世界**可含明确标注 `source=demo_fixture` 的人员轨迹用于交互验收，不冒充真实检测。

## 4. 验收
- Java/JVM 单测：WorldStore 迁移（旧 mono+dense 配对/无稠密/多地图）、annotations 读写/持久化、people track 关联（合成检测）、hit-test 最近对象/坐标换算、旧数据不改。
- API35 AVD：主界面「地图库」→统一卡（层 chips）；打开世界（真实 v21 回放手写 map：含稀疏/稠密/语义?）；图层次数；点对象/位置→信息卡；设目标/加备注→退出重进仍在；人员层（demo fixture）+ 最近看到+信息卡；loop/nav DEMO world；旧入口可开；截图/UI XML/logcat；无 FATAL/OOM；PSS。
- API29 quick：launch/统一卡/WorldDetail/图层/点选（如时间允许）。
- 旧 artifacts 冻结；v22.0.0/code31 arm64+x86；README/verification/SHA；诚实未测（真机/arm64、真实人员检测、真实在线回环/ESDF 写入）。

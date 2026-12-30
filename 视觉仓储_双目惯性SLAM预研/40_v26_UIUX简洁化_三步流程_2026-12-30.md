# v26 UI/UX 简洁化与流程清晰化：3 步完成一次采集

**日期**：2026-12-30｜**版本**：v26.0.0 / code38｜**基线**：v25.2.0/code37（`54e9eb9`）
**用户要求**：UI/UX 需要简洁易懂，明确流程。

**结论**：主流程统一为 **1 标定 → 2 采集建图 → 3 查看结果** 顶部步骤条（`UiFlow`）；每页一个主动作、下一步直白；技术指标/模型边界/实验工具折叠。API35 AVD 走通：Core 3步→Stream开始前→双传感回放→在线回环4→「保存并生成 3D」→自动稠密→Dense3D（第3步/查看地图结果/语义地图）→地图结果（最新结果大卡+历史）→WorldDetail（摘要/两行图层/3D+语义/折叠实验）→语义地图（短警告+1/2/3流程+大数字摘要/折叠详情）→Charuco（第1步+怎么拍3步）。**仅 UI/文案/布局 + 最新地图排序修复；算法/存储/Intent/偏好 key 未改。** AVD 复测：在线回环 4 loops 仍应用（map_20261230_042854；traj235/kf38；AUTOLOOP skip）、稠密 38/38 V16980 T29115 27623ms；goal gate pass（nearest218.86/r4.85, route min17.55, plan_gate 写入）；home24 语义生成 SEMANTIC_MAP_OK 16980→known15628/unknown1352/objects12/6189ms（EuRoC 域外仅UI链路）。**未测/未重跑**：arm64/Mi8SE、API29、live 相机 UI、Charuco 实际重标定、v26 下 warehouse7 语义（v25 已测）、近点 goal 拒绝 dialog（v25 已测，逻辑未改）、stale/转发 chooser。

## 1. 交付
- `视觉仓储_手机采集APK/v26.0.0-core/`：
  - `xunjing-v26-arm64-v8a.apk` **204,886,788B** sha256 `6e492c67340dc66ae8ddb013098c348ba5f5a1ba9c95e9aaef415fbcfc71bcf6`（仅 arm64；未真机）
  - `xunjing-v26-bench-x86_64.apk` **239,275,327B** sha256 `eb388e0cfade02e3331f7f95a7ac5c70ad58846166833bef0cacb2d0935c6eca`（API35 AVD）
  - `xunjing-v26.0.0-arm64.zip`、README_V26_UIUX.md、verification.json、SHA256SUMS、preview（before/after）、charuco、optional_da_v2
- 代码：新增 `UiFlow.java`；重写/调整 `CoreActivity`、`StreamActivity`、`WorldMapActivity`、`WorldDetailActivity`、`SemanticMapActivity`、`OnDeviceDenseActivity`、`Dense3DViewActivity`、`CharucoCalibActivity`（仅顶部步骤条/折叠说明）、`IkdPlanGate.describe()` 短摘要；build.gradle v26.0.0/code38。
- 文档：`docs/007-v26-uiux.md`；`docs/v26/{core,stream,semantic,world}/README`；证据 `build-logs/v26/{before,after}/`。

## 2. 逐页 before→after
### CoreActivity
before：状态长卡+5平级入口+转发卡；技术档名/timeshift/点数/版本/旧map混首屏；最新地图显示旧 map_fb1（created 12-31 06:00 未来时间抢占）。after：`寻径·3步完成一次采集`+步骤条；三卡：**1 标定**（`可选，建议先做`；`已就绪：K/D+R/td（tbc 未标定）`；`打开标定`）、**2 采集建图**（`开始采集`）、**3 查看结果**（真正最新 `实时VIO回放`+`235轨迹·25关键帧·16,980稠密点·回环已应用`；`打开最新地图`+`语义地图`）；`工具`小按钮：日志诊断/转发日志包/转发最新地图包/兼容单目扫描；`▸ 技术详情`折叠。**最新地图修复**：按 saved_utc_ms→updated→mtime→created 选 latest；`转发最新地图包` 同源；WorldMap 按 sparse.saved_ms 排序。AVD 最新=04:28 回放（042854），旧 map_fb1 退历史。截图 `01-core.png`。
### StreamActivity
before：实时VIO+6平级按钮+路径判定+大号回环开关。after：第2步步骤条；开始前（`开始双传感回放（演示）`主/`开始实时相机采集`次；无空黑框）；采集中（预览+`正在回放…已采集N帧`+`停止`）；优化中（`正在自动优化轨迹…（保存前）`）；可保存（`已自动优化轨迹（4 回环）`+`采集完成！点下面保存并生成 3D`横幅+`保存并生成 3D`主+`重新采集`次）；高级选项（`自动回环优化（推荐）`）、技术详情（fused/路径判定等）、说明与限制折叠；日志 small。保存中/已保存/返回状态保留；保存 guard（ST_START/ST_RUNNING 阻止误保存）。AVD：`02-stream-start.png`、`04-stream-done.png`；回放→LoopOnline 4 loops→保存→`STREAM_SAVE_DENSE map=map_20261230_042854`→`ONLINE_LOOP save_publish`→`AUTOLOOP skip already_applied_online_before_save`→`ONDEVICE done 38/38 V16980 T29115 27623ms`。
### Dense / Dense3D
`OnDeviceDenseActivity` 第2步+步骤条；SUCCESS 显示`查看地图结果`→WorldMap、`语义地图`；autoOpen3D 保留。Dense3D 第3步+步骤条+`查看地图结果`/`语义地图`（`05-stream-after-dense.png` 为Dense3D）。原3D模式/自动旋转保留。
### WorldMapActivity
before：7技术chip+关键帧/点/轨迹/对象/顶点/三角+打开世界；26世界平铺。after：`地图结果`+步骤条；`最新结果`大卡：名称/时间/`稠密✓ 回环✓ 语义—`/`235轨迹·25关键帧·16,980稠密点`/`打开地图`+`语义地图`；`历史记录`紧凑卡（整卡点开；缺稠密显示生成）；旧地图库/旧稠密库/总数/说明→`▸ 兼容与旧库`/`▸ 说明与限制`。AVD `06-worldmap.png` 最新=04:28，历史03:59/03:54/03:20/Isaac/EuRoC。
### WorldDetailActivity
before：长状态+长统一World文案+7技术chip+长稠密行+3大工具按钮+长信息卡。after：第3步步骤条；标题=地图名；一行摘要 `稠密✓·轨迹235·回环已应用`；`▸说明与技术详情`折叠（原长文/entryId/顶点/三角/回环summary/边界）；两行短图层 `轨迹/稀疏/稠密/语义/人员/标注/导航`；主`3D 查看`+次`语义地图`；`重置视图`/`生成稠密`上下文；手动回环后处理/导航DEMO/回环DEMO/演示人员→`▸实验与兼容（回环后处理 / DEMO）`；信息卡默认一句话，选中2-4行+短门控（`目标间隙 ✓ nearest 218.86 / r 4.85 · inside 0` + `直线通道 ✓ 未见阻挡 · min 17.55`），长解释/非A*/非安全→`▸详情与边界`。AVD `07-worlddetail.png`；goal pass 实测 `16-worlddetail-goal-result.png`：设目标 position(1.61,359.64) nearest218.8567/r4.8457/inside0/2.43ms →通过；route 14点 min17.5523→未见阻挡；`plan_gate` 持久化；`WORLD_GOAL_SET plan_gate_attached=true route_blocked=false`。**v26未重跑近点拒绝**（v25已测；逻辑/数值/写入未改，仅describe/dialog文案短）。
### SemanticMapActivity
before：大段模型/域/mIoU+统计/unknown/参数/时间文字淹没主按钮。after：标题+步骤条+一句；amber 短警告 `⚠ 实验模型·家居 mIoU 0.16（中低）｜仓库仅合成域｜3D 无 GT` + `▸说明与限制`（完整原文可展开）；`1 选择地图`（可读摘要+`切换 N/24 ›`）→`2 选择模型` chip `家居（实验）`/`仓库（合成）`（自动推荐保留）→ 主`生成语义地图`（`生成中…N%`）；空态`选地图→选模型→生成`；生成后大数字`12 个物体`+`15,628/16,980 个3D点已标注（92.0%）·6.18秒`+紧凑类图例+模式`语义点/对象框/原图`+`重新生成`/`删除语义层`；物体列表/点选保留；参数/unknown原因/生成时间/模型全名/类别明细→`▸技术详情`。AVD `09-semantic-open.png`（旧map_fb1 home24结果10物体/87.9%/6.64s）、`11-semantic-result.png`（切032013生成home24：`SEMANTIC_MAP_OK candidates=16980 known=15628 unknown=1352 objects=12 views=38 ms=6189`；EuRoC域外，仅UI链路，非精度）。**v26未重跑warehouse7**（v25已测43物体/96.92%）。
### CharucoCalibActivity
第1步步骤条；`怎么拍（3步）`主区（电脑全屏ChArUco→距屏40–80cm/≥30帧→开始标定，之后自动读取）；长「它做什么/不做什么」+不估t/通过条件→`▸说明与边界`；标定板/相机区保留。AVD `19-charuco.png`；**未实际重标定**。

## 3. 未测 / 边界
- arm64/Mi8SE、API29 未运行；APK 大小 204.9MB/239.3MB。
- 仅 UI/排序改动；语义/回环/ikd/稠密算法/文件格式未改。v26 未重跑 warehouse7 语义、近点 goal 拒绝 dialog、stale 旧稠密确认、转发 chooser；v25 证据仍有效但非 v26 重测；`route.blocked=true` 仍未触发。
- 诚实边界仅折叠不删：home24 mIoU0.1623 中低/实验；warehouse7 合成域；3D 无GT；unknown/background 非空/非可通行；非导航安全；回环非实时引擎内闭环（回放结束保存前会话内）；v26 AVD home24 on EuRoC 12 objects 是域外结果。
- 折叠后首屏仍可压：Charuco 路径较长、WorldDetail 两行图层占高；小屏/大字体真机未看；live 相机 UI 未测。
- `map_fb1` 的 created 未来时间未改数据；仅排序/最新选择纠正。

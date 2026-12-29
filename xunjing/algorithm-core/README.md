# 寻径算法内核｜algorithm-core v0.1.0

**定位：** 寻径项目的第一优先级交付物。先完成可独立编译、可测试、可复现的纯 Kotlin 算法内核，再让后端/Android 接入。**未完成算法门（Gate A）前，不开始 App 业务页面堆砌。**

- 包名：`com.xunjing.algorithm`
- 语言/运行：Kotlin 2.1.0 / JVM 21（纯 JVM、无 Android/GMS/第三方库依赖）
- 源码：`src/main/kotlin/com/xunjing/algorithm/`
- 自动化测试：`src/test/kotlin/com/xunjing/algorithm/AlgorithmCoreTest.kt`（可执行 main，85 条断言）
- 可运行证据：`build/algorithm-core-tests.jar`（含 Kotlin runtime）
- 2026-12-27 首次验证输出：`ALGORITHM_CORE_TESTS_PASSED=85`

## 五个核心模块（v0.1 已实现并通过测试）

| 模块 | 优先级/归属 | 职责与不变量 |
|---|---|---|
| **RoutePlanner** | 算法核心·服务端权威 | 输入locations与拣货单行；校验未知/停用/空码/qty>0；同货位多行合并qty、SKU/名称去重保序、保留sourceLineNos；area字典序↑→aisle数值↑→每区按通道位置蛇形shelf（偶升奇降）→level↑→code tie-break；输出seq连续、稳定可复现的TaskStop快照。空清单/错误返回全部RowError。 |
| **DirectionPhraser** | 展示算法·Android/测试共用 | 仅依据相邻站点area/aisle/shelf/level变化给方向：首站入口、同通道向前/往回、同架取层、换通道、换区；返回当前站文案与下一站摘要；**不声称米数/左右转/定位**。 |
| **SchematicLayout** | 2D布局算法·Android/测试共用 | 输入有序stops、各站StopStatus与可选currentSeq；输出区域/通道/货架/层逻辑坐标与四态（CONFIRMED/SKIPPED/CURRENT/FUTURE）；区域从左到右不重叠；偶序通道向下、奇序通道向上形成蛇形；非实测坐标，只做缩放绘制依据。 |
| **TaskStateMachine** | 规则核心·服务端权威/离线同规则投影 | 纯函数apply(state,event)->Applied/Duplicate/Rejected。只允许assignee；7类事件；READY→IN_PROGRESS⇄PAUSED→COMPLETED/ABANDONED；当前最早PENDING站才可确认/跳过/上报；ISSUE只追加不推进；最后站确认或跳过→COMPLETED；ABANDONED需reason；重复eventId返回Duplicate不改version；拒绝不改变任何状态。 |
| **SyncPolicy** | 离线可靠性算法·Android | `recoverInterrupted`: SENDING→PENDING重启重发；`nextToSend`: 仅本地seq最小PENDING；`backoffSeconds`: 0/1/2/4/8/16/32/60/60…上限60s；`classify`: 2xx成功、401重登、408/429/5xx/超时重试、其他4xx永久失败。至少一次投递+服务端eventId幂等→效果恰好一次。 |

> 分层：算法内核把所有规则集中成无 I/O 的纯函数/数据。服务端是 canonical 权威；Android只消费同一版本内核做展示与本地乐观投影，不能自己另写一套规则。持久化（Room/SQLite）、认证、HTTP、Compose由后续集成日完成。

## 运行测试（已在本机完成）

本轮使用官方独立 Kotlin 编译器 2.1.0 + 已安装 JDK21；编译器为临时构建工具，不进入交付依赖。若环境已有 `kotlinc`：

```bash
kotlinc algorithm-core/src/main/kotlin algorithm-core/src/test/kotlin -include-runtime -d algorithm-core/build/algorithm-core-tests.jar
java -Dfile.encoding=UTF-8 -jar algorithm-core/build/algorithm-core-tests.jar
# ALGORITHM_CORE_TESTS_PASSED=85
```

## v0.1 验收结果（已通过）

- 路线：蛇形黄金顺序 `[A-03-02,A-03-05,A-04-06,A-04-02,B-01-01]`；同货位2+4合并为6；SKU/名称去重保序；原行号保留；输入行顺序不影响输出；未知/停用/0/-2逐行报错；空清单拒绝；nextStop边界正确。
- 方向：首站/同通道增大向前/减小往回/换通道/换区/同架不同层六种文案；不出现米、左转、右转；末站无下一站。
- 2D：每站一节点；四态正确；当前=最早PENDING；区域顺序/通道x递增/y蛇形回走；逻辑宽高>0；空列表安全；重复构建结果一致。
- 状态机：开始/暂停/继续/确认/跳过/问题/放弃；非本人FORBIDDEN；非当前站STOP_NOT_CURRENT；暂停不可确认；ISSUE不改任务/站点；重复不增版本；最后站完成/跳过完成；终态拒绝；放弃需原因；拒绝状态完全不变；method=SCAN保留；版本递增。
- 同步：SENDING恢复PENDING、SENT不变；按seq选最小；退避与HTTP分类全表；null网络异常按重试。

## 下一步（仍是算法先行，未到App）

1. **补算法规格/边界**：货位主数据校验器（重复code、非法正整数、长度、限制）、CSV行映射到PickLine的适配层（服务端Apache Commons CSV负责，不进纯内核）、Text规范化与异常输入。
2. **性质测试/模糊测试**：随机生成合法locations/清单，验证任意排列稳定性、合并守恒（输入qty总和=输出qty总和、sourceLineNos恰好分区）、seq连续性、状态机终态与幂等不变量；性能基准（≥2000货位、≥500站）。
3. **事件重放夹具**：把一串离线事件从READY投放到COMPLETED，重发/插入重复/非法事件，验证canonical JSON稳定；与后端SQLite事务集成测试。
4. **只有Gate A通过（全部算法黄金/性质/故障用例绿、API冻结）后，才进入Ktor包装与Android UI。**

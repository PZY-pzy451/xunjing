package com.xunjing.algorithm

import java.math.BigDecimal

private var passed = 0
private fun expect(cond: Boolean, msg: String) { if (!cond) throw AssertionError(msg); passed++ }
private fun <T> eq(actual: T, expected: T, msg: String) { if (actual != expected) throw AssertionError("$msg: expected=$expected actual=$actual"); passed++ }
private fun dec(s: String) = BigDecimal(s)

fun main() {
    routePlanner()
    direction()
    schematic()
    stateMachine()
    syncPolicy()
    println("ALGORITHM_CORE_TESTS_PASSED=$passed")
}

private fun fixtureLocations() = listOf(
    Location("A-03-02", "A区", 3, 2, 1, "A区3通道2架1层"),
    Location("A-03-05", "A区", 3, 5, 1, "A区3通道5架1层"),
    Location("A-04-06", "A区", 4, 6, 2, "A区4通道6架2层"),
    Location("A-04-02", "A区", 4, 2, 1, "A区4通道2架1层"),
    Location("B-01-01", "B区", 1, 1, 1, "B区1通道1架1层"),
    Location("Z-STOP", "Z区", 9, 9, 9, active = false),
)

private fun line(no: Int, code: String, qty: String, sku: String = "", name: String = "") = PickLine(no, code, dec(qty), sku, name)

private fun fixtureStops(): List<TaskStop> {
    val result = RoutePlanner.plan(fixtureLocations(), listOf(
        line(1, "A-04-06", "2", "S1", "盒装抽纸"),
        line(2, "A-03-05", "1", "S5", "厨房纸"),
        line(3, "A-04-02", "3", "S3", "湿巾"),
        line(4, "A-03-02", "2", "S2", "垃圾袋"),
        line(5, "A-03-02", "4", "S4", "保鲜袋"),
        line(6, "B-01-01", "1", "S6", "抹布"),
    ))
    return (result as RouteResult.Success).stops
}

private fun routePlanner() {
    val stops = fixtureStops()
    eq(stops.map { it.locationCode }, listOf("A-03-02", "A-03-05", "A-04-06", "A-04-02", "B-01-01"), "蛇形黄金顺序")
    eq(stops.map { it.seq }, listOf(1, 2, 3, 4, 5), "seq 应从1连续")
    val merged = stops[0]
    eq(merged.requestedQty.compareTo(dec("6")), 0, "同货位数量求和 2+4")
    eq(merged.sourceLineNos, listOf(4, 5), "保留原行号")
    eq(merged.skus, listOf("S2", "S4"), "SKU去重保序")
    eq(merged.names, listOf("垃圾袋", "保鲜袋"), "名称去重保序")
    eq(stops[2].level, 2, "level 快照")
    eq(stops.map { it.requestedQty }, listOf(dec("6"), dec("1"), dec("2"), dec("3"), dec("1")), "合并数量")
    // 确定性：打乱输入行顺序（行号保留）仍得到相同货位顺序
    val lines = listOf(line(1,"B-01-01","1"), line(2,"A-04-02","3"), line(3,"A-03-05","1"), line(4,"A-04-06","2"), line(5,"A-03-02","6"))
    val again = RoutePlanner.plan(fixtureLocations(), lines) as RouteResult.Success
    eq(again.stops.map { it.locationCode }, stops.map { it.locationCode }, "输入行序不影响路线")
    eq(RoutePlanner.nextStop(stops, 1)?.locationCode, "A-03-05", "nextStop")
    eq(RoutePlanner.nextStop(stops, 5), null, "末站没有下一站")
    // 校验与错误定位
    val bad = RoutePlanner.plan(fixtureLocations(), listOf(
        line(1, "NO-SUCH", "1"), line(2, "Z-STOP", "1"), line(3, "A-03-02", "0"), line(4, "A-03-02", "-2"), line(5, "A-03-05", "1"),
    ))
    val errs = (bad as RouteResult.Failure).errors
    eq(errs.map { it.row }, listOf(1, 2, 3, 4), "错误行号排序")
    expect(errs[0].message.contains("未知货位"), "未知货位错误")
    expect(errs[1].message.contains("停用"), "停用货位错误")
    expect(errs.all { it.column == "location_code" || it.column == "qty" }, "错误定位到列")
    expect(RoutePlanner.plan(fixtureLocations(), emptyList()) is RouteResult.Failure, "空清单被拒绝")
}

private fun direction() {
    val s = fixtureStops()
    expect(DirectionPhraser.phrase(s[0], null).startsWith("从入口出发"), "首站入口提示")
    expect(DirectionPhraser.phrase(s[1], s[0]).contains("向前"), "同通道货架号增大→向前")
    expect(DirectionPhraser.phrase(s[2], s[1]).contains("前往4号通道"), "换通道")
    expect(DirectionPhraser.phrase(s[3], s[2]).contains("往回"), "同通道货架号减小→往回")
    expect(DirectionPhraser.phrase(s[4], s[3]).contains("前往B区"), "换区")
    expect(DirectionPhraser.phrase(s[1].copy(level = 2), s[1]).contains("同一货架"), "同架不同层")
    val text = DirectionPhraser.phrase(s[1], s[0])
    expect(!text.contains("米") && !text.contains("左转") && !text.contains("右转"), "不声称测距/真实转向")
    val (how, next) = DirectionPhraser.currentGuidance(s, 2)
    expect(how.contains("向前"), "当前方向")
    expect(next != null && next.contains("下一站 3/5"), "下一站摘要")
    expect(DirectionPhraser.currentGuidance(s, 1).first.startsWith("从入口出发"), "第一站方向")
    eq(DirectionPhraser.currentGuidance(s, 5).second, null, "末站下一站为空")
}

private fun schematic() {
    val s = fixtureStops()
    val states = mapOf(1 to StopStatus.CONFIRMED, 2 to StopStatus.SKIPPED)
    val model = SchematicLayout.build(s, states)
    eq(model.currentSeq, 3, "当前站=最早 PENDING")
    eq(model.nodes.size, 5, "每站一个节点")
    eq(model.nodes.first { it.seq == 1 }.state, StopVisual.CONFIRMED, "完成态")
    eq(model.nodes.first { it.seq == 2 }.state, StopVisual.SKIPPED, "跳过态")
    eq(model.nodes.first { it.seq == 3 }.state, StopVisual.CURRENT, "当前高亮")
    eq(model.nodes.first { it.seq == 4 }.state, StopVisual.FUTURE, "未来态")
    eq(model.areas.map { it.name }, listOf("A区", "B区"), "区顺序")
    eq(model.areas[0].nodes.size, 4, "A区节点数")
    eq(model.areas[0].aisles, listOf(3, 4), "通道排序")
    expect(model.nodes.first { it.aisle == 4 }.x > model.nodes.first { it.aisle == 3 }.x, "通道按x递增")
    expect(model.areas[1].startX > model.areas[0].startX, "区域间不重叠")
    expect(model.nodes.first { it.seq == 4 }.y < model.nodes.first { it.seq == 3 }.y, "蛇形回走时y下降")
    expect(model.width > 0 && model.height > 0, "逻辑宽高")
    val empty = SchematicLayout.build(emptyList())
    eq(empty.nodes.size, 0, "空布局")
    eq(SchematicLayout.build(s, states).nodes, model.nodes, "确定性布局")
}

private fun initialTask() = TaskState(
    taskId = "task-1", assigneeId = "picker-1",
    stops = listOf(TaskStopState("s1", 1, "A-01-01"), TaskStopState("s2", 2, "A-01-02")),
)
private fun ev(id: String, type: EventType, actor: String = "picker-1", stop: String? = null, at: String = "2027-01-19T08:00:00Z") =
    TaskEvent(id, type, actor, stopId = stop, occurredAt = at)

private fun stateMachine() {
    val s0 = initialTask()
    val r1 = TaskStateMachine.apply(s0, ev("e1", EventType.TASK_STARTED)) as ApplyResult.Applied
    eq(r1.state.status, TaskStatus.IN_PROGRESS, "STARTED")
    eq(r1.state.version, 1L, "version+1")
    expect(r1.state.startedAt != null, "startedAt")
    val dup = TaskStateMachine.apply(r1.state, ev("e1", EventType.TASK_STARTED)) as ApplyResult.Duplicate
    eq(dup.state.version, 1L, "幂等不增版本")
    val forbidden = TaskStateMachine.apply(r1.state, ev("bad", EventType.TASK_PAUSED, actor = "picker-2")) as ApplyResult.Rejected
    eq(forbidden.code, "FORBIDDEN", "非本人拒绝")
    eq(forbidden.state, r1.state, "拒绝不改状态")
    val wrongStop = TaskStateMachine.apply(r1.state, ev("e2", EventType.STOP_CONFIRMED, stop = "s2").copy(method = ConfirmMethod.MANUAL)) as ApplyResult.Rejected
    eq(wrongStop.code, "STOP_NOT_CURRENT", "不能越过当前站")
    val paused = TaskStateMachine.apply(r1.state, ev("e3", EventType.TASK_PAUSED)) as ApplyResult.Applied
    eq(paused.state.status, TaskStatus.PAUSED, "暂停")
    val confirmPaused = TaskStateMachine.apply(paused.state, ev("e4", EventType.STOP_CONFIRMED, stop = "s1").copy(method = ConfirmMethod.MANUAL)) as ApplyResult.Rejected
    eq(confirmPaused.code, "INVALID_TRANSITION", "暂停不可确认")
    val resumed = TaskStateMachine.apply(paused.state, ev("e5", EventType.TASK_RESUMED)) as ApplyResult.Applied
    eq(resumed.state.status, TaskStatus.IN_PROGRESS, "继续")
    val issue = TaskStateMachine.apply(resumed.state, ev("e6", EventType.ISSUE_REPORTED, stop = "s1").copy(issueCategory = IssueCategory.WRONG_GOODS, note = "条码不一致")) as ApplyResult.Applied
    eq(issue.state.status, TaskStatus.IN_PROGRESS, "ISSUE不改变任务状态")
    eq(issue.state.currentStop?.id, "s1", "ISSUE不推进站点")
    eq(issue.state.issues.size, 1, "ISSUE落记录")
    eq(issue.state.stops[0].status, StopStatus.PENDING, "站点仍PENDING")
    val confirm = TaskStateMachine.apply(issue.state, ev("e7", EventType.STOP_CONFIRMED, stop = "s1").copy(method = ConfirmMethod.SCAN)) as ApplyResult.Applied
    eq(confirm.state.stops[0].status, StopStatus.CONFIRMED, "确认")
    eq(confirm.state.stops[0].method, ConfirmMethod.SCAN, "method保留")
    eq(confirm.state.currentStop?.id, "s2", "推进到s2")
    eq(confirm.state.status, TaskStatus.IN_PROGRESS, "尚有站未完成")
    eq(confirm.state.version, 5L, "版本=5")
    val dupConfirm = TaskStateMachine.apply(confirm.state, ev("e7", EventType.TASK_PAUSED)) as ApplyResult.Duplicate
    eq(dupConfirm.state.version, 5L, "重复事件不再应用")
    val skipNoReason = TaskStateMachine.apply(confirm.state, ev("e8", EventType.STOP_SKIPPED, stop = "s2")) as ApplyResult.Rejected
    eq(skipNoReason.code, "VALIDATION_ERROR", "跳过必须原因")
    val skip = TaskStateMachine.apply(confirm.state, ev("e9", EventType.STOP_SKIPPED, stop = "s2").copy(skipReason = SkipReason.NOT_FOUND, note = "被移动")) as ApplyResult.Applied
    eq(skip.state.status, TaskStatus.COMPLETED, "最后一站跳过也完成")
    eq(skip.state.skippedCount, 1, "跳过计数")
    eq(skip.state.completedAt, "2027-01-19T08:00:00Z", "completedAt")
    val terminal = TaskStateMachine.apply(skip.state, ev("e10", EventType.TASK_PAUSED)) as ApplyResult.Rejected
    eq(terminal.code, "TASK_TERMINAL", "终态拒绝")
    // 暂停后放弃必须带原因
    val p2 = TaskStateMachine.apply(r1.state, ev("p3", EventType.TASK_PAUSED)) as ApplyResult.Applied
    val noReason = TaskStateMachine.apply(p2.state, ev("ab1", EventType.TASK_ABANDONED)) as ApplyResult.Rejected
    eq(noReason.code, "VALIDATION_ERROR", "放弃需原因")
    val ab = TaskStateMachine.apply(p2.state, ev("ab2", EventType.TASK_ABANDONED).copy(reason = "临时工单取消")) as ApplyResult.Applied
    eq(ab.state.status, TaskStatus.ABANDONED, "暂停可放弃")
    eq(ab.state.abandonedReason, "临时工单取消", "保留放弃原因")
}

private fun syncPolicy() {
    val events = listOf(QueuedEvent(1, "a", PendingStatus.SENT), QueuedEvent(3, "c", PendingStatus.PENDING), QueuedEvent(4, "d", PendingStatus.SENDING), QueuedEvent(2, "b", PendingStatus.PENDING))
    eq(SyncPolicy.nextToSend(events)?.localSeq, 2L, "按seq升序下一条")
    val recovered = SyncPolicy.recoverInterrupted(events)
    expect(recovered.first { it.localSeq == 4L }.status == PendingStatus.PENDING, "SENDING恢复为PENDING")
    eq(recovered.first { it.localSeq == 1L }.status, PendingStatus.SENT, "SENT不变")
    eq(listOf(0,1,2,3,4,5,6,7,8,12).map { SyncPolicy.backoffSeconds(it) }, listOf(0,1,2,4,8,16,32,60,60,60), "退避上限60")
    eq(SyncPolicy.classify(null), SyncOutcome.RETRY, "网络异常重试")
    eq(SyncPolicy.classify(200), SyncOutcome.SUCCESS, "200成功")
    eq(SyncPolicy.classify(204), SyncOutcome.SUCCESS, "204成功")
    eq(SyncPolicy.classify(401), SyncOutcome.REAUTH, "401重登")
    eq(SyncPolicy.classify(408), SyncOutcome.RETRY, "408重试")
    eq(SyncPolicy.classify(429), SyncOutcome.RETRY, "429重试")
    eq(SyncPolicy.classify(500), SyncOutcome.RETRY, "500重试")
    eq(SyncPolicy.classify(503), SyncOutcome.RETRY, "503重试")
    eq(SyncPolicy.classify(422), SyncOutcome.PERMANENT_FAILURE, "422永久拒绝")
    eq(SyncPolicy.classify(403), SyncOutcome.PERMANENT_FAILURE, "403永久拒绝")
    eq(SyncPolicy.classify(404), SyncOutcome.PERMANENT_FAILURE, "404永久拒绝")
}

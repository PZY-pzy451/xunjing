package com.xunjing.algorithm

enum class TaskStatus { READY, IN_PROGRESS, PAUSED, COMPLETED, ABANDONED }
enum class StopStatus { PENDING, CONFIRMED, SKIPPED }
enum class ConfirmMethod { MANUAL, SCAN }
enum class SkipReason(val label: String) { NOT_FOUND("找不到"), WRONG_GOODS("货不对"), WRONG_PATH("路径不对"), OTHER("其他") }
enum class IssueCategory(val label: String) { NOT_FOUND("找不到"), WRONG_GOODS("货不对"), WRONG_PATH("路径不对"), OTHER("其他") }
enum class EventType { TASK_STARTED, STOP_CONFIRMED, STOP_SKIPPED, ISSUE_REPORTED, TASK_PAUSED, TASK_RESUMED, TASK_ABANDONED }

data class TaskStopState(
    val id: String,
    val seq: Int,
    val locationCode: String,
    val status: StopStatus = StopStatus.PENDING,
    val confirmedAt: String? = null,
    val method: ConfirmMethod? = null,
    val skipReason: SkipReason? = null,
    val note: String? = null,
)

data class RecordedIssue(
    val eventId: String,
    val stopId: String,
    val category: IssueCategory,
    val note: String?,
    val occurredAt: String?,
)

data class TaskState(
    val taskId: String,
    val assigneeId: String,
    val status: TaskStatus = TaskStatus.READY,
    val stops: List<TaskStopState>,
    val issues: List<RecordedIssue> = emptyList(),
    val version: Long = 0,
    val processedEventIds: Set<String> = emptySet(),
    val startedAt: String? = null,
    val completedAt: String? = null,
    val abandonedReason: String? = null,
) {
    val currentStop: TaskStopState? get() = stops.firstOrNull { it.status == StopStatus.PENDING }
    val confirmedCount: Int get() = stops.count { it.status == StopStatus.CONFIRMED }
    val skippedCount: Int get() = stops.count { it.status == StopStatus.SKIPPED }
}

data class TaskEvent(
    val eventId: String,
    val type: EventType,
    val actorId: String,
    val stopId: String? = null,
    val occurredAt: String? = null,
    val method: ConfirmMethod? = null,
    val skipReason: SkipReason? = null,
    val issueCategory: IssueCategory? = null,
    val reason: String? = null,
    val note: String? = null,
)

sealed interface ApplyResult {
    val state: TaskState
    data class Applied(override val state: TaskState) : ApplyResult
    data class Duplicate(override val state: TaskState) : ApplyResult
    data class Rejected(override val state: TaskState, val code: String, val message: String) : ApplyResult
}

/**
 * 纯内存状态机：仅被指派 picker 可写；同 eventId 精确幂等；
 * 新事件版本+1；拒绝事件不改变任何状态；ISSUE 不推进站点。
 * 持久层的 event_id 主键 + 单事务只负责原子落盘，规则集中于此。
 */
object TaskStateMachine {
    fun apply(state: TaskState, event: TaskEvent): ApplyResult {
        if (event.eventId.isBlank()) return reject(state, "VALIDATION_ERROR", "eventId 不能为空")
        if (event.eventId in state.processedEventIds) return ApplyResult.Duplicate(state)
        if (event.actorId != state.assigneeId) return reject(state, "FORBIDDEN", "只有被指派的拣货员可以提交事件")
        if (state.status == TaskStatus.COMPLETED || state.status == TaskStatus.ABANDONED) return reject(state, "TASK_TERMINAL", "任务已终结，拒绝后续事件")
        var next = state
        when (event.type) {
            EventType.TASK_STARTED -> {
                if (state.status != TaskStatus.READY) return invalid(state, "只有 READY 可以 TASK_STARTED")
                next = state.copy(status = TaskStatus.IN_PROGRESS, startedAt = event.occurredAt)
            }
            EventType.TASK_PAUSED -> {
                if (state.status != TaskStatus.IN_PROGRESS) return invalid(state, "只有 IN_PROGRESS 可以暂停")
                next = state.copy(status = TaskStatus.PAUSED)
            }
            EventType.TASK_RESUMED -> {
                if (state.status != TaskStatus.PAUSED) return invalid(state, "只有 PAUSED 可以继续")
                next = state.copy(status = TaskStatus.IN_PROGRESS)
            }
            EventType.TASK_ABANDONED -> {
                if (state.status != TaskStatus.IN_PROGRESS && state.status != TaskStatus.PAUSED) return invalid(state, "只有进行中或暂停任务可以放弃")
                if (event.reason.isNullOrBlank()) return reject(state, "VALIDATION_ERROR", "放弃任务必须填写 reason")
                next = state.copy(status = TaskStatus.ABANDONED, abandonedReason = event.reason.trim())
            }
            EventType.ISSUE_REPORTED -> {
                if (state.status != TaskStatus.IN_PROGRESS) return invalid(state, "只有 IN_PROGRESS 可以上报问题")
                val current = state.currentStop ?: return reject(state, "NO_PENDING_STOP", "没有待处理站点")
                if (event.stopId != current.id) return reject(state, "STOP_NOT_CURRENT", "只能对当前 PENDING 站上报问题")
                val category = event.issueCategory ?: return reject(state, "VALIDATION_ERROR", "问题上报必须填写 category")
                next = state.copy(issues = state.issues + RecordedIssue(event.eventId, current.id, category, event.note?.trim()?.takeIf { it.isNotEmpty() }, event.occurredAt))
            }
            EventType.STOP_CONFIRMED, EventType.STOP_SKIPPED -> {
                if (state.status != TaskStatus.IN_PROGRESS) return invalid(state, "只有 IN_PROGRESS 可以处理站点")
                val current = state.currentStop ?: return reject(state, "NO_PENDING_STOP", "没有待处理站点")
                if (event.stopId != current.id) return reject(state, "STOP_NOT_CURRENT", "只能处理当前最早的 PENDING 站")
                val updated = if (event.type == EventType.STOP_CONFIRMED) {
                    val method = event.method ?: return reject(state, "VALIDATION_ERROR", "确认必须带 method")
                    current.copy(status = StopStatus.CONFIRMED, confirmedAt = event.occurredAt, method = method)
                } else {
                    val reason = event.skipReason ?: return reject(state, "VALIDATION_ERROR", "跳过必须选择原因")
                    current.copy(status = StopStatus.SKIPPED, confirmedAt = event.occurredAt, skipReason = reason, note = event.note?.trim()?.takeIf { it.isNotEmpty() })
                }
                val stops = state.stops.map { if (it.id == current.id) updated else it }
                val complete = stops.none { it.status == StopStatus.PENDING }
                next = state.copy(stops = stops, status = if (complete) TaskStatus.COMPLETED else state.status, completedAt = if (complete) event.occurredAt else null)
            }
        }
        next = next.copy(version = state.version + 1, processedEventIds = state.processedEventIds + event.eventId)
        return ApplyResult.Applied(next)
    }

    private fun reject(state: TaskState, code: String, msg: String): ApplyResult.Rejected = ApplyResult.Rejected(state, code, msg)
    private fun invalid(state: TaskState, msg: String): ApplyResult.Rejected = reject(state, "INVALID_TRANSITION", msg)
}

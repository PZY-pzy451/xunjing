package com.xunjing.algorithm

enum class PendingStatus { PENDING, SENDING, SENT, FAILED }
data class QueuedEvent(val localSeq: Long, val eventId: String, val status: PendingStatus)
enum class SyncOutcome { SUCCESS, RETRY, REAUTH, PERMANENT_FAILURE }

/**
 * 离线同步队列的确定性核心规则；Room 实现只需按此驱动。
 * 至少一次投递由“发送前落盘、SENDING 可恢复重发”保证；
 * 恰好一次效果由服务端 eventId 幂等保证，本类不假装网络是 exactly-once。
 */
object SyncPolicy {
    /** 进程重启：已发送未确认的 SENDING 回到 PENDING，重新投递。 */
    fun recoverInterrupted(events: List<QueuedEvent>): List<QueuedEvent> =
        events.map { if (it.status == PendingStatus.SENDING) it.copy(status = PendingStatus.PENDING) else it }

    /** 下一次只发本地 seq 最小的 PENDING，严格串行。 */
    fun nextToSend(events: List<QueuedEvent>): QueuedEvent? =
        events.asSequence().filter { it.status == PendingStatus.PENDING }.minByOrNull { it.localSeq }

    /** null 表示网络异常/超时；1s/2s/4s/…/60s 上限；不做随机抖动以便测试确定性。 */
    fun backoffSeconds(failures: Int): Int {
        if (failures <= 0) return 0
        val exp = failures - 1
        return if (exp >= 6) 60 else 1 shl exp
    }

    fun classify(httpStatus: Int?): SyncOutcome = when {
        httpStatus == null -> SyncOutcome.RETRY
        httpStatus in 200..299 -> SyncOutcome.SUCCESS
        httpStatus == 401 -> SyncOutcome.REAUTH
        httpStatus == 408 || httpStatus == 429 || httpStatus in 500..599 -> SyncOutcome.RETRY
        httpStatus in 400..499 -> SyncOutcome.PERMANENT_FAILURE
        else -> SyncOutcome.RETRY
    }
}

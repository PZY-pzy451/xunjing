package com.xunjing.algorithm

/**
 * 方向提示仅由相邻有序站点的 area/aisle/shelf/level 差异推导。
 * 不读取传感器、不测距、不声称真实转向；文案保持可解释。
 */
object DirectionPhraser {
    fun phrase(current: TaskStop, previous: TaskStop?): String = when {
        previous == null -> "从入口出发，前往${current.area}${current.aisle}号通道${current.shelf}号架${current.level}层"
        previous.area != current.area -> "前往${current.area}，进入${current.aisle}号通道找${current.shelf}号架${current.level}层"
        previous.aisle != current.aisle -> "前往${current.aisle}号通道，找${current.shelf}号架${current.level}层"
        previous.shelf == current.shelf -> "在同一货架，取${current.level}层"
        previous.shelf < current.shelf -> "沿${current.aisle}号通道向前（货架号增大），到${current.shelf}号架${current.level}层"
        else -> "沿${current.aisle}号通道往回（货架号减小），到${current.shelf}号架${current.level}层"
    }

    /** 给 UI 的完整路线提示：当前站方向 + 下一站摘要；末站没有下一站。 */
    fun currentGuidance(stops: List<TaskStop>, currentSeq: Int): Pair<String, String?> {
        val index = stops.indexOfFirst { it.seq == currentSeq }
        require(index >= 0) { "currentSeq=$currentSeq 不在 stops 中" }
        val prev = if (index > 0) stops[index - 1] else null
        val next = if (index + 1 < stops.size) stops[index + 1] else null
        val nextText = next?.let { "下一站 ${it.seq}/${stops.size}：${it.area}${it.aisle}号通道${it.shelf}号架${it.level}层" }
        return phrase(stops[index], prev) to nextText
    }
}

package com.xunjing.algorithm

enum class StopVisual { CONFIRMED, SKIPPED, CURRENT, FUTURE }

data class SchematicNode(
    val seq: Int,
    val locationCode: String,
    val area: String,
    val aisle: Int,
    val shelf: Int,
    val level: Int,
    val x: Double,
    val y: Double,
    val state: StopVisual,
)

data class SchematicArea(
    val name: String,
    val startX: Double,
    val width: Double,
    val aisles: List<Int>,
    val shelves: List<Int>,
    val nodes: List<SchematicNode>,
)

/** 逻辑单位布局（非仓库实测坐标）；Android 仅按比例缩放并映射颜色+图形。 */
data class SchematicModel(
    val width: Double,
    val height: Double,
    val currentSeq: Int?,
    val areas: List<SchematicArea>,
    val nodes: List<SchematicNode>,
)

object SchematicLayout {
    private const val AREA_GAP = 1.5
    private const val LEVEL_STEP = 0.08

    fun build(
        stops: List<TaskStop>,
        stopStates: Map<Int, StopStatus> = emptyMap(),
        explicitCurrentSeq: Int? = null,
    ): SchematicModel {
        if (stops.isEmpty()) return SchematicModel(0.0, 0.0, null, emptyList(), emptyList())
        fun statusOf(seq: Int): StopStatus = stopStates[seq] ?: StopStatus.PENDING
        val current = explicitCurrentSeq?.takeIf { s -> stops.any { it.seq == s } }
            ?: stops.firstOrNull { statusOf(it.seq) == StopStatus.PENDING }?.seq
        val grouped = stops.groupBy { it.area }.toSortedMap()
        var cursorX = 0.0
        var maxY = 0.0
        val areas = mutableListOf<SchematicArea>()
        val allNodes = mutableListOf<SchematicNode>()
        for ((area, areaStops) in grouped) {
            val aisles = areaStops.map { it.aisle }.distinct().sorted()
            val shelves = areaStops.map { it.shelf }.distinct().sorted()
            val width = (aisles.size - 1).coerceAtLeast(0).toDouble()
            val nodes = areaStops.sortedBy { it.seq }.map { s ->
                val x = cursorX + aisles.indexOf(s.aisle).toDouble()
                val y = shelves.indexOf(s.shelf).toDouble() + (s.level - 1) * LEVEL_STEP
                maxY = maxOf(maxY, y)
                val status = statusOf(s.seq)
                val state = when {
                    s.seq == current && status == StopStatus.PENDING -> StopVisual.CURRENT
                    status == StopStatus.CONFIRMED -> StopVisual.CONFIRMED
                    status == StopStatus.SKIPPED -> StopVisual.SKIPPED
                    else -> StopVisual.FUTURE
                }
                SchematicNode(s.seq, s.locationCode, s.area, s.aisle, s.shelf, s.level, x, y, state)
            }
            areas += SchematicArea(area, cursorX, width, aisles, shelves, nodes)
            allNodes += nodes
            cursorX += width + AREA_GAP
        }
        return SchematicModel(width = areas.last().startX + areas.last().width, height = maxY, currentSeq = current, areas = areas, nodes = allNodes)
    }

}

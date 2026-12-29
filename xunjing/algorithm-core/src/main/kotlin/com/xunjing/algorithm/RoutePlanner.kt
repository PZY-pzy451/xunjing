package com.xunjing.algorithm

import java.math.BigDecimal

sealed interface RouteResult {
    data class Success(val stops: List<TaskStop>) : RouteResult
    data class Failure(val errors: List<RowError>) : RouteResult
}

/**
 * 寻径 v1.0 canonical planner（非 AR、非测距）：
 * 1) 同 location_code 多行先合并数量、SKU、名称与原行号；
 * 2) area 字典序升序；
 * 3) 每个 area 内，去重后的 aisle 按数值升序编号；
 * 4) 通道位置为偶数的 shelf 升序，奇数的 shelf 降序（蛇形）；
 * 5) 同 shelf 按 level 升序，最后 location_code 升序作稳定 tie-break。
 * 纯函数、确定性、无 I/O；Android 与 Ktor 只共享服务端结果，不复制一份算法。
 */
object RoutePlanner {
    fun plan(locations: Collection<Location>, lines: List<PickLine>): RouteResult {
        val byCode = locations.associateBy { it.code.trim() }
        val errors = mutableListOf<RowError>()
        data class Agg(
            val location: Location,
            var qty: BigDecimal,
            val skus: LinkedHashSet<String>,
            val names: LinkedHashSet<String>,
            val lineNos: MutableList<Int>,
        )
        val aggregated = LinkedHashMap<String, Agg>()
        for (line in lines) {
            val code = line.locationCode.trim()
            val loc = byCode[code]
            if (code.isEmpty()) {
                errors += RowError(line.lineNo, "location_code", "货位码不能为空")
                continue
            }
            if (loc == null) {
                errors += RowError(line.lineNo, "location_code", "未知货位：$code", code)
                continue
            }
            if (!loc.active) {
                errors += RowError(line.lineNo, "location_code", "停用货位：$code", code)
                continue
            }
            if (line.qty.signum() <= 0) {
                errors += RowError(line.lineNo, "qty", "qty 必须大于 0")
                continue
            }
            val agg = aggregated.getOrPut(code) { Agg(loc.copy(code = code), BigDecimal.ZERO, LinkedHashSet(), LinkedHashSet(), mutableListOf()) }
            agg.qty += line.qty
            if (line.sku.isNotBlank()) agg.skus += line.sku.trim()
            if (line.name.isNotBlank()) agg.names += line.name.trim()
            agg.lineNos += line.lineNo
        }
        if (errors.isNotEmpty()) return RouteResult.Failure(errors.sortedBy { it.row })
        if (aggregated.isEmpty()) return RouteResult.Failure(listOf(RowError(0, "csv", "拣货单为空，没有可规划的货位行")))

        val aisleOrdinals: Map<String, Map<Int, Int>> = aggregated.values
            .groupBy { it.location.area }
            .mapValues { (_, aggs) ->
                aggs.map { it.location.aisle }.distinct().sorted().withIndex().associate { (idx, aisle) -> aisle to idx }
            }
        val ordered = aggregated.values.sortedWith { a, b ->
            val la = a.location
            val lb = b.location
            var c = la.area.compareTo(lb.area)
            if (c == 0) c = la.aisle.compareTo(lb.aisle)
            if (c == 0) {
                val odd = (aisleOrdinals[la.area]?.get(la.aisle) ?: 0) % 2 == 1
                c = if (odd) lb.shelf.compareTo(la.shelf) else la.shelf.compareTo(lb.shelf)
            }
            if (c == 0) c = la.level.compareTo(lb.level)
            if (c == 0) c = la.code.compareTo(lb.code)
            c
        }
        return RouteResult.Success(ordered.mapIndexed { i, a ->
            TaskStop(
                seq = i + 1,
                locationCode = a.location.code,
                area = a.location.area,
                aisle = a.location.aisle,
                shelf = a.location.shelf,
                level = a.location.level,
                label = a.location.label,
                requestedQty = a.qty,
                skus = a.skus.toList(),
                names = a.names.toList(),
                sourceLineNos = a.lineNos.toList(),
            )
        })
    }

    /** 由当前序号得到下一站；没有下一站时返回 null。 */
    fun nextStop(stops: List<TaskStop>, currentSeq: Int?): TaskStop? {
        if (currentSeq == null) return stops.firstOrNull()
        return stops.firstOrNull { it.seq == currentSeq + 1 }
    }
}

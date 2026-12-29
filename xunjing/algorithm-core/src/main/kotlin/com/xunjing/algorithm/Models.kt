package com.xunjing.algorithm

import java.math.BigDecimal

/** 货位主数据；aisle/shelf/level 均为正整数，area 为规则分区的字典序键。 */
data class Location(
    val code: String,
    val area: String,
    val aisle: Int,
    val shelf: Int,
    val level: Int,
    val label: String = "",
    val active: Boolean = true,
)

/** 拣货单原始行；lineNo 保留到站点映射，便于错误定位与追溯。 */
data class PickLine(
    val lineNo: Int,
    val locationCode: String,
    val qty: BigDecimal,
    val sku: String = "",
    val name: String = "",
)

data class RowError(
    val row: Int,
    val column: String,
    val message: String,
    val value: String? = null,
)

/** 创建任务时冻结的货位快照；后续修改货位主数据不回写历史站点。 */
data class TaskStop(
    val seq: Int,
    val locationCode: String,
    val area: String,
    val aisle: Int,
    val shelf: Int,
    val level: Int,
    val label: String,
    val requestedQty: BigDecimal,
    val skus: List<String>,
    val names: List<String>,
    val sourceLineNos: List<Int>,
)

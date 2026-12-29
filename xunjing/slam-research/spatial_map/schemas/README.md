# JSON Schema & 输出字段说明（spatial_map）

`scripts/make_schemas.py` 生成下列 Draft-07 schema；`scripts/validate_outputs.py` 用无第三方依赖的校验器验证 `out/**/*.json` 与 `benchmark.json`，并检查跨字段不变量。

| Schema | 对应产物 | 关键字段 |
|---|---|---|
| `geometry.schema.json` | `out/*_geometry.json` | `planes[]{id,normal,d,centroid,extent_min,extent_max,inlier_count,inlier_ratio,rms,orientation,inlier_indices}`, `lines[]{id,point,direction,start,end,inlier_count,length,rms,inlier_indices}`, `residual_indices`, `residual_points`, `residual_count`, `plane_parameters`, `line_parameters`, `summary` |
| `anchor.schema.json` | `out/*_anchor.json` | `available,ground_available,scale_available,metric,gravity_aligned,frame_usable,mode,gravity_source,reason,notes,up_axis,ground_plane_index,ground_plane,grid_origin,u_axis,v_axis,cell_units,cell_m,scale_m_per_unit,grid_cols,grid_rows,confidence,confidence_note,inputs` |
| `occupancy_grid.schema.json` | `out/*_grid.json` | `cols,rows,cells`(row-major `0=unknown,1=free,2=occupied`), `ascii`(rows 行，顶行=+v), `origin,u_axis,v_axis,up_axis,cell_units,cell_m,metric,gravity_aligned,stats,options,trajectory_cells` |
| `path.schema.json` | `out/*_path.json` | `reached,status,message,start_cell,goal_cell,cells,world_points,path_length_cells,path_length_units,path_length_m,path_cost,expanded,metric,smoothed_world_points,smoothed_length_units,smoothed_length_m,options` |
| `benchmark.schema.json` | `benchmark.json` | `knn20[]{N,insert_ns_per_point,insert_ms,height,tree_memory_mb,knn20{...mismatches:0},radius{...mismatches:0}}`, `incremental_voxel_dedup{...}` |
| `ikd_map_stats.schema.json` | `out/*_ikd_map.json` | `input_points,inserted,duplicate_voxels,active_points,stored_nodes,height,valid,rebuilds,knn20_*` |
| `scene.schema.json` | `out/*_scene.json` | 可视化/重现用场景快照（`points`/`map_points`/`trajectory`/`start_world`/`goal_world`/`camera_*`） |
| `index.json` | — | 文件名后缀 → schema 对应表 |

## 单位与坐标约定

- 所有 `Vec3` 均为 VO 世界系（`p_world = Rwc * p_cam + twc`）；真实 v2.1 map 是**相对单位**，不是米。`geometry` 的平面阈值/内点距离 RMS、anchor 的 `camera_height_units`/`ground_rms`、grid 的 `cell_units`/`obstacle_min_height_units` 等都遵循此单位。
- **只有 `anchor.metric == true`** 时，`scale_m_per_unit > 0`、`cell_m > 0`、`path_length_m = path_length_units * scale_m_per_unit` 才有米制含义；非 metric 时 `cell_m=0, path_length_m=0`（不是缺失，是**明确的非米制**）。
- 平面：`normal . p + d = 0`，`|normal|=1`；有 up 时 `normal . up > 0`（`orientation=horizontal/vertical/slanted`）；无 up 时 `orientation=unknown`。
- 线：`direction` 单位向量、`start/end` 为内点投影 min/max 的线段端点、`length=|end-start|`，`rms` 为垂直距离 RMS。
- 网格：`cell (i,j)` 中心 `grid_origin + (i+0.5)*cell_units*u_axis + (j+0.5)*cell_units*v_axis`；`cells[j*cols+i]`；`ascii` 第 0 行为 `j=rows-1`（+v 顶行）。
- 路径：`cells` 是 start→goal 的格序列（8 邻域）；`world_points` 为对应格中心；`path_length_cells` 为步长和（直 1、对角 √2）；`path_cost` 含 `unknown_cost_multiplier`。
- `anchor` 中 `grid_origin` 是 `u` 水平面内按点集范围+margin 对齐的网格角点；当 ground 法向不完全等于 up（如手动倾斜平面假设）时，它不等于 `ground_anchor_point` 在地面的投影；`ground_anchor_point` 才严格在所选 ground 平面上。

## 校验

```bash
python3 scripts/make_schemas.py --dir schemas
python3 scripts/validate_outputs.py
```

`build/validation.log` 当前 **118 PASS / 0 FAIL**。校验器除 schema 外还检查：
- 几何：平面内点 + residual == input_points；平面法向单位；线方向单位 & `length=|end-start|`；summary 计数一致。
- 锚定：`available == ground_available && scale_available && frame_usable`；`metric == scale_available`；metric/非 metric 的 cell_m 规则；`u,v,up` 正交右手（`u×v=up`）；`ground_anchor_point` 在 ground 平面（容差 2e-5）；有 up 时 ground 法向朝 +up 侧；relative 模式必须非 metric/非 gravity。
- 栅格：`len(cells)==cols*rows`；state 计数与 stats 一致；`ascii` 尺寸匹配。
- 路径：reached 时 cells/world_points 等长、端点一致、相对 grid 全在界内且非 occupied、步长和等于 `path_length_cells`、非 metric 时 `path_length_m==0`、平滑不更长。
- benchmark：Ns 为 5000/20000/50000/100000；每 N 的 kNN/radius mismatches 全 0；speedup >1 且随 N 单调；插入/查询时间为正；体素去重 `inserted+duplicates==input`、`active==inserted`。
- 显式现实检查：真实默认 anchor 必须 `available=false`（且 reason 含 no gravity / no metric scale）；真实相对 path `metric=false,path_length_m=0`；合成 room anchor metric/scale≈1；合成 nav path metric 且 >7m；`manual_hypothesis` anchor 必须带 CALLER-SUPPLIED 备注。

> 注：schema 的 `mismatches` 使用 `const: 0`——任何树/暴力不一致都会使校验失败（这是有意的硬门禁）。

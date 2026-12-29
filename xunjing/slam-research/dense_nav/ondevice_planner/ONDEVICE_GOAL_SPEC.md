# On-device 多目标交互 / 平滑参考规范（task-74 / Round13 C10 · 给 android-build v18/task-75）

> 仅写 `dense_nav/ondevice_planner/`；**旧 task-70 结果保持字节不变**（`reconstruction.json` sha `00fa815ac4eb9414…`、`expected_vectors.json` sha `8940908ca418977a…`、`ONDEVICE_PLANNER_SPEC.md`、`README.md` 未改；已归档 v16 副本仍匹配）；`reference_planner.py` 向后兼容扩展（`--goal` / `--smoothing` / `--goal-vectors`），默认模式仍产出原 reconstruction（我用 `--out` 临时文件验证 43/43 仍过，未覆盖旧 JSON）。
> **新文件**：`goal_vectors.json`（141 KB，**32 个 vectors**，189 项 checks 全 true）、`ONDEVICE_GOAL_SPEC.md`（本文）、`goal_vectors_run.log`。
> 独立计算：仅用 Android assets 的 `navigation.grid.occupancy`(94×89)+states+元数据，和 v16 完全相同的参数（Felzenszwalb 精确 EDT 行→列；r=0.30m=3.7568 cells；strict `edt_cells>r_cells`；8 邻接不切角；cost `step*(1+2*clip((pref-edt)/pref,0,1)^2)`, pref=6.7568；octile；tie-break `(f,g,seq,x,y)`；邻居序 `(-1,0),(+1,0),(0,-1),(0,+1),(-1,-1),(-1,+1),(+1,-1),(+1,+1)`；closed-on-pop；`ng<g-1e-12`；max 300000）。**不读 current_path/host ESDF 作输入**；`goal_vectors.json` 每项由脚本实算，`--strict` 189/189 通过。

---

## 1. 快速结论（推荐给 v18 的预设）

**safe 场景 start = S0 [35,22]（comp0 414 cells）**

| 类别 | 推荐预设 | state / clearance | ESDF 结果 | 说明 |
|---|---|---|---|---|
| ✅ 可达同 comp | **G0 [93,64]** | free / 0.3571m | 64 cells / 6.2547m / 0.3388m / unk0 / exp324 / sha `8e25429adb8e834a` | 原固定目标，与 v16 一致 |
| ✅ 可达同 comp | **[60,30]** | free / 0.4791m | 26 cells / **2.2610m** / 0.3388m / 0 / **82** / sha `7058d70628fbd2fa` | 推荐“中段可达”预设 |
| ✅ 可达同 comp | **[80,50]** | free / 0.3293m | 50 cells / 4.7067m / 0.3293m / 0 / 260 / sha `da29671c5268e5d6` | 远段可达；min clearance 0.3293≥0.30 |
| ✅ 可达同 comp | [40,30] | free / 0.4791m | 9 cells / 0.8042m / 0.3388m / 0 / 19 / sha `4a4168e150197eb6` | 近端短路径 |
| ✅ 可达同 comp | [55,30] | free / 0.4791m | 21 cells / 1.8617m / 0.3388m / 0 / 61 / sha `c559fec672979532` | 中段 |
| ⚠ 不安全 goal（free 但 inflated） | **[34,22]** | free / **0.2879m < 0.30** | **`goal_not_passable`** / cells0 / **expanded 0** / sha `4f53cda18c2baa0c` | S0 邻格；推荐“不安全”预设；UI `goal_inflated` |
| ⚠ 不安全 goal | [93,65] | free / 0.2879m | `goal_not_passable` / 0 / 0 / sha empty | G0 邻格 |
| ⚠ 不安全 goal | [33,2] | free / 0.1597m | `goal_not_passable` / 0 / 0 | CAM 邻格 |
| ⚠ 不安全 goal | [32,2] | free / 0.1129m | `goal_not_passable` / 0 / 0 | 相机格（从 S0 当 goal） |
| ⚠ 不安全 goal | [70,40] | free / 0.2259m | `goal_not_passable` / 0 / 0 | 路径旁 |
| ⛔ 异 comp 不可达 | **[20,57]** | free / 0.3194m，comp1/211 | **`unreachable`** / cells0 / len/min/unk null / **expanded 414** / sha empty | 推荐“异comp不可达”预设；需要更多视角/连通区域 |
| ⛔ 异 comp 不可达 | [0,67] | comp1 | `unreachable` / exp 414 / sha empty | — |
| ⛔ 异 comp 不可达 | [18,13] | comp2/83 | `unreachable` / exp 414 / sha empty | v3 可经 unknown 到（20c），**仅对比** |
| ⛔ 异 comp 不可达 | [50,88] | comp3/9 | `unreachable` / exp 414 / sha empty | — |
| ❔ unknown goal | **[64,29]** | state0 / — | **`goal_not_passable`** / 0 / 0 / sha empty | UI `goal_unknown` |
| ❔ unknown goal | [43,9] | state0 / — | `goal_not_passable` / 0 / 0 | — |
| ⛔ occupied goal | **[50,40]** | state2 / — | **`goal_not_passable`** / 0 / 0 / sha empty | ⚠ 任务建议候选，实测 **occupied**（不是可达） |
| ⛔ occupied goal | [35,40] | state2 | `goal_not_passable` / 0 / 0 | ⚠ 同上，实测 occupied |
| ⛔ occupied goal | [41,45]、[47,44] | state2 | `goal_not_passable` / 0 / 0 | [41,45] 为重力地面 inlier 质心投影 |

**相机起点 [32,2]（`nearfield_scene_camera_start_refused`）→ 任意 in-bounds goal：`start_not_passable`、expanded 0、cells []、sha `4f53cda18c2baa0c`，优先于 goal 判定/同格**：
- D0 CAM→S0、D1→G0、D2→unknown[64,29]、D3→occupied[41,45]、D4→inflated[34,22]、D5→CAM 自身、D6→comp1[20,57] **全部 `start_not_passable`**；
- **唯一例外**：D7 CAM→[94,30] → **`out_of_bounds`**（越界检查先于 start；expanded 0）。
- v3 参考（unsafe，仅对比）：CAM→S0 仍 32c/2.9386m/0.0799m/1unk/237/sha `9f4378d64836a1d5`。

**边界**（safe scene）：E1 S0→S0 → **ok 1 cell / 0.0m / 0.3388m / unk0 / exp0 / sha `2f5e5ceb3200d519`**；E2 S0→[94,30] 与 E3 [-1,22]→G0 → `out_of_bounds`；E4 unknown start [64,29]→G0 → `start_not_passable`；E5 occupied start [50,40]→G0 → `start_not_passable`。

**路径/字段约定**：`cells` 为 `[[i,j],...]`（含首尾，start→goal）；`n_cells=len(cells)`；`expanded`=closed-on-pop 计数；不可达/拒绝：`cells:[]`, `n_cells:0`, `path_length_m/min_clearance_m/min_clearance_cells/unknown_cells_on_path/unknown_fraction:null`, `path_sha16 = sha256("[]")[:16] = 4f53cda18c2baa0c`。`path_sha16` = 紧凑 JSON cell 列表（Python `json.dumps` 默认 `", "` 分隔）sha256 前 16 位。`unknown_fraction` 为 0–1 小数（3.12% ↔ 0.0312）。

---

## 2. 状态判定顺序（与 v16/host 完全一致；必须在 host 端口先判）

```
1) out_of_bounds：start 或 goal 任一越界（合法 0<=i<94, 0<=j<89）→ out_of_bounds, expanded=0
   （host A* 首先查 bounds；因此 CAM→[94,30] = out_of_bounds，而不是 start_not_passable）
2) start_not_passable：start 非 free 或 edt_cells[start] <= r_cells (3.7568) → start_not_passable, expanded=0
   （优先于 goal 的 unknown/occupied/inflated、优先于 start==goal；相机起点场景全走这里）
3) goal_not_passable：goal 非 free 或 edt_cells[goal] <= r_cells → goal_not_passable, expanded=0
4) start==goal（两者已 passable）→ ok；cells=[[i,j]]；path_length_m=0.0；min_clearance=该格；unknown=0；expanded=0
5) A*：ok，或 unreachable（start/goal 均 passable 但不连通；expanded=闭集弹出数；异 comp → 414）
```
- **不要**在 start 检查前判 goal；不要自动把相机起点吸附到 S0；不要对越界点 clamp 成合法格（应 out_of_bounds/忽略点击）。
- A* 的 `expanded`：可达路径/tie-break 依赖；**不可达异 comp 的 expanded=414**（=从 S0 可达的 comp0 全部 pop；与 tie-break 无关，可作为强断言）。
- UI 细原因不由 A* 返回（host 状态仍只有 `start_not_passable`/`goal_not_passable`/`unreachable`/`out_of_bounds`/`ok`）：用 `start_info/goal_info.class` 派生 `reason_code`（见 §3）。

## 3. reason_code 与 UI 文案（`goal_vectors.json.vectors[].ui` 已给出每项实例；`ui_copy_templates_zh` 为模板）

| reason_code | 触发 | 建议文案（中文） |
|---|---|---|
| `ok_safe` | ESDF ok（start≠goal） | `✓ 安全路径：{n_cells} 格 · {path_length_m:.2f} m · 最小间距 {min_clearance_m:.2f} m · 未观测 0` |
| `ok_same_cell` | start==goal 且 passable | `✓ 已在目标格（无需移动）。` |
| `start_insufficient_clearance` | start free 但 edt≤r（相机 0.1129m） | `✕ 无法从当前位置安全规划：距障碍仅 0.113 m < 机器人半径 0.30 m（相机位于托盘/格栅上方）。请移至安全子区（S0 距相机 1.615 m）或调整视角。` |
| `goal_inflated` | goal free 但 edt≤r（如 [34,22] 0.288m） | `✕ 目标不可安全到达：离障碍仅 {clearance_m:.3f} m < 机器人半径 0.30 m（free 但已膨胀）。` |
| `goal_unknown` | goal state=0 | `✕ 目标不可达：该格未观测（unknown）；安全规划不穿越未知区域。` |
| `goal_occupied` | goal state=2 | `✕ 目标不可达：该格为障碍/占据（occupied）。` |
| `unreachable_other_component` | start/goal 均 passable、异 comp | `✕ 不可达：目标位于另一块已观测可通行区域（comp{goal_comp}/{goal_comp_size} cells，与起点 comp{start_comp}/{start_comp_size} 不连通）；未生成路径。需要更多视角/连通区域。` |
| `out_of_bounds` | 任一越界 | `✕ 目标/起点超出地图范围（合法 i∈[0,93], j∈[0,88]）；未规划。` |
| `start_unknown` / `start_occupied` | start state=0 / 2（边界测试） | `✕ 起点未观测（unknown），无法安全规划。` / `✕ 起点位于障碍/占据格（occupied），无法安全规划。` |
| `unreachable` | 其它 A* 无路径 | `✕ 不可达：在当前可通行栅格中找不到安全路径。` |

- `goal_vectors.json.vectors[i].ui = {reason_code, severity(ok/error), message_zh}`（已填好实际数值，可直接显示）。
- 相机场景建议：默认显示 `start_insufficient_clearance` 文案 + 按钮「使用安全子区演示（S0）」；**不要**因为 goal 可点就绕过 start 拒绝。
- 预设按钮建议（至少覆盖 3 类，全部来自本 vectors）：`可达: G0 / [60,30] / [80,50]`、`不安全: [34,22]`、`异comp不可达: [20,57]`、`unknown: [64,29]`、`occupied: [50,40]`、`相机起点拒绝: CAM→G0`。任务建议的 [50,40]/[35,40] 实际是 occupied，请勿放在“可达”组（可在 occupied 演示中用）。
- v3 对比（仅开关/红字）：每 vector 的 `v3_unsafe_reference` 已算好；例：U3 [18,13] v3 可达 20c/1.7488m/0.0799m/0 unknown/exp57（ESDF unreachable）；C1 [34,22] v3 2c/0.0799m（ESDF goal_not_passable）；C5 [64,29] v3 30c/2.5473m/0.0799m/1 unknown（ESDF goal_not_passable）；D3 CAM→[41,45] v3=goal_not_passable 而 ESDF=start_not_passable（顺序差异，实际 UI 仍显示 start 优先）；D5 CAM→CAM v3 ok 1 cell 0m。**v3 永远不得作为默认/安全路径**。

---

## 4. 触摸坐标 → cell（2D grid view / `SpatialGridView.onTarget`）

已核对现有 `SpatialGridView.onTouchEvent`（`SpatialGridView.java` L205-217）：它用 `i=(int)floor((x-left)/cw)`, `j=(int)floor((y-top)/ch)` 得到 cell，然后给 `OnTarget` 的 `world` 是 **cell 中心的地面 world 点**：
```
world = origin_world + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v      (VO world units; h=0 on ground plane)
```
因此最稳路径：**直接使用 `onTarget(world)`，再反算回 cell**：
```
s = (world - origin_world)·u
t = (world - origin_world)·v
if s < 0 || s >= cols*cell_units || t < 0 || t >= rows*cell_units: out_of_bounds (不要 clamp 到合法格)
i = floor(s / cell_units)
j = floor(t / cell_units)
```
- 对 `onTarget` 给出的中心点，`s/cell_units = i+0.5`、`t/cell_units = j+0.5`，floor 精确得 i,j；已做 12 个 cell 往返测试（[35,22],[93,64],[60,30],[80,50],[40,30],[55,30],[32,2],[0,0],[93,88],[0,88],[18,13],[50,88]）→ 全部回原格、center error 0；两个越界世界点 → 均 `out_of_bounds`（`goal_vectors.json.touch_mapping`）。
- 若走像素坐标：可直接用 `i=floor((x-left)/cw)`, `j=floor((y-top)/ch)`（与现有 onTouch 相同；`left/top/cw/ch` 是 `SpatialGridView.onDraw` 的布局）；不要用 `getWidth()/cols` 简化（视图有 pad/居中），除非自己复刻 `pad=12dp; scale=min(availW/cols,availH/rows); left=pad+(availW-cols*scale)/2`。
- **缩放/平移后**同样以 `onTarget(world)` 为准；若自定义 Canvas 自己实现点击，映射必须基于实际绘制矩形（`left/top/scale`）。
- 若从 3D/其它视图取点：先投影到地面 `p_g = p - ((p-origin_world)·up)*up`（`up` 用 scene grid 的 `up_axis`, 重力锚定），再按上面公式；`origin_world,u,v` 必须用 scene 的 `navigation.grid`（`u`≈+x、`v`=up×u≈+z 倾斜；**不是** v3 的 fallback (0,0,1)）。
- 越界行为：点击到网格外 → 忽略（或提示 `out_of_bounds`），**不要**映射到最近边缘格；`world` 在 grid 外半个 cell 内也按越界处理（因为 s/t 已超出 [0,cols*cu) 范围）。
- 触摸→规划流程建议：`onTarget(world)` → `world_to_cell` → 若 OOB 提示 → `planEsdf(startCell, goalCell)` → 依 status/ui reason 更新；预设按钮直接传 cell 常量（无需触摸）。`onTarget` 的 world 已在地面，不需再投影（若自己计算则投影）。
- `goal_vectors.json` 中 `goal/start` 为 `[i,j]`（col,row），与 `SpatialGridView` 的 `path_cells`、`start_cell` 一致；不要与 (x,y) 混。

---

## 5. 平滑参考（可选；raw path 仍是验收权威）

- 算法：**clearance-preserving 贪心 line-of-sight 短接**（与 task-70/v16 相同；参考实现 `smooth_esdf` / `smoothed_audit`）：
```
raw_cells = A* cells; raw_min_edt = min(edt[c] for c in raw_cells)
allowed_smooth[c] = (state==1) and (edt[c] > r_cells) and (edt[c] >= raw_min_edt - 1e-9)
# 即：passable 且不低于 raw 路径最小 clearance → 平滑不降低最小间距、不进入 unknown
line_cells(a,b):
  n = int(max(|dx|,|dy|)*2)+1
  for k in 0..n: t=k/n; x=round(x0+(x1-x0)*t); y=round(y0+(y1-y0)*t); append if changed
greedy:
  out=[raw_cells[0]]; i=0
  while i < len(raw)-1:
     j = len(raw)-1
     while j > i+1 and not all(allowed_smooth[y][x] for (x,y) in line_cells(raw[i],raw[j])): j -= 1
     out.append(raw[j]); i = j
# 审计（必须按线段所有 cells，而不是仅 waypoints）：
seg = concat(line_cells(out[k],out[k+1])[:-1]) + [out[-1]]
min_clearance_m = min(edt[c] for c in seg) * 0.079855
unknown_fraction = count(state[c]==0 for c in seg) / len(seg)
```
- **期望（ESDF 路径，raw → smoothed）**；`goal_vectors.json.smoothed` 含完整 `cells`/`sha16`：

| goal | raw cells / len / minclr / unk / exp | smoothed len m | smoothed minclr m | unk | smoothed sha16 | waypoints / line cells |
|---|---|---:|---:|---:|---|---|
| **G0 [93,64]** | 64 / 6.2547 / 0.3388 / 0 / 324 | **5.9923** | **0.3388** | **0** | `78912936ef7aa2ac` | 5 / 82 |
| [60,30] | 26 / 2.2610 / 0.3388 / 0 / 82 | 2.1392 | 0.3388 | 0 | `de7085ee6694a6ed` | 3 / 32 |
| [80,50] | 50 / 4.7067 / 0.3293 / 0 / 260 | 4.4387 | 0.3293 | 0 | `cac06871f13f5280` | 4 / 60 |
| [40,30] | 9 / 0.8042 / 0.3388 / 0 / 19 | 0.7534 | 0.3388 | 0 | `57538238211eed54` | 2 / 10 |
| [55,30] | 21 / 1.8617 / 0.3388 / 0 / 61 | 1.7399 | 0.3388 | 0 | `3034904eacb7a86f` | 3 / 27 |

- 可靠性/注意：
  - 所有 smoothed：`min_clearance ≥ max(raw_min, r)`、`unknown=0`、`length ≤ raw`、waypoints 是 raw cells 子序列（含首尾）——已由 189 checks 验证。
  - Python `round()` 是 **half-even**；Java `Math.round` 是 floor(x+0.5)。ties 时 `line_cells` 可能差 1 格 → smoothed cells/length 可能略异。**若 Java 平滑与上表不完全一致：raw 必须一致；平滑可标“非 host 平滑”或不启用**。不要求 android-build 逆推 Python rounding；可直接用参考 `smoothed.cells` 做“预计算平滑路径”按钮的对照（若只做预计算不实现算法也可）。
  - v3 平滑另行口径：allowed=`state!=2`；v3 raw→line 的 min 0.0799（waypoint 值 0.1129 不可用）；v3 仅对比。
  - **不要**把平滑结果当作安全性的替代：平滑仅缩短 waypoints；min clearance 保持；raw 是验收基准。`--goal ... --smoothing` 已实现（见 §7）。
- 平滑仅对 `reached && len(cells)>=2` 生成；S0→S0 无平滑对象。

---

## 6. `goal_vectors.json` 结构与对拍

- 顶层：`schema/version/task/generated_at`、`input`（assets sha、occupancy sha、grid）、`planner_params`、`decision_order`、`reason_codes`、`ui_copy_templates_zh`、`touch_mapping`（含 12 个往返 + 2 OOB）、`groups`、`vectors`（32）、`smoothed_reference`（5）、`smoothed_algorithm`、`checks`（189 全 true）、`all_match`、`failed_checks`、`v3_warning`。
- 每个 vector：`id/group/scene/start/goal/start_label/goal_label/note`、`start_info`/`goal_info`（`state, edt_cells, clearance_m, clearance_m_3dp, passable, class, component{index,size_cells}, out_of_bounds`）、`expected_esdf`（`reached,status,cells,n_cells,path_length_m,min_clearance_m,min_clearance_cells,unknown_cells_on_path,unknown_fraction,expanded,path_sha16`）、`smoothed`（可达且≥2 cells：`cells,n_waypoints,n_line_cells,path_length_m,min_clearance_m,min_clearance_cells,unknown_fraction,path_sha16,raw_path_length_m,raw_min_clearance_m,length_change_m,preserves_min_clearance,unknown_zero`；否则 null）、`v3_unsafe_reference`（同 expected 字段 + note；仅对比）、`ui`（`reason_code,severity,message_zh`）。
- 分组：`reachable_same_comp`(5)、`unreachable_other_comp`(4)、`goal_not_passable`(10)、`camera_start_priority`(8)、`boundary`(5)。
- 对拍建议（Java）：对 `vectors` 逐项调用自己的 ESDF planner（`start,goal` 直接传 cell；OOB 的 start/goal 要能接受越界整数并返回 `out_of_bounds`）。比较 `status`、`n_cells`、`path_length_m`（±5e-4）、`min_clearance_m`（±5e-4）、`unknown_cells_on_path`、`expanded`、`path_sha16`；其中 `expanded` 仅受 tie-break 影响（若不同而其它全同，记录差异，不算失败）。
- 绝不可用于输入：asset `current_path`、host `nearfield_esdf.json`；`goal_vectors` 由 occupancy 独立计算。可做“移除 current_path 后重算”测试（v16 已做）。
- `--goal-vectors --strict` → 写 `goal_vectors.json`（exit 0 当 189/189）；`--goal 60,30 --smoothing --strict` → 打印单目标（含平滑/v3/UI）；`--start 32,2 --goal 93,65` → 相机起点拒绝；`--goal 80,50 --goal 70,40 --smoothing` 支持多 goal；`--out <path>` 可写 JSON。已实测。
- 旧文件：`reconstruction.json`（sha `00fa815a…`）、`expected_vectors.json`（`8940908c…`）、`README.md`、`ONDEVICE_PLANNER_SPEC.md` 未改；`reference_planner.py` 新版向后兼容（默认模式 43/43，用 `--out` 临时文件验证）。

---

## 7. 复现命令

```powershell
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
$D='xunjing\slam-research\dense_nav\ondevice_planner'
& $py "$D\reference_planner.py" --goal-vectors --strict          # 32 vectors, 189 checks; 写 goal_vectors.json
& $py "$D\reference_planner.py" --goal 60,30 --smoothing --strict # 单目标（可达）+ 平滑 + v3 + UI
& $py "$D\reference_planner.py" --goal 34,22 --strict             # 不安全 goal_not_passable
& $py "$D\reference_planner.py" --goal 20,57 --strict             # 异comp unreachable / exp414
& $py "$D\reference_planner.py" --start 32,2 --goal 93,64 --strict # 相机起点 start_not_passable
```
（`--assets-dir` 默认 `xunjing/android/app/src/main/assets/dense_nav_nearfield`；输出 `goal_vectors_run.log` 为本次套件日志。）

---

## 8. 验收清单（android-build v18/task-75）

- [ ] 预设按钮覆盖：可达（G0、[60,30]、[80,50]）、free-inflated 不安全（[34,22]）、异comp 不可达（[20,57]）、unknown（[64,29]）、occupied（[50,40]）、相机起点拒绝（CAM→G0）。（[50,40]/[35,40] 是 occupied，不可放“可达”。）
- [ ] S0→[60,30]：ok；26 cells；2.2610m；0.3388m；unk0；expanded 82；path sha16 `7058d70628fbd2fa`。
- [ ] S0→[80,50]：ok；50；4.7067m；0.3293m；unk0；expanded 260；sha `da29671c5268e5d6`。
- [ ] S0→[34,22]：`goal_not_passable`；expanded 0；cells []; sha `4f53cda18c2baa0c`；UI `goal_inflated`（0.288m<0.30）。
- [ ] S0→[20,57]：`unreachable`；cells []; expanded **414**；sha `4f53cda18c2baa0c`；UI `unreachable_other_component`。
- [ ] S0→[64,29]：`goal_not_passable`（`goal_unknown`）；S0→[50,40]：`goal_not_passable`（`goal_occupied`）。
- [ ] CAM→G0/unknown/occupied/inflated/CAM/comp1：全部 `start_not_passable`，expanded 0，不吸附、不画路径；CAM→[94,30]：`out_of_bounds`。
- [ ] S0→S0：ok 1 cell/0.0m/exp0/sha `2f5e5ceb3200d519`。
- [ ] 触摸：`onTarget(world)` → `s,t` → floor → 原 cell（[35,22]/[93,64]/[60,30]/[80,50]/[32,2] 等）；OOB 世界点不 clamp。
- [ ] 可选平滑开关：G0 5.9923m/0.3388/0/`78912936ef7aa2ac`；[60,30] 2.1392/0.3388/0/`de7085ee6694a6ed`；[80,50] 4.4387/0.3293/0/`cac06871f13f5280`；平滑后 `min_clearance≥r`、`unknown=0`、长度≤raw；若 Java 平滑 ties 略差，raw 仍通过即可。
- [ ] v3 对比开关（红字 UNSAFE）：CAM→S0 32c/2.9386/0.0799/1unk/237/`9f4378d64836a1d5`；U3 [18,13] v3 20c/1.7488/0.0799/0/57；默认不得用 v3。
- [ ] 移除/忽略 `current_path` 后重算仍一致；`--goal-vectors` 189/189 checks；全图 717 passable / comps 414,211,83,9 不变。
- [ ] 记录 API35 实测：单次可达 A* ms、不可达（exp414）ms、平滑 ms、总；预期同 v16 量级（1–10ms/次）；未在真机/arm64 验证请如实标注。

*规范 v1.0（2026-12-29）；所有数值由 `reference_planner.py --goal-vectors` 从 occupancy 独立计算并 189/189 checks；未复制 host 路径。*

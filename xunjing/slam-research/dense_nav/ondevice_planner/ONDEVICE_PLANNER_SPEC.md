# On-device 近场安全 ESDF + A* 参考规范（task-70 / Round11 C8）

> 供 android-build 将 `reference_planner.py`（纯 stdlib、与 host 独立）移植为 Kotlin/Java（v16.0.0 / code25）。
> **输入只用 Android 资产 `app/src/main/assets/dense_nav_nearfield/nearfield_scene_*.json` 的 `navigation.grid`（occupancy 94×89 + 元数据）与 `start_cell` / `goal_cell`**；不得用资产 `current_path` 或 host `nearfield_esdf.json` 作为规划输入（只用于对拍）。`reference_planner.py` 即如此实现，并从 occupancy 重新计算 EDT/A*，结果与 host **43/43 项完全一致**（含 64 路径 cells 逐格相同、expanded 324/237 相同）。
> 文件：`reference_planner.py`、`reconstruction.json`（完整数据/采样/审计）、`expected_vectors.json`（紧凑测试向量）、`README.md`、本规范。

---

## 1. 输入契约（3 个资产 scene）

目录：`xunjing/android/app/src/main/assets/dense_nav_nearfield/`（与 `dense_nav/out_nearfield/android/` 同名文件 SHA256 相同）：

| 文件 | sha256(前16) | start_cell | goal_cell | 资产 current_path |
|---|---|---|---:|---|---|
| `nearfield_scene_safe_subarea.json` | `af15a8547d9dc5ff` | **[35,22] = S0** | **[93,64] = G0** | esdf, reached=true, 64 cells, 6.2547m, 0.3388m, unknown 0.0 |
| `nearfield_scene_camera_start_refused.json` | `89c3880152f8ba7f` | **[32,2] = CAM** | **[35,22] = S0** | esdf, reached=false |
| `nearfield_scene_camera_v3_unsafe.json` | `408663a868871a19` | **[32,2] = CAM** | **[35,22] = S0** | v3_unknown_allowed, reached=true, 32 cells, 2.9386m, 0.0799m, unknown 1 (3.12%) |

- 三个 scene 的 `navigation.grid.occupancy` **完全相同**（8366 ints；sha256=`f451d1fe97efa7104c00c4c53cf2c7e4cf64f6dfba785453e2a0c6a19fcc9ecb`）；`states = {unknown:0, free:1, occupied:2}`。
- grid：`cols=94, rows=89`，`cell_units=0.5`（VO unit），`cell_m=0.07985`（**舍入值**；精确 `cell_units*scale_m_per_unit = 0.5*0.15971 = 0.079855`），`scale_m_per_unit=0.15971`（GT 锚定，见 `README_ANDROID_V6.md`），`origin_world,u,v,up` 见 JSON；`up=(-0.03175,-0.94922,-0.31301)` 重力系；高度带 `[0.20,2.00]m`，ground ±0.15m。
- 资产 `current_path` 的 `path_cells` 仅作**对拍**（我们的 ESDF 路径与其逐格相同）。`current_path.reached=false` 的 scene 不能当“无路径”而直接跳过：须由 planner 从 CAM 起点计算 `start_not_passable`。
- 栅格坐标：`cell = [i, j]`（i=列 沿 u，j=行 沿 v，row-major `idx=j*cols+i`）。**不要**混淆 (x,y)/(row,col)。

---

## 2. 期望测试向量（必须复现）

### 2.1 ESDF / 全图（从 occupancy 重建；纯 stdlib 实测）

| 量 | 值 |
|---|---:|
| 重建耗时（Python stdlib，单次） | EDT ~6–12 ms；全部 6 次规划 ~9–21 ms；总 wall ~30–70 ms（host；Android 见 §6） |
| EDT 自检（13×17 随机，brute force） | max abs err = **0.0** cells |
| free / occupied / unknown | **1945 / 3278 / 3143**（总 8366） |
| passable（r=0.30m，`edt_cells > 3.7568`） | **717** cells |
| inflated（free & edt≤r） | **1228** cells |
| 严格可通行连通块（8 连通，降序） | **[414, 211, 83, 9]** |
| 最大 clearance | 44.2945 cells = **3.5371 m** |
| 与 host `nearfield_esdf.json`（3 位小数）最大差 | **0.000499 cells**；passable 掩码完全一致（true） |

**ESDF 采样**（`edt_cells`，`edt_m = edt_cells * 0.079855`；完整 8366 数组见 `reconstruction.json.reconstruction.esdf_cells_full_rounded4`，sha16=`reconstruction.reconstruction.esdf_cells_full_sha256_16`）：

| cell | state | edt_cells | edt_m | passable |
|---|---:|---:|---:|:---:|
| **[32,2] CAM** | 1 free | **1.4142** | **0.1129**（3dp **0.113**） | **false** |
| **[35,22] S0** | 1 free | **4.2426** | **0.3388** | true |
| **[93,64] G0** | 1 free | **4.4721** | **0.3571** | true |
| [18,13] 最近严格可通行 | 1 | 4.0000 | 0.3194 | true |
| [20,57] S1 | 1 | 4.0000 | 0.3194 | true |
| [0,67] G1 | 1 | 7.0000 | 0.5590 | true |
| [41,45] 点击地面质心 | 2 occupied | 0.0 | 0.0 | false |
| [0,0] | 0 unknown | 25.5539 | 2.0406 | false |
| [47,44] | 2 occupied | 0.0 | 0.0 | false |
| [93,0] | 0 unknown | 44.2945 | 3.5371 | false |
| [0,88] | 0 unknown | 28.0000 | 2.2359 | false |

**相机起点拒绝**：cell [32,2] `state=1 free`，`edt_cells=1.4142` → **clearance 0.1129 m（3dp 0.113）< r=0.30 m** → **`start_not_passable`，expanded=0**。最近严格可通行 cell = **[18,13]**：cell 中心距离 `sqrt(14²+11²)=17.8045 cells = 1.4218 m`（host 四舍五入 1.422m），clearance 0.3194m，位于 83-cell 块；**不是相邻可吸附起点**。r=0.12m 起均不可起步；r=0.08–0.11m 可起步但仅有 18-cell 口袋（A* `unreachable`），r=0.06m 才全连通（无实际意义）。

### 2.2 规划结果（从 occupancy 重算；路径 cells 与资产 `current_path` 逐格相同）

| 场景 | 算法 | 状态 | cells | 长度 m | min clearance m (cells) | unknown | expanded | 平滑长 m（min clr / unk frac） |
|---|---|---|---:|---:|---:|---:|---:|---|
| **safe: S0[35,22]→G0[93,64]** | **ESDF** | ok | **64** | **6.2547** | **0.3388 (4.243)** | **0** | **324** | 5.9923（0.3388 / 0.0） |
| safe 同起终点 | v3（仅参考） | ok | 59 | 6.0208 | 0.1786 (2.236) | 0 | 164 | 5.7876（0.0799 / 0.0） |
| **refused: CAM[32,2]→S0[35,22]** | **ESDF** | **start_not_passable** | 0 | — | — | — | **0** | — |
| refused/unsafe: CAM→S0 | **v3**（unsafe） | ok | **32** | **2.9386** | **0.0799 (1.0)** | **1 (3.12%)** | **237** | 2.7347（0.0799 / 0.0571） |
| unsafe scene: CAM→S0 | ESDF | **start_not_passable** | 0 | — | — | — | 0 | — |
| 扩展 N3: S1[20,57]→G1[0,67] | ESDF | ok | 23 | 2.0214 | 0.3194 (4.0) | 0 | 125 | —（host 1.9165） |
| 扩展 N5: CAM[32,2]→[18,13] | v3 | ok | 16 | 1.5286 | 0.0799 (1.0) | 1 (6.25%) | 22 | —（host 1.4597） |

- **路径哈希**（紧凑 JSON 列表 `[[i,j],...]` 的 sha256 前16，Python `json.dumps` 默认 `", "`）：ESDF S0→G0 = **`8e25429adb8e834a`**；v3 CAM→S0 = **`9f4378d64836a1d5`**；N5 v3 = `02d3a15bac959de4`；ESDF smoothed = `78912936ef7aa2ac`；v3 smoothed = `9bfb640f0d9e0bc9`。完整 cells 在 `reconstruction.json.expected_paths`.
- **host 资产 current_path 复核**（用重建 EDT 评估资产路径）：safe 64 cells / 6.2547 m / min 0.3388 m / unknown 0 / `all_cells_passable=true`；v3 32 cells / 2.9386 m / min 0.0799 m / unknown 1 (0.0312) / `all_cells_passable=false`（1 unknown，另多数 cell clearance<r）。→ host 指标自洽。
- 重算 expanded：**324 / 237 精确复现**（依赖 §4 的 tie-break 与邻居顺序；若 Java 用不同 tie-break，长度/clearance/unknown 必须一致，expanded 可能不同，如实记录不必强求）。
- `reconstruction.json.reproduction_checks`：**43/43 全 true**。

---

## 3. 算法定义（精确，按此实现）

### 3.1 occupancy → EDT（精确欧氏距离变换）

- `occ[r][c] = (state==2)`；`edt[r][c]` = 该 cell **中心**到最近 occupied cell **中心**的欧氏距离，单位 **cell**（occupied=0；正交邻=1；对角=√2）。**free/unknown 都参与 EDT 计算**（距离与 state 无关）；passable 才按 state 过滤。
- 精确 Felzenszwalb 1D 两遍（**行 → 列**），不要用 8 邻接 BFS/chamfer 近似（会与 host 0.3388/4.243 不匹配，例如 8 邻接 BFS 会小 ~4–8%）。
- 伪代码（与 `reference_planner.py` 一致；`INF=1e9`；double）：
```
edt1d(f):                      # f[i]=0 at occupied else 1e9
  v[0]=0; z[0]=-inf; z[1]=+inf; k=0
  for q in 1..n-1:
    s = ((f[q]+q*q) - (f[v[k]]+v[k]*v[k])) / (2*q - 2*v[k])
    while s <= z[k]: k--; s = ...
    k++; v[k]=q; z[k]=s; z[k+1]=+inf
  k=0
  for q in 0..n-1:
    while z[k+1] < q: k++
    d[q] = (q-v[k])^2 + f[v[k]]
  return d
build_edt(occ):
  for each row: g[row] = edt1d(row f)
  for each col: d = edt1d(col of g); edt[r][c] = sqrt(d[r])
```
- `clearance_m = edt_cells * cell_units * scale_m_per_unit = edt_cells * 0.5 * 0.15971 = edt_cells * 0.079855`.
  **用 `cell_units*scale_m_per_unit`（0.079855），不要用 JSON 舍入的 `cell_m`=0.07985**：后者会把 6.2547 算成 ≈6.2543（差 0.0004m）。clearance 0.3388 两者同。
- Java 类型：`double[]`/`double[][]` 或扁平 `double[8366]`（推荐扁平 `idx=j*cols+i`）；`int` 行/列。`INF` 用 `1e9`；`sqrt` 最终一次。**不要 float**（EDT 误差 ~1e-4 cells 会影响 tie 比较/expanded）。

### 3.2 passable 阈值（严格 >）

```
r_cells   = (0.30 / 0.15971) / 0.5 = 3.75677...   // (r_units=1.878049 / cell_units=0.5)
pref      = r_cells + 3.0           = 6.75677...
passable  = (state == 1) && (edt_cells > r_cells)  // STRICT >；>= 会错
inflated  = (state == 1) && (edt_cells <= r_cells) // 仅用于可视化
```
- unknown (0)、occupied (2) 在 ESDF 规划中**一律 blocked**；不把 unknown 当 free。
- 起点/终点都在 `start_not_passable/goal_not_passable` 判断里用同一 `passable`；camera cell [32,2] state=1 但 `1.4142 > 3.7568` 为 false → 拒绝。
- 判断顺序：越界 → **start_not_passable** → goal_not_passable → (start==goal) → A*；所以 CAM→[41,45]（occupied goal）ESDF 报 `start_not_passable`（先 start），v3 则 `goal_not_passable`（start 合法但 goal 是 occupied）。v16 三个 scene 用不到 N4，但保持一致。

### 3.3 ESDF A*（8 邻接、不切角、clearance 代价）

- 节点 = passable cell；`g`、`f`、`penalty` 用 **double**。
- **邻居顺序**（必须一致；`(di,dj)` = (Δi,Δj)）：
  `(-1,0),(+1,0),(0,-1),(0,+1),(-1,-1),(-1,+1),(+1,-1),(+1,+1)`；直走 step=1.0，对角 step=√2。
- **不切角**：对角 `(di,dj)` 需 `allowed[y][x+di] && allowed[y+dj][x]`（两正交邻居均 allowed）。ESDF 的 `allowed = passable`；v3 的 `allowed = state != 2`（**注意 v3 用 allowed 做切角判定，不是 state==1**）。
- **代价**：`pref = r_cells + 3 = 6.75677`；`t = clamp((pref - edt[to]) / pref, 0, 1)`；`penalty(to) = 1 + 2.0 * t*t`；`stepCost = step * penalty(to)`；**无 turn/方向代价**（不是 hybrid A*）；未知不允许。
- **启发式**：octile `h = (|dx|+|dy|) + (√2-2)*min(|dx|,|dy|)`（admissible；×cell 不影响 A*）。
- **tie-break / 数据结构**（复现 expanded 精确值）：
  - open heap key = **`(f, g, seq, x, y)`**；`seq` 每次成功 relax **先自增**再 push；初始 entry `seq=0`，`g=0`，`f=h(start)`。
  - `closed` 仅在 **pop** 时置 true（closed-on-pop）；pop 到 closed 节点直接跳过；`expanded` 计数 = 被 pop 且未 closed 的节点数（含 goal）。
  - relax 条件：`ng < g[to] - 1e-12`（严格；相等不更新）；更新 parent、g，push。
  - 第一次 pop 出 goal 即停止并回溯 parent 到 start（路径含首尾，start→goal 顺序）。`expanded` 含 goal；若不可达，expanded=闭集 pop 数。
  - Java：`PriorityQueue<Node>`，comparator `Double.compare(f) → Double.compare(g) → Long.compare(seq)`（seq 唯一，不需要 x,y）；`g[]` 初始 `Double.POSITIVE_INFINITY`；`parentIdx[]`/`parentX,parentY`；用扁平数组更快：`idx=y*W+x`。
  - 若 Java 用不同 tie-break：路径长度/clearance/unknown 应仍相同；`expanded` 可能不同（仅记录，不做失败）。**不要用 BFS/DFS 或 4 邻接**。
- `max_expansions=300000`（不可达/异常保护）；状态字符串：`ok, out_of_bounds, start_not_passable, goal_not_passable, unreachable, max_expansions, esdf_unavailable_fallback_required`。
- `time_ms` 用 `System.nanoTime()`。

### 3.4 v3 unsafe 参考（仅对比，不作为默认路径）

- `allowed = state != 2`（free 与 unknown 均允许）；`unknown = state==0`；`unknown` 目的 cell 代价 ×**1.5**；无 clearance 代价、无膨胀、无 r 过滤；8 邻接/不切角（用 v3 allowed）/octile/tie-break 完全相同。
- CAM [32,2] state=1 允许起步；goal S0 允许；结果：32 cells / 2.9386m / min clear 0.0799m（1.0 cell）/ unknown 1（3.12%）/ expanded 237 / smoothed 2.7347m（min 0.0799m，line unknown 5.71%）。
- 该路径 **clearance 0.0799 m < r=0.30 m** 且跨 1 unknown → 必须在 UI 标红「UNSAFE / 仅对比」，**不能**作为默认规划结果；`current_path` 中 `planner=v3_unknown_allowed` 即此。

### 3.5 指标 / 路径审计

- `path_length_m = Σ step_i * cell_units * scale_m_per_unit`（step_i=1 或 √2；等价于相邻 cell 中心 world 距离×scale；`world = origin + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v`，VO world 与 dense.xmesh 同坐标系）。
- `min_clearance_m = min(edt_cells[path cell]) * 0.079855`；`min_clearance_cells` 同值 cells（示例 4.2426 → 报告 4.243）。
- `unknown_cells_on_path = count(state==0)`；`unknown_fraction = unknown/n`；ESDF 路径必为 0。
- expanded 见 §3.3。路径 cells 输出为 `[[i,j],...]` start→goal 含首尾。
- **可选平滑**（非验收必需，资产 current_path 是 raw）：
  - ESDF：贪心 line-of-sight shortcut，但**仅允许 passable 且 `edt >= raw 路径最小 edt`** 的 cell（clearance-preserving）；host/ref smoothed 长度 **5.9923 m**，min clearance **0.3388 m**，unknown 0（expected hash `78912936ef7aa2ac`）。
  - v3：line-of-sight 只在 `state != 2` 内；host/ref smoothed 长度 2.7347m、min clearance 0.0799m、line unknown fraction 0.0571（hash `9bfb640f0d9e0bc9`）。
  - `line_cells(a,b)`: n=`int(max(|dx|,|dy|)*2)+1`；for k=0..n: t=k/n; x=`round(x0+(x1-x0)*t)`; y=...；去重连续重复；`smooth`: 从 i 贪心尝试最远 j，若 line 全 allowed 则连边；`out=[start]`。
  - 注意 Python `round()` 是 round-half-even，Java `Math.round` 是 floor(x+0.5)；若 Java 平滑后 cells 略不同，**仅影响可选 smoothed**，raw 必须一致；不要以 smoothed 作为验收主指标。Smoothing audit 要覆盖**线段上所有 cells**（不是仅 waypoints）：v3 raw waypoints 的 min 可能是 0.1129，但 line min 是 0.0799（这是易错点！）。

---

## 4. 建议 Java/Kotlin 接口

```java
final class NearfieldPlanner {
    enum Status { OK, OUT_OF_BOUNDS, START_NOT_PASSABLE, GOAL_NOT_PASSABLE, UNREACHABLE, MAX_EXPANSIONS, ESDF_UNAVAILABLE }
    // load scene JSON: ONLY navigation.grid (occupancy, cols, rows, cell_units, scale_m_per_unit, origin/u/v...) + start_cell + current_path.goal_cell
    void load(JSONObject scene);
    double[] buildEsdf();                 // from occupancy[state==2]; cells; O(N); ~1-3ms expected
    PlanResult planEsdf(int[] start, int[] goal);       // r=0.30m; clearance cost; optional smooth flag
    PlanResult planV3Unsafe(int[] start, int[] goal);   // allow unknown @1.5x; ONLY for comparison
    double clearanceM(int i, int j);      // = edt[idx]*cell_units*scale
    PassableInfo[] safeSubareas();        // connected components (optional)
}
class PlanResult { Status status; int[][] cells; double pathLengthM; double minClearanceM; double unknownFraction; int unknownCells; int expanded; double timeMs; }
```
- **默认**：`planEsdf(start, goal)`；若 `start_not_passable` → 拒绝并显示「当前起点不可安全规划」(相机起点场景)；不要自动吸附/允许 unknown。
- 点击目标：将点击映射到 cell（`world→cell`: `s=(p-origin)·u; t=(p-origin)·v; i=floor(s/cell_units); j=floor(t/cell_units)`；直接点栅格可用 i,j）；可在 ±2 cells 内取最近 **passable** cell 并提示“已吸附”；目标 occupied/unknown → `goal_not_passable`；不在 passable → 提示不可通行。
- 保存 safe_subareas 供“演示起点”：[35,22]（comp0，距 CAM 1.615m；asset `safe_subareas` 记录 414 cells、G0 [93,64]）；点击「安全子区演示」用 start=S0、goal=G0。
- **on-device 验收**：运行时从 occupancy 重算（禁止直接读 `current_path.path_cells`）；可写单测把 scene 的 `current_path` 移除/置空，仍应得到相同路径/指标。
- 已知边界：`unknown` 在 v3 可走但 ESDF 不可走；ESDF 从相机起点拒绝；`r≥0.12m` 对其它起点也按 `edt>r` 判定；`r=0.30m` 是设计参数（不是特定机器人）；米制来自 GT 锚定（UI 标 “GT scale anchor”）。

---

## 5. 坐标/单位速查

```
grid cols=94 rows=89; idx=j*cols+i; cell_units=0.5 VO unit; scale_m_per_unit=0.15971;
cell_m_exact=0.079855 (asset cell_m=0.07985 rounded); origin_world,u,v,up in JSON (VO world).
world_to_cell: s=(p-origin)·u; t=(p-origin)·v; i=floor(s/cell_units); j=floor(t/cell_units)
cell_to_world: p = origin + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v   (ground plane; height via (p-origin)·up)
clearance_m = edt_cells * 0.079855 ; r_cells=3.75677 ; pref=6.75677
```
（`origin,u,v` 与轨迹/`dense.xmesh` 同一 VO world；`up` 是 GT 重力锚定，不是 (0,-1,0)/(0,0,1)。）

---

## 6. 内存 / 耗时预期

- 数据量：state 8366 bytes；EDT `double[8366]` 67 KB；g 67 KB；parent int 33 KB；closed 8 KB；heap：最多几千 entries（若 `Node` 对象 ~48 B → <0.5 MB；数组实现更省）。总计 <1 MB。无大分配，无 GC 压力。
- Python stdlib 参考（host，单次，非 benchmark）：EDT 6–12 ms；6 次规划（ESDF×4 + v3×3 + 平滑）9–21 ms；wall 30–72 ms。
- Android（ARM，JDK PriorityQueue 装箱）：预期 EDT ~1–3 ms、单次 A* ~1–3 ms、总 <20 ms（**未在 API35 实测**；以 android-build 实测为准）。若需极低延迟：扁平 `double[]`/`int[]` + 手写 binary heap（数组 `long[]` 打包 f/g/seq 或自定义索引堆）即可；无需 native/NDK。
- 内存/耗时不是瓶颈；**正确性关键在 EDT 精确性、strict `>`、tie-break/邻居顺序、单位换算**。

---

## 7. 移植陷阱清单（务必对拍）

1. **阈值**：`edt_cells > 3.75677`（strict）；不要 `>=`、不要四舍五入成 3.76 后比较（用完整 double 常量 `(0.30/0.15971)/0.5`）。
2. **单位**：用 `0.5*0.15971=0.079855` 算米；用 `cell_m`=0.07985 会把 6.2547→6.2543（0.0004m 差）但 passable 不受影响。
3. **EDT 是精确欧氏**（Felzenszwalb），不是 8 邻接 BFS/chamfer；否则 0.3388/4.243 对不上。
4. **角点**：对角需两正交邻居 allowed；v3 的切角判定也用 `state!=2`（不是 free）。
5. **tie-break**：heap `(f,g,seq)`；邻居顺序 orth 左右下上，再对角 (左上,右上,左下,右下)；closed-on-pop；`ng < g-1e-12`。若 expanded 不同先检查这些；指标仍对则不算失败。
6. **start 检查在 goal 前**；start_not_passable 时 `expanded=0`、无路径；不要自动改起点。
7. **v3 仅对比**：unknown 1.5×、clearance 0.0799m<r、1 unknown → 必须红色 UNSAFE；默认 ESDF。
8. **平滑审计**：line cells 全部计入 min clearance / unknown（v3 line min 0.0799 vs waypoints 0.1129）；ESDF 平滑须保留 raw min clearance；raw 是验收主指标。
9. **`current_path` 不参与计算**：验收时移除 `current_path` 重算，结果须一致（防“只显示资产路径”）。
10. **NaN/Inf**：g 初始 `Double.POSITIVE_INFINITY`；比较 `ng < g - 1e-12` 对 ∞ 成立；EDT INF=1e9（不是 `Double.MAX_VALUE`，避免 `inf-inf`）；`f[q]+q*q` 不会溢出（double）。
11. **round**：仅显示用；min_clearance_cells 4.2426→4.243；path_length 6.25474→6.2547；不要中间步骤截断。
12. **cell 坐标**：`[i,j]` = `[col,row]`；`idx=j*cols+i`；不是 `(x,y)`。

---

## 8. 验收清单（android-build）

- [ ] 从 3 个 asset 的 `navigation.grid.occupancy` 计算，不读 `current_path`；移除 `current_path` 后结果不变。
- [ ] `edt[2*94+32]=1.4142±1e-3`；`edt[22*94+35]=4.2426±1e-3`；passable 数=717；连通块 414/211/83/9；与 `reconstruction.json.reconstruction.esdf_cells_full_rounded4` 逐格差 ≤1e-3（或与 host asset ≤1e-3）。
- [ ] ESDF S0→G0：`ok`；64 cells；6.2547 m；min clearance 0.3388 m（4.243 cells）；unknown 0；expanded 324（或记录差异）；path cells 与 `expected_vectors.json.path_cells.esdf_s0_g0_cells` 相同（hash `8e25429adb8e834a`）。
- [ ] 相机起点 [32,2]：`state=1 free`，clearance 0.113 m（1.4142 cells）< 0.30 → `start_not_passable`，expanded 0；最近严格可通行 [18,13]，1.4218 m；**不自动改起点**。
- [ ] v3 CAM→S0：32 cells / 2.9386 m / min 0.0799 m / unknown 1 / expanded 237（hash `9f4378d64836a1d5`）；标 UNSAFE。
- [ ] 可选平滑：ESDF 5.9923 m / min 0.3388 m / 0 unknown；v3 2.7347 m / min 0.0799 m / line unknown 0.0571（如差异仅平滑，不阻塞；raw 为准）。
- [ ] 扩展：ESDF S1→G1 23 cells / 2.0214 m / 0.3194 m / 0 unknown / expanded 125；v3 CAM→[18,13] 16 cells / 1.5286 m / 0.0799 m / 1 unknown / expanded 22。
- [ ] 耗时记录（API35）：EDT ms、ESDF A* ms、v3 A* ms、总；与预期同量级；记录 tie-break 是否采用 `(f,g,seq)`。
- [ ] 若与预期不一致：先按 §7 排查；仍不一致则如实记录差异 + 参数（不要改期望值/复制 host 路径）。

---

## 9. 参考文件/复现

```powershell
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py xunjing\slam-research\dense_nav\ondevice_planner\reference_planner.py --strict
# -> ondevice_planner/reconstruction.json (304 KB), stdout summary; exit 0 if 43/43 checks pass
```
- `reference_planner.py`：纯 stdlib；`build_esdf` / `astar` / `plan_esdf` / `plan_v3` / `smooth_esdf` / `smooth_v3` / `path_metrics` / `smoothed_audit` / `build_reconstruction`；可 `import reference_planner` 直接调用/对比。
- `reconstruction.json`：输入 sha、算法参数、完整重建 EDT（rounded4 + sha）、采样、3 scene 的 clearance/path/metrics/asset audit/path 对比、43 项 checks、expected paths/hashes、timings。
- `expected_vectors.json`：紧凑期望值（给 Java 单测）。
- 源资产：`xunjing/android/app/src/main/assets/dense_nav_nearfield/`（与 `dense_nav/out_nearfield/android/` 同名文件 sha 相同）；host 真值 `dense_nav/out_nearfield/android/nearfield_esdf.json`（仅验证）。

*规范 v1.0；2026-12-29。所有数值来自 `reference_planner.py` 独立重算（43/43 匹配 host），非复制路径。*

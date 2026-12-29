# ondevice_planner — 手机端 ESDF/A* 参考实现与基准（task-70 / Round11 C8）

从 Android 近场资产 `navigation.grid.occupancy`（94×89，8,366 cells）**独立重算**精确 EDT/ESDF + clearance-aware A*，复现 host 安全路径，并给出相机起点拒绝、v3 不安全参考与 Java/Kotlin 移植规范。**纯 stdlib**（无 numpy/scipy），不读取 host ESDF 或 asset `current_path` 作为规划输入（只用于事后对拍）。

- **给 android-build**：先看 [ONDEVICE_PLANNER_SPEC.md](ONDEVICE_PLANNER_SPEC.md)（算法定义、tie-break、预期值、Java 陷阱、验收清单）+ [expected_vectors.json](expected_vectors.json)（紧凑测试向量）。
- 完整数据/审计：[reconstruction.json](reconstruction.json)（304 KB）；日志 [reference_run.log](reference_run.log)。
- 参考实现：[reference_planner.py](reference_planner.py)（~600 行，`import` 可用）。

## 快速复现

```powershell
$py='C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py xunjing\slam-research\dense_nav\ondevice_planner\reference_planner.py --strict
# 读 xunjing/android/app/src/main/assets/dense_nav_nearfield/*.json（自动 fallback 到 out_nearfield/android）
# -> 写 reconstruction.json；43/43 checks pass -> exit 0
```

输入只用 3 个 scene 的 `navigation.grid`（occupancy/states/cell_units/scale/origin/u/v/up…）与 `start_cell`、`goal_cell`；`current_path` 与 host `nearfield_esdf.json` 仅在规划完成后做审计/对比。

## 结果（真实重算，`reproduction_all_match = true`，43/43）

**ESDF 从 occupancy 重建**（Felzenszwalb 精确 EDT；`r=0.30m=3.7568 cells`；`passable = state==1 && edt_cells > r_cells` strict）：
- free **1,945** / occupied **3,278** / unknown **3,143**；passable **717**；inflated **1,228**；连通块 **[414, 211, 83, 9]**；max clearance **3.5371 m**。
- 与 host `nearfield_esdf.json`（3 位小数）最大差 **0.000499 cells**；passable 掩码完全一致；EDT brute-force 自检 max err **0.0**。
- 相机起点 [32,2]：state=1 free，**edt 1.4142 cells → clearance 0.1129 m（3dp 0.113）** < 0.30 m → **`start_not_passable`（expanded 0）**；最近严格可通行 [18,13]=**1.4218 m**（17.8045 cells，comp 83，clearance 0.3194m），**不是可吸附起点**。

| 场景 | 算法 | 状态 | cells | 长度 m | min clearance m (cells) | unknown | expanded | 平滑 m |
|---|---|---|---:|---:|---:|---:|---:|---:|
| **safe S0[35,22]→G0[93,64]** | **ESDF** | ok | **64** | **6.2547** | **0.3388 (4.243)** | **0** | **324** | 5.9923 |
| safe 同起终点 | v3 | ok | 59 | 6.0208 | 0.1786 (2.236) | 0 | 164 | 5.7876 |
| **refused CAM[32,2]→S0** | **ESDF** | **start_not_passable** | 0 | — | — | — | 0 | — |
| **v3 CAM→S0** | **v3 allow_unknown** | ok | **32** | **2.9386** | **0.0799 (1.0)** | **1 (3.12%)** | **237** | 2.7347 |
| unsafe scene CAM→S0 | ESDF | start_not_passable | 0 | — | — | — | 0 | — |
| 扩展 N3 S1[20,57]→G1[0,67] | ESDF | ok | 23 | 2.0214 | 0.3194 | 0 | 125 | —（host 1.9165） |
| 扩展 N5 CAM→[18,13] | v3 | ok | 16 | 1.5286 | 0.0799 | 1 (6.25%) | 22 | —（host 1.4597） |

- **路径逐格相同**：ESDF 路径 = `safe` 资产 `current_path.path_cells`（64 cells，sha16 `8e25429adb8e834a`）；v3 路径 = `camera_v3_unsafe` 资产 `current_path.path_cells`（32 cells，sha16 `9f4378d64836a1d5`）。`expanded` 324/237 亦精确复现（依赖 tie-break，见 spec §3.3）。
- **资产 current_path 复核**（用重建 EDT 评估资产路径）：safe 64 cells/6.2547m/0.3388m/unknown 0/`all_cells_passable=true`；v3 32 cells/2.9386m/0.0799m/unknown 1 (3.12%)/`all_cells_passable=false`。→ 资产指标自洽。
- 可选平滑（clearance-preserving；raw 为验收主指标）：ESDF 5.9923m/min 0.3388m/unknown 0；v3 2.7347m/min 0.0799m/line unknown 0.0571。

**重建差异**：无（43/43 checks 全 true）。已知数值注意：① host `esdf_cells` 存 3 位小数 → 最大差 0.000499 cells（属舍入）；② 长度须用 `cell_units*scale_m_per_unit = 0.5*0.15971 = 0.079855`；用资产舍入 `cell_m=0.07985` 会得 6.2543（差 0.0004m）；③ `expanded` 依赖 heap key `(f,g,seq)` + 邻居顺序；若 Java tie-break 不同，长度/clearance/unknown 必须一致，expanded 可不同（记录即可）。

## 文件

| 文件 | 说明 |
|---|---|
| `reference_planner.py` | 纯 stdlib 参考：`edt_1d/build_esdf/edt_selftest`、`astar/plan_esdf/plan_v3`、`smooth_esdf/smooth_v3/smoothed_audit`、`path_metrics`、`build_reconstruction`、CLI（`--strict` 退出码）。 |
| `reconstruction.json` | 输入 sha/锚定 grid、算法、完整 EDТ（rounded4 + sha）、11 个采样、3 scene 的 clearance/path/审计/资产对照、43 项 checks、expected paths+hashes、timings。 |
| `ONDEVICE_PLANNER_SPEC.md` | **android-build 移植规范**：精确 EDT 伪代码、阈值/代价/tie-break/启发式、状态语义、Java 接口建议、内存/耗时预期、12 条陷阱、验收清单。 |
| `expected_vectors.json` | 紧凑测试向量（grid/constants/edt samples/counts/3 scene expected/path hashes/extras）。 |
| `reference_run.log` | 参考运行输出（43/43、timings）。 |

## 状态 / 未做

- ✅ task-70 要求全部：3 资产读取、从 occupancy 重建 EDT/ESDF、A* 8 邻接 r=.30m、S0→G0 复现 64/6.2547/0.3388/0、相机起点 0.113 拒绝 + 最近 strict-passable 距离、v3 unsafe 复现、每 scene 采样/路径/审计/对照、Java 规范。
- ❌ 未在 Android/API35 实跑（由 android-build task-71 / v16.0.0 做）；未移植/修改 Android 源码。耗时是 host Python 单次（EDT ~6–12 ms、全部规划 ~9–21 ms、wall ~30–70 ms），Android 预期见 spec §6。
- ❌ 未做 3D/动力学/多楼层；不改变 host 结果或旧资产（只写 `dense_nav/ondevice_planner/` + 读取资产）。

*host 真值来源：`dense_nav/out_nearfield/android/nearfield_esdf.json`、`nearfield_scene_*.json`（与 Android assets 相同 sha）；所有路径/ESDF 均由本目录脚本独立重算。*

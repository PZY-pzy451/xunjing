# demo_euroc600 — host EuRoC600 loop DB 四件套（task-72/v17 Android JNI 示例输入）

**性质：** 研究/合成演示包（**EuRoC MH01 600 帧 loop DB + baseline 轨迹**；task-49/53 已落盘；**不是真机采集，不含 GT**）。仅用于验证 Android 离线 C++ 回环 JNI 的输入/输出与预期数值；**Android 上不能算 ATE**（无 GT；host GT-only 参考 whole ATE 146.88→40.82 mm，见 `../REPORT_LOOPCLOSURE_CPP.md`，不得当作设备精度）。
**四件套（必须同名同目录，push 到 demoDir）：**

| 文件 | 大小 | SHA256 | 说明 |
|---|---:|---|---|
| `loop_db.bin` | 5,185,000 B | `9e9faa478d484bf6df95738997559968cb8a65e9e3bddfff1ed90768610cc162` | MOEV2LOP v1；98 KFs（95 tracked）/3 segments（600 帧） |
| `frames.csv` | 154,331 B | `e8f7bebb4a0f9e1fc089b87245aa6a6cfb02c02ba0c6a72f64cf80d25a5dcd95` | baseline 600 帧元数据（与 loop DB 同 run） |
| `trajectory_tum.txt` | 59,974 B（556 行） | `b44ccdecea4351c5b465314b9a3c310251b3be380af82dd6e887fe6772f7c364` | baseline T_wc TUM（task-15 SHA；**不是输出**） |
| `calib_used.json` | 523 B | `ccc6fd460eb7a9e083cd3ec29f3cffc38c79e7e95b23883777f68b687d659a06` | geometry_K 标定 |
| 总计 | ≈5.40 MB（`du` 5.5M） | | |

**Host 实测预期输出（`expected/`）：**
- `expected/loopclosure_expected.json`（task-53 host C++ 参考 `loopclosure_cpp.json`，SHA `0884651e…`）与 `expected/trajectory_expected_tum.txt`（556 行，SHA **`4c522f4ba5a89654c8a6f61d08ce1dddd1d354ca2117df6489377bc920ac3aaa`**）。
- **27 loops**（candidate 2603 → verified 47 → accepted 27）；**scales 0:1.0 / 1:0.925577554 / 2:1.73700953**；**cost 2.030398884 → 0.6239106935**；**corrected rows 556**；graph 95 nodes/92 odom/27 loop；loop_db_kfs 98/tracked 95；optimized true；**host runtime 25.36 s（task-53）/ 25.30 s（task-72 重测）**，wall 25.32 s，user 31.16 s（123% CPU），peak RSS 26,200 KB。
- **task-72 重测（仅 2 个库源 + 本四件套，host runner）**：`trajectory_tum.txt` SHA 与 expected **完全一致**；`loopclosure_cpp.json` 与 expected 仅 `runtime_ms` / `output_trajectory`（路径）不同（内容/顺序一致）；`runtime_ms 25299.726`。
- **设备实测（v17, OpenCV 4.10, task-73 回传）不是 27**：**70 loops / verified 267 / cost 8.9947→4.2199 / scales .9358,1.8776 / GN18 / 556 行 / 73.5–74.4 s / TUM `0d70305b…`（两次同 SHA）**；candidate 2603 / KFs 98/95 / 556 行相同；差异起于 ORB+PnP-RANSAC（host OpenCV 4.2: 47 verified/27 accepted vs device 267/70）→ 平台版本差异。**host 27/scales .9256,1.7370/cost 2.0304→.6239/TUM 4c522f4b… 仅是 host OpenCV 4.2 参考，不应写成设备预期**。GT 离线研究：70/70 true loose、36 strict、0 false、Sim3 ATE 53.7mm（仅离线；设备无 GT）；不是假闭环/不是 host 复现；`host_match=false`。详见 `../V17_DEVICE_RESULT_ADDENDUM.md`。
- 设备输出路径字段会变（`<outDir>/...`），不要按 host 路径断言。逐条 loops 在内层 `result_json`/`loopclosure_cpp.json`（外层无 `loops[]`；android-build v17 已加内层回退）。
- **push 示例**（路径按你 App 的 files 目录调整）：
  ```bash
  D=/sdcard/Android/data/com.xunjing.slam/files/loop_closure_demo
  mkdir -p "$D"; adb push loop_db.bin frames.csv trajectory_tum.txt calib_used.json "$D/"
  adb shell ls -l "$D"   # 5 files? exactly these 4
  ```
  App 端：`File demoDir = new File(getExternalFilesDir(null), "loop_closure_demo"); File outDir = new File(getFilesDir(), "loop_closure_out"); outDir.mkdirs();`
  后台线程调用 `LoopClosureNative.nativeRunLoopClosure(demoDir.getAbsolutePath(), outDir.getAbsolutePath())`；解析返回 JSON；输出写 `outDir/{trajectory_tum.txt, loopclosure_cpp.json, frames.csv, calib_used.json}`。
- **校验（设备，无 GT）**：外层 `ok=true`；**以设备实际值为准**：OpenCV 4.10 设备实测（v17）`accepted_loops=70`、`verified_pairs=267`、`cost 8.9947→4.2199`、`scales .9358/1.8776`、`GN18`、`corrected_rows=556`、`runtime_ms` 73.5–74.4 s；`candidate_pairs=2603`、`loop_db_kfs=98`、`tracked_kfs=95` 同 host。**不要断言 27/.9256/1.7370/2.0304→.6239/TUM 4c522f4b（host OpenCV 4.2 参考）**；`host_match=false` + 差异说明；`outDir/trajectory_tum.txt` 556 行；逐条 loops 从内层取。**不要称 ATE/精度**（设备无 GT；host 40.82mm、设备离线研究 53.7mm 均仅参考）。
- 其他：`expected/summary_expected.json`、`expected/expected_jni_response_example.json`、`SHA256SUMS.txt`、`expected/SHA256SUMS.txt`。

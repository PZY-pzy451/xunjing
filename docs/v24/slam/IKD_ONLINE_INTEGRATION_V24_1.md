# v24.1 — ikd-Tree 接入在线单目/VIO 主循环（增量地图点索引）

**日期**：2026-12-30｜**版本**：v24.1.0 / code34（在 v24.0.0 上追加）
**背景**：v24.0.0 的 `mono_vo_ikd_index.h` 只是 standalone host 验证、未接主流程。v24.1 把它真正接入 `mono_slam_jni.cpp` 的每一帧输出路径。

## 改动（`mono_slam_jni.cpp` + CMake include path）

- `EngineHandle` 新增 `MonoVoIkdIndex ikd`、去重 `ikdPointIds`、累计统计。
- **每帧** `nativeProcess()` 拿到 `MonoVoOutput` 后，对真实 `map3d` 中**新出现的点**（按 `mp.id` 去重）：
  - 校验有限值 → `insertBatch` 增量插入 ikd-Tree；记录 `ikd_insert_ms_total`。
  - 若本帧 `pose_valid` 且树非空：用当前相机位置 `t_wc` 做 **kNN k=8** 查询（实际使用一次空间查询；记录 `ikd_knn_queries/ikd_knn_ms_total`）。
  - 每帧日志 `IKD_INDEX frame=... active=... inserted=... batch=... insert_ms_total=... knn_q=... knn_ms_total=... height=... rebuilds=...`。
- `resets_total` 变化（重定位/RESET）或 `nativeReset` 时清空索引并重建；`ikdPointIds` 同步清空。
- `nativeSlamStatsJson` 新增字段：
  `ikd_enabled, ikd_active, ikd_inserted_total, ikd_insert_ms_total, ikd_knn_queries, ikd_knn_ms_total, ikd_height, ikd_rebuilds, ikd_last_batch`。
- CMake：`mono_slam` include 增加 `third_party/slam/include`（ikd-Tree 头）。无新源文件、JNI 原方法签名不变。
- **边界**：现有 mono_vo 地图/BA/重定位/回环仍用自己的数据结构与决策；ikd-Tree 是**在线增量空间索引 + kNN 探针**，**尚未用于重定位候选/规划/ESDF 决策**，也不替代 BA。线程安全同 ikd（单 VO 线程内使用）。

## 实测（API35 x86 AVD，v24.1 bench 24.1.0-x86_64-bench）

- 安装后 Core→采集建图→双传感回放（239帧，EuRoC 回放）：
  - 起始：`IKD_INDEX frame=4 active=157 inserted=157 ...`
  - 结束：`IKD_INDEX frame=238 active=3215 inserted=3215 batch=9 insert_ms_total=22 knn_q=235 knn_ms_total=7 height=16 rebuilds=412`
  - 最终 `STATS` 尾部：`"ikd_enabled":true,"ikd_active":3215,"ikd_inserted_total":3215,"ikd_insert_ms_total":22,"ikd_knn_queries":235,"ikd_knn_ms_total":7,"ikd_height":16,"ikd_rebuilds":412,"ikd_last_batch":9`
  - 同期 `RETURN frames=239 tracked=235 ready=200 fused=199 depth=30 loops=11 imu=2383 drops=0`。
- 说明：3215 与 Stream VIO 保存的真实地图点数一致；每帧新增点增量插入，不重建整树；kNN(8) 235次共7ms（AVD 计，含计时轮询误差）；ikd 的 `rebuilds` 是内部 alpha 平衡重建计数（随机/增量插入下多，属 ikd 设计）。
- 日志：`xunjing/android/build-logs/v24/device-run/08-ikd-stream-logcat.txt`、`08-ikd-stream-logcat-stop.txt`、截图 `08-ikd-stream.png`。

## 未测/限制
- arm64/Mi8SE、API29 真机未测；AVD 数字不代表真机耗时。
- kNN 只作为在线查询探针，**未参与位姿估计/回环/规划**；若要 ikd 驱动重定位/ESDF 需下一步接入并做精度/性能对比。
- 不改变 v24 其他限制（tbc、真实标定、在线回环、DA V2 设备等）。

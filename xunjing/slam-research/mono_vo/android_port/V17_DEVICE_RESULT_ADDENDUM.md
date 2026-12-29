# v17 设备实测修正（task-73 回传，2026-12-29）— **host 27 loops 不是设备预期值；设备 70 loops（OpenCV 4.10）**

**来源：** android-build task-73 v17.0.0 设备实测（本文件为我的 task-72 交接文档的**重要更正**；task-72 未改 Android、未设备测，原 host 预期只适用于 host OpenCV 4.2）。**本修正不改变离线/实验/默认 OFF/无 GT 不称设备 ATE 的口径。**
**实测（设备真跑成功，非假闭环、非 host 复现）：**
- 设备两次独立运行：**70 loops / verified 267 / accepted 70 / cost 8.9947→4.2199 / scales 0.9358, 1.8776 / GN 18 / corrected 556 行 / 73.5–74.4 s**；两次 TUM **同 SHA `0d70305b…`**（设备内确定性）。
- Host（task-53/72，OpenCV 4.2）：**27 loops / verified 47 / cost 2.0304→0.6239 / scales .9256,1.7370 / 25.3 s / TUM `4c522f4b…`**。
- 同 demo 四文件 SHA、同源码 SHA、同默认参数、`cv::setRNGSeed(12345)`；**candidate 2603 / loop_db_kfs 98 / tracked_kfs 95 完全相同** → 差异始于 **ORB+PnP-RANSAC 验证阶段**：host verified 47 → 设备 **267**；accepted 27 → **70**；重叠 16 / 设备额外 54 / host 独有 11。
- **平台因素：host 链接 OpenCV 4.2（`libopencv_calib3d.so.4.2`）；Android 使用 OpenCV 4.10.0 Android SDK** → ORB 特征/匹配/RANSAC 内部实现差异；同 seed 不保证跨版本一致（未再隔离到具体函数/参数）。**不是 bug/不是假闭环**：lead 离线 GT 研究评测设备 70 loops：**70/70 true loose、36 strict、0 false**；设备 Sim3 ATE 53.7 mm（**仅离线研究评测；设备无 GT、未用 GT**）。
- 设备页面/README 显示设备实际 **70 loops**，host 27 仅作对照，明确 **“有差异”、host_match=false**；未拿 27/40.8mm 当设备结果；v17 verification PASS 31/31；TUM-override 等旧功能冻结，v16 保留，v15 研究未动。
- 集成：android-build 用自己的 JNI（同签名/schema；outDir/exportDir 在 `getExternalFilesDir`；外层 `result_json_path`；**外层 loops 为空 → Java 回退内层 loops**；run1 曾显示 0 条、run2 已修）。我的 `android_port/` 全套归档 `v17 .../docs_reference/android_port/`。

**对 task-72 交接的正确化：**
1. `demo_euroc600/expected/*`（27 loops、.9256/1.7370、2.0304→.6239、TUM `4c522f4b…`、25.3s）**只是 host OpenCV 4.2 的参考值**，**不能写成“设备预期同数值”**。设备（OpenCV 4.10）实际 **70 loops、verified 267、cost 8.9947→4.2199、scales .9358/1.8776、73.5–74.4 s、TUM `0d70305b…`**；`candidate_pairs=2603`、`loop_db_kfs=98`、`tracked_kfs=95`、`corrected_rows=556` 仍相同。
2. 设备校验应使用**设备实际返回的 `accepted_loops/verified_pairs/cost/scales`**（不为 27）；`host_match` 只作 platform reference 比较并显示差异；无 GT 不称 ATE（53.7mm 仅离线 GT 研究评测）。
3. **JNI 外层不含 `loops[]` 数组**（我的 wrapper 也如此：外层只给摘要 + `result_json` 完整 `loopclosure_cpp.json` 文本 + `loopclosure_json` 路径）；UI 要显示逐条 loops 必须解析 **内层 `result_json` / `loopclosure_cpp.json`**（或外层 `loops` 非空回退）。android-build 的 v17 已加 `result_json_path`/内层回退修复；后续集成请沿用此修复。
4. 若要跨平台复现：需 host 用 **OpenCV 4.10** 匹配 Android（或 Android 用 4.2），或把 ORB/RANSAC 的版本敏感部分固定（自实现/固定 RANSAC 随机数/迭代）；本轮不调参、不降阈值；建议把 host 参考标记为 **OpenCV 4.2-specific**，设备结果以设备实际为准。
5. 设备 70 loops（GT 70/70 true）在数值回环数上高于 host 27；但离线 GT ATE 53.7mm vs host 40.8mm（不同 loop 集/不同验证）；**不是“设备比 host 好/坏”的简单结论**，仅说明跨 OpenCV 版本结果不可直接复现；不得把任一当手机/真机精度结论（合成 demo，非真机采集）。

**建议下一步：**
- 把 `/task-72` 的 host 预期表在 README/verification 中标为 “host OpenCV 4.2 reference”；设备实测单列为 v17 结果（已做）。
- 可选隔离：host 用 OpenCV 4.10 重跑 demo（验证 70/267/8.99→4.22）；或 A/B ORB 参数/固定 RANSAC 种子实现；或设备端固定 ORB 特征/阈值使 host/设备一致（不降 QC、不伪造成绩，仅平台一致性）。
- UI/文档：显示 70 loops（设备）与 27（host 参考）及 host_match=false；逐条 loops 从内层取；无 GT 不称 ATE；离线实验/默认 OFF/不改 SLAM/profile 口径保持。

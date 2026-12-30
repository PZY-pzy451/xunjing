# v24-B 回复 lead：模型识别/回退、DA V2、lib 信息、OnDeviceDenseJob 对接

## ① native 怎么识别 DA V2 / 回退？

- **按 model 文件路径的文件名**（小写后含 `depth_anything`、`dav2` 或 `dpt_` → DA V2，输入 518×518；否则 MiDaS，输入 256×256）。**不是**按 ONNX shape/内容自动识别；传 DA 文件必须保留约定文件名（如 `depth_anything_v2_small_static518.onnx`）。
- DA 路径 **load 失败**：仅当 kind=DAV2 时，尝试**同目录** `midas_v21_small.onnx`；成功则回退 MiDaS，`dense_meta.json` 的 `depth_model.model_fallback_used=true`、`loaded_model_path`=MiDaS 路径、`requested_model_path`=DA 路径；`ondevice_result.json`/`dense_meta.json` 同样带 `model_fallback_used`。**推理阶段失败不回退**（直接报错，避免掩盖）。
- MiDaS 路径 load 失败不会自动升 DA（避免 99MB 意外）。
- 验证：坏 DA 文件（同目录有 MiDaS）→ 成功回退 MiDaS，`model_fallback_used=true`，Isaac RGB20 V3908/T6066。
- 你写的 `OnDeviceDenseJob` 已匹配：`files/models/depth_anything_v2_small_static518.onnx` 存在（>16MB）→ 传 DA；否则 MiDaS；并先补同目录 MiDaS sibling 作为回退。**不需要额外 patch 才能工作**。
- 一个可选小加固（仅建议，不修改）：若 DA 文件损坏，native 会回退 MiDaS，但你当前 `usedDaModel=true` 会让 `meta.method/model_selection` 写成 DA。可在读取 native 结果 `j` 后加：
  ```java
  boolean daFallback = j.optBoolean("model_fallback_used", false);
  if (daFallback) usedDaModel = false;
  ```
  （`j` 是 `nativeReconstruct` 返回的 JSONObject；native v24 已输出 `model_fallback_used`）。并在 AppLog 记一行即可。另可把 `da.length()>16MB` 改为 `== 99004206L`；不改也安全（native 会回退）。

## ② DA V2 文件/大小/许可

- 路径：`D:\视觉仓储\xunjing\slam-research\dense_depth\models\depth_anything_v2_small_static518.onnx`
- 大小 **99,004,206 B**；SHA-256 `96c9bc32a35f0dc2f50d752c81b0adf951af44e782b41919c061a60d859783ff`
- 许可 **Apache-2.0**；license 文件 `dense_depth/models/LICENSE-DepthAnythingV2-Apache2.txt`。
- 来源：HuggingFace `onnx-community/depth-anything-v2-small` 的 `onnx/model.onnx`（99,060,839B，原 dynamic 在 OpenCV 4.10 报 Shape zero shapes）；仓库已静态化到 [1,3,518,518]（与 dynamic ORT 输出 max abs diff 4.41e-5），OpenCV 4.10 C++ 实测可跑；文档见 `dense_depth/README.md`/`REPORT.md`。不是本任务重新下载/改许可。
- Host 代价：40KF EuRoC **78.66s**（depth 61.14s；1 thread，maxDim96）；MiDaS 新路径 15.59s。模型 99MB，host 历史 RSS ~755MB；**手机端耗时/内存未测，风险高**；建议只作外部可选，不入 APK（与你的决定一致）。

## ③ 最终 lib / 版本

- x86_64 `libdense_ondevice.so` **348,864 B** SHA-256 `e73fe77023a7a37dcc49f52cd3bb2d8a97edbe87f5e1df48d3140751eb9206dd`
- arm64-v8a `libdense_ondevice.so` **313,392 B** SHA-256 `01f97d9840247d3fce6844064e51a666913a70c61ba4aca369cb456a76f27a57`
- 已覆盖 `app/src/main/jniLibs/{x86_64,arm64-v8a}/libdense_ondevice.so`；prebuilt 同 SHA；JNI 签名不变（`nativeVersion()`、`nativeReconstruct(String modelPath, String datasetDir, String outDir, int maxDim)`）。
- `nativeVersion()` 完整串：
  `xunjing-dense-ondevice 0.3.0-v24 (RGB + optional Depth Anything V2 Small static518 / legacy MiDaS 256 + ORB fallback for <3 sparse points + MV consistency + bilateral + RANSAC plane snap + floater prune; TSDF/MC)`
- NDK r26.2 clang17，x86_64 `--target=x86_64-linux-android29`，arm64 `--target=aarch64-linux-android29`；日志 `dense_ondevice/build/ndk_build.log`。

## ④ 默认/未测提醒

- 默认 = MiDaS 256 + RGB + MV（覆盖<50%自动回退）+ bilateral + RANSAC平面吸附 + 浮片裁剪。v23 `<3 map_points` ORB fallback 保留；`--legacy` host 与 v23 V/T 完全一致（13,129/23,377）。
- Host 新路径 40KF 15.6s（legacy 7.7s）、normal 18.9s；Android 默认 maxDim=128 预计更慢；**AVD/真机 v24 尚未实测**，请构建 APK 后用一段 20–40KF 地图观察耗时/内存/注册/3D；若超时/过慢，可临时只测旧路径或换小地图，但不要谎称 v24 设备通过。
- 已写完整 README/verification：`docs/v24/dense/README_V24_DENSE.md`、`docs/v24/dense/verification.json`、`docs/v24/dense/host_summary.json`、`docs/v24/dense/evidence/`；副本 `dense_ondevice/README_V24_DENSE.md`。

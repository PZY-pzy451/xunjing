# 寻径 · 视觉仓储

原生 Android 仓储应用与视觉导航研究。当前实验版为 v19.0.0，稳定演示版为 v8.0.0。近场规划使用内置离线地图，尚未完成真机实时导航验收。

- [v19 实测报告](docs/bc19/002-report.md) · [当前进度](docs/progress.md) · [工作记录](docs/README.md)
- [Android 工程](xunjing/android) · [v18 验证说明](xunjing/android/README_V18_ONDEVICE_ESDF_GOALSELECT.md)
- [仓储算法内核](xunjing/algorithm-core) · [视觉算法研究](xunjing/slam-research) · [标定工具](xunjing/calibration)
- [研发报告](视觉仓储_双目惯性SLAM预研) · [开发计划](视觉仓储_Android30天开发计划)

使用 Android Studio 打开 xunjing/android。发布签名需自行配置 keystore.properties 或 XUNJING_KEYSTORE、XUNJING_STORE_PASSWORD、XUNJING_KEY_ALIAS、XUNJING_KEY_PASSWORD。密钥和本机配置仅保存在本地。

仓库包括应用内置模型、演示资源和原生库。完整数据集、原始手机采集、外部工具链、历史 APK 和训练输出留在本地。部分研究脚本需要额外数据和依赖。

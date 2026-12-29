# v22 evidence index

- README_V22_UNIFIED_WORLD.md — 主报告（构建/实测/未测/边界）
- verification.json — PASS 20 / FAIL 0 / NOT_TESTED 列表
- BUILD_INFO.json — 版本、构建哈希、被测 bench 哈希时间线
- SHA256SUMS.txt — 本目录所有文件 SHA-256
- preview/ — 13 张预览（文件名见 README §6）
- device-run/ — 全部 API35 截图、UI XML、logcat、拉取文件（world_pull/、loop.json.final、hosttest-result.txt）
- scripts/ — stage1..stage10 复现脚本、v22_ui_lib.py、hosttest/、finalize_v22.py
- source/ — WorldStore/WorldMapActivity/WorldDetailActivity/World2DView 全文，修改文件当前版本，git diff 补丁/stat/status
- benchmark/ — x86 bench APK + 构建日志

说明：v22 UI 测试在逐次修复的 bench 构建上进行；最后一个安装到 AVD 的 bench 为 0c2d2aaf…；最终 bench 2c31b267… 只在 host JVM 22/22 通过后冻结，未再上 AVD。

# v19 复现与证据索引

[实测报告](002-report.md) · [24 项验收](verification.json) · [两组设备回环](loop29.txt) / [API 35](loop35.txt) · [VIO 和静态采集](trajectories_phone.json) · [深度](refine_summary.md) · [语义](warehouse.json) · [地图扰动](sensitivity.json)

## 运行条件

Windows 路径以项目根目录为准。Android 侧 JDK 21、Gradle 8.7、SDK 35、Build Tools 35.0.1、NDK 26.2.11394342、CMake 3.22.1。签名凭据与 SDK 留在本机。主机复测使用 Python 3.13、NumPy、SciPy、Pillow、trimesh 5.2.6、opencv-python-headless 5.1.0.95。SDK 工具位于 .toolchains/sdk。命令从项目根目录运行。先把附件中的研究输入按相对路径解压，另备原始 EuRoC MH01、Isaac P0 深度和标注、原始手机包及相机档案。原始手机照片和完整数据集不随 Git 分发。

## Android

在 xunjing/android 下分别执行以下构建，每次先复制 app/build/outputs/apk/release/app-release.apk，再进行下一次构建。验证脚本读取根目录「视觉仓储_手机采集APK/v19.0.0-bc」中的 xunjing-v19-arm64-v8a.apk 和 xunjing-v19-x86_64.apk。

~~~powershell
.\gradlew.bat :app:assembleRelease
.\gradlew.bat :app:assembleRelease -PbenchX86
~~~

设备脚本仅供专用 x86_64 AVD。API 29 对应 emulator-5560，API 35 对应 emulator-5562，均为 1080×2340。先启动指定模拟器并等待系统启动完成。脚本会覆盖安装同包名应用、授予测试权限，并写入样例与测试结果，勿指向日用手机。API 35 本机网络模拟进程写入默认临时目录失败，实测启动使用独立 LOCALAPPDATA、TMP、TEMP，关闭 WiFiPacketStream、VirtioWifi、Wifi 和 Vulkan。应用推理离线完成。

~~~powershell
python docs/bc19/device.py 29
python docs/bc19/loop.py 29
python docs/bc19/device.py 35
python docs/bc19/loop.py 35
python docs/bc19/verify.py
~~~

脚本按本机布局进入「更多」，若处于菜单可用 device.py 35 more；已进入仓库页可用 device.py 35 resume。loop.py 从仓库页返回主界面后运行。24 项仅验证包完整性、演示回归与数值一致性。首轮 API 29 读取标签失败，Android 将 .gz 解压去后缀，改用 .mask 后重新构建两包并验证压缩内容。

## 主机研究

~~~powershell
$env:PYTHONUTF8=1
$s='xunjing/slam-research'
python docs/bc19/rescore.py
python docs/bc19/warehouse.py
python $s/vio_calib/scripts/calibrate_cam_imu.py --out docs/bc19/calibration_summary.json
python $s/vio_calib/scripts/calib_translation_align.py --calib-json docs/bc19/calibration_summary.json --vins-vio $s/vio_calib/results/full_clean_tdonly/vio.csv --out docs/bc19/translation_summary.json
python docs/bc19/config.py
wsl -d Codex-Calib-Noetic-20261109 -u root -- bash docs/bc19/replay.sh
python docs/bc19/score_phone_vio.py
python $s/dense_nav/scripts/vio_grid.py
python docs/bc19/sensitivity.py
~~~

WSL 环境需已构建 VINS-Fusion 和 ROS Noetic。回放使用独立 ROS 端口 11419。首次运行目录 /root/vio_calib_runs/bc19_est_rt 已有实测记录，重复实验请在副本中为 replay.sh 和 estimated.yaml 指定一致的新目录并保留原始证据。主机时间调度和并发影响轨迹与耗时。grid 脚本使用原 full_clean_tdonly，未采用误差更高的新外参。变更资产后需重建并重新验证 Android。

补充资产包保存训练检查点、模型元数据、离线网格与深度、回放输入和评测所需的冻结轨迹。代码包另有实际部署的 ONNX、三张测试图及其标签、VIO 栅格、回环数据库和 JNI 依赖。所有业务外的真实原始采集仍保存在本地。

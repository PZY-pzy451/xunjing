# 手机相机标定 v0.1｜已实现首轮标定算法与自测，等待你的实拍照片

## 0. 电脑屏幕拍摄采集（按用户确定方式，API已就绪）

已生成当前主机分辨率2560×1440的全屏图案并实际检测通过：
- [ChArUco屏幕图案](<screen_patterns/charuco_screen_14x8_2560x1440.png>)：14×8方格、DICT_4X4_100；标定工具板型`charuco_screen_14x8`。测试图检出**91个角点**。
- [棋盘格屏幕图案](<screen_patterns/checkerboard_screen_13x7_2560x1440.png>)：外格14×8、内角点13×7；板型`checkerboard_screen_13x7`。
- 全屏查看程序：[show_screen_pattern.py](<show_screen_pattern.py>)。Windows运行：`D:\DevEnv\TFT_Lens\runtimes\python313\python.exe D:\视觉仓储\xunjing\calibration\show_screen_pattern.py`；按`1`显示ChArUco、`2`显示棋盘格、`ESC`退出。全屏2560×1440，隐藏光标；拍摄时保持该窗口在前台。
- 手机用要标定的后摄拍摄电脑屏幕20–30张（多角度/距离/覆盖四角）。屏幕照片可能有摩尔纹/刷新条纹/反光：优先ChArUco；推荐手机与屏幕保持约30–60cm、无需拍出显示器边框之外；手机对焦屏幕图案，曝光避免白格过曝；若出现彩色条纹/过曝可改变距离/角度或在手机专业模式调快门（如1/60–1/120s），整组保持同一屏幕亮度/同一镜头/分辨率、不缩放/不美颜/不用HDR多帧。屏幕高亮会使手机对焦/曝光变化，锁定AE/AF更好。
- 标定API：`python3 /mnt/d/视觉仓储/xunjing/calibration/calibrate_phone.py --input ...照片目录 --output ...结果目录 --board charuco_screen_14x8`。屏幕的`square_mm=25`是名义值：单相机内参/畸变以像素/角点几何求解，均匀尺寸缩放不影响K/D；屏幕照片仅用于求单相机内参，不用于测量物理尺寸/外参。
- 屏幕拍摄精度通常不如优质哑光实体A3板；工具仍会逐图RMS/留出验证/质量门，若RMS高/检测不足应重拍或改用实体板，不能降低门槛。当前测试只验证了生成的屏幕图案可检测，真实手机拍摄质量待你提供照片后评测。

**当前完成的不是“等你拍完我才写工具”，而是工具已写好、已在已知真值的合成带畸变棋盘格图上通过端到端验证；后续你只需按下面要求拍板子照片，我即可用同一工具产出相机内参和畸变。**

> **精度优先的最终选型（2026-12-27）：使用实体打印的哑光刚性 ChArUco 板，首选A3（10×7格、方格40mm、DICT_4X4_100），不要用电脑屏幕作为最终高精度标定源。** 屏幕方便，但LCD像素栅格/摩尔纹/背光频闪/反光/视角色偏会降低角点质量；打印在哑光纸/哑光膜并贴在硬板或铝板上更稳。A3是首选；只有A4家用打印机时用修正后的A4 ChArUco（30mm方格）也可，但A3大格更能发挥手机高像素、降低角点定位噪声。ChArUco比普通棋盘格更能抗局部遮挡/反光，亚像素角点精度高；实体板优于屏幕。

## 1. 现在就可以用的文件

- 标定算法：[calibrate_phone.py](<calibrate_phone.py>)（Python3＋OpenCV，WSL Ubuntu20.04/OpenCV4.2实测）
- **首选高精度实体板（A3横向300dpi）**：[ChArUco A3 PDF](<boards/charuco_10x7_40mm_A3_300dpi.pdf>)｜[PNG](<boards/charuco_10x7_40mm_A3_300dpi.png>)：10×7方格，**每格40mm**，标记30mm，DICT_4X4_100；打印后工具板型用 `--board charuco_a3_10x7_40mm`。已用实际生成板图检测：54个ChArUco角点全部检出（平面无畸变测试图；尚非实拍精度）。
  建议到图文快印店用哑光纸/相纸打印A3后裱在平整（约3–5mm）铝板、亚克力或KT板上，表面尽量低反光。若只能A4打印，用修正后A4 ChArUco备选（已校准方格精确30mm）。
  - 备选A4：[ChArUco A4 PDF](<boards/charuco_8x5_30mm_A4_300dpi.pdf>)｜[PNG](<boards/charuco_8x5_30mm_A4_300dpi.png>)：8×5方格，方格30mm，标记22.5mm，字典DICT_4X4_50（`--board charuco_8x5_30mm`）。
  - [Checkerboard A4 PDF](<boards/checkerboard_8x5_30mm_A4_300dpi.pdf>)｜[PNG](<boards/checkerboard_8x5_30mm_A4_300dpi.png>)：9×6方格，**内角点8×5**，每格30mm
- 生成脚本：[make_boards.py](<make_boards.py>)；合成测试生成器：[tests/generate_synthetic_checkerboard.py](<tests/generate_synthetic_checkerboard.py>)
- 自测结果：[report.md](<testdata/selftest_checkerboard_result/report.md>)；机器可读：[calibration.json](<testdata/selftest_checkerboard_result/calibration.json>)；YAML：[camera_matrix.yml](<testdata/selftest_checkerboard_result/camera_matrix.yml>)；最优角点叠加图目录见 `testdata/selftest_checkerboard_result/overlays/`。

### 自测可复核结果（2026-12-27）

合成真值：1280×960，fx=1035.0,fy=1038.0,cx=641.3,cy=476.8；畸变k1=-0.145,k2=0.036,p1=0.00045,p2=-0.00032,k3=-0.0025；20张不同姿态带畸变棋盘格（非真实拍摄，仅测工具）。

- 工具结果：**20/20检测，quality=good，整体重投影RMS=0.06385px；80/20留出验证平均RMS=0.05679px、最大=0.07779px。**
- 恢复fx=1035.2912（相对误差0.028%）、fy=1038.3337（0.032%）、cx=641.4890（误差+0.189px）、cy=476.9831（+0.183px）。说明内参估计流程正确。
- 畸变高阶项在合成图上与真值有差异（k2/k3），重投影仍极低；真实手机需以实拍留出/独立照片验证，不能把合成RMS当真实手机精度。

## 2. 打印标定板（只需做一次）

1. **首选打印A3 PDF**（若自己只有A4，选A4 PDF）。用激光/喷墨/图文店哑光打印，缩放选 **“实际大小/100%”**，关闭“适合页面/缩放以适合”；**不要用屏幕拍照作为最终高精度数据**。板面裱平在硬质平整板（铝板/亚克力/KT板），避免弯曲、鼓包、强反光；推荐哑光膜。
2. 打印后拿尺量：**A3首选每个方格应约40.0mm**（整排10格约400mm）；A4每个方格约30.0mm（整排8格约240mm）。若实际为s mm，请告诉我实测值，用 `--square-mm s` 传入；ChArUco标记与方格比例固定0.75，若等比缩放marker也是0.75s。**务必用同一块板/同一缩放比例**。
3. 只使用一块板完成一组标定，不中途换屏/换打印尺度。板面保持平整、清洁；表面覆哑光膜时注意反光。

## 3. 你只需要这样用手机拍照

**设备/设置：** 使用需要标定的那只后置主摄像头，关闭人像虚化、美颜/滤镜、夜景/HDR多帧增强、数码变焦；默认自动对焦、闪光灯关；用最高原生分辨率或固定一个常用分辨率均可，但**同一组照片分辨率与宽高比必须一致**。不要用自拍镜像。后期标定参数只对应这一只镜头这个分辨率；切换镜头/广角必须重新标定。

**拍多少、怎么拍（手机相机标定内参/畸变，建议20–30张）：**
- 先拍到整块板（检查阶段推荐），板在画面中占约30%–70%，四周留白；正对约0°拍1–2张。
- 左右倾斜各10°、20°、30°，上下俯仰各10°、20°、30°；再绕光轴旋转±15°、±30°。倾斜是给焦距/径向畸变信息，不要只拍正对。
- 让标定板出现在画面中心、上/下/左/右/四角，覆盖整个视野（棋盘格必须整块入镜才能检测内角点；ChArUco允许部分遮挡/裁边，但仍建议先整板）。
- 距离近/中/远各若干（例如板宽占画面约1/3、1/2、2/3），不要全程同一距离。
- 每张静止0.3秒以上再拍，避免运动模糊；对焦清楚、角点锐利；光线均匀，避免黑白格过曝/死黑、反光斑和强阴影。若手机能锁AE/AF更好。
- **不要用截图、微信压缩图、扫描件或裁切图**；用原生相机JPEG/PNG；不要HEIC（先相册导出JPEG/PNG）。原图不要缩放/美颜/加滤镜。
- 可检查：角点检测不清楚的照片会被工具记入失败列表；建议多拍几张备份。

**ChArUco vs 棋盘格 vs 屏幕：** ChArUco对局部遮挡/反光更稳、推荐；棋盘格更传统、打印简单。两者都支持，选一种拍即可，不要混在同一标定组。电脑屏幕显示只用于快速预习/临时检查，不作为最终高精度标定质量依据；即使屏幕拍了可用，也优先实体A3板。

## 4. 你交给我时的目录形式

在本工作区创建你的会话目录（示例）：

```text
xunjing/calibration/inbox/2026-12-28_我的手机型号/
  01.jpg
  02.jpg
  ...（20–30张原图）
  拍摄说明.txt   # 手机型号/使用主摄/分辨率/打印方格实测mm/ChArUco或棋盘格
```

告诉我该目录与板型/实测边长即可；或自行在WSL运行（当前机器已配好OpenCV4.2）：

```bash
# 推荐ChArUco（内置板）
python3 /mnt/d/视觉仓储/xunjing/calibration/calibrate_phone.py \
  --input /mnt/d/视觉仓储/xunjing/calibration/inbox/你的会话目录 \
  --output /mnt/d/视觉仓储/xunjing/calibration/results/你的会话名 \
  --board charuco_a3_10x7_40mm

# 棋盘格（若实测方格不是30mm，加 --square-mm 你实测的值）
python3 /mnt/d/视觉仓储/xunjing/calibration/calibrate_phone.py \
  --input /mnt/d/视觉仓储/xunjing/calibration/inbox/你的会话目录 \
  --output /mnt/d/视觉仓储/xunjing/calibration/results/你的会话名 \
  --board checkerboard_8x5_30mm --square-mm 30.0
```

Windows PowerShell 调WSL可写 `wsl.exe -d Codex-Calib-Noetic-20261109 -- python3 ...`。输入路径使用 `/mnt/d/视觉仓储/...`；输出不要是只读共享或OneDrive未同步路径。工具默认自动鲁棒剔除重投影异常图；可 `--no-outlier-rejection` 关闭，`--model rational` 试8参数模型（需更多图，默认标准）。退出码0=good/acceptable；3=检测不足；4=质量不达标。**质量不达标就补拍，不强行把参数当可用。**

## 5. 输出与验收标准

工具输出：`calibration.json`（K/D/RMS/每图误差/留出验证/板型/分辨率/警告）、`camera_matrix.yml`（可直接被OpenCV/ROS/自研读取）、`report.md`、`overlays/`（角点图；绿=参与标定，红=鲁棒剔除）。

- 图片检测成功建议≥15张、至少覆盖多个倾斜/旋转/距离/位置；核心采用图片≥12张。
- 内参固定后整体重投影RMS≤0.5px、留出验证也合理→good；≤1.0px→acceptable，否则poor需补拍/检查打印尺寸/对焦/运动。
- 输出只对应当前镜头+当前分辨率+当前对焦范围（手机定焦通常稳定）。若以后换主摄/超广角/不同分辨率，需重新标定。 
- 对真实任务还要用未参与标定的新照片检查角点重投影与PnP位姿稳定性；最后才喂给SLAM/深度/UI。

## 6. 必须说清：仅靠棋盘格照片能完成哪些标定

| 参数 | 单镜头拍棋盘格/ChArUco照片能否得到 | 说明 |
|---|---|---|
| 单相机内参fx,fy,cx,cy、径向/切向畸变k1,k2,p1,p2,k3 | **能**（本工具已实现/自测） | 建议20–30张多姿态，本工具自动估计并报告误差 |
| 双目相对姿态/基线（左→右外参） | **不能只靠同一只手机/单相机照片** | 需要两路同步相机同时看同一标定板的多组**左右成对图**，或已知硬件标定；手机单后摄照片没有第二视角 |
| 相机-IMU外参R_cam_imu/t_cam_imu、时间偏移td | **不能只靠棋盘格图片** | 需要同步记录IMU数据+有旋转/平移激励的视觉运动（Kalibr等）或专门标定运动；仅照片没有IMU信息，无法辨识外参/时延 |
| SLAM精度/建图效果 | **不能由相机标定结果直接推出** | 还需双目深度/特征前端、IMU噪声、标定质量、运动/场景测试；需在EuRoC/Isaac/真机分开验收 |

所以我们当前先把**单相机内参/畸变**做到“你只拍板子照片即可完成”；如果你要完成双目+IMU，后续还需左右同步成对图片/外部双目模组或同帧双摄测试机，以及带IMU的记录标定。不要把单目内参合格误报成整套VIO标定完成。

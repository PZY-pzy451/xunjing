# 手机相机标定首轮报告

- 生成UTC：2026-12-27T14:05:54.650274Z
- 工具：OpenCV 4.2.0 / Python 3.8.10
- 板型：`checkerboard_8x5_30mm`；图像分辨率：1280x960
- 模式：standard

## 结论

**质量：good**（规则：good=RMS≤0.5px且通过数≥min；acceptable=RMS≤1.0px且≥8；否则poor/insufficient）
- 输入图片 20；检测成功 20；参与最终标定 20；被鲁棒剔除 0
- 整体重投影RMS：**0.0638 px**
- 留出验证：{"images": 4, "mean_reprojection_rms_px": 0.056789243819565745, "max_image_rms_px": 0.07778693622436034}
- 警告：无

## 内参与畸变

```
K =
[[1.035291e+03 0.000000e+00 6.414890e+02]
 [0.000000e+00 1.038334e+03 4.769831e+02]
 [0.000000e+00 0.000000e+00 1.000000e+00]]
dist = [-0.14601293  0.05206381  0.00042984 -0.00028938 -0.05622359]
```

## 每张图片质量

| file | corners | RMS(px) | status |
|---|---:|---:|---|
| view_01.png | 40 | 0.0389 | accepted |
| view_02.png | 40 | 0.0687 | accepted |
| view_03.png | 40 | 0.0336 | accepted |
| view_04.png | 40 | 0.0394 | accepted |
| view_05.png | 40 | 0.0604 | accepted |
| view_06.png | 40 | 0.0525 | accepted |
| view_07.png | 40 | 0.0784 | accepted |
| view_08.png | 40 | 0.0703 | accepted |
| view_09.png | 40 | 0.0520 | accepted |
| view_10.png | 40 | 0.0443 | accepted |
| view_11.png | 40 | 0.0611 | accepted |
| view_12.png | 40 | 0.0420 | accepted |
| view_13.png | 40 | 0.0431 | accepted |
| view_14.png | 40 | 0.0392 | accepted |
| view_15.png | 40 | 0.0366 | accepted |
| view_16.png | 40 | 0.0412 | accepted |
| view_17.png | 40 | 0.0662 | accepted |
| view_18.png | 40 | 0.0771 | accepted |
| view_19.png | 40 | 0.1648 | accepted |
| view_20.png | 40 | 0.0318 | accepted |

## 重要边界

- 本报告只完成**单相机内参与畸变**标定；照片不能确定双目外参，也不能确定相机-IMU外参/时间偏移。
- 标定质量依赖实际打印尺寸与拍摄多样性；请按100%比例打印并测量方格实际边长后传入 `--square-mm`。
- 留出验证为固定seed(42)的80/20划分，只作泛化参考；最终应用前应在未参与标定的新照片/真实任务验证。
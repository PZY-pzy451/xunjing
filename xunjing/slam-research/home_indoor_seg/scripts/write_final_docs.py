#!/usr/bin/env python3
"""Write final README/REPORT/INTEGRATION for task-50 from real result JSONs (DeepLab transfer primary + UNet negative)."""
import json, os
import numpy as np
SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
L = lambda p: json.load(open(os.path.join(SRC, p), encoding="utf-8"))


def rss(log):
    p = os.path.join(SRC, log)
    if os.path.exists(p):
        for line in open(p, encoding="utf-8", errors="replace"):
            if "Maximum resident set size" in line: return int(line.split(":")[-1].strip())
    return None


def main():
    dm = L("results/deeplab_home/metrics.json"); dmeta = L("models/home_deeplab_mobilenet_meta.json"); dhist = L("results/deeplab_home/history.json")["history"]
    dcpp = L("results/eval/cpp_deeplab_eval.json"); db1 = L("results/cpp_deeplab_t1/bench.json"); db2 = L("results/cpp_deeplab_t2/bench.json")
    um = L("results/unet_small_home/test_metrics.json"); uhist = L("results/unet_small_home/history.json")["history"]; umeta = L("models/home_unet_small_meta.json"); ucpp = L("results/cpp_eval.json")
    b = L("results/eval/warehouse_unet_crossdomain.json"); s = L("seg_stats.json"); labels = L("labels.json")["classes"]
    dt = dm["test_full"]; ut = um["test_full"]; cn = dt["class_names"]
    rows = ["| 类 | IoU | GT 像素 | pred 像素 | test 图数 |", "|---|---:|---:|---:|---:|"]
    for k in cn:
        v = dt["per_class"][k]; rows.append(f"| {k} | **{v['iou']:.4f}** | {v['gt_pixels']:,} | {v['pred_pixels']:,} | {s['splits']['test']['images_with_class'].get(k,'—')} |")
    perclass = "\n".join(rows)
    hist = " → ".join(f"{h['epoch']}:{h['val_miou_target24']:.4f}" for h in dhist)
    uhist_s = " → ".join(f"{h['epoch']}:{h['val_miou_target24']:.4f}" for h in uhist)
    p24 = [x["miou_target24_present"] for x in dm["test_per_frame_full"] if x.get("miou_target24_present") is not None]
    p24s = f"{min(p24):.4f} / {float(np.mean(p24)):.4f} / {max(p24):.4f}"
    C = np.array(dt["confusion_matrix"], dtype=np.int64); tp = int(np.diag(C)[:24].sum()); pf = int(C[:, :24].sum()); gf = int(C[:24, :].sum()); dfg = tp / max(1, pf + gf - tp)
    Cu = np.array(ut["confusion_matrix"], dtype=np.int64); tpu = int(np.diag(Cu)[:24].sum()); pfu = int(Cu[:, :24].sum()); gfu = int(Cu[:24, :].sum()); ufg = tpu / max(1, pfu + gfu - tpu)
    rec = dm.get("recommendation", "B1_experimental" if dt["miou_target24"] >= 0.15 else "A_do_not_publish")
    dec = ("**B1 实验版候选**（test mIoU_target24 ≥ 0.15）：可作「实验·中等 mIoU」替换页，但 ONNX ~44MB（APK +~40MB）是否接受由 lead 决定；若不可接受则 A（保留 v8）。" if dt["miou_target24"] >= 0.15 else "**A：不发布 home seg / 保留 v8**（test mIoU_target24 < 0.15）；如实记录负结果。")
    common = f"""## 关键数字（test 106 图，full-res，ignore 255；真实 COCO val2017）

| 模型 | 训练 | mIoU_target24 | mIoU_all25 | pixel acc | bg IoU | 前景 IoU |
|---|---|---:|---:|---:|---:|---:|
| **DeepLabV3-MobileNet（预训练迁移；推荐候选）** | torchvision COCO/VOC 预训练；backbone frozen；25 类头；9 epochs/320×240；best epoch {dm['best_epoch']}（val {dm['best_val_miou_target24']:.4f}） | **{dt['miou_target24']:.4f}** | **{dt['miou_present_all25']:.4f}** | **{dt['pixel_accuracy']:.4f}** | {dt['bg_iou']:.4f} | {dfg:.4f} |
| from-scratch UNetSmall（负面） | 16 epochs 计划；2 次配置均塌缩到背景；epoch 3–4 早停；best=epoch1 | {ut['miou_target24']:.4f} | {ut['miou_present_all25']:.4f} | {ut['pixel_accuracy']:.4f} | {ut['bg_iou']:.4f} | {ufg:.4f} |
| warehouse UNet 跨域零样本 | Isaac 7 类，label 空间与 home 24 类不交 | 0.0000 | {b['naive_all_to_background']['miou_all25']:.4f}（全→bg） | {b['naive_all_to_background']['pixel_accuracy']:.4f} | {b['naive_all_to_background']['bg_iou']:.4f} | {b['binary_nonstuff_foreground']['iou']:.4f} |

- **DeepLab val 曲线（val mIoU_target24）**：{hist}；best epoch {dm['best_epoch']} val {dm['best_val_miou_target24']:.4f}；val full target24 {dm['val_full']['miou_target24']:.4f} / all25 {dm['val_full']['miou_present_all25']:.4f}；test per-frame target24 min/mean/max = {p24s}。
- **UNet from-scratch 负面**：两次配置（初始；重加权 bg CE 0.15/target .5–5/Dice 1.0/lr 2.5e-3）val target24 曲线 {uhist_s}（首版 1–3 轮 .0044/.0006/.0061）→ 塌缩到背景；epoch 3–4 早停；best.pt=epoch1；test target24 {ut['miou_target24']:.4f} / all25 {ut['miou_present_all25']:.4f} / acc {ut['pixel_accuracy']:.4f}。**不发布**。
- **warehouse UNet 零样本**：预测分布 {json.dumps(b['warehouse_pred_distribution_on_home_labeled_pixels'], ensure_ascii=False)}；target mIoU 0；全→bg mIoU25 {b['naive_all_to_background']['miou_all25']:.4f}（bg IoU {b['naive_all_to_background']['bg_iou']:.4f}）；二值非 stuff 前景 IoU {b['binary_nonstuff_foreground']['iou']:.4f}（P {b['binary_nonstuff_foreground']['precision']:.3f}/R {b['binary_nonstuff_foreground']['recall']:.3f}）vs DeepLab 前景 IoU {dfg:.4f}。
- **逐类 IoU（DeepLab test full）**：
{perclass}
- **ONNX（DeepLab）**：`models/home_deeplab_mobilenet.onnx` **{dmeta['bytes']:,} B（{dmeta['bytes']/1e6:.2f} MB）**；SHA256 `{dmeta['sha256']}`；opset{dmeta.get('opset','13')}；输入 `[1,3,240,320]` float32 RGB（resize 320×240；/255；ImageNet mean [.485,.456,.406]/std [.229,.224,.225]）；输出 `[1,25,240,320]` **softmax**（0..23 目标 + 24 background；无 ignore 255）；`_meta/_labels`、`.pt`。ORT test：target24 **{dmeta['ort_verification_test']['miou_target24']:.4f}** / all25 {dmeta['ort_verification_test']['miou_all25']:.4f} / acc {dmeta['ort_verification_test']['pixel_accuracy']:.4f}。
- **OpenCV 4.10 C++ 复算（106 test；host WSL2 2 vCPU）**：target24 **{dcpp['cpp_opencv_vs_gt']['miou_target24']:.4f}** / all25 **{dcpp['cpp_opencv_vs_gt']['miou_all25']:.4f}** / acc {dcpp['cpp_opencv_vs_gt']['pixel_accuracy']:.4f} / bg {dcpp['cpp_opencv_vs_gt']['bg_iou']:.4f}；与 PyTorch argmax 一致 **{dcpp['cpp_vs_pytorch_argmax_agreement']['mean']*100:.2f}%**（min {dcpp['cpp_vs_pytorch_argmax_agreement']['min']*100:.2f}%）；**1T {db1['preprocess_forward_post_ms']['mean']:.1f} ms（{db1['fps_mean']:.1f} FPS；fwd {db1['bench_forward_ms']['mean']:.1f}ms） / 2T {db2['preprocess_forward_post_ms']['mean']:.1f} ms（{db2['fps_mean']:.1f} FPS；fwd {db2['bench_forward_ms']['mean']:.1f}ms）**；RSS {rss('results/cpp_deeplab_t1.log') or '—'}/{rss('results/cpp_deeplab_t2.log') or '—'} kB。**未 Android/AVD 实测**（android-build 负责）。
- **数据**：真实 COCO val2017 `instances_val2017.json` segmentation polygons/RLE；与 home_indoor_det 同 699 图/同 split（train 489 / val 104 / test 106）；**0..23 = 24 家居类（同 det 顺序/颜色）**；**24 = background**（未被任何 COCO 标注覆盖：墙/地板/杂物）；**255 = ignore**（crowd + 非目标 COCO 物体；test 15.43%）；background 占 labeled test 66.62%；target 实例 5718、ignore 实例 2668；24 类在所有 split 均有像素；`ann_area_ratio` 中位 {s['sanity']['ann_area_ratio_median']}、bbox 内比例 1.0。
- **许可**：DeepLab 预训练 = torchvision `deeplabv3_mobilenet_v3_large` `COCO_WITH_VOC_LABELS_V1` 权重（torchvision BSD-3-Clause；COCO/VOC 数据）；home 微调数据 = COCO val2017 annotations（CC BY 4.0；images Flickr per-image；5 张样例仅 demo）；UNet from-scratch 项目自有；OpenCV Apache-2.0；**无 AGPL**。
"""
    readme = f"""# home_indoor_seg — 真实 COCO 家庭室内 24 类 + background 语义分割（task-50 / Round3 C7）

{dec}

**一句话**：用 home_indoor_det 同 699 张真实 COCO val2017 图/同 split 的 **分割多边形/RLE GT**（24 家居类 + background，ignore 255）训练语义分割；**from-scratch UNetSmall 失败（塌缩到背景，test mIoU_target24 {ut['miou_target24']:.4f}）**；**预训练迁移 DeepLabV3-MobileNetV3-Large（COCO/VOC → 25 类头；backbone frozen；9 epochs；320×240）** 达到 **test mIoU_target24 {dt['miou_target24']:.4f} / mIoU_all25 {dt['miou_present_all25']:.4f} / pixel acc {dt['pixel_accuracy']:.4f} / bg IoU {dt['bg_iou']:.4f}**（中等；非产品级），优于 warehouse UNet 跨域零样本（target 0 / 全→bg mIoU25 {b['naive_all_to_background']['miou_all25']:.4f}）。ONNX {dmeta['bytes']/1e6:.1f}MB → OpenCV 4.10 C++ 验证（见 §3）。**是否发布 v9 由 lead 定：≥0.15 可作 B1 实验版（注意 44MB ONNX / APK +40MB）；否则 A 保留 v8；本模型未 Android/AVD 实测。**

{common}
## 5. 文件/复现
- `dataset/{{images,masks}}/{{train,val,test}}`（699 图 + GT）；`labels.json`（25 类）、`split.json`、`seg_stats.json`、`contact_sheet_gt.jpg`、`samples/`（5 张真实 held-out COCO 图 + list）。
- `models/home_deeplab_mobilenet.{{onnx,pt,_meta.json,_labels.json}}`（预训练迁移，推荐候选）；`models/home_unet_small.{{onnx,pt,_meta.json,_labels.json}}`（from-scratch 负面参考）；`models/pretrained/deeplabv3_mobilenet_v3_large_coco_voc.pth`。
- `results/deeplab_home/{{best.pt,history.json,metrics.json,test_predictions.npz,figures/}}`；`results/unet_small_home/{{best.pt,history.json,metrics.json,test_metrics.json,test_predictions.npz}}`；`results/eval/{{warehouse_unet_crossdomain.json,cpp_deeplab_eval.json}}`；`results/cpp_deeplab_t1/t2/`、`results/cpp_t1/t2/`。
- `figures/crossdomain_comparison.png`、`contact_sheet_pred.jpg`（[RGB|GT|pred|error] 8 图）；`android_ready/`（DeepLab ONNX/labels/meta/pt + samples + renders + preview + reference_unet_negative + C++ 参考 + INTEGRATION + SHA256SUMS）。
- 脚本：`scripts/{{make_seg_masks,train_seg_home,train_deeplab_home,eval_warehouse_baseline,export_onnx_home,export_onnx_deeplab,cpp_eval_compare,make_figures_deeplab,assemble_benchmark_final,write_final_docs}}.py`、`build_host.sh`、`run_cpp_verify*.sh`；`src/{{models.py,dataset.py,seg_onnx_cli.cpp}}`。
- 复现：`make_seg_masks.py` → `train_deeplab_home.py --epochs 9 --threads 8 --size 320 240 --freeze-backbone 1` → `export_onnx_deeplab.py` → WSL `run_cpp_verify_deeplab.sh` → `cpp_eval_compare.py --run-dir results/deeplab_home --cpp-dir results/cpp_deeplab_t1 --out results/eval/cpp_deeplab_eval.json` → `make_figures_deeplab.py`（base python）→ `assemble_benchmark_final.py` → `write_final_docs.py`。
"""
    report = f"""# 真实 COCO 家庭室内 24 类 + background 语义分割 — REPORT（task-50 / Round3 C7）

## 0. 结论（如实）
- **推荐/最终状态**：{dec}
- **from-scratch UNetSmall 失败（负面）**：两次配置均塌缩到背景（val target24 首版 .0044→.0006→.0061；重加权 .0064→.0047→.0064）；epoch 3–4 早停；best=epoch1；test **mIoU_target24 {ut['miou_target24']:.4f} / all25 {ut['miou_present_all25']:.4f} / acc {ut['pixel_accuracy']:.4f} / bg IoU {ut['bg_iou']:.4f}**（仅 tv .079 / dining table .035 有 IoU；其余 0）→ **不发布**。
- **预训练迁移 DeepLabV3-MobileNetV3-Large（torchvision COCO/VOC；backbone frozen；25 类头；9 epochs；320×240；CPU）**：test **mIoU_target24 {dt['miou_target24']:.4f} / mIoU_all25 {dt['miou_present_all25']:.4f} / pixel acc {dt['pixel_accuracy']:.4f} / bg IoU {dt['bg_iou']:.4f}**（val best ep{dm['best_epoch']} {dm['best_val_miou_target24']:.4f}；val full target24 {dm['val_full']['miou_target24']:.4f} / all25 {dm['val_full']['miou_present_all25']:.4f}）；**中等 mIoU，不是产品级；小/稀有类低**。
- **warehouse UNet 跨域零样本**：target mIoU **0**（标签空间与 24 类不交）；全→bg mIoU25 {b['naive_all_to_background']['miou_all25']:.4f}（bg IoU {b['naive_all_to_background']['bg_iou']:.4f}，acc {b['naive_all_to_background']['pixel_accuracy']:.4f}）；二值非 stuff 前景 IoU {b['binary_nonstuff_foreground']['iou']:.4f}（P {b['binary_nonstuff_foreground']['precision']:.3f}/R {b['binary_nonstuff_foreground']['recall']:.3f}）vs DeepLab 前景 IoU {dfg:.4f}（warehouse 通用“非 stuff 前景”IoU 略高但因高召回低精确，且其 24 类 target mIoU=0，不能做类别分割；DeepLab 类别正确 mIoU {dt["miou_target24"]:.4f}）。**未做 warehouse→home 微调迁移**。

{common}
## 5. 训练与限制（详见 benchmark.json → summary.limitations）
- **DeepLab 迁移**：torchvision `deeplabv3_mobilenet_v3_large(weights=None, aux_loss=True)`；加载官方 `COCO_WITH_VOC_LABELS_V1` state_dict（21 类 head 形状不匹配的 4 个参数跳过；其余 encoder/ASPP/decoder 加载；backbone 冻结）；替换 classifier/aux 为 25 类；params total {dm['params_total']:,} / trainable {dm['params_trainable']:,}；`--epochs 9 --batch 8 --lr 1e-3 --size 320 240 --threads 8 --freeze-backbone 1`；loss = CE(weight, ignore255, ls .03) + 0.5 Dice + 0.4 aux CE；AdamW+cosine；增强：crop-scale .82–1/hflip .5/color jitter/noise σ2；train {dm['train_time_s']:.1f}s；drop_last（避免 batch=1 BN 报错）；best epoch {dm['best_epoch']}。
- **UNet from-scratch**：`UNetSmall base16`（1,205,705 参数）320×240，16 epochs 计划；首版 3 ep 后 val .0061→重启（bg CE .15、target weights .5–5、dice 1.0、lr 2.5e-3）；3 ep 后 .0064 → 按 lead 早停；两次均塌到背景。原因：489 图/24 细类/背景 66.6%/小目标多/320×240/from scratch/仅 3 ep；不是“from-scratch 永远不行”的证明。
- **数据/GT 限制**：COCO val2017 24 类子集（699/5000；同 home_indoor_det 启发式室内筛；可能含零售/展示/储物如 571804 展示柜；未人工确认私宅）；无 person/pets/车辆（ignore 255）；无墙/地板 stuff（background）；多边形 GT 非人工精修；遮挡/边界/小目标噪声；无深度/3D/视频。
- **部署/许可**：DeepLab ONNX 44MB fp32（APK +~40MB；未做 int8/剪枝/量化）；host C++ 已验证（1T/2T 见上）；**未 Android/AVD 实测**（android-build 负责；A/B 决定）；torchvision 预训练 BSD-3；COCO annotations CC BY 4.0；images Flickr per-image；无 AGPL。
- **时间线**：10:10 claim → 10:13 数据 GT 8.1s；10:17–10:27 UNet 两次尝试（塌缩）→ 10:27 早停；10:28 起 DeepLab 9 ep → 10:38 完成 → 评估/ONNX/C++/文档 ~10:45。
"""
    integ = f"""# Android v9 集成 — 真实 COCO 家庭室内 24 类 + background 语义分割（task-50；替换仓库 UNet 旧演示）

> **状态**：{dec} semantic-dev 未改 Android；android-build 负责 v9 集成/AVD 实测或 A 回滚。
> **模型**：`home_deeplab_mobilenet.onnx`（DeepLabV3-MobileNetV3-Large，预训练迁移；11.03M 参数；**{dmeta['bytes']:,} B / {dmeta['bytes']/1e6:.2f} MB**；SHA `{dmeta['sha256']}`）；**输入 `[1,3,240,320]` float32 RGB**（resize 320×240 无 letterbox；/255；ImageNet mean **[0.485,0.456,0.406]** / std **[0.229,0.224,0.225]**）；**输出 `[1,25,240,320]` softmax**（0..23 = home_indoor_det 24 类同序同色；24 = background #202020；无 255）；**后处理：25 通道概率双线性上采样到源图尺寸→argmax；background 透明叠加**；与 v6/v9 骨架 25ch 同构（仅 ONNX 从 4.83MB 换成 44MB）。
> **from-scratch UNet**（`home_unet_small.onnx` 4.83MB）是 **negative**（test target24 {ut['miou_target24']:.4f} / all25 {ut['miou_present_all25']:.4f}），仅 `reference_unet_negative/` 留证，**不发布**。
> **5 samples**：`android_ready/samples/`（540502/037740/445658/000632/571804 + list + `renders/<id>_pred_color.png` DeepLab C++ 预测色图）；预览 `preview/`。
> **指标（host；AVD 未打分）**：test 106 full-res **mIoU_target24 {dt['miou_target24']:.4f} / all25 {dt['miou_present_all25']:.4f} / acc {dt['pixel_accuracy']:.4f} / bg IoU {dt['bg_iou']:.4f} / 前景 IoU {dfg:.4f}**；逐类见 README；C++ 复算 target24 {dcpp['cpp_opencv_vs_gt']['miou_target24']:.4f} / all25 {dcpp['cpp_opencv_vs_gt']['miou_all25']:.4f}（一致 {dcpp['cpp_vs_pytorch_argmax_agreement']['mean']*100:.2f}%）；host C++ 1T {db1['preprocess_forward_post_ms']['mean']:.1f}ms / 2T {db2['preprocess_forward_post_ms']['mean']:.1f}ms、RSS {(rss('results/cpp_deeplab_t1.log') or 0)/1024:.0f}MB。**Android 真机/AVD 未测**（预计比 UNet 慢、内存更高；44MB ONNX 进 assets 使 APK 约 +40MB）。
> **文案必须醒目**：“家庭室内语义分割（实验 · 中等 mIoU）”；real COCO val2017 24 类子集（699 图；非新采集家庭集；可能含零售/展示/室内；未人工确认私宅）；无 person/pets/车辆（ignore 255）；无墙/地板 stuff（background）；多边形 GT 未精修；无深度/3D；**mIoU_target24 {dt['miou_target24']:.4f} 中等、非产品级**；from-scratch UNet 失败（{ut['miou_target24']:.4f}）；warehouse 旧模型 target mIoU 0；**未 Android/AVD 实测**；许可：torchvision 预训练 BSD-3、COCO annotations CC BY 4.0 / images Flickr per-image、无 AGPL；旧 warehouse_semantic research 保留；v8 检测页保留。
> **A/B**：若 lead 决定 A（v9 不发布），保留 v8；`android_ready/` 作为 research 成果/后续真数据再训练的起点；本次不发布不冒充。若 B1：替换 assets/HomeSegmenter 的 ONNX 为 `home_deeplab_mobilenet.onnx`、更新 bytes/SHA/标题「实验 · 中等 mIoU」、AVD 重测 5 样例/耗时/PSS/arm64/verification；旧 `assets/warehouse_*` 已由 android-build 删/保留 research。
"""
    open(os.path.join(SRC, "README.md"), "w", encoding="utf-8").write(readme)
    open(os.path.join(SRC, "REPORT.md"), "w", encoding="utf-8").write(report)
    open(os.path.join(SRC, "INTEGRATION.md"), "w", encoding="utf-8").write(integ)
    print("wrote README/REPORT/INTEGRATION; recommendation", dm.get("recommendation"), "| target24", dt["miou_target24"])


if __name__ == "__main__":
    main()

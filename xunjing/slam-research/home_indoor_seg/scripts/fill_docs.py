#!/usr/bin/env python3
"""Fill {{TOKENS}} in README.md / REPORT.md / INTEGRATION.md from real result JSONs (task-50)."""
import json, os, re
SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
L = lambda p: json.load(open(os.path.join(SRC, p), encoding="utf-8"))


def main():
    m = L("results/unet_small_home/metrics.json"); b = L("results/eval/warehouse_unet_crossdomain.json"); c = L("results/cpp_eval.json"); meta = L("models/home_unet_small_meta.json")
    s = L("seg_stats.json")
    t1 = L("results/cpp_t1/bench.json"); t2 = L("results/cpp_t2/bench.json")
    rss = {}
    for tag in ["t1", "t2"]:
        for line in open(os.path.join(SRC, "results", f"cpp_{tag}.log"), encoding="utf-8", errors="replace"):
            if "Maximum resident set size" in line: rss[tag] = int(line.split(":")[-1].strip())
    tf = m["test_full"]; pc = tf["per_class"]; cn = tf["class_names"]
    rows = ["| 类 | IoU (full test) | GT 像素 | pred 像素 | test 图数 |", "|---|---:|---:|---:|---:|"]
    for k in cn:
        v = pc[k]; rows.append(f"| {k} | **{v['iou']:.4f}** | {v['gt_pixels']:,} | {v['pred_pixels']:,} | {s['splits']['test']['images_with_class'].get(k, '—')} |")
    p24 = [x["miou_target24_present"] for x in m["test_per_frame_full"] if x.get("miou_target24_present") is not None]
    import numpy as np
    conf = np.array(tf["confusion_matrix"], dtype=np.int64); tp = int(np.diag(conf)[:24].sum()); predfg = int(conf[:, :24].sum()); gtfg = int(conf[:24, :].sum()); home_fg = tp / max(1, predfg + gtfg - tp)
    dist = b["warehouse_pred_distribution_on_home_labeled_pixels"]
    tok = {
        "TEST_M24": f"{tf['miou_target24']:.4f}", "TEST_M25": f"{tf['miou_present_all25']:.4f}", "TEST_ACC": f"{tf['pixel_accuracy']:.4f}", "TEST_BG": f"{tf['bg_iou']:.4f}", "TEST_FWIOU": f"{tf['fwiou']:.4f}",
        "BEST_EP": str(m["best_epoch"]), "BEST_VAL24": f"{m['best_val_miou_target24']:.4f}", "TRAIN_S": str(m["train_time_s"]), "PARAMS": f"{m['params']:,}", "ONNX_MB": f"{meta['bytes']/1e6:.2f}", "ONNX_BYTES": f"{meta['bytes']:,}", "ONNX_SHA": meta["sha256"],
        "ORT_M24": f"{meta['ort_verification_test']['miou_target24']:.4f}", "ORT_M25": f"{meta['ort_verification_test']['miou_all25']:.4f}", "ORT_ACC": f"{meta['ort_verification_test']['pixel_accuracy']:.4f}",
        "CPP_M24": f"{c['cpp_opencv_vs_gt']['miou_target24']:.4f}", "CPP_M25": f"{c['cpp_opencv_vs_gt']['miou_all25']:.4f}", "CPP_ACC": f"{c['cpp_opencv_vs_gt']['pixel_accuracy']:.4f}", "CPP_BG": f"{c['cpp_opencv_vs_gt']['bg_iou']:.4f}",
        "CPP_AGREE": f"{c['cpp_vs_pytorch_argmax_agreement']['mean']*100:.2f}%", "CPP_AGREE_MIN": f"{c['cpp_vs_pytorch_argmax_agreement']['min']*100:.2f}%",
        "CPP_1T": f"{t1['preprocess_forward_post_ms']['mean']:.1f}", "CPP_1T_FWD": f"{t1['bench_forward_ms']['mean']:.1f}", "CPP_1T_FPS": f"{t1['fps_mean']:.1f}", "CPP_2T": f"{t2['preprocess_forward_post_ms']['mean']:.1f}", "CPP_2T_FWD": f"{t2['bench_forward_ms']['mean']:.1f}", "CPP_2T_FPS": f"{t2['fps_mean']:.1f}",
        "CPP_RSS1": f"{rss.get('t1', 0):,}", "CPP_RSS2": f"{rss.get('t2', 0):,}",
        "PERCLASS_TABLE": "\n".join(rows), "PERFRAME_MIN": f"{min(p24):.4f}", "PERFRAME_MEAN": f"{float(np.mean(p24)):.4f}", "PERFRAME_MAX": f"{max(p24):.4f}",
        "VAL_M24": f"{m['val_full']['miou_target24']:.4f}", "VAL_M25": f"{m['val_full']['miou_present_all25']:.4f}", "RESIZED_M24": f"{m['test_resized']['miou_target24']:.4f}", "RESIZED_M25": f"{m['test_resized']['miou_present_all25']:.4f}",
        "W_NAIVE_M25": f"{b['naive_all_to_background']['miou_all25']:.4f}", "W_NAIVE_BG": f"{b['naive_all_to_background']['bg_iou']:.4f}", "W_NAIVE_ACC": f"{b['naive_all_to_background']['pixel_accuracy']:.4f}",
        "W_FG_IOU": f"{b['binary_nonstuff_foreground']['iou']:.4f}", "W_FG_PREC": f"{b['binary_nonstuff_foreground']['precision']:.4f}", "W_FG_REC": f"{b['binary_nonstuff_foreground']['recall']:.4f}", "HOME_FG_IOU": f"{home_fg:.4f}",
        "W_DIST": "、".join(f"{k} {v*100:.1f}%" for k, v in dist.items()),
        "TRAIN_IGNORE": f"{s['splits']['train']['ignore_pct']}", "TEST_IGNORE": f"{s['splits']['test']['ignore_pct']}", "TEST_BG_PCT": f"{s['splits']['test']['background_pct_of_labeled']}",
        "ANN_MEDIAN": f"{s['sanity']['ann_area_ratio_median']}", "ANN_P10": f"{s['sanity']['ann_area_ratio_p10']}", "ANN_P90": f"{s['sanity']['ann_area_ratio_p90']}",
    }
    for doc in ["README.md", "REPORT.md", "INTEGRATION.md"]:
        p = os.path.join(SRC, doc)
        if not os.path.exists(p): continue
        t = open(p, encoding="utf-8").read()
        for k, v in tok.items(): t = t.replace("{{" + k + "}}", v)
        left = re.findall(r"\{\{[A-Z0-9_]+\}\}", t)
        open(p, "w", encoding="utf-8").write(t)
        print(doc, "filled; unresolved:", left)


if __name__ == "__main__":
    main()

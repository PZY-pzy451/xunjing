#!/usr/bin/env python3
"""task-30 analysis: compare EuRoC runs with/without YOLO dynamic mask and quantify
the (approximate) cross-reset anchor error against GT.

Reads results_robust/<variant>/{metrics.json, mono_vo_run.json, frames.csv,
reset_anchors.json}; GT only for evaluation.  Writes results_robust/analysis_<tag>.json.
"""
import argparse
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
RES = os.path.join(ROOT, "results_robust")
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402


def load_json(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def frames_rows(d):
    return list(csv.DictReader(open(os.path.join(d, "frames.csv"))))


def summarize_variant(d, static_mask):
    m = load_json(os.path.join(d, "metrics.json"))
    r = load_json(os.path.join(d, "mono_vo_run.json"))
    rows = frames_rows(d)
    ts = m.get("tracking_stats", {})
    n = len(rows)
    dyn_frames = [x for x in rows if x.get("dynamic_mask_applied", "0") == "1"]
    summary = {
        "dir": os.path.basename(d),
        "frames": n,
        "tracking": ts.get("frames_tracking"),
        "tracking_rate": round(ts.get("tracking_success_rate", 0.0), 4),
        "tracking_after_init": round(ts.get("tracking_success_rate_after_init", 0.0), 4),
        "initializing": ts.get("frames_initializing"),
        "lost": ts.get("frames_lost"),
        "reset_frames": ts.get("frames_reset"),
        "resets": ts.get("resets_total"),
        "init_restarts": ts.get("init_restarts_total"),
        "first_tracking_frame": ts.get("first_tracking_frame"),
        "mean_process_ms": round(ts.get("mean_process_ms", 0.0), 2),
        "wall_seconds": r.get("wall_seconds"),
        "mean_map_points": round(ts.get("mean_map_points", 0.0), 1),
        "max_map_points": ts.get("max_map_points"),
        "dynamic": {
            "frames_with_mask": len(dyn_frames),
            "boxes_total": int(sum(int(x.get("dynamic_boxes_used", 0) or 0) for x in dyn_frames)),
            "mean_boxes_on_masked_frames": round(
                float(sum(int(x.get("dynamic_boxes_used", 0) or 0) for x in dyn_frames)) / len(dyn_frames), 2
            ) if dyn_frames else 0.0,
            "klt_rejected_total": int(sum(int(x.get("klt_rejected_dynamic", 0) or 0) for x in rows)),
            "mean_klt_rejected_on_masked_frames": round(
                float(sum(int(x.get("klt_rejected_dynamic", 0) or 0) for x in dyn_frames)) / len(dyn_frames), 2
            ) if dyn_frames else 0.0,
            "mean_mask_px_on_masked_frames": round(
                float(sum(int(x.get("dynamic_mask_px", 0) or 0) for x in dyn_frames)) / len(dyn_frames), 1
            ) if dyn_frames else 0.0,
            "mean_mask_ms_on_masked_frames": round(
                float(sum(float(x.get("dynamic_mask_ms", 0) or 0) for x in dyn_frames)) / len(dyn_frames), 3
            ) if dyn_frames else 0.0,
        },
        "whole": {k: m.get("whole_trajectory", {}).get(k) for k in (
            "n_matched", "duration_s", "ate_rmse_m", "terminal_error_m",
            "rot_rmse_deg_orientation_anchored", "rpe_0.5s_trans_rmse_m", "rpe_1.0s_trans_rmse_m",
            "rpe_1.0s_rot_rmse_deg", "sim3_scale_est_to_gt", "gt_path_length_m", "est_path_length_m")},
        "segments": [],
    }
    frame_seg = {int(x["frame"]): int(x.get("segment_id", 0) or 0) for x in rows}
    for s in m.get("tracking_segments", []):
        a, b = int(s["start_frame"]), int(s["end_frame"])
        idx = [i for i in range(a, b + 1) if i < len(static_mask)]
        static_frac = (sum(1 for i in idx if static_mask[i]) / len(idx)) if idx else 0.0
        summary["segments"].append({
            "start": a, "end": b, "frames": int(s["frames"]), "duration_s": round(s["duration_s"], 2),
            "segment_id": frame_seg.get(a, -1),
            "static_fraction": round(static_frac, 3),
            "class": "mostly_static" if static_frac >= 0.8 else "moving",
            "ate_rmse_m": s["ate_rmse_m"], "ate_p95_m": s.get("ate_p95_m"), "terminal_error_m": s["terminal_error_m"],
            "rot_rmse_deg_orientation_anchored": s["rot_rmse_deg_orientation_anchored"],
            "rpe_1.0s_trans_rmse_m": s["rpe_1.0s_trans_rmse_m"],
            "rpe_1.0s_rot_rmse_deg": s["rpe_1.0s_rot_rmse_deg"],
            "gt_path_length_m": s.get("gt_path_length_m"), "est_path_length_m": s.get("est_path_length_m"),
            "sim3_scale_est_to_gt": s.get("sim3_scale_est_to_gt"),
        })
    mov = [s for s in summary["segments"] if s["class"] == "moving"]
    summary["moving_segments"] = len(mov)
    summary["moving_segment_frames"] = sum(s["frames"] for s in mov)
    summary["best_moving_segment_ate_m"] = min((s["ate_rmse_m"] for s in mov), default=None)
    summary["longest_moving_segment"] = max(mov, key=lambda s: s["frames"]) if mov else None
    return summary


def anchor_diagnostics(d, dataset, data_root, rows, segments):
    """Quantify the approximation error of each reset anchor against GT.

    Anchor claims: T_old_new = last good old T_wc, i.e. assumes camera at the
    new world-origin frame is at the same pose as at last_good_frame.
    GT error of that assumption = camera motion between last_good_frame and
    origin_frame (translation [GT m], rotation [deg]).  We also report the
    old/new segment Sim3 scale ratio (arbitrary monocular scales are NOT
    reconciled by a rigid anchor).
    """
    ap = os.path.join(d, "reset_anchors.json")
    if not os.path.exists(ap):
        return []
    anchors = load_json(ap)
    if not anchors:
        return []
    t_gt, p_body, R_body, R_BS, t_BS = ev.load_gt(dataset, data_root)
    p_gt = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    R_gt = R_body @ R_BS[None, :, :]
    t_of_frame = {int(x["frame"]): float(x["t"]) for x in rows}

    def gt_pose(frame):
        t = t_of_frame[frame]
        j = int(abs(t_gt - t).argmin())
        return p_gt[j], R_gt[j], float(abs(t_gt[j] - t))

    seg_of = {}
    for s in segments:
        for k in range(s["start"], s["end"] + 1):
            seg_of[k] = s
    out = []
    for a in anchors:
        lg, org = int(a["last_good_frame"]), int(a["origin_frame"])
        out_i = {"from_segment": a["from_segment"], "to_segment": a["to_segment"],
                 "reset_frame": a["reset_frame"], "origin_frame": org, "last_good_frame": lg,
                 "gap_frames": a["gap_frames"]}
        if lg in t_of_frame and org in t_of_frame:
            pl, Rl, tl = gt_pose(lg)
            po, Ro, to = gt_pose(org)
            t_rel = Rl.T @ (po - pl)
            R_rel = Rl.T @ Ro
            out_i["gt_gap_translation_m"] = float(math.sqrt(sum(x * x for x in t_rel)))
            out_i["gt_gap_rotation_deg"] = float(ev.rot_angle_deg(R_rel))
            out_i["gt_match_dt_s"] = max(tl, to)
        old_seg = seg_of.get(lg)
        new_seg = None
        for s in segments:
            if s["segment_id"] == a["to_segment"]:
                new_seg = s
                break
        if old_seg is not None:
            out_i["old_scale_gt_m_per_unit"] = old_seg.get("sim3_scale_est_to_gt")
            out_i["old_segment"] = [old_seg["start"], old_seg["end"]]
            if "gt_gap_translation_m" in out_i and old_seg.get("sim3_scale_est_to_gt"):
                out_i["gt_gap_translation_old_world_units"] = round(
                    out_i["gt_gap_translation_m"] / old_seg["sim3_scale_est_to_gt"], 3)
        if new_seg is not None:
            out_i["new_scale_gt_m_per_unit"] = new_seg.get("sim3_scale_est_to_gt")
            out_i["new_segment"] = [new_seg["start"], new_seg["end"]]
            if old_seg is not None and old_seg.get("sim3_scale_est_to_gt") and new_seg.get("sim3_scale_est_to_gt"):
                out_i["new_over_old_scale_ratio"] = round(
                    new_seg["sim3_scale_est_to_gt"] / old_seg["sim3_scale_est_to_gt"], 3)
        out.append(out_i)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="euroc600")
    ap.add_argument("--dataset", default="euroc")
    ap.add_argument("--data-root", default=os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0"))
    ap.add_argument("--variants", nargs="+", default=[
        "euroc_600_nomask", "euroc_600_mask_person25_pad8",
        "euroc_600_mask_person35_pad8", "euroc_600_mask_alldyn25_pad8"])
    args = ap.parse_args()
    mp = os.path.join(RES, "euroc_mh01_motion_profile.json")
    if not os.path.exists(mp):
        mp = os.path.join(ROOT, "results", "euroc_mh01_motion_profile.json")
    motion = load_json(mp)
    nstatic = 3682
    static_mask = [False] * nstatic
    for it in motion.get("static_intervals", []):
        for k in range(int(it["start_frame"]), min(nstatic, int(it["end_frame"]) + 1)):
            static_mask[k] = True

    out = {"tag": args.tag, "note": "task-30 dynamic mask comparison + reset anchor diagnostics (GT read only for evaluation)",
           "variants": {}, "anchors": {}}
    for v in args.variants:
        d = os.path.join(RES, v)
        if not os.path.exists(os.path.join(d, "metrics.json")):
            print("missing", v)
            continue
        s = summarize_variant(d, static_mask)
        out["variants"][v] = s
        out["anchors"][v] = anchor_diagnostics(d, args.dataset, args.data_root, frames_rows(d), s["segments"])
        print("=" * 90)
        print(f"{v}: TRACKING {s['tracking']}/{s['frames']} ({100*s['tracking_rate']:.1f}%) | resets={s['resets']} "
              f"| lost={s['lost']} | init_restarts={s['init_restarts']} | mean_proc={s['mean_process_ms']}ms")
        print("  dynamic:", s["dynamic"])
        print("  whole:", {k: (round(v, 4) if isinstance(v, float) else v) for k, v in s["whole"].items()})
        for seg in s["segments"]:
            print("  seg[{segment_id}] {start}..{end} n={frames} dur={duration_s}s {class} static_frac={static_fraction} "
                  "ATE={ate:.4f}m term={term:.4f} rotOA={rot:.2f} RPE1s={r1:.4f}/{rr:.2f} gtPath={gp}".format(
                      ate=seg["ate_rmse_m"], term=seg["terminal_error_m"],
                      rot=seg["rot_rmse_deg_orientation_anchored"], r1=seg["rpe_1.0s_trans_rmse_m"],
                      rr=seg["rpe_1.0s_rot_rmse_deg"], gp=seg["gt_path_length_m"], **seg))
        if out["anchors"][v]:
            print("  anchors:")
            for a in out["anchors"][v]:
                print("   ", {k: (round(x, 4) if isinstance(x, float) else x) for k, x in a.items()})
    with open(os.path.join(RES, f"analysis_{args.tag}.json"), "w") as f:
        json.dump(out, f, indent=2)
    print("wrote", os.path.join(RES, f"analysis_{args.tag}.json"))


if __name__ == "__main__":
    main()

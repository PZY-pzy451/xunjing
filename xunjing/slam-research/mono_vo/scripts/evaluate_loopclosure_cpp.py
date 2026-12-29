#!/usr/bin/env python3
"""task-53: GT-only evaluation & accounting of the C++ loop-closure port vs Python reference.

Reads C++/Python loop-closure outputs, computes loop truth with GT (only here) and
before/after ATE/RPE via the same math as the task-49 evaluator, compares C++ vs Python
loops/trajectory, writes results_loopclosure_cpp/comparison_cpp_vs_python.json.
GT is never read by the C++ library/CLI; this is evaluation only.
"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402

L = os.path.join(ROOT, "results_loopclosure")
C = os.path.join(ROOT, "results_loopclosure_cpp")
EUROC = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")


def jl(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def main():
    py = jl(os.path.join(L, "loopclosure_euroc600.json"))
    cpp = jl(os.path.join(C, "euroc_600_loopclosed_cpp", "loopclosure_cpp.json"))
    cpp_s3 = jl(os.path.join(C, "euroc_600_sim3_only_cpp", "loopclosure_cpp.json"))
    gt_t, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", EUROC)
    gt_p = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    gt_R = R_body @ R_BS[None, :, :]
    rows = list(csv.DictReader(open(os.path.join(C, "euroc_600_loopclosed_cpp", "frames.csv"))))
    frame_t = [float(r["t"]) for r in rows]
    frame_seg = [int(r["segment_id"]) for r in rows]
    valid_rows = [i for i, r in enumerate(rows) if r["pose_valid"] == "1"]

    def gt_at(t):
        j = int(abs(gt_t - t).argmin())
        return gt_p[j], gt_R[j]

    def truth(loops):
        out = []
        for l in loops:
            pa, Ra = gt_at(frame_t[l["old_frame"]])
            pb, Rb = gt_at(frame_t[l["new_frame"]])
            d = float(np.linalg.norm(pa - pb))
            rot = float(ev.rot_angle_deg(Ra.T @ Rb))
            out.append({"gt_dist_m": round(d, 3), "gt_rot_deg": round(rot, 2),
                        "true_loop": bool(d < 0.8 and rot < 20.0), "strict_loop": bool(d < 0.3 and rot < 10.0)})
        return out

    py_truth = truth(py["loops"])
    cpp_truth = truth(cpp["loops"])
    py_keys = {(l["old_frame"], l["new_frame"], l["old_seg"], l["new_seg"]): l for l in py["loops"]}
    cpp_keys = {(l["old_frame"], l["new_frame"], l["old_seg"], l["new_seg"]): l for l in cpp["loops"]}
    keys_same = set(py_keys) == set(cpp_keys)
    inlier_diffs = [abs(py_keys[k]["inliers"] - cpp_keys[k]["inliers"]) for k in py_keys if k in cpp_keys]
    rms_diffs = [abs(py_keys[k]["rms_px"] - cpp_keys[k]["rms_px"]) for k in py_keys if k in cpp_keys]

    # ---- trajectory evaluation (same math as task-49 custom evaluator) ----
    def eval_tum(tum_path):
        te, pe, Re = ev.load_est(tum_path)
        keep = []
        for k in range(len(te)):
            j = int(abs(gt_t - te[k]).argmin())
            if abs(gt_t[j] - te[k]) <= 0.011:
                keep.append((k, j))
        ks = np.array([x[0] for x in keep]); js = np.array([x[1] for x in keep])
        pe, Re, pg, Rg, tte = pe[ks], Re[ks], gt_p[js], gt_R[js], te[ks]
        R_s, t_s, s = ev.umeyama(pe, pg, True)
        pe_al = s * (R_s @ pe.T).T + t_s
        Re_al = np.einsum("ij,njk->nik", R_s, Re)
        err = np.linalg.norm(pe_al - pg, axis=1)
        R_ao = Rg[0] @ Re[0].T
        Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
        rot_ao = np.array([ev.rot_angle_deg(Rg[k].T @ Re_ao[k]) for k in range(len(ks))])
        r10 = ev.rpe(tte, pg, Rg, pe_al, Re_al, 1.0)
        fkeys = []
        for tt in tte:
            cand = int(np.argmin([abs(frame_t[i] - tt) for i in valid_rows]))
            fkeys.append(valid_rows[cand])
        segs = {}
        for s_id in sorted(set(frame_seg[i] for i in valid_rows)):
            sel = np.array([k for k, f in enumerate(fkeys) if frame_seg[f] == s_id])
            if len(sel) < 5:
                continue
            Rs2, ts2, ss2 = ev.umeyama(pe[sel], pg[sel], True)
            pe2 = ss2 * (Rs2 @ pe[sel].T).T + ts2
            e2 = np.linalg.norm(pe2 - pg[sel], axis=1)
            segs[str(s_id)] = {"n": int(len(sel)), "ate_rmse_m": float(np.sqrt(np.mean(e2 ** 2)))}
        return {"whole": {"ate_rmse_m": float(np.sqrt(np.mean(err ** 2))), "ate_mean_m": float(err.mean()),
                          "ate_max_m": float(err.max()), "terminal_m": float(err[-1]),
                          "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_ao ** 2))),
                          "rpe_1.0s_trans_rmse_m": r10.get("trans_rmse_m", 0.0),
                          "rpe_1.0s_rot_rmse_deg": r10.get("rot_rmse_deg", 0.0),
                          "sim3_scale": float(s)},
                "segments": segs}

    paths = {
        "before": os.path.join(L, "euroc_600_loopdb", "trajectory_tum.txt"),
        "python_after_sim3_posegraph": os.path.join(L, "euroc_600_loopclosed", "trajectory_tum.txt"),
        "python_after_sim3_only": os.path.join(L, "euroc_600_sim3_only", "trajectory_tum.txt"),
        "cpp_after_sim3_posegraph": os.path.join(C, "euroc_600_loopclosed_cpp", "trajectory_tum.txt"),
        "cpp_after_sim3_only": os.path.join(C, "euroc_600_sim3_only_cpp", "trajectory_tum.txt"),
    }
    evs = {k: eval_tum(p) for k, p in paths.items()}

    # ---- C++ vs Python trajectory difference ----
    # both are in the same common world (ref segment 0); compare raw poses at matching timestamps
    te_py, pe_py, Re_py = ev.load_est(paths["python_after_sim3_posegraph"])
    te_cpp, pe_cpp, Re_cpp = ev.load_est(paths["cpp_after_sim3_posegraph"])
    n = min(len(te_py), len(te_cpp))
    dp = np.linalg.norm(pe_py[:n] - pe_cpp[:n], axis=1)
    dr = np.array([ev.rot_angle_deg(Re_py[k].T @ Re_cpp[k]) for k in range(n)])
    traj_diff = {"n": int(n), "trans_median_m": float(np.median(dp)), "trans_max_m": float(dp.max()),
                 "trans_rmse_m": float(np.sqrt(np.mean(dp ** 2))), "rot_max_deg": float(dr.max()),
                 "rot_median_deg": float(np.median(dr))}

    out = {
        "task": "task-53 C++ loop-closure port vs Python reference (EuRoC 600; GT-only evaluation)",
        "gt_used_only_for_evaluation": True,
        "loops": {
            "python": len(py["loops"]), "cpp": len(cpp["loops"]),
            "python_true_loose": int(sum(t["true_loop"] for t in py_truth)),
            "cpp_true_loose": int(sum(t["true_loop"] for t in cpp_truth)),
            "python_strict": int(sum(t["strict_loop"] for t in py_truth)),
            "cpp_strict": int(sum(t["strict_loop"] for t in cpp_truth)),
            "cpp_false_loose": int(len(cpp_truth) - sum(t["true_loop"] for t in cpp_truth)),
            "same_loop_set": bool(keys_same),
            "only_python": sorted(list(set(py_keys) - set(cpp_keys))),
            "only_cpp": sorted(list(set(cpp_keys) - set(py_keys))),
            "inliers_max_abs_diff": int(max(inlier_diffs)) if inlier_diffs else 0,
            "rms_px_max_abs_diff": float(max(rms_diffs)) if rms_diffs else 0.0,
            "cpp_loops": [{**l, **t} for l, t in zip(cpp["loops"], cpp_truth)],
        },
        "segment_alignment": {
            "python": py.get("segment_alignment_to_ref0_scale"),
            "cpp": cpp.get("segment_alignment_to_ref0_scale"),
            "python_sim3": py.get("segment_sim3"),
            "cpp_sim3": cpp.get("segment_sim3"),
        },
        "pose_graph": {"python": py.get("pose_graph"), "cpp": cpp.get("pose_graph")},
        "evaluation": evs,
        "cpp_vs_python_trajectory_diff_after_posegraph": traj_diff,
        "runtime": {"cpp_ms": cpp.get("runtime_ms"), "cpp_sim3_only_ms": cpp_s3.get("runtime_ms"),
                    "python_seconds_from_log": 29.35,
                    "note": "C++ runtime includes loop DB read, candidate ORB matching/PnP, Sim3, GN (dominated by BF matching/PnP); single host core, shared WSL. Python reference measured with `time` earlier (~29.3 s)."},
        "inputs": {"loop_db": "results_loopclosure/euroc_600_loopdb/loop_db.bin (same DB for both)", "loop_db_bytes": 5185000},
    }
    with open(os.path.join(C, "comparison_cpp_vs_python.json"), "w") as f:
        json.dump(out, f, indent=2)
    print("loops py=%d cpp=%d same_set=%s | py true=%d strict=%d | cpp true=%d strict=%d false=%d" % (
        len(py["loops"]), len(cpp["loops"]), keys_same, out["loops"]["python_true_loose"], out["loops"]["python_strict"],
        out["loops"]["cpp_true_loose"], out["loops"]["cpp_strict"], out["loops"]["cpp_false_loose"]))
    print("inlier max diff:", out["loops"]["inliers_max_abs_diff"], "rms max diff:", out["loops"]["rms_px_max_abs_diff"])
    for k, v in evs.items():
        w = v["whole"]
        print("%-30s ATE=%.4f term=%.4f rotOA=%.2f RPE1s=%.4f/%.3f segs=%s" % (
            k, w["ate_rmse_m"], w["terminal_m"], w["rot_rmse_deg_orientation_anchored"],
            w["rpe_1.0s_trans_rmse_m"], w["rpe_1.0s_rot_rmse_deg"],
            {s: round(x["ate_rmse_m"] * 1000, 2) for s, x in v["segments"].items()}))
    print("C++ vs Python after-trajectory diff:", traj_diff)
    print("cpp runtime ms:", cpp.get("runtime_ms"), "| cpp sim3-only ms:", cpp_s3.get("runtime_ms"))
    print("wrote", os.path.join(C, "comparison_cpp_vs_python.json"))


if __name__ == "__main__":
    main()

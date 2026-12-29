#!/usr/bin/env python3
"""task-49: aggregate loop-closure evidence into results_loopclosure/summary_loopclosure.json."""
import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
L = os.path.join(ROOT, "results_loopclosure")


def jl(p):
    if not os.path.exists(p):
        return None
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest() if os.path.exists(p) else None


out = {"task": "task-49 loop closure detection + PnP/Sim3 verification + pose graph (mono_vo 2.2 loop DB; EuRoC 600)",
       "date": "2026-12-29"}
lc = jl(os.path.join(L, "loopclosure_euroc600.json"))
if lc:
    out["loopclosure"] = {k: lc[k] for k in (
        "loop_db_kfs_total", "tracked_kfs", "candidate_pairs", "verified_pairs", "accepted_loops",
        "accepted_true_loops", "accepted_strict_loops", "accepted_false_loops", "segment_sim3",
        "segment_alignment_to_ref0_scale", "pose_graph", "before", "after") if k in lc}
    out["loops"] = lc.get("loops", [])
out["invariance"] = {
    "loopdb_run_sha256": sha(os.path.join(L, "euroc_600_loopdb", "trajectory_tum.txt")),
    "default_2_2_run_sha256": sha(os.path.join(L, "euroc_600_noba_2_2", "trajectory_tum.txt")),
    "task15_baseline_sha256": sha(os.path.join(ROOT, "results", "euroc_mh01_mono", "trajectory_tum.txt")),
}
out["invariance"]["identical"] = (out["invariance"]["loopdb_run_sha256"] == out["invariance"]["task15_baseline_sha256"] ==
                                  out["invariance"]["default_2_2_run_sha256"])
ldb = os.path.join(L, "euroc_600_loopdb", "loop_db.bin")
if os.path.exists(ldb):
    out["loop_db"] = {"file": "results_loopclosure/euroc_600_loopdb/loop_db.bin", "bytes": os.path.getsize(ldb), "sha256": sha(ldb)}
abl = jl(os.path.join(L, "loopclosure_euroc600_sim3only.json"))
if abl:
    out["ablation_sim3_only_no_posegraph"] = {"before": abl["before"]["whole"], "after": abl["after"]["whole"],
                                              "after_segments": abl["after"]["segments"]}
out["baseline_2_1_metrics"] = (jl(os.path.join(ROOT, "results_loop", "euroc_600_noba_final", "metrics.json")) or {}).get("whole_trajectory")
out["loopdb_run_metrics"] = (jl(os.path.join(L, "euroc_600_loopdb", "metrics.json")) or {}).get("whole_trajectory")
out["not_done"] = {
    "online_engine": "loop detection/verification/pose graph are OFFLINE post-processing of the engine loop DB; no online loop correction in mono_vo engine/CLI yet; --loop-closure only records loop DB; not tested on Android",
    "map_update": "only trajectory corrected; map landmarks not updated/rebuilt; loop-closure corrected trajectory not fed back into VO",
    "full_sequence": "only EuRoC 600; no full 3682 sequence / high-drift long loop test",
    "android": "not integrated/tested; no Android v8",
}
with open(os.path.join(L, "summary_loopclosure.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(L, "summary_loopclosure.json"))
if lc:
    b, a = lc["before"]["whole"], lc["after"]["whole"]
    print("loops: accepted=%d true=%d strict=%d false=%d | candidates=%d verified=%d" % (
        lc["accepted_loops"], lc["accepted_true_loops"], lc["accepted_strict_loops"], lc["accepted_false_loops"],
        lc["candidate_pairs"], lc["verified_pairs"]))
    print("whole before: ATE=%.4f RPE1s=%.4f/%.3f rotOA=%.3f" % (b["ate_rmse_m"], b["rpe_1.0s_trans_rmse_m"], b["rpe_1.0s_rot_rmse_deg"], b["rot_rmse_deg_orientation_anchored"]))
    print("whole after : ATE=%.4f RPE1s=%.4f/%.3f rotOA=%.3f" % (a["ate_rmse_m"], a["rpe_1.0s_trans_rmse_m"], a["rpe_1.0s_rot_rmse_deg"], a["rot_rmse_deg_orientation_anchored"]))
    print("before segs:", {k: round(v["ate_rmse_m"] * 1000, 2) for k, v in lc["before"]["segments"].items()})
    print("after  segs:", {k: round(v["ate_rmse_m"] * 1000, 2) for k, v in lc["after"]["segments"].items()})
print("invariance identical:", out["invariance"]["identical"])

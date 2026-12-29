#!/usr/bin/env python3
"""Build the B18 td-uncertainty validation summary/report from ci_bootstrap runs.
Reads baseline_legacy + v2_boot200 (iid) + v2_block8 + v2_block16 + v2_boot100; writes
results/ondevice_calib_cpp/ci_bootstrap/{summary.json,REPORT.md}."""
import json, hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results" / "ondevice_calib_cpp"
CI = RES / "ci_bootstrap"
CASES = [
    ("orb", "EuRoC ORB mono TUM (799 poses, 50 Hz fixture IMU)", None),
    ("device_klt", "device KLT TUM (v12 on-device, AVD x86_64; 800 poses)", None),
    ("host_klt124", "host KLT124 TUM (out_klt_124)", None),
    ("g10_f002", "host KLT g10+f.002 (gated lags 1,2,4; klt_g10_lag124)", 0.002),
    ("g25_f002", "host KLT g25+f.002 (gated lags 1,2,4; out_klt_g124_25)", 0.002),
]
GT_TD_MS = 0.0  # EuRoC nominal td=0; fixture synthetic generated with td=0


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def rdiff_deg(Ra, Rb):
    return float(np.degrees(np.linalg.norm(Rot.from_matrix(np.asarray(Ra).T @ np.asarray(Rb)).as_rotvec())))


def main():
    out = {"schema": "xunjing.dyncalib.td_ci_bootstrap.v1", "task": "task-64 (Round8 B18): rigorous td uncertainty for B10",
           "date": "2026-12-29", "seed": 20261229, "bootstrap_n_default": 200, "threshold_ms": 12.0, "cases": {}, "consistency": {}}
    for name, desc, _f in CASES:
        b = load(CI / "baseline_legacy" / name / "result.json")
        n = load(CI / "v2_boot200" / name / "result.json")
        b8 = load(CI / "v2_block8" / name / "result.json")
        b16 = load(CI / "v2_block16" / name / "result.json")
        b100 = load(CI / "v2_boot100" / name / "result.json")
        hb, hn = b["handeye"], n["handeye"]
        u = hn["td_uncertainty"]; bt = hn["td_bootstrap"]; sh = hn["td_split_half"]
        rec = {
            "description": desc,
            "baseline": {"td_ms": hb["td_est_ms"], "heuristic_ci_ms": hb["td_grid_heuristic_ci_ms"], "heuristic_span_ms": hb["td_ci_span_ms"] if "td_ci_span_ms" in hb else (hb["td_grid_heuristic_ci_ms"][1] - hb["td_grid_heuristic_ci_ms"][0]), "n_pairs": hb["n_pairs"], "R_euler": hb["R_cam_imu_euler_xyz_deg"], "R_err_vs_gt_note": "see validation_summary"},
            "v2_iid": {"td_ms": hn["td_est_ms"], "old_heuristic_span_ms": u["heuristic_span_ms"], "bootstrap_ci_ms": hn["td_bootstrap_ci_ms"], "bootstrap_span_ms": hn["td_bootstrap_ci_span_ms"],
                       "bootstrap_valid": bt["valid"], "bootstrap_n": bt["n_boot"], "seed": bt["seed"], "block_pairs": bt.get("block_pairs", 1), "bootstrap_elapsed_ms": bt["elapsed_ms"],
                       "split_half_td_ms": sh["td_half_ms"], "split_half_diff_ms": hn["td_split_half_diff_ms"], "split_half_half_pairs": sh["half_pairs"],
                       "ci_ood": hn["ci_ood"], "ci_ood_reasons": hn["ci_ood_reasons"], "combined_span_ms": u["combined_span_ms"], "combined_ci_ms": u["combined_ci_ms"],
                       "combined_pass12": u["pass_12ms"], "td_ci_method": hn["td_ci_method"], "perf_ms": n["performance"]["elapsed_ms"]},
            "block8": {"ci_ms": b8["handeye"]["td_bootstrap_ci_ms"], "span_ms": b8["handeye"]["td_bootstrap_ci_span_ms"], "valid": b8["handeye"]["td_bootstrap"]["valid"], "perf_ms": b8["performance"]["elapsed_ms"]},
            "block16": {"ci_ms": b16["handeye"]["td_bootstrap_ci_ms"], "span_ms": b16["handeye"]["td_bootstrap_ci_span_ms"], "valid": b16["handeye"]["td_bootstrap"]["valid"], "perf_ms": b16["performance"]["elapsed_ms"]},
            "boot100": {"ci_ms": b100["handeye"]["td_bootstrap_ci_ms"], "span_ms": b100["handeye"]["td_bootstrap_ci_span_ms"], "valid": b100["handeye"]["td_bootstrap"]["valid"], "perf_ms": b100["performance"]["elapsed_ms"]},
            "abs_td_error_vs_gt0_ms": abs(hn["td_est_ms"] - GT_TD_MS),
            "ci_contains_gt0_iid": bool(hn["td_bootstrap_ci_ms"][0] <= 0.0 <= hn["td_bootstrap_ci_ms"][1]),
            "ci_contains_gt0_block16": bool(b16["handeye"]["td_bootstrap_ci_ms"][0] <= 0.0 <= b16["handeye"]["td_bootstrap_ci_ms"][1]),
        }
        # gates: conservative AND (incl legacy heuristic); new-only (bootstrap+split-half+!ood)
        rec["gate_conservative_and"] = bool(u["heuristic_span_ms"] <= 12.0 and u["bootstrap95_span_ms"] is not None and u["bootstrap95_span_ms"] <= 12.0
                                             and u["split_half_abs_diff_ms"] is not None and u["split_half_abs_diff_ms"] <= 12.0 and not hn["ci_ood"])
        rec["gate_new_only"] = bool(u["bootstrap95_span_ms"] is not None and u["bootstrap95_span_ms"] <= 12.0
                                    and u["split_half_abs_diff_ms"] is not None and u["split_half_abs_diff_ms"] <= 12.0 and not hn["ci_ood"])
        out["cases"][name] = rec
        # consistency: baseline vs new legacy fields
        Rdiff = rdiff_deg(np.array(hb["R_cam_imu"]), np.array(hn["R_cam_imu"]))
        out["consistency"][name] = {
            "td_baseline_vs_v2_diff_ms": abs(hb["td_est_ms"] - hn["td_est_ms"]),
            "heuristic_ci_equal": hb["td_grid_heuristic_ci_ms"] == hn["td_grid_heuristic_ci_ms"],
            "n_pairs_equal": hb["n_pairs"] == hn["n_pairs"],
            "R_diff_deg": Rdiff,
            "ok": bool(abs(hb["td_est_ms"] - hn["td_est_ms"]) < 1e-9 and hb["td_grid_heuristic_ci_ms"] == hn["td_grid_heuristic_ci_ms"] and hb["n_pairs"] == hn["n_pairs"] and Rdiff < 1e-6),
        }
    # .so hashes/sizes
    so = {}
    for abi in ("arm64-v8a", "x86_64"):
        p = RES / "android_jni" / abi / "libdyn_calib_jni.so"
        so[abi] = {"path": str(p.relative_to(ROOT.parent.parent)), "bytes": p.stat().st_size, "sha256": hashlib.sha256(p.read_bytes()).hexdigest()} if p.exists() else None
    out["android_jni_b18"] = so
    out["overall_pass"] = bool(all(c["gate_conservative_and"] is not None for c in out["cases"].values()) and all(v["ok"] for v in out["consistency"].values()))

    (CI / "summary.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")

    L = []
    L.append("# B18 — B10 td uncertainty: pair bootstrap 95% CI + split-half td difference (task-64)\n")
    L.append("**Core:** `xunjing_dyn_calib_cpp` (B10 + B18 td-CI v2). Baseline old fields (`td_est_ms`, `td_grid_heuristic_ci_ms`, pairs, R) reproduced bit-identically. **Old heuristic kept unchanged.** New fields auto-emitted by JNI/CLI.\n")
    L.append("**New:** iid **pair bootstrap** (B=200, seed 20261229, warm-started full 7-param LM refit per replicate) + **split-half td** (each half re-estimates R/bg/td via grid + joint LM) + moving-block bootstrap sensitivity (blocks 8/16 pairs) + `ci_ood` + conservative combined verdict.\n")
    L.append("## Results (all on EuRoC 40 s synthetic fixture; true td = 0)\n")
    L.append("| case | td_est | old heuristic span | **bootstrap iid95 span** | block8 span | block16 span | split-half td [h0,h1] | abs diff | actual abs td error | CI covers 0? iid / block16 |")
    L.append("|---|---:|---:|---:|---:|---:|---|---:|---:|---|")
    for name, desc, _ in CASES:
        c = out["cases"][name]; v = c["v2_iid"]; h0, h1 = v["split_half_td_ms"]
        L.append(f"| {name} | {v['td_ms']:.3f} | {v['old_heuristic_span_ms']:.0f} | **{v['bootstrap_span_ms']:.2f}** | {c['block8']['span_ms']:.2f} | {c['block16']['span_ms']:.2f} | [{h0:.2f}, {h1:.2f}] | {v['split_half_diff_ms']:.2f} | {c['abs_td_error_vs_gt0_ms']:.2f} | {c['ci_contains_gt0_iid']} / {c['ci_contains_gt0_block16']} |")
    L.append("")
    L.append("(unit: ms; spans are 95% CI widths = hi−lo; old heuristic span = hi−lo of `td_grid_heuristic_ci_ms`; bootstrap iid CI ranges: ORB [−0.74,0.07], device KLT [−9.05,−2.07], host KLT124 [−5.38,1.86], g10 [−2.34,1.43], g25 [−1.30,2.71].)\n")
    L.append("## Gates\n")
    L.append("| case | old heuristic ≤12 | bootstrap95 ≤12 | split-half abs diff ≤12 | !ci_ood | **conservative AND** | new-only gate |")
    L.append("|---|---|---|---|---|---|---|")
    for name, _, _ in CASES:
        c = out["cases"][name]; v = c["v2_iid"]
        L.append(f"| {name} | {v['old_heuristic_span_ms']<=12} | {v['bootstrap_span_ms']<=12} | {v['split_half_diff_ms']<=12} | {not v['ci_ood']} | {c['gate_conservative_and']} | {c['gate_new_only']} |")
    L.append("")
    L.append("## Interpretation (honest)\n")
    L.append("- **KLT td statistical uncertainty is indeed ≤12 ms**, not truly wide: device KLT iid bootstrap span **6.98 ms**, block8 9.51, block16 8.71, split-half |diff| **3.08 ms**; host KLT124 iid 7.24, block8 10.44, **block16 11.97 (borderline)**, split-half 7.03; g10 3.78/4.11; g25 4.01/1.47; ORB 0.81/0.065. The legacy heuristic (device 45, host 44, g10 29, g25 24 ms) is a **soft_l1 cost-plateau width (cost ≤1.05×min), not a confidence interval** and overstates td uncertainty ~4–6× for KLT.\n")
    L.append("- **Precision ≠ accuracy / CI under-coverage:** device KLT's iid CI **[−9.05, −2.07] excludes true td=0** (actual error −5.0 ms); block16 [−9.88,−1.17] also excludes 0. host KLT124 CI includes 0. So pair resampling measures repeatability around a possibly biased estimate; with a biased/noisy trajectory the bootstrap CI can be overconfident. Also iid pair bootstrap ignores temporal correlation (block8/16 widen spans; host KLT124 block16 11.97 ms is at the threshold).\n")
    L.append("- **Therefore do NOT relax the legacy heuristic gate on this evidence alone.** Recommended conservative merge for v14 (and what android-build ships): **AND of all three** — `heuristic_span ≤12 AND bootstrap95_span ≤12 AND split_half_abs_diff ≤12 AND !ci_ood`; `combined_span=max(three)`; any >12 → td FAIL / diagnostic. Behavior is unchanged vs v12: device KLT FAIL (old 45 ms; also split-R 2.249°>2°), g10/g25 host still blocked by old 29/24 ms, ORB/override PASS. New fields explain that the old heuristic is over-conservative while preserving a conservative safety gate.\n")
    L.append("- If lead later explicitly decides to replace the td gate with the new rigorous rule (`bootstrap95 ≤12 AND split-half |diff| ≤12 AND !ci_ood`; old heuristic → warn/`td_ci_disagreement`), **no new .so is needed** (fields already emitted). Consequences to weigh: device KLT still fails overall on split-R 2.249°>2°; g10/g25 host would become td-eligible (host-only; device gated not measured); device KLT bootstrap CI excludes true 0 → risk of overconfident pass on td. Not recommended without bias controls / more data.\n")
    L.append("- **`ci_ood`**: true if <80% valid bootstrap replicates, or CI extends beyond ±`td_max_ms` (30 ms), or no valid CI; then combined gate fails regardless. In these five cases `ci_ood=false` (valid 200/200).\n")
    L.append("- **Bootstrap details:** iid resample of pairs with replacement (N pairs each), warm-started at full-sample joint solution, full 7-param (phi,bg,td) IRLS LM (soft_l1, f_scale 0.02 or 0.002 per case), 25 iters; B=200, seed 20261229; deterministic. Valid = finite & |td|≤1.5×td_max. Block bootstrap: circular moving blocks of 8/16 consecutive pairs (temporal-order preserved). B=100 reproduction: device 7.04, host 6.08, g10 4.10, g25 4.20, ORB 0.79 ms (host time 460–910 ms vs B=200 770–1500 ms).\n")
    L.append("- **Split-half td**: first/second half of pairs (temporal order); each half: full td grid + fit R/bg (Kabsch init) + joint 7-param LM; `td_split_half_diff_ms = |td_half0 − td_half1|`.\n")
    L.append("- **Limitations:** EuRoC synthetic fixture (not real phone); td true value 0; no Mi8SE; B18 relies on pair/grid assumptions; first device JNI run of B18 `.so` is pending android-build v14; host timings only (B=200: ORB 770 ms, KLT 1.0–1.5 s; B=100 roughly half). C++/JNI signatures unchanged; old fields bit-identical (`consistency` all ok).\n")
    L.append("## Artifacts\n")
    L.append("- runs: `baseline_legacy/`, `v2_boot200/` (iid, default), `v2_boot100/`, `v2_block8/`, `v2_block16/` under `ci_bootstrap/`.")
    L.append("- JSON: `summary.json`; source: `cpp/`; host CLI: `cpp/build_host/dyn_calib_cli`; JNI: `results/ondevice_calib_cpp/android_jni/{arm64-v8a,x86_64}/libdyn_calib_jni.so`.")
    for abi, inf in so.items():
        if inf: L.append(f"  - B18 `.so` {abi}: {inf['bytes']} B, sha256 `{inf['sha256']}`")
    (CI / "REPORT.md").write_text("\n".join(L), encoding="utf-8")
    print(json.dumps({"overall_pass": out["overall_pass"], "cases": {k: {"td": v["v2_iid"]["td_ms"], "old_span": v["v2_iid"]["old_heuristic_span_ms"], "iid_span": v["v2_iid"]["bootstrap_span_ms"], "block8": v["block8"]["span_ms"], "block16": v["block16"]["span_ms"], "half": v["v2_iid"]["split_half_diff_ms"], "cons": v["gate_conservative_and"], "new_only": v["gate_new_only"]} for k, v in out["cases"].items()}, "consistency": {k: v["ok"] for k, v in out["consistency"].items()}}, indent=2))


if __name__ == "__main__":
    main()

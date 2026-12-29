#!/usr/bin/env python3
"""task-69: B10 pair-level gyro-angle gate grid on device v11 mono_vo TUM, device v14 KLT TUM, host KLT124, ORB.
Uses modified B10 copy b10_pairgate/dyn_calib_cli_pairgate (current B10 + pair_gate_deg option + B18 bootstrap/split CI).
Pair gate: drop pair (i,j) if |angle(R_i^T R_j) - |integral(gyro - static_bias)|(t_i..t_j)| > gateDeg; no angle replacement."""
import json, os, subprocess
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag","pair_gate"); FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
BIN=os.path.join(KD,"b10_pairgate","dyn_calib_cli_pairgate"); IMU=os.path.join(FX,"imu.csv"); META=os.path.join(FX,"meta.json")
SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
AND=os.path.join(VIO,"..","..","android"); HOST=os.path.join(AND,"build-logs","slam-12.0.0-ondevice-orbcalib")
TRAJS={"v11_mono_vo_device":os.path.join(AND,"artifacts","v11.0.0-ondevice-calib","device-run","camera_trajectory_tum_ondevice.txt"),
       "v14_klt_device":os.path.join(AND,"artifacts","v14.0.0-ondevice-klt-gate","device-run","camera_trajectory_tum_klt_gate.txt"),
       "host_klt124":os.path.join(HOST,"out_klt_124","traj_klt.txt"),
       "orb_slam3":os.path.join(VIO,"results","dynamic_capture_test","run_50hz_orb","camera_trajectory_tum.txt")}
s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4); RGT=T[:3,:3].T
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
def run(tag,tum,gate,f):
    out=os.path.join(RES,tag); os.makedirs(out,exist_ok=True)
    opts=json.dumps({"f_scale_rad":f,"pair_gate_deg":gate,"bootstrap_n":200})
    p=subprocess.run([BIN,"--traj",tum,"--imu",IMU,"--meta",META,"--out",out,"--options-json",opts],capture_output=True,text=True)
    rj=os.path.join(out,"result.json")
    r={"tag":tag,"gate":gate,"f":f,"exit":p.returncode}
    if not os.path.exists(rj): r["error"]="no result"; r["stderr"]=p.stderr[-300:]; return r
    j=json.load(open(rj)); h=j.get("handeye") or {}; qc=j.get("qc") or {}
    r.update({"status":j.get("status"),"qc":qc.get("overall"),"ready":qc.get("ready_for_R_td")})
    if not h: r["fails"]=qc.get("fails"); return r
    def span(ci): return float(ci[1]-ci[0]) if isinstance(ci,list) and len(ci)==2 else None
    tu=h.get("td_uncertainty") or {}; bs=h.get("td_bootstrap") or {}
    r.update({"pairs":h.get("n_pairs"),"pairs_raw":h.get("n_pairs_raw"),"gate_rejected":h.get("pair_gate_rejected"),
              "gate_considered":h.get("pair_gate_considered"),"gate_mean_abs_diff_deg":h.get("pair_gate_mean_abs_diff_deg"),
              "R_err_deg":ang(np.array(h["R_cam_imu"]).T@RGT),"td_err_ms":h.get("td_est_ms"),
              "td_grid_heuristic_ci_ms":span(h.get("td_grid_heuristic_ci_ms")),"td_bootstrap_ci_span_ms":h.get("td_bootstrap_ci_span_ms"),
              "td_split_half_diff_ms":h.get("td_split_half_diff_ms"),"combined_span_ms":tu.get("combined_span_ms"),"combined_pass12":tu.get("pass_12ms"),
              "resid_med":h.get("residuals_deg",{}).get("median"),"resid_p90":h.get("residuals_deg",{}).get("p90"),
              "split_R_diff":h.get("split_half",{}).get("R_diff_deg"),"converged":h.get("converged"),
              "boot_valid":bs.get("valid"),"boot_n":bs.get("n_boot")})
    r["targets"]={"R<1.5":r["R_err_deg"]<1.5,"|td_err|<1":abs(r["td_err_ms"])<1.0,"split<2":r["split_R_diff"]<2.0,
                  "resid_med<0.4":r["resid_med"]<0.4,"p90<4":r["resid_p90"]<4.0,
                  "heurCI<=12":r["td_grid_heuristic_ci_ms"] is not None and r["td_grid_heuristic_ci_ms"]<=12.0,
                  "bootCI_span<=12":r["td_bootstrap_ci_span_ms"] is not None and r["td_bootstrap_ci_span_ms"]<=12.0,
                  "tdhalf<=12":r["td_split_half_diff_ms"] is not None and r["td_split_half_diff_ms"]<=12.0,
                  "combined_pass12":bool(r["combined_pass12"]),"conv":bool(r["converged"])}
    # B10/page-like pass: exclude R_err (GT not available on device) and strict resid<0.4 (page accepted .479); use task strict flags separately.
    r["b10_ci_v2_pass"]=bool(r["targets"]["heurCI<=12"] and r["targets"]["bootCI_span<=12"] and r["targets"]["tdhalf<=12"] and r["targets"]["combined_pass12"] and r["converged"])
    r["all_strict_targets"]=all(r["targets"].values())
    return r

def main():
    os.makedirs(RES,exist_ok=True)
    gates=[("inf",0.0),("g25",25.0),("g15",15.0),("g10",10.0),("g5",5.0)]
    out={"task":"task-69 B10 pair-level gyro-angle gate (keep angle/td signals; drop bad pairs only)","data":{},
         "note":"pair gate: reject pair if |angle(R_i^T R_j) - |gyro integral minus static bias| t_i..t_j| > gateDeg; uses B10 bg0 (quietest 1s window) and GyroInt at td=0; no angle replacement, no axis; B10 current source + B18 bootstrap CI/split-half; f_scale=.002/.02; gates 5/10/15/25/inf."}
    for name,path in TRAJS.items():
        if not os.path.exists(path): print("missing",path); continue
        nt=sum(1 for l in open(path) if l.strip() and not l.startswith("#"))
        info={"path":path,"n_tum_rows":nt,"results":[]}
        print("=== %s (%d rows) ==="%(name,nt))
        for gate_label,gate in gates:
            for f in (0.002,0.02):
                tag="%s_%s_f%.3f"%(name,gate_label,f)
                r=run(tag,path,gate,f); r["gate_label"]=gate_label; r["tum"]=name; info["results"].append(r)
                if "R_err_deg" in r:
                    t=r["targets"]
                    print(" %-4s f=%.3f | pairs=%3s/%3s rej=%3s Δmean=%.2f | R=%.3f td=%+.3f | split=%.3f | res=%.3f p90=%.3f | heurCI=%s bootCI=%s tdhalf=%s comb=%s | conv=%s | strict=%s ciV2=%s"%(
                        gate_label,f,r["pairs"],r["pairs_raw"],r["gate_rejected"],r["gate_mean_abs_diff_deg"],r["R_err_deg"],r["td_err_ms"],r["split_R_diff"],r["resid_med"],r["resid_p90"],
                        (("%.1f"%r["td_grid_heuristic_ci_ms"]) if r["td_grid_heuristic_ci_ms"] is not None else "-"),
                        (("%.1f"%r["td_bootstrap_ci_span_ms"]) if r["td_bootstrap_ci_span_ms"] is not None else "-"),
                        (("%.2f"%r["td_split_half_diff_ms"]) if r["td_split_half_diff_ms"] is not None else "-"),
                        r["combined_pass12"],r["converged"],r["all_strict_targets"],r["b10_ci_v2_pass"]))
                else:
                    print(" %-4s f=%.3f FAILED status=%s fails=%s"%(gate_label,f,r.get("status"),r.get("fails")))
        out["data"][name]=info
        json.dump(out,open(os.path.join(RES,"pair_gate_results.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"pair_gate_results.json"))
if __name__=="__main__": main()

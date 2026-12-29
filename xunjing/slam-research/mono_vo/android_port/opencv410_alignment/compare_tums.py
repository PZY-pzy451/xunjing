#!/usr/bin/env python3
"""task-76: quantify host4.10 TUM vs device TUM (same 556 rows? numeric diffs?)."""
import json, os, hashlib
HERE=os.path.dirname(os.path.abspath(__file__))
def load(p):
    rows=[]
    for ln in open(p,encoding='utf-8',errors='replace'):
        s=ln.strip()
        if not s or s.startswith('#'): continue
        v=s.split()
        if len(v)>=8:
            try: rows.append([float(x) for x in v[:8]])
            except ValueError: pass
    return rows
def sha(p): return hashlib.sha256(open(p,'rb').read()).hexdigest()
a=load(os.path.join(HERE,'device_reference','device_trajectory_tum.txt'))
b=load(os.path.join(HERE,'ocv410_run_output','trajectory_tum.txt'))
out={"device_rows":len(a),"host410_rows":len(b),"same_row_count":(len(a)==len(b)),"device_sha":sha(os.path.join(HERE,'device_reference','device_trajectory_tum.txt')),"host410_sha":sha(os.path.join(HERE,'ocv410_run_output','trajectory_tum.txt'))}
if len(a)==len(b):
    maxd=[0.0]*7; ndiff=0; first=[]
    for k,(ra,rb) in enumerate(zip(a,b)):
        diffs=[abs(x-y) for x,y in zip(ra[1:],rb[1:])]
        if any(d>1e-12 for d in diffs): ndiff+=1
        for i,d in enumerate(diffs): maxd[i]=max(maxd[i],d)
        if any(d>1e-12 for d in diffs) and len(first)<5: first.append({"row":k,"t":ra[0],"a":ra[1:],"b":rb[1:],"maxdiff":max(diffs)})
    out.update({"rows_with_numeric_diff":ndiff,"max_abs_diff_tx_ty_tz_qx_qy_qz_qw":maxd,"max_overall_diff":max(maxd),"first_diffs":first})
    # timestamp differences
    out["max_abs_time_diff"]=max(abs(x[0]-y[0]) for x,y in zip(a,b))
json.dump(out,open(os.path.join(HERE,'tum_diff_host410_vs_device.json'),'w'),indent=2)
print(json.dumps(out,indent=2)[:2500])

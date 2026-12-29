#!/usr/bin/env python3
"""task-76: compare loop sets between host OpenCV 4.2 expected, v17 device (OpenCV 4.10), and optional host OpenCV 4.10 run."""
import json, os, sys, hashlib
HERE=os.path.dirname(os.path.abspath(__file__))
def sha(p):
    h=hashlib.sha256()
    with open(p,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()
def loop_key(l): return (int(l['old_frame']),int(l['new_frame']))
def stats(path):
    j=json.load(open(path)); pg=j.get('pose_graph',{})
    loops=j.get('loops',[])
    return {"path":path,"accepted_loops":j.get('accepted_loops'),"verified_pairs":j.get('verified_pairs'),"candidate_pairs":j.get('candidate_pairs'),
            "loop_db_kfs":j.get('loop_db_kfs'),"tracked_kfs":j.get('tracked_kfs'),
            "cross_seg":sum(1 for l in loops if l.get('cross_seg')),"same_seg":sum(1 for l in loops if not l.get('cross_seg')),
            "gn_iterations":pg.get('gn_iterations'),"graph_nodes":pg.get('nodes'),"odom_edges":pg.get('odom_edges'),"loop_edges":pg.get('loop_edges'),
            "cost_before":pg.get('cost_before'),"cost_after":pg.get('cost_after'),
            "segment_alignment_to_ref0_scale":j.get('segment_alignment_to_ref0_scale'),"runtime_ms":j.get('runtime_ms'),
            "loops":[loop_key(l) for l in loops]}
def main():
    host=stats(os.path.join(HERE,'..','demo_euroc600','expected','loopclosure_expected.json'))
    dev=stats(os.path.join(HERE,'device_reference','device_loopclosure_cpp.json'))
    out={"host_opencv42":{k:v for k,v in host.items() if k!='loops'},"device_opencv410":{k:v for k,v in dev.items() if k!='loops'}}
    hs=set(host['loops']); ds=set(dev['loops'])
    out["device_vs_host"]={"overlap":len(hs&ds),"host_only":len(hs-ds),"device_only":len(ds-hs),"device_loops_sha256":hashlib.sha256(json.dumps(sorted(ds)).encode()).hexdigest(),"host_loops_sha256":hashlib.sha256(json.dumps(sorted(hs)).encode()).hexdigest()}
    # optional host4.10 JSON
    hp=os.path.join(HERE,'ocv410_run_output','loopclosure_cpp.json')
    if os.path.exists(hp):
        h10=stats(hp); h10s=set(h10['loops']); out["host_opencv410"]={k:v for k,v in h10.items() if k!='loops'}
        out["host410_vs_device"]={"overlap":len(h10s&ds),"device_only":len(ds-h10s),"host410_only":len(h10s-ds)}
        out["host410_vs_host42"]={"overlap":len(h10s&hs),"host42_only":len(hs-h10s),"host410_only":len(h10s-hs)}
        out["host410_loops_sha256"]=hashlib.sha256(json.dumps(sorted(h10s)).encode()).hexdigest()
        out["host410_vs_device_identical_loop_set"]=(h10s==ds)
        out["host410_vs_device_identical_tum_sha"]=(sha(os.path.join(HERE,'ocv410_run_output','trajectory_tum.txt'))==sha(os.path.join(HERE,'device_reference','device_trajectory_tum.txt')) if os.path.exists(os.path.join(HERE,'ocv410_run_output','trajectory_tum.txt')) else None)
    out["tum_sha256"]={"host42":sha(os.path.join(HERE,'..','demo_euroc600','expected','trajectory_expected_tum.txt')),"device":sha(os.path.join(HERE,'device_reference','device_trajectory_tum.txt'))}
    hp2=os.path.join(HERE,'ocv410_run_output','trajectory_tum.txt')
    if os.path.exists(hp2): out["tum_sha256"]["host410"]=sha(hp2)
    json.dump(out,open(os.path.join(HERE,'loop_set_comparison.json'),'w'),indent=2)
    print(json.dumps(out,indent=2))
if __name__=="__main__": main()

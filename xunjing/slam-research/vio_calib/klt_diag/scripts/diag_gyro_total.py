#!/usr/bin/env python3
"""Check total integrated gyro angle vs GT/ORB/KLT cumulative relative angle; resolve over-rotation question."""
import os, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
IMU=os.path.join(FX,"imu.csv")
def load():
    tg=[]; w=[]
    for line in open(IMU):
        s=line.strip()
        if not s or s.startswith("#") or s.startswith("timestamp"): continue
        v=s.split(",")
        if len(v)<7 or v[2]!="gyro": continue
        tg.append(float(v[0])*1e-9); w.append([float(v[3]),float(v[4]),float(v[5])])
    return np.array(tg), np.array(w)
def main():
    tg,w=load()
    print("gyro samples",len(tg),"t=[%.3f, %.3f]"%(tg[0],tg[-1]))
    # candidate biases: mean first 0.4s? (pre-margin only .005s), mean last 10s, B10 ORB static bias values
    cands={"mean_last10s":w[tg>=tg[-1]-10].mean(axis=0),
           "median_all":np.median(w,axis=0),
           "median_last10s":np.median(w[tg>=tg[-1]-10],axis=0),
           "b10_orb_bias":np.array([-0.003301705,0.022375313,0.078974336]),
           "zero":np.zeros(3)}
    for name,b in cands.items():
        ww=w-b
        ang=np.sum(np.linalg.norm(ww,axis=1)*np.diff(tg,prepend=tg[0])) # rough left-endpoint
        # precise trapezoid vector norm integral
        ang2=np.trapz(np.linalg.norm(ww,axis=1),tg)
        print("%-16s bias=%s | total integral=%.1f deg (trapz %.1f)"%(name,np.round(b,4),np.degrees(ang),np.degrees(ang2)))
    # also get B10 static bias from host ORB result
    import json
    p=os.path.join(VIO,"results","orb_relrot","b10_orb_ref","result.json")
    if os.path.exists(p):
        j=json.load(open(p)); h=j.get("handeye",{}); print("B10 orb static_bias_init_rad_s:",h.get("static_bias_init_rad_s"),"gyro_bias_est:",h.get("gyro_bias_est_rad_s"))
if __name__=="__main__": main()

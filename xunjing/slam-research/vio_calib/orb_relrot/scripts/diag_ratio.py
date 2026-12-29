#!/usr/bin/env python3
"""Compare per-step rotation angle: GT vs ORB-SLAM3 vs our essential TUM. GT only for evaluation."""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VIO = os.path.abspath(os.path.join(HERE, "..", ".."))
FIX = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
BODY = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "body_gt_oracle.tum")
SENSOR = os.path.join(VIO, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")
ORB = os.path.join(VIO, "results", "dynamic_capture_test", "run_50hz_orb", "camera_trajectory_tum.txt")
ESS = os.path.join(VIO, "results", "orb_relrot", "adj_s1_v2", "trajectory_tum.txt")

def load_tum(path):
    ts=[]; ps=[]; qs=[]
    for line in open(path):
        s=line.strip()
        if not s or s.startswith('#'): continue
        v=[float(x) for x in s.split()[:8]]
        if len(v)<8: continue
        ts.append(v[0]); ps.append(v[1:4]); qs.append(v[4:8])
    t=np.array(ts); ps=np.array(ps); qs=np.array(qs)
    if np.median(t)>1e11: t=t/1e9
    x,y,z,w=qs[:,0],qs[:,1],qs[:,2],qs[:,3]
    R=np.empty((len(t),3,3))
    R[:,0,0]=1-2*(y*y+z*z);R[:,0,1]=2*(x*y-z*w);R[:,0,2]=2*(x*z+y*w)
    R[:,1,0]=2*(x*y+z*w);R[:,1,1]=1-2*(x*x+z*z);R[:,1,2]=2*(y*z-x*w)
    R[:,2,0]=2*(x*z-y*w);R[:,2,1]=2*(y*z+x*w);R[:,2,2]=1-2*(x*x+y*y)
    o=np.argsort(t,kind='stable'); return t[o],ps[o],R[o]

def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
def load_gt():
    t=[];R=[]
    for line in open(BODY):
        s=line.strip()
        if not s or s.startswith('#'): continue
        v=[float(x) for x in s.split()]
        x,y,z,w=v[4:8]
        R.append(np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])); t.append(v[0])
    s=open(SENSOR).read();i=s.find('T_BS:');j=s.find('data:',i);lb=s.find('[',j);rb=s.find(']',lb)
    T=np.array([float(x) for x in s[lb+1:rb].replace('\n',' ').split(',')]).reshape(4,4)
    return np.array(t), np.array(R)@T[:3,:3][None]

def main():
    tg,Rg=load_gt()
    for name,path in [('ORB',ORB),('ESS',ESS)]:
        t,p,R=load_tum(path)
        # match to GT tolerance .02
        sel=[]; gi=[]
        for k in range(len(t)):
            j=int(np.abs(tg-t[k]).argmin())
            if abs(tg[j]-t[k])<=0.02: sel.append(k); gi.append(j)
        sel=np.array(sel); gi=np.array(gi)
        steps=[]
        for a in range(len(sel)-1):
            if 0.03<=t[sel[a+1]]-t[sel[a]]<=0.07:
                steps.append((ang(Rg[gi[a]].T@Rg[gi[a+1]]), ang(R[sel[a]].T@R[sel[a+1]])))
        st=np.array(steps)
        ratio=st[:,1]/np.maximum(st[:,0],1e-6)
        print(name,'n_steps',len(st),'sum_gt=%.1f sum_est=%.1f ratio_sum=%.3f'%(st[:,0].sum(),st[:,1].sum(),st[:,1].sum()/st[:,0].sum()),
              'per-step ratio median=%.2f'%np.median(ratio),'steps gt<0.1:',int((st[:,0]<0.1).sum()),'ess mean on gt<0.1: %.3f'%(st[st[:,0]<0.1,1].mean() if (st[:,0]<0.1).any() else -1))
        # bin by GT angle
        for lo,hi in [(0,0.2),(0.2,0.5),(0.5,1.0),(1.0,2.0),(2.0,10)]:
            m=(st[:,0]>=lo)&(st[:,0]<hi)
            if m.any(): print('   gt[%.1f,%.1f) n=%d mean_gt=%.3f mean_est=%.3f'%(lo,hi,m.sum(),st[m,0].mean(),st[m,1].mean()))
if __name__=='__main__': main()

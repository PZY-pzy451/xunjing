#!/usr/bin/env python3
"""Chain drift diagnostic (GT only for evaluation): compare adjacent relative-rotation estimators:
essential (undistorted, min-angle candidate), homography polar rotation, homography decomposition
(candidate selection rules).  Read-only on fixture; GT only for reporting."""
import csv, json, os
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
VIO = os.path.abspath(os.path.join(HERE, "..", ".."))
FIX = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
BODY = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "body_gt_oracle.tum")
SENSOR = os.path.join(VIO, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")

def q2R(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def ang(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))))
def load_gt():
    t=[];p=[];R=[]
    for line in open(BODY):
        s=line.strip()
        if not s or s.startswith('#'): continue
        v=[float(x) for x in s.split()]; t.append(v[0]); p.append(v[1:4]); R.append(q2R(v[4:8]))
    s=open(SENSOR).read(); i=s.find('T_BS:'); j=s.find('data:',i); lb=s.find('[',j); rb=s.find(']',lb)
    T=np.array([float(x) for x in s[lb+1:rb].replace('\n',' ').split(',')]).reshape(4,4)
    R=np.array(R); p=np.array(p); t=np.array(t)
    return t, p+np.einsum('nij,j->ni',R,T[:3,3]), R@T[:3,:3][None]

def main():
    rows=list(csv.DictReader(open(os.path.join(FIX,'frames.csv'))))
    meta=json.load(open(os.path.join(FIX,'meta.json'))); it=meta['camera']['intrinsics']
    K=np.array([[it['fx'],0,it['cx']],[0,it['fy'],it['cy']],[0,0,1]],float); D=np.array(it['distortion_coeffs'],float)
    tb,pg,Rg=load_gt()
    orb=cv2.ORB_create(nfeatures=800,scaleFactor=1.2,nlevels=8,edgeThreshold=31,firstLevel=0,WTA_K=2,scoreType=cv2.ORB_HARRIS_SCORE,patchSize=31,fastThreshold=20)
    frames=[]
    for r in rows:
        g=cv2.imread(os.path.join(FIX,r['filename']),cv2.IMREAD_GRAYSCALE)
        kp,des=orb.detectAndCompute(g,None); frames.append((kp,des,int(r['sensor_timestamp_ns'])/1e9))
    bf=cv2.BFMatcher(cv2.NORM_HAMMING,crossCheck=False)
    variants=['ess_minang','H_polar','H_dec_minang','H_dec_prev']
    Rs={v:[np.eye(3)] for v in variants}; prev={v:np.eye(3) for v in variants}
    okc={v:0 for v in variants}; first_ok=None
    for i in range(len(frames)-1):
        kp1,d1,_=frames[i]; kp2,d2,_=frames[i+1]
        knn=bf.knnMatch(d1,d2,k=2); used=set(); p1=[]; p2=[]
        for m in knn:
            if len(m)!=2: continue
            if m[0].distance<0.75*m[1].distance and m[0].distance<=64 and m[0].trainIdx not in used:
                used.add(m[0].trainIdx); p1.append(kp1[m[0].queryIdx].pt); p2.append(kp2[m[0].trainIdx].pt)
        if len(p1)<20:
            for v in variants: Rs[v].append(Rs[v][-1]*prev[v])
            continue
        p1=np.array(p1,np.float32); p2=np.array(p2,np.float32)
        u1=cv2.undistortPoints(p1.reshape(-1,1,2),K,D,None,K).reshape(-1,2)
        u2=cv2.undistortPoints(p2.reshape(-1,1,2),K,D,None,K).reshape(-1,2)
        E,mE=cv2.findEssentialMat(u1,u2,K,cv2.RANSAC,0.999,1.0)
        R1,R2,t=cv2.decomposeEssentialMat(E)
        Ress=R1 if ang(R1)<=ang(R2) else R2
        H,hm=cv2.findHomography(u1,u2,cv2.RANSAC,1.5)
        Hhat=H/H[2,2]
        M=np.linalg.inv(K)@Hhat@K
        U,S,Vt=np.linalg.svd(M); RH=U@Vt
        if np.linalg.det(RH)<0:
            U[:,-1]*=-1; RH=U@Vt
        try:
            nh,Rhs,ths,ns=cv2.decomposeHomographyMat(Hhat,K)
            Rmin=min(Rhs,key=ang)
            Rprev=min(Rhs,key=lambda R: ang(R.T@prev['H_dec_prev']))
        except Exception:
            Rmin=None; Rprev=None
        for v in variants: prev[v]=Rs[v][-1].transpose()@Rs[v][-1]  # placeholder
        # compute increment per variant (R_{j<-i}) and chain
        inc={'ess_minang':Ress,'H_polar':RH,'H_dec_minang':Rmin if Rmin is not None else Ress,'H_dec_prev':Rprev if Rprev is not None else Ress}
        for v in variants:
            Rinc=inc[v]; Rs[v].append(Rs[v][-1]@Rinc); prev[v]=Rinc; okc[v]+=1
    print('frames',len(frames),'ok pairs',okc)
    # evaluate: chained R_wc[k]=R[k]; GT camera R_wc from body*T_BS at frame times
    for v in variants:
        A=np.array(Rs[v]); errs=[]; tused=[]
        first=None
        for k in range(len(frames)):
            kk=k
            # R_wc[k] = A[k] (camera->world), GT camera R = Rg at nearest time
            t=first_ts=None
            t=frames[kk][2]; j=int(np.abs(tb-t).argmin())
            if abs(tb[j]-t)>0.02: continue
            if first is None:
                first=(j,kk); R_ao=Rg[j]@A[kk].T; tused.append(j); errs.append(0.0); continue
            errs.append(ang(Rg[j].T@R_ao@A[kk]))
        e=np.array(errs)
        print('%-14s n=%d rotOA mean=%.3f median=%.3f p95=%.3f max=%.3f last=%.3f'%(v,len(e),e.mean(),np.median(e),np.percentile(e,95),e.max(),e[-1]))
    # total rotation angle accumulated along GT path vs estimated path
    for v in variants:
        A=np.array(Rs[v]); s_est=sum(ang(A[i].T@A[i+1]) for i in range(len(A)-1))
        print('%s sum_est_rel_angle=%.1f deg'%(v,s_est))
    # GT camera cumulative angle on GT-matched consecutive frames
    idx=[int(np.abs(tb-frames[i][2]).argmin()) for i in range(len(frames))]
    valid=[i for i in range(len(frames)) if abs(tb[idx[i]]-frames[i][2])<=0.02]
    s_gt=sum(ang(Rg[idx[i]].T@Rg[idx[i+1]]) for i in range(len(valid)-1))
    print('GT sum_rel_angle(valid consecutive)=%.1f deg over %d frames'%(s_gt,len(valid)))

if __name__=='__main__':
    main()

"""Score the two actual APK weights under a fixed operating point, no test tuning."""
from pathlib import Path
import numpy as np,cv2 as cv,json,hashlib
dst=Path(__file__).resolve().parent
x=dst.parents[1]/'xunjing'
assets=x/'android/app/src/main/assets'
cv.setNumThreads(3)
weights=[assets/'bc19/yolov8n_4c_480.onnx',assets/'warehouse_semantic/warehouse_unet_small.onnx']
det,seg=[cv.dnn.readNetFromONNX(np.frombuffer(p.read_bytes(),np.uint8)) for p in weights]
results=dict(opencv=cv.__version__,models={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in weights})
for name in ['data_rl','data_multi_ood']:
    p=x/'slam-research/isaac_semantic'/name
    frames=sorted((p/'images/cam0').glob('*.png'))
    if name=='data_rl':frames=frames[85:100]
    assert frames
    cm=np.zeros((7,7),int)
    counts=np.zeros((4,3),int)
    for f in frames:
        rgb=cv.imdecode(np.frombuffer(f.read_bytes(),np.uint8),cv.IMREAD_COLOR)[:,:,::-1]
        assert rgb.shape==(480,640,3)
        im=np.full((480,480,3),114,np.uint8)
        im[60:420]=cv.resize(rgb,(480,360))
        det.setInput(cv.dnn.blobFromImage(im,1/255))
        boxes=det.forward()[0].T
        cls=boxes[:,4:].argmax(1)
        scores=boxes[:,4:].max(1)
        gt=np.loadtxt(p/'labels_yolo_det/cam0'/(f.stem+'.txt'),ndmin=2)
        for k in range(4):
            ref=gt[gt[:,0]==k+3,1:]*[640,480,640,480]
            ref[:,:2]-=ref[:,2:]/2
            match=(cls==k)&(scores>=.25)
            b=boxes[match,:4].copy()
            b[:,:2]-=b[:,2:]/2
            b=(b-[0,60,0,0])/.75
            hi=np.clip(b[:,:2]+b[:,2:],0,[640,480])
            b[:,:2]=np.clip(b[:,:2],0,[640,480])
            b[:,2:]=hi-b[:,:2]
            good=(b[:,2:]>=2).all(1)
            b=b[good]
            keep=cv.dnn.NMSBoxes(b.tolist(),scores[match][good].tolist(),.249999,.45) if len(b) else []
            counts[k,1:]+=[len(keep),len(ref)]
            for idx in keep:
                if not len(ref):break
                a=b[idx]
                inter=np.maximum(0,np.minimum(a[:2]+a[2:],ref[:,:2]+ref[:,2:])-np.maximum(a[:2],ref[:,:2])).prod(1)
                iou=inter/(a[2:].prod()+ref[:,2:].prod(1)-inter)
                if iou.max()>=.5:
                    counts[k,0]+=1
                    ref=np.delete(ref,iou.argmax(),0)
        im=(cv.resize(rgb,(320,240))/255.-[.485,.456,.406])/[.229,.224,.225]
        seg.setInput(cv.dnn.blobFromImage(im.astype('float32')))
        pred=np.argmax([cv.resize(c,(640,480)) for c in seg.forward()[0]],axis=0)
        truth=np.load(p/'masks/semantic/cam0'/(f.stem+'.npy')).astype(int)
        ok=truth!=255
        cm+=np.bincount(truth[ok]*7+pred[ok],minlength=49).reshape(7,7)
    tp,n,m=counts.sum(0)
    iou=cm.diagonal()/(cm.sum(0)+cm.sum(1)-cm.diagonal())
    results[name]=dict(frames=len(frames),tp_pred_gt=counts.tolist(),precision=tp/n,recall=tp/m,miou=iou.mean(),iou=iou.tolist(),confusion=cm.tolist())
    print(name,len(frames),tp/n,tp/m,iou.mean(),flush=True)
    (dst/'warehouse.json').write_text(json.dumps(results,indent=2,allow_nan=False))

"""Validate v19 packages against source assets and independent offline checks."""
import json,hashlib,zipfile,re,subprocess,os
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt
from PIL import Image

d=Path(__file__).resolve().parent
root=d.parents[1]
out=root/'视觉仓储_手机采集APK/v19.0.0-bc'
main=root/'xunjing/android/app/src/main'
assets=main/'assets'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
checks={}
def check(key,value):
    checks[key]=bool(value)
    if not value:print('FAIL',key)
info={'checks':checks,'apk':{},'devices':{}}
tools=root/'.toolchains/sdk/build-tools/35.0.1'
for abi in ['arm64-v8a','x86_64']:
    apk=out/f'xunjing-v19-{abi}.apk'
    sig=subprocess.check_output([str(tools/'apksigner.bat'),'verify','--verbose','--print-certs',str(apk)],encoding='utf8')
    (d/(apk.stem+'.signature.txt')).write_text(sig)
    badging=subprocess.check_output([tools/'aapt.exe','dump','badging',apk.name],cwd=out).decode(errors='replace')
    check(abi+' signature',all('Verified using '+v+' scheme' in sig and re.search('Verified using '+v+'.*true',sig) for v in ['v2','v3']))
    check(abi+' package',"name='com.xunjing.slam' versionCode='28' versionName='19.0.0" in badging)
    info['apk'][abi]=dict(bytes=apk.stat().st_size,sha256=sha(apk),manifest=[l for l in badging.splitlines() if l.startswith(('package:','native-code:','sdkVersion','targetSdkVersion'))])
    with zipfile.ZipFile(apk) as z:
        check(abi+' crc',z.testzip() is None)
        check(abi+' libraries',{s.split('/')[1] for s in z.namelist() if s.startswith('lib/')}=={abi} and f'lib/{abi}/libmono_slam.so' in z.namelist())
        files=list((assets/'bc19').glob('*'))+list((assets/'warehouse_semantic').glob('*'))
        check(abi+' assets',all(z.read(f.relative_to(main).as_posix())==f.read_bytes() for f in files))
doc=json.loads((assets/'bc19/vio_grid.json').read_text())
occ=np.array(list(doc['grid'])).reshape(doc['rows'],doc['cols'])
clears=(distance_transform_edt(np.pad(occ=='1',1))[1:-1,1:-1]-np.sqrt(2))*doc['cell']
check('independent footprint',np.sum(clears>.30)==24 and clears[tuple(doc['camera'][::-1])]<=.30)
for api in ('29','35'):
    log=(d/f'api{api}.txt').read_text()
    check(api+' rejection','vio=camera status=start_not_passable passable=24 length=0.0' in log)
    check(api+' subarea','vio=start status=ok passable=24' in log and float(re.search(r'vio=start .*bound=([0-9.]+)',log)[1])>.3)
    rows=re.findall(r'frame=(\d+) tp=(\d+) pred=(\d+) gt=(\d+) miou=([.\d]+)',log)
    check(api+' rendered',[t[0] for t in rows]==['85','92','99'] and log.count('SEG_INFER_OK')==3 and 'FAIL' not in log)
    a=np.asarray([r[1:4] for r in rows],int).sum(0)
    check(api+' nonempty predictions',0<a[0]<=min(a[1],a[2]))
    Image.open(d/f'api{api}.png').verify()
    loop=(d/f'loop{api}.txt').read_text()
    check(api+' loop','LOOPC_DONE ok=true loops=70 cand=2603 verified=267' in loop)
    t=np.loadtxt(d/f'trajectory{api}.txt')
    ref=np.loadtxt(root/'xunjing/slam-research/mono_vo/android_port/opencv410_alignment/ocv410_run_output/trajectory_tum.txt')
    diff=float(np.abs(t-ref).max())
    check(api+' corrected trajectory',t.shape==(556,8) and diff<1e-6)
    info['devices'][api]=dict(tp_pred_gt=a.tolist(),precision=a[0]/a[1],recall=a[0]/a[2],frames=rows,max_abs_tum_delta=diff)
check('dual API counts',info['devices']['29']['tp_pred_gt']==info['devices']['35']['tp_pred_gt'])
info.update(passed=sum(checks.values()),total=len(checks))
(d/'verification.json').write_text(json.dumps(info,indent=2))
print(info)
assert all(checks.values())

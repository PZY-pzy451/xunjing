"""v20 evidence consistency checks. Does not treat experiment as 'passed product'."""
import json,re,hashlib
from pathlib import Path
here=Path(__file__).resolve().parent; root=here.parents[1]
apk=root/'视觉仓储_手机采集APK/v20.0.0-stream'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
checks=[]
def ck(name,ok,detail=''): checks.append(dict(check=name,ok=bool(ok),detail=str(detail)))
a35=(here/'api35.txt').read_text(encoding='utf8'); a29=(here/'api29.txt').read_text(encoding='utf8'); sc=json.loads((here/'scores.json').read_text()); jt=json.loads((here/'joint.json').read_text())
for label,size,digest in [('xunjing-v20-arm64-v8a.apk',162706605,'f6bcaf359e7756422ccd03a7623c2a33c225ff3373c510ecba1806cc970562e6'),('xunjing-v20-x86_64.apk',197029619,'2ebb6525c5dd2511c5bea3d3121985fbbf073b59c142fec7f03f3b851aa00a52')]:
    p=apk/label; ck('APK '+label+' size/sha',p.exists() and p.stat().st_size==size and sha(p)==digest, f'{p.stat().st_size if p.exists() else None}')
ck('zip exists',(apk/'xunjing-v20.0.0-arm64.zip').exists())
for api,txt in [('35',a35),('29',a29)]:
    ret=re.findall(r'^RETURN (.*)$',txt,re.M); ck(f'API{api} replay RETURN present',len(ret)==1,ret[-1] if ret else '')
    if ret:
        d=dict(kv.split('=') for kv in ret[0].split())
        ck(f'API{api} replay counts',d.get('frames')=='239' and d.get('tracked')=='235' and d.get('ready')=='200' and d.get('fused')=='199' and d.get('depth') in ('30','31') and d.get('grid')=='74' and d.get('drops')=='0',ret[0])
    plans=re.findall(r'^PLAN (.*)$',txt,re.M); ck(f'API{api} all 16 route plans refused start_not_passable qc=false',len(plans)==16 and all('start_not_passable' in x and 'qc=false' in x for x in plans),list(map(lambda x:x[:60],plans[:2])))
    ck(f'API{api} no FATAL/OOM report', 'FATAL EXCEPTION' not in txt and 'OutOfMemoryError' not in txt)
    f=[l for l in txt.splitlines() if l.startswith('F ')]; ck(f'API{api} F lines parsed',len(f)>100,len(f))
ck('API35 forward feedback=4',sc['35']['summaries']['FORWARD']['loops']==4)
ck('API29 forward feedback=4',sc['29']['summaries']['FORWARD']['loops']==4)
ck('API35 return loops includes artificial 7',sc['35']['summaries']['RETURN']['loops']==11)
ck('API29 return loops includes artificial 6',sc['29']['summaries']['RETURN']['loops']==10)
ck('API35 posthoc scale shows >15% scale error',sc['35']['metric']['posthoc_sim3_scale']>1.15)
ck('API29 posthoc scale shows >15% scale error',sc['29']['metric']['posthoc_sim3_scale']>1.15)
ck('fused Sim3 worse than mono on both APIs',sc['35']['metric']['sim3_rmse_m']>sc['35']['mono_sim3_m'] and sc['29']['metric']['sim3_rmse_m']>sc['29']['mono_sim3_m'],f"{sc['35']['metric']['sim3_rmse_m']:.4f}/{sc['35']['mono_sim3_m']:.4f} {sc['29']['metric']['sim3_rmse_m']:.4f}/{sc['29']['mono_sim3_m']:.4f}")
ck('API35 live Camera2 processed >300 frames, tracking not initialized',('CAMERA frames=330' in a35 and 'STOP frames=341 tracked=0' in a35 and 'LIVE size=640x480 realtimeClock=true' in a35))
ck('API29 live Camera2 blocked (1 frame, no CAMERA periodic)',('STOP frames=1 tracked=0' in a29 and 'CAMERA frames=' not in a29 and 'realtimeClock=false' in a29))
ck('API29 retry evidence exists',(here/'live29_retry.txt').exists() and (here/'live29_retry_camera_errors.txt').exists())
ck('recorded API29 camera HAL disconnect', 'CAMERA_ERROR' in (here/'live29_retry_camera_errors.txt').read_text(encoding='utf8',errors='ignore') if (here/'live29_retry_camera_errors.txt').exists() else False)
ck('host joint conditioned_on_full_handeye (not full self-calibration)',jt.get('conditioned_on_full_handeye') is True)
ck('host joint tbc error >2cm and split >2cm',jt['results']['all']['t_error_m']>0.02 and jt['split_delta_m']>0.02,f"t={jt['results']['all']['t_error_m']*1000:.1f}mm split={jt['split_delta_m']*1000:.1f}mm")
ck('VINS self-calibrated SE3 RMSE recorded',sc['vins_self_calibrated']['se3_rmse_m']>0.15,f"{sc['vins_self_calibrated']['se3_rmse_m']:.4f}m")
ck('README and report exist',(here/'README.md').exists() and (root/'视觉仓储_双目惯性SLAM预研/34_v20_手机端实时融合_回环反馈_稠密栅格与安全拒绝_2026-12-29.md').exists())
out=dict(schema='xunjing.v20.evidence/1',scope='consistency + honest-limitations checks; NOT product/SLAM acceptance',passed=sum(c['ok'] for c in checks),total=len(checks),result='PASS' if all(c['ok'] for c in checks) else 'FAIL',checks=checks)
(here/'verification.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf8')
print(out['result'],out['passed'],out['total'])
for c in checks:
    if not c['ok']: print('FAIL',c)

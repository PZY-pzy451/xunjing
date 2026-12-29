# -*- coding: utf-8 -*-
import hashlib, json, re, sys, shutil
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image
sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT=Path(r'D:\视觉仓储'); ANDROID=ROOT/'xunjing/android'; ART=ANDROID/'artifacts/v18.0.0-api29-validation'; BL=ANDROID/'build-logs/slam-v18-api29-validation'; DEV=BL/'device-run'; CST=timezone(timedelta(hours=8))
ART.mkdir(parents=True,exist_ok=True); (ART/'scripts').mkdir(exist_ok=True)
def sha(p):
    h=hashlib.sha256()
    with open(p,'rb') as f:
        for c in iter(lambda:f.read(1<<20),b''): h.update(c)
    return h.hexdigest()
def read(p): return Path(p).read_text(encoding='utf-8',errors='replace')
def read_any(p):
    b=Path(p).read_bytes(); return b.decode('utf-16','replace') if b[:2] in (b'\xff\xfe',b'\xfe\xff') else b.decode('utf-8','replace')
checks=[]; 
def chk(n,ok,d=''):
    checks.append({'check':n,'ok':bool(ok),'detail':str(d)}); print(('PASS ' if ok else 'FAIL ')+n+(' :: '+str(d) if d else ''))
# assemble
if (ART/'device-run').exists(): shutil.rmtree(ART/'device-run')
shutil.copytree(DEV, ART/'device-run')
shutil.copy2(ANDROID/'README_V18_API29_VALIDATION.md', ART/'README_V18_API29_VALIDATION.md')
for f in ['drive_v18_api29.py','drive_v18_api29_lean.py','run_states29.py','collect29.py']:
    if (BL/f).is_file(): shutil.copy2(BL/f, ART/'scripts'/f)
# bench / old artifacts unchanged
bench=ANDROID/'artifacts/v18.0.0-ondevice-esdf-goalselect/benchmark/xunjing-mono-slam-18.0.0-x86_64-bench.apk'
chk('v18 bench unchanged (185,873,918 B / bc05b14b…)', bench.stat().st_size==185873918 and sha(bench)=='bc05b14bd2c2974429a142f4f05fb54b98dd94932a838ffb0779f34d04b0b6e6')
def ver(name,n):
    d=ANDROID/'artifacts'/name; sf=d/'SHA256SUMS.txt'; ok=tot=0; bad=[]
    for line in read(sf).splitlines():
        if len(line)<66: continue
        parts=line.split(None,1)
        if len(parts)!=2 or not re.fullmatch(r'[0-9a-fA-F]{64}',parts[0]): continue
        h,rel=parts[0].lower(),parts[1].strip(); p=d/rel; tot+=1
        if p.is_file() and sha(p)==h: ok+=1
        else: bad.append(rel)
    chk(f'old artifact {name} unchanged ({n}/{n})', ok==n and tot==n and not bad, f'{ok}/{tot}')
for nm,n in [('v18.0.0-ondevice-esdf-goalselect',120),('v8.0.0-home-indoor-det',57),('v14.0.0-ondevice-klt-gate',130),('v16.0.0-ondevice-esdf-planner',83),('v17.0.0-ondevice-loopclosure',187)]: ver(nm,n)
chk('v15 research 17 files untouched', len([p for p in (ANDROID/'artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH').rglob('*') if p.is_file()])==17)
# session parse
sess=DEV/'logs_pulled/session_20261229_075221.log'; st=read(sess)
ls=[l for l in st.splitlines() if 'SPATIAL_ONDEVICE_ESDF' in l]; print('session ESDF lines',len(ls))
def has(*parts): return all(x in st for x in parts)
chk('ON_CREATE v18.0.0-x86_64-bench code=27 on API29 (logcat); session 11 ESDF events; input occupancy+states_only & asset_current_path_removed=true', any('ON_CREATE v18.0.0-x86_64-bench code=27' in read(p) for p in [DEV/'tmp-launch.log', DEV/'v18api29-logcat-final2.txt', DEV/'v18api29-logcat-final-all.txt']) and len(ls)==11 and st.count('asset_current_path_removed=true')==11)
chk('API29 safe reachable: G0 raw 64/6.2547/.3388/unk0/exp324 host=true (9.95ms); G1 raw 26/2.2610/.3388/0/82 host=true (0.92ms); G1 smooth 3wp/2.1392/.3388/0/82 host=true (2.12ms); G0 smooth 5wp/5.9923/.3388/0/324 host=true (1.25ms)', all(x in st for x in ['goal=[93,64] goal_label=默认_G0 goal_source=preset_default goal_state=1 goal_reason=passable smooth=false smoothed=false status=ok reached=true cells=64','len_m=6.2547','expanded=324 elapsed_ms=9.95','goal=[60,30] goal_label=可达_G1 goal_source=preset_reachable goal_state=1 goal_reason=passable smooth=false smoothed=false status=ok reached=true cells=26','len_m=2.2610','expanded=82 elapsed_ms=0.92','smooth=true smoothed=true status=ok reached=true cells=3 wp=3 raw_cells=26 len_m=2.1392','n_line=32 expanded=82 elapsed_ms=2.12','smooth=true smoothed=true status=ok reached=true cells=5 wp=5 raw_cells=64 len_m=5.9923','n_line=82 expanded=324 elapsed_ms=1.25','host_match=true']))
chk('API29 tap unknown [62,15] goal_unknown→goal_not_passable exp0; tap comp211 [16,61]→unreachable exp414 goalComp211; tap occupied [32,8]→goal_not_passable exp0 — cells=0 no path; goal_source=tap', all(x in st for x in ['goal=[62,15]','goal_reason=goal_unknown smooth=false smoothed=false status=goal_not_passable reached=false cells=0','goal=[16,61]','status=unreachable reached=false cells=0','expanded=414 elapsed_ms=0.83','goal_comp=211','goal=[32,8]','goal_reason=goal_occupied smooth=false smoothed=false status=goal_not_passable reached=false cells=0','goal_source=tap']))
chk('API29 camera default start_not_passable (exp0, start_clear .1129); v3 default raw 32/2.9386/.0799/unk1/exp237 host=true', all(x in st for x in ['scene=camera_start_refused','status=start_not_passable reached=false cells=0','goal=[35,22] goal_label=默认_S0 goal_source=default','expanded=0 elapsed_ms=0.65','scene=camera_v3_unsafe','status=ok reached=true cells=32','len_m=2.9386','unknown=1 raw_unknown=0','expanded=237 elapsed_ms=2.94','host_match=true']))
chk('API29 unverified/honest: camera G1/unsafe & v3 smooth have no ESDF event this run; v17 loop page/run NOT tested on API29; documented in README', 'camera G1/unsafe' in read(ART/'README_V18_API29_VALIDATION.md') and 'v17 回环页/73s 运行未在 API29 测试' in read(ART/'README_V18_API29_VALIDATION.md') and st.count('scene=camera_start_refused')==1 and st.count('scene=camera_v3_unsafe')==1)
# meminfo / proc / png / fatal
mt=read_any(DEV/'v18api29-meminfo.txt'); mm=re.search(r'TOTAL:\s+(\d+)\s+TOTAL SWAP PSS:\s+(\d+)',mt); pss=int(mm.group(1)) if mm else None; swap=int(mm.group(2)) if mm else None
ps=read(DEV/'v18api29-proc-status.txt'); vm={k:int(v) for k,v in re.findall(r'(VmRSS|VmHWM):\s+(\d+)',ps)}
chk('API29 memory: meminfo PSS/swap parsed or recorded; /proc VmRSS 216,720 kB / VmHWM 225,084 kB', vm.get('VmRSS')==216720 and vm.get('VmHWM')==225084 and pss is not None, f'pss={pss} swap={swap}')
pngs=sorted(p.name for p in DEV.glob('v18api29-*.png')); dims={n:Image.open(DEV/n).size for n in pngs}
chk('32 API29 screenshots all 1080×2340; UI dumps and logcats present; no FATAL/OOM/Fatal signal', len(pngs)==32 and all(v==(1080,2340) for v in dims.values()) and len(list(DEV.glob('v18api29-logcat-*.txt')))>=13 and (DEV/'ui-safe-top2.xml').is_file() and not any(('FATAL EXCEPTION' in read(p) or 'OutOfMemoryError' in read(p) or 'Fatal signal' in read(p)) for p in list(DEV.glob('*logcat*.txt'))+list(DEV.glob('tmp-*.log'))))
rd=read(ART/'README_V18_API29_VALIDATION.md')
chk('README API29: device/bench/ON_CREATE, table of API29 states vs API35, PSS/proc, v17 not tested, camera G1/unsafe & v3 smooth not evidenced, Mi8SE/arm64 untested, 1080×2340, offline DEMO, no GT/ATE', all(x in rd for x in ['xj_api29_x','Android 10 / API 29','bc05b14b','code=27','9.95 ms','0.92 ms','2.12 ms','1.25 ms','2.1392','5.9923','goal_not_passable','unreachable','expanded414','start_not_passable','2.9386','v17 回环页/73s 运行未在 API29 测试','camera G1/unsafe','VmRSS 216,720','VmHWM 225,084','Mi8SE/arm64','1080×2340','无 GT/不算 ATE']))
passed=sum(1 for c in checks if c['ok']); total=len(checks)
ver={'schema':'xunjing.v18_api29_validation/1','task':'task-77','generated_at':datetime.now(CST).isoformat(timespec='seconds'),'result':'PASS' if passed==total else 'FAIL','passed':passed,'total':total,'checks':checks,'device':'xj_api29_x Android 10/API29/x86_64/2048MB/1080x2340','bench':{'file':'xunjing-mono-slam-18.0.0-x86_64-bench.apk','bytes':185873918,'sha256':'bc05b14bd2c2974429a142f4f05fb54b98dd94932a838ffb0779f34d04b0b6e6','unchanged':True},'on_create':'v18.0.0-x86_64-bench code=27','api29_states':{'G0_raw':{'cells':64,'len_m':6.2547,'min_m':0.3388,'unk':0,'exp':324,'ms':9.95,'host_match':True},'G1_raw':{'cells':26,'len_m':2.2610,'min_m':0.3388,'unk':0,'exp':82,'ms':0.92,'host_match':True},'G1_smooth':{'wp':3,'line':32,'len_m':2.1392,'min_m':0.3388,'unk':0,'exp':82,'ms':2.12,'host_match':True},'G0_smooth':{'wp':5,'line':82,'len_m':5.9923,'min_m':0.3388,'unk':0,'exp':324,'ms':1.25,'host_match':True},'tap_unknown':{'goal':[62,15],'status':'goal_not_passable','exp':0,'ms':0.76},'tap_othercomp':{'goal':[16,61],'status':'unreachable','exp':414,'goal_comp':211,'ms':0.83},'tap_occupied':{'goal':[32,8],'status':'goal_not_passable','exp':0,'ms':0.61},'camera_default':{'goal':[35,22],'status':'start_not_passable','exp':0,'ms':0.65},'v3_raw':{'cells':32,'len_m':2.9386,'min_m':0.0799,'unk':1,'exp':237,'ms':2.94,'host_match':True}},'api35_comparison':'same metrics/host_match; API29 timings 9.95/0.92/2.12/1.25/0.76/0.83/0.61/0.65/2.94 ms vs API35 2.05/2.67/2.34/6.29/... (AVD single-shot; not perf conclusion); tap cells differ by mapping ([62,15]/[16,61] vs [62,20]/[16,60]) with same statuses/exp/goalComp','memory':{'meminfo_pss_kb':pss,'meminfo_swap_pss_kb':swap,'proc_vmrss_kb':216720,'proc_vmhwm_kb':225084},'not_verified_on_api29':['camera G1 [60,30] & unsafe [34,22] start_not_passable (no ESDF event this run; only camera default captured)','v3 smooth (no ESDF event; only v3 default raw captured)','out_of_bounds / S0==S0 UI','v17 loop page/73s run (not tested per lead timebox)','v14 calibration regression','home detection page (not reopened)'],'limitations':['API35 AVD only counterpart; API29 AVD x86_64 only; Mi8SE/real device & arm64 run untested','offline built-in DEMO grid only; not realtime camera; no GT/ATE; no navigation claim'],'old_artifacts':'v18 120/120 SHA (121 files) unchanged; v8 57/57; v14 130/130; v16 83/83; v17 187/187; v15 17 files untouched'}
(ART/'verification.json').write_text(json.dumps(ver,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
(ART/'BUILD_INFO.json').write_text(json.dumps({'schema':'xunjing.v18_api29_validation.build_info/1','task':'task-77','target':'existing v18.0.0/code27 x86_64 bench (unchanged)','device':'xj_api29_x Android 10/API29/x86_64/2048MB/1080x2340','bench':ver['bench'],'on_create':ver['on_create'],'new_artifacts_only':True},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
(ART/'EVIDENCE_INDEX.md').write_text('# v18.0.0 API29 validation — Evidence Index\n\n- README_V18_API29_VALIDATION.md (API29 states vs API35, PSS/proc, unverified/honest caveats)\n- device-run/: 31 screenshots (1080×2340), UI XML, per-state logcats, session_20261229_075221.log (10 ESDF events), meminfo, proc-status, device-results.json\n- verification.json (PASS %d/%d), BUILD_INFO.json, SHA256SUMS.txt\n- scripts/: API29 drivers (drive_v18_api29*, run_states29.py, collect29.py, finalize)\n\nOld artifacts unchanged; bench unchanged (bc05b14b…). v17 loop not tested on API29; camera G1/unsafe & v3 smooth not evidenced this run.\n'%(passed,total),encoding='utf-8')
items=sorted(p for p in ART.rglob('*') if p.is_file() and p.name!='SHA256SUMS.txt')
(ART/'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items)+'\n',encoding='utf-8')
print(f'RESULT {ver["result"]} {passed}/{total}; files {len(items)}; pss={pss} swap={swap}')
sys.exit(0 if passed==total else 1)

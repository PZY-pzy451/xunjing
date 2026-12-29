# -*- coding: utf-8 -*-
"""Finalize & verify v17.0.0/code26 offline C++ loop-closure JNI/page release."""
import hashlib, json, os, re, sys, glob, html
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image
sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT=Path(r'D:\视觉仓储'); ANDROID=ROOT/'xunjing'/'android'; ART=ANDROID/'artifacts'/'v17.0.0-ondevice-loopclosure'; DEV=ART/'device-run'; R1=ART/'device-run-run1-original70'; BL=ANDROID/'build-logs'/'slam-17.0.0-ondevice-loopclosure'; CST=timezone(timedelta(hours=8))
ARM='be3537536ced4ad30226eec236ef9211ebe1a8333d45ad3b66e559966aeda59a'; ARM_B=151583664; BENCH='235c4abfcb935d2f1ee8bc60dfd0e28493a096204886a6135502a12e4e507904'; BENCH_B=185873912
TUM='0d70305b7515962f597d3af166947a67be407ce279d903ce297a24aea6c7b422'; HTUM='4c522f4ba5a89654c8a6f61d08ce1dddd1d354ca2117df6489377bc920ac3aaa'
checks=[]
def chk(name,ok,detail=''):
    checks.append({'check':name,'ok':bool(ok),'detail':str(detail)}); print(('PASS ' if ok else 'FAIL ')+name+(' :: '+str(detail) if detail else ''))
def sha(p):
    h=hashlib.sha256()
    with open(p,'rb') as f:
        for c in iter(lambda:f.read(1<<20),b''): h.update(c)
    return h.hexdigest()
def read(p): return Path(p).read_text(encoding='utf-8',errors='replace')
def read_any(p):
    b=Path(p).read_bytes()
    if b[:2] in (b'\xff\xfe',b'\xfe\xff') or (len(b)>4 and b[1:2]==b'\x00' and b[3:4]==b'\x00'): return b.decode('utf-16','replace')
    return b.decode('utf-8','replace')
def src(rel): return read(ANDROID/rel)
def rows(p): return sum(1 for l in read(p).splitlines() if l.strip() and not l.startswith('#'))

# builds
chk('arm64 clean release 151,583,664 B / be353753…; final bench 185,873,912 B / 235c4abf…; files & SHA match', (ART/'xunjing-mono-slam-17.0.0-release.apk').is_file() and (ART/'xunjing-mono-slam-17.0.0-release.apk').stat().st_size==ARM_B and sha(ART/'xunjing-mono-slam-17.0.0-release.apk')==ARM and (ART/'benchmark/xunjing-mono-slam-17.0.0-x86_64-bench.apk').stat().st_size==BENCH_B and sha(ART/'benchmark/xunjing-mono-slam-17.0.0-x86_64-bench.apk')==BENCH and sha(BL/'release-arm64.apk')==ARM and sha(BL/'bench-x86_64.apk')==BENCH)
b1=read_any(BL/'gradle-bench-x86-build-3.log'); ba=read_any(BL/'gradle-arm64-clean-build.log')
chk('bench build (incremental, Java loop-list fix) BUILD SUCCESSFUL; arm64 clean BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in b1 and 'BUILD SUCCESSFUL' in ba, f'bench={("OK" if "BUILD SUCCESSFUL" in b1 else "NO")} arm={("OK" if "BUILD SUCCESSFUL" in ba else "NO")}')

# old artifacts
def verify_artifact(name,n):
    d=ANDROID/'artifacts'/name; sf=d/'SHA256SUMS.txt'; ok=tot=0; bad=[]
    if sf.is_file():
        for line in read(sf).splitlines():
            if len(line)<66: continue
            parts=line.split(None,1)
            if len(parts)!=2 or not re.fullmatch(r'[0-9a-fA-F]{64}',parts[0]): continue
            h,rel=parts[0].lower(),parts[1].strip(); p=d/rel; tot+=1
            if p.is_file() and sha(p)==h: ok+=1
            else: bad.append(rel)
    chk(f'old artifact {name} unchanged ({n}/{n})', ok==n and tot==n and not bad, f'{ok}/{tot}')
for nm,n in [('v8.0.0-home-indoor-det',57),('v7.0.0-persist-detect',75),('v6.0.0-warehouse-semantic-nearfield',84),('v5.1.0-bc-integration',57),('v5.0.0-ondevice-dense',76),('v9.0.0-home-indoor-seg-experimental',57),('v10.0.0-dynamic-calib',65),('v11.0.0-ondevice-calib',69),('v12.0.0-ondevice-orbcalib',93),('v13.0.0-ondevice-calib-diag',99),('v14.0.0-ondevice-klt-gate',130)]:
    verify_artifact(nm,n)
verify_artifact('v16.0.0-ondevice-esdf-planner',83)
excl={'v17.0.0-ondevice-loopclosure','v15.0.0-klt-angle-norm-negative-RESEARCH','v8.0.0-api29-1080x2244-validation','v16.0.0-ondevice-esdf-planner','v14.0.0-ondevice-klt-gate','v13.0.0-ondevice-calib-diag','v12.0.0-ondevice-orbcalib','v11.0.0-ondevice-calib','v10.0.0-dynamic-calib','v9.0.0-home-indoor-seg-experimental','v8.0.0-home-indoor-det','v7.0.0-persist-detect','v6.0.0-warehouse-semantic-nearfield','v5.1.0-bc-integration','v5.0.0-ondevice-dense'}
ok1=tot1=0; bad1=[]
for d in sorted((ANDROID/'artifacts').iterdir()):
    if not d.is_dir() or d.name in excl: continue
    sf=d/'SHA256SUMS.txt'
    if not sf.is_file(): continue
    for line in read(sf).splitlines():
        if len(line)<66: continue
        parts=line.split(None,1)
        if len(parts)!=2 or not re.fullmatch(r'[0-9a-fA-F]{64}',parts[0]): continue
        h,rel=parts[0].lower(),parts[1].strip(); p=d/rel; tot1+=1
        if p.is_file() and sha(p)==h: ok1+=1
        else: bad1.append(d.name+'/'+rel)
chk('old v0.2–v4.1 artifacts unchanged (317/317); v15 research 17 files untouched (no APK); v16 84 files/83 SHA unchanged', ok1==317 and tot1==317 and not bad1 and len([p for p in (ANDROID/'artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH').rglob('*') if p.is_file()])==17 and not list((ANDROID/'artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH').rglob('*.apk')), f'{ok1}/{tot1}')

# source
jni=src('app/src/main/cpp/loop_closure_jni.cpp'); act=src('app/src/main/java/com/xunjing/slam/LoopClosureActivity.java'); nat=src('app/src/main/java/com/xunjing/slam/LoopClosureNative.java'); cm=src('app/src/main/cpp/CMakeLists.txt'); mf=src('app/src/main/AndroidManifest.xml'); more=src('app/src/main/java/com/xunjing/slam/MonoSlamActivity.java'); gradle=src('app/build.gradle'); mjni=src('app/src/main/cpp/mono_slam_jni.cpp')
chk('v17 version 17.0.0/code26; libmono_slam 17.0.0; More entry 回环优化; Manifest LoopClosureActivity; Native loadLibrary(mono_slam) + nativeRunLoopClosure/nativeVersion', "def appVersionName = '17.0.0'" in gradle and 'versionCode 26' in gradle and 'libmono_slam 17.0.0' in mjni and '● 回环优化（离线·实验）' in more and 'LoopClosureActivity' in mf and 'System.loadLibrary("mono_slam")' in nat and 'nativeRunLoopClosure' in nat and 'nativeVersion' in nat)
chk('C++ source copied from repo (header b0b404ca…, cpp 3eec1f16…); CMake adds loop_closure_jni.cpp + mono_vo_loop_closure.cpp to mono_slam target only; no new .so', sha(ANDROID/'app/src/main/cpp/mono_vo/include/mono_vo_loop_closure.h')=='b0b404cab3107dd85fe33c673bcfd1a738501c5a23dd35e3858ca065f9665bd1' and sha(ANDROID/'app/src/main/cpp/mono_vo/src/mono_vo_loop_closure.cpp')=='3eec1f16e4a99dcfe1b52fd1438ff3c48830255a127b166672751919db163ae4' and 'loop_closure_jni.cpp' in cm and '${XUNJING_MONO_ROOT}/src/mono_vo_loop_closure.cpp' in cm and 'mono_vo_loop_closure.cpp' not in src('app/src/main/cpp/CMakeLists.txt').split('add_library(xunjing_slam SHARED')[1].split('add_library(mono_slam SHARED')[0])
chk('loop closure page/UI: offline demo + boundaries (not current map/online/no map points/no VO feedback/no profile/no GT/ATE), background thread + timeout warning, export paths, host_match/有差异, loop-list fallback to inner result_json', all(x in act for x in ['不是当前扫描或回放地图','不更新地图点','不回灌 VO','不算 ATE','exec.execute','TIMEOUT_WARN_MS','loop_closure_export','有差异（见上）','optString("result_json"','optJSONArray("loops")','corrected_trajectory_tum.txt']))
chk('JNI wrapper validates missing files & MOEV2LOP magic, returns readable error JSON, counts corrected rows, runtime_ms/wall_ms, loops fields; same signature/schema as task-72', 'missing input: ' in jni and 'MOEV2LOP' in jni and 'corrected_rows' in jni and 'segment_scale_to_ref0' in jni and 'nativeRunLoopClosure' in jni and 'nativeVersion' in jni and (ART/'docs_reference/android_port/jni/loop_closure_jni.cpp').is_file())

# device results
dr=json.loads(read(DEV/'device-results.json')); r2=dr['run2']; r1=dr['run1']; host=dr['host Reference (NOT device result)']; an=json.loads(read(DEV/'v17-diff-analysis.json'))
chk('DEVICE REAL result run2: 70 loops (NOT host 27) / verified 267 / candidate 2603 / tracked 95 / db_kfs 98 / cross 32 same 38 / cost 8.994663011→4.219887851 / scales 0.9358425498,1.8775696144 / GN18 / corrected 556 rows / runtime 73,483.44 ms wall 73.49s / TUM sha 0d70305b…', r2['loops']==70 and r2['verified_pairs']==267 and r2['candidate_pairs']==2603 and r2['tracked_kfs']==95 and r2['loop_db_kfs']==98 and abs(r2['pose_graph']['cost_before']-8.994663011)<1e-8 and abs(r2['pose_graph']['cost_after']-4.219887851)<1e-8 and abs(r2['scales']['1']-0.9358425498)<1e-8 and abs(r2['scales']['2']-1.8775696144)<1e-8 and r2['pose_graph']['gn_iterations']==18 and r2['pose_graph']['loop_edges']==70 and r2['corrected_rows']==556 and r2['trajectory_sha256']==TUM and abs(r2['runtime_ms']-73483.44)<1 and r2['wall_s']==73.49)
chk('run1 (first bench) also 70 loops / 74.44s; two independent runs identical loop set & identical TUM sha (deterministic); run1 loop-list UI bug documented; run1 evidence preserved', r1['loops']==70 and r1['trajectory_sha256']==TUM and an['device_determinism']['run1_vs_run2_loops_identical'] and an['device_determinism']['run1_vs_run2_tum_sha_equal'] and abs(r1['runtime_ms']-74421.802)<1 and (R1/'loop_closure_out/loopclosure_cpp.json').is_file() and '共 0 条 loop' in read(R1/'ui-04-loop-result.xml') and '共 0 条 loop' not in read(DEV/'ui-05-loop-loops.xml'))
chk('NOT a host reproduction: host 27 loops/verified47/cost 2.0304→.6239/scales .9256,1.7370/GN17/TUM 4c522f4b…; device 70≠27; host_match=false; overlap 16/device-only 54/host-only 11', host['loops']==27 and host['verified_pairs']==47 and abs(host['pose_graph']['cost_before']-2.030398884)<1e-8 and abs(host['pose_graph']['cost_after']-0.6239106935)<1e-8 and abs(host['scales']['1']-0.9255775543)<1e-8 and abs(host['scales']['2']-1.73700953)<1e-8 and host['corrected_rows']==556 and host['tum_sha256']==HTUM and dr['host_match'] is False and an['overlap_vs_host']['overlap']==16 and an['overlap_vs_host']['device2_only']==54 and an['overlap_vs_host']['host_only']==11 and an['breakdown']['device_cross_seg']==32 and an['breakdown']['host_cross_seg']==10)
chk('diagnosis evidence: same demo four SHA (loop_db 9e9faa47…), same source, seed cv::setRNGSeed(12345), candidate/KFs equal; host links OpenCV 4.2 (libopencv_calib3d.so.4.2), Android OpenCV 4.10.0 → platform factor; not further root-caused', an['inputs']['loop_db_sha256']=='9e9faa478d484bf6df95738997559968cb8a65e9e3bddfff1ed90768610cc162' and 'cv::setRNGSeed(12345)' in src('app/src/main/cpp/mono_vo/src/mono_vo_loop_closure.cpp') and 'libopencv_calib3d.so.4.2' in (ART/'host-reference/host_demo/run_loop_closure_demo').read_bytes().decode('latin1','ignore') and 'XUNJING_OPENCV_VERSION "4.10.0"' in cm and 'OpenCV 4.2' in read(ART/'README_V17_ONDEVICE_LOOP_CLOSURE.md') and '4.10.0' in read(ART/'README_V17_ONDEVICE_LOOP_CLOSURE.md'))
gt=dr['gt_offline_review_by_lead']
chk('offline GT review (research only; device did not use GT; NOT on-device ATE/accuracy claim): 70/70 true loose, 36/70 strict, 0 false; ATE RMSE 53.7mm/mean46.63/max169.9/terminal31.5; baseline146.9→host27 40.8→device70 53.7', '70/70' in gt['loops_true_loose'] and '36/70' in gt['loops_true_loose'] and gt['corrected_sim3_ate_mm']=={'rmse':53.7,'mean':46.63,'max':169.9,'terminal':31.5} and gt['baseline_before_loop_mm']==146.9 and gt['host27_after_mm']==40.8 and 'NOT' in gt['note'])
# UI
ui={n:html.unescape(read(DEV/n)) for n in ['ui-01-loop-initial.xml','ui-02-loop-running.xml','ui-03-loop-done.xml','ui-04-loop-result.xml','ui-05-loop-loops.xml']}
chk('UI run2: initial input 4/4 + host reference 27 (对照); running 运行中…; done shows 70 loops/verified 267/成本 8.9947→4.2199/.9358/1.8776/556 行/73.5 s + 有差异（见上） (never → 一致); loop list #01…#10 + 共 70 条 + export paths', '输入就绪 4/4' in ui['ui-01-loop-initial.xml'] and 'host600：27 loops' in ui['ui-01-loop-initial.xml'] and '运行中…' in ui['ui-02-loop-running.xml'] and all(x in ui['ui-03-loop-done.xml'] for x in ['loops: 70（accepted）','candidate 2603 / verified 267','0.9358','1.8776','8.9947 → 4.2199','corrected trajectory: 556 行','73.5 s','→ 有差异（见上）','不算 ATE']) and '→ 一致' not in ui['ui-03-loop-done.xml'] and all(x in ui['ui-05-loop-loops.xml'] for x in ['#01','#10','共 70 条 loop','loopclosure_result.json','corrected_trajectory_tum.txt','loop_closure_export']) and 'host_match=false' in read(DEV/'tmp-loop-poll.log'))
# exports / memory / fatal
chk('exports: loopclosure_result.json 12,974 B == loopclosure_cpp.json; corrected_trajectory_tum.txt 59,662 B / 556 rows / sha 0d70305b… (both runs); out files present', sha(DEV/'loop_closure_export/loopclosure_result.json')==sha(DEV/'loop_closure_out/loopclosure_cpp.json') and (DEV/'loop_closure_export/loopclosure_result.json').stat().st_size==12974 and (DEV/'loop_closure_export/corrected_trajectory_tum.txt').stat().st_size==59662 and sha(DEV/'loop_closure_export/corrected_trajectory_tum.txt')==TUM and rows(DEV/'loop_closure_export/corrected_trajectory_tum.txt')==556 and rows(R1/'loop_closure_export/corrected_trajectory_tum.txt')==556)
m=dr['memory']
chk('memory API35: before PSS 104,856/RSS 202,404; running PSS 118,546/RSS 216,244/swap 641; after PSS 106,782/RSS 205,332; VmRSS 201,984/VmHWM 223,136; no FATAL/OOM/Fatal signal', m['before']=={'pss_kb':104856,'total_rss_kb':202404,'swap_pss_kb':364} and m['running']=={'pss_kb':118546,'total_rss_kb':216244,'swap_pss_kb':641} and m['after']=={'pss_kb':106782,'total_rss_kb':205332,'swap_pss_kb':405} and m['proc']=={'VmRSS':201984,'VmHWM':223136} and dr['fatal_logs']==[])
pngs=sorted(p.name for p in DEV.glob('v170-*.png')); dims={n:Image.open(DEV/n).size for n in pngs}
chk('13 run2 screenshots all 1080×2340 (initial/running/30s/60s/done/result/loops/export/main/densemap/current) + run1 11 screenshots; session 16 lines/5 LOOPC', len(pngs)==13 and all(v==(1080,2340) for v in dims.values()) and len(list(R1.glob('v170-*.png')))==11 and dr['session_lines']==16 and len(dr['session_loopc_lines'])==5 and dr['latest_session']=='session_20261229_063423.log')
# README / docs
rd=read(ART/'README_V17_ONDEVICE_LOOP_CLOSURE.md'); phr=['v17.0.0','code26','70 loops','≠ host 27','27 loops','OpenCV 4.2','OpenCV 4.10.0','cv::setRNGSeed(12345)','verified 267','candidate 2603','8.9947','4.2199','0.9358','1.8776','74.4','73.5','556','0d70305b','53.7','36/70','36/70 strict','70/70 为 true loose','146.9','40.8','GT 仅离线','设备未读/未用 GT','不算 ATE','不更新地图点','不回灌 VO','不写标定 profile','run1','共 0 条','17.0.0-ondevice-loopclosure','be353753','235c4abf','151,583,664','185,873,912','v16','未测','Mi8SE','arm64','旧 artifacts','v15','冻结']
missing=[x for x in phr if x not in rd]; chk('README v17 phrases ('+str(len(phr))+')', not missing, 'missing='+str(missing))
chk('README explicitly NOT host reproduction, device 70 ≠ 27, GT only offline, v16/v8 regression incomplete, run1 bug; integration README + manifest carry honest 70 vs 27 note', all(x in rd for x in ['不能称“复现 host”','不是 host 复现','设备未读/未用 GT','v16 ESDF S0 页与 v8 家庭检测页本轮未成功重新打开复核','run1 页面循环列表 bug']) and 'v17.0.0/code26' in read(ANDROID/'README_SLAM_INTEGRATION.md') and '70 loops' in read(ANDROID/'README_SLAM_INTEGRATION.md') and 'v17.0.0/code26 on-device C++ loop-closure JNI' in read(ROOT/'.toolchains/logs/toolchain-manifest.txt') and '70' in read(ROOT/'.toolchains/logs/toolchain-manifest.txt'))
chk('evidence completeness: demo package 4 files + expected; docs_reference task72; scripts; host Opencv4.2 binary; 2 sessions (run2 + run1)', all((ART/'demo-package'/f).is_file() for f in ['loop_db.bin','frames.csv','trajectory_tum.txt','calib_used.json']) and (ART/'docs_reference/android_port/jni/loop_closure_jni.cpp').is_file() and (ART/'host-reference/expected/loopclosure_expected.json').is_file() and (ART/'host-reference/host_demo/run_loop_closure_demo').is_file() and (ART/'scripts/finalize-v17-release.py').is_file() and (R1/'loop_closure_export/corrected_trajectory_tum.txt').is_file() and (DEV/'v170-session-run2-fixed-bench.log').is_file())

passed=sum(1 for c in checks if c['ok']); total=len(checks)
ver={'schema':'xunjing.v17_ondevice_loopclosure_release/1','task':'task-73','generated_at':datetime.now(CST).isoformat(timespec='seconds'),'result':'PASS' if passed==total else 'FAIL','passed':passed,'total':total,'checks':checks,
 'builds':{'arm64':{'file':'xunjing-mono-slam-17.0.0-release.apk','bytes':ARM_B,'sha256':ARM,'note':'clean build; NOT run on arm64'},'bench':{'file':'benchmark/xunjing-mono-slam-17.0.0-x86_64-bench.apk','bytes':BENCH_B,'sha256':BENCH,'note':'run2 tested final bench; run1 first bench sha f6344884… (APK overwritten by run2 rebuild; evidence kept)'}},
 'device_result':{'truth':'DEVICE REAL RUN ≠ HOST: 70 loops (not 27); NOT a host reproduction','run2':r2,'run1':r1,'host_reference_NOT_device':host,'host_match':False,'device_determinism':dr['device_determinism'],'overlap_vs_host':an['overlap_vs_host'],'breakdown':an['breakdown']},
 'diagnosis':an['diagnosis'],'gt_offline_review_by_lead':gt,
 'memory':m,'screenshots':pngs,'run1_screenshots':sorted(p.name for p in R1.glob('v170-*.png')),'session':'session_20261229_063423.log (16 lines, 5 LOOPC)',
 'integration':{'cpp_source':'mono_vo_loop_closure 2.2.0-cpp copied (header b0b404ca…, cpp 3eec1f16…)','jni':'loop_closure_jni.cpp + LoopClosureNative.java (nativeRunLoopClosure/nativeVersion)','cmake':'mono_slam target + loop_closure_jni.cpp + mono_vo_loop_closure.cpp; no new .so','ui':'LoopClosureActivity via More; background thread; run/result/loop summary/export; offline demo boundaries; host_match=false -> 有差异','version':'17.0.0/code26; ON_CREATE v17.0.0-x86_64-bench code=26','bug':'run1 loop list showed 共0条 (outer loops empty); fixed in run2 via inner result_json fallback; run1 evidence preserved'},
 'not_tested':['physical Mi8SE/any real device','arm64 v17 run (clean build only)','other datasets/loop DBs','online/current-map loop closure (offline demo only; no map point update/no VO feedback/no profile write)','host 27 reproduction on Android (device gives 70 — not reproduced)','different OpenCV versions beyond host 4.2 vs Android 4.10.0','v16 ESDF page & v8 home detection page recheck this round (not completed; only main/More/Loop page/DenseMap opened, no crash)','run1 APK binary (overwritten; sha recorded)','cancel API'],'old_artifacts_frozen':'v0.2–v4.1 317/317; v5 76/76; v5.1 57/57; v6 84/84; v7 75/75; v8 57/57; v9 57/57; v10 65/65; v11 69/69; v12 93/93; v13 99/99; v14 130/130; v16 83/83 SHA (84 files); v15 research 17 files (no APK); v8 recommended stable; v14 calibration frozen; v16 ESDF retained'}
(ART/'verification.json').write_text(json.dumps(ver,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
bi={'schema':'xunjing.v17_ondevice_loopclosure_build_info/1','version':'17.0.0','version_code':26,'base':'v16.0.0/code25 (v14 baseline + on-device ESDF+A*; v15 unpublished rolled back)','task':'task-73','builds':ver['builds'],'device':'API35 AVD xj_api35_x Android15 x86_64 2048MB 1080x2340','key_result':'REAL device 70 loops ≠ host 27; NOT host reproduction; OpenCV 4.10.0 (Android) vs 4.2 (host); deterministic across 2 runs; offline GT review 70/70 true loose, 36 strict, ATE RMSE 53.7mm research-only; 556 rows; 73.5–74.4s; no on-device GT/ATE claim'}
(ART/'BUILD_INFO.json').write_text(json.dumps(bi,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
idx=['# v17.0.0/code26 — 回环优化（离线·实验）C++ loop-closure JNI — Evidence Index','',f'Generated: {ver["generated_at"]}','',
 '> **真相先读：设备真跑成功但结果 ≠ host 27 loops。** 设备两次独立运行均 **70 loops**（verified 267、cost 8.9947→4.2199、scales .9358/1.8776、GN18、556 行、73.5–74.4s）；host 参考 **27 loops**（verified 47、2.0304→.6239、.9256/1.7370、25.3s、OpenCV 4.2）；Android OpenCV 4.10.0。同 demo 包/同源码/同 seed；差异始于 ORB+PnP-RANSAC 验证（47→267）。**不是 host 复现**（页面显示“有差异（见上）”，host_match=false；不把 27/40.8 当设备结果）。lead 离线 GT 复核：设备 70/70 为 true loose、36/70 strict；Sim3 ATE RMSE 53.7mm（仅离线研究评测；设备未用 GT；无 on-device ATE/精度主张）。', '',
 '## Builds','',f'- arm64 clean: 151,583,664 B `{ARM}` (not run on arm64)',f'- x86_64 bench (run2 tested): 185,873,912 B `{BENCH}`; run1 bench sha f6344884… (APK overwritten; evidence kept)','',
 '## Device result (run2; run1 identical)','',f'- loops **70** (host 27); verified 267; candidate 2603; tracked 95; db_kfs 98; cross 32/same 38; GN iter 18; cost 8.994663011→4.219887851; scales 0.9358425498, 1.8775696144; corrected **556 rows**; TUM sha `{TUM}`; runtime 73,483.44 ms / wall 73.49s (run1 74,421.80 ms / 74.44s)','- overlap with host: 16; device-only 54; host-only 11. Same demo four SHA; same source; cv::setRNGSeed(12345); candidate/KFs same; host links OpenCV 4.2 vs Android 4.10.0.','- memory: before PSS 104,856/RSS 202,404; running 118,546/216,244/swap641; after 106,782/205,332; VmRSS 201,984/VmHWM 223,136; no FATAL/OOM.','- offline GT (lead; research only): 70/70 true loose (36 strict, 0 false); ATE RMSE 53.7 / mean 46.63 / max 169.9 / terminal 31.5 mm; baseline 146.9 → host27 40.8 → device70 53.7 mm.','', '## Screenshots (device-run/, 13; all 1080×2340)','']+[f'- `{n}`' for n in pngs]+['','## run1 (preserved: device-run-run1-original70/)','', '- same native result 70 loops; Java loop-list bug (共0条) fixed in run2; run1 screenshots/logs/outputs preserved.','', '## Evidence / limits','', '- Exports: loopclosure_result.json 12,974 B; corrected_trajectory_tum.txt 59,662 B/556 rows; frames/calib copies; `device-run/v17-diff-analysis.json`; `host-reference/`; `docs_reference/android_port/`; `scripts/`.','- **OFFLINE DEMO ONLY**: pushed host600 four files (`loop_closure_demo/`); NOT current map/not online/no map point updates/no VO feedback/no profile write; no GT on device/no ATE claim; AVD/synthetic demo not real device.','- NOT tested: physical Mi8SE/real device; arm64 run; other datasets; online loop closure; host 27 reproduction (device gives 70); v16 ESDF & v8 detection quick recheck NOT completed this round (only main/More/Loop page/DenseMap opened; no crash).','- Old artifacts frozen: v0.2–v4.1 317/317, v5 76/76, v5.1 57/57, v6 84/84, v7 75/75, v8 57/57, v9 57/57, v10 65/65, v11 69/69, v12 93/93, v13 99/99, v14 130/130, v16 83/83 SHA; v15 research 17 files untouched.']
(ART/'EVIDENCE_INDEX.md').write_text('\n'.join(idx)+'\n',encoding='utf-8')
items=sorted(p for p in ART.rglob('*') if p.is_file() and p.name!='SHA256SUMS.txt')
(ART/'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items)+'\n',encoding='utf-8')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification/BUILD_INFO/EVIDENCE_INDEX/SHA ({len(items)} files)')
sys.exit(0 if passed==total else 1)

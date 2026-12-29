from avd import *
demo=root/'xunjing/slam-research/mono_vo/android_port/demo_euroc600'
base='/sdcard/Android/data/'+pkg+'/files/'
if 'resume' not in sys.argv:
 shell('mkdir','-p',base+'loop_closure_demo')
 for name in ('calib_used.json','loop_db.bin','trajectory_tum.txt','frames.csv'):
  adb('push',demo/name,base+'loop_closure_demo/'+name)
 shell('input','keyevent','4')
 time.sleep(2)
 shell('input','tap','920','200' if api=='35' else '130')
 time.sleep(1)
 tap('回环优化（离线')
 tap('运行回环优化')
pid=shell('pidof',pkg).strip()
for _ in range(125):
 time.sleep(3)
 logs=adb('logcat','--pid='+pid,'-d','-v','brief','LoopClosure:I','AndroidRuntime:E','*:S').decode('utf8','replace')
 if 'LOOPC_DONE ok=true' in logs:
  print(logs[-550:])
  (dst/f'loop{api}.txt').write_text(logs,encoding='utf8')
  adb('pull',base+'loop_closure_out/trajectory_tum.txt',dst/f'trajectory{api}.txt')
  break
else:raise RuntimeError(logs[-1000:])

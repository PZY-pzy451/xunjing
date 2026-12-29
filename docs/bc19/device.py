from avd import *
if 'more' in sys.argv:tap('仓库检测与分割')
elif 'resume' not in sys.argv:
 print(adb('install','-r','-g',root/'视觉仓储_手机采集APK/v19.0.0-bc/xunjing-v19-x86_64.apk'),flush=True)
 shell('am','force-stop',pkg)
 print(shell('am','start','-W','-n',pkg+'/.MonoSlamActivity'),flush=True)
 time.sleep(3)
 shell('input','tap','920','200' if api=='35' else '130'); time.sleep(1)
 tap('仓库检测与分割')
def logs():
 pid=shell('pidof',pkg).strip()
 return adb('logcat','--pid='+pid,'-d','-v','brief','BC19:I','WarehouseSemantic:I','AndroidRuntime:E','*:S').decode('utf8','replace')
for id in ['085','092','099']:
 if id!='085':tap('样例 '+id)
 for i in range(25):
  time.sleep(1)
  data=logs()
  if 'SEG_INFER_FAIL' in data: raise RuntimeError(data[-1200:])
  if 'frame='+str(int(id))+' ' in data:break
 else:raise RuntimeError(data[-1300:])
 (dst/f'api{api}.txt').write_text(data,encoding='utf8')
 if id=='085':
  time.sleep(.6)
  (dst/f'api{api}.png').write_bytes(adb('exec-out','screencap','-p'))
print(logs()[-1500:])

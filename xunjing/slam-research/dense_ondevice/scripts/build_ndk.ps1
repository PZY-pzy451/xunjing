# Build libdense_ondevice.so for x86_64 and arm64-v8a with NDK r26.2 clang.
# Run from Windows PowerShell at the dense_ondevice root:
#   powershell -ExecutionPolicy Bypass -File scripts\build_ndk.ps1
$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$Ndk = $env:XUNJING_NDK
if (-not $Ndk) { $Ndk = 'D:\视觉仓储\.toolchains\sdk\ndk\26.2.11394342' }
$Sdk = $env:XUNJING_OPENCV_SDK
if (-not $Sdk) { $Sdk = 'D:\视觉仓储\.toolchains\opencv-android-sdk\OpenCV-android-sdk\sdk\native' }
# v27: ONNX Runtime 1.19.2 (AAR extracted under .toolchains/ort/extracted).
$OrtJni = Join-Path $Root '..\..\..\.toolchains\ort\extracted\jni'
$OrtInclude = Join-Path $Root '..\..\android\app\src\main\cpp\third_party\onnxruntime\include'
$OrtJni = [System.IO.Path]::GetFullPath($OrtJni)
$OrtInclude = [System.IO.Path]::GetFullPath($OrtInclude)
if (-not (Test-Path (Join-Path $OrtInclude 'onnxruntime_cxx_api.h'))) { throw "ORT headers not found: $OrtInclude" }
if (-not (Test-Path (Join-Path $OrtJni 'arm64-v8a\libonnxruntime.so'))) { throw "ORT libs not found: $OrtJni" }
$JniLibs = Join-Path $Root '..\..\android\app\src\main\jniLibs'
$JniLibs = [System.IO.Path]::GetFullPath($JniLibs)
$Clang = Join-Path $Ndk 'toolchains\llvm\prebuilt\windows-x86_64\bin\clang++.exe'
$ReadElf = Join-Path $Ndk 'toolchains\llvm\prebuilt\windows-x86_64\bin\llvm-readelf.exe'
$Tmp = Join-Path $Root 'build\ndk_tmp'
New-Item -ItemType Directory -Force -Path $Tmp, (Join-Path $Root 'prebuilt\x86_64'), (Join-Path $Root 'prebuilt\arm64-v8a') | Out-Null
$env:TMP = $Tmp; $env:TEMP = $Tmp
$Common = @('-std=c++17','-O2','-fPIC','-shared','-fvisibility=hidden','-DXUNJING_ONDEVICE_NO_MAIN','-DXUNJING_HAVE_ORT',
  '-Wno-deprecated-declarations','-Wno-unused-function','-I','src','-I', (Join-Path $Sdk 'jni\include'),
  '-I', $OrtInclude,
  '-Wl,-soname,libdense_ondevice.so','-Wl,--allow-shlib-undefined')
$Targets = @(@('x86_64','x86_64-linux-android29'), @('arm64-v8a','aarch64-linux-android29'))
$LogPath = Join-Path $Root 'build\ndk_build.log'
Set-Content -Path $LogPath -Value 'Xunjing dense_ondevice -- Android NDK build evidence (task-29)' -Encoding UTF8
Add-Content -Path $LogPath -Value ('compiler: ' + (& $Clang --version 2>&1 | Select-Object -First 1)) -Encoding UTF8
Add-Content -Path $LogPath -Value ('opencv android sdk: ' + $Sdk) -Encoding UTF8
Add-Content -Path $LogPath -Value '' -Encoding UTF8
Push-Location $Root
try {
  foreach ($t in $Targets) {
    $abi = $t[0]; $target = $t[1]
    $out = Join-Path $Root "prebuilt\$abi\libdense_ondevice.so"
    $log = Join-Path $Root "build\ndk_${abi}_compile.log"
    $args = @("--target=$target") + $Common + @('-L', (Join-Path $Sdk "libs\$abi"), '-L', (Join-Path $OrtJni $abi),
      '-lopencv_java4', '-lonnxruntime', '-llog', '-o', $out,
      'src\dense_ondevice.cpp','src\ondevice_jni.cpp')
    & $Clang @args *> $log
    $code = $LASTEXITCODE
    Add-Content -Path $LogPath -Value "--- $abi (--target=$target) compile_exit=$code ---" -Encoding UTF8
    if ($code -ne 0) { Add-Content -Path $LogPath -Value (Get-Content $log -Tail 20) -Encoding UTF8; throw "NDK build failed for $abi" }
    $hash = (Get-FileHash -Algorithm SHA256 $out).Hash.ToLower()
    $size = (Get-Item $out).Length
    Add-Content -Path $LogPath -Value "file=$out size=$size sha256=$hash" -Encoding UTF8
    Add-Content -Path $LogPath -Value ((& $ReadElf -h $out | Select-String 'Class|Machine' | ForEach-Object { ($_.Line -replace '\s+',' ').Trim() }) -join ' | ') -Encoding UTF8
    Add-Content -Path $LogPath -Value ((& $ReadElf -d $out | Select-String 'NEEDED|SONAME' | ForEach-Object { ($_.Line -replace '\s+',' ').Trim() }) -join ' ; ') -Encoding UTF8
    $syms = & $ReadElf --dyn-syms $out | Select-String 'Java_com_xunjing_slam_OnDeviceDense'
    Add-Content -Path $LogPath -Value 'jni symbols:' -Encoding UTF8
    foreach ($s in $syms) { Add-Content -Path $LogPath -Value ('  ' + ($s.Line -replace '\s+',' ').Trim()) -Encoding UTF8 }
    # v27: keep the app jniLibs copy in sync (do not touch libonnxruntime.so).
    $dstDir = Join-Path $JniLibs $abi
    New-Item -ItemType Directory -Force -Path $dstDir | Out-Null
    Copy-Item -Force -Path $out -Destination (Join-Path $dstDir 'libdense_ondevice.so')
    Add-Content -Path $LogPath -Value "copied_to=$(Join-Path $dstDir 'libdense_ondevice.so')" -Encoding UTF8
    Add-Content -Path $LogPath -Value '' -Encoding UTF8
  }
} finally { Pop-Location }
Get-Content -Path $LogPath

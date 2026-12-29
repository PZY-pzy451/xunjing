# Build libdyn_calib_jni.so for Android (arm64-v8a + x86_64) with the NDK clang wrappers.
# Usage: powershell -ExecutionPolicy Bypass -File vio_calib\cpp\build_android_jni.ps1
# Verified with NDK 26.2.11394342 (r26b), API 29, C++17, Eigen header-only from android/app/src/main/cpp/third_party/eigen.
# NOTE: paths are derived from this script's location (no non-ASCII literals: Windows PowerShell 5.1 may read BOM-less .ps1 as ANSI).
param(
    [string]$Ndk = '',
    [string]$EigenRoot = '',
    [string]$OutRoot = ''
)
$ErrorActionPreference = 'Continue'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path                 # .../vio_calib/cpp
$vio = Split-Path -Parent $root                                         # .../vio_calib
$slam = Split-Path -Parent $vio                                         # .../slam-research
$xunjing = Split-Path -Parent $slam                                     # .../xunjing
$repo = Split-Path -Parent $xunjing                                     # .../<workspace>
if (-not $Ndk) { $Ndk = Join-Path $repo '.toolchains\sdk\ndk\26.2.11394342' }
if (-not $EigenRoot) { $EigenRoot = Join-Path $xunjing 'android\app\src\main\cpp\third_party\eigen' }
if (-not $OutRoot) { $OutRoot = Join-Path $vio 'results\ondevice_calib_cpp\android_jni' }
$bin = Join-Path $Ndk 'toolchains\llvm\prebuilt\windows-x86_64\bin'
$tmp = Join-Path $root 'build_android\tmp'
New-Item -ItemType Directory -Force $tmp | Out-Null
$env:TMP = $tmp; $env:TEMP = $tmp
$abis = @(
    @{ name = 'arm64-v8a'; cc = 'aarch64-linux-android29-clang++.cmd' },
    @{ name = 'x86_64';    cc = 'x86_64-linux-android29-clang++.cmd' }
)
foreach ($abi in $abis) {
    $outDir = Join-Path $OutRoot $abi.name
    New-Item -ItemType Directory -Force $outDir | Out-Null
    $so = Join-Path $outDir 'libdyn_calib_jni.so'
    Write-Host "=== building $($abi.name) ==="
    & (Join-Path $bin $abi.cc) -std=c++17 -O2 -fPIC -shared -fvisibility=hidden -static-libstdc++ `
        -I (Join-Path $root 'include') -I $EigenRoot `
        (Join-Path $root 'jni\dyn_calib_jni.cpp') (Join-Path $root 'src\dyn_calib.cpp') `
        -o $so -llog 2>&1 | Select-Object -Last 3
    if (-not (Test-Path $so)) { throw "build failed for $($abi.name)" }
    Write-Host "OK $($abi.name): $((Get-Item $so).Length) bytes -> $so"
}
Write-Host 'Done. JNI symbols: Java_com_xunjing_slam_calib_DynCalibNative_native{Version,CalibrateFromStrings,CalibrateFromFiles,QcOnly,SelfTest}'


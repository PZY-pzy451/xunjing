# v0.2.0 build: SLAM engine linked into libxunjing_slam.so + release APK.
#
# Usage (from anywhere):
#   powershell -ExecutionPolicy Bypass -File xunjing/android/scripts/build-slam-release.ps1
#
# This is the v0.2 integration build. It writes its logs to build-logs/slam-0.2.0/
# and does NOT touch the v0.1 evidence in artifacts/ or build-logs/ (except that
# Gradle's app/build intermediates are replaced by this newer build).
$ErrorActionPreference = 'Stop'

$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$Toolchains = Join-Path $WorkspaceRoot '.toolchains'
$Sdk = Join-Path $Toolchains 'sdk'
$LogDir = Join-Path $AndroidDir 'build-logs\slam-0.2.0'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

if (-not $env:JAVA_HOME) { throw 'JAVA_HOME is not set. JDK 17+ required (verified: Temurin JDK 21).' }
if (-not (Test-Path (Join-Path $Sdk 'platforms\android-35\android.jar'))) { throw "Android SDK not found at $Sdk" }
if (-not (Test-Path (Join-Path $Sdk 'ndk\26.2.11394342\toolchains\llvm'))) { throw "NDK 26.2.11394342 not found under $Sdk\ndk" }

$env:ANDROID_HOME = $Sdk
$env:ANDROID_SDK_ROOT = $Sdk
$env:GRADLE_USER_HOME = Join-Path $Toolchains 'gradle-home'

$localGradle = Join-Path $Toolchains 'extract-gradle\gradle-8.7\bin\gradle.bat'
$gradle = if (Test-Path $localGradle) { $localGradle } else { Join-Path $AndroidDir 'gradlew.bat' }
Write-Host "Using Gradle: $gradle"

$log = Join-Path $LogDir 'gradle-clean-assemble-release.log'
$sw = [Diagnostics.Stopwatch]::StartNew()
$lines = & $gradle -p $AndroidDir --no-daemon --console=plain clean :app:assembleRelease 2>&1 | ForEach-Object { "$_" }
$code = $LASTEXITCODE
[IO.File]::WriteAllLines($log, [string[]]$lines, (New-Object Text.UTF8Encoding($false)))
Write-Host ("Gradle exit=$code elapsed={0:n1}s log={1}" -f $sw.Elapsed.TotalSeconds, $log)
if ($code -ne 0) {
    $lines | Select-Object -Last 60 | Out-Host
    throw "Gradle clean :app:assembleRelease failed (exit $code)"
}

$apk = Join-Path $AndroidDir 'app\build\outputs\apk\release\app-release.apk'
if (-not (Test-Path $apk)) { throw "Build reported success but APK is missing: $apk" }
Write-Host "APK=$apk"
Write-Host "APK_BYTES=$((Get-Item $apk).Length)"
Write-Host "APK_SHA256=$((Get-FileHash $apk -Algorithm SHA256).Hash.ToLower())"
Write-Host 'Next: run scripts/host-slam-jni-smoke.sh (WSL) and scripts/verify-slam-release.py.'

# v0.4.0 build: Camera2 + IMU capture launcher (Java-only additions; v0.3.0 SLAM native library retained).
# Logs to build-logs/slam-0.4.0-camera-imu/ ; does not touch v0.1/v0.2/v0.3 artifacts or logs.
$ErrorActionPreference = 'Continue'
$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$Toolchains = Join-Path $WorkspaceRoot '.toolchains'
$Sdk = Join-Path $Toolchains 'sdk'
$LogDir = Join-Path $AndroidDir 'build-logs\slam-0.4.0-camera-imu'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

if (-not $env:JAVA_HOME) { throw 'JAVA_HOME is not set (JDK 17+ required).' }
if (-not (Test-Path (Join-Path $Sdk 'platforms\android-35\android.jar'))) { throw "Android SDK not found at $Sdk" }
if (-not (Test-Path (Join-Path $Sdk 'ndk\26.2.11394342\toolchains\llvm'))) { throw "NDK 26.2.11394342 not found" }
if (-not (Test-Path (Join-Path $Toolchains 'opencv-android-sdk\OpenCV-android-sdk\sdk\native\jni\include\opencv2\core.hpp'))) { throw 'OpenCV 4.10.0 Android SDK not extracted under .toolchains/opencv-android-sdk' }
$env:ANDROID_HOME = $Sdk
$env:ANDROID_SDK_ROOT = $Sdk
$env:GRADLE_USER_HOME = Join-Path $Toolchains 'gradle-home'

$localGradle = Join-Path $Toolchains 'extract-gradle\gradle-8.7\bin\gradle.bat'
$gradle = if (Test-Path $localGradle) { $localGradle } else { Join-Path $AndroidDir 'gradlew.bat' }
$log = Join-Path $LogDir 'gradle-clean-assemble-release.log'
$sw = [Diagnostics.Stopwatch]::StartNew()
$lines = & $gradle -p $AndroidDir --no-daemon --console=plain clean :app:assembleRelease 2>&1 | ForEach-Object { "$_" }
$code = $LASTEXITCODE
[IO.File]::WriteAllLines($log, [string[]]$lines, (New-Object Text.UTF8Encoding($false)))
Write-Host ("Gradle exit=$code elapsed={0:n1}s log={1}" -f $sw.Elapsed.TotalSeconds, $log)
if ($code -ne 0) {
    $lines | Select-Object -Last 80 | Out-Host
    throw "Gradle clean :app:assembleRelease failed (exit $code)"
}
$ErrorActionPreference = 'Stop'
$apk = Join-Path $AndroidDir 'app\build\outputs\apk\release\app-release.apk'
if (-not (Test-Path $apk)) { throw "Build reported success but APK is missing: $apk" }
Write-Host "APK=$apk"
Write-Host "APK_BYTES=$((Get-Item $apk).Length)"
Write-Host "APK_SHA256=$((Get-FileHash $apk -Algorithm SHA256).Hash.ToLower())"

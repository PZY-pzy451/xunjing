# One-shot local release build for the minimal Xunjing Android native shell.
#
# Usage (from anywhere):
#   powershell -ExecutionPolicy Bypass -File xunjing/android/scripts/build-release.ps1
#
# Prerequisites (prepared in <workspace>/.toolchains):
#   .toolchains/sdk                      Android SDK (platform 35, build-tools 35.0.1, cmake 3.22.1)
#   .toolchains/sdk/ndk/26.2.11394342    NDK r26c archive extracted
#   .toolchains/extract-gradle/gradle-8.7  local Gradle (or network for gradlew wrapper)
#   .toolchains/keys/xunjing-release.jks   dev-only signing key (create-dev-keystore.ps1)
#
# Environment required: JAVA_HOME pointing at JDK 17+ (verified with Temurin JDK 21).
$ErrorActionPreference = 'Stop'

$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$Toolchains = Join-Path $WorkspaceRoot '.toolchains'
$Sdk = Join-Path $Toolchains 'sdk'
$LogDir = Join-Path $AndroidDir 'build-logs'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

if (-not $env:JAVA_HOME) { throw 'JAVA_HOME is not set. Install JDK 17+ (verified: Temurin JDK 21).' }
if (-not (Test-Path (Join-Path $Sdk 'platforms\android-35\android.jar'))) { throw "Android SDK not found at $Sdk" }
if (-not (Test-Path (Join-Path $Sdk 'ndk\26.2.11394342\toolchains\llvm'))) { throw "NDK 26.2.11394342 not found under $Sdk\ndk" }

$env:ANDROID_HOME = $Sdk
$env:ANDROID_SDK_ROOT = $Sdk
$env:GRADLE_USER_HOME = Join-Path $Toolchains 'gradle-home'

$localGradle = Join-Path $Toolchains 'extract-gradle\gradle-8.7\bin\gradle.bat'
if (Test-Path $localGradle) {
    $gradle = $localGradle
    Write-Host "Using local Gradle 8.7: $gradle"
} else {
    $gradle = Join-Path $AndroidDir 'gradlew.bat'
    Write-Host "Using Gradle wrapper: $gradle"
}

$log = Join-Path $LogDir 'gradle-assemble-release.log'
$sw = [Diagnostics.Stopwatch]::StartNew()
$lines = & $gradle -p $AndroidDir --no-daemon --console=plain :app:assembleRelease 2>&1 | ForEach-Object { "$_" }
$code = $LASTEXITCODE
[IO.File]::WriteAllLines($log, [string[]]$lines, (New-Object Text.UTF8Encoding($false)))
Write-Host ("Gradle exit=$code elapsed={0:n1}s log={1}" -f $sw.Elapsed.TotalSeconds, $log)
if ($code -ne 0) {
    $lines | Select-Object -Last 40 | Out-Host
    throw "Gradle :app:assembleRelease failed (exit $code)"
}

$apk = Join-Path $AndroidDir 'app\build\outputs\apk\release\app-release.apk'
if (-not (Test-Path $apk)) { throw "Build reported success but APK is missing: $apk" }
$hash = (Get-FileHash $apk -Algorithm SHA256).Hash.ToLower()
Write-Host "APK=$apk"
Write-Host "APK_BYTES=$((Get-Item $apk).Length)"
Write-Host "APK_SHA256=$hash"
Write-Host 'Next: run scripts/verify-release.py and scripts/host-native-test.sh for evidence.'

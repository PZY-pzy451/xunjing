# Start the known-good Android Emulator 36.5.10 setup (from task-10) for v0.3.0 VO replay.
# Recreates the ASCII subst X: mapping, C:\Users\Admin\AppData\Local\Temp\avd junction,
# emulator-home redirects and feature-flags lock, launches headless AVD xj_api35_x and
# waits for sys.boot_completed=1. Logs to build-logs/slam-0.3.0-vo/device-run/.
param([int]$WaitSec = 180, [string]$Avd = 'xj_api35_x')
$ErrorActionPreference = 'Continue'
$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$Toolchains = Join-Path $WorkspaceRoot '.toolchains'
$Sdk = Join-Path $Toolchains 'sdk'
$LogDir = Join-Path $AndroidDir 'build-logs\slam-0.3.0-vo\device-run'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null
$adb = 'C:\Users\Admin\AppData\Local\Android\Sdk\platform-tools\adb.exe'

if (-not (Test-Path 'X:\')) { & subst.exe X: $WorkspaceRoot | Out-Null }
$target = Join-Path $Toolchains 'tmp\avd'
New-Item -ItemType Directory -Force -Path (Join-Path $target 'running') | Out-Null
$junc = 'C:\Users\Admin\AppData\Local\Temp\avd'
if (-not (Test-Path $junc)) {
    cmd.exe /c "mklink /J `"$junc`" `"$target`"" | Out-Null
}
[IO.File]::WriteAllText((Join-Path $Toolchains 'android-home\emu-last-feature-flags.protobuf.lock'), '')
$env:ANDROID_HOME = 'X:\.toolchains\sdk'
$env:ANDROID_SDK_ROOT = $env:ANDROID_HOME
$env:ANDROID_EMULATOR_HOME = 'X:\.toolchains\android-home'
$env:ANDROID_USER_HOME = 'X:\.toolchains\android-home'
$env:ANDROID_AVD_HOME = 'X:\.toolchains\android-home\avd'

$running = Get-Process -Name 'qemu-system-x86_64-headless' -ErrorAction SilentlyContinue
if (-not $running) {
    $emu = 'X:\.toolchains\sdk\emulator\emulator.exe'
    $args = @('-avd', $Avd, '-no-window', '-no-audio', '-no-boot-anim', '-no-snapshot', '-wipe-data',
              '-gpu', 'swiftshader_indirect', '-memory', '2048', '-cores', '2', '-show-kernel', '-verbose', '-no-metrics')
    $p = Start-Process -FilePath $emu -ArgumentList $args -WorkingDirectory (Split-Path $emu -Parent) -PassThru `
        -RedirectStandardOutput (Join-Path $LogDir 'emulator-start-stdout.log') `
        -RedirectStandardError (Join-Path $LogDir 'emulator-start-stderr.log')
    "launched emulator pid=$($p.Id) at $(Get-Date -Format o)" | Set-Content (Join-Path $LogDir 'emulator-start-state.txt')
} else {
    "emulator already running at $(Get-Date -Format o)" | Set-Content (Join-Path $LogDir 'emulator-start-state.txt')
}
$sw = [Diagnostics.Stopwatch]::StartNew()
$ok = $false
while ($sw.Elapsed.TotalSeconds -lt $WaitSec) {
    Start-Sleep -Seconds 4
    $devs = @(& $adb devices 2>$null | Select-Object -Skip 1 | Where-Object { $_ -match '\tdevice$' })
    if ($devs.Count -gt 0) {
        $boot = (& $adb -s emulator-5554 shell getprop sys.boot_completed 2>$null | Out-String).Trim()
        if ($boot -eq '1') { $ok = $true; break }
    }
}
$line = "boot_completed=$ok elapsed=$([int]$sw.Elapsed.TotalSeconds)s at $(Get-Date -Format o)"
Add-Content (Join-Path $LogDir 'emulator-start-state.txt') $line
Write-Host $line
if (-not $ok) { exit 1 }
& $adb -s emulator-5554 shell 'getprop ro.build.version.release; getprop ro.product.cpu.abilist; getprop sys.boot_completed' 2>&1 | ForEach-Object { "$_" }


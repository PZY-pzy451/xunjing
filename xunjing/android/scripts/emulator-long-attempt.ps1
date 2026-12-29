# Long-running emulator boot attempt for the v0.2.0 on-device evidence task (task-10).
# Starts the existing AVD headless, records stdout/stderr + a periodic monitor log,
# and waits (default 420 s) for ADB + sys.boot_completed=1. Does not modify APKs or
# algorithm sources. Logs go to build-logs/slam-0.2.0/device-run/.
param(
    [string]$Avd = 'xj_api35',
    [int]$WaitSec = 420,
    [string]$Name = 'attempt2',
    [string]$ExtraArgs = ''
)
$ErrorActionPreference = 'Continue'
$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$Toolchains = Join-Path $WorkspaceRoot '.toolchains'
$Sdk = Join-Path $Toolchains 'sdk'
$EmulatorDir = Join-Path $Sdk 'emulator'
$Emulator = Join-Path $EmulatorDir 'emulator.exe'
$LogDir = Join-Path $AndroidDir 'build-logs\slam-0.2.0\device-run'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

$env:ANDROID_HOME = $Sdk
$env:ANDROID_SDK_ROOT = $Sdk
$env:ANDROID_USER_HOME = Join-Path $Toolchains 'android-home'
$env:ANDROID_AVD_HOME = Join-Path $Toolchains 'android-home\avd'

$stdout = Join-Path $LogDir "$Name-stdout.log"
$stderr = Join-Path $LogDir "$Name-stderr.log"
$monitor = Join-Path $LogDir "$Name-monitor.log"
$state = Join-Path $LogDir "$Name-state.txt"

$argList = @('-avd', $Avd, '-no-window', '-no-audio', '-no-boot-anim', '-no-snapshot',
             '-gpu', 'swiftshader_indirect', '-memory', '2048', '-cores', '2',
             '-show-kernel', '-verbose')
if ($ExtraArgs.Trim().Length -gt 0) { $argList += ($ExtraArgs -split '\s+' | Where-Object { $_ }) }

"$(Get-Date -Format o) launching: $Emulator $($argList -join ' ')" | Set-Content $monitor
"workdir=$EmulatorDir" | Add-Content $monitor
$p = Start-Process -FilePath $Emulator -ArgumentList $argList -WorkingDirectory $EmulatorDir -PassThru `
    -RedirectStandardOutput $stdout -RedirectStandardError $stderr
"pid=$($p.Id)" | Set-Content $state
Add-Content $monitor "pid=$($p.Id)"

$adb = 'C:\Users\Admin\AppData\Local\Android\Sdk\platform-tools\adb.exe'
$sw = [Diagnostics.Stopwatch]::StartNew()
$result = 'TIMEOUT'
while ($sw.Elapsed.TotalSeconds -lt $WaitSec) {
    Start-Sleep -Seconds 5
    $procs = @(Get-Process -Name 'emulator', 'qemu-system-x86_64-headless' -ErrorAction SilentlyContinue)
    $cpu = ($procs | ForEach-Object { [math]::Round($_.CPU, 1) }) -join ','
    $mem = ($procs | ForEach-Object { [math]::Round($_.WorkingSet64 / 1MB, 0) }) -join ','
    $devs = @(& $adb devices 2>$null | Select-Object -Skip 1 | Where-Object { $_ -match '\tdevice$' })
    $devStr = ($devs | ForEach-Object { ($_ -replace '\s+', ' ').Trim() }) -join ';'
    $boot = ''
    if ($devStr -match 'emulator-5554') {
        $boot = (& $adb -s emulator-5554 shell getprop sys.boot_completed 2>$null | Out-String).Trim()
    }
    $line = "$(Get-Date -Format HH:mm:ss) t=$([int]$sw.Elapsed.TotalSeconds)s procs=$($procs.Count) cpu=$cpu memMB=$mem devs=[$devStr] boot=[$boot]"
    Add-Content $monitor $line
    if ($boot -eq '1') { $result = 'BOOT_COMPLETED'; break }
    if ($procs.Count -eq 0) { $result = 'PROCESS_EXITED'; break }
}
Add-Content $monitor "RESULT=$result elapsed=$([int]$sw.Elapsed.TotalSeconds)s"
"$result elapsed=$([int]$sw.Elapsed.TotalSeconds)s" | Set-Content $state

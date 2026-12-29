param([string]$Avd = 'xj_api35_x', [int]$KeepSec = 1200, [int]$MemoryMb = 1280)
$ErrorActionPreference = 'Continue'
$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$Toolchains = Join-Path $WorkspaceRoot '.toolchains'
$adb = 'C:\Users\Admin\AppData\Local\Android\Sdk\platform-tools\adb.exe'
$LogDir = Join-Path $AndroidDir 'build-logs\slam-4.0.0-dense-recon\emulator'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null
if (-not (Test-Path 'X:\')) { & subst.exe X: $WorkspaceRoot | Out-Null }
$target = Join-Path $Toolchains 'tmp\avd'
New-Item -ItemType Directory -Force -Path (Join-Path $target 'running') | Out-Null
$junc = 'C:\Users\Admin\AppData\Local\Temp\avd'
if (-not (Test-Path $junc)) { cmd.exe /c "mklink /J `"$junc`" `"$target`"" | Out-Null }
[IO.File]::WriteAllText((Join-Path $Toolchains 'android-home\emu-last-feature-flags.protobuf.lock'), '')
$env:ANDROID_HOME = 'X:\.toolchains\sdk'; $env:ANDROID_SDK_ROOT = $env:ANDROID_HOME
$env:ANDROID_EMULATOR_HOME = 'X:\.toolchains\android-home'; $env:ANDROID_USER_HOME = 'X:\.toolchains\android-home'; $env:ANDROID_AVD_HOME = 'X:\.toolchains\android-home\avd'
Get-Process -Name 'qemu-system-x86_64-headless' -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
$emu = 'X:\.toolchains\sdk\emulator\emulator.exe'
$args = @('-avd', $Avd, '-no-window', '-no-audio', '-no-boot-anim', '-no-snapshot', '-gpu', 'swiftshader_indirect', '-memory', $MemoryMb, '-cores', '2', '-no-metrics')
$p = Start-Process -FilePath $emu -ArgumentList $args -WorkingDirectory (Split-Path $emu -Parent) -PassThru -RedirectStandardOutput (Join-Path $LogDir 'keepalive-stdout.log') -RedirectStandardError (Join-Path $LogDir 'keepalive-stderr.log')
"launched $Avd pid=$($p.Id) at $(Get-Date -Format o)" | Set-Content (Join-Path $LogDir 'keepalive-state.txt')
$ok = $false
for ($i = 0; $i -lt 45; $i++) {
    Start-Sleep -Seconds 4
    $b = (& $adb -s emulator-5554 shell getprop sys.boot_completed 2>$null | Out-String).Trim()
    if ($b -eq '1') { $ok = $true; break }
    if ($p.HasExited) { break }
}
Add-Content (Join-Path $LogDir 'keepalive-state.txt') "boot=$ok at $(Get-Date -Format o) exited=$($p.HasExited)"
if ($ok) {
    # keep the launch job (and qemu child) alive so the test session can use adb
    $deadline = (Get-Date).AddSeconds($KeepSec)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Seconds 5
        if ($p.HasExited) { Add-Content (Join-Path $LogDir 'keepalive-state.txt') "qemu exited at $(Get-Date -Format o)" ; break }
    }
} else { exit 1 }


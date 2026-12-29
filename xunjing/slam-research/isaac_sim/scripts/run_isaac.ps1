# Run a Python script with the local Isaac Sim 6.2.0 launcher (python.bat), redirecting all output
# to a log file and polling for a sentinel line so that leftover NVIDIA telemetry child processes
# (which inherit redirected handles) can never block this runner or the agent tool call.
#
# Usage:
#   pwsh -NoProfile -File scripts/run_isaac.ps1 -Script scripts/probe_render_imu.py `
#        -Log logs/probe_02_rt2.log -TimeoutSec 300 -ScriptArg '--out', 'out/probe_01'
param(
    [Parameter(Mandatory = $true)][string]$Script,
    [Parameter(Mandatory = $true)][string]$Log,
    [int]$TimeoutSec = 300,
    [string[]]$ScriptArg = @(),
    [string]$IsaacRoot = 'D:\isaacsim\6.2.0',
    [string]$Sentinel = 'XJ_ISAAC_SCRIPT_END',
    [switch]$Quiet
)

$ErrorActionPreference = 'Stop'
$bat = Join-Path $IsaacRoot 'python.bat'
$scriptFull = (Resolve-Path -LiteralPath $Script).Path
$logFull = [System.IO.Path]::GetFullPath((Join-Path (Get-Location) $Log))
$logDir = Split-Path -Parent $logFull
if ($logDir -and -not (Test-Path -LiteralPath $logDir)) {
    New-Item -ItemType Directory -Force -Path $logDir | Out-Null
}
if (Test-Path -LiteralPath $logFull) { Remove-Item -LiteralPath $logFull -Force }

$argList = @($bat, $scriptFull) + $ScriptArg
$quoted = @()
foreach ($a in $argList) {
    if ($a -match '[\s"]') { $quoted += ('"' + ($a -replace '"', '\"') + '"') } else { $quoted += $a }
}
$inner = ($quoted -join ' ') + ' > "' + $logFull + '" 2>&1'
$cmdArgs = '/d /s /c "' + $inner + '"'
$sw = [System.Diagnostics.Stopwatch]::StartNew()
$proc = Start-Process -FilePath 'cmd.exe' -ArgumentList $cmdArgs -WindowStyle Hidden -PassThru

function Read-LogText([string]$path) {
    if (-not (Test-Path -LiteralPath $path)) { return '' }
    try {
        $fs = [System.IO.File]::Open($path, [System.IO.FileMode]::Open, [System.IO.FileAccess]::Read, [System.IO.FileShare]::ReadWrite)
        $sr = New-Object System.IO.StreamReader($fs, [System.Text.Encoding]::UTF8)
        $t = $sr.ReadToEnd()
        $sr.Close(); $fs.Close()
        return $t
    } catch { return '' }
}

$reason = 'timeout'
while ($sw.Elapsed.TotalSeconds -lt $TimeoutSec) {
    Start-Sleep -Milliseconds 1000
    $txt = Read-LogText $logFull
    if ($txt -and $txt.Contains($Sentinel)) { $reason = 'sentinel'; break }
    if ($proc.HasExited) { Start-Sleep -Milliseconds 800; $reason = 'exited'; break }
}
$txt = Read-LogText $logFull
$sentinelLine = ''
$exitCode = $null
if ($txt) {
    $m = [regex]::Matches($txt, [regex]::Escape($Sentinel) + '[^\r\n]*')
    if ($m.Count -gt 0) {
        $sentinelLine = $m[$m.Count - 1].Value.Trim()
        if ($sentinelLine -match 'exit=(\d+)') { $exitCode = [int]$Matches[1] }
    }
}
if ($reason -eq 'timeout') {
    try { & taskkill.exe /PID $proc.Id /T /F *> $null } catch {}
    $exitCode = 124
} elseif ($null -eq $exitCode) {
    $exitCode = if ($proc.HasExited) { $proc.ExitCode } else { 125 }
}
$sw.Stop()
Write-Output ("RUNNER reason=$reason exit=$exitCode wall={0:N1}s log={1}" -f $sw.Elapsed.TotalSeconds, $logFull)
if ($sentinelLine) { Write-Output $sentinelLine }
if (-not $Quiet -and $txt) {
    Write-Output '--- log tail (last 40 lines) ---'
    ($txt -split "`r?`n" | Where-Object { $_ -ne '' } | Select-Object -Last 40) | ForEach-Object { Write-Output $_ }
}
exit $exitCode

# v25-B AutoLoopCore host test: compiles the ACTUAL AutoLoopCore.java (no Android runtime)
# and runs apply/idempotent/rollback/no-loop scenarios on the real40 fixture + real loop outputs.
# Usage (from repo root):  powershell -ExecutionPolicy Bypass -File docs\v25\loop\run_host_test.ps1
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$root = (Resolve-Path (Join-Path $here '..\..\..')).Path
$json = Join-Path $root 'xunjing\android\build-logs\v22-work\json-20231013.jar'
if (-not (Test-Path $json)) { $json = Join-Path $root 'xunjing\android\artifacts\v22.0.0-unified-world\scripts\hosttest\json-20231013.jar' }
$src = Join-Path $root 'xunjing\android\app\src\main\java\com\xunjing\slam\AutoLoopCore.java'
$harness = Join-Path $here 'AutoLoopHostTest.java'
$classes = Join-Path $here 'build\classes'
$evidence = Join-Path $here 'evidence\host'
$work = Join-Path $evidence 'work'
New-Item -ItemType Directory -Force -Path $classes, $evidence | Out-Null
& javac -encoding UTF-8 -cp $json -d $classes $src $harness
if ($LASTEXITCODE -ne 0) { throw "javac failed ($LASTEXITCODE)" }
& java -cp "$classes;$json" com.xunjing.slam.AutoLoopHostTest `
  (Join-Path $root 'xunjing\android\build-logs\v24-slam\fixtures\real40') `
  (Join-Path $root 'docs\v24\slam\evidence\real40') `
  $work
exit $LASTEXITCODE

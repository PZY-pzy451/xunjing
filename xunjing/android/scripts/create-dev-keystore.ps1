# Creates a DEV-ONLY self-signed release keystore outside the source tree.
# This key is for local/internal test APKs, NOT for production distribution.
#
# Usage (from any directory):
#   powershell -ExecutionPolicy Bypass -File xunjing/android/scripts/create-dev-keystore.ps1
param(
    [switch]$Force
)

$ErrorActionPreference = 'Stop'
$AndroidDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $AndroidDir '..\..')).Path
$KeyDir = Join-Path $WorkspaceRoot '.toolchains\keys'
$Store = Join-Path $KeyDir 'xunjing-release.jks'
$Keytool = if ($env:JAVA_HOME) { Join-Path $env:JAVA_HOME 'bin\keytool.exe' } else { (Get-Command keytool).Source }

New-Item -ItemType Directory -Force -Path $KeyDir | Out-Null
if ((Test-Path $Store) -and (-not $Force)) {
    Write-Host "Keystore already exists: $Store (use -Force to regenerate)"
    exit 0
}
if (-not $env:XUNJING_STORE_PASSWORD) { throw 'Set XUNJING_STORE_PASSWORD first. Use the same value for XUNJING_KEY_PASSWORD when building.' }
if (Test-Path $Store) { Remove-Item $Store -Force }

# Use the local development password for both PKCS12 entries.
$argsList = @(
    '-genkeypair', '-v',
    '-keystore', $Store,
    '-storetype', 'PKCS12',
    '-storepass', $env:XUNJING_STORE_PASSWORD,
    '-keypass', $env:XUNJING_STORE_PASSWORD,
    '-alias', 'xunjing',
    '-keyalg', 'RSA',
    '-keysize', '3072',
    '-validity', '10000',
    '-dname', 'CN=Xunjing Dev, OU=Android, O=Xunjing Project, L=Local, ST=Local, C=CN'
)
& $Keytool @argsList 2>&1 | ForEach-Object { "$_" } | Out-Host
if ($LASTEXITCODE -ne 0) { throw "keytool failed with exit code $LASTEXITCODE" }
Write-Host "Created dev-only keystore: $Store"

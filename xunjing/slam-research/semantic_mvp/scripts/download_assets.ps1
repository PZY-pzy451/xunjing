# Download the real pretrained weights, sample images and evaluation datasets.
# Run from semantic_mvp root:
#   powershell -ExecutionPolicy Bypass -File scripts/download_assets.ps1
#
# Sources (all fetched 2026-12-28):
#   - YOLOv8n / YOLO11n official Ultralytics weights (GitHub ultralytics/assets v8.3.0)
#   - bus.jpg / zidane.jpg from the Ultralytics repository assets
#   - COCO128 (Ultralytics assets v0.0.0; GPL-3.0 per its README; images from COCO train2017)
#   - COCO val2017 images + annotations_trainval2017 (optional; clean held-out eval subset)
# Note: the COCO val2017 zips are ~1GB; skip with -SkipVal if only COCO128 is needed.
param(
    [switch]$SkipVal,
    [switch]$SkipCoco128
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$root = Split-Path -Parent $PSScriptRoot
$cache = Join-Path $root '.cache'
New-Item -ItemType Directory -Force -Path (Join-Path $root 'models'), (Join-Path $root 'samples'), $cache | Out-Null

function Fetch($url, $dest) {
    if (Test-Path $dest) {
        $len = (Get-Item $dest).Length
        if ($len -gt 0) { Write-Host "exists: $dest ($len bytes)"; return }
    }
    Write-Host "downloading: $url"
    Invoke-WebRequest -Uri $url -OutFile $dest -TimeoutSec 900
    Write-Host "  saved $dest ($((Get-Item $dest).Length) bytes)"
}

# 1. Official pretrained weights (AGPL-3.0). Weights are exported to ONNX by scripts/export_models.py.
Fetch 'https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt' (Join-Path $root 'models/yolov8n.pt')
Fetch 'https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt' (Join-Path $root 'models/yolo11n.pt')

# 2. Real COCO sample images (Ultralytics repository assets).
Fetch 'https://raw.githubusercontent.com/ultralytics/ultralytics/main/ultralytics/assets/bus.jpg' (Join-Path $root 'samples/bus.jpg')
Fetch 'https://raw.githubusercontent.com/ultralytics/ultralytics/main/ultralytics/assets/zidane.jpg' (Join-Path $root 'samples/zidane.jpg')

# 3. COCO128 (128 real COCO images + YOLO labels).
if (-not $SkipCoco128) {
    $zip = Join-Path $cache 'coco128.zip'
    Fetch 'https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128.zip' $zip
    if (-not (Test-Path (Join-Path $root 'datasets/coco128/images'))) {
        Expand-Archive -Path $zip -DestinationPath (Join-Path $root 'datasets') -Force
    }
}

# 4. Optional COCO val2017 full images + instance annotations (clean held-out subset evaluation).
if (-not $SkipVal) {
    $valdir = Join-Path $cache 'coco_val'
    New-Item -ItemType Directory -Force -Path $valdir | Out-Null
    Fetch 'http://images.cocodataset.org/zips/val2017.zip' (Join-Path $valdir 'val2017.zip')
    Fetch 'http://images.cocodataset.org/annotations/annotations_trainval2017.zip' (Join-Path $valdir 'annotations_trainval2017.zip')
    # Do NOT expand the full 5000-image val2017.zip here. Run:
    #   python scripts/prepare_coco_val_mini.py --n 256
    # which extracts only the deterministic first-256-image subset and the val annotations.
    if (-not (Test-Path (Join-Path $valdir 'annotations/instances_val2017.json'))) {
        Add-Type -AssemblyName System.IO.Compression.FileSystem
        $zip = [System.IO.Compression.ZipFile]::OpenRead((Join-Path $valdir 'annotations_trainval2017.zip'))
        $entry = $zip.Entries | Where-Object { $_.FullName -eq 'annotations/instances_val2017.json' } | Select-Object -First 1
        if ($entry) {
            New-Item -ItemType Directory -Force -Path (Join-Path $valdir 'annotations') | Out-Null
            [System.IO.Compression.ZipFileExtensions]::ExtractToFile($entry, (Join-Path $valdir 'annotations/instances_val2017.json'), $true)
            Write-Host '  extracted annotations/instances_val2017.json'
        }
        $zip.Dispose()
    }
}
Write-Host 'assets ready.'

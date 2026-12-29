<#
.SYNOPSIS
    Phase 4F Run 3 — Windows RTX 3060 6 GB (DX12) Verification, Benchmark & Borderless Launch Suite.
.DESCRIPTION
    Runs:
      1. DX12 LLO bit-exact pixel parity (0 / 921,600, max_abs=0) vs d1110a5 / 2c4b2b6 baseline
      2. Quality Tier GPU scaling comparison (Low vs Medium vs High vs Ultra) at 1920x1080
      3. Full windowed 1920x1080 nominal (7.5,-58.9) & off-site (8.2,-58.9) --adaptive-warp benchmarks
         with synchronized 1 Hz nvidia-smi telemetry (GPU util, VRAM MiB, temperature, power)
      4. Optionally relaunches Cislunar (cislunar-ui-preview.exe) borderless fullscreen on desktop.
.PARAMETER PakDir
    Directory containing albedo_l0_l7.pak and height_l0_l8.pak.
.PARAMETER OutDir
    Output directory for logs and CSV telemetry.
.PARAMETER Run2LloBaseline
    Optional path to Run 1 (d1110a5) or Run 2 (2c4b2b6) DX12 llo.png for bit-exact 0/921,600 check.
.PARAMETER LaunchApp
    If specified, builds and launches Cislunar borderless fullscreen after benchmarks complete.
#>
param(
    [string]$PakDir = "$env:USERPROFILE\nova-c-im3-paks",
    [string]$OutDir = "bench_rtx3060_run3",
    [string]$Run2LloBaseline = "",
    [switch]$LaunchApp
)

$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$env:NOVA_TILES_PAK = $PakDir
$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
$env:NOVA_LOOKDEV_BACKEND = "dx12"

Write-Host "=== [1/4] Building release binaries (render + ui) ===" -ForegroundColor Cyan
cargo build --release -p render --bin lookdev_frame --bin lookdev_descent_live
cargo build --release -p ui --bin cislunar-ui-preview --bin phase4f_hud_captures

Write-Host "=== [2/4] DX12 LLO bit-exact parity (vs d1110a5 / 2c4b2b6 baseline) ===" -ForegroundColor Cyan
$lloOut = Join-Path $OutDir "rtx3060_dx12_llo.png"
& .\target\release\lookdev_frame.exe $lloOut assets llo
if ($Run2LloBaseline -and (Test-Path $Run2LloBaseline)) {
    python -c "
from PIL import Image
a = Image.open(r'$Run2LloBaseline').convert('RGB').tobytes()
b = Image.open(r'$lloOut').convert('RGB').tobytes()
diff = sum(1 for i in range(0, len(a), 3) if a[i:i+3] != b[i:i+3])
max_abs = max(abs(x-y) for x,y in zip(a,b))
print(f'RTX3060_DX12_LLO_PARITY (vs d1110a5/2c4b2b6): diff_px={diff} / {len(a)//3}, max_abs={max_abs}')
assert diff == 0, f'DX12 LLO parity failed: {diff}'
"
} else {
    Write-Host "NOTE: Pass -Run2LloBaseline <path_to_d1110a5_or_2c4b2b6_dx12_llo.png> to assert 0 / 921,600 bit-exact DX12 parity (step4c_llo.png predates Run 1 Depth32Float reversed-Z)." -ForegroundColor Yellow
}

Write-Host "=== [3/4] Quality Tier GPU scaling (Low / Medium / High / Ultra @ 1920x1080) ===" -ForegroundColor Cyan
foreach ($tier in @("low", "medium", "high", "ultra")) {
    foreach ($view in @("sunlit_orbital_horizon", "nobile")) {
        $png = Join-Path $OutDir "tier_${tier}_${view}.png"
        Write-Host "Rendering tier=$tier view=$view ..."
        & .\target\release\lookdev_frame.exe $png assets $view --tier $tier 2>&1 | Tee-Object -FilePath (Join-Path $OutDir "tier_${tier}_${view}.log")
    }
}

Write-Host "=== [4/4] Windowed 1920x1080 --adaptive-warp benchmarks + nvidia-smi ===" -ForegroundColor Cyan
$smiCsv = Join-Path $OutDir "nvidia_smi_1hz.csv"
$smiProc = Start-Process -FilePath "nvidia-smi" `
    -ArgumentList "--query-gpu=timestamp,utilization.gpu,memory.used,memory.total,temperature.gpu,power.draw --format=csv -l 1" `
    -RedirectStandardOutput $smiCsv -NoNewWindow -PassThru

try {
    Write-Host "--- Nominal site (7.5,-58.9) ---" -ForegroundColor Yellow
    & .\target\release\lookdev_descent_live.exe --adaptive-warp --assets assets --site 7.5,-58.9 `
        --out-dir (Join-Path $OutDir "nominal_7_5") --size 1920x1080 2>&1 | Tee-Object -FilePath (Join-Path $OutDir "nominal_7_5.log")

    Write-Host "--- Off-site (8.2,-58.9) ---" -ForegroundColor Yellow
    & .\target\release\lookdev_descent_live.exe --adaptive-warp --assets assets --site 8.2,-58.9 `
        --out-dir (Join-Path $OutDir "offsite_8_2") --size 1920x1080 2>&1 | Tee-Object -FilePath (Join-Path $OutDir "offsite_8_2.log")
} finally {
    if ($smiProc -and -not $smiProc.HasExited) {
        Stop-Process -Id $smiProc.Id -Force
    }
}

Write-Host "=== Done! Logs and nvidia-smi CSV written to $OutDir ===" -ForegroundColor Green

if ($LaunchApp) {
    Write-Host "=== Launching Cislunar borderless fullscreen on desktop ===" -ForegroundColor Cyan
    Start-Process -FilePath ".\target\release\cislunar-ui-preview.exe" -WorkingDirectory (Get-Location)
}

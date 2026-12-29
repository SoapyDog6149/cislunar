<#
.SYNOPSIS
    Phase 7 — Windows RTX 3060 6 GB (DX12) Verification, RCS/PV Audit, Earth-Phase & Capture Suite.
.DESCRIPTION
    Runs:
      1. Builds release assets-tooling, render, and ui binaries (incl. inspect_craft.exe, import_cea.exe & phase7_captures.exe)
      2. Audits `crafts/nova_c_im3` hardpoints, 12-deg RCS exhaust self-impingement (0 hits, full 6-DOF), and PV panel inventory
      3. DX12 LLO bit-exact pixel parity (0 / 921,600, max_abs=0) vs d1110a5 / 2c4b2b6 / 7c57642 / 6d8294b baseline
      4. Phase 7 1920x1080 (125% DPI) captures (VR900 0 deg & +5.5 deg TVC bell close-ups, clean F8-off launch,
         F8 outward-only RCS gizmos, Mission Config UTC + Artemis II preset, Artemis II Earth disc + DSN Popup +
         Earth lit pixel audit, Sensor Feed + Flight Computer windows, high-velocity crash flash & settled debris + modal)
         plus CEA anchor table & 200 Hz / 1000x CPU p50/p95 ms
      5. Full windowed 1920x1080 nominal (7.5,-58.9) & off-site (8.2,-58.9) --adaptive-warp benchmarks
         with synchronized 1 Hz nvidia-smi telemetry (GPU util, VRAM MiB, temperature, power)
      6. Optionally launches Cislunar borderless fullscreen on desktop.
.PARAMETER PakDir
    Directory containing albedo_l0_l7.pak and height_l0_l8.pak.
.PARAMETER OutDir
    Output directory for logs, captures, and CSV telemetry.
.PARAMETER Run2LloBaseline
    Optional path to Run 1/2/5/6 DX12 llo.png for bit-exact 0/921,600 parity check.
.PARAMETER LaunchApp
    If specified, launches Cislunar borderless fullscreen after benchmarks complete.
#>
param(
    [string]$PakDir = "$env:USERPROFILE\nova-c-im3-paks",
    [string]$OutDir = "bench_rtx3060_phase7",
    [string]$Run2LloBaseline = "",
    [switch]$LaunchApp
)

$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$env:NOVA_TILES_PAK = $PakDir
$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
$env:NOVA_LOOKDEV_BACKEND = "dx12"

Write-Host "=== [1/5] Building release binaries (assets-tooling + render + ui + phase7_captures) ===" -ForegroundColor Cyan
cargo build --release -p assets-tooling --bin inspect_craft --bin import_cea
cargo build --release -p render --bin lookdev_frame --bin lookdev_descent_live
cargo build --release -p ui --bin cislunar-ui-preview --bin phase7_captures

Write-Host "=== [2/5] Validating hardpoints, outward-only RCS self-impingement & PV inventory ===" -ForegroundColor Cyan
& .\target\release\inspect_craft.exe --model assets\lander\model.gltf --hardpoints crafts\nova_c_im3\hardpoints.toml --validate --audit-rcs-pv 2>&1 | Tee-Object -FilePath (Join-Path $OutDir "rcs_pv_audit.log")

Write-Host "=== [3/5] DX12 LLO bit-exact parity (vs d1110a5 / 2c4b2b6 / 7c57642 / 6d8294b baseline) ===" -ForegroundColor Cyan
$lloOut = Join-Path $OutDir "rtx3060_dx12_llo.png"
& .\target\release\lookdev_frame.exe $lloOut assets llo
if ($Run2LloBaseline -and (Test-Path $Run2LloBaseline)) {
    python -c "
from PIL import Image
a = Image.open(r'$Run2LloBaseline').convert('RGB').tobytes()
b = Image.open(r'$lloOut').convert('RGB').tobytes()
diff = sum(1 for i in range(0, len(a), 3) if a[i:i+3] != b[i:i+3])
max_abs = max(abs(x-y) for x,y in zip(a,b))
print(f'RTX3060_DX12_LLO_PARITY: diff_px={diff} / {len(a)//3}, max_abs={max_abs}')
assert diff == 0, f'DX12 LLO parity failed: {diff}'
"
} else {
    Write-Host "NOTE: Pass -Run2LloBaseline <path_to_dx12_llo_baseline.png> to assert 0 / 921,600 bit-exact DX12 parity." -ForegroundColor Yellow
}

Write-Host "=== [4/5] Phase 7 captures + CEA accuracy + Earth phase audit + 200 Hz / 1000x CPU p50/p95 ms ===" -ForegroundColor Cyan
$capDir = Join-Path $OutDir "phase7_captures"
& .\target\release\phase7_captures.exe --out-dir $capDir 2>&1 | Tee-Object -FilePath (Join-Path $OutDir "phase7_captures.log")

Write-Host "=== [5/5] Windowed 1920x1080 --adaptive-warp benchmarks + nvidia-smi ===" -ForegroundColor Cyan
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

Write-Host "=== Done! Logs, Phase 7 captures, RCS/PV audit, Earth-phase audit, and nvidia-smi CSV written to $OutDir ===" -ForegroundColor Green

if ($LaunchApp) {
    Write-Host "=== Launching Cislunar borderless fullscreen on desktop ===" -ForegroundColor Cyan
    Start-Process -FilePath ".\target\release\cislunar-ui-preview.exe" -WorkingDirectory (Get-Location)
}

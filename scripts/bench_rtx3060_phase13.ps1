# Phase 13 RTX 3060 6 GB DX12 Benchmark (1920x1080, High tier, .pak-only)
# Usage: .\scripts\bench_rtx3060_phase13.ps1
# Covers NAC-vs-baseline FPS and Phase 13 DX12 timings when the laptop is free.
$ErrorActionPreference = "Stop"

$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
if (-not $env:NOVA_TILES_PAK) {
    $env:NOVA_TILES_PAK = "assets\paks"
}
if (-not $env:CISLUNAR_PAK_DIR) {
    $env:CISLUNAR_PAK_DIR = $env:NOVA_TILES_PAK
}

Write-Host "=== Building release Phase 13 capture tools + lookdev_frame (DX12) ==="
cargo build --release -p render --bin lookdev_frame --bin phase13_captures -p ui --bin phase13_ui_captures
if ($LASTEXITCODE -ne 0) { throw "cargo build failed" }

$OutDir = "phase13_rtx3060_bench"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

Write-Host "=== Running Phase 13 lookdev captures (RG-01 NAC, annotated Nova-C, rigging, CPU) ==="
.\target\release\phase13_captures.exe $OutDir
if ($LASTEXITCODE -ne 0) { throw "phase13_captures failed" }

Write-Host "=== Running Phase 13 UI captures (Mission Config + Avionics/FDIR) ==="
.\target\release\phase13_ui_captures.exe $OutDir
if ($LASTEXITCODE -ne 0) { throw "phase13_ui_captures failed" }

Write-Host "=== Running DX12 llo parity frame ==="
.\target\release\lookdev_frame.exe "$OutDir\phase13_dx12_llo.png" assets llo
if ($LASTEXITCODE -ne 0) { throw "lookdev_frame llo failed" }

Write-Host "=== Optional: NAC-vs-baseline FPS sample via lookdev_frame CloseField ==="
$fpsLog = Join-Path $OutDir "nac_vs_baseline_fps.txt"
"Phase 13 DX12 FPS placeholder — fill from PresentMon / HUD while running:" | Out-File -FilePath $fpsLog -Encoding utf8
"1) Baseline: set CISLUNAR_DISABLE_NAC=1, run descent at Reiner Gamma 1920x1080 High" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"2) NAC: unset CISLUNAR_DISABLE_NAC, same camera, compare p95 frame ms (target p95 <= 28.5 ms / >= 35 FPS)" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"3) VRAM < 5120 MiB" | Out-File -FilePath $fpsLog -Append -Encoding utf8

Write-Host "Done. Inspect $OutDir\cpu_timing_summary.txt and $fpsLog."
Write-Host "Target: hardware SoA p95 < 1.0 ms; DX12 1080p p95 <= 28.5 ms (>= 35 FPS)."

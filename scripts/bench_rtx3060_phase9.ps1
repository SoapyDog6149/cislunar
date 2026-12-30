# Phase 9 RTX 3060 6 GB DX12 >= 35 FPS Floor Benchmark (1920x1080, High tier, .pak-only)
# Usage: .\scripts\bench_rtx3060_phase9.ps1
$ErrorActionPreference = "Stop"

$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
if (-not $env:NOVA_TILES_PAK) {
    $env:NOVA_TILES_PAK = "assets\paks"
}

Write-Host "=== Building release phase9_captures & lookdev_frame (DX12) ==="
cargo build --release -p render --bin lookdev_frame -p ui --bin phase9_captures

$OutDir = "phase9_rtx3060_bench"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

Write-Host "=== Running 1080p Phase 9 captures + timing sweep (14,503 km, 15 km, terminal/crash) ==="
.\target\release\phase9_captures.exe $OutDir

Write-Host "=== Running DX12 llo parity frame ==="
.\target\release\lookdev_frame.exe "$OutDir\phase9_dx12_llo.png" assets llo

Write-Host "Done. Inspect $OutDir\timing_summary.txt for p50/p95 frame times (target p95 <= 28.5 ms / >= 35 FPS)."

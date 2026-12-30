# Phase 10 RTX 3060 6 GB DX12 >= 35 FPS Floor Benchmark (1920x1080, High tier, .pak-only)
# Usage: .\scripts\bench_rtx3060_phase10.ps1
$ErrorActionPreference = "Stop"

$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
if (-not $env:NOVA_TILES_PAK) {
    $env:NOVA_TILES_PAK = "assets\paks"
}

Write-Host "=== Building release phase10_captures, mc_dispersal & lookdev_frame (DX12) ==="
cargo build --release -p render --bin lookdev_frame -p ui --bin phase10_captures --bin mc_dispersal

$OutDir = "phase10_rtx3060_bench"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

Write-Host "=== Running 1080p Phase 10 captures + timing sweep (Apollo Earth, Map Maneuver/NRHO/3-sigma, 3D Cockpit, Yocto, Crash) ==="
.\target\release\phase10_captures.exe $OutDir

Write-Host "=== Running 1,000-run headless Monte Carlo dispersal ==="
.\target\release\mc_dispersal.exe -n 1000 --seed 20261001 --out-dir "$OutDir\mc_1000"

Write-Host "=== Running DX12 llo parity frame ==="
.\target\release\lookdev_frame.exe "$OutDir\phase10_dx12_llo.png" assets llo

Write-Host "Done. Inspect $OutDir\timing_summary.txt for p50/p95 frame times (target p95 <= 28.5 ms / >= 35 FPS) and VRAM < 5.0 GiB."

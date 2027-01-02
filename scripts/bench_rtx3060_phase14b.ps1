# Phase 14b RTX 3060 6 GB DX12 Benchmark (1920x1080, High tier, .pak-only)
# Usage: .\scripts\bench_rtx3060_phase14b.ps1
# Covers Phase 13 NAC + Phase 14a GUI + Phase 14b Earth LEO volumetric clouds & reentry VFX + DX12 LLO parity.
$ErrorActionPreference = "Stop"

$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
if (-not $env:NOVA_TILES_PAK) {
    $env:NOVA_TILES_PAK = "assets\paks"
}
if (-not $env:CISLUNAR_PAK_DIR) {
    $env:CISLUNAR_PAK_DIR = $env:NOVA_TILES_PAK
}

Write-Host "=== Building release Phase 14b capture/bench tools (DX12) ===" -ForegroundColor Cyan
cargo build --release --offline -p render --bin lookdev_frame --bin phase14b_captures -p assets-tooling --bin inspect_craft --bin pack_earth_tiles
if ($LASTEXITCODE -ne 0) { throw "cargo build failed" }

$OutDir = "phase14b_rtx3060_bench"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

Write-Host "=== [1/4] Baking Apollo CM & Nova-C aero_lut + validating schematics ===" -ForegroundColor Cyan
foreach ($craft in @("nova_c", "nova_c_yocto", "apollo_lm_block2", "apollo_cm_test")) {
    .\target\release\inspect_craft.exe --craft $craft --validate-schematics
    if ($LASTEXITCODE -ne 0) { throw "schematic validation failed for $craft" }
}

Write-Host "=== [2/4] Running Phase 14b 8x 1080p captures (Earth clouds, reentry VFX, explosions, splashdown) ===" -ForegroundColor Cyan
.\target\release\phase14b_captures.exe $OutDir
if ($LASTEXITCODE -ne 0) { throw "phase14b_captures failed" }

Write-Host "=== [3/4] Running DX12 LLO parity frame (Earth stack strictly gated OFF) ===" -ForegroundColor Cyan
Remove-Item Env:NOVA_TILES_PAK -ErrorAction SilentlyContinue
.\target\release\lookdev_frame.exe "$OutDir\phase14b_dx12_llo.png" assets llo
if ($LASTEXITCODE -ne 0) { throw "lookdev_frame llo failed" }

Write-Host "=== [4/4] Recording RTX 3060 target thresholds ===" -ForegroundColor Cyan
$fpsLog = Join-Path $OutDir "phase14b_rtx3060_targets.txt"
"Phase 14b DX12 RTX 3060 6 GB Benchmark Checklist (1920x1080, 125% DPI, High tier):" | Out-File -FilePath $fpsLog -Encoding utf8
"- Phase 13 NAC descent FPS: target >= 35 FPS (p95 <= 28.5 ms)" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"- Phase 14a HMI flight deck overhead: target < 1.5 ms" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"- Phase 14b Earth LEO volumetric clouds (half-res 960x540 + temporal): target <= 9 ms" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"- Phase 14b Reentry plasma + volumetric explosions: target <= 2.5 ms" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"- Earth Stack VRAM budget: <= 1,024 MiB (~268.65 MiB nominal)" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"- Total RTX 3060 VRAM: < 5,120 MiB" | Out-File -FilePath $fpsLog -Append -Encoding utf8
"- DX12 LLO parity: 0 / 921,600 (max_abs = 0)" | Out-File -FilePath $fpsLog -Append -Encoding utf8

Write-Host "Done. Outputs written to $OutDir\" -ForegroundColor Green

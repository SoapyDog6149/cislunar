# Step 10 — RTX 3060 Laptop Hardware GPU Verification Runbook

> **Status:** ON HOLD awaiting local clone, asset installation, and explicit user go-ahead.
> Do **not** run `llvmpipe` as Step 10 and do **not** merge `phase3-visual` to `main` until Step 10 passes on hardware GPU.

---

## 1. Prerequisites (Windows 10/11 PowerShell)

1. **Git**: `winget install Git.Git`
2. **Rust toolchain** (MSVC): `winget install Rustlang.Rustup` (plus Visual Studio C++ Build Tools if not already installed)
3. **NVIDIA Game Ready / Studio Driver** (up-to-date DX12 driver for RTX 3060 Laptop GPU)
4. **Disk space**: ~25 GiB free for the two `.pak` archives + ~4 GiB for Cargo release artifacts

---

## 2. Clone `phase3-visual` & Install Runtime Assets

All small runtime assets (`assets/lander/`, `assets/lunar/micro_regolith/`, `assets/earth/`, `assets/stars/bsc5.dat.gz`, `assets/lunar/global/ldem_64/`) are tracked in Git. Only the two large `.pak` tile pyramids live outside Git:

- **Google Drive folder:** `My Drive > cislunar > phase3-visual-paks`
  - Folder ID: `11P8RavvRqZkQlyFePlIyJhkNrlAyr2Qa`
  - URL: https://drive.google.com/drive/folders/11P8RavvRqZkQlyFePlIyJhkNrlAyr2Qa
- **Required files:**
  - `height_l0_l8.pak` — `19100308727` bytes (`17.789 GiB`, `524286` tiles, SHA-256 `cc6334144f1e9aa45e1e9182a73128994652be653978a0d02efabbae8e6bcc27`)
  - `albedo_l0_l7.pak` — `3284298769` bytes (`3.059 GiB`, `131070` tiles, SHA-256 `57bdce8a0405b6d1ed93f9fd88a5a8b46ee122f6ebe34306ea6de95d25f58b65`)

```powershell
# 1. Clone the branch
git clone -b phase3-visual https://github.com/SoapyDog6149/nova-c-im3.git
cd nova-c-im3

# 2. Assemble & verify the .pak files (from local download folder or Google Drive folder ID)
# Option A: From manually downloaded folder (supports direct .pak or split *.pak.part* chunks)
.\scripts\setup_assets.ps1 -SourceDir "C:\Users\<you>\Downloads\phase3-visual-paks" -TargetDir "D:\nova-c-im3-paks" -SetUserEnv

# Option B: Pull directly from Google Drive (requires rclone or gdown on PATH)
.\scripts\setup_assets.ps1 -DriveFolderId "11P8RavvRqZkQlyFePlIyJhkNrlAyr2Qa" -TargetDir "D:\nova-c-im3-paks" -SkipIfVerified -SetUserEnv

# 3. Set NOVA_TILES_PAK in the current PowerShell session
$env:NOVA_TILES_PAK = "D:\nova-c-im3-paks"
$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
```

---

## 3. Release Build & `.pak` Integrity / Decode Benchmark (Windows DX12)

```powershell
# Build release binaries
cargo build --release --bin lookdev_frame --bin pak_tiles

# Verify all tests pass under .pak-only mode on Windows
cargo test --workspace

# Full NVPK decode verification + Windows mmap/worker-pool latency benchmark
.\target\release\pak_tiles.exe verify "$env:NOVA_TILES_PAK\height_l0_l8.pak"
.\target\release\pak_tiles.exe verify "$env:NOVA_TILES_PAK\albedo_l0_l7.pak"
.\target\release\pak_tiles.exe bench  "$env:NOVA_TILES_PAK\height_l0_l8.pak" --samples 2000 --workers 4
.\target\release\pak_tiles.exe bench  "$env:NOVA_TILES_PAK\albedo_l0_l7.pak" --samples 2000 --workers 4
```

---

## 4. Continuous Descent Profile Capture (`100 km -> 12 km -> 50 m -> touchdown -> cutoff`)

```powershell
New-Item -ItemType Directory -Path "step10_rtx3060" -Force | Out-Null

$views = @(
  @{ view = "llo";                 out = "step10_rtx3060\01_llo_100km.png" },
  @{ view = "near_lowsun_upright"; out = "step10_rtx3060\02_near_12km_lowsun.png" },
  @{ view = "close";               out = "step10_rtx3060\03_close_descent.png" },
  @{ view = "boulder_field";       out = "step10_rtx3060\04_boulder_field.png" },
  @{ view = "descent_pri_10m";     out = "step10_rtx3060\05_pri_10m.png" },
  @{ view = "descent_pri_2m";      out = "step10_rtx3060\06_pri_2m.png" },
  @{ view = "descent_pri_cutoff";  out = "step10_rtx3060\07_touchdown_cutoff.png" },
  @{ view = "pad_crosslit";        out = "step10_rtx3060\08_pad_crosslit.png" },
  @{ view = "pad";                 out = "step10_rtx3060\09_pad.png" }
)

foreach ($v in $views) {
  Write-Host "=== Rendering $($v.view) ===" -ForegroundColor Cyan
  Measure-Command {
    .\target\release\lookdev_frame.exe $v.out assets $v.view 2>&1 |
      Tee-Object -FilePath "step10_rtx3060\$($v.view).log"
  } | Select-Object TotalMilliseconds
}

# Also verify High tier (16x hardware anisotropy) on pad_crosslit & boulder_field
$env:NOVA_LOOKDEV_TIER = "high"
.\target\release\lookdev_frame.exe step10_rtx3060\10_pad_crosslit_high.png assets pad_crosslit 2>&1 | Tee-Object step10_rtx3060\pad_crosslit_high.log
.\target\release\lookdev_frame.exe step10_rtx3060\11_boulder_field_high.png assets boulder_field 2>&1 | Tee-Object step10_rtx3060\boulder_field_high.log
Remove-Item Env:NOVA_LOOKDEV_TIER
```

---

## 5. Exact Metrics & Checks to Capture for Step 10 Sign-Off

1. **GPU Adapter & Backend:** Confirm log reports `NVIDIA GeForce RTX 3060 Laptop GPU` on `Dx12` (not WARP/llvmpipe).
2. **Hardware Anisotropic Filtering:** Record `sampler anisotropy: tier=... requested=... adapter_cap=... active=...` (expect `8x` Medium, `16x` High) and verify grazing midground regolith at `10 m / 25 m / 50 m / 100 m` is crisp with zero blur shelf.
3. **Frame & Decode Timing:** Record wall time / frame times (`p50 / p95 / p99`), peak GPU VRAM and host RAM (Task Manager / `nvidia-smi`), and `.pak` worker-pool page-in latency (`mean / p50 / p95 / p99` in `us` from `pak_tiles bench`).
4. **Visual & Parity Checks:**
   - `01_llo_100km.png` vs `assets/lookdev/step4c/step4c_llo.png` (verify near-zero/bit-exact DX12 parity).
   - Zero geomorph seam pop across `100 km -> 12 km -> close`.
   - Zero 2-cascade CSM shadow shimmer, zero yellow-tank/hull acne, grounded 15-deg shadows on `pad_crosslit` & `cutoff`.
   - Smooth PRI transition (`10 m` soft parabolic plume -> `2 m` billowing dust veil engulfing footpads -> `cutoff` clean clear-out).
   - Windows `memmap2::Mmap` file-sharing & long-path stability in `pak.rs`.

---

## 6. Windows DX12 `DynamicDxc` DLL Requirement & MP4 Recording Notes

1. **Matching Windows SDK DXC DLL pair (`1.8.2502.11`):**
   - `crates/render/src/gpu.rs` configures `wgpu::Dx12Compiler::DynamicDxc` on Windows because FXC fails with `X3511` (unable to unroll `tor_albedo`).
   - Place the matching **Windows SDK 10.0.26100** `dxcompiler.dll` and `dxil.dll` (**version `1.8.2502.11`**) beside `target\release\lookdev_descent_live.exe` (and `lookdev_frame.exe`).
   - **Pitfall:** Do **not** mix `dxcompiler.dll` `1.8.2502.11` with an older `dxil.dll` (such as `101.6.2112.13`), which surfaces as a cryptic `Device(Lost)` during pipeline creation. On startup, `GpuContext::init()` prints the resolved DLL paths (or a warning if either DLL is missing).

2. **`Mp4Recorder` stderr logging & muxing already-saved PNGs:**
   - `lookdev_descent_live` redirects `ffmpeg` stderr to `<out_dir>/ffmpeg_stderr.log` (never an unread pipe) so `Mp4Recorder::finish()` drops `stdin` and finalizes `descent_live.mp4` cleanly with an intact `moov` atom (`-movflags +faststart`).
   - To mux an existing sequence of PNG frames (`frames/frame_0000.png` .. `frame_0035.png`) into an H.264 MP4 manually:
     ```powershell
     ffmpeg -y -framerate 6 -i step10_live\frames\frame_%04d.png -c:v libx264 -pix_fmt yuv420p -preset veryfast -crf 18 -movflags +faststart step10_live\descent_live.mp4
     ffprobe -v error -show_entries format=duration,size,nb_streams -show_entries stream=codec_name,width,height,nb_frames -of default=noprint_wrappers=1 step10_live\descent_live.mp4
     ```

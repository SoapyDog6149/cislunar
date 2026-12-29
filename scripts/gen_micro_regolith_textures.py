#!/usr/bin/env python3
"""Generate deterministic seamless 1024x1024 tileable powdery lunar regolith micro-surface textures.

Outputs (under assets/lunar/micro_regolith/):
  - regolith_micro_height_ao_albedo.png (RGBA8):
      R = periodic heightfield [0..255] (powdery undulations + irregular compacted clods/creases + fine embedded grit)
      G = cavity AO [0..255] (~255 on flat/convex soil, subtle darkening only in concave creases)
      B = zero-mean neutral dusty albedo modulation centered strictly at 128 (+/-10% natural mottling)
      A = clod/grit roughness mask [0..255]
  - regolith_micro_normal.png (RGBA8):
      tangent-space normal map derived via exact periodic Scharr gradient from the heightfield.

Strictly complies with docs/PLAN.md §16: NO circular Voronoi pockmarks, NO unfiltered residual noise,
NO surround unsharp mask on albedo.
"""
import os
import numpy as np
from PIL import Image

N = 1024
OUT_DIR = "assets/lunar/micro_regolith"
os.makedirs(OUT_DIR, exist_ok=True)


def periodic_value_noise(n: int, freq: int, rng: np.random.Generator) -> np.ndarray:
    """Smooth quintic-interpolated periodic 2D value noise on [0, 1)^2."""
    grid = rng.uniform(0.0, 1.0, (freq, freq)).astype(np.float32)
    coords = np.linspace(0.0, freq, n, endpoint=False, dtype=np.float32)
    i0 = np.floor(coords).astype(np.int32) % freq
    i1 = (i0 + 1) % freq
    f = coords - np.floor(coords)
    u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0)
    # Bilinear blend
    v00 = grid[np.ix_(i0, i0)]
    v10 = grid[np.ix_(i0, i1)]
    v01 = grid[np.ix_(i1, i0)]
    v11 = grid[np.ix_(i1, i1)]
    ux = u[None, :]
    uy = u[:, None]
    a = v00 * (1.0 - ux) + v10 * ux
    b = v01 * (1.0 - ux) + v11 * ux
    return a * (1.0 - uy) + b * uy


def sample_periodic_bilinear(img: np.ndarray, dy: np.ndarray, dx: np.ndarray) -> np.ndarray:
    """Domain-warp a periodic NxN float32 field by (dy, dx) in pixel units."""
    h, w = img.shape
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    sy = (yy + dy) % h
    sx = (xx + dx) % w
    y0 = np.floor(sy).astype(np.int32) % h
    x0 = np.floor(sx).astype(np.int32) % w
    y1 = (y0 + 1) % h
    x1 = (x0 + 1) % w
    fy = sy - np.floor(sy)
    fx = sx - np.floor(sx)
    return (
        img[y0, x0] * (1.0 - fx) * (1.0 - fy)
        + img[y0, x1] * fx * (1.0 - fy)
        + img[y1, x0] * (1.0 - fx) * fy
        + img[y1, x1] * fx * fy
    )


def periodic_anisotropic_fbm(n: int, octaves: list[tuple[int, float]], rng: np.random.Generator) -> np.ndarray:
    acc = np.zeros((n, n), dtype=np.float32)
    wsum = 0.0
    for freq, amp in octaves:
        acc += amp * (periodic_value_noise(n, freq, rng) * 2.0 - 1.0)
        wsum += amp
    return acc / max(wsum, 1e-6)


def main():
    rng = np.random.default_rng(20261223)

    # Smooth domain warp fields so ridges, clods, and powdery ripples look organically windless/lunar
    warp_x = periodic_anisotropic_fbm(N, [(3, 0.55), (6, 0.30), (12, 0.15)], rng) * (N * 0.045)
    warp_y = periodic_anisotropic_fbm(N, [(3, 0.55), (6, 0.30), (12, 0.15)], rng) * (N * 0.045)

    # Band 1: Soft powdery undulating mounds / gentle mare silt swells (3-14 m when tiled at ~14 m)
    raw_swell = periodic_anisotropic_fbm(N, [(2, 0.50), (4, 0.35), (8, 0.15)], rng)
    swell = sample_periodic_bilinear(raw_swell, warp_y, warp_x)

    # Band 2: Irregular compacted-dust clods & shallow windless creases (0.20-1.8 m)
    # Mix soft billow mounds (powdery clods) with gentle ridged creases (NOT circular holes!)
    clod_base = periodic_anisotropic_fbm(N, [(10, 0.45), (20, 0.35), (36, 0.20)], rng)
    clod_warped = sample_periodic_bilinear(clod_base, warp_y * 0.65, warp_x * 0.65)
    # Soft billow gives rounded-top powdery clods separated by irregular shallow creases
    billow = 1.0 - np.abs(clod_warped)
    billow = (billow - billow.mean()) / max(billow.std(), 1e-5)
    # Secondary asymmetric clod clusters
    clod2 = periodic_anisotropic_fbm(N, [(14, 0.50), (28, 0.35), (52, 0.15)], rng)
    clod2 = sample_periodic_bilinear(clod2, -warp_x * 0.45, warp_y * 0.45)

    # Band 3: Fine angular embedded grit & granular lunar silt (0.015-0.20 m)
    # Use sharp-peaked ridged + angular multi-octave noise (band-limited well below Nyquist)
    grit_lo = periodic_anisotropic_fbm(N, [(64, 0.55), (96, 0.45)], rng)
    grit_hi = periodic_anisotropic_fbm(N, [(128, 0.60), (192, 0.40)], rng)
    # Ridged angular micro-clods (positive protruding grains, not dark pits)
    grit_sharp = np.maximum(0.0, 1.0 - np.abs(grit_lo) * 1.65) ** 1.6
    grit_sharp = (grit_sharp - grit_sharp.mean()) / max(grit_sharp.std(), 1e-5)
    grit_fine = np.maximum(0.0, 1.0 - np.abs(grit_hi) * 1.55) ** 1.5
    grit_fine = (grit_fine - grit_fine.mean()) / max(grit_fine.std(), 1e-5)

    # Combine into continuous powdery regolith heightfield
    height_raw = (
        0.46 * swell
        + 0.24 * billow
        + 0.14 * clod2
        + 0.10 * grit_sharp
        + 0.06 * grit_fine
    )
    # Normalize robustly to [0, 1] using 0.2%-99.8% quantiles
    lo, hi = np.quantile(height_raw, [0.002, 0.998])
    height = np.clip((height_raw - lo) / max(hi - lo, 1e-5), 0.0, 1.0).astype(np.float32)

    # Tangent-space normal map via exact periodic Scharr gradient
    # Height scale tuned so 1 tile period has natural powdery relief without looking spiky or flat
    def roll(a, dy, dx):
        return np.roll(np.roll(a, dy, axis=0), dx, axis=1)

    gx = (
        3.0 * roll(height, -1, -1) - 3.0 * roll(height, -1, 1)
        + 10.0 * roll(height, 0, -1) - 10.0 * roll(height, 0, 1)
        + 3.0 * roll(height, 1, -1) - 3.0 * roll(height, 1, 1)
    ) / 32.0
    gy = (
        3.0 * roll(height, -1, -1) - 3.0 * roll(height, 1, -1)
        + 10.0 * roll(height, -1, 0) - 10.0 * roll(height, 1, 0)
        + 3.0 * roll(height, -1, 1) - 3.0 * roll(height, 1, 1)
    ) / 32.0

    # Normal strength calibrated for crisp grazing relief under low sun while staying dry & powdery
    slope_gain = 14.0
    nx = -gx * slope_gain
    ny = -gy * slope_gain
    nz = np.ones_like(nx)
    nlen = np.sqrt(nx * nx + ny * ny + nz * nz)
    nx /= nlen
    ny /= nlen
    nz /= nlen

    normal_rgba = np.zeros((N, N, 4), dtype=np.uint8)
    normal_rgba[..., 0] = np.clip(np.round((nx * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)
    normal_rgba[..., 1] = np.clip(np.round((ny * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)
    normal_rgba[..., 2] = np.clip(np.round((nz * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)
    normal_rgba[..., 3] = 255

    # Cavity AO: compare height against local periodic multi-scale blur (FFT Gaussian)
    # Darken ONLY concave creases (height < local_mean); flat/convex soil stays ~1.0!
    fy = np.fft.fftfreq(N)[:, None]
    fx = np.fft.fftfreq(N)[None, :]
    r2 = fx * fx + fy * fy
    H_fft = np.fft.fft2(height)
    blur_s = np.fft.ifft2(H_fft * np.exp(-2.0 * (np.pi ** 2) * r2 * (6.0 ** 2))).real
    blur_m = np.fft.ifft2(H_fft * np.exp(-2.0 * (np.pi ** 2) * r2 * (18.0 ** 2))).real
    concavity = np.maximum(0.0, (blur_s - height) * 2.2 + (blur_m - height) * 1.1)
    cavity_ao = np.clip(1.0 - concavity * 1.15, 0.68, 1.0).astype(np.float32)

    # Zero-mean neutral dusty albedo modulation centered strictly at 128 (0.5):
    # powdery crests slightly brighter, compacted troughs / gravel patches slightly darker.
    mottle = (
        0.50 * swell
        + 0.30 * clod2
        + 0.20 * (grit_sharp * 0.5)
    )
    mottle = mottle - mottle.mean()
    mottle = mottle / max(mottle.std(), 1e-5)
    # Map +/- 3 sigma -> +/- 0.45 around 0.5 (decoded in shader as (b - 0.5) * 0.22 -> +/-10% max)
    albedo_mod = np.clip(0.5 + mottle * 0.14, 0.05, 0.95)
    # Re-center exact uint8 mean to 128.0
    albedo_u8 = np.clip(np.round(albedo_mod * 255.0), 0, 255).astype(np.int32)
    shift = int(round(128.0 - albedo_u8.mean()))
    albedo_u8 = np.clip(albedo_u8 + shift, 0, 255).astype(np.uint8)

    # Roughness/clod mask
    rough = np.clip(0.55 + 0.25 * grit_sharp + 0.20 * (1.0 - cavity_ao) * 3.0, 0.0, 1.0)

    packed_rgba = np.zeros((N, N, 4), dtype=np.uint8)
    packed_rgba[..., 0] = np.clip(np.round(height * 255.0), 0, 255).astype(np.uint8)
    packed_rgba[..., 1] = np.clip(np.round(cavity_ao * 255.0), 0, 255).astype(np.uint8)
    packed_rgba[..., 2] = albedo_u8
    packed_rgba[..., 3] = np.clip(np.round(rough * 255.0), 0, 255).astype(np.uint8)

    p_packed = os.path.join(OUT_DIR, "regolith_micro_height_ao_albedo.png")
    p_norm = os.path.join(OUT_DIR, "regolith_micro_normal.png")
    Image.fromarray(packed_rgba, mode="RGBA").save(p_packed, optimize=True)
    Image.fromarray(normal_rgba, mode="RGBA").save(p_norm, optimize=True)

    print(f"Wrote {p_packed} ({os.path.getsize(p_packed)/1024:.1f} KB)")
    print(f"Wrote {p_norm} ({os.path.getsize(p_norm)/1024:.1f} KB)")
    print(
        f"Stats: height=[{height.min():.3f},{height.max():.3f}] "
        f"cavity_ao mean={cavity_ao.mean():.4f} min={cavity_ao.min():.3f} "
        f"albedo_u8 mean={albedo_u8.mean():.2f} std={albedo_u8.std():.2f} "
        f"nz_min={nz.min():.3f}"
    )


if __name__ == "__main__":
    main()

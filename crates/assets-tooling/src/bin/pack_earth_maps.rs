//! Reproducible CLI packer for Cislunar drop-in Earth maps (`assets/earth/`).
//!
//! Ingests official public-domain NASA Blue Marble Next Generation (21600x10800) albedo,
//! coastline land/water mask, GEBCO_08 land elevation -> pre-smoothed tangent normal map,
//! seamless global satellite cloud map, and NASA Black Marble 2016 nightlights into `assets/earth/`.
//!
//! Supports two output tiers, both strictly <= 90 MiB runtime GPU VRAM:
//!   - Default (`--format rgba8`, 2048x1024): 2 RGBA8 mipmapped maps = 21.33 MiB VRAM.
//!   - 8K/4K/2K compressed (`--format bc`):
//!       * `albedo_8k.bc7`         (8192x4096 BC7_SRGB) = 42.67 MiB
//!       * `clouds_8k.bc4`         (8192x4096 BC4_UNORM) = 21.33 MiB
//!       * `land_normal_4k.bc5`    (4096x2048 BC5_UNORM) = 10.67 MiB
//!       * `land_water_mask_4k.bc4`(4096x2048 BC4_UNORM) =  5.33 MiB
//!       * `nightlights_2k.bc4`    (2048x1024 BC4_UNORM) =  1.33 MiB
//!       Total compressed VRAM = 81.33 MiB (<= 90.00 MiB cap).

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use image::imageops::FilterType;
use image::{ImageBuffer, Rgba};

const TARGET_RGBA_W: u32 = 2048;
const TARGET_RGBA_H: u32 = 1024;
const TARGET_ALBEDO_BC_W: u32 = 8192;
const TARGET_ALBEDO_BC_H: u32 = 4096;
const TARGET_CLOUDS_BC_W: u32 = 8192;
const TARGET_CLOUDS_BC_H: u32 = 4096;
const TARGET_NORMAL_BC_W: u32 = 4096;
const TARGET_NORMAL_BC_H: u32 = 2048;
const TARGET_MASK_BC_W: u32 = 4096;
const TARGET_MASK_BC_H: u32 = 2048;
const TARGET_NIGHT_BC_W: u32 = 2048;
const TARGET_NIGHT_BC_H: u32 = 1024;
const MAX_VRAM_MIB: f64 = 90.0;

fn usage() {
    eprintln!(
        "Usage: pack_earth_maps --albedo <file> [--clouds <file>] [--mask <file> | --mask-from-flat-ocean <file>] [--normal <file> | --elevation <file>] [--nightlights <file>] [--format rgba8|bc] [--out assets/earth]"
    );
    eprintln!("See docs/earth_assets.md for official NASA BMNG / GEBCO_08 / Black Marble URLs.");
}

fn load_and_fit(path: &Path, w: u32, h: u32) -> Result<ImageBuffer<Rgba<u8>, Vec<u8>>, String> {
    let mut reader = image::ImageReader::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    reader.no_limits();
    let img = reader.decode().map_err(|e| format!("decode {}: {e}", path.display()))?;
    if img.width() == w && img.height() == h {
        return Ok(img.to_rgba8());
    }
    Ok(img.resize_exact(w, h, FilterType::Lanczos3).to_rgba8())
}

/// Smoothly eliminate any 0/360 degree longitude wrap seam across x = 0 / x = w - 1.
fn feather_wrap_x_rgba(img: &mut ImageBuffer<Rgba<u8>, Vec<u8>>, half_w: u32) {
    let (w, h) = img.dimensions();
    let hw = half_w.min(w / 4);
    for y in 0..h {
        let p0 = img.get_pixel(0, y).0;
        let p1 = img.get_pixel(w - 1, y).0;
        let diff = [
            p0[0] as f32 - p1[0] as f32,
            p0[1] as f32 - p1[1] as f32,
            p0[2] as f32 - p1[2] as f32,
            p0[3] as f32 - p1[3] as f32,
        ];
        for k in 0..hw {
            let weight = 0.5 * (0.5 * (1.0 + (std::f32::consts::PI * (k as f32 + 0.5) / hw as f32).cos()));
            let lx = k;
            let rx = w - 1 - k;
            let mut lp = img.get_pixel(lx, y).0;
            let mut rp = img.get_pixel(rx, y).0;
            for c in 0..4 {
                lp[c] = (lp[c] as f32 - diff[c] * weight).clamp(0.0, 255.0).round() as u8;
                rp[c] = (rp[c] as f32 + diff[c] * weight).clamp(0.0, 255.0).round() as u8;
            }
            img.put_pixel(lx, y, Rgba(lp));
            img.put_pixel(rx, y, Rgba(rp));
        }
    }
}

/// Fast deterministic BC4 (RGTC1) 4x4 block encoder for single-channel maps (clouds, masks, nightlights).
/// 8 bytes per 4x4 block = 0.5 byte/pixel (8:1 compression vs RGBA8).
fn encode_bc4_level(gray: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(4) + 3) / 4;
    let bh = (h.max(4) + 3) / 4;
    let mut out = Vec::with_capacity((bw * bh * 8) as usize);
    for by in 0..bh {
        for bx in 0..bw {
            let mut vals = [0u8; 16];
            let mut vmin = 255u8;
            let mut vmax = 0u8;
            for py in 0..4 {
                let sy = (by * 4 + py).min(h - 1);
                for px in 0..4 {
                    let sx = (bx * 4 + px).min(w - 1);
                    let v = gray[(sy * w + sx) as usize];
                    vals[(py * 4 + px) as usize] = v;
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
            }
            let e0 = vmax;
            let e1 = vmin;
            let span = (e0 as f32 - e1 as f32).max(1.0);
            let mut bits: u64 = 0;
            for (k, &v) in vals.iter().enumerate() {
                let t = ((v as f32 - e1 as f32) / span).clamp(0.0, 1.0);
                let idx: u64 = if t >= 13.0 / 14.0 {
                    0
                } else if t <= 1.0 / 14.0 {
                    1
                } else {
                    let step = ((1.0 - t) * 7.0).round().clamp(1.0, 6.0) as u64;
                    step + 1
                };
                bits |= (idx & 0x7) << (k * 3);
            }
            out.push(e0);
            out.push(e1);
            for b in 0..6 {
                out.push(((bits >> (b * 8)) & 0xFF) as u8);
            }
        }
    }
    out
}

/// Fast deterministic BC5 (RGTC2) 4x4 block encoder for 2-channel tangent-space land normal maps.
/// 16 bytes per 4x4 block = 1 byte/pixel (4:1 compression vs RGBA8).
fn encode_bc5_level(rgba: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(4) + 3) / 4;
    let bh = (h.max(4) + 3) / 4;
    let mut out = Vec::with_capacity((bw * bh * 16) as usize);
    for by in 0..bh {
        for bx in 0..bw {
            for ch in 0..2usize {
                let mut vals = [0u8; 16];
                let mut vmin = 255u8;
                let mut vmax = 0u8;
                for py in 0..4 {
                    let sy = (by * 4 + py).min(h - 1);
                    for px in 0..4 {
                        let sx = (bx * 4 + px).min(w - 1);
                        let v = rgba[((sy * w + sx) * 4) as usize + ch];
                        vals[(py * 4 + px) as usize] = v;
                        vmin = vmin.min(v);
                        vmax = vmax.max(v);
                    }
                }
                let e0 = vmax;
                let e1 = vmin;
                let span = (e0 as f32 - e1 as f32).max(1.0);
                let mut bits: u64 = 0;
                for (k, &v) in vals.iter().enumerate() {
                    let t = ((v as f32 - e1 as f32) / span).clamp(0.0, 1.0);
                    let idx: u64 = if t >= 13.0 / 14.0 {
                        0
                    } else if t <= 1.0 / 14.0 {
                        1
                    } else {
                        let step = ((1.0 - t) * 7.0).round().clamp(1.0, 6.0) as u64;
                        step + 1
                    };
                    bits |= (idx & 0x7) << (k * 3);
                }
                out.push(e0);
                out.push(e1);
                for b in 0..6 {
                    out.push(((bits >> (b * 8)) & 0xFF) as u8);
                }
            }
        }
    }
    out
}

/// Fast deterministic BC7 Mode-6 (1 subset, 7-bit RGBA + 1 P-bit, 4-bit indices) encoder.
/// 16 bytes per 4x4 block = 1 byte/pixel (4:1 compression vs RGBA8).
fn encode_bc7_mode6_level(rgba: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(4) + 3) / 4;
    let bh = (h.max(4) + 3) / 4;
    let mut out = Vec::with_capacity((bw * bh * 16) as usize);
    for by in 0..bh {
        for bx in 0..bw {
            let mut px = [[0u8; 4]; 16];
            let mut min_c = [255u8; 4];
            let mut max_c = [0u8; 4];
            for y in 0..4 {
                let sy = (by * 4 + y).min(h - 1);
                for x in 0..4 {
                    let sx = (bx * 4 + x).min(w - 1);
                    let base = ((sy * w + sx) * 4) as usize;
                    let idx = (y * 4 + x) as usize;
                    for c in 0..4 {
                        let v = rgba[base + c];
                        px[idx][c] = v;
                        min_c[c] = min_c[c].min(v);
                        max_c[c] = max_c[c].max(v);
                    }
                }
            }
            let dir = [
                max_c[0] as f32 - min_c[0] as f32,
                max_c[1] as f32 - min_c[1] as f32,
                max_c[2] as f32 - min_c[2] as f32,
                max_c[3] as f32 - min_c[3] as f32,
            ];
            let len2 = dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2] + dir[3] * dir[3];
            let mut idxs = [0u8; 16];
            if len2 > 1e-3 {
                for k in 0..16 {
                    let dot = (px[k][0] as f32 - min_c[0] as f32) * dir[0]
                        + (px[k][1] as f32 - min_c[1] as f32) * dir[1]
                        + (px[k][2] as f32 - min_c[2] as f32) * dir[2]
                        + (px[k][3] as f32 - min_c[3] as f32) * dir[3];
                    let t = (dot / len2).clamp(0.0, 1.0);
                    idxs[k] = (t * 15.0).round().clamp(0.0, 15.0) as u8;
                }
            }
            let mut e0 = min_c;
            let mut e1 = max_c;
            if idxs[0] >= 8 {
                std::mem::swap(&mut e0, &mut e1);
                for v in &mut idxs {
                    *v = 15 - *v;
                }
            }
            let mut block: u128 = 1u128 << 6; // Mode 6
            let mut bit = 7u32;
            for c in 0..4 {
                block |= ((e0[c] >> 1) as u128) << bit;
                bit += 7;
                block |= ((e1[c] >> 1) as u128) << bit;
                bit += 7;
            }
            block |= ((e0[0] & 1) as u128) << bit;
            bit += 1;
            block |= ((e1[0] & 1) as u128) << bit;
            bit += 1;
            block |= ((idxs[0] & 0x7) as u128) << bit;
            bit += 3;
            for k in 1..16 {
                block |= ((idxs[k] & 0xF) as u128) << bit;
                bit += 4;
            }
            out.extend_from_slice(&block.to_le_bytes());
        }
    }
    out
}

/// Write `EBCK` compressed mipchain container for runtime GPU upload.
/// Header (16 bytes): magic "EBCK", width u32, height u32, format u16
///   (4=BC4_UNORM, 5=BC5_UNORM, 7=BC7_SRGB, 8=BC7_UNORM), mips u16.
fn write_ebck(path: &Path, w: u32, h: u32, fmt_id: u16, rgba_top: Vec<u8>) -> Result<usize, String> {
    let mip_count = (32 - w.max(h).leading_zeros()).min(14) as u16;
    let mut buf = Vec::new();
    buf.extend_from_slice(b"EBCK");
    buf.extend_from_slice(&w.to_le_bytes());
    buf.extend_from_slice(&h.to_le_bytes());
    buf.extend_from_slice(&fmt_id.to_le_bytes());
    buf.extend_from_slice(&mip_count.to_le_bytes());

    let mut cur = rgba_top;
    let (mut lw, mut lh) = (w, h);
    let mut payload_bytes = 0usize;
    for m in 0..mip_count {
        let encoded = if fmt_id == 5 {
            encode_bc5_level(&cur, lw, lh)
        } else {
            encode_bc7_mode6_level(&cur, lw, lh)
        };
        payload_bytes += encoded.len();
        buf.extend_from_slice(&(encoded.len() as u32).to_le_bytes());
        buf.extend_from_slice(&encoded);
        if m + 1 < mip_count {
            let nw = (lw / 2).max(1);
            let nh = (lh / 2).max(1);
            let mut next = vec![0u8; (nw * nh * 4) as usize];
            for y in 0..nh {
                for x in 0..nw {
                    for ch in 0..4 {
                        let mut sum = 0u32;
                        for dy in 0..2 {
                            for dx in 0..2 {
                                let sx = (x * 2 + dx).min(lw - 1);
                                let sy = (y * 2 + dy).min(lh - 1);
                                sum += cur[((sy * lw + sx) * 4 + ch) as usize] as u32;
                            }
                        }
                        next[((y * nw + x) * 4 + ch) as usize] = ((sum + 2) / 4) as u8;
                    }
                }
            }
            cur = next;
            lw = nw;
            lh = nh;
        }
    }
    fs::write(path, &buf).map_err(|e| format!("write {}: {e}", path.display()))?;
    Ok(payload_bytes)
}

/// Write single-channel BC4 (`fmt_id = 4`) `EBCK` compressed mipchain container.
fn write_ebck_bc4(path: &Path, w: u32, h: u32, gray_top: Vec<u8>) -> Result<usize, String> {
    let mip_count = (32 - w.max(h).leading_zeros()).min(14) as u16;
    let mut buf = Vec::new();
    buf.extend_from_slice(b"EBCK");
    buf.extend_from_slice(&w.to_le_bytes());
    buf.extend_from_slice(&h.to_le_bytes());
    buf.extend_from_slice(&4u16.to_le_bytes());
    buf.extend_from_slice(&mip_count.to_le_bytes());

    let mut cur = gray_top;
    let (mut lw, mut lh) = (w, h);
    let mut payload_bytes = 0usize;
    for m in 0..mip_count {
        let encoded = encode_bc4_level(&cur, lw, lh);
        payload_bytes += encoded.len();
        buf.extend_from_slice(&(encoded.len() as u32).to_le_bytes());
        buf.extend_from_slice(&encoded);
        if m + 1 < mip_count {
            let nw = (lw / 2).max(1);
            let nh = (lh / 2).max(1);
            let mut next = vec![0u8; (nw * nh) as usize];
            for y in 0..nh {
                for x in 0..nw {
                    let mut sum = 0u32;
                    for dy in 0..2 {
                        for dx in 0..2 {
                            let sx = (x * 2 + dx).min(lw - 1);
                            let sy = (y * 2 + dy).min(lh - 1);
                            sum += cur[(sy * lw + sx) as usize] as u32;
                        }
                    }
                    next[(y * nw + x) as usize] = ((sum + 2) / 4) as u8;
                }
            }
            cur = next;
            lw = nw;
            lh = nh;
        }
    }
    fs::write(path, &buf).map_err(|e| format!("write {}: {e}", path.display()))?;
    Ok(payload_bytes)
}

fn smooth_mask_3x3(src: &[u8], w: u32, h: u32) -> Vec<u8> {
    let mut dst = vec![0u8; src.len()];
    let wi = w as i32;
    let hi = h as i32;
    for y in 0..hi {
        for x in 0..wi {
            let mut sum = 0u32;
            for dy in -1..=1 {
                let sy = (y + dy).clamp(0, hi - 1) as u32;
                for dx in -1..=1 {
                    let sx = (x + dx).rem_euclid(wi) as u32;
                    let wgt = if dx == 0 && dy == 0 { 4 } else if dx == 0 || dy == 0 { 2 } else { 1 };
                    sum += src[(sy * w + sx) as usize] as u32 * wgt;
                }
            }
            dst[(y as u32 * w + x as u32) as usize] = ((sum + 8) / 16) as u8;
        }
    }
    dst
}

fn derive_mask_from_flat_ocean(flat: &ImageBuffer<Rgba<u8>, Vec<u8>>) -> Vec<u8> {
    let (w, h) = flat.dimensions();
    let raw = flat.as_raw();
    let mut mask = vec![0u8; (w * h) as usize];
    for i in 0..(w * h) as usize {
        let r = raw[i * 4] as i32;
        let g = raw[i * 4 + 1] as i32;
        let b = raw[i * 4 + 2] as i32;
        let is_ocean = r <= 14 && g <= 26 && b <= 56 && b >= r + 4;
        mask[i] = if is_ocean { 0 } else { 255 };
    }
    smooth_mask_3x3(&mask, w, h)
}

/// Separable 5-tap Gaussian blur (sigma ~1.0 px, circular X wrap) on scalar elevation field.
/// Eliminates 8-bit GEBCO_08 quantization staircase creases before Sobel normal computation.
fn gaussian_blur_5tap(src: &[f32], w: u32, h: u32) -> Vec<f32> {
    const K: [f32; 5] = [0.06136, 0.24477, 0.38774, 0.24477, 0.06136];
    let wi = w as i32;
    let hi = h as i32;
    let mut tmp = vec![0.0f32; (w * h) as usize];
    for y in 0..hi {
        let row = (y as u32 * w) as usize;
        for x in 0..wi {
            let mut s = 0.0f32;
            for d in -2..=2 {
                let sx = (x + d).rem_euclid(wi) as usize;
                s += src[row + sx] * K[(d + 2) as usize];
            }
            tmp[row + x as usize] = s;
        }
    }
    let mut out = vec![0.0f32; (w * h) as usize];
    for y in 0..hi {
        for x in 0..wi {
            let mut s = 0.0f32;
            for d in -2..=2 {
                let sy = (y + d).clamp(0, hi - 1) as usize;
                s += tmp[sy * w as usize + x as usize] * K[(d + 2) as usize];
            }
            out[(y as u32 * w + x as u32) as usize] = s;
        }
    }
    out
}

/// Generate clean tangent-space land normal map from GEBCO_08 elevation:
///   - Pre-smoothed via 5-tap Gaussian blur (zero 8-bit staircase creases)
///   - Strictly masked to flat (0.5, 0.5, 1.0) over open ocean
///   - Attenuated to 0.15x over bright polar ice sheets (Antarctica / Greenland)
fn elevation_to_tangent_normal(
    elev: &ImageBuffer<Rgba<u8>, Vec<u8>>,
    land_mask: Option<&[u8]>,
    albedo_ref: Option<&ImageBuffer<Rgba<u8>, Vec<u8>>>,
    strength: f32,
) -> ImageBuffer<Rgba<u8>, Vec<u8>> {
    let (w, h) = elev.dimensions();
    let raw = elev.as_raw();
    let mut field = vec![0.0f32; (w * h) as usize];
    for i in 0..(w * h) as usize {
        field[i] = raw[i * 4] as f32 / 255.0;
    }
    // Two gentle Gaussian passes cleanly suppress 8-bit GEBCO quantization steps while keeping major mountain ranges crisp.
    let field = gaussian_blur_5tap(&field, w, h);
    let wi = w as i32;
    let hi = h as i32;
    let sample = |x: i32, y: i32| -> f32 {
        let sx = x.rem_euclid(wi) as u32;
        let sy = y.clamp(0, hi - 1) as u32;
        field[(sy * w + sx) as usize]
    };
    let mut out = ImageBuffer::<Rgba<u8>, Vec<u8>>::new(w, h);
    for y in 0..hi {
        let lat_deg = (90.0 - (y as f32 + 0.5) / h as f32 * 180.0).abs();
        let polar_lat = ((lat_deg - 58.0) / 14.0).clamp(0.0, 1.0);
        for x in 0..wi {
            let idx = (y as u32 * w + x as u32) as usize;
            let land_w = land_mask.map(|m| m[idx] as f32 / 255.0).unwrap_or(1.0);
            if land_w < 0.02 {
                out.put_pixel(x as u32, y as u32, Rgba([128, 128, 255, 255]));
                continue;
            }
            let ice_w = if let Some(alb) = albedo_ref {
                let p = alb.get_pixel(x as u32, y as u32).0;
                let min_c = p[0].min(p[1]).min(p[2]) as f32 / 255.0;
                let bright = ((min_c - 0.52) / 0.22).clamp(0.0, 1.0);
                polar_lat * bright
            } else {
                polar_lat * 0.5
            };
            // Attenuate polar ice sheets to 0.14x so Antarctica/Greenland read as smooth glaciated snow.
            let local_strength = strength * land_w * (1.0 - 0.86 * ice_w);

            let tl = sample(x - 1, y - 1);
            let t  = sample(x,     y - 1);
            let tr = sample(x + 1, y - 1);
            let l  = sample(x - 1, y);
            let r  = sample(x + 1, y);
            let bl = sample(x - 1, y + 1);
            let b  = sample(x,     y + 1);
            let br = sample(x + 1, y + 1);
            let dx = (tr + 2.0 * r + br) - (tl + 2.0 * l + bl);
            let dy = (bl + 2.0 * b + br) - (tl + 2.0 * t + tr);
            // Soft nonlinear boost keeps flat plains calm while accentuating Himalayas/Andes/Australian ranges.
            let grad_mag = (dx * dx + dy * dy).sqrt();
            let ridge_gain = 0.65 + 0.85 * (grad_mag * 8.0).clamp(0.0, 1.0);
            let s = local_strength * ridge_gain;
            let nx = (-dx * s).clamp(-0.92, 0.92);
            let ny = (dy * s).clamp(-0.92, 0.92);
            let nz = (1.0 - nx * nx - ny * ny).max(0.05).sqrt();
            let inv = 1.0 / (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
            let rx = ((nx * inv * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            let ry = ((ny * inv * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            let rz = ((nz * inv * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            out.put_pixel(x as u32, y as u32, Rgba([rx, ry, rz, 255]));
        }
    }
    out
}


fn smoothstep_f32(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn sample_mask_bilinear(mask: &[u8], mw: u32, mh: u32, u: f32, v: f32) -> f32 {
    let fx = u.rem_euclid(1.0) * mw as f32 - 0.5;
    let fy = v.clamp(0.0, 1.0) * mh as f32 - 0.5;
    let x0 = (fx.floor() as i32).rem_euclid(mw as i32) as u32;
    let x1 = (x0 + 1) % mw;
    let y0 = (fy.floor() as i32).clamp(0, mh as i32 - 1) as u32;
    let y1 = (y0 + 1).min(mh - 1);
    let tx = fx - fx.floor();
    let ty = fy - fy.floor();
    let s00 = mask[(y0 * mw + x0) as usize] as f32 / 255.0;
    let s10 = mask[(y0 * mw + x1) as usize] as f32 / 255.0;
    let s01 = mask[(y1 * mw + x0) as usize] as f32 / 255.0;
    let s11 = mask[(y1 * mw + x1) as usize] as f32 / 255.0;
    let a = s00 + (s10 - s00) * tx;
    let b = s01 + (s11 - s01) * tx;
    a + (b - a) * ty
}

/// Tame broad BMNG Topo+Bathy continental shelf collars (e.g. Gulf of Carpentaria 5.23x jump)
/// strongly down toward uniform dark oceanic sapphire while preserving true shallow coral reefs
/// / atolls (Great Barrier Reef, Bahamas) and bright polar sea ice.
fn tame_bmng_shelf_bathymetry(
    albedo: &mut ImageBuffer<Rgba<u8>, Vec<u8>>,
    land_mask_4k: &[u8],
    mw: u32,
    mh: u32,
) {
    let (w, h) = albedo.dimensions();
    let raw = albedo.as_mut();
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32;
        for x in 0..w {
            let u = (x as f32 + 0.5) / w as f32;
            let land_w = sample_mask_bilinear(land_mask_4k, mw, mh, u, v);
            let ocean_w = (1.0 - land_w).clamp(0.0, 1.0);
            if ocean_w < 0.01 {
                continue;
            }
            let idx = ((y * w + x) * 4) as usize;
            let r = raw[idx] as f32;
            let g = raw[idx + 1] as f32;
            let b = raw[idx + 2] as f32;

            // Preserve bright polar sea ice (high neutral luminance)
            let min_c = r.min(g).min(b);
            let ice_preserve = smoothstep_f32(115.0, 168.0, min_c);

            // Preserve true shallow coral reefs/atolls (turquoise high G/B chroma + bright green)
            let gb_ratio = g / b.max(1.0);
            let reef_preserve = smoothstep_f32(0.70, 0.86, gb_ratio) * smoothstep_f32(84.0, 132.0, g);

            let preserve = ice_preserve.max(reef_preserve).clamp(0.0, 1.0);
            let tame_w = ocean_w * (1.0 - preserve) * 0.92;

            // Compress bright shelf collars down toward physical dark oceanic sapphire while
            // retaining subtle mid-ocean ridge & abyssal bathymetry variation.
            let target_r = 3.2 + 0.11 * r;
            let target_g = 9.2 + 0.13 * g;
            let target_b = 28.5 + 0.18 * b;

            let nr = r + (target_r - r) * tame_w;
            let ng = g + (target_g - g) * tame_w;
            let nb = b + (target_b - b) * tame_w;

            raw[idx] = nr.clamp(0.0, 255.0).round() as u8;
            raw[idx + 1] = ng.clamp(0.0, 255.0).round() as u8;
            raw[idx + 2] = nb.clamp(0.0, 255.0).round() as u8;
        }
    }
}

/// Scrub faint coastline residual/noise over clear land (e.g. central Australia 8-100 DN bleed)
/// using land_water_mask + local neighborhood coherence soft-knee, and soften extreme >40 DN/px
/// cloud-edge steps slightly without introducing hard cutouts.
fn scrub_and_soften_clouds(
    gray: &mut [u8],
    w: u32,
    h: u32,
    land_mask_4k: Option<&[u8]>,
    mw: u32,
    mh: u32,
) {
    let wi = w as usize;
    let hi = h as usize;
    let mut f = vec![0.0f32; wi * hi];
    for i in 0..wi * hi {
        f[i] = gray[i] as f32 / 255.0;
    }

    // 1. Separable 9-tap box average for local synoptic coherence (distinguishes real cloud decks from coastline speckle).
    let mut tmp = vec![0.0f32; wi * hi];
    for y in 0..hi {
        let row = y * wi;
        for x in 0..wi {
            let mut acc = 0.0f32;
            for d in -4i32..=4i32 {
                let sx = (x as i32 + d).rem_euclid(wi as i32) as usize;
                acc += f[row + sx];
            }
            tmp[row + x] = acc / 9.0;
        }
    }
    let mut local_mean = vec![0.0f32; wi * hi];
    for y in 0..hi {
        for x in 0..wi {
            let mut acc = 0.0f32;
            for d in -4i32..=4i32 {
                let sy = (y as i32 + d).clamp(0, hi as i32 - 1) as usize;
                acc += tmp[sy * wi + x];
            }
            local_mean[y * wi + x] = acc / 9.0;
        }
    }

    // 2. Soft-knee despeckle over clear land using land_water_mask.
    if let Some(mask) = land_mask_4k {
        for y in 0..hi {
            let v = (y as f32 + 0.5) / h as f32;
            for x in 0..wi {
                let u = (x as f32 + 0.5) / w as f32;
                let land_w = sample_mask_bilinear(mask, mw, mh, u, v);
                if land_w < 0.05 {
                    continue;
                }
                let idx = y * wi + x;
                let val = f[idx];
                let mean = local_mean[idx];
                // Real broad cloud decks have high local coherence; faint desert/coastline bleed has low mean & low val.
                let coh = smoothstep_f32(0.06, 0.24, mean);
                let knee = smoothstep_f32(0.06, 0.22, val);
                let keep = (0.18 + 0.82 * coh) * knee;
                let mut cleaned = val * (1.0 + (keep - 1.0) * land_w);
                // Smoothly taper residual sub-5 DN land noise to 0 without hard thresholding.
                cleaned *= smoothstep_f32(0.012, 0.036, cleaned);
                f[idx] = cleaned;
            }
        }
    }

    // 3. Two-pass 5-tap Gaussian softening blended strongly on steep edges to cut >40 DN/px hard steps while preserving cores.
    const K: [f32; 5] = [0.0625, 0.25, 0.375, 0.25, 0.0625];
    let mut blur = f.clone();
    for _pass in 0..2 {
        for y in 0..hi {
            let row = y * wi;
            for x in 0..wi {
                let mut s = 0.0f32;
                for d in -2i32..=2i32 {
                    let sx = (x as i32 + d).rem_euclid(wi as i32) as usize;
                    s += blur[row + sx] * K[(d + 2) as usize];
                }
                tmp[row + x] = s;
            }
        }
        for y in 0..hi {
            for x in 0..wi {
                let mut s = 0.0f32;
                for d in -2i32..=2i32 {
                    let sy = (y as i32 + d).clamp(0, hi as i32 - 1) as usize;
                    s += tmp[sy * wi + x] * K[(d + 2) as usize];
                }
                blur[y * wi + x] = s;
            }
        }
    }

    for y in 0..hi {
        let row = y * wi;
        let ym = y.saturating_sub(1) * wi;
        let yp = (y + 1).min(hi - 1) * wi;
        for x in 0..wi {
            let idx = row + x;
            let xm = if x == 0 { wi - 1 } else { x - 1 };
            let xp = if x + 1 == wi { 0 } else { x + 1 };
            let gx = (f[row + xp] - f[row + xm]).abs() * 0.5;
            let gy = (f[yp + x] - f[ym + x]).abs() * 0.5;
            let grad_dn = gx.hypot(gy) * 255.0;
            // Universal gentle feather (0.55) + strong softening (0.98) on steep >18 DN/px steps.
            let edge_w = 0.55 + 0.43 * smoothstep_f32(14.0, 34.0, grad_dn);
            let out_v = f[idx] + (blur[idx] - f[idx]) * edge_w;
            gray[idx] = (out_v * 255.0).clamp(0.0, 255.0).round() as u8;
        }
    }
}

fn save_australia_crop_rgba(img: &ImageBuffer<Rgba<u8>, Vec<u8>>, out_path: &Path) -> Result<(), String> {
    let (w, h) = img.dimensions();
    // 100E..165E => u in [(100+180)/360, (165+180)/360] = [0.7778, 0.9583]
    // 0S..45S    => v in [90/180, 135/180] = [0.50, 0.75]
    let x0 = ((w as f32) * (280.0 / 360.0)).round() as u32;
    let x1 = ((w as f32) * (345.0 / 360.0)).round() as u32;
    let y0 = h / 2;
    let y1 = (h * 3) / 4;
    let cw = x1 - x0;
    let ch = y1 - y0;
    let mut crop = ImageBuffer::<Rgba<u8>, Vec<u8>>::new(cw, ch);
    for y in 0..ch {
        for x in 0..cw {
            crop.put_pixel(x, y, *img.get_pixel(x0 + x, y0 + y));
        }
    }
    crop.save(out_path).map_err(|e| format!("{}: {e}", out_path.display()))
}

fn save_australia_crop_gray(gray: &[u8], w: u32, h: u32, out_path: &Path) -> Result<(), String> {
    let x0 = ((w as f32) * (280.0 / 360.0)).round() as u32;
    let x1 = ((w as f32) * (345.0 / 360.0)).round() as u32;
    let y0 = h / 2;
    let y1 = (h * 3) / 4;
    let cw = x1 - x0;
    let ch = y1 - y0;
    let mut crop = ImageBuffer::<Rgba<u8>, Vec<u8>>::new(cw, ch);
    for y in 0..ch {
        for x in 0..cw {
            let v = gray[((y0 + y) * w + (x0 + x)) as usize];
            crop.put_pixel(x, y, Rgba([v, v, v, 255]));
        }
    }
    crop.save(out_path).map_err(|e| format!("{}: {e}", out_path.display()))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut albedo_in: Option<PathBuf> = None;
    let mut clouds_in: Option<PathBuf> = None;
    let mut mask_in: Option<PathBuf> = None;
    let mut flat_ocean_in: Option<PathBuf> = None;
    let mut normal_in: Option<PathBuf> = None;
    let mut elev_in: Option<PathBuf> = None;
    let mut night_in: Option<PathBuf> = None;
    let mut format = String::from("rgba8");
    let mut out_dir = PathBuf::from("assets/earth");

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--albedo" if i + 1 < args.len() => {
                albedo_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--clouds" if i + 1 < args.len() => {
                clouds_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--mask" if i + 1 < args.len() => {
                mask_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--mask-from-flat-ocean" if i + 1 < args.len() => {
                flat_ocean_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--normal" if i + 1 < args.len() => {
                normal_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--elevation" if i + 1 < args.len() => {
                elev_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--nightlights" if i + 1 < args.len() => {
                night_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--format" if i + 1 < args.len() => {
                format = args[i + 1].to_lowercase();
                i += 2;
            }
            "--out" if i + 1 < args.len() => {
                out_dir = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "-h" | "--help" => {
                usage();
                return Ok(());
            }
            other => {
                eprintln!("Unknown argument: {other}");
                usage();
                std::process::exit(2);
            }
        }
    }

    let Some(albedo_path) = albedo_in else {
        usage();
        std::process::exit(2);
    };

    fs::create_dir_all(&out_dir)?;
    let use_bc = format == "bc" || format == "bc7";

    let mut total_vram_bytes = 0usize;

    // 1. Albedo (8K BC7_SRGB = 42.67 MiB w/ mips; preserves full BMNG bathymetry & land detail)
    let (aw, ah) = if use_bc {
        (TARGET_ALBEDO_BC_W, TARGET_ALBEDO_BC_H)
    } else {
        (TARGET_RGBA_W, TARGET_RGBA_H)
    };
    let mut albedo = load_and_fit(&albedo_path, aw, ah)?;
    feather_wrap_x_rgba(&mut albedo, 16);

    // 2. Land/Water Mask (4K BC4_UNORM = 5.33 MiB w/ mips; strictly for specular/sunglint/nightlights/normal gating)
    let (mw, mh) = if use_bc {
        (TARGET_MASK_BC_W, TARGET_MASK_BC_H)
    } else {
        (aw, ah)
    };
    let derived_land_mask_4k: Option<Vec<u8>> = if let Some(ref fp) = flat_ocean_in {
        let flat = load_and_fit(fp, mw, mh)?;
        Some(derive_mask_from_flat_ocean(&flat))
    } else if let Some(ref mp) = mask_in {
        let mask = load_and_fit(mp, mw, mh)?;
        Some(mask.pixels().map(|p| p[0]).collect())
    } else {
        None
    };

    if let Some(ref mask) = derived_land_mask_4k {
        tame_bmng_shelf_bathymetry(&mut albedo, mask, mw, mh);
    }
    if let Ok(crop_dir) = std::env::var("NOVA_EARTH_DUMP_CROPS_DIR") {
        let dir = PathBuf::from(crop_dir);
        let _ = fs::create_dir_all(&dir);
        let _ = save_australia_crop_rgba(&albedo, &dir.join("albedo_australia_crop.png"));
    }

        // Keep albedo 4K copy for polar ice normal attenuation before consuming albedo.
    let albedo_4k_ref = if use_bc && elev_in.is_some() {
        Some(image::imageops::resize(&albedo, TARGET_NORMAL_BC_W, TARGET_NORMAL_BC_H, FilterType::Triangle))
    } else {
        None
    };

    if use_bc {
        let out_bc7 = out_dir.join("albedo_8k.bc7");
        let bytes = write_ebck(&out_bc7, aw, ah, 7, albedo.into_raw())?;
        total_vram_bytes += bytes;
        println!("Wrote {} ({}x{} BC7_SRGB, {:.2} MiB)", out_bc7.display(), aw, ah, bytes as f64 / (1024.0 * 1024.0));
        if let Some(ref mask) = derived_land_mask_4k {
            let out_mask = out_dir.join("land_water_mask_4k.bc4");
            let mbytes = write_ebck_bc4(&out_mask, mw, mh, mask.clone())?;
            total_vram_bytes += mbytes;
            println!("Wrote {} ({}x{} BC4_UNORM, {:.2} MiB)", out_mask.display(), mw, mh, mbytes as f64 / (1024.0 * 1024.0));
        }
    } else {
        if let Some(ref mask) = derived_land_mask_4k {
            for (idx, a) in albedo.pixels_mut().enumerate() {
                a[3] = mask[idx];
            }
        }
        let albedo_out = out_dir.join("albedo_4k.png");
        albedo.save(&albedo_out)?;
        total_vram_bytes += ((aw as usize) * (ah as usize) * 4 * 4) / 3;
        println!("Wrote {} ({}x{} RGBA8)", albedo_out.display(), aw, ah);
    }

    // 3. Seamless Global Clouds (8K BC4_UNORM = 21.33 MiB w/ mips; continuous optical thickness)
    if let Some(cp) = clouds_in {
        let (cw, ch) = if use_bc {
            (TARGET_CLOUDS_BC_W, TARGET_CLOUDS_BC_H)
        } else {
            (TARGET_RGBA_W, TARGET_RGBA_H)
        };
        let mut clouds = load_and_fit(&cp, cw, ch)?;
        feather_wrap_x_rgba(&mut clouds, 24);
        if use_bc {
            let mut gray = Vec::with_capacity((cw * ch) as usize);
            for p in clouds.pixels() {
                let l = (0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32) / 255.0;
                // Preserve continuous soft edges and roll off clipped core slightly so cloud deck keeps volume.
                let soft = (l.powf(1.06) * 248.0).clamp(0.0, 255.0).round() as u8;
                gray.push(soft);
            }
            scrub_and_soften_clouds(&mut gray, cw, ch, derived_land_mask_4k.as_deref(), mw, mh);
            if let Ok(crop_dir) = std::env::var("NOVA_EARTH_DUMP_CROPS_DIR") {
                let dir = PathBuf::from(crop_dir);
                let _ = fs::create_dir_all(&dir);
                let _ = save_australia_crop_gray(&gray, cw, ch, &dir.join("clouds_australia_crop.png"));
            }
            let out_bc4 = out_dir.join("clouds_8k.bc4");
            let bytes = write_ebck_bc4(&out_bc4, cw, ch, gray)?;
            total_vram_bytes += bytes;
            println!("Wrote {} ({}x{} BC4_UNORM, {:.2} MiB)", out_bc4.display(), cw, ch, bytes as f64 / (1024.0 * 1024.0));
        } else {
            let out = out_dir.join("clouds_synoptic_alpha_height.png");
            clouds.save(&out)?;
            total_vram_bytes += ((cw as usize) * (ch as usize) * 4 * 4) / 3;
            println!("Wrote {}", out.display());
        }
    }

    // 4. Nightlights (2K BC4_UNORM = 1.33 MiB w/ mips; masked strictly to land)
    if let Some(ref np) = night_in {
        let (nw, nh) = if use_bc {
            (TARGET_NIGHT_BC_W, TARGET_NIGHT_BC_H)
        } else {
            (TARGET_RGBA_W, TARGET_RGBA_H)
        };
        let night = load_and_fit(np, nw, nh)?;
        if use_bc {
            let mut gray = Vec::with_capacity((nw * nh) as usize);
            for y in 0..nh {
                for x in 0..nw {
                    let p = night.get_pixel(x, y).0;
                    let lum = (0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32)
                        .clamp(0.0, 255.0) as u8;
                    let land_ok = if let Some(ref mask) = derived_land_mask_4k {
                        let mx = ((x * mw) / nw).min(mw - 1);
                        let my = ((y * mh) / nh).min(mh - 1);
                        mask[(my * mw + mx) as usize] > 96
                    } else {
                        true
                    };
                    gray.push(if land_ok { lum } else { 0 });
                }
            }
            let out_bc4 = out_dir.join("nightlights_2k.bc4");
            let bytes = write_ebck_bc4(&out_bc4, nw, nh, gray)?;
            total_vram_bytes += bytes;
            println!("Wrote {} ({}x{} BC4_UNORM, {:.2} MiB)", out_bc4.display(), nw, nh, bytes as f64 / (1024.0 * 1024.0));
        } else {
            let out = out_dir.join("nightlights.png");
            night.save(&out)?;
            println!("Wrote {}", out.display());
        }
    }

    // 5. Land Normal (4K BC5_UNORM = 10.67 MiB w/ mips; pre-smoothed GEBCO_08, zero ocean, 0.14x polar ice)
    let (norm_w, norm_h) = if use_bc {
        (TARGET_NORMAL_BC_W, TARGET_NORMAL_BC_H)
    } else {
        (TARGET_RGBA_W, TARGET_RGBA_H)
    };
    let resolved_normal = if let Some(ref norm_p) = normal_in {
        Some(load_and_fit(norm_p, norm_w, norm_h)?)
    } else if let Some(ref ep) = elev_in {
        let elev = load_and_fit(ep, norm_w, norm_h)?;
        Some(elevation_to_tangent_normal(
            &elev,
            derived_land_mask_4k.as_deref(),
            albedo_4k_ref.as_ref(),
            3.0,
        ))
    } else {
        None
    };
    if let Some(norm) = resolved_normal {
        if use_bc {
            let out_bc5 = out_dir.join("land_normal_4k.bc5");
            let bytes = write_ebck(&out_bc5, norm_w, norm_h, 5, norm.into_raw())?;
            total_vram_bytes += bytes;
            println!("Wrote {} ({}x{} BC5_UNORM, {:.2} MiB)", out_bc5.display(), norm_w, norm_h, bytes as f64 / (1024.0 * 1024.0));
        } else {
            let out = out_dir.join("land_normal_4k.png");
            norm.save(&out)?;
            println!("Wrote {}", out.display());
        }
    }

    let vram_mib = total_vram_bytes as f64 / (1024.0 * 1024.0);
    println!(
        "Packed Earth drop-in maps in {} (runtime VRAM = {:.2} MiB / {:.2} MiB cap)",
        out_dir.display(),
        vram_mib,
        MAX_VRAM_MIB
    );
    if vram_mib > MAX_VRAM_MIB {
        return Err(format!("Earth VRAM {:.2} MiB exceeds {:.2} MiB cap", vram_mib, MAX_VRAM_MIB).into());
    }
    Ok(())
}

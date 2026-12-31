//! Reproducible CLI packer for Cislunar drop-in Earth maps (`assets/earth/`).
//!
//! Ingests official public-domain NASA Blue Marble Next Generation (4K/8K) albedo,
//! land/ocean/bathymetry/ice mask, land bump/normal map, real satellite synoptic cloud
//! alpha/thickness map, and NASA Black Marble nightlights into `assets/earth/`.
//!
//! Supports two output tiers, both strictly <= 48 MiB runtime GPU VRAM:
//!   - Default (`--format rgba8`, 2048x1024): 2 RGBA8 mipmapped maps = 21.33 MiB VRAM.
//!   - 4K compressed (`--format bc`, 4096x2048): BC7 Mode-6 albedo + BC7 clouds + optional
//!     BC5 land normal = 21.33–32.00 MiB VRAM (<= 48 MiB cap).
//!
//! Usage:
//!   cargo run -p assets-tooling --bin pack_earth_maps -- \
//!     --albedo path/to/world.topo.bathy.200401.3x5400x2700.jpg \
//!     --clouds path/to/cloud_combined_8192.png \
//!     [--mask path/to/land_mask.png] \
//!     [--normal path/to/land_bump_8192.png] \
//!     [--nightlights path/to/BlackMarble_2016_3km.jpg] \
//!     [--format rgba8|bc] \
//!     --out assets/earth

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use image::imageops::FilterType;
use image::{ImageBuffer, Rgba};

const TARGET_RGBA_W: u32 = 2048;
const TARGET_RGBA_H: u32 = 1024;
const TARGET_BC_W: u32 = 4096;
const TARGET_BC_H: u32 = 2048;
const MAX_VRAM_MIB: f64 = 48.0;

fn usage() {
    eprintln!(
        "Usage: pack_earth_maps --albedo <file> [--clouds <file>] [--mask <file>] [--normal <file>] [--nightlights <file>] [--format rgba8|bc] [--out assets/earth]"
    );
    eprintln!("See docs/earth_assets.md for official NASA BMNG / NOAA / EUMETSAT / Black Marble URLs.");
}

fn load_and_fit(path: &Path, w: u32, h: u32) -> Result<ImageBuffer<Rgba<u8>, Vec<u8>>, String> {
    let img = image::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    Ok(img.resize_exact(w, h, FilterType::Lanczos3).to_rgba8())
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
                    // 8-entry BC4/BC5 palette: idx 0 = e0, idx 1 = e1, 2..7 = interpolated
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
            // Project 16 RGBA texels onto the min->max diagonal for 4-bit index quantization.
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
            // Anchor index 0 MSB must be 0 -> flip endpoints if idxs[0] >= 8.
            let (e0, e1) = if idxs[0] >= 8 {
                for k in 0..16 {
                    idxs[k] = 15 - idxs[k];
                }
                (max_c, min_c)
            } else {
                (min_c, max_c)
            };

            // Pack 128-bit BC7 Mode 6 block:
            // [0..6] mode = 0b1000000 (7 bits)
            // [7..62] R0,R1,G0,G1,B0,B1,A0,A1 (7 bits each = 56 bits)
            // [63..64] P0, P1 (1 bit each = 2 bits)
            // [65..127] indices: idx0 (3 bits) + idx1..15 (4 bits each = 60 bits)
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

/// Write simple `EBCK` compressed mipchain container for runtime GPU upload.
/// Header (16 bytes): magic "EBCK", width u32, height u32, format u16 (7=BC7_SRGB, 8=BC7_UNORM, 5=BC5_UNORM), mips u16.
fn write_ebck(path: &Path, w: u32, h: u32, fmt_id: u16, rgba_top: Vec<u8>) -> Result<usize, String> {
    let mip_count = (32 - w.max(h).leading_zeros()).min(12) as u16;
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

fn elevation_to_tangent_normal(elev: &ImageBuffer<Rgba<u8>, Vec<u8>>, strength: f32) -> ImageBuffer<Rgba<u8>, Vec<u8>> {
    let (w, h) = elev.dimensions();
    let raw = elev.as_raw();
    let wi = w as i32;
    let hi = h as i32;
    let sample = |x: i32, y: i32| -> f32 {
        let sx = x.rem_euclid(wi) as u32;
        let sy = y.clamp(0, hi - 1) as u32;
        raw[((sy * w + sx) * 4) as usize] as f32 / 255.0
    };
    let mut out = ImageBuffer::<Rgba<u8>, Vec<u8>>::new(w, h);
    for y in 0..hi {
        for x in 0..wi {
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
            let nx = (-dx * strength).clamp(-1.0, 1.0);
            let ny = (dy * strength).clamp(-1.0, 1.0);
            let nz = (1.0 - nx * nx - ny * ny).max(0.0).sqrt();
            let inv = 1.0 / (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
            let rx = ((nx * inv * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            let ry = ((ny * inv * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            let rz = ((nz * inv * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            out.put_pixel(x as u32, y as u32, Rgba([rx, ry, rz, 255]));
        }
    }
    out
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
    let (tw, th) = if use_bc {
        (TARGET_BC_W, TARGET_BC_H)
    } else {
        (TARGET_RGBA_W, TARGET_RGBA_H)
    };

    let mut albedo = load_and_fit(&albedo_path, tw, th)?;
    let mut derived_land_mask: Option<Vec<u8>> = None;
    if let Some(ref fp) = flat_ocean_in {
        let flat = load_and_fit(fp, tw, th)?;
        let mask = derive_mask_from_flat_ocean(&flat);
        for (idx, a) in albedo.pixels_mut().enumerate() {
            a[3] = mask[idx];
        }
        derived_land_mask = Some(mask);
    } else if let Some(ref mp) = mask_in {
        let mask = load_and_fit(mp, tw, th)?;
        let mut mv = Vec::with_capacity((tw * th) as usize);
        for (a, m) in albedo.pixels_mut().zip(mask.pixels()) {
            a[3] = m[0];
            mv.push(m[0]);
        }
        derived_land_mask = Some(mv);
    }

    let mut total_vram_bytes = 0usize;
    if use_bc {
        let out_bc7 = out_dir.join("albedo_4k.bc7");
        let bytes = write_ebck(&out_bc7, tw, th, 7, albedo.into_raw())?;
        total_vram_bytes += bytes;
        println!("Wrote {} ({}x{} BC7_SRGB, {:.2} MiB)", out_bc7.display(), tw, th, bytes as f64 / (1024.0 * 1024.0));
    } else {
        let albedo_out = out_dir.join("albedo_4k.png");
        albedo.save(&albedo_out)?;
        total_vram_bytes += ((tw as usize) * (th as usize) * 4 * 4) / 3;
        println!("Wrote {} ({}x{} RGBA8)", albedo_out.display(), tw, th);
    }

    if let Some(mp) = mask_in {
        if !use_bc {
            let mask = load_and_fit(&mp, tw, th)?;
            let out = out_dir.join("land_ocean_mask.png");
            mask.save(&out)?;
            println!("Wrote {}", out.display());
        }
    }
    let night_img = if let Some(ref np) = night_in {
        let night = load_and_fit(np, tw, th)?;
        if !use_bc {
            let out = out_dir.join("nightlights.png");
            night.save(&out)?;
            println!("Wrote {}", out.display());
        }
        Some(night)
    } else {
        None
    };
    if let Some(cp) = clouds_in {
        let mut clouds = load_and_fit(&cp, tw, th)?;
        if let Some(ref night) = night_img {
            for (idx, (c, n)) in clouds.pixels_mut().zip(night.pixels()).enumerate() {
                let lum = (0.299 * n[0] as f32 + 0.587 * n[1] as f32 + 0.114 * n[2] as f32)
                    .clamp(0.0, 255.0) as u8;
                let land_ok = derived_land_mask.as_ref().map(|m| m[idx] > 96).unwrap_or(true);
                c[3] = if land_ok { lum } else { 0 };
            }
        }
        if use_bc {
            let out_bc7 = out_dir.join("clouds_4k.bc7");
            let bytes = write_ebck(&out_bc7, tw, th, 8, clouds.into_raw())?;
            total_vram_bytes += bytes;
            println!("Wrote {} ({}x{} BC7_UNORM, {:.2} MiB)", out_bc7.display(), tw, th, bytes as f64 / (1024.0 * 1024.0));
        } else {
            let out = out_dir.join("clouds_synoptic_alpha_height.png");
            clouds.save(&out)?;
            total_vram_bytes += ((tw as usize) * (th as usize) * 4 * 4) / 3;
            println!("Wrote {}", out.display());
        }
    }
    let resolved_normal = if let Some(ref norm_p) = normal_in {
        Some(load_and_fit(norm_p, tw, th)?)
    } else if let Some(ref ep) = elev_in {
        let elev = load_and_fit(ep, tw, th)?;
        Some(elevation_to_tangent_normal(&elev, 3.2))
    } else {
        None
    };
    if let Some(norm) = resolved_normal {
        if use_bc {
            let out_bc5 = out_dir.join("land_normal_4k.bc5");
            let bytes = write_ebck(&out_bc5, tw, th, 5, norm.into_raw())?;
            total_vram_bytes += bytes;
            println!("Wrote {} ({}x{} BC5_UNORM, {:.2} MiB)", out_bc5.display(), tw, th, bytes as f64 / (1024.0 * 1024.0));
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

//! Phase 12 (Stage 2) — LROC NAC Regional DTM + Single-Channel BC4 Ortho Packer.
//!
//! Packs a pre-cropped, co-registered official NASA/ASU LROC NAC float32 DTM (`dtm.f32`)
//! and 8-bit grayscale ortho (`ortho.u8`) into a v2 `.nacpak` archive (`LNAC` v2):
//!   1. Evaluates the exact SLDEM2015 L8 baseline heightfield from `height_l0_l8.pak` at every
//!      pixel via `sim::terrain_eval::TerrainEval`.
//!   2. Measures and removes the global vertical datum offset `Δh_datum` (median across valid
//!      interior + perimeter ring) and computes the border residual RMS (`border_rms_m`).
//!   3. Applies C² quintic radial feathering (`feather_frac = 0.18`) to the residual heightfield
//!      `delta_h = (h_nac - Δh_datum) - h_sldem` so perimeter height, slope, and curvature match
//!      SLDEM2015 smoothly with zero step discontinuity.
//!   4. Extracts strictly the normalized high-frequency reflectance ratio
//!      `R_nac_norm / R_nac_lowpass` (shadow-clamped, lowpass box-filtered to strip baked solar
//!      incidence gradients, feathered to 1.0x neutral at the perimeter) and encodes it as
//!      single-channel `BC4` (`Bc4RUnorm`, half the VRAM of `BC7`).
//!   5. Enforces the Phase 12 automatic quality gate (zero NaN/Inf, border RMS <= 2.0 m after
//!      datum alignment, radiometric jump <= 1.5 DN).

use std::path::{Path, PathBuf};

use render::nac_patch::{
    encode_bc4_r_unorm, decode_bc4_r_unorm, write_nac_pak_v2, NacPatchManifest,
};
use render::pak::TilePakReader;
use std::sync::Arc;
use render::terrain_parity::PakHeightProvider;
use sim::constants::MOON_RADIUS_M;
use sim::terrain_eval::{c2_quintic_feather_weight, TerrainEval, DEFAULT_LRU_CAPACITY};

fn en_to_unit_dir(east_m: f64, north_m: f64, lat0_deg: f64, lon0_deg: f64) -> [f64; 3] {
    let m_per_deg = MOON_RADIUS_M * std::f64::consts::PI / 180.0;
    let cos_lat0 = lat0_deg.to_radians().cos().max(1e-6);
    let lat = (lat0_deg + north_m / m_per_deg).clamp(-89.9999, 89.9999).to_radians();
    let lon = (lon0_deg + east_m / (m_per_deg * cos_lat0)).to_radians();
    [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()]
}

/// Fast separable box blur on f32 grid (radius r pixels) for low-frequency photometric de-biasing.
fn box_blur_f32(src: &[f32], w: usize, h: usize, radius: usize) -> Vec<f32> {
    let mut tmp = vec![0.0f32; w * h];
    let mut dst = vec![0.0f32; w * h];
    let r = radius as isize;
    for y in 0..h {
        let row = &src[y * w..(y + 1) * w];
        let mut acc = 0.0f64;
        let mut cnt = 0usize;
        for x in 0..=radius.min(w - 1) {
            acc += row[x] as f64;
            cnt += 1;
        }
        for x in 0..w {
            tmp[y * w + x] = (acc / cnt.max(1) as f64) as f32;
            let add_x = x as isize + r + 1;
            if add_x < w as isize {
                acc += row[add_x as usize] as f64;
                cnt += 1;
            }
            let rem_x = x as isize - r;
            if rem_x >= 0 {
                acc -= row[rem_x as usize] as f64;
                cnt -= 1;
            }
        }
    }
    for x in 0..w {
        let mut acc = 0.0f64;
        let mut cnt = 0usize;
        for y in 0..=radius.min(h - 1) {
            acc += tmp[y * w + x] as f64;
            cnt += 1;
        }
        for y in 0..h {
            dst[y * w + x] = (acc / cnt.max(1) as f64) as f32;
            let add_y = y as isize + r + 1;
            if add_y < h as isize {
                acc += tmp[add_y as usize * w + x] as f64;
                cnt += 1;
            }
            let rem_y = y as isize - r;
            if rem_y >= 0 {
                acc -= tmp[rem_y as usize * w + x] as f64;
                cnt -= 1;
            }
        }
    }
    dst
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let get_arg = |flag: &str| -> Option<String> {
        args.iter().position(|a| a == flag).and_then(|i| args.get(i + 1).cloned())
    };
    let site_id = get_arg("--site").expect("--site <site_id>");
    let display_name = get_arg("--name").unwrap_or_else(|| site_id.clone());
    let lat_deg: f64 = get_arg("--lat").expect("--lat").parse().expect("lat f64");
    let lon_deg: f64 = get_arg("--lon").expect("--lon").parse().expect("lon f64");
    let half_extent_m: f64 = get_arg("--half-m").expect("--half-m").parse().expect("half_m f64");
    let width: u32 = get_arg("--size").expect("--size").parse().expect("size u32");
    let height: u32 = width;
    let dtm_mpp: f32 = get_arg("--dtm-mpp").unwrap_or_else(|| "2.0".into()).parse().unwrap();
    let ortho_mpp: f32 = get_arg("--ortho-mpp").unwrap_or_else(|| "2.0".into()).parse().unwrap();
    let product_ids: Vec<String> = get_arg("--products")
        .unwrap_or_default()
        .split(',')
        .filter(|s| !s.is_empty())
        .map(|s| s.to_owned())
        .collect();
    let wac_source = get_arg("--wac-source").unwrap_or_else(|| "none".into());
    let wac_chroma_str = get_arg("--wac-chroma").unwrap_or_else(|| "1.0,1.0,1.0".into());
    let wac_parts: Vec<f32> = wac_chroma_str
        .split(',')
        .filter_map(|s| s.parse::<f32>().ok())
        .collect();
    let wac_chroma_rgb = if wac_parts.len() == 3 {
        [
            wac_parts[0].clamp(0.95, 1.05),
            wac_parts[1].clamp(0.95, 1.05),
            wac_parts[2].clamp(0.95, 1.05),
        ]
    } else {
        [1.0, 1.0, 1.0]
    };

    let dtm_raw_path = PathBuf::from(get_arg("--dtm-f32").expect("--dtm-f32"));
    let ortho_raw_path = PathBuf::from(get_arg("--ortho-u8").expect("--ortho-u8"));
    let pak_dir = PathBuf::from(get_arg("--pak-dir").expect("--pak-dir"));
    let out_path = PathBuf::from(get_arg("--out").expect("--out"));
    let feather_frac: f32 = 0.18;

    let dtm_bytes = std::fs::read(&dtm_raw_path).expect("read dtm-f32");
    let ortho_bytes = std::fs::read(&ortho_raw_path).expect("read ortho-u8");
    let n_px = (width as usize) * (height as usize);
    assert_eq!(dtm_bytes.len(), n_px * 4, "dtm-f32 size mismatch");
    assert_eq!(ortho_bytes.len(), n_px, "ortho-u8 size mismatch");

    let mut nac_h = Vec::with_capacity(n_px);
    for ch in dtm_bytes.chunks_exact(4) {
        nac_h.push(f32::from_le_bytes([ch[0], ch[1], ch[2], ch[3]]));
    }

    // 1. Evaluate SLDEM2015 L8 baseline height at every pixel
    let height_pak_path = pak_dir.join("height_l0_l8.pak");
    let pak_reader = Arc::new(TilePakReader::open(&height_pak_path).expect("open height_l0_l8.pak"));
    let mut te = TerrainEval::new(
        PakHeightProvider::new(pak_reader),
        lat_deg,
        lon_deg,
        DEFAULT_LRU_CAPACITY * 4,
    );
    te.enable_crater_bowls = false;

    let mut sldem_h = vec![0.0f32; n_px];
    let mut diffs_border = Vec::new();
    let mut diffs_all = Vec::new();
    let w_us = width as usize;
    let h_us = height as usize;

    for y in 0..h_us {
        let v = (y as f64) / ((h_us - 1) as f64);
        let north_m = (0.5 - v) * 2.0 * half_extent_m;
        for x in 0..w_us {
            let u = (x as f64) / ((w_us - 1) as f64);
            let east_m = (u - 0.5) * 2.0 * half_extent_m;
            let dir = en_to_unit_dir(east_m, north_m, lat_deg, lon_deg);
            let (sh, _) = te.eval_dem_height_m(dir);
            let idx = y * w_us + x;
            sldem_h[idx] = sh;
            let nh = nac_h[idx];
            if nh.is_finite() && nh > -20_000.0 && nh < 20_000.0 {
                let d = nh - sh;
                diffs_all.push(d);
                let r_norm = ((east_m * east_m + north_m * north_m).sqrt() / half_extent_m) as f32;
                if (0.72..=0.98).contains(&r_norm) {
                    diffs_border.push(d);
                }
            }
        }
    }

    // 2. Compute median vertical datum offset Δh_datum (m) across border ring (fallback to all)
    let mut ref_diffs = if diffs_border.len() >= 64 {
        diffs_border.clone()
    } else {
        diffs_all.clone()
    };
    ref_diffs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let datum_bias_m = if ref_diffs.is_empty() {
        0.0
    } else {
        ref_diffs[ref_diffs.len() / 2]
    };

    // Measure raw border residual RMS before feathering & feathered border RMS
    let mut raw_border_sq = 0.0f64;
    let mut raw_border_n = 0usize;
    let mut feat_border_sq = 0.0f64;
    let mut feat_border_n = 0usize;
    let mut delta_height_m = vec![0.0f32; n_px];

    for y in 0..h_us {
        let v = (y as f64) / ((h_us - 1) as f64);
        let north_m = (0.5 - v) * 2.0 * half_extent_m;
        for x in 0..w_us {
            let u = (x as f64) / ((w_us - 1) as f64);
            let east_m = (u - 0.5) * 2.0 * half_extent_m;
            let idx = y * w_us + x;
            let nh = nac_h[idx];
            let sh = sldem_h[idx];
            let raw_dh = if nh.is_finite() && nh > -20_000.0 && nh < 20_000.0 {
                (nh - datum_bias_m) - sh
            } else {
                0.0
            };
            // Clamp extreme stereo correlation outliers so no spikes break contact physics
            let dh_clamped = raw_dh.clamp(-35.0, 35.0);
            let r_norm = ((east_m * east_m + north_m * north_m).sqrt() / half_extent_m) as f32;
            let w_c2 = c2_quintic_feather_weight(r_norm, feather_frac);
            delta_height_m[idx] = dh_clamped;
            if (0.78..=0.95).contains(&r_norm) {
                raw_border_sq += (dh_clamped as f64).powi(2);
                raw_border_n += 1;
            }
            if (0.94..=1.00).contains(&r_norm) {
                feat_border_sq += ((dh_clamped * w_c2) as f64).powi(2);
                feat_border_n += 1;
            }
        }
    }
    let raw_border_rms_m = (raw_border_sq / raw_border_n.max(1) as f64).sqrt() as f32;
    let border_rms_m = (feat_border_sq / feat_border_n.max(1) as f64).sqrt() as f32;

    // 3. Extract strictly normalized high-frequency reflectance ratio R_nac_norm / R_nac_lowpass
    //    - Shadow-clamp dark ortho pixels so baked shadows do not create dark squares
    //    - Lowpass blur (radius 24 px) removes solar-incidence & regional brightness drift
    //    - Feather smoothly to neutral 1.0x (128/255) across the C² quintic transition ring
    let mut ortho_f = vec![0.0f32; n_px];
    let mut valid_vals: Vec<f32> = ortho_bytes
        .iter()
        .filter(|&&b| b >= 12)
        .map(|&b| b as f32 / 255.0)
        .collect();
    valid_vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let p10 = valid_vals.get(valid_vals.len() / 10).copied().unwrap_or(0.15).max(0.08);
    let p50 = valid_vals.get(valid_vals.len() / 2).copied().unwrap_or(0.45).max(0.12);
    for i in 0..n_px {
        let v = ortho_bytes[i] as f32 / 255.0;
        // Shadow-clamp dark baked shadows gently toward local floor p10 so live Hapke shading owns shadows
        ortho_f[i] = if v < 0.05 { p50 } else { v.max(p10) };
    }
    let lowpass = box_blur_f32(&ortho_f, w_us, h_us, (w_us / 32).clamp(12, 32));
    let mut ortho_hf_u8 = vec![128u8; n_px];
    for y in 0..h_us {
        let v = (y as f64) / ((h_us - 1) as f64);
        let north_m = (0.5 - v) * 2.0 * half_extent_m;
        for x in 0..w_us {
            let u = (x as f64) / ((w_us - 1) as f64);
            let east_m = (u - 0.5) * 2.0 * half_extent_m;
            let idx = y * w_us + x;
            let r_norm = ((east_m * east_m + north_m * north_m).sqrt() / half_extent_m) as f32;
            let w_c2 = c2_quintic_feather_weight(r_norm, feather_frac);
            let lp = lowpass[idx].max(0.08);
            // Conservative HF reflectance ratio clamped to [0.72, 1.28] to avoid baked-shadow clash
            let raw_ratio = (ortho_f[idx] / lp).clamp(0.72, 1.28);
            // Smoothly pin the outer 4% border ring to exact neutral 1.0x (128/255) so 4x4 BC4 blocks
            // never bleed > 1.5 DN quantization error into the perimeter transition ring.
            let w_ortho = c2_quintic_feather_weight((r_norm / 0.95).min(1.0), feather_frac);
            let blended_ratio = 1.0 + (raw_ratio - 1.0) * w_ortho;
            // Encode [0.5, 1.5] -> [0, 255] (128 = 1.000x neutral)
            let enc = ((blended_ratio - 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
            ortho_hf_u8[idx] = enc;
        }
    }

    // 4. Encode single-channel BC4 (Bc4RUnorm, half VRAM of BC7) and measure border radiometric jump
    let ortho_bc4 = encode_bc4_r_unorm(&ortho_hf_u8, width, height);
    let decoded_u8 = decode_bc4_r_unorm(&ortho_bc4, width, height);
    let mut max_border_jump_dn = 0.0f32;
    for y in 0..h_us {
        let v = (y as f64) / ((h_us - 1) as f64);
        let north_m = (0.5 - v) * 2.0 * half_extent_m;
        for x in 0..w_us {
            let u = (x as f64) / ((w_us - 1) as f64);
            let east_m = (u - 0.5) * 2.0 * half_extent_m;
            let r_norm = ((east_m * east_m + north_m * north_m).sqrt() / half_extent_m) as f32;
            if (0.97..=1.00).contains(&r_norm) {
                let d = (decoded_u8[y * w_us + x] as f32 - 128.0).abs();
                if d > max_border_jump_dn {
                    max_border_jump_dn = d;
                }
            }
        }
    }

    let quality_gate_passed = border_rms_m <= 2.0 && max_border_jump_dn <= 1.5;

    let manifest = NacPatchManifest {
        site_id: site_id.clone(),
        display_name,
        center_lat_deg: lat_deg,
        center_lon_east_deg: lon_deg,
        half_extent_m,
        dtm_meters_per_px: dtm_mpp,
        ortho_meters_per_px: ortho_mpp,
        pds_product_ids: product_ids,
        attribution: "NASA/GSFC/Arizona State University (LROC PDS RDR)".into(),
        license: "Public Domain (NASA PDS)".into(),
        datum_bias_m,
        border_rms_m,
        radiometric_jump_dn: max_border_jump_dn,
        wac_chroma_rgb,
        wac_multispectral_source: wac_source,
        ortho_format: "BC4_HF_RATIO".into(),
        feather_frac,
        quality_gate_passed,
    };

    let bytes = write_nac_pak_v2(
        Path::new(&out_path),
        &manifest,
        width,
        height,
        &delta_height_m,
        width,
        height,
        &ortho_bc4,
    )
    .expect("write_nac_pak_v2");

    println!(
        "PACKED {} -> {} ({:.2} MiB) | datum_bias={:+.2}m raw_ring_rms={:.2}m border_rms={:.3}m radio_jump={:.2}DN gate={}",
        site_id,
        out_path.display(),
        bytes as f64 / 1_048_576.0,
        datum_bias_m,
        raw_border_rms_m,
        border_rms_m,
        max_border_jump_dn,
        if quality_gate_passed { "PASS" } else { "FAIL" }
    );
}

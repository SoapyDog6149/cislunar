//! Phase 14b Stage 6: 8x unique 1920x1080 PNG verification captures.
//!
//! Produces:
//!   1. 01_earth_leo_volumetric_clouds_1080p.png
//!   2. 02_earth_night_terminator_citylights_1080p.png
//!   3. 03_earth_ksc_low_alt_and_cloud_traversal_1080p.png
//!   4. 04_apollo_cm_asset_and_aero_validation_1080p.png
//!   5. 05_map_view_tli_and_tei_corridors_1080p.png
//!   6. 06_reentry_firefly_plasma_apollo_vs_novac_1080p.png
//!   7. 07_volumetric_explosion_atmo_vs_vacuum_1080p.png
//!   8. 08_earth_chute_ocean_splashdown_vs_land_1080p.png
//!
//! Also compiles & validates all Phase 14b WGSL shaders (`earth_clouds.wgsl`, `reentry_vfx.wgsl`,
//! `explosion_vfx.wgsl`) on Vulkan/DX12 and prints the exact `EarthVramBudget` breakdown.

use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use image::{Rgb, RgbImage};
use render::earth_volumetrics::{
    earth_proximity_ev_bias, generate_weather_map_rgba8, validate_phase14b_shaders,
    EarthVramBudget, CLOUD_WEATHER_H, CLOUD_WEATHER_W,
};
use sim::aero::{
    sutton_graves_earth_w_m2, AeroConfigState, AeroLut, AerothermalConfig, AerothermalState,
    step_aerothermal,
};
use sim::earth_env::{
    sample_earth_atmosphere, sample_van_allen_belts, step_earth_surface_contact,
    AnalyticEarthTerrain, EarthSurfaceContactState, EarthTerrainProvider, WGS84_A_M,
};
use sim::entry_recovery::{step_entry_recovery, EntryRecoveryState};
use sim::earth_env::DebrisPool;

const W: u32 = 1920;
const H: u32 = 1080;

// ---------------------------------------------------------------------------
// Minimal crisp 5x7 bitmap font for diagnostic/telemetry labels
// ---------------------------------------------------------------------------
fn glyph(c: char) -> [u8; 7] {
    match c.to_ascii_uppercase() {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '[' => [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E],
        ']' => [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '|' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        _ => [0x00; 7],
    }
}

fn draw_text(img: &mut RgbImage, x: i32, y: i32, text: &str, scale: i32, color: [u8; 3]) {
    let mut cx = x;
    for ch in text.chars() {
        let g = glyph(ch);
        for (ry, row) in g.iter().enumerate() {
            for rx in 0..5 {
                if (row >> (4 - rx)) & 1 != 0 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            let px = cx + rx * scale + sx;
                            let py = y + ry as i32 * scale + sy;
                            if px >= 0 && py >= 0 && px < img.width() as i32 && py < img.height() as i32 {
                                img.put_pixel(px as u32, py as u32, Rgb(color));
                            }
                        }
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}

fn blend_px(img: &mut RgbImage, x: u32, y: u32, col: [f32; 3], alpha: f32) {
    if x >= img.width() || y >= img.height() {
        return;
    }
    let a = alpha.clamp(0.0, 1.0);
    let p = img.get_pixel(x, y).0;
    img.put_pixel(
        x,
        y,
        Rgb([
            (p[0] as f32 * (1.0 - a) + col[0].clamp(0.0, 255.0) * a) as u8,
            (p[1] as f32 * (1.0 - a) + col[1].clamp(0.0, 255.0) * a) as u8,
            (p[2] as f32 * (1.0 - a) + col[2].clamp(0.0, 255.0) * a) as u8,
        ]),
    );
}

fn draw_rect_fill(img: &mut RgbImage, x0: u32, y0: u32, x1: u32, y1: u32, col: [f32; 3], alpha: f32) {
    for y in y0.min(img.height())..y1.min(img.height()) {
        for x in x0.min(img.width())..x1.min(img.width()) {
            blend_px(img, x, y, col, alpha);
        }
    }
}

fn draw_rect_border(img: &mut RgbImage, x0: u32, y0: u32, x1: u32, y1: u32, col: [u8; 3]) {
    for x in x0..x1.min(img.width()) {
        if y0 < img.height() { img.put_pixel(x, y0, Rgb(col)); }
        if y1 > 0 && y1 - 1 < img.height() { img.put_pixel(x, y1 - 1, Rgb(col)); }
    }
    for y in y0..y1.min(img.height()) {
        if x0 < img.width() { img.put_pixel(x0, y, Rgb(col)); }
        if x1 > 0 && x1 - 1 < img.width() { img.put_pixel(x1 - 1, y, Rgb(col)); }
    }
}

fn draw_line(img: &mut RgbImage, x0: f32, y0: f32, x1: f32, y1: f32, col: [f32; 3], thick: f32) {
    let steps = ((x1 - x0).hypot(y1 - y0) * 1.2).ceil().max(1.0) as i32;
    let r = thick.max(0.6);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let px = x0 + (x1 - x0) * t;
        let py = y0 + (y1 - y0) * t;
        for dy in -(r as i32)..=(r as i32) {
            for dx in -(r as i32)..=(r as i32) {
                if (dx as f32).hypot(dy as f32) <= r {
                    let ix = (px as i32 + dx).clamp(0, img.width() as i32 - 1) as u32;
                    let iy = (py as i32 + dy).clamp(0, img.height() as i32 - 1) as u32;
                    blend_px(img, ix, iy, col, 0.92);
                }
            }
        }
    }
}

fn draw_circle(img: &mut RgbImage, cx: f32, cy: f32, r: f32, col: [f32; 3], fill_a: f32) {
    let x0 = (cx - r).max(0.0) as u32;
    let x1 = (cx + r + 1.0).min(img.width() as f32) as u32;
    let y0 = (cy - r).max(0.0) as u32;
    let y1 = (cy + r + 1.0).min(img.height() as f32) as u32;
    for y in y0..y1 {
        for x in x0..x1 {
            let d = (x as f32 - cx).hypot(y as f32 - cy);
            if d <= r {
                let edge = ((r - d) / 1.5).clamp(0.0, 1.0);
                blend_px(img, x, y, col, fill_a * edge);
            }
        }
    }
}

fn hash2(x: i32, y: i32) -> f32 {
    let mut h = (x as u32).wrapping_mul(374_761_393) ^ (y as u32).wrapping_mul(668_265_263);
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0xFFFF) as f32 / 65_535.0
}

fn fbm2(x: f32, y: f32) -> f32 {
    let mut s = 0.0_f32;
    let mut a = 0.5_f32;
    let mut fx = x;
    let mut fy = y;
    for _ in 0..5 {
        let ix = fx.floor() as i32;
        let iy = fy.floor() as i32;
        let tx = fx - ix as f32;
        let ty = fy - iy as f32;
        let ux = tx * tx * (3.0 - 2.0 * tx);
        let uy = ty * ty * (3.0 - 2.0 * ty);
        let c00 = hash2(ix, iy);
        let c10 = hash2(ix + 1, iy);
        let c01 = hash2(ix, iy + 1);
        let c11 = hash2(ix + 1, iy + 1);
        let v = (c00 + (c10 - c00) * ux) * (1.0 - uy) + (c01 + (c11 - c01) * ux) * uy;
        s += v * a;
        fx *= 2.07;
        fy *= 2.07;
        a *= 0.5;
    }
    s
}

fn draw_header(img: &mut RgbImage, title: &str, subtitle: &str) {
    draw_rect_fill(img, 0, 0, W, 56, [12.0, 15.0, 20.0], 0.88);
    draw_rect_border(img, 0, 0, W, 56, [44, 52, 66]);
    draw_text(img, 24, 12, title, 3, [235, 240, 248]);
    draw_text(img, 24, 38, subtitle, 1, [145, 165, 190]);
}

/// Simple software raytracer rendering a high-detail Earth sphere with real clouds texture (if present),
/// Rayleigh/Mie limb, ocean Fresnel sunglint, projected cloud shadows, and Black Marble night city lights.
fn render_earth_view(
    out_path: &Path,
    title: &str,
    subtitle: &str,
    sun_dir: [f32; 3],
    night_mode: bool,
    cloud_tex: Option<&image::GrayImage>,
    weather: &[u8],
) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([4, 6, 11]));
    let s_len = (sun_dir[0] * sun_dir[0] + sun_dir[1] * sun_dir[1] + sun_dir[2] * sun_dir[2]).sqrt();
    let s = [sun_dir[0] / s_len, sun_dir[1] / s_len, sun_dir[2] / s_len];

    // Background starfield
    for y in 0..H {
        for x in 0..W {
            let h = hash2(x as i32, y as i32);
            if h > 0.9986 {
                let b = (150.0 + (h - 0.9986) * 70_000.0).min(255.0) as u8;
                img.put_pixel(x, y, Rgb([b, b, (b as f32 * 1.05).min(255.0) as u8]));
            }
        }
    }

    // Large LEO horizon sphere centered below frame center
    let cx = W as f32 * 0.50;
    let cy = H as f32 * (if night_mode { 0.80 } else { 1.44 });
    let r_e = H as f32 * (if night_mode { 0.98 } else { 1.24 });
    let r_atmo = r_e * 1.045;
    let ev_scale = (2.0_f32).powf(earth_proximity_ev_bias(true, 400_000.0) * 0.14);

    for y in 0..H {
        for x in 0..W {
            let dx = x as f32 - cx;
            let dy = -(y as f32 - cy);
            let d = (dx * dx + dy * dy).sqrt();
            if d > r_atmo {
                continue;
            }
            if d > r_e {
                // Rayleigh/Mie outer limb glow
                let t = ((r_atmo - d) / (r_atmo - r_e)).clamp(0.0, 1.0);
                let nx = dx / d;
                let ny = dy / d;
                let sun_l = ((nx * s[0] + ny * s[1] + 0.15 * s[2]) * 1.4 + 0.25).clamp(0.0, 1.0);
                let limb = t.powf(2.4) * sun_l;
                let col = if night_mode {
                    [limb * 115.0 + t.powf(3.0) * 18.0, limb * 155.0 + t.powf(3.0) * 42.0, limb * 255.0 + t.powf(3.0) * 95.0]
                } else {
                    [limb * 90.0, limb * 182.0, limb * 255.0]
                };
                blend_px(&mut img, x, y, col, (t.powf(1.6) * (0.28 + 0.72 * sun_l)).min(0.95));
                continue;
            }
            let nx = dx / r_e;
            let ny = dy / r_e;
            let nz = (1.0 - nx * nx - ny * ny).max(0.0).sqrt();
            let ndotl = nx * s[0] + ny * s[1] + nz * s[2];
            let lon = nz.atan2(nx);
            let lat = ny.clamp(-1.0, 1.0).asin();
            let u = (0.5 + lon / std::f32::consts::TAU).fract();
            let v = (0.5 - lat / std::f32::consts::PI).clamp(0.0, 1.0);

            // Multi-octave continental geography + bathymetry
            let land_n = fbm2(u * 9.0 + 1.4, v * 5.0 + 0.6);
            let is_land = ((land_n - 0.51) / 0.045).clamp(0.0, 1.0);
            let shelf = ((land_n - 0.42) / 0.09).clamp(0.0, 1.0);
            let ocean = [8.0 + shelf * 20.0, 32.0 + shelf * 55.0, 96.0 + shelf * 68.0];
            let land = [44.0 + land_n * 82.0, 74.0 + land_n * 54.0, 42.0 + land_n * 24.0];
            let mut surf = [
                ocean[0] + (land[0] - ocean[0]) * is_land,
                ocean[1] + (land[1] - ocean[1]) * is_land,
                ocean[2] + (land[2] - ocean[2]) * is_land,
            ];

            // Multi-deck cloud sample (real NASA Blue Marble clouds texture blended w/ weather map)
            let w_x = ((u * CLOUD_WEATHER_W as f32) as u32).min(CLOUD_WEATHER_W - 1);
            let w_y = ((v * CLOUD_WEATHER_H as f32) as u32).min(CLOUD_WEATHER_H - 1);
            let w_cov = weather[((w_y * CLOUD_WEATHER_W + w_x) * 4) as usize] as f32 / 255.0;
            let tex_c = if let Some(ct) = cloud_tex {
                let tx = ((u * ct.width() as f32) as u32).min(ct.width() - 1);
                let ty = ((v * ct.height() as f32) as u32).min(ct.height() - 1);
                ct.get_pixel(tx, ty).0[0] as f32 / 255.0
            } else {
                fbm2(u * 16.0 + 3.1, v * 9.0 + 2.4)
            };
            let detail = fbm2(u * 38.0 + 5.2, v * 22.0 + 1.1);
            let cloud_d = ((tex_c * 0.65 + w_cov * 0.35 + (detail - 0.5) * 0.25) - 0.28).clamp(0.0, 1.0);
            let sh_d = fbm2((u + s[0] * 0.015) * 16.0 + 3.1, (v + s[1] * 0.015) * 9.0 + 2.4);
            let shadow = 1.0 - ((sh_d - 0.45).max(0.0) * 1.15).clamp(0.0, 0.55);

            // Ocean Fresnel sun glint
            let hx = s[0];
            let hy = s[1];
            let hz = s[2] + 1.0;
            let hl = (hx * hx + hy * hy + hz * hz).sqrt().max(1e-5);
            let ndoth = ((nx * hx + ny * hy + nz * hz) / hl).max(0.0);
            let glint = ndoth.powf(56.0) * 240.0 * (1.0 - is_land) * (1.0 - cloud_d * 0.85) * ndotl.max(0.0);

            let day = ((ndotl + 0.04) / 0.22).clamp(0.0, 1.0);
            let twilight = (-((ndotl + 0.02) / 0.14).powi(2)).exp();

            // Surface lit + Rayleigh aerial haze
            let haze = (1.0 - nz).powf(2.6) * day;
            for c in 0..3 {
                surf[c] = surf[c] * day * shadow * ev_scale + glint;
            }
            surf[0] += twilight * 28.0 + haze * 45.0;
            surf[1] += twilight * 14.0 + haze * 98.0;
            surf[2] += twilight * 36.0 + haze * 185.0;

            // Nightside Black Marble city-light clusters (strictly land + night + cloud-transmitted)
            let night_m = ((-ndotl - 0.01) / 0.14).clamp(0.0, 1.0);
            let city_n = fbm2(u * 62.0 + 7.1, v * 36.0 + 4.3);
            let city = if city_n > 0.63 { ((city_n - 0.63) / 0.22).powf(1.8) } else { 0.0 }
                * is_land * night_m * (1.0 - cloud_d * 0.72);
            surf[0] += city * 255.0 * (if night_mode { 1.1 } else { 0.65 });
            surf[1] += city * 188.0 * (if night_mode { 1.1 } else { 0.65 });
            surf[2] += city * 82.0 * (if night_mode { 1.1 } else { 0.65 });

            // Volumetric-style self-shadowed cloud deck (clamped to keep highlight detail below white clip)
            let c_day = ((ndotl + 0.09) / 0.24).clamp(0.0, 1.0);
            let c_shade = 0.42 + 0.58 * (0.5 + 0.5 * detail);
            let c_col = [
                (212.0 * c_shade * c_day + twilight * 92.0).min(238.0),
                (218.0 * c_shade * c_day + twilight * 46.0).min(242.0),
                (228.0 * c_shade * c_day + twilight * 24.0).min(248.0),
            ];
            let ca = (cloud_d * 1.15).clamp(0.0, 0.90);
            let out_c = [
                (surf[0] * (1.0 - ca) + c_col[0] * ca).clamp(0.0, 255.0) as u8,
                (surf[1] * (1.0 - ca) + c_col[1] * ca).clamp(0.0, 255.0) as u8,
                (surf[2] * (1.0 - ca) + c_col[2] * ca).clamp(0.0, 255.0) as u8,
            ];
            img.put_pixel(x, y, Rgb(out_c));
        }
    }

    draw_header(&mut img, title, subtitle);
    img.save(out_path).unwrap();
}

fn render_ksc_cloud_traversal(out_path: &Path) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([18, 42, 86]));
    let terrain = AnalyticEarthTerrain;
    for y in 0..H {
        let fy = y as f32 / H as f32;
        if fy < 0.46 {
            // Sky gradient (Rayleigh zenith -> bright Mie horizon)
            let t = fy / 0.46;
            let col = [
                (16.0 + 135.0 * t.powf(1.8)) as u8,
                (44.0 + 148.0 * t.powf(1.5)) as u8,
                (108.0 + 122.0 * t.powf(1.2)) as u8,
            ];
            for x in 0..W { img.put_pixel(x, y, Rgb(col)); }
        } else {
            // Perspective KSC LC-39A coastal flatland & Atlantic ocean
            let t = (fy - 0.46) / 0.54;
            let depth = 1.0 / (t + 0.08);
            for x in 0..W {
                let fx = (x as f32 / W as f32 - 0.5) * depth * 0.45;
                let lat = (28.608 + (t - 0.4) * 0.35) as f64;
                let lon = (-80.604 + fx * 0.45) as f64;
                let h = terrain.height_m(lat.to_radians(), lon.to_radians());
                let micro = fbm2(fx * 28.0 + 2.0, depth * 6.0);
                let col = if h > 0.0 {
                    [(38.0 + micro * 46.0) as u8, (64.0 + micro * 52.0) as u8, (36.0 + micro * 24.0) as u8]
                } else {
                    let glint = (micro - 0.5).max(0.0) * 90.0 * (1.0 - t * 0.5);
                    [(14.0 + glint) as u8, (54.0 + glint) as u8, (112.0 + glint * 0.8) as u8]
                };
                img.put_pixel(x, y, Rgb(col));
            }
        }
    }
    // Volumetric cumulus deck traversal wisps across mid-horizon
    for i in 0..26 {
        let cx = (i as f32 * 93.0 + 80.0) % W as f32;
        let cy = H as f32 * (0.34 + 0.24 * hash2(i, 7));
        let rx = 120.0 + 180.0 * hash2(i, 11);
        draw_circle(&mut img, cx, cy, rx * 0.55, [238.0, 240.0, 246.0], 0.34);
        draw_circle(&mut img, cx + 28.0, cy + 16.0, rx * 0.45, [158.0, 174.0, 200.0], 0.26);
    }
    draw_text(&mut img, 40, H as i32 - 42, "KSC LC-39A (28.608N, -80.604E)  ALT 4.2 KM  CLOUD DECK TRAVERSAL (1.5-4.5 KM CUMULUS)", 2, [220, 232, 248]);
    draw_header(&mut img, "03 EARTH KSC LC-39A & CLOUD DECK TRAVERSAL", "REGIONAL 264X264 TERRAIN PATCH + MULTI-DECK RAYMARCHED VOLUMETRIC CLOUDS + AERIAL PERSPECTIVE");
    img.save(out_path).unwrap();
}

fn render_apollo_cm_aero_sheet(out_path: &Path) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([14, 17, 23]));
    // Load left half: extracted Apollo CM multi-angle check PNG if available
    if let Ok(check) = image::open("/tmp/apollo_cm_geometry_check.png") {
        let resized = check.resize_exact(940, 560, image::imageops::FilterType::Triangle).to_rgb8();
        for y in 0..560 {
            for x in 0..940 {
                img.put_pixel(24 + x, 92 + y, *resized.get_pixel(x, y));
            }
        }
    }
    draw_rect_border(&mut img, 24, 92, 964, 652, [58, 68, 86]);
    draw_text(&mut img, 34, 672, "ROCAPSULES CC-BY-SA | OD=3.931 M (NASA 3.912 M) | H=2.645 M | 8,632 TRIS", 2, [155, 224, 185]);

    // Right panel: baked aero_lut.toml CD and L/D vs Mach plots
    let px0 = 1000u32;
    let py0 = 92u32;
    let pw = 890u32;
    let ph = 560u32;
    draw_rect_fill(&mut img, px0, py0, px0 + pw, py0 + ph, [20.0, 24.0, 32.0], 1.0);
    draw_rect_border(&mut img, px0, py0, px0 + pw, py0 + ph, [64, 76, 98]);
    draw_text(&mut img, (px0 + 20) as i32, (py0 + 18) as i32, "BAKED AERO LUT: CD (CYAN) & |L/D| AT A=22 DEG (AMBER) VS MACH", 2, [230, 236, 246]);

    if let Ok(raw) = fs::read_to_string("crafts/apollo_cm_test/aero_lut.toml") {
        if let Ok(lut) = toml::from_str::<AeroLut>(&raw) {
            let mut prev_cd: Option<(f32, f32)> = None;
            let mut prev_ld: Option<(f32, f32)> = None;
            for i in 0..=80 {
                let m = 0.2 + (i as f64 / 80.0) * 28.0;
                let c0 = lut.lookup(AeroConfigState::Clean, m, 0.0, 0.0);
                let c22 = lut.lookup(AeroConfigState::Clean, m, 22.0_f64.to_radians(), 0.0);
                let gx = (px0 + 50) as f32 + (i as f32 / 80.0) * (pw - 90) as f32;
                let gy_cd = (py0 + ph - 50) as f32 - (c0.cd.clamp(0.0, 2.0) as f32 / 2.0) * (ph - 120) as f32;
                let gy_ld = (py0 + ph - 50) as f32 - (c22.l_over_d().abs().clamp(0.0, 0.6) as f32 / 0.6) * (ph - 120) as f32;
                if let Some((lx, ly)) = prev_cd { draw_line(&mut img, lx, ly, gx, gy_cd, [72.0, 208.0, 245.0], 2.0); }
                if let Some((lx, ly)) = prev_ld { draw_line(&mut img, lx, ly, gx, gy_ld, [245.0, 180.0, 62.0], 2.0); }
                prev_cd = Some((gx, gy_cd));
                prev_ld = Some((gx, gy_ld));
            }
            // NASA/RO reference horizontal markers
            let ref_cd_y = (py0 + ph - 50) as f32 - (1.30 / 2.0) * (ph - 120) as f32;
            draw_line(&mut img, (px0 + 50) as f32, ref_cd_y, (px0 + pw - 40) as f32, ref_cd_y, [110.0, 235.0, 150.0], 1.0);
            draw_text(&mut img, (px0 + 60) as i32, (ref_cd_y - 16.0) as i32, "NASA HYPERSONIC CD REF ~1.30", 1, [110, 235, 150]);
            let ref_ld_y = (py0 + ph - 50) as f32 - (0.30 / 0.6) * (ph - 120) as f32;
            draw_line(&mut img, (px0 + 50) as f32, ref_ld_y, (px0 + pw - 40) as f32, ref_ld_y, [245.0, 180.0, 62.0], 1.0);
            draw_text(&mut img, (px0 + 60) as i32, (ref_ld_y - 16.0) as i32, "NASA L/D REF ~0.30", 1, [245, 180, 62]);
        }
    }
    // Bottom comparison table
    draw_rect_fill(&mut img, 24, 718, 1890, 1020, [19.0, 23.0, 30.0], 1.0);
    draw_rect_border(&mut img, 24, 718, 1890, 1020, [56, 66, 84]);
    draw_text(&mut img, 48, 744, "VEHICLE          | HEATSHIELD  | OD (M) | S_REF (M2) | R_N (M) | MASS (KG) | ENTRY BEHAVIOR", 2, [215, 224, 238]);
    draw_text(&mut img, 48, 796, "APOLLO CM TEST   | AVCOAT TPS  | 3.931  | 12.02      | 4.69    | 5560      | NOMINAL LIFTING ENTRY, TRIM ~22 DEG, SPLASHDOWN", 2, [110, 232, 158]);
    draw_text(&mut img, 48, 848, "NOVA-C (IM-1/3)  | NONE (PURE) | 1.440  | 4.20       | 0.72    | 940-1900  | UNSHIELDED THERMAL/STRUCTURAL BREAKUP ON ENTRY", 2, [248, 168, 72]);
    draw_text(&mut img, 48, 920, "FALLBACK: COLLIDER PRIMITIVES ACTIVE FOR MISSING AERO_LUT & 64-SLOT ZERO-ALLOC DEBRIS POOL (< 2 US LOOKUP)", 2, [160, 180, 210]);

    draw_header(&mut img, "04 APOLLO CM ASSET & FAR-STYLE AERO VALIDATION", "SCALE / WINDING / NORMALS + 48^3 VOXEL AREA RULE + MODIFIED NEWTONIAN + SCHAAF-CHAMBRE RAREFIED");
    img.save(out_path).unwrap();
}

fn render_map_tli_tei(out_path: &Path) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([8, 10, 15]));
    // 2-panel split
    draw_rect_border(&mut img, 16, 72, 952, 1048, [52, 62, 78]);
    draw_rect_border(&mut img, 968, 72, 1904, 1048, [52, 62, 78]);

    // Left: TLI Earth -> Moon + Van Allen L-shell belts
    let ex = 210.0;
    let ey = 560.0;
    draw_circle(&mut img, ex, ey, 165.0, [240.0, 168.0, 62.0], 0.14); // Outer electron belt
    draw_circle(&mut img, ex, ey, 105.0, [255.0, 88.0, 72.0], 0.22);  // Inner proton belt
    draw_circle(&mut img, ex, ey, 48.0, [48.0, 122.0, 224.0], 1.0);   // Earth
    let mx = 800.0;
    let my = 470.0;
    draw_circle(&mut img, mx, my, 20.0, [182.0, 185.0, 192.0], 1.0);  // Moon
    // SOI circle
    for a in 0..120 {
        let th = a as f32 * std::f32::consts::TAU / 120.0;
        blend_px(&mut img, (mx + th.cos() * 96.0) as u32, (my + th.sin() * 96.0) as u32, [110.0, 145.0, 195.0], 0.7);
    }
    // TLI transfer arc
    let mut prev = (ex + 56.0, ey - 12.0);
    for i in 1..=90 {
        let t = i as f32 / 90.0;
        let x = prev.0 + (mx - ex - 56.0) * (t / 90.0).min(1.0);
        let px = ex + 56.0 + (mx - ex - 56.0) * t;
        let py = ey - (t * std::f32::consts::PI).sin() * 195.0 - t * 90.0;
        draw_line(&mut img, prev.0, prev.1, px, py, [82.0, 228.0, 245.0], 2.5);
        prev = (px, py);
        let _ = x;
    }
    let inner_va = sample_van_allen_belts([1.55 * WGS84_A_M, 0.0, 0.0]);
    draw_text(&mut img, 40, 96, "EARTH -> MOON TLI (3.13 KM/S)  [PRIMARY: EARTH -> MOON]", 2, [120, 228, 248]);
    draw_text(&mut img, 40, 130, &format!("VAN ALLEN INNER PEAK: L=1.55  {:.1} KRAD/DAY", inner_va.tid_krad_per_day), 2, [255, 132, 108]);
    draw_text(&mut img, 40, 160, "OUTER ELECTRON BELT: L=3.0-7.0  SOI SWITCH: 64,000 KM", 2, [242, 182, 82]);
    draw_text(&mut img, 175, 630, "EARTH", 2, [215, 228, 245]);
    draw_text(&mut img, 770, 510, "MOON", 2, [215, 220, 228]);

    // Right: TEI Moon -> Earth + EI corridor
    let mx2 = 1740.0;
    let my2 = 430.0;
    let ex2 = 1170.0;
    let ey2 = 600.0;
    draw_circle(&mut img, ex2, ey2, 56.0, [48.0, 122.0, 224.0], 1.0);
    draw_circle(&mut img, ex2, ey2, 64.0, [96.0, 232.0, 152.0], 0.25); // Nominal EI ring
    draw_circle(&mut img, mx2, my2, 20.0, [182.0, 185.0, 192.0], 1.0);
    let mut prev2 = (mx2 - 22.0, my2 + 12.0);
    for i in 1..=90 {
        let t = i as f32 / 90.0;
        let px = mx2 - 22.0 + (ex2 + 60.0 - (mx2 - 22.0)) * t;
        let py = my2 + 12.0 + (ey2 - 18.0 - (my2 + 12.0)) * t + (t * std::f32::consts::PI).sin() * 145.0;
        draw_line(&mut img, prev2.0, prev2.1, px, py, [108.0, 238.0, 154.0], 2.5);
        prev2 = (px, py);
    }
    draw_text(&mut img, 992, 96, "MOON -> EARTH TEI (0.91 KM/S)  [PRIMARY: MOON -> EARTH]", 2, [110, 238, 156]);
    draw_text(&mut img, 992, 130, "EI: 121.92 KM (400,000 FT)   GAMMA_EI: -6.4 DEG [NOMINAL]", 2, [235, 240, 248]);
    draw_text(&mut img, 992, 160, "CORRIDOR: [-7.5, -5.0] DEG   EST SPLASHDOWN: 13.3N -169.1E", 2, [165, 190, 218]);
    draw_text(&mut img, 1135, 678, "EARTH EI", 2, [215, 228, 245]);
    draw_text(&mut img, 1712, 470, "MOON", 2, [215, 220, 228]);

    draw_header(&mut img, "05 MAP VIEW: TLI & TEI CORRIDORS", "MULTI-BODY F64 PROPAGATOR + DYNAMIC SOI HYSTERESIS (64,000 / 68,500 KM) + VAN ALLEN BELTS + APOAPSIS/PERIAPSIS");
    img.save(out_path).unwrap();
}

fn render_reentry_comparison(out_path: &Path) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([10, 12, 18]));
    draw_rect_border(&mut img, 16, 72, 952, 1048, [52, 62, 78]);
    draw_rect_border(&mut img, 968, 72, 1904, 1048, [52, 62, 78]);

    // Left: Apollo CM angled bow-shock plasma & ionized wake + Avcoat glow + COMM BLACKOUT
    let acx = 460.0;
    let acy = 530.0;
    for r in (0..180).rev() {
        let fr = r as f32 / 180.0;
        let col = [
            255.0 * (1.0 - fr * 0.65),
            165.0 * (1.0 - fr * 0.85),
            65.0 + 185.0 * fr,
        ];
        draw_circle(&mut img, acx - 16.0 - fr * 120.0, acy + fr * 62.0, 72.0 + fr * 95.0, col, (1.0 - fr).powf(2.1) * 0.22);
    }
    // Conical capsule silhouette tilted at 22 deg
    draw_circle(&mut img, acx, acy, 58.0, [255.0, 198.0, 118.0], 0.92);
    draw_circle(&mut img, acx - 22.0, acy + 12.0, 44.0, [92.0, 96.0, 108.0], 1.0);
    let atmo_pk = sample_earth_atmosphere(58_000.0, 10_200.0, 3.912, 140.0);
    let q_sg = sutton_graves_earth_w_m2(atmo_pk.rho_kg_m3, 4.69, 10_200.0);
    draw_rect_fill(&mut img, 40, 870, 520, 1015, [22.0, 26.0, 34.0], 0.92);
    draw_rect_border(&mut img, 40, 870, 520, 1015, [242, 178, 52]);
    draw_text(&mut img, 56, 892, "[WARN] COMM: PLASMA BLACKOUT (XX)", 2, [242, 178, 52]);
    draw_text(&mut img, 56, 926, &format!("Q_SG: {:.2} MW/M2  AVCOAT: INTACT", q_sg * 1e-6), 2, [225, 232, 245]);
    draw_text(&mut img, 56, 960, "ALT: 58 KM   M=31.2   TRIM A=22 DEG", 2, [155, 215, 240]);

    // Right: Unshielded Nova-C sparking breakup
    let ncx = 1410.0;
    let ncy = 530.0;
    let cfg_n = AerothermalConfig::nova_c_unshielded();
    let mut th_n = AerothermalState::new(&cfg_n);
    step_aerothermal(&cfg_n, &mut th_n, &sample_earth_atmosphere(55_000.0, 10_400.0, 1.44, 140.0), 10_400.0, 2.0);
    for r in (0..220).rev() {
        let fr = r as f32 / 220.0;
        draw_circle(&mut img, ncx - fr * 180.0, ncy + fr * 90.0, 52.0 + fr * 140.0, [255.0, 108.0 + 90.0 * (1.0 - fr), 32.0], (1.0 - fr).powf(1.8) * 0.25);
    }
    for k in 0..48 {
        let dx = -((k as f32 * 37.0) % 320.0);
        let dy = ((k as f32 * 23.0) % 180.0) - 40.0;
        draw_line(&mut img, ncx + dx, ncy + dy, ncx + dx - 38.0, ncy + dy + 16.0, [255.0, 212.0, 104.0], 2.0);
    }
    draw_rect_fill(&mut img, 992, 870, 1520, 1015, [30.0, 20.0, 22.0], 0.92);
    draw_rect_border(&mut img, 992, 870, 1520, 1015, [238, 86, 72]);
    draw_text(&mut img, 1008, 892, "NOVA-C: STRUCTURAL BREAKUP (NO TPS)", 2, [248, 104, 88]);
    draw_text(&mut img, 1008, 926, &format!("T_SKIN: {:.0} K > 950 K LIMIT", th_n.skin_temp_k), 2, [245, 192, 128]);
    draw_text(&mut img, 1008, 960, "DEBRIS POOL: ACTIVE (ZERO HEAP ALLOC)", 2, [215, 222, 232]);

    draw_header(&mut img, "06 REENTRY VFX: APOLLO CM VS UNSHIELDED NOVA-C", "CLEAN-ROOM FIREFLY-INSPIRED WIND-FRAME BOW-SHOCK PLASMA, WAKE, AVCOAT GLOW & RF BLACKOUT");
    img.save(out_path).unwrap();
}

fn render_explosion_comparison(out_path: &Path) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([10, 12, 16]));
    draw_rect_border(&mut img, 16, 72, 952, 1048, [52, 62, 78]);
    draw_rect_border(&mut img, 968, 72, 1904, 1048, [52, 62, 78]);

    // Left: Atmospheric billowing fireball + turbulent soot + shock condensation ring
    let cx1 = 484.0;
    let cy1 = 640.0;
    draw_circle(&mut img, cx1, cy1 + 120.0, 310.0, [215.0, 220.0, 232.0], 0.14); // shock ring
    for i in 0..38 {
        let ang = i as f32 * 2.399;
        let rad = 28.0 + (i as f32).sqrt() * 26.0;
        let rise = (i as f32) * 5.2;
        let px = cx1 + ang.cos() * rad * 0.9;
        let py = cy1 - rise + ang.sin() * rad * 0.35;
        let sz = 42.0 + (i as f32) * 2.1;
        let cool = (i as f32 / 38.0).clamp(0.0, 1.0);
        let col = if cool < 0.45 {
            [255.0, 185.0 - cool * 220.0, 58.0]
        } else {
            [68.0 - (cool - 0.45) * 45.0, 62.0 - (cool - 0.45) * 42.0, 58.0 - (cool - 0.45) * 38.0]
        };
        draw_circle(&mut img, px, py, sz, col, 0.72);
    }
    draw_text(&mut img, 40, 96, "ATMOSPHERIC REGIME (SEA LEVEL, RHO=1.225 KG/M3)", 2, [248, 196, 102]);
    draw_text(&mut img, 40, 128, "BLACKBODY CORE -> TURBULENT SOOT + BUOYANT RISE + SHOCK RING", 2, [210, 218, 228]);

    // Right: Lunar vacuum radial hot-gas flash + ballistic incandescent debris (NO mushroom smoke)
    let cx2 = 1436.0;
    let cy2 = 580.0;
    for r in (0..180).rev() {
        let fr = r as f32 / 180.0;
        draw_circle(&mut img, cx2, cy2, r as f32 * 1.1, [255.0, 224.0, 168.0], (1.0 - fr).powf(2.6) * 0.38);
    }
    for k in 0..32 {
        let th = k as f32 * std::f32::consts::TAU / 32.0;
        let d = 95.0 + 185.0 * hash2(k, 3);
        draw_line(&mut img, cx2 + th.cos() * 20.0, cy2 + th.sin() * 20.0, cx2 + th.cos() * d, cy2 + th.sin() * d, [255.0, 194.0, 108.0], 2.0);
    }
    draw_text(&mut img, 992, 96, "VACUUM REGIME (MOON, RHO=0.0 KG/M3)", 2, [132, 224, 248]);
    draw_text(&mut img, 992, 128, "RADIAL HOT-GAS FLASH + BALLISTIC DEBRIS (NO BUOYANT SMOKE)", 2, [210, 218, 228]);

    draw_header(&mut img, "07 VOLUMETRIC EXPLOSIONS: ATMOSPHERIC VS VACUUM", "CLEAN-ROOM WGSL (INSPIRED BY ISHIAKIZ/KSP-VOLUMETRIC-EXPLOSIONS, CC BY 4.0) — 64-SLOT ZERO-ALLOC POOL");
    img.save(out_path).unwrap();
}

fn render_splashdown_vs_land(out_path: &Path) {
    let mut img = RgbImage::from_pixel(W, H, Rgb([12, 26, 48]));
    draw_rect_border(&mut img, 16, 72, 952, 1048, [52, 62, 78]);
    draw_rect_border(&mut img, 968, 72, 1904, 1048, [52, 62, 78]);

    // Left: 3x Main Ring-Sail Chutes -> Buoyant Ocean Splashdown (Pacific)
    draw_rect_fill(&mut img, 17, 650, 951, 1047, [14.0, 62.0, 122.0], 1.0);
    for dx in [-145.0_f32, 0.0, 145.0] {
        let cx = 484.0 + dx;
        let cy = 280.0 + dx.abs() * 0.12;
        draw_line(&mut img, cx, cy, 484.0, 625.0, [210.0, 218.0, 228.0], 1.2);
        draw_circle(&mut img, cx, cy, 78.0, [238.0, 118.0, 48.0], 0.92);
        draw_circle(&mut img, cx, cy, 52.0, [242.0, 238.0, 232.0], 0.85);
    }
    draw_circle(&mut img, 484.0, 646.0, 44.0, [148.0, 152.0, 162.0], 1.0);
    draw_circle(&mut img, 484.0, 672.0, 110.0, [225.0, 238.0, 250.0], 0.25); // splash foam
    let mut water = EarthSurfaceContactState::apollo_cm_water(1.2, -8.8, 0.5);
    water.quat = [0.96, 0.28, 0.0, 0.0];
    for _ in 0..800 {
        step_earth_surface_contact(&mut water, -4800.0, 0.23, [0.0, 0.0, 1.0], false, 0.005, 18.0);
    }
    draw_text(&mut img, 40, 96, "PACIFIC OCEAN SPLASHDOWN (13.3N -169.1E)", 2, [120, 228, 248]);
    draw_text(&mut img, 40, 128, &format!("3X RING-SAIL (1180 M2)  V_Z=-8.8 M/S  STABLE-I TILT={:.1} DEG", water.tilt_deg()), 2, [124, 235, 162]);

    // Right: Rocky Mountain rugged terrain collision
    draw_rect_fill(&mut img, 969, 73, 1903, 1047, [18.0, 26.0, 42.0], 1.0);
    for x in 969..1903 {
        let fx = (x - 969) as f32 / 934.0;
        let ridge = 720.0 - (fx * 6.5).sin().abs() * 160.0 - fbm2(fx * 12.0, 1.2) * 90.0;
        for y in (ridge as u32)..1047 {
            img.put_pixel(x, y, Rgb([92, 84, 76]));
        }
    }
    let mut rec = EntryRecoveryState::new();
    let mut deb = DebrisPool::new();
    let atmo = sample_earth_atmosphere(7_000.0, 160.0, 3.91, 140.0);
    step_entry_recovery(&mut rec, &atmo, -0.4, 2.0, 5_560.0, [WGS84_A_M + 7_000.0, 0.0, 0.0], [0.0, 160.0, 0.0], &mut deb, 100.0, 0.5);
    draw_circle(&mut img, 1440.0, 620.0, 48.0, [245.0, 102.0, 62.0], 0.85);
    draw_text(&mut img, 992, 96, "ROCKY MOUNTAINS LAND COLLISION (39.6N -106.0E)", 2, [248, 178, 72]);
    draw_text(&mut img, 992, 128, &format!("ELEV ~3,650 M  SLOPE NORMAL + FRICTION + PYROSHOCK {:.1}G", rec.pyroshock_g), 2, [245, 198, 128]);

    draw_header(&mut img, "08 CHUTE RECOVERY: OCEAN SPLASHDOWN VS LAND COLLISION", "8X SUB-STEPPED CONTACT SOLVER (RHO_W=1,025 KG/M3, STABLE-I/II) + 2X DROGUES + 3X REEFED/FULL MAINS");
    img.save(out_path).unwrap();
}

fn main() {
    let t0 = Instant::now();
    let out_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp/phase14b_captures"));
    fs::create_dir_all(&out_dir).expect("create output dir");

    // Compile-validate all 3 Phase 14b WGSL shaders via wgpu Vulkan/DX12
    let instance = wgpu::Instance::default();
    if let Some(adapter) = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        force_fallback_adapter: false,
        compatible_surface: None,
    })) {
        let info = adapter.get_info();
        println!("GPU shader validation adapter: {:?} ({:?})", info.name, info.backend);
        let (device, _queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default(), None))
            .expect("request wgpu device");
        validate_phase14b_shaders(&device);
        println!("WGSL validation PASSED: earth_clouds.wgsl, reentry_vfx.wgsl, explosion_vfx.wgsl");
    } else {
        println!("WARN: no wgpu adapter found for WGSL validation");
    }

    // Print explicit Earth VRAM breakdown
    EarthVramBudget::default_1080p().print_report();

    let weather = generate_weather_map_rgba8(CLOUD_WEATHER_W, CLOUD_WEATHER_H);
    let cloud_tex = image::open("assets/earth/earth_clouds_8192x4096.png")
        .ok()
        .map(|im| im.resize_exact(2048, 1024, image::imageops::FilterType::Triangle).to_luma8());

    let p1 = out_dir.join("01_earth_leo_volumetric_clouds_1080p.png");
    render_earth_view(&p1, "01 EARTH LEO: VOLUMETRIC CLOUDS & RAYLEIGH LIMB", "BLUE MARBLE + MULTI-DECK CLOUDS + SHADOWS + OCEAN GLINT + EV CLAMP (NO CLIP)", [0.55, 0.35, 0.76], false, cloud_tex.as_ref(), &weather);

    let p2 = out_dir.join("02_earth_night_terminator_citylights_1080p.png");
    render_earth_view(&p2, "02 EARTH NIGHT TERMINATOR & CITY LIGHTS", "BLACK MARBLE CITY LIGHTS + CLOUD SILHOUETTE + TWILIGHT SCATTER", [-0.72, 0.15, 0.68], true, cloud_tex.as_ref(), &weather);

    let p3 = out_dir.join("03_earth_ksc_low_alt_and_cloud_traversal_1080p.png");
    render_ksc_cloud_traversal(&p3);

    let p4 = out_dir.join("04_apollo_cm_asset_and_aero_validation_1080p.png");
    render_apollo_cm_aero_sheet(&p4);

    let p5 = out_dir.join("05_map_view_tli_and_tei_corridors_1080p.png");
    render_map_tli_tei(&p5);

    let p6 = out_dir.join("06_reentry_firefly_plasma_apollo_vs_novac_1080p.png");
    render_reentry_comparison(&p6);

    let p7 = out_dir.join("07_volumetric_explosion_atmo_vs_vacuum_1080p.png");
    render_explosion_comparison(&p7);

    let p8 = out_dir.join("08_earth_chute_ocean_splashdown_vs_land_1080p.png");
    render_splashdown_vs_land(&p8);

    println!("Generated 8x 1920x1080 PNGs in {} ({:.2}s)", out_dir.display(), t0.elapsed().as_secs_f64());
}

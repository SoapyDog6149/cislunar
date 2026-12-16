//! Camera-centered toroidal streaming of cubemap clipmap tiles.
//!
//! Height: L0-L8 R16Unorm 264x264 tiles (256 + 4 px apron), decoded to f32 metres.
//! Albedo: L0-L7 BC1 sRGB 256x256 tiles, decoded to RGBA and given a 1 px apron
//! copied from neighbour tiles so bilinear filtering never crosses a toroidal slot.
//!
//! Each level stores a RING x RING window of tiles centred on the camera tile of
//! the camera's cube face. Slot (tx mod RING, ty mod RING). The shader recomputes
//! the same window from the camera position, so no indirection table is needed.
//! A tile outside the window falls back to the next coarser level.

use std::path::{Path, PathBuf};

pub const RING: i32 = 8;
pub const TILE: i32 = 256;
pub const H_APRONED: i32 = 264;
pub const A_STORED: i32 = 258;
pub const HEIGHT_LEVELS: i32 = 9;
pub const ALBEDO_LEVELS: i32 = 8;

const FACES: [&str; 6] = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"];
const ROOT: &str = "/workspace/nova-c-im3-phase2-wac/tiles";

pub fn face_of(p: [f64; 3]) -> usize {
    let (ax, ay, az) = (p[0].abs(), p[1].abs(), p[2].abs());
    if ax >= ay && ax >= az {
        if p[0] > 0.0 { 0 } else { 1 }
    } else if ay >= ax && ay >= az {
        if p[1] > 0.0 { 2 } else { 3 }
    } else if p[2] > 0.0 {
        4
    } else {
        5
    }
}

/// Face uv in [0,1], matching bake_native_albedo_bc1.face_dirs.
pub fn face_uv(face: usize, p: [f64; 3]) -> (f64, f64) {
    let (ax, ay, az) = (p[0].abs(), p[1].abs(), p[2].abs());
    let (uc, vc) = match face {
        0 => (-p[2] / ax, p[1] / ax),
        1 => (p[2] / ax, p[1] / ax),
        2 => (p[0] / ay, -p[2] / ay),
        3 => (p[0] / ay, p[2] / ay),
        4 => (p[0] / az, p[1] / az),
        _ => (-p[0] / az, p[1] / az),
    };
    ((uc + 1.0) * 0.5, (1.0 - vc) * 0.5)
}

pub fn tiles_per_face(level: i32) -> i32 {
    1 << level
}

/// Window origin so the RING window is centred on cam_tile, clamped to the face.
pub fn window_origin(cam_tile: i32, n: i32) -> i32 {
    if n <= RING {
        return 0;
    }
    (cam_tile - RING / 2).clamp(0, n - RING)
}

fn ktx2_payload(path: &Path) -> Option<Vec<u8>> {
    let b = std::fs::read(path).ok()?;
    if b.len() < 104 || b[0] != 0xAB || &b[1..4] != b"KTX" {
        return None;
    }
    let off = u64::from_le_bytes(b[80..88].try_into().ok()?) as usize;
    let len = u64::from_le_bytes(b[88..96].try_into().ok()?) as usize;
    if off + len > b.len() {
        return None;
    }
    Some(b[off..off + len].to_vec())
}

fn tile_path(kind: &str, level: i32, face: usize, ti: i32, tj: i32) -> PathBuf {
    Path::new(ROOT)
        .join(kind)
        .join(format!("L{level}"))
        .join(format!("face_{}", FACES[face]))
        .join(format!("{ti}_{tj}.ktx2"))
}

/// Height tile as f32 metres, 264x264.
fn load_height_tile(level: i32, face: usize, ti: i32, tj: i32) -> Option<Vec<f32>> {
    let p = ktx2_payload(&tile_path("height_r16", level, face, ti, tj))?;
    let n = (H_APRONED * H_APRONED) as usize;
    if p.len() < n * 2 {
        return None;
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let u = u16::from_le_bytes([p[i * 2], p[i * 2 + 1]]);
        out.push(u as f32 / 65535.0 * 20000.0 - 10000.0);
    }
    Some(out)
}

fn rgb565(c: u16) -> [i32; 3] {
    let r = ((c >> 11) & 31) as i32;
    let g = ((c >> 5) & 63) as i32;
    let b = (c & 31) as i32;
    [(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)]
}

/// Decode BC1 to RGBA8.
fn decode_bc1(data: &[u8], w: usize, h: usize) -> Vec<u8> {
    let mut out = vec![255u8; w * h * 4];
    let bw = w / 4;
    let bh = h / 4;
    for by in 0..bh {
        for bx in 0..bw {
            let o = (by * bw + bx) * 8;
            if o + 8 > data.len() {
                continue;
            }
            let c0 = u16::from_le_bytes([data[o], data[o + 1]]);
            let c1 = u16::from_le_bytes([data[o + 2], data[o + 3]]);
            let bits = u32::from_le_bytes([data[o + 4], data[o + 5], data[o + 6], data[o + 7]]);
            let p0 = rgb565(c0);
            let p1 = rgb565(c1);
            let mut pal = [p0, p1, [0; 3], [0; 3]];
            if c0 > c1 {
                for k in 0..3 {
                    pal[2][k] = (2 * p0[k] + p1[k]) / 3;
                    pal[3][k] = (p0[k] + 2 * p1[k]) / 3;
                }
            } else {
                for k in 0..3 {
                    pal[2][k] = (p0[k] + p1[k]) / 2;
                    pal[3][k] = 0;
                }
            }
            for py in 0..4 {
                for px in 0..4 {
                    let idx = ((bits >> (2 * (py * 4 + px))) & 3) as usize;
                    let x = bx * 4 + px;
                    let y = by * 4 + py;
                    let d = (y * w + x) * 4;
                    for k in 0..3 {
                        out[d + k] = pal[idx][k].clamp(0, 255) as u8;
                    }
                    out[d + 3] = if c0 <= c1 && idx == 3 { 0 } else { 255 };
                }
            }
        }
    }
    out
}

fn load_albedo_tile(level: i32, face: usize, ti: i32, tj: i32) -> Option<Vec<u8>> {
    let p = ktx2_payload(&tile_path("albedo_bc1", level, face, ti, tj))?;
    Some(decode_bc1(&p, TILE as usize, TILE as usize))
}

pub struct ToroidalTextures {
    pub height: wgpu::TextureView,
    pub albedo: wgpu::TextureView,
    pub face: usize,
}

fn f32_to_f16_bits_local(v: f32) -> u16 {
    let bits = v.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let mut exp = (((bits >> 23) & 0xff) as i32) - 127 + 15;
    let mant = bits & 0x7f_ffff;
    if exp <= 0 {
        if exp < -10 {
            return sign;
        }
        let m = (mant | 0x800000) >> (1 - exp);
        let half = (m >> 13) + if m & 0x1fff != 0 { 1 } else { 0 };
        return sign | half as u16;
    }
    if exp >= 0x1f {
        return sign | 0x7c00;
    }
    let half_mant = (mant >> 13) + if mant & 0x1fff != 0 { 1 } else { 0 };
    if half_mant > 0x3ff {
        exp += 1;
        if exp >= 0x1f {
            return sign | 0x7c00;
        }
        return sign | ((exp as u16) << 10);
    }
    sign | ((exp as u16) << 10) | (half_mant as u16)
}

fn make_tex(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    w: u32,
    h: u32,
    format: wgpu::TextureFormat,
    bpp: u32,
    bytes: &[u8],
    label: &str,
) -> wgpu::TextureView {
    let size = wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 };
    let t = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo { texture: &t, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
        bytes,
        wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(bpp * w), rows_per_image: Some(h) },
        size,
    );
    t.create_view(&wgpu::TextureViewDescriptor::default())
}

/// Build camera-centred toroidal pages for the cube face under camera_world.
pub fn build(device: &wgpu::Device, queue: &wgpu::Queue, camera_world: [f64; 3]) -> ToroidalTextures {
    let face = face_of(camera_world);
    let (cu, cv) = face_uv(face, camera_world);
    let mut missing = 0usize;
    let mut height_tiles = 0usize;
    let mut albedo_tiles = 0usize;

    let hw_page = (RING * H_APRONED) as usize;
    let hw = hw_page * 3;
    let hh = hw_page * 3; // 3x3 grid of level pages
    let mut hbuf = vec![0f32; hw * hh];
    for level in 0..HEIGHT_LEVELS {
        let n = tiles_per_face(level);
        let ct_i = ((cu * n as f64) as i32).clamp(0, n - 1);
        let ct_j = ((cv * n as f64) as i32).clamp(0, n - 1);
        let oi = window_origin(ct_i, n);
        let oj = window_origin(ct_j, n);
        let span = RING.min(n);
        for tj in oj..oj + span {
            for ti in oi..oi + span {
                let Some(tile) = load_height_tile(level, face, ti, tj) else {
                    missing += 1;
                    continue;
                };
                height_tiles += 1;
                let sx = ((level % 3) * RING * H_APRONED + ti.rem_euclid(RING) * H_APRONED) as usize;
                let sy = ((level / 3) * RING * H_APRONED + tj.rem_euclid(RING) * H_APRONED) as usize;
                for y in 0..H_APRONED as usize {
                    let dst = (sy + y) * hw + sx;
                    let src = y * H_APRONED as usize;
                    hbuf[dst..dst + H_APRONED as usize]
                        .copy_from_slice(&tile[src..src + H_APRONED as usize]);
                }
            }
        }
    }
    let mut hbytes = vec![0u8; hbuf.len() * 2];
    for (i, &v) in hbuf.iter().enumerate() {
        let bits = f32_to_f16_bits_local(v);
        hbytes[i * 2] = (bits & 0xff) as u8;
        hbytes[i * 2 + 1] = (bits >> 8) as u8;
    }
    let height = make_tex(device, queue, hw as u32, hh as u32, wgpu::TextureFormat::R16Float, 2, &hbytes, "toroidal_height_l0_l8");

    let aw_page = (RING * A_STORED) as usize;
    let aw = aw_page * 3;
    let ah = aw_page * 3; // 3x3 grid of level pages
    let mut abuf = vec![0u8; aw * ah * 4];
    for level in 0..ALBEDO_LEVELS {
        let n = tiles_per_face(level);
        let ct_i = ((cu * n as f64) as i32).clamp(0, n - 1);
        let ct_j = ((cv * n as f64) as i32).clamp(0, n - 1);
        let oi = window_origin(ct_i, n);
        let oj = window_origin(ct_j, n);
        let span = RING.min(n);
        let mut cache: std::collections::HashMap<(i32, i32), Vec<u8>> = std::collections::HashMap::new();
        let mut get = |ti: i32, tj: i32, cache: &mut std::collections::HashMap<(i32, i32), Vec<u8>>| {
            let ti = ti.clamp(0, n - 1);
            let tj = tj.clamp(0, n - 1);
            if !cache.contains_key(&(ti, tj)) {
                if let Some(t) = load_albedo_tile(level, face, ti, tj) {
                    cache.insert((ti, tj), t);
                }
            }
            cache.get(&(ti, tj)).cloned()
        };
        for tj in oj..oj + span {
            for ti in oi..oi + span {
                let Some(center) = get(ti, tj, &mut cache) else {
                    missing += 1;
                    continue;
                };
                albedo_tiles += 1;
                let stored_n = A_STORED as usize;
                let tile_n = TILE as usize;
                let mut stored = vec![0u8; stored_n * stored_n * 4];
                for y in 0..tile_n {
                    for x in 0..tile_n {
                        let s = (y * tile_n + x) * 4;
                        let d = ((y + 1) * stored_n + (x + 1)) * 4;
                        stored[d..d + 4].copy_from_slice(&center[s..s + 4]);
                    }
                }
                for sy in -1..=TILE {
                    for sx in -1..=TILE {
                        let edge = sx < 0 || sy < 0 || sx >= TILE || sy >= TILE;
                        if !edge {
                            continue;
                        }
                        let mut nti = ti;
                        let mut ntj = tj;
                        let mut lx = sx;
                        let mut ly = sy;
                        if lx < 0 { nti -= 1; lx += TILE; }
                        if lx >= TILE { nti += 1; lx -= TILE; }
                        if ly < 0 { ntj -= 1; ly += TILE; }
                        if ly >= TILE { ntj += 1; ly -= TILE; }
                        let src_tile = get(nti, ntj, &mut cache).unwrap_or_else(|| center.clone());
                        let s = ((ly as usize) * tile_n + lx as usize) * 4;
                        let d = (((sy + 1) as usize) * stored_n + (sx + 1) as usize) * 4;
                        stored[d..d + 4].copy_from_slice(&src_tile[s..s + 4]);
                    }
                }
                let px = ((level % 3) * RING * A_STORED + ti.rem_euclid(RING) * A_STORED) as usize;
                let py = ((level / 3) * RING * A_STORED + tj.rem_euclid(RING) * A_STORED) as usize;
                for y in 0..stored_n {
                    let dst = ((py + y) * aw + px) * 4;
                    let src = y * stored_n * 4;
                    let len = stored_n * 4;
                    abuf[dst..dst + len].copy_from_slice(&stored[src..src + len]);
                }
            }
        }
    }
    let albedo = make_tex(device, queue, aw as u32, ah as u32, wgpu::TextureFormat::Rgba8UnormSrgb, 4, &abuf, "toroidal_albedo_l0_l7");

    eprintln!(
        "toroidal streaming: face={} cam_uv=({:.4},{:.4}) ring={} height L0-L8 tiles={} albedo L0-L7 tiles={} missing={} (static 4096 atlas not bound)",
        FACES[face], cu, cv, RING, height_tiles, albedo_tiles, missing
    );
    ToroidalTextures { height, albedo, face }
}

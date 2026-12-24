//! Camera-centered toroidal streaming of cubemap clipmap tiles.
//!
//! Height: L0-L8 R16Unorm 264x264 tiles (256 + 4 px apron), uploaded losslessly
//! as `Rg8Unorm` (little-endian low/high bytes of the 16-bit unorm height,
//! decoded in WGSL to `[-10000, +10000]` m at uniform 0.305 m resolution with
//! zero optional wgpu features).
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

/// R16Unorm value representing ~0.0 m in [-10000, +10000] m (32768 -> +0.15 m).
const NEUTRAL_HEIGHT_LO: u8 = 0x00;
const NEUTRAL_HEIGHT_HI: u8 = 0x80;

const FACES: [&str; 6] = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"];

/// Resolve toroidal tile root: `NOVA_TILES_ROOT`, else relative `assets/tiles`.
pub fn tiles_root() -> PathBuf {
    if let Ok(p) = std::env::var("NOVA_TILES_ROOT") {
        if !p.is_empty() {
            return PathBuf::from(p);
        }
    }
    PathBuf::from("assets/tiles")
}

/// Encode a height in metres `[-10000, +10000]` into little-endian R16Unorm bytes
/// stored in an `Rg8Unorm` texel.
pub fn encode_height_m_to_rg8(h_m: f32) -> [u8; 2] {
    let norm = ((h_m + 10_000.0) / 20_000.0).clamp(0.0, 1.0);
    let u = (norm * 65_535.0).round() as u16;
    [(u & 0xff) as u8, (u >> 8) as u8]
}

/// Decode an `Rg8Unorm` texel back into metres, matching `tor_height_texel` in WGSL.
pub fn decode_height_rg8_to_m(rg: [u8; 2]) -> f32 {
    let u = (rg[0] as f32) + (rg[1] as f32) * 256.0;
    u * (20_000.0 / 65_535.0) - 10_000.0
}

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
    let (ax, ay, az) = (p[0].abs().max(1e-30), p[1].abs().max(1e-30), p[2].abs().max(1e-30));
    let (uc, vc) = match face {
        0 => (-p[2] / ax, p[1] / ax),
        1 => (p[2] / ax, p[1] / ax),
        2 => (p[0] / ay, -p[2] / ay),
        3 => (p[0] / ay, p[2] / ay),
        4 => (p[0] / az, p[1] / az),
        _ => (-p[0] / az, p[1] / az),
    };
    (((uc + 1.0) * 0.5).clamp(0.0, 1.0), ((1.0 - vc) * 0.5).clamp(0.0, 1.0))
}

pub fn tiles_per_face(level: i32) -> i32 {
    1 << level
}

/// Window origin so the RING window is centred on cam_tile, clamped to the face.
pub fn window_origin(cam_tile: i32, n: i32) -> i32 {
    window_origin_ring(cam_tile, n, RING)
}

pub fn window_origin_ring(cam_tile: i32, n: i32, ring: i32) -> i32 {
    if n <= ring {
        return 0;
    }
    (cam_tile - ring / 2).clamp(0, n - ring)
}

fn ktx2_payload_from_bytes(b: &[u8]) -> Option<Vec<u8>> {
    if b.len() < 104 || b[0] != 0xAB || &b[1..4] != b"KTX" {
        return None;
    }
    let off = usize::try_from(u64::from_le_bytes(b[80..88].try_into().ok()?)).ok()?;
    let len = usize::try_from(u64::from_le_bytes(b[88..96].try_into().ok()?)).ok()?;
    let end = off.checked_add(len)?;
    if end > b.len() {
        return None;
    }
    Some(b[off..end].to_vec())
}

fn ktx2_payload(path: &Path) -> Option<Vec<u8>> {
    let b = std::fs::read(path).ok()?;
    ktx2_payload_from_bytes(&b)
}

fn tile_path(root: &Path, kind: &str, level: i32, face: usize, ti: i32, tj: i32) -> PathBuf {
    root.join(kind)
        .join(format!("L{level}"))
        .join(format!("face_{}", FACES[face]))
        .join(format!("{ti}_{tj}.ktx2"))
}

/// Height tile as raw little-endian R16Unorm bytes (264x264 x 2 bytes).
fn load_height_tile_rg8(root: &Path, level: i32, face: usize, ti: i32, tj: i32) -> Option<Vec<u8>> {
    let p = ktx2_payload(&tile_path(root, "height_r16", level, face, ti, tj))?;
    let want = (H_APRONED as usize) * (H_APRONED as usize) * 2;
    if p.len() < want {
        return None;
    }
    Some(p[..want].to_vec())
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

fn load_albedo_tile(root: &Path, level: i32, face: usize, ti: i32, tj: i32) -> Option<Vec<u8>> {
    let p = ktx2_payload(&tile_path(root, "albedo_bc1", level, face, ti, tj))?;
    Some(decode_bc1(&p, TILE as usize, TILE as usize))
}

/// Max cube faces packed side-by-side in one atlas (2 keeps width ≤ 16384).
pub const MAX_RESIDENT_FACES: usize = 2;

/// Edge UV margin that pulls in an adjacent face for seam coverage.
const SEAM_UV_MARGIN: f64 = 0.20;

pub struct ToroidalTextures {
    pub height: wgpu::TextureView,
    pub albedo: wgpu::TextureView,
    /// Packed resident face indices (0..5). Unused slots are 0x7.
    pub faces: [usize; MAX_RESIDENT_FACES],
    pub face_count: usize,
    /// Primary camera face (faces[0]).
    pub face: usize,
    /// Effective RING used for this atlas (8 single-face, 5 dual-face under 8192 limit).
    pub ring: i32,
}

/// Pack face indices + count + ring into a f32-safe integer for `FrameUniforms._pad_local_n`.
/// Layout: bits 0..2/3..5/6..8 = face0/1/2 (7=empty), 9..11 = count, 12..15 = ring.
pub fn pack_faces_uniform(faces: &[usize]) -> f32 {
    pack_faces_uniform_with_ring(faces, RING)
}

pub fn pack_faces_uniform_with_ring(faces: &[usize], ring: i32) -> f32 {
    let count = faces.len().min(3);
    let mut v = (count as u32) << 9;
    for i in 0..3 {
        let f = if i < count { (faces[i] as u32) & 7 } else { 7 };
        v |= f << (3 * i);
    }
    v |= ((ring as u32) & 0xf) << 12;
    v as f32
}

/// Faces that share an edge with `face` when the camera UV is within `SEAM_UV_MARGIN` of that edge.
fn edge_neighbor_faces(face: usize, u: f64, v: f64) -> Vec<usize> {
    // Neighbour table: (u0, u1, v0, v1) → adjacent face index.
    // Matches bake_native_albedo_bc1 / face_uv conventions.
    let (u0, u1, v0, v1) = match face {
        0 => (4, 5, 2, 3), // +X: u0→+Z, u1→-Z, v0→+Y, v1→-Y
        1 => (5, 4, 2, 3), // -X: u0→-Z, u1→+Z, v0→+Y, v1→-Y
        2 => (1, 0, 5, 4), // +Y: u0→-X, u1→+X, v0→-Z, v1→+Z  (v decreases north in face_uv)
        3 => (1, 0, 4, 5), // -Y
        4 => (1, 0, 2, 3), // +Z: u0→-X, u1→+X, v0→+Y, v1→-Y
        _ => (0, 1, 2, 3), // -Z: u0→+X, u1→-X, v0→+Y, v1→-Y
    };
    let mut out = Vec::new();
    if u < SEAM_UV_MARGIN {
        out.push(u0);
    }
    if u > 1.0 - SEAM_UV_MARGIN {
        out.push(u1);
    }
    if v < SEAM_UV_MARGIN {
        out.push(v0);
    }
    if v > 1.0 - SEAM_UV_MARGIN {
        out.push(v1);
    }
    out
}

fn normalize3(p: [f64; 3]) -> [f64; 3] {
    let n = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-30);
    [p[0] / n, p[1] / n, p[2] / n]
}

/// Select primary + seam-adjacent faces (capped at `max_faces`) for frustum seam coverage.
pub fn select_resident_faces(camera_world: [f64; 3], max_faces: usize) -> Vec<usize> {
    let max_faces = max_faces.clamp(1, MAX_RESIDENT_FACES);
    let primary = face_of(camera_world);
    let (u, v) = face_uv(primary, camera_world);
    let mut faces = vec![primary];
    for n in edge_neighbor_faces(primary, u, v) {
        if !faces.contains(&n) {
            faces.push(n);
        }
    }
    // Limb samples: offset the camera direction in local east/north/up so a wide
    // orbital frustum that grazes a cube edge still pulls the adjacent face.
    let cam = normalize3(camera_world);
    // Build a crude tangent frame.
    let up = if cam[1].abs() < 0.9 {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let east = normalize3([
        up[1] * cam[2] - up[2] * cam[1],
        up[2] * cam[0] - up[0] * cam[2],
        up[0] * cam[1] - up[1] * cam[0],
    ]);
    let north = normalize3([
        cam[1] * east[2] - cam[2] * east[1],
        cam[2] * east[0] - cam[0] * east[2],
        cam[0] * east[1] - cam[1] * east[0],
    ]);
    const LIMB: f64 = 0.55;
    for (e, n) in [
        (LIMB, 0.0),
        (-LIMB, 0.0),
        (0.0, LIMB),
        (0.0, -LIMB),
        (LIMB, LIMB),
        (-LIMB, LIMB),
        (LIMB, -LIMB),
        (-LIMB, -LIMB),
    ] {
        let p = normalize3([
            cam[0] + east[0] * e + north[0] * n,
            cam[1] + east[1] * e + north[1] * n,
            cam[2] + east[2] * e + north[2] * n,
        ]);
        let f = face_of(p);
        if !faces.contains(&f) {
            faces.push(f);
        }
    }
    faces.truncate(max_faces);
    faces
}

fn create_empty_tex(
    device: &wgpu::Device,
    w: u32,
    h: u32,
    format: wgpu::TextureFormat,
    label: &str,
) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    })
}

fn write_tile(
    queue: &wgpu::Queue,
    tex: &wgpu::Texture,
    x: u32,
    y: u32,
    w: u32,
    h: u32,
    bpp: u32,
    bytes: &[u8],
) {
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: tex,
            mip_level: 0,
            origin: wgpu::Origin3d { x, y, z: 0 },
            aspect: wgpu::TextureAspect::All,
        },
        bytes,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(bpp * w),
            rows_per_image: Some(h),
        },
        wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
    );
}

/// Build camera-centred toroidal pages for the cube face(s) under camera_world.
/// Streams one tile at a time via `queue.write_texture` to avoid large
/// transient CPU staging buffers. When the camera UV sits near a cube edge
/// (or a wide limb sample crosses a seam), packs a second resident face
/// side-by-side so the shader can close right-limb seams.
///
/// Dual-face atlases use `RING=5` so width stays ≤ 8192 (llvmpipe / many mobile
/// limits). Single-face keeps full `RING=8`.
pub fn build(device: &wgpu::Device, queue: &wgpu::Queue, camera_world: [f64; 3]) -> ToroidalTextures {
    build_ex(device, queue, camera_world, MAX_RESIDENT_FACES)
}

/// Build toroidal textures honoring a Step 5 `StreamingPreset` (PLAN.md §4 tier budgets).
pub fn build_with_preset(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    camera_world: [f64; 3],
    preset: crate::StreamingPreset,
) -> ToroidalTextures {
    // Clamp resident faces so atlas width stays within 8192 px wgpu texture limit.
    let max_faces = preset.max_resident_faces.clamp(1, 2);
    build_ex(device, queue, camera_world, max_faces)
}

pub fn build_ex(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    camera_world: [f64; 3],
    max_faces: usize,
) -> ToroidalTextures {
    let root = tiles_root();
    let resident = select_resident_faces(camera_world, max_faces);
    let face_count = resident.len();
    let ring = if face_count > 1 { 5 } else { RING };
    let primary = resident[0];
    let (cu, cv) = face_uv(primary, camera_world);
    let mut missing = 0usize;
    let mut height_tiles = 0usize;
    let mut albedo_tiles = 0usize;

    // Step 5: if NOVA_TILES_PAK is set, decode resident height & albedo tiles in parallel
    // on background CPU worker threads (zero main-thread zstd/IO stalls).
    let env_paks = crate::pak::open_env_paks();
    let mut pak_decoded: std::collections::HashMap<crate::pak::TileKey, Vec<u8>> =
        std::collections::HashMap::new();
    if !env_paks.is_empty() {
        let mut keys = Vec::new();
        for &face in &resident {
            let (fcu, fcv) = face_uv(face, camera_world);
            for level in 0..HEIGHT_LEVELS {
                let n = tiles_per_face(level);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let span = ring.min(n);
                for tj in oj..oj + span {
                    for ti in oi..oi + span {
                        keys.push(crate::pak::TileKey::new(
                            crate::pak::TileKind::HeightR16,
                            level as u8,
                            face as u8,
                            ti as u32,
                            tj as u32,
                        ));
                    }
                }
            }
            for level in 0..ALBEDO_LEVELS {
                let n = tiles_per_face(level);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let span = ring.min(n);
                for tj in (oj - 1).max(0)..(oj + span + 1).min(n) {
                    for ti in (oi - 1).max(0)..(oi + span + 1).min(n) {
                        keys.push(crate::pak::TileKey::new(
                            crate::pak::TileKind::AlbedoBc1,
                            level as u8,
                            face as u8,
                            ti as u32,
                            tj as u32,
                        ));
                    }
                }
            }
        }
        keys.sort_unstable();
        keys.dedup();
        let pool = crate::pak::PakDecodePool::new(env_paks, 4);
        let batch = pool.decode_batch_parallel(&keys);
        for item in batch {
            if let Some(bytes) = item.bytes {
                pak_decoded.insert(item.key, bytes);
            }
        }
    }

    let hw_page = (ring * H_APRONED) as u32;
    let level_w = hw_page * 3;
    let level_h = hw_page * 3; // 3x3 grid of level pages
    let hw = level_w * face_count as u32;
    let hh = level_h;
    assert!(
        hw <= 8192 && hh <= 8192,
        "toroidal atlas {hw}x{hh} exceeds 8192 limit (faces={face_count} ring={ring})"
    );
    let h_tex = create_empty_tex(
        device,
        hw,
        hh,
        wgpu::TextureFormat::Rg8Unorm,
        "toroidal_height_l0_l8",
    );
    let mut neutral_h = vec![0u8; (H_APRONED * H_APRONED * 2) as usize];
    for px in neutral_h.chunks_exact_mut(2) {
        px[0] = NEUTRAL_HEIGHT_LO;
        px[1] = NEUTRAL_HEIGHT_HI;
    }

    for (face_slot, &face) in resident.iter().enumerate() {
        let (fcu, fcv) = face_uv(face, camera_world);
        let x_base = (face_slot as u32) * level_w;
        for level in 0..HEIGHT_LEVELS {
            let n = tiles_per_face(level);
            let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
            let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
            let oi = window_origin_ring(ct_i, n, ring);
            let oj = window_origin_ring(ct_j, n, ring);
            let span = ring.min(n);
            for tj in oj..oj + span {
                for ti in oi..oi + span {
                    let sx = x_base
                        + ((level % 3) * ring * H_APRONED + ti.rem_euclid(ring) * H_APRONED) as u32;
                    let sy = ((level / 3) * ring * H_APRONED + tj.rem_euclid(ring) * H_APRONED) as u32;
                    let h_key = crate::pak::TileKey::new(
                        crate::pak::TileKind::HeightR16,
                        level as u8,
                        face as u8,
                        ti as u32,
                        tj as u32,
                    );
                    let h_opt = pak_decoded
                        .get(&h_key)
                        .cloned()
                        .or_else(|| load_height_tile_rg8(&root, level, face, ti, tj));
                    match h_opt {
                        Some(tile) => {
                            height_tiles += 1;
                            write_tile(queue, &h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &tile);
                        }
                        None => {
                            missing += 1;
                            write_tile(queue, &h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &neutral_h);
                        }
                    }
                }
            }
        }
    }
    let height = h_tex.create_view(&wgpu::TextureViewDescriptor::default());

    let aw_page = (ring * A_STORED) as u32;
    let a_level_w = aw_page * 3;
    let a_level_h = aw_page * 3;
    let aw = a_level_w * face_count as u32;
    let ah = a_level_h;
    assert!(
        aw <= 8192 && ah <= 8192,
        "toroidal albedo atlas {aw}x{ah} exceeds 8192 limit (faces={face_count} ring={ring})"
    );
    let a_tex = create_empty_tex(
        device,
        aw,
        ah,
        wgpu::TextureFormat::Rgba8UnormSrgb,
        "toroidal_albedo_l0_l7",
    );
    let stored_n = A_STORED as usize;
    let tile_n = TILE as usize;
    let mut stored = vec![0u8; stored_n * stored_n * 4];

    for (face_slot, &face) in resident.iter().enumerate() {
        let (fcu, fcv) = face_uv(face, camera_world);
        let x_base = (face_slot as u32) * a_level_w;
        for level in 0..ALBEDO_LEVELS {
            let n = tiles_per_face(level);
            let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
            let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
            let oi = window_origin_ring(ct_i, n, ring);
            let oj = window_origin_ring(ct_j, n, ring);
            let span = ring.min(n);
            let mut cache: std::collections::HashMap<(i32, i32), Option<Vec<u8>>> =
                std::collections::HashMap::new();
            fn get_albedo<'a>(
                root: &Path,
                pak_decoded: &std::collections::HashMap<crate::pak::TileKey, Vec<u8>>,
                level: i32,
                face: usize,
                n: i32,
                ti: i32,
                tj: i32,
                cache: &'a mut std::collections::HashMap<(i32, i32), Option<Vec<u8>>>,
            ) -> Option<&'a [u8]> {
                if ti < 0 || ti >= n || tj < 0 || tj >= n {
                    return None;
                }
                cache
                    .entry((ti, tj))
                    .or_insert_with(|| {
                        let a_key = crate::pak::TileKey::new(
                            crate::pak::TileKind::AlbedoBc1,
                            level as u8,
                            face as u8,
                            ti as u32,
                            tj as u32,
                        );
                        if let Some(ktx_bytes) = pak_decoded.get(&a_key) {
                            let p = ktx2_payload_from_bytes(ktx_bytes)?;
                            return Some(decode_bc1(&p, TILE as usize, TILE as usize));
                        }
                        load_albedo_tile(root, level, face, ti, tj)
                    })
                    .as_deref()
            }
            for tj in oj..oj + span {
                for ti in oi..oi + span {
                    let Some(center) =
                        get_albedo(&root, &pak_decoded, level, face, n, ti, tj, &mut cache).map(|s| s.to_vec())
                    else {
                        missing += 1;
                        continue;
                    };
                    albedo_tiles += 1;
                    for y in 0..tile_n {
                        let s = y * tile_n * 4;
                        let d = ((y + 1) * stored_n + 1) * 4;
                        stored[d..d + tile_n * 4].copy_from_slice(&center[s..s + tile_n * 4]);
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
                            if lx < 0 {
                                nti -= 1;
                                lx += TILE;
                            }
                            if lx >= TILE {
                                nti += 1;
                                lx -= TILE;
                            }
                            if ly < 0 {
                                ntj -= 1;
                                ly += TILE;
                            }
                            if ly >= TILE {
                                ntj += 1;
                                ly -= TILE;
                            }
                            let d = (((sy + 1) as usize) * stored_n + (sx + 1) as usize) * 4;
                            if let Some(src_tile) =
                                get_albedo(&root, &pak_decoded, level, face, n, nti, ntj, &mut cache)
                            {
                                let s = ((ly as usize) * tile_n + lx as usize) * 4;
                                stored[d..d + 4].copy_from_slice(&src_tile[s..s + 4]);
                            } else {
                                let cx = sx.clamp(0, TILE - 1) as usize;
                                let cy = sy.clamp(0, TILE - 1) as usize;
                                let s = (cy * tile_n + cx) * 4;
                                stored[d..d + 4].copy_from_slice(&center[s..s + 4]);
                            }
                        }
                    }
                    let px = x_base
                        + ((level % 3) * ring * A_STORED + ti.rem_euclid(ring) * A_STORED) as u32;
                    let py =
                        ((level / 3) * ring * A_STORED + tj.rem_euclid(ring) * A_STORED) as u32;
                    write_tile(queue, &a_tex, px, py, A_STORED as u32, A_STORED as u32, 4, &stored);
                }
            }
        }
    }
    let albedo = a_tex.create_view(&wgpu::TextureViewDescriptor::default());

    let mut faces_arr = [7usize; MAX_RESIDENT_FACES];
    for (i, &f) in resident.iter().enumerate() {
        faces_arr[i] = f;
    }
    let face_names: Vec<&str> = resident.iter().map(|&f| FACES[f]).collect();
    eprintln!(
        "toroidal streaming: faces=[{}] cam_uv=({:.4},{:.4}) ring={} height L0-L8 tiles={} albedo L0-L7 tiles={} missing={} (static 4096 atlas not bound)",
        face_names.join(","),
        cu,
        cv,
        ring,
        height_tiles,
        albedo_tiles,
        missing
    );
    ToroidalTextures {
        height,
        albedo,
        faces: faces_arr,
        face_count,
        face: primary,
        ring,
    }
}


/// Per-frame streaming statistics from `ToroidalCache::update`.
#[derive(Clone, Copy, Debug, Default)]
pub struct ToroidalUpdateStats {
    pub new_height_tiles: usize,
    pub new_albedo_tiles: usize,
    pub missing_tiles: usize,
    pub page_in_ms: f64,
    pub rebuilt_atlases: bool,
}

/// Persistent GPU toroidal clipmap cache: opens `.pak` archives and allocates the
/// height (`L0–L8`) and albedo (`L0–L7`) atlas textures ONCE, then decodes and
/// uploads only newly-entered toroidal tile slots as the camera moves.
struct AsyncTileReq {
    is_albedo: bool,
    face_slot: usize,
    face: usize,
    level: i32,
    ti: i32,
    tj: i32,
}

struct AsyncTileRes {
    is_albedo: bool,
    face_slot: usize,
    face: usize,
    level: i32,
    ti: i32,
    tj: i32,
    bytes: Option<Vec<u8>>,
}

pub struct ToroidalCache {
    root: PathBuf,
    pak_readers: Vec<std::sync::Arc<crate::pak::TilePakReader>>,
    pak_pool: Option<crate::pak::PakDecodePool>,
    h_tex: Option<wgpu::Texture>,
    a_tex: Option<wgpu::Texture>,
    h_view: Option<wgpu::TextureView>,
    a_view: Option<wgpu::TextureView>,
    resident_faces: Vec<usize>,
    /// Fixed-slot face table used in live streaming mode (never destroys resident slots on face switch).
    live_slots: [Option<usize>; 2],
    ring: i32,
    h_slots: std::collections::HashMap<(usize, i32, i32, i32), (i32, i32)>,
    a_slots: std::collections::HashMap<(usize, i32, i32, i32), (i32, i32)>,
    neutral_h: Vec<u8>,
    async_tx: Option<std::sync::mpsc::Sender<AsyncTileReq>>,
    async_rx: Option<std::sync::mpsc::Receiver<AsyncTileRes>>,
    in_flight: std::collections::HashSet<(bool, usize, usize, i32, i32, i32)>,
}

fn spawn_toroidal_worker(
    root: PathBuf,
    pak_readers: Vec<std::sync::Arc<crate::pak::TilePakReader>>,
) -> (
    std::sync::mpsc::Sender<AsyncTileReq>,
    std::sync::mpsc::Receiver<AsyncTileRes>,
) {
    let (req_tx, req_rx) = std::sync::mpsc::channel::<AsyncTileReq>();
    let (res_tx, res_rx) = std::sync::mpsc::channel::<AsyncTileRes>();
    let _ = std::thread::Builder::new()
        .name("toroidal-tile-decode".into())
        .spawn(move || {
            let pool = if pak_readers.is_empty() {
                None
            } else {
                Some(crate::pak::PakDecodePool::new(pak_readers, 4))
            };
            let stored_n = A_STORED as usize;
            let tile_n = TILE as usize;
            let mut pending: Vec<AsyncTileReq> = Vec::new();
            while let Ok(first) = req_rx.recv() {
                pending.push(first);
                while let Ok(more) = req_rx.try_recv() {
                    pending.push(more);
                }
                // Coarsest levels first so fallback levels stay resident during 30x PDI.
                pending.sort_by_key(|r| (r.level, r.is_albedo));
                let batch = std::mem::take(&mut pending);
                for req in batch {
                let bytes = if !req.is_albedo {
                    let h_key = crate::pak::TileKey::new(
                        crate::pak::TileKind::HeightR16,
                        req.level as u8,
                        req.face as u8,
                        req.ti as u32,
                        req.tj as u32,
                    );
                    let from_pak = pool
                        .as_ref()
                        .and_then(|p| p.decode_batch_parallel(&[h_key]).into_iter().next())
                        .and_then(|item| item.bytes);
                    from_pak.or_else(|| load_height_tile_rg8(&root, req.level, req.face, req.ti, req.tj))
                } else {
                    let n = tiles_per_face(req.level);
                    let mut keys = Vec::with_capacity(9);
                    for ntj in (req.tj - 1).max(0)..=(req.tj + 1).min(n - 1) {
                        for nti in (req.ti - 1).max(0)..=(req.ti + 1).min(n - 1) {
                            keys.push(crate::pak::TileKey::new(
                                crate::pak::TileKind::AlbedoBc1,
                                req.level as u8,
                                req.face as u8,
                                nti as u32,
                                ntj as u32,
                            ));
                        }
                    }
                    let mut decoded: std::collections::HashMap<crate::pak::TileKey, Vec<u8>> =
                        std::collections::HashMap::new();
                    if let Some(ref p) = pool {
                        for item in p.decode_batch_parallel(&keys) {
                            if let Some(ktx) = item.bytes {
                                if let Some(payload) = ktx2_payload_from_bytes(&ktx) {
                                    decoded.insert(item.key, decode_bc1(&payload, tile_n, tile_n));
                                }
                            }
                        }
                    }
                    let get_a = |qti: i32, qtj: i32, dec: &mut std::collections::HashMap<crate::pak::TileKey, Vec<u8>>| -> Option<Vec<u8>> {
                        if qti < 0 || qti >= n || qtj < 0 || qtj >= n {
                            return None;
                        }
                        let k = crate::pak::TileKey::new(
                            crate::pak::TileKind::AlbedoBc1,
                            req.level as u8,
                            req.face as u8,
                            qti as u32,
                            qtj as u32,
                        );
                        if let Some(v) = dec.get(&k) {
                            return Some(v.clone());
                        }
                        let loaded = load_albedo_tile(&root, req.level, req.face, qti, qtj)?;
                        dec.insert(k, loaded.clone());
                        Some(loaded)
                    };
                    if let Some(center) = get_a(req.ti, req.tj, &mut decoded) {
                        let mut stored = vec![0u8; stored_n * stored_n * 4];
                        for y in 0..tile_n {
                            let s = y * tile_n * 4;
                            let d = ((y + 1) * stored_n + 1) * 4;
                            stored[d..d + tile_n * 4].copy_from_slice(&center[s..s + tile_n * 4]);
                        }
                        for sy in -1..=TILE {
                            for sx in -1..=TILE {
                                if sx >= 0 && sy >= 0 && sx < TILE && sy < TILE {
                                    continue;
                                }
                                let mut nti = req.ti;
                                let mut ntj = req.tj;
                                let mut lx = sx;
                                let mut ly = sy;
                                if lx < 0 { nti -= 1; lx += TILE; }
                                if lx >= TILE { nti += 1; lx -= TILE; }
                                if ly < 0 { ntj -= 1; ly += TILE; }
                                if ly >= TILE { ntj += 1; ly -= TILE; }
                                let d = (((sy + 1) as usize) * stored_n + (sx + 1) as usize) * 4;
                                if let Some(src_tile) = get_a(nti, ntj, &mut decoded) {
                                    let s = ((ly as usize) * tile_n + lx as usize) * 4;
                                    stored[d..d + 4].copy_from_slice(&src_tile[s..s + 4]);
                                } else {
                                    let cx = sx.clamp(0, TILE - 1) as usize;
                                    let cy = sy.clamp(0, TILE - 1) as usize;
                                    let s = (cy * tile_n + cx) * 4;
                                    stored[d..d + 4].copy_from_slice(&center[s..s + 4]);
                                }
                            }
                        }
                        Some(stored)
                    } else {
                        None
                    }
                };
                if res_tx
                    .send(AsyncTileRes {
                        is_albedo: req.is_albedo,
                        face_slot: req.face_slot,
                        face: req.face,
                        level: req.level,
                        ti: req.ti,
                        tj: req.tj,
                        bytes,
                    })
                    .is_err()
                {
                    return;
                }
                }
            }
        });
    (req_tx, res_rx)
}

impl ToroidalCache {
    pub fn new() -> Self {
        let root = tiles_root();
        let pak_readers = crate::pak::open_env_paks();
        let pak_pool = if pak_readers.is_empty() {
            None
        } else {
            Some(crate::pak::PakDecodePool::new(pak_readers.clone(), 4))
        };
        let mut neutral_h = vec![0u8; (H_APRONED * H_APRONED * 2) as usize];
        for px in neutral_h.chunks_exact_mut(2) {
            px[0] = NEUTRAL_HEIGHT_LO;
            px[1] = NEUTRAL_HEIGHT_HI;
        }
        Self {
            root,
            pak_readers,
            pak_pool,
            h_tex: None,
            a_tex: None,
            h_view: None,
            a_view: None,
            resident_faces: Vec::new(),
            live_slots: [None, None],
            ring: 0,
            h_slots: std::collections::HashMap::new(),
            a_slots: std::collections::HashMap::new(),
            neutral_h,
            async_tx: None,
            async_rx: None,
            in_flight: std::collections::HashSet::new(),
        }
    }

    /// Return the opened height `.pak` reader (if any) so `TerrainEval` can reuse it
    /// without reopening the 17.8 GiB archive.
    pub fn height_pak_reader(&self) -> Option<std::sync::Arc<crate::pak::TilePakReader>> {
        self.pak_readers
            .iter()
            .find(|r| r.find(crate::pak::TileKey::new(crate::pak::TileKind::HeightR16, 0, 0, 0, 0)).is_some())
            .cloned()
    }

    pub fn height_view(&self) -> Option<&wgpu::TextureView> {
        self.h_view.as_ref()
    }

    pub fn albedo_view(&self) -> Option<&wgpu::TextureView> {
        self.a_view.as_ref()
    }

    pub fn faces(&self) -> &[usize] {
        &self.resident_faces
    }

    pub fn ring(&self) -> i32 {
        self.ring
    }

    /// Incrementally update resident toroidal pages around `camera_world`.
    pub fn update(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        camera_world: [f64; 3],
        max_faces: usize,
    ) -> ToroidalUpdateStats {
        let t0 = std::time::Instant::now();
        let resident = select_resident_faces(camera_world, max_faces);
        let face_count = resident.len();
        let ring = if face_count > 1 { 5 } else { RING };

        let mut stats = ToroidalUpdateStats::default();
        if self.h_tex.is_none() || self.resident_faces != resident || self.ring != ring {
            let hw_page = (ring * H_APRONED) as u32;
            let hw = hw_page * 3 * face_count as u32;
            let hh = hw_page * 3;
            let h_tex = create_empty_tex(
                device,
                hw,
                hh,
                wgpu::TextureFormat::Rg8Unorm,
                "toroidal_height_l0_l8_cached",
            );
            let h_view = h_tex.create_view(&wgpu::TextureViewDescriptor::default());

            let aw_page = (ring * A_STORED) as u32;
            let aw = aw_page * 3 * face_count as u32;
            let ah = aw_page * 3;
            let a_tex = create_empty_tex(
                device,
                aw,
                ah,
                wgpu::TextureFormat::Rgba8UnormSrgb,
                "toroidal_albedo_l0_l7_cached",
            );
            let a_view = a_tex.create_view(&wgpu::TextureViewDescriptor::default());

            self.h_tex = Some(h_tex);
            self.h_view = Some(h_view);
            self.a_tex = Some(a_tex);
            self.a_view = Some(a_view);
            self.resident_faces = resident.clone();
            self.ring = ring;
            self.h_slots.clear();
            self.a_slots.clear();
            stats.rebuilt_atlases = true;
        }

        // Determine which height and albedo tile slots actually need paging in.
        let mut h_needed: Vec<(usize, usize, i32, i32, i32)> = Vec::new();
        let mut a_needed: Vec<(usize, usize, i32, i32, i32)> = Vec::new();
        let mut pak_keys: Vec<crate::pak::TileKey> = Vec::new();

        for (face_slot, &face) in resident.iter().enumerate() {
            let (fcu, fcv) = face_uv(face, camera_world);
            for level in 0..HEIGHT_LEVELS {
                let n = tiles_per_face(level);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let span = ring.min(n);
                for tj in oj..oj + span {
                    for ti in oi..oi + span {
                        let slot_k = (face_slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring));
                        if self.h_slots.get(&slot_k) != Some(&(ti, tj)) {
                            h_needed.push((face_slot, face, level, ti, tj));
                            if self.pak_pool.is_some() {
                                pak_keys.push(crate::pak::TileKey::new(
                                    crate::pak::TileKind::HeightR16,
                                    level as u8,
                                    face as u8,
                                    ti as u32,
                                    tj as u32,
                                ));
                            }
                        }
                    }
                }
            }
            for level in 0..ALBEDO_LEVELS {
                let n = tiles_per_face(level);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let span = ring.min(n);
                for tj in oj..oj + span {
                    for ti in oi..oi + span {
                        let slot_k = (face_slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring));
                        if self.a_slots.get(&slot_k) != Some(&(ti, tj)) {
                            a_needed.push((face_slot, face, level, ti, tj));
                            if self.pak_pool.is_some() {
                                for ntj in (tj - 1).max(0)..=(tj + 1).min(n - 1) {
                                    for nti in (ti - 1).max(0)..=(ti + 1).min(n - 1) {
                                        pak_keys.push(crate::pak::TileKey::new(
                                            crate::pak::TileKind::AlbedoBc1,
                                            level as u8,
                                            face as u8,
                                            nti as u32,
                                            ntj as u32,
                                        ));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        let mut pak_decoded: std::collections::HashMap<crate::pak::TileKey, Vec<u8>> =
            std::collections::HashMap::new();
        if let Some(ref pool) = self.pak_pool {
            if !pak_keys.is_empty() {
                pak_keys.sort_unstable();
                pak_keys.dedup();
                for item in pool.decode_batch_parallel(&pak_keys) {
                    if let Some(bytes) = item.bytes {
                        pak_decoded.insert(item.key, bytes);
                    }
                }
            }
        }

        let hw_page = (ring * H_APRONED) as u32;
        let level_w = hw_page * 3;
        if let Some(ref h_tex) = self.h_tex {
            for (face_slot, face, level, ti, tj) in h_needed {
                let x_base = (face_slot as u32) * level_w;
                let sx = x_base
                    + ((level % 3) * ring * H_APRONED + ti.rem_euclid(ring) * H_APRONED) as u32;
                let sy = ((level / 3) * ring * H_APRONED + tj.rem_euclid(ring) * H_APRONED) as u32;
                let h_key = crate::pak::TileKey::new(
                    crate::pak::TileKind::HeightR16,
                    level as u8,
                    face as u8,
                    ti as u32,
                    tj as u32,
                );
                let h_opt = pak_decoded
                    .get(&h_key)
                    .cloned()
                    .or_else(|| load_height_tile_rg8(&self.root, level, face, ti, tj));
                match h_opt {
                    Some(tile) => {
                        stats.new_height_tiles += 1;
                        write_tile(queue, h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &tile);
                    }
                    None => {
                        stats.missing_tiles += 1;
                        write_tile(queue, h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &self.neutral_h);
                    }
                }
                self.h_slots.insert((face_slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring)), (ti, tj));
            }
        }

        let aw_page = (ring * A_STORED) as u32;
        let a_level_w = aw_page * 3;
        let stored_n = A_STORED as usize;
        let tile_n = TILE as usize;
        let mut stored = vec![0u8; stored_n * stored_n * 4];
        let mut a_decode_cache: std::collections::HashMap<(usize, i32, i32, i32), Option<Vec<u8>>> =
            std::collections::HashMap::new();
        if let Some(ref a_tex) = self.a_tex {
            for (face_slot, face, level, ti, tj) in a_needed {
                let n = tiles_per_face(level);
                let get_a = |cache: &mut std::collections::HashMap<(usize, i32, i32, i32), Option<Vec<u8>>>,
                             qti: i32,
                             qtj: i32|
                 -> Option<Vec<u8>> {
                    if qti < 0 || qti >= n || qtj < 0 || qtj >= n {
                        return None;
                    }
                    cache
                        .entry((face, level, qti, qtj))
                        .or_insert_with(|| {
                            let a_key = crate::pak::TileKey::new(
                                crate::pak::TileKind::AlbedoBc1,
                                level as u8,
                                face as u8,
                                qti as u32,
                                qtj as u32,
                            );
                            if let Some(ktx_bytes) = pak_decoded.get(&a_key) {
                                let p = ktx2_payload_from_bytes(ktx_bytes)?;
                                return Some(decode_bc1(&p, TILE as usize, TILE as usize));
                            }
                            load_albedo_tile(&self.root, level, face, qti, qtj)
                        })
                        .clone()
                };
                let Some(center) = get_a(&mut a_decode_cache, ti, tj) else {
                    stats.missing_tiles += 1;
                    continue;
                };
                stats.new_albedo_tiles += 1;
                for y in 0..tile_n {
                    let s = y * tile_n * 4;
                    let d = ((y + 1) * stored_n + 1) * 4;
                    stored[d..d + tile_n * 4].copy_from_slice(&center[s..s + tile_n * 4]);
                }
                for sy in -1..=TILE {
                    for sx in -1..=TILE {
                        if sx >= 0 && sy >= 0 && sx < TILE && sy < TILE {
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
                        let d = (((sy + 1) as usize) * stored_n + (sx + 1) as usize) * 4;
                        if let Some(src_tile) = get_a(&mut a_decode_cache, nti, ntj) {
                            let s = ((ly as usize) * tile_n + lx as usize) * 4;
                            stored[d..d + 4].copy_from_slice(&src_tile[s..s + 4]);
                        } else {
                            let cx = sx.clamp(0, TILE - 1) as usize;
                            let cy = sy.clamp(0, TILE - 1) as usize;
                            let s = (cy * tile_n + cx) * 4;
                            stored[d..d + 4].copy_from_slice(&center[s..s + 4]);
                        }
                    }
                }
                let x_base = (face_slot as u32) * a_level_w;
                let px = x_base + ((level % 3) * ring * A_STORED + ti.rem_euclid(ring) * A_STORED) as u32;
                let py = ((level / 3) * ring * A_STORED + tj.rem_euclid(ring) * A_STORED) as u32;
                write_tile(queue, a_tex, px, py, A_STORED as u32, A_STORED as u32, 4, &stored);
                self.a_slots.insert((face_slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring)), (ti, tj));
            }
        }

        stats.page_in_ms = t0.elapsed().as_secs_f64() * 1e3;
        if stats.page_in_ms > 10.0 {
            let face_names: Vec<&str> = resident.iter().map(|&f| FACES[f]).collect();
            eprintln!(
                "toroidal page-in SPIKE: {:.2} ms (>10 ms) faces=[{}] paged_in=(h={},a={}) missing={} rebuilt={}",
                stats.page_in_ms,
                face_names.join(","),
                stats.new_height_tiles,
                stats.new_albedo_tiles,
                stats.missing_tiles,
                stats.rebuilt_atlases
            );
        }
        if stats.rebuilt_atlases || stats.new_height_tiles > 0 || stats.new_albedo_tiles > 0 {
            let face_names: Vec<&str> = resident.iter().map(|&f| FACES[f]).collect();
            let (cu, cv) = face_uv(resident[0], camera_world);
            eprintln!(
                "toroidal cache: faces=[{}] cam_uv=({:.4},{:.4}) ring={} levels=H(L0-L8)/A(L0-L7) paged_in=(h={},a={}) missing={} rebuilt={} in {:.2} ms",
                face_names.join(","),
                cu,
                cv,
                ring,
                stats.new_height_tiles,
                stats.new_albedo_tiles,
                stats.missing_tiles,
                stats.rebuilt_atlases,
                stats.page_in_ms
            );
        }
        stats
    }

    fn ensure_live_atlases(&mut self, device: &wgpu::Device) -> bool {
        let ring = if device.limits().max_texture_dimension_2d >= (8 * H_APRONED * 3 * 2) as u32 {
            8_i32
        } else {
            5_i32
        };
        if self.h_tex.is_some() && self.ring == ring && self.live_slots.iter().any(|s| s.is_some()) {
            return false;
        }
        let hw_page = (ring * H_APRONED) as u32;
        let hw = hw_page * 3 * 2;
        let hh = hw_page * 3;
        let h_tex = create_empty_tex(
            device,
            hw,
            hh,
            wgpu::TextureFormat::Rg8Unorm,
            "toroidal_height_live",
        );
        let aw_page = (ring * A_STORED) as u32;
        let aw = aw_page * 3 * 2;
        let ah = aw_page * 3;
        let a_tex = create_empty_tex(
            device,
            aw,
            ah,
            wgpu::TextureFormat::Rgba8UnormSrgb,
            "toroidal_albedo_live",
        );
        self.h_view = Some(h_tex.create_view(&wgpu::TextureViewDescriptor::default()));
        self.a_view = Some(a_tex.create_view(&wgpu::TextureViewDescriptor::default()));
        self.h_tex = Some(h_tex);
        self.a_tex = Some(a_tex);
        self.ring = ring;
        self.h_slots.clear();
        self.a_slots.clear();
        self.live_slots = [None, None];
        self.in_flight.clear();
        true
    }

    fn assign_live_slot(&mut self, face: usize, desired: &[usize]) -> usize {
        for s in 0..2 {
            if self.live_slots[s] == Some(face) {
                return s;
            }
        }
        for s in 0..2 {
            if self.live_slots[s].is_none() {
                self.live_slots[s] = Some(face);
                return s;
            }
        }
        // Evict whichever slot is not in `desired` (prefer slot 1 if both or neither).
        let evict = if !desired.contains(&self.live_slots[1].unwrap_or(99)) {
            1
        } else if !desired.contains(&self.live_slots[0].unwrap_or(99)) {
            0
        } else {
            1
        };
        self.live_slots[evict] = Some(face);
        self.h_slots.retain(|&(slot, _, _, _), _| slot != evict);
        self.a_slots.retain(|&(slot, _, _, _), _| slot != evict);
        evict
    }

    /// Pre-warm the fixed 2-slot live toroidal atlas during startup before frame 0 timing starts.
    pub fn prewarm_live(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        camera_world: [f64; 3],
    ) {
        if self.pak_pool.is_none() && !self.root.is_dir() {
            return;
        }
        let t0 = std::time::Instant::now();
        self.ensure_live_atlases(device);
        let desired = select_resident_faces(camera_world, 2);
        for &f in &desired {
            self.assign_live_slot(f, &desired);
        }
        let mut active_faces: Vec<usize> = Vec::with_capacity(2);
        for s in 0..2 {
            if let Some(f) = self.live_slots[s] {
                active_faces.push(f);
            }
        }
        self.resident_faces = active_faces;
        // Fill all initial live slots synchronously via pak_pool so frame 0 starts 100% resident.
        let ring = self.ring;
        let mut h_needed: Vec<(usize, usize, i32, i32, i32)> = Vec::new();
        let mut a_needed: Vec<(usize, usize, i32, i32, i32)> = Vec::new();
        let mut pak_keys: Vec<crate::pak::TileKey> = Vec::new();
        for slot in 0..2 {
            let Some(face) = self.live_slots[slot] else { continue };
            let (fcu, fcv) = face_uv(face, camera_world);
            for level in 0..HEIGHT_LEVELS {
                let n = tiles_per_face(level);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let span = ring.min(n);
                for tj in oj..oj + span {
                    for ti in oi..oi + span {
                        let k = (slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring));
                        if self.h_slots.get(&k) != Some(&(ti, tj)) {
                            h_needed.push((slot, face, level, ti, tj));
                            if self.pak_pool.is_some() {
                                pak_keys.push(crate::pak::TileKey::new(
                                    crate::pak::TileKind::HeightR16,
                                    level as u8,
                                    face as u8,
                                    ti as u32,
                                    tj as u32,
                                ));
                            }
                        }
                    }
                }
            }
            for level in 0..ALBEDO_LEVELS {
                let n = tiles_per_face(level);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let span = ring.min(n);
                for tj in oj..oj + span {
                    for ti in oi..oi + span {
                        let k = (slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring));
                        if self.a_slots.get(&k) != Some(&(ti, tj)) {
                            a_needed.push((slot, face, level, ti, tj));
                            if self.pak_pool.is_some() {
                                for ntj in (tj - 1).max(0)..=(tj + 1).min(n - 1) {
                                    for nti in (ti - 1).max(0)..=(ti + 1).min(n - 1) {
                                        pak_keys.push(crate::pak::TileKey::new(
                                            crate::pak::TileKind::AlbedoBc1,
                                            level as u8,
                                            face as u8,
                                            nti as u32,
                                            ntj as u32,
                                        ));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        let mut pak_decoded: std::collections::HashMap<crate::pak::TileKey, Vec<u8>> =
            std::collections::HashMap::new();
        if let Some(ref pool) = self.pak_pool {
            if !pak_keys.is_empty() {
                pak_keys.sort_unstable();
                pak_keys.dedup();
                for item in pool.decode_batch_parallel(&pak_keys) {
                    if let Some(bytes) = item.bytes {
                        pak_decoded.insert(item.key, bytes);
                    }
                }
            }
        }
        let hw_page = (ring * H_APRONED) as u32;
        let h_level_w = hw_page * 3;
        let mut h_cnt = 0usize;
        if let Some(ref h_tex) = self.h_tex {
            for (slot, face, level, ti, tj) in h_needed {
                let x_base = (slot as u32) * h_level_w;
                let sx = x_base + ((level % 3) * ring * H_APRONED + ti.rem_euclid(ring) * H_APRONED) as u32;
                let sy = ((level / 3) * ring * H_APRONED + tj.rem_euclid(ring) * H_APRONED) as u32;
                let h_key = crate::pak::TileKey::new(
                    crate::pak::TileKind::HeightR16,
                    level as u8,
                    face as u8,
                    ti as u32,
                    tj as u32,
                );
                let h_opt = pak_decoded
                    .get(&h_key)
                    .cloned()
                    .or_else(|| load_height_tile_rg8(&self.root, level, face, ti, tj));
                if let Some(tile) = h_opt {
                    write_tile(queue, h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &tile);
                    h_cnt += 1;
                } else {
                    write_tile(queue, h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &self.neutral_h);
                }
                self.h_slots.insert((slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring)), (ti, tj));
            }
        }
        let aw_page = (ring * A_STORED) as u32;
        let a_level_w = aw_page * 3;
        let tile_n = TILE as usize;
        let stored_n = A_STORED as usize;
        let mut a_cnt = 0usize;
        let mut a_decoded_cache: std::collections::HashMap<(usize, i32, i32, i32), Vec<u8>> =
            std::collections::HashMap::new();
        if let Some(ref a_tex) = self.a_tex {
            for (slot, face, level, ti, tj) in a_needed {
                let n = tiles_per_face(level);
                let get_a = |qti: i32, qtj: i32, cache: &mut std::collections::HashMap<(usize, i32, i32, i32), Vec<u8>>| -> Option<Vec<u8>> {
                    if qti < 0 || qti >= n || qtj < 0 || qtj >= n {
                        return None;
                    }
                    if let Some(v) = cache.get(&(face, level, qti, qtj)) {
                        return Some(v.clone());
                    }
                    let a_key = crate::pak::TileKey::new(
                        crate::pak::TileKind::AlbedoBc1,
                        level as u8,
                        face as u8,
                        qti as u32,
                        qtj as u32,
                    );
                    let loaded = pak_decoded
                        .get(&a_key)
                        .and_then(|ktx| ktx2_payload_from_bytes(ktx))
                        .map(|payload| decode_bc1(&payload, tile_n, tile_n))
                        .or_else(|| load_albedo_tile(&self.root, level, face, qti, qtj))?;
                    cache.insert((face, level, qti, qtj), loaded.clone());
                    Some(loaded)
                };
                if let Some(center) = get_a(ti, tj, &mut a_decoded_cache) {
                    let mut stored = vec![0u8; stored_n * stored_n * 4];
                    for y in 0..tile_n {
                        let s = y * tile_n * 4;
                        let d = ((y + 1) * stored_n + 1) * 4;
                        stored[d..d + tile_n * 4].copy_from_slice(&center[s..s + tile_n * 4]);
                    }
                    for sy in -1..=TILE {
                        for sx in -1..=TILE {
                            if sx >= 0 && sy >= 0 && sx < TILE && sy < TILE {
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
                            let d = (((sy + 1) as usize) * stored_n + (sx + 1) as usize) * 4;
                            if let Some(src_tile) = get_a(nti, ntj, &mut a_decoded_cache) {
                                let s = ((ly as usize) * tile_n + lx as usize) * 4;
                                stored[d..d + 4].copy_from_slice(&src_tile[s..s + 4]);
                            } else {
                                let cx = sx.clamp(0, TILE - 1) as usize;
                                let cy = sy.clamp(0, TILE - 1) as usize;
                                let s = (cy * tile_n + cx) * 4;
                                stored[d..d + 4].copy_from_slice(&center[s..s + 4]);
                            }
                        }
                    }
                    let x_base = (slot as u32) * a_level_w;
                    let px = x_base + ((level % 3) * ring * A_STORED + ti.rem_euclid(ring) * A_STORED) as u32;
                    let py = ((level / 3) * ring * A_STORED + tj.rem_euclid(ring) * A_STORED) as u32;
                    write_tile(queue, a_tex, px, py, A_STORED as u32, A_STORED as u32, 4, &stored);
                    a_cnt += 1;
                }
                self.a_slots.insert((slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring)), (ti, tj));
            }
        }
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        let face_names: Vec<&str> = self.resident_faces.iter().map(|&f| FACES[f]).collect();
        eprintln!(
            "toroidal prewarm_live: faces=[{}] ring={} paged_in=(h={},a={}) in {:.1} ms (before frame 0)",
            face_names.join(","),
            ring,
            h_cnt,
            a_cnt,
            ms
        );
    }

    /// Non-blocking live descent update: never destroys/recreates the fixed 2-slot atlas,
    /// decodes missing tiles on a background worker thread, and caps per-frame GPU uploads.
    pub fn update_live(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        camera_world: [f64; 3],
        budget_ms: f64,
    ) -> ToroidalUpdateStats {
        let mut stats = ToroidalUpdateStats::default();
        if self.pak_pool.is_none() && !self.root.is_dir() {
            return stats;
        }
        let t0 = std::time::Instant::now();
        if self.ensure_live_atlases(device) {
            stats.rebuilt_atlases = true;
        }
        let desired = select_resident_faces(camera_world, 2);
        for &f in &desired {
            self.assign_live_slot(f, &desired);
        }
        let mut active_faces: Vec<usize> = Vec::with_capacity(2);
        for s in 0..2 {
            if let Some(f) = self.live_slots[s] {
                active_faces.push(f);
            }
        }
        self.resident_faces = active_faces;

        if self.async_tx.is_none() {
            let (tx, rx) = spawn_toroidal_worker(self.root.clone(), self.pak_readers.clone());
            self.async_tx = Some(tx);
            self.async_rx = Some(rx);
        }

        let ring = self.ring;
        let h_level_w = (ring * H_APRONED * 3) as u32;
        let a_level_w = (ring * A_STORED * 3) as u32;

        // 1. Upload ready decoded tiles from background worker within budget_ms.
        if let Some(ref rx) = self.async_rx {
            while let Ok(res) = rx.try_recv() {
                self.in_flight.remove(&(
                    res.is_albedo,
                    res.face_slot,
                    res.face,
                    res.level,
                    res.ti,
                    res.tj,
                ));
                if self.live_slots.get(res.face_slot).copied().flatten() != Some(res.face) {
                    continue;
                }
                // Drop stale background tiles that left the current camera window while in flight,
                // so they never overwrite an active modulo slot and flicker tor_residency during high-VH PDI.
                {
                    let (fcu, fcv) = face_uv(res.face, camera_world);
                    let n = tiles_per_face(res.level);
                    let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                    let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                    let oi = window_origin_ring(ct_i, n, ring);
                    let oj = window_origin_ring(ct_j, n, ring);
                    let span = ring.min(n);
                    if res.ti < oi || res.ti >= oi + span || res.tj < oj || res.tj >= oj + span {
                        continue;
                    }
                }
                if !res.is_albedo {
                    if let Some(ref h_tex) = self.h_tex {
                        let x_base = (res.face_slot as u32) * h_level_w;
                        let sx = x_base
                            + ((res.level % 3) * ring * H_APRONED
                                + res.ti.rem_euclid(ring) * H_APRONED) as u32;
                        let sy = ((res.level / 3) * ring * H_APRONED
                            + res.tj.rem_euclid(ring) * H_APRONED) as u32;
                        if let Some(bytes) = res.bytes {
                            write_tile(queue, h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &bytes);
                            stats.new_height_tiles += 1;
                        } else {
                            write_tile(queue, h_tex, sx, sy, H_APRONED as u32, H_APRONED as u32, 2, &self.neutral_h);
                            stats.missing_tiles += 1;
                        }
                        self.h_slots.insert(
                            (res.face_slot, res.level, res.ti.rem_euclid(ring), res.tj.rem_euclid(ring)),
                            (res.ti, res.tj),
                        );
                    }
                } else if let Some(ref a_tex) = self.a_tex {
                    if let Some(bytes) = res.bytes {
                        let x_base = (res.face_slot as u32) * a_level_w;
                        let px = x_base
                            + ((res.level % 3) * ring * A_STORED
                                + res.ti.rem_euclid(ring) * A_STORED) as u32;
                        let py = ((res.level / 3) * ring * A_STORED
                            + res.tj.rem_euclid(ring) * A_STORED) as u32;
                        write_tile(queue, a_tex, px, py, A_STORED as u32, A_STORED as u32, 4, &bytes);
                        stats.new_albedo_tiles += 1;
                    } else {
                        stats.missing_tiles += 1;
                    }
                    self.a_slots.insert(
                        (res.face_slot, res.level, res.ti.rem_euclid(ring), res.tj.rem_euclid(ring)),
                        (res.ti, res.tj),
                    );
                }
                if t0.elapsed().as_secs_f64() * 1e3 >= budget_ms {
                    break;
                }
            }
        }

        // 2. Enqueue missing tiles coarse-to-fine (height + albedo interleaved per level)
        // so coarse/mid-res horizon tiles stay 100% resident ahead of fine L7/L8 tiles during high-VH PDI.
        if let Some(ref tx) = self.async_tx {
            let max_lvl = HEIGHT_LEVELS.max(ALBEDO_LEVELS);
            for level in 0..max_lvl {
                let n = tiles_per_face(level);
                let span = ring.min(n);
                for slot in 0..2 {
                    let Some(face) = self.live_slots[slot] else { continue };
                    let (fcu, fcv) = face_uv(face, camera_world);
                    let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                    let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                    let oi = window_origin_ring(ct_i, n, ring);
                    let oj = window_origin_ring(ct_j, n, ring);
                    if level < HEIGHT_LEVELS {
                        for tj in oj..oj + span {
                            for ti in oi..oi + span {
                                let k = (slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring));
                                if self.h_slots.get(&k) != Some(&(ti, tj)) {
                                    let fk = (false, slot, face, level, ti, tj);
                                    if self.in_flight.insert(fk) {
                                        let _ = tx.send(AsyncTileReq {
                                            is_albedo: false,
                                            face_slot: slot,
                                            face,
                                            level,
                                            ti,
                                            tj,
                                        });
                                    }
                                }
                            }
                        }
                    }
                    if level < ALBEDO_LEVELS {
                        for tj in oj..oj + span {
                            for ti in oi..oi + span {
                                let k = (slot, level, ti.rem_euclid(ring), tj.rem_euclid(ring));
                                if self.a_slots.get(&k) != Some(&(ti, tj)) {
                                    let fk = (true, slot, face, level, ti, tj);
                                    if self.in_flight.insert(fk) {
                                        let _ = tx.send(AsyncTileReq {
                                            is_albedo: true,
                                            face_slot: slot,
                                            face,
                                            level,
                                            ti,
                                            tj,
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        stats.page_in_ms = t0.elapsed().as_secs_f64() * 1e3;
        stats
    }
    /// Per-(face_slot, level) 64-bit residency bitmask (lo, hi) for 5x5 or 8x8 live toroidal rings.
    /// Layout: two 9x vec4<u32> arrays (levels 0..8): [h_slot0, h_slot1, a_slot0, a_slot1].
    /// Bit (sy * ring + sx) is 1 iff slot (sx, sy) holds the exact tile (ti, tj) for camera_world.
    /// In non-live (static / LLO) mode all bits are 1 so 100 km LLO stays bit-identical.
    pub fn residency_masks(&self, camera_world: [f64; 3]) -> ([[u32; 4]; 9], [[u32; 4]; 9]) {
        const ALL_RESIDENT: u32 = 0xFFFF_FFFF;
        let mut out_lo = [[ALL_RESIDENT; 4]; 9];
        let mut out_hi = [[ALL_RESIDENT; 4]; 9];
        let ring = self.ring;
        if (ring != 5 && ring != 8) || !self.live_slots.iter().any(|s| s.is_some()) {
            return (out_lo, out_hi);
        }
        for level in 0..HEIGHT_LEVELS {
            let n = tiles_per_face(level);
            let span = ring.min(n);
            for slot in 0..2 {
                let Some(face) = self.live_slots[slot] else {
                    out_lo[level as usize][slot] = 0;
                    out_hi[level as usize][slot] = 0;
                    out_lo[level as usize][2 + slot] = 0;
                    out_hi[level as usize][2 + slot] = 0;
                    continue;
                };
                let (fcu, fcv) = face_uv(face, camera_world);
                let ct_i = ((fcu * n as f64) as i32).clamp(0, n - 1);
                let ct_j = ((fcv * n as f64) as i32).clamp(0, n - 1);
                let oi = window_origin_ring(ct_i, n, ring);
                let oj = window_origin_ring(ct_j, n, ring);
                let mut hm_lo = 0_u32;
                let mut hm_hi = 0_u32;
                let mut am_lo = 0_u32;
                let mut am_hi = 0_u32;
                for tj in oj..oj + span {
                    let sy = tj.rem_euclid(ring);
                    for ti in oi..oi + span {
                        let sx = ti.rem_euclid(ring);
                        let bit_idx = (sy * ring + sx) as u32;
                        let h_ok = self.h_slots.get(&(slot, level, sx, sy)) == Some(&(ti, tj));
                        let a_ok = level < ALBEDO_LEVELS
                            && self.a_slots.get(&(slot, level, sx, sy)) == Some(&(ti, tj));
                        if bit_idx < 32 {
                            let b = 1_u32 << bit_idx;
                            if h_ok { hm_lo |= b; }
                            if a_ok { am_lo |= b; }
                        } else {
                            let b = 1_u32 << (bit_idx - 32);
                            if h_ok { hm_hi |= b; }
                            if a_ok { am_hi |= b; }
                        }
                    }
                }
                out_lo[level as usize][slot] = hm_lo;
                out_hi[level as usize][slot] = hm_hi;
                out_lo[level as usize][2 + slot] = am_lo;
                out_hi[level as usize][2 + slot] = am_hi;
            }
        }
        (out_lo, out_hi)
    }
}

impl Default for ToroidalCache {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn height_rg8_precision_across_full_range() {
        let samples = [
            -10_000.0_f32,
            -9_500.3,
            -8_192.5,
            -4_096.25,
            -100.1,
            0.0,
            0.5,
            1_234.7,
            8_192.5,
            9_500.3,
            10_000.0,
        ];
        for h in samples {
            let rg = encode_height_m_to_rg8(h);
            let dec = decode_height_rg8_to_m(rg);
            let err = (dec - h).abs();
            assert!(err <= 0.16, "height {h} m decoded to {dec} m (err {err} m)");
        }
    }

    #[test]
    fn face_uv_handles_zero_vector_without_nan() {
        for f in 0..6 {
            let (u, v) = face_uv(f, [0.0, 0.0, 0.0]);
            assert!(u.is_finite() && v.is_finite());
        }
    }

    #[test]
    fn pack_faces_uniform_roundtrip_layout() {
        let packed = pack_faces_uniform_with_ring(&[5, 0], 5) as u32;
        assert_eq!(packed & 7, 5);
        assert_eq!((packed >> 3) & 7, 0);
        assert_eq!((packed >> 9) & 7, 2);
        assert_eq!((packed >> 12) & 0xf, 5);
    }

    #[test]
    fn select_resident_faces_includes_primary() {
        let p = [0.5146037728568094, 0.13199688610611687, -0.84720704613443];
        let faces = select_resident_faces(p, 2);
        assert_eq!(faces[0], face_of(p));
        assert!(!faces.is_empty());
        assert!(faces.len() <= MAX_RESIDENT_FACES);
    }

    #[test]
    fn select_resident_faces_pulls_neighbor_near_edge() {
        let p = [1.0, 0.05, 0.95];
        let faces = select_resident_faces(p, 2);
        assert_eq!(faces[0], 0);
        assert!(faces.len() >= 2, "expected seam neighbour, got {faces:?}");
    }
}

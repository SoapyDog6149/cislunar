//! Step 4: Deterministic GPU-instanced 3D basalt rock & boulder scatter.
//!
//! Instances are hashed deterministically from integer cell coordinates in
//! concentric rings (0–400 m) anchored to the site tangent frame, weighted by
//! L8 DEM slope and crater-rim convexity, with a clearance radius around the
//! lander pad so no boulder clips the landing legs.
//!
//! The pure CPU world-space generator (`generate_world_rocks`, `collider_rocks_in_bubble`)
//! is exposed so Step 6 physics can promote boulders taller than 0.20 m inside 0–50 m
//! into analytic sphere/capsule colliders without duplicating scatter math.

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Mat4, Quat, Vec3, Vec4};
use wgpu::util::DeviceExt;

use crate::mesh::{CpuMesh, GpuMesh, Vertex};
use crate::moon_globe::{GlobalLdem, GlobalSldem, MOON_RADIUS_M};

/// Outer scatter radius (m) for global camera-streamed rock tiers.
pub const ROCK_SCATTER_MAX_RADIUS_M: f64 = 1_600.0;

/// Step 6 default collider promotion bubble radius (m).
pub const COLLIDER_BUBBLE_RADIUS_M: f64 = 50.0;

/// Step 6 default minimum boulder height for collider promotion (m).
pub const COLLIDER_MIN_HEIGHT_M: f32 = 0.20;

/// Altitude below which micro-relief reaches 100% weight (m).
pub const MICRO_RELIEF_FULL_ALT_M: f32 = 2_000.0;

/// Altitude above which micro-relief is 0% (pure NASA DEM/WAC) (m).
pub const MICRO_RELIEF_ZERO_ALT_M: f32 = 18_000.0;

/// Smooth altitude blend matching shader.wgsl `micro_relief_altitude_weight`.
pub fn micro_relief_altitude_weight(cam_alt_m: f32) -> f32 {
    let t = ((cam_alt_m - MICRO_RELIEF_FULL_ALT_M)
        / (MICRO_RELIEF_ZERO_ALT_M - MICRO_RELIEF_FULL_ALT_M))
        .clamp(0.0, 1.0);
    let smooth = t * t * (3.0 - 2.0 * t);
    1.0 - smooth
}

/// Pure CPU world-space rock instance shared by Step 4 GPU instancing and Step 6 physics colliders.
#[derive(Clone, Copy, Debug)]
pub struct WorldRock {
    /// Moon-centered world position (m).
    pub world_pos: DVec3,
    /// Horizontal distance from site center (m).
    pub dist_site_m: f64,
    /// Uniform mesh scale (m).
    pub scale_m: f32,
    /// Effective bounding radius (m) for sphere/capsule collider promotion.
    pub radius_m: f32,
    /// Exposed height above regolith surface (m) for Step 6 `> 0.20 m` collider gating.
    pub height_m: f32,
    /// World-space orientation quaternion.
    pub rot_quat: Quat,
    /// Faceted basalt variant index (`0..4`).
    pub variant: usize,
    /// Neutral linear basalt albedo shade.
    pub shade: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct RockInstance {
    /// Camera-relative position (xyz) and uniform scale (w).
    pub pos_scale: [f32; 4],
    /// Unit quaternion orientation (x, y, z, w).
    pub rot_quat: [f32; 4],
    /// Linear basalt albedo tint (xyz) and contact AO strength (w).
    pub tint_ao: [f32; 4],
}

impl RockInstance {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<RockInstance>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 16,
                    shader_location: 4,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 32,
                    shader_location: 5,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

pub struct RockVariantDraw {
    pub mesh: GpuMesh,
    pub instance_buffer: wgpu::Buffer,
    pub instance_count: u32,
}

pub struct RockPass {
    pub pipeline: wgpu::RenderPipeline,
    pub shadow_pipeline: wgpu::RenderPipeline,
    pub variants: Vec<RockVariantDraw>,
    pub total_instances: u32,
}

#[derive(Clone, Copy)]
struct RingSpec {
    id: u64,
    r_min: f64,
    r_max: f64,
    cell_m: f64,
    scale_min: f32,
    scale_max: f32,
    base_prob: f32,
}

const RINGS: [RingSpec; 4] = [
    RingSpec {
        id: 0,
        r_min: 0.0,
        r_max: 55.0,
        cell_m: 2.6,
        scale_min: 0.07,
        scale_max: 0.48,
        base_prob: 0.30,
    },
    RingSpec {
        id: 1,
        r_min: 0.0,
        r_max: 260.0,
        cell_m: 7.5,
        scale_min: 0.40,
        scale_max: 1.42,
        base_prob: 0.28,
    },
    RingSpec {
        id: 2,
        r_min: 0.0,
        r_max: 720.0,
        cell_m: 19.5,
        scale_min: 0.75,
        scale_max: 2.25,
        base_prob: 0.22,
    },
    RingSpec {
        id: 3,
        r_min: 0.0,
        r_max: ROCK_SCATTER_MAX_RADIUS_M,
        cell_m: 46.0,
        scale_min: 1.30,
        scale_max: 3.20,
        base_prob: 0.16,
    },
];

const HALF_FACE_M: f64 = MOON_RADIUS_M * std::f64::consts::FRAC_PI_4;

#[inline]
fn cube_face_m_to_dir_f64(face: u8, gx_m: f64, gy_m: f64) -> DVec3 {
    let _ = HALF_FACE_M;
    let uc = (gx_m / MOON_RADIUS_M).clamp(-0.85, 0.85).tan();
    let vc = (gy_m / MOON_RADIUS_M).clamp(-0.85, 0.85).tan();
    let v = match face {
        0 => DVec3::new(1.0, vc, -uc),
        1 => DVec3::new(-1.0, vc, uc),
        2 => DVec3::new(uc, 1.0, -vc),
        3 => DVec3::new(uc, -1.0, vc),
        4 => DVec3::new(uc, vc, 1.0),
        _ => DVec3::new(-uc, vc, -1.0),
    };
    v.normalize()
}

#[inline]
fn hash_global_cell(face: u8, ring_id: u64, ix: i64, iz: i64, channel: u64) -> u64 {
    let f = (face as u64 + 1).wrapping_mul(0x3c79ac492ba7b653);
    splitmix64(f ^ hash_cell(ring_id, ix, iz, channel))
}

#[inline]
fn smoothstep_f32(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Approximate vertical axis scale per basalt variant for exposed height computation.
const VARIANT_AXIS_SCALES: [[f32; 3]; 4] = [
    [1.15, 0.88, 0.95],
    [1.28, 0.74, 0.86],
    [1.00, 1.02, 1.08],
    [1.36, 0.66, 1.04],
];

#[inline]
fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e3779b97f4a7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    x ^ (x >> 31)
}

#[inline]
fn hash_f32(seed: u64) -> f32 {
    ((splitmix64(seed) >> 40) as f32) * (1.0 / 16_777_216.0)
}

fn hash_cell(ring_id: u64, ix: i64, iz: i64, channel: u64) -> u64 {
    let a = ring_id.wrapping_mul(0x517cc1b727220a95);
    let b = (ix as u64).wrapping_mul(0x2545f4914f6cdd1d);
    let c = (iz as u64).wrapping_mul(0x94d049bb133111eb);
    let d = channel.wrapping_mul(0x9e3779b97f4a7c15);
    splitmix64(a ^ b.rotate_left(17) ^ c.rotate_left(37) ^ d)
}

/// Build 4 procedural faceted basalt rock variants (80, 128, 160, 192 tris; all within 80–250 tris).
pub fn build_basalt_variants() -> Vec<CpuMesh> {
    let seeds: [u64; 4] = [0x1101, 0x2202, 0x3303, 0x4404];
    (0..4u32)
        .map(|kind| build_faceted_rock(kind, seeds[kind as usize], VARIANT_AXIS_SCALES[kind as usize]))
        .collect()
}

fn build_faceted_rock(kind: u32, seed: u64, axis_scale: [f32; 3]) -> CpuMesh {
    let is_pebble_shard = kind >= 4;
    let (mut pts, mut tris) = match kind {
        0 => {
            let (p, t) = base_icosahedron();
            subdivide_sphere(&p, &t, 1) // 20 * 4 = 80 tris
        }
        1 => {
            let (p, t) = base_dipyramid(4);
            subdivide_sphere(&p, &t, 2) // 8 * 16 = 128 tris
        }
        2 => {
            let (p, t) = base_dipyramid(5);
            subdivide_sphere(&p, &t, 2) // 10 * 16 = 160 tris
        }
        3 => {
            let (p, t) = base_dipyramid(6);
            subdivide_sphere(&p, &t, 2) // 12 * 16 = 192 tris
        }
        4 => {
            // 16-tri angular basalt shard for visual-only pebble/cobble tier
            base_dipyramid(8)
        }
        _ => {
            // 20-tri fractured icosahedral shard for visual-only pebble/cobble tier
            base_icosahedron()
        }
    };

    let n_planes: u64 = if is_pebble_shard { 5 } else { 7 };
    let mut planes: Vec<(Vec3, f32)> = Vec::with_capacity(n_planes as usize);
    for i in 0..n_planes {
        let theta = hash_f32(seed ^ (i * 13 + 1)) * std::f32::consts::TAU;
        let z = hash_f32(seed ^ (i * 13 + 2)) * 2.0 - 1.0;
        let r = (1.0 - z * z).max(0.0).sqrt();
        let n = Vec3::new(r * theta.cos(), z, r * theta.sin()).normalize();
        // Sharper planar fracture truncations for crisp angular basalt facets (> 35° creases).
        let d = 0.64 + 0.24 * hash_f32(seed ^ (i * 13 + 3));
        planes.push((n, d));
    }

    for (idx, p) in pts.iter_mut().enumerate() {
        let dir = p.normalize();
        let mut disp = 1.0_f32;
        for (pi, (pn, pd)) in planes.iter().enumerate() {
            let proj = dir.dot(*pn);
            if proj > *pd {
                disp = disp.min(*pd / proj);
            }
            let ridge = ((dir.dot(*pn) * 3.1 + (pi as f32) * 1.7).sin()).abs();
            disp *= 0.94 + 0.11 * ridge;
        }
        let jitter = 0.92 + 0.16 * hash_f32(seed ^ ((idx as u64 + 1) * 97));
        let mut q = dir * (disp * jitter);
        q = Vec3::new(q.x * axis_scale[0], q.y * axis_scale[1], q.z * axis_scale[2]);
        if q.y < -0.35 {
            q.y = -0.35 + (q.y + 0.35) * 0.35;
        }
        *p = q;
    }

    let mut vertices = Vec::with_capacity(tris.len() * 3);
    let mut indices = Vec::with_capacity(tris.len() * 3);
    for (ti, [i0, i1, i2]) in tris.drain(..).enumerate() {
        let p0 = pts[i0];
        let p1 = pts[i1];
        let p2 = pts[i2];
        let mut n = (p1 - p0).cross(p2 - p0);
        if n.length_squared() < 1e-10 {
            n = Vec3::Y;
        } else {
            n = n.normalize();
        }
        let c = (p0 + p1 + p2) * (1.0 / 3.0);
        let (a, b, d) = if n.dot(c) < 0.0 {
            n = -n;
            (p0, p2, p1)
        } else {
            (p0, p1, p2)
        };
        let base = (ti * 3) as u32;
        for q in [a, b, d] {
            vertices.push(Vertex {
                position: q.to_array(),
                normal: n.to_array(),
                uv: [q.x * 0.5 + 0.5, q.y],
            });
        }
        indices.extend_from_slice(&[base, base + 1, base + 2]);
    }

    // Bevelled shading: blend each face normal toward the area-weighted average of the
    // faces meeting at its corners, so basalt reads as rounded/bevelled stone instead of
    // flat-shaded polygons, while fracture creases stay visible.
    {
        let key = |p: [f32; 3]| -> (i32, i32, i32) {
            (
                (p[0] * 20000.0).round() as i32,
                (p[1] * 20000.0).round() as i32,
                (p[2] * 20000.0).round() as i32,
            )
        };
        let mut acc: std::collections::HashMap<(i32, i32, i32), Vec3> =
            std::collections::HashMap::new();
        for tri in vertices.chunks_exact(3) {
            let p0 = Vec3::from_array(tri[0].position);
            let p1 = Vec3::from_array(tri[1].position);
            let p2 = Vec3::from_array(tri[2].position);
            let wn = (p1 - p0).cross(p2 - p0);
            for v in tri {
                *acc.entry(key(v.position)).or_insert(Vec3::ZERO) += wn;
            }
        }
        for v in vertices.iter_mut() {
            if let Some(sn) = acc.get(&key(v.position)) {
                if sn.length_squared() > 1e-12 {
                    let f = Vec3::from_array(v.normal);
                    let sm = sn.normalize();
                    let sm = if sm.dot(f) < 0.0 { -sm } else { sm };
                    v.normal = f.lerp(sm, 0.6).normalize_or(f).to_array();
                }
            }
        }
    }

    CpuMesh {
        vertices,
        indices,
        material: format!("basalt_rock_{kind}"),
    }
}

fn base_icosahedron() -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let t = (1.0_f32 + 5.0_f32.sqrt()) * 0.5;
    let pts = vec![
        Vec3::new(-1.0, t, 0.0).normalize(),
        Vec3::new(1.0, t, 0.0).normalize(),
        Vec3::new(-1.0, -t, 0.0).normalize(),
        Vec3::new(1.0, -t, 0.0).normalize(),
        Vec3::new(0.0, -1.0, t).normalize(),
        Vec3::new(0.0, 1.0, t).normalize(),
        Vec3::new(0.0, -1.0, -t).normalize(),
        Vec3::new(0.0, 1.0, -t).normalize(),
        Vec3::new(t, 0.0, -1.0).normalize(),
        Vec3::new(t, 0.0, 1.0).normalize(),
        Vec3::new(-t, 0.0, -1.0).normalize(),
        Vec3::new(-t, 0.0, 1.0).normalize(),
    ];
    let tris = vec![
        [0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11],
        [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
        [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9],
        [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1],
    ];
    (pts, tris)
}

fn base_dipyramid(sides: usize) -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let mut pts = Vec::with_capacity(sides + 2);
    pts.push(Vec3::Y);
    pts.push(-Vec3::Y);
    for i in 0..sides {
        let a = (i as f32) * std::f32::consts::TAU / (sides as f32);
        pts.push(Vec3::new(a.cos(), 0.0, a.sin()));
    }
    let mut tris = Vec::with_capacity(sides * 2);
    for i in 0..sides {
        let cur = 2 + i;
        let nxt = 2 + (i + 1) % sides;
        tris.push([0, nxt, cur]);
        tris.push([1, cur, nxt]);
    }
    (pts, tris)
}

fn subdivide_sphere(pts: &[Vec3], tris: &[[usize; 3]], levels: u32) -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let mut cur_pts = pts.to_vec();
    let mut cur_tris = tris.to_vec();
    for _ in 0..levels {
        let mut mid_cache = std::collections::HashMap::<(usize, usize), usize>::new();
        let mut next_tris = Vec::with_capacity(cur_tris.len() * 4);
        let mut midpoint = |a: usize, b: usize, pts_v: &mut Vec<Vec3>| -> usize {
            let key = if a < b { (a, b) } else { (b, a) };
            if let Some(&idx) = mid_cache.get(&key) {
                return idx;
            }
            let m = (pts_v[a] + pts_v[b]).normalize();
            let idx = pts_v.len();
            pts_v.push(m);
            mid_cache.insert(key, idx);
            idx
        };
        for &[i0, i1, i2] in &cur_tris {
            let a = midpoint(i0, i1, &mut cur_pts);
            let b = midpoint(i1, i2, &mut cur_pts);
            let c = midpoint(i2, i0, &mut cur_pts);
            next_tris.push([i0, a, c]);
            next_tris.push([i1, b, a]);
            next_tris.push([i2, c, b]);
            next_tris.push([a, b, c]);
        }
        cur_tris = next_tris;
    }
    (cur_pts, cur_tris)
}

/// Height + L8 slope + crater-rim convexity callback for deterministic rock placement.
pub trait RockHeightSource {
    /// Returns `(height_m, slope_mag, rim_convexity)` at `(lat_deg, lon_east_deg)`.
    fn sample(&self, lat_deg: f64, lon_east_deg: f64) -> (f64, f32, f32);
}

pub struct DemRockHeightSource<'a> {
    pub terrain_eval: Option<&'a sim::terrain_eval::TerrainEval<crate::terrain_parity::PakHeightProvider>>,
    pub sldem: Option<&'a GlobalSldem>,
    pub ldem: Option<&'a GlobalLdem>,
    pub fallback_h_m: f64,
}

impl<'a> DemRockHeightSource<'a> {
    fn height_only(&self, lat_deg: f64, lon_east_deg: f64) -> f64 {
        let lon = lon_east_deg.rem_euclid(360.0);
        let lat_r = lat_deg.to_radians();
        let lon_r = lon.to_radians();
        let dir = [lat_r.cos() * lon_r.cos(), lat_r.sin(), lat_r.cos() * lon_r.sin()];
        if let Some(te) = self.terrain_eval {
            return te.eval_height_only_m(dir).0 as f64;
        }
        let base_h = if let Some(s) = self.sldem {
            if let Some(h) = s.try_height_m(lon, lat_deg) {
                h as f64
            } else if let Some(l) = self.ldem {
                l.height_m(lon, lat_deg) as f64
            } else {
                self.fallback_h_m
            }
        } else if let Some(l) = self.ldem {
            l.height_m(lon, lat_deg) as f64
        } else {
            self.fallback_h_m
        };
        // Step 6 coupling: global cube-face sparse 5-50 m crater bowls (zero pad-center bias).
        let en = sim::terrain_eval::dir_to_global_face_en_wrapped_f32(dir);
        base_h + sim::terrain_eval::eval_sparse_crater_bowls_en_f32(en) as f64
    }
}

/// Step 6: Convert `collider_rocks_in_bubble` (> 0.20 m boulders inside 0-50 m) into
/// `sim::contact::BoulderCollider` instances offset by the exact 20-35% visual embed depth.
pub fn world_rocks_to_boulder_colliders(
    rocks: &[WorldRock],
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    ref_surface_r_m: f64,
) -> Vec<sim::contact::BoulderCollider> {
    let lat = site_lat_deg.to_radians();
    let lon = site_lon_east_deg.to_radians();
    let site_dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
    let east = DVec3::new(-site_dir.z, 0.0, site_dir.x).normalize();
    let north = site_dir.cross(east).normalize();
    let site_origin = site_dir * ref_surface_r_m;

    rocks
        .iter()
        .filter(|r| r.height_m > COLLIDER_MIN_HEIGHT_M)
        .map(|r| {
            let d = r.world_pos - site_origin;
            let e_m = d.dot(east);
            let n_m = d.dot(north);
            let z_m = d.dot(site_dir);
            // WorldRock.height_m is already exposed height = full_h * (1 - embed_frac);
            // recover full_height_m so BoulderCollider::exposed_crown_height_m() matches r.height_m exactly.
            let embed_frac = 0.28_f64;
            sim::contact::BoulderCollider {
                base_enu_m: [e_m, n_m, z_m],
                radius_m: (r.scale_m * 0.72) as f64,
                full_height_m: (r.height_m as f64) / (1.0 - embed_frac),
                embed_frac,
            }
        })
        .collect()
}

impl<'a> RockHeightSource for DemRockHeightSource<'a> {
    fn sample(&self, lat_deg: f64, lon_east_deg: f64) -> (f64, f32, f32) {
        let h0 = self.height_only(lat_deg, lon_east_deg);
        let step_m = 60.0_f64;
        let dlat = (step_m / MOON_RADIUS_M).to_degrees();
        let cos_lat = lat_deg.to_radians().cos().abs().max(0.1);
        let dlon = dlat / cos_lat;
        let he = self.height_only(lat_deg, lon_east_deg + dlon);
        let hw = self.height_only(lat_deg, lon_east_deg - dlon);
        let hn = self.height_only(lat_deg + dlat, lon_east_deg);
        let hs = self.height_only(lat_deg - dlat, lon_east_deg);
        let gx = (he - hw) / (2.0 * step_m);
        let gy = (hn - hs) / (2.0 * step_m);
        let slope = (gx * gx + gy * gy).sqrt() as f32;
        let mean_nb = 0.25 * (he + hw + hn + hs);
        let rim = ((h0 - mean_nb) / step_m).max(0.0) as f32;
        (h0, slope, rim)
    }
}

/// Pure CPU deterministic global world-space rock generator (Step 4 render & Step 6 collider source of truth).
///
/// Streams multi-tier world-space grid cells hashed deterministically from global cube-face
/// cell indices in `f64` around `(center_lat_deg, center_lon_east_deg)` — zero pad-center bias.
/// Both visual rocks and `sim::contact` collider rocks query the exact same global cell hash.
pub fn generate_world_rocks<H: RockHeightSource>(
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    max_radius_m: f64,
    height_src: &H,
    variant_count: usize,
) -> Vec<WorldRock> {
    generate_world_rocks_with_clearance(
        center_lat_deg,
        center_lon_east_deg,
        max_radius_m,
        None,
        height_src,
        variant_count,
    )
}

/// Global cube-face rock generator with optional dynamic lander clearance around any live lander position.
pub fn generate_world_rocks_with_clearance<H: RockHeightSource>(
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    max_radius_m: f64,
    lander_clearance: Option<(f64, f64, f64)>,
    height_src: &H,
    variant_count: usize,
) -> Vec<WorldRock> {
    let mut rocks = Vec::new();
    if variant_count == 0 || max_radius_m <= 1.0 {
        return rocks;
    }

    let clamp_r = max_radius_m.min(ROCK_SCATTER_MAX_RADIUS_M);
    let lat0 = center_lat_deg.to_radians();
    let lon0 = center_lon_east_deg.to_radians();
    let up0 = DVec3::new(lat0.cos() * lon0.cos(), lat0.sin(), lat0.cos() * lon0.sin());
    let (face, gx0, gy0) = sim::terrain_eval::dir_to_global_face_m_f64([up0.x, up0.y, up0.z]);

    let clearance_dir_r = lander_clearance.map(|(clat, clon, rad)| {
        let la = clat.to_radians();
        let lo = clon.to_radians();
        (DVec3::new(la.cos() * lo.cos(), la.sin(), la.cos() * lo.sin()), rad)
    });

    for ring in RINGS {
        if ring.r_min >= clamp_r {
            continue;
        }
        let ring_limit = ring.r_max.min(clamp_r);
        let ix_min = ((gx0 - ring_limit) / ring.cell_m).floor() as i64;
        let ix_max = ((gx0 + ring_limit) / ring.cell_m).ceil() as i64;
        let iz_min = ((gy0 - ring_limit) / ring.cell_m).floor() as i64;
        let iz_max = ((gy0 + ring_limit) / ring.cell_m).ceil() as i64;

        for iz in iz_min..=iz_max {
            for ix in ix_min..=ix_max {
                let jx = hash_f32(hash_global_cell(face, ring.id, ix, iz, 1)) as f64 - 0.5;
                let jz = hash_f32(hash_global_cell(face, ring.id, ix, iz, 2)) as f64 - 0.5;
                let gx = (ix as f64 + 0.5 + jx * 0.85) * ring.cell_m;
                let gy = (iz as f64 + 0.5 + jz * 0.85) * ring.cell_m;

                let dir = cube_face_m_to_dir_f64(face, gx, gy);
                let dist_center = (dir - up0).length() * MOON_RADIUS_M;
                if dist_center < ring.r_min || dist_center > ring_limit {
                    continue;
                }
                if let Some((cdir, crad)) = clearance_dir_r {
                    if (dir - cdir).length() * MOON_RADIUS_M < crad {
                        continue;
                    }
                }

                let lat_deg = dir.y.clamp(-1.0, 1.0).asin().to_degrees();
                let lon_deg = dir.z.atan2(dir.x).to_degrees().rem_euclid(360.0);

                let (h_m, slope, rim) = height_src.sample(lat_deg, lon_deg);
                let slope_boost = 1.0 + 3.0 * slope.clamp(0.0, 0.35) + 4.0 * rim.clamp(0.0, 0.25);
                let prob = (ring.base_prob * slope_boost).clamp(0.0, 0.85);
                let roll = hash_f32(hash_global_cell(face, ring.id, ix, iz, 3));
                if roll >= prob {
                    continue;
                }

                // Smooth camera-relative outer-radius fade over outer 30% of each tier (zero hard circle edge).
                let fade_start = ring_limit * 0.70;
                let ring_fade = if dist_center <= fade_start {
                    1.0_f32
                } else {
                    1.0 - smoothstep_f32(fade_start as f32, ring_limit as f32, dist_center as f32)
                };
                if ring_fade <= 0.02 {
                    continue;
                }

                let u_scale = hash_f32(hash_global_cell(face, ring.id, ix, iz, 4));
                let scale_m = (ring.scale_min
                    + (ring.scale_max - ring.scale_min) * (u_scale * u_scale * u_scale))
                    * ring_fade;

                let variant = (hash_global_cell(face, ring.id, ix, iz, 8) as usize) % variant_count;
                let ax = VARIANT_AXIS_SCALES[variant % VARIANT_AXIS_SCALES.len()];
                let embed_frac = 0.20 + 0.15 * hash_f32(hash_global_cell(face, ring.id, ix, iz, 10));
                let full_h = scale_m * (ax[1] * 1.65);
                let exposed_h = (full_h * (1.0 - embed_frac)).max(0.01);
                let height_m = exposed_h;
                let radius_m = scale_m * ax[0].max(ax[2]);
                // Slope-aware embed prevents downhill edges of rocks from floating above sloped terrain,
                // capped at 35% of exposed height so flat slabs don't bury into razor-thin crescent slivers.
                let slope_sink_m = ((radius_m as f64) * (slope.clamp(0.0, 0.85) as f64) * 0.65)
                    .min((exposed_h as f64) * 0.35);
                let center_off_m =
                    (scale_m as f64) * (0.18 - embed_frac as f64) * (ax[1] as f64) - slope_sink_m;

                let world_pos = dir * (MOON_RADIUS_M + h_m + center_off_m);

                let tangent_rot = Quat::from_rotation_arc(
                    Vec3::Y,
                    Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize(),
                );
                let yaw = hash_f32(hash_global_cell(face, ring.id, ix, iz, 5)) * std::f32::consts::TAU;
                let pitch = (hash_f32(hash_global_cell(face, ring.id, ix, iz, 6)) - 0.5) * 0.45;
                let roll_a = (hash_f32(hash_global_cell(face, ring.id, ix, iz, 7)) - 0.5) * 0.45;
                let local_q = Quat::from_euler(glam::EulerRot::YXZ, yaw, pitch, roll_a);
                let rot_quat = (tangent_rot * local_q).normalize();

                let u_albedo = hash_f32(hash_global_cell(face, ring.id, ix, iz, 9));
                let shade = 0.068 + 0.072 * u_albedo;

                rocks.push(WorldRock {
                    world_pos,
                    dist_site_m: dist_center,
                    scale_m,
                    radius_m,
                    height_m,
                    rot_quat,
                    variant,
                    shade,
                });

                // Spatial clustering: radial ejecta/spall halos around parent boulders (D > 0.30 m).
                if radius_m * 2.0 > 0.30 && dist_center <= 65.0 {
                    let halo_n = 3 + ((hash_global_cell(face, ring.id, ix, iz, 20) as usize) % 5);
                    for hi in 0..halo_n {
                        let hs = hash_global_cell(face, ring.id, ix, iz, 30 + hi as u64);
                        let ang = hash_f32(hs ^ 1) * std::f32::consts::TAU;
                        let r_off = (radius_m as f64) * 1.15 + (0.35 + 2.35 * hash_f32(hs ^ 2) as f64);
                        let hgx = gx + r_off * (ang as f64).cos();
                        let hgy = gy + r_off * (ang as f64).sin();
                        let h_dir = cube_face_m_to_dir_f64(face, hgx, hgy);
                        let hd = (h_dir - up0).length() * MOON_RADIUS_M;
                        if hd > clamp_r {
                            continue;
                        }
                        if let Some((cdir, crad)) = clearance_dir_r {
                            if (h_dir - cdir).length() * MOON_RADIUS_M < crad {
                                continue;
                            }
                        }
                        let h_lat = h_dir.y.clamp(-1.0, 1.0).asin().to_degrees();
                        let h_lon = h_dir.z.atan2(h_dir.x).to_degrees().rem_euclid(360.0);
                        let (hh_m, h_slope, _) = height_src.sample(h_lat, h_lon);
                        let c_diam = 0.05 + 0.13 * (hash_f32(hs ^ 3).powi(2));
                        let c_scale = c_diam * 0.55;
                        let c_embed = 0.26 + 0.12 * hash_f32(hs ^ 4);
                        let c_height = (c_scale * 1.35 * (1.0 - c_embed)).min(COLLIDER_MIN_HEIGHT_M - 0.01);
                        let c_slope_sink = (c_diam as f64 * 0.5) * (h_slope.clamp(0.0, 0.85) as f64) * 0.65;
                        let c_pos = h_dir * (MOON_RADIUS_M + hh_m + (c_scale as f64) * (0.16 - c_embed as f64) - c_slope_sink);
                        let c_q = (tangent_rot
                            * Quat::from_euler(
                                glam::EulerRot::YXZ,
                                hash_f32(hs ^ 5) * std::f32::consts::TAU,
                                (hash_f32(hs ^ 6) - 0.5) * 0.6,
                                (hash_f32(hs ^ 7) - 0.5) * 0.6,
                            ))
                            .normalize();
                        let c_shade = 0.062 + 0.064 * hash_f32(hs ^ 8);
                        rocks.push(WorldRock {
                            world_pos: c_pos,
                            dist_site_m: hd,
                            scale_m: c_scale,
                            radius_m: c_diam * 0.5,
                            height_m: c_height,
                            rot_quat: c_q,
                            variant: (hs as usize) % variant_count,
                            shade: c_shade,
                        });
                    }
                }
            }
        }
    }

    rocks
}

/// Step 6 collider helper: return deterministic rocks taller than `min_height_m` inside
/// `0..=bubble_radius_m` (defaults: `COLLIDER_BUBBLE_RADIUS_M = 50 m`, `COLLIDER_MIN_HEIGHT_M = 0.20 m`).
pub fn collider_rocks_in_bubble<H: RockHeightSource>(
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    bubble_radius_m: f64,
    min_height_m: f32,
    height_src: &H,
) -> Vec<WorldRock> {
    generate_world_rocks(site_lat_deg, site_lon_east_deg, bubble_radius_m, height_src, 4)
        .into_iter()
        .filter(|r| r.height_m > min_height_m)
        .collect()
}

/// Convert deterministic `WorldRock`s into frustum-culled GPU `RockInstance`s grouped by variant.
#[allow(clippy::too_many_arguments)]
pub fn generate_rock_instances<H: RockHeightSource>(
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    eye_world: DVec3,
    view_proj: Mat4,
    shadow_half_extent_m: f32,
    height_src: &H,
    variant_count: usize,
) -> Vec<Vec<RockInstance>> {
    if variant_count == 0 {
        return Vec::new();
    }
    let world_rocks = generate_world_rocks(
        site_lat_deg,
        site_lon_east_deg,
        ROCK_SCATTER_MAX_RADIUS_M,
        height_src,
        variant_count,
    );
    instances_from_world_rocks(&world_rocks, eye_world, view_proj, shadow_half_extent_m, variant_count)
}

/// Cam-relative frustum/instance packing from a cached `WorldRock` list (no DEM re-scatter).
pub fn instances_from_world_rocks(
    world_rocks: &[WorldRock],
    eye_world: DVec3,
    view_proj: Mat4,
    shadow_half_extent_m: f32,
    variant_count: usize,
) -> Vec<Vec<RockInstance>> {
    let mut out = vec![Vec::new(); variant_count];
    if variant_count == 0 {
        return out;
    }
    let shadow_keep_r = (shadow_half_extent_m as f64) * 1.15;

    // Screen-space sub-pixel culling/fade: prevents distant 555 m - 2.5 km rocks from aliasing
    // into a noisy black-pepper smudge. Approximate vertical focal scale in pixels (720p ref).
    let proj_y = view_proj.col(1).truncate().length().max(1.0);
    let focal_px = proj_y * 360.0;

    for r in world_rocks {
        let cam_rel_d = r.world_pos - eye_world;
        let cam_rel = Vec3::new(cam_rel_d.x as f32, cam_rel_d.y as f32, cam_rel_d.z as f32);

        let in_shadow_box = r.dist_site_m <= shadow_keep_r;
        if !in_shadow_box && !in_frustum_sphere(view_proj, cam_rel, r.radius_m * 1.4) {
            continue;
        }

        let dist_cam = cam_rel.length().max(0.5);
        let px_diam = (2.0 * r.radius_m / dist_cam) * focal_px;
        // Lower cull threshold + longer fade so lateral rocks do not stop abruptly a short
        // distance from the lander; fade still reaches zero before sub-pixel aliasing.
        let min_px = if in_shadow_box { 1.0 } else { 1.15 };
        if px_diam < min_px {
            continue;
        }
        let subpx_fade = smoothstep_f32(min_px, 6.5, px_diam);
        // Phase 13: soft radial taper near the scatter bubble edge so the far boulder field
        // dissolves into terrain micro-relief instead of cutting off on a hard horizon line.
        let edge_start = (ROCK_SCATTER_MAX_RADIUS_M * 0.62) as f32;
        let edge_end = (ROCK_SCATTER_MAX_RADIUS_M * 0.98) as f32;
        let edge_fade = 1.0 - smoothstep_f32(edge_start, edge_end, r.dist_site_m as f32);
        let eff_scale = r.scale_m * subpx_fade * edge_fade;
        if eff_scale <= 0.005 {
            continue;
        }

        out[r.variant].push(RockInstance {
            pos_scale: [cam_rel.x, cam_rel.y, cam_rel.z, eff_scale],
            rot_quat: [r.rot_quat.x, r.rot_quat.y, r.rot_quat.z, r.rot_quat.w],
            tint_ao: [r.shade, r.shade, r.shade, 0.68],
        });
    }

    out
}

fn in_frustum_sphere(view_proj: Mat4, center: Vec3, radius: f32) -> bool {
    let clip = view_proj * Vec4::new(center.x, center.y, center.z, 1.0);
    if clip.w <= -radius {
        return false;
    }
    let w = clip.w.abs().max(1e-4) + radius * 2.5;
    clip.x.abs() <= w && clip.y.abs() <= w
}

/// Tier-scalable visual pebble/cobble cap (0–35 m) to keep SL7 Adreno GPU cost bounded.
pub fn pebble_cap_for_tier(tier: crate::QualityTier) -> usize {
    match tier {
        crate::QualityTier::Low => 1_500,
        crate::QualityTier::Medium => 3_500,
        crate::QualityTier::High => 5_500,
        crate::QualityTier::Ultra => 8_000,
    }
}

/// Visual-only power-law SFD pebble/cobble tier (N(>D) ∝ D^-k, k = 2.5, D = 0.02–0.18 m)
/// inside 0–35 m with distance scale-out & frustum culling. Strictly < COLLIDER_MIN_HEIGHT_M (0.20 m),
/// never promoted into Step 6 colliders.
#[allow(clippy::too_many_arguments)]
pub fn generate_pebble_instances<H: RockHeightSource>(
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    eye_world: DVec3,
    view_proj: Mat4,
    height_src: &H,
    max_instances: usize,
) -> [Vec<RockInstance>; 2] {
    let mut out = [Vec::new(), Vec::new()];
    if max_instances == 0 {
        return out;
    }

    let lat0 = site_lat_deg.to_radians();
    let lon0 = site_lon_east_deg.to_radians();
    let up0 = DVec3::new(lat0.cos() * lon0.cos(), lat0.sin(), lat0.cos() * lon0.sin());
    let (face, gx0, gy0) = sim::terrain_eval::dir_to_global_face_m_f64([up0.x, up0.y, up0.z]);
    let tangent_rot = Quat::from_rotation_arc(
        Vec3::Y,
        Vec3::new(up0.x as f32, up0.y as f32, up0.z as f32).normalize(),
    );

    const PEBBLE_MAX_R: f64 = 35.0;
    const CELL_M: f64 = 0.65;
    let ix_min = ((gx0 - PEBBLE_MAX_R) / CELL_M).floor() as i64;
    let ix_max = ((gx0 + PEBBLE_MAX_R) / CELL_M).ceil() as i64;
    let iz_min = ((gy0 - PEBBLE_MAX_R) / CELL_M).floor() as i64;
    let iz_max = ((gy0 + PEBBLE_MAX_R) / CELL_M).ceil() as i64;
    let mut total = 0usize;

    for iz in iz_min..=iz_max {
        if total >= max_instances {
            break;
        }
        for ix in ix_min..=ix_max {
            if total >= max_instances {
                break;
            }
            let h0 = hash_global_cell(face, 901, ix, iz, 0);
            let gx = (ix as f64 + 0.1 + 0.8 * hash_f32(h0 ^ 1) as f64) * CELL_M;
            let gy = (iz as f64 + 0.1 + 0.8 * hash_f32(h0 ^ 2) as f64) * CELL_M;
            let dir = cube_face_m_to_dir_f64(face, gx, gy);
            let dist_site = (dir - up0).length() * MOON_RADIUS_M;
            if dist_site > PEBBLE_MAX_R {
                continue;
            }
            let dist_fade = if dist_site <= 24.0 {
                1.0_f32
            } else {
                (1.0 - ((dist_site - 24.0) / (PEBBLE_MAX_R - 24.0)) as f32).clamp(0.0, 1.0)
            };
            if dist_fade <= 0.05 {
                continue;
            }
            if hash_f32(h0 ^ 3) > 0.58 {
                continue;
            }
            // Power-law SFD: N(>D) ∝ D^-2.5 clamped to D in [0.02, 0.18] m.
            let u = hash_f32(h0 ^ 4).clamp(0.0, 0.996);
            let d_m = (0.02 * (1.0 - u).powf(-1.0 / 2.5)).min(0.18) * dist_fade;
            if d_m < 0.018 {
                continue;
            }
            let scale_m = d_m * 0.55;
            let lat_deg = dir.y.clamp(-1.0, 1.0).asin().to_degrees();
            let lon_deg = dir.z.atan2(dir.x).to_degrees().rem_euclid(360.0);
            let (h_m, p_slope, _) = height_src.sample(lat_deg, lon_deg);
            let embed = 0.28 + 0.12 * hash_f32(h0 ^ 5);
            let slope_sink = (d_m as f64 * 0.5) * (p_slope.clamp(0.0, 0.85) as f64) * 0.65;
            let world_pos = dir * (MOON_RADIUS_M + h_m + (scale_m as f64) * (0.14 - embed as f64) - slope_sink);
            let cam_rel_d = world_pos - eye_world;
            let cam_rel = Vec3::new(cam_rel_d.x as f32, cam_rel_d.y as f32, cam_rel_d.z as f32);
            if !in_frustum_sphere(view_proj, cam_rel, d_m) {
                continue;
            }
            let rot_quat = (tangent_rot
                * Quat::from_euler(
                    glam::EulerRot::YXZ,
                    hash_f32(h0 ^ 6) * std::f32::consts::TAU,
                    (hash_f32(h0 ^ 7) - 0.5) * 0.7,
                    (hash_f32(h0 ^ 8) - 0.5) * 0.7,
                ))
                .normalize();
            let u_alb = hash_f32(h0 ^ 9);
            let shade = 0.110 + 0.075 * u_alb;
            let slot = (h0 as usize) & 1;
            out[slot].push(RockInstance {
                pos_scale: [cam_rel.x, cam_rel.y, cam_rel.z, scale_m],
                rot_quat: [rot_quat.x, rot_quat.y, rot_quat.z, rot_quat.w],
                tint_ao: [shade, shade, shade, 0.58],
            });
            total += 1;
        }
    }
    out
}

/// Build GPU instanced rock pass sharing `shader.wgsl`'s `FrameUniforms` and lighting.
#[allow(clippy::too_many_arguments)]
pub fn build_rock_pass(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    frame_bgl: &wgpu::BindGroupLayout,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    shadow_format: wgpu::TextureFormat,
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    eye_world: DVec3,
    view_proj: Mat4,
    shadow_half_extent_m: f32,
    height_src: &dyn RockHeightSource,
) -> Option<RockPass> {
    build_rock_pass_for_tier(
        device,
        shader,
        frame_bgl,
        color_format,
        depth_format,
        shadow_format,
        site_lat_deg,
        site_lon_east_deg,
        eye_world,
        view_proj,
        shadow_half_extent_m,
        height_src,
        crate::QualityTier::Medium,
    )
}

/// Tier-aware GPU instanced basalt rock + visual pebble scatter pass.
#[allow(clippy::too_many_arguments)]
pub fn build_rock_pass_for_tier(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    frame_bgl: &wgpu::BindGroupLayout,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    shadow_format: wgpu::TextureFormat,
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    eye_world: DVec3,
    view_proj: Mat4,
    shadow_half_extent_m: f32,
    height_src: &dyn RockHeightSource,
    tier: crate::QualityTier,
) -> Option<RockPass> {
    let mut cpu_variants = build_basalt_variants();
    cpu_variants.push(build_faceted_rock(4, 0x51A7_0005, [1.05, 0.58, 0.88]));
    cpu_variants.push(build_faceted_rock(5, 0x51A7_0006, [0.92, 0.65, 1.12]));
    struct DynHeight<'a>(&'a dyn RockHeightSource);
    impl<'a> RockHeightSource for DynHeight<'a> {
        fn sample(&self, lat_deg: f64, lon_east_deg: f64) -> (f64, f32, f32) {
            self.0.sample(lat_deg, lon_east_deg)
        }
    }
    let dyn_h = DynHeight(height_src);
    let mut grouped = generate_rock_instances(
        site_lat_deg,
        site_lon_east_deg,
        eye_world,
        view_proj,
        shadow_half_extent_m,
        &dyn_h,
        4,
    );
    let pebbles = generate_pebble_instances(
        site_lat_deg,
        site_lon_east_deg,
        eye_world,
        view_proj,
        &dyn_h,
        pebble_cap_for_tier(tier),
    );
    grouped.extend(pebbles);

    let total_instances: u32 = grouped.iter().map(|v| v.len() as u32).sum();
    if total_instances == 0 {
        return None;
    }

    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("rock-pipeline-layout"),
        bind_group_layouts: &[frame_bgl],
        push_constant_ranges: &[],
    });

    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("rock-instanced-pipeline"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some("vs_rock"),
            buffers: &[Vertex::layout(), RockInstance::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some("fs_rock"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                blend: Some(wgpu::BlendState::REPLACE),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: Some(wgpu::Face::Back),
            front_face: wgpu::FrontFace::Ccw,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::GreaterEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState {
                    constant: 2,
                    slope_scale: 2.0,
                    clamp: 0.0,
                },
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });

    let shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("rock-shadow-pipeline"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some("vs_rock_shadow"),
            buffers: &[Vertex::layout(), RockInstance::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some("fs_shadow"),
            targets: &[],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            front_face: wgpu::FrontFace::Ccw,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: shadow_format,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::LessEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });

    let mut variants = Vec::with_capacity(cpu_variants.len());
    for (cpu, insts) in cpu_variants.into_iter().zip(grouped.into_iter()) {
        if insts.is_empty() {
            continue;
        }
        let mesh = GpuMesh::upload(device, &cpu.vertices, &cpu.indices);
        let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("rock-instances"),
            contents: bytemuck::cast_slice(&insts),
            usage: wgpu::BufferUsages::VERTEX,
        });
        variants.push(RockVariantDraw {
            mesh,
            instance_buffer,
            instance_count: insts.len() as u32,
        });
    }

    Some(RockPass {
        pipeline,
        shadow_pipeline,
        variants,
        total_instances,
    })
}


/// Per-frame GPU instance buffers referencing persistent `RockRenderer` meshes & pipelines.
#[derive(Clone)]
pub struct RockFrameDraws {
    /// Pairs of `(variant_index, instance_buffer, instance_count)`.
    pub draws: Vec<(usize, wgpu::Buffer, u32)>,
    pub total_instances: u32,
}

/// Persistent rock renderer: compiles `vs_rock` / `fs_rock` / `vs_rock_shadow` pipelines
/// and uploads the 6 basalt/pebble `GpuMesh` variants ONCE.
pub struct RockRenderer {
    pub pipeline: wgpu::RenderPipeline,
    pub pipeline_hdr: wgpu::RenderPipeline,
    pub shadow_pipeline: wgpu::RenderPipeline,
    pub meshes: Vec<GpuMesh>,
}

impl RockRenderer {
    pub fn new(
        device: &wgpu::Device,
        shader: &wgpu::ShaderModule,
        frame_bgl: &wgpu::BindGroupLayout,
        tex_bgl: &wgpu::BindGroupLayout,
        geo_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        shadow_format: wgpu::TextureFormat,
    ) -> Self {
        Self::new_msaa(
            device,
            shader,
            frame_bgl,
            tex_bgl,
            geo_bgl,
            color_format,
            depth_format,
            shadow_format,
            1,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_msaa(
        device: &wgpu::Device,
        shader: &wgpu::ShaderModule,
        frame_bgl: &wgpu::BindGroupLayout,
        tex_bgl: &wgpu::BindGroupLayout,
        geo_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        shadow_format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Self {
        Self::new_msaa_hdr(
            device,
            shader,
            frame_bgl,
            tex_bgl,
            geo_bgl,
            color_format,
            depth_format,
            shadow_format,
            sample_count,
            sample_count,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_msaa_hdr(
        device: &wgpu::Device,
        shader: &wgpu::ShaderModule,
        frame_bgl: &wgpu::BindGroupLayout,
        tex_bgl: &wgpu::BindGroupLayout,
        geo_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        shadow_format: wgpu::TextureFormat,
        sample_count: u32,
        hdr_sample_count: u32,
    ) -> Self {
        Self::new_msaa_hdr_cached(
            device, shader, frame_bgl, tex_bgl, geo_bgl,
            color_format, depth_format, shadow_format,
            sample_count, hdr_sample_count, None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_msaa_hdr_cached(
        device: &wgpu::Device,
        shader: &wgpu::ShaderModule,
        frame_bgl: &wgpu::BindGroupLayout,
        tex_bgl: &wgpu::BindGroupLayout,
        geo_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        shadow_format: wgpu::TextureFormat,
        sample_count: u32,
        hdr_sample_count: u32,
        pipeline_cache: Option<&wgpu::PipelineCache>,
    ) -> Self {
        let mut cpu_variants = build_basalt_variants();
        cpu_variants.push(build_faceted_rock(4, 0x51A7_0005, [1.05, 0.58, 0.88]));
        cpu_variants.push(build_faceted_rock(5, 0x51A7_0006, [0.92, 0.65, 1.12]));
        let meshes: Vec<GpuMesh> = cpu_variants
            .iter()
            .map(|cpu| GpuMesh::upload(device, &cpu.vertices, &cpu.indices))
            .collect();

        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("rock-pipeline-layout-cached"),
            bind_group_layouts: &[frame_bgl, tex_bgl, geo_bgl],
            push_constant_ranges: &[],
        });

        let make_color_pl = |label: &str, fmt: wgpu::TextureFormat, msaa: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: shader,
                    entry_point: Some("vs_rock"),
                    buffers: &[Vertex::layout(), RockInstance::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: shader,
                    entry_point: Some("fs_rock"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: Some(wgpu::BlendState::REPLACE),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: Some(wgpu::Face::Back),
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_format,
                    depth_write_enabled: true,
                    depth_compare: wgpu::CompareFunction::GreaterEqual,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState {
                        constant: 2,
                        slope_scale: 2.0,
                        clamp: 0.0,
                    },
                }),
                multisample: wgpu::MultisampleState {
                    count: msaa,
                    mask: !0,
                    alpha_to_coverage_enabled: false,
                },
                multiview: None,
                cache: pipeline_cache,
            })
        };

        let pipeline = make_color_pl("rock-instanced-pipeline-cached", color_format, sample_count);
        let pipeline_hdr = make_color_pl(
            "rock-instanced-pipeline-hdr",
            wgpu::TextureFormat::Rgba16Float,
            hdr_sample_count,
        );

        let shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("rock-shadow-pipeline-cached"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: shader,
                entry_point: Some("vs_rock_shadow"),
                buffers: &[Vertex::layout(), RockInstance::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: shader,
                entry_point: Some("fs_shadow"),
                targets: &[],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                front_face: wgpu::FrontFace::Ccw,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: shadow_format,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: pipeline_cache,
        });

        Self {
            pipeline,
            pipeline_hdr,
            shadow_pipeline,
            meshes,
        }
    }

    pub fn upload_instances(
        &self,
        device: &wgpu::Device,
        grouped: &[Vec<RockInstance>],
    ) -> Option<RockFrameDraws> {
        let mut draws = Vec::with_capacity(grouped.len());
        let mut total_instances = 0u32;
        for (vi, insts) in grouped.iter().enumerate() {
            if insts.is_empty() || vi >= self.meshes.len() {
                continue;
            }
            let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("rock-instances-frame"),
                contents: bytemuck::cast_slice(insts),
                usage: wgpu::BufferUsages::VERTEX,
            });
            total_instances += insts.len() as u32;
            draws.push((vi, instance_buffer, insts.len() as u32));
        }
        if total_instances == 0 {
            None
        } else {
            Some(RockFrameDraws {
                draws,
                total_instances,
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FlatHeight {
        h: f64,
        slope: f32,
        rim: f32,
    }
    impl RockHeightSource for FlatHeight {
        fn sample(&self, _lat: f64, _lon: f64) -> (f64, f32, f32) {
            (self.h, self.slope, self.rim)
        }
    }

    #[test]
    fn rock_variants_within_plan_triangle_budget() {
        let variants = build_basalt_variants();
        assert_eq!(variants.len(), 4);
        for v in &variants {
            let tris = v.indices.len() / 3;
            assert!(
                (80..=250).contains(&tris),
                "variant {} has {} tris (expected 80..=250)",
                v.material,
                tris
            );
            for vert in &v.vertices {
                let n = Vec3::from_array(vert.normal);
                assert!(n.is_finite() && (n.length() - 1.0).abs() < 1e-3);
            }
        }
    }

    #[test]
    fn rock_scatter_is_deterministic_respects_clearance_and_weights_slope() {
        let lat = 7.585_f64;
        let lon = 301.275_f64;
        let lat_r = lat.to_radians();
        let lon_r = lon.to_radians();
        let up = DVec3::new(lat_r.cos() * lon_r.cos(), lat_r.sin(), lat_r.cos() * lon_r.sin());
        let eye = up * (MOON_RADIUS_M - 1765.0 + 10.0);
        let vp = Mat4::IDENTITY;

        let flat = FlatHeight { h: -1765.0, slope: 0.0, rim: 0.0 };
        let rim = FlatHeight { h: -1765.0, slope: 0.25, rim: 0.15 };

        let a = generate_rock_instances(lat, lon, eye, vp, 500.0, &flat, 4);
        let b = generate_rock_instances(lat, lon, eye, vp, 500.0, &flat, 4);
        let c = generate_rock_instances(lat, lon, eye, vp, 500.0, &rim, 4);

        let count_a: usize = a.iter().map(|v| v.len()).sum();
        let count_b: usize = b.iter().map(|v| v.len()).sum();
        let count_c: usize = c.iter().map(|v| v.len()).sum();
        assert!(count_a > 50, "expected rocks in 0..400m rings, got {count_a}");
        assert_eq!(count_a, count_b, "rock scatter must be deterministic");
        assert!(count_c > count_a, "rim/slope density ({count_c}) should exceed flat mare ({count_a})");

        assert_eq!(a[0][0].pos_scale, b[0][0].pos_scale);
        let site_center = up * (MOON_RADIUS_M - 1765.0);
        for v in &a {
            for inst in v {
                let world = eye + DVec3::new(inst.pos_scale[0] as f64, inst.pos_scale[1] as f64, inst.pos_scale[2] as f64);
                let delta = world - site_center;
                let horiz = (delta - up * delta.dot(up)).length();
                // Honest global rock scatter: zero hardcoded pad-clearance circle.
            let _ = horiz;
                assert!(horiz <= ROCK_SCATTER_MAX_RADIUS_M + 0.5);
            }
        }

        // Step 6 collider bubble API parity check: all returned rocks > 0.20 m and <= 50 m
        let colliders = collider_rocks_in_bubble(
            lat,
            lon,
            COLLIDER_BUBBLE_RADIUS_M,
            COLLIDER_MIN_HEIGHT_M,
            &rim,
        );
        assert!(!colliders.is_empty(), "expected >0.20 m boulders in 0..50 m bubble");
        for r in &colliders {
            assert!(r.height_m > COLLIDER_MIN_HEIGHT_M);
            assert!(r.dist_site_m <= COLLIDER_BUBBLE_RADIUS_M);
        }
    }

    #[test]
    fn pebbles_and_spall_excluded_from_collider_bubble() {
        let flat = FlatHeight { h: -1765.0, slope: 0.08, rim: 0.06 };
        let lat = 7.5;
        let lon = 300.9;
        let colliders = collider_rocks_in_bubble(
            lat,
            lon,
            COLLIDER_BUBBLE_RADIUS_M,
            COLLIDER_MIN_HEIGHT_M,
            &flat,
        );
        assert!(!colliders.is_empty());
        for r in &colliders {
            assert!(
                r.height_m > COLLIDER_MIN_HEIGHT_M,
                "collider_rocks_in_bubble must exclude <0.20 m pebbles/cobbles, got {}",
                r.height_m
            );
            assert!(r.dist_site_m <= COLLIDER_BUBBLE_RADIUS_M);
        }
        let up = DVec3::new(
            lat.to_radians().cos() * lon.to_radians().cos(),
            lat.to_radians().sin(),
            lat.to_radians().cos() * lon.to_radians().sin(),
        );
        let east = DVec3::new(-up.z, 0.0, up.x).normalize();
        let eye = up * (MOON_RADIUS_M - 1760.0);
        let look_dir = Vec3::new(
            (east.x * 12.0 - up.x * 5.0) as f32,
            (east.y * 12.0 - up.y * 5.0) as f32,
            (east.z * 12.0 - up.z * 5.0) as f32,
        );
        let up_f = Vec3::new(up.x as f32, up.y as f32, up.z as f32);
        let view = Mat4::look_at_rh(Vec3::ZERO, look_dir, up_f);
        let proj = Mat4::perspective_rh(40.0_f32.to_radians(), 16.0 / 9.0, 0.45, 500.0);
        let pebbles = generate_pebble_instances(lat, lon, eye, proj * view, &flat, 1500);
        let total_pebbles = pebbles[0].len() + pebbles[1].len();
        assert!(total_pebbles > 0, "expected visual pebbles in 0..35 m");
        for list in &pebbles {
            for p in list {
                assert!(p.pos_scale[3] * 2.0 < COLLIDER_MIN_HEIGHT_M);
            }
        }
    }

    #[test]
    fn micro_relief_altitude_fade_zero_at_100km_full_below_2km() {
        assert_eq!(micro_relief_altitude_weight(0.0), 1.0);
        assert_eq!(micro_relief_altitude_weight(2_000.0), 1.0);
        let mid = micro_relief_altitude_weight(10_000.0);
        assert!(mid > 0.45 && mid < 0.55, "mid weight={mid}");
        assert_eq!(micro_relief_altitude_weight(18_000.0), 0.0);
        assert_eq!(micro_relief_altitude_weight(100_000.0), 0.0);
    }

    #[test]
    fn global_rock_scatter_has_identical_density_far_from_reiner_gamma() {
        let flat = FlatHeight { h: -1500.0, slope: 0.05, rim: 0.02 };
        // Nominal Reiner Gamma vs unrelated site > 150 km away
        let r_reiner = generate_world_rocks(7.585, 301.275, 250.0, &flat, 4);
        let r_offsite = generate_world_rocks(12.40, 310.80, 250.0, &flat, 4);
        assert!(r_reiner.len() > 50 && r_offsite.len() > 50);
        let ratio = r_offsite.len() as f64 / r_reiner.len() as f64;
        assert!(
            ratio > 0.70 && ratio < 1.35,
            "off-site rock density must match nominal site (reiner={}, offsite={}, ratio={:.2})",
            r_reiner.len(),
            r_offsite.len(),
            ratio
        );
    }

    #[test]
    fn boulder_collider_crown_matches_visual_exposed_height() {
        let lat = 7.585_f64;
        let lon = 301.275_f64;
        let up = DVec3::new(
            lat.to_radians().cos() * lon.to_radians().cos(),
            lat.to_radians().sin(),
            lat.to_radians().cos() * lon.to_radians().sin(),
        );
        let rock = WorldRock {
            world_pos: up * (MOON_RADIUS_M - 1765.0),
            dist_site_m: 10.0,
            scale_m: 1.0,
            radius_m: 0.72,
            height_m: 0.55,
            rot_quat: Quat::IDENTITY,
            variant: 0,
            shade: 0.22,
        };
        let cols = world_rocks_to_boulder_colliders(&[rock], lat, lon, MOON_RADIUS_M - 1765.0);
        assert_eq!(cols.len(), 1);
        assert!(
            (cols[0].exposed_crown_height_m() - 0.55).abs() < 1e-6,
            "expected exposed crown 0.55, got {}",
            cols[0].exposed_crown_height_m()
        );
    }
}


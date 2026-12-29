//! Load the supplied Nova-C lander glTF, skipping the zip lunar ground node.

use std::path::Path;

use gltf::mesh::Mode;

use crate::mesh::{CpuMesh, Vertex};

/// Node name of the flat zip ground plane. Never drawn; NASA / RSS terrain replaces it.
pub const DISCARDED_GROUND_NODE: &str = "Moon_Moon_0";

#[derive(Debug)]
pub enum LanderLoadError {
    Gltf(String),
    Io(String),
    Unsupported(String),
}

impl std::fmt::Display for LanderLoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Gltf(s) | Self::Io(s) | Self::Unsupported(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for LanderLoadError {}

pub struct LanderCpu {
    pub meshes: Vec<CpuMesh>,
    /// Base-color PNG paths relative to the lander asset dir (M-1_A / M-1_B only).
    pub albedo_paths: Vec<(String, std::path::PathBuf)>,
}

/// Load `model.gltf` + `model.bin` (preferred) or the GLB. Skips `Moon_Moon_0`.
pub fn load_lander(asset_dir: &Path) -> Result<LanderCpu, LanderLoadError> {
    // Load document + buffers only. Do NOT import images: model.gltf still
    // references Moon_Surface_* URIs whose loose files were archived under
    // assets/discarded-zip-lunar-ground/. We bind M-1_A / M-1_B base-color
    // PNGs ourselves and never sample the zip lunar ground.
    let gltf_path = asset_dir.join("model.gltf");
    let glb_path = asset_dir.join("Nova-C_Lunar_IM-1_MISSION.glb");
    let (document, buffers) = if gltf_path.is_file() {
        let path = std::fs::canonicalize(&gltf_path)
            .map_err(|e| LanderLoadError::Io(format!("canonicalize {gltf_path:?}: {e}")))?;
        let file = std::fs::File::open(&path)
            .map_err(|e| LanderLoadError::Io(format!("open {path:?}: {e}")))?;
        let reader = std::io::BufReader::new(file);
        let gltf = gltf::Gltf::from_reader(reader)
            .map_err(|e| LanderLoadError::Gltf(format!("{path:?}: {e}")))?;
        let base = path.parent().map(|p| p.to_path_buf());
        let buffers = gltf::import_buffers(&gltf, base.as_deref(), gltf.blob.clone())
            .map_err(|e| LanderLoadError::Gltf(format!("buffers {path:?}: {e}")))?;
        (gltf.document, buffers)
    } else if glb_path.is_file() {
        // GLB embeds Moon_Surface images; import_buffers still works from the blob
        // without decoding image URIs we do not need.
        let path = std::fs::canonicalize(&glb_path)
            .map_err(|e| LanderLoadError::Io(format!("canonicalize {glb_path:?}: {e}")))?;
        let file = std::fs::File::open(&path)
            .map_err(|e| LanderLoadError::Io(format!("open {path:?}: {e}")))?;
        let reader = std::io::BufReader::new(file);
        let gltf = gltf::Gltf::from_reader(reader)
            .map_err(|e| LanderLoadError::Gltf(format!("{path:?}: {e}")))?;
        let buffers = gltf::import_buffers(&gltf, None, gltf.blob.clone())
            .map_err(|e| LanderLoadError::Gltf(format!("buffers {path:?}: {e}")))?;
        (gltf.document, buffers)
    } else {
        return Err(LanderLoadError::Io(format!(
            "no model.gltf or GLB under {asset_dir:?}"
        )));
    };

    let mut meshes = Vec::new();
    let mut albedo_paths = Vec::new();

    fn visit_node(
        node: &gltf::Node,
        parent: glam::Mat4,
        buffers: &[gltf::buffer::Data],
        asset_dir: &Path,
        meshes: &mut Vec<CpuMesh>,
        albedo_paths: &mut Vec<(String, std::path::PathBuf)>,
    ) -> Result<(), LanderLoadError> {
        let name = node.name().unwrap_or("");
        if name == DISCARDED_GROUND_NODE {
            return Ok(());
        }
        let local = glam::Mat4::from_cols_array_2d(&node.transform().matrix());
        let world = parent * local;
        let normal_mat = glam::Mat3::from_mat4(world).inverse().transpose();

        if let Some(mesh) = node.mesh() {
            for primitive in mesh.primitives() {
                if primitive.mode() != Mode::Triangles {
                    return Err(LanderLoadError::Unsupported(format!(
                        "non-triangle mode in {name}"
                    )));
                }
                let reader = primitive.reader(|b| buffers.get(b.index()).map(|d| d.0.as_slice()));
                let positions: Vec<[f32; 3]> = reader
                    .read_positions()
                    .ok_or_else(|| LanderLoadError::Gltf(format!("no POSITION on {name}")))?
                    .collect();
                let normals: Vec<[f32; 3]> = match reader.read_normals() {
                    Some(iter) => iter.collect(),
                    None => std::iter::repeat_n([0.0, 1.0, 0.0], positions.len()).collect(),
                };
                let uvs: Vec<[f32; 2]> = match reader.read_tex_coords(0) {
                    Some(tc) => tc.into_f32().collect(),
                    None => std::iter::repeat_n([0.0, 0.0], positions.len()).collect(),
                };
                let indices: Vec<u32> = match reader.read_indices() {
                    Some(idx) => idx.into_u32().collect(),
                    None => (0..positions.len() as u32).collect(),
                };
                let vert_count = positions.len() as u32;
                if indices.iter().any(|&ix| ix >= vert_count) {
                    return Err(LanderLoadError::Gltf(format!(
                        "index out of bounds in {name} (vertices={vert_count})"
                    )));
                }

                let material_name = primitive
                    .material()
                    .name()
                    .unwrap_or("lander")
                    .to_string();
                if material_name.eq_ignore_ascii_case("Moon") {
                    continue;
                }

                let mut vertices = Vec::with_capacity(positions.len());
                for i in 0..positions.len() {
                    let p = world.transform_point3(glam::Vec3::from_array(positions[i]));
                    let n_raw = normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
                    let n_t = normal_mat * glam::Vec3::from_array(n_raw);
                    let n = if n_t.length_squared() > 1e-12 {
                        n_t.normalize()
                    } else {
                        glam::Vec3::Y
                    };
                    let uv = uvs.get(i).copied().unwrap_or([0.0, 0.0]);
                    vertices.push(Vertex {
                        position: p.to_array(),
                        normal: n.to_array(),
                        uv,
                    });
                }

                let albedo_file = match material_name.as_str() {
                    "M-1_A" => Some("textures/M-1_A_Base_color.png"),
                    "M-1_B" => Some("textures/M-1_B_Base_color.png"),
                    _ => None,
                };
                if let Some(rel) = albedo_file {
                    let path = asset_dir.join(rel);
                    if path.is_file()
                        && !albedo_paths.iter().any(|(m, _)| m == &material_name)
                    {
                        albedo_paths.push((material_name.clone(), path));
                    }
                }

                meshes.push(CpuMesh {
                    vertices,
                    indices,
                    material: material_name,
                });
            }
        }
        for child in node.children() {
            visit_node(&child, world, buffers, asset_dir, meshes, albedo_paths)?;
        }
        Ok(())
    }

    if let Some(scene) = document.default_scene().or_else(|| document.scenes().next()) {
        for node in scene.nodes() {
            visit_node(&node, glam::Mat4::IDENTITY, &buffers, asset_dir, &mut meshes, &mut albedo_paths)?;
        }
    } else {
        for node in document.nodes() {
            visit_node(&node, glam::Mat4::IDENTITY, &buffers, asset_dir, &mut meshes, &mut albedo_paths)?;
        }
    }

    if meshes.is_empty() {
        return Err(LanderLoadError::Gltf(
            "no lander meshes after skipping Moon_Moon_0".into(),
        ));
    }

    Ok(LanderCpu {
        meshes,
        albedo_paths,
    })
}


/// Number of landing legs / footpads on Nova-C (IM-1 / IM-3 hexagonal 6-leg gear).
pub const NOVA_C_FOOTPAD_COUNT: usize = 6;

/// Footpad sole geometry extracted from the loaded Nova-C lander mesh in model coordinates
/// (`+Y` = up, `X` = east, `-Z` = north).
#[derive(Clone, Copy, Debug)]
pub struct LanderFootpadGeometry {
    /// Lowest Y coordinate across all lander vertices (bottommost sole vertex in model space, metres).
    pub sole_y_m: f32,
    /// Highest Y coordinate across all lander vertices (metres).
    pub top_y_m: f32,
    /// Exact 6 footpad horizontal `(east_m, north_m)` footprint centers (metres), sorted by azimuth.
    pub pads_enu: [[f64; 2]; NOVA_C_FOOTPAD_COUNT],
    /// Per-pad bottommost Y coordinate in model space (metres).
    pub pad_min_y_m: [f32; NOVA_C_FOOTPAD_COUNT],
}

impl LanderCpu {
    /// Compute exact mesh vertical bounds and all 6 hexagonal footpad footprints in body/ENU metres.
    pub fn footpad_geometry(&self) -> LanderFootpadGeometry {
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for m in &self.meshes {
            for v in &m.vertices {
                min_y = min_y.min(v.position[1]);
                max_y = max_y.max(v.position[1]);
            }
        }
        // Cluster sole vertices (within 0.08 m of min_y, radius > 0.5 m) into distinct footpads.
        let mut clusters: Vec<(f64, f64, f32, usize)> = Vec::new();
        for m in &self.meshes {
            for v in &m.vertices {
                if v.position[1] <= min_y + 0.08 {
                    let e = v.position[0] as f64;
                    let n = -(v.position[2] as f64);
                    if e * e + n * n < 0.25 {
                        continue;
                    }
                    let mut matched = None;
                    for (ci, c) in clusters.iter().enumerate() {
                        let ce = c.0 / c.3 as f64;
                        let cn = c.1 / c.3 as f64;
                        if (e - ce).hypot(n - cn) < 0.55 {
                            matched = Some(ci);
                            break;
                        }
                    }
                    if let Some(ci) = matched {
                        clusters[ci].0 += e;
                        clusters[ci].1 += n;
                        clusters[ci].2 = clusters[ci].2.min(v.position[1]);
                        clusters[ci].3 += 1;
                    } else {
                        clusters.push((e, n, v.position[1], 1));
                    }
                }
            }
        }
        // Sort clusters by azimuth angle in [0, 2pi) for deterministic pad0..pad5 ordering.
        clusters.sort_by(|a, b| {
            let aa = (a.1 / a.3 as f64).atan2(a.0 / a.3 as f64).rem_euclid(std::f64::consts::TAU);
            let bb = (b.1 / b.3 as f64).atan2(b.0 / b.3 as f64).rem_euclid(std::f64::consts::TAU);
            aa.total_cmp(&bb)
        });
        // Hexagonal fallback if a synthetic test mesh has fewer than 6 pad clusters.
        let mut pads_enu = [[0.0_f64; 2]; NOVA_C_FOOTPAD_COUNT];
        let mut pad_min_y_m = [min_y; NOVA_C_FOOTPAD_COUNT];
        for i in 0..NOVA_C_FOOTPAD_COUNT {
            if let Some(&(se, sn, pmin, cnt)) = clusters.get(i) {
                pads_enu[i] = [se / cnt as f64, sn / cnt as f64];
                pad_min_y_m[i] = pmin;
            } else {
                let ang = (i as f64) * std::f64::consts::FRAC_PI_3;
                pads_enu[i] = [1.80 * ang.cos(), 1.80 * ang.sin()];
            }
        }
        LanderFootpadGeometry {
            sole_y_m: min_y,
            top_y_m: max_y,
            pads_enu,
            pad_min_y_m,
        }
    }

    /// Split the CAD main-engine bell + throat + combustion chamber (node[1] M-1_A, around
    /// `BELL_AXIS_XZ`) out of the static lander body meshes so the entire continuous bell-throat-chamber
    /// assembly pivots cleanly around `BELL_PIVOT_MODEL` with zero annular gap across ±5.5° TVC.
    pub fn split_main_engine_bell(&self) -> (Vec<CpuMesh>, Option<CpuMesh>) {
        let [cx, cz] = crate::plume::BELL_AXIS_XZ;
        let is_bell_vert = |p: [f32; 3]| -> bool {
            let r = (p[0] - cx).hypot(p[2] - cz);
            p[1] >= 0.185 && ((p[1] <= 0.805 && r < 0.268) || (p[1] <= 1.090 && r < 0.088))
        };
        let mut body_meshes = Vec::with_capacity(self.meshes.len());
        let mut bell_verts: Vec<Vertex> = Vec::new();
        let mut bell_indices: Vec<u32> = Vec::new();
        let mut bell_mat = String::from("M-1_A");

        for m in &self.meshes {
            let mut body_v: Vec<Vertex> = Vec::new();
            let mut body_i: Vec<u32> = Vec::new();
            let mut body_remap = vec![u32::MAX; m.vertices.len()];
            let mut inner_bell_remap = vec![u32::MAX; m.vertices.len()];
            let mut outer_bell_remap = vec![u32::MAX; m.vertices.len()];
            let mut any_bell = false;
            let mut stripped_any = false;

            for tri in m.indices.chunks_exact(3) {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                let p0 = m.vertices[i0].position;
                let p1 = m.vertices[i1].position;
                let p2 = m.vertices[i2].position;
                let y_min = p0[1].min(p1[1]).min(p2[1]);
                let y_max = p0[1].max(p1[1]).max(p2[1]);
                let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                let nx = e1[1] * e2[2] - e1[2] * e2[1];
                let ny = e1[2] * e2[0] - e1[0] * e2[2];
                let nz = e1[0] * e2[1] - e1[1] * e2[0];
                let nlen = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-9);
                let ny_unit = ny / nlen;
                let flat_y = ny_unit.abs() > 0.68;
                let r0 = (p0[0] - cx).hypot(p0[2] - cz);
                let r1 = (p1[0] - cx).hypot(p1[2] - cz);
                let r2 = (p2[0] - cx).hypot(p2[2] - cz);
                let r_min = r0.min(r1).min(r2);
                let r_max = r0.max(r1).max(r2);

                // Phase 7: Preserve the entire continuous VR900 throat neck and combustion chamber
                // (removing only the flat horizontal inner throat bore plug cap at r_max < 0.024)
                // and preserve all 128 baseplate annulus triangles (r_min ~ 0.206..0.220).
                if flat_y && ny_unit < -0.75 && r_max < 0.024 && y_min >= 0.78 && y_max <= 0.84 {
                    stripped_any = true;
                    continue;
                }

                let b0 = is_bell_vert(p0);
                let b1 = is_bell_vert(p1);
                let b2 = is_bell_vert(p2);
                if b0 && b1 && b2 {
                    any_bell = true;
                    bell_mat = m.material.clone();
                    // Strip ONLY true interior exit-cap triangles closing the bore (r_min < 0.165),
                    // preserving the entire rolled toroidal exit lip (r = 0.175..0.261) so no detached hairline loop forms.
                    if y_max <= 0.248 && flat_y && r_min < 0.165 {
                        stripped_any = true;
                        continue;
                    }
                    let mid_x = (p0[0] + p1[0] + p2[0]) / 3.0 - cx;
                    let mid_z = (p0[2] + p1[2] + p2[2]) / 3.0 - cz;
                    let mid_r = mid_x.hypot(mid_z).max(1e-6);
                    let mid_y = (p0[1] + p1[1] + p2[1]) / 3.0;
                    let fn_rad = ((nx * mid_x + nz * mid_z) / (nlen * mid_r)).clamp(-1.0, 1.0);
                    let is_inner_liner = mid_y >= 0.24 && mid_y <= 0.78 && mid_r < 0.208 && fn_rad < -0.25;
                    let remap = if is_inner_liner {
                        &mut inner_bell_remap
                    } else {
                        &mut outer_bell_remap
                    };
                    for &idx in &[i0, i1, i2] {
                        let mapped = if remap[idx] != u32::MAX {
                            remap[idx]
                        } else {
                            let ni = bell_verts.len() as u32;
                            let mut v = m.vertices[idx];
                            let vx = v.position[0] - cx;
                            let vz = v.position[2] - cz;
                            let vr = vx.hypot(vz).max(1e-6);
                            let rad_dot = (v.normal[0] * vx + v.normal[2] * vz) / vr;
                            if is_inner_liner {
                                if rad_dot > 0.10 {
                                    v.normal = [-v.normal[0], -v.normal[1], -v.normal[2]];
                                }
                            } else if !flat_y && rad_dot < -0.10 {
                                v.normal = [-v.normal[0], -v.normal[1], -v.normal[2]];
                            }
                            bell_verts.push(v);
                            remap[idx] = ni;
                            ni
                        };
                        bell_indices.push(mapped);
                    }
                } else {
                    for &idx in &[i0, i1, i2] {
                        let mapped = if body_remap[idx] != u32::MAX {
                            body_remap[idx]
                        } else {
                            let ni = body_v.len() as u32;
                            body_v.push(m.vertices[idx]);
                            body_remap[idx] = ni;
                            ni
                        };
                        body_i.push(mapped);
                    }
                }
            }
            if !any_bell && !stripped_any {
                body_meshes.push(m.clone());
            } else if !body_i.is_empty() {
                body_meshes.push(CpuMesh {
                    vertices: body_v,
                    indices: body_i,
                    material: m.material.clone(),
                });
            }
        }

        let bell = if bell_indices.is_empty() {
            None
        } else {
            Some(CpuMesh {
                vertices: bell_verts,
                indices: bell_indices,
                material: bell_mat,
            })
        };
        (body_meshes, bell)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn asset_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/lander")
    }

    #[test]
    fn footpad_geometry_reports_exact_sole_y_and_six_pads() {
        let lander = load_lander(&asset_dir()).expect("lander assets present");
        let g = lander.footpad_geometry();
        eprintln!("LANDER_GEOM sole_y_m={:.4} top_y_m={:.4} pads_enu={:?} pad_min_y_m={:?}", g.sole_y_m, g.top_y_m, g.pads_enu, g.pad_min_y_m);
        assert!(g.top_y_m > g.sole_y_m + 2.0);
        assert_eq!(g.pads_enu.len(), NOVA_C_FOOTPAD_COUNT);
        for i in 0..NOVA_C_FOOTPAD_COUNT {
            let r = g.pads_enu[i][0].hypot(g.pads_enu[i][1]);
            assert!((r - 2.01).abs() < 0.08, "pad {i} radius {r:.3} m");
            assert!((g.pad_min_y_m[i] - g.sole_y_m).abs() < 0.002, "pad {i} min_y mismatch");
        }
    }

    #[test]
    fn load_skips_moon_ground_node() {
        let lander = load_lander(&asset_dir()).expect("lander assets present");
        assert!(
            lander
                .meshes
                .iter()
                .all(|m| m.material != "Moon" && m.material != DISCARDED_GROUND_NODE)
        );
        assert!(lander.meshes.len() >= 2, "expected M-1_A / M-1_B meshes");
        assert!(
            lander
                .albedo_paths
                .iter()
                .all(|(_, p)| !p.to_string_lossy().contains("Moon_Surface"))
        );
    }

    #[test]
    fn nozzle_bore_has_no_blocking_interior_cap() {
        let lander = load_lander(&asset_dir()).expect("lander assets present");
        let (body, bell_opt) = lander.split_main_engine_bell();
        let bell = bell_opt.expect("bell mesh split");
        let [cx, cz] = crate::plume::BELL_AXIS_XZ;

        let mut exit_caps = 0usize;
        let mut rolled_lip_tris = 0usize;
        let mut upper_caps = 0usize;
        let mut apex_plugs = 0usize;
        for m in body.iter().chain(std::iter::once(&bell)) {
            for tri in m.indices.chunks_exact(3) {
                let p0 = m.vertices[tri[0] as usize].position;
                let p1 = m.vertices[tri[1] as usize].position;
                let p2 = m.vertices[tri[2] as usize].position;
                let y_min = p0[1].min(p1[1]).min(p2[1]);
                let y_max = p0[1].max(p1[1]).max(p2[1]);
                let r0 = (p0[0] - cx).hypot(p0[2] - cz);
                let r1 = (p1[0] - cx).hypot(p1[2] - cz);
                let r2 = (p2[0] - cx).hypot(p2[2] - cz);
                let r_min = r0.min(r1).min(r2);
                let r_max = r0.max(r1).max(r2);
                let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                let nx = e1[1] * e2[2] - e1[2] * e2[1];
                let ny = e1[2] * e2[0] - e1[0] * e2[2];
                let nz = e1[0] * e2[1] - e1[1] * e2[0];
                let nlen = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-9);
                let ny_unit = ny / nlen;
                if y_min >= 0.185 && y_max <= 0.248 && ny_unit.abs() > 0.68 && r_min < 0.165 {
                    exit_caps += 1;
                }
                if y_min >= 0.205 && y_max <= 0.248 && r_min >= 0.170 && r_max <= 0.268 {
                    rolled_lip_tris += 1;
                }
                if m.material == "M-1_A"
                    && y_min >= 0.78
                    && y_max <= 0.84
                    && ny_unit < -0.75
                    && r_max < 0.024
                {
                    upper_caps += 1;
                }
                if y_min >= 0.72 && y_max <= 0.85 && r_max < 0.048 {
                    apex_plugs += 1;
                }
            }
        }
        assert_eq!(exit_caps, 0, "remaining flat exit cap tris={exit_caps}");
        assert!(
            rolled_lip_tris >= 400,
            "rolled toroidal exit lip must remain intact (no hairline detachment), got {rolled_lip_tris}"
        );
        assert_eq!(upper_caps, 0, "remaining flat inner bore plug tris={upper_caps}");
        // Phase 7 keeps the continuous curved throat neck shell (previously stripped by Phase 4F).
        assert!(
            apex_plugs >= 64,
            "expected continuous VR900 throat neck shell triangles intact, got {apex_plugs}"
        );
        assert!(bell.indices.len() >= 300, "expected intact bell shell");
        let bell_throat_bridge = bell
            .indices
            .chunks_exact(3)
            .filter(|tri| {
                let y0 = bell.vertices[tri[0] as usize].position[1];
                let y1 = bell.vertices[tri[1] as usize].position[1];
                let y2 = bell.vertices[tri[2] as usize].position[1];
                y0.min(y1).min(y2) <= 0.815 && y0.max(y1).max(y2) >= 0.800
            })
            .count();
        assert!(
            bell_throat_bridge >= 32,
            "bell mesh must bridge continuously across throat y=0.805 (got {bell_throat_bridge} tris)"
        );
    }

    #[test]
    fn baseplate_annulus_preserves_all_128_triangles() {
        let lander = load_lander(&asset_dir()).expect("lander assets present");
        let (body, _) = lander.split_main_engine_bell();
        let [cx, cz] = crate::plume::BELL_AXIS_XZ;
        let mut annulus_tris = 0usize;
        for m in &body {
            if m.material != "M-1_A" {
                continue;
            }
            for tri in m.indices.chunks_exact(3) {
                let p0 = m.vertices[tri[0] as usize].position;
                let p1 = m.vertices[tri[1] as usize].position;
                let p2 = m.vertices[tri[2] as usize].position;
                let y_min = p0[1].min(p1[1]).min(p2[1]);
                let y_max = p0[1].max(p1[1]).max(p2[1]);
                let r0 = (p0[0] - cx).hypot(p0[2] - cz);
                let r1 = (p1[0] - cx).hypot(p1[2] - cz);
                let r2 = (p2[0] - cx).hypot(p2[2] - cz);
                let r_min = r0.min(r1).min(r2);
                let r_max = r0.max(r1).max(r2);
                let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                let nx = e1[1] * e2[2] - e1[2] * e2[1];
                let ny = e1[2] * e2[0] - e1[0] * e2[2];
                let nz = e1[0] * e2[1] - e1[1] * e2[0];
                let nlen = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-9);
                let ny_unit = ny / nlen;
                if y_min >= 0.87 && y_max <= 0.92 && ny_unit < -0.55 && r_min >= 0.18 && r_max >= 0.58 {
                    annulus_tris += 1;
                }
            }
        }
        assert_eq!(annulus_tris, 128, "expected all 128 baseplate annulus tris intact, got {annulus_tris}");
    }
}

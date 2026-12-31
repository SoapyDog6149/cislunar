//! Data-driven per-craft glTF loader, material resolver, engine-bell splitter,
//! real-mesh debris partitioner, and live kinematic rigging (`rigging.toml` <-> `actuators.toml`).

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use gltf::mesh::Mode;
use sim::craft::{
    CraftModelConfig, CraftPackage, CraftRiggingFile, EngineBellSplitRule, RigJointKind,
};

use crate::mesh::{CpuMesh, Vertex};

/// Default discarded flat ground node name (kept for compatibility; actual filtering comes from `model.toml`).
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

/// Fully resolved PBR material specification for one glTF material name.
#[derive(Clone, Debug)]
pub struct ResolvedCraftMaterial {
    pub name: String,
    pub albedo_path: Option<PathBuf>,
    pub metallic_path: Option<PathBuf>,
    pub roughness_path: Option<PathBuf>,
    pub normal_path: Option<PathBuf>,
    pub base_color_rgba: [u8; 4],
    pub metallic_factor: f32,
    pub roughness_factor: f32,
}

pub struct LanderCpu {
    pub meshes: Vec<CpuMesh>,
    /// glTF node name corresponding to each entry in `meshes`.
    pub mesh_nodes: Vec<String>,
    /// Base-color PNG paths resolved for textured materials.
    pub albedo_paths: Vec<(String, PathBuf)>,
    /// Complete data-driven PBR material specs from `model.toml` + glTF factors.
    pub materials: Vec<ResolvedCraftMaterial>,
    /// Primary material name for fallback bind-group lookup (never hardcoded to `"M-1_A"`).
    pub primary_material: String,
}

fn resolve_tex_path(
    rel: Option<&str>,
    model_dir: &Path,
    local_model_dir: Option<&Path>,
) -> Option<PathBuf> {
    let rel = rel?;
    if let Some(local) = local_model_dir {
        let p = local.join(rel);
        if p.is_file() {
            return Some(p);
        }
    }
    let p = model_dir.join(rel);
    if p.is_file() {
        Some(p)
    } else {
        None
    }
}

/// Load a craft's 3D model strictly from its self-contained `CraftPackage` (`model.toml` + `model/` or `base_model_dir`).
pub fn load_craft_model(pkg: &CraftPackage) -> Result<LanderCpu, LanderLoadError> {
    load_lander_with_config(
        &pkg.model_dir_abs,
        Some(&pkg.local_model_dir_abs),
        &pkg.model_config,
    )
}

/// Load `model.gltf` + `model.bin` from a directory using explicit `CraftModelConfig`.
pub fn load_lander_with_config(
    model_dir: &Path,
    local_model_dir: Option<&Path>,
    cfg: &CraftModelConfig,
) -> Result<LanderCpu, LanderLoadError> {
    let gltf_path = local_model_dir
        .map(|d| d.join(&cfg.model_file))
        .filter(|p| p.is_file())
        .unwrap_or_else(|| model_dir.join(&cfg.model_file));
    if !gltf_path.is_file() {
        return Err(LanderLoadError::Io(format!(
            "no {} under {model_dir:?}",
            cfg.model_file
        )));
    }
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
    let document = gltf.document;

    // Build optional root transform from model.toml (identity when default -> bit-identical parity).
    let is_identity_xform = cfg.scale == [1.0, 1.0, 1.0]
        && cfg.offset_m == [0.0, 0.0, 0.0]
        && cfg.rotation_euler_deg == [0.0, 0.0, 0.0]
        && !cfg.handedness_flip_x;
    let root_mat = if is_identity_xform {
        glam::Mat4::IDENTITY
    } else {
        let rx = cfg.rotation_euler_deg[0].to_radians();
        let ry = cfg.rotation_euler_deg[1].to_radians();
        let rz = cfg.rotation_euler_deg[2].to_radians();
        let rot = glam::Quat::from_euler(glam::EulerRot::XYZ, rx, ry, rz);
        let sx = if cfg.handedness_flip_x {
            -cfg.scale[0]
        } else {
            cfg.scale[0]
        };
        glam::Mat4::from_scale_rotation_translation(
            glam::Vec3::new(sx, cfg.scale[1], cfg.scale[2]),
            rot,
            glam::Vec3::from_array(cfg.offset_m),
        )
    };

    let mut meshes = Vec::new();
    let mut mesh_nodes = Vec::new();
    let mut albedo_paths: Vec<(String, PathBuf)> = Vec::new();
    let mut materials: Vec<ResolvedCraftMaterial> = Vec::new();

    #[allow(clippy::too_many_arguments)]
    fn visit_node(
        node: &gltf::Node,
        parent: glam::Mat4,
        buffers: &[gltf::buffer::Data],
        model_dir: &Path,
        local_model_dir: Option<&Path>,
        cfg: &CraftModelConfig,
        meshes: &mut Vec<CpuMesh>,
        mesh_nodes: &mut Vec<String>,
        albedo_paths: &mut Vec<(String, PathBuf)>,
        materials: &mut Vec<ResolvedCraftMaterial>,
    ) -> Result<(), LanderLoadError> {
        let name = node.name().unwrap_or("");
        if cfg.discard_nodes.iter().any(|d| d == name) {
            return Ok(());
        }
        let local = glam::Mat4::from_cols_array_2d(&node.transform().matrix());
        let world = parent * local;
        let normal_mat = glam::Mat3::from_mat4(world).inverse().transpose();

        if let Some(mesh) = node.mesh() {
            for primitive in mesh.primitives() {
                if primitive.mode() != Mode::Triangles {
                    return Err(LanderLoadError::Unsupported(format!(
                        "primitive mode {:?} on node {name}",
                        primitive.mode()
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

                let gltf_mat = primitive.material();
                let material_name = gltf_mat.name().unwrap_or("craft_default").to_string();
                if cfg
                    .discard_materials
                    .iter()
                    .any(|m| m.eq_ignore_ascii_case(&material_name))
                {
                    continue;
                }

                let uv_flip = cfg
                    .decal_uv_flips
                    .iter()
                    .find(|f| f.material == material_name);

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
                    let mut uv = uvs.get(i).copied().unwrap_or([0.0, 0.0]);
                    if let Some(f) = uv_flip {
                        if f.flip_u {
                            uv[0] = 1.0 - uv[0];
                        }
                        if f.flip_v {
                            uv[1] = 1.0 - uv[1];
                        }
                    }
                    vertices.push(Vertex {
                        position: p.to_array(),
                        normal: n.to_array(),
                        uv,
                    });
                }

                if !materials.iter().any(|m| m.name == material_name) {
                    let ov = cfg.materials.iter().find(|m| m.name == material_name);
                    let pbr = gltf_mat.pbr_metallic_roughness();
                    let bcf = pbr.base_color_factor();
                    let gltf_rgba = [
                        (bcf[0].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (bcf[1].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (bcf[2].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (bcf[3].clamp(0.0, 1.0) * 255.0).round() as u8,
                    ];
                    let albedo_path = resolve_tex_path(
                        ov.and_then(|o| o.albedo_texture.as_deref()),
                        model_dir,
                        local_model_dir,
                    );
                    let metallic_path = resolve_tex_path(
                        ov.and_then(|o| o.metallic_texture.as_deref()),
                        model_dir,
                        local_model_dir,
                    );
                    let roughness_path = resolve_tex_path(
                        ov.and_then(|o| o.roughness_texture.as_deref()),
                        model_dir,
                        local_model_dir,
                    );
                    let normal_path = resolve_tex_path(
                        ov.and_then(|o| o.normal_texture.as_deref()),
                        model_dir,
                        local_model_dir,
                    );
                    if let Some(ref ap) = albedo_path {
                        if !albedo_paths.iter().any(|(m, _)| m == &material_name) {
                            albedo_paths.push((material_name.clone(), ap.clone()));
                        }
                    }
                    materials.push(ResolvedCraftMaterial {
                        name: material_name.clone(),
                        albedo_path,
                        metallic_path,
                        roughness_path,
                        normal_path,
                        base_color_rgba: ov.and_then(|o| o.base_color_rgba).unwrap_or(gltf_rgba),
                        metallic_factor: ov
                            .and_then(|o| o.metallic_factor)
                            .unwrap_or(pbr.metallic_factor()),
                        roughness_factor: ov
                            .and_then(|o| o.roughness_factor)
                            .unwrap_or(pbr.roughness_factor()),
                    });
                }

                meshes.push(CpuMesh {
                    vertices,
                    indices,
                    material: material_name,
                });
                mesh_nodes.push(name.to_owned());
            }
        }
        for child in node.children() {
            visit_node(
                &child,
                world,
                buffers,
                model_dir,
                local_model_dir,
                cfg,
                meshes,
                mesh_nodes,
                albedo_paths,
                materials,
            )?;
        }
        Ok(())
    }

    if let Some(scene) = document.default_scene().or_else(|| document.scenes().next()) {
        for node in scene.nodes() {
            visit_node(
                &node,
                root_mat,
                &buffers,
                model_dir,
                local_model_dir,
                cfg,
                &mut meshes,
                &mut mesh_nodes,
                &mut albedo_paths,
                &mut materials,
            )?;
        }
    } else {
        for node in document.nodes() {
            visit_node(
                &node,
                root_mat,
                &buffers,
                model_dir,
                local_model_dir,
                cfg,
                &mut meshes,
                &mut mesh_nodes,
                &mut albedo_paths,
                &mut materials,
            )?;
        }
    }

    if meshes.is_empty() {
        return Err(LanderLoadError::Gltf(format!(
            "no craft meshes loaded from {path:?}"
        )));
    }

    let primary_material = materials
        .first()
        .map(|m| m.name.clone())
        .unwrap_or_else(|| "fallback".to_owned());

    Ok(LanderCpu {
        meshes,
        mesh_nodes,
        albedo_paths,
        materials,
        primary_material,
    })
}

/// Convenience loader for a model directory (reads sibling `../model.toml` if present).
pub fn load_lander(asset_dir: &Path) -> Result<LanderCpu, LanderLoadError> {
    let sibling_cfg = asset_dir.parent().map(|p| p.join("model.toml"));
    let cfg = sibling_cfg
        .as_ref()
        .filter(|p| p.is_file())
        .and_then(|p| CraftModelConfig::load_from_file(p).ok())
        .unwrap_or_else(|| {
            let mut c = CraftModelConfig::default();
            c.discard_nodes.push(DISCARDED_GROUND_NODE.to_owned());
            c.discard_materials.push("Moon".to_owned());
            c
        });
    load_lander_with_config(asset_dir, None, &cfg)
}

pub const NOVA_C_FOOTPAD_COUNT: usize = 6;

#[derive(Clone, Copy, Debug)]
pub struct LanderFootpadGeometry {
    pub sole_y_m: f64,
    pub top_y_m: f64,
    pub pads_enu: [[f64; 2]; NOVA_C_FOOTPAD_COUNT],
    pub pad_min_y_m: [f64; NOVA_C_FOOTPAD_COUNT],
}

impl LanderCpu {
    pub fn y_bounds(&self) -> (f32, f32) {
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for m in &self.meshes {
            for v in &m.vertices {
                min_y = min_y.min(v.position[1]);
                max_y = max_y.max(v.position[1]);
            }
        }
        (min_y, max_y)
    }

    pub fn footpad_geometry(&self) -> LanderFootpadGeometry {
        let (min_yf, max_yf) = self.y_bounds();
        let min_y = min_yf as f64;
        let max_y = max_yf as f64;
        let pad_band = min_y + 0.06;
        let mut clusters: Vec<(f64, f64, f64, u32)> = Vec::new();
        for m in &self.meshes {
            for v in &m.vertices {
                if (v.position[1] as f64) <= pad_band {
                    let e = v.position[0] as f64;
                    let n = -(v.position[2] as f64);
                    let r = e.hypot(n);
                    if r < 0.75 {
                        continue;
                    }
                    let mut best = None;
                    for (ci, &(se, sn, _, cnt)) in clusters.iter().enumerate() {
                        let ce = se / cnt as f64;
                        let cn = sn / cnt as f64;
                        if (e - ce).hypot(n - cn) < 0.45 {
                            best = Some(ci);
                            break;
                        }
                    }
                    if let Some(ci) = best {
                        clusters[ci].0 += e;
                        clusters[ci].1 += n;
                        clusters[ci].2 = clusters[ci].2.min(v.position[1] as f64);
                        clusters[ci].3 += 1;
                    } else {
                        clusters.push((e, n, v.position[1] as f64, 1));
                    }
                }
            }
        }
        clusters.sort_by(|a, b| {
            let aa = (a.1 / a.3 as f64)
                .atan2(a.0 / a.3 as f64)
                .rem_euclid(std::f64::consts::TAU);
            let bb = (b.1 / b.3 as f64)
                .atan2(b.0 / b.3 as f64)
                .rem_euclid(std::f64::consts::TAU);
            aa.total_cmp(&bb)
        });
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

    /// Data-driven engine-bell split honoring `model.toml` `[engine_bell_split]`.
    /// Supports `"node_name"`, `"radial_region"`, and `"none"` with zero hardcoded craft strings.
    pub fn split_engine_bell_with_rule(
        &self,
        rule: Option<&EngineBellSplitRule>,
    ) -> (Vec<CpuMesh>, Vec<String>, Option<CpuMesh>) {
        let Some(rule) = rule else {
            return (self.meshes.clone(), self.mesh_nodes.clone(), None);
        };
        match rule.mode.as_str() {
            "none" | "" => (self.meshes.clone(), self.mesh_nodes.clone(), None),
            "node_name" => {
                let mut body_meshes = Vec::with_capacity(self.meshes.len());
                let mut body_nodes = Vec::with_capacity(self.meshes.len());
                let mut bell_verts = Vec::new();
                let mut bell_indices = Vec::new();
                let mut bell_mat = if !rule.material.is_empty() {
                    rule.material.clone()
                } else {
                    self.primary_material.clone()
                };
                for (mi, m) in self.meshes.iter().enumerate() {
                    let node_name = self.mesh_nodes.get(mi).map(|s| s.as_str()).unwrap_or("");
                    if rule.node_names.iter().any(|n| n == node_name) {
                        bell_mat = m.material.clone();
                        let base = bell_verts.len() as u32;
                        bell_verts.extend_from_slice(&m.vertices);
                        bell_indices.extend(m.indices.iter().map(|&ix| ix + base));
                    } else {
                        body_meshes.push(m.clone());
                        body_nodes.push(node_name.to_owned());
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
                (body_meshes, body_nodes, bell)
            }
            "radial_region" => {
                let [cx, cz] = rule.axis_xz;
                let y_min_cut = rule.y_min;
                let y_max_bell = rule.y_max_bell;
                let r_bell = rule.r_bell;
                let y_max_throat = rule.y_max_throat;
                let r_throat = rule.r_throat;
                let is_bell_vert = |p: [f32; 3]| -> bool {
                    let r = (p[0] - cx).hypot(p[2] - cz);
                    p[1] >= y_min_cut
                        && ((p[1] <= y_max_bell && r < r_bell)
                            || (p[1] <= y_max_throat && r < r_throat))
                };
                let mut body_meshes = Vec::with_capacity(self.meshes.len());
                let mut body_nodes = Vec::with_capacity(self.meshes.len());
                let mut bell_verts: Vec<Vertex> = Vec::new();
                let mut bell_indices: Vec<u32> = Vec::new();
                let mut bell_mat = if !rule.material.is_empty() {
                    rule.material.clone()
                } else {
                    self.primary_material.clone()
                };

                for (mi, m) in self.meshes.iter().enumerate() {
                    let node_name = self.mesh_nodes.get(mi).map(|s| s.as_str()).unwrap_or("");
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

                        if y_min >= y_min_cut && y_max <= y_min_cut + 0.063 && flat_y && r_max < 0.170 {
                            stripped_any = true;
                            continue;
                        }

                        let b0 = is_bell_vert(p0);
                        let b1 = is_bell_vert(p1);
                        let b2 = is_bell_vert(p2);
                        if b0 && b1 && b2 {
                            any_bell = true;
                            bell_mat = m.material.clone();
                            if y_max <= y_min_cut + 0.063 && flat_y && r_min < 0.165 {
                                stripped_any = true;
                                continue;
                            }
                            let mid_x = (p0[0] + p1[0] + p2[0]) / 3.0 - cx;
                            let mid_z = (p0[2] + p1[2] + p2[2]) / 3.0 - cz;
                            let mid_r = mid_x.hypot(mid_z).max(1e-6);
                            let mid_y = (p0[1] + p1[1] + p2[1]) / 3.0;
                            let fn_rad = ((nx * mid_x + nz * mid_z) / (nlen * mid_r)).clamp(-1.0, 1.0);
                            let is_inner_liner = mid_y >= 0.24 && mid_y <= 0.78 && mid_r < rule.exit_radius_m && fn_rad < -0.25;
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
                            // Trim jagged sawtooth skirt triangles hanging into the circular gimbal collar cutout.
                            let tri_mid_y = (p0[1] + p1[1] + p2[1]) / 3.0;
                            let tri_mid_r = ((p0[0] + p1[0] + p2[0]) / 3.0 - cx)
                                .hypot((p0[2] + p1[2] + p2[2]) / 3.0 - cz);
                            if rule.procedural_collar
                                && (b0 || b1 || b2
                                    || (tri_mid_y >= y_min_cut - 0.04
                                        && tri_mid_y <= 0.92
                                        && tri_mid_r < 0.36))
                            {
                                stripped_any = true;
                                continue;
                            }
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
                        body_nodes.push(node_name.to_owned());
                    } else if !body_i.is_empty() {
                        body_meshes.push(CpuMesh {
                            vertices: body_v,
                            indices: body_i,
                            material: m.material.clone(),
                        });
                        body_nodes.push(node_name.to_owned());
                    }
                }
                let bell = if bell_indices.is_empty() {
                    None
                } else if rule.procedural_collar {
                    // Replace coarse blocky glTF bell with high-res smooth double-walled VR900 bell
                    // (inner liner + finite exit lip + clean circumferential/axial UVs).
                    // Match exact original glTF VR900 bell envelope: exit_y=0.211 m, throat_y=0.805 m,
                    // r_throat=0.063 m, r_exit=rule.exit_radius_m (0.208 m), length=0.594 m.
                    Some(crate::plume::procedural_vr900_bell_mesh(
                        rule.axis_xz,
                        0.211,
                        rule.y_max_bell.min(0.805),
                        rule.exit_radius_m,
                        0.063,
                        &bell_mat,
                        rule.manufacturing_finish != "spun_welded",
                    ))
                } else {
                    Some(CpuMesh {
                        vertices: bell_verts,
                        indices: bell_indices,
                        material: bell_mat,
                    })
                };
                (body_meshes, body_nodes, bell)
            }
            _ => (self.meshes.clone(), self.mesh_nodes.clone(), None),
        }
    }

    /// Compatibility wrapper using default radial_region rule when called directly without `model.toml`.
    pub fn split_main_engine_bell(&self) -> (Vec<CpuMesh>, Option<CpuMesh>) {
        let default_rule = EngineBellSplitRule {
            mode: "radial_region".to_owned(),
            node_names: Vec::new(),
            material: self.primary_material.clone(),
            axis_xz: crate::plume::BELL_AXIS_XZ,
            pivot_model: crate::plume::BELL_PIVOT_MODEL,
            exit_center_model: crate::plume::BELL_CENTER,
            exit_radius_m: 0.208,
            plume_length_m: 0.54,
            y_min: 0.185,
            y_max_bell: 0.805,
            r_bell: 0.268,
            y_max_throat: 1.090,
            r_throat: 0.088,
            procedural_collar: true,
            procedural_tvc_struts: true,
            manufacturing_finish: "dmls".to_owned(),
        };
        let (body, _, bell) = self.split_engine_bell_with_rule(Some(&default_rule));
        (body, bell)
    }

    /// Partition 100% of the craft's real `model.gltf` triangles into structural debris fragments
    /// matching `crafts/<id>/model.toml` (or `craft.toml`) `[[debris_groups]]`.
    pub fn partition_debris_meshes_with_rule(
        &self,
        groups: &[sim::craft::DebrisGroupDef],
        body_origin_y_m: f64,
        bell_rule: Option<&EngineBellSplitRule>,
    ) -> Vec<DebrisMeshGroup> {
        let owned_fallback;
        let active_groups = if groups.is_empty() {
            owned_fallback = sim::crash::default_nova_c_debris_groups();
            owned_fallback.as_slice()
        } else {
            groups
        };
        let n_groups = active_groups.len();
        if n_groups == 0 {
            return Vec::new();
        }

        let (body_meshes, body_nodes, bell_opt) = self.split_engine_bell_with_rule(bell_rule);
        let bell_group_idx = active_groups
            .iter()
            .position(|g| g.kind == "engine_bell" || g.id == "vr900_bell");

        let centers_model: Vec<[f32; 3]> = active_groups
            .iter()
            .map(|g| {
                let m = sim::craft::body_to_model_point(g.center_body_m, body_origin_y_m);
                [m[0] as f32, m[1] as f32, m[2] as f32]
            })
            .collect();

        let mut prio_order: Vec<usize> = (0..n_groups).collect();
        prio_order.sort_by_key(|&gi| match active_groups[gi].kind.as_str() {
            "engine_bell" => 0u8,
            "rcs_pod" => 1,
            "hga_dish" => 2,
            "solar_panel" => 3,
            "leg" => 4,
            "bus_panel" => 5,
            "tank_shell" => 6,
            _ => 7,
        });

        let mut per_group: Vec<std::collections::BTreeMap<String, (Vec<Vertex>, Vec<u32>)>> =
            vec![std::collections::BTreeMap::new(); n_groups];

        let push_tri = |map: &mut std::collections::BTreeMap<String, (Vec<Vertex>, Vec<u32>)>,
                        mat: &str,
                        v0: Vertex,
                        v1: Vertex,
                        v2: Vertex| {
            let entry = map
                .entry(mat.to_owned())
                .or_insert_with(|| (Vec::new(), Vec::new()));
            let base = entry.0.len() as u32;
            entry.0.push(v0);
            entry.0.push(v1);
            entry.0.push(v2);
            entry.1.extend_from_slice(&[base, base + 1, base + 2]);
        };

        if let (Some(bi), Some(bell)) = (bell_group_idx, bell_opt.as_ref()) {
            for tri in bell.indices.chunks_exact(3) {
                let v0 = bell.vertices[tri[0] as usize];
                let v1 = bell.vertices[tri[1] as usize];
                let v2 = bell.vertices[tri[2] as usize];
                push_tri(&mut per_group[bi], &bell.material, v0, v1, v2);
            }
        }

        for (mi, mesh) in body_meshes.iter().enumerate() {
            let node_name = body_nodes.get(mi).map(|s| s.as_str()).unwrap_or("");
            // Direct gltf_node match takes precedence for multi-node craft models.
            let exact_node_group = if !node_name.is_empty() {
                active_groups
                    .iter()
                    .position(|g| g.gltf_node == node_name && Some(0) != Some(usize::MAX))
            } else {
                None
            };
            for tri in mesh.indices.chunks_exact(3) {
                let v0 = mesh.vertices[tri[0] as usize];
                let v1 = mesh.vertices[tri[1] as usize];
                let v2 = mesh.vertices[tri[2] as usize];
                let c = [
                    (v0.position[0] + v1.position[0] + v2.position[0]) / 3.0,
                    (v0.position[1] + v1.position[1] + v2.position[1]) / 3.0,
                    (v0.position[2] + v1.position[2] + v2.position[2]) / 3.0,
                ];
                let mut chosen = exact_node_group;
                if chosen.is_none() {
                    for &gi in &prio_order {
                        if Some(gi) == bell_group_idx && bell_opt.is_some() {
                            continue;
                        }
                        if let Some(b) = active_groups[gi].model_bounds {
                            if c[0] >= b[0] as f32
                                && c[0] <= b[3] as f32
                                && c[1] >= b[1] as f32
                                && c[1] <= b[4] as f32
                                && c[2] >= b[2] as f32
                                && c[2] <= b[5] as f32
                            {
                                chosen = Some(gi);
                                break;
                            }
                        }
                    }
                }
                let gi = chosen.unwrap_or_else(|| {
                    let mut best_i = 0usize;
                    let mut best_d2 = f32::INFINITY;
                    for (i, cm) in centers_model.iter().enumerate() {
                        if Some(i) == bell_group_idx && bell_opt.is_some() {
                            continue;
                        }
                        let dx = c[0] - cm[0];
                        let dy = c[1] - cm[1];
                        let dz = c[2] - cm[2];
                        let d2 = dx * dx + dy * dy + dz * dz;
                        if d2 < best_d2 {
                            best_d2 = d2;
                            best_i = i;
                        }
                    }
                    best_i
                });
                push_tri(&mut per_group[gi], &mesh.material, v0, v1, v2);
            }
        }

        let mut out = Vec::with_capacity(n_groups);
        for (gi, map) in per_group.into_iter().enumerate() {
            let grp = &active_groups[gi];
            let mut bmin = [f64::INFINITY; 3];
            let mut bmax = [f64::NEG_INFINITY; 3];
            let mut total_tris = 0usize;
            for (verts, idxs) in map.values() {
                total_tris += idxs.len() / 3;
                for v in verts {
                    let pb = sim::craft::model_to_body_point(
                        [v.position[0] as f64, v.position[1] as f64, v.position[2] as f64],
                        body_origin_y_m,
                    );
                    for k in 0..3 {
                        bmin[k] = bmin[k].min(pb[k]);
                        bmax[k] = bmax[k].max(pb[k]);
                    }
                }
            }
            let (centroid_body_m, half_extents_m) = if total_tris > 0 && bmin[0].is_finite() {
                let c = [
                    0.5 * (bmin[0] + bmax[0]),
                    0.5 * (bmin[1] + bmax[1]),
                    0.5 * (bmin[2] + bmax[2]),
                ];
                let h = [
                    (0.5 * (bmax[0] - bmin[0])).max(0.04),
                    (0.5 * (bmax[1] - bmin[1])).max(0.04),
                    (0.5 * (bmax[2] - bmin[2])).max(0.04),
                ];
                (c, h)
            } else {
                (grp.center_body_m, grp.half_extents_m)
            };

            let mut sub_meshes = Vec::with_capacity(map.len());
            for (mat, (verts, idxs)) in map {
                if idxs.is_empty() {
                    continue;
                }
                let local_verts = verts
                    .into_iter()
                    .map(|v| {
                        let pb = sim::craft::model_to_body_point(
                            [v.position[0] as f64, v.position[1] as f64, v.position[2] as f64],
                            body_origin_y_m,
                        );
                        let nb = sim::craft::model_to_body_dir([
                            v.normal[0] as f64,
                            v.normal[1] as f64,
                            v.normal[2] as f64,
                        ]);
                        Vertex {
                            position: [
                                (pb[0] - centroid_body_m[0]) as f32,
                                (pb[1] - centroid_body_m[1]) as f32,
                                (pb[2] - centroid_body_m[2]) as f32,
                            ],
                            normal: [nb[0] as f32, nb[1] as f32, nb[2] as f32],
                            uv: v.uv,
                        }
                    })
                    .collect();
                sub_meshes.push(CpuMesh {
                    vertices: local_verts,
                    indices: idxs,
                    material: mat,
                });
            }

            out.push(DebrisMeshGroup {
                id: grp.id.clone(),
                gltf_node: grp.gltf_node.clone(),
                centroid_body_m,
                half_extents_m,
                triangle_count: total_tris,
                sub_meshes,
            });
        }
        out
    }

    pub fn partition_debris_meshes(
        &self,
        groups: &[sim::craft::DebrisGroupDef],
        body_origin_y_m: f64,
    ) -> Vec<DebrisMeshGroup> {
        let default_rule = EngineBellSplitRule {
            mode: "radial_region".to_owned(),
            node_names: Vec::new(),
            material: self.primary_material.clone(),
            axis_xz: crate::plume::BELL_AXIS_XZ,
            pivot_model: crate::plume::BELL_PIVOT_MODEL,
            exit_center_model: crate::plume::BELL_CENTER,
            exit_radius_m: 0.208,
            plume_length_m: 0.54,
            y_min: 0.185,
            y_max_bell: 0.805,
            r_bell: 0.268,
            y_max_throat: 1.090,
            r_throat: 0.088,
            procedural_collar: true,
            procedural_tvc_struts: true,
            manufacturing_finish: "dmls".to_owned(),
        };
        self.partition_debris_meshes_with_rule(groups, body_origin_y_m, Some(&default_rule))
    }
}

/// Evaluate live `rigging.toml` kinematic joint transforms and apply them to body & engine-bell meshes.
/// Returns transformed copies when any joint is non-zero; returns untouched clones when all are zero.
pub fn apply_rigging_pose(
    body_meshes: &[CpuMesh],
    body_nodes: &[String],
    bell_mesh: Option<&CpuMesh>,
    bell_node_names: &[String],
    rigging: &CraftRiggingFile,
    joint_values: &[(String, f32)],
    leg_compression_m: &[f32; 6],
) -> (Vec<CpuMesh>, Option<CpuMesh>) {
    if rigging.joints.is_empty() {
        return (body_meshes.to_vec(), bell_mesh.cloned());
    }

    let val_map: HashMap<&str, f32> = joint_values.iter().map(|(k, v)| (k.as_str(), *v)).collect();
    let any_active = rigging.joints.iter().any(|j| {
        let v = val_map
            .get(j.id.as_str())
            .copied()
            .or_else(|| j.leg_index.and_then(|li| leg_compression_m.get(li).copied()))
            .unwrap_or(j.home_value);
        v.abs() > 1e-6
    });
    if !any_active {
        return (body_meshes.to_vec(), bell_mesh.cloned());
    }

    // Build per-joint local Mat4 (rotation around pivot or translation along axis).
    let mut local_mats: HashMap<&str, glam::Mat4> = HashMap::with_capacity(rigging.joints.len());
    for j in &rigging.joints {
        let raw_v = val_map
            .get(j.id.as_str())
            .copied()
            .or_else(|| j.leg_index.and_then(|li| leg_compression_m.get(li).copied()))
            .unwrap_or(j.home_value);
        let v = raw_v.clamp(j.min_limit.min(j.max_limit), j.min_limit.max(j.max_limit));
        let axis = glam::Vec3::from_array(j.axis).normalize_or_zero();
        let pivot = glam::Vec3::from_array(j.pivot_model);
        let mat = if v.abs() <= 1e-6 || axis.length_squared() < 1e-8 {
            glam::Mat4::IDENTITY
        } else {
            match j.kind {
                RigJointKind::Revolute | RigJointKind::Gimbal2Axis => {
                    glam::Mat4::from_translation(pivot)
                        * glam::Mat4::from_axis_angle(axis, v)
                        * glam::Mat4::from_translation(-pivot)
                }
                RigJointKind::Prismatic | RigJointKind::TelescopingLeg => {
                    glam::Mat4::from_translation(axis * v)
                }
                RigJointKind::DebrisDetach => glam::Mat4::IDENTITY,
            }
        };
        local_mats.insert(j.id.as_str(), mat);
    }

    // Compose parent -> child transforms in kinematic tree order.
    let mut world_mats: HashMap<&str, glam::Mat4> = HashMap::with_capacity(rigging.joints.len());
    for j in &rigging.joints {
        let mut chain = Vec::new();
        let mut cur: Option<&str> = Some(j.id.as_str());
        let mut depth = 0;
        while let Some(cid) = cur {
            if depth > 16 {
                break;
            }
            chain.push(cid);
            cur = rigging
                .find_joint(cid)
                .and_then(|jd| jd.parent_joint.as_deref());
            depth += 1;
        }
        let mut m = glam::Mat4::IDENTITY;
        for cid in chain.into_iter().rev() {
            if let Some(&lm) = local_mats.get(cid) {
                m = m * lm;
            }
        }
        world_mats.insert(j.id.as_str(), m);
    }

    // Leaf joints (joints that are not referenced as parent_joint of another joint targeting the same node)
    // carry the full composed parent*child transform.
    let mut is_parent: std::collections::HashSet<&str> = std::collections::HashSet::new();
    for j in &rigging.joints {
        if let Some(ref p) = j.parent_joint {
            is_parent.insert(p.as_str());
        }
    }

    // Merged-CAD crush cores (telescoping legs with region_bounds, e.g. Nova-C): the footpads stay
    // locked to the surface and the bus + skirt + bell settle DOWN by the mean leg compression.
    // (Separate leg-node crafts such as apollo_lm_block2 keep the legacy +axis strut translation.)
    let mut crush_regions: Vec<([f32; 6], f32)> = Vec::new();
    for j in &rigging.joints {
        if j.kind != RigJointKind::TelescopingLeg {
            continue;
        }
        let Some(b) = j.region_bounds else { continue };
        let raw_v = val_map
            .get(j.id.as_str())
            .copied()
            .or_else(|| j.leg_index.and_then(|li| leg_compression_m.get(li).copied()))
            .unwrap_or(j.home_value);
        let v = raw_v.clamp(j.min_limit.min(j.max_limit), j.min_limit.max(j.max_limit));
        crush_regions.push((b, v.max(0.0)));
    }
    let body_drop_m = if crush_regions.is_empty() {
        0.0
    } else {
        crush_regions.iter().map(|(_, v)| *v).sum::<f32>() / crush_regions.len() as f32
    };
    let inside = |p: [f32; 3], b: &[f32; 6]| {
        p[0] >= b[0] && p[0] <= b[3] && p[1] >= b[1] && p[1] <= b[4] && p[2] >= b[2] && p[2] <= b[5]
    };

    // Transform body meshes
    let mut out_body = body_meshes.to_vec();
    for (mi, mesh) in out_body.iter_mut().enumerate() {
        let node_name = body_nodes.get(mi).map(|s| s.as_str()).unwrap_or("");
        for j in &rigging.joints {
            if is_parent.contains(j.id.as_str()) {
                continue;
            }
            if !j.gltf_nodes.iter().any(|n| n == node_name) {
                continue;
            }
            let mat = world_mats.get(j.id.as_str()).copied().unwrap_or(glam::Mat4::IDENTITY);
            if mat == glam::Mat4::IDENTITY {
                continue;
            }
            let nmat = glam::Mat3::from_mat4(mat);
            for v in &mut mesh.vertices {
                if let Some(b) = j.region_bounds {
                    let p = v.position;
                    if !(p[0] >= b[0]
                        && p[0] <= b[3]
                        && p[1] >= b[1]
                        && p[1] <= b[4]
                        && p[2] >= b[2]
                        && p[2] <= b[5])
                    {
                        continue;
                    }
                    // Merged-CAD crush core: handled after the joint loop (feet fixed, body settles down).
                    if j.kind == RigJointKind::TelescopingLeg {
                        continue;
                    }
                }
                let tp = mat.transform_point3(glam::Vec3::from_array(v.position));
                let tn = (nmat * glam::Vec3::from_array(v.normal)).normalize_or_zero();
                v.position = tp.to_array();
                if tn.length_squared() > 1e-6 {
                    v.normal = tn.to_array();
                }
            }
        }
    }

    if body_drop_m > 1e-6 {
        for mesh in out_body.iter_mut() {
            for v in &mut mesh.vertices {
                let p = v.position;
                // Leg region: fixed at the foot (bottom), follows the bus at the top mount.
                let leg = crush_regions.iter().find(|(b, _)| inside(p, b));
                let dy = match leg {
                    Some((b, comp)) => {
                        let span = (b[4] - b[1]).max(0.1);
                        let u = ((p[1] - b[1]) / span).clamp(0.0, 1.0);
                        -comp * u * u * (3.0 - 2.0 * u)
                    }
                    None => -body_drop_m,
                };
                v.position[1] = p[1] + dy;
            }
        }
    }

    // Transform bell mesh if targeted by "__engine_bell__" or matching bell_node_names
    let out_bell = bell_mesh.map(|bm| {
        let mut out = bm.clone();
        for j in &rigging.joints {
            if is_parent.contains(j.id.as_str()) {
                continue;
            }
            let hits_bell = j.gltf_nodes.iter().any(|n| {
                n == "__engine_bell__" || bell_node_names.iter().any(|bn| bn == n)
            });
            if !hits_bell {
                continue;
            }
            let mat = world_mats.get(j.id.as_str()).copied().unwrap_or(glam::Mat4::IDENTITY);
            if mat == glam::Mat4::IDENTITY {
                continue;
            }
            let nmat = glam::Mat3::from_mat4(mat);
            for v in &mut out.vertices {
                let tp = mat.transform_point3(glam::Vec3::from_array(v.position));
                let tn = (nmat * glam::Vec3::from_array(v.normal)).normalize_or_zero();
                v.position = tp.to_array();
                if tn.length_squared() > 1e-6 {
                    v.normal = tn.to_array();
                }
            }
        }
        out
    });
    let out_bell = if body_drop_m > 1e-6 {
        out_bell.map(|mut bm| {
            for v in &mut bm.vertices {
                v.position[1] -= body_drop_m;
            }
            bm
        })
    } else {
        out_bell
    };

    (out_body, out_bell)
}

/// Real `model.gltf` sub-mesh collection for one breakable structural debris fragment,
/// stored in fragment-local centered body coordinates with original UVs and PBR materials.
#[derive(Clone)]
pub struct DebrisMeshGroup {
    pub id: String,
    pub gltf_node: String,
    pub centroid_body_m: [f64; 3],
    pub half_extents_m: [f64; 3],
    pub triangle_count: usize,
    pub sub_meshes: Vec<CpuMesh>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn crafts_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../crafts")
    }

    fn nova_c_model_dir() -> PathBuf {
        crafts_root().join("nova_c/model")
    }

    #[test]
    fn footpad_geometry_reports_exact_sole_y_and_six_pads() {
        let lander = load_lander(&nova_c_model_dir()).expect("nova_c model assets present");
        let g = lander.footpad_geometry();
        assert!(g.top_y_m > g.sole_y_m + 2.0);
        assert_eq!(g.pads_enu.len(), NOVA_C_FOOTPAD_COUNT);
        for i in 0..NOVA_C_FOOTPAD_COUNT {
            let r = g.pads_enu[i][0].hypot(g.pads_enu[i][1]);
            assert!(r > 1.0 && r < 2.6, "pad {i} radius={r}");
        }
    }

    #[test]
    fn nova_c_albedo_textures_load_from_model_toml() {
        let pkg = CraftPackage::load_from_dir(&crafts_root().join("nova_c")).expect("nova_c pkg");
        let lander = load_craft_model(&pkg).expect("nova_c model");
        assert!(lander.meshes.len() >= 2);
        assert!(lander.albedo_paths.len() >= 2, "expected textured materials from model.toml");
    }

    #[test]
    fn split_main_engine_bell_extracts_continuous_bell_via_model_toml() {
        let pkg = CraftPackage::load_from_dir(&crafts_root().join("nova_c")).expect("nova_c pkg");
        let lander = load_craft_model(&pkg).expect("nova_c model");
        let (body, _, bell_opt) =
            lander.split_engine_bell_with_rule(pkg.model_config.engine_bell_split.as_ref());
        assert!(!body.is_empty());
        let bell = bell_opt.expect("bell extracted");
        assert!(bell.indices.len() > 600, "bell tris = {}", bell.indices.len() / 3);
    }

    #[test]
    fn partition_debris_meshes_covers_all_real_triangles() {
        let pkg = CraftPackage::load_from_dir(&crafts_root().join("nova_c")).expect("nova_c pkg");
        let lander = load_craft_model(&pkg).expect("nova_c model");
        assert_eq!(pkg.manifest.debris_groups.len(), 20);
        let (body, _, bell) =
            lander.split_engine_bell_with_rule(pkg.model_config.engine_bell_split.as_ref());
        let intact_tris: usize = body.iter().map(|m| m.indices.len() / 3).sum::<usize>()
            + bell.as_ref().map(|m| m.indices.len() / 3).unwrap_or(0);
        let groups = lander.partition_debris_meshes_with_rule(
            &pkg.manifest.debris_groups,
            pkg.manifest.body_origin_y_m,
            pkg.model_config.engine_bell_split.as_ref(),
        );
        let part_tris: usize = groups.iter().map(|g| g.triangle_count).sum();
        assert_eq!(part_tris, intact_tris, "100% of model.gltf triangles must be partitioned");
    }

    #[test]
    fn stage1_self_contained_craft_packages_and_zero_hardcode() {
        // 1. Confirm assets/lander/ is completely gone
        let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        assert!(
            !repo_root.join("assets/lander").exists(),
            "assets/lander/ must be removed"
        );

        // 2. Load all 4 shipped crafts and verify distinct self-contained models + base_model_dir inheritance
        let nova = CraftPackage::load_from_dir(&crafts_root().join("nova_c")).expect("nova_c");
        assert!(nova.manifest.display_name.contains("Nova-C"));
        assert!(!nova.manifest.display_name.contains("IM-3"), "display_name must not contain IM-3");
        let nova_cpu = load_craft_model(&nova).expect("load nova_c");
        assert!(!nova_cpu.meshes.is_empty());

        let yocto = CraftPackage::load_from_dir(&crafts_root().join("nova_c_yocto")).expect("nova_c_yocto");
        assert_eq!(yocto.model_config.base_model_dir.as_deref(), Some("../nova_c/model"));
        assert!(!yocto.dir.join("model/model.bin").exists(), "lean variant must not duplicate 5MB model.bin");
        let yocto_cpu = load_craft_model(&yocto).expect("load nova_c_yocto via base_model_dir");
        assert_eq!(yocto_cpu.meshes.len(), nova_cpu.meshes.len());

        let lm = CraftPackage::load_from_dir(&crafts_root().join("apollo_lm_block2")).expect("apollo_lm_block2");
        let lm_cpu = load_craft_model(&lm).expect("load apollo_lm_block2");
        assert!(lm_cpu.mesh_nodes.iter().any(|n| n == "dps_bell"));
        assert!(lm_cpu.mesh_nodes.iter().any(|n| n == "hga_dish"));
        assert!(lm_cpu.mesh_nodes.iter().any(|n| n == "leg_0_strut"));
        let (_, _, lm_bell) = lm_cpu.split_engine_bell_with_rule(lm.model_config.engine_bell_split.as_ref());
        assert!(lm_bell.is_some(), "apollo_lm_block2 must split dps_bell by node_name");

        let probe = CraftPackage::load_from_dir(&crafts_root().join("_test_probe")).expect("_test_probe");
        let probe_cpu = load_craft_model(&probe).expect("load _test_probe");
        assert!(probe_cpu.mesh_nodes.iter().any(|n| n == "sada_wing_port"));
        assert!(probe_cpu.mesh_nodes.iter().any(|n| n == "main_nozzle"));
        let (_, _, probe_bell) = probe_cpu.split_engine_bell_with_rule(probe.model_config.engine_bell_split.as_ref());
        assert!(probe_bell.is_some(), "_test_probe must split main_nozzle by node_name");

        // 3. Synthetic brand-new craft in a temp dir with custom glTF node names, materials, and joints
        let tmp = std::env::temp_dir().join(format!("cislunar_synth_craft_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("model")).unwrap();
        // Copy _test_probe TOMLs as baseline and replace model + model.toml + rigging.toml with custom node names
        for fname in ["hardpoints.toml", "systems.toml", "buses.toml", "electronics.toml", "actuators.toml", "valves.toml", "rf_pyro.toml", "transducers.toml", "flight_computer.toml"] {
            let src = crafts_root().join("_test_probe").join(fname);
            if src.is_file() {
                std::fs::copy(&src, tmp.join(fname)).unwrap();
            }
        }
        let synth_gltf = std::fs::read_to_string(crafts_root().join("_test_probe/model/model.gltf"))
            .unwrap()
            .replace("probe_bus", "custom_hex_core")
            .replace("main_nozzle", "custom_thruster_bell")
            .replace("sada_wing_port", "custom_solar_arm_a");
        std::fs::write(tmp.join("model/model.gltf"), synth_gltf).unwrap();
        std::fs::copy(crafts_root().join("_test_probe/model/model.bin"), tmp.join("model/model.bin")).unwrap();
        let synth_craft = std::fs::read_to_string(crafts_root().join("_test_probe/craft.toml"))
            .unwrap()
            .replace("_test_probe", "synth_custom_craft");
        std::fs::write(tmp.join("craft.toml"), synth_craft).unwrap();
        let synth_model = std::fs::read_to_string(crafts_root().join("_test_probe/model.toml"))
            .unwrap()
            .replace("main_nozzle", "custom_thruster_bell")
            .replace("probe_bus", "custom_hex_core")
            .replace("sada_wing_port", "custom_solar_arm_a");
        std::fs::write(tmp.join("model.toml"), synth_model).unwrap();
        let synth_rig = std::fs::read_to_string(crafts_root().join("_test_probe/rigging.toml"))
            .unwrap()
            .replace("sada_wing_port", "custom_solar_arm_a")
            .replace("main_nozzle", "custom_thruster_bell");
        std::fs::write(tmp.join("rigging.toml"), synth_rig).unwrap();

        let synth_pkg = CraftPackage::load_from_dir(&tmp).expect("load synthetic custom craft");
        let synth_cpu = load_craft_model(&synth_pkg).expect("load synthetic glTF");
        assert!(synth_cpu.mesh_nodes.iter().any(|n| n == "custom_hex_core"));
        assert!(synth_cpu.mesh_nodes.iter().any(|n| n == "custom_thruster_bell"));
        let (_, _, sbell) = synth_cpu.split_engine_bell_with_rule(synth_pkg.model_config.engine_bell_split.as_ref());
        assert!(sbell.is_some(), "synthetic craft bell must split by custom node name");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn stage1_live_rigging_binding_and_jam_freeze() {
        use sim::systems::hardware::{HardwareGraphState, HardwareStepInput, HardwareTargetKind, PinFaultCommand, PinFaultKind};

        // 1. Apollo LM: TVC (dps_gimbal_p), HGA 2-axis (hga_az/hga_el), and leg_0_strut compression
        let lm = CraftPackage::load_from_dir(&crafts_root().join("apollo_lm_block2")).expect("lm");
        let lm_cpu = load_craft_model(&lm).expect("lm cpu");
        let bell_nodes = lm
            .model_config
            .engine_bell_split
            .as_ref()
            .map(|r| r.node_names.clone())
            .unwrap_or_default();
        let (body, nodes, bell) =
            lm_cpu.split_engine_bell_with_rule(lm.model_config.engine_bell_split.as_ref());

        let mut hw = HardwareGraphState::compile(&lm.hardware);
        let inp = HardwareStepInput::default();
        hw.actuators.cmd_pos_rad[0] = 0.08;
        hw.actuators.cmd_active[0] = true;
        for _ in 0..80 {
            hw.step(0.01, &inp);
        }
        let moved_angle = hw.actuators.pos_rad[0] as f32;
        assert!(moved_angle > 0.02, "dps_gimbal_p shaft should move under power, got {moved_angle}");

        let mut jvals = lm.rigging.evaluate_live_joint_values(&hw.actuators, &[0.18, 0.0, 0.0, 0.0, 0.0, 0.0]);
        // Also drive HGA tracking angle
        for (id, v) in &mut jvals {
            if id == "hga_az" { *v = 0.65; }
            if id == "hga_el" { *v = 0.35; }
        }
        let (rig_body, rig_bell) = apply_rigging_pose(
            &body,
            &nodes,
            bell.as_ref(),
            &bell_nodes,
            &lm.rigging,
            &jvals,
            &[0.18, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        // Verify DPS bell rotated around pivot
        let b0 = &bell.as_ref().unwrap().vertices[0].position;
        let b1 = &rig_bell.as_ref().unwrap().vertices[0].position;
        assert!((b1[2] - b0[2]).abs() > 1e-3, "DPS bell must move with TVC shaft");

        // Verify HGA dish rotated
        let hga_idx = nodes.iter().position(|n| n == "hga_dish").unwrap();
        assert!(
            (rig_body[hga_idx].vertices[0].position[0] - body[hga_idx].vertices[0].position[0]).abs() > 1e-3,
            "HGA dish must rotate with hga_az/hga_el"
        );

        // Verify leg_0_strut telescoped upward by 0.18 m while leg_1_strut stayed at 0.0
        let leg0_idx = nodes.iter().position(|n| n == "leg_0_strut").unwrap();
        let leg1_idx = nodes.iter().position(|n| n == "leg_1_strut").unwrap();
        let dy0 = rig_body[leg0_idx].vertices[0].position[1] - body[leg0_idx].vertices[0].position[1];
        let dy1 = rig_body[leg1_idx].vertices[0].position[1] - body[leg1_idx].vertices[0].position[1];
        assert!((dy0 - 0.18).abs() < 1e-4, "leg_0_strut should compress by 0.18 m, got {dy0}");
        assert!(dy1.abs() < 1e-6, "uncompressed leg_1_strut must not move");

        // 2. Jam fault freezes actuator shaft -> joint transform stays frozen
        hw.inject_fault(&PinFaultCommand::by_index(HardwareTargetKind::Actuator, 0, PinFaultKind::JammedGear));
        let frozen_pos = hw.actuators.pos_rad[0];
        hw.actuators.cmd_pos_rad[0] = -0.09;
        for _ in 0..80 {
            hw.step(0.01, &inp);
        }
        assert!(
            (hw.actuators.pos_rad[0] - frozen_pos).abs() < 1e-6,
            "jammed actuator shaft must remain frozen"
        );

        // 3. _test_probe SADA solar wing slew
        let probe = CraftPackage::load_from_dir(&crafts_root().join("_test_probe")).expect("probe");
        let probe_cpu = load_craft_model(&probe).expect("probe cpu");
        let (pbody, pnodes, pbell) =
            probe_cpu.split_engine_bell_with_rule(probe.model_config.engine_bell_split.as_ref());
        let (prig_body, _) = apply_rigging_pose(
            &pbody,
            &pnodes,
            pbell.as_ref(),
            &["main_nozzle".to_owned()],
            &probe.rigging,
            &[("sada_wing_p".to_owned(), 0.785)],
            &[0.0; 6],
        );
        let wing_idx = pnodes.iter().position(|n| n == "sada_wing_port").unwrap();
        let max_dy = prig_body[wing_idx]
            .vertices
            .iter()
            .zip(pbody[wing_idx].vertices.iter())
            .map(|(a, b)| (a.position[1] - b.position[1]).abs())
            .fold(0.0f32, f32::max);
        assert!(max_dy > 0.05, "SADA solar wing must slew visibly, max_dy={max_dy}");
    }
}

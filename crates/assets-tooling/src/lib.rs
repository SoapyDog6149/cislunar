//! Nova-C offline asset tooling: glTF geometry analysis, hardpoint extraction,
//! geometric sanity validation, and coordinate diff auditing.
//!
//! Asset policy:
//! - Per-craft models/textures live under `crafts/<craft_id>/model/`.
//! - Zip lunar ground (`Moon_Moon_0`, `Moon_Surface_*`, `Ground_opacity.jpg`) is
//!   **not** the lunar-surface source; loose copies are archived under
//!   `assets/discarded-zip-lunar-ground/` only.
//! - Lunar surface data comes from NASA (SLDEM2015/LOLA, LROC WAC, LROC NAC DTMs)
//!   or processed RSS-Textures Moon presets.
//! - The original model zip (~111 MB) stays out of git (GitHub 100 MB limit).

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use sim::craft::{
    body_to_model_dir, body_to_model_point, model_to_body_dir, ComponentCategory,
    HardpointComponent, HardpointsFile,
};

#[derive(Clone, Debug)]
pub struct MeshComponentSummary {
    pub mesh_index: usize,
    pub node_name: String,
    pub component_index: usize,
    pub tri_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub center: [f64; 3],
    pub size: [f64; 3],
    pub area_m2: f64,
    pub avg_normal: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct GltfMeshAnalysis {
    pub node_names: BTreeSet<String>,
    pub components: Vec<MeshComponentSummary>,
    pub vertices_model: Vec<[f64; 3]>,
    pub triangles_model: Vec<[[f64; 3]; 3]>,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub bus_center_xz: [f64; 2],
    pub discarded_nodes: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ValidationReport {
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub checked_count: usize,
    pub max_external_dist_m: f64,
    pub handedness_det: f64,
}

impl ValidationReport {
    pub fn is_ok(&self) -> bool {
        self.errors.is_empty()
    }
}

fn mat4_mul(a: [[f64; 4]; 4], b: [[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for r in 0..4 {
        for c in 0..4 {
            for k in 0..4 {
                out[r][c] += a[r][k] * b[k][c];
            }
        }
    }
    out
}

fn mat4_from_cols(cols: [[f32; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for r in 0..4 {
        for c in 0..4 {
            out[r][c] = cols[c][r] as f64;
        }
    }
    out
}

fn xform_point(m: [[f64; 4]; 4], p: [f32; 3]) -> [f64; 3] {
    let [x, y, z] = [p[0] as f64, p[1] as f64, p[2] as f64];
    [
        m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
        m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3],
        m[2][0] * x + m[2][1] * y + m[2][2] * z + m[2][3],
    ]
}

fn is_discarded_node(name: &str) -> bool {
    name.starts_with("Moon_Moon") || name.contains("Moon_Surface") || name.contains("Ground_opacity")
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let n = norm3(v);
    if n > 1e-12 {
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        [0.0, 1.0, 0.0]
    }
}

fn point_to_triangle_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let ab = sub3(b, a);
    let ac = sub3(c, a);
    let ap = sub3(p, a);
    let d1 = dot3(ab, ap);
    let d2 = dot3(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot3(ap, ap);
    }
    let bp = sub3(p, b);
    let d3 = dot3(ab, bp);
    let d4 = dot3(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot3(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]];
        let d = sub3(p, q);
        return dot3(d, d);
    }
    let cp = sub3(p, c);
    let d5 = dot3(ab, cp);
    let d6 = dot3(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot3(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]];
        let d = sub3(p, q);
        return dot3(d, d);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let bc = sub3(c, b);
        let q = [b[0] + w * bc[0], b[1] + w * bc[1], b[2] + w * bc[2]];
        let d = sub3(p, q);
        return dot3(d, d);
    }
    let denom = 1.0 / (va + vb + vc).max(1e-18);
    let v = vb * denom;
    let w = vc * denom;
    let q = [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ];
    let d = sub3(p, q);
    dot3(d, d)
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

impl GltfMeshAnalysis {
    pub fn from_gltf(path: &Path) -> Result<Self, String> {
        let gltf_doc = gltf::Gltf::open(path)
            .map_err(|e| format!("failed to open {}: {e}", path.display()))?;
        let base_dir = path.parent();
        let buffers = gltf::import_buffers(&gltf_doc.document, base_dir, gltf_doc.blob)
            .map_err(|e| format!("failed to load buffers for {}: {e}", path.display()))?;
        let doc = gltf_doc.document;

        let mut node_names = BTreeSet::new();
        let mut discarded_nodes = Vec::new();
        let mut components = Vec::new();
        let mut vertices_model = Vec::new();
        let mut triangles_model = Vec::new();
        let mut bbox_min = [f64::INFINITY; 3];
        let mut bbox_max = [f64::NEG_INFINITY; 3];

        let mut mesh_instances: Vec<(usize, String, [[f64; 4]; 4])> = Vec::new();
        for scene in doc.scenes() {
            for node in scene.nodes() {
                let id_mat = [
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ];
                collect_nodes(&node, id_mat, &mut mesh_instances);
            }
        }

        let mut mesh_counter = 0usize;
        for (mesh_idx, node_name, world_mat) in mesh_instances {
            if is_discarded_node(&node_name) {
                discarded_nodes.push(node_name);
                continue;
            }
            node_names.insert(node_name.clone());
            let Some(mesh) = doc.meshes().nth(mesh_idx) else {
                continue;
            };
            let mut verts: Vec<[f64; 3]> = Vec::new();
            let mut tris: Vec<[usize; 3]> = Vec::new();
            for prim in mesh.primitives() {
                if prim.mode() != gltf::mesh::Mode::Triangles {
                    continue;
                }
                let reader = prim.reader(|buf| Some(&buffers[buf.index()]));
                let Some(pos_iter) = reader.read_positions() else {
                    continue;
                };
                let base = verts.len();
                for p in pos_iter {
                    let wp = xform_point(world_mat, p);
                    verts.push(wp);
                    vertices_model.push(wp);
                    for k in 0..3 {
                        bbox_min[k] = bbox_min[k].min(wp[k]);
                        bbox_max[k] = bbox_max[k].max(wp[k]);
                    }
                }
                let indices: Vec<usize> = match reader.read_indices() {
                    Some(idx) => idx.into_u32().map(|i| base + i as usize).collect(),
                    None => (base..verts.len()).collect(),
                };
                for chunk in indices.chunks_exact(3) {
                    tris.push([chunk[0], chunk[1], chunk[2]]);
                }
            }

            if !tris.is_empty() {
                // Weld vertices within 0.1 mm for connected-component clustering.
                let mut uf = UnionFind::new(verts.len());
                let mut weld: BTreeMap<[i64; 3], usize> = BTreeMap::new();
                for (vi, &v) in verts.iter().enumerate() {
                    let key = [
                        (v[0] * 10_000.0).round() as i64,
                        (v[1] * 10_000.0).round() as i64,
                        (v[2] * 10_000.0).round() as i64,
                    ];
                    if let Some(&first) = weld.get(&key) {
                        uf.union(first, vi);
                    } else {
                        weld.insert(key, vi);
                    }
                }
                for t in &tris {
                    uf.union(t[0], t[1]);
                    uf.union(t[1], t[2]);
                }

                struct Acc {
                    tri_count: usize,
                    bmin: [f64; 3],
                    bmax: [f64; 3],
                    area: f64,
                    n_sum: [f64; 3],
                }
                let mut groups: BTreeMap<usize, Acc> = BTreeMap::new();
                for t in &tris {
                    let root = uf.find(t[0]);
                    let p0 = verts[t[0]];
                    let p1 = verts[t[1]];
                    let p2 = verts[t[2]];
                    triangles_model.push([p0, p1, p2]);
                    let cr = cross3(sub3(p1, p0), sub3(p2, p0));
                    let a = 0.5 * norm3(cr);
                    let entry = groups.entry(root).or_insert(Acc {
                        tri_count: 0,
                        bmin: [f64::INFINITY; 3],
                        bmax: [f64::NEG_INFINITY; 3],
                        area: 0.0,
                        n_sum: [0.0; 3],
                    });
                    entry.tri_count += 1;
                    entry.area += a;
                    entry.n_sum[0] += 0.5 * cr[0];
                    entry.n_sum[1] += 0.5 * cr[1];
                    entry.n_sum[2] += 0.5 * cr[2];
                    for p in [p0, p1, p2] {
                        for k in 0..3 {
                            entry.bmin[k] = entry.bmin[k].min(p[k]);
                            entry.bmax[k] = entry.bmax[k].max(p[k]);
                        }
                    }
                }
                for (comp_idx, (_root, acc)) in groups.into_iter().enumerate() {
                    let center = [
                        0.5 * (acc.bmin[0] + acc.bmax[0]),
                        0.5 * (acc.bmin[1] + acc.bmax[1]),
                        0.5 * (acc.bmin[2] + acc.bmax[2]),
                    ];
                    let size = [
                        acc.bmax[0] - acc.bmin[0],
                        acc.bmax[1] - acc.bmin[1],
                        acc.bmax[2] - acc.bmin[2],
                    ];
                    components.push(MeshComponentSummary {
                        mesh_index: mesh_counter,
                        node_name: node_name.clone(),
                        component_index: comp_idx,
                        tri_count: acc.tri_count,
                        bbox_min: acc.bmin,
                        bbox_max: acc.bmax,
                        center,
                        size,
                        area_m2: acc.area,
                        avg_normal: normalize3(acc.n_sum),
                    });
                }
            }
            mesh_counter += 1;
        }

        if vertices_model.is_empty() {
            return Err("no lander vertices found after excluding lunar ground meshes".into());
        }

        // Estimate bus centerline from the bounding box of the upper bus core (y in [2.0, 3.2]).
        let mut bus_min = [f64::INFINITY; 2];
        let mut bus_max = [f64::NEG_INFINITY; 2];
        for &v in &vertices_model {
            if v[1] >= 2.0 && v[1] <= 3.2 && v[0].abs() < 0.85 && v[2].abs() < 0.85 {
                bus_min[0] = bus_min[0].min(v[0]);
                bus_max[0] = bus_max[0].max(v[0]);
                bus_min[1] = bus_min[1].min(v[2]);
                bus_max[1] = bus_max[1].max(v[2]);
            }
        }
        let bus_center_xz = if bus_min[0].is_finite() {
            [0.5 * (bus_min[0] + bus_max[0]), 0.5 * (bus_min[1] + bus_max[1])]
        } else {
            [
                0.5 * (bbox_min[0] + bbox_max[0]),
                0.5 * (bbox_min[2] + bbox_max[2]),
            ]
        };

        Ok(Self {
            node_names,
            components,
            vertices_model,
            triangles_model,
            bbox_min,
            bbox_max,
            bus_center_xz,
            discarded_nodes,
        })
    }

    pub fn min_dist_to_model(&self, p_model: [f64; 3]) -> f64 {
        let mut best_sq = f64::INFINITY;
        for tri in &self.triangles_model {
            let d2 = point_to_triangle_dist_sq(p_model, tri[0], tri[1], tri[2]);
            if d2 < best_sq {
                best_sq = d2;
                if best_sq < 1e-6 {
                    return best_sq.sqrt();
                }
            }
        }
        best_sq.sqrt()
    }

    pub fn inside_bbox(&self, p_model: [f64; 3], pad_m: f64) -> bool {
        (0..3).all(|k| p_model[k] >= self.bbox_min[k] - pad_m && p_model[k] <= self.bbox_max[k] + pad_m)
    }

    /// Verify right-handed Jacobian determinant of `model_to_body_dir`.
    pub fn model_to_body_det() -> f64 {
        let ex = model_to_body_dir([1.0, 0.0, 0.0]);
        let ey = model_to_body_dir([0.0, 1.0, 0.0]);
        let ez = model_to_body_dir([0.0, 0.0, 1.0]);
        dot3(ex, cross3(ey, ez))
    }

    /// Automated geometric sanity check of `hardpoints.toml` against the live glTF mesh.
    pub fn validate_hardpoints(&self, hp: &HardpointsFile) -> ValidationReport {
        let mut errors = Vec::new();
        let mut warnings = Vec::new();
        let mut seen_ids = BTreeSet::new();
        let mut max_ext_dist = 0.0_f64;

        let det = Self::model_to_body_det();
        if (det - 1.0).abs() > 1e-9 {
            errors.push(format!(
                "model->body coordinate transform is not right-handed (det={det:.6})"
            ));
        }

        let mut rcs_quads: Vec<&HardpointComponent> = Vec::new();
        for c in &hp.components {
            if !seen_ids.insert(c.id.as_str()) {
                errors.push(format!("duplicate hardpoint id '{}'", c.id));
            }
            if c.gltf_node != "internal" {
                let node_base = c.gltf_node.split(':').next().unwrap_or(&c.gltf_node);
                if !self.node_names.contains(node_base) {
                    errors.push(format!(
                        "'{}' references unknown glTF node '{}'",
                        c.id, node_base
                    ));
                }
            }

            let pm = body_to_model_point(c.pos_body_m, hp.body_origin_y_m);
            if c.internal {
                if !self.inside_bbox(pm, 0.15) {
                    errors.push(format!(
                        "internal hardpoint '{}' lies outside lander bounding box (model={pm:?})",
                        c.id
                    ));
                }
            } else {
                let dist = self.min_dist_to_model(pm);
                max_ext_dist = max_ext_dist.max(dist);
                let tol = match c.category {
                    ComponentCategory::LandingGear => 0.30,
                    _ => 0.25,
                };
                if dist > tol {
                    errors.push(format!(
                        "external hardpoint '{}' is {:.3} m from lander mesh (tol {:.2} m, model=({:.3}, {:.3}, {:.3}))",
                        c.id, dist, tol, pm[0], pm[1], pm[2]
                    ));
                }
            }

            // Outward normal sanity check for surface-facing external hardware.
            if !c.internal {
                if let Some(db) = c.dir_body {
                    let dm = normalize3(body_to_model_dir(db));
                    let check_radial = matches!(
                        c.category,
                        ComponentCategory::SolarPanel
                            | ComponentCategory::Radiator
                            | ComponentCategory::MliFace
                            | ComponentCategory::VentPort
                            | ComponentCategory::RcsQuad
                            | ComponentCategory::Antenna
                    );
                    if check_radial {
                        let rad = [pm[0] - self.bus_center_xz[0], 0.0, pm[2] - self.bus_center_xz[1]];
                        let rad_len = norm3(rad);
                        let outward_score = if rad_len > 0.20 {
                            let rn = [rad[0] / rad_len, 0.0, rad[2] / rad_len];
                            // Allow upward-facing components (top deck solar/LGA) to point +Y_model.
                            dot3(dm, rn).max(dm[1])
                        } else {
                            dm[1]
                        };
                        if outward_score < -0.15 {
                            errors.push(format!(
                                "hardpoint '{}' outward normal points inward (score={outward_score:.3}, dir_body={db:?})",
                                c.id
                            ));
                        } else if outward_score < 0.05 {
                            warnings.push(format!(
                                "hardpoint '{}' normal nearly tangential (score={outward_score:.3})",
                                c.id
                            ));
                        }
                    }
                }
            }

            if c.category == ComponentCategory::RcsQuad {
                rcs_quads.push(c);
            }
        }

        // Check opposing RCS quad symmetry around bus centerline (0.0, +0.031) in body frame.
        if rcs_quads.len() >= 4 {
            let cy = -self.bus_center_xz[1]; // model z -> body -y
            let mut radii = Vec::new();
            let mut zs = Vec::new();
            for q in &rcs_quads {
                let rx = q.pos_body_m[0] - self.bus_center_xz[0];
                let ry = q.pos_body_m[1] - cy;
                radii.push((rx * rx + ry * ry).sqrt());
                zs.push(q.pos_body_m[2]);
            }
            let r_min = radii.iter().copied().fold(f64::INFINITY, f64::min);
            let r_max = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
            let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if (r_max - r_min) > 0.15 {
                errors.push(format!(
                    "RCS quads asymmetric radially: min={r_min:.3} m, max={r_max:.3} m"
                ));
            }
            if (z_max - z_min) > 0.15 {
                errors.push(format!(
                    "RCS quads asymmetric axially: min={z_min:.3} m, max={z_max:.3} m"
                ));
            }
            let has_pos_x = rcs_quads.iter().any(|q| q.pos_body_m[0] > 0.5);
            let has_neg_x = rcs_quads.iter().any(|q| q.pos_body_m[0] < -0.5);
            let has_pos_y = rcs_quads.iter().any(|q| q.pos_body_m[1] > cy + 0.15);
            let has_neg_y = rcs_quads.iter().any(|q| q.pos_body_m[1] < cy - 0.15);
            if !(has_pos_x && has_neg_x && has_pos_y && has_neg_y) {
                errors.push("RCS quads do not span all four opposing quadrants".into());
            }
        }

        ValidationReport {
            errors,
            warnings,
            checked_count: hp.components.len(),
            max_external_dist_m: max_ext_dist,
            handedness_det: det,
        }
    }
}

fn collect_nodes(
    node: &gltf::Node<'_>,
    parent_mat: [[f64; 4]; 4],
    out: &mut Vec<(usize, String, [[f64; 4]; 4])>,
) {
    let local = mat4_from_cols(node.transform().matrix());
    let world = mat4_mul(parent_mat, local);
    if let Some(mesh) = node.mesh() {
        let name = node
            .name()
            .or_else(|| mesh.name())
            .unwrap_or("unnamed")
            .to_owned();
        out.push((mesh.index(), name, world));
    }
    for child in node.children() {
        collect_nodes(&child, world, out);
    }
}

pub fn format_diff_table(hp: &HardpointsFile) -> String {
    let mut s = String::new();
    s.push_str("| ID | Category | Old Hardcoded Body (m) | Extracted Body (m) | Δ (m) | glTF Node |\n");
    s.push_str("| --- | --- | --- | --- | --- | --- |\n");
    for c in &hp.components {
        let p = c.pos_body_m;
        let (old_str, delta_str) = if let Some(old) = c.legacy_hardcoded_pos_body_m {
            let d = norm3(sub3(p, old));
            (
                format!("({:+.3}, {:+.3}, {:+.3})", old[0], old[1], old[2]),
                format!("{d:.3}"),
            )
        } else {
            ("—".to_owned(), "—".to_owned())
        };
        s.push_str(&format!(
            "| `{}` | {} | {} | ({:+.3}, {:+.3}, {:+.3}) | {} | `{}` |\n",
            c.id,
            c.category.label(),
            old_str,
            p[0],
            p[1],
            p[2],
            delta_str,
            c.gltf_node
        ));
    }
    s
}

#[derive(Clone, Debug)]
pub struct RcsPvAuditReport {
    pub nozzle_count: usize,
    pub impingement_hits: Vec<String>,
    pub force_pos_n: [f64; 3],
    pub force_neg_n: [f64; 3],
    pub torque_pos_nm: [f64; 3],
    pub torque_neg_nm: [f64; 3],
    pub pv_rows: Vec<String>,
}

impl RcsPvAuditReport {
    pub fn has_full_6dof(&self) -> bool {
        (0..3).all(|k| {
            self.force_pos_n[k] > 0.1
                && self.force_neg_n[k] > 0.1
                && self.torque_pos_nm[k] > 0.1
                && self.torque_neg_nm[k] > 0.1
        })
    }

    pub fn is_ok(&self) -> bool {
        self.impingement_hits.is_empty() && self.has_full_6dof()
    }
}

fn ray_triangle_hit(orig: [f64; 3], dir: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Option<f64> {
    let e1 = sub3(b, a);
    let e2 = sub3(c, a);
    let h = cross3(dir, e2);
    let det = dot3(e1, h);
    if det.abs() < 1e-10 {
        return None;
    }
    let inv_det = 1.0 / det;
    let s = sub3(orig, a);
    let u = inv_det * dot3(s, h);
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = cross3(s, e1);
    let v = inv_det * dot3(dir, q);
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = inv_det * dot3(e2, q);
    if t > 0.0 { Some(t) } else { None }
}

impl GltfMeshAnalysis {
    /// Cast a 12° half-angle exhaust cone (axis + 8 perimeter rays, t in [0.06, 4.0] m)
    /// from every RCS nozzle in `systems` against all triangles in `model.gltf`, compute
    /// the 6-DOF force/torque authority matrix, and summarize the solar-panel inventory.
    pub fn audit_rcs_impingement_and_pv(
        &self,
        systems: &sim::craft::SystemsFile,
        hp: &HardpointsFile,
        body_origin_y_m: f64,
        cg_body_m: [f64; 3],
    ) -> RcsPvAuditReport {
        let mut impingement_hits = Vec::new();
        let mut force_pos_n = [0.0_f64; 3];
        let mut force_neg_n = [0.0_f64; 3];
        let mut torque_pos_nm = [0.0_f64; 3];
        let mut torque_neg_nm = [0.0_f64; 3];
        let half_angle = 12.0_f64.to_radians();
        let sin_a = half_angle.sin();
        let cos_a = half_angle.cos();

        for th in &systems.rcs_thrusters {
            let f_dir = normalize3(th.thrust_dir_body);
            let f_vec = [
                f_dir[0] * th.max_thrust_n,
                f_dir[1] * th.max_thrust_n,
                f_dir[2] * th.max_thrust_n,
            ];
            let arm = sub3(th.pos_body_m, cg_body_m);
            let tau = cross3(arm, f_vec);
            for k in 0..3 {
                if f_vec[k] > 0.0 { force_pos_n[k] += f_vec[k]; } else { force_neg_n[k] += -f_vec[k]; }
                if tau[k] > 0.0 { torque_pos_nm[k] += tau[k]; } else { torque_neg_nm[k] += -tau[k]; }
            }

            let orig = body_to_model_point(th.pos_body_m, body_origin_y_m);
            let ex_dir = normalize3(body_to_model_dir([-f_dir[0], -f_dir[1], -f_dir[2]]));
            let ref_up = if ex_dir[1].abs() > 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
            let u_ax = normalize3(cross3(ref_up, ex_dir));
            let v_ax = normalize3(cross3(ex_dir, u_ax));

            let mut rays = Vec::with_capacity(9);
            rays.push(ex_dir);
            for k in 0..8 {
                let phi = (k as f64 / 8.0) * std::f64::consts::TAU;
                let cp = phi.cos() * sin_a;
                let sp = phi.sin() * sin_a;
                rays.push(normalize3([
                    ex_dir[0] * cos_a + u_ax[0] * cp + v_ax[0] * sp,
                    ex_dir[1] * cos_a + u_ax[1] * cp + v_ax[1] * sp,
                    ex_dir[2] * cos_a + u_ax[2] * cp + v_ax[2] * sp,
                ]));
            }
            let mut min_hit: Option<f64> = None;
            for r_dir in rays {
                for tri in &self.triangles_model {
                    if let Some(t) = ray_triangle_hit(orig, r_dir, tri[0], tri[1], tri[2]) {
                        if (0.06..=4.0).contains(&t) {
                            min_hit = Some(min_hit.map_or(t, |m| m.min(t)));
                        }
                    }
                }
            }
            if let Some(t) = min_hit {
                impingement_hits.push(format!(
                    "RCS nozzle '{}' exhaust cone hits model.gltf at t={t:.3} m (orig={orig:?}, ex={ex_dir:?})",
                    th.id
                ));
            }
        }

        let mut pv_rows = Vec::new();
        for sp in &systems.solar_panels {
            let node = hp
                .components
                .iter()
                .find(|c| c.id == sp.hardpoint_id)
                .map(|c| c.gltf_node.as_str())
                .unwrap_or("—");
            pv_rows.push(format!(
                "| `{}` | {:.3} | ({:+.3}, {:+.3}, {:+.3}) | `{}` |",
                sp.id, sp.area_m2, sp.normal_body[0], sp.normal_body[1], sp.normal_body[2], node
            ));
        }

        RcsPvAuditReport {
            nozzle_count: systems.rcs_thrusters.len(),
            impingement_hits,
            force_pos_n,
            force_neg_n,
            torque_pos_nm,
            torque_neg_nm,
            pv_rows,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn nova_c_hardpoints_match_model_gltf() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..");
        let gltf_path = root.join("crafts/nova_c/model/model.gltf");
        let hp_path = root.join("crafts/nova_c/hardpoints.toml");
        if !hp_path.is_file() {
            // Checked in full once crafts/nova_c/hardpoints.toml is written in Step 3.
            return;
        }
        let analysis = GltfMeshAnalysis::from_gltf(&gltf_path).expect("parse model.gltf");
        let raw = std::fs::read_to_string(&hp_path).expect("read hardpoints.toml");
        let hp: HardpointsFile = toml::from_str(&raw).expect("parse hardpoints.toml");
        let report = analysis.validate_hardpoints(&hp);
        assert!(
            report.is_ok(),
            "hardpoints validation failed:\n{}",
            report.errors.join("\n")
        );
        assert!((report.handedness_det - 1.0).abs() < 1e-9);
        assert!(report.max_external_dist_m <= 0.30);
    }
}

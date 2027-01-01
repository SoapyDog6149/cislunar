//! Phase 6 — 3D Model-Anchored Component Picking, Hover/Selected Wireframe Highlight,
//! `Hardpoints & Gizmos` Debug Overlay, and Draggable/Pinnable KSP `zTheme` Component Inspector.

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, StrokeKind,
    Ui, Vec2,
};
use glam::{DVec3, Mat4, Vec3, Vec4};
use sim::craft::{ComponentCategory, CraftPackage, HardpointComponent, HardpointsFile};
use sim::systems::hardware::FAULT_JAMMED_GEAR;
use sim::systems::{
    FaultCommand, PowerBranchId, ResourceId, SensorKind, SubsystemHealth, SubsystemId,
    ThermalNodeId,
};

use crate::flight::LiveFlightSession;

const TEXT_HI: Color32 = Color32::from_rgb(232, 234, 236);
const TEXT_MID: Color32 = Color32::from_rgb(174, 178, 184);
const TEXT_DIM: Color32 = Color32::from_rgb(122, 126, 132);
const ACCENT_ICE: Color32 = Color32::from_rgb(156, 200, 232);
const ACCENT_OK: Color32 = Color32::from_rgb(120, 204, 142);
const ACCENT_WARN: Color32 = Color32::from_rgb(230, 174, 78);
const ACCENT_ERR: Color32 = Color32::from_rgb(218, 92, 84);

fn ztheme_body(opacity: f32) -> Color32 {
    let a = (opacity.clamp(0.55, 0.96) * 255.0).round() as u8;
    Color32::from_rgba_unmultiplied(0x20, 0x22, 0x1F, a)
}

fn ztheme_header(opacity: f32) -> Color32 {
    let a = ((opacity + 0.04).clamp(0.65, 0.98) * 255.0).round() as u8;
    Color32::from_rgba_unmultiplied(0x2B, 0x2D, 0x2A, a)
}

fn ztheme_border() -> Color32 {
    Color32::from_rgb(0x4A, 0x4E, 0x54)
}

fn ztheme_border_hi() -> Color32 {
    Color32::from_rgb(0x6E, 0x73, 0x7B)
}

fn mini_btn(ui: &mut Ui, label: &str, active: bool, w: f32, h: f32, opacity: f32) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    let a = (opacity.clamp(0.55, 0.98) * 252.0).round() as u8;
    let bg = if resp.is_pointer_button_down_on() {
        Color32::from_rgba_unmultiplied(0x1C, 0x1E, 0x1D, 250)
    } else if active {
        Color32::from_rgba_unmultiplied(0x2E, 0x53, 0x6B, a)
    } else if resp.hovered() {
        Color32::from_rgba_unmultiplied(0x4C, 0x50, 0x56, a)
    } else {
        Color32::from_rgba_unmultiplied(0x3B, 0x3E, 0x42, a)
    };
    let border = if resp.is_pointer_button_down_on() || active {
        ztheme_border_hi()
    } else {
        ztheme_border()
    };
    ui.painter().rect(
        rect,
        CornerRadius::same(1),
        bg,
        Stroke::new(1.0, border),
        StrokeKind::Inside,
    );
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.5),
        if active || resp.hovered() { TEXT_HI } else { TEXT_MID },
    );
    resp
}

fn kv_row(ui: &mut Ui, k: &str, v: &str, val_color: Color32) {
    ui.horizontal(|ui| {
        ui.set_height(14.5);
        ui.label(egui::RichText::new(k).monospace().size(10.0).color(TEXT_DIM));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new(v).monospace().size(10.5).color(val_color));
        });
    });
}

/// Convert a spacecraft body-frame point `[bx, by, bz]` into camera-relative MCI coordinates.
/// Matches `LookdevSession::model_to_camera_relative_pad` identically (`p_mci = pos_mci + E*bx + N*by + U*bz`).
#[inline]
pub fn body_to_cam_rel(
    p_body: [f64; 3],
    craft_pos_mci: [f64; 3],
    basis: ([f64; 3], [f64; 3], [f64; 3]),
    eye_mci: [f64; 3],
) -> Vec3 {
    let (e, n, u) = basis;
    let dx = (craft_pos_mci[0] - eye_mci[0])
        + e[0] * p_body[0]
        + n[0] * p_body[1]
        + u[0] * p_body[2];
    let dy = (craft_pos_mci[1] - eye_mci[1])
        + e[1] * p_body[0]
        + n[1] * p_body[1]
        + u[1] * p_body[2];
    let dz = (craft_pos_mci[2] - eye_mci[2])
        + e[2] * p_body[0]
        + n[2] * p_body[1]
        + u[2] * p_body[2];
    Vec3::new(dx as f32, dy as f32, dz as f32)
}

/// Project a body-frame point through the exact reversed-Z `view_proj` matrix onto `viewport_rect`.
/// Returns `Some((screen_pos, ndc_z))` if the point lies in front of the camera (`w > 0`, `ndc_z > 0`).
pub fn project_body_point(
    p_body: [f64; 3],
    craft_pos_mci: [f64; 3],
    basis: ([f64; 3], [f64; 3], [f64; 3]),
    eye_mci: [f64; 3],
    view_proj: [[f32; 4]; 4],
    viewport_rect: Rect,
) -> Option<(Pos2, f32)> {
    let cam_rel = body_to_cam_rel(p_body, craft_pos_mci, basis, eye_mci);
    let m = Mat4::from_cols_array_2d(&view_proj);
    let clip = m * Vec4::new(cam_rel.x, cam_rel.y, cam_rel.z, 1.0);
    if clip.w <= 1e-4 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    // Reversed-Z perspective maps near -> 1.0, far -> 0.0; behind camera -> ndc.z <= 0 or clip.w <= 0.
    if ndc.z <= 0.0 || !ndc.x.is_finite() || !ndc.y.is_finite() {
        return None;
    }
    let sx = viewport_rect.left() + (0.5 * ndc.x + 0.5) * viewport_rect.width();
    let sy = viewport_rect.top() + (0.5 - 0.5 * ndc.y) * viewport_rect.height();
    Some((Pos2::new(sx, sy), ndc.z))
}

/// Unproject a viewport screen pixel into a `(ray_origin_body, ray_dir_body)` ray in spacecraft body frame.
pub fn screen_ray_body(
    screen_pos: Pos2,
    viewport_rect: Rect,
    craft_pos_mci: [f64; 3],
    basis: ([f64; 3], [f64; 3], [f64; 3]),
    eye_mci: [f64; 3],
    view_proj: [[f32; 4]; 4],
) -> Option<([f64; 3], [f64; 3])> {
    if viewport_rect.width() < 2.0 || viewport_rect.height() < 2.0 {
        return None;
    }
    let ndc_x = ((screen_pos.x - viewport_rect.left()) / viewport_rect.width()) * 2.0 - 1.0;
    let ndc_y = 1.0 - ((screen_pos.y - viewport_rect.top()) / viewport_rect.height()) * 2.0;

    let vp = Mat4::from_cols_array_2d(&view_proj);
    let inv = vp.inverse();
    if !inv.is_finite() {
        return None;
    }

    // Reversed-Z: ndc_z = 1.0 is the near plane, ndc_z = 0.02 is a finite distant point in front.
    let p_near_h = inv * Vec4::new(ndc_x, ndc_y, 1.0, 1.0);
    let p_far_h = inv * Vec4::new(ndc_x, ndc_y, 0.02, 1.0);
    if p_near_h.w.abs() < 1e-7 || p_far_h.w.abs() < 1e-7 {
        return None;
    }
    let p_near = (p_near_h.truncate() / p_near_h.w).as_dvec3();
    let p_far = (p_far_h.truncate() / p_far_h.w).as_dvec3();
    let dir_mci = (p_far - p_near).normalize_or_zero();
    if dir_mci.length_squared() < 1e-8 {
        return None;
    }

    // Origin in MCI is eye_mci (since cam_rel = p_mci - eye_mci); convert relative vector to body frame.
    let rel_eye_mci = DVec3::new(
        eye_mci[0] - craft_pos_mci[0],
        eye_mci[1] - craft_pos_mci[1],
        eye_mci[2] - craft_pos_mci[2],
    );
    let e = DVec3::from_array(basis.0);
    let n = DVec3::from_array(basis.1);
    let u = DVec3::from_array(basis.2);

    let o_body = [rel_eye_mci.dot(e), rel_eye_mci.dot(n), rel_eye_mci.dot(u)];
    let d_body_v = DVec3::new(dir_mci.dot(e), dir_mci.dot(n), dir_mci.dot(u)).normalize_or_zero();
    if d_body_v.length_squared() < 1e-8 {
        return None;
    }
    Some((o_body, d_body_v.to_array()))
}

fn ray_aabb_hit(o: [f64; 3], d: [f64; 3], center: [f64; 3], half: [f64; 3]) -> Option<f64> {
    let mut tmin = 0.0_f64;
    let mut tmax = f64::INFINITY;
    for i in 0..3 {
        let min_b = center[i] - half[i];
        let max_b = center[i] + half[i];
        if d[i].abs() < 1e-9 {
            if o[i] < min_b || o[i] > max_b {
                return None;
            }
        } else {
            let inv = 1.0 / d[i];
            let mut t0 = (min_b - o[i]) * inv;
            let mut t1 = (max_b - o[i]) * inv;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            tmin = tmin.max(t0);
            tmax = tmax.min(t1);
            if tmax < tmin {
                return None;
            }
        }
    }
    if tmax > 0.0 {
        Some(if tmin > 0.0 { tmin } else { tmax })
    } else {
        None
    }
}

fn ray_sphere_hit(o: [f64; 3], d: [f64; 3], center: [f64; 3], r: f64) -> Option<f64> {
    let oc = [o[0] - center[0], o[1] - center[1], o[2] - center[2]];
    let b = oc[0] * d[0] + oc[1] * d[1] + oc[2] * d[2];
    let c = oc[0] * oc[0] + oc[1] * oc[1] + oc[2] * oc[2] - r * r;
    let disc = b * b - c;
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t0 = -b - s;
    let t1 = -b + s;
    if t0 > 0.0 {
        Some(t0)
    } else if t1 > 0.0 {
        Some(t1)
    } else {
        None
    }
}

/// Compute closest solid opaque craft hull intersection distance `t_solid` along a body-frame ray.
/// Includes the solid structural bus core spanned by MLI/tank enclosures plus all opaque exterior panels
/// so components hidden behind the hull (e.g. engine bell viewed from +Z zenith) are strictly occluded.
pub fn solid_hull_ray_hit(ray_o_body: [f64; 3], ray_d_body: [f64; 3], hp: &HardpointsFile) -> Option<f64> {
    let mut t_solid: Option<f64> = None;

    // 1. Derive tight solid bus core AABB from MLI faces / internal tank bay enclosure.
    let mut min_b = [f64::INFINITY; 3];
    let mut max_b = [f64::NEG_INFINITY; 3];
    let mut has_bus = false;
    for comp in &hp.components {
        if matches!(
            comp.category,
            ComponentCategory::MliFace | ComponentCategory::Tank | ComponentCategory::Avionics
        ) {
            let h = comp
                .box_half_extents_m
                .unwrap_or([comp.pick_radius_m; 3]);
            for k in 0..3 {
                min_b[k] = min_b[k].min(comp.pos_body_m[k] - h[k]);
                max_b[k] = max_b[k].max(comp.pos_body_m[k] + h[k]);
            }
            has_bus = true;
        }
    }
    if has_bus {
        let center = [
            0.5 * (min_b[0] + max_b[0]),
            0.5 * (min_b[1] + max_b[1]),
            0.5 * (min_b[2] + max_b[2]),
        ];
        // Slight inset (2 cm) so flush-mounted exterior components remain selectable from outside
        let half = [
            (0.5 * (max_b[0] - min_b[0]) - 0.02).max(0.15),
            (0.5 * (max_b[1] - min_b[1]) - 0.02).max(0.15),
            (0.5 * (max_b[2] - min_b[2]) - 0.02).max(0.15),
        ];
        if let Some(t) = ray_aabb_hit(ray_o_body, ray_d_body, center, half) {
            t_solid = Some(t);
        }
    }

    // 2. Also intersect all opaque exterior hull/panel/radiator/engine solid boxes.
    for comp in &hp.components {
        if comp.internal {
            continue;
        }
        let hit_t = if let Some(h) = comp.box_half_extents_m {
            ray_aabb_hit(ray_o_body, ray_d_body, comp.pos_body_m, h)
        } else {
            ray_sphere_hit(ray_o_body, ray_d_body, comp.pos_body_m, comp.pick_radius_m.max(0.06))
        };
        if let Some(t) = hit_t {
            if t_solid.is_none_or(|cur| t < cur) {
                t_solid = Some(t);
            }
        }
    }
    t_solid
}

/// Depth-occluded / line-of-sight 3D component picking in spacecraft body frame.
/// Rejects any component whose nearest visible surface lies behind `t_solid + 0.02 m` (2 cm epsilon)
/// so hidden underside/far-side components (e.g. `vr900_engine` from +Z zenith) can NEVER be picked
/// through the solid hull.
pub fn pick_hardpoint(
    ray_o_body: [f64; 3],
    ray_d_body: [f64; 3],
    hp: &HardpointsFile,
    allow_internal_priority: bool,
) -> Option<String> {
    let t_solid = solid_hull_ray_hit(ray_o_body, ray_d_body, hp).unwrap_or(f64::INFINITY);
    let occl_eps = 0.02_f64; // 2 cm line-of-sight epsilon

    let mut best_ext_detail: Option<(f64, &str)> = None;
    let mut best_ext_face: Option<(f64, &str)> = None;
    let mut best_internal: Option<(f64, &str)> = None;

    for comp in &hp.components {
        let hit_t = if let Some(h) = comp.box_half_extents_m {
            let pad = 0.035;
            ray_aabb_hit(
                ray_o_body,
                ray_d_body,
                comp.pos_body_m,
                [h[0] + pad, h[1] + pad, h[2] + pad],
            )
        } else {
            ray_sphere_hit(
                ray_o_body,
                ray_d_body,
                comp.pos_body_m,
                (comp.pick_radius_m + 0.03).max(0.08),
            )
        };
        let Some(t) = hit_t else {
            continue;
        };

        if comp.internal {
            // Internal components are only pickable in F8 X-ray gizmo mode (allow_internal_priority).
            if allow_internal_priority && best_internal.is_none_or(|(bt, _)| t < bt) {
                best_internal = Some((t, comp.id.as_str()));
            }
            continue;
        }

        // Strict line-of-sight occlusion: reject any exterior component behind the opaque craft surface.
        if t > t_solid + occl_eps {
            continue;
        }

        if matches!(
            comp.category,
            ComponentCategory::MliFace | ComponentCategory::Radiator
        ) {
            if best_ext_face.is_none_or(|(bt, _)| t < bt) {
                best_ext_face = Some((t, comp.id.as_str()));
            }
        } else if best_ext_detail.is_none_or(|(bt, _)| t < bt) {
            best_ext_detail = Some((t, comp.id.as_str()));
        }
    }

    if allow_internal_priority {
        if let Some((_, id)) = best_internal {
            return Some(id.to_owned());
        }
    }
    match (best_ext_detail, best_ext_face) {
        (Some((td, id_d)), Some((tf, id_f))) => {
            if td <= tf + 0.06 {
                Some(id_d.to_owned())
            } else {
                Some(id_f.to_owned())
            }
        }
        (Some((_, id)), None) => Some(id.to_owned()),
        (None, Some((_, id))) => Some(id.to_owned()),
        (None, None) => None,
    }
}

/// Convenience helper: raycast from a screen pixel against the active flight's `CraftPackage`.
pub fn pick_component_at_screen_pos(
    screen_pos: Pos2,
    viewport_rect: Rect,
    flight: &LiveFlightSession,
    allow_internal_priority: bool,
) -> Option<String> {
    let pkg = flight.craft_package.as_ref()?;
    let (o_b, d_b) = screen_ray_body(
        screen_pos,
        viewport_rect,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
    )?;
    pick_hardpoint(o_b, d_b, &pkg.hardpoints, allow_internal_priority)
}

fn draw_wireframe_box_3d(
    painter: &egui::Painter,
    center: [f64; 3],
    half: [f64; 3],
    flight: &LiveFlightSession,
    viewport_rect: Rect,
    stroke: Stroke,
) {
    let mut corners = [None; 8];
    for i in 0..8 {
        let sx = if (i & 1) != 0 { 1.0 } else { -1.0 };
        let sy = if (i & 2) != 0 { 1.0 } else { -1.0 };
        let sz = if (i & 4) != 0 { 1.0 } else { -1.0 };
        let p = [
            center[0] + sx * half[0],
            center[1] + sy * half[1],
            center[2] + sz * half[2],
        ];
        corners[i] = project_body_point(
            p,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        )
        .map(|(pos, _)| pos);
    }
    const EDGES: [(usize, usize); 12] = [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7),
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (a, b) in EDGES {
        if let (Some(pa), Some(pb)) = (corners[a], corners[b]) {
            painter.line_segment([pa, pb], stroke);
        }
    }
}

fn draw_arrow_3d(
    painter: &egui::Painter,
    start_b: [f64; 3],
    dir_b: [f64; 3],
    len_m: f64,
    flight: &LiveFlightSession,
    viewport_rect: Rect,
    stroke: Stroke,
) {
    let dn = (dir_b[0] * dir_b[0] + dir_b[1] * dir_b[1] + dir_b[2] * dir_b[2])
        .sqrt()
        .max(1e-9);
    let u = [dir_b[0] / dn, dir_b[1] / dn, dir_b[2] / dn];
    let end_b = [
        start_b[0] + u[0] * len_m,
        start_b[1] + u[1] * len_m,
        start_b[2] + u[2] * len_m,
    ];
    let Some((p0, _)) = project_body_point(
        start_b,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) else {
        return;
    };
    let Some((p1, _)) = project_body_point(
        end_b,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) else {
        return;
    };
    painter.line_segment([p0, p1], stroke);
    let v = p1 - p0;
    let l = v.length();
    if l > 6.0 {
        let dir2 = v / l;
        let perp = Vec2::new(-dir2.y, dir2.x);
        let head = (l * 0.22).clamp(4.0, 9.0);
        let tip_l = p1 - dir2 * head + perp * (head * 0.45);
        let tip_r = p1 - dir2 * head - perp * (head * 0.45);
        painter.line_segment([p1, tip_l], stroke);
        painter.line_segment([p1, tip_r], stroke);
    }
}

fn draw_fov_cone_3d(
    painter: &egui::Painter,
    origin_b: [f64; 3],
    boresight_b: [f64; 3],
    fov_deg: f64,
    length_m: f64,
    flight: &LiveFlightSession,
    viewport_rect: Rect,
    color: Color32,
) {
    let b = DVec3::from_array(boresight_b).normalize_or_zero();
    if b.length_squared() < 1e-8 {
        return;
    }
    let up_ref = if b.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let t1 = b.cross(up_ref).normalize();
    let t2 = b.cross(t1).normalize();
    let half_rad = (fov_deg.clamp(4.0, 120.0) * 0.5).to_radians();
    let r = length_m * half_rad.tan();
    let base_center = DVec3::from_array(origin_b) + b * length_m;

    let Some((p_apex, _)) = project_body_point(
        origin_b,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) else {
        return;
    };

    const N: usize = 12;
    let mut ring: [Option<Pos2>; N] = [None; N];
    for (i, slot) in ring.iter_mut().enumerate() {
        let a = (i as f64 / N as f64) * std::f64::consts::TAU;
        let pt = base_center + (t1 * a.cos() + t2 * a.sin()) * r;
        *slot = project_body_point(
            pt.to_array(),
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        )
        .map(|(p, _)| p);
    }

    let stroke = Stroke::new(1.1, color);
    for i in 0..N {
        if let (Some(a), Some(b)) = (ring[i], ring[(i + 1) % N]) {
            painter.line_segment([a, b], stroke);
        }
        if i % 3 == 0 {
            if let Some(a) = ring[i] {
                painter.line_segment([p_apex, a], Stroke::new(0.9, color));
            }
        }
    }
}

/// Compact, readable gizmo label tag for F8 Hardpoints & Gizmos overlay.
fn compact_gizmo_tag(id: &str) -> String {
    match id {
        "tank_lox" | "tank_lox_main" => "LOX".to_owned(),
        "tank_lch4" | "tank_lch4_main" => "LCH4".to_owned(),
        "copv_he" | "copv_he_press" => "He".to_owned(),
        "tank_rcs_he" => "GHe".to_owned(),
        "rcs_q0" => "Q0".to_owned(),
        "rcs_q1" => "Q1".to_owned(),
        "rcs_q2" => "Q2".to_owned(),
        "rcs_q3" => "Q3".to_owned(),
        "lidar_trn" => "LiDAR".to_owned(),
        "radar_alt" => "Radar".to_owned(),
        "cam_hazard" => "HazCam".to_owned(),
        "cam_scalpss" => "SCALPSS".to_owned(),
        "st_a" | "star_tracker_a" => "ST-A".to_owned(),
        "st_b" | "star_tracker_b" => "ST-B".to_owned(),
        "rad_bus" | "radiator_aft" => "RAD-B".to_owned(),
        "rad_wing_stbd" => "RAD-W".to_owned(),
        "mli_stbd_dorsal" => "MLI+XD".to_owned(),
        "mli_stbd_ventral" => "MLI+XV".to_owned(),
        "mli_ventral_upper" => "MLI-YU".to_owned(),
        "mli_top" => "MLI+Z".to_owned(),
        "mli_aft" => "MLI-Z".to_owned(),
        other => other.to_owned(),
    }
}

/// Check if an exterior normal in body frame faces toward the camera (true = front hemisphere / visible).
fn faces_camera(
    pos_body: [f64; 3],
    normal_body: [f64; 3],
    flight: &LiveFlightSession,
) -> bool {
    let (be, bn, bu) = flight.last_craft_basis;
    let pw = [
        flight.last_craft_pos_mci[0] + be[0] * pos_body[0] + bn[0] * pos_body[1] + bu[0] * pos_body[2],
        flight.last_craft_pos_mci[1] + be[1] * pos_body[0] + bn[1] * pos_body[1] + bu[1] * pos_body[2],
        flight.last_craft_pos_mci[2] + be[2] * pos_body[0] + bn[2] * pos_body[1] + bu[2] * pos_body[2],
    ];
    let to_eye = DVec3::new(
        flight.last_eye_mci[0] - pw[0],
        flight.last_eye_mci[1] - pw[1],
        flight.last_eye_mci[2] - pw[2],
    )
    .normalize_or_zero();
    let nw = DVec3::new(
        be[0] * normal_body[0] + bn[0] * normal_body[1] + bu[0] * normal_body[2],
        be[1] * normal_body[0] + bn[1] * normal_body[1] + bu[1] * normal_body[2],
        be[2] * normal_body[0] + bn[2] * normal_body[1] + bu[2] * normal_body[2],
    )
    .normalize_or_zero();
    nw.dot(to_eye) > -0.12
}

/// Place a compact gizmo label with greedy 2D non-overlapping box avoidance + leader line.
fn place_decluttered_label(
    painter: &egui::Painter,
    placed: &mut Vec<Rect>,
    viewport_rect: Rect,
    anchor: Pos2,
    text: &str,
    font_size: f32,
    col: Color32,
    allow_drop: bool,
) {
    let char_w = font_size * 0.65;
    let box_w = (text.len() as f32 * char_w + 8.0).max(22.0);
    let box_h = font_size + 4.0;
    let offsets = [
        Vec2::new(12.0, -box_h * 0.5 - 3.0),
        Vec2::new(12.0, 6.0),
        Vec2::new(-box_w - 12.0, -box_h * 0.5 - 3.0),
        Vec2::new(-box_w - 12.0, 6.0),
        Vec2::new(-box_w * 0.5, -box_h - 14.0),
        Vec2::new(-box_w * 0.5, 14.0),
        Vec2::new(26.0, -box_h - 12.0),
        Vec2::new(-box_w - 26.0, -box_h - 12.0),
        Vec2::new(26.0, 16.0),
        Vec2::new(-box_w - 26.0, 16.0),
        Vec2::new(42.0, -box_h * 0.5),
        Vec2::new(-box_w - 42.0, -box_h * 0.5),
    ];
    let safe_vp = viewport_rect.shrink2(Vec2::new(8.0, 36.0));
    let mut chosen: Option<Rect> = None;
    for off in offsets {
        let r = Rect::from_min_size(anchor + off, Vec2::new(box_w, box_h));
        if !safe_vp.contains_rect(r) {
            continue;
        }
        let expanded = r.expand(4.0);
        if !placed.iter().any(|p| p.intersects(expanded)) {
            chosen = Some(r);
            break;
        }
    }
    let Some(r) = chosen.or_else(|| {
        if allow_drop {
            None
        } else {
            Some(Rect::from_min_size(
                anchor + Vec2::new(10.0, -box_h * 0.5),
                Vec2::new(box_w, box_h),
            ))
        }
    }) else {
        return;
    };
    placed.push(r);

    // Subtle dark pill backing + leader line back to anchor when shifted > 10 px.
    let nearest = Pos2::new(
        anchor.x.clamp(r.left(), r.right()),
        anchor.y.clamp(r.top(), r.bottom()),
    );
    if (nearest - anchor).length() > 8.0 {
        painter.line_segment(
            [anchor, nearest],
            Stroke::new(0.85, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 145)),
        );
    }
    painter.rect_filled(
        r,
        CornerRadius::same(1),
        Color32::from_rgba_unmultiplied(20, 22, 20, 185),
    );
    painter.text(
        Pos2::new(r.left() + 3.0, r.center().y),
        Align2::LEFT_CENTER,
        text,
        FontId::monospace(font_size),
        col,
    );
}

fn thermal_heatmap_color(t_k: f64) -> Color32 {
    let t = t_k.clamp(80.0, 460.0);
    if t < 160.0 {
        let u = ((t - 80.0) / 80.0) as f32;
        Color32::from_rgb(
            (58.0 + u * 30.0) as u8,
            (132.0 + u * 90.0) as u8,
            246,
        )
    } else if t < 270.0 {
        let u = ((t - 160.0) / 110.0) as f32;
        Color32::from_rgb(
            (88.0 + u * 32.0) as u8,
            (222.0 - u * 10.0) as u8,
            (246.0 - u * 110.0) as u8,
        )
    } else if t < 350.0 {
        let u = ((t - 270.0) / 80.0) as f32;
        Color32::from_rgb(
            (120.0 + u * 124.0) as u8,
            (212.0 - u * 44.0) as u8,
            (136.0 - u * 72.0) as u8,
        )
    } else {
        let u = ((t - 350.0) / 110.0) as f32;
        Color32::from_rgb(
            (244.0 + u * 11.0).min(255.0) as u8,
            (168.0 - u * 104.0).max(52.0) as u8,
            (64.0 - u * 20.0).max(40.0) as u8,
        )
    }
}

/// Render subtle 3D hover/selected wireframe highlights and optional debug overlays:
/// - `F8`: `Hardpoints & Gizmos` (outward RCS arrows, CoM, tanks, HGA, sensor FOVs, de-cluttered labels)
/// - `F6`: `Force / Torque Vectors` (main thrust, RCS net force/torque, CoM, gravity)
/// - `F7`: `Thermal Heatmap` (color-coded node wireframes & temperature badges)
#[allow(clippy::too_many_arguments)]
pub fn draw_3d_overlays(
    painter: &egui::Painter,
    viewport_rect: Rect,
    flight: &LiveFlightSession,
    show_hardpoint_gizmos: bool,
    show_force_torque_vectors: bool,
    show_thermal_overlay: bool,
    hovered_id: Option<&str>,
    selected_id: Option<&str>,
    selected_show_fov_cone: bool,
) {
    let Some(pkg) = flight.craft_package.as_ref() else {
        return;
    };

    // 1. Subtle 3D wireframe box highlight for hovered & selected components (always active).
    if let Some(hid) = hovered_id {
        if selected_id != Some(hid) {
            if let Some(comp) = pkg.hardpoints.find(hid) {
                let half = comp
                    .box_half_extents_m
                    .unwrap_or([comp.pick_radius_m; 3]);
                draw_wireframe_box_3d(
                    painter,
                    comp.pos_body_m,
                    half,
                    flight,
                    viewport_rect,
                    Stroke::new(1.3, Color32::from_rgba_unmultiplied(230, 174, 78, 195)),
                );
                if let Some((sp, _)) = project_body_point(
                    comp.pos_body_m,
                    flight.last_craft_pos_mci,
                    flight.last_craft_basis,
                    flight.last_eye_mci,
                    flight.last_view_proj,
                    viewport_rect,
                ) {
                    painter.text(
                        sp + Vec2::new(8.0, -8.0),
                        Align2::LEFT_BOTTOM,
                        format!("RMB: {}", comp.name),
                        FontId::monospace(10.0),
                        ACCENT_WARN,
                    );
                }
            }
        }
    }
    if let Some(sid) = selected_id {
        if let Some(comp) = pkg.hardpoints.find(sid) {
            let half = comp
                .box_half_extents_m
                .unwrap_or([comp.pick_radius_m; 3]);
            draw_wireframe_box_3d(
                painter,
                comp.pos_body_m,
                half,
                flight,
                viewport_rect,
                Stroke::new(1.8, Color32::from_rgba_unmultiplied(120, 212, 248, 240)),
            );
            if selected_show_fov_cone {
                if let Some(sdef) = pkg.systems.sensors.iter().find(|s| s.hardpoint_id == sid) {
                    draw_fov_cone_3d(
                        painter,
                        sdef.pos_body_m,
                        sdef.boresight_body,
                        sdef.fov_deg.max(12.0),
                        2.1,
                        flight,
                        viewport_rect,
                        Color32::from_rgba_unmultiplied(116, 232, 184, 210),
                    );
                } else if sid == pkg.systems.comms.hga_hardpoint_id {
                    let bore = flight
                        .sim
                        .vehicle_systems()
                        .map(|s| s.comms.hga_boresight_body)
                        .unwrap_or(pkg.systems.comms.hga_boresight_body);
                    draw_fov_cone_3d(
                        painter,
                        pkg.systems.comms.hga_pos_body_m,
                        bore,
                        pkg.systems.comms.beamwidth_3db_deg.max(8.0),
                        2.4,
                        flight,
                        viewport_rect,
                        Color32::from_rgba_unmultiplied(130, 198, 248, 210),
                    );
                }
            }
        }
    }

    let mut placed_labels: Vec<Rect> = Vec::with_capacity(40);

    // 2. F6 — Force / Torque Vector Overlay.
    if show_force_torque_vectors {
        let live_cg = flight
            .sim
            .vehicle_systems()
            .map(|s| s.mass_ledger.cg_body_m)
            .unwrap_or([0.0, 0.0, 0.12]);
        let telem = flight.current_telem();
        let thrust_n: f64 = telem.throttle * pkg.systems.engine.max_thrust_n;
        if let Some((sp, _)) = project_body_point(
            live_cg,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        ) {
            let c = Color32::from_rgb(112, 232, 138);
            painter.circle_stroke(sp, 7.0, Stroke::new(1.8, c));
            place_decluttered_label(painter, &mut placed_labels, viewport_rect, sp, "CoM", 9.5, c, false);
        }
        // Main engine thrust force vector (+Z body direction scaled by throttle).
        if thrust_n > 1.0 {
            let len_m = (0.7 + (thrust_n / 4_000.0) * 1.9).clamp(0.7, 2.8);
            draw_arrow_3d(
                painter,
                live_cg,
                [0.0, 0.0, 1.0],
                len_m,
                flight,
                viewport_rect,
                Stroke::new(2.2, Color32::from_rgb(248, 152, 66)),
            );
            if let Some((tip, _)) = project_body_point(
                [live_cg[0], live_cg[1], live_cg[2] + len_m],
                flight.last_craft_pos_mci,
                flight.last_craft_basis,
                flight.last_eye_mci,
                flight.last_view_proj,
                viewport_rect,
            ) {
                place_decluttered_label(
                    painter,
                    &mut placed_labels,
                    viewport_rect,
                    tip,
                    &format!("F_main {:.2} kN", thrust_n * 1e-3),
                    9.0,
                    Color32::from_rgb(248, 172, 92),
                    false,
                );
            }
        }
        // Net RCS force & torque vector from currently firing thrusters.
        let rcs_mask = flight.rcs_pulse.active_mask;
        let mut net_f = DVec3::ZERO;
        let mut net_tau = DVec3::ZERO;
        let cg_v = DVec3::from_array(live_cg);
        for (idx, th) in pkg.systems.rcs_thrusters.iter().enumerate() {
            if idx < 16 && ((rcs_mask >> idx) & 1) != 0 {
                let f = DVec3::from_array(th.thrust_dir_body) * th.max_thrust_n;
                let r = DVec3::from_array(th.pos_body_m) - cg_v;
                net_f += f;
                net_tau += r.cross(f);
            }
        }
        if net_f.length() > 0.1 {
            let d = net_f.normalize();
            let len = (0.5 + net_f.length() * 0.04).clamp(0.5, 2.0);
            draw_arrow_3d(
                painter,
                live_cg,
                d.to_array(),
                len,
                flight,
                viewport_rect,
                Stroke::new(2.0, Color32::from_rgb(108, 224, 248)),
            );
            if let Some((tip, _)) = project_body_point(
                (cg_v + d * len).to_array(),
                flight.last_craft_pos_mci,
                flight.last_craft_basis,
                flight.last_eye_mci,
                flight.last_view_proj,
                viewport_rect,
            ) {
                place_decluttered_label(
                    painter,
                    &mut placed_labels,
                    viewport_rect,
                    tip,
                    &format!("F_rcs {:.1} N", net_f.length()),
                    9.0,
                    Color32::from_rgb(108, 224, 248),
                    false,
                );
            }
        }
        if net_tau.length() > 0.1 {
            let d = net_tau.normalize();
            let len = (0.5 + net_tau.length() * 0.03).clamp(0.5, 1.8);
            draw_arrow_3d(
                painter,
                live_cg,
                d.to_array(),
                len,
                flight,
                viewport_rect,
                Stroke::new(1.8, Color32::from_rgb(220, 128, 246)),
            );
            if let Some((tip, _)) = project_body_point(
                (cg_v + d * len).to_array(),
                flight.last_craft_pos_mci,
                flight.last_craft_basis,
                flight.last_eye_mci,
                flight.last_view_proj,
                viewport_rect,
            ) {
                place_decluttered_label(
                    painter,
                    &mut placed_labels,
                    viewport_rect,
                    tip,
                    &format!("τ {:.1} N·m", net_tau.length()),
                    9.0,
                    Color32::from_rgb(220, 128, 246),
                    false,
                );
            }
        }
        // Gravity vector (downward in MCI projected into craft body frame).
        let (be, bn, bu) = flight.last_craft_basis;
        let g_mci = (-DVec3::from_array(flight.last_craft_pos_mci)).normalize_or_zero();
        let g_body = [
            g_mci.dot(DVec3::from_array(be)),
            g_mci.dot(DVec3::from_array(bn)),
            g_mci.dot(DVec3::from_array(bu)),
        ];
        draw_arrow_3d(
            painter,
            live_cg,
            g_body,
            1.25,
            flight,
            viewport_rect,
            Stroke::new(1.4, Color32::from_rgba_unmultiplied(180, 186, 194, 210)),
        );
    }

    // 3. F7 — Thermal Heatmap Overlay.
    if show_thermal_overlay {
        if let Some(sys) = flight.sim.vehicle_systems() {
            let thermal_anchors: &[(&str, ThermalNodeId, [f64; 3], [f64; 3])] = &[
                ("LOX", ThermalNodeId::LoxTank, [0.0, 0.25, 0.10], [0.35, 0.35, 0.55]),
                ("LCH4", ThermalNodeId::Lch4Tank, [0.0, -0.25, 0.10], [0.35, 0.35, 0.55]),
                ("He", ThermalNodeId::CopvHe, [0.32, 0.0, 0.65], [0.18, 0.18, 0.22]),
                ("AVIONICS", ThermalNodeId::AvionicsBay, [0.0, 0.0, 1.05], [0.36, 0.36, 0.22]),
                ("BAT", ThermalNodeId::BatteryPack, [-0.30, 0.0, 0.90], [0.20, 0.20, 0.18]),
                ("SOLAR", ThermalNodeId::SolarArrays, [0.0, 0.0, 1.72], [0.65, 0.65, 0.08]),
                ("VR900", ThermalNodeId::Vr900Chamber, pkg.systems.engine.exit_body_m, [0.24, 0.24, 0.34]),
                ("HULL", ThermalNodeId::OuterHullMli, [0.75, 0.0, 0.25], [0.16, 0.42, 0.65]),
            ];
            for &(lbl, node_id, pos, half) in thermal_anchors {
                let t_k = sys.thermal.temp_k(node_id);
                let col = thermal_heatmap_color(t_k);
                draw_wireframe_box_3d(
                    painter,
                    pos,
                    half,
                    flight,
                    viewport_rect,
                    Stroke::new(1.4, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 210)),
                );
                if let Some((sp, _)) = project_body_point(
                    pos,
                    flight.last_craft_pos_mci,
                    flight.last_craft_basis,
                    flight.last_eye_mci,
                    flight.last_view_proj,
                    viewport_rect,
                ) {
                    place_decluttered_label(
                        painter,
                        &mut placed_labels,
                        viewport_rect,
                        sp,
                        &format!("{lbl} {:.0}K", t_k),
                        9.0,
                        col,
                        true,
                    );
                }
            }
        }
    }

    if !show_hardpoint_gizmos {
        return;
    }

    // 4. F8 — Full `Hardpoints & Gizmos` 3D debug overlay (anchored 1:1 to hardpoints.toml / systems.toml,
    //    with outward-only RCS nozzles, back-hemisphere culling, and greedy label de-overlap).
    let rcs_mask = flight.rcs_pulse.active_mask;

    // 4a. RCS nozzle dots + outward plume/thrust arrows (light up brighter when firing).
    for (idx, th) in pkg.systems.rcs_thrusters.iter().enumerate() {
        let firing = idx < 16 && ((rcs_mask >> idx) & 1) != 0;
        let col = if firing {
            Color32::from_rgb(255, 216, 92)
        } else {
            Color32::from_rgba_unmultiplied(128, 214, 246, 215)
        };
        if let Some((sp, _)) = project_body_point(
            th.pos_body_m,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        ) {
            painter.circle_filled(sp, if firing { 3.6 } else { 2.4 }, col);
        }
        // Outward exhaust / nozzle vector is opposite the applied thrust force direction.
        let exhaust_dir = [
            -th.thrust_dir_body[0],
            -th.thrust_dir_body[1],
            -th.thrust_dir_body[2],
        ];
        draw_arrow_3d(
            painter,
            th.pos_body_m,
            exhaust_dir,
            if firing { 0.62 } else { 0.36 },
            flight,
            viewport_rect,
            Stroke::new(if firing { 2.0 } else { 1.2 }, col),
        );
    }
    for qcomp in pkg.hardpoints.by_category(ComponentCategory::RcsQuad) {
        let outward_hint = [qcomp.pos_body_m[0], qcomp.pos_body_m[1], 0.0];
        if !faces_camera(qcomp.pos_body_m, outward_hint, flight) {
            continue;
        }
        if let Some((sp, _)) = project_body_point(
            qcomp.pos_body_m,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        ) {
            place_decluttered_label(
                painter,
                &mut placed_labels,
                viewport_rect,
                sp,
                &compact_gizmo_tag(&qcomp.id),
                9.0,
                Color32::from_rgb(166, 224, 248),
                true,
            );
        }
    }

    // 4b. Live CoM (green crosshair) vs Dry CoM (muted grey) + internal tank centroid spheres.
    let dry_cg = [0.0, 0.0, pkg.manifest.z_dry_m];
    let live_cg = flight
        .sim
        .vehicle_systems()
        .map(|s| s.mass_ledger.cg_body_m)
        .unwrap_or([0.0, 0.0, 0.12]);
    if let Some((sp, _)) = project_body_point(
        live_cg,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) {
        let c = Color32::from_rgb(112, 232, 138);
        painter.circle_stroke(sp, 6.5, Stroke::new(1.6, c));
        painter.line_segment([sp + Vec2::new(-9.0, 0.0), sp + Vec2::new(9.0, 0.0)], Stroke::new(1.3, c));
        painter.line_segment([sp + Vec2::new(0.0, -9.0), sp + Vec2::new(0.0, 9.0)], Stroke::new(1.3, c));
        place_decluttered_label(painter, &mut placed_labels, viewport_rect, sp, "CoM", 9.5, c, false);
    }
    if let Some((sp, _)) = project_body_point(
        dry_cg,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) {
        let c = Color32::from_rgba_unmultiplied(180, 184, 190, 190);
        painter.circle_stroke(sp, 5.0, Stroke::new(1.1, c));
        place_decluttered_label(painter, &mut placed_labels, viewport_rect, sp, "DryCoM", 8.5, c, true);
    }
    for comp in pkg.hardpoints.components.iter().filter(|c| {
        matches!(c.category, ComponentCategory::Tank | ComponentCategory::Copv)
    }) {
        if let Some((sp, _)) = project_body_point(
            comp.pos_body_m,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        ) {
            let col = if comp.id.contains("lox") {
                Color32::from_rgba_unmultiplied(92, 196, 246, 215)
            } else if comp.id.contains("lch4") {
                Color32::from_rgba_unmultiplied(244, 154, 72, 215)
            } else {
                Color32::from_rgba_unmultiplied(198, 146, 236, 210)
            };
            painter.circle_stroke(sp, 7.5, Stroke::new(1.2, col));
            painter.circle_filled(sp, 2.2, col);
            place_decluttered_label(
                painter,
                &mut placed_labels,
                viewport_rect,
                sp,
                &compact_gizmo_tag(&comp.id),
                8.5,
                col,
                true,
            );
        }
    }

    // 4c. Main Engine nozzle + PRV vent arrows.
    draw_arrow_3d(
        painter,
        pkg.systems.engine.exit_body_m,
        [0.0, 0.0, -1.0],
        0.85,
        flight,
        viewport_rect,
        Stroke::new(1.6, Color32::from_rgb(246, 134, 72)),
    );
    for vent in pkg.hardpoints.by_category(ComponentCategory::VentPort) {
        if let Some(dir) = vent.dir_body {
            draw_arrow_3d(
                painter,
                vent.pos_body_m,
                dir,
                0.55,
                flight,
                viewport_rect,
                Stroke::new(1.3, Color32::from_rgb(210, 234, 246)),
            );
        }
    }

    // 4d. HGA boresight line + dish marker.
    let hga_pos = pkg.systems.comms.hga_pos_body_m;
    let hga_bore = pkg.systems.comms.hga_boresight_body;
    draw_arrow_3d(
        painter,
        hga_pos,
        hga_bore,
        1.45,
        flight,
        viewport_rect,
        Stroke::new(1.7, Color32::from_rgb(138, 196, 252)),
    );
    if let Some((sp, _)) = project_body_point(
        hga_pos,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) {
        painter.circle_stroke(sp, 5.0, Stroke::new(1.4, ACCENT_ICE));
        place_decluttered_label(painter, &mut placed_labels, viewport_rect, sp, "HGA", 9.0, ACCENT_ICE, false);
    }

    // 4e. Sensor FOV cones (LiDAR, Radar, Optical Cameras, Star Trackers) with front-face label filter.
    for s in &pkg.systems.sensors {
        if s.kind == sim::craft::SensorDefKind::Imu {
            continue;
        }
        let (col, len_m) = match s.kind {
            sim::craft::SensorDefKind::Lidar => (Color32::from_rgba_unmultiplied(102, 236, 152, 185), 1.6),
            sim::craft::SensorDefKind::Radar => (Color32::from_rgba_unmultiplied(92, 214, 242, 175), 1.8),
            sim::craft::SensorDefKind::OpticalCamera => (Color32::from_rgba_unmultiplied(242, 186, 86, 155), 1.3),
            sim::craft::SensorDefKind::StarTracker => (Color32::from_rgba_unmultiplied(204, 146, 248, 170), 1.3),
            sim::craft::SensorDefKind::Imu => continue,
        };
        draw_fov_cone_3d(
            painter,
            s.pos_body_m,
            s.boresight_body,
            s.fov_deg.max(10.0),
            len_m,
            flight,
            viewport_rect,
            col,
        );
        if faces_camera(s.pos_body_m, s.boresight_body, flight) {
            if let Some((sp, _)) = project_body_point(
                s.pos_body_m,
                flight.last_craft_pos_mci,
                flight.last_craft_basis,
                flight.last_eye_mci,
                flight.last_view_proj,
                viewport_rect,
            ) {
                place_decluttered_label(
                    painter,
                    &mut placed_labels,
                    viewport_rect,
                    sp,
                    &compact_gizmo_tag(&s.id),
                    8.5,
                    col,
                    true,
                );
            }
        }
    }

    // 4f. Solar panel outward normals.
    for sp_def in &pkg.systems.solar_panels {
        draw_arrow_3d(
            painter,
            sp_def.pos_body_m,
            sp_def.normal_body,
            0.70,
            flight,
            viewport_rect,
            Stroke::new(1.4, Color32::from_rgb(246, 212, 96)),
        );
    }

    // 4g. Subtle MLI / Radiator face tags (front-facing only, dropped if crowded) + landing footpad dots.
    for comp in &pkg.hardpoints.components {
        match comp.category {
            ComponentCategory::MliFace | ComponentCategory::Radiator => {
                if let Some(dir) = comp.dir_body {
                    if !faces_camera(comp.pos_body_m, dir, flight) {
                        continue;
                    }
                }
                if let Some((sp, _)) = project_body_point(
                    comp.pos_body_m,
                    flight.last_craft_pos_mci,
                    flight.last_craft_basis,
                    flight.last_eye_mci,
                    flight.last_view_proj,
                    viewport_rect,
                ) {
                    let col = if comp.category == ComponentCategory::Radiator {
                        Color32::from_rgba_unmultiplied(154, 216, 238, 195)
                    } else {
                        Color32::from_rgba_unmultiplied(228, 192, 118, 175)
                    };
                    painter.circle_filled(sp, 2.0, col);
                    place_decluttered_label(
                        painter,
                        &mut placed_labels,
                        viewport_rect,
                        sp,
                        &compact_gizmo_tag(&comp.id),
                        8.0,
                        col,
                        true,
                    );
                }
            }
            ComponentCategory::LandingGear => {
                if let Some((sp, _)) = project_body_point(
                    comp.pos_body_m,
                    flight.last_craft_pos_mci,
                    flight.last_craft_basis,
                    flight.last_eye_mci,
                    flight.last_view_proj,
                    viewport_rect,
                ) {
                    let col = Color32::from_rgba_unmultiplied(210, 214, 220, 185);
                    painter.circle_stroke(sp, 3.8, Stroke::new(1.1, col));
                }
            }
            _ => {}
        }
    }
}

fn component_health_and_fault(
    comp: &HardpointComponent,
    flight: &LiveFlightSession,
) -> (SubsystemHealth, Option<(FaultCommand, &'static str)>) {
    let Some(sys) = flight.sim.vehicle_systems() else {
        return (SubsystemHealth::Nominal, None);
    };
    match comp.category {
        ComponentCategory::RcsQuad => {
            let q = comp
                .id
                .chars()
                .last()
                .and_then(|c| c.to_digit(10))
                .unwrap_or(0)
                .min(3) as u8;
            let sid = match q {
                0 => SubsystemId::RcsQuad0,
                1 => SubsystemId::RcsQuad1,
                2 => SubsystemId::RcsQuad2,
                _ => SubsystemId::RcsQuad3,
            };
            (
                sys.health.get(sid),
                Some((FaultCommand::RcsQuadStuckOpen(q), "Inject Stuck Open")),
            )
        }
        ComponentCategory::MainEngine => (
            sys.health.get(SubsystemId::MainEngine),
            Some((FaultCommand::PlumbingSegmentLeak(2), "Inject Feed Leak")),
        ),
        ComponentCategory::Tank | ComponentCategory::VentPort => {
            if comp.id.contains("lch4") {
                (
                    sys.health.get(SubsystemId::CryoLch4),
                    Some((FaultCommand::StuckPrvOpen(ResourceId::Lch4), "Stuck PRV Open")),
                )
            } else if comp.id.contains("rcs") {
                (
                    sys.health.get(SubsystemId::RcsQuad0),
                    Some((FaultCommand::LatchValveLeak(0), "Inject Manifold Leak")),
                )
            } else {
                (
                    sys.health.get(SubsystemId::CryoLox),
                    Some((FaultCommand::StuckPrvOpen(ResourceId::Lox), "Stuck PRV Open")),
                )
            }
        }
        ComponentCategory::Copv => (
            sys.health.get(SubsystemId::Pressurization),
            Some((FaultCommand::PlumbingSegmentLeak(0), "Inject He Reg Leak")),
        ),
        ComponentCategory::Radiator | ComponentCategory::MliFace => (
            sys.health.get(SubsystemId::ThermalRadiator),
            Some((FaultCommand::RadiatorDamage(0.45), "Inject Micromet Hit")),
        ),
        ComponentCategory::Antenna => (
            sys.health.get(SubsystemId::CommsHga),
            Some((FaultCommand::HgaGimbalJam, "Inject HGA Jam")),
        ),
        ComponentCategory::Sensor => {
            let sk = if comp.id.contains("star") {
                SensorKind::StarTracker
            } else if comp.id.contains("imu") {
                SensorKind::Imu
            } else {
                SensorKind::AltimeterTrn
            };
            let sid = match sk {
                SensorKind::Imu => SubsystemId::SensorImu,
                SensorKind::StarTracker => SubsystemId::SensorStarTracker,
                SensorKind::AltimeterTrn => SubsystemId::SensorTrn,
            };
            (
                sys.health.get(sid),
                Some((FaultCommand::SensorDropout(sk), "Inject Dropout")),
            )
        }
        ComponentCategory::Avionics => {
            if comp.id.contains("bat") {
                (
                    sys.health.get(SubsystemId::EpsBattery),
                    Some((FaultCommand::BatteryStringDrop, "Drop Batt String")),
                )
            } else {
                (
                    SubsystemHealth::Nominal,
                    Some((FaultCommand::FccSeu, "Inject FCC SEU")),
                )
            }
        }
        ComponentCategory::LandingGear => (sys.health.get(SubsystemId::LandingGear), None),
        ComponentCategory::ReactionWheel => (
            SubsystemHealth::Nominal,
            Some((FaultCommand::ReactionWheelFail(0), "Fail RW Bearing")),
        ),
        ComponentCategory::Deployable => (
            SubsystemHealth::Nominal,
            Some((FaultCommand::DeployableJam(0), "Jam Mechanism")),
        ),
        _ => (SubsystemHealth::Nominal, None),
    }
}

fn health_badge_color(h: SubsystemHealth) -> (&'static str, Color32) {
    match h {
        SubsystemHealth::Nominal => ("NOMINAL", ACCENT_OK),
        SubsystemHealth::Degraded => ("DEGRADED", ACCENT_WARN),
        SubsystemHealth::Failed => ("FAILED", ACCENT_ERR),
        SubsystemHealth::Isolated => ("ISOLATED", ACCENT_ICE),
    }
}

/// Draw the draggable, pinnable KSP `zTheme` Component Inspector card for `selected_id`.
#[allow(clippy::too_many_arguments)]
pub fn draw_component_inspector(
    ctx: &egui::Context,
    screen_rect: Rect,
    flight: &mut LiveFlightSession,
    selected_id: &mut Option<String>,
    pinned: &mut bool,
    card_pos: &mut Option<Pos2>,
    fault_open: &mut bool,
    show_fov_cone: &mut bool,
    opacity: f32,
) {
    let Some(sid) = selected_id.clone() else {
        return;
    };
    let Some(pkg) = flight.craft_package.clone() else {
        return;
    };
    let Some(comp) = pkg.hardpoints.find(&sid).cloned() else {
        *selected_id = None;
        return;
    };

    let default_pos = card_pos.unwrap_or_else(|| {
        Pos2::new(
            (screen_rect.right() - 258.0).max(screen_rect.left() + 12.0),
            (screen_rect.top() + 86.0).min(screen_rect.bottom() - 320.0),
        )
    });
    let clamped_pos = Pos2::new(
        default_pos
            .x
            .clamp(screen_rect.left() + 6.0, (screen_rect.right() - 244.0).max(6.0)),
        default_pos
            .y
            .clamp(screen_rect.top() + 34.0, (screen_rect.bottom() - 160.0).max(34.0)),
    );

    let (health, fault_opt) = component_health_and_fault(&comp, flight);
    let (h_label, h_col) = health_badge_color(health);
    let mut close_clicked = false;

    let area_resp = egui::Area::new(egui::Id::new("ztheme_component_inspector"))
        .order(egui::Order::Foreground)
        .default_pos(clamped_pos)
        .movable(true)
        .constrain_to(screen_rect.shrink(4.0))
        .show(ctx, |ui| {
            Frame::NONE
                .fill(ztheme_body(opacity))
                .stroke(Stroke::new(1.0, ztheme_border()))
                .corner_radius(CornerRadius::same(2))
                .show(ui, |ui| {
                    ui.set_width(244.0);
                    ui.spacing_mut().item_spacing = Vec2::new(4.0, 2.0);

                    // 18 px zTheme header
                    let (hdr_rect, _) =
                        ui.allocate_exact_size(Vec2::new(244.0, 18.0), Sense::hover());
                    ui.painter()
                        .rect_filled(hdr_rect, CornerRadius::same(1), ztheme_header(opacity));
                    ui.painter().line_segment(
                        [hdr_rect.left_bottom(), hdr_rect.right_bottom()],
                        Stroke::new(1.0, ztheme_border()),
                    );
                    ui.painter().text(
                        Pos2::new(hdr_rect.left() + 6.0, hdr_rect.center().y),
                        Align2::LEFT_CENTER,
                        &comp.name,
                        FontId::proportional(11.0),
                        TEXT_HI,
                    );

                    // Pin & Close controls in header right
                    let close_rect = Rect::from_min_size(
                        Pos2::new(hdr_rect.right() - 18.0, hdr_rect.top() + 2.0),
                        Vec2::new(15.0, 14.0),
                    );
                    let pin_rect = Rect::from_min_size(
                        Pos2::new(hdr_rect.right() - 48.0, hdr_rect.top() + 2.0),
                        Vec2::new(27.0, 14.0),
                    );
                    let pin_r = ui.interact(pin_rect, ui.id().with("insp_pin"), Sense::click());
                    let cls_r = ui.interact(close_rect, ui.id().with("insp_cls"), Sense::click());
                    ui.painter().rect(
                        pin_rect,
                        CornerRadius::same(1),
                        if *pinned {
                            Color32::from_rgb(0x2E, 0x53, 0x6B)
                        } else {
                            Color32::from_rgb(0x36, 0x39, 0x3D)
                        },
                        Stroke::new(1.0, ztheme_border()),
                        StrokeKind::Inside,
                    );
                    ui.painter().text(
                        pin_rect.center(),
                        Align2::CENTER_CENTER,
                        "PIN",
                        FontId::monospace(8.5),
                        if *pinned { TEXT_HI } else { TEXT_MID },
                    );
                    ui.painter().text(
                        close_rect.center(),
                        Align2::CENTER_CENTER,
                        "×",
                        FontId::monospace(11.5),
                        if cls_r.hovered() { TEXT_HI } else { TEXT_MID },
                    );
                    if pin_r.clicked() {
                        *pinned = !*pinned;
                    }
                    if cls_r.clicked() {
                        close_clicked = true;
                    }

                    Frame::NONE
                        .inner_margin(Margin::symmetric(6, 5))
                        .show(ui, |ui| {
                            ui.set_width(232.0);
                            // Identity & Health row
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new(format!("{} · {}", comp.id, comp.category.label()))
                                        .monospace()
                                        .size(9.5)
                                        .color(TEXT_MID),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    ui.label(
                                        egui::RichText::new(h_label)
                                            .monospace()
                                            .strong()
                                            .size(9.5)
                                            .color(h_col),
                                    );
                                });
                            });

                            ui.separator();
                            // Geometry block (Phase 14a tabular LABEL | VALUE | UNIT | LIMIT | STAT)
                            let live_cg = flight
                                .sim
                                .vehicle_systems()
                                .map(|s| s.mass_ledger.cg_body_m)
                                .unwrap_or([0.0, 0.0, 0.12]);
                            let arm = ((comp.pos_body_m[0] - live_cg[0]).powi(2)
                                + (comp.pos_body_m[1] - live_cg[1]).powi(2)
                                + (comp.pos_body_m[2] - live_cg[2]).powi(2))
                            .sqrt();
                            crate::synoptics::draw_tabular_row(
                                ui,
                                "NODE",
                                Some(comp.gltf_node.as_str()),
                                "",
                                "",
                                "GLTF",
                                TEXT_MID,
                            );
                            let r_body = format!(
                                "{:+.2},{:+.2},{:+.2}",
                                comp.pos_body_m[0], comp.pos_body_m[1], comp.pos_body_m[2]
                            );
                            crate::synoptics::draw_tabular_row(
                                ui,
                                "R_BODY",
                                Some(r_body.as_str()),
                                "m",
                                "",
                                "NOM",
                                TEXT_HI,
                            );
                            if let Some(dir) = comp.dir_body {
                                let d_body = format!("{:+.2},{:+.2},{:+.2}", dir[0], dir[1], dir[2]);
                                crate::synoptics::draw_tabular_row(
                                    ui,
                                    "DIR",
                                    Some(d_body.as_str()),
                                    "",
                                    "UNIT",
                                    "NOM",
                                    ACCENT_ICE,
                                );
                            }
                            let arm_s = format!("{arm:.2}");
                            let mass_s = format!("{:.1}", comp.mass_kg);
                            crate::synoptics::draw_tabular_row(
                                ui,
                                "|R-RCOM|",
                                Some(arm_s.as_str()),
                                "m",
                                "",
                                "NOM",
                                TEXT_HI,
                            );
                            crate::synoptics::draw_tabular_row(
                                ui,
                                "MASS",
                                Some(mass_s.as_str()),
                                "kg",
                                "",
                                "NOM",
                                TEXT_HI,
                            );

                            ui.separator();
                            draw_live_rigging_rows(ui, &pkg, flight, &[]);
                            ui.separator();
                            // Live type-specific telemetry & interactive controls
                            draw_category_telemetry(
                                ui,
                                &comp,
                                &pkg,
                                flight,
                                show_fov_cone,
                                opacity,
                            );

                            // Hazard-walled FAULT INJ test-bench zone (segregated from flight controls)
                            ui.add_space(3.0);
                            let fi_resp = Frame::NONE
                                .fill(crate::theme::BG_PANEL)
                                .inner_margin(Margin::symmetric(5, 4))
                                .show(ui, |ui| {
                                    let drawer_lbl = if *fault_open {
                                        "v FAULT INJ [TEST BENCH]"
                                    } else {
                                        "> FAULT INJ [TEST BENCH]"
                                    };
                                    if ui
                                        .add(
                                            egui::Label::new(
                                                egui::RichText::new(drawer_lbl)
                                                    .monospace()
                                                    .size(9.0)
                                                    .color(crate::theme::HAZARD_YELLOW),
                                            )
                                            .sense(Sense::click()),
                                        )
                                        .clicked()
                                    {
                                        *fault_open = !*fault_open;
                                    }
                                    if *fault_open {
                                        ui.add_space(2.0);
                                        ui.horizontal(|ui| {
                                            if let Some((cmd, lbl)) = fault_opt {
                                                let btn_lbl = format!("INJECT: {lbl}");
                                                if mini_btn(ui, &btn_lbl, false, 142.0, 17.0, opacity).clicked() {
                                                    if let Some(sys) = flight.sim.vehicle_systems_mut() {
                                                        sys.inject_fault(cmd);
                                                    }
                                                }
                                            }
                                            if mini_btn(ui, "CLR ALL", false, 64.0, 17.0, opacity).clicked() {
                                                if let Some(sys) = flight.sim.vehicle_systems_mut() {
                                                    sys.inject_fault(FaultCommand::ClearAll);
                                                }
                                            }
                                        });
                                    }
                                });
                            crate::synoptics::paint_hazard_tape_border(ui.painter(), fi_resp.response.rect, 2.0);
                        });
                });
        });

    *card_pos = Some(area_resp.response.rect.min);
    if close_clicked {
        *selected_id = None;
    }
}


fn draw_live_rigging_rows(
    ui: &mut Ui,
    pkg: &CraftPackage,
    flight: &LiveFlightSession,
    filter: &[&str],
) {
    if pkg.rigging.joints.is_empty() {
        return;
    }
    let Some(sys) = flight.sim.vehicle_systems() else {
        return;
    };
    let hw = &sys.hardware;
    let mut legs = [0.0_f32; 6];
    for i in 0..6 {
        legs[i] = (sys.health.crush_core.stroke_frac[i] as f32) * 0.35;
    }
    ui.add_space(2.0);
    ui.label(egui::RichText::new("RIGGING").monospace().size(9.5).color(ACCENT_ICE));
    let mut shown = 0usize;
    for j in &pkg.rigging.joints {
        let hay = format!("{} {}", j.id, j.label).to_lowercase();
        if !filter.is_empty() && !filter.iter().any(|f| hay.contains(&f.to_lowercase())) {
            continue;
        }
        let (val, backlash, jammed) = if let Some(ref aid) = j.actuator_id {
            if let Some(idx) = hw.actuators.ids.iter().position(|id| id == aid) {
                let deg = hw.actuators.pos_rad[idx].to_degrees();
                let bl = hw.actuators.backlash_play_rad[idx].to_degrees().abs();
                let jam = (hw.actuators.fault_flags[idx] & FAULT_JAMMED_GEAR) != 0;
                (format!("{deg:+.2}°"), format!("{bl:.3}°"), jam)
            } else {
                (format!("{:.3}", j.home_value), "—".into(), false)
            }
        } else if let Some(li) = j.leg_index {
            let stroke = legs.get(li).copied().unwrap_or(0.0);
            (format!("{stroke:.4} m"), "—".into(), false)
        } else {
            continue;
        };
        let label = if j.label.is_empty() { j.id.as_str() } else { j.label.as_str() };
        kv_row(
            ui,
            label,
            &format!("{val} · bl {backlash} · {}", if jammed { "JAM" } else { "OK" }),
            if jammed { ACCENT_ERR } else { TEXT_HI },
        );
        shown += 1;
        if shown >= 6 {
            break;
        }
    }
}

fn draw_category_telemetry(
    ui: &mut Ui,
    comp: &HardpointComponent,
    pkg: &CraftPackage,
    flight: &mut LiveFlightSession,
    show_fov_cone: &mut bool,
    opacity: f32,
) {
    match comp.category {
        ComponentCategory::RcsQuad => {
            let q = comp
                .id
                .chars()
                .last()
                .and_then(|c| c.to_digit(10))
                .unwrap_or(0)
                .min(3) as usize;
            let q_mask = (flight.rcs_pulse.active_mask >> (q * 4)) & 0xF;
            let firing = q_mask != 0;
            let (valve_open, pulses, temp_k, rcs_kg, quad_thrust_n, quad_isp, torque_nm) = {
                let sys_opt = flight.sim.vehicle_systems();
                let valve_open = sys_opt
                    .map(|s| s.propulsion.rcs_quad_valves[q].is_passing())
                    .unwrap_or(true);
                let pulses = sys_opt
                    .map(|s| {
                        let base = q * 4;
                        (0..4)
                            .map(|k| s.propulsion.thruster_pulses.get(base + k).copied().unwrap_or(0))
                            .sum::<u64>()
                    })
                    .unwrap_or(0);
                let t_node = match q {
                    0 => ThermalNodeId::RcsQuad0,
                    1 => ThermalNodeId::RcsQuad1,
                    2 => ThermalNodeId::RcsQuad2,
                    _ => ThermalNodeId::RcsQuad3,
                };
                let temp_k = sys_opt.map(|s| s.thermal.temp_k(t_node)).unwrap_or(280.0);
                let rcs_kg = sys_opt.map(|s| s.propulsion.rcs_prop_kg).unwrap_or(14.0);
                let th_def = pkg.systems.rcs_thrusters.iter().find(|t| t.quad_index as usize == q);
                let f_n = th_def.map(|t| t.max_thrust_n).unwrap_or(22.0);
                let isp = sys_opt
                    .map(|s| s.propulsion.rcs_live_isp_s)
                    .or_else(|| th_def.map(|t| t.isp_s))
                    .unwrap_or(160.0);
                let cg = sys_opt
                    .map(|s| s.mass_ledger.cg_body_m)
                    .unwrap_or([0.0, 0.0, 0.12]);
                let arm = ((comp.pos_body_m[0] - cg[0]).powi(2)
                    + (comp.pos_body_m[1] - cg[1]).powi(2)
                    + (comp.pos_body_m[2] - cg[2]).powi(2))
                .sqrt();
                (
                    valve_open,
                    pulses,
                    temp_k,
                    rcs_kg,
                    f_n,
                    isp,
                    if firing { f_n * arm } else { 0.0 },
                )
            };
            kv_row(
                ui,
                "State / Valve",
                &format!(
                    "{} · {}",
                    if firing { "FIRING" } else { "IDLE" },
                    if valve_open { "OPEN" } else { "ISOL" }
                ),
                if firing {
                    ACCENT_WARN
                } else if valve_open {
                    ACCENT_OK
                } else {
                    ACCENT_ERR
                },
            );
            kv_row(
                ui,
                "Thrust / Isp",
                &format!("{:.1} N · {:.0} s", quad_thrust_n, quad_isp),
                TEXT_HI,
            );
            kv_row(ui, "Live Torque", &format!("{:.1} N·m", torque_nm), ACCENT_ICE);
            kv_row(
                ui,
                "Solenoid T / Pulses",
                &format!("{:.0} K · {}", temp_k, pulses),
                TEXT_HI,
            );
            let rcs_spec_lbl = flight
                .sim
                .vehicle_systems()
                .map(|s| format!("{} Left", s.propulsion.rcs_species.label()))
                .unwrap_or_else(|| "GHe Left".to_owned());
            kv_row(ui, &rcs_spec_lbl, &format!("{:.2} kg", rcs_kg), TEXT_HI);
            ui.horizontal(|ui| {
                if mini_btn(
                    ui,
                    if valve_open { "Isolate" } else { "Open Valve" },
                    !valve_open,
                    108.0,
                    18.0,
                    opacity,
                )
                .clicked()
                {
                    if let Some(sys) = flight.sim.vehicle_systems_mut() {
                        sys.set_rcs_quad_valve(q, !valve_open);
                    }
                }
                if mini_btn(ui, "Test Fire", firing, 108.0, 18.0, opacity).clicked() {
                    flight.test_fire_rcs_quad(q as u8);
                }
            });
        }
        ComponentCategory::MainEngine => {
            let thr = flight.effective_throttle();
            let gp = flight.tvc.pitch_rad.to_degrees();
            let gy = flight.tvc.yaw_rad.to_degrees();
            let (thrust_n, of_r, isp, bell_k, feed_k, ign_left, ign_max, starts, tvc_w, chilled, pc_bar, tc_k, c_star, eta_c, mdot) =
                if let Some(sys) = flight.sim.vehicle_systems() {
                    let comb = &sys.propulsion.last_combustion;
                    (
                        thr as f64 * sys.propulsion.main_max_thrust_n * sys.propulsion.thrust_derate_factor,
                        sys.propulsion.live_of_ratio,
                        comb.isp_s.max(sys.propulsion.main_isp_s * 0.5),
                        sys.thermal.temp_k(ThermalNodeId::Vr900Chamber),
                        sys.propulsion.feedline_temp_k,
                        sys.propulsion.igniters_remaining,
                        sys.propulsion.igniters_max,
                        sys.health.wear.engine_ignitions,
                        sys.eps.tvc_actuation_w,
                        sys.propulsion.is_chilled(),
                        sys.propulsion.chamber_pressure_bar,
                        comb.t_chamber_k,
                        comb.c_star_m_s,
                        comb.eta_c_star,
                        sys.propulsion.last_main_mdot_kg_s,
                    )
                } else {
                    (
                        thr as f64 * pkg.systems.engine.max_thrust_n,
                        pkg.systems.engine.nominal_of_ratio,
                        pkg.systems.engine.isp_s,
                        290.0,
                        105.0,
                        pkg.systems.engine.igniters_initial,
                        pkg.systems.engine.igniters_initial,
                        0,
                        0.0,
                        true,
                        0.0,
                        3450.0,
                        1825.0,
                        0.97,
                        0.0,
                    )
                };
            kv_row(
                ui,
                "Throttle / Thrust",
                &format!("{:.0}% · {:.2} kN", thr * 100.0, thrust_n / 1000.0),
                if thr > 0.01 { ACCENT_WARN } else { TEXT_HI },
            );
            kv_row(ui, "O/F · Isp · ṁ", &format!("{:.2} · {:.0}s · {:.2}kg/s", of_r, isp, mdot), TEXT_HI);
            kv_row(ui, "CEA Pc / Tc", &format!("{:.1} bar · {:.0} K", pc_bar, tc_k), ACCENT_ICE);
            kv_row(ui, "c* / η_c*", &format!("{:.0} m/s · {:.1}%", c_star, eta_c * 100.0), TEXT_MID);
            kv_row(
                ui,
                "TVC P/Y · Draw",
                &format!("{:+.1}°/{:+.1}° · {:.0} W", gp, gy, tvc_w),
                ACCENT_ICE,
            );
            kv_row(
                ui,
                "Bell / Inj T",
                &format!("{:.0} K / {:.0} K", bell_k, feed_k),
                if chilled { ACCENT_OK } else { ACCENT_WARN },
            );
            kv_row(
                ui,
                "Igniters / Starts",
                &format!("{}/{} · {} burns", ign_left, ign_max, starts),
                TEXT_HI,
            );
            if let Some(sys) = flight.sim.vehicle_systems() {
                let cause = if sys.propulsion.ignition_failure_cause != sim::systems::IgnitionFailureCause::None {
                    sys.propulsion.ignition_failure_cause.label()
                } else {
                    sys.propulsion.last_burn_reason.as_str()
                };
                let ign_col = if sys.propulsion.ignition_failure_cause != sim::systems::IgnitionFailureCause::None {
                    ACCENT_WARN
                } else {
                    ACCENT_ICE
                };
                kv_row(ui, "Ignition State", sys.propulsion.ignition_state.label(), ign_col);
                kv_row(ui, "Failure Cause", cause, ign_col);
            }
            if !chilled {
                if mini_btn(ui, "Start Feedline Chilldown", false, 220.0, 18.0, opacity).clicked() {
                    if let Some(sys) = flight.sim.vehicle_systems_mut() {
                        sys.command_chilldown(true);
                    }
                }
            }
        }
        ComponentCategory::Tank | ComponentCategory::Copv | ComponentCategory::VentPort => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if comp.id.contains("copv") {
                    kv_row(
                        ui,
                        "COPV He Mass",
                        &format!("{:.3} kg", sys.propulsion.pressurization.copv_he_kg),
                        TEXT_HI,
                    );
                    kv_row(
                        ui,
                        "Pressure / Reg",
                        &format!(
                            "{:.1} bar -> {:.2} bar",
                            sys.propulsion.pressurization.copv_pressure_bar,
                            sys.propulsion.pressurization.regulator_target_bar
                        ),
                        ACCENT_ICE,
                    );
                    kv_row(
                        ui,
                        "COPV Temp",
                        &format!("{:.1} K", sys.thermal.temp_k(ThermalNodeId::CopvHe)),
                        TEXT_HI,
                    );
                    let reg_open = sys.propulsion.pressurization.regulator_valve.is_passing();
                    if mini_btn(
                        ui,
                        if reg_open { "Isolate He Reg" } else { "Open He Reg" },
                        !reg_open,
                        220.0,
                        18.0,
                        opacity,
                    )
                    .clicked()
                    {
                        if let Some(sys_m) = flight.sim.vehicle_systems_mut() {
                            sys_m.set_he_regulator_valve(!reg_open);
                        }
                    }
                } else if comp.id.contains("rcs") {
                    kv_row(
                        ui,
                        "Cold-Gas He",
                        &format!("{:.2} kg", sys.propulsion.rcs_prop_kg),
                        TEXT_HI,
                    );
                    kv_row(
                        ui,
                        "Leaked Total",
                        &format!("{:.3} kg", sys.plumbing.total_leaked_kg),
                        if sys.plumbing.total_leaked_kg > 1e-4 {
                            ACCENT_WARN
                        } else {
                            ACCENT_OK
                        },
                    );
                } else {
                    let is_lch4 = comp.id.contains("lch4");
                    let t = if is_lch4 {
                        &sys.propulsion.lch4
                    } else {
                        &sys.propulsion.lox
                    };
                    let q_in = if is_lch4 {
                        sys.thermal.q_in_lch4_w
                    } else {
                        sys.thermal.q_in_lox_w
                    };
                    let fill_pct = t.fill_fraction() * 100.0;
                    let t_sat = t.species.t_sat_k(t.pressure_bar);
                    let slosh_pct = sys.propulsion.slosh.energy_frac * 100.0;
                    let prv_open = t.prv_open;
                    let manual_vent = t.manual_vent;
                    let resid = t.residual_trapped_kg;
                    let boil_kgh = t.boiloff_rate_kg_s * 3600.0;
                    let liq = t.liquid_kg;
                    let vap = t.vapor_kg;
                    let p_bar = t.pressure_bar;
                    let temp_k = t.temp_k;
                    let species_lbl = if is_lch4 { "LCH4" } else { "LOX" };

                    kv_row(
                        ui,
                        &format!("{species_lbl} Liq / Vap"),
                        &format!("{:.1} / {:.2} kg ({:.0}%)", liq, vap, fill_pct),
                        TEXT_HI,
                    );
                    kv_row(
                        ui,
                        "P · T/Tsat",
                        &format!("{:.2}b · {:.1}/{:.1}K", p_bar, temp_k, t_sat),
                        if prv_open { ACCENT_WARN } else { ACCENT_ICE },
                    );
                    kv_row(
                        ui,
                        "Boiloff / Q_in",
                        &format!("{:.3} kg/h · {:.1} W", boil_kgh, q_in),
                        TEXT_HI,
                    );
                    kv_row(
                        ui,
                        "Residual / Slosh",
                        &format!("{:.1} kg · {:.0}%", resid, slosh_pct),
                        TEXT_MID,
                    );
                    kv_row(
                        ui,
                        "PRV Status",
                        if prv_open { "VENTING" } else { "SEATED" },
                        if prv_open { ACCENT_WARN } else { ACCENT_OK },
                    );
                    if mini_btn(
                        ui,
                        if manual_vent { "Stop PRV Vent" } else { "Manual PRV Vent" },
                        manual_vent,
                        220.0,
                        18.0,
                        opacity,
                    )
                    .clicked()
                    {
                        if let Some(sys_m) = flight.sim.vehicle_systems_mut() {
                            if is_lch4 {
                                sys_m.propulsion.lch4.manual_vent = !manual_vent;
                            } else {
                                sys_m.propulsion.lox.manual_vent = !manual_vent;
                            }
                        }
                    }
                }
            }
        }
        ComponentCategory::SolarPanel => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if let Some(pt) = sys
                    .eps
                    .panel_telemetry
                    .iter()
                    .find(|p| p.id == comp.id)
                    .or_else(|| sys.eps.panel_telemetry.first())
                {
                    let temp_derate = (1.0 - 0.0042 * (pt.temp_k - 298.15)).clamp(0.65, 1.15) * 100.0;
                    kv_row(
                        ui,
                        "Output / Area",
                        &format!("{:.1} W · {:.2} m²", pt.power_w, pt.area_m2),
                        if pt.power_w > 5.0 { ACCENT_OK } else { ACCENT_WARN },
                    );
                    kv_row(
                        ui,
                        "cos(θ) / Shadow",
                        &format!("{:.3} · {:.0}%", pt.cos_theta, pt.self_shadow_frac * 100.0),
                        ACCENT_ICE,
                    );
                    kv_row(
                        ui,
                        "Dust Loss",
                        &format!("{:.1}%", pt.dust_loss_frac * 100.0),
                        if pt.dust_loss_frac > 0.05 { ACCENT_WARN } else { TEXT_HI },
                    );
                    kv_row(
                        ui,
                        "Cell T / η_T",
                        &format!("{:.1} K · {:.0}%", pt.temp_k, temp_derate),
                        TEXT_HI,
                    );
                }
            }
        }
        ComponentCategory::MliFace | ComponentCategory::Radiator => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if let Some(face) = sys
                    .thermal
                    .faces
                    .iter()
                    .find(|f| f.hardpoint_id == comp.id)
                    .or_else(|| sys.thermal.faces.first())
                {
                    kv_row(
                        ui,
                        "Area · α_s / ε_IR",
                        &format!("{:.2} m² · {:.2}/{:.2}", face.area_m2, face.alpha_solar, face.eps_ir),
                        TEXT_HI,
                    );
                    kv_row(
                        ui,
                        "Surface Temp",
                        &format!("{:.1} K", face.temp_k),
                        if face.temp_k > 380.0 || face.temp_k < 120.0 {
                            ACCENT_WARN
                        } else {
                            ACCENT_OK
                        },
                    );
                    kv_row(
                        ui,
                        "Solar / Lunar W",
                        &format!(
                            "{:+.1} / {:+.1} W",
                            face.q_solar_w,
                            face.q_lunar_ir_w + face.q_lunar_albedo_w
                        ),
                        ACCENT_ICE,
                    );
                    kv_row(
                        ui,
                        "Rad / Dust",
                        &format!("-{:.1} W · {:.1}%", face.q_rad_w, sys.thermal.dust_coating_frac * 100.0),
                        TEXT_MID,
                    );
                }
            }
        }
        ComponentCategory::Antenna => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                let is_hga = comp.id == pkg.systems.comms.hga_hardpoint_id;
                let gain = if is_hga {
                    sys.comms.hga_gain_dbi
                } else {
                    sys.comms.lga_gain_dbi
                };
                kv_row(
                    ui,
                    "Dish / Gain",
                    &format!(
                        "{:.2} m · {:.1} dBi",
                        if is_hga { sys.comms.dish_diameter_m } else { 0.08 },
                        gain
                    ),
                    TEXT_HI,
                );
                kv_row(
                    ui,
                    "Err / Gimbal",
                    &format!(
                        "{:.1}° · ({:+.0}°,{:+.0}°)",
                        sys.comms.pointing_error_deg, sys.comms.gimbal_az_deg, sys.comms.gimbal_el_deg
                    ),
                    if sys.comms.hga_gimbal_limited || sys.comms.hga_gimbal_jammed {
                        ACCENT_WARN
                    } else {
                        ACCENT_ICE
                    },
                );
                let mask_str = if sys.comms.earth_occulted {
                    "MOON OCCULT"
                } else if sys.comms.hga_body_masked {
                    "BODY MASKED"
                } else if sys.comms.hga_gimbal_limited {
                    "GIMBAL LIM"
                } else {
                    "CLEAR LOS"
                };
                kv_row(
                    ui,
                    "LOS Status",
                    mask_str,
                    if mask_str == "CLEAR LOS" {
                        ACCENT_OK
                    } else {
                        ACCENT_WARN
                    },
                );
                kv_row(
                    ui,
                    "SNR / Bitrate",
                    &format!("{:.1} dB · {:.0} kbps", sys.comms.snr_db, sys.comms.downlink_kbps),
                    TEXT_HI,
                );
                kv_row(
                    ui,
                    "Tx Power",
                    &format!("{:.0} W ({})", sys.comms.tx_mode.power_w(), sys.comms.tx_mode.short_label()),
                    TEXT_MID,
                );
                if is_hga {
                    if mini_btn(ui, "Show Beam Cone", *show_fov_cone, 220.0, 17.0, opacity).clicked() {
                        *show_fov_cone = !*show_fov_cone;
                    }
                }
            }
        }
        ComponentCategory::Sensor => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if let Some(rf) = sys.sensors.rangefinders.iter().find(|r| r.hardpoint_id == comp.id) {
                    let rng = rf
                        .slant_range_m
                        .map(|m| {
                            if m > 1000.0 {
                                format!("{:.2} km", m * 0.001)
                            } else {
                                format!("{:.1} m", m)
                            }
                        })
                        .unwrap_or_else(|| "NO RETURN".to_owned());
                    kv_row(
                        ui,
                        "Return / Range",
                        &format!("{} ({})", rng, rf.status),
                        if rf.has_return { ACCENT_OK } else { ACCENT_WARN },
                    );
                    kv_row(
                        ui,
                        "Off-Nadir / FOV",
                        &format!("{:.1}° · {:.0}°", rf.off_nadir_deg, rf.fov_deg),
                        ACCENT_ICE,
                    );
                    kv_row(
                        ui,
                        "Noise / Max Rng",
                        &format!("±{:.2} m · {:.1} km", rf.noise_sigma_m, rf.max_range_m * 0.001),
                        TEXT_MID,
                    );
                } else if let Some(st) = sys.sensors.star_trackers.iter().find(|s| s.hardpoint_id == comp.id) {
                    kv_row(
                        ui,
                        "Lock / Blind",
                        st.blind_reason.as_deref().unwrap_or(if st.valid { "LOCKED" } else { "OFF" }),
                        if st.valid { ACCENT_OK } else { ACCENT_WARN },
                    );
                    kv_row(
                        ui,
                        "Sun / Limb Sep",
                        &format!("{:.1}° / {:.1}°", st.sun_angle_deg, st.limb_angle_deg),
                        ACCENT_ICE,
                    );
                    kv_row(ui, "FOV", &format!("{:.0}°", st.fov_deg), TEXT_MID);
                } else if let Some(cam) = sys.sensors.cameras.iter().find(|c| c.hardpoint_id == comp.id) {
                    kv_row(
                        ui,
                        "Status",
                        cam.blind_reason.as_deref().unwrap_or(if cam.powered { "IMAGING" } else { "OFF" }),
                        if !cam.blinded && cam.powered { ACCENT_OK } else { ACCENT_WARN },
                    );
                    kv_row(
                        ui,
                        "Sun Angle / FOV",
                        &format!("{:.1}° · {:.0}°", cam.sun_angle_deg, cam.fov_deg),
                        ACCENT_ICE,
                    );
                    kv_row(
                        ui,
                        "SSR Data Rate",
                        &format!("{:.0} kbps", cam.active_data_kbps),
                        TEXT_HI,
                    );
                } else {
                    // IMU
                    let a = sys.sensors.imu.lever_arm_accel_body_m_s2;
                    let amag = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
                    kv_row(
                        ui,
                        "Drift / Bias",
                        &format!("{:.4}° · {:.3}°/h", sys.sensors.imu.drift_deg, sys.sensors.imu.gyro_bias_deg_h),
                        if sys.sensors.imu.healthy { ACCENT_OK } else { ACCENT_ERR },
                    );
                    kv_row(ui, "Lever Accel", &format!("{:.4} m/s²", amag), ACCENT_ICE);
                }
                if mini_btn(ui, "Show FOV Cone", *show_fov_cone, 220.0, 17.0, opacity).clicked() {
                    *show_fov_cone = !*show_fov_cone;
                }
            }
        }
        ComponentCategory::LandingGear => {
            let leg_idx = comp
                .id
                .chars()
                .last()
                .and_then(|c| c.to_digit(10))
                .unwrap_or(0)
                .min(5) as usize;
            let contacts = flight.sim.last_telem.footpad_contacts;
            if let Some(sys) = flight.sim.vehicle_systems() {
                let stroke = sys.health.crush_core.stroke_frac[leg_idx] * 100.0;
                let peak_f = sys.health.crush_core.peak_leg_force_n[leg_idx];
                let peak_g = sys.health.crush_core.peak_g_load;
                let q_cond = sys.thermal.footpad_cond_q_w;
                kv_row(
                    ui,
                    "Contact",
                    if contacts > 0 { "TOUCHDOWN" } else { "STOWED/AIR" },
                    if contacts > 0 { ACCENT_OK } else { TEXT_MID },
                );
                kv_row(
                    ui,
                    "Crush-Core",
                    &format!("{:.1}% stroke", stroke),
                    if stroke > 10.0 { ACCENT_WARN } else { ACCENT_OK },
                );
                kv_row(
                    ui,
                    "Peak F / G",
                    &format!("{:.0} N · {:.2} g", peak_f, peak_g),
                    TEXT_HI,
                );
                kv_row(
                    ui,
                    "Regolith Cond Q",
                    &format!("{:+.2} W", q_cond),
                    ACCENT_ICE,
                );
            }
        }
        ComponentCategory::Avionics => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if comp.id.contains("bat") {
                    let b = &sys.eps.battery;
                    kv_row(
                        ui,
                        "SoC / Energy",
                        &format!("{:.1}% · {:.0} Wh", b.soc * 100.0, b.stored_wh()),
                        if b.soc < 0.2 { ACCENT_WARN } else { ACCENT_OK },
                    );
                    kv_row(
                        ui,
                        "V_term / I / R_int",
                        &format!("{:.2} V · {:.1} A · {:.0} mΩ", b.bus_voltage_v, b.current_a, b.r_int_ohm * 1000.0),
                        ACCENT_ICE,
                    );
                    kv_row(
                        ui,
                        "Temp / Cycles",
                        &format!("{:.1} K · {:.2} cyc", b.temp_k, b.equivalent_cycles),
                        TEXT_HI,
                    );
                    let tie_closed = sys
                        .eps
                        .breakers
                        .get(&PowerBranchId::BusTie)
                        .map(|br| br.closed)
                        .unwrap_or(true);
                    if mini_btn(
                        ui,
                        if tie_closed { "Open Bus Tie" } else { "Close Bus Tie" },
                        !tie_closed,
                        220.0,
                        18.0,
                        opacity,
                    )
                    .clicked()
                    {
                        if let Some(sys_m) = flight.sim.vehicle_systems_mut() {
                            sys_m.set_breaker(PowerBranchId::BusTie, !tie_closed);
                        }
                    }
                } else {
                    let active_fcc = sys.avionics.active_fcc_id().to_owned();
                    let slew = sys.avionics.actuator_slew_scale * 100.0;
                    let cpu_a = sys.avionics.fcc_strings.first().map(|f| f.cpu_load_pct).unwrap_or(0.0);
                    let cpu_b = sys.avionics.fcc_strings.get(1).map(|f| f.cpu_load_pct).unwrap_or(0.0);
                    let seus: u32 = sys.avionics.fcc_strings.iter().map(|f| f.seu_count).sum();
                    kv_row(ui, "Active FCC", &active_fcc, ACCENT_OK);
                    kv_row(ui, "CPU A / B", &format!("{:.0}% / {:.0}%", cpu_a, cpu_b), TEXT_HI);
                    kv_row(
                        ui,
                        "Actuator Slew",
                        &format!("{:.0}% · {} SEU", slew, seus),
                        if slew < 90.0 { ACCENT_WARN } else { ACCENT_ICE },
                    );
                }
            }
        }
        ComponentCategory::ReactionWheel => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if let Some(rw) = sys.avionics.reaction_wheels.iter().find(|r| r.hardpoint_id == comp.id) {
                    kv_row(
                        ui,
                        "Momentum / Sat",
                        &format!("{:+.2} N·m·s ({:.0}%)", rw.momentum_nms, rw.saturation_frac() * 100.0),
                        if rw.saturated { ACCENT_WARN } else { ACCENT_OK },
                    );
                    kv_row(
                        ui,
                        "Torque / Power",
                        &format!("{:+.2} N·m · {:.1} W", rw.commanded_torque_nm, rw.power_w),
                        ACCENT_ICE,
                    );
                }
            }
        }
        ComponentCategory::Deployable => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                if let Some((idx, dep)) = sys
                    .avionics
                    .deployables
                    .iter()
                    .enumerate()
                    .find(|(_, d)| d.hardpoint_id == comp.id)
                {
                    let deployed = dep.deployed;
                    let stuck = dep.stuck;
                    let prog = dep.deploy_progress * 100.0;
                    kv_row(
                        ui,
                        "State",
                        if stuck {
                            "STUCK"
                        } else if deployed {
                            "DEPLOYED"
                        } else {
                            "STOWED"
                        },
                        if stuck { ACCENT_ERR } else { ACCENT_OK },
                    );
                    kv_row(ui, "Progress", &format!("{:.0}%", prog), TEXT_HI);
                    if !deployed && !stuck {
                        if mini_btn(ui, "Deploy", false, 220.0, 18.0, opacity).clicked() {
                            if let Some(sys_m) = flight.sim.vehicle_systems_mut() {
                                sys_m.avionics.trigger_deploy(idx);
                            }
                        }
                    }
                }
            }
        }
        ComponentCategory::Payload | ComponentCategory::TransferPort => {
            if let Some(sys) = flight.sim.vehicle_systems() {
                kv_row(ui, "Payload Bus", &format!("{:.1} W", sys.eps.payload_power_w), TEXT_HI);
                kv_row(
                    ui,
                    "SSR Buffer",
                    &format!("{:.1} / {:.0} MB", sys.ssr.used_mb(), sys.ssr.capacity_mb),
                    ACCENT_ICE,
                );
            }
        }
        _ => {}
    }

    // Phase 13: live rigging.toml joint state for engine bell / HGA / solar / legs.
    let filter: &[&str] = match comp.category {
        ComponentCategory::MainEngine => &["tvc", "gimbal", "bell", "engine"],
        ComponentCategory::Antenna => &["hga", "antenna", "sada", "gimbal"],
        ComponentCategory::SolarPanel => &["sada", "solar", "array"],
        ComponentCategory::LandingGear => &["leg", "strut", "crush", "gear"],
        _ => &[],
    };
    if matches!(
        comp.category,
        ComponentCategory::MainEngine
            | ComponentCategory::Antenna
            | ComponentCategory::SolarPanel
            | ComponentCategory::LandingGear
    ) {
        draw_live_rigging_rows(ui, pkg, flight, filter);
    }
}

#[cfg(test)]
mod phase9_occlusion_tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn phase9_occluded_picking_blocks_engine_from_zenith_and_picks_from_nadir() {
        let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
        let im3_dir = manifest_dir.join("../../crafts/nova_c");
        let pkg = CraftPackage::load_from_dir(&im3_dir).expect("load nova_c");

        // 1. Ray from +Z zenith aiming straight through the solid bus toward vr900_engine [0, 0.031, -1.435]
        let pick_zenith = pick_hardpoint([0.0, 0.031, 6.0], [0.0, 0.0, -1.0], &pkg.hardpoints, false);
        assert_ne!(
            pick_zenith.as_deref(),
            Some("vr900_engine"),
            "engine bell must NEVER be picked through the solid hull from +Z zenith (got {pick_zenith:?})"
        );

        // 2. Synthetic bus-only check: aiming from +Z through solid opaque hull toward vr900_engine with no top panel returns None
        let mut bus_only = pkg.hardpoints.clone();
        bus_only.components.retain(|c| c.id != "sp_top" && c.id != "hga_dish" && !matches!(c.category, ComponentCategory::MliFace));
        // Add an internal tank that defines the opaque bus core blocking +Z -> -Z
        let pick_blocked = pick_hardpoint([0.0, 0.031, 6.0], [0.0, 0.0, -1.0], &bus_only, false);
        assert_eq!(
            pick_blocked, None,
            "ray from +Z aiming through opaque bus core toward vr900_engine must return None"
        );

        // 3. Ray from -Z nadir aiming straight up at vr900_engine picks it cleanly
        let pick_nadir = pick_hardpoint([0.0, 0.031, -6.0], [0.0, 0.0, 1.0], &pkg.hardpoints, false);
        assert_eq!(
            pick_nadir.as_deref(),
            Some("vr900_engine"),
            "ray from -Z nadir must pick vr900_engine cleanly"
        );
    }
}

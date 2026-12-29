//! Phase 6 — 3D Model-Anchored Component Picking, Hover/Selected Wireframe Highlight,
//! `Hardpoints & Gizmos` Debug Overlay, and Draggable/Pinnable KSP `zTheme` Component Inspector.

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, StrokeKind,
    Ui, Vec2,
};
use glam::{DVec3, Mat4, Vec3, Vec4};
use sim::craft::{ComponentCategory, CraftPackage, HardpointComponent, HardpointsFile};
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

/// Raycast in body frame against `hardpoints.toml` component bounding boxes / spheres.
/// Prefers closer exterior components (small pods/sensors/antennas prioritized over broad hull faces),
/// falling back to internal tanks/avionics when clicking through the bus or when `allow_internal_priority` is true.
pub fn pick_hardpoint(
    ray_o_body: [f64; 3],
    ray_d_body: [f64; 3],
    hp: &HardpointsFile,
    allow_internal_priority: bool,
) -> Option<String> {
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
            if best_internal.is_none_or(|(bt, _)| t < bt) {
                best_internal = Some((t, comp.id.as_str()));
            }
        } else if matches!(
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

    if let Some((_, id)) = best_ext_detail {
        return Some(id.to_owned());
    }
    if allow_internal_priority {
        if let Some((_, id)) = best_internal {
            return Some(id.to_owned());
        }
    }
    if let Some((_, id)) = best_ext_face {
        return Some(id.to_owned());
    }
    best_internal.map(|(_, id)| id.to_owned())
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

/// Render subtle 3D hover/selected wireframe highlights and (when enabled) the
/// `Hardpoints & Gizmos` 3D debug overlay directly onto the flight viewport.
pub fn draw_3d_overlays(
    painter: &egui::Painter,
    viewport_rect: Rect,
    flight: &LiveFlightSession,
    show_hardpoint_gizmos: bool,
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

    if !show_hardpoint_gizmos {
        return;
    }

    // 2. Full `Hardpoints & Gizmos` 3D debug overlay (anchored 1:1 to hardpoints.toml / systems.toml).
    let rcs_mask = flight.rcs_pulse.active_mask;

    // 2a. RCS nozzle dots + outward plume/thrust arrows (light up brighter when firing).
    for (idx, th) in pkg.systems.rcs_thrusters.iter().enumerate() {
        let firing = idx < 16 && ((rcs_mask >> idx) & 1) != 0;
        let col = if firing {
            Color32::from_rgb(255, 216, 92)
        } else {
            Color32::from_rgba_unmultiplied(128, 214, 246, 210)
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
            if firing { 0.62 } else { 0.34 },
            flight,
            viewport_rect,
            Stroke::new(if firing { 2.0 } else { 1.15 }, col),
        );
    }
    for qcomp in pkg.hardpoints.by_category(ComponentCategory::RcsQuad) {
        if let Some((sp, _)) = project_body_point(
            qcomp.pos_body_m,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        ) {
            painter.text(
                sp + Vec2::new(6.0, -5.0),
                Align2::LEFT_BOTTOM,
                &qcomp.id,
                FontId::monospace(9.5),
                Color32::from_rgb(166, 224, 248),
            );
        }
    }

    // 2b. Live CoM (green crosshair) vs Dry CoM (muted grey) + internal tank centroid spheres.
    let dry_cg = [0.0, 0.0, pkg.manifest.z_dry_m];
    let live_cg = flight
        .sim
        .vehicle_systems()
        .map(|s| s.mass_ledger.cg_body_m)
        .unwrap_or([0.0, 0.0, 0.12]);
    if let Some((sp, _)) = project_body_point(
        dry_cg,
        flight.last_craft_pos_mci,
        flight.last_craft_basis,
        flight.last_eye_mci,
        flight.last_view_proj,
        viewport_rect,
    ) {
        let c = Color32::from_rgba_unmultiplied(180, 184, 190, 190);
        painter.circle_stroke(sp, 5.5, Stroke::new(1.1, c));
        painter.text(
            sp + Vec2::new(7.0, 6.0),
            Align2::LEFT_TOP,
            "Dry CoM",
            FontId::monospace(9.0),
            c,
        );
    }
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
        painter.text(
            sp + Vec2::new(9.0, -6.0),
            Align2::LEFT_BOTTOM,
            "CoM",
            FontId::monospace(10.0),
            c,
        );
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
                Color32::from_rgba_unmultiplied(92, 196, 246, 200)
            } else if comp.id.contains("lch4") {
                Color32::from_rgba_unmultiplied(244, 154, 72, 200)
            } else {
                Color32::from_rgba_unmultiplied(198, 146, 236, 195)
            };
            painter.circle_stroke(sp, 8.0, Stroke::new(1.2, col));
            painter.circle_filled(sp, 2.2, col);
            painter.text(
                sp + Vec2::new(9.0, 0.0),
                Align2::LEFT_CENTER,
                &comp.id,
                FontId::monospace(9.0),
                col,
            );
        }
    }

    // 2c. Main Engine nozzle + PRV vent arrows.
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

    // 2d. HGA boresight line + dish marker.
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
        painter.text(
            sp + Vec2::new(7.0, -6.0),
            Align2::LEFT_BOTTOM,
            "HGA",
            FontId::monospace(9.5),
            ACCENT_ICE,
        );
    }

    // 2e. Sensor FOV cones (LiDAR, Radar, Optical Cameras, Star Trackers).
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
        if let Some((sp, _)) = project_body_point(
            s.pos_body_m,
            flight.last_craft_pos_mci,
            flight.last_craft_basis,
            flight.last_eye_mci,
            flight.last_view_proj,
            viewport_rect,
        ) {
            painter.text(
                sp + Vec2::new(4.0, 4.0),
                Align2::LEFT_TOP,
                &s.id,
                FontId::monospace(8.5),
                col,
            );
        }
    }

    // 2f. Solar panel outward normals.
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

    // 2g. Subtle MLI / Radiator face tags + landing footpad dots.
    for comp in &pkg.hardpoints.components {
        match comp.category {
            ComponentCategory::MliFace | ComponentCategory::Radiator => {
                if let Some((sp, _)) = project_body_point(
                    comp.pos_body_m,
                    flight.last_craft_pos_mci,
                    flight.last_craft_basis,
                    flight.last_eye_mci,
                    flight.last_view_proj,
                    viewport_rect,
                ) {
                    let col = if comp.category == ComponentCategory::Radiator {
                        Color32::from_rgba_unmultiplied(154, 216, 238, 180)
                    } else {
                        Color32::from_rgba_unmultiplied(228, 192, 118, 155)
                    };
                    painter.circle_filled(sp, 2.0, col);
                    painter.text(
                        sp + Vec2::new(4.0, -3.0),
                        Align2::LEFT_BOTTOM,
                        &comp.id,
                        FontId::monospace(8.0),
                        col,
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
                            // Geometry block
                            let live_cg = flight
                                .sim
                                .vehicle_systems()
                                .map(|s| s.mass_ledger.cg_body_m)
                                .unwrap_or([0.0, 0.0, 0.12]);
                            let arm = ((comp.pos_body_m[0] - live_cg[0]).powi(2)
                                + (comp.pos_body_m[1] - live_cg[1]).powi(2)
                                + (comp.pos_body_m[2] - live_cg[2]).powi(2))
                            .sqrt();
                            kv_row(ui, "Node", &comp.gltf_node, TEXT_MID);
                            kv_row(
                                ui,
                                "r_body",
                                &format!(
                                    "({:+.2},{:+.2},{:+.2}) m",
                                    comp.pos_body_m[0], comp.pos_body_m[1], comp.pos_body_m[2]
                                ),
                                TEXT_HI,
                            );
                            if let Some(dir) = comp.dir_body {
                                kv_row(
                                    ui,
                                    "dir",
                                    &format!("({:+.2},{:+.2},{:+.2})", dir[0], dir[1], dir[2]),
                                    ACCENT_ICE,
                                );
                            }
                            kv_row(
                                ui,
                                "|r-r_com| / m",
                                &format!("{:.2} m / {:.1} kg", arm, comp.mass_kg),
                                TEXT_HI,
                            );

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

                            // Collapsed-by-default Fault Injection drawer
                            ui.add_space(2.0);
                            ui.separator();
                            let drawer_lbl = if *fault_open {
                                "▾ Fault Injection"
                            } else {
                                "▸ Fault Injection"
                            };
                            if ui
                                .add(
                                    egui::Label::new(
                                        egui::RichText::new(drawer_lbl)
                                            .monospace()
                                            .size(9.5)
                                            .color(ACCENT_WARN),
                                    )
                                    .sense(Sense::click()),
                                )
                                .clicked()
                            {
                                *fault_open = !*fault_open;
                            }
                            if *fault_open {
                                ui.horizontal(|ui| {
                                    if let Some((cmd, lbl)) = fault_opt {
                                        if mini_btn(ui, lbl, false, 134.0, 17.0, opacity).clicked() {
                                            if let Some(sys) = flight.sim.vehicle_systems_mut() {
                                                sys.inject_fault(cmd);
                                            }
                                        }
                                    }
                                    if mini_btn(ui, "Repair", false, 78.0, 17.0, opacity).clicked() {
                                        if let Some(sys) = flight.sim.vehicle_systems_mut() {
                                            sys.inject_fault(FaultCommand::ClearAll);
                                        }
                                    }
                                });
                            }
                        });
                });
        });

    *card_pos = Some(area_resp.response.rect.min);
    if close_clicked {
        *selected_id = None;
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
                let isp = th_def.map(|t| t.isp_s).unwrap_or(160.0);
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
            let (thrust_n, of_r, isp, bell_k, feed_k, ign_left, ign_max, starts, tvc_w, chilled) =
                if let Some(sys) = flight.sim.vehicle_systems() {
                    (
                        thr as f64 * sys.propulsion.main_max_thrust_n * sys.propulsion.thrust_derate_factor,
                        sys.propulsion.live_of_ratio,
                        sys.propulsion.main_isp_s,
                        sys.thermal.temp_k(ThermalNodeId::Vr900Chamber),
                        sys.propulsion.feedline_temp_k,
                        sys.propulsion.igniters_remaining,
                        sys.propulsion.igniters_max,
                        sys.health.wear.engine_ignitions,
                        sys.eps.tvc_actuation_w,
                        sys.propulsion.is_chilled(),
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
                    )
                };
            kv_row(
                ui,
                "Throttle / Thrust",
                &format!("{:.0}% · {:.2} kN", thr * 100.0, thrust_n / 1000.0),
                if thr > 0.01 { ACCENT_WARN } else { TEXT_HI },
            );
            kv_row(ui, "O/F · Isp", &format!("{:.2} · {:.0} s", of_r, isp), TEXT_HI);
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
    }
}

//! Shared X-Plane 12-inspired aerospace UI theme, palette, and texture helpers.

use std::path::PathBuf;

use egui::{
    Color32, ColorImage, CornerRadius, Mesh, Pos2, Rect, Shape, Stroke, TextureHandle,
    TextureOptions, Vec2,
};

/// Desaturated charcoal-slate translucent panel surface (`rgba(16, 21, 28, 0.88)`).
pub const PANEL_BG: Color32 = Color32::from_rgba_premultiplied(14, 18, 25, 224);
/// Slightly denser dark panel for nested tables and dropdown bars.
pub const PANEL_BG_DARK: Color32 = Color32::from_rgba_premultiplied(10, 14, 18, 232);
/// Matte card surface inside vehicle grid.
pub const CARD_BG: Color32 = Color32::from_rgba_premultiplied(21, 26, 34, 238);
/// Matte card hover surface.
pub const CARD_BG_HOVER: Color32 = Color32::from_rgba_premultiplied(27, 35, 44, 245);
/// Subtle 1 px hairline border (`rgba(255, 255, 255, 0.12)`).
pub const HAIRLINE: Color32 = Color32::from_rgba_premultiplied(31, 31, 31, 31);
/// Stronger hairline for hovered or focused controls.
pub const HAIRLINE_STRONG: Color32 = Color32::from_rgba_premultiplied(64, 64, 64, 64);
/// Single restrained instrument steel-blue accent (`#1E7BB8`).
pub const ACCENT: Color32 = Color32::from_rgb(0x1E, 0x7B, 0xB8);
/// Accent hover state (`#268CCE`).
pub const ACCENT_HOVER: Color32 = Color32::from_rgb(0x26, 0x8C, 0xCE);
/// Darker pressed/active fill for primary accent buttons on mouse-down.
pub const ACCENT_PRESSED: Color32 = Color32::from_rgb(0x10, 0x52, 0x80);
/// Darker pressed/active fill for standard dark-glass buttons on mouse-down.
pub const BUTTON_PRESSED_BG: Color32 = Color32::from_rgb(10, 14, 21);
/// Subtle shifted highlight border on mouse-down.
pub const BUTTON_PRESSED_BORDER: Color32 = Color32::from_rgb(76, 168, 228);
/// Translucent steel-blue wash for selected rows/cards.
pub const ACCENT_SOFT: Color32 = Color32::from_rgba_premultiplied(6, 25, 38, 52);
/// Primary off-white text (`#EAECEF`).
pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(0xEA, 0xEC, 0xEF);
/// Muted secondary text (`#8E98A4`).
pub const TEXT_MUTED: Color32 = Color32::from_rgb(0x8E, 0x98, 0xA4);
/// Dim tertiary label text.
pub const TEXT_DIM: Color32 = Color32::from_rgb(0x64, 0x6E, 0x7A);
/// Active status indicator green (restrained).
pub const STATUS_ACTIVE: Color32 = Color32::from_rgb(0x5A, 0xB8, 0x82);
/// Deep space backdrop fallback fill.
pub const SPACE_BG: Color32 = Color32::from_rgb(6, 9, 13);

/// Sharp aerospace corner radius (`2 px`).
pub const RADIUS: CornerRadius = CornerRadius::same(2);

/// Apply the restrained dark charcoal-slate aerospace visuals to `egui`.
pub fn apply_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.window_corner_radius = RADIUS;
    visuals.menu_corner_radius = RADIUS;
    visuals.panel_fill = SPACE_BG;
    visuals.window_fill = PANEL_BG;
    visuals.window_stroke = Stroke::new(1.0_f32, HAIRLINE);
    visuals.extreme_bg_color = Color32::from_rgb(10, 14, 19);
    visuals.faint_bg_color = Color32::from_rgba_unmultiplied(255, 255, 255, 8);
    visuals.override_text_color = Some(TEXT_PRIMARY);
    visuals.selection.bg_fill = ACCENT;
    visuals.selection.stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);

    let set_widget = |w: &mut egui::style::WidgetVisuals, bg: Color32, border: Color32, fg: Color32| {
        w.bg_fill = bg;
        w.weak_bg_fill = bg;
        w.bg_stroke = Stroke::new(1.0_f32, border);
        w.fg_stroke = Stroke::new(1.0_f32, fg);
        w.corner_radius = RADIUS;
        w.expansion = 0.0_f32;
    };

    set_widget(&mut visuals.widgets.noninteractive, PANEL_BG_DARK, HAIRLINE, TEXT_MUTED);
    set_widget(&mut visuals.widgets.inactive, CARD_BG, HAIRLINE, TEXT_PRIMARY);
    set_widget(&mut visuals.widgets.hovered, CARD_BG_HOVER, HAIRLINE_STRONG, TEXT_PRIMARY);
    set_widget(&mut visuals.widgets.active, BUTTON_PRESSED_BG, BUTTON_PRESSED_BORDER, TEXT_PRIMARY);
    visuals.widgets.active.bg_stroke = Stroke::new(1.25_f32, BUTTON_PRESSED_BORDER);
    visuals.widgets.active.expansion = -0.5_f32;
    set_widget(&mut visuals.widgets.open, CARD_BG_HOVER, ACCENT, TEXT_PRIMARY);

    visuals.widgets.noninteractive.corner_radius = RADIUS;
    visuals.slider_trailing_fill = true;

    ctx.set_visuals(visuals);
}

/// Paint a smooth vertex-colored vertical gradient filling `rect`.
pub fn add_vertical_gradient(
    painter: &egui::Painter,
    rect: Rect,
    top_color: Color32,
    bottom_color: Color32,
) {
    let mut mesh = Mesh::default();
    let idx = mesh.vertices.len() as u32;
    mesh.colored_vertex(rect.left_top(), top_color);
    mesh.colored_vertex(rect.right_top(), top_color);
    mesh.colored_vertex(rect.right_bottom(), bottom_color);
    mesh.colored_vertex(rect.left_bottom(), bottom_color);
    mesh.add_triangle(idx, idx + 1, idx + 2);
    mesh.add_triangle(idx, idx + 2, idx + 3);
    painter.add(Shape::mesh(mesh));
}

/// Paint a fallback dark lunar-horizon backdrop when local photos are absent.
pub fn paint_fallback_space(painter: &egui::Painter, rect: Rect) {
    add_vertical_gradient(
        painter,
        rect,
        Color32::from_rgb(5, 7, 11),
        Color32::from_rgb(15, 20, 29),
    );
    let arc_center = Pos2::new(rect.center().x, rect.bottom() + rect.height() * 1.15_f32);
    let arc_radius = rect.height() * 1.28_f32;
    painter.circle_filled(arc_center, arc_radius, Color32::from_rgb(10, 13, 18));
    painter.circle_stroke(
        arc_center,
        arc_radius,
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(190, 202, 220, 38)),
    );
}

/// Paint a cover-fit (aspect-fill) texture without stretching.
pub fn paint_cover_texture(
    painter: &egui::Painter,
    rect: Rect,
    texture: &TextureHandle,
    focus_x: f32,
    focus_y: f32,
    zoom: f32,
    alpha: f32,
) {
    let uv = cover_fit_uv(rect.size(), texture.size_vec2(), zoom, focus_x, focus_y);
    let tint = Color32::from_rgba_unmultiplied(
        255,
        255,
        255,
        (alpha.clamp(0.0_f32, 1.0_f32) * 255.0_f32) as u8,
    );
    painter.image(texture.id(), rect, uv, tint);
}

/// Compute a cover-fit UV rect matching `boot.rs`.
pub fn cover_fit_uv(viewport: Vec2, image: Vec2, zoom: f32, focus_x: f32, focus_y: f32) -> Rect {
    if viewport.x <= 0.0_f32 || viewport.y <= 0.0_f32 || image.x <= 0.0_f32 || image.y <= 0.0_f32
    {
        return Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0_f32, 1.0_f32));
    }

    let vp_aspect = viewport.x / viewport.y;
    let img_aspect = image.x / image.y;
    let (mut u_span, mut v_span) = if vp_aspect > img_aspect {
        (1.0_f32, img_aspect / vp_aspect)
    } else {
        (vp_aspect / img_aspect, 1.0_f32)
    };

    let safe_zoom = zoom.max(1.0_f32);
    u_span /= safe_zoom;
    v_span /= safe_zoom;

    let u0 = (1.0_f32 - u_span) * focus_x.clamp(0.0_f32, 1.0_f32);
    let v0 = (1.0_f32 - v_span) * focus_y.clamp(0.0_f32, 1.0_f32);
    Rect::from_min_max(Pos2::new(u0, v0), Pos2::new(u0 + u_span, v0 + v_span))
}

/// Load a local JPEG/PNG asset relative to common workspace roots.
pub fn load_local_texture(
    ctx: &egui::Context,
    local_path: &str,
    cache_key: &str,
) -> Option<TextureHandle> {
    let candidates = [
        PathBuf::from(local_path),
        PathBuf::from("..").join(local_path),
        PathBuf::from("../..").join(local_path),
    ];

    let path = candidates.into_iter().find(|p| p.is_file())?;
    let bytes = std::fs::read(path).ok()?;
    let decoded = image::load_from_memory(&bytes).ok()?;
    let rgba = decoded.to_rgba8();
    let size = [rgba.width() as usize, rgba.height() as usize];
    let color_image = ColorImage::from_rgba_unmultiplied(size, rgba.as_raw());
    Some(ctx.load_texture(cache_key, color_image, TextureOptions::LINEAR))
}

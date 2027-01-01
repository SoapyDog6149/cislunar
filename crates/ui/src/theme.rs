//! Aerospace mission-critical quiet-dark HMI theme, PolarSys B612 cockpit typography,
//! verified WCAG / NASA-STD-3001 Appendix F.5.10.f color tokens, and texture helpers.

use std::path::PathBuf;
use std::sync::OnceLock;

use egui::{
    Color32, ColorImage, CornerRadius, FontData, FontDefinitions, FontFamily, Mesh, Pos2, Rect,
    Shadow, Shape, Stroke, TextureHandle, TextureOptions, Vec2,
};

// ---------------------------------------------------------------------------
// Phase 14a Quiet-Dark Surface & Hairline Tokens (docs/HMI_DESIGN_SPEC.md §3.1)
// ---------------------------------------------------------------------------

/// Primary matte near-black synoptic & window body canvas (`#0A0E14`).
pub const BG_VOID: Color32 = Color32::from_rgb(0x0A, 0x0E, 0x14);
/// Recessed secondary table / schematic / trend-strip surface (`#10161F`).
pub const BG_PANEL: Color32 = Color32::from_rgb(0x10, 0x16, 0x1F);
/// Window title strip & section header bar (`#161E2B`).
pub const BG_HEADER: Color32 = Color32::from_rgb(0x16, 0x1E, 0x2B);
/// Flat rectangular interactive button surface (`#1B2432`).
pub const BG_CONTROL: Color32 = Color32::from_rgb(0x1B, 0x24, 0x32);
/// Button hover fill (`#243042`).
pub const BG_CONTROL_HOVER: Color32 = Color32::from_rgb(0x24, 0x30, 0x42);
/// Pressed / latched recessed control fill (`#0E131B`).
pub const BG_CONTROL_PRESSED: Color32 = Color32::from_rgb(0x0E, 0x13, 0x1B);
/// Standard 1.0 px crisp hairline border (`#2A3546`).
pub const BORDER_HAIRLINE: Color32 = Color32::from_rgb(0x2A, 0x35, 0x46);
/// Active / focused / selected 1.0-1.5 px border (`#46566E`).
pub const BORDER_STRONG: Color32 = Color32::from_rgb(0x46, 0x56, 0x6E);

// ---------------------------------------------------------------------------
// Phase 14a Semantic & Typography Tokens (all >= 6.00:1 vs #0A0E14 / #10161F)
// ---------------------------------------------------------------------------

/// Primary crisp neutral off-white (`#E6ECF2`, 16.25:1 vs BG_VOID).
pub const LABEL_WHITE: Color32 = Color32::from_rgb(0xE6, 0xEC, 0xF2);
/// Muted secondary parameter label text (`#A8B5C4`, 9.28:1 vs BG_VOID).
pub const TEXT_SECONDARY: Color32 = Color32::from_rgb(0xA8, 0xB5, 0xC4);
/// Tertiary / unavailable / unselectable gray (`#8594A6`, 6.25:1 vs BG_VOID).
pub const DIM_NEUTRAL: Color32 = Color32::from_rgb(0x85, 0x94, 0xA6);
/// Level 3 WARN / Emergency / Failed / SSPC TRIP (`#FF5C5C`, 6.39:1 vs BG_VOID).
pub const WARN_RED: Color32 = Color32::from_rgb(0xFF, 0x5C, 0x5C);
/// Level 2 CAUT / off-nominal / OVRD (`#F2B632`, 10.60:1 vs BG_VOID).
pub const CAUT_AMBER: Color32 = Color32::from_rgb(0xF2, 0xB6, 0x32);
/// Level 1 ADV indicator (`#F2B632`, paired with hollow square + [ADV] tag).
pub const ADV_AMBER: Color32 = CAUT_AMBER;
/// Amber XX invalid / stale / unpowered data (`#F2B632`, never show 0.0 as healthy).
pub const XX_AMBER: Color32 = CAUT_AMBER;
/// Muted confirmed nominal active path / closed valve / healthy bus (`#45C486`, 8.74:1).
pub const NOM_GREEN: Color32 = Color32::from_rgb(0x45, 0xC4, 0x86);
/// Pending ECAM/eProc ITEM .. ACTION lines, commanded setpoints, separated units (`#56CCF2`, 10.42:1).
pub const ACT_CYAN: Color32 = Color32::from_rgb(0x56, 0xCC, 0xF2);
/// Phase-inhibit banners (DESCENT INHIB, BURN INHIB, SAFE MODE LATCH) (`#E274FF`, 7.53:1).
pub const INHIB_MAGENTA: Color32 = Color32::from_rgb(0xE2, 0x74, 0xFF);
/// NASA Appendix F 45-deg diagonal hazard-tape yellow (`#F5C400`, 11.77:1 vs BG_VOID).
pub const HAZARD_YELLOW: Color32 = Color32::from_rgb(0xF5, 0xC4, 0x00);

// ---------------------------------------------------------------------------
// Backwards-Compatible Screen Aliases (mapped cleanly to quiet-dark tokens)
// ---------------------------------------------------------------------------

pub const PANEL_BG: Color32 = Color32::from_rgba_premultiplied(10, 14, 20, 242);
pub const PANEL_BG_DARK: Color32 = Color32::from_rgba_premultiplied(16, 22, 31, 246);
pub const CARD_BG: Color32 = BG_CONTROL;
pub const CARD_BG_HOVER: Color32 = BG_CONTROL_HOVER;
pub const HAIRLINE: Color32 = BORDER_HAIRLINE;
pub const HAIRLINE_STRONG: Color32 = BORDER_STRONG;
pub const ACCENT: Color32 = Color32::from_rgb(0x2B, 0x5C, 0x7A);
pub const ACCENT_HOVER: Color32 = Color32::from_rgb(0x38, 0x74, 0x99);
pub const ACCENT_PRESSED: Color32 = Color32::from_rgb(0x1D, 0x40, 0x56);
pub const BUTTON_PRESSED_BG: Color32 = BG_CONTROL_PRESSED;
pub const BUTTON_PRESSED_BORDER: Color32 = BORDER_STRONG;
pub const ACCENT_SOFT: Color32 = Color32::from_rgba_premultiplied(22, 34, 48, 180);
pub const TEXT_PRIMARY: Color32 = LABEL_WHITE;
pub const TEXT_MUTED: Color32 = TEXT_SECONDARY;
pub const TEXT_DIM: Color32 = DIM_NEUTRAL;
pub const STATUS_ACTIVE: Color32 = NOM_GREEN;
pub const SPACE_BG: Color32 = BG_VOID;

/// Sharp 2 px corner radius ceiling (zero pill buttons).
pub const RADIUS: CornerRadius = CornerRadius::same(2);
pub const RADIUS_NONE: CornerRadius = CornerRadius::ZERO;

/// Translucent quiet-dark window body fill respecting user opacity slider.
#[inline]
pub fn body_bg(opacity: f32) -> Color32 {
    let a = (opacity.clamp(0.72, 0.98) * 255.0).round() as u8;
    Color32::from_rgba_unmultiplied(0x0A, 0x0E, 0x14, a)
}

/// Translucent quiet-dark recessed panel fill.
#[inline]
pub fn panel_bg(opacity: f32) -> Color32 {
    let a = ((opacity + 0.03).clamp(0.76, 0.99) * 255.0).round() as u8;
    Color32::from_rgba_unmultiplied(0x10, 0x16, 0x1F, a)
}

/// Translucent quiet-dark window/section header fill.
#[inline]
pub fn header_bg(opacity: f32) -> Color32 {
    let a = ((opacity + 0.05).clamp(0.80, 0.99) * 255.0).round() as u8;
    Color32::from_rgba_unmultiplied(0x16, 0x1E, 0x2B, a)
}

// ---------------------------------------------------------------------------
// Embedded PolarSys B612 / B612 Mono Cockpit Fonts (SIL OFL-1.1, --offline)
// ---------------------------------------------------------------------------

const B612_REGULAR: &[u8] = include_bytes!("../assets/fonts/B612-Regular.ttf");
const B612_BOLD: &[u8] = include_bytes!("../assets/fonts/B612-Bold.ttf");
const B612_MONO_REGULAR: &[u8] = include_bytes!("../assets/fonts/B612Mono-Regular.ttf");
const B612_MONO_BOLD: &[u8] = include_bytes!("../assets/fonts/B612Mono-Bold.ttf");

fn build_cockpit_fonts() -> FontDefinitions {
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert(
        "b612_reg".to_owned(),
        FontData::from_static(B612_REGULAR).into(),
    );
    fonts.font_data.insert(
        "b612_bold".to_owned(),
        FontData::from_static(B612_BOLD).into(),
    );
    fonts.font_data.insert(
        "b612_mono".to_owned(),
        FontData::from_static(B612_MONO_REGULAR).into(),
    );
    fonts.font_data.insert(
        "b612_mono_bold".to_owned(),
        FontData::from_static(B612_MONO_BOLD).into(),
    );

    if let Some(prop) = fonts.families.get_mut(&FontFamily::Proportional) {
        prop.insert(0, "b612_reg".to_owned());
        prop.insert(1, "b612_bold".to_owned());
    }
    if let Some(mono) = fonts.families.get_mut(&FontFamily::Monospace) {
        mono.insert(0, "b612_mono".to_owned());
        mono.insert(1, "b612_mono_bold".to_owned());
    }
    fonts
}

static COCKPIT_FONTS: OnceLock<FontDefinitions> = OnceLock::new();

/// Install PolarSys B612 / B612 Mono cockpit fonts once on `ctx`.
pub fn install_cockpit_fonts(ctx: &egui::Context) {
    let key = egui::Id::new("cislunar_b612_fonts_installed");
    let already = ctx.data(|d| d.get_temp::<bool>(key).unwrap_or(false));
    if !already {
        let defs = COCKPIT_FONTS.get_or_init(build_cockpit_fonts);
        ctx.set_fonts(defs.clone());
        ctx.data_mut(|d| d.insert_temp(key, true));
    }
}

/// Apply the Phase 14a aerospace quiet-dark HMI visuals and PolarSys B612 cockpit fonts.
pub fn apply_theme(ctx: &egui::Context) {
    install_cockpit_fonts(ctx);

    let mut visuals = egui::Visuals::dark();
    visuals.window_corner_radius = RADIUS;
    visuals.menu_corner_radius = RADIUS;
    visuals.window_shadow = Shadow::NONE;
    visuals.popup_shadow = Shadow::NONE;
    visuals.panel_fill = BG_VOID;
    visuals.window_fill = PANEL_BG;
    visuals.window_stroke = Stroke::new(1.0_f32, BORDER_HAIRLINE);
    visuals.extreme_bg_color = BG_PANEL;
    visuals.faint_bg_color = Color32::from_rgb(0x13, 0x1A, 0x24);
    visuals.override_text_color = Some(LABEL_WHITE);
    visuals.selection.bg_fill = ACCENT;
    visuals.selection.stroke = Stroke::new(1.0_f32, LABEL_WHITE);
    visuals.hyperlink_color = ACT_CYAN;
    visuals.warn_fg_color = CAUT_AMBER;
    visuals.error_fg_color = WARN_RED;

    let set_widget =
        |w: &mut egui::style::WidgetVisuals, bg: Color32, border: Color32, fg: Color32| {
            w.bg_fill = bg;
            w.weak_bg_fill = bg;
            w.bg_stroke = Stroke::new(1.0_f32, border);
            w.fg_stroke = Stroke::new(1.0_f32, fg);
            w.corner_radius = RADIUS;
            w.expansion = 0.0_f32;
        };

    set_widget(
        &mut visuals.widgets.noninteractive,
        BG_PANEL,
        BORDER_HAIRLINE,
        TEXT_SECONDARY,
    );
    set_widget(
        &mut visuals.widgets.inactive,
        BG_CONTROL,
        BORDER_HAIRLINE,
        LABEL_WHITE,
    );
    set_widget(
        &mut visuals.widgets.hovered,
        BG_CONTROL_HOVER,
        BORDER_STRONG,
        LABEL_WHITE,
    );
    set_widget(
        &mut visuals.widgets.active,
        BG_CONTROL_PRESSED,
        ACT_CYAN,
        LABEL_WHITE,
    );
    set_widget(
        &mut visuals.widgets.open,
        BG_CONTROL_HOVER,
        BORDER_STRONG,
        LABEL_WHITE,
    );

    visuals.slider_trailing_fill = true;

    ctx.set_visuals(visuals);
    ctx.style_mut(|s| {
        s.interaction.selectable_labels = false;
    });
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
    if viewport.x <= 0.0_f32 || viewport.y <= 0.0_f32 || image.x <= 0.0_f32 || image.y <= 0.0_f32 {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn theme_disables_text_selection() {
        let ctx = egui::Context::default();
        apply_theme(&ctx);
        assert!(
            !ctx.style().interaction.selectable_labels,
            "KSP zTheme must disable global label text selection"
        );
    }
}

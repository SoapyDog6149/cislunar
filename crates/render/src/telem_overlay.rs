//! Tiny 5x7 bitmap font for burning Step 10 telemetry into RGBA frames.

use crate::descent_path::DescentTelemetry;

const GLYPH_W: usize = 5;
const GLYPH_H: usize = 7;
const SCALE: usize = 2;

// Each glyph is 5 columns × 7 rows, MSB = left. Space and common symbols included.
fn glyph(c: u8) -> [u8; 7] {
    match c {
        b'0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        b'1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        b'2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        b'3' => [0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E],
        b'4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        b'5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        b'6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        b'7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        b'8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        b'9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        b'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        b'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        b'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        b'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        b'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        b'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        b'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        b'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        b'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        b'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        b'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        b'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        b'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        b'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        b'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        b'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        b'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        b'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        b'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        b'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        b'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        b'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        b'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        b'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        b'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        b'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        b'.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        b',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        b'_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        b':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        b'-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        b'+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        b'=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        b'(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        b')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        b'/' => [0x01, 0x02, 0x04, 0x04, 0x08, 0x10, 0x10],
        b'%' => [0x19, 0x1A, 0x02, 0x04, 0x08, 0x13, 0x03],
        b' ' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        _ => [0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F],
    }
}

fn put_pixel(rgba: &mut [u8], width: u32, x: i32, y: i32, color: [u8; 4]) {
    if x < 0 || y < 0 {
        return;
    }
    let x = x as u32;
    let y = y as u32;
    let height = (rgba.len() as u32) / (width * 4);
    if x >= width || y >= height {
        return;
    }
    let i = ((y * width + x) * 4) as usize;
    rgba[i] = color[0];
    rgba[i + 1] = color[1];
    rgba[i + 2] = color[2];
    rgba[i + 3] = color[3];
}

fn draw_char(rgba: &mut [u8], width: u32, x0: i32, y0: i32, c: u8, color: [u8; 4]) {
    let rows = glyph(c.to_ascii_uppercase());
    for (row, bits) in rows.iter().enumerate() {
        for col in 0..GLYPH_W {
            if (bits >> (GLYPH_W - 1 - col)) & 1 == 1 {
                for sy in 0..SCALE {
                    for sx in 0..SCALE {
                        put_pixel(
                            rgba,
                            width,
                            x0 + (col * SCALE + sx) as i32,
                            y0 + (row * SCALE + sy) as i32,
                            color,
                        );
                    }
                }
            }
        }
    }
}

fn draw_text(rgba: &mut [u8], width: u32, x0: i32, y0: i32, text: &str, color: [u8; 4]) {
    let mut x = x0;
    for b in text.bytes() {
        draw_char(rgba, width, x, y0, b, color);
        x += (GLYPH_W * SCALE + SCALE) as i32;
    }
}

fn format_dist(label: &str, m: f64) -> String {
    if m >= 1000.0 {
        format!("{label} {:>7.2} KM", m / 1000.0)
    } else {
        format!("{label} {:>7.1} M", m)
    }
}

/// Burn basic telemetry into the top-left of an RGBA8 frame (also captured in recordings).
pub fn burn_telemetry(rgba: &mut [u8], width: u32, telem: &DescentTelemetry) {
    let bg = [0, 0, 0, 180];
    let fg = [230, 255, 230, 255];
    let lines = [
        format!("T {:>6.1} S  {}", telem.time_s, telem.view_label.to_ascii_uppercase()),
        format_dist("ALT", telem.altitude_agl_m),
        format!("VSPEED {:>7.1} M/S", telem.vertical_rate_m_s),
        format!("GS {:>7.1} M/S", telem.groundspeed_m_s),
        format!("{}  THR {:>3.0}%", format_dist("HAT", telem.lander_hat_m), telem.throttle * 100.0),
    ];
    let line_h = (GLYPH_H * SCALE + SCALE * 2) as i32;
    let pad = 8i32;
    let box_w = 46 * (GLYPH_W * SCALE + SCALE) as i32;
    let box_h = pad * 2 + lines.len() as i32 * line_h;
    for y in 0..box_h {
        for x in 0..box_w {
            let px = pad + x;
            let py = pad + y;
            // translucent panel
            if px >= 0 && py >= 0 {
                let xu = px as u32;
                let yu = py as u32;
                let height = (rgba.len() as u32) / (width * 4);
                if xu < width && yu < height {
                    let i = ((yu * width + xu) * 4) as usize;
                    let a = bg[3] as u16;
                    rgba[i] = ((rgba[i] as u16 * (255 - a) + bg[0] as u16 * a) / 255) as u8;
                    rgba[i + 1] = ((rgba[i + 1] as u16 * (255 - a) + bg[1] as u16 * a) / 255) as u8;
                    rgba[i + 2] = ((rgba[i + 2] as u16 * (255 - a) + bg[2] as u16 * a) / 255) as u8;
                }
            }
        }
    }
    for (i, line) in lines.iter().enumerate() {
        draw_text(
            rgba,
            width,
            pad * 2,
            pad * 2 + i as i32 * line_h,
            line,
            fg,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hud_glyphs_cover_underscore_dot_and_all_labels() {
        let fallback = [0x1F; 7];
        for label in [
            "LLO_100KM",
            "NEAR_12KM",
            "CLOSE_2.5KM",
            "APPROACH_50M",
            "PRI_10M",
            "PRI_2M",
            "CUTOFF",
            "ALT 2.50 KM VSPEED -12.3 M/S GS 45.6 M/S HAT 0.0 M THR 100%",
        ] {
            for b in label.bytes() {
                assert_ne!(
                    glyph(b.to_ascii_uppercase()),
                    fallback,
                    "missing bitmap glyph for {:?} in {label:?}",
                    b as char
                );
            }
        }
    }
}

/// Burn live 6-DOF PDI -> Touchdown simulation telemetry directly from `sim::pdi_sim::PdiTelemetry`.
pub fn burn_pdi_telemetry(
    rgba: &mut [u8],
    width: u32,
    telem: &sim::pdi_sim::PdiTelemetry,
    warp_rate: f64,
) {
    let bg = [0, 0, 0, 185];
    let fg = [230, 255, 230, 255];
    let lines = [
        format!(
            "T+{:>6.1}S  {:>4.1}X  {}",
            telem.t_s,
            warp_rate,
            telem.phase.as_str()
        ),
        format!(
            "{}  {}",
            format_dist("ALT", telem.alt_agl_m),
            format_dist("HAT", telem.hat_m)
        ),
        format!(
            "VV {:>+7.2} M/S   VH {:>7.2} M/S",
            telem.v_vert_mps, telem.v_horiz_mps
        ),
        format!(
            "{}   THR {:>3.0}%",
            format_dist("RNG", telem.range_to_site_m),
            telem.throttle * 100.0
        ),
        format!(
            "PROP {:>5.1} KG   TILT {:>5.2} DEG",
            telem.main_prop_kg, telem.tilt_deg
        ),
    ];
    let line_h = (GLYPH_H * SCALE + SCALE * 2) as i32;
    let pad = 8i32;
    let box_w = 42 * (GLYPH_W * SCALE + SCALE) as i32;
    let box_h = pad * 2 + lines.len() as i32 * line_h;
    let height = (rgba.len() as u32) / (width * 4);
    for y in 0..box_h {
        for x in 0..box_w {
            let px = (pad + x) as u32;
            let py = (pad + y) as u32;
            if px < width && py < height {
                let i = ((py * width + px) * 4) as usize;
                let a = bg[3] as u16;
                rgba[i] = ((rgba[i] as u16 * (255 - a) + bg[0] as u16 * a) / 255) as u8;
                rgba[i + 1] = ((rgba[i + 1] as u16 * (255 - a) + bg[1] as u16 * a) / 255) as u8;
                rgba[i + 2] = ((rgba[i + 2] as u16 * (255 - a) + bg[2] as u16 * a) / 255) as u8;
                rgba[i + 3] = 255;
            }
        }
    }
    for (idx, line) in lines.iter().enumerate() {
        draw_text(
            rgba,
            width,
            pad * 2,
            pad * 2 + idx as i32 * line_h,
            line,
            fg,
        );
    }
}

/// Render a crisp HiDPI telemetry HUD box into a compact standalone RGBA8 buffer
/// (for fast GPU texture upload + alpha composite over native 1080p/1440p frames).
fn render_hud_lines_box(frame_height: u32, lines: &[String]) -> (u32, u32, Vec<u8>) {
    let scale: usize = if frame_height >= 1400 { 3 } else if frame_height >= 640 { 2 } else { 1 };
    let char_adv = (GLYPH_W * scale + scale) as i32;
    let line_h = (GLYPH_H * scale + scale * 3) as i32;
    let pad = (6 * scale) as i32;
    let max_chars = lines.iter().map(|l| l.len()).max().unwrap_or(1) as i32;
    let box_w = (pad * 2 + max_chars * char_adv).max(16) as u32;
    let box_h = (pad * 2 + lines.len() as i32 * line_h).max(16) as u32;
    let mut rgba = vec![0u8; (box_w * box_h * 4) as usize];

    let bg = [8u8, 12, 16, 205];
    let border = [92u8, 148, 114, 230];
    for y in 0..box_h {
        for x in 0..box_w {
            let is_border = x == 0 || y == 0 || x + 1 == box_w || y + 1 == box_h;
            let c = if is_border { border } else { bg };
            let i = ((y * box_w + x) * 4) as usize;
            rgba[i..i + 4].copy_from_slice(&c);
        }
    }

    let shadow = [0u8, 0, 0, 220];
    let fg = [232u8, 255, 236, 255];
    let draw_glyph_scaled = |buf: &mut [u8], x0: i32, y0: i32, c: u8, col: [u8; 4]| {
        let rows = glyph(c.to_ascii_uppercase());
        for (row, bits) in rows.iter().enumerate() {
            for col_i in 0..GLYPH_W {
                if (bits >> (GLYPH_W - 1 - col_i)) & 1 == 1 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            let px = x0 + (col_i * scale + sx) as i32;
                            let py = y0 + (row * scale + sy) as i32;
                            if px >= 0 && py >= 0 && (px as u32) < box_w && (py as u32) < box_h {
                                let i = ((py as u32 * box_w + px as u32) * 4) as usize;
                                buf[i..i + 4].copy_from_slice(&col);
                            }
                        }
                    }
                }
            }
        }
    };

    for (idx, line) in lines.iter().enumerate() {
        let y0 = pad + idx as i32 * line_h;
        let mut x = pad;
        for b in line.bytes() {
            draw_glyph_scaled(&mut rgba, x + 1, y0 + 1, b, shadow);
            draw_glyph_scaled(&mut rgba, x, y0, b, fg);
            x += char_adv;
        }
    }
    (box_w, box_h, rgba)
}

/// Render crisp HiDPI 6-DOF PDI telemetry box into a compact RGBA8 buffer for GPU compositing.
pub fn render_pdi_hud_box(
    frame_height: u32,
    telem: &sim::pdi_sim::PdiTelemetry,
    warp_rate: f64,
) -> (u32, u32, Vec<u8>) {
    let lines = [
        format!(
            "T+{:>6.1}S  {:>4.1}X  {}",
            telem.t_s,
            warp_rate,
            telem.phase.as_str()
        ),
        format!(
            "{}  {}",
            format_dist("ALT", telem.alt_agl_m),
            format_dist("HAT", telem.hat_m)
        ),
        format!(
            "VV {:>+7.2} M/S   VH {:>7.2} M/S",
            telem.v_vert_mps, telem.v_horiz_mps
        ),
        format!(
            "{}   THR {:>3.0}%",
            format_dist("RNG", telem.range_to_site_m),
            telem.throttle * 100.0
        ),
        format!(
            "PROP {:>5.1} KG   TILT {:>5.2} DEG",
            telem.main_prop_kg, telem.tilt_deg
        ),
    ];
    render_hud_lines_box(frame_height, &lines)
}

/// Render crisp HiDPI legacy telemetry box into a compact RGBA8 buffer for GPU compositing.
pub fn render_legacy_hud_box(frame_height: u32, telem: &DescentTelemetry) -> (u32, u32, Vec<u8>) {
    let lines = [
        format!(
            "T+{:>6.1}S  {}",
            telem.time_s,
            telem.view_label.to_ascii_uppercase()
        ),
        format!(
            "{}  {}",
            format_dist("ALT", telem.altitude_agl_m),
            format_dist("HAT", telem.lander_hat_m)
        ),
        format!(
            "VR {:>+7.2} M/S   GS {:>7.2} M/S",
            telem.vertical_rate_m_s, telem.groundspeed_m_s
        ),
        format!("THR {:>3.0}%", telem.throttle * 100.0),
    ];
    render_hud_lines_box(frame_height, &lines)
}

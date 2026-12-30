#!/usr/bin/env python3
"""Render crisp dark-matte aerospace mini-check plots from live Phase 8 Rust CSV dumps."""
import csv
import os
import sys
from PIL import Image, ImageDraw, ImageFont

FONT_DIR = "/usr/share/fonts/truetype/dejavu"
F_TITLE = ImageFont.truetype(f"{FONT_DIR}/DejaVuSans-Bold.ttf", 38)
F_SUB = ImageFont.truetype(f"{FONT_DIR}/DejaVuSans.ttf", 24)
F_PANEL = ImageFont.truetype(f"{FONT_DIR}/DejaVuSans-Bold.ttf", 26)
F_AXIS = ImageFont.truetype(f"{FONT_DIR}/DejaVuSansMono.ttf", 20)
F_LEG = ImageFont.truetype(f"{FONT_DIR}/DejaVuSansMono.ttf", 19)

BG = (22, 24, 26)
PANEL_BG = (30, 33, 36)
GRID = (54, 58, 64)
BORDER = (86, 92, 100)
TEXT_HI = (232, 236, 240)
TEXT_MID = (176, 182, 190)
PALETTE = [
    (112, 206, 244),  # cyan
    (124, 214, 146),  # green
    (242, 182, 76),   # amber
    (234, 108, 96),   # coral
    (188, 138, 244),  # violet
]


def draw_panel(draw, box, title, xlabel, ylabel, series, xlim, ylim, vspans=None, hlines=None):
    x0, y0, x1, y1 = box
    draw.rectangle([x0, y0, x1, y1], fill=PANEL_BG, outline=BORDER, width=2)
    draw.text((x0 + 18, y0 + 12), title, fill=TEXT_HI, font=F_PANEL)

    px0, py0, px1, py1 = x0 + 112, y0 + 58, x1 - 36, y1 - 68
    draw.rectangle([px0, py0, px1, py1], fill=(24, 26, 29), outline=BORDER, width=2)

    def sx(x):
        return px0 + (x - xlim[0]) / max(xlim[1] - xlim[0], 1e-9) * (px1 - px0)

    def sy(y):
        return py1 - (y - ylim[0]) / max(ylim[1] - ylim[0], 1e-9) * (py1 - py0)

    if vspans:
        for a, b, col, lbl in vspans:
            xa, xb = max(px0, sx(a)), min(px1, sx(b))
            if xb > xa:
                draw.rectangle([xa, py0 + 2, xb, py1 - 2], fill=col)
                draw.text((xa + 8, py0 + 8), lbl, fill=TEXT_MID, font=F_LEG)

    # Grid + ticks
    for i in range(6):
        fx = i / 5.0
        xv = xlim[0] + fx * (xlim[1] - xlim[0])
        gx = sx(xv)
        draw.line([(gx, py0), (gx, py1)], fill=GRID, width=1)
        lbl = f"{xv:.0f}" if abs(xlim[1] - xlim[0]) >= 10 else f"{xv:.1f}"
        draw.text((gx - 18, py1 + 8), lbl, fill=TEXT_MID, font=F_AXIS)

        yv = ylim[0] + fx * (ylim[1] - ylim[0])
        gy = sy(yv)
        draw.line([(px0, gy), (px1, gy)], fill=GRID, width=1)
        ylbl = f"{yv:.0f}" if abs(ylim[1] - ylim[0]) >= 20 else f"{yv:.2f}"
        draw.text((x0 + 14, gy - 11), f"{ylbl:>6}", fill=TEXT_MID, font=F_AXIS)

    if hlines:
        for yv, col, lbl in hlines:
            gy = sy(yv)
            if py0 <= gy <= py1:
                for dx in range(int(px0), int(px1), 16):
                    draw.line([(dx, gy), (min(dx + 9, px1), gy)], fill=col, width=2)
                draw.text((px1 - 240, gy - 26), lbl, fill=col, font=F_LEG)

    for idx, (name, xs, ys, col) in enumerate(series):
        pts = [(sx(x), sy(y)) for x, y in zip(xs, ys) if xlim[0] <= x <= xlim[1]]
        if len(pts) >= 2:
            draw.line(pts, fill=col, width=4)
        # Legend pill
        lx = px0 + 14 + (idx % 3) * 235
        ly = py0 + 10 + (idx // 3) * 26
        if vspans:
            ly += 26
        draw.line([(lx, ly + 10), (lx + 26, ly + 10)], fill=col, width=5)
        draw.text((lx + 34, ly), name, fill=TEXT_HI, font=F_LEG)

    draw.text(((px0 + px1) * 0.5 - 60, y1 - 32), xlabel, fill=TEXT_MID, font=F_AXIS)
    draw.text((px0 + 4, y0 + 36), ylabel, fill=TEXT_MID, font=F_LEG)


def render_plot_01(out_dir):
    rows = []
    with open(os.path.join(out_dir, "eos_real_gas_p8.csv")) as f:
        for r in csv.DictReader(f):
            rows.append({
                "species": r["species"],
                "p": float(r["p_bar"]),
                "t": float(r["t_k"]),
                "z": float(r["z_pr"]),
                "rho": float(r["rho_kg_m3"]),
                "isp": float(r["isp_s"]),
            })

    W, H = 3840, 2160
    img = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(img)
    draw.text((56, 36), "PHASE 8 REAL-GAS EOS CHECK — PENG-ROBINSON Z(P, T) & BOUNDED DENSITY", fill=TEXT_HI, font=F_TITLE)
    draw.text((56, 88), "Sourced live from crates/sim::systems::propulsion_sys (no flat Z in [0.75, 1.35] clamp; GN2 280 bar / 90 K physically bounded <= 815 kg/m^3)", fill=TEXT_MID, font=F_SUB)

    pressures = [10.0, 50.0, 120.0, 200.0, 280.0]

    def build_series(sp, key):
        out = []
        for pi, p in enumerate(pressures):
            sub = [r for r in rows if r["species"] == sp and abs(r["p"] - p) < 0.1]
            out.append((f"{p:.0f} bar", [r["t"] for r in sub], [r[key] for r in sub], PALETTE[pi]))
        return out

    draw_panel(draw, (56, 146, 1890, 1110), "A. GHe Compressibility Z(P, T) — Peng-Robinson", "Temperature (K)", "Z (-)",
               build_series("GHe", "z"), (90, 320), (0.95, 1.45),
               hlines=[(1.0, (120, 126, 134), "Ideal gas Z = 1.00")])
    draw_panel(draw, (1950, 146, 3784, 1110), "B. GN2 Compressibility Z(P, T) — Peng-Robinson", "Temperature (K)", "Z (-)",
               build_series("GN2", "z"), (90, 320), (0.20, 1.60),
               hlines=[(1.0, (120, 126, 134), "Ideal gas Z = 1.00")])
    draw_panel(draw, (56, 1154, 1890, 2110), "C. GN2 Density vs T (Old Clamp Spiked ~1,400 kg/m^3)", "Temperature (K)", "kg/m^3",
               build_series("GN2", "rho"), (90, 320), (0, 920),
               hlines=[(815.0, (234, 108, 96), "Liquid packing cap 815 kg/m^3")])
    draw_panel(draw, (1950, 1154, 3784, 2110), "D. Cold-Gas Effective Vacuum Isp (GHe vs GN2)", "Temperature (K)", "Isp (s)",
               [("GHe 280 bar", [r["t"] for r in rows if r["species"] == "GHe" and r["p"] == 280.0],
                 [r["isp"] for r in rows if r["species"] == "GHe" and r["p"] == 280.0], PALETTE[0]),
                ("GHe 50 bar", [r["t"] for r in rows if r["species"] == "GHe" and r["p"] == 50.0],
                 [r["isp"] for r in rows if r["species"] == "GHe" and r["p"] == 50.0], PALETTE[1]),
                ("GN2 280 bar", [r["t"] for r in rows if r["species"] == "GN2" and r["p"] == 280.0],
                 [r["isp"] for r in rows if r["species"] == "GN2" and r["p"] == 280.0], PALETTE[2]),
                ("GN2 50 bar", [r["t"] for r in rows if r["species"] == "GN2" and r["p"] == 50.0],
                 [r["isp"] for r in rows if r["species"] == "GN2" and r["p"] == 50.0], PALETTE[3])],
               (90, 320), (15, 195))

    out_png = os.path.join(out_dir, "plot_01_eos_real_gas_check.png")
    img.resize((1920, 1080), Image.Resampling.LANCZOS).save(out_png)
    print(f"wrote {out_png}")


def render_plot_02(out_dir):
    eta_rows = []
    with open(os.path.join(out_dir, "eta_cstar_of_sweep_p8.csv")) as f:
        for r in csv.DictReader(f):
            eta_rows.append({
                "of": float(r["of_ratio"]),
                "pc": float(r["pc_bar"]),
                "eta": float(r["eta_c_star"]),
                "isp": float(r["isp_s"]),
            })

    burn = []
    with open(os.path.join(out_dir, "plumbing_forward_dp_p8.csv")) as f:
        for r in csv.DictReader(f):
            burn.append({
                "t": float(r["t_s"]),
                "mox": float(r["mdot_ox_kg_s"]),
                "mfu": float(r["mdot_lch4_kg_s"]),
                "of": float(r["of_ratio"]),
                "pc": float(r["pc_bar"]),
                "thr": float(r["thrust_n"]) * 1e-3,
                "eta": float(r["eta_c_star"]),
            })

    W, H = 3840, 2160
    img = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(img)
    draw.text((56, 36), "PHASE 8 COMBUSTION & PLUMBING CHECK — DYNAMIC eta_c* & FORWARD dP ORIFICE SOLVER", fill=TEXT_HI, font=F_TITLE)
    draw.text((56, 88), "Sourced live from crates/sim::systems::{combustion_db, propulsion_sys} — LOX 58% choke drops mdot_ox & Pc without spiking mdot_LCH4", fill=TEXT_MID, font=F_SUB)

    vspans = [
        (6.0, 14.0, (44, 34, 32), "LOX 58% Choke"),
        (14.0, 20.0, (34, 42, 52), "He Pressurant Droop"),
    ]

    eta_series = []
    for idx, pc in enumerate([10.0, 25.0, 45.0, 75.0]):
        sub = [r for r in eta_rows if abs(r["pc"] - pc) < 0.1]
        eta_series.append((f"Pc = {pc:.0f} bar", [r["of"] for r in sub], [r["eta"] for r in sub], PALETTE[idx]))

    draw_panel(draw, (56, 146, 1890, 1110), "A. Dynamic Off-Design eta_c* vs O/F & Pc (LOX/LCH4)", "Mixture Ratio O/F (-)", "eta_c*",
               eta_series, (1.6, 5.6), (0.80, 0.99),
               hlines=[(0.962, (124, 214, 146), "Nominal anchor 0.962")])

    ts = [r["t"] for r in burn]
    draw_panel(draw, (1950, 146, 3784, 1110), "B. Forward dP Orifice Mass Flows (No Artificial Fuel Spike)", "Burn Time (s)", "kg/s",
               [("mdot LOX", ts, [r["mox"] for r in burn], PALETTE[0]),
                ("mdot LCH4", ts, [r["mfu"] for r in burn], PALETTE[2])],
               (0, 24), (0.0, 1.15), vspans=vspans)

    draw_panel(draw, (56, 1154, 1890, 2110), "C. Chamber Pressure Pc (bar) & Delivered O/F", "Burn Time (s)", "bar / 10*O/F",
               [("Pc (bar)", ts, [r["pc"] for r in burn], PALETTE[1]),
                ("10 x O/F", ts, [r["of"] * 10.0 for r in burn], PALETTE[4])],
               (0, 24), (0.0, 52.0), vspans=vspans)

    draw_panel(draw, (1950, 1154, 3784, 2110), "D. Delivered Thrust (kN) & Live eta_c* (x4)", "Burn Time (s)", "kN",
               [("Thrust (kN)", ts, [r["thr"] for r in burn], PALETTE[3]),
                ("4 x eta_c*", ts, [r["eta"] * 4.0 for r in burn], PALETTE[0])],
               (0, 24), (0.0, 4.4), vspans=vspans)

    out_png = os.path.join(out_dir, "plot_02_plumbing_dynamic_eta_check.png")
    img.resize((1920, 1080), Image.Resampling.LANCZOS).save(out_png)
    print(f"wrote {out_png}")


if __name__ == "__main__":
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "/tmp/phase8_captures"
    render_plot_01(out_dir)
    render_plot_02(out_dir)

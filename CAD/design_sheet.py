#!/usr/bin/env python3
"""NAFSAN MARS R1 - 2D design sheet: top / side / front / rear views to scale with dimensions,
an inside view (deck removed) and a 3D view, with every part numbered.

Run:  python design_sheet.py      (needs manifold3d, numpy, pillow and Google Chrome or Edge for PNG export)
Writes Images/mars_2D_design_sheet.svg and .png, plus each view as its own PNG (Images/2D/).
"""
import base64
import os
import subprocess

import numpy as np
from PIL import Image

import rover_generator as g
import scene

IMG = g.IMG_DIR
VIEWS = os.path.join(IMG, "2D")
S = 2.1            # pixels per mm in the 2D views
M = 24             # margin around each view (px)
BG = (255, 255, 255)
CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
          r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"]
ORANGE = "#d84315"


def main():
    os.makedirs(VIEWS, exist_ok=True)
    print("Building assembly ...")
    full = scene.tris()
    inside = scene.tris(deck_on=False)
    P_all = np.concatenate([t.reshape(-1, 3) for t, _ in full])
    x0, y0, z0 = P_all.min(0)
    x1, y1, z1 = P_all.max(0)
    L, Wd, Ht = x1 - x0, y1 - y0, z1
    print(f"Overall {L:.0f} x {Wd:.0f} x {Ht:.0f} mm")

    print("Rendering 2D views ...")
    views = {
        "top":    (full, dict(az=-90, el=89.95)),     # front to the right, left side up
        "inside": (inside, dict(az=-90, el=89.95)),   # deck removed
        "side":   (full, dict(az=-90, el=0)),         # right-hand side, front to the right
        "front":  (full, dict(az=0, el=0)),
        "rear":   (full, dict(az=180, el=0)),
    }
    size, cam = {}, {}
    for name, (T, v) in views.items():
        im, view = scene.render(T, os.path.join(VIEWS, f"mars_2D_{name}.png"), bg=BG, px_per_mm=S, margin=M, **v)
        size[name] = im.size
        cam[name] = view
    iso_w, iso_h = 1000, 640
    scene.render(scene.tris(scene.HERO_POSE), os.path.join(VIEWS, "mars_2D_iso.png"), az=-40, el=20,
                 W=iso_w, Hh=iso_h, bg=BG, fill=0.95)

    # ---------------------------------------------------------------- layout
    GAPX = 70
    row1 = 130
    pos = {"top": (70, row1)}
    pos["inside"] = (70 + size["top"][0] + GAPX, row1)
    ISO = (pos["inside"][0] + size["inside"][0] + GAPX, row1 - 10)
    row2 = row1 + max(size["top"][1], size["inside"][1]) + 90
    pos["side"] = (70, row2)
    pos["front"] = (70 + size["side"][0] + GAPX + 40, row2)
    pos["rear"] = (pos["front"][0] + size["front"][0] + GAPX, row2)
    SHEET_W = max(ISO[0] + iso_w, pos["rear"][0] + size["rear"][0]) + 60
    row3 = row2 + max(size["side"][1], size["front"][1], size["rear"][1]) + 90
    SHEET_H = row3 + 300

    out = []
    e = out.append

    def t(x, y, s, size_=16, anchor="middle", weight="normal", fill="#263238"):
        e(f'<text x="{x:.1f}" y="{y:.1f}" font-family="Segoe UI, Arial" font-size="{size_}" '
          f'font-weight="{weight}" fill="{fill}" text-anchor="{anchor}" dominant-baseline="middle">{s}</text>')

    def dim_h(xa, xb, y, label, ext_from=None, w=92):
        if ext_from is not None:
            for x in (xa, xb):
                e(f'<line x1="{x:.1f}" y1="{ext_from:.1f}" x2="{x:.1f}" y2="{y + (6 if y > ext_from else -6):.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{xa:.1f}" y1="{y:.1f}" x2="{xb:.1f}" y2="{y:.1f}" stroke="{ORANGE}" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        e(f'<rect x="{(xa + xb) / 2 - w / 2:.1f}" y="{y - 12:.1f}" width="{w}" height="24" fill="#fff"/>')
        t((xa + xb) / 2, y, label, 17, weight="bold", fill=ORANGE)

    def dim_v(ya, yb, x, label, ext_from=None, h=88):
        if ext_from is not None:
            for y in (ya, yb):
                e(f'<line x1="{ext_from:.1f}" y1="{y:.1f}" x2="{x + (6 if x > ext_from else -6):.1f}" y2="{y:.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{x:.1f}" y1="{ya:.1f}" x2="{x:.1f}" y2="{yb:.1f}" stroke="{ORANGE}" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        hh = max(10, min(h, abs(yb - ya) - 14))
        e(f'<rect x="{x - 14:.1f}" y="{(ya + yb) / 2 - hh / 2:.1f}" width="28" height="{hh:.1f}" fill="#fff"/>')
        e(f'<text x="{x:.1f}" y="{(ya + yb) / 2:.1f}" font-family="Segoe UI, Arial" font-size="17" font-weight="bold" '
          f'fill="{ORANGE}" text-anchor="middle" dominant-baseline="middle" '
          f'transform="rotate(-90 {x:.1f} {(ya + yb) / 2:.1f})">{label}</text>')

    def P(view, x, y, z):
        """Robot point (mm) -> sheet pixel."""
        c = cam[view]
        px, py = pos[view]
        q = scene.project(c, [(x, y, z)], c["ss"])[0]
        return px + q[0], py + q[1]

    def centre_line(xa, ya, xb, yb):
        e(f'<line x1="{xa:.1f}" y1="{ya:.1f}" x2="{xb:.1f}" y2="{yb:.1f}" stroke="#1e88e5" stroke-width="1" '
          f'stroke-dasharray="10 4 2 4"/>')

    e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{SHEET_W}" height="{SHEET_H}" viewBox="0 0 {SHEET_W} {SHEET_H}">')
    e('<defs><marker id="a" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="9" markerHeight="9" '
      f'orient="auto-start-reverse"><path d="M0,1 L10,5 L0,9 z" fill="{ORANGE}"/></marker></defs>')
    e(f'<rect width="{SHEET_W}" height="{SHEET_H}" fill="#fff"/>')
    e(f'<rect x="12" y="12" width="{SHEET_W - 24}" height="{SHEET_H - 24}" fill="none" stroke="#37474f" stroke-width="2"/>')
    t(40, 54, "NAFSAN MARS R1 — 2D Design Sheet", 36, "start", "bold", ORANGE)
    t(40, 92, "6-wheel rocker-bogie Mars rover · micro:bit V2 + micro:Driver · 6 TT motors · 4 steering servos · "
              f"pan/tilt mast with HC-SR04P · Bluetooth phone app   —   views drawn to scale (1 mm = {S} px), neutral pose, "
              "all dimensions in mm, numbers = parts list", 18, "start", "normal", "#546e7a")

    def b64(name):
        with open(os.path.join(VIEWS, f"mars_2D_{name}.png"), "rb") as f:
            return "data:image/png;base64," + base64.b64encode(f.read()).decode()

    for name, (px, py) in pos.items():
        w, h = size[name]
        e(f'<image href="{b64(name)}" x="{px}" y="{py}" width="{w}" height="{h}"/>')
    e(f'<image href="{b64("iso")}" x="{ISO[0]}" y="{ISO[1]}" width="{iso_w}" height="{iso_h}"/>')

    cap = {"top": "TOP VIEW   (front ▶)", "inside": "INSIDE — DECK REMOVED   (front ▶)",
           "side": "RIGHT SIDE VIEW   (front ▶)", "front": "FRONT VIEW", "rear": "REAR VIEW"}
    for name, (px, py) in pos.items():
        w, h = size[name]
        gap = 22 if name in ("top", "inside") else 50
        t(px + w / 2, py + h + gap, cap[name], 19, weight="bold")
    t(ISO[0] + iso_w / 2, ISO[1] + iso_h + 6, "3D VIEW", 19, weight="bold")

    # ---- TOP view dimensions
    ax, ay = P("top", x0, y1, z1)
    bx, by = P("top", x1, y0, z1)
    dim_h(ax, bx, ay - 4, f"{L:.0f}")
    dim_v(ay, by, ax - 30, f"{Wd:.0f}", ext_from=ax)
    for wx in (-g.WHEEL_X, 0, g.WHEEL_X):                             # axle lines
        xa, ya = P("top", wx, y1, z1)
        _, yb = P("top", wx, y0, z1)
        centre_line(xa, ya + 10, xa, yb - 10)
    xa, _ = P("top", -g.WHEEL_X, 0, z1)
    xb, _ = P("top", g.WHEEL_X, 0, z1)
    dim_h(xa, xb, by + 22, f"wheelbase {2 * g.WHEEL_X:.0f}", w=150)
    _, ya = P("top", 0, g.YW, z1)
    _, yb = P("top", 0, -g.YW, z1)
    dim_v(ya, yb, bx + 30, f"track {2 * g.YW:.0f}", ext_from=bx - 40, h=110)

    # ---- SIDE view dimensions
    sx0, sz1 = P("side", x0, 0, z1)
    sx1, sz0 = P("side", x1, 0, 0)
    dim_v(sz1, sz0, sx0 - 30, f"{Ht:.0f}", ext_from=sx0 + 40)
    e(f'<line x1="{sx0 - 10:.1f}" y1="{sz0:.1f}" x2="{sx1 + 10:.1f}" y2="{sz0:.1f}" stroke="#78909c" stroke-width="1.5"/>')
    t(sx1 + 6, sz0 + 14, "ground", 13, "end", fill="#78909c")
    dim_h(sx0, sx1, sz0 + 30, f"{L:.0f}")
    bxx, bz = P("side", -40, 0, g.BODY_Z0)
    dim_v(bz, sz0, bxx, f"{g.BODY_Z0:.0f}", h=40)
    t(bxx + 22, (bz + sz0) / 2 - 9, "body", 13, "start", fill="#78909c")
    t(bxx + 22, (bz + sz0) / 2 + 9, "clearance", 13, "start", fill="#78909c")
    _, dz = P("side", 0, 0, g.Z_DECK)
    dim_v(dz, sz0, sx1 + 30, f"deck {g.Z_DECK:.0f}", ext_from=sx1 - 120, h=96)
    wx, wz = P("side", -g.WHEEL_X, 0, 2 * g.Z_AXLE)
    dim_v(wz, sz0, wx - 54, f"⌀{2 * g.Z_AXLE:.0f}", h=50)

    # ---- FRONT view dimensions
    fx0, fz1 = P("front", 0, y1, z1)
    fx1, fz0 = P("front", 0, y0, 0)
    dim_h(fx0, fx1, fz0 + 30, f"{Wd:.0f}", ext_from=fz0 - 10)
    a_, _ = P("front", 0, g.YW, 0)
    b_, _ = P("front", 0, -g.YW, 0)
    dim_h(a_, b_, fz1 - 4, f"track {2 * g.YW:.0f}", ext_from=fz0 - 80, w=120)

    # ---- numbered balloons
    def balloon(n, view, pt, dx, dy):
        tx, ty = P(view, *pt)
        bxx, byy = tx + dx, ty + dy
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#fff" stroke-width="5"/>')
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#37474f" stroke-width="1.8"/>')
        e(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="4.5" fill="#37474f" stroke="#fff" stroke-width="1.5"/>')
        e(f'<circle cx="{bxx:.1f}" cy="{byy:.1f}" r="16" fill="#fff" stroke="{ORANGE}" stroke-width="2.6"/>')
        t(bxx, byy + 1, str(n), 17, weight="bold", fill=ORANGE)

    MX, MY = g.MAST_X, g.MAST_Y
    PARTS = [
        (1, "Body box (printed)", [("side", (-50, -55, 105), -40, 40)]),
        (2, "Deck / lid (printed)", [("top", (10, -35, g.Z_DECK), 30, 50)]),
        (3, "Rocker ×2 (printed)", [("side", (50, -61, 126), 30, -55)]),
        (4, "Bogie ×2 (printed)", [("side", (-72, -70, 117), -20, -60)]),
        (5, "Steering bracket ×4 (printed)", [("side", (g.WHEEL_X + 10, -100, g.Z_BRK_W - 2), 50, -30)]),
        (6, "Wheel leg ×6 (printed)", [("front", (g.WHEEL_X, -62, 88), -60, 30)]),
        (7, "Wheel ×6 (printed)", [("side", (0, -116, 55), 45, 35)]),
        (8, "TT gear motor ×6", [("front", (g.WHEEL_X, -75, 45), -70, 30)]),
        (9, "Steering servo MG90S ×4", [("top", (g.WHEEL_X, g.YW, g.Z_BRK_W), 0, -60)]),
        (10, "Differential bar (printed)", [("top", (g.X_BAR, 25, g.Z_BAR), 60, -40)]),
        (11, "Differential link ×2 (printed)", [("front", (g.X_LINK, g.LINK_Y, 150), 50, -40)]),
        (12, "Mast + pan servo SG90", [("side", (MX, MY, 195), 55, 0)]),
        (13, "Head + tilt servo + HC-SR04", [("front", (MX, MY + 12, g.HEAD["z0"] + 14), 80, -20)]),
        (14, "RTG (decoration)", [("side", (-92, 0, 185), -40, -40)]),
        (15, "High-gain antenna (decoration)", [("top", (g.HGA_XY[0], g.HGA_XY[1], 165), -40, -50)]),
        (16, "Robot arm (decoration)", [("top", (g.BODY_X + 6, 0, 130), 45, 40)]),
        (17, "micro:Driver + micro:bit V2", [("inside", (g.BOARD_CX + 10, g.BOARD_CY - 15, 110), -40, 60)]),
        (18, "micro:bit window (rear wall)", [("rear", (-g.BODY_X, g.BOARD_CY, 130), 50, 50)]),
        (19, "2 × 18650 battery holder", [("inside", (30, 22, 115), -40, -60)]),
        (20, "5 V 5 A buck converter", [("inside", (36, -30, 105), 40, 60)]),
        (21, "Servo plugs S1..S6 · motors M1..M4", [("inside", (g.BOARD_CX - 5, g.BOARD_CY + 18, 120), 70, 0)]),
        (22, "Rocker switch (deck)", [("top", (g.SWITCH[0], g.SWITCH[1], 152), -30, -45)]),
    ]
    for n, _name, spots in PARTS:
        for view, pt, dx, dy in spots:
            balloon(n, view, pt, dx, dy)

    # ---- parts list (bottom, full width)
    lx, ly = 70, row3 + 10
    cols = 3
    rows_ = (len(PARTS) + cols - 1) // cols
    PLW = (SHEET_W - 140) * 0.6
    colw = PLW / cols
    e(f'<rect x="{lx}" y="{ly - 34}" width="{PLW:.0f}" height="{rows_ * 27 + 52}" rx="8" fill="#f5f7f9" '
      f'stroke="#cfd8dc" stroke-width="1.5"/>')
    t(lx + 18, ly - 14, "PARTS LIST", 16, "start", "bold", "#37474f")
    for i, (n, name, _s) in enumerate(PARTS):
        col, row = divmod(i, rows_)
        ccx, cyy = lx + 30 + col * colw, ly + 16 + row * 27
        e(f'<circle cx="{ccx:.1f}" cy="{cyy:.1f}" r="10.5" fill="#fff" stroke="{ORANGE}" stroke-width="1.8"/>')
        t(ccx, cyy + 1, str(n), 12, weight="bold", fill=ORANGE)
        t(ccx + 20, cyy, name, 15.5, "start", "normal", "#37474f")

    # ---- notes (right of the rear view / under the 3D view)
    nx = lx + PLW + 30
    ny = ly + 10
    nw = SHEET_W - 70 - nx
    rows = [("Overall size", f"{L:.0f} × {Wd:.0f} × {Ht:.0f} mm (L × W × H)"),
            ("Wheels", f"6 × ⌀{2 * g.Z_AXLE:.0f} × {g.WHEEL_W:.0f} mm, wheelbase {2 * g.WHEEL_X:.0f}, track {2 * g.YW:.0f}"),
            ("Suspension", "rocker-bogie + differential bar, rocker ±12°, bogies ±18°"),
            ("Obstacles", "climbs 30 mm rocks with all 6 wheels on the ground"),
            ("Steering", "4 corner wheels ±45°, spin turn on the spot"),
            ("Clearance", f"{g.BODY_Z0:.0f} mm under the body, deck at {g.Z_DECK:.0f} mm"),
            ("Electronics", "micro:bit V2 + micro:Driver: S1–S4 steering, S5 / S6 mast, M1–M4 motors, P1 / P2 sonar")]
    e(f'<rect x="{nx}" y="{ny - 18}" width="{nw}" height="{len(rows) * 31 + 22}" rx="8" fill="#fff8f2" '
      f'stroke="#ffcc80" stroke-width="1.5"/>')
    for i, (k, v) in enumerate(rows):
        ry = ny + 6 + i * 31
        t(nx + 20, ry, k, 15, "start", "bold", "#5d4037")
        t(nx + 140, ry, v, 15, "start", "normal", "#37474f")
    e("</svg>")

    svg_path = os.path.join(IMG, "mars_2D_design_sheet.svg")
    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
    print("  wrote", os.path.basename(svg_path), f"({SHEET_W} x {SHEET_H})")
    svg_to_png(svg_path, os.path.join(IMG, "mars_2D_design_sheet.png"), SHEET_W, SHEET_H)


def svg_to_png(svg_path, png_path, W, H):
    exe = next((c for c in CHROME if os.path.exists(c)), None)
    if not exe:
        print("  (no Chrome/Edge found - open the SVG in a browser instead)")
        return
    d = os.path.dirname(svg_path)
    html = os.path.join(d, "_sheet.html")
    with open(html, "w", encoding="utf-8") as f:
        f.write(f"<html><body style='margin:0'><img src='{os.path.basename(svg_path)}' "
                f"width='{W}' height='{H}'></body></html>")
    tmp = os.path.join(d, "_sheet_full.png")
    subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--allow-file-access-from-files", f"--window-size={W + 40},{H + 200}",
                    f"--screenshot={tmp}", "file:///" + html.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=180)
    Image.open(tmp).convert("RGB").crop((0, 0, W, H)).save(png_path, optimize=True)
    os.remove(tmp)
    os.remove(html)
    print("  wrote", os.path.basename(png_path))


if __name__ == "__main__":
    main()

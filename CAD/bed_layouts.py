#!/usr/bin/env python3
"""NAFSAN MARS R1 - combined print beds for a 200 x 200 mm printer bed.

  BED 1  body                                       (the big one, ~9 h)
  BED 2  deck + 2 rockers
  BED 3  4 wheels
  BED 4  6 wheel legs + 4 steering brackets
  BED 5  2 wheels + 2 bogies + differential bar + 2 links
  BED 6  mast + head + RTG + antenna + arm           (the "looks" bed)

Every part is in its print orientation (see rover_generator.print_parts). A small shelf packer
places the parts at least GAP mm apart (bounding boxes) inside 190 x 190 mm (5 mm margin).
Also writes each single part to STL/single_parts/ for reprints.

Run: python bed_layouts.py   ->  ../STL/*.stl, ../STL/preview_*.png, ../Images/bed_*_layout.png
"""
import os
import shutil

import numpy as np

import rover_generator as g
import scene

BED, MARGIN, GAP = 200.0, 5.0, 7.0
USE = BED - 2 * MARGIN
OUT = os.path.join(g.ROOT, "STL")
SINGLE = os.path.join(OUT, "single_parts")

COL = {"01_body": scene.BODY_C, "02_deck": scene.DECK_C, "03_rocker_x2": scene.ALU, "04_bogie_x2": scene.ALU,
       "05_steering_bracket_x4": scene.DARK, "06_wheel_leg_x6": scene.DARK, "07_wheel_x6": scene.WHEEL_C,
       "08_mast": scene.MAST_C, "09_head_face_down": scene.MAST_C, "10_diff_bar": scene.DARK,
       "11_diff_link_x2": scene.LINK_C, "12_rtg": scene.RTG_C, "13_antenna": scene.GOLD_C, "14_arm": scene.ARM_C}

BEDS = [
    ("BED_1_body", [("01_body", 1)]),
    ("BED_2_deck_2rockers", [("02_deck", 1), ("03_rocker_x2", 2)]),
    ("BED_3_4wheels", [("07_wheel_x6", 4)]),
    ("BED_4_6legs_4brackets", [("06_wheel_leg_x6", 6), ("05_steering_bracket_x4", 4)]),
    ("BED_5_2wheels_bogies_bar_links", [("04_bogie_x2", 2), ("10_diff_bar", 1), ("07_wheel_x6", 2),
                                        ("11_diff_link_x2", 2)]),
    ("BED_6_mast_head_rtg_antenna_arm", [("14_arm", 1), ("09_head_face_down", 1), ("12_rtg", 1),
                                         ("13_antenna", 1), ("08_mast", 1)]),
]

TITLES = ["BED 1: body", "BED 2: deck + 2 rockers", "BED 3: 4 wheels", "BED 4: 6 wheel legs + 4 steering brackets",
          "BED 5: 2 wheels, 2 bogies, diff bar, 2 links", "BED 6: mast, head, RTG, antenna, arm"]


def size(m):
    bb = m.bounding_box()
    return bb[3] - bb[0], bb[4] - bb[1]


def to_origin(m):
    bb = m.bounding_box()
    return m.translate((-bb[0], -bb[1], -bb[2]))


def pack(items):
    """Shelf packing: items = [(name, Manifold)], tries both 0 and 90 deg per part.
    Returns [(name, Manifold placed with its lower-left corner inside [0, USE]^2)]."""
    # tallest-first, each part laid long side along x unless it does not fit
    prepped = []
    for n, m in items:
        w, d = size(m)
        if d > w and d <= USE:
            m = m.rotate((0, 0, 90))
        prepped.append((n, to_origin(m)))
    prepped.sort(key=lambda t: -size(t[1])[1])
    out, x, y, row_h = [], 0.0, 0.0, 0.0
    for n, m in prepped:
        placed = False
        for cand in (m, to_origin(m.rotate((0, 0, 90)))):
            w, d = size(cand)
            if x > 0 and (x + w > USE or d > row_h + 0.01):
                continue
            if y + d > USE:
                continue
            out.append((n, cand.translate((x, y, 0))))
            x += w + GAP
            row_h = max(row_h, d)
            placed = True
            break
        if not placed:                       # new shelf
            x, y = 0.0, y + row_h + GAP
            row_h = 0.0
            for cand in (m, to_origin(m.rotate((0, 0, 90)))):
                w, d = size(cand)
                if w <= USE and y + d <= USE:
                    out.append((n, cand.translate((x, y, 0))))
                    x += w + GAP
                    row_h = d
                    placed = True
                    break
        if not placed:
            raise RuntimeError(f"{n} does not fit")
    return out


def check(name, parts):
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            (na, a), (nb, b) = parts[i], parts[j]
            a, b = a.bounding_box(), b.bounding_box()
            gap = max(b[0] - a[3], a[0] - b[3], b[1] - a[4], a[1] - b[4])
            assert gap >= GAP - 0.01, f"{name}: {na} and {nb} only {gap:.1f} mm apart"
    allb = g.union([p for _, p in parts]).bounding_box()
    w, d, h = allb[3] - allb[0], allb[4] - allb[1], allb[5] - allb[2]
    assert w <= USE + 1e-6 and d <= USE + 1e-6, f"{name}: {w:.0f} x {d:.0f} mm is too big"
    assert abs(allb[2]) < 1e-6, f"{name}: not on the bed"
    print(f"  {name}: layout {w:.0f} x {d:.0f} x {h:.0f} mm, {len(parts)} parts >= {GAP:.0f} mm apart  OK")


def centre(parts):
    bb = g.union([p for _, p in parts]).bounding_box()
    dx, dy = -(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2
    return [(n, p.translate((dx, dy, 0))) for n, p in parts]


def mtris(m):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float64)
    return scene.subdivide(v[np.asarray(mesh.tri_verts)])


def render_bed(title, parts, path):
    plate = g.box(-BED / 2, BED / 2, -BED / 2, BED / 2, -1.5, -0.2)
    T = [(mtris(plate), (95, 130, 175))]
    T += [(mtris(p), COL[n.split("#")[0]]) for n, p in parts]
    im, _ = scene.render(T, None, az=-35, el=52, W=1200, Hh=900, fill=0.8,
                         centre=np.array([0.0, 0.0, -40.0]) if False else None)
    from PIL import ImageDraw, ImageFont
    d = ImageDraw.Draw(im)
    try:
        f = ImageFont.truetype("arialbd.ttf", 30)
        f2 = ImageFont.truetype("arial.ttf", 20)
    except OSError:
        f = f2 = ImageFont.load_default()
    d.text((28, 22), "NAFSAN MARS R1  -  " + title, fill=(30, 36, 48), font=f)
    d.text((28, 62), "200 x 200 mm bed  |  PLA/PETG 0.2 mm, 3 walls, 20 % infill  |  no supports",
           fill=(70, 78, 92), font=f2)
    im.save(path)
    print("  image", os.path.relpath(path, g.ROOT))


def main():
    os.makedirs(SINGLE, exist_ok=True)
    for f in os.listdir(OUT):
        if (f.endswith(".stl") and f != "NAFSAN_electronics_carrier.stl") or f.startswith("preview_"):
            os.remove(os.path.join(OUT, f))
    P = g.print_parts()
    print("Single parts:")
    for n, (m, qty, desc) in P.items():
        g.save_stl(g.on_bed(m), "MARS_" + n + ".stl", SINGLE)

    count = {}
    print("Print beds:")
    for i, (name, spec) in enumerate(BEDS, 1):
        items = []
        for n, q in spec:
            for k in range(q):
                items.append((f"{n}#{k}", P[n][0]))
                count[n] = count.get(n, 0) + 1
        parts = centre(pack(items))
        check(name, parts)
        g.save_stl(g.union([p for _, p in parts]), f"NAFSAN_MARS_{name}.stl", OUT)
        png = os.path.join(g.IMG_DIR, f"bed_{i}_layout.png")
        render_bed(TITLES[i - 1], parts, png)
        shutil.copy2(png, os.path.join(OUT, f"preview_bed_{i}_layout.png"))
    for n, (m, qty, desc) in P.items():
        assert count.get(n, 0) == qty, f"{n}: {count.get(n, 0)} on the beds, need {qty}"
    print("  every part is on a bed the right number of times  OK")
    shutil.copy2(os.path.join(g.IMG_DIR, "rover_iso.png"), os.path.join(OUT, "preview_finished_rover.png"))


if __name__ == "__main__":
    main()

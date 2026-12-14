#!/usr/bin/env python3
"""NAFSAN MARS R1 - step-by-step assembly pictures with labels (callouts) for the build guide.

Run: python assembly_guide.py   ->  ../Images/guide/*.png   (a few minutes)
     ONLY=guide_03 python assembly_guide.py   renders just the pictures whose name contains guide_03
"""
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import rover_generator as g
import scene

OUT = os.path.join(g.IMG_DIR, "guide")
BG = (244, 246, 250)
INK = (38, 50, 56)
ACCENT = (216, 67, 21)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_TITLE, F_LAB, F_SUB = font(FONT_B, 30), font(FONT_B, 19), font(FONT_R, 16)
LEFT = ("FL", "ML", "RL")


def build(pose=None, offsets=None, **kw):
    """-> (tri items, {tag: (min, max) of its points})"""
    T, boxes = [], {}
    for key, tag, M in scene.layout(pose, **kw):
        d = None if offsets is None else offsets.get(tag, offsets.get(key))
        for tr, c in scene.geometry_tris(key):
            w = tr @ M[:3, :3].T + M[:3, 3]
            if d is not None:
                w = w + np.asarray(d, float)
            T.append((w, c))
            p = w.reshape(-1, 3)
            lo, hi = p.min(0), p.max(0)
            if tag in boxes:
                lo, hi = np.minimum(lo, boxes[tag][0]), np.maximum(hi, boxes[tag][1])
            boxes[tag] = (lo, hi)
    return T, boxes


def shot(T, boxes, name, title, labels, az=-35, el=28, W=1100, H=820, margin=300, floor=True, extra=None):
    """labels: (text, tag or xyz[, 'L'/'R'][, dz]) - text 'Bold line|smaller line|...'."""
    only = os.environ.get("ONLY")
    if only and not any(k in name for k in only.split(",")):
        return
    fl = scene.studio_floor(reach=900) if floor else None
    img, view = scene.render(T, None, az=az, el=el, W=W, Hh=H, bg=BG, fill=0.86, floor=fl, extra=extra)
    top = 70
    canvas = Image.new("RGB", (W + 2 * margin, H + top + 20), BG)
    canvas.paste(img, (margin, top))
    d = ImageDraw.Draw(canvas)
    d.rectangle([0, 0, canvas.width, 8], fill=ACCENT)
    d.text((28, 22), title, font=F_TITLE, fill=INK)
    anchors = []
    for lab in labels:
        text, p = lab[0], lab[1]
        if isinstance(p, str):
            lo, hi = boxes[p]
            p = (lo + hi) / 2
        ax, ay = scene.project(view, [p], view["ss"])[0]
        ax, ay = ax + margin, ay + top
        side = lab[2] if len(lab) > 2 and lab[2] else ("L" if ax < margin + W / 2 else "R")
        lines = text.split("|")
        anchors.append(dict(ax=ax, ay=ay, side=side, lines=lines, h=24 + 20 * (len(lines) - 1)))
    for side in "LR":
        grp = sorted([a for a in anchors if a["side"] == side], key=lambda a: a["ay"])
        y = top + 10
        for a in grp:
            a["ly"] = max(a["ay"] - a["h"] / 2, y)
            y = a["ly"] + a["h"] + 12
        ymax = canvas.height - 10
        for a in reversed(grp):
            if a["ly"] + a["h"] > ymax:
                a["ly"] = ymax - a["h"]
            ymax = a["ly"] - 12
    for a in anchors:
        left = a["side"] == "L"
        tx = margin - 22 if left else margin + W + 22
        ly_mid = a["ly"] + 12
        ex = margin - 12 if left else margin + W + 12
        d.line([(a["ax"], a["ay"]), (ex, ly_mid)], fill=ACCENT, width=2)
        d.line([(ex, ly_mid), (tx + (6 if left else -6), ly_mid)], fill=ACCENT, width=2)
        d.ellipse([a["ax"] - 5, a["ay"] - 5, a["ax"] + 5, a["ay"] + 5], fill=ACCENT, outline=(255, 255, 255), width=2)
        y = a["ly"]
        for i, ln in enumerate(a["lines"]):
            f = F_LAB if i == 0 else F_SUB
            w = d.textlength(ln, font=f)
            d.text((tx - w if left else tx, y), ln, font=f, fill=INK if i == 0 else (84, 110, 122))
            y += 24 if i == 0 else 20
    canvas.save(os.path.join(OUT, name), optimize=True)
    print("  picture", name)


def side_tags(t):
    ws = ("FL", "ML", "RL") if t == "L" else ("FR", "MR", "RR")
    tags = {f"rocker_{t}", f"bogie_{t}", f"pivot_nut_{t}"}
    for w in ws:
        tags |= {f"{k}_{w}" for k in ("leg", "wheel", "motor", "bracket", "steer_servo", "steer_horn")}
    return tags


def corner_tags(w):
    return {f"{k}_{w}" for k in ("leg", "wheel", "motor", "bracket", "steer_servo", "steer_horn")}


def parts_overview():
    P = g.print_parts()
    names = {"01_body": "Body", "02_deck": "Deck", "03_rocker_x2": "Rocker ×2", "04_bogie_x2": "Bogie ×2",
             "05_steering_bracket_x4": "Steering bracket ×4", "06_wheel_leg_x6": "Wheel leg ×6",
             "07_wheel_x6": "Wheel ×6", "08_mast": "Mast", "09_head_face_down": "Head",
             "10_diff_bar": "Differential bar", "11_diff_link_x2": "Diff. link ×2", "12_rtg": "RTG",
             "13_antenna": "Antenna", "14_arm": "Robot arm"}
    col = {"01_body": scene.BODY_C, "02_deck": scene.DECK_C, "03_rocker_x2": scene.ALU, "04_bogie_x2": scene.ALU,
           "05_steering_bracket_x4": scene.DARK, "06_wheel_leg_x6": scene.DARK, "07_wheel_x6": scene.WHEEL_C,
           "08_mast": scene.MAST_C, "09_head_face_down": scene.MAST_C, "10_diff_bar": scene.DARK,
           "11_diff_link_x2": scene.LINK_C, "12_rtg": scene.RTG_C, "13_antenna": scene.GOLD_C, "14_arm": scene.ARM_C}
    order = list(P)
    T, boxes = [], {}
    cell = 200.0
    for i, n in enumerate(order):
        m = g.on_bed(P[n][0])
        bb = m.bounding_box()
        r, c = divmod(i, 5)
        m = m.translate((c * cell - (bb[0] + bb[3]) / 2, -r * cell - (bb[1] + bb[4]) / 2, 0))
        mesh = m.to_mesh()
        v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float64)
        tr = scene.subdivide(v[np.asarray(mesh.tri_verts)])
        T.append((tr, col[n]))
        p = tr.reshape(-1, 3)
        boxes[n] = (p.min(0), p.max(0))
    labels = [(f"{i + 1:02d}  {names[n]}|{g.print_parts()[n][2]}", n) for i, n in enumerate(order)]
    shot(T, boxes, "guide_01_printed_parts.png", "Step 1 · Print the parts (14 STL files, 6 beds)", labels,
         az=-30, el=55, W=1200, H=820, margin=330)


def main():
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".png") and not os.environ.get("ONLY"):
            os.remove(os.path.join(OUT, f))
    parts_overview()

    # 2 - wheel module
    w = "FL"
    T, B = build(only=corner_tags(w) - {f"bracket_{w}", f"steer_servo_{w}", f"steer_horn_{w}"},
                 offsets={f"wheel_{w}": (0, 75, 0), f"motor_{w}": (0, 35, 0)})
    shot(T, B, "guide_02_wheel_module.png", "Step 2 · Wheel modules (make 6)",
         [("Wheel leg|printed, side plate inside", f"leg_{w}"),
          ("TT gear motor|2 × M3 × 30 screws + nuts|wires point up", f"motor_{w}"),
          ("Wheel|push onto the D-shaft|(M2 × 8 screw into the shaft end)", f"wheel_{w}")], az=-30, el=22, W=900, H=720)

    # 3 - steering
    T, B = build(only=corner_tags(w), offsets={f"steer_horn_{w}": (0, 0, 18), f"steer_servo_{w}": (0, 0, 45),
                                                f"bracket_{w}": (0, 0, 80)})
    shot(T, B, "guide_03_steering_corner.png", "Step 3 · Steering corners (front + rear: make 4)",
         [("Steering bracket|2 × M3 × 25 + nuts to the beam|servo flange screws", f"bracket_{w}"),
          ("MG90S (or SG90) servo|hangs shaft-down", f"steer_servo_{w}"),
          ("Double servo horn|screwed onto the leg top|fit it in calibrate pose 'C'", f"steer_horn_{w}"),
          ("Wheel module|from step 2", f"leg_{w}")], az=-35, el=24, W=900, H=760)

    # 4 - one side: rocker + bogie
    T, B = build(only=side_tags("L"), offsets={**{t: (0, 0, -45) for t in
                                                 ["bogie_L"] + [f"{k}_{x}" for x in ("ML", "RL") for k in
                                                                ("leg", "wheel", "motor", "bracket", "steer_servo",
                                                                 "steer_horn")]}})
    shot(T, B, "guide_04_rocker_bogie.png", "Step 4 · Rocker-bogie side (make a left and a right)",
         [("Rocker|front corner + pivot to the body", "rocker_L"),
          ("Bogie|middle wheel + rear corner", "bogie_L"),
          ("Bogie pivot|M3 × 25, head on the body side|nyloc outside, must swing freely", (-g.WHEEL_X / 2, g.YW - 39, 126 - 22)),
          ("Front steering corner", "bracket_FL"), ("Rear steering corner", "bracket_RL"),
          ("Middle wheel|no steering, 2 × M3 × 12|self-tapping into the bogie", "leg_ML")], az=-90 + 25, el=14, W=1000, H=720)

    # 5 - electronics in the body
    el_tags = {"body", "board", "buck", "battery"}
    T, B = build(only=el_tags, deck_on=False,
                 offsets={k: (0, 0, 55) for k in ("board", "buck", "battery")})
    shot(T, B, "guide_05_electronics.png", "Step 5 · Electronics into the body (wire it as the diagram)",
         [("electronics carrier + micro:bit|4 × M3 × 6 on the stand-offs|display to the rear-wall window", "board"),
          ("2 × 18650 holder|velcro / foam tape", "battery"),
          ("5 V 5 A buck converter|set 5.0 V first!", "buck"),
          ("Rear window|micro:bit display + buttons A / B", (-g.BODY_X, g.BOARD_CY, 132)),
          ("Body|motor + servo cables enter|through the side slots", "body", "R")], az=-140, el=48, W=1000, H=760)

    # 6 - sides onto the body
    off = {t: (0, 45, 0) for t in side_tags("L")}
    off.update({t: (0, -45, 0) for t in side_tags("R")})
    T, B = build(deck_on=False, skip=("board", "plugs", "buck", "battery"), offsets=off)
    shot(T, B, "guide_06_sides_on_body.png", "Step 6 · Mount both sides on the body",
         [("Rocker pivot|M3 × 20 bolt from inside|nut in the rocker's hex trap", "pivot_nut_L"),
          ("Left side|from step 4", "rocker_L"), ("Right side", "rocker_R"),
          ("Cables|through the body slots, then wire up", "body")], az=-30, el=30, W=1000, H=740)

    # 7 - deck + differential
    deco = ("mast", "head", "pan_servo", "pan_horn", "tilt_servo", "tilt_horn", "sr04", "rtg", "hga", "arm")
    T, B = build(skip=deco, offsets={"deck": (0, 0, 35), "switch": (0, 0, 35), "deck_screws": (0, 0, 90),
                                     "bar": (0, 0, 95), "link_L": (0, 0, 60), "link_R": (0, 0, 60)})
    shot(T, B, "guide_07_deck_differential.png", "Step 7 · Deck + differential bar",
         [("Differential bar|M3 × 25 + nyloc pivot on the deck|must rock freely", "bar"),
          ("Differential links|M3 × 20 + nyloc at both ends", "link_L"),
          ("Deck|4 × M3 × 10 into the corner posts", "deck"),
          ("Deck switch|KCD1 rocker, snaps in", "switch")], az=-35, el=30, W=1000, H=760)

    # 8 - camera mast
    mt = ("mast", "head", "pan_servo", "pan_horn", "tilt_servo", "tilt_horn", "sr04", "deck")
    T, B = build(only=set(mt), offsets={"mast": (0, 0, 30), "pan_horn": (0, 0, 30), "head": (0, 0, 70),
                                         "sr04": (40, 0, 70), "tilt_horn": (0, 0, 70), "tilt_servo": (0, 0, 30)})
    shot(T, B, "guide_08_mast.png", "Step 8 · Camera mast (pan + tilt) with the HC-SR04 eyes",
         [("Pan servo SG90|hangs under the deck", "pan_servo"),
          ("Mast|on the pan horn (2 × M2)", "mast"),
          ("Tilt servo SG90|in the top of the mast", "tilt_servo"),
          ("Head|on the tilt horn", "head"),
          ("HC-SR04|clips into the head front", "sr04")], az=-50, el=18, W=900, H=800)

    # 9 - decorations
    T, B = build(offsets={"rtg": (-40, 0, 30), "hga": (0, 0, 45), "arm": (40, 0, 0)})
    shot(T, B, "guide_09_decorations.png", "Step 9 · Mars look: RTG, antenna and robot arm",
         [("RTG (power source look)|peg into the rear cradle", "rtg"),
          ("High-gain antenna|peg into the deck hole", "hga"),
          ("Robot arm|stowed on the front wall|2 × M3", "arm")], az=-40, el=24, W=1000, H=760)

    # 10 - finished
    T, B = build(scene.HERO_POSE)
    shot(T, B, "guide_10_finished.png", "Step 10 · Calibrate ('C'), pair the phone and explore!",
         [("Mast camera head|P/O look left/right, U/u up/down", "head"),
          ("4 steering corners|curve G/I/H/J, spin L/R", "steer_servo_FL"),
          ("Rocker-bogie|all 6 wheels stay on the ground", "rocker_R"),
          ("6 × TT motors|on the 2 DRV8833 drivers (M1..M4)", "motor_MR"),
          ("Deck switch", "switch"), ("RTG", "rtg")], az=-38, el=20, W=1000, H=760)


if __name__ == "__main__":
    main()

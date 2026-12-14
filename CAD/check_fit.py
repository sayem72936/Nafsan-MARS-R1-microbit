#!/usr/bin/env python3
"""NAFSAN MARS R1 - fit and collision tests.

  1. every part is a valid closed solid and fits a 200 x 200 mm bed
  2. the assembled rover: no two parts overlap (printed + bought parts)
  3. steering: every corner wheel through -45..+45 deg, plus the curve and spin poses
  4. suspension: rocker +-12 deg, bogies +-18 deg (with the wheels steered too)
  5. camera mast: pan -80..80 deg, tilt -30..35 deg
  6. on the ground: all 6 wheels touch, the body clears the ground; climbing a 30 mm rock
     under any wheel stays inside the tested suspension range
  7. differential bar clears the deck over the whole rocker range

Run:  python check_fit.py      (writes check_fit_report.txt next to this file)
"""
import itertools
import os

import numpy as np

import rover_generator as g
import lego
import scene
import terrain

ROCK_H = 30.0          # obstacle height the rover is rated for, mm
RANGE_R = 12           # rocker test range, deg
RANGE_B = 18           # bogie test range, deg
TOL = 1.0              # mm^3: overlaps smaller than this are rounding noise
LINES = []
FAILS = []

# parts that are meant to touch or nest (screw in its hole, beam resting on a bracket ...)
ALLOWED = {frozenset(p) for p in [
    ("steer_servo", "steer_horn"), ("pan_servo", "pan_horn"), ("tilt_servo", "tilt_horn"), ("board", "plugs"),
]}


def log(s):
    print(s)
    LINES.append(s)


def placed(pose=None, **kw):
    out = []
    for key, tag, M in scene.layout(pose, **kw):
        ms = [g.place(m, M) for m, _ in scene.geometry(key)]
        m = g.union(ms)
        out.append((key, tag, m, np.array(m.bounding_box())))
    return out


def overlaps(parts, only_tags=None, label=""):
    bad = []
    for (ka, ta, ma, ba), (kb, tb, mb, bb) in itertools.combinations(parts, 2):
        if only_tags is not None and ta not in only_tags and tb not in only_tags:
            continue
        if frozenset((ka, kb)) in ALLOWED:
            continue
        if np.any(ba[:3] > bb[3:] - 0.05) or np.any(bb[:3] > ba[3:] - 0.05):
            continue
        v = (ma ^ mb).volume()
        if v > TOL:
            bad.append((ta, tb, v))
    for ta, tb, v in bad:
        FAILS.append(f"{label}: {ta} overlaps {tb} ({v:.1f} mm3)")
    return bad


def check(name, ok, detail=""):
    log(f"  [{'ok' if ok else 'FAIL'}] {name}{('  ' + detail) if detail else ''}")
    if not ok:
        FAILS.append(name + (" " + detail if detail else ""))


def main():
    log("NAFSAN MARS R1 - fit report")
    log("=" * 60)
    log("1. Parts")
    for name, (m, qty, desc) in g.print_parts().items():
        bb = m.bounding_box()
        sx, sy = bb[3] - bb[0], bb[4] - bb[1]
        check(f"{name:28s} {sx:5.1f} x {sy:5.1f} x {bb[5]-bb[2]:5.1f} mm, x{qty}",
              m.status().name == "NoError" and min(sx, sy) <= 190 and max(sx, sy) <= 190)

    log("2. Assembled rover (neutral pose)")
    P0 = placed()
    bad = overlaps(P0, label="neutral")
    check(f"{len(P0)} parts, no overlaps", not bad, "; ".join(f"{a}/{b} {v:.0f}" for a, b, v in bad[:6]))
    mbt = g.Z_BRD + g.mb_hw.MB_TOP
    check(f"micro:bit top {mbt:.0f} mm stays under the deck ({g.BODY_Z1:.0f} mm)", mbt < g.BODY_Z1 - 1.0)
    look = g.mb_hw.window_cutter(g.BOARD_CX, g.BOARD_CY, g.Z_BRD, g.MB_ROT, depth=30.0, w0=g.mb_hw.MB_Z0 + 10.0,
                                 w1=g.mb_hw.MB_TOP - 2.0, margin=-1.0)
    v = (look ^ g.body()).volume()
    check("micro:bit display and buttons A / B look out through the rear-wall window", v < TOL, f"({v:.1f} mm3 blocked)")
    reg = g.mb_hw.to_robot(g.mb_hw.REG[1], 0.0, 4.0, g.BOARD_CX, g.BOARD_CY, g.Z_BRD, g.MB_ROT)
    check(f"AMS1117 regulator inside the body (y {reg[1]:.0f}, wall {-(g.BODY_Y - g.BODY_WALL):.1f})",
          abs(reg[1]) < g.BODY_Y - g.BODY_WALL - 2)

    log("3. Steering")
    moving = lambda w: {f"leg_{w}", f"wheel_{w}", f"motor_{w}", f"steer_horn_{w}"}
    for w in g.STEERED:
        worst = []
        for d in (-45, -30, -15, 15, 30, 45):
            P = placed({"steer": {w: d}})
            b = overlaps(P, only_tags=moving(w), label=f"steer {w} {d:+d}")
            worst += b
        check(f"{w}: -45..+45 deg", not worst, "; ".join(f"{a}/{b}" for a, b, v in worst[:4]))
    for name, st in (("curve left", {"FL": 26, "FR": 18, "RL": -26, "RR": -18}),
                     ("spin", scene.SPIN_POSE["steer"]),
                     ("all 45 deg", {w: 45 for w in g.STEERED}), ("all -45 deg", {w: -45 for w in g.STEERED})):
        P = placed({"steer": st})
        tags = set().union(*[moving(w) for w in g.STEERED])
        b = overlaps(P, only_tags=tags, label=name)
        check(f"pose: {name}", not b, "; ".join(f"{a}/{b}" for a, b, v in b[:4]))

    log("4. Suspension")
    susp_tags = {"rocker_L", "rocker_R", "bogie_L", "bogie_R", "link_L", "link_R", "bar"} | \
        {f"{k}_{w}" for k in ("leg", "wheel", "motor", "bracket", "steer_servo", "steer_horn") for w in g.WHEELS}
    for phi in (-RANGE_R, RANGE_R):
        for bl, br in ((-RANGE_B, RANGE_B), (RANGE_B, -RANGE_B), (RANGE_B, RANGE_B), (-RANGE_B, -RANGE_B)):
            for st in ({}, scene.SPIN_POSE["steer"]):
                pose = {"rocker": phi, "bogie": {"L": bl, "R": br}, "steer": st}
                b = overlaps(placed(pose), only_tags=susp_tags, label=f"rocker {phi} bogie {bl}/{br}")
                check(f"rocker {phi:+d}, bogies {bl:+d}/{br:+d}{', spin wheels' if st else ''}", not b,
                      "; ".join(f"{a}/{b}" for a, b, v in b[:4]))

    log("5. Camera mast")
    mt = {"mast", "head", "tilt_servo", "tilt_horn", "pan_horn", "sr04"}
    worst = []
    for pan in (-80, -40, 0, 40, 80):
        for tilt in (-30, 0, 35):
            worst += overlaps(placed({"pan": pan, "tilt": tilt}), only_tags=mt, label=f"mast pan {pan} tilt {tilt}")
    check("pan -80..80, tilt -30..35", not worst, "; ".join(f"{a}/{b}" for a, b, v in worst[:4]))

    log("6. Ground")
    F = g.frames()
    zs = [g.apply_pts(F["wheel" + w], [(0, 0, 0)])[0][2] - (g.WHEEL_R + g.GROUSER) for w in g.WHEELS]
    check("all 6 wheels on the ground (neutral)", max(abs(z) for z in zs) < 0.01)
    lowest = min(b[2] for k, t, m, b in P0 if not k.startswith(("wheel", "leg", "motor")))
    check(f"ground clearance under the body {g.BODY_Z0:.0f} mm, lowest non-wheel part {lowest:.0f} mm", lowest > 60)
    lowleg = min(b[2] for k, t, m, b in P0 if k in ("leg", "motor"))
    check(f"wheel legs / motors {lowleg:.0f} mm above the ground", lowleg > 15)
    worst_r, worst_ang = 0, 0
    for w in g.WHEELS:
        x = g.WHEEL_POS[w[0]]
        y = g.YW * g.side_of(w)
        hf = terrain.height_fn([(x, y, ROCK_H, 30.0)])
        q = terrain.solve_pose(hf, 0, 0, 0)
        st = terrain._wheel_state(q, 0, 0, 0, {})
        res = max(abs(c[2] - g.Z_AXLE - (terrain.wheel_centre_height(hf, c[:2], t) - terrain.R_WHEEL)) for c, t in st)
        worst_r = max(worst_r, res)
        worst_ang = max(worst_ang, abs(q[3]) / RANGE_R, abs(q[4]) / RANGE_B, abs(q[5]) / RANGE_B)
        log(f"     {ROCK_H:.0f} mm rock under {w}: body {q[0]:+5.1f} mm, pitch {q[1]:+5.1f}, roll {q[2]:+5.1f}, "
            f"rocker {q[3]:+5.1f}, bogies {q[4]:+5.1f}/{q[5]:+5.1f} deg")
    check(f"suspension solver: all wheels touch on a {ROCK_H:.0f} mm rock", worst_r < 0.5, f"(worst {worst_r:.2f} mm)")
    check(f"{ROCK_H:.0f} mm rocks stay inside the tested range (rocker {RANGE_R}, bogie {RANGE_B} deg)", worst_ang <= 1.0)

    log("7. Differential bar")
    hit, lo = [], 1e9
    for phi in np.linspace(-RANGE_R, RANGE_R, 11):
        Fp = g.frames({"rocker": phi})
        bar = g.place(g.diff_bar(), Fp["bar"])
        if (g.deck() ^ bar).volume() > TOL or (g.body() ^ bar).volume() > TOL:
            hit.append(phi)
        # clearance over the deck (|y| < body half width)
        clip = bar ^ g.box(-200, 200, -g.BODY_Y, g.BODY_Y, 0, 400)
        lo = min(lo, clip.bounding_box()[2] - g.Z_DECK)
    check(f"bar clears the deck for rocker -{RANGE_R}..{RANGE_R} deg (closest {lo:.1f} mm above the deck top)", not hit)

    log("8. Brick mounts (fit LEGO(R) bricks): 2 x 4 studs on the deck, 2 x 4 sockets under the body")
    others = []
    poses = [None, scene.HERO_POSE, {"rocker": -RANGE_R}, {"rocker": RANGE_R}, scene.SPIN_POSE] + \
        [{"pan": p, "tilt": t} for p in (-80, -40, 0, 40, 80) for t in (-30, 35)]
    for i, pose in enumerate(poses):
        others += [(f"{k} (pose {i})", m) for k, t, m, b in placed(pose) if k not in ("body", "deck")]
    lego.mount_checks(check, g.deck(), g.ROOF_MOUNT, g.Z_DECK, g.body(), g.UNDER_MOUNT, g.BODY_Z0, others=others)

    log("=" * 60)
    if FAILS:
        log(f"{len(FAILS)} PROBLEM(S):")
        for f in FAILS:
            log("  - " + f)
    else:
        log("ALL CHECKS PASSED")
    with open(os.path.join(g.HERE, "check_fit_report.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(LINES) + "\n")


if __name__ == "__main__":
    main()

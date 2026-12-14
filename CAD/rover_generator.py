#!/usr/bin/env python3
"""
NAFSAN MARS R1 - parametric 3D model generator
==============================================
A 6-wheel Mars rover in the style of NASA's Curiosity / Perseverance:
  * rocker-bogie suspension with a differential bar (all 6 wheels stay on the ground over rocks)
  * 6 x TT gear motors (one in every wheel leg), driven by the electronics carrier's 4 motor outputs
  * 4 x MG90S / SG90 steering servos on the corner wheels (Ackermann turns + turning on the spot)
  * camera mast with 2 SG90 servos (pan + tilt) and the HC-SR04 "eyes" in the mast head
  * BBC micro:bit V2 (Bluetooth built in) on a DFRobot electronics carrier, 2 x 18650 cells, 5 V / 5 A buck
  * decorative RTG power unit, high-gain antenna and stowed robot arm

Run:   python rover_generator.py       (writes CAD/build/*.stl and the Images/*.png pictures)
Then:  python check_fit.py             (fit / collision tests - must say ALL CHECKS PASSED)
       python bed_layouts.py           (200 x 200 mm print beds -> STL/)
Needs: pip install manifold3d numpy pillow

All dimensions in millimetres.  Robot coordinates (neutral pose, flat ground):
  x = forward, y = left, z = up, z = 0 is the GROUND.
"""
import math
import os
import struct
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, FillRule, JoinType, Manifold, OpType

import mb_hw
import lego
import text3d

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
STL_DIR = os.path.join(HERE, "build")
IMG_DIR = os.path.join(ROOT, "Images")

# ============================ PARAMETERS ===================================
SEG = 48

# ---- SG90 / MG90S micro servo (both have the same case) ----
SV_L, SV_W, SV_H = 22.8, 12.2, 22.7      # case length, width, height (no dome)
SV_SHAFT_END = 5.9                       # shaft centre -> nearest end of the case
FL_L, FL_T, FL_Z = 32.4, 2.5, 15.9       # flange length, thickness, case bottom -> flange underside
FL_HOLE = 27.8                           # flange screw hole spacing
DOME_R, DOME_TOP = 5.9, 26.0
SPLINE_R = 2.4
HORN_TOP = 32.4                          # case bottom -> outer face of the fitted horn
HORN_T = 1.6
HORN_HUB_R, HORN_HUB_H = 3.6, 4.0
HORN_ARM, HORN_ROOT_W, HORN_TIP_W = 14.0, 5.8, 4.0
HORN_HOLE = 11.5                         # hub -> the horn hole used for the M2 fixing screws
HORN_FIT, SV_FIT = 0.2, 0.3
PILOT_M2 = 1.7                           # pilot hole for the small servo screws
M3, M3_TAP = 3.4, 2.6                    # M3 clearance / self-tapping pilot

# ---- TT gear motor (yellow, 1:48, double shaft) ----
MOTOR_THICK = 18.8                       # along the shaft
MOTOR_W = 22.5                           # across (gearbox width)
MOTOR_LEN = 70.0
MOTOR_FRONT = 11.0                       # rounded gearbox nose -> shaft centre
MOTOR_HOLE_D = 20.0                      # shaft -> the 2 long mounting holes, along the motor
MOTOR_HOLE_DX = 8.75                     # holes are +- this across the motor (17.5 apart)
SHAFT_OUT = 9.0                          # shaft sticks out this far from each face
SHAFT_D, SHAFT_FLAT = 5.4, 3.7

# ---- wheels ----
WHEEL_R = 34.0                           # tread (rim) radius
GROUSER = 2.0                            # chevron grousers stand out this far -> 72 mm wheel
WHEEL_W = 30.0
RIM_T, DISC_T = 2.4, 3.0
WHEEL_GAP = 3.0                          # motor face -> wheel (room for the M3 pan heads)
N_GROUSER = 18

# ---- layout ----
WHEEL_X = 95.0                           # wheels at x = +95 (front), 0 (middle), -95 (rear)
YW = 100.0                               # wheel centre plane, |y|
Z_AXLE = WHEEL_R + GROUSER               # 36: axle height on flat ground

# wheel leg (fork), in the LEG frame: origin = wheel centre, y = outward, z = up
MOTOR_Y1 = -(WHEEL_W / 2 + WHEEL_GAP)            # motor outer face (-18)
MOTOR_Y0 = MOTOR_Y1 - MOTOR_THICK                # motor inner face (-36.8)
LEG_T = 5.0
LEG_Y0 = MOTOR_Y0 - LEG_T                        # leg side plate back face (-41.8)
LEG_HALF = 14.0                                  # leg half width (x)
LEG_ZTOP = 65.0                                  # top face of the leg top plate
LEG_PLATE = 4.0
LEG_ZBOT = -15.0
Z_SV0 = LEG_ZTOP - HORN_T + HORN_TOP             # steering servo case "bottom" (it hangs shaft-down): 95.8
BRK_T = 5.0
BRK_Z1 = Z_SV0 - (FL_Z + FL_T)                   # bracket top face = servo flange underside (77.4)
BRK_Z0 = BRK_Z1 - BRK_T                          # 72.4

# rocker / bogie beams (y = beam plane centre, leg/corner frame, outward +)
BOGIE_YC, ROCKER_YC, BEAM_T = -30.0, -39.0, 8.0
Z_BRK_W = Z_AXLE + BRK_Z1                        # 113.4 world: top of every steering bracket
Z_LEGTOP_W = Z_AXLE + LEG_ZTOP                   # 101 world: top of a wheel leg
P_ROCKER = (0.0, 132.0)                          # rocker pivot on the body side (x, z)
P_BOGIE = (-WHEEL_X / 2, 126.0)                  # bogie pivot on the rocker
FOOT_H = 14.0                                    # beam "feet" that sit on the brackets
X_LINK = 28.0                                    # differential link on the rocker (in front of the pivot)
LINK_Y = YW + ROCKER_YC + BEAM_T / 2 + 0.5 + 3.0  # link centre plane (68.5)
Z_BAR = 162.0                                    # differential bar axis height
X_BAR = X_LINK - 7.5                             # differential bar centre plane

# ---- body ----
BODY_X, BODY_Y = 75.0, 53.0                      # half sizes
BODY_Z0, BODY_Z1 = 88.0, 148.0
BODY_WALL, BODY_FLOOR, BODY_R = 2.5, 3.0, 6.0
DECK_T = 3.0
Z_DECK = BODY_Z1 + DECK_T                        # 151: deck top
DECK_POSTS = [(sx * 71.0, sy * 47.5) for sx in (1, -1) for sy in (1, -1)]
STANDOFF_H = 3.0
Z_FLOOR = BODY_Z0 + BODY_FLOOR                   # 91
Z_PCB = Z_FLOOR + STANDOFF_H                     # 97: underside of the electronics carrier board
Z_BRD = Z_PCB

# electronics carrier (PCA9685) at the back of the body, the micro:bit near the rear wall with its display and
# buttons looking out of a window in the rear wall (board rotated -90 deg: display faces -x)
BOARD_CX, BOARD_CY, MB_ROT = -40.5, -12.0, -90.0
MB_X = BOARD_CX + mb_hw.SOCKET_Y                 # -60.6: the micro:bit
BUCK = (15.0, 58.0, -41.0, -20.0)                # x0 x1 y0 y1 (foam tape), front right
BATT = (-7.0, 70.0, 2.0, 43.0)                    # 2 x 18650 holder footprint (foam tape / velcro), front left
BATT_H = 21.0
SWITCH = (-58.0, 25.0, 19.2, 13.2)               # KCD1 rocker cut-out in the deck (x, y, size x, size y)

# ---- mast ----
# ---- brick-compatible mounts (fit LEGO(R) bricks, see lego.py) ----
ROOF_MOUNT = (-17.0, 0.0, 0.0)               # 2 x 4 studs on the deck, behind the differential bar (x, y, turn)
UNDER_MOUNT = (0.0, 0.0, 0.0)                # 2 x 4 sockets under the body floor

MAST_X, MAST_Y = 50.0, -32.0                     # front right, like Perseverance's mast
Z_PAN0 = BODY_Z1 - (FL_Z + FL_T)                 # pan servo case bottom (hangs under the deck): 129.6
Z_PANHORN = Z_PAN0 + HORN_TOP                    # 162
MAST_R, MAST_RI = 9.0, 6.5
Z_TILT = 222.0                                   # tilt axis height
TILT_YS0 = -SV_H / 2                             # tilt servo case "bottom" (y, mast frame): servo centred on the mast
HEAD = dict(x0=-13.0, x1=13.0, y=26.0, z0=Z_TILT + 20.0, z1=Z_TILT + 48.0)
SR04_PCB = (45.0, 20.0, 1.6)
SR04_EYE_R, SR04_EYE_DY, SR04_EYE_L = 8.0, 13.0, 12.0

# ---- decoration ----
RTG_A = np.array([-66.0, 0.0, 163.0])            # RTG lower end
RTG_TILT = 30.0                                  # degrees above horizontal, pointing back
HGA_XY = (-30.0, 34.0)

BRAND, MODEL = "NAFSAN", "MARS R1"
ENGRAVE = 0.7

LEFT, RIGHT = 1, -1
WHEELS = ["FL", "ML", "RL", "FR", "MR", "RR"]
WHEEL_POS = {"F": WHEEL_X, "M": 0.0, "R": -WHEEL_X}
STEERED = ["FL", "RL", "FR", "RR"]


def side_of(w):
    return LEFT if w.endswith("L") else RIGHT


# ============================ HELPERS ======================================

def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_z(x, y, z0, z1, r, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def circle(x, y, r, seg=SEG):
    return CrossSection.circle(r, seg).translate((x, y))


def rect(x0, x1, y0, y1):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))


def rrect(x0, x1, y0, y1, r):
    return rect(x0, x1, y0, y1).offset(-r, JoinType.Round).offset(r, JoinType.Round, circular_segments=SEG)


def hull2(*cs):
    return CrossSection.batch_hull(list(cs))


def stroke(points, r):
    """Thick polyline: hull of circles between consecutive points."""
    return union2([hull2(circle(*a, r), circle(*b, r)) for a, b in zip(points, points[1:])])


def union2(cs):
    out = cs[0]
    for c in cs[1:]:
        out = out + c
    return out


def extrude(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def xz(cs, y0, y1):
    """Profile drawn in (x, z), extruded from y0 to y1."""
    M = np.array([[1, 0, 0, 0], [0, 0, -1, y1], [0, 1, 0, 0]], float)
    return cs.extrude(y1 - y0).transform(M)


def yz(cs, x0, x1):
    """Profile drawn in (y, z), extruded from x0 to x1."""
    M = np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float)
    return cs.extrude(x1 - x0).transform(M)


def cyl_y(x, z, y0, y1, r, seg=SEG):
    return xz(circle(x, z, r, seg), y0, y1)


def cyl_x(y, z, x0, x1, r, seg=SEG):
    return yz(circle(y, z, r, seg), x0, x1)


def union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    return Manifold.batch_boolean(parts, OpType.Add) if parts else Manifold()


def hex_cs(r_flat):
    rr = r_flat / math.cos(math.pi / 6)
    return CrossSection([[(rr * math.cos(math.pi / 3 * k), rr * math.sin(math.pi / 3 * k)) for k in range(6)]])


def teardrop(x, y, r):
    """Hole outline that prints without support when 'up' is +y in the print."""
    tip = r / math.cos(math.radians(45))
    return hull2(circle(x, y, r), CrossSection([[(x - 0.01, y + tip), (x + 0.01, y + tip), (x, y + tip - 0.01)]]))


# ---- 4 x 4 transforms ----
def Rx(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def H(R=None, t=(0, 0, 0)):
    M = np.eye(4)
    if R is not None:
        M[:3, :3] = R
    M[:3, 3] = t
    return M


def about(R, p):
    """Rotation R about the point p (4x4)."""
    p = np.asarray(p, float)
    return H(R, p - R @ p)


def place(m, M):
    return m.transform(np.asarray(M, float)[:3, :])


def apply_pts(M, pts):
    pts = np.atleast_2d(np.asarray(pts, float))
    return pts @ M[:3, :3].T + M[:3, 3]


def save_stl(m, name, folder=None, quiet=False):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(mesh.tri_verts).astype(np.int64)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = (n / np.where(ln == 0, 1, ln)).astype(np.float32)
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    path = os.path.join(folder or STL_DIR, name)
    with open(path, "wb") as f:
        f.write(b"NAFSAN MARS R1 - " + name.encode()[:62].ljust(63, b" "))
        f.write(struct.pack("<I", len(t)))
        f.write(rec.tobytes())
    if not quiet:
        bb = m.bounding_box()
        print(f"  {name:42s} {len(t):7d} tris  {bb[3]-bb[0]:6.1f} x {bb[4]-bb[1]:6.1f} x {bb[5]-bb[2]:5.1f} mm"
              f"  {m.volume()/1000:5.1f} cm3")
    return path


def on_bed(m):
    bb = m.bounding_box()
    return m.translate((-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]))


def text_cs(s, cap_h, font, tracking, place_fn):
    polys, _ = text3d.text_outline(s, cap_h, font, tracking)
    return CrossSection([[place_fn(u, v) for u, v in c] for c in polys], FillRule.NonZero)


# ============================ SERVO / HORN =================================
CASE_X0, CASE_X1 = -(SV_L - SV_SHAFT_END), SV_SHAFT_END
CASE_CX = (CASE_X0 + CASE_X1) / 2
FL_X0, FL_X1 = CASE_CX - FL_L / 2, CASE_CX + FL_L / 2
FL_HOLES = (CASE_CX - FL_HOLE / 2, CASE_CX + FL_HOLE / 2)


def horn_cs(kind="single", grow=0.0, ang=0.0):
    """Horn outline in the servo's xy plane (arm along +x for 'single', along +-x for 'double')."""
    tip = [circle(HORN_ARM, 0, HORN_TIP_W / 2 + grow)]
    if kind == "double":
        tip.append(circle(-HORN_ARM, 0, HORN_TIP_W / 2 + grow))
    arms = [hull2(circle(0, 0, HORN_ROOT_W / 2 + grow), t) for t in tip]
    return union2(arms + [circle(0, 0, HORN_HUB_R + grow)]).rotate(ang)


def horn_holes(kind="single", ang=0.0):
    a = math.radians(ang)
    pts = [(HORN_HOLE * math.cos(a), HORN_HOLE * math.sin(a))]
    if kind == "double":
        pts.append((-pts[0][0], -pts[0][1]))
    return pts


def servo_parts(horn=None, horn_ang=0.0):
    """SG90 in its own frame: shaft = +z through (0,0), case bottom at z = 0, case towards -x.
    Returns dict name -> Manifold."""
    hw = SV_W / 2
    p = {"case": box(CASE_X0, CASE_X1, -hw, hw, 0, SV_H) + box(FL_X0, FL_X1, -hw, hw, FL_Z, FL_Z + FL_T) +
         cyl_z(0, 0, SV_H, DOME_TOP, DOME_R) + cyl_z(CASE_X0 + 6.0, 0, SV_H, SV_H + 1.5, 3.0, 24),
         "spline": cyl_z(0, 0, DOME_TOP, HORN_TOP - HORN_HUB_H, SPLINE_R, 24),
         "cable": box(CASE_X0 - 2.0, CASE_X0, -1.6, 1.6, 1.0, 4.0)}
    if horn:
        p["horn"] = (extrude(circle(0, 0, HORN_HUB_R, 32), HORN_TOP - HORN_HUB_H, HORN_TOP) +
                     extrude(horn_cs(horn, 0.0, horn_ang), HORN_TOP - HORN_T, HORN_TOP))
    return p


# servo-local -> frame placements
SERVO_STEER = H(np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.0]]), (0, 0, Z_SV0))     # in the corner frame
SERVO_PAN = H(None, (MAST_X, MAST_Y, Z_PAN0))                                        # in the robot frame
SERVO_TILT = H(np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.0]]), (0, TILT_YS0, Z_TILT))  # in the mast frame
STEER_HORN_ANG = 90.0       # double horn arms along the leg's x
TILT_HORN_ANG = 0.0         # single arm along +x local -> straight up


# ============================ PRINTED PARTS ================================

# ---------- wheel (wheel frame = leg frame: axle along y, y outward) ----------
def _grouser(th_a, ya, th_b, yb):
    def blk(th, y):
        b = box(-1.0, 1.0, y - 0.6, y + 0.6, WHEEL_R - 0.8, WHEEL_R + GROUSER)
        return b.rotate((0, th, 0))
    return Manifold.batch_hull([blk(th_a, ya), blk(th_b, yb)])


@lru_cache(maxsize=None)
def wheel():
    y0, y1 = -WHEEL_W / 2, WHEEL_W / 2
    rim = cyl_y(0, 0, y0, y1, WHEEL_R, 96) - cyl_y(0, 0, y0 - 1, y1 + 1, WHEEL_R - RIM_T, 96)
    disc = cyl_y(0, 0, y0, y0 + DISC_T, WHEEL_R - RIM_T + 0.1, 96)
    # 6 curved "flexure" spokes standing on the disc (inside the cup), like the real rover wheels
    spokes = []
    for k in range(6):
        pts = []
        for s in np.linspace(0, 1, 7):
            r = 8.0 + s * (WHEEL_R - RIM_T - 8.0 + 0.3)
            a = math.radians(60 * k) + 0.9 * math.sin(math.pi * s) * 0.55 + s * 0.35
            pts.append((r * math.cos(a), r * math.sin(a)))
        spokes.append(stroke(pts, 1.1))
    sp = xz(union2(spokes), y0 + DISC_T - 0.1, y0 + DISC_T + 4.0)
    hub = cyl_y(0, 0, y0, y0 + 13.0, 8.0)
    m = union([rim, disc, sp, hub])
    # chevron grousers
    gr = []
    dth = 360.0 / N_GROUSER
    for k in range(N_GROUSER):
        th = k * dth
        gr.append(_grouser(th, y0 + 0.8, th + 6.5, 0.0))
        gr.append(_grouser(th + 6.5, 0.0, th, y1 - 0.8))
    m = union([m] + gr)
    # TT shaft: double-D bore, then a hole for the M2 screw into the shaft end
    bore = xz(circle(0, 0, SHAFT_D / 2 + 0.1, 40) ^ rect(-SHAFT_FLAT / 2 - 0.05, SHAFT_FLAT / 2 + 0.05, -5, 5),
              y0 - 1, y0 + 8.0)
    m = m - bore - cyl_y(0, 0, y0 + 7.9, y0 + 14.0, 1.2, 24)
    return m


# ---------- wheel leg (holds the motor upright; corner legs hang on a steering servo) ----------
@lru_cache(maxsize=None)
def wheel_leg():
    side = xz(rrect(-LEG_HALF, LEG_HALF, LEG_ZBOT, LEG_ZTOP, 3.0), LEG_Y0, MOTOR_Y0)
    shelf = box(-9.0, 9.0, MOTOR_Y0 - 0.5, MOTOR_Y1 - 1.0, LEG_ZBOT, -12.0)
    top_cs = hull2(circle(0, 0, 13.0), rect(-LEG_HALF, LEG_HALF, LEG_Y0, -22.0))
    top = extrude(top_cs, LEG_ZTOP - LEG_PLATE, LEG_ZTOP)
    gus = []
    for sx in (1, -1):
        x0, x1 = sorted((sx * (LEG_HALF - 2.2), sx * LEG_HALF))
        gus.append(Manifold.batch_hull([box(x0, x1, MOTOR_Y0 - 0.5, MOTOR_Y0, 30.0, LEG_ZTOP - 1),
                                        box(x0, x1, MOTOR_Y0 - 0.5, -23.0, LEG_ZTOP - LEG_PLATE, LEG_ZTOP - 1)]))
    m = union([side, shelf, top] + gus)
    cut = [cyl_y(sx * MOTOR_HOLE_DX, MOTOR_HOLE_D, LEG_Y0 - 1, MOTOR_Y0 + 1, M3 / 2, 24) for sx in (1, -1)]
    cut.append(cyl_y(0, 0, LEG_Y0 - 1, MOTOR_Y0 + 1, 5.0, 32))              # the motor's 2nd shaft end
    # steering horn pocket (double arm along x) + horn screws
    cut.append(extrude(horn_cs("double", HORN_FIT, 0.0), LEG_ZTOP - HORN_T, LEG_ZTOP + 1))
    cut.append(cyl_z(0, 0, LEG_ZTOP - LEG_PLATE - 1, LEG_ZTOP + 1, 1.3, 20))
    cut += [cyl_z(x, y, LEG_ZTOP - LEG_PLATE - 1, LEG_ZTOP, 0.75, 16) for x, y in horn_holes("double")]
    # 2 x M3 for the middle legs (screwed to the bogie), motor-wire hole
    cut += [cyl_z(sx * 9.0, BOGIE_YC, LEG_ZTOP - LEG_PLATE - 1, LEG_ZTOP + 1, M3 / 2, 24) for sx in (1, -1)]
    my = (MOTOR_Y0 + MOTOR_Y1) / 2
    cut.append(extrude(rrect(-4.5, 4.5, my - 8.0, my + 8.0, 4.4), LEG_ZTOP - LEG_PLATE - 1, LEG_ZTOP + 1))
    return m - union(cut)


# ---------- steering bracket (holds the steering servo shaft-down; beams screw on top) ----------
@lru_cache(maxsize=None)
def steer_bracket():
    plate = extrude(rrect(-15.0, 15.0, -45.0, 12.5, 4.0), BRK_Z0, BRK_Z1)
    cheeks = [box(sx * 6.7 if sx > 0 else -9.7, 9.7 if sx > 0 else -6.7, -21.0, 10.0, BRK_Z1 - 0.5, BRK_Z1 + 9.0)
              for sx in (1, -1)]
    m = union([plate] + cheeks)
    hw = SV_W / 2 + SV_FIT
    cut = [box(-hw, hw, CASE_X0 - SV_FIT, CASE_X1 + SV_FIT, BRK_Z0 - 1, BRK_Z1 + 10)]
    cut.append(box(-hw, hw, CASE_X0 - SV_FIT - 3.0, CASE_X0 - SV_FIT + 0.1, BRK_Z1 - 0.1, BRK_Z1 + 10))  # cable exit
    cut += [cyl_z(0, x, BRK_Z0 - 1, BRK_Z1 + 1, PILOT_M2 / 2, 16) for x in FL_HOLES]
    for yc in (BOGIE_YC, ROCKER_YC):
        for sx in (1, -1):
            cut.append(cyl_z(sx * 9.0, yc, BRK_Z0 - 1, BRK_Z1 + 1, M3 / 2, 24))
            cut.append(extrude(hex_cs(2.85).translate((sx * 9.0, yc)), BRK_Z0 - 1, BRK_Z0 + 2.5))
    return m - union(cut)


# ---------- rocker (left side drawn; the right one is the same part) ----------
ROCKER_Y = (YW + ROCKER_YC - BEAM_T / 2, YW + ROCKER_YC + BEAM_T / 2)      # 57 .. 65
BOGIE_Y = (YW + BOGIE_YC - BEAM_T / 2, YW + BOGIE_YC + BEAM_T / 2)         # 66 .. 74


@lru_cache(maxsize=None)
def rocker():
    px, pz = P_ROCKER
    bx, bz = P_BOGIE
    fx = WHEEL_X
    foot = rrect(fx - 15, fx + 15, Z_BRK_W, Z_BRK_W + FOOT_H, 3.0)
    prof = union2([foot,
                   stroke([(px, pz), (X_LINK, pz - 2.5), (fx - 10, Z_BRK_W + 8.5)], 7.0),
                   stroke([(px, pz), (bx, bz)], 7.0),
                   circle(px, pz, 11.0), circle(bx, bz, 8.5), circle(X_LINK, pz, 6.5)])
    # lightening window in the front arm (pure looks)
    prof = prof - stroke([(22.0 + 16, pz - 4.0), (fx - 26, Z_BRK_W + 9.0)], 2.2)
    m = xz(prof, *ROCKER_Y)
    yc = YW + ROCKER_YC
    cut = [cyl_y(px, pz, 0, 200, 1.65, 24), cyl_y(bx, bz, 0, 200, 1.65, 24), cyl_y(X_LINK, pz, 0, 200, 1.75, 24)]
    for y0, y1 in ((ROCKER_Y[0] - 1, ROCKER_Y[0] + 2.5), (ROCKER_Y[1] - 2.5, ROCKER_Y[1] + 1)):   # pivot nut traps
        cut.append(xz(hex_cs(2.85).rotate(30).translate((px, pz)), y0, y1))
    cut += [cyl_z(fx + sx * 9.0, yc, Z_BRK_W - 1, Z_BRK_W + FOOT_H + 1, M3 / 2, 24) for sx in (1, -1)]
    return m - union(cut)


@lru_cache(maxsize=None)
def bogie():
    bx, bz = P_BOGIE
    rx = -WHEEL_X
    pads = rrect(-LEG_HALF, LEG_HALF, Z_LEGTOP_W, Z_LEGTOP_W + 13.0, 2.0) - rect(-4.0, 4.0, Z_LEGTOP_W - 1, Z_LEGTOP_W + 6.0)
    foot = rrect(rx - 15, rx + 15, Z_BRK_W, Z_BRK_W + FOOT_H - 2.0, 3.0)
    prof = union2([pads, foot,
                   stroke([(6.0, Z_LEGTOP_W + 8.0), (bx, bz)], 6.5),
                   stroke([(bx, bz), (rx + 10, Z_BRK_W + 7.0)], 6.5),
                   circle(bx, bz, 8.5)])
    m = xz(prof, *BOGIE_Y)
    yc = YW + BOGIE_YC
    cut = [cyl_y(bx, bz, 0, 200, 1.65, 24)]
    cut += [cyl_z(sx * 9.0, yc, Z_LEGTOP_W - 1, Z_LEGTOP_W + 12.0, M3_TAP / 2, 20) for sx in (1, -1)]
    cut += [cyl_z(rx + sx * 9.0, yc, Z_BRK_W - 1, Z_BRK_W + FOOT_H, M3 / 2, 24) for sx in (1, -1)]
    return m - union(cut)


# ---------- differential bar + links ----------
@lru_cache(maxsize=None)
def diff_bar():
    prof = union2([stroke([(-LINK_Y, Z_BAR), (0, Z_BAR + 3.0), (LINK_Y, Z_BAR)], 5.0), circle(0, Z_BAR, 7.5),
                   circle(LINK_Y, Z_BAR, 6.0), circle(-LINK_Y, Z_BAR, 6.0)])
    m = yz(prof, X_BAR - 4.0, X_BAR + 4.0)
    cut = [cyl_x(y, Z_BAR, 0, 100, r, 24) for y, r in ((0, 1.65), (LINK_Y, 1.75), (-LINK_Y, 1.75))]
    return m - union(cut)


@lru_cache(maxsize=None)
def diff_link():
    """Left link, upright, in robot coordinates (bottom hole along y, top hole along x)."""
    z0, z1 = P_ROCKER[1], Z_BAR
    m = xz(rrect(X_LINK - 3.0, X_LINK + 3.0, z0 - 5.5, z1 + 5.5, 2.5), LINK_Y - 3.0, LINK_Y + 3.0)
    cut = [cyl_y(X_LINK, z0, 0, 200, 1.75, 24), cyl_x(LINK_Y, z1, 0, 100, 1.75, 24)]
    return m - union(cut)


# ---------- body ----------
def _side_text():
    """NAFSAN MARS R1 engraved on both body sides."""
    try:
        out = []
        for sy in (1, -1):
            def pl(u, v, sy=sy):
                return (-sy * u, 101.0 + v)          # reads left-to-right seen from each side
            cs = text_cs(f"{BRAND}  {MODEL}", 9.0, "ariblk.ttf", 0.08, pl)
            y0 = sy * BODY_Y - ENGRAVE if sy > 0 else -BODY_Y - 1
            y1 = sy * BODY_Y + 1 if sy > 0 else -BODY_Y + ENGRAVE
            out.append(xz(cs, y0, y1))
        return union(out)
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


@lru_cache(maxsize=None)
def body():
    outer = extrude(rrect(-BODY_X, BODY_X, -BODY_Y, BODY_Y, BODY_R), BODY_Z0, BODY_Z1)
    inner = extrude(rrect(-BODY_X + BODY_WALL, BODY_X - BODY_WALL, -BODY_Y + BODY_WALL, BODY_Y - BODY_WALL,
                          BODY_R - BODY_WALL), Z_FLOOR, BODY_Z1 + 1)
    m = outer - inner
    px, pz = P_ROCKER
    add = []
    for sy in (1, -1):                      # rocker pivot bosses (teardrop: no overhang when printed)
        td = hull2(circle(px, pz, 9.0), CrossSection([[(px - 0.5, pz - 12.7), (px + 0.5, pz - 12.7), (px, pz - 13.0)]]))
        y0, y1 = sorted((sy * (BODY_Y - BODY_WALL - 2.5), sy * (BODY_Y + 3.5)))
        add.append(xz(td, y0, y1))
    for x, y in DECK_POSTS:
        add.append(extrude(rrect(x - 3.0, x + 3.0, y - 3.0, y + 3.0, 1.5), Z_FLOOR - 0.5, BODY_Z1))
    for x, y in mb_hw.pad_points(BOARD_CX, BOARD_CY, MB_ROT):
        add.append(cyl_z(x, y, Z_FLOOR - 0.5, Z_PCB, 3.0, 32))
    bx0, bx1, by0, by1 = BATT                                 # low fence that locates the battery holder
    add.append(box(bx0, bx1 + 0.8, by0 - 2.3, by0 - 0.8, Z_FLOOR - 0.5, Z_FLOOR + 3.0))
    add.append(box(bx1 + 0.8, bx1 + 2.3, by0 - 2.3, by1, Z_FLOOR - 0.5, Z_FLOOR + 3.0))
    m = union([m] + add)
    cut = [cyl_y(px, pz, -100, 100, 1.65, 24)]
    cut += [cyl_z(x, y, BODY_Z1 - 14, BODY_Z1 + 1, M3_TAP / 2, 20) for x, y in DECK_POSTS]
    cut += [cyl_z(x, y, Z_FLOOR, Z_PCB + 1, M3_TAP / 2, 20) for x, y in mb_hw.pad_points(BOARD_CX, BOARD_CY, MB_ROT)]
    for sy in (1, -1):                      # cable slots next to the pivots (wheel motors + steering servos)
        cut.append(xz(rrect(-27.0, -13.0, 116.0, 141.0, 3.0), sy * BODY_Y - 5 if sy > 0 else -BODY_Y - 1,
                      sy * BODY_Y + 1 if sy > 0 else -BODY_Y + 5))
    # rear wall: window for the micro:bit display and buttons A / B (open to the top: the deck closes it)
    cut.append(mb_window())
    # front wall: 2 screws for the robot arm; rear wall: battery charge lead / DC socket hole (optional)
    cut += [cyl_x(-38.0, z, BODY_X - 5, BODY_X + 1, M3 / 2, 24) for z in (112.0, 132.0)]
    cut.append(cyl_x(30.0, 104.0, -BODY_X - 1, -BODY_X + 5, 4.0, 32))
    t = _side_text()
    if t is not None:
        cut.append(t)
    return lego.cut_sockets(m - union(cut), UNDER_MOUNT[0], UNDER_MOUNT[1], BODY_Z0, UNDER_MOUNT[2])


def mb_window():
    return mb_hw.window_cutter(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT, depth=30.0, w0=mb_hw.MB_Z0 + 8.0,
                               w1=BODY_Z1 + 1.0 - Z_BRD, margin=0.5)


def board_envelope(plugs=True):
    return mb_hw.envelope(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT, plugs)


# ---------- deck (lid) ----------
def deck_badge():
    try:
        def pl(base, yc):
            return lambda u, v: (base + v, yc - u)            # reads from behind the rover
        cs = text_cs(BRAND, 8.5, "ariblk.ttf", 0.06, pl(-44.0, -27.0))
        cs = cs + text_cs(MODEL, 7.0, "arialbd.ttf", 0.2, pl(-60.0, -27.0))
        return cs
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


MAST_PAD = (MAST_X - 24.0, MAST_X + 13.0, MAST_Y - 10.0, MAST_Y + 10.0)


@lru_cache(maxsize=None)
def deck():
    plate = extrude(rrect(-BODY_X, BODY_X, -BODY_Y, BODY_Y, BODY_R), BODY_Z1, Z_DECK)
    x0, x1, y0, y1 = MAST_PAD
    pad = extrude(rrect(x0, x1, y0, y1, 6.0), Z_DECK - 0.5, Z_DECK + 6.0)
    pivot = extrude(rrect(X_BAR - 12.5, X_BAR - 4.5, -7.0, 7.0, 1.5), Z_DECK - 0.5, Z_BAR + 7.0)
    pivot = pivot + Manifold.batch_hull([box(X_BAR - 16.5, X_BAR - 4.5, -10.0, 10.0, Z_DECK - 0.5, Z_DECK + 0.5),
                                         box(X_BAR - 12.5, X_BAR - 4.5, -7.0, 7.0, Z_DECK - 0.5, Z_DECK + 8.0)])
    hga = cyl_z(*HGA_XY, Z_DECK - 0.5, Z_DECK + 3.0, 7.0)
    # decorative raised panel rims along the sides (like the rover's deck edge)
    rims = [box(-60.0, 60.0, sy * (BODY_Y - 4.0) - 1.2, sy * (BODY_Y - 4.0) + 1.2, Z_DECK - 0.5, Z_DECK + 1.5)
            for sy in (1, -1)]
    m = union([plate, pad, pivot, hga, rtg_cradle()[0]] + rims)
    cut = [cyl_z(x, y, BODY_Z1 - 1, Z_DECK + 3, M3 / 2, 24) for x, y in DECK_POSTS]
    hw = SV_W / 2 + SV_FIT + 0.1
    cut.append(box(MAST_X + CASE_X0 - SV_FIT - 0.1, MAST_X + CASE_X1 + SV_FIT + 0.1, MAST_Y - hw, MAST_Y + hw,
                   BODY_Z1 - 1, Z_DECK + 7))
    cut += [cyl_z(MAST_X + x, MAST_Y, BODY_Z1 - 1, Z_DECK + 5.0, PILOT_M2 / 2, 16) for x in FL_HOLES]
    cut.append(cyl_z(MAST_X - 14.0, MAST_Y + 21.0, BODY_Z1 - 1, Z_DECK + 7, 5.0, 32))     # mast wires
    sx, sy, lx, ly = SWITCH
    cut.append(box(sx - lx / 2, sx + lx / 2, sy - ly / 2, sy + ly / 2, BODY_Z1 - 1, Z_DECK + 3))
    cut.append(cyl_z(*HGA_XY, BODY_Z1 - 1, Z_DECK + 4, 3.15, 32))
    cut.append(cyl_x(0, Z_BAR, X_BAR - 20, X_BAR, 1.65, 24))                                  # bar pivot screw
    cut.append(rtg_cradle()[1])
    badge = deck_badge()
    if badge is not None:
        cut.append(extrude(badge, Z_DECK - ENGRAVE, Z_DECK + 1))
    return lego.add_studs(m - union(cut), ROOF_MOUNT[0], ROOF_MOUNT[1], Z_DECK, ROOF_MOUNT[2])


# ---------- mast (in the mast frame: origin on the pan axis at z = 0, facing +x) ----------
MAST_PLATE_Y = (TILT_YS0 + FL_Z - 3.0, TILT_YS0 + FL_Z)       # plate the tilt servo flange sits on
Z_MAST_TUBE = Z_TILT - 23.0


@lru_cache(maxsize=None)
def mast():
    fz0 = Z_PANHORN - HORN_T
    flange = cyl_z(0, 0, fz0, fz0 + 5.0, 13.0, 64)
    tube = cyl_z(0, 0, fz0 + 4.0, Z_MAST_TUBE, MAST_R, 48)
    collar = cyl_z(0, 0, fz0 + 4.0, fz0 + 10.0, 11.0, 48) + Manifold.cylinder(4.0, 11.0, MAST_R, 48).translate((0, 0, fz0 + 10.0))
    plate = xz(rrect(-8.0, 8.0, Z_MAST_TUBE - 1.0, Z_TILT + 11.0, 2.0), *MAST_PLATE_Y)
    plate = plate + Manifold.batch_hull([xz(rect(-8.0, 8.0, Z_MAST_TUBE - 0.5, Z_MAST_TUBE + 0.5), *MAST_PLATE_Y),
                                        cyl_z(0, 0, Z_MAST_TUBE - 6.0, Z_MAST_TUBE, MAST_R, 48)])
    m = union([flange, tube, collar, plate])
    cut = [cyl_z(0, 0, fz0 + 2.5, Z_MAST_TUBE + 1, MAST_RI, 40),                    # hollow: wires inside
           extrude(horn_cs("single", HORN_FIT, 0.0), fz0 - 0.1, fz0 + HORN_T),
           cyl_z(0, 0, fz0 - 1, fz0 + 3, 1.3, 20)]
    cut += [cyl_z(x, y, fz0 - 1, fz0 + 4.5, 0.75, 16) for x, y in horn_holes("single")]
    cut.append(xz(rrect(-4.0, 4.0, fz0 + 13.0, fz0 + 27.0, 2.0), -20, 0))         # wire exit (rear)
    # tilt servo window + flange screws
    hw = SV_W / 2 + SV_FIT
    cut.append(xz(rect(-hw, hw, Z_TILT + CASE_X0 - SV_FIT, Z_TILT + CASE_X1 + SV_FIT), MAST_PLATE_Y[0] - 1, MAST_PLATE_Y[1] + 1))
    cut.append(cyl_z(0, 0, Z_MAST_TUBE - 7, Z_MAST_TUBE + 2, MAST_RI, 40) - xz(rect(-9, 9, 0, 400), *MAST_PLATE_Y))
    cut += [cyl_y(0, Z_TILT + x, MAST_PLATE_Y[0] - 1, MAST_PLATE_Y[1] + 1, PILOT_M2 / 2, 16) for x in FL_HOLES]
    return m - union(cut)


# ---------- mast head (head frame = mast frame at tilt 0) ----------
EAR_Y = (TILT_YS0 + HORN_TOP - HORN_T, TILT_YS0 + HORN_TOP - HORN_T + 4.0)   # ear plate on the tilt horn


@lru_cache(maxsize=None)
def head():
    h = HEAD
    shell = box(h["x0"], h["x1"], -h["y"], h["y"], h["z0"], h["z1"])
    shell = Manifold.batch_hull([shell, box(h["x0"] + 3, h["x1"], -h["y"] + 2, h["y"] - 2, h["z1"], h["z1"] + 3)])
    inner = box(h["x0"] - 1, h["x1"] - 2.5, -h["y"] + 2.5, h["y"] - 2.5, h["z0"] + 2.5, h["z1"] - 2.5)
    m = shell - inner
    # ear down to the tilt horn (reaches the front face so it prints from the bed)
    ear = xz(hull2(rrect(-7.0, h["x1"], Z_TILT - 6.0, h["z0"] + 3.0, 2.5), rect(-9.0, h["x1"], h["z0"], h["z0"] + 3.0)),
             *EAR_Y)
    # HC-SR04 rails behind the board (board slides in from the open back) + bottom stop
    pcb_x1 = h["x1"] + 1.0 - SR04_EYE_L            # board front face: cans stick out 1 mm
    rails = [box(pcb_x1 - SR04_PCB[2] - 3.2, pcb_x1 - SR04_PCB[2] - 0.2, sy * (SR04_PCB[0] / 2 - 2.5) - 1.5,
                 sy * (SR04_PCB[0] / 2 - 2.5) + 1.5, h["z0"] + 2, h["z1"] - 2) for sy in (1, -1)]
    m = union([m, ear] + rails)
    ez = (h["z0"] + h["z1"]) / 2
    cut = [cyl_x(sy * SR04_EYE_DY, ez, h["x1"] - 4, h["x1"] + 1, SR04_EYE_R + 0.35, 48) for sy in (1, -1)]
    cut.append(box(pcb_x1 - 6.0, pcb_x1 + 1.0, -7.0, 7.0, h["z0"] - 1, h["z0"] + 3))            # header pins + wires
    cut.append(xz(horn_cs("single", HORN_FIT, 90.0).translate((0, Z_TILT)), EAR_Y[0] - 0.1, EAR_Y[0] + HORN_T))
    cut.append(cyl_y(0, Z_TILT, EAR_Y[0] - 1, EAR_Y[1] + 1, 1.3, 20))
    cut += [cyl_y(0, Z_TILT + HORN_HOLE, EAR_Y[0] - 1, EAR_Y[1] - 1.0, 0.75, 16)]
    # decorative camera windows (Mastcam / SuperCam look)
    for y in (-19.0, 19.0):
        cut.append(cyl_x(y, h["z1"] - 6.0, h["x1"] - 0.8, h["x1"] + 1, 2.6, 24))
    cut.append(box(h["x1"] - 0.8, h["x1"] + 1, -5.0, 5.0, h["z1"] - 9.0, h["z1"] - 3.0))
    return m - union(cut)


# ---------- RTG (decoration, screws to the deck) ----------
def rtg_frame():
    """RTG local frame: axis = local +z, lower end at local z = 0."""
    d = np.array([-math.cos(math.radians(RTG_TILT)), 0.0, math.sin(math.radians(RTG_TILT))])
    zx = d
    xx = np.cross([0, 1.0, 0], zx)
    yx = np.cross(zx, xx)
    return H(np.stack([xx, yx, zx], 1), RTG_A)


RTG_L = 52.0
RTG_PEG = 10.0


@lru_cache(maxsize=None)
def rtg_local():
    """RTG in its own frame (axis +z, lower end at z = 0), with the peg that goes into the deck cradle."""
    L = RTG_L
    body_ = cyl_z(0, 0, 0, L, 12.0, 48)
    caps = (cyl_z(0, 0, 0, 3.0, 13.5, 48) + cyl_z(0, 0, L - 3.0, L, 13.5, 48) +
            Manifold.cylinder(5.5, 13.5, 8.0, 48).translate((0, 0, L)))
    fins = [box(-0.8, 0.8, 11.0, 21.0, 4.0, L - 4.0).rotate((0, 0, 45 * k + 22.5)) for k in range(8)]
    peg = cyl_z(0, 0, -RTG_PEG, 0.5, 2.9, 32)
    return union([body_, caps, peg] + fins)


@lru_cache(maxsize=None)
def rtg():
    return place(rtg_local(), rtg_frame())


def rtg_cradle():
    base = box(-70.0, -50.0, -9.0, 9.0, Z_DECK - 0.5, Z_DECK + 1.0)
    cyl = place(cyl_z(0, 0, -12.0, -0.5, 8.0, 48), rtg_frame())
    m = Manifold.batch_hull([base, cyl])
    hole = place(cyl_z(0, 0, -RTG_PEG - 1.0, 1.0, 3.15, 32), rtg_frame())
    return m, hole


# ---------- high-gain antenna (decoration, pushes into the deck) ----------
HGA_TILT = 20.0


def hga_frame():
    return H(Ry(-HGA_TILT), (HGA_XY[0], HGA_XY[1], Z_DECK + 15.0))


@lru_cache(maxsize=None)
def hga():
    peg = cyl_z(*HGA_XY, Z_DECK - DECK_T + 0.3, Z_DECK + 3.0, 3.0, 32)
    post = cyl_z(*HGA_XY, Z_DECK + 3.0, Z_DECK + 13.0, 4.0, 32)
    dish = extrude(hex_cs(16.0), 0, 2.6) + extrude(hex_cs(12.0), -1.2, 0.1) + cyl_z(0, 0, -6.0, 0.1, 4.0, 32)
    return union([peg, post, place(dish, hga_frame())])


# ---------- robot arm (decoration, stowed across the front) ----------
ARM_X = (BODY_X, BODY_X + 12.0)


@lru_cache(maxsize=None)
def arm():
    sh, el, wr = (-38.0, 122.0), (34.0, 122.0), (-2.0, 104.0)
    prof = union2([rrect(-47.0, -29.0, 104.0, 140.0, 3.0), circle(*sh, 9.0),
                   stroke([sh, el], 5.5), circle(*el, 7.5), stroke([el, wr], 5.0), circle(*wr, 6.5)])
    m = yz(prof, *ARM_X)
    turret = cyl_x(wr[0], wr[1], ARM_X[0] + 4.0, ARM_X[1] + 12.0, 12.0, 48)
    tools = [cyl_x(wr[0] + 6.0 * math.cos(a), wr[1] + 6.0 * math.sin(a), ARM_X[1] + 11.0, ARM_X[1] + 16.0, 2.6, 24)
             for a in (0.4, 2.5, 4.6)]
    m = union([m, turret] + tools)
    cut = [cyl_x(-38.0, z, ARM_X[0] - 1, ARM_X[0] + 9.0, M3_TAP / 2, 20) for z in (112.0, 132.0)]
    return m - union(cut)


# ============================ FRAMES =======================================
def corner_frame(w):
    """Corner (bracket / servo) frame of wheel w in its PARENT frame (rocker for F, bogie for M/R)."""
    s = side_of(w)
    return H(Rz(0 if s > 0 else 180), (WHEEL_POS[w[0]], s * YW, Z_AXLE))


def rocker_mount(s):
    """Rocker part (drawn on the left) -> its place on side s."""
    return H(None, (0, 0, 0)) if s > 0 else H(None, (0, -(ROCKER_Y[0] + ROCKER_Y[1]), 0))


def bogie_mount(s):
    return H(None, (0, 0, 0)) if s > 0 else H(None, (0, -(BOGIE_Y[0] + BOGIE_Y[1]), 0))


def link_mount(s):
    return H(None, (0, 0, 0)) if s > 0 else H(None, (0, -2 * LINK_Y, 0))


def frames(pose=None):
    """All frames (4x4, robot -> world) for a pose dict:
       body: 4x4 body->world, rocker: rocker angle (deg, + = front up, left side; right = -),
       bogie: {L: deg, R: deg}, steer: {FL: deg, ...} (+ = turn left), spin: {FL: deg ...},
       pan, tilt: mast angles (deg)."""
    pose = pose or {}
    B = pose.get("body", np.eye(4))
    phi = pose.get("rocker", 0.0)
    out = {"body": B}
    px, pz = P_ROCKER
    bx, bz = P_BOGIE
    for s, tag in ((LEFT, "L"), (RIGHT, "R")):
        Rk = B @ about(Ry(-phi * s), (px, 0, pz))
        Bg = Rk @ about(Ry(-pose.get("bogie", {}).get(tag, 0.0)), (bx, 0, bz))
        out["rocker" + tag], out["bogie" + tag] = Rk, Bg
        for pos in "FMR":
            w = pos + tag
            parent = Rk if pos == "F" else Bg
            C = parent @ corner_frame(w)
            d = pose.get("steer", {}).get(w, 0.0) if w in STEERED else 0.0
            L = C @ H(Rz(d))
            out["corner" + w], out["leg" + w] = C, L
            out["wheel" + w] = L @ H(Ry(s * pose.get("spin", {}).get(w, 0.0)))
    # differential bar: follows the two link points on the rockers
    zl = apply_pts(out["rockerL"], [(X_LINK, LINK_Y, pz)])[0]
    zr = apply_pts(out["rockerR"], [(X_LINK, -LINK_Y, pz)])[0]
    zl_b, zr_b = apply_pts(np.linalg.inv(B), [zl, zr])
    rise = (zl_b[2] - zr_b[2]) / 2
    psi = math.degrees(math.asin(max(-1, min(1, rise / LINK_Y))))
    out["bar"] = B @ about(Rx(psi), (X_BAR, 0, Z_BAR))
    for s, tag, zb in ((LEFT, "L", zl_b), (RIGHT, "R", zr_b)):
        top = apply_pts(about(Rx(psi), (X_BAR, 0, Z_BAR)), [(X_BAR, s * LINK_Y, Z_BAR)])[0]
        top[0] = X_LINK
        v = top - zb
        a = math.degrees(math.atan2(v[0], v[2]))            # lean forward/back
        b = math.degrees(math.atan2(-v[1], math.hypot(v[0], v[2])))
        nominal = np.array([X_LINK, s * LINK_Y, pz])
        out["link" + tag] = B @ H(None, zb) @ H(Ry(a) @ Rx(b)) @ H(None, -nominal) @ link_mount(s)
    M = B @ H(Rz(pose.get("pan", 0.0)), (MAST_X, MAST_Y, 0))
    out["mast"] = M
    out["head"] = M @ about(Ry(-pose.get("tilt", 0.0)), (0, 0, Z_TILT))
    return out


def wheel_contact_points(F):
    """Lowest point of every wheel (world) - used by the animation and the fit tests."""
    out = {}
    for w in WHEELS:
        c = apply_pts(F["wheel" + w], [(0, 0, 0)])[0]
        out[w] = c
    return out


# ============================ PRINT ORIENTATIONS ===========================
def print_parts():
    """name -> (Manifold in print orientation, quantity, description)."""
    rtg_print = rtg_local().rotate((180, 0, 0))          # prints standing on its (chamfered) top end
    hg = place(hga(), np.linalg.inv(hga_frame()))
    hg = hg.rotate((180, 0, 0))
    return {
        "01_body": (body(), 1, "body (open top up)"),
        "02_deck": (deck(), 1, "deck / lid (flat side down)"),
        "03_rocker_x2": (rocker().rotate((90, 0, 0)), 2, "rocker, flat"),
        "04_bogie_x2": (bogie().rotate((90, 0, 0)), 2, "bogie, flat"),
        "05_steering_bracket_x4": (steer_bracket(), 4, "steering servo bracket"),
        "06_wheel_leg_x6": (wheel_leg().rotate((90, 0, 0)), 6, "wheel leg, side plate down"),
        "07_wheel_x6": (wheel().rotate((90, 0, 0)), 6, "wheel, inner face down"),
        "08_mast": (mast(), 1, "camera mast, standing"),
        "09_head_face_down": (head().rotate((0, 90, 0)), 1, "mast head, front face down"),
        "10_diff_bar": (diff_bar().rotate((0, 90, 0)), 1, "differential bar, flat"),
        "11_diff_link_x2": (diff_link().rotate((90, 0, 0)), 2, "differential link"),
        "12_rtg": (rtg_print, 1, "RTG (decoration), top end down"),
        "13_antenna": (hg, 1, "high-gain antenna (decoration), dish down"),
        "14_arm": (arm().rotate((0, -90, 0)), 1, "robot arm (decoration), back down"),
    }


def assembly_items(pose=None, shell=True, hardware=True, deck_on=True, only=None):
    """(Manifold, rgb) list of the assembled rover in a pose."""
    import scene
    return scene.items(pose, shell=shell, hardware=hardware, deck_on=deck_on, only=only)


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    os.makedirs(IMG_DIR, exist_ok=True)
    print("Parts (print orientation):")
    for name, (m, qty, desc) in print_parts().items():
        save_stl(on_bed(m), name + ".stl")
    print(f"Wheel {2 * (WHEEL_R + GROUSER):.0f} mm, track {2 * YW:.0f} mm, wheelbase {2 * WHEEL_X:.0f} mm, "
          f"body clearance {BODY_Z0:.0f} mm, deck {Z_DECK:.0f} mm, mast head top {HEAD['z1'] + 3:.0f} mm")
    import scene
    scene.stills()


if __name__ == "__main__":
    main()

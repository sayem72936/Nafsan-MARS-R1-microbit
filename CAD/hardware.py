#!/usr/bin/env python3
"""NAFSAN MARS R1 - models of the bought parts, for pictures and fit tests only (never printed).

electronics carrier + micro:bit V2 (mb_hw.py), LM2596-style buck converter, HC-SR04P, 2 x 18650 holder, KCD1 switch,
SG90 / MG90S servos, TT gear motors, screws. Each function returns a list of (Manifold, rgb) in
the frame named in its docstring.
"""
import numpy as np
from manifold3d import Manifold

import mb_hw
import rover_generator as g
from rover_generator import box, cyl_x, cyl_y, cyl_z, union

UNO_PCB = (0, 128, 138)
RED_PCB = (190, 32, 38)
BLUE_PCB = (32, 88, 175)
BLACK = (30, 31, 34)
DGREY = (62, 64, 70)
SILVER = (196, 200, 206)
GOLD = (222, 182, 70)
TERMINAL = (35, 100, 210)
YELLOW = (246, 196, 36)
WHITE = (238, 238, 232)
CELL = (40, 150, 95)
SERVO_BLUE = (36, 96, 196)
SERVO_BLACK = (44, 46, 52)
STEEL = (165, 170, 178)


def pins(xs, ys, z0, z1, w=0.64):
    return union([box(x - w / 2, x + w / 2, y - w / 2, y + w / 2, z0, z1) for x in xs for y in ys])


# ---- electronics carrier + micro:bit (robot frame) --------------------------------------------------------
def microbit_board():
    col = mb_hw.colours()
    return [(m, col[k]) for k, m in mb_hw.parts(g.BOARD_CX, g.BOARD_CY, g.Z_BRD, g.MB_ROT)]


def servo_plugs():
    """The servo plugs on the S1..S6 headers (space only, for the fit test)."""
    return [(g.board_envelope(True) - g.board_envelope(False), (40, 40, 44))]


# ---- LM2596 buck converter (robot frame, on foam tape) -------------------------------------------
def buck():
    x0, x1, y0, y1 = g.BUCK
    z = g.Z_FLOOR + 1.0
    out = [(box(x0, x1, y0, y1, z, z + 1.6), BLUE_PCB)]
    out.append((cyl_z(x0 + 21.0, (y0 + y1) / 2, z + 1.6, z + 8.5, 6.3, 32), (52, 54, 58)))     # inductor
    out.append((union([cyl_z(x, (y0 + y1) / 2, z + 1.6, z + 11.5, 4.0, 28) for x in (x0 + 7.0, x1 - 6.5)]), (30, 30, 34)))
    out.append((box(x0 + 30, x0 + 34, y0 + 2, y0 + 12, z + 1.6, z + 11.5), TERMINAL))           # trimmer
    out.append((box(x0 + 12, x0 + 18, y1 - 8, y1 - 2, z + 1.6, z + 5.5), BLACK))               # LM2596
    return out


# ---- 2 x 18650 holder + cells (robot frame) ----------------------------------------------------
def battery_pack():
    x0, x1, y0, y1 = g.BATT
    z0, z1 = g.Z_FLOOR, g.Z_FLOOR + g.BATT_H
    yc = (y0 + y1) / 2
    holder = box(x0, x1, y0, y1, z0, z1)
    for dy in (-10.0, 10.0):
        holder = holder - cyl_x(yc + dy, z0 + 10.5 + 0.5, x0 + 2, x1 - 2, 9.6, seg=48) \
                        - box(x0 + 2, x1 - 2, yc + dy - 7.0, yc + dy + 7.0, z0 + 11, z1 + 1)
    cells = union([cyl_x(yc + dy, z0 + 11.0, x0 + 6, x1 - 6, 9.1, seg=48) for dy in (-10.0, 10.0)])
    return [(holder, BLACK), (cells, CELL)]


# ---- KCD1 rocker switch in the deck (robot frame) -----------------------------------------------
def switch():
    sx, sy, lx, ly = g.SWITCH
    top = g.Z_DECK
    body_ = box(sx - lx / 2 + 0.3, sx + lx / 2 - 0.3, sy - ly / 2 + 0.3, sy + ly / 2 - 0.3, top - 17, top)
    bezel = box(sx - lx / 2 - 1.5, sx + lx / 2 + 1.5, sy - ly / 2 - 1.5, sy + ly / 2 + 1.5, top, top + 2)
    rock = Manifold.batch_hull([box(sx - 6, sx + 6, sy - 4, sy + 4, top + 2, top + 2.5),
                                box(sx - 6, sx - 2, sy - 4, sy + 4, top + 2, top + 5.0)])
    return [(body_ + bezel, BLACK), (rock, (200, 30, 30))]


# ---- servo (servo-local frame) -------------------------------------------------------------------
def servo(horn=None, horn_ang=0.0, colour=SERVO_BLUE, with_horn=True):
    p = g.servo_parts(horn=horn, horn_ang=horn_ang)
    out = [(p["case"], colour), (p["spline"], WHITE), (p["cable"], (150, 90, 40))]
    if with_horn and "horn" in p:
        out.append((p["horn"], WHITE))
    return out


def horn_only(horn, horn_ang=0.0):
    p = g.servo_parts(horn=horn, horn_ang=horn_ang)
    return [(p["horn"], WHITE)]


# ---- TT motor, standing upright in the wheel leg (leg frame) -------------------------------------
def tt_motor():
    y0, y1 = g.MOTOR_Y0, g.MOTOR_Y1
    ym = (y0 + y1) / 2
    hw = g.MOTOR_W / 2
    top = g.MOTOR_LEN - g.MOTOR_FRONT - 20.0                  # end of the gearbox (39)
    gear = box(-hw, hw, y0, y1, 0.25, top) + cyl_y(0, 0.25, y0, y1, hw, 48)
    for sx in (1, -1):
        gear = gear - cyl_y(sx * g.MOTOR_HOLE_DX, g.MOTOR_HOLE_D, y0 - 1, y1 + 1, 1.6, 20)
    gear = gear + cyl_y(0, 0, y1, y1 + 1.2, 4.2, 32) + cyl_y(0, 0, y0 - 1.2, y0, 4.2, 32)
    out = [(gear, YELLOW)]
    can_top = g.MOTOR_LEN - g.MOTOR_FRONT - 1.5
    can = cyl_z(0, ym, top, can_top, 10.0, 40) ^ box(-7.6, 7.6, ym - 9.4, ym + 9.4, 0, 100)
    out.append((can, SILVER))
    cap = cyl_z(0, ym, can_top, g.MOTOR_LEN - g.MOTOR_FRONT, 9.0, 40) ^ box(-7.0, 7.0, ym - 8.6, ym + 8.6, 0, 100)
    out.append((cap, BLACK))
    tabs = union([box(-0.3, 0.3, ym + dy - 1.2, ym + dy + 1.2, g.MOTOR_LEN - g.MOTOR_FRONT, g.MOTOR_LEN - g.MOTOR_FRONT + 2.5)
                  for dy in (-4.5, 4.5)])
    out.append((tabs, GOLD))
    shaft = cyl_y(0, 0, y0 - g.SHAFT_OUT, y1 + g.SHAFT_OUT, 2.7, 24) ^ box(-1.85, 1.85, -200, 200, -5, 5)
    out.append((shaft, WHITE))
    # motor screws: pan heads on the wheel side, nuts behind the leg
    scr = []
    for sx in (1, -1):
        x = sx * g.MOTOR_HOLE_DX
        scr.append(cyl_y(x, g.MOTOR_HOLE_D, y1, y1 + 2.2, 2.75, 24))
        scr.append(cyl_y(x, g.MOTOR_HOLE_D, g.LEG_Y0 - 2.4, y1, 1.45, 16))
        scr.append(cyl_y(x, g.MOTOR_HOLE_D, g.LEG_Y0 - 2.4, g.LEG_Y0, 3.1, 6))
    out.append((union(scr), STEEL))
    # the two motor wires, up through the leg
    w = []
    for dy, col in ((-4.5, (36, 36, 38)), (4.5, (205, 35, 35))):
        w.append((cyl_z(0, ym + dy * 0.6, g.MOTOR_LEN - g.MOTOR_FRONT + 1.5, g.LEG_ZTOP + 3.0, 0.8, 10), col))
    return out + w


# ---- HC-SR04 in the mast head (head frame) --------------------------------------------------------
def sr04():
    h = g.HEAD
    pcb_x1 = h["x1"] + 1.0 - g.SR04_EYE_L
    pcb_x0 = pcb_x1 - g.SR04_PCB[2]
    ez = (h["z0"] + h["z1"]) / 2
    out = [(box(pcb_x0, pcb_x1, -22.5, 22.5, ez - 10, ez + 10), BLUE_PCB)]
    cans = union([cyl_x(sy * g.SR04_EYE_DY, ez, pcb_x1, pcb_x1 + g.SR04_EYE_L, g.SR04_EYE_R, seg=48) -
                  cyl_x(sy * g.SR04_EYE_DY, ez, pcb_x1 + g.SR04_EYE_L - 1.0, pcb_x1 + g.SR04_EYE_L + 1, 7.0, seg=48)
                  for sy in (1, -1)])
    out.append((cans, SILVER))
    out.append((union([cyl_x(sy * g.SR04_EYE_DY, ez, pcb_x1 + g.SR04_EYE_L - 1.2, pcb_x1 + g.SR04_EYE_L - 0.9, 7.1, seg=48)
                       for sy in (1, -1)]), (80, 82, 88)))
    out.append((box(pcb_x0 - 1.5, pcb_x0, -8, 8, ez - 4, ez + 4), BLACK))
    out.append((box(pcb_x0 - 1.0, pcb_x1 + 1.0, -5.2, 5.2, ez - 12.5, ez - 10), BLACK))
    out.append((pins([(pcb_x0 + pcb_x1) / 2], [-3.81, -1.27, 1.27, 3.81], ez - 16.5, ez - 12.5), GOLD))
    return out


# ---- screws (robot frame) --------------------------------------------------------------------------
def pivot_nut(sy):
    """Nut of one rocker pivot, sitting in the trap on the rocker's outer face (turns with the rocker)."""
    px, pz = g.P_ROCKER
    out = []
    for sy in (sy,):
        y1 = g.ROCKER_Y[1]
        y0 = y1 - 2.4
        a, b = (y0, y1) if sy > 0 else (-y1, -y0)
        out.append(g.xz(g.hex_cs(2.75).rotate(30).translate((px, pz)), a, b) - cyl_y(px, pz, -100, 100, 1.5, 16))
    return [(union(out), STEEL)]


def deck_screws():
    return [(union([cyl_z(x, y, g.Z_DECK, g.Z_DECK + 2.2, 2.75, 24) for x, y in g.DECK_POSTS]), STEEL)]

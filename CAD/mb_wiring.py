#!/usr/bin/env python3
"""Wiring diagram generator shared by the NAFSAN micro:bit robots.

Draws, from above: the micro:bit breakout board (micro:bit standing in its socket), the generic
PCA9685 16-channel servo board, the AMS1117-3.3 regulator, the DRV8833 motor-driver module(s) and
the parts of one robot (servos, TT motors, HC-SR04P, line sensors, battery, switch, 5 V buck).
Same drawing style as the original Arduino diagrams (wiring_parts.py).

A robot's CAD/<robot>_wiring.py calls draw(cfg, svg_path, png_path).
cfg keys:
  title           "NAFSAN SPIDER V1"
  servos          [("S1", ("FRONT-LEFT", "hip")), ...]      S1..S9 -> PCA9685 channel 0..8
  motors          [("M1", ["LEFT front", "LEFT middle"]), ...]   TT motors per output
  sonar           "HC-SR04P (eyes)" or None                 TRIG -> P1, ECHO -> P2
  line            [("P13", "LEFT"), ...]                     TCRT5000 modules (3.3 V)
  buck, buck_amps 5 V buck converter text
  map_title, map_lines    the "which servo is which" panel (text lines)
  notes           extra lines for the IMPORTANT panel
Channel map (same as Common/mb_core.ts): servo Sn -> channel n-1; motor M1 -> 14/15, M2 -> 12/13,
M3 -> 10/11, M4 -> 8/9 (IN1 / IN2 of a DRV8833 input pair).
"""
import math
import os
import subprocess

import wiring_parts as wp

wp.DY = 0
from wiring_parts import (BG, C, Ln, Part, R, battery, darker, e, rocker, sr04, svg, tcrt, text,  # noqa: E402
                          tt_motor, wire)

CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]
W, H = 2000, 1560

BAT, V5, GND, V33 = "#d32f2f", "#fb8c00", "#263238", "#e91e63"
SV_G, SV_V, SV_S = "#6d4c41", "#e53935", "#ff9800"
TRIG, ECHO = "#3949ab", "#26a69a"
SCL_C, SDA_C = "#00897b", "#5e35b1"
IN_COL = ["#1e88e5", "#43a047", "#8e24aa", "#00acc1", "#7cb342", "#5c6bc0", "#d81b60", "#6d4c41"]
LINE_COL = ["#43a047", "#1e88e5", "#8e24aa", "#00acc1"]
M_RED, M_BLK = "#e53935", "#212121"

MOTOR_CH = {"M1": (14, 15), "M2": (12, 13), "M3": (10, 11), "M4": (8, 9)}
DRV_OF = {"M1": (0, "A"), "M2": (0, "B"), "M3": (1, "A"), "M4": (1, "B")}   # module #, output pair

# ---------------------------------------------------------------- PCA9685 board (mm, top-left origin)
PCA_L, PCA_W = 62.5, 25.4
CH_U = {ch: 8.2 + (ch // 4) * 13.0 + (ch % 4) * 2.54 for ch in range(16)}
ROW_V = {"G": 1.9, "V": 4.44, "S": 6.98}                     # GND at the board edge, PWM innermost
END_PINS = ["GND", "OE", "SCL", "SDA", "VCC", "V+"]
END_V = {n: 6.3 + i * 2.54 for i, n in enumerate(END_PINS)}
TERM = {"+": (28.6, 22.4), "-": (33.9, 22.4)}


def pca(P):
    """Generic PCA9685 16-channel servo board from above: servo headers at the top edge, I2C at the left."""
    P.open()
    R(0, 0, PCA_L, PCA_W, "url(#gPca)", 1.0, "#0d3c78", 0.3)
    for u, v in ((3.0, 3.0), (PCA_L - 3.0, 3.0), (3.0, PCA_W - 3.0), (PCA_L - 3.0, PCA_W - 3.0)):
        C(u, v, 1.4, BG, "#c9a227", 0.4)
    for ch, u in CH_U.items():
        for r, v in ROW_V.items():
            fill = {"G": "#212121", "V": "#c62828", "S": "#fbc02d"}[r]
            R(u - 1.1, v - 1.1, 2.2, 2.2, fill, 0.2)
            C(u, v, 0.4, "#ffca28")
    for u in (1.6, PCA_L - 1.6):
        R(u - 1.3, END_V["GND"] - 1.3, 2.6, END_V["V+"] - END_V["GND"] + 2.6, "#212121", 0.3)
        for v in END_V.values():
            C(u, v, 0.5, "#ffca28")
    R(18.0, 11.0, 9.0, 7.0, "#1d1d1d", 0.4)                  # PCA9685 chip
    R(26.0, 19.6, 10.6, 5.8, "url(#gTermG)", 0.5, "#1b5e20", 0.25)   # V+ screw terminal
    for u, v in TERM.values():
        C(u, v + 0.4, 1.5, "url(#gSilverR)", "#616161", 0.15)
    P.close()
    for ch, u in CH_U.items():
        P.silk(u, 9.4, str(ch), 1.35, "#ffffff")
    for r, v in ROW_V.items():
        P.silk((CH_U[7] + CH_U[8]) / 2, v, {"G": "GND", "V": "V+", "S": "PWM"}[r], 1.0, "#cfd8dc")
    for n, v in END_V.items():
        P.silk(3.4, v, n, 1.15, "#ffffff", "start")
    P.silk(28.6, 18.5, "+", 1.8, "#ffffff")
    P.silk(33.9, 18.5, "−", 1.8, "#ffffff")
    P.silk(45.0, 22.0, "V+  5 V for the servos", 1.2, "#ffca28")
    P.silk(44.0, 14.0, "PCA9685  16-channel servo board", 1.5, "#ffffff")
    P.silk(44.0, 16.4, "(I2C 0x40 - no address pads bridged)", 1.1, "#cfd8dc", weight="normal")
    P.silk(6.5, 23.6, "end pins bent up", 1.1, "#ffca28", "start", "normal")

    def p(name):
        if name.startswith("CH"):
            ch, r = name[2:].split(".")
            return P.pt(CH_U[int(ch)], ROW_V[r])
        if name.startswith("T"):
            return P.pt(*TERM[name[1:]])
        return P.pt(1.6, END_V[name])
    P.p = p


# ---------------------------------------------------------------- micro:bit breakout (generic, upright socket)
BRK_L, BRK_W = 60.0, 24.5
BRK_PINS = ["3V", "3V", "3V", "GND", "GND", "GND", "P0", "P1", "P2", "P8", "P12", "P13", "P14", "P15", "P16", "P19", "P20"]
BRK_U = {i: 4.4 + i * 3.2 for i in range(len(BRK_PINS))}
BRK_V = 19.8


def breakout(P):
    P.open()
    R(0, 0, BRK_L, BRK_W, "url(#gBrk)", 1.0, "#000", 0.3)
    R(1.5, 2.0, 57.0, 7.0, "#111", 0.6)                       # upright socket
    R(4.2, 4.7, 51.6, 1.6, "url(#gMb)", 0.3, "#000", 0.15)     # micro:bit seen edge-on
    for i in range(5):
        R(20.2 + i * 3.9, 3.9, 1.2, 0.8, "#ff3d00")
    for i in BRK_U:
        fill = {"3V": "#c62828", "GND": "#424242"}.get(BRK_PINS[i], "#2e7d32")
        R(BRK_U[i] - 1.1, BRK_V - 1.1, 2.2, 2.2, fill, 0.2)
        C(BRK_U[i], BRK_V, 0.4, "#ffca28")
    P.close()
    for i, n in BRK_U.items():
        P.silk(n, 17.3, BRK_PINS[i], 1.1, "#ffffff")
    P.silk(30.0, 11.6, "micro:bit breakout board (upright socket)", 1.55, "#ffffff")
    P.silk(30.0, 14.4, "pin order differs between makes: follow the labels on YOUR board", 1.05, "#ffca28",
           weight="normal")

    def p(name, k=0):
        idx = [i for i, n in enumerate(BRK_PINS) if n == name][k]
        return P.pt(BRK_U[idx], BRK_V)
    P.p = p


# ---------------------------------------------------------------- AMS1117-3.3 module
def ams(P):
    P.open()
    R(0, 0, 14.0, 11.0, "url(#gPcbBlue)", 0.6, "#0d3c78", 0.25)
    R(3.5, 1.6, 7.0, 5.0, "#1d1d1d", 0.3)
    R(4.5, 0.4, 5.0, 1.4, "#9e9e9e", 0.2)
    for i in range(3):
        R(2.9 + i * 4.1 - 0.9, 8.6, 1.8, 1.8, "#424242", 0.2)
        C(2.9 + i * 4.1, 9.5, 0.4, "#ffca28")
    P.close()
    for i, n in enumerate(["IN", "GND", "OUT"]):
        P.silk(2.9 + i * 4.1, 7.6, n, 1.05, "#ffffff")
    P.pin = {n: P.pt(2.9 + i * 4.1, 9.5) for i, n in enumerate(["IN", "GND", "OUT"])}


# ---------------------------------------------------------------- DRV8833 module
DRV_IN = ["IN1", "IN2", "IN3", "IN4"]
DRV_OUT = ["OUT1", "OUT2", "OUT3", "OUT4"]


def drv8833(P, n):
    P.open()
    R(0, 0, 18.5, 16.0, "url(#gDrv)", 0.6, "#4a148c", 0.25)
    R(6.5, 5.5, 5.5, 5.0, "#1d1d1d", 0.3)
    for i in range(4):
        for u in (1.4, 17.1):
            R(u - 0.9, 2.6 + i * 2.54 - 0.9, 1.8, 1.8, "#424242", 0.2)
            C(u, 2.6 + i * 2.54, 0.4, "#ffca28")
    for i in range(2):
        R(6.3 + i * 5.5 - 0.9, 14.6 - 0.9, 1.8, 1.8, "#424242", 0.2)
        C(6.3 + i * 5.5, 14.6, 0.4, "#ffca28")
    P.close()
    for i in range(4):
        P.silk(2.8, 2.6 + i * 2.54, DRV_IN[i], 0.95, "#ffffff", "start")
        P.silk(15.7, 2.6 + i * 2.54, DRV_OUT[i], 0.95, "#ffffff", "end")
    P.silk(6.3, 12.6, "VCC", 0.95, "#ffffff")
    P.silk(11.8, 12.6, "GND", 0.95, "#ffffff")
    P.silk(9.25, -1.3, f"DRV8833 #{n}", 1.7, "#4a148c")
    P.pin = {DRV_IN[i]: P.pt(1.4, 2.6 + i * 2.54) for i in range(4)}
    P.pin.update({DRV_OUT[i]: P.pt(17.1, 2.6 + i * 2.54) for i in range(4)})
    P.pin.update({"VCC": P.pt(6.3, 14.6), "GND": P.pt(11.8, 14.6)})


def plug(x, y, w, h):
    """Black housing of a Dupont / servo plug sitting on header pins."""
    e(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="2" fill="#1c1c1c" stroke="#000" '
      f'stroke-width="0.8" fill-opacity="0.92"/>')


def dot(x, y, col):
    e(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.6" fill="{col}" stroke="#fff" stroke-width="1"/>')


def sg90(P):
    """SG90 seen from the horn side: shaft at (0, 0), case towards +v, cable out of the +v end."""
    P.open()
    R(-6.1, -10.7, 12.2, 32.4, "#1565c0", 1.0, "#0d3c78", 0.3)
    for v in (-8.4, 19.4):
        C(0, v, 1.0, BG, "#0d3c78", 0.2)
    R(-6.1, -5.9, 12.2, 22.8, "url(#gServo)", 0.8, "#0d3c78", 0.3)
    C(0, 0, 5.9, "#1e88e5", "#0d47a1", 0.3)
    C(-0.2, 7.0, 2.6, "#1e88e5", "#0d47a1", 0.25)
    e('<path d="M-2.9,0 L-2.0,-15 A2,2 0 0 1 2.0,-15 L2.9,0 Z" fill="#fafafa" stroke="#9e9e9e" stroke-width="0.25"/>')
    C(0, 0, 3.6, "#fafafa", "#9e9e9e", 0.25)
    C(0, 0, 1.0, "#9e9e9e")
    P.close()
    P.silk(0, 12.5, "SG90", 2.0, "#e3f2fd")
    P.cable = P.pt(0, 22.0)


def buck(P, amps):
    P.open()
    R(0, 0, 43, 21, "url(#gBuck)", 1.0, "#1b5e20", 0.3)
    R(14, 4.5, 12, 12, "#1f1f1f", 0.8)
    for i in range(8):
        Ln(15.5 + i * 1.3, 6, 15.5 + i * 1.3, 15, "#616161", 0.35)
    R(6, 11.5, 4.5, 6, "#1565c0", 0.4)
    C(8.25, 14.5, 1.4, "#d4a017", "#8d6e00", 0.2)
    for u, v in ((2.2, 4), (2.2, 17), (40.8, 4), (40.8, 17)):
        C(u, v, 1.6, "#cfd8dc", "#78909c", 0.25)
        C(u, v, 0.7, "#90a4ae")
    P.close()
    P.silk(4.6, 4.0, "IN+", 1.5, "#ffffff", "start")
    P.silk(4.6, 17.0, "IN−", 1.5, "#ffffff", "start")
    P.silk(38.4, 4.0, "OUT+", 1.5, "#ffffff", "end")
    P.silk(38.4, 17.0, "OUT−", 1.5, "#ffffff", "end")
    P.silk(21.5, 19.3, f"set to 5.0 V · {amps}", 1.25, "#c8e6c9", "middle", "normal")
    P.pin = {"IN+": P.pt(2.2, 4), "IN-": P.pt(2.2, 17), "OUT+": P.pt(40.8, 4), "OUT-": P.pt(40.8, 17)}


def microbit_front(P):
    """BBC micro:bit V2 seen from the front (display side)."""
    P.open()
    R(0, 0, 51.6, 42.0, "url(#gMb)", 2.5, "#000", 0.3)
    for u in (5.4, 46.2):
        C(u, 38.0, 3.2, BG, "#c9a227", 0.6)
    for i in range(5):
        for j in range(5):
            R(17.1 + i * 3.9, 11.6 + j * 3.9, 1.2, 1.8, "#ff3d00", 0.2)
    for u, s in ((7.2, "A"), (44.4, "B")):
        R(u - 3.0, 18.0, 6.0, 6.0, "#424242", 0.6)
        C(u, 21.0, 1.8, "#212121", "#757575", 0.2)
    R(23.0, 3.0, 5.6, 3.6, "#c9a227", 1.8, None)
    R(0.6, 36.4, 50.4, 5.6, "#c9a227", 0.3)
    for i in range(26):
        R(1.2 + i * 1.94, 36.6, 1.1, 5.2, "#e0b84a")
    P.close()
    P.silk(7.2, 26.8, "A", 2.4, "#ffffff")
    P.silk(44.4, 26.8, "B", 2.4, "#ffffff")
    P.silk(25.8, 8.6, "touch logo", 1.4, "#cfd8dc", weight="normal")
    P.silk(25.8, 33.6, "speaker + microphone on the back · USB on the top edge", 1.25, "#cfd8dc", weight="normal")


def offset_path(pts, d):
    out = []
    n = len(pts)
    for i in range(n):
        segs = []
        if i > 0:
            segs.append((pts[i - 1], pts[i]))
        if i < n - 1:
            segs.append((pts[i], pts[i + 1]))
        nrm = []
        for (x0, y0), (x1, y1) in segs:
            L = math.hypot(x1 - x0, y1 - y0) or 1
            nrm.append(((y1 - y0) / L, -(x1 - x0) / L))
        if len(nrm) == 1:
            nx, ny = nrm[0]
            out.append((pts[i][0] + nx * d, pts[i][1] + ny * d))
        else:
            (ax, ay), (bx, by) = nrm
            mx, my = ax + bx, ay + by
            k = d / max(1e-9, (mx * ax + my * ay))
            out.append((pts[i][0] + mx * k, pts[i][1] + my * k))
    return out


def servo_cable(path, offs=(-5.2, 0.0, 5.2), cols=(SV_G, SV_V, SV_S)):
    for d, c in zip(offs, cols):
        wire(offset_path(path, d), c, w=4.2, r=9)


def panel(x0, y0, w, h, title):
    e(f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" rx="10" fill="#ffffff" stroke="#cfd8dc" stroke-width="2"/>')
    text(x0 + 20, y0 + 28, title, 17, "start", "bold", "#e65100")


def draw(cfg, svg_path, png_path):
    svg.clear()
    e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
    e(wp.DEFS)
    e("""<defs>
<linearGradient id="gPca" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#1e5fbf"/><stop offset="1" stop-color="#0d3c78"/></linearGradient>
<linearGradient id="gBrk" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#2e7d32"/><stop offset="1" stop-color="#1b4d1e"/></linearGradient>
<linearGradient id="gDrv" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#8e24aa"/><stop offset="1" stop-color="#4a148c"/></linearGradient>
<linearGradient id="gMb" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#3a3f47"/><stop offset="1" stop-color="#16181c"/></linearGradient>
<linearGradient id="gTermG" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#66bb6a"/><stop offset="1" stop-color="#2e7d32"/></linearGradient>
<linearGradient id="gServo" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#1976d2"/><stop offset=".5" stop-color="#42a5f5"/><stop offset="1" stop-color="#1565c0"/></linearGradient>
<linearGradient id="gBuck" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#43a047"/><stop offset="1" stop-color="#1b5e20"/></linearGradient>
</defs>""")
    e(f'<rect width="{W}" height="{H}" fill="{BG}"/>')
    text(40, 38, f"{cfg['title']} (micro:bit) — Wiring Diagram", 30, "start", "bold", "#e65100")
    text(40, 70, "Parts drawn from above. Black plugs = female jumper / servo plug on header pins "
         "· grey dots = wires soldered together · wires that only cross are not connected", 15, "start", "normal",
         "#546e7a")

    servos = cfg.get("servos", [])
    motors = cfg.get("motors", [])
    K = 9.0
    PX, PY = 430, 470
    B = Part(PX, PY, K)
    pca(B)

    # ------------------------------------------------------------------ servos on PCA9685 channels
    n = len(servos)
    if n:
        chan = {s: int(s[1:]) - 1 for s, _ in servos}
        nmot = sum(len(l) for _, l in motors)
        xs0, xs1 = 120, (1080 if nmot <= 4 else 900)
        order = sorted(servos, key=lambda t: chan[t[0]])
        step = (xs1 - xs0) / max(1, n - 1)
        sx = {s: (xs0 + i * step if n > 1 else (xs0 + xs1) / 2) for i, (s, _) in enumerate(order)}
        ytop = 225
        cx_of = {s: B.p(f"CH{chan[s]}.S")[0] for s, _ in servos}
        left = [s for s, _ in order if sx[s] <= cx_of[s]]
        right = [s for s, _ in order if sx[s] > cx_of[s]]
        lev = {}
        y_hi, y_lo = 350, 440
        for grp, rev in ((left, True), (right, False)):
            seq = sorted(grp, key=lambda s: cx_of[s], reverse=rev)
            for i, s in enumerate(seq):
                lev[s] = y_hi + i * (y_lo - y_hi) / max(1, max(len(left), len(right)) - 0.5)
        for s, lab in servos:
            S = Part(sx[s], ytop, 4.6)
            sg90(S)
            text(sx[s], ytop - 118, lab[0], 14 if n > 6 else 15, "middle", "bold", "#263238")
            if len(lab) > 1 and lab[1]:
                text(sx[s], ytop - 100, lab[1], 13, "middle", "normal", "#546e7a")
            e(f'<circle cx="{sx[s] + 30:.1f}" cy="{ytop - 40:.1f}" r="13" fill="#263238"/>')
            text(sx[s] + 30, ytop - 39.5, s, 12, "middle", "bold", "#fff")
            cx, cy = S.cable
            gx, gy = B.p(f"CH{chan[s]}.G")
            _, sy_ = B.p(f"CH{chan[s]}.S")
            path = [(cx, cy), (cx, lev[s]), (gx, lev[s]), (gx, gy - 1.3 * K)]
            servo_cable(path, offs=(5.2, 0.0, -5.2) if sx[s] <= gx else (-5.2, 0.0, 5.2), cols=(SV_G, SV_V, SV_S))
            plug(gx - 1.5 * K, gy - 1.3 * K, 3.0 * K, sy_ - gy + 2.6 * K)

    # ------------------------------------------------------------------ DRV8833 modules + TT motors
    drvs = []
    if motors:
        nmod = 1 if all(DRV_OF[ch][0] == 0 for ch, _ in motors) else 2
        for k in range(nmod):
            Pd = Part(1060, 470 + k * 240, 7.0)
            drv8833(Pd, k + 1)
            drvs.append(Pd)
        # PCA PWM pins -> DRV inputs
        wi = 0
        for ch, _ in sorted(motors):
            mod, pair = DRV_OF[ch]
            ins = ("IN1", "IN2") if pair == "A" else ("IN3", "IN4")
            for c, inn in zip(MOTOR_CH[ch], ins):
                a = B.p(f"CH{c}.S")
                b = drvs[mod].pin[inn]
                col = IN_COL[wi % len(IN_COL)]
                ly = 455 - wi * 9
                lx = 1006 + wi * 5.5
                wire([a, (a[0], ly), (lx, ly), (lx, b[1]), b], col, "dup", "dup", w=3.6, r=6)
                text(a[0], ly - 8, f"{c}", 11, "middle", "bold", col)
                wi += 1
        # motors on the outputs
        y = 120
        rows = []
        for ch, labels in sorted(motors):
            mod, pair = DRV_OF[ch]
            outs = ("OUT1", "OUT2") if pair == "A" else ("OUT3", "OUT4")
            for lab in labels:
                rows.append((ch, lab, mod, outs))
        for j, (ch, lab, mod, outs) in enumerate(rows):
            ym = 120 + j * 98 if len(rows) > 4 else 300 + j * 130
            Pm = Part(1440, ym, 2.4, flip=True)
            tt_motor(Pm)
            text(1355, ym - 8, f"{lab}  ({ch})", 13.5, "middle", "bold", "#263238")
            pa, pb = Pm.pin["+"], Pm.pin["-"]
            oa, ob = drvs[mod].pin[outs[0]], drvs[mod].pin[outs[1]]
            xa = 1206 + (j % 4) * 9
            same = [r for r in rows[:j] if r[0] == ch]
            if same:                                    # second motor of a parallel pair
                k0 = rows.index(same[0])
                xa0 = 1206 + (k0 % 4) * 9
                wire([(xa0, pa[1]), pa], M_RED, None, None, w=3.8)
                wire([(xa0 + 22, pb[1]), pb], M_BLK, None, None, w=3.8)
                wire([(xa0, prev_a[k0][1]), (xa0, pa[1])], M_RED, None, None, w=3.8)
                wire([(xa0 + 22, prev_b[k0][1]), (xa0 + 22, pb[1])], M_BLK, None, None, w=3.8)
                wp.joint(xa0, prev_a[k0][1])
                wp.joint(xa0 + 22, prev_b[k0][1])
                text(1355, ym + 66, "in parallel with the motor above", 11.5, "middle", "normal", "#546e7a")
            else:
                wire([oa, (xa, oa[1]), (xa, pa[1]), pa], M_RED, "dup", None, w=3.8)
                wire([ob, (xa + 22, ob[1]), (xa + 22, pb[1]), pb], M_BLK, "dup", None, w=3.8)
            if j == 0:
                prev_a, prev_b = {}, {}
            prev_a[j], prev_b[j] = (xa, pa[1]), (xa + 22, pb[1])
        text(1340, 1040, "Motor turns the wrong way? Swap its 2 wires.", 12.5, "middle", "normal", "#546e7a")

    # ------------------------------------------------------------------ breakout + micro:bit
    K2 = 7.0
    BB = Part(330, 800, K2)
    breakout(BB)
    # I2C + logic power to the PCA9685 (bent-up pins at its left end)
    conn = [("P19", 0, "SCL", SCL_C), ("P20", 0, "SDA", SDA_C), ("3V", 1, "VCC", V33), ("GND", 1, "GND", GND)]
    for i, (bp_, k, pp_, col) in enumerate(conn):
        a = BB.p(bp_, k)
        b = B.p(pp_)
        ly = 990 + i * 11
        lx = 300 - i * 11
        wire([a, (a[0], ly), (lx, ly), (lx, b[1]), b], col, "dup", "dup", w=3.8, r=7)
    text(240, 650, "I2C:", 13, "end", "bold", "#37474f")
    text(240, 668, "P19 → SCL", 12, "end", "normal", SCL_C)
    text(240, 686, "P20 → SDA", 12, "end", "normal", SDA_C)

    # ------------------------------------------------------------------ HC-SR04P
    if cfg.get("sonar"):
        Ps = Part(40, 1075, 4.6)
        sr04(Ps)
        text(40 + 22.5 * 4.6, 1060, cfg["sonar"], 14, "middle", "bold", "#263238")
        conn = [("VCC", "3V", 0, V33), ("TRIG", "P1", 0, TRIG), ("ECHO", "P2", 0, ECHO), ("GND", "GND", 0, GND)]
        for i, (pin, dst, k, col) in enumerate(conn):
            a = Ps.pin[pin]
            b = BB.p(dst, k)
            ly = 1215 + i * 11
            wire([a, (a[0], ly), (260 + i * 11, ly), (260 + i * 11, 1050 - i * 9), (b[0], 1050 - i * 9), b], col,
                 "dup", "dup", w=3.8, r=7)

    # ------------------------------------------------------------------ line sensors
    for i, (pin, lab) in enumerate(cfg.get("line", [])):
        yt = 775 + i * 88
        Pt = Part(40, yt, 4.0)
        tcrt(Pt)
        text(40 + 16 * 4.0, yt - 8, f"TCRT5000 line sensor {lab}", 12.5, "middle", "bold", "#263238")
        col = LINE_COL[i % len(LINE_COL)]
        a = Pt.pin["OUT"]
        b = BB.p(pin)
        lx = 214 + i * 9
        ly = 1088 + i * 9
        wire([a, (lx, a[1]), (lx, ly), (b[0], ly), b], col, "dup", "dup", w=3.6, r=6)
        for nm, c2 in (("VCC", V33), ("GND", GND)):
            q = Pt.pin[nm]
            wire([q, (q[0] + 14, q[1])], c2, "dup", None, w=3.0)

    # ------------------------------------------------------------------ AMS1117 regulator
    Pa = Part(800, 860, 7.0)
    ams(Pa)
    text(800 + 7 * 7, 848, "AMS1117-3.3", 14, "middle", "bold", "#263238")
    text(800 + 7 * 7, 830, "5 V → 3.3 V for the micro:bit", 11.5, "middle", "normal", "#546e7a")
    o3, g3 = BB.p("3V", 2), BB.p("GND", 2)
    wire([Pa.pin["OUT"], (Pa.pin["OUT"][0], 1035), (o3[0], 1035), o3], V33, "dup", "dup", w=3.8, r=7)
    wire([Pa.pin["GND"], (Pa.pin["GND"][0], 1024), (g3[0], 1024), g3], GND, "dup", "dup", w=3.8, r=7)

    # ------------------------------------------------------------------ power
    Pb = Part(60, 1305, 3.0)
    battery(Pb)
    text(60 + 38.5 * 3, 1305 + 41 * 3 + 24, "Battery holder 2 × 18650 (7.4 V)", 16, "middle", "bold", "#263238")
    bp = (60 + 77 * 3, 1305 + 10.6 * 3)
    bn = (60 + 77 * 3, 1305 + 29.6 * 3)
    top_tab, bot_tab = rocker(440, 1235)
    text(372, 1235, "power", 14, "end", "bold", "#263238")
    text(372, 1253, "switch", 14, "end", "bold", "#263238")
    Pk = Part(700, 1340, 5.0)
    buck(Pk, cfg.get("buck_amps", "3 A"))
    text(700 + 21.5 * 5, 1340 - 18, cfg.get("buck", "5 V buck converter (3 A or more)"), 15, "middle", "bold",
         "#263238")
    wire([bp, (bp[0] + 40, bp[1]), (bp[0] + 40, bot_tab[1] + 40), (bot_tab[0], bot_tab[1] + 40), bot_tab], BAT,
         None, None)
    ysw = top_tab[1] - 26
    wire([top_tab, (top_tab[0], ysw), (600, ysw), (600, Pk.pin["IN+"][1]), Pk.pin["IN+"]], BAT, None, "bare")
    wp.tag(520, ysw, "7.4 V switched", BAT)
    wire([bn, (bn[0] + 60, bn[1]), (bn[0] + 60, 1500), (650, 1500), (650, Pk.pin["IN-"][1]), Pk.pin["IN-"]], GND,
         None, "bare")
    op, on = Pk.pin["OUT+"], Pk.pin["OUT-"]
    tp, tn = B.p("T+"), B.p("T-")
    x5, xg = 960, 978
    wire([op, (x5, op[1]), (x5, 722), (tp[0], 722), tp], V5, "bare", "bare")
    wire([on, (xg, on[1]), (xg, 740), (tn[0], 740), tn], GND, "bare", "bare")
    wp.tag(x5, 1180, "5 V", V5)
    ai, ag = Pa.pin["IN"], Pa.pin["GND"]
    wire([(x5, 950), (ai[0] - 8, 950), (ai[0] - 8, ai[1] + 26), (ai[0], ai[1] + 26), ai], V5, None, "dup", w=3.8)
    wp.joint(x5, 950)
    wire([(xg, 965), (ag[0] + 8, 965), (ag[0] + 8, ag[1] + 30), (ag[0], ag[1] + 30), ag], GND, None, "dup", w=3.8)
    wp.joint(xg, 965)
    if drvs:
        xv = 993
        wire([(600, ysw), (600, ysw - 18), (xv, ysw - 18), (xv, 600)], BAT, None, None)
        wp.joint(600, ysw)
        for k, Pd in enumerate(drvs):
            v, g = Pd.pin["VCC"], Pd.pin["GND"]
            yl = v[1] + 22 + 4
            wire([(xv, yl), (v[0], yl), v], BAT, None, "dup", w=4.0)
            wire([(xg, yl + 14), (g[0], yl + 14), g], GND, None, "dup", w=4.0)
            wp.joint(xv, yl)
            wp.joint(xg, yl + 14)
        wp.tag(xv, 1120, "7.4 V to the motor drivers", BAT)

    # micro:bit front view
    Pm = Part(1222, 1215, 4.4)
    microbit_front(Pm)
    text(1222 + 25.8 * 4.4, 1195, "BBC micro:bit V2 (front)", 16, "middle", "bold", "#263238")
    text(1222 + 25.8 * 4.4, 1215 + 42 * 4.4 + 22, "stands in the breakout socket,", 12.5, "middle", "normal",
         "#546e7a")
    text(1222 + 25.8 * 4.4, 1215 + 42 * 4.4 + 40, "display facing away from the board", 12.5, "middle", "normal",
         "#546e7a")

    # ------------------------------------------------------------------ panels (right column)
    px, pw = 1480, 490
    y = 100
    ylist = cfg.get("map_lines", [])
    if ylist:
        h = 50 + 23 * len(ylist)
        panel(px, y, pw, h, cfg.get("map_title", "WHICH PIN IS WHICH"))
        for i, ln in enumerate(ylist):
            text(px + 20, y + 60 + i * 23, ln, 13.5, "start", "normal", "#37474f")
        y += h + 18
    rows = [(BAT, "7.4 V battery + (after the switch)"), (GND, "GND / battery − (all GNDs are joined)"),
            (V5, "5 V buck OUT+ → PCA9685 V+ terminal, AMS1117 IN"), (V33, "3.3 V (AMS1117 OUT, breakout 3V)"),
            (SCL_C, "I2C clock: P19 → SCL"), (SDA_C, "I2C data: P20 → SDA")]
    if servos:
        rows += [(SV_G, "servo brown → GND row"), (SV_V, "servo red → V+ row"), (SV_S, "servo orange → PWM row")]
    if cfg.get("sonar"):
        rows += [(TRIG, "HC-SR04P TRIG ← P1"), (ECHO, "HC-SR04P ECHO → P2")]
    if motors:
        rows += [(IN_COL[0], "PCA9685 PWM pin → DRV8833 IN (jumper wire)"), (M_RED, "motor red → OUT1 / OUT3"),
                 (M_BLK, "motor black → OUT2 / OUT4")]
    for i, (pin, lab) in enumerate(cfg.get("line", [])):
        rows.append((LINE_COL[i % len(LINE_COL)], f"line sensor {lab} OUT → {pin}"))
    h = 50 + 26 * len(rows)
    panel(px, y, pw, h, "WIRE COLOURS")
    for i, (c, txt) in enumerate(rows):
        x, yy = px + 22, y + 58 + i * 26
        e(f'<line x1="{x}" y1="{yy}" x2="{x + 34}" y2="{yy}" stroke="{darker(c)}" stroke-width="7" stroke-linecap="round"/>')
        e(f'<line x1="{x}" y1="{yy}" x2="{x + 34}" y2="{yy}" stroke="{c}" stroke-width="4" stroke-linecap="round"/>')
        text(x + 46, yy, txt, 13, "start", "normal", "#37474f")
    y += h + 18
    notes = ["1. Set the buck converter to 5.0 V with a multimeter BEFORE",
             "    connecting it. 5 V feeds the servos (PCA9685 V+) and the",
             "    AMS1117, which makes 3.3 V for the micro:bit and sensors.",
             "2. Bend the PCA9685's two 6-pin end headers straight up with",
             "    pliers, then plug the I2C jumpers on from above.",
             "3. micro:bit pins take 3.3 V only - never 5 V.",
             "4. Switch the robot OFF before plugging in the USB cable",
             "    to flash the .hex (micro:bit top edge)."]
    if motors:
        notes += ["5. DRV8833: VCC from the switched battery (7.4 V). If your",
                  "    module has an EEP / SLP / STBY pin, wire it to 3V."]
    notes += cfg.get("notes", [])
    h = 50 + 22 * len(notes)
    panel(px, y, pw, h, "IMPORTANT")
    for i, ln in enumerate(notes):
        text(px + 20, y + 60 + i * 22, ln, 13, "start", "normal", "#37474f")
    e("</svg>")
    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(svg))
    print("wrote", svg_path)
    to_png(svg_path, png_path)


def to_png(svg_path, png_path):
    exe = next((c for c in CHROME if os.path.exists(c)), None)
    if not exe:
        print("(no Chrome/Edge found - PNG not updated)")
        return
    d = os.path.dirname(svg_path)
    html = os.path.join(d, "_wiring.html")
    with open(html, "w", encoding="utf-8") as f:
        f.write(f"<html><body style='margin:0'><img src='{os.path.basename(svg_path)}' width='{W}' height='{H}'>"
                "</body></html>")
    tmp = os.path.join(d, "_wiring_full.png")
    subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--allow-file-access-from-files", f"--window-size={W + 40},{H + 200}",
                    f"--screenshot={tmp}", "file:///" + html.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    from PIL import Image
    Image.open(tmp).crop((0, 0, W, H)).convert("RGB").save(png_path, optimize=True)
    os.remove(tmp)
    os.remove(html)
    print("wrote", png_path)

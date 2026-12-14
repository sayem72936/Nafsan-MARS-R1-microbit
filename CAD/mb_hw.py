#!/usr/bin/env python3
"""Shared 3D model of the micro:bit electronics used by every NAFSAN micro:bit robot.

    printed ELECTRONICS CARRIER (58 x 63 x 3 mm, the same 4 x M3 corner holes in every robot) with
      * a micro:bit edge-connector BREAKOUT board (upright socket, e.g. Kitronik 5601B / SparkFun
        BOB-13989 / the generic "micro:bit breakout board" with a vertical socket) + BBC micro:bit V2
      * a generic PCA9685 16-channel 12-bit PWM / servo board (62.5 x 25.4 mm, I2C 0x40)
      * an AMS1117-3.3 regulator module (5 V -> 3.3 V for the micro:bit)
    DRV8833 motor-driver modules (robots with DC motors) sit elsewhere in each robot: drv8833_parts().

The carrier keeps the footprint and hole pattern of the earlier board, so every robot's pads,
pillars, windows and roof slots still line up.  Carrier frame used here:

    x : across the carrier (-29 .. +29)    socket along x, PCA9685 I2C header at the -x end
    y : along the carrier  (-31.5 .. +31.5) breakout + micro:bit at -y, PCA9685 at +y
    z : 0 = underside of the carrier        micro:bit top edge at z = MB_TOP

Every function takes a placement (cx, cy, z, rot): the carrier centre in robot coordinates, the
height of its underside and a rotation about z in degrees (rot = 0: display faces -y).

Breakout boards differ by a few millimetres, so the breakout is NOT held in a pocket: it sits on
the flat front half of the carrier against a low back fence, held by double-sided foam tape.  Only
the socket position matters (micro:bit centred on the carrier, socket centre line at SOCKET_Y).
"""
import math

import numpy as np
from manifold3d import Manifold

# ---- carrier (printed) ---------------------------------------------------------------------------
BOARD_W, BOARD_D = 58.0, 63.0                          # carrier outline (x, y)
CARRIER_T = 3.0
PCB_T = CARRIER_T                                      # (old name: everything sits on top of this)
HOLES = [(sx * 25.2, sy * 27.9) for sx in (-1, 1) for sy in (-1, 1)]   # M3, countersunk from the top
FENCE = (-14.0, 14.0, -6.5, -5.0, 3.0)                 # breakout back fence: x0 x1 y0 y1 height
# ---- breakout + micro:bit ------------------------------------------------------------------------
BRK_W, BRK_Y0, BRK_Y1, BRK_T = 60.0, -31.0, -6.5, 1.6  # breakout PCB (reference size; most are 58-62)
SOCKET_Y = -20.1                                       # centre line of the micro:bit socket slot
SOCKET = (57.0, 7.0, 10.0)                             # socket body: length, width, height above PCB
HDR_Y = (-13.5, -8.5)                                  # breakout pin headers (2 rows, behind the socket)
MB_W, MB_H, MB_PCB = 51.6, 42.0, 1.6                   # BBC micro:bit outline (width, height), PCB
MB_INSERT = 5.6                                        # edge connector inside the socket
MB_Z0 = CARRIER_T + BRK_T + SOCKET[2] - MB_INSERT      # micro:bit bottom edge, from the carrier underside (9)
MB_TOP = MB_Z0 + MB_H                                  # micro:bit top edge (51)
MB_FRONT = 3.6                                         # buttons A / B stick out this far at the front
MB_BACK = 5.0                                          # USB socket / battery plug at the back
LED_PITCH, LED_W = 3.9, 1.2                            # 5 x 5 LED matrix
LED_CW = 21.5                                          # LED matrix centre, height above micro:bit bottom
BTN_U, BTN_W = 18.6, 21.5                              # buttons A (u = -18.6) and B (u = +18.6)
USB_U = -3.0                                           # micro-USB, on the back, top edge
# ---- PCA9685 board -------------------------------------------------------------------------------
PCA_L, PCA_W, PCA_T = 62.5, 25.4, 1.6
PCA_CY = 19.2                                          # board centre (y 6.5 .. 31.9)
PCA_POST = 3.0                                         # 2 printed rails under it (foam tape: clones'
PCA_Z = CARRIER_T + PCA_POST                           #   mounting holes differ), PCB underside at 6
PCA_ON_CARRIER = True                                  # False: the robot puts the PCA9685 somewhere else
                                                       #   (pca_parts / pca_envelope) and the carrier has no rails
PCA_FLIP = False                                       # True: PCA9685 turned 180 deg on the carrier (servo
                                                       #   headers towards the micro:bit, I2C end at +x)
PCA_RAILS = [(sx * 14.0, 7.5, 19.0) for sx in (-1, 1)]  # rail x, y0, y1 (clear of the header solder joints)
PCA_HDR = (-22.5, 22.5, PCA_CY + 3.3, PCA_CY + 11.0)   # 16 x 3-pin servo headers (4 groups), outer edge
SERVO_TOP = PCA_Z + PCA_T + 2.5 + 14.4                 # servo plugs on the headers: top (24.5)
TERM_TOP = PCA_Z + PCA_T + 10.0                        # V+ screw terminal: top (17.6)
END_HDR = 3.8                                          # 6-pin end headers, pins BENT UP 90 deg with pliers
                                                       #   (as bought they point sideways: 6.3 mm + a 14 mm plug)
END_PIN_TOP = 2.5 + 6.0                                # bent pins: top above the PCB top
DUPONT = 14.4                                          # a female jumper plug on them: height
# ---- 3.3 V regulator -----------------------------------------------------------------------------
REG = (16.0, 28.5, -5.0, 5.0, 5.5)                     # AMS1117-3.3 module (foam tape): x0 x1 y0 y1 top
# ---- DRV8833 dual motor driver module ------------------------------------------------------------
DRV_L, DRV_W, DRV_T = 18.5, 16.0, 1.6                  # the common small DRV8833 module (pins downwards)
DRV_H = 12.0                                           # with its header pins + jumper plugs


def _box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def _cyl_z(x, y, z0, z1, r, seg=24):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def _cone_z(x, y, z0, z1, r0, r1, seg=24):
    return Manifold.cylinder(z1 - z0, r0, r1, seg).translate((x, y, z0))


def _union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    out = parts[0]
    for p in parts[1:]:
        out = out + p
    return out


def _place(m, cx, cy, z, rot):
    return m.rotate((0, 0, rot)).translate((cx, cy, z))


def carrier():
    """The printed electronics carrier (carrier frame, underside at z = 0)."""
    hw = BOARD_W / 2, BOARD_D / 2
    c = 2.5                                                # 45 deg corner chamfers
    pts = [(-hw[0] + c, -hw[1]), (hw[0] - c, -hw[1]), (hw[0], -hw[1] + c), (hw[0], hw[1] - c),
           (hw[0] - c, hw[1]), (-hw[0] + c, hw[1]), (-hw[0], hw[1] - c), (-hw[0], -hw[1] + c)]
    from manifold3d import CrossSection
    m = Manifold.extrude(CrossSection([pts]), CARRIER_T)
    m = m + _box(FENCE[0], FENCE[1], FENCE[2], FENCE[3], CARRIER_T - 0.1, CARRIER_T + FENCE[4])
    for rx, ry0, ry1 in PCA_RAILS:
        m = m + _box(rx - 3.0, rx + 3.0, ry0, ry1, CARRIER_T - 0.1, PCA_Z)
    cut = []
    for hx, hy in HOLES:                                   # M3 countersunk: the boards lie over the heads
        cut += [_cyl_z(hx, hy, -1, CARRIER_T + 1, 1.7), _cone_z(hx, hy, CARRIER_T - 1.7, CARRIER_T + 0.01, 1.7, 3.4)]
    return m - _union(cut)


def local_parts():
    """Carrier + boards + micro:bit in the carrier frame: dict group -> Manifold (colour groups)."""
    z1 = CARRIER_T + BRK_T
    brk = _box(-BRK_W / 2, BRK_W / 2, BRK_Y0, BRK_Y1, CARRIER_T, z1)
    reg = _box(REG[0], REG[1], REG[2], REG[3], CARRIER_T, CARRIER_T + 1.6)
    chips = [_box(REG[0] + 3, REG[1] - 3, REG[2] + 2, REG[3] - 2, CARRIER_T + 1.6, CARRIER_T + REG[4])]
    pins = [_box(-24.0, 24.0, HDR_Y[0], HDR_Y[1], z1, z1 + 8.5)]                    # breakout pin headers
    black = [_box(-SOCKET[0] / 2, SOCKET[0] / 2, SOCKET_Y - SOCKET[1] / 2, SOCKET_Y + SOCKET[1] / 2,
                  z1, z1 + SOCKET[2])]                                               # micro:bit socket
    pca = None
    if PCA_ON_CARRIER:
        P = {k: m.rotate((0, 0, 180 if PCA_FLIP else 0)).translate((0, PCA_CY, PCA_Z)) for k, m in pca_local().items()}
        pca, pins, black = P["mdrv_pcb"], pins + [P["mdrv_pins"]], black + [P["mdrv_black"]]
    y0 = SOCKET_Y - MB_PCB / 2
    mb = _box(-MB_W / 2, MB_W / 2, y0, y0 + MB_PCB, MB_Z0, MB_TOP)
    for sx in (-1, 1):                                                   # the two big round holes ("rings")
        mb = mb - Manifold.cylinder(MB_PCB + 2, 3.4, 3.4, 24).rotate((-90, 0, 0)).translate(
            (sx * 20.5, y0 - 1, MB_Z0 + 3.4 + 0.8))
    leds = []
    for i in range(5):
        for j in range(5):
            u = (i - 2) * LED_PITCH
            w = LED_CW + (j - 2) * LED_PITCH
            leds.append(_box(u - LED_W / 2, u + LED_W / 2, y0 - 0.6, y0, MB_Z0 + w - 0.9, MB_Z0 + w + 0.9))
    btn = [_box(su * BTN_U - 3.0, su * BTN_U + 3.0, y0 - 2.0, y0, MB_Z0 + BTN_W - 3.0, MB_Z0 + BTN_W + 3.0)
           for su in (-1, 1)]
    caps = [Manifold.cylinder(MB_FRONT - 2.0, 1.7, 1.7, 20).rotate((90, 0, 0)).translate(
        (su * BTN_U, y0 - 2.0, MB_Z0 + BTN_W)) for su in (-1, 1)]
    back = [_box(USB_U - 4.0, USB_U + 4.0, y0 + MB_PCB, y0 + MB_PCB + 3.0, MB_TOP - 5.5, MB_TOP),   # micro-USB
            _box(10.0, 16.0, y0 + MB_PCB, y0 + MB_PCB + MB_BACK, MB_TOP - 7.5, MB_TOP - 1.0),       # battery plug
            _box(-8.0, 6.0, y0 + MB_PCB, y0 + MB_PCB + 1.2, MB_Z0 + 12, MB_Z0 + 26)]                 # chips
    gold = _box(-MB_W / 2 + 1, MB_W / 2 - 1, y0 - 0.05, y0 + MB_PCB + 0.05, MB_Z0 + 0.5, MB_Z0 + MB_INSERT)
    # group names kept from the earlier board so every renderer keeps working:
    #   mdrv_term = printed carrier, mdrv_pcb = the three bought boards
    return {"mdrv_pcb": _union([brk, pca, reg] + chips), "mdrv_pins": _union(pins), "mdrv_term": carrier(),
            "mdrv_black": _union(black), "microbit": _union([mb] + back), "mb_leds": _union(leds),
            "mb_buttons": _union(btn + caps), "mb_gold": gold}


def colours():
    return {"mdrv_pcb": (30, 75, 160), "mdrv_pins": (25, 25, 28), "mdrv_term": (200, 202, 208),
            "mdrv_black": (35, 35, 38), "microbit": (30, 32, 38), "mb_leds": (235, 40, 30),
            "mb_buttons": (60, 60, 64), "mb_gold": (215, 170, 60)}


def parts(cx, cy, z, rot=0.0):
    """Carrier + boards + micro:bit placed in robot coordinates: list of (group, Manifold)."""
    return [(g, _place(m, cx, cy, z, rot)) for g, m in local_parts().items()]


def envelope(cx, cy, z, rot=0.0, plugs=True):
    """Space the electronics need (with the jumper / servo plugs and the micro:bit) - for fit tests."""
    hw = BOARD_W / 2, BOARD_D / 2
    top = CARRIER_T + BRK_T + 8.5 if PCA_ON_CARRIER else CARRIER_T + REG[4]
    m = [_box(-hw[0], hw[0], -hw[1], hw[1], 0, top),
         _box(-BRK_W / 2, BRK_W / 2, BRK_Y0, BRK_Y1, 0, CARRIER_T + BRK_T + SOCKET[2]),
         _box(-MB_W / 2 - 0.5, MB_W / 2 + 0.5, SOCKET_Y - MB_PCB / 2 - MB_FRONT,
              SOCKET_Y + MB_PCB / 2 + MB_BACK, 0, MB_TOP)]
    if plugs:
        m.append(_box(-25.0, 25.0, HDR_Y[0] - 1, HDR_Y[1] + 1, 0, CARRIER_T + BRK_T + 2.5 + 14.4))
    out = _place(_union(m), cx, cy, z, rot)
    if PCA_ON_CARRIER:
        out = out + _place(pca_envelope_local(plugs).rotate((0, 0, 180 if PCA_FLIP else 0)).translate(
            (0, PCA_CY, PCA_Z)), cx, cy, z, rot)
    return out


# ---- PCA9685 board on its own (centre (0, 0), PCB underside z = 0, I2C header at -x) ---------------
def pca_local():
    pz = PCA_T
    y0 = -PCA_CY
    pca = _box(-PCA_L / 2, PCA_L / 2, -PCA_W / 2, PCA_W / 2, 0, pz) + _box(-5, 5, -6, 1, pz, pz + 1.6)
    pins = [_box(PCA_HDR[0], PCA_HDR[1], PCA_HDR[2] + y0, PCA_HDR[3] + y0, pz, pz + 8.5)]      # 16 servo headers
    for sx in (-1, 1):                                    # 6-pin end headers: housing + pins bent upright
        x0 = PCA_L / 2 - 0.5
        pins += [_box(*sorted((sx * x0, sx * (x0 + 2.5))), -7.6, 7.6, pz, pz + 2.5),
                 _box(*sorted((sx * (PCA_L / 2 + 1.9), sx * (PCA_L / 2 + END_HDR - 0.6))), -7.6, 7.6, pz, pz + END_PIN_TOP)]
    black = _box(-5.0, 5.0, -PCA_W / 2 + 0.6, -4.0, pz, pz + 10.0)                               # V+ terminal
    return {"mdrv_pcb": pca, "mdrv_pins": _union(pins), "mdrv_black": black}


def pca_envelope_local(plugs=True, servo_plugs=True):
    pz = PCA_T
    y0 = -PCA_CY
    m = [_box(-PCA_L / 2, PCA_L / 2, -PCA_W / 2, PCA_W / 2, 0, pz + 10.0),
         _box(-PCA_L / 2 - END_HDR, PCA_L / 2 + END_HDR, -7.6, 7.6, pz - 1.0, pz + END_PIN_TOP)]
    if plugs:                                             # I2C jumper plugs on the bent-up pins at the -x end
        m.append(_box(-PCA_L / 2 - END_HDR - 0.5, -PCA_L / 2 + 1.0, -8.0, 8.0, pz, pz + 2.5 + DUPONT))
        if servo_plugs:
            m.append(_box(PCA_HDR[0] - 1, PCA_HDR[1] + 1, PCA_HDR[2] + y0 - 1, PCA_HDR[3] + y0 + 1, pz,
                          SERVO_TOP - PCA_Z))
    return _union(m)


def pca_parts(cx, cy, z, rot=0.0):
    return [(g, _place(m, cx, cy, z, rot)) for g, m in pca_local().items()]


def pca_envelope(cx, cy, z, rot=0.0, plugs=True, servo_plugs=True):
    return _place(pca_envelope_local(plugs, servo_plugs), cx, cy, z, rot)


def to_robot(u, v, w, cx, cy, z, rot=0.0):
    """A point of the carrier frame in robot coordinates."""
    a = math.radians(rot)
    return np.array([cx + u * math.cos(a) - v * math.sin(a), cy + u * math.sin(a) + v * math.cos(a), z + w])


def window_cutter(cx, cy, z, rot=0.0, depth=40.0, w0=None, w1=None, margin=1.5):
    """A box that cuts a viewing window in front of the micro:bit (display, buttons A / B and logo).

    It starts at the front face of the micro:bit and goes `depth` mm out (towards -y of the carrier).
    w0 / w1: window bottom / top, measured from the carrier underside (default: socket top .. micro:bit top).
    """
    w0 = CARRIER_T + BRK_T + SOCKET[2] + 1.0 if w0 is None else w0
    w1 = MB_TOP + 1.0 if w1 is None else w1
    y_face = SOCKET_Y - MB_PCB / 2 - MB_FRONT
    m = _box(-MB_W / 2 - margin, MB_W / 2 + margin, y_face - depth, y_face + 0.5, w0, w1)
    return _place(m, cx, cy, z, rot)


def slot_cutter(cx, cy, z, rot=0.0, z_from=None, z_to=None, gap=1.0):
    """A vertical slot the micro:bit can stand up through (roof / lid), with room for the buttons
    in front and the USB plug behind."""
    z_from = MB_Z0 if z_from is None else z_from
    z_to = MB_TOP + 60 if z_to is None else z_to
    y0 = SOCKET_Y - MB_PCB / 2 - MB_FRONT - gap
    y1 = SOCKET_Y + MB_PCB / 2 + MB_BACK + gap
    m = _box(-MB_W / 2 - gap, MB_W / 2 + gap, y0, y1, z_from, z_to)
    return _place(m, cx, cy, z, rot)


def usb_cutter(cx, cy, z, rot=0.0, z_to=None):
    """Hole above the micro:bit's USB socket, so a cable plugs in from above."""
    y0 = SOCKET_Y + MB_PCB / 2 - 1.0
    m = _box(USB_U - 7.0, USB_U + 7.0, y0 - 1.0, y0 + 9.0, MB_TOP - 6.0, (z_to or MB_TOP + 60) - z)
    return _place(m, cx, cy, z, rot)


def pad_points(cx, cy, rot=0.0):
    """Robot xy of the 4 corner holes (pads / screws go here)."""
    return [tuple(to_robot(hx, hy, 0, cx, cy, 0, rot)[:2]) for hx, hy in HOLES]


# ---- DRV8833 module (placed separately in the robots with DC motors) -----------------------------
def drv8833_local():
    """DRV8833 module lying flat on foam tape, centre at (0, 0), underside z = 0: (group, Manifold)."""
    pcb = _box(-DRV_L / 2, DRV_L / 2, -DRV_W / 2, DRV_W / 2, 0, DRV_T)
    chip = _box(-3.0, 3.0, -2.5, 2.5, DRV_T, DRV_T + 1.2)
    pins = _union([_box(-DRV_L / 2 + 0.6, DRV_L / 2 - 0.6, sy * DRV_W / 2 - sy * 2.6 - 1.25,
                        sy * DRV_W / 2 - sy * 2.6 + 1.25, DRV_T, DRV_H) for sy in (-1, 1)])
    return [("mdrv_pcb", pcb + chip), ("mdrv_pins", pins)]


def drv8833_parts(cx, cy, z, rot=0.0):
    return [(g, _place(m, cx, cy, z, rot)) for g, m in drv8833_local()]


def drv8833_envelope(cx, cy, z, rot=0.0):
    return _place(_box(-DRV_L / 2 - 0.5, DRV_L / 2 + 0.5, -DRV_W / 2 - 0.5, DRV_W / 2 + 0.5, 0, DRV_H + 2.0),
                  cx, cy, z, rot)


if __name__ == "__main__":
    for g, m in parts(0, 0, 0):
        b = m.bounding_box()
        print(f"{g:12s} vol {m.volume():8.0f}  bbox {np.round(b, 1)}")
    print("micro:bit bottom / top above carrier underside:", MB_Z0, MB_TOP)
    print("envelope bbox", np.round(envelope(0, 0, 0).bounding_box(), 1))

#!/usr/bin/env python3
"""NAFSAN MARS R1 - 3D animation (MP4 + GIF preview).

The rover drives on a Mars-coloured ground with rocks. Every frame the suspension solver
(terrain.solve_pose) puts all 6 wheels on the ground, so the rocker-bogie and the differential
bar move exactly like the real thing. Steering angles, motor hold-until-steered, mast moves and the
auto-explore sequence follow the firmware (MakeCode/robot.ts).

Run:  python animate.py            (about 10-15 min on 8 cores; needs ffmpeg on PATH)
      FRAMES=0:50 python animate.py   render only some frames (test)
Writes Images/mars_rover_animation.mp4 and Images/mars_rover_animation_preview.gif
"""
import math
import os
import shutil
import subprocess
import sys
from multiprocessing import Pool

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import rover_generator as g
import terrain

FPS = 25
W, H = 1280, 720
FR_DIR = os.path.join(g.HERE, "_frames")
MP4 = os.path.join(g.IMG_DIR, "mars_rover_animation.mp4")
GIF = os.path.join(g.IMG_DIR, "mars_rover_animation_preview.gif")
SKY = ((196, 138, 100), (236, 190, 150))
FOG = (230, 182, 142)
V = 150.0                     # mm/s driving speed in the film
CURVE_R = 420.0               # firmware CURVE_R
OMEGA = math.radians(48)      # spin rate, rad/s
STEER_RATE = 250.0            # deg/s (firmware 5 deg per 20 ms tick)

ROCKS = [(330, 100, 28, 30), (720, -100, 26, 32), (980, 30, 18, 40), (560, 230, 22, 35), (300, -260, 30, 40),
         (1250, -280, 24, 30), (60, 320, 30, 38)]


def ease(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def curve_steer(R, sign=1, back=False):
    """Steering angles (firmware convention: + = turn left) for a curve of radius R (sign +1 = left)."""
    fi = math.degrees(math.atan(g.WHEEL_X / (R - g.YW)))
    fo = math.degrees(math.atan(g.WHEEL_X / (R + g.YW)))
    if sign > 0:
        st = {"FL": fi, "FR": fo, "RL": -fi, "RR": -fo}
    else:
        st = {"FL": -fo, "FR": -fi, "RL": fo, "RR": fi}
    return st


SPIN_L = {"FL": -43.5, "FR": 43.5, "RL": 43.5, "RR": -43.5}
ZERO = {w: 0.0 for w in g.STEERED}


# ====================================================================== script -> states
class Sim:
    """Integrates the rover state frame by frame and records everything one frame needs."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.steer = dict(ZERO)
        self.spin = {w: 0.0 for w in g.WHEELS}
        self.pan = self.tilt = 0.0
        self.q = None
        self.rocks = list(ROCKS)
        self.frames = []

    def hf(self):
        return terrain.height_fn(self.rocks)

    def wheel_xy(self, w):
        return g.WHEEL_POS[w[0]], g.YW * g.side_of(w)

    def roll(self, dt, v, omega):
        """Move the body with forward speed v (mm/s) and yaw rate omega (rad/s); spin each wheel."""
        for w in g.WHEELS:
            wx, wy = self.wheel_xy(w)
            vx, vy = v - omega * wy, omega * wx                  # wheel point velocity (body frame)
            a = math.radians(self.steer.get(w, 0.0))
            along = vx * math.cos(a) + vy * math.sin(a)
            self.spin[w] += math.degrees(along * dt / terrain.R_WHEEL)
        self.yaw += omega * dt
        self.x += v * dt * math.cos(self.yaw - omega * dt / 2)
        self.y += v * dt * math.sin(self.yaw - omega * dt / 2)

    def emit(self, n=1, cam=None, caption="", cmd="", hud=None, fly=0.0, title=None):
        for _ in range(n):
            hf = self.hf()
            self.q = terrain.solve_pose(hf, self.x, self.y, math.degrees(self.yaw), self.steer, self.q, iters=10)
            pose = terrain.pose_dict(self.x, self.y, math.degrees(self.yaw), self.q, dict(self.steer), dict(self.spin),
                                     self.pan, self.tilt)
            c = dict(cam(self) if callable(cam) else cam)
            self.frames.append(dict(pose=pose, cam=c, caption=caption, cmd=cmd, hud=hud(self) if callable(hud) else hud,
                                    fly=fly, title=title, rocks=list(self.rocks), xy=(self.x, self.y)))

    # ---- actions (each advances time by whole frames)
    def steer_to(self, tgt, cam, **kw):
        dt = 1.0 / FPS
        while True:
            done = True
            for w in g.STEERED:
                d = tgt[w] - self.steer[w]
                if abs(d) > 1e-6:
                    done = False
                self.steer[w] += max(-STEER_RATE * dt, min(STEER_RATE * dt, d))
            self.emit(1, cam, **kw)
            if done:
                break

    def drive(self, secs, v, omega, cam, mast=None, **kw):
        dt = 1.0 / FPS
        n = int(round(secs * FPS))
        for i in range(n):
            ramp = min(1.0, (i + 1) / 6, (n - i) / 6)           # soft start / stop (RAMP)
            self.roll(dt, v * ramp, omega * ramp)
            if mast:
                mast(self, i / FPS)
            self.emit(1, cam, **kw)

    def hold(self, secs, cam, mast=None, **kw):
        n = int(round(secs * FPS))
        for i in range(n):
            if mast:
                mast(self, i / FPS)
            self.emit(1, cam, **kw)


def follow(az, el, scale=1.55, dz=110.0, lead=0.0):
    def f(s):
        return dict(az=az, el=el, scale=scale,
                    centre=(s.x + lead * math.cos(s.yaw), s.y + lead * math.sin(s.yaw), dz))
    return f


def sonar_cm(s):
    """Distance the HC-SR04 would see: straight ahead of the head, to the nearest tall rock."""
    a = s.yaw + math.radians(s.pan)
    hx = s.x + g.MAST_X * math.cos(s.yaw) - g.MAST_Y * math.sin(s.yaw)
    hy = s.y + g.MAST_X * math.sin(s.yaw) + g.MAST_Y * math.cos(s.yaw)
    best = 250.0
    for cx, cy, h, r in s.rocks:
        if h < 60:
            continue
        dx, dy = cx - hx, cy - hy
        along = dx * math.cos(a) + dy * math.sin(a)
        perp = abs(-dx * math.sin(a) + dy * math.cos(a))
        if along > 0 and perp < r * 0.8:
            best = min(best, (along - math.sqrt(max(0, (r * 0.8) ** 2 - perp ** 2))) / 10.0)
    return best


def script():
    s = Sim()
    # ---- A: fly-in assembly (studio orbit)
    nA = int(4.2 * FPS)
    for i in range(nA):
        t = i / (nA - 1)
        s.emit(1, dict(az=-75 + 37 * ease(t), el=26 - 6 * ease(t), scale=1.45, centre=(0, 0, 150), shift=170),
               fly=1.0 - ease(t * 1.25), title="NAFSAN MARS R1" if t > 0.25 else None)
    s.hold(0.8, dict(az=-38, el=20, scale=1.45, centre=(0, 0, 150), shift=170), title="NAFSAN MARS R1")
    # ---- B: steering demo
    camB = dict(az=-28, el=40, scale=1.75, centre=(0, 0, 100))
    kw = dict(caption="4 steering corners (MG90S servos) - 'C' centres them for fitting the horns", cmd="C")
    s.hold(0.5, camB, **kw)
    s.steer_to({w: 30.0 for w in g.STEERED}, camB, **kw)
    s.hold(0.3, camB, **kw)
    s.steer_to({w: -30.0 for w in g.STEERED}, camB, **kw)
    s.hold(0.3, camB, **kw)
    s.steer_to(SPIN_L, camB, caption="Spin pose: all 4 corners point around the middle", cmd="L")
    s.hold(0.6, camB, caption="Spin pose: all 4 corners point around the middle", cmd="L")
    s.steer_to(ZERO, camB, caption="", cmd="")
    # ---- C: drive forward over rocks
    hud = lambda s_: dict(speed="7", dist=f"{sonar_cm(s_):.0f} cm")
    kwC = dict(caption="F - forward: the rocker-bogie keeps all 6 wheels on the rocks", cmd="F", hud=hud)
    s.drive(8.6, V, 0.0, follow(-62, 13, 1.45, 100, 120), **kwC)
    # ---- D: curve left (G)
    st = curve_steer(CURVE_R, +1)
    kwD = dict(caption=f"G - curve left: inner wheels {st['FL']:.0f}°, outer {st['FR']:.0f}° (R = {CURVE_R / 10:.0f} cm)",
               cmd="G", hud=hud)
    s.steer_to(st, follow(-62, 22, 1.35, 100), **kwD)
    s.drive(5.0, V, V / CURVE_R, follow(-62, 22, 1.35, 100), **kwD)
    s.steer_to(ZERO, follow(-62, 22, 1.35, 100), **kwD)
    # ---- E: spin on the spot (L)
    kwE = dict(caption="L - spin on the spot: wheels turn first, then the motors start", cmd="L", hud=hud)
    camE = lambda s_: dict(az=-50, el=48, scale=1.6, centre=(s_.x, s_.y, 90))
    s.steer_to(SPIN_L, camE, **kwE)
    s.drive(3.2, 0.0, OMEGA, camE, **kwE)
    s.steer_to(ZERO, camE, **kwE)
    # ---- F: mast panorama (K)
    camF = lambda s_: dict(az=math.degrees(s_.yaw) - 40, el=16, scale=2.3, centre=(s_.x, s_.y, 175))
    kwF = dict(caption="K - look around: the pan / tilt mast sweeps the HC-SR04 'eyes'", cmd="K", hud=hud)

    def pano(s_, t):
        T = 4.0
        u = min(1.0, t / T)
        s_.pan = 80 * math.sin(2 * math.pi * u)
        s_.tilt = 25 * math.sin(4 * math.pi * u) if u < 0.5 else -20 * math.sin(4 * math.pi * u)
    s.hold(4.0, camF, mast=pano, **kwF)
    s.pan = s.tilt = 0.0
    # ---- G: auto explore (A) towards a boulder
    bx = s.x + 900 * math.cos(s.yaw)
    by = s.y + 900 * math.sin(s.yaw)
    s.rocks.append((bx, by, 130.0, 75.0))
    camG = follow(math.degrees(s.yaw) - 120, 18, 1.2, 110, 260)
    kwG = dict(caption="A - auto explore: cruise, scan with the mast, stop at 30 cm", cmd="A", hud=hud)
    dt = 1.0 / FPS
    k = 0
    while sonar_cm(s) > 31.0 and k < 15 * FPS:
        s.pan = 20 * math.sin(k / FPS * 2.4)
        ramp = min(1.0, (k + 1) / 6)
        s.roll(dt, V * ramp, 0.0)
        s.emit(1, camG, **kwG)
        k += 1
    for i in range(5):                                     # brake
        s.roll(dt, V * (1 - (i + 1) / 5), 0.0)
        s.emit(1, camG, **kwG)
    kwG2 = dict(caption="A - obstacle! look left (60°) ... look right ... the right side is clearer", cmd="A",
                hud=hud)
    look = lambda tgt: (lambda s_, t: setattr(s_, "pan", s_.pan + max(-3, min(3, tgt - s_.pan)) * 1.0))
    s.hold(0.9, camG, mast=look(60), **kwG2)
    s.hold(1.3, camG, mast=look(-60), **kwG2)
    s.hold(0.4, camG, mast=look(0), **kwG2)
    kwG3 = dict(caption="A - spin towards the clearer side, then explore on", cmd="A", hud=hud)
    s.steer_to(SPIN_L, camG, **kwG3)
    s.drive(1.9, 0.0, -OMEGA, camG, **kwG3)
    s.steer_to(ZERO, camG, **kwG3)
    k = 0
    s.drive(2.4, V, 0.0, camG, mast=lambda s_, t: setattr(s_, "pan", 20 * math.sin(t * 2.4)), **kwG3)
    s.pan = 0.0
    # ---- H: end card
    nH = int(3.0 * FPS)
    x0, y0 = s.x, s.y
    for i in range(nH):
        t = i / (nH - 1)
        s.emit(1, dict(az=math.degrees(s.yaw) - 140 + 80 * t, el=20, scale=1.5, centre=(x0, y0, 150), shift=240),
               title="END")
    return s.frames


# ====================================================================== rendering
FLY = None


def fly_offsets(f):
    """Assembly fly-in: every part starts away from its place and slides home (staggered)."""
    import scene
    global FLY
    if FLY is None:
        rng = np.random.default_rng(7)
        FLY = {}
        for key, tag, M in scene.layout():
            p = M[:3, 3]
            d = np.array([p[0] * 1.0, p[1] * 1.3, 0.0]) + np.array([0, 0, 150 + 90 * rng.random()])
            if key in ("body",):
                d = np.array([0, 0, -30.0])
            FLY[tag] = (d, rng.random() * 0.45)
    out = {}
    for tag, (d, delay) in FLY.items():
        u = min(1.0, max(0.0, (f - delay) / (1 - delay + 1e-9))) if f > 0 else 0.0
        out[tag] = d * ease(u) ** 1.0 if f > 0 else None
    return {k: v for k, v in out.items() if v is not None}


def font(size, bold=True):
    try:
        return ImageFont.truetype(r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf", size)
    except OSError:
        return ImageFont.load_default()


def render_frame(args):
    i, fr = args
    import scene
    path = os.path.join(FR_DIR, f"f{i:05d}.png")
    if os.path.exists(path):
        return path
    pose = fr["pose"]
    offs = fly_offsets(fr["fly"]) if fr["fly"] > 0 else None
    T = scene.tris(pose, offsets=offs)
    cam = fr["cam"]
    cx, cy, cz = cam["centre"]
    ctr = np.array(cam["centre"], float)
    if cam.get("shift"):
        r_, _, _ = scene.view_basis(cam["az"], cam["el"])
        ctr = ctr - np.asarray(r_) * cam["shift"] / cam["scale"]
    rocks = [terrain.rock_tris(*r) for r in fr["rocks"] if math.hypot(r[0] - cx, r[1] - cy) < 1600]
    extra = [(t, terrain.ROCK_C) for t in rocks]
    floor = dict(z=0.0, tile=100.0, colours=(terrain.MARS_A, terrain.MARS_B), reach=1700.0, centre=(cx, cy),
                 shadows=[(pose["body"], 150.0, 125.0)], sky=FOG)
    img, view = scene.render(T, None, az=cam["az"], el=cam["el"], W=W, Hh=H, scale=cam["scale"],
                             centre=ctr, bg=SKY, extra=extra, floor=floor)
    d = ImageDraw.Draw(img)
    if fr["title"] == "NAFSAN MARS R1":
        d.text((60, 46), "NAFSAN MARS R1", font=font(64), fill=(255, 255, 255), stroke_width=3, stroke_fill=(90, 40, 20))
        d.text((64, 128), "6-wheel rocker-bogie Mars rover · micro:bit · Bluetooth", font=font(28, False),
               fill=(255, 245, 235), stroke_width=2, stroke_fill=(90, 40, 20))
    elif fr["title"] == "END":
        d.text((60, 46), "NAFSAN MARS R1", font=font(64), fill=(255, 255, 255), stroke_width=3, stroke_fill=(90, 40, 20))
        lines = ["14 printed parts · 6 TT motors · PCA9685 + 2 DRV8833 · 6 servos",
                 "HC-SR04P mast · Bluetooth phone app · auto explore",
                 "STL files, wiring, code, app + build guide in the project folder"]
        for k, ln in enumerate(lines):
            d.text((64, 130 + k * 38), ln, font=font(28, False), fill=(255, 245, 235), stroke_width=2,
                   stroke_fill=(90, 40, 20))
    if fr["caption"]:
        f = font(30)
        w = d.textlength(fr["caption"], font=f)
        d.rounded_rectangle([W / 2 - w / 2 - 22, H - 78, W / 2 + w / 2 + 22, H - 26], 14, fill=(30, 22, 18))
        d.text((W / 2 - w / 2, H - 74), fr["caption"], font=f, fill=(255, 236, 214))
    if fr["cmd"]:
        d.rounded_rectangle([W - 210, 24, W - 24, 112], 14, fill=(30, 22, 18))
        d.text((W - 196, 30), "PHONE", font=font(18, False), fill=(255, 190, 150))
        d.text((W - 196, 50), fr["cmd"], font=font(48), fill=(255, 255, 255))
        if fr["hud"]:
            d.text((W - 140, 52), "sonar", font=font(16, False), fill=(255, 190, 150))
            d.text((W - 140, 72), fr["hud"]["dist"], font=font(22), fill=(255, 255, 255))
    img.save(path)
    return path


def main():
    os.makedirs(FR_DIR, exist_ok=True)
    print("Simulating ...")
    frames = script()
    print(f"  {len(frames)} frames = {len(frames) / FPS:.1f} s")
    sel = os.environ.get("FRAMES")
    idx = list(range(len(frames)))
    if sel:
        a, b = (int(v) for v in sel.split(":"))
        idx = idx[a:b]
    else:
        shutil.rmtree(FR_DIR, ignore_errors=True)
        os.makedirs(FR_DIR, exist_ok=True)
    jobs = [(i, frames[i]) for i in idx]
    n = int(os.environ.get("PROCS", os.cpu_count() or 4))
    with Pool(n) as pool:
        for k, _ in enumerate(pool.imap(render_frame, jobs, chunksize=2)):
            if k % 25 == 0:
                print(f"  frame {k}/{len(jobs)}", flush=True)
    if sel:
        return
    print("Encoding ...")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i",
                    os.path.join(FR_DIR, "f%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                    "-preset", "slow", "-movflags", "+faststart", MP4], check=True)
    pal = os.path.join(FR_DIR, "palette.png")
    flt = "fps=10,scale=560:-1:flags=lanczos"
    seg = ["-ss", "14", "-t", "14"]
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *seg, "-i", MP4, "-vf", flt + ",palettegen=stats_mode=diff",
                    pal], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *seg, "-i", MP4, "-i", pal, "-lavfi",
                    flt + " [x]; [x][1:v] paletteuse=dither=bayer:bayer_scale=4", GIF], check=True)
    print("  wrote", os.path.relpath(MP4, g.ROOT), "and", os.path.relpath(GIF, g.ROOT))


if __name__ == "__main__":
    main()

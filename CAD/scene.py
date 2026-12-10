#!/usr/bin/env python3
"""NAFSAN MARS R1 - the assembled rover (printed + bought parts) and a small software renderer.

  items(pose)  -> [(Manifold, rgb)]       placed parts (fit tests, exports)
  tris(pose)   -> [(triangles, rgb)]      the same, as numpy triangles (fast, for the animation)
  render(...)  -> PIL image               z-buffer rasteriser, no extra packages besides numpy + pillow
  stills()     -> the pictures in Images/
"""
import math
import os
from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw

import hardware as hw
import rover_generator as g
from rover_generator import H

# ---- colours ------------------------------------------------------------------------------------
BODY_C = (236, 236, 230)
DECK_C = (214, 217, 222)
ALU = (176, 181, 189)
DARK = (62, 66, 76)
WHEEL_C = (198, 201, 207)
MAST_C = (240, 240, 236)
RTG_C = (70, 72, 80)
GOLD_C = (214, 172, 84)
ARM_C = (228, 228, 222)
LINK_C = (120, 125, 135)

PRINTED = {"body": (g.body, BODY_C), "deck": (g.deck, DECK_C), "rtg": (g.rtg, RTG_C), "hga": (g.hga, GOLD_C),
           "arm": (g.arm, ARM_C), "bar": (g.diff_bar, DARK), "link": (g.diff_link, LINK_C),
           "rocker": (g.rocker, ALU), "bogie": (g.bogie, ALU), "leg": (g.wheel_leg, DARK),
           "wheel": (g.wheel, WHEEL_C), "bracket": (g.steer_bracket, DARK), "mast": (g.mast, MAST_C),
           "head": (g.head, MAST_C)}


@lru_cache(maxsize=None)
def geometry(key):
    """key -> list of (Manifold, rgb) in the part's own frame."""
    if key in PRINTED:
        f, c = PRINTED[key]
        return [(f(), c)]
    return {"motor": hw.tt_motor,
            "steer_servo": lambda: hw.servo(colour=hw.SERVO_BLACK, with_horn=False),
            "steer_horn": lambda: hw.horn_only("double", g.STEER_HORN_ANG),
            "pan_servo": lambda: hw.servo(with_horn=False),
            "pan_horn": lambda: hw.horn_only("single", 0.0),
            "tilt_servo": lambda: hw.servo(with_horn=False),
            "tilt_horn": lambda: hw.horn_only("single", g.TILT_HORN_ANG),
            "sr04": hw.sr04, "board": hw.microbit_board, "plugs": hw.servo_plugs, "buck": hw.buck,
            "battery": hw.battery_pack, "switch": hw.switch, "pivot_nut_L": lambda: hw.pivot_nut(1), "pivot_nut_R": lambda: hw.pivot_nut(-1),
            "deck_screws": hw.deck_screws}[key]()


MAX_EDGE = 18.0     # mm: longer triangle edges are split (keeps the rasteriser fast)


def subdivide(t, max_edge=MAX_EDGE):
    """Split triangles on their longest edge until no edge is longer than max_edge."""
    done = []
    for _ in range(14):
        e = np.stack([np.linalg.norm(t[:, 1] - t[:, 0], axis=1), np.linalg.norm(t[:, 2] - t[:, 1], axis=1),
                      np.linalg.norm(t[:, 0] - t[:, 2], axis=1)], 1)
        k = e.argmax(1)
        long_ = e[np.arange(len(t)), k] > max_edge
        done.append(t[~long_])
        t = t[long_]
        if len(t) == 0:
            break
        k = k[long_]
        a = t[np.arange(len(t)), k]
        b = t[np.arange(len(t)), (k + 1) % 3]
        c = t[np.arange(len(t)), (k + 2) % 3]
        mid = (a + b) / 2
        t = np.concatenate([np.stack([a, mid, c], 1), np.stack([mid, b, c], 1)])
    done.append(t)
    return np.concatenate(done)


@lru_cache(maxsize=None)
def geometry_tris(key):
    out = []
    for m, c in geometry(key):
        if m.is_empty():
            continue
        mesh = m.to_mesh()
        v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float64)
        out.append((subdivide(v[np.asarray(mesh.tri_verts)]), c))
    return out


GROUPS = {   # for exploded / step-by-step pictures
    "electronics": ["board", "plugs", "buck", "battery"],
    "deco": ["rtg", "hga", "arm"],
}


def layout(pose=None, shell=True, hardware=True, deck_on=True, only=None, skip=()):
    """[(key, tag, 4x4)] for everything in the scene. tag names the instance (e.g. 'leg_FL')."""
    F = g.frames(pose)
    B = F["body"]
    L = []

    def add(key, M, tag=None):
        tag = tag or key
        if only is not None and key not in only and tag not in only:
            return
        if key in skip or tag in skip:
            return
        L.append((key, tag, M))

    add("body", B)
    if deck_on:
        add("deck", B)
        add("rtg", B)
        add("hga", B)
        add("deck_screws", B) if hardware else None
        add("bar", F["bar"])
    add("arm", B)
    for s, t in ((g.LEFT, "L"), (g.RIGHT, "R")):
        add("rocker", F["rocker" + t] @ g.rocker_mount(s), "rocker_" + t)
        add("bogie", F["bogie" + t] @ g.bogie_mount(s), "bogie_" + t)
        if hardware:
            add("pivot_nut_" + t, F["rocker" + t])
        if deck_on:
            add("link", F["link" + t], "link_" + t)
    for w in g.WHEELS:
        add("leg", F["leg" + w], "leg_" + w)
        add("wheel", F["wheel" + w], "wheel_" + w)
        if hardware:
            add("motor", F["leg" + w], "motor_" + w)
        if w in g.STEERED:
            add("bracket", F["corner" + w], "bracket_" + w)
            if hardware:
                add("steer_servo", F["corner" + w] @ g.SERVO_STEER, "steer_servo_" + w)
                add("steer_horn", F["leg" + w] @ g.SERVO_STEER, "steer_horn_" + w)
    if deck_on:
        add("mast", F["mast"])
        add("head", F["head"])
        if hardware:
            add("pan_servo", B @ g.SERVO_PAN)
            add("pan_horn", F["mast"] @ H(None, (0, 0, g.Z_PAN0)))
            add("tilt_servo", F["mast"] @ g.SERVO_TILT)
            add("tilt_horn", F["head"] @ g.SERVO_TILT)
            add("sr04", F["head"])
            add("switch", B)
    if hardware:
        for k in ("board", "plugs", "buck", "battery"):
            add(k, B)
    return L


def items(pose=None, **kw):
    out = []
    for key, tag, M in layout(pose, **kw):
        for m, c in geometry(key):
            out.append((g.place(m, M), c))
    return out


def tris(pose=None, colour_override=None, offsets=None, **kw):
    """offsets: tag -> 3-vector added in world (exploded views / fly-in)."""
    out = []
    for key, tag, M in layout(pose, **kw):
        d = None if offsets is None else offsets.get(tag, offsets.get(key))
        for tr, c in geometry_tris(key):
            w = tr @ M[:3, :3].T + M[:3, 3]
            if d is not None:
                w = w + d
            out.append((w, colour_override.get(tag, c) if colour_override else c))
    return out


# ============================================================================ renderer
def view_basis(az, el):
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    r = np.cross([0, 0, 1.0], d)
    if np.linalg.norm(r) < 1e-9:
        r = np.array([math.sin(a), -math.cos(a), 0.0])
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    return r, u, d


def fit_view(tri_items, az, el, W, Hh, fill=0.9):
    r, u, d = view_basis(az, el)
    P = np.concatenate([t.reshape(-1, 3) for t, _ in tri_items])
    pr, pu = P @ r, P @ u
    mn, mx = np.array([pr.min(), pu.min()]), np.array([pr.max(), pu.max()])
    scale = fill * min(W / (mx[0] - mn[0]), Hh / (mx[1] - mn[1]))
    c2 = (mn + mx) / 2
    centre = c2[0] * r + c2[1] * u
    return scale, centre


SIZES = np.array([2, 4, 8, 16, 32, 64, 128, 256])


def _floor_fill(floor, view, Wp, Hp, light, zbuf, img):
    """Analytic ground plane z = floor['z'] (checker tiles, fog at the edge, soft shadow)."""
    r, u, d, scale, off = view["r"], view["u"], view["d"], view["scale"], view["off"]
    X = np.arange(Wp) + 0.5
    Y = np.arange(Hp) + 0.5
    pr = (X - off[0]) / scale
    pu = ((Hp - Y) - off[1]) / scale
    PR, PU = np.meshgrid(pr, pu)
    z0 = floor.get("z", 0.0)
    t = (z0 - PR * r[2] - PU * u[2]) / d[2]
    Qx = PR * r[0] + PU * u[0] + t * d[0]
    Qy = PR * r[1] + PU * u[1] + t * d[1]
    cx, cy = floor.get("centre", (0.0, 0.0))
    reach = floor.get("reach", 900.0)
    dist = np.hypot(Qx - cx, Qy - cy)
    tile = floor.get("tile", 100.0)
    ca, cb = np.array(floor.get("colours", ((226, 222, 216), (236, 233, 228))), float)
    par = (np.floor(Qx / tile) + np.floor(Qy / tile)).astype(np.int64) & 1
    col = np.where(par[..., None] > 0.5, ca, cb)
    shade = 0.36 + 0.54 * max(light[2], 0) + 0.12 * abs(d[2])
    col = col * shade
    for B, a_, b_ in floor.get("shadows", []):
        Bi = np.linalg.inv(B)
        bx = Qx * Bi[0, 0] + Qy * Bi[0, 1] + z0 * Bi[0, 2] + Bi[0, 3]
        by = Qx * Bi[1, 0] + Qy * Bi[1, 1] + z0 * Bi[1, 2] + Bi[1, 3]
        e = (bx / a_) ** 2 + (by / b_) ** 2
        col = col * (1 - 0.30 * np.clip(1.25 - e, 0, 1)[..., None])
    fog = np.clip((dist - 0.55 * reach) / (0.45 * reach), 0, 1)[..., None]
    sky = np.array(floor.get("sky", (240, 236, 230)), float)
    col = col * (1 - fog) + sky * fog
    on = (dist < reach).ravel()
    zbuf[on] = t.ravel()[on] - 0.01
    img[on] = col.reshape(-1, 3)[on]
    return np.where(on.reshape(Hp, Wp), 0, 1)


def raster(tri_items, az, el, scale, centre, Wp, Hp, bg=((228, 233, 240), (248, 249, 251)), edge=2.5,
           light_dir=(0.35, -0.45, 0.82), floor=None):
    """Returns (uint8 image Hp x Wp x 3, view dict). bg = colour or (top, bottom) gradient.
    floor = dict(z, tile, colours, reach, centre, shadows=[(B, a, b)], sky) draws the ground plane."""
    tris_ = np.concatenate([t for t, _ in tri_items])
    cols = np.concatenate([np.tile(np.array(c, float), (len(t), 1)) for t, c in tri_items])
    r, u, d = view_basis(az, el)
    nrm = np.cross(tris_[:, 1] - tris_[:, 0], tris_[:, 2] - tris_[:, 0])
    ln = np.maximum(np.linalg.norm(nrm, axis=1), 1e-12)
    nrm /= ln[:, None]
    keep = nrm @ d > 1e-6                               # back-face culling (closed meshes)
    tris_, cols, nrm = tris_[keep], cols[keep], nrm[keep]
    light = np.array(light_dir) + d * 0.6
    light /= np.linalg.norm(light)
    shade = 0.36 + 0.54 * np.clip(nrm @ light, 0, None) + 0.12 * np.abs(nrm @ d) + 0.06 * np.clip(-(nrm @ light), 0, None)
    col = cols * shade[:, None]
    P = np.stack([tris_ @ r, tris_ @ u, tris_ @ d], axis=-1)
    off = np.array([Wp / 2 - float(np.dot(centre, r)) * scale, Hp / 2 - float(np.dot(centre, u)) * scale])
    view = dict(r=r, u=u, d=d, scale=scale, off=off, W=Wp, H=Hp)
    S = np.empty_like(P)
    S[..., 0] = P[..., 0] * scale + off[0]
    S[..., 1] = Hp - (P[..., 1] * scale + off[1])
    S[..., 2] = P[..., 2]
    x0, y0 = np.floor(S[..., 0].min(1)), np.floor(S[..., 1].min(1))
    x1, y1 = np.ceil(S[..., 0].max(1)), np.ceil(S[..., 1].max(1))
    vis = (x1 >= 0) & (y1 >= 0) & (x0 < Wp) & (y0 < Hp)
    S, col, x0, y0, x1, y1 = S[vis], col[vis], x0[vis], y0[vis], x1[vis], y1[vis]
    # clip bounding boxes to the image (keeps the per-triangle grids small)
    x0, y0 = np.maximum(x0, 0), np.maximum(y0, 0)
    x1, y1 = np.minimum(x1, Wp), np.minimum(y1, Hp)
    zbuf = np.full(Hp * Wp, -1e9)
    img = np.zeros((Hp * Wp, 3))
    sky_mask = None
    if floor is not None:
        sky_mask = _floor_fill(floor, view, Wp, Hp, light, zbuf, img)
    cx_ = np.searchsorted(SIZES, x1 - x0)
    cy_ = np.searchsorted(SIZES, y1 - y0)
    big = (cx_ >= len(SIZES)) | (cy_ >= len(SIZES))
    key = np.where(big, -1, cx_ * 16 + cy_)
    for k in np.unique(key):
        if k < 0:
            continue
        gw, gh = SIZES[k // 16] + 1, SIZES[k % 16] + 1
        sel = np.nonzero(key == k)[0]
        per = max(1, 1_200_000 // (gw * gh))
        gx, gy = np.meshgrid(np.arange(gw), np.arange(gh))
        gx, gy = gx.ravel()[None], gy.ravel()[None]
        for a in range(0, len(sel), per):
            ch = sel[a:a + per]
            px = x0[ch, None] + gx + 0.5
            py = y0[ch, None] + gy + 0.5
            Sx, Sy, Sz = S[ch, :, 0], S[ch, :, 1], S[ch, :, 2]
            den = (Sy[:, 1] - Sy[:, 2]) * (Sx[:, 0] - Sx[:, 2]) + (Sx[:, 2] - Sx[:, 1]) * (Sy[:, 0] - Sy[:, 2])
            ok = np.abs(den) > 1e-9
            den = np.where(ok, den, 1.0)[:, None]
            w0 = ((Sy[:, 1, None] - Sy[:, 2, None]) * (px - Sx[:, 2, None]) + (Sx[:, 2, None] - Sx[:, 1, None]) * (py - Sy[:, 2, None])) / den
            w1 = ((Sy[:, 2, None] - Sy[:, 0, None]) * (px - Sx[:, 2, None]) + (Sx[:, 0, None] - Sx[:, 2, None]) * (py - Sy[:, 2, None])) / den
            w2 = 1 - w0 - w1
            inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6) & ok[:, None] & (px < Wp) & (py < Hp)
            if not inside.any():
                continue
            z = w0 * Sz[:, 0, None] + w1 * Sz[:, 1, None] + w2 * Sz[:, 2, None]
            ti = np.broadcast_to(ch[:, None], px.shape)[inside]
            pix = (py[inside].astype(np.int64)) * Wp + px[inside].astype(np.int64)
            zz = z[inside]
            o = np.lexsort((zz, pix))
            pix, zz, ti = pix[o], zz[o], ti[o]
            last = np.ones(len(pix), bool)
            last[:-1] = pix[1:] != pix[:-1]
            pix, zz, ti = pix[last], zz[last], ti[last]
            upd = zz > zbuf[pix]
            zbuf[pix[upd]] = zz[upd]
            img[pix[upd]] = col[ti[upd]]
    zb2, im2 = zbuf.reshape(Hp, Wp), img.reshape(Hp, Wp, 3)
    for i in np.nonzero(big)[0]:                                 # very big triangles one by one
        (ax, ay, az_), (bx, by, bz), (cx, cy, cz) = S[i]
        xa, xb = int(x0[i]), int(min(Wp - 1, x1[i]))
        ya, yb = int(y0[i]), int(min(Hp - 1, y1[i]))
        if xb < xa or yb < ya:
            continue
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-9:
            continue
        X, Y = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
        w0 = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / den
        w1 = ((cy - ay) * (X - cx) + (ax - cx) * (Y - cy)) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not inside.any():
            continue
        z = w0 * az_ + w1 * bz + w2 * cz
        sub = zb2[ya:yb + 1, xa:xb + 1]
        upd = inside & (z > sub)
        sub[upd] = z[upd]
        im2[ya:yb + 1, xa:xb + 1][upd] = col[i]
    empty = zb2 < -1e8
    if isinstance(bg[0], (tuple, list)):
        top, bot = np.array(bg[0], float), np.array(bg[1], float)
        grad = top[None, :] + (bot - top)[None, :] * np.linspace(0, 1, Hp)[:, None]
        im2[empty] = np.broadcast_to(grad[:, None, :], (Hp, Wp, 3))[empty]
    else:
        im2[empty] = bg
    if edge:
        e = np.zeros_like(empty)
        for dy, dx in ((0, 1), (1, 0)):
            e |= np.abs(zb2 - np.roll(np.roll(zb2, dy, 0), dx, 1)) > edge
        e &= ~empty
        im2[e] *= 0.38
    return np.clip(im2, 0, 255).astype(np.uint8), view


def raster_paint(tri_items, az, el, scale, centre, Wp, Hp, bg=((228, 233, 240), (248, 249, 251)), edge=True,
                 light_dir=(0.35, -0.45, 0.82), floor=None, crease=0.80):
    """Painter's algorithm (far to near, Pillow's C polygon fill) - much faster than the z-buffer.
    Edges: where the triangle-ID buffer changes part, or the surface normal turns more than ~37 deg."""
    tris_ = np.concatenate([t for t, _ in tri_items])
    cols = np.concatenate([np.tile(np.array(c, float), (len(t), 1)) for t, c in tri_items])
    part = np.concatenate([np.full(len(t), k) for k, (t, _) in enumerate(tri_items)])
    r, u, d = view_basis(az, el)
    nrm = np.cross(tris_[:, 1] - tris_[:, 0], tris_[:, 2] - tris_[:, 0])
    ln = np.maximum(np.linalg.norm(nrm, axis=1), 1e-12)
    nrm /= ln[:, None]
    keep = nrm @ d > 1e-6
    tris_, cols, nrm, part = tris_[keep], cols[keep], nrm[keep], part[keep]
    light = np.array(light_dir) + d * 0.6
    light /= np.linalg.norm(light)
    shade = 0.36 + 0.54 * np.clip(nrm @ light, 0, None) + 0.12 * np.abs(nrm @ d) + 0.06 * np.clip(-(nrm @ light), 0, None)
    col = np.clip(cols * shade[:, None], 0, 255)
    off = np.array([Wp / 2 - float(np.dot(centre, r)) * scale, Hp / 2 - float(np.dot(centre, u)) * scale])
    view = dict(r=r, u=u, d=d, scale=scale, off=off, W=Wp, H=Hp)
    sx = (tris_ @ r) * scale + off[0]
    sy = Hp - ((tris_ @ u) * scale + off[1])
    vis = (sx.max(1) >= 0) & (sy.max(1) >= 0) & (sx.min(1) < Wp) & (sy.min(1) < Hp)
    depth = (tris_ @ d).mean(1)
    order = np.nonzero(vis)[0]
    order = order[np.argsort(depth[order], kind="stable")]         # far first
    # background / floor (the floor is smooth: worked out at half size, then scaled up)
    w2, h2 = (Wp + 1) // 2, (Hp + 1) // 2
    v2 = dict(view, scale=scale / 2, off=off / 2)
    zb = np.full(h2 * w2, -1e9)
    base = np.zeros((h2 * w2, 3))
    if floor is not None:
        _floor_fill(floor, v2, w2, h2, light, zb, base)
    sky = zb.reshape(h2, w2) < -1e8
    base = base.reshape(h2, w2, 3)
    if isinstance(bg[0], (tuple, list)):
        top, bot = np.array(bg[0], float), np.array(bg[1], float)
        grad = top[None, :] + (bot - top)[None, :] * np.linspace(0, 1, h2)[:, None]
        base[sky] = np.broadcast_to(grad[:, None, :], (h2, w2, 3))[sky]
    else:
        base[sky] = bg
    im = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8)).resize((Wp, Hp), Image.BILINEAR)
    ids = Image.new("I", (Wp, Hp), 0)
    dc, dd = ImageDraw.Draw(im).draw, ImageDraw.Draw(ids).draw
    poly = np.stack([sx[order], sy[order]], -1).reshape(len(order), 6).tolist()
    ci = col[order].astype(np.int64)
    ink = (ci[:, 0] + ci[:, 1] * 256 + ci[:, 2] * 65536 + 0xFF000000 - (1 << 32)).tolist()
    tid = (order + 1).tolist()
    fc, fd = dc.draw_polygon, dd.draw_polygon
    for p_, c_, t_ in zip(poly, ink, tid):
        fc(p_, c_, 1)
        fd(p_, t_, 1)
    out = np.asarray(im).astype(np.float32)
    if edge:
        I = np.asarray(ids, dtype=np.int64)
        N = np.vstack([np.zeros((1, 3)), nrm])
        PT = np.concatenate([[-1], part])
        e = np.zeros(I.shape, bool)
        for ax in (0, 1):
            a = I
            b = np.roll(I, -1, axis=ax)
            diff = (a != b) & ((a > 0) | (b > 0))
            sel = np.nonzero(diff)
            ia, ib = a[sel], b[sel]
            hard = (PT[ia] != PT[ib]) | (np.sum(N[ia] * N[ib], 1) < crease)
            m = np.zeros(I.shape, bool)
            m[sel] = hard
            e |= m
        out[e] *= 0.38
    return np.clip(out, 0, 255).astype(np.uint8), view


def project(view, pts, ss=1):
    p = np.atleast_2d(np.asarray(pts, float))
    x = (p @ view["r"]) * view["scale"] + view["off"][0]
    y = view["H"] - ((p @ view["u"]) * view["scale"] + view["off"][1])
    return np.stack([x, y], -1) / ss


def render(tri_items, path=None, az=-35, el=25, W=1600, Hh=1100, fill=0.88, ss=2, scale=None, centre=None,
           bg=((228, 233, 240), (248, 249, 251)), extra=None, px_per_mm=None, margin=20, floor=None, zbuffer=False):
    """Render, auto-fitting the view to tri_items (extra = more triangles that do not count for the fit).
    px_per_mm: exact drawing scale (image sized to fit). Returns (PIL image, view)."""
    if px_per_mm:
        r, u, _ = view_basis(az, el)
        P = np.concatenate([t.reshape(-1, 3) for t, _ in tri_items])
        mn, mx = np.array([(P @ r).min(), (P @ u).min()]), np.array([(P @ r).max(), (P @ u).max()])
        W = int(round((mx[0] - mn[0]) * px_per_mm)) + 2 * margin
        Hh = int(round((mx[1] - mn[1]) * px_per_mm)) + 2 * margin
        scale = px_per_mm
        c2 = (mn + mx) / 2
        centre = c2[0] * r + c2[1] * u
    elif scale is None or centre is None:
        s, c = fit_view(tri_items, az, el, W, Hh, fill)
        scale = scale or s
        centre = c if centre is None else centre
    items_ = list(tri_items) + list(extra or [])
    fn = raster if zbuffer else raster_paint
    img, view = fn(items_, az, el, scale * ss, np.asarray(centre, float), W * ss, Hh * ss, bg=bg, floor=floor)
    im = Image.fromarray(img)
    if ss > 1:
        im = im.resize((W, Hh), Image.LANCZOS)
    view["ss"] = ss
    if path:
        im.save(path)
        print("  image", os.path.relpath(path, g.ROOT))
    return im, view


def ground_disc(cx=0.0, cy=0.0, r=330.0, colour=(222, 214, 205), z=0.0, n=72):
    a = np.linspace(0, 2 * math.pi, n + 1)
    ring = np.stack([cx + r * np.cos(a), cy + r * np.sin(a), np.full_like(a, z)], 1)
    c = np.array([cx, cy, z])
    t = np.array([[c, ring[k], ring[k + 1]] for k in range(n)])
    return [(t, colour)]


def shadow(pose=None, colour=(196, 188, 180)):
    B = (pose or {}).get("body", np.eye(4))
    t = []
    pts = np.array([[x, y, 0.3] for x, y in ((150, 0), (115, 118), (-115, 118), (-150, 0), (-115, -118), (115, -118))])
    pts = g.apply_pts(B, pts)
    pts[:, 2] = 0.3
    c = pts.mean(0)
    for k in range(len(pts)):
        t.append([c, pts[k], pts[(k + 1) % len(pts)]])
    return [(np.array(t), colour)]


# ============================================================================ stills
NEUTRAL_TURN = {"steer": {"FL": 14, "FR": 14, "RL": -14, "RR": -14}}
HERO_POSE = {"steer": {"FL": 12, "FR": 12, "RL": -12, "RR": -12}, "pan": -25, "tilt": 8}
SPIN_POSE = {"steer": {"FL": -43.5, "FR": 43.5, "RL": 43.5, "RR": -43.5}}


def rocks_pose():
    """Left front wheel up on a 30 mm rock: solved with the same suspension solver as the animation."""
    import terrain
    return terrain.solve_on(terrain.height_fn([(95, 100, 30.0, 30.0)]))


def studio_floor(pose=None, reach=430):
    B = (pose or {}).get("body", np.eye(4))
    return dict(reach=reach, tile=100.0, shadows=[(B, 150.0, 125.0)], sky=(236, 239, 244))


def stills():
    I = g.IMG_DIR
    T = tris(HERO_POSE)
    render(T, os.path.join(I, "rover_iso.png"), az=-38, el=22, floor=studio_floor())
    T0 = tris()
    render(T0, os.path.join(I, "rover_front.png"), az=0, el=8)
    render(T0, os.path.join(I, "rover_side.png"), az=-90, el=4)
    render(T0, os.path.join(I, "rover_top.png"), az=-90, el=89.5)
    render(T0, os.path.join(I, "rover_rear.png"), az=-145, el=20, floor=studio_floor())
    Ti = tris(deck_on=False)
    render(Ti, os.path.join(I, "rover_inside.png"), az=-130, el=48, floor=studio_floor())
    Ts = tris(SPIN_POSE)
    render(Ts, os.path.join(I, "rover_spin_steering.png"), az=-60, el=55, floor=studio_floor())
    import terrain
    P = rocks_pose()
    Tr = tris(P)
    render(Tr, os.path.join(I, "rover_on_rock.png"), az=-25, el=12,
           extra=terrain.ground_tris([(95, 100, 30.0, 30.0)], 0, 0, 340))


if __name__ == "__main__":
    stills()

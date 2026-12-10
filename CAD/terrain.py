#!/usr/bin/env python3
"""NAFSAN MARS R1 - ground, rocks and the rocker-bogie suspension solver.

Given the ground height h(x, y), the rover's position and heading, solve_pose() finds the body
height, pitch and roll, the rocker angle (the differential makes left = -right) and the two bogie
angles so that all 6 wheels sit on the ground. That is exactly what the passive suspension does.
"""
import math

import numpy as np

import rover_generator as g
from rover_generator import H

R_WHEEL = g.WHEEL_R + g.GROUSER
MARS_A, MARS_B = (196, 112, 70), (184, 102, 62)
ROCK_C = (132, 92, 70)


def bump(x, y, cx, cy, h, r):
    d = np.hypot(np.asarray(x) - cx, np.asarray(y) - cy)
    return np.where(d < r, h * np.cos(np.clip(d / r, 0, 1) * math.pi / 2) ** 2, 0.0)


def height_fn(rocks):
    def h(x, y):
        out = np.zeros(np.broadcast(np.asarray(x), np.asarray(y)).shape)
        for cx, cy, hh, r in rocks:
            out = out + bump(x, y, cx, cy, hh, r)
        return out
    return h


_S = np.linspace(-R_WHEEL, R_WHEEL, 25)
_LAT = np.array([-12.0, 0.0, 12.0])


def wheel_centre_height(hf, c, t):
    """Height of the wheel centre resting on the ground at xy c, rolling direction t (unit, xy)."""
    n = np.array([-t[1], t[0]])
    pts = c[None, None, :] + _S[:, None, None] * t[None, None, :] + _LAT[None, :, None] * n[None, None, :]
    hh = hf(pts[..., 0], pts[..., 1])
    return float(np.max(hh + np.sqrt(np.maximum(R_WHEEL ** 2 - _S ** 2, 0))[:, None]))


def body_matrix(x, y, yaw, z, pitch, roll):
    return H(g.Rz(yaw) @ g.Ry(-pitch) @ g.Rx(roll), (x, y, z))


def _wheel_state(q, x, y, yaw, steer):
    z, pitch, roll, phi, bl, br = q
    F = g.frames({"body": body_matrix(x, y, yaw, z, pitch, roll), "rocker": phi, "bogie": {"L": bl, "R": br},
                  "steer": steer})
    out = []
    for w in g.WHEELS:
        L = F["leg" + w]
        c = L[:3, 3]
        t = L[:3, 0][:2]
        t = t / max(np.linalg.norm(t), 1e-9)
        out.append((c, t))
    return out


def solve_pose(hf, x, y, yaw, steer=None, q0=None, iters=8):
    """Returns q = [z, pitch, roll, rocker, bogieL, bogieR] (mm, degrees)."""
    steer = steer or {}
    q = np.array(q0 if q0 is not None else [0, 0, 0, 0, 0, 0], float)

    def resid(q):
        st = _wheel_state(q, x, y, yaw, steer)
        return np.array([c[2] - g.Z_AXLE - (wheel_centre_height(hf, c[:2], t) - R_WHEEL) for c, t in st])

    for _ in range(iters):
        r0 = resid(q)
        if np.max(np.abs(r0)) < 0.02:
            break
        J = np.zeros((6, 6))
        for k in range(6):
            dq = np.zeros(6)
            dq[k] = 0.05 if k == 0 else 0.02
            J[:, k] = (resid(q + dq) - r0) / dq[k]
        step = np.linalg.lstsq(J, -r0, rcond=None)[0]
        q = q + np.clip(step, -15, 15)
    return q


def pose_dict(x, y, yaw, q, steer=None, spin=None, pan=0.0, tilt=0.0):
    z, pitch, roll, phi, bl, br = q
    return {"body": body_matrix(x, y, yaw, z, pitch, roll), "rocker": phi, "bogie": {"L": bl, "R": br},
            "steer": steer or {}, "spin": spin or {}, "pan": pan, "tilt": tilt}


def solve_on(hf, x=0.0, y=0.0, yaw=0.0, steer=None):
    q = solve_pose(hf, x, y, yaw, steer)
    return pose_dict(x, y, yaw, q, steer)


# ---- ground triangles ----------------------------------------------------------------------------
TILE = 100.0


def ground_tris(rocks, cx, cy, reach=700.0, tile=TILE, colours=(MARS_A, MARS_B)):
    out_a, out_b = [], []
    i0, i1 = int(math.floor((cx - reach) / tile)), int(math.ceil((cx + reach) / tile))
    j0, j1 = int(math.floor((cy - reach) / tile)), int(math.ceil((cy + reach) / tile))
    for i in range(i0, i1):
        for j in range(j0, j1):
            xa, xb, ya, yb = i * tile, (i + 1) * tile, j * tile, (j + 1) * tile
            q = np.array([[[xa, ya, 0], [xb, ya, 0], [xb, yb, 0]], [[xa, ya, 0], [xb, yb, 0], [xa, yb, 0]]], float)
            (out_a if (i + j) % 2 else out_b).append(q)
    res = [(np.concatenate(out_a), colours[0]), (np.concatenate(out_b), colours[1])]
    for rk in rocks:
        res.append((rock_tris(*rk), ROCK_C))
    return res


def rock_tris(cx, cy, h, r, n=18):
    """Height-field mesh of one rock (top faces only, a little rough)."""
    xs = np.linspace(cx - r, cx + r, n)
    ys = np.linspace(cy - r, cy + r, n)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    rng = np.random.default_rng(int(abs(cx * 7 + cy * 13 + h)) % 10000)
    Z = bump(X, Y, cx, cy, h, r)
    Z = np.where(Z > 0.3, Z + rng.normal(0, 0.6, Z.shape) * (Z / max(h, 1)), Z) + 0.25
    t = []
    for i in range(n - 1):
        for j in range(n - 1):
            p00 = (X[i, j], Y[i, j], Z[i, j])
            p10 = (X[i + 1, j], Y[i + 1, j], Z[i + 1, j])
            p11 = (X[i + 1, j + 1], Y[i + 1, j + 1], Z[i + 1, j + 1])
            p01 = (X[i, j + 1], Y[i, j + 1], Z[i, j + 1])
            t.append([p00, p10, p11])
            t.append([p00, p11, p01])
    return np.array(t, float)

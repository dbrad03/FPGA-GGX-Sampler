#!/usr/bin/env python3
"""A small path tracer for one ball at three roughnesses, and the sampling scenes.py draws from.

    python docs/diagrams/toy.py        writes img/ball_*.png

The sampling is the hardware's (Heitz's visible normals), in floating point. The pictures
of the robot come from the real renderer: see photos.py.
"""
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

W, H = 320, 180
OUT = Path(__file__).parent / "img"
C = np.array

def unit(v): return v / np.linalg.norm(v, axis=-1, keepdims=True)


def basis(n):
    s = np.where(n[:, 2] >= 0, 1., -1.); a = -1 / (s + n[:, 2]); b = n[:, 0] * n[:, 1] * a
    return np.stack([1 + s * n[:, 0]**2 * a, s * b, -s * n[:, 0]], 1), np.stack([b, s + n[:, 1]**2 * a, -n[:, 1]], 1)


def vndf(v, a, u1, u2):
    """A visible normal of GGX. v: to the viewer, in the surface's frame. Also what it does on the way."""
    a = np.broadcast_to(a, u1.shape)[:, None]
    vh = unit(np.concatenate([v[:, :2] * a, v[:, 2:]], 1))
    flat = np.maximum(1e-12, vh[:, 0]**2 + vh[:, 1]**2)
    t1 = np.where((flat > 1e-9)[:, None], np.stack([-vh[:, 1], vh[:, 0], 0 * flat], 1) / np.sqrt(flat)[:, None], C([[1., 0, 0]]))
    t2 = np.cross(vh, t1)
    r, p = np.sqrt(u1), 2 * np.pi * u2
    x, y = r * np.cos(p), r * np.sin(p)
    s = .5 * (1 + vh[:, 2])
    y2 = (1 - s) * np.sqrt(np.maximum(0, 1 - x * x)) + s * y
    z = np.sqrt(np.maximum(0, 1 - x * x - y2 * y2))
    h = x[:, None] * t1 + y2[:, None] * t2 + z[:, None] * vh
    return unit(np.concatenate([h[:, :2] * a, np.maximum(1e-6, h[:, 2:])], 1)), dict(disc=(x, y), squeezed=(x, y2), lifted=h)


def sky(d):
    t = np.clip(d[:, 1:2], 0, 1)
    c = C([.030, .022, .075]) * (1 - t) + C([.006, .010, .030]) * t + C([.30, .035, .16]) * np.exp(-24 * np.abs(d[:, 1:2]))
    for to, size, light in (((-.6, .62, .5), .93, (7, 7.6, 9)), ((.85, .35, .1), .955, (9, 3.4, 1.4)), ((.42, .24, -.87), .988, (.35, 1.5, 2.2))):
        c = c + C(light) * np.clip((d @ unit(C(to)) - size) / (1 - size) * 2.5, 0, 1)[:, None]
    return c


def nearest(o, d, balls):
    best, who = np.full(len(o), 1e9), np.full(len(o), -2)
    down = d[:, 1] < -1e-6
    t = np.where(down, -o[:, 1] / np.where(down, d[:, 1], 1), 1e9)
    ok = (t > 1e-3) & (t < 60); best[ok], who[ok] = t[ok], -1
    for i, (c, r, *_) in enumerate(balls):
        k = o - C(c); b = (k * d).sum(1); q = b * b - (k * k).sum(1) + r * r
        t = -b - np.sqrt(np.maximum(0, q)); ok = (q > 0) & (t > 1e-3) & (t < best); best[ok], who[ok] = t[ok], i
    return best, who


def trace(o, d, rng, balls, bounces=4):
    light, thr, live = np.zeros_like(o), np.ones_like(o), np.arange(len(o))
    for k in range(bounces):
        t, who = nearest(o, d, balls)
        out = who == -2
        light[live[out]] += thr[live[out]] * sky(d[out])
        o, d, t, who, live = o[~out], d[~out], t[~out], who[~out], live[~out]
        if not len(live): break
        p = o + t[:, None] * d
        n, base, a, glow = np.tile(C([0., 1, 0]), (len(p), 1)), np.zeros_like(p), np.full(len(p), np.nan), np.zeros(len(p))
        f = who == -1
        line = (np.abs(p[:, 0] - np.round(p[:, 0])) < .018) | (np.abs(p[:, 2] - np.round(p[:, 2])) < .018)
        base[f] = np.where(line[f, None], C([.05, .75, .9]), C([.13, .14, .20])); a[f] = .16
        far = np.exp(-.0035 * t**2)
        for i, (c, r, colour, rough, g) in enumerate(balls):
            m = who == i; n[m] = (p[m] - C(c)) / r; base[m] = colour; glow[m] = g; a[m] = np.nan if rough is None else rough
        light[live] += thr[live] * base * glow[:, None]
        light[live[f]] += thr[live[f]] * (1 - far[f, None]) * sky(np.stack([d[f, 0], 0 * d[f, 0] + .02, d[f, 2]], 1)); thr[live[f]] *= far[f, None]
        X, Y = basis(n)
        v = np.stack([-(d * X).sum(1), -(d * Y).sum(1), np.maximum(1e-4, -(d * n).sum(1))], 1)
        matte = np.isnan(a)
        h, _ = vndf(np.where(matte[:, None], C([0, 0, 1.]), v), np.where(matte, 1., a), rng.random(len(p)), rng.random(len(p)))
        c = np.clip((v * h).sum(1), 0, 1)
        w = np.where(matte[:, None], h, 2 * c[:, None] * h - v)
        a2 = np.where(matte, 1, a)**2; z = np.maximum(1e-4, w[:, 2]); G = 2 * z / (z + np.sqrt(a2 + (1 - a2) * z * z))
        F = base + (1 - base) * ((1 - c)**5)[:, None]
        thr[live] *= np.where(matte[:, None], base, F * G[:, None])
        ok = w[:, 2] > 0
        o, d, live = (p + n * 1e-3)[ok], unit(w[ok, :1] * X[ok] + w[ok, 1:2] * Y[ok] + w[ok, 2:] * n[ok]), live[ok]
    return light


class Camera:
    def __init__(self, yaw=16, pitch=6, dist=7.4, at=(.25, 1.28, 0), fov=27):
        y, p = np.radians([yaw, pitch])
        away = C([np.sin(y) * np.cos(p), np.sin(p), np.cos(y) * np.cos(p)])
        self.eye, self.w = C(at) + dist * away, -away
        self.r = unit(np.cross(self.w, [0, 1., 0])); self.u = np.cross(self.r, self.w); self.k = 2 * np.tan(np.radians(fov) / 2) / H

    def rays(self, w, h, jitter=.5, scale=1):
        j, i = np.mgrid[:h, :w].reshape(2, -1)
        a = np.broadcast_to(C(jitter, float), (w * h, 2))
        x, y = (i + a[:, 0] - w / 2) * scale, (h / 2 - j - a[:, 1]) * scale
        return np.tile(self.eye, (w * h, 1)), unit(self.w + self.k * (x[:, None] * self.r + y[:, None] * self.u))


def shoot(cam, paths, rng, w, h, scale, balls):
    s = np.zeros((w * h, 3))
    for _ in range(paths): s += np.minimum(12, trace(*cam.rays(w, h, rng.random((w * h, 2)), scale), rng, balls))
    return (s / paths).reshape(h, w, 3)


def tone(x):
    x = 1.15 * x
    return np.clip(x * (2.51 * x + .03) / (x * (2.43 * x + .59) + .14), 0, 1)**(1 / 2.2)


def png(name, picture):
    a = (np.clip(picture, 0, 1) * 255 + .5).astype(np.uint8); h, w, n = a.shape
    chunk = lambda k, d: struct.pack(">I", len(d)) + k + d + struct.pack(">I", zlib.crc32(k + d))
    raw = np.concatenate([np.full((h, 1), 1, np.uint8), np.concatenate([a[:, :1], a[:, 1:] - a[:, :-1]], 1).reshape(h, -1)], 1)
    OUT.mkdir(exist_ok=True)
    (OUT / f"{name}.png").write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, {3: 2, 4: 6}[n], 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw.tobytes(), 9)) + chunk(b"IEND", b""))
    print(name, w, h, (OUT / f"{name}.png").stat().st_size // 1000, "kB", flush=True)


def main():
    rng = np.random.default_rng(7)
    for k, a in enumerate((.04, .22, .6)):
        ball = [((0, 1., 0), 1., (.95, .80, .52), a, 0)]
        png(f"ball_{k}", tone(shoot(Camera(0, 12, 7, (0, 1., 0), 20), 160, rng, 150, 150, 1.2, ball)))


if __name__ == "__main__": main()

#!/usr/bin/env python3
"""Score a picture whose past follows the camera, put together on the PC.

    pt/preview ... --budget 13 --move DEG --history H --raw --tape --out NAME
    python pt/follow.py NAME.tape TRUTH.f32 [KEEP ...]

The viewer has the triangles, so it can tell what each pixel shows and where that was a
frame ago. It looks that place up in its own last picture and takes a mean with the new
one, the past counting for at most KEEP frames. A past that showed something else is
dropped. No KEEP: the viewer as it was, the chip's picture through the filter. RMS as
displayed, against a converged picture of the last camera: frame, robot, background.
"""
import sys

import numpy as np

from board import decode, encode

W, H = 640, 360
FRAME = np.dtype([("cam", "<f8", (4, 3)), ("light", "<f4", (H, W, 3)), ("paths", "u1", (H, W)), ("far", "<f4", (H, W)), ("part", "<i4", (H, W))])
Y, X = np.mgrid[0:H, 0:W].astype(np.float32)
KERNEL = np.array([1, 4, 6, 4, 1], np.float32) / 16


def disp(x):
    x = x * 1.3
    x = x * (2.51 * x + .03) / (x * (2.43 * x + .59) + .14)
    return np.clip(x, 0, 1) ** (1 / 2.2)


# What the chip may send, eight bits a colour, and the light that stands for; board.py has
# the logarithmic one. "screen" is the picture as shown: it clips, so means of it are wrong.
def send(x, curve):
    return np.rint(255 * (disp(x))) if curve == "screen" else encode(x)


def read(c, curve): return c / 255 if curve == "screen" else decode(c)


def show(x, curve): return x if curve == "screen" else disp(x)


def shift(a, dy, dx): return a[np.clip(np.arange(H) + dy, 0, H - 1)][:, np.clip(np.arange(W) + dx, 0, W - 1)]


def smooth(x, apart):
    """view.html's filter; `apart` may differ from pixel to pixel."""
    apart = np.broadcast_to(np.asarray(apart, np.float32), (H, W))
    for stride, k in (1, 1.), (2, .7):
        t = np.array([1, 2, 1], np.float32) / 4
        guide = sum(t[i + 1] * t[j + 1] * shift(x, i, j) for i in (-1, 0, 1) for j in (-1, 0, 1))
        num, den = 0, 0
        for i in range(-2, 3):
            for j in range(-2, 3):
                w = KERNEL[i + 2] * KERNEL[j + 2] * np.exp(-((shift(guide, i * stride, j * stride) - guide) ** 2).sum(-1) / (2 * (apart * k) ** 2))
                num, den = num + shift(x, i * stride, j * stride) * w[..., None], den + w
        x = num / den[..., None]
    return x


class Follow:
    """view.html's MOVE, COUNT and BLEND. `past` is the last picture as this camera sees it,
    `own` how many paths the chip's stands for: while the camera stands, all since it stopped."""
    def __init__(self, keep=4, curve="log"):
        self.keep, self.curve, self.old = keep, curve, None

    def moved(self, f):
        old, mean, count, _ = self.old
        eye, w, r, u = f["cam"].astype(np.float32)
        d = w + r * (X + .5 - W / 2)[..., None] + u * (H / 2 - Y - .5)[..., None]
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
        sky = f["part"] == -2
        e, w, r, u = old["cam"].astype(np.float32)
        v = np.where(sky[..., None], d, eye + d * f["far"][..., None] - e)
        z = v @ w
        z = np.where(z > 1e-3, z, np.inf)
        x, y, away = v @ r / (r @ r) / z + W / 2 - .5, H / 2 - .5 - v @ u / (u @ u) / z, np.linalg.norm(v, axis=-1)
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        past, n, all_ = np.zeros((H, W, 3), np.float32), np.zeros((H, W), np.float32), np.zeros((H, W), np.float32)
        for dy in 0, 1:
            for dx in 0, 1:
                q, p = i + dx, j + dy
                k = (1 - abs(x - q)) * (1 - abs(y - p)) * ((q >= 0) & (q < W) & (p >= 0) & (p < H))
                q, p = np.clip(q, 0, W - 1), np.clip(p, 0, H - 1)
                k = k * (old["part"][p, q] == f["part"]) * (sky | (abs(old["far"][p, q] - away) < .05 * away))
                past += mean[p, q] * k[..., None]; n += count[p, q] * k; all_ += k
        known = all_ > .01
        safe = np.where(known, all_, 1)
        return np.where(known[..., None], past / safe[..., None], 0), np.where(known, np.minimum(n / safe, self.keep), 0)

    def add(self, f):
        code = send(f["light"], self.curve)
        new, each = read(code, self.curve).astype(np.float32), f["paths"].mean()
        again = self.old is not None and (f["cam"] == self.old[0]["cam"]).all()
        if self.old is None: self.past, self.n = np.zeros_like(new), np.zeros((H, W), np.float32)
        elif not again: self.past, self.n = self.moved(f)
        self.settled = each + (self.settled if again and self.stood else 0)
        if not again: self.own = np.zeros((H, W), np.float32)
        elif not self.stood: self.past, self.n, self.own = self.old[1], np.minimum(self.old[2], self.keep), np.zeros((H, W), np.float32)
        self.stood = again
        # A pixel that got no path sends what it did. One that got some may too, late on: the
        # count then falls behind, and does no harm, for the past is long outweighed.
        fresh = (code != self.old[3]).any(-1) if self.old else np.ones((H, W), bool)
        self.own = np.where(fresh, self.own + max(1, each), np.where((self.own == 0) & (self.n == 0), .25, self.own)).astype(np.float32)
        n = self.n + self.own
        mean = (self.past * self.n[..., None] + new * self.own[..., None]) / n[..., None]
        self.old = f, mean, n, code
        return show(mean, self.curve), n

    def apart(self):
        """How different two colours may be and still be averaged; it goes faster than the noise, to keep detail."""
        n = self.old[2]
        return np.minimum(np.minimum(.2, .55 / np.sqrt(n)), 4 / np.maximum(n, self.settled))


def rms(x, truth, part):
    e = ((x - truth) ** 2).mean(-1)
    return " ".join(f"{np.sqrt(e[m].mean()):.4f}" for m in (part > -9, part >= 0, part < 0))


if __name__ == "__main__":
    tape, truth = np.memmap(sys.argv[1], FRAME), disp(np.fromfile(sys.argv[2], "<f4").reshape(H, W, 3))
    last = tape[-1]; part = last["part"]; raw = send(last["light"], "screen").astype(np.float32) / 255
    print("the chip's picture", rms(raw, truth, part), "| filtered", rms(smooth(raw, .2), truth, part))
    for keep in map(float, sys.argv[3:]):
        for curve in ("log",):
            f = Follow(keep, curve)
            for t in tape: mean, _ = f.add(t)
            print(f"keep {keep:g}, {curve}:", rms(mean, truth, part), "| filtered", rms(smooth(mean, f.apart()), truth, part), flush=True)

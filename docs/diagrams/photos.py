#!/usr/bin/env python3
"""The photographs of Seven in the diagrams, from the live demo's own renderer and viewer code.

    make -C pt && python docs/diagrams/photos.py       writes img/seven*.png and the rest, img/outline.json

pt/preview draws with the hardware's integers. The past that follows the camera is pt/follow.py's,
which is what the viewer does. Nothing here is painted.
"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PT = HERE.parent.parent / "pt"
sys.path.insert(0, str(PT))
from follow import FRAME, Follow, disp, send, smooth  # noqa: E402
from toy import png  # noqa: E402

SCENE, WEIGHTS = PT / "assets/seven_face.pts", PT / "assets/seven_face.weights"
FLOOR, SKY = -1, -2


def preview(out, w=640, h=360, **options):
    words = [str(x) for k, v in options.items() for x in ([f"--{k}"] if v is True else [f"--{k}", v])]
    subprocess.run([PT / "preview", "--scene", SCENE, "--raw", "--width", str(w), "--height", str(h), "--out", out, *words], check=True, capture_output=True)


def light(f, w=640, h=360): return np.fromfile(f, "<f4").reshape(h, w, 3)


def half(x): return (x[::2, ::2] + x[1::2, ::2] + x[::2, 1::2] + x[1::2, 1::2]) / 4


def sky(d):
    """sky_fn of preview.cpp."""
    y = np.maximum(0, d[..., 1:2])
    a = np.array([.055, .075, .13]) * (1 - y) + np.array([.010, .016, .040]) * y
    a = a + np.array([1, .36, .10]) * .55 * np.exp(-90 * y * y) * np.maximum(0, .25 - .75 * d[..., 2:3])
    for c, su, sw, colour in (((.55, .85, .60), .85, .30, (2.6, 2.8, 3.1)), ((-.95, .35, .15), .22, .8, (.6, 1.7, 3.))):
        c = np.array(c) / np.linalg.norm(c); u = np.cross(c, [0, 1, 0]); u /= np.linalg.norm(u); k = d @ c
        inside = lambda x, s: (lambda t: t * t * (3 - 2 * t))(np.clip(.5 + (s - abs(x / np.where(k > 0, k, 1))) / .3, 0, 1))
        a = a + (np.array(colour) * (inside(d @ u, su) * inside(d @ np.cross(u, c), sw) * (k > 0))[..., None])
    return a


def outline(mask, apart=2.2):
    """The biggest shape's edge, walked round and thinned to few points (Douglas and Peucker)."""
    edges = {}
    m = np.pad(mask, 1)
    for y, x in np.argwhere(m):                              # each cell's four sides that face outside, clockwise
        for (dy, dx), a, b in (((-1, 0), (x, y), (x + 1, y)), ((0, 1), (x + 1, y), (x + 1, y + 1)), ((1, 0), (x + 1, y + 1), (x, y + 1)), ((0, -1), (x, y + 1), (x, y))):
            if not m[y + dy, x + dx]: edges.setdefault((int(a[0]), int(a[1])), []).append((int(b[0]), int(b[1])))
    rings = []
    while edges:
        ring = [next(iter(edges))]
        while ring[-1] in edges:
            to = edges[ring[-1]].pop()
            if not edges[ring[-1]]: del edges[ring[-1]]
            ring.append(to)
        rings.append(ring)
    p = np.array(max(rings, key=len), float)
    def thin(a, b):
        if b - a < 2: return []
        d = p[b] - p[a]; q = p[a + 1:b] - p[a]; n = np.linalg.norm(d)
        far = abs(q[:, 0] * d[1] - q[:, 1] * d[0]) / n if n else np.linalg.norm(q, axis=1)
        k = int(far.argmax())
        return thin(a, a + 1 + k) + [a + 1 + k] + thin(a + 1 + k, b) if far[k] > apart else []
    return p[[0] + thin(0, len(p) - 1) + [len(p) - 1]] - 1


def main():
    with tempfile.TemporaryDirectory() as tmp:
        t = lambda name: f"{tmp}/{name}"
        preview(t("a"), spp="1,4,20,600")
        for n in 1, 4, 20: png(f"seven_{n}", disp(light(t(f"a_{n}.f32")))[::2, ::2])         # every other pixel: a mean would hide the noise
        png("seven", half(disp(light(t("a_600.f32")))))
        part = np.fromfile(t("a_600.part"), "<i4").reshape(360, 640)

        # who gets paths, by the weights the demo uses
        told = {k: float(v) for k, v in (line.split() for line in open(WEIGHTS) if line.strip() and line[0] != "#")}
        w = np.vectorize(lambda p: told.get({FLOOR: "floor", SKY: "sky"}.get(p, str(p)), told["*"]))(part)[::2, ::2, None] / 8
        png("weights", w * np.array([1., .62, .08]) + (1 - w) * np.array([.03, .05, .16]))

        # Seven alone, cut out along what the camera hits
        preview(t("c"), 1280, 720, spp="400", dist="6", pitch="3", yaw="18")
        x, on = disp(light(t("c_400.f32"), 1280, 720)), np.fromfile(t("c_400.part"), "<i4").reshape(720, 1280) >= 0
        a = half(on[..., None] * 1.); c = half(x * on[..., None]) / np.maximum(a, .25)
        ys, xs = np.where(a[..., 0] > 0); box = slice(ys.min(), ys.max() + 1), slice(xs.min(), xs.max() + 1)
        c, a = c[box], a[box]
        png("cutout", np.concatenate([c, a], 2))
        json.dump(dict(size=[a.shape[1], a.shape[0]], points=outline(a[..., 0] > .5).tolist()), open(HERE / "img/outline.json", "w"))

        # a turning camera: the past, moved to where it is now, and mixed with the new
        preview(t("m"), spp="10", budget="13", move="7", history="1", allocate="weights", weights=WEIGHTS, tape=True)
        f = Follow()
        tape = np.memmap(t("m.tape"), FRAME, "r")
        for one in tape[:-1]: past, _ = f.add(one)
        moved, n = f.moved(tape[-1]); mixed, _ = f.add(tape[-1])
        png("past", past[::2, ::2]); png("moved", np.concatenate([disp(moved), (n > 0)[..., None] * 1.], 2)[::2, ::2])
        png("fresh", disp(tape[-1]["light"])[::2, ::2]); png("mixed", half(smooth(mixed, f.apart())))

        # what goes over the wire while the camera stands still
        preview(t("s"), spp="6", budget="13", history="4080", allocate="weights", weights=WEIGHTS, tape=True)
        old, new = np.memmap(t("s.tape"), FRAME, "r")[-2:]
        differs = (send(old["light"], "log") != send(new["light"], "log")).any(-1)
        print(f"{differs.mean():.0%} of the pixels changed")
        png("sent", disp(old["light"])[::2, ::2]); png("changed", np.concatenate([disp(new["light"]), differs[..., None] * 1.], 2)[::2, ::2]); png("now", disp(new["light"])[::2, ::2])

    # the sky as the chip keeps it, every direction folded into a square, and as one sees it
    v, u = (np.mgrid[:128, :128] + .5) / 64 - 1
    y = 1 - abs(u) - abs(v); d = np.stack([np.where(y < 0, (1 - abs(v)) * np.sign(u), u), y, np.where(y < 0, (1 - abs(u)) * np.sign(v), v)], 2)
    png("skymap", disp(sky(d / np.linalg.norm(d, axis=2, keepdims=True))))
    j, i = np.mgrid[:90, :160]; turn, up = (i / 159 - .5) * 2 * np.pi + np.pi, (.42 - j / 89 * .5) * np.pi        # all the way round
    png("skyview", disp(sky(np.stack([np.sin(turn) * np.cos(up), np.sin(up), np.cos(turn) * np.cos(up)], 2))))


if __name__ == "__main__": main()

#!/usr/bin/env python3
"""Seven's face, cut into the head instead of painted on it.

    python pt/face.py pt/assets/seven_5000.pts pt/assets/seven_face.pts

The model's one texture is two outlines on the front of the head, a dark visor and a
light slit in it, laid on flat from the front: u = 3.2552 x + .5, v = 6.0990 - 3.2552 y.
So no texture is needed on the chip. Triangles on an outline are split along it, and each
side gets a material of its own. The surface and its normals stay as they were.
"""
import struct
import sys
from pathlib import Path

import numpy as np

SCALE, U0, V0 = 3.25520833, .5, 6.09895590
#          name, centre and half size in the texture (1,024 wide), roundness, corners, base, emit
OUTLINES = [("visor", (512, 546), (367, 188), 2.0, 28, (.0018, .0024, .0030), (0, 0, 0)),
            ("slit", (512, 546), (264.5, 21), 2.4, 20, (0, 0, 0), (.67, .86, .98))]
HEAD = "seven_open_head"
NEAR = 6e-4      # a corner this close to an outline counts as on it, or the pieces get too thin to hit
TRI = np.dtype([("p", "<f4", (3, 3)), ("n", "<f4", (3, 3)), ("m", "<u4")])


def outline(center, half, power, corners):
    """A convex polygon in the model's x and y, anticlockwise."""
    a = np.arange(corners) * 2 * np.pi / corners
    c, s = np.cos(a), np.sin(a)
    u = (center[0] + half[0] * np.sign(c) * np.abs(c) ** (2 / power)) / 1024
    v = (center[1] - half[1] * np.sign(s) * np.abs(s) ** (2 / power)) / 1024
    return np.stack([(u - U0) / SCALE, (V0 - v) / SCALE], 1)


def split(poly, a, b):
    """A polygon of (position, normal) rows, cut by the upright plane through a and b: left, right."""
    side = (b[0] - a[0]) * (poly[:, 1] - a[1]) - (b[1] - a[1]) * (poly[:, 0] - a[0])
    side /= np.hypot(*(b - a))
    side = np.where(np.abs(side) < NEAR, 0, side)
    left, right = [], []
    for i in range(len(poly)):
        p, q, s, t = poly[i], poly[(i + 1) % len(poly)], side[i], side[(i + 1) % len(poly)]
        if s >= 0: left.append(p)
        if s <= 0: right.append(p)
        if s * t < 0:
            # From the same end whichever triangle asks, so that neighbours agree
            if tuple(p[:3]) > tuple(q[:3]): p, q, s, t = q, p, t, s
            m = p + (q - p) * (s / (s - t))
            left.append(m)
            right.append(m)
    return tuple(np.array(x) if len(x) >= 3 and max(abs(side)) > 0 else None for x in (left, right))


def cut(poly, line):
    """Inside the outline, and the pieces outside. A polygon it does not touch comes back whole."""
    inside, outside = poly, []
    for a, b in zip(line, np.roll(line, -1, 0)):
        inside, right = split(inside, a, b)
        if right is not None: outside.append(right)
        if inside is None: return None, [poly]
    return inside, outside


def fan(poly):
    """Triangles of a convex polygon, slivers left to the last."""
    poly = list(poly)
    while len(poly) > 3:
        def thin(i):
            a, b, c = (poly[(i + k) % len(poly)][:3] for k in (-1, 0, 1))
            e = max(np.sum((a - b) ** 2), np.sum((b - c) ** 2), np.sum((c - a) ** 2))
            return np.linalg.norm(np.cross(b - a, c - a)) / e
        i = max(range(len(poly)), key=thin)
        yield poly[i - 1], poly[i], poly[(i + 1) % len(poly)]
        del poly[i]
    yield tuple(poly)


def main(src, dst):
    data = Path(src).read_bytes()
    ntri, nmat = struct.unpack("<II", data[4:12])
    mats = np.frombuffer(data, "<f4", nmat * 8, 12).reshape(-1, 8)
    tris = np.frombuffer(data, TRI, ntri, 12 + nmat * 32)
    names = [line.split()[1] for line in open(src + ".parts.txt")]
    head = names.index(HEAD)
    out, faces, area = [], [], np.zeros(len(OUTLINES) + 1)
    lines = [outline(*o[1:5]) for o in OUTLINES]
    for t in tris:
        if t["m"] != head or t["p"][:, 2].min() <= 0:
            out.append(t)
            continue
        pieces, done = [np.concatenate([t["p"], t["n"]], 1).astype(float)], []
        for k, line in enumerate(lines):
            new = []
            for poly in pieces:
                inside, outside = cut(poly, line)
                done += [(o, head if k == 0 else nmat + k - 1) for o in outside]
                if inside is not None: new.append(inside)
            pieces = new
        done += [(poly, nmat + len(lines) - 1) for poly in pieces]
        if len(done) == 1 and done[0][1] == head:
            out.append(t)
            continue
        for poly, m in done:
            for tri in fan(poly):
                r = np.zeros((), TRI)
                r["p"], n = [v[:3] for v in tri], np.array([v[3:] for v in tri])
                r["n"], r["m"] = n / np.linalg.norm(n, axis=1, keepdims=True), m
                e = r["p"].astype(float)
                size = np.linalg.norm(np.cross(e[1] - e[0], e[2] - e[0])) / 2
                area[max(0, m - nmat + 1)] += size
                if size > 1e-10: faces.append(r)
    rows = np.array(out + faces, TRI)
    alpha, metal = mats[head][3:5]
    new = np.array([[*base, alpha, metal, *emit] for *_, base, emit in OUTLINES], "<f4")
    Path(dst).write_bytes(b"PTS1" + struct.pack("<II", len(rows), nmat + len(new)) + mats.tobytes() + new.tobytes() + rows.tobytes())
    Path(dst + ".parts.txt").write_text("".join(f"{i} {n}\n" for i, n in enumerate(names + [f"{o[0]}_on_head" for o in OUTLINES])))
    print(f"{ntri} -> {len(rows)} triangles, materials {nmat} and {nmat + 1} added")


if __name__ == "__main__":
    if len(sys.argv) != 3: raise SystemExit(__doc__)
    main(*sys.argv[1:])

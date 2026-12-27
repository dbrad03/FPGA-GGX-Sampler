#!/usr/bin/env python3
"""A synthetic scene that is hard on the traversal unit: overlapping random triangles,
so stacks run deep, and exact copies, so distances tie.

    python pt/soup.py pt/out/soup.pts [--tris 3000] [--seed 1]
"""
import argparse, struct
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("--tris", type=int, default=3000); ap.add_argument("--seed", type=int, default=1)
a = ap.parse_args()
rng = np.random.default_rng(a.seed)
tris = []
while len(tris) < a.tris:
    size = rng.choice([.02, .05, .08])
    t = rng.uniform(0, 1, 3) + rng.uniform(-size, size, (3, 3))
    if rng.random() < .3:
        t[:, rng.integers(3)] = rng.integers(0, 9) / 8        # lies in a plane shared with others
    n = np.cross(t[1] - t[0], t[2] - t[0])
    if np.linalg.norm(n) > 1e-4:
        tris += [(t, n / np.linalg.norm(n))] * int(rng.choice([1, 1, 2, 3]))
order = rng.permutation(len(tris))[:a.tris]
with open(a.out, "wb") as f:
    f.write(b"PTS1" + struct.pack("<II", len(order), 1) + struct.pack("<8f", .6, .6, .6, .3, 0, 0, 0, 0))
    for i in order:
        t, n = tris[i]
        f.write(struct.pack("<18fI", *t.ravel(), *np.tile(n, 3), 0))

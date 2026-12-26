#!/usr/bin/env python3
"""Python twin of pt/tri.hpp, and the beat layouts of the two blocks it describes.

    python sim/tri_model.py --check [VECTORS]

compares it with the vectors the C++ wrote (`preview --check 6000 --vectors ...`).
"""
import sys
from pathlib import Path

VECTORS = Path(__file__).resolve().parent.parent / "pt" / "out" / "tri_vectors.txt"
X_W, MAG_W, T_FRAC, T_INT, UV_W, TAG_W = 18, 42, 22, 3, 12, 16
T_W = T_INT + T_FRAC


def sums(o, d, v0, e1, e2):
    """det (made positive), tn, u, v and the two edge tolerances."""
    s = [a - b for a, b in zip(o, v0)]
    cross = lambda a, b: [(a[(i+1) % 3] * b[(i+2) % 3] - a[(i+2) % 3] * b[(i+1) % 3] + 256) >> 9 for i in range(3)]
    dot = lambda a, b: sum(x * y for x, y in zip(a, b))
    p, q = cross(d, e2), cross(s, e1)
    assert all(-1 << 17 <= x < 1 << 17 for x in s) and all(-1 << 24 <= x < 1 << 24 for x in p + q), "operand too wide"
    det, u, v, tn = dot(e1, p), dot(s, p), dot(d, q), dot(e2, q)
    assert all(abs(x) < 1 << MAG_W for x in (det, u, v, tn, u + v)), "sum too wide"
    if det < 0:
        det, u, v, tn = -det, -u, -v, -tn
    eu, ev = sum(map(abs, s)) // 2, sum(map(abs, d)) // 2
    return det, tn, u, v, eu, ev


def edges(*case):
    """(hit, det, tn, u, v); hdl/axis_bvh_tri.sv."""
    det, tn, u, v, eu, ev = sums(*case)
    if det == 0 or u < -eu or v < -ev or u + v > det + eu + ev or tn <= 0:
        return (0, 0, 0, 0, 0)
    return (1, det, tn, max(u, 0), max(v, 0))


def divide(hit, det, tn, u, v):
    """(hit, t, u, v); hdl/axis_bvh_tri_div.sv."""
    if not hit or tn >> T_INT >= det:
        return (0, 0, 0, 0)
    return (1, (tn << T_FRAC) // det, *((1 << UV_W) if x >= det else (x << UV_W) // det for x in (u, v)))


def pack(fields):
    """[(value, width), ...], first in the low bits."""
    out = at = 0
    for x, w in fields:
        out |= (x & ((1 << w) - 1)) << at
        at += w
    return out


def unpack(x, widths):
    out = []
    for w in widths:
        out.append(x & ((1 << w) - 1))
        x >>= w
    return out


def pack_test(case, tag):
    return pack([(x, X_W) for v in case for x in v] + [(tag, TAG_W)])


def pack_edges(e, tag):
    hit, det, tn, u, v = e
    return pack([(det, MAG_W), (tn, MAG_W), (u, MAG_W), (v, MAG_W), (hit, 1), (tag, TAG_W)])


def unpack_edges(x):
    det, tn, u, v, hit, tag = unpack(x, [MAG_W] * 4 + [1, TAG_W])
    return tag, (hit, det, tn, u, v) if hit else (0, 0, 0, 0, 0)


def unpack_hit(x):
    t, u, v, hit, tag = unpack(x, [T_W, UV_W + 1, UV_W + 1, 1, TAG_W])
    return tag, (hit, t, u, v) if hit else (0, 0, 0, 0)


def read_vectors(path=VECTORS):
    if not Path(path).exists():
        raise SystemExit(f"missing {path}; write it with: pt/preview --scene S --check 6000 --vectors {path}")
    for line in open(path):
        f = list(map(int, line.split()))
        yield [f[i:i+3] for i in range(0, 15, 3)], tuple(f[15:20]), tuple(f[20:24])


if __name__ == "__main__":
    n = 0
    for case, e, h in read_vectors(*sys.argv[2:3]):
        assert edges(*case) == e and divide(*e) == h, (case, e, h, edges(*case), divide(*e))
        n += 1
    print(f"tri_model agrees with pt/tri.hpp on {n} tests")

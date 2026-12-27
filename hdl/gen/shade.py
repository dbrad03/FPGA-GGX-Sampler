#!/usr/bin/env python3
"""The shading blocks, from pt/shade_q.hpp, for hdl/gen/pipe.py to pipeline.

    python hdl/gen/shade.py            write hdl/pt_{camera,miss,hit,aim,bounce,blend}.sv and
                                       hdl/pt_ports_pkg.sv
    python hdl/gen/shade.py --check    fail if they are out of date

A frame of the default view asks about 368,000 times for miss, 47,000 for hit and
188,000 for aim and bounce, and once a pixel for camera. The intervals put each under 12 ms at 166.667 MHz, hit with
room for a view the robot fills.
"""
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent))
from pipe import Block, structs                                                          # noqa: E402

U, ONE = 17, 1 << 17
UNIT = (1 - ONE, ONE - 1)
POS = (-(1 << 23), (1 << 23) - 1)
THR = (0, (1 << 17) - 1)
RAD = (0, (1 << 24) - 1)
OCT11 = (-(1 << 11), 1 << 11)


def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def unit(g, x): return g.clamp(x, *UNIT)


def curve(g, root, x, lo, hi):                  # recip, rsqrt: x in [2^lo, 2^(hi+1)) -> m, e
    n = g.top_bit(x, lo, hi)
    m = g.shift(x, hi - n, left=True, w=hi + 2) if lo != hi else x
    m = (m >> hi - 23 if hi > 23 else m << 23 - hi).fit(0, (1 << 24) - 1)
    if root:
        base, slope = g.curve(True, (n.bits(0, 1) << 9) + m.bits(14, 9) if lo != hi else m.bits(14, 9) + (lo & 1) * 512)
        return base - (slope * m.bits(0, 14) >> 14), (n >> 1) + 24
    base, slope = g.curve(False, m.bits(13, 10))
    return base - (slope * m.bits(0, 13) >> 13), n + 24


def normalize(g, v, lo, hi, zero=False):        # the largest component in [2^lo, 2^(hi+1)), all of lo..hi on one side of 16
    big = g.max(g.max(g.abs(v[0]), g.abs(v[1])), g.abs(v[2]))
    top = g.top_bit(big, lo, hi)
    if hi > 16:
        n = [unit(g, g.rsh(x, top - 16).fit(-ONE, ONE)) for x in v]
    else:
        n = [g.shift(x, 16 - top, left=True, w=18).fit(*UNIT) for x in v]
    m, e = curve(g, True, dot(n, n).fit(1 << 32, (3 << 34) - 1), 32, 35)
    n = [unit(g, g.rsh(m.fit(0, (1 << 24) - 1) * x, e - U).fit(-(1 << 18), (1 << 18) - 1)) for x in n]
    return g.sel(big.is0(), [0, ONE - 1, 0], n) if zero else n


def oct_decode(g, a, b, bits):
    one = 1 << bits
    x, y = (a << 1) + (1 - one), (b << 1) + (1 - one)
    ax, ay = g.abs(x), g.abs(y)
    z = (one - ax - ay).fit(-one, one)
    fx, fy = one - ay, one - ax
    out = z < 0
    return [g.sel(out, g.sel(x < 0, -fx, fx), x), g.sel(out, g.sel(y < 0, -fy, fy), y), z]


def light(g, L, thr, c):
    return [g.clamp(l + g.rsh(x * t, 15), *RAD) for l, t, x in zip(L, thr, c)]


# ----------------------------------------------------------------------------
def miss(ii=5):
    g = Block("pt_miss", ii, """A ray that met no triangle: the sky, or the floor through fog. q::miss of
        pt/shade_q.hpp, bit for bit. Without `live` the path ends and only L counts.
        alpha has 18 fractional bits.""")
    o, d = g.vec("o", *POS), g.vec("d", *UNIT)
    invd, flat, last = g.input("invd", -(1 << 24) + 1, (1 << 24) - 1), g.input("flat", 0, 1), g.input("last", 0, 1)
    thr, L = g.vec("thr", *THR), g.vec("L", *RAD)
    floor_y = g.cfg("floor_y", *POS)
    kx, cx, kz, cz = (g.cfg(n, *r) for n, r in (("kx", UNIT), ("cx", (0, 2**32 - 1)), ("kz", UNIT), ("cz", (0, 2**32 - 1))))
    guess = [g.cfg(f"floor_last{k}", *RAD) for k in range(3)]
    sky, fog, ripple, gloss = g.ram("sky", 14, 31), g.ram("fog", 10, 18), g.ram("ripple", 10, 18), g.ram("gloss", 10, 36)

    # The sky map, four texels
    up = d[1] >= 0
    dy = g.sel(up, d[1], 2621)
    ax, ay, az = g.abs(d[0]), g.abs(dy), g.abs(d[2])
    m, e = curve(g, False, (ax + ay + az).fit(2621, 2 * ONE - 1), 11, 17)
    m = m.fit(0, (1 << 24) - 1)
    x, y = (g.clamp(g.rsh(m * a, e - U).fit(0, 2 * ONE - 1), 0, ONE) for a in (ax, ay))
    back = d[2] < 0
    x, y = g.sel(back, ONE - y, x), g.sel(back, ONE - x, y)
    x, y = g.sel(d[0] < 0, -x, x), g.sel(dy < 0, -y, y)
    x, y = ((v + ONE >> 3) - 128 for v in (x, y))
    i0, j0, fx, fy = x >> 8, y >> 8, x.bits(0, 8), y.bits(0, 8)

    def texel(i, j):                            # past an edge the map continues mirrored
        off = (i < 0) | (i > 127)
        i, j = g.clamp(i, 0, 127), g.sel(off, 127 - j, j)
        off = (j < 0) | (j > 127)
        j, i = g.clamp(j, 0, 127), g.sel(off, 127 - i, i)
        w = sky((j << 7) + i)
        return [g.shift(w.bits(9 * k, 9), w.bits(27, 4), left=True, w=25) for k in range(3)]
    a, b, c, f = texel(i0, j0), texel(i0 + 1, j0), texel(i0, j0 + 1), texel(i0 + 1, j0 + 1)
    glow = []
    for k in range(3):
        p, q = a[k] + g.rsh((b[k] - a[k]) * fx, 8), c[k] + g.rsh((f[k] - c[k]) * fx, 8)
        p, q = p.fit(*RAD), q.fit(*RAD)
        glow.append((p + g.rsh((q - p) * fy, 8)).fit(*RAD))

    # How far the floor is and how much of it the fog leaves
    drop = (floor_y - o[1]).fit(-(1 << 24), (1 << 24) - 1)
    t = ((drop * (invd >> 17)) << 17) + drop * invd.bits(0, 17) >> 15
    ends = up | flat | (t >= 1 << 22)
    t = t.bits(0, 22)
    far = t.bits(13, 9)
    f0, f1 = fog(far), fog(far + 1)
    haze = (f0 + g.rsh((f1 - f0) * t.bits(0, 13), 13)).fit(0, ONE - 1)
    seen = [g.sel(ends, v, g.rsh(v * haze, U)).fit(*RAD) for v in glow]
    lit = light(g, L, thr, seen)
    left = [g.rsh((ONE - haze) * v, U).fit(*THR) for v in thr]
    more = light(g, lit, left, guess)
    g.output("live", ~(ends | last))
    g.output("L", g.sel(~ends & last, more, lit))
    g.output("thr", left)

    # The floor there
    p = [(o[k] + g.rsh(t * d[k], U)).fit(*POS) for k in (0, 2)]
    i = (p[1] * kz + cz).bits(22, 10)
    j = (p[0] * kx + cx + (ripple(i) << 14)).bits(22, 10)
    w = gloss(j)
    g.output("p", [p[0], floor_y, p[1]])
    g.output("alpha", w.bits(18, 18))
    g.output("a2", w.bits(0, 18))
    return g


def hit(ii=12):
    g = Block("pt_hit", ii, """Where a ray met a triangle: the point, both normals facing the ray, and the light
        the surface gives off. q::at_triangle and q::add_light of pt/shade_q.hpp, bit for
        bit. `c` is the material's emission, or its `last` on the last bounce.""")
    at, d = g.vec("at", *UNIT), g.vec("d", *UNIT)
    t, u, v = g.input("t", 0, (1 << 24) - 1), g.input("u", 0, 4096), g.input("v", 0, 4096)
    corner = [[g.input(f"n{k}{ab}", 0, 2047) for ab in "ab"] for k in range(3)]
    ng = [g.input(f"ng_{ab}", 0, 2047) for ab in "ab"]
    c, thr, L = g.vec("c", *RAD), g.vec("thr", *THR), g.vec("L", *RAD)

    g.output("p", [(at[k] + g.rsh(t * d[k], 22)).fit(*POS) for k in range(3)])
    n0, n1, n2 = (oct_decode(g, *x, 11) for x in corner)
    n = [(n0[k] << 12) + ((n1[k] - n0[k]) * u + (n2[k] - n0[k]) * v) for k in range(3)]
    n = [g.rsh(x, 7).fit(-(1 << 16), 1 << 16) for x in n]
    ng = oct_decode(g, *ng, 11)
    ng = g.sel(dot(ng, d) > 0, [-x for x in ng], ng)
    n = normalize(g, g.sel(dot(n, ng) < 0, [-x for x in n], n), 0, 16, zero=True)
    away = dot(n, d) > -round(.02 * 2**34)      # the interpolated normal faces away
    g.output("n", g.sel(away, normalize(g, ng, 9, 11), n))
    g.output("ng", ng)
    g.output("L", light(g, L, thr, c))
    return g


def fmix32(x):                                  # MurmurHash3's finalizer
    def times(x, c):                            # mod 2^32, three products
        lo, hi, cl, ch = x.bits(0, 16), x.bits(16, 16), c & 0xffff, c >> 16
        return (lo * cl + ((hi * cl + lo * ch).bits(0, 16) << 16)).bits(0, 32)
    x = x ^ x >> 16
    x = times(x, 0x85ebca6b)
    x = x ^ x >> 13
    x = times(x, 0xc2b2ae35)
    return x ^ x >> 16


def camera(ii=8):
    g = Block("pt_camera", ii, """A pixel and how many paths it has had to the ray for its next one. Camera::ray_q of
        pt/preview.cpp, bit for bit. The offset in the pixel is the R2 sequence. cam_w has 22
        fractional bits, cam_r and cam_u, a pixel's step along either, 26.""")
    i, j, index = g.input("i", 0, 1023), g.input("j", 0, 1023), g.input("index", 0, 0xffff)
    wide, high = g.cfg("cam_width", 0, 1023), g.cfg("cam_height", 0, 1023)
    w, r, u = ([g.cfg(f"cam_{n}{k}", *lim) for k in range(3)] for n, lim in (("w", POS), ("r", UNIT), ("u", UNIT)))

    def offset(c):                              # the top 8 bits of 2^31 + c * index, mod 2^32
        return (index * (c & 0xffff) + ((index * (c >> 16)).bits(0, 16) << 16) + (1 << 31)).bits(24, 8)
    x = (((i << 1) - wide) << 7) + offset(0xc13fa9a9)
    y = ((high - (j << 1)) << 7) - offset(0x91e10da6)
    v = [w[k] + g.rsh(r[k] * x.fit(*UNIT) + u[k] * y.fit(*UNIT), 12) for k in range(3)]
    v = [a.fit(-(1 << 23), (1 << 23) - 1) for a in v]
    g.output("d", normalize(g, v, 20, 22))
    for name, a in ("i", i), ("j", j), ("index", index): g.output(name, a)
    return g


def aim(ii=10):
    g = Block("pt_aim", ii, """The frame around a normal, the way back along the ray in it, which is what the
        Command carries, and the point the next ray starts from. q::basis, q::to_view and
        q::leave of pt/shade_q.hpp, bit for bit. Then the rest of the Command: turn_of of
        pt/preview.cpp, where key is {row, column, bounce} and `two` a surface with both lobes.""")
    p, n, ng, d = g.vec("p", *POS), g.vec("n", *UNIT), g.vec("ng", *OCT11), g.vec("d", *UNIT)
    key, index, two = g.input("key", 0, (1 << 23) - 1), g.input("index", 0, 0xffff), g.input("two", 0, 1)
    lift = g.cfg("lift", 0, ONE - 1)
    down = n[2] < 0
    m, e = curve(g, False, (g.abs(n[2]) + ONE).fit(ONE, 2 * ONE - 1), 17, 17)
    m = m.fit(0, (1 << 24) - 1)
    xr, yr = (unit(g, g.rsh(m * v, e - U).fit(-ONE, ONE)) for v in n[:2])
    xx, xy, yy = (g.rsh(a * b, U).fit(-ONE, ONE) for a, b in ((n[0], xr), (n[0], yr), (n[1], yr)))
    X = [unit(g, ONE - xx), -xy, g.sel(down, n[0], -n[0])]
    Y = [g.sel(down, xy, -xy), unit(g, g.sel(down, yy - ONE, ONE - yy)), -n[1]]
    X, Y = ([v.fit(*UNIT) for v in A] for A in (X, Y))
    g.output("x", X)
    g.output("y", Y)
    g.output("wo", [unit(g, -g.rsh(dot(d, A), U)) for A in (X, Y, n)])
    g.output("o", [(p[k] + g.rsh(ng[k] * lift, 11)).fit(*POS) for k in range(3)])
    h = fmix32(key)
    matte = two & (index.bits(0, 1) ^ h.bits(0, 1))
    g.output("seed", h ^ (matte << 31))
    g.output("start", g.sel(two, index >> 1, index))
    g.output("matte", matte)
    return g


def bounce(ii=10):
    g = Block("pt_bounce", ii, """The Lane's Sample to the next direction and what the surface takes from the path.
        q::bounce of pt/shade_q.hpp, bit for bit. Without `live` the path ends here.""")
    w = [g.input(f"w{k}", 0, 0xffff) for k in range(2)]
    X, Y, n, ng = g.vec("x", *UNIT), g.vec("y", *UNIT), g.vec("n", *UNIT), g.vec("ng", *OCT11)
    wo, thr, base, f0 = g.vec("wo", *UNIT), g.vec("thr", *THR), g.vec("base", 0, ONE - 1), g.vec("f0", 0, ONE - 1)
    a2, two, matte = g.input("a2", 0, ONE - 1), g.input("two", 0, 1), g.input("matte", 0, 1)

    h = normalize(g, oct_decode(g, *w, 16), 14, 16)
    c = g.clamp(g.rsh(dot(wo, h), U), 0, ONE - 1)
    wi = [unit(g, g.rsh(h[k] * c, U - 1) - wo[k]) for k in range(3)]
    over = wi[2] > 0

    # Schlick, and Smith's G2 / G1 = 2z / (z + sqrt(a2 + (1 - a2) z^2))
    k1 = g.clamp(ONE - c, 0, ONE - 1)
    k2 = g.rsh(k1 * k1, U)
    k5 = g.rsh(g.rsh(k2 * k2, U).fit(0, ONE - 1) * k1, U).fit(0, ONE - 1)
    z = wi[2].bits(0, 17)
    s = ((a2 << U) + (ONE - a2) * g.rsh(z * z, U).fit(0, ONE - 1)).fit(1 << 17, (1 << 34))
    m, e = curve(g, True, s, 17, 34)
    root = g.rsh((s >> 11) * m.bits(7, 17), e - 18).fit(0, 2 * ONE - 1)
    m, e = curve(g, False, z + root, 8, 18)
    G = g.clamp(g.rsh(m.fit(0, (1 << 24) - 1) * z, e - 1 - U).fit(0, 2 * ONE - 1), 0, ONE)
    F = [unit(g, f + g.rsh((ONE - f) * k5, U)) for f in f0]
    keep = [g.sel(matte, b, g.rsh(G * f, U).fit(0, ONE - 1)) for b, f in zip(base, F)]
    twice = two | matte
    P = [k * t for k, t in zip(keep, thr)]
    g.output("thr", [g.clamp(g.rsh(g.sel(twice, q << 1, q), U), *THR) for q in P])

    way = g.sel(matte, h, wi)
    out = [unit(g, g.rsh(X[k] * way[0] + Y[k] * way[1] + n[k] * way[2], U)) for k in range(3)]
    g.output("d", out)
    g.output("live", (over | matte) & (dot(out, ng) > 0))
    return g


def blend(ii=8):
    g = Block("pt_blend", ii, """What a pixel keeps after a frame, and its colour on the screen. q::blend and
        q::tone_cell of pt/shade_q.hpp, bit for bit. The mean has 24 fractional bits; `got` is
        the sum of `paths` new ones, 20.""")
    mean, got = g.vec("mean", 0, (1 << 28) - 1), g.vec("got", 0, (15 * 12 << 20))
    n, paths = g.input("n", 0, 4095), g.input("paths", 0, 15)
    history = g.cfg("history", 0, 4080)
    tone = g.ram("tone", 10, 8)

    n = g.sel(n > history, history, n) + paths
    n = n.fit(0, 4095)
    m, e = curve(g, False, g.sel(n.is0(), 1, n).fit(1, 4095), 0, 11)
    rate = m.bits(7, 17)
    out = []
    for k in range(3):
        off = (got[k] << 4) - (((mean[k] >> 14) * paths << 14) + mean[k].bits(0, 14) * paths)
        off = off.fit(-(1 << 32) + 256, (1 << 32) - 256)
        out.append(g.clamp(mean[k] + g.rsh(g.rsh(off, 8) * rate, e - 15), 0, (1 << 28) - 1))
    g.output("mean", out)
    g.output("n", n)
    color = []
    for v in out:
        t = g.top_bit(v, 12, 27)
        cell = g.shift(v, g.sel(t < 13, 13, t) - 6).bits(0, 6)
        color.append(tone(((t - 12) << 6) + cell))
    g.output("rgb", color)
    return g


BLOCKS = {b.__name__: b for b in (camera, miss, hit, aim, bounce, blend)}


def package(blocks):
    return "\n".join(["// Written by hdl/gen/shade.py: the port words of the blocks, without their tags.",
                      "// Every field is signed, so one that cannot be negative has a zero on top.",
                      "package pt_ports_pkg;", ""] + [x for g in blocks for x in structs(g)] + ["endpackage", ""])


if __name__ == "__main__":
    hdl, stale = Path(__file__).resolve().parent.parent, []
    blocks = [make() for make in BLOCKS.values()]
    files = {f"{g.name}.sv": g.emit() for g in blocks}
    files["pt_ports_pkg.sv"] = package(blocks)
    for name, text in files.items():
        f = hdl / name
        if "--check" in sys.argv:
            stale += [name] * (not f.exists() or f.read_text() != text)
        else:
            f.write_text(text)
    if stale:
        raise SystemExit("out of date: " + ", ".join(stale))
    if "--check" not in sys.argv:
        for g in blocks: print(f"{g.name}: every {g.ii} clocks, latency {g.end + 1}, units {g.units}, {g.held_bits} bits held")

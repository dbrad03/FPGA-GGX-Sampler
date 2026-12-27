#!/usr/bin/env python3
"""pt_core against pt/preview: every path of a window of the 640 x 360 picture, to the bit.

    python sim/test_pt_core.py [--scene S] [--window X Y W H | --full] [--index N] [--stall PERCENT] [--yaw DEG] [--out DIR]

The model computes the Lane's Samples in double precision and the RTL does not, so the
simulation goes first and the model is given the words its Lane said (--words). The
Lane itself is checked against that formula elsewhere (test_ggx_control.py). Verilator,
because a frame is millions of cycles.
"""
import argparse
import math
import subprocess
import sys
from pathlib import Path

proj = Path(__file__).resolve().parent.parent
sys.path.append(str(proj / "sim"))
from sources import sources_for                                                 # noqa: E402
from tri_model import pack                                                      # noqa: E402

FLOOR, SKY = 63, 62


def rows(path):
    return [line.split() for line in open(path)]


def host_words(base):                           # (who, address, word), as the localparams of pt_core.sv say
    ints = lambda path: [list(map(int, r)) for r in rows(path)]
    three = lambda v, w: pack([(x, w) for x in v])
    for i, r in enumerate(ints(f"{base}_nodes.txt")):
        yield 0, i, pack([(x, 15) for x in r[:12]] + [(r[12], 16), (r[13], 16)])
    for i, r in enumerate(ints(f"{base}_tris.txt")):
        yield 1, i, pack([(x, 17) for x in r])
    cfg, mats, records = {}, [], []
    for name, *v in rows(f"{base}_core.txt"):
        v = list(map(int, v))
        if name == "material": mats.append(v)
        elif name == "triangle": records.append(v)
        else: cfg[name] = v
    for i, r in enumerate(records):
        yield 2, i, pack([(x, 11) for x in r[:8]] + [(r[8], 6)])
    miss = [list(map(int, r)) for r in rows(f"{base}_miss.txt")[:20]]            # events follow
    tables, at = [], 1
    for n in 1 << 14, 513, 1024, 1024:
        t = []
        while len(t) < n:
            t += miss[at]
            at += 1
        tables.append(t)
    for who, t in enumerate(tables, 3):
        for i, x in enumerate(t): yield who, i, x
    assert len(mats) - 1 <= SKY
    for i, m in enumerate(mats):
        i = FLOOR if i == len(mats) - 1 else i
        yield 7, i, three(m[:6], 24)
        yield 8, i, pack([(x, 17) for x in m[6:13]] + [(m[13], 32), (m[14], 1)])
    floor_y, kx, cx, kz, cz, *last = miss[0]
    for i, w in enumerate((three(cfg["box_lo"], 18), three(cfg["box_hi"], 18), three(cfg["eye"], 24), three(cfg["cam_w"], 24),
                           three(cfg["cam_r"], 18), three(cfg["cam_u"], 18), three(cfg["size"], 10),
                           pack([(cfg["bounces_lift"][0], 3), (cfg["bounces_lift"][1], 17)]), pack([(floor_y, 24)]),
                           pack([(kx, 18), (cx, 32)]), pack([(kz, 18), (cz, 32)]), three(last, 24))):
        yield 9, i, w


def build(out, name="pt_core"):
    top = out / "obj"
    subprocess.run([sys.executable, str(proj / "sim" / "gen_roms.py")], check=True, capture_output=True)
    subprocess.run(["verilator", "--binary", "--timing", "-O3", "--x-assign", "fast", "-Wno-fatal", "-Wno-MULTIDRIVEN", "-Wno-lint", "-Wno-style", "-j", "4",
                    "--top-module", f"{name}_tb", "--Mdir", str(top), *map(str, sources_for(name)), str(proj / "sim" / f"{name}_tb.sv")],
                   check=True, stdout=subprocess.DEVNULL)
    return top / f"V{name}_tb"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--scene", default=str(proj / "pt/assets/seven_5000.pts"))
    p.add_argument("--window", type=int, nargs=4, default=(230, 60, 180, 90))
    p.add_argument("--full", action="store_const", dest="window", const=(0, 0, 640, 360))
    p.add_argument("--index", type=int, default=0)
    p.add_argument("--stall", type=int, default=0)
    p.add_argument("--yaw", default=None)
    p.add_argument("--raster", action="store_true", help="pixels in order, not 16 at a time from all over")
    p.add_argument("--out", type=Path, default=proj / "sim/sim_build/pt_core")
    a = p.parse_args()
    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    see = [str(proj / "pt/preview"), "--scene", a.scene, "--spp", "1", "--first", str(a.index)]
    window = list(map(str, a.window))
    if a.yaw: see += ["--yaw", a.yaw]
    subprocess.run(see + ["--dump-rtl", str(out / "dump"), "--out", str(out / "x")], check=True, stdout=subprocess.DEVNULL)
    with open(out / "host.txt", "w") as f:
        for who, i, w in host_words(out / "dump"): f.write(f"{who} {i} {w:x}\n")
    exe = build(out)
    pixels = a.window[2] * a.window[3]
    stride = next(s for s in range(int(pixels / 16 * .618), pixels) if math.gcd(s, pixels // 16) == 1)
    order = [] if a.raster or pixels % 16 else ["+chunk=16", f"+stride={stride}"]
    r = subprocess.run([str(exe), f"+dir={out}", *(f"+{k}={v}" for k, v in zip(("left", "top", "width", "height"), window)), f"+index={a.index}", f"+stall={a.stall}", *order],
                       cwd=proj / "sim", capture_output=True, text=True)
    print("\n".join(x for x in r.stdout.splitlines() if not x.startswith("-")))
    if r.returncode or " paths in " not in r.stdout: raise SystemExit(f"the simulation failed\n{r.stderr[-2000:]}")
    said = subprocess.run(see + ["--window", *window, "--words", str(out / "words.txt"), "--light", str(out / "model.txt"), "--out", str(out / "x")], capture_output=True, text=True)
    if said.returncode: raise SystemExit(f"the model has no word for a Command it makes: {said.stderr[-500:]}")
    part = lambda x: {-1: FLOOR, -2: SKY}.get(x, x)
    want = {(j, i): (part(q), *c) for j, i, q, *c in (map(int, r) for r in rows(out / "model.txt"))}
    got = {(j, i): tuple(c) for j, i, *c in (map(int, r) for r in rows(out / "light.txt"))}
    bad = [k for k in want if got.get(k) != want[k]]
    for k in bad[:5]: print(f"row {k[0]}, column {k[1]}: got {got.get(k)}, want {want[k]}")
    if bad or len(got) != len(want): raise SystemExit(f"{len(bad)} of {len(want)} paths differ")
    print(f"{len(want)} paths, {len(rows(out / 'words.txt'))} Commands: all the same as the model")


if __name__ == "__main__":
    main()

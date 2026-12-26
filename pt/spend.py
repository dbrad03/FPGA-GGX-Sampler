#!/usr/bin/env python3
"""Compare ways of spending a frame's paths, at equal hardware time.

    python pt/spend.py pt/assets/seven_5000.pts TRUTH.f32 [name=WEIGHTS ...]

TRUTH is `preview --raw --sequence hash --first 100000 --spp 3000`. Time per frame is
the slowest of the box test (1 step a clock), the triangle test (1 a clock) and the
sampler (84 cycles a glossy Command, matte ones free), all at 166.667 MHz.
Error is RMS as displayed.
"""
import re, subprocess, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
COUNTS, TIMES, MHZ = [2, 3, 4, 6, 8, 12, 16, 24, 32, 48], [250, 500, 1000, 2000], 1000 / 6


def disp(x):
    x = x * 1.3
    x = x * (2.51 * x + .03) / (x * (2.43 * x + .59) + .14)
    return np.clip(x, 0, 1) ** (1 / 2.2)


def load(f):
    return np.fromfile(f, "<f4").reshape(360, 640, 3).astype(float)


scene, truth, named = sys.argv[1], disp(load(sys.argv[2])), [a.split("=") for a in sys.argv[3:]]
rules = {"even": ["even"], "noise": ["noise"]}
for n, f in named:
    rules[n] = ["weights", "--weights", f]
    rules[n + " x noise"] = ["both", "--weights", f]
names = {int(i): n for i, n in (l.split() for l in open(scene + ".parts.txt"))}
out = str(HERE / "out" / "spend")
curves = {}
for rule, args in rules.items():
    for n in COUNTS:
        log = subprocess.run([HERE / "preview", "--scene", scene, "--raw", "--spp", str(n), "--out", out, "--allocate", *args],
                             check=True, capture_output=True, text=True).stdout
        rays, culled, cmds, matte = map(int, re.search(r"(\d+) rays, (\d+) culled.* (\d+) Commands \((\d+) matte", log).groups())
        steps, tris = map(float, re.search(r"([\d.]+) box steps, ([\d.]+) tri", log).groups())
        ms = max((rays - culled) * steps, (rays - culled) * tris, (cmds - matte) * 84) / MHZ / 1e3
        err = ((disp(load(f"{out}_{n}.f32")) - truth) ** 2).mean(-1)
        part = np.fromfile(f"{out}_{n}.part", "<i4").reshape(360, 640)
        big = np.isin(part, [i for i, c in zip(*np.unique(part[part >= 0], return_counts=True)) if c > 1500])
        head = np.isin(part, [i for i, s in names.items() if s.endswith("head")])
        area = {"frame": part > -9, "robot": part >= 0, "head": head, "feathers": big & (part >= 1), "background": part < 0}
        curves.setdefault(rule, []).append((ms * n, ms, {a: np.sqrt(err[m].mean()) for a, m in area.items()}))
areas = list(area)
print("| rule | ms a frame | time | " + " | ".join(areas) + " |\n|" + "---|" * (3 + len(areas)))
for t in TIMES:
    for rule, c in curves.items():
        x = np.log([p[0] for p in c])
        cell = [f"{np.exp(np.interp(np.log(t), x, np.log([p[2][a] for p in c]))):.3f}" if x[0] <= np.log(t) <= x[-1] else "-" for a in areas]
        print(f"| {rule} | {c[-1][1]:.0f} | {t} | " + " | ".join(cell) + " |")

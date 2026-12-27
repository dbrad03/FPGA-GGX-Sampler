#!/usr/bin/env python3
"""Score the live rule (`preview --budget`) with the camera still and turning.

    python pt/live.py pt/assets/seven_5000.pts WEIGHTS YAW=TRUTH.f32 [...]

Each run ends at YAW, so its last frame can be compared with a converged picture from
there. RMS error as displayed, averaged over the views. TRUTH as in spend.py.
"""
import itertools, re, subprocess, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent


def disp(x):
    x = x * 1.3
    x = x * (2.51 * x + .03) / (x * (2.43 * x + .59) + .14)
    return np.clip(x, 0, 1) ** (1 / 2.2)


def load(f):
    return np.fromfile(f, "<f4").reshape(360, 640, 3).astype(float)


scene, weights, views = sys.argv[1], sys.argv[2], [a.split("=") for a in sys.argv[3:]]
truth = {y: disp(load(f)) for y, f in views}
names = {int(i): n for i, n in (l.split() for l in open(scene + ".parts.txt"))}
heads = [i for i, s in names.items() if s.endswith("head")]


def score(rule, budget, move, frames, *extra):
    out, sq, ms = str(HERE / "out" / "live"), {}, []
    for y, t in truth.items():
        log = subprocess.run([HERE / "preview", "--scene", scene, "--raw", "--yaw", y, "--spp", str(frames), "--budget", str(budget), "--move", str(move),
                              "--allocate", rule, "--weights", weights, "--out", out, *map(str, extra)], check=True, capture_output=True, text=True).stdout
        ms.append(float(re.search(r"after four frames ([\d.]+)", log)[1]))
        err = ((disp(load(out + ".f32")) - t) ** 2).mean(-1)
        part = np.fromfile(out + ".part", "<i4").reshape(360, 640)
        for a, m in {"frame": part > -9, "robot": part >= 0, "head": np.isin(part, heads), "background": part < 0}.items():
            if m.any():
                sq.setdefault(a, []).append(err[m].mean())
    return max(ms), [np.sqrt(np.mean(v)) for v in sq.values()]


if __name__ == "__main__":
    print("| camera | rule | least | blend | budget | slowest | frame | robot | head | background |\n|" + "---|" * 10)
    rows = [("still, 1 s", r, b, 0, round(1000 / b), 1, 0) for b in (13,) for r in ("even", "noise", "weights", "both")]
    rows += [(f"{m} deg a frame", r, 13, m, 32, l, k) for m in (.25, 1) for k in (0, 1, 2, 3) for l in (1, 0) for r in ("even", "noise", "weights", "both")
             if not (k == 0 and l == 0)]
    for cam, r, b, m, n, l, k in rows:
        ms, e = score(r, b, m, n, "--least", l, "--blend", k)
        print(f"| {cam} | {r} | {l} | {k} | {b} | {ms:.1f} | " + " | ".join(f"{x:.3f}" for x in e) + " |", flush=True)

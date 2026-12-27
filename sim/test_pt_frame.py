#!/usr/bin/env python3
"""pt_frame against live() of pt/preview: some frames of a turning or still camera, every
pixel's state and colour, to the bit.

    python sim/test_pt_frame.py [--frames N] [--window X Y W H | --full] [--move DEG] [--history N]
                                [--allocate even|weights] [--stall PERCENT] [--index N] [--yaw DEG] [--axi] [--out DIR]

As in test_pt_core.py the simulation goes first, and the model is given its Lane's words.
--axi puts it behind pt_axi: registers, and a memory that answers late.
"""
import argparse
import subprocess
from pathlib import Path

from test_pt_core import build, host_words, proj, rows
from tri_model import pack

FIELDS = "paths ever, n, part, red mean, green mean, blue mean, red, green, blue".split(", ")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--scene", default=str(proj / "pt/assets/seven_face.pts"))
    p.add_argument("--window", type=int, nargs=4, default=(224, 60, 192, 60))
    p.add_argument("--full", action="store_const", dest="window", const=(0, 0, 640, 360))
    p.add_argument("--frames", type=int, default=4)
    p.add_argument("--move", default="0.5")
    p.add_argument("--history", type=int, default=3)
    p.add_argument("--allocate", default="weights")
    p.add_argument("--weights", default=str(proj / "pt/assets/seven_face.weights"))
    p.add_argument("--budget", default="13")
    p.add_argument("--index", type=int, default=0)
    p.add_argument("--stall", type=int, default=0)
    p.add_argument("--yaw", default="24")
    p.add_argument("--axi", action="store_true")
    p.add_argument("--out", type=Path, default=proj / "sim/sim_build/pt_frame")
    a = p.parse_args()
    if a.axi and a.window[2] * a.window[3] % 32: p.error("--axi takes a multiple of 32 pixels")
    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    see = [str(proj / "pt/preview"), "--scene", a.scene, "--spp", str(a.frames), "--first", str(a.index), "--window", *map(str, a.window), "--yaw", a.yaw,
           "--move", a.move, "--history", str(a.history), "--budget", a.budget, "--allocate", a.allocate, "--weights", a.weights, "--out", str(out / "x")]
    subprocess.run(see + ["--dump-rtl", str(out / "dump")], check=True, stdout=subprocess.DEVNULL)

    live = {}
    for name, *v in rows(out / "dump_live.txt"): live.setdefault(name, []).append(list(map(float if name == "view" else int, v)))
    with open(out / "host.txt", "w") as f:
        for who, i, w in host_words(out / "dump"): f.write(f"{who} {i} {w:x}\n")
        for i, w in enumerate(live["weight"][0]): f.write(f"10 {i} {w:x}\n")
        for i, w in enumerate(live["tone"][0]): f.write(f"11 {i} {w:x}\n")
    left, top, across, down, step_down, step_across = live["order"][0]
    for n, (even, history, limit, acc, *v) in enumerate(live["frame"]):
        eye, w, r, u = (v[i:i + 3] for i in range(0, 12, 3))
        with open(out / f"frame_{n}.txt", "w") as f:
            for i, x, bits in (2, eye, 24), (3, w, 24), (4, r, 18), (5, u, 18): f.write(f"9 {i} {pack([(k, bits) for k in x]):x}\n")
            f.write(f"12 0 {pack([(even, 1), (history, 12), (limit, 16), (acc, 16), (left, 10), (top, 10), (across, 7), (down, 10), (step_down, 10), (step_across, 7)]):x}\n")

    exe = build(out, "pt_axi" if a.axi else "pt_frame")
    pixels = a.window[2] * a.window[3]
    r = subprocess.run([str(exe), f"+dir={out}", f"+frames={a.frames}", f"+pixels={pixels}", f"+index={a.index}", f"+stall={a.stall}"], cwd=proj / "sim", capture_output=True, text=True)
    print("\n".join(x for x in r.stdout.splitlines() if not x.startswith("-")))
    if r.returncode or "done" not in r.stdout: raise SystemExit(f"the simulation failed\n{r.stderr[-2000:]}")
    limits = ",".join(str(f[2]) for f in live["frame"])
    said = subprocess.run(see + ["--dump-rtl", str(out / "dump"), "--limits", limits, "--words", str(out / "words.txt")], capture_output=True, text=True)
    if said.returncode: raise SystemExit(f"the model has no word for a Command it makes: {said.stderr[-500:]}")
    wrong = 0
    for n in range(a.frames):
        want, got = rows(out / f"dump_state_{n}.txt"), rows(out / f"got_{n}.txt")
        assert len(want) == len(got) == pixels
        bad = [i for i in range(pixels) if want[i] != got[i]]
        wrong += len(bad)
        for i in bad[:3]: print(f"frame {n}, pixel {i}: " + "; ".join(f"{k} {g}, want {w}" for k, g, w in zip(FIELDS, got[i], want[i]) if g != w))
        if bad: print(f"frame {n}: {len(bad)} of {pixels} pixels differ")
    if wrong: raise SystemExit(1)
    print(f"{a.frames} frames of {pixels} pixels, {len(rows(out / 'words.txt'))} Commands: all the same as the model")


if __name__ == "__main__":
    main()

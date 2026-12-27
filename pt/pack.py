#!/usr/bin/env python3
"""A scene as the board takes it: python pt/pack.py [--scene S] [--weights W] [--out FILE]

Every write to the tracer's memories, and what view.py needs to aim a camera. The result
holds the model, so it stays out of git (pt/out).
"""
import argparse
import base64
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent / "sim")]
from board import host_word, save_scene, tone_table                                         # noqa: E402
from test_pt_core import host_words, rows                                       # noqa: E402


def surfaces_of(scene, lift=.10):
    """For view.html: the floor's height, and each corner of the triangles with its material."""
    data = open(scene, "rb").read()
    n, mats = np.frombuffer(data, "<u4", 2, 4)
    t = np.frombuffer(data, np.dtype([("at", "<f4", (3, 3)), ("n", "<f4", (3, 3)), ("mat", "<u4")]), n, 12 + 32 * int(mats))
    corners = np.empty((n, 3, 4), "<f4")
    corners[..., :3], corners[..., 3] = t["at"], t["mat"][:, None]
    return {"floor": float(t["at"][..., 1].min()) - lift, "corners": base64.b64encode(corners.tobytes()).decode()}


def words_of(base):
    live = {}
    for name, *v in rows(f"{base}_live.txt"): live.setdefault(name, []).append(v)
    words = [host_word(*w) for w in host_words(base)]
    words += [host_word(10, i, int(w)) for i, w in enumerate(live["weight"][0])] + [host_word(11, i, int(w)) for i, w in enumerate(tone_table())]
    return words, {"view": list(map(float, live["view"][0])), "order": list(map(int, live["order"][0])), "weight": list(map(int, live["weight"][0]))}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--scene", default=str(here / "assets/seven_face.pts"))
    p.add_argument("--weights", default=str(here / "assets/seven_face.weights"))
    p.add_argument("--out", default=str(here / "out/scene.ptb"))
    a = p.parse_args()
    with tempfile.TemporaryDirectory() as d:
        subprocess.run([here / "preview", "--scene", a.scene, "--spp", "1", "--budget", "13", "--allocate", "weights", "--weights", a.weights,
                        "--dump-rtl", f"{d}/dump", "--out", f"{d}/x"], check=True, stdout=subprocess.DEVNULL)
        words, about = words_of(f"{d}/dump")
        about.update(surfaces_of(a.scene))
    save_scene(a.out, words, about)
    print(f"{a.out}: {len(words)} writes, {Path(a.out).stat().st_size} bytes")

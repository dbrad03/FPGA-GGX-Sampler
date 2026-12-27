#!/usr/bin/env python3
"""A scene as the board takes it: python pt/pack.py [--scene S] [--weights W] [--out FILE]

Every write to the tracer's memories, and what view.py needs to aim a camera. The result
holds the model, so it stays out of git (pt/out).
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent / "sim")]
from board import host_word, save_scene                                         # noqa: E402
from test_pt_core import host_words, rows                                       # noqa: E402


def words_of(base):
    live = {}
    for name, *v in rows(f"{base}_live.txt"): live.setdefault(name, []).append(v)
    words = [host_word(*w) for w in host_words(base)]
    words += [host_word(10, i, int(w)) for i, w in enumerate(live["weight"][0])] + [host_word(11, i, int(w)) for i, w in enumerate(live["tone"][0])]
    return words, {"view": list(map(float, live["view"][0])), "order": list(map(int, live["order"][0])), "weight": list(map(int, live["weight"][0]))}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--scene", default=str(here / "assets/seven_5000.pts"))
    p.add_argument("--weights", default=str(here / "assets/seven_5000.weights"))
    p.add_argument("--out", default=str(here / "out/scene.ptb"))
    a = p.parse_args()
    with tempfile.TemporaryDirectory() as d:
        subprocess.run([here / "preview", "--scene", a.scene, "--spp", "1", "--budget", "13", "--allocate", "weights", "--weights", a.weights,
                        "--dump-rtl", f"{d}/dump", "--out", f"{d}/x"], check=True, stdout=subprocess.DEVNULL)
        words, about = words_of(f"{d}/dump")
    save_scene(a.out, words, about)
    print(f"{a.out}: {len(words)} writes, {Path(a.out).stat().st_size} bytes")

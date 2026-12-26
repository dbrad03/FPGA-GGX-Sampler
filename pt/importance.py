#!/usr/bin/env python3
"""Ask a vision model, once per scene, how much each part of it matters.

    python pt/importance.py sheet pt/assets/seven_5000.pts pt/out/imp

writes imp_sheet.png, the scene next to a map of numbered parts, and imp_prompt.txt,
the question that goes with it. Give both to a model and save its answer as a
weights file for `preview --allocate weights|both --weights FILE`:

    python pt/importance.py check pt/assets/seven_5000.pts WEIGHTS

NOTHING HERE CONTACTS A SERVICE. The scene is private; who sees it is the owner's
choice. The model never runs while rendering: its answer is a short table indexed
by the part a ray hit first, so a poor answer costs noise and never correctness.
"""
import colorsys, subprocess, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
W, H = 640, 360
VIEWS = [("--yaw", "24"), ("--yaw", "-150")]        # front and back
LIMIT = 8.0

PROMPT = """You are setting the sample budget of a noisy real-time renderer. The left column
shows the scene from the front and the back; the right column shows the same views
with each part's number on it. FLOOR and SKY are the background.

Say how much each part matters to someone watching, as a weight from 1 to {limit:g}. A part
with weight 4 gets four times the samples per pixel of a part with weight 1. The
total is fixed, so weights only mean something relative to each other, and raising
a part that covers many pixels takes a lot from everything else. Think about where
people look first, and about where noise would show: smooth, shiny and dark surfaces
show it, busy ones hide it.

Answer with one line per rule and nothing else. PART is a number, floor, sky, or *
for every part not named; put * first. A line starting with # is a comment.

PART WEIGHT
"""


def render(scene, out, args):
    subprocess.run([HERE / "preview", "--scene", scene, "--raw", "--spp", "64", "--out", out, *args],
                   check=True, stdout=subprocess.DEVNULL)
    return np.fromfile(f"{out}_64.part", "<i4").reshape(H, W)


def parts_of(scene):
    return [line.split() for line in open(f"{scene}.parts.txt")]


def sheet(scene, out):
    from PIL import Image, ImageDraw
    page = Image.new("RGB", (W * 2, H * len(VIEWS)))
    for row, view in enumerate(VIEWS):
        part = render(scene, f"{out}_v{row}", view)
        rgb = np.zeros((H, W, 3), np.uint8)
        rgb[part == -1], rgb[part == -2] = (60, 60, 60), (25, 25, 40)
        for p in np.unique(part[part >= 0]):
            rgb[part == p] = [int(255 * c) for c in colorsys.hsv_to_rgb(p * 0.381966 % 1, .65, .95)]
        im = Image.fromarray(rgb).resize((W, H))
        draw = ImageDraw.Draw(im)
        draw.text((8, H - 16), "FLOOR", "white"); draw.text((8, 6), "SKY", "white")
        for p in np.unique(part[part >= 0]):
            ys, xs = np.nonzero(part == p)
            if len(ys) < 12:
                continue
            k = np.argmin((xs - np.median(xs)) ** 2 + (ys - np.median(ys)) ** 2)   # a pixel the part owns
            draw.text((xs[k] - 5, ys[k] - 5), str(p), "white", stroke_width=2, stroke_fill="black")
        page.paste(Image.open(f"{out}_v{row}_64.ppm"), (0, H * row))
        page.paste(im, (W, H * row))
    page.save(f"{out}_sheet.png")
    Path(f"{out}_prompt.txt").write_text(PROMPT.format(limit=LIMIT))


def check(scene, weights):
    known = {n for n, _ in parts_of(scene)} | {"floor", "sky", "*"}
    for i, line in enumerate(open(weights), 1):
        if not line.strip() or line.startswith("#"):
            continue
        f = line.split()
        if len(f) != 2 or f[0] not in known or not 1 <= float(f[1]) <= LIMIT:
            sys.exit(f"{weights}:{i}: want PART WEIGHT with a known part and 1 to {LIMIT:g}, got {line.strip()!r}")
    print(f"{weights}: ok")


if __name__ == "__main__":
    if len(sys.argv) != 4 or sys.argv[1] not in ("sheet", "check"):
        sys.exit(__doc__)
    {"sheet": sheet, "check": check}[sys.argv[1]](sys.argv[2], sys.argv[3])

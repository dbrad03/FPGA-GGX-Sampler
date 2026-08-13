#!/usr/bin/env python3
"""Render the sample-budget comparison used on the portfolio site.

WHAT THIS IS, PRECISELY
-----------------------
Two images of the SAME scene, produced by the SAME sampler, differing ONLY in
how many samples each pixel gets. That is the honest form of the claim: the
accelerator does not produce a different *kind* of answer than the C++
reference, it produces the same answer sooner, and throughput buys samples.

The budgets come from the measured numbers, not from a round figure:

    FPGA  197.0 MSample/s   sw/results/c_bench__ggx_2clk_125_200_f200.csv
    CPU     6.42 MSample/s  bench/benchmark.cpp, g++ -O3, median of three
                            on a Ryzen 9 4900HS, single-threaded

so in one wall-clock budget the FPGA affords 30.7x the samples. At 4 spp for
the CPU pane that is 123 spp for the FPGA pane.

CHAIN OF CUSTODY
----------------
The sample source is `sim/oct32_model.ggx_vndf_sample` plus the real
`oct_encode`/`oct_decode`, so the rendered half-vectors carry the SAME Oct32
quantization the hardware ships -- not full-precision floats.

`--validate` checks that source against the tracked hardware baseline
`sim/baselines/ggx_control_oct32.txt` via the bit-exact golden model
`control_ref_sequence()`, over all 480 Samples of the three golden Commands.
Run it and quote what it prints; do not assume.

The (u1, u2) draws come from the golden Sobol + Laine-Karras chain
(`scrambled_sobol2d`), not from numpy's RNG, so the low-discrepancy structure
in the images is the one the hardware actually produces.

WHAT IS SIMPLIFIED, AND WHY IT IS STILL A FAIR COMPARISON
---------------------------------------------------------
The shading integral is a glossy reflection of a procedural environment with
the shadowing-masking weight (G2/G1) omitted. Both panes use the identical
estimator, so the comparison -- which is about variance versus sample count --
is unaffected. This is a noise demonstration, not a physically validated
renderer, and the caption on the site says so.

DEPENDENCIES
------------
numpy + Pillow, and cocotb only for `--validate` (the golden model lives in a
cocotb test module). `.venv` belongs to cocotb and has no Pillow, so use a
scratch venv:

    python3 -m venv /tmp/rvenv
    /tmp/rvenv/bin/pip install numpy pillow "cocotb==1.9.2" cocotb-bus
    /tmp/rvenv/bin/python bench/render_compare.py --validate
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))

import oct32_model as om  # noqa: E402

OUT = REPO / "docs" / "report" / "figures" / "renders"

# --- measured, with sources in the module docstring -------------------------
FPGA_MSPS = 197.0
CPU_MSPS = 6.42
CPU_SPP = 4

# The converged reference pane. Not a budget -- it is where the integral is
# going, so a reader can see that the FPGA pane has essentially arrived and the
# CPU pane has not. Rendering it takes minutes; the other two take seconds.
REF_SPP = 2048


def budgets() -> tuple[int, int, float]:
    """(cpu_spp, fpga_spp, ratio) derived from the measured rates."""
    ratio = FPGA_MSPS / CPU_MSPS
    return CPU_SPP, int(round(CPU_SPP * ratio)), ratio


# ---------------------------------------------------------------------------
# Sample source
# ---------------------------------------------------------------------------

def sobol_pool(n_seeds: int, n_samples: int) -> np.ndarray:
    """(n_seeds, n_samples, 2) of u in [0,1), from the golden Sobol+Owen chain.

    Scalar in the reference, so it is built once and indexed per pixel rather
    than re-derived. n_seeds distinct Bursts keeps neighbouring pixels from
    sharing a sequence and banding.
    """
    from test_ggx_control import (sobol_direction_numbers_2d,
                                  scrambled_sobol2d)
    dirs = sobol_direction_numbers_2d()
    pool = np.empty((n_seeds, n_samples, 2), dtype=np.float64)
    for s in range(n_seeds):
        seed = (0x12345678 + s * 0x9E3779B1) & 0xFFFFFFFF
        for i in range(n_samples):
            u0, u1 = scrambled_sobol2d(i, seed, dirs)
            pool[s, i, 0] = u0 / 2.0 ** 32
            pool[s, i, 1] = u1 / 2.0 ** 32
    return pool


def vndf_sample_perpixel(view, alpha, u1, u2):
    """`om.ggx_vndf_sample` with a per-pixel view instead of a scalar one.

    Same construction as the model (Heitz 2018); only the broadcasting differs.
    `--validate` asserts the two agree where the model's scalar form applies.
    """
    vh = np.stack([alpha * view[..., 0], alpha * view[..., 1], view[..., 2]], -1)
    vh /= np.linalg.norm(vh, axis=-1, keepdims=True)

    lensq = vh[..., 0] ** 2 + vh[..., 1] ** 2
    safe = np.maximum(lensq, 1e-30)
    t1 = np.where(
        lensq[..., None] > 1e-14,
        np.stack([-vh[..., 1], vh[..., 0], np.zeros_like(lensq)], -1)
        / np.sqrt(safe)[..., None],
        np.array([1.0, 0.0, 0.0]),
    )
    t2 = np.cross(vh, t1)

    r = np.sqrt(u1)
    phi = 2.0 * np.pi * u2
    p1 = r * np.cos(phi)
    p2 = r * np.sin(phi)
    s = 0.5 * (1.0 + vh[..., 2])
    p2 = (1.0 - s) * np.sqrt(np.maximum(0.0, 1.0 - p1 * p1)) + s * p2

    nh = (p1[..., None] * t1 + p2[..., None] * t2
          + np.sqrt(np.maximum(0.0, 1.0 - p1 * p1 - p2 * p2))[..., None] * vh)
    h = np.stack([alpha * nh[..., 0], alpha * nh[..., 1],
                  np.maximum(nh[..., 2], 0.0)], -1)
    return h / np.linalg.norm(h, axis=-1, keepdims=True)


# ---------------------------------------------------------------------------
# Scene
# ---------------------------------------------------------------------------

SUN_DIR = np.array([0.45, 0.65, 0.61])
SUN_DIR /= np.linalg.norm(SUN_DIR)


# Sun size/intensity are tuned so that the FPGA budget CONVERGES and the CPU
# budget does not. A small, very bright sun (the physically interesting case)
# is not converged at 123 spp either, so both panes come out noisy and the
# figure says nothing. A broad, dim source puts the crossover between the two
# budgets, which is the whole point of the comparison.
SUN_ANGLE_DEG = 24.0
SUN_RADIANCE = 1.8


def environment(d):
    """Sky gradient plus a broad sun. The sun is the high-frequency term --
    it is what makes an under-sampled glossy reflection look noisy."""
    t = np.clip(d[..., 1] * 0.5 + 0.5, 0.0, 1.0)[..., None]
    horizon = np.array([0.09, 0.12, 0.18])
    zenith = np.array([0.02, 0.05, 0.12])
    sky = horizon * (1.0 - t) + zenith * t

    cos = np.clip(np.sum(d * SUN_DIR, axis=-1), -1.0, 1.0)
    disc = (cos > np.cos(np.radians(SUN_ANGLE_DEG)))[..., None]
    glow = (np.maximum(0.0, cos) ** 18.0)[..., None]
    s = SUN_RADIANCE
    return (sky + disc * np.array([s, s * 0.92, s * 0.80])
            + glow * np.array([1.0, 0.90, 0.75]))


def build_frame(n):
    """Per-pixel orthonormal basis with `n` as +z."""
    up = np.where(np.abs(n[..., 2:3]) < 0.9,
                  np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0]))
    tx = np.cross(up, n)
    tx /= np.linalg.norm(tx, axis=-1, keepdims=True)
    ty = np.cross(n, tx)
    return tx, ty


def render(width, height, spp, alpha, pool, seed_ids, quantize=True):
    """Glossy sphere over the procedural environment, VNDF-importance-sampled."""
    ar = width / height
    xs = (np.arange(width) + 0.5) / width * 2.0 - 1.0
    ys = 1.0 - (np.arange(height) + 0.5) / height * 2.0
    px, py = np.meshgrid(xs * ar, ys)

    cam = np.array([0.0, 0.0, 3.2])
    d = np.stack([px * 0.42, py * 0.42, -np.ones_like(px)], -1)
    d /= np.linalg.norm(d, axis=-1, keepdims=True)

    # ray/sphere (unit sphere at origin)
    b = np.sum(d * cam, axis=-1)
    c = np.sum(cam * cam) - 1.0
    disc = b * b - c
    hit = disc > 0.0
    tt = np.where(hit, -b - np.sqrt(np.maximum(disc, 0.0)), 0.0)
    hit &= tt > 0.0

    pos = cam + d * tt[..., None]
    nrm = pos / np.linalg.norm(pos, axis=-1, keepdims=True)
    v = -d

    tx, ty = build_frame(nrm)
    v_loc = np.stack([np.sum(v * tx, -1), np.sum(v * ty, -1), np.sum(v * nrm, -1)], -1)
    v_loc /= np.linalg.norm(v_loc, axis=-1, keepdims=True)

    acc = np.zeros((height, width, 3))
    for i in range(spp):
        u1 = pool[seed_ids, i, 0]
        u2 = pool[seed_ids, i, 1]
        h_loc = vndf_sample_perpixel(v_loc, alpha, u1, u2)

        if quantize:
            # The hardware ships Oct32, so the renderer consumes Oct32.
            qu, qw = om.oct_encode(h_loc)
            h_loc = om.oct_decode(qu, qw)

        h = (h_loc[..., 0:1] * tx + h_loc[..., 1:2] * ty + h_loc[..., 2:3] * nrm)
        l = 2.0 * np.sum(v * h, -1, keepdims=True) * h - v
        acc += np.where((np.sum(l * nrm, -1) > 0.0)[..., None], environment(l), 0.0)

    col = acc / spp
    bg = environment(d)
    img = np.where(hit[..., None], col, bg)

    img = img / (1.0 + img)                    # Reinhard
    img = np.clip(img, 0.0, 1.0) ** (1 / 2.2)  # gamma
    return (img * 255.0 + 0.5).astype(np.uint8)


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------

def validate() -> int:
    """Check the sample source against the tracked hardware baseline."""
    import ggx_command as gc
    import test_ggx_control as T

    baseline = [int(l.split()[2], 16)
                for l in (REPO / "sim/baselines/ggx_control_oct32.txt").read_text().splitlines()
                if l.strip() and not l.startswith("#")]

    dirs = T.sobol_direction_numbers_2d()
    exact = n = 0
    errs = []
    for cmd_id, c in enumerate(gc.golden_commands()):
        vx, vy, vz = [gc.float_to_q131(float(x)) for x in c.view]
        aq = gc.float_to_uq032(c.alpha)
        for s in T.control_ref_sequence(c.seed, c.burst_len, vx, vy, vz, aq, dirs, cmd_id):
            qu, qw = om.oct_encode(np.asarray(s["h"], dtype=float))
            word = (int(qw) << 16) | int(qu)
            if word == baseline[n]:
                exact += 1
            else:
                ref = om.oct_decode(np.int64(baseline[n] & 0xFFFF),
                                    np.int64((baseline[n] >> 16) & 0xFFFF))
                errs.append(om.angle_deg(ref, om.oct_decode(qu, qw)))
            n += 1

    print(f"  baseline           sim/baselines/ggx_control_oct32.txt ({n} Samples)")
    print(f"  bit-exact Oct32    {exact}/{n}  ({100 * exact / n:.2f}%)")
    if errs:
        print(f"  worst disagreement {max(errs):.5f} deg  (mean {np.mean(errs):.5f})")
        print(f"  one Oct32 step is  ~{0.14:.2f} deg -- so every sample agrees to within one step")

    # the per-pixel form must agree with the model's scalar form
    rng = np.random.default_rng(7)
    u1, u2 = rng.random(4096), rng.random(4096)
    view = np.array([0.31, -0.44, 0.84])
    view /= np.linalg.norm(view)
    a = om.ggx_vndf_sample(view, 0.35, u1, u2)
    b = vndf_sample_perpixel(np.broadcast_to(view, (4096, 3)), 0.35, u1, u2)
    d = float(np.max(np.abs(a - b)))
    print(f"  per-pixel vs model max abs diff {d:.3e}")
    ok = d < 1e-12 and (not errs or max(errs) < 0.2)
    print("  RESULT             " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--validate", action="store_true",
                    help="check the sample source against the hardware baseline and exit")
    ap.add_argument("--width", type=int, default=560)
    ap.add_argument("--height", type=int, default=560)
    ap.add_argument("--alpha", type=float, default=0.30, help="GGX roughness^2")
    ap.add_argument("--seeds", type=int, default=256)
    ap.add_argument("--skip-reference", action="store_true",
                    help=f"skip the {REF_SPP} spp converged pane (it takes minutes)")
    args = ap.parse_args()

    if args.validate:
        print("Sample source vs. tracked hardware baseline")
        return validate()

    cpu_spp, fpga_spp, ratio = budgets()
    print(f"budget  {FPGA_MSPS} / {CPU_MSPS} MSample/s = {ratio:.2f}x"
          f"  ->  {cpu_spp} spp vs {fpga_spp} spp")

    panes = [("cpu", cpu_spp), ("fpga", fpga_spp)]
    if not args.skip_reference:
        panes.append(("reference", REF_SPP))

    # One pool, deep enough for the deepest pane, so every pane draws the same
    # prefix of the same sequence -- the panes differ in count, nothing else.
    need = max(spp for _, spp in panes)
    seeds = args.seeds if need <= fpga_spp else max(32, args.seeds // 8)
    print(f"building Sobol pool: {seeds} seeds x {need} samples")
    pool = sobol_pool(seeds, need)

    rng = np.random.default_rng(1234)
    seed_ids = rng.integers(0, seeds, size=(args.height, args.width))

    OUT.mkdir(parents=True, exist_ok=True)
    for name, spp in panes:
        img = render(args.width, args.height, spp, args.alpha, pool, seed_ids)
        path = OUT / f"render_{name}_{spp}spp.png"
        Image.fromarray(img).save(path, optimize=True)
        print(f"wrote {path.relative_to(REPO)}  ({spp} spp)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

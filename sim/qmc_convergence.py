#!/usr/bin/env python3
"""Why the front end is Sobol + Owen and not an LFSR -- measured, before RTL.

The sampler's front end is a stateless Gray-code Sobol draw followed by
Laine-Karras (Owen) scrambling. That costs real fabric: a 32-bit XOR tree, four
constant multiplies per dimension, and a hash. A pseudo-random generator would
be a fraction of the area. This is the measurement that says the cost is worth
paying.

It estimates a smooth integral over the GGX VNDF lobe and reports RMSE against
a high-accuracy reference as the sample count grows, for two draw sources:

  * the ACTUAL sampler chain -- `scrambled_sobol2d` from the golden model, the
    same function the RTL is verified against; Owen scrambling both decorrelates
    the replicates and keeps the estimator unbiased, so averaging over seeds is
    legitimate,
  * numpy's PRNG, standing in for a cheap LFSR.

Monte Carlo error falls as N^-0.5 no matter how good the generator is. QMC beats
that when the integrand is smooth, which is the whole reason to pay for the
low-discrepancy sequence. The measured slopes are in the CSV header.

Writes sim/results/qmc_convergence.csv, which docs/report/figures/make_figures.py
reads. Takes a few minutes -- the golden Sobol chain is deliberately scalar and
bit-exact, not fast.

    python3 sim/qmc_convergence.py
"""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_ggx_control import sobol_direction_numbers_2d, scrambled_sobol2d  # noqa: E402
import oct32_model as om  # noqa: E402

OUT = Path(__file__).resolve().parent / "results" / "qmc_convergence.csv"

# A fixed, arbitrary-but-representative shading configuration.
VIEW = np.array([0.31, -0.44, 0.84])
VIEW /= np.linalg.norm(VIEW)
ALPHA = 0.35
LIGHT = np.array([0.40, 0.50, 0.77])
LIGHT /= np.linalg.norm(LIGHT)

COUNTS = [64, 128, 256, 512, 1024, 2048, 4096]
REPLICATES = 24
REF_N = 1 << 15
REF_SEEDS = 12

_DIRS = sobol_direction_numbers_2d()


def integrand(h):
    """Smooth, bounded, and not separable in (u1, u2) -- a cosine-power lobe."""
    return np.maximum(0.0, h @ LIGHT) ** 2


def draw_qmc(n, seed):
    """The sampler's own front end, one scalar call per sample."""
    u0 = np.empty(n)
    u1 = np.empty(n)
    for i in range(n):
        a, b = scrambled_sobol2d(i, seed, _DIRS)
        u0[i] = a / 2.0 ** 32
        u1[i] = b / 2.0 ** 32
    return u0, u1


def estimate(u0, u1):
    return float(integrand(om.ggx_vndf_sample(VIEW, ALPHA, u0, u1)).mean())


def main() -> int:
    # Reference: average of independent Owen scramblings. Owen keeps each one
    # unbiased, so this converges on the true value rather than on one
    # sequence's idiosyncrasy -- which a single QMC run would, and that would
    # flatter the QMC curve.
    print(f"reference: {REF_SEEDS} x {REF_N} samples ...")
    ref = float(np.mean([estimate(*draw_qmc(REF_N, (0xBEEF01 + s * 0x9E3779B1) & 0xFFFFFFFF))
                         for s in range(REF_SEEDS)]))
    print(f"  reference integral = {ref:.9f}")

    rng = np.random.default_rng(20260812)
    rows = []
    slopes = {}
    for source in ("sobol_owen", "prng"):
        rmses = []
        for n in COUNTS:
            errs = []
            for r in range(REPLICATES):
                if source == "sobol_owen":
                    u0, u1 = draw_qmc(n, (0x1000003 + r * 0x9E3779B1) & 0xFFFFFFFF)
                else:
                    u0, u1 = rng.random(n), rng.random(n)
                errs.append(estimate(u0, u1) - ref)
            rmse = float(np.sqrt(np.mean(np.square(errs))))
            rmses.append(rmse)
            rows.append({"source": source, "n": n, "rmse": f"{rmse:.6e}",
                         "replicates": REPLICATES})
            print(f"  {source:11s} n={n:5d}  rmse={rmse:.3e}")
        slopes[source] = float(np.polyfit(np.log(COUNTS), np.log(rmses), 1)[0])

    OUT.parent.mkdir(parents=True, exist_ok=True)
    with OUT.open("w", newline="") as fh:
        fh.write(f"# GGX VNDF integral, RMSE vs sample count, {REPLICATES} replicates each.\n")
        fh.write(f"# reference = {ref:.9f} ({REF_SEEDS} x {REF_N} Owen-scrambled)\n")
        fh.write(f"# view = {VIEW.round(4).tolist()}, alpha = {ALPHA}\n")
        fh.write(f"# fitted log-log slope: sobol_owen {slopes['sobol_owen']:.3f}, "
                 f"prng {slopes['prng']:.3f}  (ideal MC is -0.5)\n")
        w = csv.DictWriter(fh, fieldnames=["source", "n", "rmse", "replicates"])
        w.writeheader()
        w.writerows(rows)

    print(f"\nslopes: sobol+owen {slopes['sobol_owen']:.3f}, prng {slopes['prng']:.3f}")
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

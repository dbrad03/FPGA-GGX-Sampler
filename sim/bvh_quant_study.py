#!/usr/bin/env python3
"""What fixed-point widths the slab test needs -- measured, before any RTL.

docs/BVH_SCOPING.md §2 costs a traversal unit at ~38 DSP / ~6,200 LUT and flags
its own LUT column as a guess. It is the last unmeasured number in the chain,
and every frame-rate verdict in docs/BVH_CACHE_STUDY.md turns on how many of
those units fit. Replacing it with a synthesis number needs RTL, and RTL needs
widths -- so picking the widths by assumption would put the whole chain straight
back onto an estimate. This is the measurement that stops that.

It reports two things, and the second one is the one that surprises:

  * **The false-miss rate.** A slab test may return a false HIT for free; it
    wastes a visit. A false MISS deletes geometry from the image. This decides
    whether a width is usable at all.

  * **What the conservatism costs in visits.** Every rule that makes the test
    safe -- outward-rounded boxes, directed rounding, the per-axis EPS, the
    drift term on a clamped axis -- widens something, and the price is nodes
    and triangles the reference traversal never touched. Since the cache
    study's throughput model is `cycles/ray = interior_visits + tri_tests`,
    that inflation derates Mray/s one-for-one and moves the unit count.

There is a genuine optimum in the inv_dir clamp, and it is not at either end:
too small a clamp and the drift term on a nearly-parallel axis unconstrains it;
too large and the fractional bits lost off the same 25-bit DSP port inflate the
per-axis EPS instead. The sweep finds it rather than arguing about it.

Subsampling rays with a stride is legitimate here in a way it was NOT in the
cache study: each ray's correctness and visit count are independent of what
else is in flight, whereas a cache hit rate depends entirely on how accesses
interleave. That is why the cache study had to replay 105 M accesses and this
one does not -- see the header of bvh/quant.cpp.

Prerequisites, and the first is a correctness gate:

    make -C bvh verify     # BVH vs brute force; nothing here is valid without it
    make -C bvh            # builds bvh/quant

Then:

    python3 sim/bvh_quant_study.py
    python3 sim/bvh_quant_study.py --stride 4      # slower, tighter

Writes sim/results/bvh_quant.csv (tracked) and the RTL test vectors at
bvh/out/slab_vectors.txt (gitignored -- regenerate it, do not commit it).
"""

from __future__ import annotations

import argparse
import csv
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
QUANT = REPO / "bvh" / "quant"
ASSETS = REPO / "bvh" / "assets"
RESULTS = REPO / "sim" / "results"
VECTORS = REPO / "bvh" / "out" / "slab_vectors.txt"

#: Printed by bvh/quant once every metric is out. A tool that dies halfway
#: still exits 0 often enough that the sentinel, not the status, is the check.
DONE = "QUANT_DONE"

# The two scenes the cache study used, on the same framings, so nodes-per-ray
# here is comparable with the 83.3 / 115.5 fetch figures recorded there.
SCENES = {
    "sponza": {"obj": "sponza.obj", "camera": "interior"},
    "bunny": {"obj": "bunny.obj", "camera": "exterior"},
}

#: The defaults every sweep varies one axis away from. coord_w 15 is the
#: largest that keeps `diff` on the DSP48E1's 18-bit B port, which is what
#: makes one multiply cost one DSP -- the assumption BVH_SCOPING.md §2's DSP
#: column rests on.
BASE = {"coord_w": 15, "invd_int": 9, "t_int": 4, "eps_ulp": 0}

INT_KEYS = {
    "coord_w", "invd_int", "invd_frac", "t_frac", "t_int", "eps_ulp", "diff_w",
    "t_shift", "one_dsp_per_multiply", "box_clamped", "rays", "ref_hits",
    "false_miss", "wrong_surface", "extra_hit", "degen_rays", "origin_oor",
    "ref_nodes", "q_nodes", "ref_tris", "q_tris", "vectors_written",
}


def run_quant(scene: str, ray_class: str, stride: int, **fmt) -> dict:
    """One configuration. Returns the parsed QUANT metrics."""
    spec = SCENES[scene]
    cmd = [
        str(QUANT), "--scene", str(ASSETS / spec["obj"]), "--name", scene,
        "--camera", spec["camera"], "--rays", ray_class, "--stride", str(stride),
    ]
    for key, val in fmt.items():
        cmd += [f"--{key.replace('_', '-')}", str(val)]

    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0 or DONE not in proc.stdout:
        sys.stderr.write(proc.stdout + proc.stderr)
        raise SystemExit(
            f"bvh/quant did not reach {DONE} for {scene}/{ray_class} {fmt} -- "
            "run `make -C bvh` and `make -C bvh verify` first"
        )

    out = {}
    for line in proc.stdout.splitlines():
        parts = line.split(None, 2)
        if len(parts) == 3 and parts[0] == "QUANT":
            key, val = parts[1], parts[2]
            out[key] = int(val) if key in INT_KEYS else val
    return out


def derive(rec: dict) -> dict:
    """The ratios the verdict is read off. Computed from the integer counts,
    never re-read from a rounded column -- the cache study lost half a day to
    exactly that (see --reuse-sweep in bvh_cache_study.py)."""
    rays = rec["rays"] or 1
    ref_hits = rec["ref_hits"] or 1
    rec = dict(rec)
    rec["false_miss_rate"] = rec["false_miss"] / ref_hits
    rec["wrong_surface_rate"] = rec["wrong_surface"] / ref_hits
    rec["degen_ray_frac"] = rec["degen_rays"] / rays
    rec["ref_nodes_per_ray"] = rec["ref_nodes"] / rays
    rec["q_nodes_per_ray"] = rec["q_nodes"] / rays
    rec["ref_tris_per_ray"] = rec["ref_tris"] / rays
    rec["q_tris_per_ray"] = rec["q_tris"] / rays
    rec["node_inflation"] = rec["q_nodes"] / (rec["ref_nodes"] or 1)
    rec["tri_inflation"] = rec["q_tris"] / (rec["ref_tris"] or 1)

    # The figure of merit. BVH_CACHE_STUDY.md §2: a node fetch is not a node
    # visit -- both children of an interior node are fetched, so
    # fetches = 1 + 2*visits and cycles track VISITS. Charging a cycle per
    # fetch halves every rate, and is the mistake that makes ADR-0004's
    # estimate look wrong when it is right.
    ref_visits = (rec["ref_nodes"] - 1) / 2 if rec["ref_nodes"] > 1 else 0
    q_visits = (rec["q_nodes"] - 1) / 2 if rec["q_nodes"] > 1 else 0
    ref_cycles = ref_visits + rec["ref_tris"]
    q_cycles = q_visits + rec["q_tris"]
    rec["ref_cycles_per_ray"] = ref_cycles / rays
    rec["q_cycles_per_ray"] = q_cycles / rays
    rec["cycle_inflation"] = q_cycles / (ref_cycles or 1)
    return rec


def sweep(rows: list, label: str, scene: str, ray_class: str, stride: int, axis: str,
          values) -> list:
    """Vary one format field, hold the rest at BASE."""
    print(f"\n  {label}: {axis} over {list(values)}")
    got = []
    for val in values:
        fmt = dict(BASE)
        fmt[axis] = val
        rec = derive(run_quant(scene, ray_class, stride, **fmt))
        rec["sweep"] = axis
        rec["stride"] = stride
        rows.append(rec)
        got.append(rec)
        flag = "" if rec["false_miss"] == 0 and rec["wrong_surface"] == 0 else "  <-- LOSES GEOMETRY"
        print(
            f"    {axis}={val:<3} miss={rec['false_miss']:<5} farther={rec['wrong_surface']:<5}"
            f" nodes x{rec['node_inflation']:.3f} tris x{rec['tri_inflation']:.3f}"
            f" cycles x{rec['cycle_inflation']:.3f}"
            f" 1dsp={rec['one_dsp_per_multiply']}{flag}"
        )
    return got


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--stride", type=int, default=16,
                    help="measure every Nth ray (default 16; 4 for final numbers)")
    ap.add_argument("--no-vectors", action="store_true",
                    help="skip regenerating the RTL test vectors")
    args = ap.parse_args()

    if not QUANT.exists():
        raise SystemExit(f"missing {QUANT} -- run `make -C bvh` first")

    RESULTS.mkdir(parents=True, exist_ok=True)
    rows: list = []

    print(f"stride {args.stride}; base format {BASE}")

    # --- the inv_dir clamp ---------------------------------------------------
    # The one with a real optimum, and the reason is worth stating: below it the
    # drift term on a nearly-parallel axis unconstrains that axis, above it the
    # fractional bits lost off the 25-bit port inflate the per-axis EPS.
    for ray_class in ("primary", "bounce"):
        sweep(rows, f"sponza {ray_class}", "sponza", ray_class, args.stride,
              "invd_int", range(4, 15))

    # --- the coordinate width ------------------------------------------------
    # Above 15 the `diff` operand no longer fits the DSP's 18-bit B port, so a
    # multiply stops being one DSP. The sweep runs past that point deliberately:
    # what the extra bits would buy is exactly what the extra DSPs would cost.
    for ray_class in ("primary", "bounce"):
        sweep(rows, f"sponza {ray_class}", "sponza", ray_class, args.stride,
              "coord_w", range(10, 21))

    # --- the EPS margin ------------------------------------------------------
    # The per-axis EPS in bvh/quant.hpp is a derived bound, not a guess, so this
    # should sit at 0. Confirmed rather than assumed.
    sweep(rows, "sponza primary", "sponza", "primary", args.stride, "eps_ulp", [0, 1, 4])

    # --- a second scene ------------------------------------------------------
    # Sponza is the scene the verdict is about, but a format tuned on one scene
    # and never checked on another is a format tuned on one scene.
    for ray_class in ("primary", "bounce"):
        sweep(rows, f"bunny {ray_class}", "bunny", ray_class, args.stride,
              "invd_int", [7, 9, 11])

    # --- write ---------------------------------------------------------------
    fields = [
        "scene", "ray_class", "alpha", "sweep", "stride", "coord_w", "invd_int",
        "invd_frac", "t_frac", "t_int", "eps_ulp", "diff_w", "t_shift",
        "one_dsp_per_multiply", "grid_world_units", "box_clamped", "rays",
        "ref_hits", "false_miss", "false_miss_rate", "wrong_surface",
        "wrong_surface_rate", "extra_hit", "degen_rays", "degen_ray_frac",
        "origin_oor", "t_err_max_rel", "ref_nodes_per_ray", "q_nodes_per_ray",
        "ref_tris_per_ray", "q_tris_per_ray", "node_inflation", "tri_inflation",
        "ref_cycles_per_ray", "q_cycles_per_ray", "cycle_inflation",
    ]
    out = RESULTS / "bvh_quant.csv"
    with out.open("w", newline="") as fh:
        fh.write("# Fixed-point slab-test width sweep -- sim/bvh_quant_study.py\n")
        fh.write("# false_miss deletes geometry; cycle_inflation derates Mray/s one-for-one.\n")
        fh.write("# cycles/ray = interior_visits + tri_tests, and visits = (fetches-1)/2.\n")
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for rec in rows:
            w.writerow(rec)
    print(f"\nwrote {out}")

    # --- the recommendation --------------------------------------------------
    # Scored on the WORST ray class, not the best. Primary and bounce prefer
    # adjacent clamps, and a format chosen on primaries alone would be chosen
    # on the rays this project does not exist to trace.
    safe = [r for r in rows
            if r["scene"] == "sponza" and r["sweep"] == "invd_int"
            and r["false_miss"] == 0 and r["wrong_surface"] == 0]
    worst: dict = {}
    for r in safe:
        prev = worst.get(r["invd_int"])
        if prev is None or r["cycle_inflation"] > prev["cycle_inflation"]:
            worst[r["invd_int"]] = r
    if worst:
        best = min(worst.values(), key=lambda r: r["cycle_inflation"])
        print("\nlowest-cost safe point on sponza, scored on the worse ray class:")
        print(f"  coord_w={best['coord_w']} invd_int={best['invd_int']} "
              f"invd_frac={best['invd_frac']} t_frac={best['t_frac']} "
              f"eps_ulp={best['eps_ulp']}")
        print(f"  worst class is {best['ray_class']}: cycles/ray "
              f"{best['ref_cycles_per_ray']:.1f} -> {best['q_cycles_per_ray']:.1f} "
              f"(x{best['cycle_inflation']:.3f})")
        print(f"  one multiply = one DSP48E1: {bool(best['one_dsp_per_multiply'])}")
        print(f"  grid step {best['grid_world_units']} world units")

    lost = [r for r in rows if r["false_miss"] or r["wrong_surface"]]
    if lost:
        print(f"\n{len(lost)} configuration(s) lose geometry -- see false_miss / "
              "wrong_surface in the CSV. Those widths are not usable.")

    # --- vectors -------------------------------------------------------------
    if not args.no_vectors:
        VECTORS.parent.mkdir(parents=True, exist_ok=True)
        spec = SCENES["sponza"]
        cmd = [
            str(QUANT), "--scene", str(ASSETS / spec["obj"]), "--name", "sponza",
            "--camera", spec["camera"], "--stride", "997",
            "--emit-vectors", str(VECTORS),
        ]
        for key, val in BASE.items():
            cmd += [f"--{key.replace('_', '-')}", str(val)]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            sys.stderr.write(proc.stdout + proc.stderr)
            raise SystemExit("bvh/quant could not write the test vectors")
        print(f"\n{proc.stdout.strip()}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

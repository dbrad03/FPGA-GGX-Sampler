#!/usr/bin/env python3
"""Whether 720p30 is reachable on this die -- measured, before any BVH RTL.

docs/BVH_SCOPING.md scopes a traversal engine and then concedes, in §4, that
every throughput number in it assumes a perfect node cache. §3's table is
computed at `cycles_per_node ~= 1`; §4 admits an all-miss traversal is 100x
worse. ADR-0004's load-bearing figure -- ~5 Mray/s per traversal unit -- is an
estimate that "would have to be wrong by more than an order of magnitude" to
change the decision, and a 90% hit rate does exactly that.

So this measures the two numbers everything else is downstream of:

  * **nodes per ray**, on real scenes, with the front-to-back nearest-child
    traversal actual hardware would do, and
  * **the cache hit rate** as a function of size, associativity, line size, how
    much of the top of the tree is pinned in dedicated BRAM, and -- the one
    nobody budgets for -- how the accesses of many in-flight rays interleave.

And the question underneath both: primary rays are coherent, but the Lane
exists to feed **bounce** rays, which are not. If incoherence dominates, ray
sorting matters more than cache size, and that is an RTL decision worth making
now rather than after a 12-minute place-and-route says so.

This script drives `bvh/replay` and owns the CSVs; the LRU inner loop is C++
because a Python one would have forced subsampling the traces, and subsampling
rays changes the interleaving that is the whole measurement. See the header of
bvh/replay.cpp.

Prerequisites -- both cheap, and the first one is a correctness gate:

    make -C bvh verify     # BVH vs brute force; nothing here is valid without it
    make -C bvh traces     # ~3 GB into bvh/out/, gitignored

Then:

    python3 sim/bvh_cache_study.py

Writes sim/results/bvh_nodes_per_ray.csv, bvh_cache_hits.csv and
bvh_throughput.csv, all tracked.
"""

from __future__ import annotations

import csv
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
OUT = REPO / "bvh" / "out"
ASSETS = REPO / "bvh" / "assets"
REPLAY = REPO / "bvh" / "replay"
RESULTS = REPO / "sim" / "results"

# --- the die, from vivado/ggx_bd_2clk_Performance_Explore_util.rpt -----------
# 130 free BRAM tiles at 36 Kb each. This is the ceiling every cache size in
# the sweep is measured against, and 585 KB is all of it.
FREE_BRAM_TILES = 130
BRAM_TILE_BITS = 36 * 1024
FREE_BRAM_KB = FREE_BRAM_TILES * BRAM_TILE_BITS // 8 // 1024  # 585

CLOCK_HZ = 200e6          # PL clock the Lane closes at
TARGET_PIXELS = 1280 * 720
TARGET_FPS = 30
TARGET_RAYS = TARGET_PIXELS * TARGET_FPS   # 720p30 at 1 spp = 27.6 Mray/s
DSP_PER_UNIT = 38         # BVH_SCOPING.md §2, flagged there as an estimate
FREE_DSP = 141
UNITS_THAT_FIT = 3        # DSP-bound today; slices and BRAM may bind first

# DDR3 figures from BVH_SCOPING.md §4. The peak is the part's; the measured
# figure is what the S2MM write path actually reached (sw/c/ggx_bench.c), and
# it is quoted as a caution rather than used as the model -- a BVH engine reads
# through its own HP port, which nothing in this repo has exercised.
DDR3_PEAK_BPS = 4.26e9
DDR3_MEASURED_S2MM_BPS = 666e6

# §4 says a miss costs "100+ cycles" and does not measure it. Only used for the
# pessimistic no-latency-hiding bound below; the sweep shows latency is in fact
# hideable, so this constant does not carry the verdict.
MISS_PENALTY_CYCLES = 100

SCENES = {
    "bunny": ASSETS / "bunny.obj",
    "sponza": ASSETS / "sponza.obj",
}
RAY_TYPES = ["primary", "bounce_a010", "bounce_a035", "bounce_a080"]

# The headline configuration: everything free spent on one cache, 4-way, one
# node per line, 16 rays in flight, no pinning, image order.
HEADLINE = dict(kb=FREE_BRAM_KB, assoc=4, line=32, pin=0, order="scan", inflight=16)


# ---------------------------------------------------------------------------
# Driving the replay tool
# ---------------------------------------------------------------------------

def replay(scene, trace, rays, tag, **kw):
    """One `bvh/replay` invocation; returns its rows as dicts of ints/strs."""
    cmd = [str(REPLAY), "--scene", str(scene), "--trace", str(trace), "--rays", str(rays),
           "--tag", tag]
    for flag, key in (("--line", "line"), ("--kb", "kb"), ("--assoc", "assoc"),
                      ("--pin", "pin"), ("--order", "order"), ("--inflight", "inflight")):
        if key in kw:
            cmd += [flag, ",".join(str(v) for v in kw[key])]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f"replay failed ({proc.returncode}): {proc.stderr.strip()}")

    rows = []
    for rec in csv.DictReader(proc.stdout.splitlines()):
        for k, v in list(rec.items()):
            if k not in ("tag", "order"):
                rec[k] = int(v)
        rec["hit_rate"] = (rec["hits"] + rec["pinned_hits"]) / rec["accesses"]
        rec["miss_rate"] = rec["misses"] / rec["accesses"]
        rows.append(rec)
    return rows


def read_ray_rows(path):
    """The tracer's per-ray CSV: leading '#' provenance, then one header line."""
    with path.open() as fh:
        while fh.readline().startswith("#"):
            pass  # the first non-comment line is the column header; data follows
        return np.loadtxt(fh, delimiter=",", usecols=(3, 4, 5, 6),
                          dtype=[("nodes", "i4"), ("leaves", "i4"),
                                 ("tri_tests", "i4"), ("hit", "i4")])


# ---------------------------------------------------------------------------
# Self-checks -- the model gets audited before it gets believed
# ---------------------------------------------------------------------------

def self_check(rows, label):
    """Three properties any correct LRU model has. A failure here is fatal.

    The repo has a standing lesson about tests whose oracle cannot see the
    thing they claim to check, so these are stated as properties of the model
    rather than as a golden number to eyeball.
    """
    problems = []

    # 1. An unbounded fully-associative cache misses exactly once per distinct
    #    line: the compulsory misses and nothing else. This is the strong one.
    unbounded = [r for r in rows if r["cache_kb"] == 0]
    for r in unbounded:
        if r["misses"] != r["compulsory"]:
            problems.append(f"unbounded cache missed {r['misses']} != compulsory "
                            f"{r['compulsory']}")

    # 2. No cache of any size can beat the compulsory-miss floor.
    for r in rows:
        if r["misses"] < r["compulsory"]:
            problems.append(f"kb={r['cache_kb']} assoc={r['assoc']} missed {r['misses']} "
                            f"< compulsory {r['compulsory']} -- impossible")

    # 3. LRU has the stack property, so for a fully-associative cache the hit
    #    rate cannot fall as capacity grows. (Only checked for assoc=0: a
    #    set-associative cache genuinely can go backwards, and calling that a
    #    bug would be wrong.)
    fa = sorted((r for r in rows if r["assoc"] == 0 and r["cache_kb"] > 0
                 and r["pin_depth"] == 0),
                key=lambda r: (r["line_bytes"], r["order"], r["inflight"], r["cache_kb"]))
    for a, b in zip(fa, fa[1:]):
        same = (a["line_bytes"], a["order"], a["inflight"]) == \
               (b["line_bytes"], b["order"], b["inflight"])
        if same and b["hit_rate"] < a["hit_rate"] - 1e-12:
            problems.append(f"fully-assoc hit rate fell from {a['cache_kb']}KB "
                            f"({a['hit_rate']:.6f}) to {b['cache_kb']}KB ({b['hit_rate']:.6f})")

    if problems:
        print(f"\nSELF-CHECK FAILED for {label}:", file=sys.stderr)
        for p in problems:
            print(f"  {p}", file=sys.stderr)
        return False
    return True


# ---------------------------------------------------------------------------

def sweep_one(name, ray_type):
    """The four sweeps, as a cross rather than a full grid.

    A full product of size x assoc x line x pin x order x inflight is thousands
    of runs and answers nothing extra: each axis is being read against a fixed,
    plausible baseline, not against every other axis.
    """
    scene = SCENES[name]
    trace = OUT / f"{name}_{ray_type}.bin"
    rays = OUT / f"{name}_{ray_type}.csv"
    tag = f"{name}_{ray_type}"
    if not trace.exists():
        raise FileNotFoundError(f"{trace} -- run `make -C bvh traces` first")

    sizes = [0, 32, 64, 128, 256, FREE_BRAM_KB]
    rows = []
    # size x associativity
    rows += replay(scene, trace, rays, tag, line=[32], kb=sizes, assoc=[1, 2, 4, 8, 0],
                   pin=[0], order=["scan"], inflight=[16], **{})
    # size x line length -- does sibling adjacency buy prefetch for free?
    rows += replay(scene, trace, rays, tag, line=[64, 128], kb=sizes[1:], assoc=[4],
                   pin=[0], order=["scan"], inflight=[16])
    # scheduling: ray order x rays in flight
    rows += replay(scene, trace, rays, tag, line=[32], kb=[64, 256, FREE_BRAM_KB], assoc=[4],
                   pin=[0], order=["scan", "morton", "dirbin"], inflight=[1, 16, 64])
    # pinning the top K levels in dedicated BRAM -- §4's claim
    rows += replay(scene, trace, rays, tag, line=[32], kb=[64, 256, FREE_BRAM_KB], assoc=[4],
                   pin=[4, 8, 10, 12, 14], order=["scan"], inflight=[16])

    for r in rows:
        r["scene"] = name
        r["ray_type"] = ray_type

    # The sweeps overlap: the baseline config (585 KB, 4-way, 32 B, 16 in
    # flight, image order) is a member of three of them. Rather than arrange
    # the grids not to touch, keep the overlap and use it -- the same
    # configuration reached by different sweeps must produce the same counts,
    # and a disagreement would mean the stream construction is not order-
    # independent. Then collapse to one row each.
    seen, uniq, disagreements = {}, [], []
    for r in rows:
        key = (r["order"], r["inflight"], r["line_bytes"], r["cache_kb"], r["assoc"],
               r["pin_depth"])
        prev = seen.get(key)
        if prev is None:
            seen[key] = r
            uniq.append(r)
        elif (prev["hits"], prev["misses"], prev["accesses"]) != \
             (r["hits"], r["misses"], r["accesses"]):
            disagreements.append(f"{key}: {prev['hits']}/{prev['misses']} vs "
                                 f"{r['hits']}/{r['misses']}")
    if disagreements:
        raise RuntimeError(f"{name}/{ray_type}: replay is not deterministic across sweeps:\n  "
                           + "\n  ".join(disagreements))
    return uniq


def pick(rows, **kw):
    """The single row matching every key; raises rather than silently guessing."""
    hits = [r for r in rows if all(r[k] == v for k, v in kw.items())]
    if len(hits) != 1:
        raise KeyError(f"{len(hits)} rows match {kw}")
    return hits[0]


def main() -> int:
    if not REPLAY.exists():
        print("bvh/replay not built -- run `make -C bvh`", file=sys.stderr)
        return 1
    RESULTS.mkdir(parents=True, exist_ok=True)

    # --- nodes per ray ------------------------------------------------------
    dist_rows = []
    for name in SCENES:
        for rt in RAY_TYPES:
            path = OUT / f"{name}_{rt}.csv"
            if not path.exists():
                print(f"missing {path} -- run `make -C bvh traces`", file=sys.stderr)
                return 1
            d = read_ray_rows(path)
            n = d["nodes"].astype(np.float64)
            dist_rows.append({
                "scene": name, "ray_type": rt, "rays": len(n),
                "hit_frac": f"{d['hit'].mean():.4f}",
                "nodes_mean": f"{n.mean():.2f}",
                "nodes_p50": f"{np.percentile(n, 50):.1f}",
                "nodes_p95": f"{np.percentile(n, 95):.1f}",
                "nodes_p99": f"{np.percentile(n, 99):.1f}",
                "nodes_max": int(n.max()),
                "leaves_mean": f"{d['leaves'].mean():.2f}",
                "tri_tests_mean": f"{d['tri_tests'].mean():.2f}",
            })
            print(f"  {name:7s} {rt:12s} {n.mean():7.1f} nodes/ray  "
                  f"p95 {np.percentile(n, 95):6.0f}  hit {d['hit'].mean():5.1%}")

    with (RESULTS / "bvh_nodes_per_ray.csv").open("w", newline="") as fh:
        fh.write("# Nodes fetched per ray, front-to-back nearest-child traversal, leaf size 4.\n")
        fh.write("# A node FETCH, not a node visit: an interior node's two children are both\n")
        fh.write("# fetched and slab-tested, so this is ~2x the 'nodes visited' figure usually\n")
        fh.write("# quoted in the literature, and it is the number hardware pays for.\n")
        fh.write("# Produced by bvh/trace; see docs/BVH_CACHE_STUDY.md.\n")
        w = csv.DictWriter(fh, fieldnames=list(dist_rows[0]))
        w.writeheader()
        w.writerows(dist_rows)

    # --- cache sweep --------------------------------------------------------
    # --reuse-sweep re-reads the previous bvh_cache_hits.csv instead of
    # replaying. Strictly for iterating on the throughput model below, which is
    # where the thinking is; the sweep itself is ~3 minutes and deterministic.
    #
    # hit_rate/miss_rate are recomputed from the integer counts rather than
    # parsed from the CSV's 6-decimal columns. Reading the rounded rates back
    # moved the derived bandwidth figures in the 4th significant figure, which
    # looked like nondeterminism in the replay and was not.
    reuse = "--reuse-sweep" in sys.argv
    hits_csv = RESULTS / "bvh_cache_hits.csv"
    all_rows = []
    if reuse and hits_csv.exists():
        print(f"\nreusing {hits_csv.name} (--reuse-sweep) -- NOT re-measuring")
        with hits_csv.open() as fh:
            for rec in csv.DictReader(l for l in fh if not l.startswith("#")):
                for k, v in rec.items():
                    if k not in ("scene", "ray_type", "order", "hit_rate", "miss_rate"):
                        rec[k] = int(v)
                rec["hit_rate"] = (rec["hits"] + rec["pinned_hits"]) / rec["accesses"]
                rec["miss_rate"] = rec["misses"] / rec["accesses"]
                all_rows.append(rec)
    else:
        print("\ncache sweep (this is the slow part) ...")
        ok = True
        for name in SCENES:
            for rt in RAY_TYPES:
                print(f"  {name}/{rt}")
                rows = sweep_one(name, rt)
                ok &= self_check(rows, f"{name}/{rt}")
                all_rows += rows
        if not ok:
            print("\nself-checks failed -- no numbers written", file=sys.stderr)
            return 1
        print("  self-checks passed: unbounded == compulsory, no sub-compulsory row, "
              "fully-assoc monotonic in size,\n"
              "  and overlapping sweeps agree on every shared configuration")

    fields = ["scene", "ray_type", "order", "inflight", "line_bytes", "cache_kb", "assoc",
              "pin_depth", "accesses", "pinned_hits", "hits", "misses", "compulsory",
              "pinned_bytes", "hit_rate", "miss_rate"]
    # Under --reuse-sweep these rows came straight back out of this file, so
    # rewriting them would only round them. Leave it alone.
    if not reuse:
        with hits_csv.open("w", newline="") as fh:
            fh.write(f"# Trace-driven LRU node-cache hit rate. {FREE_BRAM_KB} KB is the whole\n")
            fh.write(f"# free BRAM budget ({FREE_BRAM_TILES} tiles): a ceiling, not a proposal.\n")
            fh.write("# cache_kb=0 is an unbounded cache: its misses ARE the compulsory misses.\n")
            fh.write("# pin_depth K keeps nodes above depth K in dedicated BRAM (pinned_bytes),\n")
            fh.write("# outside the cache; those accesses count as pinned_hits. NOTE that a\n")
            fh.write("# pinned row spends pinned_bytes ON TOP of cache_kb -- to compare against\n")
            fh.write("# an unpinned row fairly, hold (cache_kb + pinned_bytes) equal.\n")
            fh.write("# Produced by sim/bvh_cache_study.py from bvh/replay.\n")
            w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
            w.writeheader()
            for r in all_rows:
                r = dict(r)
                r["hit_rate"] = f"{r['hit_rate']:.6f}"
                r["miss_rate"] = f"{r['miss_rate']:.6f}"
                w.writerow(r)

    # --- what it means ------------------------------------------------------
    # Three ceilings, and the achievable rate is the lowest of them. Getting
    # this model right matters more than any single measurement above, because
    # the first two corrections move the answer by ~2x and ~10x respectively.
    #
    # COMPUTE. Cycles track node *visits*, not node fetches. BVH_SCOPING.md §2
    # budgets a slab test that does "2 boxes in parallel" (12 multiplies, 12
    # DSP), so an interior node's two children are fetched and tested in one
    # cycle. The tracer counts fetches, so interior visits = (fetches - 1) / 2.
    # Möller-Trumbore is budgeted pipelined, one triangle per cycle. Charging a
    # cycle per fetch -- which is what a naive reading of the trace gives --
    # roughly halves the answer, and it is why ADR-0004's ~5 Mray/s estimate
    # looks wrong at first glance when it is very nearly right.
    #
    # BANDWIDTH. Every miss pulls one line from DDR. This is the ceiling that
    # actually binds, and unlike a latency constant it is grounded in a figure
    # this repo has measured.
    #
    # LATENCY, un-hidden. The pessimistic bound: a miss stalls the unit. The
    # sweep shows this is the wrong model -- 64 rays in flight costs ~1e-5 of
    # hit rate at 585 KB, so a design with enough rays resident hides the
    # latency and pays the bandwidth instead. Reported to show the gap between
    # the two, not because it is the expected operating point.
    tp_rows = []
    for name in SCENES:
        for rt in RAY_TYPES:
            d = next(x for x in dist_rows if x["scene"] == name and x["ray_type"] == rt)
            fetches = float(d["nodes_mean"])
            tri = float(d["tri_tests_mean"])
            interior = (fetches - 1.0) / 2.0
            rows = [r for r in all_rows if r["scene"] == name and r["ray_type"] == rt]

            for order in ("scan", "dirbin"):
                row = pick(rows, cache_kb=HEADLINE["kb"], assoc=HEADLINE["assoc"],
                           line_bytes=HEADLINE["line"], pin_depth=HEADLINE["pin"],
                           order=order, inflight=HEADLINE["inflight"])

                # Compute is PER UNIT. Bandwidth is a SYSTEM ceiling -- every
                # unit shares the one DDR controller -- so the two are not
                # directly comparable and must not be min()'d as if they were.
                compute_cycles = interior + tri
                r_compute_unit = CLOCK_HZ / compute_cycles

                misses_per_ray = fetches * row["miss_rate"]
                bytes_per_ray = misses_per_ray * HEADLINE["line"]
                r_bw_system = DDR3_PEAK_BPS / bytes_per_ray if bytes_per_ray else float("inf")

                r_latency_unit = CLOCK_HZ / (compute_cycles +
                                             misses_per_ray * MISS_PENALTY_CYCLES)

                # What the 3 units that fit actually deliver together.
                total = min(r_compute_unit * UNITS_THAT_FIT, r_bw_system)
                # Units needed for the target, and whether bandwidth even
                # permits the target at any unit count.
                need = math.ceil(TARGET_RAYS / r_compute_unit)
                gb_s_target = bytes_per_ray * TARGET_RAYS / 1e9
                tp_rows.append({
                    "scene": name, "ray_type": rt, "order": order,
                    "node_fetches_per_ray": f"{fetches:.2f}",
                    "interior_visits_per_ray": f"{interior:.2f}",
                    "tri_tests_per_ray": f"{tri:.2f}",
                    "miss_rate": f"{row['miss_rate']:.6f}",
                    "misses_per_ray": f"{misses_per_ray:.3f}",
                    "bytes_per_ray": f"{bytes_per_ray:.1f}",
                    "mray_s_per_unit_compute": f"{r_compute_unit / 1e6:.3f}",
                    "mray_s_per_unit_nolatencyhide": f"{r_latency_unit / 1e6:.3f}",
                    "mray_s_system_bandwidth": f"{r_bw_system / 1e6:.3f}",
                    "units_for_720p30": need,
                    "units_fit_today": UNITS_THAT_FIT,
                    "gb_s_at_720p30": f"{gb_s_target:.3f}",
                    "bandwidth_permits_720p30":
                        "yes" if gb_s_target <= DDR3_PEAK_BPS / 1e9 else "no",
                    "mray_s_with_3_units": f"{total / 1e6:.3f}",
                    "binding_limit_at_3_units":
                        "compute" if r_compute_unit * UNITS_THAT_FIT <= r_bw_system
                        else "bandwidth",
                    "fps_720p_3_units": f"{total / TARGET_PIXELS:.1f}",
                    "fps_360p_3_units": f"{total / (640 * 360):.1f}",
                })

    with (RESULTS / "bvh_throughput.csv").open("w", newline="") as fh:
        fh.write(f"# Achievable rate = min(compute, bandwidth). Target: 1280x720x30 at 1 spp\n")
        fh.write(f"# = {TARGET_RAYS/1e6:.1f} Mray/s.\n")
        fh.write("#\n")
        fh.write("# compute:   clock / (interior_visits + tri_tests). Interior visits, NOT node\n")
        fh.write("#            fetches: BVH_SCOPING.md §2 budgets a 2-box-parallel slab test, so\n")
        fh.write("#            both children cost one cycle. interior = (fetches - 1) / 2.\n")
        fh.write(f"# bandwidth: {DDR3_PEAK_BPS/1e9:.2f} GB/s DDR3 peak / (misses_per_ray * line).\n")
        fh.write("#            This is a SYSTEM ceiling shared by every unit -- do NOT compare\n")
        fh.write("#            it against the per-unit compute rate as if they were the same\n")
        fh.write("#            quantity. For scale, the measured S2MM path reached "
                 f"{DDR3_MEASURED_S2MM_BPS/1e6:.0f} MB/s,\n")
        fh.write("#            so treat the peak as generous; the BVH read port is unexercised.\n")
        fh.write("# per_unit_nolatencyhide is the pessimistic no-latency-hiding case at "
                 f"{MISS_PENALTY_CYCLES} cycles/miss.\n")
        fh.write("#            NOT used for the verdict: the sweep shows 64 rays in flight cost\n")
        fh.write("#            ~1e-5 of hit rate, so the latency is hideable and bandwidth binds.\n")
        fh.write("#\n")
        fh.write(f"# Cache: {FREE_BRAM_KB} KB (all {FREE_BRAM_TILES} free BRAM tiles), "
                 f"{HEADLINE['assoc']}-way, {HEADLINE['line']} B lines,\n")
        fh.write(f"# no pinning, {HEADLINE['inflight']} rays in flight. 'order' is the ray "
                 "admission order:\n")
        fh.write("# scan = image order, dirbin = sorted by direction octant then Morton.\n")
        fh.write(f"# {UNITS_THAT_FIT} units fit today ({DSP_PER_UNIT} DSP each against "
                 f"{FREE_DSP} free) -- that DSP figure is §2's ESTIMATE, not a measurement.\n")
        w = csv.DictWriter(fh, fieldnames=list(tp_rows[0]))
        w.writeheader()
        w.writerows(tp_rows)

    print("\n585 KB / 4-way / 32 B lines. Mray/s per unit is compute; bandwidth is shared:")
    print(f"  {'scene':7s} {'ray type':12s} {'order':7s} {'/unit':>7s} "
          f"{'sysBW':>9s} {'units':>6s} {'GB/s@tgt':>9s} {'BWok':>5s} "
          f"{'3u tot':>7s} {'720p':>6s} {'360p':>6s}")
    for r in tp_rows:
        print(f"  {r['scene']:7s} {r['ray_type']:12s} {r['order']:7s} "
              f"{r['mray_s_per_unit_compute']:>7s} {r['mray_s_system_bandwidth']:>9s} "
              f"{r['units_for_720p30']:>6d} {r['gb_s_at_720p30']:>9s} "
              f"{r['bandwidth_permits_720p30']:>5s} {r['mray_s_with_3_units']:>7s} "
              f"{r['fps_720p_3_units']:>6s} {r['fps_360p_3_units']:>6s}")

    print(f"\nwrote {RESULTS}/bvh_{{nodes_per_ray,cache_hits,throughput}}.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

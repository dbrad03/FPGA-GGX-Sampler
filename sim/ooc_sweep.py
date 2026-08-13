#!/usr/bin/env python3
"""Measure one module out of context, across implementation directives.

Drives sim/ooc_module.tcl and appends rows to sim/results/<top>_ooc.csv.

WHY A SWEEP AND NOT A RUN. This project has it recorded that implementation
strategy is load-bearing rather than a tuning knob: the same netlist went from
-0.234 to +0.035 ns between two strategies, and a fixed-strategy comparison
once carried a +/-0.14 ns artefact that was read as an RTL delta. So a single
number here would not be this block's cost, it would be this block's cost under
one arbitrary choice. Sweep before editing RTL and again after.

WHAT THESE NUMBERS ARE. They SIZE the block -- DSP, LUT, FF, slices, CARRY4 --
which is what docs/BVH_SCOPING.md §2's estimated table needs. They do NOT say
it closes. The same RTL elsewhere in this project measured -0.097 ns out of
context and -2.083 ns in it, and the Oct32 encoder was integrated on a -0.282
OOC number and turned out to be -2.154 and the design's worst path. Never quote
a WNS from this file without saying which it is.

    python3 sim/ooc_sweep.py axis_bvh_slab2
    python3 sim/ooc_sweep.py axis_bvh_slab2 --note "after the ceil fold"
    python3 sim/ooc_sweep.py axis_bvh_slab2 --only default

Each configuration is a full synth + place + route, about two minutes for a
block this size. Runs land in sim/ooc_runs/<top>/<directives>/ with their
reports and a routed checkpoint, so a follow-up question about a netlist costs
a checkpoint reopen rather than another run.
"""

from __future__ import annotations

import argparse
import csv
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent
REPO = SIM_DIR.parent
TCL = SIM_DIR / "ooc_module.tcl"
RESULTS = SIM_DIR / "results"
RUNS = SIM_DIR / "ooc_runs"

#: Printed by ooc_module.tcl once the whole flow has run. Vivado exits 0 after
#: plenty of failures that matter, so this and not the exit status is the check.
DONE = "OOC_MODULE_DONE"

#: (synth, place, route). "default" means the tool's own default directive.
#:
#: FewerCarryChains is in the list on purpose rather than for completeness: the
#: first measurement of axis_bvh_slab2 put 8 CARRY4 in an 11-level path off a
#: DSP output, so whether the tool can be told to build that differently is a
#: question with an answer rather than a shot in the dark.
DIRECTIVES = [
    ("default", "default", "default"),
    ("PerformanceOptimized", "Explore", "Explore"),
    ("default", "ExtraNetDelay_high", "Explore"),
    ("AlternateRoutability", "Explore", "NoTimingRelaxation"),
    ("FewerCarryChains", "Explore", "Explore"),
]

#: key -> parser. Order is the column order in the CSV.
METRICS = {
    "top": str,
    "synth_directive": str,
    "place_directive": str,
    "route_directive": str,
    "wns": float,
    "tns": float,
    "failing_endpoints": int,
    "total_endpoints": int,
    "whs": float,
    "dsp": int,
    "lut": int,
    "ff": int,
    "slice": int,
    "bram": float,
    "carry4": int,
}


def git_sha() -> tuple[str, bool]:
    def run(*args):
        return subprocess.run(["git", *args], cwd=REPO, capture_output=True,
                              text=True).stdout.strip()
    sha = run("rev-parse", "--short", "HEAD") or "unknown"
    dirty = bool(run("status", "--porcelain"))
    return sha, dirty


def run_one(top: str, directives: tuple[str, str, str]) -> dict:
    run_dir = RUNS / top / "-".join(directives)
    if run_dir.exists():
        shutil.rmtree(run_dir)
    run_dir.mkdir(parents=True)

    # Modules that $readmemh resolve their ROMs against the CWD, and runs get
    # their own directory. Stage every .mem so a module that needs one finds it
    # -- Vivado only WARNS on a missing $readmem file, then constant-folds the
    # ROM away and reports a perfectly plausible WNS for a lighter design.
    for mem in SIM_DIR.glob("*.mem"):
        shutil.copy2(mem, run_dir / mem.name)

    cmd = ["vivado", "-mode", "batch", "-notrace", "-source", str(TCL),
           "-tclargs", top, *directives]
    log = run_dir / "vivado.log"
    with log.open("w") as fh:
        proc = subprocess.run(cmd, cwd=run_dir, stdout=fh,
                              stderr=subprocess.STDOUT, check=False)

    text = log.read_text(errors="replace")
    if DONE not in text:
        tail = "\n".join(text.splitlines()[-40:])
        raise SystemExit(
            f"{'-'.join(directives)}: Vivado did not reach {DONE} "
            f"(exit {proc.returncode}). Tail of {log}:\n{tail}"
        )

    got = {}
    for line in text.splitlines():
        parts = line.split(None, 2)
        if len(parts) == 3 and parts[0] == "GGXMETRIC" and parts[1] in METRICS:
            got[parts[1]] = METRICS[parts[1]](parts[2])

    missing = set(METRICS) - set(got)
    if missing:
        raise SystemExit(f"{'-'.join(directives)}: metrics missing from the log: "
                         f"{sorted(missing)}")
    return got


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("top", help="module to measure; must be in sim/sources.py")
    ap.add_argument("--note", default="", help="recorded with every row")
    ap.add_argument("--only", default=None,
                    help="run just the configuration whose synth directive is this")
    args = ap.parse_args()

    if not TCL.exists():
        raise SystemExit(f"missing {TCL}")
    RESULTS.mkdir(parents=True, exist_ok=True)

    configs = DIRECTIVES
    if args.only:
        configs = [d for d in DIRECTIVES if d[0] == args.only]
        if not configs:
            raise SystemExit(f"no configuration with synth directive {args.only!r}")

    sha, dirty = git_sha()
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    rows = []
    for directives in configs:
        label = "-".join(directives)
        print(f"[{len(rows)+1}/{len(configs)}] {args.top}: {label} ...", flush=True)
        rec = run_one(args.top, directives)
        rec.update(commit=sha, dirty=dirty, date=stamp, note=args.note)
        rows.append(rec)
        print(f"    WNS {rec['wns']:+.3f}  TNS {rec['tns']:+.3f}  "
              f"failing {rec['failing_endpoints']}/{rec['total_endpoints']}  "
              f"DSP {rec['dsp']}  LUT {rec['lut']}  FF {rec['ff']}  "
              f"slice {rec['slice']}  CARRY4 {rec['carry4']}", flush=True)

    out = RESULTS / f"{args.top}_ooc.csv"
    fields = ["commit", "dirty", "date", *METRICS, "note"]
    exists = out.exists()
    with out.open("a", newline="") as fh:
        if not exists:
            fh.write("# Out-of-context synth + place + route at 5 ns, no phys_opt.\n")
            fh.write("# These numbers SIZE the block. They do NOT say it closes:\n")
            fh.write("# the same RTL in this project read -0.097 OOC and -2.083 in context.\n")
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        if not exists:
            w.writeheader()
        for rec in rows:
            w.writerow(rec)
    print(f"\nwrote {len(rows)} row(s) to {out}")

    # Resources are a property of the netlist and should be near-identical
    # across directives; a big move means a directive changed the design, not
    # just its placement, and the comparison is not the one being claimed.
    dsps = {r["dsp"] for r in rows}
    if len(dsps) > 1:
        print(f"NOTE: DSP count varies across directives: {sorted(dsps)} -- the "
              "directives are building different netlists, not just placing one "
              "differently.")

    best = max(rows, key=lambda r: r["wns"])
    print(f"\nbest WNS {best['wns']:+.3f} ns at "
          f"{best['synth_directive']}/{best['place_directive']}/{best['route_directive']}")
    print(f"  DSP {best['dsp']}  LUT {best['lut']}  FF {best['ff']}  "
          f"slice {best['slice']}  BRAM {best['bram']}  CARRY4 {best['carry4']}")
    print("  Out of context. This sizes the block; it does not say it closes.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

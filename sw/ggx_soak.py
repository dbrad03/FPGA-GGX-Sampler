#!/usr/bin/env python3
"""Does 200 MHz hold up over hours, or only over the 30 seconds we measured it?

WHY THIS EXISTS. The datapath clock was raised from 166.667 to 200 MHz on the
strength of a bit-identical payload and a design that closes at +0.021 ns. Both
are real, but both are *instantaneous*: they say the design was correct in a cool
room over a few hundred transfers. 0.021 ns is 0.4% of a 5 ns period, which is
thin enough that temperature drift is a live question rather than a pedantic one.

A soak answers the question that a single PASS cannot: does it STAY correct once
the die has heated up and stayed hot?

WHAT IS RECORDED, per iteration:
- bit-exactness against `sim/baselines/ggx_control_oct32.txt`, the same 480
  Samples and the same comparison `sw/ggx_correctness.py` uses. This is the
  instrument that matters: a marginal path fails by producing a wrong Sample.
- die temperature from the XADC, because a failure at hour 4 and 68 C is a
  different finding from a failure at hour 4 and 42 C, and without the
  temperature the run cannot distinguish them;
- the achieved datapath frequency, RE-READ FROM THE SLCR EVERY ITERATION rather
  than cached at startup, so a divider that got reprogrammed underneath the run
  is visible instead of being assumed away.

`loop_msps` is NOT a rate measurement and must not be read as one. These are
480-Sample Commands issued through PYNQ, so each iteration is dominated by ~450
us of Python per transfer and the column sits near 0.3 MSample/s regardless of
what the PL is doing. A 20% clock change would be entirely invisible in it. It is
a liveness/regression check on the host loop, nothing more -- the datapath rate
is `sw/ggx_c_bench.py`'s job, and the clock's own value is `dpath_mhz` above.

Every iteration is a CSV row flushed and fsynced immediately. This board has
already been rebooted twice by clock experiments; a soak whose results only exist
in memory is a soak that reports nothing the one time it finds something.

FAILURE IS THE POINT, so it does not stop on one. A single mismatch at hour 3
followed by 40 clean hours is a marginal-timing signature; stopping at the first
one would hide the rate. The exit status reports whether any iteration failed.

    sudo -E .../python3 sw/ggx_soak.py <bit> [hours] [--fclk1-div N]

Defaults to 12 hours. Run it under nohup -- ssh will not survive that.
"""
import csv
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from ggx_common import banner, bitfile_from_argv, REPO
import ggx_fclk
from ggx_driver import GgxLane

FIELDS = [
    "iter", "utc", "elapsed_s", "temp_c", "dpath_mhz", "infra_mhz",
    "samples", "bit_exact", "n_diff", "first_diff", "loop_msps", "error",
]

# Zynq XADC on-die temperature, exposed by the xilinx-xadc iio driver. Offsets
# and scale are read from sysfs rather than hardcoded: the raw counts are
# meaningless without them and they differ between kernels.
XADC_GLOB = "/sys/bus/iio/devices/iio:device*/in_temp0_{}"


def die_temp_c():
    """On-die temperature, or None if the XADC is not exposed on this image."""
    import glob
    try:
        raw_p = glob.glob(XADC_GLOB.format("raw"))
        if not raw_p:
            return None
        base = raw_p[0][: -len("raw")]
        raw = float(Path(base + "raw").read_text().strip())
        offset = float(Path(base + "offset").read_text().strip())
        scale = float(Path(base + "scale").read_text().strip())
        return round((raw + offset) * scale / 1000.0, 2)
    except Exception:                                        # noqa: BLE001
        return None


def main():
    bit = bitfile_from_argv(sys.argv)
    hours = 12.0
    for a in sys.argv[2:]:
        if not a.startswith("-"):
            try:
                hours = float(a)
            except ValueError:
                pass

    from ggx_command import golden_commands
    from harness import Sample, baseline_diff, parse_baseline

    golden_path = REPO / "sim" / "baselines" / "ggx_control_oct32.txt"
    expected = parse_baseline(golden_path.read_text())
    commands = golden_commands()

    outdir = REPO / "sw" / "results"
    outdir.mkdir(exist_ok=True)

    with GgxLane(bit) as lane:
        banner(f"SOAK -- {hours:g} h of bit-exactness at the achieved clock",
               lane.manifest)
        dpath = lane.fclk_achieved[1]
        infra = lane.fclk_achieved[0]
        print(f"  clocks: infra {infra:.3f} MHz, datapath {dpath:.3f} MHz")
        t0 = die_temp_c()
        print(f"  die temperature at start: "
              f"{'unavailable (no XADC in sysfs)' if t0 is None else f'{t0} C'}")
        print(f"  baseline: {golden_path.name}, {len(expected)} Samples\n")

        csv_path = outdir / f"soak__{lane.manifest['tag']}__{dpath:.0f}MHz.csv"
        fh = open(csv_path, "w", newline="")
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()

        start = time.time()
        deadline = start + hours * 3600
        it = 0
        failures = 0
        while time.time() < deadline:
            it += 1
            row = {"iter": it, "utc": datetime.now(timezone.utc).isoformat(),
                   "elapsed_s": round(time.time() - start, 1),
                   "temp_c": die_temp_c(), "error": ""}
            # Re-read, not cached: the point is to catch a divider that moved.
            now = ggx_fclk.achieved()
            row["dpath_mhz"] = round(now[1], 3)
            row["infra_mhz"] = round(now[0], 3)
            try:
                samples, t_ns = [], 0
                for burst, cmd in enumerate(commands):
                    r = lane.run_command(cmd)
                    r.require_ok(f"soak iter {it} burst {burst}")
                    t_ns += r.wall_ns
                    for idx, word in enumerate(r.words.tolist()):
                        samples.append(Sample(burst, idx, int(word),
                                              1 if idx == cmd.samples - 1 else 0))
                diffs = baseline_diff(expected, samples)
                row["samples"] = len(samples)
                row["bit_exact"] = int(not diffs)
                row["n_diff"] = len(diffs)
                row["first_diff"] = str(diffs[0])[:120] if diffs else ""
                row["loop_msps"] = round(len(samples) * 1000.0 / t_ns, 2) if t_ns else ""
                if diffs:
                    failures += 1
                    print(f"  [iter {it}, {row['elapsed_s']:.0f}s, "
                          f"{row['temp_c']} C] *** {len(diffs)} MISMATCHES *** "
                          f"{row['first_diff']}", flush=True)
            except Exception as e:                            # noqa: BLE001
                failures += 1
                row["bit_exact"] = 0
                row["error"] = f"{type(e).__name__}: {e}"[:200]
                print(f"  [iter {it}, {row['elapsed_s']:.0f}s] *** {row['error']} ***",
                      flush=True)

            w.writerow({k: row.get(k, "") for k in FIELDS})
            fh.flush()
            os.fsync(fh.fileno())

            if it % 200 == 0:
                print(f"  [iter {it}] {row['elapsed_s']:.0f}s elapsed, "
                      f"{row['temp_c']} C, {failures} failures so far", flush=True)
            time.sleep(0.05)

        fh.close()
        elapsed = time.time() - start
        print(f"\n{it} iterations over {elapsed/3600:.2f} h at "
              f"{dpath:.3f} MHz datapath: {failures} failed")
        print(f"wrote {csv_path}")
        if failures:
            print("*** NOT CLEAN -- read the CSV before trusting this clock ***")
        sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()

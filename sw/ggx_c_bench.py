#!/usr/bin/env python3
"""Drive sw/c/ggx_bench.c: allocate the buffers, hand it physical addresses.

The C side owns only the timing loop. CMA allocation stays here because PYNQ
owns the allocator, and correctness is re-checked here afterwards so the C
benchmark cannot pass by doing nothing.
"""
import re
import subprocess
import sys

import numpy as np

from ggx_common import banner, bitfile_from_argv, result_path, write_rows, REPO
from ggx_driver import GgxLane

FIELDS = ["n", "iters", "min_us", "p50_us", "p99_us", "max_us",
          "dpath_mhz", "infra_mhz", "theoretical_us", "duty_pct", "e2e_msps",
          "payload_nonzero", "distinct_first_1000"]

def main():
    bit = bitfile_from_argv(sys.argv)
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 65536
    iters = int(sys.argv[3]) if len(sys.argv) > 3 else 200
    from ggx_command import Command, _tkeep_view

    with GgxLane(bit, max_samples=n) as lane:
        banner("C DATAPATH BENCHMARK", lane.manifest)
        n = min(n, lane.max_samples)
        cmd = Command(n - 1, 0xC0DE, _tkeep_view(), 0.37)
        lane._cmd[:] = np.frombuffer(
            np.array(cmd.beats(), dtype="<u8").tobytes(), dtype=np.uint8)
        lane._out[:] = 0

        dma_phys = lane.ol.ip_dict["axi_dma_0"]["phys_addr"]
        exe = REPO / "sw" / "c" / "ggx_bench"
        args = [str(exe), hex(dma_phys), hex(lane._cmd.physical_address),
                hex(lane._out.physical_address), str(n), str(iters)]
        print("  " + " ".join(args) + "\n")
        r = subprocess.run(args, capture_output=True, text=True)
        print(r.stdout, end="")
        if r.stderr:
            print("stderr:", r.stderr, end="")
        if r.returncode != 0:
            sys.exit(r.returncode)

        # The C loop never inspects the payload, so verify it here: a benchmark
        # that measures a DMA doing nothing is arbitrarily fast.
        lane._out.invalidate()
        words = np.array(lane._out[:n])
        nz = int((words != 0).sum())
        distinct = len(set(words[:1000].tolist()))
        print(f"\n  payload check: {nz}/{n} non-zero, "
              f"{distinct} distinct in the first 1000")
        if nz == 0:
            print("  *** the buffer is all zero: the C loop measured a DMA that "
                  "wrote nothing, and its timings mean nothing ***")
            sys.exit(1)

        # ------------------------------------------------------------------
        # Record it. This script used to only PRINT, which is why 197.0
        # MSample/s lived in a commit message and docs/archive/handoff.md while every
        # other board number was in sw/results/ with its manifest attached.
        #
        # The duty and rate below are recomputed here rather than scraped from
        # the C output: ggx_bench.c hardcodes "streaming at 200 MSample/s",
        # which is an ASSUMED clock, and an assumed clock is the exact error
        # that cost this project 19.8% of throughput and a campaign of
        # experiments against a DDR bottleneck that did not exist. The Lane is
        # verified at II=1 (sim/test_lane_ii.py), so the theoretical time is
        # n / <achieved datapath clock>, read from the SLCR dividers.
        # ------------------------------------------------------------------
        m = re.search(r"min\s+([\d.]+)\s*us\s+p50\s+([\d.]+)\s*us\s+"
                      r"p99\s+([\d.]+)\s*us\s+max\s+([\d.]+)\s*us", r.stdout)
        if not m:
            print("  *** could not parse the C timing line; no CSV written ***")
            sys.exit(1)
        t_min, t_p50, t_p99, t_max = (float(g) for g in m.groups())

        # {fclk_index: MHz}, not a tuple -- unpacking it yields the KEYS.
        infra_mhz = lane.fclk_achieved[0]
        dpath_mhz = lane.fclk_achieved[1]
        theoretical_us = n / dpath_mhz          # II=1: one Sample per clock
        duty_pct = 100.0 * theoretical_us / t_p50
        e2e_msps = n / t_p50                    # Samples/us == MSample/s

        print(f"\n  achieved clocks : {infra_mhz:.3f} MHz infra / "
              f"{dpath_mhz:.3f} MHz datapath")
        print(f"  against ACHIEVED: {theoretical_us:.1f} us theoretical, "
              f"duty {duty_pct:.1f}% -> {e2e_msps:.1f} MSample/s")

        write_rows(
            result_path(lane.manifest, "c_bench"), FIELDS,
            [{"n": n, "iters": iters,
              "min_us": f"{t_min:.2f}", "p50_us": f"{t_p50:.2f}",
              "p99_us": f"{t_p99:.2f}", "max_us": f"{t_max:.2f}",
              "dpath_mhz": f"{dpath_mhz:.3f}", "infra_mhz": f"{infra_mhz:.3f}",
              "theoretical_us": f"{theoretical_us:.1f}",
              "duty_pct": f"{duty_pct:.1f}", "e2e_msps": f"{e2e_msps:.1f}",
              "payload_nonzero": nz, "distinct_first_1000": distinct}],
            lane.manifest)

if __name__ == "__main__":
    main()

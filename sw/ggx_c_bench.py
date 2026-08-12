#!/usr/bin/env python3
"""Drive sw/c/ggx_bench.c: allocate the buffers, hand it physical addresses.

The C side owns only the timing loop. CMA allocation stays here because PYNQ
owns the allocator, and correctness is re-checked here afterwards so the C
benchmark cannot pass by doing nothing.
"""
import subprocess
import sys

import numpy as np

from ggx_common import banner, bitfile_from_argv, REPO
from ggx_driver import GgxLane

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
        print(f"\n  payload check: {nz}/{n} non-zero, "
              f"{len(set(words[:1000].tolist()))} distinct in the first 1000")
        if nz == 0:
            print("  *** the buffer is all zero: the C loop measured a DMA that "
                  "wrote nothing, and its timings mean nothing ***")
            sys.exit(1)

if __name__ == "__main__":
    main()

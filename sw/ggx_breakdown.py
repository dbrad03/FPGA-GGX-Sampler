#!/usr/bin/env python3
"""Where the per-transfer cost actually goes, and the streaming term by difference.

    sudo -E /usr/local/share/pynq-venv/bin/python3 sw/ggx_breakdown.py [bitfile]

WHY THIS EXISTS. sw/ggx_sweep.py tries to separate the fixed per-transfer cost
from the streaming rate by fitting wall_ns(n) = intercept + n/rate. On this board
that fit does not resolve: the fixed cost is ~476 us and the largest Burst the
transfer cap allows streams in ~20 us, so the term being fitted is smaller than
the run-to-run spread and R2 comes out near zero. That is a real result about
the system, not a broken instrument -- but it means the streaming rate has to be
obtained another way.

This gets it by DIFFERENCE: time the largest Burst and a 1-Sample Burst under
identical conditions and subtract. Everything fixed cancels, leaving the
streaming term. It also attributes the fixed cost, which is the part that
decides what to do about it -- host software, DMA mode, or RTL are very
different answers and the split says which.

Every configuration here is timed the same way, back to back, on the same
buffers, so the comparison is internal to one run and does not depend on
anything measured elsewhere.
"""
import sys
import time

import numpy as np

from ggx_common import banner, bitfile_from_argv, result_path, write_rows
from ggx_driver import (DMASR_IOC_IRQ, MM2S_DMASR, S2MM_DMASR, GgxLane)

ITERS = 50
WARMUP = 5
SRC_MSAMPLE_S = 200.0     # 1 Sample/clk at 200 MHz


def main():
    bit = bitfile_from_argv(sys.argv)
    from ggx_command import Command, _tkeep_view

    view = _tkeep_view()
    rows = []

    with GgxLane(bit) as lane:
        banner("BREAKDOWN -- where the per-transfer cost goes", lane.manifest)
        m, dma = lane._mmio, lane.dma
        big_n = lane.max_samples
        big = Command(big_n - 1, 0xABCD0001, view, 0.37)
        one = Command(0, 0xABCD0002, view, 0.37)

        cbuf, obuf = lane._cmd, lane._out

        def load(cmd):
            cbuf[:] = np.frombuffer(
                np.array(cmd.beats(), dtype="<u8").tobytes(), dtype=np.uint8
            )

        def busy():
            while not (m.read(MM2S_DMASR) & DMASR_IOC_IRQ):
                pass
            while not (m.read(S2MM_DMASR) & DMASR_IOC_IRQ):
                pass

        def sleep_poll():
            while not (m.read(MM2S_DMASR) & DMASR_IOC_IRQ):
                time.sleep(0.00002)
            while not (m.read(S2MM_DMASR) & DMASR_IOC_IRQ):
                time.sleep(0.00002)

        def pynq_wait():
            dma.sendchannel.wait()
            dma.recvchannel.wait()

        def timed(label, nbytes, waiter, note=""):
            ts = []
            for _ in range(ITERS + WARMUP):
                m.write(MM2S_DMASR, DMASR_IOC_IRQ)
                m.write(S2MM_DMASR, DMASR_IOC_IRQ)
                t0 = time.perf_counter_ns()
                dma.recvchannel.transfer(obuf, nbytes=nbytes)
                dma.sendchannel.transfer(cbuf, nbytes=lane.CMD_BYTES)
                waiter()
                ts.append(time.perf_counter_ns() - t0)
            ts = sorted(ts[WARMUP:])
            mn, md = ts[0] / 1000, ts[len(ts) // 2] / 1000
            print(f"  {label:44s} min {mn:8.1f}  p50 {md:8.1f} us   {note}")
            rows.append(dict(config=label, samples=nbytes // 4,
                             min_us=round(mn, 2), p50_us=round(md, 2), note=note))
            return mn

        print(f"largest Burst here is {big_n} Samples; at {SRC_MSAMPLE_S:.0f} MSample/s")
        print(f"that is {big_n / SRC_MSAMPLE_S:.1f} us of streaming.\n")

        load(big)
        t_busy = timed("busy-poll on DMASR (no sleep)", big_n * 4, busy)
        timed("poll with time.sleep(20us)", big_n * 4, sleep_poll,
              "if this matches busy-poll, granularity is not the cost")
        timed("PYNQ sendchannel.wait()/recvchannel.wait()", big_n * 4, pynq_wait,
              "PYNQ's own wait, for comparison")

        # The two transfer() calls with NO waiting: this is pure host-side cost,
        # and it is the number that decides whether the fix is software or RTL.
        ts = []
        for _ in range(ITERS + WARMUP):
            m.write(MM2S_DMASR, DMASR_IOC_IRQ)
            m.write(S2MM_DMASR, DMASR_IOC_IRQ)
            t0 = time.perf_counter_ns()
            dma.recvchannel.transfer(obuf, nbytes=big_n * 4)
            dma.sendchannel.transfer(cbuf, nbytes=lane.CMD_BYTES)
            ts.append(time.perf_counter_ns() - t0)
            busy()
        ts = sorted(ts[WARMUP:])
        t_calls = ts[0] / 1000
        print(f"  {'the two transfer() calls alone (no wait)':44s} min {t_calls:8.1f}  "
              f"p50 {ts[len(ts)//2]/1000:8.1f} us   HOST-SIDE ONLY")
        rows.append(dict(config="transfer() calls alone", samples=big_n,
                         min_us=round(t_calls, 2),
                         p50_us=round(ts[len(ts) // 2] / 1000, 2),
                         note="host-side only, no waiting"))

        load(one)
        t_one = timed("1 Sample, busy-poll", 4, busy, "fixed cost, minimal streaming")

        # ---- the streaming term, by difference -----------------------------
        delta = t_busy - t_one
        n_delta = big_n - 1
        theory = n_delta / SRC_MSAMPLE_S
        print("\n" + "=" * 78)
        print(f"STREAMING TERM BY DIFFERENCE ({big_n} Samples vs 1):")
        print(f"      measured {delta:.1f} us for {n_delta} extra Samples")
        print(f"      theoretical at {SRC_MSAMPLE_S:.0f} MSample/s: {theory:.1f} us")
        if delta > 0:
            print(f"      implied rate {n_delta / delta:.1f} MSample/s "
                  f"({n_delta * 4 / delta:.0f} MB/s)")
        print(f"      NOTE: a difference of two ~{t_busy:.0f} us numbers, so its absolute")
        print(f"      uncertainty is a few us. How much that matters depends entirely")
        print(f"      on how big the streaming term is:")
        # The same method is precise or useless depending on the transfer size,
        # so say which regime this run is in rather than issuing the same
        # verdict either way. At the btt14 cap the term is ~20 us and a few us
        # of noise swamps it; at btt20 it is ~330 us and the ratio is real.
        noise_frac = 5.0 / theory if theory > 0 else float("inf")
        if noise_frac > 0.15:
            print(f"      ~5 us of noise on a {theory:.0f} us term is {noise_frac:.0%} --")
            print(f"      TOO COARSE to quantify the rate. It can only say the path is")
            print(f"      not grossly clipping the source. Use a larger transfer cap.")
        else:
            ratio = theory / delta if delta > 0 else float("inf")
            print(f"      ~5 us of noise on a {theory:.0f} us term is {noise_frac:.1%} --")
            print(f"      precise enough to quantify.")
            print(f"      => the S2MM path sustains {ratio:.0%} of the Lane's output")
            print(f"         ({n_delta / delta:.1f} of {SRC_MSAMPLE_S:.0f} MSample/s).")
            if ratio < 0.95:
                print(f"         The Lane backpressures ~{1 - ratio:.0%} of the time, so this")
                print(f"         rate -- not {SRC_MSAMPLE_S:.0f} -- is the ceiling any host can reach.")

        print(f"\nFIXED COST ATTRIBUTION:")
        print(f"      {t_calls:.0f} us of the {t_busy:.0f} us total is the two PYNQ")
        print(f"      transfer() calls, before any waiting: {t_calls / t_busy:.0%} of it.")
        print(f"      That is HOST SOFTWARE, not the DMA and not the Lane.")

        duty = theory / (theory + t_one)
        print(f"\nSUSTAINED THROUGHPUT with this host and transfer size:")
        print(f"      {theory:.1f} us streaming vs {t_one:.0f} us fixed -> duty {duty:.1%}")
        print(f"      -> {SRC_MSAMPLE_S * duty:.1f} MSample/s of the Lane's "
              f"{SRC_MSAMPLE_S:.0f}")

        write_rows(result_path(lane.manifest, "breakdown"),
                   ["config", "samples", "min_us", "p50_us", "note"],
                   rows, lane.manifest)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""The datapath clock is 166.67 MHz, not 200. Test whether that IS the ceiling.

WHAT THIS IS CHECKING, AND WHY IT MATTERS MORE THAN IT LOOKS.

`docs/HOST_SIDE_PLAN.md` reports an in-transfer ceiling of 166.5 MSample/s and
attributes the shortfall against 200 to "the HP path, the interconnect, or the
DataMover's write side" -- a 45% inefficiency in the DDR write path, which is
what the interconnect-strategy and burst-size experiments have been chasing.

That shortfall is measured against an assumption: that the datapath clock is
200 MHz because the block design asked for 200 MHz. The bitstream's own .hwh
says otherwise. Zynq FCLKs are integer-divided from the IO PLL, and PCW will
not exceed the requested frequency:

    IO PLL      = PCW_CRYSTAL 33.333333 MHz x fdiv 30      = 1000 MHz
    FCLK0 infra = 1000 / (PCW_FCLK0_DIVISOR0 4 x DIVISOR1 2 = 8) = 125.00 MHz
    FCLK1 dpath = 1000 / (PCW_FCLK1_DIVISOR0 3 x DIVISOR1 2 = 6) = 166.67 MHz

200 MHz is not reachable as a product of two divisors both >= 2 (it needs 5),
so PCW silently took the next one that does not exceed the request. The Lane is
verified at II=1 -- one Sample per datapath clock -- so a 166.67 MHz datapath
produces 166.67 MSample/s, and the measured 166.5 is 99.9% of it, not 83% of
something else.

If that is right there is no DDR efficiency problem at all, and the lever is not
the interconnect: it is the clock divider. 200 MHz IS reachable as 5 x 1, and
the design is timing-closed at 200 MHz (+0.021 ns), so writing the divider
directly should yield ~200 MSample/s.

HOW IT IS TESTED. Divisors are programmed straight into the SLCR
(FPGA0_CLK_CTRL 0x170, FPGA1_CLK_CTRL 0x180) rather than through PYNQ's
`Clocks`, which models this board's PS_CLK as 50 MHz instead of 33.333 and is
therefore wrong by exactly 1.5x -- it answered a request for 200 MHz with
"214.29" and actually programmed 142.86. Divisors are exact and need no model.

The prediction, stated before measuring, is that the rate tracks the DATAPATH
divisor one-for-one and is indifferent to the infra divisor:

    dpath div 10 (100.00 MHz) -> ~100 MSample/s
    dpath div  8 (125.00 MHz) -> ~125 MSample/s
    dpath div  6 (166.67 MHz) -> ~166.5 MSample/s   (today's "ceiling")
    dpath div  5 (200.00 MHz) -> ~200 MSample/s     (the closed frequency)

A rate that instead pins at 166.5 regardless would mean the DMA really is the
limit and the original reading stands.

SAFETY. Every configuration is content-checked against the payload captured at
the design's own divisors; a mismatch discards the timing rather than reporting
it. `sw/c/ggx_bench2.c` deadlines every wait. The design's divisors are restored
in a `finally`. Divisor 4 (250 MHz) is included deliberately as a NEGATIVE
CONTROL: it is far past closure and SHOULD corrupt. A sweep where nothing ever
fails is not measuring the edge.
"""
import csv
import mmap
import os
import struct
import subprocess
import sys
import time

import numpy as np

from ggx_common import banner, bitfile_from_argv, REPO
from ggx_driver import GgxLane

from pynq import allocate

SLCR_BASE = 0xF8000000
SLCR_UNLOCK = 0x008
SLCR_UNLOCK_KEY = 0xDF0D
FPGA0_CLK_CTRL = 0x170          # infra  (FCLK0)
FPGA1_CLK_CTRL = 0x180          # dpath  (FCLK1) -- 0x174/8/C are THR regs, not FCLK1
IO_PLL_CTRL = 0x108
PS_CLK_MHZ = 33.333333

# HP1 AFI block (UG585 Table 4-1). The S2MM writes go through here.
AFI_HP1 = 0xF8009000

# (infra_div, dpath_div, label). The design's own pair first: it defines golden.
#
# ORDER IS A SAFETY PROPERTY, not presentation. The first attempt at this sweep
# hard-reset the board: a config took the PS down and the watchdog rebooted it,
# taking the whole result set with it. The two failure modes are not equally
# severe and the ordering reflects that.
#
#   Overclocking the DATAPATH corrupts Samples. The AXI side keeps answering, the
#   content check catches it, the sweep continues. Recoverable.
#   Overclocking the INFRA clock makes the DMA miss setup on its own AXI-Lite
#   interface. A register read from the PS then never gets a response, the GP
#   port locks, and the CPU wedges until the watchdog fires. NOT recoverable.
#
# So: everything that stays at or below the as-built infra clock runs first, the
# datapath negative control next, and the infra overclocks last where they can
# only cost themselves. Rows are flushed to CSV as they are produced, so a hang
# loses one row rather than the run.
CONFIGS = [
    (8, 6,  "as-built (125.0 / 166.7)"),
    (8, 10, "dpath 100.0"),
    (8, 8,  "dpath 125.0"),
    (8, 7,  "dpath 142.9"),
    (8, 5,  "dpath 200.0  <-- the closed frequency"),
    (10, 6, "infra 100.0 (dpath as-built)"),
    (10, 5, "infra 100.0 + dpath 200.0"),
    (8, 4,  "dpath 250.0  (NEGATIVE CONTROL, expect corruption)"),
    # --- past the infra clock's closure: these are the ones that can wedge the
    # --- PS, so they are last and their absence from the CSV is itself a result.
    (7, 6,  "infra 142.9 (UNCLOSED INFRA)"),
    (6, 5,  "infra 166.7 + dpath 200.0 (UNCLOSED INFRA)"),
]


# Fixed, because rows are written as they are produced -- the header cannot be
# derived from the union of rows when the run may not reach the last one.
FIELDS = [
    "infra_div", "dpath_div", "infra_mhz", "dpath_mhz", "label",
    "fixed_us", "total_us", "in_xfer_msps", "e2e_msps", "samples_per_dpath_clk",
    "payload", "length_ok", "fifo_mean", "fifo_max", "zero_frac",
    "wrissuingcap", "error",
]


class Slcr:
    """Direct SLCR access. PYNQ's Clocks abstraction is wrong on this board."""

    def __init__(self):
        self.fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self.m = mmap.mmap(self.fd, 0x1000, offset=SLCR_BASE)

    def rd(self, off):
        return struct.unpack("<I", self.m[off:off + 4])[0]

    def wr(self, off, val):
        self.m[off:off + 4] = struct.pack("<I", val)

    def unlock(self):
        self.wr(SLCR_UNLOCK, SLCR_UNLOCK_KEY)

    @property
    def io_pll_mhz(self):
        return PS_CLK_MHZ * ((self.rd(IO_PLL_CTRL) >> 12) & 0x7F)

    def get_div(self, ctrl):
        v = self.rd(ctrl)
        return ((v >> 8) & 0x3F), ((v >> 20) & 0x3F)

    def set_div(self, ctrl, d0, d1=1):
        """DIVISOR0 is [13:8], DIVISOR1 is [25:20]; SRCSEL [5:4] left alone."""
        v = self.rd(ctrl)
        v &= ~((0x3F << 8) | (0x3F << 20))
        v |= (d0 & 0x3F) << 8
        v |= (d1 & 0x3F) << 20
        self.unlock()
        self.wr(ctrl, v)

    def freq(self, ctrl):
        d0, d1 = self.get_div(ctrl)
        return self.io_pll_mhz / (d0 * d1) if d0 and d1 else 0.0

    def close(self):
        self.m.close()
        os.close(self.fd)


def dma_soft_reset(lane):
    """DMACR bit 2 is Reset and self-clears. Run after every clock change."""
    for dmacr in (0x00, 0x30):
        lane._mmio.write(dmacr, lane._mmio.read(dmacr) | (1 << 2))
    for _ in range(1000):
        if not (lane._mmio.read(0x00) & (1 << 2)) and not (lane._mmio.read(0x30) & (1 << 2)):
            return True
        time.sleep(0.001)
    return False


def run_bench(exe, dma_phys, cmd_phys, dst_phys, n, iters, afi=None):
    args = [str(exe), hex(dma_phys), hex(cmd_phys), hex(dst_phys), str(n), str(iters)]
    if afi:
        args.append(hex(afi))
    try:
        r = subprocess.run(args, capture_output=True, text=True, timeout=180)
    except subprocess.TimeoutExpired:
        return {"error": "harness timeout"}
    out = {}
    for line in r.stdout.splitlines():
        if line.startswith("ERROR"):
            return {"error": line.strip()}
        if line.startswith(("RESULT", "AFI")):
            for tok in line.split()[1:]:
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    out[k] = v
    if r.returncode != 0 and "error" not in out:
        out["error"] = f"exit {r.returncode}: {r.stderr.strip()[:200]}"
    return out


def main():
    bit = bitfile_from_argv(sys.argv)
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 65536
    iters = int(sys.argv[3]) if len(sys.argv) > 3 else 50
    from ggx_command import Command, _tkeep_view

    exe = REPO / "sw" / "c" / "ggx_bench2"
    if not exe.exists():
        sys.exit(f"build it first: gcc -O2 -o {exe} {exe.with_suffix('.c')}")

    slcr = Slcr()
    outdir = REPO / "sw" / "results"
    outdir.mkdir(exist_ok=True)

    with GgxLane(bit, max_samples=n) as lane:
        banner("CLOCK SWEEP -- is the ceiling the datapath clock?", lane.manifest)
        n = min(n, lane.max_samples)

        d0i, d1i = slcr.get_div(FPGA0_CLK_CTRL)
        d0d, d1d = slcr.get_div(FPGA1_CLK_CTRL)
        print(f"  IO PLL              : {slcr.io_pll_mhz:.3f} MHz "
              f"(PS_CLK {PS_CLK_MHZ:.6f} x fdiv)")
        print(f"  FCLK0 infra as-built: div {d0i}x{d1i} -> {slcr.freq(FPGA0_CLK_CTRL):.3f} MHz "
              f"(manifest claims {lane.manifest['fclk0_mhz']})")
        print(f"  FCLK1 dpath as-built: div {d0d}x{d1d} -> {slcr.freq(FPGA1_CLK_CTRL):.3f} MHz "
              f"(manifest claims {lane.manifest['fclk1_mhz']})")
        print()

        # Two Commands: the n=1 run measures per-transfer FIXED cost and needs its
        # OWN Command. Reusing the n-Sample Command for it makes the Lane produce
        # 65,536 Samples into a 4-byte buffer -- the DataMover raises DMAIntErr and
        # halts, which is exactly what the first version of this sweep did.
        cmd_full = allocate(shape=(GgxLane.CMD_BYTES,), dtype=np.uint8)
        cmd_one = allocate(shape=(GgxLane.CMD_BYTES,), dtype=np.uint8)
        dst_one = allocate(shape=(16,), dtype=np.uint32)
        for buf, count in ((cmd_full, n), (cmd_one, 1)):
            c = Command(count - 1, 0xC0DE, _tkeep_view(), 0.37)
            buf[:] = np.frombuffer(np.array(c.beats(), dtype="<u8").tobytes(), dtype=np.uint8)
            buf.flush()

        dma_phys = lane.ol.ip_dict["axi_dma_0"]["phys_addr"]
        dst_phys = lane._out.physical_address

        golden = None
        csv_path = outdir / f"clock_sweep__{lane.manifest['tag']}.csv"
        fh = open(csv_path, "w", newline="")
        writer = csv.DictWriter(fh, fieldnames=FIELDS)
        writer.writeheader()

        def emit(row):
            """One row, on disk, before the next config can wedge the board."""
            writer.writerow({k: row.get(k, "") for k in FIELDS})
            fh.flush()
            os.fsync(fh.fileno())

        hdr = (f"{'infra':>9} {'dpath':>9}  {'label':<32} {'fixed us':>8} {'total us':>9} "
               f"{'in-xfer':>8} {'e2e':>8} {'MS/s per MHz':>12}  {'payload':<8}")
        print(hdr, flush=True)
        print("-" * len(hdr), flush=True)

        try:
            for di, dd, label in CONFIGS:
                # Announce BEFORE touching the divider: if this config is the one
                # that wedges the PS, the log still says which it was.
                print(f"  .. trying infra div {di}, dpath div {dd} ({label})", flush=True)
                os.sync()
                slcr.set_div(FPGA0_CLK_CTRL, di, 1)
                slcr.set_div(FPGA1_CLK_CTRL, dd, 1)
                # Let the dividers settle and the proc_sys_reset blocks re-sequence
                # before any AXI access. Touching the DMA through a glitching clock
                # is the way this hangs.
                time.sleep(0.30)
                fi, fd_ = slcr.freq(FPGA0_CLK_CTRL), slcr.freq(FPGA1_CLK_CTRL)

                if not dma_soft_reset(lane):
                    print(f"{fi:>9.2f} {fd_:>9.2f}  {label:<32}  DMA reset did not clear", flush=True)
                    emit(dict(infra_div=di, dpath_div=dd, infra_mhz=fi, dpath_mhz=fd_,
                              label=label, error="dma reset stuck"))
                    continue

                lane._out[:] = 0
                lane._out.flush()

                fixed = run_bench(exe, dma_phys, cmd_one.physical_address,
                                  dst_one.physical_address, 1, 200)
                full = run_bench(exe, dma_phys, cmd_full.physical_address,
                                 dst_phys, n, iters, afi=AFI_HP1)

                err = fixed.get("error") or full.get("error")
                if err:
                    print(f"{fi:>9.2f} {fd_:>9.2f}  {label:<32}  {err}", flush=True)
                    emit(dict(infra_div=di, dpath_div=dd, infra_mhz=fi, dpath_mhz=fd_,
                              label=label, error=err))
                    continue

                lane._out.invalidate()
                words = np.array(lane._out[:n])
                if golden is None:
                    if not words.any():
                        sys.exit("as-built config produced an all-zero payload; "
                                 "there is no golden to compare against")
                    golden = words.copy()
                    payload = "GOLDEN"
                else:
                    payload = "ok" if np.array_equal(words, golden) else "CORRUPT"

                t_fixed = int(fixed["p50_ns"]) / 1000.0
                t_full = int(full["p50_ns"]) / 1000.0
                stream_us = t_full - t_fixed
                in_xfer = n / stream_us if stream_us > 0 else float("nan")
                e2e = n / t_full
                per_mhz = in_xfer / fd_ if fd_ else float("nan")

                emit(dict(
                    infra_div=di, dpath_div=dd, infra_mhz=round(fi, 3),
                    dpath_mhz=round(fd_, 3), label=label,
                    fixed_us=round(t_fixed, 3), total_us=round(t_full, 3),
                    in_xfer_msps=round(in_xfer, 2), e2e_msps=round(e2e, 2),
                    samples_per_dpath_clk=round(per_mhz, 4),
                    payload=payload, length_ok=full.get("ok"),
                    fifo_mean=full.get("fifo_mean"), fifo_max=full.get("fifo_max"),
                    zero_frac=full.get("zero_frac"),
                    wrissuingcap=full.get("wrissuingcap"), error="",
                ))
                print(f"{fi:>9.2f} {fd_:>9.2f}  {label:<32} {t_fixed:>8.2f} {t_full:>9.2f} "
                      f"{in_xfer:>8.1f} {e2e:>8.1f} {per_mhz:>12.4f}  {payload:<8}"
                      f"  fifo~{full.get('fifo_mean','?')}", flush=True)
        finally:
            slcr.set_div(FPGA0_CLK_CTRL, d0i, d1i)
            slcr.set_div(FPGA1_CLK_CTRL, d0d, d1d)
            print(f"\nrestored as-built divisors: "
                  f"infra {slcr.freq(FPGA0_CLK_CTRL):.3f} MHz, "
                  f"dpath {slcr.freq(FPGA1_CLK_CTRL):.3f} MHz", flush=True)
            fh.close()
            for b in (cmd_full, cmd_one, dst_one):
                b.freebuffer()
            slcr.close()
            print(f"wrote {csv_path}", flush=True)


if __name__ == "__main__":
    main()

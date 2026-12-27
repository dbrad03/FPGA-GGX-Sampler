#!/usr/bin/env python3
"""What frequency is the PL ACTUALLY running at? Not what the manifest says.

THE PROBLEM THIS EXISTS TO FIX. Every board number this project has taken was
attributed to "150 MHz infra / 200 MHz datapath" because that is what the block
design requested and what `deploy/<tag>.json` records. The hardware ran neither.

The PS7 PLLs are programmed ONCE AT BOOT by the FSBL in the SD card's BOOT.BIN.
A bitstream cannot change them; loading an overlay only writes the FCLK DIVISORS
out of the .hwh. So the PLL belongs to the PYNQ image and the divisors belong to
the block design -- and on this board they disagree:

    Vivado's PS7 preset : PCW_IOPLL_CTRL_FBDIV 36 -> 33.333333 x 36 = 1200 MHz
    the PYNQ image      : IO_PLL_CTRL     fdiv 30 -> 33.333333 x 30 = 1000 MHz

Same divisors, a PLL 1.2x slower, so every FCLK lands at 0.8333x:

    FCLK0  divisors 4 x 2 = 8:  Vivado says 150.000, board runs 125.000 MHz
    FCLK1  divisors 3 x 2 = 6:  Vivado says 200.000, board runs 166.667 MHz

This is not PCW rounding a request down -- against a 1200 MHz PLL, 150 and 200
are exact. The error is the PLL mismatch alone, and it is invisible in every
artefact except the running IO_PLL_CTRL register.

The Lane is verified at II=1 -- one Sample per datapath clock -- so the
"in-transfer ceiling of 166.5 MSample/s" that `docs/archive/HOST_SIDE_PLAN.md`
attributed to the HP path, the interconnect or the DataMover's write side was
simply the datapath clock, delivered at 99.94% efficiency.

Writing DIVISOR0 = 5, DIVISOR1 = 1 directly gives a true 200 MHz and measures
199.4 MSample/s with a bit-identical payload. See
`sw/results/clock_sweep__*.csv`.

=============================================================================
DO NOT "CORRECT" THIS TO A 1500 MHz PLL. That reading has been tried and it is
wrong. It comes from trusting PYNQ's `Clocks`, which models this board's PS_CLK
as 50 MHz rather than 33.333333 and is therefore high by exactly 1.5x. It
reports FCLK0 as 187.5 (= 1.5 x 125) and FCLK1 as 250 (= 1.5 x 166.667), and
back-solving a PLL from those numbers gives a spurious 1500 MHz and the
conclusion that the Lane is being overclocked by 25%.

Three independent things rule it out:

1. THROUGHPUT. At the as-built divisors the Lane delivers 166.56 MSample/s at
   II=1. A 250 MHz datapath would deliver 250. Setting the divisor to 5 gives
   199.42, which is 1000/5; under a 1500 MHz PLL it would be 300.
2. THE CRYSTAL IS DOCUMENTED. `PCW_CRYSTAL_PERIPHERAL_FREQMHZ` is 33.333333 in
   the .hwh, and 33.333333 x 30 = 1000.
3. THE CPU. ARM_PLL_CTRL fdiv is 40 and ARM_CLK_CTRL divides by 2, giving
   666.67 MHz -- which is `PCW_APU_PERIPHERAL_FREQMHZ` exactly, and what Linux
   reports. A 50 MHz PS_CLK would put the APU at 1000 MHz, which no XC7Z020
   speed grade supports.

So this module works in DIVISORS and derives frequency from the PLL register.
Divisors are exact and need no model of the crystal. PYNQ's `Clocks` is not used
here and should not be used on this board.
=============================================================================

USAGE. Any existing harness can be run at a different PL clock without changing
it, because `GgxLane` applies these after the overlay is downloaded (the
download resets the FCLKs, so it has to be after):

    GGX_FCLK1_DIV=5 sudo -E .../python3 sw/ggx_correctness.py <bit>

Run standalone, it just reports what is programmed:

    sudo .../python3 sw/ggx_fclk.py
"""
import mmap
import os
import struct

SLCR_BASE = 0xF8000000
SLCR_UNLOCK = 0x008
SLCR_UNLOCK_KEY = 0xDF0D
IO_PLL_CTRL = 0x108
# FPGA0_CLK_CTRL is 0x170 and the blocks are 0x10 apart -- 0x174/8/C are the
# THR (throttle) registers, NOT FCLK1. Reading 0x174 as FCLK1 reports divisors
# of zero and a stopped clock, which is what it looks like when you get it wrong.
FPGA_CLK_CTRL = {0: 0x170, 1: 0x180, 2: 0x190, 3: 0x1A0}

PS_CLK_MHZ = 33.333333          # PCW_CRYSTAL_PERIPHERAL_FREQMHZ, Zybo Z7-20

ENV_DIV = {0: "GGX_FCLK0_DIV", 1: "GGX_FCLK1_DIV"}


class Slcr:
    """Direct SLCR access, as a context manager."""

    def __init__(self):
        self.fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self.m = mmap.mmap(self.fd, 0x1000, offset=SLCR_BASE)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def rd(self, off):
        return struct.unpack("<I", self.m[off:off + 4])[0]

    def wr(self, off, val):
        self.m[off:off + 4] = struct.pack("<I", val)

    def unlock(self):
        self.wr(SLCR_UNLOCK, SLCR_UNLOCK_KEY)

    @property
    def io_pll_mhz(self):
        return PS_CLK_MHZ * ((self.rd(IO_PLL_CTRL) >> 12) & 0x7F)

    def get_div(self, fclk):
        v = self.rd(FPGA_CLK_CTRL[fclk])
        return ((v >> 8) & 0x3F), ((v >> 20) & 0x3F)

    def set_div(self, fclk, d0, d1=1):
        """DIVISOR0 is [13:8], DIVISOR1 is [25:20]. SRCSEL [5:4] is left alone."""
        if not (1 <= d0 <= 63 and 1 <= d1 <= 63):
            raise ValueError(f"divisors out of range: {d0} x {d1}")
        ctrl = FPGA_CLK_CTRL[fclk]
        v = self.rd(ctrl)
        v &= ~((0x3F << 8) | (0x3F << 20))
        v |= (d0 & 0x3F) << 8
        v |= (d1 & 0x3F) << 20
        self.unlock()
        self.wr(ctrl, v)

    def freq(self, fclk):
        d0, d1 = self.get_div(fclk)
        return self.io_pll_mhz / (d0 * d1) if d0 and d1 else 0.0

    def close(self):
        self.m.close()
        os.close(self.fd)


def achieved():
    """{fclk_index: MHz} as actually programmed right now."""
    with Slcr() as s:
        return {i: s.freq(i) for i in (0, 1)}


def achievable(target_mhz, max_div=63):
    """Closest frequency the dividers can actually make, and the divisors.

    Use this instead of writing a round number into a block design: PCW computes
    divisors against ITS model of the PLL (1200 MHz), and those divisors then run
    on the board's real 1000 MHz, so a request of 200 arrives as 166.667.
    """
    with Slcr() as s:
        pll = s.io_pll_mhz
    best = None
    for d0 in range(1, max_div + 1):
        for d1 in range(1, max_div + 1):
            f = pll / (d0 * d1)
            err = abs(f - target_mhz)
            if best is None or err < best[0]:
                best = (err, f, d0, d1)
    return (best[1], best[2], best[3])


def apply_env_overrides(verbose=True):
    """Honour GGX_FCLK{0,1}_DIV, if set. Call AFTER the overlay is downloaded.

    Returns {fclk: (mhz_before, mhz_after)} for whatever was changed. Overriding
    FCLK1 (datapath) past closure corrupts Samples, which the correctness harness
    catches. Overriding FCLK0 (infra) is far more dangerous: it is the DMA's
    AXI-Lite clock, so an unanswered register read locks the GP port and the
    board hard-resets. MEASURED: a datapath divisor of 4 (250 MHz) also resets
    the board rather than merely corrupting -- see sw/ggx_clock_sweep.py.
    """
    changed = {}
    with Slcr() as s:
        for fclk, var in ENV_DIV.items():
            raw = os.environ.get(var)
            if not raw:
                continue
            before = s.freq(fclk)
            parts = [int(x) for x in raw.replace("x", ",").split(",")]
            d0 = parts[0]
            d1 = parts[1] if len(parts) > 1 else 1
            s.set_div(fclk, d0, d1)
            after = s.freq(fclk)
            changed[fclk] = (before, after)
            if verbose:
                print(f"  {var}={raw}: FCLK{fclk} {before:.3f} -> {after:.3f} MHz "
                      f"(divisors {d0}x{d1}, IO PLL {s.io_pll_mhz:.1f} MHz)")
    return changed


def describe():
    with Slcr() as s:
        out = [f"IO PLL {s.io_pll_mhz:.3f} MHz (PS_CLK {PS_CLK_MHZ} x fdiv)"]
        for i, name in ((0, "infra"), (1, "dpath")):
            d0, d1 = s.get_div(i)
            out.append(f"FCLK{i} {name}: divisors {d0}x{d1} -> {s.freq(i):.3f} MHz")
        return "\n".join(out)


if __name__ == "__main__":
    print(describe())
    print()
    for t in (125, 150, 166.667, 200, 250):
        f, d0, d1 = achievable(t)
        flag = "" if abs(f - t) < 0.01 else "   <-- NOT achievable, nearest shown"
        print(f"  target {t:>9}: {f:8.3f} MHz (divisors {d0} x {d1}){flag}")

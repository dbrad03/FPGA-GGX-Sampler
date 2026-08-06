#!/usr/bin/env python3
"""What the PL is ACTUALLY clocked at, which is not what the block design asked for.

MEASURED 2026-08-06 on this board:

    FCLK0  requested 150 MHz  ->  achieved 187.5 MHz   (x1.25)
    FCLK1  requested 200 MHz  ->  achieved 250.0 MHz   (x1.25)

The block design sets FCLK divisors, not frequencies: FCLK0 = PLL/(4*2) = PLL/8
and FCLK1 = PLL/(3*2) = PLL/6. Those divisors produce 150/200 only if the IO PLL
runs at 1200 MHz, which is what the BD assumed. **The PS7 PLLs are programmed at
BOOT -- by PYNQ's FSBL/u-boot -- not by our bitstream**, and this image runs the
IO PLL at 1500 MHz. PYNQ then applies our divisors to the real PLL, so every FCLK
lands 1.25x high.

WHY THIS MATTERS, in order of severity:

1. **The Lane is overclocked by 25%.** It closes timing at 5.000 ns (200 MHz)
   with +0.021 ns of slack. It is running at 4.000 ns. Bit-exact correctness has
   been observed at 250 MHz on this chip at this temperature, and that is NOT
   the same as it being met.
2. **Every rate compared against "200 MSample/s" used the wrong denominator.**
   The Lane sources 250 MSample/s at 250 MHz. Measured throughput figures are
   wall-clock and remain valid; the PERCENTAGES computed from them do not.
3. **200 MHz is not reachable from a 1500 MHz PLL at all.** 1500/7 = 214.29 and
   1500/8 = 187.5; there is no integer divisor pair giving 200. Any future
   constraint must be one of the achievable frequencies, not a round number.

Achievable FCLKs on this board (PLL 1500 MHz, divisors 1..63 each):
    1500/6 = 250.0   1500/7 = 214.29   1500/8 = 187.5
    1500/9 = 166.67  1500/10 = 150.0   1500/12 = 125.0
"""
import os

try:
    from pynq.ps import Clocks
except ImportError:
    Clocks = None

# The IO PLL this board's boot actually programs, inferred from the achieved
# FCLKs and the .hwh divisors and confirmed by both clocks agreeing.
MEASURED_IO_PLL_MHZ = 1500.0


def achieved():
    """(fclk0_mhz, fclk1_mhz) as the dividers actually produce them."""
    if Clocks is None:
        return (float("nan"), float("nan"))
    return (float(Clocks.fclk0_mhz), float(Clocks.fclk1_mhz))


def achievable(target_mhz, pll_mhz=MEASURED_IO_PLL_MHZ, max_div=63):
    """Closest frequency the PS7 dividers can actually make, and the divisors.

    Returns (freq_mhz, d0, d1). Use this instead of writing a round number into
    a constraint: asking for 200 MHz on a 1500 MHz PLL silently gets you 250.
    """
    best = None
    for d0 in range(1, max_div + 1):
        for d1 in range(1, max_div + 1):
            f = pll_mhz / (d0 * d1)
            err = abs(f - target_mhz)
            if best is None or err < best[0]:
                best = (err, f, d0, d1)
    return (best[1], best[2], best[3])


def apply_env_overrides():
    """Optionally re-set the FCLKs after the overlay download.

        GGX_FCLK0_MHZ=150 GGX_FCLK1_MHZ=187.5 <script>

    ORDER MATTERS: the overlay download reprograms the dividers from the .hwh,
    so an override applied before it is silently undone. This is called from
    GgxLane after Overlay(), never before.

    PYNQ snaps a requested frequency to what the dividers can make, so ask for
    an achievable value -- see achievable().
    """
    if Clocks is None:
        return
    for idx, var in ((0, "GGX_FCLK0_MHZ"), (1, "GGX_FCLK1_MHZ")):
        val = os.getenv(var)
        if val:
            setattr(Clocks, f"fclk{idx}_mhz", float(val))
            print(f"  [fclk] {var}={val} -> FCLK{idx} now "
                  f"{getattr(Clocks, f'fclk{idx}_mhz'):.4f} MHz")


if __name__ == "__main__":
    f0, f1 = achieved()
    print(f"FCLK0 {f0:.4f} MHz   FCLK1 {f1:.4f} MHz")
    print(f"implied IO PLL: {f0 * 8:.1f} / {f1 * 6:.1f} MHz")
    for t in (150, 187.5, 200, 214.29, 250):
        f, d0, d1 = achievable(t)
        flag = "" if abs(f - t) < 0.01 else "   <-- NOT achievable, snaps here"
        print(f"  target {t:>7}: {f:8.3f} MHz (divisors {d0} x {d1}){flag}")

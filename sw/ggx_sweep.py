#!/usr/bin/env python3
"""M2 + M3: re-arm latency and in-transfer rate, from ONE length sweep.

    sudo -E /usr/local/share/pynq-venv/bin/python3 sw/ggx_sweep.py [bitfile] [iters]

WHY ONE EXPERIMENT AND NOT TWO. Every transfer's wall time is re-arm plus
streaming, and neither can be read off alone. Sweeping the length separates
them: fit wall_ns(n) = intercept + n/rate over Sample count n. The intercept is
the fixed per-transfer cost; 4/slope is the in-transfer byte rate.

WHAT THE INTERCEPT ACTUALLY IS. Software re-arm PLUS the PYNQ driver path PLUS
the Lane's own per-Command setup latency. Those are confounded here and the
result says so; the hardware constant can be measured separately in the cocotb
bench and subtracted. Do not quote the intercept as "interrupt latency".

WHAT M3 CAN AND CANNOT ANSWER. The Lane sources 800 MB/s (200 MSample/s x 4 B)
and HP1's ceiling is 1200 MB/s, so the source CANNOT saturate the sink and no
experiment on this design can measure HP1's ceiling. The answerable question is
whether the path sustains the source: ~800 MB/s means source-limited and DDR is
not the constraint, which is a real and useful negative result. Below 800
localises a problem. Above 800 means the instrument is broken, and that is
asserted rather than reported.

THE CONTENT CHECK IS THE MOST IMPORTANT PART OF THIS FILE. A DMA that writes
nothing is arbitrarily fast. Every timed transfer is checked for reported
length, sentinel integrity, and a checksum stable across iterations at the same
n. Without that this script would produce a beautiful meaningless number.
"""
import statistics
import sys

from ggx_common import banner, bitfile_from_argv, result_path, write_rows
from ggx_driver import GgxLane

R_SRC_MB_S = 800.0        # 200 MSample/s x 4 B -- the hard ceiling on any fit
BYTES_PER_SAMPLE = 4


def sweep_points(cap):
    """Logarithmic in n, plus the cap itself (the longest lever arm we have)."""
    pts, n = [], 1
    while n < cap:
        pts.append(n)
        n *= 2
    pts.append(cap)
    return sorted(set(pts))


def fit(xs, ys):
    """Least squares y = a + b x. Returns (intercept, slope, r2)."""
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    if sxx == 0:
        return float("nan"), float("nan"), float("nan")
    b = sxy / sxx
    a = my - b * mx
    ss_res = sum((y - (a + b * x)) ** 2 for x, y in zip(xs, ys))
    ss_tot = sum((y - my) ** 2 for y in ys)
    r2 = 1 - ss_res / ss_tot if ss_tot else float("nan")
    return a, b, r2


def pct(sorted_vals, p):
    if not sorted_vals:
        return float("nan")
    k = min(len(sorted_vals) - 1, max(0, int(round(p / 100 * (len(sorted_vals) - 1)))))
    return sorted_vals[k]


def main():
    bit = bitfile_from_argv(sys.argv)
    iters = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    from ggx_command import Command, _tkeep_view

    view = _tkeep_view()
    rows, per_n = [], {}

    with GgxLane(bit) as lane:
        banner("M2+M3 -- re-arm latency and in-transfer rate", lane.manifest)
        cap = lane.max_samples
        points = sweep_points(cap)
        print(f"cap {cap} Samples, {len(points)} points, {iters} iterations each")
        print(f"points: {points}\n")

        for n in points:
            cmd = Command(n - 1, 0xC0FFEE00 + n, view, 0.37)
            beats = cmd.beats()          # hoisted: we time the DMA, not numpy
            walls, checksum = [], None
            # Warm-up, discarded: first touch of a buffer and any lazy PYNQ
            # setup would otherwise land entirely in the n=1 point.
            for _ in range(3):
                lane.run_beats(beats, n, timeout_s=30.0)
            for _ in range(iters):
                r = lane.run_beats(beats, n, timeout_s=30.0)
                r.require_ok(f"sweep n={n}")
                c = int(r.words.sum())
                if checksum is None:
                    checksum = c
                elif c != checksum:
                    raise RuntimeError(
                        f"n={n}: the returned Samples changed between identical "
                        f"iterations (checksum {checksum} -> {c}). The stream is "
                        f"not deterministic, so no timing from this run is usable."
                    )
                walls.append(r.wall_ns)
            walls.sort()
            per_n[n] = walls
            print(f"  n={n:>7}  min {walls[0]/1000:9.2f}  p50 {pct(walls,50)/1000:9.2f}  "
                  f"p99 {pct(walls,99)/1000:9.2f}  max {walls[-1]/1000:9.2f} us")
            rows.append(dict(
                samples=n, bytes=n * BYTES_PER_SAMPLE, iters=iters,
                min_us=round(walls[0] / 1000, 3),
                p1_us=round(pct(walls, 1) / 1000, 3),
                p50_us=round(pct(walls, 50) / 1000, 3),
                p90_us=round(pct(walls, 90) / 1000, 3),
                p99_us=round(pct(walls, 99) / 1000, 3),
                max_us=round(walls[-1] / 1000, 3),
                mean_us=round(statistics.mean(walls) / 1000, 3),
                checksum=checksum,
            ))

        # ---- the fit -------------------------------------------------------
        # On MINIMA: the minimum is the least scheduler-contaminated estimate of
        # the hardware+driver path on a 2-core A9 running Linux. Medians are
        # reported beside it so the reader can see how much the OS is adding.
        xs = [r["samples"] for r in rows]
        a_min, b_min, r2_min = fit(xs, [r["min_us"] for r in rows])
        a_med, b_med, r2_med = fit(xs, [r["p50_us"] for r in rows])

        def rate_mb_s(slope_us_per_sample):
            if slope_us_per_sample <= 0:
                return float("inf")
            return BYTES_PER_SAMPLE / slope_us_per_sample

        print("\n" + "=" * 78)
        print("FIT  wall_us(n) = intercept + n * slope")
        for label, a, b, r2 in (("minima", a_min, b_min, r2_min),
                                ("medians", a_med, b_med, r2_med)):
            print(f"  {label:8s} intercept {a:9.2f} us   slope {b:.6f} us/Sample   "
                  f"rate {rate_mb_s(b):8.1f} MB/s   R2 {r2:.5f}")

        print("\nM2  fixed per-transfer cost (the re-arm gap):")
        print(f"      {a_min:.2f} us from minima, {a_med:.2f} us from medians.")
        print("      CONFOUNDED: software re-arm + PYNQ driver + the Lane's own")
        print("      per-Command setup latency. Not 'interrupt latency' alone.")
        print(f"      spread at the largest n: min {rows[-1]['min_us']:.1f} -> "
              f"p99 {rows[-1]['p99_us']:.1f} us")

        measured = rate_mb_s(b_min)
        print("\nM3  in-transfer rate:")
        print(f"      fitted {measured:.1f} MB/s against a SOURCE ceiling of "
              f"{R_SRC_MB_S:.0f} MB/s")
        print("      (HP1's 1200 MB/s ceiling is NOT measurable here -- the source")
        print("       cannot saturate it.)")

        # TWO DIFFERENT FAILURES, and conflating them misdiagnoses the design.
        #
        # A slope that is negative or absurd with a LOW R2 does not mean the
        # instrument lies. It means the fixed per-transfer cost so dominates
        # that the streaming term is below the run-to-run noise -- measured on
        # this board: ~476 us fixed against ~20 us of streaming for the largest
        # Burst the transfer cap allows. There is no slope to find, and saying
        # "instrument broken" would send the next reader hunting a bug in the
        # host instead of reading the actual result, which is that software
        # overhead dwarfs the transfer.
        #
        # A slope that implies a rate above the source WITH a good R2 is the
        # real broken-instrument case: a transfer cannot deliver Samples faster
        # than the Lane makes them.
        unresolvable = r2_min < 0.90
        if unresolvable:
            span = rows[-1]["p99_us"] - rows[-1]["min_us"]
            stream_us = rows[-1]["samples"] / 200.0     # 200 Samples/us at 200 MHz
            print(f"\n      NOT RESOLVABLE BY FITTING, and that is the finding.")
            print(f"      R2 = {r2_min:.4f}: wall time barely depends on n at all.")
            print(f"      At the largest Burst, streaming is ~{stream_us:.1f} us against a")
            print(f"      ~{a_min:.0f} us fixed cost and ~{span:.0f} us of run-to-run spread --")
            print(f"      the signal sits under the noise. Difference two Burst sizes")
            print(f"      directly (see sw/ggx_breakdown.py) rather than fitting.")
        elif measured > R_SRC_MB_S * 1.02:
            print("\n*** INSTRUMENT BROKEN: a well-fitted rate above the source rate. ***")
            print("*** A transfer cannot deliver Samples faster than the Lane makes  ***")
            print("*** them; suspect a wait that returns before the data landed.     ***")
            sys.exit(1)
        elif measured > R_SRC_MB_S * 0.95:
            print("      => SOURCE-LIMITED. HP1/DDR is not the constraint.")
        else:
            print(f"      => below source. Something clips the S2MM path to "
                  f"{measured/R_SRC_MB_S:.0%} of the Lane's output; worth chasing.")

        # What the numbers mean for the thing anyone actually cares about.
        cap_n = rows[-1]["samples"]
        stream_us = cap_n / 200.0
        duty = stream_us / (stream_us + a_min)
        print(f"\nSUSTAINED THROUGHPUT at this transfer size:")
        print(f"      {cap_n} Samples stream in {stream_us:.1f} us, then {a_min:.0f} us of")
        print(f"      fixed cost -> duty {duty:.1%} -> {200 * duty:.1f} MSample/s")
        print(f"      ({duty:.1%} of the Lane's 200 MSample/s.)")

        write_rows(
            result_path(lane.manifest, "m2m3_sweep"),
            ["samples", "bytes", "iters", "min_us", "p1_us", "p50_us", "p90_us",
             "p99_us", "max_us", "mean_us", "checksum"],
            rows, lane.manifest,
        )
        # Full per-iteration data, because "a distribution, not a number" means
        # keeping the raw sample, not just the percentiles computed from it.
        raw = result_path(lane.manifest, "m2m3_raw")
        with open(raw, "w") as fh:
            fh.write("samples,iteration,wall_ns\n")
            for n, walls in per_n.items():
                for i, w in enumerate(walls):
                    fh.write(f"{n},{i},{w}\n")
        print(f"[results] {raw}  (raw per-iteration)")


if __name__ == "__main__":
    main()

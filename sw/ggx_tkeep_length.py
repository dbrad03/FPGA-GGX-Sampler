#!/usr/bin/env python3
"""M4: does an odd Sample count really end on a partial beat? (#46)

    sudo -E /usr/local/share/pynq-venv/bin/python3 sw/ggx_tkeep_length.py [bitfile]

THE DECISION THIS TESTS was made from reading Xilinx IP source and has never
been exercised on silicon. #46 chose partial `tkeep` (0x0F on the final beat)
over padding a junk Sample, on the grounds that the S2MM indeterminate-BTT block
derives each beat's byte count from tkeep -- axi_datamover_stbs_set_nodre's
lookup returns 4 for "00001111" -- and reports the total in S2MM_LENGTH. If that
is right, the host reads back exactly 4*(burst_len+1) bytes for every Burst.
If it is wrong, an odd Burst returns 4 bytes too many and the last four are junk.

EVEN burst_len -> ODD Sample count -> partial final beat. Easy to get backwards;
the golden baseline's Commands are burst_len 127/191/159, all odd, so all have
EVEN Sample counts and none of them reaches this path at all.

TWO INDEPENDENT DETECTORS, and their agreement is what makes a single-board
result credible:
  1. the reported byte count from S2MM_LENGTH
  2. a poison sentinel in the words immediately past the payload
A lost tkeep trips both -- the DMA sees all-ones, reports +4 bytes, and writes
into the sentinel. One detector firing alone would be a reason to doubt the
instrument rather than the design.

Word-level checking covers the SHORT Commands only, against
sim/baselines/ggx_tkeep_oct32.txt. The long ones (up to burst_len 4094) are
checked on length and sentinel alone, because a bit-exact oracle for 4,095
Samples is hours of Icarus for a claim about the transfer cap, which is a length
question. That limit is printed in the output rather than left implied.
"""
import sys

from ggx_common import banner, bitfile_from_argv, result_path, write_rows, REPO
from ggx_driver import GgxLane


def main():
    bit = bitfile_from_argv(sys.argv)
    from ggx_command import tkeep_commands_large, tkeep_commands_small
    from harness import Sample, baseline_diff, parse_baseline

    oracle_path = REPO / "sim" / "baselines" / "ggx_tkeep_oct32.txt"
    oracle = parse_baseline(oracle_path.read_text())
    small, large = tkeep_commands_small(), tkeep_commands_large()

    rows, failures = [], []
    with GgxLane(bit) as lane:
        banner("M4 -- odd Sample count / partial tkeep (#46)", lane.manifest)

        cap = lane.max_samples
        runnable_large = [c for c in large if c.samples <= cap]
        skipped = [c for c in large if c.samples > cap]
        print(f"word oracle: {oracle_path.name} ({len(oracle)} Samples, short Commands)")
        print(f"transfer cap: {cap} Samples; skipping {[c.burst_len for c in skipped]}")

        # ---- short Commands: length + sentinel + WORDS --------------------
        print("\nshort Commands (word-checked):")
        got_samples = []
        for burst, cmd in enumerate(small):
            r = lane.run_command(cmd)
            ok = r.length_ok and r.sentinel_intact
            kind = "partial 0x0F" if cmd.ends_on_partial_beat else "full 0xFF"
            print(f"  burst_len={cmd.burst_len:5d}  {cmd.samples:5d} Samples  "
                  f"{kind:12s}  reported {r.reported_bytes:7d} "
                  f"(expect {r.expected_bytes:7d})  "
                  f"sentinel {'ok' if r.sentinel_intact else 'CLOBBERED'}  "
                  f"{'OK' if ok else 'FAIL'}")
            if not ok:
                failures.append(
                    f"burst_len={cmd.burst_len}: reported {r.reported_bytes}, "
                    f"expected {r.expected_bytes}, sentinel "
                    f"{'intact' if r.sentinel_intact else 'clobbered'}"
                )
            rows.append(dict(
                burst_len=cmd.burst_len, samples=cmd.samples,
                partial_beat=cmd.ends_on_partial_beat,
                expected_bytes=r.expected_bytes, reported_bytes=r.reported_bytes,
                sentinel_intact=r.sentinel_intact, word_checked=True,
                wall_us=round(r.wall_ns / 1000, 3),
            ))
            for idx, w in enumerate(r.words.tolist()):
                got_samples.append(
                    Sample(burst, idx, int(w), 1 if idx == cmd.samples - 1 else 0)
                )

        diffs = baseline_diff(oracle, got_samples)
        if diffs:
            failures.append(f"{len(diffs)} word difference(s) vs {oracle_path.name}")
            print(f"\n  WORD MISMATCH ({len(diffs)}). First 10:")
            for d in diffs[:10]:
                print("   ", d)
        else:
            print(f"  words: BIT-IDENTICAL to the oracle across {len(got_samples)} Samples")

        # ---- long Commands: length + sentinel ONLY ------------------------
        print("\nlong Commands (length + sentinel only, NOT word-checked):")
        for cmd in runnable_large:
            r = lane.run_command(cmd, timeout_s=30.0)
            ok = r.length_ok and r.sentinel_intact
            kind = "partial 0x0F" if cmd.ends_on_partial_beat else "full 0xFF"
            print(f"  burst_len={cmd.burst_len:5d}  {cmd.samples:5d} Samples  "
                  f"{kind:12s}  reported {r.reported_bytes:7d} "
                  f"(expect {r.expected_bytes:7d})  "
                  f"sentinel {'ok' if r.sentinel_intact else 'CLOBBERED'}  "
                  f"{'OK' if ok else 'FAIL'}")
            if not ok:
                failures.append(
                    f"burst_len={cmd.burst_len}: reported {r.reported_bytes}, "
                    f"expected {r.expected_bytes}"
                )
            rows.append(dict(
                burst_len=cmd.burst_len, samples=cmd.samples,
                partial_beat=cmd.ends_on_partial_beat,
                expected_bytes=r.expected_bytes, reported_bytes=r.reported_bytes,
                sentinel_intact=r.sentinel_intact, word_checked=False,
                wall_us=round(r.wall_ns / 1000, 3),
            ))

        # ---- is the instrument capable of failing? -------------------------
        # Assert the WRONG length on a known-good Burst. If this does not trip,
        # the length check above is not actually checking anything.
        print("\nINSTRUMENT CONTROL: asserting a deliberately wrong length.")
        probe = small[0]
        r = lane.run_command(probe)
        bogus = r._replace(expected_bytes=r.expected_bytes + 4)
        try:
            bogus.require_ok("instrument control")
        except RuntimeError as e:
            print(f"  length check fired as required: {str(e).splitlines()[0][:110]}")
        else:
            failures.append(
                "the length check did NOT fire on a deliberately wrong expectation "
                "-- it is not checking anything and none of the results above count"
            )
            print("  *** CONTROL FAILED: the length check passed a wrong length ***")

        write_rows(
            result_path(lane.manifest, "m4_tkeep_length"),
            ["burst_len", "samples", "partial_beat", "expected_bytes",
             "reported_bytes", "sentinel_intact", "word_checked", "wall_us"],
            rows, lane.manifest,
        )

    print()
    if failures:
        print(f"M4 FAILED ({len(failures)}):")
        for f in failures:
            print("   ", f)
        sys.exit(1)
    n_partial = sum(1 for r in rows if r["partial_beat"])
    print(f"M4 PASSED. {n_partial} partial-beat Bursts reported exactly "
          f"4*(burst_len+1) bytes with sentinels intact.")
    print("The #46 partial-tkeep decision is confirmed on silicon.")


if __name__ == "__main__":
    main()

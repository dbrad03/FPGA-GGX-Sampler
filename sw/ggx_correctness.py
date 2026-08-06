#!/usr/bin/env python3
"""M1 correctness: does the silicon produce the Samples the simulator does?

    sudo -E /usr/local/share/pynq-venv/bin/python3 sw/ggx_correctness.py [bitfile]

BIT-EXACT, NO TOLERANCE. The sim and the board run the same RTL, and the golden
Commands are reproducible bit-for-bit (numpy default_rng plus pure helpers), so
a single differing word is a real finding rather than a tolerance question. A
float model here would be a weaker gate that hides exactly the defects worth
finding -- see the same argument in sim/test_ggx_control_dma_wrapper.py.

The per-transfer BYTE COUNT is checked too, and it is not redundant. The host
assigns (burst, idx) by construction, so if it were the only thing labelling
Bursts the comparison could pass on a stream that leaked across a Command
boundary. The reported length is the one independent observation of where each
Burst actually ended.

Ends with a NEGATIVE CONTROL: one bit of seed_base flipped, which must fail.
A correctness script that has never been shown to fail is not evidence.
"""
import sys

from ggx_common import banner, bitfile_from_argv, check_command_beats, REPO
from ggx_driver import GgxLane


def collect(lane, commands, label):
    """Run the Commands and flatten to harness Samples, checking framing."""
    from harness import Sample

    samples, per_cmd = [], []
    for burst, cmd in enumerate(commands):
        r = lane.run_command(cmd)
        print(f"  [{label}] burst {burst}: burst_len={cmd.burst_len} "
              f"-> {r.reported_bytes} bytes (expect {r.expected_bytes}), "
              f"{r.wall_ns/1000:.1f} us")
        r.require_ok(f"{label} burst {burst}")
        per_cmd.append(r)
        for idx, word in enumerate(r.words.tolist()):
            samples.append(Sample(burst, idx, int(word), 1 if idx == cmd.samples - 1 else 0))
    return samples, per_cmd


def main():
    bit = bitfile_from_argv(sys.argv)
    check_command_beats()

    from ggx_command import golden_commands
    from harness import baseline_diff, parse_baseline

    golden_path = REPO / "sim" / "baselines" / "ggx_control_oct32.txt"
    expected = parse_baseline(golden_path.read_text())
    commands = golden_commands()

    with GgxLane(bit) as lane:
        banner("M1 CORRECTNESS -- hardware vs the golden baseline", lane.manifest)
        print(f"baseline: {golden_path.name}, {len(expected)} Samples")
        print(f"Commands: {[c.burst_len for c in commands]} "
              f"(-> {[c.samples for c in commands]} Samples)")

        actual, _ = collect(lane, commands, "hw")
        diffs = baseline_diff(expected, actual)
        if diffs:
            print(f"\nFAILED: {len(diffs)} difference(s) vs the baseline. First 20:")
            for d in diffs[:20]:
                print("   ", d)
            sys.exit(1)
        print(f"\nBIT-IDENTICAL to the baseline across {len(actual)} Samples.")

        # ---- negative control ------------------------------------------------
        # Flip one bit of the first Command's seed. If this does NOT produce a
        # mismatch, the comparison above proved nothing -- it would mean the
        # host is comparing something other than what the hardware returned.
        print("\nNEGATIVE CONTROL: flipping one bit of seed_base; this MUST fail.")
        c0 = commands[0]
        bad = c0._replace(seed=c0.seed ^ 1)
        r = lane.run_command(bad)
        r.require_ok("negative control")
        from harness import Sample

        bad_samples = [
            Sample(0, i, int(w), 1 if i == bad.samples - 1 else 0)
            for i, w in enumerate(r.words.tolist())
        ]
        bad_diffs = baseline_diff(expected[: bad.samples], bad_samples)
        if not bad_diffs:
            print("NEGATIVE CONTROL DID NOT FAIL -- a one-bit seed change produced")
            print("identical Samples. The comparison above is not measuring the")
            print("hardware and this run must not be reported as a pass.")
            sys.exit(1)
        print(f"  negative control failed as required "
              f"({len(bad_diffs)} differences, first: {bad_diffs[0]})")

    print("\nCORRECTNESS PASSED, and the instrument was shown capable of failing.")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""M1 smoke: does the Lane run on silicon at all?

    sudo -E /usr/local/share/pynq-venv/bin/python3 sw/ggx_smoke.py [bitfile]

The cheapest possible question, asked first, because everything downstream is
moot if the answer is no. One Command in, the right number of bytes out, and
data that is neither all-zero nor all-identical.

Deliberately NOT a correctness test -- that is ggx_correctness.py, which
compares bit-for-bit against the golden baseline. This one exists to tell a
dead board apart from a wrong one, quickly.
"""
import sys

from ggx_common import banner, bitfile_from_argv, check_command_beats
from ggx_driver import GgxLane


def main():
    bit = bitfile_from_argv(sys.argv)
    check_command_beats()

    from ggx_command import golden_commands

    cmd = golden_commands()[0]
    with GgxLane(bit) as lane:
        banner("M1 SMOKE -- first light", lane.manifest)
        print(f"Command: burst_len={cmd.burst_len} -> {cmd.samples} Samples, "
              f"{cmd.payload_bytes} bytes expected")
        r = lane.run_command(cmd)
        print(f"reported {r.reported_bytes} bytes, wall {r.wall_ns/1000:.1f} us, "
              f"sentinel {'intact' if r.sentinel_intact else 'CLOBBERED'}")
        r.require_ok("smoke")

        w = r.words
        assert w.size == cmd.samples, f"{w.size} words, expected {cmd.samples}"
        # Two ways a dead path looks alive. All-zero is a DMA that never wrote
        # (the buffer is pre-zeroed, so this is the signature). All-identical is
        # a stuck stream repeating one beat.
        assert not (w == 0).all(), (
            "every returned word is zero -- the receive buffer is pre-zeroed, so "
            "this is what 'the DMA never wrote anything' looks like"
        )
        assert len(set(w.tolist())) > 1, (
            f"all {w.size} words are identical (0x{int(w[0]):08x}) -- a stuck "
            f"stream, not a Burst"
        )
        print(f"first 4 words: {' '.join(f'{int(x):08x}' for x in w[:4])}")
        print(f"distinct words: {len(set(w.tolist()))}/{w.size}")

        # Decode a couple as a human-readable sanity print. NOT a gate: every
        # 32-bit word decodes to some unit direction, so this cannot fail and
        # must never be presented as if it could.
        try:
            from oct32_model import oct_decode

            for i in (0, 1):
                d = oct_decode(int(w[i]) & 0xFFFF, int(w[i]) >> 16)
                print(f"  sample[{i}] -> {d} (|d|={float((d**2).sum())**0.5:.6f})")
        except Exception as e:  # decode is a nicety; never fail the smoke on it
            print(f"  (decode print skipped: {e})")

    print("\nSMOKE PASSED -- the Lane produced a well-formed Burst on hardware.")
    print("Next: sw/ggx_correctness.py (bit-exact vs the golden baseline).")


if __name__ == "__main__":
    main()

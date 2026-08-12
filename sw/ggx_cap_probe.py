#!/usr/bin/env python3
"""Find the largest Burst this bitstream can actually transfer.

    sudo -E /usr/local/share/pynq-venv/bin/python3 sw/ggx_cap_probe.py [bitfile]

c_sg_length_width caps a transfer at 2^w - 1 bytes; at the default 14 that is
16,383 B, and 16,383/4 = 4,095.75, so the largest whole-Sample Burst is either
4,094 or 4,095 depending on whether the packed 8-byte beat forces the count
down. That is an arithmetic question nobody has resolved on paper, and it is
also the "problem" the width-20 bitstream exists to fix -- so it is worth
measuring rather than assuming.

Probes upward from a known-good size and reports the first failure, so the
result is the real edge rather than a bound. Failure here means a wrong reported
length, a clobbered sentinel, or a timeout -- all of which the driver detects.
"""
import sys

from ggx_common import banner, bitfile_from_argv
from ggx_driver import GgxLane


def works(lane, view, n):
    from ggx_command import Command

    try:
        r = lane.run_beats(Command(n - 1, 0xCAFE0000 + n, view, 0.33).beats(),
                           n, timeout_s=30.0)
        return r.length_ok and r.sentinel_intact, (
            f"reported {r.reported_bytes}, expected {r.expected_bytes}, "
            f"sentinel {'ok' if r.sentinel_intact else 'clobbered'}"
        )
    except Exception as e:
        return False, f"{type(e).__name__}: {str(e).splitlines()[0][:100]}"


def main():
    bit = bitfile_from_argv(sys.argv)
    from ggx_command import _tkeep_view

    view = _tkeep_view()
    with GgxLane(bit) as lane:
        banner("CAP PROBE -- the real maximum Burst", lane.manifest)
        cap = lane.max_samples
        print(f"manifest says c_sg_length_width={lane.manifest['c_sg_length_width']} "
              f"-> {lane.max_transfer_bytes} B -> {cap} Samples\n")

        # The driver refuses beyond its own cap, so probe up to it and then, if
        # that works, report that the cap was not observed to bind.
        lo = 1
        for n in (1, 2, 1024, cap - 2, cap - 1, cap):
            if n < 1 or n > cap:
                continue
            ok, why = works(lane, view, n)
            print(f"  n={n:>8}  {'OK  ' if ok else 'FAIL'}  {why}")
            if ok:
                lo = max(lo, n)
            else:
                print(f"\nFirst failure at n={n}; largest working Burst seen: {lo}")
                print(f"Expected cap from the manifest: {cap}")
                if lo < cap:
                    print("The transfer cap binds BELOW what the manifest implies --")
                    print("worth understanding before quoting the cap anywhere.")
                return
        print(f"\nLargest working Burst: {lo} Samples ({lo * 4} bytes).")
        print(f"Matches the manifest cap of {cap}; the driver's own limit was "
              f"reached without hardware refusing first.")


if __name__ == "__main__":
    main()

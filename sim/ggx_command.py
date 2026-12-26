#!/usr/bin/env python3
"""Command construction, shared by the cocotb benches and the board host.

ONE PLACE, DELIBERATELY. This module exists because two things now build the
same Command: sim/test_ggx_control.py, which produced the golden baseline in
sim/baselines/ggx_control_oct32.txt, and sw/ggx_driver.py, which DMAs Commands
at real silicon and compares what comes back against that baseline. If those two
ever construct the beats differently, the hardware comparison stops being a
comparison -- it silently becomes a test of one stimulus against another
stimulus' answers, and it fails in a way that looks like a hardware bug.

This is the same reasoning that put render_baseline() in one place in
sim/harness.py, applied to the input side instead of the output side.

PURE NUMPY, NO COCOTB. The board runs this under PYNQ's python3, which has no
cocotb and no simulator. Nothing here may import from a test module.

Field formats (hdl/axis_ggx_control.sv:29-33):
  view_x/y/z  Q1.31 signed
  alpha       UQ0.32 unsigned
  seed_base   raw 32-bit
  burst_len   16-bit INDEX, not a count -- a Command with burst_len=K yields
              K+1 Samples. See Command.samples.
  start       16-bit index of the Burst's first point in the Sobol sequence
"""
from typing import NamedTuple

import numpy as np

Q31 = 2**31
# burst_len occupies s00_axis_tdata[47:32] -- 16 bits, so a Burst tops out at
# 65,536 Samples no matter how large the DMA's transfer cap is.
BURST_LEN_MAX = 0xFFFF
MAX_SAMPLES_PER_BURST = BURST_LEN_MAX + 1


def u32(x):
    return x & 0xFFFF_FFFF


def float_to_uq032(f):
    if f <= 0.0:
        return 0
    if f >= 1.0:
        f = np.nextafter(1.0, 0.0)
    return int(np.floor(f * (2**32))) & 0xFFFF_FFFF


def float_to_q131(f):
    if f >= 1.0:
        f = np.nextafter(1.0, 0.0)
    if f < -1.0:
        f = -1.0
    v = int(np.round(f * Q31))
    if v > 0x7FFF_FFFF:
        v = 0x7FFF_FFFF
    if v < -0x8000_0000:
        v = -0x8000_0000
    return v & 0xFFFF_FFFF


def normalize3(v):
    v = np.asarray(v, dtype=np.float64)
    n = np.linalg.norm(v)
    if n < 1e-30:
        return np.array([0.0, 0.0, 0.0], dtype=np.float64)
    return (v / n).astype(np.float64)


def make_view(rng):
    """A random view direction in the upper hemisphere.

    Draws exactly three normals from `rng` and consumes nothing else -- the
    golden Commands depend on that draw count, so changing it invalidates
    sim/baselines/ggx_control_oct32.txt.
    """
    v = rng.normal(size=3)
    v[2] = abs(v[2]) + 1e-3
    return normalize3(v)


class Command(NamedTuple):
    """One Command, in the vocabulary CONTEXT.md fixes."""

    burst_len: int
    seed: int
    view: np.ndarray
    alpha: float
    start: int = 0
    matte: bool = False     # one beat; view and alpha are ignored

    @property
    def samples(self):
        """Samples in this Command's Burst. burst_len is an index, not a count."""
        return self.burst_len + 1

    @property
    def payload_bytes(self):
        """Bytes the S2MM transfer should report. 4 B/Sample, Oct32, ADR-0001.

        Note this is NOT rounded up to the 8-byte packed beat: an odd Sample
        count ends on a partial beat with tkeep=0x0F and the DMA's
        indeterminate-BTT logic reports the true byte count. Verifying that on
        silicon is the whole point of the tkeep measurement.
        """
        return 4 * self.samples

    @property
    def ends_on_partial_beat(self):
        """True when the final packed beat carries one Sample (tkeep 0x0F).

        EASY TO GET BACKWARDS, so it is computed here once rather than at every
        call site. The partial beat happens on an ODD SAMPLE COUNT, which means
        an EVEN burst_len -- because burst_len is an index. The golden Commands
        use burst_len 127/191/159, all odd, so all have even Sample counts and
        none of them exercises the partial beat at all.
        """
        return self.samples % 2 == 1

    def beats(self):
        """The 64-bit beats the host DMAs, in the order the wrapper documents.

        Three, or one for a matte Command. TLAST goes on the last either way.
        """
        beats = pack_command(self.burst_len, self.seed, self.view, self.alpha, self.start)
        return beats[:1] if self.matte else beats


def pack_command(burst_len, seed, view, alpha, start=0):
    """(burst_len, seed, view, alpha) -> the 3 beats of 64 bits.

    Beat0: {start[15:0], burst_len[15:0], seed_base[31:0]}   TLAST=0
    Beat1: {view_y[31:0], view_x[31:0]}                       TLAST=0
    Beat2: {alpha[31:0], view_z[31:0]}                        TLAST=1
    """
    # burst_len is SIXTEEN BITS in the Command layout, so it caps a Burst at
    # 65,536 Samples independently of the DMA's c_sg_length_width. Masking here
    # would silently issue a different Burst than the caller asked for and then
    # hang waiting for bytes that never arrive -- which is exactly what happens
    # at c_sg_length_width=20, where the transfer cap (262,143 Samples) is well
    # ABOVE this limit and the binding constraint moves here. Raise instead.
    if not 0 <= burst_len <= BURST_LEN_MAX:
        raise ValueError(
            f"burst_len {burst_len} does not fit the Command's 16-bit field "
            f"(max {BURST_LEN_MAX} = {BURST_LEN_MAX + 1} Samples). Masking it "
            f"would issue a shorter Burst than requested and stall the transfer."
        )
    if not 0 <= start <= 0xFFFF:
        raise ValueError(f"start index {start} does not fit the Command's 16-bit field")
    vx = float_to_q131(view[0])
    vy = float_to_q131(view[1])
    vz = float_to_q131(view[2])
    a = float_to_uq032(alpha)
    beat0 = (start << 48) | (burst_len << 32) | u32(seed)
    beat1 = (u32(vy) << 32) | u32(vx)
    beat2 = (u32(a) << 32) | u32(vz)
    return (beat0, beat1, beat2)


GOLDEN_SEED = 121


def golden_commands(rng=None):
    """The exact Commands that produced sim/baselines/ggx_control_oct32.txt.

    Pass `rng` to share a generator with a caller that draws from it AFTERWARDS
    -- sim/test_ggx_control.py reuses the same stream for its stall/pause
    pattern, so the Commands and the stalls are one reproducible sequence. The
    board host passes nothing and gets a fresh generator, which yields identical
    Commands because they are drawn first.

    Reproducible bit-for-bit: numpy's default_rng is a stability-guaranteed bit
    stream, and every helper above is pure. That is what lets the board compare
    against the baseline by EXACT EQUALITY rather than through a float model --
    the sim and the silicon run the same RTL, so a single differing bit is a
    real finding and not a tolerance question.

    Sample counts are 128 / 192 / 160 -- all EVEN, so none of these exercises
    the partial final beat. That case needs tkeep_commands().
    """
    if rng is None:
        rng = np.random.default_rng(GOLDEN_SEED)
    return [
        Command(127, 0x1234_5678, make_view(rng), 0.35),
        Command(191, 0x1020_3040, make_view(rng), 0.62),
        Command(159, 0xA5A5_55AA, make_view(rng), 0.12),
    ]


def _tkeep_view():
    """Fixed view/alpha for the tkeep set, from its OWN generator.

    Its own generator so this set never shares a draw order with
    golden_commands() -- otherwise adding a Command here would silently move the
    golden Commands and invalidate sim/baselines/ggx_control_oct32.txt.
    """
    return make_view(np.random.default_rng(4646))


def tkeep_commands_small():
    """Short tkeep Commands, cheap enough to carry a BIT-EXACT word oracle.

    EVEN burst_len -> ODD Sample count -> final beat carries one Sample with
    tkeep=0x0F. The odd burst_len entries are the POSITIVE CONTROL: they end on
    a full beat, proving the length instrument reports the expected value on the
    shape we already believe. Without that control, "the partial case reported
    the number I wanted" is not evidence that the instrument works at all.

    burst_len=0 is the sharpest case in the set: one Sample, one partial beat,
    4 bytes expected.

    44 Samples total, so the baseline captures in seconds.
    """
    view = _tkeep_view()
    partial = [0, 2, 4, 10]      # odd Sample count  -> tkeep 0x0F
    full = [1, 3, 5, 11]         # even Sample count -> tkeep 0xFF
    return [Command(b, 0x5EED_0000 + b, view, 0.41) for b in sorted(partial + full)]


def tkeep_commands_large():
    """Long tkeep Commands, checked on LENGTH AND SENTINEL ONLY.

    Deliberately no word oracle: burst_len=4094 is 4,095 Samples, which is hours
    of Icarus for a baseline that adds nothing the small set has not already
    established. What these support is a claim about the reported byte count at
    the transfer cap, not about arithmetic.

    Say exactly that in the result rather than implying they are word-checked. A
    gate that looks stronger than it is, is the failure this repo keeps
    re-learning.
    """
    view = _tkeep_view()
    partial = [100, 1000, 4094]
    full = [101, 1001, 4093]
    return [Command(b, 0x5EED_0000 + b, view, 0.41) for b in sorted(partial + full)]


def tkeep_commands():
    """Every tkeep Command, small first. Length/sentinel checks apply to all."""
    return tkeep_commands_small() + tkeep_commands_large()


def render_command_beats(commands):
    """Commands -> the canonical text form used by the beat baseline.

    One line per beat, 16 hex digits, blank-line-free, no timestamps or paths so
    a plain diff is a complete comparison -- same discipline as
    sim/harness.py's render_baseline().
    """
    return "".join(f"{b:016x}\n" for cmd in commands for b in cmd.beats())


# ---------------------------------------------------------------------------
# CLI, mirroring sim/sources.py --emit-tcl / --check-tcl
# ---------------------------------------------------------------------------
#   python sim/ggx_command.py --emit-beats    regenerate the beat baseline
#   python sim/ggx_command.py --check-beats   fail if it is out of date
#
# The beat baseline is the tripwire between this file and the golden Oct32
# baseline it feeds. If numpy's RNG, normalize3 or a Q-format helper ever moves,
# the Commands change, and every Oct32 comparison downstream would start failing
# with a mysterious word mismatch hundreds of Samples in. This makes that failure
# land here instead, on the first line, saying exactly what it is.
BEATS_BASELINE = "sim/baselines/ggx_control_commands.txt"

_BEATS_HEADER = """\
# Golden Command beats -- the 3 x 64-bit beats per Command, in issue order.
# Regenerate:  python sim/ggx_command.py --emit-beats
# Verify:      python sim/ggx_command.py --check-beats
#
# The host in sw/ asserts the beats it is about to DMA against this file BEFORE
# transferring, so a drift in Command construction fails loudly and immediately
# rather than as an Oct32 mismatch 480 Samples later.
"""


def _beats_text():
    return _BEATS_HEADER + render_command_beats(golden_commands())


def _main(argv):
    import sys
    from pathlib import Path

    root = Path(__file__).resolve().parent.parent
    path = root / BEATS_BASELINE
    if "--emit-beats" in argv:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(_beats_text())
        print(f"wrote {BEATS_BASELINE} ({len(golden_commands())} Commands)")
        return 0
    if "--check-beats" in argv:
        if not path.exists():
            print(f"{BEATS_BASELINE} is missing. Run: python sim/ggx_command.py --emit-beats")
            return 1
        if path.read_text() != _beats_text():
            print(
                f"{BEATS_BASELINE} is out of date -- Command construction has changed.\n"
                f"If that was deliberate, sim/baselines/ggx_control_oct32.txt is now\n"
                f"stale too and must be recaptured: python sim/harness.py baseline capture"
            )
            return 1
        print(f"{BEATS_BASELINE} is up to date")
        return 0
    print(__doc__)
    print("usage: python sim/ggx_command.py [--emit-beats|--check-beats]")
    return 2


if __name__ == "__main__":
    import sys

    sys.exit(_main(sys.argv[1:]))

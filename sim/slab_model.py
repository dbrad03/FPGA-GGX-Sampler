#!/usr/bin/env python3
"""Bit-accurate model of the ray-box slab test. The oracle for the RTL.

This is the Python twin of bvh/quant.hpp. The C++ is what swept the widths over
100k real Sponza rays (sim/bvh_quant_study.py); this is what
sim/test_bvh_slab2.py checks hdl/axis_bvh_slab2.sv against, so the RTL is
checked against the same model the width decision was made on rather than
against a second hand-written copy of the arithmetic.

Two models is one more than ideal, so `--check` replays the vector file the C++
emits and asserts bit-exact agreement. They cannot drift without that failing.

Dependency-free and deliberately obvious rather than clever -- the same rule
sim/oct32_model.py states about itself. Every value here is a Python int
standing for a fixed-width integer in the RTL; nothing is floating point.

    python3 sim/slab_model.py --check          # against bvh/out/slab_vectors.txt
    python3 sim/slab_model.py --check FILE

---------------------------------------------------------------------------
Why the arithmetic is shaped this way
---------------------------------------------------------------------------

A false HIT costs a wasted node visit. A false MISS deletes geometry from the
image. So every rounding is directed outward, and four rules carry it. The
reasoning is in bvh/quant.hpp; the short version is:

  1. Box coordinates were rounded OUTWARD when the tree was quantized, so the
     stored box contains the true box.
  2. The near distance rounds toward -inf and the far distance toward +inf.
  3. A per-axis EPS absorbs what cannot be rounded outward -- chiefly the ray
     ORIGIN's half-ULP error amplified by |inv_dir|, which reaches tens of ULPs
     of t on a grazing axis and is NOT covered by a constant.
  4. An axis past the inv_dir clamp is nearly parallel, not exactly parallel,
     so its slab is widened by how far the ray can still drift within t_max.
     Omitting this term cost 1.1% of Sponza's primaries a farther surface, and
     the rate did not move with either the coordinate width or EPS -- which is
     what identified it as structural rather than a precision shortfall.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
DEFAULT_VECTORS = REPO / "bvh" / "out" / "slab_vectors.txt"


class SlabFormat:
    """The widths, as measured by sim/bvh_quant_study.py.

    The defaults are the chosen point: zero false misses on both scenes and
    both ray classes, 6.3% worst-case cycle cost, and `diff` narrow enough that
    one multiply is one DSP48E1.
    """

    def __init__(self, coord_w=15, invd_int=9, t_frac=15, t_int=4, eps_ulp=0):
        self.coord_w = coord_w
        self.invd_int = invd_int
        self.t_frac = t_frac
        self.t_int = t_int
        self.eps_ulp = eps_ulp

    # inv_dir sits on the DSP48E1's 25-bit A port: sign + integer + fraction.
    @property
    def invd_frac(self):
        return 25 - 1 - self.invd_int

    # diff sits on the 18-bit B port. A coordinate is in [0,1] and an origin in
    # [-2,2), so the difference needs 3 bits of range above the sign -- which
    # is what caps coord_w at 15 for one-DSP-per-multiply.
    @property
    def diff_w(self):
        return self.coord_w + 3

    @property
    def t_shift(self):
        return self.coord_w + self.invd_frac - self.t_frac

    @property
    def t_max_q(self):
        return (1 << (self.t_int - 1 + self.t_frac)) - 1

    @property
    def t_min_q(self):
        return -(1 << (self.t_int - 1 + self.t_frac))

    @property
    def one_dsp_per_multiply(self):
        return self.diff_w <= 18

    # --- the RTL's port widths ---------------------------------------------
    # These mirror the derived localparams in hdl/axis_bvh_slab2.sv's parameter
    # list. They live here as well because the pack/unpack helpers below are the
    # test's only description of the wire format, and a second hand-written copy
    # of a bit layout is how a test ends up passing against the wrong fields.

    @property
    def box_w(self):
        # A coordinate reaches 2^coord_w because the host rounds hi outward.
        return self.coord_w + 1

    @property
    def o_w(self):
        return self.coord_w + 2

    @property
    def invd_w(self):
        return 25

    @property
    def eps_w(self):
        return self.t_frac + self.t_int

    @property
    def t_w(self):
        return self.t_frac + self.t_int

    @property
    def s00_bits(self):
        return 12 * self.box_w + self.t_w

    @property
    def ray_bits(self):
        return 3 * self.o_w + 3 * self.invd_w + 3 + 3 * self.eps_w

    @property
    def m00_bits(self):
        return 2 * (1 + self.t_w) + 1

    @staticmethod
    def _byte_round(bits):
        return ((bits + 7) // 8) * 8

    @property
    def s00_w(self):
        return self._byte_round(self.s00_bits)

    @property
    def ray_w(self):
        return self._byte_round(self.ray_bits)

    @property
    def m00_w(self):
        return self._byte_round(self.m00_bits)

    def __repr__(self):
        return (f"SlabFormat(coord_w={self.coord_w}, invd_int={self.invd_int}, "
                f"invd_frac={self.invd_frac}, t_frac={self.t_frac}, "
                f"t_int={self.t_int}, eps_ulp={self.eps_ulp})")


def shr_floor(v: int, s: int) -> int:
    """Right shift rounding toward -inf. Python's // already floors, and an
    arithmetic shift of a two's-complement value in the RTL does too -- which
    is why this side of the slab costs nothing."""
    if s <= 0:
        return v << (-s)
    return v >> s if v >= 0 else -((-v + (1 << s) - 1) >> s)


def shr_ceil(v: int, s: int) -> int:
    """Right shift rounding toward +inf. In the RTL this is the same shift with
    (2^s - 1) added first: one constant add, and the only cost asymmetry
    between the near and far sides of the slab."""
    if s <= 0:
        return v << (-s)
    return -shr_floor(-v, s)


def saturate(v: int, fmt: SlabFormat) -> int:
    """Clamp into the representable t range. A t past the bound is past the
    current hit distance either way, so saturation preserves every comparison
    the reduction makes."""
    return max(fmt.t_min_q, min(fmt.t_max_q, v))


def drift_of(t_max: int, fmt: SlabFormat) -> int:
    """How far an axis past the inv_dir clamp can still travel within t_max, in
    coordinate grid units. Rule 4. The RTL derives this from t_max by a
    constant shift rather than taking it as a port."""
    return shr_ceil(t_max, fmt.t_frac + fmt.invd_int - fmt.coord_w)


class SlabRay:
    """The ray context the traversal FSM loads once per ray, plus the t_max it
    refreshes per node."""

    def __init__(self, o, invd, degen, eps, t_max, fmt: SlabFormat):
        self.o = list(o)
        self.invd = list(invd)
        self.degen = list(degen)
        self.eps = list(eps)
        self.t_max = t_max
        self.fmt = fmt
        self.drift = drift_of(t_max, fmt)


def slab(ray: SlabRay, lo, hi):
    """One box. Returns (hit, t0); t0 is meaningless when hit is False.

    Per box this is 6 subtracts, 6 multiplies, 6 directed saturating shifts and
    a min/max reduction -- the operation counts docs/BVH_SCOPING.md §2 costs.
    """
    fmt = ray.fmt
    t0 = 0                # rays start at their origin
    t1 = ray.t_max
    s = fmt.t_shift

    for a in range(3):
        # The two subtracts.
        d_lo = lo[a] - ray.o[a]
        d_hi = hi[a] - ray.o[a]

        if ray.degen[a]:
            # Rule 4. Without the drift term this reads `d_lo <= 0 and
            # d_hi >= 0` and the test deletes geometry.
            if not (d_lo <= ray.drift and d_hi >= -ray.drift):
                return (False, 0)
            n, f = fmt.t_min_q, fmt.t_max_q
        else:
            # The two multiplies: diff on the DSP's 18-bit B port, inv_dir on
            # its 25-bit A port.
            p_lo = d_lo * ray.invd[a]
            p_hi = d_hi * ray.invd[a]

            # A negative inv_dir swaps which face is entered first. Swapping
            # after the multiply keeps it a 2:1 mux on the products rather than
            # a mux in front of the DSP operands.
            p_near, p_far = (p_hi, p_lo) if ray.invd[a] < 0 else (p_lo, p_hi)

            # Rules 2 and 3, then saturate.
            n = saturate(shr_floor(p_near, s) - ray.eps[a], fmt)
            f = saturate(shr_ceil(p_far, s) + ray.eps[a], fmt)

        if n > t0:
            t0 = n
        if f < t1:
            t1 = f
        if t0 > t1:
            return (False, 0)

    return (True, t0)


def slab2(ray: SlabRay, box0, box1):
    """Both children of an interior node, which is what the block does in one
    beat. Returns (hit0, t0_0, hit1, t0_1, near_is_1).

    `near_is_1` is the front-to-back ordering bit the traversal FSM consumes. A
    miss never wins and a tie keeps box 0, so the model and the RTL agree on an
    arbitrary but fixed choice.
    """
    hit0, t0_0 = slab(ray, box0[0], box0[1])
    hit1, t0_1 = slab(ray, box1[0], box1[1])
    near_is_1 = 1 if (hit1 and (not hit0 or t0_1 < t0_0)) else 0
    return (int(hit0), t0_0, int(hit1), t0_1, near_is_1)


# ---------------------------------------------------------------------------
# The wire format
# ---------------------------------------------------------------------------
# The only description of hdl/axis_bvh_slab2.sv's packed tdata layouts outside
# the RTL itself. Field order here and the generate loops there must agree; if
# they ever do not, every vector fails at once rather than subtly, which is the
# failure mode to want.


def _twos(value: int, width: int) -> int:
    """Two's-complement bit pattern of a signed value in `width` bits."""
    if not (-(1 << (width - 1)) <= value < (1 << (width - 1))):
        raise ValueError(f"{value} does not fit in {width} signed bits")
    return value & ((1 << width) - 1)


def _from_twos(bits: int, width: int) -> int:
    """Signed value of a two's-complement bit pattern."""
    bits &= (1 << width) - 1
    return bits - (1 << width) if bits >> (width - 1) else bits


def pack_ray(ray: SlabRay) -> int:
    """s_ray_tdata: o[3], then inv_dir[3], then the degenerate flags, then
    eps[3]. Note t_max is NOT here -- it rides with the box beat, because the
    traversal FSM shortens it as the closest hit moves in."""
    fmt = ray.fmt
    word = 0
    for a in range(3):
        word |= _twos(ray.o[a], fmt.o_w) << (a * fmt.o_w)
    base = 3 * fmt.o_w
    for a in range(3):
        word |= _twos(ray.invd[a], fmt.invd_w) << (base + a * fmt.invd_w)
    base += 3 * fmt.invd_w
    for a in range(3):
        word |= (ray.degen[a] & 1) << (base + a)
    base += 3
    for a in range(3):
        word |= (ray.eps[a] & ((1 << fmt.eps_w) - 1)) << (base + a * fmt.eps_w)
    return word


def pack_boxes(box0, box1, t_max: int, fmt: SlabFormat) -> int:
    """s00_axis_tdata: six lo coordinates, six hi, then t_max.

    Slab index is box*3 + axis, so box 0's three axes come first."""
    los = list(box0[0]) + list(box1[0])
    his = list(box0[1]) + list(box1[1])
    word = 0
    for i, v in enumerate(los):
        word |= (v & ((1 << fmt.box_w) - 1)) << (i * fmt.box_w)
    for i, v in enumerate(his):
        word |= (v & ((1 << fmt.box_w) - 1)) << ((6 + i) * fmt.box_w)
    word |= _twos(t_max, fmt.t_w) << (12 * fmt.box_w)
    return word


def pack_result(res, fmt: SlabFormat) -> int:
    """The inverse of unpack_result. Only the round-trip check in --check uses
    it, but a layout description that can only be read in one direction is one
    nobody can check."""
    hit0, t0_0, hit1, t0_1, near_is_1 = res
    tw = fmt.t_w
    return (_twos(t0_0, tw)
            | (hit0 & 1) << tw
            | _twos(t0_1, tw) << (tw + 1)
            | (hit1 & 1) << (2 * tw + 1)
            | (near_is_1 & 1) << (2 * tw + 2))


def unpack_result(word: int, fmt: SlabFormat):
    """m00_axis_tdata -> (hit0, t0_0, hit1, t0_1, near_is_1), the same tuple
    slab2() returns."""
    tw = fmt.t_w
    t0_0 = _from_twos(word, tw)
    hit0 = (word >> tw) & 1
    t0_1 = _from_twos(word >> (tw + 1), tw)
    hit1 = (word >> (2 * tw + 1)) & 1
    near_is_1 = (word >> (2 * tw + 2)) & 1
    return (hit0, t0_0, hit1, t0_1, near_is_1)


# ---------------------------------------------------------------------------
# The vector file
# ---------------------------------------------------------------------------

def parse_vectors(path: Path):
    """Read the file bvh/quant --emit-vectors writes.

    Returns (fmt, cases), where each case is (ray_fields, box0, box1, expected).
    The format is taken from the file's own header rather than assumed, so a
    vector file generated at different widths cannot be silently replayed
    against a model configured for others.
    """
    text = path.read_text().splitlines()
    fmt_kw = {}
    for line in text:
        if line.startswith("# format "):
            for tok in line[len("# format "):].split():
                key, _, val = tok.partition("=")
                if key in ("coord_w", "invd_int", "t_frac", "t_int", "eps_ulp"):
                    fmt_kw[key] = int(val)
    if not fmt_kw:
        raise SystemExit(f"{path} has no '# format' header -- regenerate it with "
                         "python3 sim/bvh_quant_study.py")
    fmt = SlabFormat(**fmt_kw)

    cases = []
    for line in text:
        if not line or line.startswith("#"):
            continue
        lhs, _, rhs = line.partition("|")
        f = [int(x) for x in lhs.split()]
        exp = tuple(int(x) for x in rhs.split())
        if len(f) != 25 or len(exp) != 5:
            raise SystemExit(f"{path}: malformed line with {len(f)} inputs and "
                             f"{len(exp)} outputs: {line!r}")
        ray = SlabRay(o=f[0:3], invd=f[3:6], degen=f[6:9], eps=f[9:12], t_max=f[12],
                      fmt=fmt)
        box0 = (f[13:16], f[16:19])
        box1 = (f[19:22], f[22:25])
        cases.append((ray, box0, box1, exp))
    return fmt, cases


def check(path: Path) -> int:
    if not path.exists():
        raise SystemExit(
            f"missing {path}\n"
            "Generate it with:  python3 sim/bvh_quant_study.py\n"
            "(it is gitignored -- regenerable, and ~4000 lines of derived data)"
        )
    fmt, cases = parse_vectors(path)
    print(f"{path}: {len(cases)} cases")
    print(f"  {fmt}")
    print(f"  diff_w={fmt.diff_w} t_shift={fmt.t_shift} "
          f"one_dsp_per_multiply={fmt.one_dsp_per_multiply}")

    bad = 0
    for i, (ray, box0, box1, exp) in enumerate(cases):
        got = slab2(ray, box0, box1)
        if got != exp:
            bad += 1
            if bad <= 10:
                print(f"  MISMATCH line {i}: model {got} != C++ {exp}")

        # The pack/unpack helpers are what sim/test_bvh_slab2.py drives the RTL
        # through, so a layout that cannot round-trip would make every RTL
        # comparison meaningless. Checked here, on real data, rather than
        # trusted.
        if unpack_result(pack_result(got, ray.fmt), ray.fmt) != got:
            raise SystemExit(f"line {i}: result pack/unpack is not a round trip")
        pack_ray(ray)
        pack_boxes(box0, box1, ray.t_max, ray.fmt)
    if bad:
        print(f"\nFAIL: {bad} of {len(cases)} disagree with the C++ twin.\n"
              "The two models have drifted; the RTL's oracle is not trustworthy.")
        return 1
    print(f"\nPASS: all {len(cases)} bit-exact against bvh/quant.")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Bit-accurate slab-test model.")
    ap.add_argument("--check", nargs="?", const=str(DEFAULT_VECTORS), metavar="FILE",
                    help="replay a vector file and assert bit-exact agreement")
    args = ap.parse_args()

    if args.check:
        return check(Path(args.check))

    fmt = SlabFormat()
    print("Slab-test model. Nothing to do without --check.")
    print(f"  chosen format: {fmt}")
    print(f"  diff_w={fmt.diff_w} (one DSP per multiply: {fmt.one_dsp_per_multiply})")
    print(f"  t_shift={fmt.t_shift} t range [{fmt.t_min_q}, {fmt.t_max_q}]")
    return 0


if __name__ == "__main__":
    sys.exit(main())

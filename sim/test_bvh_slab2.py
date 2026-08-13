#!/usr/bin/env python3
"""Does hdl/axis_bvh_slab2.sv agree, bit for bit, with the model that chose its
widths?

The oracle is sim/slab_model.py -- the same model sim/bvh_quant_study.py swept
over real Sponza rays to pick COORD_W, INVD_INT and the rest, and itself checked
bit-exact against the C++ twin in bvh/quant.hpp. So the RTL is checked against
the thing the width decision was made on, rather than against a second
hand-written copy of the arithmetic. That is the same rule
sim/test_oct32_encode.py states about sim/oct32_model.py.

Comparison is EXACT, not tolerant. Every value in this block is an integer of a
declared width; a tolerance here would only hide the class of bug worth finding.

Two phases:

  vectors   replay bvh/out/slab_vectors.txt -- real traversal traffic from
            Sponza, plus directed edge cases (axis-parallel rays, origin inside
            the box, zero-thickness boxes, both saturation directions,
            t_max = 0, all three axes degenerate, the ordering tie on identical
            boxes). The real cases prove the block works on the traffic it will
            see; the directed ones prove it works on the traffic that traffic
            happens not to contain.

  random    randomized rays and boxes against the model, with the ray context
            re-loaded between groups, to cover combinations the vector file's
            fixed sample does not.

Both phases run with backpressure applied at pseudo-random intervals, because
`pipe_en` gates every register in the block and a datapath that is only correct
when it never stalls is a datapath that is wrong.

    python3 sim/test_bvh_slab2.py

Prerequisite: the vector file, which is gitignored because it is derived.

    python3 sim/bvh_quant_study.py
"""
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

try:
    from cocotb.runner import check_results_file, get_runner
except ImportError:  # cocotb 2.x moved the runner
    from cocotb_tools.runner import check_results_file, get_runner

proj = Path(__file__).resolve().parent.parent
sys.path.append(str(proj / "sim"))
from slab_model import (  # noqa: E402
    DEFAULT_VECTORS, SlabFormat, SlabRay, pack_boxes, pack_ray, parse_vectors,
    slab2, unpack_result,
)
from sources import sources_for  # noqa: E402

TOP = "axis_bvh_slab2"


async def reset(clk, rst, cycles_held=3):
    """Active-low, synchronous -- the convention every core here uses."""
    rst.value = 1
    await RisingEdge(clk)
    rst.value = 0
    await ClockCycles(clk, cycles_held)
    rst.value = 1
    await RisingEdge(clk)


def group_by_ray(cases):
    """Consecutive cases sharing a ray context become one group.

    The ray context is a REGISTER LOAD, not a per-beat field: it is loaded once
    and applies to every box beat accepted after it. Driving it per beat would
    test a block this one deliberately is not -- see the interface note in the
    RTL header.
    """
    groups = []
    for ray, box0, box1, exp in cases:
        key = (tuple(ray.o), tuple(ray.invd), tuple(ray.degen), tuple(ray.eps))
        if groups and groups[-1][0] == key:
            groups[-1][2].append((ray, box0, box1, exp))
        else:
            groups.append((key, ray, [(ray, box0, box1, exp)]))
    return groups


async def run_groups(dut, fmt, groups, rng, label):
    """Drive every group, collect every result, compare in order.

    Expected values come from the model rather than from the vector file's
    right-hand side, so this same routine serves the randomized phase too; the
    vector phase asserts the two agree before it starts.
    """
    clk = dut.s00_axis_aclk
    expected = []
    actual = []

    async def collect():
        """Sample the master port every cycle tvalid and tready are both high."""
        while True:
            await RisingEdge(clk)
            if dut.m00_axis_tvalid.value == 1 and dut.m00_axis_tready.value == 1:
                actual.append(unpack_result(int(dut.m00_axis_tdata.value), fmt))

    collector = cocotb.start_soon(collect())

    for _, ray, cases in groups:
        # Load the ray context. It must not change while beats from the
        # previous ray are still in flight, so drain first.
        dut.s00_axis_tvalid.value = 0
        dut.m00_axis_tready.value = 1
        await ClockCycles(clk, 12)

        dut.s_ray_tvalid.value = 1
        dut.s_ray_tdata.value = pack_ray(ray)
        await RisingEdge(clk)
        dut.s_ray_tvalid.value = 0

        for (r, box0, box1, _) in cases:
            expected.append(slab2(r, box0, box1))
            dut.s00_axis_tdata.value = pack_boxes(box0, box1, r.t_max, fmt)
            dut.s00_axis_tvalid.value = 1
            # Wait for the beat to be accepted -- tready is pipe_en, so it goes
            # low whenever the consumer stalls.
            await RisingEdge(clk)
            while dut.s00_axis_tready.value == 0:
                await RisingEdge(clk)

            # Backpressure. The stall has to be able to land mid-burst, not
            # only between groups.
            if rng.random() < 0.25:
                dut.s00_axis_tvalid.value = 0
                dut.m00_axis_tready.value = 0
                await ClockCycles(clk, rng.randint(1, 4))
                dut.m00_axis_tready.value = 1

        dut.s00_axis_tvalid.value = 0

    dut.s00_axis_tvalid.value = 0
    dut.m00_axis_tready.value = 1
    await ClockCycles(clk, 40)   # drain: latency is 7, this is generous
    collector.kill()

    assert len(actual) == len(expected), (
        f"{label}: drove {len(expected)} beats but the block emitted "
        f"{len(actual)}. A count mismatch is a handshake bug, not an "
        f"arithmetic one -- check pipe_en and the valid chain before the sums."
    )

    bad = 0
    for i, (got, want) in enumerate(zip(actual, expected)):
        if got != want:
            bad += 1
            if bad <= 8:
                dut._log.error(
                    f"{label} beat {i}: RTL {got} != model {want}"
                    "  (hit0, t0_0, hit1, t0_1, near_is_1)"
                )
    assert bad == 0, f"{label}: {bad} of {len(expected)} beats disagree with the model"
    dut._log.info(f"{label}: {len(expected)} beats, all bit-exact")


@cocotb.test()
async def vectors(dut):
    """Replay the file bvh/quant emits: real Sponza traffic plus edge cases."""
    if not DEFAULT_VECTORS.exists():
        raise cocotb.result.TestFailure(
            f"missing {DEFAULT_VECTORS} -- generate it with "
            "`python3 sim/bvh_quant_study.py`. Skipping would make this test "
            "pass while checking nothing."
        )
    fmt, cases = parse_vectors(DEFAULT_VECTORS)

    # The RTL is elaborated at the defaults. A vector file generated at other
    # widths would compare a block against a model of a different block, and
    # every field would be misaligned rather than merely wrong.
    default = SlabFormat()
    for attr in ("coord_w", "invd_int", "t_frac", "t_int"):
        assert getattr(fmt, attr) == getattr(default, attr), (
            f"{DEFAULT_VECTORS} was generated with {attr}={getattr(fmt, attr)} "
            f"but the RTL is elaborated with {getattr(default, attr)}. "
            "Regenerate the vectors or re-parameterize the DUT."
        )

    # The file carries its own expected outputs. Assert the model reproduces
    # them before using the model as the oracle -- otherwise a drifted model
    # would quietly redefine what "correct" means.
    for i, (ray, box0, box1, exp) in enumerate(cases):
        assert slab2(ray, box0, box1) == exp, (
            f"{DEFAULT_VECTORS} line {i}: sim/slab_model.py disagrees with the "
            "C++ that wrote the file. Run `python3 sim/slab_model.py --check`."
        )

    cocotb.start_soon(Clock(dut.s00_axis_aclk, 5, units="ns").start())
    dut.s_ray_tvalid.value = 0
    dut.s00_axis_tvalid.value = 0
    dut.s00_axis_tlast.value = 0
    dut.s00_axis_tstrb.value = (1 << (fmt.s00_w // 8)) - 1
    dut.m00_axis_tready.value = 1
    await reset(dut.s00_axis_aclk, dut.s00_axis_aresetn)

    groups = group_by_ray(cases)
    dut._log.info(f"vectors: {len(cases)} cases in {len(groups)} ray contexts")
    await run_groups(dut, fmt, groups, random.Random(0xB147), "vectors")


@cocotb.test()
async def randomized(dut):
    """Random rays and boxes, to reach combinations the fixed sample does not.

    Rays are drawn in the quantized domain directly rather than by quantizing a
    random float ray: the point is to cover the block's input space, including
    inputs a real scene would rarely produce, and a generator that went through
    the scene transform could only produce what a scene produces.
    """
    fmt = SlabFormat()
    rng = random.Random(0x5CAB)

    one = 1 << fmt.coord_w
    invd_one = 1 << fmt.invd_frac
    invd_max = (1 << (fmt.invd_int + fmt.invd_frac)) - 1

    cases = []
    for _ in range(600):
        o, invd, degen, eps = [], [], [], []
        for _a in range(3):
            o.append(rng.randint(-one, one - 1))
            if rng.random() < 0.15:
                # Past the clamp: rule 4's path, which is where the one real
                # design bug in this block's history lived.
                degen.append(1)
                invd.append(0)
            else:
                degen.append(0)
                mag = rng.randint(invd_one, invd_max)
                invd.append(mag if rng.random() < 0.5 else -mag)
            # The EPS a real ray setup would compute for this inv_dir, plus
            # occasional slack, since the block must be correct for any EPS its
            # caller supplies.
            derived = (abs(invd[-1]) >> (fmt.coord_w + fmt.invd_frac - fmt.t_frac + 1)) + 2
            eps.append(derived + rng.choice([0, 0, 0, 1, 7]))

        t_max = rng.choice([
            fmt.t_max_q,
            rng.randint(0, fmt.t_max_q),
            rng.randint(0, 1 << fmt.t_frac),
            0,
        ])
        ray = SlabRay(o=o, invd=invd, degen=degen, eps=eps, t_max=t_max, fmt=fmt)

        # Boxes drawn uniformly over the cube almost all miss -- a first cut of
        # this test hit a box in 3.5% of cases, so the reduction and the
        # ordering bit were barely exercised. Most boxes are therefore built
        # AROUND a point on the ray, which is what makes the hit path and the
        # front-to-back compare actually run.
        def on_ray_box():
            # Inside this ray's own cull distance, or the box is built at a
            # point the traversal has already stopped looking at and the case
            # degenerates into another miss.
            t_reach = (t_max / (1 << fmt.t_frac)) * (1 << fmt.coord_w)
            t = rng.uniform(0.0, max(t_reach, 1.0))
            centre = []
            for a in range(3):
                if degen[a] or invd[a] == 0:
                    centre.append(o[a])       # no travel along a clamped axis
                else:
                    d_a = (1 << fmt.invd_frac) / invd[a]
                    centre.append(int(o[a] + t * d_a))
            lo, hi = [], []
            for a in range(3):
                # 0 and 1 stay in the draw -- a point box and a one-ULP box are
                # legal inputs -- but they miss almost by construction, so they
                # do not get to dominate the sample.
                half = rng.choice([0, 1, 8, 200, 200, 3000, 3000])
                c = max(0, min(one, centre[a]))
                lo.append(max(0, c - half))
                hi.append(min(one, c + half))
            return (lo, hi)

        def anywhere_box():
            lo, hi = [], []
            for _a in range(3):
                a_lo = rng.randint(0, one)
                # Zero-thickness boxes are legal and must not misbehave.
                a_hi = a_lo if rng.random() < 0.1 else rng.randint(a_lo, one)
                lo.append(a_lo)
                hi.append(a_hi)
            return (lo, hi)

        for _box in range(rng.randint(1, 6)):
            box0 = on_ray_box() if rng.random() < 0.75 else anywhere_box()
            box1 = on_ray_box() if rng.random() < 0.75 else anywhere_box()
            cases.append((ray, box0, box1, None))

    cocotb.start_soon(Clock(dut.s00_axis_aclk, 5, units="ns").start())
    dut.s_ray_tvalid.value = 0
    dut.s00_axis_tvalid.value = 0
    dut.s00_axis_tlast.value = 0
    dut.s00_axis_tstrb.value = (1 << (fmt.s00_w // 8)) - 1
    dut.m00_axis_tready.value = 1
    await reset(dut.s00_axis_aclk, dut.s00_axis_aresetn)

    groups = group_by_ray(cases)
    dut._log.info(f"randomized: {len(cases)} cases in {len(groups)} ray contexts")
    await run_groups(dut, fmt, groups, rng, "randomized")

    # Report what the random draw actually exercised. A randomized test that
    # never reached a branch is a randomized test that did not test it, and the
    # only way to know is to count.
    hits = sum(1 for r in (slab2(c[0], c[1], c[2]) for c in cases) if r[0] or r[2])
    degen_groups = sum(1 for _, ray, _ in groups if any(ray.degen))
    dut._log.info(
        f"randomized: {hits}/{len(cases)} cases hit at least one box; "
        f"{degen_groups}/{len(groups)} ray contexts had a degenerate axis"
    )


@cocotb.test()
async def boundaries(dut):
    """Cases sitting exactly on the hit/miss decision boundary.

    This test exists because the first version of this file did not have it and
    two deliberate mutations of the RTL survived a green run:

      * deleting rule 4's DRIFT term, which is the one real design bug this
        block's model had, and
      * making the far side of the slab truncate instead of rounding up,
        i.e. deleting half of rule 2.

    Both are conservative-widening terms. Each changes the answer only when the
    ray passes within a ULP or two of a box face, and random boxes essentially
    never land there -- 2,000 random cases put not one inside the window. A
    suite that cannot see those terms cannot see the difference between a slab
    test that is safe and one that quietly deletes geometry, which is the
    property this whole block is built around.

    So instead of hoping to land on a boundary, find it: hit() is monotone in
    each box face and in t_max, so bisect for the value where the model flips,
    then drive a bracket of cases either side of it. Every case is one ULP from
    changing its own answer, which is exactly where a rounding term shows.
    """
    fmt = SlabFormat()
    rng = random.Random(0xB0DE)
    one = 1 << fmt.coord_w
    invd_one = 1 << fmt.invd_frac
    invd_max = (1 << (fmt.invd_int + fmt.invd_frac)) - 1

    def make_ray(force_degen):
        o, invd, degen, eps = [], [], [], []
        degen_axis = rng.randrange(3) if force_degen else -1
        for a in range(3):
            o.append(rng.randint(0, one))
            if a == degen_axis:
                degen.append(1)
                invd.append(0)
            else:
                degen.append(0)
                mag = rng.randint(invd_one, invd_max)
                invd.append(mag if rng.random() < 0.5 else -mag)
            eps.append((abs(invd[-1]) >> (fmt.coord_w + fmt.invd_frac - fmt.t_frac + 1)) + 2)
        t_max = rng.randint(1 << (fmt.t_frac - 2), fmt.t_max_q)
        return SlabRay(o=o, invd=invd, degen=degen, eps=eps, t_max=t_max, fmt=fmt)

    def hit_of(ray, lo, hi):
        return slab2(ray, (lo, hi), (lo, hi))[0] == 1

    def bisect(pred, low, high):
        """Smallest v in [low, high] with pred(v) true, or None if pred never
        changes over the interval. pred must be monotone."""
        if pred(low):
            return None if pred(high) else None
        if not pred(high):
            return None
        while low < high:
            mid = (low + high) // 2
            if pred(mid):
                high = mid
            else:
                low = mid + 1
        return low

    cases = []
    for _trial in range(140):
        ray = make_ray(force_degen=rng.random() < 0.5)

        # Start from a box the ray actually passes through, so there is a
        # boundary to find in the first place.
        base_lo, base_hi = None, None
        for _try in range(40):
            centre = []
            for a in range(3):
                if ray.degen[a] or ray.invd[a] == 0:
                    centre.append(ray.o[a])
                else:
                    t = rng.uniform(0.0, (ray.t_max / (1 << fmt.t_frac)) * one)
                    centre.append(int(ray.o[a] + t * ((1 << fmt.invd_frac) / ray.invd[a])))
            half = rng.choice([16, 128, 1024])
            lo = [max(0, min(one, c - half)) for c in centre]
            hi = [max(0, min(one, c + half)) for c in centre]
            if hit_of(ray, lo, hi):
                base_lo, base_hi = lo, hi
                break
        if base_lo is None:
            continue

        def bracket(flip, setter):
            for delta in (-3, -2, -1, 0, 1, 2, 3):
                v = flip + delta
                got = setter(v)
                if got is not None:
                    cases.append(got)

        for a in range(3):
            # Raising lo pushes the near plane out: hit is monotone decreasing,
            # so bisect for the first lo that MISSES.
            def miss_at_lo(v, a=a):
                lo = list(base_lo)
                lo[a] = v
                return not hit_of(ray, lo, base_hi)

            flip = bisect(miss_at_lo, base_lo[a], one)
            if flip is not None:
                def set_lo(v, a=a):
                    if not (0 <= v <= one):
                        return None
                    lo = list(base_lo)
                    lo[a] = v
                    return (ray, (lo, list(base_hi)), (list(base_lo), list(base_hi)), None)
                bracket(flip, set_lo)

            # Lowering hi pulls the far plane in: bisect over the negated axis
            # so the predicate stays monotone increasing.
            def miss_at_hi(v, a=a):
                hi = list(base_hi)
                hi[a] = one - v
                return not hit_of(ray, base_lo, hi)

            flip = bisect(miss_at_hi, 0, one)
            if flip is not None:
                def set_hi(v, a=a):
                    val = one - v
                    if not (0 <= val <= one):
                        return None
                    hi = list(base_hi)
                    hi[a] = val
                    return (ray, (list(base_lo), hi), (list(base_lo), list(base_hi)), None)
                bracket(flip, set_hi)

        # t_max: shortening it eventually culls the box. This is the one that
        # moves rule 4's drift, since drift is derived from t_max.
        def miss_at_tmax(v):
            probe = SlabRay(o=ray.o, invd=ray.invd, degen=ray.degen, eps=ray.eps,
                            t_max=fmt.t_max_q - v, fmt=fmt)
            return not hit_of(probe, base_lo, base_hi)

        flip = bisect(miss_at_tmax, 0, fmt.t_max_q)
        if flip is not None:
            for delta in (-3, -2, -1, 0, 1, 2, 3):
                tv = fmt.t_max_q - (flip + delta)
                if not (0 <= tv <= fmt.t_max_q):
                    continue
                probe = SlabRay(o=ray.o, invd=ray.invd, degen=ray.degen, eps=ray.eps,
                                t_max=tv, fmt=fmt)
                cases.append((probe, (list(base_lo), list(base_hi)),
                              (list(base_lo), list(base_hi)), None))

    cocotb.start_soon(Clock(dut.s00_axis_aclk, 5, units="ns").start())
    dut.s_ray_tvalid.value = 0
    dut.s00_axis_tvalid.value = 0
    dut.s00_axis_tlast.value = 0
    dut.s00_axis_tstrb.value = (1 << (fmt.s00_w // 8)) - 1
    dut.m00_axis_tready.value = 1
    await reset(dut.s00_axis_aclk, dut.s00_axis_aresetn)

    groups = group_by_ray(cases)
    hits = sum(1 for c in cases if slab2(c[0], c[1], c[2])[0])
    dut._log.info(
        f"boundaries: {len(cases)} cases in {len(groups)} ray contexts, "
        f"{hits} hit and {len(cases) - hits} miss -- a balanced split is the "
        f"sign the bracket really straddles the boundary"
    )
    assert len(cases) > 500, (
        f"only {len(cases)} boundary cases were constructed; the bisection is "
        "not finding boundaries and this test is not testing what it claims"
    )
    await run_groups(dut, fmt, groups, rng, "boundaries")


def main():
    build = proj / "sim" / "sim_build"
    runner = get_runner(os.getenv("SIM", "icarus"))
    runner.build(
        sources=sources_for(TOP),
        hdl_toplevel=TOP,
        build_dir=build,
        always=True,
        build_args=["-Wall", "-I", str(proj / "hdl")],
        timescale=("1ns", "1ps"),
    )
    # check_results_file, explicitly. cocotb's Runner.test() only raises on a
    # failing testcase when it detects pytest; run as a plain script it prints
    # the failures and returns normally, so the process exits 0 and a red run
    # looks green to anything reading the exit code.
    check_results_file(runner.test(
        hdl_toplevel=TOP, test_module=Path(__file__).stem, build_dir=build,
    ))


if __name__ == "__main__":
    main()

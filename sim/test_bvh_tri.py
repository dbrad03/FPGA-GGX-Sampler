#!/usr/bin/env python3
"""axis_bvh_tri and axis_bvh_tri_div against sim/tri_model.py, bit for bit.

    pt/preview --scene S --check 6000 --vectors pt/out/tri_vectors.txt
    python sim/test_bvh_tri.py

Cases: the vectors (real tests from rays through the robot), random ones aimed to
land near edges, and hand-made corners. Each runs unstalled and with both sides
stalling at random; the tag proves order.
"""
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.runner import check_results_file, get_runner
from cocotb.triggers import FallingEdge, RisingEdge

proj = Path(__file__).resolve().parent.parent
sys.path.append(str(proj / "sim"))
import tri_model as m                                                           # noqa: E402
from sources import sources_for                                                 # noqa: E402

ONE = 1 << 17


def random_cases(rng, n):
    """Pick a point on or by a triangle, then the ray to it, so u, v and w are often
    zero, one, or an ULP to either side."""
    out = []
    while len(out) < n:
        size = rng.choice([40, 600, 9000, 30000])
        v0 = [rng.randint(size, ONE - 1 - size) for _ in range(3)]
        e1, e2 = ([rng.randint(-size, size) for _ in range(3)] for _ in range(2))
        u, v = rng.choice([(0, .4), (.4, 0), (.5, .5), (0, 0), (1, 0), (0, 1), (rng.random(), rng.random()), (-.01, .5)])
        o = [rng.randint(0, ONE - 1) for _ in range(3)]
        d = [a + u * b + v * c - x for a, b, c, x in zip(v0, e1, e2, o)]
        length = sum(x * x for x in d) ** .5 or 1
        d = [max(1 - ONE, min(ONE - 1, round(x / length * ONE) + rng.choice([0, 0, 0, 1, -1]))) for x in d]
        if rng.random() < .1:
            d = [-x for x in d]
        case = [o, d, v0, e1, e2]
        try:
            m.edges(*case)
        except AssertionError:
            continue                      # breaks the scene limits in tri.hpp
        out.append(case)
    return out


def ties(rng, each=12):
    """Cases exactly on, and one past, each limit in the edge test. Tiny operands make
    p and q a few units, so a search finds them."""
    want = {(k, i): [] for k in ("u", "v", "w") for i in (0, 1)} | {("flat", 0): []}
    while min(map(len, want.values())) < each:
        small = lambda n: [rng.randint(-n, n) for _ in range(3)]
        v0 = [rng.randint(1000, ONE - 1000) for _ in range(3)]
        n = rng.choice([6, 40])
        case = [[a + b for a, b in zip(v0, small(n))], small(60), v0, small(60), small(60)]
        det, tn, u, v, eu, ev = m.sums(*case)
        if tn <= 0:
            continue
        ok = {"u": u >= -eu, "v": v >= -ev, "w": u + v <= det + eu + ev}
        past = {"u": -eu - u, "v": -ev - v, "w": u + v - det - eu - ev}
        if det == 0:
            if all(ok.values()):
                want["flat", 0].append(case)
            continue
        for k in ok:
            if past[k] in (0, 1) and all(ok[j] for j in ok if j != k):
                want[k, past[k]].append(case)
    return [c for cases in want.values() for c in cases[:each]]


CORNERS = [
    [[0, 0, 0], [0, 0, ONE - 1], [100, 100, 5000], [0, 0, 0], [0, 900, 0]],              # no area
    [[0, 0, 0], [0, 0, ONE - 1], [0, 0, 5000], [900, 0, 0], [0, 900, 0]],                # through a vertex
    [[0, 0, 5000], [0, 0, ONE - 1], [0, 0, 5000], [900, 0, 0], [0, 900, 0]],             # distance zero
    [[0, 0, 5000], [ONE - 1, 0, 0], [100, -100, 5000], [900, 0, 0], [0, 900, 0]],        # in the plane
    [[0, 0, 0], [0, 0, 0], [0, 0, 5000], [900, 0, 0], [0, 900, 0]],                      # no direction
    [[ONE - 1] * 3, [1 - ONE, 0, 0], [0, ONE - 1, ONE - 1], [0, 900, 0], [0, 0, 900]],   # longest reach
    [[-ONE, 0, 0], [ONE - 1, 0, 0], [0, 0, 0], [0, 900, 0], [0, 0, 900]],                # s = -1 exactly
]


async def run(dut, beats, expect, unpack, stall, rng, limit):
    clk, got = dut.aclk, []
    dut.s_axis_tvalid.value = 0
    dut.m_axis_tready.value = 0
    dut.aresetn.value = 0
    for _ in range(4):
        await RisingEdge(clk)
    await FallingEdge(clk)
    dut.aresetn.value = 1
    sent = cycles = 0
    held = None
    while len(got) < len(expect):
        await FallingEdge(clk)
        offer = sent < len(beats) and (held is not None or rng.random() >= stall)
        dut.s_axis_tvalid.value = int(offer)
        if offer:
            dut.s_axis_tdata.value = beats[sent]
        held = sent if offer else None
        # Long closed spells as well as short ones, to fill the queue.
        dut.m_axis_tready.value = int(not stall or (rng.random() >= stall and cycles % 400 > 80))
        await RisingEdge(clk)
        if offer and dut.s_axis_tready.value:
            sent, held = sent + 1, None
        if dut.m_axis_tvalid.value and dut.m_axis_tready.value:
            got.append(unpack(int(dut.m_axis_tdata.value)))
        cycles += 1
        assert cycles < limit, f"stuck: {sent} in, {len(got)} of {len(expect)} out"
    bad = [i for i, (g, e) in enumerate(zip(got, expect)) if g != (i & 0xFFFF, e)]
    assert not bad, f"{len(bad)} of {len(expect)} differ, first {bad[0]}: got {got[bad[0]]}, want {expect[bad[0]]}"
    for _ in range(60):
        await RisingEdge(clk)
        assert not (dut.m_axis_tvalid.value and sent == len(beats) and dut.m_axis_tready.value and len(got) > len(expect)), "extra beat"
    return cycles


@cocotb.test()
async def matches_model(dut):
    cocotb.start_soon(Clock(dut.aclk, 6, units="ns").start())
    rng = random.Random(7)
    real = []
    for case, e, h in m.read_vectors():
        assert m.edges(*case) == e and m.divide(*e) == h, "sim/tri_model.py and pt/tri.hpp disagree"
        real.append(case)
    made = CORNERS + ties(rng) + random_cases(rng, 6000)
    edge = [m.edges(*c) for c in real + made]
    if os.environ["TRI_TOP"] == "axis_bvh_tri":
        beats = [m.pack_test(c, i) for i, c in enumerate(real + made)]
        want, unpack, per = edge, m.unpack_edges, 1
    else:
        # Mostly what passed, some misses, and quotients at the limits.
        edge = [e for i, e in enumerate(edge) if e[0] or i % 50 == 0]
        for _ in range(400):
            det = rng.randint(1, 1 << rng.randint(1, 41))
            pick = lambda top: min((1 << 42) - 1, max(0, rng.choice([0, top, top - 1, top + 1, rng.randint(0, top)])))
            edge.append((1, det, pick(8 * det), pick(det), pick(det)))
        beats = [m.pack_edges(e, i) for i, e in enumerate(edge)]
        want, unpack, per = [m.divide(*e) for e in edge], m.unpack_hit, 27
    hits = sum(w[0] for w in want)
    assert min(hits, len(want) - hits) > 50, "the cases are all of one kind"
    free = await run(dut, beats, want, unpack, 0, rng, per * len(beats) + 200)
    dut._log.info(f"{len(beats)} cases, {hits} hits, {free} cycles: {free / len(beats):.3f} each")
    assert free <= per * len(beats) + 40, "slower than it should be"
    await run(dut, beats, want, unpack, .4, rng, 40 * len(beats) * per)
    dut._log.info("the same with both sides stalling")


def main():
    for top in ("axis_bvh_tri", "axis_bvh_tri_div"):
        os.environ["TRI_TOP"] = top
        build = proj / "sim" / "sim_build" / top
        r = get_runner(os.getenv("SIM", "icarus"))
        r.build(sources=sources_for(top), hdl_toplevel=top, build_dir=build, always=True,
                build_args=["-Wall"], timescale=("1ns", "1ps"))
        check_results_file(r.test(hdl_toplevel=top, test_module=Path(__file__).stem, build_dir=build))


if __name__ == "__main__":
    main()

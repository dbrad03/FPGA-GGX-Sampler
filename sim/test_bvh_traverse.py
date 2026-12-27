#!/usr/bin/env python3
"""axis_bvh_traverse against the software tracer, bit for bit.

    pt/preview --scene S --spp 1 --dump-rtl pt/out/rtl --out pt/out/x
    python pt/soup.py pt/out/soup.pts                   and the same for ties and deep stacks
    python sim/test_bvh_traverse.py [BASE ...]          default pt/out/rtl

BASE_nodes.txt and BASE_tris.txt are the scene memories, BASE_rays.txt rays from a
real frame with trace_hw's answers. Rays go in as fast as they are taken, then again
with both sides stalling at random. The box and triangle steps taken must also add up
to the software's, which is what shows culling at work. Reports how close each pipeline comes to one
step a clock.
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
from sources import sources_for                                                 # noqa: E402
from tri_model import pack, unpack                                              # noqa: E402

TAG_W = 16


def rows(path):
    if not Path(path).exists():
        raise SystemExit(f"missing {path}; see the top of this file")
    return [list(map(int, line.split())) for line in open(path)]


def scene(base):
    nodes = []
    for r in rows(f"{base}_nodes.txt"):
        assert max(r[:12]) < 1 << 15 and min(r[:12]) >= 0, "a box coordinate needs more than 15 bits"
        # Boxes are written child by child, as the test takes them.
        nodes.append(pack([(x, 15) for x in r[:12]] + [(r[12], 16), (r[13], 16)]))
    tris = []
    for r in rows(f"{base}_tris.txt"):
        assert all(0 <= x < 1 << 17 for x in r[:3]) and all(abs(x) < 1 << 16 for x in r[3:]), "a triangle does not fit"
        tris.append(pack([(x, 17) for x in r]))
    rays = []
    for r in rows(f"{base}_rays.txt"):
        o, d, inv, deg, eps = (r[k:15:5] for k in range(5))
        assert all(-1 << 17 <= x < 1 << 17 for x in o + d) and max(eps) < 1 << 10, "a ray does not fit"
        hit, t, tri, u, v, steps, tests = r[15:]
        beat = [(x, 18) for x in o + d] + [(x, 25) for x in inv] + [(x, 1) for x in deg] + [(x, 10) for x in eps]
        rays.append((beat, (hit, t, tri, u, v) if hit else (0,) * 5, steps, tests))
    return nodes, tris, rays


async def run(dut, rays, stall, rng):
    clk = dut.aclk
    got, sent, cycles, steps, tests = {}, 0, 0, 0, 0
    offered = False
    while len(got) < len(rays):
        await FallingEdge(clk)
        offered = sent < len(rays) and (offered or rng.random() >= stall)
        dut.s_axis_tvalid.value = int(offered)
        if offered:
            dut.s_axis_tdata.value = pack(rays[sent][0] + [(sent, TAG_W)])
        dut.m_axis_tready.value = int(not stall or (rng.random() >= stall and cycles % 3000 > 900))
        await RisingEdge(clk)
        if offered and dut.s_axis_tready.value:
            sent, offered = sent + 1, False
        if dut.m_axis_tvalid.value and dut.m_axis_tready.value:
            t, tri, u, v, hit, tag = unpack(int(dut.m_axis_tdata.value), [25, 13, 13, 13, 1, TAG_W])
            assert tag not in got and tag < sent, f"ray {tag} answered twice or never sent"
            got[tag] = (hit, t, tri, u, v)
        steps += int(dut.b2_v.value)
        tests += int(dut.l2_v.value and dut.t_ready.value)
        cycles += 1
        assert cycles < 400 * len(rays) + 20000, f"stuck: {sent} in, {len(got)} of {len(rays)} out"
    bad = [i for i, r in enumerate(rays) if got[i] != r[1]]
    assert not bad, f"{len(bad)} of {len(rays)} rays differ, first {bad[0]}: got {got[bad[0]]}, want {rays[bad[0]][1]}"
    want = sum(r[2] for r in rays), sum(r[3] for r in rays)
    assert (steps, tests) == want, f"{steps} box and {tests} triangle steps, the software took {want}"
    return cycles


@cocotb.test()
async def matches_software(dut):
    nodes, tris, rays = scene(os.environ["BVH_BASE"])
    cocotb.start_soon(Clock(dut.aclk, 6, units="ns").start())
    for s in (dut.s_axis_tvalid, dut.m_axis_tready, dut.node_we, dut.tri_we, dut.aresetn):
        s.value = 0
    for _ in range(4):
        await RisingEdge(dut.aclk)
    for we, words in ((dut.node_we, nodes), (dut.tri_we, tris)):
        for i, w in enumerate(words):
            await FallingEdge(dut.aclk)
            we.value, dut.mem_addr.value, dut.mem_data.value = 1, i, w
        await FallingEdge(dut.aclk)
        we.value = 0
    dut.aresetn.value = 1
    rng = random.Random(3)
    hits, steps, tests = (sum(f(r) for r in rays) for f in (lambda r: r[1][0], lambda r: r[2], lambda r: r[3]))
    assert min(hits, len(rays) - hits) > 20, "the rays are all of one kind"
    n = await run(dut, rays, 0, rng)
    dut._log.info(f"{len(rays)} rays, {hits} hits, {n} cycles: {n / len(rays):.1f} a ray; "
                  f"box test {100 * steps / n:.0f}% busy, triangle test {100 * tests / n:.0f}%")
    await run(dut, rays, .5, rng)
    dut._log.info("the same with both sides stalling")


def main():
    top = "axis_bvh_traverse"
    params = {"TAG_W": TAG_W} | {k: int(os.environ[k]) for k in ("RAYS", "DIVIDERS") if k in os.environ}
    build = proj / "sim" / "sim_build" / top
    r = get_runner(os.getenv("SIM", "icarus"))
    r.build(sources=sources_for(top), hdl_toplevel=top, build_dir=build, always=True, parameters=params,
            build_args=["-Wall"], timescale=("1ns", "1ps"))
    for base in sys.argv[1:] or [proj / "pt" / "out" / "rtl"]:
        os.environ["BVH_BASE"] = str(Path(base).resolve())
        check_results_file(r.test(hdl_toplevel=top, test_module=Path(__file__).stem, build_dir=build))


if __name__ == "__main__":
    main()

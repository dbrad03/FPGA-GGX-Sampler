#!/usr/bin/env python3
"""pt_ray_setup against q::setup and q::box_ray of pt/shade_q.hpp, bit for bit.

    pt/preview --scene S --spp 1 --dump-rtl pt/out/rtl --out pt/out/x
    python sim/test_pt_ray_setup.py [BASE ...]          default pt/out/rtl

BASE_setup.txt holds the scene box, rays of a real frame and rays made to be awkward.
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
from tri_model import pack                                                      # noqa: E402

TAG_W = 16
OUT = [18] * 6 + [25] * 3 + [1] * 3 + [10] * 3 + [1]


def cases(path):
    if not Path(path).exists():
        raise SystemExit(f"missing {path}; see the top of this file")
    lines = [list(map(int, x.split())) for x in open(path)]
    box, rays = lines[0], []
    for r in lines[1:]:
        o, d, at, inv, flat, eps = (r[k:18:6] for k in range(6))
        want = list(zip(at + d + inv + flat + eps + [r[18]], OUT))
        care = pack([(-1 if r[18] else 0, 54)] + [(-1, w) for w in OUT[3:]])    # `at` of a miss is anything
        rays.append((pack([(x, 24) for x in o] + [(x, 18) for x in d]), pack(want), care, r[18]))
    return box, rays


async def run(dut, rays, stall, rng):
    sent = got = cycles = 0
    offered = False
    while got < len(rays):
        await FallingEdge(dut.aclk)
        offered = sent < len(rays) and (offered or rng.random() >= stall)
        dut.s_axis_tvalid.value = int(offered)
        if offered:
            dut.s_axis_tdata.value = rays[sent][0] | (sent & 0xffff) << 126
        dut.m_axis_tready.value = int(not stall or (rng.random() >= stall and cycles % 700 > 200))
        await RisingEdge(dut.aclk)
        if offered and dut.s_axis_tready.value:
            sent, offered = sent + 1, False
        if dut.m_axis_tvalid.value and dut.m_axis_tready.value:
            word, (_, want, care, _) = dut.m_axis_tdata.value.binstr, rays[got]
            n = sum(OUT)
            assert int(word[:-n], 2) == got & 0xffff, f"ray {got} came out as {int(word[:-n], 2)}"
            have = int(word[-n:].replace("x", "0"), 2)
            assert have & care == want & care, f"ray {got}: differs in bits {(have ^ want) & care:x}"
            got += 1
        cycles += 1
        assert cycles < 40 * len(rays) + 500, f"stuck: {sent} in, {got} out"
    return cycles


@cocotb.test()
async def matches_software(dut):
    box, rays = cases(os.environ["SETUP_FILE"])
    cocotb.start_soon(Clock(dut.aclk, 6, units="ns").start())
    for s in (dut.s_axis_tvalid, dut.m_axis_tready, dut.aresetn):
        s.value = 0
    dut.box_lo.value, dut.box_hi.value = pack([(x, 18) for x in box[:3]]), pack([(x, 18) for x in box[3:]])
    for _ in range(4):
        await RisingEdge(dut.aclk)
    await FallingEdge(dut.aclk)
    dut.aresetn.value = 1
    inside = sum(r[3] for r in rays)
    assert min(inside, len(rays) - inside) > 500, "the rays are all of one kind"
    n = await run(dut, rays, 0, random.Random(1))
    dut._log.info(f"{len(rays)} rays, {inside} meet the box, {n / len(rays):.2f} cycles a ray")
    assert n / len(rays) < 3.05
    await run(dut, rays, .4, random.Random(2))
    dut._log.info("the same with both sides stalling")


def main():
    top = "pt_ray_setup"
    build = proj / "sim" / "sim_build" / top
    r = get_runner(os.getenv("SIM", "icarus"))
    r.build(sources=sources_for(top), hdl_toplevel=top, build_dir=build, always=True, parameters={"TAG_W": TAG_W},
            build_args=["-Wall"], timescale=("1ns", "1ps"))
    for base in sys.argv[1:] or [proj / "pt" / "out" / "rtl"]:
        os.environ["SETUP_FILE"] = str(Path(f"{base}_setup.txt").resolve())
        check_results_file(r.test(hdl_toplevel=top, test_module=Path(__file__).stem, build_dir=build))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""pt_camera, pt_miss, pt_hit, pt_aim, pt_bounce and pt_blend against pt/shade_q.hpp, bit for bit.

    pt/preview --scene S --spp 1 --dump-rtl pt/out/rtl --out pt/out/x
    python sim/test_pt_shade.py [BASE ...]              default pt/out/rtl

BASE_miss.txt and so on hold events of a real frame and made-up ones, BASE_noise_miss.txt
misses with noise in every table. The Python that
the RTL is written from has to agree first, then the RTL.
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
sys.path += [str(proj / "sim"), str(proj / "hdl" / "gen")]
from shade import BLOCKS                                                        # noqa: E402
from sources import sources_for                                                 # noqa: E402
from tri_model import pack                                                      # noqa: E402

CFG = {"miss": ["floor_y", "kx", "cx", "kz", "cz", "floor_last0", "floor_last1", "floor_last2"], "aim": ["lift"], "blend": ["history"],
       "camera": ["cam_width", "cam_height"] + [f"cam_{n}{k}" for n in "wru" for k in range(3)]}


def cases(name, path):                          # -> block, settings, tables, [(in, {out: value or None})]
    if not Path(path).exists():
        raise SystemExit(f"missing {path}; see the top of this file")
    lines = [[None if x == "x" else int(x) for x in s.split()] for s in open(path)]
    g, at = BLOCKS[name](), 0
    cfg = dict(zip(CFG.get(name, []), lines[0]))
    at += bool(cfg)
    g.mem = {}
    tables = {"miss": [("sky", 1 << 14), ("fog", 513), ("ripple", 1024), ("gloss", 1024)], "blend": [("tone", 1024)]}
    if name in tables:
        for ram, n in tables[name]:
            t = []
            while len(t) < n:
                t += lines[at]
                at += 1
            assert len(t) == n
            g.mem[ram] = t + [0] * (-len(t) % 1024)
    ins = [v.kw["name"] for v in g.inputs]
    outs = {"miss": "live L0 L1 L2 thr0 thr1 thr2 p0 p1 p2 alpha a2", "hit": "p0 p1 p2 n0 n1 n2 ng0 ng1 ng2 L0 L1 L2",
            "aim": "x0 x1 x2 y0 y1 y2 wo0 wo1 wo2 o0 o1 o2 seed start matte", "camera": "d0 d1 d2",
            "blend": "mean0 mean1 mean2 n rgb0 rgb1 rgb2", "bounce": "live thr0 thr1 thr2 d0 d1 d2"}[name].split()
    given_back = [n for n, _ in g.outputs if n in ins and n not in outs]            # passed through
    assert sorted(outs + given_back) == sorted(n for n, _ in g.outputs)
    for x in lines[at:]: assert len(x) == len(ins) + len(outs)
    return g, cfg, [(dict(zip(ins, x)), dict(zip(outs + given_back, x[len(ins):] + [x[ins.index(n)] for n in given_back]))) for x in lines[at:]]


def check_model(g, cfg, events):
    for i, (given, want) in enumerate(events):
        for v in g.inputs: assert v.lo <= given[v.kw["name"]] <= v.hi, f"event {i}: {v.kw['name']} = {given[v.kw['name']]}"
        got = g.model({**given, **cfg})
        bad = {k: (got[k], w) for k, w in want.items() if w is not None and got[k] != w}
        assert not bad, f"{g.name} model, event {i} (got, want): {bad}"


async def run(dut, words, stall, rng):
    sent = got = cycles = 0
    offered = False
    while got < len(words):
        await FallingEdge(dut.aclk)
        offered = sent < len(words) and (offered or rng.random() >= stall)
        dut.s_axis_tvalid.value = int(offered)
        if offered: dut.s_axis_tdata.value = words[sent][0] | (sent & 0xffff) << words[sent][3]
        dut.m_axis_tready.value = int(not stall or (rng.random() >= stall and cycles % 3000 > 900))
        await RisingEdge(dut.aclk)
        if offered and dut.s_axis_tready.value: sent, offered = sent + 1, False
        if dut.m_axis_tvalid.value and dut.m_axis_tready.value:
            word, (_, want, care, _, n) = dut.m_axis_tdata.value.binstr, words[got]
            assert int(word[:-n], 2) == got & 0xffff, f"event {got} came out as {int(word[:-n], 2)}"
            have = int("".join(c if c in "01" else "0" for c in word[-n:]), 2)
            known = int("".join("1" if c in "01" else "0" for c in word[-n:]), 2)
            assert care & ~known == 0, f"event {got}: undefined bits {care & ~known:x}"
            assert have & care == want & care, f"event {got}: differs in bits {(have ^ want) & care:x}"
            got += 1
        cycles += 1
        assert cycles < 60 * len(words) + 2000, f"stuck: {sent} in, {got} out"
    return cycles


@cocotb.test()
async def matches_software(dut):
    name = dut._name.removeprefix("pt_")
    g, cfg, events = cases(name, os.environ["SHADE_FILE"])
    check_model(g, cfg, events)
    dut._log.info(f"{name}: the Python model agrees on {len(events)} events")
    iw, ow = [v.w for v in g.inputs], [(n, v.w) for n, v in g.outputs]
    words = [(pack(list(zip(given.values(), iw))), pack([(want[n] or 0, w) for n, w in ow]),
              pack([(0 if want[n] is None else -1, w) for n, w in ow]), sum(iw), sum(w for _, w in ow)) for given, want in events]
    cocotb.start_soon(Clock(dut.aclk, 6, units="ns").start())
    for s in (dut.s_axis_tvalid, dut.m_axis_tready, dut.aresetn): s.value = 0
    for n, v in cfg.items(): getattr(dut, n).value = v & (1 << len(getattr(dut, n))) - 1
    for n in g.mem: getattr(dut, f"{n}_we").value = 0
    for n, t in g.mem.items():
        for i, x in enumerate(t):
            await FallingEdge(dut.aclk)
            getattr(dut, f"{n}_we").value, dut.mem_addr.value, dut.mem_data.value = 1, i, x
        await FallingEdge(dut.aclk)
        getattr(dut, f"{n}_we").value = 0
    for _ in range(4): await RisingEdge(dut.aclk)
    await FallingEdge(dut.aclk)
    dut.aresetn.value = 1
    n = await run(dut, words, 0, random.Random(1))
    dut._log.info(f"{name}: {len(words)} events, {n / len(words):.2f} cycles each")
    assert n / len(words) < g.ii + .1
    await run(dut, words, .4, random.Random(2))
    dut._log.info(f"{name}: the same with both sides stalling")


def main():
    only = [a for a in sys.argv[1:] if a in BLOCKS] or list(BLOCKS)
    bases = [a for a in sys.argv[1:] if a not in BLOCKS] or [proj / "pt" / "out" / "rtl"]
    for name in only:
        top = f"pt_{name}"
        assert (proj / "hdl" / f"{top}.sv").read_text() == BLOCKS[name]().emit(), f"{top}.sv is out of date: python hdl/gen/shade.py"
        build = proj / "sim" / "sim_build" / top
        r = get_runner(os.getenv("SIM", "icarus"))
        r.build(sources=sources_for(top), hdl_toplevel=top, build_dir=build, always=True, parameters={"TAG_W": 16}, timescale=("1ns", "1ps"))
        for base in bases + [f"{b}_noise" for b in bases if name == "miss"]:
            os.environ["SHADE_FILE"] = str(Path(f"{base}_{name}.txt").resolve())
            check_results_file(r.test(hdl_toplevel=top, test_module=Path(__file__).stem, build_dir=build))


if __name__ == "__main__":
    main()

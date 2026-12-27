#!/usr/bin/env python3
"""Do overlapped Commands cost what they should, and change nothing else?

A Command used to own the Lane from its first beat to its Burst's last output,
~440 cycles + N. Commands now overlap, so two things need holding:

  COST      back to back, one Command every max(N + 1, BASIS_INTERVAL) cycles.
  CONTENT   the words a Command produces do not depend on its neighbours.

Two Command features are held here too, both against the Lane itself: a start
index gives the tail of the Burst that starts at 0, and a matte (one-beat) Command
gives the words of the same thing written out in three.

The content oracle is the Lane itself running each Command ALONE, drained before
the next is offered. That is exactly the old behaviour, needs no model, and is
exact to the bit, so any basis handed to the wrong Burst shows up. It cannot see
a defect common to both runs; sim/baselines/ggx_control_oct32.txt covers that.

    python sim/test_command_overlap.py
"""
import os
import sys
from pathlib import Path

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.runner import check_results_file, get_runner
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

proj = Path(__file__).resolve().parent.parent
sys.path.append(str(proj / "sim"))
from ggx_command import Command, make_view                                      # noqa: E402
from sources import sources_for                                                 # noqa: E402
from test_ggx_control import ensure_inv_sqrt_rom, ensure_trig_rom, reset        # noqa: E402

# One pass of the folded inverse-sqrt, accept to accept, inside u_basis: 12 sqrt
# steps, 16 divide steps and 3 cycles of handshake. Two such engines run in
# series on different Commands, so this is the interval and twice it is not.
BASIS_INTERVAL = 17


class Lane:
    """Drives Commands in and records every output word with its cycle."""

    def __init__(self, dut):
        self.dut, self.clk = dut, dut.s00_axis_aclk
        self.cycle, self.bursts, self.current = 0, [], []
        self.ready = lambda: 1

    async def start(self):
        d = self.dut
        d.s00_axis_tvalid.value = 0
        d.s00_axis_tlast.value = 0
        d.s00_axis_tstrb.value = 0xFF
        d.m00_axis_tready.value = 1
        cocotb.start_soon(Clock(self.clk, 5, units="ns").start())
        await reset(self.clk, d.s00_axis_aresetn, cycles_held=5, polarity=0)
        cocotb.start_soon(self._collect())

    async def _collect(self):
        d = self.dut
        while True:
            await FallingEdge(self.clk)
            d.m00_axis_tready.value = self.ready()
            await RisingEdge(self.clk)          # values sampled as the flops see them
            self.cycle += 1
            if d.m00_axis_tvalid.value and d.m00_axis_tready.value:
                self.current.append(int(d.m00_axis_tdata.value))
                if d.m00_axis_tlast.value:
                    self.bursts.append((self.cycle, self.current))
                    self.current = []

    async def send(self, cmd):
        d = self.dut
        beats = cmd.beats()
        for i, beat in enumerate(beats):
            await FallingEdge(self.clk)
            d.s00_axis_tdata.value = beat
            d.s00_axis_tlast.value = int(i == len(beats) - 1)
            d.s00_axis_tvalid.value = 1
            await RisingEdge(self.clk)
            while not d.s00_axis_tready.value:
                await RisingEdge(self.clk)
        await FallingEdge(self.clk)
        d.s00_axis_tvalid.value = 0

    async def until(self, n, limit=400_000):
        while len(self.bursts) < n:
            await ClockCycles(self.clk, 1)
            limit -= 1
            assert limit, f"timed out with {len(self.bursts)} of {n} Bursts out"


@cocotb.test()
async def command_interval(dut):
    """Back-to-back Commands cost max(N + 1, BASIS_INTERVAL), not setup + drain."""
    lane = Lane(dut)
    await lane.start()
    rng = np.random.default_rng(5)
    for n in (1, 8, 15, 16, 17, 31, 64):
        first = len(lane.bursts)
        for k in range(24):
            await lane.send(Command(n - 1, 100 + k, make_view(rng), 0.3))
        await lane.until(first + 24)
        ends = [c for c, _ in lane.bursts[first:]]
        # Skip the fill: the interval is a steady-state claim.
        gaps = [b - a for a, b in zip(ends[3:], ends[4:])]
        want = max(n + 1, BASIS_INTERVAL)
        dut._log.info(f"N={n:4d}: interval {gaps} cycles, expected {want}")
        assert max(gaps) <= want, f"N={n}: interval {gaps}, expected at most {want}"


@cocotb.test()
async def neighbours_do_not_change_a_burst(dut):
    """Each Command's words are the same alone and packed among others."""
    lane = Lane(dut)
    await lane.start()
    rng = np.random.default_rng(11)
    # One-Sample Bursts are the hard case (every beat is a hand-over), so they
    # come in runs; long ones let the basis queue fill behind them.
    sizes = [1, 1, 1, 1, 90, 1, 2, 3, 1, 150, 40, 1, 1, 32, 31, 30, 7, 1, 260, 1, 2, 1]
    cmds = [Command(n - 1, int(rng.integers(1 << 32)), make_view(rng),
                    float(rng.uniform(0.02, 0.98)), start=int(rng.integers(1 << 16)))
            for n in sizes]
    # Matte ones alone, in pairs and in a run, next to short and long neighbours.
    for i in (1, 4, 6, 9, 10, 12, 15, 16, 17, 20):
        cmds[i] = cmds[i]._replace(matte=True)

    for i, c in enumerate(cmds):
        await lane.send(c)
        await lane.until(i + 1)
        await ClockCycles(lane.clk, 5)
    alone = [w for _, w in lane.bursts]
    assert [len(w) for w in alone] == sizes, "TLAST in the wrong place when run alone"
    assert len({tuple(w) for w in alone}) == len(cmds), "oracle is degenerate"

    # Stall patterns: none, light, heavy, and long closed stretches, which park
    # results at the basis output with more Commands queued behind it.
    patterns = {
        "always ready": lambda: 1,
        "ready 70%": lambda: int(rng.random() < 0.7),
        "ready 25%": lambda: int(rng.random() < 0.25),
        "closed 900 of 1200": lambda: int(lane.cycle % 1200 >= 900),
    }
    for name, ready in patterns.items():
        lane.ready = ready
        first = len(lane.bursts)
        for c in cmds:
            await lane.send(c)
        await lane.until(first + len(cmds))
        await ClockCycles(lane.clk, 1500)
        packed = [w for _, w in lane.bursts[first:]]
        assert len(packed) == len(cmds) and not lane.current, (
            f"{name}: {len(packed)} Bursts for {len(cmds)} Commands")
        bad = [i for i, (a, b) in enumerate(zip(alone, packed)) if a != b]
        assert not bad, f"{name}: Bursts {bad} changed when overlapped"
        dut._log.info(f"{name}: {len(cmds)} Bursts identical to running alone")


@cocotb.test()
async def start_index_continues_the_sequence(dut):
    """Samples k.. of a Burst are the Burst that starts at k, across the wrap too."""
    lane = Lane(dut)
    await lane.start()
    view, seed = make_view(np.random.default_rng(3)), 0xC0FFEE
    base = Command(299, seed, view, 0.4)
    starts = [0, 1, 7, 64, 255, 290]
    cmds = [base] + [base._replace(burst_len=299 - k, start=k) for k in starts]
    # 65,530 .. 65,535 then 0 .. 9: the index is 16 bits and wraps.
    cmds += [base._replace(burst_len=15, start=65530), base._replace(burst_len=5, start=65530)]
    cmds += [base._replace(burst_len=0, start=k) for k in range(40)]
    for c in cmds:
        await lane.send(c)
    await lane.until(len(cmds))
    words = [w for _, w in lane.bursts]
    full = words[0]
    for k, w in zip(starts, words[1:]):
        assert w == full[k:], f"start {k} is not the tail of the Burst from 0"
    wrap, head = words[7], words[8]
    assert wrap == head + full[:10], "the index does not wrap to 0 after 65,535"
    assert len(set(head) & set(full)) == 0, "start 65,530 repeats the low indices"
    assert [w for (w,) in words[9:]] == full[:40], "one Sample at a time differs from a Burst"


@cocotb.test()
async def matte_is_the_long_form(dut):
    """One beat gives the words of view = normal, alpha = 1 spelled out, and is fast."""
    lane = Lane(dut)
    await lane.start()
    up = np.array([0.0, 0.0, 1.0])
    long = [Command(n - 1, 50 + n, up, 1.0, start=3 * n) for n in (1, 2, 37, 130)]
    for c in long + [c._replace(matte=True, view=np.zeros(3), alpha=0.1) for c in long]:
        await lane.send(c)
    await lane.until(8)
    words = [w for _, w in lane.bursts]
    assert words[:4] == words[4:], "a matte Command is not its three-beat form"

    first = len(lane.bursts)
    for k in range(200):
        await lane.send(Command(0, k, up, 1.0, matte=True))
    await lane.until(first + 200)
    ends = [c for c, _ in lane.bursts[first:]]
    per = (ends[-1] - ends[100]) / 99
    dut._log.info(f"matte, one Sample each: {per:.2f} cycles a Command")
    assert per <= 2.01, f"matte Commands cost {per:.2f} cycles, expected 2"

    # A blocked output must hold Commands at the input before the matte queue
    # overruns. Unguarded it reaches 67 of its 64 entries, near the 235th one-Sample
    # matte Command. An overwritten entry only shows if it is of the other kind, so
    # one glossy Command is walked across that point.
    for glossy in range(231, 241):
        runs = []
        for blocked in (0, 1500):
            first, opened = len(lane.bursts), lane.cycle + blocked
            lane.ready = lambda: int(lane.cycle >= opened)
            for k in range(250):
                await lane.send(Command(0, k, up, 0.3, matte=k != glossy))
            await lane.until(first + 250)
            runs.append([w for _, w in lane.bursts[first:]])
        assert runs[0] == runs[1], f"glossy at {glossy}: a blocked output changed the words"
    lane.ready = lambda: 1

    # Alternating: the matte ones should ride along in the glossy ones' 17 cycles.
    first = len(lane.bursts)
    for k in range(40):
        await lane.send(Command(0, k, up, 0.3, matte=bool(k & 1)))
    await lane.until(first + 40)
    ends = [c for c, _ in lane.bursts[first:]]
    per = (ends[-1] - ends[19]) / 10
    dut._log.info(f"glossy and matte in turn: {per:.1f} cycles a pair")
    assert per <= BASIS_INTERVAL + 1


def main():
    build = proj / "sim" / "sim_build"
    ensure_inv_sqrt_rom(build / "inv_sqrt_rom.mem", addr_bits=14)
    ensure_trig_rom(build / "ggx_trig_rom.mem")
    r = get_runner(os.getenv("SIM", "icarus"))
    r.build(sources=sources_for("axis_ggx_control"), hdl_toplevel="axis_ggx_control",
            build_dir=build, always=True, build_args=["-Wall", "-I", str(proj / "hdl")],
            timescale=("1ns", "1ps"))
    check_results_file(r.test(hdl_toplevel="axis_ggx_control",
                              test_module=Path(__file__).stem, build_dir=build))


if __name__ == "__main__":
    main()

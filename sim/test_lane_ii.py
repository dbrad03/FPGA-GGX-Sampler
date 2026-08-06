#!/usr/bin/env python3
"""Does the Lane actually sustain one Sample per clock?

Everything in the DDR analysis rests on 'the Lane sources 800 MB/s', i.e. II=1.
If it does not, the 327.7 us 'theoretical' the board measurements are compared
against is wrong and the shortfall is the Lane's, not the DMA's.

Measures the STEADY-STATE interval between output beats on the wrapper's packed
port, with tready held high, for one long Burst. Packed 2:1, so II=1 at the Lane
means one output beat every TWO cycles.
"""
import os, sys, statistics
from pathlib import Path
import cocotb
from cocotb.clock import Clock
from cocotb.runner import check_results_file, get_runner
from cocotb.triggers import ClockCycles, RisingEdge

proj = Path(__file__).resolve().parent.parent
sys.path.append(str(proj / "sim"))
from ggx_command import Command, _tkeep_view          # noqa: E402
from sources import sources_for                        # noqa: E402
from test_ggx_control import ensure_inv_sqrt_rom, ensure_trig_rom, reset  # noqa: E402


@cocotb.test()
async def lane_ii(dut):
    N = 400
    cmd = Command(N - 1, 0x1234, _tkeep_view(), 0.37)
    clk = dut.aclk
    cocotb.start_soon(Clock(clk, 5, units="ns").start())   # 200 MHz
    dut.m_axis_tready.value = 1
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tlast.value = 0
    dut.s_axis_tkeep.value = 0xFF
    await reset(clk, dut.aresetn, cycles_held=5, polarity=0)
    await ClockCycles(clk, 5)

    # Drive the 3 Command beats
    for i, b in enumerate(cmd.beats()):
        dut.s_axis_tdata.value = b
        dut.s_axis_tlast.value = 1 if i == 2 else 0
        dut.s_axis_tvalid.value = 1
        await RisingEdge(clk)
        while dut.s_axis_tready.value == 0:
            await RisingEdge(clk)
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tlast.value = 0

    # Record the cycle of every accepted output beat
    cycles, n = [], 0
    beats_expected = (N + 1) // 2
    for c in range(200000):
        await RisingEdge(clk)
        if dut.m_axis_tvalid.value and dut.m_axis_tready.value:
            cycles.append(c)
            n += 1
            if n >= beats_expected:
                break
    assert n == beats_expected, f"got {n} beats, expected {beats_expected}"

    gaps = [b - a for a, b in zip(cycles, cycles[1:])]
    steady = gaps[len(gaps) // 4:]          # drop the fill region
    hist = {}
    for g in steady:
        hist[g] = hist.get(g, 0) + 1
    span = cycles[-1] - cycles[0]
    dut._log.info(f"II: {beats_expected} packed beats, first at cycle {cycles[0]}, "
                  f"last at {cycles[-1]}, span {span} cycles")
    dut._log.info(f"II: steady-state gap histogram (cycles between beats): {sorted(hist.items())}")
    dut._log.info(f"II: mean gap {statistics.mean(steady):.3f}, median {statistics.median(steady)}")
    eff = (N / 2) / span * 2      # Samples per cycle, x2 because packed
    dut._log.info(f"II: sustained {N/span:.4f} Samples/cycle "
                  f"({N/span*200:.1f} MSample/s at 200 MHz)")
    dut._log.info(f"II: ideal would be 1.0000 Samples/cycle (200.0 MSample/s)")


def main():
    build = proj / "sim" / "sim_build"
    ensure_inv_sqrt_rom(build / "inv_sqrt_rom.mem", addr_bits=14)
    ensure_trig_rom(build / "ggx_trig_rom.mem")
    r = get_runner(os.getenv("SIM", "icarus"))
    r.build(sources=sources_for("axis_ggx_control_dma_wrapper"),
            hdl_toplevel="axis_ggx_control_dma_wrapper", build_dir=build,
            always=True, build_args=["-Wall", "-I", str(proj / "hdl")],
            timescale=("1ns", "1ps"))
    check_results_file(r.test(hdl_toplevel="axis_ggx_control_dma_wrapper",
                              test_module=Path(__file__).stem, build_dir=build))


if __name__ == "__main__":
    main()

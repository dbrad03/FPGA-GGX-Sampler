#!/usr/bin/env python3
"""Capture the word oracle for the odd-Sample-count (partial tkeep) check, #46.

    python sim/capture_tkeep_baseline.py

Writes sim/baselines/ggx_tkeep_oct32.txt in the same line format as
sim/baselines/ggx_control_oct32.txt, so sw/ggx_tkeep_length.py can compare
hardware output with harness.baseline_diff() and no second format exists.

WHY A SECOND BASELINE. The golden baseline cannot serve here. Its Commands are
burst_len 127/191/159 -> 128/192/160 Samples, all EVEN, so the partial final
beat that #46 turns on never fires in it. The partial beat needs an ODD Sample
count, i.e. an EVEN burst_len. Without this file the hardware tkeep check could
only assert the reported byte count, never that the Samples themselves survived
the partial-beat path.

WHY ONLY THE SHORT COMMANDS. ggx_command.tkeep_commands_small() is 44 Samples
and captures in seconds. The long ones (up to burst_len 4094 = 4,095 Samples)
would be hours of Icarus for a claim about the transfer CAP, which is a length
question, not an arithmetic one -- so they are checked on length and sentinel
only and the result says so plainly.

Drives axis_ggx_control directly, NOT the DMA wrapper: the wrapper packs two
Samples per beat, and the baseline's unit is one Sample. The hardware side
unpacks before comparing, so the comparison happens in Samples at both ends.
"""
import os
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.runner import check_results_file, get_runner
from cocotb.triggers import ClockCycles, RisingEdge

proj_path = Path(__file__).resolve().parent.parent
build_dir = proj_path / "sim" / "sim_build"

sys.path.append(str(proj_path / "sim"))

from ggx_command import tkeep_commands_small  # noqa: E402
from sources import sources_for  # noqa: E402
from test_ggx_control import (  # noqa: E402
    AXISDriver,
    AXISMonitor,
    ensure_inv_sqrt_rom,
    ensure_trig_rom,
    reset,
)

OUT_PATH = Path(os.getenv("GGX_TKEEP_BASELINE", proj_path / "sim" / "baselines" / "ggx_tkeep_oct32.txt"))

TKEEP_HEADER = """\
# Oct32 word oracle for the odd-Sample-count / partial-tkeep check (#46).
# Regenerate:  python sim/capture_tkeep_baseline.py
#
# Commands: ggx_command.tkeep_commands_small() -- EVEN burst_len gives an ODD
# Sample count gives a final packed beat carrying one Sample with tkeep=0x0F.
# The odd burst_len entries end on a full beat and are the positive control.
#
# The golden baseline (ggx_control_oct32.txt) cannot cover this: its Commands
# are burst_len 127/191/159, all odd, so all have EVEN Sample counts and none
# reaches the partial beat.
#
# Format matches ggx_control_oct32.txt exactly: <burst> <sample_idx> <hex> <tlast>
"""


@cocotb.test()
async def capture(dut):
    cmds = tkeep_commands_small()
    expected = sum(c.samples for c in cmds)

    beats = []
    mon = AXISMonitor(dut, "m00", dut.s00_axis_aclk,
                      callback=lambda t: beats.append((int(t["data"]), int(t["last"]))))
    drv = AXISDriver(dut, "s00", dut.s00_axis_aclk, "M")
    rdy = AXISDriver(dut, "m00", dut.s00_axis_aclk, "S")

    cocotb.start_soon(Clock(dut.s00_axis_aclk, 10, units="ns").start())
    await reset(dut.s00_axis_aclk, dut.s00_axis_aresetn, cycles_held=5, polarity=0)
    await ClockCycles(dut.s00_axis_aclk, 5)
    beats.clear()

    # Hold ready high for the whole capture. This is the clean reference run --
    # backpressure behaviour is the wrapper bench's job, not this file's.
    rdy.append({"type": "ready_high", "duration": 400 * expected + 8000})

    for cmd in cmds:
        for i, b in enumerate(cmd.beats()):
            drv.append({"type": "write_beat", "data": b, "last": 1 if i == 2 else 0})

    limit = 4000 + 500 * expected
    for _ in range(limit):
        if len(beats) >= expected:
            break
        await RisingEdge(dut.s00_axis_aclk)
    else:
        raise AssertionError(
            f"timeout: {len(beats)} of {expected} Samples after {limit} cycles"
        )
    # Keep watching: an over-long stream is as wrong as a short one, and only
    # visible after the expected count is met.
    await ClockCycles(dut.s00_axis_aclk, 200)
    assert len(beats) == expected, (
        f"{len(beats) - expected} extra Sample(s) beyond the expected {expected}"
    )

    # Split on TLAST and check the framing against each Command's own count
    # before anything is written -- a baseline captured from a mis-framed run
    # would then certify that framing forever.
    lines, pos = [], 0
    for burst, cmd in enumerate(cmds):
        got = beats[pos:pos + cmd.samples]
        pos += cmd.samples
        lasts = [i for i, (_, last) in enumerate(got) if last]
        assert lasts == [cmd.samples - 1], (
            f"burst {burst} (burst_len={cmd.burst_len}): TLAST on beats {lasts}, "
            f"expected only beat {cmd.samples - 1}"
        )
        for idx, (word, last) in enumerate(got):
            lines.append(f"{burst} {idx} {word:08x} {last}\n")

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(TKEEP_HEADER + "".join(lines))
    dut._log.info(
        f"tkeep baseline: {expected} Samples from {len(cmds)} Commands -> {OUT_PATH}"
    )


def main():
    ensure_inv_sqrt_rom(build_dir / "inv_sqrt_rom.mem", addr_bits=14)
    ensure_trig_rom(build_dir / "ggx_trig_rom.mem")
    runner = get_runner(os.getenv("SIM", "icarus"))
    runner.build(
        sources=sources_for("axis_ggx_control"),
        hdl_toplevel="axis_ggx_control",
        build_dir=build_dir,
        always=True,
        build_args=["-Wall", "-I", str(proj_path / "hdl")],
        timescale=("1ns", "1ps"),
    )
    # check_results_file explicitly: cocotb's Runner.test() only raises under
    # pytest, so a failing capture would otherwise exit 0 and write nothing while
    # looking like success.
    check_results_file(
        runner.test(
            hdl_toplevel="axis_ggx_control",
            test_module=Path(__file__).stem,
            build_dir=build_dir,
        )
    )
    assert OUT_PATH.exists(), "capture reported success but wrote no baseline"
    print(f"wrote {OUT_PATH}")


if __name__ == "__main__":
    main()

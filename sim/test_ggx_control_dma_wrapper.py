#!/usr/bin/env python3
"""Black-box bench for hdl/axis_ggx_control_dma_wrapper.v (issue #41).

The wrapper IS the PS-facing contract: it defines the Command beat layout the
host DMA writes and the Sample beat layout the host DMA reads. Nothing else in
the repo defines them, and until this file nothing checked them. The cost of
that gap is on record -- the wrapper declared a 128-bit output stream carrying a
32-bit Oct32 payload for the whole Oct32 era, so 96 of every 128 bits reaching
DDR were hardwired zero, and it surfaced only as a timing failure (-2.083 ns at
4a507af) rather than as a test.

DRIVES AND OBSERVES THE WRAPPER'S OWN PORTS ONLY. No hierarchical taps into
u_axis_ggx_control or below -- that is the specific failure mode already
recorded against sim/test_ggx_control.py, whose gates sit inside the DUT and
therefore cannot see a wrapper corrupting what it forwards. A bench that reaches
inside proves nothing about the contract.

TWO PHASES, ONE FILE. The runner elaborates the design twice:

  reference : toplevel axis_ggx_control. Drives the Command set straight at the
              control and dumps its Oct32 output stream to JSON. This is the
              "direct-to-axis_ggx_control run with the same fields" the ticket
              asks the wrapper to match.
  wrapper   : toplevel axis_ggx_control_dma_wrapper. Drives the same Commands at
              the wrapper's boundary and compares BIT-IDENTICALLY against that
              dump.

Bit-identity, not a tolerance: this bench asks whether the wrapper transports
and frames faithfully, never whether the numbers are right. Numerical accuracy
belongs to the bias gate in sim/test_ggx_control.py and must not be duplicated
here at a looser bound -- a second, weaker accuracy gate is worse than none.

THE STREAM IS PACKED 2:1 (issue #46). M_AXIS is 64 bits carrying two Oct32
Samples per beat, Sample 2k in the low half and Sample 2k+1 in the high half.
That is a bandwidth change, not a width restoration -- see the WIDTH HISTORY
block in the wrapper. Because the reference phase captures the control's
unpacked 32-bit stream, every wrapper comparison below unpacks first and
compares SAMPLES; the beat framing is checked separately, as framing, so that a
packing bug and a transport bug cannot be confused for each other.

An odd Sample count is the case worth writing tests for: its final beat carries
one Sample with tkeep = 0x0F. See test_odd_sample_count_ends_on_a_partial_beat.

THERE IS NO THROUGHPUT GATE HERE, AND THAT IS A MEASURED DECISION, NOT AN
OVERSIGHT. ADR-0003 names "II=1 survives" as the property to check first when
elastic behaviour changes, so one was written: capture the cycle span of the
reference run, re-measure it on the wrapper, and fail if the packer stretched
it. It was then deleted, because this stimulus cannot support it. The reference
run emits 32 Samples over 2,231 cycles -- about 70 cycles per Sample, because
axis_ggx_control is latency-bound here and its per-burst work dominates. The
packer's cadence is 2 cycles per beat. A packer defect would therefore have to
be ~35x worse than the packer's entire budget before it moved the span at all,
so the gate passed on every mutation tried, including one that deliberately
gated the swallow on the downstream ready.

Worth recording WHY that particular mutation is not even a defect, since it
looks like one: gating the swallow on `pack_tready` costs nothing in steady
state. Throughput there is set by whatever rate the downstream accepts beats,
and both versions accept 2 Samples per accepted beat. It is a shallower buffer,
not a slower one. The version in the RTL is still preferred -- it accepts
unconditionally into a register that is by construction empty -- but the
difference is one Sample of elasticity, and no black-box test at this boundary
can see it.

The honest statement of coverage is therefore: this bench gates CONTENT and
FRAMING exhaustively, and does not gate RATE at all. Rate belongs to a bench
whose stimulus is rate-bound. Do not add a span check back without first making
the source stream faster than the packer.
"""
import cocotb
import json
import os
import re
import sys
from pathlib import Path
from typing import NamedTuple

import numpy as np
from cocotb.clock import Clock
from cocotb.runner import check_results_file, get_runner
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge
from cocotb.utils import get_sim_time

from sources import sources_for
from test_ggx_control import (
    AXISDriver,
    AXISMonitor,
    ensure_inv_sqrt_rom,
    ensure_trig_rom,
    float_to_q131,
    float_to_uq032,
    make_view,
    reset,
)

test_file = os.path.basename(__file__).replace(".py", "")
proj_path = Path(__file__).resolve().parent.parent
build_dir = proj_path / "sim" / "sim_build"

# Set by the runner. "reference" elaborates axis_ggx_control, "wrapper"
# elaborates the DMA wrapper; the tests below select on it so that both phases
# can live in one file and share one Command set.
PHASE = os.getenv("GGX_WRAPPER_PHASE", "wrapper")
REF_PATH = Path(os.getenv("GGX_WRAPPER_REF", str(build_dir / "dma_wrapper_ref.json")))

# The two elaborations spell the same AXI-Stream boundary differently: the
# internal ports are s00_/m00_ with tstrb, the DMA-facing ones are s_/m_ with
# tkeep. Everything below is written against these names, so the identical
# stimulus drives both.
if PHASE == "reference":
    S_PREFIX, M_PREFIX, STRB_NAME = "s00", "m00", "axis_tstrb"
    CLK_NAME, RSTN_NAME = "s00_axis_aclk", "s00_axis_aresetn"
else:
    S_PREFIX, M_PREFIX, STRB_NAME = "s", "m", "axis_tkeep"
    CLK_NAME, RSTN_NAME = "aclk", "aresetn"


class WrapperMonitor(AXISMonitor):
    """AXISMonitor that also records tkeep.

    The base monitor records data and TLAST only. With a packed stream tkeep is
    payload, not decoration: it is the sole thing distinguishing a final beat
    carrying one Sample from one carrying two, so a bench that cannot see it
    cannot see the odd-length case at all.
    """

    STRB_SIGNAL = STRB_NAME

    async def _monitor_recv(self):
        rising_edge = RisingEdge(self.clock)
        strb = getattr(self.bus, self.STRB_SIGNAL)
        while True:
            await rising_edge
            if self.bus.axis_tvalid.value and self.bus.axis_tready.value:
                self.transactions += 1
                self._recv(
                    {
                        "data": int(self.bus.axis_tdata.value),
                        "keep": int(strb.value),
                        "last": int(self.bus.axis_tlast.value),
                        "cycle": int(get_sim_time(units="ns") // 10),
                    }
                )


class WrapperDriver(AXISDriver):
    STRB_SIGNAL = STRB_NAME


# ---------------------------------------------------------------------------
# The Command set
# ---------------------------------------------------------------------------
# One set serves every test, so a single reference capture covers all of them.
# Field semantics per hdl/axis_ggx_control.sv:33 -- `burst_len` is an INDEX, not
# a count: the control emits burst_len + 1 Samples. burst_len=0 is therefore the
# smallest legal Command and produces exactly one Sample.
#
# The last two Commands are identical except for seed_base. That pair is the
# cross-Command leakage check: back to back with no idle beats, each must still
# produce exactly the Samples it produces alone, and the two must differ. Both
# carry an ODD Sample count, deliberately: an even pair cannot see the failure
# this test exists for. With 2:1 packing, a packer that did not flush its held
# low half at TLAST would pair the first Command's leftover Sample with the
# second Command's first Sample, and every later Sample would shift by one --
# but only when the first Command's count is odd. An even/even pair leaves the
# packer empty at the boundary and the bug is invisible.
#
# Sample counts here: 1 (odd), 2, 12 (even), 7 (odd), 5 + 5 (odd, back to back).
class Command(NamedTuple):
    """One Command, in the vocabulary CONTEXT.md fixes."""

    name: str
    burst_len: int
    seed_base: int
    view: np.ndarray
    alpha: float

    @property
    def samples(self):
        """Samples in this Command's Burst. burst_len is an index, not a count."""
        return self.burst_len + 1

    def beats(self):
        """The 3 beats the wrapper's header documents, in issue order.

        This is the byte-lane assertion. The wrapper's only input is the beat
        layout, so if it reordered fields or lanes the control behind it would
        receive different seeds/views and every Sample word would move -- which
        is why a bit-identity comparison against the direct run pins the layout
        without the bench ever inspecting the Command downstream.
        """
        vx = float_to_q131(self.view[0])
        vy = float_to_q131(self.view[1])
        vz = float_to_q131(self.view[2])
        a = float_to_uq032(self.alpha)
        return (
            ((self.burst_len & 0xFFFF) << 32) | (self.seed_base & 0xFFFF_FFFF),
            (vy << 32) | vx,
            (a << 32) | vz,
        )


_rng = np.random.default_rng(4241)
_V0, _V1, _V2, _V3, _VB = (make_view(_rng) for _ in range(5))

COMMANDS = [
    Command("min_burst",    0, 0x1234_5678, _V0, 0.35),
    Command("two_samples",  1, 0x0BAD_C0DE, _V1, 0.62),
    Command("multi_beat",  11, 0xA5A5_55AA, _V2, 0.12),
    Command("odd_burst",    6, 0x0DD_00DD5, _V3, 0.28),
    Command("b2b_first",    4, 0x5EED_0001, _VB, 0.47),
    Command("b2b_second",   4, 0x5EED_0002, _VB, 0.47),
]


def command(name):
    """Look a Command up by name, never by position.

    The tests select their stimulus through here so that reordering or
    inserting a Command cannot silently re-point a test at a different one.
    """
    for i, cmd in enumerate(COMMANDS):
        if cmd.name == name:
            return i, cmd
    raise KeyError(f"no Command named {name!r}")


# Oct32 payload width, ADR-0001. One Sample is 32 bits and that has not changed;
# what changed in #46 is how many Samples ride one beat.
OCT32_W = 32

# The packed DMA-facing beat: two Oct32 Samples, low half first. 64 is not
# padding and must never become one -- every one of these 64 bits is payload
# whenever tkeep is 0xFF, and the only beat that is ever half empty is the final
# beat of an odd-length Burst.
PACKED_W = 64
SAMPLES_PER_BEAT = PACKED_W // OCT32_W
FULL_KEEP = (1 << (PACKED_W // 8)) - 1        # 0xFF, two Samples
HALF_KEEP = (1 << (OCT32_W // 8)) - 1         # 0x0F, one Sample in the low half


def beats_for(n_samples):
    """Packed beats a Burst of `n_samples` Samples occupies."""
    return (n_samples + SAMPLES_PER_BEAT - 1) // SAMPLES_PER_BEAT


# ---------------------------------------------------------------------------
# Boundary
# ---------------------------------------------------------------------------

class Boundary:
    """Everything that touches a DUT pin, rebuilt per test.

    Per test, not once per simulation, because cocotb kills every task spawned
    inside a test when that test ends -- including the clock, the monitor's
    receive loop and the drivers' send threads. A shared Boundary looks like it
    works and then the second test runs with no clock at all, which Icarus
    reports as "simulator shut down prematurely" rather than as anything to do
    with the DUT.

    The stale objects from the previous test keep their handles but their tasks
    are already dead, so nothing else drives these wires.
    """

    def __init__(self, dut):
        self.dut = dut
        self.clk = getattr(dut, CLK_NAME)
        self.rstn = getattr(dut, RSTN_NAME)
        self.beats = []
        self.cmd_cycles = []
        self.mon = WrapperMonitor(dut, M_PREFIX, self.clk, callback=self._on_beat)
        # Watches the Command side too, so a test can assert on WHEN beats were
        # accepted and not just on what came back. "Issued without idle cycles"
        # is otherwise an untested claim in a docstring.
        self.cmd_mon = WrapperMonitor(dut, S_PREFIX, self.clk, callback=self._on_cmd_beat)
        self.drv = WrapperDriver(dut, S_PREFIX, self.clk, "M")
        self.tready = getattr(dut, f"{M_PREFIX}_axis_tready")
        self._ready_task = None

    def _on_beat(self, transaction):
        self.beats.append(
            (int(transaction["data"]), int(transaction["keep"]), int(transaction["last"]))
        )

    def _on_cmd_beat(self, transaction):
        self.cmd_cycles.append(int(get_sim_time(units="ns") // 10))

    def take(self):
        out = list(self.beats)
        self.beats.clear()
        return out

    def set_ready(self, pattern):
        """Drive m_axis_tready from `pattern(cycle) -> 0|1`, forever.

        Driven here rather than through AXISDriver's "S" role because that role
        takes a fixed duration in cycles: a burst that outlived its duration
        would stall on a wire nothing is driving any more, and the test would
        fail as a phantom lost beat.
        """
        if self._ready_task is not None:
            self._ready_task.kill()
        self._ready_task = cocotb.start_soon(self._drive_ready(pattern))

    async def _drive_ready(self, pattern):
        i = 0
        while True:
            await FallingEdge(self.clk)
            self.tready.value = int(pattern(i))
            i += 1

    def issue(self, cmd, gaps=()):
        """Queue one Command's 3 beats. `gaps` inserts idle cycles before beats 1, 2."""
        b0, b1, b2 = cmd.beats()
        for i, (data, last) in enumerate(((b0, 0), (b1, 0), (b2, 1))):
            if i and i - 1 < len(gaps):
                self.drv.append({"type": "pause", "duration": int(gaps[i - 1])})
            self.drv.append({"type": "write_beat", "data": data, "last": last})

    async def drain(self, expected, settle=250):
        """Wait for exactly `expected` beats, then prove no more arrive.

        Beats, not Samples: on the wrapper's packed port those differ, and the
        caller converts with beats_for(). Counting the wrong unit here would
        make every odd-length Burst time out one beat short of its expectation.

        The trailing settle is not padding: "exactly burst_len Samples" is only
        half-checked by counting up to the expected number. An over-long stream
        -- a duplicated beat, a stale Sample leaking out of a skid buffer -- is
        invisible unless you keep watching after the count is met.
        """
        limit = 3000 + 400 * expected
        for _ in range(limit):
            if len(self.beats) >= expected:
                break
            await RisingEdge(self.clk)
        else:
            raise AssertionError(
                f"timeout after {limit} cycles: {len(self.beats)} of {expected} "
                f"Sample beats arrived at the wrapper's m_axis port"
            )
        await ClockCycles(self.clk, settle)
        assert len(self.beats) == expected, (
            f"{len(self.beats) - expected} extra Sample beat(s) after the expected "
            f"{expected}: the wrapper emitted more than the Commands asked for"
        )
        return self.take()


async def boundary(dut):
    """Fresh clock, fresh reset, fresh drivers. Call once at the top of a test."""
    b = Boundary(dut)
    cocotb.start_soon(Clock(b.clk, 10, units="ns").start())
    b.set_ready(lambda i: 1)
    await reset(b.clk, b.rstn, cycles_held=5, polarity=0)
    await ClockCycles(b.clk, 5)
    b.take()  # anything the reset shook loose is not this test's stimulus
    b.cmd_cycles.clear()
    return b


def split_by_last(beats):
    """Beat list -> one list per Command, cut on TLAST."""
    out, cur = [], []
    for beat in beats:
        cur.append(beat)
        if beat[-1]:
            out.append(cur)
            cur = []
    assert not cur, f"{len(cur)} beat(s) after the final TLAST -- unterminated burst"
    return out


def unpack(label, beats):
    """Packed 64-bit beats -> (Sample words, framing complaints).

    Returns the complaints rather than asserting, so a caller comparing several
    Bursts reports every one of them instead of dying on the first. The Samples
    are returned regardless, so a framing failure and a transport failure are
    both visible from one run instead of masking each other.

    The framing rules, all of which are the wrapper's contract with the DMA:
      - every beat but the last carries two Samples (tkeep 0xFF);
      - the last carries two (0xFF) or, for an odd Sample count, one in the LOW
        half (0x0F) -- contiguous from the LSB, which is what the S2MM
        indeterminate-BTT byte counter requires;
      - TLAST on the last beat and only there.
    """
    samples, bad = [], []
    for i, (data, keep, last) in enumerate(beats):
        final = i == len(beats) - 1
        if last != int(final):
            bad.append(f"{label}: beat {i} TLAST {last}, expected {int(final)}")
        if keep == FULL_KEEP:
            n = SAMPLES_PER_BEAT
        elif keep == HALF_KEEP and final:
            n = 1
        else:
            where = "final beat" if final else f"beat {i} (not the final beat)"
            bad.append(
                f"{label}: tkeep 0x{keep:02x} on {where}; expected "
                f"0x{FULL_KEEP:02x}"
                + (f", or 0x{HALF_KEEP:02x} for one Sample" if final else "")
            )
            n = SAMPLES_PER_BEAT
        for k in range(n):
            samples.append((data >> (k * OCT32_W)) & ((1 << OCT32_W) - 1))
    return samples, bad


def ref_samples(per_cmd):
    """Reference capture (one 32-bit beat per Sample) -> plain Sample words."""
    return [word for word, *_ in per_cmd]


def diff_samples(label, got, exp):
    """First few Sample-level differences, most useful first."""
    if len(got) != len(exp):
        return [f"{label}: {len(got)} Samples, expected {len(exp)}"]
    return [
        f"{label}: Sample {i} 0x{g:08x} != 0x{e:08x}"
        for i, (g, e) in enumerate(zip(got, exp))
        if g != e
    ]


def load_reference():
    assert REF_PATH.exists(), (
        f"no reference capture at {REF_PATH} -- the 'reference' phase must run "
        f"before the 'wrapper' phase (see dma_wrapper_runner)"
    )
    ref = json.loads(REF_PATH.read_text())
    assert ref["commands"] == [c.name for c in COMMANDS], (
        "the reference capture was taken with a different Command set; delete "
        f"{REF_PATH} and re-run"
    )
    return [[tuple(b) for b in per_cmd] for per_cmd in ref["samples"]]


def check_burst(cmd, beats, ref):
    """One Burst against its reference: framing, then Samples. Returns complaints.

    Beat count is checked before unpacking, because "12 beats where 6 were
    expected" localises a packing failure immediately, whereas the Sample-level
    diff it would otherwise produce reads as 12 wrong Samples.
    """
    exp_samples = ref_samples(ref)
    exp_beats = beats_for(len(exp_samples))
    if len(beats) != exp_beats:
        return [
            f"{cmd.name}: {len(beats)} packed beats for {len(exp_samples)} "
            f"Samples, expected {exp_beats} ({SAMPLES_PER_BEAT} Samples per beat)"
        ]
    got_samples, bad = unpack(cmd.name, beats)
    return bad + diff_samples(cmd.name, got_samples, exp_samples)


def assert_bit_identical(cmds, got_per_cmd, ref_per_cmd, why):
    """Every Burst matches the direct-to-control reference, bit for bit."""
    assert len(got_per_cmd) == len(cmds), (
        f"{why}: {len(got_per_cmd)} Bursts from {len(cmds)} Commands -- TLAST "
        f"framing is wrong"
    )
    failures = []
    for cmd, got, exp in zip(cmds, got_per_cmd, ref_per_cmd):
        failures += check_burst(cmd, got, exp)
    assert not failures, f"{why} (first 8):\n  " + "\n  ".join(failures[:8])


# ---------------------------------------------------------------------------
# Phase: reference
# ---------------------------------------------------------------------------

@cocotb.test(skip=PHASE != "reference")
async def capture_direct_control_reference(dut):
    """Drive the Command set straight at axis_ggx_control and record its output.

    No stalls and no gaps: the reference is the clean run every wrapper case is
    compared against, so any deviation seen later is the wrapper's, not the
    stimulus's.
    """
    b = await boundary(dut)
    total = sum(c.samples for c in COMMANDS)
    for cmd in COMMANDS:
        b.issue(cmd)
    beats = await b.drain(total)

    per_cmd = split_by_last(beats)
    assert len(per_cmd) == len(COMMANDS), (
        f"reference: {len(per_cmd)} Bursts for {len(COMMANDS)} Commands"
    )
    for cmd, samples in zip(COMMANDS, per_cmd):
        assert len(samples) == cmd.samples, (
            f"reference: Command {cmd.name} produced {len(samples)} Samples, "
            f"expected burst_len+1 = {cmd.samples}"
        )

    REF_PATH.parent.mkdir(parents=True, exist_ok=True)
    REF_PATH.write_text(
        json.dumps(
            {
                "commands": [c.name for c in COMMANDS],
                "samples": [[list(s) for s in per] for per in per_cmd],
            },
            indent=1,
        )
    )
    dut._log.info(f"reference: {total} Samples from axis_ggx_control -> {REF_PATH}")


# ---------------------------------------------------------------------------
# Phase: wrapper
# ---------------------------------------------------------------------------

@cocotb.test(skip=PHASE != "wrapper")
async def test_sample_beat_carries_two_oct32_words(dut):
    """Case 2. M_AXIS is 64 bits carrying two Oct32 Samples -- payload, not padding.

    The width assertion is still the point of this test, but the bar moved with
    #46. 64 bits is legitimate here only because two Samples ride each beat; the
    thing that must still fail is a stream WIDER than its payload, which is the
    bug that shipped for the whole Oct32 era. Data comparison cannot catch that
    on its own -- a wider stream zero-EXTENDS, so 0x0000...WORD and 0xWORD have
    the same integer value and a bit-identity check on tdata passes a 128-bit
    stream carrying 32 bits of payload.

    What separates this width from that one is that every bit is accounted for:
    the packing tests below decode BOTH halves of each beat and compare them
    against distinct reference Samples, so a beat whose upper half were padding
    would fail there, not merely here.
    """
    assert len(dut.m_axis_tdata) == PACKED_W, (
        f"M_AXIS_TDATA_WIDTH is {len(dut.m_axis_tdata)}, must be {PACKED_W}: "
        f"{SAMPLES_PER_BEAT} Oct32 Samples per beat (#46). Widening beyond the "
        f"packed payload is dead DDR traffic and forces a width converter into "
        f"the block design -- see the WIDTH HISTORY note in "
        f"hdl/axis_ggx_control_dma_wrapper.v"
    )
    assert len(dut.m_axis_tkeep) == PACKED_W // 8, (
        f"m_axis_tkeep is {len(dut.m_axis_tkeep)} bits, must be {PACKED_W // 8} "
        f"-- the odd-length final beat is signalled by tkeep and nothing else"
    )
    assert len(dut.s_axis_tdata) == 64, (
        f"S_AXIS_TDATA_WIDTH is {len(dut.s_axis_tdata)}, must be 64: the Command "
        f"beat layout is defined on 64-bit beats"
    )


@cocotb.test(skip=PHASE != "wrapper")
async def test_command_layout_matches_direct_control(dut):
    """Case 1. The wrapper is transparent: same Commands in, same Samples out.

    Bit-identity against the direct-to-axis_ggx_control run pins the Command
    field order and byte lanes: the wrapper's only input is the beat layout, so
    if it swapped seed_base with burst_len, or view_y with view_x, the control
    behind it would receive different fields and every Sample word would move.

    NO oct_decode ROUND-TRIP GATE HERE, DELIBERATELY. The ticket asks for one
    ("assert that oct_decode of m_axis_tdata round trips"), and it was written
    and then removed, because it cannot fail: oct_unproject normalises, so EVERY
    one of the 2^32 possible words decodes to a unit direction and re-encodes to
    within 1 LSB of itself. Measured over 20,000 random words: 0 failures. It
    would have been a gate that passes on garbage, sitting directly above the
    comparison that does the real work -- this project has already been burned
    once by a gate fed by nothing, and adding another one knowingly is worse
    than the coverage it pretends to add. What actually pins the Sample layout
    is the bit-identity below plus the width assertion in the previous test.
    """
    b = await boundary(dut)
    ref = load_reference()
    total = sum(beats_for(c.samples) for c in COMMANDS)

    for cmd in COMMANDS:
        b.issue(cmd)
    per_cmd = split_by_last(await b.drain(total))

    assert_bit_identical(
        COMMANDS, per_cmd, ref,
        "the wrapper's stream differs from a direct axis_ggx_control run with "
        "the same fields",
    )


@cocotb.test(skip=PHASE != "wrapper")
async def test_burst_len_and_tlast(dut):
    """Case 3. Exactly burst_len+1 Samples, TLAST on the last beat and only there.

    Covers the burst_len=0 edge (one Sample, whose only beat is also TLAST --
    the case where "first" and "last" coincide, and which is now also a partial
    beat), an even count, and a Command spanning several beats. The count itself
    is enforced by Boundary.drain, which keeps watching past the expected beat.
    """
    b = await boundary(dut)
    ref = load_reference()

    for name in ("min_burst", "two_samples", "multi_beat", "odd_burst"):
        idx, cmd = command(name)
        n_beats = beats_for(cmd.samples)
        b.issue(cmd)
        got = await b.drain(n_beats)

        assert len(got) == n_beats, (
            f"{cmd.name}: {len(got)} beats for {cmd.samples} Samples, expected "
            f"{n_beats}"
        )
        lasts = [i for i, beat in enumerate(got) if beat[-1]]
        assert lasts == [n_beats - 1], (
            f"{cmd.name}: TLAST asserted on beats {lasts}, expected only beat "
            f"{n_beats - 1}"
        )
        failures = check_burst(cmd, got, ref[idx])
        assert not failures, (
            f"{cmd.name}: stream differs from the direct control run when issued "
            f"alone:\n  " + "\n  ".join(failures[:8])
        )


@cocotb.test(skip=PHASE != "wrapper")
async def test_odd_sample_count_ends_on_a_partial_beat(dut):
    """#46. An odd Sample count flushes its last Sample on a tkeep=0x0F beat.

    THE DECISION THIS PINS: partial tkeep, not a padding Sample.

    The alternative was to emit a full 64-bit beat with a junk Sample in the
    high half. That was rejected on the evidence, not on taste. The S2MM path
    that ships (route B, Simple DMA, C_INCLUDE_SG=0) runs the DataMover's
    indeterminate-BTT store-and-forward block, which derives each beat's byte
    count from tkeep -- axi_datamover_stbs_set_nodre's lookup returns 4 for
    "00001111" -- and reports the total in S2MM_LENGTH. So a partial final beat
    is the mechanism that path is built around, and the host reads back exactly
    4 x (burst_len+1) bytes with nothing to trim. Padding instead would put
    4 bytes MORE on the stream than the Command's BTT, which is the S2MM
    overlength condition, and would hand the host a Sample it must know to
    ignore. The strobes are contiguous from the LSB, which that same lookup
    requires: sparse strobes return a count of 0.

    tkeep is only carried to the DMA because HAS_TKEEP propagates through
    axis_smp_cdc in the block design. If a future BD edit drops it, the DMA sees
    all-ones on the final beat and silently writes 4 junk bytes -- this test
    stays green in that case, because it observes the wrapper's port. The BD
    note in vivado/build_bd_project_2clk.tcl is what guards that half.
    """
    b = await boundary(dut)
    ref = load_reference()

    for name in ("min_burst", "odd_burst", "two_samples"):
        idx, cmd = command(name)
        odd = cmd.samples % SAMPLES_PER_BEAT != 0
        b.issue(cmd)
        got = await b.drain(beats_for(cmd.samples))

        keeps = [keep for _, keep, _ in got]
        assert all(k == FULL_KEEP for k in keeps[:-1]), (
            f"{cmd.name}: tkeep {[hex(k) for k in keeps[:-1]]} before the final "
            f"beat; every non-final beat carries {SAMPLES_PER_BEAT} Samples"
        )
        exp_keep = HALF_KEEP if odd else FULL_KEEP
        assert keeps[-1] == exp_keep, (
            f"{cmd.name}: {cmd.samples} Samples, so the final beat's tkeep must "
            f"be 0x{exp_keep:02x}, got 0x{keeps[-1]:02x}. An odd Sample count "
            f"ends on one Sample in the LOW half; padding it out to a full beat "
            f"would put 4 bytes more than BTT on the S2MM stream"
        )
        if odd:
            # The unused half must not carry a stale Sample. tkeep says the DMA
            # will not write it, but a leftover here means the packer is holding
            # a Sample past TLAST -- which is the leakage the b2b test then sees.
            high = got[-1][0] >> OCT32_W
            assert high == 0, (
                f"{cmd.name}: the final beat's unused high half is 0x{high:08x}, "
                f"expected 0 -- the packer is carrying a Sample past TLAST"
            )
        failures = check_burst(cmd, got, ref[idx])
        assert not failures, (
            f"{cmd.name}: partial-beat Burst does not match the direct control "
            f"run:\n  " + "\n  ".join(failures[:8])
        )


@cocotb.test(skip=PHASE != "wrapper")
async def test_backpressure_is_bit_identical(dut):
    """Case 4. Randomised m_axis_tready and gapped s_axis_tvalid change nothing.

    The wrapper is two axis_skid_buffers with a 2:1 gather between them, and
    both are exactly where a beat gets dropped, duplicated or reordered under
    stall. The packer adds a held half-beat of state that only exists while a
    Burst is mid-flight, so a stall landing between the two halves of a beat is
    the interesting case and randomised ready is how it gets hit. Compared
    against the no-stall reference bit for bit: under correct backpressure the
    stream is not merely close to the unstalled one, it is the same stream.
    """
    b = await boundary(dut)
    ref = load_reference()
    total = sum(beats_for(c.samples) for c in COMMANDS)

    rng = np.random.default_rng(90210)

    def stall_then_random(i, r=np.random.default_rng(77)):
        # A hard stall first, then random deassertion. Random ready alone is a
        # weak stimulus here: 27 Samples take ~2,500 cycles, so the pipeline is
        # latency-bound and never fills, and a 40%-ready wire mostly delays
        # beats that were not coming yet anyway. Holding tready low outright
        # until the burst has queued up is what actually backs both skid buffers
        # into their held state and stalls the control behind them.
        return 0 if i < 700 else (1 if r.random() < 0.4 else 0)

    b.set_ready(stall_then_random)
    try:
        for cmd in COMMANDS:
            b.issue(cmd, gaps=[int(x) for x in rng.integers(1, 6, size=2)])
        per_cmd = split_by_last(await b.drain(total))
    finally:
        b.set_ready(lambda i: 1)

    assert_bit_identical(
        COMMANDS, per_cmd, ref,
        "under backpressure the stream is not bit-identical to the unstalled "
        "reference -- a beat was dropped, duplicated or reordered",
    )


@cocotb.test(skip=PHASE != "wrapper")
async def test_back_to_back_commands_do_not_leak(dut):
    """Case 5. Two Commands, no idle cycles, no cross-Command leakage.

    The pair differs only in seed_base, so a stale beat surviving the Command
    boundary shows up as one Command's Sample appearing in the other's burst
    rather than as noise. The wrapper is where such a beat would be held: its
    output skid still has a Sample in it when the next Command's beats arrive.

    Both Commands carry an ODD Sample count, which is what makes this test able
    to see the packer's own leakage mode: the packer holds a low half between
    Samples, and if it did not flush that half at TLAST it would pair the first
    Command's last Sample with the second Command's first, shifting every
    Sample after the boundary by one. With even counts the packer is empty at
    the boundary and that bug is invisible.
    """
    b = await boundary(dut)
    ref = load_reference()
    i0, c0 = command("b2b_first")
    i1, c1 = command("b2b_second")

    assert ref[i0] != ref[i1], (
        "the two back-to-back Commands produce identical Samples, so this test "
        "cannot see leakage at all -- change one seed_base"
    )

    b.issue(c0)
    b.issue(c1)  # queued with no pause between them
    per_cmd = split_by_last(
        await b.drain(beats_for(c0.samples) + beats_for(c1.samples))
    )

    # "Without idle cycles between them" is the stimulus the ticket specifies,
    # and the driver's handshake protocol is not obviously capable of it -- it
    # drops tvalid after each accepted beat and re-raises it on the next falling
    # edge. So check it rather than claim it: the first four Command beats
    # (c0's three, then c0's TLAST straight into c1's beat0) must land on
    # consecutive cycles. Beyond that the control stops accepting until the
    # Burst drains, which is the DUT's contract and not a gap in the stimulus.
    gaps = [y - x for x, y in zip(b.cmd_cycles, b.cmd_cycles[1:])]
    assert gaps[:3] == [1, 1, 1], (
        f"the two Commands were not issued back to back: Command-beat cycle gaps "
        f"{gaps[:4]}, expected the first three to be 1. The leakage window this "
        f"test exists for -- c1's beat0 arriving while c0's Samples are still in "
        f"the output skid -- was never opened"
    )

    assert_bit_identical(
        [c0, c1], per_cmd, [ref[i0], ref[i1]],
        "back-to-back Commands do not reproduce their standalone streams -- a "
        "beat leaked across the Command boundary",
    )


# ---------------------------------------------------------------------------
# Structural guard
# ---------------------------------------------------------------------------

WRAPPER_SRC = proj_path / "hdl" / "axis_ggx_control_dma_wrapper.v"


def check_inner_instantiation_width():
    """The inner axis_ggx_control must be instantiated at the payload width.

    THIS IS A SOURCE CHECK, NOT A BENCH ASSERTION, AND THAT IS DELIBERATE.

    The ticket asks that reverting the inner instantiation to
    C_M00_AXIS_TDATA_WIDTH(96) makes this file fail. It is not observable at the
    wrapper's ports: axis_ggx_control drives m00_axis_tdata from a 32-bit
    reproject output and the parameter only zero-extends it, so the wrapper's
    32-bit wire truncates the padding straight back off and every beat on
    m_axis is bit-identical either way. Widths, TLAST, backpressure, framing --
    nothing at the boundary moves.

    Asserting it from a black-box bench is therefore impossible, and writing a
    check that LOOKS like it covers this while actually passing regardless is
    the failure this project already has on record: a gate fed by nothing passes
    and looks exactly like a gate that works. So the check is what it is -- a
    guard that the instantiation uses the wrapper's own GGX_OUT_W localparam
    rather than a literal, run from the runner, outside cocotb.
    """
    src = WRAPPER_SRC.read_text()

    m = re.search(r"localparam\s+GGX_OUT_W\s*=\s*(\d+)\s*;", src)
    assert m, f"{WRAPPER_SRC.name}: no `localparam GGX_OUT_W = <n>;` found"
    assert int(m.group(1)) == OCT32_W, (
        f"{WRAPPER_SRC.name}: GGX_OUT_W is {m.group(1)}, must be {OCT32_W} -- one "
        f"Oct32 word per Sample (ADR-0001)"
    )

    inst = re.search(
        r"axis_ggx_control\s*#\s*\((?P<params>.*?)\)\s*u_axis_ggx_control",
        src,
        re.S,
    )
    assert inst, f"{WRAPPER_SRC.name}: no parameterised u_axis_ggx_control instantiation"
    out_w = re.search(
        r"\.C_M00_AXIS_TDATA_WIDTH\s*\(\s*([^)]*?)\s*\)", inst.group("params")
    )
    assert out_w, (
        f"{WRAPPER_SRC.name}: u_axis_ggx_control does not set C_M00_AXIS_TDATA_WIDTH"
    )
    # GGX_OUT_W or the literal it equals -- the check is on the WIDTH, not on
    # the spelling, so a correct `.C_M00_AXIS_TDATA_WIDTH(32)` must not fail it.
    # The DMA-facing default. The cocotb tests assert the elaborated port width,
    # which is the same thing only while the BD leaves the parameter alone --
    # and the BD does not set it. A default of anything but PACKED_W would ship
    # an unpacked stream to hardware behind a green bench.
    default_w = re.search(
        r"parameter\s+M_AXIS_TDATA_WIDTH\s*=\s*(\d+)", src
    )
    assert default_w, f"{WRAPPER_SRC.name}: no M_AXIS_TDATA_WIDTH parameter found"
    assert int(default_w.group(1)) == PACKED_W, (
        f"{WRAPPER_SRC.name}: M_AXIS_TDATA_WIDTH defaults to {default_w.group(1)}, "
        f"must be {PACKED_W} -- {SAMPLES_PER_BEAT} packed Oct32 Samples per beat "
        f"(#46). The block design does not override it, so this default is what "
        f"reaches hardware"
    )

    assert out_w.group(1) in ("GGX_OUT_W", str(OCT32_W)), (
        f"{WRAPPER_SRC.name}: u_axis_ggx_control is instantiated at "
        f"C_M00_AXIS_TDATA_WIDTH({out_w.group(1)}), must be GGX_OUT_W (={OCT32_W}). "
        f"The 96 it used to carry padded 64 zero bits onto every Sample inside the "
        f"wrapper; the padding is invisible at the wrapper's ports, which is why "
        f"this is checked here and not in a cocotb test"
    )
    print(
        f"structural guard: u_axis_ggx_control at GGX_OUT_W = {OCT32_W}, "
        f"M_AXIS_TDATA_WIDTH = {PACKED_W} ({SAMPLES_PER_BEAT} Samples per beat)"
    )


# ---------------------------------------------------------------------------
# Runner
# ---------------------------------------------------------------------------

def dma_wrapper_runner():
    sim = os.getenv("SIM", "icarus")
    sys.path.append(str(proj_path / "hdl"))
    sys.path.append(str(proj_path / "sim"))

    check_inner_instantiation_width()

    # build_dir is absolute so the ROMs land where the simulator's cwd will be,
    # whether this file is run from the repo root or from sim/.
    ensure_inv_sqrt_rom(build_dir / "inv_sqrt_rom.mem", addr_bits=14)
    ensure_trig_rom(build_dir / "ggx_trig_rom.mem")
    ref = build_dir / "dma_wrapper_ref.json"
    ref.unlink(missing_ok=True)

    # Phase 1: the direct-to-control reference. Run first and unconditionally --
    # a stale capture compared against new RTL is a recorded bug that every
    # later run then certifies as correct.
    runner = get_runner(sim)
    runner.build(
        sources=sources_for("axis_ggx_control"),
        hdl_toplevel="axis_ggx_control",
        build_dir=build_dir,
        always=True,
        build_args=["-Wall", "-I", str(proj_path / "hdl")],
        timescale=("1ns", "1ps"),
    )
    # check_results_file, explicitly, after every phase. cocotb's Runner.test()
    # only raises on a failing testcase when it detects pytest; run as a plain
    # script it prints the failures and returns normally, so the process exits 0
    # and a red run looks green to anything reading the exit code.
    check_results_file(
        runner.test(
            hdl_toplevel="axis_ggx_control",
            test_module=test_file,
            build_dir=build_dir,
            extra_env={"GGX_WRAPPER_PHASE": "reference", "GGX_WRAPPER_REF": str(ref)},
        )
    )
    assert ref.exists(), "reference phase produced no capture"

    # Phase 2: the wrapper itself.
    runner.build(
        sources=sources_for("axis_ggx_control_dma_wrapper"),
        hdl_toplevel="axis_ggx_control_dma_wrapper",
        build_dir=build_dir,
        always=True,
        build_args=["-Wall", "-I", str(proj_path / "hdl")],
        timescale=("1ns", "1ps"),
        waves=True,
    )
    check_results_file(
        runner.test(
            hdl_toplevel="axis_ggx_control_dma_wrapper",
            test_module=test_file,
            build_dir=build_dir,
            waves=True,
            extra_env={"GGX_WRAPPER_PHASE": "wrapper", "GGX_WRAPPER_REF": str(ref)},
        )
    )


if __name__ == "__main__":
    dma_wrapper_runner()

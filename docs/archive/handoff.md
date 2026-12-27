# FPGA-GGX-Sampler — refactor handoff (branch `refactor-dsp-quantize`)

Snapshot for restarting with fresh context. Captures the reasoning behind the Q-format /
DSP-reduction / timing-closure decisions on this branch — the part that doesn't survive in the diff.

## Goal (staged)
1. **Close ONE lane at 200 MHz** (5 ns) on xc7z020clg400-**1**, then bring it up on real Zybo Z7-20
   silicon. 200 MHz is reachable — the fabric/DSP/BRAM handle it; the failing paths are ~4.5–5 ns of
   *logic + routing*, i.e. a pipelining/placement problem, not a device ceiling.
2. **Then scale to 5 lanes** (1 Gsps) as a 3-way bin-pack over DSP(220)/LUT(53k)/BRAM(140) — possibly
   *heterogeneous* lanes (some DSP, some DSP-free fabric) to balance across the FPGA's columns.

## Standing requirements — Dylan, 2026-08-02

**Every change from here is judged against these two. They are not guidance; they are the bar.**

1. **DSP count must not increase.** The baseline is **79** at `7c63be7`. Five lanes over 220 DSPs
   means ~44 per lane, so the single-lane figure is already the binding constraint on goal 2 — a
   change that buys slack with a DSP has spent the thing the bin-pack is short of. Trading DSPs
   *away* for LUTs is welcome; the reverse is not.
2. **WNS must move toward `>= +0.00`.** That is the close condition at 200 MHz and it is the metric
   that decides whether goal 1 is met.

**The corollary, learned the hard way on #40:** improving TNS and endpoint count does **not**
substitute for WNS. #40 closed 24 endpoints and took TNS down 38% while moving WNS 0.182 ns the wrong
way. That trade was accepted deliberately, once, because it left one block holding everything and no
second family to sequence against. **Do not land the same trade quietly.** If a change improves TNS
or endpoints while WNS goes backwards, say so in the row's note, in the ticket, and here — and make
the case for it explicitly rather than reporting the favourable half.

Both figures come from `sim/timing_history.csv`, produced by `python sim/harness.py pnr`. The flow is
deterministic (see the variance section below), so these comparisons are exact and there is no error
bar to hide a regression in.

## Overlapped Commands, the missing alpha, and a precision bug (branch `command-overlap`, 2026-12-26)

**`3e4f6df` closes in context at 200 MHz with 79 DSP, on `Performance_NetDelay_high`: WNS +0.009,
0 failing endpoints.** The margin is thin, and the shipping `f200` build had +0.107. No bitstream has
been written from this branch and nothing here has run on the board.

In context (`build_bd_project_2clk.tcl`, `c_sg_length_width` 20):

| commit | strategy | WNS | TNS | failing | DSP | LUT |
|---|---|---|---|---|---|---|
| `cc65f12` | Explore | -0.029 | -0.056 | 2 | 80 | 12,560 |
| `3e4f6df` | Explore | -0.076 | -0.180 | 4 | 79 | 12,658 |
| `3e4f6df` | **NetDelay_high** | **+0.009** | 0.000 | 0 | 79 | 12,747 |

The winning strategy changed again, as it did for the packer. ExploreWithRemap was not run. The worst
path of the passing build is new here: `u_basis/h2_q241_reg -> lensq_sub_reg_reg[0]`, an add and a
saturate in one cycle. It is per-burst, so a register between them is the first slack to go for.

Out of context (`sim/timing_history.csv`):

| commit | what | WNS | failing | DSP |
|---|---|---|---|---|
| `9e87d65` | before the branch, re-run the same day | -0.097 | 4 | 79 |
| `55b74ed` | Commands overlap | **+0.074** | 0 | 79 |
| `90c57f4` | unstretch, first version | **-0.869** | 250 | 80 |
| `0d6f11f` | basis length from x^2 + y^2 | not run | | |
| `cc65f12` | shift-add unstretch, shared square | -0.060 | 10 | 80 |
| `3e4f6df` | basis length adder pinned to fabric | +0.006 | 0 | 79 |

**1. Overlap.** The FSM used to wait for a Burst's last Sample before reading the next Command:
about 440 cycles plus the Burst. Now a Command costs `max(N + 1, 84)` (17 instead of 84 on `path-tracer`). On the board the host still
spends about 5.18 us (~1,036 cycles) issuing each Command, so nothing speeds up there until Commands
are batched or made in the PL.

**2. The Lane was not emitting GGX half-vectors.** Heitz's last step scales x and y by alpha. It went
missing in `cca519d` (March), and the test reference left it out too, so every gate passed. ADR-0001's
removal of the normalize is a separate thing and still valid. With an older bitstream the host can
repair it: decode, multiply x and y by alpha, normalize.

**3. The basis was wrong near normal incidence.** `1 - Vh.z^2` lost its digits as Vh.z approached 1;
the lobe's median angle was up to 21% off (alpha 0.35, view 1 degree off normal). `test_event_basis`
allows 0.12 on T1/T2, which hid it.

**The golden baseline changed with 2 and 3.** Compare an older bitstream against the baseline as of
`55b74ed`, not the current one.

**Trap:** Vivado also pulls an adder fed by a DSP into a second DSP and clones the multiplier for it.

**Trap:** Vivado puts a 32 x 32 queue in a block RAM unless told otherwise. Read asynchronously into a
rounding carry chain, that alone was the -0.869.

## `pb_sampler`: the floorplan lever works on the datapath and still loses WNS (2026-08-02)

**Design WNS −0.650 → −0.671. This is a regression and is recorded as one.** TNS −39.053 → −20.164
and failing endpoints 241 → 185 both improved; per the standing requirement above, those do not
offset it and the trade is stated rather than netted out.

Issue #42, experiment 1 of `vivado/FLOORPLAN_GUIDE.md`: one Pblock, `u_sampler` → `CLOCKREGION_X0Y0`,
in `vivado/ggx_bd_pblocks.xdc`. Nothing else changed — no RTL, no BD config.

| | `208ea8e` (no Pblocks) | `pb_sampler` |
|---|---|---|
| WNS | **−0.650** | **−0.671** ❌ |
| TNS | −39.053 | −20.164 |
| failing endpoints | 241 | 185 |
| LUT / FF | 11,906 / 23,992 | 11,899 / 24,073 |
| DSP | 79 | 79 |

Per cell:

| cell | `208ea8e` | `pb_sampler` |
|---|---|---|
| `ggx_0` | −0.596 | **−0.478** ✅ |
| `axi_dma_0` | −0.650 | **−0.671** ❌ (holds design WNS) |
| `axi_mem_intercon` | +0.096 | +0.182 |
| `processing_system7_0` | +0.142 | +0.572 |
| `ps7_0_axi_periph` | +0.094 | +0.044 |

**Does the floorplan lever work on this design? On the datapath, yes — and less than the ticket's own
prior expected.** `ggx_0` gained **0.118 ns** from a single Pblock on a 3,586-cell block, against a
prior that explicitly said this might move ~0.0 because the path has six logic levels rather than the
zero that justified the guide. So distance was a real component of that route, and a Pblock is still
a live instrument here. But it is a small instrument: 0.118 ns on a path that needs 0.596.

**It does not move design WNS, because `axi_dma_0` holds it and the Pblock made the DMA 0.021 ns
worse.** That is the result to carry forward. The Pblock does not touch the DMA; it evicted cells
from X0Y0 and the placer spent the freedom elsewhere. This is the general case, not a surprise —
P&R is deterministic here, so −0.021 is a real number, but it is a number **about the whole design**,
not about the block whose Pblock was drawn.

The GGX worst path is still the same hash chain, and its shape did not improve the way a distance
argument predicts:

```
208ea8e   u_sampler/hash1/cmul_pp7_return0/CLK -> .../cmul_pp8_return0/A[12]
          −0.596   6 levels   logic 1.851   datapath 4.813   (route 2.962, ~62%)
pb_sampler  u_sampler/hash1/cmul_pp7_return0/CLK -> .../cmul_pp8_return0__0/A[13]
          −0.478   5 levels   logic 1.650   datapath 4.824   (route 3.174, ~66%)
```

The datapath delay is 0.011 ns *longer*, not shorter. The 0.118 ns came from a different endpoint
becoming the block's worst, not from the original wire getting short. Read that as: the Pblock
re-ranked `u_sampler`'s paths, it did not collapse the route on the one being targeted. **The hash
partial-product chain still looks like a pipelining problem, not a placement one** — which is what
the ticket's own "be honest about the prior" section predicted, and it should be the next thing tried
rather than a bigger rectangle.

**Fit, measured before implementing** (on `design_1_wrapper_routed.dcp`, per the guide's step 4 —
read the Statistics tab *before* spending 12 minutes, not after):

| resource | `pb_sampler` | X0Y0 available | fill |
|---|---|---|---|
| LUT | 992 | 10,000 | 9.9% |
| FF | 1,979 | 20,000 | 9.9% |
| DSP | **48** | **60** | **80.0%** |

The ticket's "roughly a third fill with no packing pressure at all" counted LUT and FF only.
`u_sampler` holds 48 of X0Y0's 60 DSP sites, so the Pblock is at **80% on DSP** — above the ~70%
the guide warns about — and it also evicts the 15 unconstrained DSPs that were sharing the region.
DSP columns are fixed sites, so that is the one resource where this Pblock left the placer almost no
freedom. Any future Pblock proposal on this design should report DSP fill, not just LUT/FF.

**Not escalated.** Per the ticket, the negative result stays and no bigger rectangle was tried in the
same change. The Pblock is kept in `vivado/ggx_bd_pblocks.xdc` with its measured numbers as a
comment, because the point of that file is that a measurement survives; whether to keep it in the
build is a separate decision, and the honest input to it is "+0.118 on `ggx_0`, −0.021 on design WNS".

**Reproduced from scratch.** The whole thing was run twice: once on the existing project, then again
after `vivado/build_bd_project.tcl` regenerated the project from nothing. Every figure above came
back **byte-identical** — same WNS, same TNS, same 185 endpoints, same per-cell split, same worst
path in both `axi_dma_0` and `ggx_0`. So the in-context flow is as deterministic as the OOC one, and
the −0.021 is a result rather than run-to-run noise. That also exercised the `build_bd_project.tcl`
change from #41 (the wrapper now comes from `sim/sources.py` instead of a hand-appended path).

**These numbers are not in `sim/timing_history.csv`** — that is the OOC harness. Reproduce with
`vivado -mode batch -source vivado/run_bd_impl.tcl` (~12 min).

## In-context: most of the 200 MHz failure was an AXI plumbing bug (2026-08-02)

**WNS −2.083 → −0.650. TNS −6519.876 → −39.053. Failing endpoints 15,643 → 241.** DSP unchanged at
79; LUT 13,823 → 11,906, FF 26,173 → 23,992. No datapath RTL was touched.

`4a507af` read the in-context number as "the datapath does not survive contact with a real system".
That was half right. Most of it was a width mismatch we had created ourselves.

**The bug.** `hdl/axis_ggx_control_dma_wrapper.v` declared a **128-bit** output stream and
instantiated `axis_ggx_control` at `C_M00_AXIS_TDATA_WIDTH(96)` — both left over from the
pre-ADR-0001 `{hz,hy,hx}` Q1.31 Sample. Oct32 made the payload **32 bits** and the wrapper was never
narrowed, so **96 of every 128 bits written to DDR were hardwired zero**, a 4× waste of S_AXI_HP
bandwidth live for the whole Oct32 era. It surfaced as a timing failure because the dead width forced
the BD's crossbar to 128 bits, which forced a 128→64 `axi_dwidth_converter` down to the 64-bit HP
port, and *that converter held the worst path in the design*:

```
axi_mem_intercon/m00_couplers/auto_ds/.../length_counter_1_reg[1]/C
  -> axi_dma_0/.../I_S2MM_MMAP_SKID_BUF/sig_strb_reg_out_reg[15]/CE     -2.083
```

**The fix**, both in `vivado/build_bd_project.tcl` plus the wrapper:
1. S2MM **stream** 128 → 32 (one Oct32 word per beat, no padding). Memory map stays **64** to match
   the HP port; the DMA packs two stream beats per DDR beat itself. Stream and memory-map width are
   independent — the DMA only requires memory map ≥ stream. Both converters disappear; the script
   now hard-errors if any `axi_dwidth_converter` survives.
2. `PCW_USE_S_AXI_HP1` enabled and S2MM retargeted to it, one master per HP port. `axi_mem_intercon`
   collapsed from 5,024 cells to **190** — no crossbar, no arbitration.
3. `c_mm2s_burst_size` restored to 16 (it had drifted to 8 from the working 100 MHz build).

Per cell, against `4a507af`:

| cell | was | now |
|---|---|---|
| `ggx_0` | −1.109 | **−0.596** |
| `axi_dma_0` | −2.083 | **−0.650** |
| `axi_mem_intercon` | −1.718 | **+0.096** |
| `processing_system7_0` | −1.368 | **+0.142** |
| `ps7_0_axi_periph` | −0.088 | **+0.094** |

**Two things this changes that are easy to get wrong.**

*The datapath's worst path changed shape.* It is no longer the zero-logic-level route path that
`4a507af` used to argue floorplanning is the lever. It is now, at −0.596:

```
u_sampler/hash1/cmul_pp7_return0/CLK -> u_sampler/hash1/cmul_pp8_return0/A[12]
6 logic levels   logic 1.851 ns   route 2.962 ns (~62%)
```

— the hash constant-multiply partial-product chain, the deliberate 16-bit split that must not be
truncated. Six logic levels is not a pure placement problem. Floorplanning is still worth measuring
(route is still 62%, and `u_reproject_normalize` is still smeared over four clock regions holding
most of the 241 endpoints) but the "zero logic levels, therefore placement" argument no longer
applies to the WNS holder. `vivado/FLOORPLAN_GUIDE.md` carries the current numbers and two ranked
experiments.

*The DMA is now the WNS holder and it is a config question, not a placement one.* Its −0.650 path is
in the S2MM realigner's scatter logic.

**Corrected — the width explanation this file used to give here was wrong.** It said the realigner
was engaged "because the stream (32b) is narrower than the memory map (64b)". That was an inference,
never measured, and the generating condition on disk says otherwise. The realigner is gated by
`funct_need_realigner` (`axi_datamover_v5_1_vh_rfs.vhd:50351`) on

```
indet_btt_enabled OR dre_included OR gp_sf_included
```

— **there is no width term.** Resolving each for this configuration:

| term | resolves through | value |
|---|---|---|
| `INCLUDE_S2MM_DRE` | `func_include_dre(0, …)` (`:50071`); width can only gate DRE *down*, never on | 0 |
| `ENABLE_GP_SF` | `c_include_s2mm_sf` = 1, set explicitly | **1** |
| `ENABLE_INDET_BTT_SF` | `DM_SUPPORT_INDET_BTT = 1 − (STSCNTRL·APPLENGTH·C_INCLUDE_SG) − C_MICRO_DMA` (`axi_dma_v7_1_vh_rfs.vhd:22213`); `C_INCLUDE_SG=0` ⇒ the product is 0 | **1** |

Two independent causes, both on. There *is* a genuine width term in the IP, but it sits on
`enable_snf` (`axi_dma_v7_1_vh_rfs.vhd:22252`) — store-and-forward — which is already enabled
outright by the user, so width is not what turns it on here either.

**Consequences.** Equalising the stream and memory-map widths cannot remove the realigner: indeterminate
BTT would still force it, and indet-BTT is forced by **Simple DMA mode itself** (`C_INCLUDE_SG=0`).
Escaping it requires Micro DMA, or full SG *with* the status-control stream *and* app-length — an
architectural change, not a parameter. Any plan of the form "pack two Samples per 64-bit beat so the
realigner goes away" is therefore dead on arrival, as is narrowing the memory map to 32.

**These numbers are not in `sim/timing_history.csv`** and must not be added to it — that file is the
OOC harness and its rows have to stay comparable. In-context results live here.

**Coverage gap this exposed:** the DMA wrapper has no bench at all — every cocotb test targets
`axis_ggx_control` or a leaf directly, and the wrapper is referenced only by the BD script. It
defines the PS-facing Command and Sample beat contract and nothing checks it, which is why a stale
width survived an entire ADR. Ticket **#41**.

## THE PL IS UNDERCLOCKED: FCLK is 125/166.67, not 150/200 — and that WAS the "DDR problem" (2026-08-06)

**Read this before quoting any timing or throughput number in this file.**

Measured by reading the SLCR dividers directly (`sw/ggx_fclk.py`):

| | requested by the BD | **achieved on the board** | ratio |
|---|---|---|---|
| FCLK0 (infrastructure, DMA, HP1) | 150 MHz | **125.000 MHz** | 0.833 |
| FCLK1 (the Lane) | 200 MHz | **166.667 MHz** | 0.833 |

**Cause: the PS7 PLLs are programmed at BOOT, by the FSBL in the SD card's
BOOT.BIN, and a bitstream cannot change them.** Loading an overlay only writes
the FCLK *divisors* out of the `.hwh`. So the PLL belongs to the PYNQ image and
the divisors belong to us — and the two disagree:

| | Vivado's PS7 preset | the PYNQ image |
|---|---|---|
| IO PLL feedback divider | `PCW_IOPLL_CTRL_FBDIV` = **36** | `IO_PLL_CTRL` fdiv = **30** |
| IO PLL | 33.333333 × 36 = **1200 MHz** | 33.333333 × 30 = **1000 MHz** |

Same divisors, a PLL 1.2× slower, so every FCLK lands at 0.8333×. The `.hwh`
records `PCW_FCLK0_PERIPHERAL_DIVISOR0/1` = 4x2 = 8 and `PCW_FCLK1_...` = 3x2 = 6;
Vivado computes 150.000 and 200.000 from those and constrains the design there,
while the board runs **125.000** and **166.667**.

So this is *not* PCW rounding a request down — against its own 1200 MHz PLL,
`{150}` and `{200}` are exact and PCW did nothing wrong. The error is entirely
the PLL mismatch, and it is invisible in every artefact except the running
`IO_PLL_CTRL` register.

**This is the entire explanation of the "in-transfer ceiling".** The Lane is
verified at II=1 — one Sample per datapath clock — so a 166.667 MHz datapath
sources 166.667 MSample/s. The measured 166.5 is **99.94% of it**. There is no
45% DMA inefficiency, no store-and-forward penalty, and nothing for a longer
burst or an interconnect register slice to recover.

**The fix is a divider, and it is worth 19.7%:**

| datapath clock | in-transfer rate | Samples per datapath clock | payload |
|---|---|---|---|
| 100.000 MHz | 99.90 | 0.9990 | ok |
| 125.000 MHz | 125.09 | 1.0007 | ok |
| 142.857 MHz | 142.72 | 0.9990 | ok |
| **166.667 MHz** (as-built) | **166.56** | 0.9994 | golden |
| **200.000 MHz** (divisor 5) | **199.42** | 0.9971 | bit-identical |

`sw/ggx_clock_sweep.py` → `sw/results/clock_sweep__ggx_2clk_150_200_btt20.csv`.
**`sw/ggx_correctness.py` at `GGX_FCLK1_DIV=5` is bit-identical to
`sim/baselines/ggx_control_oct32.txt` across all 480 Samples, with the seed-flip
negative control still failing.** The design closes at 200 MHz (+0.021 ns) and
was simply never clocked there.

**Two controls, so this is not just a correlation:** halving the *infra* clock
from 125 to 100 MHz moved the rate not at all (166.73, then 199.72 at divisor 5),
and HP1's write-data FIFO (`AFI_WRDATAFIFO_LEVEL`, sampled in
`sw/c/ggx_bench2.c`) never exceeded **14 entries** at any rate. The AXI side and
DDR are both excluded directly rather than by elimination.

### An earlier revision of this section said the opposite. Here is why it was wrong.

Commit `12935ff` recorded FCLK as **187.5/250 from a 1500 MHz PLL** — the Lane
overclocked 25% rather than underclocked 17%. **Its mechanism was right and is
kept above**: the PLLs are programmed at boot by the image, not by our
bitstream, so our divisors land on a PLL we did not choose. What it got wrong is
the PLL's value, and therefore the direction and everything downstream.

The 187.5 and 250 are exactly **1.5x** the real 125 and 166.667, and they came
from PYNQ's `pynq.ps.Clocks`, **which models this board's PS_CLK as 50 MHz
instead of 33.333333**. Every frequency it reports is 1.5x high and every
frequency it sets is 1.5x wrong; asked for 200 MHz it reports "214.29" and
programs 142.86. Back-solving a PLL from its readback yields a spurious 1500 MHz
that is self-consistent and entirely fictional.

Three things rule it out, and any future revision of this section has to clear
all three:

1. **Throughput.** At the as-built divisors the Lane delivers 166.56 MSample/s
   at II=1. A 250 MHz datapath would deliver 250. At divisor 5 the measurement
   is 199.42 = 1000/5; under a 1500 MHz PLL that divisor would be 300 MHz.
2. **The crystal is documented.** `PCW_CRYSTAL_PERIPHERAL_FREQMHZ` = 33.333333,
   and 33.333333 x 30 = 1000.
3. **The CPU.** `ARM_PLL_CTRL` fdiv 40 with `ARM_CLK_CTRL` divide-by-2 gives
   666.67 MHz, matching `PCW_APU_PERIPHERAL_FREQMHZ` and what Linux reports. A
   50 MHz PS_CLK would put the APU at 1000 MHz, which no XC7Z020 supports.

**The general lesson, which is the one worth keeping:** the superseded section
justified itself with "confirmed `FCLK_CLK0` = 150 MHz", obtained by reading
`PCW_FPGA0_PERIPHERAL_FREQMHZ` back from the property that had just set it. A
readback of your own request is not a measurement — it cannot disagree. The
achieved frequency lives in the *divisors*, and PYNQ's abstraction over them is
broken on this board, so **work in divisors and derive the frequency from
`IO_PLL_CTRL`.**

### DONE — the fix is in the block design and validated on silicon

`ggx_2clk_125_200_f200` (tag now names the ACHIEVED clocks, not the requested
ones). The BD pins `PCW_IOPLL_CTRL_FBDIV` to 30 so Vivado models the PLL the
board boots with, and sets both FCLKs as explicit divisors: infra 4x2 = 125.000,
datapath 5x1 = 200.000. `write_bitstream.tcl` computes the manifest's `fclk*_mhz`
from those divisors instead of the literals `150` and `200` it used to print.

| | before (`btt20`) | **after (`f200`)** |
|---|---|---|
| infra clock, constrained / real | 150 / **125** ❌ | 125 / **125** ✅ |
| datapath clock, constrained / real | 200 / **166.667** ❌ | 200 / **200.000** ✅ |
| WNS (best of sweep) | +0.021 | **+0.107** |
| strategy | `ExploreWithRemap` | `Performance_Explore` |
| DSP / LUT | 79 / 12,652 | 79 / 12,679 |
| end-to-end, C, n=65,536 | 398.66 us → 164.4 MSample/s | **332.68 us → 197.0 MSample/s** |
| correctness | bit-identical | **bit-identical**, negative control fails |

**+19.8% end-to-end, and the clocks now come from the bitstream** — no
`GGX_FCLK1_DIV` override. Duty cycle is 98.5% against a denominator that is
finally the real clock.

**The strategy re-sweep was not optional, and it changed the answer.** On the new
netlist `Performance_ExploreWithRemap` — the strategy that won before — gives
**−0.200**, which read alone looks like the clock fix cost 0.221 ns of slack. It
did not; it is the same netlist×strategy artefact this project has now measured
five times:

| strategy | WNS on the `f200` netlist |
|---|---|
| **`Performance_Explore`** | **+0.107** ✅ |
| `Performance_Retiming` | +0.057 |
| `Performance_NetDelay_high` | −0.096 |
| `Performance_ExtraTimingOpt` | −0.164 |
| `Performance_ExploreWithRemap` | −0.200 |

Best-of-sweep against best-of-sweep: **+0.021 → +0.107, an improvement of 0.086
ns.** The winner flipped again, so the rule holds: it belongs to the netlist.

**Soak.** 45,795 iterations (57 min) on the *old* netlist at a runtime-overridden
200 MHz — the thin-margin case at +0.021 ns — with **0 mismatches**, 47.1–48.6 C.
A 24 h soak on the shipping bitstream is running; results in
`sw/results/soak__ggx_2clk_125_200_f200__200MHz.csv`.

**One gotcha worth keeping:** `write_bitstream.tcl` refused to emit at first,
because the routed checkpoint was from the *last* strategy swept
(`Retiming`, 0.057) while the report said `Explore` (0.107). Re-run the winning
strategy before writing a bitstream — a sweep leaves the checkpoint on whatever
ran last, and the cross-check is what stops that becoming a mislabelled artefact.

## TWO LANES: measured, not estimated — 158 DSP, and SLICE is the wall at 86.9% (2026-08-06)

`docs/adr/0004` parks multi-Lane partly on #19's **resource estimates**. Here is
the two-Lane point built for real (`vivado/build_bd_project_2lane.tcl`, each Lane
with its own DMA and its own HP port pair, because sharing a port is what forced
the crossbar that once held 1008 failing endpoints at −1.718):

| | one Lane (`ic2`) | **two Lanes** | device | two-Lane fill |
|---|---|---|---|---|
| WNS | **+0.021** | **−0.164** ❌ | — | — |
| DSP | 79 | **158** | 220 | 71.8% |
| LUT | 12,254 | 24,345 | 53,200 | 45.8% |
| FF | 24,565 | 48,793 | 106,400 | 45.9% |
| BRAM | 10 | 20 | 140 | 14.3% |
| **Slice** | 6,193 (46.6%) | **11,556** | 13,300 | **86.9%** |

**Two Lanes does not close**, and the worst path is inside `ggx_0`'s
`u_projected_area` (11 levels, logic 2.532 / datapath 4.916) — the same block
that holds the single-Lane WNS, not anything about the second Lane's plumbing.

**Caveat, per the standing rule: this is ONE strategy** (`Performance_ExploreWithRemap`).
The winner belongs to the netlist, not the design, and a single-strategy number
on this project carries a ±0.14 ns artefact — comfortably larger than the 0.185
ns gap here. **−0.164 is not yet evidence that two Lanes cannot close**; it is
one cell of a sweep that has not been run.

**What is solid regardless of strategy is the resource wall, and it is SLICE, not
DSP.** At 86.9% slice occupancy the placer has almost no freedom left, while DSP
sits at 71.8% and BRAM at 14.3%. ADR 0004's bin-pack reasons over DSP/LUT/BRAM
and does not model slice occupancy at all — and slice is what runs out first.
That strengthens the ADR's conclusion (one Lane plus traversal units) while
invalidating the axis it argued on: **62 spare DSPs are not the constraint on a
BVH engine; 1,744 spare slices are.**

## BOARD BRING-UP — it runs on silicon, and the bottleneck is the HOST (2026-08-06)

**First light. The design works on a Zybo Z7-20 and is bit-identical to the simulator.**

- **Correctness: bit-identical to `sim/baselines/ggx_control_oct32.txt` across all 480 Samples**, on
  both bitstreams, with a negative control (one bit of `seed_base` flipped) confirmed to fail. A
  correctness script never shown to fail is not evidence, so it is shown.
- **#46's partial-`tkeep` decision is CONFIRMED ON SILICON.** Every odd-Sample-count Burst reported
  exactly `4*(burst_len+1)` bytes with sentinels intact, including `burst_len=0` → 1 Sample →
  **4 bytes**, words matching `ggx_tkeep_oct32.txt`. That decision was made by reading Xilinx VHDL and
  had never been executed. The transfer cap is **4,095** Samples, not 4,094.

**Throughput is 43% of the Lane, and the cause is host software, not the FPGA.**

| | max Burst | streaming | fixed cost | sustained |
|---|---|---|---|---|
| btt14 (`c_sg_length_width` 14) | 4,095 (DMA cap) | 20.5 µs | 455 µs | **8.6 MSample/s** (4.3%) |
| btt20 (`c_sg_length_width` 20) | 65,536 (`burst_len`) | 327.7 µs | 432 µs | **86.3 MSample/s** (43.1%) |

- **395–414 µs of the fixed cost is inside the two PYNQ `transfer()` calls**, before any waiting.
  Invariant to transfer size (flat n=1→4095, R² 0.028) and to buffer size — a per-CALL cost.
- **Two confounds tested and dismissed:** polling granularity (busy-poll and `sleep(20µs)` identical;
  PYNQ's own `wait()` is 290 µs *worse* than reading registers) and buffer-size cache maintenance
  (16-word buffer costs the same as 4099-word, at btt14 sizes).
- **The in-transfer rate is ≥175.5 MSample/s (702 MB/s), measured with host cost differenced out** —
  ~58% of HP1's 1200 MB/s theoretical. **So ~170, not 200, is the ceiling any host can reach through
  this DMA.** It is a LOWER BOUND: measured 373.4 µs vs 327.7 µs theoretical with a 262 KB receive
  buffer, so `nbytes`-proportional cache maintenance is not excluded. First experiment in
  `docs/archive/HOST_SIDE_PLAN.md` settles it.
- At btt14 the same method could NOT resolve the rate (20 µs of signal under ~60 µs of spread). That
  is a fact about the method at that transfer size, not a broken instrument, and `sw/ggx_breakdown.py`
  now reports which regime it is in rather than issuing the same verdict either way.

**#44 is solvable and priced: btt20 closes at +0.021 on `Performance_ExploreWithRemap`** — 0.055 ns of
slack, best-of-sweep against best-of-sweep. **Fourth confirmation that the winning strategy belongs to
the netlist, not the design:** `Performance_Explore` wins at btt14 (+0.076) and collapses at btt20
(−0.735); `ExploreWithRemap` does the reverse.

**Latent bug caught before it bit:** `pack_command` masked `burst_len` to 16 bits. Harmless at btt14
(cap 4,095 ≪ 65,536); at btt20 a full-cap request would have issued a 65,534-Sample Burst and hung.
Raises now.

**Driver facts learned on hardware, for whoever writes the C version:** PYNQ 3.0.1's
`recvchannel.transferred` reads **0** while `S2MM_LENGTH` (0x58) is correct — use the register.
Completion is detected on the `DMASR` IOC_Irq edge (bit 12, write-1-to-clear), not by polling `idle`,
which a not-yet-started transfer also reports. The Zybo's clock is wrong (stamps 2022): trust the
manifest tag and git SHA, not CSV timestamps.

Reproduce: `vivado/write_bitstream.tcl` → `sw/load_overlay.sh` → `sw/ggx_{smoke,correctness,
tkeep_length,cap_probe,breakdown,sweep}.py`. Results in `sw/results/`, one file per (measurement,
bitstream tag), every row stamped with its manifest.

### STILL TO WRITE (deferred, needs no board)

1. **`docs/BOARD_BRINGUP.md`** — the runbook. Exact commands; the `sudo` strips XRT trap
   (`. /etc/profile.d/xrt_setup.sh`, `/usr/local/share/pynq-venv/bin/python3`); the even-`burst_len`
   ⇒ odd-Sample-count ⇒ partial-beat note; the "source caps at 800 MB/s so HP1's ceiling is not
   measurable here" framing.
2. **`docs/validation/BOARD_VALIDATION_2026-08-06.md`** — the formal record of the above.
3. **`docs/adr/0004-one-lane-and-a-bvh-engine-not-five-lanes.md`** — measured free resources
   **141 DSP / ~41k LUT / 82k FF / 130 BRAM**; one Lane is 79 DSP / 10.6k LUT / 21.8k FF / 4 BRAM;
   all AXI+PS+CDC infrastructure is 2.7k LUT and **0 DSP**. #19 already replaced 5 Lanes with 4
   (5 × 79 = 395 > 220), but its winning mix is **220/220 DSP — nothing left for a BVH engine**, so
   multi-Lane and BVH are competing plans for one die (the risk `roadmap.md:110` records). One Lane
   **oversupplies** a traversal engine by ~40× (a pipelined unit at ~40 nodes/ray ≈ 5 Mray/s vs
   175–200 MSample/s); 1080p60 at 1 spp needs 124 MSample/s, already covered. Recommend **one Lane
   plus as many traversal units as fit**, and park the #21→#23→#29→#30 chain. Flag two real
   constraints: slice occupancy is already **44.9%** at 22.9% LUT, and the BVH engine needs its own
   HP port and bandwidth line that nothing has drawn.

**Next work is host-side, not RTL: see `docs/archive/HOST_SIDE_PLAN.md`.**

## #46 is DONE — the packer lands, route B still closes at +0.076, and the winning STRATEGY CHANGED (2026-08-04)

**Route B is now bandwidth-complete and still closes at 200 MHz: WNS +0.076, TNS 0.000, zero failing
endpoints, 79 DSP — on `Performance_Explore`, NOT on `Performance_NetDelay_high`.** The strategy this
build shipped on for the whole of #45 now *fails* on the packed netlist. Read the matrix below before
quoting any number from this build.

Evidence: `vivado/ggx_bd_2clk_Performance_Explore_{timing_summary,util}.rpt` (gitignored,
reproducible). Not in `sim/timing_history.csv` — that file is the OOC harness and its rows must stay
comparable.

### The measurement that matters, and it is a 2×2 — not a delta

The obvious way to report this ticket is "packer landed, WNS went from +0.035 to −0.108, a 0.143 ns
regression." That was the first measurement taken and it is **true and useless**. Holding the
strategy fixed at `Performance_NetDelay_high` and swapping the netlist gives −0.143. Holding the
strategy fixed at `Performance_Explore` and swapping the same two netlists gives **+0.138**. Same
change, same flow, deterministic tool — opposite signs, near-equal magnitude.

| design WNS | `Performance_NetDelay_high` | `Performance_Explore` | `Performance_ExploreWithRemap` |
|---|---|---|---|
| **pre-packer** (`8629057`) | **+0.035**, 0 eps | −0.062, 8 eps | not measured |
| **post-packer** (this commit) | −0.108, 2 eps | **+0.076**, 0 eps | +0.041, 0 eps |

DSP is **79** in every cell — the standing requirement is not touched. Post-packer resources move as
expected for a 2:1 gather and a doubled CDC FIFO: LUT 12081 → 12184, FF 24256 → 24398, BRAM 9.5 → 10.

**The defensible statement is the best-of-sweep one: +0.035 → +0.076, an improvement of 0.041 ns,
each netlist implemented on its own best measured strategy.** Every single-strategy comparison here
is an artefact of a netlist×strategy interaction that is larger than the effect being measured.

**This sharpens the standing "sweep strategy before editing RTL" lesson into something stricter: the
winning strategy is a property of the NETLIST, not of the design, and it does not survive a netlist
change. Re-sweep AFTER any RTL or BD edit, not just before.** A single-strategy A/B on this design
carries a ±0.14 ns swing that has nothing to do with the change under test — which is comfortably
larger than most of the wins this campaign has been chasing. Three of the four cells above were
cheap; the one that would have been skipped (pre-packer × Explore) is the one that overturned the
conclusion. It was run precisely because the ticket asked for a delta and a delta needs both cells.

### The worst path changed FAMILY between strategies, which is why the above happens

| build | worst path | levels | logic / datapath |
|---|---|---|---|
| post-packer, `NetDelay_high` (−0.108) | `u_sampler/hash0/cmul_pp_return0__0/CLK → cmul_pp0_return0_i_8_psdsp/D` | **0** | 4.009 / 4.835 (**83% logic**) |
| post-packer, `Explore` (+0.076) | `u_reproject_normalize/u_norm_fifo/rd_ptr_reg/C → u_oct32/s0_mag_z_reg[31]/D` | 9 | 2.332 / 4.861 (~52% route) |

The `NetDelay_high` failure is the DSP-pin setup family — 0 logic levels, 83% of the delay inside the
DSP. **A net-delay strategy has nothing to offer a path that is not route-bound**, which is a
plausible reason that particular strategy fell over on this netlist and a general warning against
treating a strategy name as a quality ranking. Neither failing path is in the packer; `ggx_0` holds
the design WNS in both, as it has all campaign.

### Per-cell, on the shipping build (`Performance_Explore`, +0.076)

| cell | slack |
|---|---|
| `ggx_0` | **+0.076** ← design WNS |
| `axi_dma_0` | +0.475 |
| `ps7_0_axi_periph` | +1.029 |
| `processing_system7_0` | +1.238 |
| `axi_mem_intercon` | +1.554 |

Clocks are unchanged and unrelaxed: `clk_fpga_0` 6.666 ns / 150.015 MHz, `clk_fpga_1` 5.000 ns /
200.000 MHz, `ggx_0` at a full 200. Hold is clean (WHS +0.018, THS 0.000, 0 failing).

**The CDC survived the widening.** `axis_smp_cdc` is 8 bytes wide now, and the inter-clock table
still shows **10 endpoints in each direction, 20 total, 0 failing**, worst slacks +3.553
(`clk_fpga_1 → clk_fpga_0`) and +5.378 the other way. The matching endpoint counts are what carry
#45's exhaustive per-endpoint enumeration forward — no datapath path was pushed across the boundary
by the extra width. That is a count check, not a re-enumeration; if the count ever moves, re-run the
full `get_timing_paths -from/-to` sweep on the routed checkpoint rather than assuming.

### The odd-`burst_len` decision: partial `tkeep`, not padding

An odd Sample count ends on a beat carrying one Sample in its low half with `tkeep = 8'h0F`. Decided
from the IP source rather than from taste:

- The shipping S2MM path (Simple DMA, `C_INCLUDE_SG=0`) runs the DataMover's indeterminate-BTT
  store-and-forward block, which derives each beat's byte count from `tkeep` — `funct_8bit_stbs_set`
  in `axi_datamover_stbs_set_nodre` returns 4 for `"00001111"` — and reports the total in
  `S2MM_LENGTH`. The host reads back exactly `4 × (burst_len+1)` bytes with nothing to trim.
- Padding instead would put **4 bytes more on the stream than the Command's BTT**, which is the S2MM
  overlength condition, and would hand the host a Sample it must know to discard.
- The strobes must be contiguous from the LSB: that same lookup returns **0** for sparse strobes.
- `HAS_TKEEP` on `axis_smp_cdc` is therefore load-bearing. It is *inferred* from the wrapper's
  `m_axis_tkeep`, not set, so it is exactly the kind of thing that goes quiet after an unrelated BD
  edit — and **no bench in this repo can see it**, because the wrapper's bench observes the wrapper's
  own port. `build_bd_project_2clk.tcl` now hard-errors if it is not 1.

### Bench first, and mutation-checked

`sim/test_ggx_control_dma_wrapper.py` compares unpacked **Samples** against the direct-to-control
reference and checks beat framing separately, so a packing bug and a transport bug cannot be confused
for one another. New: `test_odd_sample_count_ends_on_a_partial_beat`, an odd-count Command (7
Samples), and the back-to-back leakage pair changed from 6+6 Samples to **5+5** — an even pair leaves
the packer empty at the Command boundary and cannot see the packer's own leakage mode at all.

**A green bench was not treated as evidence until it was shown to fail.** Three mutations, all
caught: padding instead of partial `tkeep` (named exactly by the odd-length test), swapped beat
halves, and holding the low half past TLAST (caught by the back-to-back test).

### The three follow-up checks, now MEASURED (2026-08-05)

All three were run to completion. Nothing below is inference.

**1. ADR-0003 ready path: measured, and the packer's mux is not a binder.**
`vivado/ready_path_query.tcl` against the routed checkpoint:

```
worst path through ggx_m_axis_tready:  slack +0.466   3 logic levels
  logic 0.828 / datapath 4.132  (80% route)
  FROM u_reproject_normalize/m00_axis_tlast_reg/C
  TO   u_axis_ggx_control/FSM_onehot_state_reg[3]/CE
```

Two things this confirms rather than assumes. The startpoint is `m00_axis_tlast_reg` — a
**flip-flop** — so `ggx_m_axis_tlast` entering the ready cone via `pack_swallow` is a fanin from a
register, not another combinational hop, which was the load-bearing half of the argument that this
does not breach "at most one core boundary". And the endpoint is the control FSM's **clock enable**,
i.e. exactly the `pipe_en` fanout ADR-0003 was written about. At **+0.466 against a design WNS of
+0.076** the path carries 0.39 ns more slack than the binder, so the mux costs something and that
something is not currently on the critical path. Re-measure if the design's worst path ever migrates
into this cone.

Note for whoever looks next: `sim/ready_census.tcl` is the wrong instrument now. It counts *failing*
endpoints per ready net, which is the right question on a failing design and a vacuous one here —
there are zero failing endpoints to count. `ready_path_query.tcl` asks the version that still has an
answer once the design closes. Also note `pack_tready` and `pack_swallow` resolve to **0 nets**:
synthesis absorbs them into LUTs, which is why the query matches on `*m_axis_tready*` too.

**2. Route A is realigner-free at 64/64 — and the filter was proved able to find one.**

| build | `*GEN_INCLUDE_REALIGNER*` | `*I_S2MM_SCATTER*` |
|---|---|---|
| route A (`ggx_bd_mdma`, micro-DMA, 64/64) | **0** | 0 |
| route B (`ggx_bd_2clk`, Simple DMA) — control | **551** | 495 |

The `gp_sf` reasoning held: **equality** of stream and memory-map width is the invariant, not the
value 32. Route A keeps its purpose as the proof of what the realigner costs.

**The control is the point here, not the zero.** `get_cells -filter {NAME =~ *GEN_INCLUDE_REALIGNER*}`
returning nothing looks identical whether the realigner is absent or the pattern is simply wrong, and
"0 cells" from a broken filter is exactly the shape of failure this project has been burned by before.
Route B keeps its realigner unconditionally, so the identical filter run there must return non-zero
— it returns 551. Only that makes route A's 0 mean something.

**3. +0.076 reproduced exactly, on a checksummed tree.** WNS +0.076, TNS 0.000, 0 failing endpoints,
LUT 12184 / FF 24398 / BRAM 10 / DSP 79 — bit-identical to the first clean run, confirming both the
zero-variance claim and that the new elaboration guard adds no cells. Source checksums verified `OK`
after the run.

**The contaminated run that preceded this is recorded because of how it was caught.** A re-run was
attempted while the wrapper source was being edited by mutation testing, and reported a perfectly
plausible WNS −0.034. What gave it away was **utilisation, not slack**: LUT 12213 / FF 24419 against
12184 / 24398. That result is void. **Do not edit tracked sources while a build is reading them, and
diff the resource columns on every run** — a contaminated or degenerate build reports believable
slack and betrays itself only there.

### What did NOT change

- **DSP stays 79.**
- **#44 is untouched.** `c_sg_length_width` is still 14 → 16,383 bytes → 4,095 Samples per transfer,
  packed or not. Bytes are bytes.
- **The realigner is still there**, exactly as predicted — `funct_need_realigner` has no width term
  and Simple DMA forces indeterminate BTT. Matching the stream to the memory map zeroes `gp_sf` only.
  Any claim that the packer removes it is wrong; it was never the justification.
- **Per-transfer software turnaround is still unmeasured**, on both routes.

## ROUTE B CLOSES TOO — +0.035 on `Performance_NetDelay_high`, and it decides A-vs-B (2026-08-04, #45)

**Both DMA routes now close at 200 MHz. Timing no longer discriminates between them, so the decision
falls to shippability — and that picks route B.**

Route B had only ever been run on the default strategy. That was the one measurement standing against
it, and it was produced by a flow that also failed to close route A. Re-run with the strategy that
closed route A, no edits of any kind:

```
vivado -mode batch -source vivado/build_bd_project_2clk.tcl
vivado -mode batch -source vivado/run_bd_impl.tcl -tclargs ggx_bd_2clk Performance_NetDelay_high
```

| route B build | design WNS | TNS | failing eps | `axi_dma_0` | `ggx_0` | DSP |
|---|---|---|---|---|---|---|
| default strategy | −0.234 | −1.185 | 40 | +0.452 | −0.234 | 79 |
| **`Performance_NetDelay_high`** | **+0.035** | **0.000** | **0** | **+0.582** | **+0.035** | **79** |

Evidence: `vivado/ggx_bd_2clk_Performance_NetDelay_high_timing_summary.rpt` and `..._util.rpt`
(gitignored, but reproducible with the two commands above). `run_bd_impl.tcl` now names its reports
`<variant>_<strategy>_*.rpt` — all three BD variants previously overwrote one
`ggx_bd_timing_summary.rpt`, so only the last run survived and no two results could be compared on
disk. In a flow where the strategy *is* part of the result, that was a trap.

**Strategy alone bought 0.269 ns.** No RTL, no BD parameter, no constraint changed between those two
rows. This is the third time strategy has out-performed RTL surgery on this design (see the two
failed `ggx_0` attempts above) — sweep it *before* editing RTL, not after.

**The number is real, not a relaxed constraint.** `clk_fpga_0` 6.666 ns / 150.015 MHz, `clk_fpga_1`
5.000 ns / 200.000 MHz. `check_timing` reports **0 unconstrained internal endpoints**, 0 no_clock,
0 multiple_clock. Hold is clean too: WHS +0.050, THS 0.000, 0 failing. `ggx_0` runs at a full
200 MHz.

**The CDC was re-verified on this placement, exhaustively — not carried over.** Enumerating every
path between the two clocks on `design_1_wrapper_routed.dcp` (`get_timing_paths -from/-to` each way,
`-max_paths 200`) returns **10 unique endpoints in each direction, 20 in total**, matching the
summary report's endpoint counts. Every one of them is a `gen_cdc_pntr.*_cdc_inst/dest_graysync_ff_reg`
gray-code pointer bit, and **both** async FIFOs appear — `axis_cmd_cdc` and `axis_smp_cdc`, wr- and
rd-pointer synchronisers. **No datapath path crosses the boundary.** Slack spans **+3.365 to
+6.234**; the worst in each direction is +3.365 (`clk_fpga_1 → clk_fpga_0`) and +5.330
(`clk_fpga_0 → clk_fpga_1`). Nothing is being falsely relaxed.

Worth knowing for the next person who runs this query: Vivado reports each endpoint **twice** (40 raw
paths per direction), so read unique endpoints, not the list length. The timing summary's Inter Clock
Table names only the worst couple of paths — it is not the full set, and taking it for the full set
would understate which FIFOs were checked.

**The old WNS holder is gone.** The default-strategy worst path was `u_basis/t1c_x_reg[19]/C →
t1c_x_r25_reg[21]/D`, 10 logic levels of `rnd_s25` — the one two rounds of RTL surgery failed to fix.
At +0.035 the worst path is `u_axis_ggx_control/FSM_onehot_state_reg[3]/C →
u_basis/Vh_52_reg[1]/CE`: **1 logic level, logic 0.606, datapath 4.300** — so 3.694 ns of it is
route, a clock-enable fanout from the control FSM. Placement-bound, as everything at this slack range
has been. With zero failing endpoints there is no family table to write.

### Bandwidth budget — one Lane, end to end

This is the part that decides the ticket, and it is why route B needs #46.

**Source:** 1 Lane, 1 Sample/clock @ 200 MHz, 4 B/Sample (Oct32, ADR-0001) = 200 MSample/s =
**800 MB/s**.

**UPDATED FOR #46 — the packer has landed and the binding constraint has moved.** The pre-packer
column is kept because the whole route B decision was conditioned on this table.

| # | stage | width × clock | pre-#46 | **post-#46** | note |
|---|---|---|---|---|---|
| 0 | `ggx_0` M_AXIS | 32 → **64** b × 200 MHz | 800 MB/s | 1600 MB/s | 2 Samples/beat; a beat every other cycle |
| 1 | `axis_smp_cdc` write side | 32 → **64** b × 200 MHz | 800 MB/s | 1600 MB/s | `TDATA_NUM_BYTES` 4 → **8**, `FIFO_DEPTH 32` |
| 2 | `axis_smp_cdc` read side | 32 → **64** b × 150 MHz | **600 MB/s** ← bound | 1200 MB/s | |
| 3 | DMA S2MM stream port | 32 → **64** b × 150 MHz | **600 MB/s** ← bound | 1200 MB/s | `c_s_axis_s2mm_tdata_width` 32 → **64** |
| 4 | DMA S2MM memory map | 64 b × 150 MHz | 1200 MB/s | 1200 MB/s | `c_m_axi_s2mm_data_width 64` (unchanged) |
| 5 | `S_AXI_HP1` | 64 b × 150 MHz | 1200 MB/s | 1200 MB/s ← **bound** | S2MM has HP1 to itself; MM2S is on HP0 |
| 6 | DDR3 | — | ~4.26 GB/s | ~4.26 GB/s | shared with the BVH engine (`docs/archive/roadmap.md:66`) |

**Pre-#46, stages 2–3 throttled the pipeline to 600 MB/s = 150 MSample/s.** The design stayed
*correct* — AXIS backpressures, nothing is dropped or corrupted — but route B's 200 MHz datapath
delivered 150 MHz of useful throughput. `FIFO_DEPTH 32` bought 128 B of elasticity — 32 Samples deep,
at 4 B/Sample — filling at the 200 MB/s deficit in ~640 ns.

**Post-#46 the binding constraint is stage 5, `S_AXI_HP1`, at 1200 MB/s — 1.5× the 800 MB/s source,
and the sampler runs unthrottled.** This is exactly where #45 predicted it would land, so the route B
recommendation's stated condition is met. Note what that means structurally: **the constraint is no
longer anywhere in our RTL or in the DMA's stream config.** Stages 3, 4 and 5 are now a three-way tie
at 1200 MB/s, so widening the stream further buys nothing — HP1 is a 64-bit port at the 150 MHz
infrastructure clock and that is the ceiling until the infrastructure clock moves. `FIFO_DEPTH 32`
now holds 16 packed beats = 32 Samples, unchanged in Samples.

Three things recorded so they are not re-derived:

- **MM2S command traffic is negligible and does not contend.** 3 beats × 8 B = 24 B per Command
  (`hdl/axis_ggx_control.sv:29-33`), and it is on HP0, a different slave port from S2MM. At
  `burst_len` 4095 that is 24 B in against 16,380 B out — 0.15%.
- **The packer does not relax #44.** `c_sg_length_width` is at its default 14 → 16,383 bytes →
  **4,095 Samples** per transfer, packed or not. Bytes are bytes.
- **Per-transfer turnaround is unmeasured.** Simple DMA means software re-arms per transfer, and
  interrupt latency between transfers is dead time on the stream. Nothing in this repo quantifies it.
  Treat it as unknown rather than free. **Route A shares this cost**, so it does not discriminate.

### A vs B, decided

| | route A (realigner-free, 1 × 200) | route B (stock DMA, 150 + 200) |
|---|---|---|
| design WNS measured | +0.063 (`Performance_NetDelay_high`) | **+0.035** (`Performance_NetDelay_high`) |
| failing endpoints | 0 | **0** |
| DSP | 79 | 79 |
| DMA | `axi_datamover` direct + command FSM, or micro-DMA's one-burst cap | **stock `axi_dma`, untouched** |
| driver | rewrite | **stock `dmaengine`** |
| new RTL | command-generator FSM | **none** |
| clocking | one domain | two + 2 async FIFOs (CDC verified) |
| sink @ 32 b (pre-#46) | 800 MB/s — break-even, zero headroom | 600 MB/s — throttles the sampler |
| sink @ 64 b + packer (#46, **landed**) | 1600 MB/s (2×) | 1200 MB/s (**1.5×**), bound by HP1 |

**Recommendation: route B, conditional on #46 landing.**

The reasoning, written down because it keeps being re-derived:

1. **Timing stopped being the discriminator.** 0.028 ns apart, both positive, both zero failing
   endpoints, both 79 DSP. **That 0.028 ns is exact — this flow is deterministic and there is no
   error bar** (see the variance section), so it is emphatically *not* "noise". What it is, is
   **not attributable to the route choice**: a *pure signal rename* moved this design by 0.033 ns
   (see the #36 section), so a 0.028 ns gap is smaller than the swing an incidental netlist change
   produces. It is a real difference that predicts nothing about which route is faster, and once both
   routes are above zero with no failing endpoints, neither WNS is buying anything further.
2. **Route A's +0.063 does not transfer to a shippable route A.** It was measured on `c_micro_dma 1`,
   which caps a transfer at a single burst. That build's own header says it is not shippable. The
   real route A instantiates `axi_datamover` directly behind a hand-written command-generator FSM —
   **RTL that does not exist and has never been timed.** Comparing route B's shippable +0.035 against
   route A's unshippable +0.063 flatters route A.
3. **Route B ships with a stock driver.** No `dmaengine` rewrite, no new RTL, no descriptors. That is
   the entire case and it is decisive now that timing is level.
4. **The price is 1200 vs 1600 MB/s post-packer.** Against an 800 MB/s source that is 1.5× headroom
   versus 2×. Both clear the source; 1.5× is enough for one Lane. **This is the one number that could
   overturn the decision** — if the 5-Lane goal ever puts more than one Lane behind this DMA, or the
   BVH engine's DDR contention eats the margin, re-open it. At one Lane it does not bind.

**What is still missing, explicitly:** per-transfer software turnaround is unmeasured on both routes.
The recommendation is a recommendation — route A's build script stays in tree and nothing has been
deleted.

**#46 has since landed and it moved the shipping strategy. Read the #46 section directly above before
quoting the +0.035 in this section** — that number is the pre-packer netlist on
`Performance_NetDelay_high`, and the packed netlist does *not* close on that strategy. The shipping
number is now **+0.076 on `Performance_Explore`**. Best-of-sweep against best-of-sweep the packer is
0.041 ns *better*, not worse; the "0.143 ns regression" a fixed-strategy comparison shows is an
artefact, and the section above has the 2×2 that demonstrates it.

The 1200 MB/s above is still a width calculation, not a measured transfer rate; what is measured is
the width, not the throughput.

## In-context session, 2026-08-02 — one null result and the DMA priced

### `keep`/`dont_touch` on `first_mix_pipe` does nothing — measured twice

The idea was #24's shape: `first_mix_pipe` (`axis_hash_combine_2d.sv:109`) lacks the
`(* keep *)` its sibling `final_mix_pipe` (`:111`) carries, and `cmul_pp8_return0__0` sits at
`AREG=2`, so the two RTL registers at `:153`/`:156` looked absorbed into the DSP with `cmul_sum`'s
adder left combinational in front of the A pin. #24 bought 0.281 ns for one attribute.

**The pair identification was right; the lever was wrong.** `hash1/cmul_pp7 → cmul_pp8` is indeed the
**block-mix** pair (`cmul_pp(tdata_reg, MIX0)` → `cmul_pp(first_mix_pipe[1], MIX1)`), not the fmix
pair — the fmix pair has two registers between its multiplies, one of them `keep`-protected, so it
cannot present a single combinational DSP→DSP path. But:

| build | design WNS | `ggx_0` | `axi_dma_0` | `first_mix_pipe` flops in fabric | `cmul_pp8` |
|---|---|---|---|---|---|
| `e52f200` (bare) | −0.671 | −0.478 | −0.671 | 192 / 320 | `AREG=2` |
| `(* keep = "true" *)` | −0.671 | **−0.478** | −0.671 | **192 / 320** | **`AREG=2`** |
| `(* dont_touch = "true" *)` | −0.671 | **−0.478** | −0.671 | **192 / 320** | **`AREG=2`** |

Byte-identical paths in all three — same endpoint `cmul_pp8_return0__0/A[13]`, 5 logic levels,
logic 1.650 / datapath 4.824. Run-to-run variance is 0.000 ns, so this is a result, not noise.
Synthesis was confirmed to have re-run against the edit before the netlist was believed.

**Why:** both attributes are ignored on an **unpacked array** declaration when Vivado's DSP
inference wants the elements. #24's `keep` worked because `a0_t1_r18`/`a0_t2_r18` are **scalars**.
`final_mix_pipe`'s `keep` proves nothing either way — its elements are not absorption candidates.

The attribute was **reverted**; the RTL carries a comment so this is not retried. **The untried
option is splitting `first_mix_pipe[0]`/`[1]` into scalar signals**, which is a real edit with the
`DATA_PATH_DEPTH` hand-enumeration to keep in step, not a one-liner. Note it cannot move design WNS
while `axi_dma_0` holds it at −0.671.

### THE DESIGN CLOSES AT 200 MHz — delete the realigner (2026-08-04)

**WNS +0.063, TNS 0.000, ZERO failing endpoints, 79 DSP, single 200 MHz clock domain.**

| build | WNS | TNS | eps | `axi_dma_0` | `ggx_0` |
|---|---|---|---|---|---|
| stock config, one domain | −0.671 | −20.161 | 185 | −0.671 | −0.478 |
| infra 150 / datapath 200, default strategy | −0.234 | −1.185 | 40 | +0.452 | −0.234 |
| realigner-free, default strategy | −0.051 | −0.051 | 1 | +0.084 | −0.051 |
| **realigner-free, `Performance_NetDelay_high`** | **+0.063** | **0.000** | **0** | **+0.414** | **+0.063** |
| **infra 150 / datapath 200, `Performance_NetDelay_high`** | **+0.035** | **0.000** | **0** | **+0.582** | **+0.035** |

That last row is #45's answer and it is why route B, not this build, is the recommendation — see
"ROUTE B CLOSES TOO" above. This build stays as the proof of what the realigner costs.

The DMA missed 200 MHz **only** because of its S2MM realigner — 100% of its failing endpoints were
in `GEN_INCLUDE_REALIGNER/GEN_INCLUDE_SCATTER`. Delete that block and everything closes, no CDC and
no second clock needed. `vivado/build_bd_project_mdma.tcl` reproduces it; the build asserts
`REALIGNER_CELLS 0` on the routed netlist *before* reporting slack, because a config that silently
did not take would otherwise look like a timing result.

**Strategy is load-bearing.** The default strategy leaves one endpoint at −0.051.
`Performance_NetDelay_high` closes the design. `run_bd_impl.tcl` now takes the project and strategy
as arguments; do not treat the strategy as an optional tuning knob.

**Not shippable as it stands.** `c_micro_dma` caps a transfer at one burst. It was chosen only
because it is the sole *config-only* route to `indet_btt=0`, so the question could be answered
without a driver rewrite. **The shippable version is to instantiate `axi_datamover` directly**:
`C_S2MM_SUPPORT_INDET_BTT` (which already defaults to 0), `C_S2MM_INCLUDE_SF` and
`C_INCLUDE_S2MM_DRE` are all plain generics on its top-level entity, so a small command-generator
FSM replaces the whole `axi_dma` wrapper — no descriptors, no SG, no driver rewrite. SG mode is the
other route and is entirely mainstream, but it costs descriptor-based software.

**Bandwidth is exactly break-even:** 32 b × 200 MHz = 800 MB/s against an 800 MB/s Sample rate. A
64-bit map with a 2:1 packer restores 2×. Still open.

### Two `ggx_0` attempts that FAILED — do not retry either

Both were aimed at the last −0.051, and the strategy sweep is what actually closed it.

1. **Rewriting `rnd_s25`/`rnd_u25`** from a conditional increment to a parallel `t+1` plus mux, to
   stop the saturation compare folding into the carry chain's `S[0]`. **Byte-identical netlist** —
   same endpoint, same 9 levels, same 2.314 ns, same slack to three decimals. Vivado canonicalises
   the two forms. Synthesis was confirmed to have re-run against the edit. Reverted.
2. **A raw-input capture stage (0Q) ahead of `event_basis`'s 0R**, splitting the module-boundary
   route from the rounding carry chain. **It worked on its target** — `alpha_r25` went −0.051 →
   **+0.132** — and **lost 0.091 ns of design WNS anyway**: −0.051/1 endpoint became −0.142/24, the
   new ones mostly clock-enable routes (`t2b_y_r_reg/CEB2`, `t2a_x_reg/CEA2`) at 1 logic level and
   ~4.2 ns of route. 128 extra flops and a longer enable chain cost more in placement than the split
   bought. Reverted; both are commented in `axis_ggx_event_basis.sv`.

The lesson is the standing one: **the delta belongs to the whole design, not the block edited.** A
0.051 ns gap on a path that is 50% route was a placement problem, and two rounds of RTL surgery were
the wrong tool for it.

### THE DMA CLOSES ON A SECOND CLOCK DOMAIN — infra 150 MHz, datapath 200 MHz

> **Superseded on the numbers (2026-08-04, #45).** Everything below is the *default-strategy* route B
> run. `Performance_NetDelay_high` takes the same build to **+0.035 / 0 failing endpoints** and
> retires the −0.234 `rnd_s25` path this section ends on. See "ROUTE B CLOSES TOO" above for the
> current numbers, the bandwidth budget, and the A-vs-B recommendation. The topology, the CDC
> verification and the bandwidth limitation below are all still accurate.

**This is the result that moves the campaign.** `axi_dma_0` needs ~5.67 ns and has 5.00. It is
vendor IP: it cannot be pipelined, its realigner cannot be removed (see above), narrowing its BTT
counter makes it worse, and `Performance_ExplorePostRoutePhysOpt` makes it worse. Giving the
infrastructure its own slower clock is the only lever left, and it works:

| build | design WNS | TNS | failing EPs | `axi_dma_0` | `ggx_0` | DSP |
|---|---|---|---|---|---|---|
| single domain, all 200 MHz | −0.671 | −20.161 | 185 | **−0.671** | −0.478 | 79 |
| **infra 150 / datapath 200** | **−0.234** | **−1.185** | **40** | **+0.452** | **−0.234** | 79 |

`ggx_0` still runs at a full 200 MHz — `clk_fpga_1` period 5.000 — so the goal is intact. The DMA
gets 6.666 ns and closes with 0.452 ns to spare. TNS improves 17×, endpoints 185 → 40, DSP still 79.

**Topology.** PS `FCLK_CLK0` = 150 (DMA, interconnects, AXI-Lite), `FCLK_CLK1` = 200 (`ggx_0`), a
second `proc_sys_reset` for the 200 MHz domain, and two `axis_data_fifo` instances with
`CONFIG.IS_ACLK_ASYNC {1}` carrying the streams across (8 bytes for the MM2S command stream, 4 for
the S2MM Sample stream).

**The CDC was verified, not assumed.** The only `clk_fpga_0` ↔ `clk_fpga_1` paths in the routed
design are the XPM FIFO's gray-code pointer synchronisers (`gen_cdc_pntr.*_cdc_inst/
dest_graysync_ff_reg`), and they pass at +3.541 to +5.371 ns. No datapath path crosses the boundary
and nothing is being falsely relaxed, so the −0.234 is a real number.

**Not shippable yet — bandwidth.** 32 bits × 150 MHz = **600 MB/s** against the sampler's
**800 MB/s**. The design stays correct (AXIS backpressures; no corruption) but throughput-limited.
The fix is the 2:1 packer: 64 bits × 150 MHz = 1200 MB/s. That is #43's option 2 RTL, needed for
bandwidth rather than for the realigner removal #43 claimed it would buy.

**What remains, all inside `ggx_0`:**

| family | eps | worst |
|---|---|---|
| `u_basis` | 5 | **−0.234** (WNS) |
| `u_projected_area` | 26 | −0.041 |
| `basis_t2_reg_reg[*]` | 9 | −0.021 |
| `u_reproject_normalize` | 1 | −0.057 |

The WNS path is `u_basis/t1c_x_reg[19]/C → t1c_x_r25_reg[21]/D`, **10 levels
(CARRY4=6 LUT4=2 LUT5=1 LUT6=1)**, logic 2.515 / route 2.607. It is `rnd_s25`: three LUT levels of
saturation compare feed the 25-bit carry chain's `S[0]`, so compare and increment are serialised.
See the `rnd_s25` note in `axis_ggx_event_basis.sv` — restructured to compute `t+1` and the
condition in parallel and mux. **Bit-identical and bench-green, but its timing effect is NOT yet
measured.**

### `c_sg_length_width` — narrowing the BTT counter makes it WORSE

#43's option 1 argues the failing endpoint *is* the BTT comparator, so shrinking `c_sg_length_width`
"shortens exactly this path". **Measured, that is false.**

| `c_sg_length_width` | design WNS | `axi_dma_0` | `ggx_0` | worst-path source → dest | levels | datapath |
|---|---|---|---|---|---|---|
| 14 (default, current) | **−0.671** | −0.671 | −0.478 | `sig_btt_cntr_dup_reg[0]` → `sig_btt_eq_0_reg/D` | 9 | 5.640 |
| 12 | **−0.999** | −0.999 | −0.390 | `sig_max_first_increment_reg[0]` → `sig_btt_eq_0_reg/D` | 9 | 5.890 |
| 18 | *not measured* | | | | | |

Narrowing cost **0.328 ns of design WNS**. The endpoint stayed `sig_btt_eq_0_reg/D` at 9 logic
levels, but the critical source moved and the datapath got *longer*. Fewer counter bits did not mean
a shorter path — the comparator's fan-in cone is not simply proportional to the counter width.

`ggx_0` reads −0.390 in the 12 build and its worst path leaves the hash entirely (it becomes
`u_reproject_normalize/b0r_hy_t2_a_reg[17]`). That is the whole-design placement effect, **not** a
hash improvement, and it does not offset the WNS regression — WNS is the bar.

**Consequences.** #43's cheapest option is refuted. And the narrowing direction is not available to
trade against #44, which removes the argument that #44 must be paid for out of #43's budget — but
**18 was not measured**, so #44's actual cost is still unknown. `c_sg_length_width` is left **unset
(14)**; `vivado/build_bd_project.tcl` is unchanged.

Sizing, for whoever measures 18 (`axi_dma_v7_1_vh_rfs.vhd:22238`, `:402`, `:22160`;
`MCDMA = 1 − C_ENABLE_MULTI_CHANNEL = 1`):

```
DM_BTT_LENGTH_WIDTH = max2( max(clog2(64/8·16)+1, W),    -- MM2S: floor 8
                            max(clog2(32/8·16)+1, W) )   -- S2MM: floor 7
```

so `c_sg_length_width` binds for any W ≥ 8, and **`c_s2mm_burst_size` cannot touch this counter at
all** (16 → 8 moves the S2MM floor 7 → 6, still far under W). #43's option 4 is dead on paper; it
does not need a run.

## Where the campaign stands (2026-08-01)

**Start here.** Two prefactor tickets are done and they changed the plan.

- **#20 (T14) — the harness.** Every timing claim is now a row in `sim/timing_history.csv`, produced by
  `python sim/harness.py pnr`, and "bit-identical" means `python sim/harness.py baseline check` against
  `sim/baselines/ggx_control_oct32.txt`. **Quote rows from that file; treat any resource figure not in
  it as unsourced, including the ones elsewhere in this document.** See `docs/harness.md`.
- **#22 (T16) — the path-shape survey.** `docs/surveys/t16-path-shapes.md`. It re-derived the campaign
  order, and three tickets were rewritten because their premises were wrong.

Current measurement, `1b29990`: **WNS −0.125, TNS −1.151, 29 failing endpoints, 79 DSP, 9458 LUT,
4.0 BRAM, 1324 CARRY4** — #36's stage 4AN, and **note endpoints more than doubled while WNS
improved**; see the next section. (`7c63be7` was −0.341 / −1.530 / 12; `b994b8b` −0.159 / −2.487 / 36;
`c51569c` −0.173 / −4.298 / 65; `9fceeb1` −0.435 / −7.556 / 64.) `76847ce` is a row in
`sim/timing_history.csv` that was **reverted** — see "the fifo_2deep attempt" below.

**Read the next section before reading any slack number in this file as a property of the RTL.**

Campaign so far, from `394ea9f` (−1.330 / −406.686 / 1852): **TNS −99.6%, endpoints −99.4%, WNS 0.989
better.** (This line used to say "1.029 better" against −0.173, which does not follow from −1.330
either; the arithmetic is now from the rows. Note WNS is the one figure that went *backwards* in the
last run — see #40 below.) Six tickets did that — #31 (the ready chain), #33 (oct32's clock enable), #24 (the
a-section capture Vivado had swallowed into a DSP), #25 (norm3's shift/saturate split), #32
(oct32's fold) and #40 (the four unregistered DSP operand ports).

**The design is now within 0.125 ns of closing at 200 MHz, and not one failing path is a carry
chain.** That is a different regime from the one
the campaign was planned in, and the ticket list has been re-derived against it — see "The ticket list
was re-derived" below. #26 (the checkpoint) has been rewritten too: the premise it was drafted on,
that structural changes here move WNS the wrong way, is contradicted by the last four fixes.

## phys_opt is measured, at −0.105, and it does NOTHING (2026-08-02, `4255c2f`)

This file said phys_opt is *"ineffective above −0.5 ns here"*. That premise was from a
different regime, so it was re-tested at −0.105 on the routed checkpoint:
`phys_opt_design -directive AggressiveExplore`, then `route_design -preserve`.

| | before | after phys_opt | after re-route |
|---|---|---|---|
| WNS | −0.105 | −0.105 | **−0.105** |
| TNS | −0.441 | | **−0.440** |
| endpoints | 8 | | **8** |

**Not a single path moved.** The same eight endpoints, in the same order. And the reason is
worth more than the result:

```
u_basis/lensq_condition_reg_i_1_psdsp_14/C -> u_basis/z2_q241_reg/B[3]
  -0.105,  LOGIC LEVELS: 0,  data path 1.310 ns (clock-to-Q 0.419 + route 0.891)
  required time 2.178 ns  ->  Setup_dsp48e1_CLK_B[3] eats 3.711 ns
```

**74% of the 5 ns period is consumed inside the DSP**, on a path with no logic on it at all —
a flop, a wire, and a setup arc. phys_opt's levers are replication, retiming, rewiring and
LUT restructuring; a zero-logic-level path offers none of them, and the DSP site is a fixed
column so the flop cannot get closer. There is nothing for it to do.

Do not re-run phys_opt as a closure strategy. It is not that the violations are too big — it
is that they are not made of anything phys_opt can move.

## #36 is DONE. The last carry chain is split, and the design has no logic-bound path left (2026-08-02, `1b29990`)

| | `7c63be7` | `1b29990` | |
|---|---|---|---|
| **WNS** | **−0.341** | **−0.125** | **0.216 ns better** |
| TNS | −1.530 | −1.151 | −25% |
| failing endpoints | 12 | **29** | +17 |
| DSP / LUT / BRAM / CARRY4 | 79 / 9452 / 4.0 / 1324 | 79 / **9458** / 4.0 / 1324 | +6 LUT |
| FF | 20412 | **20605** | +193 |

**Stage 4AN gives T1B's 64-bit negate its own cycle.** `t1b_x_shift <=
round_shift_right_signed(-t1a_x, 23)` became `t1an_x <= -t1a_x` in a new stage and
`t1b_x_shift <= round_shift_right_signed(t1an_x, 23)` in the old one, with `Vh_4*` and
`use_inv_sqrt_4*` extended by one to stay aligned. No `ggx_latency_pkg` change: `u_basis` is
Per-burst and handshake-joined, so it has no latency function and nothing downstream is keyed on its
depth.

**`t1b_x_shift` holds zero failing endpoints.** All 10 are gone, and the 12-CARRY4 cone that had held
WNS since `7c63be7` is not in the population at any slack — in either of the two builds below.
Confirmed on the routed netlist, not only
in the row: both t1a DSPs still read **`AREG=1 BREG=1 PREG=1`**, so `t1a_x`/`t1a_y` are still absorbed
as PREG and the negate sits in fabric behind them — which is the whole point, and is exactly what
Option B got wrong (below).

**Endpoints went from 12 to 29 and that is not netted against the WNS gain.** The population did not
shrink, it emigrated — out of `u_basis` almost entirely, into a block that had zero endpoints before:

| where | eps | worst |
|---|---|---|
| `u_reproject_normalize` — `b1p_*_q241` DSP A ports, `meta0_data` RAM write-enables, `b1_h*_t1` CEs | 28 | **−0.125** |
| `u_basis` — `t1b_y_shift_reg[33]` → `t2a_x_reg_i_22_psdsp/D` | **1** | −0.024 |

`u_basis` goes **12 → 1**, and the one survivor is the *y* lane at −0.024. The 28 in
`u_reproject_normalize` are all new; nothing in that block changed by a cell. This is the same
deterministic placement collateral #40 produced in the other direction, and the same caution applies:
it is a property of the whole design's placement, not of the block whose RTL moved.

The ticket's two `t2b_*` residuals (−0.014 and −0.034) **closed**, along with `z2_q241`.

### The new WNS holder is route-bound, and it is a different kind of problem

`u_reproject_normalize/b0_t1_s_reg[7]/C → u_reproject_normalize/b1p_hx_t1_q241_reg/A[0]`:
**−0.125, 3 logic levels (LUT6×3), 3.285 ns data path, 72.9% ROUTE.**

That is #40's own `B1P` operand stage on the receiving end — the register is already there and
already absorbed. Three LUT6 and three-quarters route: there is nothing to pipeline. **It is a
placement/floorplan question, and it is the first time in this campaign that the WNS holder has not
been a cone with a carry chain in it. No logic-dominated path is left in the design** — the worst
LOGIC fraction anywhere in the failing population is 27.1%, against 64.6% one ticket ago.

> **2026-08-02.** This paragraph called it a placement/floorplan question and was then overtaken by
> the "phys_opt moves nothing" finding, which argued the opposite. In context the original reading
> looked right — at `4a507af`, `ggx_0`'s worst path was 92.2% route with **zero** logic levels. Then
> the AXI width/HP fix moved `ggx_0` to −0.596 and its worst path became a **6-logic-level** chain in
> `u_sampler/hash1`. So: route-bound is still the majority shape, but the WNS holder is not, and the
> floorplan case is now a hypothesis to measure rather than a conclusion. See the in-context section
> at the top of this file and `vivado/FLOORPLAN_GUIDE.md`.

### A pure signal rename moved WNS by 0.033 ns and relocated 12 endpoints

Worth recording, because it bounds how much any single row means. `735fe89` and `1b29990` are the
same logic: the second only renames `use_inv_sqrt_40n`/`Vh_40n` to `_4an` and moves one reset line.
They do not place the same:

| | `735fe89` | `1b29990` |
|---|---|---|
| WNS | −0.158 | **−0.125** |
| TNS | **−0.790** | −1.151 |
| endpoints | **17** | 29 |
| LUT / FF | 9471 / 20622 | **9458** / 20605 |
| where the endpoints live | 13 `u_projected_area`, 3 `u_basis`, 1 `u_sampler` | 28 `u_reproject_normalize`, 1 `u_basis` |

The variance measurement at `1dc6bd0` says P&R is deterministic and repeated runs of **byte-identical**
HDL are identical to the digit. A rename is not byte-identical — it changes synthesis naming and with
it the placement — so this is not a contradiction, but it is the practical limit: **at this margin,
±0.03 ns of WNS and a doubling of the endpoint count are reachable without changing a single gate.**
Rank fixes by what the netlist does, not by a 0.03 ns row delta. `1b29990` is the landed build
because WNS is the bar (see the top of this file), and both rows are in `sim/timing_history.csv`.

### Option B was built and measured first, and it fails

The ticket offered a zero-cost alternative: `-(a*b)` is `(-a)*b`, so let the DSP48E1 post-adder
produce `−(A×B)` via `ALUMODE`. Written as `-48'(a_18 * b_25)` before the `<<<22` — a 42-bit negate,
no `-2^17` operand-overflow hazard — **Vivado does not map it to the post-adder.** It builds the
negate in fabric between the multiply array and `t1a_x`, and the cost is not the 11 CARRY4: it is
that `t1a_x` loses its PREG absorption. `Prop_dsp48e1_CLK_P` then reads **4.009 ns** (AREG/BREG →
the whole 18×25 array → P, unregistered) and the negate lands on top of it:

`u_basis/mul_pre_neg_.../CLK → u_basis/t1a_x_reg[63]/D` — **−1.663, 6.688 ns, 90.3% logic, 350
failing endpoints design-wide.**

It is a row in `sim/timing_history.csv` (`2cc0895`, dirty) and a comment above
`mul_pre_q131_q725_to_q856`. **Do not re-derive it.** The general rule it teaches is worth more than
the ticket: *anything combinational placed between a multiply array and the register that follows it
costs that register its PREG absorption, and the array's full delay lands in the same cycle.*

## #40's four cells are DONE. TNS and endpoints improved hard; WNS got WORSE (2026-08-02, `7c63be7`)

**Read this one as two results, because it is two results.**

| | `b994b8b` | `7c63be7` | |
|---|---|---|---|
| failing endpoints | 36 | **12** | −67% |
| TNS | −2.487 | **−1.530** | −38% |
| **WNS** | **−0.159** | **−0.341** | **0.182 ns WORSE** |
| DSP / LUT / BRAM / CARRY4 | 79 / 9423 / 4.0 / 1324 | 79 / **9452** / 4.0 / 1324 | +29 LUT |

**The fix did exactly what it was predicted to do.** Three operand stages — reproject `A0P`,
projected_area `B1P` and `C0P`, all the same shape as the `B0P` stage already in reproject:

- All four target cells went `AREG=0/BREG=0` → **`AREG=1 BREG=1`** post-route
  (`sim/dsp_reg_census.tcl`, whose `target` lines report them whether or not they still fail).
- **All 23 endpoints closed.** `u_reproject_normalize`, `u_projected_area` and `u_sampler` now hold
  **zero** failing endpoints between them.
- Cost: **+29 LUT** and three cycles of latency (one in reproject, two in projected_area). No
  `ggx_latency_pkg` change was needed — every meta depth in both blocks is keyed on the sqrt or trig
  latency, and all three stages sit outside those spans. Set that against #34's trap 1, ~490 flops
  for 0.017 ns.

**And the WNS regression is causal, not noise.** All 12 remaining endpoints are in `u_basis`, and 10
of them are `t1b_x_shift_reg[*]` at 11–13 logic levels. That cone was **already failing at −0.090** at
`b994b8b`; it is now **−0.341**. Adding stages in two other blocks moved it 0.251 ns, deterministically
— exactly what the variance section says to expect and not to write off.

### The new WNS holder is #36's cone, and #36 said this would happen

`u_basis/mul_pre_q131_q725_to_q8560_return0/CLK → u_basis/t1b_x_shift_reg[63]/D`:

**−0.341, 13 logic levels, 12 CARRY4, 64.6% logic, 5.319 ns data path.**

That is the T1B stage this file already describes — *"a 64-bit negate chained into a rounding
right-shift… twelve CARRY4 in one cycle… the most pipelineable path left"* — and #36 was closed with
the explicit condition: *"The 12 CARRY4 are still in the RTL… **Reopen and re-derive if `u_basis`
comes back.**"* It has come back, it holds WNS, and it owns 10 of the 12 remaining endpoints.

The other 2 are `u_basis/t2b_y_r_reg/A` (−0.014) and `t2b_z_r_reg/D` (−0.034), both `USE_DPORT=1`
with `ADREG` already present — not this defect, and nearly closed anyway.

**So the design is 0.341 ns from 200 MHz rather than 0.159, and every failing path is now in one
block, in one shape, and it is the one shape a register split converts directly into slack.** Whether
that trade was worth taking is a judgement about sequencing; the numbers for it are all above.

### The campaign board, after #40

**#36 is the only live ticket, and it is the only failing shape in the design.** Rewritten against
this netlist with the population above.

*(Superseded by the #36 section above: #36 landed at `735fe89`. The board as it read after #40:)*

| ticket | state |
|---|---|
| **#36** (T30) | ~~live~~ **DONE at `1b29990`** — the T1B cone, 10 of the 12 endpoints, held WNS; the 2 `t2b_*` residuals closed with it |
| #40 (T34) | complete as re-scoped — its four cells are done; the two shapes split out of it went to #36 (`u_basis`) and closed on their own (`cmul_pp8`) |
| #39 (T33) | owns **zero** endpoints since #32; its structural argument survives, its timing premise does not |
| #38 (T32) | a precision defect, not a timing one |
| #26 (T20) | the checkpoint decision |

The direct evidence for #36's split point is that stage 4b runs both lanes through the same rounding
function and they differ by one thing — `t1b_x_shift` takes `-t1a_x`, `t1b_y_shift` takes `t1a_y`.
**`t1b_y_shift` has zero failing endpoints and `t1b_x_shift` has ten.** The 64-bit negate in front of
the 64-bit rounding add is the whole difference.

## #32 is DONE, and it took the RAM write-enable family with it (2026-08-02, `b994b8b`)

**Three rows, one HDL, identical to the digit.** The change is `bc779a6`; `b994b8b` adds only CSV
rows. It was placed and routed once before the commit and twice after, and all three runs returned
−0.159 / −2.487 / 36 / 79 / 9423 / 4.0 / 1324. The first two are flagged `dirty` —
`harness.py`'s `git_state()` samples the tree *before* appending, so a row is clean only if the
previous one was committed first. `b994b8b` is the clean one; quote that.

`u_oct32`'s fold, sign and bias shared the output register's cycle: three chained 19/20-bit adds,
9 logic levels and 6 CARRY4 out of one bit of `u_div_y`'s output register, 60.1% logic, holding WNS
at −0.173 over 10 endpoints. The fold now has its own stage, and the sign and bias — a conditional
negate feeding an add against the constant — collapse into one add/subtract, since `su + 1.0` is
`1.0 -/+ |u|`. Bit-identical output; `oct32_encode_latency()` 84 → 85, `META1_MIN_DEPTH` 213 → 214,
`META1_DEPTH` unchanged at 256.

| | `c51569c` | `b994b8b` |
|---|---|---|
| WNS | −0.173 | **−0.159** |
| TNS | −4.298 | **−2.487** (−42%) |
| endpoints | 65 | **36** (−45%) |
| DSP / LUT / BRAM / CARRY4 | 79 / 9422 / 4.0 / 1324 | 79 / **9423** / 4.0 / 1324 |

**The mechanism is confirmed structurally**, not inferred from the row — `sim/verify_32.tcl`, run
first against `1dc6bd0`'s checkpoint where it reproduces the ticket's cone exactly (9 levels,
6 CARRY4, 60.120% logic, −0.173), then against this run's:

- `u_oct32` holds **zero** failing endpoints.
- The one cone is now two, one per side of the new register, **7 levels and 5 CARRY4 each** — one
  carry chain per component per cycle, where there were three chained. They pass at **+0.870**
  (fold) and **+0.726** (field map).
- 38 `f_abs_*` flops exist in fabric, so the stage landed rather than being re-absorbed (#24's lesson).
- The block's total CARRY4 is **unchanged at 457**, and the design's at 1324. The split cost one LUT
  and ~41 flops, design-wide.

**The 29 endpoints that left are mostly not oct32's.** Only 10 of them were. **#39's entire
population — the 28-endpoint `meta0_data` RAM write-enable family at −0.105 — is gone**, without
`u_reproject_normalize`'s RAM being touched. That is the deterministic collateral the variance
section describes, in the direction that helps for once. **Re-derive #39 before scheduling it; as of
this run it owns nothing.**

**The new WNS holder is `u_basis`.** `u_basis/t2a_x_reg[*]/C → u_basis/t2a_z0_reg/A[0]`, −0.159,
**2 logic levels (LUT5+LUT6), 78.8% route**. A register split buys almost nothing on that shape —
it is a placement/route path, and it is the first time since `394ea9f` that WNS is not logic-bound.

The 36 that remain, by endpoint:

| family | eps | worst |
|---|---|---|
| `u_reproject_normalize/mul_pre` DSP operand ports | 16 | −0.101 |
| `u_basis` (5 separate registers, incl. the new WNS holder) | 5 | **−0.159** |
| `u_projected_area/c0_t1_sq_q240` | 6 | −0.088 |
| `u_sampler/hash1/cmul_pp8` | 5 | −0.136 |
| `u_projected_area` other (s2_t1, mul_q131, sqrt FIFO) | 4 | −0.153 |

Most of that is still **#40**'s shape — a DSP operand port with no input register — now the clear
majority of what is left.

### #40 re-derived at `b994b8b`, and the discriminator is not `AREG`

`sim/dsp_reg_census.tcl` queries every DSP48's register configuration, not just the failing ones,
because the failing list alone cannot say whether a configuration is predictive. It is not:
**18 of 79 DSPs have `AREG=0` and 11 of those have no failing path**, while
`u_sampler/hash1/cmul_pp8_return0__0` has `AREG=2` and holds 5.

What matters is whether **any** register sits between a *driven* operand pin and the multiply array.
`MREG=0` on 66 of 79 is normal and fine — the array gets a full cycle from `AREG` to `PREG`. The
array only lands inside a *pin's* setup when that pin reaches it unregistered:

| | |
|---|---|
| `USE_DPORT=1` (13 DSPs) | `ADREG` catches the operand — pin setup **1.756 ns** |
| `USE_DPORT=0`, driven port unregistered | **the whole 18×25 array is in the setup — 3.7–3.9 ns** |
| port tied to a constant (`cmul_*`) | no timing path on it; why 38 DSPs sit at `AREG=1 BREG=0` clean |

**Exactly four cells are in the middle row, and they hold 23 of the 36 failing endpoints, all at
zero logic levels:**

| cell | port | eps | data path | setup arc |
|---|---|---|---|---|
| `u_reproject_normalize/mul_pre_..._return0__0` | A | 9 | 1.295 ns | **3.722** |
| `u_reproject_normalize/mul_pre_..._return0` | A | 7 | 1.295 ns | **3.722** |
| `u_projected_area/c0_t1_sq_q240_reg` | A | 6 | 1.109 ns | **3.895** |
| `u_projected_area/mul_q131_uq032_to_q131_return0` | B | 1 | 1.361 ns | **3.708** |

**3.722 ns is the arc this file already names twice** — #24's, and "#25's residual … the *identical*
arc, at the *identical* 3.722 ns, that #24 left behind". These are the last four sites that have it.
`cmul_pp8`'s A pin, registered, measures **0.545 ns** on this same netlist; using that as the proxy,
these 23 endpoints close with roughly 3 ns to spare for one extra operand register each. That is a
different order of trade from #34's trap 1 (~490 flops for 0.017 ns).

Two shapes inside #40's current scope are **not** this defect and were split out on the ticket:
`u_basis`'s 4 endpoints (`USE_DPORT=1`, already has `ADREG`, 78.8% route, 0.248 ns of LUT — a
placement problem, and it holds WNS with no ticket), and `cmul_pp8`'s 5 (`AREG=2`, 6 logic levels,
4.507 ns data path — #37's shape, and #37 was closed as owning zero).

### The functional gates, at `bc779a6`

Written down because a P&R row is not a correctness result, and #32 changed arithmetic as well as
adding a register — the sign and the bias collapsed into one add/subtract, which is value-identical
by argument and had to be checked as a fact:

- `python sim/harness.py baseline check` — **clean, 480 Samples**, against
  `sim/baselines/ggx_control_oct32.txt`. This is the criterion that matters; the encoder's output is
  unchanged to the bit despite the tail being rewritten.
- **Bias gate** (pre-encoder tap, `test_ggx_control`): n=480,
  `mean_abs=(1.684e-06, 1.964e-06, 1.738e-06)`, all under the 8e-6 bound.
- **Stream-integrity gate**: `samples=480/480 max_dev=0.001882 tol=1.2e-02 mismatches=0`.
- **Full cascade**: 22 cocotb files, `TESTS` all PASS, 0 FAIL, plus `test_harness.py` **28/28**.
  (The invariant list in #32 says 20 files; there are 22 in `sim/` today.)
- **II=1**: preserved by construction — the new fold register, the output register and the dividers'
  output `tready` all run off the same `pipe_en`, so a stall freezes the tail as one unit and a
  non-stalled cycle advances all of it. `test_oct32_encode`'s gapped+backpressure case is the
  behavioural check: **40 in, 40 out, 0 wrong**.
- **Elaboration depth checks**: pass — `axis_oct32_encode`'s `FRONT_STAGES + DIV_LAT + OUT_STAGES`
  against `oct32_encode_latency()`, and reproject's `META1_DEPTH >= META1_MIN_DEPTH`.

## The variance IS MEASURED and it is ZERO (2026-08-02, `1dc6bd0`)

**The single most important thing on this page, and it corrects what used to be here.** This file said
three times that the run-to-run variance had never been measured and that one re-run of an unchanged
netlist was the cheapest useful 12 minutes the project could spend. **It has now been run.**

`1dc6bd0` is `76847ce` reverted, so its HDL is **byte-identical to `c51569c`** (`git diff c51569c HEAD
-- hdl/` is empty). It was placed and routed from scratch as its own harness run:

| | `c51569c` | `1dc6bd0` (same HDL, fresh P&R) |
|---|---|---|
| WNS / TNS / endpoints | −0.173 / −4.298 / 65 | **−0.173 / −4.298 / 65** |
| DSP / LUT / BRAM / CARRY4 | 79 / 9422 / 4.0 / 1324 | **79 / 9422 / 4.0 / 1324** |

And not just the summary. The **complete failing-path list from both `routed.dcp` files — all 65 paths,
each one's startpoint, endpoint and slack — diffs clean.** Not close: identical.

**The flow is deterministic. Run-to-run variance on an unchanged netlist is exactly 0.000 ns.**

(Scope: same Vivado 2025.1, same machine, same `harness.py pnr` script and directives. That is exactly
the condition under which rows in `sim/timing_history.csv` get compared, so it is the condition that
matters. If the thread count or Vivado version ever changes, this needs re-checking.)

### What this changes, and it is a lot

**Every row in `sim/timing_history.csv` is a result, not a sample.** Two rows differ if and only if the
RTL between them differs. There is no noise floor to attribute anything to, no error bar, and no reason
to hedge a comparison. A/B a change and you get the exact answer.

**The corollary is the uncomfortable half.** The movements #34 measured in blocks it did not touch were
therefore **100% caused by #34** — deterministic collateral, not noise:

- `u_projected_area/meta0_u2_reg → u_trig/s1_addr_reg_*` (1 logic level, BRAM→BRAM):
  −0.301 → −0.474 → −0.435, with `u_projected_area` **identical cell for cell** across all three.
- `u_skid_proj/rd_ptr_reg → a0_t*_r25` (11 levels): −0.215 → −0.443 → −0.366, likewise unchanged.
- `u_sampler/hash1/cmul_pp7 → cmul_pp8`: not failing, → −0.368, → passing.
- And since: `u_sampler` went **1 → 15 endpoints** between `9fceeb1` and `c51569c` with nothing in
  `u_sampler` changed by either commit. That is #35's doing, exactly and reproducibly.

So the old advice — "treat the slack row as a trend, not a result" — was **backwards**. The row is a
result. What it is a result *about* is the whole design, not the cone you edited. **You cannot
attribute a delta to the block you touched.** Adding 350 flops in reproject deterministically moves
`scram0`'s DSP setup arcs, and that movement is part of your change's cost or benefit whether you
predicted it or not.

Device utilization is ~18% LUT / ~19% FF, so this is not congestion. It is an OOC run with no
floorplan: the placer is free, and a few hundred flops in one block redraw the whole map — *the same
way every time*.

**Practical rules, replacing the ones this section used to give:**

1. **Judge a fix on the whole design's row.** Endpoints, TNS and WNS together, against the previous
   row. That comparison is exact.
2. **Still verify the mechanism structurally** (`get_property` on the routed cell, as #24, #34 and #35
   all did). The row tells you whether the design got better; only the netlist tells you whether it got
   better *for the reason you think*. Both matter — #34 is 1-for-2 on exactly that split.
3. **Do not blame variance for a block you did not touch moving.** It is causal. If it is large,
   understand it.
4. **A Pblock/floorplan is no longer needed for reproducibility** — measurements already reproduce. It
   may still be wanted for *stability under change*, which is a different and unmeasured question.

> **2026-08-02, on rule 4.** Still true as written: a floorplan buys nothing for *reproducibility*,
> here or in context. But it is now wanted for a third reason neither this rule nor the rest of this
> section considered — **closure**. In context `u_reproject_normalize` is spread across four clock
> regions and holds most of the remaining failing endpoints. Do not read rule 4 as "floorplanning is
> not worth doing"; it only ever said floorplanning does not make measurements repeatable. See
> `vivado/FLOORPLAN_GUIDE.md`.

### The claim this section used to make

It read: *"at ±0.5 ns this design's per-endpoint slack is set by where the placer put a cone, not by
what the cone contains"*, and concluded that #35, #36, #37 and #32 were aimed at cones swinging further
run-to-run than the fix was worth.

**The first half is true and the second half is false.** Placement does dominate per-endpoint slack at
this range — that part held up. But it is a *deterministic function of the design*, so "swings
run-to-run" was never the right description, and the conclusion drawn from it (don't trust a single
row) was wrong. #35 is the counter-example: it was taken despite this warning and moved WNS 0.262 ns.

Historical note, now settled: #24's 875 → 580 and #25's 580 → 94 were **entirely real**. This file
speculated "some of both was real and some of both was this". None of it was this.

## The design is placement-bound at this slack range (2026-08-02, #34) — SUPERSEDED, see above

**Superseded by the variance measurement above. Kept for the per-cone data, which is still valid; its
conclusions about how to read a slack row are not.** #34 landed in two P&R runs, and between them they
showed that at ±0.5 ns this design's per-endpoint slack is set by where the placer put a cone, not by
what the cone contains.

| | `e27421f` | `fa7ce38` (#34 full) | `9fceeb1` (#34 trimmed) |
|---|---|---|---|
| WNS | −0.301 | −0.474 | −0.435 |
| TNS | −5.789 | −25.979 | −7.556 |
| endpoints | 94 | 178 | **64** |

Only `u_basis` changed in either run. `u_reproject_normalize`, `u_projected_area` and `u_sampler` were
**identical cell for cell** across all three (13346/2026/2362 FF, 5422/1005/1301 LUT, verified with
`get_cells -hier`). They still moved:

- `u_projected_area/meta0_u2_reg/CLKARDCLK → u_trig/s1_addr_reg_*/ADDRARDADDR` (the WNS holder, 1 logic
  level, BRAM→BRAM): **−0.301 → −0.474 → −0.435**.
- `u_skid_proj/rd_ptr_reg → u_reproject_normalize/a0_t*_r25` (#36's cone, 11 levels):
  **−0.215 → −0.443 → −0.366**.
- `u_sampler/hash1/cmul_pp7 → cmul_pp8` (not failing at all at `e27421f`): **→ −0.368 → passing**.

Device utilization is ~20% LUT / ~21% FF, so this is not congestion. It is an OOC run with no
floorplan: the placer is free, and a few hundred flops in one block redraw the whole map.

~~**What this costs the campaign.** #35, #36, #37 and #32 are all "add or move a register" tickets
aimed at cones whose measured slack swings further run-to-run than the fix is worth. A ±0.15 ns swing
on an unchanged netlist is larger than #32's entire premise (−0.034) and #37's (−0.029). **Do not read
a single P&R row as evidence for or against those tickets.** Either Pblock the four blocks so
measurements reproduce, or judge fixes structurally (`get_property` on the cell, as #34 did) and treat
the slack row as a trend, not a result.~~

~~This also reframes the campaign's history. #24 moved 875 → 580 endpoints and #25 moved 580 → 94, both
on one-line changes; some of both was real and some of both was this. Nobody measured the variance at
the time, and it has still never been measured — one re-run of an unchanged netlist would size it, and
is the cheapest useful P&R this project can spend 12 minutes on.~~

**Struck 2026-08-02.** The re-run it asked for was done (`1dc6bd0`) and the variance is **zero** — see
the section above. There is no "swing on an unchanged netlist": the movements listed above are
deterministic consequences of #34's own change. #24's and #25's gains were entirely real.

The three findings that matter:

1. **The sampler's bulk is a ready chain, not its multiplies.** 875 of 1852 failing endpoints (47.2%),
   carrying 42.9% of TNS, route through a combinational AXI-Stream backpressure chain that starts at
   `u_projected_area/d1b_valid_reg` and ends on DSP48 **clock-enable** pins. Measured, not inferred
   (`sim/ready_census.tcl`). This became **#31** and is the campaign's first item. #23 was narrowed to
   `hash0` alone, which is the only sampler bucket that really is the constant multiplies.
2. **The WNS holder is not the multiply it is named after.** #24's path is a skid-buffer distributed-RAM
   read plus operand conditioning into the DSP's `A` port. The lever is an operand register — and the
   register was already in the RTL; synthesis had eaten it. See "#24 is DONE" below. The prediction
   that it "moves WNS and essentially nothing else" was **wrong**: it took 295 endpoints with it.
3. **`projected_area_sq` is structural** — 0 logic levels, DSP straight into DSP, 78.6% of the delay
   inside the DSP macro. #27 was costed as a register split and is not one. **Superseded: it is a
   register split, just not a fabric one** — see the re-derivation below. #27 is closed.

**Read TNS and WNS separately from here on.** #31 should move TNS hard and WNS not at all; #24 the
reverse. That held for #31 and **did not hold for #24**, which moved both. Judging either on the
wrong metric reads a success as a failure — but do not treat the split as a prediction either.

## The ticket list was re-derived AGAIN at `c51569c` (2026-08-02) — three of four were dead

Same method as the `e27421f` re-derivation below: every failing endpoint enumerated off the run's
`routed.dcp` and grouped by **what is wrong with it**, not by hierarchy. 65 endpoints, and thanks to
the variance measurement above these counts are exact rather than indicative.

| family | eps | worst | ticket |
|---|---|---|---|
| reproject `meta0_data` **RAM write-enable** (`b1b_valid_reg` → `/WE`, 3 levels) | **28 (43%)** | −0.105 | **#39** (T33) — new |
| **DSP operand port, no input register, 0–3 levels** — `scram0` (15), reproject-b (7), `projected_area` (4) | **26 (40%)** | −0.172 | **#40** (T34) — new |
| oct32 field mapping, 6 CARRY4, 60.1% logic | 10 (15%) | **−0.173 (WNS)** | **#32** (T26) — **DONE** |
| `u_basis` residue | 1 (2%) | −0.094 | none (was #36) |

**This table is one run stale.** #32 landed at `bc779a6` and took 29 of the 65 with it, including
**all 28 of #39's** — see "#32 is DONE" at the top. Of the four rows above, only the DSP-operand-port
family (#40) still has most of its population. `u_basis` is back to 5 endpoints and holds WNS.

(28 + 26 + 10 + 1 = 65; the DSP-port family spans three blocks, which is why bucketing by hierarchy
hides it — the same mistake this file records the `harness.py survey` table making at `e27421f`.)

**Three of the four remaining campaign tickets were written against populations that no longer exist:**

- **#37 closed (won't-do).** It owned **zero** endpoints. `hash0`'s `cmul_sum` has no failing path at
  all; the entire `u_sampler` population is `scram0`'s DSP A-port, a different defect. The ticket
  pre-authorised this: *"explicitly a close-as-won't-do candidate if the design closes without it."*
- **#36 closed.** Down to **1** endpoint at −0.094, and it is `t1c_x_reg → t2b_z_r_reg` at 2 levels —
  not the 12-CARRY4 T1B cycle the ticket is about. #34 took its population and reported so at the time.
  **The 12 CARRY4 are still in the RTL**; #34 fixed the timing around them, not the chains. Reopen and
  re-derive if `u_basis` comes back.
- **#34 closed.** Per-burst half landed at `9fceeb1`; `u_basis` is down to 1 endpoint. Its Per-sample
  half is **#40**, filed separately exactly as #34 instructed.
- **#32 rewritten.** It said 3 endpoints at −0.034 and it is now **10 endpoints holding WNS at −0.173**.
  Four measurements of one unchanged 6-CARRY4 cone, four different verdicts about its importance —
  that is what it looks like when a ticket's priority is set by its neighbours rather than by itself.

**Two new tickets cover 54 of the 65.** #39 is the largest family and had no owner; note that **288 of
`meta0_data`'s 352 bits are per-burst constants** (`basis_*`, captured once per burst and held), so the
structural lever there is to stop storing them in a per-sample 128-deep RAM at all. #40 is #34's Form 1
in the three blocks #34 did not enter, and it must be read alongside #34's finding that two of its own
four stages **worked and were removed anyway** at ~490 flops for 3 endpoints worth −0.017 total.

Also filed: **#38**, `u2` is 32 bits and 10 of them reach anything — see "The fifo_2deep attempt" above.

## The ticket list was re-derived at `e27421f` (2026-08-01), and most of it was wrong

**Bucket by failure mode, not by block.** The `harness.py survey` table buckets by hierarchy, which is
how 56 of 94 endpoints ended up "unbucketed" and how three tickets kept looking live. Every one of the
94 was enumerated off the run's `routed.dcp` and grouped by *what is wrong with it*:

| family | eps | worst | ticket |
|---|---|---|---|
| ~~**DSP with no pipeline register** — operand port (53) or product (8)~~ | ~~**61 (65%)**~~ | ~~−0.158~~ | ~~**#34**~~ **DONE (Per-burst 40); Per-sample 21 not attempted, see below** |
| ~~**A RAM read sharing a cycle with arithmetic**~~ | ~~**20 (21%)**~~ | ~~**−0.301 (WNS)**~~ | ~~**#35**~~ **DONE** |
| `u_basis` Per-burst: t1b's 12-CARRY4 cycle (5) + an absorbed operand register (3) | 8 (9%) | −0.197 | **#36** (T30) |
| `oct32` divider → output register, 6 CARRY4 | 3 (3%) | −0.034 | **#32** (T26) |
| `hash0` `cmul_sum` in front of the next multiply | 2 (2%) | −0.029 | **#37** (T31) |

**Every one of the 94 has an owner.** For contrast, the three tickets that survived into this
re-derivation covered 7 of the 94 between them, worst −0.034, and none of them owned WNS. Two thirds of
what remains is one uniform fix that had no ticket at all.

Two things the second pass turned up that the first missed, both from reading the *netlist* rather than
the survey table:

- **A sixth instance of the absorbed-register mode**, inside #36. `event_basis` stage 3r writes
  `invlen_r25_3r <= rnd_u25(inv_len_q7_25)` so that stage 4a is a clean reg → DSP path. There are
  **zero** `invlen_r25_3r` flops in fabric — absorbed into `AREG=1` — and the net driving the DSP's
  `A[22]` is named `u_basis/rnd_u25_return0[22]`, the combinational output of the rounding function.
  Six carry chains on the operand path, and it is #24's one-attribute fix again.
- **`u_basis`'s T1B stage runs twelve CARRY4 in one cycle** — a 64-bit negate chained into a rounding
  right-shift, at 67.1% logic. #25 held WNS on five. This is the most pipelineable path left.

What that re-derivation did to the board:

- **#34 (T28) — new.** 61 endpoints, two mirrored forms of one defect: 16 DSP cells whose operand port
  has no `AREG`/`BREG`, and the **only two DSPs in the design with `MREG=0 PREG=0`**, whose multiply
  array runs combinationally to `P` and eats 4.009 ns. Design-wide, 48 of 79 DSPs already carry
  `AREG≥1` and 77 of 79 carry `PREG=1` — these sites are outliers, not a device limit. This is the
  follow-up #24 identified and deliberately left out of its own measurement.
- **#35 (T29) — new.** 20 endpoints, and it holds WNS. Instances **4 and 5** of the failure mode this
  file already names three times.
- **#27 closed**, superseded by #34 on both counts: its 2 remaining endpoints are #34's Form 1, and the
  4.009 ns of "DSP's own propagation" it measured and called unsplittable is #34's Form 2. Its
  "re-estimate this, it is not a register split" flag was the right call — the fix is just `MREG`
  rather than a fabric stage.
- **#32 closed, then reopened** and rewritten to the current measurement. oct32 went 35 → 3 endpoints
  and −0.315 → −0.034, mostly taken by #33. Closing it was a judgement about *sequencing* and that is
  the wrong reason to close rather than rank: the 6 CARRY4 are still in one cycle, and at **63.6%
  logic** it is the most logic-dominated path left, which is the one shape where a split converts
  almost directly into slack.
- **#28 closed — Oct32 is KEPT.** Decided 2026-08-01. Its entire remaining timing cost is 3 endpoints
  at −0.034, against a 128→32-bit output contract and 6 DSPs that #30's bin-pack needs. The two
  configurations were never P&R'd head to head, which is what that ticket asked for; the decision rests
  on the cost of keeping being small and measured. ADR-0001 is annotated, not superseded.
- **#23 re-pointed to #19** as an area ticket. Its timing case is gone — `hash0` is 2 endpoints at
  −0.029 and `scram0`/`scram1`/`hash1` have none at all — but 48 of 79 DSPs on constant multiplies is
  still the binding constraint for four Lanes.

Order (superseded — see the `c51569c` re-derivation above; the live order is now
**#32 → #39 / #40, with #26 due**):
**~~#31~~ → ~~#33~~ → ~~#24~~ → ~~#25~~ → #26 (checkpoint) → ~~#34~~ → ~~#35~~ → ~~#36~~ → #32 → ~~#37~~.**
(#24 was taken before #25; it was never blocked on it.)

**#34 before #35 is a deliberate inversion.** #35 owns WNS and #34 owns bulk, and the usual argument
takes WNS first. The call (Dylan's, 2026-08-01) is that the DSP pipeline registers are the easier fix
to add: #34 is uniform and low-risk where #35 is three separate diagnoses across two Per-sample blocks,
so it shrinks the problem before the harder work starts. **Judge #34 on endpoint count and TNS, not
WNS** — WNS is #35's and is expected to move little.

The tail three are ordered by cost, not by slack. **#36 is the cheapest work in the campaign** —
Per-burst, so no latency is observable, and 3 of its 8 endpoints are a one-line attribute — and it
should be taken first if either of the big two stalls. **#32** costs a Per-sample sideband
realignment for 0.034 ns. **#37** is 2 endpoints at −0.029 in the most Skew-prone block in the design
and is explicitly a close-as-won't-do candidate if the design closes without it.

All four sampler buckets — `hash0`, `hash1`, `scram0`, `scram1` — are effectively closed; `scram0`,
`scram1` and `hash1` have **no failing endpoint at all** and the survey reports them as unmatched.

**(Superseded: it got one, #35, and #35 is done — see "#35 is DONE" above.)**
**The new WNS holder has no ticket.** It is in `projected_area`, and it is a BRAM read into a BRAM
address — see "#25 is DONE" below. Do not assume the remaining tickets are the remaining work: the
five bucketed blocks hold 38 of the 94 endpoints between them, and none of them holds WNS.

## #31 is DONE (2026-08-01, `d1a3467`) — and it exposed the next one

Three registered-ready cuts (`axis_fifo_2deep`, ADR-0003): at `projected_area`'s slave port, ahead of
`sqrt_t`, and on each dimension's joined `{hash, sobol}` pair in the sampler.

|  | before (`394ea9f`) | after (`d1a3467`) |
|---|---|---|
| WNS | −1.330 | **−1.451** (0.121 worse) |
| TNS | −406.686 | **−268.146** (−34%) |
| Failing endpoints | 1852 | **1232** (−33%) |
| Endpoints on the chain (`ready_census.tcl`) | 875 (47.2%) | **0** |
| LUT | 8862 | 9001 |

**The chain is gone, not reduced** — zero failing endpoints through every one of the five census nets.
WNS moved the wrong way by 0.121 ns, exactly as the ticket predicted it might: the holder is
reproject's a-section multiply either way, which is #24's.

**The win was the cut, not the fanout.** The nets came off the failing list at essentially unchanged
fanout (627→614, 705→709, 699→706 — `ready_census.tcl` now reports this column). No `MAX_FANOUT`
attribute and no replication was added. **The fanout lever is untouched and still available.**

A **fourth** cut (ahead of `trig`, so no ready crosses two cores) was built, measured and **reverted**:
−1.356 / −272.843 / 1488 — it buys 0.095 WNS for 256 endpoints and 4.7 ns of TNS. The segment it
would have split measures **+0.523 ns** slack over 709 paths at three cuts. Both rows are in
`sim/timing_history.csv`.

### What it exposed: `oct32` is now the same defect, in fanout form

`oct32` went **35 → 694 endpoints** — 56% of everything that still fails. It was always there, hidden
under the bigger chain. Its worst path:

```
u_reproject_normalize/m00_axis_tvalid_reg/C
  → 1 LUT → u_oct32/u_div_y/divisor_reg[11][12]/CE     −0.534, 87.9% route
```

A clock enable again, and the same `pipe_en = m_ready || !m_valid` idiom — but **one logic level**.
There is no chain to cut here, so #31's lever does not apply.

**Nor is it simply "add MAX_FANOUT" — Vivado has already replicated this enable itself.** The netlist
holds ~35 separate `m00_axis_tready*` nets inside the two dividers (fanouts 41, 41, 33, rest at 2).
An already-split enable that is still 88% route says the loads are physically far from their drivers,
not that there are too many per driver. The candidate fixes are replication *with placement intent*,
a floorplan, or deleting the stall outright — running the dividers free behind a FIFO deep enough
that they are never backpressured, which is the root-cause fix ADR-0003 deliberately did not take.
Filed as **#33**; it is a different piece of work from #28's keep-or-revert decision.

Second-largest is `basis_normalize` at 163 (−0.950), which is #25 — next in the order, unchanged.

## #33 is DONE (2026-08-01, `28489e4`) — delete the enable, don't route it

oct32's two dividers are now RIGID: `axis_fixed_div` gained `ELASTIC`, and with `ELASTIC=0` the
recurrence free-runs and carries **no clock enable at all**. Admission is capped by credits against an
output ring deep enough to hold everything in flight, so it never needs one. Costs one cycle.

|  | before (`d1a3467`) | after (`28489e4`) |
|---|---|---|
| WNS | −1.451 | **−1.045** (0.406 BETTER) |
| TNS | −268.146 | **−184.179** (−31%) |
| Failing endpoints | 1232 | **875** (−29%) |
| `oct32` endpoints / worst | 694 / −0.534 | **10 / −0.101** |
| LUT / BRAM | 9001 / 4.5 | 9207 / 4.5 |

Note WNS improved by 0.4 ns on a ticket written as TNS-only. Not a lever on the WNS path — the holder
is still `reproject_binder` (#24) — but 694 endpoints of congestion leaving the encoder let the placer
do better with everything else. **Do not generalise that**; it is the opposite of what #31 measured.

**Two mistakes worth not repeating, both measured, both one attribute apart from the fix.** They are
the same mistake twice: *a RAM read sharing a cycle with arithmetic.*

1. **The ring inferred as BRAM** (`f2a64eb`: −2.517 / −1296 / 2869, and BRAM 4.5 → 5.5, which is the
   tell). A registered read address plus a registered result *is* a block RAM, so Vivado built one and
   absorbed the divider's output register into it. oct32's 5-CARRY4 field mapping then started from a
   BRAM's ~2.5 ns clock-to-out. Fixed by `(* ram_style = "distributed" *)`.
2. **The sideband as a FIFO beside the core** (`b1b0f6a`: −1.434 / −293 / 1116, oct32 down to 39
   endpoints but its worst slack *worse* at −1.120). The exact-match delay line could not survive a
   rigid divider — the recurrence advances regardless of `front_en`, and the ring holds results for a
   variable time — so it became an elastic FIFO. Correct, but its RAM read landed in the field
   mapping's cycle. Fixed by carrying the sideband **inside** the core (`SIDEBAND_W` / TUSER), so it
   leaves through the same output register as its quotient.

The second fix is the better design independently of timing: the pairing became structural, and the
encoder stopped keeping its own copy of the divider's queueing state — which is exactly the shape of
the `44cb724` enable bug.

**The rigid variant generalises.** `axis_fixed_sqrt` has the identical `pipe_en` idiom, and the
614-fanout enables left inside `projected_area` after #31 are its. Nothing has measured whether that
is worth doing.

## The fifo_2deep attempt: built, refused by the harness, REVERTED (2026-08-02, `76847ce`)

**It is reverted. `axis_fifo_2deep` is unchanged on this branch.** The row stays in
`sim/timing_history.csv` marked UNVERIFIED; do not quote its WNS. What it exposed became **#38**.

`76847ce` set `(* ram_style = "registers" *)` on `axis_fifo_2deep`'s two-entry storage — the #35
follow-up described at the end of the next section. It measured **WNS −0.235, TNS −3.348, 37 failing
endpoints, DSP 71, LUT 9101, BRAM 4.0, CARRY4 1304**, and **the T14 harness refused it**:

```
[harness] *** DSP count moved 79 -> 71 (-8) since c51569c. An unintended move here usually means
          the build lost a source file or a $readmem ROM -- in which case its WNS is meaningless,
          not good news.
```

**That guard is right to fire and the row must not be quoted as a result.** What is established:

- **It is not the classic degenerate build.** `ggx_trig_rom.mem` is present and `[Synth 8-3876]`
  confirms it was read; 0 critical warnings; BRAM unchanged at 4.0 (a missing ROM takes BRAM and DSP
  down together, and it did not).
- **The loss is localised and asymmetric.** All 8 DSPs are `u_sampler/scram1/cmul_pp{3,4,5,6}_return0__{0,1}`.
  `scram1` went **907 → 417 cells, DSP 12 → 4, CARRY4 24 → 4, LUT3 59 → 0**. `scram0` is
  essentially unchanged (1034 → 1018), and `hash0`, `hash1`, `sobol0`, `sobol1` are unchanged. The
  two dimensions are structurally identical in RTL and `axis_nested_uniform_scramble` synthesizes
  once, so this happens in `opt_design`, not synthesis.
- **There is a mechanism, and it is half-proved.** `u2` — which is `scram1_out[31:0]` — reaches
  exactly one consumer in the whole design: the trig ROM's **10-bit** address. Measured on the
  *known-good* `c51569c` netlist, `s1_u2_uq032` holds **10 flops, bits [31:22] only**, with
  `(* keep *)` applied — so `u2[21:0]` has no load anywhere and **that was already true before this
  change**. `u1` is `scram0_out[31:0]` and feeds `sqrt_r`, which uses all 32 bits. That accounts for
  why only `scram1` folded, and it makes the removal legitimate dead-logic elimination.
- **What is NOT established:** why the FIFO's `ram_style` was the *trigger*. The dead bits are
  downstream of `scram1`, the FIFO is upstream of it, and nothing in the mechanism above explains why
  `opt_design` could only see the deadness once `u_join1` stopped being an opaque LUTRAM. Until that
  gap is closed, "8 DSPs of dead logic finally got deleted" is a plausible story, not a finding.

**RTL simulation cannot settle this and did not.** `harness.py baseline check` is bit-identical over
480 Samples and the full cascade is green — but every one of those gates runs the RTL, not the
netlist, so they are blind to exactly this class of divergence. This is the same trap as the
`test_ggx_control` oracle: a green gate is not evidence about the netlist.

**Decision taken (Dylan's, 2026-08-02): reverted.** An unexplained 8-DSP drop is not something to
land underneath #32's measurement, and no gate this project owns can arbitrate it — every accuracy
gate runs the RTL. If the lever is wanted back, its acceptance has to include a **post-synthesis
functional simulation**, which is the only thing that can see this class of divergence. The lever
itself still looks right and still costs no latency; it is the 8 DSPs that were unexplained.

### What it exposed is real, pre-dates it, and is now #38

**`u2` is 32 bits and 10 of them reach anything.** The sampler's second dimension is consumed by
exactly one thing — the trig LUT's **10-bit** address (`addr_comb = u2[31:22]`, `TRIG_ADDR_BITS=10`).
Measured, not inferred: on the routed `c51569c` netlist `s1_u2_uq032` carries `(* keep *)` from #35
and Vivado still built only **10 flops, `[22]`..`[31]`**. `keep` blocks absorption; it does not
preserve bits with no load. `u1` is unaffected — it feeds `sqrt_r`, which uses all 32.

So `scram1` computes a 32-bit nested uniform scramble and 22 bits are discarded, which is why only
`scram1` folded and `scram0` did not. **The dead bits are present at `c51569c` and earlier; the FIFO
change only made them visible to `opt_design`.**

Three things follow, and the third is the one that matters:

- **Area.** ~8 DSPs, **10% of the design's 79**. #19/#30's bin-pack is DSP-bound, and ADR-0001's
  "6 DSPs that #30's bin-pack needs" is arithmetic that changes if 8 were dead all along.
- **Bias.** `addr_comb` is a bit-slice, i.e. truncation, so mean phi error is **−π/1024 ≈ −3.07 mrad**
  — a systematic rotation of the whole sample set, not a zero-mean error. This is the exact defect the
  `rnd_s18`/`rnd_s25` helpers exist to fix everywhere else in this design, left un-rounded here.
- **No gate can see either.** `test_ggx_control`'s `projected_ref` reproduces the same `>> 22`
  truncation, so the Bias gate's `mean_signed ~1e-6` and Stream-integrity's `0 mismatches` say nothing
  about whether 1024 azimuths is enough. **The reference models this quantization rather than checking
  it** — the same shape as issue #5, where `control_ref_sequence` built its expectations from a DUT
  tap. Add it to the list of things a green gate does not prove.

Filed as **#38**, with the levers (narrow the contract; more address bits; or a small-angle correction
`sin(a+d) ≈ sin(a) + d·cos(a)` that buys ~12 more bits of phi for about one DSP and no BRAM) and the
note that it should be settled **before #30**.

## #35 is DONE (2026-08-02, `c51569c`) — the slack moved, the endpoint count did not

Both RAM reads now have their own cycle. This is the ticket the campaign was told to judge on WNS,
and WNS is what it moved.

|  | before (`9fceeb1`) | after (`c51569c`) |
|---|---|---|
| WNS | −0.435 | **−0.173** (0.262 BETTER) |
| TNS | −7.556 | **−4.298** (−43%) |
| Failing endpoints | 64 | 65 |
| `u_projected_area` eps / worst | 13 / −0.435 | **4 / −0.053** |
| `u_reproject_normalize` eps / worst | 43 / −0.366 | 45 / −0.173 |
| `u_basis` eps / worst | 7 / −0.082 | **1 / −0.094** |
| `u_sampler` eps / worst | 1 / −0.037 | **15 / −0.172** |
| DSP / LUT / BRAM / FF / CARRY4 | 79 / 9371 / 4.5 / 19817 / 1324 | 79 / 9422 / **4.0** / 20110 / 1324 |

**Neither site holds a failing path.** Zero endpoints start at `u_skid_proj` or end on `a0_t*_r*`, and
the `meta0_u2_reg → u_trig/s1_addr_reg` family is gone from the list entirely.

### Site 1: the register was there; a BRAM had eaten it (the #24 lever again)

One attribute. `(* keep = "true" *)` on `s1_u2_uq032`.

The RTL has always put a register between meta0's read and the trig ROM's address port. The netlist
did not: a registered read pointer plus a registered read result **is** a block RAM, so Vivado built
one and absorbed that flop as `meta0_u2_reg`'s own `ADDRB` register. Routed cell before: `RAMB18E1`,
`RAM_MODE=SDP`, `DOA_REG=0 DOB_REG=0`, and **zero** `s1_u2_uq032` flops in fabric. The cycle boundary
landed *before* the read instead of after it, so the RAMB18's **2.454 ns** clock-to-out, a reset
AND-gate (the "1 LUT2" — it is `DOBDO & aresetn`, not address arithmetic as the ticket guessed) and
the ROM's own address setup all shared one cycle.

After: **10 `s1_u2_uq032` flops in fabric** — exactly the ten bits that reach the address; the other 22
have no load and were trimmed, which is what you want. Vivado resolved the read by moving `meta0_u2`
out of block RAM into **distributed RAM** (`RAM64M`/`RAMD64E`), leaving `meta0_vhz` in a RAMB18E1 and
`meta0_rd_ptr` in its 8 fabric flops. **That is the BRAM count moving 4.5 → 4.0 and the LUT count
+51** — it is this change, not noise. Note it is the same resolution #33 reached by hand with
`(* ram_style = "distributed" *)`; here `keep` on the consumer got there on its own.

### Site 2: A0I, a cycle that does nothing but the read

The ticket offered a register or a carry split and said to prefer the register. The register is right,
and the measurement says why. Before, on the −0.366 path:

```
u_skid_proj/rd_ptr_reg/C
  FDRE clock-to-out                       0.456
  route to 68 RAM address pins            1.160   <-- the actual cost
  RAMD32 read                             0.152
  route off m_axis_tdata                  0.969
  ---------------------------------------------
                                          2.737 ns before the consumer's first LUT
  then 2 LUT6 + 1 LUT4 + 7 CARRY4         2.607
```

**The RAMD32 primitive is 0.152 ns of that; the other 2.585 ns is the pointer's route to a fanout-68
address and the read's route back out.** "Distributed RAM is cheap" is true of the primitive and false
of the hop. A carry split inside `rnd_s25` would have divided the 2.607 and left the 2.737 alone.

`A0I` is a new elastic stage that captures the slave port and computes nothing; the round-half-up
narrowing now starts from `a0i_data`, a flip-flop. Post-route: **284 `a0i_data` flops** (68 of the 352
bits have no downstream load and were trimmed) and `a0_t1_r18`/`a0_t1_r25`/`a0_t2_r18`/`a0_t2_r25`
still at 18/25/18/25, i.e. #24's `keep` is intact and this is an added stage, not a moved one.

Costs one cycle of Per-sample **latency**. II=1 is unaffected — it is an ordinary elastic stage — and
**no depth anywhere moved**: `ggx_latency_pkg` does not describe reproject's a-section, and `META0`
and `META1` are elastic minimums keyed on fire signals that both sit downstream of the sqrt. The
ticket priced this as a sideband realignment; it is not one.

### The new WNS holder is #32's, and the sampler came back

**New WNS holder, −0.173:** `u_oct32/u_div_y/g_rigid.m00_axis_tdata_reg[0] → u_oct32/m00_axis_tdata_reg[6]`,
**9 logic levels** — oct32's output field mapping. That is **#32**'s family, which this file last
recorded at 3 endpoints and −0.034. #32 is the most logic-dominated path left and was already ranked
as the one shape where a split converts almost directly into slack; it is now also the holder.

**`u_sampler` went 1 → 15 endpoints, worst −0.172**, all `scram0` `fabric FF → DSP48E1 A port` at
**0 logic levels** — #34's Form 1, in a block this file declared "effectively closed" with no failing
endpoint at all. **Nothing in `u_sampler` changed.** Read the placement section at the top of this
file before treating that as a regression or as work: a 0.15 ns swing on an unchanged cone is exactly
the variance that section says has never been measured. It is also the shape that #34's Per-sample
half would address, and #34 declined it on evidence — see "The Per-sample half was not attempted".

Third is `b1b_valid_reg → meta0_data_reg_*/WE` at −0.105, 3 levels, a distributed-RAM write enable in
reproject. No ticket owns it.

### The lever this ticket identified and did not pull

**`axis_fifo_2deep`'s storage should not be a RAM.** It is a *2-entry* FIFO whose `mem[0:1]` Vivado
infers as distributed RAM, so `m_axis_tdata` is a RAM read addressed by a registered pointer and
**every consumer of every Cut in the design starts its cycle 2.7 ns late**. There are **seven**
instances (`u_join0`, `u_join1`, `u_skid_proj`, `u_in_fifo`, `u_sqrt_t_fifo`, `u_sqrt_fifo`,
`u_norm_fifo` — 832 bits between them). `(* ram_style = "registers" *)` on `mem`/`mem_last` would make
the output a flop-fed 2:1 mux at **zero latency cost**, which is strictly better than paying a cycle
per site as #35 did — but it is one uniform change across every backpressure cut in the design, and it
was deliberately kept out of #35 so this measurement stayed clean. That is the same call #24 made
about #34. **It has no ticket.** Raise it before spending another Per-sample cycle on this family.

**Update (same day): it was pulled as `76847ce`, the harness refused the result, and it was reverted.
See "The fifo_2deep attempt" near the top of this file.** The lever itself still looks right; what is
unresolved is an 8-DSP drop in `u_sampler/scram1` that came with it, now filed as #38.

## #34 is DONE (2026-08-02, `9fceeb1`) — the endpoints closed, the slack did not follow

Four register stages, each an **extra** operand register for a DSP48E1 to absorb, never a relocated
one: `00p` and `s3p` in norm3, `0P` and `3P` in event_basis. The existing captures hold their flops
under `(* keep = "true" *)`.

**It did structurally exactly what the ticket predicted.** Every targeted DSP went `AREG=0 BREG=0` →
**`AREG=1 BREG=1`** post-route, with the fabric capture intact (18/25 flops each — this is not #24's
relocation). `u_basis` went **48 → 7** failing endpoints; all 40 of #34's are gone, and so is the
−0.197 CARRY4 chain that #36 owns.

**Design-wide it is 1 for 2 on the ticket's own metrics**: endpoints 94 → **64** (−32%), but TNS
−5.789 → −7.556 and WNS −0.301 → −0.435. The ticket said to read endpoint count and TNS and expected
WNS to move little. See the placement section at the top of this file for why the other two moved:
**the blocks that lost the slack did not change by a single cell.**

### Two stages were built, measured, and deliberately removed

`4A2` (a second product register, for Form 2's missing `MREG` on
`mul_pre_q131_q725_to_q8560_return0`) and `4E` (an operand register for the t2a `A` ports) both
**worked** — 4A2 bought the DSP a `PREG`, 4E took t2a to `AREG=1`. They cost **~490 flops to close 3
endpoints worth −0.004, −0.004 and −0.009.** With them in (`fa7ce38`), `u_basis` grew +388 FF / +320
LUT and the design measured **−0.474 / −25.979 / 178**. Removing them recovered the per-sample blocks
from 175 endpoints to 57.

So Form 2 is **not** closed, and that is the ticket's "reported with a reason" branch: its 2 endpoints
are −0.004, and the register that fixes them is not worth 225 flops in this block. #27's 4.009 ns
"unsplittable DSP propagation" *is* splittable with `MREG`, as #34 argued — it is just not worth
splitting at this price. The other Form 2 DSP (`u_projected_area`, 6 eps at −0.080) is Per-sample and
was never in this half.

**The trap that nearly went in with them.** Removing 4E meant also removing the `(* keep *)` from
`t1c_*_r25` / `vh43_*`. With no 4E stage to absorb, *those* registers are what the t2a DSPs take as
`BREG` — pinning them in fabric would have left the port with nothing at all, i.e. worse than
baseline. A `keep` is only correct next to the extra stage it protects.

### The Per-sample half was not attempted, and the measurement argues against it

`u_reproject_normalize` (13 eps) and `u_projected_area` (8) are Per-sample: II=1 must hold, and
`ggx_latency_pkg` plus every dependent sideband depth moves with the added cycle. The ticket said to
land Per-burst first and let the measurement decide. It decided: the Per-burst half bought −30
endpoints and gave back 0.134 ns of WNS, in a design where an unchanged cone moves ±0.15 ns anyway.
Paying Skew risk for the same trade is not supportable on this evidence. **Split it into its own
ticket if it is ever wanted; do not reopen it inside #34.**

## #24 is DONE (2026-08-01, `504f007`) — the register was there; synthesis had eaten it

One attribute. `(* keep = "true" *)` on `a0_t1_r18/r25` and `a0_t2_r18/r25`.

|  | before (`28489e4`) | after (`504f007`) |
|---|---|---|
| WNS | −1.045 | **−0.764** (0.281 BETTER) |
| TNS | −184.179 | **−157.352** (−15%) |
| Failing endpoints | 875 | **580** (−34%) |
| `reproject_binder` endpoints / worst | 8 / −1.045 | 96 / −0.581 |
| DSP / LUT / BRAM / CARRY4 | 79 / 9207 / 4.5 / 1310 | 79 / 9211 / 4.5 / 1324 |

The RTL had said for a long time that the a-section square is "a clean reg → DSP multiply", with the
round-half-up narrowing riding the A0 capture. The netlist disagreed. Vivado had absorbed all four
capture registers into the DSP48E1's **pre-adder register** — the routed cell read `AREG=0 BREG=0
MREG=0 PREG=1 ADREG=1 USE_DPORT=1`, and there were **zero** `a0_t*_r*` flops in fabric. With the
capture inside the DSP, the Cut's RAMD32 read, the rounding LUTs and the DSP's A-port setup all
shared one cycle: that was the −1.045 path. Holding the flops in fabric gives that work the two
cycles the RTL always allocated it. `USE_DPORT` went 1 → 0, confirming the absorption is gone.

**This is the third instance of one failure mode** (the other two are under #33): *the netlist quietly
relocating a register the RTL had placed deliberately, so a RAM read ends up sharing a cycle with
arithmetic.* BRAM absorption, pre-adder absorption, and a sideband FIFO beside a core are the same
bug wearing different hats. When an RTL comment claims a clean reg → X path, **check the routed cell's
register properties** before believing it. `get_property {AREG BREG MREG PREG ADREG USE_DPORT}` on the
DSP, and `get_cells -hier` for the flops that should exist.

**The residual −0.581 is a different path, and it is structural.** With no register left anywhere on
the DSP's input side, `A[27] → PREG` is now a **3.722 ns** setup arc — the whole 25×18 multiply is in
the same cycle as the operand route. (The 1.756 ns figure quoted for the old path was `A[0]`, the
fastest bit of the array, into ADREG; do not reuse it as "the" A-port setup.) The 96 endpoints are
that one hop, `a0_t2_r25_reg[24]` → `mul_pre_.../A[27]`, 0 logic levels and 74% route.

Closing that needs the DSP to own an input register again *without* giving back the fabric capture —
i.e. a **separate** `A0P` operand stage for the DSP to absorb, which is exactly the b-section's
`B0 → B0P → B1A → B1P` shape, at the cost of one cycle. **This has no ticket yet.** It was kept out
of #24 so the measurement stayed clean; #26 is the checkpoint that decides whether the campaign runs
far enough to want it, so raise it there rather than assuming it.

**The b-section is the control that proves the shape.** Its `b1p_*` DSPs are still `ADREG=1
USE_DPORT=1` with only 2 `b0p_*` flops left in fabric — the same absorption, so the "Vivado packs
these as the DSP's AREG/BREG" claim at line ~499 is not what the netlist does either. But its worst
A-port path is only **−0.115** (`b0_t1_s_reg[30]` → 3 LUT6 → `b1p_hx_t1_q241_reg/A[0]`). The
absorption is not itself the defect: an absorbed pre-adder register is *cheap on the DSP side* and
expensive on the side feeding it. The a-section was the one that lost, because what fed it was a
distributed-RAM read. Read that before generalising "absorption is bad" into a rule.

## #25 is DONE (2026-08-01, `e27421f`) — the split the survey predicted, and it landed

One register. norm3's output scale was a single stage doing a 16-way arithmetic shift by
`(23 + shift)` *and* the two 64-bit saturation compares that follow it. T16 measured that cycle at
9 logic levels and **5 CARRY4** — the most carry chains in one cycle anywhere in the survey.
`scale_q856_to_q131` is now `shift_q856` into a new **S3S** register, with the existing
`saturate_q1_31` applied a cycle later. The two halves compose to exactly the old expression.

|  | before (`504f007`) | after (`e27421f`) |
|---|---|---|
| WNS | −0.764 | **−0.301** (0.463 BETTER) |
| TNS | −157.352 | **−5.789** (−96%) |
| Failing endpoints | 580 | **94** (−84%) |
| `basis_normalize` endpoints / worst | 129 / −0.764 | **21 / −0.158** |
| DSP / LUT / BRAM / CARRY4 | 79 / 9211 / 4.5 / 1324 | 79 / **9126** / 4.5 / 1324 |

**This is the largest single move of the campaign, and the only ticket whose premise the survey had
confirmed in advance.** It is also the one place where "count the CARRY4 on the path" was the whole
analysis. Note LUT went *down* by 85 with a stage added: the shifter and the comparators stopped
being mapped as one cone.

Two of the ticket's stated risks did not materialise, and it is worth saying so explicitly rather
than leaving them open. The folded recurrence was **not touched** — the split is outside the engine,
in norm3's wrapper — so nothing needed re-proving beyond the ordinary gate, and `harness.py baseline
check` is bit-identical over 480 Samples. And the second, differently-shaped population under the
worst path **is real** (see below), but it did not blunt the fix.

Gates at `e27421f`, from one `python sim/test_ggx_control.py` run (it prints both, and the harness
refuses to compare a baseline against a run whose gates failed): Bias **mean_signed (+2.772e-07,
−1.504e-06, +2.928e-07)** against the 8e-6 tap, Stream-integrity **480/480, max_dev 0.001882,
0 mismatches**. Every cocotb test file in `sim/` was run — **20**, not the 16 the ticket's invariant
says; the cascade has grown since that phrasing — plus `test_harness.py`'s 28 unit tests.

`NORM3_WRAPPER_STAGES` 9 → 10. norm3 is instantiated exactly once, by event_basis, with
`FOLD_INVSQRT=1`, so the cycle is Per-burst and free; its consumer is the `hs_*` elastic chain,
which has no exact-match depth to keep. **No per-sample block gained a stage.**

### The residual is 21 endpoints of one shape, and it is #24's residual again

The block's 12 worst remaining endpoints are all the same shape — `fabric FF → DSP48E1 A port`,
**0 logic levels** — split between the s3a normalize multiplies and the input-square DSPs. (12 of
the 21, not all 21: `get_timing_paths` was read down to the worst 12 in the block and the rest were
counted, not inspected. The survey report itself only ever holds the worst path per block.) The
worst:

```
s3s_y_q856[37]_i_1_psdsp_4/C → mul_pre_q131_q725_to_q856_return0__0/A[19]
  −0.158, data path 1.352 ns, 0 levels
```

1.352 ns of data path against a **3.722 ns `Setup_dsp48e1_CLK_A[19]`**. All six of the block's DSPs
report `AREG=0 BREG=0 PREG=1` (five with `MREG=0`; only `z2_d_reg` has `MREG=1`): with no register
on the A path and none on the product, the whole 18×25 array is in the same cycle as the operand
route. That is the *identical* arc, at the *identical* 3.722 ns, that #24 left behind on reproject's
a-section — and the fix is the same one that section needs, a separate operand stage for the DSP to
absorb. **It still has no ticket.** It now has two call sites, which is the argument for raising it
at #26.

(The startpoint's name is a placer artifact. `_psdsp_` cells are replicas the placer created next to
the DSP, and Vivado named them after an unrelated `s3s` cone; 318 of them exist inside norm3. Do not
read the RTL signal name off a post-route cell name — `get_cells` on any of this block's RTL operand
registers returns nothing, and that is renaming, not deletion.)

**None of the three paragraphs above is in a saved report** — `survey_paths.rpt` holds only the
worst path per block. They come from a `routed.dcp` query, which is the cheap way to ask this kind
of question (ADR-adjacent note: P&R is ~12 minutes, reopening a checkpoint is seconds). To reproduce
against the run's `routed.dcp`: `get_property {AREG BREG MREG PREG}` over
`get_cells -hier -filter {REF_NAME =~ DSP48*}` under `u_basis/normalize_warped_view`,
`get_timing_paths -slack_lesser_than 0` filtered on that prefix for the endpoint list, and
`get_cells -hier -filter {NAME =~ */*_psdsp* && IS_SEQUENTIAL}` for the replica count.

### The new WNS holder: a BRAM read into a BRAM address

```
u_projected_area/meta0_u2_reg/CLKARDCLK        (RAMB18E1)
  → DOBDO[10] → 1 LUT2 → u_trig/s1_addr_reg_1/ADDRARDADDR[9]   (RAMB36E1)
  −0.301, 4.420 ns data path, 2.454 ns of it the RAMB18's own clock-to-out
```

**This is the fourth instance of the failure mode this file already names twice** (BRAM absorption
and the sideband FIFO under #33, the pre-adder absorption under #24): *a RAM read sharing a cycle
with something else.* Here it is a metadata BRAM read reaching the trig ROM's address port through
one LUT. 2.454 ns of the 5 ns budget is gone before any logic runs, so the lever is a register
between the two RAMs, not the LUT.

It is in `projected_area` and **no ticket owns it** — it was inside the unbucketed 317 at `504f007`.
**Superseded (2026-08-02): it became #35's site 1 and is fixed.** The diagnosis above is right about
the lever ("a register between the two RAMs, not the LUT") and wrong about one detail — the register
was already in the RTL, absorbed as the meta0 BRAM's address register, and the LUT2 is a reset gate
rather than address arithmetic. See "#35 is DONE".

## Pipeline (top = `axis_ggx_control`)
`u_basis` (event_basis, **PER-BURST** — computed once, then N samples stream) → then the **PER-SAMPLE**
chain: `u_sampler` (sobol → scramble → hash) → `u_projected_area` → `u_reproject_normalize`.
Per-burst vs per-sample is the key axis: per-burst latency is ~free (can serialize/fold); per-sample
must stay pipelined at II=1.

## Q-format decisions (and WHY)
- **sqrt (`axis_fixed_sqrt`)**: input UQ0.32, output UQ0.32 = `floor(sqrt(x)·2^32)` emitted directly
  (the old "Q1.31 / root<<15" header comments were stale — verified against perfect squares:
  x=k² → out=k<<16). Non-restoring recurrence (add/sub mode = registered remainder sign; root bit =
  result sign; no compare, no restore mux). **`SIG_BITS=24`** (was 32): the root is MSB-first so
  24 significant bits = `floor(sqrt(x)·2^24)`, left-aligned back into UQ0.32. Bias ~−3e-8, negligible
  vs the 8e-6 gate. Why: shrinks the per-iteration remainder add (the timing binder) and area.
- **div (`axis_fixed_div`)**: non-restoring long division, quotient Q7.25 (WIDTH=32, FRAC_BITS=25 →
  57 steps). Each step **split into SUB + SELECT** stages (isolates the WIDTH+1 subtract's carry chain
  from the borrow-mux/quotient-bit), latency 59→116, bit-identical. Why: the fused step was the binder.
- **inv_sqrt (`axis_fixed_inv_sqrt_nodsp`)** = S/sqrt(x) with S=0.25: sqrt then divide 0.25/sqrt(x) →
  Q7.25. Sideband (x/y/z/shift) rides two exact-match delay lines matching sqrt+div latency.
- **Quantize-to-1-DSP (the DSP-count lever: 139→85 DSP)**: a full 32×32 signed multiply is a 4-DSP
  cascade whose A→PCOUT delay is 4.21 ns with **zero logic levels** → cannot be pipelined under 5 ns,
  must be narrowed. Truncate operands to **≤18b × ≤25b** so the product fits ONE DSP48E1 (Vivado fills
  AREG/MREG/PREG automatically, no fabric cascade). Q1.31 → Q1.17 (18b) and Q1.24 (25b) → **Q2.41**
  product. `mul_pre_*` helpers pre-round+narrow the operands into a register one stage upstream so the
  multiply is a clean reg→DSP path (no rounding carry chain fused into the multiply cycle).
- **Round-half-up (`rnd_s18/s24/s25/u18/u25`)**: plain bit-slicing truncates toward −∞ → the quant
  error is **systematically BIASED, not zero-mean**, and bias does NOT average out under Monte-Carlo
  (noise does). Fix = add the MSB of the dropped field (an increment of the narrowed value + a
  top-of-range equality guard, NOT a full-width pre-add — keeps the DSP path short). **The real
  accuracy gate is `mean_signed` < BIAS_TOL 8e-6, not `max_err`** (max_err is blind to bias). NOTE the
  0.065 tolerance in some tests is arbitrary (Dylan picked it) — never cite it as a safety margin.
- **Width de-inflation (Q2.62→Q2.41, Q8.56→Q8.34)**: the `<<<21`/`<<<22` products carried 21/22
  guaranteed-zero low bits. Carrying the natural 43-bit product and re-indexing the downstream slices
  is accuracy-neutral. DONE + committed for norm3 lensq, reproject **b-section**, event_basis
  z2/t2a, projected_area. **CAUTION (learned this session):** applying it to the reproject **a-section**
  + event_basis **t1b** was bit-identical but **REGRESSED timing** (WNS −1.454 → −1.903) — on this
  congestion-bound design the "dead" register bits are load-bearing for placer spreading; removing them
  densifies and reroutes worse. That attempt was **reverted**. Width reduction is a 5-lane *area* lever,
  not a single-lane *timing* lever here.
- **Constant multiplies (hash/scramble) MUST NOT be truncated**: these are hash arithmetic — every
  input bit must reach every output bit (avalanche), quantizing biases sample PLACEMENT. Done as a
  **bit-exact 16-bit split**: `x·C = x_lo·C_lo + ((x_lo·C_hi + x_hi·C_lo)<<16) mod 2^32` (three 16×16
  partial products = 1 DSP each, no cascade; `cmul_pp` lands in the existing mult reg slot, `cmul_sum`
  next stage → no added latency). `×5` strength-reduced to `x+(x<<2)`. Scramble `cmul_sum` later
  carry-split into its own reg ahead of the XOR (SIDEBAND_DEPTH grew to keep VALID_DATA_OFFSET=−4).

## THE FOLD (this session's main change — being committed now)
`event_basis` was **50% of the design's cells smeared across all 6 clock regions** because it held two
fully-unrolled `inv_sqrt_nodsp` (sqrt + 116-stage split div + two 100-bit sideband delay lines) in a
block that runs **once per burst**. That over-provisioning was the design's dominant route-bound
congestion (`normalize_warped_view` = 2184 failing endpoints @ 85% route).
- **New `hdl/axis_fixed_inv_sqrt_folded.sv`**: sequential resource-shared engine — the SAME sqrt(24) +
  div(57) recurrences run one iteration/cycle over a single small datapath (an FSM). Single subtract
  per loop (trivially meets 5 ns); the sideband just waits in one register so the delay lines vanish;
  ~75× fewer FFs. Per-iteration arithmetic copied bit-for-bit from `axis_fixed_sqrt(SIG_BITS=24)` +
  `axis_fixed_div(32,25)` → **bit-identical**. `s00_axis_tready` low while busy (~85 cyc).
- **`axis_fixed_norm3`**: new param `FOLD_INVSQRT` (0 = pipelined for per-sample reproject; 1 = folded)
  chosen via generate. `event_basis` uses folded for BOTH its inv_sqrt (norm3 + standalone);
  `reproject`'s norm3 stays pipelined (per-sample, needs throughput).
- **VERIFIED bit-identical** (not untested): folded unit test + `test_ggx_event_basis` +
  `test_ggx_reproject_normalize` (unaffected) all green, and **`test_ggx_control` is BYTE-identical to
  the pre-fold baseline** (max|err| 1.8e-5, mean_signed +9.7e-7/−2.8e-6/−1.1e-6). event_basis running
  once per burst hides the folded latency (still 480 outputs).
  **CAVEAT (2026-07-31):** that byte-identical claim validates the FOLD, not the sampler. The pre-fold
  baseline itself carried a misaligned sample stream (see "Sampler TDATA/TVALID skew" below), and
  `test_ggx_control` structurally cannot see it: the test builds its expected values from a monitor
  tapping the *reproject input inside the DUT*, so it checks reproject+norm3 math against whatever
  arrives — never that the u1/u2 sequence is correct. `control_ref_sequence` (the true end-to-end model)
  is defined in the file but **never called**. Only `test_integration_dual` scoreboards the sampler
  output per-index.
  **RESOLVED 2026-07-31 (issue #5):** `control_ref_sequence` is now wired into `test_ggx_control` as a
  second, independent Stream-integrity gate, built offline from the Command list with no DUT signal
  contributing, and demonstrated to FAIL on a ±1 scramble sideband perturbation while the Bias gate
  still passes. Note it was not merely unused — it was **wrong**: it scrambled the sobol *index*,
  which the RTL does not do, putting it O(1) away from the hardware. `test_ggx_control` can now see
  the whole Lane.
- **P&R impact (OOC, 5 ns, no phys_opt):** WNS −1.344 → −1.454 (staircase — see below), but
  TNS −1176 → −569 (−52%), failing eps 4069 → 2265 (−44%), CARRY4 2862 → 1772 (−38%), `u_basis`
  26591 cells (6 regions) → 15785 (2 regions, un-smeared). A structural/congestion/area win.
  **STALE — these figures no longer reproduce; see "Timing re-baseline" below.** They describe a
  25925-FF intermediate tree; the committed design is 18290 FF. The structural/congestion argument
  still holds, the numbers do not.

## Sampler TDATA/TVALID skew (found + fixed 2026-07-31)
The pipeline rewrites left the sideband taps deeper than the data paths, and the *module* tests then
codified the skew as a "characterised offset" instead of failing on it:
- **hash**: data 17 regs vs `valid_pipeline[17]` (18) → TDATA led TVALID by 1. Masked mid-burst because
  the hashed field is `tdata[31:0]` = `seed_base`, a **per-burst constant** — but it leaked the *next*
  burst's seed on each burst's last beat. Fix: added `final_mix_pipe[5]` (data 18 = valid 18).
- **scramble**: data 19 regs vs `SIDEBAND_DEPTH+1` = 15 → TDATA lagged TVALID by 4. This one carries
  real per-sample data, so it **corrupted the stream**: first 4 samples junk, everything shifted,
  cross-burst leakage. Fix: `SIDEBAND_DEPTH` 14 → 18 (both paths 19).
- Both `VALID_DATA_OFFSET` constants pinned to **0**. On `main` both blocks were aligned (10/10 and 7/7)
  — the "offset the system co-tunes around" never existed; it was a regression, not a design property.
- **Lesson:** a passing `test_ggx_control` was NOT evidence the sampler is correct. Still run
  `test_integration_dual` in the cascade — but as of issue #5 `test_ggx_control` carries its own
  Stream-integrity gate and would now catch this skew class itself. A ±1 perturbation of
  `SCRAMBLE_SIDEBAND_DEPTH` also fails the **build** now, via the elaboration checks from issue #10.

## What's VERIFIED vs LEFT
- **Verified:** entire cascade bit-identical after the fold. Accuracy gate held at every step.
- **State (2026-07-31):** fold committed. Since then, workstreams A and B are done — the
  Stream-integrity gate (#1/#5) and the latency package as law (#2, #6–#10). Full suite 19/19 green;
  `test_ggx_control` byte-identical to its pre-refactor baseline throughout, and post-route
  netlist-equivalent (see re-baseline below). Workstream C (#3, #11/#12) is also done: the
  event_basis stage 2/2a/2b chain is rebuilt as four uniform elastic register stages
  (`hs_zop -> hs_sq -> hs_sub -> hs_clamp`), closing a latent dropped-payload hazard that lost
  4 of 6 items under backpressure. Next in the chain is workstream D (#4, Oct32) and #17 (the
  per-burst T2 arithmetic wall, which now holds WNS) — **neither started.**
- **WNS is −2.139, not −1.454 — see "Timing re-baseline" below before planning against it.**
- **Then:** Phase 2 = real bitstream + Zybo bring-up (NO `create_bd.tcl` exists — the tracked
  `vivado/design_1_wrapper.bit` is the OLD pre-refactor design; reuse the `timing-recovery-loop`
  repo's `create_bd.tcl` + PYNQ Overlay pattern). Phase 3 = 5-lane resource-vector bin-pack.

## Timing re-baseline (2026-07-31, Vivado 2025.1)

The **−1.454 figure above does not reproduce.** Measured today with `sim/impl_breakdown.tcl`
(OOC, xc7z020clg400-1, 5 ns, no phys_opt):

| | documented (stale) | measured 2026-07-31 |
|---|---|---|
| WNS | −1.454 | **−2.078** |
| TNS | −569 | **−1653.089** |
| Failing endpoints | 2265 | **5929** |
| Total endpoints | 64989 | **49028** |
| Slice registers | 25925 | **18290** |
| LUTs / DSP / BRAM | — | 9296 / 85 / 4.5 |
| CARRY4 | 1772 | **1352** |

**This is not a regression from the latency-package work.** The same script was run on `e4dfd50`
(the commit before that work) and on the current tree: `timing_summary_impl.rpt` and
`viol_breakdown.rpt` come out **byte-identical**, WNS −2.078 on both. The package refactor is
netlist-equivalent post-route, which is stronger evidence than the bit-identical simulation output.

The stale numbers came from `sim/*_fold.rpt` / `*_baseline.rpt`, saved 07-27 17:15–17:21 — three days
*before* the fold was committed (09ffccb, 07-30 18:02). They describe a 25925-FF intermediate tree,
not what is committed. Endpoint count alone (64989 vs 49028) shows it is a different design.

**Two traps that make bad timing numbers look plausible — both now fixed, both worth knowing:**
- `sim/ggx_trig_rom.mem` is gitignored, and Vivado does **not** error on a missing `$readmem` file. It
  warns, leaves the ROM uninitialized, constant-folds the whole trig LUT away, and reports timing for
  a design 12 DSPs and 2.5 BRAMs lighter. Run `python sim/gen_roms.py` first; `rtl_sources.tcl` now
  aborts if the file is absent.
- 5 of the 8 Tcl scripts were missing `axis_fixed_inv_sqrt_folded.sv` and had failed synthesis
  outright since the fold. All 8 now take their file list from `sim/sources.py`.

### After workstream C (44def36, event_basis elastic rebuild)

Its own P&R run, nothing else in it:

| | before (031323a) | after (44def36) |
|---|---|---|
| WNS | −2.078 | **−2.139** (−0.061, a regression) |
| TNS | −1653.089 | **−1242.465** (−25%) |
| Failing endpoints | 5929 | **3249** (−45%) |

The WNS holder moved to `u_basis/t2a_x_reg` / `t2a_z0_reg` — the **T2 arithmetic band**, which that
change does not touch. Read as placement/routing churn on an unrelated path rather than causation,
which is what ADR-adjacent issue #3 predicted. It is still a regression and is recorded as one.

### Workstreams C, D and the T2 band (2026-07-31, in order, each its own P&R run)

| step | WNS | TNS | failing eps |
|---|---|---|---|
| 031323a (before C) | −2.078 | −1653 | 5929 |
| C: event_basis elastic rebuild | −2.139 | −1242 | 3249 |
| #17 stage 4d (T2 saturate/round split) | −0.992 | −423 | 1992 |
| #17 stage 5d (T2 sat/add split) | −1.178 | −543 | 2081 |
| #16 Oct32, first attempt | **−2.154** | −3835 | 10630 |
| #16 Oct32 + encoder stage-0 split | −1.478 | −778 | 3429 |
| #16 + encoder enable fix (final) | **−1.330** | **−407** | **1852** |
| #31 ready-chain cuts (`d1a3467`) | −1.451 | **−268** | **1232** |
| #31 fourth cut, REVERTED (`19dfebb`) | −1.356 | −273 | 1488 |
| #33 rigid dividers, ring in BRAM (`f2a64eb`) | −2.517 | −1296 | 2869 |
| #33 ring forced to fabric (`b1b0f6a`) | −1.434 | −293 | 1116 |
| #33 sideband inside the core (`28489e4`) | **−1.045** | **−184** | **875** |
| #24 a0 rounding regs kept in fabric (`504f007`) | **−0.764** | **−157** | **580** |
| #25 norm3 shift/saturate split (`e27421f`) | **−0.301** | **−5.8** | **94** |
| #34 DSP operand registers, per-burst half (`fa7ce38`) | −0.474 | −26.0 | 178 |
| #34 trimmed, 4A2 + 4E dropped (`9fceeb1`) | −0.435 | −7.6 | **64** |
| #35 both RAM reads given their own cycle (`c51569c`) | **−0.173** | **−4.3** | 65 |
| fifo_2deep in registers (`76847ce`) — **UNVERIFIED, DSP 79→71** | *−0.235* | *−3.3* | *37* |

**ADR-0001's timing premise is NOT borne out, though the final picture is mixed
rather than simply bad.** The ADR argued the per-sample normalize was "the
largest block in the design and the holder of worst negative slack", so deleting
it would help closure. Against the pre-Oct32 point (−1.178 / −543 / 2081):

  WNS               −1.178 → −1.330   0.15 ns WORSE
  TNS               −543   → −407     25% BETTER
  failing endpoints 2081   → 1852     11% BETTER

So it did not buy closure and it did not hold WNS, but it did reduce the bulk of
the violation. The WNS holder is reproject's a-section DSP multiply
(`mul_pre_q131_q131_to_q262`) either way — the same path before and after, never
yet addressed directly.

Note the −1.478 figure recorded earlier in this file was measured with a
defective encoder (a dropped/duplicated-payload bug under gapped input, fixed in
44cb724); the fix removed logic as well as the defect.

What it bought: DSP 85 → 79, LUT 9296 → 8947, BRAM unchanged, FF 18290 → 18888,
and the output contract shrinks 128 → 32 bits (the DDR3 bandwidth argument).

Why it did not pay off in timing: the normalize was replaced by an encoder
containing TWO 78-stage dividers on the per-sample path. The block is smaller in
DSPs but not obviously easier to place, and the WNS holder simply reverted to
reproject's a-section DSP multiply (`mul_pre_q131_q131_to_q262`), the same paths
that held it before at −1.178, now worse at −1.478 from added congestion.

**This is a decision point, not a settled outcome.** Keeping Oct32 is defensible
for the bandwidth and DSP savings; reverting it is defensible if single-lane
closure is the only goal. The evidence is here rather than an argument either way.

**A process note worth keeping:** the encoder synthesized standalone at −0.282
and was integrated on that basis; in context, post-route, it was −2.154 and the
design's worst path, from three absolute values and two adds sharing a cycle
behind a distributed-RAM read. OOC synth is badly optimistic on this design for
NEW blocks too, not just for changes to existing ones.

### The staircase, as measured at 031323a
The top five violating paths are now **all per-burst `u_basis` t1b→t2 DSP paths**, which inverts the
old priority — the reproject floorplan was wall #1, and is not the binder any more:

1. **−2.078 (per-burst):** `u_basis/t1b_x_shift_reg[32]` → `u_basis/t2b_y_r_reg` (DSP48E1 A port).
   8 logic levels, CARRY4=5, logic 2.209 ns (42%) / route 3.029 ns (58%).
2. **−1.887 (per-burst):** `t1b_y_shift_reg[32]` → `t2a_x_reg` / `t2a_z0_reg`.
3. **−1.430 (per-burst):** `t1b_x_shift_reg[32]` → `t2b_z_r_reg/D[16]`.
4. **−1.419 (per-sample):** `u_reproject_normalize` `meta0_wr_ptr` → `meta0_data` RAM write address.

`u_reproject_normalize/u_norm_h` still dominates **TNS** (2056 failing endpoints at −1.200), so
reproject is the bulk-of-violations problem while `u_basis` holds WNS.

**Why this is good news:** the WNS holder is **per-burst** work, where latency is nearly free per
`CONTEXT.md`. Pipelining or folding the t2a/t2b band costs throughput nothing, and is a far cheaper
lever than floorplanning the per-sample reproject datapath. The old wall #2 note said exactly this;
it is now wall #1.

## How to measure / verify
- **Recorded measurements** (issue #20): `python sim/harness.py pnr` place-and-routes and appends a
  row — commit, WNS, TNS, failing endpoints, DSP, LUT, BRAM, CARRY4 — to the tracked
  `sim/timing_history.csv`, refusing a degenerate build and an unexplained DSP change.
  `python sim/harness.py baseline check` compares the Lane's Oct32 output, word for word, against the
  committed `sim/baselines/ggx_control_oct32.txt`. See **`docs/harness.md`**. Quote rows from that
  file rather than re-transcribing numbers out of a report. The manual flows below still apply when
  you are investigating *where* the slack went, which the harness does not tell you.
- **Tests** (from `sim/`, `.venv`, cocotb 1.9.2): `python test_<name>.py`. Cascade after any RTL change:
  `test_fixed_sqrt` → `test_fixed_inv_sqrt_nodsp` (and `test_fixed_inv_sqrt_folded`) →
  `test_ggx_event_basis` → `test_ggx_reproject_normalize` → **`test_integration_dual`** (the ONLY
  per-index sampler scoreboard — catches stream skew that `test_ggx_control` is blind to) →
  **`test_ggx_control`** (the accuracy+bias gate; see the caveat above — it is not end-to-end).
- **Timing** = OOC full place+route only (`sim/phase0_enum.tcl` or `sim/impl_breakdown.tcl`, ~10 min,
  **no phys_opt** — measured useless at −0.105 as well as above −0.5 ns; see the phys_opt section
  near the top for why, it is not a margin question). OOC *synth* timing is badly optimistic on
  this design — always trust post-route. Reports land in `sim/timing_summary_impl.rpt`,
  `viol_breakdown.rpt`, `phase0_logic_vs_route.rpt`. (These + checkpoints are gitignored; regenerate.)
  **Run `python sim/gen_roms.py` first** — see the ROM trap under "Timing re-baseline". All 8 Tcl
  scripts now source `sim/rtl_sources.tcl`, generated from `sim/sources.py`; after adding or renaming
  an RTL file run `python sim/sources.py --emit-tcl` (`--check-tcl` verifies it is current).
- **Comparing two trees:** always diff endpoint counts and DSP/FF/BRAM as well as WNS. A silently
  degenerate build (missing ROM, missing source file) reports a perfectly plausible WNS; the resource
  counts are what give it away.

# GGX floorplanning guide — in-context (Vivado GUI)

Rewritten 2026-08-02 against the in-context block design. The previous version of this file targeted
the out-of-context project `vivado/ggx_floorplan` and every number in it was from the fold era; both
are gone. **Floorplan the in-context build only.** In OOC the datapath has the whole die to itself,
which is exactly why `phys_opt` moved nothing there — there was nothing to move.

## State of the in-context build

`4a507af` implemented in context for the first time and landed at **WNS −2.083 / 15,643 failing
endpoints**. Most of that was an AXI plumbing bug, not the datapath: the S2MM stream was 128 bits
wide carrying a 32-bit Oct32 payload, which forced a 128→64 `axi_dwidth_converter` down to the
64-bit HP port, and that converter held the worst path. Fixed by narrowing the stream in
`hdl/axis_ggx_control_dma_wrapper.v` and giving each DMA master its own HP port.

| | `4a507af` | after the width/HP fix |
|---|---|---|
| WNS | −2.083 | **−0.650** |
| TNS | −6519.876 | **−39.053** |
| failing endpoints | 15,643 | **241** |
| LUT / FF | 13,823 / 26,173 | 11,906 / 23,992 |
| DSP | 79 | 79 |

Per cell:

| cell | `4a507af` | now |
|---|---|---|
| `ggx_0` | −1.109 | **−0.596** |
| `axi_dma_0` | −2.083 | **−0.650** |
| `axi_mem_intercon` | −1.718 | **+0.096** ✅ |
| `processing_system7_0` | −1.368 | **+0.142** ✅ |
| `ps7_0_axi_periph` | −0.088 | **+0.094** ✅ |

## Read this before drawing a Pblock

**The datapath's worst path changed shape when the plumbing was fixed, and it is no longer the pure
placement problem that justified this guide.** It was:

```
u_reproject_normalize/meta0_wr_ptr_reg[2]_rep/C -> .../meta0_data_reg_64_127_237_239/RAMA/WADR2
-1.109   0 logic levels   92.2% route
```

It is now, at −0.596:

```
u_sampler/hash1/cmul_pp7_return0/CLK -> u_sampler/hash1/cmul_pp8_return0/A[12]
6 logic levels   logic 1.851 ns   route 2.962 ns (~62%)
```

That is the hash constant-multiply partial-product chain — the deliberate 16-bit split that
`docs/archive/handoff.md` says must not be truncated. Six logic levels is **not** a zero-levels placement
problem, and a Pblock is not obviously the right instrument for it.

Route is still ~62% of that path and `u_reproject_normalize` is still smeared across four clock
regions, so a floorplan may well still be worth measuring. But do not start from the assumption that
placement is the whole story — **re-derive the worst path's route/logic split before you decide**,
and expect a Pblock to help the route-bound population (still the majority of the 241) rather than
this particular endpoint.

Do not try to floorplan your way out of an `axi_dma_0` path. The DMA now holds WNS at −0.650, in the
S2MM realigner's scatter logic. That is a config question, not a placement one.

Note the realigner is **not** engaged by the 32b-stream/64b-memory-map width difference — this guide
used to say it was, and that was an unmeasured inference. `funct_need_realigner`
(`axi_datamover_v5_1_vh_rfs.vhd:50351`) gates on `indet_btt OR dre OR gp_sf` with no width term; here
DRE is 0 while store-and-forward and indeterminate-BTT are both 1, and indet-BTT is forced by Simple
DMA mode (`C_INCLUDE_SG=0`). Widening the stream cannot remove it. See `docs/archive/handoff.md` for the full
derivation.

## What a Pblock is, and what you are actually trying to do

A **Pblock** is a placement constraint: a rectangle of the die, plus a list of instances that must be
placed inside it. That is the whole concept. It does not change the netlist, the logic, or the
routing — only *where* the placer is allowed to put things.

**The goal is to shorten one wire.** The clearest example is the `4a507af` path quoted above — the
one that is no longer WNS, but which shows the mechanism exactly. A write pointer drove the address
of a distributed RAM *in the same block*, with **no logic between them at all**. Its 5.4 ns was
almost entirely the signal physically travelling across the die, and it travelled that far because
the placer had scattered `u_reproject_normalize` across both columns.

The placer is not malfunctioning. It minimises a global cost across the whole design and has no way
to know which internal path decides the clock. A Pblock is how you say: *all of this block's cells
live in these regions*. The pointer and the RAM then land near each other and the route delay falls.

So a Pblock buys you **distance**, and nothing else. That is why the route/logic split is the thing
to check first: on a path that is 90% route it is the whole lever, and on a six-deep logic chain it
is a small correction to a problem that mostly is not about distance.

**What it costs.** A Pblock removes placement freedom the placer was using for something else. Pack
one past ~70% and the router congests — you win on distance and lose more on detour. So a Pblock is a
**hypothesis you measure**, not a fix you apply: draw it, re-implement, read WNS. Change one at a
time, or the number cannot tell you which one did it.

**When it will not help.** If a path is logic-bound (several LUT levels or a long carry chain, high
LOGIC%), no amount of floorplanning helps — that needs pipelining or narrower operands. Check the
route-vs-logic split on the path before reaching for a Pblock. This is why floorplanning was the
wrong lever for the OOC build, and why the current in-context WNS holder — six logic levels — is a
weaker case for it than the path it replaced.

## Open the design

Do not re-run implementation to look at placement — it is a 12-minute run and the routed checkpoint
already exists.

```
vivado vivado/ggx_bd/ggx_bd.xpr        # Flow Navigator -> Open Implemented Design
```

or read-only, without the project:

```tcl
open_checkpoint vivado/ggx_bd/ggx_bd.runs/impl_1/design_1_wrapper_routed.dcp
```

Instance paths are rooted at the BD wrapper, and note the `inst/` level the module-ref cell adds:
`design_1_i/ggx_0/inst/u_axis_ggx_control/u_reproject_normalize`.

## The device: `xc7z020clg400-1`, 6 clock regions

The columns are **not** the same size. X0 is the narrow left column (the PS7 hard block is on the
left edge and the DMA/interconnect naturally settle there); X1 is the wide right column.

| region | LUT | FF | DSP |
|---|---|---|---|
| X0Y0 | 10,000 | 20,000 | 60 |
| X0Y1 | 4,800 | 9,600 | 20 |
| X0Y2 | 4,800 | 9,600 | 20 |
| X1Y0 | 12,800 | 25,600 | 40 |
| X1Y1 | 10,400 | 20,800 | 40 |
| X1Y2 | 10,400 | 20,800 | 40 |

Whole design in context: 11,906 LUT (22.38%) / 23,992 FF (22.55%) / 79 DSP / 7 BRAM. **Capacity is
not the problem — 22% fill.** The problem is where the blocks sit.

## Where things actually are

Measured from the current `design_1_wrapper_routed.dcp` (post width/HP fix). Regenerate this table
rather than trusting it after any placement-affecting change:

```tcl
open_checkpoint vivado/ggx_bd/ggx_bd.runs/impl_1/design_1_wrapper_routed.dcp
foreach blk {u_basis u_sampler u_projected_area u_reproject_normalize} {
  set cells [get_cells -quiet -hier -filter "NAME =~ */ggx_0/*/$blk/*"]
  array unset n; array set n {}
  foreach c $cells {
    set s [get_property -quiet SITE $c]
    if {$s eq ""} continue
    set r [get_property CLOCK_REGION [get_sites $s]]
    if {$r eq ""} continue
    incr n($r)
  }
  set parts {}
  foreach r [lsort [array names n]] { lappend parts "$r=$n($r)" }
  puts "$blk total=[llength $cells] : [join $parts { }]"
}
```

| block | cells | distribution |
|---|---|---|
| `u_reproject_normalize` | 20,890 | **X1Y0=13,236  X1Y1=4,348  X0Y0=2,102  X0Y1=1,178** |
| `u_basis` | 6,288 | X0Y0=5,933  X1Y0=339 — consolidated |
| `u_projected_area` | 3,614 | X1Y0=2,621  X0Y0=972 |
| `u_sampler` | 3,586 | X0Y0=3,246  X1Y0=304  X0Y1=2 |
| `axi_dma_0` | 4,268 | X0Y1=3,447  X0Y0=585 |
| `axi_mem_intercon` | 190 | X0Y0=104  X0Y1=38  X1Y1=8 |
| `ps7_0_axi_periph` | 1,003 | X0Y1=853  X0Y2=88 |

Read that table for the three things it says:

1. **`u_reproject_normalize` is the one block still smeared** — 20,890 cells across all four lower
   regions, straddling both die columns. It is the obvious first Pblock, but see the warning above:
   its internal route path is no longer the WNS holder, so measure, don't assume.
2. **`u_basis` consolidated itself into X0Y0** once the plumbing shrank, without any Pblock. It is
   6,288 cells now, not the 15,785 the pre-rewrite guide recorded — the folded inv_sqrt shrank it
   ~60%. Leave it alone.
3. **The infrastructure now stays on its side.** `axi_mem_intercon` collapsed from 5,024 cells to
   **190** when the crossbar and both width converters disappeared, and `axi_dma_0` has no presence
   in the X1 column at all any more. X1Y2 is entirely free and most of X1Y1 is too — there is room
   for the datapath to spread into the right column deliberately rather than accidentally.

## Suggested starting floorplan

Two experiments, in this order, **one at a time**. Do not constrain the infrastructure — it already
sits entirely in the left column and holds no failing endpoint outside `axi_dma_0`, which a Pblock
cannot help anyway.

**Experiment 1 — `pb_sampler`: `u_sampler` → X0Y0.** Small, cheap, and aimed at the actual WNS
holder. `u_sampler` is only 3,586 cells but 304 of them sit in X1Y0, across the column boundary from
the other 3,246 — and the −0.596 path is `hash1/cmul_pp7 → cmul_pp8`, inside this block. Pulling it
into one region is the most direct test available of how much of that 2.962 ns route is distance.
Cheap to try, and cheap to discard if it does nothing.

**Experiment 2 — `pb_reproject`: `u_reproject_normalize` → X1Y0 + X1Y1.** 20,890 cells into
23,200 LUT / 46,400 FF — comfortable at roughly 60% LUT fill. This pulls the 3,280 cells currently
stranded in X0Y0/X0Y1 back into the right column. It does not target WNS; it targets the bulk of the
241 failing endpoints, so judge it on TNS *and* WNS, and remember TNS gains never substitute for a
WNS regression.

Do not pack a Pblock past **~70%** — past that the router loses more than the placer gained. Two
Pblocks changed at once tells you nothing about which one moved the number.

## The GUI loop

1. **Open Implemented Design** (above).
2. **Layout → Floorplanning.** In the **Device** view sidebar enable **Routing Congestion** — the hot
   areas plus the highlighted critical path are the argument for where a Pblock goes.
3. **Reports → Timing → Report Timing Summary**, click the worst path, let it highlight in the Device
   view. On a zero-logic-level path you are looking for length, not depth.
4. Toolbar **Draw Pblock**, drag a rectangle over the target region(s), then drag the instance from
   the **Netlist** pane onto it.
5. Right-click the Pblock → check **RESIZE**; the **Statistics** tab gives LUT/FF/DSP/RAM fit per
   Pblock. Fix over-fill here, not after a 12-minute implementation run.
6. **File → Constraints → Save.** They land in `vivado/ggx_bd_pblocks.xdc`, which is tracked and is
   already wired into the project by `build_bd_project.tcl`. Do **not** save into `vivado/ggx_clk.xdc`
   — that belongs to the OOC project and its `create_clock` would fight the PS7's generated clock.
7. **Run Implementation**, then `report_timing_summary`. Or from the shell, which also prints the
   per-cell split and the worst path's route/logic shape:
   `vivado -mode batch -source vivado/run_bd_impl.tcl`

## Reading the result

**WNS is the bar** (`docs/archive/handoff.md` standing requirements). A floorplan that improves TNS or
failing-endpoint count while WNS regresses is a regression, and the trade must be stated explicitly,
not netted out.

Record the per-cell split, not just the headline — the point of the in-context build is knowing
*whose* path is worst:

```tcl
foreach c {ggx_0 axi_dma_0 axi_mem_intercon processing_system7_0 ps7_0_axi_periph} {
  set cs [get_cells -quiet -hier -filter "NAME =~ */$c/*"]
  set p [get_timing_paths -quiet -max_paths 1 -to $cs]
  puts "$c [get_property SLACK $p]"
}
```

Baseline to beat — after the width/HP fix, **no Pblocks yet**. WNS −0.650, TNS −39.053,
241 failing endpoints:

```
ggx_0                 -0.596
axi_dma_0             -0.650
axi_mem_intercon      +0.096
processing_system7_0  +0.142
ps7_0_axi_periph      +0.094
```

**These numbers do not go in `sim/timing_history.csv`.** That file is the OOC harness and its history
must stay comparable across rows. In-context results belong in `docs/archive/handoff.md`, as `4a507af` did.

P&R is deterministic here — byte-identical RTL reproduces to the digit — so a changed number is a
real result and not noise. It is a result about *the whole design*, though, not about the block whose
Pblock you drew.

## If the floorplan is not enough

The fallback on record (`4a507af`) is architectural, not a timing tweak: clock the AXI infrastructure
at 100 MHz on `FCLK_CLK1` with `CONFIG.c_prmry_is_aclk_async {1}` on the DMA so it does the CDC on
the streams, keeping only the datapath at 200. That needs deciding, not trying.

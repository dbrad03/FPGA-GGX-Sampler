# One Lane and a BVH engine, not five Lanes

The roadmap targets **5 Lanes at 200 MHz = 1.0 Gsample/s**, and separately a BVH
ray-tracing engine that consumes Samples in the PL. Both are premised on a closed
Lane. That Lane now exists, closes in context, and has run on silicon — so the
numbers the roadmap said to re-derive can be re-derived.

They do not support five Lanes. They do not support four either, if a BVH engine
is ever going to exist.

## Decision

**Build one Lane and as many BVH traversal units as fit. Park the multi-Lane
chain (#21 → #23 → #29 → #30).**

## The arithmetic

**Five identical Lanes do not fit.** A Lane is **79 DSP** (measured, routed, in
context — `vivado/ggx_bd_2clk_Performance_Explore_util.rpt`). 5 × 79 = **395
against 220 available**. The roadmap's "85 DSP/Lane" is stale; the conclusion
gets worse, not better. Issue #19 already reached this and replaced the target
with four heterogeneous Lanes.

**But four Lanes and a BVH engine are mutually exclusive.** #19's winning mix —
2 DSP-based + 2 DSP-free — lands at **220/220 DSP**, exactly full, leaving
**zero DSPs and ~7.9k LUT** for anything else. Möller–Trumbore intersection is
multiply-heavy and wants the same DSPs. So multi-Lane and BVH are not sequential
milestones; they are **competing plans for one die**. `docs/archive/roadmap.md:110`
records this risk in the abstract. The numbers make it concrete.

**Free today, with one Lane and the full DMA infrastructure placed and routed:**

| axis | used | free |
|---|---|---|
| DSP | 79 | **141** |
| LUT | 12,184 | ~41,000 |
| FF | 24,398 | ~82,000 |
| BRAM tiles | 10 | **130** (~4.6 Mb) |
| Slice occupancy | 5,969 (44.9%) | 7,331 |

One Lane is 79 DSP / 10.6k LUT / 21.8k FF / 4 BRAM. **All** the AXI, PS, CDC and
reset infrastructure together is 2.7k LUT / 3.7k FF / **0 DSP**. A traversal
engine plus intersection fits the free budget comfortably, and 130 free BRAM
tiles cover the roadmap's ~500 KB node cache several times over.

## Why one Lane is enough

**A traversal engine cannot consume what one Lane produces.** A pipelined
traversal unit visiting ~40 nodes per ray at 200 MHz sustains roughly **5
Mray/s**. One Lane produces **~183 MSample/s** (measured through the DMA;
200 at the Lane's output). That is an oversupply of roughly **40×**. You would
need dozens of traversal units before Sample supply became the constraint, and
the die cannot hold them.

**And one Lane already covers the target frame rate.** 1080p at 60 Hz with one
GGX Sample per pixel needs **124 MSample/s**. One Lane delivers ~183 through the
DMA and 200 in the PL. In any plausible ray tracer you are traversal-bound long
before you are sample-bound.

**Sample generation is the part that is already solved.** Lane scaling buys
throughput that nothing on this device can consume.

## Consequences

- **#21, #23, #29, #30 are parked**, not closed — they become live again only if
  the BVH engine turns out to need far fewer resources than expected, or the
  design moves to a larger part. #23 carries a hard measured note that DSP/area
  reduction does **not** ease timing on this design, so it was never a timing
  play.
- **The 5-Lane bandwidth table in `docs/archive/roadmap.md` is moot.** It computes DDR
  contention at 1 Gsample/s. At one Lane, consumed in the PL, DDR is not in the
  Sample path at all.
- **Consuming Samples in the PL removes the DMA ceiling.** Measured, the S2MM
  path caps at ~183 MSample/s and ~61% of HP1's theoretical bandwidth. A BVH
  engine fed directly from the Lane's stream never pays that.
- **Two constraints are real and must be designed against**, not assumed away:
  1. **Slice occupancy is already 44.9% at 22.9% LUT utilisation** — the design
     is spread, and a BVH engine competes for slices and for the 2,040 SLICEMs
     already partly consumed by 1,556 distributed-RAM LUTs. The honest headroom
     number is the slice row, not the LUT row.
  2. **The BVH engine needs its own HP port and its own bandwidth line.** S2MM
     currently has HP1 to itself. Scene and triangle traffic is a second master
     that nothing in this repo has budgeted. HP2/HP3 are free.

## Considered and rejected

- **Four heterogeneous Lanes (#19), then a BVH engine later.** Rejected: it
  consumes 220/220 DSP, so "later" never comes. It also rests on a LUT estimate
  (~300 LUT per converted constant multiply) that an unreferenced measurement in
  `sim/timing_history.csv:30` suggests is ~5× pessimistic — meaning the bin-pack
  is built on a number nobody has confirmed either way.
- **Two Lanes plus a BVH engine.** Fits on DSP (158/220) and is the natural
  fallback, but it doubles the Sample supply against a consumer that already
  cannot keep up with one Lane. Revisit only if traversal turns out far cheaper
  than expected, or if a second Lane feeds a genuinely separate consumer.
- **Fewer Lanes to free DSPs for more traversal units.** There is only one Lane;
  there is nothing to give back.

## Status

Accepted, 2026-08-06. Supersedes the 5-Lane target in `docs/archive/roadmap.md` and
re-scopes #19. Resource figures from
`vivado/ggx_bd_2clk_Performance_Explore_util.rpt` (routed, in context);
throughput figures from `docs/validation/BOARD_VALIDATION_2026-08-06.md`.

The traversal-unit rate (~5 Mray/s) is an **estimate**, not a measurement — it is
the one number here that could move the conclusion, and it would have to be wrong
by more than an order of magnitude to do so. Measure it early in the BVH work.

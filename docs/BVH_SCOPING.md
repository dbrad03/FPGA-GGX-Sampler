# BVH engine: scoping

What a BVH ray-tracing engine on this die would cost, what it would deliver, and
which parts of that are measured versus estimated. Written 2026-08-06, after
first board bring-up.

Vocabulary follows [CONTEXT.md](../CONTEXT.md). The Lane-count decision is
[ADR-0004](adr/0004-one-lane-and-a-bvh-engine-not-five-lanes.md); this document
is the detail behind it.

> **§5's software study has been done: [BVH_CACHE_STUDY.md](BVH_CACHE_STUDY.md)**
> (2026-08-13). It measures nodes-per-ray and the cache hit rate on Sponza and
> the Stanford bunny, and supersedes the estimates in §3 and the reasoning in
> §4. Headline: **one traversal unit sustains 2.9 Mray/s on bounce rays and
> 4.2 Mray/s on primaries, so 720p30 needs 10 units and 3 fit.** The estimates
> below survive better than expected — §3's nodes-per-ray band is right once
> fetches and visits are distinguished — but §4's conclusions about what to do
> with the BRAM are wrong. Read the study before acting on §4.

## 1. What the die actually has left

Measured, routed, in context — `vivado/ggx_bd_2clk_Performance_Explore_util.rpt`
(one Lane + full DMA infrastructure):

| axis | total | used | **free** | note |
|---|---:|---:|---:|---|
| DSP48E1 | 220 | 79 | **141** | all 79 are the Lane; infrastructure uses 0 |
| Slice LUT | 53,200 | 12,184 | 41,016 | of which LUTRAM/SRL 1,998 |
| Slice Register | 106,400 | 24,398 | 82,002 | |
| **Slice** | 13,300 | 5,969 | **7,331** | **44.9% occupied at 22.9% LUT** |
| BRAM tile | 140 | 10 | **130** | ~4.6 Mb |
| BUFG | 32 | 2 | 30 | |
| MMCM / PLL | 4 / 4 | 0 / 0 | 4 / 4 | all free |

**Read the Slice row, not the LUT row.** The design is spread: 22.9% of LUTs
occupy 44.9% of slices. A BVH engine competes for *slices*, and for the 2,040
SLICEMs already partly consumed by 1,556 distributed-RAM LUTs. Treat ~7,300
slices as the budget, not ~41,000 LUTs.

Per-instance split (OOC synthesis, `<inst>_utilization_synth.rpt`; pre-LUT-
combining so it oversums ~9%):

| instance | LUT | FF | BRAM | DSP |
|---|---:|---:|---:|---:|
| `ggx_0` (one Lane) | 10,578 | 21,798 | 4 | **79** |
| `axi_dma_0` | 1,680 | 2,270 | 3 | 0 |
| everything else (PS, intercon, CDC, resets) | 1,023 | 1,381 | 3 | 0 |

## 2. What a traversal engine costs — one row measured, four still estimated

> **The slab test has been built and measured** (2026-08-13):
> `hdl/axis_bvh_slab2.sv`, `sim/results/axis_bvh_slab2_ooc.csv`. **12 DSP
> exactly as estimated, 1,927 LUT against ~1,500 estimated, 674 slices, 0
> BRAM.** The DSP column was right; the LUT column was 28% optimistic. See
> §2a. The other four rows are still arithmetic.

Below is the original estimate, kept as written so the comparison in §2a is
against what was actually predicted rather than a tidied version of it. It is
arithmetic from the algorithm, not measurement.

A conventional ray-box slab test needs, per node: 6 multiplies (or 6 multiplies
folded into the precomputed reciprocal direction), 6 subtracts, and a min/max
reduction. A binary BVH visits two children per node pop.

| block | DSP | LUT (est.) | BRAM | basis |
|---|---:|---:|---:|---|
| ray setup (1/ray reciprocal) | 4 | ~600 | 0 | one `axis_fixed_div`-class unit, folded |
| slab test, 2 boxes in parallel | 12 | ~1,500 | 0 | **MEASURED: 12 DSP, 1,927 LUT, 674 slices — §2a** |
| traversal FSM + stack | 0 | ~800 | 1 | short stack, 32-64 entries in LUTRAM/BRAM |
| node cache | 0 | ~300 | 16-32 | see §4 |
| Möller-Trumbore intersection | 20 | ~2,500 | 0 | 20 multiplies pipelined |
| hit/shading interface | 2 | ~500 | 1 | |
| **one traversal unit** | **~38** | **~6,200** | **~20-35** | |

**Against the free budget: ~38 of 141 DSP, ~6,200 of 41,016 LUT, ~20-35 of 130
BRAM.** So **one unit fits comfortably; three fit on DSP (114/141)**; the binding
axis becomes slices and BRAM, not DSP.

> The last sentence has held up and the first one has not, quite. §2a measures
> the slab test 28% above its LUT estimate, and slices — which this table never
> costed at all — are on an extrapolation the tightest axis of the three. "Three
> fit on DSP" is still true and is no longer the interesting question.

Confidence: the DSP column is fairly firm (multiply counts are structural). The
LUT column is a guess and this project has a recorded case of a LUT estimate
being **5x** pessimistic (`sim/timing_history.csv:30`, ~63 LUT per converted
constant multiply against #19's ~300). **Do not bin-pack against the LUT column
until one unit has been synthesised.**

## 2a. The slab test, measured

`hdl/axis_bvh_slab2.sv`, out of context on `xc7z020clg400-1` at 5.000 ns, synth
+ opt + place + route, no phys_opt. Best of a five-directive sweep
(`PerformanceOptimized/Explore/Explore`); every row is in
`sim/results/axis_bvh_slab2_ooc.csv` and the flow is `sim/ooc_module.tcl`.

| | §2 estimate | **measured** | |
|---|---:|---:|---|
| DSP48E1 | 12 | **12** | exact |
| Slice LUT | ~1,500 | **1,927** | estimate 28% optimistic |
| Slice Register | — | **1,981** | not estimated |
| **Slice** | — | **674** | not estimated — and see below |
| BRAM tile | 0 | **0** | exact |
| CARRY4 | — | 226 | |
| WNS at 5 ns | — | **−0.947** | does NOT close; see below |

**The DSP figure is the one that mattered and it is exact.** It held at 12
across fifteen place-and-route runs and three netlists. It confirms the
assumption underneath it: `diff` is 18 bits and `inv_dir` 25, so one multiply
maps to one DSP48E1 with no fabric cascade. That assignment is forced — putting
`inv_dir` on the 18-bit port instead leaves it ~12 fractional bits and a t
error coarser than the coordinate grid — and it is what caps the coordinate
width at 15 bits. See `bvh/quant.hpp` and `sim/results/bvh_quant.csv`.

**The widths are measured too, not chosen.** `sim/bvh_quant_study.py` swept
them over real Sponza primary and bounce rays against a double-precision
reference: zero false misses on both scenes and both ray classes, at a cost of
6.3% more cycles per ray from the conservative rounding. Going to 18-bit
coordinates would buy 1.4% of cycles and cost the one-DSP-per-multiply
property. It is not worth it.

**Three things this changes.**

1. **The LUT column is optimistic, not pessimistic.** The recorded 5x-pessimistic
   case did not repeat. If the other four rows are wrong in the same direction
   and by the same factor, a unit is ~7,950 LUT rather than ~6,200.

2. **Slices are the axis to watch, exactly as §1 warned.** At this block's own
   measured density (1,927 LUT in 674 slices, 2.86 LUT/slice) an extrapolated
   ~7,950-LUT unit is ~2,800 slices, and three of them want ~8,300 of the
   **7,331 free**. At the Lane's looser density (2.04 LUT/slice) it is worse.
   **This is an extrapolation from one of five rows and should not be quoted as
   a measurement** — but it is the first evidence on the question, and it says
   three units do not obviously fit. The decisive number is Möller-Trumbore,
   which is 20 of the 38 DSP and the largest unmeasured row.

3. **It does not close at 200 MHz.** −0.947 ns at 5 ns is about 168 MHz out of
   context, and in context this project has repeatedly measured worse — the
   same RTL elsewhere read −0.097 OOC and −2.083 in context. §3 and
   `BVH_CACHE_STUDY.md` §4 compute Mray/s at 200 MHz; that is now known to be
   optimistic for at least one block of the unit. See §3's note.

**What an OOC number is.** It sizes the block. It does not say the block
closes, and no figure in this section should be quoted as if it did.

Two structural results worth carrying into the rest of the unit:

- **Fold per-ray constants into the DSP post-adder.** The rounding constant and
  the per-axis EPS are ray constants, so `P = A*B + C` applies both for free.
  Written the obvious way they were a 29-bit fabric carry chain hanging off a
  DSP output, and that was the critical path at −1.198 ns. The fold is
  arithmetically exact and took WNS to −0.947. Note this is the OPPOSITE of
  issue #36's finding, where moving a negate into the post-adder cost 1.5 ns:
  the C path is not free, and it wins here only because what it removes is a
  carry chain.
- **Do not "rebalance" the min/max reduction into a tree.** Three-deep
  accumulator chains look like the obvious target and the tree measured
  **worse** — WNS −0.947 → −1.086, TNS −80 → −144. Vivado restructures the
  chain better than the explicit pairing lets it. Recorded in the CSV under
  "reduction rebalanced from a chain to a tree"; reverted.

## 3. What it would deliver — and why one Lane already oversupplies it

Throughput of a traversal unit is set by nodes visited per ray, not by clock:

```
rays/s  =  f / (nodes_per_ray * cycles_per_node)
```

At 200 MHz with a pipelined slab test (`cycles_per_node` ≈ 1 in steady state,
ignoring cache misses) and a typical 20-60 nodes per ray for a moderate scene:

> **The 200 MHz is now the doubtful term, not the nodes/ray.** §2a measures the
> slab test at −0.947 ns of slack at 5 ns out of context — about 168 MHz, and
> in-context is reliably worse on this design. Every Mray/s figure in this
> section and in `BVH_CACHE_STUDY.md` §4 scales linearly with the clock, so
> they are optimistic by at least 16% until a traversal unit closes at 200 MHz
> in context. `cycles_per_node` ≈ 1 is unaffected: the slab test is II=1 and
> the block does take both children per beat, which is the other assumption
> §4's table rests on.

> **MEASURED** ([BVH_CACHE_STUDY.md](BVH_CACHE_STUDY.md) §1). Sponza is 41.2
> node *visits* per primary ray and 57.2 per bounce ray — inside the band below.
> But the table understates the cost by omitting triangle tests (7.0 and 12.3
> per ray), and "nodes per ray" must be read as visits, not fetches: an interior
> node's two children are both fetched, so the trace shows 83.3 and 115.5. The
> real per-unit rates are **4.15 Mray/s** (primary) and **2.88** (bounce), not
> the 5.0 and 3.3 below.

| nodes/ray | rays/s (1 unit) | rays/s (3 units) |
|---:|---:|---:|
| 20 | 10.0 M | 30.0 M |
| 40 | 5.0 M | 15.0 M |
| 60 | 3.3 M | 10.0 M |

**Measured Sample supply: 200 MSample/s in the PL** (Lane verified at II=1,
`sim/test_lane_ii.py`), **166.5 MSample/s through the DMA** (measured,
`sw/c/ggx_bench.c`).

**So one Lane oversupplies one traversal unit by ~20-60x, and three units by
~7-20x.** Even at an optimistic 20 nodes/ray with three units, 30 Mray/s against
200 MSample/s is a **6.7x oversupply**. This is the load-bearing argument in
ADR-0004 and the resource numbers do not change it.

Frame-rate context: 1080p at 60 Hz, 1 sample/pixel = **124 M rays/s**. **No
configuration of this die reaches that.** At 3 units and 40 nodes/ray you get
15 Mray/s ≈ 1080p at 7 fps, or 720p at 16 fps, at 1 spp. That is the real
performance envelope and it is set by traversal, not by sampling.

## 4. The memory system is the actual design problem

> **SUPERSEDED** by [BVH_CACHE_STUDY.md](BVH_CACHE_STUDY.md) §2-§3, which
> measured all of it. Three corrections, in order of how wrong they were:
>
> 1. **Traversal is bandwidth-bound, not latency-bound.** 64 rays in flight
>    costs ~1e-5 of hit rate at 585 KB, so the latency below is hideable. What
>    binds is DDR traffic: unsorted Sponza bounce rays need 4.96 GB/s at 720p30,
>    over the part's 4.26 GB/s peak.
> 2. **Do not pin the top of the tree.** Measured at equal total BRAM, pinning
>    loses to spending everything on one cache (93.7% vs 95.2%) — an LRU cache
>    already keeps the top resident, because that is what every ray touches.
> 3. **The cache hit rate is not "the design" for primary rays.** 32 KB gets
>    98.8% on primaries. It is the design for *bounce* rays, and the lever that
>    works there is sorting rays by direction, not enlarging the cache.

DDR3 is ~4.26 GB/s and the *measured* S2MM path reaches 666 MB/s (16% of it), so
raw bandwidth is not scarce — but BVH traversal is **latency**-bound and
**random-access**, which is the opposite of the sampler's sequential streaming.

- **A node fetch that misses cache costs DDR latency**, on the order of 100+
  cycles at 200 MHz. At 40 nodes/ray, an all-miss traversal is ~4,000 cycles/ray
  = 50 Kray/s, i.e. **100x worse than the pipelined figure above**. The cache
  hit rate *is* the design.
- **130 free BRAM tiles ≈ 4.6 Mb ≈ 585 KB.** A 32-byte node gives ~18,000 nodes
  resident. The top 4 levels of a binary tree are 15 nodes; the top 10 are 1,023.
  So the top ~14 levels fit trivially and the roadmap's "top 3-4 levels" is far
  too conservative — cache more.
- **It needs its own HP port.** S2MM has HP1 to itself and MM2S has HP0. **HP2
  and HP3 are free** and the two-Lane scoping build demonstrates using them.
  Nothing in this repo has drawn a bandwidth budget for BVH traffic; that is a
  gap to close before RTL.

**The first BVH experiment should be a cache-hit-rate study on a real scene, in
software, before any RTL.** It sets nodes-per-ray, miss rate and therefore the
only performance number that matters. Everything in §2 and §3 is downstream of it.

**This was the right call.** The study cost an afternoon and no RTL, and it
changed three of the four recommendations in this section.

## 5. Recommended sequence

1. ~~**Software study first**~~ — **DONE**, 2026-08-13:
   [BVH_CACHE_STUDY.md](BVH_CACHE_STUDY.md). `bvh/`, `sim/bvh_cache_study.py`,
   `sim/results/bvh_*.csv`.
2. ~~**Synthesise one slab-test unit OOC**~~ — **DONE**, 2026-08-13: §2a,
   `hdl/axis_bvh_slab2.sv`, `sim/results/axis_bvh_slab2_ooc.csv`. 12 DSP as
   estimated, 1,927 LUT against ~1,500, 674 slices, and it does not close at
   200 MHz.
3. **Synthesise Möller-Trumbore OOC.** It is 20 of the 38 DSP and ~2,500 of the
   ~6,200 LUT — by far the largest unmeasured row, and the one that decides
   whether the slice extrapolation in §2a is real. Same flow:
   `python3 sim/ooc_sweep.py <top>`.
4. **One traversal unit in the BD**, fed directly from the Lane's stream rather
   than through DDR. Measure rays/s and re-sweep the implementation strategy —
   the winner belongs to the netlist, and this is a large netlist change. This
   is also where the 200 MHz question gets settled: §2a's −0.947 ns is out of
   context, and the in-context figure is the one the throughput tables need.
5. **Scale units** to whatever slices and BRAM allow, not to whatever DSP allows.

## 6. What this means for Lane count

**One Lane is not the constraint and will not become one.** Two Lanes would
double a supply that already exceeds demand by more than an order of magnitude,
while consuming 79 more DSPs that a second and third traversal unit want.

The measured two-Lane point (`vivado/build_bd_project_2lane.tcl`) exists so this
is a comparison of measurements rather than of estimates. Whatever it reports,
the argument above turns on traversal throughput, not on whether two Lanes fit.

**Where two Lanes WOULD make sense:** if a future design consumes Samples for
something other than BVH traversal — a second consumer, or an application that
is genuinely sample-bound rather than traversal-bound. Nothing on the current
roadmap is.

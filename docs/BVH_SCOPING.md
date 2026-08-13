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

## 2. What a traversal engine costs — ESTIMATE, flagged as such

No BVH RTL exists, so this is arithmetic from the algorithm, not measurement.
**It is the weakest part of this document and the first thing to replace.**

A conventional ray-box slab test needs, per node: 6 multiplies (or 6 multiplies
folded into the precomputed reciprocal direction), 6 subtracts, and a min/max
reduction. A binary BVH visits two children per node pop.

| block | DSP | LUT (est.) | BRAM | basis |
|---|---:|---:|---:|---|
| ray setup (1/ray reciprocal) | 4 | ~600 | 0 | one `axis_fixed_div`-class unit, folded |
| slab test, 2 boxes in parallel | 12 | ~1,500 | 0 | 12 multiplies at 32-bit, DSP-based |
| traversal FSM + stack | 0 | ~800 | 1 | short stack, 32-64 entries in LUTRAM/BRAM |
| node cache | 0 | ~300 | 16-32 | see §4 |
| Möller-Trumbore intersection | 20 | ~2,500 | 0 | 20 multiplies pipelined |
| hit/shading interface | 2 | ~500 | 1 | |
| **one traversal unit** | **~38** | **~6,200** | **~20-35** | |

**Against the free budget: ~38 of 141 DSP, ~6,200 of 41,016 LUT, ~20-35 of 130
BRAM.** So **one unit fits comfortably; three fit on DSP (114/141)**; the binding
axis becomes slices and BRAM, not DSP.

Confidence: the DSP column is fairly firm (multiply counts are structural). The
LUT column is a guess and this project has a recorded case of a LUT estimate
being **5x** pessimistic (`sim/timing_history.csv:30`, ~63 LUT per converted
constant multiply against #19's ~300). **Do not bin-pack against the LUT column
until one unit has been synthesised.**

## 3. What it would deliver — and why one Lane already oversupplies it

Throughput of a traversal unit is set by nodes visited per ray, not by clock:

```
rays/s  =  f / (nodes_per_ray * cycles_per_node)
```

At 200 MHz with a pipelined slab test (`cycles_per_node` ≈ 1 in steady state,
ignoring cache misses) and a typical 20-60 nodes per ray for a moderate scene:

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
2. **Synthesise one slab-test unit OOC** to replace the LUT estimate with a
   measurement — the estimate is the weakest number here and this project has
   been burned by a 5x-pessimistic LUT guess before. **This is now the top
   item**: with the study done, the 38-DSP figure in §2 is the last unmeasured
   number in the chain, and unit count is exactly what decides whether any
   target frame rate is reachable.
3. **One traversal unit in the BD**, fed directly from the Lane's stream rather
   than through DDR. Measure rays/s and re-sweep the implementation strategy —
   the winner belongs to the netlist, and this is a large netlist change.
4. **Scale units** to whatever slices and BRAM allow, not to whatever DSP allows.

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

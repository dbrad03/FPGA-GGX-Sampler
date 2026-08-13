# BVH node cache: what a traversal engine would actually reach

Measured, in software, before any BVH RTL exists. [BVH_SCOPING.md](BVH_SCOPING.md)
§5 asks for exactly this study and says everything in §2 and §3 is downstream of
it. Written 2026-08-13.

Vocabulary follows [CONTEXT.md](../CONTEXT.md). The Lane-count decision is
[ADR-0004](adr/0004-one-lane-and-a-bvh-engine-not-five-lanes.md).

**The headline: 720p30 is not reachable on this die.** Not because of the
sampler, and not because of the cache — because of traversal compute. One
traversal unit sustains **2.9 Mray/s** on Sponza bounce rays and **4.2 Mray/s**
on primaries. 720p30 at one bounce ray per pixel needs **ten** units; **three**
fit. What three units do reach is **848×480 at 30 fps with primary rays**, or
**512×288 at 34 fps with a bounce** — see §4a, because "not 720p30" is not the
same as "nothing renders."

Two things that were expected to be problems are not, and one that nobody
budgeted for is.

## 0. What was run, and what makes it trustworthy

| stage | what | where |
|---|---|---|
| build + trace | binned-SAH BVH, front-to-back nearest-child traversal, 720p | `bvh/trace.cpp` |
| replay | trace through an LRU node cache, config swept | `bvh/replay.cpp` |
| drive + derive | sweeps, self-checks, the three CSVs | `sim/bvh_cache_study.py` |

Reproduce with `make -C bvh verify traces && python3 sim/bvh_cache_study.py`.
Results: `sim/results/bvh_nodes_per_ray.csv`, `bvh_cache_hits.csv`,
`bvh_throughput.csv` (all tracked). Scenes and the ~3 GB of traces are not.

**The correctness gate.** `make -C bvh verify` traces rays through both the BVH
and a brute-force loop over every triangle and compares the hit distance. 10,000
rays on bunny and 2,000 on Sponza, **zero distance mismatches**; Sponza reports
2 coincident-primitive ties, which is geometry, not traversal. Nothing below is
worth reading without this, because a wrong BVH still produces a plausible
nodes-per-ray and a plausible hit rate.

**The cache model's self-checks**, run by the script on every sweep: an
unbounded cache must miss exactly the compulsory count (it does, to the access);
no configuration may miss fewer times than compulsory; a fully-associative LRU's
hit rate must not fall as capacity grows; and the four sweeps overlap on a
shared baseline configuration, which must agree.

**Where a real bug was caught.** The first Sponza interior camera put the eye 5%
into the bounding box, which is *inside the outer wall*. The run looked entirely
normal — 921,600 rays, 38.3 nodes/ray, a full-size trace — and was measuring a
few square metres of stone. The only tell was that it reached 1,813 of 163,333
nodes. `bvh/trace` now prints "reached N of M nodes" for every batch, and the
interior eye sits at 30%.

Scenes: **Sponza** (262,267 tri, 163,333 nodes, 5,104 KB of tree) and **Stanford
bunny** (69,451 tri, 43,463 nodes, 1,358 KB). Bunny is the optimistic bracket,
Sponza the realistic one. Neither is an open-world scene; see §6.

## 1. Nodes per ray — and a units error worth fixing

`sim/results/bvh_nodes_per_ray.csv`, leaf size 4:

| scene | ray type | node fetches/ray | p95 | tri tests/ray | tree reached |
|---|---|---:|---:|---:|---:|
| sponza | primary | 83.3 | 129 | 7.0 | 34.4% |
| sponza | bounce α=0.10 | 117.1 | 169 | 12.4 | 76.6% |
| sponza | bounce α=0.35 | 115.5 | 167 | 12.3 | 78.3% |
| sponza | bounce α=0.80 | 113.4 | 165 | 12.4 | 77.3% |
| bunny | primary | 9.6 | 45 | 1.0 | 51.7% |
| bunny | bounce α=0.35 | 46.9 | 85 | 7.2 | 55.3% |

**These are node *fetches*, not node *visits*, and the difference is a factor of
two.** An interior node's two children are both fetched and slab-tested, so
`fetches = 1 + 2 × interior_visits`. §3's "20-60 nodes per ray for a moderate
scene" is in visits; Sponza's 83.3 fetches is **41.2 visits**, which lands
squarely inside that band. §3's estimate was right.

This matters for cycles because §2 budgets a slab test that does **"2 boxes in
parallel"** (12 multiplies, 12 DSP). One interior visit is therefore one cycle,
not two. Charging a cycle per fetch — the naive reading of the trace — halves
every throughput number below and makes ADR-0004's estimate look badly wrong
when it is very nearly right.

**Bounce rays cost ~40% more nodes than primaries and spread over more than
twice as much of the tree** (78% vs 34%). That is the incoherence signature, and
it shows up before the cache is modelled at all.

**Roughness barely matters.** α from 0.1 to 0.8 moves nodes/ray by under 4%. The
GGX lobe's width is not what makes bounce rays expensive; *being a bounce ray*
is. Do not expect a roughness-aware scheduler to buy anything.

## 2. The cache: 585 KB against a 5,104 KB tree

All 130 free BRAM tiles are 585 KB. Sponza's BVH is **8.7× that**, so the tree
cannot be resident and the question is only how well 585 KB is spent.
`sim/results/bvh_cache_hits.csv`, 4-way, 32 B lines, 16 rays in flight, image
order:

| cache | sponza primary | sponza bounce α=0.35 |
|---:|---:|---:|
| 32 KB | 98.77% | 81.17% |
| 64 KB | 99.16% | 85.26% |
| 128 KB | 99.73% | 88.37% |
| 256 KB | 99.90% | 91.16% |
| **585 KB** | **99.93%** | **95.15%** |

**Primary rays do not need a cache.** 32 KB — 7 of the 130 free tiles — already
gets 98.8%, and the whole budget buys 99.93%. §4's fear that "the cache hit rate
*is* the design" is simply not true for coherent rays.

**Bounce rays are a different problem.** At 585 KB they still miss 4.85% of
accesses, which is **36.5× the compulsory-miss floor**. That factor is the
capacity shortfall stated honestly: almost all of it is re-fetching nodes the
cache had and evicted, not cold misses.

## 3. Three levers, measured

### Ray sorting is the one that works

585 KB, 4-way, 32 B lines. `order` is the admission order of rays:

| scene / ray type | image order | Morton | direction octant |
|---|---:|---:|---:|
| sponza primary | 99.93% | 99.92% | 99.93% |
| sponza bounce α=0.35 | 95.15% | 97.10% | **98.59%** |
| bunny bounce α=0.35 | 99.57% | 99.55% | 98.99% |

Sorting bounce rays by direction octant cuts Sponza's miss rate from 4.85% to
1.41% — **3.4× less DDR traffic**, and it takes misses from 36.5× the compulsory
floor to 10.6×. A 3-bit sort. A finer one would do better; that this crude a
sort works at all is the result.

It does nothing for primaries, which are already coherent, and it **hurts** on
bunny, where 585 KB already holds the working set and reordering can only break
the locality that was there. **Ray sorting is a fix for incoherence, not a
general-purpose optimisation** — apply it to bounce rays only.

### Rays in flight are nearly free

Round-robin interleaving of N rays through one cache, Sponza bounce α=0.35:

| rays in flight | 32 KB cache | 585 KB cache |
|---:|---:|---:|
| 1 | 81.24% | 95.1473% |
| 16 | 81.13% | 95.1475% |
| 64 | 80.99% | 95.1486% |
| 256 | 79.99% | — |

**At 585 KB, going from 1 to 64 rays in flight costs about 1e-5 of hit rate.**
This is the useful surprise. It means a traversal unit can hold enough rays
resident to hide a 100-plus-cycle DDR latency *without* paying for it in cache
performance — so the design is bandwidth-limited, not latency-limited, and §4's
unmeasured "100+ cycles" penalty does not carry the verdict. Only at 32 KB, where
64 rays' working sets genuinely collide, does it start to cost anything.

### Pinning the top of the tree does not pay

§4 argues the roadmap's "top 3-4 levels" is far too conservative and the top ~14
levels should be resident. Levels 0-13 of Sponza's SAH tree are 9,344 nodes =
292 KB, so they do fit. But pinning them is the wrong use of the BRAM.
**Compared at equal total BRAM**, not at equal cache size:

| configuration | total BRAM | sponza bounce hit rate |
|---|---:|---:|
| 256 KB cache + 292 KB pinned (K=14) | 548 KB | 93.69% |
| 256 KB cache + 91 KB pinned (K=12) | 347 KB | 92.32% |
| 64 KB cache + 292 KB pinned (K=14) | 356 KB | 91.05% |
| **585 KB cache, nothing pinned** | **585 KB** | **95.15%** |

**An LRU cache already keeps the top of the tree resident, because the top of
the tree is what every ray touches.** Pinning it explicitly just removes that
capacity from the replacement policy's control and does strictly worse. §4's
instinct — spend more BRAM on the tree's top — is right; its mechanism is not.
**Spend all 130 tiles on one cache.**

### Longer lines improve the hit rate and must still be rejected

Sibling children are adjacent in the node array, so a wider line prefetches the
sibling. It works — and it is a trap. Sponza bounce α=0.35 at 585 KB, 4-way,
image order:

| line | hit rate | misses/ray | bytes/ray | DDR at 720p30 |
|---:|---:|---:|---:|---:|
| **32 B** (one node) | 95.15% | 5.60 | **179 B** | **4.96 GB/s** |
| 64 B | 95.82% | 4.82 | 309 B | 8.53 GB/s |
| 128 B | 97.08% | 3.38 | 432 B | 11.95 GB/s |

The hit rate rises and the traffic rises faster, because each remaining miss
drags 4× the bytes. **128 B lines need 2.4× the bandwidth of 32 B lines** and
put the design three times over the DDR3 peak. Hit rate is the wrong figure of
merit once bandwidth is the binding constraint; bytes per ray is the right one.
**Keep 32 B lines — one node per line.**

## 4. What it delivers, and what binds

`sim/results/bvh_throughput.csv`. Per unit at 200 MHz, cycles = interior visits
+ triangle tests, both at II=1 per §2's budget:

> **The 200 MHz is now the weakest term in this table.** The slab test has since
> been built and measured ([BVH_SCOPING.md](BVH_SCOPING.md) §2a,
> `hdl/axis_bvh_slab2.sv`): out of context at 5 ns it has **−0.947 ns** of
> slack, about 168 MHz, and in context this design has repeatedly measured
> worse. Every Mray/s below scales linearly with the clock, so read them as
> **at least 16% optimistic** until a unit closes at 200 MHz in context. The
> unit counts in the last column move the same way — 720p30 on bounce rays
> needs 12 units at 168 MHz, not 10.
>
> What the measurement did NOT overturn: the block is II=1 and does take both
> children per beat, so `cycles/ray = interior_visits + tri_tests` stands, and
> the visits-not-fetches correction below stands with it. The conservative
> fixed-point rounding adds a measured **6.3%** to cycles/ray on Sponza bounce
> rays (`sim/results/bvh_quant.csv`), which is inside the same table's noise
> but is a real derate and is not included in the figures below.

| scene / ray type | cycles/ray | **Mray/s per unit** | units for 720p30 |
|---|---:|---:|---:|
| sponza primary | 48.2 | **4.15** | 7 |
| sponza bounce α=0.35 | 69.6 | **2.88** | **10** |
| bunny primary | 5.3 | 38.02 | 1 |
| bunny bounce α=0.35 | 30.2 | 6.63 | 5 |

**ADR-0004's ~5 Mray/s per unit was right.** Measured 4.15 for primaries, 2.88
for bounce rays. The one number the ADR flagged as able to overturn its own
conclusion has been measured and does not overturn it — it is off by 1.2× on
primaries and 1.7× on bounce rays, not the order of magnitude that would have
been required.

**Three units fit** (38 DSP each against 141 free — and that 38 is still §2's
estimate, not a measurement). Three units deliver:

> **Partly measured now, and it went the wrong way.** The slab test is 12 DSP
> exactly as estimated, so the DSP arithmetic here is intact. But it is 1,927
> LUT against ~1,500 estimated, and 674 slices — a figure §2 never costed at
> all. Extrapolating that one row across the unit puts three units at roughly
> 8,300 of the 7,331 free slices. That is an extrapolation from one of five
> rows and not a result, but "three units fit" now rests on the slice budget
> rather than the DSP budget, and the slice budget is not obviously large
> enough. See [BVH_SCOPING.md](BVH_SCOPING.md) §2a.

| workload | 3 units | 720p | 848×480 | 640×360 |
|---|---:|---:|---:|---:|
| 1 bounce ray/px | 8.6 Mray/s | 9.4 fps | 21 fps | 37 fps |
| 1 primary/px | 12.4 Mray/s | 13.5 fps | 30 fps | 54 fps |
| 1 primary + 1 bounce/px | 5.1 Mpx/s | 5.5 fps | 12.5 fps | 22 fps |

**720p30 needs 10 units and 3 fit. It is not reachable, and no cache
configuration changes that** — the gap is compute, and even a perfect cache
leaves it at 10 units.

### The bandwidth finding

Bandwidth is a *system* ceiling shared by every unit, not a per-unit rate. At the
720p30 target of 27.6 Mray/s, Sponza bounce rays need:

| admission order | DDR traffic at 720p30 | against 4.26 GB/s peak |
|---|---:|---|
| image order | **4.96 GB/s** | **exceeds it** |
| direction octant | **1.44 GB/s** | fits |

So even if the compute existed, **unsorted bounce rays would be blocked by DDR
before reaching 720p30, and sorting alone fixes that.** This is the constraint
§4 called a gap — "nothing in this repo has drawn a bandwidth budget for BVH
traffic" — and it is now partly drawn. Two caveats, the second serious:

- 4.26 GB/s is the part's peak, while the measured S2MM path in this repo
  reached 666 MB/s. The BVH read port would be a new master on HP2/HP3 that
  nothing has exercised, so treat the peak as generous.
- **These figures are node traffic only. Triangle fetches are not modelled and
  are the larger term.** At 12.34 triangle tests per bounce ray and 36 bytes per
  triangle, uncached triangle traffic is **12.3 GB/s at 720p30** — 8.5× the
  sorted node traffic and 3× the DDR peak. It is not a real 12.3 GB/s, because
  triangles are leaf-adjacent and a triangle cache would hit most of the time
  (at 95% it falls to 0.6 GB/s). But nothing here measured that hit rate, so
  **the bandwidth verdict above is incomplete and optimistic.** The compute
  verdict in §4 does not depend on it.

## 4a. What could actually be rendered

720p30 is out, but "no real-time rendering" is the wrong conclusion. From the
same measured rates, with the three units that fit today:

| what | rate | reachable frame |
|---|---:|---|
| **primary rays only** — direct visibility, GGX-shaded | 12.4 Mray/s | **848×480 at 30 fps**, 720p at 13.5 |
| **primary + 1 GGX bounce** | 5.1 Mpx/s | **512×288 at 34 fps**, 640×360 at 22 |
| ~~primary + 1 bounce, **4 units** (sampler folded)~~ | ~~6.8 Mpx/s~~ | ~~640×360 at 30 fps~~ — **retracted, see §5.5** |
| **progressive accumulation**, static camera | 8.6 Mray/s | 720p, 256 spp in ~27 s |

Three of these are real demos:

1. **848×480 at 30 fps, primary rays only.** Genuine real-time ray-traced direct
   visibility with hardware GGX shading — and it is the configuration where the
   Lane is doing the most visible work per ray. The most honest headline the
   die supports.
2. ~~**640×360 at 30 fps with one bounce**, if the sampler is folded to free the
   DSPs for a fourth unit.~~ **Retracted — see §5.5.** A fourth unit from a
   folded sampler rests on a DSP saving that was never measured and whose cited
   precedent freed nothing. The two demos either side of this one stand; this
   one does not.
3. **A converged still.** Static camera, accumulate 256 samples per pixel at
   720p in under 30 seconds. This is the demo that shows the sampler off, since
   convergence quality is exactly what Sobol+Owen buys over an LFSR — and
   `sim/qmc_convergence.py` already measured that advantage.

**What does not exist yet for any of them:** shading beyond the half-vector,
a framebuffer, triangle streaming, and any display path. There is **no HDMI or
VDMA anywhere in this repo** — the design is DMA-to-DDR. The cheap route is to
render into a DDR framebuffer and ship frames to the host over the S2MM path
that already works, displaying on the PC or in a PYNQ notebook. That is
existing infrastructure; a real video-out pipeline is not.

## 5. What to do

1. **Spend all 130 BRAM tiles on one node cache, with 32-byte lines.** Do not
   pin the top of the tree — measured, it loses at equal BRAM — and do not widen
   the line, which raises the hit rate and the bandwidth bill at the same time
   (§3).
2. **Sort bounce rays by direction before traversal.** 3 bits of sort takes
   Sponza from bandwidth-infeasible to bandwidth-feasible at the target, and it
   is the only lever here with a large effect. Do not sort primaries.
3. **Give each unit many rays in flight** — 64 costs ~1e-5 of hit rate and hides
   the DDR latency that §4 feared.
4. **Replace §2's 38-DSP estimate with a synthesis of one slab-test unit.** It
   is now the last unmeasured number in the chain, and unit count is what the
   verdict turns on. §5 step 2 already asks for this; it is now the top item.
5. ~~**Fold the sampler.**~~ **RETRACTED 2026-08-13 — the arithmetic behind this
   was wrong, and it is left here rather than deleted because it was quoted in
   the deck and the handoff.**

   It read: "One Lane is 79 DSP for II=1, and three units consume ~8.6 Mray/s of
   Samples against 200 MSample/s — a 23× oversupply. Folding it the way the
   inverse sqrt was folded (~79 → ~20 DSP) frees ~59 DSP, roughly 1.5 more
   traversal units." **The oversupply is real. The ~59 DSP is not**, for three
   reasons:

   - **The cited precedent freed no DSPs at all.** The inverse-sqrt fold went
     85 → 85 DSP. It traded flip-flops and congestion — LUT 14,899 → 11,992,
     FF 32,680 → 25,925, `u_basis` from six clock regions to two — on a block
     that was already DSP-free by construction. The engine is named
     `axis_fixed_inv_sqrt_nodsp`. Folding it could not have freed a DSP.
   - **The only real DSP-reduction experiment cost 2.4 ns of WNS.**
     `use_dsp = "no"` on `axis_nested_uniform_scramble` (`sim/timing_history.csv`
     row `4933c24`) freed 24 DSPs and took WNS −0.105 → −2.526, TNS −0.441 →
     −1553, failing endpoints 8 → 3,732. Reverted. Its own RTL comment records
     why — a DSP48E1 had been supplying AREG/MREG/PREG for free — and says a
     fair retry must pipeline `cmul_pp` first, so it settles nothing either way.
   - **DSPs are not the binding resource.** §2a of `BVH_SCOPING.md` measures the
     slab test at 12 DSP as estimated but **1,927 LUT against ~1,500**, and puts
     slices, not DSPs, on the critical axis. Moving multiplies out of DSPs into
     fabric trades the non-binding resource for the binding one.

   Where the 79 actually are (`sim/census.out`, sums to 79 exactly): **48 (61%)
   in the QMC front end** — hash and scramble constant multiplies, per-Sample —
   15 in the per-Burst basis, 11 in reproject, 5 in projected area. A genuine
   saving would have to time-multiplex the per-Sample multiplies, which is a
   different and unmeasured change.

   **Any figure for a fourth traversal unit from a folded sampler is unfounded
   until someone synthesises it.**
6. **Re-target the frame.** 640×360 at 30 fps with a primary and a bounce ray
   per pixel is reachable with the units that fit today (22 fps at 3 units, 30
   at 4). 720p30 needs a larger part.

**ADR-0004 stands, and is reinforced.** One Lane oversupplies traversal by 23×
even at three units. Nothing here argues for a second Lane; the sampler is the
part that is already solved, and the Lane's DSPs are now the most attractive
place to find a fourth traversal unit.

## 6. What this study does not cover

- **Both scenes are closed interiors or a single compact object.** An open-world
  or MMO-style scene — large, sparse, with distant geometry — is neither, and is
  the case where node counts and cache behaviour could differ most. The loader
  takes any `.obj`; adding one is a re-run, not a rewrite. Treat the two scenes
  here as a bracket, not a sample.
- **One bounce, no shadow rays.** A real renderer's mix includes shadow rays,
  which are cheap (any-hit, early out) and would raise the average.
- **Triangle traffic is not modelled at all** — only node traffic. It is the
  bigger term (§4), and a triangle-cache hit rate is the obvious next
  trace-driven study. `bvh/trace` already records triangle tests per ray; it
  would need to emit primitive indices alongside node indices, which is a small
  change to the same trace format.
- **DDR latency and the BVH read port are unmeasured.** §3 of this document
  argues latency is hideable, which is what makes that acceptable — but the
  bandwidth figure rests on a peak, not a measurement.
- **The 38-DSP traversal unit is still an estimate.** Unit count decides the
  verdict, and unit count rests on it.
- **Nothing here is RTL.** Every cycle count assumes §2's budgeted II=1 slab
  test and Möller-Trumbore, and assumes slab tests and triangle tests do not
  overlap. If they overlap, cycles/ray is `max(...)` rather than the sum used
  here and the rates improve by up to 20%.

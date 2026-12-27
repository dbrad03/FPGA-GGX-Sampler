# Handoff — BVH work, branch `milestone-followup`

Snapshot for restarting with fresh context, 2026-08-13. The stale
`docs/archive/handoff.md` describes the `refactor-dsp-quantize` branch and is not this.

## Where things stand

**The BVH cache study is done.** `docs/BVH_CACHE_STUDY.md` is the result and is
the first thing to read — it supersedes `BVH_SCOPING.md` §3 and §4, which now
carry pointers to it. Everything below is a summary of that document; when they
disagree, the document and the CSVs win.

Nothing is pushed. The RTL repo is ~166 commits ahead of origin on
`milestone-followup`. The cache study is committed (`3c32e29`); the slab-test
work on top of it — `hdl/axis_bvh_slab2.sv`, `bvh/quant.{hpp,cpp}`,
`bvh/rays.hpp`, `sim/{slab_model,bvh_quant_study,ooc_sweep,test_bvh_slab2}.py`,
`sim/ooc_module.tcl`, `sim/results/{bvh_quant,axis_bvh_slab2_ooc}.csv` and the
doc edits — is working-tree only.

## The verdict, in one paragraph

720p30 is **not** reachable, and the binding constraint is traversal compute —
not the sampler, not the cache. One traversal unit sustains **2.88 Mray/s** on
Sponza bounce rays and **4.15 Mray/s** on primaries; 720p30 at one bounce ray
per pixel needs **10 units** and **3 fit**. ADR-0004's ~5 Mray/s estimate — the
one number it flagged as able to overturn its own conclusion — was right to
within 1.2×/1.7×, so **ADR-0004 stands and is reinforced**: one Lane oversupplies
three traversal units by 23×.

**But real-time rendering is not out.** With the three units that fit:
848×480 at 30 fps with primary rays only, or 512×288 at 34 fps with one GGX
bounce. (A fourth line here — "640×360 at 30 fps if the sampler is folded to
free DSPs for a fourth unit" — was **retracted 2026-08-13**; the DSP saving was
never measured and its cited precedent freed none. See `BVH_CACHE_STUDY.md`
§5.5.) Or a converged 720p still at 256 spp in ~27 s, which is the
demo that actually shows the Sobol+Owen front end off. See `BVH_CACHE_STUDY.md`
§4a. **None of these have a display path — there is no HDMI or VDMA anywhere in
this repo.** Render to a DDR framebuffer and ship frames to the host over the
S2MM path that already works.

## Numbers not to re-derive

All from `sim/results/bvh_{nodes_per_ray,cache_hits,throughput}.csv`.

- **Nodes per ray, Sponza:** 83.3 fetches (41.2 visits) + 7.0 triangle tests for
  primaries; 115.5 fetches (57.2 visits) + 12.3 tri tests for bounce.
- **Fetches are not visits.** Both children of an interior node are fetched and
  slab-tested, so `fetches = 1 + 2 × visits`. §2 budgets a 2-box-parallel slab
  test, so **cycles track visits**: `cycles/ray = interior_visits + tri_tests`.
  Charging a cycle per fetch halves every rate and is the mistake that makes
  ADR-0004's estimate look wrong when it is right.
- **Cache, 585 KB (all 130 free tiles), 4-way, 32 B lines:** primaries 99.93%,
  bounce 95.15%. Sponza's whole BVH is 5,104 KB, 8.7× the budget.
- **Primaries barely need a cache** — 32 KB (7 tiles) already gets 98.8%.
- **Ray sorting is the lever.** A 3-bit direction-octant sort takes bounce rays
  from 95.15% to 98.59%, cutting node traffic at 720p30 from 4.96 GB/s (over the
  4.26 GB/s DDR peak) to 1.44 GB/s. Does nothing for primaries; *hurts* on bunny.
- **Rays in flight are nearly free** — 1 → 64 costs ~1e-5 of hit rate at 585 KB.
  So latency is hideable and the design is bandwidth-bound, not latency-bound.
  §4's unmeasured "100+ cycles" does not carry the verdict.
- **Do not pin the top of the tree.** At equal total BRAM, pinning loses to one
  big cache: 93.7% vs 95.2%. LRU already keeps the top resident.
- **Do not widen the cache line.** 128 B raises the hit rate to 97.1% and raises
  bandwidth to 11.95 GB/s. Hit rate is the wrong figure of merit once bandwidth
  binds; bytes per ray is the right one. Keep 32 B, one node per line.
- **Roughness barely matters** — α from 0.1 to 0.8 moves nodes/ray under 4%.
  A roughness-aware scheduler would buy nothing.

## The known gap in the study

**Triangle traffic is not modelled — only node traffic — and it is the bigger
term.** 12.34 triangle tests per bounce ray at 36 B/triangle is 12.3 GB/s at
720p30, 8.5× the sorted node traffic and 3× the DDR peak. Triangles are
leaf-adjacent so a triangle cache would hit most of the time (95% → 0.6 GB/s),
but nothing measured that. **The bandwidth verdict is therefore incomplete and
optimistic. The compute verdict does not depend on it.**

Closing it is a small change: `bvh/trace` already counts triangle tests per ray
and would need to emit primitive indices into the same trace format;
`bvh/replay` would then sweep a triangle cache exactly as it sweeps the node
cache.

## DONE: OOC synthesis of one slab-test unit

**Built and measured, 2026-08-13.** `hdl/axis_bvh_slab2.sv`, out of context on
`xc7z020clg400-1` at 5 ns, best of a five-directive sweep. Full table in
`BVH_SCOPING.md` §2a; every run in `sim/results/axis_bvh_slab2_ooc.csv`.

| | §2 estimate | measured |
|---|---:|---:|
| DSP48E1 | 12 | **12** |
| Slice LUT | ~1,500 | **1,927** |
| Slice Register | — | 1,981 |
| Slice | — | **674** |
| BRAM | 0 | 0 |
| WNS at 5 ns | — | **−0.947** |

**The DSP column was exactly right** — 12, across fifteen P&R runs and three
netlists — and with it the one-multiply-one-DSP48E1 assumption it rests on.
Three things changed:

1. **The LUT estimate was 28% optimistic, not pessimistic.** The recorded
   5×-pessimistic case did not repeat.
2. **Slices are the tight axis**, as §1 always warned. Extrapolated across a
   whole unit, three units want ~8,300 of the 7,331 free. Extrapolation from
   one of five rows — but it is the first evidence, and it is unfavourable.
3. **It does not close at 200 MHz** (−0.947 OOC ≈ 168 MHz, and in-context is
   worse). Every Mray/s figure in the study scales with the clock.

The fixed-point format is itself measured, not chosen: `sim/bvh_quant_study.py`
swept it on real Sponza rays for **zero false misses** at a cost of **6.3% more
cycles/ray**. `sim/results/bvh_quant.csv`.

### The renderer, and what it showed

`bvh/render.cpp` renders a scene twice — once in double precision, once with
the arithmetic `hdl/axis_bvh_slab2.sv` implements — from the same sampler with
the same seeds in the same order, so a difference between the two images is
caused by the traversal arithmetic and nothing else.

    make -C bvh renders        # both scenes, both modes, into bvh/out/ as PPM

**Sponza came out BIT-IDENTICAL.** 720×405, 800 spp, 291,600 primary hits in
each, mean and worst per-pixel difference both exactly 0.000000, zero pixels
lost. That is stronger than "close enough" and it is not luck — it is what the
design guarantees:

> The slab test only decides WHICH nodes get visited. The hit itself is resolved
> by the triangle test, which is untouched. Because the quantized traversal is
> conservative it visits a superset of the reference's nodes, so it always
> reaches the same nearest triangle. The fixed-point format therefore cannot
> change the image at all; it can only cost extra work — the measured ×1.027
> node fetches and ×1.26 triangle tests.

The bunny run adds `--oct32`, which puts every bounce direction through the
Lane's actual output format. That DOES change the image, and by about what the
field width predicts: mean |difference| 3e-6, worst 0.0034, still zero pixels
lost. The two effects are cleanly separated — traversal arithmetic changes
nothing, sample precision changes a little.

Two things the renderer caught that the CSVs did not:

- **`QuantFormat`'s C++ default was stale**, still `invd_int = 6` from before
  the sweep chose 9. `sim/bvh_quant_study.py` always passes it explicitly so no
  study number was ever wrong, but the renderer picked the default up and
  reported 7× the triangle tests. An unmeasured default is invisible until
  something uses it.
- **Sponza's interior is expensive for a reason worth knowing.** Light enters
  only through the open roof and the material is specular, so the estimator
  collects light only when a path escapes — a near-binary event. Depth 0
  renders black; 100 spp at depth 8 and α=0.95 was still grainy. Next-event
  estimation on the sun is in there and helps, but the sun is occluded across
  most of the atrium, so the sky still has to be found by escape. The bunny, an
  open scene, is clean at 100 spp. If a future interior render needs to be
  cheap, the fix is MIS over the environment, not more bounces.

Simplifications, none of which touch traversal: one GGX lobe for the whole
scene (an OBJ has no materials), geometric normals (`bvh/obj.hpp` does not read
`vn`, so curved surfaces are faceted), and a sky-plus-sun for light (an OBJ has
no emitters).

### The viewer

`bvh/viewer.cpp` is the renderer made interactive: `make -C bvh viewer` (needs
SDL2, and is a SEPARATE target so plain `make` keeps bvh/'s zero-dependency
property), then

    bvh/viewer --scene bvh/assets/sponza.obj --camera interior

WASD + mouse to fly, **H toggles the traversal between double precision and the
FPGA's fixed-point arithmetic mid-flight**, P switches preview to progressive
path tracing, F saves a frame. Stats are in the window title -- no font
dependency.

Measured: **11 fps at 640x360** in preview mode, and the H key moves the counter
from 267.3 to 273.7 node fetches per ray (x1.024, against the x1.027 the study
measured) while the picture does not change at all. That is the whole BVH result
in a form you can hammer a key at.

`--frames N --save PATH` runs the loop headlessly under
`SDL_VIDEODRIVER=dummy`, which is how the viewer is checked without a window;
its path-traced accumulation reproduces `bvh/render`'s image exactly at the same
pose, which is what verifies the fly camera against the framed one.

**`trace_one()` is deliberately the only place that knows how a ray gets
traversed.** An FPGA backend -- ship the camera to the PL, let the traversal
units render into DDR, pull the frame back over the S2MM path that already works
-- lands there without touching the camera, accumulation, input or HUD. Per
`BVH_CACHE_STUDY.md` §4a, 848x480p30 primary-only is reachable on the three
units that fit, which is this viewer's preview mode at roughly this resolution.
What stands in the way is not the traversal budget, it is that ray setup, the
FSM and stack, the node cache and Moller-Trumbore are all still unbuilt, and
there is no display path in the repo at all.

### Next task: Möller-Trumbore, same treatment

It is 20 of the 38 DSP and ~2,500 of the ~6,200 LUT — the largest unmeasured
row, and the one that decides whether the slice extrapolation above is real.

The machinery now exists and is generic:

```
python3 sim/ooc_sweep.py <top>        # 5 directives, ~10 min, writes the CSV
vivado -mode batch -source sim/ooc_module.tcl -tclargs <top>   # one run
```

Add the toplevel to `sim/sources.py` and run `python sim/sources.py --emit-tcl`
first, or the Tcl will tell you to.

### Two lessons from building this one

- **A green cocotb run proved almost nothing until it was checked.** Deleting
  the drift term and deleting half the directed rounding both SURVIVED a full
  pass, because random boxes never land in the one-ULP window where those terms
  decide anything. `sim/test_bvh_slab2.py` now bisects for the hit/miss
  boundary and brackets it, and all 7 deliberate mutations are caught. Do the
  same for the next block: write the test, then break the RTL on purpose and
  confirm it goes red.
- **"Nearly parallel" is not "parallel".** Treating an axis past the inv_dir
  clamp as exactly parallel is not conservative and silently cost 1.1% of
  Sponza's primaries a farther surface. The tell was that the rate did not move
  with either the coordinate width or EPS — which is what identified it as
  structural rather than a precision shortfall.

Standing lessons that still apply:

- **The OOC harness is not a proxy for closure.** Same RTL measured −0.097 ns
  out-of-context and −2.083 ns in-context. An OOC number sizes the block; it
  does not tell you it closes.
- **Sweep implementation strategy before and after** — a fixed-strategy delta
  carried a ±0.14 ns artefact, and the winner belongs to the netlist. The slab
  test's own spread was 0.14 ns across comparable directives.
- **WNS is the bar**, not TNS or endpoint count, and no more DSPs above 79. The
  reduction-tree experiment here improved nothing and cost 0.139 ns of WNS; it
  was reverted and the row kept.
- **Never edit tracked sources while a build runs.**
- P&R is deterministic; checkpoint `routed.dcp` and reopen it for follow-up
  queries. `sim/ooc_module.tcl` writes one per run.

## Reproducing the study

```
make -C bvh verify     # BVH vs brute force -- gate, must pass first
make -C bvh traces     # ~3 GB into bvh/out/, gitignored, ~10 s
python3 sim/bvh_cache_study.py            # ~3 min, writes the three CSVs
python3 sim/bvh_cache_study.py --reuse-sweep   # skip the replay, re-derive only
```

The slab test on top of it:

```
make -C bvh                       # builds bvh/quant alongside trace and replay
python3 sim/bvh_quant_study.py    # ~40 s; width sweep + the RTL test vectors
python3 sim/slab_model.py --check # Python oracle == C++ twin, bit-exact
python3 sim/test_bvh_slab2.py     # cocotb; 12,488 beats, must print PASS
python3 sim/ooc_sweep.py axis_bvh_slab2   # ~10 min, 5 directives
make -C bvh renders               # reference vs hardware images, ~12 min
```

`sim/bvh_quant_study.py` must run before `sim/test_bvh_slab2.py` on a fresh
clone: the vector file lives in gitignored `bvh/out/` and the test fails
loudly rather than skipping when it is missing.

Uses the repo `.venv` (numpy 2.5.1, no scipy). `bvh/fetch_scenes.sh` pulls
Sponza and the Stanford bunny with tracked checksums into gitignored
`bvh/assets/`.

**Two traps this study already fell into, both now guarded:**

1. A camera placed inside solid geometry produces a completely plausible run —
   right ray count, right-looking nodes/ray, full-size trace — that measures a
   few square metres of wall. The only tell was reaching 1,813 of 163,333 nodes.
   `bvh/trace` now prints "reached N of M nodes" every batch. If a new scene
   reports a 100% primary hit rate and a small reached-fraction, that is why.
2. `--reuse-sweep` originally re-read `miss_rate` from the CSV's 6-decimal
   column, which moved derived bandwidth figures in the 4th significant figure
   and looked like nondeterminism in the replay. It now recomputes rates from
   the integer counts and reproduces a fresh run byte-for-byte.

## Deviation from the approved plan, for the record

The plan called for the cache model in Python. The LRU inner loop is C++
(`bvh/replay.cpp`); `sim/bvh_cache_study.py` drives it and owns the CSVs,
following the `sim/qmc_convergence.py` pattern. Reason: a Python loop over
Sponza's 105 M accesses would have forced subsampling to ~2 M rays, and dropping
rays changes the ray interleaving — which is the thing being measured.

## Other open items, unchanged

- Deck (`docs/deck/ggx_deck.pdf`, 25 slides) is good enough to apply with;
  polish deferred until a presentation round. Open: reframe the "test that
  cannot fail" slide as just the gate; slide-by-slide narrative pass; possibly
  add the cache-hit-rate table as a slide — **this study now supplies one.**
- Portfolio site committed locally; pushing deploys to Vercel.

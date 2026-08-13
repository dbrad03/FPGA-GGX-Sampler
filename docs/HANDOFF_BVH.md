# Handoff — BVH work, branch `milestone-followup`

Snapshot for restarting with fresh context, 2026-08-13. The stale
`docs/handoff.md` describes the `refactor-dsp-quantize` branch and is not this.

## Where things stand

**The BVH cache study is done.** `docs/BVH_CACHE_STUDY.md` is the result and is
the first thing to read — it supersedes `BVH_SCOPING.md` §3 and §4, which now
carry pointers to it. Everything below is a summary of that document; when they
disagree, the document and the CSVs win.

Nothing is pushed. The RTL repo is ~166 commits ahead of origin on
`milestone-followup`. The study is committed nowhere yet — `bvh/`,
`sim/bvh_cache_study.py`, `docs/BVH_CACHE_STUDY.md`, the three
`sim/results/bvh_*.csv`, and edits to `.gitignore` and `docs/BVH_SCOPING.md` are
all working-tree only.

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
bounce, or 640×360 at 30 fps with a bounce if the sampler is folded to free DSPs
for a fourth unit. Or a converged 720p still at 256 spp in ~27 s, which is the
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

## Next task: OOC synthesis of one slab-test unit

`BVH_SCOPING.md` §5 step 2, now promoted to the top item. **The 38-DSP /
~6,200-LUT traversal-unit cost in §2 is the last unmeasured number in the
chain, and unit count is precisely what every verdict above turns on.** §2
flags its own LUT column as a guess, and this project has a recorded case of a
LUT estimate being **5× pessimistic** (`sim/timing_history.csv:30`).

Build the slab test first — it is the piece §2 costs at 12 DSP / ~1,500 LUT and
the piece whose "2 boxes in parallel" assumption the whole cycle model rests on.

Standing lessons that apply:

- **The OOC harness is not a proxy for closure.** Same RTL measured −0.097 ns
  out-of-context and −2.083 ns in-context. An OOC number sizes the block; it
  does not tell you it closes.
- **Sweep implementation strategy before and after** — a fixed-strategy delta
  carried a ±0.14 ns artefact, and the winner belongs to the netlist.
- **WNS is the bar**, not TNS or endpoint count, and no more DSPs above 79.
- **Never edit tracked sources while a build runs.**
- P&R is ~12 minutes and deterministic; checkpoint `routed.dcp` and reopen it
  for follow-up queries.

## Reproducing the study

```
make -C bvh verify     # BVH vs brute force -- gate, must pass first
make -C bvh traces     # ~3 GB into bvh/out/, gitignored, ~10 s
python3 sim/bvh_cache_study.py            # ~3 min, writes the three CSVs
python3 sim/bvh_cache_study.py --reuse-sweep   # skip the replay, re-derive only
```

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

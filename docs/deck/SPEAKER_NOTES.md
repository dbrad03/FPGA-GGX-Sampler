# Speaker notes — GGX VNDF sampler deck

The slides carry graphics and almost no words on purpose. This is the context
that lives in your head instead. Each section is one slide: the **one line** is
what you lead with, then the detail, then the questions that slide invites.

Numbers here match `ggx_deck.tex`, the report and the README. If one moves, it
moves in all of them.

---

## Title

**One line.** "A GGX importance sampler for path tracing, on a Zynq-7020. It
closes at 200 MHz in context, streams 197 MSample/s measured, and I soaked it
for 24 hours."

Say **in context** here and define it once: the whole system placed and routed
together — sampler, AXI DMA, processing system — not the sampler synthesized
alone. It is the distinction the whole middle of the deck turns on.

---

## 01 · In practice — what it buys

**One line.** "Three renders. Same scene, same sampler, same math. The only
difference is how many samples one millisecond of wall clock buys."

- Left, 4 samples per pixel, is what the C++ baseline manages in 1 ms.
- Middle, 123 spp, is what the FPGA manages in the same 1 ms. 30.7×.
- Right, 2048 spp, is ground truth — where the integral actually converges.

The point of the third panel is that the middle one has *arrived*. Two panels
would only show a difference; three show a destination.

**Honest caveats if pushed.** The shading integral omits the shadowing-masking
weight, so it is a noise demonstration, not a physically validated renderer.
All three panes use the identical estimator, so the variance comparison holds.
The sample source is checked against the tracked hardware baseline: 247 of 480
samples bit-exact, every remaining one within a single Oct32 quantization step
(worst 0.138°).

---

## 02 · The problem — a sample is a direction, not a pixel

**One line.** "Before any of the engineering: this is what the thing produces,
and why it is hard."

**The chain, and say it slowly.** A camera ray goes through one pixel and hits a
surface point. *Then* the sampling starts. At that point you need to know how
much of the light arriving from every direction in the hemisphere bounces toward
the eye. That is an integral with no closed form, so you estimate it: pick
directions, evaluate, average.

```
1 pixel -> 1 camera ray -> 1 surface point -> N sampled directions -> average
```

**So "samples per pixel" is that N.** Slide 01's noisy panel tests 4 directions
per pixel; the reference tests 2048. Same geometry, same pixels. Only the number
of directions changes. Worth saying explicitly, because "sample" sounds like it
should mean "pixel" and it does not.

**Why the lobe is the whole story.** Model the surface as microscopic mirrors,
microfacets. Roughness controls how spread out their orientations are. Only
facets tilted just right bounce light from a given direction into the eye, so
the directions that contribute at all form a narrow lobe around the mirror
direction.

Measured on this design:

| roughness | lobe | share of hemisphere | uniform draws per hit |
|---|---|---|---|
| α = 0.12 | 6.9° | 0.18% | ~559 |
| α = 0.35 | 19.2° | 1.4% | ~71 |
| α = 0.62 | 31.8° | 3.8% | ~26 |

On a shiny surface **558 of every 559 uniform draws are wasted**: evaluated,
contributing nothing, adding only noise. Importance sampling draws directions
with probability proportional to their contribution, so essentially every draw
lands in the lobe. That is not a tuning optimisation, it is the difference
between a renderer that converges and one that does not.

**VNDF specifically** is Heitz's refinement: at grazing angles many microfacets
are hidden behind others, so sample only the ones actually visible from the view
direction. Sampling facets you cannot see puts the waste straight back.

**Be honest about the drawing.** It is a 2D cross-section, so the lobe looks
like ~4% of the arc. In 3D it is 0.18% of the solid angle, because solid angle
goes as the square. The picture flatters uniform sampling; the caption says so.

**The two layers, which is the setup for the next two slides.** Importance
sampling picks the right *region* of the hemisphere. Sobol + Owen then spreads
the draws evenly *within* it. The first stops you sampling where there is no
light; the second stops you clumping once you are in the right place.

**What the hardware actually emits** is the half-vector, the microfacet
orientation. Reflect the view direction about it and you have the direction to
trace.

---

## 03 · Before any RTL — the front end was chosen by measurement

**One line.** "The front end is a Sobol sequence with Owen scrambling. That
costs real fabric, so I measured what it buys before committing to it."

**What an LFSR is, since the slide names it.** A linear-feedback shift register:
a shift register whose input bit is the XOR of a few taps. It is the cheapest
possible pseudo-random generator in hardware — a handful of flip-flops and
XOR gates, one new number per clock. It is what you reach for if you just need
"random-looking" bits. The comparison on this slide is "the thing I built"
against "the cheap thing I could have built".

**What the axes are.** X is how many samples go into one estimate of an
integral over the GGX lobe. Y is the RMS error of that estimate against a
high-accuracy reference, over 24 independent repeats. Both axes are log.

**What the slope means, and why it is the whole point.** On a log-log plot, a
straight line means error falls as a power of N: error ∝ N^slope. The slope is
that exponent.

- Plain Monte Carlo has a theoretical slope of **−0.5** no matter how good your
  random numbers are. That is a law, not a quality issue: halving the error
  costs 4× the samples.
- The PRNG measured **−0.506**. That is textbook, and it is the sanity check
  that the experiment is set up correctly.
- Sobol + Owen measured **−0.676**. Steeper means error falls faster per sample.

So the sequence is not just "better random numbers" — it changes the *rate* at
which the picture cleans up. At 4096 samples it is roughly 7× lower error.

**Why it is worth fabric.** The Sobol draw is a 32-bit Gray-code XOR tree; the
Owen scramble is four constant multiplies per dimension plus a hash. That is
real area next to an LFSR's handful of gates. This measurement is the
justification, and it existed before the RTL did.

**Likely question: "why does scrambling help rather than hurt?"** A raw Sobol
sequence is deterministic, so you cannot average independent runs and you get
structured artifacts that show up as patterns in an image. Owen scrambling
randomizes it in a way that preserves the stratification, so every run is
unbiased *and* you can average repeats. That is why the error bars on this
plot are meaningful at all.

---

## 04 · Before any RTL — what low-discrepancy looks like

**One line.** "This is the same thing the previous slide measured, drawn. Same
256 draws, in the unit square the sampler actually draws from."

- Left, pseudo-random: visible clumps and visible holes.
- Right, Sobol + Owen: even coverage, and it stays even if you subdivide.

Every clump is wasted work — two samples telling you the same thing. Every hole
is a part of the lobe nobody looked at, and that is exactly what shows up as
noise in a render.

"Discrepancy" is the formal name for how far a point set deviates from perfectly
uniform coverage. Low-discrepancy sequences minimize it by construction.

**If someone notices the diagonal structure on the right:** yes, it is
structured. That is the property, not a defect. It is deterministic and evenly
spread; the Owen scramble is what stops that structure from becoming a visible
pattern in the output.

---

## 05 · Before any RTL — and so was every fixed-point width

**One line.** "Every width in the datapath was picked in Python against a
double-precision model, then written as RTL. The RTL is checked bit-for-bit
against that same model."

**Why degrees.** The output is a *direction* — a unit half-vector. So the
natural error unit is the angle between the direction the model produced and
the direction that survives quantization. Degrees, not bits or ULPs, because
that is the quantity a renderer cares about.

**How to judge whether an angle is small.** Compare it to the lobe. A GGX lobe
at roughness α = 0.12 is about **6.9° wide**; at α = 0.62 it is about **31.8°**.
So:

- 8-bit fields: 0.75° p99 error. That is ~11% of the narrowest lobe. Visible.
- 16-bit fields: **0.0029° p99**. About 0.04% of the narrowest lobe. Invisible.

That is the entire argument for Oct32 being 16+16 rather than 8+8, and it was
settled in `sim/oct32_model.py` before any encoder existed. The script also
verifies scale invariance holds over c in [1e-3, 1e3], and reports the total
variation distance against the unquantized distribution.

**The other models.** `cordic_precision_sweep.py` picks iterations and internal
width; `sweep_sqrt.py` picks the square root's SIG_BITS (24); `ggx_command.py`
defines the command layout and emits the golden beats the host asserts against
before every DMA.

---

## 06 · Before any RTL — the width was a decision, not a default

**One line.** "Here is that decision as a curve instead of two numbers."

Every two bits of field width is 4x less error, which is just what you expect
from a uniform quantizer: one more bit halves the step. The curve is straight
on a log axis for exactly that reason.

The line that turns it into a decision is the red one. **An angular error only
means something relative to the lobe it perturbs.** The narrowest lobe this
design targets, alpha = 0.12, is 6.86 degrees wide.

- 8-bit fields sit at 0.75 degrees, about **11% of that lobe**. That is a
  visible smear on a sharp highlight.
- 16-bit fields sit at 0.0029 degrees, about **0.04%**. Invisible, with margin.

Anything past 16 is paying bits for error that is already two orders of
magnitude below the thing it is measured against. So 16+16, which is a 32-bit
sample, which is one clean word.

Computed from `sim/oct32_model.py`, the same model the RTL is checked against,
so this curve and the hardware are talking about the same quantizer.

---

## 07 · Architecture — five blocks, and one idea

**One line.** "The whole design is one split: per-burst versus per-sample."

A command arrives over DMA. The event basis — an orthonormal frame built from
the view direction and roughness — is computed **once per burst** and latched.
Then the sample datapath runs for as many samples as the command asked for, one
per clock, reusing that frame.

Why that split is load-bearing: per-burst work is paid once and amortized over
hundreds of samples, so its *latency* is nearly free. That means it can be
**folded** — implemented as a small sequential engine that reuses one datapath
over many cycles instead of a deep pipeline. Per-sample work has no such
freedom; it must produce a result every cycle forever.

**"Did you take the inverse square root out with a lookup table?"** — no, and
this is worth getting straight because two different things happened to two
different inverse square roots.

1. **The per-sample one was deleted, not moved.** The per-sample L2 normalize
   needed an inverse square root. Octahedral encoding is scale-invariant, so
   that normalize became unnecessary and the whole block came out. No table, no
   substitute, nothing left behind. That is slide 09.
2. **The per-burst one still exists, and was folded.** Building the orthonormal
   frame needs to normalize the warped view vector, once per burst. That inverse
   square root is still computed exactly, just differently.

Also worth knowing: the *old* design did use a table, a 16,384-entry BRAM lookup
plus a Newton-Raphson refinement step. The shipping design does not. It computes
a square root by non-restoring digit recurrence and then divides, using **no
DSPs and no BRAM**. So the direction of travel was away from the table, not
toward it.

**"How did you actually fold it?"** — expect this, the slide claims 75x.

The pipelined version fully **unrolls** two digit recurrences: a square root
over 26 stages and a split divider over 116 stages. Every stage needs its own
registers, and the x/y/z/shift sideband has to be carried alongside through two
100-bit delay lines. That is roughly 28k flip-flops, smeared across the die,
and it was the design's dominant source of routing congestion.

The folded version runs the *same two recurrences* one iteration per cycle on a
single small datapath under an FSM. So:

- the delay lines vanish, because the sideband just sits in one register while
  the FSM runs;
- each loop's critical path is a single subtract, which trivially meets 200 MHz;
- about 75× fewer flip-flops per instance, and it places compactly.

It costs ~85 cycles per burst instead of a result every cycle — irrelevant when
it runs once per burst. The per-iteration arithmetic is copied bit-for-bit from
the pipelined blocks, so the result is **bit-identical**; `s00_axis_tready` just
goes low while it is busy.

---

## 08 · Architecture — inside the part that runs every cycle

**One line.** "Five stages, initiation interval of 1, and nothing in here
carries state between samples."

Statelessness is what makes II=1 possible. The Sobol draw is derived from the
sample index by Gray code rather than iterated from a previous value, so there
is no read-modify-write hazard and no feedback path to close.

Worth saying out loud: the two most expensive blocks in the original design are
**not** on this slide. The inverse square root moved to per-burst and got
folded; the L2 normalize was deleted outright. That is the payoff of the split.

---

## 09 · Decision — a 32×32 multiply has nowhere to put a register

**One line.** "This is the constraint that set the whole numeric format."

A DSP48E1's multiplier array is 18×25. A full 32-bit signed multiply does not
fit, so Vivado builds a **cascade of four DSPs** connected by the dedicated
PCOUT path.

The measurement that matters: that cascade is 4.21 ns against a 5.00 ns period,
and it presents **zero logic levels**. There is no combinational node between
registers where a pipeline stage could be inserted. So retiming cannot help —
retiming moves registers through logic, and there is no logic to move through.
The only remaining lever is to make the multiply smaller.

Narrowing operands to 18×25 means one product per DSP, and Vivado then fills
the DSP's own internal AREG / MREG / PREG pipeline registers for free. 196 → 79
DSPs.

**The related measurement, if there is time.** A DSP48E1 input pin charges
between 1.756 and 3.711 ns of setup, against 0.109 ns for an ordinary flip-flop.
Over half a 5 ns budget can be gone before any logic runs, which is why a DSP
operand has to arrive from a register that is physically adjacent and does
nothing else.

---

## 10 · Decision — delete the block, do not optimize it

**One line.** "The best thing I did to the critical path was remove the block
that was on it."

Octahedral encoding projects a direction onto an octahedron and stores two
16-bit fields. The useful property is not the width, it is **exact scale
invariance**: oct(c·v) = oct(v) for any c > 0, because the L1 projection divides
the scale out.

So the consumer never needs a unit-length input. Which means the per-sample L2
normalize is not moved or shortened — it is **unnecessary**. It was a ~151-cycle
block wrapping a digit-recurrence square root and a 116-stage divider: the
largest block in the design and the holder of worst negative slack.

Side effect: 16 bytes per sample down to 4.

The encoder uses zero DSPs and zero BRAM deliberately — it reuses the existing
division recurrence rather than putting multipliers back into a path being
emptied, and the field mapping is an add and a shift rather than a table.

---

## 11 · Closure — the same RTL, asked two different questions

**One line.** "Out of context is fast, deterministic, and answers a question I
was not actually asking."

Identical RTL: −0.097 ns with 4 failing endpoints synthesized alone; **−2.083 ns
with 15,643 failing endpoints** inside the block design with the PS and the DMA.

Two independent causes: the datapath was spread across the die, and the AXI
infrastructure did not make 200 MHz on a −1 speed grade part. Neither is visible
when the block is synthesized alone with a clock on a port.

This is why every number in the deck is in context, and it is the first of the
three findings I would claim generalize.

---

## 12 · Closure — how it actually got there

**One line.** "Five steps, best-of-sweep at every one."

−2.083 → −0.650 → +0.035 → +0.076 → **+0.107**.

The honest part: the two largest recoveries were not clever datapath work.

- The biggest single step was an **AXI stream-width mismatch I had created
  myself** — the wrapper declared a 128-bit output stream while instantiating
  the sampler at 96 bits.
- The last step was a clock model. No RTL changed at all.

---

## 13 · Closure — same netlist, five answers

**One line.** "Identical RTL, identical constraints. Only the Vivado
implementation strategy differs, and the spread is 0.307 ns."

An implementation strategy is a named preset of directives for optimization,
placement and routing — different algorithms and effort levels, same design.

That 0.307 ns spread is larger than the effect of most individual RTL changes I
made during the project. And the winner **flipped** every time the netlist
changed: Explore won on one netlist, ExploreWithRemap on another.

The consequence: a single-strategy before/after comparison is noise dressed as
a result. Every comparison in this project is best-of-sweep against
best-of-sweep, and I will say that unprompted if someone quotes me a delta.

---

## 14 · The finding — the clock was never 200 MHz

**One line.** "Throughput was 164 MSample/s where I expected 200, and I spent a
campaign blaming the memory system."

**"All three measured null" — what the three were.** All in C, 0.4 µs
precision, n = 65,536, minimum of 300 iterations:

| lever | result |
|---|---|
| AXI burst length 16 → 256 beats | 398.60 → 400.58 µs, **−0.5%** (slightly worse) |
| Interconnect register slices (STRATEGY 2) | 398.60 → 398.60 µs, **0.00%**, and cost 70 LUTs and 167 FFs |
| Cache maintenance | no measurable effect |

"Null" means the measured change was indistinguishable from zero. Three
plausible hypotheses about DDR efficiency, three experiments, no movement.

**Why they were all null.** The hypothesis was wrong because the *denominator*
was wrong. The PS PLL is programmed at boot by the first-stage bootloader in
the SD card image. A bitstream cannot change it; loading an overlay writes only
the fabric clock **divisors**. The board boots its IO PLL at 1000 MHz. Vivado
modelled 1200. Same divisor, different PLL, so every fabric clock ran at
0.8333× — and the "200 MHz" datapath had been 166.667 MHz for the entire
measurement campaign.

**The mistake underneath the mistake.** I had "confirmed" the clock earlier by
reading `PCW_FPGA0_PERIPHERAL_FREQMHZ` back from the same property that
requested it. That is not a measurement — it cannot disagree with itself. Same
failure mode as the test suite on slide 14.

---

## 15 · The finding — one sweep settled it

**One line.** "Instead of another memory experiment, I swept the datapath clock
and measured the rate at each one."

The measured rate tracks the datapath clock at exactly **1.000 sample per
cycle** across 100 to 200 MHz. A bandwidth-bound design flattens at the top of
that range; this is a straight line. So the memory system was never the limit.

A second measurement closed it: HP1's write-data FIFO never exceeded 14 entries
at any frequency. The DMA accepts a beat on essentially every cycle the Lane
offers one.

Fixing the clock model was worth **+19.8%** end to end, and it changed no RTL.

**If asked whether this slide is redundant with the previous one:** the previous
slide explains the mechanism, this one is the evidence. If you are short on
time, this is the one to keep — the PLL story can be told over it.

---

## 16 · Validation — a test that cannot fail is worse than no test

**One line.** "For most of this project the cocotb suite was green while the
sampler was corrupt."

**"Was it just one suite?"** It was the main integration test for the sampler
top level — the one that gated everything. Not the whole verification effort,
but the test that mattered, and the one whose green light I was trusting.

**The failure mode.** The test tapped signals *inside* the DUT and compared them
against expected values that were themselves derived from those same internal
signals. So when the sampler was wrong, both sides of the comparison moved
together and the assertion still passed. The test was structurally incapable of
going red for that class of fault.

**"Reconstructed from the command alone" — what that means.** The fix was to
stop letting the DUT contribute to its own expected value. The gate takes only
what the host sent — burst length, seed base, view vector, roughness — and
independently recomputes the entire expected output stream in Python, from
first principles, through the same Sobol / scramble / VNDF / octahedral chain.
Then it compares that against the bytes that actually came out of the DMA.
Nothing internal to the DUT is consulted. If the sampler is wrong, the two
sides disagree, because they no longer share a cause.

Plus negative controls: deliberately corrupted inputs that the suite is
*required* to fail on. If a negative control passes, the gate is broken.

**The generalizable version, which is the reason this slide exists.** Ask of any
test suite: what would have to break for this to go red? If you cannot answer,
the green is decorative. And note it is the same error as the clock — reading
back the value you just wrote and calling it a measurement.

---

## 17 · Validation — 24 hours on silicon

**One line.** "+0.107 ns is 2.1% margin against a *model*. This is the
empirical counterpart."

**How the soak actually worked.** `sw/ggx_soak.py` runs a loop for 24 hours. On
every iteration it issues a command, DMAs back a full burst of 480 samples, and
compares them byte-for-byte against `sim/baselines/ggx_control_oct32.txt` — the
same tracked golden baseline the cocotb suite uses. So the thing on the board is
checked against the same reference as the thing in simulation, which is what
makes "bit-exact" mean one thing across both.

Every iteration also logs die temperature from the Zynq XADC, and re-reads the
clock divisors. All 1,149,427 iterations reported exactly 200.0 / 125.0 MHz.

Totals: **1,149,427 bursts, 551,724,960 samples, zero mismatches.**

It is deliberately built so that **failure is the point** — it does not stop on
a mismatch, it records it and keeps going, because one failure at hour 3 and a
thousand failures after hour 20 are completely different diagnoses.

**"Were you worried about heat?"** Yes, and that is exactly why temperature is
logged rather than assumed. Static timing analysis signs off at a worst-case
corner, but it is still a model. At 2.1% margin on a 5 ns period, a real part
warming up is a live question, not a pedantic one. If errors had appeared, the
temperature column is what would distinguish "marginal timing that degrades as
the die heats" from "a logic bug that was always there".

Measured: **46.51 / 47.79 / 49.46 °C** min / mean / max. It warmed up by about
3 °C and stayed there, and nothing changed. The flat line is the result.

**Honest limitation.** One board, one bitstream, one ambient temperature. It
says this part works at this corner; it is not a characterization across
voltage and temperature.

---

## 18 · Scaling — the binding resource was not the one I modeled

**One line.** "One Lane uses 23% of the LUTs but 47.5% of the slices. That gap
is the whole scaling story."

**"Why so many slices but not LUTs?"** A 7-series slice is a container: 4 LUTs
and 8 flip-flops. Occupancy is counted by *slices touched*, not by how full each
one is.

Do the arithmetic. 12,265 LUTs at 4 per slice would be ~3,066 slices. 24,531
flip-flops at 8 per slice is also ~3,066 slices. So a perfectly packed design
would sit near 3,100. The actual number is **6,323** — about 2× worse than
either bound.

The design is **spread**: the placer is putting LUTs and flip-flops into
separate slices rather than packing them together. Two things drive that. The
flip-flop to LUT ratio is about 2:1, which is register-heavy — a deeply
pipelined datapath is mostly registers. And control-set diversity: flip-flops
sharing a slice must share clock, reset and clock-enable, so many distinct
control sets force them apart.

**Why it matters.** Two Lanes was *built*, not estimated. DSP sits comfortably
at 71.8%. Slice occupancy hits **86.9%**, where the placer has almost no freedom
left and routing gets hard. Everything I had planned around DSP budget was
reasoning about the wrong axis.

---

## 19 · Direction — what the samples are actually for

**One line.** "Everything so far produces sample directions. This is what
consumes them, and it is where the project goes next."

**What a ray tracer is doing, in one sentence.** For each ray, find the closest
thing it hits. Do that a few hundred million times a second.

**Why a hierarchy.** Testing a ray against every triangle in a scene is
hopeless: a million triangles is a million tests per ray. So you wrap the
geometry in nested axis-aligned bounding boxes, a **bounding volume hierarchy**.
If a ray misses a box, you skip everything inside it in one test. A scene of a
million triangles becomes a few dozen box tests plus a handful of triangle
tests.

**What a traversal unit is, concretely.** The hardware that walks that tree:

- pop a node off a small stack,
- do a **slab test**: intersect the ray against the box's six planes, three
  axis-aligned pairs, hence "slabs". It is a handful of multiplies, compares and
  min/max, and it pipelines cleanly to one test per cycle,
- if the ray misses, pop the next node,
- if it hits an inner node, push its children,
- if it hits a leaf, test the actual triangles, usually with Moller-Trumbore.

That loop is the traversal unit. It is the thing I would build next, and it is
what the Lane's output would feed.

**Why it is the interesting problem rather than the sampler.** The sampler is
arithmetic with a fixed shape, so it pipelines perfectly. Traversal is
*data-dependent*: how many nodes a ray visits depends on the scene and on where
the ray points, so its throughput is set by memory behaviour and branch
behaviour rather than by the clock. Different, harder problem.

---

## 20 · Direction — why the next block is not a second Lane

**One line.** "The obvious next step is a second sampler Lane. The arithmetic
says that is the wrong move."

The governing equation, and it is not complicated:

```
rays/s  =  clock / (node visits + triangle tests)
```

**These are measured now, not estimated.** I built the BVH and traced a 720p
frame of Sponza in software: 41 node visits and 7 triangle tests per primary
ray, 57 and 12 per GGX bounce ray. At 200 MHz that is **4.2 Mray/s per unit on
primaries and 2.9 on bounce rays**; three units do 12.4 and 8.6.

**Say "visits", and be ready for the follow-up.** A traversal engine fetches
*both* children of every interior node and slab-tests them together, so the raw
trace shows 83 and 115 node *fetches* per ray. The scoping estimate budgets a
slab test that does two boxes in parallel, so a visit is one cycle, not two.
Published nodes-per-ray figures are almost always visits and almost never say
so. If someone quotes 40 nodes per ray at me, we agree — that is 41.

Against that, the Lane supplies **200 MSample/s** in the fabric.

So one Lane oversupplies one traversal unit by **48 to 70x**. Even three units
on bounce rays is a **23x** oversupply. A second Lane would double a supply that
is already far past what anything on this die can consume, and spend 79 DSPs
that traversal wants. Measuring made this argument stronger, not weaker.

**The reality check, if someone asks whether this is useful.** 720p at 30 Hz
with one bounce per pixel is 27.6 Mray/s, which is **10 traversal units, and
three fit**. 1080p60 at 1 spp is 124 Mray/s — 43 units, about 1,600 DSPs against
220. The envelope is set by traversal compute, not by sampling and not by the
cache, which is the same conclusion arrived at from the other direction.

**If asked what the estimate got wrong.** Almost nothing on rate — ADR-0004
guessed 5 Mray/s per unit and the measurement is 4.2 and 2.9. What it got wrong
was the memory story: it assumed traversal would be latency-bound and that
pinning the top of the tree in BRAM was the lever. Both are false. Sixty-four
rays in flight cost about 1e-5 of hit rate, so the latency hides; and at equal
BRAM, pinning loses to just making the cache bigger, because LRU already keeps
the top of the tree resident. The lever that does work is sorting bounce rays by
direction — three bits of sort, 95% to 98.6% hit rate.

---

## 21 · Direction — what that actually renders

**One line.** "So what does that get you? Not 1080p60. But not nothing either."

The three units that fit deliver **12.4 Mray/s on primary rays** and **8.6 with
one GGX bounce**. Two headline frames:

- **848x480 at 30 fps**, primary rays only — real-time ray-traced visibility
  with hardware GGX shading.
- **A converged 720p still, 256 samples per pixel, in 27 seconds.** This is the
  one I would lead with in a graphics room, because convergence quality is
  exactly what the Sobol and Owen front end buys over an LFSR, and slide 06
  already measured that advantage.

**The honest ceiling.** 720p30 with a bounce is 27.6 Mray/s — ten units, and
three fit. Short by 3.3x, and the shortfall is traversal compute. Not the
sampler, and not the cache.

**Be ready for "why not just add more units".** I have since measured the piece
that decides it. The slab test is built and synthesised out of context: **12
DSPs, exactly as estimated, and 1,927 LUTs against the 1,500 I guessed** — so
the DSP column was right and the LUT column was 28% optimistic. It also does not
close at 200 MHz on its own: −0.947 ns out of context, about 168 MHz.

Two things changed with that measurement. **Slices, not DSPs, are the binding
axis** — I never costed slices in the original table, and extrapolating the one
row I have measured puts three units at roughly 8,300 of the 7,331 free. And
every Mray/s figure here scales with the clock, so they are optimistic by at
least 16% until a unit closes at 200 MHz in context.

**If asked whether folding the sampler frees DSPs for a fourth unit — I used to
say yes, and I was wrong.** I had cited my own inverse-sqrt fold as the
precedent. That fold went 85 DSPs to 85: it traded flip-flops and congestion on
a block that was already DSP-free, and could not have freed a DSP. The one time
I did force multiplies out of DSPs, I freed 24 and lost 2.4 ns of WNS, and
reverted it. And since slices bind rather than DSPs, moving multiplies into
fabric trades the resource I have for the one I do not. The oversupply is real —
one Lane against three units is 23× — but the saving I claimed from it was never
measured, and I have retracted it in the study.

That is a better answer than the one I had: the interesting finding is not a
speedup, it is that I could measure my own estimate and find out which half of
it was wrong.

**What does not exist yet.** Shading past the half-vector, a framebuffer,
triangle streaming, and any display path — there is no HDMI or VDMA in this
design at all. Frames would go to a DDR framebuffer and out over the DMA path
that already works. I would rather say that than imply a monitor plugs in.

---

## 22 · Direction — what I would build, in order

**One line.** "And the first step was not RTL."

Free after one Lane: 7,331 slices, 141 DSPs, 130 BRAMs, all four PLLs.

The order:

1. **A software cache-hit-rate study on a real scene.** ~~Not measured~~ —
   **done.** Built the BVH, traced Sponza and the Stanford bunny at 720p, and
   replayed the node-access trace through an LRU cache. It set every number on
   the previous two slides, and it changed three of the four things I thought I
   knew about the memory system.
2. **Synthesise one slab test out of context**, to replace the area estimate
   with a measurement. **This is now the top item** — with the study done, the
   38-DSP figure is the last unmeasured number in the chain, and unit count is
   what every verdict turns on. This project has already been burned once by an
   area guess that was 5x pessimistic, so it may well buy units rather than cost
   them.
3. **One traversal unit in the block design**, fed straight from the Lane rather
   than round-tripping through DDR, and re-sweep the implementation strategy
   because it is a large netlist change.
4. **Scale against slices and BRAM**, not DSP, per slide 18.

**Why this order and not "just build it".** Same lesson as the rest of the deck:
the cheap measurement first. It cost an afternoon and no RTL, and it overturned
the plan to pin the top of the tree in BRAM — which would have been a fixed
architectural decision, baked into the memory system, and wrong. Finding that in
Python is worth a month of not finding it in Vivado.

**If asked what it changed.** Three things. Traversal is bandwidth-bound, not
latency-bound. Pinning the top of the tree loses to simply making the cache
bigger. And primary rays barely need a cache at all — 32 KB gets 98.8%, so the
cache is a bounce-ray problem, and the fix for bounce rays is sorting them, not
enlarging it.

---

## Closing slide

**One line.** "Three times on this project I was about to rewrite the wrong
block."

The slide lists them, so do not read it out. Add the shape instead:

- **The host.** Throughput was low, so I assumed the fabric was the limit. It
  was 450 µs of software per transfer, and the fix was a C loop over the same
  registers. No RTL.
- **The memory system.** Still low, so I assumed DDR bandwidth and ran three
  experiments against that hypothesis. All null, because the denominator was
  wrong.
- **The clock.** I assumed 200 MHz because the tool reported 200 MHz. It was
  166.667, and the tool was reporting back the number I had asked for.

Each was found by a measurement that took an afternoon: a C timer, a clock
sweep, a divisor read. Each would have cost weeks if I had trusted the
assumption and started redesigning.

**If you want one sentence to close on:** "the cheap measurement that localizes
the bottleneck beats the expensive redesign of the thing you assumed was slow,
and I learned that three times on one project." 

---

## Backup slide

Only go here if asked for a specific number. Everything on it traces to a
tracked artifact: a routed timing summary, a utilization report, a board result
CSV, or a bitstream manifest.

---

## Questions to have an answer ready for

**"Why fixed point and not floating point?"** A float multiply burns DSPs and
timing for range this datapath does not need. Every quantity is bounded in
[−1, 1] or [0, 1), which is exactly when fixed point is free. The widths were
chosen by the sweeps on slide 04 rather than guessed.

**"What would you do differently?"** Measure in context from the start. The
out-of-context flow was fast and I optimized against it for weeks; the −2.083
number would have reordered the whole campaign had I seen it in week one.

**"Is 197 MSample/s good?"** It is 98.5% of the theoretical rate for a design
producing one sample per clock at 200 MHz, so the remaining headroom is host
overhead, not the datapath. The useful comparison is not against a CPU but
against the consumer: it is far more supply than a traversal unit on this die
can absorb.

**"Can it actually render anything?"** Yes, and I measured what. Three traversal
units fit alongside the Lane and deliver 12.4 Mray/s on primary rays — that is
848x480 at 30 fps of real-time ray-traced visibility, GGX-shaded. With a bounce
per pixel it is 512x288 at 35 fps, or a converged 720p still at 256 spp in 27
seconds. What it does not reach is 720p30 with a bounce; that needs ten units.
The gap is traversal compute, not the sampler. And to be clear about scope:
there is no display path in the design — frames would go to a DDR framebuffer
and out over the DMA that already works.

**"Isn't the cache the real problem?"** That was my assumption too, and it is
wrong for two of the three cases. Primary rays get 98.8% from 32 KB. Bounce
rays are the problem, and the fix is not a bigger cache — it is sorting them by
direction before traversal, which is three bits of sort and takes the hit rate
from 95% to 98.6%. The thing I got most wrong was planning to pin the top of the
tree in BRAM: measured at equal BRAM, that loses to simply making the cache
bigger, because LRU keeps the top of the tree resident anyway.

**"Why a Zybo Z7-20?"** It is what I have. The design targets a −1 speed grade
part, which is the harder case; the AXI infrastructure not making 200 MHz on
−1 is part of why in-context closure was work.

**"How much of this is yours?"** All of the RTL, the Python models, the cocotb
suite and the stream-integrity gate, the C host driver, the board bring-up and
the soak harness. The GGX VNDF sampling method is Heitz 2018; the octahedral
encoding is Meyer 2010, surveyed by Cigolle 2014; Owen scrambling via
Laine-Karras. Those are cited in the report.

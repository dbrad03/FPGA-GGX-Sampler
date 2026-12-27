# The host side is the bottleneck. What to do about it.

Written 2026-08-06, after first board bring-up. Measured numbers are in
`docs/archive/handoff.md` ("BOARD BRING-UP") and `sw/results/`.

> ## STATUS: COMPLETE (2026-08-12). Kept for the reasoning, not as a work list.
>
> Every ranked item below is DONE or measured NULL:
>
> - **step 0** (cache maintenance) — settled, no term to subtract
> - **step 1a** (AXI burst size 256, interconnect `STRATEGY` 2) — **both null**
> - **step 1** (C userspace datapath) — **done, and it was the whole win**:
>   ~450 us -> **5.18 us** per transfer, 87x, duty cycle 43% -> 98.5%
> - **step 2** (SG descriptor ring) — **not pursued.** Its throughput case
>   evaporated with the clock discovery; see below. It remains a *timing and
>   architecture* play worth about 1.5% of duty cycle, not a throughput fix.
> - **step 3** (bare-metal / Vitis) — not pursued, and the plan already argued
>   it should not be first.
>
> The conclusion is at the top of the file: **the ceiling was the datapath
> clock**, which is a register write rather than a wall. End-to-end is now
> **197.0 MSample/s** at a true 200 MHz.
>
> Successor plan: `docs/adr/0004-one-lane-and-a-bvh-engine-not-five-lanes.md`
> and `docs/BVH_SCOPING.md` section 5 — software cache-hit-rate study first.

---

## CORRECTION 2026-08-06: there is no DDR efficiency problem. The clock was 166.67 MHz.

**Everything below that treats 166.5 MSample/s as a *shortfall* is wrong, and the
cause is not in the DMA, the interconnect, the HP port or DDR. The datapath clock
was never 200 MHz.**

The PS7 PLLs are programmed at **boot**, by the FSBL in the SD card's BOOT.BIN.
A bitstream cannot change them — loading an overlay only writes the FCLK
*divisors* from the `.hwh`. So the PLL belongs to the PYNQ image and the divisors
belong to us, and the two disagree:

```
Vivado's PS7 preset : PCW_IOPLL_CTRL_FBDIV 36 -> 33.333333 x 36 = 1200 MHz
the PYNQ image      : IO_PLL_CTRL     fdiv 30 -> 33.333333 x 30 = 1000 MHz

FCLK0 infra : divisors 4 x 2 = 8   Vivado says 150.000, board runs 125.000 MHz
FCLK1 dpath : divisors 3 x 2 = 6   Vivado says 200.000, board runs 166.667 MHz
```

Same divisors, a PLL 1.2× slower, so every FCLK lands at 0.8333×. The Lane is
verified at II=1 — one Sample per datapath clock — so **a 166.667 MHz datapath
produces 166.667 MSample/s, and the measured 166.5 is 99.94% of it.** The "45%
inefficiency" never existed; it was the ratio between a real clock and an
assumed one.

**Measured, `sw/ggx_clock_sweep.py` → `sw/results/clock_sweep__ggx_2clk_150_200_btt20.csv`:**

| datapath clock | in-transfer rate | Samples per datapath clock | payload |
|---|---|---|---|
| 100.000 MHz | 99.90 | 0.9990 | ok |
| 125.000 MHz | 125.09 | 1.0007 | ok |
| 142.857 MHz | 142.72 | 0.9990 | ok |
| **166.667 MHz** (as-built) | **166.56** | 0.9994 | golden |
| **200.000 MHz** (divisor 5) | **199.42** | 0.9971 | bit-identical |

Two controls make this more than a correlation. Halving the **infra** clock from
125 to 100 MHz changed the rate not at all (166.73 and 199.72), so the AXI side
was never close to binding. And the **HP1 write-data FIFO** (`AFI_WRDATAFIFO_LEVEL`,
sampled in `sw/c/ggx_bench2.c`) never exceeded 14 entries at any rate — DDR was
never once backpressuring. Both suspects are excluded directly, not by elimination.

**Correctness at a true 200 MHz is bit-identical to
`sim/baselines/ggx_control_oct32.txt` across all 480 Samples, with the seed-flip
negative control still failing.** The design was closed at 200 MHz all along
(+0.021 ns); it was simply never clocked there.

### What this costs and what it buys

- **+19.8% throughput, and it is now in the bitstream.** `ggx_2clk_125_200_f200`
  boots at a true 125/200 MHz from its own divisors and measures **332.68 µs →
  197.0 MSample/s end to end** at n=65,536, against 398.66 µs → 164.4 before,
  bit-identical to the golden baseline with the negative control still failing.
  Best-of-sweep WNS improved too, +0.021 → **+0.107**. No RTL changed.
  (`GGX_FCLK1_DIV=5` in `sw/ggx_fclk.py` still applies the same thing at runtime
  to any older bitstream.)
- **The interconnect and burst-size experiments were answering a question that
  had no subject.** `c_s2mm_burst_size` 16 → 256 measured a 0.5% difference and
  the `STRATEGY`-2 interconnect build lands at WNS 0.021, identical to baseline —
  both null results, and now both explained rather than merely recorded.
- **`deploy/<tag>.json` records requested frequencies, not achieved ones.** The
  `fclk0_mhz: 150` / `fclk1_mhz: 200` fields have been wrong on every board
  number this project has taken. `GgxLane` now prints a warning whenever the
  dividers disagree with the manifest.
- **PYNQ's `Clocks` cannot be used on this board.** It models PS_CLK as 50 MHz
  rather than 33.333, so it is wrong by exactly 1.5× in both directions — asked
  for 200 MHz it reports "214.29" and programs 142.86. Work in divisors.

### What still stands

The host-side work below is unaffected and remains correct: ~450 µs of Python
per transfer was real, the C datapath at 5.18 µs was the fix, and duty cycle is
now ~98%. What changes is only the ceiling that duty is measured against — and
the ceiling is the datapath clock, which is a knob rather than a wall.

---

## The finding, in one line

The Lane and the DMA are fine. **~450 us of host software per transfer** was
costing 57% of the achievable rate. **A C datapath fixes it: 5.18 us, and
164.4 MSample/s end to end -- 98.7% of the hardware ceiling.** SOLVED; what
remains is the DMA path, worth at most a further 20%.

| | measured |
|---|---|
| PYNQ `transfer()` x2, before any waiting | **395-414 us** |
| total per transfer (busy-poll) | 432-470 us |
| PYNQ's own `wait()` instead of registers | +290 us **worse** |
| **C** fixed cost per transfer | **5.18 us** (87x better) |
| in-transfer ceiling, flat across sizes | **166.5 MSample/s (666 MB/s)** |
| end-to-end, Python btt14 / btt20 / **C btt20** | 8.6 / 86.3 / **164.4** MSample/s |

Invariant to transfer size (flat from n=1 to n=4095) and to buffer size
(16-word buffer costs the same as 4099-word). It is per-CALL cost.

## Two ceilings, and they are different things

1. **The duty-cycle ceiling** is set by host cost. `duty = stream / (stream + fixed)`.
   This is the one worth attacking, and it is worth ~2x.
   **DONE in C: 5.18 us fixed, 98.7% duty.**
2. **The in-transfer ceiling is 166.5 MSample/s**, flat across transfer size and
   measured in C to 0.4 us. No host change moves it. 666 MB/s against HP1's
   1200 MB/s theoretical (~55%) and the DDR3's ~4.26 GB/s (~16%) -- so the
   memory is not the limit; the HP path, interconnect or DataMover write side is.

**So the realistic target is ~166 MSample/s, not 200, and C already reaches it.** Any plan quoting 200 is
quoting the Lane's output, not what leaves through this DMA. (The Lane itself
*is* verified at II=1 -- one Sample per clock exactly, `sim/test_lane_ii.py` --
so the shortfall is entirely the DMA path's.)

**The cache-maintenance caveat that used to sit here is RESOLVED** -- see step 0
below. There is nothing to subtract; the rate is genuine hardware.

## Is the OS the problem? No.

- The 395 us is *userspace Python*: interpreter overhead, PYNQ object churn,
  MMIO through mmap. Not kernel time.
- **PetaLinux is a build system for a Linux image, not a performance fix.** It
  would let you build a kernel with a proper AXI DMA driver and ship your own
  userspace -- useful as a *means*, but switching distro alone changes nothing.
- The axis that matters is **language and driver architecture**, not distro:
  Python -> C userspace -> SG descriptor ring -> bare-metal. Most of the win is
  available on the PYNQ image already on the SD card.
- One genuine OS cost to avoid: interrupt latency (tens of us). Polling in C
  sidesteps it; an SG ring makes it irrelevant.

## Ranked work

### 0. Settle the 175 caveat — DONE 2026-08-06, and it stands

Held `nbytes` fixed and varied the buffer, then the reverse. **The cost does not
track the buffer at all**: 64-byte buffer 451.6 us, 256 KB buffer 450.2 us, a
-1.5 us difference. So there is no cache-maintenance term to subtract and the
streaming difference is genuine.

| configuration | difference | implied rate |
|---|---|---|
| shared 262 KB buffer | 361.1 us | 181.5 MSample/s |
| buffer sized to transfer | 352.9 us | **185.7 MSample/s** |
| theoretical | 327.7 us | 200 |

This settled the cache question. The *rate* it implied (~183) was later
superseded by the far more precise C measurement (166.5, flat) -- see below.

### 1a. DDR levers — ALL TESTED, ALL NULL (2026-08-06)

Measured in C (0.4 us precision), `btt20`, n=65,536, `min` of 300 iterations:

| build | min | rate | delta |
|---|---|---|---|
| baseline (burst 16, interconnect strategy 0) | 398.60 us | 164.4 MSample/s | - |
| `c_s2mm_burst_size` 256 | 400.58 us | 163.6 MSample/s | -0.5% |
| interconnect `STRATEGY` 2 (register slices) | 398.60 us | 164.4 MSample/s | **0.00%** |

**Neither lever moves it.** Both builds close at the same +0.021; strategy 2
costs +70 LUT / +167 FF for nothing.

**Ruled out as the cause of the 666 MB/s ceiling:** host overhead (fixed in C),
cache maintenance (step 0), AXI burst length, interconnect register slices, and
the Lane itself (II=1 verified exactly, `sim/test_lane_ii.py`).

> **The line that used to sit here — "confirmed `FCLK_CLK0` = 150 MHz, so 1200
> MB/s really is the theoretical" — was the error that made this whole section
> necessary.** It confirmed the frequency the block design *requested*, by
> reading `PCW_FPGA0_PERIPHERAL_FREQMHZ` back from the same property that set
> it. That is not a measurement; it cannot disagree. The achieved frequency is
> the PLL divided by `PCW_FCLK0_PERIPHERAL_DIVISOR0 x DIVISOR1`, which is
> **125 MHz for infra and 166.667 MHz for the datapath**. See the correction at
> the top of this file.
>
> So the reasoning that followed — 4.44 bytes per cycle, a 55%-occupied S2MM, a
> backing-up CDC FIFO, and SG-to-remove-the-realigner as a ~22% throughput play —
> was all downstream of a wrong denominator. **The S2MM accepts a beat on 100% of
> the cycles the Lane offers one.** Two direct measurements close it: the rate
> tracks the datapath divisor at 1.000 Samples per clock across 100–200 MHz, and
> HP1's write-data FIFO never exceeds 14 entries at any of them.

**Nothing remains. The ceiling is the datapath clock**, and it moves by changing
the divider: 199.4 MSample/s at a true 200 MHz, payload bit-identical.

**SG is NOT a throughput play** — it is worth the ~1.5% of duty cycle the C
datapath leaves, and nothing more. Its case is timing and architecture, as
originally written. Do not spend a descriptor-fetch engine and a second AXI
master on a ceiling that a register write already lifted.

### 1a-old. Longer AXI bursts (superseded by the table above)
`c_s2mm_burst_size` is **16** beats. AXI DMA supports up to **256**; at 64 bits
that is 2,048 B per burst, inside the AXI 4 KB boundary rule. Longer bursts
amortise the address phase and keep DDR rows open, which is the standard lever
for the ~61% efficiency measured above. `build_bd_project_2clk.tcl` now takes it
as a third tclarg. **Re-sweep the strategy afterwards** — this is a BD edit.
Measure with `sw/ggx_breakdown.py`; the in-transfer rate is what should move.

### 1. C userspace datapath — DONE 2026-08-06, and it worked
Rewrite the transfer loop in C against the same mmap'd registers the Python
driver already uses -- `sw/ggx_driver.py` documents every offset and the arming
order. No kernel work, no new image, runs on the current PYNQ SD card.
- Expect the per-transfer cost to fall from ~400 us to single-digit us: the real
  work is a handful of 32-bit register writes.
- **Measured: 5.18 us fixed, 98.7% duty, 164.4 MSample/s.** The projection was
  right and this step alone finished the host side. `sw/c/ggx_bench.c`.
- Keep the Python scripts as the correctness harness -- they are already proven
  against the golden baseline and they are not on the hot path.

### 2. SG descriptor ring (removes re-arm structurally)
Scatter-Gather chains descriptors in DDR and fetches the next one itself, so
software leaves the steady-state loop entirely and the gap goes to zero rather
than merely small. Two further reasons it is attractive here:
- `DM_SUPPORT_INDET_BTT = 1 - (STSCNTRL * APPLENGTH * C_INCLUDE_SG)`, so SG
  **with** the status-control stream and app-length zeroes `indet_btt`. #46
  already made the stream and memory-map widths match (64/64), which zeroes
  `gp_sf`. DRE is already 0. **All three realigner terms could go to zero** --
  and the realigner is what held the DMA's worst path.
- It also lifts the 65,536-Sample `burst_len` cap as the binding constraint,
  because each descriptor is a separate Burst.
Costs a descriptor-fetch engine and a second AXI master in the same clock
domain, and timing must be re-swept afterwards (see below).

### 3. Bare-metal / Vitis

**What Vitis actually buys, stated plainly, because it is easy to over-credit:**

- It is **not** a faster path by virtue of being Vitis. The win is *C instead of
  Python*, and you can write C on the PYNQ image already on the SD card.
- What it genuinely adds: (a) `xaxidma`, a ready-made driver library with both
  Simple and SG APIs already written and tested — real time saved if you go SG;
  (b) **bare-metal determinism** — no scheduler, no interrupt latency, no other
  processes, so the tail of the distribution collapses.
- What it costs: no Linux. No SSH, no filesystem, no on-board Python for the
  correctness harness. The comparison against the golden baseline currently runs
  *on the board*; under bare-metal that has to move to the host over a UART or
  JTAG, which is a real loss for a project whose whole discipline is checking.

**Verdict: not first.** Step 1 (C on Linux) is expected to reach ~180
MSample/s, which is the in-transfer ceiling — there is nothing above it for
bare-metal to win. Reach for Vitis if step 1 measurably falls short, or when
determinism itself becomes the requirement.

## Should we go SG?

**UPDATED 2026-08-06: for BOTH, and throughput is now the stronger case.**

The earlier reasoning here was that a C datapath reaches the in-transfer ceiling
so SG only buys the last ~1.5%. The C datapath does reach it -- 98.7% duty,
measured. But that argument assumed the CEILING was fixed at ~166 MSample/s.
Every other candidate for that ceiling has since been tested and ruled out
(burst length, interconnect slices, HP clock, cache, the Lane), leaving the
DataMover's realigner as the last untested explanation.

If the realigner is what caps the path at 666 MB/s, SG does not buy 1.5% -- it
buys up to **22%**, from 164 to ~200 MSample/s. That is worth the descriptor
engine even at +0.021 ns of slack, PROVIDED the realigner removal also relieves
the timing pressure it currently causes, which it should.

The *real* case for SG is different and worth keeping on the table:

- `DM_SUPPORT_INDET_BTT = 1 - (STSCNTRL * APPLENGTH * C_INCLUDE_SG)`, so SG
  **with** the status-control stream and app-length zeroes `indet_btt`. #46
  already matched the stream and memory-map widths at 64/64, which zeroes
  `gp_sf` once store-and-forward is off. DRE is already 0. **All three realigner
  terms could go to zero**, and the realigner is what held the DMA's worst path
  and what forces store-and-forward today.
- It also removes software from the steady-state loop entirely rather than
  merely making it small, which matters if the host ever has other work.

**So: pursue SG as a TIMING and architecture play, measured against the
realigner disappearing — not as a throughput fix.** If it is done, it must be
re-swept for strategy and re-validated for correctness like any other bitstream.

**Sequence: step 0 (done) → 1a burst size → 1 C datapath → measure → only then
decide on SG.**

## What NOT to do

- **Do not widen the stream further.** #46 already moved the binding constraint
  off our RTL. Stages 3/4/5 are a three-way tie at 1200 MB/s and the measured
  in-transfer rate is 702 MB/s, so the stream is not the limit.
- **Do not chase the Lane's timing for throughput.** WNS +0.076 buys nothing
  while duty cycle is 43%.
- **Do not deepen `axis_smp_cdc` yet.** Buffering fixes gap *transients*; it
  cannot fix a duty cycle, and duty cycle is the problem.

## Standing rules that apply to all of the above

- **Re-sweep the implementation strategy after ANY RTL or BD edit.** Measured
  four times now: the winner belongs to the netlist, not the design.
  `Performance_Explore` wins at btt14 (+0.076) and collapses at btt20 (-0.735);
  `Performance_ExploreWithRemap` does the reverse (+0.021).
- **Every board number carries its bitstream manifest.** `deploy/<tag>.json`,
  stamped into every result row by `sw/ggx_common.py`.
- **Board numbers do not go in `sim/timing_history.csv`.**
- **The Zybo's clock is wrong** (stamps 2022). Trust the manifest tag and git
  SHA, not CSV timestamps.

## The in-transfer ceiling is a CONSTANT ~166.5 MSample/s (measured in C)

> **Superseded by the correction at the top of this file.** Everything measured
> here is accurate; the *attribution* is not. 166.5 MSample/s is the datapath
> clock (166.667 MHz at one Sample per clock), not a property of the DMA path.
> It is constant across transfer size for the same reason. At divisor 5 the same
> measurement gives 199.4.


**Supersedes an earlier "degrading rate / ~24 KB buffer" reading, which was an
artifact.** That model came from subtracting a ~433 us Python baseline with ~60
us of spread; at small transfers the residual was mostly noise and the implied
rate came out as high as 5,594 MSample/s, which is physically impossible. The C
benchmark has a p50-to-p99 spread of **0.4 us** and shows no degradation at all.

`sw/c/ggx_bench.c`, driven by `sw/ggx_c_bench.py`, on `btt20`:

| n | total | minus 5.18 us fixed | implied rate |
|---|---|---|---|
| 1 | **5.18 us** | - | (this IS the fixed cost) |
| 8,192 | 54.55 us | 49.4 us | 165.9 MSample/s |
| 32,768 | 202.00 us | 196.8 us | 166.5 MSample/s |
| 65,536 | 398.56 us | 393.4 us | **166.6 MSample/s** |

**Flat. So: in-transfer ceiling 166.5 MSample/s = 666 MB/s**, and a per-transfer
fixed cost of **5.18 us** in C against ~450 us in Python -- an **87x** reduction,
and it lands where the plan projected.

**End-to-end at n=65,536: 164.4 MSample/s, which is 98.7% of the hardware
ceiling.** The host problem is solved; what remains is the DMA path.

666 MB/s is **55% of HP1's 1200 MB/s** and **16% of DDR3's 4.26 GB/s**, so the
memory is nowhere near saturated. The limit is the HP path, the interconnect, or
the DataMover's write side.

**Where that leaves the numbers:**

| host | fixed cost | sustained @ n=65,536 |
|---|---|---|
| PYNQ Python | ~433 us | 86.3 MSample/s (43%) |
| **C** | **5.18 us** | **164.4 MSample/s (82%)** |
| ceiling (DMA path) | - | 166.5 MSample/s (83%) |
| Lane itself (verified II=1) | - | 200 MSample/s |


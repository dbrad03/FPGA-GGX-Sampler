# The host side is the bottleneck. What to do about it.

Written 2026-08-06, after first board bring-up. Measured numbers are in
`docs/handoff.md` ("BOARD BRING-UP") and `sw/results/`.

## The finding, in one line

The Lane and the DMA are fine. **~400 us of host software per transfer** is what
costs us 57% of the achievable rate, and it is neither the FPGA nor the OS.

| | measured |
|---|---|
| PYNQ `transfer()` x2, before any waiting | **395-414 us** |
| total per transfer (busy-poll) | 432-470 us |
| PYNQ's own `wait()` instead of registers | +290 us **worse** |
| in-transfer rate, sustained (see the degradation section) | **~167 MSample/s (669 MB/s)** |
| sustained end-to-end, btt14 / btt20 | 8.6 / **86.3** MSample/s |

Invariant to transfer size (flat from n=1 to n=4095) and to buffer size
(16-word buffer costs the same as 4099-word). It is per-CALL cost.

## Two ceilings, and they are different things

1. **The duty-cycle ceiling** is set by host cost. `duty = stream / (stream + fixed)`.
   This is the one worth attacking, and it is worth ~2x.
2. **The in-transfer ceiling is ~167 MSample/s sustained**, measured with host
   cost differenced out. No host change moves it. 669 MB/s against HP1's
   1200 MB/s theoretical (~56%) and the DDR3's ~4.26 GB/s (~16%) -- so the
   memory is not the limit; the HP path, interconnect or DataMover write side is.

**So the realistic target is ~165 MSample/s, not 200.** Any plan quoting 200 is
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

**In-transfer ceiling ~183 MSample/s (~733 MB/s): 92% of the Lane's source,
~61% of HP1's 1200 MB/s theoretical.** Target for everything below is **~180**.
The missing ~39% of HP1 is DDR efficiency — step 1a.

### 1a. Longer AXI bursts (the DDR lever, cheapest thing left)
`c_s2mm_burst_size` is **16** beats. AXI DMA supports up to **256**; at 64 bits
that is 2,048 B per burst, inside the AXI 4 KB boundary rule. Longer bursts
amortise the address phase and keep DDR rows open, which is the standard lever
for the ~61% efficiency measured above. `build_bd_project_2clk.tcl` now takes it
as a third tclarg. **Re-sweep the strategy afterwards** — this is a BD edit.
Measure with `sw/ggx_breakdown.py`; the in-transfer rate is what should move.

### 1. C userspace datapath (biggest win per hour)
Rewrite the transfer loop in C against the same mmap'd registers the Python
driver already uses -- `sw/ggx_driver.py` documents every offset and the arming
order. No kernel work, no new image, runs on the current PYNQ SD card.
- Expect the per-transfer cost to fall from ~400 us to single-digit us: the real
  work is a handful of 32-bit register writes.
- At btt20: `327.7 / (327.7 + ~5)` = ~98% duty -> **~172 MSample/s**, i.e. the
  in-transfer ceiling. This step alone is expected to finish the job.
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

**Not for throughput. Possibly for timing.**

For throughput the arithmetic is already decisive: with a C datapath at ~5 us
per transfer, btt20 gives `327.7 / (327.7 + 5)` = **98.5% duty**, which is the
in-transfer ceiling. SG removes the remaining ~1.5%. That is not worth adding a
descriptor-fetch engine and a second AXI master to a design sitting at **+0.021
ns** of slack.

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

## The in-transfer ceiling is not one number — it DEGRADES with transfer length

Measured 2026-08-06 on `ggx_2clk_150_200_btt20` (`sw/ggx_rate_vs_size.py`), rate
implied against a 1-Sample baseline so host cost cancels:

| Samples | streaming | implied |
|---|---|---|
| 8,192 | 19.4 us | 422 MSample/s |
| 16,384 | 57.4 us | 285 MSample/s |
| 32,768 | 159.4 us | 205 MSample/s |
| 65,536 | 355.3 us | **184 MSample/s** |

Ignore n <= 4,096: the streaming term there is under the noise and the method
returns physically impossible rates (5,594 MSample/s at n=4,096). Same limitation
as the length sweep, and for the same reason.

**A rate that FALLS with length is a buffer draining, not a bandwidth limit.**
Fitting the two largest points: an effective buffer of **~6,100 Samples (~24 KB)**
absorbing the start at full speed, behind a sustained sink of
**~167 MSample/s (~669 MB/s)**.

**So the honest steady-state ceiling is ~167 MSample/s, not 183.** The 183 figure
is what a 65,536-Sample transfer averages *including* the buffer's head start;
anything longer converges downward. Quote 167 for sustained streaming and 184
only for transfers of exactly this size.

Context for how much is left on the table: 669 MB/s is **56% of HP1's 1200 MB/s**
and only **16% of the DDR3's ~4.26 GB/s**. So DDR itself is nowhere near
saturated -- the limit is in the HP port path, the interconnect, or the
DataMover's write side. That is where a further DDR experiment should look, not
at the memory.

**Diminishing returns, stated plainly:** the host fix (Python -> C) is worth
~2x, from 86 to ~165 MSample/s. Everything on the DDR side is worth at most a
further ~20% and may not be reachable at all. **Do the host fix first.**

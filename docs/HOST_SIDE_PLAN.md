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
| in-transfer rate (btt20, by difference) | **>=175.5 MSample/s (702 MB/s)** |
| sustained, btt14 / btt20 | 8.6 / **86.3** MSample/s |

Invariant to transfer size (flat from n=1 to n=4095) and to buffer size
(16-word buffer costs the same as 4099-word). It is per-CALL cost.

## Two ceilings, and they are different things

1. **The duty-cycle ceiling** is set by host cost. `duty = stream / (stream + fixed)`.
   This is the one worth attacking.
2. **The in-transfer ceiling is ~175 MSample/s**, measured with host cost
   differenced out. No host change moves it. It is DDR/HP1 efficiency and/or the
   DataMover's store-and-forward path: 702 MB/s against HP1's 1200 MB/s
   theoretical, ~58%.

**So the realistic target is ~170 MSample/s, not 200.** Any plan quoting 200 is
quoting the Lane's output, not what can leave through this DMA.

**Caveat on the 175, stated because it changes what "done" looks like:** it is a
LOWER BOUND. Measured 373.4 us against 327.7 us theoretical, and the btt20
receive buffer is 262 KB, so `nbytes`-proportional cache maintenance inside
`transfer()` may be inflating it. The buffer-size control only ruled that out at
16 KB. **First experiment below settles it.**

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

### 0. Settle the 175 caveat (30 min, no new code paths)
Re-run `sw/ggx_breakdown.py` with the receive buffer sized to `nbytes` instead
of to `max_samples`, and again with a 262 KB buffer but a small transfer. If the
373.4 us shrinks toward 327.7, the excess was cache maintenance and the hardware
rate is higher than 175. **Do this first: it sets the target every later step is
measured against.**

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
Lowest latency and fully predictable, but loses Linux. Worth it only if step 1
somehow does not reach the in-transfer ceiling. The user's instinct to start
using Vitis is right about *why*; step 1 gets most of the benefit at a fraction
of the cost.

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

# Board validation — 2026-08-06, Zybo Z7-20

First execution of this design on silicon. Every number below was measured on
hardware; nothing here is inferred.

**Platform:** Zybo Z7-20 (xc7z020clg400-1), PYNQ 3.0.1 (Belfast), kernel
5.15.19-xilinx-v2022.1, numpy 1.21.5, CMA 128 MB.
**Repo:** `refactor-dsp-quantize`, git `437b6e5` (btt14) / `c12eec0` (btt20).
**Raw results:** `sw/results/*.csv`, one file per (measurement, bitstream tag),
every row stamped with its manifest.

## Bitstreams

| tag | strategy | WNS | TNS | failing eps | DSP | cap |
|---|---|---|---|---|---|---|
| `ggx_2clk_150_200_btt14` | `Performance_Explore` | **+0.076** | 0.000 | 0 | 79 | 16,383 B |
| `ggx_2clk_150_200_btt20` | `Performance_ExploreWithRemap` | **+0.021** | 0.000 | 0 | 79 | 1,048,575 B |

Both emitted from their own routed checkpoint with WNS cross-checked against the
on-disk timing report before the `.bit` was allowed to carry the number.

## 1. Correctness — PASSED on both bitstreams

**Bit-identical to `sim/baselines/ggx_control_oct32.txt` across all 480 Samples.**
No tolerance: the sim and the board run the same RTL and the golden Commands are
reproducible bit-for-bit, so a single differing word would be a real finding.

Per-transfer byte counts asserted independently (512 / 768 / 640) — the host
assigns `(burst, idx)` by construction, so the reported length is the only
independent observation of where each Burst actually ended.

**Negative control:** one bit of `seed_base` flipped produced 128 differences
starting at Sample #0 (`aff37ec8` → `606d481d`). The instrument was shown capable
of failing before its pass was believed.

## 2. Odd Sample count / partial `tkeep` (#46) — PASSED, CONFIRMED ON SILICON

The #46 decision — partial `tkeep = 0x0F` on the final beat rather than padding a
junk Sample — was made by reading `axi_datamover_v5_1_vh_rfs.vhd` and had never
been executed until this run.

Every odd-Sample-count Burst reported **exactly `4*(burst_len+1)` bytes** with
sentinels intact, on both bitstreams:

| `burst_len` | Samples | final beat | reported | expected |
|---|---|---|---|---|
| 0 | 1 | partial 0x0F | **4** | 4 |
| 2 | 3 | partial 0x0F | 12 | 12 |
| 10 | 11 | partial 0x0F | 44 | 44 |
| 100 | 101 | partial 0x0F | 404 | 404 |
| 1000 | 1001 | partial 0x0F | 4004 | 4004 |
| 4094 | 4095 | partial 0x0F | 16380 | 16380 |
| 1,3,5,11,101,1001,4093 | even | full 0xFF | exact | — |

`burst_len=0` — one Sample, one partial beat, **4 bytes** — is the sharpest case
in the set and it passes. Words for the short Commands are bit-identical to
`ggx_tkeep_oct32.txt`; the long ones are length-and-sentinel only, stated as such
rather than implied to be word-checked.

**Two independent detectors**, and they agree: the reported byte count and a
poison sentinel past the payload. A lost `tkeep` would trip both. The odd
`burst_len` entries are the positive control. A deliberately wrong length
assertion was checked to fire.

**Transfer cap is 4,095 Samples, not 4,094** (16,380 B ≤ 16,383 B).

## 3. Throughput — 43% of the Lane, and the cause is host software

| | max Burst | streaming | fixed cost | sustained |
|---|---|---|---|---|
| btt14 | 4,095 (DMA cap) | 20.5 µs | 455 µs | **8.6 MSample/s** (4.3%) |
| btt20 | 65,536 (`burst_len` 16-bit) | 327.7 µs | 432 µs | **86.3 MSample/s** (43.1%) |

**395–414 µs of the fixed cost is inside the two PYNQ `transfer()` calls**,
before any waiting — 88% of it at btt14, 49% at btt20. Wall time is flat from
n=1 to n=4,095 (R² 0.028): a per-CALL cost, not per-byte.

**Confounds tested and dismissed:**
- Polling granularity: busy-poll and `sleep(20 µs)` are identical (475.8 vs
  475.9 µs). PYNQ's own `wait()` is **290 µs worse** than reading the registers.
- Buffer-size cache maintenance (**step 0**, run 2026-08-06): a 64-byte buffer
  and a 256 KB buffer cost the same to −1.5 µs. The cost does **not** track the
  buffer, so nothing cancels or inflates the streaming difference.

## 4. In-transfer rate — ~183 MSample/s, and it is a hardware ceiling

Measured by differencing a 65,536-Sample Burst against a 1-Sample Burst, so all
fixed cost — Python included — cancels:

| configuration | difference | implied rate |
|---|---|---|
| shared 262 KB buffer | 361.1 µs | 181.5 MSample/s |
| buffer sized to transfer | 352.9 µs | **185.7 MSample/s** |
| theoretical at 200 MSample/s | 327.7 µs | 200 |

**~183 MSample/s ≈ 733 MB/s: 92% of the Lane's 800 MB/s source, but only ~61% of
HP1's 1200 MB/s theoretical.** Step 0 removed the cache-maintenance caveat, so
this is genuine hardware, not an artifact.

**Consequence: ~180, not 200, is the ceiling any host can reach through this
DMA.** Any plan quoting 200 is quoting the Lane's output, not what leaves through
the S2MM path. The remaining ~39% of HP1 is DDR efficiency — see
`docs/HOST_SIDE_PLAN.md`.

At the btt14 cap the same method **cannot** resolve a rate (~20 µs of signal
under ~60 µs of spread). Recorded as a limit of the method at that transfer size,
not as a number.

## 5. Defects found

- **`pack_command` masked `burst_len` to 16 bits.** Harmless at btt14 (cap 4,095
  ≪ 65,536); at btt20 a full-cap request would have issued a 65,534-Sample Burst
  and hung waiting for bytes that never arrive. Now raises. Fixed in `c12eec0`.
- **PYNQ 3.0.1 `recvchannel.transferred` reads 0** while `S2MM_LENGTH` is
  correct. Driver reads the register.
- **Polling `idle` races**: a not-yet-started transfer reports idle, so the wait
  returns immediately and the sweep under-measures. Now waits on the `DMASR`
  IOC_Irq edge.
- **The tracked `vivado/design_1_wrapper.bit` was pre-refactor** (2026-03-25).
  It loads fine and produces plausible wrong Samples on a 32-bit stream. Deleted.

## 6. Not measured

- HP1's 1200 MB/s ceiling — unmeasurable with an 800 MB/s source.
- Word-level correctness for the long tkeep Commands (`burst_len` ≥ 100).
- Anything about `c_s2mm_burst_size` > 16 — the DDR-efficiency lever, untested
  at the time of writing.
- The Zybo's clock is wrong (stamps 2022); CSV `captured` timestamps are not
  trustworthy. Manifest tag and git SHA are.

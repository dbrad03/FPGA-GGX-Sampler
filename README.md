# FPGA GGX VNDF Sampler

A hardware pipeline that generates GGX Visible Normal Distribution Function (VNDF) importance samples on a Zynq-7020, streaming microfacet half-vectors to a downstream renderer over AXI DMA.

**197.0 MSample/s measured end to end on silicon**, at a true 200 MHz, bit-identical to a double-precision golden model.

![Block Diagram](block_diagram.png)

## Status

| | value | source |
|---|---|---|
| Datapath clock | **200.000 MHz** (infra 125.000 MHz) | `deploy/ggx_2clk_125_200_f200.json` |
| WNS, in context | **+0.107 ns**, TNS 0.000, **0 failing endpoints** of 77,980 | `Performance_Explore` routed timing summary |
| Throughput, end to end | **197.0 MSample/s** (332.68 µs at n=65,536) | `sw/c/ggx_bench.c`, host duty cycle 98.5% |
| Lane throughput | 1 Sample/clock, II=1 exactly | `sim/test_lane_ii.py` |
| Correctness | bit-identical across 480 Samples, negative control fails | `sim/baselines/ggx_control_oct32.txt` |
| **Soak** | **24.00 h · 1,149,427 Bursts · 551,724,960 Samples · 0 mismatches** | `sw/results/soak__ggx_2clk_125_200_f200__200MHz.summary.txt` |
| Board | Zybo Z7-20 (`xc7z020clg400-1`), PYNQ 3.0 | |

The soak is the empirical counterpart to that +0.107 ns: static timing analysis is a *model* signed off at a worst-case corner, and 2.1% margin on a 5 ns period is thin enough to be worth testing against real silicon at real temperature. Every one of the 1,149,427 Bursts was compared against the golden baseline; die temperature stayed between 46.51 and 49.46 °C, and the clock dividers were re-read every iteration and reported 200.0/125.0 MHz on every row.

Resource usage is for the **whole system** — one Lane plus the AXI DMA and PS infrastructure — routed in context, not an out-of-context estimate:

| resource | used | available | % |
|---|---:|---:|---:|
| DSP48E1 | **79** | 220 | 35.9 |
| Slice LUT | 12,265 | 53,200 | 23.1 |
| Slice Register | 24,531 | 106,400 | 23.1 |
| **Slice** | **6,323** | 13,300 | **47.5** |
| Block RAM tile | 10 | 140 | 7.1 |

Read the Slice row rather than the LUT row: the design is spread, so 23% of LUTs occupy 48% of slices. Slice occupancy — not DSP — is what runs out first when scaling this design (see [ADR-0004](docs/adr/0004-one-lane-and-a-bvh-engine-not-five-lanes.md)).

## How it got there

Closure was measured **in context** at every step — inside the block design with the PS and the AXI DMA, never out of context — and always best-of-sweep across implementation strategies, because the strategy spread on a single netlist is 0.307 ns and will otherwise manufacture a result.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/report/figures/fig2_timing_closure-dark.svg">
  <img alt="In-context worst negative slack by step: -2.083, -0.650, +0.035, +0.076, +0.107 ns" src="docs/report/figures/fig2_timing_closure.svg">
</picture>

The last step was not an RTL change at all. Throughput sat at 164.4 MSample/s against an expected 200, and the gap was blamed on the memory system until the datapath clock was swept: the measured rate tracks the clock at exactly 1.000 Sample per cycle across 100–200 MHz, which is not what a bandwidth-bound design does. The board's IO PLL boots at 1000 MHz where Vivado modeled 1200, so every fabric clock ran at 0.8333× and the "200 MHz" datapath had been 166.667 MHz for the entire campaign. Fixing the model was worth **+19.8%** end to end.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/report/figures/fig1_clock_discovery-dark.svg">
  <img alt="Measured end-to-end rate against datapath clock, tracking 1.000 Sample per clock from 100 to 200 MHz" src="docs/report/figures/fig1_clock_discovery.svg">
</picture>

Figures are generated from the tracked CSVs by [`docs/report/figures/make_figures.py`](docs/report/figures/make_figures.py).

## Overview

GGX VNDF sampling generates microfacet half-vectors for physically based rendering. Each sample needs a Sobol quasi-random draw, Owen scrambling, trigonometric evaluation and vector normalization — enough arithmetic to bottleneck a renderer when run on a CPU.

This design implements the full sampling pipeline as an AXI4-Stream accelerator. The PS sends a 3-beat command over AXI DMA; the PL streams back N octahedrally-encoded half-vectors, two per 64-bit beat.

Vocabulary — Command, Burst, Sample, Lane, per-burst vs per-sample — is fixed in [`CONTEXT.md`](CONTEXT.md) and used consistently across the RTL, the tests and the docs.

## Interfaces

### Command (MM2S → PL)

Three 64-bit beats, TLAST on the last:

| Beat | Contents |
|------|----------|
| 0 | `{start_index[15:0], burst_len[15:0], seed_base[31:0]}` |
| 1 | `{view_y[31:0], view_x[31:0]}` |
| 2 | `{alpha[31:0], view_z[31:0]}` |

One Command produces `burst_len + 1` Samples, taken from the Sobol sequence starting at `start_index` (wrapping at 65,536). A pixel that wants one Sample per frame can send the frame number here and keep its own sequence going.

A **matte Command** is beat 0 alone, with TLAST. It means the view on the normal and alpha 1, whose Samples are cosine distributed. It needs no event basis, so one can follow another every `burst_len + 2` cycles, and none waits for the 31 below. Both features need a bitstream built from `path-tracer` or later; older ones drop a one-beat Command.

Commands overlap: one Command occupies the Lane for `max(burst_len + 1, 17)` cycles, and the first Sample of an idle Lane follows its Command by about 351. The 17 is how often the folded inverse square root takes a value. (Simulated; bitstreams built before `55b74ed` take about 440 cycles plus the Burst.)

### Output (PL → S2MM)

**Oct32**: each Sample is 32 bits — a direction projected onto an octahedron and stored as two 16-bit fields. Octahedral encoding is exactly scale-invariant (`oct(c·v) == oct(v)` for `c > 0`), which is what allows the per-sample L2 normalize to be deleted entirely ([ADR-0001](docs/adr/0001-octahedral-output-deletes-the-per-sample-normalize.md)).

Two Samples are packed per 64-bit beat:

```
Beat            : {Sample 2k+1 [31:0], Sample 2k [31:0]}   tkeep = 8'hFF
Final beat, odd : {32'b0,              Sample N-1 [31:0]}  tkeep = 8'h0F
```

An odd Sample count ends on a **partial beat** rather than a padded one, so the host reads back exactly `4·(burst_len+1)` bytes. This was decided by reading the DataMover's VHDL and has been confirmed on silicon down to `burst_len=0` → 1 Sample → 4 bytes.

At 4 B/Sample and 200 MHz the Lane produces 800 MB/s; the packed 64-bit stream sinks 1200 MB/s, so the stream is not the binding constraint.

## Pipeline

Top level is `axis_ggx_control`, wrapped for DMA by `axis_ggx_control_dma_wrapper`.

The key structural axis is **per-burst vs per-sample**. Per-burst work is computed once per Command and reused by every Sample, so its latency is nearly free and it may be folded into a sequential engine, as long as that engine finishes within the 84-cycle Command interval. Per-sample work must sustain one result per clock forever.

```
u_basis, u_unstretch (per-burst)  →  u_sampler  →  u_projected_area  →  u_reproject_normalize  →  oct32
                                     └──────────────── per-sample, II=1 ────────────────────┘
```

| Module | Role |
|--------|------|
| `axis_ggx_control` | Top level: parses and dispatches Commands, and hands each stage the basis of the Command it is working on |
| `axis_ggx_event_basis` | **Per-burst**: orthonormal frame {Vh, T1, T2} from the view direction and alpha |
| `axis_ggx_basis_unstretch` | **Per-burst**: scales the basis by alpha, which makes every Sample the GGX half-vector rather than the stretched-space normal |
| `axis_pre_ggx_sampler` | **Per-sample**: stateless Sobol 2D + nested uniform scrambling → (u1, u2) |
| `axis_ggx_projected_area` | **Per-sample**: blend coefficients (t1, t2) from u1, u2, Vh_z, alpha |
| `axis_ggx_reproject_normalize` | **Per-sample**: reprojects the sample into world space |
| `axis_oct32_encode` | **Per-sample**: octahedral encode, 96 → 32 bits. No DSPs and no BRAM, both deliberate |
| `axis_sobol2d_stateless` | Gray-code Sobol sequence, random-access, no state |
| `axis_nested_uniform_scramble` | Owen-like nested uniform scrambling (Laine-Karras) |
| `axis_hash_combine_2d` | Seed/index hash feeding the scramble |
| `axis_fixed_inv_sqrt_folded` | **Folded** inverse square root: one small datapath reused across iterations. Used for per-burst work only |
| `axis_fixed_inv_sqrt_nodsp` | Fully pipelined inverse square root — sqrt then divide, no DSPs |
| `axis_fixed_sqrt` | Non-restoring square-root recurrence, `SIG_BITS=24` |
| `axis_fixed_div` | Non-restoring long division, Q7.25, each step split into SUB and SELECT stages |
| `axis_fixed_norm3` | 3D normalization; `FOLD_INVSQRT` selects the folded or pipelined engine |
| `axis_trig_lut` | Trigonometric ROM |
| `axis_fifo_2deep` | Registered-ready elastic buffer — a **Cut** in a ready chain ([ADR-0003](docs/adr/0003-ready-is-registered-at-core-inputs.md)) |
| `axis_skid_buffer` | 1-entry skid buffer. Note its ready is still combinational, so it is *not* a Cut |

### Fixed-point formats

- **Q1.31 signed** — unit-vector quantities
- **UQ0.32 unsigned** — random variables, alpha, sqrt arguments
- **Q7.25** — divider and inverse-square-root output
- **Q2.41 / Q8.34** — narrowed multiply products (see below)

Multiplies are quantized so each product fits **one DSP48E1**. A full 32×32 signed multiply is a 4-DSP cascade whose A→PCOUT delay is 4.21 ns at *zero* logic levels — it cannot be pipelined under a 5 ns period, so it must be narrowed rather than retimed. Truncating operands to ≤18b × ≤25b takes the design from 196 DSPs to 79.

Narrowing uses **round-half-up**, not bit-slicing. Plain truncation biases toward −∞, and a systematic bias does *not* average out under Monte Carlo integration the way noise does. Hash constant multiplies are the exception and are **never** narrowed — every input bit must reach every output bit, or sample placement itself is biased; those are done as a bit-exact 16-bit split instead.

## Verification

The accuracy gate is **mean signed error** (`< 8e-6`), not maximum absolute error. Max error is structurally blind to bias, which is the failure mode fixed-point narrowing actually produces.

Separately, a **stream-integrity gate** checks that the Sample sequence is right — right values, right order, right Burst boundaries — computed entirely offline from the Command list, with no DUT signal contributing. This exists because the earlier integration test built its expectations from a monitor tapping *inside* the DUT and therefore could not see sampler corruption at all; a real TDATA/TVALID skew bug sat underneath a green suite. The gate is demonstrated to fail on a ±1 sideband perturbation while the accuracy gate still passes.

Run from `sim/`, in a venv with cocotb 1.9.2 and Icarus Verilog:

```bash
python sim/gen_roms.py          # required first: a missing ROM does not error, it silently
                                # constant-folds the trig LUT away and reports better timing

cd sim/
python test_fixed_sqrt.py
python test_fixed_inv_sqrt_nodsp.py
python test_fixed_inv_sqrt_folded.py
python test_ggx_event_basis.py
python test_ggx_reproject_normalize.py
python test_integration_dual.py   # per-index sampler scoreboard
python test_ggx_control.py        # bias gate + stream-integrity gate
```

Regression harness — records measurements rather than re-transcribing them:

```bash
python sim/harness.py pnr             # place & route, append a row to sim/timing_history.csv
python sim/harness.py baseline check  # compare Lane output word-for-word to the golden baseline
```

See [`docs/harness.md`](docs/harness.md).

## Building and running on hardware

Full runbook: [`docs/BOARD_BRINGUP.md`](docs/BOARD_BRINGUP.md).

```bash
# Block design + implementation
vivado -mode batch -source vivado/build_bd_project_2clk.tcl
vivado -mode batch -source vivado/run_bd_impl.tcl -tclargs <proj> Performance_Explore

# Bitstream + manifest
vivado -mode batch -source vivado/write_bitstream.tcl -tclargs <proj> Performance_Explore

# On the board
./sw/load_overlay.sh deploy/ggx_2clk_125_200_f200.bit
python sw/ggx_correctness.py    # golden-baseline comparison, with a negative control
python sw/ggx_c_bench.py        # C datapath benchmark
```

**Always re-sweep the implementation strategy after any RTL or block-design edit**, and quote best-of-sweep against best-of-sweep. On this design the winning strategy belongs to the *netlist*, not the design — measured five times, and the winner changed every time. The spread across strategies is roughly ±0.14 ns, larger than most individual RTL changes.

Every board number carries its bitstream manifest (`deploy/<tag>.json`), stamped into each result row.

## Repository structure

```
hdl/                SystemVerilog/Verilog RTL
sim/                cocotb testbenches, golden models, the regression harness
  baselines/          tracked golden output
  timing_history.csv  the tracked record of every P&R measurement
sw/                 host-side drivers and measurement scripts
  c/                  the C datapath (5.18 µs/transfer vs ~450 µs in Python)
  results/            board measurements, one file per (measurement, bitstream tag)
vivado/             block-design and implementation Tcl
deploy/             bitstream manifests (.bit/.hwh are gitignored, regenerate them)
docs/               plans, ADRs, validation records, board runbook
CONTEXT.md          the project's domain glossary
```

## Write-ups

- **[From 100 MHz in Simulation to 200 MHz on Silicon](docs/report/ggx_silicon_report.pdf)** — the engineering report covering everything in this repository: the DSP reduction, the fold, octahedral encoding, the verification gap, timing closure in context, the host-side fix, the clock discovery, silicon validation and scaling limits. Source in [`docs/report/`](docs/report/).
- [`FPGA_GGX_VNDF_Report.pdf`](FPGA_GGX_VNDF_Report.pdf) — the original class report (March 2026), describing the 100 MHz / 196 DSP design verified in simulation.

## Design notes

Architectural decisions with their reasoning and their measured outcomes — including the ones that did not work — are in [`docs/adr/`](docs/adr/). `docs/handoff.md` is the long-form engineering log: every timing measurement, every regression, and the corrections to claims that turned out to be wrong.

Three results worth pulling out:

- **Out-of-context closure is not in-context closure.** The same RTL measured −0.097 ns out of context and −2.083 ns inside a block design with the PS and DMA, with 15,643 failing endpoints against 4. OOC timing on this design is badly optimistic and was never trusted as a proxy.
- **The host was the bottleneck long before the fabric was.** ~450 µs of Python per transfer held duty cycle at 43%. A C datapath against the same mmap'd registers cut the fixed cost to 5.18 µs — 87× — and duty cycle to 98.5%.
- **The PL ran at 166.667 MHz for months while every tool reported 200.** The board's IO PLL boots at 1000 MHz from the SD image's FSBL, not the 1200 MHz Vivado's PS7 preset models, so every FCLK landed at 0.8333×. The apparent "45% DDR inefficiency" was the ratio between a real clock and an assumed one. Fixing the model was +19.8% end to end with no RTL change.

## References

- Heitz, E. (2018). *Sampling the GGX Distribution of Visible Normals.* JCGT 7(4).
- Joe, S. & Kuo, F.Y. (2008). *Constructing Sobol Sequences with Better Two-Dimensional Projections.* SIAM J. Sci. Comput. 30(5).
- Burley, B. (2020). *Practical Hash-Based Owen Scrambling.* JCGT 9(4).
- Keller, A. (2013). *Quasi-Monte Carlo Image Synthesis in a Nutshell.*

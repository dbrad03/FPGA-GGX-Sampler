# Roadmap — parked work

Long-term intent for the project. **None of this is current work.**

> ## RECONCILED 2026-08-12 — the Lane exists, the numbers were re-derived, and they do not support five Lanes.
>
> This file said its numbers should be re-derived once a closed Lane existed. It
> does now (+0.107 ns in context, 197.0 MSample/s on silicon), so they were.
>
> **The multi-lane section below is superseded by
> [ADR-0004](../adr/0004-one-lane-and-a-bvh-engine-not-five-lanes.md).** Two
> corrections in particular:
>
> - **A Lane is 79 DSP, not 85.** Five is 395 against 220 available. Four does
>   fit on DSP, but its winning mix uses 220/220 — nothing left for a BVH engine.
> - **The binding resource is SLICE, not DSP, and this file never modelled it.**
>   The measured two-Lane build sits at **86.9% slice occupancy** while DSP is at
>   71.8% and BRAM at 14.3%. The design is spread: 23% of LUTs occupy 48% of
>   slices at one Lane. The "3-way bin-pack over DSP/LUT/BRAM" framing below is
>   the wrong axis set.
>
> The deeper reason multi-Lane is parked is not resource fit at all: one Lane
> already oversupplies a BVH traversal unit by 20-60x, so a second Lane doubles a
> supply that is not scarce. See [BVH_SCOPING.md](../BVH_SCOPING.md) section 3.
>
> The bandwidth and BVH sections below still stand, and `BVH_SCOPING.md`
> supersedes the BVH section with measured free-resource numbers.

The plan that got here was [REFACTOR_PLAN.md](./REFACTOR_PLAN.md): close one Lane at 200 MHz.

Octahedral encoding used to live here as a bandwidth feature. It has moved into the current plan as a
timing lever — see [ADR-0001](../adr/0001-octahedral-output-deletes-the-per-sample-normalize.md).

Vocabulary follows [CONTEXT.md](../../CONTEXT.md).

---

## System vision

```mermaid
graph TD
    subgraph PS[Zynq PS - Cortex-A9]
        Driver[DMA driver]
    end

    subgraph PL[Zynq PL - 200 MHz]
        AXI_DMA[AXI DMA]
        Control[Shared FSM and event basis generation]
        Lanes[Sample lanes 0..N]
        OctEnc[Oct32 encode]
        RayGen[Ray generation]
        BVH[BVH traversal]
        Tri[Moller-Trumbore intersection]
        Cache[BVH node cache in BRAM]
    end

    DDR[(DDR3 - scene data and output buffers)]

    Driver --> AXI_DMA
    AXI_DMA --> Control --> Lanes --> OctEnc --> AXI_DMA --> DDR
    OctEnc --> RayGen --> BVH
    BVH <--> Cache
    BVH --> Tri
    DDR <--> BVH
```

---

## Multi-lane expansion — SUPERSEDED by ADR-0004, see the banner at the top

Target: **5 Lanes at 200 MHz = 1.0 Gsample/s.**

This is a **3-way bin-pack** over the xc7z020's DSP (220), LUT (53k) and BRAM (140) budgets, not a
simple replication. A single Lane currently sits at 85 DSP, so five identical Lanes do not fit on the
DSP axis alone — the Lanes may need to be **heterogeneous**, some DSP-based and some DSP-free fabric,
chosen to balance across the device's resource columns rather than to minimize any one number.

Open questions, all of which need post-closure data:

- What does one closed Lane actually cost on each of the three axes? Every number predating closure is
  stale, and the octahedral change removes the largest block in the design.
- Is the Per-burst event basis stage shared across Lanes or replicated per Lane? Sharing saves a lot
  (it is already Folded and sequential) but creates a fan-out and a scheduling problem.
- Does the shared FSM's index counter widen to stride by the Lane count, or does each Lane carry its
  own index generator?
- How do Lane outputs merge — a single wide bus, or a packing FIFO?

## Bandwidth budget

The Zynq-7020's DDR3 bus is ~4.26 GB/s. At 1 Gsample/s:

| Output format | Bytes/Sample | Bandwidth | Fits? |
| :--- | ---: | ---: | :--- |
| 96-bit vector padded to 128 | 16 | 16 GB/s | No |
| Oct32 (2×16b) | 4 | 4 GB/s | Marginal — contends with BVH traffic |
| Oct16 (2×8b) | 2 | 2 GB/s | Yes |

Oct32 is the width chosen for accuracy reasons (ADR-0001) and is *marginal* at five Lanes once the BVH
engine is also reading DDR3. If bandwidth turns out to be the binding constraint at full Lane count,
the options are to revisit the field width with measured distribution data, to consume Samples
directly in the PL rather than round-tripping through DDR3, or to run fewer Lanes.

## Zybo Z7-20 bring-up — DONE, see `docs/BOARD_BRINGUP.md` and `docs/validation/`

The tracked `vivado/design_1_wrapper.bit` is the **old pre-refactor design** and is not evidence of
anything current. *(It has since been deleted; `deploy/<tag>.bit` plus its `.json` manifest replaced
it, and the `.bit`/`.hwh` are gitignored — regenerate with `vivado/write_bitstream.tcl`.)* The block design **is** scripted now: `vivado/build_bd_project.tcl` (added
`0fd8f6e`) creates the PS7 + AXI DMA + wrapper system on `xc7z020clg400-1` at 200 MHz and has been
built and implemented.

- Host software: PYNQ Overlay first for fastest iteration; a bare-metal Vitis application using
  `xaxidma.h` if the overhead matters.
- **In-context timing closure is a separate milestone from OOC closure** and is worse — measured at
  `4a507af`: WNS −2.083 in context against −0.097 OOC for the same RTL, with 15,643 failing endpoints
  against 4. Two independent causes, the datapath being spread (see `vivado/FLOORPLAN_GUIDE.md`) and
  the AXI infrastructure not making 200 MHz on a −1 part.

## BVH ray tracing engine

Consume Samples directly in the PL instead of writing them to DDR3.

```
[ Sample lanes ] -> [ Oct32 ] -> [ Ray generation ] -> [ BVH traversal ] <-> [ BRAM node cache ]
                                                              |
                                                              v
                                                   [ Moller-Trumbore ] -> [ Shading ]
```

- Scene BVH and triangle data in DDR3, reached over AXI HP.
- Traversal FSM performing ray-box tests against bounding-box nodes.
- Use leftover BRAM (~500 KB) as a read-only cache for the top 3–4 levels of the tree.
- Pipelined Möller-Trumbore intersection on leaf hits; hit distance and normal feed a shading stage
  that uses the GGX Sample.

Risk worth recording now: the sampler and the BVH engine contend for both DDR3 bandwidth and the same
three PL resource budgets. The bin-pack in the multi-lane section is really a bin-pack over
*everything on the die*, and Lane count is the variable most likely to give.

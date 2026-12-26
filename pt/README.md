# pt: the live path tracer, as a software model

What the FPGA path tracer should draw, before any of it is RTL: 640 x 360, a scene
that fits in on-chip memory, one path per pixel per frame, three rays at most.

    P=/path/to/python-with-numpy-and-vtk
    $P pt/scene.py seven_open.glb pt/assets/seven_5000.pts --tris 5000
    make -C pt
    pt/preview --scene pt/assets/seven_5000.pts --spp 1,16,256 --out pt/out/hw
    pt/preview --scene pt/assets/seven_5000.pts --check 400000

The scene comes from a private project, so `assets/` and `out/` are not tracked.

## What is exact

`--arith hw` (the default) runs the box test the RTL is already checked against
(`bvh/quant.hpp`) and `tri.hpp`, the integer model `hdl/axis_bvh_tri.sv` and
`axis_bvh_tri_div.sv` match bit for bit. Values stored or passed between blocks are rounded to their planned
widths. Shading arithmetic is still double, ray setup's clip to the scene box is
double, and the sampler is its reference formula plus the Oct32 rounding. So a
frame cannot yet be compared bit for bit with hardware.

## Measured, 2026-12-26, `seven_open` cut from 19,216 to 4,998 triangles

Default view at distance 5.6; nothing here is a hardware measurement.

| | |
|---|---|
| node pairs | 1,654 (4,096 planned) |
| deepest stack | 13 |
| rays per frame | 430,000, of which 206,000 miss the scene box |
| per ray that enters it | 13.5 box steps, 9.8 triangle tests |
| Commands per frame | 202,000, of which 73,000 are matte |

**Least possible time per frame, by block:**

| block | ms |
|---|---|
| box test, 1 step a clock at 150 MHz | 20 |
| triangle test, 1 a clock at 150 MHz | 15 |
| sampler, 84 cycles a Command at 200 MHz, the clock then planned | **85** |
| sampler, if matte Commands skipped the basis (5 cycles, assumed) | 56 |

The sampler's Command interval is the bottleneck, not ray tracing. 85 ms is 11.8
frames a second before any other loss. **Matte Commands and the start index are now in
the RTL (simulated).** A matte Command takes 2 cycles and none at all between glossy
ones, so the 129,000 glossy ones set the floor: 54 ms at 200 MHz and 65 ms, 15 frames a
second, at 166.667 MHz, the target since. A path tracer asks for one Sample per
Command, the case the Lane is worst at.

**Triangle test, now RTL** (`hdl/axis_bvh_tri.sv`, simulated): 24 multiplies, each
meant for one DSP48E1; `BVH_SCOPING.md` allowed 20. One test a clock. About 100,000
tests a frame pass, so a serial divider at 27 clocks each is enough: 16 ms at
166.667 MHz. No triangle edge may span more than about 0.4 of the scene, which the
loader checks.
Operands at 17 fractional bits, p and q at 25. Over 400,000 rays the traversal lost
no hit. Against double precision 5 of 212,308 hits were missed, 30 were extra and
100 landed more than 1 mm away.

**Sobol start index:** every Burst starts at index 0 today, so a pixel can only
change its seed from frame to frame. Continuing the sequence instead (`--sequence
index`, the default, against `hash`) needs this many fewer paths for equal noise:

| paths per pixel | 1 | 4 | 16 | 64 | 256 |
|---|---|---|---|---|---|
| saving | 1.0x | 1.3x | 1.5x | 2.2x | 2.0x |

RMS error against 4,096 paths per pixel.

## Where to spend the paths

`--allocate` gives each frame the same number of paths and chooses who gets them:
`even`, `noise` (8 x 8 tiles whose samples still vary) or `hero` (only pixels showing
the model, a perfect mask of the subject). Equal paths is not equal time, because a
sky pixel sends no Command, so this compares at equal Command time, glossy Commands
at 84 cycles and matte ones free. RMS error as displayed, against 3,000 paths per
pixel, default view:

| time | whole frame: even / noise / hero | robot only: even / noise / hero |
|---|---|---|
| 400 ms | .081 / .077 / .112 | .149 / .131 / .114 |
| 800 ms | .054 / .053 / .106 | .107 / .093 / .073 |
| 1600 ms | .036 / .035 / .103 | .070 / .066 / .052 |

Following the noise barely helps the frame: the sky it saves on was already nearly
free. Favouring the subject cuts its error by about a quarter to a third, and leaves the rest
of the frame as it was after one path, so it should be a weight and not a mask. The
mask costs nothing: the first hit already says which object a pixel shows.

### Weights chosen by a language model

A weight per part of the scene, picked once by a model that looks at a picture of it
(`importance.py` makes the picture and the prompt), then indexed by the part each
pixel shows. Nothing runs per frame but a table lookup. `spend.py` compares, at equal
hardware time: the slowest of box test, triangle test and sampler, all at 166.667 MHz.
`hand` is the control, "robot 4, everything else 1", with no model asked. RMS error as
displayed, one view:

| rule | ms a frame | time | frame | robot | head | feathers | background |
|---|---|---|---|---|---|---|---|
| even | 60 | 500 | 0.079 | 0.146 | 0.134 | 0.148 | 0.055 |
| noise | 91 | 500 | 0.075 | 0.128 | 0.095 | 0.132 | 0.058 |
| hand | 90 | 500 | 0.090 | 0.112 | 0.101 | 0.114 | 0.084 |
| hand x noise | 120 | 500 | 0.095 | 0.108 | 0.079 | 0.112 | 0.092 |
| llm | 85 | 500 | 0.084 | 0.121 | 0.072 | 0.126 | 0.073 |
| llm x noise | 113 | 500 | 0.088 | 0.116 | 0.061 | 0.122 | 0.081 |
| even | 60 | 2000 | 0.035 | 0.069 | 0.065 | 0.069 | 0.022 |
| noise | 91 | 2000 | 0.035 | 0.064 | 0.051 | 0.066 | 0.024 |
| hand | 90 | 2000 | 0.040 | 0.053 | 0.053 | 0.053 | 0.037 |
| hand x noise | 120 | 2000 | 0.047 | 0.054 | 0.045 | 0.055 | 0.046 |
| llm | 85 | 2000 | 0.037 | 0.059 | 0.043 | 0.060 | 0.031 |
| llm x noise | 113 | 2000 | 0.041 | 0.058 | 0.036 | 0.060 | 0.036 |

The model's weights with the noise measure cut the head's error by 45 to 55% against
even. The whole frame gets 11 to 17% worse, because the background pays. The gain over
`hand` is on the head, and comes from giving the head its own weight; a person who
knew which of 36 unnamed parts was the head could write the same line. The answer was
given by Claude in the session that built this and was not tuned afterwards.

## Known gaps

- One path per pixel is heavily speckled while the camera moves.
- The head's face texture is not carried over; materials are set in `preview.cpp`.
- The floor's roughness pattern uses sines; hardware would need a small table.
- Paths that run out of bounces add a constant, not the light they would gather.
- hw frames are 1% darker than ref at 256 paths. Not traced; the 64 x 64 sky map
  is the likely cause.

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
(`bvh/quant.hpp`) and `tri.hpp`, an integer model of a triangle test that is not
built yet. Values stored or passed between blocks are rounded to their planned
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
| sampler, 84 cycles a Command at 200 MHz | **85** |
| sampler, if matte Commands skipped the basis (5 cycles, assumed) | 56 |

The sampler's Command interval is the bottleneck, not ray tracing. 85 ms is 11.8
frames a second before any other loss. A path tracer asks for one Sample per
Command, the case the Lane is worst at.

**Triangle test:** 24 multiplies, each one DSP48E1; `BVH_SCOPING.md` allowed 20.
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

## Known gaps

- One path per pixel is heavily speckled while the camera moves.
- The head's face texture is not carried over; materials are set in `preview.cpp`.
- The floor's roughness pattern uses sines; hardware would need a small table.
- Paths that run out of bounces add a constant, not the light they would gather.
- hw frames are 1% darker than ref at 256 paths. Not traced; the 64 x 64 sky map
  is the likely cause.

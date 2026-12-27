# pt: the live path tracer, as a software model

What the FPGA path tracer should draw, before any of it is RTL: 640 x 360, a scene
that fits in on-chip memory, one path per pixel per frame, three rays at most.

    P=/path/to/python-with-numpy-and-vtk
    $P pt/scene.py seven_open.glb pt/assets/seven_5000.pts --tris 5000
    python pt/face.py pt/assets/seven_5000.pts pt/assets/seven_face.pts       the face, cut in
    make -C pt
    pt/preview --scene pt/assets/seven_face.pts --spp 1,16,256 --out pt/out/hw
    pt/preview --scene pt/assets/seven_face.pts --check 400000

Seven comes from [metal-wingsuit](https://github.com/dbrad03/metal-wingsuit): `seven_open.glb` is in its
`farline/out/`. The finished scene, `assets/seven_face.*`, is kept here, so the last two lines work
without the first two. Everything else in `assets/` and `out/` is not tracked.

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

**Least possible time per frame at 166.667 MHz, one turn around the model:**

| block | ms |
|---|---|
| box test, 1 step a clock | **12** |
| triangle test, 1 a clock | 9 |
| two dividers for tests that pass, 27 clocks each | 8 |
| sampler, 17 clocks a glossy Command, matte ones riding along | 11.5 |

These run side by side, so the slowest sets the floor. The goal is 45 frames a second
at least and 60 if possible.

**The whole tracer, simulated** (`hdl/pt_core.sv`, `sim/test_pt_core.py`): a 640 x 360
frame, every path the same as `preview` to the bit, in 2.72 million cycles. That is 16.3
ms or 61 frames a second at 166.667 MHz, with nothing outside holding it up yet. The
order of the pixels matters:

| paths in flight, rays in the traversal unit | raster order | 16 pixels at a time from all over |
|---|---|---|
| 128, 64 | 22.4 ms | **16.3 ms** |
| 256, 64 | 21.1 | 15.7 |
| 256, 128 | 20.1 | 15.2 |

Placed and routed alone it meets that clock by 0.066 ns, with 140 of 220 DSPs, 60% of
the LUTs and 102.5 of 140 block RAMs.

This is the default view. Closer ones cost more: 57 ms on paper at a third of the
distance. The live rule below keeps the frame time and gives such a view fewer paths,
about a quarter of one per pixel, which is noisy but readable.

The sampler was the bottleneck at 85 ms, then taking 84 cycles for every Command at
200 MHz. Matte Commands, which need no basis, and a faster basis changed that.

**Traversal unit, now RTL** (`hdl/axis_bvh_traverse.sv`, simulated): 64 rays in
flight, two boxes a clock, two dividers. On 1,902 rays from a real frame it gives
`trace_hw`'s answers bit for bit, in the same number of steps, at 13.7 cycles a ray
with the box test 96% busy. So the 12 ms above is close to what it does.

**Triangle test, now RTL** (`hdl/axis_bvh_tri.sv`, simulated): 24 multiplies, each
meant for one DSP48E1; `BVH_SCOPING.md` allowed 20. One test a clock. About 100,000
tests a frame pass, so two serial dividers at 27 clocks each are enough: 8 ms at
166.667 MHz. No triangle edge may span more than about 0.4 of the scene, which the
loader checks.
Operands at 17 fractional bits, p and q at 25. Over 400,000 rays the traversal lost
no hit. Against double precision 5 of 212,308 hits were missed, 30 were extra and
100 landed more than 1 mm away.

**Ray setup and shading, in integers** (`shade_q.hpp`), now RTL, below: in `hw` mode a path is integers from the camera ray to the light it adds, except the sampler's own
formula. Every divide and square root is a 1,024-entry table and one multiply. Every
product fits one DSP48E1, or two for the scene-box clip and the floor's distance;
`make -C pt widths` builds a copy that stops if one does not. 256 paths, against
double precision, RMS as displayed:

| | mean | RMS |
|---|---|---|
| robot | -0.4% | .008 |
| floor | -0.6% | .003 |
| sky | -0.4% | .007 |

Clipping rays to the scene box takes six compares and no slab test, and dropped none
of 53,006 rays that hit.

**Shading, now RTL** (`hdl/pt_ray_setup.sv` and four blocks written by
`hdl/gen/shade.py`, simulated): each bit for bit with `shade_q.hpp` on thousands of
events of a real frame and thousands of made-up ones, noise in every table included.
Paper time is for one path a pixel at 166.667 MHz.

| block | a new one every | asked for, per frame | time |
|---|---|---|---|
| `pt_camera`: a pixel to its ray | 8 clocks | 230,400 paths | 11.1 ms |
| `pt_ray_setup`: 1/d, clip to the scene box | 3 | 416,000 rays | 7.5 |
| `pt_miss`: sky, fog, floor | 5 | 368,000 | 11.0 |
| `pt_hit`: point and normals on a triangle | 12 | 47,000 | 3.4 |
| `pt_aim`: frame for the Command, next origin | 10 | 188,000 | 11.3 |
| `pt_bounce`: Sample to direction and weight | 10 | 188,000 | 11.3 |

`hdl/gen/pipe.py` takes the arithmetic as Python expressions that know their ranges,
shares multipliers between steps and registers what has to wait. The same expressions
run in Python, so a wrong formula and wrong RTL show up apart. To change a block edit
`hdl/gen/shade.py`, run it, then `sim/test_pt_shade.py`.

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
at 84 cycles of 200 MHz, as it then was, and matte ones free. RMS error as displayed, against 3,000 paths per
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
The divider is left out, on the assumption that it gets a second copy.
`hand` is the control, "robot 4, everything else 1", with no model asked. RMS error as
displayed, one view:

| rule | ms a frame | time | frame | robot | head | feathers | background |
|---|---|---|---|---|---|---|---|
| even | 22 | 250 | 0.067 | 0.126 | 0.114 | 0.128 | 0.045 |
| noise | 34 | 250 | 0.064 | 0.111 | 0.079 | 0.115 | 0.048 |
| hand | 33 | 250 | 0.078 | 0.095 | 0.084 | 0.097 | 0.074 |
| hand x noise | 44 | 250 | 0.085 | 0.093 | 0.069 | 0.096 | 0.083 |
| llm | 31 | 250 | 0.072 | 0.105 | 0.064 | 0.109 | 0.062 |
| llm x noise | 42 | 250 | 0.076 | 0.100 | 0.054 | 0.105 | 0.070 |
| even | 22 | 1000 | 0.030 | 0.061 | 0.059 | 0.061 | 0.017 |
| noise | 34 | 1000 | 0.029 | 0.055 | 0.046 | 0.057 | 0.019 |
| hand | 33 | 1000 | 0.035 | 0.049 | 0.047 | 0.049 | 0.031 |
| hand x noise | 44 | 1000 | 0.039 | 0.048 | 0.041 | 0.049 | 0.037 |
| llm | 31 | 1000 | 0.031 | 0.049 | 0.039 | 0.050 | 0.026 |
| llm x noise | 42 | 1000 | 0.034 | 0.050 | 0.032 | 0.052 | 0.030 |

The model's weights with the noise measure cut the head's error by 46 to 53% against
even. The whole frame gets about 13% worse, because the background pays. The gain over
`hand` is on the head, and comes from giving the head its own weight; a person who
knew which of 36 unnamed parts was the head could write the same line. The answer was
given by Claude in the session that built this and was not tuned afterwards.

### The live rule: a time per frame, not a number of paths

The table above gives every frame one path per pixel, and then favouring the robot
makes frames slower. For a steady frame rate `--budget MS` turns that round. Pixels
are walked in order; each adds its part's weight to one accumulator and gets a path
whenever that passes a threshold, and the threshold moves once a frame by how far the
last frame was from its budget. That is an 8-bit table, one adder and one compare,
with no totals and no divide per pixel.

`live.py` scores it with the camera still and turning, each last frame against a
converged double-precision picture, RMS as displayed, mean of three views. 13 ms on
paper is 60 frames a second if stalls take no more than a fifth. `history` is how many
paths a pixel's past may count for at the start of a frame.

| camera | history | rule | slowest frame, ms | frame | robot | head | background |
|---|---|---|---|---|---|---|---|
| still, after 1 s | 4080 | even | 13.1 | .035 | .034 | .037 | .034 |
| | | weights | 13.1 | .039 | .032 | .019 | .039 |
| 0.25 degrees a frame | 3 | even | 13.1 | .086 | .117 | .122 | .079 |
| | | weights | 13.2 | .090 | .114 | .112 | .084 |
| | **7** | even | 13.1 | .074 | .117 | .107 | .066 |
| | | weights | 13.2 | .082 | .109 | .092 | .077 |
| 1 degree a frame | 1 | weights | 13.5 | .122 | .150 | .152 | .117 |
| | **3** | even | 13.1 | .103 | .173 | .153 | .091 |
| | | weights | 13.5 | .115 | .163 | .134 | .108 |
| | 7 | weights | 13.5 | .143 | .211 | .129 | .134 |

- **Weights alone, no noise measure.** An earlier version multiplied them by the noise
  of each tile. It helped the head a little more and nothing else, and would cost a
  memory and two adders per path.
- **A pixel may go a frame without a path** and keep its colour. Insisting on one each
  cost 15 to 16 ms while turning and looked no better.
- **History:** more is cleaner and smears more. 7 paths while the camera turns slowly, 3
  when it turns fast. See below for a past
  that follows the camera, kept on the PC.

**In RTL** (`hdl/pt_frame.sv`, `sim/test_pt_frame.py`), around the core and bit for bit
with `preview`: every pixel's mean, path count and part, and its colour on the screen.
What the pixels keep is 16 bytes each, one stream from DDR and one back in the order the
pixels are taken, so an ordinary DMA does it. The picture leaves as a second stream in
that order, two pixels a beat, and whoever shows it puts it back in rows. 1,024 pixels are
on chip at a time, waiting for their paths. A frame of one path per pixel takes 2.77
million cycles, 16.6 ms or 60 frames a second, 2% more than the core alone, with a memory
that never makes it wait.

## What the PC adds

The chip sends the light of about one path a pixel; `view.html` makes the picture of it,
at no cost to the chip. `follow.py` has the same in numpy and scores it, and
`sim/test_pt_page.py` compares the two in a real browser: within rounding, but for one
pixel in 2,500 on outlines.

**A past that follows the camera.** The page has the triangles, so it can tell what each
pixel shows and where that was a frame ago. While the camera turns the chip keeps no past.
The page looks each point up in its own last picture, drops it if something else was
there, and takes a mean in which the past counts for 4 paths at most. Each picture says
which camera it is from. When the camera stops, the chip keeps its own mean again and the
page's past fades as those paths add up.

**A filter.** Twice, each pixel becomes a mean of 5 x 5 around it, weighed by how alike
the colours are in a slightly blurred copy; narrower the more paths a pixel stands for, in
the end faster than the noise, so a still picture keeps its detail.

**Light, not colours.** The screen's curve clips single noisy paths at white, and a mean of
clipped pictures is wrong (.079 instead of .025 in one view). `pack.py` loads the chip's
tone table with a logarithmic curve instead, in the same 8 bits; that alone costs .002.

RMS as displayed at 13 ms a frame, the scene with its face, in the software model.
"Before" is the chip's own past of 7 or 3 paths and a filter of one width:

| distance, yaw | 0.25 degrees a frame: before, now | 1 degree a frame: before, now | still for a second |
|---|---|---|---|
| 6.3, 24 | .030, **.023** | .040, **.027** | .013 |
| 3.5, 24 | .061, **.035** | .087, **.051** | .022 |
| 2.2, 24 | .087, **.046** | .130, **.075** | .029 |
| 6.3, 114 | .064, **.021** | .114, **.043** | .010 |

A longer past is cleaner on the matte parts, but reflections do not move with the surface
and lag. Telling the filter which part each pixel shows gained a hundredth at most.

## Known gaps

- Materials are set in `preview.cpp`. The tables above were measured before the head had
  its face and the lights soft edges, except those under "What the PC adds".
- Paths that run out of bounces add a constant, not the light they would gather.
- hw frames are 0.5% darker than ref at 256 paths, most of it from the sky map, whose
  texels are wider than the glow on the horizon. At 64 x 64 it was 1.1%.
- The lights in the sky therefore fade out at their edges instead of ending: a hard edge came out
  ragged (.050 against ref from yaw 114, .004 now),
  and the sky goes on below the horizon.

<!-- Written by docs/diagrams/make.py from content.py. Change that, not this. -->
# How it works, in pictures

From the whole system down to the arithmetic. Yellow is memory, teal is the GGX sampler, grey
is where things come in or leave. Open [diagrams/index.html](diagrams/index.html) from a copy of this
repository to click from block to block.

- [The whole system](#the-whole-system): [the whole system](#system), [between the PC and the board](#link), [what the PC adds](#viewer)
- [A frame](#a-frame): [registers and memory ports](#ports), [the frame controller](#frame), [mean and colour](#blend)
- [The path tracer](#the-path-tracer): [the path tracer](#core), [making rays](#rays), [the triangle search](#search), [box and triangle tests](#tests), [a ray that meets a triangle](#hit), [a ray that meets nothing](#miss), [asking for a sample](#aim), [from sample to next ray](#bounce)
- [The GGX sampler](#the-ggx-sampler): [the GGX sampler](#lane), [random numbers](#numbers), [the basis, once for each command](#basis), [from two numbers to a sample](#samples)

## The whole system

<a id="system"></a>

**The PC steers and draws, the processor keeps frames going, the FPGA traces the light.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/system-dark.svg">
  <img alt="The PC steers and draws, the processor keeps frames going, the FPGA traces the light." src="diagrams/svg/system.svg">
</picture>

Every pixel's running mean lives in the board's DDR memory. A frame streams it through the FPGA once, adds about one new path a pixel, and streams it back. The robot itself sits in memory inside the FPGA.

*In pt/, sw/pt_server.py, hdl/pt_top.v.*

Look inside: [What the PC adds](#viewer), [Between the PC and the board](#link), [Registers and memory ports](#ports), [The frame controller](#frame), [The path tracer](#core), [The GGX sampler](#lane).

<a id="link"></a>

### Between the PC and the board

**Tracing never waits for the network: a slow link skips pictures, not frames.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/link-dark.svg">
  <img alt="Tracing never waits for the network: a slow link skips pictures, not frames." src="diagrams/svg/link.svg">
</picture>

Two threads share three picture buffers. One is being drawn, one is being sent, one is the newest. Only pixels that changed since the last picture sent go over the wire: 20 to 42% of them at 13 ms a frame. Each picture carries back the camera it was drawn from.

*In pt/view.py, pt/board.py, sw/pt_server.py.*

<a id="viewer"></a>

### What the PC adds

**The page draws the same triangles, so it knows where every point was a moment ago.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/viewer-dark.svg">
  <img alt="The page draws the same triangles, so it knows where every point was a moment ago." src="diagrams/svg/viewer.svg">
</picture>

While the camera turns, the page looks each point up in its own last picture and mixes it with the new light. The past counts for 4 paths at most. Once the camera stops, the chip keeps the mean and the page's past fades. The filter narrows as paths add up, so a still picture keeps its detail.

*In pt/view.html, checked against pt/follow.py.*

## A frame

<a id="ports"></a>

### Registers and memory ports

**The state is read and written back in place on one memory port; the picture leaves on another.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/ports-dark.svg">
  <img alt="The state is read and written back in place on one memory port; the picture leaves on another." src="diagrams/svg/ports.svg">
</picture>

No DMA block: the bursts go straight to the processor's HP ports. The state is 16 bytes a pixel and the picture 4. The scene, tables, materials and camera all enter as 212-bit words through one host port.

*In hdl/pt_axi.sv, hdl/axi_burst.sv.*

Look inside: [The frame controller](#frame).

<a id="frame"></a>

### The frame controller

**One stream of pixels in and one out, in the same order, while paths come back in any order.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/frame-dark.svg">
  <img alt="One stream of pixels in and one out, in the same order, while paths come back in any order." src="diagrams/svg/frame.svg">
</picture>

Pixels are taken 16 in a row at a time from all over the picture, so sky and robot keep different blocks busy together. Each part of the scene has a weight; an accumulator adds it for every pixel and gives a path each time it passes the limit. A chunk of 16 pixels leaves once all its paths are back.

*In hdl/pt_frame.sv.*

Look inside: [The path tracer](#core), [Mean and colour](#blend).

<a id="blend"></a>

### Mean and colour

**A pixel keeps a mean and how many paths it stands for; one rule serves still and moving.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/blend-dark.svg">
  <img alt="A pixel keeps a mean and how many paths it stands for; one rule serves still and moving." src="diagrams/svg/blend.svg">
</picture>

The host sets how much the past may count for: 4,080 paths while the camera stands still, none while it moves. The colour table is loaded by the host too, on a logarithmic curve, so the PC can work with light and not with clipped colours. A pixel every 8 clocks.

*In hdl/pt_blend.sv, written by hdl/gen/shade.py.*

## The path tracer

<a id="core"></a>

**A path is a number going round a loop: trace, shade, sample, and trace again.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/core-dark.svg">
  <img alt="A path is a number going round a loop: trace, shade, sample, and trace again." src="diagrams/svg/core.svg">
</picture>

Up to 128 paths are inside at once, each only a 7-bit tag passed from block to block. What a path owns (ray, light, throughput, pixel) lies in small memories addressed by the tag. The queue in front of ray setup has a place for every path, so the loop cannot lock up.

*In hdl/pt_core.sv.*

Look inside: [Making rays](#rays), [The triangle search](#search), [A ray that meets nothing](#miss), [A ray that meets a triangle](#hit), [Asking for a Sample](#aim), [The GGX sampler](#lane), [From Sample to next ray](#bounce).

<a id="rays"></a>

### Making rays

**A pixel becomes a direction, then the few numbers the triangle search wants to know.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/rays-dark.svg">
  <img alt="A pixel becomes a direction, then the few numbers the triangle search wants to know." src="diagrams/svg/rays.svg">
</picture>

The offset inside the pixel changes with every path, which smooths edges over time. Division is a 1,024-entry table and one multiply. A ray that starts outside the scene box is moved up to it; one that cannot enter goes straight to the sky.

*In hdl/pt_camera.sv, hdl/pt_ray_setup.sv.*

<a id="search"></a>

### The triangle search

**Each ray is in one place at a time, so no queue can overflow and nothing needs a lock.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/search-dark.svg">
  <img alt="Each ray is in one place at a time, so no queue can overflow and nothing needs a lock." src="diagrams/svg/search.svg">
</picture>

The scene is a tree of boxes. A ray takes the nearer child it hits and puts the other on its own stack. A box farther than the best hit so far is dropped. Up to 64 rays are inside, and about 14 to 16 clocks go by for each.

*In hdl/axis_bvh_traverse.sv.*

Look inside: [Box and triangle tests](#tests).

<a id="tests"></a>

### Box and triangle tests

**Subtract, multiply and compare every clock; only triangles that pass are divided.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/tests-dark.svg">
  <img alt="Subtract, multiply and compare every clock; only triangles that pass are divided." src="diagrams/svg/tests.svg">
</picture>

Two boxes are tested in the same clock. The triangle test is Möller and Trumbore's, with 24 multiplies, each in one DSP block. About one test in eighteen passes, so two small dividers that work out one bit a clock keep up.

*In hdl/axis_bvh_slab2.sv, hdl/axis_bvh_tri.sv, hdl/axis_bvh_tri_div.sv.*

<a id="hit"></a>

### A ray that meets a triangle

**Where it landed, which way the surface faces, and any light it gives off.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/hit-dark.svg">
  <img alt="Where it landed, which way the surface faces, and any light it gives off." src="diagrams/svg/hit.svg">
</picture>

Normals are stored at the corners and mixed, so flat triangles look round. If the mixed normal faces away from the ray, the triangle's own is used. The glowing slit in the robot's visor adds its light here. A new hit every 12 clocks.

*In hdl/pt_hit.sv, written by hdl/gen/shade.py.*

<a id="miss"></a>

### A ray that meets nothing

**Upwards it finds the sky; downwards the floor, seen through fog.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/miss-dark.svg">
  <img alt="Upwards it finds the sky; downwards the floor, seen through fog." src="diagrams/svg/miss.svg">
</picture>

The sky, with its lights, is a 128 × 128 picture of all directions folded flat. The floor is polished: a ripple table and a gloss table say how rough each spot is, and the ray goes on from there like any other. A new ray every 5 clocks.

*In hdl/pt_miss.sv, written by hdl/gen/shade.py.*

<a id="aim"></a>

### Asking for a Sample

**The sampler works with the surface flat; Aim turns the view into that frame.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/aim-dark.svg">
  <img alt="The sampler works with the surface flat; Aim turns the view into that frame." src="diagrams/svg/aim.svg">
</picture>

A surface with both a matte and a glossy layer takes one or the other in turn, by the path number, so each gets half. Pixel, bounce and path number make the seed and the place in the random sequence, so a pixel goes on where it left off. A new surface every 10 clocks.

*In hdl/pt_aim.sv, written by hdl/gen/shade.py.*

Look inside: [The GGX sampler](#lane).

<a id="bounce"></a>

### From Sample to next ray

**A matte Sample is the new direction; a glossy one is the mirror to bounce off.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/bounce-dark.svg">
  <img alt="A matte Sample is the new direction; a glossy one is the mirror to bounce off." src="diagrams/svg/bounce.svg">
</picture>

The weight is what the surface takes from the light: its colour if matte, Fresnel times shadowing if glossy. Importance sampling cancels the rest of the formula, which is why this block needs only 5 multipliers. A new Sample every 10 clocks.

*In hdl/pt_bounce.sv, written by hdl/gen/shade.py.*

## The GGX sampler

<a id="lane"></a>

**Slow work happens once for each Command; fast work gives a Sample every clock.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/lane-dark.svg">
  <img alt="Slow work happens once for each Command; fast work gives a Sample every clock." src="diagrams/svg/lane.svg">
</picture>

A Command asks for a Burst of Samples from one view and roughness. The setup row runs once for each and may take its time: a new glossy Command every 17 clocks. The bottom row is a pipeline that never slows. Matte Commands need no setup and skip the top row. The Lane uses 79 DSP blocks.

*In hdl/axis_ggx_control.sv.*

Look inside: [The basis, once for each Command](#basis), [Random numbers](#numbers), [From two numbers to a Sample](#samples).

<a id="numbers"></a>

### Random numbers

**Any place in the sequence is worked out directly, with nothing kept between Samples.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/numbers-dark.svg">
  <img alt="Any place in the sequence is worked out directly, with nothing kept between Samples." src="diagrams/svg/numbers.svg">
</picture>

Sobol points spread evenly, so fewer paths are needed than with plain random numbers. Scrambling by a hash of the seed gives every pixel its own version. There are two copies of this, one for each number. The hash constants are multiplied in full: rounding them would shift the Samples.

*In hdl/axis_pre_ggx_sampler.v.*

<a id="basis"></a>

### The basis, once for each Command

**Stretch the view so the rough surface becomes a plain hemisphere, and build axes around it.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/basis-dark.svg">
  <img alt="Stretch the view so the rough surface becomes a plain hemisphere, and build axes around it." src="diagrams/svg/basis.svg">
</picture>

This is Heitz's method. Because it runs once for each Command, one small square root engine is used again and again (17 clocks a Command). Scaling the axes by the roughness here saves two multiplies on every Sample later.

*In hdl/axis_ggx_event_basis.sv, hdl/axis_ggx_basis_unstretch.sv.*

<a id="samples"></a>

### From two numbers to a Sample

**Pick a point on a disc, squeeze it to the part that can be seen, lift it to the hemisphere.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/svg/samples-dark.svg">
  <img alt="Pick a point on a disc, squeeze it to the part that can be seen, lift it to the hemisphere." src="diagrams/svg/samples.svg">
</picture>

The result is not made unit length. Oct32 keeps only the direction, so the length drops out by itself, and that removed the largest block of the old design. Every multiply is cut to fit one DSP block, with rounding so that errors average to nothing.

*In hdl/axis_ggx_projected_area.sv, hdl/axis_ggx_reproject_normalize.sv, hdl/axis_oct32_encode.sv.*

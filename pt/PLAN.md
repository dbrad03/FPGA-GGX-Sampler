# Path tracer work queue

The loop takes the top unfinished item, does it, tests it, commits it here on
`path-tracer`, and updates this file. Dylan's input adds or reorders work; nothing
waits for it. Reorder or strike anything.

**Always:** no push without Dylan's word (the branch was pushed as a backup on 2026-12-27). Check that the Zybo is idle before every use (users, processes,
load, recent files in the home folder) and leave it if not. One Vivado build at a time. The Lane stays
at 79 DSP or fewer. The robot model never enters
this repository, which is public; it is kept in Dylan's private wingsuit repository.
**Goal (Dylan, 2026-12-26): at least 45 frames a second, 60 as the target**, one path
per pixel at 640 x 360. That is 22.2 ms and 16.7 ms, so with a quarter lost to stalls
every block needs to be at 17 ms on paper, and 12 ms for the target.
**Clocks:** the board divides 1000 MHz by whole numbers, so 166.667 for the sampler,
and for the tracer if it closes there, else 142.857.

## Queue

1. [ ] First run on the board, **held until the new 5 V supply is in and Dylan says
       go**. Slow first, to see what the supply takes:
       `sw/pt_deploy.sh xilinx@192.168.2.99 pt_166 check pt/out/check.npz 3 50`, then 83,
       100, 125, 166.667. Four whole frames against the simulation, to the bit. Then
       `serve MHZ` and `pt/view.py`: the real frame rate, and what the network and the
       ARM can carry. The script is rehearsed, `sim/test_pt_deploy.py`, but not run there yet.
2. [ ] The sampler alone on the board, after item 1: the golden Commands on
       `ggx_2clk_125_166_btt20_i17`, then matte and start-index Commands against words
       from simulation, then the real cycle cost of short Commands. Held like item 1.

3. [ ] A review of the whole repository, in a fresh session: code, RTL design and verification
       against good practice, ending in a ranked list for Dylan and no changes. `docs/README.md`
       is where to start.
       Known already: `sim/test_ggx_control.py` run from another folder finds no trig table,
       simulates nothing and still exits 0; look for the same in the other tests.
4. [ ] The tidying that list leads to, each step shown to change no result: unused RTL to
       `deprecated/` (`axis_cordic_normalize` is used by its own test only), `pt/preview.cpp`
       split up. The tracer's own RTL waits for item 1.
5. [ ] Merge into `main`, after items 1 and 4, when Dylan says so.

## Questions, with what I am doing meanwhile

- **A supply for the Zybo.** Dylan is buying one: 5 V, 2.5 to 4 A, a 5.5 x 2.1 mm plug with
  plus in the middle, into J17, with jumper JP6 on WALL. A stronger USB charger would not
  help: the board takes .75 A from USB at most. It lost power on 2026-12-26 around 23:32
  while I copied files. I load nothing until Dylan says go.
- **When is the Zybo free?** The Tandem session said on 2026-12-26 that it is done with it
  for now. I look before each run.
- **May the robot's picture go to an outside model API?** Assuming no. Claude answers
  the weights prompt inside a session instead.
- **How much worse may the background get to clean up the robot?** Using the model's
  weights as they are; at equal time the whole frame's error rises by about 4%.

## Done

- 2026-12-27 **Documents and diagrams.** Eighteen block diagrams from one script, as pictures
  in `docs/architecture.md` and as a page to click through; a README for both designs; the
  sampler's details in `docs/sampler.md`; finished plans and the summer's log in `docs/archive/`.

- 2026-12-27 **Less than half on the wire, and nothing lost.** Only 20 to 42% of the pixels
  get a path in a frame at 13 ms, so the board sends a bit for each pixel and the colours
  of those that changed since the last picture *sent*: 102 to 200 Mbit/s at 60 a second,
  not 442. To the bit in `test_pt_server.py`, with pictures skipped by a slow link. The
  board's link is a gigabit; what finding the changes costs its ARM (1 ms on this PC) is
  not known: the server prints it. 16 bits a pixel with a dither would save more and cost
  up to 9% in error; not taken.
- 2026-12-27 `sw/pt_deploy.sh` rehearsed on a pretend board behind a real sshd: damaged and
  broken-off copies, restarts at two moments, a wrong password and a wrong pixel all end as
  they should, with nothing loaded where nothing should be. One fault found and fixed:
  after Ctrl-C the server went on running on the board, and a second run would have loaded
  under it. The board now stops the job when the PC goes, after the frame it is in, and
  runs one at a time.
- 2026-12-27 The sky's ragged edge and the dark line on the horizon are gone, by softer
  lights in the table the PC loads: .050 to .004 against the exact picture from yaw 114.
  Four whole frames in simulation again to the bit; `scene.ptb` and `check.npz` renewed.
- 2026-12-27 **The viewer follows the camera.** Triangles and a logarithmic tone table in
  `scene.ptb`, every picture tagged with its camera, `view.html` as `follow.py` has it.
  `sim/test_pt_page.py` compares the two in Chrome, turning and then standing: the same
  within rounding, and four faults out of four caught. 57 to 59 pictures a second from a
  pretend board, with Chrome drawing in software. Not on the board yet.
- 2026-12-27 **Old frames that follow the camera: worth it, and on the PC, not the chip.**
  Error while turning 19 to 48% lower than the viewer has now, in eight cases of eight,
  with sharp edges; no new bitstream. In the software model, not on the board.
- 2026-12-27 **Power: 3.2 W for the chip, not 3.9.** Vivado's first figure guessed how
  often signals switch. With 40,000 clocks recorded from the middle of a simulated frame
  (Verilator `--trace-saif`, 30% of the nets matched by name, the rest worked out from
  them) the tracer takes 1.41 W, the processor 1.53 W and leakage .21 W. Still an
  estimate; the processor's part is Vivado's guess. By clock: 166.7 MHz 3.16 W, 125
  2.81 W, 100 2.59 W, 83.3 2.45 W, 50 2.17 W, for the chip and not the rest of the board.
  Lane .46 W, traversal .37 W, miss shader .14 W. Nothing big switches for nothing: the
  traversal is busy 89% of clocks. Gating the idle memories might save .1 to .2 W (my
  guess), and is not worth a design that closes by .030 ns; the clock setting does more.
- 2026-12-27 The clock can be chosen when the bitstream is loaded, and is set before it,
  not after. The viewer's mouse and keys tried in Chrome with a script playing the user:
  a camera took 309 ms to get from Windows into WSL, a new connection each; 2 ms now.
- 2026-12-27 **Seven has a face, for no hardware.** The model's one texture is two
  outlines, so `pt/face.py` cuts them into the head as triangles: a black glass visor and
  a glowing slit. 5,517 triangles, 1,843 of 2,048 node pairs, depth 16 of 16, same time a
  ray; four whole frames in simulation bit for bit. The tree builder now takes a depth
  limit, and `--dump-rtl` refuses more than the 2,048 pairs the core holds (it let 8,192
  through). One hit in 520,000 was lost, in a million random rays, on the thinnest pieces.
- 2026-12-26 A filter in the viewer's page halves the error, turning or still, at every
  distance (README). Seen working in Chrome with a saved picture sent through the real
  viewer.
- 2026-12-26 First board build at 166.667 MHz: -0.088, seven endpoints, all the box
  test's cull distance rounded on its way out of memory. Now rounded when stored; same
  answers in the same steps. **Second build closes: +0.030, hold +0.050**, 34,526 LUT,
  142 DSP, 12,670 of 13,300 slices. `deploy/pt_166.bit` written, not yet run.
- 2026-12-26 Close views keep the frame time and lose paths: at 13 ms, .54 paths a pixel
  at the default distance, .32 at 3.5, .26 at 2.2 (one a pixel would take 57 ms). RMS while
  turning slowly .064, .118, .159; after a second still .032, .074, .104. Noisy and
  readable. No second box test: the triangle test comes right behind it (45 ms), so it
  would gain a fifth at most, and the chip has no room.
- 2026-12-26 `pt_frame` alone closes at 6.000 ns: **+0.031**, 142 DSP, 33,227 LUT, 108.5
  BRAM, 12,492 of 13,300 slices.
- 2026-12-26 **Both ends of the wire**: `pt/pack.py` (scene for the board), `sw/pt_server.py`
  (runs frames, moves the limit, sends pictures), `pt/view.py` (a page on localhost:
  drag, wheel, space). Tested over a real socket with a pretend tracer
  (`sim/test_pt_server.py`), cameras equal to the model's. A picture is 0.92 MB, so 60 a
  second is 442 Mbit/s; if the ARM cannot send that it skips pictures, not frames.
- 2026-12-26 `pt_axi.sv`: registers, and AXI3 bursts straight to HP0 and HP1 on the
  tracer's clock instead of two DMA blocks. Simulated with a memory that answers 30 to 90
  clocks late: bit for bit, and no slower.
- 2026-12-26 **Around the core: `pt_frame.sv`**, the live rule, the running mean and the
  tone curve in integers, bit for bit with `preview`: turning and still, weights and
  even, stalls, path counts that wrap, whole 640 x 360 frames. 2.77 million cycles at one
  path a pixel, 16.6 ms, if the memory keeps up (221 MB/s each way at 60). A pixel now
  keeps a mean and a path count, so one rule covers a still camera and a turning one; at
  the same time per frame it is a little cleaner than the old blend. 17 deliberate
  faults: 13 caught, two change nothing, the brightness clamp checked with a lower
  limit; the full window's guard is reached in a full frame but its absence is not tested.
- 2026-12-26 `pt_core` alone closes at 6.000 ns: **+0.066**, 140 of 220 DSP, 31,764 of
  53,200 LUT, 102.5 of 140 BRAM, 12,163 of 13,300 slices touched. -0.336 before the ray
  write and the hit queue got a register each. Thin: the board design adds DMA and the
  frame store, and has `phys_opt` to help, which this flow leaves out.
- 2026-12-26 **The whole tracer simulated: `pt_core.sv` renders a 640 x 360 frame bit for
  bit with `preview`**, 230,400 paths and 188,185 Commands, also with stalls, from
  behind and on the synthetic scene. 2,718,261 cycles: 16.3 ms, 61 frames a second at
  166.667 MHz, before anything outside the core stalls it. In raster order it took
  22.4 ms: sky then robot, each waiting on one block. Taking 16 pixels at a time from all
  over the picture keeps the box test 91% busy with 128 paths. 256 paths and 128 rays
  would make 15.2 ms.
- 2026-12-26 The camera in RTL, and a cheaper seed: one `fmix32` for both the lobe and the
  sequence. Same noise at 1 and 16 paths.
- 2026-12-26 Shading RTL: `pt_miss`, `pt_hit`, `pt_aim`, `pt_bounce`, written by
  `hdl/gen/shade.py` and bit for bit with `shade_q.hpp`. Alone at 6.000 ns: +0.272,
  +0.102, +0.432, +0.433; together 17 DSP, 9,022 LUT, 22.5 BRAM. Each under 12 ms a
  frame on paper. With sampler, traversal and ray setup: 136 of 220 DSP, 85 of 140
  BRAM, about 27,700 of 53,200 LUT, before path state, triangle words and frame store.
- 2026-12-26 Ray setup RTL (`pt_ray_setup.sv`): a ray every 3 clocks, bit for bit on
  20,000 rays; deliberate faults caught. Alone at 6.000 ns: +0.836, 4 DSP, 785 LUT, 1
  BRAM. Its table is computed in the RTL; Vivado's copy matches the model's.
- 2026-12-26 Ray setup and shading in integers, now the only `hw` mode. No product
  wider than a DSP takes, checked by `make -C pt widths`; no hit lost in the clip. The
  1% darkness was the 64 x 64 sky map: 128 x 128 now, about 12 more block RAMs.
- 2026-12-26 The 17-cycle sampler closes at 166.667 MHz: +0.113 alone, **+0.422 in the
  board design**, 79 DSP, 13,619 LUT and 10 BRAM for the whole design. Bitstream
  `ggx_2clk_125_166_btt20_i17` written, not yet run.
- 2026-12-26 The traversal unit alone at 6.000 ns: +0.128, 36 DSP, 4,235 LUT, 51.5 BRAM.
- 2026-12-26 The live rule: weights spend a time per frame, within 4% of the budget
  still or turning. Weights alone; the tile noise is not worth its memory (README).
- 2026-12-26 A glossy Command every 17 cycles, same words out: four one-bit engines in
  a row. The 31-cycle version (`b287d42`) missed 6 ns by 0.795 with two bits a clock.
  Floors round the model: box 12, sampler 11.5, triangles 9, dividers 8 ms.
- 2026-12-26 Traversal unit RTL: 13.7 cycles a ray, bit for bit and step for step with
  `trace_hw`; 17 deliberate faults each fail the bench. Alone at 6.000 ns: 36 DSP,
  4,323 LUT, 51.5 BRAM, -0.046 before the box test got its extra stage.
- 2026-12-26 Sampler `38e5023` closes at 166.667 MHz: +0.286 in the board design.
- 2026-12-26 Triangle test sized alone at 6.000 ns: 24 DSP, 832 LUT, +0.182. Divider:
  0 DSP, 334 LUT, +0.531.
- 2026-12-26 Triangle test and divider RTL, bit for bit with the model; ten deliberate
  faults each fail the bench. A test a clock, 27 clocks a divide.
- 2026-12-26 Per-part weights, chosen by a language model; compared with even, noise
  and a hand rule (README).
- 2026-12-26 Build targets moved from 200 to 166.667 MHz.
- 2026-12-26 Sobol start index and matte Commands (`59f3c93`).

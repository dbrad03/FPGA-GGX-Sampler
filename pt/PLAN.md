# Path tracer work queue

The loop takes the top unfinished item, does it, tests it, commits it here on
`path-tracer`, and updates this file. Dylan's input adds or reorders work; nothing
waits for it. Reorder or strike anything.

**Always:** no push. Check that the Zybo is idle before every use (users, processes,
load, recent files in the home folder) and leave it if not. One Vivado build at a time. The Lane stays
at 79 DSP or fewer. The robot model never enters git or leaves this machine.
**Goal (Dylan, 2026-12-26): at least 45 frames a second, 60 as the target**, one path
per pixel at 640 x 360. That is 22.2 ms and 16.7 ms, so with a quarter lost to stalls
every block needs to be at 17 ms on paper, and 12 ms for the target.
**Clocks:** the board divides 1000 MHz by whole numbers, so 166.667 for the sampler,
and for the tracer if it closes there, else 142.857.

## Queue

1. [ ] Place and route: the 17-cycle sampler (alone, then in the board design) and the
       traversal unit with its extra box stage. Record the rows. The last sampler with a
       bitstream is `38e5023`, +0.286 in the board design.
2. [ ] Weights and noise in hardware terms: tile sums and shares at real widths, and
       what a moving camera does to them.
3. [ ] Ray setup and shading at real widths in the model, so a frame can be compared
       bit for bit.
4. [ ] Trace the 1% darkness of hw frames.
5. [ ] The head's face texture, if memory allows.
6. [ ] Top level: tracer, sampler, frame buffer writes, simulated end to end.
7. [ ] On the board, once it is free (`sudo` is sorted): the golden Commands,
       then matte and start-index Commands against words from simulation, then the
       real cycle cost of short Commands. The PL last held `tandem` (its bitstream is
       still in `~/tandem`); a run replaces it until it is loaded again.

## Questions, with what I am doing meanwhile

- **When is the Zybo free?** Dylan's other project was on it on the evening of
  2026-12-26. I look before each run and leave it alone unless it is clearly idle.
- **May the robot's picture go to an outside model API?** Assuming no. Claude answers
  the weights prompt inside a session instead.
- **How much worse may the background get to clean up the robot?** Using the model's
  weights as they are; the whole frame's error rises by about 13%.

## Done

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

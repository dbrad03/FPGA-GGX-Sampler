# A path tracer on a small FPGA

This repository holds two designs for a Zybo Z7-20 board (Zynq-7020), one inside the other:

- **A GGX sampler.** It picks the directions in which light bounces off rough surfaces, one
  every clock. Measured on the board at 200 MHz: **197 million a second**.
- **A live path tracer built around it.** It follows light through a scene of 5,517 triangles
  held on the chip, and shows it in a browser at 640 × 360. In simulation: **60 frames a second**
  at one path a pixel.

![You drag on the PC, the board traces the light and sends back what changed](docs/diagrams/svg/system-scene.svg)

![The PC steers and draws, the board's processor keeps frames going, the FPGA traces the light](docs/diagrams/svg/system.svg)

**[See inside each block](docs/architecture.md)**, down to the arithmetic. For a version to click
through, open `docs/diagrams/index.html` from a copy of this repository.

## What has been shown, and where

| | in simulation | built, timing met | on the board |
|---|---|---|---|
| Sampler, August 2026 | yes | 200 MHz, +0.107 ns | **yes**: 24 hours, 552 million Samples, none wrong |
| Sampler as it is now | yes | 166.667 MHz, +0.422 ns | not yet |
| Path tracer | four whole frames, the same as the software model to the bit | 166.667 MHz, +0.030 ns | not yet |

The path tracer takes 142 of 220 DSP blocks, 34,526 of 53,200 LUTs and almost all of the slices
(12,670 of 13,300).

## Where to read on

| to learn | read |
|---|---|
| how it all fits together, in pictures | [docs/architecture.md](docs/architecture.md) |
| how to use the sampler, its formats and its results | [docs/sampler.md](docs/sampler.md) |
| how the path tracer was designed and measured | [pt/README.md](pt/README.md) |
| what is being worked on | [pt/PLAN.md](pt/PLAN.md) |
| how to run things on a board | [docs/BOARD_BRINGUP.md](docs/BOARD_BRINGUP.md) |
| what the words mean: Lane, Command, Burst, Sample | [CONTEXT.md](CONTEXT.md) |
| everything else, and what is out of date | [docs/README.md](docs/README.md) |

## Trying it

The tests need Python with numpy, cocotb 1.9.2 and Icarus Verilog. The sampler:

```bash
python sim/gen_roms.py               # first: without its table the sampler builds, but wrongly
cd sim && python test_ggx_control.py # from inside sim/, or it finds no table and tests nothing
```

The path tracer's blocks against its software model, on a made-up scene, from the top folder:

```bash
make -C pt && mkdir -p pt/out
python pt/soup.py pt/out/soup.pts
pt/preview --scene pt/out/soup.pts --spp 1 --dump-rtl pt/out/rtl --out pt/out/x
python sim/test_pt_shade.py
python sim/test_bvh_traverse.py
```

Whole frames run in Verilator (`sim/test_pt_core.py`, `sim/test_pt_frame.py`). For Seven, the
robot of the live demo, use `pt/assets/seven_face.pts` in place of `pt/out/soup.pts`. It comes from
[metal-wingsuit](https://github.com/dbrad03/metal-wingsuit), and [pt/README.md](pt/README.md) says how
to make a scene from a model of your own.

On the board, with [Vivado](vivado/pt_build.tcl) and a Zybo running PYNQ:

```bash
vivado -mode batch -source vivado/pt_build.tcl                          # the bitstream
sw/pt_deploy.sh USER@BOARD pt_166 check pt/out/check.npz 3 50            # compare with simulation, at 50 MHz
sw/pt_deploy.sh USER@BOARD pt_166 serve                                  # run it
python pt/view.py BOARD                                                  # watch it
```

## What is where

```
hdl/        the hardware: pt_* the path tracer, axis_bvh_* the triangle search, the rest the sampler
hdl/gen/    writes the path tracer's shading blocks; change this, not what it writes
pt/         the software model, the scene tools and the viewer
bvh/        the search tree: builder, and the study that sized the hardware
sim/        tests, models, and the record of every timing result
sw/         what runs on the board
vivado/     build scripts
deploy/     what each bitstream was built from (the bitstreams themselves are not kept)
docs/       explanations, decisions, reports
```

## Reports

- [From 100 MHz in Simulation to 200 MHz on Silicon](docs/report/ggx_silicon_report.pdf), about
  the sampler of August 2026.
- [The original class report](FPGA_GGX_VNDF_Report.pdf), March 2026, on the first version.

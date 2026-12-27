# Documents

**Current**

| | |
|---|---|
| [architecture.md](architecture.md) | every block, in pictures |
| [sampler.md](sampler.md) | the GGX sampler: interface, formats, tests, results |
| [../pt/README.md](../pt/README.md) | the path tracer: design choices and measurements |
| [../pt/PLAN.md](../pt/PLAN.md) | the work queue |
| [BOARD_BRINGUP.md](BOARD_BRINGUP.md) | running the sampler on the board; for the path tracer use `sw/pt_deploy.sh` |
| [harness.md](harness.md) | recording timing results and comparing outputs |
| [adr/](adr/) | decisions, with their reasons |

**Studies and results, right when written**

| | |
|---|---|
| [BVH_SCOPING.md](BVH_SCOPING.md), [BVH_CACHE_STUDY.md](BVH_CACHE_STUDY.md) | what a triangle search would cost, before it was built |
| [surveys/](surveys/), [validation/](validation/) | timing paths; the board tests of August 2026 |
| [report/](report/), [deck/](deck/) | the report and slides on the August sampler |

**[archive/](archive/)** holds finished plans and the long engineering log of the summer's refactor
(`handoff.md`). Comments in the code still point there for reasons. Nothing in it is a plan any more.

## Changing a diagram

The pictures come from [diagrams/content.py](diagrams/content.py). Edit it, then run
`python docs/diagrams/make.py`: it writes the pictures, `architecture.md` and the page to click
through, and refuses text that does not fit or lines through boxes.

The animated picture above each diagram, of what the part is for, is a function in
[diagrams/scenes.py](diagrams/scenes.py). The photographs of Seven, the robot of
the live demo, come from the real renderer by way of [diagrams/photos.py](diagrams/photos.py), and those of
a ball from [diagrams/toy.py](diagrams/toy.py).

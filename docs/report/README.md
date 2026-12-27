# Reports

| file | what it is |
|---|---|
| `ggx_silicon_report.tex` / `.pdf` | **From 100 MHz in Simulation to 200 MHz on Silicon** — the follow-on report covering everything after the class report: the DSP reduction, the fold, octahedral encoding, the verification gap, timing closure in context, the host-side fix, the clock discovery, silicon validation and scaling limits. |
| `../../FPGA_GGX_VNDF_Report.pdf` | The original class report (March 2026). Describes the 100 MHz / 196 DSP design verified in simulation. Its LaTeX source was never committed. |

## Building

```bash
cd docs/report
pdflatex ggx_silicon_report.tex   # twice, for cross-references
```

`IEEEtran.cls` (v1.8b, LPPL) is vendored here so the build needs nothing beyond a
basic TeX Live — on Arch, `texlive-basic` plus `texlive-fontsrecommended` is
enough. There is no bibliography pass; references are a `thebibliography` block.

## Ground rules for editing

Every number in the report is traceable to a tracked artefact:

- timing → `sim/timing_history.csv` (out-of-context) or a routed
  `vivado/*_timing_summary.rpt` (in context — these are gitignored, regenerate them)
- utilisation → `vivado/<variant>_<strategy>_util.rpt`
- board throughput → `sw/results/*.csv` and `deploy/<tag>.json`
- the soak → `sw/results/soak__ggx_2clk_125_200_f200__200MHz.summary.txt`

**Do not re-transcribe figures out of prose.** `docs/archive/handoff.md` is the
engineering log and it deliberately keeps superseded numbers in place, marked as
superseded — several of its early figures no longer reproduce, and the file says
which. Quote the evidence file, not the narrative.

Keep the out-of-context and in-context numbers distinct. They differ by roughly
2 ns on identical RTL, and conflating them is the specific error the report's
Section VII exists to describe.

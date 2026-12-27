#!/usr/bin/env python3
"""Generate the report/README/website figure set from tracked evidence.

Every data point below traces to a tracked file -- either a CSV under
`sw/results/` (read at runtime, never transcribed) or a table in
`docs/archive/handoff.md` (transcribed into the FACTS block, with the source named).

Emits, per figure, into this directory:
    <name>.svg        light, for the web
    <name>-dark.svg   dark, for the web
    <name>.pdf        light, for LaTeX (\\includegraphics in the report)

matplotlib is deliberately NOT in `.venv` -- that environment belongs to cocotb.
Build a scratch venv instead:

    python3 -m venv /tmp/figvenv && /tmp/figvenv/bin/pip install matplotlib
    /tmp/figvenv/bin/python docs/report/figures/make_figures.py

Colour follows the reference palette in the `dataviz` skill: categorical slot 1
(blue) for identity, the blue<->red diverging pair where sign carries polarity
(slack met vs missed), gray as the de-emphasis series, hairline solid grid, no
dual axes, direct labels used selectively.  Both modes are selected for their
own surface, not flipped.

The only two-series figure is fig5; its pair was run through the skill's
validator and passes every check in both modes:

    validate_palette.js "#2a78d6,#898781" --mode light   -> CVD 15.9, normal 17.8, contrast OK
    validate_palette.js "#3987e5,#898781" --mode dark    -> CVD 15.9, normal 17.0, contrast OK

(The chroma-floor check fails on the gray by definition -- that is the point of a
de-emphasis series, and identity is carried by the legend plus a direct label.)
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path as MplPath
from matplotlib.patches import PathPatch

REPO = Path(__file__).resolve().parents[3]
RESULTS = REPO / "sw" / "results"
OUT = Path(__file__).resolve().parent


# --------------------------------------------------------------------------
# Palette -- dataviz reference instance. Both modes are stepped for their own
# surface; the dark column is not an automatic inversion of the light one.
# --------------------------------------------------------------------------

THEMES = {
    "light": dict(
        surface="#fcfcfb",
        ink="#0b0b0b",
        ink2="#52514e",
        muted="#898781",
        grid="#e1e0d9",
        axis="#c3c2b7",
        pos="#2a78d6",       # categorical slot 1 / diverging cool pole
        neg="#e34948",       # diverging warm pole
        deemph="#898781",    # gray series (emphasis pattern)
        critical="#d03b3b",  # status token -- thresholds only, never a series
    ),
    "dark": dict(
        surface="#1a1a19",
        ink="#ffffff",
        ink2="#c3c2b7",
        muted="#898781",
        grid="#2c2c2a",
        axis="#383835",
        pos="#3987e5",
        neg="#e66767",
        deemph="#898781",
        critical="#d03b3b",
    ),
    # Portfolio site theme -- NOT the dataviz reference palette. The site runs a
    # much darker surface (#06070d) with its own cyan/magenta brand accents, and
    # dropping reference-palette figures onto it looked pasted on.
    #
    # Validated against the site's own surface rather than #1a1a19:
    #   validate_palette.js "#00f2fe,#f857a6" --mode dark --surface "#06070d"
    #     CVD dE 17.5 - normal dE 39.2 - contrast PASS
    # The lightness-band check fails by design: that band is tuned for #1a1a19,
    # and against a near-black surface the brighter brand steps are the correct
    # choice. Separation and contrast -- the checks that carry legibility -- pass.
    "site": dict(
        surface="#06070d",
        ink="#f3f4f6",
        ink2="#9ca3af",
        muted="#9ca3af",
        grid="#161a24",
        axis="#2a3040",
        pos="#00f2fe",       # --accent-cyan
        neg="#f857a6",       # --accent-magenta (warm pole against the cool cyan)
        deemph="#9ca3af",    # --text-muted
        critical="#f59e0b",  # --accent-yellow, thresholds only
    ),
}


def style(theme: dict) -> None:
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["DejaVu Sans"],
        "font.size": 9,
        "figure.facecolor": theme["surface"],
        "axes.facecolor": theme["surface"],
        "savefig.facecolor": theme["surface"],
        "savefig.edgecolor": "none",
        "text.color": theme["ink"],
        "axes.labelcolor": theme["ink2"],
        "axes.edgecolor": theme["axis"],
        "xtick.color": theme["muted"],
        "ytick.color": theme["muted"],
        "xtick.labelcolor": theme["ink2"],
        "ytick.labelcolor": theme["ink2"],
        "axes.grid": True,
        "grid.color": theme["grid"],
        "grid.linewidth": 0.8,
        "grid.linestyle": "-",       # never dashed
        "axes.axisbelow": True,
        "svg.fonttype": "path",      # no font dependency in the shipped SVG
        "pdf.fonttype": 42,
    })


def chrome(ax, theme: dict, xgrid: bool = False, ygrid: bool = True) -> None:
    """Recessive chrome: hairline solid grid, no top/right spines."""
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(theme["axis"])
        ax.spines[side].set_linewidth(0.8)
    ax.xaxis.grid(xgrid)
    ax.yaxis.grid(ygrid)
    ax.tick_params(length=0)


# --------------------------------------------------------------------------
# Rounded-data-end bars.
#
# The spec is a 4px round on the data end and a square baseline. matplotlib has
# no per-corner radius, so the path is built by hand -- and the radius is
# resolved in DISPLAY space and converted back per axis, otherwise a radius
# expressed in data units is invisible on a 0-220 axis and enormous on a 0-2 one.
# Axis limits must therefore be set before the bars are drawn.
# --------------------------------------------------------------------------

K = 0.5523  # circle -> cubic Bezier constant
R_POINTS = 3.0  # ~4px at 96dpi


def _radius(ax) -> tuple[float, float]:
    """The corner radius in data units, x and y, for a round screen corner."""
    px = R_POINTS * ax.figure.dpi / 72.0
    inv = ax.transData.inverted()
    x0, y0 = inv.transform((0.0, 0.0))
    x1, y1 = inv.transform((px, px))
    return abs(x1 - x0), abs(y1 - y0)


def _rounded_column(x0, x1, y0, y1, rx, ry):
    """Column from baseline y0 to data end y1, rounded at y1."""
    sgn = 1.0 if y1 >= y0 else -1.0
    rx = min(rx, abs(x1 - x0) / 2.0)
    ry = min(ry, abs(y1 - y0))
    yc = y1 - sgn * ry
    v = [(x0, y0),
         (x0, yc),
         (x0, yc + sgn * ry * K), (x0 + rx * (1 - K), y1), (x0 + rx, y1),
         (x1 - rx, y1),
         (x1 - rx * (1 - K), y1), (x1, yc + sgn * ry * K), (x1, yc),
         (x1, y0),
         (x0, y0)]
    c = [MplPath.MOVETO,
         MplPath.LINETO,
         MplPath.CURVE4, MplPath.CURVE4, MplPath.CURVE4,
         MplPath.LINETO,
         MplPath.CURVE4, MplPath.CURVE4, MplPath.CURVE4,
         MplPath.LINETO,
         MplPath.CLOSEPOLY]
    return MplPath(v, c)


def _rounded_bar(y0, y1, x0, x1, rx, ry):
    """Horizontal bar from baseline x0 to data end x1, rounded at x1."""
    sgn = 1.0 if x1 >= x0 else -1.0
    ry = min(ry, abs(y1 - y0) / 2.0)
    rx = min(rx, abs(x1 - x0))
    xc = x1 - sgn * rx
    v = [(x0, y0),
         (xc, y0),
         (xc + sgn * rx * K, y0), (x1, y0 + ry * (1 - K)), (x1, y0 + ry),
         (x1, y1 - ry),
         (x1, y1 - ry * (1 - K)), (xc + sgn * rx * K, y1), (xc, y1),
         (x0, y1),
         (x0, y0)]
    c = [MplPath.MOVETO,
         MplPath.LINETO,
         MplPath.CURVE4, MplPath.CURVE4, MplPath.CURVE4,
         MplPath.LINETO,
         MplPath.CURVE4, MplPath.CURVE4, MplPath.CURVE4,
         MplPath.LINETO,
         MplPath.CLOSEPOLY]
    return MplPath(v, c)


def column(ax, xc, value, width, color, base=0.0):
    rx, ry = _radius(ax)
    p = _rounded_column(xc - width / 2, xc + width / 2, base, value, rx, ry)
    ax.add_patch(PathPatch(p, facecolor=color, edgecolor="none", zorder=3))


def hbar(ax, yc, value, height, color, base=0.0):
    rx, ry = _radius(ax)
    p = _rounded_bar(yc - height / 2, yc + height / 2, base, value, rx, ry)
    ax.add_patch(PathPatch(p, facecolor=color, edgecolor="none", zorder=3))


# --------------------------------------------------------------------------
# Facts transcribed from docs/archive/handoff.md. Anything readable from a CSV is read
# from the CSV instead -- see the loaders below.
# --------------------------------------------------------------------------

FACTS = {
    # docs/archive/handoff.md -- the in-context campaign, best-of-sweep at every step.
    "closure": [
        ("In-context\nbaseline",   -2.083),
        ("AXI width\nbug fixed",   -0.650),
        ("Two clock\ndomains",     +0.035),
        ("Output\npacker",         +0.076),
        ("Clock model\n(f200)",    +0.107),
    ],
    # docs/archive/handoff.md -- strategy sweep on the f200 netlist, same RTL throughout.
    "strategies": [
        ("Performance_Explore",           +0.107),
        ("Performance_Retiming",          +0.057),
        ("Performance_NetDelay_high",     -0.096),
        ("Performance_ExtraTimingOpt",    -0.164),
        ("Performance_ExploreWithRemap",  -0.200),
    ],
    # docs/archive/handoff.md -- the two-Lane build, against its OWN one-Lane column
    # (`ic2`). Do not splice the f200 one-Lane numbers in here: different build.
    "twolane": [
        ("Slice", 46.6, 86.9),
        ("DSP48E1", 35.9, 71.8),
        ("Slice LUT", 23.0, 45.8),
        ("BRAM", 7.1, 14.3),
    ],
    "dsp": [("Before\n32x32", 196), ("After\n1 DSP each", 79)],
    # docs/archive/HOST_SIDE_PLAN.md + commit 2380214
    "throughput": [
        ("PYNQ Python\nburst 14",     8.6),
        ("PYNQ Python\nburst 20",    86.3),
        ("C datapath\n5.18 us fixed", 164.4),
        ("Clock model\nfixed (f200)", 197.0),
    ],
    # sw/results/soak__...summary.txt, over all 1,149,427 rows
    "soak_temp": (46.51, 47.79, 49.46),
}


def read_clock_sweep():
    """The controlled sweep: infra pinned at 125 MHz, datapath varied."""
    path = RESULTS / "clock_sweep__ggx_2clk_150_200_btt20.csv"
    rows = []
    with path.open() as fh:
        for row in csv.DictReader(fh):
            if abs(float(row["infra_mhz"]) - 125.0) < 0.01:
                rows.append((float(row["dpath_mhz"]),
                             float(row["e2e_msps"]),
                             float(row["samples_per_dpath_clk"])))
    rows.sort()
    if len(rows) != 5:
        raise SystemExit(f"clock sweep: expected 5 infra-125 rows, got {len(rows)}")
    return rows


def read_qmc():
    """RMSE vs sample count for the real front end against a PRNG.

    Produced by sim/qmc_convergence.py; the fitted slopes live in the CSV
    header, so they are read rather than re-fitted here.
    """
    path = REPO / "sim" / "results" / "qmc_convergence.csv"
    slopes = {}
    rows = []
    with path.open() as fh:
        for line in fh:
            if line.startswith("#"):
                if "fitted log-log slope" in line:
                    for part in line.split(":", 1)[1].split("(")[0].split(","):
                        k, v = part.strip().split()
                        slopes[k] = float(v)
                continue
            rows.append(line)
    data = {}
    for row in csv.DictReader(rows):
        data.setdefault(row["source"], []).append((int(row["n"]), float(row["rmse"])))
    for v in data.values():
        v.sort()
    return data, slopes


def read_soak():
    path = RESULTS / "soak__ggx_2clk_125_200_f200__200MHz.decimated100.csv"
    hours, temp = [], []
    with path.open() as fh:
        for row in csv.DictReader(fh):
            hours.append(float(row["elapsed_s"]) / 3600.0)
            temp.append(float(row["temp_c"]))
    return hours, temp


# --------------------------------------------------------------------------
# Figures
# --------------------------------------------------------------------------

def fig_clock_discovery(theme):
    rows = read_clock_sweep()
    xs = [r[0] for r in rows]
    ys = [r[1] for r in rows]

    fig, ax = plt.subplots(figsize=(6.0, 3.6))
    chrome(ax, theme)
    ax.set_xlim(92, 212)
    ax.set_ylim(88, 218)

    # Reference, not a series: one Sample per datapath clock.
    ax.plot([92, 212], [92, 212], color=theme["axis"], linewidth=1.0, zorder=1)
    ax.text(99, 108, "1.000 Sample / clock", color=theme["muted"], fontsize=8,
            rotation=34, rotation_mode="anchor", va="bottom")

    ax.plot(xs, ys, color=theme["pos"], linewidth=2.0,
            solid_capstyle="round", solid_joinstyle="round", zorder=3)
    ax.plot(xs, ys, "o", markersize=8, color=theme["pos"],
            markeredgecolor=theme["surface"], markeredgewidth=2.0, zorder=4)

    ax.annotate("as-built: the clock we\nbelieved was 200 MHz",
                xy=(166.667, 164.03), xytext=(122, 186),
                color=theme["ink2"], fontsize=8,
                arrowprops=dict(arrowstyle="-", color=theme["axis"], linewidth=0.8))
    ax.annotate("f200 -- 197.0 MSample/s\n(+19.8% end to end)",
                xy=(200, 196.53), xytext=(210, 95), ha="right", va="bottom",
                color=theme["ink2"], fontsize=8,
                arrowprops=dict(arrowstyle="-", color=theme["axis"], linewidth=0.8))

    ax.set_xticks([100, 125, 142.857, 166.667, 200])
    ax.set_xticklabels(["100", "125", "142.9", "166.7", "200"])
    ax.set_xlabel("Datapath clock (MHz)")
    ax.set_ylabel("End-to-end rate (MSample/s)")
    ax.set_title("Throughput tracks the datapath clock, one Sample per cycle",
                 color=theme["ink"], fontsize=10.5, loc="left", pad=12)
    return fig


def fig_timing_closure(theme):
    data = FACTS["closure"]
    fig, ax = plt.subplots(figsize=(6.0, 3.6))
    chrome(ax, theme)
    ax.set_xlim(-0.6, 4.6)
    ax.set_ylim(-2.48, 0.46)

    for i, (_, v) in enumerate(data):
        column(ax, i, v, 0.42, theme["pos"] if v >= 0 else theme["neg"])
        off = 0.075 if v >= 0 else -0.075
        ax.text(i, v + off, f"{v:+.3f}", ha="center",
                va="bottom" if v >= 0 else "top",
                color=theme["ink"], fontsize=8.5)

    ax.axhline(0, color=theme["ink2"], linewidth=1.0, zorder=2)
    ax.text(-0.52, 0.055, "0 ns = closed", color=theme["ink2"], fontsize=8,
            ha="left", va="bottom")

    ax.set_xticks(range(len(data)))
    ax.set_xticklabels([lbl for lbl, _ in data], fontsize=8)
    ax.set_ylabel("Worst negative slack, in context (ns)")
    ax.set_title("In-context closure at 200 MHz, best-of-sweep at every step",
                 color=theme["ink"], fontsize=10.5, loc="left", pad=12)
    return fig


def fig_strategy_sweep(theme):
    data = FACTS["strategies"]
    vals = [v for _, v in data]
    spread = max(vals) - min(vals)

    fig, ax = plt.subplots(figsize=(6.0, 3.5))
    chrome(ax, theme, xgrid=True, ygrid=False)
    ax.set_xlim(-0.30, 0.20)
    ax.set_ylim(-1.30, len(data) - 0.30)

    ys = list(range(len(data)))[::-1]
    for y, (_, v) in zip(ys, data):
        hbar(ax, y, v, 0.40, theme["pos"] if v >= 0 else theme["neg"])
        off = 0.010 if v >= 0 else -0.010
        ax.text(v + off, y, f"{v:+.3f}", va="center",
                ha="left" if v >= 0 else "right",
                color=theme["ink"], fontsize=8.5)

    ax.axvline(0, color=theme["ink2"], linewidth=1.0, zorder=2)
    ax.set_yticks(ys)
    ax.set_yticklabels([lbl.replace("Performance_", "") for lbl, _ in data], fontsize=8.5)
    ax.set_xlabel("Worst negative slack, in context (ns)")

    # Spread bracket: the whole point of the figure.
    yb = -0.72
    ax.annotate("", xy=(min(vals), yb), xytext=(max(vals), yb),
                arrowprops=dict(arrowstyle="|-|,widthA=0.3,widthB=0.3",
                                color=theme["muted"], linewidth=0.9))
    ax.text((min(vals) + max(vals)) / 2, yb - 0.24,
            f"{spread:.3f} ns spread -- same RTL, same netlist",
            ha="center", va="top", color=theme["ink2"], fontsize=8)

    ax.set_title("The winning implementation strategy belongs to the netlist",
                 color=theme["ink"], fontsize=10.5, loc="left", pad=12)
    return fig


def fig_soak(theme):
    hours, temp = read_soak()
    lo, mean, hi = FACTS["soak_temp"]

    fig, ax = plt.subplots(figsize=(6.0, 3.2))
    chrome(ax, theme)
    ax.set_xlim(0, 24)
    ax.set_ylim(45.4, 50.6)

    ax.plot(hours, temp, color=theme["pos"], linewidth=1.5,
            solid_capstyle="round", solid_joinstyle="round", zorder=3)

    ax.text(0.3, 50.25,
            "24.00 h   1,149,427 Bursts   551,724,960 Samples   0 mismatches",
            color=theme["ink"], fontsize=8.5, va="top")
    ax.text(0.3, 49.72,
            f"die temperature {lo:.2f} / {mean:.2f} / {hi:.2f} C  min / mean / max",
            color=theme["ink2"], fontsize=8, va="top")

    ax.set_xticks([0, 4, 8, 12, 16, 20, 24])
    ax.set_xlabel("Elapsed (hours)")
    ax.set_ylabel("Die temperature (C)")
    ax.set_title("24-hour soak at 200 MHz -- a deliberately boring line",
                 color=theme["ink"], fontsize=10.5, loc="left", pad=12)
    return fig


def fig_resources(theme):
    fig, (axa, axb) = plt.subplots(1, 2, figsize=(6.8, 3.3),
                                   gridspec_kw=dict(width_ratios=[1, 1.6], wspace=0.36))

    # -- Panel A: the DSP reduction
    chrome(axa, theme)
    axa.set_xlim(-0.65, 1.65)
    axa.set_ylim(0, 235)
    dsp = FACTS["dsp"]
    for i, (_, v) in enumerate(dsp):
        column(axa, i, v, 0.38, theme["pos"])
        axa.text(i, v + 6, f"{v}", ha="center", va="bottom",
                 color=theme["ink"], fontsize=9)
    axa.set_xticks(range(len(dsp)))
    axa.set_xticklabels([lbl for lbl, _ in dsp], fontsize=8)
    axa.set_ylabel("DSP48E1 used")
    axa.annotate("", xy=(1.0, 100), xytext=(0.0, 100),
                 arrowprops=dict(arrowstyle="->", color=theme["muted"], linewidth=0.9))
    axa.text(0.5, 106, "-60%", ha="center", va="bottom",
             color=theme["ink2"], fontsize=9)
    axa.set_title("One Lane: one DSP per multiply",
                  color=theme["ink"], fontsize=9.5, loc="left", pad=10)

    # -- Panel B: what actually runs out
    chrome(axb, theme)
    tl = FACTS["twolane"]
    axb.set_xlim(-0.62, 3.62)
    axb.set_ylim(0, 128)
    w = 0.30
    for i, (_, one, two) in enumerate(tl):
        column(axb, i - w / 2 - 0.02, one, w, theme["deemph"])
        column(axb, i + w / 2 + 0.02, two, w, theme["pos"])
    axb.text(0 + w / 2 + 0.02, 86.9 + 3, "86.9%", ha="center", va="bottom",
             color=theme["ink"], fontsize=8.5)

    axb.axhline(100, color=theme["critical"], linewidth=1.0, zorder=2)
    axb.text(-0.55, 101.5, "device limit", ha="left", va="bottom",
             color=theme["ink2"], fontsize=8)

    axb.set_xticks(range(len(tl)))
    axb.set_xticklabels([lbl for lbl, _, _ in tl], fontsize=8.5)
    axb.set_ylabel("Device occupancy (%)")
    handles = [plt.Line2D([], [], marker="s", linestyle="none", markersize=7,
                          color=theme["deemph"], label="one Lane"),
               plt.Line2D([], [], marker="s", linestyle="none", markersize=7,
                          color=theme["pos"], label="two Lanes")]
    leg = axb.legend(handles=handles, frameon=False, fontsize=8.5,
                     loc="upper right", bbox_to_anchor=(1.02, 0.86),
                     handletextpad=0.5, labelspacing=0.35)
    for t in leg.get_texts():
        t.set_color(theme["ink2"])
    axb.set_title("Slice is the wall, not DSP",
                  color=theme["ink"], fontsize=9.5, loc="left", pad=10)
    return fig


def fig_throughput(theme):
    data = FACTS["throughput"]
    fig, ax = plt.subplots(figsize=(6.0, 3.4))
    chrome(ax, theme)
    ax.set_xlim(-0.6, 3.6)
    ax.set_ylim(0, 232)

    for i, (_, v) in enumerate(data):
        column(ax, i, v, 0.42, theme["pos"])
        ax.text(i, v + 6, f"{v:.1f}", ha="center", va="bottom",
                color=theme["ink"], fontsize=9)

    ax.set_xticks(range(len(data)))
    ax.set_xticklabels([lbl for lbl, _ in data], fontsize=8)
    ax.set_ylabel("End-to-end rate (MSample/s)")
    ax.set_title("End-to-end throughput, n = 65,536, by what changed",
                 color=theme["ink"], fontsize=10.5, loc="left", pad=12)
    return fig


def fig_qmc(theme):
    data, slopes = read_qmc()
    fig, ax = plt.subplots(figsize=(6.0, 3.5))
    chrome(ax, theme)
    ax.set_xscale("log", base=2)
    ax.set_yscale("log")

    series = [
        ("sobol_owen", "Sobol + Owen (the design)", theme["pos"]),
        ("prng", "pseudo-random (an LFSR)", theme["deemph"]),
    ]
    for key, label, color in series:
        xs = [n for n, _ in data[key]]
        ys = [e for _, e in data[key]]
        ax.plot(xs, ys, color=color, linewidth=2.0, label=label,
                solid_capstyle="round", solid_joinstyle="round", zorder=3)
        ax.plot(xs, ys, "o", markersize=7, color=color, zorder=4,
                markeredgecolor=theme["surface"], markeredgewidth=1.8)
        ax.annotate(f"slope {slopes[key]:+.2f}",
                    xy=(xs[-1], ys[-1]), xytext=(-4, -14 if key == "prng" else 10),
                    textcoords="offset points", ha="right",
                    color=theme["ink"], fontsize=8.5)

    leg = ax.legend(frameon=False, fontsize=8.5, loc="lower left",
                    handlelength=1.6, labelspacing=0.35)
    for t in leg.get_texts():
        t.set_color(theme["ink2"])

    ax.set_xticks([n for n, _ in data["prng"]])
    ax.set_xticklabels([str(n) for n, _ in data["prng"]], fontsize=8)
    ax.set_xlabel("Samples per estimate")
    ax.set_ylabel("RMSE against the reference")
    ax.set_title("Why the front end is Sobol + Owen, not an LFSR",
                 color=theme["ink"], fontsize=10.5, loc="left", pad=12)
    return fig


FIGURES = {
    "fig1_clock_discovery": fig_clock_discovery,
    "fig2_timing_closure": fig_timing_closure,
    "fig3_strategy_sweep": fig_strategy_sweep,
    "fig4_soak": fig_soak,
    "fig5_resources": fig_resources,
    "fig6_throughput": fig_throughput,
    "fig7_qmc": fig_qmc,
}


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    wanted = sys.argv[1:] or list(FIGURES)
    for name in wanted:
        if name not in FIGURES:
            raise SystemExit(f"unknown figure {name!r}; have {', '.join(FIGURES)}")
        for mode, theme in THEMES.items():
            style(theme)
            fig = FIGURES[name](theme)
            suffix = {"light": "", "dark": "-dark", "site": "-site"}[mode]
            fig.savefig(OUT / f"{name}{suffix}.svg", bbox_inches="tight", pad_inches=0.08)
            if mode == "light":
                fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight", pad_inches=0.08)
            plt.close(fig)
        print(f"wrote {name}.svg / -dark.svg / -site.svg / .pdf")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

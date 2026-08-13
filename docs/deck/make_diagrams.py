#!/usr/bin/env python3
"""Explainer diagrams for the talk deck.

These are NOT plots of measured data -- `docs/report/figures/make_figures.py`
owns those. These are the six schematics the deck needs to make an idea land
without a paragraph of text under it: the ones you talk over.

Drawn in the same visual language as `block_diagram.py` (flat rounded boxes,
one accent, generous air) and in the deck's palette, on white so each sits
cleanly inside the deck's white figure card.

    python3 -m venv /tmp/dvenv && /tmp/dvenv/bin/pip install matplotlib
    /tmp/dvenv/bin/python docs/deck/make_diagrams.py

Emits <name>.pdf beside this file. The deck picks them up via \\graphicspath.
"""

from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle, Polygon

OUT = Path(__file__).resolve().parent

INK = "#1A1A1A"
MUTED = "#8A8781"
HAIR = "#D8D4CC"
CORAL = "#B8452F"
ACCENT = "#2F5FD0"
GOOD = "#1E7A4A"
WHITE = "#FFFFFF"
WASH = "#F4F2ED"

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans"],
    "pdf.fonttype": 42,
})


def canvas(w, h):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100 * h / w)
    ax.axis("off")
    fig.patch.set_facecolor(WHITE)
    return fig, ax


def box(ax, x, y, w, h, label, sub="", fc=WHITE, ec=HAIR, tc=INK,
        lw=1.1, fs=8.5, subfs=7, subc=MUTED):
    ax.add_patch(FancyBboxPatch(
        (x, y), w, h, boxstyle="round,pad=0,rounding_size=1.4",
        facecolor=fc, edgecolor=ec, linewidth=lw, zorder=2))
    cy = y + h * 0.60 if sub else y + h / 2
    ax.text(x + w / 2, cy, label, ha="center", va="center",
            fontsize=fs, color=tc, fontweight="bold", zorder=3)
    if sub:
        ax.text(x + w / 2, y + h * 0.27, sub, ha="center", va="center",
                fontsize=subfs, color=subc, zorder=3)


def arrow(ax, x0, y0, x1, y1, color=MUTED, lw=1.2, style="-|>"):
    ax.add_patch(FancyArrowPatch(
        (x0, y0), (x1, y1), arrowstyle=style, mutation_scale=9,
        color=color, linewidth=lw, zorder=3, shrinkA=0, shrinkB=0))


def caption(ax, x, y, text, color=MUTED, fs=7.5, ha="center", weight="normal"):
    ax.text(x, y, text, ha=ha, va="center", fontsize=fs, color=color,
            fontweight=weight, zorder=4)


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight", pad_inches=0.05,
                facecolor=WHITE)
    plt.close(fig)
    print(f"wrote {name}.pdf")


# ---------------------------------------------------------------------------

def dia_perburst():
    """The structural idea: one command, basis once, samples forever."""
    fig, ax = canvas(9.2, 3.0)

    box(ax, 1, 14, 15, 12, "COMMAND", "3 beats", ec=ACCENT)
    arrow(ax, 16.5, 20, 22, 20)

    box(ax, 22, 12, 21, 16, "EVENT BASIS", "folded · sequential", ec=CORAL)
    caption(ax, 32.5, 6.5, "ONCE PER BURST", CORAL, 7.5, weight="bold")
    caption(ax, 32.5, 2.5, "~85 cycles — and free, because it is paid once")

    arrow(ax, 43.5, 20, 50, 20)

    for i, (lbl, sub) in enumerate([("SOBOL +\nSCRAMBLE", ""),
                                    ("PROJECTED\nAREA", ""),
                                    ("REPROJECT", ""),
                                    ("OCT32", "")]):
        x = 50 + i * 12.2
        box(ax, x, 12, 10.4, 16, lbl, sub, ec=GOOD, fs=7)
        if i < 3:
            arrow(ax, x + 10.4, 20, x + 12.2, 20, color=GOOD)

    ax.add_patch(FancyBboxPatch(
        (48.6, 9), 51, 22, boxstyle="round,pad=0,rounding_size=1.6",
        facecolor="none", edgecolor=GOOD, linewidth=1.0,
        linestyle=(0, (4, 3)), zorder=1))
    caption(ax, 74, 6.5, "EVERY CLOCK CYCLE, FOREVER", GOOD, 7.5, weight="bold")
    caption(ax, 74, 2.5, "one Sample per clock · II = 1, verified")

    save(fig, "dia_perburst")


def dia_dsp():
    """Why a 32x32 multiply cannot be pipelined, and what fixed it."""
    fig, ax = canvas(9.2, 3.2)

    caption(ax, 21, 32, "32 × 32", INK, 10, weight="bold")
    for i in range(4):
        x = 3 + i * 9.6
        box(ax, x, 15, 8, 12, "DSP", ec=CORAL, fs=8)
        if i < 3:
            arrow(ax, x + 8, 21, x + 9.6, 21, color=CORAL)
    caption(ax, 21, 10, "4-DSP cascade over PCOUT", CORAL, 7.5, weight="bold")
    caption(ax, 21, 6, "4.21 ns of a 5.00 ns period")
    caption(ax, 21, 1.5, "zero logic levels — nowhere to put a register",
            CORAL, 7.5)

    ax.plot([48, 48], [2, 34], color=HAIR, linewidth=1.0, zorder=1)

    caption(ax, 74, 32, "18 × 25", INK, 10, weight="bold")
    box(ax, 62, 15, 24, 12, "DSP48E1", fc=WASH, ec=GOOD, fs=8.5)
    for i, s in enumerate(["AREG", "MREG", "PREG"]):
        ax.text(65.5 + i * 7.6, 18.3, s, ha="center", va="center",
                fontsize=6, color=GOOD, fontweight="bold", zorder=4)
    caption(ax, 74, 10, "one product, one DSP", GOOD, 7.5, weight="bold")
    caption(ax, 74, 6, "three pipeline stages, free, inside the cell")
    caption(ax, 74, 1.5, "196 → 79 DSPs", GOOD, 8.5, weight="bold")

    save(fig, "dia_dsp")


def dia_oct():
    """Octahedral encoding, and the property that deleted a block."""
    fig, ax = canvas(9.2, 3.0)

    cx, cy, r = 13, 19, 9
    ax.add_patch(Circle((cx, cy), r, facecolor=WASH, edgecolor=HAIR,
                        linewidth=1.1, zorder=2))
    arrow(ax, cx, cy, cx + 6.4, cy + 6.4, color=ACCENT, lw=1.4)
    caption(ax, 13, 5, "unit direction", MUTED, 7.5)
    caption(ax, 13, 1.5, "96 bits", INK, 8, weight="bold")

    arrow(ax, 25, 19, 31, 19)

    d = [(43, 28), (52, 19), (43, 10), (34, 19)]
    ax.add_patch(Polygon(d, closed=True, facecolor=WASH, edgecolor=CORAL,
                         linewidth=1.1, zorder=2))
    ax.plot([34, 52], [19, 19], color=HAIR, linewidth=0.8, zorder=3)
    ax.plot([43, 43], [10, 28], color=HAIR, linewidth=0.8, zorder=3)
    caption(ax, 43, 5, "project onto an octahedron", MUTED, 7.5)
    caption(ax, 43, 1.5, "$L^1$ divides the scale out", CORAL, 7.5)

    arrow(ax, 55, 19, 61, 19)

    box(ax, 63, 11, 17, 16, "u · w", "two 16-bit fields", ec=GOOD)
    caption(ax, 71.5, 5, "Oct32", MUTED, 7.5)
    caption(ax, 71.5, 1.5, "32 bits", GOOD, 8, weight="bold")

    ax.add_patch(FancyBboxPatch(
        (84, 8), 15.5, 22, boxstyle="round,pad=0,rounding_size=1.6",
        facecolor="#211F1D", edgecolor="#211F1D", zorder=2))
    ax.text(91.75, 24, "oct(c·v)", ha="center", va="center",
            fontsize=8.5, color="#EDEAE4", fontweight="bold", zorder=3)
    ax.text(91.75, 19, "= oct(v)", ha="center", va="center",
            fontsize=8.5, color="#EDEAE4", fontweight="bold", zorder=3)
    ax.text(91.75, 12.5, "so the normalize\nis deleted", ha="center",
            va="center", fontsize=6.5, color=CORAL, zorder=3)

    save(fig, "dia_oct")


def dia_context():
    """Out of context is a different question, not a smaller one."""
    fig, ax = canvas(9.2, 3.1)

    box(ax, 4, 12, 28, 18, "GGX SAMPLER", "clock on a port", ec=HAIR)
    caption(ax, 18, 7, "OUT OF CONTEXT", MUTED, 7.5, weight="bold")
    caption(ax, 18, 2.5, "WNS  −0.097 ns   ·   4 endpoints", INK, 8)

    ax.plot([50, 50], [1, 36], color=HAIR, linewidth=1.0, zorder=1)

    ax.add_patch(FancyBboxPatch(
        (56, 6), 42, 30, boxstyle="round,pad=0,rounding_size=1.6",
        facecolor=WASH, edgecolor=CORAL, linewidth=1.1, zorder=1))
    ax.text(77, 33, "ZYNQ-7020 BLOCK DESIGN", ha="center", va="center",
            fontsize=6.5, color=CORAL, fontweight="bold", zorder=4)
    box(ax, 59, 20, 17, 10, "PS7", fs=7.5)
    box(ax, 78, 20, 17, 10, "AXI DMA", fs=7.5)
    box(ax, 59, 9, 36, 9, "GGX SAMPLER", fs=8)
    arrow(ax, 67.5, 20, 67.5, 18.2)
    arrow(ax, 86.5, 20, 86.5, 18.2)

    caption(ax, 77, 2.5, "WNS  −2.083 ns   ·   15,643 endpoints",
            CORAL, 8, weight="bold")

    save(fig, "dia_context")


def dia_pll():
    """The clock that was never 200 MHz."""
    fig, ax = canvas(9.2, 2.7)

    box(ax, 2, 12, 15, 12, "33.33 MHz", "crystal", ec=HAIR)
    arrow(ax, 17.5, 18, 23, 18)

    box(ax, 23, 12, 20, 12, "IO PLL", "set at boot, by the\nbootloader",
        ec=ACCENT, subfs=6)
    arrow(ax, 43.5, 21, 52, 26, color=GOOD)
    arrow(ax, 43.5, 15, 52, 10, color=CORAL)

    box(ax, 52, 21, 17, 10, "1000 MHz", "the board", ec=GOOD, fs=8, subfs=6)
    box(ax, 52, 5, 17, 10, "1200 MHz", "Vivado's model", ec=CORAL, fs=8, subfs=6)

    arrow(ax, 69.5, 26, 76, 26, color=GOOD)
    arrow(ax, 69.5, 10, 76, 10, color=CORAL)
    caption(ax, 72.7, 29.5, "÷ 5", MUTED, 7)
    caption(ax, 72.7, 13.5, "÷ 5", MUTED, 7)

    box(ax, 76, 21, 21, 10, "166.667 MHz", "what actually ran",
        ec=GOOD, fs=8.5, subfs=6)
    box(ax, 76, 5, 21, 10, "200 MHz", "what I believed",
        ec=CORAL, fs=8.5, subfs=6)

    caption(ax, 49, 1.0, "same divisor, different PLL  —  every fabric clock "
                         "ran at 0.8333×", INK, 8, weight="bold")

    save(fig, "dia_pll")


def dia_gate():
    """A test that cannot fail is worse than no test."""
    fig, ax = canvas(9.2, 3.1)

    ax.add_patch(FancyBboxPatch(
        (3, 13), 40, 20, boxstyle="round,pad=0,rounding_size=1.6",
        facecolor=WASH, edgecolor=HAIR, linewidth=1.0, zorder=1))
    box(ax, 6, 18, 16, 10, "DUT", fs=8.5)
    box(ax, 26, 18, 14, 10, "CHECK", fs=8)
    arrow(ax, 22, 23, 26, 23, color=CORAL)
    caption(ax, 24, 30, "tap", CORAL, 6.5)
    # the feedback tap: DUT internals also feed the "expected" side
    ax.plot([14, 14, 33], [18, 15, 15], color=CORAL, linewidth=1.0, zorder=3)
    arrow(ax, 33, 15, 33, 18, color=CORAL, lw=1.0)
    caption(ax, 23, 8.5, "both sides derived from the same signals", CORAL, 7.5)
    caption(ax, 23, 4.5, "a fault moves both — the assertion still holds",
            CORAL, 7.5, weight="bold")
    caption(ax, 23, 0.8, "GREEN, AND MEANINGLESS", CORAL, 7, weight="bold")

    ax.plot([48, 48], [1, 35], color=HAIR, linewidth=1.0, zorder=1)

    ax.add_patch(FancyBboxPatch(
        (53, 13), 45, 20, boxstyle="round,pad=0,rounding_size=1.6",
        facecolor=WASH, edgecolor=GOOD, linewidth=1.0, zorder=1))
    box(ax, 55, 18, 15, 10, "COMMAND", fs=7.5, ec=ACCENT)
    box(ax, 74, 24, 22, 8, "DUT → DMA", fs=7.5)
    box(ax, 74, 14, 22, 8, "MODEL", fs=7.5, ec=GOOD)
    arrow(ax, 70, 25, 74, 28, color=MUTED)
    arrow(ax, 70, 21, 74, 18, color=GOOD)
    caption(ax, 85, 9.5, "reconstructed from the command alone", GOOD, 7.5)
    caption(ax, 85, 5.5, "negative controls required to fail", GOOD, 7.5,
            weight="bold")
    caption(ax, 85, 0.8, "INDEPENDENT — IT CAN GO RED", GOOD, 7,
            weight="bold")

    save(fig, "dia_gate")


DIAGRAMS = {
    "dia_perburst": dia_perburst,
    "dia_dsp": dia_dsp,
    "dia_oct": dia_oct,
    "dia_context": dia_context,
    "dia_pll": dia_pll,
    "dia_gate": dia_gate,
}

if __name__ == "__main__":
    for fn in DIAGRAMS.values():
        fn()

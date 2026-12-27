"""
GGX VNDF Sampler — block diagrams.

Run:  cd docs/deck && python block_diagram.py   (the August sampler; docs/diagrams/ has the current design)
Out:  block_diagram.png            top level, five blocks — the one to lead with
      block_diagram_datapath.png   zoom into the per-sample datapath

The previous version of this script drew all ~25 modules on one canvas. It was
accurate and unreadable: nobody reads a diagram to learn a module list, and the
README, the report and the site all led with it. The module list belongs in a
table; a diagram should carry the one structural idea.

That idea is **per-burst versus per-sample**. Per-burst work runs once per
command and is reused by every sample, so its latency is nearly free and it can
be folded onto one small sequential datapath. Per-sample work must sustain one
result per clock forever. Both diagrams are built around that split.

Numbers shown are the shipping build; they match the README and the report.
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

# ── Palette ────────────────────────────────────────────────────────────────
BG      = "#F7F6F3"
INK     = "#1A1A1A"
MUTED   = "#8A8781"
HAIR    = "#D8D4CC"
WHITE   = "#FFFFFF"

PS      = "#5B2C8D"   # processing system / DMA
BURST   = "#B8452F"   # once per burst
SAMPLE  = "#1E7A4A"   # every clock
OCT     = "#2F5FD0"   # output encoding

PS_FILL     = "#EFE8F7"
BURST_FILL  = "#FBEBE6"
SAMPLE_FILL = "#E4F3EA"
OCT_FILL    = "#E6EDFB"


def canvas(w, h):
    fig, ax = plt.subplots(figsize=(w, h))
    fig.patch.set_facecolor(BG)
    ax.set_facecolor(BG)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100 * h / w)
    ax.axis("off")
    return fig, ax


def block(ax, x, y, w, h, title, sub="", note="", ec=HAIR, fc=WHITE,
          tfs=13, sfs=9, nfs=8):
    ax.add_patch(FancyBboxPatch(
        (x, y), w, h, boxstyle="round,pad=0,rounding_size=1.2",
        facecolor=fc, edgecolor=ec, linewidth=1.8, zorder=3))
    cy = y + h * 0.62 if (sub or note) else y + h / 2
    ax.text(x + w / 2, cy, title, ha="center", va="center",
            fontsize=tfs, color=INK, fontweight="bold", zorder=4)
    if sub:
        ax.text(x + w / 2, y + h * 0.38, sub, ha="center", va="center",
                fontsize=sfs, color=ec, fontweight="bold", zorder=4)
    if note:
        ax.text(x + w / 2, y + h * 0.17, note, ha="center", va="center",
                fontsize=nfs, color=MUTED, zorder=4)


def arrow(ax, x0, y0, x1, y1, color=INK, lw=1.8, label="", ldy=2.4, lfs=8):
    ax.add_patch(FancyArrowPatch(
        (x0, y0), (x1, y1), arrowstyle="-|>", mutation_scale=14,
        color=color, linewidth=lw, zorder=5, shrinkA=0, shrinkB=0))
    if label:
        ax.text((x0 + x1) / 2, (y0 + y1) / 2 + ldy, label, ha="center",
                va="center", fontsize=lfs, color=MUTED, zorder=6)


def band(ax, x, y, w, h, color, label):
    """A dashed region marking a timing domain."""
    ax.add_patch(FancyBboxPatch(
        (x, y), w, h, boxstyle="round,pad=0,rounding_size=1.4",
        facecolor="none", edgecolor=color, linewidth=1.4,
        linestyle=(0, (5, 4)), zorder=2))
    ax.text(x + w / 2, y + h + 1.6, label, ha="center", va="bottom",
            fontsize=9.5, color=color, fontweight="bold", zorder=4)


# ═══════════════════════════════════════════════════════════════════════════
# 1. Top level
# ═══════════════════════════════════════════════════════════════════════════

def top_level(bare=False):
    """bare=True drops the title block and closing line: the deck slide
    supplies both, and repeating them on the image looks like a mistake."""
    fig, ax = canvas(16, 6.2 if bare else 7.2)
    Y, H = 14, 15

    if not bare:
        ax.text(2, 42.5, "GGX VNDF Sampler — Zynq-7020", fontsize=16,
                color=INK, fontweight="bold", va="center")
        ax.text(2, 38.6,
                "200 MHz datapath, closed in context  ·  one Sample per clock  ·  "
                "197.0 MSample/s measured on silicon",
                fontsize=9.5, color=MUTED, va="center")

    block(ax, 2, Y, 15, H, "PS + AXI DMA", "125 MHz",
          "3-beat Command in,\nSamples out to DDR", ec=PS, fc=PS_FILL)
    arrow(ax, 17.5, Y + H / 2, 22.5, Y + H / 2)

    block(ax, 23, Y, 16, H, "EVENT BASIS", "once per Burst",
          "orthonormal frame\n{Vh, T1, T2}", ec=BURST, fc=BURST_FILL)
    arrow(ax, 39.5, Y + H / 2, 44.5, Y + H / 2)

    block(ax, 45, Y, 20, H, "SAMPLE DATAPATH", "every clock cycle",
          "Sobol → scramble → project\n→ reproject", ec=SAMPLE, fc=SAMPLE_FILL)
    arrow(ax, 65.5, Y + H / 2, 70.5, Y + H / 2)

    block(ax, 71, Y, 13, H, "OCT32", "96b → 32b",
          "no DSP, no BRAM", ec=OCT, fc=OCT_FILL)
    arrow(ax, 84.5, Y + H / 2, 89.5, Y + H / 2)

    block(ax, 90, Y, 8, H, "DDR", "", "2 per\n64b beat", ec=PS, fc=PS_FILL,
          tfs=12, nfs=8)

    band(ax, 21.5, Y - 3.0, 19, H + 6.5, BURST, "PER BURST — latency is free")
    band(ax, 43.5, Y - 3.0, 42, H + 6.5, SAMPLE, "PER SAMPLE — II = 1, forever")

    if not bare:
        ax.text(50, 3.4,
                "The whole design is this split: anything that can be computed "
                "once per Burst is folded onto one small sequential engine,\n"
                "so the only logic that must hold 200 MHz is the part that runs "
                "every cycle.",
                ha="center", va="center", fontsize=9.5, color=INK)

    name = "block_diagram_bare.png" if bare else "block_diagram.png"
    fig.savefig(name, dpi=220, bbox_inches="tight", pad_inches=0.25,
                facecolor=BG)
    plt.close(fig)
    print(f"Saved {name}")


# ═══════════════════════════════════════════════════════════════════════════
# 2. Zoom: the per-sample datapath
# ═══════════════════════════════════════════════════════════════════════════

def datapath(bare=False):
    fig, ax = canvas(16, 5.4 if bare else 6.4)
    Y, H = 13, 15

    if not bare:
        ax.text(2, 36.5, "Per-sample datapath — one Sample every clock cycle",
                fontsize=15, color=INK, fontweight="bold", va="center")
        ax.text(2, 32.6,
                "Initiation interval of 1, verified. Nothing here carries state "
                "between Samples, which is what makes that possible.",
                fontsize=9.5, color=MUTED, va="center")

    stages = [
        ("SOBOL 2D", "stateless", "Gray code from the\nsample index"),
        ("SCRAMBLE", "Laine-Karras", "Owen-style, over\nhash(seed, dim)"),
        ("PROJECTED\nAREA", "VNDF", "cap height, disk\nradius, azimuth"),
        ("REPROJECT", "un-stretch", "back to world space\nvia {Vh, T1, T2}"),
        ("OCT32", "encode", "scale-invariant,\nso no normalize"),
    ]
    x = 2.5
    w, gap = 17.2, 2.4
    for i, (t, s, n) in enumerate(stages):
        ec = OCT if i == 4 else SAMPLE
        fc = OCT_FILL if i == 4 else SAMPLE_FILL
        block(ax, x, Y, w, H, t, s, n, ec=ec, fc=fc, tfs=11.5, sfs=8.5, nfs=7.5)
        if i < 4:
            arrow(ax, x + w, Y + H / 2, x + w + gap, Y + H / 2, lw=1.6)
        x += w + gap

    if not bare:
        ax.text(50, 5.5,
                "The two expensive blocks are NOT here. The inverse square root "
                "is needed once per Burst, so it was folded onto one shared "
                "datapath;\nthe per-Sample L2 normalize was deleted outright, "
                "because octahedral encoding is exactly scale-invariant.",
                ha="center", va="center", fontsize=9.5, color=INK)

    name = ("block_diagram_datapath_bare.png" if bare
            else "block_diagram_datapath.png")
    fig.savefig(name, dpi=220, bbox_inches="tight", pad_inches=0.25,
                facecolor=BG)
    plt.close(fig)
    print(f"Saved {name}")


if __name__ == "__main__":
    top_level()
    top_level(bare=True)
    datapath()
    datapath(bare=True)

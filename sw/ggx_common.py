#!/usr/bin/env python3
"""Shared plumbing for the board measurement scripts.

Puts sim/ on the path (the board runs the repo subtree, so ggx_command,
oct32_model and harness are importable there), and centralises result-file
writing so every row carries the manifest tag.
"""
import csv
import os
import sys
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "sim"))

RESULTS = Path(os.getenv("GGX_RESULTS", REPO / "sw" / "results"))
DEFAULT_BIT = REPO / "deploy" / "ggx_2clk_150_200_btt14.bit"


def bitfile_from_argv(argv):
    return Path(argv[1]) if len(argv) > 1 else DEFAULT_BIT


def result_path(manifest, stem, ext="csv"):
    """One file per (measurement, bitstream tag). Never one shared file.

    The tag is in the filename as well as in every row, because the rule this
    repo keeps re-learning is that a number without its configuration is not a
    number -- and merging two bitstreams into one file is how that happens.
    """
    RESULTS.mkdir(parents=True, exist_ok=True)
    return RESULTS / f"{stem}__{manifest['tag']}.{ext}"


def write_rows(path, fieldnames, rows, manifest):
    """CSV with the manifest stamped into every row."""
    stamped = []
    for r in rows:
        r = dict(r)
        r["tag"] = manifest["tag"]
        r["git_sha"] = manifest["git_sha"][:9]
        r["strategy"] = manifest["strategy"]
        r["wns_ns"] = manifest["wns_ns"]
        r["timing_met"] = manifest.get("timing_met", False)
        r["c_sg_length_width"] = manifest["c_sg_length_width"]
        r["captured"] = datetime.now().isoformat(timespec="seconds")
        stamped.append(r)
    extra = ["tag", "git_sha", "strategy", "wns_ns", "timing_met",
             "c_sg_length_width", "captured"]
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(fieldnames) + extra)
        w.writeheader()
        w.writerows(stamped)
    print(f"[results] {path}  ({len(stamped)} rows)")


def banner(title, manifest):
    from ggx_driver import describe

    print("=" * 78)
    print(title)
    print(describe(manifest))
    if not manifest.get("timing_met", False):
        print("*** TIMING NOT MET -- label every number from this run accordingly ***")
    print("=" * 78)


def check_command_beats():
    """The tripwire: the beats we are about to DMA must equal the committed ones.

    If numpy's RNG, normalize3 or a Q-format helper has drifted, the Commands
    are no longer the ones the golden Oct32 baseline was captured from, and the
    correctness comparison downstream would fail as a mysterious word mismatch
    hundreds of Samples in. This makes it fail here instead, on line one, saying
    what it actually is.
    """
    from ggx_command import golden_commands, render_command_beats

    committed = REPO / "sim" / "baselines" / "ggx_control_commands.txt"
    if not committed.exists():
        raise FileNotFoundError(
            f"{committed} missing. Regenerate: python sim/ggx_command.py --emit-beats"
        )
    want = [
        ln.strip() for ln in committed.read_text().splitlines()
        if ln.strip() and not ln.startswith("#")
    ]
    got = [ln for ln in render_command_beats(golden_commands()).splitlines() if ln]
    if want != got:
        raise AssertionError(
            "the Command beats this host would DMA do NOT match "
            f"{committed.name}.\n  committed: {want[:3]}\n  this host: {got[:3]}\n"
            "Command construction has drifted, so sim/baselines/ggx_control_oct32.txt "
            "no longer describes these Commands and the correctness comparison "
            "would be meaningless."
        )
    print(f"[beats] {len(got)} Command beats match {committed.name}")

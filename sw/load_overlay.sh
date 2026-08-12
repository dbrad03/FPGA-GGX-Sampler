#!/bin/bash
# load_overlay.sh - program the Zynq PL with a GGX overlay (.bit + .hwh + .json).
#
# The PL configuration is VOLATILE (wiped on power-off), so run this once per
# boot before any measurement script. Lights the DONE LED.
#
# Usage:  ./load_overlay.sh [bitfile]   (default: deploy/ggx_2clk_150_200_btt14.bit)
#
# Auto-elevates with sudo and re-sources the XRT env, because plain sudo strips
# it and PYNQ then throws 'RuntimeError: No Devices Found'. Copied from
# science-eye-fpga/sw/load_overlay.sh, where that was learned the hard way.
#
# Requires the JSON manifest beside the .bit and PRINTS IT. A board where you
# are unsure which configuration is loaded produces numbers that cannot be
# attributed to anything -- and this project has already had one measurement
# voided by exactly that class of mistake.
set -u
PYNQ_PY=/usr/local/share/pynq-venv/bin/python3
BIT="${1:-deploy/ggx_2clk_150_200_btt14.bit}"

if [ ! -f "$BIT" ]; then
    echo "ERROR: bitfile '$BIT' not found (cwd: $(pwd))." >&2
    exit 1
fi
BIT="$(readlink -f "$BIT")"
HWH="${BIT%.bit}.hwh"
JSON="${BIT%.bit}.json"
if [ ! -f "$HWH" ]; then
    echo "ERROR: '$HWH' not found -- PYNQ needs the .hwh beside the .bit." >&2
    exit 1
fi
if [ ! -f "$JSON" ]; then
    echo "ERROR: '$JSON' not found -- refusing to load a bitstream that cannot" >&2
    echo "       say which configuration it is. Emit it with vivado/write_bitstream.tcl." >&2
    exit 1
fi

# PL programming and /dev/mem need root.
if [ "$(id -u)" -ne 0 ]; then
    echo "Elevating with sudo ..."
    exec sudo "$0" "$BIT"
fi

# Restore the XRT environment that plain sudo dropped.
[ -f /etc/profile.d/xrt_setup.sh ] && . /etc/profile.d/xrt_setup.sh

exec "$PYNQ_PY" - "$BIT" "$JSON" <<'PYEOF'
import json, sys
from pynq import Overlay
bit, jsonpath = sys.argv[1], sys.argv[2]
m = json.load(open(jsonpath))
ol = Overlay(bit)
print("Loaded overlay :", bit)
print("Tag            :", m["tag"])
print("git            :", m["git_sha"][:12], "+dirty" if m.get("git_dirty") else "")
print("strategy       :", m["strategy"])
print("WNS / DSP      :", m["wns_ns"], "/", m["dsp"],
      "" if m.get("timing_met") else "   *** TIMING NOT MET ***")
print("clocks         :", f'{m["fclk0_mhz"]} MHz infra / {m["fclk1_mhz"]} MHz datapath')
print("transfer cap   :", f'c_sg_length_width={m["c_sg_length_width"]}',
      f'-> {m["max_transfer_bytes"]} B =',
      m["max_transfer_bytes"] // m["bytes_per_sample"], "Samples")
print("IP blocks      :", list(ol.ip_dict.keys()))
if "axi_dma_0" not in ol.ip_dict:
    print("ERROR: axi_dma_0 not present -- wrong bitstream?"); sys.exit(1)
print("DONE LED should now be on.")
PYEOF

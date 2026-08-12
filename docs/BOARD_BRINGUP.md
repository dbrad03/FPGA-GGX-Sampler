# Board bring-up runbook — Zybo Z7-20 / PYNQ

How to get this design onto silicon and reproduce every board number in
`sw/results/`. Written after the first successful bring-up, 2026-08-06.

Vocabulary follows [CONTEXT.md](../CONTEXT.md).

## Prerequisites

- Zybo Z7-20 running the **PYNQ 3.0 (Belfast)** SD image, reachable over SSH.
  Verified present on this board: `/usr/local/share/pynq-venv/bin/python3`,
  `/etc/profile.d/xrt_setup.sh`, PYNQ 3.0.1, numpy 1.21.5, CMA 128 MB.
- Vivado 2025.1 on the dev machine.
- A **routed checkpoint** for the variant you want. `vivado/run_bd_impl.tcl`
  leaves one at `vivado/<proj>/ggx_bd.runs/impl_1/design_1_wrapper_routed.dcp`.

## 1. Emit a bitstream

```
vivado -mode batch -source vivado/write_bitstream.tcl \
       -tclargs ggx_bd_2clk Performance_Explore
```

Writes `deploy/<tag>.bit`, `.hwh` and `.json` — tag `ggx_2clk_150_200_btt14`.
~5 minutes; **no re-implementation**, so the measured timing result is untouched.

- It **re-derives WNS from the checkpoint** and refuses to emit if that
  disagrees with the on-disk timing report. The `.bit` and the number labelling
  it must come from the same P&R run.
- The `.json` manifest is not optional. Every result row is stamped with it, and
  `load_overlay.sh` refuses a `.bit` without one. This repo's recorded failure
  mode is numbers spliced across configurations, and a board is the easiest
  place in the flow to lose track of which one is loaded.
- **Do not** add `-to_step write_bitstream` to `run_bd_impl.tcl`. That path
  implies `reset_run synth_1` and destroys the checkpoint you are shipping.
- **After a strategy sweep, re-run the winner before writing.** A sweep leaves
  the routed checkpoint on whichever strategy ran *last*, which is not generally
  the one the report names. On `2380214` the checkpoint was `Retiming` (+0.057)
  while the winning report said `Explore` (+0.107); `write_bitstream.tcl` refused
  to emit, which is exactly what the WNS cross-check above is for. Take the
  refusal as correct and re-implement the winner — do not reach for the
  disagreeing checkpoint.

## 2. Copy to the board

```
ssh zybo 'mkdir -p ~/ggx/{deploy,sw,sim/baselines}'
scp deploy/<tag>.{bit,hwh,json}                 zybo:~/ggx/deploy/
scp sw/*.py sw/*.sh                             zybo:~/ggx/sw/
scp sim/{ggx_command,oct32_model,harness}.py    zybo:~/ggx/sim/
scp sim/baselines/*.txt                         zybo:~/ggx/sim/baselines/
```

Ship the subtree, not loose files — `sw/` imports `ggx_command`, `oct32_model`
and `harness` from `sim/`. **Do not leave a copy of `ggx_command.py` in `sw/`**:
it shadows the `sim/` one and the two can then drift silently.

## 3. Load the overlay

```
ssh zybo 'cd ~/ggx && sudo ./sw/load_overlay.sh deploy/<tag>.bit'
```

Prints the manifest (tag, git SHA, strategy, WNS, clocks, transfer cap) and
lights the **DONE LED**. The PL configuration is volatile — re-run once per boot.

**THE TRAP: plain `sudo` strips the XRT environment** and PYNQ then throws
`RuntimeError: No Devices Found`. `load_overlay.sh` handles it by re-sourcing
`/etc/profile.d/xrt_setup.sh` and using the pynq-venv interpreter. Any script you
run yourself needs the same:

```
sudo -E bash -c '. /etc/profile.d/xrt_setup.sh; \
  /usr/local/share/pynq-venv/bin/python3 sw/<script>.py deploy/<tag>.bit'
```

Over a non-TTY SSH, `sudo` needs `-S` with the password on stdin.

## 4. The measurements, in order of value-per-minute

| # | script | asks |
|---|---|---|
| 1 | `ggx_smoke.py` | does it run at all? one Command, right byte count, non-trivial data |
| 2 | `ggx_correctness.py` | **bit-exact vs the golden baseline**, plus a negative control that must fail |
| 3 | `ggx_tkeep_length.py` | does an odd Sample count really end on a partial beat? (#46) |
| 4 | `ggx_cap_probe.py` | the real maximum Burst |
| 5 | `ggx_breakdown.py` | where the per-transfer cost goes; streaming rate by difference |
| 6 | `ggx_sweep.py` | the length sweep (see the caveat below) |

Run 1 first: if it fails, everything after it is moot, so debug there.

**A different bitstream must re-earn correctness** before any of its performance
numbers are admissible. Re-run 2 after every overlay change.

## 5. Things that are easy to get backwards

**Odd Sample count ⇒ EVEN `burst_len`.** `burst_len` is an *index*: a Command
with `burst_len = K` produces K+1 Samples. The partial final beat
(`tkeep = 0x0F`) fires on an odd Sample count, so it needs an even `burst_len`.
The golden baseline's Commands are `burst_len` 127/191/159 — all odd, all even
Sample counts — so **the golden run never exercises the partial beat at all**.
That is why `ggx_tkeep_oct32.txt` exists as a separate oracle.

**HP1's 1200 MB/s ceiling is not measurable with this design.** The Lane sources
800 MB/s, so it cannot saturate the sink. The answerable question is whether the
path sustains the *source*. Measured: ~733 MB/s, ~92% of source.

**`ggx_sweep.py` cannot resolve a rate at the btt14 cap.** The streaming term
there is ~20 µs against ~60 µs of run-to-run spread, so R² comes out near zero.
That is a fact about the method at that transfer size, not a broken instrument —
the script says which of the two it is seeing. Use `ggx_breakdown.py`, which gets
the rate by differencing two Burst sizes.

**The Zybo's clock is wrong** (stamps 2022). Trust the manifest tag and git SHA
in each CSV, not the `captured` timestamp.

**PYNQ 3.0.1's `recvchannel.transferred` reads 0** while `S2MM_LENGTH` (0x58) is
correct. The driver reads the register. Completion is detected on the `DMASR`
IOC_Irq edge (bit 12, write-1-to-clear), not by polling `idle` — a transfer that
has not started yet also reports idle, which would silently under-measure.

## 6. What good looks like

```
ggx_smoke.py        SMOKE PASSED
ggx_correctness.py  BIT-IDENTICAL to the baseline across 480 Samples
                    negative control failed as required
ggx_tkeep_length.py M4 PASSED. 7 partial-beat Bursts reported exactly 4*(burst_len+1)
                    length check fired as required
ggx_cap_probe.py    Largest working Burst: 4095 Samples   (btt14)
ggx_breakdown.py    ~450 us fixed, ~88% of it inside PYNQ's transfer() calls
```

Results land in `sw/results/`, one file per (measurement, bitstream tag). Copy
them back with `scp 'zybo:~/ggx/sw/results/*.csv' sw/results/`.

**Board numbers must not go into `sim/timing_history.csv`** — that file is the
OOC harness and its rows have to stay comparable.

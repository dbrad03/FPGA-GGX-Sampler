#!/usr/bin/env python3
"""PYNQ driver for the GGX Lane on a Zybo Z7-20.

Thinner than the usual PYNQ core driver, because `ggx_0` has NO AXI-Lite
interface at all: every parameter -- seed, view, roughness, Burst length --
arrives in the Command stream itself. There is no "start" register. Writing the
Command IS starting the Lane.

TRANSFER ORDERING IS NOT A STYLE CHOICE. recvchannel is armed FIRST, then
sendchannel. If the Command goes out before S2MM is ready the Lane starts
producing Samples with nowhere to put them, the stream backpressures, and
sendchannel.wait() never returns -- a hang with no diagnostic, over SSH. Same
order as sw/xchacha_driver.py in the xchacha20-poly1305 repo, for the same reason.

EVERY WAIT HAS A DEADLINE. PYNQ's wait() spins forever. A first-light deadlock
that hangs the session and prints nothing is the single most likely way to lose
an hour of scarce board time.

EVERY TRANSFER IS CONTENT-CHECKED, and that is what makes the timing numbers
mean anything: a DMA that writes nothing is arbitrarily fast. The receive buffer
is zero-filled before each run (so a dead DMA cannot pass by returning the
previous run's correct answer) and a poison sentinel is written past the expected
end (so a tkeep path that writes four bytes too many is visible in software).

Configuration comes from the bitstream's JSON manifest, never from constants
here. The manifest is how this repo keeps numbers from being spliced across
builds; a driver with its own idea of the transfer cap would defeat it.
"""
import json
import time
from pathlib import Path
from typing import NamedTuple

import numpy as np

import ggx_fclk

try:
    from pynq import MMIO, Overlay, allocate
except ImportError:  # allows import on a dev machine for linting/unit checks
    MMIO = Overlay = allocate = None

SENTINEL = 0xDEADBEEF
# uint32 slots of sentinel written past the payload. Four is enough to catch the
# realistic failure -- a full 8-byte beat written where a 4-byte partial one was
# expected -- with margin.
SENTINEL_SLOTS = 4

# AXI DMA register map (PG021). Read directly rather than through PYNQ's
# channel properties: MEASURED on PYNQ 3.0.1, recvchannel.transferred returns 0
# while S2MM_LENGTH correctly reads the byte count. The register is the DMA's
# own report and is what the whole tkeep measurement rests on, so it is read
# from the source.
MM2S_DMASR = 0x04
S2MM_DMASR = 0x34
S2MM_LENGTH_OFF = 0x58
DMA_REG_SPAN = 0x100
# DMASR bit 12, IOC_Irq: set by hardware when a transfer completes,
# write-1-to-clear. Cleared before arming and polled after, which gives an
# unambiguous per-transfer completion edge. Polling `idle` instead has a race --
# a transfer that has not yet started still reads idle, so the wait returns
# immediately, and for the timing sweep that would silently under-measure.
DMASR_IOC_IRQ = 1 << 12
DMASR_ERR_MASK = (1 << 4) | (1 << 5) | (1 << 6)   # DMAIntErr, DMASlvErr, DMADecErr


class BurstResult(NamedTuple):
    """One Command's worth of Samples, plus everything needed to trust them."""

    words: np.ndarray          # uint32 Oct32 words, unpacked, in Sample order
    reported_bytes: int        # what the DMA says it wrote
    expected_bytes: int        # 4 * (burst_len + 1)
    wall_ns: int               # arm -> both-waits-returned, one full cycle
    sentinel_intact: bool

    @property
    def length_ok(self):
        return self.reported_bytes == self.expected_bytes

    def require_ok(self, what=""):
        """Raise unless this Burst is trustworthy. Call before using `words`."""
        prefix = f"{what}: " if what else ""
        if not self.length_ok:
            extra = self.reported_bytes - self.expected_bytes
            hint = ""
            if extra == 4:
                hint = (
                    " -- exactly 4 bytes over, which is what a LOST TKEEP looks"
                    " like: the DMA saw all-ones on a partial final beat and"
                    " wrote the unused half. Check HAS_TKEEP on axis_smp_cdc."
                )
            raise RuntimeError(
                f"{prefix}DMA reported {self.reported_bytes} bytes, expected "
                f"{self.expected_bytes} ({extra:+d}){hint}"
            )
        if not self.sentinel_intact:
            raise RuntimeError(
                f"{prefix}the poison sentinel past the end of the payload was "
                f"overwritten -- the DMA wrote beyond the transfer it reported"
            )


class GgxLane:
    BYTES_PER_SAMPLE = 4
    CMD_BYTES = 24                     # 3 beats x 64 bits

    def __init__(self, bitfile, max_samples=None, overlay=None):
        """Load the overlay (or adopt one) and size the buffers once.

        `max_samples` defaults to whatever the manifest's transfer cap allows,
        so the driver is correct on both the width-14 and width-20 bitstreams
        without editing anything here.
        """
        self.bitfile = Path(bitfile)
        self.manifest = load_manifest(self.bitfile)
        self.max_transfer_bytes = int(self.manifest["max_transfer_bytes"])
        # TWO independent caps, and which one binds changes with the bitstream.
        # At c_sg_length_width=14 the DMA's transfer cap (4,095 Samples) binds.
        # At 20 it is 262,143 Samples and the Command's 16-bit burst_len field
        # binds instead at 65,536. Taking only the DMA cap would ask for a Burst
        # the Command layout cannot express.
        from ggx_command import MAX_SAMPLES_PER_BURST

        dma_cap = self.max_transfer_bytes // self.BYTES_PER_SAMPLE
        cap_samples = min(dma_cap, MAX_SAMPLES_PER_BURST)
        self.cap_reason = ("DMA transfer cap" if dma_cap <= MAX_SAMPLES_PER_BURST
                           else "Command burst_len field (16-bit)")
        self.max_samples = min(max_samples or cap_samples, cap_samples)

        self.ol = overlay if overlay is not None else Overlay(str(self.bitfile))

        # The overlay download reprograms the FCLK dividers from the .hwh, so any
        # clock override has to be applied AFTER it and never before. The manifest
        # records the frequencies the block design REQUESTED; `achieved` is what
        # the dividers actually produce, and the two differ on this board -- see
        # sw/ggx_fclk.py. Every timing number should be attributed to `achieved`.
        ggx_fclk.apply_env_overrides()
        self.fclk_achieved = ggx_fclk.achieved()

        # Say so, loudly, on every run where they disagree. This project voided a
        # measurement once by not knowing which bitstream was loaded; attributing
        # a rate to a clock the PL was never running at is the same mistake with a
        # quieter failure, and it cost the whole "the DMA is only 55% efficient"
        # investigation before anyone read the dividers.
        for i, key in ((0, "fclk0_mhz"), (1, "fclk1_mhz")):
            requested = float(self.manifest.get(key, 0))
            got = self.fclk_achieved[i]
            if requested and abs(got - requested) > 0.5:
                print(f"  *** FCLK{i}: manifest requests {requested:g} MHz, "
                      f"dividers give {got:.3f} MHz -- numbers belong to "
                      f"{got:.3f}, not {requested:g} ***")

        try:
            self.dma = self.ol.axi_dma_0
        except AttributeError:
            raise RuntimeError(
                f"axi_dma_0 not in the overlay (found: {list(self.ol.ip_dict)}). "
                f"Wrong bitstream?"
            )

        self._cmd = allocate(shape=(self.CMD_BYTES,), dtype=np.uint8)
        self._out = allocate(shape=(self.max_samples + SENTINEL_SLOTS,), dtype=np.uint32)

        # Always map the registers. PYNQ 3.0.1's recvchannel.transferred was
        # measured returning 0 on this board while S2MM_LENGTH read correctly,
        # so the register is the source of truth and the property is not used.
        phys = self.ol.ip_dict["axi_dma_0"]["phys_addr"]
        self._mmio = MMIO(phys, DMA_REG_SPAN)

    # -- lifecycle -----------------------------------------------------------
    def close(self):
        for buf in ("_cmd", "_out"):
            b = getattr(self, buf, None)
            if b is not None:
                b.freebuffer()
                setattr(self, buf, None)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -- the transfer --------------------------------------------------------
    def _reported_bytes(self):
        return int(self._mmio.read(S2MM_LENGTH_OFF))

    def _arm_clear(self):
        """Clear both completion flags so this transfer's edge is unambiguous."""
        self._mmio.write(MM2S_DMASR, DMASR_IOC_IRQ)
        self._mmio.write(S2MM_DMASR, DMASR_IOC_IRQ)

    def _wait_ioc(self, sr_off, name, timeout_s):
        """Wait for this channel's completion flag, with a deadline.

        Waits on IOC_Irq rather than `idle` because a transfer that has not yet
        started still reads idle -- the wait would return immediately, and in
        the timing sweep that under-measures the wall time being fitted.
        """
        deadline = time.monotonic() + timeout_s
        while True:
            sr = self._mmio.read(sr_off)
            if sr & DMASR_ERR_MASK:
                raise RuntimeError(
                    f"{name} reported a DMA error (DMASR 0x{sr:08x}): "
                    f"{'DMAIntErr ' if sr & (1<<4) else ''}"
                    f"{'DMASlvErr ' if sr & (1<<5) else ''}"
                    f"{'DMADecErr' if sr & (1<<6) else ''}"
                )
            if sr & DMASR_IOC_IRQ:
                return
            if time.monotonic() > deadline:
                raise TimeoutError(
                    f"{name} did not complete within {timeout_s:.1f}s "
                    f"(DMASR 0x{sr:08x}). If this is the FIRST transfer, suspect "
                    f"the arming order -- recv must be armed before send -- or a "
                    f"stalled stream; the Lane backpressures forever with nowhere "
                    f"to put Samples."
                )
            time.sleep(0.00002)

    def run_beats(self, beats, n_samples, timeout_s=10.0):
        """DMA three pre-packed Command beats; return the Burst.

        Takes beats rather than a Command so the sweep can hoist packing out of
        the timed region -- what is being timed is the DMA cycle, not numpy.
        """
        if n_samples > self.max_samples:
            raise ValueError(
                f"{n_samples} Samples exceeds this bitstream's cap of "
                f"{self.max_samples} (c_sg_length_width="
                f"{self.manifest['c_sg_length_width']}, "
                f"{self.max_transfer_bytes} bytes)"
            )
        expected_bytes = n_samples * self.BYTES_PER_SAMPLE

        self._cmd[:] = np.frombuffer(
            np.array(beats, dtype="<u8").tobytes(), dtype=np.uint8
        )
        # Zero the payload and poison past it. Without the zero-fill a DMA that
        # does nothing returns the previous run's correct data and passes.
        self._out[:n_samples] = 0
        self._out[n_samples:n_samples + SENTINEL_SLOTS] = SENTINEL

        self._arm_clear()
        t0 = time.perf_counter_ns()
        self.dma.recvchannel.transfer(self._out, nbytes=expected_bytes)
        self.dma.sendchannel.transfer(self._cmd, nbytes=self.CMD_BYTES)
        self._wait_ioc(MM2S_DMASR, "sendchannel (MM2S, the Command)", timeout_s)
        self._wait_ioc(S2MM_DMASR, "recvchannel (S2MM, the Samples)", timeout_s)
        wall_ns = time.perf_counter_ns() - t0

        reported = self._reported_bytes()
        sentinel_ok = bool(
            np.all(self._out[n_samples:n_samples + SENTINEL_SLOTS] == SENTINEL)
        )
        return BurstResult(
            words=np.array(self._out[:n_samples]),   # copy: the buffer is reused
            reported_bytes=reported,
            expected_bytes=expected_bytes,
            wall_ns=wall_ns,
            sentinel_intact=sentinel_ok,
        )

    def run_command(self, cmd, timeout_s=10.0):
        """Run a ggx_command.Command."""
        return self.run_beats(cmd.beats(), cmd.samples, timeout_s=timeout_s)


def load_manifest(bitfile):
    """The JSON sidecar for a bitstream. Required, not optional.

    A measurement that cannot say which bitstream produced it is not admissible
    in this repo, and the manifest is the only thing that can say so.
    """
    path = Path(bitfile).with_suffix(".json")
    if not path.exists():
        raise FileNotFoundError(
            f"no manifest at {path}. Every .bit emitted by vivado/write_bitstream.tcl "
            f"has one; a .bit without it cannot be attributed to a configuration, "
            f"so it must not be measured from."
        )
    m = json.loads(path.read_text())
    if not m.get("timing_met", False):
        print(
            f"*** WARNING: {m['tag']} DID NOT MEET TIMING "
            f"(WNS {m['wns_ns']}, {m['failing_endpoints']} failing endpoints).\n"
            f"*** Every measurement from this bitstream must be labelled TIMING NOT MET."
        )
    return m


def describe(manifest):
    return (
        f"{manifest['tag']}  git {manifest['git_sha'][:9]}"
        f"{'+dirty' if manifest.get('git_dirty') else ''}  "
        f"{manifest['strategy']}  WNS {manifest['wns_ns']}  "
        f"DSP {manifest['dsp']}  btt{manifest['c_sg_length_width']} "
        f"(<= {manifest['max_transfer_bytes']} B)  "
        f"fclk {manifest['fclk0_mhz']}/{manifest['fclk1_mhz']} MHz"
    )

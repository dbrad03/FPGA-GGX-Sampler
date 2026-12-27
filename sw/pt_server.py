#!/usr/bin/env python3
"""The live path tracer's board side: takes a scene and cameras from the network, runs
frames back to back, sends the pictures.

    sudo python3 sw/pt_server.py deploy/pt_166.bit [MHZ]      (PYNQ; loads the bitstream)

A lower clock than it was built for takes less power and gives fewer paths a frame.

Two threads. One runs the tracer and never waits for the network; the other sends the
newest whole picture, so a slow link skips pictures and not frames. The limit that shares
out paths moves once a frame, by how far the last one was from its budget.
"""
import atexit
import json
import math
import select
import signal
import socket
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "pt"))
from board import (FRAME, HEADER, MAGIC, MESSAGE, PORT, SCENE, VIEW, VIEW_TAIL, VIEW_WORDS, WORDS, changes, frame_word, host_word,  # noqa: E402
                   receive)

START, CYCLES, PATHS, STATE_AT, PIC_AT, PIXELS, NAME, WORD, WORD_TO = 0, 1, 2, 3, 4, 5, 6, 8, 15      # registers of pt_axi
LONGEST = 64 << 20


def clock_divider(built, wanted=None):
    """Of the board's 1000 MHz, for the fastest clock that is neither above `wanted` nor what it was built for."""
    mhz = min(built, wanted or built)
    if not 20 <= mhz: raise SystemExit("a clock of 20 MHz or more, please")
    return math.ceil(1000 / mhz - .01)


class Board:
    """The real one. `regs` is pt_axi's registers, buffers are (array, physical address)."""
    def __init__(self, bitfile, mhz=None):
        from pynq import Clocks, Overlay, allocate
        about = json.loads(Path(bitfile).with_suffix(".json").read_text())
        if about["wns_ns"] < 0: raise SystemExit("this bitstream does not meet timing")
        divider = clock_divider(about["mhz"], mhz)
        self.mhz = 1000 / divider
        self.overlay = Overlay(str(bitfile), download=False)
        # Before the bitstream, not after: loading sets the clocks first, and a weak supply
        # should not meet the design at full speed even for a moment.
        self.overlay.clock_dict[0].update(enable=1, divisor0=divider, divisor1=1)
        self.overlay.download()
        if abs(Clocks.fclk0_mhz - self.mhz) > .1: raise SystemExit(f"the clock is {Clocks.fclk0_mhz} MHz, not {self.mhz}")
        print(f"{about['tag']} at {self.mhz:.1f} MHz", flush=True)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit("told to stop"))
        self.regs = self.overlay.pt_0.mmio.array
        self.allocate = allocate

    def buffer(self, n, dtype):
        b = self.allocate(shape=(n,), dtype=dtype, cacheable=True)
        return b, b.device_address


class Tracer:
    def __init__(self, board):
        self.board, self.regs = board, board.regs
        if self.regs[NAME] != 0x50543031: raise SystemExit("there is no tracer behind these registers")
        self.pixels = 0
        self.wait()
        atexit.register(self.wait)               # it writes to our memory until its frame is done

    def wait(self, seconds=2):
        until = time.monotonic() + seconds
        while self.regs[START] & 1:
            if time.monotonic() > until: raise RuntimeError("the tracer does not finish")
            time.sleep(1e-4)
        if self.regs[START] & 2: raise RuntimeError("a memory port reported an error")

    def write(self, words):
        """Host words. The upper parts of a word are often as they were."""
        last = [None] * 7
        for w in words.tolist():
            for i in range(7):
                if w[i] != last[i]: self.regs[WORD + i] = w[i]
            last = w
            self.regs[WORD_TO] = w[7]

    def scene(self, about):
        self.wait()
        self.order = about["order"]
        pixels = self.order[2] * self.order[3] * 16
        if pixels != self.pixels:
            self.state = self.board.buffer(pixels * 2, np.uint64)
            self.pictures = [self.board.buffer(pixels * 4, np.uint8) for _ in range(3)]
            self.pixels = pixels
        self.state[0][:] = 0
        self.state[0].flush()
        self.regs[STATE_AT], self.regs[PIXELS] = self.state[1], pixels
        self.threshold, self.count = 16. * 16, 0

    def start(self, view, picture):
        """`view` is the camera's words, history, budget and note."""
        words, history, *_ = view
        self.write(words)
        first = self.count == 0
        self.limit = 1 if first else int(min(65535, max(1, self.threshold)))
        start = 0 if first else (self.count * 2654435769 & 0xffffffff) * self.limit >> 32
        self.write(np.array([host_word(FRAME, 0, frame_word(self.order, int(first), 0 if first else history, self.limit, start))], np.uint32))
        self.regs[PIC_AT] = self.pictures[picture][1]
        self.regs[START] = 1

    def finish(self, budget):
        self.wait()
        cycles, paths = int(self.regs[CYCLES]), int(self.regs[PATHS])
        if self.count: self.threshold = min(65535., max(1., self.threshold * min(2., max(.5, cycles / (budget * 1e3 * self.board.mhz)))))
        self.count += 1
        return cycles, paths


class Client:
    def __init__(self, link, tracer):
        self.link, self.tracer = link, tracer
        self.lock = threading.Condition()
        self.view = self.newest = self.sending = None
        self.spent = self.sent = self.pictures = 0
        self.open = True

    def message(self):
        kind, n = MESSAGE.unpack(receive(self.link, MESSAGE.size))
        if n > LONGEST: raise ConnectionError("a message too long")
        data = receive(self.link, n)
        if kind == SCENE: self.tracer.scene(json.loads(data))
        elif kind == WORDS: self.tracer.wait(); self.tracer.write(np.frombuffer(data, "<u4").reshape(-1, 8))
        elif kind == VIEW:
            at = VIEW_WORDS * 32
            history, budget, note = VIEW_TAIL.unpack_from(data, at)
            self.view = np.frombuffer(data, "<u4", VIEW_WORDS * 8).reshape(-1, 8), min(history, 4080), min(1000., max(1., budget)), note
        else: raise ConnectionError(f"a message of kind {kind}")

    def send(self):
        shown = None
        try:
            while True:
                with self.lock:
                    self.sending = None
                    self.lock.wait_for(lambda: self.newest or not self.open)
                    if not self.open: return
                    (picture, head, note), self.newest = self.newest, None
                    self.sending = picture
                pixels = self.tracer.pictures[picture][0]
                pixels.invalidate()
                began = time.monotonic()
                new = np.asarray(pixels).view("<u4")
                if shown is None: shown = ~new                    # all of the first
                which, colours = changes(new, shown)
                self.spent += time.monotonic() - began
                self.sent += which.nbytes + colours.nbytes
                self.pictures += 1
                self.link.sendall(HEADER.pack(*head, which.nbytes + colours.nbytes, note))
                self.link.sendall(which)
                self.link.sendall(colours)
        except OSError:
            self.open = False

    def run(self):
        sender = threading.Thread(target=self.send, daemon=True)
        sender.start()
        frames, since = 0, time.monotonic()
        try:
            while self.open:
                while self.view is None or select.select([self.link], [], [], 0)[0]: self.message()
                view = self.view
                with self.lock:                                   # the one neither shown next nor being sent
                    busy = {self.sending, self.newest and self.newest[0]}
                    picture = next(i for i in range(3) if i not in busy)
                self.tracer.start(view, picture)
                cycles, paths = self.tracer.finish(view[2])
                with self.lock:
                    self.newest = picture, (MAGIC, self.tracer.count, cycles, paths, self.tracer.limit, round(self.tracer.board.mhz * 1000)), view[3]
                    self.lock.notify()
                frames += 1
                if frames == 300:
                    now = time.monotonic()
                    print(f"{300 / (now - since):.1f} frames a second; the last took {cycles / self.tracer.board.mhz / 1e3:.2f} ms for {paths} paths", flush=True)
                    n = max(1, self.pictures)
                    print(f"    {n / (now - since):.1f} pictures a second sent, {self.sent / n / 1e3:.0f} kB each, {self.spent / n * 1e3:.2f} ms to find what changed", flush=True)
                    self.spent = self.sent = self.pictures = 0
                    frames, since = 0, now
        except (ConnectionError, OSError) as e:
            print(f"client gone: {e}", flush=True)
        finally:
            with self.lock:
                self.open = False
                self.lock.notify()
            try: self.link.shutdown(socket.SHUT_RDWR)
            except OSError: pass
            sender.join()
            self.link.close()


def serve(board, port=PORT, once=False):
    tracer = Tracer(board)
    with socket.create_server(("", port)) as door:
        print(f"ready on port {door.getsockname()[1]}", flush=True)
        while True:
            link, who = door.accept()
            link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"client {who[0]}", flush=True)
            Client(link, tracer).run()
            if once: return


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3): raise SystemExit(__doc__)
    serve(Board(sys.argv[1], *map(float, sys.argv[2:])))

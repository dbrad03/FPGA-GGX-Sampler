#!/usr/bin/env python3
"""The board's server and the PC's viewer over a real socket, with a pretend tracer.

    python sim/test_pt_server.py

The pretend tracer keeps what is written to pt_axi's registers and paints its picture
from the frame's number. What it was told is compared with the files test_pt_frame.py
makes for the RTL, so both halves of the numbers a camera is turned into are checked too.
"""
import json
import socket
import subprocess
import sys
import tempfile
import threading
import time
import types
import zlib
import urllib.request
from pathlib import Path

import numpy as np

proj = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(proj / "pt"), str(proj / "sw")]
import pt_server                                                                # noqa: E402
import view                                                                     # noqa: E402
from board import camera_words, frame_word, places, save_scene                  # noqa: E402
from pack import surfaces_of, words_of                                                       # noqa: E402
from test_pt_core import rows                                                   # noqa: E402

RUN = .004                                   # seconds a pretend frame takes


class Registers:
    def __init__(self, board):
        self.board, self.reg, self.until = board, [0] * 16, 0
        # What a frame was started with is the whole scene, 1.3 MB: kept for the first and the
        # newest frame only. Of every frame, its own settings. Frames go on while a test hangs.
        self.first = self.last = None
        self.settings = []
        self.reg[6] = 0x50543031
        self.mem, self.sums = {}, []

    def __getitem__(self, i):
        if i == 0: return int(time.monotonic() < self.until)
        if i == 1: return int(self.mem.get("cycles", 2666667))
        if i == 2: return 1234
        return self.reg[i]

    def __setitem__(self, i, v):
        self.reg[i] = int(v)
        assert 0 <= self.reg[i] < 1 << 32
        if i == 15: self.mem[v >> 16, v & 0xffff] = sum(x << 32 * k for k, x in enumerate(self.reg[8:15]))
        if i == 0:
            assert time.monotonic() >= self.until, "started while busy"
            self.until = time.monotonic() + RUN
            picture = self.board.at[self.reg[4]]
            self.last = {k: x for k, x in self.mem.items() if k != "cycles"}
            if self.first is None: self.first = self.last
            self.settings.append(self.last[12, 0])
            order = self.board.order
            n = len(self.settings)
            here = places(order)
            # like the tracer, a frame changes some pixels and leaves the others
            some = (here * 7 + n * 13) % 97 < 40
            self.painted = np.where(some, (here * 31 + n * 977) & 0xffffff, self.painted) if n > 1 else here & 0xffffff
            picture.view("<u4")[:] = self.painted
            self.sums.append(zlib.crc32(self.painted.astype("<u4")))


class Buffer(np.ndarray):
    def flush(self): pass
    def invalidate(self): pass


class Board:
    mhz = 1000 / 6

    def __init__(self, order):
        self.at, self.order = {}, order
        self.regs = Registers(self)

    def buffer(self, n, dtype):
        b = np.zeros(n, dtype).view(Buffer)
        b.board = self
        where = 0x10000000 + len(self.at) * 0x1000000
        self.at[where] = b
        return b, where


def clocks():
    """The real Board, on a pretend library that notes what is set when."""
    log = []

    class Overlay:
        def __init__(self, bit, download=True):
            self.clock_dict = {0: {"enable": 1, "divisor0": 6, "divisor1": 1}, 1: {"enable": 0, "divisor0": 1, "divisor1": 1}}
            self.pt_0 = types.SimpleNamespace(mmio=types.SimpleNamespace(array=None))
            if download: self.download()

        def download(self):
            Clocks.fclk0_mhz = 1000 / (self.clock_dict[0]["divisor0"] * self.clock_dict[0]["divisor1"])
            log.append(Clocks.fclk0_mhz)

    class Clocks:
        fclk0_mhz = 60.

    sys.modules["pynq"] = types.SimpleNamespace(Overlay=Overlay, Clocks=Clocks, allocate=None)
    for wanted, want in (None, 1000 / 6), (50, 50), (125, 125), (100, 100), (90, 1000 / 12), (166.667, 1000 / 6), (400, 1000 / 6):
        log.clear()
        board = pt_server.Board(proj / "deploy/pt_166.bit", wanted)
        assert log == [board.mhz] and abs(board.mhz - want) < 1e-9, (wanted, log)
    print("clocks: set before the bitstream, never above what it was built for")


def main():
    clocks()
    d = Path(tempfile.mkdtemp())
    subprocess.run([proj / "pt/preview", "--scene", proj / "pt/assets/seven_face.pts", "--spp", "5", "--budget", "13", "--move", "7", "--yaw", "50",
                    "--allocate", "weights", "--weights", proj / "pt/assets/seven_face.weights", "--dump-rtl", d / "dump", "--out", d / "x"], check=True, stdout=subprocess.DEVNULL)
    words, about = words_of(d / "dump")
    frames = [list(map(int, r[1:])) for r in rows(d / "dump_live.txt") if r[0] == "frame"]
    for n, (even, history, limit, acc, *v) in enumerate(frames):
        got = [sum(x << 32 * i for i, x in enumerate(w[:7])) for w in camera_words(about["view"], 50 - (4 - n) * 7, 7, 6.3)]
        want = []
        for i, bits in (0, 24), (3, 24), (6, 18), (9, 18): want.append(sum((x & (1 << bits) - 1) << bits * k for k, x in enumerate(v[i:i + 3])))
        assert got == want, f"camera {n}: {got}, want {want}"
    print("cameras: the same as the model's")
    about.update(surfaces_of(proj / "pt/assets/seven_face.pts"))
    save_scene(d / "scene.ptb", words, about)

    board = Board(about["order"])
    server = threading.Thread(target=pt_server.serve, args=(board, 5199, True), daemon=True)
    server.start()
    time.sleep(.3)
    slow, arrived, receive = threading.Event(), [], view.receive

    def dawdle(link, n):
        data = receive(link, n)
        if n == view.HEADER.size: arrived.append(view.HEADER.unpack(data)[1])
        if slow.is_set(): time.sleep(.03)
        return data
    view.receive = dawdle
    link = socket.create_connection(("127.0.0.1", 5199))
    screen = view.Screen(link, d / "scene.ptb", 16.)
    threading.Thread(target=screen.listen, daemon=True).start()
    web = view.ThreadingHTTPServer(("127.0.0.1", 0), view.handler(screen))
    web.daemon_threads = True
    threading.Thread(target=web.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{web.server_port}"
    assert b"<canvas" in urllib.request.urlopen(url + "/").read()

    stream = urllib.request.urlopen(url + "/frames")
    seen, cameras, began = [], [], time.monotonic()
    where = places(about["order"])
    for n in range(150):
        slow.set() if 80 <= n < 100 else slow.clear()
        head = np.frombuffer(stream.read(32), "<u4")
        assert abs(int(head[1]) - 16000) < 2 or abs(int(head[1]) - 24000) < 2                                  # microseconds: cycles at the clock it said
        picture = np.frombuffer(stream.read(640 * 360 * 4), "<u4")
        assert (picture >> 24 == 255).all()
        cameras.append(tuple(head[4:8].view("<f4")))
        assert zlib.crc32(picture[where] & 0xffffff) == board.regs.sums[head[0] - 1], "not the picture of that frame, to the bit"
        seen.append(int(head[0]))
        if n == 50:
            urllib.request.urlopen(urllib.request.Request(url + "/view", json.dumps({"yaw": 36, "pitch": 7, "dist": 6.3, "still": False}).encode()))
            board.regs.mem["cycles"] = 4000000                                  # 24 ms: too slow
    print(f"{len(seen)} pictures, {len(seen) / (time.monotonic() - began):.0f} a second, of {len(board.regs.settings)} frames")
    assert seen == sorted(set(seen))
    assert max(np.diff(arrived)) > 2, "the board skipped no picture, so that is not tested"
    was = np.float32(24), 7, np.float32(6.3), 1
    new = np.float32(36), 7, np.float32(6.3), 0
    turn = cameras.index(new)                                                   # each picture says which camera it is from
    assert 50 < turn < 100 and cameras == [was] * turn + [new] * (150 - turn)
    first, last = board.regs.first, board.regs.last
    for w in words:
        if w[7] >> 16 == 9 and 2 <= w[7] & 0xffff <= 5: continue                 # the camera, which has moved
        assert first[w[7] >> 16, w[7] & 0xffff] == sum(x << 32 * i for i, x in enumerate(w[:7]))
    assert first[12, 0] == frame_word(about["order"], 1, 0, 1, 0)
    assert last[9, 2] == sum(x << 32 * i for i, x in enumerate(camera_words(about["view"], 36, 7, 6.3)[0][:7]))
    assert last[12, 0] & 1 == 0 and last[12, 0] >> 1 & 0xfff == 0
    limits = [f >> 13 & 0xffff for f in board.regs.settings]
    assert 0 < min(limits) and limits[-1] > max(limits[1:10])                   # slow frames ask for fewer paths
    for bad in b"{}", b'{"yaw": 1e99, "pitch": 7, "dist": 6, "still": true}', b"x":
        try: urllib.request.urlopen(urllib.request.Request(url + "/view", bad))
        except urllib.error.HTTPError as e: assert e.code == 400
        else: raise AssertionError("took nonsense")
    link.shutdown(socket.SHUT_RDWR)
    server.join(5)
    assert not server.is_alive(), "the server does not notice that the PC left"
    print("server and viewer: all as expected")


if __name__ == "__main__":
    main()

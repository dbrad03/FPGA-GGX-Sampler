"""What the PC and the board say to each other, for view.py and sw/pt_server.py.

To the board: {kind, bytes} and that many bytes. WORDS: writes for pt_axi's host port, 8
words of 32 bits each, the seventh and last being where to. VIEW: seven such writes for the
next frame, less the last (FRAME, which the board finishes), then history and budget.
To the PC: HEADER, then the picture in the order the pixels are taken, red green blue 0.
"""
import json
import math
import struct
import zlib

import numpy as np

PORT, WORDS, VIEW, SCENE = 5170, 1, 2, 3
MESSAGE = struct.Struct("<II")
HEADER = struct.Struct("<IIIIIII")           # MAGIC, frame, cycles, paths, limit, kHz, bytes
MAGIC = 0x50543031
VIEW_WORDS = 4
VIEW_TAIL = struct.Struct("<If")             # history, budget in ms
FRAME = 12                                   # the select of a frame's own settings, see pt_frame.sv


def host_word(select, address, value):
    return [value >> 32 * i & 0xffffffff for i in range(7)] + [select << 16 | address]


def pack(fields):                            # (value, bits), the first one lowest
    word = at = 0
    for value, bits in fields:
        assert -(1 << bits - 1) <= value < 1 << bits, (value, bits)
        word |= (value & (1 << bits) - 1) << at
        at += bits
    return word


def frame_word(order, even, history, limit, start):
    left, top, across, down, step_down, step_across = order
    return pack([(even, 1), (history, 12), (limit, 16), (start, 16), (left, 10), (top, 10), (across, 7), (down, 10), (step_down, 10), (step_across, 7)])


def camera_words(view, yaw, pitch, dist, fov=34, height=360):
    """The four settings a camera is, as Camera::steps() of preview.cpp has them."""
    at, origin, scale = np.array(view[:3]), np.array(view[3:6]), view[6]
    y, p = math.radians(yaw), math.radians(pitch)
    away = np.array([math.sin(y) * math.cos(p), math.sin(p), math.cos(y) * math.cos(p)])
    r = np.cross(-away, [0, 1, 0]); r /= np.linalg.norm(r)
    zoom = 2 * math.tan(math.radians(fov) / 2) / height
    fix = lambda v, bits: [math.floor(abs(x) * 2 ** bits + .5) * (1 if x >= 0 else -1) for x in map(float, v)]
    eye = fix((at + away * dist - origin) * scale, 17)
    return [host_word(9, i, pack([(x, bits) for x in v])) for i, v, bits in
            ((2, eye, 24), (3, fix(-away, 22), 24), (4, fix(r * zoom, 26), 18), (5, fix(np.cross(r, -away) * zoom, 26), 18))]


def places(order):
    """Where each pixel of the picture as sent belongs, counting along rows."""
    left, top, across, down, step_down, step_across = order
    chunk = np.arange(across * down, dtype=np.int64) * (step_down * across + step_across) % (across * down)
    first = (top + chunk // across) * 640 + left + chunk % across * 16
    return (first[:, None] + np.arange(16)).ravel()


def save_scene(path, words, about):
    head = json.dumps(about).encode()
    open(path, "wb").write(struct.pack("<I", len(head)) + head + zlib.compress(np.array(words, "<u4").tobytes()))


def load_scene(path):
    data = open(path, "rb").read()
    n, = struct.unpack_from("<I", data)
    return json.loads(data[4:4 + n]), np.frombuffer(zlib.decompress(data[4 + n:]), "<u4").reshape(-1, 8)


def receive(link, n):
    data = bytearray(n)
    view, at = memoryview(data), 0
    while at < n:
        got = link.recv_into(view[at:])
        if not got: raise ConnectionError("the other side left")
        at += got
    return data

#!/usr/bin/env python3
"""The live path tracer's screen, in a browser on this machine.

    python pt/view.py BOARD [--scene pt/out/scene.ptb] [--budget MS] [--http 8060]

Sends the scene (pt/pack.py makes it) to sw/pt_server.py on the board, then opens a page
on localhost: drag to turn, wheel to come closer, space to let it turn by itself,
F for the chip's picture as it comes. The budget is the time a frame may take on the chip.
"""
import argparse
import json
import socket
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from board import (HEADER, MAGIC, MESSAGE, PORT, SCENE, VIEW, VIEW_TAIL, WORDS, camera_words, change, load_scene, places, receive)

STILL = 4080               # paths a pixel's past may count for on the chip. While the camera moves none: view.html follows it


class Screen:
    def __init__(self, link, scene, budget):
        self.link, self.budget = link, budget
        self.about, words = load_scene(scene)
        self.where = places(self.about["order"])
        self.fresh = threading.Condition()
        self.newest, self.number, self.gone = None, 0, None
        self.sending = threading.Lock()
        self.say(SCENE, json.dumps({"order": self.about["order"]}).encode())
        self.say(WORDS, words.tobytes())
        self.look(24, 7, 6.3, True)

    def say(self, kind, data):
        with self.sending: self.link.sendall(MESSAGE.pack(kind, len(data)) + data)

    def look(self, yaw, pitch, dist, still):
        words = np.array(camera_words(self.about["view"], yaw, pitch, dist), "<u4")
        self.say(VIEW, words.tobytes() + VIEW_TAIL.pack(STILL if still else 0, self.budget, struct.pack("<4f", yaw, pitch, dist, still)))

    def listen(self):
        picture, shown = np.zeros(640 * 360, "<u4"), np.zeros(self.where.size, "<u4")
        try:
            while True:
                magic, frame, cycles, paths, limit, khz, n, note = HEADER.unpack(receive(self.link, HEADER.size))
                if magic != MAGIC or n > self.where.size * 5: raise ConnectionError("not a picture")
                change(shown, receive(self.link, n))
                picture[self.where] = shown | 0xff000000
                with self.fresh:
                    self.newest = np.array([frame, cycles * 1000 // max(1, khz), paths, limit], "<u4").tobytes() + note + picture.tobytes()
                    self.number += 1
                    self.fresh.notify_all()
        except (ConnectionError, OSError) as e:
            with self.fresh:
                self.gone = e
                self.fresh.notify_all()

    def next(self, after):
        with self.fresh:
            self.fresh.wait_for(lambda: self.number > after or self.gone)
            if self.gone: raise ConnectionError(self.gone)
            return self.number, self.newest


def handler(screen):
    page = (Path(__file__).parent / "view.html").read_bytes()
    scene = json.dumps({"at": screen.about["view"][:3], "floor": screen.about["floor"], "corners": screen.about["corners"]}).encode()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"        # a new connection for every camera is slow from Windows into WSL
        disable_nagle_algorithm = True

        def log_message(self, *_): pass

        def reply(self, code, kind="text/plain", body=b""):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/": return self.reply(200, "text/html; charset=utf-8", page)
            if self.path == "/scene": return self.reply(200, "application/json", scene)
            if self.path != "/frames": return self.reply(404)
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Connection", "close")                     # it ends when we do
            self.end_headers()
            n = 0
            try:
                while True:
                    n, data = screen.next(n)
                    self.wfile.write(data)
            except (ConnectionError, OSError): pass

        def do_POST(self):
            try:
                v = json.loads(self.rfile.read(min(1000, int(self.headers["Content-Length"]))))
                yaw, pitch, dist = (float(v[k]) for k in ("yaw", "pitch", "dist"))
                if not (abs(yaw) < 1e6 and -5 <= pitch <= 60 and 1.5 <= dist <= 9 and type(v["still"]) is bool): raise ValueError
            except (ValueError, KeyError, TypeError): return self.reply(400)
            try: screen.look(yaw, pitch, dist, v["still"])
            except OSError: return self.reply(503)
            self.reply(204)
    return Handler


def main():
    p = argparse.ArgumentParser()
    p.add_argument("board")
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--scene", default=str(Path(__file__).parent / "out/scene.ptb"))
    p.add_argument("--budget", type=float, default=16.0)
    p.add_argument("--http", type=int, default=8060)
    a = p.parse_args()
    link = socket.create_connection((a.board, a.port))
    link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    screen = Screen(link, a.scene, a.budget)
    threading.Thread(target=screen.listen, daemon=True).start()
    web = ThreadingHTTPServer(("127.0.0.1", a.http), handler(screen))
    web.daemon_threads = True
    print(f"open http://localhost:{a.http}", flush=True)
    try: web.serve_forever()
    except KeyboardInterrupt: pass


if __name__ == "__main__":
    main()

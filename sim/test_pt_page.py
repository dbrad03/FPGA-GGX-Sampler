#!/usr/bin/env python3
"""The viewer's page in a real browser, against pt/follow.py: python sim/test_pt_page.py

preview makes the frames of a camera that turns and then stands. A pretend board sends them
through pt/view.py, headless Chrome shows them, and what is on its canvas after some of
them is compared with the same sums in numpy. CHROME is the browser; the default is
Windows' own, from WSL. OUT=DIR keeps the pictures.
"""
import base64
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

proj = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(proj / "pt")]
import view                                                                     # noqa: E402
from board import HEADER, MAGIC, changes, encode, load_scene, places                     # noqa: E402
from follow import FRAME, Follow, smooth                                        # noqa: E402

CHROME = os.environ.get("CHROME", "/mnt/c/Program Files/Google/Chrome/Application/chrome.exe")
FRAMES, STAND, YAW, STEP = 60, 40, 24., 1.
LOOK_AT = 1, 2, 8, FRAMES - STAND, FRAMES - STAND + 1, FRAMES - STAND + 4, FRAMES     # pictures shown, counted from 1
SCRIPT = b"""<img src="/slow" hidden><script>
addEventListener("error", e => fetch("/say", {method: "POST", body: JSON.stringify({error: e.message})}));
let told = 0;
setInterval(() => {
  if (!last && note.textContent.length > 30 && !told) fetch("/say", {method: "POST", body: JSON.stringify({error: note.textContent})});
  if (!last || last.getUint32(0, true) === told) return;
  told = last.getUint32(0, true);
  const gl = canvas.getContext("webgl2"), p = new Uint8Array(640 * 360 * 4);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null); gl.readPixels(0, 0, 640, 360, gl.RGBA, gl.UNSIGNED_BYTE, p);
  let s = ""; for (let i = 0; i < p.length; i += 32768) s += String.fromCharCode(...p.subarray(i, i + 32768));
  fetch("/say", {method: "POST", body: JSON.stringify({frame: told, pixels: btoa(s)})});
}, 5);
</script>"""


def main():
    d = Path(tempfile.mkdtemp())
    subprocess.run([proj / "pt/preview", "--scene", proj / "pt/assets/seven_face.pts", "--raw", "--allocate", "weights", "--weights", proj / "pt/assets/seven_face.weights",
                    "--budget", "13", "--history", "0", "--yaw", str(YAW), "--move", str(STEP), "--stop", str(STAND), "--spp", str(FRAMES), "--tape", "--out", d / "t"],
                   check=True, stdout=subprocess.DEVNULL)
    tape = np.fromfile(d / "t.tape", FRAME)
    order = places(load_scene(proj / "pt/out/scene.ptb")[0]["order"])
    said, news = {}, threading.Condition()

    def board(door):
        link, _ = door.accept()
        threading.Thread(target=lambda: [None for _ in iter(lambda: link.recv(1 << 20), b"")], daemon=True).start()
        watching.wait()
        shown = np.full(order.size, 0xffffffff, "<u4")
        for n, f in enumerate(tape, 1):
            still = n > FRAMES - STAND
            colours = encode(f["light"]).astype("<u4").reshape(-1, 3)
            picture = (colours[:, 0] | colours[:, 1] << 8 | colours[:, 2] << 16)[order].astype("<u4")
            picture = b"".join(x.tobytes() for x in changes(picture, shown))
            note = struct.pack("<4f", YAW - max(0, FRAMES - STAND - n) * STEP, 7, 6.3, still)
            link.sendall(HEADER.pack(MAGIC, n, 2166667, int(f["paths"].sum()), 256, 166667, len(picture), note) + picture)
            with news:                                                          # every picture must be seen
                if not news.wait_for(lambda: n in said or "error" in said, 20): said["error"] = f"no picture {n}"
                if "error" in said: news.notify_all(); return

    watching = threading.Event()
    door = socket.create_server(("127.0.0.1", 0))
    threading.Thread(target=board, args=(door,), daemon=True).start()
    screen = view.Screen(socket.create_connection(door.getsockname()), proj / "pt/out/scene.ptb", 13.)
    threading.Thread(target=screen.listen, daemon=True).start()
    Page, over = view.handler(screen), threading.Event()
    get, post = Page.do_GET, Page.do_POST

    def do_GET(self):
        if self.path == "/": return self.reply(200, "text/html; charset=utf-8", (proj / "pt/view.html").read_bytes() + SCRIPT)
        if self.path == "/slow": over.wait(60); return self.reply(404)            # Chrome leaves when all has loaded
        if self.path == "/frames": watching.set()
        get(self)

    def do_POST(self):
        if self.path != "/say": return post(self)
        x = json.loads(self.rfile.read(int(self.headers["Content-Length"]))); self.reply(204)
        with news:
            if "error" in x: said["error"] = x["error"]
            else: said[x["frame"]] = np.frombuffer(base64.b64decode(x["pixels"]), "u1").reshape(360, 640, 4)[::-1, :, :3]
            news.notify_all()
    Page.do_GET, Page.do_POST = do_GET, do_POST
    web = view.ThreadingHTTPServer(("127.0.0.1", 0), Page); web.daemon_threads = True
    threading.Thread(target=web.serve_forever, daemon=True).start()

    windows = CHROME.startswith("/mnt/c/")
    profile = "/mnt/c/Windows/Temp/pt_page_test" if windows else str(d / "chrome")
    chrome = subprocess.Popen([CHROME, "--headless=new", "--no-first-run", "--enable-unsafe-swiftshader", "--window-size=1000,640", "--screenshot=" + ("C:\\Windows\\Temp\\pt_page_test\\x.png" if windows else str(d / "x.png")),
                               "--user-data-dir=" + ("C:\\Windows\\Temp\\pt_page_test" if windows else profile), f"http://localhost:{web.server_port}"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        with news: news.wait_for(lambda: FRAMES in said or "error" in said, 90)
    finally:
        over.set()
        try: chrome.wait(15)
        except subprocess.TimeoutExpired: chrome.kill()
        time.sleep(1); shutil.rmtree(profile, ignore_errors=True); shutil.rmtree(d, ignore_errors=True)
    assert "error" not in said, said["error"]
    assert FRAMES in said, "the page did not show the last picture"

    model, worst = Follow(), 0
    for n, f in enumerate(tape, 1):
        mean, _ = model.add(f)
        if n not in LOOK_AT: continue
        want = 255 * smooth(np.rint(255 * mean) / 255, model.apart())
        off = abs(said[n].astype(float) - want).max(-1)
        worst = max(worst, (off > 3).mean())
        print(f"picture {n}: {off.mean():.2f} of 255 apart on average, {(off > 3).mean():.2%} of the pixels by more than 3, most {off.max():.0f}")
        if "OUT" in os.environ: np.save(Path(os.environ["OUT"]) / f"page_{n}.npy", np.stack([said[n].astype(np.float32), want.astype(np.float32)]))
    assert worst < .005, "the page and follow.py disagree"
    print("the page shows what follow.py says")


if __name__ == "__main__":
    main()

"""An animated picture for each diagram: what the block is for, with nothing but SVG and CSS.

Each function draws on 1000 x 300. Points, lobes, boxes and curves are worked out here with
the method the hardware uses; the photographs of Seven, the robot of the live
demo, are the real renderer's (photos.py) and those of a ball are toy.py's. They move by the few classes in
MOVES, so they also move as plain <img>, and stand still for those who ask for that.
"""
import base64
import json
import math
from pathlib import Path

import numpy as np

from toy import vndf

HERE = Path(__file__).parent
CYAN, PINK, AMBER, VIOLET, GREEN, WHITE, DIM = "#22e6ff", "#ff5fae", "#ffb02e", "#a688ff", "#4dff9d", "#f2f6ff", "#8f9bb3"
MOVES = """
.fly{stroke-dasharray:9 91;animation:fly 3.2s linear infinite}.run{stroke-dasharray:7 7;animation:run 1s linear infinite}
.blink{animation:blink 2.4s ease-in-out infinite}.come{animation:come 6s ease-out infinite both}.bob{animation:bob 3s ease-in-out infinite}
.turn{transform-box:fill-box;transform-origin:center;animation:turn 14s linear infinite}
@keyframes fly{from{stroke-dashoffset:9}to{stroke-dashoffset:-91}}@keyframes run{to{stroke-dashoffset:-14}}
@keyframes blink{50%{opacity:.25}}@keyframes come{0%{opacity:0}8%,88%{opacity:1}100%{opacity:0}}
@keyframes bob{50%{transform:translateY(-5px)}}@keyframes turn{to{transform:rotate(360deg)}}
@keyframes f0{0%,22%{opacity:1}28%,100%{opacity:0}}@keyframes f1{0%,22%{opacity:0}28%,47%{opacity:1}53%,100%{opacity:0}}
@keyframes f2{0%,47%{opacity:0}53%,72%{opacity:1}78%,100%{opacity:0}}@keyframes f3{0%,72%{opacity:0}78%,97%{opacity:1}100%{opacity:0}}
.f0{animation:f0 8s infinite}.f1{animation:f1 8s infinite}.f2{animation:f2 8s infinite}.f3{animation:f3 8s infinite}
@media(prefers-reduced-motion:reduce){*{animation:none!important}.fly{display:none}.f0,.f1,.f2{opacity:0}}
"""
f = lambda x: f"{x:.1f}".rstrip("0").rstrip(".")
come = lambda after: f'class="come" style="animation-delay:{after - 5.2:.2f}s"'    # all there at first, then again one by one


# ------------------------------------------------------------- small things to draw with
def photo(name, x, y, w, h, extra=""):
    data = base64.b64encode((HERE / "img" / f"{name}.png").read_bytes()).decode()
    return f'<image x="{x}" y="{y}" width="{w}" height="{h}" preserveAspectRatio="none" {extra} href="data:image/png;base64,{data}"/>'


def frame(x, y, w, h, colour=CYAN, r=6): return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="none" stroke="{colour}" stroke-width="2"/>'


def say(x, y, text, colour=WHITE, size=14, anchor="middle", weight=500):
    return "".join(f'<text x="{f(x)}" y="{f(y + 17 * i)}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}" style="fill:{colour}">{t}</text>' for i, t in enumerate(text.split("\n")))


def line(points, colour=CYAN, w=2, glow=True, cls="", dash="", tip=False, delay=0):
    p = " ".join(f"{f(x)},{f(y)}" for x, y in points)
    base = f'fill="none" stroke="{colour}" stroke-linecap="round" stroke-linejoin="round" points="{p}"'
    s = f'<polyline {base} stroke-width="{w * 3.4:g}" opacity=".16"/>' if glow else ""
    s += f'<polyline {base} stroke-width="{w}"' + (f' class="{cls}"' if cls else "") + (f' stroke-dasharray="{dash}"' if dash else "") + (f' style="animation-delay:{delay}s"' if delay else "") + "/>"
    return s + (arrow(points[-2], points[-1], colour) if tip else "")


def photon(points, colour=WHITE, w=4, delay=0, secs=3.2):
    p = " ".join(f"{f(x)},{f(y)}" for x, y in points)
    return f'<polyline class="fly" pathLength="100" fill="none" stroke="{colour}" stroke-width="{w}" stroke-linecap="round" stroke-linejoin="round" points="{p}" style="animation-delay:{delay}s;animation-duration:{secs}s"/>'


def arrow(a, b, colour, size=9):
    n = math.atan2(b[1] - a[1], b[0] - a[0])
    p = [b] + [(b[0] - size * math.cos(n + k), b[1] - size * math.sin(n + k)) for k in (.45, -.45)]
    return f'<polygon fill="{colour}" points="{" ".join(f"{f(x)},{f(y)}" for x, y in p)}"/>'


def dot(x, y, r=4, colour=CYAN, extra=""): return f'<circle cx="{f(x)}" cy="{f(y)}" r="{r}" fill="{colour}" {extra}/>'


def ring(x, y, r, colour=CYAN, w=2, fill="none", extra=""): return f'<circle cx="{f(x)}" cy="{f(y)}" r="{f(r)}" fill="{fill}" stroke="{colour}" stroke-width="{w}" {extra}/>'


FEET = .42                                             # how far along the cutout they are
SEVEN = json.loads((HERE / "img/outline.json").read_text())


def seven(x, floor, h):
    """Seven standing at x, h pixels from feet to wing tips. Where a point of the cutout lands is place()'s."""
    w = h * SEVEN["size"][0] / SEVEN["size"][1]
    return photo("cutout", f(x - w * FEET), f(floor - h), f(w), f(h))


def ground(y, x0=0, x1=1000): return f'<rect x="{x0}" y="{y}" width="{x1 - x0}" height="{300 - y}" fill="url(#floor)"/><path d="M{x0} {y}H{x1}" stroke="{PINK}" stroke-width="1.5" opacity=".75"/>'


def eye(x, y, s=1):
    return f'<g transform="translate({f(x)} {f(y)}) scale({s})"><rect x="-30" y="-15" width="34" height="30" rx="5" fill="#151d2e" stroke="{WHITE}" stroke-width="2"/><path d="M4 -7L18 -14V14L4 7z" fill="#151d2e" stroke="{WHITE}" stroke-width="2"/><circle cx="-13" cy="0" r="6" fill="{CYAN}"/></g>'


def lamp(x, y, r=26):
    return f'<circle cx="{x}" cy="{y}" r="{r * 2.1}" fill="url(#sun)"/>' + dot(x, y, r, "#fff3d0")


unit2 = lambda x, y: (x / math.hypot(x, y), y / math.hypot(x, y))


def number(x, y, n, colour): return f'<circle cx="{f(x)}" cy="{f(y)}" r="12" fill="#06070d" stroke="{colour}" stroke-width="2"/>' + say(x, y + 5, n, colour, 14, weight=700)


DEFS = f"""<defs>
<radialGradient id="steel" cx=".35" cy=".3" r=".8"><stop offset="0" stop-color="#b9cbe6"/><stop offset=".35" stop-color="#4a6184"/><stop offset="1" stop-color="#0d1524"/></radialGradient>
<radialGradient id="sun"><stop offset="0" stop-color="#ffe9b0" stop-opacity=".6"/><stop offset="1" stop-color="#ffb02e" stop-opacity="0"/></radialGradient>
<linearGradient id="floor" x2="0" y2="1"><stop offset="0" stop-color="#ff5fae" stop-opacity=".16"/><stop offset="1" stop-color="#22e6ff" stop-opacity=".02"/></linearGradient>
</defs>"""


# ------------------------------------------------------------- the pictures
def system():
    s = '<rect x="40" y="38" width="340" height="200" rx="12" fill="#0d1422" stroke="#8f9bb3" stroke-width="2"/><path d="M10 252H410L388 270H32z" fill="#151d2e" stroke="#8f9bb3" stroke-width="2"/>'
    s += "".join(f'<g class="f{k}">{photo(n, 50, 48, 320, 180)}</g>' for k, n in enumerate(("seven_1", "seven_4", "seven_20", "seven")))
    s += f'<path class="bob" d="M300 170l0 30 8-7 6 13 6-3-6-12h11z" fill="{WHITE}" stroke="#06070d" stroke-width="1.5"/>'
    wire = [(412, 200), (470, 200), (520, 150), (596, 150)]
    s += line(wire, "#4a5875", 5, False) + photon(wire[::-1], CYAN, 5) + photon(wire[::-1], CYAN, 5, 1.1) + photon(wire, AMBER, 5, .5)
    s += say(500, 108, "changed pixels", CYAN) + say(470, 235, "where you look from", AMBER)
    s += '<rect x="600" y="40" width="360" height="216" rx="12" fill="#07261f" stroke="#4dff9d" stroke-width="2"/>'
    s += "".join(ring(x, y, 7, "#4dff9d", 2, "#06070d") for x in (618, 942) for y in (58, 238))
    s += "".join(f'<rect x="{x}" y="{y}" width="58" height="42" rx="3" fill="#10151f" stroke="{AMBER}" stroke-width="1.5"/>' for x, y in ((650, 68), (650, 184))) + say(679, 94, "DDR", AMBER) + say(679, 210, "DDR", AMBER)
    for k in range(9): s += f'<path d="M{762 + 17 * k} 72v-12M{762 + 17 * k} 224v12" stroke="#c9d2e3" stroke-width="3"/>'
    s += f'<rect x="750" y="72" width="160" height="152" rx="6" fill="#0c1220" stroke="{CYAN}" stroke-width="2.5"/>'
    for k in range(36):
        x, y = 766 + k % 9 * 15, 88 + k // 9 * 15
        s += f'<rect x="{x}" y="{y}" width="10" height="10" fill="{(CYAN, VIOLET, PINK)[k * 7 % 3]}" class="blink" style="animation-delay:-{k * 13 % 24 / 10}s"/>'
    s += say(830, 172, "traces light", WHITE, 15, weight=700) + say(830, 194, "ZYNQ-7020", DIM, 13)
    s += line([(708, 89), (750, 110)], CYAN, 2, cls="run") + line([(750, 190), (708, 205)], CYAN, 2, cls="run")
    return s + say(210, 292, "you drag, the picture clears up", DIM) + say(780, 284, "a board the size of your hand", DIM)


def link():
    s = photo("sent", 40, 40, 288, 162) + frame(40, 40, 288, 162, DIM) + say(184, 228, "the last picture sent", DIM)
    s += say(364, 128, "+", WHITE, 34)
    s += '<rect x="400" y="40" width="288" height="162" rx="6" fill="#02030a"/>' + photo("changed", 400, 40, 288, 162, 'class="blink" style="image-rendering:pixelated"') + frame(400, 40, 288, 162) + say(544, 228, "only what changed goes over the wire", CYAN)
    s += say(709, 128, "=", WHITE, 30) + photo("now", 730, 60, 230, 129) + frame(730, 60, 230, 129, GREEN) + say(845, 228, "the new picture, whole", GREEN)
    wire = [(40, 262), (960, 262)]
    return s + line(wire, "#33405a", 4, False) + "".join(photon(wire, CYAN, 6, k * .8) for k in range(4))


def viewer():
    s = ""
    for x, n, t, c in ((22, "past", "a moment ago, from there", VIOLET), (266, "moved", "moved to where you are now", AMBER), (510, "fresh", "this frame's new light", PINK), (754, "mixed", "mixed and filtered", GREEN)):
        s += f'<rect x="{x}" y="58" width="224" height="126" rx="6" fill="#02030a"/>' + photo(n, x, 58, 224, 126) + frame(x, 58, 224, 126, c) + say(x + 112, 210, t, c)
    s += say(256, 130, "›", WHITE, 26) + say(500, 130, "+", WHITE, 22) + say(744, 130, "=", WHITE, 22)
    s += say(378, 240, "Black: nothing was seen there before,\nso the new light counts alone.", DIM)
    s += line([(134, 44), (134, 28), (378, 28), (378, 50)], VIOLET, 2, cls="run", tip=True)
    return s


def ports():
    s, x = "", 60
    for bits, name, c in ((28, "red", "#ff5f6d"), (28, "green", GREEN), (28, "blue", "#5aa2ff"), (6, "part", VIOLET), (12, "count", AMBER), (16, "path no.", PINK), (10, "", "#33405a")):
        w = bits * 6.9
        s += f'<rect x="{f(x)}" y="54" width="{f(w - 3)}" height="50" rx="4" fill="{c}" fill-opacity=".22" stroke="{c}" stroke-width="2"/>' + say(x + w / 2, 76, name, c, 14, weight=650) + say(x + w / 2, 95, str(bits), DIM, 13)
        x += w
    s += say(500, 34, "All that a pixel remembers: 128 bits", WHITE, 16, weight=650) + say(156 + 98 * 2, 128, "its mean light so far", DIM)
    for k in range(20): s += f'<rect x="{62 + k * 44}" y="186" width="36" height="36" rx="4" fill="{CYAN if k == 9 else "#101a2c"}" fill-opacity="{.9 if k == 9 else 1}" stroke="{CYAN}" stroke-width="1.5" class="{"blink" if k == 9 else ""}"/>'
    s += line([(60, 250), (440, 250)], CYAN, 2, cls="run") + say(250, 276, "read, 16 beats at a time", CYAN) + line([(560, 250), (940, 250)], GREEN, 2, cls="run") + say(750, 276, "written back in the same place", GREEN)
    return s + say(476, 172, "DDR memory", AMBER) + say(500, 256, "trace", WHITE, 15, weight=700)


def frame_():
    from math import gcd
    s = photo("seven", 40, 42, 384, 216, 'opacity=".5"') + frame(40, 42, 384, 216)
    across, down = 16, 24                                    # drawn coarser than 40 x 360
    total, step = across * down, 235
    assert gcd(step, total) == 1
    for k in range(60):
        at = k * step % total; x, y = at % across, at // across
        s += f'<rect x="{40 + x * 24}" y="{42 + y * 9}" width="24" height="9" fill="{CYAN}" {come(k * .07)}/>'
    s += say(232, 284, "16 pixels at a time, from all over", CYAN)
    s += photo("weights", 490, 42, 200, 112) + frame(490, 42, 200, 112, AMBER) + say(590, 176, "who matters more", AMBER)
    s += say(840, 34, "a path whenever the sum fills up", WHITE)
    acc, bars = .3, []
    for k in range(24):
        acc += (.28, .28, .28, .28, .7, .95, .95, .95, .7, .7, .28, .28)[k % 12]; go = acc >= 1; bars.append((min(acc, 1.4), go)); acc -= go
    for k, (v, go) in enumerate(bars):
        x = 736 + k * 9.2
        s += f'<rect x="{f(x)}" y="{f(154 - v * 70)}" width="6.4" height="{f(v * 70)}" fill="{AMBER if go else "#3b4a68"}"/>' + (dot(x + 3, 170, 3, WHITE) if go else "")
    s += f'<path d="M730 84H962" stroke="{PINK}" stroke-width="1.5" stroke-dasharray="5 4"/>' + say(966, 88, "limit", PINK, 13, "start")
    for k, (n, t) in enumerate(((2, "sky"), (3, "floor"), (16, "Seven's head"))):
        s += say(580, 214 + 28 * k, t, WHITE, 14, "end") + "".join(dot(600 + 16 * i, 209 + 28 * k, 5, AMBER) for i in range(n))
    return s + say(850, 206, "one dot, one path", DIM)


def blend():
    rng = np.random.default_rng(3); x = np.clip(rng.gamma(1.1, .42, 60), 0, 1.75); mean = np.cumsum(x) / np.arange(1, 61); y = lambda v: 226 - v * 100
    s = f'<path d="M60 226H700" stroke="{DIM}" stroke-width="1.5"/>' + "".join(dot(66 + 10.6 * k, y(v), 3.2, PINK, come(k * .05)) for k, v in enumerate(x))
    pts = [(66 + 10.6 * k, y(v)) for k, v in enumerate(mean)]
    s += line(pts, CYAN, 3) + photon(pts, WHITE, 5, 0, 5) + say(380, 252, "paths this pixel has had", DIM) + say(80, 34, "each path: a wild guess", PINK, 14, "start") + say(690, y(mean[-1]) - 34, "their mean: settles", CYAN, 14, "end")
    for k, n in enumerate((1, 2, 4, 8, 60)):
        v = mean[n - 1] / 1.1; c = f"rgb({int(min(255, 60 + 150 * v))},{int(min(255, 90 + 190 * v))},{int(min(255, 110 + 200 * v))})"
        s += f'<rect x="760" y="{40 + 43 * k}" width="60" height="37" rx="5" fill="{c}"/>' + say(836, 64 + 43 * k, f"after {n}", WHITE if n == 60 else DIM, 14, "start")
    return s + say(860, 284, "the same pixel on your screen", DIM)


def core():
    s = lamp(400, 44) + ground(252) + seven(740, 254, 236) + eye(70, 84, 1.25)
    path = [(96, 86), (732, 131), (530, 252), (411, 62)]
    s += line([(96, 86), (190, 252), (300, 190)], VIOLET, 1.2, False, dash="5 6") + line([(96, 86), (165, 12)], VIOLET, 1.2, False, dash="5 6")
    s += line(path, CYAN, 2.5) + photon(path, WHITE, 6)
    for (x, y), n, t, col, dx, dy, an in zip(path, "1234", ("look through a pixel", "hit Seven, pick\na way to bounce", "bounce off the floor", "find a light:\ncolour the pixel"), (CYAN, PINK, PINK, AMBER), (24, -150, 0, -62), (-14, -62, 34, -36), ("start", "middle", "middle", "end")):
        s += number(x, y, n, col) + say(x + dx, y + dy, t, col, 14, an)
    return s + say(300, 226, "127 more at the same time", VIOLET, 13, "start")


def rays():
    s = ground(258) + eye(60, 150, 1.4)
    gx, gy, n = 190, 66, 7
    for k in range(n + 1): s += f'<path d="M{gx + 24 * k} {gy}v168M{gx} {gy + 24 * k}h168" stroke="#2f5a78" stroke-width="1.2"/>'
    px, py = gx + 24 * 4, gy + 24 * 2
    s += f'<rect x="{px}" y="{py}" width="24" height="24" fill="{CYAN}" fill-opacity=".3" stroke="{CYAN}" stroke-width="2"/>'
    s += say(274, 256 - 6, "the picture's pixels", DIM)
    bh = 218; bw = round(bh * SEVEN["size"][0] / SEVEN["size"][1]); bx, by = 650, 40
    s += f'<rect x="{bx}" y="{by}" width="{bw}" height="{bh}" fill="{AMBER}" fill-opacity=".05" stroke="{AMBER}" stroke-width="2" stroke-dasharray="8 6"/>' + say(bx + bw / 2, 30, "the box around the scene", AMBER)
    s += seven(bx + bw * FEET, by + bh, bh)
    a = (86, 150); aim = (px + 13, py + 9); k = (bx - a[0]) / (aim[0] - a[0]); hit = (bx, a[1] + (aim[1] - a[1]) * k)
    hit = (bx, max(hit[1], 60))
    s += line([a, aim], CYAN, 2) + line([aim, hit], CYAN, 2) + photon([a, aim, hit], WHITE, 5) + line([hit, (724, hit[1] - 14)], PINK, 2.5, tip=True) + dot(*hit, 6, PINK) + say(bx - 12, hit[1] + 28, "start here:\nskip the empty air", PINK, 14, "end")
    s += f'<circle cx="{px + 12}" cy="{py + 12}" r="46" fill="none" stroke="{WHITE}" stroke-width="1" opacity=".5"/><path d="M{px + 50} {py + 38}L440 176" stroke="{WHITE}" opacity=".5"/>'
    s += f'<rect x="440" y="160" width="86" height="86" fill="#0b1830" stroke="{CYAN}" stroke-width="2"/>'
    g1, g2 = .7548776662, .5698402910
    for i in range(1, 25): s += dot(440 + 86 * ((.5 + i * g1) % 1), 160 + 86 * ((.5 + i * g2) % 1), 2.6, CYAN, f'{come(i * .16)}')
    return s + say(538, 200, "a new spot\nin the pixel\neach time", CYAN, 13, "start")


def shapes(x, y, h):
    """Seven's outline as short pieces, for a tree of boxes in two dimensions."""
    k = h / SEVEN["size"][1]; p = [(x + a * k, y + b * k) for a, b in SEVEN["points"]]
    return list(zip(p, p[1:]))


def around(q): xs, ys = [p[0] for a in q for p in a], [p[1] for a in q for p in a]; return min(xs), min(ys), max(xs), max(ys)


def tree(q):
    if len(q) <= 3: return dict(box=around(q), leaf=q)
    b = around(q); k = 0 if b[2] - b[0] > b[3] - b[1] else 1
    q = sorted(q, key=lambda a: a[0][k] + a[1][k]); m = len(q) // 2
    return dict(box=b, kids=[tree(q[:m]), tree(q[m:])])


def slab(o, d, b):
    near, far = 0, 1e9
    for k in 0, 1:
        t = sorted((b[k + 2 * j] - o[k]) / d[k] for j in (0, 1)); near, far = max(near, t[0]), min(far, t[1])
    return near if near <= far else None


def search():
    q = shapes(330, 14, 270); root = tree(q); o, d = (60, 40), (1, .36)
    n = math.hypot(*d); d = d[0] / n, d[1] / n
    looked, best, stack, tested = [], 1e9, [(0, root, 0)], []
    while stack:
        t, node, deep = stack.pop()
        if t >= best: continue
        if "leaf" in node:
            for a, b in node["leaf"]:
                e = b[0] - a[0], b[1] - a[1]; det = d[0] * e[1] - d[1] * e[0]
                if abs(det) < 1e-9: continue
                w = a[0] - o[0], a[1] - o[1]; t1 = (w[0] * e[1] - w[1] * e[0]) / det; u = (w[0] * d[1] - w[1] * d[0]) / det
                tested.append((a, b)); best = min(best, t1) if 0 <= u <= 1 and t1 > 0 else best
            continue
        hits = []
        for kid in node["kids"]:
            t1 = slab(o, d, kid["box"]); looked.append((kid["box"], t1 is not None, deep)); hits += [(t1, kid, deep + 1)] if t1 is not None else []
        stack += sorted(hits, key=lambda h: -h[0])
    s = "".join(line([a, b], "#5d6c8c", 2, False) for a, b in q)
    for k, (b, hit, deep) in enumerate(looked):
        c = (CYAN if hit else "#46536e")
        s += f'<rect x="{f(b[0] - 3)}" y="{f(b[1] - 3)}" width="{f(b[2] - b[0] + 6)}" height="{f(b[3] - b[1] + 6)}" rx="3" fill="{c}" fill-opacity="{.07 if hit else 0}" stroke="{c}" stroke-width="{2 if hit else 1.2}" {"" if hit else "stroke-dasharray=" + chr(34) + "4 5" + chr(34)} {come(k * .32)}/>'
    s += "".join(line([a, b], AMBER, 4) for a, b in tested)
    end = o[0] + d[0] * best, o[1] + d[1] * best
    s += eye(56, 40, .9) + line([(76, 46), end], WHITE, 2) + photon([(76, 46), end], CYAN, 5) + dot(*end, 6, PINK) + say(end[0] - 26, end[1] + 34, "hit!", PINK, 16, "end", 700)
    s += say(30, 150, "Only look inside a box\nthe ray goes through.", CYAN, 15, "start") + say(30, 214, f"This ray: {len(looked)} boxes and {len(tested)} pieces\ntested, of {len(q)} pieces in all.", WHITE, 14, "start")
    s += say(690, 74, "Boxes in boxes, down to\na few triangles each", DIM, 14, "start") + line([(684, 80), (600, 100)], DIM, 1.2, False)
    s += say(690, 176, "bright: the ray goes in", CYAN, 14, "start") + say(690, 200, "dashed: missed, all inside skipped", DIM, 14, "start") + say(690, 224, "amber: tested piece by piece", AMBER, 14, "start")
    return s


def tests():
    b = (190, 80, 400, 210); o, d = (40, 60), (1, .27); s = f'<rect x="{b[0]}" y="{b[1]}" width="{b[2] - b[0]}" height="{b[3] - b[1]}" fill="{CYAN}" fill-opacity=".08" stroke="{CYAN}" stroke-width="2.5"/>'
    at = lambda t: (o[0] + d[0] * t, o[1] + d[1] * t)
    tx, ty = sorted(((b[k] - o[0]) for k in (0, 2))), sorted((b[k] - o[1]) / d[1] for k in (1, 3))
    s += "".join(f'<path d="M{b[k]} 20V270" stroke="{PINK}" stroke-dasharray="5 6"/>' for k in (0, 2)) + "".join(f'<path d="M30 {b[k]}H460" stroke="{AMBER}" stroke-dasharray="5 6"/>' for k in (1, 3))
    s += line([o, at(420)], WHITE, 2) + photon([o, at(420)], CYAN, 5)
    near, far = max(tx[0], ty[0]), min(tx[1], ty[1])
    s += line([at(near), at(far)], CYAN, 4) + dot(*at(near), 7, GREEN) + dot(*at(far), 7, GREEN) + say(at(near)[0] - 12, at(near)[1] + 26, "in", GREEN, 15, "end", 700) + say(at(far)[0] + 12, at(far)[1] - 12, "out", GREEN, 15, "start", 700)
    s += say(245, 292, "in before out: the box is hit", WHITE)
    A, B, Cc = (600, 240), (900, 220), (720, 40)
    pt = lambda u, v: (A[0] + u * (B[0] - A[0]) + v * (Cc[0] - A[0]), A[1] + u * (B[1] - A[1]) + v * (Cc[1] - A[1]))
    n = 9
    for i in range(n):
        for j in range(n - i):
            corners = [[pt(i / n, j / n), pt((i + 1) / n, j / n), pt(i / n, (j + 1) / n)]] + ([[pt((i + 1) / n, j / n), pt((i + 1) / n, (j + 1) / n), pt(i / n, (j + 1) / n)]] if i + j < n - 1 else [])
            for p in corners: s += f'<polygon points="{" ".join(f"{f(x)},{f(y)}" for x, y in p)}" fill="rgb({int(40 + 215 * i / n)},{int(60 + 120 * (1 - (i + j) / n))},{int(90 + 165 * j / n)})" opacity=".75"/>'
    s += line([A, B, Cc, A], VIOLET, 2.5)
    h = pt(.35, .33); s += line([(520, 40), h], WHITE, 2) + photon([(520, 40), h], CYAN, 5) + ring(*h, 8, WHITE, 2.5) + dot(*h, 3, WHITE)
    s += line([A, pt(.35, 0)], PINK, 4, tip=True) + line([pt(.35, 0), h], CYAN, 4, tip=True) + say(*(pt(.175, -.1)), "u", PINK, 17, weight=700) + say(pt(.35, .15)[0] + 14, pt(.35, .15)[1], "v", CYAN, 17, "start", 700)
    return s + say(760, 292, "u and v say where in the triangle, t how far", WHITE)


def hit():
    s = ""
    for x0, smooth, title in ((250, False, "each triangle's own direction"), (750, True, "directions mixed between corners")):
        n, r, cy = 9, 150, 235; an = [math.pi - math.pi * k / n for k in range(n + 1)]; p = [(x0 + r * math.cos(a), cy - r * math.sin(a)) for a in an]
        light = np.array([-.55, .83])
        for (a, b, p0, p1) in zip(an, an[1:], p, p[1:]):
            m = 12
            for k in range(m):
                w0, w1 = k / m, (k + 1) / m; u = (w0 + w1) / 2 if smooth else .5
                nn = np.array([math.cos(a) * (1 - u) + math.cos(b) * u, math.sin(a) * (1 - u) + math.sin(b) * u]); nn /= np.linalg.norm(nn); v = max(.06, float(nn @ light))
                shade = f"rgb({int(16 + 110 * v)},{int(40 + 200 * v)},{int(56 + 198 * v)})"
                c0 = [p0[j] + (p1[j] - p0[j]) * w0 for j in (0, 1)]; c1 = [p0[j] + (p1[j] - p0[j]) * w1 for j in (0, 1)]
                s += f'<polygon points="{f(x0)},{cy} {f(c0[0])},{f(c0[1])} {f(c1[0] + .4)},{f(c1[1])}" style="fill:{shade};stroke:{shade}"/>'
                if k % 4 == 1: s += line([c0, (c0[0] + nn[0] * 26, c0[1] - nn[1] * 26)], AMBER if smooth else PINK, 1.8, False, tip=False)
        s += line(p, WHITE, 1.5, False) + say(x0, 272, title, AMBER if smooth else PINK, 15, weight=600)
    s += say(500, 60, "same flat triangles", WHITE) + line([(440, 66), (352, 92)], DIM, 1.2, False, tip=True) + line([(560, 66), (648, 92)], DIM, 1.2, False, tip=True)
    return s + say(250, 292, "looks like a gem", DIM) + say(750, 292, "looks round", DIM)


def miss():
    s = photo("skyview", 40, 40, 356, 200) + frame(40, 40, 356, 200, VIOLET) + say(218, 266, "the sky, with its lamps", VIOLET)
    s += line([(410, 140), (470, 140)], WHITE, 2.5, tip=True) + say(440, 122, "fold", WHITE)
    s += f'<g>{photo("skymap", 490, 40, 200, 200)}</g><path d="M590 40L690 140L590 240L490 140z" fill="none" stroke="{CYAN}" stroke-width="1.5" stroke-dasharray="6 5"/>' + frame(490, 40, 200, 200) + say(590, 266, "all directions in one square", CYAN)
    s += say(590, 145, "up", WHITE, 14, weight=700) + say(498, 58, "down", "#0a0d16", 13, "start", 700)
    s += "".join(f'<rect x="740" y="{40 + 8 * k}" width="230" height="8.5" fill="rgb({int(120 * math.exp(-k / 5) + 14)},{int(30 * math.exp(-k / 5) + 16)},{int(80 * math.exp(-k / 5) + 34)})"/>' for k in range(25))
    for k in range(8): z = 1.3 ** k; s += f'<path d="M740 {f(72 + 14 * z)}H970" stroke="{CYAN}" stroke-width="{f(.4 + .22 * k)}" opacity="{f(min(1, .1 + .13 * k))}"/>'
    for k in range(-6, 7): s += f'<path d="M{855 + k * 6} 86L{855 + k * 38} 240" stroke="{CYAN}" stroke-width="1" opacity=".35"/>' if abs(k * 38) <= 114 else ""
    return s + frame(740, 40, 230, 200, PINK) + say(855, 266, "the floor fades into fog", PINK)


def aim():
    s, t = "", math.radians(-28)
    cx, cy, r = 250, 330, 200
    s += f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="url(#steel)"/>'
    p = (cx + r * math.sin(-t), cy - r * math.cos(t)); n = (math.sin(-t), -math.cos(t)); x = (math.cos(t), math.sin(-t))
    go = lambda a, k: (p[0] + a[0] * k, p[1] + a[1] * k)
    v = (-.42, -.91)
    s += eye(p[0] + v[0] * 150 - 10, p[1] + v[1] * 128, 1) + line([p, go(n, 92)], AMBER, 3, tip=True) + line([go(x, -86), go(x, 86)], PINK, 3, tip=True) + line([go(v, 118), p], CYAN, 2.5) + photon([go(v, 118), p], WHITE, 5) + dot(*p, 6, WHITE)
    s += say(*go(n, 108), "straight out", AMBER, 14, "start") + say(go(x, 92)[0] + 6, go(x, 92)[1] + 6, "along", PINK, 14, "start") + say(250, 290, "on Seven, at any tilt", WHITE)
    s += line([(480, 150), (590, 150)], WHITE, 3, cls="run", tip=True) + say(535, 132, "turn it", WHITE, 15, weight=650)
    q = (770, 236); a = math.atan2(v[0], -v[1]) - math.atan2(n[0], -n[1]); w = (math.sin(a), -math.cos(a))
    go = lambda a, k: (q[0] + a[0] * k, q[1] + a[1] * k)
    s += f'<rect x="640" y="236" width="260" height="22" fill="#17a5b8" fill-opacity=".35"/>' + line([go((-1, 0), 130), go((1, 0), 130)], PINK, 3, tip=True) + line([q, go((0, -1), 140)], AMBER, 3, tip=True) + line([go(w, 150), q], CYAN, 2.5) + photon([go(w, 150), q], WHITE, 5) + dot(*q, 6, WHITE)
    e = go(w, 168); s += eye(e[0] - 6, e[1], 1) + say(782, 104, "straight up", AMBER, 14, "start")
    return s + say(770, 290, "always flat, as the sampler wants it", WHITE)


def lobe(x, y, view, a, n, seed, colour, length=120, matte=False, slices=.5):
    """Ways a GGX surface sends a ray: sampled as the Lane does, those near the picture's plane."""
    rng = np.random.default_rng(seed); v = np.tile([math.sin(view), 0, math.cos(view)], (4000, 1))
    h, _ = vndf(np.tile([0, 0, 1.], (4000, 1)) if matte else v, 1. if matte else a, rng.random(4000), rng.random(4000))
    w = h if matte else 2 * (v * h).sum(1)[:, None] * h - v
    w = w[(w[:, 2] > .02) & (abs(w[:, 1]) < max(.04, slices * a))][:n]
    ang = np.arctan2(w[:, 0], w[:, 2]); full = np.histogram(ang, 24, (-1.6, 1.6))[0]; s = ""
    for k, t in enumerate(ang):
        L = length * (.45 + .55 * full[min(23, int((t + 1.6) / 3.2 * 24))] / full.max())
        s += f'<path d="M{x} {y}L{f(x + L * math.sin(t))} {f(y - L * math.cos(t))}" stroke="{colour}" stroke-width="1.6" opacity=".7" {come(k * .045)}/>'
    return s


def bounce():
    s = ""
    for x, a, matte, name, more, c in ((170, .05, False, "polished", "one way, like a mirror", CYAN), (500, .35, False, "brushed", "near the mirror's way", VIOLET), (830, 1, True, "matte", "anywhere", PINK)):
        y = 214; v = math.radians(-42)
        s += f'<rect x="{x - 130}" y="{y}" width="260" height="16" fill="{c}" fill-opacity=".25"/><path d="M{x - 130} {y}H{x + 130}" stroke="{c}" stroke-width="2.5"/>'
        s += lobe(x, y, v, a, 46, 5, c, 150, matte)
        i = (x + 170 * math.sin(v), y - 170 * math.cos(v)); s += line([i, (x, y)], WHITE, 2.5, tip=True) + photon([i, (x, y)], AMBER, 6, 0, 2.4)
        s += say(x, 258, name, c, 17, weight=700) + say(x, 280, more, DIM)
    return s


def lane():
    s = ""
    for k, (x, a) in enumerate(((60, .04), (380, .22), (700, .6))):
        c = (CYAN, VIOLET, PINK)[k]
        s += f'<clipPath id="c{k}"><circle cx="{x + 64}" cy="106" r="62"/></clipPath>' + photo(f"ball_{k}", x - 11, 31, 150, 150, f'clip-path="url(#c{k})"') + ring(x + 64, 106, 63, c, 2.5)
        ox, oy, v = x + 196, 176, math.radians(-38)
        s += f'<path d="M{ox - 48} {oy}h110" stroke="{c}" stroke-width="2.5"/>' + lobe(ox, oy, v, a, 40, 9, c, 92) + line([(ox + 96 * math.sin(v), oy - 96 * math.cos(v)), (ox, oy)], WHITE, 2, tip=True)
        s += say(x + 120, 214, f"roughness {a}", c, 15, weight=650)
    return s + say(500, 252, "One question, asked again and again: a ray comes in, which way might it leave?", WHITE, 16, weight=600) + say(500, 278, "The rougher the surface, the wider the answers. Each thin line is one Sample.", DIM)


def sobol(n, seed):
    v1 = [1 << 31 - k for k in range(32)]; v2 = [1 << 31]
    for k in range(1, 32): v2.append(v2[-1] ^ v2[-1] >> 1)
    def one(i, v): r = 0; [r := r ^ v[k] for k in range(32) if i >> k & 1]; return r
    def rev(x): return int(f"{x:032b}"[::-1], 2)
    def mix(x, s):
        x = rev(x); x = x + s & 0xffffffff
        for c in 0x6c50b47c, 0xb82f1e52, 0xc7afe638, 0x8d22f6e6: x ^= x * c & 0xffffffff
        return rev(x) / 2**32
    return [(mix(one(i, v1), seed), mix(one(i, v2), seed * 77 + 5)) for i in range(n)]


def numbers():
    rng = np.random.default_rng(4); s = ""
    for x0, p, c, name, more in ((90, rng.random((256, 2)), PINK, "plain random", "clumps and holes"), (400, sobol(256, 0x9e37), CYAN, "Sobol, scrambled", "even, yet no pattern")):
        s += f'<rect x="{x0}" y="26" width="210" height="210" fill="#0a1120" stroke="{c}" stroke-width="2"/>' + "".join(dot(x0 + 5 + 200 * a, 31 + 200 * b, 2.5, c, come(k * .012)) for k, (a, b) in enumerate(p)) + say(x0 + 105, 260, name, c, 15, weight=650) + say(x0 + 105, 282, more, DIM)
    for k, (n, t) in enumerate(((1, "1.0×"), (4, "1.3×"), (16, "1.5×"), (64, "2.2×"), (256, "2.0×"))):
        s += say(716, 82 + 36 * k, str(n), WHITE, 14, "end") + f'<rect x="728" y="{66 + 36 * k}" width="{f(70 * float(t[:-1]))}" height="22" rx="4" fill="{CYAN}" fill-opacity=".55"/>' + say(738 + 70 * float(t[:-1]), 82 + 36 * k, t, CYAN, 14, "start")
    return s + say(820, 36, "times fewer paths needed for\nthe same noise, by carrying on", WHITE, 14) + say(716, 262, "paths a pixel", DIM, 13)


def basis():
    s, a, r, base = "", .4, 128, 226; v = np.array([math.sin(-1.0), math.cos(-1.0)])
    for k, (x, tall, title, c) in enumerate(((180, a, "a smooth surface is a flat dome", PINK), (510, 1, "made round, any view is easy", CYAN), (840, a, "flat again: normals near straight up", GREEN))):
        w = v if tall != 1 else np.array([v[0] * a, v[1]]) / math.hypot(v[0] * a, v[1])
        s += f'<path d="M{x - r} {base}A{r} {r * tall:.0f} 0 0 1 {x + r} {base}z" fill="{c}" fill-opacity=".12" stroke="{c}" stroke-width="2.5"/><path d="M{x - 145} {base}h290" stroke="{DIM}" stroke-width="1.5"/>'
        if k < 2:
            tip = (x + w[0] * 172, base - w[1] * 172)
            s += line([tip, (x, base)], WHITE, 2, cls="run") + eye(tip[0] - 4, tip[1] - 6, .8) + say(tip[0] + 24, tip[1] - 4, "V", WHITE, 16, "start", 700)
        if k == 1:
            p = np.array([w[1], -w[0]]); s += line([(x, base), (x + p[0] * 96, base - p[1] * 96)], AMBER, 3, tip=True) + say(x + p[0] * 96 + 10, base - p[1] * 96 + 4, "T2", AMBER, 16, "start", 700) + ring(x, base, 9, VIOLET, 3, "#06070d") + dot(x, base, 3, VIOLET) + say(x, base + 26, "T1, towards you", VIOLET, 13)
        for t in np.linspace(-1.3, 1.3, 13) if k else ():
            q, n = (x + r * math.sin(t), base - r * tall * math.cos(t)), unit2(tall * math.sin(t), math.cos(t)); s += line([q, (q[0] + 24 * n[0], q[1] - 24 * n[1])], c, 1.6, False)
        s += say(x, 282, title, c, 14)
    return s + say(345, 34, "V sideways × roughness", WHITE, 14) + line([(300, 48), (390, 48)], WHITE, 2, cls="run", tip=True) + say(735, 34, "normals sideways × roughness", WHITE, 14) + line([(690, 48), (780, 48)], WHITE, 2, cls="run", tip=True)


def samples():
    n = 260; u = np.array(sobol(n, 0x51)); view = 1.05; v = np.tile([0, -math.sin(view), math.cos(view)], (n, 1)); h, way = vndf(v, 1., u[:, 0], u[:, 1])
    col = [f"hsl({int(360 * b)} 95% 66%)" for b in u[:, 1]]; s = ""
    put = lambda k: come(k * .012)
    s += '<rect x="40" y="52" width="170" height="170" fill="#0a1120" stroke="#8f9bb3" stroke-width="1.5"/>' + "".join(dot(44 + 162 * a, 56 + 162 * b, 2.6, col[k], put(k)) for k, (a, b) in enumerate(u)) + say(125, 252, "two numbers", WHITE)
    for x0, (x, y), t in ((345, way["disc"], "a point on a disc"), (585, way["squeezed"], "squeezed to what the\nviewer can see")):
        s += ring(x0, 137, 86, DIM, 1.5, "#0a1120") + "".join(dot(x0 + 84 * a, 137 - 84 * b, 2.6, col[k], put(k)) for k, (a, b) in enumerate(zip(x, y))) + say(x0, 252, t, WHITE)
    cx, cy, r, tl = 845, 190, 118, .42                      # the dome, seen from a little above
    p = way["lifted"]; X = cx + r * p[:, 1]; Y = cy - r * (p[:, 2] * math.cos(tl) - p[:, 0] * math.sin(tl) * .9)
    s += f'<path d="M{cx - r} {cy}A{r} {r * .98:.0f} 0 0 1 {cx + r} {cy}" fill="{CYAN}" fill-opacity=".06" stroke="{CYAN}" stroke-width="2"/><ellipse cx="{cx}" cy="{cy}" rx="{r}" ry="{r * math.sin(tl):.0f}" fill="none" stroke="{CYAN}" stroke-width="1.2" stroke-dasharray="5 5"/>'
    s += "".join(dot(X[k], Y[k], 2.8, col[k], put(k)) for k in np.argsort(p[:, 0])) + say(cx, 262, "lifted onto the dome", CYAN, 15, weight=650)
    e = (cx - 152 * math.sin(view), cy - 152 * math.cos(view)); s += eye(e[0] - 6, e[1] - 8, .8)
    for x in (222, 440, 680): s += line([(x, 137), (x + 26, 137)], WHITE, 2.5, tip=True)
    return s + say(300, 30, "Follow a colour: each dot is one Sample.", DIM)


SCENES = dict(system=system, link=link, viewer=viewer, ports=ports, frame=frame_, blend=blend, core=core, rays=rays, search=search, tests=tests, hit=hit,
              miss=miss, aim=aim, bounce=bounce, lane=lane, numbers=numbers, basis=basis, samples=samples)


def scene(id, alone):
    """The picture as an SVG file of its own, or to go into the page, which has MOVES and DEFS once."""
    if not alone: return f'<svg class="scene" viewBox="0 0 1000 300" aria-hidden="true">{SCENES[id]()}</svg>'
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 300" width="1000" height="300"><style>text{font-family:-apple-system,"Segoe UI",Inter,Roboto,Arial,sans-serif}'
            f'{MOVES}</style>{DEFS}<rect width="1000" height="300" rx="12" fill="#06070d"/>{SCENES[id]()}</svg>\n').replace("\n@", "@")

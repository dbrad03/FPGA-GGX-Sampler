"""Boxes and arrows to SVG, and a check that nothing collides. See make.py."""
from html import escape

KINDS = {"step": "step", "store": "store", "out": "out", "lane": "lane"}
LIGHT = dict(bg="#ffffff", ink="#14161a", soft="#565c66", line="#6b727d", step="#ffffff", store="#fdf0cf", storeline="#b98a1d",
             out="#eceef1", outline="#9aa1ab", lane="#d7efec", laneline="#0b6e66", zone="#f7f8f9", zoneline="#cfd4da", go="#0b5d63")
DARK = dict(bg="#0d1117", ink="#eef1f5", soft="#a5adb8", line="#8d96a3", step="#1a212b", store="#3a2f12", storeline="#d6a739",
            out="#262d37", outline="#77808c", lane="#0f3b38", laneline="#4cc2b5", zone="#121820", zoneline="#38414d", go="#5cc9bd")
STYLE = """
text{font-family:-apple-system,"Segoe UI",Inter,Roboto,"Helvetica Neue",Arial,sans-serif;fill:var(--ink)}
.t{font-size:16px;font-weight:650}.s{font-size:13px;fill:var(--soft)}.m{font:12px ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;fill:var(--soft)}
.z{font-size:14px;font-weight:650;fill:var(--soft)}.l{font-size:13px;paint-order:stroke;stroke:var(--under,var(--bg));stroke-width:5px;stroke-linejoin:round}
.box{stroke-width:1.4}.step{fill:var(--step);stroke:var(--line)}.store{fill:var(--store);stroke:var(--storeline)}
.out{fill:var(--out);stroke:var(--outline)}.lane{fill:var(--lane);stroke:var(--laneline)}
.zone{fill:var(--zone);stroke:var(--zoneline);stroke-width:1.2}
.e{fill:none;stroke:var(--line);stroke-width:1.7}.e.once{stroke-dasharray:6 5}.h{fill:var(--line)}
.open{fill:var(--go)}
"""


def width(text, size, mono=False):
    if mono: return len(text) * size * .61
    return sum(.30 if c in "iljtfI.,:;'|()[] " else .86 if c in "mwMW" else .68 if c.isupper() else .55 for c in text) * size


class Diagram:
    """One picture. `claim` is its caption, `more` what the page says beside it."""
    def __init__(self, id, title, claim, w, h, more="", up=None, files=""):
        self.id, self.title, self.claim, self.w, self.h, self.more, self.up, self.files = id, title, claim, w, h, more, up, files
        self.boxes, self.zones, self.edges, self.notes = {}, [], [], []

    def box(self, id, x, y, w, h, title, *lines, kind="step", mono=None, zoom=None):
        self.boxes[id] = dict(x=x, y=y, w=w, h=h, title=title, lines=lines, kind=kind, mono=mono, zoom=zoom)

    def zone(self, x, y, w, h, title): self.zones.append((x, y, w, h, title))

    def edge(self, a, b, label="", via=(), once=False, at=None, seg=None):
        """`a` and `b` are "box:side" or "box:side+offset"; via lists the corners between. seg picks the labelled piece."""
        p = [self.port(a), *via, self.port(b)]
        if len(p) == 2 and p[0][0] != p[1][0] and p[0][1] != p[1][1]:
            (x0, y0), (x1, y1) = p
            if a.split(":")[1][0] in "lr": m = (x0 + x1) / 2; p = [p[0], (m, y0), (m, y1), p[1]]
            else: m = (y0 + y1) / 2; p = [p[0], (x0, m), (x1, m), p[1]]
        self.edges.append(dict(a=a, b=b, p=p, label=label, once=once, at=at, seg=seg))

    def port(self, where):
        id, side = where.split(":")
        b, off = self.boxes[id], float(side[1:] or 0)
        return {"l": (b["x"], b["y"] + b["h"] / 2 + off), "r": (b["x"] + b["w"], b["y"] + b["h"] / 2 + off),
                "t": (b["x"] + b["w"] / 2 + off, b["y"]), "b": (b["x"] + b["w"] / 2 + off, b["y"] + b["h"])}[side[0]]

    def label_at(self, e):
        lines = e["label"].split("\n")
        w = max(width(t, 13) for t in lines)
        segs = list(zip(e["p"], e["p"][1:]))
        (x0, y0), (x1, y1) = segs[e["seg"]] if e["seg"] is not None else max(segs, key=lambda s: abs(s[0][0] - s[1][0]) + abs(s[0][1] - s[1][1]))
        if e["at"]: x, y, anchor = *e["at"], "start"
        elif y0 == y1: x, y, anchor = (x0 + x1) / 2, y0 - 8 - 16 * (len(lines) - 1), "middle"
        else: x, y, anchor = x0 + 9, (y0 + y1) / 2 + 4 - 8 * (len(lines) - 1), "start"
        left = x - w / 2 if anchor == "middle" else x
        return lines, x, y, anchor, (left, y - 11, left + w, y + 4 + 16 * (len(lines) - 1))

    # ------------------------------------------------------------------
    def check(self, known):
        bad = []
        inside = lambda a, b: a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]
        rect = lambda b: (b["x"], b["y"], b["x"] + b["w"], b["y"] + b["h"])
        boxes = {k: rect(b) for k, b in self.boxes.items()}
        for k, b in self.boxes.items():
            r = boxes[k]
            if r[0] < 0 or r[1] < 0 or r[2] > self.w or r[3] > self.h: bad.append(f"{k} leaves the picture")
            need = [width(b["title"], 16) * 1.05 + (26 if b["zoom"] else 0)] + [width(t, 13) for t in b["lines"]] + ([width(b["mono"], 12, True)] if b["mono"] else [])
            if max(need) > b["w"] - 14: bad.append(f"{k}: text {max(need):.0f} in {b['w']}")
            if 22 + 17 * (len(b["lines"]) + bool(b["mono"])) + 8 > b["h"]: bad.append(f"{k}: too many lines")
            if b["zoom"] and b["zoom"] not in known: bad.append(f"{k} opens {b['zoom']}, which is not there")
            for j in boxes:
                if j > k and inside(r, boxes[j]): bad.append(f"{k} on {j}")
        labels = []
        for e in self.edges:
            name = f"{e['a']} > {e['b']}"
            for n, ((x0, y0), (x1, y1)) in enumerate(zip(e["p"], e["p"][1:])):
                if x0 != x1 and y0 != y1: bad.append(f"{name}: a slanted piece")
                s = (min(x0, x1) - .5, min(y0, y1) - .5, max(x0, x1) + .5, max(y0, y1) + .5)
                for k, r in boxes.items():
                    if inside(s, (r[0] + 1, r[1] + 1, r[2] - 1, r[3] - 1)): bad.append(f"{name} runs through {k}")
            if e["label"]:
                r = self.label_at(e)[4]
                if r[0] < 2 or r[2] > self.w - 2 or r[1] < 0: bad.append(f"{name}: its label leaves the picture")
                for k, q in boxes.items():
                    if inside(r, q): bad.append(f"{name}: its label is on {k}")
                for other, q in labels:
                    if inside(r, q): bad.append(f"{name}: its label is on that of {other}")
                for f in self.edges:
                    if f is e: continue
                    for (x0, y0), (x1, y1) in zip(f["p"], f["p"][1:]):
                        if inside(r, (min(x0, x1) - 1, min(y0, y1) - 1, max(x0, x1) + 1, max(y0, y1) + 1)): bad.append(f"{name}: its label is on the line {f['a']} > {f['b']}")
                labels.append((name, r))
        return [f"{self.id}: {b}" for b in bad]

    # ------------------------------------------------------------------
    def body(self, links):
        out = []
        for x, y, w, h, title in self.zones:
            out.append(f'<rect class="zone" x="{x}" y="{y}" width="{w}" height="{h}" rx="10"/><text class="z" x="{x + 14}" y="{y + 23}">{escape(title)}</text>')
        for e in self.edges:
            p = e["p"]
            (x0, y0), (x1, y1) = p[-2:]
            ux, uy = (x1 > x0) - (x1 < x0), (y1 > y0) - (y1 < y0)
            tip = f"{x1},{y1} {x1 - 9 * ux - 4.5 * uy},{y1 - 9 * uy - 4.5 * ux} {x1 - 9 * ux + 4.5 * uy},{y1 - 9 * uy + 4.5 * ux}"
            line = " ".join(f"{x:g},{y:g}" for x, y in [*p[:-1], (x1 - 6 * ux, y1 - 6 * uy)])
            out.append(f'<polyline class="e{" once" if e["once"] else ""}" points="{line}"/><polygon class="h" points="{tip}"/>')
        for k, b in self.boxes.items():
            x, y, w, h = b["x"], b["y"], b["w"], b["h"]
            rows = [("t", b["title"])] + ([("m", b["mono"])] if b["mono"] else []) + [("s", t) for t in b["lines"]]
            top = y + h / 2 - 17 * (len(rows) - 1) / 2 + 5
            text = "".join(f'<text class="{c}" x="{x + w / 2:g}" y="{top + 17 * i:g}" text-anchor="middle">{escape(t)}</text>' for i, (c, t) in enumerate(rows))
            shape = f'<rect class="box {KINDS[b["kind"]]}" x="{x}" y="{y}" width="{w}" height="{h}" rx="{3 if b["kind"] == "store" else 8}"/>{text}'
            if b["zoom"] and links:
                shape = f'<a href="#{b["zoom"]}" aria-label="Open {escape(b["title"])}">{shape}<path class="open" d="M{x + w - 19} {y + 8}h11v11z"/></a>'
            out.append(shape)
        for e in self.edges:
            if not e["label"]: continue
            lines, x, y, anchor, _ = self.label_at(e)
            out += [f'<text class="l" x="{x:g}" y="{y + 16 * i:g}" text-anchor="{anchor}">{escape(t)}</text>' for i, t in enumerate(lines)]
        return "".join(out)

    def svg(self, colours):
        ink = ";".join(f"--{k}:{v}" for k, v in colours.items())
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.w} {self.h}" width="{self.w}" height="{self.h}" role="img" aria-label="{escape(self.claim)}" style="{ink}">'
                f'<style>{flat(colours)}</style><rect width="{self.w}" height="{self.h}" fill="{colours["bg"]}"/>{self.body(False)}</svg>\n')

    def inline(self):
        return f'<svg viewBox="0 0 {self.w} {self.h}" role="group" aria-label="{escape(self.claim)}">{self.body(True)}</svg>'


def flat(colours):
    """The stylesheet with the colours written in: not every SVG viewer knows var()."""
    css = STYLE.replace("var(--under,var(--bg))", colours["bg"])
    for k in sorted(colours, key=len, reverse=True): css = css.replace(f"var(--{k})", colours[k])
    return css.replace("\n", "")

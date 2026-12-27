#!/usr/bin/env python3
"""Every block diagram of the project, from content.py.

    python docs/diagrams/make.py            svg/*.svg, index.html and ../architecture.md
    python docs/diagrams/make.py --check    only look for mistakes: text that does not fit, crossings, old files

index.html is one page to click through; it needs nothing else. The animated pictures are
scenes.py's, and the photographs in those come from photos.py and toy.py.
"""
import sys
from html import escape
from pathlib import Path

sys.dont_write_bytecode = True
from content import ALL  # noqa: E402
from draw import INK, STYLE  # noqa: E402
from scenes import DEFS, MOVES, SCENES, scene, seven  # noqa: E402

HERE = Path(__file__).parent


def page():
    ids = {d.id: d for d in ALL}
    vars_ = "".join(f"--{k}:{v};" for k, v in INK.items())
    def trail(d):
        way = []
        while d.up: d = ids[d.up]; way.append(d)
        return "".join(f'<a href="#{p.id}">{escape(p.title)}</a><span aria-hidden="true">›</span>' for p in reversed(way))
    views = "".join(f'<section id="{d.id}"{"" if n == 0 else " hidden"}><nav aria-label="Where you are">{trail(d)}<b>{escape(d.title)}</b></nav>'
                    f'<h2>{escape(d.claim)}</h2><div class="scroll show">{scene(d.id, False)}</div><div class="scroll" tabindex="0" role="region" aria-label="{escape(d.title)}">{d.inline()}</div>'
                    f'<p>{escape(d.more)}</p><p class="files">{escape(d.files)}</p></section>' for n, d in enumerate(ALL))
    index = "".join(f'<a href="#{d.id}">{escape(d.title)}</a>' for d in ALL)
    return (HERE / "page.html").read_text().replace("/*VARS*/", vars_).replace("/*SVG*/", STYLE + MOVES).replace("<!--DEFS-->", DEFS).replace("<!--SEVEN-->", seven(50, 92, 88)).replace("<!--VIEWS-->", views).replace("<!--INDEX-->", index)


PARTS = (("The whole system", ("system", "link", "viewer")), ("A frame", ("ports", "frame", "blend")),
         ("The path tracer", ("core", "rays", "search", "tests", "hit", "miss", "aim", "bounce")),
         ("The GGX sampler", ("lane", "numbers", "basis", "samples")))


def document():
    ids = {d.id: d for d in ALL}
    assert sorted(k for _, part in PARTS for k in part) == sorted(ids)
    anchor = lambda t: "".join(c for c in t.lower().replace(" ", "-") if c.isalnum() or c == "-")
    out = ["<!-- Written by docs/diagrams/make.py from content.py. Change that, not this. -->", "# How it works, in pictures", "",
           "From the whole system down to the arithmetic. Each part starts with what it is for,",
           "with Seven, the robot of the live demo; then comes how it is built. Cyan blocks do the",
           "work, amber is memory, pink is the GGX sampler, dashed grey is where things come in or leave. Open [diagrams/index.html](diagrams/index.html) from a copy of this",
           "repository to click from block to block.", ""]
    for title, part in PARTS:
        out.append(f"- [{title}](#{anchor(title)}): " + ", ".join(f"[{ids[k].title.lower().replace('ggx', 'GGX').replace('pc', 'PC')}](#{k})" for k in part))
    for title, part in PARTS:
        out += ["", f"## {title}"]
        for k in part:
            d = ids[k]
            inside = [ids[z] for z in dict.fromkeys(b["zoom"] for b in d.boxes.values() if b["zoom"])]
            name = [] if d.title == title else [f"### {d.title}", ""]
            out += ["", f'<a id="{k}"></a>', "", *name, f"**{d.claim}**", "", f"![What it is for](diagrams/svg/{k}-scene.svg)", "",
                    f"![{d.claim}](diagrams/svg/{k}.svg)", "", d.more, "", f"*In {d.files}.*".replace("  ", ", ")]
            if inside: out += ["", "Look inside: " + ", ".join(f"[{i.title}](#{i.id})" for i in inside) + "."]
    return "\n".join(out) + "\n"


def main():
    known = {d.id for d in ALL}
    bad = [b for d in ALL for b in d.check(known)]
    seen, todo = set(), ["system"]
    while todo:
        k = todo.pop()
        if k not in seen: seen.add(k); todo += [b["zoom"] for d in ALL if d.id == k for b in d.boxes.values() if b["zoom"] in known]
    bad += [f"{k}: a picture without a diagram, or the other way round" for k in known ^ set(SCENES)]
    bad += [f"{k}: nothing opens it" for k in known - seen]
    files = {HERE / "index.html": page(), HERE.parent / "architecture.md": document()} | {HERE / "svg" / f"{d.id}.svg": d.svg() for d in ALL} | {HERE / "svg" / f"{k}-scene.svg": scene(k, True) for k in SCENES}
    if "--check" in sys.argv: bad += [f"{p.name} is old: run make.py" for p, text in files.items() if not p.exists() or p.read_text() != text]
    if bad: raise SystemExit("\n".join(bad))
    if "--check" not in sys.argv:
        (HERE / "svg").mkdir(exist_ok=True)
        for p, text in files.items(): p.write_text(text)
    print(f"{len(ALL)} diagrams, {len(seen)} reachable from the first")


if __name__ == "__main__": main()

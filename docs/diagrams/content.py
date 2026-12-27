"""What each picture holds. Positions are by hand, on a grid; draw.py checks them.

A picture is one claim. Names under a title are modules in hdl/ or files. Numbers come from
the RTL's own headers, pt/README.md and deploy/pt_166.json; change them there first.
"""
from draw import Diagram

ALL = []


def new(*a, **k):
    ALL.append(Diagram(*a, **k))
    return ALL[-1]


# ---------------------------------------------------------------- the whole system
d = new("system", "The whole system", "The PC steers and draws, the processor keeps frames going, the FPGA traces the light.", 1000, 560,
        more="Every pixel's running mean lives in the board's DDR memory. A frame streams it through the FPGA once, adds about one new path a pixel, and streams it back. The robot itself sits in memory inside the FPGA.",
        files="pt/  sw/pt_server.py  hdl/pt_top.v")
d.zone(20, 20, 230, 520, "PC")
d.zone(360, 20, 620, 520, "Zybo Z7-20 board")
d.zone(590, 60, 370, 465, "FPGA, one 166.667 MHz clock")
d.box("page", 40, 100, 190, 90, "Viewer page", "follows the camera,", "removes noise", mono="pt/view.html", zoom="viewer")
d.box("relay", 40, 400, 190, 90, "Relay", "turns the view into", "camera settings", mono="pt/view.py", zoom="link")
d.box("ddr", 385, 100, 160, 90, "DDR memory", "pixel means,", "three pictures", kind="store")
d.box("server", 385, 400, 160, 90, "Frame server", "on the ARM cores", mono="sw/pt_server.py", zoom="link")
d.box("ports", 620, 100, 120, 390, "Ports", "registers and", "memory bursts", mono="pt_axi", zoom="ports")
d.box("frame", 805, 100, 145, 90, "Frame", "who gets paths", mono="pt_frame", zoom="frame")
d.box("core", 805, 260, 145, 90, "Path tracer", "128 paths at once", mono="pt_core", zoom="core")
d.box("lane", 805, 420, 145, 90, "GGX sampler", "the Lane", kind="lane", zoom="lane")
d.edge("page:b-40", "relay:t-40", "mouse")
d.edge("relay:t+40", "page:b+40", "pictures")
d.edge("relay:r-18", "server:l-18", "scene, cameras")
d.edge("server:l+18", "relay:r+18", "changed pixels")
d.edge("ddr:r-20", "ports:l-170", "read")
d.edge("ports:l-130", "ddr:r+20", "write")
d.edge("server:t", "ddr:b", "reads pictures", via=[], seg=0)
d.edge("server:r", "ports:l+150", "start")
d.edge("ports:r-170", "frame:l-20", "means")
d.edge("frame:l+20", "ports:r-130", "results")
d.edge("frame:b-30", "core:t-30", "paths", at=(800, 230))
d.edge("core:t+15", "frame:b+15", "light", at=(902, 230))
d.edge("core:b-30", "lane:t-30", "Commands", at=(772, 392))
d.edge("lane:t+15", "core:b+15", "Samples", at=(902, 392))

# ---------------------------------------------------------------- link
d = new("link", "Between the PC and the board", "Tracing never waits for the network: a slow link skips pictures, not frames.", 1000, 500,
        more="Two threads share three picture buffers. One is being drawn, one is being sent, one is the newest. Only pixels that changed since the last picture sent go over the wire: 20 to 42% of them at 13 ms a frame. Each picture carries back the camera it was drawn from.",
        up="system", files="pt/view.py  pt/board.py  sw/pt_server.py")
d.zone(20, 20, 270, 460, "PC")
d.zone(400, 20, 580, 460, "Processor on the board")
d.box("scene", 45, 70, 220, 80, "Scene file", "triangles, tree, tables", mono="scene.ptb", kind="store")
d.box("cam", 45, 200, 220, 80, "Camera", "4 settings, history, budget")
d.box("rebuild", 45, 370, 220, 80, "Rebuild the picture", "changes, put back in rows")
d.box("frames", 430, 130, 210, 90, "Frame thread", "writes settings, starts,", "waits for busy to fall")
d.box("limit", 740, 130, 210, 90, "Path limit", "moves by how far the last", "frame missed its budget")
d.box("bufs", 740, 290, 210, 70, "Three pictures", "drawn, newest, sent", kind="store")
d.box("sender", 430, 370, 210, 80, "Sending thread", "finds changed pixels")
d.edge("scene:r", "frames:l-30", "once", via=[(360, 110), (360, 145)], seg=0)
d.edge("cam:r", "frames:l+30", "each move", via=[(360, 240), (360, 205)], seg=0)
d.edge("frames:r-20", "limit:l-20", "cycles")
d.edge("limit:l+20", "frames:r+20", "limit")
d.edge("frames:b+60", "bufs:l", "newest", via=[(595, 325)], seg=1)
d.edge("bufs:b", "sender:r", "newest whole one", via=[(845, 410)], seg=1)
d.edge("sender:l", "rebuild:r", "bits + colours")

# ---------------------------------------------------------------- ports
d = new("ports", "Registers and memory ports", "The state is read and written back in place on one memory port; the picture leaves on another.", 1000, 480,
        more="No DMA block: the bursts go straight to the processor's HP ports. The state is 16 bytes a pixel and the picture 4. The scene, tables, materials and camera all enter as 212-bit words through one host port.",
        up="system", files="hdl/pt_axi.sv  hdl/axi_burst.sv")
d.box("gp", 30, 60, 170, 80, "Processor", "register reads, writes", mono="GP0", kind="out")
d.box("hp0", 30, 210, 170, 100, "DDR: pixel state", "16 bytes a pixel", mono="HP0", kind="out")
d.box("hp1", 30, 370, 170, 80, "DDR: picture", "4 bytes a pixel", mono="HP1", kind="out")
d.box("regs", 330, 60, 200, 80, "Registers", "start, busy, cycles,", "addresses, host word")
d.box("rd", 330, 180, 200, 60, "Read stream", "64 bits, bursts of 16")
d.box("wr", 330, 275, 200, 60, "Write stream", "64 bits, bursts of 16")
d.box("pw", 330, 380, 200, 60, "Write stream", "two pixels a beat")
d.box("frame", 760, 60, 200, 380, "Frame controller", "takes a pixel's state,", "gives it back updated,", "and its screen colour", mono="pt_frame", zoom="frame")
d.edge("gp:r", "regs:l", "")
d.edge("hp0:r-30", "rd:l+20", "means", via=[])
d.edge("wr:l-15", "hp0:r+30", "means", via=[])
d.edge("pw:l", "hp1:r", "colours")
d.edge("regs:r", "frame:l-150", "host word, start")
d.edge("rd:r", "frame:l-40", "2 beats = 1 pixel")
d.edge("frame:l+55", "wr:r", "1 pixel = 2 beats")
d.edge("frame:l+160", "pw:r", "picture")

# ---------------------------------------------------------------- frame
d = new("frame", "The frame controller", "One stream of pixels in and one out, in the same order, while paths come back in any order.", 1000, 520,
        more="Pixels are taken 16 in a row at a time from all over the picture, so sky and robot keep different blocks busy together. Each part of the scene has a weight; an accumulator adds it for every pixel and gives a path each time it passes the limit. A chunk of 16 pixels leaves once all its paths are back.",
        up="system", files="hdl/pt_frame.sv")
d.box("in", 30, 90, 130, 80, "State in", "mean, count, part", kind="out")
d.box("choose", 240, 90, 180, 80, "Choose", "a path each time the", "sum passes the limit")
d.box("weights", 240, 230, 180, 60, "Weights", "one for each part", kind="store")
d.box("core", 560, 90, 180, 80, "Path tracer", "one path each", mono="pt_core", zoom="core")
d.box("old", 240, 350, 180, 80, "Window: state", "1,024 pixels", "as they came in", kind="store")
d.box("got", 560, 230, 180, 80, "Window: new light", "1,024 pixels: sum,", "paths, part", kind="store")
d.box("blend", 560, 370, 180, 80, "Blend", "new mean, colour", mono="pt_blend", zoom="blend")
d.box("st", 840, 340, 130, 60, "State out", kind="out")
d.box("pic", 840, 425, 130, 60, "Picture out", kind="out")
d.edge("in:r", "choose:l", "pixel")
d.edge("weights:t", "choose:b", "weight")
d.edge("choose:r", "core:l", "pixel, path no.")
d.edge("core:b", "got:t", "light, added up")
d.edge("in:b", "old:l", "all of it", via=[(95, 390)], seg=1)
d.edge("old:r", "blend:l", "old mean", via=[(490, 390), (490, 410)], seg=0)
d.edge("got:b", "blend:t", "a finished chunk")
d.edge("blend:r-20", "st:l+20", "", via=[])
d.edge("blend:r+20", "pic:l", "", via=[(790, 430), (790, 455)])

# ---------------------------------------------------------------- core
d = new("core", "The path tracer", "A path is a number going round a loop: trace, shade, sample, and trace again.", 1000, 640,
        more="Up to 128 paths are inside at once, each only a 7-bit tag passed from block to block. What a path owns (ray, light, throughput, pixel) lies in small memories addressed by the tag. The queue in front of ray setup has a place for every path, so the loop cannot lock up.",
        up="frame", files="hdl/pt_core.sv")
d.box("pixel", 30, 60, 120, 70, "Pixel", "and path number", kind="out")
d.box("camera", 210, 60, 150, 70, "Camera ray", mono="pt_camera", zoom="rays")
d.box("queue", 420, 60, 150, 70, "Ray queue", "128 places", kind="store")
d.box("setup", 630, 60, 150, 70, "Ray setup", mono="pt_ray_setup", zoom="rays")
d.box("trav", 617, 200, 176, 80, "Triangle search", "64 rays at once", mono="axis_bvh_traverse", zoom="search")
d.box("miss", 830, 330, 140, 80, "Miss", "sky, fog, floor", mono="pt_miss", zoom="miss")
d.box("hit", 630, 330, 150, 80, "Hit", "point, normal", mono="pt_hit", zoom="hit")
d.box("aim", 420, 330, 150, 80, "Aim", "view, next origin", mono="pt_aim", zoom="aim")
d.box("lane", 210, 330, 150, 80, "GGX sampler", mono="axis_ggx_control", kind="lane", zoom="lane")
d.box("bounce", 210, 200, 150, 80, "Bounce", "direction, weight", mono="pt_bounce", zoom="bounce")
d.box("done", 420, 520, 150, 80, "Path done", "light, first part", kind="out")
d.edge("pixel:r", "camera:l", "")
d.edge("camera:r", "queue:l", "")
d.edge("queue:r", "setup:l", "")
d.edge("setup:b", "trav:t", "enters the box")
d.edge("setup:r", "miss:t+20", "misses the box", via=[(920, 95)], at=(812, 87))
d.edge("trav:r", "miss:t-30", "nothing", via=[(870, 240)], at=(802, 232))
d.edge("trav:b", "hit:t", "a triangle")
d.edge("hit:l", "aim:r", "")
d.edge("miss:b-20", "aim:b+35", "the floor", via=[(880, 455), (530, 455)], seg=1)
d.edge("aim:l", "lane:r", "")
d.edge("lane:t", "bounce:b", "Sample")
d.edge("bounce:r", "queue:b", "next ray", via=[(495, 240)], seg=0)
d.edge("bounce:l", "done:l", "absorbed", via=[(120, 240), (120, 560)], seg=2)
d.edge("miss:b+30", "done:r", "sky: light found", via=[(930, 560)], seg=1)
d.edge("hit:b+50", "done:t-35", "last bounce", via=[(755, 490), (460, 490)], seg=1)

# ---------------------------------------------------------------- rays
d = new("rays", "Making rays", "A pixel becomes a direction, then the few numbers the triangle search wants to know.", 1000, 460,
        more="The offset inside the pixel changes with every path, which smooths edges over time. Division is a 1,024-entry table and one multiply. A ray that starts outside the scene box is moved up to it; one that cannot enter goes straight to the sky.",
        up="core", files="hdl/pt_camera.sv  hdl/pt_ray_setup.sv")
d.zone(20, 20, 960, 180, "Camera ray, a new one every 8 clocks")
d.box("px", 40, 80, 130, 80, "Pixel", "and path number", kind="out")
d.box("jit", 240, 80, 160, 80, "Place in pixel", "R2 sequence")
d.box("sum", 470, 80, 200, 80, "Direction", "forward + x · right", "+ y · up")
d.box("norm", 740, 80, 200, 80, "Make unit length", "table for 1/√x")
d.zone(20, 235, 960, 205, "Ray setup, a ray every 3 clocks, one axis at a time")
d.box("ray", 40, 300, 130, 80, "Ray", "new or bounced", kind="out")
d.box("inv", 240, 300, 160, 80, "1 / direction", "table, one multiply")
d.box("clip", 470, 300, 200, 80, "Move to the box", "past every plane it", "starts outside of")
d.box("marg", 740, 270, 200, 60, "Safety margin", "for the box test")
d.box("out", 740, 360, 200, 60, "Misses the box", kind="out")
d.edge("px:r", "jit:l")
d.edge("jit:r", "sum:l")
d.edge("sum:r", "norm:l")
d.edge("ray:r", "inv:l")
d.edge("inv:r", "clip:l")
d.edge("clip:r-15", "marg:l", "", via=[(705, 325), (705, 300)])
d.edge("clip:r+15", "out:l", "", via=[(705, 355), (705, 390)])

# ---------------------------------------------------------------- search
d = new("search", "The triangle search", "Each ray is in one place at a time, so no queue can overflow and nothing needs a lock.", 1000, 620,
        more="The scene is a tree of boxes. A ray takes the nearer child it hits and puts the other on its own stack. A box farther than the best hit so far is dropped. Up to 64 rays are inside, and about 14 to 16 clocks go by for each.",
        up="core", files="hdl/axis_bvh_traverse.sv")
d.box("ray", 30, 60, 120, 70, "Ray in", "from ray setup", kind="out")
d.box("bq", 230, 60, 150, 70, "Box queues", "64 places each", kind="store")
d.box("nodes", 450, 60, 170, 70, "Tree memory", "2,048 pairs of boxes", kind="store")
d.box("box", 700, 60, 200, 70, "Two-box test", "both children, each clock", mono="axis_bvh_slab2", zoom="tests")
d.box("route", 700, 200, 200, 70, "Which were hit?", "nearer child first")
d.box("stack", 450, 200, 170, 70, "Stacks", "16 places for each ray", kind="store")
d.box("pop", 230, 200, 150, 90, "Take from stack", "drop boxes beyond", "the best hit")
d.box("done", 30, 210, 120, 70, "Ray out", "the nearest hit", kind="out")
d.box("lq", 230, 370, 150, 70, "Leaf queues", "64 places each", kind="store")
d.box("tris", 450, 370, 170, 70, "Triangle memory", "8,192 places", kind="store")
d.box("tri", 700, 370, 200, 70, "Triangle test", "one each clock", mono="axis_bvh_tri", zoom="tests")
d.box("div", 700, 510, 200, 70, "Two dividers", "27 clocks for each hit", mono="axis_bvh_tri_div", zoom="tests")
d.box("best", 450, 510, 170, 70, "Best hit so far", "for each ray", kind="store")
d.edge("ray:r", "bq:l")
d.edge("bq:r", "nodes:l")
d.edge("nodes:r", "box:l")
d.edge("box:b", "route:t")
d.edge("route:r", "bq:t", "a box", via=[(960, 235), (960, 28), (305, 28)], at=(620, 20))
d.edge("route:l", "stack:r", "farther")
d.edge("stack:l", "pop:r-10")
d.edge("route:b", "lq:t+40", "a leaf of 1 to 4 triangles", via=[(800, 325), (345, 325)], seg=1)
d.edge("pop:t", "bq:b", "a box")
d.edge("pop:b-30", "lq:t-30", "a leaf")
d.edge("pop:l", "done:r", "empty", at=(166, 236))
d.edge("lq:r", "tris:l")
d.edge("tris:r", "tri:l")
d.edge("tri:b", "div:t", "hits")
d.edge("div:l", "best:r", "nearer")
d.edge("best:l", "pop:l+30", "leaf finished", via=[(190, 545), (190, 275)], seg=0)

# ---------------------------------------------------------------- tests
d = new("tests", "Box and triangle tests", "Subtract, multiply and compare every clock; only triangles that pass are divided.", 1000, 540,
        more="Two boxes are tested in the same clock. The triangle test is Möller and Trumbore's, with 24 multiplies, each in one DSP block. About one test in eighteen passes, so two small dividers that work out one bit a clock keep up.",
        up="search", files="hdl/axis_bvh_slab2.sv  hdl/axis_bvh_tri.sv  hdl/axis_bvh_tri_div.sv")
d.zone(20, 20, 960, 170, "Box test, for each of two boxes")
d.box("b0", 45, 75, 180, 80, "Distances", "(side − origin)", "× 1 / direction")
d.box("b1", 285, 75, 190, 80, "Entry and exit", "farthest entry,", "nearest exit")
d.box("b2", 535, 75, 180, 80, "Is it hit?", "entry before exit,", "and nearer than best")
d.box("b3", 775, 75, 180, 80, "Order", "nearer child first")
d.zone(20, 220, 960, 300, "Triangle test, corner v, edges e and f, ray from o along d")
d.box("in", 45, 280, 180, 60, "Ray and triangle", kind="out")
d.box("s", 45, 400, 180, 60, "s = o − v", "from corner to ray")
d.box("p", 285, 280, 190, 60, "p = d × f", "6 multiplies")
d.box("q", 285, 400, 190, 60, "q = s × e", "6 multiplies")
d.box("dots", 535, 280, 180, 180, "Four sums", "det = e · p", "u = s · p", "v = d · q", "t = f · q", "12 multiplies")
d.box("sign", 775, 280, 180, 80, "Inside?", "signs and u + v ≤ det")
d.box("div", 775, 420, 180, 80, "Divide by det", "distance t, and u, v")
d.edge("b0:r", "b1:l"); d.edge("b1:r", "b2:l"); d.edge("b2:r", "b3:l")
d.edge("in:r", "p:l"); d.edge("in:b", "s:t"); d.edge("s:r", "q:l")
d.edge("p:r", "dots:l-60"); d.edge("q:r", "dots:l+60")
d.edge("dots:r-50", "sign:l", "")
d.edge("sign:b", "div:t", "passes")

# ---------------------------------------------------------------- miss
d = new("miss", "A ray that meets nothing", "Upwards it finds the sky; downwards the floor, seen through fog.", 1000, 480,
        more="The sky, with its lights, is a 128 × 128 picture of all directions folded flat. The floor is polished: a ripple table and a gloss table say how rough each spot is, and the ray goes on from there like any other. A new ray every 5 clocks.",
        up="core", files="hdl/pt_miss.sv, written by hdl/gen/shade.py")
d.box("ray", 30, 180, 130, 80, "Ray", "with its light so far", kind="out")
d.box("fold", 240, 60, 170, 80, "Direction to map", "octahedral fold")
d.box("sky", 490, 60, 170, 80, "Sky map", "mix of 4 cells", kind="store")
d.box("plane", 240, 180, 170, 80, "Distance to floor", "height × 1 / direction")
d.box("fog", 490, 180, 170, 80, "Fog table", "how much is hidden", kind="store")
d.box("light", 760, 60, 200, 80, "Add light", "sky × fog × throughput")
d.box("end", 760, 180, 200, 80, "Path done", "if up, or last bounce", kind="out")
d.box("spot", 240, 330, 170, 80, "Place on floor", "origin + t · direction")
d.box("gloss", 490, 330, 170, 80, "Ripple and gloss", "how rough it is there", kind="store")
d.box("on", 760, 330, 200, 80, "On to Aim", "the floor as a surface", kind="out")
d.edge("ray:t", "fold:l", "", via=[(95, 100)])
d.edge("fold:r", "sky:l"); d.edge("sky:r", "light:l")
d.edge("ray:r", "plane:l"); d.edge("plane:r", "fog:l")
d.edge("fog:r", "light:l+20", "", via=[(715, 220), (715, 120)])
d.edge("light:b", "end:t")
d.edge("plane:b", "spot:t"); d.edge("spot:r", "gloss:l"); d.edge("gloss:r", "on:l")

# ---------------------------------------------------------------- hit
d = new("hit", "A ray that meets a triangle", "Where it landed, which way the surface faces, and any light it gives off.", 1000, 440,
        more="Normals are stored at the corners and mixed, so flat triangles look round. If the mixed normal faces away from the ray, the triangle's own is used. The glowing slit in the robot's visor adds its light here. A new hit every 12 clocks.",
        up="core", files="hdl/pt_hit.sv, written by hdl/gen/shade.py")
d.box("in", 30, 170, 130, 80, "Hit", "triangle, t, u, v", kind="out")
d.box("rec", 230, 170, 180, 80, "Shading memory", "normals, material", kind="store")
d.box("pt", 490, 50, 190, 70, "Point", "origin + t · direction")
d.box("mix", 490, 170, 190, 80, "Mix the normals", "by u and v, then", "make unit length")
d.box("mat", 490, 310, 190, 70, "Material table", "its glow", kind="store")
d.box("face", 760, 170, 200, 80, "Face the ray", "or use the triangle's", "own normal")
d.box("light", 760, 310, 200, 70, "Add light", "glow × throughput")
d.box("out", 760, 50, 200, 70, "On to Aim", "or done, if last bounce", kind="out")
d.edge("in:t", "pt:l", "", via=[(95, 85)])
d.edge("in:r", "rec:l"); d.edge("rec:r", "mix:l"); d.edge("rec:b", "mat:l", "material", via=[(320, 345)], seg=1)
d.edge("mix:r", "face:l"); d.edge("mat:r", "light:l"); d.edge("pt:r", "out:l"); d.edge("face:t", "out:b")
d.edge("light:r", "out:r", "", via=[(980, 345), (980, 85)])

# ---------------------------------------------------------------- aim
d = new("aim", "Asking for a Sample", "The sampler works with the surface flat; Aim turns the view into that frame.", 1000, 440,
        more="A surface with both a matte and a glossy layer takes one or the other in turn, by the path number, so each gets half. Pixel, bounce and path number make the seed and the place in the random sequence, so a pixel goes on where it left off. A new surface every 10 clocks.",
        up="core", files="hdl/pt_aim.sv, written by hdl/gen/shade.py")
d.box("in", 30, 170, 140, 80, "Surface", "point, normal, ray", kind="out")
d.box("frame", 260, 50, 200, 80, "Frame", "two axes along", "the surface")
d.box("view", 550, 50, 190, 80, "View in the frame", "three dot products")
d.box("lift", 260, 170, 200, 80, "Next origin", "just off the surface")
d.box("hash", 260, 300, 200, 80, "Hash", "of pixel and bounce")
d.box("pick", 550, 300, 190, 80, "Matte or glossy", "in turn")
d.box("cmd", 820, 50, 150, 330, "Command", "seed, start index,", "and if glossy also", "view and roughness", kind="lane", zoom="lane")
d.box("keep", 550, 170, 190, 80, "Path memory", "for the bounce", kind="store")
d.edge("in:t", "frame:l", "", via=[(100, 90)]); d.edge("frame:r", "view:l"); d.edge("view:r", "cmd:l-125")
d.edge("in:r", "lift:l"); d.edge("lift:r", "keep:l"); d.edge("in:b", "hash:l", "", via=[(100, 340)])
d.edge("hash:r", "pick:l"); d.edge("pick:r", "cmd:l+125")

# ---------------------------------------------------------------- bounce
d = new("bounce", "From Sample to next ray", "A matte Sample is the new direction; a glossy one is the mirror to bounce off.", 1000, 480,
        more="The weight is what the surface takes from the light: its colour if matte, Fresnel times shadowing if glossy. Importance sampling cancels the rest of the formula, which is why this block needs only 5 multipliers. A new Sample every 10 clocks.",
        up="core", files="hdl/pt_bounce.sv, written by hdl/gen/shade.py")
d.box("in", 30, 190, 130, 80, "Sample", "32 bits, Oct32", kind="lane")
d.box("dec", 230, 190, 160, 80, "Unfold", "to a unit vector h")
d.box("ref", 470, 190, 190, 80, "Mirror the view", "about h, if glossy")
d.box("fres", 470, 50, 190, 80, "Fresnel", "more at grazing angles")
d.box("smith", 470, 330, 190, 80, "Shadowing", "Smith, two tables")
d.box("world", 760, 190, 200, 80, "Back to the scene", "x, y and normal axes")
d.box("w", 760, 330, 200, 80, "Weight", "colour, or F × G")
d.box("out", 760, 50, 200, 80, "Next ray", "unless it points inwards", kind="out")
d.edge("in:r", "dec:l"); d.edge("dec:r", "ref:l"); d.edge("ref:r", "world:l"); d.edge("world:t", "out:b")
d.edge("dec:t", "fres:l", "angle", via=[(310, 90)], seg=1)
d.edge("ref:b", "smith:t"); d.edge("smith:r", "w:l", "G", at=(676, 362))
d.edge("fres:r", "w:l-20", "F", via=[(710, 90), (710, 350)], seg=0)
d.edge("w:r", "out:r", "", via=[(980, 370), (980, 90)])

# ---------------------------------------------------------------- blend
d = new("blend", "Mean and colour", "A pixel keeps a mean and how many paths it stands for; one rule serves still and moving.", 1000, 400,
        more="The host sets how much the past may count for: 4,080 paths while the camera stands still, none while it moves. The colour table is loaded by the host too, on a logarithmic curve, so the PC can work with light and not with clipped colours. A pixel every 8 clocks.",
        up="frame", files="hdl/pt_blend.sv, written by hdl/gen/shade.py")
d.box("old", 30, 60, 160, 80, "Old state", "mean, count n", kind="out")
d.box("new", 30, 240, 160, 80, "New light", "sum, k paths", kind="out")
d.box("cap", 270, 60, 190, 80, "Limit the past", "n = min(n, history) + k")
d.box("rate", 540, 60, 170, 80, "1 / n", "table", kind="store")
d.box("mean", 540, 240, 170, 80, "New mean", "mean + (sum −", "k · mean) / n")
d.box("st", 800, 60, 170, 80, "State out", "mean, n", kind="out")
d.box("tone", 800, 240, 170, 80, "Colour table", "1,024 × 8 bits", kind="store")
d.edge("old:r", "cap:l"); d.edge("cap:r", "rate:l"); d.edge("rate:b", "mean:t")
d.edge("new:r+15", "mean:l+15", "sum, k", at=(300, 287)); d.edge("old:b", "mean:l-15", "old mean", via=[(110, 190), (230, 190), (230, 265)], seg=1)
d.edge("mean:r-20", "st:b", "", via=[(755, 260), (755, 190), (885, 190)]); d.edge("mean:r+10", "tone:l+10")

# ---------------------------------------------------------------- lane
d = new("lane", "The GGX sampler", "Slow work happens once for each Command; fast work gives a Sample every clock.", 1000, 520,
        more="A Command asks for a Burst of Samples from one view and roughness. The setup row runs once for each and may take its time: a new glossy Command every 17 clocks. The bottom row is a pipeline that never slows. Matte Commands need no setup and skip the top row. The Lane uses 79 DSP blocks.",
        up="core", files="hdl/axis_ggx_control.sv")
d.zone(20, 20, 960, 200, "Once for each Command")
d.zone(20, 270, 960, 230, "Every clock, one Sample")
d.box("cmd", 45, 80, 170, 100, "Command", "seed, start, length", "view, roughness", "matte: first beat only", kind="out")
d.box("basis", 300, 80, 170, 100, "Basis", "three axes around", "the stretched view", mono="axis_ggx_event_basis", zoom="basis")
d.box("un", 545, 80, 190, 100, "Unstretch", "scales them by", "the roughness", mono="axis_ggx_basis_unstretch", zoom="basis")
d.box("wait", 800, 80, 155, 100, "Waiting bases", "8 places", kind="store")
d.box("num", 45, 350, 200, 100, "Random numbers", "u1, u2", mono="axis_pre_ggx_sampler", zoom="numbers")
d.box("proj", 310, 350, 200, 100, "Point on a disc", "t1, t2", mono="axis_ggx_projected_area", zoom="samples")
d.box("rep", 575, 350, 190, 100, "Combine axes", "t1·T1 + t2·T2 + t3·V", mono="…reproject_normalize", zoom="samples")
d.box("oct", 830, 350, 125, 100, "Oct32", "32-bit Sample", mono="…oct32_encode", zoom="samples")
d.edge("cmd:r", "basis:l"); d.edge("basis:r", "un:l"); d.edge("un:r", "wait:l")
d.edge("cmd:b", "num:t-15", "seed, start, length", once=True, at=(141, 252))
d.edge("basis:b", "proj:t", "height of the view", via=[(385, 245), (410, 245)], once=True, at=(425, 252))
d.edge("wait:b", "rep:t", "V, T1, T2", via=[(877.5, 310), (670, 310)], once=True, seg=1)
d.edge("num:r", "proj:l"); d.edge("proj:r", "rep:l"); d.edge("rep:r", "oct:l")

# ---------------------------------------------------------------- numbers
d = new("numbers", "Random numbers", "Any place in the sequence is worked out directly, with nothing kept between Samples.", 1000, 380,
        more="Sobol points spread evenly, so fewer paths are needed than with plain random numbers. Scrambling by a hash of the seed gives every pixel its own version. There are two copies of this, one for each number. The hash constants are multiplied in full: rounding them would shift the Samples.",
        up="lane", files="hdl/axis_pre_ggx_sampler.v")
d.box("cmd", 30, 140, 140, 80, "Command", "seed, start, length", kind="out")
d.box("count", 230, 140, 180, 80, "Counter", "an index a clock", mono="axis_top_lvl_sampler")
d.box("hash", 490, 50, 200, 90, "Hash", "seed + index", "18 clocks", mono="axis_hash_combine_2d")
d.box("sobol", 490, 220, 200, 90, "Sobol point", "from the index's bits", "2 clocks, after a wait", mono="…sobol2d_stateless")
d.box("scr", 770, 130, 200, 100, "Scramble", "reverse, mix, reverse", "(Laine and Karras)", mono="…uniform_scramble")
d.edge("cmd:r", "count:l"); d.edge("count:r-15", "hash:l"); d.edge("count:r+15", "sobol:l")
d.edge("hash:r", "scr:l-20"); d.edge("sobol:r", "scr:l+20")

# ---------------------------------------------------------------- basis
d = new("basis", "The basis, once for each Command", "Stretch the view so the rough surface becomes a plain hemisphere, and build axes around it.", 1000, 420,
        more="This is Heitz's method. Because it runs once for each Command, one small square root engine is used again and again (17 clocks a Command). Scaling the axes by the roughness here saves two multiplies on every Sample later.",
        up="lane", files="hdl/axis_ggx_event_basis.sv  hdl/axis_ggx_basis_unstretch.sv")
d.box("in", 30, 60, 150, 80, "View", "and roughness a", kind="out")
d.box("warp", 250, 60, 190, 80, "Stretch", "(a·x, a·y, z)")
d.box("norm", 510, 60, 200, 80, "Make unit length: V", "1/√x, folded")
d.box("len", 780, 60, 190, 80, "Tilt", "V.x² + V.y²")
d.box("inv", 780, 200, 190, 80, "1/√ of the tilt", "folded")
d.box("t1", 510, 200, 200, 80, "T1", "(−V.y, V.x, 0) / length")
d.box("t2", 250, 200, 190, 80, "T2", "V × T1")
d.box("un", 250, 320, 460, 70, "Unstretch: x and y of all three axes × a", "16 shift-and-add steps, no DSP")
d.box("out", 780, 320, 190, 70, "V, T1, T2", "to every Sample", kind="out")
d.edge("in:r", "warp:l"); d.edge("warp:r", "norm:l"); d.edge("norm:r", "len:l"); d.edge("len:b", "inv:t"); d.edge("inv:l", "t1:r")
d.edge("norm:b", "t1:t", "V"); d.edge("t1:l", "t2:r"); d.edge("t2:b", "un:t-135", ""); d.edge("t1:b", "un:t+130"); d.edge("un:r", "out:l")
d.edge("in:b", "un:l", "roughness", via=[(105, 355)], seg=1)

# ---------------------------------------------------------------- samples
d = new("samples", "From two numbers to a Sample", "Pick a point on a disc, squeeze it to the part that can be seen, lift it to the hemisphere.", 1000, 460,
        more="The result is not made unit length. Oct32 keeps only the direction, so the length drops out by itself, and that removed the largest block of the old design. Every multiply is cut to fit one DSP block, with rounding so that errors average to nothing.",
        up="lane", files="hdl/axis_ggx_projected_area.sv  hdl/axis_ggx_reproject_normalize.sv  hdl/axis_oct32_encode.sv")
d.zone(20, 20, 960, 180, "Point on a disc")
d.zone(20, 240, 960, 200, "Combine axes and encode")
d.box("u", 40, 80, 130, 80, "u1, u2", "random numbers", kind="out")
d.box("pol", 230, 80, 200, 80, "Radius and angle", "r = √u1, angle = 2π·u2")
d.box("xy", 490, 80, 200, 80, "Point", "t1 = r·cos, t2 = r·sin")
d.box("sq", 750, 80, 210, 80, "Squeeze t2", "by the view's height V.z")
d.box("t3", 750, 310, 210, 80, "Lift", "t3 = √(1 − t1² − t2²)")
d.box("sum", 490, 310, 200, 80, "Add up", "t1·T1 + t2·T2 + t3·V")
d.box("oct", 230, 310, 200, 80, "Fold flat", "divide by |x|+|y|+|z|")
d.box("out", 40, 310, 130, 80, "Sample", "2 × 16 bits", kind="lane")
d.edge("u:r", "pol:l"); d.edge("pol:r", "xy:l"); d.edge("xy:r", "sq:l"); d.edge("sq:b", "t3:t", "t1, t2")
d.edge("t3:l", "sum:r"); d.edge("sum:l", "oct:r"); d.edge("oct:l", "out:r")

# ---------------------------------------------------------------- viewer
d = new("viewer", "What the PC adds", "The page draws the same triangles, so it knows where every point was a moment ago.", 1000, 510,
        more="While the camera turns, the page looks each point up in its own last picture and mixes it with the new light. The past counts for 4 paths at most. Once the camera stops, the chip keeps the mean and the page's past fades. The filter narrows as paths add up, so a still picture keeps its detail.",
        up="system", files="pt/view.html, checked against pt/follow.py")
d.box("pic", 30, 60, 160, 80, "Picture", "from the board, with", "its camera", kind="out")
d.box("tris", 30, 220, 160, 80, "Triangles", "same as on the chip", kind="store")
d.box("draw", 270, 220, 180, 80, "Draw surfaces", "distance and part", "at each pixel")
d.box("move", 530, 220, 190, 80, "Find the past", "same part, same", "distance, or drop it")
d.box("blend", 530, 60, 190, 80, "Mix", "by paths each", "stands for")
d.box("last", 800, 140, 170, 80, "Last mean", "light, path count", kind="store")
d.box("count", 270, 60, 180, 80, "Count paths", "from what changed")
d.box("tone", 800, 400, 170, 80, "Screen curve", "light to colours")
d.box("filt", 530, 400, 190, 80, "Filter, twice", "5 × 5, among", "alike colours")
d.box("show", 270, 400, 180, 80, "Canvas", kind="out")
d.edge("pic:r", "count:l"); d.edge("count:r", "blend:l"); d.edge("tris:r", "draw:l"); d.edge("draw:r", "move:l"); d.edge("move:t", "blend:b", "past")
d.edge("blend:r", "last:t", "", via=[(885, 100)]); d.edge("last:b", "tone:t", "")
d.edge("last:l", "move:r", "", via=[(760, 180), (760, 260)]); d.edge("tone:l", "filt:r"); d.edge("filt:l", "show:r")

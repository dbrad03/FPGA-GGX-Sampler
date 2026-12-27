"""Turns straight-line integer arithmetic into a pipelined SystemVerilog module.

A block is written as Python expressions on `V` values. Each value knows the range
it can take, so widths follow by themselves and nothing is cut unless `fit` says so.
The block then takes one event every `ii` clocks:

  - additions, compares and selects are chained within a clock up to BUDGET ns of
    estimated delay, then registered;
  - products share DSPs, table look-ups share ports, each busy on every phase of the
    `ii` clocks if there is enough work;
  - a value is registered in the phase it is made and held for `ii` clocks, then handed
    down a chain of registers for as long as anybody needs it.

So the latency is fixed and nothing inside stalls. An event is taken only when its place
in the output queue is free. `Block.model` evaluates the same expressions in Python.
"""
import heapq
import math

BUDGET = 4.6                    # ns of a 6 ns clock, by the estimates below, wires included
START = 0.7                     # out of a flop and over to the first LUT
LAT = 3                         # a shared unit: operands registered, two more clocks


def width(lo, hi):
    return max((lo if lo >= 0 else ~lo).bit_length(), (hi if hi >= 0 else ~hi).bit_length()) + 1


def wrap(x, w):
    x &= (1 << w) - 1
    return x - (1 << w) if x >> (w - 1) else x


class V:
    """A value: op(args), somewhere in [lo, hi], signed `w` bits."""

    def __init__(self, g, op, args, lo, hi, ns, py=None, sv=None, **kw):
        self.g, self.op, self.args, self.lo, self.hi, self.ns, self.py, self.sv = g, op, args, lo, hi, ns, py, sv
        self.w = width(lo, hi)
        self.kw = kw
        self.t = None           # the clock it appears in
        self.at = 0.0           # and when in that clock, ns
        self.copies = 0

    # arithmetic -------------------------------------------------------------
    def __add__(self, o): return self.g.add(self, o)
    __radd__ = __add__
    def __sub__(self, o): return self.g.sub(self, o)
    def __rsub__(self, o): return self.g.sub(o, self)
    def __neg__(self): return self.g.sub(0, self)
    def __mul__(self, o): return self.g.mul(self, o)
    def __lshift__(self, k): return self.g.node("shl", [self], self.lo << k, self.hi << k, 0, lambda a: a << k, lambda a: f"{a} <<< {k}", k=k)
    def __rshift__(self, k): return self.g.node("shr", [self], self.lo >> k, self.hi >> k, 0, lambda a: a >> k, lambda a: f"{a} >>> {k}", k=k)
    def __lt__(self, o): return self.g.cmp("<", self, o)
    def __gt__(self, o): return self.g.cmp(">", self, o)
    def __le__(self, o): return self.g.cmp("<=", self, o)
    def __ge__(self, o): return self.g.cmp(">=", self, o)
    def is0(self): return self.g.cmp("==", self, 0)
    def __and__(self, o): return self.g.logic("&", self, o)
    def __or__(self, o): return self.g.logic("|", self, o)
    def __invert__(self): return self.g.cmp("==", self, 0)

    def bits(self, lo, n):      # unsigned field
        return self.g.node("bits", [self], 0, (1 << n) - 1, 0, lambda a: (a >> lo) & ((1 << n) - 1),
                           lambda a: f"$signed({{1'b0, {n}'({a} >>> {lo})}})", k=(lo, n))

    def __xor__(self, o):       # of two that are not negative
        assert self.lo >= 0 and o.lo >= 0
        return self.g.node("^", [self, o], 0, (1 << max(self.hi, o.hi).bit_length()) - 1, .7, lambda a, b: a ^ b, lambda a, b: f"{a} ^ {b}")

    def fit(self, lo, hi):      # a promise about the range; what does not fit is cut
        lo, hi = max(lo, self.lo), min(hi, self.hi)
        w = width(lo, hi)
        return self.g.node("fit", [self], lo, hi, 0, lambda a: wrap(a, w), lambda a: f"{w}'({a})", k=(lo, hi))


class Block:
    def __init__(self, name, ii, doc=""):
        self.name, self.ii, self.doc = name, ii, doc
        self.nodes, self.seen = [], {}
        self.inputs, self.cfgs, self.outputs, self.rams = [], [], [], []

    # building ---------------------------------------------------------------
    def node(self, op, args, lo, hi, ns, py, sv, k=None, **kw):
        args = [a if isinstance(a, V) else self.const(a) for a in args]
        if py and all(a.op == "const" for a in args):
            return self.const(py(*[a.lo for a in args]))
        key = (op, tuple(id(a) for a in args), lo, hi, k)
        if key not in self.seen:
            self.seen[key] = V(self, op, args, lo, hi, ns, py, sv, **kw)
            self.nodes.append(self.seen[key])
        return self.seen[key]

    def const(self, x):
        key = ("const", x)
        if key not in self.seen:
            self.seen[key] = V(self, "const", [], x, x, 0)
        return self.seen[key]

    def _port(self, op, into, name, lo, hi):
        v = V(self, op, [], lo, hi, 0, name=name)
        into.append(v)
        return v

    def input(self, name, lo, hi): return self._port("in", self.inputs, name, lo, hi)
    def cfg(self, name, lo, hi): return self._port("cfg", self.cfgs, name, lo, hi)
    def vec(self, name, lo, hi): return [self.input(f"{name}{k}", lo, hi) for k in range(3)]

    def output(self, name, v, lo=None, hi=None):
        for k, x in enumerate(v if isinstance(v, (list, tuple)) else [v]):
            x = x if isinstance(x, V) else self.const(x)
            self.outputs.append((name + str(k) * isinstance(v, (list, tuple)), x if lo is None else x.fit(lo, hi)))

    def _r(self, x): return (x.lo, x.hi) if isinstance(x, V) else (x, x)

    def add(self, a, b):
        (al, ah), (bl, bh) = self._r(a), self._r(b)
        if (bl, bh) == (0, 0): return a
        return self.node("add", [a, b], al + bl, ah + bh, 1.45 + .0285 * width(al + bl, ah + bh), lambda x, y: x + y, lambda x, y: f"{x} + {y}")

    def sub(self, a, b):
        (al, ah), (bl, bh) = self._r(a), self._r(b)
        return self.node("sub", [a, b], al - bh, ah - bl, 1.45 + .0285 * width(al - bh, ah - bl), lambda x, y: x - y, lambda x, y: f"{x} - {y}")

    def cmp(self, op, a, b):
        w = max(width(*self._r(a)), width(*self._r(b)))
        py = {"<": lambda x, y: int(x < y), ">": lambda x, y: int(x > y), "<=": lambda x, y: int(x <= y),
              ">=": lambda x, y: int(x >= y), "==": lambda x, y: int(x == y)}[op]
        sign = b == 0 and op in "<>=" and op != ">" if isinstance(b, int) else False
        return self.node("cmp" + op, [a, b], 0, 1, .1 if sign and op in ("<", ">=") else 1.3 + .015 * w, py,
                         lambda x, y: f"$signed({{1'b0, {x} {op} {y}}})")

    def logic(self, op, a, b):
        return self.node(op, [a, b], 0, 1, .7, {"&": lambda x, y: x & y, "|": lambda x, y: x | y}[op], lambda x, y: f"{x} {op} {y}")

    def sel(self, c, a, b):
        if isinstance(a, (list, tuple)): return [self.sel(c, x, y) for x, y in zip(a, b)]
        if a is b: return a
        (al, ah), (bl, bh) = self._r(a), self._r(b)
        return self.node("sel", [c, a, b], min(al, bl), max(ah, bh), .85, lambda c, x, y: x if c else y, lambda c, x, y: f"{c}[0] ? {x} : {y}")

    def abs(self, a):
        return self.node("abs", [a], 0, max(-a.lo, a.hi), 1.6 + .0285 * a.w, lambda x: abs(x), lambda x: f"{x} < 0 ? -{x} : {x}")

    def clamp(self, a, lo, hi):
        if a.lo >= lo and a.hi <= hi: return a
        s = lambda x: self.lit(self.const(x))
        return self.node("clamp", [a], max(lo, a.lo), min(hi, a.hi), 2.3, lambda x: min(hi, max(lo, x)),
                         lambda x: f"{x} < {s(lo)} ? {s(lo)} : {x} > {s(hi)} ? {s(hi)} : {x}", k=(lo, hi))

    def max(self, a, b): return self.sel(a > b, a, b)

    def top_bit(self, a, lo, hi):               # of a value in [2^lo, 2^(hi+1))
        if lo == hi: return self.const(lo)
        f = lambda x: next((i for i in range(hi, lo, -1) if x >> i & 1), lo)
        return self.node("top", [a], lo, hi, 2.0 + .03 * (hi - lo),
                         f, lambda x: " : ".join([f"{x}[{i}] ? {i}" for i in range(hi, lo, -1)] + [str(lo)]), k=(lo, hi))

    def shift(self, a, k, left=False, w=None):  # by a value 0 <= k, four ways a stage
        if not isinstance(k, V) or k.op == "const":
            k = k.lo if isinstance(k, V) else k
            return a << k if left else a >> k
        assert k.lo >= 0
        n, i = k.hi.bit_length(), 0
        while i < n:
            m = min(2, n - i)
            s, step, top = k.bits(i, m), 1 << i, min((1 << m) - 1, k.hi >> i)
            if left:
                hi = min(a.hi << step * top, (1 << w - 1) - 1)
                lo = max(a.lo << step * top, -(1 << w - 1)) if a.lo < 0 else 0
                f = lambda x, y, step=step, ww=width(lo, hi): wrap(x << step * y, ww)
            else:
                lo, hi = min(a.lo, a.lo >> step * top), max(a.hi, a.hi >> step * top)
                f = lambda x, y, step=step: x >> step * y
            o = "<<<" if left else ">>>"
            sv = lambda x, y, step=step, o=o, m=m: (f"{y}[0] ? {x} {o} {step} : {x}" if m == 1 else
                 f"{y}[1] ? ({y}[0] ? {x} {o} {3 * step} : {x} {o} {2 * step}) : ({y}[0] ? {x} {o} {step} : {x})")
            a = self.node("sh" + o, [a, s], lo, hi, .95 if m > 1 else .85, f, sv, k=step)
            i += m
        return a

    def rsh(self, a, s):                        # rounding shift right; s a value or a number
        lo = self._r(s)[0]
        if self._r(s) == (lo, lo):
            return a << -lo if lo <= 0 else (a + (1 << lo - 1)) >> lo
        up = max(0, 1 - lo)
        return (self.shift(a << up, s + (up - 1)) + 1) >> 1

    def _unit(self, op, args, unit, lo, hi, py, **kw):
        return self.node(op, args, lo, hi, 0, py, None, unit=unit, **kw)

    def mul(self, a, b):
        if isinstance(b, int): b = self.const(b)
        if b.w > 18 or a.w < b.w and a.w <= 18: a, b = b, a
        assert a.w <= 25 and b.w <= 18, f"{a.w} x {b.w} bits is more than a DSP"
        c = [x * y for x in (a.lo, a.hi) for y in (b.lo, b.hi)]
        if a is b: c = [0, max(c)]
        return self._unit("mul", [a, b], "mul", min(c), max(c), lambda x, y: x * y)

    def curve(self, root, seg):                 # {base 24, slope 14} of hdl/curve_rom.sv
        t = curve_table(root)
        v = self._unit("rom", [seg], "root" if root else "recip", 0, (1 << 38) - 1, lambda a: t[a & 1023])
        return v.bits(14, 24), v.bits(0, 14)

    def ram(self, name, aw, w):
        self.rams.append((name, aw, w))
        return lambda a: self._unit("ram", [a], name, 0, (1 << w) - 1, lambda a: self.mem[name][a & (1 << aw) - 1])

    # evaluating -------------------------------------------------------------
    def model(self, values):                    # {port: value} -> {output: value}
        got = {id(v): values[v.kw["name"]] for v in self.inputs + self.cfgs}
        get = lambda v: v.lo if v.op == "const" else got[id(v)]
        for n in self.nodes: got[id(n)] = n.py(*map(get, n.args))
        return {name: get(v) for name, v in self.outputs}

    # scheduling -------------------------------------------------------------
    def schedule(self):
        ii, live, todo = self.ii, set(), [v for _, v in self.outputs]
        while todo:
            v = todo.pop()
            if id(v) not in live:
                live.add(id(v)); todo += v.args
        self.nodes = [n for n in self.nodes if id(n) in live]
        users, tail = {}, {}
        for n in self.nodes:
            for a in n.args: users.setdefault(id(a), []).append(n)
        for n in reversed(self.nodes):          # made in order, so this is from the back
            tail[id(n)] = max([tail[id(u)] for u in users.get(id(n), [])], default=0) + (LAT * 6 if n.ns == 0 and "unit" in n.kw else n.ns)
        count = {}
        for n in self.nodes:
            if "unit" in n.kw: count[n.kw["unit"]] = count.get(n.kw["unit"], 0) + 1
        self.units = {u: -(-c // ii) for u, c in count.items()}
        for u, c in self.units.items():
            assert u == "mul" or c <= (2 if u in ("recip", "root") else 1), f"{u} is asked {count[u]} times in {ii} clocks"
        self.table = {}                         # (unit, instance, phase) -> node, clock
        for v in self.inputs: v.t, v.at = -1, 0.0
        inner = {id(n) for n in self.nodes}
        wait = {id(n): len({id(a) for a in n.args if id(a) in inner}) for n in self.nodes}
        ready = [(-tail[id(n)], i, n) for i, n in enumerate(self.nodes) if not wait[id(n)]]
        order = {id(n): i for i, n in enumerate(self.nodes)}
        heapq.heapify(ready)
        while ready:
            _, _, n = heapq.heappop(ready)
            args = [a for a in n.args if a.op not in ("const", "cfg")]
            t = max([a.t for a in args], default=0)
            t = max(t, 0)
            come = lambda t: max([a.at if a.t == t else START for a in args], default=START)
            if "unit" in n.kw:
                while come(t) + (1.2 if ii <= 6 else 1.6) > BUDGET: t += 1       # the mux in front
                while (i := next((i for i in range(self.units[n.kw["unit"]]) if (n.kw["unit"], i, t % ii) not in self.table), None)) is None: t += 1
                self.table[n.kw["unit"], i, t % ii] = n, t
                n.kw["inst"], n.t, n.at = i, t + LAT, START + (.3 if n.op == "mul" else .8)
            else:
                if come(t) + n.ns > BUDGET: t += 1
                n.t, n.at = t, come(t) + n.ns
                assert n.at <= BUDGET, f"{n.op} of {n.w} bits is too slow for a clock"
            for u in {id(u): u for u in users.get(id(n), [])}.values():
                wait[id(u)] -= 1
                if not wait[id(u)]: heapq.heappush(ready, (-tail[id(u)], order[id(u)], u))
        self.end = max(v.t for _, v in self.outputs if v.t is not None) + 1
        return self

    # writing ----------------------------------------------------------------
    def lit(self, v): return f"-{v.w + 1}'sd{-v.lo}" if v.lo < 0 else f"{v.w}'sd{v.lo}"      # -1'sd1 is +1

    def ref(self, v, t):                        # v as seen in clock t
        if v.op == "const": return self.lit(v)
        if v.op == "cfg": return v.kw["name"]
        assert t >= v.t
        if t == v.t: return v.id
        k = (t - v.t - 1) // self.ii
        v.copies = max(v.copies, k + 1)
        return f"{v.id}_r{k}"

    def emit(self):
        self.schedule()
        ii, out, body = self.ii, [], []
        for i, n in enumerate(self.nodes): n.id = f"e{i}"
        for v in self.inputs: v.id = "i_" + v.kw["name"]
        for n in self.nodes:
            if "unit" in n.kw:
                u, i = n.kw["unit"], n.kw["inst"]
                e = {"mul": f"{n.w}'(mul_p{i})", "rom": f"$signed({{1'b0, {u}_q{i}}})", "ram": f"$signed({{1'b0, {u}_q{i}}})"}[n.op]
            else:
                e = n.sv(*[self.ref(a, n.t) for a in n.args])
            body.append((n, e))
        ports = []
        for (u, i, p), (n, t) in sorted(self.table.items()): ports.append((u, i, p, [self.ref(a, t) for a in n.args]))
        result = [f"{v.w}'({self.ref(v, self.end)})" for _, v in self.outputs]
        in_w, out_w = sum(v.w for v in self.inputs), sum(v.w for _, v in self.outputs)
        last = self.end // ii
        places = 1 << max(3, (last + 3).bit_length())
        aw, dw = max([a for _, a, _ in self.rams], default=0), max([w for _, _, w in self.rams], default=0)
        p = out.append
        p("// Written by hdl/gen/shade.py. Change that, not this.")
        for x in self.doc.strip().splitlines(): p(("// " + x.strip()).rstrip())
        p(f"//\n// An event every {ii} clocks, {self.end + 1} clocks from in to out; {self.units.get('mul', 0)} multipliers.")
        p("`timescale 1ns / 1ps\n`default_nettype none\n")
        p(f"module {self.name} #\n  (\n    parameter integer TAG_W = 8,\n    localparam int S_W = TAG_W + {in_w},\n    localparam int M_W = TAG_W + {out_w}\n  )\n  (")
        p("    input  wire            aclk, aresetn,")
        for v in self.cfgs: p(f"    input  wire signed [{v.w - 1}:0] {v.kw['name']},      // held still")
        for k, (name, _, _) in enumerate(self.rams): p(f"    input  wire            {name}_we,")
        if self.rams: p(f"    input  wire [{aw - 1}:0]     mem_addr,\n    input  wire [{dw - 1}:0]     mem_data,")
        for what, ps, io in (("s_axis_tdata", [(v.kw["name"], v.w) for v in self.inputs], "input  wire "), ("m_axis_tdata", [(n, v.w) for n, v in self.outputs], "output wire ")):
            p(f"    // {{tag, " + ", ".join(f"{n}:{w}" for n, w in reversed(ps)) + "}, all signed")
            c = what[0]
            p(f"    {io}           {c}_axis_tvalid,\n    {io}[{c.upper()}_W-1:0]  {what},")
            p(f"    {'output' if c == 's' else 'input '} wire            {c}_axis_tready" + ("," if c == "s" else "\n  );\n"))
        p(f"  // The clock within the {ii}, twice over, and which events are where")
        p(f"  localparam int II = {ii}, LAST = {last}, PLACES = {places};")
        p(f"""  (* max_fanout = 64 *) logic [II-1:0] ph;
  logic [{max(1, (ii - 1).bit_length()) - 1}:0]                phn;
  logic [LAST:0]             v;
  logic [TAG_W-1:0]          tag [0:LAST];
  logic [$clog2(PLACES):0]   held;
  logic                      can_take;
  assign s_axis_tready = ph[II-1] && can_take;
  wire take = s_axis_tvalid && s_axis_tready;
  wire give = m_axis_tvalid && m_axis_tready;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      ph <= II'(1); phn <= '0; v <= '0; held <= '0; can_take <= 1'b0;
    end else begin
      ph  <= {{ph[II-2:0], ph[II-1]}};
      phn <= ph[II-1] ? '0 : phn + 1'b1;
      if (ph[II-1]) v <= (LAST+1)'({{v, take}});
      held     <= held + ($clog2(PLACES)+1)'(take) - ($clog2(PLACES)+1)'(give);
      can_take <= held < ($clog2(PLACES)+1)'(PLACES);
    end
    if (ph[II-1]) begin
      tag[0] <= s_axis_tdata[{in_w} +: TAG_W];
      for (int i = 1; i <= LAST; i++) tag[i] <= tag[i-1];
    end
  end
""")
        for u, c in self.units.items():
            for i in range(c):
                if u == "mul":
                    p(f"  logic signed [24:0] mul_a{i};\n  logic signed [17:0] mul_b{i};\n  (* use_dsp = \"yes\" *) logic signed [42:0] mul_m{i};\n  logic signed [42:0] mul_p{i};")
                    p(f"  always_ff @(posedge aclk) begin mul_m{i} <= mul_a{i} * mul_b{i}; mul_p{i} <= mul_m{i}; end")
                else:
                    p(f"  logic [{next((a for n, a, _ in self.rams if n == u), 10) - 1}:0] {u}_a{i};\n  wire  [{next((w for n, _, w in self.rams if n == u), 38) - 1}:0] {u}_q{i};")
            if u in ("recip", "root"):
                b = (f".b_seg({u}_a1), .b_base({u}_q1[37:14]), .b_slope({u}_q1[13:0])" if c > 1 else ".b_seg('0), .b_base(), .b_slope()")
                p(f"  curve_rom #(.ROOT({int(u == 'root')})) u_{u} (.clk(aclk), .a_seg({u}_a0), .a_base({u}_q0[37:14]), .a_slope({u}_q0[13:0]),\n    {b});")
        for name, a, w in self.rams:
            p(f"  ram_2clk #(.W({w}), .AW({a})) u_{name} (.clk(aclk), .we({name}_we), .waddr(mem_addr[{a - 1}:0]), .d(mem_data[{w - 1}:0]),\n    .raddr({name}_a0), .q({name}_q0));")
        p("\n  // Every step, and on its right the clock it is there")
        keep = [v for v in self.inputs + self.nodes if v.copies]
        for v in keep: p(f"  logic signed [{v.w - 1}:0] " + ", ".join(f"{v.id}_r{k}" for k in range(v.copies)) + ";")
        at = 0
        for v in self.inputs:
            p(f"  wire signed [{v.w - 1}:0] {v.id} = s_axis_tdata[{at} +: {v.w}];")
            at += v.w
        for n, e in body: p(f"  wire signed [{n.w - 1}:0] {n.id} = {e};" + f"  // {n.t}")
        p("\n  // Held values, by the phase they are made in")
        p("  always_ff @(posedge aclk) begin")
        for ph in range(ii):
            of = [v for v in keep if v.t % ii == ph]
            if of: p(f"    if (ph[{ph}]) begin")
            for v in of:
                p("      " + " ".join(f"{v.id}_r{k} <= {v.id}{f'_r{k - 1}' if k else ''};" for k in range(v.copies)))
            if of: p("    end")
        p("  end\n\n  // What the shared units are asked in each phase\n  always_ff @(posedge aclk) begin")
        for u, c in self.units.items():
            for i in range(c):
                mine = [x for x in ports if x[:2] == (u, i)]
                p("    case (phn)")
                for _, _, ph, a in mine:
                    p(f"      {ph}: " + (f"begin mul_a{i} <= 25'({a[0]}); mul_b{i} <= 18'({a[1]}); end" if u == "mul" else f"{u}_a{i} <= {next((x for n, x, _ in self.rams if n == u), 10)}'({a[0]});"))
                p("      default: " + (f"begin mul_a{i} <= 'x; mul_b{i} <= 'x; end" if u == "mul" else f"{u}_a{i} <= 'x;") + "\n    endcase")
        p("  end\n")
        p(f"  logic [M_W-1:0] res;\n  logic           done;\n  always_ff @(posedge aclk) begin\n    done <= aresetn && ph[{self.end % ii}] && v[{last}];")
        p(f"    res  <= {{tag[{last}],\n             " + ",\n             ".join(reversed(result)) + "};\n  end")
        p(f"""  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire""")
        self.held_bits = sum(v.w * v.copies for v in keep)
        return "\n".join(out) + "\n"


def structs(g):                                 # the port words of a block, by field name
    out = []
    for way, ps in ("in", [(v.kw["name"], v.w) for v in g.inputs]), ("out", [(n, v.w) for n, v in g.outputs]):
        have, fields = dict(ps), []
        for n, w in ps:                         # x0 x1 x2 make a vector, x0 the lowest
            if n[:-1] and n[-1] in "012" and all(have.get(n[:-1] + c) == w for c in "012"):
                if n[-1] == "0": fields.append(f"    logic [2:0][{w - 1}:0] {n[:-1]};")
            else:
                fields.append(f"    logic [{w - 1}:0] {n};")
        out += ["  typedef struct packed {"] + fields[::-1] + [f"  }} {g.name}_{way}_t;", ""]
    return out


def curve_table(root, memo={}):                 # the same arithmetic as hdl/curve_rom.sv
    if root not in memo:
        t = []
        f = (lambda x: 1 / math.sqrt(x)) if root else (lambda x: 1 / x)
        for i in range(1024):
            a = (1 + i / 512 if i < 512 else 2 + (i - 512) / 256) if root else 1 + i / 1024
            b = a + ((1 / 512 if i < 512 else 1 / 256) if root else 1 / 1024)
            ya, yb, mid = f(a), f(b), f((a + b) / 2)
            base = min(math.floor((ya - ((ya + yb) / 2 - mid) / 2) * 2**24 + .5), 2**24 - 1)
            t.append(base << 14 | 2 * math.floor((ya - yb) * 2**23 + .5))
        memo[root] = t
    return memo[root]

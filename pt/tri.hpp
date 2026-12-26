// The ray-triangle test in the integer formats the RTL would use.
//
// Moller-Trumbore, no divide until a hit is accepted. sim/tri_model.py is the twin
// the RTL benches use; `preview --vectors` writes the cases that hold them together. Everything is in the
// scene's own grid: the longest axis spans [0, 1] and a vertex is TRI_W
// fractional bits. Each product is at most 25 x 18 bits, so one multiply is one
// DSP48E1, and there are 24 of them:
//
//   p   = d x e2    6    18 x 18, kept exact, then rounded to 25 bits
//   det = e1 . p    3    18 x 25
//   u   = s . p     3    18 x 25      s = o - v0
//   q   = s x e1    6    18 x 18, rounded to 25 bits
//   v   = d . q     3    18 x 25
//   tn  = e2 . q    3    18 x 25
//
// A rounded p or q can leave two triangles that share an edge each believing the
// ray went past the other. The test accepts half an ULP of p or q outside
// instead, the most the rounding can move it: a duplicate hit is harmless, a hole is
// a bright pixel.

#ifndef PT_TRI_HPP
#define PT_TRI_HPP

#include <cstdint>
#include <cstdlib>

#include "../bvh/quant.hpp"

// Widths chosen by `preview --check` on the 5,000-triangle robot. At 16 and 22 bits
// the rounding let 777 of 200,000 rays hit a triangle seen edge-on that was not
// there; at 17 and 25, which is what the DSP ports hold, 26 did.
constexpr int TRI_W = 17;           // fractional bits of a vertex
constexpr int DIR_W = 17;           // fractional bits of a direction (18 bits signed)
constexpr int PQ_FRAC = 25;         // fractional bits of p and q (25 bits signed)
constexpr int T_FRAC = 22;           // fractional bits of a hit distance
constexpr int UV_W = 12;             // fractional bits of the barycentrics

struct TriQ {
    int32_t v0[3], e1[3], e2[3];     // TRI_W fractional bits
};

struct RayQ {
    int32_t o[3];                    // TRI_W fractional bits
    int32_t d[3];                    // DIR_W fractional bits
};

struct TriHit {
    bool hit = false;
    int64_t t = 0;                   // T_FRAC fractional bits
    int32_t u = 0, v = 0;            // UV_W fractional bits
};

// Largest operand seen per port, so the widths above are checked, not assumed.
struct TriWidths {
    int64_t s = 0, e = 0, d = 0, pq = 0, acc = 0;
    static void up(int64_t& m, int64_t x) { x = x < 0 ? -x : x; if (x > m) m = x; }
};

inline int64_t round_shift(int64_t v, int s) { return (v + (int64_t(1) << (s - 1))) >> s; }

// The operand widths hold if the host keeps to this: |e1| and |e2| times the longest
// |s| stay under a half. Then |p|, |q| < 1/2 and every sum is below 1/2, so u + v
// is below 1 (43 bits signed). A scene that breaks it needs its triangles split.
constexpr int ACC_W = TRI_W + PQ_FRAC + 1;

// hdl/axis_bvh_tri.sv: the 24 multiplies and the edge test. One a clock.
struct TriEdges {
    bool hit = false;
    int64_t det = 0, tn = 0, u = 0, v = 0;       // TRI_W + PQ_FRAC, none negative
};

inline TriEdges tri_edges(const RayQ& r, const TriQ& t, TriWidths& w) {
    int64_t s[3], p[3], q[3];
    for (int a = 0; a < 3; ++a) {
        s[a] = int64_t(r.o[a]) - t.v0[a];
        w.up(w.s, s[a]); w.up(w.e, t.e1[a]); w.up(w.e, t.e2[a]); w.up(w.d, r.d[a]);
    }
    for (int a = 0; a < 3; ++a) {
        int b = (a + 1) % 3, c = (a + 2) % 3;
        p[a] = round_shift(int64_t(r.d[b]) * t.e2[c] - int64_t(r.d[c]) * t.e2[b], DIR_W + TRI_W - PQ_FRAC);
        q[a] = round_shift(s[b] * t.e1[c] - s[c] * t.e1[b], 2 * TRI_W - PQ_FRAC);
        w.up(w.pq, p[a]); w.up(w.pq, q[a]);
    }
    int64_t det = 0, u = 0, v = 0, tn = 0, tol_u = 0, tol_v = 0;
    for (int a = 0; a < 3; ++a) {
        det += t.e1[a] * p[a];                       // TRI_W + PQ_FRAC
        u += s[a] * p[a];                            // TRI_W + PQ_FRAC
        v += r.d[a] * q[a];                          // DIR_W + PQ_FRAC, same thing
        tn += t.e2[a] * q[a];                        // TRI_W + PQ_FRAC
        tol_u += std::llabs(s[a]);
        tol_v += std::llabs(r.d[a]);
    }
    static_assert(TRI_W == DIR_W, "u and v are compared against the same det");
    w.up(w.acc, det); w.up(w.acc, u); w.up(w.acc, v); w.up(w.acc, tn);
    TriEdges h;
    if (det == 0) return h;
    if (det < 0) { det = -det; u = -u; v = -v; tn = -tn; }
    const int64_t eu = tol_u / 2, ev = tol_v / 2;
    if (u < -eu || v < -ev || u + v > det + eu + ev || tn <= 0) return h;
    h.hit = true; h.det = det; h.tn = tn; h.u = u < 0 ? 0 : u; h.v = v < 0 ? 0 : v;
    return h;
}

// hdl/axis_bvh_tri_div.sv: the divides, only for a test that passed. A hit at
// 2^T_INT or beyond is dropped; the scene box is smaller than that.
constexpr int T_INT = 3;

inline TriHit tri_divide(const TriEdges& e) {
    TriHit h;
    if (!e.hit || (e.tn >> T_INT) >= e.det) return h;
    // __int128 stands for a plain long division.
    h.hit = true;
    h.t = int64_t((__int128(e.tn) << T_FRAC) / e.det);
    auto bary = [&](int64_t x) { return x >= e.det ? 1 << UV_W : int32_t((__int128(x) << UV_W) / e.det); };
    h.u = bary(e.u); h.v = bary(e.v);
    return h;
}

inline TriHit tri_q(const RayQ& r, const TriQ& t, int64_t t_max, TriWidths& w) {
    TriHit h = tri_divide(tri_edges(r, t, w));
    if (h.t >= t_max) h = {};
    return h;
}

#endif  // PT_TRI_HPP

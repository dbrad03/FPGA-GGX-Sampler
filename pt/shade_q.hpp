// Ray setup and shading in the integer formats the RTL would use.
//
// Positions are in the scene's grid, 17 fractional bits, 24 bits in all: 64 scene
// lengths each way. Directions and other unit vectors are 18 bits, 17 of them
// fraction. Every product goes through mul(), 25 x 18 bits signed, one DSP48E1, or
// wide(), 25 x 25, two. Built with -DCHECK_WIDTHS (make -C pt widths) they stop the
// program if an operand does not fit.
//
// Every divide and square root is one of two table look-ups (Curve), good to about 21
// bits. The sampler is the one thing that is not integer here: it is the reference
// formula with its operands and its Oct32 answer in the Lane's formats.

#ifndef PT_SHADE_Q_HPP
#define PT_SHADE_Q_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>

#include "../bvh/quant.hpp"
#include "tri.hpp"

namespace q {

constexpr int U = 17;                       // fractional bits of positions and unit vectors
constexpr int64_t ONE = int64_t(1) << U;
constexpr int THR_W = 15;                   // throughput: 2 + 15 bits, unsigned
constexpr int RAD_W = 20;                   // radiance: 4 + 20 bits, unsigned
constexpr int SKY_N = 128;                  // 64 left the sky and floor 1% dark: the glow is a few texels wide

using V = std::array<int64_t, 3>;

inline int64_t rsh(int64_t v, int s) { return s <= 0 ? v << -s : (v + (int64_t(1) << (s - 1))) >> s; }
inline int64_t clampi(int64_t v, int64_t lo, int64_t hi) { return v < lo ? lo : v > hi ? hi : v; }
inline int64_t unit(int64_t v) { return clampi(v, 1 - ONE, ONE - 1); }        // fits 18 bits
#ifdef CHECK_WIDTHS
inline void fits(int64_t v, int bits, int line) {
    if (v >= int64_t(1) << (bits - 1) || v < -(int64_t(1) << (bits - 1))) { std::fprintf(stderr, "shade_q.hpp:%d: %lld does not fit %d bits\n", line, (long long)v, bits); std::abort(); }
}
#else
inline void fits(int64_t, int, int) {}
#endif
inline int64_t mul(int64_t a, int64_t b, int line = __builtin_LINE()) { fits(a, 25, line); fits(b, 18, line); return a * b; }
inline int64_t wide(int64_t a, int64_t b, int line = __builtin_LINE()) { fits(a, 25, line); fits(b, 25, line); return a * b; }
inline V neg(V a) { return {-a[0], -a[1], -a[2]}; }
inline int64_t dot(V a, V b, int line = __builtin_LINE()) { return mul(a[0], b[0], line) + mul(a[1], b[1], line) + mul(a[2], b[2], line); }
inline int64_t fix(double x, int frac) { return std::llround(std::ldexp(x, frac)); }

// ---------------------------------------------------------------------------
// 1/x and 1/sqrt(x): normalize, look up a segment, one multiply. hdl/curve_rom.sv, one
// block RAM each.
// ---------------------------------------------------------------------------
struct Sci { int64_t m; int e; };           // m * 2^-e, m 24 bits with the top one set

struct Curve {
    int64_t base[1024], slope[1024];
    // 0: 1/x, x in [1, 2). 1: 1/sqrt(x), x in [1, 4), half the segments to each octave.
    explicit Curve(bool root) {
        for (int i = 0; i < 1024; ++i) {
            double a = root ? (i < 512 ? 1 + i / 512. : 2 + (i - 512) / 256.) : 1 + i / 1024.;
            double b = a + (root ? (i < 512 ? 1 / 512. : 1 / 256.) : 1 / 1024.);
            double ya = root ? 1 / std::sqrt(a) : 1 / a, yb = root ? 1 / std::sqrt(b) : 1 / b;
            double mid = root ? 1 / std::sqrt((a + b) / 2) : 2 / (a + b);
            double sag = ((ya + yb) / 2 - mid) / 2;                 // split the chord's error
            base[i] = std::min<int64_t>(fix(ya - sag, 24), (1 << 24) - 1);
            slope[i] = 2 * fix(ya - yb, 23);                        // {base, slope} then fit 36 bits
        }
    }
    int64_t at(int seg, int64_t frac, int bits) const { return base[seg] - (mul(slope[seg], frac) >> bits); }
};

inline int top_bit(int64_t x) { int b = -1; while (x) { x >>= 1; ++b; } return b; }

inline Sci recip(int64_t x) {
    static const Curve c(false);
    const int n = top_bit(x);
    const int64_t m = n > 23 ? x >> (n - 23) : x << (23 - n);       // 1.23
    return {c.at(int(m >> 13) & 1023, m & 8191, 13), 24 + n};
}

inline Sci rsqrt(int64_t x) {
    static const Curve c(true);
    const int n = top_bit(x), odd = n & 1;
    const int64_t m = n > 23 ? x >> (n - 23) : x << (23 - n);
    return {c.at(odd << 9 | (int(m >> 14) & 511), m & 16383, 14), 24 + (n >> 1)};
}

// v has `frac` fractional bits and at most 25 bits. The square is taken of 18-bit
// components, the division done on the full ones.
inline V normalize(V v) {
    int64_t big = std::max({std::llabs(v[0]), std::llabs(v[1]), std::llabs(v[2])});
    if (!big) return {0, ONE - 1, 0};
    const int s = 16 - top_bit(big);                                 // to 17 bits and sign
    V n;
    for (int a = 0; a < 3; ++a) n[a] = unit(rsh(v[a], -s));
    const Sci r = rsqrt(dot(n, n));
    for (int a = 0; a < 3; ++a) n[a] = unit(rsh(mul(r.m, n[a]), r.e - U));
    return n;
}

// Octahedral fields back to a direction, not normalized: `bits` fractional bits.
inline V oct_decode(uint32_t a, uint32_t b, int bits) {
    const int64_t one = int64_t(1) << bits, x = 2 * int64_t(a) + 1 - one, y = 2 * int64_t(b) + 1 - one;
    const int64_t z = one - std::llabs(x) - std::llabs(y);
    if (z >= 0) return {x, y, z};
    return {x >= 0 ? one - std::llabs(y) : std::llabs(y) - one, y >= 0 ? one - std::llabs(x) : std::llabs(x) - one, z};
}

// ---------------------------------------------------------------------------
// What the host writes before a frame
// ---------------------------------------------------------------------------
struct Material {
    int64_t base[3], f0[3];                 // 17 fractional bits
    int64_t emit[3], last[3];               // RAD_W; `last` for the last bounce: emit and a guess at the light after it
    int64_t a2;                             // alpha squared, 17
    double alpha;                           // as UQ0.32 on the wire
    bool two;                               // has a matte lobe
};

struct Shading { uint16_t n[3][2], ng[2]; uint8_t mat; };       // 11-bit octahedral fields

struct Scene {
    int64_t lo[3], hi[3];                   // the scene box
    int64_t floor_y, lift;                  // lift: how far a bounce starts off its surface
    std::vector<Shading> tri;
    std::vector<Material> mat;
    Material floor;
    int64_t kx, cx, kz, cz;                 // floor pattern: turns of 2^32 per grid step
    int64_t ripple[1024];                   // 32-bit turns
    double floor_alpha[1024];
    int64_t floor_a2[1024];
    int64_t fog[513];                       // 1 - exp(-t^2/260), 17 bits, a sixteenth of a scene length apart
    int64_t sky[SKY_N][SKY_N][3];                 // RAD_W, from RGB9E5
};

// ---------------------------------------------------------------------------
// Ray setup
// ---------------------------------------------------------------------------
struct Setup { bool in = false; V at; int64_t invd[3]; bool flat[3]; };

// `at` is where the ray goes in, or its origin if it is inside already. The box is
// convex, so the ray meets it if the point where it has passed every plane it started
// outside of is within the box: three products and six compares.
inline Setup setup(const Scene& s, V o, V d) {
    constexpr int64_t SLACK = 32, BACK = 16;    // 2^-17 of the scene
    Setup r; int64_t t = 0; bool miss = false;
    for (int a = 0; a < 3; ++a) {
        const int64_t mag = std::llabs(d[a]);
        r.flat[a] = mag <= (ONE >> 9);          // the box test's limit on 1/d
        r.invd[a] = 0;
        if (!r.flat[a]) {
            const Sci i = recip(mag);
            const int64_t v = std::min<int64_t>(rsh(i.m, i.e - U - 15), (1 << 24) - 1);
            r.invd[a] = d[a] < 0 ? -v : v;
        }
        const int64_t gap = o[a] < s.lo[a] ? s.lo[a] - o[a] : o[a] > s.hi[a] ? s.hi[a] - o[a] : 0;
        if (!gap) continue;
        if (r.flat[a] || (gap < 0) != (d[a] < 0)) { miss = true; continue; }
        t = std::max(t, wide(gap, r.invd[a]) >> 15);
    }
    if (t >> 24) { miss = true; t = (1 << 24) - 1; }
    t = std::max<int64_t>(0, t - BACK);
    for (int a = 0; a < 3; ++a) {
        r.at[a] = o[a] + rsh(mul(t, d[a]), U);
        miss |= r.at[a] < s.lo[a] - SLACK || r.at[a] > s.hi[a] + SLACK;
    }
    r.in = !miss;
    return r;
}

// The traversal unit's ray word. eps covers half a grid step of origin and the table's
// relative error in 1/d, over a distance within the box; both scale with 1/d.
inline QuantRay box_ray(const Setup& s) {
    QuantRay q{};
    for (int a = 0; a < 3; ++a) {
        const int64_t m = std::llabs(s.invd[a]);
        q.o[a] = int32_t((s.at[a] + 2) >> 2);
        q.invd[a] = int32_t(s.invd[a]);
        q.degen[a] = s.flat[a];
        q.eps[a] = (m >> 16) + (m >> 20) + 3;
    }
    return q;
}

// ---------------------------------------------------------------------------
// The sky, from its octahedral map
// ---------------------------------------------------------------------------
inline V sky(const Scene& s, V d) {
    const int64_t ax = std::llabs(d[0]), ay = std::llabs(d[1]), az = std::llabs(d[2]);
    const Sci r = recip(ax + ay + az);
    int64_t x = std::min(ONE, rsh(mul(r.m, ax), r.e - U)), y = std::min(ONE, rsh(mul(r.m, ay), r.e - U));
    if (d[2] < 0) { const int64_t f = ONE - y; y = ONE - x; x = f; }
    if (d[0] < 0) x = -x;
    if (d[1] < 0) y = -y;
    static_assert(SKY_N == 128 && U == 17);
    x = ((x + ONE) >> 3) - 128; y = ((y + ONE) >> 3) - 128;         // texels, 8 fractional bits
    const int i = int(x >> 8), j = int(y >> 8); const int64_t fx = x & 255, fy = y & 255;
    auto at = [&](int i, int j) {   // past an edge the map continues mirrored
        if (i < 0) { i = 0; j = SKY_N - 1 - j; } else if (i > SKY_N - 1) { i = SKY_N - 1; j = SKY_N - 1 - j; }
        if (j < 0) { j = 0; i = SKY_N - 1 - i; } else if (j > SKY_N - 1) { j = SKY_N - 1; i = SKY_N - 1 - i; }
        return s.sky[j][i];
    };
    const int64_t *a = at(i, j), *b = at(i + 1, j), *c = at(i, j + 1), *e = at(i + 1, j + 1);
    V out;
    for (int k = 0; k < 3; ++k) {
        const int64_t p = a[k] + rsh(mul(b[k] - a[k], fx), 8), q = c[k] + rsh(mul(e[k] - c[k], fx), 8);
        out[k] = p + rsh(mul(q - p, fy), 8);
    }
    return out;
}

// ---------------------------------------------------------------------------
// Shading: the surface, the Command, and what comes back
// ---------------------------------------------------------------------------
struct Frame { V x, y, n; };

inline Frame basis(V n) {
    const bool down = n[2] < 0;
    const Sci r = recip(ONE + std::llabs(n[2]));
    const int64_t xr = unit(rsh(mul(r.m, n[0]), r.e - U)), yr = unit(rsh(mul(r.m, n[1]), r.e - U));     // over 1 + |z|
    const int64_t xx = rsh(mul(n[0], xr), U), xy = rsh(mul(n[0], yr), U), yy = rsh(mul(n[1], yr), U);
    return {{unit(ONE - xx), -xy, down ? n[0] : -n[0]}, {down ? xy : -xy, unit(down ? yy - ONE : ONE - yy), -n[1]}, n};
}

struct Surface { V p, n, ng; const Material* m; double alpha; int64_t a2; };
inline void add_light(V& L, V thr, const int64_t* c);

// p from the clipped origin, whose t the traversal measured.
inline Surface at_triangle(const Scene& s, V at, V d, const Shading& t, int64_t dist, int64_t u, int64_t v) {
    Surface f; f.m = &s.mat[t.mat]; f.alpha = f.m->alpha; f.a2 = f.m->a2;
    for (int a = 0; a < 3; ++a) f.p[a] = at[a] + rsh(mul(dist, d[a]), T_FRAC);
    V c[3], n;
    for (int k = 0; k < 3; ++k) c[k] = oct_decode(t.n[k][0], t.n[k][1], 11);
    for (int a = 0; a < 3; ++a) n[a] = (c[0][a] << UV_W) + mul(c[1][a] - c[0][a], u) + mul(c[2][a] - c[0][a], v);
    f.ng = oct_decode(t.ng[0], t.ng[1], 11);
    if (dot(f.ng, d) > 0) f.ng = neg(f.ng);
    for (int64_t& x : n) x = rsh(x, UV_W - 5);              // 16 fractional bits
    if (dot(n, f.ng) < 0) n = neg(n);
    f.n = normalize(n);
    if (dot(f.n, d) > -fix(.02, 2 * U)) f.n = normalize(f.ng);      // the interpolated normal faces away
    return f;
}

inline Surface at_floor(const Scene& s, V o, V d, int64_t t) {
    Surface f; f.m = &s.floor;
    for (int a = 0; a < 3; ++a) f.p[a] = o[a] + rsh(mul(t, d[a]), U);
    f.p[1] = s.floor_y;
    f.n = {0, ONE - 1, 0}; f.ng = {0, 1 << 11, 0};
    const uint32_t i = uint32_t(mul(f.p[2], s.kz) + s.cz) >> 22;
    const uint32_t j = uint32_t(mul(f.p[0], s.kx) + s.cx + s.ripple[i]) >> 22;
    f.alpha = s.floor_alpha[j]; f.a2 = s.floor_a2[j];
    return f;
}

// A ray that met no triangle: the sky, or the floor through fog. The floor lies below
// the whole model, so it only shows where that is missed. hdl/pt_miss.sv.
struct Miss { bool live; V thr, L; Surface f; };
inline Miss miss(const Scene& s, V o, V d, int64_t invd_y, bool flat_y, bool last, V thr, V L) {
    Miss r{false, thr, L, {}};
    const bool up = d[1] >= 0;
    V glow = sky(s, {d[0], up ? d[1] : fix(.02, U), d[2]});
    const int64_t t = flat_y ? int64_t(1) << 40 : wide(s.floor_y - o[1], invd_y) >> 15;
    const int64_t far = t >> (U - 4);
    if (up || far >= 512) { add_light(r.L, thr, glow.data()); return r; }         // sky, or all fog
    const int64_t fog = s.fog[far] + rsh(mul(s.fog[far + 1] - s.fog[far], t & 8191), 13);
    for (int c = 0; c < 3; ++c) glow[c] = rsh(mul(glow[c], fog), U);
    add_light(r.L, thr, glow.data());
    for (int c = 0; c < 3; ++c) r.thr[c] = rsh(mul(ONE - fog, thr[c]), U);
    r.f = at_floor(s, o, d, t);
    if (last) add_light(r.L, r.thr, s.floor.last);
    r.live = !last;
    return r;
}

inline V to_view(const Frame& f, V d) {
    return {unit(-rsh(dot(d, f.x), U)), unit(-rsh(dot(d, f.y), U)), unit(-rsh(dot(d, f.n), U))};
}

// The bounce. `h` is the Lane's word, normalized. Returns false when the path ends.
inline bool bounce(const Surface& f, const Frame& b, bool matte, V wo, V h, V& thr, V& d) {
    constexpr int64_t THR_MAX = (int64_t(1) << 17) - 1;
    const Material& m = *f.m;
    V wi = h;
    if (matte) {
        for (int k = 0; k < 3; ++k) thr[k] = std::min(THR_MAX, rsh(mul(thr[k], m.base[k]), U - 1));
    } else {
        const int64_t c = std::max<int64_t>(0, unit(rsh(dot(wo, h), U)));
        for (int a = 0; a < 3; ++a) wi[a] = unit(rsh(mul(h[a], c), U - 1) - wo[a]);
        if (wi[2] <= 0) return false;
        const int64_t k1 = unit(ONE - c), k2 = rsh(mul(k1, k1), U), k5 = rsh(mul(rsh(mul(k2, k2), U), k1), U);
        const int64_t z = wi[2], s = (f.a2 << U) + mul(ONE - f.a2, rsh(mul(z, z), U));        // 34 fractional bits
        const Sci r = rsqrt(s);
        const int64_t root = rsh(mul(s >> 11, r.m >> 7), r.e - 18);                    // 17
        const Sci g = recip(z + root);
        const int64_t G = std::min(ONE, rsh(mul(g.m, z), g.e - 1 - U));                     // 2z / (z + root)
        for (int k = 0; k < 3; ++k) {
            const int64_t w = rsh(mul(G, unit(m.f0[k] + rsh(mul(ONE - m.f0[k], k5), U))), U);
            thr[k] = std::min(THR_MAX, rsh(mul(w, thr[k]), m.two ? U - 1 : U));
        }
    }
    for (int a = 0; a < 3; ++a) d[a] = unit(rsh(mul(b.x[a], wi[0]) + mul(b.y[a], wi[1]) + mul(b.n[a], wi[2]), U));
    return dot(d, f.ng) > 0;
}

inline V leave(const Scene& s, const Surface& f) {
    V o;
    for (int a = 0; a < 3; ++a) o[a] = f.p[a] + rsh(mul(f.ng[a], s.lift), 11);
    return o;
}

inline void add_light(V& L, V thr, const int64_t* c) {
    for (int k = 0; k < 3; ++k) L[k] = std::min<int64_t>(L[k] + rsh(mul(c[k], thr[k]), THR_W), (int64_t(1) << (RAD_W + 4)) - 1);
}

// ---------------------------------------------------------------------------
// What a pixel keeps. hdl/pt_blend.sv.
// ---------------------------------------------------------------------------
constexpr int MEAN_W = 24;                  // the mean: 4 + 24 bits, unsigned

// `got` is the sum of `paths` new paths, RAD_W. The mean stands for n paths, and before
// the new ones for no more than `history`.
inline void blend(V& mean, int64_t& n, V got, int64_t paths, int64_t history) {
    n = std::min(n, history) + paths;
    const Sci r = recip(std::max<int64_t>(1, n));
    for (int64_t& m : mean) {
        const int64_t off = (got[size_t(&m - &mean[0])] << (MEAN_W - RAD_W)) - (mul(m >> 14, paths) * (1 << 14) + mul(m & 16383, paths));
        m = clampi(m + rsh(mul(rsh(off, 8), r.m >> 7), r.e - 15), 0, (int64_t(1) << 28) - 1);
    }
}

// The tone curve's table: 64 cells up to 2^-11, then 64 to each octave.
inline int tone_cell(int64_t mean) {
    const int t = std::max(12, top_bit(mean));
    return (t - 12) << 6 | int(mean >> (std::max(13, t) - 6) & 63);
}
inline double tone_middle(int cell) {       // in units of the mean
    const int t = (cell >> 6) + 12, s = std::max(13, t) - 6;
    return double(int64_t((t > 12) << 6 | (cell & 63)) << s) + (1 << s) / 2.;
}

}  // namespace q

#endif  // PT_SHADE_Q_HPP

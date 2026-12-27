// The live path tracer, on a CPU, before any of it is RTL.
//
//   pt/preview --scene pt/assets/seven_5000.pts --spp 1,16,256 --out pt/out/a
//
// --arith hw   the hardware's integers (default)
// --arith ref  the same renderer in double precision
//
// WHAT IS EXACT AND WHAT IS NOT. In hw mode a path is integers from the camera ray to
// the light it adds: pt/shade_q.hpp for ray setup and shading, bvh/quant.hpp for the
// box test and pt/tri.hpp for the triangles, all of it checked against the RTL bit
// for bit. The sampler is its reference formula followed by the Oct32 rounding, not
// the Lane bit for bit. Only live() keeps its picture in integers; elsewhere the sum over
// frames is in double.
//
// --allocate even|noise|hero|weights|both   where each frame's paths go; see allocate()
// --weights FILE   "PART WEIGHT" lines; PART is a material index, floor, sky or *
// --budget MS   the live rule instead: a time per frame, --spp frames of it; see live()
// --move DEG    with it, turn the camera this much a frame; --history N is what a pixel's
//               past may count for, in paths: 3 while turning, 7 if slowly, 4080 when still; --stop M: the last M frames stand
//
// --dump-rtl BASE   writes the scene memories and a sample of rays, for sim/
// --check N --vectors FILE   also writes a sample of the triangle tests, for sim/
//
// It also counts what the hardware would do (box steps, triangle tests, stack
// depth, Commands), which is where the frame-time estimate comes from.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "../bvh/bvh.hpp"
#include "../bvh/ggx.hpp"
#include "../bvh/quant.hpp"
#include "../bvh/shade.hpp"
#include "shade_q.hpp"
#include "tri.hpp"

struct SceneMaterial { float base[3], alpha, metal, emit[3]; };
struct Corner { Vec3 n[3]; uint32_t mat; };

struct Options {
    std::string dump, vectors, scene, out = "pt/out/preview", allocate = "even", weights;
    int width = 640, height = 360, bounces = 2, frames = 1, first_index = 0, check = 0;
    int window[4] = {0, 0, 0, 0};
    std::vector<uint32_t> limits;       // of a live run to repeat
    std::vector<int> spp{64};
    double yaw = 24, pitch = 7, dist = 6.3, fov = 34, yaw_step = 0, lift = 0.10;
    double budget = 0, move = 0;
    int history = -1, stop = 0;
    bool hw = true, index_seq = true, raw = false, tape = false;
} opt;

struct Stats {
    uint64_t rays = 0, culled = 0, steps = 0, tris = 0, commands = 0, matte = 0, paths = 0, origin_oob = 0;
    int stack = 0;
    TriWidths w;
    void add(const Stats& s) {
        rays += s.rays; culled += s.culled; steps += s.steps; tris += s.tris;
        commands += s.commands; matte += s.matte; paths += s.paths; origin_oob += s.origin_oob;
        stack = std::max(stack, s.stack);
        w.up(w.s, s.w.s); w.up(w.e, s.w.e); w.up(w.d, s.w.d); w.up(w.pq, s.w.pq); w.up(w.acc, s.w.acc);
    }
};

// ---------------------------------------------------------------------------
// Scene
// ---------------------------------------------------------------------------

static Mesh mesh;
static std::vector<Corner> corner;
static std::vector<SceneMaterial> mats;
static BVH bvh;
static QuantScene qs;
static std::vector<TriQ> triq;
static double floor_y;

static bool load(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    char magic[4]; uint32_t n[2];
    bool ok = std::fread(magic, 1, 4, f) == 4 && !std::memcmp(magic, "PTS1", 4) && std::fread(n, 4, 2, f) == 2;
    if (ok) {
        mats.resize(n[1]);
        ok = std::fread(mats.data(), sizeof(SceneMaterial), n[1], f) == n[1];
        for (uint32_t i = 0; ok && i < n[0]; ++i) {
            float v[18]; uint32_t m;
            ok = std::fread(v, 4, 18, f) == 18 && std::fread(&m, 4, 1, f) == 1 && m < n[1];
            auto at = [&](int k) { return Vec3{v[k], v[k + 1], v[k + 2]}; };
            mesh.tris.push_back({at(0), at(3), at(6)});
            corner.push_back({{at(9), at(12), at(15)}, m});
        }
    }
    std::fclose(f);
    return ok;
}

static void prepare() {
    mesh.compute_bounds();
    floor_y = mesh.lo.y - opt.lift;
    if (opt.hw) {
        // Snap the vertices to the grid first and build the tree over the snapped
        // mesh, so the boxes contain what the triangle test will see.
        QuantScene g = quantize_scene(BVH{}, mesh, QuantFormat{});
        // Half a percent of room on every side, so that an origin a hair outside
        // the box still gives |o - v0| < 1, which is what 18 bits hold.
        const Vec3 corner0 = g.origin;
        g.scale *= .99;
        g.origin = corner0 - Vec3{.005, .005, .005} * (1 / g.scale);
        const double one = std::ldexp(1.0, TRI_W);
        auto grid = [&](Vec3 p, int a) { return int32_t(std::llround((p[a] - g.origin[a]) * g.scale * one)); };
        for (Triangle& t : mesh.tris) {
            TriQ q;
            for (int a = 0; a < 3; ++a) {
                q.v0[a] = grid(t.v0, a); q.e1[a] = grid(t.v1, a) - q.v0[a]; q.e2[a] = grid(t.v2, a) - q.v0[a];
            }
            triq.push_back(q);
            for (int a = 0; a < 3; ++a) {
                t.v0[a] = g.origin[a] + q.v0[a] / (one * g.scale);
                t.v1[a] = g.origin[a] + (q.v0[a] + q.e1[a]) / (one * g.scale);
                t.v2[a] = g.origin[a] + (q.v0[a] + q.e2[a]) / (one * g.scale);
            }
        }
        double longest = 0;
        for (const TriQ& t : triq) for (const int32_t* e : {t.e1, t.e2})
            longest = std::max(longest, std::sqrt(double(e[0]) * e[0] + double(e[1]) * e[1] + double(e[2]) * e[2]) / one);
        double reach = std::max(1.0, (length(mesh.hi - mesh.lo) + .02) * g.scale);
        if (longest * reach >= .5) {
            std::fprintf(stderr, "a triangle edge spans %.2f of the scene; with a diagonal of %.2f the triangle test needs under %.2f\n", longest, reach, .5 / reach);
            std::exit(1);
        }
        bvh = build_bvh(mesh, 4, 16);
        // Keep the frame the triangles were snapped in; requantize the boxes in it.
        qs = quantize_scene(BVH{}, mesh, QuantFormat{});
        qs.origin = g.origin; qs.scale = g.scale; qs.boxes.resize(bvh.nodes.size());
        const int64_t k = int64_t(1) << qs.fmt.coord_w;
        for (size_t i = 0; i < bvh.nodes.size(); ++i) for (int a = 0; a < 3; ++a) {
            const AABB& b = bvh.nodes[i].box;
            // 1e-6 of a step absorbs the round trip through double, outward.
            qs.boxes[i].lo[a] = int32_t(std::max<int64_t>(0, int64_t(std::floor((b.lo[a] - qs.origin[a]) * qs.scale * k - 1e-6))));
            qs.boxes[i].hi[a] = int32_t(std::min<int64_t>(k, int64_t(std::ceil((b.hi[a] - qs.origin[a]) * qs.scale * k + 1e-6))));
        }
    } else {
        bvh = build_bvh(mesh, 4, 16);
    }
}

// ---------------------------------------------------------------------------
// Sky: a function the host bakes once into an octahedral map
// ---------------------------------------------------------------------------

// The hardware has it as a map, and an edge must be many texels wide not to look ragged:
// the lights fade over SOFT, and below the horizon, where only the floor hides it, it goes
// on as at the horizon.
constexpr double SOFT = .3;
static Vec3 sky_fn(Vec3 d) {
    double y = std::max(0., d.y);
    Vec3 a = Vec3{.055, .075, .13} * (1 - y) + Vec3{.010, .016, .040} * y;
    a = a + Vec3{1.0, .36, .10} * (.55 * std::exp(-90 * y * y) * std::max(0.0, .25 - .75 * d.z));
    auto soft = [&](Vec3 c, double su, double sw, Vec3 col) {
        c = normalize(c);
        Vec3 u = normalize(cross(c, {0, 1, 0})), w = cross(u, c);
        double k = dot(d, c);
        if (k <= 0) return;
        auto in = [&](double x, double s) { const double t = std::min(1., std::max(0., .5 + (s - std::fabs(x / k)) / SOFT)); return t * t * (3 - 2 * t); };
        a = a + col * (in(dot(d, u), su) * in(dot(d, w), sw));
    };
    soft({.55, .85, .60}, .85, .30, {2.6, 2.8, 3.1});
    soft({-.95, .35, .15}, .22, .8, {.6, 1.7, 3.0});
    return a;
}

using q::SKY_N;
static Vec3 sky_map[SKY_N][SKY_N];

static Vec3 round_rgb9e5(Vec3 c) {
    double m = std::max(c.x, std::max(c.y, c.z));
    if (m <= 0) return {};
    int e; std::frexp(m, &e);
    double k = std::ldexp(1.0, 9 - e);
    return {std::floor(c.x * k + .5) / k, std::floor(c.y * k + .5) / k, std::floor(c.z * k + .5) / k};
}

static void bake_sky() {
    for (int j = 0; j < SKY_N; ++j) for (int i = 0; i < SKY_N; ++i) {
        Vec3 s{};
        for (int k = 0; k < 64; ++k)
            s = s + sky_fn(oct_unproject((i + (k % 8 + .5) / 8) / SKY_N * 2 - 1, (j + (k / 8 + .5) / 8) / SKY_N * 2 - 1));
        sky_map[j][i] = round_rgb9e5(s * (1 / 64.));
    }
}

// ---------------------------------------------------------------------------
// Nearest hit
// ---------------------------------------------------------------------------

struct Surface { double t = INF; int tri = -1; double u = 0, v = 0; };

static Surface trace_ref(const Ray& r, Stats& st) {
    Surface s; Hit h;
    std::vector<std::pair<uint32_t, double>> stack;
    if (slab(bvh.nodes[0].box, r, INF) == INF) { st.culled++; return s; }
    uint32_t cur = 0;
    for (;;) {
        const Node& n = bvh.nodes[cur];
        bool down = false;
        if (n.is_leaf()) {
            for (uint32_t i = 0; i < n.count; ++i) {
                uint32_t p = bvh.prim_index[n.left_first + i]; double t; st.tris++;
                if (intersect_tri(mesh.tris[p], r, t) && t < h.t) { h.t = t; h.prim = p; }
            }
        } else {
            st.steps++;
            uint32_t a = n.left_first, b = a + 1;
            double ta = slab(bvh.nodes[a].box, r, h.t), tb = slab(bvh.nodes[b].box, r, h.t);
            if (tb < ta) { std::swap(a, b); std::swap(ta, tb); }
            if (tb != INF) stack.push_back({b, tb});
            if (ta != INF) { cur = a; down = true; }
        }
        st.stack = std::max(st.stack, int(stack.size()));
        while (!down) {
            if (stack.empty()) goto done;
            auto e = stack.back(); stack.pop_back();
            if (e.second < h.t) { cur = e.first; down = true; }
        }
    }
done:
    if (h.valid()) {
        const Triangle& t = mesh.tris[h.prim];
        Vec3 e1 = t.v1 - t.v0, e2 = t.v2 - t.v0, w = r.o + r.d * h.t - t.v0;
        double a = dot(e1, e1), b = dot(e1, e2), c = dot(e2, e2), x = dot(w, e1), y = dot(w, e2), D = a * c - b * b;
        s = {h.t, int(h.prim), (c * x - b * y) / D, (a * y - b * x) / D};
    }
    return s;
}

// The loop the traversal unit runs for one ray. The origin must already lie in or
// at the edge of the scene box; ray setup moves it there.
// --vectors: every so many triangle tests, for the RTL benches.
static FILE* vec_file = nullptr;
static void write_vector(const RayQ& r, const TriQ& t) {
    TriWidths w; TriEdges e = tri_edges(r, t, w); TriHit h = tri_divide(e);
    for (const int32_t* p : {r.o, r.d, t.v0, t.e1, t.e2}) std::fprintf(vec_file, "%d %d %d ", p[0], p[1], p[2]);
    std::fprintf(vec_file, "%d %lld %lld %lld %lld %d %lld %d %d\n", e.hit, (long long)e.det, (long long)e.tn, (long long)e.u, (long long)e.v, h.hit, (long long)h.t, h.u, h.v);
}

// --dump-rtl: the scene memories and a sample of rays with their answers, for
// sim/test_bvh_traverse.py. A child is {leaf, count - 1, index}: a leaf's index is its
// first triangle in leaf order, an interior node's is its pair.
static FILE *ray_file = nullptr, *setup_file = nullptr;
static std::vector<uint32_t> pair_of;

static uint32_t child_ref(uint32_t n) {
    const Node& c = bvh.nodes[n];
    return c.is_leaf() ? 1u << 15 | (c.count - 1) << 13 | c.left_first : pair_of[n];
}

static bool dump_scene(const std::string& base) {
    pair_of.assign(bvh.nodes.size(), 0);
    uint32_t pairs = 0;
    for (size_t i = 0; i < bvh.nodes.size(); ++i) if (!bvh.nodes[i].is_leaf()) pair_of[i] = pairs++;
    FILE* f = std::fopen((base + "_nodes.txt").c_str(), "w");
    if (!f) return false;
    for (const Node& n : bvh.nodes) if (!n.is_leaf()) {
        for (int hi = 0; hi < 2; ++hi) for (uint32_t c = n.left_first; c < n.left_first + 2; ++c) for (int a = 0; a < 3; ++a)
            std::fprintf(f, "%d ", hi ? qs.boxes[c].hi[a] : qs.boxes[c].lo[a]);
        std::fprintf(f, "%u %u\n", child_ref(n.left_first), child_ref(n.left_first + 1));
    }
    std::fclose(f);
    if (!(f = std::fopen((base + "_tris.txt").c_str(), "w"))) return false;
    for (uint32_t p : bvh.prim_index) {
        for (const int32_t* v : {triq[p].v0, triq[p].e1, triq[p].e2}) std::fprintf(f, "%d %d %d ", v[0], v[1], v[2]);
        std::fputc('\n', f);
    }
    std::fclose(f);
    return (ray_file = std::fopen((base + "_rays.txt").c_str(), "w")) != nullptr;
}

struct HwHit { int tri = -1; int64_t t = 0; int32_t u = 0, v = 0; };

// hdl/axis_bvh_traverse.sv, given its own ray word. The root box is not tested here.
static HwHit traverse(const RayQ& rq, QuantRay q, Stats& st) {
    const QuantFormat& f = qs.fmt;
    const double inf_t = std::ldexp(1.0, 3);
    int64_t best = int64_t(inf_t * std::ldexp(1.0, T_FRAC)) - 1;
    HwHit s; uint32_t slot = 0;
    const uint64_t steps0 = st.steps, tris0 = st.tris;
    auto box_t = [&] {   // T_FRAC -> the box test's t, rounded up
        return std::min(f.t_max_q(), shr_ceil(best, T_FRAC - f.t_frac));
    };
    auto refresh = [&] { q.t_max = box_t(); q.drift = shr_ceil(q.t_max, f.t_frac + f.invd_int - f.coord_w); };
    refresh();
    struct Entry { uint32_t node; int64_t t; } stack[64];
    int sp = 0; uint32_t cur = 0;
    for (;;) {
        const Node& n = bvh.nodes[cur];
        bool down = false;
        if (n.is_leaf()) {
            for (uint32_t i = 0; i < n.count; ++i) {
                uint32_t p = bvh.prim_index[n.left_first + i]; st.tris++;
                TriHit h = tri_q(rq, triq[p], best, st.w);
                if (vec_file && st.tris % 23 == 0) write_vector(rq, triq[p]);
                if (h.hit) { best = h.t; s = {int(p), h.t, h.u, h.v}; slot = n.left_first + i; }
            }
            refresh();
        } else {
            st.steps++;
            uint32_t a = n.left_first, b = a + 1;
            SlabResult ra = slab_q(q, qs.boxes[a], f), rb = slab_q(q, qs.boxes[b], f);
            if (rb.hit && (!ra.hit || rb.t0 < ra.t0)) { std::swap(a, b); std::swap(ra, rb); }
            if (rb.hit) { if (sp == 64) std::abort(); stack[sp++] = {b, rb.t0}; }
            if (ra.hit) { cur = a; down = true; }
        }
        st.stack = std::max(st.stack, sp);
        while (!down) {
            if (!sp) goto done;
            Entry e = stack[--sp];
            if (e.t < q.t_max) { cur = e.node; down = true; }
        }
    }
done:
    if (ray_file && st.rays % 97 == 0) {
        static std::mutex m; std::lock_guard<std::mutex> lock(m);
        for (int a = 0; a < 3; ++a) std::fprintf(ray_file, "%d %d %d %d %lld ", rq.o[a], rq.d[a], q.invd[a], q.degen[a], (long long)q.eps[a]);
        std::fprintf(ray_file, "%d %lld %u %d %d %d %d\n", s.tri >= 0, s.tri >= 0 ? (long long)best : 0, slot, s.u, s.v, int(st.steps - steps0), int(st.tris - tris0));
    }
    return s;
}

static Surface trace(Vec3 o, Vec3 d, Stats& st) {
    st.rays++;
    Ray r{o, d, {}}; r.prepare();
    return trace_ref(r, st);
}

// ---------------------------------------------------------------------------
// Paths
// ---------------------------------------------------------------------------

struct Shade { Vec3 n, base, f0, emit; double alpha; bool matte; };

static Vec3 vmul(Vec3 a, Vec3 b) { return a * b; }

// The film's black metal, lifted to the reflectance of real dark steel; the cloth
// keeps its colour. The head's texture is two outlines, cut into it by face.py.
static Shade surface_of(const SceneMaterial& q) {
    Shade m{};
    m.emit = Vec3{q.emit[0], q.emit[1], q.emit[2]} * 4;
    if (q.base[0] > 5 * q.base[1]) { m.base = {q.base[0], q.base[1], q.base[2]}; m.f0 = {.04, .04, .04}; m.alpha = .35; }
    else if (q.base[0] > 0 && q.base[0] < .005) { m.base = {q.base[0], q.base[1], q.base[2]}; m.f0 = {.04, .04, .04}; m.alpha = .10; }   // the visor: black glass
    else { m.base = {.02, .022, .027}; m.f0 = {.36, .39, .45}; m.alpha = .10; }
    return m;
}
constexpr Vec3 FLOOR_BASE{.10, .10, .11}, FLOOR_F0{.07, .07, .075};

constexpr int64_t BRIGHTEST = int64_t(12) << q::RAD_W;      // the most a path may add to the mean
constexpr int FLOOR = -1, SKY = -2;       // what a path meets first, or a material index

// The Command at bounce k: which lobe, where in its Sobol sequence, which sequence.
// Two lobes take turns so each keeps an unbroken one. One fmix32, in hdl/pt_aim.sv.
struct Turn { uint32_t seed, start; bool matte; };
static Turn turn_of(uint32_t pixel, int k, uint32_t index, bool two) {      // pixel: 10 bits of row, 10 of column
    const uint32_t h = fmix32(pixel << 3 | uint32_t(k));
    const bool matte = two && ((index + h) & 1);
    return {h ^ uint32_t(matte) << 31, two ? index >> 1 : index, matte};
}

static Vec3 path(Vec3 o, Vec3 d, uint32_t pixel, uint32_t index, Stats& st, int& first) {
    Vec3 L{}, thr{1, 1, 1};
    st.paths++;
    for (int k = 0;; ++k) {
        Surface s = trace(o, d, st);
        double tf = d.y < -1e-6 ? (floor_y - o.y) / d.y : INF;
        if (tf <= 0) tf = INF;
        if (!k) first = tf < s.t ? FLOOR : s.tri < 0 ? SKY : int(corner[size_t(s.tri)].mat);
        if (s.tri < 0 && tf == INF) return L + vmul(thr, sky_fn(d));

        Shade m; Vec3 ng, p;
        if (tf < s.t) {
            p = o + d * tf; ng = m.n = {0, 1, 0};
            // Polished floor with a slow variation in roughness; fades to sky.
            double wet = .5 + .5 * std::sin(p.x * 1.3 + std::sin(p.z * 1.7) * 1.5);
            double fog = 1 - std::exp(-tf * tf / 260);
            L = L + vmul(thr, sky_fn(normalize({d.x, 0.02, d.z}))) * fog;
            thr = thr * (1 - fog);
            m.base = FLOOR_BASE; m.f0 = FLOOR_F0; m.alpha = .03 + .20 * wet * wet;
        } else {
            const Triangle& t = mesh.tris[s.tri]; const Corner& c = corner[s.tri]; m = surface_of(mats[c.mat]);
            p = o + d * s.t;
            ng = normalize(cross(t.v1 - t.v0, t.v2 - t.v0));
            m.n = normalize(c.n[0] * (1 - s.u - s.v) + c.n[1] * s.u + c.n[2] * s.v);
        }
        if (dot(ng, d) > 0) ng = -ng;
        if (dot(m.n, ng) < 0) m.n = -m.n;
        if (dot(m.n, d) > -.02) m.n = ng;
        L = L + vmul(thr, m.emit);
        if (k == opt.bounces) return L + vmul(thr, m.base + m.f0) * .15;   // stand-in for the light it would have gathered

        bool two = m.base.x > .05;
        const Turn turn = turn_of(pixel, k, index, two);
        m.matte = turn.matte;
        double u1, u2;
        if (opt.index_seq) scrambled_sobol2d(turn.start, turn.seed, u1, u2);
        else scrambled_sobol2d(0, hash_combine(pixel, uint32_t(k), index), u1, u2);
        st.commands++; st.matte += m.matte;

        Vec3 X, Y; onb(m.n, X, Y);
        Vec3 wo{-dot(d, X), -dot(d, Y), -dot(d, m.n)}, wi;
        if (m.matte) {
            // The matte lobe is the same Command with the view on the normal, alpha 1.
            wi = sample_ggx_vndf(u1, u2, {0, 0, 1}, 1 - std::ldexp(1.0, -32));
            thr = vmul(thr, m.base) * 2;
        } else {
            Vec3 half = sample_ggx_vndf(u1, u2, wo, m.alpha);
            double c = std::max(0.0, dot(wo, half));
            wi = half * (2 * c) - wo;
            if (wi.z <= 0) return L;
            double F = std::pow(1 - c, 5), a2 = m.alpha * m.alpha;
            double G = 2 * wi.z / (wi.z + std::sqrt(a2 + (1 - a2) * wi.z * wi.z));
            thr = vmul(thr, m.f0 + (Vec3{1, 1, 1} - m.f0) * F) * (G * (two ? 2 : 1));
        }
        d = normalize(X * wi.x + Y * wi.y + m.n * wi.z);
        if (dot(d, ng) <= 0) return L;
        o = p + ng * 1.2e-3;
    }
}

// ---------------------------------------------------------------------------
// The same path in the hardware's integers: pt/shade_q.hpp around the traversal
// ---------------------------------------------------------------------------
static q::Scene scene_q;

static q::Material material_q(Vec3 base, Vec3 f0, Vec3 emit, double alpha) {
    q::Material m{};
    for (int k = 0; k < 3; ++k) {
        m.base[k] = q::fix(base[k], q::U); m.f0[k] = q::fix(f0[k], q::U);
        m.emit[k] = q::fix(emit[k], q::RAD_W); m.last[k] = q::fix(emit[k] + (base[k] + f0[k]) * .15, q::RAD_W);
    }
    m.alpha = alpha; m.a2 = q::fix(alpha * alpha, q::U); m.two = base.x > .05;
    return m;
}

static int64_t grid(double x, int a) { return std::llround((x - qs.origin[a]) * qs.scale * q::ONE); }

static void prepare_q() {
    q::Scene& s = scene_q;
    const AABB& box = bvh.nodes[0].box;
    for (int a = 0; a < 3; ++a) { s.lo[a] = grid(box.lo[a], a); s.hi[a] = grid(box.hi[a], a); }
    s.floor_y = grid(floor_y, 1); s.lift = std::llround(1.2e-3 * qs.scale * q::ONE);
    auto oct = [](Vec3 v, uint16_t* o) { double u, w; oct_project(v, u, w); o[0] = uint16_t(oct_quantize(u, 11)); o[1] = uint16_t(oct_quantize(w, 11)); };
    for (size_t i = 0; i < mesh.tris.size(); ++i) {
        q::Shading t; const Triangle& m = mesh.tris[i];
        for (int k = 0; k < 3; ++k) oct(corner[i].n[k], t.n[k]);
        oct(normalize(cross(m.v1 - m.v0, m.v2 - m.v0)), t.ng); t.mat = uint8_t(corner[i].mat);
        s.tri.push_back(t);
    }
    for (const SceneMaterial& m : mats) { Shade c = surface_of(m); s.mat.push_back(material_q(c.base, c.f0, c.emit, c.alpha)); }
    s.floor = material_q(FLOOR_BASE, FLOOR_F0, {}, 0);
    const double turn = std::ldexp(1.0, 32) / (2 * 3.14159265358979), step = 1 / (qs.scale * q::ONE);
    s.kz = std::llround(1.7 * step * turn); s.cz = std::llround(1.7 * qs.origin.z * turn);
    s.kx = std::llround(1.3 * step * turn); s.cx = std::llround(1.3 * qs.origin.x * turn);
    for (int i = 0; i < 1024; ++i) {
        const double x = std::sin((i + .5) / 1024 * 2 * 3.14159265358979), wet = .5 + .5 * x, alpha = .03 + .20 * wet * wet;
        s.ripple[i] = std::llround(1.5 * x * turn / 16384) * 16384;      // 18 bits
        // and 18 of alpha
        s.floor_alpha[i] = std::ldexp(std::round(std::ldexp(alpha, 18)), -18); s.floor_a2[i] = q::fix(alpha * alpha, q::U);
    }
    for (int i = 0; i <= 512; ++i) { const double t = i / 16. / qs.scale; s.fog[i] = q::unit(q::fix(1 - std::exp(-t * t / 260), q::U)); }
    s.fog[512] = q::ONE - 1;
    for (int j = 0; j < SKY_N; ++j) for (int i = 0; i < SKY_N; ++i) {
        int64_t* c = s.sky[j][i]; int e = 0;                    // three nine-bit numbers and a shift, 31 bits
        for (int k = 0; k < 3; ++k) c[k] = q::fix(sky_map[j][i][k], q::RAD_W);
        while (std::max({c[0], c[1], c[2]}) >> e > 511) ++e;
        for (int k = 0; k < 3; ++k) c[k] = std::min<int64_t>(511, q::rsh(c[k], e)) << e;
    }
}

// --dump-rtl: a ray and what setup makes of it, for sim/test_pt_ray_setup.py.
static void write_setup(q::V o, q::V d) {
    const q::Setup s = q::setup(scene_q, o, d); const QuantRay r = q::box_ray(s);
    static std::mutex m; std::lock_guard<std::mutex> lock(m);
    for (int a = 0; a < 3; ++a)
        std::fprintf(setup_file, "%lld %lld %lld %lld %d %lld ", (long long)o[a], (long long)d[a], s.in ? (long long)s.at[a] : 0, (long long)s.invd[a], s.flat[a], (long long)r.eps[a]);
    std::fprintf(setup_file, "%d\n", s.in);
}

// The box, some rays of a frame, and made-up ones: every size of direction, axes at
// and around the limits, origins inside, far off and exactly on the box's planes.
static bool dump_setup(const std::string& path) {
    if (!(setup_file = std::fopen(path.c_str(), "w"))) return false;
    for (const int64_t* b : {scene_q.lo, scene_q.hi}) std::fprintf(setup_file, "%lld %lld %lld ", (long long)b[0], (long long)b[1], (long long)b[2]);
    std::fputc('\n', setup_file);
    uint32_t seed = 7; auto rnd = [&](int64_t n) { seed = fmix32(seed + 0x9e3779b9u); return int64_t(seed % uint64_t(n)); };
    for (int i = 0; i < 6000; ++i) {
        q::V o, d;
        for (int a = 0; a < 3; ++a) {
            const int64_t lo = scene_q.lo[a], hi = scene_q.hi[a], edge = rnd(2) ? lo : hi, aim = lo + rnd(hi - lo + 1);
            switch (rnd(4)) {
            case 0: o[a] = lo + rnd(hi - lo + 1); break;
            case 1: o[a] = edge + rnd(7) - 3; break;
            case 2: o[a] = rnd(1 << 20) - (1 << 19); break;
            default: o[a] = rnd(1 << 24) - (1 << 23);
            }
            switch (rnd(5)) {
            case 0: d[a] = rnd(2 * q::ONE - 1) - q::ONE + 1; break;
            case 1: d[a] = (rnd(2) ? 1 : -1) * std::min(q::ONE - 1, (int64_t(1) << rnd(18)) + rnd(3) - 1); break;
            case 2: d[a] = (rnd(2) ? 1 : -1) * (250 + rnd(12)); break;
            default: d[a] = q::unit((aim - o[a]) >> (i % 7)); break;       // often three alike: aimed at the box
            }
        }
        if (i % 3 == 0) {       // reaches the box within a step or two of the slack beside it
            const int in = int(rnd(3)), by = (in + 1) % 3, other = (in + 2) % 3; const bool up = rnd(2);
            const int64_t gap = rnd(1 << 18) + 1, fast = 20000 + rnd(100000), t = (gap << q::U) / fast - 16;
            o[in] = scene_q.lo[in] - gap; d[in] = fast;
            d[by] = (up ? 1 : -1) * (3000 + rnd(60000));
            o[by] = (up ? scene_q.hi[by] + 32 : scene_q.lo[by] - 32) + rnd(5) - 2 - ((d[by] * t) >> q::U);
            o[other] = (scene_q.lo[other] + scene_q.hi[other]) / 2; d[other] = 0;
        }
        write_setup(o, d);
    }
    return true;
}

// --words: what the Lane in the simulated tracer said, one word per path and bounce,
// so that the two can be compared to the bit. See sim/test_pt_core.py.
static std::unordered_map<uint64_t, uint32_t> lane_words;     // {index, row, column, bounce}
static FILE* light_file = nullptr;      // --light: row, column, part and the light of each path

// --dump-rtl: what each shading block is given and what it answers, one event a line,
// for sim/test_pt_shade.py. A field that means nothing is written as x.
static FILE* shade_file[6];
enum { MISS, HIT, AIM, BOUNCE, NOISE, BLEND };       // NOISE: misses again, with noise in every table
struct Line {
    std::string s;
    Line& operator()(int64_t v) { s += std::to_string(v) + ' '; return *this; }
    Line& operator()(const q::V& v, bool care = true) { for (int64_t x : v) care ? (*this)(x) : x_(); return *this; }
    Line& x_() { s += "x "; return *this; }
    Line& opt(int64_t v, bool care) { return care ? (*this)(v) : x_(); }
    void to(int f) { static std::mutex m; std::lock_guard<std::mutex> lock(m); std::fprintf(shade_file[f], "%s\n", s.c_str()); }
};
static void dump_miss(q::V o, q::V d, int64_t invd, bool flat, bool last, q::V thr, q::V L, const q::Miss& m, int to = MISS) {
    Line()(o)(d)(invd)(flat)(last)(thr)(L)(m.live)(m.L)(m.thr, m.live)(m.f.p, m.live)
        .opt(std::llround(std::ldexp(m.f.alpha, 18)), m.live).opt(m.f.a2, m.live).to(to);
}
static void dump_hit(q::V at, q::V d, int64_t t, int64_t u, int64_t v, const q::Shading& r, const int64_t* c, q::V thr, q::V L0, const q::Surface& f, q::V L) {
    Line l; l(at)(d)(t)(u)(v);
    for (const auto& n : r.n) l(n[0])(n[1]);
    l(r.ng[0])(r.ng[1])({c[0], c[1], c[2]})(thr)(L0)(f.p)(f.n)(f.ng)(L).to(HIT);
}
static void dump_aim(const q::Surface& f, q::V d, const q::Frame& b, q::V wo, q::V o, uint32_t pixel, int k, uint32_t index) {
    const Turn t = turn_of(pixel, k, index, f.m->two);
    Line()(f.p)(f.n)(f.ng)(d)(pixel << 3 | uint32_t(k))(index)(f.m->two)(b.x)(b.y)(wo)(o)(t.seed)(t.start)(t.matte).to(AIM);
}
static void dump_bounce(uint32_t w1, uint32_t w2, const q::Surface& f, const q::Frame& b, bool matte, q::V wo, q::V thr0, bool live, q::V thr, q::V d) {
    const q::Material& m = *f.m;
    Line()(w1)(w2)(b.x)(b.y)(b.n)(f.ng)(wo)(thr0)({m.base[0], m.base[1], m.base[2]})({m.f0[0], m.f0[1], m.f0[2]})
        (f.a2)(m.two)(matte)(live)(thr, live)(d, live).to(BOUNCE);
}

static bool dump_tables(const q::Scene& s, FILE* f) {
    std::fprintf(f, "%lld %lld %lld %lld %lld %lld %lld %lld\n", (long long)s.floor_y, (long long)s.kx, (long long)(s.cx & 0xffffffff), (long long)s.kz, (long long)(s.cz & 0xffffffff),
                 (long long)s.floor.last[0], (long long)s.floor.last[1], (long long)s.floor.last[2]);
    for (int i = 0; i < q::SKY_N * q::SKY_N; ++i) {             // three nine-bit numbers and a shift
        const int64_t* c = s.sky[i / q::SKY_N][i % q::SKY_N]; int e = 0;
        while (std::max({c[0], c[1], c[2]}) >> e > 511) ++e;
        for (int k = 0; k < 3; ++k) if (c[k] >> e << e != c[k]) { std::fprintf(stderr, "sky texel %d does not fit its format\n", i); return false; }
        std::fprintf(f, "%lld%c", (long long)(int64_t(e) << 27 | (c[2] >> e) << 18 | (c[1] >> e) << 9 | c[0] >> e), i % 1024 == 1023 ? '\n' : ' ');
    }
    for (int i = 0; i <= 512; ++i) std::fprintf(f, "%lld ", (long long)s.fog[i]);
    std::fputc('\n', f);
    for (int i = 0; i < 1024; ++i) std::fprintf(f, "%lld ", (long long)((s.ripple[i] >> 14) & 0x3ffff));
    std::fputc('\n', f);
    for (int i = 0; i < 1024; ++i) std::fprintf(f, "%lld ", (long long)(std::llround(std::ldexp(s.floor_alpha[i], 18)) << 18 | s.floor_a2[i]));
    std::fputc('\n', f);
    return true;
}

// The host's tables, then events no frame would often have.
static bool dump_shade(const std::string& base) {
    const char* name[] = {"_miss.txt", "_hit.txt", "_aim.txt", "_bounce.txt", "_noise_miss.txt", "_blend.txt"};
    for (int i = 0; i < 6; ++i) if (!(shade_file[i] = std::fopen((base + name[i]).c_str(), "w"))) return false;
    const q::Scene& s = scene_q;
    if (!dump_tables(s, shade_file[MISS])) return false;
    std::fprintf(shade_file[AIM], "%lld\n", (long long)s.lift);

    uint32_t seed = 11; auto rnd = [&](int64_t n) { seed = fmix32(seed + 0x9e3779b9u); return int64_t(seed % uint64_t(n)); };
    auto dir = [&] {
        q::V v; const int small = int(rnd(4)) ? 0 : int(rnd(3)) + 1;         // now and then an axis or two near zero
        for (int a = 0; a < 3; ++a) v[a] = small && a != small - 1 ? rnd(41) - 20 : rnd(1 << 18) - (1 << 17);
        return q::normalize(v);
    };
    auto col = [&](int64_t top) { q::V v; const int64_t m = rnd(3) ? top : top >> rnd(17); for (int64_t& x : v) x = rnd(2) ? m - 1 - rnd(std::min<int64_t>(m, 9)) : rnd(m); return v; };
    {
        const int64_t history = 2000; uint8_t tone[1024];
        std::fprintf(shade_file[BLEND], "%lld\n", (long long)history);
        for (uint8_t& v : tone) { v = uint8_t(rnd(256)); std::fprintf(shade_file[BLEND], "%d ", v); }
        std::fputc('\n', shade_file[BLEND]);
        for (int i = 0; i < 6000; ++i) {
            q::V mean, got; int64_t n = rnd(3) ? rnd(8) : rnd(4096); const int64_t paths = rnd(3) ? rnd(4) : rnd(16);
            for (int a = 0; a < 3; ++a) { mean[a] = rnd(int64_t(1) << (4 + rnd(25))); got[a] = paths ? std::min(paths * BRIGHTEST, rnd(int64_t(1) << (4 + rnd(24))) * paths) : 0; }
            Line l; l(mean)(got)(n)(paths);
            q::blend(mean, n, got, paths, history);
            l(mean)(n)({tone[q::tone_cell(mean[0])], tone[q::tone_cell(mean[1])], tone[q::tone_cell(mean[2])]}).to(BLEND);
        }
    }
    q::Scene noise = s;
    for (auto& row : noise.sky) for (auto& c : row) { const int e = int(rnd(16)); for (int64_t& x : c) x = (256 + rnd(256)) << e; }
    for (int64_t& x : noise.fog) x = rnd(q::ONE);
    for (int64_t& x : noise.ripple) x = (rnd(1 << 18) - (1 << 17)) * 16384;
    for (double& x : noise.floor_alpha) x = std::ldexp(double(rnd(1 << 18)), -18);
    for (int64_t& x : noise.floor_a2) x = rnd(1 << 18);
    for (int64_t& x : noise.floor.last) x = rnd(1 << 22);
    if (!dump_tables(noise, shade_file[NOISE])) return false;
    for (int i = 0; i < 4000; ++i) {
        q::V o, d = dir(), thr = col(1 << 17), L = col(1 << 22);
        if (i % 2) {                            // the edge of the sky map: behind, and near an axis plane
            const int a = int(rnd(2));
            d[a] = rnd(1 << (i % 13)) - (1 << (i % 13)) / 2; d[1 - a] = rnd(1 << 17); d[2] = -(1 + rnd(1 << 17));
            d = q::normalize(d);
        } else if (i % 4) d[1] = -std::llabs(d[1]);
        for (int a = 0; a < 3; ++a) o[a] = rnd(1 << 22) - (1 << 21);
        o[1] = s.floor_y + 1 + rnd(int64_t(1) << (i % 23));
        const q::Setup in = q::setup(s, o, d); const bool last = i % 5 == 0;
        dump_miss(o, d, in.invd[1], in.flat[1], last, thr, L, q::miss(noise, o, d, in.invd[1], in.flat[1], last, thr, L), NOISE);
    }
    for (int i = 0; i < 3000; ++i) {
        q::V o, d = dir(), thr = col(1 << 17), L = col(1 << 24);
        if (i % 4) d[1] = -std::llabs(d[1]);
        for (int a = 0; a < 3; ++a) o[a] = rnd(1 << 22) - (1 << 21);
        o[1] = s.floor_y + 1 + rnd(int64_t(1) << (i % 20));
        const q::Setup in = q::setup(s, o, d); const bool last = i % 5 == 0;
        dump_miss(o, d, in.invd[1], in.flat[1], last, thr, L, q::miss(s, o, d, in.invd[1], in.flat[1], last, thr, L));

        q::Shading t = s.tri[size_t(rnd(int64_t(s.tri.size())))]; q::V at;
        if (i % 3 == 0) for (auto& n : t.n) for (uint16_t& x : n) x = uint16_t(rnd(1 << 11));      // normals that all but cancel
        const int64_t u = rnd(4097), v = rnd(4097 - u), dist = rnd(7 << 20);
        for (int a = 0; a < 3; ++a) at[a] = s.lo[a] + rnd(s.hi[a] - s.lo[a] + 1);
        d = dir();
        q::Surface f = q::at_triangle(s, at, d, t, dist, u, v);
        const q::V c = col(1 << 24); q::V L1 = L; q::add_light(L1, thr, c.data());
        dump_hit(at, d, dist, u, v, t, c.data(), thr, L, f, L1);

        if (i % 2) f.n = dir();
        const q::Frame b = q::basis(f.n); const q::V wo = q::to_view(b, d);
        dump_aim(f, d, b, wo, q::leave(s, f), uint32_t(rnd(1 << 20)), int(rnd(8)), uint32_t(rnd(1 << 16)));

        q::Material m{}; const q::V base = col(1 << 17), f0 = col(1 << 17);
        for (int k = 0; k < 3; ++k) { m.base[k] = base[k]; m.f0[k] = f0[k]; }
        m.two = rnd(2); f.m = &m; f.a2 = 1 + (rnd(3) ? rnd(300) : rnd((1 << 17) - 1));
        const bool matte = m.two && rnd(2); const uint32_t w1 = uint32_t(rnd(1 << 16)), w2 = uint32_t(rnd(1 << 16));
        q::V thr1 = thr, d1 = d;
        const bool live = q::bounce(f, b, matte, wo, q::normalize(q::oct_decode(w1, w2, 16)), thr1, d1);
        dump_bounce(w1, w2, f, b, matte, wo, thr, live, thr1, d1);
    }
    return true;
}

static Vec3 path_q(q::V o, q::V d, uint32_t pixel, uint32_t index, Stats& st, int& first) {
    const q::Scene& s = scene_q;
    q::V L{}, thr{1 << q::THR_W, 1 << q::THR_W, 1 << q::THR_W};
    const auto light = [&] { return Vec3{std::ldexp(double(L[0]), -q::RAD_W), std::ldexp(double(L[1]), -q::RAD_W), std::ldexp(double(L[2]), -q::RAD_W)}; };
    st.paths++;
    for (int k = 0;; ++k) {
        st.rays++;
        if (setup_file && st.rays % 97 == 0) write_setup(o, d);
        const q::Setup in = q::setup(s, o, d);
        HwHit h;
        if (in.in) {
            RayQ rq;
            for (int a = 0; a < 3; ++a) { rq.o[a] = int32_t(in.at[a]); rq.d[a] = int32_t(d[a]); st.origin_oob += std::llabs(in.at[a]) >= q::ONE; }
            h = traverse(rq, q::box_ray(in), st);
        } else st.culled++;
        if (!k) first = h.tri >= 0 ? s.tri[size_t(h.tri)].mat : d[1] < 0 ? FLOOR : SKY;

        q::Surface f;
        if (h.tri >= 0) {
            f = q::at_triangle(s, in.at, d, s.tri[size_t(h.tri)], h.t, h.u, h.v);
            const bool last = k == opt.bounces;
            const q::V L0 = L;
            q::add_light(L, thr, last ? f.m->last : f.m->emit);
            if (shade_file[0] && st.rays % 31 == 0) dump_hit(in.at, d, h.t, h.u, h.v, s.tri[size_t(h.tri)], last ? f.m->last : f.m->emit, thr, L0, f, L);
            if (last) return light();
        } else {
            const q::Miss m = q::miss(s, o, d, in.invd[1], in.flat[1], k == opt.bounces, thr, L);
            if (shade_file[0] && st.rays % 31 == 0) dump_miss(o, d, in.invd[1], in.flat[1], k == opt.bounces, thr, L, m);
            L = m.L; thr = m.thr;
            if (!m.live) return light();
            f = m.f;
        }

        // The Command, and the Lane's answer
        const Turn turn = turn_of(pixel, k, index, f.m->two);
        const bool matte = turn.matte;
        double u1, u2;
        if (opt.index_seq) scrambled_sobol2d(turn.start, turn.seed, u1, u2);
        else scrambled_sobol2d(0, hash_combine(pixel, uint32_t(k), index), u1, u2);
        st.commands++; st.matte += matte;
        const q::Frame b = q::basis(f.n);
        const q::V wo = q::to_view(b, d);
        const Vec3 view = matte ? Vec3{0, 0, 1} : Vec3{std::ldexp(double(wo[0]), -q::U), std::ldexp(double(wo[1]), -q::U), std::ldexp(double(wo[2]), -q::U)};
        double a1, a2;
        oct_project(sample_ggx_vndf(u1, u2, view, matte ? 1 - std::ldexp(1.0, -32) : f.alpha), a1, a2);
        uint32_t w1 = oct_quantize(a1, 16), w2 = oct_quantize(a2, 16);
        if (!lane_words.empty()) { const uint32_t w = lane_words.at(uint64_t(index) << 23 | pixel << 3 | uint32_t(k)); w1 = w & 0xffff; w2 = w >> 16; }
        const q::V word = q::normalize(q::oct_decode(w1, w2, 16)), d0 = d, thr0 = thr;
        const bool live = q::bounce(f, b, matte, wo, word, thr, d);
        o = q::leave(s, f);
        if (shade_file[0] && st.rays % 31 == 0) { dump_aim(f, d0, b, wo, o, pixel, k, index); dump_bounce(w1, w2, f, b, matte, wo, thr0, live, thr, d); }
        if (!live) return light();
    }
}

// --check: every ray's hardware answer against testing all the triangles.
//   brute, same integers   the traversal may not lose a real hit
//   brute, double          measures what the integer triangle test itself changes
static int self_check(int n) {
    uint64_t lost = 0, rays = 0, hits = 0, fringe = 0, holes = 0, extra = 0, other = 0, gone = 0;
    Stats st; uint32_t seed = 1;
    auto rnd = [&] { seed = fmix32(seed + 0x9e3779b9u); return seed / 4294967296.0; };
    Vec3 mid = (mesh.lo + mesh.hi) * .5; double size = length(mesh.hi - mesh.lo);
    const double one = std::ldexp(1.0, TRI_W);
    while (rays < uint64_t(n)) {
        // Half from outside, aimed inside; half leaving a surface, like a bounce.
        Vec3 o, d{rnd() * 2 - 1, rnd() * 2 - 1, rnd() * 2 - 1};
        if (rays & 1) {
            size_t k = size_t(rnd() * mesh.tris.size()); const Triangle& t = mesh.tris[k];
            double u = rnd(), v = rnd(); if (u + v > 1) { u = 1 - u; v = 1 - v; }
            Vec3 g = normalize(cross(t.v1 - t.v0, t.v2 - t.v0));
            d = normalize(d); if (dot(d, g) < 0) g = -g;
            o = t.v0 + (t.v1 - t.v0) * u + (t.v2 - t.v0) * v + g * 1.2e-3;
        } else {
            o = mid + normalize(d) * size;
            Vec3 a{mesh.lo.x + rnd() * (mesh.hi.x - mesh.lo.x), mesh.lo.y + rnd() * (mesh.hi.y - mesh.lo.y), mesh.lo.z + rnd() * (mesh.hi.z - mesh.lo.z)};
            d = normalize(a - o);
        }
        q::V oq, dq;
        for (int a = 0; a < 3; ++a) {      // and back, so that double tests the very same ray
            oq[a] = grid(o[a], a); o[a] = qs.origin[a] + double(oq[a]) / (one * qs.scale);
            dq[a] = q::unit(q::fix(d[a], q::U)); d[a] = double(dq[a]) / one;
        }
        Ray r{o, d, {}}; r.prepare();
        const q::Setup in = q::setup(scene_q, oq, dq); rays++;
        Hit h = intersect_brute(mesh, r);
        if (!in.in) { gone += h.valid(); continue; }
        RayQ q; TriWidths w; int64_t best = (int64_t(8) << T_FRAC) - 1, first = best;
        for (int a = 0; a < 3; ++a) { q.o[a] = int32_t(in.at[a]); q.d[a] = int32_t(dq[a]); }
        const HwHit s = traverse(q, q::box_ray(in), st);
        for (const TriQ& t : triq) { TriHit h = tri_q(q, t, best, w); if (h.hit) best = h.t; }
        bool bhit = best != first;
        // Distances from the clipped origin; it lies on the ray to within the grid.
        const double cell = std::ldexp(1.0, T_FRAC) * qs.scale, ht = h.valid() ? h.t - dot(Vec3{qs.origin.x + double(in.at[0]) / (one * qs.scale), qs.origin.y + double(in.at[1]) / (one * qs.scale), qs.origin.z + double(in.at[2]) / (one * qs.scale)} - o, d) / dot(d, d) : INF;
        const double bt = double(best) / cell, st_ = double(s.t) / cell;
        // The edge tolerance can accept a point a hair outside the triangle, and so
        // outside its box; the tree rightly never gets there. It only counts as lost
        // if the exact test hits at that distance too, and the tree's own answer is not
        // the closer of the two to it.
        if (bhit != (s.tri >= 0) || (bhit && std::fabs(st_ - bt) > 1e-12)) {
            bool nearer = s.tri >= 0 && h.valid() && std::fabs(st_ - ht) <= std::fabs(bt - ht);
            if (bhit && h.valid() && std::fabs(bt - ht) < .001 && !nearer) lost++; else fringe++;
        }
        hits += h.valid();
        if (h.valid() && s.tri < 0) holes++;
        else if (!h.valid() && s.tri >= 0) extra++;
        else if (h.valid() && std::fabs(st_ - ht) > .001) other++;
    }
    std::printf("check: %llu rays, %llu hits. Hits the traversal lost: %llu (and %llu fringe hits it skipped)\n"
                "  against double: %llu missed, %llu extra, %llu more than 1 mm away\n",
                (unsigned long long)rays, (unsigned long long)hits, (unsigned long long)lost, (unsigned long long)fringe,
                (unsigned long long)holes, (unsigned long long)extra, (unsigned long long)other);
    std::printf("  the scene-box clip dropped %llu rays that double says hit\n", (unsigned long long)gone);
    return lost != 0;
}

// ---------------------------------------------------------------------------
// Frames
// ---------------------------------------------------------------------------

static double display(double x) {
    x *= 1.3;
    x = x * (2.51 * x + .03) / (x * (2.43 * x + .59) + .14);
    return std::pow(std::min(1.0, std::max(0.0, x)), 1 / 2.2);
}

static void write_image(const std::string& name, const std::vector<Vec3>& sum, const std::vector<int>& n) {
    std::vector<Vec3> im(sum.size());
    for (size_t i = 0; i < sum.size(); ++i) im[i] = sum[i] * (1.0 / std::max(1, n[i]));
    if (opt.raw) {
        FILE* f = std::fopen((name + ".f32").c_str(), "wb");
        for (Vec3 p : im) { float v[3] = {float(p.x), float(p.y), float(p.z)}; std::fwrite(v, 4, 3, f); }
        std::fclose(f);
    }
    FILE* f = std::fopen((name + ".ppm").c_str(), "wb");
    std::fprintf(f, "P6\n%d %d\n255\n", opt.width, opt.height);
    for (Vec3 p : im) for (int a = 0; a < 3; ++a) std::fputc(int(255 * display(p[a]) + .5), f);
    std::fclose(f);
}

// Where the next frame's paths go. `n` is what each pixel has had; the result adds
// up to one path per pixel over the image, whichever rule chose it.
//   even    one each
//   noise   a tile's share of all paths so far follows the spread of its samples,
//           as displayed. Two sums per 8 x 8 tile, which hardware can keep.
//   hero    everything to the pixels that show the model: a perfect mask of the
//           subject, so the most that "look here" advice could give
//   weights in proportion to a weight per part of the scene, from --weights
//   both    weights times the noise
constexpr int TILE = 8;
struct TileSum { double n = 0, x = 0, xx = 0; };

// What a pixel shows first: a material index, or one of these. The weights are
// indexed by it plus 2.
static std::vector<double> part_weight;

static bool load_weights(const std::string& path) {
    part_weight.assign(mats.size() + 2, 1);
    if (path.empty()) return true;
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    char line[256], key[64]; double w; bool ok = true;
    while (ok && std::fgets(line, sizeof line, f)) {
        if (line[std::strspn(line, " \t\r\n")] == 0 || line[0] == '#') continue;
        ok = std::sscanf(line, "%63s %lf", key, &w) == 2 && w > 0;   // zero would starve a pixel
        std::string k = key; char* end = key;
        if (!ok) break;
        if (k == "*") part_weight.assign(part_weight.size(), w);
        else if (k == "floor") part_weight[FLOOR + 2] = w;
        else if (k == "sky") part_weight[SKY + 2] = w;
        else { long i = std::strtol(key, &end, 10); ok = !*end && i >= 0 && i < long(mats.size()); if (ok) part_weight[size_t(i + 2)] = w; }
    }
    std::fclose(f);
    return ok;
}

static std::vector<int> allocate(const std::vector<int>& n, const std::vector<TileSum>& tile, const std::vector<int>& part) {
    const size_t px = n.size();
    std::vector<int> add(px, 1);
    if (opt.allocate == "even") return add;
    std::vector<double> want(px);
    double total = 0, had = 0;
    for (int v : n) had += v;
    const int across = (opt.width + TILE - 1) / TILE;
    for (size_t i = 0; i < px; ++i) {
        const double weight = part_weight[size_t(part[i] + 2)];
        if (opt.allocate == "hero") want[i] = part[i] >= 0;
        else if (opt.allocate == "weights") want[i] = weight;
        else {
            const TileSum& t = tile[(i / opt.width / TILE) * across + i % opt.width / TILE];
            double m = t.x / t.n;
            want[i] = std::sqrt(std::max(0.0, t.xx / t.n - m * m)) + .002;   // never quite nothing
            if (opt.allocate == "both") want[i] *= weight;
        }
        total += want[i];
    }
    if (opt.allocate != "hero") {   // aim at the ideal split of everything so far
        double again = 0;
        for (size_t i = 0; i < px; ++i) { want[i] = std::max(0.0, want[i] / total * (had + px) - n[i]); again += want[i]; }
        total = again;
    }
    // Whole paths, carrying the remainder along so the total comes out exact.
    double carry = 0;
    for (size_t i = 0; i < px; ++i) { carry += want[i] / total * px; add[i] = int(carry + 1e-6); carry -= add[i]; }
    return add;
}

// ---------------------------------------------------------------------------
// --budget MS: the live rule, integers throughout, as hdl/pt_frame.sv runs it. A frame
// gets time, not a number of paths, because a path into the sky costs almost nothing.
//
// Pixels are taken 16 in a row at a time, from all over the picture, so that sky and
// robot are always in the hardware together. Each adds the weight of the part it last
// showed (8 bits, 4 of them fraction) to one accumulator and gets a path every time that
// passes the limit; the limit moves once a frame, by how far the last frame was from its
// budget. No totals, and no division per pixel. A pixel may go without a path and keep
// its colour.
//
// A pixel keeps the mean of its light and how many paths that stands for, never more
// than --history at the start of a frame. So a still picture settles and a turning one
// follows, by the same sum.
// ---------------------------------------------------------------------------
constexpr int MAX_PATHS = 15, CHUNK = 16;

struct Pixel { uint32_t seen = 0; int64_t n = 0; int part = 0; q::V mean{}; };
struct Order {      // of the pixels in a window
    int left, top, across, down, stride;
    Order() {
        const bool all = !opt.window[2];
        left = all ? 0 : opt.window[0]; top = all ? 0 : opt.window[1];
        across = (all ? opt.width : opt.window[2]) / CHUNK; down = all ? opt.height : opt.window[3];
        for (stride = int(chunks() * .618) + 1; std::gcd(stride, chunks()) != 1; ++stride) {}
    }
    int chunks() const { return across * down; }
    int size() const { return chunks() * CHUNK; }
    void at(int v, int& i, int& j) const { const int c = int(int64_t(v / CHUNK) * stride % chunks()); i = left + c % across * CHUNK + v % CHUNK; j = top + c / across; }
};

struct Camera {
    Vec3 eye, w, r, u; double zoom;
    explicit Camera(double yaw) {
        const double rad = 3.14159265358979 / 180;
        Vec3 at = (mesh.lo + mesh.hi) * .5 + Vec3{0, -.10, 0};
        Vec3 dir{std::sin(yaw * rad) * std::cos(opt.pitch * rad), std::sin(opt.pitch * rad), std::cos(yaw * rad) * std::cos(opt.pitch * rad)};
        eye = at + dir * opt.dist; w = -dir; r = normalize(cross(w, {0, 1, 0})); u = cross(r, w);
        zoom = 2 * std::tan(opt.fov * rad / 2) / opt.height;
    }
    // The jitter follows the pixel's own count: the R2 sequence.
    Vec3 ray(int i, int j, uint32_t index) const {
        double jx = std::fmod(.5 + .7548776662466927 * index, 1), jy = std::fmod(.5 + .5698402909980532 * index, 1);
        return normalize(w + r * ((i + jx - opt.width * .5) * zoom) + u * ((opt.height * .5 - j - jy) * zoom));
    }
    // What the hardware is told: w, then a pixel's step along r and u.
    std::array<int64_t, 9> steps() const {
        std::array<int64_t, 9> v;
        for (int a = 0; a < 3; ++a) { v[size_t(a)] = q::fix(w[a], 22); v[size_t(3 + a)] = q::fix(r[a] * zoom, 26); v[size_t(6 + a)] = q::fix(u[a] * zoom, 26); }
        return v;
    }
    // The same in integers. Pixel coordinates carry 8 fractional bits, and one pixel's
    // step across the picture 26 of 18 bits, so each term is one multiply.
    q::V ray_q(int i, int j, uint32_t index) const {
        const int64_t jx = (0x80000000u + 0xc13fa9a9u * index) >> 24, jy = (0x80000000u + 0x91e10da6u * index) >> 24;
        const int64_t x = (int64_t(2 * i - opt.width) << 7) + jx, y = (int64_t(opt.height - 2 * j) << 7) - jy;
        q::V d;
        for (int a = 0; a < 3; ++a) d[a] = q::fix(w[a], 22) + q::rsh(q::mul(q::fix(r[a] * zoom, 26), x) + q::mul(q::fix(u[a] * zoom, 26), y), 12);
        return q::normalize(d);
    }
    Vec3 shoot(int i, int j, uint32_t index, Stats& st, int& first) const {
        const uint32_t pixel = uint32_t(j << 10 | i);
        if (!opt.hw) return path(eye, ray(i, j, index), pixel, index, st, first);
        const Vec3 c = path_q({grid(eye.x, 0), grid(eye.y, 1), grid(eye.z, 2)}, ray_q(i, j, index), pixel, index, st, first);
        if (light_file) {
            static std::mutex m; std::lock_guard<std::mutex> lock(m);
            std::fprintf(light_file, "%d %d %d %.0f %.0f %.0f\n", j, i, first, std::ldexp(c.x, q::RAD_W), std::ldexp(c.y, q::RAD_W), std::ldexp(c.z, q::RAD_W));
        }
        return c;
    }
};

// Everything else the host writes: the settings by name, the materials, the triangles'
// shading words in the order of the triangle memory. And some camera rays.
static bool dump_core(const std::string& base) {
    const Camera cam(opt.yaw); const q::Scene& s = scene_q;
    FILE* f = std::fopen((base + "_core.txt").c_str(), "w");
    if (!f) return false;
    auto put = [&](const char* name, const int64_t* v, int n) { std::fprintf(f, "%s", name); for (int i = 0; i < n; ++i) std::fprintf(f, " %lld", (long long)v[i]); std::fputc('\n', f); };
    int64_t eye[3], w[3], r[3], u[3];
    for (int a = 0; a < 3; ++a) { eye[a] = grid(a == 0 ? cam.eye.x : a == 1 ? cam.eye.y : cam.eye.z, a); w[a] = q::fix(cam.w[a], 22); r[a] = q::fix(cam.r[a] * cam.zoom, 26); u[a] = q::fix(cam.u[a] * cam.zoom, 26); }
    for (int a = 0; a < 3; ++a) if (std::max(std::llabs(r[a]), std::llabs(u[a])) >= q::ONE) { std::fprintf(stderr, "a pixel's step does not fit 18 bits: the picture has too few rows\n"); return false; }
    const int64_t size[] = {opt.width, opt.height}, rest[] = {opt.bounces, s.lift};
    put("box_lo", s.lo, 3); put("box_hi", s.hi, 3); put("eye", eye, 3); put("cam_w", w, 3); put("cam_r", r, 3); put("cam_u", u, 3); put("size", size, 2); put("bounces_lift", rest, 2);
    auto material = [&](const q::Material& m) {
        std::fprintf(f, "material");
        for (const int64_t* v : {m.emit, m.last, m.base, m.f0}) std::fprintf(f, " %lld %lld %lld", (long long)v[0], (long long)v[1], (long long)v[2]);
        std::fprintf(f, " %lld %lld %d\n", (long long)m.a2, (long long)std::llround(std::min(std::ldexp(m.alpha, 32), 4294967295.)), m.two);
    };
    for (const auto& m : s.mat) material(m);
    material(s.floor);
    for (uint32_t p : bvh.prim_index) {
        const q::Shading& t = s.tri[p];
        std::fprintf(f, "triangle %d %d %d %d %d %d %d %d %d\n", t.n[0][0], t.n[0][1], t.n[1][0], t.n[1][1], t.n[2][0], t.n[2][1], t.ng[0], t.ng[1], t.mat);
    }
    std::fclose(f);
    if (!(f = std::fopen((base + "_camera.txt").c_str(), "w"))) return false;
    std::fprintf(f, "%d %d", opt.width, opt.height);
    for (const int64_t* v : {w, r, u}) for (int a = 0; a < 3; ++a) std::fprintf(f, " %lld", (long long)v[a]);
    std::fputc('\n', f);
    uint32_t seed = 5; auto rnd = [&](uint32_t n) { seed = fmix32(seed + 0x9e3779b9u); return seed % n; };
    for (int n = 0; n < 4000; ++n) {
        const int i = n & 1 ? int(rnd(uint32_t(opt.width))) : (n >> 1 & 1) * (opt.width - 1), j = n & 1 ? int(rnd(uint32_t(opt.height))) : (n >> 2 & 1) * (opt.height - 1); const uint32_t index = rnd(1 << 16);
        const q::V d = cam.ray_q(i, j, index);
        std::fprintf(f, "%d %d %u %lld %lld %lld\n", i, j, index, (long long)d[0], (long long)d[1], (long long)d[2]);
    }
    std::fclose(f);
    return true;
}

static double paper_ms(const Stats& s) {
    double glossy = double(s.commands - s.matte) * 17;
    return std::max(glossy, double(std::max(s.steps, s.tris))) * 6e-6;
}

// --tape, for follow.py: every live frame's light, as far as the tone table can tell it apart, and what a PC with the same triangles
// can know of it: the camera and, through each pixel's middle, how far away what is.
static void tape(FILE* f, const Camera& cam, const std::vector<float>& light, const std::vector<uint8_t>& paths) {
    const size_t px = size_t(opt.width) * opt.height; std::vector<float> far(px); std::vector<int> part(px);
    std::atomic<int> row{0}; std::vector<std::thread> pool;
    for (unsigned n = std::max(1u, std::thread::hardware_concurrency()); n--;) pool.emplace_back([&] {
        Stats st;
        for (int j; (j = row++) < opt.height;) for (int i = 0; i < opt.width; ++i) {
            const Vec3 d = cam.ray(i, j, 0); const Surface s = trace(cam.eye, d, st);
            double tf = d.y < -1e-6 ? (floor_y - cam.eye.y) / d.y : INF; if (tf <= 0) tf = INF;
            const size_t p = size_t(j) * opt.width + i;
            part[p] = tf < s.t ? FLOOR : s.tri < 0 ? SKY : int(corner[size_t(s.tri)].mat);
            far[p] = part[p] == SKY ? 1e6f : float(std::min(tf, double(s.t)));
        }
    });
    for (auto& t : pool) t.join();
    for (Vec3 v : {cam.eye, cam.w, cam.r * cam.zoom, cam.u * cam.zoom}) { const double c[3] = {v.x, v.y, v.z}; std::fwrite(c, 8, 3, f); }
    std::fwrite(light.data(), 4, 3 * px, f); std::fwrite(paths.data(), 1, px, f);
    std::fwrite(far.data(), 4, px, f); std::fwrite(part.data(), 4, px, f);
}

static Stats live(double yaw, uint32_t first, int frames, const std::string& name) {
    const Order order; const int px = order.size();
    const bool moves = opt.move != 0;
    auto slot = [](int part) { return part == FLOOR ? 63 : part == SKY ? 62 : part; };
    std::vector<uint32_t> weight(64, 16);
    if (opt.allocate == "weights") for (size_t p = 0; p < part_weight.size(); ++p) weight[size_t(slot(int(p) - 2))] = uint32_t(std::min(255., std::max(1., part_weight[p] * 16 + .5)));
    const int64_t turning = opt.history >= 0 ? opt.history : !moves ? 4080 : std::abs(opt.move) < .5 ? 7 : 3;
    uint8_t tone[1024];
    for (int c = 0; c < 1024; ++c) tone[c] = uint8_t(255 * display(std::ldexp(q::tone_middle(c), -q::MEAN_W)) + .5);

    FILE* log = nullptr;
    if (!opt.dump.empty()) {
        if (!(log = std::fopen((opt.dump + "_live.txt").c_str(), "w"))) { std::perror(opt.dump.c_str()); std::exit(1); }
        std::fprintf(log, "tone"); for (int v : tone) std::fprintf(log, " %d", v);
        std::fprintf(log, "\nweight"); for (uint32_t v : weight) std::fprintf(log, " %u", v);
        const Vec3 at = (mesh.lo + mesh.hi) * .5 + Vec3{0, -.10, 0};
        std::fprintf(log, "\nview %.17g %.17g %.17g %.17g %.17g %.17g %.17g", at.x, at.y, at.z, qs.origin[0], qs.origin[1], qs.origin[2], double(qs.scale));
        std::fprintf(log, "\norder %d %d %d %d %d %d\n", order.left, order.top, order.across, order.down, order.stride / order.across, order.stride % order.across);
    }
    FILE* reel = opt.tape ? std::fopen((name + ".tape").c_str(), "wb") : nullptr;
    if (opt.tape && (!reel || px != opt.width * opt.height)) { std::fprintf(stderr, "no tape: whole pictures only, somewhere writable\n"); std::exit(1); }
    std::vector<Pixel> pixel(static_cast<size_t>(px)); std::vector<int> add(size_t(px), 1);
    for (Pixel& p : pixel) p.seen = first & 0xffff;
    Stats total; double threshold = 0, slowest = 0, spent = 0;
    for (int frame = 0; frame < frames; ++frame) {
        const int ahead = std::max(0, frames - 1 - opt.stop - frame);
        const Camera cam(yaw - ahead * opt.move);      // ends at yaw
        if (frame == 1) { for (const Pixel& p : pixel) threshold += weight[size_t(slot(p.part))] << 4; threshold /= px; }
        const int64_t history = opt.stop && frame >= frames - opt.stop ? 4080 : turning;
        uint32_t limit = uint32_t(std::min(65535., std::max(1., threshold)));
        if (size_t(frame) < opt.limits.size()) limit = opt.limits[size_t(frame)];
        // Not the same pixels first in every frame
        const uint32_t start = frame ? uint32_t(uint64_t(uint32_t(frame) * 2654435769u) * limit >> 32) : 0;
        if (log) {
            std::fprintf(log, "frame %d %lld %u %u", !frame, (long long)history, limit, start);
            for (int a = 0; a < 3; ++a) std::fprintf(log, " %lld", (long long)grid(a == 0 ? cam.eye.x : a == 1 ? cam.eye.y : cam.eye.z, a));
            for (int64_t v : cam.steps()) std::fprintf(log, " %lld", (long long)v);
            std::fputc('\n', log);
        }
        if (frame) {
            uint32_t acc = start;
            for (int v = 0; v < px; ++v) {
                acc += weight[size_t(slot(pixel[size_t(v)].part))] << 4; add[size_t(v)] = 0;
                while (acc >= limit) { acc -= limit; if (add[size_t(v)] < MAX_PATHS) add[size_t(v)]++; }
            }
        }
        std::atomic<int> next{0};
        std::vector<Stats> st(std::max(1u, std::thread::hardware_concurrency()));
        std::vector<std::thread> pool;
        for (Stats& s : st) pool.emplace_back([&] {
            for (int c; (c = next++) < order.chunks();) for (int v = c * CHUNK; v < (c + 1) * CHUNK; ++v) {
                Pixel& p = pixel[size_t(v)]; int i, j; order.at(v, i, j);
                q::V got{}; int first_part = 64;                  // of several, the lowest: they come back in any order
                for (int k = 0; k < add[size_t(v)]; ++k) {
                    int met; const Vec3 l = cam.shoot(i, j, p.seen, s, met);
                    if (slot(met) < first_part) { first_part = slot(met); p.part = met; }
                    p.seen = (p.seen + 1) & 0xffff;
                    for (int a = 0; a < 3; ++a) got[a] += std::min(BRIGHTEST, q::fix(l[a], q::RAD_W));
                }
                q::blend(p.mean, p.n, got, add[size_t(v)], history);
            }
        });
        for (auto& t : pool) t.join();
        Stats f; for (Stats& s : st) f.add(s);
        const double ms = paper_ms(f);
        if (frame) threshold *= std::min(2., std::max(.5, ms / opt.budget));
        if (frame > 3) slowest = std::max(slowest, ms);
        spent += ms; total.add(f);
        if (reel) {
            std::vector<float> light(size_t(px) * 3); std::vector<uint8_t> paths(static_cast<size_t>(px));
            for (int v = 0; v < px; ++v) {
                int i, j; order.at(v, i, j); const size_t p = size_t(j) * opt.width + i; paths[p] = uint8_t(add[size_t(v)]);
                for (size_t a = 0; a < 3; ++a) light[3 * p + a] = float(std::ldexp(q::tone_middle(q::tone_cell(pixel[size_t(v)].mean[a])), -q::MEAN_W));
            }
            tape(reel, cam, light, paths);
        }
        if (log) {
            FILE* o = std::fopen((opt.dump + "_state_" + std::to_string(frame) + ".txt").c_str(), "w");
            for (const Pixel& p : pixel) {
                std::fprintf(o, "%u %lld %d", p.seen, (long long)p.n, slot(p.part));
                for (int64_t m : p.mean) std::fprintf(o, " %lld", (long long)m);
                for (int64_t m : p.mean) std::fprintf(o, " %d", tone[q::tone_cell(m)]);
                std::fputc('\n', o);
            }
            std::fclose(o);
        }
    }
    if (log) std::fclose(log);
    if (reel) std::fclose(reel);
    std::vector<float> light(size_t(opt.width) * opt.height * 3); std::vector<uint8_t> rgb(light.size()); std::vector<int> part(size_t(opt.width) * opt.height, SKY);
    for (int v = 0; v < px; ++v) {
        int i, j; order.at(v, i, j); const size_t p = size_t(j) * opt.width + i; part[p] = pixel[size_t(v)].part;
        for (size_t a = 0; a < 3; ++a) { const int64_t m = pixel[size_t(v)].mean[a]; light[3 * p + a] = float(std::ldexp(double(m), -q::MEAN_W)); rgb[3 * p + a] = tone[q::tone_cell(m)]; }
    }
    auto save = [&](const char* end, const std::string& head, const void* data, size_t bytes) { FILE* f = std::fopen((name + end).c_str(), "wb"); std::fwrite(head.data(), 1, head.size(), f); std::fwrite(data, 1, bytes, f); std::fclose(f); };
    save(".ppm", "P6\n" + std::to_string(opt.width) + " " + std::to_string(opt.height) + "\n255\n", rgb.data(), rgb.size());
    if (opt.raw) { save(".f32", "", light.data(), light.size() * 4); save(".part", "", part.data(), part.size() * 4); }
    std::printf("live: budget %.1f ms, mean %.2f, slowest after four frames %.2f; %.2f paths a pixel\n", opt.budget, spent / frames, slowest, double(total.paths) / frames / double(px));
    return total;
}

static Stats render(double yaw, uint32_t first, const std::vector<int>& counts, const std::function<std::string(int)>& name) {
    const Camera cam(yaw);
    const size_t px = size_t(opt.width) * opt.height;
    std::vector<Vec3> sum(px);
    std::vector<int> had(px, 0);
    std::vector<int> part(px, SKY);
    std::vector<TileSum> tile(size_t((opt.width + TILE - 1) / TILE) * ((opt.height + TILE - 1) / TILE));
    Stats total;
    for (int frame = 0; frame < counts.back(); ++frame) {
        std::vector<int> add = frame ? allocate(had, tile, part) : std::vector<int>(px, 1);
        std::atomic<int> row{0};      // a row of tiles, so no two threads share one
        std::vector<Stats> st(std::max(1u, std::thread::hardware_concurrency()));
        std::vector<std::thread> pool;
        for (Stats& s : st) pool.emplace_back([&] {
            for (int tj; (tj = row++) * TILE < opt.height;)
            for (int j = tj * TILE; j < std::min(opt.height, (tj + 1) * TILE); ++j) for (int i = 0; i < opt.width; ++i) {
                size_t p = size_t(j) * opt.width + i;
                TileSum& t = tile[size_t(tj) * ((opt.width + TILE - 1) / TILE) + i / TILE];
                if (opt.window[2] && (i < opt.window[0] || j < opt.window[1] || i >= opt.window[0] + opt.window[2] || j >= opt.window[1] + opt.window[3])) continue;
                for (int q = 0; q < add[p]; ++q) {
                    uint32_t index = first + uint32_t(had[p]++);
                    int met; Vec3 c = cam.shoot(i, j, index, s, met);
                    if (!frame) part[p] = met;
                    c = {std::min(c.x, 12.), std::min(c.y, 12.), std::min(c.z, 12.)};
                    sum[p] = sum[p] + c;
                    double x = display((c.x + 2 * c.y + c.z) / 4);
                    t.n += 1; t.x += x; t.xx += x * x;
                }
            }
        });
        for (auto& t : pool) t.join();
        for (Stats& s : st) total.add(s);
        if (std::find(counts.begin(), counts.end(), frame + 1) != counts.end()) write_image(name(frame + 1), sum, had);
    }
    if (opt.raw) {
        FILE* f = std::fopen((name(counts.back()) + ".part").c_str(), "wb");
        std::fwrite(part.data(), 4, px, f); std::fclose(f);
    }
    return total;
}

static int bits(int64_t m) { int b = 1; while (m) { ++b; m >>= 1; } return b; }   // with sign

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&] { if (++i >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); } return std::string(argv[i]); };
        if (a == "--scene") opt.scene = next();
        else if (a == "--out") opt.out = next();
        else if (a == "--width") opt.width = std::stoi(next());
        else if (a == "--height") opt.height = std::stoi(next());
        else if (a == "--bounces") opt.bounces = std::stoi(next());
        else if (a == "--frames") opt.frames = std::stoi(next());
        else if (a == "--first") opt.first_index = std::stoi(next());
        else if (a == "--yaw") opt.yaw = std::stod(next());
        else if (a == "--yaw-step") opt.yaw_step = std::stod(next());
        else if (a == "--pitch") opt.pitch = std::stod(next());
        else if (a == "--dist") opt.dist = std::stod(next());
        else if (a == "--arith") opt.hw = next() == "hw";
        else if (a == "--sequence") opt.index_seq = next() == "index";
        else if (a == "--check") opt.check = std::stoi(next());
        else if (a == "--allocate") opt.allocate = next();
        else if (a == "--budget") opt.budget = std::stod(next());
        else if (a == "--move") opt.move = std::stod(next());
        else if (a == "--stop") opt.stop = std::stoi(next());
        else if (a == "--history") opt.history = std::stoi(next());
        else if (a == "--limits") { std::stringstream in(next()); std::string v; while (std::getline(in, v, ',')) opt.limits.push_back(uint32_t(std::stoul(v))); }
        else if (a == "--weights") opt.weights = next();
        else if (a == "--window") { for (int& v : opt.window) v = std::stoi(next()); }      // column, row, width, height
        else if (a == "--dump-rtl") opt.dump = next();
        else if (a == "--words") {
            const std::string name = next(); std::ifstream in(name); uint64_t key; uint32_t word;
            while (in >> key >> word) lane_words[key] = word;
            if (lane_words.empty()) { std::fprintf(stderr, "no words in %s\n", name.c_str()); return 1; }
        } else if (a == "--light") {
            if (!(light_file = std::fopen(next().c_str(), "w"))) return 1;
        }
        else if (a == "--vectors") opt.vectors = next();
        else if (a == "--raw") opt.raw = true;
        else if (a == "--tape") opt.tape = true;
        else if (a == "--spp") {
            opt.spp.clear(); std::string s = next();
            for (size_t p = 0; p < s.size();) { size_t c = s.find(',', p); if (c == std::string::npos) c = s.size(); opt.spp.push_back(std::stoi(s.substr(p, c - p))); p = c + 1; }
        } else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
    }
    if (!load(opt.scene)) { std::fprintf(stderr, "cannot read scene '%s' (see pt/scene.py)\n", opt.scene.c_str()); return 1; }
    if (!load_weights(opt.weights)) { std::fprintf(stderr, "cannot use weights '%s'\n", opt.weights.c_str()); return 1; }
    const char* rules[] = {"even", "noise", "hero", "weights", "both"};
    if (std::find(std::begin(rules), std::end(rules), opt.allocate) == std::end(rules)) { std::fprintf(stderr, "unknown --allocate %s\n", opt.allocate.c_str()); return 2; }
    prepare(); bake_sky();
    if (opt.hw) prepare_q();
    size_t pairs = 0, big = 0;
    for (const Node& n : bvh.nodes) { if (!n.is_leaf()) pairs++; big = std::max<size_t>(big, n.count); }
    std::printf("%s: %zu triangles, %zu node pairs, depth %u, largest leaf %zu\n", opt.hw ? "hw" : "ref", mesh.tris.size(), pairs, bvh.stats.max_depth, big);

    if (!opt.vectors.empty() && !(vec_file = std::fopen(opt.vectors.c_str(), "w"))) { std::perror(opt.vectors.c_str()); return 1; }
    if (!opt.dump.empty()) {
        if (!opt.hw || pairs > 2048 || mesh.tris.size() > 8192 || big > 4 || bvh.stats.max_depth > 16) { std::fprintf(stderr, "the scene does not fit the RTL's memories\n"); return 1; }
        if (!dump_scene(opt.dump) || !dump_setup(opt.dump + "_setup.txt") || !dump_shade(opt.dump) || !dump_core(opt.dump)) { std::perror(opt.dump.c_str()); return 1; }
    }
    if (opt.check) { int bad = self_check(opt.check); if (vec_file) std::fclose(vec_file); return bad; }

    auto t0 = std::chrono::steady_clock::now();
    Stats s; int n = 0;
    if (opt.budget > 0 && opt.allocate != "even" && opt.allocate != "weights") { std::fprintf(stderr, "the live rule knows even and weights\n"); return 1; }
    if (opt.budget > 0 && (opt.window[2] ? opt.window[2] : opt.width) % CHUNK) { std::fprintf(stderr, "a live picture is a multiple of 16 wide\n"); return 1; }
    if (opt.budget > 0) { s = live(opt.yaw, uint32_t(opt.first_index), opt.spp.back(), opt.out); n = opt.spp.back(); }
    else for (int f = 0; f < opt.frames; ++f) {
        s.add(render(opt.yaw + f * opt.yaw_step, uint32_t(opt.first_index + f), opt.spp, [&](int c) {
            char b[64];
            if (opt.frames > 1) std::snprintf(b, sizeof b, "_%04d", f); else std::snprintf(b, sizeof b, "_%d", c);
            return opt.out + b;
        }));
        n += opt.spp.back();
    }
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double fr = n;   // one path per pixel is one hardware frame
    std::printf("per frame (1 path/pixel): %.0f rays, %.0f culled at the root, %.0f Commands (%.0f matte)\n", s.rays / fr, s.culled / fr, s.commands / fr, s.matte / fr);
    std::printf("per traversed ray: %.1f box steps, %.1f triangle tests; deepest stack %d\n",
                double(s.steps) / (s.rays - s.culled), double(s.tris) / (s.rays - s.culled), s.stack);
    // One step or test a clock; 17 clocks a glossy Command, and matte ones ride along.
    double khz = 1e6 / 6, box = s.steps / fr / khz, tri = s.tris / fr / khz, cmd = (s.commands - s.matte) / fr * 17 / khz;
    std::printf("floor on frame time at 166.667 MHz: box %.1f ms, triangles %.1f ms, Commands %.1f ms\n", box, tri, cmd);
    if (opt.hw) std::printf("operand bits: s %d, e %d, d %d, p/q %d, sums %d; origins out of range %llu\n", bits(s.w.s), bits(s.w.e), bits(s.w.d), bits(s.w.pq), bits(s.w.acc), (unsigned long long)s.origin_oob);
    if (ray_file) { std::fclose(ray_file); std::fclose(setup_file); for (FILE* f : shade_file) std::fclose(f); }
    std::printf("%.1f s on this CPU\n", sec);
}

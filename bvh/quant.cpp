// Choose the slab test's fixed-point widths by measurement.
//
// docs/BVH_SCOPING.md S2 costs a traversal unit at ~38 DSP / ~6,200 LUT from
// arithmetic rather than measurement, and flags its own LUT column as a guess.
// docs/BVH_CACHE_STUDY.md's every frame-rate verdict turns on how many of those
// units fit. Before any of that can be replaced with a synthesis number, the
// RTL needs widths -- and a width picked by assumption would put the whole
// chain straight back onto an estimate.
//
// So this tool traverses real scenes twice per ray: once with the double
// reference in bvh/bvh.hpp, once with the integer model in bvh/quant.hpp, and
// reports what the quantization costs. Two things come out of it, and the
// second is easy to overlook:
//
//   1. THE FALSE-MISS RATE. A slab test may return a false hit for free -- it
//      wastes a visit. A false miss deletes geometry from the image. This is
//      the number that decides whether a width is usable at all.
//
//   2. NODES-PER-RAY INFLATION. Every conservative rule in quant.hpp widens
//      boxes or widens [t0, t1], and the price is extra visits. Since the
//      cache study's throughput model is cycles/ray = interior_visits +
//      tri_tests, a width that inflates visits by 10% derates Mray/s by 10%
//      and moves the unit count the whole scoping document turns on. It is a
//      first-class result here, not a side check.
//
// Subsampling rays with --stride is legitimate here in a way it was NOT in the
// cache study: each ray's correctness and visit count are independent of which
// other rays are in flight, whereas a hit rate depends entirely on how accesses
// interleave. That difference is why the cache study had to replay 105 M
// accesses and this one does not.
//
//   bvh/quant --scene bvh/assets/sponza.obj --name sponza --camera interior
//   bvh/quant --scene ... --emit-vectors bvh/out/slab_vectors.txt
//
// Output is one `QUANT <key> <value>` line per quantity, for
// sim/bvh_quant_study.py to parse. This file never decides what a number means.

#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "bvh.hpp"
#include "obj.hpp"
#include "quant.hpp"
#include "rays.hpp"
#include "vec.hpp"

// Copied from trace.cpp: contiguous chunks, merged in order, so results do not
// depend on thread scheduling.
template <typename F>
inline void parallel_chunks(size_t n, unsigned nthreads, F&& body) {
    if (nthreads < 1) nthreads = 1;
    std::vector<std::thread> pool;
    size_t chunk = (n + nthreads - 1) / nthreads;
    for (unsigned t = 0; t < nthreads; ++t) {
        size_t b = t * chunk, e = std::min(n, b + chunk);
        if (b >= e) break;
        pool.emplace_back([&body, b, e, t] { body(b, e, t); });
    }
    for (std::thread& th : pool) th.join();
}

// ---------------------------------------------------------------------------
// Comparison
// ---------------------------------------------------------------------------

struct Compare {
    size_t rays = 0;
    size_t ref_hits = 0;
    size_t false_miss = 0;    // reference hit, quantized did not -- the fatal one
    size_t wrong_surface = 0; // both hit, but the quantized one is farther away
    size_t extra_hit = 0;     // quantized hit where the reference did not
    size_t degen_rays = 0;    // at least one axis past the inv_dir clamp
    size_t origin_oor = 0;    // origin outside the representable range
    double t_err_max = 0;     // worst |t_q - t_ref| / scene_diagonal
    size_t ref_nodes = 0, q_nodes = 0;
    size_t ref_tris = 0, q_tris = 0;
};

inline void merge(Compare& a, const Compare& b) {
    a.rays += b.rays;
    a.ref_hits += b.ref_hits;
    a.false_miss += b.false_miss;
    a.wrong_surface += b.wrong_surface;
    a.extra_hit += b.extra_hit;
    a.degen_rays += b.degen_rays;
    a.origin_oor += b.origin_oor;
    a.t_err_max = std::max(a.t_err_max, b.t_err_max);
    a.ref_nodes += b.ref_nodes;
    a.q_nodes += b.q_nodes;
    a.ref_tris += b.ref_tris;
    a.q_tris += b.q_tris;
}

inline Compare compare_rays(const BVH& bvh, const Mesh& mesh, const QuantScene& qs,
                            const std::vector<Ray>& rays, unsigned nthreads) {
    std::vector<Compare> part(nthreads);
    double diag = length(mesh.hi - mesh.lo);

    parallel_chunks(rays.size(), nthreads, [&](size_t b, size_t e, size_t tid) {
        Compare c;
        for (size_t i = b; i < e; ++i) {
            RayStats rr, qr_stats;
            Hit href = intersect_bvh(bvh, mesh, rays[i], rr);
            Hit hq = intersect_bvh_q(bvh, mesh, qs, rays[i], qr_stats);

            c.rays++;
            c.ref_nodes += rr.nodes;
            c.q_nodes += qr_stats.nodes;
            c.ref_tris += rr.tri_tests;
            c.q_tris += qr_stats.tri_tests;

            QuantRay probe = quantize_ray(rays[i], qs, INF);
            if (probe.degen[0] || probe.degen[1] || probe.degen[2]) c.degen_rays++;
            if (probe.origin_out_of_range) c.origin_oor++;

            if (href.valid()) {
                c.ref_hits++;
                if (!hq.valid()) {
                    c.false_miss++;
                } else {
                    // Coincident geometry makes a different primitive index at
                    // the same distance a tie, not an error -- the same rule
                    // the brute-force gate uses. Distance is what is compared.
                    double err = std::fabs(hq.t - href.t) / diag;
                    if (err > c.t_err_max) c.t_err_max = err;
                    if (hq.t > href.t + 1e-9 * diag) c.wrong_surface++;
                }
            } else if (hq.valid()) {
                // The reference slab test is exact and the triangle test is
                // shared, so this should be unreachable. If it ever fires, the
                // conservative rules are inverted somewhere.
                c.extra_hit++;
            }
        }
        part[tid] = c;
    });

    Compare all;
    for (const Compare& c : part) merge(all, c);
    return all;
}

// ---------------------------------------------------------------------------
// Test vectors for the RTL
// ---------------------------------------------------------------------------

// One line per case, all integers, in the order the cocotb test drives them.
// Real Sponza cases plus directed edge cases: the real ones prove the block
// works on the traffic it will see, the directed ones prove it works on the
// traffic that traffic happens not to contain.
inline bool emit_vectors(const std::string& path, const BVH& bvh, const QuantScene& qs,
                         const std::vector<Ray>& rays, size_t want) {
    const QuantFormat& f = qs.fmt;
    std::FILE* fh = std::fopen(path.c_str(), "wb");
    if (!fh) return false;

    std::fprintf(fh, "# slab test vectors -- generated by bvh/quant, do not edit\n");
    std::fprintf(fh, "# format coord_w=%d invd_int=%d invd_frac=%d t_frac=%d t_int=%d eps_ulp=%d\n",
                 f.coord_w, f.invd_int, f.invd_frac(), f.t_frac, f.t_int, f.eps_ulp);
    std::fprintf(fh, "# diff_w=%d prod_w=%d t_shift=%d one_dsp_per_multiply=%d\n", f.diff_w(),
                 f.prod_w(), f.t_shift(), f.one_dsp_per_multiply() ? 1 : 0);
    std::fprintf(fh,
                 "# ox oy oz idx idy idz dgx dgy dgz epx epy epz tmax "
                 "b0lox b0loy b0loz b0hix b0hiy b0hiz b1lox b1loy b1loz b1hix b1hiy b1hiz "
                 "| hit0 t0_0 hit1 t0_1 near_is_1\n");

    size_t emitted = 0;
    auto emit_case = [&](const QuantRay& q, const QuantBox& b0, const QuantBox& b1) {
        SlabResult s0 = slab_q(q, b0, f);
        SlabResult s1 = slab_q(q, b1, f);
        // Front-to-back ordering: which child the traversal descends into
        // first. A miss never wins, and a tie keeps box 0, so the RTL and the
        // model agree on an arbitrary but fixed choice.
        int near_is_1 = 0;
        if (s1.hit && (!s0.hit || s1.t0 < s0.t0)) near_is_1 = 1;

        std::fprintf(fh, "%d %d %d %d %d %d %d %d %d %lld %lld %lld %lld",
                     q.o[0], q.o[1], q.o[2], q.invd[0], q.invd[1], q.invd[2], q.degen[0],
                     q.degen[1], q.degen[2], (long long)q.eps[0], (long long)q.eps[1],
                     (long long)q.eps[2], (long long)q.t_max);
        for (int a = 0; a < 3; ++a) std::fprintf(fh, " %d", b0.lo[a]);
        for (int a = 0; a < 3; ++a) std::fprintf(fh, " %d", b0.hi[a]);
        for (int a = 0; a < 3; ++a) std::fprintf(fh, " %d", b1.lo[a]);
        for (int a = 0; a < 3; ++a) std::fprintf(fh, " %d", b1.hi[a]);
        std::fprintf(fh, " | %d %lld %d %lld %d\n", s0.hit ? 1 : 0, (long long)s0.t0,
                     s1.hit ? 1 : 0, (long long)s1.t0, near_is_1);
        emitted++;
    };

    // --- real traffic: sibling pairs actually tested during traversal --------
    for (size_t i = 0; i < rays.size() && emitted < want; ++i) {
        QuantRay q = quantize_ray(rays[i], qs, INF);
        // Walk the tree the way the traversal does and take the sibling pairs
        // it would have handed the block, rather than random node indices --
        // random pairs would almost all miss and exercise one branch.
        uint32_t cur = 0;
        for (int depth = 0; depth < 24 && emitted < want; ++depth) {
            if (bvh.nodes[cur].is_leaf()) break;
            uint32_t l = bvh.nodes[cur].left_first, r = l + 1;
            emit_case(q, qs.boxes[l], qs.boxes[r]);
            SlabResult s0 = slab_q(q, qs.boxes[l], f);
            SlabResult s1 = slab_q(q, qs.boxes[r], f);
            if (!s0.hit && !s1.hit) break;
            cur = (s1.hit && (!s0.hit || s1.t0 < s0.t0)) ? r : l;
        }
    }

    // --- directed edge cases -------------------------------------------------
    // Each of these is a branch the real traffic above may never take, and each
    // is a place a plausible-looking implementation can be wrong without any
    // measured hit rate noticing.
    const int32_t one = int32_t(1) << f.coord_w;
    const int32_t mid = one / 2;
    const int32_t qtr = one / 4;
    QuantBox unit{{qtr, qtr, qtr}, {mid, mid, mid}};
    QuantBox flat{{qtr, mid, qtr}, {mid, mid, mid}};  // zero-thickness in y
    QuantBox far_box{{one - 4, one - 4, one - 4}, {one - 1, one - 1, one - 1}};

    struct Named {
        const char* what;
        QuantRay q;
    };
    std::vector<Named> cases;

    // The RTL derives `drift` from t_max by a constant shift rather than
    // taking it as a port, so a hand-built ray here must set the two together
    // or the vector encodes a state the hardware cannot be in.
    auto set_t_max = [&](QuantRay& q, int64_t t) {
        q.t_max = t;
        q.drift = shr_ceil(t, f.t_frac + f.invd_int - f.coord_w);
    };

    auto axis_ray = [&](int axis, int sign, int32_t off) {
        QuantRay q{};
        for (int a = 0; a < 3; ++a) {
            q.o[a] = (a == axis) ? off : mid - qtr / 2;
            q.degen[a] = (a == axis) ? 0 : 1;  // exactly parallel to the other two
            q.invd[a] = 0;
            q.eps[a] = 1;
        }
        q.invd[axis] = int32_t(sign) * int32_t(1) << f.invd_frac();  // |d| = 1
        set_t_max(q, f.t_max_q());
        return q;
    };

    for (int axis = 0; axis < 3; ++axis) {
        cases.push_back({"axis-aligned +", axis_ray(axis, +1, 0)});
        cases.push_back({"axis-aligned -", axis_ray(axis, -1, one - 1)});
    }

    // Origin inside the box: every difference changes sign, and t0 must clamp
    // to 0 rather than going negative.
    QuantRay inside{};
    for (int a = 0; a < 3; ++a) {
        inside.o[a] = qtr + (mid - qtr) / 2;
        inside.invd[a] = int32_t(1) << f.invd_frac();
        inside.degen[a] = 0;
        inside.eps[a] = 1;
    }
    set_t_max(inside, f.t_max_q());
    cases.push_back({"origin inside", inside});

    // At the inv_dir clamp on every axis: the saturation path, both signs.
    QuantRay clamped{};
    for (int a = 0; a < 3; ++a) {
        clamped.o[a] = 0;
        clamped.invd[a] = int32_t((a % 2 ? -1 : 1) * (int64_t(1) << (f.invd_int + f.invd_frac() - 1)));
        clamped.degen[a] = 0;
        clamped.eps[a] = 1 + (int64_t(1) << (f.invd_int - 2));
    }
    set_t_max(clamped, f.t_max_q());
    cases.push_back({"near the inv_dir clamp", clamped});

    // t_max already zero: everything must miss, and nothing may divide by it.
    QuantRay culled = inside;
    set_t_max(culled, 0);
    cases.push_back({"t_max = 0", culled});

    // All three axes degenerate -- the ray is a point as far as the test is
    // concerned, and the answer is decided entirely by the sign bits.
    QuantRay all_degen{};
    for (int a = 0; a < 3; ++a) {
        all_degen.o[a] = qtr + 1;
        all_degen.degen[a] = 1;
        all_degen.eps[a] = 1;
    }
    set_t_max(all_degen, f.t_max_q());
    cases.push_back({"all axes degenerate", all_degen});

    for (const Named& n : cases) {
        emit_case(n.q, unit, flat);
        emit_case(n.q, far_box, unit);
        emit_case(n.q, unit, unit);  // identical boxes: the ordering tie
    }

    std::fclose(fh);
    std::printf("QUANT vectors_written %zu\n", emitted);
    std::printf("QUANT vectors_path %s\n", path.c_str());
    return true;
}

// ---------------------------------------------------------------------------

static void usage() {
    std::printf(
        "usage: quant --scene FILE.obj --name NAME [options]\n"
        "  --camera exterior|interior   framing (default exterior)\n"
        "  --width N --height N         image size (default 1280 720)\n"
        "  --fov DEG                    vertical field of view (default 60)\n"
        "  --leaf N                     max primitives per leaf (default 4)\n"
        "  --rays primary|bounce        which ray class to measure (default primary)\n"
        "  --alpha A                    GGX alpha for bounce rays (default 0.35)\n"
        "  --stride N                   measure every Nth ray (default 8)\n"
        "  --coord-w N                  box coordinate fractional bits (default 15)\n"
        "  --invd-int N                 inv_dir integer bits = the clamp (default 6)\n"
        "  --t-frac N                   t fractional bits (default = coord-w)\n"
        "  --t-int N                    t integer bits incl. sign (default 4)\n"
        "  --eps-ulp N                  margin on top of the derived EPS (default 0)\n"
        "  --emit-vectors FILE          write RTL test vectors and exit\n"
        "  --vector-count N             how many traversal cases (default 4000)\n"
        "  --threads N                  default: hardware concurrency\n");
}

int main(int argc, char** argv) {
    std::string scene, name, camera_mode = "exterior", ray_class = "primary", vec_path;
    int width = 1280, height = 720, leaf = 4;
    double fov = 60.0, alpha = 0.35;
    size_t stride = 8, vector_count = 4000;
    QuantFormat fmt;
    int t_frac_arg = -1;
    unsigned nthreads = std::thread::hardware_concurrency();
    if (nthreads == 0) nthreads = 4;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--scene") scene = next();
        else if (a == "--name") name = next();
        else if (a == "--camera") camera_mode = next();
        else if (a == "--width") width = std::atoi(next());
        else if (a == "--height") height = std::atoi(next());
        else if (a == "--fov") fov = std::atof(next());
        else if (a == "--leaf") leaf = std::atoi(next());
        else if (a == "--rays") ray_class = next();
        else if (a == "--alpha") alpha = std::atof(next());
        else if (a == "--stride") stride = std::strtoull(next(), nullptr, 10);
        else if (a == "--coord-w") fmt.coord_w = std::atoi(next());
        else if (a == "--invd-int") fmt.invd_int = std::atoi(next());
        else if (a == "--t-frac") t_frac_arg = std::atoi(next());
        else if (a == "--t-int") fmt.t_int = std::atoi(next());
        else if (a == "--eps-ulp") fmt.eps_ulp = std::atoi(next());
        else if (a == "--emit-vectors") vec_path = next();
        else if (a == "--vector-count") vector_count = std::strtoull(next(), nullptr, 10);
        else if (a == "--threads") nthreads = std::atoi(next());
        else { usage(); return 2; }
    }
    if (scene.empty() || name.empty()) { usage(); return 2; }
    if (stride < 1) stride = 1;
    fmt.t_frac = t_frac_arg >= 0 ? t_frac_arg : fmt.coord_w;

    Mesh mesh;
    std::string err;
    if (!load_obj(scene.c_str(), mesh, &err)) {
        std::fprintf(stderr, "error: %s\n", err.c_str());
        return 1;
    }
    BVH bvh = build_bvh(mesh, static_cast<uint32_t>(leaf));
    Camera cam = make_camera(mesh, camera_mode, width, height, fov, nullptr, nullptr);
    QuantScene qs = quantize_scene(bvh, mesh, fmt);

    // --- build the ray set ---------------------------------------------------
    const size_t npix = static_cast<size_t>(width) * height;
    std::vector<Ray> prays(npix);
    std::vector<std::pair<uint16_t, uint16_t>> pixels(npix);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x) {
            size_t i = static_cast<size_t>(y) * width + x;
            prays[i] = cam.generate(x, y);
            pixels[i] = {static_cast<uint16_t>(x), static_cast<uint16_t>(y)};
        }

    std::vector<Ray> rays;
    if (ray_class == "bounce") {
        // Bounce rays need the primary hits first, from the reference
        // traversal -- the ray set must not depend on the format under test.
        std::vector<Hit> hits(npix);
        parallel_chunks(npix, nthreads, [&](size_t b, size_t e, size_t) {
            for (size_t i = b; i < e; ++i) {
                RayStats rs;
                hits[i] = intersect_bvh(bvh, mesh, prays[i], rs);
            }
        });
        std::vector<Ray> brays;
        std::vector<std::pair<uint16_t, uint16_t>> bpix;
        make_bounce_rays(mesh, prays, pixels, hits, alpha, brays, bpix);
        for (size_t i = 0; i < brays.size(); i += stride) rays.push_back(brays[i]);
    } else {
        for (size_t i = 0; i < npix; i += stride) rays.push_back(prays[i]);
    }

    if (!vec_path.empty()) {
        if (!emit_vectors(vec_path, bvh, qs, rays, vector_count)) {
            std::fprintf(stderr, "error: cannot write %s\n", vec_path.c_str());
            return 1;
        }
        return 0;
    }

    Compare c = compare_rays(bvh, mesh, qs, rays, nthreads);

    Vec3 ext = mesh.hi - mesh.lo;
    double longest = std::max(ext.x, std::max(ext.y, ext.z));

    std::printf("QUANT scene %s\n", name.c_str());
    std::printf("QUANT ray_class %s\n", ray_class.c_str());
    std::printf("QUANT alpha %.4f\n", ray_class == "bounce" ? alpha : 0.0);
    std::printf("QUANT coord_w %d\n", fmt.coord_w);
    std::printf("QUANT invd_int %d\n", fmt.invd_int);
    std::printf("QUANT invd_frac %d\n", fmt.invd_frac());
    std::printf("QUANT t_frac %d\n", fmt.t_frac);
    std::printf("QUANT t_int %d\n", fmt.t_int);
    std::printf("QUANT eps_ulp %d\n", fmt.eps_ulp);
    std::printf("QUANT diff_w %d\n", fmt.diff_w());
    std::printf("QUANT t_shift %d\n", fmt.t_shift());
    std::printf("QUANT one_dsp_per_multiply %d\n", fmt.one_dsp_per_multiply() ? 1 : 0);
    // The grid step in world units, so the width can be read against the
    // scene's own feature size rather than as an abstract bit count.
    std::printf("QUANT grid_world_units %.6f\n", longest / double(int64_t(1) << fmt.coord_w));
    std::printf("QUANT box_clamped %zu\n", qs.clamped);
    std::printf("QUANT rays %zu\n", c.rays);
    std::printf("QUANT ref_hits %zu\n", c.ref_hits);
    std::printf("QUANT false_miss %zu\n", c.false_miss);
    std::printf("QUANT wrong_surface %zu\n", c.wrong_surface);
    std::printf("QUANT extra_hit %zu\n", c.extra_hit);
    std::printf("QUANT degen_rays %zu\n", c.degen_rays);
    std::printf("QUANT origin_oor %zu\n", c.origin_oor);
    std::printf("QUANT t_err_max_rel %.3e\n", c.t_err_max);
    std::printf("QUANT ref_nodes %zu\n", c.ref_nodes);
    std::printf("QUANT q_nodes %zu\n", c.q_nodes);
    std::printf("QUANT ref_tris %zu\n", c.ref_tris);
    std::printf("QUANT q_tris %zu\n", c.q_tris);
    std::printf("QUANT_DONE\n");
    return 0;
}

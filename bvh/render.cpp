// Render a scene twice: once in double precision, once with the arithmetic the
// FPGA actually implements. Then show the difference.
//
// WHY THIS EXISTS
//
// Every claim this project makes about its BVH work is a number in a CSV.
// docs/BVH_SCOPING.md §2a says the slab test costs 12 DSP and 1,927 LUT;
// sim/results/bvh_quant.csv says the fixed-point format it uses loses ZERO
// geometry across 100k+ Sponza rays at a cost of 6.3% more cycles. Those are
// the right form for a verdict and the wrong form for believing it. This
// renders the same scene through both paths so the claim can be looked at.
//
// The hardware path is not an approximation of the hardware. It is:
//
//   * the same quantized slab test, bit for bit (bvh/quant.hpp -- the model
//     sim/slab_model.py is checked against, which hdl/axis_bvh_slab2.sv is in
//     turn checked against, over 12,488 beats), and
//   * optionally the Lane's Oct32 output precision on every bounce direction
//     (--oct32), so the sample stream carries the width the hardware ships.
//
// Both modes draw from the SAME sampler with the SAME seeds in the SAME order:
// this project's Sobol + Laine-Karras chain in bvh/ggx.hpp. So a difference
// between the two images is caused by the traversal arithmetic and by nothing
// else -- not by a different random sequence, and not by a different estimator.
//
// WHAT TO LOOK AT
//
// `lost` in the summary is the count of pixels where the reference found
// geometry on the primary ray and the hardware path did not. The whole
// conservative-rounding design in bvh/quant.hpp exists to make that number
// zero, and it is the one number here that would be a bug rather than noise.
// Path-divergence differences elsewhere in the image are expected: once two
// traversals disagree about anything, their subsequent bounces are drawn at
// different surface points and the estimators separate like any two Monte
// Carlo runs.
//
//   bvh/render --scene bvh/assets/sponza.obj --name sponza --camera interior \
//              --spp 64 --mode both
//
// Writes binary PPM into --out (default bvh/out/), which is gitignored.
// Convert with ImageMagick (`magick x.ppm x.png`) or Pillow.
//
// WHAT IS SIMPLIFIED (none of it touches traversal)
//
// One GGX lobe over the whole scene, because an OBJ carries no materials;
// geometric normals, because bvh/obj.hpp does not read `vn`, so curved surfaces
// are faceted; a sky and a sun for light, because there are no emitters. None
// of that touches traversal, which is what is being compared.

#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "bvh.hpp"
#include "ggx.hpp"
#include "obj.hpp"
#include "quant.hpp"
#include "rays.hpp"
#include "shade.hpp"
#include "vec.hpp"

// Contiguous chunks, merged in order -- the same helper trace.cpp uses, so a
// render does not depend on thread scheduling.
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

struct RenderOpts {
    int spp = 64;
    int depth = 3;
    bool hardware = false;   // use the quantized slab test
    bool oct32 = false;      // put bounce directions through the Lane's format
    Material mat;
    Sky sky;
};

struct RenderStats {
    size_t primary_hits = 0;
    size_t node_fetches = 0;
    size_t tri_tests = 0;
};

// One pixel, one sample index. Returns radiance.
//
// `hit_primary` reports whether the FIRST ray hit anything, which is what the
// geometry-loss comparison is made on: it is the one event both modes are
// guaranteed to be asking the same question about, because the primary ray is
// identical before either traversal runs.
inline Vec3 trace_path(const BVH& bvh, const Mesh& mesh, const QuantScene& qs,
                       const RenderOpts& o, Ray ray, uint32_t px, uint32_t py,
                       uint32_t sample_index, bool& hit_primary, RayStats& rs) {
    Vec3 radiance{0, 0, 0};
    Vec3 throughput{1, 1, 1};
    hit_primary = false;

    for (int bounce = 0; bounce <= o.depth; ++bounce) {
        Hit hit = o.hardware ? intersect_bvh_q(bvh, mesh, qs, ray, rs)
                             : intersect_bvh(bvh, mesh, ray, rs);

        if (!hit.valid()) {
            // BSDF sampling carries the SKY only. The sun is next-event
            // estimated below, and counting it here as well would double it.
            radiance = radiance + throughput * o.sky.sky_only(ray.d);
            break;
        }
        if (bounce == 0) hit_primary = true;

        Vec3 p = ray.o + ray.d * hit.t;
        Vec3 n = face_forward(triangle_normal(mesh.tris[hit.prim]), ray.d);

        Vec3 t, b;
        onb(n, t, b);
        Vec3 v = -ray.d;
        Vec3 v_local{dot(v, t), dot(v, b), dot(v, n)};
        if (v_local.z <= 0.0) break;   // grazing past the geometric normal

        // --- next-event estimation: the sun -------------------------------
        //
        // Without this the estimator only ever collects light when a path
        // ESCAPES to the sky, which indoors is a near-binary event: measured
        // on Sponza's atrium, 100 spp at 8 bounces was still visibly grainy
        // because most paths never find the opening. Sampling the sun directly
        // and letting BSDF sampling carry the sky is what makes the image
        // converge, and it costs one shadow ray per bounce.
        //
        // The shadow ray goes through the SAME traversal as everything else --
        // reference or hardware -- so the comparison stays a comparison of
        // arithmetic and not of estimators.
        {
            double s1, s2;
            scrambled_sobol2d(sample_index,
                              hash_combine(px, py, uint32_t(bounce) * 0x85EBCA6Bu
                                                   + 0x27D4EB2Fu),
                              s1, s2);
            Vec3 l_sun = o.sky.sample_sun(s1, s2);
            double n_dot_l = dot(l_sun, n);
            if (n_dot_l > 0.0) {
                double f = ggx_brdf(n, v, l_sun, o.mat);
                if (f > 0.0) {
                    double eps_s = 1e-5 * length(mesh.hi - mesh.lo);
                    Ray shadow;
                    shadow.o = p + n * eps_s;
                    shadow.d = l_sun;
                    shadow.prepare();
                    RayStats srs;
                    Hit sh = o.hardware ? intersect_bvh_q(bvh, mesh, qs, shadow, srs)
                                        : intersect_bvh(bvh, mesh, shadow, srs);
                    rs.nodes += srs.nodes;
                    rs.tri_tests += srs.tri_tests;
                    if (!sh.valid()) {
                        radiance = radiance + throughput * o.mat.albedo * o.sky.sun_colour *
                                              (f * n_dot_l / o.sky.sun_pdf());
                    }
                }
            }
        }

        // The (u1, u2) draw, from this project's own Sobol + Owen-scramble
        // chain. Seeding by pixel AND bounce gives each depth its own
        // dimension pair; the sample index is the same in both modes, which is
        // what makes the two images comparable.
        double u1, u2;
        scrambled_sobol2d(sample_index,
                          hash_combine(px, py, uint32_t(bounce) * 0x9E3779B9u),
                          u1, u2);

        Vec3 h_local = sample_ggx_vndf(u1, u2, v_local, o.mat.alpha);
        Vec3 h = h_local.x * t + h_local.y * b + h_local.z * n;

        // The Lane emits directions as Oct32. Applying it here is what makes
        // the "hardware" image the hardware's, rather than the hardware's
        // traversal with the reference's sample precision.
        if (o.oct32) h = oct32_roundtrip(h);

        Vec3 l = ray.d - h * (2.0 * dot(ray.d, h));
        double n_dot_l = dot(l, n);
        if (n_dot_l <= 0.0) break;     // reflected below the surface

        // VNDF sampling collapses the estimator weight to F * G2/G1, and the
        // separable Smith form makes G2/G1 = G1(l). No D, no pdf.
        double weight = smith_g1(n_dot_l, o.mat.alpha) *
                        fresnel_schlick(o.mat.f0, std::max(0.0, dot(v, h)));
        throughput = throughput * o.mat.albedo * weight;

        // Nothing left to carry; stop rather than trace a black path.
        if (throughput.x + throughput.y + throughput.z < 1e-4) break;

        double eps = 1e-5 * length(mesh.hi - mesh.lo);
        ray.o = p + n * eps;
        ray.d = normalize(l);
        ray.prepare();
    }
    return radiance;
}

inline std::vector<Vec3> render(const BVH& bvh, const Mesh& mesh, const QuantScene& qs,
                                const Camera& cam, const RenderOpts& o, unsigned nthreads,
                                std::vector<uint8_t>& hit_mask, RenderStats& stats_out) {
    const size_t npix = size_t(cam.width) * cam.height;
    std::vector<Vec3> img(npix, Vec3{0, 0, 0});
    hit_mask.assign(npix, 0);

    std::vector<RenderStats> part(nthreads);

    parallel_chunks(npix, nthreads, [&](size_t begin, size_t end, size_t tid) {
        RenderStats st;
        for (size_t i = begin; i < end; ++i) {
            int px = int(i % cam.width), py = int(i / cam.width);
            Vec3 acc{0, 0, 0};
            bool any_hit = false;
            for (int s = 0; s < o.spp; ++s) {
                // Jitter within the pixel, from the same sampler, on its own
                // dimension pair.
                double j1, j2;
                scrambled_sobol2d(uint32_t(s), hash_combine(uint32_t(px), uint32_t(py),
                                                            0xA511E9B3u), j1, j2);
                Ray r = cam.generate_jittered(px, py, j1, j2);

                bool hp = false;
                RayStats rs;
                acc = acc + trace_path(bvh, mesh, qs, o, r, uint32_t(px), uint32_t(py),
                                       uint32_t(s), hp, rs);
                any_hit = any_hit || hp;
                st.node_fetches += rs.nodes;
                st.tri_tests += rs.tri_tests;
            }
            img[i] = acc * (1.0 / o.spp);
            hit_mask[i] = any_hit ? 1 : 0;
            if (any_hit) st.primary_hits++;
        }
        part[tid] = st;
    });

    for (const RenderStats& s : part) {
        stats_out.primary_hits += s.primary_hits;
        stats_out.node_fetches += s.node_fetches;
        stats_out.tri_tests += s.tri_tests;
    }
    return img;
}

// ---------------------------------------------------------------------------

// Amplified absolute difference, with pixels the hardware path LOST marked in
// red. Those two things are not the same kind of event and the image should not
// pretend they are: a brightness difference is Monte Carlo divergence, a lost
// pixel is geometry that went missing.
inline std::vector<Vec3> difference_image(const std::vector<Vec3>& a,
                                          const std::vector<Vec3>& b,
                                          const std::vector<uint8_t>& hit_a,
                                          const std::vector<uint8_t>& hit_b,
                                          double gain, size_t& lost_out) {
    std::vector<Vec3> out(a.size());
    size_t lost = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        if (hit_a[i] && !hit_b[i]) {
            out[i] = Vec3{4.0, 0.0, 0.0};   // survives the tone map as red
            lost++;
            continue;
        }
        Vec3 d{std::fabs(a[i].x - b[i].x), std::fabs(a[i].y - b[i].y),
               std::fabs(a[i].z - b[i].z)};
        out[i] = d * gain;
    }
    lost_out = lost;
    return out;
}

static void usage() {
    std::printf(
        "usage: render --scene FILE.obj --name NAME [options]\n"
        "  --camera exterior|interior   framing (default exterior)\n"
        "  --eye x,y,z  --at x,y,z      override the framing explicitly\n"
        "  --width N --height N         image size (default 960 540)\n"
        "  --fov DEG                    vertical field of view (default 60)\n"
        "  --spp N                      samples per pixel (default 64)\n"
        "  --depth N                    bounces after the primary (default 3)\n"
        "  --alpha A                    GGX roughness (default 0.30)\n"
        "  --mode reference|hardware|both   which arithmetic (default both)\n"
        "  --oct32                      put bounce dirs through the Lane's format\n"
        "  --diff-gain G                difference-image amplification (default 8)\n"
        "  --exposure E                 linear exposure before tone mapping (default 1)\n"
        "  --leaf N                     max primitives per leaf (default 4)\n"
        "  --out DIR                    output directory (default bvh/out)\n"
        "  --threads N                  default: hardware concurrency\n"
        "  --self-test                  check the Oct32 port, then exit\n");
}

int main(int argc, char** argv) {
    std::string scene, name, camera_mode = "exterior", out_dir = "bvh/out", mode = "both";
    int width = 960, height = 540, leaf = 4;
    double fov = 60.0, diff_gain = 8.0, exposure = 1.0;
    RenderOpts opts;
    unsigned nthreads = std::thread::hardware_concurrency();
    if (nthreads == 0) nthreads = 4;
    Vec3 eye_v, at_v;
    bool have_eye = false, have_at = false, self_test = false;
    auto parse_vec = [](const char* s, Vec3& v) {
        return std::sscanf(s, "%lf,%lf,%lf", &v.x, &v.y, &v.z) == 3;
    };

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--scene") scene = next();
        else if (a == "--name") name = next();
        else if (a == "--camera") camera_mode = next();
        else if (a == "--eye") have_eye = parse_vec(next(), eye_v);
        else if (a == "--at") have_at = parse_vec(next(), at_v);
        else if (a == "--width") width = std::atoi(next());
        else if (a == "--height") height = std::atoi(next());
        else if (a == "--fov") fov = std::atof(next());
        else if (a == "--spp") opts.spp = std::atoi(next());
        else if (a == "--depth") opts.depth = std::atoi(next());
        else if (a == "--alpha") opts.mat.alpha = std::atof(next());
        else if (a == "--mode") mode = next();
        else if (a == "--oct32") opts.oct32 = true;
        else if (a == "--diff-gain") diff_gain = std::atof(next());
        else if (a == "--exposure") exposure = std::atof(next());
        else if (a == "--leaf") leaf = std::atoi(next());
        else if (a == "--out") out_dir = next();
        else if (a == "--threads") nthreads = std::atoi(next());
        else if (a == "--self-test") self_test = true;
        else { usage(); return 2; }
    }

    if (self_test) {
        double worst = 0.0;
        bool ok = oct32_self_test(&worst);
        std::printf("Oct32 port: worst round-trip error %.5f deg over 20000 dirs -- %s\n",
                    worst, ok ? "PASS" : "FAIL");
        return ok ? 0 : 1;
    }

    if (scene.empty() || name.empty()) { usage(); return 2; }
    if (mode != "reference" && mode != "hardware" && mode != "both") { usage(); return 2; }

    // The Oct32 port is checked on every run that uses it. It is a hand
    // transcription of a fold from sim/oct32_model.py, and a wrong quadrant
    // would produce a plausible-looking image with the reflections in the wrong
    // place -- exactly the failure that is hard to see and easy to publish.
    if (opts.oct32) {
        double worst = 0.0;
        if (!oct32_self_test(&worst)) {
            std::fprintf(stderr, "error: the Oct32 port fails its own round-trip "
                                 "check (worst %.4f deg)\n", worst);
            return 1;
        }
        std::printf("oct32: enabled, port checks out at %.5f deg worst round trip\n", worst);
    }

    Mesh mesh;
    std::string err;
    if (!load_obj(scene.c_str(), mesh, &err)) {
        std::fprintf(stderr, "error: %s\n", err.c_str());
        return 1;
    }
    std::printf("scene %s: %zu triangles\n", name.c_str(), mesh.tris.size());

    BVH bvh = build_bvh(mesh, uint32_t(leaf));
    std::printf("bvh: %zu nodes, max depth %u\n", bvh.stats.nodes, bvh.stats.max_depth);

    Camera cam = make_camera(mesh, camera_mode, width, height, fov,
                             have_eye ? &eye_v : nullptr, have_at ? &at_v : nullptr);

    // The format the RTL implements, at the widths sim/bvh_quant_study.py chose.
    QuantScene qs = quantize_scene(bvh, mesh, QuantFormat{});
    std::printf("hardware format: coord_w=%d invd_int=%d -> grid %.4f world units\n",
                qs.fmt.coord_w, qs.fmt.invd_int,
                std::max(mesh.hi.x - mesh.lo.x,
                         std::max(mesh.hi.y - mesh.lo.y, mesh.hi.z - mesh.lo.z)) /
                    double(int64_t(1) << qs.fmt.coord_w));

    std::printf("rendering %dx%d, %d spp, %d bounces, alpha %.2f, %u threads\n",
                width, height, opts.spp, opts.depth, opts.mat.alpha, nthreads);

    std::string base = out_dir + "/" + name;
    std::vector<Vec3> ref_img, hw_img;
    std::vector<uint8_t> ref_hit, hw_hit;
    RenderStats ref_stats, hw_stats;

    if (mode == "reference" || mode == "both") {
        RenderOpts o = opts;
        o.hardware = false;
        o.oct32 = false;   // the reference is the reference
        std::printf("  reference (double precision) ...\n");
        ref_img = render(bvh, mesh, qs, cam, o, nthreads, ref_hit, ref_stats);
        if (!write_ppm(base + "_reference.ppm", width, height, ref_img, exposure)) {
            std::fprintf(stderr, "error: cannot write to %s -- does it exist?\n",
                         out_dir.c_str());
            return 1;
        }
        std::printf("    wrote %s_reference.ppm\n", base.c_str());
    }

    if (mode == "hardware" || mode == "both") {
        RenderOpts o = opts;
        o.hardware = true;
        std::printf("  hardware (fixed-point slab test%s) ...\n",
                    opts.oct32 ? " + Oct32 directions" : "");
        hw_img = render(bvh, mesh, qs, cam, o, nthreads, hw_hit, hw_stats);
        if (!write_ppm(base + "_hardware.ppm", width, height, hw_img, exposure)) {
            std::fprintf(stderr, "error: cannot write to %s\n", out_dir.c_str());
            return 1;
        }
        std::printf("    wrote %s_hardware.ppm\n", base.c_str());
    }

    if (mode == "both") {
        size_t lost = 0;
        std::vector<Vec3> diff = difference_image(ref_img, hw_img, ref_hit, hw_hit,
                                                  diff_gain, lost);
        write_ppm(base + "_diff.ppm", width, height, diff, 1.0);
        std::printf("    wrote %s_diff.ppm (gain %.1fx, lost pixels in red)\n",
                    base.c_str(), diff_gain);

        double sum = 0.0, worst = 0.0;
        for (size_t i = 0; i < ref_img.size(); ++i) {
            Vec3 d{std::fabs(ref_img[i].x - hw_img[i].x),
                   std::fabs(ref_img[i].y - hw_img[i].y),
                   std::fabs(ref_img[i].z - hw_img[i].z)};
            double m = (d.x + d.y + d.z) / 3.0;
            sum += m;
            if (m > worst) worst = m;
        }
        const size_t npix = ref_img.size();

        std::printf("\n--- reference vs hardware -------------------------------\n");
        std::printf("  primary-ray hits    reference %zu   hardware %zu\n",
                    ref_stats.primary_hits, hw_stats.primary_hits);
        std::printf("  PIXELS LOST         %zu  (reference hit, hardware missed)\n", lost);
        std::printf("  mean |difference|   %.6f\n", sum / double(npix));
        std::printf("  worst |difference|  %.6f\n", worst);
        std::printf("  node fetches        reference %zu   hardware %zu  (x%.4f)\n",
                    ref_stats.node_fetches, hw_stats.node_fetches,
                    double(hw_stats.node_fetches) / double(ref_stats.node_fetches ? ref_stats.node_fetches : 1));
        std::printf("  triangle tests      reference %zu   hardware %zu  (x%.4f)\n",
                    ref_stats.tri_tests, hw_stats.tri_tests,
                    double(hw_stats.tri_tests) / double(ref_stats.tri_tests ? ref_stats.tri_tests : 1));
        if (lost == 0) {
            std::printf("\n  No geometry lost. That is what the conservative rounding in\n"
                        "  bvh/quant.hpp is for, and it is the only number here that\n"
                        "  would be a bug rather than Monte Carlo divergence.\n");
        } else {
            std::printf("\n  GEOMETRY LOST. sim/results/bvh_quant.csv says this should be\n"
                        "  zero; either a conservative rule is broken or the format was\n"
                        "  changed without re-running sim/bvh_quant_study.py.\n");
        }
    }
    return 0;
}

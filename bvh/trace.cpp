// Trace a scene and record which BVH nodes each ray touched.
//
// This is stage A of the cache study. It answers nothing on its own -- it
// produces the node-access trace that sim/bvh_cache_study.py replays through a
// cache model. Splitting it that way is the whole point: traversal runs once,
// and dozens of cache configurations and ray-scheduling policies replay it for
// free.
//
// The trace records (ray_id, node_id) pairs rather than a flat address stream.
// That matters. A real traversal engine has many rays in flight, and the hit
// rate depends entirely on how their accesses interleave -- so the interleaving
// has to stay a free parameter at replay time, not get baked in here.
//
// Ray types:
//   primary  one per pixel from a pinhole camera. Coherent by construction.
//   bounce   one GGX VNDF reflection per primary hit, drawn by THIS project's
//            sampler (bvh/ggx.hpp). These are the rays the Lane exists to feed,
//            and the ones expected to be incoherent.
//
//   bvh/trace --scene bvh/assets/sponza.obj --name sponza --camera interior
//   bvh/trace --scene bvh/assets/bunny.obj  --name bunny --verify 10000
//
// Everything lands in --out (default bvh/out/), which is gitignored. Only the
// CSVs that sim/bvh_cache_study.py derives are tracked.

#include <atomic>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "bvh.hpp"
#include "ggx.hpp"
#include "obj.hpp"
#include "vec.hpp"

// ---------------------------------------------------------------------------
// Trace record
// ---------------------------------------------------------------------------

// 8 bytes, two uint32 -- numpy reads this with a two-field dtype and no
// unpacking. Bit 31 of `node` flags a leaf; node indices top out around 2x the
// triangle count, so 31 bits is not close to tight.
struct Record {
    uint32_t ray;
    uint32_t node;
};
static constexpr uint32_t LEAF_FLAG = 0x80000000u;

struct RayRow {
    uint32_t ray;
    uint16_t px, py;
    uint32_t nodes, leaves, tri_tests;
    uint8_t hit;
    float dx, dy, dz;
};

// ---------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------

struct Camera {
    Vec3 eye, forward, right, up;
    int width, height;

    Ray generate(int px, int py) const {
        // Pixel centres, y down the image.
        double u = (px + 0.5) / width * 2.0 - 1.0;
        double v = 1.0 - (py + 0.5) / height * 2.0;
        Ray r;
        r.o = eye;
        r.d = normalize(forward + right * u + up * v);
        r.prepare();
        return r;
    }
};

// Two framings, both derived from the scene's bounding box so they work in
// whatever units the OBJ happens to use.
//
//   exterior  outside the box looking in -- frames the whole model. Right for
//             a compact object like the bunny.
//   interior  inside the box at floor level, looking down the long axis. Right
//             for an architectural scene like Sponza, and the only one of the
//             two that produces the deep occlusion the study cares about.
inline Camera make_camera(const Mesh& mesh, const std::string& mode, int w, int h, double fov_deg,
                          const Vec3* eye_override, const Vec3* at_override) {
    Vec3 ext = mesh.hi - mesh.lo;
    Vec3 centre = (mesh.lo + mesh.hi) * 0.5;
    double radius = 0.5 * length(ext);

    Camera cam;
    cam.width = w;
    cam.height = h;

    Vec3 at;
    if (mode == "interior") {
        // Long axis of the box; eye inside the near third, at 12% height.
        //
        // The 0.30 is not arbitrary and must not be reduced. At 0.05 the eye
        // lands *inside* Sponza's outer wall, every ray hits solid geometry
        // within a few units, and the whole 921k-ray trace touches 1,813 of
        // 163,333 nodes -- a plausible-looking run that measures nothing. If a
        // new scene reports a 100% primary hit rate and a tiny distinct-node
        // count, this is why; move the eye or pass --eye explicitly.
        int axis = ext.x >= ext.z ? 0 : 2;
        double floor_y = mesh.lo.y + 0.12 * ext.y;
        cam.eye = Vec3{centre.x, floor_y, centre.z};
        at = cam.eye;
        cam.eye[axis] = mesh.lo[axis] + 0.30 * ext[axis];
        at[axis] = mesh.hi[axis];
    } else {
        // Three-quarter view from outside, slightly above.
        cam.eye = centre + Vec3{0.9, 0.45, 1.4} * radius;
        at = centre;
    }

    if (eye_override) cam.eye = *eye_override;
    if (at_override) at = *at_override;

    cam.forward = normalize(at - cam.eye);
    Vec3 world_up{0, 1, 0};
    cam.right = normalize(cross(cam.forward, world_up));
    cam.up = cross(cam.right, cam.forward);

    double aspect = static_cast<double>(w) / h;
    double tan_half = std::tan(fov_deg * 3.14159265358979323846 / 360.0);
    cam.right = cam.right * (tan_half * aspect);
    cam.up = cam.up * tan_half;
    return cam;
}

// ---------------------------------------------------------------------------
// Parallel helper
// ---------------------------------------------------------------------------

// Split [0, n) into one contiguous chunk per thread and run `body(begin, end,
// tid)`. Chunks are contiguous and merged in order, so the emitted trace is
// byte-identical to a single-threaded run -- a trace whose order depended on
// thread scheduling would make every replayed hit rate irreproducible.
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
// Tracing a batch of rays
// ---------------------------------------------------------------------------

struct Batch {
    std::vector<Record> trace;
    std::vector<RayRow> rows;
    std::vector<Hit> hits;
};

// How much of the tree the run actually reached. Printed for every batch
// because it is the cheapest way to catch a camera that sees nothing: a view
// embedded inside solid geometry still produces a full-looking trace with a
// plausible nodes/ray, and the only tell is that it touches a tiny slice of
// the tree. Sponza's default interior eye did exactly this -- 1,813 of 163,333
// nodes -- and nothing else in the output looked wrong.
inline size_t distinct_nodes(const std::vector<Record>& trace, size_t nnodes) {
    std::vector<uint8_t> seen(nnodes, 0);
    size_t n = 0;
    for (const Record& r : trace) {
        uint32_t id = r.node & ~LEAF_FLAG;
        if (id < nnodes && !seen[id]) { seen[id] = 1; ++n; }
    }
    return n;
}

// `rays` and `pixels` are parallel arrays; `ray_id` in the output is the index
// into them, so replay can reconstruct screen position and direction.
inline Batch trace_rays(const BVH& bvh, const Mesh& mesh, const std::vector<Ray>& rays,
                        const std::vector<std::pair<uint16_t, uint16_t>>& pixels,
                        unsigned nthreads) {
    const size_t n = rays.size();
    std::vector<std::vector<Record>> part_trace(nthreads);
    std::vector<std::vector<RayRow>> part_rows(nthreads);
    std::vector<Hit> hits(n);

    parallel_chunks(n, nthreads, [&](size_t b, size_t e, size_t tid) {
        std::vector<Record>& tr = part_trace[tid];
        std::vector<RayRow>& rw = part_rows[tid];
        tr.reserve((e - b) * 48);
        rw.reserve(e - b);
        for (size_t i = b; i < e; ++i) {
            RayStats rs;
            uint32_t rid = static_cast<uint32_t>(i);
            Hit h = intersect_bvh(bvh, mesh, rays[i], rs, [&](uint32_t nid) {
                tr.push_back(Record{rid, bvh.nodes[nid].is_leaf() ? (nid | LEAF_FLAG) : nid});
            });
            hits[i] = h;
            rw.push_back(RayRow{rid, pixels[i].first, pixels[i].second, rs.nodes, rs.leaves,
                                rs.tri_tests, static_cast<uint8_t>(h.valid() ? 1 : 0),
                                static_cast<float>(rays[i].d.x), static_cast<float>(rays[i].d.y),
                                static_cast<float>(rays[i].d.z)});
        }
    });

    Batch out;
    out.hits = std::move(hits);
    size_t total = 0;
    for (const auto& v : part_trace) total += v.size();
    out.trace.reserve(total);
    out.rows.reserve(n);
    for (unsigned t = 0; t < nthreads; ++t) {
        out.trace.insert(out.trace.end(), part_trace[t].begin(), part_trace[t].end());
        out.rows.insert(out.rows.end(), part_rows[t].begin(), part_rows[t].end());
    }
    return out;
}

// ---------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------

inline bool write_trace(const std::string& path, const std::vector<Record>& trace) {
    std::FILE* fh = std::fopen(path.c_str(), "wb");
    if (!fh) return false;
    bool ok = std::fwrite(trace.data(), sizeof(Record), trace.size(), fh) == trace.size();
    std::fclose(fh);
    return ok;
}

inline bool write_rows(const std::string& path, const std::vector<RayRow>& rows,
                       const std::string& header) {
    std::FILE* fh = std::fopen(path.c_str(), "wb");
    if (!fh) return false;
    std::fputs(header.c_str(), fh);
    std::fputs("ray,px,py,nodes,leaves,tri_tests,hit,dx,dy,dz\n", fh);
    for (const RayRow& r : rows)
        std::fprintf(fh, "%u,%u,%u,%u,%u,%u,%u,%.6f,%.6f,%.6f\n", r.ray, r.px, r.py, r.nodes,
                     r.leaves, r.tri_tests, r.hit, r.dx, r.dy, r.dz);
    std::fclose(fh);
    return true;
}

// ---------------------------------------------------------------------------
// The verify gate
// ---------------------------------------------------------------------------

// The BVH's answer, checked against a brute-force loop over every triangle.
// Nothing is shared between the two paths except intersect_tri. A hit-rate
// number from a wrong BVH is worse than no number at all, so this runs before
// anything gets quoted.
inline int verify(const BVH& bvh, const Mesh& mesh, const Camera& cam, size_t n,
                  unsigned nthreads) {
    double scale = length(mesh.hi - mesh.lo);
    double tol = 1e-9 * scale;

    // Half camera rays, half rays fired at random through the bounding box --
    // the camera alone would never exercise the interior branches that only
    // odd directions reach.
    std::vector<Ray> rays(n);
    uint32_t st = 0x1234567u;
    auto rnd = [&st]() {
        st = st * 1664525u + 1013904223u;
        return (st >> 8) / 16777216.0;
    };
    for (size_t i = 0; i < n; ++i) {
        if (i % 2 == 0) {
            rays[i] = cam.generate(static_cast<int>(rnd() * cam.width),
                                   static_cast<int>(rnd() * cam.height));
        } else {
            Vec3 a{mesh.lo.x + rnd() * (mesh.hi.x - mesh.lo.x),
                   mesh.lo.y + rnd() * (mesh.hi.y - mesh.lo.y),
                   mesh.lo.z + rnd() * (mesh.hi.z - mesh.lo.z)};
            Vec3 b{mesh.lo.x + rnd() * (mesh.hi.x - mesh.lo.x),
                   mesh.lo.y + rnd() * (mesh.hi.y - mesh.lo.y),
                   mesh.lo.z + rnd() * (mesh.hi.z - mesh.lo.z)};
            rays[i].o = a;
            rays[i].d = normalize(b - a);
            rays[i].prepare();
        }
    }

    std::atomic<size_t> t_bad{0}, prim_bad{0}, agree{0};
    parallel_chunks(n, nthreads, [&](size_t b, size_t e, size_t) {
        size_t lt = 0, lp = 0, la = 0;
        for (size_t i = b; i < e; ++i) {
            RayStats rs;
            Hit hb = intersect_bvh(bvh, mesh, rays[i], rs);
            Hit hf = intersect_brute(mesh, rays[i]);
            bool both_miss = !hb.valid() && !hf.valid();
            if (both_miss) { ++la; continue; }
            if (hb.valid() != hf.valid() || std::fabs(hb.t - hf.t) > tol) { ++lt; continue; }
            // Same distance but a different primitive is coincident geometry,
            // not a traversal bug -- Sponza has plenty. Counted, not fatal.
            if (hb.prim != hf.prim) ++lp;
            ++la;
        }
        t_bad += lt;
        prim_bad += lp;
        agree += la;
    });

    std::printf("verify: %zu rays\n", n);
    std::printf("  agree on hit distance : %zu\n", agree.load());
    std::printf("  DISTANCE MISMATCHES   : %zu\n", t_bad.load());
    std::printf("  coincident-prim ties  : %zu  (same t, different triangle -- not an error)\n",
                prim_bad.load());
    if (t_bad.load() != 0) {
        std::printf("\nFAIL: the BVH does not agree with brute force. Do not quote any\n"
                    "      nodes-per-ray or hit-rate number from this build.\n");
        return 1;
    }
    std::printf("\nPASS\n");
    return 0;
}

// ---------------------------------------------------------------------------

static void usage() {
    std::printf(
        "usage: trace --scene FILE.obj --name NAME [options]\n"
        "  --camera exterior|interior   framing (default exterior)\n"
        "  --eye x,y,z  --at x,y,z      override the framing explicitly\n"
        "  --width N --height N         image size (default 1280 720)\n"
        "  --fov DEG                    vertical field of view (default 60)\n"
        "  --alpha A[,A...]             GGX alphas for bounce rays (default 0.1,0.35,0.8)\n"
        "  --leaf N                     max primitives per leaf (default 4)\n"
        "  --out DIR                    output directory (default bvh/out)\n"
        "  --threads N                  default: hardware concurrency\n"
        "  --verify N                   check N rays against brute force, then exit\n"
        "  --no-bounce                  primary rays only\n");
}

int main(int argc, char** argv) {
    std::string scene, name, camera_mode = "exterior", out_dir = "bvh/out";
    int width = 1280, height = 720, leaf = 4;
    double fov = 60.0;
    size_t verify_n = 0;
    bool do_bounce = true;
    std::vector<double> alphas;
    unsigned nthreads = std::thread::hardware_concurrency();
    if (nthreads == 0) nthreads = 4;
    Vec3 eye_v, at_v;
    bool have_eye = false, have_at = false;
    auto parse_vec = [](const char* s, Vec3& v) {
        return std::sscanf(s, "%lf,%lf,%lf", &v.x, &v.y, &v.z) == 3;
    };

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--eye") have_eye = parse_vec(next(), eye_v);
        else if (a == "--at") have_at = parse_vec(next(), at_v);
        else if (a == "--scene") scene = next();
        else if (a == "--name") name = next();
        else if (a == "--camera") camera_mode = next();
        else if (a == "--width") width = std::atoi(next());
        else if (a == "--height") height = std::atoi(next());
        else if (a == "--fov") fov = std::atof(next());
        else if (a == "--leaf") leaf = std::atoi(next());
        else if (a == "--out") out_dir = next();
        else if (a == "--threads") nthreads = std::atoi(next());
        else if (a == "--verify") verify_n = std::strtoull(next(), nullptr, 10);
        else if (a == "--no-bounce") do_bounce = false;
        else if (a == "--alpha") {
            char* s = const_cast<char*>(next());
            for (char* t = std::strtok(s, ","); t; t = std::strtok(nullptr, ","))
                alphas.push_back(std::atof(t));
        } else { usage(); return 2; }
    }
    if (scene.empty() || name.empty()) { usage(); return 2; }
    if (alphas.empty()) alphas = {0.1, 0.35, 0.8};

    Mesh mesh;
    std::string err;
    if (!load_obj(scene.c_str(), mesh, &err)) {
        std::fprintf(stderr, "error: %s\n", err.c_str());
        return 1;
    }
    std::printf("scene %s: %zu triangles, bbox (%.2f %.2f %.2f) .. (%.2f %.2f %.2f)\n", name.c_str(),
                mesh.tris.size(), mesh.lo.x, mesh.lo.y, mesh.lo.z, mesh.hi.x, mesh.hi.y, mesh.hi.z);
    if (!err.empty()) std::printf("  %s\n", err.c_str());

    BVH bvh = build_bvh(mesh, static_cast<uint32_t>(leaf));
    std::printf("bvh: %zu nodes (%zu leaves), max depth %u, mean leaf %.2f prims, %.1f KB at %d B/node\n",
                bvh.stats.nodes, bvh.stats.leaves, bvh.stats.max_depth, bvh.stats.mean_leaf_size,
                bvh.stats.nodes * NODE_BYTES / 1024.0, NODE_BYTES);

    Camera cam = make_camera(mesh, camera_mode, width, height, fov, have_eye ? &eye_v : nullptr,
                             have_at ? &at_v : nullptr);
    std::printf("camera %s: eye (%.2f %.2f %.2f) forward (%.3f %.3f %.3f)\n", camera_mode.c_str(),
                cam.eye.x, cam.eye.y, cam.eye.z, cam.forward.x, cam.forward.y, cam.forward.z);

    if (verify_n) return verify(bvh, mesh, cam, verify_n, nthreads);

    // --- primary rays -------------------------------------------------------
    const size_t npix = static_cast<size_t>(width) * height;
    std::vector<Ray> rays(npix);
    std::vector<std::pair<uint16_t, uint16_t>> pixels(npix);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x) {
            size_t i = static_cast<size_t>(y) * width + x;
            rays[i] = cam.generate(x, y);
            pixels[i] = {static_cast<uint16_t>(x), static_cast<uint16_t>(y)};
        }

    char hdr[1024];
    std::snprintf(hdr, sizeof(hdr),
                  "# scene=%s tris=%zu bvh_nodes=%zu max_depth=%u leaf=%d\n"
                  "# camera=%s %dx%d fov=%.1f\n",
                  name.c_str(), mesh.tris.size(), bvh.stats.nodes, bvh.stats.max_depth, leaf,
                  camera_mode.c_str(), width, height, fov);

    std::printf("tracing %zu primary rays on %u threads ...\n", npix, nthreads);
    Batch prim = trace_rays(bvh, mesh, rays, pixels, nthreads);

    size_t prim_hits = 0, prim_nodes = 0;
    for (const RayRow& r : prim.rows) { prim_hits += r.hit; prim_nodes += r.nodes; }
    size_t prim_distinct = distinct_nodes(prim.trace, bvh.nodes.size());
    std::printf("  %zu hits (%.1f%%), %.1f nodes/ray, %zu trace records (%.0f MB)\n", prim_hits,
                100.0 * prim_hits / npix, static_cast<double>(prim_nodes) / npix, prim.trace.size(),
                prim.trace.size() * sizeof(Record) / 1048576.0);
    std::printf("  reached %zu of %zu nodes (%.1f%% of the tree)\n", prim_distinct,
                bvh.nodes.size(), 100.0 * prim_distinct / bvh.nodes.size());

    std::string base = out_dir + "/" + name;
    if (!write_trace(base + "_primary.bin", prim.trace) ||
        !write_rows(base + "_primary.csv", prim.rows, hdr)) {
        std::fprintf(stderr, "error: cannot write to %s -- does the directory exist?\n",
                     out_dir.c_str());
        return 1;
    }
    std::printf("  wrote %s_primary.{bin,csv}\n", base.c_str());

    if (!do_bounce) return 0;

    // --- bounce rays --------------------------------------------------------
    // One GGX VNDF reflection per primary hit, drawn by this project's own
    // sampler. Rays that the sampler pushes below the surface are dropped and
    // counted rather than resampled: resampling would quietly bias the
    // distribution, and the drop fraction is itself worth reporting.
    double eps = 1e-6 * length(mesh.hi - mesh.lo);

    for (double alpha : alphas) {
        std::vector<Ray> brays;
        std::vector<std::pair<uint16_t, uint16_t>> bpix;
        brays.reserve(prim_hits);
        bpix.reserve(prim_hits);
        size_t below = 0;

        for (size_t i = 0; i < npix; ++i) {
            const Hit& h = prim.hits[i];
            if (!h.valid()) continue;
            const Ray& pr = rays[i];
            const Triangle& tri = mesh.tris[h.prim];
            Vec3 n = normalize(cross(tri.v1 - tri.v0, tri.v2 - tri.v0));
            if (dot(n, pr.d) > 0) n = -n;  // face the incoming ray

            Vec3 t, b;
            onb(n, t, b);
            Vec3 v = -pr.d;
            Vec3 v_local{dot(v, t), dot(v, b), dot(v, n)};

            // Seed per pixel, index 0: 1 spp, exactly as a Burst of length 1.
            double u1, u2;
            scrambled_sobol2d(0, hash_combine(pixels[i].first, pixels[i].second), u1, u2);
            Vec3 hl = sample_ggx_vndf(u1, u2, v_local, alpha);
            Vec3 hw = hl.x * t + hl.y * b + hl.z * n;

            Vec3 d = pr.d - hw * (2.0 * dot(pr.d, hw));
            if (dot(d, n) <= 0) { ++below; continue; }

            Ray br;
            br.o = pr.o + pr.d * h.t + n * eps;
            br.d = normalize(d);
            br.prepare();
            brays.push_back(br);
            bpix.push_back(pixels[i]);
        }

        std::printf("tracing %zu bounce rays at alpha=%.2f (%zu below-surface, dropped) ...\n",
                    brays.size(), alpha, below);
        Batch bo = trace_rays(bvh, mesh, brays, bpix, nthreads);

        size_t bh = 0, bn = 0;
        for (const RayRow& r : bo.rows) { bh += r.hit; bn += r.nodes; }
        size_t bd = distinct_nodes(bo.trace, bvh.nodes.size());
        std::printf("  %zu hits (%.1f%%), %.1f nodes/ray, %zu trace records (%.0f MB)\n", bh,
                    brays.empty() ? 0.0 : 100.0 * bh / brays.size(),
                    brays.empty() ? 0.0 : static_cast<double>(bn) / brays.size(), bo.trace.size(),
                    bo.trace.size() * sizeof(Record) / 1048576.0);
        std::printf("  reached %zu of %zu nodes (%.1f%% of the tree)\n", bd, bvh.nodes.size(),
                    100.0 * bd / bvh.nodes.size());

        char tag[64];
        std::snprintf(tag, sizeof(tag), "_bounce_a%03d", static_cast<int>(alpha * 100 + 0.5));
        char bhdr[1200];
        std::snprintf(bhdr, sizeof(bhdr), "%s# ray_type=bounce alpha=%.4f below_surface=%zu\n", hdr,
                      alpha, below);
        write_trace(base + tag + ".bin", bo.trace);
        write_rows(base + tag + ".csv", bo.rows, bhdr);
        std::printf("  wrote %s%s.{bin,csv}\n", base.c_str(), tag);
    }

    return 0;
}

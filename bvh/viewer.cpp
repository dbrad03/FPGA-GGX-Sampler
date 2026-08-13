// Fly around the scene, and watch what the FPGA's arithmetic costs while you do.
//
// bvh/render writes a still, which is a verification artefact: it is what
// proved the fixed-point traversal renders Sponza bit-identically to the double
// reference. This is the other half -- something to actually look at and move
// through, with the comparison live rather than in a CSV.
//
// THE FPGA IS NOT INVOLVED. Nothing here talks to a board, and the board could
// not do this yet: only the slab test exists in RTL, and there is no ray setup,
// no traversal FSM, no node cache, no Moller-Trumbore and no display path.
//
// What the H key switches is the ARITHMETIC. "FPGA" mode runs bvh/quant.hpp, a
// bit-exact software model of what hdl/axis_bvh_slab2.sv computes -- the same
// model that chose the RTL's widths, that sim/slab_model.py is checked bit-exact
// against, and that the RTL is in turn checked against over 12,488 beats. So it
// is a defensible claim about what the hardware's arithmetic PRODUCES, on a CPU,
// and it is not a hardware demo. The HUD says so.
//
// The picture does not change when you press it -- that is the measured result,
// and being able to hammer the key and watch it not change is the point -- while
// the node and triangle counters move by the measured x1.027 and x1.26.
//
// ---------------------------------------------------------------------------
// Why there is a preview mode
// ---------------------------------------------------------------------------
//
// Sponza's atrium is lit only through its open roof and the material is
// specular, so a path only collects light when it ESCAPES. At one sample per
// pixel that is nearly black -- measured, not guessed: `--spp 1 --depth 0`
// renders an almost entirely dark frame. A path-traced viewer would therefore
// show you nothing while you were moving, which is exactly when you need to
// see the geometry.
//
// So moving uses a preview shading mode -- primary hit, one sun shadow ray, one
// ambient-occlusion ray -- which is readable instantly and costs three rays per
// pixel. Standing still switches to progressive path tracing and accumulates
// until the image converges. Both modes traverse through whichever arithmetic
// is selected, so the comparison is live in either.
//
// ---------------------------------------------------------------------------
// The frame source is deliberately a seam
// ---------------------------------------------------------------------------
//
// `render_tile()` is the only thing that knows how pixels get made. Today there
// are two implementations behind one switch: the double reference and the
// quantized traversal. A third -- ship the camera to the PL, let the traversal
// units render into DDR, pull the frame back over the S2MM path that already
// works -- would land here without touching the camera, the accumulation, the
// input handling or the HUD.
//
// That is not speculative framing. docs/BVH_CACHE_STUDY.md §4a measures
// 848x480p30 with primary rays only as reachable on the three units that fit,
// which is this viewer's preview mode at this viewer's resolution.
//
//   make -C bvh viewer          # needs SDL2; plain `make` does not
//   bvh/viewer --scene bvh/assets/sponza.obj --camera interior

#include <SDL2/SDL.h>

#include <atomic>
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

// A tone-map + gamma lookup, because std::pow three times per pixel is 12.3 ms
// a frame at 640x360 -- measured, and 14% of the frame before any of it was
// spent on rays. ACES maps into [0,1] cheaply, so only the gamma needs the
// table. write_ppm() keeps the exact pow: a saved image is not a hot path.
struct SrgbLut {
    static constexpr int N = 4096;
    uint8_t t[N];
    SrgbLut() {
        for (int i = 0; i < N; ++i) {
            double v = std::pow(double(i) / (N - 1), 1.0 / 2.2);
            int b = int(v * 255.0 + 0.5);
            t[i] = uint8_t(b < 0 ? 0 : (b > 255 ? 255 : b));
        }
    }
    uint8_t operator()(double linear, double exposure) const {
        double a = aces(linear * exposure);          // already clamped to [0,1]
        int i = int(a * (N - 1) + 0.5);
        return t[i < 0 ? 0 : (i >= N ? N - 1 : i)];
    }
};

// ---------------------------------------------------------------------------
// A fly camera, as opposed to bvh/rays.hpp's framed one
// ---------------------------------------------------------------------------

struct FlyCamera {
    Vec3 eye{0, 0, 0};
    double yaw = 0.0;     // radians, about +Y
    double pitch = 0.0;   // radians, clamped away from straight up/down
    double fov_deg = 60.0;

    Vec3 forward() const {
        return normalize(Vec3{std::cos(pitch) * std::sin(yaw), std::sin(pitch),
                              -std::cos(pitch) * std::cos(yaw)});
    }

    // Same construction bvh/rays.hpp's Camera uses, so a frame from here and a
    // frame from bvh/render are the same picture given the same pose.
    void basis(int w, int h, Vec3& f, Vec3& r, Vec3& u) const {
        f = forward();
        r = normalize(cross(f, Vec3{0, 1, 0}));
        u = cross(r, f);
        double aspect = double(w) / double(h);
        double tan_half = std::tan(fov_deg * 3.14159265358979323846 / 360.0);
        r = r * (tan_half * aspect);
        u = u * tan_half;
    }

    Ray generate(int px, int py, int w, int h, double jx, double jy) const {
        Vec3 f, r, u;
        basis(w, h, f, r, u);
        double a = (px + jx) / w * 2.0 - 1.0;
        double b = 1.0 - (py + jy) / h * 2.0;
        Ray ray;
        ray.o = eye;
        ray.d = normalize(f + r * a + u * b);
        ray.prepare();
        return ray;
    }
};

// ---------------------------------------------------------------------------

struct Scene {
    Mesh mesh;
    BVH bvh;
    QuantScene qs;
    Sky sky;
    Material mat;
    double diag = 1.0;
};

struct FrameStats {
    std::atomic<uint64_t> nodes{0};
    std::atomic<uint64_t> tris{0};
    std::atomic<uint64_t> rays{0};
    void reset() { nodes = 0; tris = 0; rays = 0; }
};

// The seam. Everything above the traversal call is shared, so adding an FPGA
// backend means adding a case here and nothing else.
inline Hit trace_one(const Scene& sc, const Ray& r, bool hardware, RayStats& rs) {
    return hardware ? intersect_bvh_q(sc.bvh, sc.mesh, sc.qs, r, rs)
                    : intersect_bvh(sc.bvh, sc.mesh, r, rs);
}

// --- preview shading: readable in one sample -------------------------------
//
// Primary hit, one sun shadow ray, one ambient-occlusion ray. Not an estimator
// of anything -- it is a picture to navigate by, and it is labelled PREVIEW in
// the title bar so it cannot be mistaken for a render.
inline Vec3 shade_preview(const Scene& sc, const Ray& primary, bool hardware,
                          uint32_t px, uint32_t py, uint32_t frame, bool want_ao,
                          RayStats& rs) {
    Hit hit = trace_one(sc, primary, hardware, rs);
    if (!hit.valid()) return sc.sky.sky_only(primary.d);

    Vec3 p = primary.o + primary.d * hit.t;
    Vec3 n = face_forward(triangle_normal(sc.mesh.tris[hit.prim]), primary.d);
    double eps = 1e-5 * sc.diag;

    // Direct sun, hard shadow.
    double sun = 0.0;
    double n_dot_l = dot(n, sc.sky.sun_dir);
    if (n_dot_l > 0.0) {
        Ray s;
        s.o = p + n * eps;
        s.d = sc.sky.sun_dir;
        s.prepare();
        if (!trace_one(sc, s, hardware, rs).valid()) sun = n_dot_l;
    }

    // One cosine-weighted ambient-occlusion ray, so surfaces have depth rather
    // than reading as flat shading. Dropped while the camera is actually
    // moving: it is a third of the ray budget, and nobody is studying contact
    // shadows mid-flight.
    if (!want_ao) {
        Vec3 flat = sc.sky.sky_only(n);
        return sc.mat.albedo * (flat + sc.sky.sun_colour * (sun * 0.06));
    }
    double u1, u2;
    scrambled_sobol2d(frame, hash_combine(px, py, 0x9E3779B9u), u1, u2);
    Vec3 t, b;
    onb(n, t, b);
    double r_ = std::sqrt(u1), phi = 2.0 * 3.14159265358979323846 * u2;
    Vec3 d = normalize(t * (r_ * std::cos(phi)) + b * (r_ * std::sin(phi)) +
                       n * std::sqrt(std::max(0.0, 1.0 - u1)));
    Ray ao;
    ao.o = p + n * eps;
    ao.d = d;
    ao.prepare();
    double vis = trace_one(sc, ao, hardware, rs).valid() ? 0.0 : 1.0;

    Vec3 ambient = sc.sky.sky_only(n) * (0.25 + 0.75 * vis);
    return sc.mat.albedo * (ambient + sc.sky.sun_colour * (sun * 0.06));
}

// --- the real thing: one path-traced sample --------------------------------
//
// Identical in substance to bvh/render.cpp's trace_path, including the
// sun next-event estimation and the sky-by-BSDF-sampling split.
inline Vec3 shade_path(const Scene& sc, Ray ray, bool hardware, uint32_t px, uint32_t py,
                       uint32_t sample_index, int depth, RayStats& rs) {
    Vec3 radiance{0, 0, 0};
    Vec3 throughput{1, 1, 1};
    double eps = 1e-5 * sc.diag;

    for (int bounce = 0; bounce <= depth; ++bounce) {
        Hit hit = trace_one(sc, ray, hardware, rs);
        if (!hit.valid()) {
            radiance = radiance + throughput * sc.sky.sky_only(ray.d);
            break;
        }

        Vec3 p = ray.o + ray.d * hit.t;
        Vec3 n = face_forward(triangle_normal(sc.mesh.tris[hit.prim]), ray.d);
        Vec3 t, b;
        onb(n, t, b);
        Vec3 v = -ray.d;
        Vec3 v_local{dot(v, t), dot(v, b), dot(v, n)};
        if (v_local.z <= 0.0) break;

        // Next-event estimation on the sun; BSDF sampling carries the sky.
        {
            double s1, s2;
            scrambled_sobol2d(sample_index,
                              hash_combine(px, py, uint32_t(bounce) * 0x85EBCA6Bu +
                                                   0x27D4EB2Fu), s1, s2);
            Vec3 l_sun = sc.sky.sample_sun(s1, s2);
            double n_dot_l = dot(l_sun, n);
            if (n_dot_l > 0.0) {
                double f = ggx_brdf(n, v, l_sun, sc.mat);
                if (f > 0.0) {
                    Ray s;
                    s.o = p + n * eps;
                    s.d = l_sun;
                    s.prepare();
                    if (!trace_one(sc, s, hardware, rs).valid()) {
                        radiance = radiance + throughput * sc.mat.albedo * sc.sky.sun_colour *
                                              (f * n_dot_l / sc.sky.sun_pdf());
                    }
                }
            }
        }

        double u1, u2;
        scrambled_sobol2d(sample_index,
                          hash_combine(px, py, uint32_t(bounce) * 0x9E3779B9u), u1, u2);
        Vec3 h_local = sample_ggx_vndf(u1, u2, v_local, sc.mat.alpha);
        Vec3 h = h_local.x * t + h_local.y * b + h_local.z * n;

        Vec3 l = ray.d - h * (2.0 * dot(ray.d, h));
        double n_dot_l = dot(l, n);
        if (n_dot_l <= 0.0) break;

        throughput = throughput * sc.mat.albedo *
                     (smith_g1(n_dot_l, sc.mat.alpha) *
                      fresnel_schlick(sc.mat.f0, std::max(0.0, dot(v, h))));
        if (throughput.x + throughput.y + throughput.z < 1e-4) break;

        ray.o = p + n * eps;
        ray.d = normalize(l);
        ray.prepare();
    }
    return radiance;
}

// ---------------------------------------------------------------------------

template <typename F>
inline void parallel_rows(int h, unsigned nthreads, F&& body) {
    if (nthreads < 1) nthreads = 1;
    std::vector<std::thread> pool;
    std::atomic<int> next{0};
    for (unsigned t = 0; t < nthreads; ++t) {
        pool.emplace_back([&] {
            for (;;) {
                int y = next.fetch_add(1);
                if (y >= h) return;
                body(y);
            }
        });
    }
    for (std::thread& th : pool) th.join();
}

static void usage() {
    std::printf(
        "usage: viewer --scene FILE.obj [options]\n"
        "  --camera exterior|interior   starting pose (default exterior)\n"
        "  --width N --height N         window size (default 960 540)\n"
        "  --alpha A                    GGX roughness (default 0.35)\n"
        "  --depth N                    bounces in path mode (default 3)\n"
        "  --exposure E                 (default 0.5)\n"
        "  --leaf N                     max primitives per leaf (default 4)\n"
        "  --threads N                  default: hardware concurrency\n"
        "  --preview-scale N            trace at 1/N res while moving (default 2)\n"
        "  --frames N                   render N frames, save the last, exit\n"
        "                               (headless check: SDL_VIDEODRIVER=dummy)\n"
        "  --save PATH                  where --frames writes (default bvh/out/viewer.ppm)\n"
        "  --hardware                   start in FPGA-arithmetic mode\n"
        "  --path                       start in path-traced mode\n"
        "\n"
        "  WASD / mouse   fly and look        SHIFT  move faster\n"
        "  Q / E          down / up           H      reference <-> FPGA arithmetic\n"
        "  P              preview <-> path traced\n"
        "  TAB            release / capture the mouse\n"
        "  F              save the current frame to bvh/out/viewer_NNN.ppm\n"
        "  ESC            quit\n");
}

int main(int argc, char** argv) {
    std::string scene, camera_mode = "exterior", save_path = "bvh/out/viewer.ppm";
    int frames_limit = 0, preview_scale = 2;
    bool start_hardware = false, start_path = false;
    int width = 960, height = 540, leaf = 4, depth = 3;
    double alpha = 0.35, exposure = 0.5;
    unsigned nthreads = std::thread::hardware_concurrency();
    if (nthreads == 0) nthreads = 4;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--scene") scene = next();
        else if (a == "--camera") camera_mode = next();
        else if (a == "--width") width = std::atoi(next());
        else if (a == "--height") height = std::atoi(next());
        else if (a == "--alpha") alpha = std::atof(next());
        else if (a == "--depth") depth = std::atoi(next());
        else if (a == "--exposure") exposure = std::atof(next());
        else if (a == "--leaf") leaf = std::atoi(next());
        else if (a == "--threads") nthreads = std::atoi(next());
        else if (a == "--preview-scale") preview_scale = std::atoi(next());
        else if (a == "--frames") frames_limit = std::atoi(next());
        else if (a == "--save") save_path = next();
        else if (a == "--hardware") start_hardware = true;
        else if (a == "--path") start_path = true;
        else { usage(); return 2; }
    }
    if (scene.empty()) { usage(); return 2; }

    Scene sc;
    std::string err;
    if (!load_obj(scene.c_str(), sc.mesh, &err)) {
        std::fprintf(stderr, "error: %s\n", err.c_str());
        return 1;
    }
    std::printf("scene: %zu triangles\n", sc.mesh.tris.size());
    sc.bvh = build_bvh(sc.mesh, uint32_t(leaf));
    sc.qs = quantize_scene(sc.bvh, sc.mesh, QuantFormat{});
    sc.mat.alpha = alpha;
    sc.diag = length(sc.mesh.hi - sc.mesh.lo);
    std::printf("bvh: %zu nodes; hardware format coord_w=%d invd_int=%d\n",
                sc.bvh.stats.nodes, sc.qs.fmt.coord_w, sc.qs.fmt.invd_int);

    // Start from the same pose bvh/render would frame, then hand control over.
    Camera framed = make_camera(sc.mesh, camera_mode, width, height, 60.0, nullptr, nullptr);
    FlyCamera cam;
    cam.eye = framed.eye;
    cam.yaw = std::atan2(framed.forward.x, -framed.forward.z);
    cam.pitch = std::asin(std::max(-1.0, std::min(1.0, framed.forward.y)));

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    SDL_Window* win = SDL_CreateWindow("bvh viewer", SDL_WINDOWPOS_CENTERED,
                                       SDL_WINDOWPOS_CENTERED, width, height, 0);
    SDL_Renderer* ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED);
    SDL_Texture* tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888,
                                         SDL_TEXTUREACCESS_STREAMING, width, height);
    // While the camera moves, trace at 1/scale resolution and upscale on blit.
    // Four times fewer rays for a preview nobody is inspecting closely, which is
    // the single biggest lever here: tracing is ~86% of the frame.
    std::vector<Vec3> accum(size_t(width) * height, Vec3{0, 0, 0});
    std::vector<uint32_t> pixels(size_t(width) * height, 0);
    const SrgbLut srgb;
    uint32_t accum_spp = 0;
    uint32_t frame_id = 0;
    bool hardware = start_hardware, path_mode = start_path;
    // --frames drives the loop headlessly, so there is no window to capture
    // the pointer into.
    bool mouse_captured = (frames_limit == 0);
    bool running = true;
    SDL_SetRelativeMouseMode(mouse_captured ? SDL_TRUE : SDL_FALSE);
    int saved = 0;
    FrameStats fs;

    // How far a step moves. Scene-relative, because Sponza is thousands of
    // units across and the bunny is a fraction of one.
    double speed = 0.012 * sc.diag;

    uint64_t last_title = SDL_GetTicks64();
    double fps = 0.0;

    while (running) {
        uint64_t t0 = SDL_GetTicks64();
        bool moved = false;

        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = false;
            else if (e.type == SDL_MOUSEMOTION && mouse_captured) {
                cam.yaw += e.motion.xrel * 0.0022;
                cam.pitch -= e.motion.yrel * 0.0022;
                const double lim = 1.5533;   // just short of straight up/down
                if (cam.pitch > lim) cam.pitch = lim;
                if (cam.pitch < -lim) cam.pitch = -lim;
                if (e.motion.xrel || e.motion.yrel) moved = true;
            } else if (e.type == SDL_KEYDOWN) {
                switch (e.key.keysym.sym) {
                    case SDLK_ESCAPE: running = false; break;
                    case SDLK_h: hardware = !hardware; moved = true; break;
                    case SDLK_p: path_mode = !path_mode; moved = true; break;
                    case SDLK_TAB:
                        mouse_captured = !mouse_captured;
                        SDL_SetRelativeMouseMode(mouse_captured ? SDL_TRUE : SDL_FALSE);
                        break;
                    case SDLK_f: {
                        char path[256];
                        std::snprintf(path, sizeof(path), "bvh/out/viewer_%03d.ppm", saved++);
                        std::vector<Vec3> img(accum.size());
                        double inv = accum_spp ? 1.0 / accum_spp : 1.0;
                        for (size_t i = 0; i < accum.size(); ++i) img[i] = accum[i] * inv;
                        if (write_ppm(path, width, height, img, exposure))
                            std::printf("wrote %s (%u spp, %s)\n", path, accum_spp,
                                        hardware ? "hardware" : "reference");
                        break;
                    }
                    default: break;
                }
            }
        }

        const Uint8* key = SDL_GetKeyboardState(nullptr);
        double step = speed * (key[SDL_SCANCODE_LSHIFT] ? 5.0 : 1.0);
        Vec3 f = cam.forward();
        Vec3 r = normalize(cross(f, Vec3{0, 1, 0}));
        Vec3 delta{0, 0, 0};
        if (key[SDL_SCANCODE_W]) delta = delta + f;
        if (key[SDL_SCANCODE_S]) delta = delta - f;
        if (key[SDL_SCANCODE_D]) delta = delta + r;
        if (key[SDL_SCANCODE_A]) delta = delta - r;
        if (key[SDL_SCANCODE_E]) delta = delta + Vec3{0, 1, 0};
        if (key[SDL_SCANCODE_Q]) delta = delta - Vec3{0, 1, 0};
        if (length(delta) > 0.0) {
            cam.eye = cam.eye + normalize(delta) * step;
            moved = true;
        }

        // Any change of pose, mode or arithmetic invalidates the accumulation.
        // Accumulating across a toggle would silently average two different
        // images, which is the one thing this viewer must not do.
        if (moved) {
            accum_spp = 0;
            std::fill(accum.begin(), accum.end(), Vec3{0, 0, 0});
        }

        fs.reset();
        const bool preview = !path_mode || moved;
        const uint32_t sample_index = accum_spp;

        // Moving: coarse and cheap. Still: full resolution, and in path mode
        // accumulating. The scale only ever applies to preview frames, so a
        // converging image is never built from upscaled samples.
        const int scale = (preview && moved) ? preview_scale : 1;
        const int rw = (width + scale - 1) / scale;
        const int rh = (height + scale - 1) / scale;
        const bool want_ao = !moved;

        parallel_rows(rh, nthreads, [&](int ry) {
            RayStats rs;
            for (int rx = 0; rx < rw; ++rx) {
                int x = rx * scale, y = ry * scale;
                double jx = 0.5, jy = 0.5;
                if (!preview) {
                    scrambled_sobol2d(sample_index,
                                      hash_combine(uint32_t(x), uint32_t(y), 0xA511E9B3u),
                                      jx, jy);
                }
                Ray ray = cam.generate(x, y, width, height, jx, jy);
                Vec3 c = preview
                    ? shade_preview(sc, ray, hardware, uint32_t(x), uint32_t(y), frame_id,
                                    want_ao, rs)
                    : shade_path(sc, ray, hardware, uint32_t(x), uint32_t(y),
                                 sample_index, depth, rs);
                if (scale == 1) {
                    size_t i = size_t(y) * width + x;
                    if (preview) accum[i] = c;
                    else accum[i] = accum[i] + c;
                } else {
                    // Splat the coarse sample over its block; the next still
                    // frame overwrites it at full resolution.
                    for (int dy = 0; dy < scale && y + dy < height; ++dy)
                        for (int dx = 0; dx < scale && x + dx < width; ++dx)
                            accum[size_t(y + dy) * width + x + dx] = c;
                }
            }
            fs.nodes += rs.nodes;
            fs.tris += rs.tri_tests;
            fs.rays += uint64_t(rw);
        });

        if (preview) accum_spp = 1;
        else accum_spp++;

        double inv = 1.0 / double(accum_spp);
        parallel_rows(height, nthreads, [&](int y) {
            for (int x = 0; x < width; ++x) {
                size_t i = size_t(y) * width + x;
                Vec3 c = accum[i] * inv;
                pixels[i] = (uint32_t(0xFF) << 24) |
                            (uint32_t(srgb(c.x, exposure)) << 16) |
                            (uint32_t(srgb(c.y, exposure)) << 8) |
                            uint32_t(srgb(c.z, exposure));
            }
        });
        SDL_UpdateTexture(tex, nullptr, pixels.data(), width * int(sizeof(uint32_t)));
        SDL_RenderCopy(ren, tex, nullptr, nullptr);
        SDL_RenderPresent(ren);

        frame_id++;
        if (frames_limit && int(frame_id) >= frames_limit) {
            std::vector<Vec3> img(accum.size());
            double s_inv = accum_spp ? 1.0 / accum_spp : 1.0;
            for (size_t i = 0; i < accum.size(); ++i) img[i] = accum[i] * s_inv;
            if (!write_ppm(save_path, width, height, img, exposure)) {
                std::fprintf(stderr, "error: cannot write %s\n", save_path.c_str());
                return 1;
            }
            std::printf("%s: %u frames, %u spp, %s, %s, %.1f node fetches/ray\n",
                        save_path.c_str(), frame_id, accum_spp,
                        hardware ? "hardware" : "reference",
                        preview ? "preview" : "path traced",
                        double(fs.nodes.load()) /
                            double(fs.rays.load() ? fs.rays.load() : 1));
            running = false;
        }
        uint64_t dt = SDL_GetTicks64() - t0;
        fps = dt ? 1000.0 / double(dt) : 999.0;

        // The HUD is the window title: no font dependency, and SDL2 is already
        // one dependency more than the rest of bvh/ has.
        if (SDL_GetTicks64() - last_title > 200) {
            last_title = SDL_GetTicks64();
            uint64_t rays = fs.rays.load() ? fs.rays.load() : 1;
            char title[320];
            std::snprintf(title, sizeof(title),
                          "bvh viewer  |  %s  |  %s  |  %.1f fps  |  %.1f node fetches/ray  "
                          "|  %.2f tri tests/ray  |  %u spp%s",
                          hardware ? "FPGA arithmetic (CPU model) [H]"
                                   : "double reference [H]",
                          preview ? "PREVIEW [P]" : "path traced [P]", fps,
                          double(fs.nodes.load()) / double(rays),
                          double(fs.tris.load()) / double(rays),
                          accum_spp, preview ? "" : " accumulating");
            SDL_SetWindowTitle(win, title);
        }
    }

    SDL_DestroyTexture(tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}

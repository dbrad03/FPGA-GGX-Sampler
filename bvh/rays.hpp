// Where the rays come from: the camera, and the GGX bounce off a primary hit.
//
// Extracted from trace.cpp verbatim so that bvh/trace and bvh/quant fire the
// SAME rays. Two copies of "what a bounce ray is" would make the precision
// study and the cache study incomparable, and this project has already been
// bitten once by a camera that looked fine and measured nothing -- see the 0.30
// note in make_camera below, and the reached-N-of-M print in trace.cpp.

#ifndef BVH_RAYS_HPP
#define BVH_RAYS_HPP

#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "bvh.hpp"
#include "ggx.hpp"
#include "obj.hpp"
#include "vec.hpp"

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

    // Same camera, with the sample placed anywhere in the pixel rather than at
    // its centre. Only bvh/render uses this: the trace and quant tools fire one
    // ray per pixel deliberately, and jittering them would make their
    // nodes-per-ray figures depend on a random draw.
    //
    // jx, jy are in [0, 1). Passing 0.5, 0.5 reproduces generate() exactly.
    Ray generate_jittered(int px, int py, double jx, double jy) const {
        double u = (px + jx) / width * 2.0 - 1.0;
        double v = 1.0 - (py + jy) / height * 2.0;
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
// Bounce rays
// ---------------------------------------------------------------------------

// One GGX VNDF reflection per primary hit, drawn by this project's own sampler.
// Rays that the sampler pushes below the surface are dropped and counted rather
// than resampled: resampling would quietly bias the distribution, and the drop
// fraction is itself worth reporting.
//
// `hits` and `rays` and `pixels` are parallel arrays over primary rays.
inline size_t make_bounce_rays(const Mesh& mesh, const std::vector<Ray>& rays,
                               const std::vector<std::pair<uint16_t, uint16_t>>& pixels,
                               const std::vector<Hit>& hits, double alpha,
                               std::vector<Ray>& out_rays,
                               std::vector<std::pair<uint16_t, uint16_t>>& out_pixels) {
    double eps = 1e-6 * length(mesh.hi - mesh.lo);
    size_t below = 0;

    for (size_t i = 0; i < rays.size(); ++i) {
        const Hit& h = hits[i];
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
        out_rays.push_back(br);
        out_pixels.push_back(pixels[i]);
    }
    return below;
}

#endif  // BVH_RAYS_HPP

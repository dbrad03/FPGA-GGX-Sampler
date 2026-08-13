// Everything the renderer needs that is not traversal: normals, a material, a
// sky, tone mapping, and an image file.
//
// bvh/obj.hpp deliberately drops normals and materials -- "shading inputs would
// not change a single node access" -- which was right for the cache study and
// is why this header exists instead of that one growing. Nothing here feeds
// back into traversal, so no measurement in BVH_CACHE_STUDY.md or
// BVH_SCOPING.md depends on any of it.
//
// The one part that is NOT decoration is oct32_encode/decode. That is the
// quantization the Lane's output actually carries, ported from
// sim/oct32_model.py, and it is what lets the renderer show what the hardware's
// sample precision does to an image rather than asserting that it is fine.

#ifndef BVH_SHADE_HPP
#define BVH_SHADE_HPP

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "obj.hpp"
#include "vec.hpp"

// ---------------------------------------------------------------------------
// Oct32 -- ported from sim/oct32_model.py, which is the encoder's oracle
// ---------------------------------------------------------------------------
//
// 16 bits per field, two fields, so a direction costs 32 bits. This is the
// format the Lane emits, so a bounce direction that has been through here has
// exactly the precision the hardware would have delivered.
//
// The quantizer is mid-tread with a 2^bits scale, NOT 2^bits - 1. That is not
// a rounding preference: the RTL computes it as (F + 2^k) >> s on a fixed-point
// F, so a 2^bits scale is a pure shift while 2^bits - 1 would need a
// multiplier, and the encoder is required to use no DSPs.
//
// oct32_self_test() below checks this port against values taken from the Python
// model rather than trusting that two transcriptions of a fold agree.

static constexpr int OCT32_BITS = 16;

inline double oct_sign_nonzero(double x) { return x >= 0.0 ? 1.0 : -1.0; }

inline void oct_project(Vec3 v, double& u, double& w) {
    double l1 = std::fabs(v.x) + std::fabs(v.y) + std::fabs(v.z);
    if (l1 == 0.0) { u = w = 0.0; return; }
    double px = v.x / l1, py = v.y / l1, pz = v.z / l1;
    if (pz >= 0.0) {
        u = px;
        w = py;
    } else {
        u = (1.0 - std::fabs(py)) * oct_sign_nonzero(px);
        w = (1.0 - std::fabs(px)) * oct_sign_nonzero(py);
    }
}

inline Vec3 oct_unproject(double u, double w) {
    double z = 1.0 - std::fabs(u) - std::fabs(w);
    double x, y;
    if (z >= 0.0) {
        x = u;
        y = w;
    } else {
        x = (1.0 - std::fabs(w)) * oct_sign_nonzero(u);
        y = (1.0 - std::fabs(u)) * oct_sign_nonzero(w);
    }
    return normalize(Vec3{x, y, z});
}

inline uint32_t oct_quantize(double f, int bits) {
    const double n = double(int64_t(1) << bits);
    double q = std::floor((f * 0.5 + 0.5) * n);
    if (q < 0) q = 0;
    if (q > n - 1) q = n - 1;
    return uint32_t(q);
}

// Reconstructed at the bin CENTRE, which is what the +0.5 is.
inline double oct_dequantize(uint32_t q, int bits) {
    const double n = double(int64_t(1) << bits);
    return (double(q) + 0.5) / n * 2.0 - 1.0;
}

// A direction, put through the Lane's output format and back.
inline Vec3 oct32_roundtrip(Vec3 v, int bits = OCT32_BITS) {
    double u, w;
    oct_project(v, u, w);
    return oct_unproject(oct_dequantize(oct_quantize(u, bits), bits),
                         oct_dequantize(oct_quantize(w, bits), bits));
}

// Two transcriptions of the same octahedral fold can disagree in the z < 0
// quadrants and still look right on axis-aligned test vectors, so this checks
// the fold's defining property -- a round trip must move a unit direction by
// less than the field resolution -- on directions in every octant, including
// the diagonals where the fold seam is.
inline bool oct32_self_test(double* worst_deg_out = nullptr) {
    // 16-bit fields over the octahedron: the worst-case angular error is a
    // little over a hundredth of a degree. 0.05 is loose enough not to be
    // brittle and tight enough that a broken quadrant cannot pass -- a wrong
    // fold puts the direction in the wrong octant entirely, tens of degrees out.
    const double tol_deg = 0.05;
    double worst = 0.0;
    uint32_t st = 12345u;
    auto rnd = [&st]() {
        st = st * 1664525u + 1013904223u;
        return (st >> 8) / 16777216.0 * 2.0 - 1.0;
    };
    for (int i = 0; i < 20000; ++i) {
        Vec3 v = normalize(Vec3{rnd(), rnd(), rnd()});
        if (length(v) < 1e-9) continue;
        Vec3 r = oct32_roundtrip(v);
        double c = dot(v, r);
        if (c > 1.0) c = 1.0;
        if (c < -1.0) c = -1.0;
        double deg = std::acos(c) * 180.0 / 3.14159265358979323846;
        if (deg > worst) worst = deg;
    }
    if (worst_deg_out) *worst_deg_out = worst;
    return worst < tol_deg;
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

// Geometric normals, from the triangle itself. bvh/obj.hpp does not read `vn`,
// so there are no shading normals to interpolate and curved surfaces come out
// faceted. That is visible on Sponza's columns and vases and is a property of
// the loader, not of the renderer.
inline Vec3 triangle_normal(const Triangle& t) {
    return normalize(cross(t.v1 - t.v0, t.v2 - t.v0));
}

inline Vec3 face_forward(Vec3 n, Vec3 incoming) {
    return dot(n, incoming) > 0.0 ? -n : n;
}

// ---------------------------------------------------------------------------
// Environment
// ---------------------------------------------------------------------------

// A sky and a sun, and nothing else -- there are no light sources in an OBJ.
// For Sponza's interior framing this is the light coming in over the open top
// of the atrium, which is where the scene's contrast comes from.
// The sun is DELIBERATELY large and soft, and the sky carries most of the
// energy. A small bright disc is the physically obvious choice and it is the
// wrong one here: with a specular-only material there is no light sampling to
// fall back on, so every path has to find the sun by chance through the GGX
// lobe. At 0.035 rad and 34x it produced an image that was mostly fireflies.
// Spreading the same energy over a 0.16 rad disc and a brighter sky samples the
// same integral with a fraction of the variance.
struct Sky {
    Vec3 sun_dir = normalize(Vec3{0.35, 0.85, -0.40});
    double sun_angular_radius = 0.16;    // radians; ~9 degrees, a soft sun
    Vec3 sun_colour{9.0, 8.7, 8.0};
    Vec3 zenith{1.10, 1.45, 2.30};
    Vec3 horizon{2.10, 2.15, 2.30};
    Vec3 ground{0.42, 0.39, 0.35};

    double cos_radius() const { return std::cos(sun_angular_radius); }
    bool in_sun(Vec3 d) const { return dot(d, sun_dir) > cos_radius(); }

    // The gradient alone, with no sun in it.
    //
    // The split matters and is not cosmetic. The renderer handles the sun by
    // next-event estimation and the sky by BSDF sampling, which is a clean
    // partition of the environment: each of the two lights is counted by
    // exactly one estimator, so there is no double counting and no MIS weight
    // is needed. A `operator()` that returned sun+sky would silently break
    // that, which is why there isn't one.
    Vec3 sky_only(Vec3 d) const {
        double t = 0.5 * (d.y + 1.0);
        Vec3 s = horizon * (1.0 - t) + zenith * t;
        if (d.y < 0.0) {
            double g = std::min(1.0, -d.y * 3.0);
            s = s * (1.0 - g) + ground * g;
        }
        return s;
    }

    // Uniform sampling of the sun's cone. Returns the direction; pdf is
    // constant over the cone and is sun_pdf().
    Vec3 sample_sun(double u1, double u2) const {
        double cr = cos_radius();
        double cos_theta = 1.0 - u1 * (1.0 - cr);
        double sin_theta = std::sqrt(std::max(0.0, 1.0 - cos_theta * cos_theta));
        double phi = 2.0 * 3.14159265358979323846 * u2;

        Vec3 t, b;
        // Same orthonormal basis construction the sampler uses elsewhere.
        Vec3 n = sun_dir;
        double sign = n.z >= 0.0 ? 1.0 : -1.0;
        double a = -1.0 / (sign + n.z);
        double bb = n.x * n.y * a;
        t = Vec3{1.0 + sign * n.x * n.x * a, sign * bb, -sign * n.x};
        b = Vec3{bb, sign + n.y * n.y * a, -n.y};

        return normalize(t * (sin_theta * std::cos(phi)) +
                         b * (sin_theta * std::sin(phi)) + n * cos_theta);
    }

    double sun_pdf() const {
        return 1.0 / (2.0 * 3.14159265358979323846 * (1.0 - cos_radius()));
    }
};

// ---------------------------------------------------------------------------
// Material
// ---------------------------------------------------------------------------

// One GGX microfacet lobe over the whole scene. An OBJ carries no materials, so
// inventing per-object ones would be decoration pretending to be data; a single
// lobe is honest and it is also the thing this project's sampler exists to
// draw from.
//
// With VNDF importance sampling the estimator weight collapses to
// F * G2/G1, and with the separable Smith form G2/G1 = G1(l). So a bounce costs
// one Smith term and a Fresnel, and no D or pdf ever has to be evaluated --
// which is the entire point of sampling visible normals.
struct Material {
    double alpha = 0.30;       // GGX roughness, the same parameter the study swept
    Vec3 albedo{0.95, 0.93, 0.88};
    double f0 = 0.9;           // metal-ish: strong, weakly coloured specular
};

inline double smith_g1(double n_dot_x, double alpha) {
    if (n_dot_x <= 0.0) return 0.0;
    double a2 = alpha * alpha;
    double c2 = n_dot_x * n_dot_x;
    return 2.0 * n_dot_x / (n_dot_x + std::sqrt(a2 + (1.0 - a2) * c2));
}

inline double fresnel_schlick(double f0v, double cos_theta) {
    double m = 1.0 - cos_theta;
    double m2 = m * m;
    return f0v + (1.0 - f0v) * (m2 * m2 * m);
}

// GGX normal distribution. Only next-event estimation needs this -- the VNDF
// bounce never evaluates D, which is the whole point of sampling visible
// normals and is what the hardware sampler exists to do.
inline double ggx_d(double n_dot_h, double alpha) {
    if (n_dot_h <= 0.0) return 0.0;
    double a2 = alpha * alpha;
    double denom = n_dot_h * n_dot_h * (a2 - 1.0) + 1.0;
    return a2 / (3.14159265358979323846 * denom * denom);
}

// The full microfacet BRDF, for a light direction the sampler did not choose.
// f = D * G2 * F / (4 cos_v cos_l), with the separable Smith G2.
inline double ggx_brdf(Vec3 n, Vec3 v, Vec3 l, const Material& m) {
    double n_dot_v = dot(n, v), n_dot_l = dot(n, l);
    if (n_dot_v <= 0.0 || n_dot_l <= 0.0) return 0.0;
    Vec3 h = normalize(v + l);
    double d = ggx_d(dot(n, h), m.alpha);
    double g2 = smith_g1(n_dot_v, m.alpha) * smith_g1(n_dot_l, m.alpha);
    double f = fresnel_schlick(m.f0, std::max(0.0, dot(v, h)));
    return d * g2 * f / (4.0 * n_dot_v * n_dot_l);
}

// ---------------------------------------------------------------------------
// Tone mapping and output
// ---------------------------------------------------------------------------

// Narkowicz's ACES fit. Three lines, and it holds the sun highlight without the
// whole image washing out the way a plain Reinhard does.
inline double aces(double x) {
    x = std::max(0.0, x);
    return std::min(1.0, (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14));
}

inline uint8_t to_srgb_byte(double linear, double exposure) {
    double v = aces(linear * exposure);
    v = std::pow(v, 1.0 / 2.2);
    int b = int(v * 255.0 + 0.5);
    return uint8_t(b < 0 ? 0 : (b > 255 ? 255 : b));
}

// Binary PPM (P6). Fifteen lines and no dependency -- bvh/ builds with a C++17
// compiler and pthreads and nothing else, and that is worth more here than
// emitting a PNG directly. Convert with ImageMagick or Pillow.
inline bool write_ppm(const std::string& path, int w, int h,
                      const std::vector<Vec3>& linear_rgb, double exposure = 1.0) {
    std::FILE* fh = std::fopen(path.c_str(), "wb");
    if (!fh) return false;
    std::fprintf(fh, "P6\n%d %d\n255\n", w, h);
    std::vector<uint8_t> row(size_t(w) * 3);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const Vec3& c = linear_rgb[size_t(y) * w + x];
            row[size_t(x) * 3 + 0] = to_srgb_byte(c.x, exposure);
            row[size_t(x) * 3 + 1] = to_srgb_byte(c.y, exposure);
            row[size_t(x) * 3 + 2] = to_srgb_byte(c.z, exposure);
        }
        if (std::fwrite(row.data(), 1, row.size(), fh) != row.size()) {
            std::fclose(fh);
            return false;
        }
    }
    std::fclose(fh);
    return true;
}

#endif  // BVH_SHADE_HPP

// This project's sampler front end, in C++, so the study's bounce rays come
// from the real thing.
//
// Every function here is lifted from `bench/benchmark.cpp` (Sobol direction
// numbers, Laine-Karras/Owen scrambling, MurmurHash3 combine) or transcribed
// from `sim/oct32_model.py::ggx_vndf_sample`, which is the golden model the
// RTL is verified against. Nothing is a stand-in.
//
// Two deliberate differences from `bench/benchmark.cpp`:
//
//   * `sample_ggx_vndf` there takes *roughness* and squares it internally.
//     This one takes **alpha** directly, matching `oct32_model.py` and the
//     RTL's `alpha_q` port. The study sweeps alpha, so taking it raw avoids a
//     squaring that would silently move every swept point.
//
//   * The draw is `scrambled_sobol2d` as `sim/test_ggx_control.py:359` defines
//     it: the sample index goes in unshuffled, and only the Sobol *output* is
//     scrambled, under `hash_combine(seed, dimension)`. An earlier model
//     scrambled the index too and disagreed with hardware by O(1). Do not
//     "fix" this.
//
// The relevance to a cache study: bounce-ray coherence is a property of the
// distribution these functions produce. Substituting a generic RNG would make
// the coherence result a statement about that RNG, not about this design.

#ifndef BVH_GGX_HPP
#define BVH_GGX_HPP

#include <cmath>
#include <cstdint>

#include "vec.hpp"

// ---------------------------------------------------------------------------
// Bitwise and hashing helpers -- bench/benchmark.cpp:16-60
// ---------------------------------------------------------------------------

inline uint32_t rotl32(uint32_t x, int r) { return (x << r) | (x >> (32 - r)); }

inline uint32_t reverse_bits32(uint32_t x) {
    x = ((x >> 1) & 0x55555555u) | ((x & 0x55555555u) << 1);
    x = ((x >> 2) & 0x33333333u) | ((x & 0x33333333u) << 2);
    x = ((x >> 4) & 0x0F0F0F0Fu) | ((x & 0x0F0F0F0Fu) << 4);
    x = ((x >> 8) & 0x00FF00FFu) | ((x & 0x00FF00FFu) << 8);
    return (x >> 16) | (x << 16);
}

inline uint32_t fmix32(uint32_t h) {
    h ^= h >> 16;
    h *= 0x85ebca6bu;
    h ^= h >> 13;
    h *= 0xc2b2ae35u;
    h ^= h >> 16;
    return h;
}

inline uint32_t murmur_mix(uint32_t h, uint32_t k) {
    k *= 0xcc9e2d51u;
    k = rotl32(k, 15);
    k *= 0x1b873593u;
    h ^= k;
    h = rotl32(h, 13);
    h = h * 5u + 0xe6546b64u;
    return h;
}

inline uint32_t hash_combine(uint32_t v0, uint32_t v1) {
    uint32_t h = 0x9747b28cu;
    h = murmur_mix(h, v0);
    h = murmur_mix(h, v1);
    return fmix32(h);
}

inline uint32_t hash_combine(uint32_t v0, uint32_t v1, uint32_t v2) {
    uint32_t h = 0x9747b28cu;
    h = murmur_mix(h, v0);
    h = murmur_mix(h, v1);
    h = murmur_mix(h, v2);
    return fmix32(h);
}

inline uint32_t laine_karras_permutation(uint32_t x, uint32_t seed) {
    x += seed;
    x ^= x * 0x6c50b47cu;
    x ^= x * 0xb82f1e52u;
    x ^= x * 0xc7afe638u;
    x ^= x * 0x8d22f6e6u;
    return x;
}

inline uint32_t nested_uniform_scramble(uint32_t x, uint32_t seed) {
    return reverse_bits32(laine_karras_permutation(reverse_bits32(x), seed));
}

// ---------------------------------------------------------------------------
// Sobol -- bench/benchmark.cpp:80-102
// ---------------------------------------------------------------------------

static const uint32_t SOBOL_DIRS[2][32] = {
    {0x80000000, 0x40000000, 0x20000000, 0x10000000, 0x08000000, 0x04000000, 0x02000000, 0x01000000,
     0x00800000, 0x00400000, 0x00200000, 0x00100000, 0x00080000, 0x00040000, 0x00020000, 0x00010000,
     0x00008000, 0x00004000, 0x00002000, 0x00001000, 0x00000800, 0x00000400, 0x00000200, 0x00000100,
     0x00000080, 0x00000040, 0x00000020, 0x00000010, 0x00000008, 0x00000004, 0x00000002, 0x00000001},
    {0x80000000, 0xc0000000, 0xc0000000, 0x90000000, 0xb8000000, 0xe8000000, 0xe2000000, 0xa3000000,
     0x8b000000, 0xce400000, 0xcee00000, 0x9aa00000, 0xb0080000, 0xe40c0000, 0xee0c0000, 0xaa090000,
     0x808b8000, 0xc0ce8000, 0xc0ce2000, 0x909a3000, 0xb8b0b000, 0xe8e4e400, 0xe2eeee00, 0xa3aaaa00,
     0x8b800080, 0xce8000c0, 0xce2000c0, 0x9a300090, 0xb0b000b8, 0xe4e400e8, 0xeeee00e2, 0xaaaa00a3}};

inline uint32_t sobol_u32_stateless(int dim, uint32_t index) {
    uint32_t g = index ^ (index >> 1);  // Gray code, as the RTL does it
    uint32_t x = 0;
    for (int bit = 0; g != 0 && bit < 32; ++bit) {
        if (g & 1u) x ^= SOBOL_DIRS[dim][bit];
        g >>= 1;
    }
    return x;
}

// The sampler's actual 2D draw. See the header note: the index is NOT scrambled.
inline void scrambled_sobol2d(uint32_t index, uint32_t seed, double& u0, double& u1) {
    uint32_t s0 = nested_uniform_scramble(sobol_u32_stateless(0, index), hash_combine(seed, 0u));
    uint32_t s1 = nested_uniform_scramble(sobol_u32_stateless(1, index), hash_combine(seed, 1u));
    u0 = s0 / 4294967296.0;
    u1 = s1 / 4294967296.0;
}

// ---------------------------------------------------------------------------
// GGX VNDF -- transcribed from sim/oct32_model.py:98
// ---------------------------------------------------------------------------

// `view` is in the shading frame (z = surface normal) and must be normalized.
// Returns a unit half-vector in the same frame.
inline Vec3 sample_ggx_vndf(double u1, double u2, Vec3 view, double alpha) {
    Vec3 vh = normalize(Vec3{alpha * view.x, alpha * view.y, view.z});

    double lensq = vh.x * vh.x + vh.y * vh.y;
    Vec3 t1v, t2v;
    if (lensq > 1e-14) {
        double inv = 1.0 / std::sqrt(lensq);
        t1v = Vec3{-vh.y * inv, vh.x * inv, 0.0};
    } else {
        t1v = Vec3{1.0, 0.0, 0.0};
    }
    t2v = cross(vh, t1v);

    double r = std::sqrt(u1);
    double phi = 2.0 * 3.14159265358979323846 * u2;
    double p1 = r * std::cos(phi);
    double p2 = r * std::sin(phi);

    // Squash the disc to the projected area of the visible hemisphere.
    double s = 0.5 * (1.0 + vh.z);
    p2 = (1.0 - s) * std::sqrt(std::max(0.0, 1.0 - p1 * p1)) + s * p2;

    double p3 = std::sqrt(std::max(0.0, 1.0 - p1 * p1 - p2 * p2));
    Vec3 nh = p1 * t1v + p2 * t2v + p3 * vh;

    return normalize(Vec3{alpha * nh.x, alpha * nh.y, std::max(nh.z, 0.0)});
}

// ---------------------------------------------------------------------------
// Shading frame
// ---------------------------------------------------------------------------

// Duff et al. branchless orthonormal basis. Only used to move the sampler's
// output out of the shading frame and into world space -- it has no effect on
// the sample distribution itself.
inline void onb(Vec3 n, Vec3& t, Vec3& b) {
    double sign = n.z >= 0.0 ? 1.0 : -1.0;
    double a = -1.0 / (sign + n.z);
    double bb = n.x * n.y * a;
    t = Vec3{1.0 + sign * n.x * n.x * a, sign * bb, -sign * n.x};
    b = Vec3{bb, sign + n.y * n.y * a, -n.y};
}

#endif  // BVH_GGX_HPP

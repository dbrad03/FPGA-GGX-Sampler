// The fixed-point ray-box slab test, bit-exact, in integers.
//
// This is the model the RTL (hdl/axis_bvh_slab2.sv) implements and the model
// that chooses the RTL's widths. It exists because docs/BVH_SCOPING.md S2 costs
// a slab test at 12 DSP / ~1,500 LUT from arithmetic rather than measurement,
// and every frame-rate verdict in docs/BVH_CACHE_STUDY.md turns on how many
// traversal units fit. A width picked by assumption would put that whole chain
// back on an estimate.
//
// Nothing here is floating point below the transform in `QuantScene`. Every
// value the arithmetic touches is an integer of a declared width, so the same
// numbers come out of C++, out of sim/slab_model.py, and out of the RTL.
//
// ---------------------------------------------------------------------------
// Why this is safe: three conservative rules, each with a cost
// ---------------------------------------------------------------------------
//
// A slab test may return a false HIT for free -- it costs a wasted node visit.
// A false MISS deletes geometry from the image. So every rounding decision here
// is directed outward, and the price is paid in visits:
//
//   1. Box coordinates round OUTWARD (lo down, hi up). The quantized box then
//      strictly contains the true box, so box quantization alone can never
//      cause a false miss.
//   2. The near distance rounds toward -inf and the far distance toward +inf,
//      widening [t0, t1] rather than narrowing it. In hardware this is a
//      truncating shift on one side and an add-then-shift on the other.
//   3. A per-axis EPS widens the interval further, to absorb the errors that
//      CANNOT be rounded outward. Two of them, and the second is the one that
//      bites:
//
//        - inv_dir's own quantization. It cannot be directed at ray setup,
//          because which way is outward depends on the sign of a per-box
//          difference ray setup has not computed yet. Bounded by
//          1.5 * 2^(t_frac - invd_frac) ULPs, well under one ULP at the widths
//          here.
//        - the ray ORIGIN's quantization, amplified by inv_dir. A half-ULP
//          origin error becomes half an ULP times |inv_dir| of t error, which
//          at the clamp is 32 ULPs, not a fraction of one. A constant EPS does
//          not cover this and a fixed-point slab test that ships one has a
//          false-miss rate on grazing axes.
//
//      So EPS is derived per axis from |inv_dir| at ray setup: one shift and
//      one add, three times per ray, off a value ray setup already holds. The
//      cost is visits on grazing axes, and the study measures it.
//
// ---------------------------------------------------------------------------
// Why the formats are the shape they are
// ---------------------------------------------------------------------------
//
// The scene is normalized by a SINGLE uniform scale, never per-axis. A per-axis
// scale would change the ray's direction, and then inv_dir would no longer be
// the reciprocal of anything the traversal is tracing.
//
// The layout targets the DSP48E1's asymmetric 25x18 multiplier, because "one
// multiply, one DSP" is exactly the assumption S2's DSP column rests on:
//
//   diff = box_coord - origin   -> the 18-bit B port
//   inv_dir                     -> the 25-bit A port
//
// That assignment, not the other one, is what the precision demands. inv_dir
// needs INVD_INT integer bits for its range, leaving 25-1-INVD_INT fractional
// bits; putting it on the 18-bit port instead would leave it ~12 fractional
// bits, an inv_dir error of 2^-12, and a t error coarser than the coordinate
// grid for any width above 11 bits. The consequence is that COORD_W is capped
// by the B port: diff spans [-2, 3) in normalized units, so it needs COORD_W+3
// bits, and COORD_W <= 15 keeps one multiply on one DSP.
//
// ---------------------------------------------------------------------------
// The degenerate axis, and why it costs no compares
// ---------------------------------------------------------------------------
//
// |d| is a unit vector, so |inv_dir| >= 1 always -- there is no small-magnitude
// end to represent. The large end is unbounded: a ray nearly perpendicular to
// an axis has inv_dir -> infinity. inv_dir is therefore clamped at INVD_MAX,
// and an axis past the clamp is handled EXACTLY rather than approximately.
//
// The handling is nearly free because the two differences are already computed.
// For a ray parallel to axis a, the slab imposes either no constraint (origin
// between lo and hi) or an immediate miss (origin outside), and "origin between
// lo and hi" is `diff_lo <= 0 && diff_hi >= 0` -- two sign bits of values the
// datapath already has.
//
// But an axis past the clamp is only NEARLY parallel, and treating it as
// exactly parallel is not conservative. A ray with |d_a| = 1/100 still drifts
// along a: over the 1.25 normalized units of Sponza's diagonal that is 0.0125
// normalized units, some 400 steps of a 15-bit coordinate grid. Testing the
// origin against the unwidened slab therefore deletes geometry -- measured at
// 1.1% of Sponza primaries reaching a farther surface than the reference, and
// the giveaway was that the rate did not move at all with either the coordinate
// width or EPS.
//
// So the degenerate test is widened by the furthest the ray can drift in the
// distance still under consideration:
//
//     drift = t_max * 2^-invd_int          (normalized units)
//           = t_max_q >> (t_frac + invd_int - coord_w)     (grid units)
//
// one right shift of a register the block already refreshes per node, shared by
// all three axes. The test becomes `diff_lo <= drift && diff_hi >= -drift`.

#ifndef BVH_QUANT_HPP
#define BVH_QUANT_HPP

#include <cstdint>
#include <cmath>
#include <vector>

#include "bvh.hpp"
#include "vec.hpp"

// ---------------------------------------------------------------------------
// Format
// ---------------------------------------------------------------------------

struct QuantFormat {
    // Fractional bits in a normalized box coordinate. The scene's longest axis
    // spans 1.0, so the coordinate grid is 2^-COORD_W of that axis. This is the
    // parameter sim/bvh_quant_study.py sweeps.
    int coord_w = 15;

    // Integer bits of inv_dir, i.e. the clamp: INVD_MAX = 2^invd_int. An axis
    // whose |d_a| < 2^-invd_int takes the degenerate path above. Bigger is not
    // better -- every integer bit here is a fractional bit lost off the same
    // 25-bit port.
    // 9 is the MEASURED choice (sim/results/bvh_quant.csv), and it must stay in
    // step with sim/slab_model.py's SlabFormat and hdl/axis_bvh_slab2.sv's
    // INVD_INT. It sat at 6 -- the value it was born with -- until bvh/render
    // picked the default up and reported 7x the triangle tests, which is what
    // an unmeasured default looks like once something actually uses it.
    // sim/bvh_quant_study.py always passes this explicitly, so no number in
    // that study was ever affected.
    int invd_int = 9;

    // Fractional bits in t. t is a distance in the same normalized units as a
    // coordinate, so matching coord_w is the natural choice; the study sweeps
    // it independently anyway, because it is what the comparators are wide in.
    int t_frac = 15;

    // Integer bits of t, INCLUDING sign. t reaches sqrt(3) for a ray crossing
    // the unit cube, and further for an origin outside it, so the saturation
    // bound is 2^(t_int-1).
    int t_int = 4;

    // Safety margin ADDED ON TOP of the derived per-axis EPS of rule 3, in
    // ULPs of t. The derived term is a bound, not a guess, so this should be
    // able to sit at 0; the study sweeps it to confirm that rather than
    // assuming it.
    int eps_ulp = 0;

    // --- derived ------------------------------------------------------------

    // inv_dir sits on the 25-bit A port: one sign bit, invd_int integer bits.
    int invd_frac() const { return 25 - 1 - invd_int; }

    // diff sits on the 18-bit B port. A box coordinate is in [0, 1] and an
    // origin in [-2, 2), so the difference spans (-2, 3): 3 bits of integer
    // range on top of the sign, hence coord_w + 3 and the coord_w <= 15 cap.
    int diff_w() const { return coord_w + 3; }

    // Full product width, before the shift down into t.
    int prod_w() const { return diff_w() + 25; }

    // The product carries coord_w + invd_frac() fractional bits; t carries
    // t_frac. This is the right shift between them.
    int t_shift() const { return coord_w + invd_frac() - t_frac; }

    int64_t invd_max_q() const { return int64_t(1) << (invd_int + invd_frac()); }
    int64_t t_max_q() const { return (int64_t(1) << (t_int - 1 + t_frac)) - 1; }
    int64_t t_min_q() const { return -(int64_t(1) << (t_int - 1 + t_frac)); }

    // True when one multiply maps to one DSP48E1. The whole DSP column of
    // BVH_SCOPING.md S2 is this predicate.
    bool one_dsp_per_multiply() const { return diff_w() <= 18; }
};

// ---------------------------------------------------------------------------
// Directed shifts
// ---------------------------------------------------------------------------

// Right shift rounding toward -inf. An arithmetic shift of a two's-complement
// value already floors, which is why the RTL spends nothing on this side; the
// C++ is written as a division so it does not rely on `>>` of a negative being
// arithmetic, which C++17 leaves implementation-defined.
inline int64_t shr_floor(int64_t v, int s) {
    if (s <= 0) return v << (-s);
    const int64_t d = int64_t(1) << s;
    int64_t qd = v / d;
    if (v % d != 0 && v < 0) --qd;  // C++ truncates toward zero; floor instead
    return qd;
}

// Right shift rounding toward +inf. In hardware this is the same shift with
// (2^s - 1) added first -- one constant add, and the only asymmetry in cost
// between the near and far sides of the slab.
inline int64_t shr_ceil(int64_t v, int s) {
    if (s <= 0) return v << (-s);
    return -shr_floor(-v, s);
}

// ---------------------------------------------------------------------------
// The scene, quantized
// ---------------------------------------------------------------------------

// A quantized node box. Coordinates are unsigned coord_w-bit integers; the
// invariant is lo_q <= true_lo and hi_q >= true_hi, in normalized units.
struct QuantBox {
    int32_t lo[3];
    int32_t hi[3];
};

struct QuantScene {
    QuantFormat fmt;
    std::vector<QuantBox> boxes;  // parallel to BVH::nodes

    // The normalized-to-world transform, kept only so rays can be quantized
    // into the same grid. The RTL never sees these: the host applies them once
    // when it uploads the tree.
    Vec3 origin;   // world position of normalized 0
    double scale;  // world units -> normalized units

    // How many box coordinates hit the representable ceiling. Should be zero;
    // a nonzero count means the headroom below is wrong.
    size_t clamped = 0;
};

// Normalize the scene into [0, 1] on its longest axis and quantize every node
// box outward.
//
// The scale leaves two ULPs of headroom at each end so that the outward
// rounding of the topmost box cannot run off the end of the unsigned range --
// a clamp there would round the box INWARD, which is the one rounding this
// model is not allowed to do.
inline QuantScene quantize_scene(const BVH& bvh, const Mesh& mesh, const QuantFormat& fmt) {
    QuantScene qs;
    qs.fmt = fmt;

    Vec3 ext = mesh.hi - mesh.lo;
    double longest = std::max(ext.x, std::max(ext.y, ext.z));
    if (longest <= 0) longest = 1.0;

    const int64_t one = int64_t(1) << fmt.coord_w;
    // Map the longest axis to (one - 4) grid steps and place the box lo at
    // grid step 2, so lo can round down and hi can round up and both stay in
    // [0, one].
    qs.scale = double(one - 4) / longest / double(one);
    qs.origin = mesh.lo - Vec3{2.0, 2.0, 2.0} * (1.0 / (qs.scale * double(one)));

    qs.boxes.resize(bvh.nodes.size());
    for (size_t i = 0; i < bvh.nodes.size(); ++i) {
        const AABB& b = bvh.nodes[i].box;
        for (int a = 0; a < 3; ++a) {
            double lo_n = (b.lo[a] - qs.origin[a]) * qs.scale * double(one);
            double hi_n = (b.hi[a] - qs.origin[a]) * qs.scale * double(one);
            int64_t lo_q = int64_t(std::floor(lo_n));  // outward: down
            int64_t hi_q = int64_t(std::ceil(hi_n));   // outward: up
            if (lo_q < 0) { lo_q = 0; qs.clamped++; }
            if (hi_q > one) { hi_q = one; qs.clamped++; }
            qs.boxes[i].lo[a] = int32_t(lo_q);
            qs.boxes[i].hi[a] = int32_t(hi_q);
        }
    }
    return qs;
}

// ---------------------------------------------------------------------------
// The ray, quantized -- this is the ray-setup block's output
// ---------------------------------------------------------------------------

struct QuantRay {
    int32_t o[3];      // signed, coord_w fractional bits, range [-2, 2)
    int32_t invd[3];   // signed, invd_frac() fractional bits, clamped
    uint8_t degen[3];  // 1 => |d_a| below the clamp; this axis is parallel
    int64_t eps[3];    // rule 3: the outward widening this axis needs, in t ULPs
    int64_t t_max;     // current hit distance, t_frac fractional bits, rounded UP
    int64_t drift;     // how far a clamped axis can still travel, in grid units

    // Counted, not silently corrected: an origin outside the representable
    // range would need the ray advanced to the scene box first.
    uint8_t origin_out_of_range = 0;
};

inline QuantRay quantize_ray(const Ray& r, const QuantScene& qs, double t_world) {
    const QuantFormat& f = qs.fmt;
    const int64_t one = int64_t(1) << f.coord_w;
    QuantRay q;

    for (int a = 0; a < 3; ++a) {
        double o_n = (r.o[a] - qs.origin[a]) * qs.scale * double(one);
        // Round to nearest: the origin is not a box bound, so there is no
        // outward direction for it. Rule 3's EPS is what covers this.
        int64_t o_q = int64_t(std::llround(o_n));
        const int64_t lim = int64_t(2) << f.coord_w;  // [-2, 2) in normalized units
        if (o_q < -lim || o_q >= lim) {
            q.origin_out_of_range = 1;
            o_q = o_q < 0 ? -lim : lim - 1;
        }
        q.o[a] = int32_t(o_q);

        // inv_dir is in world units per world unit -- dimensionless -- so it
        // needs no scale, only the reciprocal of a unit direction.
        double id = r.inv_d[a];
        double mag = std::fabs(id);
        double clamp = double(int64_t(1) << f.invd_int);
        if (!(mag < clamp)) {  // NaN-safe: an infinite inv_dir lands here
            q.degen[a] = 1;
            q.invd[a] = 0;
        } else {
            q.degen[a] = 0;
            q.invd[a] = int32_t(std::llround(id * double(int64_t(1) << f.invd_frac())));
        }

        // Rule 3. Both terms are bounds, not estimates:
        //
        //   origin  half a coordinate ULP, amplified by |inv_dir|
        //   inv_dir half an inv_dir ULP, amplified by |diff|, whose range is
        //           under 4 in normalized units
        //
        // both expressed in ULPs of t. In hardware this is |inv_dir| shifted
        // right by a compile-time constant plus a compile-time constant, once
        // per ray per axis, off a register ray setup already holds.
        double scale_to_t_ulp = std::ldexp(1.0, f.t_frac - f.coord_w - f.invd_frac());
        double e_origin = 0.5 * double(std::abs(q.invd[a])) * scale_to_t_ulp;
        double e_invd = 2.0 * std::ldexp(1.0, f.t_frac - f.invd_frac());
        q.eps[a] = int64_t(std::ceil(e_origin + e_invd)) + f.eps_ulp;
    }

    // The cull distance rounds UP: a t_max rounded down would cull a box the
    // true traversal would still have entered.
    double t_n = t_world * qs.scale * double(one);
    double t_q = std::ceil(t_n * double(int64_t(1) << f.t_frac) / double(one));
    q.t_max = (t_world >= 1e300 || t_q > double(f.t_max_q())) ? f.t_max_q() : int64_t(t_q);

    // How far an axis past the inv_dir clamp can still drift over the distance
    // still under consideration. Rounded UP, because this is the term that
    // makes the degenerate path conservative. One shift, shared by all axes.
    q.drift = shr_ceil(q.t_max, f.t_frac + f.invd_int - f.coord_w);
    return q;
}

// ---------------------------------------------------------------------------
// The slab test itself
// ---------------------------------------------------------------------------

struct SlabResult {
    bool hit = false;
    int64_t t0 = 0;  // near distance, t_frac fractional bits; meaningless if !hit
};

inline int64_t sat(int64_t v, const QuantFormat& f) {
    if (v > f.t_max_q()) return f.t_max_q();
    if (v < f.t_min_q()) return f.t_min_q();
    return v;
}

// One box. `q` is the ray, `b` the quantized node box.
//
// This is the arithmetic the RTL implements, and the operation counts are the
// ones S2 costs: 6 subtracts, 6 multiplies, 6 saturating shifts, and a min/max
// reduction, per box.
inline SlabResult slab_q(const QuantRay& q, const QuantBox& b, const QuantFormat& f) {
    int64_t t0 = 0;              // rays start at their origin
    int64_t t1 = q.t_max;
    const int s = f.t_shift();

    for (int a = 0; a < 3; ++a) {
        const int64_t eps = q.eps[a];
        // The two subtracts. Both fit diff_w() bits by construction.
        int64_t d_lo = int64_t(b.lo[a]) - int64_t(q.o[a]);
        int64_t d_hi = int64_t(b.hi[a]) - int64_t(q.o[a]);

        int64_t n, fr;
        if (q.degen[a]) {
            // Past the inv_dir clamp: nearly parallel, not exactly parallel.
            // The slab is widened by how far the ray can still drift along
            // this axis within t_max, or the test deletes geometry -- see the
            // header. Without the drift term this reads `d_lo <= 0 && d_hi >=
            // 0`, and Sponza loses 1.1% of its primaries to a farther surface.
            bool inside = (d_lo <= q.drift) && (d_hi >= -q.drift);
            if (!inside) return SlabResult{};
            n = f.t_min_q();
            fr = f.t_max_q();
        } else {
            // The two multiplies. In hardware, diff on the DSP's 18-bit B port
            // and invd on its 25-bit A port.
            int64_t p_lo = d_lo * int64_t(q.invd[a]);
            int64_t p_hi = d_hi * int64_t(q.invd[a]);

            // A negative inv_dir swaps which face is entered first. Doing the
            // swap AFTER the multiply keeps it a 2:1 mux on the products
            // rather than a mux in front of the DSP operands.
            int64_t p_near = p_lo, p_far = p_hi;
            if (q.invd[a] < 0) { p_near = p_hi; p_far = p_lo; }

            // Rule 2: near rounds down, far rounds up. Then rule 3's EPS, then
            // saturate -- a t past the bound is past the current hit distance
            // either way, so saturation preserves every comparison below.
            n = sat(shr_floor(p_near, s) - eps, f);
            fr = sat(shr_ceil(p_far, s) + eps, f);
        }

        if (n > t0) t0 = n;
        if (fr < t1) t1 = fr;
        if (t0 > t1) return SlabResult{};
    }
    return SlabResult{true, t0};
}

// ---------------------------------------------------------------------------
// Traversal driven by the quantized test
// ---------------------------------------------------------------------------

// Deliberately a copy of intersect_bvh (bvh/bvh.hpp) with `slab` replaced and
// nothing else changed. The triangle test stays in double precision: this
// study isolates the SLAB test, and Moller-Trumbore in fixed point is a
// separate block and a separate question (BVH_SCOPING.md S2 costs it at 20
// DSP). Mixing both would leave any disagreement unattributable.
template <typename NodeSink>
inline Hit intersect_bvh_q(const BVH& bvh, const Mesh& mesh, const QuantScene& qs, const Ray& r,
                           RayStats& rs, NodeSink&& on_node) {
    Hit hit;
    if (bvh.nodes.empty()) return hit;
    const QuantFormat& f = qs.fmt;

    struct StackEntry {
        uint32_t idx;
        int64_t t_near;
    };
    StackEntry stack[64];
    int sp = 0;
    uint32_t cur = 0;

    QuantRay qr = quantize_ray(r, qs, hit.t);
    rs.nodes++;
    on_node(0u);
    if (!slab_q(qr, qs.boxes[0], f).hit) return hit;

    for (;;) {
        const Node& node = bvh.nodes[cur];

        if (node.is_leaf()) {
            rs.leaves++;
            for (uint32_t i = 0; i < node.count; ++i) {
                uint32_t p = bvh.prim_index[node.left_first + i];
                rs.tri_tests++;
                double t;
                if (intersect_tri(mesh.tris[p], r, t) && t < hit.t) {
                    hit.t = t;
                    hit.prim = p;
                }
            }
        } else {
            uint32_t l = node.left_first, rgt = node.left_first + 1;
            rs.nodes += 2;
            on_node(l);
            on_node(rgt);
            // Re-quantize only t_max; o and inv_dir are ray constants. This is
            // the one field a real engine would also update per node, and it
            // is a register write, not a recomputation.
            qr = quantize_ray(r, qs, hit.t);
            SlabResult sl = slab_q(qr, qs.boxes[l], f);
            SlabResult sr = slab_q(qr, qs.boxes[rgt], f);
            if (sl.hit && sr.hit && sl.t0 > sr.t0) {
                std::swap(l, rgt);
                std::swap(sl, sr);
            } else if (!sl.hit && sr.hit) {
                std::swap(l, rgt);
                std::swap(sl, sr);
            }
            if (sl.hit) {
                if (sr.hit) {
                    if (sp >= 64) std::abort();
                    stack[sp++] = StackEntry{rgt, sr.t0};
                }
                cur = l;
                continue;
            }
        }

        for (;;) {
            if (sp == 0) return hit;
            StackEntry e = stack[--sp];
            // Compare in quantized units against a t_max rounded UP, so the
            // pop culls no less conservatively than the box test did.
            QuantRay cull = quantize_ray(r, qs, hit.t);
            if (e.t_near < cull.t_max) { cur = e.idx; break; }
        }
    }
}

inline Hit intersect_bvh_q(const BVH& bvh, const Mesh& mesh, const QuantScene& qs, const Ray& r,
                           RayStats& rs) {
    return intersect_bvh_q(bvh, mesh, qs, r, rs, [](uint32_t) {});
}

#endif  // BVH_QUANT_HPP

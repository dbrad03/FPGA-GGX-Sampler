// Binned-SAH binary BVH: build, traverse, and record which nodes were touched.
//
// The point of this file is not to be a fast ray tracer. It is to produce a
// defensible *node access order*, because that order is what the cache study
// replays. Two properties are therefore load-bearing and worth stating:
//
//   1. **Sibling children are adjacent in the node array.** An interior node
//      stores one index and its two children live at `i` and `i+1`. That is
//      what makes the 64- and 128-byte cache line sweep meaningful -- a wider
//      line fetches the sibling for free, and the study should be able to see
//      whether that is worth anything.
//
//   2. **Traversal is front-to-back, nearest child first, with the far child
//      pushed on a stack.** That is what real hardware does, and it is the
//      thing that makes the access pattern non-trivial. A naive both-children-
//      always traversal would visit more nodes and flatter the hit rate.
//
// Node layout is 32 bytes in hardware terms: 6 x float32 bounds (24 B) plus
// two uint32 (8 B) for the child/primitive index and the count. This code
// stores doubles for the verify gate's benefit, but the cache study sizes
// everything against the 32-byte figure -- see NODE_BYTES.

#ifndef BVH_BVH_HPP
#define BVH_BVH_HPP

#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

#include "obj.hpp"
#include "vec.hpp"

// The hardware node size the cache study sizes against. Not sizeof(Node).
static constexpr int NODE_BYTES = 32;

static constexpr double INF = std::numeric_limits<double>::infinity();

struct AABB {
    Vec3 lo{INF, INF, INF};
    Vec3 hi{-INF, -INF, -INF};

    void grow(Vec3 p) { lo = min(lo, p); hi = max(hi, p); }
    void grow(const AABB& b) { lo = min(lo, b.lo); hi = max(hi, b.hi); }

    double area() const {
        Vec3 d = hi - lo;
        if (d.x < 0 || d.y < 0 || d.z < 0) return 0.0;  // empty
        return 2.0 * (d.x * d.y + d.y * d.z + d.z * d.x);
    }
};

struct Node {
    AABB box;
    uint32_t left_first = 0;  // interior: index of first child (siblings at i, i+1)
                              // leaf:     index of first primitive
    uint32_t count = 0;       // 0 => interior
    uint32_t depth = 0;       // root is 0; used by the pinned-top-K cache study

    bool is_leaf() const { return count > 0; }
};

struct BuildStats {
    size_t nodes = 0;
    size_t leaves = 0;
    uint32_t max_depth = 0;
    double mean_leaf_size = 0;
};

struct BVH {
    std::vector<Node> nodes;
    std::vector<uint32_t> prim_index;  // permutation into Mesh::tris
    BuildStats stats;
};

// ---------------------------------------------------------------------------
// Build
// ---------------------------------------------------------------------------

static constexpr int SAH_BINS = 12;

// Cost of visiting an interior node relative to testing one triangle. 1/8 is
// the conventional figure and it is the ratio, not the absolute, that matters
// to where the splits land.
static constexpr double TRAVERSAL_COST = 0.125;

namespace bvh_detail {

struct Bin {
    AABB box;
    uint32_t count = 0;
};

struct Builder {
    const std::vector<Triangle>* tris;
    std::vector<Vec3> centroid;
    std::vector<AABB> tri_box;
    BVH* out;
    uint32_t leaf_size;
    uint32_t deepest;        // no leaf below this

    // The most triangles a node may hold for its leaves to end by `deepest`.
    uint64_t room(uint32_t depth) const { return uint64_t(leaf_size) << (deepest > depth ? std::min(32u, deepest - depth) : 0); }

    void subdivide(uint32_t node_idx, uint32_t first, uint32_t count, uint32_t depth) {
        Node& node = out->nodes[node_idx];
        node.depth = depth;
        node.box = AABB{};
        AABB cbox;
        for (uint32_t i = 0; i < count; ++i) {
            uint32_t p = out->prim_index[first + i];
            node.box.grow(tri_box[p]);
            cbox.grow(centroid[p]);
        }

        if (count <= leaf_size) {
            node.left_first = first;
            node.count = count;
            return;
        }

        // --- pick a split by binned SAH -------------------------------------
        int best_axis = -1;
        int best_bin = -1;
        double best_cost = INF;

        for (int axis = 0; axis < 3; ++axis) {
            double extent = cbox.hi[axis] - cbox.lo[axis];
            if (extent <= 0) continue;  // all centroids coincide on this axis
            double scale = SAH_BINS / extent;

            Bin bins[SAH_BINS];
            for (uint32_t i = 0; i < count; ++i) {
                uint32_t p = out->prim_index[first + i];
                int b = static_cast<int>((centroid[p][axis] - cbox.lo[axis]) * scale);
                if (b < 0) b = 0;
                if (b >= SAH_BINS) b = SAH_BINS - 1;
                bins[b].count++;
                bins[b].box.grow(tri_box[p]);
            }

            // Sweep both directions once, so each candidate plane knows the
            // area and population on either side of it.
            double left_area[SAH_BINS - 1], right_area[SAH_BINS - 1];
            uint32_t left_n[SAH_BINS - 1], right_n[SAH_BINS - 1];
            AABB acc;
            uint32_t n = 0;
            for (int i = 0; i < SAH_BINS - 1; ++i) {
                acc.grow(bins[i].box);
                n += bins[i].count;
                left_area[i] = acc.area();
                left_n[i] = n;
            }
            acc = AABB{};
            n = 0;
            for (int i = SAH_BINS - 1; i > 0; --i) {
                acc.grow(bins[i].box);
                n += bins[i].count;
                right_area[i - 1] = acc.area();
                right_n[i - 1] = n;
            }

            double inv_parent = node.box.area() > 0 ? 1.0 / node.box.area() : 0.0;
            for (int i = 0; i < SAH_BINS - 1; ++i) {
                if (left_n[i] == 0 || right_n[i] == 0) continue;
                if (std::max(left_n[i], right_n[i]) > room(depth + 1)) continue;
                double cost = TRAVERSAL_COST +
                              (left_area[i] * left_n[i] + right_area[i] * right_n[i]) * inv_parent;
                if (cost < best_cost) {
                    best_cost = cost;
                    best_axis = axis;
                    best_bin = i;
                }
            }
        }

        // A split that costs more than testing every triangle here is not worth
        // taking. This is the SAH's own stopping rule and it is why leaf sizes
        // vary instead of all being `leaf_size`.
        // Too deep for any plane above: halve it by count instead.
        if (best_axis < 0 && deepest > depth && count > room(depth + 1)) {
            Vec3 e = cbox.hi - cbox.lo;
            const int axis = e.x >= e.y && e.x >= e.z ? 0 : e.y >= e.z ? 1 : 2;
            const auto at = out->prim_index.begin() + first;
            std::nth_element(at, at + count / 2, at + count, [&](uint32_t a, uint32_t b) { return centroid[a][axis] != centroid[b][axis] ? centroid[a][axis] < centroid[b][axis] : a < b; });
            divide(node_idx, first, count / 2, count, depth);
            return;
        }
        if (best_axis < 0 || best_cost >= static_cast<double>(count)) {
            node.left_first = first;
            node.count = count;
            return;
        }

        // --- partition in place ---------------------------------------------
        double extent = cbox.hi[best_axis] - cbox.lo[best_axis];
        double scale = SAH_BINS / extent;
        uint32_t i = first, j = first + count;
        while (i < j) {
            uint32_t p = out->prim_index[i];
            int b = static_cast<int>((centroid[p][best_axis] - cbox.lo[best_axis]) * scale);
            if (b < 0) b = 0;
            if (b >= SAH_BINS) b = SAH_BINS - 1;
            if (b <= best_bin) ++i;
            else std::swap(out->prim_index[i], out->prim_index[--j]);
        }

        uint32_t left_count = i - first;
        if (left_count == 0 || left_count == count) {  // degenerate; bail to a leaf
            node.left_first = first;
            node.count = count;
            return;
        }

        divide(node_idx, first, left_count, count, depth);
    }

    void divide(uint32_t node_idx, uint32_t first, uint32_t left_count, uint32_t count, uint32_t depth) {
        uint32_t child = static_cast<uint32_t>(out->nodes.size());
        out->nodes.resize(child + 2);  // siblings adjacent -- see file header
        // A Node& may dangle after the resize; fetch by index.
        out->nodes[node_idx].left_first = child;
        out->nodes[node_idx].count = 0;

        subdivide(child, first, left_count, depth + 1);
        subdivide(child + 1, first + left_count, count - left_count, depth + 1);
    }
};

}  // namespace bvh_detail

inline BVH build_bvh(const Mesh& mesh, uint32_t leaf_size = 4, uint32_t deepest = 63) {
    BVH bvh;
    const size_t n = mesh.tris.size();

    bvh.prim_index.resize(n);
    std::iota(bvh.prim_index.begin(), bvh.prim_index.end(), 0u);

    bvh_detail::Builder b;
    b.tris = &mesh.tris;
    b.out = &bvh;
    b.leaf_size = leaf_size;
    b.deepest = deepest;
    b.centroid.resize(n);
    b.tri_box.resize(n);
    for (size_t i = 0; i < n; ++i) {
        const Triangle& t = mesh.tris[i];
        AABB box;
        box.grow(t.v0);
        box.grow(t.v1);
        box.grow(t.v2);
        b.tri_box[i] = box;
        b.centroid[i] = (t.v0 + t.v1 + t.v2) * (1.0 / 3.0);
    }

    bvh.nodes.reserve(2 * n);
    bvh.nodes.resize(1);
    b.subdivide(0, 0, static_cast<uint32_t>(n), 0);

    bvh.stats.nodes = bvh.nodes.size();
    size_t leaf_prims = 0;
    for (const Node& nd : bvh.nodes) {
        if (nd.is_leaf()) {
            bvh.stats.leaves++;
            leaf_prims += nd.count;
        }
        bvh.stats.max_depth = std::max(bvh.stats.max_depth, nd.depth);
    }
    bvh.stats.mean_leaf_size =
        bvh.stats.leaves ? static_cast<double>(leaf_prims) / bvh.stats.leaves : 0.0;
    return bvh;
}

// ---------------------------------------------------------------------------
// Intersection
// ---------------------------------------------------------------------------

struct Ray {
    Vec3 o, d;
    Vec3 inv_d;  // precomputed reciprocal direction, as the RTL would

    void prepare() { inv_d = Vec3{1.0 / d.x, 1.0 / d.y, 1.0 / d.z}; }
};

struct Hit {
    double t = INF;
    uint32_t prim = 0xFFFFFFFFu;
    bool valid() const { return prim != 0xFFFFFFFFu; }
};

// Slab test. Returns the near intersection distance, or INF for a miss.
// Front-to-back ordering needs the distance, not just a boolean.
inline double slab(const AABB& box, const Ray& r, double tmax) {
    double t0 = 0.0, t1 = tmax;
    for (int a = 0; a < 3; ++a) {
        double n = (box.lo[a] - r.o[a]) * r.inv_d[a];
        double f = (box.hi[a] - r.o[a]) * r.inv_d[a];
        if (n > f) std::swap(n, f);
        t0 = n > t0 ? n : t0;
        t1 = f < t1 ? f : t1;
        if (t0 > t1) return INF;
    }
    return t0;
}

// Möller-Trumbore, the same test the RTL would implement.
inline bool intersect_tri(const Triangle& tri, const Ray& r, double& t_out) {
    const double EPS = 1e-12;
    Vec3 e1 = tri.v1 - tri.v0;
    Vec3 e2 = tri.v2 - tri.v0;
    Vec3 p = cross(r.d, e2);
    double det = dot(e1, p);
    if (det > -EPS && det < EPS) return false;  // ray parallel to the triangle
    double inv_det = 1.0 / det;
    Vec3 tv = r.o - tri.v0;
    double u = dot(tv, p) * inv_det;
    if (u < 0.0 || u > 1.0) return false;
    Vec3 q = cross(tv, e1);
    double v = dot(r.d, q) * inv_det;
    if (v < 0.0 || u + v > 1.0) return false;
    double t = dot(e2, q) * inv_det;
    if (t <= EPS) return false;
    t_out = t;
    return true;
}

// The oracle. O(triangles), no acceleration structure, no early exit -- this is
// what the BVH's answer is checked against, and nothing about it is shared with
// the BVH path except intersect_tri.
inline Hit intersect_brute(const Mesh& mesh, const Ray& r) {
    Hit hit;
    for (size_t i = 0; i < mesh.tris.size(); ++i) {
        double t;
        if (intersect_tri(mesh.tris[i], r, t) && t < hit.t) {
            hit.t = t;
            hit.prim = static_cast<uint32_t>(i);
        }
    }
    return hit;
}

// Per-ray traversal accounting -- the study's actual output.
struct RayStats {
    uint32_t nodes = 0;      // node fetches (interior + leaf)
    uint32_t leaves = 0;     // leaf nodes entered
    uint32_t tri_tests = 0;  // Möller-Trumbore invocations
};

// Traverse, front-to-back with a near/far stack. `on_node`, if non-null, is
// called with every node index in the order it is fetched -- that call is the
// trace the cache study replays.
template <typename NodeSink>
inline Hit intersect_bvh(const BVH& bvh, const Mesh& mesh, const Ray& r, RayStats& rs,
                         NodeSink&& on_node) {
    Hit hit;
    if (bvh.nodes.empty()) return hit;

    // A short stack, as the RTL would have. 64 entries is far above the
    // measured max depth; overflow would silently drop geometry, so it asserts
    // rather than wraps.
    //
    // Each entry carries the node's near distance alongside its index. That is
    // not an optimisation detail -- it is what makes the node accounting honest.
    // A node's box is fetched exactly once, when its parent tests it. Storing
    // t_near means a popped node is never re-fetched just to re-test a box the
    // traversal already tested, so `rs.nodes` counts distinct fetches rather
    // than double-counting every deferred branch.
    struct StackEntry {
        uint32_t idx;
        double t_near;
    };
    StackEntry stack[64];
    int sp = 0;
    uint32_t cur = 0;

    if (slab(bvh.nodes[0].box, r, hit.t) == INF) {
        rs.nodes++;
        on_node(0u);
        return hit;
    }
    rs.nodes++;
    on_node(0u);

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
            double dl = slab(bvh.nodes[l].box, r, hit.t);
            double dr = slab(bvh.nodes[rgt].box, r, hit.t);
            // Nearest child first; the far one only if it was hit at all.
            if (dl > dr) { std::swap(l, rgt); std::swap(dl, dr); }
            if (dl != INF) {
                if (dr != INF) {
                    if (sp >= 64) std::abort();  // stack depth exceeded -- see comment
                    stack[sp++] = StackEntry{rgt, dr};
                }
                cur = l;
                continue;
            }
        }

        // Pop, discarding anything the closest hit so far has since occluded.
        // No box re-test and no re-fetch: t_near was recorded when the parent
        // tested this node.
        for (;;) {
            if (sp == 0) return hit;
            StackEntry e = stack[--sp];
            if (e.t_near < hit.t) { cur = e.idx; break; }
        }
    }
}

inline Hit intersect_bvh(const BVH& bvh, const Mesh& mesh, const Ray& r, RayStats& rs) {
    return intersect_bvh(bvh, mesh, r, rs, [](uint32_t) {});
}

#endif  // BVH_BVH_HPP

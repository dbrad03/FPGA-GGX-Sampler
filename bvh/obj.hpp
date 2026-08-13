// Minimal OBJ triangle loader -- enough for a BVH study, and no more.
//
// It reads `v` and `f` and ignores everything else. No materials, no normals,
// no texture coordinates: this study measures node accesses per ray, and
// shading inputs would not change a single one of them. The one thing it does
// take seriously is index handling, because getting that wrong produces a mesh
// that still builds a plausible-looking BVH and quietly reports the wrong
// nodes-per-ray.
//
// Handles: `f a b c`, `f a/b c/d e/f`, `f a//b c//d e//f`, negative (relative)
// indices, and polygons of any size via a triangle fan.

#ifndef BVH_OBJ_HPP
#define BVH_OBJ_HPP

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "vec.hpp"

struct Triangle {
    Vec3 v0, v1, v2;
};

struct Mesh {
    std::vector<Triangle> tris;
    Vec3 lo{}, hi{};

    void compute_bounds() {
        if (tris.empty()) { lo = hi = Vec3{0, 0, 0}; return; }
        lo = hi = tris[0].v0;
        for (const Triangle& t : tris) {
            for (const Vec3& v : {t.v0, t.v1, t.v2}) { lo = min(lo, v); hi = max(hi, v); }
        }
    }
};

// Parse one face vertex reference ("12", "12/4", "12/4/7", "12//7") and return
// the 0-based position index. `nverts` is needed for negative indices, which
// OBJ defines as relative to the end of the vertex list so far.
inline long obj_face_index(const char* tok, size_t nverts) {
    long idx = std::strtol(tok, nullptr, 10);
    if (idx > 0) return idx - 1;
    if (idx < 0) return static_cast<long>(nverts) + idx;
    return -1;  // 0 is not a legal OBJ index
}

// Returns false and leaves `mesh` untouched-ish on a read failure.
inline bool load_obj(const char* path, Mesh& mesh, std::string* err = nullptr) {
    std::FILE* fh = std::fopen(path, "rb");
    if (!fh) {
        if (err) *err = std::string("cannot open ") + path;
        return false;
    }

    std::vector<Vec3> verts;
    verts.reserve(1 << 17);
    mesh.tris.clear();

    // OBJ lines are short; anything longer than this is not a v or f line we
    // care about, and the tail gets skipped rather than misparsed.
    char line[8192];
    std::vector<long> face;
    size_t bad_faces = 0;

    while (std::fgets(line, sizeof(line), fh)) {
        if (line[0] == 'v' && line[1] == ' ') {
            double x, y, z;
            if (std::sscanf(line + 2, "%lf %lf %lf", &x, &y, &z) == 3)
                verts.push_back(Vec3{x, y, z});
        } else if (line[0] == 'f' && (line[1] == ' ' || line[1] == '\t')) {
            face.clear();
            for (char* tok = std::strtok(line + 1, " \t\r\n"); tok;
                 tok = std::strtok(nullptr, " \t\r\n")) {
                long i = obj_face_index(tok, verts.size());
                if (i >= 0 && i < static_cast<long>(verts.size())) face.push_back(i);
                else ++bad_faces;
            }
            // Fan triangulation. Correct for convex polygons, which is what OBJ
            // exporters emit; a concave n-gon would produce sliver triangles
            // outside the surface, so this is worth knowing about if a scene
            // ever reports an implausible triangle count.
            for (size_t k = 2; k < face.size(); ++k)
                mesh.tris.push_back(Triangle{verts[face[0]], verts[face[k - 1]], verts[face[k]]});
        }
    }
    std::fclose(fh);

    if (mesh.tris.empty()) {
        if (err) *err = std::string("no triangles in ") + path;
        return false;
    }
    if (bad_faces && err)
        *err = "warning: " + std::to_string(bad_faces) + " out-of-range face indices skipped";

    mesh.compute_bounds();
    return true;
}

#endif  // BVH_OBJ_HPP

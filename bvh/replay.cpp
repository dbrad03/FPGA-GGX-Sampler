// Replay a node-access trace through a cache model. Stage B of the study.
//
// WHY THIS IS C++ AND NOT PYTHON. The obvious home for this is a script next
// to sim/qmc_convergence.py, and sim/bvh_cache_study.py is still the thing that
// drives it and owns the CSVs. But an LRU replay is inherently sequential, and
// a Python inner loop over Sponza's 35 M accesses would have forced
// subsampling down to ~2 M -- which means dropping rays. Dropping rays changes
// the interleaving, and the interleaving IS the measurement. Subsampling to
// make the simulator fast would have quietly corrupted the only number the
// study exists to produce. So the loop is here and Python drives it.
//
// The cache being modelled: a set-associative, LRU, read-only node cache, with
// an optional dedicated BRAM region holding the top K levels of the tree (the
// "pinned" region -- docs/BVH_SCOPING.md §4 argues this is under-exploited and
// this is how that claim gets tested).
//
// Ray scheduling is a free parameter, because a real engine has many rays in
// flight and the hit rate depends on how their accesses interleave:
//
//   --order    scan    rays in image order
//              morton  rays in Morton (Z-curve) order over the image
//              dirbin  rays bucketed by direction octant, then Morton
//   --inflight N       N rays interleaved round-robin, one access each per turn
//
// `--inflight 1` is one-ray-at-a-time. Larger N is what the hardware would
// actually do to hide memory latency, and it trades per-ray locality for
// latency tolerance -- the trade this study is here to quantify.
//
// Emits one CSV row per configuration on stdout. Sweeps run in parallel.

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <list>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "bvh.hpp"
#include "obj.hpp"
#include "vec.hpp"

struct Record {
    uint32_t ray;
    uint32_t node;
};
static constexpr uint32_t LEAF_FLAG = 0x80000000u;

// ---------------------------------------------------------------------------
// Inputs
// ---------------------------------------------------------------------------

struct RayInfo {
    uint16_t px, py;
    float dx, dy, dz;
};

static std::vector<Record> read_trace(const std::string& path) {
    std::vector<Record> v;
    std::FILE* fh = std::fopen(path.c_str(), "rb");
    if (!fh) return v;
    std::fseek(fh, 0, SEEK_END);
    long bytes = std::ftell(fh);
    std::fseek(fh, 0, SEEK_SET);
    v.resize(static_cast<size_t>(bytes) / sizeof(Record));
    if (std::fread(v.data(), sizeof(Record), v.size(), fh) != v.size()) v.clear();
    std::fclose(fh);
    return v;
}

// Reads the per-ray CSV the tracer wrote. Only px/py/direction are needed --
// the rest is for the distribution stats Python computes.
static std::vector<RayInfo> read_rays(const std::string& path) {
    std::vector<RayInfo> v;
    std::FILE* fh = std::fopen(path.c_str(), "rb");
    if (!fh) return v;
    char line[512];
    while (std::fgets(line, sizeof(line), fh)) {
        if (line[0] == '#' || line[0] == 'r') continue;  // comment or header
        unsigned ray, px, py, nodes, leaves, tri, hit;
        float dx, dy, dz;
        if (std::sscanf(line, "%u,%u,%u,%u,%u,%u,%u,%f,%f,%f", &ray, &px, &py, &nodes, &leaves,
                        &tri, &hit, &dx, &dy, &dz) == 10)
            v.push_back(RayInfo{static_cast<uint16_t>(px), static_cast<uint16_t>(py), dx, dy, dz});
    }
    std::fclose(fh);
    return v;
}

// ---------------------------------------------------------------------------
// Ray ordering and interleaving
// ---------------------------------------------------------------------------

static inline uint32_t morton2(uint16_t x, uint16_t y) {
    auto spread = [](uint32_t v) {
        v &= 0xFFFFu;
        v = (v | (v << 8)) & 0x00FF00FFu;
        v = (v | (v << 4)) & 0x0F0F0F0Fu;
        v = (v | (v << 2)) & 0x33333333u;
        v = (v | (v << 1)) & 0x55555555u;
        return v;
    };
    return spread(x) | (spread(y) << 1);
}

// Build the order in which rays are *admitted* to the traversal units.
static std::vector<uint32_t> ray_order(const std::vector<RayInfo>& rays, const std::string& order) {
    std::vector<uint32_t> idx(rays.size());
    for (size_t i = 0; i < idx.size(); ++i) idx[i] = static_cast<uint32_t>(i);
    if (order == "scan") return idx;

    std::vector<uint64_t> key(rays.size());
    for (size_t i = 0; i < rays.size(); ++i) {
        uint64_t m = morton2(rays[i].px, rays[i].py);
        if (order == "dirbin") {
            // Octant of the direction, as a cheap stand-in for a real ray-sort.
            // Coarse on purpose: if even a 3-bit sort helps, a finer one will
            // help more, and if it does not, no finer sort will rescue it.
            uint64_t oct = (rays[i].dx < 0 ? 1u : 0u) | (rays[i].dy < 0 ? 2u : 0u) |
                           (rays[i].dz < 0 ? 4u : 0u);
            key[i] = (oct << 40) | m;
        } else {
            key[i] = m;
        }
    }
    std::stable_sort(idx.begin(), idx.end(),
                     [&](uint32_t a, uint32_t b) { return key[a] < key[b]; });
    return idx;
}

// Flatten the trace into the access stream the cache actually sees, given a
// ray admission order and an in-flight count.
static std::vector<uint32_t> build_stream(const std::vector<Record>& trace, size_t nrays,
                                          const std::vector<uint32_t>& order, unsigned inflight) {
    // Records are contiguous per ray and in ray order, so one pass indexes them.
    std::vector<uint32_t> begin(nrays + 1, 0);
    for (const Record& r : trace) begin[r.ray + 1]++;
    for (size_t i = 0; i < nrays; ++i) begin[i + 1] += begin[i];

    std::vector<uint32_t> stream;
    stream.reserve(trace.size());

    if (inflight <= 1) {
        for (uint32_t r : order)
            for (uint32_t k = begin[r]; k < begin[r + 1]; ++k) stream.push_back(trace[k].node);
        return stream;
    }

    // Round-robin over a window of `inflight` rays. A ray that finishes is
    // replaced immediately by the next in admission order, so the window stays
    // full -- which is what a traversal unit with N ray slots does.
    std::vector<uint32_t> cur(inflight), end(inflight);
    size_t next = 0;
    unsigned live = 0;
    for (unsigned s = 0; s < inflight && next < order.size(); ++s, ++next) {
        uint32_t r = order[next];
        cur[s] = begin[r];
        end[s] = begin[r + 1];
        ++live;
    }
    while (live > 0) {
        for (unsigned s = 0; s < inflight; ++s) {
            if (cur[s] >= end[s]) continue;
            stream.push_back(trace[cur[s]].node);
            ++cur[s];
            if (cur[s] >= end[s]) {
                if (next < order.size()) {
                    uint32_t r = order[next++];
                    cur[s] = begin[r];
                    end[s] = begin[r + 1];
                } else {
                    --live;
                }
            }
        }
    }
    return stream;
}

// ---------------------------------------------------------------------------
// Cache model
// ---------------------------------------------------------------------------

struct Config {
    uint32_t line_bytes;
    uint32_t cache_bytes;  // 0 => unbounded (the compulsory-miss reference)
    uint32_t assoc;        // 0 => fully associative
    uint32_t pin_depth;    // pin nodes with depth < pin_depth; 0 => none
    std::string order;
    uint32_t inflight;
};

struct Result {
    uint64_t accesses = 0;
    uint64_t pinned_hits = 0;
    uint64_t hits = 0;
    uint64_t misses = 0;
    uint64_t compulsory = 0;  // distinct lines touched by the cached portion
    uint64_t pinned_bytes = 0;
};

static Result simulate(const std::vector<uint32_t>& stream, const std::vector<uint32_t>& depth,
                       const Config& cfg) {
    Result r;
    const uint32_t nodes_per_line = cfg.line_bytes / NODE_BYTES;

    // The pinned region is dedicated BRAM, not part of the cache, so its cost
    // is reported separately and its accesses never touch the cache.
    if (cfg.pin_depth) {
        uint64_t n = 0;
        for (uint32_t d : depth)
            if (d < cfg.pin_depth) ++n;
        r.pinned_bytes = n * NODE_BYTES;
    }

    std::unordered_map<uint32_t, uint8_t> seen;  // for the compulsory count
    seen.reserve(1 << 16);

    const bool unbounded = cfg.cache_bytes == 0;
    const uint32_t nlines = unbounded ? 0 : cfg.cache_bytes / cfg.line_bytes;
    const bool full_assoc = unbounded || cfg.assoc == 0 || cfg.assoc >= nlines;

    // Fully associative: map + recency list. Used for the unbounded reference
    // and for the `assoc=full` column.
    std::list<uint32_t> lru;
    std::unordered_map<uint32_t, std::list<uint32_t>::iterator> tbl;

    // Set associative: flat ways array, linear scan, move-to-front on hit.
    const uint32_t nsets = (!full_assoc && cfg.assoc) ? nlines / cfg.assoc : 0;
    std::vector<uint32_t> ways;
    std::vector<uint32_t> fill;
    if (!full_assoc) {
        ways.assign(static_cast<size_t>(nsets) * cfg.assoc, 0xFFFFFFFFu);
        fill.assign(nsets, 0);
    }
    if (full_assoc) tbl.reserve(unbounded ? (1 << 20) : nlines * 2);

    for (uint32_t raw : stream) {
        uint32_t node = raw & ~LEAF_FLAG;
        ++r.accesses;

        if (cfg.pin_depth && depth[node] < cfg.pin_depth) {
            ++r.pinned_hits;
            continue;
        }

        uint32_t line = node / nodes_per_line;
        if (seen.emplace(line, 1).second) ++r.compulsory;

        if (full_assoc) {
            auto it = tbl.find(line);
            if (it != tbl.end()) {
                ++r.hits;
                lru.splice(lru.begin(), lru, it->second);
                continue;
            }
            ++r.misses;
            if (!unbounded && tbl.size() >= nlines) {
                tbl.erase(lru.back());
                lru.pop_back();
            }
            lru.push_front(line);
            tbl[line] = lru.begin();
        } else {
            uint32_t set = line % nsets;
            uint32_t* w = &ways[static_cast<size_t>(set) * cfg.assoc];
            uint32_t n = fill[set];
            uint32_t found = cfg.assoc;
            for (uint32_t i = 0; i < n; ++i)
                if (w[i] == line) { found = i; break; }
            if (found < cfg.assoc) {
                ++r.hits;
                for (uint32_t i = found; i > 0; --i) w[i] = w[i - 1];  // move to front
                w[0] = line;
            } else {
                ++r.misses;
                uint32_t last = n < cfg.assoc ? n : cfg.assoc - 1;
                if (n < cfg.assoc) fill[set] = n + 1;
                for (uint32_t i = last; i > 0; --i) w[i] = w[i - 1];
                w[0] = line;
            }
        }
    }
    return r;
}

// ---------------------------------------------------------------------------

static void usage() {
    std::printf(
        "usage: replay --scene FILE.obj --trace F.bin --rays F.csv [options]\n"
        "  --leaf N            leaf size the trace was built with (default 4)\n"
        "  --line B[,B..]      cache line bytes (default 32)\n"
        "  --kb K[,K..]        cache size in KB; 0 = unbounded (default 0,32,64,128,256,585)\n"
        "  --assoc A[,A..]     ways; 0 = fully associative (default 1,2,4,8,0)\n"
        "  --pin D[,D..]       pin nodes above depth D; 0 = none (default 0)\n"
        "  --order O[,O..]     scan|morton|dirbin (default scan)\n"
        "  --inflight N[,N..]  rays interleaved round-robin (default 1)\n"
        "  --tag STR           echoed into every output row\n"
        "  --threads N\n");
}

static std::vector<uint32_t> parse_u32(const char* s) {
    std::vector<uint32_t> v;
    std::string t(s);
    size_t p = 0;
    while (p <= t.size()) {
        size_t c = t.find(',', p);
        if (c == std::string::npos) c = t.size();
        if (c > p) v.push_back(static_cast<uint32_t>(std::strtoul(t.substr(p, c - p).c_str(), nullptr, 10)));
        p = c + 1;
    }
    return v;
}

static std::vector<std::string> parse_str(const char* s) {
    std::vector<std::string> v;
    std::string t(s);
    size_t p = 0;
    while (p <= t.size()) {
        size_t c = t.find(',', p);
        if (c == std::string::npos) c = t.size();
        if (c > p) v.push_back(t.substr(p, c - p));
        p = c + 1;
    }
    return v;
}

int main(int argc, char** argv) {
    std::string scene, trace_path, rays_path, tag = "-";
    int leaf = 4;
    std::vector<uint32_t> lines{32}, kbs{0, 32, 64, 128, 256, 585}, assocs{1, 2, 4, 8, 0}, pins{0},
        inflights{1};
    std::vector<std::string> orders{"scan"};
    unsigned nthreads = std::thread::hardware_concurrency();
    if (nthreads == 0) nthreads = 4;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--scene") scene = next();
        else if (a == "--trace") trace_path = next();
        else if (a == "--rays") rays_path = next();
        else if (a == "--leaf") leaf = std::atoi(next());
        else if (a == "--tag") tag = next();
        else if (a == "--line") lines = parse_u32(next());
        else if (a == "--kb") kbs = parse_u32(next());
        else if (a == "--assoc") assocs = parse_u32(next());
        else if (a == "--pin") pins = parse_u32(next());
        else if (a == "--order") orders = parse_str(next());
        else if (a == "--inflight") inflights = parse_u32(next());
        else if (a == "--threads") nthreads = std::atoi(next());
        else { usage(); return 2; }
    }
    if (scene.empty() || trace_path.empty() || rays_path.empty()) { usage(); return 2; }

    // The trace stores node indices, so the tree has to be rebuilt to know each
    // node's depth. Determinism matters here: same scene and same --leaf give
    // the same tree, which is why --leaf must match what the tracer used.
    Mesh mesh;
    std::string err;
    if (!load_obj(scene.c_str(), mesh, &err)) {
        std::fprintf(stderr, "error: %s\n", err.c_str());
        return 1;
    }
    BVH bvh = build_bvh(mesh, static_cast<uint32_t>(leaf));
    std::vector<uint32_t> depth(bvh.nodes.size());
    for (size_t i = 0; i < bvh.nodes.size(); ++i) depth[i] = bvh.nodes[i].depth;

    std::vector<Record> trace = read_trace(trace_path);
    std::vector<RayInfo> rays = read_rays(rays_path);
    if (trace.empty() || rays.empty()) {
        std::fprintf(stderr, "error: empty trace (%zu) or rays (%zu)\n", trace.size(), rays.size());
        return 1;
    }
    std::fprintf(stderr, "replay: %zu accesses, %zu rays, %zu bvh nodes\n", trace.size(),
                 rays.size(), bvh.nodes.size());

    std::printf("tag,order,inflight,line_bytes,cache_kb,assoc,pin_depth,accesses,pinned_hits,"
                "hits,misses,compulsory,pinned_bytes\n");

    // One access stream per (order, inflight); the cache configs share it.
    for (const std::string& order : orders) {
        std::vector<uint32_t> ord = ray_order(rays, order);
        for (uint32_t inf : inflights) {
            std::vector<uint32_t> stream = build_stream(trace, rays.size(), ord, inf);

            std::vector<Config> cfgs;
            for (uint32_t ln : lines)
                for (uint32_t kb : kbs)
                    for (uint32_t as : assocs)
                        for (uint32_t pin : pins) {
                            // A cache smaller than one line, or with fewer lines
                            // than ways, is not a configuration -- skip rather
                            // than emit a divide-by-zero row.
                            if (kb && (kb * 1024u < ln || (as && kb * 1024u / ln < as))) continue;
                            if (kb == 0 && as != 0) continue;  // unbounded is fully assoc only
                            cfgs.push_back(Config{ln, kb * 1024u, as, pin, order, inf});
                        }

            std::vector<Result> res(cfgs.size());
            std::vector<std::thread> pool;
            std::atomic<size_t> next_cfg{0};
            for (unsigned t = 0; t < nthreads; ++t)
                pool.emplace_back([&] {
                    for (;;) {
                        size_t i = next_cfg++;
                        if (i >= cfgs.size()) return;
                        res[i] = simulate(stream, depth, cfgs[i]);
                    }
                });
            for (std::thread& th : pool) th.join();

            for (size_t i = 0; i < cfgs.size(); ++i) {
                const Config& c = cfgs[i];
                const Result& r = res[i];
                std::printf("%s,%s,%u,%u,%u,%u,%u,%llu,%llu,%llu,%llu,%llu,%llu\n", tag.c_str(),
                            c.order.c_str(), c.inflight, c.line_bytes, c.cache_bytes / 1024u,
                            c.assoc, c.pin_depth, (unsigned long long)r.accesses,
                            (unsigned long long)r.pinned_hits, (unsigned long long)r.hits,
                            (unsigned long long)r.misses, (unsigned long long)r.compulsory,
                            (unsigned long long)r.pinned_bytes);
            }
            std::fflush(stdout);
        }
    }
    return 0;
}

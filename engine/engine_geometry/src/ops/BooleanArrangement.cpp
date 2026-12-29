#include "aether/geometry/BooleanArrangement.hpp"

#include "aether/geometry/Triangulation.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <iterator>
#include <numeric>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace aether::geometry {
namespace {

using Edge = std::pair<std::uint32_t, std::uint32_t>;
using Tri = std::array<std::uint32_t, 3>;

Edge edgeKey(std::uint32_t a, std::uint32_t b) { return {std::min(a, b), std::max(a, b)}; }

struct PointPool {
    std::vector<ExactPoint3H> points;
    std::vector<glm::dvec3> dbl;
    std::uint32_t add(const ExactPoint3H& p) {
        // Correctly rounded doubles of equal rationals are equal, so this is a safe prefilter.
        // shortcut: linear scan, hash on dbl when meshes reach thousands of vertices.
        const glm::dvec3 d = p.toDouble3();
        for (std::uint32_t i = 0; i < points.size(); ++i)
            if (dbl[i].x == d.x && dbl[i].y == d.y && dbl[i].z == d.z && samePoint(points[i], p)) return i;
        points.push_back(p);
        dbl.push_back(d);
        return static_cast<std::uint32_t>(points.size() - 1U);
    }
};

// Rounding is monotonic: a point exactly inside a box stays inside the rounded box.
bool inBox(const glm::dvec3& p, const glm::dvec3& lo, const glm::dvec3& hi) {
    return p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z;
}

bool strictlyOnEdge(const PointPool& pool, std::uint32_t v, std::uint32_t a, std::uint32_t b) {
    if (v == a || v == b) return false;
    if (!inBox(pool.dbl[v], glm::min(pool.dbl[a], pool.dbl[b]), glm::max(pool.dbl[a], pool.dbl[b]))) return false;
    return pointOnSegment3dH(pool.points[v], pool.points[a], pool.points[b], true);
}

bool finite3(const glm::dvec3& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

double triangleArea(const glm::dvec3& a, const glm::dvec3& b, const glm::dvec3& c) {
    return 0.5 * glm::length(glm::cross(b - a, c - a));
}

void faceLoopMap(const BMFace& face,
                 std::unordered_map<const BMVert*, const BMLoop*>& out,
                 std::size_t& maxLayers) {
    out.clear();
    maxLayers = 0;
    const BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree && loop; ++i, loop = loop->next) {
        out.emplace(loop->vert, loop);
        maxLayers = std::max(maxLayers, loop->uv.size());
    }
}

bool extractMesh(const BMesh& mesh, std::uint8_t meshId,
                 PointPool& pool, std::vector<SourceTriangle>& out,
                 std::string& error) {
    if (mesh.faces().empty()) {
        error = meshId == 0 ? "input mesh A has no live faces" : "input mesh B has no live faces";
        return false;
    }
    for (const BMFace* face : mesh.faces()) {
        if (!face || !face->loop || face->degree < 3) {
            error = "input contains an invalid or degenerate face";
            return false;
        }
        std::vector<std::array<BMVert*, 3>> triangles;
        if (!triangulateFaceEarClip(*face, triangles) || triangles.empty()) {
            error = "ear-clipping triangulation failed for face id " + std::to_string(face->id);
            return false;
        }
        std::unordered_map<const BMVert*, const BMLoop*> loops;
        std::size_t layerCount = 0;
        faceLoopMap(*face, loops, layerCount);
        for (const auto& tri : triangles) {
            SourceTriangle src;
            src.meshId = meshId;
            src.sourceFace = mesh.handle(face);
            src.aabbMin = glm::dvec3(std::numeric_limits<double>::infinity());
            src.aabbMax = glm::dvec3(-std::numeric_limits<double>::infinity());
            ExactPoint3H p[3];
            for (int i = 0; i < 3; ++i) {
                BMVert* v = tri[static_cast<std::size_t>(i)];
                if (!v || !finite3(v->co)) {
                    error = "input contains a NaN/Inf vertex position";
                    return false;
                }
                p[i] = ExactPoint3H::fromDouble3(v->co);
                src.sourceVerts[static_cast<std::size_t>(i)] = mesh.handle(v);
                src.exactVertIds[static_cast<std::size_t>(i)] = pool.add(p[i]);
                src.aabbMin = glm::min(src.aabbMin, v->co);
                src.aabbMax = glm::max(src.aabbMax, v->co);
                src.weights[static_cast<std::size_t>(i)] = v->weights.empty() ? 0.0F : v->weights.front();
            }
            try {
                src.plane = planeFromTriangle(p[0], p[1], p[2]);
            } catch (const std::exception&) {
                error = "input contains an exactly collinear triangle";
                return false;
            }
            src.dropAxis = dominantAxis(src.plane);
            src.uvPerLayer.resize(layerCount);
            for (int corner = 0; corner < 3; ++corner) {
                const auto it = loops.find(tri[static_cast<std::size_t>(corner)]);
                if (it == loops.end()) continue;
                const auto& uv = it->second->uv;
                for (std::size_t layer = 0; layer < layerCount; ++layer) {
                    const glm::dvec2 value = layer < uv.size() ? uv[layer] : glm::dvec2(0.0, 0.0);
                    src.uvPerLayer[layer][static_cast<std::size_t>(corner)] = glm::vec2(static_cast<float>(value.x), static_cast<float>(value.y));
                }
            }
            out.push_back(std::move(src));
        }
    }
    return true;
}

struct DoubleAabb {
    std::array<double, 3> min{};
    std::array<double, 3> max{};
};

DoubleAabb paddedAabb(const SourceTriangle& triangle, double pad) {
    return {{{triangle.aabbMin.x - pad, triangle.aabbMin.y - pad, triangle.aabbMin.z - pad}},
            {{triangle.aabbMax.x + pad, triangle.aabbMax.y + pad, triangle.aabbMax.z + pad}}};
}

bool overlaps(const DoubleAabb& a, const DoubleAabb& b) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
        if (a.max[axis] < b.min[axis] || b.max[axis] < a.min[axis]) return false;
    }
    return true;
}

struct BvhNode {
    DoubleAabb bounds;
    std::uint32_t left = 0;
    std::uint32_t right = 0;
    std::uint32_t begin = 0;
    std::uint32_t count = 0;
    bool leaf = false;
};

class TriangleBvh {
public:
    TriangleBvh(const std::vector<SourceTriangle>& triangles, double pad)
        : triangles_(triangles), pad_(pad) {
        indices_.resize(triangles.size());
        std::iota(indices_.begin(), indices_.end(), 0U);
        if (!indices_.empty()) {
            nodes_.reserve(indices_.size() * 2U);
            root_ = build(0U, static_cast<std::uint32_t>(indices_.size()));
        }
    }

    void query(const SourceTriangle& triangle, std::vector<std::uint32_t>& out) const {
        if (nodes_.empty()) return;
        const DoubleAabb queryBox = paddedAabb(triangle, pad_);
        std::vector<std::uint32_t> stack;
        stack.reserve(64);
        stack.push_back(root_);
        while (!stack.empty()) {
            const std::uint32_t nodeIndex = stack.back();
            stack.pop_back();
            const BvhNode& node = nodes_[nodeIndex];
            if (!overlaps(queryBox, node.bounds)) continue;
            if (node.leaf) {
                for (std::uint32_t i = 0; i < node.count; ++i) {
                    const std::uint32_t triangleIndex = indices_[node.begin + i];
                    if (overlaps(queryBox, paddedAabb(triangles_[triangleIndex], pad_)))
                        out.push_back(triangleIndex);
                }
            } else {
                // Push larger child first only as a traversal optimization; output is sorted later.
                stack.push_back(node.right);
                stack.push_back(node.left);
            }
        }
    }

private:
    std::uint32_t build(std::uint32_t begin, std::uint32_t end) {
        const std::uint32_t nodeIndex = static_cast<std::uint32_t>(nodes_.size());
        nodes_.push_back({});
        DoubleAabb bounds = paddedAabb(triangles_[indices_[begin]], pad_);
        std::array<double, 3> centroidMin{};
        std::array<double, 3> centroidMax{};
        for (std::size_t axis = 0; axis < 3; ++axis) {
            centroidMin[axis] = centroidMax[axis] =
                (triangles_[indices_[begin]].aabbMin[static_cast<int>(axis)] +
                 triangles_[indices_[begin]].aabbMax[static_cast<int>(axis)]) * 0.5;
        }
        for (std::uint32_t i = begin + 1U; i < end; ++i) {
            const SourceTriangle& tri = triangles_[indices_[i]];
            const DoubleAabb box = paddedAabb(tri, pad_);
            for (std::size_t axis = 0; axis < 3; ++axis) {
                bounds.min[axis] = std::min(bounds.min[axis], box.min[axis]);
                bounds.max[axis] = std::max(bounds.max[axis], box.max[axis]);
                const double centroid = (tri.aabbMin[static_cast<int>(axis)] +
                                          tri.aabbMax[static_cast<int>(axis)]) * 0.5;
                centroidMin[axis] = std::min(centroidMin[axis], centroid);
                centroidMax[axis] = std::max(centroidMax[axis], centroid);
            }
        }
        BvhNode& node = nodes_[nodeIndex];
        node.bounds = bounds;
        const std::uint32_t count = end - begin;
        if (count <= 8U) {
            node.begin = begin;
            node.count = count;
            node.leaf = true;
            return nodeIndex;
        }
        std::size_t axis = 0;
        if (centroidMax[1] - centroidMin[1] > centroidMax[axis] - centroidMin[axis]) axis = 1;
        if (centroidMax[2] - centroidMin[2] > centroidMax[axis] - centroidMin[axis]) axis = 2;
        const std::uint32_t middle = begin + count / 2U;
        std::nth_element(indices_.begin() + begin, indices_.begin() + middle, indices_.begin() + end,
            [&](std::uint32_t lhs, std::uint32_t rhs) {
                const SourceTriangle& a = triangles_[lhs];
                const SourceTriangle& b = triangles_[rhs];
                const double ca = (a.aabbMin[static_cast<int>(axis)] + a.aabbMax[static_cast<int>(axis)]) * 0.5;
                const double cb = (b.aabbMin[static_cast<int>(axis)] + b.aabbMax[static_cast<int>(axis)]) * 0.5;
                return ca == cb ? lhs < rhs : ca < cb;
            });
        const std::uint32_t left = build(begin, middle);
        const std::uint32_t right = build(middle, end);
        nodes_[nodeIndex].left = left;
        nodes_[nodeIndex].right = right;
        return nodeIndex;
    }

    const std::vector<SourceTriangle>& triangles_;
    double pad_;
    std::vector<std::uint32_t> indices_;
    std::vector<BvhNode> nodes_;
    std::uint32_t root_ = 0;
};

double arrangementPad(const std::vector<SourceTriangle>& a, const std::vector<SourceTriangle>& b) {
    double maxAbsCoord = 0.0;
    auto consume = [&](const std::vector<SourceTriangle>& triangles) {
        for (const SourceTriangle& triangle : triangles) {
            for (int axis = 0; axis < 3; ++axis) {
                maxAbsCoord = std::max(maxAbsCoord, std::abs(triangle.aabbMin[axis]));
                maxAbsCoord = std::max(maxAbsCoord, std::abs(triangle.aabbMax[axis]));
            }
        }
    };
    consume(a);
    consume(b);
    // Conservative tolerance is part of exact-arrangement's contact semantics.
    return std::max(1e-9, maxAbsCoord * 1e-12);
}

std::array<ExactPoint3H, 3> trianglePoints(const SourceTriangle& t,
                                          const PointPool& pool) {
    return {pool.points[t.exactVertIds[0]], pool.points[t.exactVertIds[1]],
            pool.points[t.exactVertIds[2]]};
}

void uniquePush(std::vector<ExactPoint3H>& points, const ExactPoint3H& p) {
    for (const auto& existing : points) if (samePoint(existing, p)) return;
    points.push_back(p);
}

std::vector<ExactPoint3H> sectionWithPlane(const std::array<ExactPoint3H, 3>& tri,
                                           const ExactPlane& plane) {
    std::vector<ExactPoint3H> points;
    auto eval = [&plane](const ExactPoint3H& p) {
        return plane.nx * p.x + plane.ny * p.y + plane.nz * p.z + plane.d * p.w;
    };
    ExactInt f[3] = {eval(tri[0]), eval(tri[1]), eval(tri[2])};
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        if (f[i].isZero()) uniquePush(points, tri[i]);
        if (f[i].sign() * f[j].sign() < 0) {
            ExactPoint3H q;
            if (intersectLinePlaneH(tri[i], tri[j], plane, q)) uniquePush(points, q);
        }
    }
    return points;
}

// Each edge of one triangle clipped to the other is a constraint for both.
bool coplanarPairFeatures(const std::array<ExactPoint3H, 3>& a,
                          const std::array<ExactPoint3H, 3>& b,
                          const SourceTriangle& ta, PointPool& pool,
                          std::vector<Edge>& edges) {
    bool any = false;
    const int drop = ta.dropAxis;
    auto addClippedEdges = [&](const std::array<ExactPoint3H, 3>& subject,
                               const std::array<ExactPoint3H, 3>& clip) {
        for (int e = 0; e < 3; ++e) {
            std::vector<ExactPoint3H> onEdge;
            const auto& p0 = subject[e]; const auto& p1 = subject[(e + 1) % 3];
            for (const auto* p : {&p0, &p1})
                if (pointInTriangle2dH(*p, clip[0], clip[1], clip[2], drop) != ExactSign::Negative)
                    uniquePush(onEdge, *p);
            for (int k = 0; k < 3; ++k) {
                ExactPoint3H q;
                if (intersectSegments2dOnPlaneH(p0, p1, clip[k], clip[(k + 1) % 3], ta.plane, drop, q))
                    uniquePush(onEdge, q);
            }
            if (onEdge.empty()) continue;
            any = true;
            // Lexicographic order is monotone along any segment; a single axis may be constant.
            const auto [lo, hi] = std::minmax_element(onEdge.begin(), onEdge.end(),
                [](const auto& x, const auto& y) { return lexCompare3d(x, y) < 0; });
            const auto id0 = pool.add(*lo), id1 = pool.add(*hi);
            if (id0 != id1) edges.push_back(edgeKey(id0, id1));
        }
    };
    addClippedEdges(b, a);
    addClippedEdges(a, b);
    return any;
}

bool transversalPairFeatures(const std::array<ExactPoint3H, 3>& a,
                              const std::array<ExactPoint3H, 3>& b,
                              const SourceTriangle& ta, const SourceTriangle& tb,
                              PointPool& pool,
                              std::vector<std::pair<std::uint32_t, std::uint32_t>>& edges) {
    auto pa = sectionWithPlane(a, tb.plane);
    auto pb = sectionWithPlane(b, ta.plane);
    if (pa.empty() || pb.empty()) return false;
    const ExactInt cx = ta.plane.ny * tb.plane.nz - ta.plane.nz * tb.plane.ny;
    const ExactInt cy = ta.plane.nz * tb.plane.nx - ta.plane.nx * tb.plane.nz;
    const ExactInt cz = ta.plane.nx * tb.plane.ny - ta.plane.ny * tb.plane.nx;
    ExactInt absN[3] = {cx.abs(), cy.abs(), cz.abs()};
    int axis = 0;
    if (absN[1] > absN[axis]) axis = 1;
    if (absN[2] > absN[axis]) axis = 2;
    if (absN[axis].isZero()) return false;
    auto minmax = [axis](std::vector<ExactPoint3H>& v) {
        std::sort(v.begin(), v.end(), [axis](const auto& x, const auto& y) {
            return compareCoord(x, y, axis) < 0;
        });
        return std::pair<ExactPoint3H, ExactPoint3H>{v.front(), v.back()};
    };
    auto ia = minmax(pa); auto ib = minmax(pb);
    ExactPoint3H lo = compareCoord(ia.first, ib.first, axis) >= 0 ? ia.first : ib.first;
    ExactPoint3H hi = compareCoord(ia.second, ib.second, axis) <= 0 ? ia.second : ib.second;
    const int order = compareCoord(lo, hi, axis);
    if (order > 0) return false;
    const std::uint32_t id0 = pool.add(lo);
    if (order == 0) {
        (void)pool.add(hi);
        return true;
    }
    const std::uint32_t id1 = pool.add(hi);
    if (id0 != id1) edges.emplace_back(std::min(id0, id1), std::max(id0, id1));
    return true;
}

// ---------------------------------------------------------------- Phase 4

struct TriWork {
    std::set<std::uint32_t> extra;   // non-corner vertices on this triangle
    std::set<Edge> constraints;      // intersection segments
    std::set<Edge> injected;         // mesh-A edges imposed on a coplanar B triangle
    std::vector<Tri> subs;           // output, source winding
    bool coplanarCandidate = false;
};

bool isCorner(const SourceTriangle& t, std::uint32_t v) {
    return t.exactVertIds[0] == v || t.exactVertIds[1] == v || t.exactVertIds[2] == v;
}

bool hasVert(const SourceTriangle& t, const TriWork& w, std::uint32_t v) {
    return isCorner(t, v) || w.extra.count(v) != 0;
}

// Attaching a vertex to every triangle that contains it covers original-edge,
// coplanar and transversal propagation with one rule.
void attachVertex(std::uint32_t v, const std::vector<SourceTriangle>& src,
                  std::vector<TriWork>& work, const PointPool& pool) {
    const ExactPoint3H& p = pool.points[v];
    for (std::size_t i = 0; i < src.size(); ++i) {
        const SourceTriangle& t = src[i];
        if (isCorner(t, v) || !inBox(pool.dbl[v], t.aabbMin, t.aabbMax)) continue;
        if (!(t.plane.nx * p.x + t.plane.ny * p.y + t.plane.nz * p.z + t.plane.d * p.w).isZero()) continue;
        if (pointInTriangle2dH(p, pool.points[t.exactVertIds[0]], pool.points[t.exactVertIds[1]],
                               pool.points[t.exactVertIds[2]], t.dropAxis) != ExactSign::Negative)
            work[i].extra.insert(v);
    }
}

std::set<Edge> splitAtVertices(const std::set<Edge>& in, const SourceTriangle& t,
                               const TriWork& w, const PointPool& pool) {
    std::vector<std::uint32_t> verts(t.exactVertIds.begin(), t.exactVertIds.end());
    verts.insert(verts.end(), w.extra.begin(), w.extra.end());
    std::set<Edge> out;
    std::vector<Edge> todo(in.begin(), in.end());
    while (!todo.empty()) {
        const Edge e = todo.back();
        todo.pop_back();
        if (e.first == e.second) continue;
        bool split = false;
        for (const std::uint32_t v : verts) {
            if (!strictlyOnEdge(pool, v, e.first, e.second)) continue;
            todo.push_back(edgeKey(e.first, v));
            todo.push_back(edgeKey(v, e.second));
            split = true;
            break;
        }
        if (!split) out.insert(e);
    }
    return out;
}

// Runs until no pass creates a new vertex. `processed` = pool points already attached.
bool splitToFixedPoint(const std::vector<SourceTriangle>& src, std::vector<TriWork>& work,
                       PointPool& pool, std::size_t& processed) {
    constexpr int kMaxPasses = 32;
    for (int pass = 0; pass < kMaxPasses; ++pass) {
        for (; processed < pool.points.size(); ++processed)
            attachVertex(static_cast<std::uint32_t>(processed), src, work, pool);
        for (std::size_t i = 0; i < src.size(); ++i) {
            TriWork& w = work[i];
            const SourceTriangle& t = src[i];
            w.constraints = splitAtVertices(w.constraints, t, w, pool);
            w.injected = splitAtVertices(w.injected, t, w, pool);
            std::set<Edge> all = w.constraints;
            all.insert(w.injected.begin(), w.injected.end());
            for (auto a = all.begin(); a != all.end(); ++a) {
                for (auto b = std::next(a); b != all.end(); ++b) {
                    if (a->first == b->first || a->first == b->second ||
                        a->second == b->first || a->second == b->second) continue;
                    const auto sa = orient2dH(pool.points[a->first], pool.points[a->second], pool.points[b->first], t.dropAxis);
                    const auto sb = orient2dH(pool.points[a->first], pool.points[a->second], pool.points[b->second], t.dropAxis);
                    if (static_cast<int>(sa) * static_cast<int>(sb) >= 0) continue;
                    ExactPoint3H x;
                    bool proper = false;
                    if (intersectSegments2dOnPlaneH(pool.points[a->first], pool.points[a->second],
                                                    pool.points[b->first], pool.points[b->second],
                                                    t.plane, t.dropAxis, x, &proper) && proper)
                        (void)pool.add(x);
                }
            }
        }
        if (processed == pool.points.size()) return true;
    }
    return false;
}

// ---------------------------------------------------------------- Phase 5

struct Triangulator {
    const PointPool& pool;
    int drop;
    std::vector<Tri> tris; // always CCW in the projection

    int side(std::uint32_t a, std::uint32_t b, std::uint32_t c) const {
        return static_cast<int>(orient2dH(pool.points[a], pool.points[b], pool.points[c], drop));
    }

    bool insert(std::uint32_t v) {
        std::vector<Tri> next;
        bool used = false;
        // On an edge (boundary: 1 triangle, interior: 2): split each into two.
        for (const Tri& t : tris) {
            int hit = -1;
            for (int e = 0; e < 3 && hit < 0; ++e)
                if (strictlyOnEdge(pool, v, t[e], t[(e + 1) % 3])) hit = e;
            if (hit < 0) { next.push_back(t); continue; }
            const std::uint32_t a = t[hit], b = t[(hit + 1) % 3], c = t[(hit + 2) % 3];
            next.push_back({a, v, c});
            next.push_back({v, b, c});
            used = true;
        }
        if (!used) {
            for (std::size_t i = 0; i < next.size(); ++i) {
                const Tri t = next[i];
                if (side(t[0], t[1], v) > 0 && side(t[1], t[2], v) > 0 && side(t[2], t[0], v) > 0) {
                    next[i] = {t[0], t[1], v};
                    next.push_back({t[1], t[2], v});
                    next.push_back({t[2], t[0], v});
                    used = true;
                    break;
                }
            }
        }
        tris = std::move(next);
        return used;
    }

    // Finds the triangle holding directed edge a->b; returns its third vertex.
    bool across(std::uint32_t a, std::uint32_t b, std::size_t& index, std::uint32_t& third) const {
        for (std::size_t i = 0; i < tris.size(); ++i)
            for (int e = 0; e < 3; ++e)
                if (tris[i][e] == a && tris[i][(e + 1) % 3] == b) {
                    index = i;
                    third = tris[i][(e + 2) % 3];
                    return true;
                }
        return false;
    }

    // Collinear-safe ear clipping of one CCW pseudo-polygon of the cavity.
    bool clipEars(std::vector<std::uint32_t> poly) {
        while (poly.size() >= 3) {
            const std::size_t n = poly.size();
            bool cut = false;
            for (std::size_t i = 0; i < n && !cut; ++i) {
                const std::uint32_t p = poly[(i + n - 1) % n], q = poly[i], r = poly[(i + 1) % n];
                if (side(p, q, r) <= 0) continue;
                bool blocked = false;
                for (const std::uint32_t o : poly) {
                    if (o == p || o == q || o == r) continue;
                    if (pointInTriangle2dH(pool.points[o], pool.points[p], pool.points[q], pool.points[r], drop) == ExactSign::Positive ||
                        strictlyOnEdge(pool, o, p, r)) { blocked = true; break; }
                }
                if (blocked) continue;
                tris.push_back({p, q, r});
                poly.erase(poly.begin() + static_cast<std::ptrdiff_t>(i));
                cut = true;
            }
            if (!cut) return false;
            if (poly.size() < 3) break;
        }
        return true;
    }

    bool recover(std::uint32_t u, std::uint32_t v) {
        std::size_t index = 0;
        std::uint32_t third = 0;
        if (across(u, v, index, third) || across(v, u, index, third)) return true;
        // Anglada: march the triangle strip crossed by u-v.
        std::uint32_t right = 0, left = 0;
        std::vector<std::size_t> cavity;
        for (std::size_t i = 0; i < tris.size() && cavity.empty(); ++i)
            for (int e = 0; e < 3; ++e) {
                if (tris[i][e] != u) continue;
                const std::uint32_t a = tris[i][(e + 1) % 3], b = tris[i][(e + 2) % 3];
                if (side(u, v, a) < 0 && side(u, v, b) > 0 && side(a, b, u) * side(a, b, v) < 0) {
                    right = a; left = b;
                    cavity.push_back(i);
                }
            }
        if (cavity.empty()) return false;
        std::vector<std::uint32_t> rights{right}, lefts{left};
        for (std::size_t step = 0; step <= tris.size(); ++step) {
            if (!across(left, right, index, third)) return false;
            cavity.push_back(index);
            if (third == v) break;
            const int s = side(u, v, third);
            if (s == 0) return false;
            if (s > 0) { left = third; lefts.push_back(third); }
            else { right = third; rights.push_back(third); }
        }
        if (third != v) return false;
        std::sort(cavity.rbegin(), cavity.rend());
        for (const std::size_t i : cavity) tris.erase(tris.begin() + static_cast<std::ptrdiff_t>(i));
        std::vector<std::uint32_t> below{u};
        below.insert(below.end(), rights.begin(), rights.end());
        below.push_back(v);
        std::vector<std::uint32_t> above{v};
        above.insert(above.end(), lefts.rbegin(), lefts.rend());
        above.push_back(u);
        return clipEars(std::move(below)) && clipEars(std::move(above));
    }

    // Flip unconstrained diagonals to the lexicographically smaller one.
    // Keys strictly decrease, so this terminates.
    void canonicalize(const std::set<Edge>& fixed) {
        auto diagonalLess = [this](Edge x, Edge y) {
            const auto& p = pool.points;
            if (lexCompare3d(p[x.second], p[x.first]) < 0) std::swap(x.first, x.second);
            if (lexCompare3d(p[y.second], p[y.first]) < 0) std::swap(y.first, y.second);
            const int c = lexCompare3d(p[x.first], p[y.first]);
            return c != 0 ? c < 0 : lexCompare3d(p[x.second], p[y.second]) < 0;
        };
        bool changed = true;
        while (changed) {
            changed = false;
            for (std::size_t i = 0; i < tris.size() && !changed; ++i)
                for (int e = 0; e < 3; ++e) {
                    const std::uint32_t a = tris[i][e], b = tris[i][(e + 1) % 3], c = tris[i][(e + 2) % 3];
                    std::size_t j = 0;
                    std::uint32_t d = 0;
                    if (fixed.count(edgeKey(a, b)) || !across(b, a, j, d)) continue;
                    if (side(c, a, d) <= 0 || side(d, b, c) <= 0 || !diagonalLess({c, d}, {a, b})) continue;
                    tris[i] = {c, a, d};
                    tris[j] = {d, b, c};
                    changed = true;
                    break;
                }
        }
    }
};

bool triangulateSource(const SourceTriangle& t, TriWork& w, const PointPool& pool, std::string& error) {
    w.subs.clear();
    Tri c = t.exactVertIds;
    Triangulator tg{pool, t.dropAxis, {}};
    const int s = tg.side(c[0], c[1], c[2]);
    if (s == 0) { error = "source triangle is degenerate in its projection"; return false; }
    const bool flipped = s < 0;
    if (flipped) std::swap(c[1], c[2]);
    tg.tris.push_back(c);
    for (const std::uint32_t v : w.extra)
        if (!tg.insert(v)) { error = "vertex insertion failed (vertex " + std::to_string(v) + ")"; return false; }
    std::set<Edge> fixed = w.constraints;
    fixed.insert(w.injected.begin(), w.injected.end());
    for (const Edge& e : fixed)
        if (!tg.recover(e.first, e.second)) {
            error = "constraint recovery failed for edge " + std::to_string(e.first) + "-" + std::to_string(e.second);
            return false;
        }
    if (w.coplanarCandidate) tg.canonicalize(fixed);
    for (Tri tri : tg.tris) {
        if (tg.side(tri[0], tri[1], tri[2]) <= 0) { error = "triangulation produced a non-positive triangle"; return false; }
        if (flipped) std::swap(tri[1], tri[2]);
        w.subs.push_back(tri);
    }
    return true;
}

bool makeSubTriangle(const SourceTriangle& src, std::uint32_t sourceIndex, const Tri& ids,
                     const PointPool& pool, SubTriangle& sub) {
    sub.meshId = src.meshId;
    sub.sourceTriIndex = sourceIndex;
    sub.sourceFace = src.sourceFace;
    sub.exactVertIds = ids;
    sub.uvPerLayer.resize(src.uvPerLayer.size());
    const int u = (src.dropAxis + 1) % 3, v = (src.dropAxis + 2) % 3;
    const glm::dvec3 a = pool.dbl[src.exactVertIds[0]], b = pool.dbl[src.exactVertIds[1]], c = pool.dbl[src.exactVertIds[2]];
    const double den = (b[u] - a[u]) * (c[v] - a[v]) - (b[v] - a[v]) * (c[u] - a[u]);
    for (int corner = 0; corner < 3; ++corner) {
        std::array<double, 3> bary{0.0, 0.0, 0.0};
        const std::uint32_t id = ids[corner];
        if (isCorner(src, id)) {
            for (int k = 0; k < 3; ++k) if (src.exactVertIds[k] == id) bary[k] = 1.0;
        } else {
            const glm::dvec3 p = pool.dbl[id];
            const double l1 = ((p[u] - a[u]) * (c[v] - a[v]) - (p[v] - a[v]) * (c[u] - a[u])) / den;
            const double l2 = ((b[u] - a[u]) * (p[v] - a[v]) - (b[v] - a[v]) * (p[u] - a[u])) / den;
            bary = {1.0 - l1 - l2, l1, l2};
            double sum = 0.0;
            for (double& x : bary) {
                if (!std::isfinite(x)) return false;
                x = std::clamp(x, 0.0, 1.0);
                sum += x;
            }
            if (!(sum > 0.0)) return false;
            for (double& x : bary) x /= sum;
        }
        double weight = 0.0;
        for (int k = 0; k < 3; ++k) weight += bary[k] * src.weights[k];
        sub.weights[corner] = static_cast<float>(weight);
        for (std::size_t layer = 0; layer < src.uvPerLayer.size(); ++layer) {
            double x = 0.0, y = 0.0;
            for (int k = 0; k < 3; ++k) {
                x += bary[k] * src.uvPerLayer[layer][k].x;
                y += bary[k] * src.uvPerLayer[layer][k].y;
            }
            sub.uvPerLayer[layer][corner] = glm::vec2(static_cast<float>(x), static_cast<float>(y));
        }
    }
    return true;
}

// ---------------------------------------------------------------- Audit

struct MeshAudit {
    std::uint32_t tJunctions = 0, unmatched = 0, badTris = 0;
    double areaBefore = 0.0, areaAfter = 0.0;
    std::set<Edge> edges;
};

MeshAudit auditMesh(const std::vector<SubTriangle>& tris, const std::vector<SourceTriangle>& src,
                    const PointPool& pool) {
    MeshAudit out;
    std::map<Edge, std::pair<int, int>> source, result; // uses per direction
    auto count = [](std::map<Edge, std::pair<int, int>>& m, std::uint32_t a, std::uint32_t b) {
        auto& n = m[edgeKey(a, b)];
        ++(a < b ? n.first : n.second);
    };
    for (const auto& t : src) {
        const auto& ids = t.exactVertIds;
        out.areaBefore += triangleArea(pool.dbl[ids[0]], pool.dbl[ids[1]], pool.dbl[ids[2]]);
        for (int e = 0; e < 3; ++e) count(source, ids[e], ids[(e + 1) % 3]);
    }
    const bool closed = std::all_of(source.begin(), source.end(), [](const auto& kv) {
        return kv.second == std::pair<int, int>{1, 1};
    });
    std::set<std::uint32_t> used;
    for (const auto& tri : tris) {
        const auto& ids = tri.exactVertIds;
        if (tri.sourceTriIndex >= src.size() || ids[0] >= pool.points.size() ||
            ids[1] >= pool.points.size() || ids[2] >= pool.points.size()) { ++out.badTris; continue; }
        const SourceTriangle& parent = src[tri.sourceTriIndex];
        const auto& c = parent.exactVertIds;
        const auto expected = orient2dH(pool.points[c[0]], pool.points[c[1]], pool.points[c[2]], parent.dropAxis);
        bool good = orient2dH(pool.points[ids[0]], pool.points[ids[1]], pool.points[ids[2]], parent.dropAxis) == expected;
        for (const std::uint32_t id : ids) { // every corner must lie on the parent triangle
            const ExactPoint3H& p = pool.points[id];
            const ExactPlane& pl = parent.plane;
            good = good && (pl.nx * p.x + pl.ny * p.y + pl.nz * p.z + pl.d * p.w).isZero() &&
                   pointInTriangle2dH(p, pool.points[c[0]], pool.points[c[1]], pool.points[c[2]], parent.dropAxis) != ExactSign::Negative;
        }
        if (!good) ++out.badTris;
        out.areaAfter += triangleArea(pool.dbl[ids[0]], pool.dbl[ids[1]], pool.dbl[ids[2]]);
        for (int e = 0; e < 3; ++e) {
            used.insert(ids[e]);
            count(result, ids[e], ids[(e + 1) % 3]);
        }
    }
    for (const auto& [edge, n] : result) {
        out.edges.insert(edge);
        for (const std::uint32_t v : used)
            if (strictlyOnEdge(pool, v, edge.first, edge.second)) ++out.tJunctions;
        if (n == std::pair<int, int>{1, 1}) continue;
        // An open input may keep boundary edges, but only along its own boundary.
        bool onBoundary = false;
        if (!closed && n.first + n.second == 1) {
            auto covers = [&](const Edge& s, std::uint32_t v) {
                return v == s.first || v == s.second || strictlyOnEdge(pool, v, s.first, s.second);
            };
            for (const auto& [s, m] : source)
                if (m.first + m.second == 1 && covers(s, edge.first) && covers(s, edge.second)) onBoundary = true;
        }
        if (!onBoundary) ++out.unmatched;
    }
    return out;
}

} // namespace

ArrangementResult buildExactArrangement(const BMesh& meshA, const BMesh& meshB) {
    ArrangementResult result;
    PointPool pool;
    std::vector<SourceTriangle> trisA, trisB;
    if (!extractMesh(meshA, 0, pool, trisA, result.message) ||
        !extractMesh(meshB, 1, pool, trisB, result.message)) return result;
    result.stats.inputTrisA = static_cast<std::uint32_t>(trisA.size());
    result.stats.inputTrisB = static_cast<std::uint32_t>(trisB.size());

    std::vector<SourceTriangle> src = trisA;
    src.insert(src.end(), trisB.begin(), trisB.end());
    std::vector<TriWork> work(src.size());
    const std::size_t nA = trisA.size();

    const double broadPhasePad = arrangementPad(trisA, trisB);
    TriangleBvh bvhB(trisB, broadPhasePad);
    std::vector<std::pair<std::uint32_t, std::uint32_t>> candidatePairs;
    std::vector<std::uint32_t> candidates;
    for (std::size_t i = 0; i < nA; ++i) {
        candidates.clear();
        bvhB.query(src[i], candidates);
        for (const std::uint32_t candidateB : candidates)
            candidatePairs.emplace_back(static_cast<std::uint32_t>(i), candidateB);
    }
    std::sort(candidatePairs.begin(), candidatePairs.end());

    for (const auto& [triA, triB] : candidatePairs) {
        const std::size_t i = triA;
        const std::size_t j = nA + triB;
        const SourceTriangle& ta = src[i];
        const SourceTriangle& tb = src[j];
        ++result.stats.candidatePairs;
        const auto a = trianglePoints(ta, pool);
        const auto b = trianglePoints(tb, pool);
        auto oneStrictSide = [](const std::array<ExactPoint3H, 3>& t, const std::array<ExactPoint3H, 3>& q) {
            const ExactSign s = orient3dH(t[0], t[1], t[2], q[0]);
            return s != ExactSign::Zero && s == orient3dH(t[0], t[1], t[2], q[1]) &&
                   s == orient3dH(t[0], t[1], t[2], q[2]);
        };
        if (oneStrictSide(a, b) || oneStrictSide(b, a)) continue;
        std::vector<Edge> edges;
        bool hit = false;
        if (ta.plane == tb.plane) {
            ++result.stats.coplanarPairs;
            hit = coplanarPairFeatures(a, b, ta, pool, edges);
            if (hit) work[i].coplanarCandidate = work[j].coplanarCandidate = true;
        } else {
            hit = transversalPairFeatures(a, b, ta, tb, pool, edges);
        }
        if (hit) ++result.stats.intersectingPairs;
        work[i].constraints.insert(edges.begin(), edges.end());
        work[j].constraints.insert(edges.begin(), edges.end());
    }

    // Phase 4.
    std::size_t processed = 0;
    if (!splitToFixedPoint(src, work, pool, processed)) {
        result.message = "edge splitting did not reach a fixed point";
        return result;
    }

    // Phases 5 and 6. A is triangulated first and its edges are imposed on coplanar B
    // triangles, so shared regions match 1-to-1 by construction.
    bool stable = false;
    for (int round = 0; round < 4 && !stable; ++round) {
        for (std::size_t i = 0; i < nA; ++i)
            if (!triangulateSource(src[i], work[i], pool, result.message)) return result;
        for (std::size_t j = nA; j < src.size(); ++j) {
            work[j].injected.clear();
            if (!work[j].coplanarCandidate) continue;
            for (std::size_t i = 0; i < nA; ++i) {
                if (!(src[i].plane == src[j].plane)) continue;
                for (const Tri& t : work[i].subs)
                    for (int e = 0; e < 3; ++e) {
                        const std::uint32_t u = t[e], v = t[(e + 1) % 3];
                        // Triangles are convex: both ends inside means the edge is inside.
                        if (hasVert(src[j], work[j], u) && hasVert(src[j], work[j], v))
                            work[j].injected.insert(edgeKey(u, v));
                    }
            }
        }
        const std::size_t before = pool.points.size();
        if (!splitToFixedPoint(src, work, pool, processed)) {
            result.message = "coplanar edge splitting did not reach a fixed point";
            return result;
        }
        stable = pool.points.size() == before;
    }
    if (!stable) {
        result.message = "coplanar matching did not stabilise";
        return result;
    }
    for (std::size_t j = nA; j < src.size(); ++j)
        if (!triangulateSource(src[j], work[j], pool, result.message)) return result;

    std::set<Edge> intersections;
    for (std::size_t i = 0; i < src.size(); ++i) {
        intersections.insert(work[i].constraints.begin(), work[i].constraints.end());
        if (work[i].subs.size() > 1) ++result.stats.splitSourceTris;
        const auto local = static_cast<std::uint32_t>(i < nA ? i : i - nA);
        auto& out = i < nA ? result.subTrisA : result.subTrisB;
        for (const Tri& ids : work[i].subs) {
            SubTriangle sub;
            if (!makeSubTriangle(src[i], local, ids, pool, sub)) {
                result.message = "non-finite attribute interpolation";
                result.subTrisA.clear();
                result.subTrisB.clear();
                return result;
            }
            out.push_back(std::move(sub));
        }
    }
    result.intersectionEdges.assign(intersections.begin(), intersections.end());

    auto triple = [](Tri t) { std::sort(t.begin(), t.end()); return t; };
    std::set<Tri> inA, matched;
    for (const auto& s : result.subTrisA) inA.insert(triple(s.exactVertIds));
    for (auto& s : result.subTrisB)
        if (inA.count(triple(s.exactVertIds))) {
            s.coplanarWithOther = true;
            matched.insert(triple(s.exactVertIds));
        }
    for (auto& s : result.subTrisA) s.coplanarWithOther = matched.count(triple(s.exactVertIds)) != 0;
    result.stats.matchingCoplanarPairs = static_cast<std::uint32_t>(matched.size());

    result.exactVerts = std::move(pool.points);
    result.doubleVerts = std::move(pool.dbl);
    result.stats.uniqueExactVerts = static_cast<std::uint32_t>(result.exactVerts.size());
    for (const auto& p : result.exactVerts)
        result.stats.maxBitWidth = std::max({result.stats.maxBitWidth,
            static_cast<std::uint32_t>(p.x.bitWidth()), static_cast<std::uint32_t>(p.y.bitWidth()),
            static_cast<std::uint32_t>(p.z.bitWidth()), static_cast<std::uint32_t>(p.w.bitWidth())});
    result.stats.outputSubTrisA = static_cast<std::uint32_t>(result.subTrisA.size());
    result.stats.outputSubTrisB = static_cast<std::uint32_t>(result.subTrisB.size());
    result.ok = true;
    result.message = "conforming exact arrangement completed";
    return result;
}

ArrangementAudit auditArrangement(const ArrangementResult& arr,
                                  const BMesh& meshA, const BMesh& meshB) {
    ArrangementAudit audit;
    if (!arr.ok) {
        audit.message = "cannot audit an arrangement whose ok flag is false: " + arr.message;
        return audit;
    }
    // Re-extraction yields the same source order and corner ids as the build.
    PointPool pool;
    std::vector<SourceTriangle> trisA, trisB;
    if (!extractMesh(meshA, 0, pool, trisA, audit.message) ||
        !extractMesh(meshB, 1, pool, trisB, audit.message)) return audit;
    const std::size_t corners = pool.points.size();
    bool sameInput = arr.exactVerts.size() >= corners;
    for (std::size_t i = 0; sameInput && i < corners; ++i)
        sameInput = samePoint(pool.points[i], arr.exactVerts[i]);
    if (!sameInput) {
        audit.message = "arrangement does not belong to these input meshes";
        return audit;
    }
    pool.points = arr.exactVerts;
    pool.dbl.clear();
    for (const auto& p : pool.points) pool.dbl.push_back(p.toDouble3());

    const MeshAudit a = auditMesh(arr.subTrisA, trisA, pool);
    const MeshAudit b = auditMesh(arr.subTrisB, trisB, pool);
    audit.tJunctionsA = a.tJunctions;
    audit.tJunctionsB = b.tJunctions;
    audit.unmatchedHalfEdgesA = a.unmatched;
    audit.unmatchedHalfEdgesB = b.unmatched;
    audit.zeroAreaSubTris = a.badTris + b.badTris;
    audit.areaBeforeA = a.areaBefore;
    audit.areaAfterA = a.areaAfter;
    audit.areaBeforeB = b.areaBefore;
    audit.areaAfterB = b.areaAfter;
    auto conserved = [](double before, double after) {
        return std::abs(after - before) <= std::max(1e-6, before * 1e-6);
    };
    const bool shared = std::all_of(arr.intersectionEdges.begin(), arr.intersectionEdges.end(),
        [&](const Edge& e) { return a.edges.count(e) && b.edges.count(e); });
    audit.ok = a.tJunctions == 0 && b.tJunctions == 0 && audit.zeroAreaSubTris == 0 &&
               a.unmatched == 0 && b.unmatched == 0 && shared &&
               conserved(a.areaBefore, a.areaAfter) && conserved(b.areaBefore, b.areaAfter);
    audit.message = audit.ok ? "arrangement audit passed"
        : "arrangement audit failed: topology, triangle validity, shared-edge or area-conservation check";
    return audit;
}

} // namespace aether::geometry

#include "aether/geometry/MeshCleanupOps.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace aether::geometry {
namespace {

using UvSet = std::vector<glm::dvec2>;  // one entry per UV layer

struct Corner {
    VertHandle vert;
    UvSet uv;
};

struct EdgeAttributes {
    float crease = 0.0f;
    float bevelWeight = 0.0f;
    bool seam = false;
};

bool finite(const glm::dvec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

std::vector<BMLoop*> loopsOf(const BMFace& face) {
    std::vector<BMLoop*> out;
    out.reserve(face.degree);
    BMLoop* loop = face.loop;
    for (uint32_t i = 0; i < face.degree; ++i, loop = loop->next) out.push_back(loop);
    return out;
}

std::vector<Corner> snapshotCorners(const BMesh& mesh, const BMFace& face) {
    std::vector<Corner> out;
    out.reserve(face.degree);
    for (const BMLoop* loop : loopsOf(face)) out.push_back({mesh.handle(loop->vert), loop->uv});
    return out;
}

// Component-wise mean of each UV layer over the corners that carry that layer.
UvSet averageUv(const std::vector<const UvSet*>& sets) {
    std::size_t layers = 0;
    for (const UvSet* set : sets) layers = std::max(layers, set->size());
    UvSet out(layers);
    for (std::size_t layer = 0; layer < layers; ++layer) {
        double x = 0.0, y = 0.0, count = 0.0;
        for (const UvSet* set : sets) {
            if (layer >= set->size()) continue;
            x += (*set)[layer].x;
            y += (*set)[layer].y;
            count += 1.0;
        }
        out[layer] = glm::dvec2(x / count, y / count);
    }
    return out;
}

// Missing weight entries count as zero, matching BMesh::splitEdge.
std::vector<float> averageWeights(const std::vector<BMVert*>& verts) {
    std::size_t groups = 0;
    for (const BMVert* v : verts) groups = std::max(groups, v->weights.size());
    std::vector<float> out(groups, 0.0f);
    for (std::size_t g = 0; g < groups; ++g) {
        double sum = 0.0;
        for (const BMVert* v : verts) sum += g < v->weights.size() ? v->weights[g] : 0.0f;
        out[g] = static_cast<float>(sum / static_cast<double>(verts.size()));
    }
    return out;
}

glm::dvec3 newellVector(const std::vector<glm::dvec3>& p) {
    glm::dvec3 n(0.0);
    for (std::size_t i = 0; i < p.size(); ++i) {
        const glm::dvec3& a = p[i];
        const glm::dvec3& b = p[(i + 1) % p.size()];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return n;
}

std::vector<glm::dvec3> positionsOf(const BMFace& face) {
    std::vector<glm::dvec3> out;
    out.reserve(face.degree);
    for (const BMLoop* loop : loopsOf(face)) out.push_back(loop->vert->co);
    return out;
}

bool unitNormal(const std::vector<glm::dvec3>& p, glm::dvec3& out) {
    const glm::dvec3 n = newellVector(p);
    const double len = glm::length(n);
    if (!(len > 1e-15)) return false;
    out = n / len;
    return true;
}

BMFace* buildFace(BMesh& mesh, const std::vector<Corner>& corners, bool selected) {
    std::vector<VertHandle> verts;
    verts.reserve(corners.size());
    for (const Corner& c : corners) verts.push_back(c.vert);
    BMFace* face = mesh.resolve(mesh.createFace(verts));
    if (!face) return nullptr;
    BMLoop* loop = face->loop;
    for (const Corner& c : corners) {
        loop->uv = c.uv;
        loop = loop->next;
    }
    face->selected = selected;
    return face;
}

// Sorts by element id (deterministic across platforms) and removes duplicates.
// Returns false when any handle is stale.
template <class Handle>
bool resolveUnique(BMesh& mesh, const std::vector<Handle>& handles, std::vector<Handle>& out) {
    std::map<Index, Handle> byId;
    for (const Handle h : handles) {
        const auto* element = mesh.resolve(h);
        if (!element) return false;
        byId.emplace(element->id, h);
    }
    out.clear();
    out.reserve(byId.size());
    for (const auto& entry : byId) out.push_back(entry.second);
    return true;
}

// ---------------------------------------------------------------- merge helpers

struct DisjointSet {
    std::vector<std::size_t> parent;
    explicit DisjointSet(std::size_t n) : parent(n) {
        for (std::size_t i = 0; i < n; ++i) parent[i] = i;
    }
    std::size_t find(std::size_t i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }
    // The smaller index wins, so a root is always the lowest vertex id.
    void unite(std::size_t a, std::size_t b) {
        a = find(a);
        b = find(b);
        if (a != b) parent[std::max(a, b)] = std::min(a, b);
    }
};

struct Cell {
    std::int64_t x, y, z;
    bool operator==(const Cell&) const = default;
};

struct CellHash {
    std::size_t operator()(const Cell& c) const noexcept {
        auto mix = [](std::uint64_t h, std::int64_t v) {
            h ^= static_cast<std::uint64_t>(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return h;
        };
        return static_cast<std::size_t>(mix(mix(mix(0, c.x), c.y), c.z));
    }
};

class SpatialGrid {
public:
    explicit SpatialGrid(double cellSize) : size_(cellSize) {}
    void insert(const glm::dvec3& p, std::size_t item) { cells_[cellOf(p)].push_back(item); }
    template <class F>
    void forNeighbours(const glm::dvec3& p, F&& visit) const {
        const Cell c = cellOf(p);
        for (std::int64_t dx = -1; dx <= 1; ++dx)
            for (std::int64_t dy = -1; dy <= 1; ++dy)
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    const auto it = cells_.find({c.x + dx, c.y + dy, c.z + dz});
                    if (it == cells_.end()) continue;
                    for (const std::size_t item : it->second) visit(item);
                }
    }

private:
    Cell cellOf(const glm::dvec3& p) const {
        // Clamped so that huge coordinates cannot overflow the integer conversion.
        auto axis = [this](double v) {
            return static_cast<std::int64_t>(std::clamp(std::floor(v / size_), -4.0e18, 4.0e18));
        };
        return {axis(p.x), axis(p.y), axis(p.z)};
    }
    double size_;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> cells_;
};

// Vertex cycle rotated to start at its smallest slot; direction is preserved.
std::vector<uint32_t> cycleKey(const std::vector<uint32_t>& cycle) {
    std::vector<uint32_t> key(cycle);
    std::rotate(key.begin(), std::min_element(key.begin(), key.end()), key.end());
    return key;
}

// Splits a remapped cycle into simple cycles. A pinched face (a vertex repeated
// non-consecutively) yields several pieces; pieces with < 3 corners vanish.
// Consecutive repeats (a collapsed edge) become one corner with averaged UVs.
std::vector<std::vector<Corner>> simpleCycles(const std::vector<Corner>& input) {
    // Compress consecutive duplicates, including the wrap-around.
    std::vector<std::vector<Corner>> runs;
    for (const Corner& c : input) {
        if (!runs.empty() && runs.back().front().vert == c.vert) runs.back().push_back(c);
        else runs.push_back({c});
    }
    if (runs.size() > 1 && runs.front().front().vert == runs.back().front().vert) {
        runs.front().insert(runs.front().end(), runs.back().begin(), runs.back().end());
        runs.pop_back();
    }
    std::vector<Corner> compressed;
    for (const auto& run : runs) {
        std::vector<const UvSet*> uvs;
        for (const Corner& c : run) uvs.push_back(&c.uv);
        compressed.push_back({run.front().vert, averageUv(uvs)});
    }

    std::vector<std::vector<Corner>> out;
    std::vector<Corner> stack;
    for (const Corner& c : compressed) {
        const auto seen = std::find_if(stack.begin(), stack.end(),
                                       [&](const Corner& s) { return s.vert == c.vert; });
        if (seen != stack.end()) {
            std::vector<Corner> piece(seen, stack.end());
            if (piece.size() >= 3) out.push_back(std::move(piece));
            stack.erase(seen + 1, stack.end());  // keep the pinch vertex
        } else {
            stack.push_back(c);
        }
    }
    if (stack.size() >= 3) out.push_back(std::move(stack));
    return out;
}

// ------------------------------------------------------- tris-to-quads helpers

struct QuadCandidate {
    std::int64_t score;  // quantized so that ties break identically everywhere
    Index edgeId;
    EdgeHandle edge;
    FaceHandle t1, t2;
    std::array<Corner, 4> quad;  // (a, d, b, c)
    bool selected;
};

BMLoop* loopOnEdge(const BMFace& face, const BMEdge* edge) {
    for (BMLoop* loop : loopsOf(face))
        if (loop->edge == edge) return loop;
    return nullptr;
}

bool sameUv(const UvSet& a, const UvSet& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (std::abs(a[i].x - b[i].x) > 1e-4 || std::abs(a[i].y - b[i].y) > 1e-4) return false;
    return true;
}

double angleBetween(const glm::dvec3& a, const glm::dvec3& b) {
    return std::acos(std::clamp(glm::dot(a, b), -1.0, 1.0));
}

bool evaluatePair(BMesh& mesh, const BMEdge& edge, const TrisToQuadsOptions& options,
                  const std::unordered_set<Index>& selected, QuadCandidate& out) {
    if (edge.radialCount != 2 || !edge.radial) return false;
    BMLoop* l1 = edge.radial;
    BMLoop* l2 = l1->radialNext;
    if (l1->face == l2->face || l1->vert == l2->vert) return false;  // winding conflict
    if (l1->face->degree != 3 || l2->face->degree != 3) return false;
    if (!selected.contains(l1->face->id) || !selected.contains(l2->face->id)) return false;
    if (options.compareSeam && edge.seam) return false;
    if (options.compareCrease && edge.crease > 0.0f) return false;
    if (l2->face->id < l1->face->id) std::swap(l1, l2);

    // T1 walks a -> b -> c, T2 walks b -> a -> d.
    BMLoop* a1 = l1;
    BMLoop* b1 = l1->next;
    BMLoop* c1 = b1->next;
    BMLoop* b2 = loopOnEdge(*l2->face, &edge);
    if (!b2) return false;
    BMLoop* a2 = b2->next;
    BMLoop* d2 = a2->next;
    if (c1->vert == d2->vert) return false;
    if (mesh.findEdge(mesh.handle(c1->vert), mesh.handle(d2->vert))) return false;
    if (options.compareUVs && (!sameUv(a1->uv, a2->uv) || !sameUv(b1->uv, b2->uv))) return false;

    glm::dvec3 n1, n2;
    if (!unitNormal(positionsOf(*l1->face), n1) || !unitNormal(positionsOf(*l2->face), n2))
        return false;
    const double dihedral = angleBetween(n1, n2);
    if (dihedral > options.maxFaceAngleRadians + 1e-6) return false;
    const glm::dvec3 sum = n1 + n2;
    if (!(glm::length(sum) > 1e-12)) return false;
    const glm::dvec3 axis = glm::normalize(sum);

    const std::array<BMLoop*, 4> corners{a1, d2, b1, c1};
    std::array<glm::dvec3, 4> p;
    for (std::size_t i = 0; i < 4; ++i) {
        const glm::dvec3 co = corners[i]->vert->co;
        p[i] = co - axis * glm::dot(co, axis);
    }
    const double halfPi = std::acos(0.0);
    double maxDeviation = 0.0, sumDeviation = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        glm::dvec3 previous = p[i] - p[(i + 3) % 4];
        glm::dvec3 current = p[(i + 1) % 4] - p[i];
        if (!(glm::length(previous) > 1e-12) || !(glm::length(current) > 1e-12)) return false;
        // Normalized first: the convexity threshold must not depend on mesh scale.
        previous = glm::normalize(previous);
        current = glm::normalize(current);
        if (!(glm::dot(glm::cross(previous, current), axis) > 1e-5)) return false;
        const double interior = angleBetween(previous * -1.0, current);
        const double deviation = std::abs(interior - halfPi);
        maxDeviation = std::max(maxDeviation, deviation);
        sumDeviation += deviation;
    }
    if (maxDeviation > options.maxShapeAngleRadians + 1e-6) return false;

    const double diag1 = glm::length(p[2] - p[0]);
    const double diag2 = glm::length(p[3] - p[1]);
    const double imbalance = 1.0 - std::min(diag1, diag2) / std::max(diag1, diag2);
    const double score = dihedral + sumDeviation / 4.0 + imbalance;

    out.score = static_cast<std::int64_t>(std::llround(score * 1e9));
    out.edgeId = edge.id;
    out.edge = mesh.handle(&edge);
    out.t1 = mesh.handle(l1->face);
    out.t2 = mesh.handle(l2->face);
    for (std::size_t i = 0; i < 4; ++i)
        out.quad[i] = {mesh.handle(corners[i]->vert), corners[i]->uv};
    out.selected = l1->face->selected || l2->face->selected;
    return true;
}

// Commit gate: structural validity plus no new defects relative to the input.
bool noNewDefects(const TopologyReport& before, const TopologyReport& after) {
    return after.is_valid && after.broken_radial_cycles == 0 && after.broken_disk_cycles == 0 &&
           after.degenerate_edges == 0 && after.degenerate_faces == 0 &&
           after.winding_conflicts <= before.winding_conflicts &&
           after.non_manifold_edges <= before.non_manifold_edges &&
           after.wire_edges <= before.wire_edges;
}

}  // namespace

namespace ModelingOps {

OpResult pokeFaces(BMesh& mesh, const std::vector<FaceHandle>& faces, const PokeOptions& options) {
    OpResult result;
    if (!std::isfinite(options.offset)) {
        result.message = "offset must be finite";
        return result;
    }
    std::vector<FaceHandle> unique;
    if (faces.empty() || !resolveUnique(mesh, faces, unique)) {
        result.message = faces.empty() ? "empty face selection" : "stale face handle";
        return result;
    }

    const TopologyReport before = mesh.validateTopology();
    BMeshTransaction tx(mesh);
    auto fail = [&](const char* why) {
        tx.rollback();
        OpResult failed;
        failed.message = why;
        return failed;
    };

    struct Fan {
        std::vector<Corner> corners;
        std::vector<glm::dvec3> positions;
        glm::dvec3 center;
        UvSet centerUv;
        std::vector<float> centerWeights;
        bool selected;
    };
    std::vector<Fan> fans;
    fans.reserve(unique.size());
    for (const FaceHandle handle : unique) {
        BMFace* face = mesh.resolve(handle);
        const std::vector<Corner> corners = snapshotCorners(mesh, *face);
        const std::vector<glm::dvec3> positions = positionsOf(*face);
        const bool selected = face->selected;
        const std::size_t k = corners.size();

        glm::dvec3 center(0.0);
        if (options.centerMode == PokeCenterMode::BoundsCenter) {
            glm::dvec3 lo = positions.front(), hi = positions.front();
            for (const glm::dvec3& p : positions) {
                lo = glm::min(lo, p);
                hi = glm::max(hi, p);
            }
            center = (lo + hi) * 0.5;
        } else {
            for (const glm::dvec3& p : positions) center = center + p;
            center = center / static_cast<double>(k);
        }

        glm::dvec3 normal;
        if (!unitNormal(positions, normal)) return fail("face has zero area");
        if (options.offset != 0.0f) {
            double scale = 1.0;
            if (options.relativeOffset) {
                scale = 0.0;
                for (const glm::dvec3& p : positions) scale += glm::length(p - center);
                scale /= static_cast<double>(k);
            }
            center = center + normal * (static_cast<double>(options.offset) * scale);
        }
        if (!finite(center)) return fail("center position is not finite");

        std::vector<const UvSet*> uvs;
        std::vector<BMVert*> verts;
        for (const Corner& c : corners) {
            uvs.push_back(&c.uv);
            verts.push_back(mesh.resolve(c.vert));
        }
        const UvSet centerUv = averageUv(uvs);
        fans.push_back({corners, positions, center, centerUv, averageWeights(verts), selected});
    }
    if (!mesh.killFaces(unique)) return fail("could not remove faces");

    for (Fan& fan : fans) {
        const std::size_t k = fan.corners.size();
        const VertHandle centerVert = mesh.createVertex(fan.center);
        mesh.resolve(centerVert)->weights = std::move(fan.centerWeights);

        for (std::size_t i = 0; i < k; ++i) {
            const std::size_t j = (i + 1) % k;
            const double area = glm::length(glm::cross(fan.positions[j] - fan.positions[i],
                                                       fan.center - fan.positions[i]));
            if (!(area > 1e-15)) return fail("poke would create a zero-area triangle");
            if (!buildFace(mesh, {fan.corners[i], fan.corners[j], {centerVert, fan.centerUv}},
                           fan.selected))
                return fail("could not create fan triangle");
        }
        ++result.createdVertices;
        ++result.removedFaces;
        result.createdFaces += static_cast<uint32_t>(k);
    }

    if (!noNewDefects(before, mesh.validateTopology())) return fail("topology validation failed");
    tx.commit();
    result.ok = true;
    result.message = "ok";
    return result;
}

OpResult trisToQuads(BMesh& mesh, const std::vector<FaceHandle>& faces,
                     const TrisToQuadsOptions& options) {
    OpResult result;
    if (!(options.maxFaceAngleRadians >= 0.0f) || !(options.maxShapeAngleRadians >= 0.0f)) {
        result.message = "angle limits must be non-negative";
        return result;
    }
    std::vector<FaceHandle> unique;
    if (faces.empty() || !resolveUnique(mesh, faces, unique)) {
        result.message = faces.empty() ? "empty face selection" : "stale face handle";
        return result;
    }

    std::unordered_set<Index> selected;
    for (const FaceHandle h : unique)
        if (mesh.resolve(h)->degree == 3) selected.insert(mesh.resolve(h)->id);

    std::vector<QuadCandidate> candidates;
    std::unordered_set<Index> visitedEdges;
    for (const FaceHandle h : unique) {
        const BMFace* face = mesh.resolve(h);
        if (face->degree != 3) continue;
        for (const BMLoop* loop : loopsOf(*face)) {
            if (!visitedEdges.insert(loop->edge->id).second) continue;
            QuadCandidate candidate{};
            if (evaluatePair(mesh, *loop->edge, options, selected, candidate))
                candidates.push_back(std::move(candidate));
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.score != b.score ? a.score < b.score : a.edgeId < b.edgeId;
    });
    if (candidates.empty()) {
        result.ok = true;
        result.message = "no eligible triangle pairs";
        return result;
    }

    const TopologyReport before = mesh.validateTopology();
    BMeshTransaction tx(mesh);
    auto fail = [&](const char* why) {
        tx.rollback();
        OpResult failed;
        failed.message = why;
        return failed;
    };

    std::unordered_set<Index> used;
    std::set<std::pair<uint32_t, uint32_t>> diagonals;
    std::vector<const QuadCandidate*> joins;
    std::vector<FaceHandle> deadFaces;
    std::vector<EdgeHandle> deadEdges;
    for (const QuadCandidate& c : candidates) {
        const Index id1 = mesh.resolve(c.t1)->id, id2 = mesh.resolve(c.t2)->id;
        if (used.contains(id1) || used.contains(id2)) continue;
        // Two quads must not share the same c-d diagonal.
        const uint32_t cs = c.quad[3].vert.index, ds = c.quad[1].vert.index;
        if (!diagonals.insert({std::min(cs, ds), std::max(cs, ds)}).second) continue;
        used.insert(id1);
        used.insert(id2);
        joins.push_back(&c);
        deadFaces.push_back(c.t1);
        deadFaces.push_back(c.t2);
        deadEdges.push_back(c.edge);
    }
    if (!mesh.killFaces(deadFaces) || !mesh.killEdges(deadEdges))
        return fail("could not remove triangle pairs");
    for (const QuadCandidate* c : joins) {
        if (!buildFace(mesh, {c->quad.begin(), c->quad.end()}, c->selected))
            return fail("could not create quad");
        ++result.createdFaces;
        result.removedFaces += 2;
    }

    if (!noNewDefects(before, mesh.validateTopology())) return fail("topology validation failed");
    tx.commit();
    result.ok = true;
    result.message = "ok";
    return result;
}

MergeResult mergeByDistance(BMesh& mesh, const std::vector<VertHandle>& vertices,
                            const MergeByDistanceOptions& options) {
    MergeResult result;
    if (!std::isfinite(options.distance) || options.distance < 0.0f) {
        result.message = "distance must be finite and non-negative";
        return result;
    }
    std::vector<VertHandle> selected;
    if (!resolveUnique(mesh, vertices, selected)) {
        result.message = "stale vertex handle";
        return result;
    }
    auto noOp = [&] {
        result.ok = true;
        result.message = "nothing to merge";
        return result;
    };
    if (selected.empty() || (selected.size() < 2 && !options.unselectedTargets)) return noOp();

    const double distance = options.distance;
    const double cellSize = std::max(distance, 1e-5);
    std::vector<BMVert*> verts;
    verts.reserve(selected.size());
    for (const VertHandle h : selected) {
        verts.push_back(mesh.resolve(h));
        if (!finite(verts.back()->co)) {
            result.message = "vertex position is not finite";
            return result;
        }
    }

    DisjointSet sets(verts.size());
    SpatialGrid grid(cellSize);
    for (std::size_t i = 0; i < verts.size(); ++i) {
        grid.forNeighbours(verts[i]->co, [&](std::size_t j) {
            if (glm::length(verts[i]->co - verts[j]->co) <= distance) sets.unite(i, j);
        });
        grid.insert(verts[i]->co, i);
    }
    std::map<std::size_t, std::vector<BMVert*>> clusters;  // root -> members, id order
    for (std::size_t i = 0; i < verts.size(); ++i) clusters[sets.find(i)].push_back(verts[i]);

    // Unselected targets are looked up per cluster, so they are never united
    // with one another through a chain.
    std::vector<BMVert*> others;
    SpatialGrid otherGrid(cellSize);
    if (options.unselectedTargets) {
        const std::unordered_set<BMVert*> chosen(verts.begin(), verts.end());
        for (BMVert* v : mesh.vertices()) {  // creation order == id order
            if (chosen.contains(v) || !finite(v->co)) continue;
            otherGrid.insert(v->co, others.size());
            others.push_back(v);
        }
    }

    struct Weld {
        BMVert* target;
        glm::dvec3 position;
        std::vector<float> weights;
    };
    std::vector<Weld> moved;
    std::unordered_map<uint32_t, VertHandle> remap;  // removed vertex slot -> target
    std::vector<VertHandle> removed;
    std::unordered_set<uint32_t> targetSlots;
    for (const auto& [root, members] : clusters) {
        BMVert* outside = nullptr;
        double best = distance;
        for (const BMVert* v : members)
            otherGrid.forNeighbours(v->co, [&](std::size_t j) {
                const double d = glm::length(v->co - others[j]->co);
                if (d > best) return;
                if (outside && d == best && others[j]->id > outside->id) return;
                outside = others[j];
                best = d;
            });
        if (!outside && members.size() < 2) continue;
        BMVert* target = outside ? outside : members.front();
        if (!outside) {
            glm::dvec3 centroid(0.0);
            for (const BMVert* v : members) centroid = centroid + v->co;
            moved.push_back({target, centroid / static_cast<double>(members.size()),
                             averageWeights(members)});
        }
        targetSlots.insert(mesh.handle(target).index);
        for (BMVert* v : members) {
            if (v == target) continue;
            const VertHandle h = mesh.handle(v);
            remap.emplace(h.index, mesh.handle(target));
            removed.push_back(h);
        }
    }
    if (removed.empty()) return noOp();

    auto mapped = [&](VertHandle h) {
        const auto it = remap.find(h.index);
        return it == remap.end() ? h : it->second;
    };

    const TopologyReport before = mesh.validateTopology();
    const std::size_t edgesBefore = mesh.edges().size();
    BMeshTransaction tx(mesh);
    auto fail = [&](const char* why) {
        tx.rollback();
        MergeResult failed;
        failed.message = why;
        return failed;
    };

    // Partition faces and remember the attributes of every edge we may replace.
    struct Rebuild {
        FaceHandle face;
        std::vector<Corner> corners;
        bool selected;
    };
    std::vector<Rebuild> rebuilds;
    std::vector<BMFace*> reshaped;  // only their target vertex moves
    std::set<std::vector<uint32_t>> faceKeys;
    std::unordered_map<Index, EdgeHandle> staleEdges;  // candidates for removal
    struct Replacement {
        VertHandle a, b;
        EdgeAttributes attributes;
        bool wire;
    };
    std::vector<Replacement> replacements;
    auto recordEdge = [&](const BMEdge* e) {
        if (!staleEdges.emplace(e->id, mesh.handle(e)).second) return;
        replacements.push_back({mapped(mesh.handle(e->v0)), mapped(mesh.handle(e->v1)),
                                {e->crease, e->bevelWeight, e->seam}, e->radialCount == 0});
    };

    for (const BMFace* face : mesh.faces()) {
        bool remapped = false, reshapes = false;
        for (const BMLoop* loop : loopsOf(*face)) {
            const uint32_t slot = mesh.handle(loop->vert).index;
            remapped = remapped || remap.contains(slot);
            reshapes = reshapes || targetSlots.contains(slot);
        }
        if (remapped) {
            std::vector<Corner> corners = snapshotCorners(mesh, *face);
            for (Corner& c : corners) c.vert = mapped(c.vert);
            rebuilds.push_back({mesh.handle(face), std::move(corners), face->selected});
            for (const BMLoop* loop : loopsOf(*face)) recordEdge(loop->edge);
        } else {
            std::vector<uint32_t> cycle;
            for (const BMLoop* loop : loopsOf(*face))
                cycle.push_back(mesh.handle(loop->vert).index);
            faceKeys.insert(cycleKey(cycle));
            if (reshapes) reshaped.push_back(mesh.resolve(mesh.handle(face)));
        }
    }
    for (const VertHandle h : removed)
        for (const BMEdge* e : mesh.resolve(h)->diskEdges) recordEdge(e);

    std::vector<FaceHandle> deadFaces;
    for (const Rebuild& r : rebuilds) deadFaces.push_back(r.face);
    if (!mesh.killFaces(deadFaces)) return fail("could not remove faces");

    // Move targets directly: BMesh::setVertex scans the whole mesh per call.
    for (Weld& w : moved) {
        w.target->co = w.position;
        w.target->weights = std::move(w.weights);
        ++w.target->revision;
    }

    for (const Rebuild& r : rebuilds) {
        const auto pieces = simpleCycles(r.corners);
        if (pieces.empty()) ++result.removedFaces;
        for (const auto& piece : pieces) {
            std::vector<uint32_t> cycle;
            for (const Corner& c : piece) cycle.push_back(c.vert.index);
            if (!faceKeys.insert(cycleKey(cycle)).second) {
                ++result.removedFaces;  // duplicate of an existing face
                continue;
            }
            if (!buildFace(mesh, piece, r.selected)) return fail("could not rebuild face");
        }
    }

    // Carry seam / crease / bevel weight over to the surviving edges, and
    // recreate input wire edges that did not collapse.
    std::unordered_set<Index> keep;
    for (const Replacement& r : replacements) {
        if (r.a == r.b) continue;
        EdgeHandle handle = mesh.findEdge(r.a, r.b);
        if (!handle && r.wire) handle = mesh.createEdge(r.a, r.b);
        BMEdge* edge = mesh.resolve(handle);
        if (!edge) continue;
        edge->seam = edge->seam || r.attributes.seam;
        edge->crease = std::max(edge->crease, r.attributes.crease);
        edge->bevelWeight = std::max(edge->bevelWeight, r.attributes.bevelWeight);
        // A rewired input wire must survive the sweep below.
        if (r.wire) keep.insert(edge->id);
    }
    std::vector<std::pair<Index, EdgeHandle>> stale(staleEdges.begin(), staleEdges.end());
    std::sort(stale.begin(), stale.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<EdgeHandle> deadEdges;
    for (const auto& entry : stale) {
        const BMEdge* e = mesh.resolve(entry.second);
        if (e && e->radialCount == 0 && !keep.contains(e->id)) deadEdges.push_back(entry.second);
    }
    if (!mesh.killEdges(deadEdges)) return fail("could not remove edges");
    if (!mesh.killVertices(removed)) return fail("could not remove merged vertices");

    for (BMFace* face : reshaped) {
        glm::dvec3 normal(0.0);
        unitNormal(positionsOf(*face), normal);
        face->normal = normal;
        mesh.markFaceDirty(*face);
    }

    // Merging may legitimately create non-manifold edges, or join sheets of
    // opposite orientation; only structural damage rejects the operation.
    const TopologyReport after = mesh.validateTopology();
    if (!after.is_valid || after.degenerate_edges || after.degenerate_faces ||
        after.broken_radial_cycles || after.broken_disk_cycles)
        return fail("topology validation failed");
    tx.commit();

    result.mergedVertices = static_cast<uint32_t>(removed.size());
    const std::size_t edgesAfter = mesh.edges().size();
    result.removedEdges = static_cast<uint32_t>(edgesBefore > edgesAfter ? edgesBefore - edgesAfter : 0);
    result.ok = true;
    result.message = "ok";
    if (after.winding_conflicts > before.winding_conflicts)
        result.message = "ok: merged surfaces have opposing orientation";
    else if (after.non_manifold_edges > before.non_manifold_edges)
        result.message = "ok: result has non-manifold edges";
    return result;
}

}  // namespace ModelingOps
}  // namespace aether::geometry

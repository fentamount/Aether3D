#include "aether/geometry/BooleanOps.hpp"

#include "aether/geometry/BooleanArrangement.hpp"
#include "aether/geometry/GpuMeshCache.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aether::geometry {
namespace {

using Edge = std::pair<std::uint32_t, std::uint32_t>;
using Tri = std::array<std::uint32_t, 3>;

constexpr double kMinInputVolume = 1e-9;
constexpr double kMinOutputVolume = 1e-7;
constexpr std::size_t kMaxRayDirections = 64;
constexpr double kCollinearArea = 1e-12; // |cross| below this is a flat triangle

Edge edgeKey(std::uint32_t a, std::uint32_t b) { return {std::min(a, b), std::max(a, b)}; }

double signedVolume(const BMesh& mesh) {
    double six = 0.0;
    for (const BMFace* face : mesh.faces()) {
        const BMLoop* first = face->loop;
        const BMLoop* loop = first->next;
        for (std::uint32_t i = 1; i + 1 < face->degree; ++i, loop = loop->next)
            six += glm::dot(first->vert->co, glm::cross(loop->vert->co, loop->next->vert->co));
    }
    return six / 6.0;
}

bool closedManifold(const TopologyReport& r) {
    return r.is_valid && r.boundary_edges == 0 && r.non_manifold_edges == 0 &&
           r.winding_conflicts == 0 && r.wire_edges == 0 && r.degenerate_edges == 0 &&
           r.degenerate_faces == 0;
}

std::string describe(const TopologyReport& r) {
    return "boundary=" + std::to_string(r.boundary_edges) +
           " non-manifold=" + std::to_string(r.non_manifold_edges) +
           " winding=" + std::to_string(r.winding_conflicts) +
           " wire=" + std::to_string(r.wire_edges) +
           " degenerate-edges=" + std::to_string(r.degenerate_edges) +
           " degenerate-faces=" + std::to_string(r.degenerate_faces);
}

bool validateInput(const BMesh& mesh, const char* name, std::string& error) {
    const std::string prefix = std::string("input mesh ") + name + " rejected: ";
    if (mesh.faces().size() < 4) {
        error = prefix + "fewer than 4 faces";
        return false;
    }
    const TopologyReport report = mesh.validateTopology();
    if (!closedManifold(report)) {
        error = prefix + "not a closed manifold (" + describe(report) + ")";
        return false;
    }
    const double volume = signedVolume(mesh);
    if (!(volume > kMinInputVolume)) {
        error = prefix + "signed volume is not positive (inverted or flat)";
        return false;
    }
    return true;
}

// ------------------------------------------------------------ Phase 3

std::unordered_map<std::uint64_t, char> barrierSet(
    const std::vector<SubTriangle>& other,
    const std::vector<std::pair<std::uint32_t, std::uint32_t>>& intersections) {
    std::unordered_map<std::uint64_t, char> out;
    auto add = [&out](std::uint32_t a, std::uint32_t b) {
        const Edge e = edgeKey(a, b);
        out.emplace((static_cast<std::uint64_t>(e.first) << 32U) | e.second, 1);
    };
    for (const auto& t : other)
        for (int e = 0; e < 3; ++e) add(t.exactVertIds[e], t.exactVertIds[(e + 1) % 3]);
    for (const auto& [a, b] : intersections) add(a, b);
    return out;
}

// Connected components of non-coplanar triangles that never cross the other surface.
std::vector<std::vector<std::size_t>> buildPatches(
    const std::vector<SubTriangle>& tris,
    const std::unordered_map<std::uint64_t, char>& barriers) {
    std::map<Edge, std::vector<std::size_t>> adjacency;
    for (std::size_t i = 0; i < tris.size(); ++i) {
        if (tris[i].coplanarWithOther) continue;
        for (int e = 0; e < 3; ++e) {
            const Edge key = edgeKey(tris[i].exactVertIds[e], tris[i].exactVertIds[(e + 1) % 3]);
            const std::uint64_t packed = (static_cast<std::uint64_t>(key.first) << 32U) | key.second;
            if (barriers.count(packed) == 0) adjacency[key].push_back(i);
        }
    }
    std::vector<std::vector<std::size_t>> links(tris.size());
    for (const auto& [edge, users] : adjacency)
        for (std::size_t k = 1; k < users.size(); ++k) {
            links[users[0]].push_back(users[k]);
            links[users[k]].push_back(users[0]);
        }
    std::vector<std::vector<std::size_t>> patches;
    std::vector<bool> seen(tris.size(), false);
    for (std::size_t seed = 0; seed < tris.size(); ++seed) {
        if (seen[seed] || tris[seed].coplanarWithOther) continue;
        std::vector<std::size_t> patch;
        std::queue<std::size_t> todo;
        todo.push(seed);
        seen[seed] = true;
        while (!todo.empty()) {
            const std::size_t i = todo.front();
            todo.pop();
            patch.push_back(i);
            for (const std::size_t j : links[i])
                if (!seen[j]) {
                    seen[j] = true;
                    todo.push(j);
                }
        }
        patches.push_back(std::move(patch));
    }
    return patches;
}

struct Box {
    glm::dvec3 lo{0.0};
    glm::dvec3 hi{0.0};
};

std::vector<Box> triangleBoxes(const std::vector<SubTriangle>& tris,
                               const std::vector<glm::dvec3>& verts, double pad) {
    std::vector<Box> boxes;
    boxes.reserve(tris.size());
    const glm::dvec3 grow(pad);
    for (const auto& t : tris) {
        const glm::dvec3 a = verts[t.exactVertIds[0]], b = verts[t.exactVertIds[1]],
                         c = verts[t.exactVertIds[2]];
        boxes.push_back({glm::min(glm::min(a, b), c) - grow, glm::max(glm::max(a, b), c) + grow});
    }
    return boxes;
}

bool rayMayHit(const glm::dvec3& origin, const std::array<int, 3>& dir, const Box& box) {
    double tMin = 0.0;
    double tMax = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 3; ++axis) {
        const double d = static_cast<double>(dir[static_cast<std::size_t>(axis)]);
        if (d == 0.0) {
            if (origin[axis] < box.lo[axis] || origin[axis] > box.hi[axis]) return false;
            continue;
        }
        double t0 = (box.lo[axis] - origin[axis]) / d;
        double t1 = (box.hi[axis] - origin[axis]) / d;
        if (t0 > t1) std::swap(t0, t1);
        tMin = std::max(tMin, t0);
        tMax = std::min(tMax, t1);
    }
    return tMin <= tMax;
}

const std::vector<std::array<int, 3>>& rayDirections() {
    static const std::vector<std::array<int, 3>> directions = [] {
        std::vector<std::array<int, 3>> out{
            {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 13, 37}, {7, 19, 43},
            {23, 5, 61}, {11, 29, 71}, {31, 41, 17}, {53, 7, 29}, {17, 59, 83}};
        constexpr std::array<int, 24> primes{
            67, 73, 79, 89, 97, 101, 103, 107, 109, 113, 127, 131,
            137, 139, 149, 151, 157, 163, 167, 173, 179, 181, 191, 193};
        for (std::size_t k = 0; out.size() < kMaxRayDirections; ++k) {
            const int sx = (k & 1U) ? -1 : 1, sy = (k & 2U) ? -1 : 1, sz = (k & 4U) ? -1 : 1;
            out.push_back({sx * primes[k % 24], sy * primes[(5 * k + 7) % 24],
                           sz * primes[(11 * k + 13) % 24]});
        }
        return out;
    }();
    return directions;
}

ExactPoint3H barycenter(const ExactPoint3H& a, const ExactPoint3H& b, const ExactPoint3H& c) {
    const ExactInt bc = b.w * c.w, ac = a.w * c.w, ab = a.w * b.w;
    ExactPoint3H q(a.x * bc + b.x * ac + c.x * ab, a.y * bc + b.y * ac + c.y * ab,
                   a.z * bc + b.z * ac + c.z * ab, ExactInt(std::int64_t{3}) * a.w * bc);
    q.reduce();
    return q;
}

// Exact signed crossing number of a ray from q against the other closed surface.
bool classifyPoint(const ExactPoint3H& q, const std::vector<SubTriangle>& surface,
                   const std::vector<Box>& boxes, const std::vector<ExactPoint3H>& verts,
                   bool& inside) {
    const glm::dvec3 origin = q.toDouble3();
    for (const auto& dir : rayDirections()) {
        const ExactPoint3H q1(q.x + ExactInt(std::int64_t{dir[0]}) * q.w,
                              q.y + ExactInt(std::int64_t{dir[1]}) * q.w,
                              q.z + ExactInt(std::int64_t{dir[2]}) * q.w, q.w);
        int winding = 0;
        bool ambiguous = false;
        for (std::size_t i = 0; i < surface.size(); ++i) {
            if (!rayMayHit(origin, dir, boxes[i])) continue;
            const auto& a = verts[surface[i].exactVertIds[0]];
            const auto& b = verts[surface[i].exactVertIds[1]];
            const auto& c = verts[surface[i].exactVertIds[2]];
            const std::array<ExactSign, 3> s{orient3dH(q, q1, a, b), orient3dH(q, q1, b, c),
                                             orient3dH(q, q1, c, a)};
            const auto positive = std::count(s.begin(), s.end(), ExactSign::Positive);
            const auto negative = std::count(s.begin(), s.end(), ExactSign::Negative);
            if (positive > 0 && negative > 0) continue; // certain miss
            if (positive != 3 && negative != 3) {       // grazes an edge, vertex or plane
                ambiguous = true;
                break;
            }
            const ExactSign side = orient3dH(a, b, c, q);
            if (side == ExactSign::Zero) {
                ambiguous = true;
                break;
            }
            if (positive == 3 && side == ExactSign::Negative) ++winding;
            if (negative == 3 && side == ExactSign::Positive) --winding;
        }
        if (!ambiguous) {
            inside = winding > 0;
            return true;
        }
    }
    return false;
}

// ------------------------------------------------------------ Phase 2 + 3

struct Picked {
    const SubTriangle* tri = nullptr;
    bool flip = false;
};

bool permutationIsEven(const Tri& a, const Tri& b) {
    return (a[0] == b[0] && a[1] == b[1]) || (a[0] == b[1] && a[1] == b[2]) ||
           (a[0] == b[2] && a[1] == b[0]);
}

bool selectTriangles(const ArrangementResult& arr, BooleanOperation op,
                     std::vector<Picked>& picked, BooleanStats& stats, std::string& error) {
    auto canonical = [](Tri t) {
        std::sort(t.begin(), t.end());
        return t;
    };
    std::map<Tri, const SubTriangle*> byTripleB;
    for (const auto& t : arr.subTrisB)
        if (!byTripleB.emplace(canonical(t.exactVertIds), &t).second) {
            error = "mesh B contains coincident triangles (self-overlapping input)";
            return false;
        }

    // Phase 2: coplanar pairs, decided purely by permutation parity.
    std::map<Tri, char> seenA;
    for (const auto& a : arr.subTrisA) {
        const Tri key = canonical(a.exactVertIds);
        if (!seenA.emplace(key, 1).second) {
            error = "mesh A contains coincident triangles (self-overlapping input)";
            return false;
        }
        const auto match = byTripleB.find(key);
        if ((match != byTripleB.end()) != a.coplanarWithOther) {
            error = "arrangement coplanar flags disagree with vertex triples";
            return false;
        }
        if (match == byTripleB.end()) continue;
        const bool same = permutationIsEven(a.exactVertIds, match->second->exactVertIds);
        const bool keep = same ? op != BooleanOperation::Difference
                               : op == BooleanOperation::Difference;
        if (keep) {
            picked.push_back({&a, false});
            ++stats.keptFromA;
            ++stats.keptCoplanar;
        }
    }

    // Phase 3: one exact ray classification per barrier-bounded patch.
    double maxAbs = 0.0;
    for (const auto& p : arr.doubleVerts)
        maxAbs = std::max({maxAbs, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    const double pad = std::max(1e-9, maxAbs * 1e-12);

    auto classifySide = [&](const std::vector<SubTriangle>& mine,
                            const std::vector<SubTriangle>& other, bool isA,
                            std::uint32_t& patchCount) {
        const auto patches = buildPatches(mine, barrierSet(other, arr.intersectionEdges));
        patchCount = static_cast<std::uint32_t>(patches.size());
        const auto boxes = triangleBoxes(other, arr.doubleVerts, pad);
        for (const auto& patch : patches) {
            const Tri& ids = mine[patch.front()].exactVertIds;
            const ExactPoint3H q = barycenter(arr.exactVerts[ids[0]], arr.exactVerts[ids[1]],
                                              arr.exactVerts[ids[2]]);
            bool inside = false;
            if (!classifyPoint(q, other, boxes, arr.exactVerts, inside)) {
                error = "inside/outside classification stayed ambiguous for all ray directions";
                return false;
            }
            ++stats.raysCast;
            bool keep = false;
            bool flip = false;
            switch (op) {
            case BooleanOperation::Union: keep = !inside; break;
            case BooleanOperation::Intersection: keep = inside; break;
            case BooleanOperation::Difference:
                keep = isA ? !inside : inside;
                flip = !isA;
                break;
            }
            if (!keep) continue;
            for (const std::size_t i : patch) picked.push_back({&mine[i], flip});
            (isA ? stats.keptFromA : stats.keptFromB) += static_cast<std::uint32_t>(patch.size());
        }
        return true;
    };
    return classifySide(arr.subTrisA, arr.subTrisB, true, stats.patchesA) &&
           classifySide(arr.subTrisB, arr.subTrisA, false, stats.patchesB);
}

// ------------------------------------------------------------ Phase 4

std::size_t uvLayerCount(const BMesh& mesh) {
    std::size_t layers = 0;
    for (const BMFace* face : mesh.faces()) {
        const BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next)
            layers = std::max(layers, loop->uv.size());
    }
    return layers;
}

bool hasWeights(const BMesh& mesh) {
    for (const BMVert* v : mesh.vertices())
        if (!v->weights.empty()) return true;
    return false;
}

// Float32 output cannot keep exact points that are closer than one float step
// (decimal inputs such as 0.4 and 1.4 produce such pairs). Snap them together and
// repair the triangles that collapse, keeping every half-edge paired.
struct Corner {
    std::uint32_t id = 0;
    std::vector<glm::dvec2> uv;
};
using Soup = std::vector<std::array<Corner, 3>>;

bool repairCollapsed(Soup& soup, const std::unordered_map<std::uint32_t, glm::dvec3>& position) {
    auto repeated = [](const std::array<Corner, 3>& t) {
        return t[0].id == t[1].id || t[1].id == t[2].id || t[2].id == t[0].id;
    };
    std::erase_if(soup, repeated);
    const std::size_t limit = 4 * soup.size() + 16;
    for (std::size_t step = 0; step <= limit; ++step) {
        std::size_t cap = soup.size();
        for (std::size_t i = 0; i < soup.size() && cap == soup.size(); ++i) {
            const glm::dvec3 a = position.at(soup[i][0].id);
            const glm::dvec3 n = glm::cross(position.at(soup[i][1].id) - a, position.at(soup[i][2].id) - a);
            if (!(glm::length(n) > kCollinearArea)) cap = i;
        }
        if (cap == soup.size()) return true;

        // The longest edge a->c of the flat triangle holds the third vertex m.
        int longest = 0;
        double best = -1.0;
        for (int e = 0; e < 3; ++e) {
            const glm::dvec3 d = position.at(soup[cap][(e + 1) % 3].id) - position.at(soup[cap][e].id);
            const double len = glm::dot(d, d);
            if (len > best) {
                best = len;
                longest = e;
            }
        }
        const std::uint32_t a = soup[cap][longest].id, c = soup[cap][(longest + 1) % 3].id,
                            m = soup[cap][(longest + 2) % 3].id;
        std::size_t other = soup.size();
        int at = 0;
        for (std::size_t i = 0; i < soup.size() && other == soup.size(); ++i)
            for (int e = 0; e < 3; ++e)
                if (i != cap && soup[i][e].id == c && soup[i][(e + 1) % 3].id == a) {
                    other = i;
                    at = e;
                    break;
                }
        if (other == soup.size()) return false;
        const Corner cc = soup[other][at], ca = soup[other][(at + 1) % 3], cd = soup[other][(at + 2) % 3];
        const glm::dvec3 pc = position.at(c), along = position.at(a) - pc;
        const double t = std::clamp(glm::dot(position.at(m) - pc, along) / glm::dot(along, along), 0.0, 1.0);
        Corner cm{m, cc.uv};
        for (std::size_t layer = 0; layer < cm.uv.size(); ++layer)
            cm.uv[layer] = cc.uv[layer] + (ca.uv[layer] - cc.uv[layer]) * t;
        soup[other] = {cc, cm, cd};
        soup.push_back({cm, ca, cd});
        soup.erase(soup.begin() + static_cast<std::ptrdiff_t>(cap));
        std::erase_if(soup, repeated);
    }
    return false;
}

bool buildMesh(const std::vector<Picked>& picked, const ArrangementResult& arr,
               std::size_t layers, bool weighted, BMesh& out, std::string& error) {
    // Weld by float32 position; the lowest exact id of a position represents it.
    std::map<std::array<float, 3>, std::uint32_t> welded;
    std::vector<std::uint32_t> representative(arr.doubleVerts.size(), 0);
    std::unordered_map<std::uint32_t, glm::dvec3> position;
    for (std::size_t id = 0; id < arr.doubleVerts.size(); ++id) {
        const glm::vec3 f(arr.doubleVerts[id]);
        representative[id] = welded.emplace(std::array<float, 3>{f.x, f.y, f.z},
                                            static_cast<std::uint32_t>(id)).first->second;
        position.emplace(static_cast<std::uint32_t>(id), glm::dvec3(f));
    }

    std::map<std::uint32_t, std::pair<double, std::uint32_t>> weights; // ordered by id
    Soup soup;
    soup.reserve(picked.size());
    for (const auto& p : picked) {
        std::array<std::size_t, 3> order{0, 1, 2};
        if (p.flip) std::swap(order[1], order[2]);
        std::array<Corner, 3> tri;
        for (std::size_t c = 0; c < 3; ++c) {
            tri[c].id = representative[p.tri->exactVertIds[order[c]]];
            tri[c].uv.assign(layers, glm::dvec2(0.0, 0.0));
            for (std::size_t layer = 0; layer < std::min(layers, p.tri->uvPerLayer.size()); ++layer) {
                const glm::vec2 uv = p.tri->uvPerLayer[layer][order[c]];
                tri[c].uv[layer] = glm::dvec2(uv.x, uv.y);
            }
            auto& slot = weights[tri[c].id];
            slot.first += p.tri->weights[order[c]];
            ++slot.second;
        }
        soup.push_back(std::move(tri));
    }
    if (!repairCollapsed(soup, position)) {
        error = "float32 quantization collapse could not be repaired";
        return false;
    }

    std::map<std::uint32_t, BMVert*> verts;
    for (const auto& tri : soup)
        for (const auto& corner : tri) verts.emplace(corner.id, nullptr);
    for (auto& [id, v] : verts) {
        v = out.addVertex(position.at(id));
        const auto& sum = weights.at(id);
        if (weighted) v->weights = {static_cast<float>(sum.first / sum.second)};
    }
    for (const auto& tri : soup) {
        const std::array<BMVert*, 3> corners{verts.at(tri[0].id), verts.at(tri[1].id), verts.at(tri[2].id)};
        BMLoop* loop = out.addFace(corners)->loop;
        for (std::size_t c = 0; c < 3; ++c, loop = loop->next) loop->uv = tri[c].uv;
    }
    return true;
}

// ------------------------------------------------------------ Phase 5

// Edge tests cannot see two shells (or two sheets of one shell) meeting at a point.
bool hasPinchedVertex(const BMesh& mesh) {
    for (const BMVert* v : mesh.vertices()) {
        std::unordered_map<const BMFace*, const BMFace*> parent;
        auto find = [&parent](const BMFace* f) {
            parent.emplace(f, f);
            while (parent[f] != f) f = parent[f] = parent[parent[f]];
            return f;
        };
        for (const BMEdge* e : v->diskEdges) {
            const BMLoop* first = e->radial;
            if (!first) continue;
            const BMFace* a = find(first->face);
            const BMFace* b = find(first->radialNext->face);
            parent[a] = b;
        }
        std::unordered_set<const BMFace*> roots;
        std::vector<const BMFace*> faces;
        for (const auto& entry : parent) faces.push_back(entry.first);
        for (const BMFace* f : faces) roots.insert(find(f));
        if (roots.size() > 1) return true;
    }
    return false;
}

bool finite3(const glm::vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool validateOutput(const BMesh& mesh, std::string& error) {
    const TopologyReport report = mesh.validateTopology();
    if (!closedManifold(report)) {
        error = "result is not a closed manifold, e.g. an edge-pinch contact (" + describe(report) + ")";
        return false;
    }
    if (hasPinchedVertex(mesh)) {
        error = "result is not a closed manifold: vertex pinch contact";
        return false;
    }
    for (const BMFace* face : mesh.faces())
        if (!(glm::length(face->normal) > 0.5)) {
            error = "result has a triangle collapsed by float32 quantization";
            return false;
        }
    if (!(signedVolume(mesh) > kMinOutputVolume)) {
        error = "result signed volume is not positive";
        return false;
    }
    GpuMeshCache cache;
    cache.sync(mesh);
    if (cache.indices().size() != mesh.faces().size() * 3U) {
        error = "GPU cache dropped triangles of the result (sliver below float32 precision)";
        return false;
    }
    for (const GPUVertex& v : cache.vertices())
        if (!finite3(v.position) || !finite3(v.normal)) {
            error = "GPU cache produced non-finite data";
            return false;
        }
    return true;
}

void run(const BMesh& meshA, const BMesh& meshB, BooleanOperation op,
         const BooleanOptions& options, BooleanResult& result) {
    // Phase 1.
    if (options.validateClosedManifoldInput &&
        (!validateInput(meshA, "A", result.message) || !validateInput(meshB, "B", result.message)))
        return;
    const ArrangementResult arr = buildExactArrangement(meshA, meshB);
    if (!arr.ok) {
        result.message = "arrangement failed: " + arr.message;
        return;
    }
    const ArrangementAudit audit = auditArrangement(arr, meshA, meshB);
    if (!audit.ok) {
        result.message = audit.message;
        return;
    }

    std::vector<Picked> picked;
    if (!selectTriangles(arr, op, picked, result.stats, result.message)) return;
    if (picked.empty()) {
        result.isEmpty = true;
        result.ok = options.allowEmptyResult;
        result.message = result.ok ? "boolean result is empty"
                                   : "boolean result is empty and allowEmptyResult is false";
        return;
    }

    if (!buildMesh(picked, arr, std::max(uvLayerCount(meshA), uvLayerCount(meshB)),
                   hasWeights(meshA) || hasWeights(meshB), result.mesh, result.message))
        return;
    if (result.mesh.faces().empty()) { // everything selected was thinner than float32
        result.isEmpty = true;
        result.ok = options.allowEmptyResult;
        result.message = "boolean result is empty after float32 quantization";
        return;
    }
    result.stats.outputVertices = static_cast<std::uint32_t>(result.mesh.vertices().size());
    result.stats.outputFaces = static_cast<std::uint32_t>(result.mesh.faces().size());
    if (!validateOutput(result.mesh, result.message)) {
        // Never hand out a rejected mesh.
        std::vector<FaceHandle> faces;
        std::vector<EdgeHandle> edges;
        std::vector<VertHandle> verts;
        for (const BMFace* f : result.mesh.faces()) faces.push_back(result.mesh.handle(f));
        for (const BMEdge* e : result.mesh.edges()) edges.push_back(result.mesh.handle(e));
        for (const BMVert* v : result.mesh.vertices()) verts.push_back(result.mesh.handle(v));
        result.mesh.killFaces(faces);
        result.mesh.killEdges(edges);
        result.mesh.killVertices(verts);
        return;
    }
    result.ok = true;
    result.message = "boolean completed";
}

bool replaceContents(BMesh& target, const BMesh& source) {
    std::vector<FaceHandle> faces;
    std::vector<EdgeHandle> edges;
    std::vector<VertHandle> verts;
    for (const BMFace* f : target.faces()) faces.push_back(target.handle(f));
    for (const BMEdge* e : target.edges()) edges.push_back(target.handle(e));
    for (const BMVert* v : target.vertices()) verts.push_back(target.handle(v));
    if (!target.killFaces(faces) || !target.killEdges(edges) || !target.killVertices(verts))
        return false;

    std::unordered_map<const BMVert*, BMVert*> remap;
    for (const BMVert* v : source.vertices()) {
        BMVert* copy = target.addVertex(v->co);
        copy->weights = v->weights;
        remap.emplace(v, copy);
    }
    for (const BMFace* f : source.faces()) {
        std::vector<BMVert*> corners;
        const BMLoop* loop = f->loop;
        for (std::uint32_t i = 0; i < f->degree; ++i, loop = loop->next)
            corners.push_back(remap.at(loop->vert));
        BMLoop* out = target.addFace(corners)->loop;
        loop = f->loop;
        for (std::uint32_t i = 0; i < f->degree; ++i, loop = loop->next, out = out->next)
            out->uv = loop->uv;
    }
    return true;
}

} // namespace

BooleanResult computeBoolean(const BMesh& meshA, const BMesh& meshB, BooleanOperation op,
                             const BooleanOptions& options) {
    return BooleanResult([&](BooleanResult& result) {
        try {
            run(meshA, meshB, op, options, result);
        } catch (const std::exception& e) {
            result.ok = false;
            result.message = std::string("boolean failed: ") + e.what();
        }
    });
}

BooleanInPlaceResult applyBooleanInPlace(BMesh& targetA, const BMesh& operandB, BooleanOperation op,
                                         const BooleanOptions& options) {
    BooleanInPlaceResult out;
    const BooleanResult computed = computeBoolean(targetA, operandB, op, options);
    out.stats = computed.stats;
    out.isEmpty = computed.isEmpty;
    out.message = computed.message;
    if (!computed.ok) return out;
    try {
        BMeshTransaction tx(targetA);
        if (!replaceContents(targetA, computed.mesh)) {
            out.message = "failed to clear the target mesh";
            return out;
        }
        if (!computed.isEmpty && !validateOutput(targetA, out.message)) return out;
        tx.commit();
    } catch (const std::exception& e) {
        out.message = std::string("in-place boolean failed: ") + e.what();
        return out;
    }
    out.ok = true;
    return out;
}

} // namespace aether::geometry

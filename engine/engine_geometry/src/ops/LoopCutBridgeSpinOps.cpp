#include "aether/geometry/LoopCutBridgeSpinOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aether::geometry::ModelingOps {
namespace {

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kEpsilon = 1e-10;
constexpr double kFaceAreaEpsilon = 1e-7;

using Point = glm::dvec3;
using Uv = glm::dvec2;
using UvSet = std::vector<Uv>;

bool finite(const Point& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool finite(const Uv& p) { return std::isfinite(p.x) && std::isfinite(p.y); }

Point lerp(const Point& a, const Point& b, double t) { return a * (1.0 - t) + b * t; }
Uv lerp(const Uv& a, const Uv& b, double t) {
    return Uv(a.x * (1.0 - t) + b.x * t, a.y * (1.0 - t) + b.y * t);
}

Point unitOrZero(const Point& p) {
    const double len = glm::length(p);
    return len > kEpsilon ? p / len : Point(0.0);
}

Point faceNormal(const BMFace& face) {
    Point n(0.0);
    if (!face.loop || face.degree < 3) return n;
    const BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
        const Point& a = loop->vert->co;
        const Point& b = loop->next->vert->co;
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return unitOrZero(n);
}

struct FaceSnapshot {
    FaceHandle handle{};
    BMFace* face = nullptr;
    std::vector<BMVert*> vertices;
    std::vector<BMEdge*> edges;
    std::vector<UvSet> uv;
    bool selected = false;
};

bool snapshotFace(BMesh& mesh, BMFace& face, FaceSnapshot& out) {
    out.handle = mesh.handle(&face);
    out.face = &face;
    out.selected = face.selected;
    out.vertices.clear();
    out.edges.clear();
    out.uv.clear();
    BMLoop* loop = face.loop;
    if (!loop || face.degree < 3) return false;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
        if (!loop || !loop->vert || !loop->edge || !finite(loop->vert->co)) return false;
        out.vertices.push_back(loop->vert);
        out.edges.push_back(loop->edge);
        out.uv.push_back(loop->uv);
    }
    return true;
}

bool triangulates(const BMFace& face) {
    std::vector<std::array<BMVert*, 3>> triangles;
    if (!triangulateFaceEarClip(face, triangles)) return false;
    return triangles.size() == static_cast<std::size_t>(face.degree - 2);
}

double polygonArea(const BMFace& face) {
    const Point n = [&face]() {
        Point sum(0.0);
        const BMLoop* loop = face.loop;
        for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
            const Point& a = loop->vert->co;
            const Point& b = loop->next->vert->co;
            sum.x += (a.y - b.y) * (a.z + b.z);
            sum.y += (a.z - b.z) * (a.x + b.x);
            sum.z += (a.x - b.x) * (a.y + b.y);
        }
        return sum;
    }();
    return 0.5 * glm::length(n);
}

bool topologyHasNoNewDefects(const TopologyReport& before, const TopologyReport& after,
                             bool rejectWires) {
    return after.is_valid && after.broken_radial_cycles <= before.broken_radial_cycles &&
           after.broken_disk_cycles <= before.broken_disk_cycles &&
           after.degenerate_edges <= before.degenerate_edges &&
           after.degenerate_faces <= before.degenerate_faces &&
           after.winding_conflicts <= before.winding_conflicts &&
           after.non_manifold_edges <= before.non_manifold_edges &&
           (!rejectWires || after.wire_edges <= before.wire_edges);
}

bool faceSetValid(const std::vector<FaceHandle>& faces, BMesh& mesh,
                  std::vector<FaceSnapshot>& snapshots, std::string& error) {
    std::map<Index, BMFace*> ordered;
    for (FaceHandle handle : faces) {
        BMFace* face = mesh.resolve(handle);
        if (!face) {
            error = "Stale or invalid face handle";
            return false;
        }
        ordered.emplace(face->id, face);
    }
    for (const auto& entry : ordered) {
        FaceSnapshot snapshot;
        if (!snapshotFace(mesh, *entry.second, snapshot)) {
            error = "Invalid or non-finite face in selection";
            return false;
        }
        snapshots.push_back(std::move(snapshot));
    }
    return !snapshots.empty();
}

void setFaceUv(BMesh& mesh, FaceHandle handle, const std::vector<UvSet>& uv) {
    BMFace* face = mesh.resolve(handle);
    if (!face || !face->loop || uv.size() != face->degree) return;
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) loop->uv = uv[i];
}

FaceHandle addFace(BMesh& mesh, const std::vector<BMVert*>& vertices,
                   const std::vector<UvSet>& uv = {}) {
    if (vertices.size() < 3) return FaceHandle::invalid();
    std::vector<VertHandle> handles;
    handles.reserve(vertices.size());
    for (BMVert* vertex : vertices) {
        if (!vertex) return FaceHandle::invalid();
        handles.push_back(mesh.handle(vertex));
    }
    const FaceHandle handle = mesh.createFace(handles);
    if (handle && !uv.empty()) setFaceUv(mesh, handle, uv);
    return handle;
}

std::size_t uvLayerCount(const std::vector<UvSet>& uv) {
    std::size_t count = 0;
    for (const UvSet& item : uv) count = std::max(count, item.size());
    return count;
}

UvSet interpolateUvSet(const UvSet& a, const UvSet& b, double t, std::size_t fallbackLayers = 0) {
    const std::size_t layers = std::max({a.size(), b.size(), fallbackLayers});
    UvSet out;
    out.reserve(layers);
    for (std::size_t i = 0; i < layers; ++i) {
        const Uv ua = i < a.size() ? a[i] : Uv(0.0, 0.0);
        const Uv ub = i < b.size() ? b[i] : Uv(0.0, 0.0);
        out.push_back(lerp(ua, ub, t));
    }
    return out;
}

std::vector<float> interpolateWeights(const BMVert& a, const BMVert& b, double t) {
    const std::size_t count = std::max(a.weights.size(), b.weights.size());
    std::vector<float> result(count, 0.0f);
    for (std::size_t i = 0; i < count; ++i) {
        const double wa = i < a.weights.size() ? static_cast<double>(a.weights[i]) : 0.0;
        const double wb = i < b.weights.size() ? static_cast<double>(b.weights[i]) : 0.0;
        result[i] = static_cast<float>(wa * (1.0 - t) + wb * t);
    }
    return result;
}

Point vertexNormal(const BMVert& vertex) {
    Point sum(0.0);
    for (const BMEdge* edge : vertex.diskEdges) {
        if (!edge || !edge->radial) continue;
        const BMLoop* loop = edge->radial;
        for (std::uint32_t i = 0; i < edge->radialCount; ++i, loop = loop->radialNext)
            if (loop && loop->face) sum = sum + faceNormal(*loop->face);
    }
    return unitOrZero(sum);
}

// ------------------------------ Loop cut graph and snapshots

struct QuadLink {
    BMFace* face = nullptr;
    BMEdge* first = nullptr;
    BMEdge* opposite = nullptr;
};

struct EdgeAttributes {
    bool seam = false;
    float crease = 0.0f;
    float bevelWeight = 0.0f;
};

bool oppositeEdgeInQuad(BMFace& face, BMEdge* edge, BMEdge*& opposite,
                        std::array<BMVert*, 4>& vertices, std::array<UvSet, 4>& uv) {
    if (face.degree != 4 || !face.loop) return false;
    BMLoop* loop = face.loop;
    std::array<BMLoop*, 4> loops{};
    for (std::size_t i = 0; i < 4; ++i, loop = loop->next) loops[i] = loop;
    for (std::size_t i = 0; i < 4; ++i) {
        if (loops[i]->edge != edge) continue;
        for (std::size_t j = 0; j < 4; ++j) {
            const std::size_t index = (i + j) % 4;
            vertices[j] = loops[index]->vert;
            uv[j] = loops[index]->uv;
        }
        opposite = loops[(i + 2) % 4]->edge;
        return opposite && opposite != edge;
    }
    return false;
}

bool assignOppositeOrientation(const QuadLink& link, BMEdge* from,
                               const std::pair<BMVert*, BMVert*>& fromOrientation,
                               std::pair<BMVert*, BMVert*>& targetOrientation) {
    std::array<BMVert*, 4> vertices{};
    std::array<UvSet, 4> unusedUv{};
    BMEdge* opposite = nullptr;
    if (!oppositeEdgeInQuad(*link.face, from, opposite, vertices, unusedUv)) return false;
    if (opposite != (link.first == from ? link.opposite : link.first)) return false;
    if (vertices[0] == fromOrientation.first && vertices[1] == fromOrientation.second) {
        targetOrientation = {vertices[3], vertices[2]};
        return true;
    }
    if (vertices[0] == fromOrientation.second && vertices[1] == fromOrientation.first) {
        targetOrientation = {vertices[2], vertices[3]};
        return true;
    }
    return false;
}

struct OrderedRing {
    std::vector<BMEdge*> edges;
    std::vector<BMFace*> faces;
    bool closed = false;
    std::unordered_map<BMEdge*, std::pair<BMVert*, BMVert*>> orientation;
};

bool orderQuadRing(BMEdge& seed, OrderedRing& ring, std::string& error) {
    std::vector<QuadLink> links;
    std::unordered_map<BMEdge*, std::vector<std::size_t>> edgeLinks;
    std::unordered_set<BMFace*> seenFaces;
    std::queue<BMEdge*> pending;
    std::unordered_set<BMEdge*> seenEdges;
    pending.push(&seed);
    seenEdges.insert(&seed);
    while (!pending.empty()) {
        BMEdge* edge = pending.front();
        pending.pop();
        if (edge->radialCount > 2) {
            error = "Quad ring encounters a non-manifold edge";
            return false;
        }
        if (edge->radialCount == 0) continue;
        BMLoop* radial = edge->radial;
        for (std::uint32_t i = 0; i < edge->radialCount; ++i, radial = radial->radialNext) {
            if (!radial || !radial->face) {
                error = "Broken radial loop while tracing quad ring";
                return false;
            }
            if (radial->face->degree != 4) continue;
            BMEdge* opposite = nullptr;
            std::array<BMVert*, 4> vertices{};
            std::array<UvSet, 4> uv{};
            if (!oppositeEdgeInQuad(*radial->face, edge, opposite, vertices, uv)) {
                error = "Unable to identify opposite edge of a quad";
                return false;
            }
            if (seenFaces.insert(radial->face).second) {
                const std::size_t index = links.size();
                links.push_back({radial->face, edge, opposite});
                edgeLinks[edge].push_back(index);
                edgeLinks[opposite].push_back(index);
                if (seenEdges.insert(opposite).second) pending.push(opposite);
            } else {
                const auto found = edgeLinks.find(edge);
                if (found == edgeLinks.end() || std::none_of(found->second.begin(), found->second.end(),
                    [&links, radial](std::size_t index) { return links[index].face == radial->face; })) {
                    error = "Quad ring hits an already visited face from a different branch";
                    return false;
                }
            }
        }
    }
    if (links.empty()) {
        error = "Seed edge is not adjacent to a traversable quad";
        return false;
    }
    for (const auto& entry : edgeLinks) {
        if (entry.second.size() > 2) {
            error = "Quad ring branches at an edge";
            return false;
        }
    }

    BMEdge* start = &seed;
    std::vector<BMEdge*> endpoints;
    for (const auto& entry : edgeLinks)
        if (entry.second.size() == 1) endpoints.push_back(entry.first);
    if (!endpoints.empty()) {
        if (endpoints.size() != 2) {
            error = "Quad ring is disconnected, branched, or pinched";
            return false;
        }
        start = *std::min_element(endpoints.begin(), endpoints.end(),
            [](const BMEdge* a, const BMEdge* b) { return a->id < b->id; });
        ring.closed = false;
    } else {
        ring.closed = true;
    }

    BMEdge* current = start;
    BMFace* previousFace = nullptr;
    std::unordered_set<BMEdge*> orderedEdges;
    std::unordered_set<BMFace*> orderedFaces;
    ring.edges.clear();
    ring.faces.clear();
    while (current && orderedEdges.insert(current).second) {
        ring.edges.push_back(current);
        const auto found = edgeLinks.find(current);
        if (found == edgeLinks.end()) break;
        std::size_t chosen = std::numeric_limits<std::size_t>::max();
        for (const std::size_t idx : found->second) {
            if (links[idx].face != previousFace &&
                (chosen == std::numeric_limits<std::size_t>::max() ||
                 links[idx].face->id < links[chosen].face->id)) chosen = idx;
        }
        if (chosen == std::numeric_limits<std::size_t>::max()) break;
        QuadLink& link = links[chosen];
        ring.faces.push_back(link.face);
        orderedFaces.insert(link.face);
        BMEdge* next = link.first == current ? link.opposite : link.first;
        previousFace = link.face;
        if (ring.closed && next == start) break;
        current = next;
    }
    if (orderedFaces.size() != links.size() || (!ring.closed && ring.edges.size() != links.size() + 1) ||
        (ring.closed && ring.edges.size() != links.size())) {
        error = "Quad ring contains multiple components or a self-crossing cycle";
        return false;
    }

    // Propagate rail orientation from the seed. A contradictory assignment is a Mobius twist.
    ring.orientation.clear();
    ring.orientation.emplace(&seed, std::make_pair(seed.v0, seed.v1));
    std::queue<BMEdge*> orientationQueue;
    orientationQueue.push(&seed);
    while (!orientationQueue.empty()) {
        BMEdge* edge = orientationQueue.front();
        orientationQueue.pop();
        const auto found = edgeLinks.find(edge);
        if (found == edgeLinks.end()) continue;
        for (const std::size_t idx : found->second) {
            const QuadLink& link = links[idx];
            BMEdge* other = link.first == edge ? link.opposite : link.first;
            std::pair<BMVert*, BMVert*> expected{};
            if (!assignOppositeOrientation(link, edge, ring.orientation.at(edge), expected)) {
                error = "Could not align quad-ring rails";
                return false;
            }
            const auto prior = ring.orientation.find(other);
            if (prior == ring.orientation.end()) {
                ring.orientation.emplace(other, expected);
                orientationQueue.push(other);
            } else if (prior->second.first != expected.first || prior->second.second != expected.second) {
                error = "Closed quad ring is Mobius-twisted";
                return false;
            }
        }
    }
    if (ring.orientation.size() != edgeLinks.size()) {
        error = "Quad ring orientation did not reach every edge";
        return false;
    }
    return true;
}


// ------------------------------ Bridge loop path extraction

struct LoopPath {
    std::vector<BMVert*> vertices;
    std::vector<BMEdge*> edges;
    std::vector<double> parameters;
    bool closed = false;
    int boundaryDirection = 0;  // +1 follows adjacent face loops, -1 opposes them
    bool constrained = false;
};

bool extractLoopPath(BMesh& mesh, const std::vector<EdgeHandle>& handles,
                      LoopPath& path, std::string& error) {
    if (handles.empty()) {
        error = "An edge loop is empty";
        return false;
    }
    std::map<Index, BMEdge*> ordered;
    for (EdgeHandle handle : handles) {
        BMEdge* edge = mesh.resolve(handle);
        if (!edge) {
            error = "Loop contains a stale edge handle";
            return false;
        }
        if (edge->radialCount >= 2) {
            error = "Bridge input edges must be boundary or wire edges";
            return false;
        }
        if (!ordered.emplace(edge->id, edge).second) {
            error = "Bridge loop contains a duplicate edge handle";
            return false;
        }
    }
    std::unordered_map<BMVert*, std::vector<BMEdge*>> adjacency;
    for (const auto& entry : ordered) {
        BMEdge* edge = entry.second;
        adjacency[edge->v0].push_back(edge);
        adjacency[edge->v1].push_back(edge);
    }
    for (auto& entry : adjacency) {
        auto& edges = entry.second;
        std::sort(edges.begin(), edges.end(), [](const BMEdge* a, const BMEdge* b) {
            return a->id < b->id;
        });
        if (edges.size() > 2 || edges.empty()) {
            error = "Bridge selection branches at a vertex";
            return false;
        }
    }
    std::size_t componentVertices = 0;
    std::unordered_set<BMVert*> reached;
    std::queue<BMVert*> pending;
    pending.push(adjacency.begin()->first);
    reached.insert(adjacency.begin()->first);
    while (!pending.empty()) {
        BMVert* vertex = pending.front();
        pending.pop();
        ++componentVertices;
        for (BMEdge* edge : adjacency.at(vertex)) {
            BMVert* next = edge->v0 == vertex ? edge->v1 : edge->v0;
            if (reached.insert(next).second) pending.push(next);
        }
    }
    if (componentVertices != adjacency.size() || reached.size() != adjacency.size()) {
        error = "Bridge edge selection contains multiple components";
        return false;
    }
    std::vector<BMVert*> endpoints;
    for (const auto& entry : adjacency)
        if (entry.second.size() == 1) endpoints.push_back(entry.first);
    if (!endpoints.empty() && endpoints.size() != 2) {
        error = "Bridge selection is not a simple path or cycle";
        return false;
    }
    path.closed = endpoints.empty();
    BMVert* current = path.closed ? std::min_element(adjacency.begin(), adjacency.end(),
        [](const auto& a, const auto& b) { return a.first->id < b.first->id; })->first
        : *std::min_element(endpoints.begin(), endpoints.end(),
            [](const BMVert* a, const BMVert* b) { return a->id < b->id; });
    BMVert* start = current;
    BMEdge* previous = nullptr;
    path.vertices.clear();
    path.edges.clear();
    while (true) {
        path.vertices.push_back(current);
        BMEdge* nextEdge = nullptr;
        for (BMEdge* edge : adjacency.at(current)) {
            if (edge != previous) {
                nextEdge = edge;
                break;
            }
        }
        if (!nextEdge) break;
        path.edges.push_back(nextEdge);
        BMVert* nextVertex = nextEdge->v0 == current ? nextEdge->v1 : nextEdge->v0;
        previous = nextEdge;
        current = nextVertex;
        if (path.closed && current == start) break;
        if (path.edges.size() > ordered.size()) {
            error = "Bridge path traversal did not close deterministically";
            return false;
        }
    }
    if (path.edges.size() != ordered.size() ||
        (!path.closed && path.vertices.size() != path.edges.size() + 1) ||
        (path.closed && path.vertices.size() != path.edges.size())) {
        error = "Bridge edge selection is not one simple chain";
        return false;
    }

    int direction = 0;
    for (std::size_t i = 0; i < path.edges.size(); ++i) {
        BMEdge* edge = path.edges[i];
        if (edge->radialCount == 0) continue;
        const BMLoop* loop = edge->radial;
        const BMVert* from = path.vertices[i];
        const BMVert* to = path.closed ? path.vertices[(i + 1) % path.vertices.size()]
                                       : path.vertices[i + 1];
        const int currentDirection = loop->vert == from && loop->next->vert == to ? 1 :
                                     (loop->vert == to && loop->next->vert == from ? -1 : 0);
        if (currentDirection == 0) {
            error = "Boundary half-edge does not match selected path";
            return false;
        }
        if (direction == 0) direction = currentDirection;
        else if (direction != currentDirection) {
            error = "Boundary half-edge orientation is contradictory";
            return false;
        }
    }
    path.constrained = direction != 0;
    path.boundaryDirection = direction;
    return true;
}

void reversePath(LoopPath& path) {
    std::reverse(path.vertices.begin(), path.vertices.end());
    std::reverse(path.edges.begin(), path.edges.end());
    path.boundaryDirection = -path.boundaryDirection;
}

struct PathSample {
    Point position{0.0};
    std::vector<float> weights;
    std::size_t edgeIndex = 0;
};

PathSample samplePath(const LoopPath& path, double t) {
    PathSample sample;
    if (path.vertices.empty() || path.edges.empty()) return sample;
    if (path.closed) t -= std::floor(t);
    else t = std::clamp(t, 0.0, 1.0);

    double totalLength = 0.0;
    std::vector<double> edgeLengths(path.edges.size(), 0.0);
    for (std::size_t i = 0; i < path.edges.size(); ++i) {
        const std::size_t next = path.closed ? (i + 1U) % path.vertices.size() : i + 1U;
        edgeLengths[i] = glm::length(path.vertices[next]->co - path.vertices[i]->co);
        totalLength += edgeLengths[i];
    }
    if (!(totalLength > kEpsilon)) return sample;

    const double target = t * totalLength;
    double cumulative = 0.0;
    for (std::size_t i = 0; i < edgeLengths.size(); ++i) {
        const double length = edgeLengths[i];
        const bool last = i + 1U == edgeLengths.size();
        if (target <= cumulative + length || last) {
            const double local = length > kEpsilon
                ? std::clamp((target - cumulative) / length, 0.0, 1.0) : 0.0;
            const std::size_t next = path.closed ? (i + 1U) % path.vertices.size() : i + 1U;
            sample.position = lerp(path.vertices[i]->co, path.vertices[next]->co, local);
            sample.weights = interpolateWeights(*path.vertices[i], *path.vertices[next], local);
            sample.edgeIndex = i;
            return sample;
        }
        cumulative += length;
    }
    return sample;
}

std::vector<float> interpolateWeightSets(const std::vector<float>& a,
                                         const std::vector<float>& b, double t) {
    const std::size_t count = std::max(a.size(), b.size());
    std::vector<float> result(count, 0.0f);
    for (std::size_t i = 0; i < count; ++i) {
        const double wa = i < a.size() ? static_cast<double>(a[i]) : 0.0;
        const double wb = i < b.size() ? static_cast<double>(b[i]) : 0.0;
        result[i] = static_cast<float>(wa * (1.0 - t) + wb * t);
    }
    return result;
}

std::vector<double> pathParameters(const LoopPath& path) {
    std::vector<double> result;
    if (path.vertices.empty()) return result;
    const std::size_t n = path.vertices.size();
    result.reserve(n + (path.closed ? 1U : 0U));
    std::vector<double> lengths(path.edges.size(), 0.0);
    double total = 0.0;
    for (std::size_t i = 0; i < path.edges.size(); ++i) {
        const std::size_t j = path.closed ? (i + 1) % n : i + 1;
        lengths[i] = glm::length(path.vertices[j]->co - path.vertices[i]->co);
        total += lengths[i];
    }
    if (!(total > kEpsilon)) return result;
    double cumulative = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        result.push_back(cumulative / total);
        if (i < lengths.size()) cumulative += lengths[i];
    }
    if (path.closed) result.push_back(1.0);
    return result;
}

void rotateClosedPath(LoopPath& path, std::size_t offset) {
    if (!path.closed || path.vertices.empty()) return;
    const std::size_t n = path.vertices.size();
    offset %= n;
    std::rotate(path.vertices.begin(), path.vertices.begin() + static_cast<std::ptrdiff_t>(offset),
                path.vertices.end());
    std::rotate(path.edges.begin(), path.edges.begin() + static_cast<std::ptrdiff_t>(offset),
                path.edges.end());
}

BMFace* boundaryFaceForEdge(BMEdge* edge) {
    if (!edge || edge->radialCount != 1 || !edge->radial) return nullptr;
    return edge->radial->face;
}

Point boundaryOutTangent(const LoopPath& path, std::size_t edgeIndex) {
    if (edgeIndex >= path.edges.size()) return Point(0.0);
    BMEdge* edge = path.edges[edgeIndex];
    BMFace* face = boundaryFaceForEdge(edge);
    if (!face) return Point(0.0);
    Point direction = path.vertices[(edgeIndex + 1) % path.vertices.size()]->co -
                      path.vertices[edgeIndex]->co;
    if (path.boundaryDirection < 0) direction = direction * -1.0;
    const Point normal = faceNormal(*face);
    return unitOrZero(glm::cross(direction, normal));
}

BMVert* findOrCreateBridgeVertex(BMesh& mesh, const Point& position,
                                 const std::vector<float>& weightsA,
                                 const std::vector<float>& weightsB, double t) {
    BMVert* vertex = mesh.addVertex(position);
    vertex->weights = interpolateWeightSets(weightsA, weightsB, t);
    return vertex;
}

std::vector<double> mergeParameters(const std::vector<double>& a, const std::vector<double>& b,
                                    bool closed) {
    std::vector<double> values = a;
    values.insert(values.end(), b.begin(), b.end());
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end(), [](double x, double y) {
        return std::abs(x - y) < 1e-9;
    }), values.end());
    if (closed && !values.empty() && values.back() >= 1.0 - 1e-9) values.pop_back();
    return values;
}

// ------------------------------ Spin helpers

Point rotateAroundAxis(const Point& point, const Point& center, const Point& axis, double angle) {
    const Point relative = point - center;
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    return center + relative * cosine + glm::cross(axis, relative) * sine +
           axis * (glm::dot(axis, relative) * (1.0 - cosine));
}

double distanceToAxis(const Point& point, const Point& center, const Point& axis) {
    const Point relative = point - center;
    const Point radial = relative - axis * glm::dot(relative, axis);
    return glm::length(radial);
}

struct ProfilePath {
    std::vector<BMVert*> vertices;
    std::vector<BMEdge*> edges;
};

bool extractProfile(BMesh& mesh, const std::vector<EdgeHandle>& handles,
                    ProfilePath& profile, std::string& error) {
    if (handles.empty()) {
        error = "Edge profile selection is empty";
        return false;
    }
    LoopPath path;
    if (!extractLoopPath(mesh, handles, path, error)) return false;
    if (path.closed) {
        error = "Spin edge profile must be a simple open chain";
        return false;
    }
    for (BMEdge* edge : path.edges) {
        if (edge->radialCount != 0) {
            error = "Spin edge profile must not already belong to a face";
            return false;
        }
    }
    profile.vertices = std::move(path.vertices);
    profile.edges = std::move(path.edges);
    return true;
}

double signedVolume(const BMesh& mesh) {
    double volume = 0.0;
    for (BMFace* face : mesh.faces()) {
        if (!face || face->degree < 3) continue;
        BMLoop* first = face->loop;
        BMLoop* second = first->next;
        BMLoop* third = second->next;
        for (std::uint32_t i = 1; i + 1 < face->degree; ++i) {
            volume += glm::dot(first->vert->co,
                               glm::cross(second->vert->co, third->vert->co)) / 6.0;
            second = third;
            third = third->next;
        }
    }
    return volume;
}

void flipFaces(BMesh& mesh, const std::vector<FaceHandle>& faces) {
    for (FaceHandle handle : faces) if (mesh.isAlive(handle)) (void)mesh.flipFaceWinding(handle);
}

}  // namespace

// ============================================================================
// Loop Cut & Slide

LoopCutResult loopCutAndSlide(BMesh& mesh, EdgeHandle seedEdge,
                              const LoopCutOptions& options) {
    LoopCutResult result;
    if (!mesh.isAlive(seedEdge)) {
        result.message = "Seed edge handle is stale";
        return result;
    }
    if (options.cuts < 1 || !std::isfinite(options.slide) || !std::isfinite(options.smoothness)) {
        result.message = "Loop-cut options are invalid";
        return result;
    }
    if (options.slide < -1.0f || options.slide > 1.0f ||
        (!options.clampSlide && std::abs(options.slide) >= 1.0f)) {
        result.message = "Slide must remain strictly inside the edge when clamping is disabled";
        return result;
    }
    BMEdge* seed = mesh.resolve(seedEdge);
    if (!seed || (seed->radialCount != 1 && seed->radialCount != 2)) {
        result.message = "Seed edge valence must be one or two";
        return result;
    }

    BMeshTransaction transaction(mesh);
    const TopologyReport before = mesh.validateTopology();
    OrderedRing ring;
    std::string error;
    if (!orderQuadRing(*seed, ring, error)) {
        result.message = error;
        return result;
    }
    result.isClosedRing = ring.closed;
    if (ring.faces.empty()) {
        result.message = "No quad faces found in the ring";
        return result;
    }

    std::unordered_map<BMEdge*, FaceSnapshot> capSnapshots;
    std::unordered_set<BMFace*> quadSet(ring.faces.begin(), ring.faces.end());
    if (!ring.closed) {
        for (BMEdge* edge : {ring.edges.front(), ring.edges.back()}) {
            if (edge->radialCount != 2 || !edge->radial) continue;
            BMLoop* radial = edge->radial;
            BMFace* cap = nullptr;
            for (std::uint32_t i = 0; i < edge->radialCount; ++i, radial = radial->radialNext) {
                if (radial->face && quadSet.count(radial->face) == 0 && radial->face->degree != 4)
                    cap = radial->face;
            }
            if (cap) {
                FaceSnapshot snapshot;
                if (!snapshotFace(mesh, *cap, snapshot)) {
                    result.message = "Unable to snapshot a non-quad end cap";
                    return result;
                }
                capSnapshots.emplace(edge, std::move(snapshot));
            }
        }
    }

    std::vector<double> tValues;
    tValues.reserve(static_cast<std::size_t>(options.cuts));
    const double slide = options.clampSlide
        ? std::clamp(static_cast<double>(options.slide), -0.98, 0.98)
        : static_cast<double>(options.slide);
    for (std::uint32_t k = 1; k <= options.cuts; ++k) {
        const double base = static_cast<double>(k) / static_cast<double>(options.cuts + 1U);
        const double t = slide >= 0.0 ? base + slide * (1.0 - base) : base * (1.0 + slide);
        if (!(t > 0.0 && t < 1.0) || (!tValues.empty() && !(t > tValues.back()))) {
            result.message = "Slide parameters are not strictly ordered";
            return result;
        }
        tValues.push_back(t);
    }

    std::unordered_map<BMEdge*, std::vector<BMVert*>> edgePoints;
    std::unordered_map<BMEdge*, EdgeAttributes> edgeAttributes;
    for (BMEdge* edge : ring.edges) {
        const auto orientationIt = ring.orientation.find(edge);
        if (orientationIt == ring.orientation.end()) {
            result.message = "Quad ring rail orientation is missing an edge";
            return result;
        }
        const auto orientation = orientationIt->second;
        std::vector<BMVert*> points;
        points.reserve(tValues.size() + 2U);
        points.push_back(orientation.first);
        const Point normal = unitOrZero(vertexNormal(*orientation.first) + vertexNormal(*orientation.second));
        const double edgeLength = glm::length(orientation.second->co - orientation.first->co);
        for (const double t : tValues) {
            Point p = lerp(orientation.first->co, orientation.second->co, t);
            if (options.smoothness != 0.0f && glm::length(normal) > 0.0) {
                const double offset = std::clamp(static_cast<double>(options.smoothness), -1.0, 1.0) *
                                      edgeLength * 0.02 * std::sin(kPi * t);
                p = p + normal * offset;
            }
            BMVert* vertex = mesh.addVertex(p);
            vertex->weights = interpolateWeights(*orientation.first, *orientation.second, t);
            points.push_back(vertex);
            ++result.createdVertices;
        }
        points.push_back(orientation.second);
        edgePoints.emplace(edge, std::move(points));
        edgeAttributes.emplace(edge, EdgeAttributes{edge->seam, edge->crease, edge->bevelWeight});
    }

    // Snapshot the original quad loop data before removal and prepare its sub-quads.
    std::vector<FaceSnapshot> quadSnapshots;
    quadSnapshots.reserve(ring.faces.size());
    for (BMFace* face : ring.faces) {
        FaceSnapshot snapshot;
        if (!snapshotFace(mesh, *face, snapshot) || snapshot.vertices.size() != 4) {
            result.message = "Quad ring changed while snapshotting";
            return result;
        }
        quadSnapshots.push_back(std::move(snapshot));
    }

    std::vector<FaceHandle> facesToKill;
    facesToKill.reserve(ring.faces.size() + capSnapshots.size());
    for (BMFace* face : ring.faces) facesToKill.push_back(mesh.handle(face));
    std::unordered_set<BMFace*> capSet;
    for (const auto& entry : capSnapshots) {
        if (capSet.insert(entry.second.face).second) facesToKill.push_back(entry.second.handle);
    }
    std::vector<EdgeHandle> edgesToKill;
    edgesToKill.reserve(ring.edges.size());
    for (BMEdge* edge : ring.edges) edgesToKill.push_back(mesh.handle(edge));
    if (!mesh.killFaces(facesToKill) || !mesh.killEdges(edgesToKill)) {
        result.message = "Batch removal of the quad ring failed";
        return result;
    }

    for (const FaceSnapshot& snapshot : quadSnapshots) {
        std::size_t baseIndex = 4U;
        for (std::size_t i = 0; i < 4; ++i) {
            const std::size_t opposite = (i + 2U) % 4U;
            if (ring.orientation.count(snapshot.edges[i]) != 0 &&
                ring.orientation.count(snapshot.edges[opposite]) != 0) {
                baseIndex = i;
                break;
            }
        }
        if (baseIndex == 4U) {
            result.message = "Quad face is missing an oriented rail edge";
            return result;
        }
        std::array<BMVert*, 4> verticesInFace{};
        std::array<UvSet, 4> uvInFace{};
        std::array<BMEdge*, 4> edgesInFace{};
        for (std::size_t i = 0; i < 4; ++i) {
            const std::size_t index = (baseIndex + i) % 4U;
            verticesInFace[i] = snapshot.vertices[index];
            uvInFace[i] = snapshot.uv[index];
            edgesInFace[i] = snapshot.edges[index];
        }
        BMEdge* edgeA = edgesInFace[0];
        BMEdge* edgeB = edgesInFace[2];
        const auto orientationA = ring.orientation.find(edgeA);
        const auto orientationB = ring.orientation.find(edgeB);
        if (orientationA == ring.orientation.end() || orientationB == ring.orientation.end()) {
            result.message = "Quad face is missing an oriented rail edge";
            return result;
        }
        const bool aForward = orientationA->second.first == verticesInFace[0];
        const bool bForward = orientationB->second.first == verticesInFace[3];
        if (aForward != bForward) {
            result.message = "Quad-ring rail directions disagree across one face";
            return result;
        }
        const std::size_t layers = uvLayerCount(std::vector<UvSet>(uvInFace.begin(), uvInFace.end()));
        std::vector<BMVert*> aPoints = edgePoints.at(edgeA);
        std::vector<BMVert*> bPoints = edgePoints.at(edgeB);
        if (!aForward) {
            std::reverse(aPoints.begin(), aPoints.end());
            std::reverse(bPoints.begin(), bPoints.end());
        }
        std::vector<double> params(options.cuts + 2U, 0.0);
        for (std::size_t i = 0; i < params.size(); ++i) {
            if (i == 0) params[i] = 0.0;
            else if (i + 1U == params.size()) params[i] = 1.0;
            else params[i] = aForward ? tValues[i - 1U] : 1.0 - tValues[options.cuts - i];
        }
        for (std::size_t k = 0; k + 1 < aPoints.size(); ++k) {
            std::vector<BMVert*> vertices{aPoints[k], aPoints[k + 1], bPoints[k + 1], bPoints[k]};
            const double t0 = params[k];
            const double t1 = params[k + 1];
            const UvSet bottom0 = interpolateUvSet(uvInFace[0], uvInFace[1], t0, layers);
            const UvSet bottom1 = interpolateUvSet(uvInFace[0], uvInFace[1], t1, layers);
            const UvSet top0 = interpolateUvSet(uvInFace[3], uvInFace[2], t0, layers);
            const UvSet top1 = interpolateUvSet(uvInFace[3], uvInFace[2], t1, layers);
            const std::vector<UvSet> uv{bottom0, bottom1, top1, top0};
            const FaceHandle handle = addFace(mesh, vertices, uv);
            if (!handle) {
                result.message = "Failed to rebuild a loop-cut sub-quad";
                return result;
            }
            result.createdFaceHandles.push_back(handle);
            ++result.createdFaces;
        }
        for (std::size_t k = 1; k + 1 < aPoints.size(); ++k) {
            const EdgeHandle cut = mesh.findEdge(mesh.handle(aPoints[k]), mesh.handle(bPoints[k]));
            if (cut) result.cutEdges.push_back(cut);
        }
    }

    // Restore cap polygons with ordered inserted edge vertices and interpolated loop UVs.
    for (const auto& entry : capSnapshots) {
        const BMEdge* capEdge = entry.first;
        const FaceSnapshot& snapshot = entry.second;
        std::vector<BMVert*> vertices;
        std::vector<UvSet> uv;
        const std::size_t layers = uvLayerCount(snapshot.uv);
        for (std::size_t i = 0; i < snapshot.vertices.size(); ++i) {
            BMVert* a = snapshot.vertices[i];
            BMVert* b = snapshot.vertices[(i + 1) % snapshot.vertices.size()];
            vertices.push_back(a);
            uv.push_back(snapshot.uv[i]);
            if (snapshot.edges[i] != capEdge) continue;
            const auto orientationIt = ring.orientation.find(const_cast<BMEdge*>(capEdge));
            if (orientationIt == ring.orientation.end()) {
                result.message = "End-cap edge is missing its rail orientation";
                return result;
            }
            const auto orientation = orientationIt->second;
            const bool forward = a == orientation.first;
            for (std::size_t k = 0; k < tValues.size(); ++k) {
                const std::size_t index = forward ? k + 1U : tValues.size() - k;
                const auto edgePointIt = edgePoints.find(const_cast<BMEdge*>(capEdge));
                if (edgePointIt == edgePoints.end() || index >= edgePointIt->second.size()) {
                    result.message = "End-cap edge cut points are missing";
                    return result;
                }
                vertices.push_back(edgePointIt->second[index]);
                uv.push_back(interpolateUvSet(snapshot.uv[i], snapshot.uv[(i + 1) % snapshot.uv.size()],
                                               forward ? tValues[k] : 1.0 - tValues[k], layers));
            }
            (void)b;
        }
        const FaceHandle cap = addFace(mesh, vertices, uv);
        if (!cap) {
            result.message = "Failed to rebuild a spliced non-quad end cap";
            return result;
        }
        result.createdFaceHandles.push_back(cap);
        ++result.createdFaces;
    }

    // Restore edge attributes on every segment of each original ring edge.
    for (BMEdge* oldEdge : ring.edges) {
        const auto attributesIt = edgeAttributes.find(oldEdge);
        const auto pointsIt = edgePoints.find(oldEdge);
        if (attributesIt == edgeAttributes.end() || pointsIt == edgePoints.end()) {
            result.message = "Original edge metadata snapshot is missing";
            return result;
        }
        const EdgeAttributes attributes = attributesIt->second;
        const std::vector<BMVert*>& points = pointsIt->second;
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            const EdgeHandle handle = mesh.findEdge(mesh.handle(points[i]), mesh.handle(points[i + 1]));
            BMEdge* edge = mesh.resolve(handle);
            if (!edge) continue;
            edge->seam = attributes.seam;
            edge->crease = attributes.crease;
            edge->bevelWeight = attributes.bevelWeight;
        }
    }

    const TopologyReport after = mesh.validateTopology();
    if (!topologyHasNoNewDefects(before, after, true) || after.winding_conflicts != 0 ||
        after.non_manifold_edges != 0) {
        result.message = "Loop cut failed topology, winding, or manifold validation";
        return result;
    }
    for (FaceHandle handle : result.createdFaceHandles) {
        BMFace* face = mesh.resolve(handle);
        if (!face || !(polygonArea(*face) > kFaceAreaEpsilon) || !triangulates(*face)) {
            result.message = "Loop cut created a face that is degenerate or cannot be triangulated";
            return result;
        }
        BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next)
            for (const Uv& coord : loop->uv)
                if (!finite(coord)) {
                    result.message = "Loop cut generated non-finite UV coordinates";
                    return result;
                }
    }
    transaction.commit();
    result.ok = true;
    result.message = "Loop cut completed";
    return result;
}

// ============================================================================
// Bridge Edge Loops

BridgeResult bridgeEdgeLoops(BMesh& mesh, const std::vector<EdgeHandle>& loopA,
                             const std::vector<EdgeHandle>& loopB,
                             const BridgeOptions& options) {
    BridgeResult result;
    if (options.segments < 1 || loopA.empty() || loopB.empty() ||
        !std::isfinite(options.smoothness)) {
        result.message = "Bridge options or loop selections are invalid";
        return result;
    }
    BMeshTransaction transaction(mesh);
    const TopologyReport before = mesh.validateTopology();
    LoopPath a;
    LoopPath b;
    std::string error;
    if (!extractLoopPath(mesh, loopA, a, error) || !extractLoopPath(mesh, loopB, b, error)) {
        result.message = error;
        return result;
    }
    if (a.closed != b.closed) {
        result.message = "Cannot bridge an open path to a closed cycle";
        return result;
    }
    std::unordered_set<BMVert*> usedA(a.vertices.begin(), a.vertices.end());
    for (BMVert* vertex : b.vertices) {
        if (usedA.count(vertex) != 0) {
            result.message = "Bridge loops share a vertex";
            return result;
        }
    }
    for (BMEdge* edge : a.edges)
        if (std::find(b.edges.begin(), b.edges.end(), edge) != b.edges.end()) {
            result.message = "Bridge loops share an edge";
            return result;
        }

    if (a.constrained && a.boundaryDirection != -1) reversePath(a);
    if (b.constrained && b.boundaryDirection != 1) reversePath(b);

    if (a.closed) {
        if (a.vertices.size() == b.vertices.size()) {
            const std::size_t count = a.vertices.size();
            double best = std::numeric_limits<double>::infinity();
            std::size_t bestShift = 0;
            for (std::size_t shift = 0; shift < count; ++shift) {
                double cost = 0.0;
                for (std::size_t i = 0; i < count; ++i) {
                    const Point delta = a.vertices[i]->co - b.vertices[(i + shift) % count]->co;
                    cost += glm::dot(delta, delta);
                }
                if (cost < best) {
                    best = cost;
                    bestShift = shift;
                }
            }
            const std::int64_t n = static_cast<std::int64_t>(count);
            std::int64_t offset = (static_cast<std::int64_t>(bestShift) +
                                   static_cast<std::int64_t>(options.twist)) % n;
            if (offset < 0) offset += n;
            rotateClosedPath(b, static_cast<std::size_t>(offset));
        } else {
            std::size_t nearest = 0;
            double best = std::numeric_limits<double>::infinity();
            for (std::size_t i = 0; i < b.vertices.size(); ++i) {
                const Point delta = a.vertices.front()->co - b.vertices[i]->co;
                const double distance = glm::dot(delta, delta);
                if (distance < best) {
                    best = distance;
                    nearest = i;
                }
            }
            const std::int64_t n = static_cast<std::int64_t>(b.vertices.size());
            std::int64_t offset = (static_cast<std::int64_t>(nearest) +
                                   static_cast<std::int64_t>(options.twist)) % n;
            if (offset < 0) offset += n;
            rotateClosedPath(b, static_cast<std::size_t>(offset));
        }
    } else if (!a.constrained && !b.constrained) {
        const double direct = glm::length(a.vertices.front()->co - b.vertices.front()->co) +
                              glm::length(a.vertices.back()->co - b.vertices.back()->co);
        const double reverse = glm::length(a.vertices.front()->co - b.vertices.back()->co) +
                               glm::length(a.vertices.back()->co - b.vertices.front()->co);
        if (reverse < direct) reversePath(b);
    } else if (!a.constrained && b.constrained) {
        const double direct = glm::length(a.vertices.front()->co - b.vertices.front()->co) +
                              glm::length(a.vertices.back()->co - b.vertices.back()->co);
        const double reverse = glm::length(a.vertices.back()->co - b.vertices.front()->co) +
                               glm::length(a.vertices.front()->co - b.vertices.back()->co);
        if (reverse < direct) reversePath(a);
    } else if (a.constrained && !b.constrained) {
        const double direct = glm::length(a.vertices.front()->co - b.vertices.front()->co) +
                              glm::length(a.vertices.back()->co - b.vertices.back()->co);
        const double reverse = glm::length(a.vertices.front()->co - b.vertices.back()->co) +
                               glm::length(a.vertices.back()->co - b.vertices.front()->co);
        if (reverse < direct) reversePath(b);
    } else if (a.constrained && b.constrained) {
        const double direct = glm::length(a.vertices.front()->co - b.vertices.front()->co) +
                              glm::length(a.vertices.back()->co - b.vertices.back()->co);
        const double reverse = glm::length(a.vertices.front()->co - b.vertices.back()->co) +
                               glm::length(a.vertices.back()->co - b.vertices.front()->co);
        // Half-edge constraints are authoritative; a contradictory endpoint pairing is unsafe.
        if (reverse + 1e-8 < direct && options.autoAlignWinding) {
            result.message = "Open boundary winding constraints imply a contradictory endpoint twist";
            return result;
        }
    }

    const std::vector<double> paramsA = pathParameters(a);
    const std::vector<double> paramsB = pathParameters(b);
    if (paramsA.empty() || paramsB.empty()) {
        result.message = "Bridge loop has zero total length";
        return result;
    }
    const std::vector<double> common = mergeParameters(paramsA, paramsB, a.closed);
    if (common.size() < 3 || (a.closed && common.size() < 3)) {
        result.message = "Bridge loops have insufficient distinct arc-length samples";
        return result;
    }

    const auto makeBoundarySamples = [](const LoopPath& path) {
        std::vector<BMVert*> vertices = path.vertices;
        if (path.closed) vertices.push_back(path.vertices.front());
        return vertices;
    };
    std::vector<BMVert*> bottom = makeBoundarySamples(a);
    std::vector<BMVert*> top = makeBoundarySamples(b);
    std::vector<BMVert*> previousRing = bottom;
    std::vector<double> previousParameters = paramsA;
    const std::uint32_t axialSegments = options.segments;
    const double smoothness = std::clamp(static_cast<double>(options.smoothness), -1.0, 1.0);

    std::string zipperError;
    auto emitZipper = [&](const std::vector<BMVert*>& first, const std::vector<double>& firstParams,
                          const std::vector<BMVert*>& second, const std::vector<double>& secondParams,
                          double u0, double u1) -> bool {
        if (first.size() != firstParams.size() || second.size() != secondParams.size()) {
            zipperError = "sample and parameter counts differ";
            return false;
        }
        std::size_t i = 0;
        std::size_t j = 0;
        while (i + 1 < first.size() || j + 1 < second.size()) {
            const double nextA = i + 1 < firstParams.size() ? firstParams[i + 1] : 2.0;
            const double nextB = j + 1 < secondParams.size() ? secondParams[j + 1] : 2.0;
            std::vector<BMVert*> faceVerticesList;
            std::vector<double> faceArcParameters;
            if (std::abs(nextA - nextB) <= 1e-9) {
                if (i + 1 >= first.size() || j + 1 >= second.size()) {
                    zipperError = "equal parameter event exceeded a loop endpoint";
                    return false;
                }
                faceVerticesList = {first[i], first[i + 1], second[j + 1], second[j]};
                faceArcParameters = {firstParams[i], firstParams[i + 1],
                                     secondParams[j + 1], secondParams[j]};
                ++i;
                ++j;
            } else if (nextA < nextB) {
                if (i + 1 >= first.size()) {
                    zipperError = "first loop advanced past its endpoint";
                    return false;
                }
                faceVerticesList = {first[i], first[i + 1], second[j]};
                faceArcParameters = {firstParams[i], firstParams[i + 1], secondParams[j]};
                ++i;
            } else {
                if (j + 1 >= second.size()) {
                    zipperError = "second loop advanced past its endpoint";
                    return false;
                }
                faceVerticesList = {first[i], second[j + 1], second[j]};
                faceArcParameters = {firstParams[i], secondParams[j + 1], secondParams[j]};
                ++j;
            }
            const double u = (u0 + u1) * 0.5;
            std::vector<UvSet> uv;
            uv.reserve(faceVerticesList.size());
            for (double arc : faceArcParameters) uv.push_back({Uv(arc, u)});
            const FaceHandle handle = addFace(mesh, faceVerticesList, uv);
            if (!handle) {
                zipperError = "BMesh rejected a zipper face (duplicate or invalid vertices)";
                return false;
            }
            BMFace* addedFace = mesh.resolve(handle);
            if (faceVerticesList.size() == 4U && addedFace && !triangulates(*addedFace)) {
                // A twisted bridge can create a non-planar quad whose Newell projection is
                // degenerate. Replace it with a deterministic diagonal split when one exists.
                const std::array<std::array<std::size_t, 3>, 2> diagonal02{{
                    {{0U, 1U, 2U}}, {{0U, 2U, 3U}}}};
                const std::array<std::array<std::size_t, 3>, 2> diagonal13{{
                    {{0U, 1U, 3U}}, {{1U, 2U, 3U}}}};
                auto splitScore = [&faceVerticesList](const auto& split) {
                    const Point n0 = glm::cross(
                        faceVerticesList[split[0][1]]->co - faceVerticesList[split[0][0]]->co,
                        faceVerticesList[split[0][2]]->co - faceVerticesList[split[0][0]]->co);
                    const Point n1 = glm::cross(
                        faceVerticesList[split[1][1]]->co - faceVerticesList[split[1][0]]->co,
                        faceVerticesList[split[1][2]]->co - faceVerticesList[split[1][0]]->co);
                    const double length0 = glm::length(n0);
                    const double length1 = glm::length(n1);
                    if (!(length0 > 2.0 * kFaceAreaEpsilon) ||
                        !(length1 > 2.0 * kFaceAreaEpsilon) ||
                        glm::dot(n0, n1) < -1e-10 * length0 * length1) return -1.0;
                    return std::min(length0, length1);
                };
                const double score02 = splitScore(diagonal02);
                const double score13 = splitScore(diagonal13);
                if (score02 < 0.0 && score13 < 0.0) {
                    zipperError = "Twisted bridge quad has no valid non-degenerate triangulation";
                    return false;
                }
                const auto& chosen = score02 >= score13 ? diagonal02 : diagonal13;
                if (!mesh.killFaces(std::vector<FaceHandle>{handle})) {
                    zipperError = "Could not replace a non-planar bridge quad";
                    return false;
                }
                for (const auto& triangle : chosen) {
                    std::vector<BMVert*> triangleVertices{
                        faceVerticesList[triangle[0]], faceVerticesList[triangle[1]],
                        faceVerticesList[triangle[2]]};
                    std::vector<UvSet> triangleUv{
                        uv[triangle[0]], uv[triangle[1]], uv[triangle[2]]};
                    const FaceHandle triangleHandle = addFace(mesh, triangleVertices, triangleUv);
                    if (!triangleHandle) {
                        zipperError = "BMesh rejected a bridge triangulation";
                        return false;
                    }
                    result.bridgeFaces.push_back(triangleHandle);
                    ++result.createdFaces;
                }
            } else {
                result.bridgeFaces.push_back(handle);
                ++result.createdFaces;
            }
        }
        return true;
    };

    for (std::uint32_t segment = 1; segment <= axialSegments; ++segment) {
        const double u = static_cast<double>(segment) / static_cast<double>(axialSegments);
        std::vector<BMVert*> currentRing;
        std::vector<double> currentParams;
        if (segment == axialSegments) {
            currentRing = top;
            currentParams = paramsB;
        } else {
            currentParams = common;
            currentRing.reserve(common.size());
            for (const double parameter : common) {
                const PathSample sampleA = samplePath(a, parameter);
                const PathSample sampleB = samplePath(b, parameter);
                const Point pa = sampleA.position;
                const Point pb = sampleB.position;
                Point position = lerp(pa, pb, u);
                if (smoothness > 0.0) {
                    const Point tangentA = boundaryOutTangent(a, sampleA.edgeIndex);
                    const Point tangentB = boundaryOutTangent(b, sampleB.edgeIndex);
                    const double distance = glm::length(pb - pa);
                    const double h00 = 2.0 * u * u * u - 3.0 * u * u + 1.0;
                    const double h10 = u * u * u - 2.0 * u * u + u;
                    const double h01 = -2.0 * u * u * u + 3.0 * u * u;
                    const double h11 = u * u * u - u * u;
                    position = pa * h00 + tangentA * (h10 * smoothness * distance) +
                               pb * h01 + tangentB * (h11 * smoothness * distance);
                }
                BMVert* vertex = findOrCreateBridgeVertex(mesh, position,
                    sampleA.weights, sampleB.weights, u);
                currentRing.push_back(vertex);
                ++result.createdVertices;
            }
            if (a.closed) {
                currentRing.push_back(currentRing.front());
                currentParams.push_back(1.0);
            }
        }
        if (!emitZipper(previousRing, previousParameters, currentRing, currentParams,
                        static_cast<double>(segment - 1U) / static_cast<double>(axialSegments), u)) {
            result.message = "Failed to build manifold bridge loft: " + zipperError;
            return result;
        }
        previousRing = std::move(currentRing);
        previousParameters = std::move(currentParams);
    }

    const TopologyReport after = mesh.validateTopology();
    if (!topologyHasNoNewDefects(before, after, true) || after.winding_conflicts != 0 ||
        after.non_manifold_edges != 0) {
        result.message = "Bridge failed topology, winding, or manifold validation";
        return result;
    }
    for (FaceHandle handle : result.bridgeFaces) {
        BMFace* face = mesh.resolve(handle);
        if (!face || !(polygonArea(*face) > kFaceAreaEpsilon) || !triangulates(*face)) {
            result.message = "Bridge generated a degenerate or non-triangulatable face";
            return result;
        }
        BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next)
            for (const Uv& coord : loop->uv)
                if (!finite(coord)) {
                    result.message = "Bridge generated non-finite UV coordinates";
                    return result;
                }
    }
    transaction.commit();
    result.ok = true;
    result.message = "Edge loops bridged";
    return result;
}

// ============================================================================
// Spin

SpinResult spinGeometry(BMesh& mesh, const SpinSelection& selection,
                        const SpinOptions& options) {
    SpinResult result;
    const Point center(options.center);
    Point axis(options.axis);
    const double axisLength = glm::length(axis);
    const double angle = static_cast<double>(options.angleRadians);
    const double twoPi = 2.0 * kPi;
    if (options.steps < 1 || !(axisLength > 1e-6) || !finite(axis) ||
        !std::isfinite(angle) || std::abs(angle) <= 1e-5 || std::abs(angle) > twoPi + 1e-3 ||
        !finite(center) || !std::isfinite(options.mergeTolerance) || options.mergeTolerance < 0.0f) {
        result.message = "Spin axis, angle, steps, or tolerance are invalid";
        return result;
    }
    if (selection.edges.empty() && selection.faces.empty()) {
        result.message = "Spin requires at least one selected edge or face";
        return result;
    }
    axis = axis / axisLength;
    const bool full360 = options.autoMerge360 &&
                         std::abs(std::abs(angle) - twoPi) <= 1e-3;
    if (full360 && options.steps < 3) {
        result.message = "A merged 360-degree spin requires at least three steps";
        return result;
    }
    for (VertHandle handle : selection.vertices)
        if (!mesh.isAlive(handle)) {
            result.message = "Spin selection contains a stale vertex handle";
            return result;
        }
    for (EdgeHandle handle : selection.edges)
        if (!mesh.isAlive(handle)) {
            result.message = "Spin selection contains a stale edge handle";
            return result;
        }

    BMeshTransaction transaction(mesh);
    const TopologyReport before = mesh.validateTopology();
    const std::uint32_t lastStep = full360 ? options.steps - 1U : options.steps;

    if (selection.faces.empty()) {
        ProfilePath profile;
        std::string error;
        if (!extractProfile(mesh, selection.edges, profile, error)) {
            result.message = error;
            return result;
        }
        std::unordered_set<BMVert*> poles;
        for (BMVert* vertex : profile.vertices)
            if (distanceToAxis(vertex->co, center, axis) <= static_cast<double>(options.mergeTolerance))
                poles.insert(vertex);

        std::unordered_map<BMVert*, std::vector<BMVert*>> rings;
        for (BMVert* vertex : profile.vertices) {
            std::vector<BMVert*> points(options.steps + 1U, nullptr);
            points[0] = vertex;
            if (poles.count(vertex) != 0) {
                std::fill(points.begin(), points.end(), vertex);
            } else {
                const std::uint32_t end = full360 ? options.steps - 1U : options.steps;
                for (std::uint32_t step = 1; step <= end; ++step) {
                    const double theta = angle * static_cast<double>(step) / static_cast<double>(options.steps);
                    BMVert* rotated = mesh.addVertex(rotateAroundAxis(vertex->co, center, axis, theta));
                    rotated->weights = vertex->weights;
                    points[step] = rotated;
                    ++result.createdVertices;
                }
                if (full360) points[options.steps] = vertex;
            }
            rings.emplace(vertex, std::move(points));
        }

        bool reverseWinding = false;
        bool windingChosen = false;
        for (std::size_t edgeIndex = 0; edgeIndex < profile.edges.size(); ++edgeIndex) {
            BMVert* u = profile.vertices[edgeIndex];
            BMVert* v = profile.vertices[edgeIndex + 1U];
            const bool uPole = poles.count(u) != 0;
            const bool vPole = poles.count(v) != 0;
            if (uPole && vPole) continue;
            for (std::uint32_t step = 0; step < options.steps; ++step) {
                BMVert* u0 = rings.at(u)[step];
                BMVert* v0 = rings.at(v)[step];
                BMVert* u1 = rings.at(u)[step + 1U];
                BMVert* v1 = rings.at(v)[step + 1U];
                std::vector<BMVert*> vertices;
                if (uPole) vertices = {u, v0, v1};
                else if (vPole) vertices = {u0, v, u1};
                else vertices = {u0, v0, v1, u1};
                if (!windingChosen) {
                    const Point p0 = vertices[0]->co;
                    const Point p1 = vertices[1]->co;
                    const Point p2 = vertices[2]->co;
                    const Point normal = glm::cross(p1 - p0, p2 - p0);
                    Point radial = (p0 + p1 + p2) / 3.0 - center;
                    radial = radial - axis * glm::dot(radial, axis);
                    reverseWinding = glm::dot(normal, radial) < 0.0;
                    windingChosen = true;
                }
                if (reverseWinding) std::reverse(vertices.begin(), vertices.end());
                const double u0Param = static_cast<double>(edgeIndex) /
                                       static_cast<double>(profile.edges.size());
                const double u1Param = static_cast<double>(edgeIndex + 1U) /
                                       static_cast<double>(profile.edges.size());
                const double v0Param = static_cast<double>(step) / static_cast<double>(options.steps);
                const double v1Param = static_cast<double>(step + 1U) / static_cast<double>(options.steps);
                const std::vector<UvSet> uv = vertices.size() == 3
                    ? std::vector<UvSet>{UvSet{Uv(u0Param, v0Param)}, UvSet{Uv(u1Param, v0Param)},
                                         UvSet{Uv(u1Param, v1Param)}}
                    : std::vector<UvSet>{UvSet{Uv(u0Param, v0Param)}, UvSet{Uv(u1Param, v0Param)},
                                         UvSet{Uv(u1Param, v1Param)}, UvSet{Uv(u0Param, v1Param)}};
                const FaceHandle handle = addFace(mesh, vertices, uv);
                if (!handle) {
                    result.message = "Spin could not construct a profile face";
                    return result;
                }
                result.createdFaceHandles.push_back(handle);
                ++result.createdFaces;
            }
        }
        if (full360 && signedVolume(mesh) < 0.0) flipFaces(mesh, result.createdFaceHandles);
        result.closedRevolution = full360;
    } else {
        std::vector<FaceSnapshot> snapshots;
        std::string error;
        if (!faceSetValid(selection.faces, mesh, snapshots, error)) {
            result.message = error.empty() ? "Spin face selection is empty" : error;
            return result;
        }
        // Require one edge-connected island and collect its unique boundary edges.
        std::unordered_map<BMEdge*, std::uint32_t> selectedUses;
        std::unordered_set<BMVert*> selectedVertices;
        std::unordered_set<BMFace*> selectedFaces;
        for (const FaceSnapshot& snapshot : snapshots) {
            selectedFaces.insert(snapshot.face);
            for (BMVert* vertex : snapshot.vertices) selectedVertices.insert(vertex);
            for (BMEdge* edge : snapshot.edges) ++selectedUses[edge];
        }
        if (selectedFaces.size() != snapshots.size()) {
            result.message = "Face selection contains duplicates";
            return result;
        }
        std::unordered_set<BMFace*> reached;
        std::queue<BMFace*> pending;
        pending.push(snapshots.front().face);
        reached.insert(snapshots.front().face);
        while (!pending.empty()) {
            BMFace* face = pending.front();
            pending.pop();
            BMLoop* loop = face->loop;
            for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) {
                if (selectedUses[loop->edge] != 2) continue;
                BMLoop* radial = loop->edge->radial;
                for (std::uint32_t j = 0; j < loop->edge->radialCount; ++j, radial = radial->radialNext)
                    if (radial->face != face && selectedFaces.count(radial->face) != 0 &&
                        reached.insert(radial->face).second) pending.push(radial->face);
            }
        }
        if (reached.size() != selectedFaces.size()) {
            result.message = "Spin face selection contains multiple islands";
            return result;
        }

        struct BoundaryEdge { BMEdge* edge{}; BMVert* from{}; BMVert* to{}; FaceSnapshot* owner{};
                             std::size_t loopIndex{}; };
        std::vector<BoundaryEdge> boundary;
        std::unordered_map<BMVert*, std::uint32_t> boundaryDegree;
        bool allStandalone = true;
        bool allAttached = true;
        for (FaceSnapshot& snapshot : snapshots) {
            for (std::size_t i = 0; i < snapshot.edges.size(); ++i) {
                BMEdge* edge = snapshot.edges[i];
                if (selectedUses[edge] != 1) continue;
                if (edge->radialCount > 2) {
                    result.message = "Spin face boundary contains a non-manifold edge";
                    return result;
                }
                allStandalone = allStandalone && edge->radialCount == 1;
                allAttached = allAttached && edge->radialCount == 2;
                boundary.push_back({edge, snapshot.vertices[i],
                                    snapshot.vertices[(i + 1U) % snapshot.vertices.size()],
                                    &snapshot, i});
                ++boundaryDegree[snapshot.vertices[i]];
                ++boundaryDegree[snapshot.vertices[(i + 1U) % snapshot.vertices.size()]];
            }
        }
        if (boundary.empty() || (!allStandalone && !allAttached)) {
            result.message = "Spin requires one simple boundary island (standalone or attached)";
            return result;
        }
        for (const auto& entry : boundaryDegree)
            if (entry.second != 2) {
                result.message = "Spin boundary is pinched or has multiple loops";
                return result;
            }
        if (full360 && !allStandalone) {
            result.message = "A 360-degree face-region spin requires a standalone profile island";
            return result;
        }

        std::unordered_set<BMVert*> poles;
        for (BMVert* vertex : selectedVertices)
            if (distanceToAxis(vertex->co, center, axis) <= static_cast<double>(options.mergeTolerance))
                poles.insert(vertex);

        std::unordered_map<BMVert*, std::vector<BMVert*>> rings;
        for (BMVert* vertex : selectedVertices) {
            std::vector<BMVert*> points(options.steps + 1U, nullptr);
            points[0] = vertex;
            if (poles.count(vertex) != 0) {
                // A pole remains a single topological vertex throughout the sweep.
                std::fill(points.begin(), points.end(), vertex);
            } else {
                for (std::uint32_t step = 1; step <= lastStep; ++step) {
                    const double theta = angle * static_cast<double>(step) / static_cast<double>(options.steps);
                    BMVert* rotated = mesh.addVertex(rotateAroundAxis(vertex->co, center, axis, theta));
                    rotated->weights = vertex->weights;
                    points[step] = rotated;
                    ++result.createdVertices;
                }
                if (full360) points[options.steps] = vertex;
            }
            rings.emplace(vertex, std::move(points));
        }

        // Remove the initial region for attached or full-revolution sweeps. Standalone partial
        // sweeps retain it as the base cap, reversed against the first wall.
        if (allStandalone && !full360) {
            for (const FaceSnapshot& snapshot : snapshots) (void)mesh.flipFaceWinding(snapshot.handle);
        } else {
            std::vector<FaceHandle> toKill;
            toKill.reserve(snapshots.size());
            for (const FaceSnapshot& snapshot : snapshots) toKill.push_back(snapshot.handle);
            std::vector<EdgeHandle> internalEdges;
            for (const auto& entry : selectedUses)
                if (entry.second == 2) internalEdges.push_back(mesh.handle(entry.first));
            if (!mesh.killFaces(toKill) || (!internalEdges.empty() && !mesh.killEdges(internalEdges))) {
                result.message = "Spin could not remove the initial face region";
                return result;
            }
        }

        for (const BoundaryEdge& edge : boundary) {
            const std::size_t layerCount = std::max(edge.owner->uv[edge.loopIndex].size(),
                edge.owner->uv[(edge.loopIndex + 1U) % edge.owner->uv.size()].size());
            const UvSet uvA = edge.owner->uv[edge.loopIndex];
            const UvSet uvB = edge.owner->uv[(edge.loopIndex + 1U) % edge.owner->uv.size()];
            for (std::uint32_t step = 0; step < options.steps; ++step) {
                BMVert* a0 = rings.at(edge.from)[step];
                BMVert* b0 = rings.at(edge.to)[step];
                BMVert* a1 = rings.at(edge.from)[step + 1U];
                BMVert* b1 = rings.at(edge.to)[step + 1U];
                if (a0 == b0 && a1 == b1) {
                    // The whole boundary edge lies on the rotation axis and has no swept area.
                    continue;
                }
                if (a0 == b0 || a1 == b1) {
                    result.message = "Spin boundary edge collapsed across distinct profile vertices";
                    return result;
                }
                std::vector<BMVert*> vertices{a0, b0, b1, a1};
                const double v0 = static_cast<double>(step) / static_cast<double>(options.steps);
                const double v1 = static_cast<double>(step + 1U) / static_cast<double>(options.steps);
                UvSet ua = interpolateUvSet(uvA, uvA, 0.0, layerCount);
                UvSet ub = interpolateUvSet(uvB, uvB, 0.0, layerCount);
                UvSet ubTop = ub;
                UvSet uaTop = ua;
                for (std::size_t layer = 0; layer < layerCount; ++layer) {
                    ua[layer].y = v0;
                    ub[layer].y = v0;
                    ubTop[layer].y = v1;
                    uaTop[layer].y = v1;
                }
                std::vector<UvSet> uv{ua, ub, ubTop, uaTop};
                for (std::size_t i = 0; i < vertices.size() && vertices.size() >= 3;) {
                    const std::size_t next = (i + 1U) % vertices.size();
                    if (vertices[i] == vertices[next]) {
                        vertices.erase(vertices.begin() + static_cast<std::ptrdiff_t>(next));
                        uv.erase(uv.begin() + static_cast<std::ptrdiff_t>(next));
                        if (next == 0) i = 0;
                    } else {
                        ++i;
                    }
                }
                if (vertices.size() < 3) continue;
                const FaceHandle handle = addFace(mesh, vertices, uv);
                if (!handle) {
                    result.message = "Spin could not create a boundary sweep face";
                    return result;
                }
                result.createdFaceHandles.push_back(handle);
                ++result.createdFaces;
            }
        }

        if (!full360) {
            // End cap is the selected region rotated to the final step; the original winding is kept.
            for (const FaceSnapshot& snapshot : snapshots) {
                std::vector<BMVert*> capVertices;
                capVertices.reserve(snapshot.vertices.size());
                for (BMVert* vertex : snapshot.vertices) capVertices.push_back(rings.at(vertex)[options.steps]);
                const FaceHandle cap = addFace(mesh, capVertices, snapshot.uv);
                if (!cap) {
                    result.message = "Spin could not create the terminal cap";
                    return result;
                }
                result.createdFaceHandles.push_back(cap);
                ++result.createdFaces;
            }
            // Remove now-unused original interior edges and orphan vertices for attached islands.
            if (allAttached) {
                std::vector<VertHandle> orphanVertices;
                for (BMVert* vertex : selectedVertices)
                    if (vertex->diskEdges.empty()) orphanVertices.push_back(mesh.handle(vertex));
                if (!orphanVertices.empty() && !mesh.killVertices(orphanVertices)) {
                    result.message = "Spin could not remove orphaned source vertices";
                    return result;
                }
            }
        }

        result.closedRevolution = full360;
        if ((full360 || allStandalone) && signedVolume(mesh) < 0.0) {
            std::vector<FaceHandle> toFlip = result.createdFaceHandles;
            if (allStandalone && !full360)
                for (const FaceSnapshot& snapshot : snapshots) toFlip.push_back(snapshot.handle);
            flipFaces(mesh, toFlip);
        }
    }

    const TopologyReport after = mesh.validateTopology();
    if (!topologyHasNoNewDefects(before, after, true) || after.winding_conflicts != 0 ||
        after.non_manifold_edges != 0) {
        result.message = "Spin failed topology, winding, or manifold validation";
        return result;
    }
    if (!selection.faces.empty() && after.wire_edges != 0) {
        result.message = "Face-region spin left wire edges";
        return result;
    }
    for (FaceHandle handle : result.createdFaceHandles) {
        BMFace* face = mesh.resolve(handle);
        if (!face) {
            result.message = "Spin created a stale face handle";
            return result;
        }
        if (!(polygonArea(*face) > kFaceAreaEpsilon)) {
            result.message = "Spin generated a face below the minimum area threshold (face " +
                             std::to_string(face->id) + ", area " + std::to_string(polygonArea(*face)) + ")";
            return result;
        }
        if (!triangulates(*face)) {
            result.message = "Spin generated a face that the ear clipper cannot triangulate";
            return result;
        }
        BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next)
            for (const Uv& coord : loop->uv)
                if (!finite(coord)) {
                    result.message = "Spin generated non-finite UV coordinates";
                    return result;
                }
    }
    transaction.commit();
    result.ok = true;
    result.message = "Spin completed";
    return result;
}

}  // namespace aether::geometry::ModelingOps

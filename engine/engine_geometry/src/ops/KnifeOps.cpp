#include "aether/geometry/KnifeOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <iterator>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aether::geometry::ModelingOps {
namespace {

using Point = glm::dvec3;
using Uv = glm::dvec2;
using UvSet = std::vector<Uv>;
constexpr double kEpsilon = 1e-10;
constexpr double kAreaEpsilon = 1e-7;

struct EdgeAttributes {
    bool seam = false;
    float crease = 0.0f;
    float bevelWeight = 0.0f;
};

struct Corner {
    BMVert* vert = nullptr;
    UvSet uv;
};

struct FacePolygon {
    FaceHandle oldHandle{};
    BMFace* oldFace = nullptr;
    bool selected = false;
    std::vector<Corner> corners;
};

struct SplitNode {
    double t = 0.0;
    BMVert* vert = nullptr;
};

using SplitMap = std::unordered_map<BMEdge*, std::vector<SplitNode>>;
using AttributeMap = std::unordered_map<BMEdge*, EdgeAttributes>;

struct FaceIdLess {
    bool operator()(const BMFace* a, const BMFace* b) const noexcept {
        if (a == b) return false;
        return a->id < b->id;
    }
};

struct Chord {
    BMVert* start = nullptr;
    BMVert* end = nullptr;
    std::size_t startHitIndex = std::numeric_limits<std::size_t>::max();
    std::size_t endHitIndex = std::numeric_limits<std::size_t>::max();
    std::vector<BMVert*> interior;
    std::vector<std::size_t> interiorHitIndices;
    std::vector<UvSet> interiorUv;
};

Point toPoint(const glm::vec3& value) {
    return Point(static_cast<double>(value.x), static_cast<double>(value.y),
                 static_cast<double>(value.z));
}

bool finite(const Point& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool finite(const Uv& uv) { return std::isfinite(uv.x) && std::isfinite(uv.y); }

Point lerp(const Point& a, const Point& b, double t) {
    return a * (1.0 - t) + b * t;
}

Uv lerp(const Uv& a, const Uv& b, double t) {
    return Uv(a.x * (1.0 - t) + b.x * t, a.y * (1.0 - t) + b.y * t);
}

UvSet lerpUv(const UvSet& a, const UvSet& b, double t) {
    const std::size_t count = std::max(a.size(), b.size());
    UvSet result;
    result.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const Uv ua = i < a.size() ? a[i] : Uv(0.0, 0.0);
        const Uv ub = i < b.size() ? b[i] : Uv(0.0, 0.0);
        result.push_back(lerp(ua, ub, t));
    }
    return result;
}

Point newellNormal(const std::vector<Corner>& corners) {
    Point normal(0.0);
    if (corners.size() < 3) return normal;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Point& a = corners[i].vert->co;
        const Point& b = corners[(i + 1U) % corners.size()].vert->co;
        normal.x += (a.y - b.y) * (a.z + b.z);
        normal.y += (a.z - b.z) * (a.x + b.x);
        normal.z += (a.x - b.x) * (a.y + b.y);
    }
    const double length = glm::length(normal);
    return length > kEpsilon ? normal / length : Point(0.0);
}

Point newellNormal(const std::vector<BMVert*>& vertices) {
    Point normal(0.0);
    if (vertices.size() < 3) return normal;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Point& a = vertices[i]->co;
        const Point& b = vertices[(i + 1U) % vertices.size()]->co;
        normal.x += (a.y - b.y) * (a.z + b.z);
        normal.y += (a.z - b.z) * (a.x + b.x);
        normal.z += (a.x - b.x) * (a.y + b.y);
    }
    const double length = glm::length(normal);
    return length > kEpsilon ? normal / length : Point(0.0);
}

double polygonArea(const std::vector<Corner>& corners) {
    Point sum(0.0);
    if (corners.size() < 3) return 0.0;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Point& a = corners[i].vert->co;
        const Point& b = corners[(i + 1U) % corners.size()].vert->co;
        sum.x += (a.y - b.y) * (a.z + b.z);
        sum.y += (a.z - b.z) * (a.x + b.x);
        sum.z += (a.x - b.x) * (a.y + b.y);
    }
    return 0.5 * glm::length(sum);
}

bool pointOnSegment(const Point& p, const Point& a, const Point& b, double epsilon,
                    double* parameter = nullptr) {
    const Point ab = b - a;
    const double lengthSquared = glm::dot(ab, ab);
    if (lengthSquared <= kEpsilon) return glm::length(p - a) <= epsilon;
    const double t = std::clamp(glm::dot(p - a, ab) / lengthSquared, 0.0, 1.0);
    if (parameter) *parameter = t;
    return glm::length(p - (a + ab * t)) <= epsilon;
}

void projectionBasis(const Point& normal, Point& u, Point& v) {
    const Point n = glm::length(normal) > kEpsilon ? glm::normalize(normal) : Point(0.0, 0.0, 1.0);
    const Point helper = std::abs(n.z) < 0.8 ? Point(0.0, 0.0, 1.0) : Point(0.0, 1.0, 0.0);
    u = glm::normalize(glm::cross(helper, n));
    v = glm::normalize(glm::cross(n, u));
}

Point faceNormal(const BMFace& face) {
    std::vector<Corner> corners;
    if (!face.loop || face.degree < 3) return Point(0.0);
    BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next)
        corners.push_back({loop->vert, loop->uv});
    return newellNormal(corners);
}

bool pointInPolygon3D(const Point& point, const std::vector<Corner>& polygon,
                      const Point& normal, double epsilon = 1e-8) {
    if (polygon.size() < 3) return false;
    Point u(0.0), v(0.0);
    projectionBasis(normal, u, v);
    const Point origin = polygon.front().vert->co;
    const auto project = [&](const Point& p) {
        const Point delta = p - origin;
        return Uv(glm::dot(delta, u), glm::dot(delta, v));
    };
    const Uv p = project(point);
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1U; i < polygon.size(); j = i++) {
        const Uv a = project(polygon[i].vert->co);
        const Uv b = project(polygon[j].vert->co);
        const double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        const double dot = (p.x - a.x) * (p.x - b.x) + (p.y - a.y) * (p.y - b.y);
        if (std::abs(cross) <= epsilon && dot <= epsilon) return true;
        const bool crosses = ((a.y > p.y) != (b.y > p.y)) &&
                             (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x);
        if (crosses) inside = !inside;
    }
    return inside;
}

bool snapshotFace(BMesh& mesh, BMFace* face, FacePolygon& output) {
    if (!face || !face->loop || face->degree < 3) return false;
    output.oldFace = face;
    output.oldHandle = mesh.handle(face);
    output.selected = face->selected;
    output.corners.clear();
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) {
        if (!loop || !loop->vert || !loop->edge || !finite(loop->vert->co)) return false;
        output.corners.push_back({loop->vert, loop->uv});
    }
    return true;
}

bool containsVertex(const BMFace& face, const BMVert* vertex) {
    if (!face.loop || !vertex) return false;
    BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next)
        if (loop->vert == vertex) return true;
    return false;
}

bool containsEdge(const BMFace& face, const BMEdge* edge) {
    if (!face.loop || !edge) return false;
    BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next)
        if (loop->edge == edge) return true;
    return false;
}

std::vector<BMFace*> facesOfEdge(BMEdge* edge) {
    std::vector<BMFace*> result;
    if (!edge || !edge->radial) return result;
    BMLoop* loop = edge->radial;
    for (std::uint32_t i = 0; i < edge->radialCount; ++i, loop = loop->radialNext)
        if (loop && loop->face) result.push_back(loop->face);
    return result;
}

std::vector<BMFace*> facesOfVertex(BMVert* vertex) {
    std::vector<BMFace*> result;
    if (!vertex) return result;
    std::unordered_set<BMFace*> seen;
    for (BMEdge* edge : vertex->diskEdges)
        for (BMFace* face : facesOfEdge(edge))
            if (seen.insert(face).second) result.push_back(face);
    return result;
}

AttributeMap collectAttributes(const std::vector<FacePolygon>& faces) {
    AttributeMap attributes;
    for (const FacePolygon& face : faces) {
        if (!face.oldFace || !face.oldFace->loop) continue;
        BMLoop* loop = face.oldFace->loop;
        for (std::uint32_t i = 0; i < face.oldFace->degree; ++i, loop = loop->next)
            attributes.emplace(loop->edge,
                               EdgeAttributes{loop->edge->seam, loop->edge->crease,
                                              loop->edge->bevelWeight});
    }
    return attributes;
}

std::vector<FacePolygon> expandPolygons(const std::vector<FacePolygon>& input,
                                       const SplitMap& splits) {
    std::vector<FacePolygon> output;
    output.reserve(input.size());
    for (const FacePolygon& source : input) {
        FacePolygon expanded;
        expanded.oldHandle = source.oldHandle;
        expanded.oldFace = source.oldFace;
        expanded.selected = source.selected;
        const std::size_t count = source.corners.size();
        for (std::size_t i = 0; i < count; ++i) {
            const Corner& current = source.corners[i];
            const Corner& next = source.corners[(i + 1U) % count];
            expanded.corners.push_back(current);
            BMEdge* edge = nullptr;
            for (BMEdge* candidate : current.vert->diskEdges) {
                if ((candidate->v0 == current.vert && candidate->v1 == next.vert) ||
                    (candidate->v1 == current.vert && candidate->v0 == next.vert)) {
                    edge = candidate;
                    break;
                }
            }
            if (!edge) continue;
            const auto it = splits.find(edge);
            if (it == splits.end()) continue;
            const bool forward = edge->v0 == current.vert;
            if (forward) {
                for (const SplitNode& node : it->second)
                    expanded.corners.push_back({node.vert, lerpUv(current.uv, next.uv, node.t)});
            } else {
                for (auto node = it->second.rbegin(); node != it->second.rend(); ++node)
                    expanded.corners.push_back({node->vert, lerpUv(current.uv, next.uv, 1.0 - node->t)});
            }
        }
        output.push_back(std::move(expanded));
    }
    return output;
}

void restoreSplitAttributes(BMesh& mesh, const SplitMap& splits,
                            const AttributeMap& attributes) {
    for (const auto& entry : splits) {
        BMEdge* original = entry.first;
        const auto attribute = attributes.find(original);
        if (attribute == attributes.end()) continue;
        std::vector<BMVert*> chain{original->v0};
        for (const SplitNode& split : entry.second) chain.push_back(split.vert);
        chain.push_back(original->v1);
        for (std::size_t i = 0; i + 1U < chain.size(); ++i) {
            const EdgeHandle handle = mesh.findEdge(mesh.handle(chain[i]), mesh.handle(chain[i + 1U]));
            BMEdge* edge = mesh.resolve(handle);
            if (!edge) continue;
            edge->seam = attribute->second.seam;
            edge->crease = attribute->second.crease;
            edge->bevelWeight = attribute->second.bevelWeight;
        }
    }
}

bool addFaceWithUv(BMesh& mesh, const FacePolygon& polygon, FaceHandle& handle) {
    if (polygon.corners.size() < 3 || polygonArea(polygon.corners) <= kAreaEpsilon) return false;
    std::vector<VertHandle> vertices;
    vertices.reserve(polygon.corners.size());
    for (const Corner& corner : polygon.corners) {
        if (!corner.vert) return false;
        vertices.push_back(mesh.handle(corner.vert));
    }
    handle = mesh.createFace(vertices);
    BMFace* face = mesh.resolve(handle);
    if (!face) return false;
    face->selected = polygon.selected;
    BMLoop* loop = face->loop;
    for (std::size_t i = 0; i < polygon.corners.size(); ++i, loop = loop->next) {
        loop->uv = polygon.corners[i].uv;
        for (const Uv& uv : loop->uv)
            if (!finite(uv)) return false;
    }
    std::vector<std::array<BMVert*, 3>> triangles;
    return triangulateFaceEarClip(*face, triangles) &&
           triangles.size() == static_cast<std::size_t>(face->degree - 2U);
}

bool splitPolygonByChord(std::vector<Corner>& polygon, const Chord& chord,
                         std::vector<std::vector<Corner>>& output) {
    const auto startIt = std::find_if(polygon.begin(), polygon.end(),
                                      [&chord](const Corner& corner) { return corner.vert == chord.start; });
    const auto endIt = std::find_if(polygon.begin(), polygon.end(),
                                    [&chord](const Corner& corner) { return corner.vert == chord.end; });
    if (startIt == polygon.end() || endIt == polygon.end() || chord.start == chord.end) return false;
    const std::size_t start = static_cast<std::size_t>(std::distance(polygon.begin(), startIt));
    const std::size_t end = static_cast<std::size_t>(std::distance(polygon.begin(), endIt));
    const std::size_t count = polygon.size();
    if (((start + 1U) % count == end || (end + 1U) % count == start) &&
        chord.interior.empty()) {
        output.push_back(polygon);
        return true;
    }

    std::vector<Corner> chain;
    chain.reserve(chord.interior.size() + 2U);
    chain.push_back(polygon[start]);
    for (std::size_t i = 0; i < chord.interior.size(); ++i) {
        if (!chord.interior[i] || i >= chord.interiorUv.size()) return false;
        chain.push_back({chord.interior[i], chord.interiorUv[i]});
    }
    chain.push_back(polygon[end]);

    std::vector<Corner> first;
    for (std::size_t i = start;; i = (i + 1U) % count) {
        first.push_back(polygon[i]);
        if (i == end) break;
        if (first.size() > count) return false;
    }
    for (std::size_t i = chain.size() - 1U; i > 1U; --i) first.push_back(chain[i - 1U]);

    std::vector<Corner> second;
    for (std::size_t i = end;; i = (i + 1U) % count) {
        second.push_back(polygon[i]);
        if (i == start) break;
        if (second.size() > count) return false;
    }
    for (std::size_t i = 1; i + 1U < chain.size(); ++i) second.push_back(chain[i]);

    if (first.size() < 3 || second.size() < 3 || polygonArea(first) <= kAreaEpsilon ||
        polygonArea(second) <= kAreaEpsilon) return false;
    output.push_back(std::move(first));
    output.push_back(std::move(second));
    return true;
}

bool pointAlongPolylineInside(const std::vector<Point>& points,
                              const std::vector<Corner>& polygon, const Point& normal) {
    for (std::size_t i = 0; i + 1U < points.size(); ++i) {
        const Point midpoint = (points[i] + points[i + 1U]) * 0.5;
        if (!pointInPolygon3D(midpoint, polygon, normal, 1e-8)) return false;
    }
    return true;
}

bool cleanupOrphanEdgesAndVertices(BMesh& mesh, const std::vector<BMEdge*>& candidates) {
    std::vector<EdgeHandle> deadEdges;
    std::unordered_set<BMEdge*> seenEdges;
    std::unordered_set<BMVert*> touchedVertices;
    for (BMEdge* edge : candidates) {
        if (!edge || !seenEdges.insert(edge).second) continue;
        touchedVertices.insert(edge->v0);
        touchedVertices.insert(edge->v1);
        if (edge->radialCount == 0U) deadEdges.push_back(mesh.handle(edge));
    }
    if (!deadEdges.empty()) (void)mesh.killEdges(deadEdges);
    std::vector<VertHandle> deadVertices;
    for (BMVert* vertex : touchedVertices)
        if (vertex && vertex->diskEdges.empty()) deadVertices.push_back(mesh.handle(vertex));
    if (!deadVertices.empty()) (void)mesh.killVertices(deadVertices);
    return true;
}

std::vector<BMEdge*> collectOldEdges(const std::vector<FacePolygon>& faces) {
    std::vector<BMEdge*> edges;
    std::unordered_set<BMEdge*> seen;
    for (const FacePolygon& face : faces) {
        if (!face.oldFace || !face.oldFace->loop) continue;
        BMLoop* loop = face.oldFace->loop;
        for (std::uint32_t i = 0; i < face.oldFace->degree; ++i, loop = loop->next)
            if (seen.insert(loop->edge).second) edges.push_back(loop->edge);
    }
    return edges;
}

bool replaceFaces(BMesh& mesh, const std::vector<FacePolygon>& originals,
                  const std::vector<FacePolygon>& fragments,
                  const SplitMap& splits, const AttributeMap& attributes,
                  std::vector<FaceHandle>& created, std::string& error) {
    std::vector<FaceHandle> remove;
    remove.reserve(originals.size());
    const std::vector<BMEdge*> oldEdges = collectOldEdges(originals);
    for (const FacePolygon& face : originals) remove.push_back(face.oldHandle);
    if (!remove.empty() && !mesh.killFaces(remove)) {
        error = "Failed to batch-remove source faces";
        return false;
    }
    created.clear();
    created.reserve(fragments.size());
    for (const FacePolygon& polygon : fragments) {
        const FaceHandle handle = [&]() {
            FaceHandle value = FaceHandle::invalid();
            if (!addFaceWithUv(mesh, polygon, value)) return FaceHandle::invalid();
            return value;
        }();
        if (!handle) {
            error = "A generated face is degenerate or failed triangulation";
            return false;
        }
        created.push_back(handle);
    }
    restoreSplitAttributes(mesh, splits, attributes);
    cleanupOrphanEdgesAndVertices(mesh, oldEdges);
    return true;
}

UvSet uvAtFace(const BMFace& face, const Point& point) {
    std::vector<std::array<BMVert*, 3>> triangles;
    if (!triangulateFaceEarClip(face, triangles)) return {};
    std::unordered_map<BMVert*, UvSet> vertexUvs;
    std::unordered_map<BMVert*, std::vector<float>> vertexWeights;
    BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
        vertexUvs.emplace(loop->vert, loop->uv);
        vertexWeights.emplace(loop->vert, loop->vert->weights);
    }
    double bestDistance = std::numeric_limits<double>::infinity();
    UvSet bestUv;
    for (const auto& triangle : triangles) {
        const Point a = triangle[0]->co;
        const Point b = triangle[1]->co;
        const Point c = triangle[2]->co;
        const Point v0 = b - a;
        const Point v1 = c - a;
        const Point v2 = point - a;
        const double d00 = glm::dot(v0, v0);
        const double d01 = glm::dot(v0, v1);
        const double d11 = glm::dot(v1, v1);
        const double d20 = glm::dot(v2, v0);
        const double d21 = glm::dot(v2, v1);
        const double denominator = d00 * d11 - d01 * d01;
        if (std::abs(denominator) <= kEpsilon) continue;
        double wb = (d11 * d20 - d01 * d21) / denominator;
        double wc = (d00 * d21 - d01 * d20) / denominator;
        double wa = 1.0 - wb - wc;
        wa = std::max(0.0, wa);
        wb = std::max(0.0, wb);
        wc = std::max(0.0, wc);
        const double sum = wa + wb + wc;
        if (sum <= kEpsilon) continue;
        wa /= sum;
        wb /= sum;
        wc /= sum;
        const Point projected = a * wa + b * wb + c * wc;
        const double distance = glm::length(projected - point);
        if (distance >= bestDistance) continue;
        bestDistance = distance;
        const UvSet& ua = vertexUvs[triangle[0]];
        const UvSet& ub = vertexUvs[triangle[1]];
        const UvSet& uc = vertexUvs[triangle[2]];
        const std::size_t layers = std::max({ua.size(), ub.size(), uc.size()});
        bestUv.clear();
        bestUv.reserve(layers);
        for (std::size_t layer = 0; layer < layers; ++layer) {
            const Uv x = layer < ua.size() ? ua[layer] : Uv(0.0, 0.0);
            const Uv y = layer < ub.size() ? ub[layer] : Uv(0.0, 0.0);
            const Uv z = layer < uc.size() ? uc[layer] : Uv(0.0, 0.0);
            bestUv.push_back(x * wa + y * wb + z * wc);
        }
    }
    return bestUv;
}

std::vector<float> weightsAtFace(const BMFace& face, const Point& point) {
    std::vector<std::array<BMVert*, 3>> triangles;
    if (!triangulateFaceEarClip(face, triangles)) return {};
    double bestDistance = std::numeric_limits<double>::infinity();
    std::vector<float> result;
    for (const auto& triangle : triangles) {
        const Point a = triangle[0]->co;
        const Point v0 = triangle[1]->co - a;
        const Point v1 = triangle[2]->co - a;
        const Point v2 = point - a;
        const double d00 = glm::dot(v0, v0);
        const double d01 = glm::dot(v0, v1);
        const double d11 = glm::dot(v1, v1);
        const double d20 = glm::dot(v2, v0);
        const double d21 = glm::dot(v2, v1);
        const double denominator = d00 * d11 - d01 * d01;
        if (std::abs(denominator) <= kEpsilon) continue;
        double w1 = (d11 * d20 - d01 * d21) / denominator;
        double w2 = (d00 * d21 - d01 * d20) / denominator;
        double w0 = 1.0 - w1 - w2;
        w0 = std::max(0.0, w0);
        w1 = std::max(0.0, w1);
        w2 = std::max(0.0, w2);
        const double sum = w0 + w1 + w2;
        if (sum <= kEpsilon) continue;
        w0 /= sum;
        w1 /= sum;
        w2 /= sum;
        const Point projected = a * w0 + triangle[1]->co * w1 + triangle[2]->co * w2;
        const double distance = glm::length(projected - point);
        if (distance >= bestDistance) continue;
        bestDistance = distance;
        const std::size_t count = std::max({triangle[0]->weights.size(),
                                            triangle[1]->weights.size(),
                                            triangle[2]->weights.size()});
        result.assign(count, 0.0f);
        for (std::size_t i = 0; i < count; ++i) {
            const double aWeight = i < triangle[0]->weights.size() ? triangle[0]->weights[i] : 0.0;
            const double bWeight = i < triangle[1]->weights.size() ? triangle[1]->weights[i] : 0.0;
            const double cWeight = i < triangle[2]->weights.size() ? triangle[2]->weights[i] : 0.0;
            result[i] = static_cast<float>(aWeight * w0 + bWeight * w1 + cWeight * w2);
        }
    }
    return result;
}

struct ResolvedHit {
    KnifeHitKind kind = KnifeHitKind::Face;
    BMVert* vertex = nullptr;
    BMEdge* edge = nullptr;
    BMFace* face = nullptr;
    double edgeT = 0.0;
    Point position{0.0};
};

bool projectFaceHit(BMFace& face, Point& position, double& planeDistance,
                    double& faceScale) {
    const Point normal = faceNormal(face);
    if (glm::length(normal) <= kEpsilon) return false;
    const Point origin = face.loop->vert->co;
    planeDistance = glm::dot(position - origin, normal);
    Point minPoint = origin;
    Point maxPoint = origin;
    BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
        for (int axis = 0; axis < 3; ++axis) {
            minPoint[axis] = std::min(minPoint[axis], loop->vert->co[axis]);
            maxPoint[axis] = std::max(maxPoint[axis], loop->vert->co[axis]);
        }
    }
    faceScale = glm::length(maxPoint - minPoint);
    position = position - normal * planeDistance;
    return finite(position);
}

bool resolveKnifeHit(BMesh& mesh, const KnifeHit& source, double snapEpsilon,
                     ResolvedHit& output, std::string& error) {
    output.kind = source.kind;
    if (source.kind == KnifeHitKind::Vertex) {
        output.vertex = mesh.resolve(source.vert);
        if (!output.vertex) {
            error = "Knife path contains a stale vertex handle";
            return false;
        }
        output.position = output.vertex->co;
        return true;
    }
    if (source.kind == KnifeHitKind::Edge) {
        output.edge = mesh.resolve(source.edge);
        if (!output.edge) {
            error = "Knife path contains a stale edge handle";
            return false;
        }
        if (!std::isfinite(source.edgeParam)) {
            error = "Knife edge parameter must be finite";
            return false;
        }
        output.edgeT = std::clamp(static_cast<double>(source.edgeParam), 0.0, 1.0);
        output.position = lerp(output.edge->v0->co, output.edge->v1->co, output.edgeT);
        if (glm::length(output.position - output.edge->v0->co) <= snapEpsilon) {
            output.kind = KnifeHitKind::Vertex;
            output.vertex = output.edge->v0;
            output.position = output.vertex->co;
            output.edge = nullptr;
        } else if (glm::length(output.position - output.edge->v1->co) <= snapEpsilon) {
            output.kind = KnifeHitKind::Vertex;
            output.vertex = output.edge->v1;
            output.position = output.vertex->co;
            output.edge = nullptr;
        }
        return true;
    }

    output.face = mesh.resolve(source.face);
    if (!output.face) {
        error = "Knife path contains a stale face handle";
        return false;
    }
    output.position = toPoint(source.position);
    double distance = 0.0;
    double scale = 0.0;
    if (!projectFaceHit(*output.face, output.position, distance, scale)) {
        error = "Knife face hit cannot be projected onto a valid face plane";
        return false;
    }
    if (std::abs(distance) > std::max(1e-4, scale * 0.05)) {
        error = "Knife face hit is too far from its face plane";
        return false;
    }
    const Point normal = faceNormal(*output.face);
    if (!pointInPolygon3D(output.position, [&]() {
            std::vector<Corner> corners;
            BMLoop* loop = output.face->loop;
            for (std::uint32_t i = 0; i < output.face->degree; ++i, loop = loop->next)
                corners.push_back({loop->vert, loop->uv});
            return corners;
        }(), normal, std::max(1e-9, snapEpsilon))) {
        error = "Knife face hit lies outside the target polygon";
        return false;
    }

    BMLoop* loop = output.face->loop;
    for (std::uint32_t i = 0; i < output.face->degree; ++i, loop = loop->next) {
        const Point a = loop->vert->co;
        const Point b = loop->next->vert->co;
        double t = 0.0;
        if (!pointOnSegment(output.position, a, b, snapEpsilon, &t)) continue;
        BMEdge* edge = loop->edge;
        const Point closest = lerp(a, b, t);
        if (glm::length(output.position - a) <= snapEpsilon) {
            output.kind = KnifeHitKind::Vertex;
            output.vertex = loop->vert;
            output.position = loop->vert->co;
            return true;
        }
        if (glm::length(output.position - b) <= snapEpsilon) {
            output.kind = KnifeHitKind::Vertex;
            output.vertex = loop->next->vert;
            output.position = loop->next->vert->co;
            return true;
        }
        output.kind = KnifeHitKind::Edge;
        output.edge = edge;
        output.edgeT = edge->v0 == loop->vert ? t : 1.0 - t;
        output.position = closest;
        return true;
    }
    return true;
}

bool sameLocation(const ResolvedHit& a, const ResolvedHit& b, double epsilon) {
    if (a.vertex && b.vertex && a.vertex == b.vertex) return true;
    return glm::length(a.position - b.position) <= epsilon;
}

bool hitContainsFace(const ResolvedHit& hit, BMFace* face) {
    if (hit.kind == KnifeHitKind::Face) return hit.face == face;
    if (hit.kind == KnifeHitKind::Vertex) return containsVertex(*face, hit.vertex);
    return containsEdge(*face, hit.edge);
}

bool commonFaceForHits(BMesh& mesh, const ResolvedHit& a, const ResolvedHit& b,
                       BMFace*& common, bool& followsExistingEdge) {
    common = nullptr;
    followsExistingEdge = false;
    if (a.edge && b.edge && a.edge == b.edge) {
        followsExistingEdge = true;
        return true;
    }
    if (a.edge && b.vertex && (a.edge->v0 == b.vertex || a.edge->v1 == b.vertex)) {
        followsExistingEdge = true;
        return true;
    }
    if (b.edge && a.vertex && (b.edge->v0 == a.vertex || b.edge->v1 == a.vertex)) {
        followsExistingEdge = true;
        return true;
    }
    if (a.vertex && b.vertex && mesh.findEdge(mesh.handle(a.vertex), mesh.handle(b.vertex))) {
        followsExistingEdge = true;
        return true;
    }
    std::vector<BMFace*> candidates;
    if (a.kind == KnifeHitKind::Face) candidates.push_back(a.face);
    else if (a.kind == KnifeHitKind::Edge) candidates = facesOfEdge(a.edge);
    else candidates = facesOfVertex(a.vertex);
    std::vector<BMFace*> shared;
    for (BMFace* face : candidates)
        if (hitContainsFace(b, face)) shared.push_back(face);
    if (shared.size() == 1U) {
        common = shared.front();
        return true;
    }
    if (shared.size() >= 2U) {
        BMEdge* edgeA = a.edge;
        BMEdge* edgeB = b.edge;
        if (!edgeA && a.vertex && b.vertex) {
            edgeA = mesh.resolve(mesh.findEdge(mesh.handle(a.vertex), mesh.handle(b.vertex)));
        } else if (!edgeA && a.vertex && b.edge) {
            if (b.edge->v0 == a.vertex || b.edge->v1 == a.vertex) edgeA = b.edge;
        } else if (!edgeA && b.vertex && a.edge) {
            if (a.edge->v0 == b.vertex || a.edge->v1 == b.vertex) edgeA = a.edge;
        }
        if (edgeA && (!edgeB || edgeA == edgeB)) {
            followsExistingEdge = true;
            return true;
        }
    }
    return false;
}

std::vector<Corner> cornersForFace(BMFace& face) {
    std::vector<Corner> corners;
    BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next)
        corners.push_back({loop->vert, loop->uv});
    return corners;
}

bool faceHasVertex(const std::vector<Corner>& corners, BMVert* vertex) {
    return std::any_of(corners.begin(), corners.end(),
                       [vertex](const Corner& corner) { return corner.vert == vertex; });
}

bool validateGeneratedFaces(BMesh& mesh, const std::vector<FaceHandle>& handles,
                            const TopologyReport& before, std::string& error) {
    const TopologyReport after = mesh.validateTopology();
    if (!after.is_valid || after.broken_radial_cycles > before.broken_radial_cycles ||
        after.broken_disk_cycles > before.broken_disk_cycles ||
        after.degenerate_edges > before.degenerate_edges ||
        after.degenerate_faces > before.degenerate_faces ||
        after.winding_conflicts > before.winding_conflicts ||
        after.non_manifold_edges > before.non_manifold_edges ||
        after.wire_edges > before.wire_edges) {
        error = "Topology validation detected a new mesh defect";
        return false;
    }
    for (FaceHandle handle : handles) {
        BMFace* face = mesh.resolve(handle);
        if (!face || face->degree < 3 || polygonArea(cornersForFace(*face)) <= kAreaEpsilon) {
            error = "A generated face has zero or near-zero area";
            return false;
        }
        std::vector<std::array<BMVert*, 3>> triangles;
        if (!triangulateFaceEarClip(*face, triangles) ||
            triangles.size() != static_cast<std::size_t>(face->degree - 2U)) {
            error = "A generated face did not triangulate completely";
            return false;
        }
        BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next)
            for (const Uv& uv : loop->uv)
                if (!finite(uv)) {
                    error = "A generated face contains a non-finite UV coordinate";
                    return false;
                }
    }
    return true;
}

std::vector<Corner> makeCapCorners(const std::vector<BMVert*>& vertices,
                                   const Point& origin, const Point& u, const Point& v) {
    std::vector<Corner> corners;
    corners.reserve(vertices.size());
    for (BMVert* vertex : vertices) {
        const Point delta = vertex->co - origin;
        corners.push_back({vertex, {Uv(glm::dot(delta, u), glm::dot(delta, v))}});
    }
    return corners;
}

bool pointInLoopPlane(const Point& point, const std::vector<BMVert*>& loop,
                      const Point& origin, const Point& u, const Point& v) {
    if (loop.size() < 3) return false;
    const Uv p(glm::dot(point - origin, u), glm::dot(point - origin, v));
    bool inside = false;
    for (std::size_t i = 0, j = loop.size() - 1U; i < loop.size(); j = i++) {
        const Point da = loop[i]->co - origin;
        const Point db = loop[j]->co - origin;
        const Uv a(glm::dot(da, u), glm::dot(da, v));
        const Uv b(glm::dot(db, u), glm::dot(db, v));
        const bool crosses = ((a.y > p.y) != (b.y > p.y)) &&
                             (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x);
        if (crosses) inside = !inside;
    }
    return inside;
}

}  // namespace

KnifeResult knifeCutPath(BMesh& mesh, const std::vector<KnifeHit>& path,
                         const KnifePathOptions& options) {
    KnifeResult result;
    BMeshTransaction transaction(mesh);
    const std::size_t minimum = options.closedPath ? 3U : 2U;
    if (path.size() < minimum) {
        result.message = options.closedPath ? "A closed knife path requires at least three points"
                                            : "An open knife path requires at least two points";
        return result;
    }
    if (!std::isfinite(options.snapEpsilon) || options.snapEpsilon < 0.0f) {
        result.message = "snapEpsilon must be finite and non-negative";
        return result;
    }

    const TopologyReport before = mesh.validateTopology();
    std::string error;
    std::vector<ResolvedHit> hits;
    hits.reserve(path.size());
    for (const KnifeHit& source : path) {
        ResolvedHit hit;
        if (!resolveKnifeHit(mesh, source, options.snapEpsilon, hit, error)) {
            result.message = error;
            return result;
        }
        if (!hits.empty() && sameLocation(hits.back(), hit, options.snapEpsilon)) continue;
        hits.push_back(hit);
    }
    if (options.closedPath && hits.size() > 1U && sameLocation(hits.front(), hits.back(), options.snapEpsilon))
        hits.pop_back();
    if (hits.size() < minimum) {
        result.message = "Snapping collapsed the knife path below its minimum point count";
        return result;
    }

    const std::size_t segmentCount = options.closedPath ? hits.size() : hits.size() - 1U;
    struct SegmentTarget { BMFace* face = nullptr; bool noOp = false; std::size_t index = 0; };
    std::vector<SegmentTarget> targets(segmentCount);
    for (std::size_t i = 0; i < segmentCount; ++i) {
        BMFace* face = nullptr;
        bool followsEdge = false;
        if (!commonFaceForHits(mesh, hits[i], hits[(i + 1U) % hits.size()], face, followsEdge)) {
            result.message = "Knife path is disconnected at segment " + std::to_string(i);
            return result;
        }
        targets[i] = {face, followsEdge, i};
    }

    // Build continuous runs within each face. The endpoints of each run must lie on
    // the face boundary; intermediate Face hits become a polyline chord interior.
    std::map<BMFace*, std::vector<Chord>, FaceIdLess> faceChords;
    std::vector<std::size_t> order(segmentCount);
    std::iota(order.begin(), order.end(), 0U);
    if (options.closedPath && segmentCount > 1U) {
        std::size_t start = 0;
        while (start < segmentCount && !targets[start].noOp &&
               targets[start].face == targets[(start + segmentCount - 1U) % segmentCount].face)
            ++start;
        if (start == segmentCount) start = 0;
        std::rotate(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(start), order.end());
    }

    std::size_t cursor = 0;
    while (cursor < order.size()) {
        const std::size_t segmentIndex = order[cursor];
        const SegmentTarget& target = targets[segmentIndex];
        if (target.noOp || !target.face) {
            ++cursor;
            continue;
        }
        std::vector<std::size_t> run{segmentIndex};
        std::size_t nextCursor = cursor + 1U;
        while (nextCursor < order.size()) {
            const std::size_t previousIndex = order[nextCursor - 1U];
            const std::size_t nextIndex = order[nextCursor];
            if (targets[nextIndex].noOp || targets[nextIndex].face != target.face ||
                (previousIndex + 1U) % segmentCount != nextIndex) break;
            run.push_back(nextIndex);
            ++nextCursor;
        }
        const std::size_t firstIndex = run.front();
        const std::size_t lastIndex = run.back();
        const ResolvedHit& startHit = hits[firstIndex];
        const ResolvedHit& endHit = hits[(lastIndex + 1U) % hits.size()];
        auto isBoundaryHit = [targetFace = target.face](const ResolvedHit& hit) {
            if (hit.kind == KnifeHitKind::Vertex) return containsVertex(*targetFace, hit.vertex);
            if (hit.kind == KnifeHitKind::Edge) return containsEdge(*targetFace, hit.edge);
            return false;
        };
        if (!isBoundaryHit(startHit) || !isBoundaryHit(endHit)) {
            result.message = "Knife chord on face " + std::to_string(target.face->id) +
                             " must begin and end on its boundary";
            return result;
        }
        Chord chord;
        chord.startHitIndex = firstIndex;
        chord.endHitIndex = (lastIndex + 1U) % hits.size();
        // Edge hits are materialized after the unique split vertices are created.
        for (std::size_t k = 1; k < run.size(); ++k) {
            const ResolvedHit& interiorHit = hits[run[k]];
            if (interiorHit.kind != KnifeHitKind::Face) {
                result.message = "A continuous same-face knife run can only bend through Face hits";
                return result;
            }
        }
        // Store the source path indexes temporarily through the per-face staging table.
        // The actual endpoint/interior pointers are filled after edge and interior vertex creation.
        for (std::size_t k = 1; k < run.size(); ++k)
            chord.interiorHitIndices.push_back(run[k]);
        faceChords[target.face].push_back(std::move(chord));
        cursor = nextCursor;
    }

    // Determine all split points by canonical edge parameter and reject non-manifold edges.
    SplitMap splits;
    for (const ResolvedHit& hit : hits) {
        if (hit.kind != KnifeHitKind::Edge || !hit.edge) continue;
        if (hit.edge->radialCount == 0U || hit.edge->radialCount > 2U) {
            result.message = "Knife cannot split a wire or non-manifold edge";
            return result;
        }
        splits[hit.edge].push_back({hit.edgeT, nullptr});
    }
    for (auto& entry : splits) {
        std::sort(entry.second.begin(), entry.second.end(),
                  [](const SplitNode& a, const SplitNode& b) { return a.t < b.t; });
        const double edgeLength = glm::length(entry.first->v1->co - entry.first->v0->co);
        entry.second.erase(std::unique(entry.second.begin(), entry.second.end(),
            [&options, edgeLength](const SplitNode& a, const SplitNode& b) {
                return std::abs(a.t - b.t) * edgeLength <= static_cast<double>(options.snapEpsilon);
            }), entry.second.end());
    }

    std::unordered_set<BMFace*> facesToReplace;
    for (const auto& entry : splits) {
        for (BMFace* face : facesOfEdge(entry.first)) facesToReplace.insert(face);
        if (!options.splitUncutNeighbors) {
            for (BMFace* face : facesOfEdge(entry.first))
                if (!faceChords.contains(face)) {
                    result.message = "Edge split would require splicing an uncut neighboring face";
                    return result;
                }
        }
    }
    for (const auto& entry : faceChords) facesToReplace.insert(entry.first);

    std::vector<BMFace*> orderedFaces(facesToReplace.begin(), facesToReplace.end());
    std::sort(orderedFaces.begin(), orderedFaces.end(),
              [](const BMFace* a, const BMFace* b) { return a->id < b->id; });
    std::vector<FacePolygon> originals;
    originals.reserve(orderedFaces.size());
    for (BMFace* face : orderedFaces) {
        FacePolygon snapshot;
        if (!snapshotFace(mesh, face, snapshot)) {
            result.message = "Could not snapshot a face touched by the knife path";
            return result;
        }
        originals.push_back(std::move(snapshot));
    }
    const AttributeMap attributes = collectAttributes(originals);

    // Materialize edge split vertices once, then resolve path endpoint references.
    std::unordered_map<BMEdge*, std::vector<BMVert*>> splitVertices;
    std::vector<BMEdge*> orderedSplitEdges;
    orderedSplitEdges.reserve(splits.size());
    for (const auto& entry : splits) orderedSplitEdges.push_back(entry.first);
    std::sort(orderedSplitEdges.begin(), orderedSplitEdges.end(),
              [](const BMEdge* a, const BMEdge* b) { return a->id < b->id; });
    for (BMEdge* edge : orderedSplitEdges) {
        auto& splitNodes = splits.at(edge);
        for (SplitNode& node : splitNodes) {
            BMVert* vertex = mesh.addVertex(lerp(edge->v0->co, edge->v1->co, node.t));
            const std::size_t count = std::max(edge->v0->weights.size(), edge->v1->weights.size());
            vertex->weights.resize(count, 0.0f);
            for (std::size_t i = 0; i < count; ++i) {
                const double a = i < edge->v0->weights.size() ? edge->v0->weights[i] : 0.0;
                const double b = i < edge->v1->weights.size() ? edge->v1->weights[i] : 0.0;
                vertex->weights[i] = static_cast<float>(a * (1.0 - node.t) + b * node.t);
            }
            node.vert = vertex;
            splitVertices[edge].push_back(vertex);
            result.cutVertices.push_back(mesh.handle(vertex));
            ++result.createdVertices;
        }
    }
    result.splitEdges = static_cast<std::uint32_t>(splits.size());

    auto materializeHit = [&](const ResolvedHit& hit) -> BMVert* {
        if (hit.kind == KnifeHitKind::Vertex) return hit.vertex;
        if (hit.kind == KnifeHitKind::Edge) {
            const auto it = splitVertices.find(hit.edge);
            if (it == splitVertices.end()) return nullptr;
            const auto& nodes = splits.at(hit.edge);
            const double edgeLength = glm::length(hit.edge->v1->co - hit.edge->v0->co);
            for (std::size_t i = 0; i < nodes.size(); ++i)
                if (std::abs(nodes[i].t - hit.edgeT) * edgeLength <=
                    std::max(1e-10, static_cast<double>(options.snapEpsilon)))
                    return it->second[i];
            return nullptr;
        }
        return nullptr;
    };

    std::unordered_map<std::uintptr_t, BMVert*> interiorVertices;
    std::unordered_map<std::uintptr_t, UvSet> interiorUvsByFace;
    for (const auto& entry : faceChords) {
        BMFace* face = entry.first;
        for (const Chord& chord : entry.second) {
            for (std::size_t pathIndex : chord.interiorHitIndices) {
                if (pathIndex >= hits.size()) continue;
                const std::uintptr_t key = static_cast<std::uintptr_t>(pathIndex + 1U);
                if (!interiorVertices.contains(key)) {
                    BMVert* vertex = mesh.addVertex(hits[pathIndex].position);
                    vertex->weights = weightsAtFace(*face, hits[pathIndex].position);
                    interiorVertices.emplace(key, vertex);
                    result.cutVertices.push_back(mesh.handle(vertex));
                    ++result.createdVertices;
                }
                interiorUvsByFace[key] = uvAtFace(*face, hits[pathIndex].position);
            }
        }
    }

    std::vector<FacePolygon> expanded = expandPolygons(originals, splits);
    std::unordered_map<BMFace*, std::vector<std::vector<Corner>>> fragmentsByFace;
    for (const FacePolygon& polygon : expanded) fragmentsByFace[polygon.oldFace].push_back(polygon.corners);

    for (auto& entry : faceChords) {
        BMFace* face = entry.first;
        std::vector<std::vector<Corner>>& fragments = fragmentsByFace[face];
        const Point normal = faceNormal(*face);
        for (const Chord& staged : entry.second) {
            const std::size_t startIndex = staged.startHitIndex;
            const std::size_t endIndex = staged.endHitIndex;
            if (startIndex >= hits.size() || endIndex >= hits.size()) {
                result.message = "Internal path-index resolution failed";
                return result;
            }
            Chord chord;
            chord.start = materializeHit(hits[startIndex]);
            chord.end = materializeHit(hits[(endIndex) % hits.size()]);
            for (std::size_t pathIndex : staged.interiorHitIndices) {
                const std::uintptr_t key = static_cast<std::uintptr_t>(pathIndex + 1U);
                chord.interior.push_back(interiorVertices[key]);
                chord.interiorUv.push_back(interiorUvsByFace[key]);
            }
            if (!chord.start || !chord.end) {
                result.message = "Knife path endpoint could not be resolved to a mesh vertex";
                return result;
            }
            std::vector<Point> polyline{chord.start->co};
            for (BMVert* vertex : chord.interior) polyline.push_back(vertex->co);
            polyline.push_back(chord.end->co);
            bool placed = false;
            for (std::vector<Corner>& candidate : fragments) {
                if (!faceHasVertex(candidate, chord.start) || !faceHasVertex(candidate, chord.end)) continue;
                if (!pointAlongPolylineInside(polyline, candidate, normal)) {
                    result.message = "Knife chord leaves the concave face or crosses a void";
                    return result;
                }
                std::vector<std::vector<Corner>> split;
                if (!splitPolygonByChord(candidate, chord, split)) {
                    result.message = "Knife chord is degenerate, self-crossing, or cannot split its target face";
                    return result;
                }
                if (split.size() == 1U && split.front().size() == candidate.size()) {
                    placed = true;
                    break;
                }
                const std::size_t index = static_cast<std::size_t>(&candidate - fragments.data());
                fragments.erase(fragments.begin() + static_cast<std::ptrdiff_t>(index));
                fragments.insert(fragments.end(), std::make_move_iterator(split.begin()),
                                 std::make_move_iterator(split.end()));
                placed = true;
                break;
            }
            if (!placed) {
                result.message = "Knife chord endpoints do not lie on the same remaining face fragment";
                return result;
            }
        }
    }

    std::vector<FacePolygon> finalFragments;
    for (const FacePolygon& polygon : expanded) {
        const auto it = fragmentsByFace.find(polygon.oldFace);
        if (it == fragmentsByFace.end()) finalFragments.push_back(polygon);
        else {
            for (const auto& fragment : it->second) {
                FacePolygon child;
                child.oldFace = polygon.oldFace;
                child.selected = polygon.selected;
                child.corners = fragment;
                finalFragments.push_back(std::move(child));
            }
        }
    }

    std::vector<FaceHandle> created;
    if (!replaceFaces(mesh, originals, finalFragments, splits, attributes, created, error)) {
        result.message = error;
        return result;
    }
    result.createdFaceHandles = created;
    result.createdFaces = static_cast<std::uint32_t>(created.size());
    for (const auto& entry : faceChords) {
        for (const Chord& staged : entry.second) {
            const BMVert* start = materializeHit(hits[staged.startHitIndex]);
            const BMVert* end = materializeHit(hits[staged.endHitIndex]);
            std::vector<const BMVert*> chain{start};
            for (std::size_t pathIndex : staged.interiorHitIndices) {
                const std::uintptr_t key = static_cast<std::uintptr_t>(pathIndex + 1U);
                chain.push_back(interiorVertices[key]);
            }
            chain.push_back(end);
            for (std::size_t i = 0; i + 1U < chain.size(); ++i) {
                if (!chain[i] || !chain[i + 1U]) continue;
                const EdgeHandle cutHandle = mesh.findEdge(mesh.handle(chain[i]), mesh.handle(chain[i + 1U]));
                if (cutHandle && std::find(result.cutEdges.begin(), result.cutEdges.end(), cutHandle) == result.cutEdges.end())
                    result.cutEdges.push_back(cutHandle);
            }
        }
    }

    if (!validateGeneratedFaces(mesh, result.createdFaceHandles, before, error)) {
        result.message = error;
        return result;
    }
    result.ok = true;
    result.message = "Knife path committed";
    transaction.commit();
    return result;
}

BisectResult bisectFaces(BMesh& mesh, const std::vector<FaceHandle>& faces,
                         const BisectOptions& options) {
    BisectResult result;
    BMeshTransaction transaction(mesh);
    if (faces.empty()) {
        result.message = "Bisect requires at least one face";
        return result;
    }
    const Point rawNormal = toPoint(options.planeNormal);
    const double normalLength = glm::length(rawNormal);
    if (!std::isfinite(normalLength) || normalLength <= 1e-6) {
        result.message = "Bisect plane normal must have non-zero finite length";
        return result;
    }
    if (!std::isfinite(options.planeEpsilon) || options.planeEpsilon < 0.0f) {
        result.message = "planeEpsilon must be finite and non-negative";
        return result;
    }
    if (options.clearInner && options.clearOuter) {
        result.message = "clearInner and clearOuter cannot both be enabled";
        return result;
    }
    if (options.fillCut && !(options.clearInner ^ options.clearOuter)) {
        result.message = "fillCut is valid only when exactly one side is cleared";
        return result;
    }
    const Point normal = rawNormal / normalLength;
    const Point origin = toPoint(options.planeOrigin);
    if (!finite(origin)) {
        result.message = "Bisect plane origin must be finite";
        return result;
    }

    const TopologyReport before = mesh.validateTopology();
    std::map<Index, BMFace*> selectedOrdered;
    for (FaceHandle handle : faces) {
        BMFace* face = mesh.resolve(handle);
        if (!face) {
            result.message = "Bisect selection contains a stale face handle";
            return result;
        }
        selectedOrdered.emplace(face->id, face);
    }
    std::unordered_set<BMFace*> selected;
    for (const auto& entry : selectedOrdered) selected.insert(entry.second);

    std::unordered_map<BMVert*, double> signedDistance;
    std::unordered_map<BMEdge*, std::pair<double, double>> edgeDistances;
    SplitMap splits;
    for (BMFace* face : selected) {
        if (!face->loop || face->degree < 3) {
            result.message = "Bisect selection contains an invalid face";
            return result;
        }
        BMLoop* loop = face->loop;
        bool hasPositive = false;
        bool hasNegative = false;
        for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) {
            const double distance = glm::dot(loop->vert->co - origin, normal);
            signedDistance[loop->vert] = distance;
            hasPositive = hasPositive || distance > options.planeEpsilon;
            hasNegative = hasNegative || distance < -options.planeEpsilon;
            edgeDistances[loop->edge] = {
                glm::dot(loop->edge->v0->co - origin, normal),
                glm::dot(loop->edge->v1->co - origin, normal)};
        }
        if (!hasPositive || !hasNegative) continue;
        if (glm::length(glm::cross(faceNormal(*face), normal)) <= 1e-6) continue;
    }

    std::vector<BMEdge*> orderedDistanceEdges;
    orderedDistanceEdges.reserve(edgeDistances.size());
    for (const auto& entry : edgeDistances) orderedDistanceEdges.push_back(entry.first);
    std::sort(orderedDistanceEdges.begin(), orderedDistanceEdges.end(),
              [](const BMEdge* a, const BMEdge* b) { return a->id < b->id; });
    for (BMEdge* edge : orderedDistanceEdges) {
        const double d0 = edgeDistances.at(edge).first;
        const double d1 = edgeDistances.at(edge).second;
        if (!((d0 > options.planeEpsilon && d1 < -options.planeEpsilon) ||
              (d0 < -options.planeEpsilon && d1 > options.planeEpsilon))) continue;
        if (edge->radialCount == 0U || edge->radialCount > 2U) {
            result.message = "Bisect cannot split a wire or non-manifold edge";
            return result;
        }
        const double t = d0 / (d0 - d1);
        splits[edge].push_back({t, nullptr});
        if (!options.splitUncutNeighbors) {
            for (BMFace* neighbor : facesOfEdge(edge)) {
                if (!selected.contains(neighbor)) {
                    result.message = "Bisect edge split requires an uncut neighboring face splice";
                    return result;
                }
            }
        }
    }

    std::unordered_set<BMFace*> affectedSet = selected;
    for (const auto& entry : splits)
        for (BMFace* neighbor : facesOfEdge(entry.first)) affectedSet.insert(neighbor);
    std::vector<BMFace*> orderedAffected(affectedSet.begin(), affectedSet.end());
    std::sort(orderedAffected.begin(), orderedAffected.end(),
              [](const BMFace* a, const BMFace* b) { return a->id < b->id; });
    std::vector<FacePolygon> originals;
    originals.reserve(orderedAffected.size());
    for (BMFace* face : orderedAffected) {
        FacePolygon snapshot;
        if (!snapshotFace(mesh, face, snapshot)) {
            result.message = "Could not snapshot a face touched by the bisect plane";
            return result;
        }
        originals.push_back(std::move(snapshot));
    }
    const AttributeMap attributes = collectAttributes(originals);
    const std::vector<BMEdge*> oldEdges = collectOldEdges(originals);

    std::vector<BMEdge*> orderedSplitEdges;
    orderedSplitEdges.reserve(splits.size());
    for (const auto& entry : splits) orderedSplitEdges.push_back(entry.first);
    std::sort(orderedSplitEdges.begin(), orderedSplitEdges.end(),
              [](const BMEdge* a, const BMEdge* b) { return a->id < b->id; });
    for (BMEdge* edge : orderedSplitEdges) {
        for (SplitNode& node : splits.at(edge)) {
            BMVert* vertex = mesh.addVertex(lerp(edge->v0->co, edge->v1->co, node.t));
            const std::size_t count = std::max(edge->v0->weights.size(), edge->v1->weights.size());
            vertex->weights.resize(count, 0.0f);
            for (std::size_t i = 0; i < count; ++i) {
                const double a = i < edge->v0->weights.size() ? edge->v0->weights[i] : 0.0;
                const double b = i < edge->v1->weights.size() ? edge->v1->weights[i] : 0.0;
                vertex->weights[i] = static_cast<float>(a * (1.0 - node.t) + b * node.t);
            }
            node.vert = vertex;
            signedDistance[vertex] = 0.0;
            ++result.createdVertices;
        }
    }
    result.splitEdges = static_cast<std::uint32_t>(splits.size());
    const auto signedDistanceOf = [&](BMVert* vertex) {
        const auto found = signedDistance.find(vertex);
        return found != signedDistance.end() ? found->second
                                             : glm::dot(vertex->co - origin, normal);
    };

    std::vector<FacePolygon> expanded = expandPolygons(originals, splits);
    std::vector<std::vector<Corner>> finalFragments;
    std::unordered_map<BMFace*, std::vector<std::vector<Corner>>> fragmentsByFace;
    for (const FacePolygon& polygon : expanded) fragmentsByFace[polygon.oldFace].push_back(polygon.corners);

    for (BMFace* face : selected) {
        auto it = fragmentsByFace.find(face);
        if (it == fragmentsByFace.end()) continue;
        std::vector<std::vector<Corner>>& fragments = it->second;
        const Point fNormal = faceNormal(*face);
        const Point tangent = glm::cross(fNormal, normal);
        if (glm::length(tangent) <= 1e-6) continue;
        bool hasPositive = false;
        bool hasNegative = false;
        for (const auto& corner : fragments.front()) {
            const double d = signedDistanceOf(corner.vert);
            hasPositive = hasPositive || d > options.planeEpsilon;
            hasNegative = hasNegative || d < -options.planeEpsilon;
        }
        if (!hasPositive || !hasNegative) continue;
        const Point tangentUnit = glm::normalize(tangent);
        std::vector<BMVert*> onPlane;
        for (const auto& corner : fragments.front()) {
            const double d = signedDistanceOf(corner.vert);
            if (std::abs(d) <= options.planeEpsilon &&
                std::find(onPlane.begin(), onPlane.end(), corner.vert) == onPlane.end())
                onPlane.push_back(corner.vert);
        }
        std::sort(onPlane.begin(), onPlane.end(), [&](BMVert* a, BMVert* b) {
            const double da = glm::dot(a->co - origin, tangentUnit);
            const double db = glm::dot(b->co - origin, tangentUnit);
            if (std::abs(da - db) > kEpsilon) return da < db;
            return a->id < b->id;
        });
        std::vector<std::pair<BMVert*, BMVert*>> chords;
        for (std::size_t i = 0; i + 1U < onPlane.size(); ++i) {
            BMVert* a = onPlane[i];
            BMVert* b = onPlane[i + 1U];
            bool boundary = false;
            for (std::size_t j = 0; j < fragments.front().size(); ++j) {
                const BMVert* p = fragments.front()[j].vert;
                const BMVert* q = fragments.front()[(j + 1U) % fragments.front().size()].vert;
                if ((p == a && q == b) || (p == b && q == a)) boundary = true;
            }
            if (boundary) continue;
            const Point midpoint = (a->co + b->co) * 0.5;
            if (pointInPolygon3D(midpoint, fragments.front(), fNormal, 1e-8))
                chords.emplace_back(a, b);
        }
        for (const auto& chordPair : chords) {
            Chord chord;
            chord.start = chordPair.first;
            chord.end = chordPair.second;
            bool placed = false;
            for (std::size_t fragmentIndex = 0; fragmentIndex < fragments.size(); ++fragmentIndex) {
                if (!faceHasVertex(fragments[fragmentIndex], chord.start) ||
                    !faceHasVertex(fragments[fragmentIndex], chord.end)) continue;
                std::vector<std::vector<Corner>> split;
                if (!splitPolygonByChord(fragments[fragmentIndex], chord, split)) {
                    result.message = "Bisect plane chord cannot split a face without degeneracy";
                    return result;
                }
                if (split.size() == 1U && split.front().size() == fragments[fragmentIndex].size()) {
                    placed = true;
                    break;
                }
                fragments.erase(fragments.begin() + static_cast<std::ptrdiff_t>(fragmentIndex));
                fragments.insert(fragments.end(), std::make_move_iterator(split.begin()),
                                 std::make_move_iterator(split.end()));
                placed = true;
                break;
            }
            if (!placed) {
                // A later interval across a concave notch is correctly skipped if its
                // midpoint was outside; a valid chord should always belong to one fragment.
                result.message = "Bisect chord endpoints are not on the same remaining face fragment";
                return result;
            }
        }
    }

    for (const FacePolygon& polygon : expanded) {
        const auto it = fragmentsByFace.find(polygon.oldFace);
        if (it == fragmentsByFace.end()) finalFragments.push_back(polygon.corners);
        else {
            for (const auto& fragment : it->second) finalFragments.push_back(fragment);
        }
    }

    // Clear-side classification applies to generated fragments originating from selected faces.
    std::vector<FacePolygon> retainedFragments;
    retainedFragments.reserve(finalFragments.size());
    std::unordered_set<BMFace*> selectedFacePointers = selected;
    std::size_t fragmentCursor = 0;
    for (const FacePolygon& polygon : expanded) {
        const auto it = fragmentsByFace.find(polygon.oldFace);
        const std::size_t fragmentCount = it == fragmentsByFace.end() ? 1U : it->second.size();
        for (std::size_t i = 0; i < fragmentCount; ++i, ++fragmentCursor) {
            const std::vector<Corner>& fragment = finalFragments[fragmentCursor];
            bool remove = false;
            if (selectedFacePointers.contains(polygon.oldFace) && (options.clearInner || options.clearOuter)) {
                double average = 0.0;
                for (const Corner& corner : fragment)
                    average += signedDistanceOf(corner.vert);
                average /= static_cast<double>(fragment.size());
                remove = (options.clearInner && average < -options.planeEpsilon) ||
                         (options.clearOuter && average > options.planeEpsilon);
            }
            if (remove) ++result.removedFaces;
            else {
                FacePolygon retained;
                retained.oldFace = polygon.oldFace;
                retained.selected = polygon.selected;
                retained.corners = fragment;
                retainedFragments.push_back(std::move(retained));
            }
        }
    }

    std::vector<FaceHandle> oldHandles;
    oldHandles.reserve(originals.size());
    for (const FacePolygon& polygon : originals) oldHandles.push_back(polygon.oldHandle);
    if (!mesh.killFaces(oldHandles)) {
        result.message = "Failed to batch-remove bisect source faces";
        return result;
    }

    std::vector<FaceHandle> created;
    created.reserve(retainedFragments.size());
    for (const FacePolygon& polygon : retainedFragments) {
        FaceHandle handle = FaceHandle::invalid();
        if (!addFaceWithUv(mesh, polygon, handle)) {
            result.message = "A bisect-generated face is degenerate or failed triangulation";
            return result;
        }
        created.push_back(handle);
    }
    restoreSplitAttributes(mesh, splits, attributes);
    cleanupOrphanEdgesAndVertices(mesh, oldEdges);
    result.createdFaces = static_cast<std::uint32_t>(created.size());

    // Refresh cut edges after face recreation. The old edge may have been replaced by subedges.
    std::vector<EdgeHandle> planeEdges;
    for (BMEdge* edge : mesh.edges()) {
        const double d0 = glm::dot(edge->v0->co - origin, normal);
        const double d1 = glm::dot(edge->v1->co - origin, normal);
        if (std::abs(d0) <= options.planeEpsilon && std::abs(d1) <= options.planeEpsilon)
            planeEdges.push_back(mesh.handle(edge));
    }
    result.cutEdges = planeEdges;

    if (options.fillCut) {
        std::vector<BMEdge*> boundary;
        std::unordered_map<BMVert*, std::vector<BMVert*>> adjacency;
        for (EdgeHandle handle : planeEdges) {
            BMEdge* edge = mesh.resolve(handle);
            if (!edge || edge->radialCount != 1U) continue;
            boundary.push_back(edge);
            adjacency[edge->v0].push_back(edge->v1);
            adjacency[edge->v1].push_back(edge->v0);
        }
        if (boundary.empty()) {
            result.message = "fillCut requested but no open cut boundary was found";
            return result;
        }
        for (const auto& entry : adjacency) {
            if (entry.second.size() != 2U) {
                result.message = "fillCut rejected a branched or open cut boundary";
                return result;
            }
        }
        std::unordered_set<BMEdge*> unused(boundary.begin(), boundary.end());
        std::vector<std::vector<BMVert*>> loops;
        while (!unused.empty()) {
            BMEdge* firstEdge = nullptr;
            for (BMEdge* candidate : boundary) {
                if (unused.contains(candidate)) {
                    firstEdge = candidate;
                    break;
                }
            }
            if (!firstEdge) {
                result.message = "fillCut could not find an unvisited boundary edge";
                return result;
            }
            BMVert* start = firstEdge->v0;
            BMVert* current = start;
            BMVert* previous = nullptr;
            std::vector<BMVert*> loop;
            std::size_t guard = 0;
            do {
                loop.push_back(current);
                const auto& neighbors = adjacency[current];
                BMVert* next = neighbors[0] == previous ? neighbors[1] : neighbors[0];
                BMEdge* edge = mesh.resolve(mesh.findEdge(mesh.handle(current), mesh.handle(next)));
                if (!edge || !unused.erase(edge)) {
                    result.message = "fillCut found a repeated or broken boundary edge";
                    return result;
                }
                previous = current;
                current = next;
                if (++guard > boundary.size() + 1U) {
                    result.message = "fillCut boundary traversal did not close";
                    return result;
                }
            } while (current != start);
            if (loop.size() < 3U) {
                result.message = "fillCut boundary loop has fewer than three vertices";
                return result;
            }
            loops.push_back(std::move(loop));
        }

        Point u(0.0), v(0.0);
        projectionBasis(normal, u, v);
        for (std::size_t i = 0; i < loops.size(); ++i) {
            for (std::size_t j = 0; j < loops.size(); ++j) {
                if (i == j || loops[i].empty()) continue;
                if (pointInLoopPlane(loops[i].front()->co, loops[j], origin, u, v)) {
                    result.message = "fillCut does not support nested cut loops or holes";
                    return result;
                }
            }
        }

        const Point target = options.clearOuter ? normal : normal * -1.0;
        for (std::vector<BMVert*>& loop : loops) {
            if (glm::dot(newellNormal(loop), target) < 0.0) std::reverse(loop.begin(), loop.end());
            FacePolygon cap;
            cap.corners = makeCapCorners(loop, origin, u, v);
            FaceHandle capHandle = FaceHandle::invalid();
            if (!addFaceWithUv(mesh, cap, capHandle)) {
                result.message = "fillCut cap is degenerate or failed triangulation";
                return result;
            }
            result.capFaces.push_back(capHandle);
        }
        result.capFacesCreated = static_cast<std::uint32_t>(result.capFaces.size());
    }

    std::vector<FaceHandle> validationHandles = created;
    validationHandles.insert(validationHandles.end(), result.capFaces.begin(), result.capFaces.end());
    std::string error;
    if (!validateGeneratedFaces(mesh, validationHandles, before, error)) {
        result.message = error;
        return result;
    }
    result.ok = true;
    result.message = "Bisect committed";
    transaction.commit();
    return result;
}

}  // namespace aether::geometry::ModelingOps

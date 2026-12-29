#include "aether/geometry/ModelingOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aether::geometry {

bool extrudeRegion(BMesh& mesh, BMFace& face, const glm::dvec3& offset, BMFace*& topFace) {
    return mesh.extrudeFace(face, offset, topFace);
}

OperationResult validateBevelParameters(const BevelOptions& options) {
    if (!std::isfinite(options.width) || options.width < 0.0) {
        return {false, "bevel width must be finite and non-negative"};
    }
    if (options.segments < 1 || options.segments > 64) {
        return {false, "bevel segments must be in [1,64]"};
    }
    if (!std::isfinite(options.profile) || options.profile < 0.0 || options.profile > 1.0) {
        return {false, "bevel profile must be in [0,1]"};
    }
    if (options.offsetType != BevelOffsetType::OFFSET && options.offsetType != BevelOffsetType::WIDTH) {
        return {false, "unsupported bevel offset type"};
    }
    return {true, "parameters valid"};
}

namespace {
constexpr double kEpsilon = 1.0e-12;
constexpr double kMinFaceArea = 1.0e-7;
constexpr double kCoplanarNormalDot = 0.9999;
constexpr double kOppositeEdgeDot = -0.999;
constexpr double kMinTriangleArea = 1.0e-12;
constexpr double kMinSignedVolume = 1.0e-6;
constexpr int kSmoothingIterations = 32;
// Global clamp overlap.
constexpr double kEdgeMargin = 0.96;        // share of an edge the bevel may consume
constexpr double kUnclampedLimit = 0.98;    // clampOverlap off: reject beyond this share
constexpr double kOriginReach = 0.48;       // concave profiles: reach of P0 + P1 - M
constexpr double kConcaveProfile = 0.25;
constexpr int kMaxClampRetries = 8;
constexpr double kClampBackoff = 0.75;
constexpr double kMinClampScale = 1.0e-4;

bool finite(const glm::dvec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool finite(const glm::dvec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

glm::dvec2 lerp(const glm::dvec2& a, const glm::dvec2& b, double t) {
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
}

std::vector<glm::dvec2> lerpUv(const std::vector<glm::dvec2>& a,
                               const std::vector<glm::dvec2>& b, double t) {
    const std::size_t count = std::max(a.size(), b.size());
    std::vector<glm::dvec2> result;
    result.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const glm::dvec2 av = i < a.size() && finite(a[i]) ? a[i] : glm::dvec2(0.0, 0.0);
        const glm::dvec2 bv = i < b.size() && finite(b[i]) ? b[i] : glm::dvec2(0.0, 0.0);
        const auto value = lerp(av, bv, t);
        if (!finite(value)) return {};
        result.push_back(value);
    }
    return result;
}

std::vector<float> lerpWeights(const BMVert& a, const BMVert& b, double t) {
    const std::size_t count = std::max(a.weights.size(), b.weights.size());
    std::vector<float> result;
    result.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const float av = i < a.weights.size() && std::isfinite(a.weights[i]) ? a.weights[i] : 0.0F;
        const float bv = i < b.weights.size() && std::isfinite(b.weights[i]) ? b.weights[i] : 0.0F;
        const double value = static_cast<double>(av) +
            (static_cast<double>(bv) - static_cast<double>(av)) * t;
        result.push_back(std::isfinite(value) ? static_cast<float>(value) : 0.0F);
    }
    return result;
}

BMLoop* loopAtVertex(BMFace* face, BMVert* vertex) {
    if (!face || !face->loop || !vertex) return nullptr;
    BMLoop* found = nullptr;
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) {
        if (loop->vert == vertex) {
            if (found) return nullptr;
            found = loop;
        }
    }
    return found;
}

BMVert* otherEndpoint(BMEdge* edge, BMVert* vertex) {
    if (!edge || !vertex) return nullptr;
    if (edge->v0 == vertex) return edge->v1;
    if (edge->v1 == vertex) return edge->v0;
    return nullptr;
}

BMFace* otherFace(BMEdge* edge, BMFace* face) {
    if (!edge || edge->radialCount != 2 || !edge->radial) return nullptr;
    BMLoop* first = edge->radial;
    BMLoop* second = first->radialNext;
    if (!second || second == first) return nullptr;
    if (first->face == face && second->face != face) return second->face;
    if (second->face == face && first->face != face) return first->face;
    return nullptr;
}

struct FaceSnapshot {
    FaceHandle handle{};
    bool selected{};
    struct Corner {
        VertHandle vertex{};
        std::vector<glm::dvec2> uv;
    };
    std::vector<Corner> corners;
};

FaceSnapshot snapshotFace(BMesh& mesh, BMFace* face) {
    FaceSnapshot snapshot;
    snapshot.handle = mesh.handle(face);
    snapshot.selected = face->selected;
    snapshot.corners.reserve(face->degree);
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) {
        snapshot.corners.push_back({mesh.handle(loop->vert), loop->uv});
    }
    return snapshot;
}

const std::vector<glm::dvec2>* uvAt(const FaceSnapshot& snapshot, VertHandle vertex) {
    for (const auto& corner : snapshot.corners) {
        if (corner.vertex == vertex) return &corner.uv;
    }
    return nullptr;
}

struct EndpointPlan {
    BMVert* vertex{};
    BMEdge* edgeA{};
    BMEdge* edgeB{};
    BMVert* neighborA{};
    BMVert* neighborB{};
    bool is_valence_three{};
    // Boundary vertex of valence 3: only F1 and F2, V is removed, no cap.
    bool is_pure_boundary{};
    // Valence 3 only: the single face between edgeA and edgeB.
    BMFace* opposite{};
    bool oppositeForward{};
    // Valence >= 4 only: the faces across edgeA from F1 and across edgeB from F2.
    BMFace* sideA{};
    BMFace* sideB{};
    VertHandle vertexHandle{};
    VertHandle neighborAHandle{};
    VertHandle neighborBHandle{};
};

// Canonical beveled edge: F1 traverses v0->v1, F2 traverses v1->v0.
struct EdgePlan {
    BMEdge* edge{};
    BMVert* v0{};
    BMVert* v1{};
    BMFace* f1{};
    BMFace* f2{};
    double offset{};
    std::size_t corner[2]{};  // indices of the VertexPlans at v0 and v1
};

// One side of a multi-edge corner: the faces from one beveled edge to the
// next, and the single non-beveled edge between them if there is one.
struct Sector {
    std::vector<BMFace*> faces;
    BMEdge* edge{};
    BMVert* neighbor{};
};

struct VertexPlan {
    BMVert* vertex{};
    std::vector<std::size_t> beveled;  // indices into the EdgePlans
    EndpointPlan oneWay;               // one beveled edge
    // Two or more beveled edges: sector i lies between beveled[i] and
    // beveled[i + 1]. For three or more, both lists are in CCW order.
    std::vector<Sector> sectors;
    bool isSectored() const { return beveled.size() >= 2U; }
};

// A boundary vertex has one open fan when walking from one boundary edge
// reaches the other after visiting every incident edge and face.
bool isSingleOpenFan(BMVert* vertex, BMEdge* start) {
    if (!start || start->radialCount != 1 || !start->radial) return false;
    BMEdge* edge = start;
    BMFace* face = start->radial->face;
    for (std::size_t visited = 2; visited <= vertex->diskEdges.size(); ++visited) {
        BMLoop* loop = loopAtVertex(face, vertex);
        if (!loop) return false;
        edge = loop->edge == edge ? loop->prev->edge :
               (loop->prev->edge == edge ? loop->edge : nullptr);
        if (!edge) return false;
        if (edge->radialCount == 1) return visited == vertex->diskEdges.size();
        face = otherFace(edge, face);
        if (!face) return false;
    }
    return false;
}

// All incident edges are already known to be radial-2. Walking the faces around
// the vertex must visit every one of them, otherwise the vertex joins two or
// more separate fans (bow-tie) and is not an interior manifold vertex.
bool isSingleFan(BMVert* vertex, BMEdge* start, BMFace* startFace) {
    BMEdge* edge = start;
    BMFace* face = startFace;
    for (std::size_t visited = 1; visited <= vertex->diskEdges.size(); ++visited) {
        BMLoop* loop = loopAtVertex(face, vertex);
        if (!loop) return false;
        edge = loop->edge == edge ? loop->prev->edge :
               (loop->prev->edge == edge ? loop->edge : nullptr);
        if (!edge) return false;
        if (edge == start) return visited == vertex->diskEdges.size();
        face = otherFace(edge, face);
        if (!face) return false;
    }
    return false;
}

bool buildEndpointPlan(BMVert* vertex, BMEdge* selected, BMFace* f1, BMFace* f2,
                       EndpointPlan& output) {
    if (!vertex || !selected || vertex->diskEdges.size() < 3) return false;
    BMEdge* boundaryEdge = nullptr;
    std::size_t boundaryCount = 0;
    for (BMEdge* incident : vertex->diskEdges) {
        if (!incident || incident->radialCount < 1 || incident->radialCount > 2 ||
            (incident->v0 != vertex && incident->v1 != vertex)) return false;
        if (incident->radialCount == 1) {
            boundaryEdge = incident;
            ++boundaryCount;
        }
    }
    const bool onBoundary = boundaryCount != 0;
    if (onBoundary) {
        if (boundaryCount != 2 || !isSingleOpenFan(vertex, boundaryEdge)) return false;
    } else if (!isSingleFan(vertex, selected, f1)) {
        return false;
    }

    BMLoop* loopA = loopAtVertex(f1, vertex);
    BMLoop* loopB = loopAtVertex(f2, vertex);
    if (!loopA || !loopB) return false;
    BMEdge* edgeA = loopA->edge == selected ? loopA->prev->edge :
                    (loopA->prev->edge == selected ? loopA->edge : nullptr);
    BMEdge* edgeB = loopB->edge == selected ? loopB->prev->edge :
                    (loopB->prev->edge == selected ? loopB->edge : nullptr);
    if (!edgeA || !edgeB || edgeA == edgeB || edgeA == selected || edgeB == selected) return false;

    BMVert* neighborA = otherEndpoint(edgeA, vertex);
    BMVert* neighborB = otherEndpoint(edgeB, vertex);
    if (!neighborA || !neighborB || neighborA == neighborB) return false;

    // A boundary slide edge has no face across it.
    BMFace* acrossA = otherFace(edgeA, f1);
    BMFace* acrossB = otherFace(edgeB, f2);
    if ((!acrossA && edgeA->radialCount != 1) || (!acrossB && edgeB->radialCount != 1) ||
        (acrossA && (acrossA == f1 || acrossA == f2)) ||
        (acrossB && (acrossB == f1 || acrossB == f2))) return false;

    EndpointPlan plan;
    plan.vertex = vertex;
    plan.edgeA = edgeA;
    plan.edgeB = edgeB;
    plan.neighborA = neighborA;
    plan.neighborB = neighborB;
    plan.is_valence_three = (vertex->diskEdges.size() == 3);

    if (plan.is_valence_three && onBoundary) {
        if (acrossA || acrossB) return false;
        plan.is_valence_three = false;
        plan.is_pure_boundary = true;
    } else if (plan.is_valence_three) {
        if (!acrossA || acrossA != acrossB) return false;
        BMLoop* oppositeLoop = loopAtVertex(acrossA, vertex);
        if (!oppositeLoop) return false;
        const bool forward = oppositeLoop->prev->vert == neighborA &&
                             oppositeLoop->next->vert == neighborB;
        const bool reverse = oppositeLoop->prev->vert == neighborB &&
                             oppositeLoop->next->vert == neighborA;
        if (!forward && !reverse) return false;
        plan.opposite = acrossA;
        plan.oppositeForward = forward;
    } else {
        if (acrossA == acrossB) return false;
        const auto adjacent = [vertex](BMFace* face, BMVert* neighbor) {
            BMLoop* loop = loopAtVertex(face, vertex);
            return loop && (loop->prev->vert == neighbor || loop->next->vert == neighbor);
        };
        if ((acrossA && !adjacent(acrossA, neighborA)) ||
            (acrossB && !adjacent(acrossB, neighborB))) return false;
        plan.sideA = acrossA;
        plan.sideB = acrossB;
    }
    output = plan;
    return true;
}

// Faces outside F1/F2 that one endpoint rewrites: F_opp, or the existing ones of
// {F_side_a, F_side_b}.
std::vector<BMFace*> endpointFaces(const EndpointPlan& endpoint) {
    if (endpoint.is_valence_three) return {endpoint.opposite};
    std::vector<BMFace*> faces;
    if (endpoint.sideA) faces.push_back(endpoint.sideA);
    if (endpoint.sideB) faces.push_back(endpoint.sideB);
    return faces;
}

bool orientEdge(BMEdge* edge, EdgePlan& plan) {
    if (!edge || edge->radialCount != 2 || !edge->radial) return false;
    BMLoop* l1 = edge->radial;
    BMLoop* l2 = l1->radialNext;
    if (!l2 || l2 == l1 || l1->edge != edge || l2->edge != edge ||
        l1->face == l2->face || !l1->face || !l2->face) return false;
    BMVert* v0 = l1->vert;
    BMVert* v1 = l1->next ? l1->next->vert : nullptr;
    if (!v0 || !v1 || l2->vert != v1 || !l2->next || l2->next->vert != v0) return false;
    plan.edge = edge;
    plan.v0 = v0;
    plan.v1 = v1;
    plan.f1 = l1->face;
    plan.f2 = l2->face;
    return true;
}

// Split the fan at a 2-way corner into the two sectors bounded by e1 and e2.
// Each sector may hold at most one non-beveled edge. Walking both sectors must
// cover the whole disk, which also rejects bow-tie vertices.
bool buildSectors(BMVert* vertex, const EdgePlan& first, BMEdge* second,
                  std::vector<Sector>& sectors) {
    sectors.assign(2U, {});
    std::size_t faceCount = 0;
    BMFace* starts[2] = {first.f1, first.f2};
    for (std::size_t side = 0; side < 2; ++side) {
        Sector& sector = sectors[side];
        BMEdge* edge = first.edge;
        BMFace* face = starts[side];
        while (true) {
            BMLoop* loop = loopAtVertex(face, vertex);
            if (!loop) return false;
            edge = loop->edge == edge ? loop->prev->edge :
                   (loop->prev->edge == edge ? loop->edge : nullptr);
            if (!edge || edge == first.edge) return false;
            sector.faces.push_back(face);
            ++faceCount;
            if (edge == second) break;
            if (sector.edge) return false;  // two or more non-beveled edges
            sector.edge = edge;
            sector.neighbor = otherEndpoint(edge, vertex);
            face = otherFace(edge, face);
            if (!sector.neighbor || !face) return false;
        }
    }
    return faceCount == vertex->diskEdges.size();
}

// The loop of the face that leaves `vertex` along `edge`.
BMLoop* outgoingLoop(BMEdge* edge, BMVert* vertex) {
    if (!edge || edge->radialCount != 2 || !edge->radial) return nullptr;
    BMLoop* loop = edge->radial;
    for (int i = 0; i < 2; ++i, loop = loop->radialNext) {
        if (loop->vert == vertex && loop->edge == edge) return loop;
    }
    return nullptr;
}

// Three or more beveled edges: order them CCW around the outward side purely
// from face loops (outgoing edge -> previous edge of the same face) and collect
// the sector after each one. Reorders corner.beveled to match.
bool buildCcwSectors(VertexPlan& corner, const std::vector<EdgePlan>& plans) {
    BMVert* vertex = corner.vertex;
    std::unordered_map<const BMEdge*, std::size_t> beveled;
    for (const std::size_t index : corner.beveled) beveled.emplace(plans[index].edge, index);
    BMEdge* const start = plans[corner.beveled.front()].edge;
    BMEdge* edge = start;
    std::vector<std::size_t> order;
    std::vector<Sector> sectors;
    std::size_t faceCount = 0;
    do {
        const auto current = beveled.find(edge);
        if (current == beveled.end() || order.size() >= corner.beveled.size()) return false;
        order.push_back(current->second);
        Sector sector;
        while (true) {
            BMLoop* loop = outgoingLoop(edge, vertex);
            if (!loop) return false;
            sector.faces.push_back(loop->face);
            ++faceCount;
            edge = loop->prev->edge;
            if (beveled.contains(edge)) break;
            if (sector.edge) return false;  // two or more non-beveled edges
            sector.edge = edge;
            sector.neighbor = otherEndpoint(edge, vertex);
            if (!sector.neighbor) return false;
        }
        sectors.push_back(std::move(sector));
    } while (edge != start);
    // A second fan (bow-tie) would leave edges or faces unvisited.
    if (order.size() != corner.beveled.size() || faceCount != vertex->diskEdges.size()) return false;
    corner.beveled = std::move(order);
    corner.sectors = std::move(sectors);
    return true;
}

struct ProfileData {
    std::vector<VertHandle> handles;
    double fractionA{};
    double fractionB{};
};

bool calculateSlide(const glm::dvec3& vertexPosition, const glm::dvec3& edgeDirection,
                    const glm::dvec3& neighborPosition, double offset, double maxFraction,
                    glm::dvec3& boundPosition, double& fraction) {
    const glm::dvec3 direction = neighborPosition - vertexPosition;
    const double edgeLength = glm::length(direction);
    if (!std::isfinite(edgeLength) || edgeLength <= 1.1e-5) return false;
    const glm::dvec3 dirA = direction / edgeLength;
    const double sine = glm::length(glm::cross(edgeDirection, dirA));
    if (!std::isfinite(sine)) return false;
    const double desired = offset / std::max(sine, 1.0e-4);
    const double upper = maxFraction * edgeLength;
    if (!std::isfinite(desired) || upper < 1.0e-5) return false;
    const double distance = std::clamp(desired, 1.0e-5, upper);
    fraction = distance / edgeLength;
    boundPosition = vertexPosition + dirA * distance;
    return finite(boundPosition) && std::isfinite(fraction) && fraction > 0.0 && fraction < 1.0;
}

// S + 1 shared vertices from boundA to boundB around `corner`, with weights
// interpolated linearly between the two bounds.
bool emitProfile(BMesh& mesh, const glm::dvec3& boundA, const glm::dvec3& boundB,
                 const glm::dvec3& corner, const std::vector<float>& weightsA,
                 const std::vector<float>& weightsB, const BevelOptions& options,
                 ProfileData& profile) {
    profile.handles.reserve(static_cast<std::size_t>(options.segments) + 1U);
    const std::size_t weightCount = std::max(weightsA.size(), weightsB.size());
    for (std::uint32_t k = 0; k <= options.segments; ++k) {
        glm::dvec3 position{};
        if (!superellipseProfilePoint(boundA, boundB, corner, options.profile,
                                      k, options.segments, position) || !finite(position)) return false;
        if (k == 0) position = boundA;
        if (k == options.segments) position = boundB;
        const VertHandle handle = mesh.createVertex(position);
        BMVert* created = mesh.resolve(handle);
        if (!created) return false;
        const double t = static_cast<double>(k) / static_cast<double>(options.segments);
        created->weights.reserve(weightCount);
        for (std::size_t i = 0; i < weightCount; ++i) {
            const float a = i < weightsA.size() ? weightsA[i] : 0.0F;
            const float b = i < weightsB.size() ? weightsB[i] : 0.0F;
            const double value = static_cast<double>(a) +
                (static_cast<double>(b) - static_cast<double>(a)) * t;
            if (!std::isfinite(value)) return false;
            created->weights.push_back(static_cast<float>(value));
        }
        profile.handles.push_back(handle);
    }
    return true;
}

bool makeProfile(BMesh& mesh, const EndpointPlan& endpoint, const glm::dvec3& edgeDirection,
                 double offset, double maxFractionA, double maxFractionB,
                 const BevelOptions& options, ProfileData& profile) {
    const glm::dvec3 corner = endpoint.vertex->co;
    glm::dvec3 boundA{};
    glm::dvec3 boundB{};
    double fractionA = 0.0;
    double fractionB = 0.0;
    if (!calculateSlide(corner, edgeDirection, endpoint.neighborA->co, offset,
                        maxFractionA, boundA, fractionA) ||
        !calculateSlide(corner, edgeDirection, endpoint.neighborB->co, offset,
                        maxFractionB, boundB, fractionB)) return false;

    profile.fractionA = fractionA;
    profile.fractionB = fractionB;
    const auto weightsA = lerpWeights(*endpoint.vertex, *endpoint.neighborA, fractionA);
    const auto weightsB = lerpWeights(*endpoint.vertex, *endpoint.neighborB, fractionB);
    return emitProfile(mesh, boundA, boundB, corner, weightsA, weightsB, options, profile);
}

struct NewCorner {
    VertHandle vertex{};
    std::vector<glm::dvec2> uv;
};

// A terminal cap collapses to zero area when F1/F2 are coplanar or the two
// slide edges point in opposite directions.
bool isCapDegenerate(const EndpointPlan& endpoint, const BMFace& f1, const BMFace& f2) {
    if (endpoint.is_valence_three || endpoint.is_pure_boundary) return false;
    if (glm::dot(f1.normal, f2.normal) > kCoplanarNormalDot) return true;
    const glm::dvec3 dirA = glm::normalize(endpoint.neighborA->co - endpoint.vertex->co);
    const glm::dvec3 dirB = glm::normalize(endpoint.neighborB->co - endpoint.vertex->co);
    return !finite(dirA) || !finite(dirB) || glm::dot(dirA, dirB) < kOppositeEdgeDot;
}

bool computeOffset(const EdgePlan& plan, const BevelOptions& options, double& offset) {
    const glm::dvec3 normal1 = glm::normalize(plan.f1->normal);
    const glm::dvec3 normal2 = glm::normalize(plan.f2->normal);
    if (!finite(normal1) || !finite(normal2) ||
        glm::length(normal1) <= kEpsilon || glm::length(normal2) <= kEpsilon) return false;
    offset = options.width;
    if (options.offsetType == BevelOffsetType::WIDTH) {
        const double cosine = std::clamp(glm::dot(normal1, normal2), -1.0, 1.0);
        const double sine = std::sin(0.5 * std::acos(cosine));
        if (!std::isfinite(sine) || std::abs(sine) <= 1.0e-8) return false;
        offset = options.width / (2.0 * sine);
    }
    return std::isfinite(offset) && offset >= 0.0;
}

// Attributes of the BoundVert that replaces a sectored corner in one face.
struct SectorCorner {
    std::size_t side{};
    std::vector<glm::dvec2> uv;
};

// One beveled corner. Holds handles only, so it stays usable after cleanup.
struct BevVert {
    VertHandle vertex{};
    bool keepOriginalVert{};
    ProfileData profile;
    // 1-way
    VertHandle neighborA{};
    VertHandle neighborB{};
    FaceHandle f1{};
    FaceHandle f2{};
    FaceHandle opposite{FaceHandle::invalid()};  // valence 3 only
    FaceHandle sideA{FaceHandle::invalid()};     // valence >= 4 only
    FaceHandle sideB{FaceHandle::invalid()};     // valence >= 4 only
    // Two or more beveled edges. `corners` is keyed by face slot.
    bool sectored{};
    std::vector<VertHandle> bounds;  // BoundVert per sector
    std::unordered_map<std::uint32_t, SectorCorner> corners;
    // Three or more only, parallel to VertexPlan::beveled.
    std::vector<ProfileData> profiles;  // B[i-1] -> B[i]
    std::vector<std::uint32_t> outFace;
    std::vector<std::uint32_t> inFace;
};

bool createFaceWithUv(BMesh& mesh, const std::vector<NewCorner>& corners, bool selected,
                      std::vector<FaceHandle>& created) {
    std::vector<VertHandle> handles;
    handles.reserve(corners.size());
    for (const auto& corner : corners) {
        if (!mesh.isAlive(corner.vertex)) return false;
        handles.push_back(corner.vertex);
    }
    const FaceHandle faceHandle = mesh.createFace(handles);
    BMFace* face = mesh.resolve(faceHandle);
    if (!face) return false;
    face->selected = selected;
    BMLoop* loop = face->loop;
    for (std::size_t i = 0; i < corners.size(); ++i, loop = loop->next) {
        loop->uv = corners[i].uv;
        for (const auto& uv : loop->uv) if (!finite(uv)) return false;
    }
    created.push_back(faceHandle);
    return true;
}

// Rebuild one affected face from its original snapshot. Every corner is
// substituted independently, so several BevVerts may touch the same face. All
// UVs are interpolated from the snapshot, never from already rebuilt corners.
bool rebuildFace(BMesh& mesh, const FaceSnapshot& snapshot, const std::vector<BevVert>& bevVerts,
                 const std::unordered_map<std::uint32_t, std::size_t>& bevVertBySlot,
                 std::uint32_t segments, std::vector<FaceHandle>& created) {
    const std::size_t count = snapshot.corners.size();
    std::vector<NewCorner> corners;
    corners.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& corner = snapshot.corners[i];
        const NewCorner original{corner.vertex, corner.uv};
        const auto found = bevVertBySlot.find(corner.vertex.index);
        if (found == bevVertBySlot.end()) {
            corners.push_back(original);
            continue;
        }
        const BevVert& bev = bevVerts[found->second];
        if (bev.sectored) {
            const auto sector = bev.corners.find(snapshot.handle.index);
            if (sector == bev.corners.end()) return false;
            corners.push_back({bev.bounds[sector->second.side], sector->second.uv});
            continue;
        }
        const VertHandle previous = snapshot.corners[(i + count - 1U) % count].vertex;
        const VertHandle next = snapshot.corners[(i + 1U) % count].vertex;
        const auto slideUv = [&](VertHandle neighbor, double fraction,
                                 std::vector<glm::dvec2>& out) {
            const auto* uvNeighbor = uvAt(snapshot, neighbor);
            if (!uvNeighbor) return false;
            out = lerpUv(corner.uv, *uvNeighbor, fraction);
            return true;
        };
        std::vector<glm::dvec2> uvA;
        std::vector<glm::dvec2> uvB;

        if (snapshot.handle == bev.f1) {
            if (!slideUv(bev.neighborA, bev.profile.fractionA, uvA)) return false;
            corners.push_back({bev.profile.handles.front(), uvA});
        } else if (snapshot.handle == bev.f2) {
            if (!slideUv(bev.neighborB, bev.profile.fractionB, uvB)) return false;
            corners.push_back({bev.profile.handles.back(), uvB});
        } else if (snapshot.handle == bev.opposite) {
            const bool forward = previous == bev.neighborA && next == bev.neighborB;
            if (!forward && !(previous == bev.neighborB && next == bev.neighborA)) return false;
            if (!slideUv(bev.neighborA, bev.profile.fractionA, uvA) ||
                !slideUv(bev.neighborB, bev.profile.fractionB, uvB)) return false;
            for (std::uint32_t j = 0; j <= segments; ++j) {
                const std::uint32_t k = forward ? j : segments - j;
                const double t = static_cast<double>(k) / static_cast<double>(segments);
                corners.push_back({bev.profile.handles[k], lerpUv(uvA, uvB, t)});
            }
        } else if (snapshot.handle == bev.sideA || snapshot.handle == bev.sideB) {
            const bool isA = snapshot.handle == bev.sideA;
            const VertHandle neighbor = isA ? bev.neighborA : bev.neighborB;
            if (!slideUv(neighbor, isA ? bev.profile.fractionA : bev.profile.fractionB, uvA)) {
                return false;
            }
            const NewCorner inserted{isA ? bev.profile.handles.front() : bev.profile.handles.back(),
                                     uvA};
            if (previous == neighbor) {
                corners.push_back(inserted);   // W -> P -> V
                corners.push_back(original);
            } else if (next == neighbor) {
                corners.push_back(original);   // V -> P -> W
                corners.push_back(inserted);
            } else {
                return false;
            }
        } else {
            corners.push_back(original);       // untouched face of a retained fan
        }
    }
    return createFaceWithUv(mesh, corners, snapshot.selected, created);
}

double faceArea(const BMFace& face) {
    const BMLoop* loop = face.loop;
    const glm::dvec3 origin = loop->vert->co;
    glm::dvec3 sum{0.0, 0.0, 0.0};
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
        sum = sum + glm::cross(loop->vert->co - origin, loop->next->vert->co - origin);
    }
    return 0.5 * glm::length(sum);
}

// Newell normal from current positions (not normalized).
glm::dvec3 newellNormal(const BMFace& face) {
    glm::dvec3 n{0.0, 0.0, 0.0};
    const BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree; ++i, loop = loop->next) {
        const glm::dvec3& a = loop->vert->co;
        const glm::dvec3& b = loop->next->vert->co;
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return n;
}

double signedVolume(const BMesh& mesh) {
    double volume = 0.0;
    for (const BMFace* face : mesh.faces()) {
        const BMLoop* loop = face->loop;
        const glm::dvec3 origin = loop->vert->co;
        loop = loop->next;
        for (std::uint32_t i = 1; i + 1U < face->degree; ++i, loop = loop->next) {
            volume += glm::dot(origin, glm::cross(loop->vert->co, loop->next->vert->co)) / 6.0;
        }
    }
    return volume;
}

bool triangulatesCompletely(const BMFace& face) {
    std::vector<std::array<BMVert*, 3>> triangles;
    if (!triangulateFaceEarClip(face, triangles) || triangles.size() + 2U != face.degree) {
        return false;
    }
    for (const auto& t : triangles) {
        const double area = 0.5 * glm::length(glm::cross(t[1]->co - t[0]->co, t[2]->co - t[0]->co));
        if (!(area > kMinTriangleArea)) return false;
    }
    return true;
}

// BoundVert of a sector without a non-beveled edge: the intersection of the two
// offset lines inside the single face, with planar attribute interpolation.
bool solveFaceBound(BMesh& mesh, const BMVert& vertex, BMFace* face, const BMVert& w1,
                    const BMVert& w2, double d1, double d2, glm::dvec3& bound,
                    std::vector<glm::dvec2>& uv, std::vector<float>& weights) {
    const FaceSnapshot snapshot = snapshotFace(mesh, face);
    const glm::dvec3 normal = glm::normalize(newellNormal(*face));
    const double len1 = glm::length(w1.co - vertex.co);
    const double len2 = glm::length(w2.co - vertex.co);
    if (!finite(normal) || !(len1 > 1.1e-5) || !(len2 > 1.1e-5)) return false;
    const glm::dvec3 dir1 = (w1.co - vertex.co) / len1;
    const glm::dvec3 dir2 = (w2.co - vertex.co) / len2;
    BMLoop* loop = loopAtVertex(face, const_cast<BMVert*>(&vertex));
    if (!loop) return false;
    const glm::dvec3 in1 = glm::normalize(loop->next->vert == &w1 ? glm::cross(normal, dir1)
                                                                  : glm::cross(dir1, normal));
    const glm::dvec3 in2 = glm::normalize(loop->next->vert == &w2 ? glm::cross(normal, dir2)
                                                                  : glm::cross(dir2, normal));
    if (!finite(in1) || !finite(in2)) return false;

    // Attribute basis: V plus two other corners of the face. Normally these are
    // W1 and W2; if they are collinear with V, use W1 and the corner of the
    // face farthest from that line.
    const BMVert* basisA = &w1;
    const BMVert* basisB = &w2;
    double maxA = 0.99;
    double maxB = 0.99;
    const double denom = glm::dot(glm::cross(dir1, dir2), normal);
    if (std::abs(denom) > 1.0e-5) {
        const glm::dvec3 p1 = vertex.co + in1 * d1;
        const glm::dvec3 p2 = vertex.co + in2 * d2;
        const double s = glm::dot(glm::cross(p2 - p1, dir2), normal) / denom;
        bound = p1 + dir1 * s;
    } else {
        bound = vertex.co + (in1 * d1 + in2 * d2) * 0.5;
        double best = 0.0;
        BMLoop* other = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i, other = other->next) {
            const double distance = glm::length(glm::cross(other->vert->co - vertex.co, dir1));
            if (distance > best) {
                best = distance;
                basisB = other->vert;
            }
        }
        if (!(best > 1.1e-5)) return false;
        maxB = 1.0;
    }
    if (!finite(bound)) return false;

    const glm::dvec3 axisA = basisA->co - vertex.co;
    const glm::dvec3 axisB = basisB->co - vertex.co;
    const double area = glm::dot(glm::cross(axisA, axisB), normal);
    if (!(std::abs(area) > kEpsilon)) return false;
    const double fracA = std::clamp(
        glm::dot(glm::cross(bound - vertex.co, axisB), normal) / area, 0.0, maxA);
    const double fracB = std::clamp(
        glm::dot(glm::cross(axisA, bound - vertex.co), normal) / area, 0.0, maxB);

    const auto* uvV = uvAt(snapshot, mesh.handle(&vertex));
    const auto* uvA = uvAt(snapshot, mesh.handle(basisA));
    const auto* uvB = uvAt(snapshot, mesh.handle(basisB));
    if (!uvV || !uvA || !uvB) return false;
    const std::size_t layers = std::min({uvV->size(), uvA->size(), uvB->size()});
    uv.clear();
    for (std::size_t i = 0; i < layers; ++i) {
        const glm::dvec2 value = (*uvV)[i] + ((*uvA)[i] - (*uvV)[i]) * fracA +
                                 ((*uvB)[i] - (*uvV)[i]) * fracB;
        if (!finite(value)) return false;
        uv.push_back(value);
    }

    const std::size_t weightCount = std::max(
        {vertex.weights.size(), basisA->weights.size(), basisB->weights.size()});
    const auto weightAt = [](const BMVert& v, std::size_t i) {
        return i < v.weights.size() && std::isfinite(v.weights[i])
                   ? static_cast<double>(v.weights[i]) : 0.0;
    };
    weights.clear();
    for (std::size_t i = 0; i < weightCount; ++i) {
        const double w = weightAt(vertex, i);
        const double value = w + fracA * (weightAt(*basisA, i) - w) +
                             fracB * (weightAt(*basisB, i) - w);
        weights.push_back(static_cast<float>(std::clamp(value, 0.0, 1.0)));
    }
    return true;
}

// BoundVert of one sector, between beveled edges to w1 and w2. Also records the
// per-face attributes used when that sector's faces are rebuilt.
bool solveSector(BMesh& mesh, const BMVert& v, const Sector& sector, std::size_t side,
                 const BMVert& w1, const BMVert& w2, double d1, double d2,
                 glm::dvec3& bound, std::vector<float>& weights, BevVert& bev) {
    std::vector<glm::dvec2> faceUv;
    double fraction = 0.0;
    if (!sector.edge) {
        if (sector.faces.size() != 1U ||
            !solveFaceBound(mesh, v, sector.faces.front(), w1, w2, d1, d2, bound, faceUv,
                            weights)) return false;
    } else {
        const double length = glm::length(sector.neighbor->co - v.co);
        const double len1 = glm::length(w1.co - v.co);
        const double len2 = glm::length(w2.co - v.co);
        if (!(length > 1.1e-5) || !(len1 > 1.1e-5) || !(len2 > 1.1e-5)) return false;
        const glm::dvec3 along = (sector.neighbor->co - v.co) / length;
        const double t1 =
            d1 / std::max(glm::length(glm::cross((w1.co - v.co) / len1, along)), 1.0e-4);
        const double t2 =
            d2 / std::max(glm::length(glm::cross((w2.co - v.co) / len2, along)), 1.0e-4);
        const double maxT = kUnclampedLimit * length;
        if (!(maxT >= 1.0e-5)) return false;
        const double t = std::clamp(0.5 * (t1 + t2), 1.0e-5, maxT);
        fraction = t / length;
        bound = v.co + along * t;
        weights = lerpWeights(v, *sector.neighbor, fraction);
    }
    for (BMFace* face : sector.faces) {
        SectorCorner entry{side, faceUv};
        if (sector.edge) {
            const FaceSnapshot snapshot = snapshotFace(mesh, face);
            const auto* uvV = uvAt(snapshot, mesh.handle(&v));
            const auto* uvW = uvAt(snapshot, mesh.handle(sector.neighbor));
            if (!uvV || !uvW) return false;
            entry.uv = lerpUv(*uvV, *uvW, fraction);
        }
        bev.corners.emplace(face->slot, std::move(entry));
    }
    return true;
}

const BMVert& farEnd(const EdgePlan& edge, const BMVert& v) {
    return *(edge.v0 == &v ? edge.v1 : edge.v0);
}

// The two BoundVerts and the shared profile of a 2-way corner.
bool solveTwoWay(BMesh& mesh, const VertexPlan& corner, const std::vector<EdgePlan>& edges,
                 const BevelOptions& options, BevVert& bev) {
    const BMVert& v = *corner.vertex;
    const EdgePlan& e1 = edges[corner.beveled[0]];
    const EdgePlan& e2 = edges[corner.beveled[1]];
    glm::dvec3 bound[2]{};
    std::vector<float> weights[2];
    for (std::size_t side = 0; side < 2; ++side) {
        if (!solveSector(mesh, v, corner.sectors[side], side, farEnd(e1, v), farEnd(e2, v),
                         e1.offset, e2.offset,
                         bound[side], weights[side], bev)) return false;
    }
    if (!(glm::length(bound[0] - bound[1]) >= 1.0e-6)) return false;
    if (!emitProfile(mesh, bound[0], bound[1], v.co, weights[0], weights[1], options,
                     bev.profile)) return false;
    bev.bounds = {bev.profile.handles.front(), bev.profile.handles.back()};
    return true;
}

VertHandle createWeightedVertex(BMesh& mesh, const glm::dvec3& position,
                                const std::vector<float>& weights) {
    const VertHandle handle = mesh.createVertex(position);
    if (BMVert* vertex = mesh.resolve(handle)) vertex->weights = weights;
    return handle;
}

// N >= 3: one BoundVert per sector and one profile per beveled edge. Profile i
// runs from B[i-1] to B[i] around M_ei, the point of edge i level with its two
// BoundVerts, so it stays in that edge's cross-section.
bool solveMultiWay(BMesh& mesh, const VertexPlan& corner, const std::vector<EdgePlan>& edges,
                   const BevelOptions& options, BevVert& bev) {
    const BMVert& v = *corner.vertex;
    const std::size_t n = corner.beveled.size();
    std::vector<glm::dvec3> bound(n);
    std::vector<std::vector<float>> weights(n);
    for (std::size_t i = 0; i < n; ++i) {
        const EdgePlan& e1 = edges[corner.beveled[i]];
        const EdgePlan& e2 = edges[corner.beveled[(i + 1U) % n]];
        if (!solveSector(mesh, v, corner.sectors[i], i, farEnd(e1, v), farEnd(e2, v),
                         e1.offset, e2.offset,
                         bound[i], weights[i], bev)) return false;
        bev.bounds.push_back(createWeightedVertex(mesh, bound[i], weights[i]));
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t prev = (i + n - 1U) % n;
        const EdgePlan& edge = edges[corner.beveled[i]];
        const glm::dvec3 dir = glm::normalize(farEnd(edge, v).co - v.co);
        if (!finite(dir) || !(glm::length(bound[prev] - bound[i]) >= 1.0e-6)) return false;
        const glm::dvec3 middle = v.co +
            dir * (0.5 * (glm::dot(bound[prev] - v.co, dir) + glm::dot(bound[i] - v.co, dir)));
        ProfileData profile;
        profile.handles.push_back(bev.bounds[prev]);
        for (std::uint32_t k = 1; k < options.segments; ++k) {
            glm::dvec3 position{};
            if (!superellipseProfilePoint(bound[prev], bound[i], middle, options.profile,
                                          k, options.segments, position)) return false;
            const double t = static_cast<double>(k) / static_cast<double>(options.segments);
            std::vector<float> w(std::max(weights[prev].size(), weights[i].size()), 0.0F);
            for (std::size_t j = 0; j < w.size(); ++j) {
                const double a = j < weights[prev].size() ? weights[prev][j] : 0.0;
                const double b = j < weights[i].size() ? weights[i][j] : 0.0;
                w[j] = static_cast<float>(a + (b - a) * t);
            }
            profile.handles.push_back(createWeightedVertex(mesh, position, w));
        }
        profile.handles.push_back(bev.bounds[i]);
        bev.profiles.push_back(std::move(profile));
        const bool startsHere = edge.v0 == &v;  // F1 leaves V along the edge
        bev.outFace.push_back((startsHere ? edge.f1 : edge.f2)->slot);
        bev.inFace.push_back((startsHere ? edge.f2 : edge.f1)->slot);
    }
    return true;
}

// The corner patch of an N >= 3 corner. The profiles are its fixed boundary;
// interior positions, UVs and weights are relaxed to the graph-harmonic field.
bool buildVMesh(BMesh& mesh, const BevVert& bev, std::uint32_t segments,
                std::vector<FaceHandle>& created, std::uint32_t& createdVertices) {
    struct Node {
        VertHandle handle{VertHandle::invalid()};
        bool pinned{};
        std::vector<double> value;  // x, y, z, u0, v0, ..., w0, ...
        std::vector<std::size_t> neighbors;
    };
    const std::size_t n = bev.profiles.size();
    const std::uint32_t m = segments / 2U;
    const bool odd = segments % 2U == 1U;

    // Boundary attributes: along profile i from the incoming face's UV to the
    // outgoing face's. A BoundVert averages the two profiles meeting there.
    std::size_t layers = 0;
    std::size_t weightCount = 0;
    for (const auto& entry : bev.corners) layers = std::max(layers, entry.second.uv.size());
    for (const VertHandle handle : bev.bounds) {
        weightCount = std::max(weightCount, mesh.resolve(handle)->weights.size());
    }
    const std::size_t width = 3U + 2U * layers + weightCount;
    std::vector<Node> nodes;
    const auto boundaryNode = [&](VertHandle handle, const std::vector<glm::dvec2>& uv) {
        const BMVert& vertex = *mesh.resolve(handle);
        Node node;
        node.handle = handle;
        node.pinned = true;
        node.value.assign(width, 0.0);
        for (int axis = 0; axis < 3; ++axis) node.value[static_cast<std::size_t>(axis)] = vertex.co[axis];
        for (std::size_t l = 0; l < std::min(layers, uv.size()); ++l) {
            node.value[3U + 2U * l] = uv[l].x;
            node.value[4U + 2U * l] = uv[l].y;
        }
        for (std::size_t j = 0; j < std::min(weightCount, vertex.weights.size()); ++j) {
            node.value[3U + 2U * layers + j] = vertex.weights[j];
        }
        nodes.push_back(std::move(node));
        return nodes.size() - 1U;
    };

    std::vector<std::vector<std::size_t>> prof(n, std::vector<std::size_t>(segments + 1U));
    for (std::size_t i = 0; i < n; ++i) {
        const auto from = bev.corners.find(bev.inFace[i]);
        const auto to = bev.corners.find(bev.outFace[i]);
        if (from == bev.corners.end() || to == bev.corners.end()) return false;
        for (std::uint32_t k = 0; k <= segments; ++k) {
            const double t = static_cast<double>(k) / static_cast<double>(segments);
            prof[i][k] = boundaryNode(bev.profiles[i].handles[k],
                                      lerpUv(from->second.uv, to->second.uv, t));
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t next = (i + 1U) % n;
        Node& end = nodes[prof[i][segments]];
        const Node& begin = nodes[prof[next][0]];
        for (std::size_t c = 3U; c < 3U + 2U * layers; ++c) {
            end.value[c] = 0.5 * (end.value[c] + begin.value[c]);
        }
        prof[next][0] = prof[i][segments];
    }

    std::vector<double> centroid(width, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t c = 0; c < width; ++c) {
            centroid[c] += nodes[prof[i][segments]].value[c] / static_cast<double>(n);
        }
    }
    const auto interiorNode = [&]() {
        Node node;
        node.value = centroid;
        nodes.push_back(std::move(node));
        return nodes.size() - 1U;
    };

    std::vector<std::vector<std::size_t>> faces;
    if (segments == 1U) {
        std::vector<std::size_t> face;
        for (std::size_t i = 0; i < n; ++i) face.push_back(prof[i][segments]);
        faces.push_back(std::move(face));
    } else {
        // grid[i][r][c], 0 <= r, c <= m.
        std::vector<std::vector<std::vector<std::size_t>>> grid(
            n, std::vector<std::vector<std::size_t>>(m + 1U, std::vector<std::size_t>(m + 1U)));
        const std::size_t center = odd ? 0U : interiorNode();
        for (std::size_t i = 0; i < n; ++i) {
            for (std::uint32_t r = 0; r <= m; ++r) grid[i][r][0] = prof[i][segments - r];
            for (std::uint32_t c = 0; c <= m; ++c) grid[i][0][c] = prof[(i + 1U) % n][c];
            for (std::uint32_t r = 1; r <= m; ++r) {
                for (std::uint32_t c = 1; c <= m; ++c) {
                    if (odd || (r < m && c < m)) grid[i][r][c] = interiorNode();
                }
            }
            if (!odd) grid[i][m][m] = center;
        }
        if (!odd) {
            for (std::size_t i = 0; i < n; ++i) {
                for (std::uint32_t t = 1; t < m; ++t) {
                    const std::size_t seam = interiorNode();
                    grid[i][t][m] = seam;
                    grid[(i + 1U) % n][m][t] = seam;
                }
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            for (std::uint32_t r = 0; r < m; ++r) {
                for (std::uint32_t c = 0; c < m; ++c) {
                    faces.push_back({grid[i][r + 1U][c], grid[i][r][c],
                                     grid[i][r][c + 1U], grid[i][r + 1U][c + 1U]});
                }
            }
        }
        if (odd) {
            std::vector<std::size_t> middle;
            for (std::size_t i = 0; i < n; ++i) {
                const std::size_t next = (i + 1U) % n;
                for (std::uint32_t t = 0; t < m; ++t) {
                    faces.push_back({grid[i][t + 1U][m], grid[i][t][m],
                                     grid[next][m][t], grid[next][m][t + 1U]});
                }
                middle.push_back(grid[i][m][m]);
            }
            faces.push_back(std::move(middle));
        }
    }

    for (const auto& face : faces) {
        for (std::size_t i = 0; i < face.size(); ++i) {
            const std::size_t a = face[i];
            const std::size_t b = face[(i + 1U) % face.size()];
            for (const auto& [from, to] : {std::pair{a, b}, std::pair{b, a}}) {
                auto& list = nodes[from].neighbors;
                if (std::find(list.begin(), list.end(), to) == list.end()) list.push_back(to);
            }
        }
    }
    // Gauss-Seidel needs about m^2 sweeps to converge on an m x m sector grid.
    // 32 is enough up to S = 9; beyond that a fixed count leaves the interior
    // bunched near the centroid and produces collapsed quads.
    const int iterations = std::max(kSmoothingIterations, static_cast<int>(2U * m * m));
    for (int iteration = 0; iteration < iterations; ++iteration) {
        for (Node& node : nodes) {
            if (node.pinned || node.neighbors.empty()) continue;
            for (std::size_t c = 0; c < width; ++c) {
                double sum = 0.0;
                for (const std::size_t other : node.neighbors) sum += nodes[other].value[c];
                node.value[c] = sum / static_cast<double>(node.neighbors.size());
            }
        }
    }
    for (Node& node : nodes) {
        // Unused slots (duplicate B[i] entries of the profiles) have no neighbors.
        if (node.pinned || node.neighbors.empty()) continue;
        std::vector<float> weights(weightCount);
        for (std::size_t j = 0; j < weightCount; ++j) {
            weights[j] = static_cast<float>(node.value[3U + 2U * layers + j]);
        }
        const glm::dvec3 position{node.value[0], node.value[1], node.value[2]};
        if (!finite(position)) return false;
        node.handle = createWeightedVertex(mesh, position, weights);
        ++createdVertices;
    }

    for (const auto& face : faces) {
        std::vector<NewCorner> corners;
        for (const std::size_t index : face) {
            const Node& node = nodes[index];
            std::vector<glm::dvec2> uv;
            for (std::size_t l = 0; l < layers; ++l) {
                uv.push_back({node.value[3U + 2U * l], node.value[4U + 2U * l]});
            }
            corners.push_back({node.handle, std::move(uv)});
        }
        if (!createFaceWithUv(mesh, corners, false, created)) return false;
    }
    return true;
}

// Phases 2-4: solve all profiles, snapshot and remove the affected topology
// once, then rebuild. The caller owns the transaction. created[i] for
// i < originalNormals.size() is the rebuilt version of original face i.
bool buildBevelBatch(BMesh& mesh, const std::vector<EdgePlan>& plans,
                     const std::vector<VertexPlan>& vertexPlans, const BevelOptions& options,
                     std::vector<FaceHandle>& created, std::vector<glm::dvec3>& originalNormals,
                     std::uint32_t& createdVertices) {
    std::unordered_map<std::uint32_t, std::size_t> bevVertBySlot;
    for (std::size_t i = 0; i < vertexPlans.size(); ++i) {
        bevVertBySlot.emplace(vertexPlans[i].vertex->slot, i);
    }

    // Phase 2: BoundVerts and superellipse profiles, all from original geometry.
    std::vector<BevVert> bevVerts(vertexPlans.size());
    for (std::size_t i = 0; i < vertexPlans.size(); ++i) {
        const VertexPlan& corner = vertexPlans[i];
        BevVert& bev = bevVerts[i];
        bev.vertex = mesh.handle(corner.vertex);
        bev.sectored = corner.isSectored();
        if (corner.beveled.size() >= 3U) {
            // N BoundVerts plus S - 1 points on each of the N profiles.
            createdVertices += static_cast<std::uint32_t>(corner.beveled.size()) * options.segments;
            if (!solveMultiWay(mesh, corner, plans, options, bev)) return false;
            continue;
        }
        createdVertices += options.segments + 1U;
        if (bev.sectored) {
            if (!solveTwoWay(mesh, corner, plans, options, bev)) return false;
            continue;
        }
        const EndpointPlan& endpoint = corner.oneWay;
        const EdgePlan& plan = plans[corner.beveled.front()];
        const glm::dvec3 along = glm::normalize(plan.v1->co - plan.v0->co);
        if (!finite(along)) return false;
        bev.neighborA = endpoint.neighborAHandle;
        bev.neighborB = endpoint.neighborBHandle;
        bev.f1 = mesh.handle(plan.f1);
        bev.f2 = mesh.handle(plan.f2);
        bev.keepOriginalVert = !endpoint.is_valence_three && !endpoint.is_pure_boundary;
        if (endpoint.is_valence_three) {
            bev.opposite = mesh.handle(endpoint.opposite);
        } else if (!endpoint.is_pure_boundary) {
            bev.sideA = mesh.handle(endpoint.sideA);
            bev.sideB = mesh.handle(endpoint.sideB);
        }
        if (!makeProfile(mesh, endpoint, plan.v0 == corner.vertex ? along : along * -1.0,
                         plan.offset, kUnclampedLimit, kUnclampedLimit,
                         options, bev.profile)) return false;
    }

    // Phase 3: one global snapshot, then one cleanup.
    std::vector<FaceSnapshot> snapshots;
    std::unordered_map<std::uint32_t, std::size_t> snapshotBySlot;
    const auto addFace = [&](BMFace* face) {
        if (snapshotBySlot.emplace(face->slot, snapshots.size()).second) {
            snapshots.push_back(snapshotFace(mesh, face));
            originalNormals.push_back(glm::normalize(newellNormal(*face)));
        }
    };
    // Only replaced edges disappear: beveled, slid. Other edges of a retained
    // fan are reused by the rebuilt faces and keep their handles and attributes.
    std::vector<EdgeHandle> replacedEdges;
    std::unordered_set<std::uint32_t> replacedSlots;
    const auto replaceEdge = [&](BMEdge* edge) {
        if (replacedSlots.insert(edge->slot).second) replacedEdges.push_back(mesh.handle(edge));
    };
    for (const EdgePlan& plan : plans) {
        addFace(plan.f1);
        addFace(plan.f2);
        replaceEdge(plan.edge);
    }
    for (const VertexPlan& corner : vertexPlans) {
        if (corner.isSectored()) {
            for (const Sector& sector : corner.sectors) {
                for (BMFace* face : sector.faces) addFace(face);
                if (sector.edge) replaceEdge(sector.edge);
            }
        } else {
            for (BMFace* face : endpointFaces(corner.oneWay)) addFace(face);
            replaceEdge(corner.oneWay.edgeA);
            replaceEdge(corner.oneWay.edgeB);
        }
    }
    // Plans hold raw pointers, so take handles before anything is destroyed.
    std::vector<std::array<FaceHandle, 2>> edgeFaces;
    std::vector<std::array<std::size_t, 2>> edgeCorners;
    for (const EdgePlan& plan : plans) {
        edgeFaces.push_back({mesh.handle(plan.f1), mesh.handle(plan.f2)});
        edgeCorners.push_back({plan.corner[0], plan.corner[1]});
    }
    for (const FaceSnapshot& snapshot : snapshots) {
        if (!mesh.killFace(snapshot.handle)) return false;
    }
    for (EdgeHandle edge : replacedEdges) {
        if (!mesh.killEdge(edge)) return false;
    }
    for (const BevVert& bev : bevVerts) {
        if (!bev.keepOriginalVert && !mesh.killVertex(bev.vertex)) return false;
    }

    // Phase 4: rebuilt faces, then terminal caps and edge ribbons.
    for (const FaceSnapshot& snapshot : snapshots) {
        if (!rebuildFace(mesh, snapshot, bevVerts, bevVertBySlot, options.segments, created)) {
            return false;
        }
    }
    const std::uint32_t segments = options.segments;
    for (std::size_t e = 0; e < edgeFaces.size(); ++e) {
        // For each end: UVs on the F1 and F2 sides, and whether F1 is at P[S].
        std::array<std::vector<glm::dvec2>, 2> uvOnF1;
        std::array<std::vector<glm::dvec2>, 2> uvOnF2;
        std::array<bool, 2> flipped{false, false};
        std::array<const ProfileData*, 2> endProfile{};
        const FaceSnapshot& f1 = snapshots[snapshotBySlot.at(edgeFaces[e][0].index)];
        const FaceSnapshot& f2 = snapshots[snapshotBySlot.at(edgeFaces[e][1].index)];
        for (std::size_t end = 0; end < 2; ++end) {
            const BevVert& bev = bevVerts[edgeCorners[e][end]];
            endProfile[end] = &bev.profile;
            if (bev.sectored) {
                const auto c1 = bev.corners.find(edgeFaces[e][0].index);
                const auto c2 = bev.corners.find(edgeFaces[e][1].index);
                if (c1 == bev.corners.end() || c2 == bev.corners.end() ||
                    c1->second.side == c2->second.side) return false;
                uvOnF1[end] = c1->second.uv;
                uvOnF2[end] = c2->second.uv;
                if (bev.profiles.empty()) {
                    flipped[end] = c1->second.side == 1U;
                    continue;
                }
                // N-way: profile i runs B[i-1] -> B[i]; F1 is in sector i at V0
                // (so A[k] = Prof[S-k]) and in sector i-1 at V1.
                const std::vector<std::size_t>& order = vertexPlans[edgeCorners[e][end]].beveled;
                const auto i = static_cast<std::size_t>(
                    std::find(order.begin(), order.end(), e) - order.begin());
                if (i >= order.size()) return false;
                endProfile[end] = &bev.profiles[i];
                flipped[end] = c1->second.side == i;
                if (flipped[end] != (end == 0U)) return false;
                continue;
            }
            const auto* f1V = uvAt(f1, bev.vertex);
            const auto* f1W = uvAt(f1, bev.neighborA);
            const auto* f2V = uvAt(f2, bev.vertex);
            const auto* f2W = uvAt(f2, bev.neighborB);
            if (!f1V || !f1W || !f2V || !f2W) return false;
            uvOnF1[end] = lerpUv(*f1V, *f1W, bev.profile.fractionA);
            uvOnF2[end] = lerpUv(*f2V, *f2W, bev.profile.fractionB);
            if (!bev.keepOriginalVert) continue;
            // Cap winding: V, P[0..S] at V1 and V, P[S..0] at V0.
            std::vector<NewCorner> cap = {{bev.vertex, *f1V}};
            for (std::uint32_t j = 0; j <= segments; ++j) {
                const std::uint32_t k = end == 0 ? segments - j : j;
                const double t = static_cast<double>(k) / static_cast<double>(segments);
                cap.push_back({bev.profile.handles[k], lerpUv(uvOnF1[end], uvOnF2[end], t)});
            }
            if (!createFaceWithUv(mesh, cap, f1.selected, created)) return false;
        }

        // Ribbon quads (B[k], A[k], A[k+1], B[k+1]); index 0 is the F1 side.
        const auto ribbonCorner = [&](std::size_t end, std::uint32_t k) {
            const ProfileData& profile = *endProfile[end];
            const double t = static_cast<double>(k) / static_cast<double>(segments);
            return NewCorner{profile.handles[flipped[end] ? segments - k : k],
                             lerpUv(uvOnF1[end], uvOnF2[end], t)};
        };
        for (std::uint32_t k = 0; k < segments; ++k) {
            const std::vector<NewCorner> quad = {ribbonCorner(1, k), ribbonCorner(0, k),
                                                 ribbonCorner(0, k + 1U), ribbonCorner(1, k + 1U)};
            if (!createFaceWithUv(mesh, quad, false, created)) return false;
        }
    }
    for (const BevVert& bev : bevVerts) {
        if (!bev.profiles.empty() &&
            !buildVMesh(mesh, bev, segments, created, createdVertices)) return false;
    }
    return true;
}

// Phase 1: orient every edge and classify every corner. Never mutates.
BevelResult planBevel(BMesh& mesh, const std::vector<EdgeHandle>& selected,
                      const BevelOptions& options, std::vector<EdgePlan>& plans,
                      std::vector<VertexPlan>& vertexPlans) {
    const auto unsupported = [](const char* message) {
        return BevelResult{BevelStatus::UnsupportedTopologyInCurrentStage, 0, 0, message};
    };
    std::unordered_map<std::uint32_t, std::size_t> planBySlot;
    for (const EdgeHandle handle : selected) {
        BMEdge* edge = mesh.resolve(handle);
        if (!edge || edge->radialCount > 2) {
            return {BevelStatus::NonManifoldInput, 0, 0, "selected edge is non-manifold"};
        }
        EdgePlan plan;
        if (edge->radialCount != 2 || !orientEdge(edge, plan)) {
            return unsupported("this stage requires consistently wound interior edges");
        }
        if (!computeOffset(plan, options, plan.offset)) return unsupported("edge offset is undefined");
        BMVert* ends[2] = {plan.v0, plan.v1};
        for (std::size_t end = 0; end < 2; ++end) {
            const auto found = planBySlot.emplace(ends[end]->slot, vertexPlans.size());
            if (found.second) {
                vertexPlans.push_back({});
                vertexPlans.back().vertex = ends[end];
            }
            plan.corner[end] = found.first->second;
            vertexPlans[plan.corner[end]].beveled.push_back(plans.size());
        }
        plans.push_back(plan);
    }

    for (VertexPlan& corner : vertexPlans) {
        bool onBoundary = false;
        for (BMEdge* incident : corner.vertex->diskEdges) {
            if (!incident || incident->radialCount == 0 || incident->radialCount > 2) {
                return unsupported("endpoint fan touches a wire or non-manifold edge");
            }
            onBoundary = onBoundary || incident->radialCount == 1;
        }
        if (onBoundary && corner.isSectored()) {
            return unsupported("two or more beveled edges at a boundary vertex are not supported");
        }
        const EdgePlan& first = plans[corner.beveled.front()];
        if (corner.beveled.size() >= 3U) {
            if (!buildCcwSectors(corner, plans)) {
                return unsupported(
                    "N-way corner needs one fan with at most one non-beveled edge per sector");
            }
        } else if (corner.isSectored()) {
            if (!buildSectors(corner.vertex, first, plans[corner.beveled.back()].edge,
                              corner.sectors)) {
                return unsupported(
                    "2-way corner needs one fan with at most one non-beveled edge per side");
            }
        } else {
            if (!buildEndpointPlan(corner.vertex, first.edge, first.f1, first.f2, corner.oneWay)) {
                return unsupported("edge fan is not a supported closed one-way configuration");
            }
            if (isCapDegenerate(corner.oneWay, *first.f1, *first.f2)) {
                return unsupported(
                    "coplanar edge at a valence>=4 endpoint would create a zero-area cap");
            }
            corner.oneWay.vertexHandle = mesh.handle(corner.vertex);
            corner.oneWay.neighborAHandle = mesh.handle(corner.oneWay.neighborA);
            corner.oneWay.neighborBHandle = mesh.handle(corner.oneWay.neighborB);
        }
    }

    // Edges with two 1-way ends keep the requirement that all outer faces differ.
    for (const EdgePlan& plan : plans) {
        const VertexPlan& c0 = vertexPlans[plan.corner[0]];
        const VertexPlan& c1 = vertexPlans[plan.corner[1]];
        if (c0.isSectored() || c1.isSectored()) continue;
        std::unordered_set<const BMFace*> faces = {plan.f1, plan.f2};
        for (const VertexPlan* corner : {&c0, &c1}) {
            for (const BMFace* face : endpointFaces(corner->oneWay)) {
                if (!faces.insert(face).second) {
                    return unsupported("edge fan is not a supported closed one-way configuration");
                }
            }
        }
    }
    return {BevelStatus::Ok, 0, 0, "planned"};
}

// The largest uniform offset scale in (0, 1] that keeps the unclamped BoundVerts
// from crossing. All BoundVert displacements are linear in the offsets, so they
// are measured once at full width. Reads the mesh only.
// With `concave` false only the edge constraint is applied.
double analyticClampScale(BMesh& mesh, const std::vector<EdgePlan>& plans,
                          const std::vector<VertexPlan>& vertexPlans,
                          const BevelOptions& options, double margin, bool concave) {
    struct Profile {
        glm::dvec3 p0, p1, middle;
    };
    struct Moved {
        std::unordered_map<std::uint32_t, glm::dvec3> byFace;  // sectored corners
        glm::dvec3 slideA{}, slideB{};                         // 1-way corners
        std::vector<Profile> profiles;
    };
    std::vector<Moved> moved(vertexPlans.size());
    std::unordered_map<std::uint32_t, std::size_t> cornerBySlot;

    for (std::size_t c = 0; c < vertexPlans.size(); ++c) {
        const VertexPlan& corner = vertexPlans[c];
        const BMVert& v = *corner.vertex;
        cornerBySlot.emplace(v.slot, c);
        const auto slideDistance = [&](const BMVert& far, const BMVert& neighbor, double offset) {
            const double sine = glm::length(glm::cross(glm::normalize(far.co - v.co),
                                                       glm::normalize(neighbor.co - v.co)));
            return offset / std::max(sine, 1.0e-4);
        };
        if (!corner.isSectored()) {
            const EdgePlan& edge = plans[corner.beveled.front()];
            const BMVert& far = farEnd(edge, v);
            const BMVert& a = *corner.oneWay.neighborA;
            const BMVert& b = *corner.oneWay.neighborB;
            moved[c].slideA =
                v.co + glm::normalize(a.co - v.co) * slideDistance(far, a, edge.offset);
            moved[c].slideB =
                v.co + glm::normalize(b.co - v.co) * slideDistance(far, b, edge.offset);
            moved[c].profiles.push_back({moved[c].slideA, moved[c].slideB, v.co});
            continue;
        }
        const std::size_t n = corner.beveled.size();
        std::vector<glm::dvec3> bound(n, v.co);
        for (std::size_t i = 0; i < n; ++i) {
            const EdgePlan& e1 = plans[corner.beveled[i]];
            const EdgePlan& e2 = plans[corner.beveled[(i + 1U) % n]];
            const Sector& sector = corner.sectors[i];
            if (sector.edge) {
                const double t = 0.5 *
                    (slideDistance(farEnd(e1, v), *sector.neighbor, e1.offset) +
                     slideDistance(farEnd(e2, v), *sector.neighbor, e2.offset));
                bound[i] = v.co + glm::normalize(sector.neighbor->co - v.co) * t;
            } else {
                std::vector<glm::dvec2> uv;
                std::vector<float> weights;
                // A face that cannot be solved fails later in the real build.
                if (!solveFaceBound(mesh, v, sector.faces.front(), farEnd(e1, v), farEnd(e2, v),
                                    e1.offset, e2.offset, bound[i], uv, weights)) {
                    bound[i] = v.co;
                }
            }
            for (const BMFace* face : sector.faces) moved[c].byFace.emplace(face->slot, bound[i]);
        }
        if (n == 2U) {
            moved[c].profiles.push_back({bound[0], bound[1], v.co});
            continue;
        }
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t prev = (i + n - 1U) % n;
            const glm::dvec3 dir =
                glm::normalize(farEnd(plans[corner.beveled[i]], v).co - v.co);
            const glm::dvec3 middle = v.co + dir *
                (0.5 * (glm::dot(bound[prev] - v.co, dir) + glm::dot(bound[i] - v.co, dir)));
            moved[c].profiles.push_back({bound[prev], bound[i], middle});
        }
    }

    // Where the corner of `face` at `u` goes, as seen along `edge`.
    const auto displacement = [&](const BMVert* u, const BMFace* face, const BMEdge* edge) {
        const glm::dvec3 none{0.0, 0.0, 0.0};
        const auto found = cornerBySlot.find(u->slot);
        if (found == cornerBySlot.end()) return none;
        const VertexPlan& corner = vertexPlans[found->second];
        const Moved& m = moved[found->second];
        if (corner.isSectored()) {
            const auto point = m.byFace.find(face->slot);
            return point == m.byFace.end() ? none : point->second - u->co;
        }
        if (edge == corner.oneWay.edgeA) return m.slideA - u->co;
        if (edge == corner.oneWay.edgeB) return m.slideB - u->co;
        const EdgePlan& beveled = plans[corner.beveled.front()];
        if (edge == beveled.edge && face == beveled.f1) return m.slideA - u->co;
        if (edge == beveled.edge && face == beveled.f2) return m.slideB - u->co;
        return none;  // untouched face of a retained fan
    };

    double scale = 1.0;
    std::unordered_set<std::uint32_t> visited;
    for (std::size_t c = 0; c < vertexPlans.size(); ++c) {
        const BMVert* v = vertexPlans[c].vertex;
        for (const BMEdge* edge : v->diskEdges) {
            // Constraint 1: the two ends of any touched edge may not meet.
            if (visited.insert(edge->slot).second) {
                const glm::dvec3 span = edge->v1->co - edge->v0->co;
                const double length = glm::length(span);
                const BMLoop* loop = edge->radial;
                for (std::uint32_t r = 0; r < edge->radialCount; ++r, loop = loop->radialNext) {
                    const glm::dvec3 dir = span / length;
                    const double shrink =
                        std::max(0.0, glm::dot(displacement(edge->v0, loop->face, edge), dir)) +
                        std::max(0.0, glm::dot(displacement(edge->v1, loop->face, edge),
                                               dir * -1.0));
                    if (shrink > margin * length) {
                        scale = std::min(scale, margin * length / shrink);
                    }
                }
            }
            // Constraint 2: a concave profile bulges toward P0 + P1 - M.
            if (!concave || options.profile >= kConcaveProfile) continue;
            const BMVert* far = edge->v0 == v ? edge->v1 : edge->v0;
            const double length = glm::length(far->co - v->co);
            const glm::dvec3 dir = (far->co - v->co) / length;
            for (const Profile& profile : moved[c].profiles) {
                const double reach =
                    glm::dot(profile.p0 + profile.p1 - profile.middle - v->co, dir);
                if (reach > kOriginReach * length) {
                    scale = std::min(scale, kOriginReach * length / reach);
                }
            }
        }
    }
    return scale;
}

// One complete bevel at `scale` times the requested offsets, in its own
// transaction: any failure leaves the mesh untouched.
BevelResult attemptBevel(BMesh& mesh, const std::vector<EdgeHandle>& selected,
                         const BevelOptions& options, double scale) {
    BMeshTransaction transaction(mesh);
    const auto unsupported = [](const char* message) {
        return BevelResult{BevelStatus::UnsupportedTopologyInCurrentStage, 0, 0, message};
    };
    std::vector<EdgePlan> plans;
    std::vector<VertexPlan> vertexPlans;
    BevelResult planned = planBevel(mesh, selected, options, plans, vertexPlans);
    if (!planned.ok()) return planned;
    // Without clamping, ends that would meet or pass are an error. Phase 5 alone
    // misses this: a face inset past itself in both directions keeps its normal.
    if (!options.clampOverlap &&
        analyticClampScale(mesh, plans, vertexPlans, options, kUnclampedLimit, false) < 1.0) {
        return {BevelStatus::TopologyValidationFailed, 0, 0,
                "bevel width overlaps the geometry and clampOverlap is off"};
    }
    for (EdgePlan& plan : plans) plan.offset *= scale;

    const TopologyReport inputReport = mesh.validateTopology();
    const bool inputClosed =
        inputReport.boundary_edges == 0 && inputReport.non_manifold_edges == 0;
    const double volumeBefore = inputClosed ? signedVolume(mesh) : 0.0;

    const std::uint64_t originalRevision = mesh.revision();
    std::vector<FaceHandle> created;
    std::vector<glm::dvec3> originalNormals;
    std::uint32_t createdVertices = 0;
    if (!buildBevelBatch(mesh, plans, vertexPlans, options, created, originalNormals,
                         createdVertices)) {
        return unsupported("batch bevel reconstruction failed");
    }

    // Phase 5: no winding repair; a wrong winding must fail here.
    const TopologyReport report = mesh.validateTopology();
    if (!report.is_valid || report.winding_conflicts > 0 || report.degenerate_edges > 0 ||
        report.degenerate_faces > 0 || report.non_manifold_edges > 0 ||
        report.wire_edges > 0 || (inputClosed && report.boundary_edges > 0) ||
        report.manifold_edges + report.boundary_edges != mesh.edges().size()) {
        return {BevelStatus::TopologyValidationFailed, 0, 0,
                "rebuilt bevel topology failed manifold validation"};
    }
    for (const FaceHandle handle : created) {
        const BMFace* face = mesh.resolve(handle);
        if (!face || !(faceArea(*face) > kMinFaceArea)) {
            return {BevelStatus::TopologyValidationFailed, 0, 0,
                    "bevel would create a face with zero area"};
        }
    }
    for (const FaceHandle handle : created) {
        if (!triangulatesCompletely(*mesh.resolve(handle))) {
            return {BevelStatus::TopologyValidationFailed, 0, 0,
                    "bevel would create a face that cannot be fully triangulated"};
        }
    }
    for (std::size_t i = 0; i < originalNormals.size(); ++i) {
        const double alignment =
            glm::dot(newellNormal(*mesh.resolve(created[i])), originalNormals[i]);
        if (!(alignment > 0.0)) {
            return {BevelStatus::TopologyValidationFailed, 0, 0,
                    "bevel would turn a face inside out"};
        }
    }
    if (volumeBefore > kMinSignedVolume && !(signedVolume(mesh) > kMinSignedVolume)) {
        return {BevelStatus::TopologyValidationFailed, 0, 0,
                "bevel would invert the closed volume"};
    }
    if (mesh.revision() <= originalRevision) {
        return {BevelStatus::TopologyValidationFailed, 0, 0,
                "mesh revision did not advance after bevel reconstruction"};
    }

    transaction.commit();
    BevelResult result{BevelStatus::Ok, static_cast<std::uint32_t>(created.size()), createdVertices,
                       "bevel created and topology validated"};
    result.effective_clamp_scale = static_cast<float>(scale);
    return result;
}

} // namespace

BevelResult bevelEdges(BMesh& mesh, const std::vector<EdgeHandle>& edges,
                       const BevelOptions& options) {
    const auto validOptions = validateBevelParameters(options);
    if (!validOptions.success) {
        return {BevelStatus::InvalidOptions, 0, 0, validOptions.message};
    }
    if (edges.empty()) {
        return {BevelStatus::EmptySelection, 0, 0, "no edges selected"};
    }

    std::vector<EdgeHandle> selected;
    selected.reserve(edges.size());
    std::unordered_set<std::uint64_t> seen;
    for (const EdgeHandle handle : edges) {
        if (!mesh.isAlive(handle)) {
            return {BevelStatus::InvalidHandle, 0, 0, "selection contains a stale edge handle"};
        }
        const std::uint64_t key = (static_cast<std::uint64_t>(handle.generation) << 32U) |
                                  static_cast<std::uint64_t>(handle.index);
        if (seen.insert(key).second) selected.push_back(handle);
    }

    if (!options.clampOverlap) return attemptBevel(mesh, selected, options, 1.0);

    std::vector<EdgePlan> plans;
    std::vector<VertexPlan> vertexPlans;
    const BevelResult planned = planBevel(mesh, selected, options, plans, vertexPlans);
    if (!planned.ok()) return planned;
    double scale = analyticClampScale(mesh, plans, vertexPlans, options, kEdgeMargin, true);

    // Proactive backoff: only Phase 5 rejections are worth retrying smaller.
    BevelResult result = attemptBevel(mesh, selected, options, scale);
    for (int retry = 0; retry < kMaxClampRetries &&
                        result.status == BevelStatus::TopologyValidationFailed; ++retry) {
        scale *= kClampBackoff;
        if (scale < kMinClampScale) break;
        result = attemptBevel(mesh, selected, options, scale);
    }
    return result;
}

bool superellipseProfilePoint(const glm::dvec3& p0, const glm::dvec3& p1,
                              const glm::dvec3& corner, double profile,
                              std::uint32_t segmentIndex, std::uint32_t segments,
                              glm::dvec3& output) noexcept {
    if (!std::isfinite(profile) || profile < 0.0 || profile > 1.0 ||
        segments == 0 || segmentIndex > segments) return false;
    const double safeProfile = std::clamp(profile, 0.05, 0.95);
    const double exponent = (-2.0 * std::log(2.0)) / std::log(safeProfile);
    if (!std::isfinite(exponent) || exponent <= 0.0) return false;
    const double theta = (std::acos(-1.0) * 0.5) *
        (static_cast<double>(segmentIndex) / static_cast<double>(segments));
    const double power = 2.0 / exponent;
    const double x = std::pow(std::max(0.0, std::cos(theta)), power);
    const double y = std::pow(std::max(0.0, std::sin(theta)), power);
    const glm::dvec3 origin = p0 + p1 - corner;
    const glm::dvec3 candidate = origin + (p0 - origin) * x + (p1 - origin) * y;
    if (!finite(candidate)) return false;
    output = candidate;
    return true;
}

} // namespace aether::geometry

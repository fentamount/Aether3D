#pragma once

#include "aether/geometry/BMesh.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace aether::geometry::ModelingOps {

enum class KnifeHitKind { Vertex, Edge, Face };

struct KnifeHit {
    KnifeHitKind kind = KnifeHitKind::Face;
    VertHandle vert{};
    EdgeHandle edge{};
    FaceHandle face{};
    float edgeParam = 0.0f;
    glm::vec3 position{0.0f};
};

struct KnifePathOptions {
    bool closedPath = false;
    float snapEpsilon = 1e-4f;
    bool splitUncutNeighbors = true;
};

struct KnifeResult {
    bool ok = false;
    std::uint32_t createdVertices = 0;
    std::uint32_t splitEdges = 0;
    std::uint32_t createdFaces = 0;
    std::vector<VertHandle> cutVertices;
    std::vector<EdgeHandle> cutEdges;
    std::vector<FaceHandle> createdFaceHandles;
    std::string message;
};

KnifeResult knifeCutPath(BMesh& mesh, const std::vector<KnifeHit>& path,
                         const KnifePathOptions& options = {});

struct BisectOptions {
    glm::vec3 planeOrigin{0.0f};
    glm::vec3 planeNormal{0.0f, 0.0f, 1.0f};
    float planeEpsilon = 1e-5f;
    bool clearInner = false;
    bool clearOuter = false;
    bool fillCut = false;
    bool splitUncutNeighbors = true;
};

struct BisectResult {
    bool ok = false;
    std::uint32_t createdVertices = 0;
    std::uint32_t splitEdges = 0;
    std::uint32_t createdFaces = 0;
    std::uint32_t removedFaces = 0;
    std::uint32_t capFacesCreated = 0;
    std::vector<EdgeHandle> cutEdges;
    std::vector<FaceHandle> capFaces;
    std::string message;
};

BisectResult bisectFaces(BMesh& mesh, const std::vector<FaceHandle>& faces,
                         const BisectOptions& options);

}  // namespace aether::geometry::ModelingOps

#pragma once

#include "aether/geometry/BMesh.hpp"
#include "aether/geometry/ExactPoint.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace aether::geometry {

struct SourceTriangle {
    std::uint8_t meshId = 0; // 0 = A, 1 = B
    FaceHandle sourceFace{};
    std::array<VertHandle, 3> sourceVerts{};
    std::array<std::uint32_t, 3> exactVertIds{};
    std::array<float, 3> weights{};
    std::vector<std::array<glm::vec2, 3>> uvPerLayer;
    ExactPlane plane;
    int dropAxis = 2;
    glm::dvec3 aabbMin{0.0};
    glm::dvec3 aabbMax{0.0};
};

struct SubTriangle {
    std::uint8_t meshId = 0;
    std::uint32_t sourceTriIndex = 0;
    FaceHandle sourceFace{};
    std::array<std::uint32_t, 3> exactVertIds{};
    std::array<float, 3> weights{};
    std::vector<std::array<glm::vec2, 3>> uvPerLayer;
    bool coplanarWithOther = false;
};

struct ArrangementStats {
    std::uint32_t inputTrisA = 0;
    std::uint32_t inputTrisB = 0;
    std::uint32_t candidatePairs = 0;
    std::uint32_t intersectingPairs = 0;
    std::uint32_t coplanarPairs = 0;
    std::uint32_t uniqueExactVerts = 0;
    std::uint32_t splitSourceTris = 0;
    std::uint32_t outputSubTrisA = 0;
    std::uint32_t outputSubTrisB = 0;
    std::uint32_t matchingCoplanarPairs = 0;
    std::uint32_t maxBitWidth = 0;
};

struct ArrangementResult {
    bool ok = false;
    std::vector<ExactPoint3H> exactVerts;
    std::vector<glm::dvec3> doubleVerts;
    std::vector<SubTriangle> subTrisA;
    std::vector<SubTriangle> subTrisB;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> intersectionEdges;
    ArrangementStats stats;
    std::string message;
};

struct ArrangementAudit {
    bool ok = false;
    std::uint32_t tJunctionsA = 0;
    std::uint32_t tJunctionsB = 0;
    std::uint32_t zeroAreaSubTris = 0;
    std::uint32_t unmatchedHalfEdgesA = 0;
    std::uint32_t unmatchedHalfEdgesB = 0;
    double areaBeforeA = 0.0;
    double areaAfterA = 0.0;
    double areaBeforeB = 0.0;
    double areaAfterB = 0.0;
    std::string message;
};

ArrangementResult buildExactArrangement(const BMesh& meshA, const BMesh& meshB);
ArrangementAudit auditArrangement(const ArrangementResult& arr,
                                  const BMesh& meshA, const BMesh& meshB);

} // namespace aether::geometry

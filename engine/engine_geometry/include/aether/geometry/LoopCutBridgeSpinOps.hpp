#pragma once

#include "aether/geometry/BMesh.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace aether::geometry::ModelingOps {

struct LoopCutOptions {
    std::uint32_t cuts = 1;
    float slide = 0.0f;
    float smoothness = 0.0f;
    bool clampSlide = true;
};

struct LoopCutResult {
    bool ok = false;
    bool isClosedRing = false;
    std::uint32_t createdVertices = 0;
    std::uint32_t createdFaces = 0;
    std::vector<EdgeHandle> cutEdges;
    std::vector<FaceHandle> createdFaceHandles;
    std::string message;
};

LoopCutResult loopCutAndSlide(BMesh& mesh, EdgeHandle seedEdge,
                              const LoopCutOptions& options = {});

struct BridgeOptions {
    std::uint32_t segments = 1;
    std::int32_t twist = 0;
    float smoothness = 0.0f;
    bool autoAlignWinding = true;
};

struct BridgeResult {
    bool ok = false;
    std::uint32_t createdVertices = 0;
    std::uint32_t createdFaces = 0;
    std::vector<FaceHandle> bridgeFaces;
    std::string message;
};

BridgeResult bridgeEdgeLoops(BMesh& mesh, const std::vector<EdgeHandle>& loopA,
                             const std::vector<EdgeHandle>& loopB,
                             const BridgeOptions& options = {});

struct SpinSelection {
    std::vector<VertHandle> vertices;
    std::vector<EdgeHandle> edges;
    std::vector<FaceHandle> faces;
};

struct SpinOptions {
    std::uint32_t steps = 12;
    float angleRadians = 6.28318530718f;
    glm::vec3 center{0.0f};
    glm::vec3 axis{0.0f, 0.0f, 1.0f};
    bool autoMerge360 = true;
    float mergeTolerance = 1e-4f;
};

struct SpinResult {
    bool ok = false;
    bool closedRevolution = false;
    std::uint32_t createdVertices = 0;
    std::uint32_t createdFaces = 0;
    std::vector<FaceHandle> createdFaceHandles;
    std::string message;
};

SpinResult spinGeometry(BMesh& mesh, const SpinSelection& selection,
                        const SpinOptions& options = {});

}  // namespace aether::geometry::ModelingOps

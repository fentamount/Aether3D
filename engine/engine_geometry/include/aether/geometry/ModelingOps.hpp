#pragma once
#include "BMesh.hpp"
#include <vector>
#include <string>
namespace aether::geometry {
enum class BevelMiter { Sharp, Patch, Arc };
enum class BevelOffsetType { OFFSET, WIDTH };
struct BevelOptions {
 double width{0.1}; std::uint32_t segments{1}; double profile{0.5}; bool clampOverlap{true};
 BevelMiter outer{BevelMiter::Arc}; BevelMiter inner{BevelMiter::Sharp};
 BevelOffsetType offsetType{BevelOffsetType::OFFSET};
};
// Builds a translated extrusion of one polygonal face and its side walls.
bool extrudeRegion(BMesh& mesh,BMFace& face,const glm::dvec3& offset,BMFace*& topFace);
// Safe, explicit validation gate for operations that are not yet in this kernel.
struct OperationResult { bool success{}; std::string message; };
enum class BevelStatus {
    Ok,
    InvalidOptions,
    EmptySelection,
    InvalidHandle,
    NonManifoldInput,
    UnsupportedTopologyInCurrentStage,
    TopologyValidationFailed
};
struct BevelResult {
    BevelStatus status{BevelStatus::InvalidOptions};
    uint32_t created_faces = 0;
    uint32_t created_vertices = 0;
    std::string message;
    float effective_clamp_scale = 1.0f;  // uniform offset scale that was applied
    bool ok() const { return status == BevelStatus::Ok; }
};
BevelResult bevelEdges(BMesh& mesh, const std::vector<EdgeHandle>& edges,
                       const BevelOptions& options);
OperationResult validateBevelParameters(const BevelOptions& options);
bool superellipseProfilePoint(const glm::dvec3& p0, const glm::dvec3& p1,
                              const glm::dvec3& corner, double profile,
                              std::uint32_t segmentIndex, std::uint32_t segments,
                              glm::dvec3& output) noexcept;
}

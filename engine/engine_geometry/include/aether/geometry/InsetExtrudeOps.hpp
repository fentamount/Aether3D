#pragma once
#include "BMesh.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace aether::geometry {

enum class ExtrudeMode { Region, Individual, AlongNormals };

struct ExtrudeOptions {
    ExtrudeMode mode = ExtrudeMode::Region;
    glm::vec3 direction{0.0f};        // used by Region / Individual when useCustomDirection
    bool useCustomDirection = false;  // ignored by AlongNormals
    float distance = 0.0f;            // must be non-zero; negative extrudes inward
    bool offsetEven = true;           // AlongNormals only
    bool closeOpenSheet = true;       // keep a standalone sheet as the bottom cap
};

struct ExtrudeResult {
    bool ok = false;
    uint32_t createdVertices = 0;
    uint32_t createdFaces = 0;  // caps + sides
    std::vector<FaceHandle> capFaces;
    std::vector<FaceHandle> sideFaces;
    std::string message;
};

struct InsetOptions {
    float thickness = 0.1f;
    float depth = 0.0f;
    bool individual = false;
    bool useBoundary = true;  // region inset only
    bool outset = false;      // region only; needs unselected neighbours on every boundary edge
    bool offsetEven = true;
    bool clamp = true;  // scales thickness only, never depth
};

struct InsetResult {
    bool ok = false;
    float effectiveClampScale = 1.0f;  // smallest thickness scale that was applied
    uint32_t createdVertices = 0;
    uint32_t createdFaces = 0;  // caps + rims (rebuilt neighbours of an outset are not counted)
    std::vector<FaceHandle> insetFaces;
    std::vector<FaceHandle> rimFaces;
    std::string message;
};

// Both operators are transactional: on failure the mesh is left unchanged.
// Face windings are built correctly and never repaired afterwards. Handles of
// replaced faces (selected faces, or the neighbours of an outset) become stale.
namespace ModelingOps {

ExtrudeResult extrudeFaces(BMesh& mesh, const std::vector<FaceHandle>& faces,
                           const ExtrudeOptions& options = {});

InsetResult insetFaces(BMesh& mesh, const std::vector<FaceHandle>& faces,
                       const InsetOptions& options = {});

}  // namespace ModelingOps
}  // namespace aether::geometry

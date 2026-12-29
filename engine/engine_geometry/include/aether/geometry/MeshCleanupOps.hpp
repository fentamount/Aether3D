#pragma once
#include "BMesh.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace aether::geometry {

enum class PokeCenterMode {
    MeanWeighted,  // arithmetic mean of the face's vertex positions
    BoundsCenter   // center of the face's axis-aligned bounding box
};

struct PokeOptions {
    float offset = 0.0f;          // along the face normal
    bool relativeOffset = false;  // scale offset by the mean vertex-to-center distance
    PokeCenterMode centerMode = PokeCenterMode::MeanWeighted;
};

struct OpResult {
    bool ok = false;
    uint32_t createdVertices = 0;
    uint32_t createdFaces = 0;
    uint32_t removedFaces = 0;
    std::string message;
};

struct TrisToQuadsOptions {
    float maxFaceAngleRadians = 0.6981317f;   // 40 deg, between triangle normals
    float maxShapeAngleRadians = 0.6981317f;  // 40 deg, corner deviation from 90 deg
    bool compareUVs = true;
    bool compareSeam = true;
    bool compareCrease = false;
};

struct MergeByDistanceOptions {
    float distance = 1e-4f;
    // Also weld selected vertices onto unselected ones. The unselected vertex
    // keeps its position and weights; unselected vertices never merge together.
    bool unselectedTargets = false;
};

struct MergeResult {
    bool ok = false;
    uint32_t mergedVertices = 0;  // vertices removed
    uint32_t removedEdges = 0;    // net edge count decrease
    uint32_t removedFaces = 0;    // collapsed plus duplicate faces
    std::string message;
};

// All operators are transactional: on failure the mesh is left unchanged.
// revision() changes only when the mesh changes. Face windings are never
// repaired after the fact.
namespace ModelingOps {

// Replaces each face with a triangle fan around a new center vertex.
OpResult pokeFaces(BMesh& mesh, const std::vector<FaceHandle>& faces,
                   const PokeOptions& options = {});

// Greedily joins pairs of selected triangles into convex quads.
OpResult trisToQuads(BMesh& mesh, const std::vector<FaceHandle>& faces,
                     const TrisToQuadsOptions& options = {});

// Welds vertices closer than options.distance (transitively within a cluster).
MergeResult mergeByDistance(BMesh& mesh, const std::vector<VertHandle>& vertices,
                            const MergeByDistanceOptions& options = {});

}  // namespace ModelingOps
}  // namespace aether::geometry

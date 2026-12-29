#pragma once

#include "aether/geometry/BMesh.hpp"

#include <concepts>
#include <cstdint>
#include <string>

namespace aether::geometry {

enum class BooleanOperation { Union, Difference, Intersection };

struct BooleanOptions {
    bool allowEmptyResult = true;
    bool validateClosedManifoldInput = true;
};

struct BooleanStats {
    std::uint32_t outputVertices = 0;
    std::uint32_t outputFaces = 0;
    std::uint32_t keptFromA = 0;
    std::uint32_t keptFromB = 0;
    std::uint32_t keptCoplanar = 0;
    std::uint32_t patchesA = 0;
    std::uint32_t patchesB = 0;
    std::uint32_t raysCast = 0;
};

// Output is a triangulated, conforming, closed manifold: coplanar triangles are
// deliberately not merged (BMesh faces cannot carry inner hole loops).
// BMesh is explicitly movable and non-copyable; BooleanResult inherits those semantics.
struct BooleanResult {
    bool ok = false;
    bool isEmpty = false;
    BMesh mesh;
    BooleanStats stats;
    std::string message;

    BooleanResult() = default;
    template <class Fill>
        requires std::invocable<Fill&, BooleanResult&>
    explicit BooleanResult(Fill&& fill) {
        fill(*this);
    }
};

struct BooleanInPlaceResult {
    bool ok = false;
    bool isEmpty = false;
    BooleanStats stats;
    std::string message;
};

// Non-destructive. UV layers are matched by index; missing layers are zero-filled.
BooleanResult computeBoolean(const BMesh& meshA, const BMesh& meshB, BooleanOperation op,
                             const BooleanOptions& options = {});

// Transactional: targetA is untouched on failure.
BooleanInPlaceResult applyBooleanInPlace(BMesh& targetA, const BMesh& operandB, BooleanOperation op,
                                         const BooleanOptions& options = {});

} // namespace aether::geometry

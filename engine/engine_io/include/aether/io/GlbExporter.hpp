#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "aether/io/AethProjectFormat.hpp"
#include "aether/scene/SceneGraph.hpp"

namespace aether::io {

struct GlbExportOptions {
    bool useEvaluatedMesh = true;
    bool onlySelected = false;
    bool includeInvisible = false;
    std::string generatorName = "Aether3D Engine 0.4C";
};

struct GlbValidationReport {
    bool ok = false;
    std::uint32_t version = 0U;
    std::uint32_t totalLength = 0U;
    std::uint32_t jsonChunkLength = 0U;
    std::uint32_t binChunkLength = 0U;
    std::uint32_t nodeCount = 0U;
    std::uint32_t meshCount = 0U;
    std::uint32_t accessorCount = 0U;
    std::vector<std::string> errors;
};

IoResult exportSceneToGlbBytes(scene::Scene& scene, std::vector<std::uint8_t>& outGlb,
                               const GlbExportOptions& options = {});
GlbValidationReport validateGlbBinary(const std::vector<std::uint8_t>& glbBytes);

}  // namespace aether::io

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "aether/geometry/BMesh.hpp"
#include "aether/io/AethProjectFormat.hpp"
#include "aether/scene/SceneGraph.hpp"

namespace aether::io {

struct ObjExportOptions {
    bool useEvaluatedMesh = true;
    bool applyWorldTransform = true;
    bool exportUvs = true;
    bool exportNormals = true;
    bool onlySelected = false;
    std::optional<std::uint32_t> uvLayerOverride = std::nullopt;
};

struct ObjImportOptions {
    bool normalizeWindingCheck = true;
    bool rejectNonFinite = true;
    float scale = 1.0f;
};

struct ObjImportedMesh {
    std::string name;
    geometry::BMesh mesh;
};

IoResult exportMeshToObjString(const geometry::BMesh& mesh, const std::string& objectName,
                               std::string& outObj, const ObjExportOptions& options = {});
IoResult exportSceneToObjString(scene::Scene& scene, std::string& outObj,
                                const ObjExportOptions& options = {});
IoResult importObjFromString(const std::string& objText, std::vector<ObjImportedMesh>& outMeshes,
                             const ObjImportOptions& options = {});

}  // namespace aether::io

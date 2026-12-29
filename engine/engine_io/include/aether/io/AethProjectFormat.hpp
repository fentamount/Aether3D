#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "aether/scene/SceneGraph.hpp"
#include "aether/scene/ViewportCamera.hpp"

namespace aether::io {

struct IoResult {
    bool ok = false;
    std::string error;
    std::uint32_t warnings = 0U;
};

IoResult serializeProjectToBytes(const scene::Scene& scene, const scene::OrbitCamera& camera,
                                 std::vector<std::uint8_t>& outBytes);
IoResult deserializeProjectFromBytes(const std::vector<std::uint8_t>& bytes,
                                     scene::Scene& outScene, scene::OrbitCamera& outCamera);

}  // namespace aether::io

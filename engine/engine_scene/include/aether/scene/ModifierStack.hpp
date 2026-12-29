#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include <glm/glm.hpp>

#include "aether/geometry/BooleanOps.hpp"
#include "aether/geometry/InsetExtrudeOps.hpp"
#include "aether/geometry/KnifeOps.hpp"
#include "aether/geometry/LoopCutBridgeSpinOps.hpp"
#include "aether/geometry/MeshCleanupOps.hpp"
#include "aether/geometry/ModelingOps.hpp"
#include "aether/scene/Transform.hpp"

namespace aether::scene {

struct NodeHandle {
    std::uint32_t index = UINT32_MAX;
    std::uint32_t generation = 0;

    bool valid() const noexcept { return index != UINT32_MAX; }
    friend bool operator==(NodeHandle a, NodeHandle b) noexcept {
        return a.index == b.index && a.generation == b.generation;
    }
    friend bool operator!=(NodeHandle a, NodeHandle b) noexcept { return !(a == b); }
};

enum class ModifierType { Bevel, Inset, Extrude, Poke, Bisect, Spin, Boolean };
enum class EdgeFilterMode { AllEdges, SharpAngle };
enum class FaceFilterMode { AllFaces, NormalDirection };

struct BevelModifierParams {
    EdgeFilterMode filter = EdgeFilterMode::AllEdges;
    float sharpAngleRadians = 0.5235988f;
    geometry::BevelOptions options{};
};
struct InsetModifierParams {
    FaceFilterMode filter = FaceFilterMode::AllFaces;
    glm::vec3 normalTarget{0.0f, 1.0f, 0.0f};
    float minNormalDot = 0.7f;
    geometry::InsetOptions options{};
};
struct ExtrudeModifierParams {
    FaceFilterMode filter = FaceFilterMode::AllFaces;
    glm::vec3 normalTarget{0.0f, 1.0f, 0.0f};
    float minNormalDot = 0.7f;
    geometry::ExtrudeOptions options{};
};
struct PokeModifierParams {
    FaceFilterMode filter = FaceFilterMode::AllFaces;
    glm::vec3 normalTarget{0.0f, 1.0f, 0.0f};
    float minNormalDot = 0.7f;
    geometry::PokeOptions options{};
};
struct BisectModifierParams { geometry::ModelingOps::BisectOptions options{}; };
struct SpinModifierParams { geometry::ModelingOps::SpinOptions options{}; };
struct BooleanModifierParams {
    geometry::BooleanOperation operation = geometry::BooleanOperation::Difference;
    NodeHandle operandNode{};
    geometry::BooleanOptions options{};
    bool useWorldSpaceTransform = true;
};

using ModifierParams = std::variant<BevelModifierParams, InsetModifierParams,
    ExtrudeModifierParams, PokeModifierParams, BisectModifierParams,
    SpinModifierParams, BooleanModifierParams>;

struct ModifierEntry {
    std::uint64_t id = 0;
    std::string name;
    bool enabled = true;
    ModifierParams params{};
    ModifierType type() const noexcept;
};

struct ModifierEvalError {
    std::uint64_t modifierId = 0;
    std::string modifierName;
    std::string message;
};
struct NodeEvalResult {
    bool ok = false;
    bool hasErrors = false;
    bool reusedCache = false;
    std::uint32_t executedModifiers = 0;
    std::vector<ModifierEvalError> errors;
};

class Scene;

bool cloneTransformedMesh(const geometry::BMesh& source, const glm::mat4& relativeMatrix,
                          geometry::BMesh& output, std::string& error);
bool executeModifier(const ModifierEntry& modifier, geometry::BMesh& workingMesh,
                     Scene& scene, NodeHandle targetNode, std::string& error);

}  // namespace aether::scene

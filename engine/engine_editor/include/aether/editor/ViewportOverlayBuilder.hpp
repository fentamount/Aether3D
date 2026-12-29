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
#include <vector>

#include <glm/glm.hpp>

#include "aether/scene/RenderSceneBridge.hpp"
#include "aether/scene/TransformGizmo.hpp"

namespace aether::editor {

class EditModeSelection;

enum class InteractionMode { Object, Edit };
enum class ToolMode { Select, Translate, Rotate, Scale };
enum class SubElementMode { Vertex, Edge, Face };

struct OverlayVertex {
    glm::vec3 position{0.0f};
    glm::vec4 color{1.0f, 1.0f, 1.0f, 1.0f};
};

struct OverlayDrawList {
    std::vector<OverlayVertex> depthTestedLines;
    std::vector<OverlayVertex> xrayLines;
    std::vector<OverlayVertex> xrayTriangles;
    std::vector<std::uint32_t> xrayTriangleIndices;
};

struct OverlayBuildOptions {
    bool showWorldAxes = true;
    float worldAxisLength = 5.0f;
    bool showSelectedWireframe = true;
    bool showSeamAndCreaseEdges = true;
    bool showGizmo = true;
    bool showEditElements = true;
};

struct OverlayState {
    InteractionMode interactionMode = InteractionMode::Object;
    ToolMode toolMode = ToolMode::Translate;
    scene::GizmoSpace gizmoSpace = scene::GizmoSpace::World;
    SubElementMode subElementMode = SubElementMode::Face;
    scene::GizmoAxis hoveredAxis = scene::GizmoAxis::None;
    scene::GizmoAxis activeAxis = scene::GizmoAxis::None;
    const EditModeSelection* editSelection = nullptr;
};

OverlayDrawList buildViewportOverlays(const scene::Scene& scene,
                                      const scene::OrbitCamera& camera,
                                      const scene::TransformGizmo& gizmo,
                                      const OverlayState& state,
                                      const OverlayBuildOptions& options = {});

}  // namespace aether::editor
